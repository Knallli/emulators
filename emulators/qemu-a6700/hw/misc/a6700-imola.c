/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * ILCE-6700 video encoder core ("Imola"), AP side: a command-level model (`imola`, default on).
 *
 * The core is several MIPS32 processors with custom instructions that run vcd_firmware_imola2.bin.  That
 * firmware is NOT executed.  What is modelled is what the AP driver (av-cam.bin, addresses below are VA
 * 0xffffffc00xxxxxxx) sees of it.  [O] unless labelled:
 *
 *  0xF3800000  +0x80 core reset, 1 = held (272954), 0 = released (272944); read before the firmware load
 *              (272968).  +0x84/+0x88 boot address, +0x90 the packet area (272874).  +0x1000 read until 0
 *              (27299c), +0x1004 interrupt enable 5/0 (272978).
 *  0xF3804000  +0x00 + 4*ch   doorbell: 0x80000000 = the command buffer of channel ch is ready (272a34);
 *                             0x40000000 on channel 0 = first contact after the release (272ad8).
 *              +0x20 + 4*ch   the AP's event index | 0x80000000 (273658)
 *              +0x40 + 4*ch   reply word of channel ch: the AP waits until it is nonzero and then writes 0
 *                             (273210); low 16 bits = error code, 0 = done.
 *              +0x60 + 4*ch   event flags of channel ch, read and cleared by the interrupt handler (2734f8, 2735a8)
 *              +0x200/+0x204  interrupt status (bit 8 + ch) and enable (2731b0, 2731e8); INTID 41
 *  Packet area (273714), addresses in the core's view: header byte 0x18 = channels, halfword 0x1a =
 *  event slots per channel (header at +0x100 of the area at +0x90); word 0x1c + 8*ch = command buffer (0x80 bytes), word 0x20 + 8*ch = event ring.
 *  A command is: byte 0 = channel, byte 1 = code.  One encoder session is 0x0d init, 0x0f create channel,
 *  0x10 remove channel (269110, 26948c), 0x11 exit (269748, [I] by its place in the sequence).  After
 *  "exit" the core is held again [I]: ImolaVcdBoot refuses a released one (268460) and no caller of the
 *  assert (272954) exists, so on the camera something else (its power domain [U]) must put it back.
 *
 *  Events: flag bit 31 = "firmware runs" (22ead8: ends the SM's boot wait, then it sends command 0x0d).
 *  Flag bit 29 | index of the newest slot = messages in the event ring, 0x80 bytes each, type in byte 2;
 *  type 0x0e = init done (22ead8, "IMOLA_INIT_DONE"; the SM then creates the channel).  The driver's
 *  indexes start over at bit 31.
 *
 * Every command the driver can send (25 codes) is answered "done" [I]; 0x0f hands out channel ids 1..7 and 0x13 reports one free
 * command buffer for an open channel.  Events are queued with a guest time and posted into the ring of the mailbox the
 * command came on.  A code outside the list gets no reply (the firmware's error codes are not decoded [U]) and one log
 * line.  Without an encoder behind the commands no picture, stream or log comes back [U].
 */
#include "qemu/osdep.h"
#include "../arm/a6700-qemu-compat.h"
#include "qemu/log.h"
#include "qemu/error-report.h"
#include "qemu/timer.h"
#include "qemu/rcu.h"
#include "exec/memory.h"
#include "exec/address-spaces.h"
#include "hw/irq.h"
#include "a6700-imola.h"
#include "../arm/a6700-ckpt.h"    /* state sections and arena of the boot checkpoint: after the QEMU headers */

#define IMOLA_CHANNELS   8
#define IMOLA_HEADER     0x100          /* the header lies this far into the packet area (2738d4) */
/* The core addresses DRAM by the low 32 bits of its address, as the DMA masters do (a6700.dma-view-lo). */
#define IMOLA_DRAM       0x400000000ULL
#define IMOLA_BOOT_NS    (10 * SCALE_MS)   /* [A] firmware start time */
#define IMOLA_INIT_NS    (1 * SCALE_MS)    /* [A] */
#define IMOLA_CMD_INIT   0x0d
#define IMOLA_CMD_EXIT   0x11
#define IMOLA_EV_RUNS    0x80000000u
#define IMOLA_EV_RING    0x20000000u
#define IMOLA_MSG_SIZE   0x80
#define IMOLA_MSG_INIT_DONE 0x0e
#define IMOLA_REPLY_DONE 0x80000000u   /* [I] any nonzero word whose low 16 bits are 0 */

#define IMOLA_CMD_CREATE 0x0f
#define IMOLA_CMD_REMOVE 0x10
#define IMOLA_CMD_AVAIL  0x13
#define IMOLA_REPLY_ERR  0x00000001u   /* [A] low 16 bits nonzero = error; the codes are not decoded [U] */
#define IMOLA_AVAIL      1             /* [A] free command buffers: 1..255 pass both checks of the driver (124a8b8, 124d514) */
#define IMOLA_QUEUE      16

typedef struct {
    uint64_t due;
    uint8_t mbox;
    uint8_t msg[IMOLA_MSG_SIZE];
} ImolaEvent;

typedef struct {
    MemoryRegion core, mbox;
    qemu_irq irq;
    QEMUTimer *boot, *post;
    uint8_t next_msg[IMOLA_CHANNELS];   /* the event index of each mailbox, from 0 after bit 31 */
    uint8_t ch_used;                    /* encoder channel ids 1..7 in use (bit = id) */
    ImolaEvent queue[IMOLA_QUEUE];      /* events waiting for their guest time, in order */
    unsigned queued;
    uint32_t core_regs[0x2000 / 4];
    uint32_t mbox_regs[0x1000 / 4];
    bool irq_level;
    unsigned logged;
} A6700Imola;

static void imola_update_irq(A6700Imola *s)
{
    uint32_t status = 0;
    bool level;

    for (int ch = 0; ch < IMOLA_CHANNELS; ch++) {
        if (s->mbox_regs[0x60 / 4 + ch]) {
            status |= 0x100u << ch;
        }
    }
    s->mbox_regs[0x200 / 4] = status;
    level = status & s->mbox_regs[0x204 / 4];
    if (level != s->irq_level) {
        s->irq_level = level;
        qemu_set_irq(s->irq, level);
    }
}

/* The core tells the AP that its firmware runs: bit 31 of channel 0's flags; the handler then starts its event indexes over. */
static void imola_booted(void *opaque)
{
    A6700Imola *s = opaque;

    memset(s->next_msg, 0, sizeof(s->next_msg));
    s->mbox_regs[0x60 / 4] |= IMOLA_EV_RUNS;
    imola_update_irq(s);
}

static uint32_t imola_ldl(uint32_t addr)
{
    return address_space_ldl_le(&address_space_memory, IMOLA_DRAM + addr, MEMTXATTRS_UNSPECIFIED, NULL);
}

static bool imola_ram_ok(uint32_t addr, size_t len)
{
    hwaddr xlat, l = len;
    MemoryRegion *mr;

    if (!len || (uint64_t)addr + len > 0x100000000ULL) {
        return false;
    }
    RCU_READ_LOCK_GUARD();
    mr = address_space_translate(&address_space_memory, IMOLA_DRAM + addr, &xlat, &l, true, MEMTXATTRS_UNSPECIFIED);
    return memory_region_is_ram(mr) && !memory_region_is_rom(mr) && l >= len;
}

/* The message goes into the event ring of its mailbox; the flags name the newest index (the driver reads all new ones). */
static void imola_post(A6700Imola *s, int mbox, const uint8_t *msg)
{
    uint32_t header = s->core_regs[0x90 / 4] + IMOLA_HEADER;
    uint32_t slots = MIN(imola_ldl(header + 0x18) >> 16, 256u);
    uint32_t ring = imola_ldl(header + 0x20 + 8 * mbox);
    uint8_t index = s->next_msg[mbox];

    if (index >= slots || !imola_ram_ok(ring + index * IMOLA_MSG_SIZE, IMOLA_MSG_SIZE)) {
        qemu_log_mask(LOG_GUEST_ERROR, "a6700-imola: no room for event %u of mailbox %d (%u slots)\n", index, mbox, slots);
        return;
    }
    address_space_write(&address_space_memory, IMOLA_DRAM + ring + index * IMOLA_MSG_SIZE, MEMTXATTRS_UNSPECIFIED,
                        msg, IMOLA_MSG_SIZE);
    /* [A] the ring wraps at its slot count (the driver's read index is a byte, so 256 slots are expected [I]) */
    s->next_msg[mbox] = index + 1 >= slots ? 0 : index + 1;
    s->mbox_regs[0x60 / 4 + mbox] = (s->mbox_regs[0x60 / 4 + mbox] & IMOLA_EV_RUNS) | IMOLA_EV_RING | index;
    imola_update_irq(s);
}

static void imola_post_due(void *opaque)
{
    A6700Imola *s = opaque;
    uint64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    unsigned n = 0;

    while (n < s->queued && s->queue[n].due <= now) {
        imola_post(s, s->queue[n].mbox, s->queue[n].msg);
        n++;
    }
    s->queued -= n;
    memmove(s->queue, s->queue + n, s->queued * sizeof(s->queue[0]));
    if (s->queued) {
        timer_mod(s->post, s->queue[0].due);
    }
}

/* An event for the mailbox `mbox`, to appear `delay` ns from now (never before an earlier one). */
static void imola_queue(A6700Imola *s, int mbox, const uint8_t *msg, uint64_t delay)
{
    uint64_t due = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + delay;

    if (s->queued == IMOLA_QUEUE) {
        qemu_log_mask(LOG_GUEST_ERROR, "a6700-imola: event queue full, event of mailbox %d lost\n", mbox);
        return;
    }
    if (s->queued && s->queue[s->queued - 1].due > due) {
        due = s->queue[s->queued - 1].due;
    }
    s->queue[s->queued].due = due;
    s->queue[s->queued].mbox = mbox;
    memcpy(s->queue[s->queued].msg, msg, IMOLA_MSG_SIZE);
    if (!s->queued++) {
        timer_mod(s->post, due);
    }
}

static void imola_init_done(A6700Imola *s)
{
    uint8_t msg[IMOLA_MSG_SIZE] = { [2] = IMOLA_MSG_INIT_DONE };

    imola_queue(s, 0, msg, IMOLA_INIT_NS);
}

static bool imola_known(uint8_t code)
{
    return (code >= 0x0d && code <= 0x13) || (code >= 0x1e && code <= 0x24) ||
           (code >= 0x28 && code <= 0x30) || code == 0x36 || code == 0x46;
}

static void imola_command(A6700Imola *s, int ch)
{
    uint32_t area = s->core_regs[0x90 / 4] + IMOLA_HEADER;
    uint32_t buf = imola_ldl(area + 0x1c + 8 * ch);
    uint8_t cmd[0x24] = { 0 };
    uint32_t reply;

    address_space_read(&address_space_memory, IMOLA_DRAM + buf, MEMTXATTRS_UNSPECIFIED, cmd, sizeof(cmd));
    if (s->logged < 64) {
        char hex[3 * sizeof(cmd) + 1];

        for (int i = 0; i < sizeof(cmd); i++) {
            snprintf(hex + 3 * i, 4, " %02x", cmd[i]);
        }
        s->logged++;
        info_report("a6700-imola: ch %d area 0x%08x cmd at 0x%08x:%s", ch, area, buf, hex);
    }
    if (!imola_known(cmd[1])) {
        qemu_log_mask(LOG_UNIMP, "a6700-imola: unknown command 0x%02x on channel %d, no reply\n", cmd[1], ch);
        return;
    }
    reply = IMOLA_REPLY_DONE;
    if (cmd[1] == IMOLA_CMD_INIT && ch == 0) {
        imola_init_done(s);
    } else if (cmd[1] == IMOLA_CMD_EXIT && ch == 0) {
        /* The driver writes no reset after "exit", but its next boot wants the core held (268460): [I] */
        s->core_regs[0x80 / 4] = 1;
        s->ch_used = 0;
        s->queued = 0;
        timer_del(s->post);
    } else if (cmd[1] == IMOLA_CMD_CREATE) {
        /* [O] the reply carries the channel id in bits 23..16 (269450); the lowest free of 1..7 [A] */
        unsigned id = 1;

        while (id < IMOLA_CHANNELS && (s->ch_used & (1u << id))) {
            id++;
        }
        if (id == IMOLA_CHANNELS) {
            qemu_log_mask(LOG_GUEST_ERROR, "a6700-imola: create channel: all 7 ids in use\n");
            reply = IMOLA_REPLY_ERR;
        } else {
            s->ch_used |= 1u << id;
            reply = id << 16;
        }
    } else if (cmd[1] == IMOLA_CMD_REMOVE) {
        s->ch_used &= ~(1u << (cmd[8] & 7));
    } else if (cmd[1] == IMOLA_CMD_AVAIL) {
        /* [O] low byte = free command buffers, bit 17 = status (12233e4); a channel that is not open is an error */
        reply = IMOLA_REPLY_DONE | ((s->ch_used >> (cmd[8] & 7)) & 1 ? IMOLA_AVAIL : 1u << 17);
    }
    s->mbox_regs[0x40 / 4 + ch] = reply;
}

static uint64_t imola_core_read(void *opaque, hwaddr off, unsigned size)
{
    A6700Imola *s = opaque;

    return s->core_regs[off / 4];
}

static void imola_core_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    A6700Imola *s = opaque;

    uint32_t old = s->core_regs[off / 4];

    s->core_regs[off / 4] = val;
    if (off == 0x80 && (val & 1)) {
        /* core held: nothing is pending any more */
        memset(&s->mbox_regs[0x40 / 4], 0, IMOLA_CHANNELS * 4);
        memset(&s->mbox_regs[0x60 / 4], 0, IMOLA_CHANNELS * 4);
        timer_del(s->boot);
        timer_del(s->post);
        s->ch_used = 0;
        s->queued = 0;
        imola_update_irq(s);
    } else if (off == 0x80 && (old & 1)) {
        timer_mod(s->boot, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + IMOLA_BOOT_NS);
    }
}

static uint64_t imola_mbox_read(void *opaque, hwaddr off, unsigned size)
{
    A6700Imola *s = opaque;

    uint32_t val = s->mbox_regs[off / 4];

    /* [I] the flag words clear on read: the handler writes 0 only after command 0x0d (268fac) */
    if (off >= 0x60 && off < 0x60 + 4 * IMOLA_CHANNELS && val) {
        s->mbox_regs[off / 4] = 0;
        imola_update_irq(s);
    }
    return val;
}

static void imola_mbox_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    A6700Imola *s = opaque;
    bool released = !(s->core_regs[0x80 / 4] & 1);

    if (off < 4 * IMOLA_CHANNELS) {
        if (!released) {
            return;
        }
        if (val == 0x80000000u) {
            imola_command(s, off / 4);
        } else if (val == 0x40000000u && off == 0) {
            s->mbox_regs[0x40 / 4] = IMOLA_REPLY_DONE;
        }
        return;
    }
    if (off == 0x200) {
        return;                     /* status follows the flag words */
    }
    s->mbox_regs[off / 4] = val;
    imola_update_irq(s);
}

static const MemoryRegionOps imola_core_ops = {
    .read = imola_core_read,
    .write = imola_core_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static const MemoryRegionOps imola_mbox_ops = {
    .read = imola_mbox_read,
    .write = imola_mbox_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

void a6700_imola_create(MemoryRegion *sysmem, qemu_irq irq)
{
    A6700Imola *s = g_new0(A6700Imola, 1);

    s->irq = irq;
    s->core_regs[0x80 / 4] = 1;     /* held until the AP releases it */
    s->boot = a6700_ckpt_timer_new(QEMU_CLOCK_VIRTUAL, imola_booted, s);
    s->post = a6700_ckpt_timer_new(QEMU_CLOCK_VIRTUAL, imola_post_due, s);
    memory_region_init_io(&s->core, NULL, &imola_core_ops, s, "a6700-imola-core", sizeof(s->core_regs));
    memory_region_add_subregion(sysmem, 0xF3800000, &s->core);
    memory_region_init_io(&s->mbox, NULL, &imola_mbox_ops, s, "a6700-imola-mbox", sizeof(s->mbox_regs));
    memory_region_add_subregion(sysmem, 0xF3804000, &s->mbox);
}
