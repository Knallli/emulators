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
#include "a6700-imola-avc.h"
#include "a6700-imola-hevc.h"
#include "a6700-spi0.h"
#include "qemu/cutils.h"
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
#define IMOLA_CMD_START  0x1e
#define IMOLA_CMD_PIC    0x1f
#define IMOLA_CMD_STOP   0x21
#define IMOLA_MSG_START_DONE 0
#define IMOLA_MSG_FMCRX_DONE 1
#define IMOLA_MSG_BSO_DONE   2
#define IMOLA_MSG_STOP_DONE  3
#define IMOLA_CODEC_AVC  1             /* [O] the codec parameter block layout the logger picks (121e788) */
#define IMOLA_CODEC_HEVC 2             /* [O] likewise; the layout of the HEVC block is in sw/recording.md 2.1 */
#define IMOLA_START_NS   (1 * SCALE_MS)    /* [A] start done after the command */
#define IMOLA_PIC_NS     (2 * SCALE_MS)    /* [A] picture done after the command */
#define IMOLA_NAL_INFO   0x4c          /* [O] size of the nal_info block (1223590) */

typedef struct {
    uint64_t due;
    uint8_t mbox;
    uint8_t msg[IMOLA_MSG_SIZE];
} ImolaEvent;

/* One encoder channel (command 0x0f), and its running sequence (0x1e .. 0x21). */
typedef struct {
    uint8_t codec;
    uint16_t hsize, vsize;
    uint32_t es_base, es_size;          /* the ES buffer: core view of the address, size */
    bool started;
    uint8_t seq;
    uint8_t stream;                     /* the codec of the running sequence */
    ImolaAvc avc;
    ImolaHevc hevc;
    uint32_t pts_step;                  /* 90 kHz ticks per picture */
    uint32_t period;                    /* an IDR every this many pictures, 0 = the first only [A] */
    bool reorder;                       /* HEVC with M > 1: decode order differs from display order */
    uint32_t prev_poc;                  /* display position of the unit decoded before */
    uint32_t in_width, in_height, in_line; /* the input picture of the start's baseband block; 0: not readable */
    uint64_t pts0;
    uint32_t es_wp, pic, since_idr, idr_count;
} ImolaCh;

typedef struct {
    MemoryRegion core, mbox;
    qemu_irq irq;
    QEMUTimer *boot, *post;
    uint8_t next_msg[IMOLA_CHANNELS];   /* the event index of each mailbox, from 0 after bit 31 */
    uint8_t ch_used;                    /* encoder channel ids 1..7 in use (bit = id) */
    ImolaEvent queue[IMOLA_QUEUE];      /* events waiting for their guest time, in order */
    unsigned queued;
    ImolaCh ch[IMOLA_CHANNELS];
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

static void imola_event(A6700Imola *s, int mbox, unsigned id, uint8_t type, uint8_t seq, uint16_t pic,
                        const uint8_t *tail, uint64_t delay)
{
    uint8_t msg[IMOLA_MSG_SIZE] = { mbox, id, type, 0 };

    msg[8] = seq;
    stw_le_p(msg + 0xa, pic);
    if (tail) {
        memcpy(msg + 0x10, tail, 16);
    }
    imola_queue(s, mbox, msg, delay);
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

static bool imola_ch_open(A6700Imola *s, unsigned id)
{
    return id >= 1 && id < IMOLA_CHANNELS && (s->ch_used & (1u << id));
}

/* 0x0f: keep what the encoder needs of the channel. [O] offsets: 269110 (sizes, codec), 0x58/0x60 = the ES buffer */
static void imola_ch_create(A6700Imola *s, unsigned id, const uint8_t *cmd)
{
    ImolaCh *c = &s->ch[id];

    memset(c, 0, sizeof(*c));
    c->hsize = lduw_le_p(cmd + 0x18);
    c->vsize = lduw_le_p(cmd + 0x1a);
    c->codec = cmd[0x1e];
    c->es_base = ldq_le_p(cmd + 0x58);
    c->es_size = ldl_le_p(cmd + 0x60);
}

/* 0x1e: the size, profile, level and frame rate of the sequence from the firmware's own start parameters. */
static uint32_t imola_enc_start(A6700Imola *s, int mbox, const uint8_t *cmd)
{
    unsigned id = cmd[8];
    uint32_t bba = ldq_le_p(cmd + 0x18), cpa = ldq_le_p(cmd + 0x20);
    uint8_t bb[0x30], cp[0x60];
    ImolaCh *c;
    ImolaAvc *a;
    uint32_t width, height, nuit, tick;
    bool valid;

    if (!imola_ch_open(s, id) || !imola_ram_ok(bba, sizeof(bb)) || !imola_ram_ok(cpa, sizeof(cp))) {
        qemu_log_mask(LOG_GUEST_ERROR, "a6700-imola: start: channel %u or its parameter blocks are not usable\n", id);
        return IMOLA_REPLY_ERR;
    }
    c = &s->ch[id];
    address_space_read(&address_space_memory, IMOLA_DRAM + bba, MEMTXATTRS_UNSPECIFIED, bb, sizeof(bb));
    address_space_read(&address_space_memory, IMOLA_DRAM + cpa, MEMTXATTRS_UNSPECIFIED, cp, sizeof(cp));
    if (cp[0] != IMOLA_CODEC_AVC && cp[0] != IMOLA_CODEC_HEVC) {
        qemu_log_mask(LOG_UNIMP, "a6700-imola: start: codec %u has no stream writer (only AVC and HEVC), no pictures\n",
                      cp[0]);
        return IMOLA_REPLY_ERR;
    }
    c->stream = cp[0];
    width = ldl_le_p(bb + 0xc);
    height = ldl_le_p(bb + 0x10);
    if (!width || !height) {
        width = c->hsize;               /* [A] the channel's size when the baseband gives none */
        height = c->vsize;
    }
    if (c->stream == IMOLA_CODEC_AVC) {
        a = &c->avc;
        a->width = width;
        a->height = height;
        /* [A] profile_idc and level_idc as they are; a value no decoder knows becomes High 5.1 */
        a->profile = cp[0x23];
        a->level = cp[0x24];
        if (!(a->profile == 66 || a->profile == 77 || a->profile == 88 || a->profile >= 100) || a->level < 10) {
            a->profile = 100;
            a->level = 51;
        }
        a->nuit = lduw_le_p(cp + 0x42);
        a->timescale = ldl_le_p(cp + 0x44);
        valid = imola_avc_valid(a);
        nuit = a->nuit;
        tick = a->timescale;
        c->pts_step = valid ? (uint64_t)180000 * nuit / tick : 0;   /* [A] the AVC tick is half a picture */
    } else {
        /* [A] the HEVC block (sw/recording.md 2.1): chroma_format_idc and 0 / 1 = 8 / 10 bit, profile and level idc as
         * the standard has them (level 30 * L); a profile that does not fit the format is replaced by the format's */
        ImolaHevc *h = &c->hevc;

        h->width = width;
        h->height = height;
        h->profile = cp[0x1f];
        h->level = cp[0x20];
        h->tier = cp[0x21];
        h->chroma = cp[0x22];
        h->depth = cp[0x23] == 0 ? 8 : cp[0x23] == 1 ? 10 : 0;
        h->nuit = lduw_le_p(cp + 0x3e);
        h->timescale = ldl_le_p(cp + 0x40);
        valid = imola_hevc_valid(h);
        if (valid) {
            imola_hevc_fix_profile(h);
        }
        nuit = h->nuit;
        tick = h->timescale;
        c->pts_step = valid ? (uint64_t)90000 * nuit / tick : 0;     /* [A] the HEVC tick is one picture */
    }
    if (!valid) {
        qemu_log_mask(LOG_GUEST_ERROR, "a6700-imola: start: %ux%u, tick %u/%u (codec %u, block %02x %02x %02x %02x) is not a stream the writer can code\n",
                      width, height, nuit, tick, c->stream, cp[0x1f], cp[0x20], cp[0x22], cp[0x23]);
        return IMOLA_REPLY_ERR;
    }
    if (c->stream == IMOLA_CODEC_AVC) {
        c->period = lduw_le_p(cp + 0x1e) ? lduw_le_p(cp + 0x1e) : lduw_le_p(cp + 0x1c);   /* Nd, else N [A] */
    } else {
        c->period = lduw_le_p(cp + 0x1c) ? lduw_le_p(cp + 0x1c) : lduw_le_p(cp + 0x1a);
    }
    c->pts0 = ((uint64_t)(uint32_t)ldl_le_p(cp + 4) << 32 | (uint32_t)ldl_le_p(cp + 8)) ?: 90000;
    c->reorder = c->stream == IMOLA_CODEC_HEVC && cp[0x18] > 1;
    c->in_width = ldl_le_p(bb + 0xc);
    c->in_height = ldl_le_p(bb + 0x10);
    c->in_line = ldl_le_p(bb + 0x24);
    if (!c->in_width || c->in_width % 4 || c->in_width > IMOLA_HEVC_MAX_SIDE || !c->in_height ||
        c->in_height > IMOLA_HEVC_MAX_SIDE || c->in_line != c->in_width / 4 * 5) {
        c->in_line = 0;
    }
    c->es_wp = c->pic = c->since_idr = c->idr_count = 0;
    c->started = true;
    c->seq = cmd[9];
    imola_event(s, mbox, id, IMOLA_MSG_START_DONE, c->seq, 0, NULL, IMOLA_START_NS);
    return IMOLA_REPLY_DONE;
}

/* The picture the writer codes and the one a decoder of channel n has (not state a boot checkpoint needs). */
static ImolaHevcSrc imola_src;
/*
 * A unit shown one place after its coding place would need the next picture.  [A] So every reordered unit shows
 * the input one frame before its display time, from the last three kept here: motion stays even, one frame late.
 */
static ImolaHevcSrc imola_hist[IMOLA_CHANNELS][3];
static DeviceState *imola_link;     /* the SPI0 device that carries the memory link */
static ImolaHevcRec imola_rec[IMOLA_CHANNELS];

/*
 * One sample per 32x32 block of the input picture at addr.  [O] The start's baseband block gives the size (words +0xc,
 * +0x10) and the bytes of a line (+0x24: 4800 for 3840), the picture's EncParam block its address (+0).  [A] The layout
 * is the one of the CP's movie plane in this model (cp_rc_link10: 4 pixels in 5 bytes, a byte = 4 bit Y over 4 bit
 * Cb / Cr, full-range BT.709).  A buffer nobody has written (all sampled bytes 0) is no picture: grey.
 */
/*
 * The pictures the AP's commands name hold nothing in this model: the CP writes its recording pictures into its
 * own DRAM and no engine moves them.  [O] The ring the commands name is the CP's ring of port +0x380 plus this
 * constant; [I] so both are one buffer seen from two sides, the CP's probably a window onto the AP's DRAM over
 * PCIe (its setup is [U]).  [A] The encoder therefore loads the lines it samples from the CP over the memory link.
 */
#define IMOLA_CP_VIEW    0x9E400000u

/* One line of the picture at addr from the CP, in the two halves it is written in; false leaves it unread. */
static bool imola_cp_line(uint32_t addr, uint32_t line_off, uint8_t *line, uint32_t n)
{
    if (!imola_link || addr < IMOLA_CP_VIEW || n != 4800 || !a6700_spi0_mem_peer(imola_link)) {
        return false;
    }
    for (uint32_t at = 0; at < n; at += n / 2) {
        if (a6700_spi0_mem_read_buf(imola_link, addr - IMOLA_CP_VIEW + line_off + at, n / 2, line + at) !=
            A6700_SPI0_RD_OK) {
            return false;
        }
    }
    static bool told;
    if (!told) {
        told = true;
        info_report("a6700-imola: picture %#x is loaded from the CP's side, first line %s", addr,
                    buffer_is_zero(line, n) ? "empty" : "drawn");
    }
    return true;
}

static void imola_hevc_source(const ImolaCh *c, uint32_t addr)
{
    unsigned bw = (c->hevc.width + 31) / 32, bh = (c->hevc.height + 31) / 32, shift = c->hevc.depth - 8;
    bool read = c->in_line && c->in_width == c->hevc.width && c->in_height == c->hevc.height &&
                imola_ram_ok(addr, (size_t)c->in_line * c->in_height);
    g_autofree uint8_t *line = read ? g_malloc(c->in_line) : NULL;
    unsigned any = 0;
    bool far = false;

    for (unsigned y = 0; y < bh; y++) {
        if (read) {
            uint32_t off = c->in_line * MIN(32 * y + 16, c->in_height - 1);

            if (!far) {
                address_space_read(&address_space_memory, IMOLA_DRAM + addr + off, MEMTXATTRS_UNSPECIFIED, line,
                                   c->in_line);
                /* the first line holds nothing here: take the picture from the CP's side */
                far = !y && buffer_is_zero(line, c->in_line);
            }
            if (far && !imola_cp_line(addr, off, line, c->in_line)) {
                memset(line, 0, c->in_line);
            }
        }
        for (unsigned x = 0; x < bw; x++) {
            size_t at = (size_t)y * IMOLA_HEVC_GRID + x;
            unsigned px = MIN(32 * x + 16, c->hevc.width - 1) & ~1u;
            const uint8_t *p = read ? line + px / 4 * 5 + (px & 2) : NULL;
            int luma = p ? (p[0] >> 4) * 17 : 0, cb = p ? ((p[0] & 15) - 8) * 128 / 7 : 0,
                cr = p ? ((p[1] & 15) - 8) * 128 / 7 : 0;

            any |= p ? p[0] | p[1] : 0;
            imola_src.y[at] = (16 + luma * 219 / 255) << shift;     /* the stream is limited range */
            imola_src.c[0][at] = (128 + cb * 224 / 255) << shift;
            imola_src.c[1][at] = (128 + cr * 224 / 255) << shift;
        }
    }
    if (!any) {
        for (unsigned y = 0; y < bh; y++) {
            for (unsigned x = 0; x < bw; x++) {
                size_t at = (size_t)y * IMOLA_HEVC_GRID + x;

                imola_src.y[at] = imola_src.c[0][at] = imola_src.c[1][at] = 128 << shift;
            }
        }
    }
}

/* 0x1f: one access unit into the ES buffer, its nal_info, then the two picture events. */
static uint32_t imola_enc_picture(A6700Imola *s, int mbox, const uint8_t *cmd)
{
    unsigned id = cmd[8];
    uint32_t nal_info = ldq_le_p(cmd + 0x68), nal_btm = ldq_le_p(cmd + 0x70);
    uint16_t pic_id = lduw_le_p(cmd + 0xa);
    bool stop = cmd[0xc];
    ImolaCh *c = &s->ch[id & 7];
    uint8_t *au = NULL, info[IMOLA_NAL_INFO] = { 0 };
    size_t slice_cap, head = 0, slice = 0, a_head, a_slice;
    unsigned pos, disp;
    uint32_t wp;
    uint64_t pts, dts;
    bool idr, hevc;

    if (!imola_ch_open(s, id) || !c->started || (uint64_t)c->es_base + c->es_size > 0x100000000ULL ||
        !imola_ram_ok(nal_info, IMOLA_NAL_INFO) ||
        (nal_btm && !imola_ram_ok(nal_btm, IMOLA_NAL_INFO))) {
        qemu_log_mask(LOG_GUEST_ERROR, "a6700-imola: picture: channel %u not started or nal_info unusable\n", id);
        return IMOLA_REPLY_ERR;
    }
    idr = !c->pic || (c->period && c->since_idr + 1 >= c->period);
    hevc = c->stream == IMOLA_CODEC_HEVC;
    slice_cap = hevc ? imola_hevc_slice_max(&c->hevc) : imola_avc_slice_max(&c->avc);
    au = g_malloc(IMOLA_HEVC_HEADERS_MAX + slice_cap);
    pos = idr ? 0 : c->since_idr + 1;
    disp = pos;
    if (c->reorder && pos) {
        /* [A] the camera orders M = 4 and its writer skips two frames: pairs swapped (1 2 -> 2 1), DTS two frames early.
         * The last unit of a GOP or of the clip has no partner and keeps its place, so no display time stays empty. */
        disp = !(pos & 1) ? pos - 1 : stop || (c->period && pos + 1 >= c->period) ? pos : pos + 1;
    }
    if (hevc) {
        if (idr) {
            head = imola_hevc_headers(&c->hevc, au, IMOLA_HEVC_HEADERS_MAX);
        }
        {
            uint64_t par = ldq_le_p(cmd + 0x18);

            imola_hevc_source(c, imola_ram_ok(par, 4) ? imola_ldl(par) : 0);
        }
        const ImolaHevcSrc *src = &imola_src;

        if (c->reorder) {
            unsigned age = MIN(pos + 1 - disp, c->pic);

            imola_hist[id & 7][c->pic % 3] = imola_src;
            src = &imola_hist[id & 7][(c->pic - age) % 3];
        }
        slice = imola_hevc_slice(&c->hevc, idr, disp, c->prev_poc, src, &imola_rec[id & 7], au + head,
                                 slice_cap);
        c->prev_poc = disp;
    } else {
        if (idr) {
            head = imola_avc_headers(&c->avc, au, IMOLA_AVC_HEADERS_MAX);
        }
        slice = imola_avc_slice(&c->avc, idr, c->idr_count, idr ? 0 : c->since_idr + 1, au + head, slice_cap);
    }
    a_head = (head + 63) & ~(size_t)63;
    a_slice = (slice + 63) & ~(size_t)63;
    wp = c->es_wp;
    if ((idr && !head) || !slice || a_head + a_slice > c->es_size) {
        qemu_log_mask(LOG_GUEST_ERROR, "a6700-imola: picture: the access unit (%zu + %zu bytes) does not fit the ES buffer of %u\n",
                      head, slice, c->es_size);
        g_free(au);
        return IMOLA_REPLY_ERR;
    }
    if (wp + a_head + a_slice > c->es_size) {
        wp = 0;                         /* the unit goes in whole: wrap to the start [A] */
    }
    if (!imola_ram_ok(c->es_base + wp, a_head + slice)) {
        qemu_log_mask(LOG_GUEST_ERROR, "a6700-imola: picture: the ES buffer 0x%x + 0x%x is not RAM\n", c->es_base, wp);
        g_free(au);
        return IMOLA_REPLY_ERR;
    }
    if (head) {
        address_space_write(&address_space_memory, IMOLA_DRAM + c->es_base + wp, MEMTXATTRS_UNSPECIFIED, au, head);
    }
    address_space_write(&address_space_memory, IMOLA_DRAM + c->es_base + wp + a_head, MEMTXATTRS_UNSPECIFIED,
                        au + head, slice);
    /* [O] libmpr reads each parameter set at head + the lengths before it: per-set u16 bytes with the 4-byte prefix. */
    for (size_t i = 0; i + 6 <= head; i += 4 + ldl_be_p(au + i)) {
        int type = hevc ? (au[i + 4] >> 1) & 0x3f : au[i + 4] & 0x1f;
        int at = type == 32 ? 0x36 : type == 33 || type == 7 ? 0x3a : 0x3e;

        stw_le_p(info + at, 4 + ldl_be_p(au + i));
    }
    g_free(au);
    c->es_wp = wp + a_head + a_slice;
    if (idr) {
        c->since_idr = 0;
        c->idr_count++;
    } else {
        c->since_idr++;
    }

    /* [I] the record is the 6400's access unit record moved by 0x10 (2.3 of sw/recording.md): PTS, DTS, ids, flags */
    dts = c->pts0 + (uint64_t)c->pic * c->pts_step - (c->reorder ? 2ULL * c->pts_step : 0);
    pts = c->pts0 + (uint64_t)(c->pic - pos + disp) * c->pts_step;
    stl_le_p(info + 0, head ? wp : 0);
    stl_le_p(info + 4, head);
    stl_le_p(info + 8, wp + a_head);
    stl_le_p(info + 0xc, slice);
    stl_le_p(info + 0x18, pts >> 32);
    stl_le_p(info + 0x1c, pts);
    stl_le_p(info + 0x20, dts >> 32);
    stl_le_p(info + 0x24, dts);
    info[0x39] = info[0x3d] = idr;      /* SPS / PPS id 0, one each with an IDR */
    info[0x35] = hevc && idr;           /* [I] the third id / count pair (0x34): the VPS of HEVC; no AVC unit has one */
    stw_le_p(info + 0x40, (idr ? (c->pic ? 1 : 3) : ((2 << 3) | 4)) | (stop ? 0x40 : 0));
    address_space_write(&address_space_memory, IMOLA_DRAM + nal_info, MEMTXATTRS_UNSPECIFIED, info, sizeof(info));
    if (nal_btm) {
        memset(info, 0, sizeof(info));  /* no second field */
        address_space_write(&address_space_memory, IMOLA_DRAM + nal_btm, MEMTXATTRS_UNSPECIFIED, info, sizeof(info));
    }
    c->pic++;
    c->seq = cmd[9];
    {
        uint8_t tail[16] = { 0 };

        imola_event(s, mbox, id, IMOLA_MSG_FMCRX_DONE, c->seq, pic_id, NULL, IMOLA_PIC_NS);
        stl_le_p(tail, nal_info);       /* [O] the events return the command's addresses */
        stl_le_p(tail + 8, nal_btm);
        imola_event(s, mbox, id, IMOLA_MSG_BSO_DONE, c->seq, pic_id, tail, IMOLA_PIC_NS);
    }
    if (stop) {
        imola_event(s, mbox, id, IMOLA_MSG_STOP_DONE, c->seq, 0, NULL, IMOLA_PIC_NS);
        c->started = false;
    }
    return IMOLA_REPLY_DONE;
}

static uint32_t imola_enc_stop(A6700Imola *s, int mbox, const uint8_t *cmd)
{
    unsigned id = cmd[8];

    if (!imola_ch_open(s, id) || !s->ch[id].started) {
        qemu_log_mask(LOG_GUEST_ERROR, "a6700-imola: stop: channel %u is not started\n", id);
        return IMOLA_REPLY_ERR;
    }
    s->ch[id].started = false;
    imola_event(s, mbox, id, IMOLA_MSG_STOP_DONE, cmd[9], 0, NULL, IMOLA_START_NS);
    return IMOLA_REPLY_DONE;
}

static void imola_command(A6700Imola *s, int ch)
{
    uint32_t area = s->core_regs[0x90 / 4] + IMOLA_HEADER;
    uint32_t buf = imola_ldl(area + 0x1c + 8 * ch);
    uint8_t cmd[IMOLA_MSG_SIZE] = { 0 };
    uint32_t reply;

    address_space_read(&address_space_memory, IMOLA_DRAM + buf, MEMTXATTRS_UNSPECIFIED, cmd, sizeof(cmd));
    /* of the commands that come with every picture, the ones of each 60th */
    if (s->logged < 64 && ((cmd[1] != IMOLA_CMD_AVAIL && cmd[1] != IMOLA_CMD_PIC && cmd[1] != 0x23) ||
                           cmd[0xc] || !(lduw_le_p(cmd + 0xa) % 60))) {
        char hex[3 * 0x24 + 1];

        for (int i = 0; i < 0x24; i++) {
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
            imola_ch_create(s, id, cmd);
            reply = id << 16;
        }
    } else if (cmd[1] == IMOLA_CMD_REMOVE) {
        s->ch_used &= ~(1u << (cmd[8] & 7));
        s->ch[cmd[8] & 7].started = false;
    } else if (cmd[1] == IMOLA_CMD_START) {
        reply = imola_enc_start(s, ch, cmd);
    } else if (cmd[1] == IMOLA_CMD_PIC) {
        reply = imola_enc_picture(s, ch, cmd);
    } else if (cmd[1] == IMOLA_CMD_STOP) {
        reply = imola_enc_stop(s, ch, cmd);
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

void a6700_imola_set_link(DeviceState *link)
{
    imola_link = link;
}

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
