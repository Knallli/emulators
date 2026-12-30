/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * ILCE-6700 CP DMA: two ARM PL080 (DDI0196 register layout [I]) at 0xF1058000 and 0xF1059000, the only model of
 * these pages.
 *
 * [O] The CP driver (0xBDA0xx..0xBDA9xx) uses IntStatus +0x00, IntTCClear +0x08, IntErrClr +0x10, the global
 * configuration +0x30 (enable bit 0, set at 0xBDA49A) and SrcAddr / DestAddr / LLI / Control / Configuration at
 * 0x100 + ch * 0x20.  Logical channel n (controller 0: 0..7, controller 1: 8..15) has its own interrupt, CP INTID
 * 378 + n (live RAM descriptors, handlers 0xBDA8D0..).  Request lines: 4 / 5 SPI transmit / receive (table
 * 0xFC0950), 8 / 9 lens UART transmit / receive.
 *
 * Bytes move when the peripheral behind a request line asks (a6700-pl080.h), a block at a time and at once; there is
 * no bus or burst timing [A].  Peripheral flow control does not run (no user seen) [U].
 *
 * [O int-rec-4] A memory-to-memory channel (flow 0) is a linked list of register loads: the CP's VFX look-table
 * driver (ddl_VfxSetMlut, 0xB96B04) copies a table from CP RAM into the ISP core 5 window at 0xF4509000.. through
 * channel 5 (items of one word, LLI chained) and waits up to 1000 ticks for the terminal-count interrupt, whose
 * handler (0xB6703A) calls the driver's callback.  Without the copy no interrupt came, the callback got -7 and the
 * movie mode change of Capcon never completed.  The whole list is copied when the channel is enabled [A: no bus
 * timing], one beat per source width, addresses stepping as the control word's increment bits say.
 */
#include "qemu/osdep.h"
#include "../arm/a6700-qemu-compat.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "system/reset.h"
#include "qemu/error-report.h"
#include "exec/memory.h"
#include "exec/address-spaces.h"
#include "a6700-pl080.h"
#include "../arm/a6700-ckpt.h"    /* state sections and arena of the boot checkpoint: after the QEMU headers */
#include "../arm/a6700-snap.h"

#define PL080_INTID0    378
#define CHANNELS        16
#define LINES           16

/* channel registers, word index */
#define C_SRC           0
#define C_DST           1
#define C_LLI           2
#define C_CTRL          3
#define C_CFG           4

#define CTRL_SWIDTH(c)  (1u << MIN(((c) >> 18) & 7, 2))
#define CTRL_DWIDTH(c)  (1u << MIN(((c) >> 21) & 7, 2))
#define CTRL_SI         (1u << 26)
#define CTRL_DI         (1u << 27)
#define CTRL_TCI        (1u << 31)
#define CFG_E           (1u << 0)
#define CFG_FLOW(c)     (((c) >> 11) & 7)
#define CFG_IE          (1u << 14)
#define CFG_ITC         (1u << 15)
#define CFG_HALT        (1u << 18)

static struct {
    uint32_t word[2][0x1000 / 4];   /* every register as written; the status registers are computed */
    uint8_t tc[2], err[2];          /* raw status, one bit per channel */
    uint8_t part[CHANNELS];         /* bytes moved of the source unit TransferSize still counts */
    uint16_t level;                 /* the interrupt lines as driven */
    uint32_t seen;                  /* channels whose first start is in the log */
} pl;

static struct {
    void (*fn)(void *opaque);
    void *opaque;
} client[LINES];

static qemu_irq pl_irq[CHANNELS];

static uint32_t *chan(int ch)
{
    return &pl.word[ch / 8][(0x100 + (ch % 8) * 0x20) / 4];
}

static unsigned masked(unsigned k, unsigned raw, uint32_t mask)
{
    unsigned m = 0;

    for (unsigned i = 0; i < 8; i++) {
        if (chan(k * 8 + i)[C_CFG] & mask) {
            m |= raw & (1u << i);
        }
    }
    return m;
}

static void irq_update(void)
{
    uint16_t level = 0;

    for (unsigned k = 0; k < 2; k++) {
        level |= (masked(k, pl.tc[k], CFG_ITC) | masked(k, pl.err[k], CFG_IE)) << (k * 8);
    }
    for (unsigned n = 0; n < CHANNELS; n++) {
        if ((level ^ pl.level) >> n & 1) {
            qemu_set_irq(pl_irq[n], level >> n & 1);
        }
    }
    pl.level = level;
}

void a6700_pl080_client(unsigned line, void (*fn)(void *opaque), void *opaque)
{
    assert(line < LINES);
    client[line].fn = fn;
    client[line].opaque = opaque;
}

/* The request line a channel listens to, or -1. */
static int line_of(const uint32_t *c)
{
    switch (CFG_FLOW(c[C_CFG])) {
    case 1:  return (c[C_CFG] >> 6) & 0xF;      /* memory to peripheral */
    case 2:  return (c[C_CFG] >> 1) & 0xF;      /* peripheral to memory */
    default: return -1;
    }
}

bool a6700_pl080_enabled(int ch)
{
    const uint32_t *c = chan(ch);

    return (pl.word[ch / 8][0x30 / 4] & 1) && (c[C_CFG] & CFG_E) && !(c[C_CFG] & CFG_HALT);
}

int a6700_pl080_channel(unsigned line, bool to_mem)
{
    for (int n = 0; n < CHANNELS; n++) {
        if (a6700_pl080_enabled(n) && CFG_FLOW(chan(n)[C_CFG]) == (to_mem ? 2 : 1) && line_of(chan(n)) == line) {
            return n;
        }
    }
    return -1;
}

uint32_t a6700_pl080_left(int ch)
{
    const uint32_t *c = chan(ch);

    if (!a6700_pl080_enabled(ch)) {
        return 0;
    }
    return (c[C_CTRL] & 0xFFF) * CTRL_SWIDTH(c[C_CTRL]) - pl.part[ch];
}

/* The end of an item: terminal count, then the next one of the list or the channel off. */
static void item_end(int ch)
{
    uint32_t *c = chan(ch), next = c[C_LLI] & ~3u;
    uint8_t item[16];

    if (c[C_CTRL] & CTRL_TCI) {
        pl.tc[ch / 8] |= 1u << (ch % 8);
    }
    pl.part[ch] = 0;
    if (!next) {
        c[C_CFG] &= ~CFG_E;
    } else if (address_space_read(&address_space_memory, next, MEMTXATTRS_UNSPECIFIED, item, 16) == MEMTX_OK) {
        for (unsigned i = 0; i < 4; i++) {
            c[i] = ldl_le_p(item + 4 * i);
        }
    } else {
        pl.err[ch / 8] |= 1u << (ch % 8);
        c[C_CFG] &= ~CFG_E;
    }
}

/* A memory-to-memory channel (flow 0) runs its whole item list at once. */
static void m2m_run(int ch)
{
    uint32_t *c = chan(ch);

    for (unsigned items = 0; a6700_pl080_enabled(ch) && items < (1u << 20); items++) {
        uint32_t ctrl = c[C_CTRL], beats = ctrl & 0xFFF;
        unsigned sw = CTRL_SWIDTH(ctrl), dw = CTRL_DWIDTH(ctrl);
        bool ok = sw == dw;             /* [U] a list that changes the width: no user seen, ends with an error */

        for (uint32_t i = 0; ok && i < beats; i++) {
            uint8_t b[4] = {};

            ok = address_space_read(&address_space_memory, c[C_SRC], MEMTXATTRS_UNSPECIFIED, b, sw) == MEMTX_OK &&
                 address_space_write(&address_space_memory, c[C_DST], MEMTXATTRS_UNSPECIFIED, b, dw) == MEMTX_OK;
            c[C_SRC] += (ctrl & CTRL_SI) ? sw : 0;
            c[C_DST] += (ctrl & CTRL_DI) ? dw : 0;
        }
        if (!ok) {
            pl.err[ch / 8] |= 1u << (ch % 8);
            c[C_CFG] &= ~CFG_E;
            break;
        }
        c[C_CTRL] &= ~0xFFFu;
        item_end(ch);
    }
    irq_update();
}

bool a6700_pl080_move(int ch, uint8_t *b, uint32_t len)
{
    uint32_t *c = chan(ch), ctrl = c[C_CTRL];
    bool to_mem = CFG_FLOW(c[C_CFG]) == 2;
    unsigned sw = CTRL_SWIDTH(ctrl), mw = to_mem ? CTRL_DWIDTH(ctrl) : sw;
    unsigned pw = to_mem ? sw : CTRL_DWIDTH(ctrl);
    bool inc = ctrl & (to_mem ? CTRL_DI : CTRL_SI);
    uint32_t *addr = &c[to_mem ? C_DST : C_SRC], left = a6700_pl080_left(ch), step;
    bool ok = true;

    if (!left) {
        return false;
    }
    len = MIN(len, left);
    step = inc ? len : mw;
    for (uint32_t i = 0; ok && i < len; i += step) {
        ok = address_space_rw(&address_space_memory, *addr, MEMTXATTRS_UNSPECIFIED, b + i, MIN(step, len - i),
                              to_mem) == MEMTX_OK;
        if (inc) {
            *addr += MIN(step, len - i);
        }
    }
    if (!ok) {
        pl.err[ch / 8] |= 1u << (ch % 8);
        c[C_CFG] &= ~CFG_E;
        irq_update();
        return false;
    }
    left -= len;
    c[C_CTRL] = (ctrl & ~0xFFFu) | DIV_ROUND_UP(left, sw);
    pl.part[ch] = DIV_ROUND_UP(left, sw) * sw - left;
    /* nothing left that the peripheral's width could still take (an odd byte is dropped [A]) */
    if (left < pw) {
        c[C_CTRL] &= ~0xFFFu;
        item_end(ch);
        irq_update();
    }
    return true;
}

static uint64_t pl_read(void *opaque, hwaddr off, unsigned size)
{
    unsigned k = off >> 12, r = off & 0xFFC, v = 0;

    switch (r) {
    case 0x00: return masked(k, pl.tc[k], CFG_ITC) | masked(k, pl.err[k], CFG_IE);
    case 0x04: return masked(k, pl.tc[k], CFG_ITC);
    case 0x0C: return masked(k, pl.err[k], CFG_IE);
    case 0x14: return pl.tc[k];
    case 0x18: return pl.err[k];
    case 0x1C:
        for (unsigned i = 0; i < 8; i++) {
            v |= (chan(k * 8 + i)[C_CFG] & CFG_E) << i;
        }
        return v;
    default:   return pl.word[k][r / 4];
    }
}

static void pl_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    unsigned k = off >> 12, r = off & 0xFFC;
    bool cfg = r >= 0x100 && r < 0x200 && (r & 0x1F) == C_CFG * 4;
    unsigned n = k * 8 + ((r - 0x100) / 0x20 & 7);
    int line;

    switch (r) {
    case 0x08:
        pl.tc[k] &= ~val;
        break;
    case 0x10:
        pl.err[k] &= ~val;
        break;
    default:
        line = cfg ? line_of(chan(n)) : -1;     /* the line the channel had before */
        pl.word[k][r / 4] = val;
        if (!cfg) {
            if (r == 0x30) {
                irq_update();
            }
            return;
        }
        if (val & CFG_E) {
            line = line_of(chan(n));
            if (!(pl.seen >> n & 1)) {
                pl.seen |= 1u << n;
                error_printf("a6700-pl080: channel %u first start: src 0x%x dst 0x%x lli 0x%x control 0x%x "
                             "config 0x%x\n", n, chan(n)[C_SRC], chan(n)[C_DST], chan(n)[C_LLI], chan(n)[C_CTRL],
                             (unsigned)val);
            }
        }
        irq_update();
        if ((val & CFG_E) && CFG_FLOW(val) == 0) {
            m2m_run(n);
        }
        if (line >= 0 && client[line].fn) {
            client[line].fn(client[line].opaque);
        }
        return;
    }
    irq_update();
}

static const MemoryRegionOps pl_ops = {
    .read = pl_read,
    .write = pl_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void pl_reset(void *opaque)
{
    uint32_t seen = pl.seen;

    memset(&pl, 0, offsetof(__typeof__(pl), level));
    pl.seen = seen;
    irq_update();
}

void a6700_pl080_create(MemoryRegion *sysmem, DeviceState *gic)
{
    MemoryRegion *mr = g_new0(MemoryRegion, 1);

    for (unsigned n = 0; n < CHANNELS; n++) {
        pl_irq[n] = qdev_get_gpio_in(gic, PL080_INTID0 + n - 32);
    }
    memory_region_init_io(mr, NULL, &pl_ops, NULL, "cp-pl080", 0x2000);
    memory_region_add_subregion_overlap(sysmem, A6700_PL080_BASE, mr, 1);
    a6700_snap_register("cp-pl080", 0, &pl, sizeof(pl));
    qemu_register_reset(pl_reset, NULL);
    error_printf("sony-a6700-cp: PL080 x2 0x%llx, INTIDs %u..%u\n", (unsigned long long)A6700_PL080_BASE,
                 PL080_INTID0, PL080_INTID0 + CHANNELS - 1);
}
