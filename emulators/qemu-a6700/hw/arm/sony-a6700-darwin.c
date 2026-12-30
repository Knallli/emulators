/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * sony-a6700-darwin: the ILCE-6700 Darwin sub-MCU (power/system controller, Cortex-M3) running
 * the real darwin_core.bin, linked to the AP's SIO channel 0 (E6700011, opt-in research machine).
 *
 * Run it as its own process (qemu-system-aarch64 -M sony-a6700-darwin,...); the AP machine
 * (sony-a6700 darwin-link=<chardev id>) is the SIO master on the other end of a socket chardev.
 * Labels: [O] observed in a6700 bytes (darwin_core.bin, sha256 e4b4b5f1...ad27, or the AP loader),
 * [O harness] observed in the unicorn trace of darwin_core.bin (prism-research tmp/darwin-plan,
 * record_darwin.md), [I] inference (FM3-family register semantics), [A] assumption, [W] upstream
 * lead.  Every block the firmware touches before its first SIO exchange is listed in dw_blocks;
 * any other access, and any access a block does not model, is a REFUSE: one line on stderr,
 * then the run is stopped (fail-closed, nothing invented).
 *
 * Firmware facts [O]: 0x38320 bytes, linked at 0x4200 (vector table: SP 0x200026D0, reset
 * 0x45ED); it never writes VTOR (the absent boot block at 0x0..0x41FF sets it on the camera
 * [I]), so the model starts with VTOR = 0x4200.  SRAM 0x20000000..0x20003FFF (range check
 * 0x4E58..0x4E64).  System clock 40 MHz [I: MFS baud formula literal 0x02625A00 at 0xB824];
 * the dual timer at 0x40015000 (SP804 layout [I]) runs at 5 MHz [I: ticks / 5 = us, 0xAB90],
 * interrupt NVIC 14 (enable 0x4000 at 0x1ACE2, handler 0x1AE97 reads IRQ14MON 0x4003104C).
 * The AP link: MFS5 (0x40038500) in CSIO slave mode with 128-byte FIFOs; NVIC 21 = RX
 * (handler 0xBB47), 22 = TX (handler 0xBBF3) [O channel table 0x39628 entry 1].
 */
#include "qemu/osdep.h"
#include "a6700-qemu-compat.h"
#include "qapi/error.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qemu/units.h"
#include "qemu/host-utils.h"
#include "hw/boards.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#if A6700_QEMU_11
#include "hw/core/qdev-clock.h"
#else
#include "hw/qdev-clock.h"
#endif
#include "hw/arm/armv7m.h"
#include "target/arm/cpu-qom.h"
#include "chardev/char-fe.h"
#include "migration/blocker.h"
#include "qemu/notify.h"
#include "system/system.h"
#include "system/runstate.h"
#include "system/reset.h"
#include "exec/address-spaces.h"
#include "../misc/a6700-sio.h"
#include "a6700-ckpt.h"    /* state sections and arena of the boot checkpoint: after the QEMU headers */
#include "a6700-timebase.h"
#include "a6700-snap.h"

#define TYPE_SONY_A6700_DARWIN_MACHINE MACHINE_TYPE_NAME("sony-a6700-darwin")

typedef struct SonyA6700DarwinState {
    MachineState parent_obj;
    char *image;   /* darwin-image [param] */
    char *link;    /* darwin-link [harness] */
    char *adc;     /* darwin-adc [param] */
    char *pins;    /* darwin-pins [param] */
    char *link_cp; /* darwin-link-cp [harness], plan AR: the CP's second link */
    A6700Timebase tb;   /* M1 lockstep time base, off by default (timebase-quantum-ns) */
} SonyA6700DarwinState;

#define DW_IMAGE_SIZE   0x38320u     /* [O] darwin_core.bin */
#define DW_IMAGE_BASE   0x4200u      /* [O] link base, vector table */
#define DW_FLASH_BASE   0x0u         /* FM3 main flash starts at 0 [W]; 0..0x41FF (boot block) is not in the image: erased [A] */
#define DW_FLASH_END    0x40000u     /* [A] 256 KiB flash */
#define DW_SRAM_BASE    0x20000000u
#define DW_SRAM_SIZE    0x4000u      /* [O] 0x4E58..0x4E64 */
#define DW_IO_BASE      0x40000000u
#define DW_IO_SIZE      0x100000u
#define DW_SYSCLK_HZ    40000000u    /* [I] */
#define DW_TIMER_HZ     5000000u     /* [I] */
#define DW_NUM_IRQ      48           /* [I] FM3 IRQ0..IRQ47 */
#define DW_IRQ_DTIM     14           /* [O] */
#define DW_IRQ_MFS5_RX  21           /* [O] */
#define DW_IRQ_MFS5_TX  22           /* [O] */
#define DW_IRQ_ADC0     25           /* [O] handler 0x5E61, unit 0 */
#define DW_FIFO         128          /* [O] 128-byte frames, FBYTE2 = 0x80 */
#define DW_ADC_FIFO     16           /* [I] FM3 scan FIFO depth */
#define DW_IRQ_MFS3     18           /* [O] channel table 0x37DE8 (MFS3 entry): IRQ byte +8 = 18 */
#define DW_I2C_FIFO     16           /* [I] FM3 MFS FIFO depth */
#define DW_I2C_SLAVE    0x6B         /* [O] slave 7-bit address of the I2C driver (E6700011 decode) */
#define DW_POWER_STATE  0x200026D4u  /* [O] Darwin power state: 0 Init, 1 Seton, 2 On (E6700011) */
#define DW_LOG_MAX      16

/* test-block-begin: darwin-fm3-core */
/*
 * plan X (model X1): the MFS5 CSIO slave and the EXTI register rules as pure C, so that the answer and the apply of
 * an XFER share one shift (csio_shift) and tests/test_a6700_darwin_fm3.py compiles this block alone (no QEMU type).
 * Sources: CM = FM3 Peripheral Manual Communication Macro Part, Doc. 002-04843 Rev. *C; MP = FM3 Family Peripheral
 * Manual Main Part, Doc. 002-05586 Rev. *C; page numbers are PDF pages (printed page = PDF page - 2). [W] manual,
 * [O] firmware evidence, [I] inference, [A] assumption.
 */
#define DW_CSIO_REGS    0x100       /* [W MP 1.19 p.711] the MFS block: 0x100 bytes; CSIO registers +0x00..+0x1F */
#define DW_BAUD_NS      25          /* [A] idle count: 8 baud clocks of (BGR + 1) MFS clocks, 40 MHz = 25 ns */
#define DW_EXTI_CH      32          /* [W MP §4 p.427] INT00..INT31 */
#define DW_EXTI_PULSE_PORT 16       /* input word 16: not a GPIO port, the signal of a pad whose pin is unknown */
static bool dw_int00_level;         /* INT00_2, driven by darwin-shutter */

typedef struct DwCsio {
    uint8_t reg[DW_CSIO_REGS];      /* SMR +0x00, SCR +0x01, ESCR +0x04, SSR +0x05, BGR +0x0C/+0x0D, FCR0 +0x14,
                                       FCR1 +0x15, FBYTE1 +0x18, FBYTE2 +0x19 [W CM Table 5-2 p.114] */
    uint8_t txf[DW_FIFO], rxf[DW_FIFO];    /* FIFO1 (transmit) and FIFO2 (receive) [W CM p.128] */
    unsigned tx_n, rx_n;
    bool fm3;                       /* darwin-mfs-fm3: the CM rules below; =off: the pre-X.1 model */
    bool idle;                      /* idle detection fired [W CM p.120] */
    bool draining;                  /* the threshold was reached and FIFO2 is being read: RDRF stays until empty */
    bool shifting;                  /* plan Y.2: a character is between its start (TDR pop) and its end (RX push) */
    bool escr_logged, fsetld_logged;
} DwCsio;

/* SCR: UPCL 7, MS 6, SPI 5, RIE 4, TIE 3, TBIE 2, RXE 1, TXE 0 [W CM p.113-114]. FCR0: FLST 6, FLD 5, FSET 4,
 * FCL2 3, FCL1 2, FE2 1, FE1 0 [W CM p.128]. FCR1: FLSTE 4, FRIIE 3, FDRQ 2, FTIE 1, FSEL 0 [W CM p.127]. */
static bool csio_fe1(const DwCsio *c) { return c->reg[0x14] & 0x01; }
static bool csio_fe2(const DwCsio *c) { return c->reg[0x14] & 0x02; }

/* [I FM3 MFS CSIO] slave enable: SMR mode 2 (CSIO), SCR MS, RXE and TXE (the enable state of J.1) */
static bool csio_slave_on(const DwCsio *c)
{
    return (c->reg[0x00] & 0xE0) == 0x40 && (c->reg[0x01] & 0x40) && (c->reg[0x01] & 0x03) == 0x03;
}

/* RX threshold: FBYTE2 with FIFO2 enabled, else one character [W CM p.120 RDRF, p.128 FBYTE] */
static unsigned csio_trigger(const DwCsio *c)
{
    return (csio_fe2(c) && c->reg[0x19]) ? c->reg[0x19] : 1;
}

/* RDRF [W CM p.120]: the threshold is reached, or idle detection fired with characters held. A threshold-set RDRF
 * stays until FIFO2 is read empty [A]: the I2C ISR 0xBF32 reads RDR while RDRF is set and expects FBYTE2 bytes [O] */
static bool csio_rdrf(const DwCsio *c)
{
    return c->rx_n >= csio_trigger(c) || (c->fm3 && (c->idle || c->draining) && c->rx_n);
}

/* idle detection counts [W CM p.120, p.127]: FRIIE, FIFO2 on, characters held but fewer than the threshold */
static bool csio_idle_wanted(const DwCsio *c)
{
    return c->fm3 && (c->reg[0x15] & 0x08) && csio_fe2(c) && c->rx_n > 0 && c->rx_n < csio_trigger(c);
}

/* 8 baud clocks [W CM p.120] of BGR + 1 MFS clocks [A] (BGR0 +0x0C, BGR1 +0x0D [A]) */
static unsigned csio_idle_ticks(const DwCsio *c)
{
    return 8u * ((c->reg[0x0C] | (c->reg[0x0D] << 8)) + 1u);
}

/* TDRE and TBI: no transmit data held [W CM p.85: the FIFO interrupt occurs when it holds no data]; TBI also waits
 * for the character in the shift register to end [W CM p.84-87, plan Y.2: after the last bit] */
static bool csio_tdre(const DwCsio *c) { return c->tx_n == 0; }
static bool csio_tbi(const DwCsio *c) { return c->tx_n == 0 && !c->shifting; }

/* UPCL [W CM p.113]: the CSIO state is initialised, all interrupt factors (ORE) cleared; the FIFO contents are kept
 * [A: the CM does not say they are cleared].  With the transmit FIFO disabled, the one held byte is the TDR, which the
 * initial state leaves empty (TDRE = 1) [I]: the capture event path resets an armed DMA transfer (TDR loaded)
 * and arms an 8-byte header, which must start with its own first byte. */
static void csio_upcl(DwCsio *c)
{
    c->reg[0x05] &= ~0x08;
    c->idle = false;
    if (!csio_fe1(c)) {
        c->tx_n = 0;
    }
}

/* One received character [W CM Fig 2-2 p.81, Fig 2-4 p.83, p.119 ORE]. FIFO2 on: a character that arrives with the
 * FIFO full sets ORE, clears FE2 and is dropped. FIFO2 off: a character that arrives while RDRF = 1 sets ORE and is
 * dropped. While ORE is set, characters are dropped until SSR REC clears it. */
static void csio_rx_char(DwCsio *c, uint8_t v, uint32_t *lost)
{
    if (!c->fm3) {                  /* =off: the pre-X.1 model, overrun only past DW_FIFO bytes */
        if (c->rx_n < DW_FIFO) {
            c->rxf[c->rx_n++] = v;
            c->idle = false;
        } else {
            c->reg[0x05] |= 0x08;
            (*lost)++;
        }
        return;
    }
    if (c->reg[0x05] & 0x08) {
        (*lost)++;
        return;
    }
    if (csio_fe2(c)) {
        if (c->rx_n < DW_FIFO) {
            c->rxf[c->rx_n++] = v;
            c->idle = false;
            return;
        }
        c->reg[0x05] |= 0x08;       /* ORE [W CM p.119] */
        c->reg[0x14] &= ~0x02;      /* FIFO2 disabled by the overrun [W CM p.119] */
        (*lost)++;
        return;
    }
    if (c->rx_n == 0) {
        c->rxf[c->rx_n++] = v;
        c->idle = false;
        return;
    }
    c->reg[0x05] |= 0x08;
    (*lost)++;
}

/* One byte shifted out of FIFO1: 0xFF past the FIFO [A: the CM does not define the underrun value]. FDRQ is set when
 * the transmit FIFO runs empty [W CM p.85]. */
static uint8_t csio_tx_char(DwCsio *c, uint32_t *under)
{
    uint8_t v;

    if (!c->tx_n) {
        (*under)++;
        return 0xFF;
    }
    v = c->txf[0];
    c->tx_n--;
    memmove(c->txf, c->txf + 1, c->tx_n);
    if (!c->tx_n && c->fm3 && csio_fe1(c)) {
        c->reg[0x15] |= 0x04;
    }
    return v;
}

/*
 * plan Y.2: one character's start (its TX byte leaves TDR, the shift register takes it) and end (the AP byte enters
 * FIFO2). Per character, the start of character k comes before its end, as the Darwin apply schedules them; RX and TX
 * are separate FIFOs, so the order only fixes when TBI and the interrupt lines move.
 */
static uint8_t csio_char_start(DwCsio *c, uint32_t *under)
{
    c->shifting = true;
    return csio_tx_char(c, under);
}

static void csio_char_end(DwCsio *c, uint8_t v, uint32_t *lost)
{
    c->shifting = false;
    csio_rx_char(c, v, lost);
}

/*
 * plan AV: the slave is disabled (SCR RXE = 0 and TXE = 0, or UPCL) while a per-character frame runs, ev events in. The
 * manual stops the current transmission and reception immediately [W CM p.113, p.115], so the frame stops at that guest
 * time. The characters before ev / 2 are complete and stay as sent and received. The character in progress (ev odd) is
 * dropped: its TX byte already left TDR, nothing enters FIFO2 [I]. The master reads 0xFF for it and for every later
 * character, the SOT output sits high [I]; the partial bits of the dropped character are not rebuilt [A]. ans holds the
 * answer so far and is completed here.
 */
static void csio_frame_cut(DwCsio *c, unsigned ev, unsigned n, uint8_t *ans)
{
    unsigned k = ev / 2;

    c->shifting = false;
    if (k < n) {
        memset(ans + k, 0xFF, n - k);
    }
}

/*
 * One AP frame through the slave (plan U shared path, plan X.1): the n bytes in enter RX, the n bytes out are shifted
 * from TX. With the slave off nothing moves and the reply is 0xFF [A]. The answer shifts a copy of the state, the apply
 * (at the stamp) and the =off path shift the real state with this function, so they cannot diverge. The per-character
 * apply (plan Y.2) calls the same two functions at its events.
 */
static void csio_shift(DwCsio *c, const uint8_t *in, unsigned n, uint8_t *out, uint32_t *lost, uint32_t *under)
{
    *lost = 0;
    *under = 0;
    if (!csio_slave_on(c)) {
        memset(out, 0xFF, n);
        return;
    }
    for (unsigned i = 0; i < n; i++) {
        out[i] = csio_char_start(c, under);
        csio_char_end(c, in[i], lost);
    }
}

/* TDR write into FIFO1: false when the FIFO is full. FDRQ is cleared when data arrives [W CM p.85]. */
static bool csio_tdr_write(DwCsio *c, uint8_t v)
{
    if (c->tx_n >= DW_FIFO) {
        return false;
    }
    c->txf[c->tx_n++] = v;
    c->reg[0x15] &= ~0x04;
    return true;
}

/* RDR read from FIFO2: the idle count restarts [W CM p.120] */
static uint8_t csio_rdr_read(DwCsio *c, bool *empty)
{
    uint8_t v = 0;

    *empty = c->rx_n == 0;
    if (c->rx_n) {
        bool held = c->draining || c->rx_n >= csio_trigger(c);

        v = c->rxf[0];
        c->rx_n--;
        memmove(c->rxf, c->rxf + 1, c->rx_n);
        c->draining = held && c->rx_n;
    }
    c->idle = false;
    return v;
}

/* A register byte read. SSR: REC reads 0, ORE is stored, RDRF / TDRE / TBI are computed. FBYTE1 and FBYTE2 read the
 * held counts [W CM p.128-132]. */
static uint8_t csio_read_byte(const DwCsio *c, unsigned r)
{
    switch (r) {
    case 0x05:
        return (c->reg[0x05] & 0x08) | (csio_rdrf(c) ? 0x04 : 0) | (csio_tdre(c) ? 0x02 : 0) |
               (csio_tbi(c) ? 0x01 : 0);
    case 0x18:
        return c->tx_n;
    case 0x19:
        return c->rx_n;
    default:
        return c->reg[r];
    }
}

/*
 * A register byte written [W CM §5.1-5.8 p.113-133]. Returns false for a write the model does not implement (FCR1
 * FSEL = 1, FIFO2 transmit). TDR and RDR are csio_tdr_write and csio_rdr_read.
 */
static bool csio_write_byte(DwCsio *c, unsigned r, uint8_t b)
{
    switch (r) {
    case 0x01:                                  /* SCR */
        if (!c->fm3) {                          /* =off: bit 2 read as CRE (pre-X.1) */
            if (b & 0x04) {
                c->reg[0x05] &= ~0x08;
            }
            c->reg[0x01] = b & 0x7B;
            return true;
        }
        if (b & 0x80) {
            csio_upcl(c);
        }
        c->reg[0x01] = b & 0x7F;
        return true;
    case 0x04:                                  /* ESCR: L2:L0 = 000 is the 8-bit length [W CM p.122] */
        if (c->fm3 && (b & 0x07) && !c->escr_logged) {
            c->escr_logged = true;
            error_printf("sony-a6700-darwin: mfs5 ESCR 0x%02x: only the 8-bit data length is modelled "
                         "[A]\n", b);
        }
        c->reg[0x04] = b;
        return true;
    case 0x05:                                  /* SSR: REC (bit 7) clears ORE, the other bits are read only */
        if (c->fm3 && (b & 0x80)) {
            c->reg[0x05] &= ~0x08;
        }
        return true;
    case 0x14:                                  /* FCR0: FCL reads 0 and resets the FIFO, FLST reads 0 */
        if (c->fm3 && (b & 0x30) && !c->fsetld_logged) {
            c->fsetld_logged = true;
            error_printf("sony-a6700-darwin: mfs5 FCR0 FSET/FLD re-transmit pointer is not modelled "
                         "[A]\n");
        }
        if (b & 0x04) {
            c->tx_n = 0;
        }
        if (b & 0x08) {
            c->rx_n = 0;
            c->idle = false;
            c->draining = false;
        }
        c->reg[0x14] = b & 0x33;
        if ((b & 0x04) && c->fm3 && csio_fe1(c)) {
            c->reg[0x15] |= 0x04;               /* FIFO1 empty: FDRQ [W CM p.85] */
        }
        return true;
    case 0x15:                                  /* FCR1: FSEL 0 only; FDRQ is set by the hardware [W CM p.129, plan Y.2.4] */
        if (b & 0x01) {
            return false;
        }
        if (c->fm3) {
            c->reg[0x15] = (b & 0x1A) | (c->reg[0x15] & 0x04);
        } else {
            c->reg[0x15] = b & 0x1E;
        }
        return true;
    case 0x18:                                  /* FBYTE1: count, read only */
        return true;
    case 0x19:                                  /* FBYTE2: RX threshold on write [W CM p.128-132] */
        c->reg[0x19] = b;
        return true;
    default:                                    /* SMR, SCR bits already handled, BGR, the rest stored */
        c->reg[r] = b;
        return true;
    }
}

/* RX interrupt: RIE and (RDRF or ORE) [W CM p.115]; =off: RIE and RDRF (pre-X.1) */
static bool csio_rx_irq(const DwCsio *c)
{
    bool rie = c->reg[0x01] & 0x10, ore = c->fm3 && (c->reg[0x05] & 0x08);

    return rie && (csio_rdrf(c) || ore);
}

/* TX interrupt: TIE and TDRE, TBIE and TBI, FTIE and FDRQ [W CM p.115, p.85]; =off: TIE and an empty FIFO (pre-X.1) */
static bool csio_tx_irq(const DwCsio *c)
{
    uint8_t scr = c->reg[0x01], fcr1 = c->reg[0x15];

    if (!c->fm3) {
        return (scr & 0x08) && c->tx_n == 0;
    }
    return ((scr & 0x08) && csio_tdre(c)) || ((scr & 0x04) && csio_tbi(c)) ||
           ((fcr1 & 0x02) && (fcr1 & 0x04));
}

/*
 * EXTI 0x40030000 [W MP §4.1-4.7 p.427-435]: ENIR +0x00, EIRR +0x04 (read only), EICL +0x08, ELVR +0x0C (INT00..15),
 * ELVR1 +0x10 (INT16..31), NMIRR +0x14, NMICL +0x18. Two bits per channel where the field is LB:LA at 2n+1:2n.
 */
typedef struct DwExti {
    uint32_t enir, eirr;
    uint32_t elvr[2];               /* [W MP p.430-431] LB:LA 00 L level, 01 H level, 10 rising, 11 falling */
    uint32_t eintns[2];             /* EPFR06 (INT00..15) and EPFR15 (INT16..31): EINTnS at 2n+1:2n [W MP p.539-542] */
    uint32_t unk_logged;            /* per channel: the "pin unknown" line was printed */
    uint8_t lvl[DW_EXTI_CH];        /* last sampled level of INTxx; 0xFF = not sampled (the edge reference) */
} DwExti;

/*
 * (INTnn, EINTnS) -> pin. Two firmware tables give the pin of each channel that is left at EINTnS 00 or 01: the EPFR
 * setup list at 0x369DC (12-byte entries: pin code at +0, channel at +4, bit-band address of EINTnS at +8; channels
 * 1..19, 24, 28, 31), whose writer stores (halfword at +6) + 1 = 1 for every entry [O]; and the reply pin table 0x39240
 * (8-byte entries: pin code at +4, channel at +6; channels 6..8, 10, 11, 13..15, 18, 19, 23..26, 28, 31) [O]. The pin
 * code is 0x80 * port + 4 * pin (the PDIR bit-band offset, [O, 0x536E]). EINTnS 01 reads as 00 [W MP p.542], so these
 * pins are INTnn_0. The EPFR06 bit 0/1 writer at 0x5668 sets EINT00S to 0 (0x15932) or 3 (0x594A) [O]; channel 0 has no
 * pin in either table. INTnn_1 and INTnn_2 (EINTnS 10 and 11) and the channels without an entry are unknown [U]
 * (the package is not the data sheet's MB9A100A).
 */
static const struct DwExtiPin {
    uint8_t ch, port, pin;
} dw_exti_alt0[] = {
    { 1, 0x2, 0x5 }, { 2, 0x2, 0x6 }, { 3, 0x2, 0x7 }, { 4, 0x2, 0x8 }, { 5, 0x2, 0x9 }, { 6, 0x2, 0xA },
    { 7, 0x2, 0xB }, { 8, 0x3, 0x0 }, { 9, 0x3, 0x1 }, { 10, 0x3, 0x2 }, { 11, 0x3, 0x3 }, { 12, 0x3, 0xC },
    { 13, 0x3, 0xD }, { 14, 0x3, 0xE }, { 15, 0x3, 0xF }, { 16, 0x6, 0x0 }, { 17, 0x6, 0x1 }, { 18, 0x6, 0x2 },
    { 19, 0x6, 0x3 }, { 23, 0x6, 0x7 }, { 24, 0x5, 0x9 }, { 25, 0x5, 0xA }, { 26, 0x5, 0xB }, { 28, 0x5, 0xD },
    { 31, 0x0, 0xD },
};

static unsigned exti_field(const uint32_t *w, unsigned ch)
{
    return (w[ch >> 4] >> (2 * (ch & 15))) & 3;
}

static bool exti_pin(unsigned ch, unsigned alt, unsigned *port, unsigned *pin)
{
    if (ch == 0 && alt == 3) {          /* INT00_2: the shutter's position pulse (darwin-shutter) [A] */
        *port = DW_EXTI_PULSE_PORT;
        *pin = 0;
        return true;
    }
    if (alt > 1) {
        return false;
    }
    for (unsigned i = 0; i < sizeof(dw_exti_alt0) / sizeof(dw_exti_alt0[0]); i++) {
        if (dw_exti_alt0[i].ch == ch) {
            *port = dw_exti_alt0[i].port;
            *pin = dw_exti_alt0[i].pin;
            return true;
        }
    }
    return false;
}

/* routing changed (EPFR write): the edge reference is re-sampled [W MP p.541-542] */
static void exti_routing_changed(DwExti *e)
{
    memset(e->lvl, 0xFF, sizeof(e->lvl));
}

/*
 * Input sample (every pad change and every EXTI or EPFR write). inp[port] is the digital level of the port's pins.
 * Level detection holds EIRR while the level is active (EICL clears it, the next sample sets it again) [W MP p.429-430].
 * Edges latch on the transition from the last sampled level. A channel whose pin is unknown has no input and logs
 * once while enabled [U, fail-visible].
 */
static void exti_sample(DwExti *e, const uint16_t inp[16])
{
    for (unsigned ch = 0; ch < DW_EXTI_CH; ch++) {
        uint32_t bit = 1u << ch;
        unsigned port = 0, pin = 0, cur, prev, mode, alt = exti_field(e->eintns, ch);

        if (!exti_pin(ch, alt, &port, &pin)) {
            if ((e->enir & bit) && !(e->unk_logged & bit)) {
                e->unk_logged |= bit;
                error_printf("sony-a6700-darwin: darwin-exti: INT%u alternative %u pin unknown [U] (the "
                             "channel sees no input)\n", ch, alt);
            }
            continue;
        }
        cur = (inp[port] >> pin) & 1;
        prev = e->lvl[ch];
        mode = exti_field(e->elvr, ch);
        if ((mode == 0 && !cur) || (mode == 1 && cur) || (mode == 2 && prev == 0 && cur) ||
            (mode == 3 && prev == 1 && !cur)) {
            e->eirr |= bit;
        }
        e->lvl[ch] = cur;
    }
}

/*
 * NVIC line of INTxx [I: firmware stub table at word 0x433C + 4n; the manual's Table 1-2 does not describe this part's
 * IRQ 4..8, 11 and 41]: INT01..05 -> IRQ4..8 (one stub each), INT00/06/07 -> IRQ12, INT08..15 -> IRQ13,
 * INT16..23 -> IRQ11, INT24..31 -> IRQ41 [O stubs 0x675E..0x67A2 and their channel masks]. IRQCMODE does not move
 * them. RCINTSEL (single channels to IRQ3..10) is refused when non-zero, so no channel is moved elsewhere.
 */
static unsigned exti_line_of(unsigned ch)
{
    if (ch >= 1 && ch <= 5) {
        return ch + 3;
    }
    if (ch < 8) {
        return 12;
    }
    if (ch < 16) {
        return 13;
    }
    return ch < 24 ? 11 : 41;
}

/* IRQnnMON batch of a line [W MP §1.20 p.711-716]: bit k = the k-th channel of the line with ENIR and EIRR set */
static uint32_t exti_batch(const DwExti *e, unsigned line)
{
    uint32_t pend = e->enir & e->eirr;
    uint32_t batch = 0;
    unsigned k = 0;

    for (unsigned ch = 0; ch < 32; ch++) {
        if (exti_line_of(ch) == line) {
            batch |= ((pend >> ch) & 1) << k++;
        }
    }
    return batch;
}

static bool exti_line(const DwExti *e, unsigned line)
{
    return exti_batch(e, line) != 0;
}

static uint32_t exti_reg_read(const DwExti *e, uint32_t reg)
{
    switch (reg) {
    case 0x00: return e->enir;
    case 0x04: return e->eirr;
    case 0x08: return 0xFFFFFFFFu;              /* EICL reads 1 [W MP p.429] */
    case 0x0C: return e->elvr[0];
    case 0x10: return e->elvr[1];
    case 0x14: return 0;                        /* NMIRR: the NMI pin is not modelled [U] */
    default:   return 1;                        /* NMICL reads 1 [W MP p.433] */
    }
}

static void exti_reg_write(DwExti *e, uint32_t reg, uint32_t v)
{
    switch (reg) {
    case 0x00: e->enir = v; break;
    case 0x08: e->eirr &= v; break;             /* write 0 clears the factor, write 1 has no effect [W MP p.429] */
    case 0x0C: e->elvr[0] = v; break;
    case 0x10: e->elvr[1] = v; break;
    default:   break;                           /* EIRR is read only; NMI is not modelled */
    }
}

/*
 * plan Z.1 (model X6): one generic MFS core per channel ch0..ch7 at 0x40038000 + 0x100 * ch [W MP ch.8 p.711]. The mode is
 * SMR.MD [W CM p.254]: 000 UART normal and 001 UART multiprocessor (TX to a per-channel log line, RX from an optional
 * input, else an idle line), 010 CSIO (master with SCR.MS = 0 and its internal clock, slave with MS = 1, the rules above),
 * 011 LIN (refused on enable [A]), 100 I2C master. The FIFOs, FBYTE and the FCR rules are the CSIO rules in every mode. One
 * character time (mfs_char_ns) and one pair of interrupt factors (mfs_irq_lines) serve every mode. A bit is (BGR + 1) MFS
 * clocks [A, DW_BAUD_NS].
 */
#define DW_MFS_CH       8           /* [W MP p.711] MFS ch.0..ch.7 */
#define DW_MFS_LINE     96          /* [A] UART TX log line: flushed at LF or when full */
#define DW_MFS_LOG      16          /* [A] per-kind log bound */
#define DW_I2C_SLOTS    8           /* [A] bus device slots */
#define DW_I2C_BITS     9           /* [A] one byte = 8 data bits and the ACK slot, 9 bit times [task Z.1 5] */
#define DW_MFS_MODE_UART    0
#define DW_MFS_MODE_UART_MP 1
#define DW_MFS_MODE_CSIO    2
#define DW_MFS_MODE_LIN     3
#define DW_MFS_MODE_I2C     4

/* How the glue reaches a channel (R4): the generic core, the pre-Z.1 MFS3 I2C model, stored with guards, or refused. */
enum { MFS_REFUSE, MFS_CORE, MFS_LEGACY_I2C, MFS_STORE };

/* I2C register bits, byte offsets from the channel base: IBCR +0x01 [W CM p.247-253], IBSR +0x04 [W CM p.256-261],
 * ISMK +0x11 [W CM p.269], ISBA +0x10 [W CM p.270]. IBSR and SSR share the 16-bit register at +0x04. */
#define IBCR_MSS    0x80            /* master/slave select, write 0 with INT = 1 generates a STOP [CM p.247-248] */
#define IBCR_ACT    0x40            /* read: ACT; write: SCC (iteration start, repeated START) [CM p.248-249] */
#define IBCR_ACKE   0x20            /* acknowledge enable [CM p.249] */
#define IBCR_WSEL   0x10            /* wait selection [CM p.250] */
#define IBCR_CNDE   0x08            /* condition (START/STOP) interrupt enable [CM p.250] */
#define IBCR_INTE   0x04            /* interrupt enable [CM p.250] */
#define IBCR_BER    0x02            /* bus error [CM p.251] (never set: no bus error source is modelled [A]) */
#define IBCR_INT    0x01            /* interrupt flag: set after each byte, cleared by a written 0 [CM p.251-253] */
#define IBSR_FBT    0x80            /* first byte [CM p.256] */
#define IBSR_RACK   0x40            /* acknowledge flag, 1 = NACK [CM p.256] */
#define IBSR_RSA    0x20            /* reserved address [CM p.257] */
#define IBSR_TRX    0x10            /* data direction, 1 = transmit [CM p.258] */
#define IBSR_AL     0x08            /* arbitration lost: never set (single master [A]) */
#define IBSR_RSC    0x04            /* iteration start check [CM p.259] */
#define IBSR_SPC    0x02            /* stop condition check [CM p.259-260] */
#define IBSR_BB     0x01            /* bus busy [CM p.260] */
#define ISMK_EN     0x80            /* interface enable, 1 = enabled [CM p.269] */
#define ISBA_SAEN   0x80            /* slave address enable [CM p.270] */

/* Per-channel state beyond the registers and FIFOs (DwCsio). */
typedef struct DwMfsX {
    uint8_t sh;                     /* the byte in the shift register: a TX character or an I2C byte */
    uint8_t a7;                     /* I2C: 7-bit address of the transfer */
    bool go;                        /* I2C: a queued byte may start (START, repeated START, or INT acknowledged) */
    bool rd;                        /* I2C: the transfer is a master receive */
    bool addressed;                 /* I2C: the device ACKed the address */
    bool nack_rest;                 /* I2C: a NACK: the rest of the transfer is NACKed [A] */
    unsigned line_n;                /* UART: TX log line length */
    char line[DW_MFS_LINE + 1];
} DwMfsX;

typedef struct DwMfs {
    DwCsio csio;                    /* registers and FIFOs (the rules depend on SMR.MD) */
    DwMfsX x;
} DwMfs;

/*
 * I2C bus device interface (Z.1): an address maps to one device's ops. start() answers the address byte (true = ACK),
 * write() takes a master data byte (true = ACK), read() returns the device's next data byte, stop() ends the transfer.
 * A slot with on = false is an absent address (NACK, one line) [R4].
 */
typedef struct DwI2cOps {
    bool (*start)(uint8_t a7, bool read);
    bool (*write)(uint8_t b);
    uint8_t (*read)(void);
    void (*stop)(void);
} DwI2cOps;

typedef struct DwI2cSlot {
    uint8_t a7;
    bool on;
    const DwI2cOps *ops;
} DwI2cSlot;

static DwI2cSlot dw_i2c_bus[DW_I2C_SLOTS];
static unsigned dw_i2c_nslots;
static bool dw_i2c_logged[128];     /* one address line per 7-bit address */

static void dw_i2c_register(uint8_t a7, const DwI2cOps *ops, bool on)
{
    if (dw_i2c_nslots < DW_I2C_SLOTS) {
        dw_i2c_bus[dw_i2c_nslots].a7 = a7;
        dw_i2c_bus[dw_i2c_nslots].on = on;
        dw_i2c_bus[dw_i2c_nslots].ops = ops;
        dw_i2c_nslots++;
    }
}

static void dw_i2c_note(uint8_t wire, const char *what)
{
    unsigned a7 = wire >> 1;

    if (dw_i2c_logged[a7]) {
        return;
    }
    dw_i2c_logged[a7] = true;
    error_printf("sony-a6700-darwin: i2c address 0x%02x (wire 0x%02x): %s\n", a7, wire, what);
}

/* the ops of a present device at a 7-bit address, no log */
static const DwI2cOps *i2c_dev_ops(uint8_t a7)
{
    for (unsigned i = 0; i < dw_i2c_nslots; i++) {
        if (dw_i2c_bus[i].a7 == a7) {
            return dw_i2c_bus[i].on ? dw_i2c_bus[i].ops : NULL;
        }
    }
    return NULL;
}

/* the device of an address on the bus; an absent address is logged once and NACKed */
static const DwI2cOps *dw_i2c_find(uint8_t a7)
{
    const DwI2cOps *ops = i2c_dev_ops(a7);

    if (!ops) {
        dw_i2c_note(a7 << 1, "no device at this address: NACK [A]");
    }
    return ops;
}

/*
 * I2C devices (plan Z.2). A device is a DwI2cOps on the bus table: start(a7, read) answers the address, write(b) takes a
 * master byte, read() returns the next byte of a master receive and stop() ends the transfer. One transfer is on the bus
 * at a time, so a device keeps its transfer state in file scope (layout-neutral). Labels: [O] seen in the Darwin code or
 * the datasheet text, [I] inferred, [A] a stand-in value. A device option =off leaves its address absent (NACK, one line).
 */
static int64_t dw_clock_ns(void);                                 /* glue: the virtual clock, ns */
static unsigned dw_board_adc12(unsigned unit, unsigned ch);       /* glue: the effective darwin-adc value, 12 bits */
static void dw_pin_set(unsigned port, unsigned pin, unsigned level);

/* CRC-8, poly 0x07, init 0: the PMBus PEC [O, the Darwin CRC-8 at 0xC7B0; PMBus Part II Rev 1.3.1] */
static uint8_t dw_crc8(uint8_t crc, uint8_t b)
{
    crc ^= b;
    for (unsigned i = 0; i < 8; i++) {
        crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
    }
    return crc;
}

/*
 * The board's battery value as millivolts: the 12-bit ADC code over a 12 V full scale [A, the full-scale voltage is an
 * assumption, not decoded]: 0xB00 -> 8250 mV. It is the only battery input of the model.
 */
static unsigned dw_board_batt_mv(void)
{
    return dw_board_adc12(0, 0) * 12000u / 4096u;
}

/*
 * 0x60 and 0x68: PMBus 4-page rail controllers (darwin-pmbus-rails, plan Z.2 item 1). PAGE selects page 1..4, or 0xFF
 * for all pages [O, facts 1; PMBus Part II, PAGE]. Each command has one value per page (operating memory). The default
 * store (NVM) is the power-on value; STORE_DEFAULT_ALL (0x11) copies operating -> NVM and RESTORE_DEFAULT_ALL (0x12)
 * copies NVM -> operating, for the selected page or for all pages with PAGE 0xFF [A]. The NVM lives in the run only.
 * A write is [cmd, data, PEC]: a bad PEC NACKs the PEC byte [A]. A read is [cmd], a repeated START, then [data, PEC]; the
 * PEC covers addr<<1, cmd, addr<<1|1 and the data [A, PMBus PEC].
 */
#define DW_PM_PAGES     4           /* [O] pages 1..4 */
#define DW_PM_ALL       0xFF        /* [O] PAGE 0xFF: all pages */
#define DW_PM_CMD_PAGE  0x00        /* [O] PAGE */
#define DW_PM_CMD_STORE 0x11        /* [O] STORE_DEFAULT_ALL, no data */
#define DW_PM_CMD_REST  0x12        /* [O] RESTORE_DEFAULT_ALL, no data */

/*
 * The command table. len: data bytes of the command [O, the firmware's tables 0x38658 and 0x3866C and facts Z8]. ro:
 * read-only. prog: the programmed NVM image per device (0x60, 0x68) and page [I, the board backup of run z0-gates through
 * the firmware's own synthesis 0xE0CA, facts Z8.3; 0x01, 0x02, 0x37, 0xC4, 0xC5 are the verify constants 0x38678 [O]].
 * STATUS_WORD 0x79 is 0x0000 on every page: POWER_GOOD# clear, no fault [A healthy board].
 */
static const struct DwPmCmd {
    uint8_t cmd, len;
    bool ro;
    uint16_t prog[2][DW_PM_PAGES];
} dw_pm_cmds[] = {
    { 0x01, 1, false, { { 0x80, 0x80, 0x80, 0x80 }, { 0x80, 0x80, 0x80, 0x80 } } },   /* OPERATION [I] */
    { 0x02, 1, false, { { 0x1E, 0x1E, 0x1E, 0x1E }, { 0x1E, 0x1E, 0x1E, 0x1E } } },   /* ON_OFF_CONFIG [I] */
    { 0x21, 2, false, { { 0x013B, 0x0052, 0x007B, 0x00B7 }, { 0x003D, 0x006F, 0x006F, 0x00B4 } } },  /* VOUT_COMMAND [I] */
    { 0x34, 1, false, { { 0, 0, 0, 0 }, { 0, 0, 0, 0 } } },                           /* [I] */
    { 0x37, 2, false, { { 0x40, 0x41, 0x42, 0x43 }, { 0x40, 0x41, 0x42, 0x43 } } },   /* INTERLEAVE [I] */
    { 0x47, 1, false, { { 0xC0, 0xC0, 0xC0, 0xC0 }, { 0xC0, 0xC0, 0xC0, 0xC0 } } },   /* [I] */
    { 0x60, 2, false, { { 0x04, 0x00, 0x02, 0x01 }, { 0x03, 0x02, 0x02, 0x01 } } },   /* [I] */
    { 0x61, 2, false, { { 0x03, 0x03, 0x05, 0x05 }, { 0x03, 0x05, 0x05, 0x05 } } },   /* [I] */
    { 0x64, 2, false, { { 0x0000, 0x0005, 0x0000, 0x0002 }, { 0x0000, 0x0002, 0x0002, 0x0002 } } },  /* [O] record C, value table 0x38340 (length: record list 0x3831C) */
    { 0x65, 2, false, { { 0x08, 0x08, 0x08, 0x08 }, { 0x08, 0x08, 0x08, 0x08 } } },   /* [I] */
    { 0x79, 2, true,  { { 0, 0, 0, 0 }, { 0, 0, 0, 0 } } },                           /* STATUS_WORD [A] */
    { 0xC4, 1, false, { { 0, 0, 0, 0 }, { 0, 0, 0, 0 } } },                           /* [I] */
    { 0xC5, 1, false, { { 6, 6, 6, 6 }, { 6, 6, 6, 6 } } },                           /* [I] */
    { 0xC9, 2, false, { { 0x0135, 0x0135, 0x0135, 0x0135 }, { 0x0135, 0x0135, 0x0135, 0x0135 } } },  /* [O] record C */
    { 0xCB, 1, false, { { 1, 0, 0, 1 }, { 0, 0, 0, 1 } } },                           /* [I] */
    { 0xCC, 1, false, { { 1, 1, 1, 1 }, { 1, 1, 1, 1 } } },                           /* [I] */
    { 0xCD, 1, false, { { 3, 1, 1, 1 }, { 1, 1, 1, 1 } } },                           /* [I] */
    { 0xD2, 1, false, { { 0, 0, 0, 0 }, { 0, 0, 0, 0 } } },                           /* [I] */
};
#define DW_PM_NCMD      (sizeof(dw_pm_cmds) / sizeof(dw_pm_cmds[0]))
#define DW_PM_NVM_BLANK 0           /* darwin-pmbus-nvm=blank: the NVM image is zero [A] */

enum { DW_PMS_IDLE, DW_PMS_CMD, DW_PMS_DATA, DW_PMS_PEC, DW_PMS_DONE };

typedef struct DwPmDev {
    uint8_t wa, ra;                 /* the address bytes of the transfer: addr << 1 | 0 and | 1 */
    uint8_t page;                   /* PAGE: 1..4 or 0xFF [O]; 1 at power-on [A] */
    uint8_t cmd;                    /* the command of the transfer */
    int ix;                         /* index in dw_pm_cmds; -1 PAGE, -2 STORE/RESTORE */
    bool have_cmd;                  /* a command was accepted in this transfer (a read needs one) */
    unsigned st, n, len;            /* write state, data bytes received and expected */
    uint8_t data[2];
    uint8_t crc;                    /* PEC of the write so far */
    uint8_t rd[3];                  /* read: data bytes, then the PEC */
    unsigned rn, rlen;
    uint16_t val[DW_PM_NCMD][DW_PM_PAGES];   /* operating memory */
    uint16_t nvm[DW_PM_NCMD][DW_PM_PAGES];   /* default store (NVM) */
} DwPmDev;

static DwPmDev dw_pm[2];            /* 0x60, 0x68 */
static DwPmDev *dw_pm_cur;          /* the device of the transfer on the bus */
static bool dw_pmbus_rails = true;  /* darwin-pmbus-rails [A] */
static bool dw_pmbus_rails_set;
static bool dw_pmbus_blank;         /* darwin-pmbus-nvm=blank (default programmed) [A] */
static unsigned dw_pm_logs;

static DwPmDev *dw_pm_of(uint8_t a7)
{
    return a7 == 0x68 ? &dw_pm[1] : &dw_pm[0];
}

static int dw_pm_find(uint8_t cmd)
{
    for (unsigned i = 0; i < DW_PM_NCMD; i++) {
        if (dw_pm_cmds[i].cmd == cmd) {
            return (int)i;
        }
    }
    return -1;
}

static bool dw_pm_nack(DwPmDev *d, uint8_t cmd, const char *what)
{
    if (dw_pm_logs++ < DW_MFS_LOG) {
        error_printf("sony-a6700-darwin: PMBus 0x%02x cmd 0x%02x: %s: NACK [A]\n", d->wa >> 1, cmd, what);
    }
    d->st = DW_PMS_DONE;
    return false;
}

/* the page range a write or a store applies to: PAGE 1..4 or all pages with PAGE 0xFF */
static void dw_pm_range(const DwPmDev *d, unsigned *lo, unsigned *hi)
{
    *lo = d->page == DW_PM_ALL ? 0 : d->page - 1u;
    *hi = d->page == DW_PM_ALL ? DW_PM_PAGES - 1u : d->page - 1u;
}

static void dw_pm_copy(DwPmDev *d, bool store)
{
    unsigned lo, hi;

    dw_pm_range(d, &lo, &hi);
    for (unsigned i = 0; i < DW_PM_NCMD; i++) {
        for (unsigned p = lo; p <= hi; p++) {
            if (store) {
                d->nvm[i][p] = d->val[i][p];
            } else {
                d->val[i][p] = d->nvm[i][p];
            }
        }
    }
}

static void dw_pm_put(DwPmDev *d)
{
    unsigned lo, hi;
    uint16_t v = d->len == 2 ? (uint16_t)(d->data[0] | (d->data[1] << 8)) : d->data[0];

    dw_pm_range(d, &lo, &hi);
    for (unsigned p = lo; p <= hi; p++) {
        d->val[d->ix][p] = v;
    }
}

/*
 * The command byte: accepted for both directions, because the write part of a read carries it too. A command the
 * device does not know (ix -3) or a read-only one is refused where its write would apply: at the PEC byte [A].
 */
static bool dw_pm_cmd(DwPmDev *d, uint8_t b)
{
    d->cmd = b;
    d->n = 0;
    d->crc = dw_crc8(dw_crc8(0, d->wa), b);
    if (b == DW_PM_CMD_PAGE) {
        d->ix = -1;
        d->len = 1;
    } else if (b == DW_PM_CMD_STORE || b == DW_PM_CMD_REST) {
        d->ix = -2;
        d->len = 0;
    } else {
        d->ix = dw_pm_find(b);
        d->len = d->ix >= 0 ? dw_pm_cmds[d->ix].len : 0;
        if (d->ix < 0) {
            d->ix = -3;
        }
    }
    d->have_cmd = true;
    d->st = d->len ? DW_PMS_DATA : DW_PMS_PEC;
    return true;
}

/* the PEC byte of a write: a bad one, or a write to an unknown or read-only command, NACKs it and nothing is applied [A] */
static bool dw_pm_pec(DwPmDev *d, uint8_t b)
{
    if (b != d->crc) {
        return dw_pm_nack(d, d->cmd, "bad PEC");
    }
    d->st = DW_PMS_DONE;
    if (d->ix == -3 || (d->ix >= 0 && dw_pm_cmds[d->ix].ro)) {
        return dw_pm_nack(d, d->cmd, "command not writable");
    }
    if (d->ix == -1) {
        if (!(d->data[0] == DW_PM_ALL || (d->data[0] >= 1 && d->data[0] <= DW_PM_PAGES))) {
            return dw_pm_nack(d, d->cmd, "PAGE is not 1..4 or 0xFF");
        }
        d->page = d->data[0];
    } else if (d->ix == -2) {
        dw_pm_copy(d, d->cmd == DW_PM_CMD_STORE);
    } else {
        dw_pm_put(d);
    }
    return true;
}

static bool dw_pm_write(uint8_t b)
{
    DwPmDev *d = dw_pm_cur;

    switch (d->st) {
    case DW_PMS_CMD:
        return dw_pm_cmd(d, b);
    case DW_PMS_DATA:
        d->data[d->n++] = b;
        d->crc = dw_crc8(d->crc, b);
        if (d->n == d->len) {
            d->st = DW_PMS_PEC;
        }
        return true;
    case DW_PMS_PEC:
        return dw_pm_pec(d, b);
    default:
        return dw_pm_nack(d, d->cmd, "byte after the transfer");
    }
}

/* the read of the command accepted by the write before the repeated START (PAGE 0xFF has no read [A]) */
static bool dw_pm_read_start(DwPmDev *d)
{
    unsigned n = 0;
    uint8_t crc;

    if (!d->have_cmd) {
        return dw_pm_nack(d, 0, "read without a command");
    }
    if (d->page == DW_PM_ALL) {
        return dw_pm_nack(d, d->cmd, "read with PAGE 0xFF");
    }
    if (d->ix == -1) {
        d->rd[0] = d->page;
        n = 1;
    } else if (d->ix >= 0) {
        uint16_t v = d->val[d->ix][d->page - 1u];

        d->rd[0] = v & 0xFF;
        d->rd[1] = v >> 8;
        n = dw_pm_cmds[d->ix].len;
    } else {
        return dw_pm_nack(d, d->cmd, "command not readable");
    }
    crc = dw_crc8(dw_crc8(dw_crc8(0, d->wa), d->cmd), d->ra);
    for (unsigned i = 0; i < n; i++) {
        crc = dw_crc8(crc, d->rd[i]);
    }
    d->rd[n] = crc;
    d->rn = 0;
    d->rlen = n + 1;
    return true;
}

static bool dw_pm_start(uint8_t a7, bool rd)
{
    DwPmDev *d = dw_pm_of(a7);

    dw_pm_cur = d;
    if (!rd) {
        d->wa = (uint8_t)(a7 << 1);
        d->st = DW_PMS_CMD;
        d->have_cmd = false;
        return true;
    }
    d->ra = (uint8_t)((a7 << 1) | 1);
    return dw_pm_read_start(d);
}

static uint8_t dw_pm_read(void)
{
    DwPmDev *d = dw_pm_cur;

    return d->rn < d->rlen ? d->rd[d->rn++] : 0xFF;
}

static void dw_pm_stop(void)
{
    DwPmDev *d = dw_pm_cur;

    d->st = DW_PMS_IDLE;
    d->have_cmd = false;
    d->rn = d->rlen = 0;
}

static const DwI2cOps dw_pm_ops = { dw_pm_start, dw_pm_write, dw_pm_read, dw_pm_stop };

static void dw_pm_reset(void)
{
    for (unsigned k = 0; k < 2; k++) {
        DwPmDev *d = &dw_pm[k];

        memset(d, 0, sizeof(*d));
        d->page = 1;
        for (unsigned i = 0; i < DW_PM_NCMD; i++) {
            for (unsigned p = 0; p < DW_PM_PAGES; p++) {
                d->nvm[i][p] = dw_pmbus_blank ? DW_PM_NVM_BLANK : dw_pm_cmds[i].prog[k][p];
                d->val[i][p] = d->nvm[i][p];
            }
        }
    }
}

/*
 * PMIC (darwin-pmic, darwin-pmic-addr, plan Z.2 item 2). One device at the variant's address [O, the variant table 0x37F04;
 * 0x77 for variant 3]: a byte register file 0x00..0xFF with a register pointer that auto-increments [I]. Reg 0x01 bit 5 is
 * the fault bit, read as 0 (no fault [A]).
 */
static bool dw_pmic = true;         /* darwin-pmic [A] */
static bool dw_pmic_set;
static unsigned dw_pmic_addr = 0x77;    /* darwin-pmic-addr: 0x74 or 0x77 [O] */
static struct {
    uint8_t reg;
    bool reg_set;
    uint8_t regs[256];
} dw_pmic_st;
static unsigned dw_pmic_logs;

static bool dw_pmic_start(uint8_t a7, bool rd)
{
    (void)a7;
    if (!rd) {
        dw_pmic_st.reg_set = false;
    }
    return true;
}

static bool dw_pmic_write(uint8_t b)
{
    if (!dw_pmic_st.reg_set) {
        dw_pmic_st.reg = b;
        dw_pmic_st.reg_set = true;
        return true;
    }
    dw_pmic_st.regs[dw_pmic_st.reg] = b;
    if (dw_pmic_logs++ < DW_MFS_LOG) {
        error_printf("sony-a6700-darwin: PMIC reg 0x%02x <- 0x%02x [A]\n", dw_pmic_st.reg, b);
    }
    dw_pmic_st.reg++;
    return true;
}

static uint8_t dw_pmic_read(void)
{
    uint8_t v = dw_pmic_st.regs[dw_pmic_st.reg];

    if (dw_pmic_st.reg == 0x01) {
        v &= ~0x20;                 /* fault bit clear [A] */
    }
    dw_pmic_st.reg++;
    return v;
}

static void dw_pmic_stop(void)
{
    dw_pmic_st.reg_set = false;
}

static const DwI2cOps dw_pmic_ops = { dw_pmic_start, dw_pmic_write, dw_pmic_read, dw_pmic_stop };

/*
 * 0x6B: BQ25703A charger (darwin-i2c-0x6b, plan Z.2 item 3) [I, TI BQ25703A SLUSCU1A, 8.6 register map]. The registers are
 * 16 bits at even addresses, low byte first; a transfer is [reg, data...] and the register address auto-increments per
 * byte [I, multi read and write, 8.5.1]. The masks are the R/W bits of the field tables. A byte is written at once
 * [A]: the LSB-then-MSB rule of 8.5.1.8 is not modelled, the firmware writes both bytes in one transfer.
 */
#define DW_BQ_WORDS     0x20        /* [O] registers 0x00..0x3B (Table 4); 0x2E and 0x2F are the ID bytes */
#define DW_BQ_ADC_NS    10000000    /* [O] typical ADC conversion time 10 ms (ADC_CONV, Table 17) */
#define DW_BQ_ADC_START 0x4000      /* [O] ADC_START = 0x3B bit 6 */
#define DW_BQ_ADC_CONT  0x8000      /* [O] ADC_CONV = 0x3B bit 7: continuous update */
#define DW_BQ_LPWR      0x8000      /* [O] EN_LWPWR = 0x01 bit 7: low power mode, no ADC */

/* reset values [O, the Figure of each register; the CELL_BATPRESZ-dependent ones for a 2S battery [A]] */
static const uint16_t dw_bq_reset[DW_BQ_WORDS] = {
    [0x00 >> 1] = 0xE20E,           /* ChargeOption0 */
    [0x04 >> 1] = 0x20D0,           /* MaxChargeVoltage 8400 mV (2S) */
    [0x0C >> 1] = 0x1800,           /* MinSystemVoltage 6144 mV (2S) */
    [0x0E >> 1] = 0x4100,           /* IIN_HOST, Figure 35 (the header of 8.6.6.1.1 says 4000h) */
    [0x2E >> 1] = 0x7840,           /* ManufacturerID 0x40 (2Eh), DeviceID 0x78 (2Fh, "I2C: 78h") */
    [0x30 >> 1] = 0x0211,           /* ChargeOption1 */
    [0x32 >> 1] = 0x02B7,           /* ChargeOption2 */
    [0x36 >> 1] = 0x4A54,           /* ProchotOption0 (the header says 04A54h) */
    [0x38 >> 1] = 0x8120,           /* ProchotOption1 */
    [0x3A >> 1] = 0x2000,           /* ADCOption */
};

/* the writable bits of each word [O, the field tables]; a word not listed is read-only (status, ADC, ID) */
static const uint16_t dw_bq_wmask[DW_BQ_WORDS] = {
    [0x00 >> 1] = 0xFFFF,           /* ChargeOption0 */
    [0x02 >> 1] = 0x1FC0,           /* ChargeCurrent: 7 bits at bit 6 (64 mA), reserved bits ignored */
    [0x04 >> 1] = 0x7FF0,           /* MaxChargeVoltage: 11 bits at bit 4 (16 mV) */
    [0x06 >> 1] = 0x3FC0,           /* OTGVoltage: 8 bits at bit 6 (64 mV) */
    [0x08 >> 1] = 0x7F00,           /* OTGCurrent: high byte, 7 bits */
    [0x0A >> 1] = 0x3FC0,           /* InputVoltage: 8 bits at bit 6 (64 mV) */
    [0x0C >> 1] = 0x3F00,           /* MinSystemVoltage: high byte, 6 bits (256 mV) */
    [0x0E >> 1] = 0x7F00,           /* IIN_HOST: high byte, 7 bits (50 mA) */
    [0x30 >> 1] = 0xFFFF,           /* ChargeOption1 */
    [0x32 >> 1] = 0xFFFF,           /* ChargeOption2 */
    [0x34 >> 1] = 0xFFFF,           /* ChargeOption3 (RESET_REG, bit 14, clears itself) */
    [0x36 >> 1] = 0xFFFF,           /* ProchotOption0 */
    [0x38 >> 1] = 0xFFFF,           /* ProchotOption1 */
    [0x3A >> 1] = 0xFFFF,           /* ADCOption (ADC_START, bit 14, clears itself) */
};

static struct {
    uint16_t w[DW_BQ_WORDS];
    uint8_t reg;
    bool reg_set;
    int64_t adc_t0;                 /* the ADC_START time, virtual clock ns */
} dw_0x6b;

static void dw_bq_reset_all(void)
{
    memcpy(dw_0x6b.w, dw_bq_reset, sizeof(dw_0x6b.w));
    dw_0x6b.reg_set = false;
}

static uint8_t dw_bq_byte(uint8_t a)
{
    uint16_t v = (a >> 1) < DW_BQ_WORDS ? dw_0x6b.w[a >> 1] : 0;

    return (a & 1) ? (uint8_t)(v >> 8) : (uint8_t)(v & 0xFF);
}

/*
 * The ADC results of one conversion: VBAT and VSYS are 8-bit codes of 64 mV from 2.88 V [O, Table 46 and the VSYS note]; with
 * no adapter VBUS, PSYS, ICHG, IDCHG, IIN and CMPIN are 0 [A]. Only the enabled channels (EN_ADC_*, 0x3A) are latched [I].
 */
static void dw_bq_latch(void)
{
    uint16_t en = dw_0x6b.w[0x3A >> 1] & 0xFF;
    unsigned mv = dw_board_batt_mv(), code = mv >= 2880 ? (mv - 2880) / 64 : 0;
    uint16_t *adc = &dw_0x6b.w[0x2C >> 1];

    if (code > 0xFF) {
        code = 0xFF;
    }
    if (en & 0x01) {                /* VBAT: low byte of 0x2C */
        *adc = (uint16_t)((*adc & 0xFF00) | code);
    }
    if (en & 0x02) {                /* VSYS: high byte of 0x2C, [A] VSYS = VBAT (battery only) */
        *adc = (uint16_t)((*adc & 0x00FF) | (code << 8));
    }
}

/* a conversion completes after DW_BQ_ADC_NS (one-shot: ADC_START self-clears [O]); continuous keeps updating [I] */
static void dw_bq_adc_update(void)
{
    uint16_t *opt = &dw_0x6b.w[0x3A >> 1];

    if (!(*opt & DW_BQ_ADC_START)) {
        return;
    }
    if (!(*opt & DW_BQ_ADC_CONT) && dw_clock_ns() - dw_0x6b.adc_t0 < DW_BQ_ADC_NS) {
        return;
    }
    if (!(dw_0x6b.w[0x00 >> 1] & DW_BQ_LPWR)) {
        dw_bq_latch();              /* no ADC in low power mode [O, 8.6.1.7] */
    }
    if (!(*opt & DW_BQ_ADC_CONT)) {
        *opt &= (uint16_t)~DW_BQ_ADC_START;
    }
}

static void dw_bq_put(uint8_t a, uint8_t b)
{
    unsigned i = a >> 1, sh = (a & 1) ? 8 : 0;
    uint16_t m;

    if (i >= DW_BQ_WORDS) {
        return;
    }
    if (a == 0x35 && (b & 0x40)) {  /* RESET_REG [O, Table 11]: all registers to their defaults; the bit clears */
        dw_bq_reset_all();
        return;
    }
    m = (uint16_t)(dw_bq_wmask[i] & (0xFF << sh));
    dw_0x6b.w[i] = (uint16_t)((dw_0x6b.w[i] & ~m) | ((b << sh) & m));
    if (a == 0x3B && (b & 0x40)) {  /* ADC_START: the conversion starts now; the device leaves low power mode [I, 8.6.1.7] */
        dw_0x6b.adc_t0 = dw_clock_ns();
        dw_0x6b.w[0x00 >> 1] &= (uint16_t)~DW_BQ_LPWR;
    }
}

static bool dw_bq_start(uint8_t a7, bool rd)
{
    (void)a7;
    if (!rd) {
        dw_0x6b.reg_set = false;
    }
    return true;
}

static bool dw_bq_write(uint8_t b)
{
    if (!dw_0x6b.reg_set) {
        dw_0x6b.reg = b;
        dw_0x6b.reg_set = true;
        return true;
    }
    dw_bq_put(dw_0x6b.reg++, b);
    return true;
}

static uint8_t dw_bq_read(void)
{
    dw_bq_adc_update();
    return dw_bq_byte(dw_0x6b.reg++);
}

static void dw_bq_stop(void)
{
    dw_0x6b.reg_set = false;
}

static const DwI2cOps dw_0x6b_ops = { dw_bq_start, dw_bq_write, dw_bq_read, dw_bq_stop };

/*
 * 0x08: Cypress CCG USB-PD controller over HPI (darwin-pd-ccg, plan Z.2 item 4) [I, cy_hpi_defines_default.h]. The HPI
 * address is 16 bits, low byte first: section << 12 | part << 8 | offset. Sections: 0 device, 1 port 0, 2 port 1 [O, enum
 * CY_HPI_REG_SECTION_*]; parts: 0 registers, 4 read data, 8 write data [O]. A write is [addr lo, addr hi, data...]; a read
 * is the address, a repeated START, then the data. Both auto-increment [I]. No USB partner is attached [A]: no event
 * data, no PDO/RDO, no port status. The HPI INT pin is Darwin P06 (port 0 pin 6), active low, polled [O, Z3]: low while
 * any INTR bit is set.
 */
#define DW_CCG_SECTIONS 3
#define DW_CCG_INTR     0x06        /* [O] CY_HPI_DEV_REG_INTR_ADDR: write-1-to-clear (device bit 0, port bits 1..) [I] */
#define DW_CCG_RESP     0x7E        /* [O] CY_HPI_DEV_REG_RESPONSE; the length is 0x7F */
#define DW_CCG_RESET    0x80        /* [O] CY_HPI_EVENT_RESET_COMPLETE */
static uint8_t dw_ccg_mem[DW_CCG_SECTIONS][16][256];
static struct {
    uint16_t addr;
    unsigned an;                    /* address bytes received in this transfer */
} dw_ccg;
static unsigned dw_ccg_logs;
static bool dw_pd_ccg = true;       /* darwin-pd-ccg [I] */
static bool dw_pd_ccg_set;

static void dw_ccg_unknown(uint16_t a)
{
    if (dw_ccg_logs++ < DW_MFS_LOG) {
        error_printf("sony-a6700-darwin: CCG HPI address 0x%04x: not modelled, 0 [A]\n", a);
    }
}

/* the registers the device does not change from the bus: the device information, the RESPONSE pair, the port status, the
 * PDO/RDO and the read data memory [O, the HPI register and part enums; the read-only rule is the HPI spec's [I]] */
static bool dw_ccg_ro(unsigned sec, unsigned part, unsigned off)
{
    if (sec == 0) {
        return part == 0 && (off == 0x00 || off == 0x02 || off == 0x03 || off == DW_CCG_RESP || off == DW_CCG_RESP + 1);
    }
    return part == 4 || part == 5 || (part == 0 && ((off >= 0x08 && off <= 0x0D) || (off >= 0x10 && off <= 0x17)));
}

static void dw_ccg_int_update(void)
{
    dw_pin_set(0, 6, dw_ccg_mem[0][0][DW_CCG_INTR] ? 0 : 1);
}

static void dw_ccg_put(uint16_t a, uint8_t b)
{
    unsigned sec = a >> 12, part = (a >> 8) & 0xF, off = a & 0xFF;

    if (sec >= DW_CCG_SECTIONS) {
        dw_ccg_unknown(a);
        return;
    }
    if (dw_ccg_ro(sec, part, off)) {
        return;
    }
    if (a == DW_CCG_INTR) {         /* write-1-to-clear [O] */
        dw_ccg_mem[0][0][off] &= (uint8_t)~b;
        dw_ccg_int_update();
        return;
    }
    dw_ccg_mem[sec][part][off] = b;
}

static uint8_t dw_ccg_get(uint16_t a)
{
    unsigned sec = a >> 12, part = (a >> 8) & 0xF;

    if (sec >= DW_CCG_SECTIONS) {
        dw_ccg_unknown(a);
        return 0;
    }
    return dw_ccg_mem[sec][part][a & 0xFF];
}

/* power-on: RESET_COMPLETE in RESPONSE [O, 0x80] and INTR bit 0 set [I]; the rest is zero: the device information (SILICON_ID)
 * is not defined by the header, so it is zero [A] (the boot path does not read it [O, Z3]). DEVICE_MODE is 0x01 (FW1) [A],
 * the same value as the AP's CCG HPI model (plan AE) */
static void dw_ccg_reset(void)
{
    memset(dw_ccg_mem, 0, sizeof(dw_ccg_mem));
    dw_ccg.addr = 0;
    dw_ccg.an = 0;
    dw_ccg_mem[0][0][0x00] = 0x01;                               /* DEVICE_MODE [A] */
    dw_ccg_mem[0][0][DW_CCG_RESP] = DW_CCG_RESET;
    dw_ccg_mem[0][0][DW_CCG_RESP + 1] = 0x00;                    /* RESPONSE_LEN [A] */
    dw_ccg_mem[0][0][DW_CCG_INTR] = 0x01;
    dw_ccg_int_update();
}

static bool dw_ccg_start(uint8_t a7, bool rd)
{
    (void)a7;
    if (!rd) {
        dw_ccg.an = 0;
    }
    return true;
}

static bool dw_ccg_write(uint8_t b)
{
    if (dw_ccg.an == 0) {
        dw_ccg.addr = b;
        dw_ccg.an = 1;
        return true;
    }
    if (dw_ccg.an == 1) {
        dw_ccg.addr |= (uint16_t)(b << 8);
        dw_ccg.an = 2;
        return true;
    }
    dw_ccg_put(dw_ccg.addr++, b);
    return true;
}

static uint8_t dw_ccg_read(void)
{
    return dw_ccg_get(dw_ccg.addr++);
}

static void dw_ccg_stop(void)
{
    dw_ccg.an = 0;
}

static const DwI2cOps dw_ccg_ops = { dw_ccg_start, dw_ccg_write, dw_ccg_read, dw_ccg_stop };

/*
 * 0x40: power monitor, INA226 register map (darwin-pwrmon, plan Z.2 item 5) [I, TI INA226 SBOS547C 7.1]. The registers are
 * 16 bits, high byte first [O, the Darwin driver writes 0x4F0D MSB first, Z4]. The pointer does not auto-increment. The
 * configuration reset is 0x4127 [O, Table 7-1]. The shunt voltage is the labelled board value darwin-pwrmon-shunt-uv (2.5
 * uV LSB) [A]; the bus voltage is the battery value (1.25 mV LSB) [A]; current and power follow the datasheet equations
 * from the calibration register (both 0 until the calibration is written [O, Table 7-1 note]). ManufacturerID 0x5449 and
 * DieID 0x2260 [O, Table 7-1].
 */
static bool dw_pwrmon = true;       /* darwin-pwrmon [A] */
static bool dw_pwrmon_set;
static unsigned dw_pwrmon_shunt_uv;     /* darwin-pwrmon-shunt-uv: the shunt voltage in uV [A] */
static struct {
    uint16_t cfg, cal, mask, alert;
    uint8_t ptr;
    bool ptr_set;
    unsigned wn, rn;
    uint8_t hi;
} dw_pwr;

static uint16_t dw_pwr_reg(uint8_t p)
{
    int32_t shunt = (int32_t)(dw_pwrmon_shunt_uv * 2 / 5);      /* 2.5 uV per LSB [O, 7.1.2 example] */
    int32_t bus = (int32_t)(dw_board_batt_mv() * 4 / 5);       /* 1.25 mV per LSB [O, 7.1.3 bus voltage] */
    int64_t cur = (int64_t)shunt * dw_pwr.cal / 2048;          /* current = shunt * cal / 2048 [I] */
    int64_t pwr = (cur < 0 ? -cur : cur) * bus / 20000;        /* power = |current| * bus / 20000 [I] */

    switch (p) {
    case 0x00: return dw_pwr.cfg;
    case 0x01: return (uint16_t)shunt;
    case 0x02: return (uint16_t)bus;
    case 0x03: return (uint16_t)(pwr > 0xFFFF ? 0xFFFF : pwr);
    case 0x04: return (uint16_t)cur;
    case 0x05: return dw_pwr.cal;
    case 0x06: return dw_pwr.mask;
    case 0x07: return dw_pwr.alert;
    case 0xFE: return 0x5449;
    case 0xFF: return 0x2260;
    default: return 0;              /* not defined [A] */
    }
}

static void dw_pwr_write(uint8_t p, uint16_t v)
{
    switch (p) {
    case 0x00:
        if (v & 0x8000) {           /* RST: all registers to their reset values, the bit clears [O, Table 7-2] */
            dw_pwr.cfg = 0x4127;
            dw_pwr.cal = dw_pwr.mask = dw_pwr.alert = 0;
        } else {
            dw_pwr.cfg = v & 0x7FFF;
        }
        break;
    case 0x05: dw_pwr.cal = v & 0x7FFF; break;      /* bit 15 reserved [I] */
    case 0x06: dw_pwr.mask = v & 0xFC03; break;      /* the flags AFF, CVRF, OVF are read-only [I]: 0 here [A] */
    case 0x07: dw_pwr.alert = v; break;
    default: break;                 /* read-only or not defined: ignored [A] */
    }
}

static bool dw_pwr_start(uint8_t a7, bool rd)
{
    (void)a7;
    if (!rd) {
        dw_pwr.ptr_set = false;
        dw_pwr.wn = 0;
    } else {
        dw_pwr.rn = 0;
    }
    return true;
}

static bool dw_pwr_write_byte(uint8_t b)
{
    if (!dw_pwr.ptr_set) {
        dw_pwr.ptr = b;
        dw_pwr.ptr_set = true;
        return true;
    }
    if (dw_pwr.wn == 0) {
        dw_pwr.hi = b;
        dw_pwr.wn = 1;
        return true;
    }
    dw_pwr.wn = 0;
    dw_pwr_write(dw_pwr.ptr, (uint16_t)((dw_pwr.hi << 8) | b));
    return true;
}

static uint8_t dw_pwr_read_byte(void)
{
    uint16_t v = dw_pwr_reg(dw_pwr.ptr);
    uint8_t b = dw_pwr.rn == 0 ? (uint8_t)(v >> 8) : (uint8_t)(v & 0xFF);

    dw_pwr.rn ^= 1;
    return b;
}

static void dw_pwr_stop(void)
{
    dw_pwr.ptr_set = false;
    dw_pwr.wn = 0;
}

static const DwI2cOps dw_pwrmon_ops = { dw_pwr_start, dw_pwr_write_byte, dw_pwr_read_byte, dw_pwr_stop };

static void dw_pwr_reset(void)
{
    memset(&dw_pwr, 0, sizeof(dw_pwr));
    dw_pwr.cfg = 0x4127;
}

/*
 * MFS2 line (Z.3 R1, R3.3, C2). The SOT driver is an inverting open-drain driver [A]: the wire is the inverse of the SOT
 * bit while SOT drives it, else the pull level. On a single wire SIN samples the wire, so the SIN byte is the inverse of
 * the transmitted byte [I, the echo]; on two wires SIN sees the pull level (no peer [U]). A SIN pin the MFS does not reach
 * reads the idle level [A]. Reach: PFR bit 1 is the peripheral function, PFR 0 is GPIO [MP p.503 (PDF 505)]; a
 * GPIO input (DDR 0) stays connected to a peripheral input, a GPIO output (DDR 1) feeds back its own level [MP Table 2-2 p.492
 * (PDF 494)]; the DDR of a peripheral pin is ignored [MP p.506 (PDF 508)].
 */
static uint8_t dw_wire_sin(bool connected, bool single, bool pull_hi, bool drv, uint8_t out)
{
    uint8_t pull = pull_hi ? 0xFF : 0x00;

    if (!connected) {
        return 0xFF;
    }
    if (!single) {
        return pull;
    }
    /* open-drain: the wire is ~out while driven and the pull level otherwise, so SIN = ~out & pull [A] */
    return pull & (drv ? (uint8_t)~out : 0xFF);
}

/*
 * The SIN byte of MFS2 for one character (Z.3). pfr, ddr and pdor are the port 4 words (PFR4 bits 8/9, DDR4 bits 8/9,
 * PDOR4 bit 9). SOT2 (P49, PFR4.9 = 1) drives the wire while SOE is set and a character shifts (sh is that byte); with P49
 * released (PFR4.9 = 0) a GPIO output (DDR4.9 = 1) drives it with PDOR4.9 [C2, MP p.492-506]. SIN (P48) reads the pin
 * while PFR4.8 = 1, or while PFR4.8 = 0 and DDR4.8 = 0 (GPIO input: the peripheral input stays valid, footnote *1 of
 * MP Table 2-2, printed p.492 = PDF 494); with a GPIO output (DDR4.8 = 1) it reads the pin's own output PDOR4.8 ("(FB)").
 */
static uint8_t mfs2_sin_byte(uint32_t pfr, uint32_t ddr, uint32_t pdor, const DwCsio *c, uint8_t sh, bool single,
                             bool pull_hi)
{
    bool drv = false;
    uint8_t out = 0xFF;

    if (!(pfr & (1u << 8)) && (ddr & (1u << 8))) {
        /* P48 is a GPIO output: the peripheral input reads the pin's own output level, "(FB)" in MP Table 2-2 */
        return (pdor & (1u << 8)) ? 0xFF : 0x00;
    }
    if (pfr & (1u << 9)) {
        drv = (c->reg[0x00] & 0x01) && c->shifting;
        out = sh;
    } else if (ddr & (1u << 9)) {
        drv = true;
        out = (pdor & (1u << 9)) ? 0xFF : 0x00;
    }
    return dw_wire_sin(true, single, pull_hi, drv, out);
}

/* a channel's access class (R4): the generic core, the pre-Z.1 MFS3 model, the stored-only guards, or refused */
static int mfs_access(unsigned ch, bool fm3, bool mfs3_i2c, bool wire)
{
    switch (ch) {
    case 0:
        return fm3 ? MFS_CORE : MFS_STORE;                     /* =off: the MFS0 guards */
    case 2:
        return (fm3 && wire) ? MFS_CORE : MFS_REFUSE;           /* =off: refused, as before Z.3 */
    case 3:
        if (!mfs3_i2c) {
            return MFS_STORE;
        }
        return fm3 ? MFS_CORE : MFS_LEGACY_I2C;
    case 5:
        return MFS_CORE;                                        /* the AP link: the slave with fm3 on or off */
    case 1: case 4: case 6: case 7:
        return fm3 ? MFS_CORE : MFS_REFUSE;
    default:
        return MFS_REFUSE;
    }
}

static unsigned mfs_mode(const DwCsio *c)
{
    return (c->reg[0x00] >> 5) & 7;
}

/* power-on values [W CM p.278 FBYTE 0x08, p.269 ISMK 0x7F]; the registers the CM gives no value for are 0 [A] */
static void mfs_reset(DwMfs *m)
{
    memset(m, 0, sizeof(*m));
    m->csio.reg[0x19] = 0x08;
    m->csio.reg[0x11] = 0x7F;
}

/* One character time, all modes [A]: UART 1 start + 8 data + 1 or 2 stop bits (SMR SBL), CSIO 8 bits, I2C 9 bit times */
static uint64_t mfs_char_ns(const DwCsio *c)
{
    unsigned mode = mfs_mode(c), bits = 8, bgr = c->reg[0x0C] | (c->reg[0x0D] << 8);

    if (mode == DW_MFS_MODE_UART || mode == DW_MFS_MODE_UART_MP) {
        bits = 1 + 8 + ((c->reg[0x00] & 0x08) ? 2 : 1);
    } else if (mode == DW_MFS_MODE_I2C) {
        bits = DW_I2C_BITS;
    }
    return (uint64_t)bits * (bgr + 1u) * DW_BAUD_NS;
}

/* RX and TX interrupt factors of a channel. The I2C mode raises its factors on the RX line [CM p.251, p.259]. */
static void mfs_irq_lines(const DwMfs *m, bool *rx, bool *tx)
{
    const DwCsio *c = &m->csio;

    if (mfs_mode(c) == DW_MFS_MODE_I2C) {
        uint8_t ibcr = c->reg[0x01], ibsr = c->reg[0x04];

        *rx = ((ibcr & IBCR_INTE) && (ibcr & IBCR_INT)) || ((ibcr & IBCR_CNDE) && (ibsr & (IBSR_SPC | IBSR_RSC)));
        *tx = false;
        return;
    }
    *rx = csio_rx_irq(c);
    *tx = csio_tx_irq(c);
}

/* A UART TX character is logged at its end: printable bytes into the channel's line, flushed at LF or when full. */
static void uart_tx_log(DwMfsX *x, unsigned ch, uint8_t b)
{
    if (b != '\n') {
        x->line[x->line_n++] = (b >= 0x20 && b < 0x7F) ? (char)b : '?';
    }
    if (b == '\n' || x->line_n == DW_MFS_LINE) {
        x->line[x->line_n] = '\0';
        error_printf("sony-a6700-darwin: mfs%u UART TX: %s\n", ch, x->line);
        x->line_n = 0;
    }
}

/* The UART receiver: a byte from the optional input (no input = the line is idle, RDRF stays clear) [A]. FRE and PE per
 * CM p.61-62 (SSR bits 4 and 5), set by the caller when the frame has them. The hook has no input source yet (Z.1). */
static __attribute__((unused)) void uart_rx_feed(DwCsio *c, uint8_t b, bool fre, bool pe)
{
    uint32_t lost = 0;

    if (fre) {
        c->reg[0x05] |= 0x10;
    }
    if (pe) {
        c->reg[0x05] |= 0x20;
    }
    csio_rx_char(c, b, &lost);
}

/*
 * I2C transaction log (Z.3 fix, item 6). A segment runs from its address byte to the next repeated START or to the STOP.
 * One line per segment and address: the first DW_I2C_LOG lines per address, then one summary per address at exit (the
 * glue calls dw_i2c_summary). The outcome is ACK when the address and every data byte were ACKed. Logging only.
 */
#define DW_I2C_LOG      8
static struct {
    bool open, rd, addr_ack, data_nack;
    uint8_t a7;
    unsigned len;
} dw_i2c_seg;
static struct {
    unsigned segs, ack, lines;
} dw_i2c_tally[128];

static void i2c_seg_open(uint8_t a7, bool rd, bool addr_ack)
{
    dw_i2c_seg.open = true;
    dw_i2c_seg.a7 = a7 & 0x7F;
    dw_i2c_seg.rd = rd;
    dw_i2c_seg.addr_ack = addr_ack;
    dw_i2c_seg.data_nack = false;
    dw_i2c_seg.len = 0;
}

static void i2c_seg_end(void)
{
    unsigned a;
    bool ack;

    if (!dw_i2c_seg.open) {
        return;
    }
    a = dw_i2c_seg.a7;
    ack = dw_i2c_seg.addr_ack && !dw_i2c_seg.data_nack;
    dw_i2c_seg.open = false;
    dw_i2c_tally[a].segs++;
    dw_i2c_tally[a].ack += ack ? 1 : 0;
    if (dw_i2c_tally[a].lines < DW_I2C_LOG) {
        dw_i2c_tally[a].lines++;
        error_printf("sony-a6700-darwin: i2c 0x%02x %s len %u %s\n", a, dw_i2c_seg.rd ? "R" : "W",
                     dw_i2c_seg.len, ack ? "ACK" : "NACK");
    }
}

/* the exit summary (glue): one line per address that had a segment, with the segments not printed above */
static void dw_i2c_summary(void)
{
    for (unsigned a = 0; a < 128; a++) {
        if (dw_i2c_tally[a].segs) {
            error_printf("sony-a6700-darwin: i2c summary 0x%02x: %u transactions, %u ACK, %u NACK, %u lines "
                         "logged above\n", a, dw_i2c_tally[a].segs, dw_i2c_tally[a].ack,
                         dw_i2c_tally[a].segs - dw_i2c_tally[a].ack, dw_i2c_tally[a].lines);
        }
    }
}

/* I2C: a STOP (MSS 0 written with INT = 1 on an active bus): the device sees stop, SPC is set [CM p.259-260] */
static void i2c_stop(DwCsio *c, DwMfsX *x)
{
    const DwI2cOps *ops = x->addressed ? i2c_dev_ops(x->a7) : NULL;

    i2c_seg_end();
    if (ops) {
        ops->stop();
    }
    c->reg[0x01] &= ~(IBCR_MSS | IBCR_ACT | IBCR_INT);
    c->reg[0x04] = (c->reg[0x04] & ~(IBSR_FBT | IBSR_RSA | IBSR_TRX | IBSR_BB)) | IBSR_SPC;
    x->addressed = false;
    x->nack_rest = false;
    x->go = false;
}

/*
 * IBCR (+0x01) write [CM p.247-253, flows p.246-247]. START (MSS 0 -> 1) needs ISMK EN = 1 and a queued byte; the
 * repeated START is SCC with MSS, ACT and INT set; INT cleared by a written 0 starts the next queued byte; STOP is MSS
 * 0 with INT = 1 on an active bus. The write only moves state: the byte timing is the caller's (mfs_tx_start).
 */
static void i2c_ibcr_write(DwCsio *c, DwMfsX *x, uint8_t b)
{
    uint8_t old = c->reg[0x01];
    bool was_mss = old & IBCR_MSS, act = old & IBCR_ACT, was_int = old & IBCR_INT;
    bool now_mss = b & IBCR_MSS, scc = b & IBCR_ACT;
    static bool logged;

    /* ACT and BER are hardware-owned; a written 1 on INT has no effect, a written 0 clears it */
    c->reg[0x01] = (b & (IBCR_MSS | IBCR_ACKE | IBCR_WSEL | IBCR_CNDE | IBCR_INTE)) | (old & (IBCR_ACT | IBCR_BER)) |
                   (old & b & IBCR_INT);
    if (!was_mss && now_mss) {                                      /* START [CM p.247-248] */
        if (!(c->reg[0x11] & ISMK_EN)) {
            c->reg[0x01] &= ~IBCR_MSS;                              /* the interface is disabled [CM p.269] */
            if (!logged) {
                logged = true;
                error_printf("sony-a6700-darwin: i2c MSS set with ISMK EN = 0: no START [CM p.269] [A]\n");
            }
        } else if (!c->tx_n) {
            if (!logged) {
                logged = true;
                error_printf("sony-a6700-darwin: i2c START with an empty TX FIFO: nothing sent (fail-closed) [A]\n");
            }
        } else {
            c->reg[0x01] |= IBCR_ACT;
            c->reg[0x04] = (c->reg[0x04] & ~(IBSR_RACK | IBSR_RSA | IBSR_RSC | IBSR_SPC | IBSR_TRX)) |
                           IBSR_FBT | IBSR_TRX | IBSR_BB;
            x->go = true;
            x->addressed = false;
            x->nack_rest = false;
        }
    } else if (was_mss && !now_mss) {                               /* MSS 0: STOP only with INT = 1 [CM p.248] */
        if (act && was_int) {
            i2c_stop(c, x);
        } else if (act) {
            c->reg[0x01] |= IBCR_MSS;                               /* kept: the bus is not released with INT = 0 [A] */
        }
    } else if (was_mss && now_mss && act && was_int && scc) {       /* SCC: repeated START, clears INT [CM p.249-250] */
        c->reg[0x01] &= ~IBCR_INT;
        /* the iteration start is a condition on the bus: RSC is set as SPC is set at a STOP [CM p.259] */
        c->reg[0x04] = (c->reg[0x04] & ~(IBSR_FBT | IBSR_TRX)) | IBSR_FBT | IBSR_TRX | IBSR_RSC;
        i2c_seg_end();
        x->go = true;
        x->addressed = false;
        x->nack_rest = false;
    } else if (was_mss && now_mss && act && was_int && !(b & IBCR_INT)) {  /* INT acknowledged [CM p.251, p.253] */
        x->go = true;
    }
}

/* ISMK (+0x11) write: EN = 0 disables the interface (MSS, ACT, BB and INT clear) [CM p.269]; SM bits are stored */
static void i2c_ismk_write(DwCsio *c, DwMfsX *x, uint8_t b)
{
    bool was_en = c->reg[0x11] & ISMK_EN;

    c->reg[0x11] = b;
    if (was_en && !(b & ISMK_EN)) {
        if (x->addressed) {
            i2c_stop(c, x);
        }
        c->reg[0x01] &= ~(IBCR_MSS | IBCR_ACT | IBCR_INT);
        c->reg[0x04] &= ~IBSR_BB;
    }
}

/*
 * One I2C byte has been shifted (9 bit times). INT is raised only as the DMA = 0 flow of the CM says [CM p.251-253,
 * Figs 2-18/2-20 p.212-213, Figs 2-32/2-33 p.223]: when the send FIFO is empty after the byte (TDRE = 1), on a NACK
 * (of the address or of a data byte), and on a reserved address in the first byte (RSA). Any other byte leaves INT clear,
 * the bus does not wait, and the next queued byte goes on (the glue starts it). RACK holds the answer of the addressed
 * device (1 = NACK) [CM p.256].
 */
static void i2c_byte_end(DwCsio *c, DwMfsX *x, uint8_t sent, uint32_t *lost)
{
    uint8_t ibsr = c->reg[0x04];
    const DwI2cOps *ops = NULL;
    bool ack = false, slave_nack = false, intr = false;

    if (ibsr & IBSR_FBT) {                                          /* the address byte [CM p.256-258] */
        uint8_t hi = sent & 0xF0;

        i2c_seg_end();
        x->a7 = sent >> 1;
        x->rd = sent & 1;
        x->addressed = false;
        x->nack_rest = false;
        ibsr &= ~(IBSR_FBT | IBSR_RSA | IBSR_TRX);
        if (hi == 0x00 || hi == 0xF0) {
            ibsr |= IBSR_RSA;                                       /* reserved address [CM p.257] */
            intr = true;                                            /* RSA in the first byte: INT [CM p.251] */
        }
        if (!x->rd) {
            ibsr |= IBSR_TRX;                                       /* master transmit [CM p.258] */
        }
        ops = dw_i2c_find(x->a7);
        if (ops && ops->start(x->a7, x->rd)) {
            ack = true;
            x->addressed = true;
        } else {
            x->nack_rest = true;
            slave_nack = true;
        }
        i2c_seg_open(x->a7, x->rd, ack);
    } else if (!x->addressed || x->nack_rest) {                     /* no device acknowledged: NACK, nothing delivered */
        slave_nack = true;
    } else if (!x->rd) {                                            /* a data byte to a write device */
        ops = i2c_dev_ops(x->a7);
        ack = ops && ops->write(sent);
        if (!ack) {
            x->nack_rest = true;
            slave_nack = true;
            dw_i2c_seg.data_nack = true;
        } else {
            dw_i2c_seg.len++;
        }
    } else {                                                        /* a dummy byte of a master receive */
        ops = i2c_dev_ops(x->a7);
        if (ops) {
            csio_rx_char(c, ops->read(), lost);
            dw_i2c_seg.len++;
            /* the master's ACK: with the RX FIFO on and WSEL 0, ACK while the TX FIFO holds dummy bytes [CM p.253, item 4] */
            ack = (csio_fe2(c) && !(c->reg[0x01] & IBCR_WSEL)) ? c->tx_n > 0 : (c->reg[0x01] & IBCR_ACKE);
        } else {
            slave_nack = true;
        }
    }
    if (slave_nack) {
        intr = true;                                                /* a NACK: INT [CM p.252, 9th bit] */
    }
    if (c->tx_n == 0) {
        intr = true;                                                /* the send FIFO is empty: TDRE = 1 [CM Fig 2-18] */
    }
    ibsr = (ibsr & ~IBSR_RACK) | (ack ? 0 : IBSR_RACK);
    c->reg[0x04] = ibsr;
    if (intr) {
        c->reg[0x01] |= IBCR_INT;
    }
    x->go = !intr;                                                  /* no INT: the next queued byte goes on at once */
}

/*
 * IBSR write: SPC and RSC are cleared by a written 0 [CM p.259-260]; the other bits are hardware-owned. SSR (+0x05) is the
 * CSIO rule (REC clears ORE).
 */
static void i2c_ibsr_write(DwCsio *c, uint8_t b)
{
    uint8_t clr = IBSR_SPC | IBSR_RSC;

    c->reg[0x04] = (c->reg[0x04] & ~clr) | (c->reg[0x04] & b & clr);
}

/* Register write of a channel. false = refused (a mode or a bit the model does not implement). TDR is handled by the caller. */
static bool mfs_write_reg(DwCsio *c, DwMfsX *x, unsigned r, uint8_t b)
{
    unsigned mode;

    if (r == 0x00) {
        if (((b >> 5) & 7) == DW_MFS_MODE_LIN) {                     /* LIN is not modelled: refused on enable [A] */
            return false;
        }
        return csio_write_byte(c, r, b);
    }
    mode = mfs_mode(c);
    if (mode == DW_MFS_MODE_I2C) {
        switch (r) {
        case 0x01: i2c_ibcr_write(c, x, b); return true;
        case 0x04: i2c_ibsr_write(c, b); return true;
        case 0x10:
            if (b & ISBA_SAEN) {                                    /* slave address detection: not modelled [A] */
                return false;
            }
            c->reg[0x10] = b;
            return true;
        case 0x11: i2c_ismk_write(c, x, b); return true;
        default: break;
        }
    } else if (mode == DW_MFS_MODE_UART || mode == DW_MFS_MODE_UART_MP) {
        if (r == 0x05) {
            if (b & 0x80) {                                         /* REC clears PE, FRE and ORE [CM p.61] */
                c->reg[0x05] &= ~0x38;
            }
            return true;
        }
    }
    return csio_write_byte(c, r, b);
}

/* Register read of a channel. */
static uint8_t mfs_read_reg(const DwCsio *c, unsigned r)
{
    unsigned mode = mfs_mode(c);

    if (r == 0x05 && (mode == DW_MFS_MODE_UART || mode == DW_MFS_MODE_UART_MP)) {
        return csio_read_byte(c, r) | (c->reg[0x05] & 0x30);       /* PE and FRE are stored [CM p.61-62] */
    }
    return csio_read_byte(c, r);
}

/*
 * Starts the next character if the mode allows it: UART (TXE, data held), CSIO master (TXE, MS = 0, data held), I2C (a
 * byte is due: START, repeated START or INT acknowledged). The byte leaves FIFO1 at its start (TDRE, FBYTE1). true = the
 * caller arms the character timer (mfs_char_ns).
 */
static bool mfs_tx_start(DwMfs *m)
{
    DwCsio *c = &m->csio;
    DwMfsX *x = &m->x;
    unsigned mode = mfs_mode(c);
    uint32_t under = 0;
    bool go = false;

    if (c->shifting || !c->tx_n) {
        return false;
    }
    switch (mode) {
    case DW_MFS_MODE_UART:
    case DW_MFS_MODE_UART_MP:
        go = c->reg[0x01] & 0x01;                                   /* TXE */
        break;
    case DW_MFS_MODE_CSIO:
        go = (c->reg[0x01] & 0x01) && !(c->reg[0x01] & 0x40);        /* TXE, master (MS = 0) */
        break;
    case DW_MFS_MODE_I2C:
        go = x->go && (c->reg[0x01] & IBCR_ACT);
        x->go = false;
        break;
    default:
        break;
    }
    if (!go) {
        return false;
    }
    x->sh = csio_char_start(c, &under);
    return true;
}

/*
 * A character's end: UART TX goes to the log; CSIO master receives the SIN byte of the character; I2C completes the byte.
 * sin is the byte the wire carries for this character (the caller's wire model, 0xFF for an idle line).
 */
static void mfs_char_end(DwMfs *m, unsigned ch, uint8_t sin)
{
    DwCsio *c = &m->csio;
    uint32_t lost = 0;

    switch (mfs_mode(c)) {
    case DW_MFS_MODE_UART:
    case DW_MFS_MODE_UART_MP:
        uart_tx_log(&m->x, ch, m->x.sh);
        c->shifting = false;
        break;
    case DW_MFS_MODE_CSIO:
        csio_char_end(c, sin, &lost);
        break;
    case DW_MFS_MODE_I2C:
        i2c_byte_end(c, &m->x, m->x.sh, &lost);
        c->shifting = false;
        break;
    default:
        c->shifting = false;
        break;
    }
}

/*
 * plan AQ: the Base Timer block 0x40025000 as pure C (the glue is dw_bt_* below). 14 channels of the FM3 Base Timer, 0x40 bytes
 * each: ch0..3 +0x000, ch4..7 +0x200, ch8..11 +0x400, ch12 +0x600, ch13 +0x640 [O table 0x394D4]. Register layout per channel
 * [W Keil FM3 device header, BT_RT / BT_PPG / BT_PWM structs; O accesses 0x1A9A4, 0x1B092, 0x1B49C]: +0x00 PCSR (PRLL in PPG),
 * +0x04 PDUT (PRLH in PPG), +0x08 TMR (read only), +0x0C TMCR (16 bit), +0x10 STC, +0x11 TMCR2; the rest of the window is stored by
 * the glue. TMCR: STRG 0 (writing 1 triggers, reads 0), CTEN 1, MDSE 2 (one-shot), OSEL 3, FMD 6:4 (1 PWM, 2 PPG, 3 reload
 * timer), T32 7, EGS 9:8, RTGEN 11, CKS 14:12. STC: UDIR 0, DTIR 1 (PWM only), TGIR 2 (flags, written 0 clears, written 1 keeps
 * [O ISR 0x1A7EC: (STC & ~5) + 1 or + 4]), UDIE 4, DTIE 5, TGIE 6.
 *
 * The modes are exactly the ones the firmware's drivers select [O census of every TMCR value: 0x2034/0x2036/0x2037 and 0x0034,
 * 0x5034 (reload one-shot), 0x2030, 0x1030 (reload periodic), 0x202C, 0x0024 (PPG one-shot), 0x0010/0x0013 (PWM)]. Anything else
 * is refused with a code the glue names (fail-closed).
 *
 * Time model: TMR and the flags are computed from the trigger time, the clock and the reload values when they are read, never
 * from per-period ticks. The trigger loads the counter from PCSR and counts down at the selected clock; the underflow comes
 * (reload + 1) counts later and sets UDIR. One-shot (MDSE) ends there with TMR = 0 held until the next trigger [O the loop
 * 0x16742 waits for ch6 TMR == 0]; periodic reloads. PPG counts PRLL + 1 low and PRLH + 1 high counts, UDIR at the end [W FM3
 * PPG]. PWM counts PCSR + 1 per period, DTIR when the count equals PDUT, UDIR at the period end [W FM3 PWM]. The pin outputs
 * are not modelled [A: no consumer]. A trigger sets TGIR [I]. The glue arms a QEMUTimer only where a flag edge can raise an
 * interrupt (bt_next).
 *
 * Clock [I]: the counters run at 10 MHz divided by CKS [W: 0 /1, 1 /4, 2 /16, 3 /128, 4 /256, CKS3 (TMCR2 bit 0) 8 /512, 9 /1024,
 * 10 /2048, 5..7 external edges]. The 10 MHz come from the firmware's own conversions: microseconds -> counts x5/8 at CKS 2
 * (0x3541A, 1.6 us per count) and the ch9 reload 0x61A7 at CKS 1 = 10.000 ms [O arithmetic]. External edges (ch13 selects CKS 5)
 * have no source: the counter does not advance [A].
 */
#define DW_BT_CH        14
#define DW_BT_NS        100             /* ns per 10 MHz count [I] */
static bool dw_shutter_on = true;   /* darwin-shutter */
#define DW_BT_EXT13_NS  1000000         /* [A] ns per edge on ch13's external input, see dw_bt_write */
#define BT_STRG         0x0001
#define BT_CTEN         0x0002
#define BT_MDSE         0x0004
#define BT_EXT          0x0B80          /* T32 7, EGS 9:8, RTGEN 11: 32 bit mode and the external trigger */
#define BT_FMD(t)       (((t) >> 4) & 7)
#define BT_FMD_PWM      1
#define BT_FMD_PPG      2
#define BT_FMD_RT       3
#define BT_UDIR         0x01
#define BT_DTIR         0x02
#define BT_TGIR         0x04
#define BT_UDIE         0x10
#define BT_DTIE         0x20
#define BT_TGIE         0x40

enum { BTR_PCSR, BTR_PDUT, BTR_TMR, BTR_TMCR, BTR_STC, BTR_TMCR2 };
enum { BT_STORE = -1, BT_OK = 0, BT_R_SPAN, BT_R_RO, BT_R_RUNNING, BT_R_FMD, BT_R_EXT, BT_R_CKS };

static const char *const bt_reg_name[] = { "PCSR", "PDUT", "TMR", "TMCR", "STC", "TMCR2" };

/* NVIC line of each channel [O code 0x1A862..0x1A898]: ch0..7 share IRQ 31 */
static const uint8_t dw_bt_irq[DW_BT_CH] = { 31, 31, 31, 31, 31, 31, 31, 31, 28, 29, 30, 39, 40, 46 };

typedef struct DwBt {
    uint16_t pcsr, pdut, tmcr;      /* +0x00, +0x04, +0x0C (STRG reads 0) */
    uint8_t stc, tmcr2;             /* +0x10 (flags 2:0, enables 6:4), +0x11 (bit 0 = CKS3) */
    bool run;                       /* counting since t0 */
    bool oneshot;                   /* the trigger's MDSE, latched with the values below */
    uint8_t fmd;
    uint32_t tick_ns;               /* 0: external clock, the counter does not advance [A] */
    uint16_t a, b;                  /* PCSR / PRLL and PDUT / PRLH at the trigger */
    int64_t t0;                     /* trigger time, ns */
    uint64_t u_seen, d_seen;        /* underflows and duty matches already in the flags */
    uint16_t hold;                  /* TMR while not counting */
} DwBt;

/* channel of block offset o (0x1000-byte block); -1 outside the channel windows (IO select +0x101, +0x301, ... and the rest) */
static int bt_chan(unsigned o)
{
    unsigned g = o >> 9, w = (o & 0x1FF) >> 6;

    if (g > 3 || (o & 0x1FF) >= (g == 3 ? 0x80u : 0x100u)) {
        return -1;
    }
    return g * 4 + w;
}

/* ns per count for the CKS3:CKS code; 0 = external edges; -1 = undefined (CKS3 with CKS 3..7) */
static int bt_tick_ns(unsigned cks)
{
    static const uint16_t div[5] = { 1, 4, 16, 128, 256 };

    if (cks <= 4) {
        return div[cks] * DW_BT_NS;
    }
    if (cks <= 7) {
        return 0;
    }
    return cks <= 10 ? (512 << (cks - 8)) * DW_BT_NS : -1;
}

static unsigned bt_cks(uint16_t tmcr, uint8_t tmcr2)
{
    return ((tmcr2 & 1u) << 3) | ((tmcr >> 12) & 7u);
}

/* counts from the trigger to the underflow */
static uint32_t bt_period(const DwBt *t)
{
    return t->fmd == BT_FMD_PPG ? (uint32_t)t->a + t->b + 2 : (uint32_t)t->a + 1;
}

static uint64_t bt_counts(const DwBt *t, int64_t now)
{
    if (!t->tick_ns || now <= t->t0) {
        return 0;
    }
    return (uint64_t)(now - t->t0) / t->tick_ns;
}

/* underflows and duty matches within the first n counts; a one-shot has at most one of each */
static void bt_events(const DwBt *t, uint64_t n, uint64_t *u, uint64_t *d)
{
    uint32_t p = bt_period(t);

    *u = n / p;
    *d = 0;
    if (t->fmd == BT_FMD_PWM && t->b <= t->a) {
        uint32_t k = t->a - t->b;               /* the count equals PDUT after PCSR - PDUT counts */

        *d = n >= k ? 1 + (n - k) / p : 0;
    }
    if (t->oneshot) {
        *u = *u > 1 ? 1 : *u;
        *d = *d > 1 ? 1 : *d;
    }
}

/* flags of the events up to now; a one-shot that has underflowed stops with TMR = 0 */
static void bt_sync(DwBt *t, int64_t now)
{
    uint64_t u, d;

    if (!t->run) {
        return;
    }
    bt_events(t, bt_counts(t, now), &u, &d);
    if (u > t->u_seen) {
        t->stc |= BT_UDIR;
    }
    if (d > t->d_seen) {
        t->stc |= BT_DTIR;
    }
    t->u_seen = u;
    t->d_seen = d;
    if (t->oneshot && u) {
        t->run = false;
        t->hold = 0;
    }
}

/* the current down count (the caller synced) */
static uint16_t bt_tmr(const DwBt *t, int64_t now)
{
    uint64_t n, p;

    if (!t->run) {
        return t->hold;
    }
    p = bt_period(t);
    n = bt_counts(t, now) % p;
    if (t->fmd == BT_FMD_PPG) {
        return n < (uint64_t)t->a + 1 ? t->a - n : t->b - (n - t->a - 1);
    }
    return t->a - n;
}

static void bt_trigger(DwBt *t, int64_t now)
{
    int ns = bt_tick_ns(bt_cks(t->tmcr, t->tmcr2));

    t->run = true;
    t->fmd = BT_FMD(t->tmcr);
    t->oneshot = t->tmcr & BT_MDSE;
    t->tick_ns = ns > 0 ? ns : 0;
    t->a = t->pcsr;
    t->b = t->pdut;
    t->t0 = now;
    t->u_seen = t->d_seen = 0;
    t->stc |= BT_TGIR;                          /* [I] a start trigger is a trigger */
}

/*
 * Interrupt requests of a channel [W MP 7-3 Table 4-1 p.367 (PDF 369)]: IRQ0 = underflow (UDIR and UDIE), in PWM mode also
 * the duty match (DTIR and DTIE); IRQ1 = start trigger (TGIR and TGIE).
 */
static bool bt_irq0(const DwBt *t)
{
    return (t->stc & (BT_UDIR | BT_UDIE)) == (BT_UDIR | BT_UDIE) ||
           (BT_FMD(t->tmcr) == BT_FMD_PWM && (t->stc & (BT_DTIR | BT_DTIE)) == (BT_DTIR | BT_DTIE));
}

static bool bt_irq1(const DwBt *t)
{
    return (t->stc & (BT_TGIR | BT_TGIE)) == (BT_TGIR | BT_TGIE);
}

/* level of NVIC line irq: the OR over the channels on it */
static bool bt_line(const DwBt *bt, unsigned irq)
{
    for (unsigned ch = 0; ch < DW_BT_CH; ch++) {
        if (dw_bt_irq[ch] == irq && (bt_irq0(&bt[ch]) || bt_irq1(&bt[ch]))) {
            return true;
        }
    }
    return false;
}

/*
 * IRQ031MON (+0x90 of the IRQ batch block) [W MP 7-3 §4.19 p.366-367 (PDF 368-369)]: bit 2n = IRQ0 and bit 2n + 1 = IRQ1 of
 * Base Timer channel n (0..7). [O handler 0x1ABD6]: it reads +0x90, takes bits 2n+1:2n of channel n (lsrs by 2n, lsls #30), and
 * runs the channel's ISR when that pair is non-zero and the channel's mode byte is set. The ISRs of ch8..13 (0x1AC02..0x1AC5C)
 * read no monitor word.
 */
static uint32_t bt_irq31mon(const DwBt *bt)
{
    uint32_t w = 0;

    for (unsigned ch = 0; ch < 8; ch++) {
        w |= (uint32_t)bt_irq0(&bt[ch]) << (2 * ch);
        w |= (uint32_t)bt_irq1(&bt[ch]) << (2 * ch + 1);
    }
    return w;
}

/*
 * Time of the next flag edge that can raise an interrupt: its enable is set and its flag is clear. -1 = none. A flag that is
 * already set, or an edge without its enable, needs no timer: the flags are materialised when the registers are read (bt_sync).
 */
static int64_t bt_next(const DwBt *t)
{
    int64_t when = -1, w;
    uint32_t p;

    if (!t->run || !t->tick_ns) {
        return -1;
    }
    p = bt_period(t);
    if ((t->stc & BT_UDIE) && !(t->stc & BT_UDIR) && !(t->oneshot && t->u_seen)) {
        when = t->t0 + (int64_t)((t->u_seen + 1) * p) * t->tick_ns;
    }
    if (t->fmd == BT_FMD_PWM && (t->stc & BT_DTIE) && !(t->stc & BT_DTIR) && t->b <= t->a &&
        !(t->oneshot && t->d_seen)) {
        w = t->t0 + (int64_t)((t->a - t->b) + t->d_seen * p) * t->tick_ns;
        if (when < 0 || w < when) {
            when = w;
        }
    }
    return when;
}

/* the register (BTR_*) an access of size bytes at channel offset o lies in, with the byte offset in it; -1 = in no register, -2 = across registers */
static int bt_locate(unsigned o, unsigned size, unsigned *lo)
{
    static const uint8_t off[6] = { 0x00, 0x04, 0x08, 0x0C, 0x10, 0x11 }, len[6] = { 2, 2, 2, 2, 1, 1 };

    for (unsigned r = 0; r < 6; r++) {
        if (o + size > off[r] && o < off[r] + len[r]) {
            if (o >= off[r] && o + size <= off[r] + len[r]) {
                *lo = o - off[r];
                return r;
            }
            return -2;
        }
    }
    return -1;
}

static uint32_t bt_reg(const DwBt *t, int r, int64_t now)
{
    switch (r) {
    case BTR_PCSR:  return t->pcsr;
    case BTR_PDUT:  return t->pdut;
    case BTR_TMR:   return bt_tmr(t, now);
    case BTR_TMCR:  return t->tmcr;
    case BTR_STC:   return t->stc;
    default:        return t->tmcr2;
    }
}

/*
 * Read size bytes at channel offset o. BT_STORE: the glue reads its stored bytes; BT_R_SPAN: refused (an access across
 * registers is not a firmware pattern [O: strh/ldrh on the 16 bit registers, strb/ldrb on STC and TMCR2]).
 */
static int bt_rd(DwBt *t, unsigned o, unsigned size, int64_t now, uint32_t *v)
{
    unsigned lo = 0;
    int r = bt_locate(o, size, &lo);

    if (r < 0) {
        return r == -2 ? BT_R_SPAN : BT_STORE;
    }
    bt_sync(t, now);
    *v = (bt_reg(t, r, now) >> (8 * lo)) & ((1u << (8 * size)) - 1);
    return BT_OK;
}

/*
 * Write size bytes at channel offset o (the register is merged with the bytes written). Returns BT_OK, BT_STORE (the glue stores
 * the bytes: not a register) or a refusal code the glue names (nothing changes then): across registers, TMR, PCSR or PDUT while
 * the channel counts (the FM3 loads them at the next reload; no driver does this [O: every writer clears TMCR first, 0x1A9A4,
 * 0x1B092, 0x1B49C; the PWM duty write 0xB1CE is the exception, it is kept for the next trigger [A: nothing reads DTIR or TMR of a
 * PWM channel]]), a start (CTEN or STRG) with FMD 0, 4..7, T32, EGS or RTGEN, an undefined clock code. TMCR with FMD 0 and no CTEN
 * or STRG is the FM3 reset: it stops the counter and keeps the flags. CTEN 0 stops it too.
 */
static int bt_wr(DwBt *t, unsigned o, unsigned size, uint32_t val, int64_t now)
{
    unsigned lo = 0;
    int r = bt_locate(o, size, &lo);
    uint32_t mask, v;

    if (r < 0) {
        return r == -2 ? BT_R_SPAN : BT_STORE;
    }
    bt_sync(t, now);
    mask = ((1u << (8 * size)) - 1) << (8 * lo);
    v = (bt_reg(t, r, now) & ~mask) | ((val << (8 * lo)) & mask);
    switch (r) {
    case BTR_TMR:
        return BT_R_RO;
    case BTR_PCSR:
    case BTR_PDUT:
        if (t->run && (r == BTR_PCSR || t->fmd != BT_FMD_PWM)) {
            return BT_R_RUNNING;
        }
        if (r == BTR_PCSR) {
            t->pcsr = v;
        } else {
            t->pdut = v;
        }
        return BT_OK;
    case BTR_TMCR:
        if (v & BT_EXT) {
            return BT_R_EXT;
        }
        if (bt_tick_ns(bt_cks(v, t->tmcr2)) < 0) {
            return BT_R_CKS;
        }
        if ((v & (BT_CTEN | BT_STRG)) && (BT_FMD(v) < BT_FMD_PWM || BT_FMD(v) > BT_FMD_RT)) {
            return BT_R_FMD;
        }
        t->tmcr = v & ~BT_STRG;
        if (!(v & BT_CTEN) || !BT_FMD(v)) {
            t->hold = bt_tmr(t, now);
            t->run = false;
        } else if (v & BT_STRG) {
            bt_trigger(t, now);
        }
        return BT_OK;
    case BTR_STC:
        t->stc = (t->stc & v & 0x07) | (v & 0x70);      /* flags: written 0 clears; enables */
        return BT_OK;
    default:
        if (bt_tick_ns(bt_cks(t->tmcr, v)) < 0) {
            return BT_R_CKS;
        }
        t->tmcr2 = v & 1;
        return BT_OK;
    }
}

static const char *bt_why(int code)
{
    switch (code) {
    case BT_R_SPAN:     return "an access across registers is not a firmware pattern";
    case BT_R_RO:       return "TMR is read only";
    case BT_R_RUNNING:  return "PCSR/PDUT written while the channel counts (not modelled)";
    case BT_R_FMD:      return "start (CTEN or STRG) with an FMD other than PWM 1, PPG 2, reload timer 3 (reset and PWC are not modelled)";
    case BT_R_EXT:      return "T32, EGS or RTGEN set (32 bit mode and the external trigger are not modelled)";
    default:            return "undefined clock select (CKS3 with CKS 3..7)";
    }
}

/*
 * IO select bytes +0x101, +0x301, +0x501, +0x701 [O 0x1AA84; the only writer 0xACBA stores 0 at boot]: 0 = every channel on its
 * own. A non-zero byte pairs channels [W FM3 BTIOSEL], which no driver selects: refused.
 */
static bool bt_iosel_nonzero(unsigned o, unsigned size, uint32_t val)
{
    for (unsigned i = 0; i < size; i++) {
        unsigned a = o + i;

        if ((a == 0x101 || a == 0x301 || a == 0x501 || a == 0x701) && ((val >> (8 * i)) & 0xFF)) {
            return true;
        }
    }
    return false;
}
/* test-block-end: darwin-fm3-core */

/* ------------------------------------------------------------------ file-scope state */

/*
 * darwin-mcu-rev [A], default on: 0x4002F000 bits 1:0.  The firmware reads it once (0x6988): revision = field + 1, and
 * only asks "revision >= 2" (0x69B4).  With revision 1 the boot-time watch on ADC unit 1 keeps the comparator callback
 * slot and the first curtain event of a shot is lost, so a camera that takes pictures reads at least 1 there [I]; the
 * value itself is not measured [U].  =off: 0.
 */
#define DW_MCU_REV_CODE     1       /* [A] revision 2 */
static bool dw_mcu_rev_on = true;
enum { BK_STORE, BK_RAZ, BK_CRG, BK_IRQMON, BK_GPIO, BK_ADC, BK_CRC, BK_MFS5, BK_MFS0,
       BK_MFS3, BK_DMAC, BK_LVD, BK_EXTI, BK_MFS,       /* BK_MFS: MFS ch.1, 2, 4, 6, 7 (plan Z.1) */
       BK_BT,                                           /* BK_BT: Base Timer (plan AQ); base-timer=off: BK_STORE */
       BK_RTC,                                          /* BK_RTC: the polled RTC bits (plan AS) */
       BK_OCU };                                        /* BK_OCU: 32-bit timer and compare; darwin-ocu=off: BK_STORE */

typedef struct DwBlock {
    uint32_t base, size;
    int kind;
    const char *name;
    bool seen;
} DwBlock;

/* [O harness] every block darwin_core.bin touches from reset to its first SIO exchange */
static DwBlock dw_blocks[] = {
    { 0x40000000, 0x1000, BK_STORE,  "flash-if" },
    { 0x40010000, 0x1000, BK_CRG,    "crg" },
    { 0x40011000, 0x1000, BK_STORE,  "hw-wdt" },
    { 0x40023000, 0x1000, BK_OCU,    "frt32-ocu" },
    { 0x40025000, 0x1000, BK_BT,     "base-timer" },
    { 0x40027000, 0x0200, BK_ADC,    "adc" },
    { 0x4002E000, 0x1000, BK_STORE,  "cr-trim" },
    { 0x4002F000, 0x1000, BK_RAZ,    "blk-2f000" },  /* +0 bits 1:0: the MCU revision (darwin-mcu-rev) */
    { 0x40030000, 0x1000, BK_EXTI,   "ext-int" },
    { 0x40031000, 0x1000, BK_IRQMON, "irq-batch" },
    { 0x40033000, 0x1000, BK_GPIO,   "gpio" },
    { 0x40035000, 0x1000, BK_LVD,    "lvd-dstb" },
    { 0x40038000, 0x0100, BK_MFS0,   "mfs0" },
    { 0x40038100, 0x0100, BK_MFS,    "mfs1" },
    { 0x40038200, 0x0100, BK_MFS,    "mfs2" },
    { 0x40038300, 0x0100, BK_MFS3,   "mfs3" },
    { 0x40038400, 0x0100, BK_MFS,    "mfs4" },
    { 0x40038500, 0x0100, BK_MFS5,   "mfs5" },
    { 0x40038600, 0x0100, BK_MFS,    "mfs6" },
    { 0x40038700, 0x0100, BK_MFS,    "mfs7" },
    { 0x40039000, 0x1000, BK_CRC,    "crc" },
    { 0x4003B000, 0x1000, BK_RTC,    "rtc" },
    { 0x40060000, 0x1000, BK_DMAC,   "dmac" },
};

typedef struct DwState {
    uint8_t io[DW_IO_SIZE];         /* stored register bytes, indexed by offset from 0x40000000 */
    qemu_irq nvic[DW_NUM_IRQ];
    bool refused;
    uint64_t refusals;
    /* darwin-adc / darwin-pins */
    int32_t adc_val[2][32];         /* -1 = not given */
    uint16_t pin_mask[16], pin_level[16];
    /* ADC scan FIFOs */
    uint32_t adc_fifo[2][DW_ADC_FIFO];
    unsigned adc_n[2], adc_convs, adc_empty_logs;
    uint32_t adc_pfifo[2][4];                   /* priority conversion FIFO */
    unsigned adc_pn[2];
    /* CRC unit */
    uint16_t crc;
    /* MFS5 CSIO slave (plan X.1: registers and FIFOs in csio) and EXTI (plan X.2) */
    DwCsio csio;                    /* unused since plan Z.1: the channels are dw_mfs[] (kept for the layout) */
    DwExti exti;
    bool rdr_empty_logged;          /* unused since plan Z.1 (dw_mfs_rdr_logged[]) */
    /* J.1 case counts (XFERs answered with the slave off, with a TX underrun, with an RX overrun) */
    uint64_t off_xfers, under_xfers, ore_xfers;
    /* link */
    bool link_dead;
    uint64_t xfers;
    Error *blocker;
} DwState;

static DwState dw;

static int64_t dw_icount(void)
{
    return icount_enabled() ? icount_get_raw() : -1;
}

static void dw_refuse(const char *fmt, ...) G_GNUC_PRINTF(1, 2);

static void dw_refuse(const char *fmt, ...)
{
    va_list ap;
    char *msg;

    dw.refusals++;
    if (dw.refused) {
        return;
    }
    dw.refused = true;
    va_start(ap, fmt);
    msg = g_strdup_vprintf(fmt, ap);
    va_end(ap);
    error_printf("sony-a6700-darwin: REFUSE %s (icount %" PRId64 "); stopping the run\n", msg,
                 dw_icount());
    g_free(msg);
    qemu_system_shutdown_request(SHUTDOWN_CAUSE_HOST_ERROR);
}

static uint32_t st_get(uint32_t off, unsigned size)
{
    uint32_t v = 0;

    for (unsigned i = 0; i < size; i++) {
        v |= (uint32_t)dw.io[off + i] << (8 * i);
    }
    return v;
}

static void st_put(uint32_t off, unsigned size, uint32_t v)
{
    for (unsigned i = 0; i < size; i++) {
        dw.io[off + i] = v >> (8 * i);
    }
}

/* Bytes [o, o + size) of a register word w located at word offset wo. */
static uint32_t word_part(uint32_t w, uint32_t wo, uint32_t o, unsigned size)
{
    uint64_t v = w >> (8 * (o - wo));

    return size == 4 ? (uint32_t)v : (uint32_t)(v & ((1u << (8 * size)) - 1));
}

/* ------------------------------------------------------------------ CRG, IRQ batch read, GPIO */

/*
 * CRG 0x40010000: SCM_CTL +0x00, SCM_STR +0x04.  [O] 0x4834..0x4846 and 0x52A8..0x52CE set
 * SCM_CTL bit 3, then bit 1, write 0x2A, and poll SCM_STR until the ready bits (and the clock
 * source field) match.  [I FM3] SCM_STR = SCM_CTL & 0xFA (RCS 7:5, PLRDY 4, SORDY 3, MORDY 1),
 * ready at once [A].  Everything else in the block is stored.
 */
static uint32_t crg_read(uint32_t off, uint32_t o, unsigned size)
{
    uint32_t v = st_get(off, size);

    if (o <= 4 && o + size > 4) {
        unsigned sh = 8 * (4 - o);

        v = (v & ~(0xFFu << sh)) | ((uint32_t)(dw.io[off - o] & 0xFA) << sh);
    }
    return v;
}

/* sp804 masked interrupt status of timer 1 / 2 (MIS +0x14 / +0x34) */
static uint32_t dtim_mis(unsigned t)
{
    return address_space_ldl_le(&address_space_memory, 0x40015014 + 0x20 * t,
                                MEMTXATTRS_UNSPECIFIED, NULL) & 1;
}

/*
 * Darwin's power state word (SRAM 0x200026D4, [O] main 0x96EA sets 1 "Seton", InitCom 0x4D0E arms
 * the AP link after it).  Read with no side effect (K.2): the boundary JSON and the MFS5 enable log.
 */
static uint32_t dw_power_state(void)
{
    return address_space_ldl_le(&address_space_memory, DW_POWER_STATE, MEMTXATTRS_UNSPECIFIED, NULL);
}

/*
 * Base Timer 0x40025000 (plan AQ; the register rules and the time model are the pure block bt_* above). Replaces the stored
 * block: the power sequencer's step 0x0A arms ch11 (0x2B1FC -> 0x3541A, one-shot reload 0x14C0 = 8.5 ms) and waits for its
 * IRQ 39 [O]. Each channel's timer (QEMU_CLOCK_VIRTUAL) is armed only for a flag edge that can raise an interrupt; every STC or
 * TMCR write, timer expiry and register read recomputes the NVIC lines from the flags. base-timer=off restores the stored block.
 */
static bool dw_base_timer = true;       /* base-timer */
/*
 * nvic-level-yield (patch 0025): MFS5 RX (IRQ 21) and TX (IRQ 22) have equal priority and each ISR returns without clearing its
 * level source; the second ISR to run completes the transfer [O 0xBB46/0xBBF2]. With both lines pending at one cpsie (the idle
 * window 0x7162..0x7222 is masked for 123 instructions) the returning IRQ 21 would win every arbitration and IRQ 22 never ran
 * (storm, 0xBB46 x 585,013 in bm-panel). The part cannot be racing at that rate, so a returning level IRQ yields to an already
 * pending exception of the same priority [I].
 */
static bool dw_nvic_level_yield = true; /* nvic-level-yield */
static DwBt dw_bt[DW_BT_CH];
static QEMUTimer *dw_bt_timer[DW_BT_CH];

/* the NVIC lines: the OR over the channels of each IRQ (31 is shared by ch0..7), set where the level changed */
static void dw_bt_lines(void)
{
    static const uint8_t irqs[] = { 28, 29, 30, 31, 39, 40, 46 };
    static bool level[ARRAY_SIZE(irqs)];

    for (unsigned i = 0; i < ARRAY_SIZE(irqs); i++) {
        bool l = bt_line(dw_bt, irqs[i]);

        if (l != level[i]) {
            level[i] = l;
            qemu_set_irq(dw.nvic[irqs[i]], l);
        }
    }
}

static void dw_bt_arm(unsigned ch)
{
    int64_t when = bt_next(&dw_bt[ch]);

    if (when < 0) {
        timer_del(dw_bt_timer[ch]);
    } else {
        timer_mod(dw_bt_timer[ch], when);
    }
}

static void dw_bt_fire(void *opaque)
{
    unsigned ch = (unsigned)(uintptr_t)opaque;

    bt_sync(&dw_bt[ch], qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    dw_bt_arm(ch);
    dw_bt_lines();
}

/* IRQ031MON for irqmon_read: the flags of ch0..7 up to now */
static uint32_t dw_bt_irq31mon(void)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    for (unsigned ch = 0; ch < 8; ch++) {
        bt_sync(&dw_bt[ch], now);
    }
    dw_bt_lines();
    return bt_irq31mon(dw_bt);
}

static bool dw_bt_read(uint32_t off, uint32_t o, unsigned size, uint32_t *v)
{
    int ch = bt_chan(o), r;

    if (ch < 0) {
        *v = st_get(off, size);                     /* IO select and the unused rest of the block */
        return true;
    }
    r = bt_rd(&dw_bt[ch], o & 0x3F, size, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), v);
    if (r == BT_STORE) {
        *v = st_get(off, size);
        return true;
    }
    dw_bt_lines();                                  /* the read may have materialised a flag */
    return r == BT_OK;
}

static void dw_adc_trig_arm(unsigned u);

static bool dw_bt_write(uint32_t off, uint32_t o, unsigned size, uint32_t val)
{
    static bool ext_logged;
    int ch = bt_chan(o), r;

    if (ch < 0) {
        if (bt_iosel_nonzero(o, size, val)) {
            dw_refuse("base-timer: IO select +0x%x <- 0x%x pairs channels (not modelled; no driver selects it)", o, val);
        } else {
            st_put(off, size, val);
        }
        return true;
    }
    r = bt_wr(&dw_bt[ch], o & 0x3F, size, val, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    if (r == BT_STORE) {
        st_put(off, size, val);
        return true;
    }
    if (r == BT_R_SPAN) {
        return false;                               /* named by the dispatcher: +0x%x size %u is not modelled */
    }
    if (r != BT_OK) {
        unsigned lo;
        int reg = bt_locate(o & 0x3F, size, &lo);       /* a refusal other than BT_R_SPAN comes from a register */

        dw_refuse("base-timer ch%d %s <- 0x%x (+0x%x size %u): %s", ch, bt_reg_name[reg], val, o, size, bt_why(r));
        return true;
    }
    /*
     * ch13's external input [O: CKS 5, one-shot over 89 edges with the underflow interrupt, started when the shutter's
     * cam motor stops; that interrupt (0x1B176) alone runs the sequence the capture waits for at 0x1E100, and without it
     * the capture never ends].  What drives the pin is [U]; an edge per millisecond is [A].  Part of darwin-shutter.
     */
    if (ch == 13 && dw_shutter_on && dw_bt[ch].run && !dw_bt[ch].tick_ns) {
        dw_bt[ch].tick_ns = DW_BT_EXT13_NS;
    }
    if (dw_bt[ch].run && !dw_bt[ch].tick_ns && !ext_logged) {
        ext_logged = true;
        error_printf("sony-a6700-darwin: base-timer ch%d selects an external clock (TMCR 0x%04x): no source is modelled, "
                     "the counter does not advance [A] (logged once)\n", ch, dw_bt[ch].tmcr);
    }
    dw_bt_arm(ch);
    dw_bt_lines();
    if (ch == 9) {                                  /* the ADC's timer trigger follows ch.9 */
        dw_adc_trig_arm(0);
        dw_adc_trig_arm(1);
    }
    return true;
}

/*
 * IRQ batch-read block 0x40031000 [W MP ch.1-20 p.711-716]: DRQSEL +0x00 (read, written 0 by SioStart [O]) is stored;
 * IRQ14MON +0x4C bit 0 = dual timer 1, bit 1 = dual timer 2 interrupt [O handler 0x1AE97 reads it, I FM3 layout].
 * plan AQ: IRQ031MON +0x90 = the Base Timer ch0..7 requests, live from the timer state (dw_bt_irq31mon; base-timer=off: not
 * modelled); the single-channel IRQs 28..30, 39, 40, 46 have no monitor read [O 0x1AC02..0x1AC5C].
 * plan X.2: IRQCMODE +0x0C (bit 0, reset 0 [W MP p.382]; the firmware never writes it [O]); RCINTSEL0 +0x210 and
 * RCINTSEL1 +0x214 (stored; non-zero is refused, the single-channel selection is not modelled [W MP §4.32-4.33
 * p.383-386]); IRQ04MON +0x24, IRQ05MON +0x28, IRQ12MON +0x44, IRQ13MON +0x48 read the batch of the EXTI line
 * (exti_line_of; IRQCMODE does not change it). Any other offset is a REFUSE.
 */
static bool dw_exti_fm3 = true;         /* darwin-exti-fm3 */

static void dw_exti_update(void);

static bool irqmon_line(unsigned line, uint32_t *v)
{
    if (!dw_exti_fm3) {
        return false;
    }
    *v = exti_batch(&dw.exti, line);
    return true;
}

static uint32_t dw_mfs_irqmon(unsigned ch);

/*
 * darwin-ocu [I], default on: the 32-bit free-run timer with two output compare channels at 0x40023000 [I: the register
 * layout and bit positions of the FM family's 32-bit FRT and OCU, which the driver 0x1B19C-0x1B4F0 matches]. TCCP +0x00,
 * TCDT +0x04, TCSA +0x08 (CLK 3:0, SCLR 4, STOP 6), OCCP0/1 +0x14/+0x18, OCS +0x1C (CST 0/1, IOE 4/5, IOP 6/7:
 * written 0 clears, 1 keeps). The count clock is PCLK 10 MHz [I] / 2^CLK: with CLK = 1 the firmware's 5 ticks per us
 * (0xAF44) [O]. A compare match sets IOP. Channel 0 drives NVIC 32 and channel 1 NVIC 33 while IOP and IOE are set;
 * bit 0 of IRQ032MON / IRQ033MON names it (handlers 0x1B23B / 0x1B405) [O code]. The mechanism sequencer's exposure
 * times run on it.
 */
#define DW_OCU_PCLK_NS  100     /* [I] */
#define DW_OCU_IRQ      32      /* ch. 0; ch. 1 is the next one */
static bool dw_ocu_on = true;
static struct {
    uint32_t tccp, occp[2], count;      /* count: at base_ns */
    uint16_t tcsa, ocs;
    int64_t base_ns;
} dw_ocu = { .tccp = UINT32_MAX, .tcsa = 0x40 };
static QEMUTimer *dw_ocu_timer;

/* test-block-begin: darwin-ocu */
/* ticks from count to the next count == occp, counting up modulo tccp + 1 (a full period when equal now) */
static uint64_t dw_ocu_delta(uint32_t count, uint32_t occp, uint32_t tccp)
{
    uint64_t period = (uint64_t)tccp + 1;
    uint64_t d = (occp + period - count) % period;

    return d ? d : period;
}
/* test-block-end: darwin-ocu */

static int64_t dw_ocu_tick_ns(void)
{
    return (int64_t)DW_OCU_PCLK_NS << (dw_ocu.tcsa & 0xF);
}

static void dw_ocu_line(void)
{
    for (unsigned ch = 0; ch < 2; ch++) {
        qemu_set_irq(dw.nvic[DW_OCU_IRQ + ch], dw_ocu.ocs >> 6 & dw_ocu.ocs >> 4 & BIT(ch) ? 1 : 0);
    }
}

/* advances the count to now and sets IOP for every match passed on the way */
static void dw_ocu_sync(void)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint64_t n;

    if (dw_ocu.tcsa & 0x40) {
        dw_ocu.base_ns = now;
        return;
    }
    n = (now - dw_ocu.base_ns) / dw_ocu_tick_ns();
    for (unsigned ch = 0; ch < 2; ch++) {
        if ((dw_ocu.ocs & BIT(ch)) && n >= dw_ocu_delta(dw_ocu.count, dw_ocu.occp[ch], dw_ocu.tccp)) {
            dw_ocu.ocs |= BIT(6 + ch);
        }
    }
    dw_ocu.count = (dw_ocu.count + n) % ((uint64_t)dw_ocu.tccp + 1);
    dw_ocu.base_ns += n * dw_ocu_tick_ns();
}

static void dw_ocu_arm(void)
{
    int64_t when = INT64_MAX;

    for (unsigned ch = 0; ch < 2 && !(dw_ocu.tcsa & 0x40); ch++) {
        if (dw_ocu.ocs & BIT(ch)) {
            when = MIN(when, dw_ocu.base_ns +
                       (int64_t)dw_ocu_delta(dw_ocu.count, dw_ocu.occp[ch], dw_ocu.tccp) * dw_ocu_tick_ns());
        }
    }
    if (when == INT64_MAX) {
        timer_del(dw_ocu_timer);
    } else {
        timer_mod(dw_ocu_timer, when);
    }
    dw_ocu_line();
}

static void dw_ocu_fire(void *opaque)
{
    dw_ocu_sync();
    dw_ocu_arm();
}

static bool dw_ocu_read(uint32_t off, uint32_t o, unsigned size, uint32_t *v)
{
    uint32_t reg = o & ~3u, w;

    if (!dw_ocu_on || o + size > reg + 4) {
        *v = st_get(off, size);
        return true;
    }
    dw_ocu_sync();
    dw_ocu_line();
    switch (reg) {
    case 0x00: w = dw_ocu.tccp; break;
    case 0x04: w = dw_ocu.count; break;
    case 0x08: w = dw_ocu.tcsa; break;
    case 0x14: w = dw_ocu.occp[0]; break;
    case 0x18: w = dw_ocu.occp[1]; break;
    case 0x1C: w = dw_ocu.ocs; break;
    default: w = st_get(off - o + reg, 4); break;
    }
    *v = word_part(w, reg, o, size);
    return true;
}

static bool dw_ocu_write(uint32_t off, uint32_t o, unsigned size, uint32_t val)
{
    uint32_t reg = o & ~3u, sh = 8 * (o - reg), old = 0, mask, w;

    if (!dw_ocu_on || o + size > reg + 4) {
        st_put(off, size, val);
        return true;
    }
    if (!dw_ocu_timer) {
        dw_ocu_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, dw_ocu_fire, NULL);
    }
    dw_ocu_sync();
    mask = (size == 4 ? 0xFFFFFFFFu : ((1u << (8 * size)) - 1)) << sh;
    switch (reg) {
    case 0x00: old = dw_ocu.tccp; break;
    case 0x04: old = dw_ocu.count; break;
    case 0x08: old = dw_ocu.tcsa; break;
    case 0x14: old = dw_ocu.occp[0]; break;
    case 0x18: old = dw_ocu.occp[1]; break;
    case 0x1C: old = dw_ocu.ocs; break;
    default: st_put(off, size, val); return true;
    }
    w = (old & ~mask) | ((val << sh) & mask);
    switch (reg) {
    case 0x00: dw_ocu.tccp = w; break;
    case 0x04: dw_ocu.count = w; break;
    case 0x08:
        if (w & 0x10) {
            dw_ocu.count = 0;
        }
        dw_ocu.tcsa = w & ~0x10u;
        break;
    case 0x14: dw_ocu.occp[0] = w; break;
    case 0x18: dw_ocu.occp[1] = w; break;
    case 0x1C: dw_ocu.ocs = (w & ~0xC0u) | (old & w & 0xC0); break;
    }
    dw_ocu_arm();
    return true;
}

static bool irqmon_read(uint32_t off, uint32_t o, unsigned size, uint32_t *v)
{
    uint32_t wo = o & ~3u;
    unsigned line = 0;

    if (o >= 0x50 && o + size <= 0x58) {                       /* plan AS: IRQ15MON / IRQ16MON, MFS ch.0 / ch.1 */
        *v = word_part(dw_mfs_irqmon((wo - 0x50) / 4), wo, o, size);
        return true;
    }

    if (o >= 0x4C && o + size <= 0x50) {
        *v = word_part(dtim_mis(0) | (dtim_mis(1) << 1), 0x4C, o, size);
        return true;
    }
    if (dw_base_timer && o >= 0x90 && o + size <= 0x94) {      /* plan AQ: IRQ031MON, Base Timer ch0..7 */
        *v = word_part(dw_bt_irq31mon(), 0x90, o, size);
        return true;
    }
    if (dw_ocu_on && o >= 0x94 && o + size <= 0x9C && o + size <= (o & ~3u) + 4) {  /* IRQ032MON, IRQ033MON */
        unsigned ch = (o - 0x94) / 4;

        *v = word_part(dw_ocu.ocs >> (6 + ch) & dw_ocu.ocs >> (4 + ch) & 1, 0x94 + 4 * ch, o, size);
        return true;
    }
    if (o + size <= 4) {
        *v = st_get(off, size);
        return true;
    }
    if (o >= 0x0C && o + size <= 0x10) {
        *v = st_get(off, size);
        return true;
    }
    if (o >= 0x210 && o + size <= 0x218) {
        *v = st_get(off, size);
        return true;
    }
    if (dw_exti_fm3 && o + size <= wo + 4) {
        switch (wo) {
        case 0x24: line = 4; break;
        case 0x28: line = 5; break;
        case 0x44: line = 12; break;
        case 0x48: line = 13; break;
        default: break;
        }
    }
    if (!line) {
        return false;
    }
    {
        uint32_t w = 0;

        if (!irqmon_line(line, &w)) {
            return false;
        }
        *v = word_part(w, wo, o, size);
    }
    return true;
}

static void dw_drq_changed(void);
static bool irqmon_write(uint32_t off, uint32_t o, unsigned size, uint32_t val)
{
    if (o + size <= 4) {                                  /* DRQSEL */
        st_put(off, size, val);
        dw_drq_changed();
        return true;
    }
    if (o >= 0x0C && o + size <= 0x10) {                  /* IRQCMODE: stored, does not move the EXTI lines */
        st_put(off, size, val);
        return true;
    }
    if (o >= 0x210 && o + size <= 0x218) {                /* RCINTSEL0/1 */
        for (unsigned i = 0; i < size; i++) {
            if ((val >> (8 * i)) & 0xFF) {
                dw_refuse("irq-batch: RCINTSEL 0x%08x selects an interrupt factor (not modelled, "
                          "plan X.2)", val);
                return true;
            }
        }
        st_put(off, size, 0);
        return true;
    }
    return false;
}

/*
 * EXTI 0x40030000 (plan X.2, model X1) [W MP ch.8 p.427-435]. The registers are the pure block above; this is the
 * glue. The pad inputs are the GPIO input level of each pin: the PCR pull-up baseline, overridden by darwin-pins and
 * board-pin [I, as PDIR]. The IRQ lines are the firmware's stub layout (exti_line_of). =off (darwin-exti-fm3): the
 * registers are stored only, as before plan X.2.
 */
static void dw_dmac_request(unsigned idreq, bool level);
static void dw_dmac_service(void);
static void dw_exti_update(void)
{
    static const uint8_t lines[] = { 4, 5, 6, 7, 8, 11, 12, 13, 41 };
    uint16_t inp[17];
    DwExti nvic;
    uint32_t drq = st_get(0x31000, 4);

    if (!dw_exti_fm3) {
        return;
    }
    for (unsigned p = 0; p < 16; p++) {
        uint32_t in = st_get(0x33100 + 4 * p, 4);

        in = (in & ~dw.pin_mask[p]) | (dw.pin_level[p] & dw.pin_mask[p]);
        inp[p] = in & 0xFFFF;
    }
    inp[DW_EXTI_PULSE_PORT] = dw_int00_level;
    exti_sample(&dw.exti, inp);
    /* DRQSEL bits 28..31 route INT00..INT03 to the DMAC as IDREQ[28..31] instead of the NVIC [W MP p.283] */
    nvic = dw.exti;
    nvic.enir &= ~(drq >> 28 & 0xF);
    for (unsigned i = 0; i < ARRAY_SIZE(lines); i++) {
        qemu_set_irq(dw.nvic[lines[i]], exti_line(&nvic, lines[i]));
    }
    for (unsigned k = 0; k < 4; k++) {
        dw_dmac_request(28 + k, (drq >> (28 + k) & 1) && (dw.exti.enir & dw.exti.eirr & BIT(k)));
    }
    dw_dmac_service();
}

static bool exti_read(uint32_t off, uint32_t o, unsigned size, uint32_t *v)
{
    uint32_t reg = o & ~3u;

    if (!dw_exti_fm3 || reg > 0x18 || o + size > reg + 4) {
        *v = st_get(off, size);             /* stored: the pre-X.2 model, or a register the EXTI does not define */
        return true;
    }
    *v = word_part(exti_reg_read(&dw.exti, reg), reg, o, size);
    return true;
}

static bool exti_write(uint32_t off, uint32_t o, unsigned size, uint32_t val)
{
    uint32_t reg = o & ~3u, sh = 8 * (o - reg), mask;

    if (!dw_exti_fm3 || reg > 0x18 || o + size > reg + 4) {
        st_put(off, size, val);
        return true;
    }
    mask = (size == 4 ? 0xFFFFFFFFu : ((1u << (8 * size)) - 1)) << sh;
    exti_reg_write(&dw.exti, reg, (exti_reg_read(&dw.exti, reg) & ~mask) | ((val << sh) & mask));
    dw_exti_update();
    return true;
}

/*
 * GPIO 0x40033000 [I FM3]: PFR +0x000, PCR (pull-up) +0x100, DDR +0x200, PDIR +0x300 (read
 * only), PDOR +0x400, ADE +0x500, EPFR +0x600..; one 32-bit word per port 0..F, 16 pins each.
 * PDIR = (DDR & PDOR) | (~DDR & input), input = the darwin-pins level of a listed pin, else the
 * pull-up enable (an undriven pin with its pull-up reads 1 [I], without it 0 [A]).  [O harness]
 * PCR3 = 7 and PCR6 = 0x8A make the mode-switch pins P31/P61 read 1; P5B (no pull-up) must read 1
 * or 0x7B6E requests power-off (cause 2): P5B is the AP's XPWR_OFF line [I], darwin-pins=P5B:1.
 */
static uint32_t gpio_pdir(unsigned port)
{
    uint32_t ddr = st_get(0x33200 + 4 * port, 4), pdor = st_get(0x33400 + 4 * port, 4);
    uint32_t in = st_get(0x33100 + 4 * port, 4);

    in = (in & ~dw.pin_mask[port]) | (dw.pin_level[port] & dw.pin_mask[port]);
    return ((ddr & pdor) | (~ddr & in)) & 0xFFFF;
}

static bool gpio_read(uint32_t off, uint32_t o, unsigned size, uint32_t *v)
{
    if (o >= 0x300 && o < 0x340) {
        uint32_t wo = o & ~3u;

        if (o + size > wo + 4) {
            return false;
        }
        *v = word_part(gpio_pdir((o - 0x300) / 4), wo, o, size);
        return true;
    }
    *v = st_get(off, size);
    return true;
}

/* ------------------------------------------------------------------ ADC (two units) */

/*
 * ADC 0x40027000 (unit 0) and 0x40027100 (unit 1) [I FM3 12-bit ADC]: ADSR +0x00 (0x40 = FDAS,
 * result in SCFD bits 27:16), ADCR +0x01 (7 SCIF, 6 PCIF, 5 CMPIF: write 0 clears, 1 keeps;
 * 3 SCIE, 2 PCIE, 1 CMPIE, 0 OVRIE), SFNS +0x08, SCCR +0x09 (0 SSTR, 2 RPT, 4 SFCLR), SCFD +0x0C
 * (lo half: channel 4:0, INVL bit 12; reading the hi half or the word pops), SCIS +0x14 (one bit
 * per channel), CMPCR +0x24 (7 CMPEN, 6 CMD1, 4:0 channel), CMPD +0x26 (10-bit value in 15:6),
 * ADCEN +0x3C (0 ENBL, 1 READY = ENBL [I], [O] 0x5D32 reads it back after writing 0xA01).
 * [O] 0x5DB2..0x5E22: start only when ADSR bit 0 is clear, set SSTR, poll ADCR SCIF, clear it,
 * read SCFD lo (INVL) and hi, value = hi >> 2 (10 bits).  A conversion returns
 * the darwin-adc value of that unit/channel (12 bits); a channel without a value is a REFUSE.
 * [O harness] channels converted before the first exchange: unit 0 ch 0..3, unit 1 ch 4 (the
 * power-switch ladder, comparator CMPCR 0x84, CMPD 0xCF40).  Comparator [I]: CMD1 = 0 fires when
 * value10 < CMPD10, CMD1 = 1 when value10 >= CMPD10; it sets CMPIF, and CMPIF && CMPIE drives
 * NVIC 25 + unit [O handlers 0x5E61 / 0x5ECD].
 *
 * Scan conversion as a whole [W MP p.287 DRQSEL, p.706 register map, SVD field positions; the analog chapter of the manual is
 * not in the extracts, so its rules are [I]/[A]].  SSTR starts a round over the SCIS channels in ascending order, one
 * conversion each; RPT starts the next round until the firmware clears RPT (the round in progress ends) [I]; ADSR.SCS is set
 * while a scan runs and ADSTP stops it.  The scan FIFO has SFS + 1 stages (SFNS, at most 16 [W DS]); each result is
 * SD (FDAS: bits 31:20 or 27:16), INVL = 0, RS = 0 (software start, the only start used [I]) and CS.  SCIF is set when the
 * FIFO reaches its stage count; SFUL is the count == stage count and SEMP count == 0 (SCCR bits 6 and 7, computed); a result
 * with the FIFO full is lost and sets SOVR (SCCR bit 5, written 0 clears) [A].  SFCLR empties the FIFO and clears SOVR [A].
 * The scan interrupt signal is SCIF && SCIE; with DRQSEL bit 5 + unit it goes to the DMAC as IDREQ[5 + unit] instead of
 * the NVIC [W MP p.283, p.309 "ADCINT bit is 0"; FM4 analog macro manual 3.6, the same ADC: DMA needs SCIE = 1].  The
 * request here is the FIFO level (count >= stage count) while SCIE is set, and drops when the FIFO is read below it.
 * The unit 1 scan with DMA (0x616E/0x15ADA) sets DRQSEL bit 6 but not SCIE, so it moves nothing and the FIFO is left to
 * the polled reader of the same channel (0x2AA8C) [I].  OVRIE && SOVR
 * is the overrun interrupt.  The priority conversion interrupt (PCIE) is not used by the firmware [O 0x5D4E, 0x616E] and
 * stays a REFUSE.
 * Priority conversion by software [I FM3; O 0x5FA4..0x6074, used by the shutter-side worker 0x15452 on unit 0 ch 7]:
 * PFNS +0x18 (FIFO stages - 1), PCCR +0x19 (0 PSTR, 1 PHEN, 2 PEEN, 4 PFCLR, 5 POVR, 6 PFUL, 7 PEMP), PCIS +0x20
 * (bits 7:3 the channel of a software start), PCFD +0x1C laid out as SCFD.  PSTR converts that channel at once [A] and
 * sets PCIF when the FIFO holds its stage count.  The timer start (PHEN) is a REFUSE; no external trigger is modelled.
 * Timer start: SCCR.SHEN starts one scan round per trigger of the source SCTSL (+0x39) selects.  The only source the
 * firmware selects is 0xB (0x60BC in the capture event path, 0x134A8, with Base Timer ch.9 set up next to it) [O]; 0xB = Base
 * Timer ch.9 and the trigger on its underflow are [I]; any other value is a REFUSE.
 * [A] A conversion takes 2 us of guest time (the data sheet's 2.0 us at AVCC >= 2.7 V, sampling + 14 compare clocks); the
 * firmware's ADST/ADCT writes (0x5D2C, 0x5D48, 0x5DAC) are not converted.
 * Users [O 0x37788 table, 0x5D4E]: unit 0 ch 0 idx 8/9 (repeat, SFS 1 and 3, polled SCIF then 2/4 SCFD reads, 0x13668 and
 * 0x136AA); unit 1 ch 8 idx 6 (repeat + comparator via 0x616E/0x61C6, DMAC channel 6 collects SCFD hi to 0x20002946, read by
 * 0x158DC >> 2); all other idx are one channel, SFS 0, polled.  Unit 2 has no user.
 */
/* test-block-begin: darwin-adc-scan */
#define ADC_SCFD_INVL   0x1000u         /* SCFD bit 12: no valid result (empty FIFO) */

static unsigned adc_stages(uint8_t sfns)
{
    return (sfns & 0xF) + 1;
}

static uint32_t adc_result(bool fdas, uint32_t val12, unsigned ch)
{
    return (fdas ? val12 << 16 : val12 << 20) | ch;
}

/* false: the FIFO is full, the result is lost (overrun) */
static bool adc_fifo_push(uint32_t *fifo, unsigned *n, uint8_t sfns, uint32_t word)
{
    if (*n >= adc_stages(sfns)) {
        return false;
    }
    fifo[(*n)++] = word;
    return true;
}

/* the scan request level: the count has reached the stage count */
static bool adc_fifo_level(unsigned n, uint8_t sfns)
{
    return n >= adc_stages(sfns);
}

/* SCCR bits 7 (SEMP) and 6 (SFUL) from the count */
static uint8_t adc_sccr_flags(unsigned n, uint8_t sfns)
{
    return (n == 0 ? 0x80 : 0) | (adc_fifo_level(n, sfns) ? 0x40 : 0);
}

/* the next channel of SCIS after last (-1: from the start), or -1 at the end of the round */
static int adc_next_ch(uint32_t scis, int last)
{
    for (int c = last + 1; c < 32; c++) {
        if (scis & (1u << c)) {
            return c;
        }
    }
    return -1;
}

/* SCFD +0x0C: lo half (halfword), hi half (halfword, pops), word (pops); false: an access the model does not take */
static bool adc_scfd_read(uint32_t *fifo, unsigned *n, unsigned r, unsigned size, uint32_t *v)
{
    uint32_t head = *n ? fifo[0] : ADC_SCFD_INVL;
    bool pop = false;

    if (r == 0x0C && size == 2) {
        *v = head & 0xFFFF;
    } else if (r == 0x0E && size == 2) {
        *v = head >> 16;
        pop = true;
    } else if (r == 0x0C && size == 4) {
        *v = head;
        pop = true;
    } else {
        return false;
    }
    if (pop && *n) {
        memmove(fifo, fifo + 1, --*n * sizeof(uint32_t));
    }
    return true;
}
/* test-block-end: darwin-adc-scan */

static QEMUTimer *dw_adc_timer[2];
static int dw_adc_last[2];              /* the channel converted last in this round, -1 at the start */
static bool dw_adc_req[2];              /* the DMAC request level last given */

#define DW_ADC_CONV_NS  2000            /* [A] one conversion, data sheet 2.0 us */

static void adc_update_irq(unsigned u)
{
    uint32_t base = 0x27000 + 0x100 * u;
    uint8_t adcr = dw.io[base + 1], sccr = dw.io[base + 9];
    bool level = adc_fifo_level(dw.adc_n[u], dw.io[base + 8]);
    bool routed = st_get(0x31000, 4) & BIT(5 + u);
    bool req = routed && level && (adcr & 0x08);                /* the routed signal is SCIF && SCIE */

    qemu_set_irq(dw.nvic[DW_IRQ_ADC0 + u],
                 ((adcr & 0x20) && (adcr & 0x02)) || (!routed && (adcr & 0x80) && (adcr & 0x08)) ||
                 ((adcr & 0x01) && (sccr & 0x20)));
    if (req != dw_adc_req[u]) {
        dw_adc_req[u] = req;
        dw_dmac_request(5 + u, req);
        dw_dmac_service();
    }
}

/* test-block-begin: darwin-adc-priority */
static void adc_convert_priority(unsigned u)
{
    uint32_t base = 0x27000 + 0x100 * u;
    unsigned ch = dw.io[base + 0x20] >> 3, stages = (dw.io[base + 0x18] & 3) + 1;

    if (dw.adc_val[u][ch] < 0) {
        dw_refuse("adc unit %u ch %u: priority conversion without a darwin-adc value (add %u.%u:<12-bit>)",
                  u, ch, u, ch);
        return;
    }
    if (dw.adc_pn[u] >= stages) {
        dw.io[base + 0x19] |= 0x20;                            /* POVR */
        return;
    }
    dw.adc_pfifo[u][dw.adc_pn[u]++] = adc_result(dw.io[base] & 0x40, dw.adc_val[u][ch], ch);
    if (dw.adc_pn[u] == stages) {
        dw.io[base + 1] |= 0x40;                               /* PCIF */
    }
}
/* test-block-end: darwin-adc-priority */

static void adc_convert_ch(unsigned u, unsigned ch)
{
    uint32_t base = 0x27000 + 0x100 * u;
    uint8_t cmpcr = dw.io[base + 0x24];
    int32_t val = dw.adc_val[u][ch];

    if (adc_fifo_push(dw.adc_fifo[u], &dw.adc_n[u], dw.io[base + 8],
                      adc_result(dw.io[base] & 0x40, val, ch))) {
        if (adc_fifo_level(dw.adc_n[u], dw.io[base + 8])) {
            dw.io[base + 1] |= 0x80;                           /* SCIF */
        }
    } else {
        dw.io[base + 9] |= 0x20;                               /* SOVR */
    }
    if (++dw.adc_convs <= 2 * DW_LOG_MAX) {
        error_printf("sony-a6700-darwin: adc unit %u ch %u converts 0x%03x (FIFO %u, icount %"
                     PRId64 ")\n", u, ch, val, dw.adc_n[u], dw_icount());
    }
    if ((cmpcr & 0x80) && (cmpcr & 0x1F) == ch) {
        uint32_t c10 = (st_get(base + 0x26, 2) >> 6) & 0x3FF, v10 = (uint32_t)val >> 2;
        bool fire = (cmpcr & 0x40) ? v10 >= c10 : v10 < c10;

        if (fire) {
            dw.io[base + 1] |= 0x20;                           /* CMPIF */
        }
        if (dw.adc_convs <= 2 * DW_LOG_MAX) {
            error_printf("sony-a6700-darwin: adc unit %u ch %u comparator: value10 0x%x, CMPD10 0x%x, "
                         "CMD1 %u -> %s\n", u, ch, v10, c10, (cmpcr >> 6) & 1,
                         fire ? "fires" : "quiet");
        }
    }
    adc_update_irq(u);
}

/*
 * A repeating scan whose FIFO is full and has overrun changes nothing until the firmware reads or writes the unit or the
 * input changes, unless the comparator still has to fire: it then stops its timer (ADSR.SCS stays set) [fast by design].
 */
static bool dw_adc_parked[2];

static void adc_unpark(unsigned u)
{
    if (dw_adc_parked[u]) {
        dw_adc_parked[u] = false;
        timer_mod(dw_adc_timer[u], qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + DW_ADC_CONV_NS);
    }
}

static void dw_adc_set(unsigned u, unsigned ch, int32_t val)
{
    dw.adc_val[u][ch] = val;
    adc_unpark(u);
}

static bool adc_idle(unsigned u)
{
    uint32_t base = 0x27000 + 0x100 * u;
    uint8_t cmpcr = dw.io[base + 0x24];
    uint32_t c10 = (st_get(base + 0x26, 2) >> 6) & 0x3FF, v10 = (uint32_t)dw.adc_val[u][cmpcr & 0x1F] >> 2;

    if (!adc_fifo_level(dw.adc_n[u], dw.io[base + 8]) || !(dw.io[base + 9] & 0x20)) {
        return false;
    }
    return !(cmpcr & 0x80) || (dw.io[base + 1] & 0x20) || dw.adc_val[u][cmpcr & 0x1F] < 0 ||
           !((cmpcr & 0x40) ? v10 >= c10 : v10 < c10);
}

static void adc_scan_end(unsigned u)
{
    dw_adc_parked[u] = false;
    dw.io[0x27000 + 0x100 * u] &= ~0x01;                       /* ADSR.SCS */
    dw_adc_last[u] = -1;
    if (dw_adc_timer[u]) {
        timer_del(dw_adc_timer[u]);
    }
}

/* one conversion of the running scan: the next SCIS channel; the end of a round continues only while RPT is set */
static void adc_scan_step(void *opaque)
{
    unsigned u = (uintptr_t)opaque;
    uint32_t base = 0x27000 + 0x100 * u;
    uint32_t scis = st_get(base + 0x10, 2) << 16 | st_get(base + 0x14, 2);
    int ch = adc_next_ch(scis, dw_adc_last[u]);

    if (ch < 0) {
        ch = adc_next_ch(scis, -1);
    }
    if (ch < 0 || dw.adc_val[u][ch] < 0) {
        dw_refuse("adc unit %u ch %d: scan conversion without a channel or a darwin-adc value (add %u.%d:<12-bit>)",
                  u, ch, u, ch);
        adc_scan_end(u);
        return;
    }
    adc_convert_ch(u, ch);
    dw_adc_last[u] = ch;
    if (adc_next_ch(scis, ch) < 0) {
        dw_adc_last[u] = -1;
        if (!(dw.io[base + 9] & 0x04)) {
            adc_scan_end(u);
            return;
        }
    }
    if (adc_idle(u)) {
        dw_adc_parked[u] = true;
        return;
    }
    timer_mod(dw_adc_timer[u], qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + DW_ADC_CONV_NS);
}

/* SSTR or a timer trigger: every scan takes its conversion time, ADSR.SCS is set until the round ends */
static void adc_convert(unsigned u)
{
    uint32_t base = 0x27000 + 0x100 * u;
    uint32_t scis = st_get(base + 0x10, 2) << 16 | st_get(base + 0x14, 2);

    if (dw.io[base] & 0x01) {
        adc_scan_end(u);                                       /* SSTR or a trigger restarts a running scan */
    }
    if (scis == 0) {
        dw_refuse("adc unit %u: scan start with SCIS 0", u);
        return;
    }
    for (int c = adc_next_ch(scis, -1); c >= 0; c = adc_next_ch(scis, c)) {
        if (dw.adc_val[u][c] < 0) {
            dw_refuse("adc unit %u ch %d: conversion without a darwin-adc value (add %u.%d:<12-bit>)",
                      u, c, u, c);
            return;
        }
    }
    if (!dw_adc_timer[u]) {
        dw_adc_timer[u] = timer_new_ns(QEMU_CLOCK_VIRTUAL, adc_scan_step, (void *)(uintptr_t)u);
    }
    dw.io[base] |= 0x01;                                       /* ADSR.SCS */
    dw_adc_last[u] = -1;
    timer_mod(dw_adc_timer[u], qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + DW_ADC_CONV_NS);
}

#define DW_ADC_SCTSL_BT9    0x0B    /* [I] SCTSL: Base Timer ch.9 */

static QEMUTimer *dw_adc_trig_timer[2];

/* arms the unit's next timer trigger: the next underflow of Base Timer ch.9 while SHEN is set */
static void dw_adc_trig_arm(unsigned u)
{
    const DwBt *t = &dw_bt[9];
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int64_t p = (int64_t)bt_period(t) * t->tick_ns, k;

    if (!dw_adc_trig_timer[u]) {
        return;
    }
    k = !t->run || !p || now < t->t0 ? 1 : (now - t->t0) / p + 1;
    if (!(dw.io[0x27000 + 0x100 * u + 9] & 0x02) || !t->run || !p || (t->oneshot && k > 1)) {
        timer_del(dw_adc_trig_timer[u]);
        return;
    }
    timer_mod(dw_adc_trig_timer[u], t->t0 + k * p);
}

static void dw_adc_trig_fire(void *opaque)
{
    unsigned u = (uintptr_t)opaque;

    adc_convert(u);
    dw_adc_trig_arm(u);
}

static bool adc_read(uint32_t off, uint32_t o, unsigned size, uint32_t *v)
{
    unsigned u = o >> 8, r = o & 0xFF;

    if (u > 1) {
        return false;
    }
    if (r >= 0x0C && r < 0x10) {
        /* INVL when empty [I] */
        if (!dw.adc_n[u] && dw.adc_empty_logs < DW_LOG_MAX) {
            dw.adc_empty_logs++;
            error_printf("sony-a6700-darwin: adc unit %u SCFD +0x%x read with an empty FIFO "
                         "(INVL) (icount %" PRId64 ")\n", u, r, dw_icount());
        }
        if (!adc_scfd_read(dw.adc_fifo[u], &dw.adc_n[u], r, size, v)) {
            return false;
        }
        adc_update_irq(u);                                     /* the FIFO level may have dropped */
        adc_unpark(u);
        return true;
    }
    if (r >= 0x1C && r < 0x20) {
        return adc_scfd_read(dw.adc_pfifo[u], &dw.adc_pn[u], r - 0x10, size, v);
    }
    if (r <= 0x19 && r + size > 0x19) {                        /* PCCR PEMP and PFUL follow the FIFO */
        dw.io[off - r + 0x19] = (dw.io[off - r + 0x19] & 0x3F) | (dw.adc_pn[u] ? 0 : 0x80) |
                                (dw.adc_pn[u] > (dw.io[off - r + 0x18] & 3) ? 0x40 : 0);
    }
    if (r <= 9 && r + size > 9) {                              /* SCCR SEMP and SFUL follow the FIFO */
        dw.io[off - r + 9] = (dw.io[off - r + 9] & 0x3F) | adc_sccr_flags(dw.adc_n[u], dw.io[off - r + 8]);
    }
    *v = st_get(off, size);
    if (r <= 0x3C && r + size > 0x3C) {                         /* ADCEN READY = ENBL */
        unsigned sh = 8 * (0x3C - r);

        *v = (*v & ~(2u << sh)) | ((uint32_t)(dw.io[off - r + 0x3C] & 1) << (sh + 1));
    }
    return true;
}

static bool adc_write(uint32_t off, uint32_t o, unsigned size, uint32_t val)
{
    unsigned u = o >> 8, r0 = o & 0xFF;

    if (u > 1 || (r0 < 0x10 && r0 + size > 0x0C) || (r0 < 0x20 && r0 + size > 0x1C)) {
        return false;                                         /* SCFD and PCFD are read only */
    }
    adc_unpark(u);      /* a parked scan looks again after the write */
    for (unsigned i = 0; i < size; i++) {
        unsigned r = r0 + i;
        uint8_t b = val >> (8 * i), *p = &dw.io[off + i];

        if (r == 0x01) {
            *p = (*p & b & 0xE0) | (b & 0x1F);
            if (*p & 0x04) {
                dw_refuse("adc unit %u: ADCR 0x%02x enables the priority conversion interrupt "
                          "(not modelled)", u, *p);
                return true;
            }
        } else if (r == 0x00) {
            if (b & 0x80) {                                    /* ADSTP: forced stop, reads 0 [I] */
                adc_scan_end(u);
            }
            *p = (*p & 0x07) | (b & 0x40);
        } else if (r == 0x09) {
            *p = (*p & b & 0x20) | (b & 0x0E);                 /* SOVR: write 0 clears; SSTR and SFCLR read 0 [I]: 0x5DF2 writes SCCR back */
            if (b & 0x10) {
                dw.adc_n[u] = 0;
                *p &= ~0x20;
            }
            if ((b & 0x02) && dw.io[off - r + 0x39] != DW_ADC_SCTSL_BT9) {
                dw_refuse("adc unit %u: timer start with SCTSL 0x%02x (only Base Timer ch.9 is modelled)",
                          u, dw.io[off - r + 0x39]);
                return true;
            }
            if (b & 1) {
                adc_convert(u);
            }
            if ((b & 0x02) && !dw_adc_trig_timer[u]) {
                dw_adc_trig_timer[u] = timer_new_ns(QEMU_CLOCK_VIRTUAL, dw_adc_trig_fire, (void *)(uintptr_t)u);
            }
            dw_adc_trig_arm(u);
        } else if (r == 0x19) {
            *p = (*p & b & 0x20) | (b & 0x0E);                 /* POVR: write 0 clears; PSTR and PFCLR read 0 */
            if (b & 0x10) {
                dw.adc_pn[u] = 0;
                *p &= ~0x20;
            }
            if (b & 0x02) {
                dw_refuse("adc unit %u: PCCR 0x%02x enables the timer start of the priority conversion "
                          "(not modelled)", u, b);
                return true;
            }
            if (b & 1) {
                adc_convert_priority(u);
            }
        } else {
            *p = b;
        }
    }
    adc_update_irq(u);
    return true;
}

/* ------------------------------------------------------------------ CRC unit */

/*
 * CRC 0x40039000 [I FM3]: CRCCR +0x00 (bit 0 INIT; bits 1..6 select CRC32 / bit and byte order /
 * final XOR: not modelled, a REFUSE), CRCINIT +0x04 (reset 0xFFFFFFFF), CRCIN +0x08 (byte
 * writes), CRCR +0x0C.  CRC-16/CCITT, polynomial 0x1021, MSB first.  [O] 0xC788 frames the
 * Darwin status reply: CRCCR = 0, INIT, 0x7E bytes, CRCR -> frame +0x7E; the AP loader checks
 * the same CRC in software (0xFE04D43C, init 0xFFFF, poly 0x1021).
 */
static bool crc_write(uint32_t off, uint32_t o, unsigned size, uint32_t val)
{
    if (o == 0x00 && size == 1) {
        if (val & 0x7E) {
            dw_refuse("crc: CRCCR 0x%02x selects a mode that is not modelled", val);
            return true;
        }
        if (val & 1) {
            dw.crc = st_get(0x39004, 4) & 0xFFFF;
        }
        dw.io[off] = val & ~1u;
        return true;
    }
    if (o >= 0x04 && o + size <= 0x08) {
        st_put(off, size, val);
        return true;
    }
    if (o == 0x08 && size == 1) {
        uint16_t c = dw.crc ^ (uint16_t)(val << 8);

        for (int k = 0; k < 8; k++) {
            c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x1021) : (uint16_t)(c << 1);
        }
        dw.crc = c;
        return true;
    }
    return false;
}

static bool crc_read(uint32_t off, uint32_t o, unsigned size, uint32_t *v)
{
    if (o >= 0x0C && o + size <= 0x10) {
        *v = word_part(dw.crc, 0x0C, o, size);
        return true;
    }
    if (o + size <= 0x08) {
        *v = st_get(off, size);
        return true;
    }
    return false;
}

/* ------------------------------------------------------------------ MFS5: CSIO slave to the AP */

/*
 * MFS5 0x40038500 [I FM3 MFS CSIO]: the register and FIFO rules are the pure block (plan X.1, model X1); this is the
 * glue (IRQ lines, the idle timer and the register access). [O harness] SioOpen 0xB404 / SioStart 0xBA04 arm the slave:
 * FIFOs cleared, SMR 0x41, FBYTE2 0x80, 128 TDR writes (the status frame), SCR last (UPCL 0x80, then 0x5B). The RX ISR
 * 0xBB46 needs RDRF with 128 bytes (FBYTE2 trigger) and reads them from RDR; the TX ISR 0xBBF2 needs TDRE; the ISRs
 * test SSR ORE (bit 11 of the 16-bit SSR, bit 3 of the byte at +0x05) [O, dw_sio.lst].
 * J.1: an AP XFER is never held. It is answered at once from the hardware enable state (csio_slave_on). Slave off:
 * the reply is 0xFF and nothing is delivered to Darwin [A]. The AP's checks reject an all-0xFF reply, so an underrun or
 * an off slave is a visible firmware retry, never a faked success.
 * darwin-mfs-fm3 (plan X.1): =on the CM rules; =off the pre-X.1 slave (the ORE lock of the uv-gates run).
 */
static bool dw_mfs_fm3 = true;          /* darwin-mfs-fm3 */
static bool dw_mfs3_i2c = true;         /* darwin-mfs3-i2c (MFS3 I2C master, plan K.1) */

/* plan Z.1/Z.3: the channel state (the AP link owns channel 5, the slave) and its timers */
static DwMfs dw_mfs[DW_MFS_CH];
static QEMUTimer *dw_mfs_char[DW_MFS_CH];   /* the character timer of a channel (mfs_char_ns) */
static QEMUTimer *dw_mfs_idle[DW_MFS_CH];   /* FRIIE idle detection: 8 baud clocks after the last character */
static bool dw_mfs_rdr_logged[DW_MFS_CH];
static bool dw_mfs2_wire = true;            /* darwin-mfs2-wire [stand-in] */
static bool dw_mfs2_wire_set;
static bool dw_mfs2_single = true;          /* darwin-mfs2-wiring=single-wire [A] */
static bool dw_mfs2_pull_hi = true;         /* darwin-mfs2-pull=high [A] */

/* IRQ15MON..IRQ18MON word of MFS ch.0..3 [W MP p.356]: bit 0 = RX, bit 1 = TX; the status bit 2 has no source here [A] */
static uint32_t dw_mfs_irqmon(unsigned ch)
{
    bool rx, tx;

    mfs_irq_lines(&dw_mfs[ch], &rx, &tx);
    return (rx ? 1u : 0u) | (tx ? 2u : 0u);
}

static bool mfs5_slave_on(void)
{
    return csio_slave_on(&dw_mfs[5].csio);
}

/* plan AR: one link per master, 0 = the AP's, 1 = the CP's (own socket, read buffer and HELLO) */
typedef struct DwLink {
    CharBackend chr;
    bool linked, hello_ok;
    uint8_t rbuf[DW_LINK_HDR + DW_LINK_MAX_PAYLOAD];
    unsigned rlen;
} DwLink;
static DwLink dw_lk[2];
static const char *const dw_master[2] = { "AP", "CP" };

static void dw_link_send(unsigned who, uint8_t type, const uint8_t *body, uint32_t len);
static void mfs5_update(void);
static void mfs5_idle_arm(void);

/*
 * plan U.1 sio-boundary-apply (file scope, resolved at init like the other options).  The AP's XFER carries its
 * guest ns (the stamp).  Darwin's clock is the AP's plus sio-vclock-offset-ns (U.2: the launcher's phase-1 offset,
 * set while paused, never inferred).  A stamped XFER is answered at once from the paused state: the first n bytes
 * of the TX FIFO, not popped (0xFF past the FIFO, or with the slave off), and the answer is kept with the seq.  The
 * frame is applied at its stamp (QEMU_CLOCK_VIRTUAL timer; a stamp already past at a resume fires at the resume):
 * the AP bytes enter RX, n bytes are popped from TX and must equal the answer, else the run stops fail-closed
 * (sio-stale-answer; plan AV: except a CP frame whose slave is disabled while it runs, which stops there).  Darwin also cuts its stop to stamp + A6700_SIO_CUT_NS (U.1.2), the AP's cut.  Other stops:
 * sio-unstaggered (an XFER while Darwin runs, or Darwin past the stamp), sio-offset-unset, sio-pending-at-answer
 * (a frame not applied when the next asks for its answer).
 * plan Y.2 (per character): the XFER carries T (ns, 0 = one frame at the stamp). With darwin-mfs-fm3 on and T > 0 the
 * frame is applied in events: character k starts at stamp + muldiv(k, T, n) (its TX byte leaves TDR) and ends at
 * stamp + muldiv(k + 1, T, n) (its AP byte enters FIFO2), so the last event lands at stamp + T. The stale check is
 * per character, and the frame counts as applied after its last event. =off (either option): one frame at the stamp.
 * The slave enable of a frame is the one at the XFER for the AP, whose answer leaves then, and the one at the stamp for
 * the CP, whose answer leaves at the frame's end: Darwin may still disable or re-arm the slave before the frame starts.
 * A slave that is off at the start stays unheard for that frame, as after a cut inside it [A].
 */
#define DW_SIO_GRAIN_NS 31      /* [I] icount shift 5: a stop overshoots its boundary by 0..31 ns */

typedef struct DwSioRec {
    int64_t stamp;              /* Darwin ns at which the frame starts (character 0) */
    int64_t t_ns;               /* plan Y.1: the frame's duration T (0 = one frame) */
    uint32_t seq, n;
    unsigned who;               /* plan AR: the master, 0 = AP, 1 = CP (its answer is what the events shift out, sent at the end) */
    unsigned ev;                /* plan Y.2: events done (2 per character, or 1 for a whole frame) */
    bool on;                    /* slave enable at the answer (AP) or at the frame's start (CP, set by event 0) */
    bool chars;                 /* plan Y.2: applied per character (darwin-mfs-fm3 on, T > 0, slave on) */
    bool cut;                   /* plan AV: the slave was disabled inside this CP frame; the rest of its events move nothing */
    uint32_t lost, under;       /* plan Y.2: overrun and underrun counts of the events so far */
    uint8_t in[DW_FIFO], ans[DW_FIFO];
} DwSioRec;

static bool dw_sio_bapply = true;       /* [model] sio-boundary-apply */
static bool dw_sio_bapply_set;
static int64_t dw_sio_offset;           /* [harness] sio-vclock-offset-ns: Darwin vclock minus AP vclock */
static bool dw_sio_offset_set;
static int64_t dw_sio_last_at;
static int64_t dw_sio_cp_cut;       /* plan AR: the cut at the end of the CP frame in flight, 0 = none (file scope, layout-neutral) */
static GQueue dw_sioq = G_QUEUE_INIT;   /* received XFERs not yet applied, in stamp order */
static QEMUTimer *dw_sio_timer;

static uint8_t dw_link_version(void)
{
    return dw_sio_bapply ? DW_LINK_VERSION_STAMPED : DW_LINK_VERSION;
}

/*
 * plan AV: Darwin P09 (port 0 pin 9) is the net to the CP's input port 0x11 pin 0x10 [I].  The pad level is PDOR when the pin is a
 * GPIO output (PFR bit clear, DDR bit set) and 0 otherwise (output only; an undriven pad is not reported).  Every change goes to
 * the CP as a LINE frame stamped in the CP's clock (Darwin's minus the phase-1 offset), edges unmerged; the level after the
 * HELLO and after a reset goes too.
 */
/*
 * Darwin P24 (port 2 pin 4) is the net to the CP's input port 5 pin 5 [I]: the capture event handler raises it before
 * its sequence (0xA4BC) and lowers it at its end (0xA49C) [O].  Sent like P09.
 */
/* test-block-begin: darwin-line */
static bool dw_out_level(uint32_t pfr, uint32_t ddr, uint32_t pdor, unsigned pin)
{
    return !(pfr & BIT(pin)) && (ddr & BIT(pin)) && (pdor & BIT(pin));
}

static bool dw_p09_level(uint32_t pfr0, uint32_t ddr0, uint32_t pdor0)
{
    return dw_out_level(pfr0, ddr0, pdor0, 9);
}
/* test-block-end: darwin-line */

static bool dw_line_level, dw_p24_level, dw_p1a_level;  /* the levels last sent (file scope, layout-neutral) */

static void dw_line_send(unsigned id, bool level)
{
    uint8_t b[DW_LINE_LEN];

    b[0] = id;
    b[1] = level;
    stq_le_p(b + 2, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - dw_sio_offset);
    dw_link_send(1, DW_LINK_LINE, b, sizeof(b));
}

/*
 * darwin-shutter, the curtain and its blade sensor (ADC unit 1 ch 8, lit by P53).  [O code] the release routine
 * (0x2BF7C) sets P4C and latches the timer 0x40023004 as the reference; the arm (0x2C1A4) then waits for three
 * positions, with the comparator thresholds >= 509, < 476, >= 509 (10 bit), and state 7 requires a reading > 521
 * (0x2AA8C, else error class 6 code 0x20, which the AP shows as a camera error); at rest the firmware requires <= 521
 * (0x144E2).  With MCU revision >= 2 each position is a rising edge of INT00_2 that captures the timer by DMA.
 * So one release plays one course on both signals: the sensor's value for the comparator path and a pulse on INT00_2
 * for the capture path.  A completed recharge (P65 falls) returns the sensor to its rest value: state 7 still reads
 * the closed blades after it has set P66 [O co-sim].
 * [I] P4C releases the curtain and the pulse follows the sensor's three crossings.  [A] the times and values.
 */
/* test-block-begin: darwin-curtain */
#define DW_CURTAIN_STEP_NS  (500 * 1000LL)  /* [A] a crossing every 1 ms, the pulse lasts 0.5 ms */
#define DW_CURTAIN_LOW      0x400           /* [A] 12 bits: 10 bit 256 */
#define DW_CURTAIN_HIGH     0xC00           /* [A] 10 bit 768 */
#define DW_CURTAIN_STEPS    6

/* step k (from 0) happens (k + 2) * DW_CURTAIN_STEP_NS after the release: even steps cross, odd steps end the pulse */
static void dw_curtain_step(unsigned k, int32_t *adc, bool *pulse)
{
    *adc = (k >> 1) == 1 ? DW_CURTAIN_LOW : DW_CURTAIN_HIGH;
    *pulse = !(k & 1);
}
/* test-block-end: darwin-curtain */
static bool dw_curtain_drive;       /* P4C */
static unsigned dw_curtain_k;
static int32_t dw_curtain_rest = -1;    /* the sensor's value before the release; -1: at rest */
static QEMUTimer *dw_curtain_timer;

static void dw_adc_set(unsigned u, unsigned ch, int32_t val);

static void dw_curtain_fire(void *opaque)
{
    int32_t adc;
    bool pulse;

    dw_curtain_step(dw_curtain_k, &adc, &pulse);
    if (pulse) {
        dw_adc_set(1, 8, adc);
        error_printf("sony-a6700-darwin: curtain position %u, sensor 0x%03x (icount %" PRId64 ")\n",
                     dw_curtain_k / 2 + 1, adc, dw_icount());
    }
    dw_int00_level = pulse;
    dw_exti_update();
    if (++dw_curtain_k < DW_CURTAIN_STEPS) {
        timer_mod(dw_curtain_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + DW_CURTAIN_STEP_NS);
    }
}

/* back to the rest position (recharge or reset) */
static void dw_curtain_open(void)
{
    if (dw_curtain_timer) {
        timer_del(dw_curtain_timer);
    }
    dw_int00_level = false;
    if (dw_curtain_rest >= 0) {
        dw_adc_set(1, 8, dw_curtain_rest);
        dw_curtain_rest = -1;
        error_printf("sony-a6700-darwin: curtain at rest (icount %" PRId64 ")\n", dw_icount());
    }
}

/* A write to PFR4, DDR4 or PDOR4: a rising edge of P4C releases the curtain */
static void dw_curtain_update(void)
{
    bool drive = dw_out_level(st_get(0x33010, 4), st_get(0x33210, 4), st_get(0x33410, 4), 12);
    bool rise = drive && !dw_curtain_drive;

    dw_curtain_drive = drive;
    if (!dw_shutter_on || !rise) {
        return;
    }
    dw_curtain_open();
    dw_curtain_rest = dw.adc_val[1][8];
    dw_curtain_k = 0;
    if (!dw_curtain_timer) {
        dw_curtain_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, dw_curtain_fire, NULL);
    }
    error_printf("sony-a6700-darwin: curtain released, P4C (icount %" PRId64 ")\n", dw_icount());
    timer_mod(dw_curtain_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 2 * DW_CURTAIN_STEP_NS);
}

/*
 * darwin-shutter, the cam motor of the shutter unit [I]: P40 (with P41 low) drives it and three switches report its
 * position: P25 (INT01), P26 (INT02) and P60 (INT16).  [O code] the sequencer (object 0x3ADEC, started after an
 * exposure's curtain travel) waits for P25 high, then P26 low and high, then P60 low, stops the motor and waits for
 * P25 low, each with a debounce of 500 us; it reports error 6 when a switch does not change within its time (about
 * 400 ms).  The position check (0x2838A, codes 0x10..0x12) accepts at rest only P25 low, P26 high, P60 high, so the
 * motor coasts past the P60 pulse.  [A] one turn of 60 ms: P25 low in 30..5, P26 low in 15..25, P60 low in 35..37;
 * the rest position is 40 ms; the motor coasts 3 ms.
 */
/* test-block-begin: darwin-cam */
#define DW_CAM_TURN_NS  (60 * 1000000LL)    /* [A] */
#define DW_CAM_REST_NS  (40 * 1000000LL)    /* [A] */
#define DW_CAM_COAST_NS (3 * 1000000LL)     /* [A] */

/* the switch levels (bit 0 P25, 1 P26, 2 P60) at a position, and the time to the next change */
static unsigned dw_cam_levels(int64_t pos, int64_t *next)
{
    static const int ms[] = { 5, 15, 25, 30, 35, 37, 65 };
    static const uint8_t lv[] = { 6, 7, 5, 7, 6, 2, 6 };    /* the levels before each edge */
    int64_t t = pos % DW_CAM_TURN_NS;
    unsigned i = 0;

    while (t >= ms[i] * 1000000LL) {
        i++;
    }
    *next = ms[i] * 1000000LL - t;
    return lv[i];
}
/* test-block-end: darwin-cam */
static int64_t dw_cam_pos = DW_CAM_REST_NS, dw_cam_since = -1;   /* position when stopped; start of the running motor, -1: stopped */
static int64_t dw_cam_halt = INT64_MAX;          /* when the coasting motor stands; INT64_MAX: driven */
static QEMUTimer *dw_cam_timer;

static void dw_cam_apply(void *opaque)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), t = MIN(now, dw_cam_halt), next;
    unsigned lv = dw_cam_levels(dw_cam_pos + (dw_cam_since < 0 ? 0 : t - dw_cam_since), &next);

    if (!dw_shutter_on) {
        return;
    }
    dw_pin_set(0x2, 0x5, lv & 1);
    dw_pin_set(0x2, 0x6, (lv >> 1) & 1);
    dw_pin_set(0x6, 0x0, (lv >> 2) & 1);
    dw_exti_update();
    if (dw_cam_since < 0) {
        return;
    }
    if (now >= dw_cam_halt) {
        dw_cam_pos = (dw_cam_pos + dw_cam_halt - dw_cam_since) % DW_CAM_TURN_NS;
        dw_cam_since = -1;
        error_printf("sony-a6700-darwin: shutter cam stands at %" PRId64 " us (icount %" PRId64 ")\n",
                     dw_cam_pos / 1000, dw_icount());
    } else {
        timer_mod(dw_cam_timer, MIN(now + next, dw_cam_halt));
    }
}

/* A write to PFR4, DDR4 or PDOR4: the motor drive */
static void dw_cam_update(void)
{
    uint32_t pfr = st_get(0x33010, 4), ddr = st_get(0x33210, 4), pdor = st_get(0x33410, 4);
    bool on = dw_out_level(pfr, ddr, pdor, 0) && !dw_out_level(pfr, ddr, pdor, 1);
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (!dw_shutter_on || on == (dw_cam_since >= 0 && dw_cam_halt == INT64_MAX)) {
        return;
    }
    if (!dw_cam_timer) {
        dw_cam_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, dw_cam_apply, NULL);
    }
    if (on) {
        dw_cam_halt = INT64_MAX;
        if (dw_cam_since < 0) {
            dw_cam_since = now;
        }
    } else {
        dw_cam_halt = now + DW_CAM_COAST_NS;
    }
    error_printf("sony-a6700-darwin: shutter cam motor %u (icount %" PRId64 ")\n", on, dw_icount());
    dw_cam_apply(NULL);
}

/* Darwin P1A (port 1 pin 10): the exposure hotline, DW_LINE_P1A (a6700-sio.h).  Sent like P09. */
static bool dw_p1a_now(void)
{
    return dw_out_level(st_get(0x33004, 4), st_get(0x33204, 4), st_get(0x33404, 4), 10);
}

/* A write to PFRx, DDRx or PDORx of port 0, 1 or 2: sends a line that changed (the CP link must have greeted). */
static void dw_line_update(void)
{
    bool now = dw_p09_level(st_get(0x33000, 4), st_get(0x33200, 4), st_get(0x33400, 4));
    bool p24 = dw_out_level(st_get(0x33008, 4), st_get(0x33208, 4), st_get(0x33408, 4), 4);

    if (now != dw_line_level) {
        dw_line_level = now;
        if (dw_lk[1].hello_ok) {
            dw_line_send(DW_LINE_P09, now);
        }
    }
    if (p24 != dw_p24_level) {
        dw_p24_level = p24;
        if (dw_lk[1].hello_ok) {
            dw_line_send(DW_LINE_P24, p24);
        }
    }
    if (dw_p1a_now() != dw_p1a_level) {
        dw_p1a_level = !dw_p1a_level;
        if (dw_lk[1].hello_ok) {
            dw_line_send(DW_LINE_P1A, dw_p1a_level);
        }
    }
}

/*
 * The supply cut.  The firmware switches the camera's rails with a row of output pins; P68 is the last of the row to go
 * high and the first to go low in the on/off sequences (0x1BC14 / 0x1BD16), and the off state clears it with P5C
 * (0xA74A, the fast off 0x7AB2) [O].  That P68 feeds the AP and CP supply is [I].  Nothing in the model changes; the
 * boundary sample reports the falling edge so that the launcher ends the run there.
 */
static bool dw_supply_on, dw_supply_cut;    /* file scope, layout-neutral */

static bool dw_supply_is_cut(void)
{
    return dw_supply_cut;
}


static void dw_supply_update(void)
{
    bool now = !(st_get(0x33018, 4) & BIT(8)) && (st_get(0x33218, 4) & BIT(8)) && (st_get(0x33418, 4) & BIT(8));

    if (now != dw_supply_on) {
        dw_supply_on = now;
        dw_supply_cut = !now;
        error_printf("sony-a6700-darwin: supply P68 %s (icount %" PRId64 ")\n", now ? "on" : "off", dw_icount());
    }
}

/*
 * darwin-shutter [I wiring, A times], default on: the shutter unit's charge drive P66 and its busy signal P65.
 * P65 is low at rest: the capture list waits for it low before an exposure with P66 high since start-up (state 0x20,
 * co-sim: a P65 that stays high there blocks the capture) [O code]. After setting P66 high the firmware waits for
 * P65 high (states 0x17, 0x18) [O code]; it sets P66 low with a time stamp before an exposure (state 0x0F, 0x1D298).
 * So: a rising edge of P66 starts a charge during which P65 reads high; P66 low ends it. That the two pins are one
 * mechanism is [I]; the start delay and the charge time are [A].  P65 must rise only after the exposure-end fall of
 * P1A: state 0x18 (0x1D87E) raises P1A again once P65 is high, and that second pulse ends the CP's MkOpen wait on its
 * P11.15; with an early P65 the pin is still high and there is no edge [O code + co-sim].  No drive data gives the delay.
 */
#define DW_SHUTTER_START_NS     (20 * 1000000LL)    /* [A] above the 4.8..6 ms to the exposure-end fall */
#define DW_SHUTTER_CHARGE_NS    (100 * 1000000LL)   /* [A] */
static bool dw_shutter_drive, dw_shutter_busy;  /* file scope, layout-neutral */
static QEMUTimer *dw_shutter_timer;

static void dw_shutter_set(bool busy)
{
    dw_shutter_busy = busy;
    dw_pin_set(0x6, 0x5, busy);
    error_printf("sony-a6700-darwin: shutter busy P65 %u (icount %" PRId64 ")\n", busy, dw_icount());
    dw_exti_update();
}

/* first expiry: the charge begins; second: it is complete */
static void dw_shutter_fire(void *opaque)
{
    bool busy = !dw_shutter_busy;

    dw_shutter_set(busy);
    if (busy) {
        timer_mod(dw_shutter_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + DW_SHUTTER_CHARGE_NS);
    } else {
        dw_curtain_open();      /* [A] the finished charge has moved the blades back */
    }
}

static void dw_shutter_update(void)
{
    bool drive = dw_out_level(st_get(0x33018, 4), st_get(0x33218, 4), st_get(0x33418, 4), 6);

    if (!dw_shutter_on || drive == dw_shutter_drive) {
        return;
    }
    dw_shutter_drive = drive;
    error_printf("sony-a6700-darwin: shutter drive P66 %u (icount %" PRId64 ")\n", drive, dw_icount());
    if (!dw_shutter_timer) {
        dw_shutter_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, dw_shutter_fire, NULL);
    }
    if (drive) {
        timer_mod(dw_shutter_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + DW_SHUTTER_START_NS);
    } else {
        timer_del(dw_shutter_timer);
        if (dw_shutter_busy) {
            dw_shutter_set(false);
        }
    }
}

/* The AP's XPWR_OFF level and its pending edge (below). */
static unsigned dw_poff_level = 1;      /* file scope, layout-neutral */
static QEMUTimer *dw_poff_timer;

static void dw_line_reset(void *opaque)
{
    dw_supply_on = dw_supply_cut = false;
    dw_poff_level = 1;
    if (dw_shutter_busy) {
        dw_pin_set(0x6, 0x5, false);    /* P65 rests low */
    }
    dw_shutter_drive = dw_shutter_busy = false;
    dw_curtain_drive = false;
    dw_curtain_open();
    if (dw_cam_timer) {
        timer_del(dw_cam_timer);
    }
    dw_cam_pos = DW_CAM_REST_NS;
    dw_cam_since = -1;
    dw_cam_halt = INT64_MAX;
    dw_cam_apply(NULL);
    dw_ocu =(typeof(dw_ocu)){ .tccp = UINT32_MAX, .tcsa = 0x40 };
    if (dw_ocu_timer) {
        timer_del(dw_ocu_timer);
    }
    if (dw_shutter_timer) {
        timer_del(dw_shutter_timer);
    }
    if (dw_poff_timer) {
        timer_del(dw_poff_timer);
    }
    dw_line_level = dw_p09_level(st_get(0x33000, 4), st_get(0x33200, 4), st_get(0x33400, 4));
    dw_p24_level = dw_out_level(st_get(0x33008, 4), st_get(0x33208, 4), st_get(0x33408, 4), 4);
    dw_p1a_level = dw_p1a_now();
    if (dw_lk[1].hello_ok) {
        dw_line_send(DW_LINE_P09, dw_line_level);
        dw_line_send(DW_LINE_P24, dw_p24_level);
        dw_line_send(DW_LINE_P1A, dw_p1a_level);
    }
}

/*
 * The AP's XPWR_OFF line (AP GPIO 18.6, a6700-sio.h) is the net to P5B [I].  The level takes effect at the AP's stamp in
 * Darwin's clock, at once when Darwin is already past it; the firmware's own armed falling edge does the rest.
 */
static void dw_poff_apply(void *opaque)
{
    error_printf("sony-a6700-darwin: P5B (AP XPWR_OFF) %u (icount %" PRId64 ")\n", dw_poff_level, dw_icount());
    dw_pin_set(0x5, 0xB, dw_poff_level);
    dw_exti_update();
}

static void dw_poff_receive(unsigned level, int64_t stamp)
{
    dw_poff_level = level;
    if (!dw_poff_timer) {
        dw_poff_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, dw_poff_apply, NULL);
    }
    timer_mod(dw_poff_timer, stamp + dw_sio_offset);
}

/*
 * The CP's two hotline levels of the capture (a6700-sio.h): CAP_REQ (CP GPIO 11.26) is the net to P29 [I] (INT05 is the
 * firmware's own H-level event), EXP_READY (CP GPIO 11.25) the net to P28 [I].
 */
static const struct {
    uint8_t id, pin;
    const char *name;
} dw_cp_lines[] = {
    { DW_LINE_CAP_REQ, 0x9, "P29 (CP CAP_REQ)" },
    { DW_LINE_EXP_READY, 0x8, "P28 (CP EXP_READY)" },
};
static unsigned dw_cp_line_level[ARRAY_SIZE(dw_cp_lines)];
static QEMUTimer *dw_cp_line_timer[ARRAY_SIZE(dw_cp_lines)];

static void dw_cp_line_apply(void *opaque)
{
    unsigned i = (uintptr_t)opaque;

    error_printf("sony-a6700-darwin: %s %u (icount %" PRId64 ")\n", dw_cp_lines[i].name, dw_cp_line_level[i],
                 dw_icount());
    dw_pin_set(0x2, dw_cp_lines[i].pin, dw_cp_line_level[i]);
    dw_exti_update();
}

static void dw_cp_line_receive(unsigned id, unsigned level, int64_t stamp)
{
    unsigned i = id == DW_LINE_CAP_REQ ? 0 : 1;

    dw_cp_line_level[i] = level;
    if (!dw_cp_line_timer[i]) {
        dw_cp_line_timer[i] = timer_new_ns(QEMU_CLOCK_VIRTUAL, dw_cp_line_apply, (void *)(uintptr_t)i);
    }
    timer_mod(dw_cp_line_timer[i], stamp + dw_sio_offset);
}

static char *dw_sio_hex(const uint8_t *b, uint32_t n)
{
    GString *g = g_string_sized_new(2 * n + 1);

    for (uint32_t i = 0; i < n; i++) {
        g_string_append_printf(g, "%02x", b[i]);
    }
    return g_string_free(g, false);
}

static void dw_sio_arm(void);
static void dw_sio_apply(DwSioRec *r);
static void dw_sio_event(DwSioRec *r);
static void dw_sio_finish(const DwSioRec *r, uint32_t lost, uint32_t under);

/*
 * plan Y.2: the events of one frame. A whole frame has one event at the stamp. A per-character frame has two per
 * character k: 2k is its start at muldiv(k, T, n), 2k + 1 its end at muldiv(k + 1, T, n).
 */
static unsigned dw_sio_nev(const DwSioRec *r)
{
    return r->chars ? 2 * r->n : 1;
}

static int64_t dw_sio_ev_at(const DwSioRec *r)
{
    if (!r->chars) {
        return r->stamp;
    }
    return r->stamp + muldiv64(r->ev / 2 + (r->ev & 1), r->t_ns, r->n);
}

/*
 * plan Y follow-up: frames with an event before the current clock that has not fired ("due" in the boundary JSON). Read
 * only. An event at the clock itself is not due: it fires at the resume, at its stamp, so a stop on it is not a fault.
 * A frame in flight across a full boundary keeps its later events and is not due.
 */
static uint64_t dw_sio_due(void)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint64_t due = 0;

    for (GList *l = g_queue_peek_head_link(&dw_sioq); l; l = l->next) {
        if (dw_sio_ev_at(l->data) < now) {
            due++;
        }
    }
    return due;
}

/* Applies the queued events due by limit, in stamp order; a frame leaves the queue after its last event. */
static void dw_sio_drain(int64_t limit)
{
    DwSioRec *r;

    while ((r = g_queue_peek_head(&dw_sioq)) && dw_sio_ev_at(r) <= limit) {
        if (!dw.refused) {
            dw_sio_event(r);
        }
        if (dw.refused || r->ev >= dw_sio_nev(r)) {
            g_queue_pop_head(&dw_sioq);
            g_free(r);
        }
    }
    dw_sio_arm();
}

static void dw_sio_fire(void *opaque)
{
    dw_sio_drain(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
}

static void dw_sio_arm(void)
{
    DwSioRec *head = g_queue_peek_head(&dw_sioq);

    if (!head) {
        if (dw_sio_timer) {
            timer_del(dw_sio_timer);
        }
        return;
    }
    if (!dw_sio_timer) {
        dw_sio_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, dw_sio_fire, NULL);
    }
    timer_mod(dw_sio_timer, dw_sio_ev_at(head));
}

/*
 * A resume fires the frames whose stamp is already past (the stop overshoot, plan U notes 2). A CP frame that ends
 * after the boundary of its epoch had its cut dropped (a6700_timebase_cut ignores a cut at or after next_ns), so the
 * resume asks for it again until the end is reached, as the CP role does (sio_vm_change in a6700-sio.c).
 */
static void dw_sio_vm_change(void *opaque, bool running, RunState state)
{
    if (running) {
        int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

        dw_sio_drain(now);
        if (dw_sio_cp_cut > now) {
            a6700_timebase_cut(dw_sio_cp_cut);
        } else {
            dw_sio_cp_cut = 0;
        }
    }
}

/* plan U.1: the frame's effect at its stamp (see the block above); the answer was sent at the XFER. */
static void dw_sio_apply(DwSioRec *r)
{
    uint8_t got[DW_FIFO];
    uint32_t lost = 0, under = 0;
    bool on = mfs5_slave_on();

    if (on != r->on) {
        dw_refuse("sio-stale-answer: XFER seq %u (stamp %" PRId64 " ns) was answered with the slave %s "
                  "and applied with it %s", r->seq, r->stamp, r->on ? "on" : "off", on ? "on" : "off");
        return;
    }
    csio_shift(&dw_mfs[5].csio, r->in, r->n, got, &lost, &under);   /* plan X.1: the same shift as the answer */
    if (r->who) {
        memcpy(r->ans, got, r->n);                                  /* plan AR: the CP's answer is this shift */
    } else if (on && memcmp(got, r->ans, r->n)) {
        char *want = dw_sio_hex(r->ans, r->n), *have = dw_sio_hex(got, r->n);

        dw_refuse("sio-stale-answer: XFER seq %u (stamp %" PRId64 " ns) answered %s, the TX FIFO "
                  "shifted %s at its stamp (the answer and the applied bytes differ)",
                  r->seq, r->stamp, want, have);
        g_free(want);
        g_free(have);
        return;
    }
    dw_sio_finish(r, lost, under);
}

/* plan Y.2: the frame is applied (whole or after its last character): logs, IRQ lines, idle timer, the queue counter. */
static void dw_sio_finish(const DwSioRec *r, uint32_t lost, uint32_t under)
{
    if (lost) {
        if (dw.ore_xfers++ < DW_LOG_MAX) {
            error_printf("sony-a6700-darwin: mfs5 receive overrun: %u AP bytes dropped, ORE set "
                         "[I] (XFER seq %u, stamp %" PRId64 " ns, icount %" PRId64 ")\n", lost,
                         r->seq, r->stamp, dw_icount());
        }
    }
    if (!r->on) {
        if (dw.off_xfers++ < DW_LOG_MAX) {
            error_printf("sony-a6700-darwin: SIO slave off: XFER seq %u not delivered, answered with "
                         "0xFF [A] (icount %" PRId64 ")\n", r->seq, dw_icount());
        }
    } else if (under) {
        if (dw.under_xfers++ < DW_LOG_MAX) {
            error_printf("sony-a6700-darwin: mfs5 TX underrun: %u of %u bytes shifted out as 0xFF "
                         "[A] (XFER seq %u, icount %" PRId64 ")\n", under, r->n, r->seq, dw_icount());
        }
    }
    mfs5_update();
    mfs5_idle_arm();
    a6700_sio_count_queue(false);
    if (r->who) {                       /* plan AR: the CP's answer leaves when the frame has run through */
        uint8_t body[4 + DW_FIFO];

        stl_le_p(body, r->seq);
        memcpy(body + 4, r->ans, r->n);
        dw_link_send(r->who, DW_LINK_XFER_RESP, body, 4 + r->n);
        a6700_sio_count_frame(true);
    }
}

/*
 * plan Y.2: one event of a per-character frame. The slave must still be the one the answer was computed with (checked at
 * every event). A start pops the TX byte the answer carries for this character (a mismatch is sio-stale-answer); an end
 * moves the AP byte into FIFO2. The shared csio_char_start / csio_char_end do the register rules.
 */
static void dw_sio_char_event(DwSioRec *r)
{
    unsigned k = r->ev / 2;

    if (r->cut) {
        /* plan AV: stopped by a disable inside the frame. A re-enable in the same frame is not followed: a slave armed
         * between two clock edges has no character alignment with the master [I], so the master reads 0xFF to the end of
         * the frame [A]; the next XFER starts on a character boundary and finds the re-armed slave. */
        r->ev++;
        if (r->ev == dw_sio_nev(r)) {
            dw_sio_finish(r, r->lost, r->under);
        }
        return;
    }
    if (mfs5_slave_on() != r->on) {
        dw_refuse("sio-stale-answer: XFER seq %u (stamp %" PRId64 " ns) was answered with the slave %s and "
                  "character %u is applied with it %s%s", r->seq, r->stamp, r->on ? "on" : "off", k,
                  r->on ? "off" : "on", r->who ? "" : " (the AP's answer left at the XFER and cannot be cut, plan AV)");
        return;
    }
    if (!(r->ev & 1)) {
        uint8_t got = csio_char_start(&dw_mfs[5].csio, &r->under);

        if (r->who) {
            r->ans[k] = got;
        } else if (got != r->ans[k]) {
            dw_refuse("sio-stale-answer: XFER seq %u (stamp %" PRId64 " ns) answered 0x%02x for character %u, "
                      "the TX FIFO shifted 0x%02x at its start", r->seq, r->stamp, r->ans[k], k, got);
            return;
        }
    } else {
        csio_char_end(&dw_mfs[5].csio, r->in[k], &r->lost);
        mfs5_idle_arm();
    }
    mfs5_update();
    r->ev++;
    if (r->ev == dw_sio_nev(r)) {
        dw_sio_finish(r, r->lost, r->under);
    }
}

/*
 * plan AV: the firmware disabled the slave (SioReset 0xB5F2 -> 0xB560: for a channel with DMA flags (word +0x1C) the stop
 * callback, then the NVIC clear-enable of the channel's lines (0xBD5E), then SCR &= ~0x1F [O static]). A CP frame that is running stops at this guest time (csio_frame_cut). The
 * CP's answer is collected per character and leaves at the frame's end, so it carries the cut. The AP's answer left at the
 * XFER and cannot be corrected: its frames keep the refusal in dw_sio_char_event. Frames not yet started keep it too.
 * DMAC: the requests are the RX/TX interrupt lines (dw_mfs_irq); no character reaches FIFO2 after the cut, so no further RX
 * request comes; the channel itself is stopped by the firmware's own DMACA write, which the DMAC model applies [I].
 */
static void dw_sio_slave_off(void)
{
    DwSioRec *r = g_queue_peek_head(&dw_sioq);
    static unsigned logged;

    if (!r || !r->who || !r->chars || r->cut || !r->ev || r->ev >= dw_sio_nev(r) ||
        r->stamp > qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL)) {
        return;
    }
    csio_frame_cut(&dw_mfs[5].csio, r->ev, r->n, r->ans);
    r->cut = true;
    if (logged++ < DW_LOG_MAX) {
        error_printf("sony-a6700-darwin: mfs5 slave disabled inside CP XFER seq %u after %u events (character %u): "
                     "the frame stops here, the CP reads 0xFF for the rest [I] (icount %" PRId64 ")\n",
                     r->seq, r->ev, r->ev / 2, dw_icount());
    }
    mfs5_update();
    mfs5_idle_arm();
}

/* plan Y.2: the next event of a frame: a character's event, or the whole frame's apply at its stamp. */
static void dw_sio_event(DwSioRec *r)
{
    if (r->who && !r->ev) {             /* the CP's frame starts now; its answer has not left yet */
        r->on = mfs5_slave_on();
        r->chars = r->chars && r->on;
    }
    if (r->chars) {
        dw_sio_char_event(r);
        return;
    }
    dw_sio_apply(r);
    r->ev = 1;
}

/*
 * plan U.1: a stamped XFER from the AP (dw_link_frame).  Darwin must be paused (a running Darwin is a stop), its
 * clock must not be past the stamp by more than the grain, and no earlier frame may still be held.
 */
static void dw_sio_receive(unsigned who, uint32_t seq, int64_t stamp, int64_t t_ns, const uint8_t *in, uint32_t n)
{
    uint8_t body[4 + DW_FIFO];
    DwSioRec *r;
    int64_t at, now;

    if (runstate_is_running()) {
        dw_refuse("sio-unstaggered: XFER seq %u arrived while Darwin runs (the epoch is not staggered, "
                  "plan U.2)", seq);
        return;
    }
    if (!dw_sio_offset_set) {
        dw_refuse("sio-offset-unset: XFER seq %u arrived before sio-vclock-offset-ns was set", seq);
        return;
    }
    if (n > DW_FIFO) {
        dw_refuse("link: stamped XFER of %u bytes exceeds the %u-byte MFS5 FIFO", n, DW_FIFO);
        return;
    }
    if (t_ns >= A6700_SIO_CUT_NS) {     /* plan Y.1.2 not implemented: one frame must fit the epoch's cut */
        dw_refuse("sio-frame-past-cut: XFER seq %u duration %" PRId64 " ns reaches the SIO cut (plan Y.1)",
                  seq, t_ns);
        return;
    }
    at = stamp + dw_sio_offset;
    now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    if (now > at + DW_SIO_GRAIN_NS) {
        dw_refuse("sio-unstaggered: XFER seq %u stamp %" PRId64 " ns (Darwin %" PRId64 " ns) is behind "
                  "the paused Darwin clock %" PRId64 " ns", seq, stamp, at, now);
        return;
    }
    if (who && !t_ns) {
        dw_refuse("link: the CP's XFER seq %u has no frame time T (its answer needs the per-character apply)", seq);
        return;
    }
    if (!g_queue_is_empty(&dw_sioq)) {
        const DwSioRec *e = g_queue_peek_head(&dw_sioq);

        dw_refuse("sio-pending-at-answer: %s XFER seq %u asks for an answer while an earlier frame (%s seq %u) is "
                  "not applied (plan U notes 2)", dw_master[who], seq, dw_master[e->who], e->seq);
        return;
    }
    if (at < dw_sio_last_at) {
        dw_refuse("link: XFER seq %u stamp %" PRId64 " ns is before the previous stamp", seq, stamp);
        return;
    }
    r = g_new0(DwSioRec, 1);
    r->stamp = at;
    r->t_ns = t_ns;
    r->seq = seq;
    r->n = n;
    r->who = who;
    r->on = mfs5_slave_on();
    /* plan Y.2: per character; =off or T = 0: one frame at the stamp. The CP's slave state is read at the stamp. */
    r->chars = dw_mfs_fm3 && t_ns > 0 && (who || r->on);
    memcpy(r->in, in, n);
    if (!who) {
        DwCsio peek = dw_mfs[5].csio;      /* plan X.1: the answer is the shift of a copy; the apply shifts the real state */
        uint32_t lost = 0, under = 0;

        csio_shift(&peek, in, n, r->ans, &lost, &under);
    }
    g_queue_push_tail(&dw_sioq, r);
    dw_sio_last_at = at;
    a6700_sio_count_queue(true);
    if (!who) {
        stl_le_p(body, seq);
        memcpy(body + 4, r->ans, n);
        dw_link_send(0, DW_LINK_XFER_RESP, body, 4 + n);
        a6700_sio_count_frame(true);
    }
    dw.xfers++;
    if (dw.xfers <= DW_LOG_MAX || dw.xfers % 100 == 0) {
        error_printf("sony-a6700-darwin: XFER #%" PRIu64 " %s seq %u, %u bytes, stamp %" PRId64 " ns "
                     "(Darwin %" PRId64 " ns), T %" PRId64 " ns %s, %s: byte0 0x%02x, answer byte0 0x%02x "
                     "(icount %" PRId64 ")\n", dw.xfers, dw_master[who], seq, n, stamp, at, t_ns,
                     r->chars ? "per character" : "one frame",
                     who ? "answered at its end" : r->on ? "answered" : "slave off",
                     in[0], who ? 0 : r->ans[0], dw_icount());
    }
    /* plan U.1.2: the AP's cut, in Darwin's clock; plan AR: the CP's is the end of T plus the settle, after the last event */
    if (who) {
        dw_sio_cp_cut = at + t_ns + A6700_SIO_SETTLE_NS;
        a6700_timebase_cut(dw_sio_cp_cut);
    } else {
        a6700_timebase_cut(at + A6700_SIO_CUT_NS);
    }
    dw_sio_arm();
}

/*
 * J.1: answer one AP XFER from the slave's current state (see the MFS5 comment above).  Called
 * from the chardev read handler, so it also runs while Darwin is paused at a lockstep boundary.
 * Overrun and underrun are counted; their logs are bounded like the XFER log.
 */
static void dw_serve_xfer(uint32_t seq, const uint8_t *in, uint32_t n)
{
    uint8_t body[DW_LINK_MAX_PAYLOAD];
    bool on = mfs5_slave_on();
    uint32_t under = 0, lost = 0;

    stl_le_p(body, seq);
    csio_shift(&dw_mfs[5].csio, in, n, body + 4, &lost, &under);     /* plan X.1: the same shift as the stamped path */
    if (lost) {
        if (dw.ore_xfers++ < DW_LOG_MAX) {
            error_printf("sony-a6700-darwin: mfs5 receive overrun: %u AP bytes dropped, ORE set "
                         "[I] (icount %" PRId64 ")\n", lost, dw_icount());
        }
    }
    if (!on) {
        if (dw.off_xfers++ < DW_LOG_MAX) {
            error_printf("sony-a6700-darwin: SIO slave off (SMR 0x%02x SCR 0x%02x): XFER seq %u "
                         "answered with 0xFF, nothing delivered [A] (icount %" PRId64 ")\n",
                         dw_mfs[5].csio.reg[0x00], dw_mfs[5].csio.reg[0x01], seq, dw_icount());
        }
    } else if (under) {
        if (dw.under_xfers++ < DW_LOG_MAX) {
            error_printf("sony-a6700-darwin: mfs5 TX underrun: %u of %u bytes shifted out as 0xFF "
                         "[A] (icount %" PRId64 ")\n", under, n, dw_icount());
        }
    }
    mfs5_update();
    mfs5_idle_arm();
    dw.xfers++;
    if (dw.xfers <= DW_LOG_MAX || dw.xfers % 100 == 0) {
        error_printf("sony-a6700-darwin: XFER #%" PRIu64 " seq %u, %u bytes, %s: AP byte0 0x%02x, "
                     "Darwin byte0 0x%02x crc field 0x%04x (icount %" PRId64 ")\n", dw.xfers, seq,
                     n, !on ? "slave off, not delivered" :
                     under ? "received, TX underrun" : "received", in[0], body[4],
                     n == DW_FIFO ? lduw_le_p(body + 4 + 0x7E) : 0, dw_icount());
    }
    dw_link_send(0, DW_LINK_XFER_RESP, body, 4 + n);
    a6700_sio_count_frame(true);
}

/* ------------------------------------------------------------------ DMAC (plan AR) */

/*
 * FM3 DMAC 0x40060000 [W MP ch.9 p.473-483]: DMACR +0x00, channel n at +0x10 + 0x10 * n: DMACA, DMACB, DMACSA, DMACDA.
 * Driver [O darwin_core.bin]: init 0x62C0 zeroes DMACA of channels 0..7, sets DMACR.DE through the bit-band alias
 * 0x42C0007C and enables NVIC 38 and 42..45 (0x653C); the setup 0x643E (table of 8 channels at 0x377B8, stride 0x18:
 * DMACA, DMACB, DMACSA, DMACDA, EB alias, PB alias) checks EB through the alias, then its worker 0x6392 writes DMACSA,
 * DMACDA, DMACB and, last, DMACA with EB; the handler 0x6500 (NVIC 38) calls 0x64C6 for each of channels 0..3 whose
 * DMACB has EI/CI and a non-zero SS; 0x64C6 clears SS (bits 18:16) and hands the old SS to the completion callback 0xBA0C.
 * Interrupt: channels 0..3 on IRQ 38 (the firmware's table word at 0x43D4 is 0x6501 = handler 0x6500 for vector 54 =
 * IRQ 38), channels 4..7 on IRQ 42..45 (see dw_dmac_irq).  The default-on request path is the
 * peripheral interrupt signal routed by DRQSEL [W MP p.283-284]: request n = DRQSEL bit n (MFS5 RX bit 22, TX bit 23; the
 * entry 3 descriptors at 0x39598 select IS 0x36 and 0x37 [O], [I] for the other channels).
 * Users [O, the only callers of the start 0x643E through the table word 0x37880]: channel 6 (0x15ADA: ADC unit 1 scan, IS 0x26,
 * demand, halfword, FS and FD, EM and all reloads, no interrupt) and channel 2 (0x35B90: one word from 0x40023004 to a
 * buffer, IS 0x3F = IDREQ[31] = external interrupt ch.3 routed by DRQSEL bit 31, MS 0 block, BC 0, TC 0, FS, no EI/CI,
 * ST 0: a hardware block transfer, not a software copy; the end is polled: 0x6302 and 0x632E read EB and SS 5, 0x35C36
 * stops the channel).  MFS5 uses the demand channels 0 and 1.  No driver sets ST.
 * Modelled [W MP ch.9 p.443-483, whole device]: software (ST, IS 0) and hardware (IS 0x20 + n) trigger; block (one block
 * of BC + 1 units per request or ST, TC + 1 blocks), burst (all (BC + 1) * (TC + 1) units on one request) and demand
 * (one unit per request level, BC 0, TC + 1 units); hardware block and burst start on the rising edge of the request;
 * TW; FS; FD; RC/RS/RD reload at a successful end; EM; EI/CI; SS 1..5 and 7; PB and DMACR.DH pause (SS 7 while a
 * started transfer is paused, no interrupt); DE = 0 and EB = 0 stop (SS 2 for a started transfer); DMACR.DS; PR (rotation).
 * [A] A transfer completes at once in guest time: the pause and the stop of a started channel can only see the gaps
 * between the blocks of the requests of one service pass; the manual's transfer gap is the pass.  No driver depends on the
 * duration.  [A] An access that crosses 2^32 ends with SS 1.  [A] DE = 0 leaves EB set [W MP p.471]; a stop of a channel
 * that has not started (waiting for its first request) leaves SS alone except for demand channels, whose MFS5 firmware
 * behaviour (SS 2 on a stop) is kept as it was.  Refused (prohibited by the manual): MS 3, TW 3, IS 1..0x1F, ST with IS
 * or with demand or with EM, demand with BC.
 */
#define DW_IRQ_DMAC     38      /* channels 0..3 */
#define DW_IRQ_DMAC4    42      /* channel 4; 5..7 follow */
/* the bus, the NVIC line and the refusal state of the machine (the unit test of this block stubs them) */
static bool dw_dmac_bus(bool write, uint32_t addr, uint8_t *buf, unsigned size);
static void dw_dmac_irq(uint8_t pending);
static bool dw_dmac_refused(void);

/* test-block-begin: darwin-dmac */
#define DW_DMAC_CH      8
#define DMA_EB          BIT(31)
#define DMA_PB          BIT(30)
#define DMA_ST          BIT(29)
#define DMB_EM          BIT(0)
#define DMB_CI          BIT(19)
#define DMB_EI          BIT(20)
#define DMB_RD          BIT(21)
#define DMB_RS          BIT(22)
#define DMB_RC          BIT(23)
#define DMB_SS_MASK     0x70000u
enum { DMA_SS_ADDR = 1, DMA_SS_STOP = 2, DMA_SS_SRC = 3, DMA_SS_DST = 4, DMA_SS_OK = 5 };

typedef struct DwDmacCh {
    uint32_t a, b, sa, da;
    uint32_t a0, sa0, da0;      /* the values at enable, for the reload bits */
    bool run;                   /* Transfer state: the first request was taken (not Wait-1st-trigger) */
} DwDmacCh;

static struct {
    uint32_t cr;
    DwDmacCh ch[DW_DMAC_CH];
    bool busy, again;
    unsigned rot;               /* PR = 1: the channel after the last one served starts the next pass */
} dw_dmac;
static bool dw_drq[32];         /* transfer request lines IDREQ[n] */
static bool dw_drq_prev[32];    /* the level at the last service pass: hardware block and burst start on the rising edge */

static unsigned dmac_dh(void) { return (dw_dmac.cr >> 24) & 0xF; }

/* a channel that took its first request; demand channels count as started at enable (the MFS5 behaviour, [A]) */
static bool dmac_started(const DwDmacCh *c)
{
    return (c->a & DMA_EB) && (c->run || ((c->b >> 28) & 3) == 2);
}

static unsigned dmac_ss(const DwDmacCh *c) { return (c->b >> 16) & 7; }

static void dmac_set_ss(DwDmacCh *c, unsigned ss)
{
    c->b = (c->b & ~DMB_SS_MASK) | (ss << 16);
}

static void dmac_update_irq(void)
{
    uint8_t pending = 0;

    for (unsigned n = 0; n < DW_DMAC_CH; n++) {
        const DwDmacCh *c = &dw_dmac.ch[n];
        unsigned ss = dmac_ss(c);

        bool l = (ss == DMA_SS_OK && (c->b & DMB_CI)) || (ss >= DMA_SS_ADDR && ss <= DMA_SS_DST && (c->b & DMB_EI));

        pending |= l << n;
    }
    dw_dmac_irq(pending);
}

static bool dmac_active(const DwDmacCh *c)
{
    return (c->a & DMA_EB) && !(c->a & DMA_PB) && (dw_dmac.cr & BIT(31)) && !dmac_dh();
}

/* DS follows DE and DH: every transfer stops at once here [A], so all channels are stopped when DE = 0 or DH != 0 */
static void dmac_set_ds(void)
{
    dw_dmac.cr = (dw_dmac.cr & ~BIT(30)) | ((!(dw_dmac.cr & BIT(31)) || dmac_dh()) ? BIT(30) : 0);
}

/* pause state of a channel: SS 7 while a started transfer is paused, SS 0 when the pause is cancelled [W MP p.457-458] */
static void dmac_pause_update(DwDmacCh *c)
{
    bool paused = (c->a & DMA_PB) || dmac_dh();

    if (paused && dmac_started(c)) {
        dmac_set_ss(c, 7);
    } else if (!paused && dmac_ss(c) == 7) {
        dmac_set_ss(c, 0);
    }
}

static void dmac_end(DwDmacCh *c, unsigned ss)
{
    dmac_set_ss(c, ss);
    c->a &= ~(DMA_PB | DMA_ST);
    c->run = false;
    if (ss != DMA_SS_OK || !(c->b & DMB_EM)) {
        c->a &= ~DMA_EB;
    }
    if (ss == DMA_SS_OK) {
        c->a = (c->a & ~0xF0000u & ~0xFFFFu) | ((c->b & DMB_RC) ? (c->a0 & 0xF0000u) | (c->a0 & 0xFFFFu) : 0);
        if (c->b & DMB_RS) {
            c->sa = c->sa0;
        }
        if (c->b & DMB_RD) {
            c->da = c->da0;
        }
    }
}

/* one access pair of a channel (TW bytes); false when it ended in an error status */
static bool dmac_xfer(DwDmacCh *c)
{
    unsigned size = 1u << ((c->b >> 26) & 3);
    uint8_t buf[4];

    c->run = true;
    if ((!(c->b & BIT(25)) && c->sa + (size - 1) < c->sa) || (!(c->b & BIT(24)) && c->da + (size - 1) < c->da)) {
        dmac_end(c, DMA_SS_ADDR);
        return false;
    }
    if (!dw_dmac_bus(false, c->sa, buf, size)) {
        dmac_end(c, DMA_SS_SRC);
        return false;
    }
    if (!dw_dmac_bus(true, c->da, buf, size)) {
        dmac_end(c, DMA_SS_DST);
        return false;
    }
    if (!(c->b & BIT(25))) {
        c->sa += size;
    }
    if (!(c->b & BIT(24))) {
        c->da += size;
    }
    return true;
}

/* one transfer unit of a channel (demand mode, TW bytes) */
static void dmac_unit(DwDmacCh *c)
{
    if (!dmac_xfer(c)) {
        return;
    }
    if (!(c->a & 0xFFFF)) {
        dmac_end(c, DMA_SS_OK);
    } else {
        c->a--;
    }
}

/* one block of BC + 1 units and TC - 1; false when the channel ended (error or the last block) */
static bool dmac_block(DwDmacCh *c)
{
    for (unsigned i = 0; i <= ((c->a >> 16) & 0xF); i++) {
        if (!dmac_xfer(c)) {
            return false;
        }
    }
    if (!(c->a & 0xFFFF)) {
        dmac_end(c, DMA_SS_OK);
        return false;
    }
    c->a--;
    return true;
}

/*
 * Runs every enabled channel whose request is asserted, until no line moves a unit any more.  A pass gives each channel one
 * block (software or hardware block mode, the transfer gap), or the whole transfer (burst); the demand channels take a unit
 * for every request level.  The channel order is fixed (ch.0 first) or rotates after the last channel served (DMACR.PR).
 */
static void dw_dmac_service(void)
{
    bool moved;

    if (dw_dmac.busy) {
        dw_dmac.again = true;
        return;
    }
    dw_dmac.busy = true;
    do {
        bool edge[32];

        moved = dw_dmac.again;
        dw_dmac.again = false;
        for (unsigned i = 0; i < 32; i++) {
            edge[i] = dw_drq[i] && !dw_drq_prev[i];
            dw_drq_prev[i] = dw_drq[i];
        }
        for (unsigned k = 0; k < DW_DMAC_CH && !dw_dmac_refused(); k++) {
            unsigned n = (k + ((dw_dmac.cr & BIT(28)) ? dw_dmac.rot : 0)) % DW_DMAC_CH;
            DwDmacCh *c = &dw_dmac.ch[n];
            unsigned is = (c->a >> 23) & 0x3F, ms = (c->b >> 28) & 3;

            if (!dmac_active(c)) {
                continue;
            }
            if (ms == 2) {
                while (dmac_active(c) && (is & 0x20) && dw_drq[is & 0x1F] && !dw_dmac_refused()) {
                    dmac_unit(c);
                    dw_dmac.rot = n + 1;
                    moved = true;
                }
            } else if ((c->a & DMA_ST) || ((is & 0x20) && edge[is & 0x1F])) {
                if (ms == 0) {
                    dmac_block(c);
                } else {
                    while (dmac_block(c)) {
                    }
                }
                dw_dmac.rot = n + 1;
                moved = true;
            }
        }
    } while (moved && !dw_dmac_refused());
    dw_dmac.busy = false;
    dmac_update_irq();
}

static uint32_t dmac_reg(uint32_t o)
{
    unsigned n = (o - 0x10) >> 4;

    if (o < 0x10) {
        return dw_dmac.cr;
    }
    switch (o & 0xC) {
    case 0x0: return dw_dmac.ch[n].a;
    case 0x4: return dw_dmac.ch[n].b;
    case 0x8: return dw_dmac.ch[n].sa;
    default:  return dw_dmac.ch[n].da;
    }
}

static void dmac_write_a(unsigned n, uint32_t v)
{
    DwDmacCh *c = &dw_dmac.ch[n];
    bool was = c->a & DMA_EB;
    unsigned is = (v >> 23) & 0x3F, ms = (c->b >> 28) & 3;

    if ((v & DMA_EB) && (!was || ((v & DMA_ST) && !(c->a & DMA_ST)))) {
        /* the combinations the manual prohibits [W MP p.454, 477-481] */
        if (ms == 3 || ((c->b >> 26) & 3) == 3 || (is && !(is & 0x20)) || ((v & DMA_ST) && (is || ms == 2 ||
                                                                                          (c->b & DMB_EM))) ||
            (ms == 2 && ((v >> 16) & 0xF))) {
            dw_refuse("dmac: channel %u DMACA 0x%x DMACB 0x%x is a combination the manual prohibits", n, v, c->b);
            return;
        }
    }
    if ((v & DMA_EB) && !was) {
        if (is & 0x20) {
            /*
             * Disable -> Wait-1st-trigger with the request already high: the rising edge is not detected and the
             * transfer waits for the next one [W MP p.467, section 4.4 step 13, "In the case of Block transfer mode ..."].
             * The level is taken as seen at enable, whether or not an unrelated service pass ran since it rose; other
             * channels on the line get their pending edge first.
             */
            dw_dmac_service();
            dw_drq_prev[is & 0x1F] = dw_drq[is & 0x1F];
        }
        c->a = v;
        c->a0 = v;
        c->sa0 = c->sa;
        c->da0 = c->da;
        c->run = false;
    } else if (!(v & DMA_EB) && was) {
        bool started = dmac_started(c);

        c->a = v & ~DMA_PB;
        if (started) {
            dmac_end(c, DMA_SS_STOP);
        }
        c->a &= ~(DMA_EB | DMA_PB | DMA_ST);
        c->run = false;
    } else {
        bool stop = was && dmac_started(c) && (c->a & DMA_ST) && !(v & DMA_ST);   /* ST cleared during the transfer */

        c->a = v;
        if (stop) {
            dmac_end(c, DMA_SS_STOP);
        }
    }
    dmac_pause_update(c);
}

/* register word at the word offset w (0 DMACR, 0x10..0x8F the channels) */
static uint32_t dmac_read_word(uint32_t w)
{
    return dmac_reg(w);
}

static void dmac_write(uint32_t o, unsigned size, uint32_t val)
{
    uint32_t w = o & ~3u, cur, v;
    unsigned n = (o - 0x10) >> 4;

    cur = dmac_reg(w);
    v = size == 4 ? val : (cur & ~(((1u << (8 * size)) - 1) << (8 * (o - w)))) | (val << (8 * (o - w)));
    if (w == 0) {
        dw_dmac.cr = v;
        dmac_set_ds();
        for (n = 0; n < DW_DMAC_CH; n++) {
            DwDmacCh *c = &dw_dmac.ch[n];

            if (!(v & BIT(31)) && dmac_started(c)) {  /* DE = 0: a started transfer stops, EB stays set [W MP p.471, 475] */
                dmac_end(c, DMA_SS_STOP);
                if (((c->b >> 28) & 3) != 2) {            /* the demand channels clear EB, as the MFS5 model did [A] */
                    c->a |= DMA_EB;
                }
            }
            dmac_pause_update(c);
        }
    } else {
        DwDmacCh *c = &dw_dmac.ch[n];

        switch (w & 0xC) {
        case 0x0: dmac_write_a(n, v); break;
        case 0x4: c->b = (v & ~DMB_SS_MASK) | (c->b & v & DMB_SS_MASK); break;     /* SS is R/W0 */
        case 0x8: c->sa = v; break;
        default:  c->da = v; break;
        }
    }
    dw_dmac_service();
}
/* test-block-end: darwin-dmac */

static bool dw_dmac_bus(bool write, uint32_t addr, uint8_t *buf, unsigned size)
{
    MemTxResult r = write ? address_space_write(&address_space_memory, addr, MEMTXATTRS_UNSPECIFIED, buf, size)
                          : address_space_read(&address_space_memory, addr, MEMTXATTRS_UNSPECIFIED, buf, size);

    return r == MEMTX_OK;
}

static void dw_dmac_request(unsigned idreq, bool level)
{
    dw_drq[idreq] = level;
}

/*
 * The firmware's vectors give channels 4..7 their own IRQ 42..45 (stubs 0x652C..0x6538) beside IRQ 38, whose handler
 * serves channels 0..3 [O]; this is the DMAC assignment of IRQCMODE 0 for those lines [W MP Table 7-1 p.272-273], and
 * the firmware never writes IRQCMODE [O].  Bit n of pending = channel n has an interrupt.
 */
static void dw_dmac_irq(uint8_t pending)
{
    qemu_set_irq(dw.nvic[DW_IRQ_DMAC], (pending & 0x0F) != 0);
    for (unsigned n = 4; n < DW_DMAC_CH; n++) {
        qemu_set_irq(dw.nvic[DW_IRQ_DMAC4 + n - 4], (pending >> n) & 1);
    }
}

static bool dw_dmac_refused(void)
{
    return dw.refused;
}

static bool dw_dmac_read(uint32_t off, uint32_t o, unsigned size, uint32_t *v)
{
    if (o >= 0x10 + 0x10 * DW_DMAC_CH || (o >= 4 && o < 0x10)) {
        *v = st_get(off, size);
        return true;
    }
    *v = word_part(dmac_read_word(o & ~3u), o & ~3u, o, size);
    return true;
}

static bool dw_dmac_write(uint32_t off, uint32_t o, unsigned size, uint32_t val)
{
    if (o >= 0x10 + 0x10 * DW_DMAC_CH || (o >= 4 && o < 0x10)) {
        st_put(off, size, val);
        return true;
    }
    dmac_write(o, size, val);
    return true;
}

/* DRQSEL changed: the MFS interrupt signals go to the NVIC or to the DMAC as requests */
static void dw_mfs_irq(unsigned ch);
static void dw_drq_changed(void)
{
    for (unsigned ch = 0; ch < DW_MFS_CH; ch++) {
        dw_mfs_irq(ch);
    }
    adc_update_irq(0);                                          /* the scan interrupt goes to the NVIC or the DMAC */
    adc_update_irq(1);
    dw_exti_update();
}

/*
 * NVIC lines of a channel under IRQCMODE 1 [W MP Table 7-1 p.271-274, the layout of the X1 notes]: ch.0..3 share one line
 * for RX, TX and status; ch.4 and ch.5 have an RX line and a TX line (ch.4 19/20, ch.5 21/22).  The lines of ch.6 and
 * ch.7 (42..45) belong to DMAC channels 4..7 in this part's vectors [O, dw_dmac_irq], so ch.6 and ch.7 have no NVIC
 * line here; their DMAC requests are kept.
 */
#define DW_MFS_IRQ_CH   6
static const uint8_t dw_mfs_rx_irq[DW_MFS_IRQ_CH] = { 15, 16, 17, 18, 19, DW_IRQ_MFS5_RX };
static const uint8_t dw_mfs_tx_irq[DW_MFS_IRQ_CH] = { 15, 16, 17, 18, 20, DW_IRQ_MFS5_TX };

static void dw_mfs_irq(unsigned ch)
{
    bool rx, tx;

    uint32_t drq = st_get(0x31000, 4);                          /* DRQSEL: bit 12 + 2 ch RX, 13 + 2 ch TX [W MP p.283] */
    unsigned rb = 12 + 2 * ch;

    mfs_irq_lines(&dw_mfs[ch], &rx, &tx);
    dw_drq[rb] = rx && (drq & BIT(rb));
    dw_drq[rb + 1] = tx && (drq & BIT(rb + 1));
    rx = rx && !(drq & BIT(rb));
    tx = tx && !(drq & BIT(rb + 1));
    if (ch >= DW_MFS_IRQ_CH) {
        /* no NVIC line */
    } else if (dw_mfs_rx_irq[ch] == dw_mfs_tx_irq[ch]) {
        qemu_set_irq(dw.nvic[dw_mfs_rx_irq[ch]], rx || tx);
    } else {
        qemu_set_irq(dw.nvic[dw_mfs_rx_irq[ch]], rx);
        qemu_set_irq(dw.nvic[dw_mfs_tx_irq[ch]], tx);
    }
    dw_dmac_service();
}

static void mfs5_update(void)
{
    dw_mfs_irq(5);
}

/*
 * Idle detection (plan X.1, CM p.120): a virtual timer of 8 baud clocks from the last received character or RDR read.
 * Armed only while csio_idle_wanted holds; it fires RDRF with characters held below the threshold.
 */
static void dw_mfs_idle_fire(void *opaque)
{
    unsigned ch = (unsigned)(uintptr_t)opaque;

    if (csio_idle_wanted(&dw_mfs[ch].csio)) {
        dw_mfs[ch].csio.idle = true;
        dw_mfs_irq(ch);
    }
}

static void dw_mfs_idle_arm(unsigned ch)
{
    if (!dw_mfs_idle[ch]) {
        return;
    }
    if (csio_idle_wanted(&dw_mfs[ch].csio)) {
        timer_mod(dw_mfs_idle[ch], qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  (int64_t)csio_idle_ticks(&dw_mfs[ch].csio) * DW_BAUD_NS);
    } else {
        timer_del(dw_mfs_idle[ch]);
    }
}

static void mfs5_idle_arm(void)
{
    dw_mfs_idle_arm(5);
}

/* test-block-begin: darwin-batsim */
/*
 * [stand-in] A simulated power pack without authentication support, NOT an NP-FZ100. It reports that it does not
 * support authentication (that register reads 0) and leaves the decision to the firmware. It answers no authentication
 * message.
 *
 * Link layer, decoded from the Darwin frame builder 0x10830, the transfer 0x1B660/0x1B63A and the parser 0x10DB0: each
 * message byte travels as the pair (0x80, byte), TDR carries the inverse of it, a message is b0, b1, b2 (low nibble:
 * payload count), payload, check [O]. The camera reads the reply from the characters clocked in the same window, parsed
 * from its start [O], so the pack answers inside the camera's own message on one data wire [I]: the wire echoes the
 * camera's bytes, the pack turns b0 into the reply type (0x30, 0x50, 0xC0 to 0x3C, 0x5C, 0xCC), fills the bytes a read
 * leaves empty and fills the check slot.
 *
 * After the 0x5C exchange the messages are scrambled with a table of the Darwin image, which the model reads from guest
 * memory; the seed 0x5C carries selects the start and the step [O].
 */
#define BATSIM_SCRAMBLE_AT  0x388F0
#define BATSIM_SCRAMBLE_LEN 13

typedef struct {
    uint8_t msg[12];             /* the request of this window, in plain */
    uint8_t reply[12];           /* the message the camera reads from it, in plain */
    uint8_t line0;               /* b0 as it comes on the wire */
    unsigned at;                 /* character index in this window */
    unsigned idx, step;          /* position in the scrambling table */
    bool scrambled;
    bool in, done;               /* in a window; the request is complete */
} DwBatSim;

/*
 * Register values by (group, register); every other register reads 0 [U]. The meanings are read from the Darwin register
 * handlers [I], the values are chosen [A]: state of charge 80 %, 800 of 1000 capacity units, a room-temperature code.
 */
static uint8_t batsim_reg(unsigned group, unsigned reg)
{
    static const struct { uint8_t group, reg, value; } tab[] = {
        { 0, 0x32, 0x80 },                              /* temperature, raw code */
        { 1, 0x02, 0x84 },                              /* temperature */
        { 1, 0x04, 80 },                                /* state of charge, percent */
        { 1, 0x0E, 800 & 0xFF }, { 1, 0x0F, 800 >> 8 }, /* remaining capacity */
        { 1, 0x4C, 1000 & 0xFF }, { 1, 0x4D, 1000 >> 8 },   /* full capacity */
    };

    for (unsigned i = 0; i < sizeof(tab) / sizeof(tab[0]); i++) {
        if (tab[i].group == group && tab[i].reg == reg) {
            return tab[i].value;
        }
    }
    return 0;
}

/* the check byte of a reply of n payload bytes (Darwin 0x12D3E) [O]; bit 7 set: the reply needs nothing further [I] */
static uint8_t batsim_check(const uint8_t *m, unsigned n)
{
    unsigned t = 4, exp;

    if (!n) {
        exp = ((m[1] + 0x1F) & 0x70) | ((m[1] ^ (m[2] + m[0] + 2)) & 0x0F);
    } else {
        for (unsigned i = 0; i < n + 3; i++) {
            t += (m[i] >> 4) + (m[i] & 0x0F);
        }
        exp = m[1] ^ (t & 0xFF);
    }
    return 0x80 | (exp & 0x7F);
}

/* the 0xCC messages with which the firmware's start-up list tells the pack about the camera (table 0x38900) [O] */
static bool batsim_camera_write(uint8_t b1, uint8_t b2)
{
    static const uint8_t tab[][2] = {
        { 0x2A, 0x14 }, { 0x36, 0x16 }, { 0x3C, 0x13 }, { 0x53, 0x11 }, { 0x30, 0x16 }, { 0x40, 0x12 },
    };

    for (unsigned i = 0; i < sizeof(tab) / sizeof(tab[0]); i++) {
        if (tab[i][0] == b1 && tab[i][1] == b2) {
            return true;
        }
    }
    return false;
}

/* whether the pack puts a check byte on this request; without one the camera reads no reply */
static bool batsim_answers(uint8_t b0, uint8_t b1, uint8_t b2)
{
    switch (b0) {
    case 0x00:
        return !b1 && !b2;                              /* the idle message of a link start */
    case 0x30: case 0x3C: case 0x5C:
        return true;
    case 0xCC:
        return batsim_camera_write(b1, b2);
    default:
        return false;
    }
}

/*
 * One character of the link: tdr is the byte Darwin sends, tab the scrambling table, the result is the byte on SIN.
 * The wire shows the camera's byte wherever the pack does not drive it.
 */
static uint8_t batsim_char(DwBatSim *s, uint8_t tdr, const uint8_t *tab)
{
    uint8_t x = ~tdr, k, plain, out;
    unsigned at, i, n;

    if (!s->in || (s->done && x == 0x80)) {             /* a new window begins with its first marker */
        if (x != 0x80) {
            return x;
        }
        s->at = 0;
        s->in = true;
        s->done = false;
    }
    at = s->at++;
    if (s->done) {
        return x;                                       /* the padding after the message */
    }
    if (!(at & 1)) {
        s->in = x == 0x80;                              /* else: not a message, wait for the next marker */
        return x;
    }
    i = at / 2;
    if (!i) {
        s->line0 = x;
        if (!x) {
            s->scrambled = false;                       /* the idle message is sent in plain */
        }
    }
    k = s->scrambled ? tab[(s->idx + i * s->step) % BATSIM_SCRAMBLE_LEN] : 0;
    n = i > 2 ? s->msg[2] & 0x0F : 0;
    plain = x ^ k;
    out = x;
    if (!i) {
        s->msg[0] = plain;
        s->reply[0] = plain ? plain | 0x0C : 0;         /* the reply type */
        out = s->reply[0] ^ k;
    } else if (i < 3) {
        s->msg[i] = s->reply[i] = plain;                /* b1 and b2: the echo */
        if (i == 2 && (plain & 0x0F) > 8) {
            s->in = false;
        }
    } else if (i < n + 3) {
        s->msg[i] = s->reply[i] = plain;
        if (s->msg[0] == 0x30 || s->msg[0] == 0x3C) {   /* a read: the camera leaves the bytes to the pack */
            s->reply[i] = batsim_reg(s->msg[2] >> 4, (uint8_t)(s->msg[1] + i - 3));
            out = s->reply[i] ^ k;
        }
    } else {                                            /* the check slot ends the message */
        s->done = true;
        if (batsim_answers(s->msg[0], s->msg[1], s->msg[2])) {
            s->reply[i] = batsim_check(s->reply, n);
            out = s->reply[i] ^ k;
        }
        if (s->scrambled) {                             /* the camera's parser used n + 4 table entries */
            s->idx = (s->idx + (n + 4) * s->step) % BATSIM_SCRAMBLE_LEN;
        }
        if (s->msg[0] == 0x5C) {
            s->scrambled = true;
            s->idx = s->msg[1] >> 4;
            s->step = (s->msg[1] & 0x0F) % BATSIM_SCRAMBLE_LEN;
        }
    }
    return out;
}
/* test-block-end: darwin-batsim */

static DwBatSim dw_batsim;
/*
 * darwin-battery-sim [stand-in], default on: the firmware reads this pack, does not certify it and asks the user whether
 * to continue using it. The model answers nothing for the user.
 */
static bool dw_batsim_on = true;
static bool dw_batsim_set;

/* one line for each distinct request, so a run shows what the firmware asked for */
static void dw_batsim_log(const uint8_t *m)
{
    static uint32_t seen[128];
    static unsigned nseen;
    uint32_t key = (m[0] << 16) | (m[1] << 8) | m[2];

    for (unsigned i = 0; i < nseen; i++) {
        if (seen[i] == key) {
            return;
        }
    }
    if (nseen < 128) {
        seen[nseen++] = key;
        error_printf("sony-a6700-darwin: battery-sim request %02x %02x %02x (icount %" PRId64 ")\n",
                     m[0], m[1], m[2], dw_icount());
    }
}

/* the SIN byte of MFS2 (Z.3): the wire model of the pins (MP p.503, p.492 Table 2-2, p.506) */
static uint8_t dw_mfs2_sin(void)
{
    /*
     * The pack is on the port that the firmware selects with EPFR07 bit 31 [I]: with the port's pins released from
     * P48/P49, this is the path of the camera's own pack (the single slot of this body).
     */
    if (dw_batsim_on && (st_get(0x3361C, 4) & (1u << 31))) {
        bool was = dw_batsim.done;
        uint8_t tab[BATSIM_SCRAMBLE_LEN], sin;

        address_space_read(&address_space_memory, BATSIM_SCRAMBLE_AT, MEMTXATTRS_UNSPECIFIED, tab, sizeof(tab));
        sin = batsim_char(&dw_batsim, dw_mfs[2].x.sh, tab);

        if (dw_batsim.done && !was) {
            dw_batsim_log(dw_batsim.msg);
        }
        return sin;
    }
    return mfs2_sin_byte(st_get(0x33010, 4), st_get(0x33210, 4), st_get(0x33410, 4), &dw_mfs[2].csio,
                         dw_mfs[2].x.sh, dw_mfs2_single, dw_mfs2_pull_hi);
}

/* plan Z.1 character engine: the timer of a channel fires at the end of its character */
static void dw_mfs_kick(unsigned ch)
{
    if (mfs_tx_start(&dw_mfs[ch])) {
        timer_mod(dw_mfs_char[ch], qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + (int64_t)mfs_char_ns(&dw_mfs[ch].csio));
    }
}

static void dw_mfs_char_fire(void *opaque)
{
    unsigned ch = (unsigned)(uintptr_t)opaque;
    uint8_t sin = ch == 2 ? dw_mfs2_sin() : 0xFF;     /* the other channels: the idle line [A] */

    mfs_char_end(&dw_mfs[ch], ch, sin);
    dw_mfs_irq(ch);
    dw_mfs_kick(ch);
}

static bool mfs3_read(uint32_t off, uint32_t o, unsigned size, uint32_t *v);
static bool mfs3_write(uint32_t off, uint32_t o, unsigned size, uint32_t val);
static bool guard_write(DwBlock *b, uint32_t off, uint32_t o, unsigned size, uint32_t val);

/* Register access of a channel (plan Z.1): the TDR/RDR halfword rules of the CSIO slave, then the mode rules of the block. */
static bool dw_mfs_read(unsigned ch, uint32_t o, unsigned size, uint32_t *v)
{
    DwMfs *m = &dw_mfs[ch];

    if (o == 0x08 && size <= 2) {
        bool empty;

        *v = csio_rdr_read(&m->csio, &empty);
        if (empty && !dw_mfs_rdr_logged[ch]) {
            dw_mfs_rdr_logged[ch] = true;
            error_printf("sony-a6700-darwin: mfs%u RDR read with an empty receive FIFO reads 0 [A] "
                         "(logged once)\n", ch);
        }
        dw_mfs_irq(ch);
        dw_mfs_idle_arm(ch);
        return true;
    }
    if (o < 0x0A && o + size > 0x08) {
        return false;                      /* TDR/RDR: byte or halfword only */
    }
    *v = 0;
    for (unsigned i = 0; i < size; i++) {
        *v |= (uint32_t)mfs_read_reg(&m->csio, o + i) << (8 * i);
    }
    return true;
}

static bool dw_mfs_write(unsigned ch, uint32_t o, unsigned size, uint32_t val)
{
    DwMfs *m = &dw_mfs[ch];
    static bool enable_logged;
    bool was_on = ch == 5 && mfs5_slave_on();

    if (o == 0x08 && size <= 2) {
        if (!csio_tdr_write(&m->csio, val)) {
            dw_refuse("mfs%u: transmit FIFO overflow", ch);
            return true;
        }
        dw_mfs_irq(ch);
        dw_mfs_kick(ch);
        return true;
    }
    if (o < 0x0A && o + size > 0x08) {
        return false;                      /* TDR/RDR: byte or halfword only */
    }
    for (unsigned i = 0; i < size; i++) {
        if (!mfs_write_reg(&m->csio, &m->x, o + i, val >> (8 * i))) {
            dw_refuse("mfs%u +0x%x: write 0x%x is not modelled (plan Z.1)", ch, o + i,
                      (unsigned)((val >> (8 * i)) & 0xFF));
            return true;
        }
    }
    if (was_on && !mfs5_slave_on()) {
        dw_sio_slave_off();
    }
    dw_mfs_irq(ch);
    dw_mfs_kick(ch);
    dw_mfs_idle_arm(ch);
    if (ch == 5 && !enable_logged && mfs5_slave_on()) {
        /* K.2 log: the power word at the first slave enable (the power gate of the owner decision) */
        uint32_t ps = dw_power_state();

        enable_logged = true;
        error_printf("sony-a6700-darwin: mfs5 CSIO slave armed #1 (SMR 0x%02x SCR 0x%02x), power "
                     "state 0x%08x = %u (icount %" PRId64 ")\n", m->csio.reg[0x00], m->csio.reg[0x01],
                     ps, ps, dw_icount());
    }
    return true;
}

/* the channel (0..7) of an MFS block, -1 for the other blocks */
static int dw_mfs_chan(const DwBlock *b)
{
    switch (b->kind) {
    case BK_MFS0: case BK_MFS3: case BK_MFS5: case BK_MFS:
        return (int)((b->base - 0x40038000u) >> 8);
    default:
        return -1;
    }
}

static int dw_mfs_access(int ch)
{
    return mfs_access((unsigned)ch, dw_mfs_fm3, dw_mfs3_i2c, dw_mfs2_wire);
}

/* read or write of an MFS block by its access class (R4): the core, the pre-Z.1 MFS3 model, or the stored guards */
static bool dw_mfs_block_read(const DwBlock *b, uint32_t off, uint32_t o, unsigned size, uint32_t *v)
{
    int ch = dw_mfs_chan(b);

    switch (dw_mfs_access(ch)) {
    case MFS_CORE:       return dw_mfs_read((unsigned)ch, o, size, v);
    case MFS_LEGACY_I2C: return mfs3_read(off, o, size, v);
    default:             *v = st_get(off, size); return true;
    }
}

static bool dw_mfs_block_write(DwBlock *b, uint32_t off, uint32_t o, unsigned size, uint32_t val)
{
    int ch = dw_mfs_chan(b);

    switch (dw_mfs_access(ch)) {
    case MFS_CORE:       return dw_mfs_write((unsigned)ch, o, size, val);
    case MFS_LEGACY_I2C: return mfs3_write(off, o, size, val);
    default:             return guard_write(b, off, o, size, val);
    }
}

/* ------------------------------------------------------------------ MFS3: I2C master (E6700011 K.1) */

/*
 * Options (file-scope state, layout-neutral; bool properties of the Darwin machine).
 * darwin-mfs3-i2c [model]: the MFS3 I2C master below; =off keeps the stored-only model (writes
 * stored, nothing completes).  darwin-i2c-0x6b [stand-in]: the slave at DW_I2C_SLAVE; =off makes
 * it NACK like an absent device.  Without the master the stand-in is inert (one log line; an
 * explicit =on refuses).
 */
static bool dw_i2c_0x6b = true;
static bool dw_i2c_0x6b_set;

/*
 * MFS3 0x40038300 [I FM3 MFS I2C public layout], each bit cross-checked against the Darwin I2C
 * driver (init 0xC0C2, start 0xBE92, completion callback 0xBEE4 (set at 0xC026 on the NACK path),
 * IRQ 18 -> 0xC626 -> callback [0x200027AC], timeout 0xACAC / 0xBE21).  Channel table 0x37DE8 [O]: base
 * 0x40038300, rate 400 kHz, IRQ 18, timeout 10000 ticks.
 *
 * Registers: SMR +0x00 (0xC0C2 writes 0x80, I2C mode); IBCR +0x01; IBSR +0x04; SSR +0x05; TDR/RDR
 * +0x08 (halfword writes 0xBED0, read 0xBF78); BGR +0x0C (rate = 40 MHz / (BGR + 1) [I]; 0xC0C2
 * computes BGR = (40 MHz + rate / 2) / rate - 1 [O]); ISBA +0x10 and ISMK +0x11 (slave function:
 * 0xC0EC and 0xC0F0 write 0 and 0xFF; stored, master only; 0xC670 clears ISMK bit 7 [O], not
 * modelled); FCR0 +0x14, FCR1 +0x15, FBYTE1 +0x18, FBYTE2 +0x19 (start 0xBEAE..0xBEC6: FCR0 0,
 * FCR1 0, FCR0 0x0C = flush, FBYTE1 0, FBYTE2 0, FCR0 3 [O]; 0xC040 tests FBYTE1 == 0 [O]).
 *
 * IBCR (+0x01), driver evidence per bit [O]:
 *   MSS 0x80: set with INTE by the start (0xBEDC orr 0x84); cleared by every stop write (0xBF98
 *     bic 0xA0, 0xC036 bic 0xE1, 0xC258 bic 0xC5; each one also sets 0x08).
 *   ACT 0x40: cleared by the start (0xBEA0 bic 0x50) and by every INT acknowledge (0xBF2A bic 0x41,
 *     0xBFD4 bic 0x41, 0xC0AE bic 0x41).  Set by the hardware at START [I]; the driver's ACT = 0
 *     writes are ignored, so ACT is not a driver-owned flag.
 *   ACKE 0x20: set at the start (0xBEA4 orr 0x20); cleared at the stop (0xBF98 bic 0xA0).
 *   WSEL 0x10: cleared at the start (0xBEA0 bic 0x50); stored only.
 *   INTE 0x04: set at the start (0x84); cleared by the completion callback (0xBF0C, 0xBF20 bic 0x0C)
 *     and by the stop write 0xC258.  An IRQ is raised only while INTE is set [I].
 *   0x08: set by every stop write, cleared by the completion callback [O]; its meaning is not
 *     decoded [U]: stored only.
 *   INT 0x01: read by the driver at 0xC006 (and r7, r5, #1); cleared by writing 0 (0xC0AE, 0xBF2A);
 *     set by the hardware after each byte and at STOP [I].
 * IBSR (+0x04):
 *   RACK 0x40, 1 = NACK: read at 0xC002, tested at 0xC016 (set -> result -4) [O]; set by the
 *     hardware after each byte [I].
 *   SPC 0x02: tested at 0xBF00 (completion) and cleared by writing 0 (0xBF04 bic #2) [O]; set by the
 *     hardware at STOP [I].
 *   BB 0x01: not read by the decoded driver code [U]; busy from START to STOP [I, public layout].
 *   0x80: tested at 0xBF62 (receive setup) [U]; not modelled.
 * SSR (+0x05): written 0 at the start (0xBE9A) [O]; bit 2 RDRF (0xBF5A, receive path) and bit 3
 *   error (0xBFBA, result -2) [O] are never set here: no receive path and no error source.
 * Result cell [0x200027A8 + ch * 4] [O]: -1 pending, 0 success (0xBF0C..0xBF1A, SPC seen), -4 NACK
 * (0xC01A), -2 SSR error (0xBFC4), -5 (0xBFB2).
 *
 * Cadence: the TX bytes are queued before the start (0xBECC loop).  START (MSS 0 -> 1 with a queued
 * byte) sets BB and ACT.  Each byte takes 9 bit times [I] (bit = (BGR + 1) / 40 MHz, virtual clock);
 * then INT = 1, IRQ 18 if INTE, with RACK = the slave's answer.  The driver's INT acknowledge (INT
 * written 0, MSS kept) starts the next queued byte [O 0xC0AE].  STOP (MSS 1 -> 0 with BB or ACT)
 * sets BB = 0, ACT = 0, SPC = 1 and INT = 1 [I]; the completion callback reads SPC as success.
 * Open driver question: the stop write 0xC258 clears INTE in the same write.  If the TX success path
 * uses it, the STOP INT raises no IRQ and the completion reaches the driver only through its timeout
 * (0xACAC / 0xBE21, 10000 ticks) [O for the write, U for the path].  The model follows the rule
 * "IRQ only with INTE" and raises nothing the driver did not enable.
 * Fail-closed: a START with no queued byte, an MSS 1 write on an active bus (no repeated START in
 * this model), a read address (R/W bit 1) and any slave other than 0x6B are logged and NACKed;
 * nothing is read back and no completion is invented.
 */
static struct {
    QEMUTimer *byte_timer;
    uint8_t txf[DW_I2C_FIFO];
    unsigned tx_n;
    uint8_t dev;                          /* slave that ACKed the address, 0 = none */
    bool addressed, nack_rest, reg_set;
    uint8_t reg;                          /* 0x6B register pointer */
    uint8_t regs6b[256];                  /* 0x6B stand-in: written registers [A] */
    bool addr_logged[128], rdr_logged;
    unsigned tx_logs, dev_logs;
} dw_i2c;

static void mfs3_irq(void)
{
    uint8_t ibcr = dw.io[0x38301];

    qemu_set_irq(dw.nvic[DW_IRQ_MFS3], (ibcr & 0x04) && (ibcr & 0x01));
}

/* One byte = 9 bit times [I]; one bit = (BGR + 1) / 40 MHz [I], BGR is the halfword at +0x0C. */
static void mfs3_byte_start(void)
{
    uint64_t bit_ns = (uint64_t)(st_get(0x3830C, 2) + 1) * 1000000000u / DW_SYSCLK_HZ;

    timer_mod(dw_i2c.byte_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + (int64_t)(9 * bit_ns));
}

static void mfs3_log_addr(uint8_t wire, const char *what)
{
    unsigned a7 = wire >> 1;

    if (dw_i2c.addr_logged[a7]) {
        return;
    }
    dw_i2c.addr_logged[a7] = true;
    error_printf("sony-a6700-darwin: mfs3 address 0x%02x (wire 0x%02x): %s (icount %" PRId64 ")\n",
                 a7, wire, what, dw_icount());
}

/*
 * The addressed slave's answer to one byte (true = ACK) [A].  The first byte of a transfer is the
 * address: 0x6B (stand-in on) ACKs it; a read (R/W bit 1) and every other address are NACKed.  Then
 * the 0x6B stand-in takes the first data byte as its register pointer and stores the rest with
 * auto-increment.  After a NACK the rest of the transfer is NACKed.
 */
static bool mfs3_slave_answer(uint8_t b)
{
    unsigned a7 = b >> 1;

    if (dw_i2c.nack_rest) {
        return false;
    }
    if (!dw_i2c.addressed) {
        dw_i2c.addressed = true;
        if (b & 1) {
            dw_i2c.nack_rest = true;
            mfs3_log_addr(b, "read transfer not served: NACK [A]");
            return false;
        }
        if (a7 == DW_I2C_SLAVE && dw_i2c_0x6b) {
            dw_i2c.dev = DW_I2C_SLAVE;
            dw_i2c.reg_set = false;
            mfs3_log_addr(b, "0x6B stand-in ACKs the address [A]");
            return true;
        }
        dw_i2c.nack_rest = true;
        mfs3_log_addr(b, "no device at this address: NACK [A]");
        return false;
    }
    if (!dw_i2c.reg_set) {
        dw_i2c.reg = b;
        dw_i2c.reg_set = true;
        return true;
    }
    dw_i2c.regs6b[dw_i2c.reg++] = b;
    if (dw_i2c.dev_logs++ < DW_LOG_MAX) {
        error_printf("sony-a6700-darwin: 0x6B stand-in: reg 0x%02x <- 0x%02x (icount %" PRId64
                     ") [A]\n", dw_i2c.reg - 1, b, dw_icount());
    }
    return true;
}

/* A byte has been shifted out: the slave answers, RACK holds the answer, INT is raised [I]. */
static void mfs3_byte_done(void *opaque)
{
    uint8_t b;
    bool ack;

    if (!(dw.io[0x38301] & 0x40) || !dw_i2c.tx_n) {
        return;
    }
    b = dw_i2c.txf[0];
    memmove(dw_i2c.txf, dw_i2c.txf + 1, --dw_i2c.tx_n);
    ack = mfs3_slave_answer(b);
    dw.io[0x38304] = (dw.io[0x38304] & ~0x40) | (ack ? 0 : 0x40);   /* RACK, 1 = NACK [O 0xC016] */
    dw.io[0x38301] |= 0x01;                                          /* INT [I] */
    mfs3_irq();
}

/* STOP (MSS 1 -> 0 with a transfer active): BB 0, ACT 0, SPC 1, INT 1 [I]; IRQ only with INTE. */
static void mfs3_stop(void)
{
    timer_del(dw_i2c.byte_timer);
    dw_i2c.addressed = false;
    dw_i2c.nack_rest = false;
    dw_i2c.reg_set = false;
    dw_i2c.dev = 0;
    dw.io[0x38301] &= ~0x40;
    dw.io[0x38304] = (dw.io[0x38304] & ~0x01) | 0x02;
    dw.io[0x38301] |= 0x01;
    mfs3_irq();
}

/* START (MSS 0 -> 1): BB 1, ACT 1 [I], then the queued address byte takes 9 bit times. */
static void mfs3_start(void)
{
    if (!dw_i2c.tx_n) {
        if (dw_i2c.tx_logs++ < DW_LOG_MAX) {
            error_printf("sony-a6700-darwin: mfs3 START with an empty TX FIFO: nothing sent "
                         "(fail-closed) (icount %" PRId64 ")\n", dw_icount());
        }
        return;
    }
    dw_i2c.addressed = false;
    dw_i2c.nack_rest = false;
    dw_i2c.reg_set = false;
    dw_i2c.dev = 0;
    dw.io[0x38304] |= 0x01;
    dw.io[0x38301] |= 0x40;
    mfs3_byte_start();
}

static void mfs3_ibcr_write(uint8_t b)
{
    uint8_t old = dw.io[0x38301];
    bool was_mss = old & 0x80, now_mss = b & 0x80;

    /* ACT and INT are hardware-owned: a write cannot set them, a 0 written clears INT [O 0xC0AE] */
    dw.io[0x38301] = (b & ~0x41) | (old & 0x40) | (old & b & 0x01);
    if (now_mss && !was_mss) {
        mfs3_start();
    } else if (!now_mss && was_mss && ((dw.io[0x38304] & 0x01) || (old & 0x40))) {
        mfs3_stop();
    } else if (now_mss && was_mss && (old & 0x40) && dw_i2c.tx_logs++ < DW_LOG_MAX) {
        error_printf("sony-a6700-darwin: mfs3 MSS written 1 on an active bus: no repeated START "
                     "is modelled, ignored [I] (icount %" PRId64 ")\n", dw_icount());
    } else if ((old & 0x01) && !(b & 0x01) && (dw.io[0x38301] & 0x40) && now_mss &&
               !dw_i2c.nack_rest && dw_i2c.tx_n) {
        mfs3_byte_start();              /* INT acknowledged: the next queued byte goes out [O 0xC0AE] */
    }
    mfs3_irq();
}

/* IBSR: SPC is cleared by writing 0 [O 0xBF04]; RACK and BB are hardware-owned [I]. */
static void mfs3_ibsr_write(uint8_t b)
{
    uint8_t old = dw.io[0x38304];

    dw.io[0x38304] = (old & ~0x02) | (old & b & 0x02);
}

static bool mfs3_write(uint32_t off, uint32_t o, unsigned size, uint32_t val)
{
    if (o == 0x08 && size <= 2) {        /* TDR: queue one byte for the transmitter */
        if (dw_i2c.tx_n >= DW_I2C_FIFO) {
            dw_refuse("mfs3: transmit FIFO overflow");
            return true;
        }
        dw_i2c.txf[dw_i2c.tx_n++] = val;
        return true;
    }
    if (o < 0x0A && o + size > 0x08) {
        return false;                    /* TDR: byte or halfword only */
    }
    for (unsigned i = 0; i < size; i++) {
        unsigned r = o + i;
        uint8_t b = val >> (8 * i);

        if (r == 0x01) {
            mfs3_ibcr_write(b);
            continue;
        }
        if (r == 0x04) {
            mfs3_ibsr_write(b);
            continue;
        }
        if (r == 0x14 && (b & 0x0C)) {   /* FCL flushes the transmit FIFO [I] */
            dw_i2c.tx_n = 0;
            b &= ~0x0C;
        }
        dw.io[off + i] = b;
    }
    return true;
}

static bool mfs3_read(uint32_t off, uint32_t o, unsigned size, uint32_t *v)
{
    if (o == 0x08 && size <= 2) {        /* RDR: no receive path (read transfers are NACKed) [A] */
        *v = 0;
        if (!dw_i2c.rdr_logged) {
            dw_i2c.rdr_logged = true;
            error_printf("sony-a6700-darwin: mfs3 RDR read: no receive data is modelled, reads 0 "
                         "[A] (logged once)\n");
        }
        return true;
    }
    if (o < 0x0A && o + size > 0x08) {
        return false;
    }
    *v = st_get(off, size);
    return true;
}

/* ------------------------------------------------------------------ stored blocks with guards */

/*
 * MFS0 0x40038000 (UART, [O harness] SMR 1, SCR 3/0x13, BGR 0x56): stored; transmit data and an
 * interrupt-driven transmitter are not modelled (REFUSE).  MFS3 0x40038300 with darwin-mfs3-i2c=off
 * (the K.1 master is in the MFS3 section above): stored, no bus: the transfer never completes and
 * the firmware's own timeout path runs [A, O harness]; logged once.  DMAC 0x40060000: stored, a
 * channel enable (DMACA bit 31) is a REFUSE.  LVD / deep standby 0x40035000: stored, the deep
 * standby controls (+0x800..+0x813) are logged (the power-off path [O harness]).
 */
static bool guard_write(DwBlock *b, uint32_t off, uint32_t o, unsigned size, uint32_t val)
{
    static bool i2c_logged;

    switch (b->kind) {
    case BK_MFS0:
        if (o <= 0x01 && o + size > 0x01 && ((val >> (8 * (1 - o))) & 0x08)) {
            dw_refuse("mfs0: SCR TIE (interrupt-driven UART transmit) is not modelled");
            return true;
        }
        if (o < 0x0A && o + size > 0x08) {
            dw_refuse("mfs0: UART transmit data 0x%x is not modelled", val);
            return true;
        }
        break;
    case BK_MFS3:
        if (!i2c_logged && o <= 0x01 && o + size > 0x01) {
            i2c_logged = true;
            error_printf("sony-a6700-darwin: mfs3 I2C control write 0x%x: no I2C bus is modelled; "
                         "the transfer never completes [A] (logged once)\n", val);
        }
        break;
    case BK_LVD:
        if (o >= 0x800 && o < 0x814) {
            error_printf("sony-a6700-darwin: deep-standby control +0x%x <- 0x%x (icount %" PRId64
                         ")\n", o, val, dw_icount());
        }
        break;
    }
    st_put(off, size, val);
    return true;
}

/* ------------------------------------------------------------------ AP link (slave side) */

static void dw_link_send(unsigned who, uint8_t type, const uint8_t *body, uint32_t len)
{
    uint8_t frame[DW_LINK_HDR + DW_LINK_MAX_PAYLOAD];

    if (!dw_lk[who].linked) {
        dw_refuse("link: reply type 0x%02x without a connected %s", type, dw_master[who]);
        return;
    }
    frame[0] = DW_LINK_MAGIC;
    frame[1] = type;
    stw_le_p(frame + 2, len);
    memcpy(frame + DW_LINK_HDR, body, len);
    if (qemu_chr_fe_write_all(&dw_lk[who].chr, frame, DW_LINK_HDR + len) != (int)(DW_LINK_HDR + len)) {
        dw_refuse("link: write of a type 0x%02x frame failed", type);
    }
}

static void dw_link_frame(unsigned who, uint8_t type, const uint8_t *p, uint32_t len)
{
    DwLink *l = &dw_lk[who];

    if (type == DW_LINK_HELLO) {
        uint8_t b[4] = { dw_link_version(), DW_ROLE_DARWIN, 0, 0 };

        if (len != 4 || p[0] != dw_link_version() || p[1] != DW_ROLE_AP) {
            dw_refuse("link: HELLO version/role from the %s side (this side speaks version %u)",
                      dw_master[who], dw_link_version());
            return;
        }
        dw_link_send(who, DW_LINK_HELLO, b, sizeof(b));
        l->hello_ok = true;
        error_printf("sony-a6700-darwin: %s link open (peer role %u, version %u)\n", dw_master[who], p[1], p[0]);
        if (who) {
            dw_line_send(DW_LINE_P09, dw_line_level);   /* plan AV: the levels after the connect */
            dw_line_send(DW_LINE_P24, dw_p24_level);
            dw_line_send(DW_LINE_P1A, dw_p1a_level);
        }
        return;
    }
    if (type == DW_LINK_XFER && dw_sio_bapply) {
        uint32_t hdr = 4 + DW_LINK_STAMP;

        if (!l->hello_ok || len < hdr + 1 || len - hdr > DW_LINK_MAX_DATA) {
            dw_refuse("link: stamped XFER out of protocol (hello %d, length %u)", l->hello_ok, len);
            return;
        }
        a6700_sio_count_frame(false);
        dw_sio_receive(who, ldl_le_p(p), (int64_t)ldq_le_p(p + 4), ldl_le_p(p + 12), p + hdr, len - hdr);
        return;
    }
    if (type == DW_LINK_XFER && !who) {
        if (!l->hello_ok || len < 5 || len - 4 > DW_LINK_MAX_DATA) {
            dw_refuse("link: XFER out of protocol (hello %d, length %u)", l->hello_ok, len);
            return;
        }
        a6700_sio_count_frame(false);
        dw_serve_xfer(ldl_le_p(p), p + 4, len - 4);
        return;
    }
    if (type == DW_LINK_LINE && !who) {
        if (!l->hello_ok || len != DW_LINE_LEN || p[0] != DW_LINE_XPWR_OFF || p[1] > 1) {
            dw_refuse("link: LINE from the AP out of protocol (hello %d, length %u)", l->hello_ok, len);
            return;
        }
        /* no reply follows a LINE: count it as received and as answered, so that dw.tx == dw.rx still holds */
        a6700_sio_count_frame(false);
        a6700_sio_count_frame(true);
        dw_poff_receive(p[1], (int64_t)ldq_le_p(p + 2));
        return;
    }
    if (type == DW_LINK_LINE) {
        if (!l->hello_ok || len != DW_LINE_LEN || (p[0] != DW_LINE_CAP_REQ && p[0] != DW_LINE_EXP_READY) || p[1] > 1) {
            dw_refuse("link: LINE from the CP out of protocol (hello %d, length %u)", l->hello_ok, len);
            return;
        }
        a6700_sio_count_frame(false);
        a6700_sio_count_frame(true);    /* as above */
        dw_cp_line_receive(p[0], p[1], (int64_t)ldq_le_p(p + 2));
        return;
    }
    if (type == DW_LINK_ERROR) {
        dw_refuse("link: %s side reported: %.*s", dw_master[who], (int)len, (const char *)p);
        return;
    }
    dw_refuse("link: unknown frame type 0x%02x from the %s side", type, dw_master[who]);
}

static int dw_link_can_read(void *opaque)
{
    DwLink *l = opaque;

    return dw.refused ? 0 : (int)(sizeof(l->rbuf) - l->rlen);
}

static void dw_link_read(void *opaque, const uint8_t *buf, int size)
{
    DwLink *l = opaque;
    unsigned who = l - dw_lk;

    memcpy(l->rbuf + l->rlen, buf, size);
    l->rlen += size;
    while (l->rlen >= DW_LINK_HDR && !dw.refused) {
        uint32_t len = lduw_le_p(l->rbuf + 2), total = DW_LINK_HDR + len;

        if (l->rbuf[0] != DW_LINK_MAGIC || len > DW_LINK_MAX_PAYLOAD) {
            dw_refuse("link: bad frame magic 0x%02x or length %u", l->rbuf[0], len);
            return;
        }
        if (l->rlen < total) {
            return;
        }
        dw_link_frame(who, l->rbuf[1], l->rbuf + DW_LINK_HDR, len);
        memmove(l->rbuf, l->rbuf + total, l->rlen - total);
        l->rlen -= total;
    }
}

static void dw_link_event(void *opaque, QEMUChrEvent event)
{
    DwLink *l = opaque;
    const char *who = dw_master[l - dw_lk];

    if (event == CHR_EVENT_OPENED) {
        l->linked = true;
        error_printf("sony-a6700-darwin: %s connected\n", who);
    } else if (event == CHR_EVENT_CLOSED) {
        l->linked = false;
        l->hello_ok = false;
        l->rlen = 0;
        error_printf("sony-a6700-darwin: %s disconnected after %" PRIu64 " XFERs\n", who, dw.xfers);
    }
}

/* ------------------------------------------------------------------ dispatch */

/*
 * EPFR07 (GPIO +0x61C) bit 30 [U]: the firmware sets it at every MFS2 open (0x1B58C, bit-band 0x4266C3F8). The public
 * layout reserves bits 31:28 [MP p.543 (PDF 545)], so the bit is stored and logged once.
 */
static void dw_epfr07_check(void)
{
    static bool logged;

    if (!logged && (st_get(0x3361C, 4) & (1u << 30))) {
        logged = true;
        error_printf("sony-a6700-darwin: EPFR07 bit 30 set (reserved in the public layout [U]): stored "
                     "(icount %" PRId64 ")\n", dw_icount());
    }
}

static DwBlock *dw_find(uint32_t off)
{
    for (size_t i = 0; i < ARRAY_SIZE(dw_blocks); i++) {
        DwBlock *b = &dw_blocks[i];

        if (off + DW_IO_BASE >= b->base && off + DW_IO_BASE < b->base + b->size) {
            if (dw_mfs_chan(b) >= 0 && dw_mfs_access(dw_mfs_chan(b)) == MFS_REFUSE) {
                continue;                       /* not modelled (R4): refused as an unmodelled address */
            }
            if (!b->seen) {
                b->seen = true;
                error_printf("sony-a6700-darwin: first access to %s 0x%08x (icount %" PRId64 ")\n",
                             b->name, off + DW_IO_BASE, dw_icount());
            }
            return b;
        }
    }
    return NULL;
}

/* test-block-begin: darwin-rtc */
/*
 * RTC 0x4003B000 (FM3 real-time clock) as a set, running clock on the backup supply (plan bu-state).
 * Firmware decode [O darwin_core.bin, bit-band alias 0x42760000 = byte 0x4003B000]:
 *  - "Clock valid" is one bit: 0xC800 (the time read, called by the CP frame builder 0x7BC8 and the status builder 0x4C90)
 *    reads WTCR1 bit 2 (alias +8, RUN).  RUN clear: buffer type 1 and no time; RUN set: CREAD (WTCR2 bit 0, alias +0x80)
 *    latches the time, 0xC9FA reads WTSR..WTYR as BCD (+0xC sec, +0xD min, +0xE hour, +0xF day, +0x11 month, +0x12 year of
 *    2000) and the buffer type is 2.  No oscillator-stop bit, no backup flag and no stored setting enters this decision;
 *    byte [0x20000015] only chooses whether 0xC8BA also loads WTBR/WTCLKS-side settings when it starts the clock.
 *  - Type 1 is made by the AP command with SRST (0xC7E4: WTCR1 bit 3 written 1, polled until bit 3 and bit 2 are clear);
 *    type 2 by the AP command that sets the time and starts it (0xC8BA: time bytes, WTCLKS = 0, WTCLKM == 2 poll, ST = bit 0
 *    written 1, RUN polled until set; with RUN already set it writes the time under WTCR1 bit 5 and waits for bit 6 clear).
 * Model [I FM3 RTC, A]: ST (bit 0) starts and stops the count and RUN (bit 2) follows it; SRST stops it (both clear);
 * bit 6 never reads set; CREAD self-clears and latches the running time into the time bytes; a write of the time bytes
 * under bit 5 re-bases the count when bit 5 is cleared again.  The power-on state is the backup supply keeping the clock
 * running: ST and RUN set, time = DW_RTC_DEFAULT (2026-12-13 12:00:00, the date of the camera RAM dump [A, fixed so that
 * runs stay deterministic]), advancing with the guest's virtual clock.  No interrupt, no alarm.
 */
#define DW_RTC_SIZE     0x40
#define DW_RTC_DEFAULT_Y 2026
#define DW_RTC_DEFAULT_M 12
#define DW_RTC_DEFAULT_D 13
#define DW_RTC_DEFAULT_H 12

typedef struct DwRtc {
    uint8_t reg[DW_RTC_SIZE];
    int64_t base_sec;                   /* seconds since 2000-01-01 00:00:00 at base_ns */
    int64_t base_ns;
} DwRtc;

static int64_t dw_rtc_days(int y, int m, int d)      /* days since 2000-01-01 (proleptic Gregorian) */
{
    int64_t era;
    unsigned yoe, doy, doe;

    y -= m <= 2;
    era = (y >= 0 ? y : y - 399) / 400;
    yoe = (unsigned)(y - era * 400);
    doy = (153u * (unsigned)(m > 2 ? m - 3 : m + 9) + 2) / 5 + (unsigned)d - 1;
    doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + (int64_t)doe - 719468 - 10957;
}

static void dw_rtc_civil(int64_t days, int *y, int *m, int *d)
{
    int64_t z = days + 10957 + 719468, era = (z >= 0 ? z : z - 146096) / 146097;
    unsigned doe = (unsigned)(z - era * 146097);
    unsigned yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    unsigned doy = doe - (365 * yoe + yoe / 4 - yoe / 100), mp = (5 * doy + 2) / 153;

    *d = (int)(doy - (153 * mp + 2) / 5 + 1);
    *m = (int)(mp < 10 ? mp + 3 : mp - 9);
    *y = (int)(yoe + era * 400) + (*m <= 2);
}

static uint8_t dw_rtc_bcd(unsigned v)
{
    return (uint8_t)(((v / 10) << 4) | (v % 10));
}

static unsigned dw_rtc_unbcd(uint8_t b)
{
    return (b >> 4) * 10u + (b & 0xF);
}

/* the running time as BCD in WTSR..WTYR (the CREAD latch) */
static void dw_rtc_latch(DwRtc *r, int64_t now_ns)
{
    int64_t s = r->base_sec + (now_ns > r->base_ns ? (now_ns - r->base_ns) / 1000000000LL : 0);
    int64_t days = s / 86400;
    unsigned rem = (unsigned)(s % 86400);
    int y, m, d;

    dw_rtc_civil(days, &y, &m, &d);
    r->reg[0xC] = dw_rtc_bcd(rem % 60);
    r->reg[0xD] = dw_rtc_bcd(rem / 60 % 60);
    r->reg[0xE] = dw_rtc_bcd(rem / 3600);
    r->reg[0xF] = dw_rtc_bcd((unsigned)d);
    r->reg[0x10] = (uint8_t)((days % 7 + 7 + 6) % 7);       /* 2000-01-01 was a Saturday; 0 = Sunday [A] */
    r->reg[0x11] = dw_rtc_bcd((unsigned)m);
    r->reg[0x12] = dw_rtc_bcd((unsigned)(y - 2000) % 100);
}

/* take the count from the time bytes (a start, or the end of a write under bit 5) */
static void dw_rtc_rebase(DwRtc *r, int64_t now_ns)
{
    r->base_sec = dw_rtc_days(2000 + (int)dw_rtc_unbcd(r->reg[0x12]), (int)dw_rtc_unbcd(r->reg[0x11]),
                              (int)dw_rtc_unbcd(r->reg[0xF])) * 86400 + dw_rtc_unbcd(r->reg[0xE]) * 3600 +
                  dw_rtc_unbcd(r->reg[0xD]) * 60 + dw_rtc_unbcd(r->reg[0xC]);
    r->base_ns = now_ns;
}

static void dw_rtc_reset(DwRtc *r, int64_t now_ns)
{
    memset(r->reg, 0, sizeof(r->reg));
    r->reg[0] = 0x05;                                       /* ST and RUN: the backup supply keeps the clock running */
    r->reg[0x21] = 2;                                       /* WTCLKM follows WTCLKS = 0 */
    r->base_sec = dw_rtc_days(DW_RTC_DEFAULT_Y, DW_RTC_DEFAULT_M, DW_RTC_DEFAULT_D) * 86400 + DW_RTC_DEFAULT_H * 3600;
    r->base_ns = now_ns;
    dw_rtc_latch(r, now_ns);
}

static void dw_rtc_write_byte(DwRtc *r, unsigned i, uint8_t v, int64_t now_ns)
{
    switch (i) {
    case 0: {
        uint8_t old = r->reg[0];

        if (v & 0x08) {                                     /* SRST: stop and reset the count */
            r->reg[0] = v & ~0x4D;
            break;
        }
        v &= ~0x44;                                         /* RUN is set below; bit 6 reads 0 */
        if ((v & 1) && !(old & 4)) {
            dw_rtc_rebase(r, now_ns);                       /* start from the time bytes */
        }
        if ((old & 0x20) && !(v & 0x20) && (old & 4)) {
            dw_rtc_rebase(r, now_ns);                       /* end of a time write while running */
        }
        r->reg[0] = v | ((v & 1) ? 4 : 0);
        break;
    }
    case 4:
        r->reg[4] = v & ~1;                                 /* CREAD self-clears */
        if ((v & 1) && (r->reg[0] & 4)) {
            dw_rtc_latch(r, now_ns);
        }
        break;
    case 0x20:
        r->reg[0x20] = v;
        if (!v) {
            r->reg[0x21] = 2;
        }
        break;
    case 0x21:
        break;                                              /* WTCLKM is read-only */
    default:
        r->reg[i] = v;
        break;
    }
}

static void dw_rtc_write(DwRtc *r, unsigned o, unsigned size, uint32_t val, int64_t now_ns)
{
    for (unsigned k = 0; k < size && o + k < DW_RTC_SIZE; k++) {
        dw_rtc_write_byte(r, o + k, (uint8_t)(val >> (8 * k)), now_ns);
    }
}

static uint32_t dw_rtc_read(const DwRtc *r, unsigned o, unsigned size)
{
    uint32_t v = 0;

    for (unsigned k = 0; k < size && o + k < DW_RTC_SIZE; k++) {
        v |= (uint32_t)r->reg[o + k] << (8 * k);
    }
    return v;
}
/* test-block-end: darwin-rtc */

static DwRtc dw_rtc;                                        /* file scope: layout-neutral (E9771) */

static void rtc_write(uint32_t off, uint32_t o, unsigned size, uint32_t val)
{
    if (o + size <= DW_RTC_SIZE) {
        dw_rtc_write(&dw_rtc, o, size, val, dw_clock_ns());
    } else {
        st_put(off, size, val);                             /* beyond the register set: plain storage as before */
    }
}

static uint64_t dw_io_read(void *opaque, hwaddr addr, unsigned size)
{
    uint32_t off = addr, v = 0;
    DwBlock *b = dw.refused ? NULL : dw_find(off);
    uint32_t o;
    bool ok = true;

    if (dw.refused) {
        return 0;
    }
    if (!b) {
        dw_refuse("read of unmodelled 0x%08x size %u", off + DW_IO_BASE, size);
        return 0;
    }
    o = off + DW_IO_BASE - b->base;
    switch (b->kind) {
    case BK_RAZ:    v = b->base == 0x4002F000 && !o && dw_mcu_rev_on ? DW_MCU_REV_CODE : 0; break;
    case BK_CRG:    v = crg_read(off, o, size); break;
    case BK_IRQMON: ok = irqmon_read(off, o, size, &v); break;
    case BK_EXTI:   ok = exti_read(off, o, size, &v); break;
    case BK_BT:     ok = dw_bt_read(off, o, size, &v); break;
    case BK_OCU:    ok = dw_ocu_read(off, o, size, &v); break;
    case BK_GPIO:   ok = gpio_read(off, o, size, &v); break;
    case BK_ADC:    ok = adc_read(off, o, size, &v); break;
    case BK_CRC:    ok = crc_read(off, o, size, &v); break;
    case BK_MFS0:
    case BK_MFS:
    case BK_MFS3:
    case BK_MFS5:   ok = dw_mfs_block_read(b, off, o, size, &v); break;
    case BK_DMAC:   ok = dw_dmac_read(off, o, size, &v); break;
    case BK_RTC:    v = (o + size <= DW_RTC_SIZE) ? dw_rtc_read(&dw_rtc, o, size) : st_get(off, size); break;
    default:        v = st_get(off, size); break;
    }
    if (!ok) {
        dw_refuse("%s: read of +0x%x size %u is not modelled", b->name, o, size);
        return 0;
    }
    return v;
}

static void dw_io_write(void *opaque, hwaddr addr, uint64_t val64, unsigned size)
{
    uint32_t off = addr, val = val64;
    DwBlock *b = dw.refused ? NULL : dw_find(off);
    uint32_t o;
    bool ok = true;

    if (dw.refused) {
        return;
    }
    if (!b) {
        dw_refuse("write 0x%x to unmodelled 0x%08x size %u", val, off + DW_IO_BASE, size);
        return;
    }
    o = off + DW_IO_BASE - b->base;
    switch (b->kind) {
    case BK_RAZ:    ok = false; break;
    case BK_CRG:    ok = !(o < 8 && o + size > 4); if (ok) { st_put(off, size, val); } break;
    case BK_IRQMON: ok = irqmon_write(off, o, size, val); break;
    case BK_EXTI:   ok = exti_write(off, o, size, val); break;
    case BK_BT:     ok = dw_bt_write(off, o, size, val); break;
    case BK_OCU:    ok = dw_ocu_write(off, o, size, val); break;
    case BK_GPIO:   ok = !(o < 0x340 && o + size > 0x300); if (ok) { st_put(off, size, val); }
                    if (ok && ((o & ~0x60C) < 4)) {
                        dw_line_update();       /* plan AV: PFR, DDR or PDOR of port 0 or 2 */
                    }
                    if (ok && ((o >= 0x18 && o < 0x1C) || (o >= 0x218 && o < 0x21C) || (o >= 0x418 && o < 0x41C))) {
                        dw_supply_update();     /* PFR6, DDR6 or PDOR6 */
                        dw_shutter_update();
                    }
                    if (ok && ((o >= 0x10 && o < 0x14) || (o >= 0x210 && o < 0x214) || (o >= 0x410 && o < 0x414))) {
                        dw_curtain_update();    /* PFR4, DDR4 or PDOR4 */
                        dw_cam_update();
                    }
                    if (ok && o + size > 0x61C && o < 0x620) {
                        dw_epfr07_check();      /* plan Z.3: EPFR07 bit 30 is stored and logged once [U] */
                    }
                    if (ok && dw_exti_fm3 && ((o >= 0x618 && o < 0x61C) || (o >= 0x63C && o < 0x640))) {
                        /* EPFR06 / EPFR15: the EINTnS routing of the EXTI channels (plan X.2) */
                        dw.exti.eintns[0] = st_get(0x33618, 4);
                        dw.exti.eintns[1] = st_get(0x3363C, 4);
                        exti_routing_changed(&dw.exti);
                        dw_exti_update();
                    }
                    break;
    case BK_ADC:    ok = adc_write(off, o, size, val); break;
    case BK_CRC:    ok = crc_write(off, o, size, val); break;
    case BK_MFS0:
    case BK_MFS:
    case BK_MFS3:
    case BK_MFS5:   ok = dw_mfs_block_write(b, off, o, size, val); break;
    case BK_DMAC:   ok = dw_dmac_write(off, o, size, val); break;
    case BK_LVD:    ok = guard_write(b, off, o, size, val); break;
    case BK_RTC:    rtc_write(off, o, size, val); break;
    default:        st_put(off, size, val); break;
    }
    if (!ok) {
        dw_refuse("%s: write 0x%x to +0x%x size %u is not modelled", b->name, val, o, size);
    }
}

static const MemoryRegionOps dw_io_ops = {
    .read = dw_io_read,
    .write = dw_io_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

/* Everything outside flash, SRAM, the I/O window and the PPB. */
static uint64_t dw_bg_read(void *opaque, hwaddr addr, unsigned size)
{
    dw_refuse("read of unmapped 0x%08" HWADDR_PRIx " size %u", addr, size);
    return 0;
}

static void dw_bg_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    dw_refuse("write 0x%" PRIx64 " to unmapped 0x%08" HWADDR_PRIx " size %u", val, addr, size);
}

static const MemoryRegionOps dw_bg_ops = {
    .read = dw_bg_read,
    .write = dw_bg_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8 },
};

/*
 * A store to flash while the flash interface is in read mode does not change it [I FM3]; the
 * firmware does this itself: 0x6A78 / 0x6A80 call the NVIC enable helper 0x7470 with -2 (PendSV)
 * and -5 (SVCall), whose address arithmetic wraps to 0x0000E0FC (values 0x40000000, 0x08000000)
 * [O].  The firmware also stores below the image, 0x0..0x41FF: 0x24A64 cancels the two timers at 0x20003D30, which
 * only 0x24A08 / 0x24A20 initialise (another path); the list unlink 0xB3C4 of the zeroed node stores 0 to 0x0 and 0x4;
 * the MFS5 RX-only segments store to a NULL pointer [O].  Such stores are logged and dropped.  With the flash interface in programming mode
 * (FASZR 0x40000000 = 1, 16-bit [I FM3]) a store is a REFUSE: flash programming is not modelled.
 */
static void dw_flash_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    static unsigned logged;

    if ((dw.io[0x00000] & 3) == 1) {
        dw_refuse("flash write 0x%" PRIx64 " to 0x%08" HWADDR_PRIx " in programming mode "
                  "(not modelled)", val, addr + DW_FLASH_BASE);
        return;
    }
    if (logged++ < DW_LOG_MAX) {
        error_printf("sony-a6700-darwin: store 0x%" PRIx64 " to flash 0x%08" HWADDR_PRIx
                     " in read mode dropped [I] (icount %" PRId64 ")\n", val,
                     addr + DW_FLASH_BASE, dw_icount());
    }
}

static MemoryRegion dw_flash_mr;

static uint64_t dw_flash_read(void *opaque, hwaddr addr, unsigned size)
{
    return ldn_le_p((uint8_t *)memory_region_get_ram_ptr(&dw_flash_mr) + addr, size);
}

static const MemoryRegionOps dw_flash_ops = {
    .read = dw_flash_read,
    .write = dw_flash_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

/*
 * The boot block 0x0..0x41FF is part of darwin.flash (erased, 0xFF [A]); the firmware reads it too: the MFS5 TX-only
 * segments have a NULL RX pointer and the RX-only ones a NULL TX pointer, so the DMAC channel 0 reads from address 0 [O,
 * ay-link].  A read goes through this window to leave one visible line; the content is the flash's.
 */
static MemoryRegion dw_boot_mr;

static uint64_t dw_boot_read(void *opaque, hwaddr addr, unsigned size)
{
    static bool logged;

    if (!logged) {
        logged = true;
        error_printf("sony-a6700-darwin: read of boot flash 0x%08" HWADDR_PRIx " size %u, content not in the image, "
                     "0xFF [A] (icount %" PRId64 ")\n", addr, size, dw_icount());
    }
    return ldn_le_p((uint8_t *)memory_region_get_ram_ptr(&dw_flash_mr) + addr, size);
}

static const MemoryRegionOps dw_boot_ops = {
    .read = dw_boot_read,
    .write = dw_flash_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

/* ------------------------------------------------------------------ machine */

static MemoryRegion dw_bg_mr, dw_sram_mr, dw_io_mr;

/*
 * Board inputs (plan T.1; board-power-on=on is the default). The physical inputs of the Darwin
 * power IC at the last real boot: the pin levels are backup-derived [O] (backup 0x510014 of the
 * real camera gives reply +0x18 = 0x4A09); the meaning of P2A (power switch, ON = 0), P63 (AC
 * adapter, 0 = present) and P0D (power-source wait enable) is [I], the other pins are [U].
 * ADC: unit 0 ch 0 = battery, ch 1 = AC adapter voltage [O]; the 12-bit values are [A] until a real
 * value exists (0xB00 battery = owner assumption 2026-12-15). Unit 1 ch 4 is the power-switch ladder
 * (E6700011); its USB/charger meaning is [I].
 */
static bool dw_board_power_on = true;

static const struct DwBoardPin {
    uint8_t port, pin, level;
    const char *label;
} dw_board_pins[] = {
    { 0x2, 0xA, 0, "P2A power switch, ON = 0 [I]" },
    { 0x2, 0xB, 1, "P2B [U]" },
    { 0x3, 0x0, 1, "P30 [U]" },
    { 0x3, 0x3, 0, "P33 [U]" },
    { 0x3, 0x2, 1, "P32 [U]" },
    { 0x3, 0xF, 1, "P3F [U]" },
    /*
     * Media slot presence, low = card present [I]: P3D = RM1 (Memory Stick), P3E = RM2 (SD, mmca), P62 = RM3 (mmcb).
     * The CP-to-AP frame byte +2 bits 4/5/6 are these pins inverted (builder 0xD660); the CP firmware turns bit 5 into
     * rm2 port_state 1 in its front-media notice, which the AP reads as "card in the SD slot" [O]. The slot is empty by
     * default (1); the launcher sets darwin-pins=P3E:0 together with the card image it attaches to the AP. The real
     * capture (a card inserted) has P3E low. Door switch: no pin identified [U].
     */
    { 0x3, 0xD, 1, "P3D RM1 present = 0 [I]" },
    { 0x3, 0xE, 1, "P3E RM2 (SD) present = 0 [I]; empty slot by default, darwin-pins=P3E:0 = card present" },
    { 0x6, 0x2, 1, "P62 RM3 present = 0 [I]" },
    { 0x0, 0xD, 1, "P0D start-up level; falls to 0 after DW_P0D_FALL_NS (see dw_p0d_fire)" },
    { 0x6, 0x3, 1, "P63 AC adapter, 1 = none [I]" },
    { 0x5, 0x9, 1, "P59 [U]" },
    { 0x5, 0xD, 0, "P5D [U]" },
    { 0x5, 0xB, 1, "P5B AP XPWR_OFF, high [I]" },
    { 0x2, 0x9, 0, "P29 idles low [I: H-level interrupt re-armed at the end of its own handler, so the line idles low]; low takes the MFS4 entry-5 path at 0xA2E0" },
    /*
     * Mechanism position sensors read by the start-up check 0x2838A (and again by 0x21934, error 0x21, via 0x2843C): the
     * table at 0x392F4 names P25 (0x114, sensor 0, active level 1) and P26 (0x118, sensor 1, active level 0) [O]; the
     * check reports 0x10 for P25 = 1, 0x11 for P26 = 0 and 0x12 for P60 = 0, so the levels it accepts are (0, 1, 1).
     * Nothing in the real camera's data shows these three lines (the real RAM holds only the result: no error latched,
     * TLV 3 data[2] = 0), so all three are [A], chosen as the levels the check treats as normal; P25 = 1 was the
     * pull-up default and raised error 0x10 (CP 0x87 -> the "Kamerafehler" dialog).
     */
    { 0x2, 0x5, 0, "P25 position sensor 0, inactive = 0 [A: the level 0x2838A accepts; real level not in the evidence]" },
    { 0x2, 0x6, 1, "P26 position sensor 1, inactive = 1 [A: the level 0x2838A accepts; same as the pull-up default]" },
    { 0x6, 0x0, 1, "P60 mechanism line read as input by 0x2838A, accepted = 1 [A: same as the pull-up default]" },
    /* 0x13AD4 (TLV 3 data[3] bit 0, battery/pack state 0xD758) reads pin code 0x1A8 = port 3, pin A (the P6A of
     * cc-mecherr is a mislabel: 0x80 * port + 4 * pin); the real CP RAM holds data[3] = 3, so bit 0 = 1 and the pin
     * reads 1 [I: the result is pin AND a state test]; ours read 0 (data[3] = 2). */
    { 0x3, 0xA, 1, "P3A (pin code 0x1A8) pack/battery state input, 1 [I from the real TLV 3 data[3] bit 0]" },
};

static const struct DwBoardAdc {
    uint8_t unit, ch;
    uint16_t val;
    const char *label;
} dw_board_adc[] = {
    { 0, 0, 0xB00, "battery [A]" },
    { 0, 1, 0x000, "AC adapter voltage, none [A]" },
    { 0, 2, 0x800, "unit 0 ch 2 [A, E6700011]" },
    { 0, 3, 0x800, "unit 0 ch 3 [A, E6700011]" },
    { 1, 4, 0xE00, "power-switch ladder [A, E6700011]" },
    /* plan AS R3, 12-bit values (the firmware uses >>2); which side is normal is [U] unless noted */
    /* the real frame (CP RAM dump 2026-12-13) holds the 10-bit value 535 = 12-bit 0x85C..0x85F, class 0 of 714/815/879/906
     * (0x257DC) [O]; what the channel measures is [U]: 0x153F0 averages 8 reads gated by feature 8 and ranks them in 5 bands */
    { 0, 7, 0x85C, "unit 0 ch 7: 10-bit 535, class 0 [O real frame]; quantity [U]" },
    { 0, 6, 0x600, "unit 0 ch 6: 10-bit 384, mean below the alarm ~481 (0x268FE) [A]" },
    { 1, 8, 0x400, "unit 1 ch 8: blade sensor at rest, 10-bit 256, below 476 and <= 521 (darwin-shutter) [O code, A value]" },
    { 1, 5, 0x800, "unit 1 ch 5: 10-bit 512, inert while feature 9 is off [A]" },
};

/*
 * P0D (port 0 pin 13, EXTI channel 31 [O X1], an input never written by Darwin [O]).  Readers [O]: the power-source wait 0x941A
 * (runs only while P0D = 1; logs "PWR BATT" / "PWR ACV" / "USB PWR"), the start-condition check 0x13A52 (P0D = 1 is one of
 * four conjunct conditions), the getter 0x13736, the edge re-arm 0x1CC2E, and the CP frame +0x62 bit 3 (builder 0x7CC2).
 * The real camera reads 1 during the loader phase (backup-derived AP reply 0x4A09 has bit 11 set, 20 replies up to icount
 * 474k) and 0 at run time (real frame +0x62 bit 3 = 0, first frame builder read at about 1.77 s guest) [O].  What drives the
 * pin is [U]; its role is [I] "power-source wait / start condition active".  The model keeps 1 for the loader phase and
 * drops it to 0 at DW_P0D_FALL_NS [A, between the two observations]; an explicit darwin-pins / board-pin P0D wins.
 */
#define DW_P0D_FALL_NS  500000000LL
static bool dw_p0d_fall = true;
static QEMUTimer *dw_p0d_timer;

static void dw_p0d_fire(void *opaque)
{
    if (dw_p0d_fall) {
        dw_pin_set(0x0, 0xD, 0);
        dw_exti_update();
    }
}

static void dw_pin_set(unsigned port, unsigned pin, unsigned level)
{
    dw.pin_mask[port] |= 1u << pin;
    dw.pin_level[port] = (dw.pin_level[port] & ~(1u << pin)) | (level << pin);
}

/*
 * Board defaults first; darwin-adc and darwin-pins then override per channel and per pin, so an
 * override of one input keeps the others. board-power-on=off gives the values before T.1 instead:
 * P5B high and the battery/ladder values 0x800/0xE00 (regression control).
 */
static void dw_board_inputs(void)
{
    if (dw_board_power_on) {
        for (unsigned i = 0; i < ARRAY_SIZE(dw_board_pins); i++) {
            dw_pin_set(dw_board_pins[i].port, dw_board_pins[i].pin, dw_board_pins[i].level);
        }
        for (unsigned i = 0; i < ARRAY_SIZE(dw_board_adc); i++) {
            dw.adc_val[dw_board_adc[i].unit][dw_board_adc[i].ch] = dw_board_adc[i].val;
        }
    } else {
        dw_pin_set(0x5, 0xB, 1);
        for (unsigned c = 0; c < 4; c++) {
            dw.adc_val[0][c] = 0x800;
        }
        dw.adc_val[1][4] = 0xE00;
    }
}

/* darwin-adc=U.C:V/U.C:V/...  (unit 0|1, channel 0..31, 12-bit value) */
static void dw_parse_adc(const char *s)
{
    char **tok = g_strsplit(s ? s : "", "/", -1);

    for (int i = 0; tok[i]; i++) {
        char *end;
        unsigned long u, c, v;

        if (!*tok[i]) {
            continue;
        }
        u = strtoul(tok[i], &end, 10);
        if (*end != '.') {
            goto bad;
        }
        c = strtoul(end + 1, &end, 10);
        if (*end != ':') {
            goto bad;
        }
        v = strtoul(end + 1, &end, 0);
        if (*end || u > 1 || c > 31 || v > 0xFFF) {
            goto bad;
        }
        dw.adc_val[u][c] = v;
        continue;
bad:
        error_report("darwin-adc: '%s' is not unit.channel:value (unit 0|1, channel 0..31, value "
                     "0..0xFFF), tokens separated by '/'", tok[i]);
        exit(1);
    }
    g_strfreev(tok);
}

/* darwin-pins=P5B:1/P31:0  (FM3 pin name: port hex digit, pin hex digit; level 0|1) */
static void dw_parse_pins(const char *s)
{
    char **tok = g_strsplit(s ? s : "", "/", -1);

    for (int i = 0; tok[i]; i++) {
        const char *t = tok[i];
        int port, pin;

        if (!*t) {
            continue;
        }
        port = g_ascii_xdigit_value(t[1]);
        pin = (t[0] == 'P' && port >= 0) ? g_ascii_xdigit_value(t[2]) : -1;
        if (pin < 0 || t[3] != ':' || (t[4] != '0' && t[4] != '1') || t[5]) {
            error_report("darwin-pins: '%s' is not P<port><pin>:<0|1> (hex digits, e.g. P5B:1), "
                         "tokens separated by '/'", t);
            exit(1);
        }
        if (port == 0 && pin == 0xD) {
            dw_p0d_fall = false;                /* an explicit P0D level wins over the timed fall */
        }
        dw_pin_set(port, pin, t[4] - '0');
    }
    g_strfreev(tok);
}

/* the I2C transaction summary at exit (Z.3 fix, item 6): a file-scope notifier, the segment lines are logged as they end */
static Notifier dw_i2c_exit;

static void dw_i2c_exit_fn(Notifier *n, void *data)
{
    dw_i2c_summary();
}

/* the board hooks of the I2C devices (plan Z.2): the virtual clock, the effective battery ADC value, the P06 pin */
static int64_t dw_clock_ns(void)
{
    return qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
}

static unsigned dw_board_adc12(unsigned unit, unsigned ch)
{
    return dw.adc_val[unit][ch] > 0 ? (unsigned)dw.adc_val[unit][ch] : 0;
}

/* the Z.2 devices on the bus; the bus is the MFS3 master, so the call is made only when it is on (R4) */
static void dw_i2c_devices_init(void)
{
    dw_pm_reset();
    dw_pwr_reset();
    dw_bq_reset_all();
    dw_i2c_register(0x60, &dw_pm_ops, dw_pmbus_rails);
    dw_i2c_register(0x68, &dw_pm_ops, dw_pmbus_rails);
    dw_i2c_register((uint8_t)dw_pmic_addr, &dw_pmic_ops, dw_pmic);
    dw_i2c_register(0x08, &dw_ccg_ops, dw_pd_ccg);
    dw_i2c_register(0x40, &dw_pwrmon_ops, dw_pwrmon);
    if (dw_pd_ccg) {
        dw_ccg_reset();             /* RESET_COMPLETE: P06 low until Darwin clears INTR */
    }
}

/* R4: darwin-mfs-fm3=off or darwin-mfs3-i2c=off leaves the bus unreached: one line per device option; an explicit =on refuses */
static void dw_i2c_inert(void)
{
    const char *why = dw_mfs_fm3 ? "darwin-mfs3-i2c=off" : "darwin-mfs-fm3=off";

    if (dw_pmbus_rails_set && dw_pmbus_rails) {
        error_report("darwin-pmbus-rails=on needs darwin-mfs-fm3=on and darwin-mfs3-i2c=on (plan Z.2, R4)");
        exit(1);
    }
    if (dw_pmic_set && dw_pmic) {
        error_report("darwin-pmic=on needs darwin-mfs-fm3=on and darwin-mfs3-i2c=on (plan Z.2, R4)");
        exit(1);
    }
    if (dw_pd_ccg_set && dw_pd_ccg) {
        error_report("darwin-pd-ccg=on needs darwin-mfs-fm3=on and darwin-mfs3-i2c=on (plan Z.2, R4)");
        exit(1);
    }
    if (dw_pwrmon_set && dw_pwrmon) {
        error_report("darwin-pwrmon=on needs darwin-mfs-fm3=on and darwin-mfs3-i2c=on (plan Z.2, R4)");
        exit(1);
    }
    error_printf("sony-a6700-darwin: darwin-pmbus-rails inert (%s) [A]\n", why);
    error_printf("sony-a6700-darwin: darwin-pmic inert (%s) [A]\n", why);
    error_printf("sony-a6700-darwin: darwin-pd-ccg inert (%s) [A]\n", why);
    error_printf("sony-a6700-darwin: darwin-pwrmon inert (%s) [A]\n", why);
}

static void sony_a6700_darwin_init(MachineState *machine)
{
    SonyA6700DarwinState *ms = (SonyA6700DarwinState *)machine;
    MemoryRegion *sysmem = get_system_memory();
    DeviceState *armv7m, *dtim;
    Clock *sysclk;
    g_autofree char *img = NULL;
    gsize len = 0;
    GError *gerr = NULL;
    uint8_t *flash;

    if (!ms->image || !*ms->image) {
        error_report("sony-a6700-darwin: darwin-image=<darwin_core.bin> is required");
        exit(1);
    }
    if (!g_file_get_contents(ms->image, &img, &len, &gerr)) {
        error_report("darwin-image=%s: %s", ms->image, gerr->message);
        exit(1);
    }
    if (len != DW_IMAGE_SIZE || ldl_le_p(img) != 0x200026D0 || ldl_le_p(img + 4) != 0x45ED) {
        error_report("darwin-image=%s: not darwin_core.bin (%zu bytes, SP 0x%08x, reset 0x%08x; "
                     "expected 0x%x bytes, 0x200026D0, 0x000045ED)", ms->image, (size_t)len,
                     len >= 8 ? ldl_le_p(img) : 0, len >= 8 ? ldl_le_p(img + 4) : 0,
                     DW_IMAGE_SIZE);
        exit(1);
    }
    memset(dw.adc_val, 0xFF, sizeof(dw.adc_val));             /* -1: no value given */
    dw_board_inputs();                                         /* T.1: board defaults first */
    dw_parse_adc(ms->adc);
    dw_parse_pins(ms->pins);
    dw_rtc_reset(&dw_rtc, dw_clock_ns());                      /* set, running clock on the backup supply */
    a6700_snap_register("darwin-rtc", 0, &dw_rtc, sizeof(dw_rtc));  /* base_sec/base_ns pair: time right after a restore */
    dw_p0d_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, dw_p0d_fire, NULL);
    a6700_snap_timer(a6700_snap_register("darwin-p0d", 0, &dw_p0d_fall, sizeof(dw_p0d_fall)), dw_p0d_timer);
    if (dw_board_power_on && dw_p0d_fall) {
        timer_mod(dw_p0d_timer, dw_clock_ns() + DW_P0D_FALL_NS);
    }
    st_put(0x39004, 4, 0xFFFFFFFF);                            /* CRCINIT reset [I] */
    dw.crc = 0xFFFF;

    memory_region_init_io(&dw_bg_mr, NULL, &dw_bg_ops, NULL, "darwin.unmapped", 0x100000000ULL);
    memory_region_add_subregion_overlap(sysmem, 0, &dw_bg_mr, -1000);
    memory_region_init_rom_device(&dw_flash_mr, NULL, &dw_flash_ops, NULL, "darwin.flash",
                                  DW_FLASH_END - DW_FLASH_BASE, &error_fatal);
    flash = memory_region_get_ram_ptr(&dw_flash_mr);
    memset(flash, 0xFF, DW_FLASH_END - DW_FLASH_BASE);         /* erased flash [A] */
    memcpy(flash + (DW_IMAGE_BASE - DW_FLASH_BASE), img, len);
    memory_region_add_subregion(sysmem, DW_FLASH_BASE, &dw_flash_mr);
    memory_region_init_io(&dw_boot_mr, NULL, &dw_boot_ops, NULL, "darwin.bootflash", DW_IMAGE_BASE);
    memory_region_add_subregion_overlap(sysmem, 0, &dw_boot_mr, 1);
    memory_region_init_ram(&dw_sram_mr, NULL, "darwin.sram", DW_SRAM_SIZE, &error_fatal);
    memory_region_add_subregion(sysmem, DW_SRAM_BASE, &dw_sram_mr);
    memory_region_init_io(&dw_io_mr, NULL, &dw_io_ops, NULL, "darwin.io", DW_IO_SIZE);
    memory_region_add_subregion(sysmem, DW_IO_BASE, &dw_io_mr);

    sysclk = clock_new(OBJECT(machine), "SYSCLK");
    clock_set_hz(sysclk, DW_SYSCLK_HZ);
    armv7m = qdev_new(TYPE_ARMV7M);
    object_property_add_child(OBJECT(machine), "armv7m", OBJECT(armv7m));
    qdev_prop_set_uint32(armv7m, "num-irq", DW_NUM_IRQ);
    qdev_prop_set_uint8(armv7m, "num-prio-bits", 4);          /* [I] FM3 */
    qdev_prop_set_string(armv7m, "cpu-type", ARM_CPU_TYPE_NAME("cortex-m3"));
    qdev_prop_set_bit(armv7m, "enable-bitband", true);        /* [O harness] GPIO/ADC/DMAC */
    qdev_prop_set_bit(armv7m, "a6700-level-yield", dw_nvic_level_yield);
    qdev_prop_set_uint32(armv7m, "init-nsvtor", DW_IMAGE_BASE);
    qdev_prop_set_uint32(armv7m, "init-svtor", DW_IMAGE_BASE);
    qdev_connect_clock_in(armv7m, "cpuclk", sysclk);
    object_property_set_link(OBJECT(armv7m), "memory", OBJECT(sysmem), &error_abort);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(armv7m), &error_fatal);
    for (int i = 0; i < DW_NUM_IRQ; i++) {
        dw.nvic[i] = qdev_get_gpio_in(armv7m, i);
    }

    if (dw_base_timer) {                                     /* plan AQ: a timer per Base Timer channel */
        for (unsigned ch = 0; ch < DW_BT_CH; ch++) {
            dw_bt_timer[ch] = timer_new_ns(QEMU_CLOCK_VIRTUAL, dw_bt_fire, (void *)(uintptr_t)ch);
        }
    } else {                                                 /* =off: the block is stored again */
        for (size_t i = 0; i < ARRAY_SIZE(dw_blocks); i++) {
            if (dw_blocks[i].kind == BK_BT) {
                dw_blocks[i].kind = BK_STORE;
            }
        }
    }

    /* dual timer 0x40015000: SP804 layout [I], 5 MHz [I], one interrupt NVIC 14 [O] */
    dtim = qdev_new("sp804");
    qdev_prop_set_uint32(dtim, "freq0", DW_TIMER_HZ);
    qdev_prop_set_uint32(dtim, "freq1", DW_TIMER_HZ);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dtim), &error_fatal);
    memory_region_add_subregion_overlap(sysmem, 0x40015000,
                                        sysbus_mmio_get_region(SYS_BUS_DEVICE(dtim), 0), 1);
    sysbus_connect_irq(SYS_BUS_DEVICE(dtim), 0, dw.nvic[DW_IRQ_DTIM]);

    for (unsigned ch = 0; ch < DW_MFS_CH; ch++) {            /* plan Z.1: one generic core per channel */
        mfs_reset(&dw_mfs[ch]);
        dw_mfs[ch].csio.fm3 = dw_mfs_fm3;                    /* plan X.1: darwin-mfs-fm3 */
        dw_mfs_char[ch] = timer_new_ns(QEMU_CLOCK_VIRTUAL, dw_mfs_char_fire, (void *)(uintptr_t)ch);
        if (dw_mfs_fm3) {
            dw_mfs_idle[ch] = timer_new_ns(QEMU_CLOCK_VIRTUAL, dw_mfs_idle_fire, (void *)(uintptr_t)ch);
        }
    }
    if (dw_mfs_fm3 && dw_mfs3_i2c) {                         /* the 0x6B charger on the bus (=off: absent, NACK) */
        dw_i2c_exit.notify = dw_i2c_exit_fn;
        qemu_add_exit_notifier(&dw_i2c_exit);
        dw_i2c_register(DW_I2C_SLAVE, &dw_0x6b_ops, dw_i2c_0x6b);
        dw_i2c_devices_init();                               /* plan Z.2: the other I2C devices */
    } else {
        dw_i2c_inert();
    }
    memset(dw.exti.lvl, 0xFF, sizeof(dw.exti.lvl));            /* plan X.2: the first sample seeds, no edge */
    dw_exti_update();                                          /* the level present at power-on (EIRR) */

    if (dw_sio_bapply && !(ms->link && *ms->link && ms->tb.quantum_ns)) {
        if (dw_sio_bapply_set) {
            error_report("sio-boundary-apply=on needs darwin-link and timebase-quantum-ns (plan U.1)");
            exit(1);
        }
        dw_sio_bapply = false;
        error_printf("sony-a6700-darwin: default-on options inert (prerequisite absent, not set "
                     "explicitly): sio-boundary-apply\n");
    }
    a6700_sio_set_boundary_apply(dw_sio_bapply);   /* plan U.1: HELLO version 3 and the stamped XFER */
    a6700_sio_set_due(dw_sio_due);                 /* plan Y follow-up: "due" in the boundary JSON */
    if (dw_sio_bapply) {
        qemu_add_vm_change_state_handler(dw_sio_vm_change, NULL);
        qemu_register_reset(dw_line_reset, NULL);       /* plan AV: the P09 level goes again after a reset */
    }
    if (ms->link && *ms->link) {
        Chardev *chr = qemu_chr_find(ms->link);

        if (!chr) {
            error_report("darwin-link=%s: no chardev with that id (add -chardev ...,id=%s)",
                         ms->link, ms->link);
            exit(1);
        }
        qemu_chr_fe_init(&dw_lk[0].chr, chr, &error_fatal);
        qemu_chr_fe_set_handlers(&dw_lk[0].chr, dw_link_can_read, dw_link_read, dw_link_event, NULL,
                                 &dw_lk[0], NULL, true);
    }
    if (ms->link_cp && *ms->link_cp) {
        Chardev *chr = qemu_chr_find(ms->link_cp);

        if (!chr || !dw_sio_bapply) {
            error_report("darwin-link-cp=%s: needs a chardev with that id and the stamped link (sio-boundary-apply)",
                         ms->link_cp);
            exit(1);
        }
        qemu_chr_fe_init(&dw_lk[1].chr, chr, &error_fatal);
        qemu_chr_fe_set_handlers(&dw_lk[1].chr, dw_link_can_read, dw_link_read, dw_link_event, NULL,
                                 &dw_lk[1], NULL, true);
    }
    if (dw_mfs3_i2c) {
        dw_i2c.byte_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, mfs3_byte_done, NULL);
    } else if (dw_i2c_0x6b) {
        if (dw_i2c_0x6b_set && dw_i2c_0x6b) {
            error_report("darwin-i2c-0x6b=on requires darwin-mfs3-i2c=on (no I2C master to answer)");
            exit(1);
        }
        error_printf("sony-a6700-darwin: darwin-i2c-0x6b stand-in inert (darwin-mfs3-i2c=off) [A]\n");
    }
    if (!dw_mfs_fm3) {                                       /* R4: the wire needs the generic core */
        if (dw_mfs2_wire_set && dw_mfs2_wire) {
            error_report("darwin-mfs2-wire=on requires darwin-mfs-fm3=on (plan Z.3, R4)");
            exit(1);
        }
        error_printf("sony-a6700-darwin: darwin-mfs2-wire inert (darwin-mfs-fm3=off) [A]\n");
    }
    if (dw_batsim_on && (!dw_mfs_fm3 || !dw_mfs2_wire)) {
        if (dw_batsim_set) {
            error_report("darwin-battery-sim=on requires darwin-mfs-fm3=on and darwin-mfs2-wire=on");
            exit(1);
        }
        dw_batsim_on = false;
        error_printf("sony-a6700-darwin: darwin-battery-sim inert (no MFS2 line) [A]\n");
    }
    error_setg(&dw.blocker, "sony-a6700-darwin: the peripheral and link state is not migrated");
    migrate_add_blocker(&dw.blocker, &error_fatal);
    error_printf("sony-a6700-darwin: darwin_core.bin (%zu bytes) at 0x%x, VTOR 0x%x, SYSCLK %u Hz, "
                 "dual timer %u Hz; board-power-on %s; link '%s', adc '%s', pins '%s' (E6700011)\n",
                 (size_t)len, DW_IMAGE_BASE, DW_IMAGE_BASE, DW_SYSCLK_HZ, DW_TIMER_HZ,
                 dw_board_power_on ? "on" : "off", ms->link ? ms->link : "",
                 ms->adc ? ms->adc : "", ms->pins ? ms->pins : "");
    a6700_timebase_start(&ms->tb, "sony-a6700-darwin");
    a6700_fast_supply_cut = dw_supply_is_cut;
}

#define DW_STR_PROP(field)                                                              \
static char *dw_get_##field(Object *obj, Error **errp)                                  \
{                                                                                       \
    SonyA6700DarwinState *s = (SonyA6700DarwinState *)obj;                              \
    return g_strdup(s->field ? s->field : "");                                          \
}                                                                                       \
static void dw_set_##field(Object *obj, const char *value, Error **errp)                \
{                                                                                       \
    SonyA6700DarwinState *s = (SonyA6700DarwinState *)obj;                              \
    g_free(s->field);                                                                   \
    s->field = g_strdup(value ? value : "");                                            \
}
DW_STR_PROP(image)
DW_STR_PROP(link)
DW_STR_PROP(link_cp)
DW_STR_PROP(adc)
DW_STR_PROP(pins)
#undef DW_STR_PROP

static bool dw_get_mfs3_i2c(Object *obj, Error **errp)
{
    return dw_mfs3_i2c;
}

static void dw_set_mfs3_i2c(Object *obj, bool value, Error **errp)
{
    dw_mfs3_i2c = value;
}

static bool dw_get_i2c_0x6b(Object *obj, Error **errp)
{
    return dw_i2c_0x6b;
}

static void dw_set_i2c_0x6b(Object *obj, bool value, Error **errp)
{
    dw_i2c_0x6b = value;
    dw_i2c_0x6b_set = true;
}

static bool dw_get_pmbus_rails(Object *obj, Error **errp)
{
    return dw_pmbus_rails;
}

static void dw_set_pmbus_rails(Object *obj, bool value, Error **errp)
{
    dw_pmbus_rails = value;
    dw_pmbus_rails_set = true;
}

static char *dw_get_pmbus_nvm(Object *obj, Error **errp)
{
    return g_strdup(dw_pmbus_blank ? "blank" : "programmed");
}

static void dw_set_pmbus_nvm(Object *obj, const char *value, Error **errp)
{
    if (!g_strcmp0(value, "programmed")) {
        dw_pmbus_blank = false;
    } else if (!g_strcmp0(value, "blank")) {
        dw_pmbus_blank = true;
    } else {
        error_setg(errp, "darwin-pmbus-nvm: '%s' is not programmed or blank", value ? value : "");
    }
}

static bool dw_get_pmic(Object *obj, Error **errp)
{
    return dw_pmic;
}

static void dw_set_pmic(Object *obj, bool value, Error **errp)
{
    dw_pmic = value;
    dw_pmic_set = true;
}

static char *dw_get_pmic_addr(Object *obj, Error **errp)
{
    return g_strdup_printf("0x%02x", dw_pmic_addr);
}

/* a PMIC at any other address refuses at startup (plan Z.2, R4) */
static void dw_set_pmic_addr(Object *obj, const char *value, Error **errp)
{
    char *end = NULL;
    unsigned long v = strtoul(value ? value : "", &end, 0);

    if (!value || !*value || *end || (v != 0x74 && v != 0x77)) {
        error_setg(errp, "darwin-pmic-addr: '%s' is not 0x74 or 0x77", value ? value : "");
        return;
    }
    dw_pmic_addr = (unsigned)v;
}

static bool dw_get_pd_ccg(Object *obj, Error **errp)
{
    return dw_pd_ccg;
}

static void dw_set_pd_ccg(Object *obj, bool value, Error **errp)
{
    dw_pd_ccg = value;
    dw_pd_ccg_set = true;
}

static bool dw_get_pwrmon(Object *obj, Error **errp)
{
    return dw_pwrmon;
}

static void dw_set_pwrmon(Object *obj, bool value, Error **errp)
{
    dw_pwrmon = value;
    dw_pwrmon_set = true;
}

static char *dw_get_pwrmon_shunt(Object *obj, Error **errp)
{
    return g_strdup_printf("%u", dw_pwrmon_shunt_uv);
}

/* the INA226 shunt voltage register is signed 16 bits at 2.5 uV per LSB: 0..81917 uV [O] */
static void dw_set_pwrmon_shunt(Object *obj, const char *value, Error **errp)
{
    char *end = NULL;
    unsigned long v = strtoul(value ? value : "", &end, 0);

    if (!value || !*value || *end || v > 81917) {
        error_setg(errp, "darwin-pwrmon-shunt-uv: '%s' is not 0..81917 uV", value ? value : "");
        return;
    }
    dw_pwrmon_shunt_uv = (unsigned)v;
}

static bool dw_get_sio_boundary_apply(Object *obj, Error **errp)
{
    return dw_sio_bapply;
}

static void dw_set_sio_boundary_apply(Object *obj, bool value, Error **errp)
{
    dw_sio_bapply = value;
    dw_sio_bapply_set = true;
}

/*
 * plan U.2: Darwin's clock minus the AP's at the same instant (the launcher's phase-1 offset, 112000000 ns).
 * Set only while paused, before the first stamped XFER; a running Darwin refuses.
 */
static void dw_get_sio_offset(Object *obj, Visitor *v, const char *name, void *opaque, Error **errp)
{
    int64_t val = dw_sio_offset;

    visit_type_int(v, name, &val, errp);
}

static void dw_set_sio_offset(Object *obj, Visitor *v, const char *name, void *opaque, Error **errp)
{
    int64_t val;

    if (!visit_type_int(v, name, &val, errp)) {
        return;
    }
    if (runstate_is_running()) {
        error_setg(errp, "sio-vclock-offset-ns: refused while the VM runs (set it while paused)");
        return;
    }
    dw_sio_offset = val;
    dw_sio_offset_set = true;
}

static bool dw_get_board_power_on(Object *obj, Error **errp)
{
    return dw_board_power_on;
}

static void dw_set_board_power_on(Object *obj, bool value, Error **errp)
{
    dw_board_power_on = value;
}

static bool dw_get_mfs_fm3(Object *obj, Error **errp)
{
    return dw_mfs_fm3;
}

static void dw_set_mfs_fm3(Object *obj, bool value, Error **errp)
{
    dw_mfs_fm3 = value;
}

static bool dw_get_exti_fm3(Object *obj, Error **errp)
{
    return dw_exti_fm3;
}

static void dw_set_exti_fm3(Object *obj, bool value, Error **errp)
{
    dw_exti_fm3 = value;
}

static bool dw_get_base_timer(Object *obj, Error **errp)
{
    return dw_base_timer;
}

static void dw_set_base_timer(Object *obj, bool value, Error **errp)
{
    dw_base_timer = value;
}

static bool dw_get_nvic_level_yield(Object *obj, Error **errp)
{
    return dw_nvic_level_yield;
}

static void dw_set_nvic_level_yield(Object *obj, bool value, Error **errp)
{
    dw_nvic_level_yield = value;
}

static bool dw_get_shutter(Object *obj, Error **errp)
{
    return dw_shutter_on;
}

static void dw_set_shutter(Object *obj, bool value, Error **errp)
{
    dw_shutter_on = value;
}

static bool dw_get_mcu_rev(Object *obj, Error **errp)
{
    return dw_mcu_rev_on;
}

static void dw_set_mcu_rev(Object *obj, bool value, Error **errp)
{
    dw_mcu_rev_on = value;
}

static bool dw_get_ocu(Object *obj, Error **errp)
{
    return dw_ocu_on;
}

static void dw_set_ocu(Object *obj, bool value, Error **errp)
{
    dw_ocu_on = value;
}

static bool dw_get_batsim(Object *obj, Error **errp)
{
    return dw_batsim_on;
}

static void dw_set_batsim(Object *obj, bool value, Error **errp)
{
    dw_batsim_on = value;
    dw_batsim_set = true;
}

static bool dw_get_mfs2_wire(Object *obj, Error **errp)
{
    return dw_mfs2_wire;
}

static void dw_set_mfs2_wire(Object *obj, bool value, Error **errp)
{
    dw_mfs2_wire = value;
    dw_mfs2_wire_set = true;
}

static char *dw_get_mfs2_wiring(Object *obj, Error **errp)
{
    return g_strdup(dw_mfs2_single ? "single-wire" : "two-wire");
}

static void dw_set_mfs2_wiring(Object *obj, const char *value, Error **errp)
{
    if (!g_strcmp0(value, "single-wire")) {
        dw_mfs2_single = true;
    } else if (!g_strcmp0(value, "two-wire")) {
        dw_mfs2_single = false;
    } else {
        error_setg(errp, "darwin-mfs2-wiring: '%s' is not single-wire or two-wire", value ? value : "");
    }
}

static char *dw_get_mfs2_pull(Object *obj, Error **errp)
{
    return g_strdup(dw_mfs2_pull_hi ? "high" : "low");
}

static void dw_set_mfs2_pull(Object *obj, const char *value, Error **errp)
{
    if (!g_strcmp0(value, "high")) {
        dw_mfs2_pull_hi = true;
    } else if (!g_strcmp0(value, "low")) {
        dw_mfs2_pull_hi = false;
    } else {
        error_setg(errp, "darwin-mfs2-pull: '%s' is not high or low", value ? value : "");
    }
}

static char *dw_get_board_pin(Object *obj, Error **errp)
{
    return g_strdup("");
}

/* plan X.2.3: runtime pad levels, board-pin=P2A=1/P3F=0 (the EXTI sees them through the routing) */
static void dw_set_board_pin(Object *obj, const char *value, Error **errp)
{
    char **tok = g_strsplit(value ? value : "", "/", -1);

    for (int i = 0; tok[i]; i++) {
        const char *t = tok[i];
        int port, pin;

        if (!*t) {
            continue;
        }
        port = g_ascii_xdigit_value(t[1]);
        pin = (t[0] == 'P' && port >= 0) ? g_ascii_xdigit_value(t[2]) : -1;
        if (pin < 0 || t[3] != '=' || (t[4] != '0' && t[4] != '1') || t[5]) {
            error_setg(errp, "board-pin: '%s' is not P<port><pin>=<0|1> (hex digits, e.g. P2A=1), "
                       "tokens separated by '/'", t);
            g_strfreev(tok);
            return;
        }
        if (port == 0 && pin == 0xD) {
            dw_p0d_fall = false;                /* an explicit P0D level wins over the timed fall */
        }
        dw_pin_set(port, pin, t[4] - '0');
    }
    g_strfreev(tok);
    dw_exti_update();
}

/*
 * J.3: the lockstep boundary sample (a6700-timebase.h), the same JSON as the AP and CP machines.
 * Darwin has no cp-link, so "link" is null.  Read-only: no setter, not in the snapshot layout.
 * K.2: Darwin appends "power_gate" here, not in the shared builder (AP and CP do not carry it).
 * "state" is the firmware's own power state word (SRAM 0x200026D4, [O]); "seton" is state >= 1,
 * the gate of the owner decision [A]: the firmware's Seton stands in for the unknown supply enable.
 */
static char *dw_get_timebase_boundary(Object *obj, Error **errp)
{
    char *base = a6700_timebase_boundary_json(NULL);
    uint32_t st = dw_power_state();
    char *out;

    base[strlen(base) - 1] = '\0';          /* drop the closing brace of the shared object */
    out = g_strdup_printf("%s,\"power_gate\":{\"state\":%u,\"seton\":%s,\"supply_cut\":%s}}", base, st,
                          st >= 1 ? "true" : "false", dw_supply_cut ? "true" : "false");
    g_free(base);
    return out;
}

A6700_TIMEBASE_DEFINE_PROPS(sony_a6700_darwin, SonyA6700DarwinState)

static void sony_a6700_darwin_class_init(ObjectClass *oc, A6700_CLASS_DATA *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);
    static const char * const valid_cpu_types[] = { ARM_CPU_TYPE_NAME("cortex-m3"), NULL };

    mc->desc = "Sony ILCE-6700 Darwin sub-MCU (Cortex-M3, darwin_core.bin) research machine";
    mc->init = sony_a6700_darwin_init;
    mc->max_cpus = 1;
    mc->default_cpu_type = ARM_CPU_TYPE_NAME("cortex-m3");
    mc->valid_cpu_types = valid_cpu_types;
    mc->default_ram_size = 0;
    mc->no_cdrom = true;
    mc->no_floppy = true;
    mc->no_parallel = true;

    object_class_property_add_str(oc, "darwin-image", dw_get_image, dw_set_image);
    object_class_property_set_description(oc, "darwin-image",
                                          "[param] E6700011: darwin_core.bin (0x38320 bytes), "
                                          "mapped at its link base 0x4200 (required)");
    object_class_property_add_str(oc, "darwin-link-cp", dw_get_link_cp, dw_set_link_cp);
    object_class_property_set_description(oc, "darwin-link-cp",
                                          "[harness] plan AR: chardev id of the CP<->Darwin SIO link (default: "
                                          "empty/off); the CP's cp-sio-link-chardev is the master. Blocks snapshots");
    object_class_property_add_str(oc, "darwin-link", dw_get_link, dw_set_link);
    object_class_property_set_description(oc, "darwin-link",
                                          "[harness] E6700011: chardev id of the AP<->Darwin SIO "
                                          "link (default: empty/off); the AP's sony-a6700 "
                                          "darwin-link is the master. Blocks snapshots");
    object_class_property_add_bool(oc, "board-power-on", dw_get_board_power_on, dw_set_board_power_on);
    object_class_property_set_description(oc, "board-power-on",
                                          "[model] E6700011 T.1: physical board inputs of the last "
                                          "real boot (power switch ON, battery and adapter ADC, pin "
                                          "levels; default on, =off: the values before T.1)");
    object_class_property_add_bool(oc, "darwin-mfs-fm3", dw_get_mfs_fm3, dw_set_mfs_fm3);
    object_class_property_set_description(oc, "darwin-mfs-fm3",
                                          "[model] E6700011 X.1: MFS5 CSIO slave per FM3 CM (UPCL, REC/ORE, "
                                          "FIFO2 overrun, FRIIE idle detection; default: on, =off: the "
                                          "pre-X.1 slave with the ORE lock)");
    object_class_property_add_bool(oc, "darwin-exti-fm3", dw_get_exti_fm3, dw_set_exti_fm3);
    object_class_property_set_description(oc, "darwin-exti-fm3",
                                          "[model] E6700011 X.2: EXTI per FM3 MP ch.8 with the EPFR pin "
                                          "routing and the IRQ batch block (IRQCMODE, RCINTSEL, IRQ04/05/12/13MON; "
                                          "default: on, =off: EXTI stored only)");
    object_class_property_add_bool(oc, "base-timer", dw_get_base_timer, dw_set_base_timer);
    object_class_property_set_description(oc, "base-timer",
                                          "[model] plan AQ: Base Timer block 0x40025000 per FM3 (the reload timer, "
                                          "PPG and PWM modes the firmware selects, UDIR/STC flags, NVIC IRQ 28..31, "
                                          "39, 40, 46, IRQ031MON; the power sequencer's ch11 timer); default: on, "
                                          "=off: the block is stored only, as before");
    object_class_property_add_bool(oc, "nvic-level-yield", dw_get_nvic_level_yield, dw_set_nvic_level_yield);
    object_class_property_set_description(oc, "nvic-level-yield",
                                          "[model] patch 0025: an NVIC level IRQ that returns with its line still high "
                                          "is pending again but an already pending exception of the same priority runs "
                                          "first (MFS5 RX/TX ISR pair); default: on, =off: QEMU's lowest number first");
    object_class_property_add_bool(oc, "darwin-ocu", dw_get_ocu, dw_set_ocu);
    object_class_property_set_description(oc, "darwin-ocu",
                                          "[model] 32-bit free-run timer and output compare at 0x40023000, NVIC 32/33 "
                                          "(exposure and mechanism times) (default: on, =off: stored registers)");
    object_class_property_add_bool(oc, "darwin-mcu-rev", dw_get_mcu_rev, dw_set_mcu_rev);
    object_class_property_set_description(oc, "darwin-mcu-rev",
                                          "[model] MCU revision field at 0x4002F000: revision 2 [A] (default: on, "
                                          "=off: reads 0, revision 1)");
    object_class_property_add_bool(oc, "darwin-shutter", dw_get_shutter, dw_set_shutter);
    object_class_property_set_description(oc, "darwin-shutter",
                                          "[model] shutter unit: a rising edge of the drive P66 starts a charge during "
                                          "which the busy signal P65 reads high [I wiring, A times] (default: on, "
                                          "=off: P65 stays low)");
    object_class_property_add_bool(oc, "darwin-battery-sim", dw_get_batsim, dw_set_batsim);
    object_class_property_set_description(oc, "darwin-battery-sim",
                                          "[stand-in] simulated power pack without authentication support, not an "
                                          "NP-FZ100, on MFS2: it answers the ordinary requests and truthfully reports "
                                          "that it does not support authentication. The firmware does not certify it "
                                          "and asks the user whether to continue using this battery; after OK the "
                                          "shooting screen and menu respond (one 22 s run) (default: on, =off: no pack; "
                                          "needs darwin-mfs2-wire)");
    object_class_property_add_bool(oc, "darwin-mfs2-wire", dw_get_mfs2_wire, dw_set_mfs2_wire);
    object_class_property_set_description(oc, "darwin-mfs2-wire",
                                          "[stand-in] E6700011 Z.3: MFS2 (ch.2) on the board pins P48 (SIN2) and P49 "
                                          "(SOT2), inverting open-drain SOT driver, pull level and released pins [A] "
                                          "(default: on, =off: MFS2 refused as before; needs darwin-mfs-fm3)");
    object_class_property_add_str(oc, "darwin-mfs2-wiring", dw_get_mfs2_wiring, dw_set_mfs2_wiring);
    object_class_property_set_description(oc, "darwin-mfs2-wiring",
                                          "[param] E6700011 Z.3 [A]: single-wire (SIN reads the SOT wire) or "
                                          "two-wire (SIN pulled, no peer) (default: single-wire)");
    object_class_property_add_str(oc, "darwin-mfs2-pull", dw_get_mfs2_pull, dw_set_mfs2_pull);
    object_class_property_set_description(oc, "darwin-mfs2-pull",
                                          "[param] E6700011 Z.3 [A]: level of an undriven MFS2 line, high or low "
                                          "(default: high)");
    object_class_property_add_str(oc, "board-pin", dw_get_board_pin, dw_set_board_pin);
    object_class_property_set_description(oc, "board-pin",
                                          "[harness] E6700011 X.2.3: runtime pad levels P<port><pin>=<0|1> "
                                          "separated by '/' (P2A=1: power switch released [I]); EXTI sees them "
                                          "through the routing");
    object_class_property_add_str(oc, "darwin-adc", dw_get_adc, dw_set_adc);
    object_class_property_set_description(oc, "darwin-adc",
                                          "[param] E6700011: ADC inputs unit.channel:value "
                                          "(12-bit) separated by '/', overriding the board "
                                          "inputs per channel (a conversion without a value "
                                          "refuses) [A]");
    object_class_property_add_str(oc, "darwin-pins", dw_get_pins, dw_set_pins);
    object_class_property_set_description(oc, "darwin-pins",
                                          "[param] E6700011: input pin levels P<port><pin>:<0|1> "
                                          "separated by '/', overriding the board inputs per pin "
                                          "(P5B:1 = AP XPWR_OFF high [I])");
    object_class_property_add_bool(oc, "darwin-mfs3-i2c", dw_get_mfs3_i2c, dw_set_mfs3_i2c);
    object_class_property_set_description(oc, "darwin-mfs3-i2c",
                                          "[model] E6700011 K.1: Darwin MFS3 I2C master, register "
                                          "model decoded from the Darwin driver (default: on, "
                                          "=off: writes stored, no bus)");
    object_class_property_add_bool(oc, "darwin-i2c-0x6b", dw_get_i2c_0x6b, dw_set_i2c_0x6b);
    object_class_property_set_description(oc, "darwin-i2c-0x6b",
                                          "[model] plan Z.2: I2C charger 0x6B, BQ25703A register map (default: "
                                          "on, needs darwin-mfs3-i2c; =off: NACK like an absent device) [I]");
    object_class_property_add_bool(oc, "darwin-pmbus-rails", dw_get_pmbus_rails, dw_set_pmbus_rails);
    object_class_property_set_description(oc, "darwin-pmbus-rails",
                                          "[model] plan Z.2: PMBus 4-page rail controllers 0x60 and 0x68 "
                                          "(default: on, needs darwin-mfs-fm3 and darwin-mfs3-i2c; =off: NACK) [I/A]");
    object_class_property_add_str(oc, "darwin-pmbus-nvm", dw_get_pmbus_nvm, dw_set_pmbus_nvm);
    object_class_property_set_description(oc, "darwin-pmbus-nvm",
                                          "[model] plan Z.2: PMBus NVM at power-on, programmed (the programmed "
                                          "board image [I]) or blank (zero [A]) (default: programmed)");
    object_class_property_add_bool(oc, "darwin-pmic", dw_get_pmic, dw_set_pmic);
    object_class_property_set_description(oc, "darwin-pmic",
                                          "[model] plan Z.2: PMIC byte register file at darwin-pmic-addr "
                                          "(default: on; =off: NACK like an absent device) [A]");
    object_class_property_add_str(oc, "darwin-pmic-addr", dw_get_pmic_addr, dw_set_pmic_addr);
    object_class_property_set_description(oc, "darwin-pmic-addr",
                                          "[param] plan Z.2: PMIC address 0x74 or 0x77 (default: 0x77, backup "
                                          "variant 3 [O]; any other value refuses)");
    object_class_property_add_bool(oc, "darwin-pd-ccg", dw_get_pd_ccg, dw_set_pd_ccg);
    object_class_property_set_description(oc, "darwin-pd-ccg",
                                          "[model] plan Z.2: USB-PD controller 0x08, Cypress CCG HPI, INT on "
                                          "P06 (default: on; =off: NACK like an absent device) [I]");
    object_class_property_add_bool(oc, "darwin-pwrmon", dw_get_pwrmon, dw_set_pwrmon);
    object_class_property_set_description(oc, "darwin-pwrmon",
                                          "[model] plan Z.2: power monitor 0x40, INA226 register map (default: "
                                          "on; =off: NACK like an absent device) [I]");
    object_class_property_add_str(oc, "darwin-pwrmon-shunt-uv", dw_get_pwrmon_shunt, dw_set_pwrmon_shunt);
    object_class_property_set_description(oc, "darwin-pwrmon-shunt-uv",
                                          "[param] plan Z.2: INA226 shunt voltage in uV, 0..81917 (default: 0 [A])");
    object_class_property_add_bool(oc, "sio-boundary-apply", dw_get_sio_boundary_apply,
                                   dw_set_sio_boundary_apply);
    object_class_property_set_description(oc, "sio-boundary-apply",
                                          "[model] plan U.1 (paused-time SIO link): the AP's XFER is "
                                          "stamped (HELLO version 2), answered from the paused TX FIFO and "
                                          "applied at its stamp; needs darwin-link and timebase-quantum-ns "
                                          "(a defaulted option is dropped with one line otherwise); default: "
                                          "on; =off is the on-arrival link");
    object_class_property_add(oc, "sio-vclock-offset-ns", "int", dw_get_sio_offset, dw_set_sio_offset,
                              NULL, NULL);
    object_class_property_set_description(oc, "sio-vclock-offset-ns",
                                          "[harness] plan U.2: Darwin vclock minus the AP vclock at the same "
                                          "instant (the launcher sets it while paused, from the phase-1 "
                                          "gate); needed before the first stamped XFER");
    object_class_property_add_str(oc, "timebase-boundary", dw_get_timebase_boundary, NULL);
    object_class_property_set_description(oc, "timebase-boundary",
                                          "[harness] Read-only JSON (E9880, J.3): run state, "
                                          "vclock-ns, icount, spi0 and sio frame counts, the "
                                          "lockstep boundary sample; K.2 adds power_gate");
    sony_a6700_darwin_tb_class_props(oc);
}

static const TypeInfo sony_a6700_darwin_machine_type = {
    .name          = TYPE_SONY_A6700_DARWIN_MACHINE,
    .parent        = TYPE_MACHINE,
    .instance_size = sizeof(SonyA6700DarwinState),
    .class_init    = sony_a6700_darwin_class_init,
    .interfaces    = A6700_MACHINE_INTERFACES,
};

static void sony_a6700_darwin_register(void)
{
    type_register_static(&sony_a6700_darwin_machine_type);
}

type_init(sony_a6700_darwin_register)
