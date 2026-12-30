/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * ILCE-6700 SPI0: ARM PL022 at 0xF1017000 with master AND slave (peripheral) mode, and the
 * AP <-> CP SPI0 link chardev (stream SPI, 2026-12-13; record draft record_spi.md, E6700003).
 *
 * Opt-in only: the AP machine creates it with spi0-link=<chardev> (role master), the CP machine
 * with cp-spi0=slave (role slave, cp-loader-exec only; cp-spi0-link=<chardev> attaches the link).
 * With the options off nothing here exists.  Labels: [O] observed, [I] inference, [A] assumption,
 * [W] upstream A7IV lead (DavidBuchanan314/ILCE-7M4-RE 38edb6da), [U] unknown.
 *
 * Why a new device: QEMU's pl022 has no peripheral mode (hw/ssi/pl022.c: "SPI peripheral mode
 * not implemented"; it keeps master semantics, every TX word "transfers" at once and the RX FIFO
 * fills with 0).  The a6700 loader_nor drives SPI0 as a slave (CR1 = MS | SSE, CR0 0x01CF:
 * 16-bit, SPO = SPH = 1) [O spi_slave_init 0xFE05A7A8], and so does the Cetus ROM monitor [W].
 *
 * Registers (ARM PL022 TRM layout, 16-bit data): CR0 +0x00, CR1 +0x04 (LBM 0, SSE 1, MS 2, SOD 3),
 * DR +0x08, SR +0x0C (TFE 0, TNF 1, RNE 2, RFF 3, BSY 4), CPSR +0x10, IMSC +0x14, RIS +0x18,
 * MIS +0x1C, ICR +0x20 (write 1 clears ROR/RT), DMACR +0x24, PeriphID/PCellID +0xFE0..+0xFFC
 * (0x22 0x10 0x04 0x00 / 0x0D 0xF0 0x05 0xB1, the values QEMU's pl022 reports).  FIFOs are
 * 8 deep.  RIS: ROR bit 0 and RT bit 1 are latched, RX bit 2 = RX level >= 4, TX bit 3 = TX
 * level <= 4; the interrupt line is MIS != 0.  Clock rate, frame format bits, loopback (LBM) and
 * DMA are stored but not modelled (a non-zero DMACR or LBM is logged).
 *
 * Wire model.  A transfer is a list of 16-bit words clocked with chip select held.  The link
 * carries it as one XFER frame (master -> slave) and one XFER_RESP frame (slave -> master) with
 * exactly the same number of words; nothing is answered without the peer:
 *   master (role 1): DR writes queue in the TX FIFO; a bottom half sends every queued word as one
 *     XFER once SSE is set with MS clear.  The words leave the TX FIFO when sent (TFE may read 1),
 *     BSY stays set until XFER_RESP returns them, and the returned words enter the RX FIFO (a
 *     full RX FIFO drops the word and latches ROR).  One XFER is in flight at a time.  Without a
 *     connected, greeted peer the words stay queued and BSY stays set (logged once): no word is
 *     invented.
 *   slave (role 2): DR writes queue in the TX FIFO.  For each XFER word the slave shifts out the
 *     next TX FIFO word and receives the master's word into the RX FIFO (full -> dropped, ROR).
 *     [A] An empty TX FIFO (underrun) shifts out the last word shifted out again ([W] upstream
 *     cetus.c: "the target repeats its last word until it has another ready"; reset value 0xFFFF).
 *     [A] With SSE or MS clear the slave is not on the bus: each word is answered 0xFFFF (an
 *     undriven MISO read high) and nothing is received; logged.  [A] BSY = TX FIFO not empty (the
 *     loader's BSY waits after queueing a filler word are "until the master clocked it", [O]
 *     spi_read flag 1, 0xFE05A300..0xFE05A374).  [A] RT is latched when a transfer leaves the RX
 *     FIFO non-empty.
 * Side band on the same link (AP master -> CP slave unless noted):
 *   LINE line 0 = REQ (AP output, CP input), line 1 = ACK (CP output, AP input), level 0/1
 *     [O loader_nor spi_handshake_gpio_slave_init 0xFE05A128; W A7IV AP 0xFE060E4C].  The device's
 *     named GPIO input "line-in" is the local pin's driven level (a6700-gpio "drive" output) and is
 *     sent on change; "line-out" drives the local GPIO input with the peer's level.  [A] Before a
 *     peer drives the line, and after it disconnects, line-out is 1 (undriven, read high; both
 *     lines are active low, so this is "deasserted").
 *   SCU {offset, value}: the AP SCU CP_RESET (+0xF1C) / CP_BOOTMODE (+0xF20) writes [O a6700
 *     updater ud_spicom_boot.elf, E6700007; W upstream cetus_monitor_boot]; the CP machine applies
 *     them through its handler.
 * [O] The a6700 AP user (updater spicom.elf, E6700007) opens /dev/spidev0.0 at 4 MHz, 16-bit words,
 * SPI mode 3, and uses write(16) = one 8-word burst and read(2) = one word: both map to one XFER.
 *   SYNC / SYNC_RESP: host flow control only (the a6700_spi0_link harness).  The slave answers
 *     once its RX FIFO level is <= the requested level, i.e. once the guest drained what the master
 *     sent.  A real master cannot see this; it stands in for the master's settle delays, whose
 *     guest-time equivalent the host cannot know.  The QEMU master never sends it.
 * HELLO {version 1, role} is exchanged first; any other frame before it, a frame of the wrong
 * direction, a bad length or an unknown type fails the link (ERROR frame, log line, no further
 * frame is applied).  Outbound frames use qemu_chr_fe_write_all (blocking; the frames are at most
 * 1 KiB and the peers drain them at once).  Snapshots are blocked while a link is attached.
 * spi0-boundary-apply (plan P.1, default on with the timebase): the link is paused-time.  Frames carry
 * a sender stamp (HELLO version 2), nothing is sent during an epoch (the stop and spi0-apply flush),
 * and received frames are taken by spi0-apply at the boundary (see the boundary apply section).
 * plan Q: pcie-prsnt-net sends the PRSNT net as LINE id 2 (CP -> AP, a level frame).  pcie-mem-link
 * (HELLO version 3) carries the AP -> CP memory link: MEM_WR posted stores (sent at the AP stop only,
 * applied by the CP at their AP stamps), MEM_RD loads answered at once by the paused CP, and the
 * MEM_RD_RESP status (see the memory link section).  MEM frames bypass spi0-apply and the SPI0 counters.
 * plan AM (HELLO version 4): the same MEM frames run in both directions (the receiving role decides: the
 * slave takes AP -> CP stores and loads, the master takes CP -> AP ones), MEM_LINE carries the four doorbell
 * pulses (ids 3..6) in the same stamped stream, and the AP applies the CP's stores and pulses at its next
 * boundary (spi0-apply), in stamp order.  The AP-CP board link is one link (SPI0, board lines, PCIe).
 */
#include "qemu/osdep.h"
#include "../arm/a6700-qemu-compat.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/qdev-properties-system.h"
#include "chardev/char-fe.h"
#include "migration/vmstate.h"
#include "migration/blocker.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "qemu/error-report.h"
#include "qemu/module.h"
#include "qemu/main-loop.h"
#include "qemu/timer.h"
#include "system/runstate.h"
#include "qom/object.h"
#include "exec/memory.h"
#include "exec/address-spaces.h"
#include "io/channel.h"
#include "io/channel-socket.h"
#include "chardev/char-socket.h"
#include "a6700-spi0.h"
#include "../arm/a6700-ckpt.h"    /* state sections and arena of the boot checkpoint: after the QEMU headers */

OBJECT_DECLARE_SIMPLE_TYPE(A6700Spi0State, A6700_SPI0)

#define SPI0_FIFO          8
/* plan AM: a 4 KiB reverse load reply (status 4 + data 4096) with its sender stamp and header fits (5 KiB). */
#define SPI0_MAX_PAYLOAD   5120
#define SPI0_MAX_WORDS     (SPI0_MAX_PAYLOAD / 2)
#define SPI0_HDR           4

#define SPI0_CR1_LBM  BIT(0)
#define SPI0_CR1_SSE  BIT(1)
#define SPI0_CR1_MS   BIT(2)

#define SPI0_SR_TFE   BIT(0)
#define SPI0_SR_TNF   BIT(1)
#define SPI0_SR_RNE   BIT(2)
#define SPI0_SR_RFF   BIT(3)
#define SPI0_SR_BSY   BIT(4)

#define SPI0_INT_ROR  BIT(0)
#define SPI0_INT_RT   BIT(1)
#define SPI0_INT_RX   BIT(2)
#define SPI0_INT_TX   BIT(3)

#define SPI0_LOG_MAX  32

/*
 * Drift-guard counters (a6700-spi0.h, tools/research/a6700.py lockstep): the frames that crossed the
 * link in this process.  Every frame type counts except the host-only HELLO, SYNC and SYNC_RESP.
 * File-scope and not migrated (no vmstate field, no property): the snapshot layout is unchanged.
 */
static uint64_t spi0_frames_tx, spi0_frames_rx;

static bool spi0_host_only(uint8_t type)
{
    return type == A6700_SPI0_LINK_HELLO || type == A6700_SPI0_LINK_SYNC ||
           type == A6700_SPI0_LINK_SYNC_RESP;
}

/* plan Q.3: the memory-link frames, counted apart from the SPI0 frame counters (drift guard). */
static bool spi0_mem_type(uint8_t type)
{
    return type == A6700_SPI0_LINK_MEM_WR || type == A6700_SPI0_LINK_MEM_RD ||
           type == A6700_SPI0_LINK_MEM_RD_RESP || type == A6700_SPI0_LINK_MEM_LINE;
}

/*
 * spi0-boundary-apply (plan P.1; file scope like the counters, one SPI0 endpoint per process, no
 * struct field, no vmstate).  Nothing is sent during an epoch: frames leave only at the stop (the
 * change-state handler) and at the end of spi0-apply.  Arrived frames wait in spi0_inq and are taken
 * in arrival order by spi0-apply at the boundary B (spi0_boundary, noted by the timebase).  Data
 * frames: due = max(B, last_due).  Level frames (LINE, SCU): due = max(B, last_due, last_lvl_due + g)
 * with g = stamp - last_lvl_stamp when g <= G_LINK, so consecutive level frames keep their spacing.
 * A frame with due <= B is applied at once; a later one waits on spi0_schq (QEMU_CLOCK_VIRTUAL).
 */
#define SPI0_STAMP        8
#define SPI0_QUEUE_MAX    256
#define SPI0_LINK_GAP_NS  10000000      /* G_LINK = 10 ms [A] */

typedef struct Spi0Frame {
    uint8_t type;
    bool level;
    uint32_t off;                       /* payload start (past the sender stamp) */
    uint32_t len;                       /* payload length (stamp included until taken) */
    int64_t stamp;                      /* sender stamp: level frames carry the guest ns at the write */
    int64_t due;
    uint8_t body[];
} Spi0Frame;

static bool spi0_bapply;
static A6700Spi0State *spi0_self;           /* the process's one endpoint */
static int64_t spi0_boundary;
static uint32_t spi0_pending;
static GQueue spi0_inq = G_QUEUE_INIT;
static GQueue spi0_schq = G_QUEUE_INIT;
static GQueue spi0_outq = G_QUEUE_INIT;
static int64_t spi0_last_due, spi0_lvl_stamp, spi0_lvl_due;
static bool spi0_lvl_seen;
static QEMUTimer *spi0_timer;
static bool spi0_cut_stop;      /* plan U.1: the current stop is an SIO cut (a6700-timebase.h): no outbox flush */

/*
 * plan Q (file scope like the P.1 state; no vmstate).  Q.1: the PRSNT net is a level frame (LINE id 2,
 * CP -> AP); the AP's prsnt-out carries the received level (plan R.1: 0 = pulled down until a frame).  Q.3: MEM frames
 * bypass spi0_inq.  The AP keeps its posted stores in spi0_mwq (contiguous stores coalesced, the first
 * store's stamp kept) and sends them only from the stop flush.  A load sends MEM_RD at once and waits
 * in poll() on the socket (SPI0_MEM_WAIT_US, then stop).  The CP queues received stores in spi0_mrq
 * (bounded) and applies each at its stamp on QEMU_CLOCK_VIRTUAL; a stamp at or before the clock fires
 * at resume.  A load served by the CP overlays spi0_mrq in order.  The AP overlays its own spi0_mwq last.
 */
#define SPI0_MEM_MAX         A6700_SPI0_MEM_REC_BYTES /* data bytes per record */
#define SPI0_MEM_QUEUE_MAX   65536                  /* records per queue (plan Q.3 bound) */
#define SPI0_MEM_WAIT_US     (10 * G_USEC_PER_SEC)  /* host budget of one load answer [A] */
#define SPI0_MEM_HDR         12                     /* plan AM: MEM_WR/MEM_RD body {u64 addr, u32 n} */
#define SPI0_MEM_RD_MAX      A6700_SPI0_MEM_RD_MAX  /* load size per frame, both directions (plan AO: forward DMA reads too) */

/* plan AM: the kinds of a posted-store record: a store, or one doorbell pulse (addr = the line id). */
enum { SPI0_REC_STORE, SPI0_REC_LINE };

typedef struct Spi0MemRec {
    int64_t stamp;
    uint64_t addr;
    uint32_t len;
    uint8_t kind;
    uint8_t data[SPI0_MEM_MAX];
} Spi0MemRec;

enum { SPI0_RX_OK, SPI0_RX_TIMEOUT, SPI0_RX_CLOSED };

static bool spi0_prsnt_on;              /* pcie-prsnt-net (plan Q.1) */
static bool spi0_mem_on;                /* pcie-mem-link (plan Q.3): HELLO version 3, plan AM: version 4 */
static bool spi0_mem_dead;              /* a fail-stop was requested: later memory accesses refuse */
/* forward (AP -> CP) and reverse (CP -> AP) counters; each process has one role, so each uses its own pair */
static uint64_t spi0_mem_wr_tx, spi0_mem_wr_rx, spi0_mem_applied, spi0_mem_rd;
static uint64_t spi0_mem_rev_wr_tx, spi0_mem_rev_wr_rx, spi0_mem_rev_applied, spi0_mem_rev_rd;
static uint32_t spi0_mem_logged;
static int64_t spi0_mem_last_stamp;
static GQueue spi0_mwq = G_QUEUE_INIT;  /* posted stores and pulses not yet sent (AP forward, CP reverse) */
static int64_t spi0_mem_tx_stamp;       /* the last stamp put into spi0_mwq */

/*
 * The stamp of a new posted record. Under parallel time each vCPU reads its own local clock, and a timer
 * (the timed DMA chunk engine) reads the round's global clock. So two records enqueued in this order can
 * carry decreasing clocks. Enqueue order is the bus order of one requester, so the stamp is clamped to
 * the previous one. The shift is at most one parallel-time round (10 us) [A], and the receiver keeps its
 * strict in-order check.
 */
static int64_t spi0_mem_next_stamp(void)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (now < spi0_mem_tx_stamp) {
        now = spi0_mem_tx_stamp;
    }
    spi0_mem_tx_stamp = now;
    return now;
}
static GQueue spi0_mrq = G_QUEUE_INIT;  /* received posted stores and pulses not yet applied */
static QEMUTimer *spi0_mem_timer;
static bool spi0_rd_waiting, spi0_rd_got;
static uint32_t spi0_rd_status, spi0_rd_len;
static uint8_t spi0_rd_buf[SPI0_MEM_RD_MAX];
/* plan AM doorbell pulses: out[id - 3] (3 AP->CP 290, 4 AP->CP 289 on the CP; 5 and 6 on the AP: P17.4, P17.3) */
static qemu_irq spi0_bell_out[4];
static int spi0_bell_last[4];           /* the last level of each sender pin (reset: low, not a toggle) */
static A6700Spi0RevFn spi0_rev_fn;      /* the AP machine's reverse check (a6700_spi0_set_rev_check) */
static void *spi0_rev_opaque;

static uint8_t spi0_version(void)
{
    if (spi0_mem_on) {
        return A6700_SPI0_LINK_VERSION_MEM;
    }
    return spi0_bapply ? A6700_SPI0_LINK_VERSION_STAMPED : A6700_SPI0_LINK_VERSION;
}

static bool spi0_level_frame(uint8_t type)
{
    return type == A6700_SPI0_LINK_LINE || type == A6700_SPI0_LINK_SCU;
}

static bool spi0_stamped(uint8_t type)
{
    return type != A6700_SPI0_LINK_HELLO && type != A6700_SPI0_LINK_ERROR;
}

static Spi0Frame *spi0_frame_new(uint8_t type, const uint8_t *p, uint32_t len)
{
    Spi0Frame *f = g_malloc(sizeof(*f) + len);

    f->type = type;
    f->level = spi0_level_frame(type);
    f->off = 0;
    f->len = len;
    f->stamp = 0;
    f->due = 0;
    if (len) {
        memcpy(f->body, p, len);
    }
    return f;
}

struct A6700Spi0State {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    qemu_irq irq;
    qemu_irq line_out;
    qemu_irq prsnt_out;        /* plan Q.1 AP: the CP's PRSNT net (plan R.1: direct, no inverter) */
    qemu_irq cpoff_out;        /* AP: the CP's XPOWEROFF net (LINE id 7) */
    CharBackend chr;
    uint32_t role;

    /* PL022 registers and FIFOs (migrated) */
    uint32_t cr0, cr1, cpsr, imsc, ris, dmacr;
    uint16_t tx[SPI0_FIFO];
    uint32_t tx_head, tx_len;
    uint16_t rx[SPI0_FIFO];
    uint32_t rx_head, rx_len;
    uint32_t last_tx;
    uint32_t inflight;

    /* link endpoint (not migrated: snapshots are blocked while a chardev is attached) */
    bool connected, hello_sent, hello_rx, failed;
    uint8_t rxbuf[SPI0_HDR + SPI0_MAX_PAYLOAD];
    uint32_t rxbuf_len;
    int remote_level;
    int local_level;
    int prsnt_remote;          /* plan Q.1 AP: the CP's PRSNT level (0 until a frame, plan R.1) */
    int local_prsnt;           /* plan Q.1 CP: the PRSNT level this side drives (0 until driven, plan R.1) */
    int cpoff_remote;          /* AP: the CP's XPOWEROFF level (0 until a frame) */
    int local_cpoff;           /* CP: the XPOWEROFF level this side drives */
    int sync_max;              /* -1: no SYNC pending */
    uint32_t discard;          /* words of an XFER sent before a reset, dropped on return */
    uint32_t overruns, xfers, words, logged, cfg_logged;
    bool nopeer_logged, disabled_logged, dma_logged, lbm_logged, wrong_mode_logged;
    QEMUBH *flush_bh;
    A6700Spi0ScuFn scu_fn;
    void *scu_opaque;
    Error *blocker;
};

static const uint8_t spi0_id[8] = { 0x22, 0x10, 0x04, 0x00, 0x0d, 0xf0, 0x05, 0xb1 };

static const char *spi0_side(A6700Spi0State *s)
{
    return s->role == A6700_SPI0_ROLE_MASTER ? "AP master" : "CP slave";
}

static bool spi0_greeted(A6700Spi0State *s)
{
    return s->connected && s->hello_rx && !s->failed;
}

static bool spi0_slave_on_bus(A6700Spi0State *s)
{
    return (s->cr1 & (SPI0_CR1_SSE | SPI0_CR1_MS)) == (SPI0_CR1_SSE | SPI0_CR1_MS);
}

static bool spi0_master_on(A6700Spi0State *s)
{
    return (s->cr1 & (SPI0_CR1_SSE | SPI0_CR1_MS)) == SPI0_CR1_SSE;
}

static void spi0_update_irq(A6700Spi0State *s)
{
    uint32_t ris = s->ris & (SPI0_INT_ROR | SPI0_INT_RT);

    if (s->rx_len >= SPI0_FIFO / 2) {
        ris |= SPI0_INT_RX;
    }
    if (s->tx_len <= SPI0_FIFO / 2) {
        ris |= SPI0_INT_TX;
    }
    s->ris = ris;
    qemu_set_irq(s->irq, (s->ris & s->imsc) != 0);
}

static void spi0_rx_push(A6700Spi0State *s, uint16_t w)
{
    if (s->rx_len == SPI0_FIFO) {
        s->ris |= SPI0_INT_ROR;
        s->overruns++;
        if (s->overruns <= SPI0_LOG_MAX) {
            error_printf("a6700-spi0 (%s): RX FIFO overrun, word 0x%04x dropped (#%u)\n",
                         spi0_side(s), w, s->overruns);
        }
        return;
    }
    s->rx[(s->rx_head + s->rx_len) % SPI0_FIFO] = w;
    s->rx_len++;
}

static uint16_t spi0_tx_pop(A6700Spi0State *s)
{
    uint16_t w = s->tx[s->tx_head];

    s->tx_head = (s->tx_head + 1) % SPI0_FIFO;
    s->tx_len--;
    return w;
}

/* ------------------------------------------------------------------ link output */

static void spi0_fail(A6700Spi0State *s, const char *why);
static void spi0_handle(A6700Spi0State *s, uint8_t type, const uint8_t *p, uint32_t len);
static void spi0_drain(A6700Spi0State *s, int64_t limit);
static void spi0_parse(A6700Spi0State *s);
static void spi0_mem_drain(A6700Spi0State *s, int64_t limit);
static void spi0_mem_flush(A6700Spi0State *s);

/* plan AM: a frame that does not fit the payload limit is a named stop of the link, never a silent drop. */
static void spi0_refuse_oversize(A6700Spi0State *s, uint8_t type, uint32_t len)
{
    error_printf("a6700-spi0 (%s): frame type 0x%02x of %u payload bytes exceeds %u: LINK-REFUSE\n",
                 spi0_side(s), type, len, SPI0_MAX_PAYLOAD);
    spi0_fail(s, "oversize frame (a payload above SPI0_MAX_PAYLOAD)");
}

/* Writes one frame; a stamped frame (spi0-boundary-apply) carries the sender stamp first. */
static void spi0_write(A6700Spi0State *s, uint8_t type, int64_t stamp, const uint8_t *body,
                       uint32_t len)
{
    uint8_t frame[SPI0_HDR + SPI0_MAX_PAYLOAD];
    uint32_t n = 0;

    if (spi0_bapply && spi0_stamped(type)) {
        stq_le_p(frame + SPI0_HDR, stamp);
        n = SPI0_STAMP;
    }
    if (n + len > SPI0_MAX_PAYLOAD) {
        spi0_refuse_oversize(s, type, n + len);
        return;
    }
    frame[0] = A6700_SPI0_LINK_MAGIC;
    frame[1] = type;
    stw_le_p(frame + 2, n + len);
    if (len) {
        memcpy(frame + SPI0_HDR + n, body, len);
    }
    if (qemu_chr_fe_write_all(&s->chr, frame, SPI0_HDR + n + len) != (int)(SPI0_HDR + n + len)) {
        error_printf("a6700-spi0 (%s): link write failed (type 0x%02x)\n", spi0_side(s), type);
    } else if (type == A6700_SPI0_LINK_MEM_WR || type == A6700_SPI0_LINK_MEM_LINE) {
        if (s->role == A6700_SPI0_ROLE_MASTER) {
            spi0_mem_wr_tx++;          /* plan AM: lines count with the stores they are ordered with */
        } else {
            spi0_mem_rev_wr_tx++;
        }
    } else if (!spi0_host_only(type) && !spi0_mem_type(type)) {
        spi0_frames_tx++;
    }
}

static void spi0_send(A6700Spi0State *s, uint8_t type, const uint8_t *body, uint32_t len)
{
    if (!s->connected || s->failed) {
        return;
    }
    if (len > SPI0_MAX_PAYLOAD) {
        spi0_refuse_oversize(s, type, len);
        return;
    }
    if (spi0_bapply && type != A6700_SPI0_LINK_ERROR) {
        /* plan P.1: no send during an epoch; the stop or spi0-apply flush writes it */
        Spi0Frame *f = spi0_frame_new(type, body, len);

        f->stamp = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        g_queue_push_tail(&spi0_outq, f);
        return;
    }
    spi0_write(s, type, 0, body, len);
}

/* The master's bottom half is the send path only with spi0-boundary-apply off. */
static void spi0_kick(A6700Spi0State *s)
{
    if (!spi0_bapply) {
        qemu_bh_schedule(s->flush_bh);
    }
}

static void spi0_send_hello(A6700Spi0State *s)
{
    uint8_t b[4] = { spi0_version(), (uint8_t)s->role, 0, 0 };

    spi0_send(s, A6700_SPI0_LINK_HELLO, b, sizeof(b));
    s->hello_sent = true;
}

static void spi0_send_line(A6700Spi0State *s)
{
    uint8_t b[2] = { s->role == A6700_SPI0_ROLE_MASTER ? 0 : 1, (uint8_t)!!s->local_level };

    if (spi0_greeted(s)) {
        spi0_send(s, A6700_SPI0_LINK_LINE, b, sizeof(b));
    }
}

/* The CP's XPOWEROFF level, a LINE id 7 frame to the AP. */
static void spi0_send_cpoff(A6700Spi0State *s)
{
    uint8_t b[2] = { A6700_SPI0_LINE_CP_OFF, (uint8_t)s->local_cpoff };

    if (s->role == A6700_SPI0_ROLE_SLAVE && spi0_greeted(s)) {
        spi0_send(s, A6700_SPI0_LINK_LINE, b, sizeof(b));
    }
}

/* plan Q.1: the CP's PRSNT net level, a stamped LINE frame on every change and once per HELLO. */
static void spi0_send_prsnt(A6700Spi0State *s)
{
    uint8_t b[2] = { A6700_SPI0_LINE_PRSNT, (uint8_t)s->local_prsnt };

    if (spi0_prsnt_on && s->role == A6700_SPI0_ROLE_SLAVE && spi0_greeted(s)) {
        spi0_send(s, A6700_SPI0_LINK_LINE, b, sizeof(b));
    }
}

static void spi0_fail(A6700Spi0State *s, const char *why)
{
    if (s->failed) {
        return;
    }
    error_printf("a6700-spi0 (%s): LINK-REFUSE %s; no further frame is applied\n",
                 spi0_side(s), why);
    spi0_send(s, A6700_SPI0_LINK_ERROR, (const uint8_t *)why, strlen(why));
    s->failed = true;
}

static void spi0_sync_check(A6700Spi0State *s)
{
    uint8_t b[8];

    if (s->sync_max < 0 || (int)s->rx_len > s->sync_max) {
        return;
    }
    s->sync_max = -1;
    b[0] = s->rx_len;
    b[1] = s->tx_len;
    b[2] = s->cr1;
    b[3] = 0;
    stl_le_p(b + 4, s->overruns);
    spi0_send(s, A6700_SPI0_LINK_SYNC_RESP, b, sizeof(b));
}

/* ------------------------------------------------------------------ master path */

static void spi0_master_flush(void *opaque)
{
    A6700Spi0State *s = opaque;
    uint8_t body[SPI0_FIFO * 2];
    uint32_t n = 0;

    if (s->role != A6700_SPI0_ROLE_MASTER || !s->tx_len || s->inflight) {
        return;
    }
    if (!spi0_master_on(s)) {
        if ((s->cr1 & SPI0_CR1_SSE) && !s->wrong_mode_logged) {
            s->wrong_mode_logged = true;
            error_printf("a6700-spi0 (AP master): CR1 0x%x selects slave mode on the master side "
                         "of the link; words stay queued\n", s->cr1);
        }
        return;
    }
    if (!spi0_greeted(s)) {
        if (!s->nopeer_logged) {
            s->nopeer_logged = true;
            error_printf("a6700-spi0 (AP master): %u word(s) queued but no SPI0 peer is "
                         "connected; they stay in the TX FIFO and BSY stays set\n", s->tx_len);
        }
        return;
    }
    while (s->tx_len) {
        stw_le_p(body + 2 * n, spi0_tx_pop(s));
        n++;
    }
    s->inflight = n;
    s->xfers++;
    s->words += n;
    spi0_send(s, A6700_SPI0_LINK_XFER, body, 2 * n);
    spi0_update_irq(s);
}

static void spi0_master_resp(A6700Spi0State *s, const uint8_t *p, uint32_t n)
{
    if (s->discard && n == s->discard) {
        s->discard = 0;       /* answer to an XFER sent before a device reset */
        return;
    }
    if (n != s->inflight) {
        spi0_fail(s, "XFER_RESP word count differs from the XFER in flight");
        return;
    }
    for (uint32_t i = 0; i < n; i++) {
        spi0_rx_push(s, lduw_le_p(p + 2 * i));
    }
    s->inflight = 0;
    if (s->rx_len) {
        s->ris |= SPI0_INT_RT;   /* [A] transfer ended with data waiting */
    }
    spi0_update_irq(s);
    if (s->tx_len) {
        spi0_kick(s);
    }
}

/* ------------------------------------------------------------------ slave path */

static void spi0_slave_xfer(A6700Spi0State *s, const uint8_t *p, uint32_t n)
{
    uint8_t out[SPI0_MAX_PAYLOAD];
    bool on = spi0_slave_on_bus(s);

    if (!on && !s->disabled_logged) {
        s->disabled_logged = true;
        error_printf("a6700-spi0 (CP slave): master clocked %u word(s) while CR1 = 0x%x (slave "
                     "not enabled): answered 0xFFFF [A undriven MISO], nothing received\n",
                     n, s->cr1);
    }
    for (uint32_t i = 0; i < n; i++) {
        uint16_t w = 0xFFFF;

        if (on) {
            if (s->tx_len) {
                s->last_tx = spi0_tx_pop(s);
            }
            w = s->last_tx;
            spi0_rx_push(s, lduw_le_p(p + 2 * i));
        }
        stw_le_p(out + 2 * i, w);
    }
    s->xfers++;
    s->words += n;
    if (s->logged < SPI0_LOG_MAX) {
        s->logged++;
        error_printf("a6700-spi0 (CP slave): XFER #%u %u word(s), first in 0x%04x out 0x%04x, "
                     "rx %u tx %u\n", s->xfers, n, lduw_le_p(p), lduw_le_p(out), s->rx_len,
                     s->tx_len);
    }
    if (on && s->rx_len) {
        s->ris |= SPI0_INT_RT;   /* [A] */
    }
    spi0_update_irq(s);
    spi0_send(s, A6700_SPI0_LINK_XFER_RESP, out, 2 * n);
    spi0_sync_check(s);
}

/* ------------------------------------------------------------------ boundary apply (plan P.1) */

static void spi0_enqueue(A6700Spi0State *s, uint8_t type, const uint8_t *p, uint32_t len)
{
    if (g_queue_get_length(&spi0_inq) >= SPI0_QUEUE_MAX) {
        error_printf("a6700-spi0 (%s): receive queue full (%u frames) with spi0-boundary-apply\n",
                     spi0_side(s), SPI0_QUEUE_MAX);
        spi0_fail(s, "receive queue overflow");
        return;
    }
    g_queue_push_tail(&spi0_inq, spi0_frame_new(type, p, len));
}

static void spi0_sched_fire(void *opaque)
{
    A6700Spi0State *s = opaque;

    spi0_drain(s, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
}

static void spi0_arm(A6700Spi0State *s)
{
    Spi0Frame *head = g_queue_peek_head(&spi0_schq);

    if (!head) {
        if (spi0_timer) {
            timer_del(spi0_timer);
        }
        return;
    }
    if (!spi0_timer) {
        spi0_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, spi0_sched_fire, s);
    }
    timer_mod(spi0_timer, head->due);
}

/*
 * Applies the scheduled frames due by limit, in order.  A slave XFER applied here queues its reply
 * (no send from the timer); it leaves at the next stop flush.
 */
static void spi0_drain(A6700Spi0State *s, int64_t limit)
{
    Spi0Frame *f;

    while ((f = g_queue_peek_head(&spi0_schq)) && f->due <= limit) {
        g_queue_pop_head(&spi0_schq);
        if (f->level) {
            spi0_pending--;
        }
        if (!s->failed) {
            spi0_handle(s, f->type, f->body + f->off, f->len);
        }
        g_free(f);
    }
    spi0_arm(s);
}

/* Takes one arrived frame at boundary b: applies it when due, otherwise schedules it. */
static void spi0_take(A6700Spi0State *s, Spi0Frame *f, int64_t b)
{
    int64_t due;

    if (!spi0_host_only(f->type)) {
        spi0_frames_rx++;
    }
    if (s->failed) {
        g_free(f);
        return;
    }
    if (spi0_stamped(f->type)) {
        if (f->len < SPI0_STAMP) {
            spi0_fail(s, "frame without a sender stamp (peer without spi0-boundary-apply)");
            g_free(f);
            return;
        }
        f->stamp = (int64_t)ldq_le_p(f->body);
        f->off = SPI0_STAMP;
        f->len -= SPI0_STAMP;
        if (f->stamp < 0 || (!f->level && f->stamp > b) ||
            (f->level && spi0_lvl_seen && f->stamp < spi0_lvl_stamp)) {
            spi0_fail(s, "sender stamp out of order or after the boundary");
            g_free(f);
            return;
        }
    }
    due = b > spi0_last_due ? b : spi0_last_due;
    if (f->level && spi0_lvl_seen && f->stamp - spi0_lvl_stamp <= SPI0_LINK_GAP_NS &&
        spi0_lvl_due + (f->stamp - spi0_lvl_stamp) > due) {
        due = spi0_lvl_due + (f->stamp - spi0_lvl_stamp);
    }
    f->due = due;
    spi0_last_due = due;
    if (f->level) {
        spi0_lvl_seen = true;
        spi0_lvl_stamp = f->stamp;
        spi0_lvl_due = due;
    }
    if (due <= b && g_queue_is_empty(&spi0_schq)) {
        spi0_handle(s, f->type, f->body + f->off, f->len);
        g_free(f);
        return;
    }
    if (f->level) {
        spi0_pending++;
    }
    g_queue_push_tail(&spi0_schq, f);
    spi0_arm(s);
}

/* Sends what the queue holds: stamped at the write for level frames, at the boundary otherwise. */
static void spi0_out_flush(A6700Spi0State *s)
{
    Spi0Frame *f;

    while ((f = g_queue_pop_head(&spi0_outq))) {
        if (s->connected) {
            spi0_write(s, f->type, f->level ? f->stamp : spi0_boundary, f->body, f->len);
        }
        g_free(f);
    }
}

/* The stop flush and the end of spi0-apply: the master's TX FIFO as one XFER, then the queue. */
static void spi0_flush(A6700Spi0State *s)
{
    if (s->role == A6700_SPI0_ROLE_MASTER) {
        spi0_master_flush(s);
    }
    spi0_out_flush(s);
    spi0_mem_flush(s);         /* plan Q.3 / AM: posted stores and pulses leave at the stop only */
}

static void spi0_vm_change(void *opaque, bool running, RunState state)
{
    A6700Spi0State *s = opaque;

    if (!running && spi0_bapply && !spi0_cut_stop) {
        spi0_flush(s);     /* plan U.1: an SIO cut stop keeps the outbox queued (flushed at the next boundary) */
    }
    if (running && spi0_mem_on && s->role == A6700_SPI0_ROLE_SLAVE) {
        spi0_mem_drain(s, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));   /* plan Q.3: stamps before resume fire now */
    }
}

/* A new or closed link starts with empty queues and no level history. */
static void spi0_link_reset(void)
{
    Spi0Frame *f;
    Spi0MemRec *m;

    while ((f = g_queue_pop_head(&spi0_inq))) {
        g_free(f);
    }
    while ((f = g_queue_pop_head(&spi0_schq))) {
        g_free(f);
    }
    while ((f = g_queue_pop_head(&spi0_outq))) {
        g_free(f);
    }
    while ((m = g_queue_pop_head(&spi0_mwq))) {
        g_free(m);
    }
    while ((m = g_queue_pop_head(&spi0_mrq))) {
        g_free(m);
    }
    spi0_pending = 0;
    spi0_last_due = 0;
    spi0_lvl_seen = false;
    spi0_mem_last_stamp = 0;
    spi0_mem_tx_stamp = 0;
    spi0_rd_waiting = spi0_rd_got = false;
    if (spi0_timer) {
        timer_del(spi0_timer);
    }
    if (spi0_mem_timer) {
        timer_del(spi0_mem_timer);
    }
}

/* ------------------------------------------------------------------ memory link (plan Q.3) */

/*
 * Fail-stop of the memory link (SIO style): the VM is stopped through a shutdown request, never
 * with an invented value.  The first report of a process is logged with its reason.
 */
static void spi0_mem_stop(A6700Spi0State *s, const char *why, const char *what)
{
    if (!spi0_mem_dead) {
        error_printf("a6700-spi0 (%s): %s: %s; the VM is stopped\n", spi0_side(s), why, what);
    }
    spi0_mem_dead = true;
    qemu_system_shutdown_request(SHUTDOWN_CAUSE_HOST_ERROR);
}

/* plan AM: both roles may send and receive the memory link (the peer's role decides the direction). */
static bool spi0_mem_ready(A6700Spi0State *s)
{
    return spi0_mem_on && spi0_greeted(s);
}

/* plan Q.2/Q.3: n bytes at a CP local address that are RAM (not ROM, not MMIO, not unmapped). */
static bool spi0_mem_ram_any(uint64_t addr, uint32_t n);

static bool spi0_mem_ram_ok(uint64_t addr, uint32_t n)
{
    if (addr >> 32) {
        return false;
    }
    return spi0_mem_ram_any(addr, n);
}

/* plan AM: the same RAM test at any physical address (the AP's DRAM is at PA 0x4_xxxxxxxx). */
static bool spi0_mem_ram_any(uint64_t addr, uint32_t n)
{
    hwaddr xlat, len = n;
    MemoryRegion *mr;

    mr = address_space_translate(&address_space_memory, addr, &xlat, &len, false,
                                 MEMTXATTRS_UNSPECIFIED);
    return memory_region_is_ram(mr) && !memory_region_is_rom(mr) &&
           !memory_region_is_romd(mr) && len >= n;
}

/* Overlays the bytes of the records in queue order on buf (the bytes at addr, n long). */
static void spi0_mem_overlay(GQueue *q, uint64_t addr, uint8_t *buf, uint32_t n)
{
    GList *l;

    for (l = q->head; l; l = l->next) {
        Spi0MemRec *r = l->data;
        uint64_t lo = MAX(addr, r->addr);
        uint64_t hi = MIN(addr + n, r->addr + r->len);
        uint64_t x;

        if (r->kind == SPI0_REC_LINE) {
            continue;                       /* a pulse carries a line id, not bytes */
        }
        for (x = lo; x < hi; x++) {
            buf[x - addr] = r->data[x - r->addr];
        }
    }
}

/* plan AM: the doorbell pulse on one output (0-1-0 at the receiver's input, as the AP and CP bell models). */
static void spi0_pulse(qemu_irq irq)
{
    qemu_set_irq(irq, 0);
    qemu_set_irq(irq, 1);
    qemu_set_irq(irq, 0);
}

/* CP: applies one received forward record at its stamp; a store outside RAM is dropped as UR, logged. */
static void spi0_mem_apply(Spi0MemRec *r)
{
    if (r->kind == SPI0_REC_LINE) {
        spi0_pulse(spi0_bell_out[r->addr - A6700_SPI0_LINE_AP_P18_9]);
        spi0_mem_applied++;
        return;
    }
    if (!spi0_mem_ram_ok(r->addr, r->len)) {
        if (spi0_mem_logged < SPI0_LOG_MAX) {
            spi0_mem_logged++;
            error_printf("a6700-spi0 (CP slave): posted store of %u byte(s) at 0x%08x is not RAM: "
                         "dropped as unsupported request (plan Q.2)\n", r->len, (uint32_t)r->addr);
        }
    } else {
        address_space_write(&address_space_memory, r->addr, MEMTXATTRS_UNSPECIFIED, r->data,
                            r->len);
    }
    spi0_mem_applied++;
}

/*
 * plan AM: AP, applies one reverse record (a CP store or pulse) at the AP's boundary.  The AP machine checks
 * the bus address (0x8_xxxxxxxx = AP PA 0x4_xxxxxxxx, AP-owned ring words refused); anything else, and any
 * address outside AP DRAM, fails closed (the VM stops, named).
 */
static void spi0_rev_apply(A6700Spi0State *s, Spi0MemRec *r)
{
    uint64_t pa = 0;
    const char *why;

    if (r->kind == SPI0_REC_LINE) {
        spi0_pulse(spi0_bell_out[r->addr - A6700_SPI0_LINE_AP_P18_9]);
        spi0_mem_rev_applied++;
        return;
    }
    why = spi0_rev_fn ? spi0_rev_fn(spi0_rev_opaque, r->addr, r->len, true, &pa) : "no AP reverse check";
    if (!why && !spi0_mem_ram_any(pa, r->len)) {
        why = "store outside AP DRAM (fail closed)";
    }
    if (why) {
        error_printf("a6700-spi0 (AP master): refused CP store of %u byte(s) at bus 0x%" PRIx64 " (AP PA 0x%"
                     PRIx64 ", stamp %" PRId64 " ns)\n", r->len, r->addr, pa, r->stamp);
        spi0_mem_stop(s, "pcie-mem-reverse", why);
        return;
    }
    address_space_write(&address_space_memory, pa, MEMTXATTRS_UNSPECIFIED, r->data, r->len);
    spi0_mem_rev_applied++;
}

static void spi0_mem_arm(A6700Spi0State *s);

/*
 * Applies the queued records due by limit, in queue (stamp) order, then re-arms the timer.  The CP (slave)
 * applies its received forward records at their stamps; the AP (master) applies all of the CP's reverse records
 * at its boundary (spi0-apply), in stamp order, with no timer.
 */
static void spi0_mem_drain(A6700Spi0State *s, int64_t limit)
{
    Spi0MemRec *r;

    while ((r = g_queue_peek_head(&spi0_mrq)) && r->stamp <= limit) {
        g_queue_pop_head(&spi0_mrq);
        if (s->role == A6700_SPI0_ROLE_MASTER) {
            spi0_rev_apply(s, r);
        } else {
            spi0_mem_apply(r);
        }
        g_free(r);
        if (spi0_mem_dead) {
            break;
        }
    }
    if (s->role == A6700_SPI0_ROLE_SLAVE) {
        spi0_mem_arm(s);
    }
}

static void spi0_mem_fire(void *opaque)
{
    A6700Spi0State *s = opaque;

    spi0_mem_drain(s, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
}

static void spi0_mem_arm(A6700Spi0State *s)
{
    Spi0MemRec *head = g_queue_peek_head(&spi0_mrq);

    if (!head) {
        if (spi0_mem_timer) {
            timer_del(spi0_mem_timer);
        }
        return;
    }
    if (!spi0_mem_timer) {
        spi0_mem_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, spi0_mem_fire, s);
    }
    timer_mod(spi0_mem_timer, head->stamp);
}

/*
 * A posted store (kind SPI0_REC_STORE, n bytes at addr) or a doorbell pulse (SPI0_REC_LINE, addr = the line id)
 * arrived.  The CP (slave) queues forward records until its stamps; the AP (master) queues the CP's reverse
 * records until its boundary.  Arrival while the receiving side runs is a named stop (plan Q.4, plan AM).
 */
static void spi0_mem_rx(A6700Spi0State *s, int64_t stamp, uint8_t kind, uint64_t addr, const uint8_t *data,
                        uint32_t n)
{
    bool master = s->role == A6700_SPI0_ROLE_MASTER;
    Spi0MemRec *r;

    if (runstate_is_running()) {
        spi0_mem_stop(s, "pcie-mem-unstaggered",
                      master ? "CP store or pulse arrived while the AP runs (plan AM: reverse link)"
                             : "posted store arrived while the CP runs (plan Q.4)");
        return;
    }
    if (stamp < spi0_mem_last_stamp) {
        spi0_fail(s, "MEM sender stamp out of order");
        return;
    }
    if (g_queue_get_length(&spi0_mrq) >= SPI0_MEM_QUEUE_MAX) {
        spi0_mem_stop(s, "pcie-mem-overflow", "the received store queue is full (plan Q.3)");
        return;
    }
    r = g_malloc(sizeof(*r));
    r->stamp = stamp;
    r->addr = addr;
    r->len = n;
    r->kind = kind;
    if (n) {
        memcpy(r->data, data, n);
    }
    g_queue_push_tail(&spi0_mrq, r);
    spi0_mem_last_stamp = stamp;
    if (master) {
        spi0_mem_rev_wr_rx++;
    } else {
        spi0_mem_wr_rx++;
        spi0_mem_arm(s);
    }
}

/*
 * CP: a load, answered at once from the paused CP (no queueing).  RAM only; the stored bytes that are
 * still queued overlay the memory (plan Q.3).  A running CP refuses, and the AP stops.
 */
static void (*spi0_mem_fill)(uint64_t addr, uint32_t n);

/* The CP machine draws what it has not drawn yet before a load from the other end reads it. */
void a6700_spi0_set_mem_fill(void (*fill)(uint64_t addr, uint32_t n))
{
    spi0_mem_fill = fill;
}

/* Whether a load over the memory link can be sent from this end (the AP, peer greeted, pcie-mem-link on). */
bool a6700_spi0_mem_peer(DeviceState *dev)
{
    A6700Spi0State *s = A6700_SPI0(dev);

    return !spi0_mem_dead && spi0_mem_ready(s) && s->role == A6700_SPI0_ROLE_MASTER;
}

static void spi0_mem_answer(A6700Spi0State *s, uint64_t addr, uint32_t n)
{
    uint8_t out[4 + SPI0_MEM_RD_MAX];
    uint32_t status = A6700_SPI0_MEM_OK;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (runstate_is_running()) {
        status = A6700_SPI0_MEM_UNSTAGGERED;
        error_printf("a6700-spi0 (CP slave): load of %u byte(s) at 0x%08x while the CP runs: "
                     "refused (pcie-mem-unstaggered, plan Q.4)\n", n, (uint32_t)addr);
    } else if (!spi0_mem_ram_ok(addr, n)) {
        status = A6700_SPI0_MEM_UR;
        if (spi0_mem_logged < SPI0_LOG_MAX) {
            spi0_mem_logged++;
            error_printf("a6700-spi0 (CP slave): load of %u byte(s) at 0x%08x is not RAM: "
                         "completed with all ones (unsupported request, plan Q.2)\n", n,
                         (uint32_t)addr);
        }
    } else {
        if (spi0_mem_fill) {
            spi0_mem_fill(addr, n);
        }
        address_space_read(&address_space_memory, addr, MEMTXATTRS_UNSPECIFIED, out + 4, n);
        spi0_mem_overlay(&spi0_mrq, addr, out + 4, n);
    }
    stl_le_p(out, status);
    spi0_write(s, A6700_SPI0_LINK_MEM_RD_RESP, now, out,
               status == A6700_SPI0_MEM_OK ? 4 + n : 4);
    spi0_mem_rd++;
}

/*
 * plan AM: the AP answers a CP load from the paused AP (no queueing).  The AP's RAM, with the CP's reverse
 * stores that are still queued overlaying it in order.  A running AP, a bus address outside the rule or an
 * address outside AP DRAM is refused; the AP stops too (fail closed), and the CP stops on the refusal.
 */
static void spi0_mem_answer_rev(A6700Spi0State *s, uint64_t bus, uint32_t n)
{
    uint8_t out[4 + A6700_SPI0_MEM_RD_REV_MAX];
    uint32_t status = A6700_SPI0_MEM_OK;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    const char *why = NULL;
    uint64_t pa = 0;

    if (runstate_is_running()) {
        status = A6700_SPI0_MEM_UNSTAGGERED;
        error_printf("a6700-spi0 (AP master): CP load of %u byte(s) at 0x%" PRIx64 " while the AP runs: "
                     "refused (pcie-mem-unstaggered, plan AM)\n", n, bus);
    } else {
        why = spi0_rev_fn ? spi0_rev_fn(spi0_rev_opaque, bus, n, false, &pa) : "no AP reverse check";
        if (!why && !spi0_mem_ram_any(pa, n)) {
            why = "load outside AP DRAM (fail closed)";
        }
        if (why) {
            status = A6700_SPI0_MEM_FAIL;
            error_printf("a6700-spi0 (AP master): refused CP load of %u byte(s) at bus 0x%" PRIx64
                         " (AP PA 0x%" PRIx64 ")\n", n, bus, pa);
            spi0_mem_stop(s, "pcie-mem-reverse", why);
        } else {
            address_space_read(&address_space_memory, pa, MEMTXATTRS_UNSPECIFIED, out + 4, n);
            spi0_mem_overlay(&spi0_mrq, bus, out + 4, n);
        }
    }
    stl_le_p(out, status);
    spi0_write(s, A6700_SPI0_LINK_MEM_RD_RESP, now, out,
               status == A6700_SPI0_MEM_OK ? 4 + n : 4);
    spi0_mem_rev_rd++;
}

/* A memory-link frame (MEM_WR, MEM_RD, MEM_RD_RESP): stamped; applied on arrival, never via spi0_inq. */
static void spi0_mem_frame(A6700Spi0State *s, uint8_t type, const uint8_t *p, uint32_t len)
{
    bool master = s->role == A6700_SPI0_ROLE_MASTER;
    const uint8_t *b;
    uint32_t n;

    if (!s->hello_rx) {
        spi0_fail(s, "frame before HELLO");
        return;
    }
    if (!spi0_mem_on) {
        spi0_fail(s, "MEM frame without pcie-mem-link");
        return;
    }
    if (len < SPI0_STAMP) {
        spi0_fail(s, "MEM frame without a sender stamp");
        return;
    }
    b = p + SPI0_STAMP;
    n = len - SPI0_STAMP;
    switch (type) {
    case A6700_SPI0_LINK_MEM_WR:
        if (n < SPI0_MEM_HDR + 1 || n - SPI0_MEM_HDR > SPI0_MEM_MAX || ldl_le_p(b + 8) != n - SPI0_MEM_HDR) {
            spi0_fail(s, "MEM_WR length");
            return;
        }
        spi0_mem_rx(s, (int64_t)ldq_le_p(p), SPI0_REC_STORE, ldq_le_p(b), b + SPI0_MEM_HDR,
                    n - SPI0_MEM_HDR);
        return;
    case A6700_SPI0_LINK_MEM_LINE:
        /* plan AM: AP -> CP ids 3 and 4, CP -> AP ids 5 and 6; a pulse for the other side is refused */
        if (n != 4 || b[1] || b[2] || b[3] || (master ? b[0] < 5 : b[0] > 4) || b[0] < 3 || b[0] > 6) {
            spi0_fail(s, "MEM_LINE id or direction");
            return;
        }
        spi0_mem_rx(s, (int64_t)ldq_le_p(p), SPI0_REC_LINE, b[0], NULL, 0);
        return;
    case A6700_SPI0_LINK_MEM_RD:
        if (n != SPI0_MEM_HDR || ldl_le_p(b + 8) == 0 ||
            ldl_le_p(b + 8) > SPI0_MEM_RD_MAX) {
            spi0_fail(s, "MEM_RD length or size");
            return;
        }
        if (master) {
            spi0_mem_answer_rev(s, ldq_le_p(b), ldl_le_p(b + 8));    /* plan AM: the CP reads AP DRAM */
        } else {
            spi0_mem_answer(s, ldq_le_p(b), ldl_le_p(b + 8));
        }
        return;
    case A6700_SPI0_LINK_MEM_RD_RESP:
        if (!spi0_rd_waiting || n < 4 || n - 4 > sizeof(spi0_rd_buf)) {
            spi0_fail(s, "unexpected MEM_RD_RESP");
            return;
        }
        spi0_rd_status = ldl_le_p(b);
        spi0_rd_len = n - 4;
        memcpy(spi0_rd_buf, b + 4, spi0_rd_len);
        spi0_rd_got = true;     /* the waiting load takes it; the parser stops here */
        return;
    default:
        spi0_fail(s, "unknown memory-link frame");
        return;
    }
}

/*
 * AP: waits for the MEM_RD_RESP in poll() on the socket, parsing what arrives in order (other frames
 * are queued as usual).  Bounded by deadline; the caller stops the VM on a failure.
 */
static int spi0_mem_wait(A6700Spi0State *s, int64_t deadline)
{
    SocketChardev *sc = SOCKET_CHARDEV(qemu_chr_fe_get_driver(&s->chr));

    for (;;) {
        GPollFD pfd;
        int64_t left;
        int ready;
        Error *err = NULL;
        ssize_t n;

        spi0_parse(s);
        if (spi0_rd_got) {
            return SPI0_RX_OK;
        }
        if (s->failed || !sc->ioc) {
            return SPI0_RX_CLOSED;
        }
        left = deadline - g_get_monotonic_time();
        if (left <= 0) {
            return SPI0_RX_TIMEOUT;
        }
        pfd.fd = QIO_CHANNEL_SOCKET(sc->ioc)->fd;
        pfd.events = G_IO_IN;
        ready = qemu_poll_ns(&pfd, 1, left * 1000);
        if (ready == 0) {
            return SPI0_RX_TIMEOUT;
        }
        if (ready < 0) {
            return SPI0_RX_CLOSED;
        }
        n = qio_channel_read(sc->ioc, (char *)s->rxbuf + s->rxbuf_len,
                             sizeof(s->rxbuf) - s->rxbuf_len, &err);
        if (n == QIO_CHANNEL_ERR_BLOCK) {
            error_free(err);
            continue;
        }
        if (n <= 0) {
            error_free(err);
            return SPI0_RX_CLOSED;
        }
        s->rxbuf_len += n;
    }
}

/*
 * The stop flush sends the posted stores and pulses, each with its own sender stamp (plan Q.3 outbox rule;
 * plan AM: the AP's forward records and the CP's reverse ones, the same way).
 */
static void spi0_mem_flush(A6700Spi0State *s)
{
    Spi0MemRec *r;
    uint8_t body[SPI0_MEM_HDR + SPI0_MEM_MAX];

    while ((r = g_queue_pop_head(&spi0_mwq))) {
        if (s->connected && !s->failed) {
            if (r->kind == SPI0_REC_LINE) {
                memset(body, 0, 4);
                body[0] = (uint8_t)r->addr;
                spi0_write(s, A6700_SPI0_LINK_MEM_LINE, r->stamp, body, 4);
            } else {
                stq_le_p(body, r->addr);
                stl_le_p(body + 8, r->len);
                memcpy(body + SPI0_MEM_HDR, r->data, r->len);
                spi0_write(s, A6700_SPI0_LINK_MEM_WR, r->stamp, body, SPI0_MEM_HDR + r->len);
            }
        }
        g_free(r);
    }
}

/* ------------------------------------------------------------------ link input */

static void spi0_frame(A6700Spi0State *s, uint8_t type, const uint8_t *p, uint32_t len)
{
    if (spi0_mem_type(type)) {
        spi0_mem_frame(s, type, p, len);
        return;
    }
    if (spi0_bapply) {
        spi0_enqueue(s, type, p, len);
        return;
    }
    if (!spi0_host_only(type)) {
        spi0_frames_rx++;
    }
    spi0_handle(s, type, p, len);
}

/* Applies one received frame (on arrival, or taken by spi0-apply with spi0-boundary-apply). */
static void spi0_handle(A6700Spi0State *s, uint8_t type, const uint8_t *p, uint32_t len)
{
    bool master = s->role == A6700_SPI0_ROLE_MASTER;

    if (type == A6700_SPI0_LINK_ERROR) {
        error_printf("a6700-spi0 (%s): peer ERROR: %.*s; link closed\n", spi0_side(s),
                     (int)len, (const char *)p);
        s->failed = true;
        return;
    }
    if (type == A6700_SPI0_LINK_HELLO) {
        uint8_t want = master ? A6700_SPI0_ROLE_SLAVE : A6700_SPI0_ROLE_MASTER;

        if (len == 4 && spi0_mem_on && p[0] == 3) {
            /* plan AM: a Q.3 peer has no reverse MEM frames and no doorbell lines; refused, never adapted */
            spi0_fail(s, "peer speaks HELLO version 3 (plan Q.3 link); this build needs version 4 (plan AM)");
            return;
        }
        if (len != 4 || p[0] != spi0_version() || p[1] != want || s->hello_rx) {
            spi0_fail(s, "HELLO version/role/length or a second HELLO");
            return;
        }
        s->hello_rx = true;
        if (!s->hello_sent) {
            spi0_send_hello(s);
        }
        error_printf("a6700-spi0 (%s): link open (peer role %u)\n", spi0_side(s), p[1]);
        if (spi0_mem_on) {
            /* plan AM: the two known differences of the reverse link, logged once per link (E6700048) */
            error_printf("a6700-spi0 (%s): AP-CP link v4 [A]: the CP's reverse stores and pulses apply at the AP's "
                         "next boundary, and the CP's loads are answered by the paused AP (both bounded by one "
                         "quantum, known difference)\n", spi0_side(s));
        }
        spi0_send_line(s);
        spi0_send_prsnt(s);
        if (s->local_cpoff) {
            spi0_send_cpoff(s);         /* driven before the link opened; the peer assumes 0 */
        }
        if (master) {
            spi0_kick(s);
        }
        return;
    }
    if (!s->hello_rx) {
        spi0_fail(s, "frame before HELLO");
        return;
    }
    switch (type) {
    case A6700_SPI0_LINK_XFER:
        if (master || !len || (len & 1)) {
            spi0_fail(s, "XFER direction or length");
            return;
        }
        spi0_slave_xfer(s, p, len / 2);
        return;
    case A6700_SPI0_LINK_XFER_RESP:
        if (!master || (len & 1)) {
            spi0_fail(s, "XFER_RESP direction or length");
            return;
        }
        spi0_master_resp(s, p, len / 2);
        return;
    case A6700_SPI0_LINK_LINE:
        if (len == 2 && p[0] == A6700_SPI0_LINE_CP_OFF && p[1] <= 1 && master) {
            s->cpoff_remote = p[1];
            qemu_set_irq(s->cpoff_out, s->cpoff_remote);
            error_printf("a6700-spi0 (%s): peer XPOWEROFF -> %u\n", spi0_side(s), p[1]);
            return;
        }
        if (len == 2 && p[0] == A6700_SPI0_LINE_PRSNT && p[1] <= 1 && master && spi0_prsnt_on) {
            /* plan Q.1 (R.1): the CP's PRSNT net (CP -> AP), direct to P17.7 */
            s->prsnt_remote = p[1];
            qemu_set_irq(s->prsnt_out, s->prsnt_remote);
            if (s->logged < SPI0_LOG_MAX) {
                s->logged++;
                error_printf("a6700-spi0 (%s): peer PRSNT -> %u\n", spi0_side(s), p[1]);
            }
            return;
        }
        if (len != 2 || p[0] != (master ? 1 : 0) || p[1] > 1) {
            spi0_fail(s, "LINE id/direction/level");
            return;
        }
        s->remote_level = p[1];
        qemu_set_irq(s->line_out, s->remote_level);
        if (s->logged < SPI0_LOG_MAX) {
            s->logged++;
            error_printf("a6700-spi0 (%s): peer %s -> %u\n", spi0_side(s),
                         master ? "ACK" : "REQ", p[1]);
        }
        return;
    case A6700_SPI0_LINK_SCU:
        if (master || len != 8) {
            spi0_fail(s, "SCU direction or length");
            return;
        }
        if (!s->scu_fn) {
            error_printf("a6700-spi0 (CP slave): SCU +0x%x <- 0x%x arrived; no handler on this "
                         "machine, ignored\n", ldl_le_p(p), ldl_le_p(p + 4));
            return;
        }
        s->scu_fn(s->scu_opaque, ldl_le_p(p), ldl_le_p(p + 4));
        return;
    case A6700_SPI0_LINK_SYNC:
        if (master || len != 4) {
            spi0_fail(s, "SYNC direction or length");
            return;
        }
        s->sync_max = p[0];
        spi0_sync_check(s);
        return;
    default:
        spi0_fail(s, "unknown frame type");
        return;
    }
}

static int spi0_can_read(void *opaque)
{
    A6700Spi0State *s = opaque;

    return s->failed ? 0 : (int)(sizeof(s->rxbuf) - s->rxbuf_len);
}

/*
 * Parses the complete frames in rxbuf in arrival order.  A load waiting for its MEM_RD_RESP stops the
 * parse after that frame (plan Q.3); the rest stays buffered for spi0_parse again.
 */
static void spi0_parse(A6700Spi0State *s)
{
    uint32_t off = 0;

    while (!s->failed && !spi0_rd_got && s->rxbuf_len - off >= SPI0_HDR) {
        const uint8_t *h = s->rxbuf + off;
        uint32_t len = lduw_le_p(h + 2);

        if (h[0] != A6700_SPI0_LINK_MAGIC || len > SPI0_MAX_PAYLOAD) {
            spi0_fail(s, "bad frame magic or length");
            break;
        }
        if (s->rxbuf_len - off < SPI0_HDR + len) {
            break;
        }
        spi0_frame(s, h[1], h + SPI0_HDR, len);
        off += SPI0_HDR + len;
    }
    memmove(s->rxbuf, s->rxbuf + off, s->rxbuf_len - off);
    s->rxbuf_len -= off;
}

static void spi0_read(void *opaque, const uint8_t *buf, int size)
{
    A6700Spi0State *s = opaque;

    if (s->failed || size <= 0 || (uint32_t)size > sizeof(s->rxbuf) - s->rxbuf_len) {
        return;
    }
    memcpy(s->rxbuf + s->rxbuf_len, buf, size);
    s->rxbuf_len += size;
    spi0_parse(s);
}

static void spi0_event(void *opaque, QEMUChrEvent event)
{
    A6700Spi0State *s = opaque;

    if (event == CHR_EVENT_OPENED) {
        s->connected = true;
        s->hello_sent = s->hello_rx = s->failed = false;
        s->rxbuf_len = 0;
        s->sync_max = -1;
        spi0_link_reset();
        error_printf("a6700-spi0 (%s): chardev connected\n", spi0_side(s));
        if (s->role == A6700_SPI0_ROLE_MASTER) {
            spi0_send_hello(s);
        }
    } else if (event == CHR_EVENT_CLOSED) {
        s->connected = false;
        s->hello_rx = false;
        spi0_link_reset();
        error_printf("a6700-spi0 (%s): chardev closed%s; peer line reads 1 again [A]\n",
                     spi0_side(s), s->inflight ? " with an XFER in flight (BSY stays set)" : "");
        s->remote_level = 1;
        qemu_set_irq(s->line_out, 1);
        s->prsnt_remote = 0;                 /* plan R.1: no peer drives the net, so it is pulled down */
        qemu_set_irq(s->prsnt_out, 0);
        s->cpoff_remote = 0;
        qemu_set_irq(s->cpoff_out, 0);
    }
}

/* ------------------------------------------------------------------ registers */

static uint64_t spi0_reg_read(void *opaque, hwaddr off, unsigned size)
{
    A6700Spi0State *s = opaque;
    uint32_t v = 0;

    switch (off) {
    case 0x00: v = s->cr0; break;
    case 0x04: v = s->cr1; break;
    case 0x08:
        if (s->rx_len) {
            v = s->rx[s->rx_head];
            s->rx_head = (s->rx_head + 1) % SPI0_FIFO;
            s->rx_len--;
            spi0_update_irq(s);
            spi0_sync_check(s);
        }
        break;
    case 0x0C:
        v = (s->tx_len == 0 ? SPI0_SR_TFE : 0) | (s->tx_len < SPI0_FIFO ? SPI0_SR_TNF : 0) |
            (s->rx_len ? SPI0_SR_RNE : 0) | (s->rx_len == SPI0_FIFO ? SPI0_SR_RFF : 0);
        if (s->tx_len || (s->role == A6700_SPI0_ROLE_MASTER && s->inflight)) {
            v |= SPI0_SR_BSY;
        }
        break;
    case 0x10: v = s->cpsr; break;
    case 0x14: v = s->imsc; break;
    case 0x18: v = s->ris; break;
    case 0x1C: v = s->ris & s->imsc; break;
    case 0x24: v = s->dmacr; break;
    default:
        if (off >= 0xFE0 && off < 0x1000) {
            v = spi0_id[(off - 0xFE0) >> 2];
        } else {
            qemu_log_mask(LOG_GUEST_ERROR, "a6700-spi0: read of unknown offset 0x%x\n",
                          (unsigned)off);
        }
        break;
    }
    return v;
}

static void spi0_reg_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    A6700Spi0State *s = opaque;
    uint32_t v = (uint32_t)val & 0xFFFF;

    if ((off == 0x00 || off == 0x04 || off == 0x10 || off == 0x14 || off == 0x24) &&
        s->cfg_logged < SPI0_LOG_MAX) {
        s->cfg_logged++;    /* configuration writes are rare: log the first ones (receipts) */
        error_printf("a6700-spi0 (%s): config +0x%02x <- 0x%04x\n", spi0_side(s), (unsigned)off, v);
    }
    switch (off) {
    case 0x00:
        s->cr0 = v;
        break;
    case 0x04:
        s->cr1 = v & 0xF;
        if ((s->cr1 & SPI0_CR1_LBM) && !s->lbm_logged) {
            s->lbm_logged = true;
            error_printf("a6700-spi0 (%s): loopback (CR1.LBM) is not modelled\n", spi0_side(s));
        }
        if (s->role == A6700_SPI0_ROLE_SLAVE && (s->cr1 & SPI0_CR1_SSE) &&
            !(s->cr1 & SPI0_CR1_MS) && !s->wrong_mode_logged) {
            s->wrong_mode_logged = true;
            error_printf("a6700-spi0 (CP slave): CR1 0x%x selects master mode on the slave side "
                         "of the link; TX words stay queued\n", s->cr1);
        }
        spi0_kick(s);
        break;
    case 0x08:
        if (s->tx_len == SPI0_FIFO) {
            qemu_log_mask(LOG_GUEST_ERROR, "a6700-spi0: DR write 0x%x with a full TX FIFO "
                          "dropped\n", v);
            break;
        }
        s->tx[(s->tx_head + s->tx_len) % SPI0_FIFO] = v;
        s->tx_len++;
        if (s->role == A6700_SPI0_ROLE_MASTER) {
            spi0_kick(s);
        }
        break;
    case 0x10:
        s->cpsr = v & 0xFF;
        break;
    case 0x14:
        s->imsc = v & 0xF;
        break;
    case 0x20:
        s->ris &= ~(v & (SPI0_INT_ROR | SPI0_INT_RT));
        break;
    case 0x24:
        s->dmacr = v & 3;
        if (s->dmacr && !s->dma_logged) {
            s->dma_logged = true;
            error_printf("a6700-spi0 (%s): DMACR 0x%x: DMA requests are not modelled\n",
                         spi0_side(s), s->dmacr);
        }
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "a6700-spi0: write 0x%x to read-only/unknown offset "
                      "0x%x ignored\n", v, (unsigned)off);
        return;
    }
    spi0_update_irq(s);
}

static const MemoryRegionOps spi0_ops = {
    .read = spi0_reg_read,
    .write = spi0_reg_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 2, .max_access_size = 4 },
    .impl = { .min_access_size = 2, .max_access_size = 4 },
};

/* ------------------------------------------------------------------ public API */

void a6700_spi0_set_scu_handler(DeviceState *dev, A6700Spi0ScuFn fn, void *opaque)
{
    A6700Spi0State *s = A6700_SPI0(dev);

    s->scu_fn = fn;
    s->scu_opaque = opaque;
}

void a6700_spi0_send_scu(DeviceState *dev, uint32_t offset, uint32_t value)
{
    A6700Spi0State *s = A6700_SPI0(dev);
    uint8_t b[8];

    if (!spi0_greeted(s)) {
        error_printf("a6700-spi0 (AP master): SCU +0x%x <- 0x%x not forwarded: no SPI0 peer "
                     "connected\n", offset, value);
        return;
    }
    stl_le_p(b, offset);
    stl_le_p(b + 4, value);
    spi0_send(s, A6700_SPI0_LINK_SCU, b, sizeof(b));
    error_printf("a6700-spi0 (AP master): SCU +0x%x <- 0x%x forwarded to the CP\n", offset, value);
}

void a6700_spi0_redrive(DeviceState *dev)
{
    A6700Spi0State *s = A6700_SPI0(dev);

    qemu_set_irq(s->line_out, s->remote_level);
}

void a6700_spi0_frame_counts(uint64_t *tx, uint64_t *rx)
{
    *tx = spi0_frames_tx;
    *rx = spi0_frames_rx;
}

void a6700_spi0_set_boundary_apply(bool on)
{
    spi0_bapply = on;
}

void a6700_spi0_note_boundary(int64_t ns)
{
    spi0_boundary = ns;
    spi0_cut_stop = false;     /* a full boundary: the stop that follows flushes the outbox */
}

/* plan U.1.2: the timebase is about to stop at an SIO cut inside the epoch (no boundary, no outbox flush). */
void a6700_spi0_note_cut(void)
{
    spi0_cut_stop = true;
}

bool a6700_spi0_queue_counts(uint64_t *queued, uint64_t *pending)
{
    if (!spi0_bapply) {
        return false;
    }
    *queued = g_queue_get_length(&spi0_inq);
    *pending = spi0_pending;
    return true;
}

const char *a6700_spi0_apply(DeviceState *dev)
{
    A6700Spi0State *s = A6700_SPI0(dev);
    Spi0Frame *f;

    if (!spi0_bapply) {
        return "spi0-boundary-apply is off on this SPI0 link";
    }
    if (runstate_is_running()) {
        return "refused while the VM runs (apply at a paused boundary)";
    }
    spi0_drain(s, spi0_boundary);
    while ((f = g_queue_pop_head(&spi0_inq))) {
        spi0_take(s, f, spi0_boundary);
    }
    if (s->role == A6700_SPI0_ROLE_MASTER) {
        /*
         * plan AM: the CP's reverse stores and pulses, in stamp order.  All of them: each comes from the CP's run up
         * to this boundary (the CP is paused), and the store of its last instruction can carry a stamp a few ns past
         * the boundary (icount stop grain), which a limit at the boundary would never take.
         */
        spi0_mem_drain(s, INT64_MAX);
    }
    spi0_flush(s);
    return NULL;
}

void a6700_spi0_set_prsnt(bool on)
{
    spi0_prsnt_on = on;
}

void a6700_spi0_set_mem_link(bool on)
{
    spi0_mem_on = on;
}

int a6700_spi0_prsnt_level(DeviceState *dev)
{
    return A6700_SPI0(dev)->local_prsnt;
}

/*
 * plan AC.1: free records in the AP posted-store queue.  The DW eDMA asks before it hands out a MEM chunk.
 */
uint32_t a6700_spi0_mem_free(void)
{
    return SPI0_MEM_QUEUE_MAX - g_queue_get_length(&spi0_mwq);
}

/*
 * plan Q.3 AP store: queued with the AP guest stamp (contiguous stores of one epoch coalesced, the first
 * store's stamp kept), sent at the stop.  No peer or a stopped link: fail-stop, false.
 */
static bool spi0_mem_store(A6700Spi0State *s, uint64_t addr, uint64_t data, unsigned size)
{
    Spi0MemRec *r = g_queue_peek_tail(&spi0_mwq);
    unsigned i;

    if (!r || r->kind != SPI0_REC_STORE || r->addr + r->len != addr || r->len + size > SPI0_MEM_MAX) {
        if (g_queue_get_length(&spi0_mwq) >= SPI0_MEM_QUEUE_MAX) {
            spi0_mem_stop(s, "pcie-mem-overflow", "the posted-store queue is full (plan Q.3)");
            return false;
        }
        r = g_malloc(sizeof(*r));
        r->stamp = spi0_mem_next_stamp();
        r->addr = addr;
        r->len = 0;
        r->kind = SPI0_REC_STORE;
        g_queue_push_tail(&spi0_mwq, r);
    }
    for (i = 0; i < size; i++) {
        r->data[r->len + i] = (uint8_t)(data >> (8 * i));
    }
    r->len += size;
    return true;
}

bool a6700_spi0_mem_write(DeviceState *dev, uint64_t addr, uint64_t data, unsigned size)
{
    A6700Spi0State *s = A6700_SPI0(dev);

    if (spi0_mem_dead) {
        return false;
    }
    if (!spi0_mem_ready(s) || s->role != A6700_SPI0_ROLE_MASTER) {
        spi0_mem_stop(s, "pcie-mem-nopeer", "a store with no SPI0 peer or pcie-mem-link off (plan Q.3)");
        return false;
    }
    return spi0_mem_store(s, addr, data, size);
}

/*
 * plan AM reverse store (CP side): the CP's bus address 0x8_xxxxxxxx.  Any other high word fails closed here,
 * where the source and the pc are known; the AP checks the ring words and the AP DRAM range when it applies.
 */
bool a6700_spi0_mem_write_rev(DeviceState *dev, uint64_t bus, uint64_t data, unsigned size, const char *src,
                              uint64_t pc)
{
    A6700Spi0State *s = A6700_SPI0(dev);
    char what[192];

    if (spi0_mem_dead) {
        return false;
    }
    if (!spi0_mem_ready(s) || s->role != A6700_SPI0_ROLE_SLAVE) {
        spi0_mem_stop(s, "pcie-mem-nopeer", "a reverse store with no SPI0 peer or pcie-mem-link off (plan AM)");
        return false;
    }
    if ((bus >> 32) != 0x8) {
        g_snprintf(what, sizeof(what), "store of %u byte(s) at 0x%" PRIx64 " from %s pc 0x%" PRIx64
                   ": bus high word is not 0x8 (reverse rule: 0x8_xxxxxxxx = AP PA 0x4_xxxxxxxx)",
                   size, bus, src, pc);
        spi0_mem_stop(s, "pcie-mem-reverse-address", what);
        return false;
    }
    return spi0_mem_store(s, bus, data, size);
}

/*
 * plan Q.3 AP load: MEM_RD sent at once from the vCPU; the paused CP answers from its chardev handler.
 * The AP's queued stores overlay the answer last (PCIe order).  true: *data holds the value (an
 * unsupported request reads all ones); false: the VM is stopped, no value is produced.
 */
/*
 * plan Q.3 / AM: one load request on the link (MEM_RD {u64 addr, u32 n}) and its answer in spi0_rd_status and
 * spi0_rd_buf.  peer names the answering side in a stop.  false: the VM is stopped (named), no value.
 */
static bool spi0_rd_request(A6700Spi0State *s, uint64_t addr, uint32_t n, const char *peer)
{
    uint8_t body[SPI0_MEM_HDR];
    int64_t deadline;
    int rc;

    stq_le_p(body, addr);
    stl_le_p(body + 8, n);
    spi0_rd_got = false;
    spi0_rd_waiting = true;
    spi0_write(s, A6700_SPI0_LINK_MEM_RD, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), body, sizeof(body));
    deadline = g_get_monotonic_time() + SPI0_MEM_WAIT_US;
    rc = spi0_mem_wait(s, deadline);
    spi0_rd_waiting = false;
    if (rc == SPI0_RX_TIMEOUT) {
        char what[64];

        g_snprintf(what, sizeof(what), "the %s did not answer a load within 10 s (host safety)", peer);
        spi0_mem_stop(s, "pcie-mem-timeout", what);
        return false;
    }
    if (rc != SPI0_RX_OK) {
        spi0_mem_stop(s, "pcie-mem-peer-closed", "the SPI0 peer closed or refused during a load");
        return false;
    }
    spi0_rd_got = false;
    spi0_parse(s);          /* frames that followed the answer */
    return true;
}

/*
 * plan AO (G2): one DMA load of n bytes (at most A6700_SPI0_MEM_RD_MAX) in one frame, the AP's queued stores
 * overlaying the answer.  A UR answer (the CP address is not RAM) is reported to the caller, which sets its error
 * bit: a DMA never takes all ones as data.  Every other refusal is a named stop of the VM.
 */
int a6700_spi0_mem_read_buf(DeviceState *dev, uint64_t addr, uint32_t n, uint8_t *buf)
{
    A6700Spi0State *s = A6700_SPI0(dev);

    if (spi0_mem_dead) {
        return A6700_SPI0_RD_STOP;
    }
    if (!spi0_mem_ready(s) || s->role != A6700_SPI0_ROLE_MASTER) {
        spi0_mem_stop(s, "pcie-mem-nopeer", "a load with no SPI0 peer or pcie-mem-link off (plan Q.3)");
        return A6700_SPI0_RD_STOP;
    }
    if (n == 0 || n > SPI0_MEM_RD_MAX) {
        spi0_mem_stop(s, "pcie-mem-refuse", "a load outside 1..4096 bytes per frame (plan AO)");
        return A6700_SPI0_RD_STOP;
    }
    spi0_mem_rd++;
    if (!spi0_rd_request(s, addr, n, "CP")) {
        return A6700_SPI0_RD_STOP;
    }
    switch (spi0_rd_status) {
    case A6700_SPI0_MEM_OK:
        if (spi0_rd_len != n) {
            spi0_mem_stop(s, "pcie-mem-refuse", "MEM_RD_RESP length differs from the load");
            return A6700_SPI0_RD_STOP;
        }
        memcpy(buf, spi0_rd_buf, n);
        spi0_mem_overlay(&spi0_mwq, addr, buf, n);
        return A6700_SPI0_RD_OK;
    case A6700_SPI0_MEM_UR:
        return A6700_SPI0_RD_UR;
    case A6700_SPI0_MEM_UNSTAGGERED:
        spi0_mem_stop(s, "pcie-mem-unstaggered", "a load while the CP runs: the epochs are not staggered (plan Q.4)");
        return A6700_SPI0_RD_STOP;
    default:
        spi0_mem_stop(s, "pcie-mem-refuse", "MEM_RD_RESP with an unknown status");
        return A6700_SPI0_RD_STOP;
    }
}

/* A CPU load (at most 8 bytes, the outbound aperture): an unsupported request reads all ones [I]. */
bool a6700_spi0_mem_read(DeviceState *dev, uint64_t addr, unsigned size, uint64_t *data)
{
    uint8_t buf[8];

    if (size == 0 || size > sizeof(buf)) {
        spi0_mem_stop(A6700_SPI0(dev), "pcie-mem-refuse", "a CPU load outside 1..8 bytes");
        return false;
    }
    switch (a6700_spi0_mem_read_buf(dev, addr, size, buf)) {
    case A6700_SPI0_RD_OK:
        *data = ldn_le_p(buf, size);
        return true;
    case A6700_SPI0_RD_UR:
        *data = MAKE_64BIT_MASK(0, size * 8);
        return true;
    default:
        return false;
    }
}

/*
 * plan AM reverse load (CP side): n bytes (at most A6700_SPI0_MEM_RD_REV_MAX) from the AP's DRAM at the
 * CP's bus address; the paused AP answers.  The CP's own unsent reverse stores overlay the answer (PCIe order).
 */
bool a6700_spi0_mem_read_rev(DeviceState *dev, uint64_t bus, uint32_t n, uint8_t *buf, const char *src,
                             uint64_t pc)
{
    A6700Spi0State *s = A6700_SPI0(dev);
    char what[192];

    if (spi0_mem_dead) {
        return false;
    }
    if (!spi0_mem_ready(s) || s->role != A6700_SPI0_ROLE_SLAVE) {
        spi0_mem_stop(s, "pcie-mem-nopeer", "a reverse load with no SPI0 peer or pcie-mem-link off (plan AM)");
        return false;
    }
    if ((bus >> 32) != 0x8) {
        g_snprintf(what, sizeof(what), "load of %u byte(s) at 0x%" PRIx64 " from %s pc 0x%" PRIx64
                   ": bus high word is not 0x8 (reverse rule: 0x8_xxxxxxxx = AP PA 0x4_xxxxxxxx)",
                   n, bus, src, pc);
        spi0_mem_stop(s, "pcie-mem-reverse-address", what);
        return false;
    }
    if (n == 0 || n > A6700_SPI0_MEM_RD_REV_MAX) {
        g_snprintf(what, sizeof(what), "load of %u byte(s) at 0x%" PRIx64 " from %s pc 0x%" PRIx64
                   ": outside 1..%u bytes per frame", n, bus, src, pc, A6700_SPI0_MEM_RD_REV_MAX);
        spi0_mem_stop(s, "pcie-mem-reverse", what);
        return false;
    }
    spi0_mem_rev_rd++;
    if (!spi0_rd_request(s, bus, n, "AP")) {
        return false;
    }
    switch (spi0_rd_status) {
    case A6700_SPI0_MEM_OK:
        if (spi0_rd_len != n) {
            spi0_mem_stop(s, "pcie-mem-refuse", "reverse MEM_RD_RESP length differs from the load");
            return false;
        }
        memcpy(buf, spi0_rd_buf, n);
        spi0_mem_overlay(&spi0_mwq, bus, buf, n);
        return true;
    case A6700_SPI0_MEM_UNSTAGGERED:
        spi0_mem_stop(s, "pcie-mem-unstaggered",
                      "a reverse load while the AP runs: the epochs are not staggered (plan AM)");
        return false;
    case A6700_SPI0_MEM_FAIL:
        spi0_mem_stop(s, "pcie-mem-reverse", "the AP refused the reverse load (fail closed, plan AM)");
        return false;
    default:
        spi0_mem_stop(s, "pcie-mem-refuse", "reverse MEM_RD_RESP with an unexpected status (plan AM)");
        return false;
    }
}

/* plan AO: a named fail-stop raised by the machine (the CP's DMAC pull abort), as the stops of the link itself. */
void a6700_spi0_mem_fail(DeviceState *dev, const char *why, const char *what)
{
    spi0_mem_stop(A6700_SPI0(dev), why, what);
}

/* plan AM: the AP machine's reverse check (a6700_spi0_set_rev_check); a process has one SPI0 endpoint. */
void a6700_spi0_set_rev_check(DeviceState *dev, A6700Spi0RevFn fn, void *opaque)
{
    (void)dev;
    spi0_rev_fn = fn;
    spi0_rev_opaque = opaque;
}

/*
 * plan Q.3 / AM counters for the boundary JSON.  Both pairs are written by both roles (a role's zeros are
 * the other role's counters): wr_tx/wr_rx and rd are the forward (AP -> CP) pair, rev_wr_tx/rev_wr_rx and rev_rd
 * the reverse pair; applied and pending count the records each side applies at its boundary (forward: CP at
 * the stamps; reverse: AP at its boundary).
 */
char *a6700_spi0_mem_json(DeviceState *dev)
{
    A6700Spi0State *s = A6700_SPI0(dev);
    bool master = s->role == A6700_SPI0_ROLE_MASTER;

    return g_strdup_printf("\"pcie_mem\":{\"wr_tx\":%" PRIu64 ",\"wr_rx\":%" PRIu64 ",\"wr_applied\":%" PRIu64
                           ",\"wr_pending\":%u,\"rd\":%" PRIu64 ",\"rev_wr_tx\":%" PRIu64
                           ",\"rev_wr_rx\":%" PRIu64 ",\"rev_applied\":%" PRIu64 ",\"rev_pending\":%u,"
                           "\"rev_rd\":%" PRIu64 "}",
                           spi0_mem_wr_tx, spi0_mem_wr_rx, spi0_mem_applied,
                           master ? 0 : g_queue_get_length(&spi0_mrq), spi0_mem_rd,
                           spi0_mem_rev_wr_tx, spi0_mem_rev_wr_rx, spi0_mem_rev_applied,
                           master ? g_queue_get_length(&spi0_mrq) : 0, spi0_mem_rev_rd);
}

void a6700_spi0_mem_counts(uint64_t v[6], uint64_t *rev_pending, int32_t *prsnt)
{
    v[0] = spi0_mem_wr_tx;
    v[1] = spi0_mem_wr_rx;
    v[2] = spi0_mem_rd;
    v[3] = spi0_mem_rev_wr_tx;
    v[4] = spi0_mem_rev_wr_rx;
    v[5] = spi0_mem_rev_rd;
    *rev_pending = spi0_self && spi0_self->role == A6700_SPI0_ROLE_MASTER ? g_queue_get_length(&spi0_mrq) : 0;
    *prsnt = spi0_self ? spi0_self->local_prsnt : 0;
}

/* ------------------------------------------------------------------ device */

static void spi0_line_in(void *opaque, int n, int level)
{
    A6700Spi0State *s = opaque;

    if (s->local_level == !!level) {
        return;
    }
    s->local_level = !!level;
    spi0_send_line(s);
}

/* plan Q.1 CP (plan R.1 net): the PRSNT level of P0.21 (0 while the CP does not drive it high). */
static void spi0_prsnt_in(void *opaque, int n, int level)
{
    A6700Spi0State *s = opaque;

    if (s->local_prsnt == !!level) {
        return;
    }
    s->local_prsnt = !!level;
    spi0_send_prsnt(s);
}

/* CP: its XPOWEROFF output (P1.3 as driven); every change is a LINE id 7 frame to the AP */
static void spi0_cpoff_in(void *opaque, int n, int level)
{
    A6700Spi0State *s = opaque;

    if (s->local_cpoff == !!level) {
        return;
    }
    s->local_cpoff = !!level;
    spi0_send_cpoff(s);
}

/*
 * plan AM doorbell: every level change of a sender pin is one MEM_LINE pulse, stamped now and queued with the
 * stores (a pulse never coalesces with a store).  in 0 = AP P18.9 (id 3), 1 = AP P18.8 (id 4), 2 = CP P18.3
 * (id 5), 3 = CP P18.2 (id 6).  A pin wired to the other side is a named stop (fail closed).
 */
static void spi0_bell_in(void *opaque, int n, int level)
{
    A6700Spi0State *s = opaque;
    Spi0MemRec *r;

    if (!!level == spi0_bell_last[n] || spi0_mem_dead) {
        spi0_bell_last[n] = !!level;
        return;
    }
    spi0_bell_last[n] = !!level;
    if ((s->role == A6700_SPI0_ROLE_MASTER) != (n < 2)) {
        spi0_mem_stop(s, "pcie-mem-line", "a doorbell pin is wired to the other side of the link (plan AM)");
        return;
    }
    if (!spi0_mem_ready(s)) {
        spi0_mem_stop(s, "pcie-mem-nopeer", "a doorbell pulse with no SPI0 peer or pcie-mem-link off (plan AM)");
        return;
    }
    if (g_queue_get_length(&spi0_mwq) >= SPI0_MEM_QUEUE_MAX) {
        spi0_mem_stop(s, "pcie-mem-overflow", "the posted-store queue is full (plan AM)");
        return;
    }
    r = g_malloc0(sizeof(*r));
    r->stamp = spi0_mem_next_stamp();
    r->addr = A6700_SPI0_LINE_AP_P18_9 + n;
    r->kind = SPI0_REC_LINE;
    g_queue_push_tail(&spi0_mwq, r);
}

static void spi0_reset(DeviceState *dev)
{
    A6700Spi0State *s = A6700_SPI0(dev);

    s->cr0 = s->cr1 = s->cpsr = s->imsc = s->ris = s->dmacr = 0;
    s->tx_head = s->tx_len = s->rx_head = s->rx_len = 0;
    s->last_tx = 0xFFFF;
    if (s->inflight) {
        s->discard = s->inflight;
    }
    s->inflight = 0;
    s->sync_max = -1;
    /* the peer keeps driving its line across our reset (created after the GPIO block) */
    qemu_set_irq(s->line_out, s->remote_level);
    qemu_set_irq(s->prsnt_out, s->prsnt_remote);
    qemu_set_irq(s->cpoff_out, s->cpoff_remote);
    spi0_update_irq(s);
}

static void spi0_realize(DeviceState *dev, Error **errp)
{
    A6700Spi0State *s = A6700_SPI0(dev);

    spi0_self = s;

    if (s->role != A6700_SPI0_ROLE_MASTER && s->role != A6700_SPI0_ROLE_SLAVE) {
        error_setg(errp, "a6700-spi0: role must be 1 (master) or 2 (slave)");
        return;
    }
    if (spi0_mem_on && qemu_chr_fe_backend_connected(&s->chr) &&
        !object_dynamic_cast(OBJECT(qemu_chr_fe_get_driver(&s->chr)), TYPE_CHARDEV_SOCKET)) {
        error_setg(errp, "a6700-spi0: pcie-mem-link needs a socket chardev (poll on its fd, plan Q.3)");
        return;
    }
    s->remote_level = 1;
    s->local_level = 1;
    s->prsnt_remote = 0;                     /* plan R.1: pulled down until a frame / the CP's drive */
    s->local_prsnt = 0;
    s->cpoff_remote = 0;
    s->local_cpoff = 0;
    s->sync_max = -1;
    s->last_tx = 0xFFFF;
    s->flush_bh = qemu_bh_new(spi0_master_flush, s);
    qemu_add_vm_change_state_handler(spi0_vm_change, s);
    if (qemu_chr_fe_backend_connected(&s->chr)) {
        qemu_chr_fe_set_handlers(&s->chr, spi0_can_read, spi0_read, spi0_event, NULL, s,
                                 NULL, true);
        error_setg(&s->blocker, "a6700-spi0: the SPI0 link endpoint state is not migrated");
        if (migrate_add_blocker(&s->blocker, errp) < 0) {
            return;
        }
    }
}

static void spi0_init(Object *obj)
{
    A6700Spi0State *s = A6700_SPI0(obj);

    memory_region_init_io(&s->iomem, obj, &spi0_ops, s, TYPE_A6700_SPI0, 0x1000);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    qdev_init_gpio_in_named(DEVICE(obj), spi0_line_in, "line-in", 1);
    qdev_init_gpio_out_named(DEVICE(obj), &s->line_out, "line-out", 1);
    qdev_init_gpio_in_named(DEVICE(obj), spi0_prsnt_in, "prsnt-in", 1);
    qdev_init_gpio_out_named(DEVICE(obj), &s->prsnt_out, "prsnt-out", 1);
    qdev_init_gpio_in_named(DEVICE(obj), spi0_cpoff_in, "cpoff-in", 1);
    qdev_init_gpio_out_named(DEVICE(obj), &s->cpoff_out, "cpoff-out", 1);
    qdev_init_gpio_in_named(DEVICE(obj), spi0_bell_in, "bell-in", 4);
    qdev_init_gpio_out_named(DEVICE(obj), spi0_bell_out, "bell-out", 4);
}

/* Reject a snapshot whose FIFO indices would index past tx[]/rx[] (fail-closed load). */
static int spi0_post_load(void *opaque, int version_id)
{
    A6700Spi0State *s = opaque;

    if (s->tx_head >= SPI0_FIFO || s->tx_len > SPI0_FIFO ||
        s->rx_head >= SPI0_FIFO || s->rx_len > SPI0_FIFO) {
        return -EINVAL;
    }
    return 0;
}

static const VMStateDescription vmstate_a6700_spi0 = {
    .name = "a6700-spi0",
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = spi0_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(cr0, A6700Spi0State),
        VMSTATE_UINT32(cr1, A6700Spi0State),
        VMSTATE_UINT32(cpsr, A6700Spi0State),
        VMSTATE_UINT32(imsc, A6700Spi0State),
        VMSTATE_UINT32(ris, A6700Spi0State),
        VMSTATE_UINT32(dmacr, A6700Spi0State),
        VMSTATE_UINT16_ARRAY(tx, A6700Spi0State, SPI0_FIFO),
        VMSTATE_UINT32(tx_head, A6700Spi0State),
        VMSTATE_UINT32(tx_len, A6700Spi0State),
        VMSTATE_UINT16_ARRAY(rx, A6700Spi0State, SPI0_FIFO),
        VMSTATE_UINT32(rx_head, A6700Spi0State),
        VMSTATE_UINT32(rx_len, A6700Spi0State),
        VMSTATE_UINT32(last_tx, A6700Spi0State),
        VMSTATE_UINT32(inflight, A6700Spi0State),
        VMSTATE_END_OF_LIST()
    }
};

static const Property spi0_props[] = {
    DEFINE_PROP_CHR("chardev", A6700Spi0State, chr),
    DEFINE_PROP_UINT32("role", A6700Spi0State, role, 0),
};

static void spi0_class_init(ObjectClass *klass, A6700_CLASS_DATA *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Sony a6700 SPI0 (PL022 master/slave + AP<->CP link, opt-in)";
    dc->realize = spi0_realize;
    dc->vmsd = &vmstate_a6700_spi0;
    device_class_set_props(dc, spi0_props);
    device_class_set_legacy_reset(dc, spi0_reset);
}

static const TypeInfo spi0_info = {
    .name          = TYPE_A6700_SPI0,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(A6700Spi0State),
    .instance_init = spi0_init,
    .class_init    = spi0_class_init,
};

static void spi0_register_types(void)
{
    type_register_static(&spi0_info);
}

type_init(spi0_register_types)
