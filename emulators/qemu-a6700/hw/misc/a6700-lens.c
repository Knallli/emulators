/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * ILCE-6700 generic lens, mounted from power-on (sony-a6700-cp cp-lens).  A generic fixed 35 mm
 * F2.8 lens: no field is copied from a real lens.  All addresses below are CP (cpapp-b) code.
 *
 * Wiring [O] unless marked:
 *   - LENS_XDETECT P17.21 low = lens on the mount (the machine leaves it low with cp-lens).
 *   - Power-up handshake 0x40029C: the CP drives P5.7 and waits for P17.22 to follow, drives P3.3
 *     and waits for P3.2, drops P5.7 and waits for P17.22 = 0.  P11.22 is the lens drive power;
 *     when it goes off (power-off 0x400600 then waits for P3.2 = 0) the lens releases its lines.
 *   - After the handshake P17.22 frames the lens's transmissions; its fall is the CS interrupt
 *     (INTID 0x136) on which the CP reads how far the RX DMA got and arms the next one.
 *   - UART PL011 0xF1001000 moved by the PL080 (a6700-pl080.c): receive on request line 9, transmit
 *     on request line 8 (words).  The UART itself stays QEMU's pl011 (its FIFOs stay empty).
 * Frames and replies: a6700-lens-proto.h.
 * [A] reply times and edge delays.
 */
#include "qemu/osdep.h"
#include "../arm/a6700-qemu-compat.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "qemu/error-report.h"
#include "qemu/timer.h"
#include "exec/memory.h"
#include "exec/address-spaces.h"
#include "system/reset.h"
#include "a6700-lens.h"
#include "a6700-lens-proto.h"
#include "a6700-pl080.h"
#include "../arm/a6700-ckpt.h"    /* state sections and arena of the boot checkpoint: after the QEMU headers */
#include "../arm/a6700-snap.h"

#define LENS_BYTE_NS      13334     /* [A] 10 bit times at 750 kbaud; the lens record offers no other baud */
#define LENS_EDGE_NS      100000    /* [A] handshake line response */
#define LENS_REPLY_NS     200000    /* [A] from the end of the CP's frame to the lens's CS */
#define LENS_QUEUE        4

#define LINE_TX           8         /* PL080 request lines of the lens UART */
#define LINE_RX           9

typedef struct A6700Lens {
    /* pins as the CP drives them */
    bool p5_7, p3_3, p11_22;
    bool comm;                  /* handshake done: P17.22 frames lens transmissions */
    A6700LensProto proto;
    /* replies waiting for the wire */
    uint8_t q[LENS_QUEUE][LENS_FRAME_MAX];
    uint16_t qlen[LENS_QUEUE];
    uint8_t qhead, qcount;
    bool sending;               /* P17.22 high for q[qhead] */
    uint32_t nwarn;
    /* host handles */
    qemu_irq cs_body;           /* P17.22 */
    qemu_irq data_in;           /* P3.2 */
    QEMUTimer *t_cs, *t_data, *t_tx, *t_rx;
} A6700Lens;

static A6700Lens lens;

#define lens_warn(...) do {                                   \
        if (lens.nwarn < 8) {                                 \
            lens.nwarn++;                                     \
            error_printf("a6700-lens: " __VA_ARGS__);         \
        }                                                     \
    } while (0)

static int64_t lens_now(void)
{
    return qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
}

/* A complete frame from the CP: queue the lens's answer for the wire. */
static void lens_receive(const uint8_t *f, unsigned n)
{
    unsigned slot = (lens.qhead + lens.qcount) % LENS_QUEUE;
    uint8_t unknown;
    int len;

    if (lens.qcount == LENS_QUEUE) {
        lens_warn("reply queue full, frame from the CP dropped\n");
        return;
    }
    len = a6700_lens_reply(&lens.proto, f, n, lens.q[slot], &unknown);
    if (len < 0) {
        lens_warn("bad frame from the CP (%u bytes)\n", n);
        return;
    }
    if (unknown) {
        lens_warn("item 0x%02x from the CP is not modelled\n", unknown);
    }
    if ((f[3] & 7) == 2 && f[5] == 1) {     /* the CP starts the lens up: rare, a retry shows here */
        lens_warn("start-up at %" PRId64 " ms\n", lens_now() / 1000000);
    }
    if (!len) {
        return;
    }
    lens.qlen[slot] = len;
    lens.qcount++;
    if (!lens.sending && !timer_pending(lens.t_rx)) {
        timer_mod(lens.t_rx, lens_now() + LENS_REPLY_NS);
    }
}

uint16_t a6700_lens_focus(void)
{
    return lens.proto.focus;
}

/* The body's V (the lens V line): the lens sends its two per-V frames. */
uint16_t a6700_lens_aperture(void)
{
    return lens.proto.av ? lens.proto.av : AV_F2_8;
}

void a6700_lens_vd(bool frame)
{
    uint8_t item;

    a6700_lens_drive(&lens.proto, frame);
    if (lens.comm && lens.qcount < LENS_QUEUE) {
        unsigned slot = (lens.qhead + lens.qcount) % LENS_QUEUE;
        int len = a6700_lens_scan_frame(&lens.proto, lens.q[slot]);

        if (len) {
            lens.qlen[slot] = len;
            lens.qcount++;
        }
    }
    for (item = 0x05; lens.comm && item <= 0x06 && lens.qcount < LENS_QUEUE; item++) {
        unsigned slot = (lens.qhead + lens.qcount) % LENS_QUEUE;
        int len = a6700_lens_vd_frame(&lens.proto, item, lens.q[slot]);

        if (!len) {
            return;
        }
        lens.qlen[slot] = len;
        lens.qcount++;
    }
    if (lens.qcount && !lens.sending && !timer_pending(lens.t_rx)) {
        timer_mod(lens.t_rx, lens_now() + LENS_REPLY_NS);
    }
}

/* TX DMA finished (the time of the bytes on the wire has passed). */
static void lens_tx_done(void *opaque)
{
    int ch = a6700_pl080_channel(LINE_TX, false);
    uint8_t f[LENS_FRAME_MAX], rest[64];
    unsigned n;
    bool read_ok;

    if (ch < 0) {
        return;
    }
    n = MIN(a6700_pl080_left(ch), sizeof(f));
    read_ok = a6700_pl080_move(ch, f, n);
    if (!read_ok) {
        lens_warn("TX source not readable, reply of %u bytes dropped\n", n);
    }
    while (a6700_pl080_left(ch) && a6700_pl080_move(ch, rest, sizeof(rest))) {
        /* more than a frame: the wire takes it, the lens does not read it */
    }
    if (lens.comm && read_ok) {
        lens_receive(f, n);
    }
}

/* A transmit channel was switched on or off. */
static void lens_tx_request(void *opaque)
{
    int ch = a6700_pl080_channel(LINE_TX, false);

    if (ch < 0) {
        timer_del(lens.t_tx);
    } else if (!timer_pending(lens.t_tx)) {
        timer_mod(lens.t_tx, lens_now() + (int64_t)a6700_pl080_left(ch) * LENS_BYTE_NS);
    }
}

/* The lens raises its CS, then writes the frame through the armed RX channel and drops CS. */
static void lens_rx_step(void *opaque)
{
    unsigned len;
    int ch;

    if (!lens.comm || !lens.qcount) {
        return;
    }
    len = lens.qlen[lens.qhead];
    if (!lens.sending) {
        lens.sending = true;
        qemu_set_irq(lens.cs_body, 1);
        timer_mod(lens.t_rx, lens_now() + (int64_t)len * LENS_BYTE_NS);
        return;
    }
    ch = a6700_pl080_channel(LINE_RX, true);
    if (ch >= 0 && len <= a6700_pl080_left(ch)) {
        a6700_pl080_move(ch, lens.q[lens.qhead], len);
    } else {
        lens_warn("RX DMA not armed for a reply of %u bytes\n", len);
    }
    lens.qhead = (lens.qhead + 1) % LENS_QUEUE;
    lens.qcount--;
    lens.sending = false;
    qemu_set_irq(lens.cs_body, 0);
    if (lens.qcount) {
        timer_mod(lens.t_rx, lens_now() + LENS_REPLY_NS);
    }
}

/* Handshake: P17.22 follows P5.7; P3.2 follows P3.3. */
static void lens_cs_edge(void *opaque)
{
    qemu_set_irq(lens.cs_body, lens.p5_7);
    if (!lens.p5_7 && lens.p3_3) {
        lens.comm = true;
    }
}

static void lens_data_edge(void *opaque)
{
    qemu_set_irq(lens.data_in, lens.p3_3);
}

static void lens_power_off(void)
{
    lens.comm = lens.sending = lens.proto.mask_valid = lens.proto.seq_valid = false;
    lens.qcount = 0;
    lens.proto.drive = lens.proto.owed = lens.proto.phase = 0;
    timer_del(lens.t_rx);
    timer_del(lens.t_cs);
    timer_del(lens.t_data);
    qemu_set_irq(lens.cs_body, 0);
    qemu_set_irq(lens.data_in, 0);
}

static void lens_pin(void *opaque, int n, int level)
{
    switch (n) {
    case 0:                     /* P5.7 BODY_CS_LENS */
        lens.p5_7 = level;
        if (!lens.comm) {
            timer_mod(lens.t_cs, lens_now() + LENS_EDGE_NS);
        }
        break;
    case 1:                     /* P3.3, body data line */
        if (!lens.comm) {
            lens.p3_3 = level;
            timer_mod(lens.t_data, lens_now() + LENS_EDGE_NS);
        }
        break;
    case 2:                     /* P11.22 drive power */
        if (lens.p11_22 && !level) {
            lens_power_off();
        }
        lens.p11_22 = level;
        break;
    }
}

static void lens_reset(void *opaque)
{
    lens.p5_7 = lens.p3_3 = lens.p11_22 = false;
    lens.proto.av = AV_F2_8;
    lens.proto.focus = FOCUS_MID;
    lens.qhead = 0;
    timer_del(lens.t_tx);
    lens_power_off();
}

void a6700_lens_create(DeviceState *gpio, bool mf)
{
    static const int outs[] = { 5 * 32 + 7, 3 * 32 + 3, 11 * 32 + 22 };
    A6700SnapBlob *b;
    unsigned i;

    lens.cs_body = qdev_get_gpio_in(gpio, 17 * 32 + 22);
    lens.data_in = qdev_get_gpio_in(gpio, 3 * 32 + 2);
    lens.proto.mf = mf;
    for (i = 0; i < ARRAY_SIZE(outs); i++) {
        qdev_connect_gpio_out_named(gpio, "out", outs[i], qemu_allocate_irq(lens_pin, NULL, i));
    }
    lens.t_cs = timer_new_ns(QEMU_CLOCK_VIRTUAL, lens_cs_edge, NULL);
    lens.t_data = timer_new_ns(QEMU_CLOCK_VIRTUAL, lens_data_edge, NULL);
    lens.t_tx = timer_new_ns(QEMU_CLOCK_VIRTUAL, lens_tx_done, NULL);
    lens.t_rx = timer_new_ns(QEMU_CLOCK_VIRTUAL, lens_rx_step, NULL);
    a6700_pl080_client(LINE_TX, lens_tx_request, NULL);
    b = a6700_snap_register("cp-lens", 0, &lens, sizeof(lens));
    a6700_snap_keep(b, A6700_SNAP_FIELD(A6700Lens, cs_body));
    a6700_snap_keep(b, A6700_SNAP_FIELD(A6700Lens, data_in));
    a6700_snap_keep(b, A6700_SNAP_FIELD(A6700Lens, t_cs));
    a6700_snap_keep(b, A6700_SNAP_FIELD(A6700Lens, t_data));
    a6700_snap_keep(b, A6700_SNAP_FIELD(A6700Lens, t_tx));
    a6700_snap_keep(b, A6700_SNAP_FIELD(A6700Lens, t_rx));
    a6700_snap_timer(b, lens.t_cs);
    a6700_snap_timer(b, lens.t_data);
    a6700_snap_timer(b, lens.t_tx);
    a6700_snap_timer(b, lens.t_rx);
    qemu_register_reset(lens_reset, NULL);
    lens_reset(NULL);
    error_printf("sony-a6700-cp: cp-lens=on: generic lens on the mount (P17.21 low), DMA request lines %u/%u, "
                 "CS P17.22\n", LINE_TX, LINE_RX);
}
