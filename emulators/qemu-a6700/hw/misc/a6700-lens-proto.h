/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Frame layer and replies of the generic ILCE-6700 lens: pure C, also compiled by
 * tests/test_a6700_lens.py.  The device (a6700-lens.c) holds the wiring.  CP (cpapp-b) addresses.
 *
 * Frame (parser 0x3F9700): F0, length u16, type (1 = per V, 2 = sync, 3 = async), sequence,
 * items [id][payload of a length fixed per id and direction, table at 0x11D4E0E], 16-bit byte
 * sum over bytes 1..length-4, 55.
 * Per-V data: the CP sends a 16-byte request mask (item 0x0A, echoed).  The lens then sends a
 * type-1 frame after each V on its own: items 0x05 (mask bits 0..63) and 0x06 (bits 64..127)
 * are the requested blocks in bit order, lengths from the CP tables at [0x10D69A0] and
 * [0x10D69A4] (parsers 0xA7678E, 0xA76810).  [O] its sequence byte must be the CP's V counter
 * at the second per-V event (0xA75C22, about 10 ms after V): 239 wrong V in a row end the
 * connection ("Error count over", 0x3FB31C; limit [0x11E1390]).  The counter runs 0..0xEF
 * (0xA75C22).  [I] the lens takes it from the CP's last per-V frame, plus one.
 * Aperture code [O]: 0x1000 + 256 * Av; the CP turns it into the F-number with the index
 * (code * 3 - 0x2F7F) >> 8 into the table of 10 * F-number at 0xEAA63A (0x8AE72E).
 * [A] the optical values (35 mm, F2.8..F22, focus range and depth) and every field sent as zero.
 */
#ifndef A6700_LENS_PROTO_H
#define A6700_LENS_PROTO_H

#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define LENS_FRAME_MAX    0x220     /* the CP's own limit */
#define AV_F2_8           0x1300
#define AV_F22            0x1900
#define FOCAL_01MM        350
/*
 * [A] The focus range in the lens's own position units, and the focus depth in the same units, both our own round
 * values for one plausible lens.  [O] the CP takes the depth from per-V block 0x42 word 0 and doubles it
 * (0x135D18); its scan depth D is that value times a speed factor of 2 (0x39F130), times a ratio of two F-numbers,
 * and it plans the scan's record spacing as speed code x D / 2.  Without a depth D is 2 and a scan creeps.
 */
#define FOCUS_MIN         0x1380
#define FOCUS_MAX         0x1980
#define FOCUS_MID         0x1680
#define FOCUS_DEPTH       20
#define FOCUS_SPEED       8       /* [A] position units per sensor frame of one unit of the scan speed */
#define FOCUS_STEP        0x30      /* [A] drive per V (moves to a position) */
/*
 * The scan of 0x1F moves at the speed of its command (byte +3 bits 0..5) per sensor frame.  [O] the CP starts a
 * short scan at its position minus (or plus) speed code x depth / 2 (0x9C293C); a full-range scan starts at a limit.
 * FOCUS_SPEED gives about that spacing at the common speed [A].  The unit of time is the sensor frame [I].
 */

typedef struct A6700LensProto {
    uint8_t mask[16];           /* per-V request (item 0x0A) */
    bool mask_valid;
    uint16_t av, focus;
    uint16_t target[2];         /* of the running scan drive */
    uint8_t drive;              /* target being approached + 1; 4: the speed drive of 0x3C; 0: at rest */
    uint16_t step;              /* units per sensor frame of the scan leg */
    int16_t speed;              /* of 0x3C, signed, in 1/16 speed units */
    uint8_t phase;              /* of the scan leg, in per-V block 0x43: 1 first V, 2 running, 3 last */
    uint8_t owed, owed_id;      /* replies due when the drive ends, and their item */
    uint8_t cmd_type, cmd_seq;  /* of the last command frame with a drive */
    bool mf;                    /* the AF/MF switch at MF */
    uint8_t seq;                /* of the CP's last per-V frame */
    bool seq_valid;
} A6700LensProto;

static inline void lens_put16(uint8_t *p, uint16_t v)
{
    p[0] = v;
    p[1] = v >> 8;
}

static inline uint16_t lens_sum(const uint8_t *f, unsigned len)
{
    uint16_t sum = 0;

    for (unsigned i = 1; i < len - 3; i++) {
        sum += f[i];
    }
    return sum;
}

/* Payload of one reply item (without the id); returns its length, -1 for an id the lens has not. */
static int lens_item(A6700LensProto *p, uint8_t id, const uint8_t *tx, uint8_t *out)
{
    switch (id) {
    case 0x03: {                /* the body's per-V drive, no reply item */
        /*
         * [O] payload +3 (and +5, the same) is the aperture code the body wants now: in A mode it ramps to
         * the F-number set, in live view as well.  [A] the lens follows at once.
         */
        uint16_t av = tx[3] | tx[4] << 8;

        if (av >= AV_F2_8 && av <= AV_F22) {
            p->av = av;
        }
        return -1;
    }
    case 0x01: {                /* capability bitmap: bit id-1 */
        /* 0x0D and 0x10 are needed: the CP waits for their replies in start-up (sub-states
         * 0x19, 0x1A) but sends them only to a lens that declares them. */
        /*
         * The CP also stops ("SendingLensNonCommand ID[%d]", 0x3FA950) when one of its modules
         * wants to send a command the lens has not declared: aperture (0x2E, 0x2F) and focus
         * (0x1C..0x1F, 0x3C) are commands of every E-mount lens with these functions.
         */
        static const uint8_t ids[] = { 1, 3, 4, 5, 6, 7, 8, 9, 0x0A, 0x0B, 0x0D, 0x10, 0x16,
                                       0x1C, 0x1D, 0x1E, 0x1F, 0x2E, 0x2F, 0x3C };
        unsigned i;

        memset(out, 0, 32);
        for (i = 0; i < sizeof(ids); i++) {
            out[(ids[i] - 1) / 8] |= 1 << ((ids[i] - 1) % 8);
        }
        return 32;
    }
    case 0x07:                  /* lens record: type 1 [O] (dy-lens 2.x); model id 1 and no baud bits [A] */
        memset(out, 0, 34);
        out[0] = 1;
        out[9] = 1;
        return 34;
    case 0x08:                  /* lens data: aperture range, shortest and longest focal length */
        memset(out, 0, 201);
        /*
         * [O] the CP's exposure side reads the aperture range from its copy of this item
         * (0x1A639EC: id, then payload): 0x3EC218 the widest code at +1, 0x3EC3CC the other end
         * at +3.  With zeros the panel shows F1.0 and the dial leaves the range.
         */
        lens_put16(out + 0, AV_F2_8);
        lens_put16(out + 2, AV_F22);
        /* BCD mm, big-endian at 0x10 and 0x12 [O]; the 35 mm value is [A] */
        out[0x11] = 0x35;
        out[0x13] = 0x35;
        /* [O] bit 0: the lens has an AF/MF switch (0x40141C, struct +0x52) */
        out[0x0D] = 1;
        return 201;
    case 0x09:
        memset(out, 0, 11);
        return 11;
    case 0x0A:                  /* per-V request mask, echoed */
        memcpy(p->mask, tx, 16);
        p->mask_valid = true;
        memcpy(out, tx, 16);
        return 16;
    case 0x0B:
        memset(out, 0, 2);
        return 2;
    case 0x0D:                  /* baud selection, echoed [A] */
        out[0] = tx[0];
        return 1;
    case 0x10:                  /* bit 0 = keep waiting (0xA7A162): ready at once */
    case 0x16:
        out[0] = 0;
        return 1;
    /*
     * [O] reply item lengths from the CP's table (0x11D4E0E, third column, with the id byte).
     * 0x1F, the scan drive (built at 0xA2ECF2): flags, sequence, two more flag bytes, then two focus
     * positions (u16), then speed bytes [U].  [I] drive to the scan's start and on to its end
     * (0x9C293C: flags 2 = from just above the current position down to the lower limit, flags 6 = from
     * just below it up to the upper limit; 0x9C243E rates the speed by the room towards that limit).  0x1C (no
     * payload) stops it.  [I] 0x1D moves to the position in its first two bytes and is answered
     * the same way ([O] sent after a scan).  0x1E is only acknowledged [U].
     * [O] the CP takes the reply to 0x1F as the end of the scan (0x3DE7D0 sets 0x1A6201F), and
     * expects one for every 0x1F it sent (0xA406D0): [I] the lens sends it when the drive ends.
     */
    case 0x1F:
        if ((tx[0] & 3) == 2) {
            /* [I] bit 2 = scan upward: fields are (upper, lower); the scan starts at the lower and
             * ends at the upper.  Without it the scan starts at the first and runs down to the second. */
            bool up = tx[0] & 4;

            p->target[0] = tx[up ? 6 : 4] | tx[up ? 7 : 5] << 8;
            p->target[1] = tx[up ? 4 : 6] | tx[up ? 5 : 7] << 8;
            p->step = (tx[3] & 0x3f) * FOCUS_SPEED;
            for (int i = 0; i < 2; i++) {       /* the lead-in may reach past a limit */
                p->target[i] = p->target[i] < FOCUS_MIN ? FOCUS_MIN :
                               p->target[i] > FOCUS_MAX ? FOCUS_MAX : p->target[i];
            }
            p->drive = 1;
            p->owed++;
            p->owed_id = id;
            return -1;
        }
        out[0] = 0;
        return 1;
    case 0x1C:
        p->drive = 0;
        out[0] = 0;
        return 1;
    case 0x1D: {                /* [I] move (+0 value, +3 flags), answered like 0x1F when there */
        int to = tx[0] | tx[1] << 8;

        /*
         * [O] flags bits 0..1 = 3: the value is a distance, bits 6..7 the direction (0xA41DCE); the CP's move to the
         * focus it found in AF-S.  [I] direction 1 is upward, 2 downward.  [I] the distance is in the lens's depth unit
         * of block 0x42, which the CP doubles into positions (0x135D18): it sends half the way.
         */
        if ((tx[3] & 3) == 3) {
            to = p->focus + (tx[3] >> 6 == 2 ? -2 : 2) * to;
        }
        p->target[1] = to < FOCUS_MIN ? FOCUS_MIN : to > FOCUS_MAX ? FOCUS_MAX : to;
        p->drive = 3;
        p->owed++;
        p->owed_id = id;
        return -1;
    }
    case 0x1E:
        out[0] = 0;
        return 1;
    case 0x3C:
        /*
         * [O] the speed command the CP steers with during and after a scan (0xA409F4, sent from 0x9C2AD6): +0 bits
         * 0..1 mode 1, bits 2..3 a sequence, +1 signed speed, negative towards lower positions, 16 x the speed of
         * 0x1F [I, 0xA2EE5A and the sent values]; the CP says "in focus" when it orders the move and checks no lens
         * state (0x3BEAE8).  [I] during a scan it changes the scan's speed, else the lens runs until speed 0, a stop
         * or another drive.
         */
        p->speed = tx[1] | tx[2] << 8;
        if (!p->speed) {
            p->drive = p->drive == 3 ? 3 : 0;   /* a move to a focus (0x1D) goes on */
        } else if (p->drive == 1 || p->drive == 2) {
            p->step = abs(p->speed) * FOCUS_SPEED / 16;
        } else {
            p->drive = 4;
        }
        memset(out, 0, 3);
        return 3;
    case 0x2E:                  /* [U] what it asks; answered with the aperture code [A] */
        lens_put16(out, p->av);
        return 2;
    case 0x2F:                  /* [U] no reply; 0x1616 at every F-number, so not the aperture */
        return -1;
    default:
        return -1;
    }
}

/*
 * One V of a running drive; frame: this V starts a sensor frame.  [I] The first leg goes to the scan's start,
 * the second is the scan: the frames of the second are the ones the CP evaluates.  The scan moves one
 * lead-in per sensor frame, the legs to a position FOCUS_STEP per V.
 */
static inline void a6700_lens_drive(A6700LensProto *p, bool frame)
{
    uint16_t to;
    int d, step = FOCUS_STEP, leg = p->drive;

    if (!leg) {
        p->phase = 0;
        return;
    }
    if (leg == 4) {
        d = frame ? p->speed * FOCUS_SPEED / 16 : 0;
        d += p->focus;
        p->focus = d < FOCUS_MIN ? FOCUS_MIN : d > FOCUS_MAX ? FOCUS_MAX : d;
        p->phase = 0;
        return;
    }
    to = p->target[leg != 1];
    if (leg == 2 && p->step) {
        step = frame ? p->step : 0;
    }
    d = to - p->focus;
    d = d > step ? step : d < -step ? -step : d;
    p->focus += d;
    if (p->focus == to) {
        p->drive = leg == 1 ? 2 : 0;
    }
    p->phase = leg != 2 ? 0 : p->focus == to ? 3 : p->phase ? 2 : 1;
}

static int lens_tx_item_len(uint8_t id)
{
    switch (id) {
    case 0x01: return 33;
    case 0x03: return 21;
    case 0x04: return 14;
    case 0x07: return 2;
    case 0x08: return 9;
    case 0x09: return 5;
    case 0x0A: return 17;
    case 0x0B: return 3;
    case 0x0D: return 2;
    case 0x10: return 2;
    case 0x16: return 2;
    case 0x1C: return 1;
    case 0x1D: return 5;
    case 0x1E: return 5;
    case 0x1F: return 14;
    case 0x2E: return 3;
    case 0x2F: return 3;
    case 0x3C: return 8;
    default:   return 0;
    }
}

/* One block of the per-V items (bit = mask bit number); zero except the decoded optical fields. */
static void lens_block(const A6700LensProto *s, unsigned bit, uint8_t *p)
{
    switch (bit) {
    case 0x43:                  /* [O] 0x3FA890: bits 4..6 of byte 3 mark the frames of a focus scan */
        p[3] = s->phase << 4;
        break;
    case 0x07:                  /* switches: [O] byte 2 bit 1 = AF/MF switch at MF (0xA30F68) */
        p[2] = s->mf ? 2 : 0;
        break;
    case 0x04:                  /* block 0x04 fields [O]; the focus, focal length and limit values [A] */
        lens_put16(p + 0, s->focus);
        lens_put16(p + 4, FOCAL_01MM);
        lens_put16(p + 6, FOCAL_01MM);
        lens_put16(p + 8, 0x3C00);
        break;
    case 0x41:
        /*
         * [I] +0 is the focus position: 0x135D18 compares it with +5 / +7 as the two ends of its range (limit flags,
         * distance scale), steps drive targets from it and files it with the frame for the focus search.  +2: the
         * aperture code [A].  No reader of this block takes part in the aperture drive (item 0x03).
         */
        lens_put16(p + 0, s->focus);
        lens_put16(p + 2, s->av);
        lens_put16(p + 5, FOCUS_MIN);
        lens_put16(p + 7, FOCUS_MAX);
        lens_put16(p + 9, s->focus);
        break;
    case 0x42:                  /* [O] +0 the focus depth; +7 a focus position [I] */
        lens_put16(p + 0, FOCUS_DEPTH);
        lens_put16(p + 7, s->focus);
        break;
    case 0x45:
        /*
         * [O] the iris as it stands: the CP (LIF::UpdateCaptureStatus) takes +0, +2, +4 and +5 and lets a shot after a
         * half press start once +0 less +5 equals the aperture code it asked for (0x3206C4, which otherwise gives up
         * after 120 V); in the real camera's RAM dump the two are equal.  [I] +0 and +2 are aperture codes and +5 is
         * how far the reported one is from the asked one.  [A] the iris moves at once, so +5 is 0.
         */
        lens_put16(p + 0, s->av);
        lens_put16(p + 2, s->av);
        break;
    case 0x47:                  /* aperture limits */
        lens_put16(p + 0, AV_F2_8);
        lens_put16(p + 2, AV_F22);
        break;
    }
}

static unsigned lens_blocks(const A6700LensProto *s, unsigned first, const uint8_t *lens_of, unsigned n, uint8_t *out)
{
    unsigned i, used = 0;

    for (i = 0; i < n; i++) {
        unsigned bit = first + i;

        if (s->mask[bit / 8] & (1 << (bit % 8))) {
            memset(out + used, 0, lens_of[i]);
            lens_block(s, bit, out + used);
            used += lens_of[i];
        }
    }
    return used;
}

/* Lay the frame around the used item bytes at out + 5. */
static inline int lens_frame(uint8_t *out, uint8_t type, uint8_t seq, unsigned used)
{
    unsigned len = used + 8;

    out[0] = 0xF0;
    lens_put16(out + 1, len);
    out[3] = type;
    out[4] = seq;
    lens_put16(out + len - 3, lens_sum(out, len));
    out[len - 1] = 0x55;
    return len;
}

/*
 * One frame from the CP (n bytes read by the DMA).  Returns the length of the reply frame written
 * to out (LENS_FRAME_MAX bytes), 0 for none, -1 for a frame the lens cannot take.  *unknown gets
 * the id of an item the lens does not know (its frame is answered up to there), else 0.
 */
static inline int a6700_lens_reply(A6700LensProto *p, const uint8_t *f, unsigned n,
                                   uint8_t *out, uint8_t *unknown)
{
    uint8_t *items = out + 5;
    unsigned len, i, used = 0;

    *unknown = 0;
    len = n >= 3 ? f[1] | f[2] << 8 : 0;
    if (len < 9 || len > n || f[0] != 0xF0 || f[len - 1] != 0x55 ||
        lens_sum(f, len) != (f[len - 3] | f[len - 2] << 8)) {
        return -1;
    }
    if ((f[3] & 7) == 1) {
        p->seq = f[4];
        p->seq_valid = true;
    }
    for (i = 5; i < len - 3 && f[i]; ) {
        uint8_t id = f[i];
        int tl = lens_tx_item_len(id), rl;

        if (!tl || i + tl > len - 3) {
            *unknown = id;
            break;
        }
        if (id == 0x1F || id == 0x1D) {
            p->cmd_type = f[3];
            p->cmd_seq = f[4];
        }
        /* the longest reply item is 202 bytes; 8 bytes of frame around the items */
        rl = used + 202 + 8 <= LENS_FRAME_MAX ? lens_item(p, id, f + i + 1, items + used + 1) : -1;
        if (rl >= 0) {
            items[used] = id;
            used += 1 + rl;
        }
        i += tl;
    }
    if (!used) {
        return 0;
    }
    return lens_frame(out, f[3], f[4], used);
}

/* The late reply to 0x1F, once the drive has ended or was stopped.  Returns the length or 0. */
static inline int a6700_lens_scan_frame(A6700LensProto *p, uint8_t *out)
{
    if (!p->owed || (p->drive && p->drive != 4) || p->phase) {    /* after the V that reports the last frame */
        return 0;
    }
    p->owed--;
    out[5] = p->owed_id;
    out[6] = 0;
    return lens_frame(out, p->cmd_type, p->cmd_seq, 2);
}

/*
 * The lens's own frames after a V: one with item 0x05, one with item 0x06.  [O] the CP's parsers
 * (0xA7678E, 0xA76810) list the blocks of either item from the start of one table per received
 * frame, so both items in one frame hide the blocks of 0x05.  Returns the length, 0 while there
 * is nothing to send.
 */
static inline int a6700_lens_vd_frame(const A6700LensProto *p, uint8_t item, uint8_t *out)
{
    static const uint8_t len5[] = {
        8, 1, 8, 3, 10, 28, 2, 6, 1, 2, 8, 6, 6, 6, 1, 6, 3, 3, 4, 4, 4, 8, 36, 40, 8, 4, 6, 3,
    };
    static const uint8_t len6[] = { 2, 11, 9, 4, 6, 7, 45, 4, 8, 8, 24 };
    uint8_t *items = out + 5;
    unsigned used = 0;

    if (!p->mask_valid || !p->seq_valid) {
        return 0;
    }
    items[used++] = item;
    used += item == 0x05 ? lens_blocks(p, 0, len5, sizeof(len5), items + used)
                         : lens_blocks(p, 64, len6, sizeof(len6), items + used);
    return lens_frame(out, 1, p->seq < 0xEF ? p->seq + 1 : 0, used);
}

#endif
