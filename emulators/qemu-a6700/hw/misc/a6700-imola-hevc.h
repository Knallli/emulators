/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * H.265 writer for the ILCE-6700 video encoder model (a6700-imola.c): VPS, SPS, PPS, IDR and P slices of a coarse
 * picture of one flat colour per 32x32 block, in the size, chroma format, bit depth, profile, tier, level and frame rate the firmware's
 * start parameters give.  [A] stand-in for the encoder.  The coded picture is the size rounded up to whole 64x64 CTUs
 * (every CTU lies inside, so no forced split), the conformance window crops it back.  IDR: four 32x32 intra CUs per CTU,
 * DC prediction and at most a DC coefficient per transform block.  P: a CTU whose blocks did not change is one skip CU
 * (merge candidate 0: zero vector, the previous picture), else its changed blocks are intra CUs and the others skip.  One
 * slice, one reference picture, no B slices, no SAO, deblocking off.  Every NAL is written with a 4-byte big-endian
 * length in front [A] (as the AVC writer).  The bit writer and the NAL framing are the AVC header's.  Header-only so
 * that tests/test_a6700_imola_avc.py can compile it with the host C compiler.
 */
#ifndef A6700_IMOLA_HEVC_H
#define A6700_IMOLA_HEVC_H

#include <stdlib.h>   /* abs */
#include "a6700-imola-avc.h"

#define IMOLA_HEVC_MAX_SIDE 8192u
#define IMOLA_HEVC_HEADERS_MAX 256u     /* VPS + SPS + PPS */
#define IMOLA_HEVC_CTB 64u
#define IMOLA_HEVC_BLOCK 32u            /* the side of one coded block */
#define IMOLA_HEVC_GRID 256u            /* blocks per row and per column of the largest picture */
#define IMOLA_HEVC_QP 28                /* a DC level is at most 2 steps of 8 bit */

typedef struct ImolaHevc {
    uint32_t width, height;             /* displayed size */
    uint32_t nuit, timescale;           /* VUI timing: one picture is nuit / timescale seconds */
    uint8_t profile, level, tier;       /* general_profile_idc, general_level_idc, general_tier_flag */
    uint8_t chroma;                     /* chroma_format_idc, 1 or 2 */
    uint8_t depth;                      /* bits per sample, 8 or 10 */
} ImolaHevc;

/*
 * Colours per block, at [row * IMOLA_HEVC_GRID + column], in the stream's bit depth.  The writer's caller gives the
 * source; the writer keeps what a decoder has (two chroma transform blocks per block in 4:2:2, one in 4:2:0).
 */
typedef struct ImolaHevcSrc {
    uint16_t y[IMOLA_HEVC_GRID * IMOLA_HEVC_GRID], c[2][IMOLA_HEVC_GRID * IMOLA_HEVC_GRID];
} ImolaHevcSrc;

typedef struct ImolaHevcRec {
    uint16_t y[IMOLA_HEVC_GRID * IMOLA_HEVC_GRID], c[2][2 * IMOLA_HEVC_GRID * IMOLA_HEVC_GRID];
} ImolaHevcRec;

static inline unsigned imola_hevc_ctbs_w(const ImolaHevc *h)
{
    return (h->width + IMOLA_HEVC_CTB - 1) / IMOLA_HEVC_CTB;
}

static inline unsigned imola_hevc_ctbs_h(const ImolaHevc *h)
{
    return (h->height + IMOLA_HEVC_CTB - 1) / IMOLA_HEVC_CTB;
}

/* The size and format fit what the writer can code. */
static inline bool imola_hevc_valid(const ImolaHevc *h)
{
    return h->width >= 16 && h->height >= 16 && h->width <= IMOLA_HEVC_MAX_SIDE && h->height <= IMOLA_HEVC_MAX_SIDE &&
           !(h->width & 1) && !(h->height & 1) && h->nuit && h->timescale &&
           (h->chroma == 1 || h->chroma == 2) && (h->depth == 8 || h->depth == 10);
}

/* [A] profile_idc and level_idc as they are when they fit the format (level_idc = 30 * level); else the format's own. */
static inline void imola_hevc_fix_profile(ImolaHevc *h)
{
    bool ok = h->profile == 4 || (h->chroma == 1 && (h->profile == 1 ? h->depth == 8 : h->profile == 2));

    if (!ok) {
        h->profile = h->chroma != 1 ? 4 : h->depth == 8 ? 1 : 2;
    }
    if (h->level < 30 || h->level > 186) {
        h->level = 153;
    }
    h->tier &= 1;
}

static inline void imola_hevc_ptl(ImolaBw *w, const ImolaHevc *h)
{
    uint32_t compat = 1u << (31 - h->profile) | (h->profile == 1 ? 1u << 29 : 0);

    imola_bw_bits(w, 0, 2);                     /* profile space */
    imola_bw_bits(w, h->tier, 1);
    imola_bw_bits(w, h->profile, 5);
    imola_bw_bits(w, compat, 32);
    imola_bw_bits(w, 9, 4);                     /* progressive, not interlaced, packed allowed, frame only */
    if (h->profile == 4) {                      /* range extensions: the 43 constraint bits */
        imola_bw_bits(w, 1, 1);                 /* max 12 bit */
        imola_bw_bits(w, 1, 1);                 /* max 10 bit */
        imola_bw_bits(w, h->depth == 8, 1);
        imola_bw_bits(w, 1, 1);                 /* max 4:2:2 */
        imola_bw_bits(w, h->chroma == 1, 1);
        imola_bw_bits(w, 0, 3);                 /* not 4:0:0, not intra only, not one picture only */
        imola_bw_bits(w, 1, 1);                 /* lower bit rate */
        imola_bw_bits(w, 0, 34);
    } else {
        imola_bw_bits(w, 0, 32);
        imola_bw_bits(w, 0, 11);
    }
    imola_bw_bits(w, 0, 1);                     /* inbld / reserved */
    imola_bw_bits(w, h->level, 8);
}

/* VPS, SPS and PPS; the size, 0 if dst is too small. */
static inline size_t imola_hevc_headers(const ImolaHevc *h, uint8_t *dst, size_t cap)
{
    uint8_t rbsp[128];
    ImolaBw w = { .buf = rbsp, .cap = sizeof(rbsp) };
    unsigned cw = imola_hevc_ctbs_w(h) * IMOLA_HEVC_CTB, ch = imola_hevc_ctbs_h(h) * IMOLA_HEVC_CTB;
    unsigned subw = 2, subh = h->chroma == 1 ? 2 : 1;
    size_t pos;

    imola_bw_bits(&w, 0, 4);                    /* vps id */
    imola_bw_bits(&w, 3, 2);                    /* base layer internal and available */
    imola_bw_bits(&w, 0, 6);                    /* one layer */
    imola_bw_bits(&w, 0, 3);                    /* one sub-layer */
    imola_bw_bits(&w, 1, 1);                    /* temporal id nesting */
    imola_bw_bits(&w, 0xffff, 16);
    imola_hevc_ptl(&w, h);
    imola_bw_bits(&w, 1, 1);                    /* sub-layer ordering info present */
    imola_bw_ue(&w, 4);                         /* max_dec_pic_buffering - 1 */
    imola_bw_ue(&w, 2);                         /* reorder pictures: the camera's M = 4 GOP */
    imola_bw_ue(&w, 0);                         /* no latency limit */
    imola_bw_bits(&w, 0, 6);                    /* max layer id */
    imola_bw_ue(&w, 0);                         /* one layer set */
    imola_bw_bits(&w, 1, 1);                    /* timing info */
    imola_bw_bits(&w, h->nuit, 32);
    imola_bw_bits(&w, h->timescale, 32);
    imola_bw_bits(&w, 0, 1);                    /* POC not proportional to the timing */
    imola_bw_ue(&w, 0);                         /* no HRD */
    imola_bw_bits(&w, 0, 1);                    /* no extension */
    imola_bw_trailing(&w);
    if (w.over) {
        return 0;
    }
    pos = imola_nal(dst, cap, 0, 0x4001, 2, rbsp, w.len);
    if (!pos) {
        return 0;
    }

    w = (ImolaBw){ .buf = rbsp, .cap = sizeof(rbsp) };
    imola_bw_bits(&w, 0, 4);                    /* vps id */
    imola_bw_bits(&w, 0, 3);                    /* one sub-layer */
    imola_bw_bits(&w, 1, 1);                    /* temporal id nesting */
    imola_hevc_ptl(&w, h);
    imola_bw_ue(&w, 0);                         /* sps id */
    imola_bw_ue(&w, h->chroma);
    imola_bw_ue(&w, cw);
    imola_bw_ue(&w, ch);
    if (cw != h->width || ch != h->height) {
        imola_bw_bits(&w, 1, 1);                /* conformance window, in chroma sample units */
        imola_bw_ue(&w, 0);
        imola_bw_ue(&w, (cw - h->width) / subw);
        imola_bw_ue(&w, 0);
        imola_bw_ue(&w, (ch - h->height) / subh);
    } else {
        imola_bw_bits(&w, 0, 1);
    }
    imola_bw_ue(&w, h->depth - 8);
    imola_bw_ue(&w, h->depth - 8);
    imola_bw_ue(&w, 4);                         /* 8 bit POC lsb */
    imola_bw_bits(&w, 1, 1);                    /* sub-layer ordering info present */
    imola_bw_ue(&w, 4);                         /* as the VPS */
    imola_bw_ue(&w, 2);
    imola_bw_ue(&w, 0);
    imola_bw_ue(&w, 0);                         /* minimum CB 8 */
    imola_bw_ue(&w, 3);                         /* maximum CB 64 */
    imola_bw_ue(&w, 0);                         /* TB 4 .. 32 */
    imola_bw_ue(&w, 3);
    imola_bw_ue(&w, 0);                         /* transform hierarchy depth inter, intra: one TU per 32x32 CU */
    imola_bw_ue(&w, 0);
    imola_bw_bits(&w, 0, 3);                    /* no scaling list, AMP, SAO */
    imola_bw_bits(&w, 0, 1);                    /* no PCM */
    imola_bw_ue(&w, 1);                         /* one short-term reference picture set: */
    imola_bw_ue(&w, 1);                         /*   one before, none after */
    imola_bw_ue(&w, 0);
    imola_bw_ue(&w, 0);                         /*   the one just before */
    imola_bw_bits(&w, 1, 1);                    /*   used */
    imola_bw_bits(&w, 0, 3);                    /* no long-term pictures, temporal MVP, strong intra smoothing */
    imola_bw_bits(&w, 1, 1);                    /* VUI */
    imola_bw_bits(&w, 0, 7);                    /* no aspect, overscan, signal type, chroma location, neutral, field,
                                                 * frame-field info */
    imola_bw_bits(&w, 0, 1);                    /* no default display window */
    imola_bw_bits(&w, 1, 1);                    /* timing */
    imola_bw_bits(&w, h->nuit, 32);
    imola_bw_bits(&w, h->timescale, 32);
    imola_bw_bits(&w, 0, 3);                    /* POC not proportional, no HRD, no bitstream restriction */
    imola_bw_bits(&w, 0, 1);                    /* no extension */
    imola_bw_trailing(&w);
    if (w.over) {
        return 0;
    }
    pos = imola_nal(dst, cap, pos, 0x4201, 2, rbsp, w.len);
    if (!pos) {
        return 0;
    }

    w = (ImolaBw){ .buf = rbsp, .cap = sizeof(rbsp) };
    imola_bw_ue(&w, 0);                         /* pps id */
    imola_bw_ue(&w, 0);                         /* sps id */
    imola_bw_bits(&w, 0, 7);                    /* no dependent slices, output flag, extra bits (3), sign hiding,
                                                 * CABAC init flag */
    imola_bw_ue(&w, 0);                         /* default reference counts */
    imola_bw_ue(&w, 0);
    imola_bw_se(&w, IMOLA_HEVC_QP - 26);        /* init_qp */
    imola_bw_bits(&w, 0, 3);                    /* no constrained intra, transform skip, CU QP delta */
    imola_bw_se(&w, 0);
    imola_bw_se(&w, 0);
    imola_bw_bits(&w, 0, 6);                    /* no slice chroma QP offsets, weighting (2), transquant bypass, tiles,
                                                 * entropy sync */
    imola_bw_bits(&w, 0, 1);                    /* no loop filter across slices */
    imola_bw_bits(&w, 1, 1);                    /* deblocking control present: */
    imola_bw_bits(&w, 0, 1);                    /*   no override */
    imola_bw_bits(&w, 1, 1);                    /*   deblocking off */
    imola_bw_bits(&w, 0, 2);                    /* no scaling list, list modification */
    imola_bw_ue(&w, 0);                         /* parallel merge level 4 */
    imola_bw_bits(&w, 0, 2);                    /* no slice header extension, no PPS extension */
    imola_bw_trailing(&w);
    if (w.over) {
        return 0;
    }
    return imola_nal(dst, cap, pos, 0x4401, 2, rbsp, w.len);
}

/* The arithmetic coder of the encoder side (9.3.4.2 of the standard: the H.264 engine), writing into an ImolaBw. */
typedef struct ImolaCabac {
    ImolaBw *w;
    uint32_t low, range;
    unsigned outstanding;
    bool first;
    uint8_t ctx[20];                    /* (pStateIdx << 1) | valMps */
} ImolaCabac;

static const uint8_t imola_cabac_lps[64][4] = {
    { 128, 176, 208, 240 }, { 128, 167, 197, 227 }, { 128, 158, 187, 216 }, { 123, 150, 178, 205 },
    { 116, 142, 169, 195 }, { 111, 135, 160, 185 }, { 105, 128, 152, 175 }, { 100, 122, 144, 166 },
    { 95, 116, 137, 158 }, { 90, 110, 130, 150 }, { 85, 104, 123, 142 }, { 81, 99, 117, 135 },
    { 77, 94, 111, 128 }, { 73, 89, 105, 122 }, { 69, 85, 100, 116 }, { 66, 80, 95, 110 },
    { 62, 76, 90, 104 }, { 59, 72, 86, 99 }, { 56, 69, 81, 94 }, { 53, 65, 77, 89 },
    { 51, 62, 73, 85 }, { 48, 59, 69, 80 }, { 46, 56, 66, 76 }, { 43, 53, 63, 72 },
    { 41, 50, 59, 69 }, { 39, 48, 56, 65 }, { 37, 45, 54, 62 }, { 35, 43, 51, 59 },
    { 33, 41, 48, 56 }, { 32, 39, 46, 53 }, { 30, 37, 43, 50 }, { 29, 35, 41, 48 },
    { 27, 33, 39, 45 }, { 26, 31, 37, 43 }, { 24, 30, 35, 41 }, { 23, 28, 33, 39 },
    { 22, 27, 32, 37 }, { 21, 26, 30, 35 }, { 20, 24, 29, 33 }, { 19, 23, 27, 31 },
    { 18, 22, 26, 30 }, { 17, 21, 25, 28 }, { 16, 20, 23, 27 }, { 15, 19, 22, 25 },
    { 14, 18, 21, 24 }, { 14, 17, 20, 23 }, { 13, 16, 19, 22 }, { 12, 15, 18, 21 },
    { 12, 14, 17, 20 }, { 11, 14, 16, 19 }, { 11, 13, 15, 18 }, { 10, 12, 15, 17 },
    { 10, 12, 14, 16 }, { 9, 11, 13, 15 }, { 9, 11, 12, 14 }, { 8, 10, 12, 14 },
    { 8, 9, 11, 13 }, { 7, 9, 11, 12 }, { 7, 9, 10, 12 }, { 7, 8, 10, 11 },
    { 6, 8, 9, 11 }, { 6, 7, 9, 10 }, { 6, 7, 8, 9 }, { 2, 2, 2, 2 },
};

static const uint8_t imola_cabac_next_lps[64] = {
    0, 0, 1, 2, 2, 4, 4, 5, 6, 7, 8, 9, 9, 11, 11, 12, 13, 13, 15, 15, 16, 16, 18, 18, 19, 19, 21, 21, 22, 22, 23, 24,
    24, 25, 26, 26, 27, 27, 28, 29, 29, 30, 30, 30, 31, 32, 32, 33, 33, 33, 34, 34, 35, 35, 35, 36, 36, 36, 37, 37, 37,
    38, 38, 63,
};

/* The contexts the writer uses, and their initValue for I and P slices (Tables 9-5 .. 9-37 of the standard). */
enum { IMOLA_CX_SPLIT = 0, IMOLA_CX_SKIP = 3, IMOLA_CX_PREV_INTRA = 6, IMOLA_CX_CHROMA_PRED = 7,
       IMOLA_CX_CBF_CHROMA = 8, IMOLA_CX_CBF_LUMA = 9 /* depth > 0, depth 0 */, IMOLA_CX_PRED_MODE = 11,
       IMOLA_CX_LAST = 12 /* x luma, y luma, x chroma, y chroma */, IMOLA_CX_GT1 = 16 /* luma, chroma */,
       IMOLA_CX_GT2 = 18 /* luma, chroma */ };
static const uint8_t imola_cabac_init[2][20] = {
    { 139, 141, 157, 197, 185, 201, 184, 63, 94, 111, 141, 149,
      111, 111, 108, 108, 92, 179, 138, 152 },                 /* I (no skip flag, no pred mode) */
    { 107, 139, 126, 197, 185, 201, 154, 152, 149, 153, 111, 149,
      110, 110, 108, 108, 196, 194, 107, 107 },                /* P */
};

static inline void imola_cabac_put(ImolaCabac *c, unsigned b)
{
    if (c->first) {
        c->first = false;
    } else {
        imola_bw_bits(c->w, b, 1);
    }
    for (; c->outstanding; c->outstanding--) {
        imola_bw_bits(c->w, !b, 1);
    }
}

static inline void imola_cabac_renorm(ImolaCabac *c)
{
    while (c->range < 256) {
        if (c->low < 256) {
            imola_cabac_put(c, 0);
        } else if (c->low >= 512) {
            c->low -= 512;
            imola_cabac_put(c, 1);
        } else {
            c->low -= 256;
            c->outstanding++;
        }
        c->range <<= 1;
        c->low <<= 1;
    }
}

static inline void imola_cabac_init_slice(ImolaCabac *c, ImolaBw *w, bool p_slice, unsigned qp)
{
    c->w = w;
    c->low = 0;
    c->range = 510;
    c->outstanding = 0;
    c->first = true;
    for (unsigned i = 0; i < sizeof(c->ctx); i++) {
        int v = imola_cabac_init[p_slice][i], m = (v >> 4) * 5 - 45, n = ((v & 15) << 3) - 16;
        int pre = ((m * (int)qp) >> 4) + n;

        pre = pre < 1 ? 1 : pre > 126 ? 126 : pre;
        c->ctx[i] = pre <= 63 ? (63 - pre) << 1 : (pre - 64) << 1 | 1;
    }
}

static inline void imola_cabac_bin(ImolaCabac *c, unsigned ctx, unsigned bin)
{
    unsigned state = c->ctx[ctx] >> 1, mps = c->ctx[ctx] & 1;
    uint32_t lps = imola_cabac_lps[state][(c->range >> 6) & 3];

    c->range -= lps;
    if (bin != mps) {
        c->low += c->range;
        c->range = lps;
        if (!state) {
            mps ^= 1;
        }
        state = imola_cabac_next_lps[state];
    } else if (state < 62) {
        state++;
    }
    c->ctx[ctx] = state << 1 | mps;
    imola_cabac_renorm(c);
}

static inline void imola_cabac_bypass(ImolaCabac *c, unsigned bin)
{
    c->low <<= 1;
    if (bin) {
        c->low += c->range;
    }
    if (c->low >= 1024) {
        imola_cabac_put(c, 1);
        c->low -= 1024;
    } else if (c->low < 512) {
        imola_cabac_put(c, 0);
    } else {
        c->low -= 512;
        c->outstanding++;
    }
}

/* end_of_slice_segment_flag; the last one flushes, and its final bit is the stop bit of the slice data. */
static inline void imola_cabac_end(ImolaCabac *c, bool last)
{
    c->range -= 2;
    if (!last) {
        imola_cabac_renorm(c);
        return;
    }
    c->low += c->range;
    c->range = 2;
    imola_cabac_renorm(c);
    imola_cabac_put(c, (c->low >> 9) & 1);
    imola_bw_bits(c->w, ((c->low >> 7) & 3) | 1, 2);
    if (c->w->nbits) {
        imola_bw_bits(c->w, 0, 8 - c->w->nbits);
    }
}

/* The buffer size imola_hevc_slice needs (the rbsp waits in the second half). */
static inline size_t imola_hevc_slice_max(const ImolaHevc *h)
{
    return ((size_t)imola_hevc_ctbs_w(h) * imola_hevc_ctbs_h(h) * 64 + 256) * 2;
}

/* The flat residual a decoder gets from one DC level in a 2^log2 transform block (8.6.3, 8.6.4). */
static inline int imola_hevc_dc_res(int level, unsigned log2, unsigned depth)
{
    static const int scale[6] = { 40, 45, 51, 57, 64, 72 };
    unsigned qp = IMOLA_HEVC_QP + 6 * (depth - 8), bd = depth + log2 - 5;
    int64_t d = ((int64_t)level * scale[qp % 6] * 16 * (1 << (qp / 6)) + (1 << (bd - 1))) >> bd;
    int e;

    d = d < -32768 ? -32768 : d > 32767 ? 32767 : d;
    e = (int)((64 * d + 64) >> 7);
    return (64 * e + (1 << (19 - depth))) >> (20 - depth);
}

static inline int imola_hevc_level(int diff, unsigned log2, unsigned depth)
{
    int64_t per = imola_hevc_dc_res(256, log2, depth);          /* the residual of 256 levels */
    int64_t v = (int64_t)diff * 256;

    return (int)((v < 0 ? v - per / 2 : v + per / 2) / per);
}

/* residual_coding of a block whose only coefficient is the DC one (not 0). */
static inline void imola_hevc_residual(ImolaCabac *c, int level, bool chroma)
{
    unsigned a = level < 0 ? -level : level;

    imola_cabac_bin(c, IMOLA_CX_LAST + 2 * chroma, 0);          /* last position x = 0, y = 0 */
    imola_cabac_bin(c, IMOLA_CX_LAST + 1 + 2 * chroma, 0);
    imola_cabac_bin(c, IMOLA_CX_GT1 + chroma, a > 1);
    if (a > 1) {
        imola_cabac_bin(c, IMOLA_CX_GT2 + chroma, a > 2);
    }
    imola_cabac_bypass(c, level < 0);
    if (a >= 3) {                                               /* coeff_abs_level_remaining, Rice parameter 0 */
        unsigned v = a - 3, k = 1;

        for (unsigned i = 0; i < 4 && i < v; i++) {
            imola_cabac_bypass(c, 1);
        }
        if (v < 4) {
            imola_cabac_bypass(c, 0);
            return;
        }
        for (v -= 4; v >= 1u << k; k++) {                       /* Exp-Golomb of order 1 */
            imola_cabac_bypass(c, 1);
            v -= 1u << k;
        }
        imola_cabac_bypass(c, 0);
        while (k--) {
            imola_cabac_bypass(c, (v >> k) & 1);
        }
    }
}

/* DC prediction from flat neighbours (-1: not there). */
static inline int imola_hevc_pred(int top, int left, unsigned depth)
{
    return top < 0 && left < 0 ? 1 << (depth - 1) : top < 0 ? left : left < 0 ? top : (top + left + 1) / 2;
}

/* The level that brings pred closest to want; *rec is what a decoder then has. */
static inline int imola_hevc_code(int want, int pred, unsigned log2, unsigned depth, uint16_t *rec)
{
    int level = imola_hevc_level(want - pred, log2, depth);
    int v = pred + imola_hevc_dc_res(level, log2, depth), max = (1 << depth) - 1;

    *rec = v < 0 ? 0 : v > max ? max : v;
    return level;
}

/* One 32x32 intra CU after its split, skip and pred mode flags. */
static inline void imola_hevc_intra(ImolaCabac *c, const ImolaHevc *h, const ImolaHevcSrc *src, ImolaHevcRec *rec,
                                    unsigned x, unsigned y)
{
    size_t at = (size_t)y * IMOLA_HEVC_GRID + x;
    unsigned nc = h->chroma == 2 ? 2 : 1;       /* chroma transform blocks per component, stacked */
    int ly, lc[2][2];

    ly = imola_hevc_code(src->y[at], imola_hevc_pred(y ? rec->y[at - IMOLA_HEVC_GRID] : -1, x ? rec->y[at - 1] : -1,
                                                     h->depth), 5, h->depth, &rec->y[at]);
    for (unsigned k = 0; k < 2; k++) {
        for (unsigned i = 0; i < nc; i++) {
            uint16_t *r = rec->c[k];
            int top = i ? r[2 * at] : y ? r[2 * (at - IMOLA_HEVC_GRID) + nc - 1] : -1;
            int left = x ? r[2 * (at - 1) + i] : -1;

            lc[k][i] = imola_hevc_code(src->c[k][at], imola_hevc_pred(top, left, h->depth), 4, h->depth, &r[2 * at + i]);
        }
    }
    imola_cabac_bin(c, IMOLA_CX_PREV_INTRA, 1);
    imola_cabac_bypass(c, 1);                   /* mpm_idx 1 = DC, as every neighbour is DC or not intra */
    imola_cabac_bypass(c, 0);
    imola_cabac_bin(c, IMOLA_CX_CHROMA_PRED, 0);        /* chroma = luma mode */
    for (unsigned k = 0; k < 2; k++) {
        for (unsigned i = 0; i < nc; i++) {
            imola_cabac_bin(c, IMOLA_CX_CBF_CHROMA, lc[k][i] != 0);
        }
    }
    imola_cabac_bin(c, IMOLA_CX_CBF_LUMA + 1, ly != 0);
    if (ly) {
        imola_hevc_residual(c, ly, false);
    }
    for (unsigned k = 0; k < 2; k++) {
        for (unsigned i = 0; i < nc; i++) {
            if (lc[k][i]) {
                imola_hevc_residual(c, lc[k][i], true);
            }
        }
    }
}

/* The block differs from what the decoder shows by more than one step of 8 bit. */
static inline bool imola_hevc_changed(const ImolaHevc *h, const ImolaHevcSrc *src, const ImolaHevcRec *rec, size_t at)
{
    int t = 2 << (h->depth - 8);

    return abs(src->y[at] - rec->y[at]) > t || abs(src->c[0][at] - rec->c[0][2 * at]) > t ||
           abs(src->c[1][at] - rec->c[1][2 * at]) > t;
}

/*
 * One slice NAL of the picture src.  IDR: every block is coded; else poc (display position since the IDR, mod 256) and
 * the blocks that differ from the picture decoded before it, at POC prev.  rec holds that picture and gets this one.
 * The size, 0 if dst is too small.
 */
static inline size_t imola_hevc_slice(const ImolaHevc *h, bool idr, unsigned poc, unsigned prev,
                                      const ImolaHevcSrc *src, ImolaHevcRec *rec, uint8_t *dst, size_t cap)
{
    unsigned cx = imola_hevc_ctbs_w(h), cy = imola_hevc_ctbs_h(h);
    size_t n = imola_hevc_slice_max(h) / 2;
    uint8_t *rbsp = dst + cap - n;              /* the rbsp waits in the end of dst */
    ImolaBw w = { .buf = rbsp, .cap = n };
    ImolaCabac c;
    uint8_t split_above[IMOLA_HEVC_GRID / 2] = { 0 }, skip_above[IMOLA_HEVC_GRID] = { 0 };

    if (cap < n * 2) {
        return 0;
    }
    imola_bw_bits(&w, 1, 1);                    /* first slice segment in the picture */
    if (idr) {
        imola_bw_bits(&w, 0, 1);                /* no_output_of_prior_pics */
    }
    imola_bw_ue(&w, 0);                         /* pps id */
    imola_bw_ue(&w, idr ? 2 : 1);               /* I / P */
    if (!idr) {
        imola_bw_bits(&w, poc & 255, 8);
        imola_bw_bits(&w, 0, 1);                /* an own reference picture set: */
        imola_bw_bits(&w, 0, 1);                /*   not predicted from the SPS's */
        imola_bw_ue(&w, prev < poc);            /*   one before or one after */
        imola_bw_ue(&w, prev > poc);
        imola_bw_ue(&w, (prev < poc ? poc - prev : prev - poc) - 1);
        imola_bw_bits(&w, 1, 1);                /*   used */
        imola_bw_bits(&w, 0, 1);                /* default reference count */
        imola_bw_ue(&w, 4);                     /* one merge candidate */
    }
    imola_bw_se(&w, 0);                         /* slice_qp_delta */
    imola_bw_bits(&w, 1, 1);                    /* byte alignment */
    if (w.nbits) {
        imola_bw_bits(&w, 0, 8 - w.nbits);
    }
    imola_cabac_init_slice(&c, &w, !idr, IMOLA_HEVC_QP);
    for (unsigned y = 0; y < cy; y++) {
        uint8_t split_left = 0, skip_left[2] = { 0 };

        for (unsigned x = 0; x < cx; x++) {
            bool code[4], split = idr;

            for (unsigned i = 0; i < 4; i++) {
                size_t at = (size_t)(2 * y + i / 2) * IMOLA_HEVC_GRID + 2 * x + i % 2;

                code[i] = idr || imola_hevc_changed(h, src, rec, at);
                split |= code[i];
            }
            imola_cabac_bin(&c, IMOLA_CX_SPLIT + split_left + split_above[x], split);
            if (!split) {
                imola_cabac_bin(&c, IMOLA_CX_SKIP + skip_left[0] + skip_above[2 * x], 1);
                skip_left[0] = skip_left[1] = skip_above[2 * x] = skip_above[2 * x + 1] = 1;
            } else {
                for (unsigned i = 0; i < 4; i++) {
                    unsigned bx = 2 * x + i % 2, by = i / 2;

                    imola_cabac_bin(&c, IMOLA_CX_SPLIT, 0);     /* 32x32 */
                    if (!idr) {
                        imola_cabac_bin(&c, IMOLA_CX_SKIP + skip_left[by] + skip_above[bx], !code[i]);
                        if (code[i]) {
                            imola_cabac_bin(&c, IMOLA_CX_PRED_MODE, 1);
                        }
                    }
                    if (code[i]) {
                        imola_hevc_intra(&c, h, src, rec, bx, 2 * y + by);
                    }
                    skip_left[by] = skip_above[bx] = !code[i];
                }
            }
            split_left = split_above[x] = split;
            imola_cabac_end(&c, x == cx - 1 && y == cy - 1);
        }
    }
    if (w.over) {
        return 0;
    }
    return imola_nal(dst, cap - n, 0, idr ? 0x2801 : 0x0201, 2, rbsp, w.len);
}

#endif
