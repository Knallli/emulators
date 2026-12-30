/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * H.264 writer for the ILCE-6700 video encoder model (a6700-imola.c): parameter sets, an IDR slice and a P slice of
 * one constant grey picture, in the size, profile, level and frame rate the firmware's start parameters give.
 * [A] stand-in for the encoder: the picture the camera feeds the encoder (input format, address, stride) is
 * unknown, so no pixel is read.  The IDR slice codes every macroblock as Intra16x16 DC without residual (one byte per
 * macroblock; the first has no neighbour, so DC = 128 and all others copy it); a P slice is one mb_skip_run.  CAVLC,
 * one slice, one reference frame, POC type 2, no B pictures.  Cost: the IDR is one byte per macroblock (a picture
 * every Nd pictures), a P picture is constant.  Every NAL is written with a 4-byte big-endian length in front [A]
 * (the framing the ILCE-6400 model gave its muxer, E0802..E0815).  Header-only so that
 * tests/test_a6700_imola_avc.py can compile it with the host C compiler.  The writer follows the ILCE-6400 model's
 * (same repository, GPL-2.0-or-later).
 */
#ifndef A6700_IMOLA_AVC_H
#define A6700_IMOLA_AVC_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <string.h>

#define IMOLA_AVC_MAX_SIDE 8192u
#define IMOLA_AVC_MAX_MBS  140000u
#define IMOLA_AVC_HEADERS_MAX 256u      /* SPS + PPS */

typedef struct ImolaAvc {
    uint32_t width, height;             /* displayed size, even */
    uint32_t nuit, timescale;           /* VUI timing */
    uint8_t profile, level;             /* profile_idc, level_idc */
} ImolaAvc;

typedef struct ImolaBw {
    uint8_t *buf;
    size_t cap, len;
    unsigned nbits;                     /* bits in cur */
    uint32_t cur;
    bool over;
} ImolaBw;

static inline void imola_bw_bits(ImolaBw *w, uint32_t val, unsigned n)
{
    while (n) {
        unsigned take = 8 - w->nbits < n ? 8 - w->nbits : n;

        w->cur = (w->cur << take) | ((val >> (n - take)) & ((1u << take) - 1));
        w->nbits += take;
        n -= take;
        if (w->nbits == 8) {
            if (w->len < w->cap) {
                w->buf[w->len++] = (uint8_t)w->cur;
            } else {
                w->over = true;
            }
            w->cur = 0;
            w->nbits = 0;
        }
    }
}

static inline void imola_bw_ue(ImolaBw *w, uint32_t v)
{
    uint64_t code = (uint64_t)v + 1;
    unsigned bits = 0;

    for (uint64_t t = code; t; t >>= 1) {
        bits++;
    }
    imola_bw_bits(w, 0, bits - 1);
    imola_bw_bits(w, (uint32_t)code, bits);
}

static inline void imola_bw_se(ImolaBw *w, int32_t v)
{
    imola_bw_ue(w, v <= 0 ? (uint32_t)(-2 * v) : (uint32_t)(2 * v - 1));
}

static inline void imola_bw_trailing(ImolaBw *w)
{
    imola_bw_bits(w, 1, 1);
    if (w->nbits) {
        imola_bw_bits(w, 0, 8 - w->nbits);
    }
}

/*
 * The NAL (length, header of hlen bytes (1 AVC, 2 HEVC), payload with emulation prevention) at dst + pos; the new end,
 * or 0 if it does not fit.  Shared with the HEVC writer (a6700-imola-hevc.h).
 */
static inline size_t imola_nal(uint8_t *dst, size_t cap, size_t pos, uint16_t hdr, unsigned hlen,
                               const uint8_t *rbsp, size_t n)
{
    size_t start = pos + 4, p = start;
    unsigned zeros = 0;

    if (start + hlen > cap) {
        return 0;
    }
    if (hlen == 2) {
        dst[p++] = hdr >> 8;
    }
    dst[p++] = (uint8_t)hdr;
    for (size_t i = 0; i < n; i++) {
        if (zeros == 2 && rbsp[i] <= 3) {
            if (p >= cap) {
                return 0;
            }
            dst[p++] = 3;
            zeros = 0;
        }
        if (p >= cap) {
            return 0;
        }
        dst[p++] = rbsp[i];
        zeros = rbsp[i] ? 0 : zeros + 1;
    }
    p -= start;
    dst[pos] = (uint8_t)(p >> 24);
    dst[pos + 1] = (uint8_t)(p >> 16);
    dst[pos + 2] = (uint8_t)(p >> 8);
    dst[pos + 3] = (uint8_t)p;
    return start + p;
}

static inline size_t imola_avc_nal(uint8_t *dst, size_t cap, size_t pos, uint8_t hdr, const uint8_t *rbsp, size_t n)
{
    return imola_nal(dst, cap, pos, hdr, 1, rbsp, n);
}

static inline unsigned imola_avc_mbs_w(const ImolaAvc *a)
{
    return (a->width + 15) / 16;
}

static inline unsigned imola_avc_mbs_h(const ImolaAvc *a)
{
    return (a->height + 15) / 16;
}

/* The size and level fit what the writer can code. */
static inline bool imola_avc_valid(const ImolaAvc *a)
{
    return a->width >= 16 && a->height >= 16 && a->width <= IMOLA_AVC_MAX_SIDE && a->height <= IMOLA_AVC_MAX_SIDE &&
           !(a->width & 1) && !(a->height & 1) &&
           imola_avc_mbs_w(a) * imola_avc_mbs_h(a) <= IMOLA_AVC_MAX_MBS && a->nuit && a->timescale;
}

static inline bool imola_avc_high(uint8_t profile)
{
    return profile >= 100;              /* 100, 110, 122, 244 carry the chroma format fields */
}

/* SPS and PPS; the size, 0 if dst is too small. */
static inline size_t imola_avc_headers(const ImolaAvc *a, uint8_t *dst, size_t cap)
{
    uint8_t rbsp[96];
    ImolaBw w = { .buf = rbsp, .cap = sizeof(rbsp) };
    unsigned mbw = imola_avc_mbs_w(a), mbh = imola_avc_mbs_h(a);
    unsigned crop_r = (mbw * 16 - a->width) / 2, crop_b = (mbh * 16 - a->height) / 2;
    size_t pos;

    imola_bw_bits(&w, a->profile, 8);
    imola_bw_bits(&w, 0, 8);                    /* constraint flags */
    imola_bw_bits(&w, a->level, 8);
    imola_bw_ue(&w, 0);                         /* sps id */
    if (imola_avc_high(a->profile)) {
        imola_bw_ue(&w, 1);                     /* 4:2:0 */
        imola_bw_ue(&w, 0);                     /* 8 bit luma */
        imola_bw_ue(&w, 0);                     /* 8 bit chroma */
        imola_bw_bits(&w, 0, 2);                /* no transform bypass, no scaling matrix */
    }
    imola_bw_ue(&w, 0);                         /* log2_max_frame_num - 4 */
    imola_bw_ue(&w, 2);                         /* POC type 2 */
    imola_bw_ue(&w, 1);                         /* one reference frame */
    imola_bw_bits(&w, 0, 1);                    /* no gaps */
    imola_bw_ue(&w, mbw - 1);
    imola_bw_ue(&w, mbh - 1);
    imola_bw_bits(&w, 1, 1);                    /* frame_mbs_only */
    imola_bw_bits(&w, 1, 1);                    /* direct_8x8_inference */
    if (crop_r || crop_b) {
        imola_bw_bits(&w, 1, 1);
        imola_bw_ue(&w, 0);
        imola_bw_ue(&w, crop_r);
        imola_bw_ue(&w, 0);
        imola_bw_ue(&w, crop_b);
    } else {
        imola_bw_bits(&w, 0, 1);
    }
    imola_bw_bits(&w, 1, 1);                    /* VUI */
    imola_bw_bits(&w, 0, 4);                    /* no aspect, overscan, signal type, chroma location */
    imola_bw_bits(&w, 1, 1);                    /* timing */
    imola_bw_bits(&w, a->nuit, 32);
    imola_bw_bits(&w, a->timescale, 32);
    imola_bw_bits(&w, 1, 1);                    /* fixed frame rate */
    imola_bw_bits(&w, 0, 4);                    /* no NAL / VCL HRD, pic_struct, bitstream restriction */
    imola_bw_trailing(&w);
    if (w.over) {
        return 0;
    }
    pos = imola_avc_nal(dst, cap, 0, 0x67, rbsp, w.len);
    if (!pos) {
        return 0;
    }

    w = (ImolaBw){ .buf = rbsp, .cap = sizeof(rbsp) };
    imola_bw_ue(&w, 0);                         /* pps id */
    imola_bw_ue(&w, 0);                         /* sps id */
    imola_bw_bits(&w, 0, 2);                    /* CAVLC, no bottom field POC */
    imola_bw_ue(&w, 0);                         /* one slice group */
    imola_bw_ue(&w, 0);
    imola_bw_ue(&w, 0);                         /* default reference counts */
    imola_bw_bits(&w, 0, 3);                    /* no weighted prediction */
    imola_bw_se(&w, 0);
    imola_bw_se(&w, 0);
    imola_bw_se(&w, 0);
    imola_bw_bits(&w, 1, 1);                    /* deblocking control present */
    imola_bw_bits(&w, 0, 2);                    /* no constrained intra, no redundant pictures */
    imola_bw_trailing(&w);
    if (w.over) {
        return 0;
    }
    return imola_avc_nal(dst, cap, pos, 0x68, rbsp, w.len);
}

/* The buffer size imola_avc_slice needs (the IDR's rbsp waits in the second half). */
static inline size_t imola_avc_slice_max(const ImolaAvc *a)
{
    return (size_t)imola_avc_mbs_w(a) * imola_avc_mbs_h(a) * 2 + 128;
}

/*
 * One slice NAL.  IDR: idr_id and an all-intra picture; else frame_num (pictures since the IDR, mod 16) and an all-skip
 * picture.  The size, 0 if dst is too small.
 */
static inline size_t imola_avc_slice(const ImolaAvc *a, bool idr, unsigned idr_id, unsigned frame_num,
                                     uint8_t *dst, size_t cap)
{
    unsigned mbs = imola_avc_mbs_w(a) * imola_avc_mbs_h(a);
    size_t n = idr ? mbs + 32 : 32;
    uint8_t small[32], *rbsp = idr ? dst + cap - n : small;     /* the IDR's rbsp waits in the end of dst */
    ImolaBw w = { .buf = rbsp, .cap = n };
    size_t out;

    if (idr && cap < n * 2) {
        return 0;
    }
    imola_bw_ue(&w, 0);                         /* first_mb_in_slice */
    imola_bw_ue(&w, idr ? 7 : 5);               /* I / P, whole picture */
    imola_bw_ue(&w, 0);                         /* pps id */
    imola_bw_bits(&w, idr ? 0 : frame_num & 15, 4);
    if (idr) {
        imola_bw_ue(&w, idr_id & 15);
        imola_bw_bits(&w, 0, 2);                /* no_output_of_prior_pics, long_term_reference */
    } else {
        imola_bw_bits(&w, 0, 3);                /* no override, no list modification, no adaptive marking */
    }
    imola_bw_se(&w, 0);                         /* slice_qp_delta */
    imola_bw_ue(&w, 0);                         /* deblocking on */
    imola_bw_se(&w, 0);
    imola_bw_se(&w, 0);
    if (idr) {
        for (unsigned i = 0; i < mbs; i++) {
            imola_bw_bits(&w, 0x27, 8);         /* I_16x16_2_0_0, DC chroma, qp delta 0, no coefficients */
        }
    } else {
        imola_bw_ue(&w, mbs);                   /* mb_skip_run */
    }
    imola_bw_trailing(&w);
    if (w.over) {
        return 0;
    }
    out = imola_avc_nal(dst, idr ? cap - n : cap, 0, idr ? 0x65 : 0x41, rbsp, w.len);
    return out;
}

#endif
