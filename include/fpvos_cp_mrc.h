/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * fpvos_cp_mrc.h — Per-subcarrier 4-antenna MRC + regularized 4x4 MMSE-IRC weight engine
 *                  and lock-free AP <-> CP (416 MHz Cortex-M7) shared-memory protocol.
 *
 * Pure freestanding C (no libc; uses single-precision float with hardware FPv5-SP on CP
 * and compiles identically on host C11 for unit tests and fade benchmarks).
 *
 * Signal & scaling contract (exact 1:1 match with service/ar8030_burst.c):
 *   - For each antenna a in 0..ants-1, the CEVA-XC DSP produces FFT tone bins Y_a[k]
 *     (shifted by a single burst-wide `up` determined from symbol 0 across active chains).
 *   - Header symbols 0..2 are scaled by LEAD (|LEAD| = 0.5) and smoothed over 11 tones
 *     with raised-cosine weights (sum = 2.0) -> per-antenna channel H_a[k].
 *   - Pre-burst quiet-gap 4x4 covariance R_nn (from OP_MEASURE) + clipping exclusion mask
 *     form the regularized spatial precision matrix Q = (R_nn + lambda * I)^-1 (MMSE-IRC)
 *     or diagonal inverse-noise Q = diag(1 / sigma_a^2) (pure MRC).
 *   - Per-subcarrier weights: W_a[k] = round(beta * (Q * h_k)_a) in Q15 int16.
 *   - CEVA-XC OP_MRC4_COMBINE computes:
 *       Z[k] = sum_a ((Y_a[k] * conj(W_a[k])) >> 15)
 *   - Effective matched-filter power:
 *       power[k] = sum_a ((H_a[k].i * W_a[k].i + H_a[k].q * W_a[k].q) >> 15) >= 0
 *   - Because E[Z[k] | s_k] = (1/c_h) * power[k] * s_k and Var(noise in Z[k]) = (beta/c_h^2) * power[k],
 *     Z[k] is ALREADY the exact SNR-weighted matched-filter equalized spectrum matching
 *     ar8030_burst.c's post-channel-multiply stage (for ants==1, Q=1, beta=1 it is bit-identical).
 *   - During data symbols d=0..23, per-antenna scattered pilots (4 x 24*m bins/sym) update
 *     each antenna's H_a[k] independently and refresh W[a][k] + power[k] asynchronously on CP.
 */
#ifndef FPVOS_CP_MRC_H
#define FPVOS_CP_MRC_H

#include <stddef.h>
#include <stdint.h>

#include "fpvos_burst.h"
#include "fpvos_combine.h"

#define FPVOS_CP_MRC_MAGIC        0x4d435046u /* 'FPCM' */
#define FPVOS_CP_MRC_VERSION      1u
#define FPVOS_CP_MRC_MAX_ANTS     4u
#define FPVOS_CP_MRC_MAX_TONES    (4u * FPVOS_BURST_TONES)  /* 1728 */
#define FPVOS_CP_MRC_MAX_PILOTS   (4u * FPVOS_BURST_PILOTS) /* 96 */

/* Uncached AP <-> CP control block in CP DTCM (416 MHz Cortex-M7 CP has 440 KiB DTCM). */
#define FPVOS_CP_CTRL_LOCAL       0x20000100u
#define FPVOS_CP_CTRL_GLOBAL      0x70200100u

/* CP request bitmask (written by AP before incrementing req_seq). */
#define FPVOS_CP_REQ_RESET        (1u << 0) /* reset state for new width/session */
#define FPVOS_CP_REQ_HEADER       (1u << 1) /* estimate H[a][k] from Y_head[3][4][tones] + build W_BUF */
#define FPVOS_CP_REQ_PILOTS       (1u << 2) /* update H[a][k] from data symbol d's 4-ant pilots + refresh W_BUF */

/* Mode flags in req_flags[31:16]. */
#define FPVOS_CP_F_IRC            (1u << 16) /* enable 4x4 regularized MMSE-IRC (else diagonal inverse-noise MRC) */
#define FPVOS_CP_F_FOLLOW         (1u << 17) /* enable per-antenna scattered-pilot channel tracking */

/* Complex int16 matching ar8030_ci16 / CEVA-XC Q15 packing {int16 i, int16 q}. */
typedef struct {
    int16_t i;
    int16_t q;
} fpvos_cp_ci16;

/* Header mark descriptor (mirrors ar8030_burst_tables.mark). */
typedef struct {
    uint16_t at;
    uint8_t  positive;
    uint8_t  pad;
} fpvos_cp_mark;

/*
 * Lock-free AP <-> CP control mailbox in uncached CP DTCM (0x20000100 local / 0x70200100 global).
 * Strict single-writer per field: CP writes magic/ready/ack_seq/w_gen/w_slot/out_*;
 * AP writes req_* only when req_seq == ack_seq.
 */
struct fpvos_cp_ctrl {
    volatile uint32_t magic;            /* +0x00: FPVOS_CP_MRC_MAGIC */
    volatile uint32_t version;          /* +0x04: FPVOS_CP_MRC_VERSION */
    volatile uint32_t ready;            /* +0x08: 1 once CP main loop is ready */
    volatile uint32_t heartbeat;        /* +0x0c: incremented in CP main loop */
    volatile uint32_t req_seq;          /* +0x10: AP increments after filling req_* */
    volatile uint32_t ack_seq;          /* +0x14: CP sets = req_seq after finishing job */
    volatile uint32_t w_gen;            /* +0x18: CP increments after cleaning W_BUF[w_slot] */
    volatile uint32_t w_slot;           /* +0x1c: 0 or 1: active W_BUF slot for CEVA-XC */

    /* CP timing & health counters (416 MHz DWT cycles) */
    volatile uint32_t header_cnt;       /* +0x20 */
    volatile uint32_t pilot_cnt;        /* +0x24 */
    volatile uint32_t last_header_cyc;  /* +0x28 */
    volatile uint32_t max_header_cyc;   /* +0x2c */
    volatile uint32_t last_pilot_cyc;   /* +0x30 */
    volatile uint32_t irc_used_cnt;     /* +0x34: bursts where off-diag IRC was active */
    volatile uint32_t fault_cfsr;       /* +0x38 */
    volatile uint32_t fault_hfsr;       /* +0x3c */

    /* AP -> CP request arguments */
    uint32_t req_flags;                 /* +0x40: FPVOS_CP_REQ_* | FPVOS_CP_F_* */
    uint32_t req_m;                     /* +0x44: 2 (10 MHz) or 4 (20/40 MHz) */
    uint32_t req_ants;                  /* +0x48: 1, 2, or 4 */
    uint32_t req_sym_d;                 /* +0x4c: data symbol index 0..23 for REQ_PILOTS */
    uint32_t req_signs_hint;            /* +0x50: last good sym0 sign table (0 or 1) */
    uint32_t req_clip_mask;             /* +0x54: bit a = antenna a clipped -> exclude */
    uint32_t req_air_id;                /* +0x58: air unit XOR id for sym0 table */
    uint32_t req_y_head_addr;           /* +0x5c: SHARERAM addr of Y_head[3][4][tones] */
    uint32_t req_pilot_addr;            /* +0x60: SHARERAM addr of Y_pilots[4][24*m] */
    uint32_t req_w_buf_addr[2];         /* +0x64..+0x6b: SHARERAM addr of W_BUF[0..1] */
    uint32_t req_said_addr;             /* +0x6c: SHARERAM addr for output said[3][tones] (0=skip) */
    uint32_t req_rates_mask;            /* +0x70: bitmask of allowed rates (0x7f) */
    uint32_t req_lead[3];               /* +0x74..+0x7f: packed Q15 header phase LEAD[0..2] */
    fpvos_comb_cov req_quiet;           /* +0x80: pre-burst 4x4 quiet covariance R_nn */

    /* CP -> AP burst header results (mirrors FPVOS_BURST_AT_NUM fields) */
    int32_t  out_signs;                 /* chosen sym0 table (0 or 1) */
    int32_t  out_slope[2];              /* tone-to-tone phase slope sum */
    int32_t  out_power_sum;             /* sum of effective power[0..tones-1] */
    int32_t  out_along;                 /* sym0 coherence real sum */
    int32_t  out_all;                   /* sym0 coherence L1 sum */
    int32_t  out_rate;                  /* detected rate 1..7 */
    int32_t  out_less;                  /* soft-value border scale factor */
    int32_t  out_shift;                 /* soft-value shift */
    int32_t  out_due;                   /* expected pilot sum / (16 * m) */
    uint32_t out_share_q8[4];           /* per-antenna average combining share (sum ~256) */
    uint32_t out_irc_active;            /* 1 if 4x4 MMSE-IRC off-diag whitening was active */
};

/*
 * SHARERAM W_BUF slot layout (64-byte aligned, written by CP + dcache_clean, read by CEVA-XC DDMA_IN):
 *   +0x0000: W[0][tones]      (4 * tones bytes; 6,912 B for m=4, stride 7,168 B = 0x1C00)
 *   +0x1C00: W[1][tones]
 *   +0x3800: W[2][tones]
 *   +0x5400: W[3][tones]
 *   +0x7000: power_dup[tones] (4 * tones bytes: each tone's int16 power duplicated in lo & hi 16b,
 *                              matching CEVA-XC DMEM POWER layout directly with zero DSP unpack!)
 *   Total per slot: 0x8C00 = 35,840 B (rounded to 0x9000 = 36 KiB; 2 slots = 72 KiB in 0x731a4000..0x731b5fff).
 */
#define FPVOS_CP_W_ANT_STRIDE     0x1c00u /* 7,168 B >= 4 * 1,728 = 6,912 B, 64B aligned */
#define FPVOS_CP_W_POWER_OFF      (4u * FPVOS_CP_W_ANT_STRIDE) /* 0x7000 */
#define FPVOS_CP_W_SLOT_BYTES     0x9000u /* 36 KiB per double-buffer slot */

/* Private CP DTCM working state (~92 KiB; CP has 440 KiB DTCM). */
struct fpvos_cp_mrc_state {
    uint32_t m;
    uint32_t tones;
    uint32_t n_pilots;
    uint32_t ants;
    uint32_t signs;
    uint32_t air_id;
    uint32_t valid_tables;
    uint32_t cur_slot;
    uint32_t irc_active;
    uint32_t excl_mask;

    /* Regularized 4x4 spatial inverse Q = (R_nn + lambda*I)^-1 (Hermitian: Q[i][j] = conj(Q[j][i])). */
    float    q_re[FPVOS_CP_MRC_MAX_ANTS][FPVOS_CP_MRC_MAX_ANTS];
    float    q_im[FPVOS_CP_MRC_MAX_ANTS][FPVOS_CP_MRC_MAX_ANTS];
    float    q_max;                     /* max |Q_ij| */
    float    beta;                      /* burst-wide real positive weight scale */
    int32_t  q_q12_re[FPVOS_CP_MRC_MAX_ANTS][FPVOS_CP_MRC_MAX_ANTS]; /* Q normalized to [-4096, 4096] */
    int32_t  q_q12_im[FPVOS_CP_MRC_MAX_ANTS][FPVOS_CP_MRC_MAX_ANTS];
    int32_t  bq_re[FPVOS_CP_MRC_MAX_ANTS][FPVOS_CP_MRC_MAX_ANTS];    /* beta * Q * 2^bq_shift in [-4096, 4096] */
    int32_t  bq_im[FPVOS_CP_MRC_MAX_ANTS][FPVOS_CP_MRC_MAX_ANTS];
    int32_t  bq_shift;                  /* right-shift to recover Q15 W_a[k] from bq * H */
    int32_t  due;                       /* expected pilot sum / (16 * m) */

    /* Per-antenna, per-subcarrier complex channel estimate H_a[k] (matching ar8030_burst.c scale). */
    fpvos_cp_ci16 h[FPVOS_CP_MRC_MAX_ANTS][FPVOS_CP_MRC_MAX_TONES];

    /* Cached burst geometry tables (regenerated only when m or air_id changes). */
    int8_t   sym0[2][FPVOS_CP_MRC_MAX_TONES];
    uint16_t pilots[24][FPVOS_CP_MRC_MAX_PILOTS];
    int8_t   pilot_signs[24][FPVOS_CP_MRC_MAX_PILOTS];
    uint32_t n_marks;
    fpvos_cp_mark marks[56];

    /* Scratch buffers kept in CP DTCM .bss (440 KiB) so stack usage stays < 2 KiB. */
    fpvos_cp_ci16 scratch_head[3][FPVOS_CP_MRC_MAX_ANTS][FPVOS_CP_MRC_MAX_TONES];
    fpvos_cp_ci16 scratch_first[FPVOS_CP_MRC_MAX_ANTS][FPVOS_CP_MRC_MAX_TONES];
    fpvos_cp_ci16 scratch_h0[FPVOS_CP_MRC_MAX_ANTS][FPVOS_CP_MRC_MAX_TONES];
    fpvos_cp_ci16 scratch_sum[FPVOS_CP_MRC_MAX_ANTS][FPVOS_CP_MRC_MAX_TONES];
    fpvos_cp_ci16 scratch_said[3][FPVOS_CP_MRC_MAX_TONES];
};

/* ---- Freestanding scalar helpers ---- */

static inline fpvos_cp_ci16 fpvos_cp_half_word(uint32_t w) {
    fpvos_cp_ci16 c;
    c.i = (int16_t)(w & 0xffffu);
    c.q = (int16_t)(w >> 16);
    return c;
}

static inline fpvos_cp_ci16 fpvos_cp_mulc16(fpvos_cp_ci16 a, fpvos_cp_ci16 b) {
    fpvos_cp_ci16 c;
    c.i = (int16_t)(((int32_t)a.i * b.i + (int32_t)a.q * b.q) >> 15);
    c.q = (int16_t)(((int32_t)a.q * b.i - (int32_t)a.i * b.q) >> 15);
    return c;
}

static inline int16_t fpvos_cp_sat16(int32_t v) {
    if (v > 32767) return 32767;
    if (v < -32768) return -32768;
    return (int16_t)v;
}

static inline float fpvos_cp_fabsf(float x) { return x < 0.0f ? -x : x; }

static inline float fpvos_cp_sqrtf(float x) {
    if (x <= 0.0f) return 0.0f;
#if defined(__ARM_FP) && (__ARM_FP & 0x4)
    float r;
    __asm__("vsqrt.f32 %0, %1" : "=t"(r) : "t"(x));
    return r;
#else
    /* Fast IEEE-754 seed + 3 Newton-Raphson iterations (~24-bit precision, zero libm). */
    union { float f; uint32_t u; } u = { x };
    u.u = 0x1fbd1df5u + (u.u >> 1);
    float y = u.f;
    y = 0.5f * (y + x / y);
    y = 0.5f * (y + x / y);
    y = 0.5f * (y + x / y);
    return y;
#endif
}

static inline int16_t fpvos_cp_round_i16(float x) {
    int32_t v = (int32_t)(x >= 0.0f ? (x + 0.5f) : (x - 0.5f));
    return fpvos_cp_sat16(v);
}

/* ---- Wide-link pilot & rate-mark table generators (freestanding, mirrors ar8030_rx_wide.c) ---- */

static inline void fpvos_cp_mrc_init_tables(struct fpvos_cp_mrc_state *st, uint32_t m, uint32_t air_id,
                                            const fpvos_cp_mark *marks, uint32_t n_marks) {
    if (m != 1u && m != 2u && m != 4u) return;
    st->m = m;
    st->tones = m * FPVOS_BURST_TONES;
    st->n_pilots = m * FPVOS_BURST_PILOTS;
    st->air_id = air_id & 0xffu;

    /* Symbol 0 reference signs (both paired air_id and unpaired id=0). */
    uint8_t u[FPVOS_BURST_PERIOD], v[FPVOS_BURST_PERIOD];
    fpvos_burst_seq(u, v);
    for (uint32_t w = 0u; w < 2u; w++) {
        int id = (w == 0u) ? (int)(air_id & 0xffu) : 0;
        for (uint32_t i = 0u; i < st->tones; i++) {
            st->sym0[w][i] = (int8_t)fpvos_burst_sym0(u, v, (int)m, id, (int)i);
        }
    }

    /* Pilot positions & signs (exact match to ar8030_tones_wide / ar8030_burst_tables_make). */
    uint8_t aseq[FPVOS_BURST_PERIOD];
    static const uint8_t k_ainit[11] = { 0, 1, 0, 1, 1, 0, 1, 1, 1, 1, 0 };
    for (uint32_t i = 0u; i < 11u; i++) aseq[i] = k_ainit[i];
    for (uint32_t i = 11u; i < FPVOS_BURST_PERIOD; i++) {
        aseq[i] = aseq[i - 2u] ^ aseq[i - 3u] ^ aseq[i - 10u] ^ aseq[i - 11u];
    }

    const int mid = (int)(216u * m + 1u);
    const int p_start = (m >= 4u) ? 0 : (m == 2u ? 96 : 144);
    for (int s = 0; s < 24; s++) {
        const int j = s + 2, p = j / 2, even = (j % 2 == 0);
        const int phi = even ? (1903 + 1364 * p / 3) : (1903 + 1364 * (p - 1) / 3 - (p % 3 == 1));
        const int parity = even ? (p % 3 != 2) : (p % 3 == 2);
        int idx_m = 0, np = 0;
        for (int t = 1 - mid; t < mid; t++) {
            if (t == 0) continue;
            if ((t + 864) % 9 == (8 + 3 * p) % 9) {
                if ((t + 864) % 2 == parity && (uint32_t)np < st->n_pilots) {
                    int raw = t + mid; /* 1..2*mid-1, skipping mid */
                    int row_i = (m > 1u) ? (raw - 1 - (raw > mid ? 1 : 0)) : (raw - (raw > mid ? 1 : 0));
                    st->pilots[s][np] = (uint16_t)row_i;
                    st->pilot_signs[s][np] = aseq[(phi + p_start + idx_m) % FPVOS_BURST_PERIOD] ? 1 : -1;
                    np++;
                }
                idx_m++;
            }
        }
    }

    if (marks && n_marks <= 56u) {
        st->n_marks = n_marks;
        for (uint32_t i = 0u; i < n_marks; i++) st->marks[i] = marks[i];
    }
    st->valid_tables = 1u;
}

/* Built-in wide-link initializer (m = 2 for 10 MHz, m = 4 for 20/40 MHz) using exact ar8030_rx_wide.c marks. */
static inline void fpvos_cp_mrc_init_wide(struct fpvos_cp_mrc_state *st, uint32_t m, uint32_t air_id) {
    static const struct { int16_t tone; uint8_t pos; } k_marks_10m[27] = {
        { -391, 117 }, { -371, 10 }, { -349, 10 }, { -243, 117 }, { -184, 64 }, { -158, 117 }, { -155, 51 },
        { -112, 32 }, { -84, 60 }, { -60, 117 }, { 59, 76 }, { 73, 32 }, { 85, 60 }, { 164, 10 }, { 172, 60 },
        { 210, 10 }, { 284, 63 }, { 289, 117 }, { 299, 60 }, { 300, 76 }, { 309, 95 }, { 335, 76 }, { 355, 117 },
        { 363, 63 }, { 369, 64 }, { 381, 10 }, { 400, 32 },
    };
    static const struct { int16_t tone; uint8_t pos; } k_marks_20m[56] = {
        { 16, 10 }, { 42, 51 }, { 55, 117 }, { 57, 117 }, { 63, 76 }, { 84, 51 }, { 117, 10 }, { 119, 10 },
        { 132, 117 }, { 172, 117 }, { 189, 10 }, { 190, 51 }, { 248, 32 }, { 254, 117 }, { 264, 32 }, { 275, 76 },
        { 282, 67 }, { 317, 10 }, { 318, 95 }, { 321, 67 }, { 343, 117 }, { 382, 63 }, { 464, 60 }, { 474, 51 },
        { 475, 10 }, { 484, 117 }, { 505, 67 }, { 536, 10 }, { 556, 63 }, { 561, 63 }, { 565, 10 }, { 581, 10 },
        { 600, 63 }, { 605, 32 }, { 614, 64 }, { 618, 10 }, { 626, 10 }, { 637, 117 }, { 640, 63 }, { 641, 117 },
        { 652, 10 }, { 685, 64 }, { 688, 10 }, { 693, 95 }, { 697, 67 }, { 698, 32 }, { 708, 95 }, { 711, 10 },
        { 741, 60 }, { 787, 76 }, { 794, 67 }, { 813, 51 }, { 819, 117 }, { 828, 64 }, { 832, 67 }, { 841, 95 },
    };
    fpvos_cp_mark mk[56];
    uint32_t nm = 0u;
    if (m == 2u) {
        nm = 27u;
        for (uint32_t i = 0u; i < nm; i++) {
            int32_t t = k_marks_10m[i].tone;
            mk[i].at = (uint16_t)(t + 432 - (t > 0 ? 1 : 0));
            mk[i].positive = k_marks_10m[i].pos;
            mk[i].pad = 0u;
        }
    } else if (m == 4u) {
        nm = 56u;
        for (uint32_t i = 0u; i < nm; i++) {
            int32_t t = k_marks_20m[i].tone;
            mk[i].at = (uint16_t)(t + 864 - (t > 0 ? 1 : 0));
            mk[i].positive = k_marks_20m[i].pos;
            mk[i].pad = 0u;
        }
    }
    fpvos_cp_mrc_init_tables(st, m, air_id, mk, nm);
}

/* ---- Exact 4x4 Hermitian Cholesky & Regularized MMSE-IRC Spatial Precision Matrix ---- */

/*
 * Build regularized 4x4 spatial inverse Q = (R_nn + lambda*I)^-1 from pre-burst quiet covariance.
 * - Excludes antennas in `clip_mask` (row/col zeroed in Q -> guaranteed zero weight).
 * - If `irc_en == 0` or off-diagonal correlation is weak (< 0.12), uses clean diagonal inverse-noise
 *   Q = diag(1 / sigma_a^2) (exact inverse-noise MRC).
 * - Otherwise computes exact 4x4 Hermitian Cholesky L L^H = R_reg and solves L L^H Q = I.
 * Returns 1 if full off-diagonal MMSE-IRC is active, 0 if diagonal MRC was used.
 */
static inline uint32_t fpvos_cp_build_precision(const fpvos_comb_cov *quiet, uint32_t ants,
                                                uint32_t clip_mask, int irc_en,
                                                float q_re[FPVOS_CP_MRC_MAX_ANTS][FPVOS_CP_MRC_MAX_ANTS],
                                                float q_im[FPVOS_CP_MRC_MAX_ANTS][FPVOS_CP_MRC_MAX_ANTS]) {
    if (ants > FPVOS_CP_MRC_MAX_ANTS) ants = FPVOS_CP_MRC_MAX_ANTS;
    for (uint32_t i = 0u; i < FPVOS_CP_MRC_MAX_ANTS; i++) {
        for (uint32_t j = 0u; j < FPVOS_CP_MRC_MAX_ANTS; j++) {
            q_re[i][j] = 0.0f;
            q_im[i][j] = 0.0f;
        }
    }
    if (!quiet || ants == 0u) {
        for (uint32_t i = 0u; i < ants; i++) {
            if (!(clip_mask & (1u << i))) q_re[i][i] = 1.0f;
        }
        return 0u;
    }

    /* Safety guard: never exclude every antenna. */
    uint32_t active_mask = ((1u << ants) - 1u) & ~clip_mask;
    if (active_mask == 0u) active_mask = (1u << ants) - 1u;

    float r_re[4][4], r_im[4][4];
    float max_d = 0.0f;
    for (uint32_t i = 0u; i < 4u; i++) {
        for (uint32_t j = 0u; j < 4u; j++) { r_re[i][j] = 0.0f; r_im[i][j] = 0.0f; }
    }
    for (uint32_t i = 0u; i < ants; i++) {
        if (!(active_mask & (1u << i))) continue;
        float d = (float)(quiet->p[i] > FPVOS_COMB_FLOOR ? quiet->p[i] : FPVOS_COMB_FLOOR);
        r_re[i][i] = d;
        if (d > max_d) max_d = d;
    }
    if (max_d <= 0.0f) {
        for (uint32_t i = 0u; i < ants; i++) {
            if (active_mask & (1u << i)) q_re[i][i] = 1.0f;
        }
        return 0u;
    }

    /* Normalize R_nn by max_d so all entries are O(1). */
    const float inv_max = 1.0f / max_d;
    for (uint32_t i = 0u; i < ants; i++) {
        if (active_mask & (1u << i)) {
            r_re[i][i] *= inv_max;
            if (r_re[i][i] < 0.02f) r_re[i][i] = 0.02f; /* prevent extreme single-chain boost */
        }
    }

    float max_rho2 = 0.0f;
    for (uint32_t i = 0u, k = 0u; i < ants; i++) {
        for (uint32_t j = i + 1u; j < ants; j++, k++) {
            if (!(active_mask & (1u << i)) || !(active_mask & (1u << j))) continue;
            float xr = (float)quiet->x[k][0] * inv_max;
            float xi = (float)quiet->x[k][1] * inv_max;
            /* Clamp cross-term magnitude strictly below Cauchy-Schwarz bound sqrt(r_ii * r_jj). */
            float mag2 = xr * xr + xi * xi;
            float bound2 = r_re[i][i] * r_re[j][j];
            if (bound2 > 1e-12f) {
                float rho2 = mag2 / bound2;
                if (rho2 > max_rho2) max_rho2 = rho2;
                if (rho2 > 0.999f) {
                    float sc = fpvos_cp_sqrtf(0.999f / rho2);
                    xr *= sc;
                    xi *= sc;
                }
            }
            /* Note: fpvos_comb_cov stores x[k] = E[x_i * conj(x_j)] = R_{ij}. */
            r_re[i][j] = xr;  r_im[i][j] = xi;
            r_re[j][i] = xr;  r_im[j][i] = -xi;
        }
    }

    /* If IRC disabled, single antenna, or negligible spatial correlation (rho < 0.12), use diagonal MRC. */
    if (!irc_en || ants < 2u || max_rho2 < 0.0144f) {
        for (uint32_t i = 0u; i < ants; i++) {
            if (active_mask & (1u << i)) q_re[i][i] = 1.0f / r_re[i][i];
        }
        return 0u;
    }

    /* Diagonal loading (regularized MMSE-IRC): R_reg = R_nn + lambda * I.
     * Small loading (0.5% of strongest noise variance) preserves >25 dB interferer nulling
     * while guaranteeing positive-definiteness even under rank-1 interference. */
    const float diag_load = 0.005f;
    for (uint32_t i = 0u; i < ants; i++) {
        if (active_mask & (1u << i)) r_re[i][i] += diag_load;
        else                         r_re[i][i] = 1.0f; /* identity dummy on excluded chain */
    }

    /* Hermitian Cholesky: R_reg = L * L^H (lower triangular L, real positive diagonal). */
    float l_re[4][4], l_im[4][4];
    for (uint32_t i = 0u; i < 4u; i++) {
        for (uint32_t j = 0u; j < 4u; j++) { l_re[i][j] = 0.0f; l_im[i][j] = 0.0f; }
    }
    for (uint32_t i = 0u; i < ants; i++) {
        for (uint32_t j = 0u; j <= i; j++) {
            float sr = r_re[i][j];
            float si = r_im[i][j];
            for (uint32_t p = 0u; p < j; p++) {
                /* -= L[i][p] * conj(L[j][p]) */
                sr -= l_re[i][p] * l_re[j][p] + l_im[i][p] * l_im[j][p];
                si -= l_im[i][p] * l_re[j][p] - l_re[i][p] * l_im[j][p];
            }
            if (i == j) {
                if (sr <= 1e-6f) {
                    /* Numerically singular -> fall back cleanly to diagonal inverse-noise MRC. */
                    for (uint32_t a = 0u; a < ants; a++) {
                        if (active_mask & (1u << a)) q_re[a][a] = 1.0f / r_re[a][a];
                    }
                    return 0u;
                }
                l_re[i][i] = fpvos_cp_sqrtf(sr);
                l_im[i][i] = 0.0f;
            } else {
                float inv_d = 1.0f / l_re[j][j];
                l_re[i][j] = sr * inv_d;
                l_im[i][j] = si * inv_d;
            }
        }
    }

    /* Solve L * L^H * q_col = e_c for each active column c. */
    for (uint32_t c = 0u; c < ants; c++) {
        if (!(active_mask & (1u << c))) continue;
        float yr[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
        float yi[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
        /* Forward solve: L * y = e_c */
        for (uint32_t i = c; i < ants; i++) {
            float sr = (i == c) ? 1.0f : 0.0f;
            float si = 0.0f;
            for (uint32_t p = c; p < i; p++) {
                sr -= l_re[i][p] * yr[p] - l_im[i][p] * yi[p];
                si -= l_re[i][p] * yi[p] + l_im[i][p] * yr[p];
            }
            float inv_d = 1.0f / l_re[i][i];
            yr[i] = sr * inv_d;
            yi[i] = si * inv_d;
        }
        /* Backward solve: L^H * x = y */
        float xr[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
        float xi[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
        for (int i = (int)ants - 1; i >= 0; i--) {
            float sr = yr[i];
            float si = yi[i];
            for (uint32_t p = (uint32_t)i + 1u; p < ants; p++) {
                /* (L^H)[i][p] = conj(L[p][i]) */
                sr -= l_re[p][i] * xr[p] + l_im[p][i] * xi[p];
                si -= l_re[p][i] * xi[p] - l_im[p][i] * xr[p];
            }
            float inv_d = 1.0f / l_re[i][i];
            xr[i] = sr * inv_d;
            xi[i] = si * inv_d;
        }
        for (uint32_t i = 0u; i < ants; i++) {
            if (active_mask & (1u << i)) {
                q_re[i][c] = xr[i];
                q_im[i][c] = xi[i];
            }
        }
    }
    return 1u;
}

/* ---- 11-tone raised-cosine smoother (sum = 2.0, exact match to ar8030_burst.c) ---- */

static inline void fpvos_cp_smooth11(const fpvos_cp_ci16 *x, fpvos_cp_ci16 *y, uint32_t n) {
    static const int16_t w[6] = { 10922, 10191, 8192, 5461, 2731, 732 };
    for (uint32_t t = 0u; t < n; t++) {
        int32_t sr = ((int32_t)x[t].i * w[0]) >> 15;
        int32_t sq = ((int32_t)x[t].q * w[0]) >> 15;
        for (uint32_t i = 1u; i < 6u; i++) {
            uint32_t lo = (t >= i) ? (t - i) : (i - t);
            uint32_t hi = (t + i < n) ? (t + i) : (2u * n - 2u - t - i);
            int32_t ar = (int32_t)x[lo].i + (int32_t)x[hi].i;
            int32_t aq = (int32_t)x[lo].q + (int32_t)x[hi].q;
            sr += (ar * w[i]) >> 15;
            sq += (aq * w[i]) >> 15;
        }
        y[t].i = fpvos_cp_sat16(sr);
        y[t].q = fpvos_cp_sat16(sq);
    }
}

/* ---- Quantize Q and (beta * Q) to fixed-point for pure-integer 1,728-tone inner loops ---- */

static inline void fpvos_cp_quantize_q(struct fpvos_cp_mrc_state *st) {
    float qm = 0.0f;
    for (uint32_t a = 0u; a < st->ants; a++) {
        for (uint32_t b = 0u; b < st->ants; b++) {
            float ar = fpvos_cp_fabsf(st->q_re[a][b]);
            float ai = fpvos_cp_fabsf(st->q_im[a][b]);
            if (ar > qm) qm = ar;
            if (ai > qm) qm = ai;
        }
    }
    if (qm < 1e-9f) qm = 1.0f;
    st->q_max = qm;
    const float sc = 4096.0f / qm;
    for (uint32_t a = 0u; a < FPVOS_CP_MRC_MAX_ANTS; a++) {
        for (uint32_t b = 0u; b < FPVOS_CP_MRC_MAX_ANTS; b++) {
            if (a < st->ants && b < st->ants) {
                float r = st->q_re[a][b] * sc;
                float i = st->q_im[a][b] * sc;
                st->q_q12_re[a][b] = (int32_t)(r >= 0.0f ? (r + 0.5f) : (r - 0.5f));
                st->q_q12_im[a][b] = (int32_t)(i >= 0.0f ? (i + 0.5f) : (i - 0.5f));
            } else {
                st->q_q12_re[a][b] = 0;
                st->q_q12_im[a][b] = 0;
            }
        }
    }
}

static inline void fpvos_cp_quantize_bq(struct fpvos_cp_mrc_state *st) {
    const float max_bq = st->beta * st->q_max;
    int32_t sh = 0;
    float sc = 1.0f;
    if (max_bq > 1e-12f) {
        while (max_bq * sc < 2048.0f && sh < 24) { sc *= 2.0f; sh++; }
        while (max_bq * sc > 4096.0f && sh > -8) { sc *= 0.5f; sh--; }
    }
    st->bq_shift = sh;
    const float bsc = st->beta * sc;
    for (uint32_t a = 0u; a < FPVOS_CP_MRC_MAX_ANTS; a++) {
        for (uint32_t b = 0u; b < FPVOS_CP_MRC_MAX_ANTS; b++) {
            if (a < st->ants && b < st->ants) {
                float r = st->q_re[a][b] * bsc;
                float i = st->q_im[a][b] * bsc;
                st->bq_re[a][b] = (int32_t)(r >= 0.0f ? (r + 0.5f) : (r - 0.5f));
                st->bq_im[a][b] = (int32_t)(i >= 0.0f ? (i + 0.5f) : (i - 0.5f));
            } else {
                st->bq_re[a][b] = 0;
                st->bq_im[a][b] = 0;
            }
        }
    }
}

/* ---- Synthesize Q15 per-subcarrier W[ants][tones] + effective power[tones] from H + Q ---- */

static inline int32_t fpvos_cp_synth_weights(struct fpvos_cp_mrc_state *st, int recompute_beta,
                                             fpvos_cp_ci16 *w_out[FPVOS_CP_MRC_MAX_ANTS],
                                             int16_t *power_out,
                                             uint32_t share_q8[FPVOS_CP_MRC_MAX_ANTS]) {
    const uint32_t n = st->tones, ants = st->ants;
    if (recompute_beta) {
        /* Pure-integer peak scan over normalized Q (|q_q12| <= 4096 -> |u| <= 2^30, zero overflow):
         *   1) max |W_a[k]| <= 22000 (safe Q15 headroom, zero int16 saturation in OP_MRC4_COMBINE)
         *   2) max effective power[k] = sum_a (H_a * W_a^*) / 32768 <= 24000
         *   3) For single antenna (ants==1, Q=1): beta = 1.0 gives exact W_0 = H_0! */
        int32_t max_u = 1;
        int64_t max_g = 1;
        for (uint32_t k = 0u; k < n; k++) {
            int32_t hr[4], hi[4];
            for (uint32_t a = 0u; a < ants; a++) {
                hr[a] = st->h[a][k].i;
                hi[a] = st->h[a][k].q;
            }
            int64_t gk = 0;
            for (uint32_t a = 0u; a < ants; a++) {
                int32_t ur = 0, ui = 0;
                for (uint32_t b = 0u; b < ants; b++) {
                    ur += st->q_q12_re[a][b] * hr[b] - st->q_q12_im[a][b] * hi[b];
                    ui += st->q_q12_re[a][b] * hi[b] + st->q_q12_im[a][b] * hr[b];
                }
                int32_t au = ur < 0 ? -ur : ur;
                int32_t av = ui < 0 ? -ui : ui;
                if (au > max_u) max_u = au;
                if (av > max_u) max_u = av;
                gk += (int64_t)hr[a] * (ur >> 4) + (int64_t)hi[a] * (ui >> 4);
            }
            if (gk > max_g) max_g = gk;
        }
        /* True max_u_float = max_u * (q_max / 4096); true max_g_float = max_g * (q_max / 256). */
        const float q_scale = st->q_max * (1.0f / 4096.0f);
        const float max_uf = (float)max_u * q_scale;
        /* Avoid 64-bit -> float helper (__aeabi_l2f) on bare-metal soft-ABI by splitting hi/lo 32-bit. */
        const uint32_t mg_hi = (uint32_t)((uint64_t)max_g >> 32);
        const uint32_t mg_lo = (uint32_t)(uint64_t)max_g;
        const float max_gf = ((float)mg_hi * 4294967296.0f + (float)mg_lo) * (st->q_max * (1.0f / 256.0f));
        const float b_w = 22000.0f / (max_uf > 1.0f ? max_uf : 1.0f);
        const float b_p = (24000.0f * 32768.0f) / (max_gf > 1.0f ? max_gf : 1.0f);
        st->beta = (b_w < b_p) ? b_w : b_p;
        if (ants == 1u && st->q_re[0][0] > 0.99f && st->q_re[0][0] < 1.01f && st->beta > 1.0f) {
            st->beta = 1.0f; /* exact unity identity with ar8030_burst.c for 1-ant */
        }
        fpvos_cp_quantize_bq(st);
    }

    const int32_t sh = st->bq_shift;
    const int32_t rnd = (sh > 0 && sh < 30) ? (1 << (sh - 1)) : 0;
    int32_t power_sum = 0;
    uint32_t ant_e[4] = { 0u, 0u, 0u, 0u };

    for (uint32_t k = 0u; k < n; k++) {
        int32_t hr[4], hi[4];
        for (uint32_t a = 0u; a < ants; a++) {
            hr[a] = st->h[a][k].i;
            hi[a] = st->h[a][k].q;
        }
        int32_t pk = 0;
        for (uint32_t a = 0u; a < ants; a++) {
            int32_t ur = 0, ui = 0;
            for (uint32_t b = 0u; b < ants; b++) {
                ur += st->bq_re[a][b] * hr[b] - st->bq_im[a][b] * hi[b];
                ui += st->bq_re[a][b] * hi[b] + st->bq_im[a][b] * hr[b];
            }
            int16_t wi, wq;
            if (sh > 0) {
                wi = fpvos_cp_sat16((ur + rnd) >> sh);
                wq = fpvos_cp_sat16((ui + rnd) >> sh);
            } else if (sh < 0) {
                int32_t ls = -sh;
                int32_t vr = (ur > (32767 >> ls)) ? 32767 : (ur < (-32768 >> ls)) ? -32768 : (ur << ls);
                int32_t vq = (ui > (32767 >> ls)) ? 32767 : (ui < (-32768 >> ls)) ? -32768 : (ui << ls);
                wi = (int16_t)vr;
                wq = (int16_t)vq;
            } else {
                wi = fpvos_cp_sat16(ur);
                wq = fpvos_cp_sat16(ui);
            }
            w_out[a][k].i = wi;
            w_out[a][k].q = wq;
            int32_t contrib = (hr[a] * wi + hi[a] * wq) >> 15;
            pk += contrib;
            if (contrib > 0) ant_e[a] += (uint32_t)contrib;
        }
        for (uint32_t a = ants; a < FPVOS_CP_MRC_MAX_ANTS; a++) {
            if (w_out[a]) { w_out[a][k].i = 0; w_out[a][k].q = 0; }
        }
        if (pk < 0) pk = 0;
        if (pk > 32767) pk = 32767;
        power_out[k] = (int16_t)pk;
        power_sum += pk;
    }

    if (share_q8) {
        uint32_t tot = ant_e[0] + ant_e[1] + ant_e[2] + ant_e[3];
        for (uint32_t a = 0u; a < 4u; a++) {
            share_q8[a] = (tot > 0u) ? ((ant_e[a] * 256u + (tot >> 1)) / tot) : 0u;
        }
    }
    return power_sum;
}

/* ---- Single-pass per-subcarrier 4-ant MRC/IRC combiner (bit-exact C ref for CEVA-XC OP_MRC4_COMBINE) ---- */

static inline void fpvos_cp_mrc_combine_row(const fpvos_cp_ci16 *const y_in[FPVOS_CP_MRC_MAX_ANTS],
                                            const fpvos_cp_ci16 *const w_in[FPVOS_CP_MRC_MAX_ANTS],
                                            uint32_t ants, uint32_t n_tones,
                                            fpvos_cp_ci16 *z_out) {
    for (uint32_t k = 0u; k < n_tones; k++) {
        int32_t re = 0, im = 0;
        for (uint32_t a = 0u; a < ants; a++) {
            fpvos_cp_ci16 p = fpvos_cp_mulc16(y_in[a][k], w_in[a][k]);
            re += p.i;
            im += p.q;
        }
        z_out[k].i = fpvos_cp_sat16(re);
        z_out[k].q = fpvos_cp_sat16(im);
    }
}

/* ---- Full burst header estimation + weight synthesis (runs on CP once per burst) ---- */

struct fpvos_cp_header_out {
    int32_t  signs;
    int32_t  slope[2];
    int32_t  power_sum;
    int32_t  along;
    int32_t  all;
    int32_t  rate;
    int32_t  less;
    int32_t  shift;
    int32_t  due;
    uint32_t share_q8[4];
    uint32_t irc_active;
};

/* Internal helper: run channel estimation for one sym0 sign table (0 or 1). */
static inline void fpvos_cp_est_header_once(struct fpvos_cp_mrc_state *st,
                                            const fpvos_cp_ci16 *const head[3][FPVOS_CP_MRC_MAX_ANTS],
                                            uint32_t signs,
                                            fpvos_cp_ci16 *w_out[FPVOS_CP_MRC_MAX_ANTS],
                                            int16_t *power_out,
                                            fpvos_cp_ci16 *said_out[3],
                                            struct fpvos_cp_header_out *res) {
    const uint32_t n = st->tones, ants = st->ants;
    fpvos_cp_ci16 (*first)[FPVOS_CP_MRC_MAX_TONES] = st->scratch_first;
    fpvos_cp_ci16 (*h0)[FPVOS_CP_MRC_MAX_TONES]    = st->scratch_h0;
    fpvos_cp_ci16 (*sum)[FPVOS_CP_MRC_MAX_TONES]   = st->scratch_sum;

    /* 1. Initial channel estimate per antenna from symbol 0 (even tones, smoothed over 11 tones). */
    for (uint32_t a = 0u; a < ants; a++) {
        for (uint32_t i = 0u; i < n; i++) {
            int32_t sg = st->sym0[signs][i];
            fpvos_cp_ci16 ref;
            ref.i = (int16_t)(sg * FPVOS_BURST_SYM0_RE);
            ref.q = (int16_t)(sg * FPVOS_BURST_SYM0_IM);
            first[a][i] = fpvos_cp_mulc16(head[0][a][i], ref);
        }
        fpvos_cp_smooth11(first[a], h0[a], n);
        for (uint32_t i = 0u; i < n; i++) sum[a][i] = first[a][i];
    }

    /* 2. Joint 4-antenna BPSK sign decision on header symbols 1 & 2 using full spatial precision
     *    matrix Q (u0 = Q * h0, vote = Re(u0^H * head[s])) in pure integer arithmetic so strong
     *    correlated interferers are already nulled before deciding header BPSK signs! */
    for (uint32_t i = 0u; i < n; i++) {
        int32_t u0r[4], u0i[4];
        for (uint32_t a = 0u; a < ants; a++) {
            int32_t ur = 0, ui = 0;
            for (uint32_t b = 0u; b < ants; b++) {
                int32_t hr = h0[b][i].i, hi = h0[b][i].q;
                ur += st->q_q12_re[a][b] * hr - st->q_q12_im[a][b] * hi;
                ui += st->q_q12_re[a][b] * hi + st->q_q12_im[a][b] * hr;
            }
            u0r[a] = ur >> 12;
            u0i[a] = ui >> 12;
        }
        for (uint32_t s = 1u; s < 3u; s++) {
            int64_t vote = 0;
            for (uint32_t a = 0u; a < ants; a++) {
                vote += (int64_t)head[s][a][i].i * u0r[a] + (int64_t)head[s][a][i].q * u0i[a];
            }
            int neg = (vote < 0) ? 1 : 0;
            for (uint32_t a = 0u; a < ants; a++) {
                int32_t vi = head[s][a][i].i;
                int32_t vq = head[s][a][i].q;
                if (neg) { vi = -vi; vq = -vq; }
                sum[a][i].i = fpvos_cp_sat16((int32_t)sum[a][i].i + vi);
                sum[a][i].q = fpvos_cp_sat16((int32_t)sum[a][i].q + vq);
            }
        }
    }
    for (uint32_t a = 0u; a < ants; a++) {
        fpvos_cp_smooth11(sum[a], st->h[a], n);
    }

    /* 3. Synthesize per-subcarrier Q15 MRC/IRC weights W[a][k] + effective power[k]. */
    res->power_sum = fpvos_cp_synth_weights(st, 1, w_out, power_out, res->share_q8);

    /* 4. Combined header symbols `said[0..2][k]` + tone-to-tone slope + sym0 coherence. */
    int32_t slope_r = 0, slope_i = 0, along = 0, all = 0;
    for (uint32_t i = 0u; i < n; i++) {
        /* Combined symbol 0 (with sym0 reference stripped) & header symbols 1..2 */
        int32_t s0r = 0, s0i = 0, s1r = 0, s1i = 0, s2r = 0, s2i = 0;
        int32_t slr = 0, sli = 0;
        for (uint32_t a = 0u; a < ants; a++) {
            fpvos_cp_ci16 p0 = fpvos_cp_mulc16(first[a][i], w_out[a][i]);
            fpvos_cp_ci16 p1 = fpvos_cp_mulc16(head[1][a][i], w_out[a][i]);
            fpvos_cp_ci16 p2 = fpvos_cp_mulc16(head[2][a][i], w_out[a][i]);
            s0r += p0.i; s0i += p0.q;
            s1r += p1.i; s1i += p1.q;
            s2r += p2.i; s2i += p2.q;
            if (i + 1u < n) {
                /* Channel phase slope weighted by W_a[i] (so stronger/cleaner antennas dominate) */
                fpvos_cp_ci16 sl = fpvos_cp_mulc16(st->h[a][i + 1u], w_out[a][i]);
                slr += sl.i;
                sli += sl.q;
            }
        }
        fpvos_cp_ci16 z0 = { fpvos_cp_sat16(s0r), fpvos_cp_sat16(s0i) };
        fpvos_cp_ci16 z1 = { fpvos_cp_sat16(s1r), fpvos_cp_sat16(s1i) };
        fpvos_cp_ci16 z2 = { fpvos_cp_sat16(s2r), fpvos_cp_sat16(s2i) };
        if (said_out && said_out[0]) said_out[0][i] = z0;
        if (said_out && said_out[1]) said_out[1][i] = z1;
        if (said_out && said_out[2]) said_out[2][i] = z2;
        slope_r += slr;
        slope_i += sli;
        along += z0.i;
        all += (z0.i < 0 ? -z0.i : z0.i) + (z0.q < 0 ? -z0.q : z0.q);
    }
    res->slope[0] = slope_r;
    res->slope[1] = slope_i;
    res->along = along;
    res->all = all;
}

static inline void fpvos_cp_mrc_header(struct fpvos_cp_mrc_state *st,
                                       const fpvos_cp_ci16 *const y_head[3][FPVOS_CP_MRC_MAX_ANTS],
                                       const uint32_t lead[3],
                                       const fpvos_comb_cov *quiet,
                                       uint32_t ants, uint32_t clip_mask, int irc_en,
                                       uint32_t signs_hint, uint32_t rates_mask,
                                       fpvos_cp_ci16 *w_out[FPVOS_CP_MRC_MAX_ANTS],
                                       int16_t *power_out,
                                       fpvos_cp_ci16 *said_out[3],
                                       struct fpvos_cp_header_out *res) {
    const uint32_t n = st->tones;
    if (ants < 1u) ants = 1u;
    if (ants > FPVOS_CP_MRC_MAX_ANTS) ants = FPVOS_CP_MRC_MAX_ANTS;
    st->ants = ants;
    st->excl_mask = clip_mask;
    st->irc_active = fpvos_cp_build_precision(quiet, ants, clip_mask, irc_en, st->q_re, st->q_im);
    fpvos_cp_quantize_q(st);
    res->irc_active = st->irc_active;

    /* Apply header symbol phase LEAD[0..2] (exact match to ar8030_burst_symbol k < 3). */
    const fpvos_cp_ci16 *head_ptr[3][FPVOS_CP_MRC_MAX_ANTS];
    for (uint32_t s = 0u; s < 3u; s++) {
        fpvos_cp_ci16 ld = fpvos_cp_half_word(lead[s]);
        for (uint32_t a = 0u; a < ants; a++) {
            for (uint32_t i = 0u; i < n; i++) {
                st->scratch_head[s][a][i] = fpvos_cp_mulc16(y_head[s][a][i], ld);
            }
            head_ptr[s][a] = st->scratch_head[s][a];
        }
    }

    /* Scratch said buffer if caller didn't supply one (needed for rate mark detection). */
    fpvos_cp_ci16 *sp[3];
    for (uint32_t s = 0u; s < 3u; s++) {
        sp[s] = (said_out && said_out[s]) ? said_out[s] : st->scratch_said[s];
    }

    uint32_t sg = signs_hint & 1u;
    fpvos_cp_est_header_once(st, head_ptr, sg, w_out, power_out, sp, res);
    if (!FPVOS_SYM0_SURE(res->along, res->all)) {
        int32_t along0 = res->along, all0 = res->all;
        sg ^= 1u;
        fpvos_cp_est_header_once(st, head_ptr, sg, w_out, power_out, sp, res);
        if ((int64_t)(res->along >> 11) * (all0 >> 11) < (int64_t)(along0 >> 11) * (res->all >> 11)) {
            sg ^= 1u;
            fpvos_cp_est_header_once(st, head_ptr, sg, w_out, power_out, sp, res);
        }
    }
    st->signs = sg;
    res->signs = (int32_t)sg;

    /* Rate detection from header marks (exact match to ar8030_burst.c header()). */
    int32_t rsum[FPVOS_BURST_RATES] = { 0, 0, 0, 0, 0, 0, 0 };
    int32_t best_r = -2147483647;
    res->rate = 1;
    for (uint32_t k = 0u; k < st->n_marks; k++) {
        uint32_t at = st->marks[k].at;
        int32_t v = sp[1u + at / n][at % n].i;
        for (uint32_t r = 0u; r < FPVOS_BURST_RATES; r++) {
            rsum[r] += ((st->marks[k].positive >> r) & 1u) ? v : -v;
        }
    }
    for (uint32_t r = 0u; r < FPVOS_BURST_RATES; r++) {
        if (((rates_mask >> r) & 1u) && rsum[r] > best_r) {
            best_r = rsum[r];
            res->rate = (int32_t)(r + 1u);
        }
    }

    /* Soft-value scaling factors (exact match to ar8030_burst.c header()). */
    const int32_t pwr = res->power_sum / (int32_t)st->m;
    const int32_t mean = pwr >> 4;
    const int32_t due = ((pwr >> 9) * 21183) >> 15;
    int32_t less = (mean > 5829) ? (191010960 / mean) : 32767;
    if (res->rate == 7) less = (less * 31978) >> 15; /* MCS 10: 4/sqrt(42) */
    int32_t up = -8;
    uint64_t due2 = (uint64_t)(int64_t)due * (uint64_t)(int64_t)due;
    uint32_t high = (uint32_t)((due2 + due2 / 2u) >> 8);
    for (; up < 15 && high < (1u << 23); up++) high <<= 1;

    res->less = less;
    res->shift = up;
    res->due = due;
    st->due = due;
}

/* ---- Per-antenna scattered-pilot channel tracking within a burst (runs on CP) ---- */

static inline int32_t fpvos_cp_doubled(int32_t *re, int32_t *im) {
    int32_t seen = (*re ^ (*re >> 31)) | (*im ^ (*im >> 31));
    int32_t n = 0;
    for (; n < 6 && seen < 8192; n++) { seen *= 2; *re *= 2; *im *= 2; }
    return n;
}

/*
 * Update per-antenna channel estimates H[a][0..tones-1] from data symbol `d` (0..23)'s
 * scattered pilot bins `y_pilots[a][0..n_pilots-1]` (4x96 at 20/40 MHz, 4x48 at 10 MHz),
 * reading active combining weights `w_in` (may alias `w_out`) and writing refreshed Q15
 * W_BUF (`w_out`, `power_out`) using the burst's fixed `Q` and `beta`.
 *
 * Uses one joint common-phase reference across all active antennas (so relative inter-antenna
 * phases track true differential Doppler/multipath without per-antenna phase drift!) and
 * per-antenna 7-pilot raised-cosine residual smoothing with noise-adaptive step gain.
 * Returns 1 if weights were updated, 0 if symbol SNR was too weak to update safely.
 */
static inline int fpvos_cp_mrc_follow(struct fpvos_cp_mrc_state *st, uint32_t d,
                                      const fpvos_cp_ci16 *const y_pilots[FPVOS_CP_MRC_MAX_ANTS],
                                      const fpvos_cp_ci16 *const w_in[FPVOS_CP_MRC_MAX_ANTS],
                                      fpvos_cp_ci16 *w_out[FPVOS_CP_MRC_MAX_ANTS],
                                      int16_t *power_out) {
    static const int16_t kw[4] = { 8192, 6992, 4096, 1200 }; /* raised cosine over 7 pilots, sum 1 */
    if (d >= 24u || st->due <= 0) return 0;
    const uint32_t np = st->n_pilots, n = st->tones, ants = st->ants;

    /* 1. Compute joint combined pilot sum across all active antennas using current w_in[a][pilot]. */
    int32_t cre = 0, cim = 0;
    for (uint32_t j = 0u; j < np; j++) {
        uint32_t pt = st->pilots[d][j];
        int32_t sg = st->pilot_signs[d][j];
        for (uint32_t a = 0u; a < ants; a++) {
            fpvos_cp_ci16 v = fpvos_cp_mulc16(y_pilots[a][j], w_in[a][pt]);
            cre += v.i * sg;
            cim += v.q * sg;
        }
    }
    cre >>= (4u + st->m / 2u);
    cim >>= (4u + st->m / 2u);
    int32_t dbl = fpvos_cp_doubled(&cre, &cim);
    int32_t half = (st->due << dbl) >> 1;
    int32_t size = (int32_t)(((uint32_t)(cre * cre) + (uint32_t)(cim * cim)) >> 13);
    if (half > 32767 || size < 4096 || size < ((half * half) >> 13)) return 0;

    /* Common derotation + scale factor g (shared across all 4 antennas -> preserves inter-antenna phase!). */
    const int32_t r = (half * 22528) / size;
    fpvos_cp_ci16 g;
    g.i = (int16_t)((cre * r) >> 13);
    g.q = (int16_t)((cim * r) >> 13);

    /* 2. Per-antenna residual estimation, 7-pilot raised-cosine smoothing, and piecewise-linear update. */
    const uint32_t n_nodes = n / 16u + 1u;
    const int32_t first = (int32_t)st->pilots[d][0];
    fpvos_cp_ci16 off[FPVOS_CP_MRC_MAX_PILOTS];
    fpvos_cp_ci16 even[FPVOS_CP_MRC_MAX_PILOTS];
    fpvos_cp_ci16 node[FPVOS_CP_MRC_MAX_TONES / 16u + 2u];

    int any_updated = 0;
    for (uint32_t a = 0u; a < ants; a++) {
        if (st->excl_mask & (1u << a)) continue;
        int32_t raw = 0, left = 0;
        for (uint32_t j = 0u; j < np; j++) {
            uint32_t pt = st->pilots[d][j];
            int32_t sg = st->pilot_signs[d][j];
            fpvos_cp_ci16 z = fpvos_cp_mulc16(y_pilots[a][j], g);
            fpvos_cp_ci16 was = st->h[a][pt];
            off[j].i = fpvos_cp_sat16(2 * sg * z.i - (was.i >> 2));
            off[j].q = fpvos_cp_sat16(2 * sg * z.q - (was.q >> 2));
            raw += (off[j].i < 0 ? -off[j].i : off[j].i) + (off[j].q < 0 ? -off[j].q : off[j].q);
        }
        if (raw <= 0) continue;
        for (uint32_t j = 0u; j < np; j++) {
            int32_t er = ((int32_t)off[j].i * kw[0]) >> 15;
            int32_t eq = ((int32_t)off[j].q * kw[0]) >> 15;
            for (uint32_t k = 1u; k < 4u; k++) {
                uint32_t lo = (j >= k) ? (j - k) : (k - j);
                uint32_t hi = (j + k < np) ? (j + k) : (2u * np - 2u - j - k);
                er += (((int32_t)off[lo].i + (int32_t)off[hi].i) * kw[k]) >> 15;
                eq += (((int32_t)off[lo].q + (int32_t)off[hi].q) * kw[k]) >> 15;
            }
            even[j].i = fpvos_cp_sat16(er);
            even[j].q = fpvos_cp_sat16(eq);
            left += (even[j].i < 0 ? -even[j].i : even[j].i) + (even[j].q < 0 ? -even[j].q : even[j].q);
        }
        for (uint32_t v = 0u; v < n_nodes; v++) {
            int32_t at = (int32_t)(16u * v + (16u * v >= n / 2u ? 1u : 0u)) - first;
            int32_t j = (at < 0) ? 0 : (at / 18 < (int32_t)np - 1 ? at / 18 : (int32_t)np - 1);
            int32_t k = (j + 1 < (int32_t)np) ? (j + 1) : j;
            int32_t frac = (at < 0) ? 0 : (((at - 18 * j) * 1820) & 32767);
            node[v].i = fpvos_cp_sat16((int32_t)even[j].i + ((((int32_t)even[k].i - even[j].i) * frac) >> 15));
            node[v].q = fpvos_cp_sat16((int32_t)even[j].q + ((((int32_t)even[k].q - even[j].q) * frac) >> 15));
        }
        /* Adaptive step size (matches ar8030_burst.c FOLLOW_LITTLE=31, FOLLOW_SOME=36). */
        int32_t up = (64 * left < 31 * raw) ? -2 : (64 * left < 36 * raw) ? 0 : 1;
        for (uint32_t i = 0u; i < n; i++) {
            fpvos_cp_ci16 n0 = node[i >> 4];
            fpvos_cp_ci16 n1 = node[(i >> 4) + 1u];
            int32_t frac = (int32_t)(i & 15u) * 2048;
            int32_t ci = (int32_t)n0.i + ((((int32_t)n1.i - n0.i) * frac) >> 15);
            int32_t cq = (int32_t)n0.q + ((((int32_t)n1.q - n0.q) * frac) >> 15);
            int32_t di = (up < 0) ? (ci >> 2) : (ci << up);
            int32_t dq = (up < 0) ? (cq >> 2) : (cq << up);
            st->h[a][i].i = fpvos_cp_sat16((int32_t)st->h[a][i].i + di);
            st->h[a][i].q = fpvos_cp_sat16((int32_t)st->h[a][i].q + dq);
        }
        any_updated = 1;
    }

    if (any_updated) {
        (void)fpvos_cp_synth_weights(st, 0, w_out, power_out, NULL);
    }
    return any_updated;
}

#endif /* FPVOS_CP_MRC_H */
