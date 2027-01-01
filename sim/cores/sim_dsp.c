/* SPDX-License-Identifier: MIT */
/*
 * sim_dsp.c — Clean-room CEVA-XC DSP co-simulator wrapping the real C11 kernels
 * in service/ar8030_dsp_rx.c, service/ar8030_burst.c, and include/fpvos_combine.h.
 *
 * Implements both Sparrow2 programs:
 *   - 5 MHz program (magic 0x44565046 'FPVD'): ops 1..8, 9
 *   - Wide burst program (magic 0x4456504d 'FPVM' = 'FPVD' ^ 0xb): ops 1, 2, 3, 6, 9
 *     including both wideband (AT_CP_MRC == 0) and CP-MRC/IRC (AT_CP_MRC == 1) paths.
 *
 * Job outputs are staged at submission time and committed to guest DMEM/SHARERAM
 * when now_bb64 >= job_done_bb64, followed by MB_JOBS++ and MB_OP = 0.
 */
#include "sim_dsp.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ar8030_burst.h"
#include "ar8030_dsp_rx.h"
#include "fpvos_bend.h"
#include "fpvos_bins_sched.h"
#include "fpvos_burst.h"
#include "fpvos_combine.h"
#include "fpvos_cp_mrc.h"
#include "fpvos_l1c_lite.h"
#include "fpvos_reply_layout.h"
#include "tg_fpvos_contract.h"

#include "../hal/s2_bus.h"
#include "../hal/s2_clock.h"
#include "../hal/s2_mmio.h"

/* ---- Authoritative DMEM & SHARERAM layout ---- */
#define DSP_DMEM_BASE           ((uint32_t)TG_S2DSP_DSP_DMEM_AXI)
#define DSP_MAGIC_NARROW5       ((uint32_t)TG_S2DSP_DSP_MAGIC)            /* 0x44565046 */
#define DSP_MAGIC_WIDE          (DSP_MAGIC_NARROW5 ^ FPVOS_BURST_MAGIC)   /* 0x4456504d */

#define MB_OFF                  0x100u
#define MB_MAGIC_OFF            (MB_OFF + 0x00u)
#define MB_OP_OFF               (MB_OFF + 0x04u)
#define MB_A0_OFF               (MB_OFF + 0x08u)
#define MB_JOBS_OFF             (MB_OFF + 0x1cu)
#define MB_DC_OFF               0x120u
#define MB_SOFT_OFF             0x124u
#define MB_K_OFF                0x128u
#define MB_STRIDE_OFF           0x130u
#define MB_COMB_OFF             0x138u
#define MB_MEAN_OF_OFF          0x13cu
#define MB_MEAN_BY_OFF          0x140u

#define NARROW_COV_OFF          0x3c0u
#define NARROW_WEIGHTS_OFF      0x5c0u
#define NARROW_TAB_OFF          0x1e000u
#define NARROW_NUM_OFF          0x22000u
#define NARROW_SAID_OFF         ((uint32_t)FPVOS_AT_SAID) /* 0x22100 */

#define MAPS1_BASE              ((uint32_t)TG_S2DSP_DSP_MAPS_BASE)        /* 0x732b2700 */
#define MAPS2_BASE              ((uint32_t)TG_S2DSP_DSP_MAPS2_BASE)       /* 0x73140000 */
#define WIDE_STASH_BASE         ((uint32_t)TG_S2DSP_DSP_BURST_STASH_BASE) /* 0x73278000 */
#define CP_STASH_BASE           ((uint32_t)TG_S2DSP_CP_MRC_STASH_BASE)    /* 0x731c0000 */
#define STASH_STEP_BYTES        8192u

/* 5 MHz program opcodes */
#define OP5_RING_BLOCK          1u
#define OP5_RESAMPLE            2u
#define OP5_BINS                3u
#define OP5_SEEK                4u
#define OP5_GATHER              5u
#define OP5_REPLY               6u
#define OP5_GATHER4             7u
#define OP5_GATHER4_P16         8u
#define OP_OTHER                9u

/* Wide program opcodes */
#define OPW_MEASURE             1u
#define OPW_SYMBOLS             2u
#define OPW_PAIRS               3u
#define OPW_REPLY               6u

#define RING_BLOCK_N0           32704u
#define RING_BLOCK_N1           (44800u - RING_BLOCK_N0) /* 12096u */
#define REPLY_SYMS              FPVOS_SLOT_SYM_SAMPLES   /* 544 */
#define REPLY_BYTES             FPVOS_SLOT_SYM_BYTES     /* 2176 */
#define WIDE_TAKEN              FPVOS_COMB_TAKEN         /* 1408 */

#define MAX_STAGE_WRITES        16u
#define STAGE_POOL_BYTES        (192u * 1024u)

enum dsp_prog {
    PROG_NARROW5 = 0,
    PROG_WIDE    = 1,
};

struct stage_write {
    uint32_t addr;
    uint32_t len;
    uint32_t off;
};

struct sim_dsp_state {
    bool              initialized;
    bool              running;
    bool              boot_pending;
    bool              job_pending;
    bool              job_is_swap;
    enum dsp_prog     active_prog;
    uint32_t          boot_vec;
    uint64_t          boot_done_bb;
    uint64_t          job_done_bb;
    uint32_t          job_op;
    uint32_t          job_args[5];
    uint32_t          jobs_cnt;
    uint32_t          job_lat_us;

    sim_dsp_latency_t lat;
    sim_dsp_stats_t   stats;
    uint8_t           air_id;
    int               wide_m_override;
    int               sym0_written_m;
    bool              sym0_set_by_api;
    uint32_t          last_half;

    /* CEVA verify hook */
    bool              verify_env;
    uint32_t          verify_seen_mask[2]; /* bit per op 0..15 for narrow/wide */
    sim_dsp_verify_cb verify_cb;
    void             *verify_ctx;

    /* 5 MHz program state */
    ar8030_slot_ddc   ddc;
    ar8030_soft_state soft_st;
    ar8030_ci16       x8_hist[AR8030_SLOT_HIST];
    ar8030_ci16       time_5m[FPVOS_BINS_HIST + AR8030_SLOT_OUT];
    uint32_t          maps[FPVOS_MAPS_WORDS];
    bool              maps_loaded;

    /* Wide program state */
    ar8030_burst_tables *tbl[3]; /* index 0: m=1, 1: m=2, 2: m=4 */
    ar8030_burst_state   bst;
    ar8030_ci16          cp_raw_rows[FPVOS_BURST_RAW_MOST][FPVOS_BURST_ANTS_MOST][AR8030_BURST_TONES];
    ar8030_ci16          cp_w[FPVOS_BURST_ANTS_MOST][AR8030_BURST_TONES];
    int16_t              cp_power[AR8030_BURST_TONES];
    uint32_t             cp_w_have;
    int                  cp_w_m;
    bool                 cp_w_valid;

    /* Staged writes committed at job completion */
    struct stage_write writes[MAX_STAGE_WRITES];
    uint32_t           n_writes;
    uint32_t           stage_used;
    uint8_t            stage_pool[STAGE_POOL_BYTES];
};

static struct sim_dsp_state g_dsp;

/* ---- Core-scoped guest memory helpers ---- */

static inline uint64_t us_to_bb(uint32_t us)
{
    /* 122.88 ticks/us = 12288 / 100, rounded up */
    return ((uint64_t)us * 12288u + 99u) / 100u;
}

static uint32_t dmem_read_u32(uint32_t off)
{
    uint32_t v = 0u;
    (void)s2_bus_read(DSP_DMEM_BASE + off, &v, sizeof(v));
    return v;
}

static void dmem_write_u32(uint32_t off, uint32_t v)
{
    (void)s2_bus_write(DSP_DMEM_BASE + off, &v, sizeof(v));
}

static inline uint32_t prog_magic(enum dsp_prog p)
{
    return (p == PROG_WIDE) ? DSP_MAGIC_WIDE : DSP_MAGIC_NARROW5;
}

static void stage_reset(void)
{
    g_dsp.n_writes   = 0u;
    g_dsp.stage_used = 0u;
}

static bool stage_add(uint32_t addr, const void *data, uint32_t len)
{
    if (len == 0u) return true;
    if (g_dsp.n_writes >= MAX_STAGE_WRITES) return false;
    if (len > STAGE_POOL_BYTES - g_dsp.stage_used) return false;
    struct stage_write *w = &g_dsp.writes[g_dsp.n_writes++];
    w->addr = addr;
    w->len  = len;
    w->off  = g_dsp.stage_used;
    memcpy(g_dsp.stage_pool + w->off, data, len);
    g_dsp.stage_used += len;
    return true;
}

static void stage_commit(void)
{
    for (uint32_t i = 0u; i < g_dsp.n_writes; i++) {
        const struct stage_write *w = &g_dsp.writes[i];
        (void)s2_bus_write(w->addr, g_dsp.stage_pool + w->off, w->len);
    }
    stage_reset();
}

static void dsp_kick_trampoline(uint32_t boot_vec, void *ctx)
{
    (void)ctx;
    sim_dsp_on_kick(boot_vec);
}

/* ---- Fixed-point helpers matching ar8030_burst.c / build_fpvos_dsp.py ---- */

static inline ar8030_ci16 unpack_ci16(uint32_t w)
{
    return (ar8030_ci16){ (int16_t)(w & 0xffffu), (int16_t)(w >> 16) };
}

static inline ar8030_ci16 mulc16(ar8030_ci16 a, ar8030_ci16 b)
{
    int64_t re = (int64_t)a.i * b.i + (int64_t)a.q * b.q;
    int64_t im = (int64_t)a.q * b.i - (int64_t)a.i * b.q;
    return (ar8030_ci16){ (int16_t)(re >> 15), (int16_t)(im >> 15) };
}

static inline ar8030_ci16 mul16(ar8030_ci16 a, ar8030_ci16 b)
{
    int64_t re = (int64_t)a.i * b.i - (int64_t)a.q * b.q;
    int64_t im = (int64_t)a.i * b.q + (int64_t)a.q * b.i;
    return (ar8030_ci16){ (int16_t)(re >> 15), (int16_t)(im >> 15) };
}

static inline int16_t shift_up16(int16_t v, int up)
{
    if (up < 0) return (int16_t)(v >> (-up));
    return (int16_t)(uint16_t)((uint32_t)(uint16_t)v << up);
}

static inline int16_t round_clip16_f(float v)
{
    if (v > 32767.0f) return 32767;
    if (v < -32768.0f) return -32768;
    return (int16_t)floorf(v + 0.5f);
}

static int tbl_index_for_m(int m)
{
    if (m == 1) return 0;
    if (m == 2) return 1;
    return 2; /* m == 4 */
}

static ar8030_burst_tables *ensure_burst_tables(int m)
{
    int idx = tbl_index_for_m(m);
    if (!g_dsp.tbl[idx]) {
        ar8030_burst_tables *t = (ar8030_burst_tables *)calloc(1u, sizeof(*t));
        if (!t) return NULL;
        if (ar8030_burst_tables_make(t, m) != 0) {
            free(t);
            return NULL;
        }
        g_dsp.tbl[idx] = t;
    }
    return g_dsp.tbl[idx];
}

static int read_ring_bytes(uint32_t addr, uint32_t ring_end, uint32_t ring_bytes,
                           void *out, uint32_t len)
{
    if (ring_bytes == 0u || ring_end < ring_bytes || len > ring_bytes) {
        return s2_bus_read(addr, out, len);
    }
    uint32_t ring_base = ring_end - ring_bytes;
    if (addr < ring_base || addr >= ring_end) {
        if (addr >= ring_base) {
            addr = ring_base + ((addr - ring_base) % ring_bytes);
        } else {
            return s2_bus_read(addr, out, len);
        }
    }
    uint32_t first = ring_end - addr;
    if (first >= len) {
        return s2_bus_read(addr, out, len);
    }
    uint8_t *dst = (uint8_t *)out;
    if (s2_bus_read(addr, dst, first) != 0) return -1;
    return s2_bus_read(ring_base, dst + first, len - first);
}

static int read_ring_quad_ant(uint32_t a0, uint32_t ring_end, uint32_t ring_bytes,
                              const uint32_t lanes[4], int ant, void *out, uint32_t len)
{
    uint32_t stride_off = (uint32_t)ant * (uint32_t)FPVOS_BURST_STRIDE;
    uint32_t ant_addr = a0 + stride_off + lanes[ant];
    uint32_t ant_end  = ring_end + stride_off;
    return read_ring_bytes(ant_addr, ant_end, ring_bytes, out, len);
}

static void write_sym0_to_dmem(int m, uint8_t air_id)
{
    uint32_t row[2 * AR8030_BURST_TONES];
    int n = ar8030_burst_sym0_row(m, air_id, row);
    (void)ar8030_burst_sym0_row(m, 0u, row + n);
    (void)s2_bus_write(DSP_DMEM_BASE + FPVOS_BURST_AT_SYM0, row,
                       (size_t)(2 * n) * sizeof(uint32_t));
    g_dsp.sym0_written_m = m;
}

static void load_sym0_from_dmem(ar8030_burst_tables *t)
{
    uint32_t row[2 * AR8030_BURST_TONES];
    size_t nwords = (size_t)(2 * t->tones);
    if (s2_bus_read(DSP_DMEM_BASE + FPVOS_BURST_AT_SYM0, row,
                    nwords * sizeof(uint32_t)) != 0) {
        return;
    }
    bool any_nonzero = false;
    for (size_t i = 0u; i < nwords; i++) {
        if (row[i] != 0u) {
            any_nonzero = true;
            break;
        }
    }
    if (!any_nonzero) return;
    for (int w = 0; w < 2; w++) {
        for (int i = 0; i < t->tones; i++) {
            int16_t re = (int16_t)(row[w * t->tones + i] & 0xffffu);
            t->sym0[w][i] = (re > 0) ? 1 : (re < 0) ? -1 : 0;
        }
    }
}

static int detect_wide_m(void)
{
    if (g_dsp.wide_m_override == 1 || g_dsp.wide_m_override == 2 || g_dsp.wide_m_override == 4) {
        return g_dsp.wide_m_override;
    }
    uint32_t cp_mrc = dmem_read_u32(FPVOS_BURST_AT_CP_MRC);
    if (cp_mrc != 0u) {
        uint32_t cp_m = 0u;
        if (s2_bus_read(TG_S2DSP_CP_CTRL_GLOBAL + 0x44u, &cp_m, sizeof(cp_m)) == 0 &&
            (cp_m == 2u || cp_m == 4u)) {
            return (int)cp_m;
        }
    }
    uint32_t rate_mode = 0u;
    if (s2_bus_read(TG_S2DSP_L1C_DTCM_GLOBAL + 0x3cu, &rate_mode, sizeof(rate_mode)) == 0) {
        if (rate_mode == FPVOS_L1C_RATE_11M2) return 2;
        if (rate_mode == FPVOS_L1C_RATE_22M4 || rate_mode == FPVOS_L1C_RATE_44M8) return 4;
    }
    return 4;
}

static uint32_t detect_wide_sym_us(int m)
{
    if (m == 2) return g_dsp.lat.burst_sym_10m_us;
    uint32_t rate_mode = 0u;
    if (s2_bus_read(TG_S2DSP_L1C_DTCM_GLOBAL + 0x3cu, &rate_mode, sizeof(rate_mode)) == 0 &&
        rate_mode == FPVOS_L1C_RATE_44M8) {
        return g_dsp.lat.burst_sym_40m_us;
    }
    return g_dsp.lat.burst_sym_20m_us;
}

/* ---- 5 MHz DDC helper on pre-combined X8 samples (8x scale) ---- */

static void slot_ddc_from_x8(const ar8030_slot_ddc *d,
                             const ar8030_ci16 x8[AR8030_SLOT_HIST + AR8030_SLOT_IN],
                             ar8030_ci16 out[AR8030_SLOT_OUT])
{
    const ar8030_ci16 *in = x8 + AR8030_SLOT_HIST;
    for (int t = 0; t < AR8030_SLOT_IN / AR8030_SLOT_PIECE; t++) {
        for (int p = 0; p < AR8030_SLOT_PHASES; p++) {
            for (int n = 0; n < AR8030_SLOT_LANES; n++) {
                const ar8030_ci16 *x = in + t * AR8030_SLOT_PIECE + n * AR8030_SLOT_STEP + d->first[p];
                int sr = 0, si = 0;
                for (int k = 0; k < AR8030_SLOT_TAPS; k++) {
                    int xr = x[k].i, xi = x[k].q;
                    int cr = d->c_re[p][k], ci = d->c_im[p][k];
                    sr += (xr * cr + xi * ci) >> 15;
                    si += (xi * cr - xr * ci) >> 15;
                }
                out->i = (int16_t)sr;
                out->q = (int16_t)si;
                out++;
            }
        }
    }
}

static bool run_narrow5_ddc(uint32_t src_addr, ar8030_ci16 packed[AR8030_SLOT_OUT])
{
    static ar8030_ci16 x8[AR8030_SLOT_HIST + AR8030_SLOT_IN];
    static ar8030_ci16 iq1[AR8030_SLOT_HIST + AR8030_SLOT_IN];
    static uint32_t raw_blk[AR8030_SLOT_IN * 2u];
    const uint32_t comb = dmem_read_u32(MB_COMB_OFF);

    if (comb == 0u) {
        for (int i = 0; i < AR8030_SLOT_HIST; i++) {
            iq1[i].i = (int16_t)(g_dsp.x8_hist[i].i / AR8030_SLOT_DDC_GAIN);
            iq1[i].q = (int16_t)(g_dsp.x8_hist[i].q / AR8030_SLOT_DDC_GAIN);
        }
        if (s2_bus_read(src_addr, raw_blk, sizeof(raw_blk)) != 0) return false;
        for (int i = 0; i < AR8030_SLOT_IN; i++) {
            iq1[AR8030_SLOT_HIST + i] = unpack_ci16(raw_blk[2u * (uint32_t)i]);
        }
        ar8030_slot_ddc_run(&g_dsp.ddc, iq1 + AR8030_SLOT_HIST, packed);
        for (int i = 0; i < AR8030_SLOT_HIST; i++) {
            ar8030_ci16 s = iq1[AR8030_SLOT_IN + i];
            g_dsp.x8_hist[i].i = (int16_t)(s.i * AR8030_SLOT_DDC_GAIN);
            g_dsp.x8_hist[i].q = (int16_t)(s.q * AR8030_SLOT_DDC_GAIN);
        }
        return true;
    }

    memcpy(x8, g_dsp.x8_hist, sizeof(g_dsp.x8_hist));
    uint32_t wbuf[FPVOS_COMB_PARTS * 5u];
    (void)s2_bus_read(DSP_DMEM_BASE + NARROW_WEIGHTS_OFF, wbuf, sizeof(wbuf));

    const int q_len = AR8030_SLOT_IN / (int)FPVOS_COMB_PARTS; /* 2800 */
    if (comb == 1u) {
        int16_t (*s2)[4] = (int16_t (*)[4])(void *)raw_blk;
        if (s2_bus_read(src_addr, raw_blk, (size_t)AR8030_SLOT_IN * 8u) != 0) return false;
        for (uint32_t q = 0u; q < FPVOS_COMB_PARTS; q++) {
            const ar8030_ci16 lci = unpack_ci16(wbuf[5u * q]);
            const int32_t less[2] = { lci.i, lci.q };
            int32_t w[2][2];
            for (uint32_t a = 0u; a < 2u; a++) {
                ar8030_ci16 wa = unpack_ci16(wbuf[5u * q + 1u + a]);
                w[a][0] = wa.i;
                w[a][1] = wa.q;
            }
            for (int k = 0; k < q_len; k++) {
                int idx = (int)q * q_len + k;
                int16_t o[2];
                fpvos_comb_add(s2[idx], (const int32_t (*)[2])w, less, o);
                x8[AR8030_SLOT_HIST + idx] = (ar8030_ci16){ o[0], o[1] };
            }
        }
    } else if (comb == 2u) {
        int8_t (*s4)[8] = (int8_t (*)[8])(void *)raw_blk;
        if (s2_bus_read(src_addr, raw_blk, (size_t)AR8030_SLOT_IN * 8u) != 0) return false;
        for (uint32_t q = 0u; q < FPVOS_COMB_PARTS; q++) {
            const ar8030_ci16 lci = unpack_ci16(wbuf[5u * q]);
            const int32_t less[2] = { lci.i, lci.q };
            int32_t w[FPVOS_COMB_MAX][2];
            for (uint32_t a = 0u; a < 4u; a++) {
                ar8030_ci16 wa = unpack_ci16(wbuf[5u * q + 1u + a]);
                w[a][0] = wa.i;
                w[a][1] = wa.q;
            }
            for (int k = 0; k < q_len; k++) {
                int idx = (int)q * q_len + k;
                int16_t o[2];
                fpvos_comb_add4(s4[idx], w, less, o);
                x8[AR8030_SLOT_HIST + idx] = (ar8030_ci16){ o[0], o[1] };
            }
        }
    } else if (comb == 3u) {
        static ar8030_ci16 p16[4][AR8030_SLOT_IN];
        const uint32_t stride = dmem_read_u32(MB_STRIDE_OFF);
        for (uint32_t a = 0u; a < 4u; a++) {
            if (s2_bus_read(src_addr + a * stride, p16[a],
                            (size_t)AR8030_SLOT_IN * sizeof(ar8030_ci16)) != 0) {
                return false;
            }
        }
        /* Matches sub_comb4_p16_q: ((sum_a ((x_a << 2) * w_a >> 15)) << 2) - less */
        for (uint32_t q = 0u; q < FPVOS_COMB_PARTS; q++) {
            const ar8030_ci16 less = unpack_ci16(wbuf[5u * q]);
            ar8030_ci16 w[4];
            for (uint32_t a = 0u; a < 4u; a++) w[a] = unpack_ci16(wbuf[5u * q + 1u + a]);
            for (int k = 0; k < q_len; k++) {
                int idx = (int)q * q_len + k;
                int16_t re = 0, im = 0;
                for (uint32_t a = 0u; a < 4u; a++) {
                    ar8030_ci16 xa = {
                        (int16_t)(uint16_t)((uint32_t)(uint16_t)p16[a][idx].i << 2),
                        (int16_t)(uint16_t)((uint32_t)(uint16_t)p16[a][idx].q << 2)
                    };
                    ar8030_ci16 p = mul16(xa, w[a]);
                    re = (int16_t)(re + p.i);
                    im = (int16_t)(im + p.q);
                }
                re = (int16_t)((int16_t)(uint16_t)((uint32_t)(uint16_t)re << 2) - less.i);
                im = (int16_t)((int16_t)(uint16_t)((uint32_t)(uint16_t)im << 2) - less.q);
                x8[AR8030_SLOT_HIST + idx] = (ar8030_ci16){ re, im };
            }
        }
    } else {
        return false;
    }

    slot_ddc_from_x8(&g_dsp.ddc, x8, packed);
    memcpy(g_dsp.x8_hist, x8 + AR8030_SLOT_IN, sizeof(g_dsp.x8_hist));
    return true;
}

/* ---- Covariance measurement helpers ---- */

static void measure_2ant_consec(const ar8030_ci16 s[WIDE_TAKEN][2], int32_t raw[FPVOS_COMB_RAW_WORDS])
{
    uint32_t seen = 0u;
    int32_t up = 3;
    for (uint32_t k = 0u; k < WIDE_TAKEN; k++) {
        const int16_t v[4] = { s[k][0].i, s[k][0].q, s[k][1].i, s[k][1].q };
        for (int i = 0; i < 4; i++) seen |= (uint32_t)(v[i] < 0 ? ~v[i] : v[i]);
    }
    while (up < 9 && seen < 1024u) {
        up++;
        seen *= 2u;
    }
    raw[0] = up;
    for (uint32_t i = 1u; i < FPVOS_COMB_RAW_WORDS; i++) raw[i] = 0;
    for (uint32_t k = 0u; k < WIDE_TAKEN; k++) {
        int32_t x[4] = {
            (int32_t)s[k][0].i * (1 << up),
            (int32_t)s[k][0].q * (1 << up),
            (int32_t)s[k][1].i * (1 << up),
            (int32_t)s[k][1].q * (1 << up)
        };
        raw[5] += s[k][0].i;
        raw[6] += s[k][0].q;
        raw[7] += s[k][1].i;
        raw[8] += s[k][1].q;
        raw[1] += (x[0] * x[0] + x[1] * x[1]) >> 15;
        raw[2] += (x[2] * x[2] + x[3] * x[3]) >> 15;
        raw[3] += (x[0] * x[2] + x[1] * x[3]) >> 15;
        raw[4] += (x[1] * x[2] - x[0] * x[3]) >> 15;
    }
}

static void measure_4ant_p16(const ar8030_ci16 s[4][WIDE_TAKEN], int32_t raw[FPVOS_COMB_RAW4_WORDS])
{
    uint32_t seen = 0u;
    int32_t up = 3;
    for (uint32_t a = 0u; a < 4u; a++) {
        for (uint32_t k = 0u; k < WIDE_TAKEN; k++) {
            int16_t ri = s[a][k].i, rq = s[a][k].q;
            seen |= (uint32_t)(ri < 0 ? ~ri : ri);
            seen |= (uint32_t)(rq < 0 ? ~rq : rq);
        }
    }
    while (up < 9 && seen < 1024u) {
        up++;
        seen *= 2u;
    }
    raw[0] = up;
    for (uint32_t i = 1u; i < FPVOS_COMB_RAW4_WORDS; i++) raw[i] = 0;
    for (uint32_t k = 0u; k < WIDE_TAKEN; k++) {
        int32_t x[8];
        for (uint32_t a = 0u; a < 4u; a++) {
            int32_t vi = s[a][k].i, vq = s[a][k].q;
            uint32_t ai = (uint32_t)(vi < 0 ? ~vi : vi);
            uint32_t aq = (uint32_t)(vq < 0 ? ~vq : vq);
            x[2u * a]      = vi * (1 << up);
            x[2u * a + 1u] = vq * (1 << up);
            raw[17u + 2u * a]      += vi;
            raw[17u + 2u * a + 1u] += vq;
            if (ai >= FPVOS_COMB_CLIP_THR) raw[25u + a]++;
            if (aq >= FPVOS_COMB_CLIP_THR) raw[25u + a]++;
        }
        for (uint32_t a = 0u; a < 4u; a++) {
            raw[1u + a] += (x[2u * a] * x[2u * a] + x[2u * a + 1u] * x[2u * a + 1u]) >> 15;
        }
        for (uint32_t i = 0u, p = 0u; i < 4u; i++) {
            for (uint32_t j = i + 1u; j < 4u; j++, p++) {
                raw[5u + 2u * p]      += (x[2u * i] * x[2u * j] + x[2u * i + 1u] * x[2u * j + 1u]) >> 15;
                raw[5u + 2u * p + 1u] += (x[2u * i + 1u] * x[2u * j] - x[2u * i] * x[2u * j + 1u]) >> 15;
            }
        }
    }
}

/* ---- Shared OP_REPLY (op 6) OFDM symbol synthesizer ---- */

static uint32_t exec_op_reply(const uint32_t a[5])
{
    uint32_t msg[FPVOS_SLOT_MSG_WORDS];
    ar8030_ci16 turns[REPLY_SYMS];
    ar8030_ci16 sym[REPLY_SYMS];
    ar8030_cf z[AR8030_FFT_5M];

    if (s2_bus_read(a[0], msg, sizeof(msg)) != 0 ||
        s2_bus_read(a[2], turns, sizeof(turns)) != 0) {
        return g_dsp.lat.op_reply_us;
    }

    memset(z, 0, sizeof(z));
    const uint32_t val  = msg[0];
    const uint32_t diff = msg[1];
    for (uint32_t w = 0u; w < (AR8030_UL_TONES / 27u); w++) {
        uint32_t bits = msg[2u + w];
        uint32_t base = (w < 4u) ? (1u + w * 27u) : (AR8030_FFT_5M - 108u + (w - 4u) * 27u);
        for (uint32_t b = 0u; b < 27u; b++) {
            uint32_t mask = (bits & 0x80000000u) ? 0xffffffffu : 0u;
            bits <<= 1;
            uint32_t cw = val + (diff & mask);
            ar8030_ci16 tone = unpack_ci16(cw);
            z[base + b].re = (float)tone.i;
            z[base + b].im = (float)tone.q;
        }
    }

    /* Forward 512-pt FFT on reversed bins (carrier f at -f) yields the IFFT; /32 matches fpvos_reply_layout.h. */
    ar8030_fft(z, (int)AR8030_FFT_5M);
    for (uint32_t k = 0u; k < AR8030_FFT_5M; k++) {
        sym[AR8030_CP_5M + k].i = round_clip16_f(z[k].re * (1.0f / 32.0f));
        sym[AR8030_CP_5M + k].q = round_clip16_f(z[k].im * (1.0f / 32.0f));
    }
    memcpy(sym, sym + AR8030_FFT_5M, AR8030_CP_5M * sizeof(ar8030_ci16));
    for (uint32_t k = 0u; k < REPLY_SYMS; k++) {
        sym[k] = mulc16(sym[k], turns[k]);
    }
    (void)stage_add(a[1], sym, sizeof(sym));
    return g_dsp.lat.op_reply_us;
}

/* ---- 5 MHz program op handlers ---- */

static uint32_t exec_narrow5_op(uint32_t op, const uint32_t a[5])
{
    switch (op) {
    case OP5_RING_BLOCK: {
        static uint32_t raw[AR8030_SLOT_IN * 2u];
        static ar8030_ci16 out0[RING_BLOCK_N0 / 4u];
        static ar8030_ci16 out1[RING_BLOCK_N1 / 4u];
        if (s2_bus_read(a[0], raw, sizeof(raw)) == 0) {
            const uint32_t n0 = RING_BLOCK_N0 / 4u;
            const uint32_t n1 = RING_BLOCK_N1 / 4u;
            for (uint32_t i = 0u; i < n0; i++) out0[i] = unpack_ci16(raw[2u * i]);
            for (uint32_t i = 0u; i < n1; i++) out1[i] = unpack_ci16(raw[2u * (n0 + i)]);
            (void)stage_add(a[1], out0, RING_BLOCK_N0);
            (void)stage_add(a[2], out1, RING_BLOCK_N1);
        }
        return g_dsp.lat.op_ring_block_us;
    }

    case OP5_RESAMPLE: {
        static ar8030_ci16 packed[AR8030_SLOT_OUT];
        if (run_narrow5_ddc(a[0], packed)) {
            (void)stage_add(a[1], packed, sizeof(packed));
        }
        return g_dsp.lat.op_resample_us;
    }

    case OP5_BINS: {
        static ar8030_ci16 packed[AR8030_SLOT_OUT];
        static uint32_t tab[FPVOS_TAB_WORDS];
        static ar8030_ci16 bins[FPVOS_BINS_MAX * AR8030_FFT_5M];
        static uint8_t words_out[FPVOS_WORDS_END];
        uint32_t extra_pass_us = 0u;

        if (run_narrow5_ddc(a[0], packed)) {
            (void)s2_bus_read(DSP_DMEM_BASE + NARROW_TAB_OFF, tab, sizeof(tab));
            const int first = (int)(int32_t)a[2];
            int count = (int)a[3];
            if (count < 0) count = 0;
            if (count > FPVOS_BINS_MAX) count = FPVOS_BINS_MAX;
            const int place = (int)a[4];
            const uint32_t soft_flag = dmem_read_u32(MB_SOFT_OFF);
            const int k = (int)dmem_read_u32(MB_K_OFF);
            const int words = (soft_flag == 64u) ? 1 : 0;

            ar8030_slot_bins(tab, g_dsp.time_5m, packed, first, count, place, words, bins);
            if (words) {
                uint32_t maps_ptr = tab[FPVOS_TAB_MAPS];
                if (maps_ptr != 0u) {
                    const uint32_t first_bytes = (uint32_t)FPVOS_MAPS_FIRST * sizeof(uint32_t);
                    const uint32_t rest_bytes  = (uint32_t)(FPVOS_MAPS_WORDS - FPVOS_MAPS_FIRST) * sizeof(uint32_t);
                    if (s2_bus_read(maps_ptr, g_dsp.maps, first_bytes) == 0) {
                        (void)s2_bus_read(MAPS2_BASE, g_dsp.maps + FPVOS_MAPS_FIRST, rest_bytes);
                        g_dsp.maps_loaded = true;
                    }
                }
                ar8030_slot_soft(&g_dsp.soft_st, tab, g_dsp.maps, bins, k, count, place, words_out);
                (void)stage_add(a[1], words_out, sizeof(words_out));
                (void)stage_add(DSP_DMEM_BASE + NARROW_NUM_OFF, words_out, FPVOS_NUM_BYTES);
                if (k <= 2 && k + count > 2) {
                    (void)stage_add(DSP_DMEM_BASE + NARROW_SAID_OFF,
                                    g_dsp.soft_st.said, sizeof(g_dsp.soft_st.said));
                }
                uint32_t head[FPVOS_WORDS_HEAD / 4u];
                memcpy(head, words_out + FPVOS_WORDS_AT, sizeof(head));
                if (head[0] != 0u) {
                    uint32_t passes = 0u;
                    for (uint32_t p = 0u; p < head[2] && p < FPVOS_WORDS_PAIRS; p++) {
                        passes += head[FPVOS_WORDS_TOOK + p];
                    }
                    g_dsp.stats.ldpc_passes += passes;
                    extra_pass_us = passes * 10u;
                }
            } else if (count > 0) {
                (void)stage_add(a[1], bins, (uint32_t)count * AR8030_FFT_5M * (uint32_t)sizeof(ar8030_ci16));
            }
        }
        return g_dsp.lat.op_bins_us + extra_pass_us;
    }

    case OP5_SEEK: {
        static ar8030_ci16 packed[AR8030_SLOT_OUT];
        static uint32_t tab[FPVOS_TAB_WORDS];
        uint32_t num[FPVOS_SEEK_WORDS];
        memset(num, 0, sizeof(num));
        if (run_narrow5_ddc(a[0], packed)) {
            memset(tab, 0, sizeof(tab));
            ar8030_slot_bins(tab, g_dsp.time_5m, packed, 0, 0, 0, 0, NULL);
            ar8030_slot_seek(g_dsp.time_5m, num);
        }
        (void)stage_add(a[1], num, sizeof(num));
        return g_dsp.lat.op_seek_us;
    }

    case OP5_GATHER: {
        static int16_t s[AR8030_SLOT_IN][4];
        int32_t cov[FPVOS_COMB_PARTS * FPVOS_COMB_RAW_WORDS];
        memset(cov, 0, sizeof(cov));
        if (s2_bus_read(a[0], s, sizeof(s)) == 0) {
            for (uint32_t q = 0u; q < FPVOS_COMB_PARTS; q++) {
                fpvos_comb_measure((const int16_t (*)[4])(s + q * FPVOS_COMB_IN),
                                   cov + q * FPVOS_COMB_RAW_WORDS);
            }
        }
        (void)stage_add(DSP_DMEM_BASE + NARROW_COV_OFF, cov, sizeof(cov));
        return g_dsp.lat.op_gather_us;
    }

    case OP5_GATHER4: {
        static int8_t s[AR8030_SLOT_IN][8];
        int32_t cov[FPVOS_COMB_PARTS * FPVOS_COMB_RAW4_WORDS];
        memset(cov, 0, sizeof(cov));
        if (s2_bus_read(a[0], s, sizeof(s)) == 0) {
            for (uint32_t q = 0u; q < FPVOS_COMB_PARTS; q++) {
                fpvos_comb_measure4((const int8_t (*)[8])(s + q * FPVOS_COMB_IN),
                                    cov + q * FPVOS_COMB_RAW4_WORDS);
            }
        }
        (void)stage_add(DSP_DMEM_BASE + NARROW_COV_OFF, cov, sizeof(cov));
        return g_dsp.lat.op_gather_us;
    }

    case OP5_GATHER4_P16: {
        static ar8030_ci16 p16[4][AR8030_SLOT_IN];
        static ar8030_ci16 qbuf[4][WIDE_TAKEN];
        int32_t cov[FPVOS_COMB_PARTS * FPVOS_COMB_RAW4_WORDS];
        memset(cov, 0, sizeof(cov));
        const uint32_t stride = dmem_read_u32(MB_STRIDE_OFF);
        bool ok = true;
        for (uint32_t ant = 0u; ant < 4u; ant++) {
            if (s2_bus_read(a[0] + ant * stride, p16[ant],
                            (size_t)AR8030_SLOT_IN * sizeof(ar8030_ci16)) != 0) {
                ok = false;
                break;
            }
        }
        if (ok) {
            for (uint32_t q = 0u; q < FPVOS_COMB_PARTS; q++) {
                uint32_t dst_k = 0u;
                for (uint32_t k = 0u; k < FPVOS_COMB_IN; k++) {
                    if ((k % 32u) >= 16u) continue;
                    for (uint32_t ant = 0u; ant < 4u; ant++) {
                        qbuf[ant][dst_k] = p16[ant][q * FPVOS_COMB_IN + k];
                    }
                    dst_k++;
                }
                measure_4ant_p16((const ar8030_ci16 (*)[WIDE_TAKEN])qbuf,
                                 cov + q * FPVOS_COMB_RAW4_WORDS);
            }
        }
        (void)stage_add(DSP_DMEM_BASE + NARROW_COV_OFF, cov, sizeof(cov));
        return g_dsp.lat.op_gather_us;
    }

    case OP5_REPLY:
        return exec_op_reply(a);

    default:
        return 1u;
    }
}

/* ---- Wide program op handlers ---- */

static void sync_cp_weights_and_power(const ar8030_burst_tables *t, int keep)
{
    const uint32_t w_gen  = dmem_read_u32(FPVOS_BURST_AT_CP_W_GEN);
    const uint32_t w_addr = dmem_read_u32(FPVOS_BURST_AT_CP_W_ADDR);
    const uint32_t keep_bit = (keep == 1) ? 0x80000000u : 0u;
    const uint32_t want_tag = (w_gen & 0x7fffffffu) | keep_bit;
    const uint32_t row_bytes = (uint32_t)t->tones * (uint32_t)sizeof(ar8030_ci16);

    if (w_addr == 0u) return;

    if (keep == 2) {
        /* KEPT: only need power_dup[tones] (weights already applied during KEEP/JOIN). */
        uint32_t pdup[AR8030_BURST_TONES];
        if (s2_bus_read(w_addr + FPVOS_CP_W_POWER_OFF, pdup, row_bytes) == 0) {
            for (int i = 0; i < t->tones; i++) {
                g_dsp.cp_power[i] = (int16_t)(pdup[i] & 0xffffu);
            }
        }
        g_dsp.cp_w_have  = 0u;
        g_dsp.cp_w_valid = false;
        return;
    }

    if (g_dsp.cp_w_valid && g_dsp.cp_w_have == want_tag && g_dsp.cp_w_m == t->m) return;

    for (int ant = 0; ant < (int)FPVOS_BURST_ANTS_MOST; ant++) {
        (void)s2_bus_read(w_addr + (uint32_t)ant * FPVOS_CP_W_ANT_STRIDE,
                          g_dsp.cp_w[ant], row_bytes);
    }
    if (keep != 1) {
        uint32_t pdup[AR8030_BURST_TONES];
        if (s2_bus_read(w_addr + FPVOS_CP_W_POWER_OFF, pdup, row_bytes) == 0) {
            for (int i = 0; i < t->tones; i++) {
                g_dsp.cp_power[i] = (int16_t)(pdup[i] & 0xffffu);
            }
        }
    }
    g_dsp.cp_w_have  = want_tag;
    g_dsp.cp_w_m     = t->m;
    g_dsp.cp_w_valid = true;
}

static void sync_bst_num_from_dmem(void)
{
    (void)s2_bus_read(DSP_DMEM_BASE + FPVOS_BURST_AT_NUM, g_dsp.bst.num,
                      sizeof(g_dsp.bst.num));
}

static void read_bend_from_dmem(int m, uint32_t bend[FPVOS_BEND_WORDS], bool *have_bend)
{
    *have_bend = false;
    if (m != 4) {
        g_dsp.bst.near = 0;
#ifdef FPVOS_BEND_SPUR0
        g_dsp.bst.spur[0] = 0u;
        g_dsp.bst.spur[1] = 0u;
#endif
        return;
    }
    if (s2_bus_read(DSP_DMEM_BASE + FPVOS_BURST_AT_BEND, bend,
                    (size_t)FPVOS_BEND_WORDS * sizeof(uint32_t)) == 0) {
        *have_bend = true;
        g_dsp.bst.near = (int)bend[FPVOS_BEND_NEAR];
#ifdef FPVOS_BEND_SPUR0
        g_dsp.bst.spur[0] = (uint16_t)bend[FPVOS_BEND_SPUR0];
        g_dsp.bst.spur[1] = (uint16_t)bend[FPVOS_BEND_SPUR1];
#endif
    }
}

static uint32_t exec_wide_symbols_cp(ar8030_burst_tables *t, const uint32_t a[5],
                                     int k, int n, int keep, int ahead,
                                     const uint32_t turns[FPVOS_BURST_TURN_WORDS4],
                                     const ar8030_ci16 dc[4],
                                     const uint32_t lanes[4])
{
    const uint32_t row_bytes = (uint32_t)t->tones * (uint32_t)sizeof(ar8030_ci16);
    const uint32_t yhead_base = dmem_read_u32(FPVOS_BURST_AT_CP_YHEAD);
    const uint32_t pilot_base = dmem_read_u32(FPVOS_BURST_AT_CP_PILOT);
    const uint32_t excl       = dmem_read_u32(FPVOS_BURST_AT_CP_EXCL);
    const uint32_t sym_bytes  = (uint32_t)t->fft * (uint32_t)sizeof(ar8030_ci16);
    uint32_t bend[FPVOS_BEND_WORDS];
    bool have_bend = false;

    sync_bst_num_from_dmem();
    read_bend_from_dmem(t->m, bend, &have_bend);
    g_dsp.bst.follow = 0;

    if (k == 0) {
        g_dsp.cp_w_have  = 0u;
        g_dsp.cp_w_valid = false;
    } else if (k >= 3 && ahead != 1) {
        sync_cp_weights_and_power(t, keep);
    }

    static ar8030_ci16 win[4][2048];
    static ar8030_ci16 row_ant[4][AR8030_BURST_TONES];
    static ar8030_ci16 z_row[AR8030_BURST_TONES];
    static ar8030_ci16 pil_out[4][AR8030_BURST_PILOTS];
    uint32_t cur_a0 = a[0];

    for (int idx = 0; idx < n; idx++) {
        int sym = k + idx;
        if (sym < 0 || sym >= (int)AR8030_DL_SYMBOLS) break;

        if (keep == 2) {
            /* KEPT: read combined Z[sym] from CP_STASH and run ar8030_burst_symbol_eq() */
            if (sym >= 3) {
                uint32_t stash_addr = CP_STASH_BASE + (uint32_t)(sym - 3) * STASH_STEP_BYTES;
                if (s2_bus_read(stash_addr, z_row, row_bytes) == 0) {
                    memcpy(g_dsp.bst.power, g_dsp.cp_power,
                           (size_t)t->tones * sizeof(int16_t));
                    ar8030_burst_symbol_eq(t, &g_dsp.bst, sym, z_row);
                }
            }
            continue;
        }

        if (sym < 3) {
            /* Header symbols: per-antenna FFT with unity-weight carrier derotation */
            for (int ant = 0; ant < 4; ant++) {
                (void)read_ring_quad_ant(cur_a0, a[2], a[3], lanes, ant, win[ant], sym_bytes);
                ar8030_burst_row_ant(t, turns, dc[ant], win[ant], 1, row_ant[ant]);
            }
            if (sym == 0) {
                int seen = 0;
                for (int ant = 0; ant < 4; ant++) {
                    if ((excl >> (uint32_t)ant) & 1u) continue;
                    for (int i = 0; i < t->tones; i++) {
                        int16_t re = row_ant[ant][i].i, im = row_ant[ant][i].q;
                        seen |= (re ^ (re >> 15)) | (im ^ (im >> 15));
                    }
                }
                int up = (seen >= 16384) ? -2 : (seen >= 8192) ? -1 : 0;
                for (; up < 6 && seen < 4096; up++) seen *= 2;
                g_dsp.bst.num[FPVOS_BURST_UP] = up;
            }
            const int up = g_dsp.bst.num[FPVOS_BURST_UP];
            for (int ant = 0; ant < 4; ant++) {
                for (int i = 0; i < t->tones; i++) {
                    row_ant[ant][i].i = shift_up16(row_ant[ant][i].i, up);
                    row_ant[ant][i].q = shift_up16(row_ant[ant][i].q, up);
                }
                if (yhead_base != 0u) {
                    (void)stage_add(yhead_base + (uint32_t)(sym * 4 + ant) * row_bytes,
                                    row_ant[ant], row_bytes);
                }
            }
            cur_a0 += sym_bytes + (uint32_t)(t->fft / 16) * (uint32_t)sizeof(ar8030_ci16);
            continue;
        }

        /* Data symbols sym >= 3 */
        const int d = sym - 3;
        if (ahead == 2) {
            /* JOIN: reuse pre-transformed per-antenna rows from RAW */
            if (d >= 0 && d < FPVOS_BURST_RAW_MOST) {
                for (int ant = 0; ant < 4; ant++) {
                    memcpy(row_ant[ant], g_dsp.cp_raw_rows[d][ant], row_bytes);
                }
            } else {
                memset(row_ant, 0, sizeof(row_ant));
            }
        } else {
            for (int ant = 0; ant < 4; ant++) {
                (void)read_ring_quad_ant(cur_a0, a[2], a[3], lanes, ant, win[ant], sym_bytes);
                ar8030_burst_row_ant(t, turns, dc[ant], win[ant], 1, row_ant[ant]);
            }
            cur_a0 += sym_bytes + (uint32_t)(t->fft / 16) * (uint32_t)sizeof(ar8030_ci16);
        }

        if (ahead == 1) {
            /* RAW: cache per-antenna tone rows while CP runs header */
            if (d >= 0 && d < FPVOS_BURST_RAW_MOST) {
                for (int ant = 0; ant < 4; ant++) {
                    memcpy(g_dsp.cp_raw_rows[d][ant], row_ant[ant], row_bytes);
                }
            }
            continue;
        }

        const int up = g_dsp.bst.num[FPVOS_BURST_UP];
        /* Gather scattered pilots on the last symbol of the job when AT_CP_PILOT != 0 */
        if (pilot_base != 0u && idx == n - 1) {
            const int np = t->m * FPVOS_BURST_PILOTS;
            for (int ant = 0; ant < 4; ant++) {
                for (int j = 0; j < np; j++) {
                    ar8030_ci16 p = row_ant[ant][t->pilots[d][j]];
                    pil_out[ant][j].i = shift_up16(p.i, up);
                    pil_out[ant][j].q = shift_up16(p.q, up);
                }
                (void)stage_add(pilot_base + (uint32_t)(ant * np) * (uint32_t)sizeof(ar8030_ci16),
                                pil_out[ant], (uint32_t)np * (uint32_t)sizeof(ar8030_ci16));
            }
        }

        /* Fused shift + per-subcarrier MRC/IRC combine: Z[i] = sum_a mulc16(Y_a[i] << up, W_a[i]) */
        memset(z_row, 0, row_bytes);
        for (int ant = 0; ant < 4; ant++) {
            for (int i = 0; i < t->tones; i++) {
                ar8030_ci16 ys = {
                    shift_up16(row_ant[ant][i].i, up),
                    shift_up16(row_ant[ant][i].q, up)
                };
                ar8030_ci16 prod = mulc16(ys, g_dsp.cp_w[ant][i]);
                z_row[i].i = (int16_t)(z_row[i].i + prod.i);
                z_row[i].q = (int16_t)(z_row[i].q + prod.q);
            }
        }

        if (keep == 1) {
            uint32_t stash_addr = CP_STASH_BASE + (uint32_t)d * STASH_STEP_BYTES;
            (void)stage_add(stash_addr, z_row, row_bytes);
        } else {
            memcpy(g_dsp.bst.power, g_dsp.cp_power, (size_t)t->tones * sizeof(int16_t));
            ar8030_burst_symbol_eq(t, &g_dsp.bst, sym, z_row);
        }
    }

    (void)stage_add(DSP_DMEM_BASE + FPVOS_BURST_AT_NUM, g_dsp.bst.num,
                    sizeof(g_dsp.bst.num));
    if (keep != 1 && ahead == 0 && k + n > 3) {
        g_dsp.last_half = (k + n - 1 >= 15) ? 1u : 0u;
    }

    uint32_t sym_us = detect_wide_sym_us(t->m);
    if ((keep == 1 || ahead == 1 || ahead == 2) && sym_us > 6u) {
        sym_us -= 6u; /* matches ~42 us kept/raw vs ~48 us full at 40 MHz */
    }
    uint32_t lat_us = (uint32_t)n * sym_us;
#ifdef FPVOS_BEND_SPUR0
    if (keep != 1 && ahead != 1 && have_bend &&
        fpvos_burst_high((uint32_t)g_dsp.bst.num[FPVOS_BURST_RATE])) {
        uint32_t spurs = (uint32_t)(g_dsp.bst.spur[0] != 0u) +
                         (uint32_t)(g_dsp.bst.spur[1] != 0u);
        if (spurs > 0u) lat_us += spurs * g_dsp.lat.burst_spur_us / 6u;
    }
#else
    (void)have_bend;
#endif
    return lat_us;
}

static uint32_t exec_wide_symbols_wb(ar8030_burst_tables *t, const uint32_t a[5],
                                     int quad, int k, int n, int keep,
                                     const uint32_t turns[FPVOS_BURST_TURN_WORDS4],
                                     const ar8030_ci16 dc[4],
                                     const uint32_t lanes[4])
{
    const int ants = quad ? 4 : 2;
    const uint32_t sym_bytes_1 = (uint32_t)t->fft * (uint32_t)sizeof(ar8030_ci16);
    const uint32_t sym_bytes_2 = sym_bytes_1 * 2u;
    const uint32_t step_bytes  = (uint32_t)t->symbol * (uint32_t)sizeof(ar8030_ci16) * (uint32_t)(quad ? 1 : 2);
    uint32_t bend[FPVOS_BEND_WORDS];
    bool have_bend = false;
    bool hit_hdr2 = false;

    sync_bst_num_from_dmem();
    read_bend_from_dmem(t->m, bend, &have_bend);
    g_dsp.bst.follow = (t->m == 4) ? 1 : 0;
    if (k <= 2) {
        g_dsp.bst.signs = g_dsp.bst.num[FPVOS_BURST_SIGNS] & 1;
        load_sym0_from_dmem(t);
    }

    static ar8030_ci16 win_q[4][2048];
    static ar8030_ci16 win_2[2048][2];
    static ar8030_ci16 comb_s16[2048];
    static ar8030_cf fft_z[2048];
    static ar8030_ci16 row[AR8030_BURST_TONES];
    uint32_t cur_a0 = a[0];

    for (int idx = 0; idx < n; idx++) {
        int sym = k + idx;
        if (sym < 0 || sym >= (int)AR8030_DL_SYMBOLS) break;

        if (keep == 1 && quad && sym >= FPVOS_BURST_STASH_FROM) {
            /* Store combined+derotated ci16 time-domain samples (pre-bend) for later KEPT & fpvos_peek */
            for (int ant = 0; ant < 4; ant++) {
                (void)read_ring_quad_ant(cur_a0, a[2], a[3], lanes, ant, win_q[ant], sym_bytes_1);
            }
            const int times = 1 << turns[FPVOS_BURST_TIMES];
            for (int i = 0; i < t->fft; i++) {
                int re = 0, im = 0;
                for (int ant = 0; ant < 4; ant++) {
                    ar8030_ci16 s = win_q[ant][i];
                    ar8030_ci16 v = { (int16_t)(s.i * times - dc[ant].i),
                                      (int16_t)(s.q * times - dc[ant].q) };
                    ar8030_ci16 w = mul16(unpack_ci16(turns[FPVOS_BURST_FINE + (i & 63)]),
                                          unpack_ci16(turns[fpvos_burst_coarse((uint32_t)ant) + (i >> 6)]));
                    ar8030_ci16 p = mul16(v, w);
                    re += p.i;
                    im += p.q;
                }
                comb_s16[i] = (ar8030_ci16){ (int16_t)re, (int16_t)im };
            }
            uint32_t stash_addr = WIDE_STASH_BASE + (uint32_t)(sym - FPVOS_BURST_STASH_FROM) * STASH_STEP_BYTES;
            (void)stage_add(stash_addr, comb_s16, sym_bytes_1);
            cur_a0 += step_bytes;
            continue;
        }

        if (keep == 2 && quad && sym >= FPVOS_BURST_STASH_FROM) {
            uint32_t stash_addr = WIDE_STASH_BASE + (uint32_t)(sym - FPVOS_BURST_STASH_FROM) * STASH_STEP_BYTES;
            if (s2_bus_read(stash_addr, comb_s16, sym_bytes_1) == 0) {
                if (have_bend && t->fft == 2048) {
                    ar8030_burst_bend(comb_s16, sym, bend);
                }
                const int fft_n = t->fft;
                const int half  = t->tones / 2;
                for (int i = 0; i < fft_n; i++) {
                    fft_z[(i - fft_n / 32) & (fft_n - 1)] =
                        (ar8030_cf){ (float)comb_s16[i].i, (float)comb_s16[i].q };
                }
                ar8030_fft(fft_z, fft_n);
                const float sc = 8.0f / (float)fft_n;
                for (int i = 0; i < t->tones; i++) {
                    ar8030_cf v = fft_z[i < half ? (fft_n - half + i) : (i - half + 1)];
                    row[i] = (ar8030_ci16){ round_clip16_f(v.re * sc), round_clip16_f(v.im * sc) };
                }
                ar8030_burst_symbol(t, &g_dsp.bst, turns, sym, row);
            }
            continue;
        }

        /* Direct ring -> row_bent -> symbol */
        if (quad) {
            for (int ant = 0; ant < 4; ant++) {
                (void)read_ring_quad_ant(cur_a0, a[2], a[3], lanes, ant, win_q[ant], sym_bytes_1);
            }
            const ar8030_ci16 *const ptrs[4] = { win_q[0], win_q[1], win_q[2], win_q[3] };
            ar8030_burst_row_bent(t, turns, dc, ptrs, ants, 1, sym,
                                  have_bend ? bend : NULL, row);
        } else {
            (void)read_ring_bytes(cur_a0, a[2], a[3], win_2, sym_bytes_2);
            const ar8030_ci16 *const ptrs[2] = { &win_2[0][0], &win_2[0][1] };
            ar8030_burst_row_bent(t, turns, dc, ptrs, 2, 2, sym,
                                  have_bend ? bend : NULL, row);
        }
        ar8030_burst_symbol(t, &g_dsp.bst, turns, sym, row);
        if (sym == 2) hit_hdr2 = true;
        cur_a0 += step_bytes;
    }

    (void)stage_add(DSP_DMEM_BASE + FPVOS_BURST_AT_NUM, g_dsp.bst.num,
                    sizeof(g_dsp.bst.num));
    if (have_bend) {
        (void)stage_add(DSP_DMEM_BASE + FPVOS_BURST_AT_BEND, bend,
                        (size_t)FPVOS_BEND_WORDS * sizeof(uint32_t));
    }
    if (hit_hdr2) {
        const uint32_t row_bytes = (uint32_t)t->tones * (uint32_t)sizeof(ar8030_ci16);
        for (int s = 0; s < 3; s++) {
            (void)stage_add(DSP_DMEM_BASE + FPVOS_BURST_AT_SAID + (uint32_t)s * row_bytes,
                            g_dsp.bst.said[s], row_bytes);
            /* Mirror head[s] at PLANES + s * 0x1c00 (ap_fpvos.c burst_yhead0_ptr()) */
            (void)stage_add(DSP_DMEM_BASE + FPVOS_BURST_PLANES + (uint32_t)s * 0x1c00u,
                            g_dsp.bst.head[s], row_bytes);
        }
    }
    if (keep != 1 && k + n > 3) {
        g_dsp.last_half = (k + n - 1 >= 15) ? 1u : 0u;
    }

    uint32_t lat_us = (uint32_t)n * detect_wide_sym_us(t->m);
    if (hit_hdr2) lat_us += g_dsp.lat.burst_hdr_us;
#ifdef FPVOS_BEND_SPUR0
    if (keep != 1 && have_bend &&
        fpvos_burst_high((uint32_t)g_dsp.bst.num[FPVOS_BURST_RATE])) {
        uint32_t spurs = (uint32_t)(g_dsp.bst.spur[0] != 0u) +
                         (uint32_t)(g_dsp.bst.spur[1] != 0u);
        if (spurs > 0u) lat_us += spurs * g_dsp.lat.burst_spur_us / 6u;
    }
#else
    (void)have_bend;
#endif
    return lat_us;
}

static uint32_t exec_wide_pairs(ar8030_burst_tables *t, const uint32_t a[5])
{
    sync_bst_num_from_dmem();
    const int rate   = g_dsp.bst.num[FPVOS_BURST_RATE];
    const int p0     = (int)(a[1] & 0xffu);
    const int now    = (int)((a[1] >> 8) & 0xffu);
    const uint32_t dst_bits = a[2];
    int passes_left  = (int)a[3];
    const uint32_t dst_info = a[4];

    if (rate < 1 || rate > FPVOS_BURST_RATES || now <= 0) {
        if (dst_info != 0u) {
            uint32_t head[FPVOS_BURST_HEAD_WORDS];
            memset(head, 0, sizeof(head));
            (void)stage_add(dst_info, g_dsp.bst.num, sizeof(g_dsp.bst.num));
            (void)stage_add(dst_info + (uint32_t)sizeof(g_dsp.bst.num), head, sizeof(head));
        }
        return g_dsp.lat.burst_pair_us;
    }

    const int r        = rate - 1;
    const int pairs    = (int)fpvos_burst_pairs((uint32_t)rate, (uint32_t)t->m);
    const int hopeless = (r == 6) ? 330 : (r >= 4) ? 500 : (r % 2) ? 260 : 440;
    const int tries    = (r == 4 || r == 5) ? FPVOS_BURST_MOST_BASE : FPVOS_BURST_MOST;
    const ar8030_ldpc_rate code = (r == 6) ? AR8030_LDPC_R23
                                : (r == 1 || r == 3) ? AR8030_LDPC_R34
                                                     : AR8030_LDPC_R12;
    const int bits = AR8030_LDPC_N - ar8030_ldpc_checks(code);
    const int from = bits / 16;
    const int to   = (from + 15) / 16; /* == FPVOS_BURST_VECS(rate) */

    uint32_t head[FPVOS_BURST_HEAD_WORDS];
    if (p0 == 0) {
        memset(head, 0, sizeof(head));
    } else {
        (void)s2_bus_read(DSP_DMEM_BASE + FPVOS_BURST_AT_HEAD, head, sizeof(head));
    }
    head[FPVOS_BURST_H_RATE]  = (uint32_t)rate;
    head[FPVOS_BURST_H_HALF]  = g_dsp.last_half;
    head[FPVOS_BURST_H_PAIRS] = (uint32_t)pairs;

    static uint16_t packed[2 * 7][32];
    memset(packed, 0, sizeof(packed));
    int done_pairs = 0;
    uint32_t total_passes = 0u;

    for (int idx = 0; idx < now && (p0 + idx) < pairs; idx++) {
        int p = p0 + idx;
        int16_t llr[2][AR8030_LDPC_N];
        uint8_t word[2][AR8030_LDPC_N];
        int fails[2];
        int most = (passes_left < tries) ? passes_left : tries;
        if (most < 0) most = 0;
        int n_it = 0;

        ar8030_burst_llr(t, &g_dsp.bst, p, llr);
        for (int v = 0; v < 2; v++) {
            for (int i = 0; i < AR8030_LDPC_N; i++) word[v][i] = (uint8_t)(llr[v][i] < 0);
            fails[v] = ar8030_ldpc_syndrome_at(code, word[v], NULL, NULL);
        }
        if (fails[0] > hopeless && fails[1] > hopeless) most = 0;
        while (n_it < most && (fails[0] || fails[1])) {
            n_it++;
            for (int v = 0; v < 2; v++) {
                if (!fails[v]) continue;
                fails[v] = ar8030_ldpc_decode_word_at(code, llr[v], NULL, n_it, word[v], NULL);
            }
        }
        passes_left -= n_it;
        total_passes += (uint32_t)n_it;
        head[FPVOS_BURST_H_FAILS + p] = (uint32_t)fails[0] | ((uint32_t)n_it << 12) | ((uint32_t)fails[1] << 16);

        for (int v = 0; v < 2; v++) {
            for (int i = 0; i < bits; i++) {
                uint16_t *w = &packed[idx * to + (i / 16) % to][2 * (i % 16) + v];
                *w = (uint16_t)((*w >> 1) | ((uint16_t)word[v][i] << 15));
            }
        }
        done_pairs++;
    }

    if (done_pairs > 0) {
        (void)stage_add(dst_bits, packed, (uint32_t)(done_pairs * to * 64));
    }
    (void)stage_add(DSP_DMEM_BASE + FPVOS_BURST_AT_HEAD, head, sizeof(head));
    if (dst_info != 0u) {
        (void)stage_add(dst_info, g_dsp.bst.num, sizeof(g_dsp.bst.num));
        (void)stage_add(dst_info + (uint32_t)sizeof(g_dsp.bst.num), head, sizeof(head));
    }
    g_dsp.stats.ldpc_passes += total_passes;

    const uint32_t pair_us = (rate == 7) ? g_dsp.lat.burst_pair10_us : g_dsp.lat.burst_pair_us;
    return (uint32_t)(done_pairs > 0 ? done_pairs : 1) * pair_us +
           total_passes * g_dsp.lat.burst_pass_us;
}

static uint32_t exec_wide_op(uint32_t op, const uint32_t a[5])
{
    const int m = detect_wide_m();
    ar8030_burst_tables *t = ensure_burst_tables(m);
    if (!t) return 1u;

    if (g_dsp.sym0_set_by_api && g_dsp.sym0_written_m != m) {
        write_sym0_to_dmem(m, g_dsp.air_id);
    }

    switch (op) {
    case OPW_MEASURE: {
        const uint32_t quad = dmem_read_u32(FPVOS_BURST_AT_QUAD);
        uint32_t lanes[4] = { 0u, 0u, 0u, 0u };
        if (quad != 0u) {
            (void)s2_bus_read(DSP_DMEM_BASE + FPVOS_BURST_AT_LANES, lanes, sizeof(lanes));
            static ar8030_ci16 s4[4][WIDE_TAKEN];
            int32_t raw[FPVOS_COMB_RAW4_WORDS];
            memset(raw, 0, sizeof(raw));
            bool ok = true;
            for (int ant = 0; ant < 4; ant++) {
                if (read_ring_quad_ant(a[0], a[2], a[3], lanes, ant, s4[ant],
                                       WIDE_TAKEN * (uint32_t)sizeof(ar8030_ci16)) != 0) {
                    ok = false;
                    break;
                }
            }
            if (ok) measure_4ant_p16((const ar8030_ci16 (*)[WIDE_TAKEN])s4, raw);
            (void)stage_add(DSP_DMEM_BASE + FPVOS_BURST_AT_COV4, raw, sizeof(raw));
        } else {
            static ar8030_ci16 s2[WIDE_TAKEN][2];
            int32_t raw[FPVOS_COMB_RAW_WORDS];
            memset(raw, 0, sizeof(raw));
            if (read_ring_bytes(a[0], a[2], a[3], s2,
                                WIDE_TAKEN * 2u * (uint32_t)sizeof(ar8030_ci16)) == 0) {
                measure_2ant_consec((const ar8030_ci16 (*)[2])s2, raw);
            }
            (void)stage_add(DSP_DMEM_BASE + FPVOS_BURST_AT_COV, raw, sizeof(raw));
        }
        return g_dsp.lat.op_gather_us;
    }

    case OPW_SYMBOLS: {
        const uint32_t quad   = dmem_read_u32(FPVOS_BURST_AT_QUAD);
        const uint32_t cp_mrc = dmem_read_u32(FPVOS_BURST_AT_CP_MRC);
        uint32_t lanes[4] = { 0u, 0u, 0u, 0u };
        uint32_t turns[FPVOS_BURST_TURN_WORDS4];
        ar8030_ci16 dc[4];
        memset(turns, 0, sizeof(turns));
        memset(dc, 0, sizeof(dc));

        if (quad != 0u) {
            (void)s2_bus_read(DSP_DMEM_BASE + FPVOS_BURST_AT_LANES, lanes, sizeof(lanes));
            (void)s2_bus_read(DSP_DMEM_BASE + FPVOS_BURST_AT_TURNS, turns,
                              (size_t)FPVOS_BURST_TURN_WORDS4 * sizeof(uint32_t));
            (void)s2_bus_read(DSP_DMEM_BASE + FPVOS_BURST_AT_DC, dc, sizeof(dc));
        } else {
            (void)s2_bus_read(DSP_DMEM_BASE + FPVOS_BURST_AT_TURNS, turns,
                              (size_t)FPVOS_BURST_TURN_WORDS * sizeof(uint32_t));
            (void)s2_bus_read(DSP_DMEM_BASE + FPVOS_BURST_AT_DC, dc, 2u * sizeof(ar8030_ci16));
        }

        const int k     = (int)(a[1] & 0xffu);
        const int n     = (int)((a[1] >> 8) & 0xffu);
        const int keep  = (int)((a[1] >> 16) & 3u);
        const int ahead = (int)((a[1] >> 18) & 3u);
        if (cp_mrc != 0u) {
            return exec_wide_symbols_cp(t, a, k, n, keep, ahead, turns, dc, lanes);
        }
        return exec_wide_symbols_wb(t, a, quad != 0u ? 1 : 0, k, n, keep, turns, dc, lanes);
    }

    case OPW_PAIRS:
        return exec_wide_pairs(t, a);

    case OPW_REPLY:
        return exec_op_reply(a);

    default:
        return 1u;
    }
}

/* ---- Optional S2SIM_CEVA_VERIFY diagnostic hook ---- */

static void maybe_ceva_verify(enum dsp_prog prog, uint32_t op,
                              const uint32_t a[5], uint32_t lat_us)
{
    if (!g_dsp.verify_env && !g_dsp.verify_cb) return;
    g_dsp.stats.ceva_verify_checks++;
    if (g_dsp.verify_cb) {
        g_dsp.verify_cb(prog_magic(prog), op, a, lat_us, g_dsp.verify_ctx);
        return;
    }
    const int idx = (prog == PROG_WIDE) ? 1 : 0;
    const uint32_t bit = (op < 32u) ? (1u << op) : 0u;
    if (bit != 0u && !(g_dsp.verify_seen_mask[idx] & bit)) {
        g_dsp.verify_seen_mask[idx] |= bit;
        fprintf(stderr, "[sim_dsp] CEVA verify hook: prog=0x%08x op=%u a0=0x%08x a1=0x%08x lat=%u us\n",
                prog_magic(prog), op, a[0], a[1], lat_us);
    }
}

/* ---- Public API ---- */

void sim_dsp_default_latency(sim_dsp_latency_t *out)
{
    if (!out) return;
    out->boot_us          = 200u;
    out->swap_us          = 250u;
    out->op_ring_block_us = 60u;
    out->op_resample_us   = 67u;
    out->op_seek_us       = 183u;
    out->op_bins_us       = 125u;
    out->op_gather_us     = 44u;
    out->op_reply_us      = 12u;
    out->burst_sym_10m_us = 15u;
    out->burst_sym_20m_us = 30u;
    out->burst_sym_40m_us = 48u;
    out->burst_hdr_us     = 25u;
    out->burst_pair_us    = 8u;
    out->burst_pair10_us  = 9u;
    out->burst_pass_us    = 8u;
    out->burst_spur_us    = 35u;
}

int sim_dsp_init(const sim_dsp_latency_t *lat)
{
    sim_dsp_shutdown();
    memset(&g_dsp, 0, sizeof(g_dsp));

    if (lat) g_dsp.lat = *lat;
    else sim_dsp_default_latency(&g_dsp.lat);

    ar8030_slot_ddc_init(&g_dsp.ddc);
    g_dsp.air_id = FPVOS_BURST_ID_BUILT;

    const char *env = getenv("S2SIM_CEVA_VERIFY");
    g_dsp.verify_env = (env && env[0] == '1');

    g_dsp.initialized = true;
    s2_mmio_set_dsp_kick_cb(dsp_kick_trampoline, NULL);
    return 0;
}

void sim_dsp_shutdown(void)
{
    for (int i = 0; i < 3; i++) {
        free(g_dsp.tbl[i]);
        g_dsp.tbl[i] = NULL;
    }
    if (g_dsp.initialized) {
        s2_mmio_set_dsp_kick_cb(NULL, NULL);
    }
    g_dsp.initialized = false;
    g_dsp.running     = false;
    g_dsp.boot_pending = false;
    g_dsp.job_pending = false;
}

void sim_dsp_set_air_id(uint8_t xor_id)
{
    g_dsp.air_id = xor_id;
    g_dsp.sym0_set_by_api = true;
    s2_core_id prev = s2_bus_current_core();
    s2_bus_set_current_core(S2_CORE_DSP);
    int m = detect_wide_m();
    write_sym0_to_dmem(m, xor_id);
    s2_bus_set_current_core(prev);
}

void sim_dsp_set_wide_m(int m)
{
    g_dsp.wide_m_override = (m == 1 || m == 2 || m == 4) ? m : 0;
}

void sim_dsp_load_maps(const uint32_t *maps, uint32_t words)
{
    if (!maps || words == 0u) return;
    if (words > FPVOS_MAPS_WORDS) words = FPVOS_MAPS_WORDS;
    memcpy(g_dsp.maps, maps, (size_t)words * sizeof(uint32_t));
    if (words < FPVOS_MAPS_WORDS) {
        memset(g_dsp.maps + words, 0, (size_t)(FPVOS_MAPS_WORDS - words) * sizeof(uint32_t));
    }
    g_dsp.maps_loaded = true;

    s2_core_id prev = s2_bus_current_core();
    s2_bus_set_current_core(S2_CORE_DSP);
    uint32_t n1 = (words > (uint32_t)FPVOS_MAPS_FIRST) ? (uint32_t)FPVOS_MAPS_FIRST : words;
    (void)s2_bus_write(MAPS1_BASE, g_dsp.maps, (size_t)n1 * sizeof(uint32_t));
    if (words > (uint32_t)FPVOS_MAPS_FIRST) {
        uint32_t n2 = words - (uint32_t)FPVOS_MAPS_FIRST;
        (void)s2_bus_write(MAPS2_BASE, g_dsp.maps + FPVOS_MAPS_FIRST, (size_t)n2 * sizeof(uint32_t));
    }
    s2_bus_set_current_core(prev);
}

void sim_dsp_set_verify_cb(sim_dsp_verify_cb cb, void *ctx)
{
    g_dsp.verify_cb  = cb;
    g_dsp.verify_ctx = ctx;
}

void sim_dsp_on_kick(uint32_t boot_vec)
{
    if (!g_dsp.initialized) return;
    g_dsp.boot_vec     = boot_vec;
    g_dsp.running      = false;
    g_dsp.boot_pending = true;
    g_dsp.job_pending  = false;
    g_dsp.job_is_swap  = false;
    g_dsp.active_prog  = PROG_NARROW5;
    g_dsp.jobs_cnt     = 0u;
    g_dsp.cp_w_have    = 0u;
    g_dsp.cp_w_valid   = false;
    g_dsp.boot_done_bb = s2_clock_bb_ticks64() + us_to_bb(g_dsp.lat.boot_us);
    stage_reset();
    memset(&g_dsp.soft_st, 0, sizeof(g_dsp.soft_st));
    memset(&g_dsp.bst, 0, sizeof(g_dsp.bst));
    memset(g_dsp.x8_hist, 0, sizeof(g_dsp.x8_hist));
    memset(g_dsp.time_5m, 0, sizeof(g_dsp.time_5m));
}

void sim_dsp_step(uint64_t now_bb64)
{
    if (!g_dsp.initialized) return;

    s2_core_id prev = s2_bus_current_core();
    s2_bus_set_current_core(S2_CORE_DSP);

    if (g_dsp.boot_pending) {
        if (now_bb64 < g_dsp.boot_done_bb) {
            s2_bus_set_current_core(prev);
            return;
        }
        g_dsp.boot_pending = false;
        g_dsp.running      = true;
        g_dsp.active_prog  = PROG_NARROW5;
        g_dsp.jobs_cnt     = 0u;
        dmem_write_u32(MB_MAGIC_OFF, DSP_MAGIC_NARROW5);
        dmem_write_u32(MB_JOBS_OFF, 0u);
        dmem_write_u32(MB_OP_OFF, 0u);
        g_dsp.stats.last_prog_magic = DSP_MAGIC_NARROW5;
        if (g_dsp.sym0_set_by_api) {
            write_sym0_to_dmem(detect_wide_m(), g_dsp.air_id);
        }
    }

    if (!g_dsp.running) {
        s2_bus_set_current_core(prev);
        return;
    }

    if (!g_dsp.job_pending) {
        uint32_t op = dmem_read_u32(MB_OP_OFF);
        if (op == 0u) {
            s2_bus_set_current_core(prev);
            return;
        }
        uint32_t a[5];
        (void)s2_bus_read(DSP_DMEM_BASE + MB_A0_OFF, a, sizeof(a));
        g_dsp.job_pending = true;
        g_dsp.job_op      = op;
        memcpy(g_dsp.job_args, a, sizeof(a));
        stage_reset();

        if (op == OP_OTHER) {
            g_dsp.job_is_swap = true;
            g_dsp.job_lat_us  = g_dsp.lat.swap_us;
            g_dsp.job_done_bb = now_bb64 + us_to_bb(g_dsp.job_lat_us);
        } else {
            g_dsp.job_is_swap = false;
            if (g_dsp.active_prog == PROG_WIDE) {
                g_dsp.job_lat_us = exec_wide_op(op, a);
            } else {
                g_dsp.job_lat_us = exec_narrow5_op(op, a);
            }
            g_dsp.job_done_bb = now_bb64 + us_to_bb(g_dsp.job_lat_us);
            maybe_ceva_verify(g_dsp.active_prog, op, a, g_dsp.job_lat_us);
        }
    }

    if (g_dsp.job_pending && now_bb64 >= g_dsp.job_done_bb) {
        if (g_dsp.job_is_swap) {
            enum dsp_prog next = (g_dsp.active_prog == PROG_NARROW5) ? PROG_WIDE : PROG_NARROW5;
            g_dsp.active_prog = next;
            g_dsp.jobs_cnt    = 0u;
            g_dsp.cp_w_have   = 0u;
            g_dsp.cp_w_valid  = false;
            g_dsp.stats.program_swaps++;
            uint32_t magic = prog_magic(next);
            g_dsp.stats.last_prog_magic = magic;
            if (next == PROG_WIDE) {
                int m = detect_wide_m();
                if (g_dsp.sym0_set_by_api && g_dsp.sym0_written_m != m) {
                    write_sym0_to_dmem(m, g_dsp.air_id);
                } else {
                    uint32_t probe = dmem_read_u32(FPVOS_BURST_AT_SYM0);
                    if (probe == 0u) write_sym0_to_dmem(m, g_dsp.air_id);
                }
            }
            dmem_write_u32(MB_MAGIC_OFF, magic);
            dmem_write_u32(MB_JOBS_OFF, 0u);
            dmem_write_u32(MB_OP_OFF, 0u);
        } else {
            stage_commit();
            g_dsp.jobs_cnt++;
            dmem_write_u32(MB_JOBS_OFF, g_dsp.jobs_cnt);
            dmem_write_u32(MB_OP_OFF, 0u);
            g_dsp.stats.total_jobs++;
        }
        g_dsp.stats.last_op = g_dsp.job_op;
        if (g_dsp.job_lat_us > g_dsp.stats.max_latency_us) {
            g_dsp.stats.max_latency_us = g_dsp.job_lat_us;
        }
        g_dsp.job_pending = false;
        g_dsp.job_is_swap = false;
    }

    s2_bus_set_current_core(prev);
}

bool sim_dsp_is_running(void)
{
    return g_dsp.running;
}

bool sim_dsp_is_burst_mode(void)
{
    return g_dsp.running && g_dsp.active_prog == PROG_WIDE;
}

const sim_dsp_stats_t *sim_dsp_stats(void)
{
    return &g_dsp.stats;
}
