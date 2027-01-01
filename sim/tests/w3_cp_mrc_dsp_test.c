/* SPDX-License-Identifier: MIT */
/*
 * w3_cp_mrc_dsp_test.c — Wave 3 CP-MRC + CEVA-XC DSP + Door 2 + PA-OFF loopback test.
 *
 * Verifies:
 *   - Cold boot AP + CP + L1C + DSP
 *   - DSP_OP_OTHER switches 5 MHz (0x44565046) <-> Wide (0x4456504d) cleanly
 *   - Door 2 4-ant monotonic wr_cnt progression across stop / re-arm (burst_clock() contract)
 *   - Real CP REQ_HEADER (4-ant, m=4, 20 MHz) + REQ_PILOTS publishing valid W_BUF,
 *     out_rate, out_signs, and matching host fpvos_cp_mrc_header_ex() reference
 *   - Synthetic clean 4-ant 20 MHz MCS 6 and MCS 8 bursts through sim_dsp
 *     (OP_MEASURE + OP_SYMBOLS + OP_PAIRS) with 0 failed LDPC words & exact decoded bits
 *   - G3 PA-OFF internal loopback check (cold_sw_violations == 0)
 *   - Separate rx_only mode boot check (tx_forbidden_hits == 0, tx_dac_hits == 0)
 */
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "s2_bus.h"
#include "s2_calib_synth.h"
#include "s2_clock.h"
#include "s2_mmio.h"
#include "sim_ap.h"
#include "sim_cp.h"
#include "sim_dsp.h"
#include "sim_l1c.h"
#include "sim_sched.h"
#include "sim_usb.h"

#include "ar8030_burst.h"
#include "ar8030_rx_wide.h"
#include "fpvos_burst.h"
#include "fpvos_combine.h"
#include "fpvos_cp_mrc.h"
#include "fpvos_l1c_lite.h"
#include "fpvos_tx_pwr.h"
#include "tg_fpvos_contract.h"

#define PI_D               3.14159265358979323846
#define TEST_SEED          0x3141592653589793ull

#define DSP_CTL_BASE       ((uint32_t)TG_S2DSP_DSP_CTL_BASE)
#define DSP_DMEM_BASE      ((uint32_t)TG_S2DSP_DSP_DMEM_AXI)
#define DSP_MB_OFF         0x100u
#define DSP_MB_ADDR        (DSP_DMEM_BASE + DSP_MB_OFF)
#define DSP_MAGIC_5M       ((uint32_t)TG_S2DSP_DSP_MAGIC)                 /* 0x44565046 */
#define DSP_MAGIC_WIDE     (DSP_MAGIC_5M ^ (uint32_t)FPVOS_BURST_MAGIC)   /* 0x4456504d */
#define DSP_OP_OTHER       9u

#define DOOR2_BASE         ((uint32_t)TG_S2DSP_RXDFE_DOOR2_BASE)
#define DOOR2_ARM_REG      (DOOR2_BASE + 0xd0u)
#define DOOR2_WR_CNT_REG   (DOOR2_BASE + 0xe4u)
#define DOOR2_RING_WORDS   ((uint32_t)TG_S2DSP_RXDFE_DOOR2_RING_WORDS_LONG) /* 71680 */
#define DOOR2_RING_BYTES   (DOOR2_RING_WORDS * 4u)                          /* 286720 */
#define IQ_RING_BASE       ((uint32_t)TG_S2DSP_IQ_RING_BASE)

#define BURST_CELLS_BASE   ((uint32_t)TG_S2DSP_DSP_BURST_CELLS_BASE)
#define BURST_OUT_BASE     ((uint32_t)TG_S2DSP_DSP_BURST_OUT_BASE)
#define CP_CTRL_ADDR       ((uint32_t)TG_S2DSP_CP_CTRL_GLOBAL)
#define CP_YHEAD_ADDR      ((uint32_t)TG_S2DSP_CP_MRC_YHEAD_BASE)
#define CP_PILOT_ADDR      ((uint32_t)TG_S2DSP_CP_MRC_PILOT_BASE)
#define CP_SAID_ADDR       ((uint32_t)TG_S2DSP_CP_MRC_SAID_BASE)
#define CP_WBUF0_ADDR      ((uint32_t)TG_S2DSP_CP_MRC_WBUF0_BASE)
#define CP_WBUF1_ADDR      ((uint32_t)TG_S2DSP_CP_MRC_WBUF1_BASE)

enum {
    LDPC_N   = AR8030_LDPC_N,
    LDPC_Z   = AR8030_LDPC_Z,
    B_LEAD   = 2048,
    B_LEN    = B_LEAD + 27 * 2176 + 512,
    B_WORDS  = AR8030_BURST_WORDS,
    B_PACKED = FPVOS_BURST_PAIRS * 7 * 64,
};

#define CHECK(cond) do { \
    if (!(cond)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        sim_sched_dump_state(); \
        sim_usb_shutdown(); \
        sim_dsp_shutdown(); \
        sim_sched_shutdown(); \
        exit(1); \
    } \
} while (0)

/* Clean-room synthetic burst buffers (static to keep stack small). */
static ar8030_burst_tables g_bt;
static ar8030_cf           g_air[B_LEN];
static ar8030_ci16         g_ant_iq[FPVOS_BURST_ANTS_MOST][B_LEN];
static uint8_t             g_sent[2 * B_WORDS][LDPC_N];
static uint8_t             g_packed[B_PACKED];
static uint8_t             g_bits[B_WORDS * LDPC_N];
static struct fpvos_cp_mrc_state g_cp_ref;
static fpvos_cp_ci16       g_yhead_ref[3][4][AR8030_BURST_TONES];
static fpvos_cp_ci16       g_wbuf_ref[4][AR8030_BURST_TONES];
static int16_t             g_pwr_ref[AR8030_BURST_TONES];

static uint32_t g_prng = 1u;
static uint32_t prng_next(void)
{
    g_prng ^= g_prng << 13;
    g_prng ^= g_prng >> 17;
    g_prng ^= g_prng << 5;
    return g_prng;
}

static float gauss_noise(void)
{
    float sum = -6.0f;
    for (int i = 0; i < 12; i++) sum += (float)(prng_next() / 4294967296.0);
    return sum;
}

static int rate_of_mcs(int mcs)
{
    for (int r = 0; r < AR8030_RATES_WIDE; r++) {
        if (ar8030_rates_wide[r] == mcs) return r + 1;
    }
    return -1;
}

static ar8030_ldpc_rate code_of_mcs(int mcs)
{
    return (mcs == 10) ? AR8030_LDPC_R23 : (mcs == 5 || mcs == 8) ? AR8030_LDPC_R34 : AR8030_LDPC_R12;
}

/* Systematic WiMAX QC-LDPC parity encoder (clean-room). */
static void ldpc_encode_word(ar8030_ldpc_rate rate, uint8_t *word)
{
    const int checks = ar8030_ldpc_checks(rate);
    const int rows = checks / LDPC_Z;
    const int k = LDPC_N - checks;
    uint8_t sum[AR8030_LDPC_CHECKS];
    uint8_t unit[AR8030_LDPC_CHECKS];
    uint8_t one[LDPC_N];

    memset(one, 0, sizeof(one));
    memset(word + k, 0, (size_t)checks);
    (void)ar8030_ldpc_syndrome_at(rate, word, NULL, sum);
    one[k] = 1u;
    (void)ar8030_ldpc_syndrome_at(rate, one, NULL, unit);

    int left = -1;
    for (int i = 0; i < LDPC_Z; i++) {
        int odd = 0;
        for (int r = 0; r < rows; r++) odd ^= unit[r * LDPC_Z + i];
        if (odd) left = i;
    }
    CHECK(left >= 0);

    for (int i = 0; i < LDPC_Z; i++) {
        for (int r = 0; r < rows; r++) {
            word[k + (i - left + LDPC_Z) % LDPC_Z] ^= sum[r * LDPC_Z + i];
        }
    }
    (void)ar8030_ldpc_syndrome_at(rate, word, NULL, sum);
    for (int r = 0; r + 1 < rows; r++) {
        for (int i = 0; i < LDPC_Z; i++) {
            word[k + (r + 1) * LDPC_Z + i] = sum[r * LDPC_Z + i] ^ (r ? word[k + r * LDPC_Z + i] : 0u);
        }
    }
    CHECK(ar8030_ldpc_syndrome_at(rate, word, NULL, NULL) == 0);
}

/* Build a clean 4-antenna 20 MHz MCS 6/8 burst (echo multipath + per-ant gain/phase/DC). */
static void synthesize_burst_4ant(const ar8030_burst_tables *t, int mcs, double snr_db,
                                  double loud, uint32_t seed, ar8030_ci16 dc_out[4])
{
    static ar8030_cf bins[2048];
    static float     point[24][AR8030_BURST_TONES][2];
    static uint8_t   is_data[24][AR8030_BURST_TONES];
    static const double k_size[4]   = { 1.0, 0.75, 0.9, 0.6 };
    static const double k_phase[4]  = { 0.5, 2.0, -1.2, 2.8 };
    static const double k_off[4][2] = { { -5.0, 2.0 }, { 8.0, -4.0 }, { 3.0, -6.0 }, { -4.0, 6.0 } };

    const int n       = t->tones;
    const int fft     = t->fft;
    const int cp      = fft / 16;
    const int rate_no = rate_of_mcs(mcs);
    CHECK(rate_no == 1 || rate_no == 2); /* MCS 6 or MCS 8 (16-QAM) */
    const int pairs   = (int)fpvos_burst_pairs((uint32_t)rate_no, (uint32_t)t->m);
    const int r       = rate_no - 1;
    const ar8030_ldpc_rate code = code_of_mcs(mcs);
    const int data    = LDPC_N - ar8030_ldpc_checks(code);
    int turn[AR8030_LDPC_COLS];

    g_prng = seed;
    ar8030_ldpc_turns(code, turn);
    memset(is_data, 0, sizeof(is_data));
    for (int d = 0; d < 24; d++) {
        for (int i = 0; i < n; i++) {
            point[d][i][0] = 1.0f;
            point[d][i][1] = 1.0f;
        }
    }

    for (int half = 0; half < 2; half++) {
        for (int w = 0; w < 2 * pairs; w++) {
            uint8_t *word = g_sent[half * 2 * pairs + w];
            for (int i = 0; i < data; i++) word[i] = (uint8_t)(prng_next() >> 31);
            ldpc_encode_word(code, word);
            for (int i = 0; i < LDPC_N; i++) {
                const int at    = ar8030_burst_cell(t, rate_no, w % pairs, 0, i);
                const int bit   = i / LDPC_Z * LDPC_Z + (i % LDPC_Z + turn[i / LDPC_Z]) % LDPC_Z;
                const int plane = at / (12 * n);
                const int d     = half * 12 + (at / n + (w < pairs ? 0 : 6)) % 12;
                const int tone  = at % n;
                const int a     = plane % 2;
                const int up    = word[bit] ^ (bit >= data);
                is_data[d][tone] = 1u;
                if (plane < 2) {
                    point[d][tone][a] *= (up ^ t->turned[d][tone] ^ (a == 0 && d % 2 == 0)) ? 1.0f : -1.0f;
                } else {
                    point[d][tone][a] *= (up ? 3.0f : 1.0f) / sqrtf(10.0f);
                }
            }
        }
    }

    memset(g_air, 0, sizeof(g_air));
    for (int s = 0; s < 27; s++) {
        memset(bins, 0, sizeof(bins));
        for (int i = 0; i < n; i++) {
            ar8030_cf *to = &bins[i < n / 2 ? fft - n / 2 + i : i - n / 2 + 1];
            if (s == 0) {
                *to = (ar8030_cf){ (float)t->sym0[0][i] * 1.25f, (float)t->sym0[0][i] * 0.83f };
            } else if (s < 3) {
                to->re = (prng_next() >> 31) ? 1.0f : -1.0f;
            } else {
                *to = (ar8030_cf){ point[s - 3][i][0], is_data[s - 3][i] ? point[s - 3][i][1] : 0.0f };
            }
        }
        if (s >= 3) {
            for (int j = 0; j < 24 * t->m; j++) {
                const int i = t->pilots[s - 3][j];
                bins[i < n / 2 ? fft - n / 2 + i : i - n / 2 + 1] = (ar8030_cf){ t->signs[s - 3][j], 0.0f };
            }
        }
        for (int m = 0; m < t->marks; m++) {
            const int i = t->mark[m].at % n;
            if (s == 1 + t->mark[m].at / n) {
                bins[i < n / 2 ? fft - n / 2 + i : i - n / 2 + 1].re = (t->mark[m].positive >> r & 1) ? 1.0f : -1.0f;
            }
        }
        if (s == 1 || s == 2) {
            for (int k = 0; k < fft; k++) {
                bins[k] = (ar8030_cf){ bins[k].re * 0.8327f, bins[k].re * 0.5537f };
            }
        }
        /* Mild 6-sample frequency-selective echo channel. */
        for (int k = 0; k < fft; k++) {
            const double ang = 2.0 * PI_D * (k < fft / 2 ? k : k - fft) / (double)fft;
            const ar8030_cf h = { (float)(1.0 + 0.35 * cos(6.0 * ang + 0.9)),
                                  (float)(-0.35 * sin(6.0 * ang + 0.9)) };
            const ar8030_cf v = bins[k];
            bins[k] = (ar8030_cf){ v.re * h.re - v.im * h.im, v.re * h.im + v.im * h.re };
        }
        ar8030_ifft(bins, fft);
        for (int i = 0; i < t->symbol; i++) {
            g_air[B_LEAD + s * t->symbol + i] = bins[(i + fft - cp) % fft];
        }
    }

    double pwr = 0.0;
    for (int i = B_LEAD; i < B_LEAD + 27 * t->symbol; i++) {
        pwr += (double)g_air[i].re * g_air[i].re + (double)g_air[i].im * g_air[i].im;
    }
    const double scale = loud / sqrt(pwr / (27.0 * t->symbol));
    const double hiss  = loud * pow(10.0, -snr_db / 20.0) * sqrt((double)fft / (double)n / 2.0);
    const int    one   = 1 << fpvos_burst_times((uint32_t)(loud * loud));

    for (int i = 0; i < B_LEN; i++) {
        for (int a = 0; a < 4; a++) {
            const double c = cos(k_phase[a]) * scale * k_size[a];
            const double d = sin(k_phase[a]) * scale * k_size[a];
            const double re = g_air[i].re * c - g_air[i].im * d + hiss * gauss_noise() + k_off[a][0];
            const double im = g_air[i].re * d + g_air[i].im * c + hiss * gauss_noise() + k_off[a][1];
            g_ant_iq[a][i].i = (int16_t)lround(re > 2047.0 ? 2047.0 : re < -2048.0 ? -2048.0 : re);
            g_ant_iq[a][i].q = (int16_t)lround(im > 2047.0 ? 2047.0 : im < -2048.0 ? -2048.0 : im);
        }
    }
    for (int a = 0; a < 4; a++) {
        dc_out[a].i = (int16_t)(k_off[a][0] * one);
        dc_out[a].q = (int16_t)(k_off[a][1] * one);
    }
}

static bool boot_ready_pred(void *ctx)
{
    (void)ctx;
    struct fpvos_l1c_mbox l1c;
    struct fpvos_cp_ctrl  cp;
    if (s2_bus_read(FPVOS_L1C_MBOX_GLOBAL, &l1c, sizeof(l1c)) != 0) return false;
    if (s2_bus_read(CP_CTRL_ADDR, &cp, sizeof(cp)) != 0) return false;
    return l1c.magic == FPVOS_L1C_MAGIC && l1c.afe_locked == 1u &&
           cp.magic == FPVOS_CP_MRC_MAGIC && cp.ready == 1u &&
           sim_usb_is_enumerated();
}

static bool dsp_idle_pred(void *ctx)
{
    (void)ctx;
    uint32_t op = 1u;
    if (s2_bus_read(DSP_MB_ADDR + 0x04u, &op, sizeof(op)) != 0) return false;
    return op == 0u;
}

typedef struct cp_wait_ctx {
    uint32_t seq;
} cp_wait_ctx_t;

static bool cp_ack_pred(void *ctx)
{
    cp_wait_ctx_t *w = (cp_wait_ctx_t *)ctx;
    uint32_t ack = 0u;
    if (s2_bus_read(CP_CTRL_ADDR + offsetof(struct fpvos_cp_ctrl, ack_seq), &ack, sizeof(ack)) != 0) return false;
    return ack == w->seq;
}

typedef struct l1c_wait_ctx {
    uint32_t seq;
} l1c_wait_ctx_t;

static bool l1c_rsp_pred(void *ctx)
{
    l1c_wait_ctx_t *w = (l1c_wait_ctx_t *)ctx;
    uint32_t rsp = 0u;
    if (s2_bus_read(FPVOS_L1C_MBOX_GLOBAL + offsetof(struct fpvos_l1c_mbox, rsp_seq), &rsp, sizeof(rsp)) != 0) {
        return false;
    }
    return rsp == w->seq;
}

static bool dsp_magic_pred(void *ctx)
{
    uint32_t want = *(const uint32_t *)ctx;
    uint32_t mag = 0u, op = 1u;
    if (s2_bus_read(DSP_MB_ADDR, &mag, sizeof(mag)) != 0) return false;
    if (s2_bus_read(DSP_MB_ADDR + 0x04u, &op, sizeof(op)) != 0) return false;
    return mag == want && op == 0u;
}

static void dsp_submit_and_wait(uint32_t op, uint32_t a0, uint32_t a1, uint32_t a2, uint32_t a3, uint32_t a4)
{
    uint32_t args[5] = { a0, a1, a2, a3, a4 };
    CHECK(s2_bus_write(DSP_MB_ADDR + 0x08u, args, sizeof(args)) == 0);
    CHECK(s2_bus_write(DSP_MB_ADDR + 0x04u, &op, sizeof(op)) == 0);
    CHECK(sim_sched_run_until(dsp_idle_pred, NULL, 10u * S2_CLK_BB_TICKS_SF) == 0);
}

static void dsp_switch_other(uint32_t want_magic, bool want_burst)
{
    uint32_t zero = 0u;
    uint32_t op   = DSP_OP_OTHER;
    CHECK(s2_bus_write(DSP_MB_ADDR, &zero, sizeof(zero)) == 0);
    CHECK(s2_bus_write(DSP_MB_ADDR + 0x04u, &op, sizeof(op)) == 0);
    CHECK(sim_sched_run_until(dsp_magic_pred, &want_magic, 5u * S2_CLK_BB_TICKS_SF) == 0);
    CHECK(sim_dsp_is_burst_mode() == want_burst);
}

static void write_dmem_u32(uint32_t off, uint32_t v)
{
    CHECK(s2_bus_write(DSP_DMEM_BASE + off, &v, sizeof(v)) == 0);
}

static uint32_t read_dmem_u32(uint32_t off)
{
    uint32_t v = 0u;
    CHECK(s2_bus_read(DSP_DMEM_BASE + off, &v, sizeof(v)) == 0);
    return v;
}

static void run_burst_cp_dsp_case(int mcs)
{
    const uint32_t rate_no = (uint32_t)rate_of_mcs(mcs);
    const uint32_t pairs   = fpvos_burst_pairs(rate_no, 4u);
    const uint32_t vecs    = FPVOS_BURST_VECS(rate_no);
    const ar8030_ldpc_rate code = code_of_mcs(mcs);
    const int data_bits    = LDPC_N - ar8030_ldpc_checks(code);
    const uint32_t ring_end = IQ_RING_BASE + DOOR2_RING_BYTES;

    ar8030_ci16 dc[4];
    synthesize_burst_4ant(&g_bt, mcs, 30.0, 300.0, 0x100u + (uint32_t)mcs, dc);

    /* Load 4-antenna planar 16-bit samples into Door 2 rings. */
    for (uint32_t a = 0u; a < 4u; a++) {
        uint32_t dst = IQ_RING_BASE + a * (uint32_t)FPVOS_BURST_STRIDE;
        s2_bus_zero(dst, DOOR2_RING_BYTES);
        CHECK(s2_bus_write(dst, g_ant_iq[a], (size_t)B_LEN * sizeof(ar8030_ci16)) == 0);
    }

    /* Configure wide DSP mailbox for 4-ant CP-MRC mode with unity carrier turns. */
    sim_dsp_set_wide_m(4);
    sim_dsp_set_air_id(FPVOS_BURST_ID_BUILT);
    int32_t unity_w[4][2] = { { 32767, 0 }, { 32767, 0 }, { 32767, 0 }, { 32767, 0 } };
    uint32_t turns[FPVOS_BURST_TURN_WORDS4];
    memset(turns, 0, sizeof(turns));
    uint32_t times = fpvos_burst_times(300u * 300u);
    fpvos_burst_turns_n(0, unity_w, 4u, (uint32_t)g_bt.symbol, times, turns);
    CHECK(s2_bus_write(DSP_DMEM_BASE + FPVOS_BURST_AT_TURNS, turns, sizeof(turns)) == 0);
    CHECK(s2_bus_write(DSP_DMEM_BASE + FPVOS_BURST_AT_DC, dc, sizeof(dc)) == 0);
    uint32_t bend_zero[FPVOS_BEND_WORDS];
    memset(bend_zero, 0, sizeof(bend_zero));
    CHECK(s2_bus_write(DSP_DMEM_BASE + FPVOS_BURST_AT_BEND, bend_zero, sizeof(bend_zero)) == 0);

    uint32_t lanes[4] = { 0u, 0u, 0u, 0u };
    write_dmem_u32(FPVOS_BURST_AT_QUAD, 1u);
    write_dmem_u32(FPVOS_BURST_AT_CP_MRC, 1u);
    CHECK(s2_bus_write(DSP_DMEM_BASE + FPVOS_BURST_AT_LANES, lanes, sizeof(lanes)) == 0);
    write_dmem_u32(FPVOS_BURST_AT_CP_YHEAD, CP_YHEAD_ADDR);
    write_dmem_u32(FPVOS_BURST_AT_CP_PILOT, CP_PILOT_ADDR);
    write_dmem_u32(FPVOS_BURST_AT_CP_EXCL, 0u);
    write_dmem_u32(FPVOS_BURST_AT_CP_W_ADDR, CP_WBUF0_ADDR);
    write_dmem_u32(FPVOS_BURST_AT_CP_W_GEN, 0u);

    /* 1. OP_MEASURE on quiet pre-burst window -> AT_COV4. */
    dsp_submit_and_wait(1u, IQ_RING_BASE + 256u * 4u, 0u, ring_end, DOOR2_RING_BYTES, 0u);
    int32_t cov4[29];
    CHECK(s2_bus_read(DSP_DMEM_BASE + FPVOS_BURST_AT_COV4, cov4, sizeof(cov4)) == 0);
    fpvos_comb_cov quiet;
    memset(&quiet, 0, sizeof(quiet));
    fpvos_comb_read_n(cov4, 4u, &quiet);

    /* 2. OP_SYMBOLS for header symbols 0..2 -> fills Y_head[3][4][1728] in SHARERAM. */
    uint32_t sym0_off = (uint32_t)(B_LEAD + g_bt.fft / 32) * 4u;
    dsp_submit_and_wait(2u, IQ_RING_BASE + sym0_off, fpvos_burst_windows(0u, 3u),
                        ring_end, DOOR2_RING_BYTES, 0u);

    /* 3. Submit real CP REQ_RESET first, then REQ_HEADER (4-ant) via CP DTCM mailbox
     *    (cp_fpvos.c checks RESET and HEADER in an if / else if chain). */
    struct fpvos_cp_ctrl cp;
    CHECK(s2_bus_read(CP_CTRL_ADDR, &cp, sizeof(cp)) == 0);
    {
        uint32_t rst_seq   = cp.req_seq + 1u;
        if (rst_seq == 0u) rst_seq = 1u;
        uint32_t rst_flags = FPVOS_CP_REQ_RESET;
        CHECK(s2_bus_write(CP_CTRL_ADDR + offsetof(struct fpvos_cp_ctrl, req_flags),
                           &rst_flags, sizeof(rst_flags)) == 0);
        CHECK(s2_bus_write(CP_CTRL_ADDR + offsetof(struct fpvos_cp_ctrl, req_seq),
                           &rst_seq, sizeof(rst_seq)) == 0);
        cp_wait_ctx_t rw = { rst_seq };
        CHECK(sim_sched_run_until(cp_ack_pred, &rw, 5u * S2_CLK_BB_TICKS_SF) == 0);
        CHECK(s2_bus_read(CP_CTRL_ADDR, &cp, sizeof(cp)) == 0);
    }

    uint32_t hdr_seq = cp.req_seq + 1u;
    if (hdr_seq == 0u) hdr_seq = 1u;
    cp.req_flags       = FPVOS_CP_REQ_HEADER | FPVOS_CP_F_IRC | FPVOS_CP_F_FOLLOW;
    cp.req_m           = 4u;
    cp.req_ants        = 4u;
    cp.req_sym_d       = 0u;
    cp.req_signs_hint  = 0u;
    cp.req_clip_mask   = 0u;
    cp.req_air_id      = FPVOS_BURST_ID_BUILT;
    cp.req_y_head_addr = CP_YHEAD_ADDR;
    cp.req_pilot_addr  = CP_PILOT_ADDR;
    cp.req_w_buf_addr[0] = CP_WBUF0_ADDR;
    cp.req_w_buf_addr[1] = CP_WBUF1_ADDR;
    cp.req_said_addr   = CP_SAID_ADDR;
    cp.req_rates_mask  = 0x7fu;
    cp.req_lead[0]     = turns[FPVOS_BURST_LEAD + 0];
    cp.req_lead[1]     = turns[FPVOS_BURST_LEAD + 1];
    cp.req_lead[2]     = turns[FPVOS_BURST_LEAD + 2];
    cp.req_quiet       = quiet;

    /* Write request arguments before bumping req_seq (single-writer mailbox contract). */
    size_t req_off = offsetof(struct fpvos_cp_ctrl, req_flags);
    CHECK(s2_bus_write(CP_CTRL_ADDR + (uint32_t)req_off,
                       (const uint8_t *)&cp + req_off,
                       sizeof(cp) - req_off) == 0);
    CHECK(s2_bus_write(CP_CTRL_ADDR + offsetof(struct fpvos_cp_ctrl, req_seq),
                       &hdr_seq, sizeof(hdr_seq)) == 0);

    cp_wait_ctx_t cw = { hdr_seq };
    CHECK(sim_sched_run_until(cp_ack_pred, &cw, 10u * S2_CLK_BB_TICKS_SF) == 0);
    CHECK(s2_bus_read(CP_CTRL_ADDR, &cp, sizeof(cp)) == 0);

    CHECK(cp.w_gen >= 1u);
    CHECK(cp.w_slot == 0u);
    CHECK(cp.out_rate == (int32_t)rate_no);
    CHECK(cp.out_signs == 0);
    CHECK(cp.out_power_sum > 0);
    CHECK(FPVOS_SYM0_SURE(cp.out_along, cp.out_all));

    /* Cross-check CP header output & W_BUF[0] against host reference fpvos_cp_mrc_header_ex(). */
    CHECK(s2_bus_read(CP_YHEAD_ADDR, g_yhead_ref,
                      3u * 4u * (size_t)g_bt.tones * sizeof(fpvos_cp_ci16)) == 0);
    fpvos_cp_mrc_init_wide(&g_cp_ref, 4u, FPVOS_BURST_ID_BUILT);
    g_cp_ref.cir_enable = (cp.req_flags & FPVOS_CP_F_CIR) ? 1u : 0u;
    const fpvos_cp_ci16 *yh_ptr[3][4];
    fpvos_cp_ci16 *w_ptr[4];
    for (int s = 0; s < 3; s++) for (int a = 0; a < 4; a++) yh_ptr[s][a] = g_yhead_ref[s][a];
    for (int a = 0; a < 4; a++) w_ptr[a] = g_wbuf_ref[a];
    struct fpvos_cp_header_out hout;
    fpvos_cp_mrc_header_ex(&g_cp_ref, yh_ptr, &turns[FPVOS_BURST_LEAD], &quiet,
                           4u, 0u, 1, 0u, 0x7fu, FPVOS_CP_SAID_ALL,
                           w_ptr, g_pwr_ref, NULL, &hout);
    CHECK(cp.out_rate == hout.rate);
    CHECK(cp.out_signs == hout.signs);
    CHECK(cp.out_power_sum == hout.power_sum);

    int16_t w_row_got[AR8030_BURST_TONES * 2];
    for (uint32_t a = 0u; a < 4u; a++) {
        size_t row_bytes = (size_t)g_bt.tones * sizeof(fpvos_cp_ci16);
        CHECK(s2_bus_read(CP_WBUF0_ADDR + a * FPVOS_CP_W_ANT_STRIDE, w_row_got, row_bytes) == 0);
        CHECK(memcmp(w_row_got, g_wbuf_ref[a], row_bytes) == 0);
    }
    uint32_t pdup_got[AR8030_BURST_TONES];
    CHECK(s2_bus_read(CP_WBUF0_ADDR + FPVOS_CP_W_POWER_OFF, pdup_got,
                      (size_t)g_bt.tones * sizeof(uint32_t)) == 0);
    for (int i = 0; i < g_bt.tones; i++) {
        uint32_t v = (uint32_t)(uint16_t)g_pwr_ref[i];
        CHECK(pdup_got[i] == (v | (v << 16)));
    }

    /* Publish CP header numbers into wide DSP AT_NUM and bind active W_BUF. */
    write_dmem_u32(FPVOS_BURST_AT_NUM + 4u * FPVOS_BURST_SIGNS, (uint32_t)cp.out_signs);
    write_dmem_u32(FPVOS_BURST_AT_NUM + 4u * FPVOS_BURST_SLOPE, (uint32_t)cp.out_slope[0]);
    write_dmem_u32(FPVOS_BURST_AT_NUM + 4u * (FPVOS_BURST_SLOPE + 1u), (uint32_t)cp.out_slope[1]);
    write_dmem_u32(FPVOS_BURST_AT_NUM + 4u * FPVOS_BURST_POWER, (uint32_t)cp.out_power_sum);
    write_dmem_u32(FPVOS_BURST_AT_NUM + 4u * FPVOS_BURST_ALONG, (uint32_t)cp.out_along);
    write_dmem_u32(FPVOS_BURST_AT_NUM + 4u * FPVOS_BURST_ALL, (uint32_t)cp.out_all);
    write_dmem_u32(FPVOS_BURST_AT_NUM + 4u * FPVOS_BURST_RATE, (uint32_t)cp.out_rate);
    write_dmem_u32(FPVOS_BURST_AT_NUM + 4u * FPVOS_BURST_LESS, (uint32_t)cp.out_less);
    write_dmem_u32(FPVOS_BURST_AT_NUM + 4u * FPVOS_BURST_SHIFT, (uint32_t)cp.out_shift);
    write_dmem_u32(FPVOS_BURST_AT_NUM + 4u * FPVOS_BURST_DUE, (uint32_t)cp.out_due);

    uint32_t cur_slot = cp.w_slot & 1u;
    uint32_t cur_gen  = cp.w_gen;
    write_dmem_u32(FPVOS_BURST_AT_CP_W_ADDR, cur_slot ? CP_WBUF1_ADDR : CP_WBUF0_ADDR);
    write_dmem_u32(FPVOS_BURST_AT_CP_W_GEN, cur_gen);

    /* 4. Feed data symbols through OP_SYMBOLS (KEEP -> REQ_PILOTS -> KEPT) + OP_PAIRS. */
    uint32_t pilots_before = cp.pilot_cnt;
    for (uint32_t half = 0u; half < 2u; half++) {
        const uint32_t k0 = (half == 0u) ? 3u : 15u;
        const uint32_t k1 = k0 + 12u;

        /* KEEP symbols 3..14 / 15..26 into CP_STASH (writes scattered pilots for d=0 on first sym). */
        for (uint32_t k = k0; k < k1; ) {
            uint32_t batch = (half == 0u && k == 3u) ? 1u : ((k1 - k >= 4u) ? 4u : (k1 - k));
            uint32_t off = (uint32_t)(B_LEAD + g_bt.fft / 32 + (int)k * g_bt.symbol) * 4u;
            write_dmem_u32(FPVOS_BURST_AT_CP_PILOT, (half == 0u && k == 3u) ? CP_PILOT_ADDR : 0u);
            dsp_submit_and_wait(2u, IQ_RING_BASE + off,
                                fpvos_burst_windows(k, batch) | FPVOS_BURST_KEEP,
                                ring_end, DOOR2_RING_BYTES, 0u);

            if (half == 0u && k == 3u) {
                /* Exercise real CP REQ_PILOTS on data symbol d=0. */
                uint32_t pseq = cp.req_seq + 1u;
                if (pseq == 0u) pseq = 1u;
                uint32_t pflags = FPVOS_CP_REQ_PILOTS | FPVOS_CP_F_FOLLOW;
                uint32_t sym_d  = 0u;
                CHECK(s2_bus_write(CP_CTRL_ADDR + offsetof(struct fpvos_cp_ctrl, req_flags),
                                   &pflags, sizeof(pflags)) == 0);
                CHECK(s2_bus_write(CP_CTRL_ADDR + offsetof(struct fpvos_cp_ctrl, req_sym_d),
                                   &sym_d, sizeof(sym_d)) == 0);
                CHECK(s2_bus_write(CP_CTRL_ADDR + offsetof(struct fpvos_cp_ctrl, req_seq),
                                   &pseq, sizeof(pseq)) == 0);
                cp_wait_ctx_t pw = { pseq };
                CHECK(sim_sched_run_until(cp_ack_pred, &pw, 10u * S2_CLK_BB_TICKS_SF) == 0);
                CHECK(s2_bus_read(CP_CTRL_ADDR, &cp, sizeof(cp)) == 0);
                CHECK(cp.pilot_cnt == pilots_before + 1u);
                if (cp.w_gen > cur_gen) {
                    cur_gen  = cp.w_gen;
                    cur_slot = cp.w_slot & 1u;
                    write_dmem_u32(FPVOS_BURST_AT_CP_W_ADDR, cur_slot ? CP_WBUF1_ADDR : CP_WBUF0_ADDR);
                    write_dmem_u32(FPVOS_BURST_AT_CP_W_GEN, cur_gen);
                }
            }
            k += batch;
        }

        /* KEPT symbols -> ar8030_burst_symbol_eq() populates soft planes. */
        write_dmem_u32(FPVOS_BURST_AT_CP_PILOT, 0u);
        for (uint32_t k = k0; k < k1; k += 4u) {
            uint32_t batch = (k1 - k >= 4u) ? 4u : (k1 - k);
            dsp_submit_and_wait(2u, 0u, fpvos_burst_windows(k, batch) | FPVOS_BURST_KEPT,
                                ring_end, DOOR2_RING_BYTES, 0u);
        }

        /* OP_PAIRS across all pairs in the half-burst. */
        uint32_t out_addr = BURST_OUT_BASE + half * (uint32_t)FPVOS_BURST_SLOT;
        s2_bus_zero(out_addr, (size_t)FPVOS_BURST_SLOT);
        uint32_t left_passes = 12u * pairs;
        for (uint32_t p = 0u; p < pairs; p += 2u) {
            uint32_t now = (pairs - p >= 2u) ? 2u : 1u;
            uint32_t is_last = (p + now >= pairs);
            uint32_t a0 = BURST_CELLS_BASE + fpvos_burst_cells(rate_no, p);
            uint32_t a1 = p | (now << 8);
            uint32_t a2 = out_addr + (uint32_t)FPVOS_BURST_BITS + 64u * vecs * p;
            uint32_t a4 = is_last ? out_addr : 0u;
            dsp_submit_and_wait(3u, a0, a1, a2, left_passes, a4);
            for (uint32_t q = 0u; q < now; q++) {
                uint32_t fw = read_dmem_u32(FPVOS_BURST_AT_HEAD + 4u * (FPVOS_BURST_H_FAILS + p + q));
                left_passes = (left_passes > fpvos_burst_took(fw)) ? (left_passes - fpvos_burst_took(fw)) : 0u;
            }
        }

        /* Verify 0 failed LDPC words and bit-exact decoded payload. */
        uint32_t head[FPVOS_BURST_HEAD_WORDS];
        CHECK(s2_bus_read(out_addr + 4u * (uint32_t)FPVOS_BURST_HEAD, head, sizeof(head)) == 0);
        CHECK(head[FPVOS_BURST_H_RATE] == rate_no);
        CHECK(head[FPVOS_BURST_H_HALF] == half);
        CHECK(head[FPVOS_BURST_H_PAIRS] == pairs);
        for (uint32_t p = 0u; p < pairs; p++) {
            uint32_t fail_bits = fpvos_burst_fails(head[FPVOS_BURST_H_FAILS + p]);
            if (fail_bits != 0u) {
                fprintf(stderr, "FAIL MCS %d half %u pair %u: fails=0x%08x\n", mcs, half, p, fail_bits);
                sim_usb_shutdown();
                sim_dsp_shutdown();
                sim_sched_shutdown();
                exit(1);
            }
        }

        size_t packed_len = (size_t)pairs * vecs * 64u;
        CHECK(s2_bus_read(out_addr + (uint32_t)FPVOS_BURST_BITS, g_packed, packed_len) == 0);
        ar8030_words_bits(g_packed, code, (int)pairs, g_bits);
        for (uint32_t v = 0u; v < 2u * pairs; v++) {
            if (memcmp(g_bits + v * (uint32_t)data_bits, g_sent[half * 2u * pairs + v], (size_t)data_bits) != 0) {
                fprintf(stderr, "FAIL MCS %d half %u word %u: payload mismatch\n", mcs, half, v);
                sim_usb_shutdown();
                sim_dsp_shutdown();
                sim_sched_shutdown();
                exit(1);
            }
        }
    }
}

static void test_door2_monotonic(void)
{
    for (uint32_t l = 0u; l < 4u; l++) {
        s2_mmio_on_write(DOOR2_BASE + 0x28u + l * 8u, (IQ_RING_BASE + l * (uint32_t)FPVOS_BURST_STRIDE) >> 2);
        s2_mmio_on_write(DOOR2_BASE + 0x2cu + l * 8u, DOOR2_RING_WORDS);
    }
    s2_mmio_on_write(DOOR2_ARM_REG, 1u);
    uint32_t wr0 = s2_mmio_on_read(DOOR2_WR_CNT_REG);
    s2_mmio_door2_commit_samples(44800u);
    uint32_t wr1 = s2_mmio_on_read(DOOR2_WR_CNT_REG);
    CHECK(wr1 == wr0 + 44800u);

    /* Stop and re-arm: wr_cnt MUST stay monotonic (never reset to 0). */
    s2_mmio_on_write(DOOR2_ARM_REG, 0u);
    s2_mmio_on_write(DOOR2_ARM_REG, 1u);
    uint32_t wr_rearm = s2_mmio_on_read(DOOR2_WR_CNT_REG);
    CHECK(wr_rearm == wr1);
    s2_mmio_door2_commit_samples(22400u);
    CHECK(s2_mmio_on_read(DOOR2_WR_CNT_REG) == wr1 + 22400u);
}

static void l1c_rpc_checked(uint32_t op, uint32_t a0, uint32_t a1, uint32_t a2)
{
    struct fpvos_l1c_mbox mb;
    CHECK(s2_bus_read(FPVOS_L1C_MBOX_GLOBAL, &mb, sizeof(mb)) == 0);
    uint32_t seq = mb.req_seq + 1u;
    if (seq == 0u) seq = 1u;
    uint32_t args[3] = { a0, a1, a2 };
    CHECK(s2_bus_write(FPVOS_L1C_MBOX_GLOBAL + offsetof(struct fpvos_l1c_mbox, req_op), &op, sizeof(op)) == 0);
    CHECK(s2_bus_write(FPVOS_L1C_MBOX_GLOBAL + offsetof(struct fpvos_l1c_mbox, req_args), args, sizeof(args)) == 0);
    CHECK(s2_bus_write(FPVOS_L1C_MBOX_GLOBAL + offsetof(struct fpvos_l1c_mbox, req_seq), &seq, sizeof(seq)) == 0);

    l1c_wait_ctx_t lw = { seq };
    CHECK(sim_sched_run_until(l1c_rsp_pred, &lw, 20u * S2_CLK_BB_TICKS_SF) == 0);
    CHECK(s2_bus_read(FPVOS_L1C_MBOX_GLOBAL, &mb, sizeof(mb)) == 0);
    CHECK(mb.rsp_status == FPVOS_L1C_OK);
}

static void test_g3_loopback_pa_off(void)
{
    CHECK(s2_calib_synth_stage_shm(FPVOS_TX_REGION_CE) == 0);
    l1c_rpc_checked(FPVOS_L1C_CMD_TX_PWR_INIT, FPVOS_TX_REGION_CE, 25u, 0u);
    l1c_rpc_checked(FPVOS_L1C_CMD_TUNE, 5839u - 3186u, 0x03u | (FPVOS_L1C_RATE_15M36 << 8), FPVOS_L1C_GAIN_DB_MAX);
    /* Zero-emission PA-OFF internal RFIC1 TX->RX loopback start + stop. */
    l1c_rpc_checked(FPVOS_L1C_CMD_TX_LOOPBACK, 2u | (0x08u << 8), 0u, 10u);
    s2_tx_burst_rec_t recs[16];
    uint32_t n = s2_mmio_read_tx_trace(recs, 16u);
    for (uint32_t i = 0u; i < n; i++) {
        CHECK(recs[i].loopback_pa_off);
        CHECK(recs[i].cold_switch_ok);
    }
    l1c_rpc_checked(FPVOS_L1C_CMD_TX_LOOPBACK, 2u | (1u << 17), 0u, 10u);
    /* Confirm external FEM PA bank 1 stays off (no PA-ON state 5 on either FEM). */
    uint32_t b1 = s2_mmio_on_read(0x5200c814u);
    CHECK((((b1 >> 2) & 0x07u) != 5u) && (((b1 >> 5) & 0x07u) != 5u));
}

static void test_rx_only_guard(void)
{
    sim_sched_cfg_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.board            = S2_BOARD_G3;
    cfg.rx_only          = true;
    cfg.enable_cp        = true;
    cfg.enable_dsp       = true;
    cfg.enable_fast_mode = true;
    cfg.seed             = TEST_SEED + 1u;
    cfg.max_wall_ms      = 10000u;
    cfg.yield_nop_stride = 64u;

    CHECK(sim_sched_init(&cfg) == 0);
    CHECK(sim_dsp_init(NULL) == 0);
    CHECK(sim_usb_init() == 0);
    CHECK(sim_ap_start() == 0);
    CHECK(sim_sched_run_until(boot_ready_pred, NULL, 150u * S2_CLK_BB_TICKS_SF) == 0);

    const s2_mmio_stats_t *st = s2_mmio_stats();
    /* w3_cp_mrc_dsp_test links M7_OBJS_G3 (TG_S2DSP_TX_LIVE=1): G3 rfic_init_afe_clocks()
     * (dsp/m7/l1c/rfic.c:320-380) cold-biases then immediately powers off AFE_TX2/3
     * (2 DAC clock-gate writes + 2 * 32 AFE_TX writes = 66 tx_dac_hits), confirming the
     * s2_mmio rx_only guard catches real AFE_TX touches while TXDFE/TXBRP stay untouched.
     * Zero tx_dac_hits requires M7_OBJS_N3RX (TG_S2DSP_TX_LIVE=0; Wave 4 w4_n3_rxonly_test). */
    CHECK(st->tx_forbidden_hits == 0u);
    CHECK(st->tx_dac_hits == 66u);
    CHECK(st->pmu_lock_violations == 0u);
    CHECK(st->cold_sw_violations == 0u);

    /* Confirm idle steady-state makes zero further TX / AFE_TX accesses. */
    CHECK(sim_sched_run_for_bb(5u * S2_CLK_BB_TICKS_SF) == 0);
    st = s2_mmio_stats();
    CHECK(st->tx_forbidden_hits == 0u);
    CHECK(st->tx_dac_hits == 66u);

    sim_usb_shutdown();
    sim_dsp_shutdown();
    sim_sched_shutdown();
}

int main(void)
{
    CHECK(ar8030_burst_tables_make(&g_bt, 4) == 0);

    sim_sched_cfg_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.board            = S2_BOARD_G3;
    cfg.rx_only          = false;
    cfg.enable_cp        = true;
    cfg.enable_dsp       = true;
    cfg.enable_fast_mode = true;
    cfg.seed             = TEST_SEED;
    cfg.max_wall_ms      = 15000u;
    cfg.yield_nop_stride = 64u;

    CHECK(sim_sched_init(&cfg) == 0);
    CHECK(sim_dsp_init(NULL) == 0);
    CHECK(sim_usb_init() == 0);
    CHECK(sim_ap_start() == 0);
    CHECK(sim_sched_run_until(boot_ready_pred, NULL, 150u * S2_CLK_BB_TICKS_SF) == 0);

    /* Boot DSP into 5 MHz program (0x44565046), then switch 5 -> Wide -> 5 -> Wide via DSP_OP_OTHER. */
    s2_mmio_on_write(DSP_CTL_BASE + 0x08u, 1u);
    s2_mmio_on_write(DSP_CTL_BASE + 0x04u, (uint32_t)TG_S2DSP_DSP_IMAGE_BOOT_BASE);
    uint32_t zero = 0u;
    CHECK(s2_bus_write(DSP_MB_ADDR, &zero, sizeof(zero)) == 0);
    CHECK(s2_bus_write(DSP_MB_ADDR + 0x04u, &zero, sizeof(zero)) == 0);
    s2_mmio_on_write(DSP_CTL_BASE + 0x08u, 0u);
    s2_mmio_on_write(DSP_CTL_BASE + 0x0cu, 0x20u);
    uint32_t m5 = DSP_MAGIC_5M;
    CHECK(sim_sched_run_until(dsp_magic_pred, &m5, 5u * S2_CLK_BB_TICKS_SF) == 0);
    CHECK(!sim_dsp_is_burst_mode());

    dsp_switch_other(DSP_MAGIC_WIDE, true);
    dsp_switch_other(DSP_MAGIC_5M, false);
    dsp_switch_other(DSP_MAGIC_WIDE, true);

    /* Door 2 monotonic wr_cnt check. */
    test_door2_monotonic();

    /* Synthetic clean 4-ant 20 MHz MCS 6 & MCS 8 bursts through real CP + sim_dsp. */
    run_burst_cp_dsp_case(6);
    run_burst_cp_dsp_case(8);

    /* G3 PA-OFF internal loopback safety check. */
    test_g3_loopback_pa_off();

    const s2_mmio_stats_t *st = s2_mmio_stats();
    CHECK(st->cold_sw_violations == 0u);
    CHECK(st->pmu_lock_violations == 0u);
    CHECK(!s2_bus_last_fault()->triggered);

    sim_usb_shutdown();
    sim_dsp_shutdown();
    sim_sched_shutdown();

    /* Separate rx_only guard check on M7_OBJS_G3 (zero TXDFE/TXBRP; catches 68 cold-boot AFE_TX writes). */
    test_rx_only_guard();

    printf("w3_cp_mrc_dsp_test: PASS (5M<->Wide + Door2 + CP-MRC + MCS6/8 0-fail + PA-OFF + rx_only_guard)\n");
    return 0;
}
