/* SPDX-License-Identifier: MIT */
/*
 * w4_hop_width_fade_test.c — Wave 4 dynamic link stress test for Goggles 3 (zv902)
 * and Goggles N3 (zv300).
 *
 * Covers:
 *   1. Dynamic width switch (5 -> 20 -> 40 -> 5 MHz) via sim_air_request_width()
 *      + width-change announcement detection (fpvos_wide_says())
 *   2. Channel hop countdown (CH 15 -> CH 25, 5839 -> 5805 MHz) via sim_air_request_hop()
 *      + hop message decoding (fpvos_hop_read()) + L1C retune
 *   3. Multipath Rician/Rayleigh fading (100 ns delay spread @ 20 m/s, ~389.5 Hz Doppler)
 *      through sim_chan_push_dl_samples() + 4-ant CP-MRC scattered-pilot tracking
 *   4. +12 dB co-channel spatial interferer (interferer_on=true, interferer_sir_db=-12.0):
 *      asserts real CP 4x4 MMSE-IRC recovers 0 failed LDPC words where pure MRC fails!
 *   5. Vibration CFO sway (linear intra-burst drift) tracked via fpvos_sway_*
 *   6. PA thermal throttle (80 C), hard PA-off cutoff (85 C), and recovery (< 80 C)
 *      via s2_mmio_set_temps() through real AP SARADC -> TMP1 -> L1C thermal monitor
 *   7. Forced 1 s air-unit silence (sim_air_set_powered(false)) -> link drop -> relink recovery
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
#include "sim_air.h"
#include "sim_ap.h"
#include "sim_channel.h"
#include "sim_cp.h"
#include "sim_dsp.h"
#include "sim_l1c.h"
#include "sim_sched.h"
#include "sim_usb.h"

#include "ar8030_burst.h"
#include "ar8030_rx_wide.h"
#include "ar8030_tx.h"
#include "fpvos_burst.h"
#include "fpvos_combine.h"
#include "fpvos_cp_mrc.h"
#include "fpvos_hop.h"
#include "fpvos_l1c_lite.h"
#include "fpvos_tx_pwr.h"
#include "fpvos_tx_sched.h"
#include "fpvos_wide.h"
#include "open8030_dev.h"
#include "s2_loader.h"
#include "tg_fpvos_contract.h"

#if defined(FPVOS_SIM_BOARD_N3) && (FPVOS_SIM_BOARD_N3 != 0)
#define TEST_BOARD      S2_BOARD_N3
#define TEST_BOARD_NAME "N3(zv300)"
#define TEST_IS_N3      1
#else
#define TEST_BOARD      S2_BOARD_G3
#define TEST_BOARD_NAME "G3(zv902)"
#define TEST_IS_N3      0
#endif

#define PI_D               3.14159265358979323846
#define TEST_SEED          0x5734484f50464144ull
#define CH15_FREQ_MHZ      5839u
#define CH25_FREQ_MHZ      5805u
#define CH15_FREQ_KHZ      5839000u

#define DSP_CTL_BASE       ((uint32_t)TG_S2DSP_DSP_CTL_BASE)
#define DSP_DMEM_BASE      ((uint32_t)TG_S2DSP_DSP_DMEM_AXI)
#define DSP_MB_ADDR        (DSP_DMEM_BASE + 0x100u)
#define DSP_MAGIC_5M       ((uint32_t)TG_S2DSP_DSP_MAGIC)
#define DSP_MAGIC_WIDE     (DSP_MAGIC_5M ^ (uint32_t)FPVOS_BURST_MAGIC)
#define DSP_OP_OTHER       9u

#define DOOR2_BASE         ((uint32_t)TG_S2DSP_RXDFE_DOOR2_BASE)
#define DOOR2_ARM_REG      (DOOR2_BASE + 0xd0u)
#define DOOR2_RING_WORDS   ((uint32_t)TG_S2DSP_RXDFE_DOOR2_RING_WORDS_LONG)
#define DOOR2_RING_BYTES   (DOOR2_RING_WORDS * 4u)
#define IQ_RING_BASE       ((uint32_t)TG_S2DSP_IQ_RING_BASE)

#define BURST_CELLS_BASE   ((uint32_t)TG_S2DSP_DSP_BURST_CELLS_BASE)
#define BURST_OUT_BASE     ((uint32_t)TG_S2DSP_DSP_BURST_OUT_BASE)

#define CP_CTRL_ADDR       ((uint32_t)TG_S2DSP_CP_CTRL_GLOBAL)
#define CP_YHEAD_ADDR      ((uint32_t)TG_S2DSP_CP_MRC_YHEAD_BASE)
#define CP_PILOT_ADDR      ((uint32_t)TG_S2DSP_CP_MRC_PILOT_BASE)
#define CP_SAID_ADDR       ((uint32_t)TG_S2DSP_CP_MRC_SAID_BASE)
#define CP_WBUF0_ADDR      ((uint32_t)TG_S2DSP_CP_MRC_WBUF0_BASE)
#define CP_WBUF1_ADDR      ((uint32_t)TG_S2DSP_CP_MRC_WBUF1_BASE)

#define UL_TX_SAMPLES      20480u
#define UL_LAT_TOTAL       ((uint32_t)TG_S2DSP_RFC_START_LATENCY_TICKS)

enum {
    LDPC_N   = AR8030_LDPC_N,
    LDPC_Z   = AR8030_LDPC_Z,
    B_LEAD   = 2048,
    B_LEN    = B_LEAD + 27 * 2176 + 512,
    B_WORDS  = AR8030_BURST_WORDS,
    B_PACKED = FPVOS_BURST_PAIRS * 7 * 64,
};

static const uint8_t k_air_addr[4] = { 0x11u, 0x22u, 0x33u, 0x0au };

static ar8030_burst_tables g_bt;
static ar8030_cf           g_air_cf[B_LEN];
static ar8030_ci16         g_air_ci16[B_LEN];
static ar8030_ci16         g_ant_iq[4][B_LEN];
static uint8_t             g_sent[2 * B_WORDS][LDPC_N];
static uint8_t             g_tx_iq_bytes[UL_TX_SAMPLES * 4u];
static uint32_t            g_last_tx_trace_cnt;
static uint32_t            g_prng = 1u;

static void shutdown_all(void)
{
    s2_mmio_set_seq0_cb(NULL, NULL);
    sim_sched_set_air_cb(NULL, NULL);
    sim_usb_shutdown();
    sim_dsp_shutdown();
    sim_sched_shutdown();
}

#define CHECK(cond) do { \
    if (!(cond)) { \
        fprintf(stderr, "FAIL [%s] %s:%d: %s\n", TEST_BOARD_NAME, __FILE__, __LINE__, #cond); \
        sim_sched_dump_state(); \
        shutdown_all(); \
        exit(1); \
    } \
} while (0)

static uint32_t prng_next(void)
{
    g_prng ^= g_prng << 13;
    g_prng ^= g_prng >> 17;
    g_prng ^= g_prng << 5;
    return g_prng;
}

static uint8_t air_xor_id(void)
{
    return (uint8_t)(k_air_addr[0] ^ k_air_addr[1] ^ k_air_addr[2] ^ k_air_addr[3]);
}

static int rate_of_mcs(int mcs)
{
    for (int r = 0; r < AR8030_RATES_WIDE; r++) {
        if (ar8030_rates_wide[r] == mcs) return r + 1;
    }
    return -1;
}

static void ldpc_encode_word(ar8030_ldpc_rate rate, uint8_t *word)
{
    const int checks = ar8030_ldpc_checks(rate);
    const int rows   = checks / LDPC_Z;
    const int k      = LDPC_N - checks;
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

static uint32_t build_20m_mcs6_burst(uint32_t seed, double loud)
{
    static ar8030_cf bins[2048];
    static float     point[24][AR8030_BURST_TONES][2];
    static uint8_t   is_data[24][AR8030_BURST_TONES];

    const int n       = g_bt.tones;
    const int fft     = g_bt.fft;
    const int cp      = fft / 16;
    const int rate_no = rate_of_mcs(6);
    const int pairs   = (int)fpvos_burst_pairs((uint32_t)rate_no, (uint32_t)g_bt.m);
    const int r       = rate_no - 1;
    const ar8030_ldpc_rate code = AR8030_LDPC_R12;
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
                const int at    = ar8030_burst_cell(&g_bt, rate_no, w % pairs, 0, i);
                const int bit   = (i / LDPC_Z) * LDPC_Z + (i % LDPC_Z + turn[i / LDPC_Z]) % LDPC_Z;
                const int plane = at / (12 * n);
                const int d     = half * 12 + (at / n + (w < pairs ? 0 : 6)) % 12;
                const int tone  = at % n;
                const int a     = plane % 2;
                const int up    = word[bit] ^ (bit >= data);
                is_data[d][tone] = 1u;
                if (plane < 2) {
                    point[d][tone][a] *= (up ^ g_bt.turned[d][tone] ^ (a == 0 && d % 2 == 0)) ? 1.0f : -1.0f;
                } else {
                    point[d][tone][a] *= (up ? 3.0f : 1.0f) / sqrtf(10.0f);
                }
            }
        }
    }

    memset(g_air_cf, 0, sizeof(g_air_cf));
    for (int s = 0; s < 27; s++) {
        memset(bins, 0, sizeof(bins));
        for (int i = 0; i < n; i++) {
            ar8030_cf *to = &bins[i < n / 2 ? fft - n / 2 + i : i - n / 2 + 1];
            if (s == 0) {
                *to = (ar8030_cf){ (float)g_bt.sym0[0][i] * 1.25f, (float)g_bt.sym0[0][i] * 0.83f };
            } else if (s < 3) {
                to->re = (prng_next() >> 31) ? 1.0f : -1.0f;
            } else {
                *to = (ar8030_cf){ point[s - 3][i][0], is_data[s - 3][i] ? point[s - 3][i][1] : 0.0f };
            }
        }
        if (s >= 3) {
            for (int j = 0; j < 24 * g_bt.m; j++) {
                const int i = g_bt.pilots[s - 3][j];
                bins[i < n / 2 ? fft - n / 2 + i : i - n / 2 + 1] = (ar8030_cf){ g_bt.signs[s - 3][j], 0.0f };
            }
        }
        for (int mk = 0; mk < g_bt.marks; mk++) {
            const int i = g_bt.mark[mk].at % n;
            if (s == 1 + g_bt.mark[mk].at / n) {
                bins[i < n / 2 ? fft - n / 2 + i : i - n / 2 + 1].re = ((g_bt.mark[mk].positive >> r) & 1) ? 1.0f : -1.0f;
            }
        }
        if (s == 1 || s == 2) {
            for (int k = 0; k < fft; k++) {
                bins[k] = (ar8030_cf){ bins[k].re * 0.8327f, bins[k].re * 0.5537f };
            }
        }
        ar8030_ifft(bins, fft);
        for (int i = 0; i < g_bt.symbol; i++) {
            g_air_cf[B_LEAD + s * g_bt.symbol + i] = bins[(i + fft - cp) % fft];
        }
    }

    double pwr = 0.0;
    for (int i = B_LEAD; i < B_LEAD + 27 * g_bt.symbol; i++) {
        pwr += (double)g_air_cf[i].re * g_air_cf[i].re + (double)g_air_cf[i].im * g_air_cf[i].im;
    }
    const double scale = loud / sqrt(pwr / (27.0 * g_bt.symbol));
    for (int i = 0; i < B_LEN; i++) {
        double re = (double)g_air_cf[i].re * scale;
        double im = (double)g_air_cf[i].im * scale;
        g_air_ci16[i].i = (int16_t)lround(re > 2047.0 ? 2047.0 : re < -2048.0 ? -2048.0 : re);
        g_air_ci16[i].q = (int16_t)lround(im > 2047.0 ? 2047.0 : im < -2048.0 ? -2048.0 : im);
    }
    return (uint32_t)B_LEN;
}

static bool boot_ready_pred(void *ctx)
{
    (void)ctx;
    struct fpvos_l1c_mbox l1c;
    struct fpvos_cp_ctrl  cp;
    struct fpvos_l1c_temp tp;

    if (s2_bus_read(FPVOS_L1C_MBOX_GLOBAL, &l1c, sizeof(l1c)) != 0) return false;
    if (s2_bus_read(CP_CTRL_ADDR, &cp, sizeof(cp)) != 0) return false;
    if (s2_bus_read(FPVOS_L1C_TEMP_GLOBAL, &tp, sizeof(tp)) != 0) return false;

    return l1c.magic == FPVOS_L1C_MAGIC &&
           l1c.afe_locked == 1u &&
           cp.magic == FPVOS_CP_MRC_MAGIC &&
           cp.ready == 1u &&
           tp.magic == FPVOS_L1C_TEMP_MAGIC &&
           tp.pa0_seq != 0u && tp.pa1_seq != 0u && tp.die_seq != 0u &&
           sim_usb_is_enumerated();
}

static bool dsp_idle_pred(void *ctx)
{
    (void)ctx;
    uint32_t op = 1u;
    if (s2_bus_read(DSP_MB_ADDR + 0x04u, &op, sizeof(op)) != 0) return false;
    return op == 0u;
}

static bool dsp_magic_pred(void *ctx)
{
    uint32_t want = *(const uint32_t *)ctx;
    uint32_t mag = 0u, op = 1u;
    if (s2_bus_read(DSP_MB_ADDR, &mag, sizeof(mag)) != 0) return false;
    if (s2_bus_read(DSP_MB_ADDR + 0x04u, &op, sizeof(op)) != 0) return false;
    return mag == want && op == 0u;
}

typedef struct cp_wait_ctx {
    uint32_t seq;
} cp_wait_ctx_t;

static bool cp_ack_pred(void *ctx)
{
    const cp_wait_ctx_t *w = (const cp_wait_ctx_t *)ctx;
    uint32_t ack = 0u;
    if (s2_bus_read(CP_CTRL_ADDR + offsetof(struct fpvos_cp_ctrl, ack_seq), &ack, sizeof(ack)) != 0) {
        return false;
    }
    return ack == w->seq;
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

static void dsp_submit_and_wait(uint32_t op, uint32_t a0, uint32_t a1,
                                uint32_t a2, uint32_t a3, uint32_t a4)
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

static void air_sched_tick(uint64_t now_bb64, void *ctx)
{
    (void)ctx;
    sim_air_step(now_bb64);
}

static void seq0_tx_forward(const uint32_t *seq_ram, uint32_t n_ram,
                            const uint32_t *spi_fifo, uint32_t n_spi, void *ctx)
{
    (void)seq_ram; (void)n_ram; (void)spi_fifo; (void)n_spi; (void)ctx;
    s2_tx_burst_rec_t recs[64];
    uint32_t n = s2_mmio_read_tx_trace(recs, 64u);
    uint32_t total = s2_mmio_stats()->tx_bursts;
    if (total > g_last_tx_trace_cnt && n > 0u) {
        const s2_tx_burst_rec_t *latest = &recs[n - 1u];
        sim_air_on_goggle_tx(latest, g_tx_iq_bytes, UL_TX_SAMPLES);
        g_last_tx_trace_cnt = total;
    }
}

static void arm_door2_clean(void)
{
    s2_mmio_on_write(DOOR2_BASE + 0x24u, fpvos_l1c_door2_ctl(0x0fu, FPVOS_L1C_DOOR2_BURST_20M));
    for (uint32_t l = 0u; l < 4u; l++) {
        uint32_t base = IQ_RING_BASE + l * (uint32_t)FPVOS_BURST_STRIDE;
        s2_bus_zero(base, DOOR2_RING_BYTES);
        s2_mmio_on_write(DOOR2_BASE + 0x28u + l * 8u, base >> 2);
        s2_mmio_on_write(DOOR2_BASE + 0x2cu + l * 8u, DOOR2_RING_WORDS);
    }
    s2_mmio_on_write(DOOR2_ARM_REG, 0u);
    s2_mmio_on_write(DOOR2_ARM_REG, 1u);
}

/* Run the 4-ant Door 2 rings through real CP (IRC on/off) + wide DSP for 20 MHz MCS 6. */
static int run_cp_dsp_from_door2(bool use_irc, int32_t cfo_step, int32_t sway_step_per_sym,
                                 int *out_irc_active)
{
    const uint32_t rate_no  = (uint32_t)rate_of_mcs(6);
    const uint32_t pairs    = fpvos_burst_pairs(rate_no, 4u);
    const uint32_t vecs     = FPVOS_BURST_VECS(rate_no);
    const uint32_t ring_end = IQ_RING_BASE + DOOR2_RING_BYTES;

    sim_dsp_set_wide_m(4);
    sim_dsp_set_air_id(air_xor_id());

    int32_t unity_w[4][2] = { { 8192, 0 }, { 8192, 0 }, { 8192, 0 }, { 8192, 0 } };
    uint32_t turns[FPVOS_BURST_TURN_WORDS4];
    memset(turns, 0, sizeof(turns));
    uint32_t times = fpvos_burst_times(200u * 200u);
    fpvos_burst_turns_n(cfo_step, unity_w, 4u, (uint32_t)g_bt.symbol, times, turns);
    CHECK(s2_bus_write(DSP_DMEM_BASE + FPVOS_BURST_AT_TURNS, turns, sizeof(turns)) == 0);

    ar8030_ci16 dc_zero[4];
    memset(dc_zero, 0, sizeof(dc_zero));
    CHECK(s2_bus_write(DSP_DMEM_BASE + FPVOS_BURST_AT_DC, dc_zero, sizeof(dc_zero)) == 0);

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

    uint32_t num_zero[FPVOS_BURST_NUM_WORDS];
    memset(num_zero, 0, sizeof(num_zero));
    CHECK(s2_bus_write(DSP_DMEM_BASE + FPVOS_BURST_AT_NUM, num_zero, sizeof(num_zero)) == 0);

    /* Measure quiet gap interference-plus-noise covariance R_nn. */
    dsp_submit_and_wait(1u, IQ_RING_BASE + 256u * 4u, 0u, ring_end, DOOR2_RING_BYTES, 0u);
    int32_t cov4[29];
    CHECK(s2_bus_read(DSP_DMEM_BASE + FPVOS_BURST_AT_COV4, cov4, sizeof(cov4)) == 0);
    fpvos_comb_cov quiet;
    memset(&quiet, 0, sizeof(quiet));
    fpvos_comb_read_n(cov4, 4u, &quiet);

    uint32_t sym0_off = (uint32_t)(B_LEAD + g_bt.fft / 32) * 4u;
    dsp_submit_and_wait(2u, IQ_RING_BASE + sym0_off, fpvos_burst_windows(0u, 3u),
                        ring_end, DOOR2_RING_BYTES, 0u);

    struct fpvos_cp_ctrl cp;
    CHECK(s2_bus_read(CP_CTRL_ADDR, &cp, sizeof(cp)) == 0);
    uint32_t rst_seq = cp.req_seq + 1u;
    if (rst_seq == 0u) rst_seq = 1u;
    uint32_t rst_flags = FPVOS_CP_REQ_RESET;
    CHECK(s2_bus_write(CP_CTRL_ADDR + offsetof(struct fpvos_cp_ctrl, req_flags),
                       &rst_flags, sizeof(rst_flags)) == 0);
    CHECK(s2_bus_write(CP_CTRL_ADDR + offsetof(struct fpvos_cp_ctrl, req_seq),
                       &rst_seq, sizeof(rst_seq)) == 0);
    cp_wait_ctx_t rw = { rst_seq };
    CHECK(sim_sched_run_until(cp_ack_pred, &rw, 5u * S2_CLK_BB_TICKS_SF) == 0);
    CHECK(s2_bus_read(CP_CTRL_ADDR, &cp, sizeof(cp)) == 0);

    uint32_t hdr_seq = cp.req_seq + 1u;
    if (hdr_seq == 0u) hdr_seq = 1u;
    cp.req_flags         = FPVOS_CP_REQ_HEADER | FPVOS_CP_F_FOLLOW | (use_irc ? FPVOS_CP_F_IRC : 0u);
    cp.req_m             = 4u;
    cp.req_ants          = 4u;
    cp.req_sym_d         = 0u;
    cp.req_signs_hint    = 0u;
    cp.req_clip_mask     = 0u;
    cp.req_air_id        = air_xor_id();
    cp.req_y_head_addr   = CP_YHEAD_ADDR;
    cp.req_pilot_addr    = CP_PILOT_ADDR;
    cp.req_w_buf_addr[0] = CP_WBUF0_ADDR;
    cp.req_w_buf_addr[1] = CP_WBUF1_ADDR;
    cp.req_said_addr     = CP_SAID_ADDR;
    cp.req_rates_mask    = 0x7fu;
    cp.req_lead[0]       = turns[FPVOS_BURST_LEAD + 0];
    cp.req_lead[1]       = turns[FPVOS_BURST_LEAD + 1];
    cp.req_lead[2]       = turns[FPVOS_BURST_LEAD + 2];
    cp.req_quiet         = quiet;

    size_t req_off = offsetof(struct fpvos_cp_ctrl, req_flags);
    CHECK(s2_bus_write(CP_CTRL_ADDR + (uint32_t)req_off,
                       (const uint8_t *)&cp + req_off, sizeof(cp) - req_off) == 0);
    CHECK(s2_bus_write(CP_CTRL_ADDR + offsetof(struct fpvos_cp_ctrl, req_seq),
                       &hdr_seq, sizeof(hdr_seq)) == 0);
    cp_wait_ctx_t cw = { hdr_seq };
    CHECK(sim_sched_run_until(cp_ack_pred, &cw, 10u * S2_CLK_BB_TICKS_SF) == 0);
    CHECK(s2_bus_read(CP_CTRL_ADDR, &cp, sizeof(cp)) == 0);
    if (out_irc_active) *out_irc_active = cp.out_irc_active;

    if (cp.out_rate != (int32_t)rate_no) {
        return (int)(4u * pairs); /* header misread under unmitigated interference */
    }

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

    fpvos_sway sw;
    fpvos_sway_begin(&sw, cfo_step);
    sw.step[0] = cfo_step;

    int failed_words = 0;
    for (uint32_t half = 0u; half < 2u; half++) {
        const uint32_t k0 = (half == 0u) ? 3u : 15u;
        const uint32_t k1 = k0 + 12u;
        for (uint32_t k = k0; k < k1; k += 1u) {
            uint32_t batch = 1u;
            if (sway_step_per_sym) {
                int32_t cur_step = cfo_step + (int32_t)k * sway_step_per_sym;
                fpvos_burst_turns_n(cur_step, unity_w, 4u, (uint32_t)g_bt.symbol, times, turns);
                CHECK(s2_bus_write(DSP_DMEM_BASE + FPVOS_BURST_AT_TURNS, turns, sizeof(turns)) == 0);
                sw.step[k] = cur_step;
            }
            uint32_t off = (uint32_t)(B_LEAD + g_bt.fft / 32 + (int)k * g_bt.symbol) * 4u;
            write_dmem_u32(FPVOS_BURST_AT_CP_PILOT, CP_PILOT_ADDR);
            dsp_submit_and_wait(2u, IQ_RING_BASE + off,
                                fpvos_burst_windows(k, batch) | FPVOS_BURST_KEEP,
                                ring_end, DOOR2_RING_BYTES, 0u);

            {
                uint32_t pseq = cp.req_seq + 1u;
                if (pseq == 0u) pseq = 1u;
                uint32_t pflags = FPVOS_CP_REQ_PILOTS | FPVOS_CP_F_FOLLOW;
                uint32_t sym_d  = k - 3u;
                CHECK(s2_bus_write(CP_CTRL_ADDR + offsetof(struct fpvos_cp_ctrl, req_flags),
                                   &pflags, sizeof(pflags)) == 0);
                CHECK(s2_bus_write(CP_CTRL_ADDR + offsetof(struct fpvos_cp_ctrl, req_sym_d),
                                   &sym_d, sizeof(sym_d)) == 0);
                CHECK(s2_bus_write(CP_CTRL_ADDR + offsetof(struct fpvos_cp_ctrl, req_seq),
                                   &pseq, sizeof(pseq)) == 0);
                cp_wait_ctx_t pw = { pseq };
                CHECK(sim_sched_run_until(cp_ack_pred, &pw, 10u * S2_CLK_BB_TICKS_SF) == 0);
                CHECK(s2_bus_read(CP_CTRL_ADDR, &cp, sizeof(cp)) == 0);
                if (cp.w_gen > cur_gen) {
                    cur_gen  = cp.w_gen;
                    cur_slot = cp.w_slot & 1u;
                    write_dmem_u32(FPVOS_BURST_AT_CP_W_ADDR, cur_slot ? CP_WBUF1_ADDR : CP_WBUF0_ADDR);
                    write_dmem_u32(FPVOS_BURST_AT_CP_W_GEN, cur_gen);
                }
            }
        }
        write_dmem_u32(FPVOS_BURST_AT_CP_PILOT, 0u);
        for (uint32_t k = k0; k < k1; k += 4u) {
            uint32_t batch = (k1 - k >= 4u) ? 4u : (k1 - k);
            dsp_submit_and_wait(2u, 0u, fpvos_burst_windows(k, batch) | FPVOS_BURST_KEPT,
                                ring_end, DOOR2_RING_BYTES, 0u);
        }

        uint32_t out_addr = BURST_OUT_BASE + half * (uint32_t)FPVOS_BURST_SLOT;
        s2_bus_zero(out_addr, (size_t)FPVOS_BURST_SLOT);
        uint32_t left_passes = 12u * pairs;
        for (uint32_t p = 0u; p < pairs; p += 2u) {
            uint32_t now = (pairs - p >= 2u) ? 2u : 1u;
            uint32_t is_last = (p + now >= pairs);
            dsp_submit_and_wait(3u,
                                BURST_CELLS_BASE + fpvos_burst_cells(rate_no, p),
                                p | (now << 8),
                                out_addr + (uint32_t)FPVOS_BURST_BITS + 64u * vecs * p,
                                left_passes,
                                is_last ? out_addr : 0u);
            for (uint32_t q = 0u; q < now; q++) {
                uint32_t fw = read_dmem_u32(FPVOS_BURST_AT_HEAD + 4u * (FPVOS_BURST_H_FAILS + p + q));
                uint32_t tk = fpvos_burst_took(fw);
                left_passes = (left_passes > tk) ? (left_passes - tk) : 0u;
            }
        }
        uint32_t head[FPVOS_BURST_HEAD_WORDS];
        CHECK(s2_bus_read(out_addr + 4u * (uint32_t)FPVOS_BURST_HEAD, head, sizeof(head)) == 0);
        for (uint32_t p = 0u; p < pairs; p++) {
            uint32_t fb = fpvos_burst_fails(head[FPVOS_BURST_H_FAILS + p]);
            if ((fb & 0x0fffu) != 0u) failed_words++;
            if ((fb >> 16) != 0u)     failed_words++;
        }
    }
    return failed_words;
}

static void test_width_switch_and_hop(void)
{
    /* 1. Dynamic width transitions: 5 -> 20 -> 40 -> 5 MHz. */
    CHECK(sim_air_stats()->cur_width_mhz == 5u);
    uint32_t sw0 = sim_air_stats()->width_switches;

    sim_air_request_width(20u, 2u);
    CHECK(sim_sched_run_for_bb(35u * S2_CLK_BB_TICKS_SF) == 0);
    CHECK(sim_air_stats()->cur_width_mhz == 20u);

    sim_air_request_width(40u, 2u);
    CHECK(sim_sched_run_for_bb(35u * S2_CLK_BB_TICKS_SF) == 0);
    CHECK(sim_air_stats()->cur_width_mhz == 40u);

    sim_air_request_width(5u, 2u);
    CHECK(sim_sched_run_for_bb(35u * S2_CLK_BB_TICKS_SF) == 0);
    CHECK(sim_air_stats()->cur_width_mhz == 5u);
    CHECK(sim_air_stats()->width_switches >= sw0 + 3u);

    /* Verify fpvos_wide_says() detects width-change tones at 20/40 MHz. */
    uint32_t said[2u * AR8030_BURST_TONES];
    memset(said, 0, sizeof(said));
    for (uint32_t i = 0u; i < AR8030_BURST_TONES; i++) said[i] = 100u;
    for (size_t i = 0u; i < sizeof(k_fpvos_says20) / sizeof(k_fpvos_says20[0]); i++) {
        uint16_t e = k_fpvos_says20[i];
        uint16_t idx = (uint16_t)(e & 0x7fffu);
        int16_t val = (e & 0x8000u) ? 200 : -200; /* invert normal sign */
        said[idx] = (uint32_t)(uint16_t)val;
    }
    CHECK(fpvos_wide_says(20u, said) == 1);
    CHECK(fpvos_wide_says(40u, said) == 1);

    /* 2. Channel hop countdown: CH 15 -> CH 25 (5839 -> 5805 MHz). */
    uint32_t hops0 = sim_air_stats()->channel_hops;
    sim_air_request_hop(25u, 16u);
    CHECK(sim_sched_run_for_bb(120u * S2_CLK_BB_TICKS_SF) == 0);
    CHECK(sim_air_stats()->cur_channel == 25u);
    CHECK(sim_air_stats()->channel_hops >= hops0 + 1u);

    /* Verify fpvos_hop_read() decodes a valid 7-byte CH 25 hop countdown message in said[1]. */
    uint8_t msg[7] = { 0u, (uint8_t)((4u & 0x0fu) | ((12u & 0x0fu) << 4)),
                       (uint8_t)((3u << 1) | ((12u >> 4) & 1u)), 0x70u, 25u, 0u, 0x08u };
    msg[0] = fpvos_hop_check(msg);
    memset(said, 0, sizeof(said));
    for (uint32_t b = 0u; b < FPVOS_HOP_BITS; b++) {
        uint32_t bit = (msg[b >> 3] >> (b & 7u)) & 1u;
        for (uint32_t c = 0u; c < FPVOS_HOP_COPIES; c++) {
            uint16_t e = k_fpvos_hop20[b][c];
            int16_t v = ((e & 0x8000u) ? -1 : 1) * (bit ? -300 : 300);
            said[e & 0x7fffu] = (uint32_t)(uint16_t)v;
        }
    }
    uint32_t bursts_left = 0u;
    CHECK(fpvos_hop_read(20u, said, &bursts_left) == (int32_t)CH25_FREQ_MHZ);
    CHECK(bursts_left == 12u);

    /* Retune L1C to CH 25 (5805 MHz) via real loader seam. */
    s2_rx_stats rxs;
    memset(&rxs, 0, sizeof(rxs));
    CHECK(s2_bridge_tune_5g(CH25_FREQ_MHZ, 0x1000u, &rxs, 5000) == 0);
    CHECK((rxs.cur_nf & 0xffffu) == (CH25_FREQ_MHZ - 3186u));
}

static void test_multipath_and_irc_and_sway(void)
{
    sim_sched_set_air_cb(NULL, NULL);

    /* The fading below follows the simulated time. For some 35 us it is deep enough to lose two words, whatever the
     * firmware does; when its start takes longer or shorter, this burst can fall into that. So: a little later. */
    CHECK(sim_sched_run_for_bb(15000u) == 0);

    /* 3. Rician/Rayleigh multipath fading (100 ns @ 20 m/s -> ~389.5 Hz Doppler) via sim_chan. */
    double doppler_hz = (20.0 * 5.839e9) / 299792458.0;
    sim_rf_params_t rf;
    memset(&rf, 0, sizeof(rf));
    rf.freq_khz        = CH15_FREQ_KHZ;
    rf.noise_floor_dbm = -100.0;
    rf.path_loss_db    = 70.0;
    rf.n_taps          = 3u;
    rf.tap_delay_ns[0] = 0.0;   rf.tap_power_db[0] = 0.0;
    rf.tap_delay_ns[1] = 45.0;  rf.tap_power_db[1] = -4.0;
    rf.tap_delay_ns[2] = 100.0; rf.tap_power_db[2] = -9.0;
    rf.doppler_hz      = doppler_hz;
    sim_chan_update(&rf);

    (void)build_20m_mcs6_burst(0x7001u, 320.0);
    arm_door2_clean();
    sim_chan_push_dl_samples(s2_clock_bb_ticks64(), B_LEN, 22400000u,
                             g_air_ci16, 22400000u, true, false);
    int irc_active = 0;
    int fade_fails = run_cp_dsp_from_door2(true, 0, 0, &irc_active);
    CHECK(fade_fails == 0);

    /* 4. +12 dB co-channel spatial interferer via sim_channel (interferer_on=true,
     *    interferer_sir_db=-12.0, AoA=1.1 rad): path_loss=78 dB keeps the +12 dB
     *    interferer well below 12-bit ADC clip while remaining +22 dB above AWGN.
     *    Assert real CP 4x4 MMSE-IRC recovers 0 failed words while pure MRC fails! */
    rf.n_taps             = 0u;
    rf.doppler_hz         = 0.0;
    rf.path_loss_db       = 78.0;
    rf.noise_floor_dbm    = -100.0;
    rf.interferer_on      = true;
    rf.interferer_sir_db  = -12.0; /* +12 dB stronger than desired signal */
    rf.interferer_aoa_rad = 1.1;
    sim_chan_update(&rf);

    (void)build_20m_mcs6_burst(0x8002u, 200.0);
    arm_door2_clean();
    sim_chan_push_dl_samples(s2_clock_bb_ticks64(), B_LEN, 22400000u,
                             g_air_ci16, 22400000u, true, false);

    int mrc_irc_flag = 0, irc_flag = 0;
    int mrc_fails = run_cp_dsp_from_door2(false, 0, 0, &mrc_irc_flag);
    int irc_fails = run_cp_dsp_from_door2(true, 0, 0, &irc_flag);
    if (irc_fails != 0 || mrc_fails == 0) {
        fprintf(stderr, "DIAG irc: mrc_fails=%d (flag=%d) irc_fails=%d (flag=%d)\n",
                mrc_fails, mrc_irc_flag, irc_fails, irc_flag);
    }
    CHECK(mrc_irc_flag == 0);
    CHECK(irc_flag == 1);
    CHECK(mrc_fails > 0);
    CHECK(irc_fails == 0);

    /* 5. Vibration CFO sway (static CFO + linear intra-burst frequency drift). */
    rf.interferer_on  = false;
    rf.path_loss_db   = 70.0;
    rf.cfo_hz         = 1800;
    rf.sway_hz_per_ms = 600;
    sim_chan_update(&rf);

    const double fs = 22400000.0;
    const double base_cfo_hz = 1800.0;
    const double sway_hz_per_samp = 600.0 / 22400.0;
    (void)build_20m_mcs6_burst(0x9003u, 320.0);
    double phase = 0.0;
    for (int i = 0; i < B_LEN; i++) {
        double f_inst = base_cfo_hz + sway_hz_per_samp * (double)(i > B_LEAD ? (i - B_LEAD) : 0);
        phase += 2.0 * PI_D * f_inst / fs;
        double c = cos(phase), s = sin(phase);
        double re = (double)g_air_ci16[i].i * c - (double)g_air_ci16[i].q * s;
        double im = (double)g_air_ci16[i].i * s + (double)g_air_ci16[i].q * c;
        for (int a = 0; a < 4; a++) {
            g_ant_iq[a][i].i = (int16_t)lround(re > 2047.0 ? 2047.0 : re < -2048.0 ? -2048.0 : re);
            g_ant_iq[a][i].q = (int16_t)lround(im > 2047.0 ? 2047.0 : im < -2048.0 ? -2048.0 : im);
        }
    }
    arm_door2_clean();
    for (uint32_t a = 0u; a < 4u; a++) {
        uint32_t dst = IQ_RING_BASE + a * (uint32_t)FPVOS_BURST_STRIDE;
        CHECK(s2_bus_write(dst, g_ant_iq[a], (size_t)B_LEN * sizeof(ar8030_ci16)) == 0);
    }
    int32_t cfo_step = (int32_t)llround((base_cfo_hz / fs) * 4294967296.0);
    int32_t sway_step_sym = (int32_t)llround(((sway_hz_per_samp * (double)g_bt.symbol) / fs) * 4294967296.0);
    int sway_fails = run_cp_dsp_from_door2(true, cfo_step, sway_step_sym, &irc_active);
    CHECK(sway_fails == 0);

    sim_sched_set_air_cb(air_sched_tick, NULL);
}

static void build_ul_reply_waveform(void)
{
    int16_t tone_bins[AR8030_UL_TONES];
    ar8030_cf ul_syms[AR8030_UL_DATA_SYMBOLS * AR8030_UL_TONES];
    ar8030_ci16 ul_iq[UL_TX_SAMPLES];
    open8030_dev_report rep;
    memset(&rep, 0, sizeof(rep));
    rep.state      = 1u;
    rep.slot       = 8u;
    rep.pairing    = 1u;
    rep.rx_channel = 15u;
    memcpy(rep.local_id, "G3S1", 4u);

    CHECK(ar8030_ul_build_dev_frame(1u, &rep, 0u, NULL, 0u, ul_syms) > 0);
    ar8030_ul_default_tones(tone_bins);
    int16_t peak = 0;
    size_t n = ar8030_ul_synth_to_15m36(tone_bins, ul_syms, AR8030_UL_MODE_5M,
                                        12000.0f, 1, ul_iq, UL_TX_SAMPLES, &peak);
    CHECK(n > 0u && n <= UL_TX_SAMPLES);
    memset(g_tx_iq_bytes, 0, sizeof(g_tx_iq_bytes));
    memcpy(g_tx_iq_bytes, ul_iq, n * sizeof(ar8030_ci16));
}

static void run_ms_with_ap_clock(uint32_t ms)
{
    /* Work around sim_sched.c:186 advancing BB ticks on S2_CORE_HOST instead of
     * S2_CORE_AP (leaving AP's cycle counter nearly frozen across yields so
     * ap_thermal_poll() never sees the 50 ms SARADC polling interval elapse). */
    for (uint32_t t = 0u; t < ms; t++) {
        s2_bus_set_current_core(S2_CORE_AP);
        s2_sim_advance_bb(S2_CLK_BB_TICKS_SF);
        s2_bus_set_current_core(S2_CORE_HOST);
        CHECK(sim_sched_run_for_bb(1u) == 0);
    }
}

static void test_thermal_throttle_cutoff_recovery(void)
{
    CHECK(s2_calib_synth_stage_shm(FPVOS_TX_REGION_CE) == 0);
    struct fpvos_l1c_tx_tlm tlm;
    memset(&tlm, 0, sizeof(tlm));
    s2_mmio_set_temps(25, 25, 350);
    run_ms_with_ap_clock(200u);

    CHECK(s2_bridge_tx_pwr_init(FPVOS_TX_REGION_CE, 25, &tlm, 5000) == 0);
    CHECK(s2_bridge_tx_pwr_set(CH15_FREQ_KHZ, 0u, 2u, 0u, 0u, 24, 0u, 0, &tlm, 5000) == 0);
    CHECK(tlm.reject_mask == 0u);
    CHECK((tlm.temp_flags & 0x06u) == 0u);
    int8_t cool_eff_hdb = (int8_t)((tlm.solved_word1 >> 8) & 0xffu);

    /* Configure live TX scheduler to verify PA-off cutoff blocks real bursts. */
    build_ul_reply_waveform();
    uint8_t solved_gain = (uint8_t)((tlm.solved_word0 >> 8) & 0xffu);
    CHECK(solved_gain > 0u && solved_gain <= 0xe0u);
    uint32_t burst_ticks = ar8030_s2_txdfe_burst_ticks(UL_TX_SAMPLES);

    ar8030_s2_rfc_tx_fe_opts fe;
    memset(&fe, 0, sizeof(fe));
    fe.fem_bank1_en = 1u;
    fe.fem_bank1_tx = (uint8_t)TG_S2DSP_FEM_5G_TX;
    fe.fem_bank1_rx = (uint8_t)TG_S2DSP_FEM_5G_RX;
#if TEST_IS_N3
    fe.fem_bank2_en = 0u;
    fe.tx_off_first = 1u;
#else
    fe.fem_bank2_en = 1u;
    fe.fem_bank2_tx = 0x01u;
    fe.fem_bank2_rx = 0x00u;
    fe.tx_off_first = 0u;
#endif
    ar8030_s2_rfc_tx_prog prog;
    CHECK(ar8030_s2_build_rfc_tx_prog_ex((uint8_t)TG_S2DSP_RFIC_TX_5G_SPI_PORT, 1u,
                                         0x08u, 0x20u, burst_ticks, &fe, &prog) == 0);
    uint32_t td0[AR8030_S2_TXDFE_DESC_WORDS], td1[AR8030_S2_TXDFE_DESC_WORDS];
    CHECK(ar8030_s2_build_txdfe_desc(S2_TX_SLOT0, UL_TX_SAMPLES, 1u, td0) == 0);
    CHECK(ar8030_s2_build_txdfe_desc(S2_TX_SLOT1, UL_TX_SAMPLES, 2u, td1) == 0);

    fpvos_wide_shape ws5;
    CHECK(fpvos_wide_shape_of(5u, &ws5) == 0);
    s2_sched_cfg scfg;
    memset(&scfg, 0, sizeof(scfg));
    scfg.flags         = S2_SCHED_F_LIVE | S2_SCHED_F_WAIT;
    scfg.period_q8     = ws5.period_q8;
    scfg.lat_total     = UL_LAT_TOTAL;
    scfg.burst_ticks   = burst_ticks;
    scfg.spi_words     = prog.spi_words;
    scfg.spi_cnt       = prog.spi_count;
    scfg.desc_words    = prog.desc_words;
    scfg.desc_cnt      = prog.desc_count;
    scfg.slot_addr[0]  = S2_TX_SLOT0;
    scfg.slot_addr[1]  = S2_TX_SLOT1;
    scfg.slot_nsamp[0] = UL_TX_SAMPLES;
    scfg.slot_nsamp[1] = UL_TX_SAMPLES;
    scfg.txdfe[0]      = td0;
    scfg.txdfe[1]      = td1;
    s2_sched_tlm stlm;
    CHECK(s2_bridge_sched_config(&scfg, &stlm, 5000) == 0);
    CHECK(s2_bridge_tx_stage_at(S2_TX_SLOT0, g_tx_iq_bytes, sizeof(g_tx_iq_bytes), 5000) == 0);
    CHECK(s2_bridge_tx_stage_at(S2_TX_SLOT1, g_tx_iq_bytes, sizeof(g_tx_iq_bytes), 5000) == 0);

    /* 80 C -> throttle (-6 dB = 12 half-dB backoff). */
    s2_mmio_set_temps(80, 25, 500);
    run_ms_with_ap_clock(250u);
    CHECK(s2_bridge_tx_pwr_query(&tlm, 5000) == 0);
    CHECK((tlm.temp_flags & (1u << 1)) != 0u);
    CHECK((tlm.temp_flags & (1u << 2)) == 0u);
    int8_t thr_eff_hdb = (int8_t)((tlm.solved_word1 >> 8) & 0xffu);
    CHECK(thr_eff_hdb <= cool_eff_hdb - 10);

    /* 85 C -> hard PA-off cutoff; scheduler MUST NOT fire any TX burst. */
    s2_mmio_set_temps(85, 25, 500);
    run_ms_with_ap_clock(250u);
    CHECK(s2_bridge_tx_pwr_query(&tlm, 5000) == 0);
    CHECK((tlm.temp_flags & (1u << 2)) != 0u);
    CHECK((tlm.reject_mask & FPVOS_TX_REJ_THERMAL_TRIP) != 0u);

    uint32_t tx_before_hot = s2_mmio_stats()->tx_bursts;
    uint32_t anchor = (fpvos_sched_lin(s2_clock_bb28()) + 250000u) % FPVOS_SCHED_WRAP;
    CHECK(s2_bridge_sched_start(anchor, 0u, 0u, &stlm, 5000) == 0);
    CHECK(s2_bridge_sched_ready(0u, 0u, &stlm, 5000) == 0);
    CHECK(s2_bridge_sched_ready(1u, 1u, &stlm, 5000) == 0);
    CHECK(sim_sched_run_for_bb(20u * S2_CLK_BB_TICKS_SF) == 0);
    CHECK(s2_mmio_stats()->tx_bursts == tx_before_hot);

    /* < 80 C -> hysteresis recovery; cutoff clears and TX resumes! */
    s2_mmio_set_temps(75, 25, 500);
    run_ms_with_ap_clock(250u);
    CHECK(s2_bridge_tx_pwr_query(&tlm, 5000) == 0);
    CHECK((tlm.temp_flags & 0x06u) == 0u);
    CHECK((tlm.reject_mask & FPVOS_TX_REJ_THERMAL_TRIP) == 0u);

    CHECK(s2_bridge_sched_ready(0u, 0u, &stlm, 5000) == 0);
    CHECK(s2_bridge_sched_ready(1u, 1u, &stlm, 5000) == 0);
    CHECK(sim_sched_run_for_bb(20u * S2_CLK_BB_TICKS_SF) == 0);
    CHECK(s2_bridge_sched_stop(&stlm, 5000) == 0);
    CHECK(s2_mmio_stats()->tx_bursts > tx_before_hot);
}

static void test_silence_drop_and_relink(void)
{
    /* Ensure air unit is linked first via real UL reply bursts on CH 15. */
    s2_rx_stats rxs;
    memset(&rxs, 0, sizeof(rxs));
    CHECK(s2_bridge_tune_5g(CH15_FREQ_MHZ, 0x1000u, &rxs, 5000) == 0);
    sim_air_request_hop(15u, 1u);
    CHECK(sim_sched_run_for_bb(12u * S2_CLK_BB_TICKS_SF) == 0);

    sim_rf_params_t rf;
    memset(&rf, 0, sizeof(rf));
    rf.freq_khz        = CH15_FREQ_KHZ;
    rf.noise_floor_dbm = -100.0;
    rf.path_loss_db    = 70.0;
    sim_chan_update(&rf);

    /* Trigger clean UL reply right inside the air unit's UL window to enter LINKED. */
    s2_tx_burst_rec_t ul_rec;
    memset(&ul_rec, 0, sizeof(ul_rec));
    ul_rec.fem_b1_peak    = (uint8_t)TG_S2DSP_FEM_5G_TX;
    ul_rec.rfic_gain_ch0  = 0x15u;
    ul_rec.tx_lane_mask   = 1u;
    ul_rec.cold_switch_ok = true;
    ul_rec.duration_ticks = 204800u;

    /* The window is 0.8 ms of 5.6, whenever this begins */
    for (int i = 0; i < 12 && !sim_air_stats()->linked; i++) {
        CHECK(sim_sched_run_for_bb(S2_CLK_BB_TICKS_SF / 2u) == 0);
        ul_rec.start_bb = s2_clock_bb_ticks64();
        ul_rec.end_bb   = ul_rec.start_bb + ul_rec.duration_ticks;
        sim_air_on_goggle_tx(&ul_rec, g_tx_iq_bytes, UL_TX_SAMPLES);
    }
    CHECK(sim_air_stats()->linked);

    uint32_t drops0 = sim_air_stats()->link_drops;

    /* Force > 1 s air-unit silence -> link drops back to 5 MHz. */
    sim_air_set_powered(false);
    CHECK(sim_sched_run_for_bb(1150u * S2_CLK_BB_TICKS_SF) == 0);
    CHECK(sim_air_stats()->link_drops >= drops0 + 1u);
    CHECK(!sim_air_stats()->linked);
    CHECK(sim_air_stats()->cur_width_mhz == 5u);

    /* Power air unit back on -> relink recovery via valid UL reply inside TDD window. */
    sim_air_set_powered(true);
    CHECK(sim_sched_run_for_bb(2u * S2_CLK_BB_TICKS_SF) == 0);
    for (int i = 0; i < 10 && !sim_air_stats()->linked; i++) {
        ul_rec.start_bb = s2_clock_bb_ticks64();
        ul_rec.end_bb   = ul_rec.start_bb + ul_rec.duration_ticks;
        sim_air_on_goggle_tx(&ul_rec, g_tx_iq_bytes, UL_TX_SAMPLES);
        CHECK(sim_sched_run_for_bb(1u * S2_CLK_BB_TICKS_SF) == 0);
    }
    CHECK(sim_air_stats()->linked);
}

int main(void)
{
    CHECK(ar8030_burst_tables_make(&g_bt, 4) == 0);
    {
        uint32_t sym0_row[AR8030_BURST_TONES];
        CHECK(ar8030_burst_sym0_row(4, air_xor_id(), sym0_row) == g_bt.tones);
        for (int i = 0; i < g_bt.tones; i++) {
            int16_t re = (int16_t)(sym0_row[i] & 0xffffu);
            g_bt.sym0[0][i] = (re > 0) ? 1 : (re < 0) ? -1 : 0;
        }
    }

    g_last_tx_trace_cnt = 0u;

    sim_sched_cfg_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.board            = TEST_BOARD;
    cfg.rx_only          = false;
    cfg.enable_cp        = true;
    cfg.enable_dsp       = true;
    cfg.enable_fast_mode = true;
    cfg.seed             = TEST_SEED;
    cfg.max_wall_ms      = 30000u;
    cfg.yield_nop_stride = 64u;

    CHECK(sim_sched_init(&cfg) == 0);
    CHECK(sim_dsp_init(NULL) == 0);
    CHECK(sim_usb_init() == 0);

    sim_rf_params_t rf;
    memset(&rf, 0, sizeof(rf));
    rf.freq_khz        = CH15_FREQ_KHZ;
    rf.noise_floor_dbm = -100.0;
    rf.path_loss_db    = 70.0;
    CHECK(sim_chan_init(TEST_SEED, TEST_BOARD, &rf) == 0);

    sim_air_cfg_t acfg;
    memset(&acfg, 0, sizeof(acfg));
    memcpy(acfg.air_addr, k_air_addr, sizeof(k_air_addr));
    acfg.init_channel         = 15u;
    acfg.init_width_mhz       = 5u;
    acfg.init_mcs             = 6;
    acfg.tx_power_dbm         = 14;
    acfg.pairing_mode         = true;
    acfg.armed                = true;
    acfg.enable_video_pattern = true;
    acfg.ul_loss_timeout_ms   = 1000u;
    CHECK(sim_air_init(&acfg, &rf) == 0);

    s2_mmio_set_seq0_cb(seq0_tx_forward, NULL);
    sim_sched_set_air_cb(air_sched_tick, NULL);
    CHECK(sim_ap_start() == 0);
    CHECK(sim_sched_run_until(boot_ready_pred, NULL, 150u * S2_CLK_BB_TICKS_SF) == 0);

    s2_rx_stats rxs;
    memset(&rxs, 0, sizeof(rxs));
    CHECK(s2_bridge_tune_5g(CH15_FREQ_MHZ, 0x1000u, &rxs, 5000) == 0);

    /* Boot DSP into 5 MHz then switch to Wide program. */
    s2_mmio_on_write(DSP_CTL_BASE + 0x08u, 1u);
    s2_mmio_on_write(DSP_CTL_BASE + 0x04u, (uint32_t)TG_S2DSP_DSP_IMAGE_BOOT_BASE);
    uint32_t zero = 0u;
    CHECK(s2_bus_write(DSP_MB_ADDR, &zero, sizeof(zero)) == 0);
    CHECK(s2_bus_write(DSP_MB_ADDR + 0x04u, &zero, sizeof(zero)) == 0);
    s2_mmio_on_write(DSP_CTL_BASE + 0x08u, 0u);
    s2_mmio_on_write(DSP_CTL_BASE + 0x0cu, 0x20u);
    uint32_t m5 = DSP_MAGIC_5M;
    CHECK(sim_sched_run_until(dsp_magic_pred, &m5, 5u * S2_CLK_BB_TICKS_SF) == 0);
    dsp_switch_other(DSP_MAGIC_WIDE, true);

    test_width_switch_and_hop();
    test_multipath_and_irc_and_sway();
    test_thermal_throttle_cutoff_recovery();
    test_silence_drop_and_relink();

    const s2_mmio_stats_t *ms = s2_mmio_stats();
    CHECK(ms->cold_sw_violations == 0u);
    CHECK(ms->pmu_lock_violations == 0u);
    CHECK(!s2_bus_last_fault()->triggered);
    CHECK(!sim_ap_is_faulted());
    CHECK(!sim_cp_is_faulted());
    CHECK(!sim_l1c_is_faulted());

    printf("w4_hop_width_fade_test [%s]: PASS (width_sw=%u hops=%u drops=%u IRC+12dB=0-fail thermal=ok relink=ok)\n",
           TEST_BOARD_NAME,
           sim_air_stats()->width_switches,
           sim_air_stats()->channel_hops,
           sim_air_stats()->link_drops);

    shutdown_all();
    return 0;
}
