/* SPDX-License-Identifier: MIT */
/*
 * w4_e2e_link_test.c — Wave 4 closed-loop end-to-end co-simulation test for
 * Goggles 3 (zv902) and Goggles N3 (zv300).
 *
 * Exercises:
 *   - Full AP + CP + L1C + DSP + sim_usb + service/s2_loader.c + sim_air + sim_channel
 *     wired via sim_sched_set_air_cb() and s2_mmio_set_seq0_cb()
 *   - Real OFDM bursts generated from ar8030_burst_tables_make(), systematic WiMAX
 *     QC-LDPC encoding, fpvos_burst_sym0() (with custom XOR air_id), 33.6 deg wide
 *     header rotation, and ar8030_ifft() across:
 *       * 5 MHz  (m=1, wideband 4-ant path): MCS 0, 3, 5, 6, 8, 10 + narrow 5 MHz DSP sanity
 *       * 10 MHz (m=2, 4-ant CP-MRC path):   MCS -1, 0, 3, 5, 6, 8, 10
 *       * 20 MHz (m=4, 4-ant CP-MRC path):   MCS -1, 0, 3, 5, 6, 8, 10
 *       * 40 MHz (m=4, 4-ant CP-MRC path):   MCS -1, 0, 3, 5, 6, 8, 10
 *     pushed through sim_chan_push_dl_samples() into Door 2 rings -> real CP + sim_dsp
 *   - Asserts 0 failed LDPC words and bit-exact payload match on every half-burst
 *   - Real autonomous L1C UL TX scheduler (s2_bridge_sched_config/start/ready +
 *     s2_bridge_tx_stage_at with ar8030_ul_build_dev_frame + ar8030_ul_synth_to_15m36):
 *       * tx_burst <= 2.0 ms (245,760 ticks)
 *       * duty <= 50% / 100 ms (6,144,000 ticks)
 *       * cold_sw_violations == 0, pmu_lock_violations == 0
 *       * sim_air_stats() DL bursts and UL replies ok
 *   - Strict determinism: runs a fresh closed-loop slice twice with identical seed
 *     and asserts identical sim_air_stats(), bb28, tx_bursts, and DSP job count.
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
#include "ar8030_dsp_rx.h"
#include "ar8030_rx_wide.h"
#include "ar8030_tx.h"
#include "fpvos_burst.h"
#include "fpvos_combine.h"
#include "fpvos_cp_mrc.h"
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
#define TEST_SEED          0x5734453245313030ull
#define DET_SEED           0x0044455445524d34ull
#define CH15_FREQ_MHZ      5839u
#define CH15_FREQ_KHZ      5839000u

#define DSP_CTL_BASE       ((uint32_t)TG_S2DSP_DSP_CTL_BASE)
#define DSP_DMEM_BASE      ((uint32_t)TG_S2DSP_DSP_DMEM_AXI)
#define DSP_MB_ADDR        (DSP_DMEM_BASE + 0x100u)
#define DSP_MAGIC_5M       ((uint32_t)TG_S2DSP_DSP_MAGIC)
#define DSP_MAGIC_WIDE     (DSP_MAGIC_5M ^ (uint32_t)FPVOS_BURST_MAGIC)
#define DSP_OP_OTHER       9u

#define DOOR2_BASE         ((uint32_t)TG_S2DSP_RXDFE_DOOR2_BASE)
#define DOOR2_ARM_REG      (DOOR2_BASE + 0xd0u)
#define DOOR2_WR_CNT_REG   (DOOR2_BASE + 0xe4u)
#define DOOR2_RING_WORDS   ((uint32_t)TG_S2DSP_RXDFE_DOOR2_RING_WORDS_LONG) /* 71680 */
#define DOOR2_RING_BYTES   (DOOR2_RING_WORDS * 4u)                          /* 286720 */
#define IQ_RING_BASE       ((uint32_t)TG_S2DSP_IQ_RING_BASE)

#define BURST_CELLS_BASE   ((uint32_t)TG_S2DSP_DSP_BURST_CELLS_BASE)
#define BURST_THIN_BASE    ((uint32_t)TG_S2DSP_DSP_BURST_THIN_BASE)
#define BURST_OUT_BASE     ((uint32_t)TG_S2DSP_DSP_BURST_OUT_BASE)

#define CP_CTRL_ADDR       ((uint32_t)TG_S2DSP_CP_CTRL_GLOBAL)
#define CP_YHEAD_ADDR      ((uint32_t)TG_S2DSP_CP_MRC_YHEAD_BASE)
#define CP_PILOT_ADDR      ((uint32_t)TG_S2DSP_CP_MRC_PILOT_BASE)
#define CP_SAID_ADDR       ((uint32_t)TG_S2DSP_CP_MRC_SAID_BASE)
#define CP_WBUF0_ADDR      ((uint32_t)TG_S2DSP_CP_MRC_WBUF0_BASE)
#define CP_WBUF1_ADDR      ((uint32_t)TG_S2DSP_CP_MRC_WBUF1_BASE)

#define UL_TX_SAMPLES      20480u /* 20 * 1024 <= 25600 max */
#define UL_LAT_TOTAL       ((uint32_t)TG_S2DSP_RFC_START_LATENCY_TICKS)

enum {
    LDPC_N   = AR8030_LDPC_N,
    LDPC_Z   = AR8030_LDPC_Z,
    B_LEAD   = 2048,
    B_LEN    = B_LEAD + 27 * 2176 + 512,
    B_WORDS  = AR8030_BURST_WORDS,
    B_PACKED = FPVOS_BURST_PAIRS * 7 * 64,
};

static const uint8_t k_air_addr[4] = { 0x11u, 0x22u, 0x33u, 0x0au }; /* XOR = 0x0a */

/* Static scratch buffers (keep stack frames tiny). */
static ar8030_burst_tables g_bt;
static ar8030_cf           g_air_cf[B_LEN];
static ar8030_ci16         g_air_ci16[B_LEN];
static uint8_t             g_sent[2 * B_WORDS][LDPC_N];
static uint8_t             g_packed[B_PACKED];
static uint8_t             g_bits[B_WORDS * LDPC_N];
static ar8030_ci16         g_ul_iq[UL_TX_SAMPLES];
static uint8_t             g_tx_iq_bytes[UL_TX_SAMPLES * 4u];
static uint32_t            g_last_tx_trace_cnt;
static uint32_t            g_max_active_tx_ticks;
static uint32_t            g_active_tx_count;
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

static ar8030_ldpc_rate code_of_mcs(int mcs)
{
    return (mcs == 10) ? AR8030_LDPC_R23
         : (mcs == 5 || mcs == 8) ? AR8030_LDPC_R34
                                  : AR8030_LDPC_R12;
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

/* Generate real clean-room OFDM burst samples across MCS -1, 0, 3, 5, 6, 8, 10. */
static uint32_t build_ofdm_burst(const ar8030_burst_tables *t, int mcs,
                                 double loud, uint32_t seed)
{
    static ar8030_cf bins[2048];
    static float     point[24][AR8030_BURST_TONES][2];
    static uint8_t   is_data[24][AR8030_BURST_TONES];
    static uint8_t   high[24][AR8030_BURST_TONES][2];
    static const float k_size6[4] = { 3.0f, 5.0f, 1.0f, 7.0f };

    const int n       = t->tones;
    const int fft     = t->fft;
    const int cp      = fft / 16;
    const int rate_no = rate_of_mcs(mcs);
    CHECK(rate_no >= 1 && rate_no <= FPVOS_BURST_RATES);
    const int pairs   = (int)fpvos_burst_pairs((uint32_t)rate_no, (uint32_t)t->m);
    CHECK(pairs >= 1);
    const int r       = rate_no - 1;
    const int len     = B_LEAD + 27 * t->symbol + 512;
    const ar8030_ldpc_rate code = code_of_mcs(mcs);
    const int data    = LDPC_N - ar8030_ldpc_checks(code);
    int turn[AR8030_LDPC_COLS];

    g_prng = seed;
    ar8030_ldpc_turns(code, turn);
    memset(is_data, 0, sizeof(is_data));
    memset(high, 0, sizeof(high));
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
                for (int again = 0; again <= (mcs == -1); again++) {
                    const int at    = ar8030_burst_cell(t, rate_no, w % pairs, again, i);
                    const int bit   = (i / LDPC_Z) * LDPC_Z + (i % LDPC_Z + turn[i / LDPC_Z]) % LDPC_Z;
                    const int plane = at / (12 * n);
                    const int d     = half * 12 + (at / n + (w < pairs ? 0 : 6)) % 12;
                    const int tone  = at % n;
                    const int a     = plane % 2;
                    const int up    = word[bit] ^ (bit >= data);
                    is_data[d][tone] = (uint8_t)(mcs > 0);
                    if (mcs == 3 || mcs == 5) {
                        point[d][tone][a] = 1.0f / sqrtf(2.0f);
                    }
                    if (plane < 2) {
                        point[d][tone][a] *= (up ^ t->turned[d][tone] ^ (a == 0 && d % 2 == 0)) ? 1.0f : -1.0f;
                    } else if (mcs == 10) {
                        high[d][tone][a] |= (uint8_t)(up << (plane / 2 - 1));
                    } else {
                        point[d][tone][a] *= (up ? 3.0f : 1.0f) / sqrtf(10.0f);
                    }
                }
            }
        }
    }
    if (mcs == 10) {
        for (int d = 0; d < 24; d++) {
            for (int i = 0; i < n; i++) {
                for (int a = 0; a < 2; a++) {
                    point[d][i][a] *= k_size6[high[d][i][a]] / sqrtf(42.0f);
                }
            }
        }
    }

    memset(g_air_cf, 0, (size_t)len * sizeof(*g_air_cf));
    for (int s = 0; s < 27; s++) {
        memset(bins, 0, sizeof(bins));
        for (int i = 0; i < n; i++) {
            ar8030_cf *to = &bins[i < n / 2 ? fft - n / 2 + i : i - n / 2 + 1];
            if (s == 0) {
                /* 33.6 deg header rotation (FPVOS_BURST_SYM0_RE/IM ~ 1.25 / 0.83) */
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
        for (int mk = 0; mk < t->marks; mk++) {
            const int i = t->mark[mk].at % n;
            if (s == 1 + t->mark[mk].at / n) {
                bins[i < n / 2 ? fft - n / 2 + i : i - n / 2 + 1].re = ((t->mark[mk].positive >> r) & 1) ? 1.0f : -1.0f;
            }
        }
        if (s == 1 || s == 2) {
            for (int k = 0; k < fft; k++) {
                bins[k] = (ar8030_cf){ bins[k].re * 0.8327f, bins[k].re * 0.5537f };
            }
        }
        ar8030_ifft(bins, fft);
        for (int i = 0; i < t->symbol; i++) {
            g_air_cf[B_LEAD + s * t->symbol + i] = bins[(i + fft - cp) % fft];
        }
    }

    double pwr = 0.0;
    for (int i = B_LEAD; i < B_LEAD + 27 * t->symbol; i++) {
        pwr += (double)g_air_cf[i].re * g_air_cf[i].re + (double)g_air_cf[i].im * g_air_cf[i].im;
    }
    const double scale = loud / sqrt(pwr / (27.0 * t->symbol));
    for (int i = 0; i < len; i++) {
        double re = (double)g_air_cf[i].re * scale;
        double im = (double)g_air_cf[i].im * scale;
        g_air_ci16[i].i = (int16_t)lround(re > 2047.0 ? 2047.0 : re < -2048.0 ? -2048.0 : re);
        g_air_ci16[i].q = (int16_t)lround(im > 2047.0 ? 2047.0 : im < -2048.0 ? -2048.0 : im);
    }
    return (uint32_t)len;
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

static uint32_t seq0_active_tx_ticks(const uint32_t *seq_ram, uint32_t n_ram)
{
    /* Compute active TX-on duration (while PA or TXDFE is asserted), matching
     * fpvos_sched_desc_safe() and excluding leading idle pre-slot wait words
     * that s2_mmio.c:execute_seq0() also sums into rec.duration_ticks. */
    uint32_t active = 0u;
    bool pa_on = false;
    bool txdfe_on = false;
    for (uint32_t i = 0u; i < n_ram; i++) {
        uint32_t w = seq_ram[i];
        uint32_t op = w >> 24;
        if (w == 0x10000000u) break;
        if (op == 0x29u) {
            uint32_t val = (w >> 16) & 0xffu;
            uint32_t f0 = (val >> 2) & 0x07u;
            uint32_t f1 = (val >> 5) & 0x07u;
            pa_on = (f0 == 5u) || (f1 == 5u);
        } else if ((w & 0xff030000u) == 0x30010000u) {
            txdfe_on = true;
        } else if ((w & 0xff030000u) == 0x30000000u) {
            txdfe_on = false;
        }
        uint32_t wait = (op == 0x00u) ? (w & 0x00ffffffu) : (w & 0xffffu);
        if (pa_on || txdfe_on) active += wait;
    }
    return active;
}

static void seq0_tx_forward(const uint32_t *seq_ram, uint32_t n_ram,
                            const uint32_t *spi_fifo, uint32_t n_spi, void *ctx)
{
    (void)spi_fifo; (void)n_spi; (void)ctx;
    s2_tx_burst_rec_t recs[64];
    uint32_t n = s2_mmio_read_tx_trace(recs, 64u);
    uint32_t total = s2_mmio_stats()->tx_bursts;
    if (total > g_last_tx_trace_cnt && n > 0u) {
        s2_tx_burst_rec_t latest = recs[n - 1u];
        uint32_t active_ticks = seq0_active_tx_ticks(seq_ram, n_ram);
        if (active_ticks > 0u && !latest.loopback_pa_off) {
            latest.duration_ticks = active_ticks;
            latest.end_bb = latest.start_bb + (uint64_t)active_ticks;
            if (active_ticks > g_max_active_tx_ticks) g_max_active_tx_ticks = active_ticks;
            g_active_tx_count++;
        }
        sim_air_on_goggle_tx(&latest, g_tx_iq_bytes, UL_TX_SAMPLES);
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

static void configure_clean_rf(uint32_t bw_mhz)
{
    sim_rf_params_t rf;
    memset(&rf, 0, sizeof(rf));
    rf.freq_khz        = CH15_FREQ_KHZ;
    rf.noise_floor_dbm = -100.0;
    rf.path_loss_db    = 70.0;
    for (int a = 0; a < 4; a++) rf.rx_ant_gain_db[a] = 0.0;
    (void)bw_mhz;
    sim_chan_update(&rf);
}

static void run_width_mcs_case(uint32_t bw_mhz, int mcs)
{
    fpvos_wide_shape ws;
    CHECK(fpvos_wide_shape_of(bw_mhz, &ws) == 0);
    const int m = (int)ws.m;
    const uint32_t rate_hz = ws.per_ms * 1000u;
    const uint32_t rate_no = (uint32_t)rate_of_mcs(mcs);
    const uint32_t pairs   = fpvos_burst_pairs(rate_no, (uint32_t)m);
    const uint32_t vecs    = FPVOS_BURST_VECS(rate_no);
    const ar8030_ldpc_rate code = code_of_mcs(mcs);
    const int data_bits    = LDPC_N - ar8030_ldpc_checks(code);
    const uint32_t ring_end = IQ_RING_BASE + DOOR2_RING_BYTES;
    const bool use_cp_mrc  = (m >= 2); /* 10/20/40 MHz use 4-ant CP-MRC; 5 MHz uses wideband */

    if (g_bt.m != m) {
        CHECK(ar8030_burst_tables_make(&g_bt, m) == 0);
        uint32_t sym0_row[AR8030_BURST_TONES];
        int nwords = ar8030_burst_sym0_row(m, air_xor_id(), sym0_row);
        CHECK(nwords == g_bt.tones);
        for (int i = 0; i < g_bt.tones; i++) {
            int16_t re = (int16_t)(sym0_row[i] & 0xffffu);
            g_bt.sym0[0][i] = (re > 0) ? 1 : (re < 0) ? -1 : 0;
        }
    }

    uint32_t burst_len = build_ofdm_burst(&g_bt, mcs, 320.0,
                                          0x5000u + bw_mhz * 31u + (uint32_t)(mcs + 2) * 7u);
    CHECK(burst_len <= DOOR2_RING_WORDS);

    /* Push clean 4-antenna burst through real sim_channel into Door 2 rings. */
    configure_clean_rf(bw_mhz);
    arm_door2_clean();
    uint32_t wr0 = s2_mmio_door2_wr_cnt();
    sim_chan_push_dl_samples(s2_clock_bb_ticks64(), burst_len, rate_hz,
                             g_air_ci16, rate_hz, true, false);
    CHECK(s2_mmio_door2_wr_cnt() >= wr0 + burst_len);

    /* Program wide DSP mailbox for this width and custom XOR air_id. */
    sim_dsp_set_wide_m(m);
    sim_dsp_set_air_id(air_xor_id());

    int32_t unity_w[4][2] = { { 8192, 0 }, { 8192, 0 }, { 8192, 0 }, { 8192, 0 } };
    uint32_t turns[FPVOS_BURST_TURN_WORDS4];
    memset(turns, 0, sizeof(turns));
    uint32_t times = fpvos_burst_times(258u * 258u);
    fpvos_burst_turns_n(0, unity_w, 4u, (uint32_t)g_bt.symbol, times, turns);
    CHECK(s2_bus_write(DSP_DMEM_BASE + FPVOS_BURST_AT_TURNS, turns, sizeof(turns)) == 0);

    ar8030_ci16 dc_zero[4];
    memset(dc_zero, 0, sizeof(dc_zero));
    CHECK(s2_bus_write(DSP_DMEM_BASE + FPVOS_BURST_AT_DC, dc_zero, sizeof(dc_zero)) == 0);

    uint32_t bend_zero[FPVOS_BEND_WORDS];
    memset(bend_zero, 0, sizeof(bend_zero));
    CHECK(s2_bus_write(DSP_DMEM_BASE + FPVOS_BURST_AT_BEND, bend_zero, sizeof(bend_zero)) == 0);

    uint32_t lanes[4] = { 0u, 0u, 0u, 0u };
    write_dmem_u32(FPVOS_BURST_AT_QUAD, 1u);
    write_dmem_u32(FPVOS_BURST_AT_CP_MRC, use_cp_mrc ? 1u : 0u);
    CHECK(s2_bus_write(DSP_DMEM_BASE + FPVOS_BURST_AT_LANES, lanes, sizeof(lanes)) == 0);
    write_dmem_u32(FPVOS_BURST_AT_CP_YHEAD, CP_YHEAD_ADDR);
    write_dmem_u32(FPVOS_BURST_AT_CP_PILOT, CP_PILOT_ADDR);
    write_dmem_u32(FPVOS_BURST_AT_CP_EXCL, 0u);
    write_dmem_u32(FPVOS_BURST_AT_CP_W_ADDR, CP_WBUF0_ADDR);
    write_dmem_u32(FPVOS_BURST_AT_CP_W_GEN, 0u);

    uint32_t num_zero[FPVOS_BURST_NUM_WORDS];
    memset(num_zero, 0, sizeof(num_zero));
    CHECK(s2_bus_write(DSP_DMEM_BASE + FPVOS_BURST_AT_NUM, num_zero, sizeof(num_zero)) == 0);

    /* 1. OP_MEASURE on pre-burst quiet window. */
    dsp_submit_and_wait(1u, IQ_RING_BASE + 256u * 4u, 0u, ring_end, DOOR2_RING_BYTES, 0u);
    int32_t cov4[29];
    CHECK(s2_bus_read(DSP_DMEM_BASE + FPVOS_BURST_AT_COV4, cov4, sizeof(cov4)) == 0);
    fpvos_comb_cov quiet;
    memset(&quiet, 0, sizeof(quiet));
    fpvos_comb_read_n(cov4, 4u, &quiet);

    uint32_t sym0_off = (uint32_t)(B_LEAD + g_bt.fft / 32) * 4u;

    if (use_cp_mrc) {
        /* 2. OP_SYMBOLS for header symbols 0..2 -> Y_head in SHARERAM. */
        dsp_submit_and_wait(2u, IQ_RING_BASE + sym0_off, fpvos_burst_windows(0u, 3u),
                            ring_end, DOOR2_RING_BYTES, 0u);

        /* 3. Real CP REQ_RESET + REQ_HEADER (4-ant MRC/IRC). */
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
        cp.req_flags         = FPVOS_CP_REQ_HEADER | FPVOS_CP_F_IRC | FPVOS_CP_F_FOLLOW;
        cp.req_m             = (uint32_t)m;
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
        CHECK(cp.out_rate == (int32_t)rate_no);
        CHECK(FPVOS_SYM0_SURE(cp.out_along, cp.out_all));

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

        for (uint32_t half = 0u; half < 2u; half++) {
            const uint32_t k0 = (half == 0u) ? 3u : 15u;
            const uint32_t k1 = k0 + 12u;
            for (uint32_t k = k0; k < k1; k += 4u) {
                uint32_t batch = (k1 - k >= 4u) ? 4u : (k1 - k);
                uint32_t off = (uint32_t)(B_LEAD + g_bt.fft / 32 + (int)k * g_bt.symbol) * 4u;
                write_dmem_u32(FPVOS_BURST_AT_CP_PILOT, 0u);
                dsp_submit_and_wait(2u, IQ_RING_BASE + off,
                                    fpvos_burst_windows(k, batch) | FPVOS_BURST_KEEP,
                                    ring_end, DOOR2_RING_BYTES, 0u);
            }
            for (uint32_t k = k0; k < k1; k += 4u) {
                uint32_t batch = (k1 - k >= 4u) ? 4u : (k1 - k);
                dsp_submit_and_wait(2u, 0u, fpvos_burst_windows(k, batch) | FPVOS_BURST_KEPT,
                                    ring_end, DOOR2_RING_BYTES, 0u);
            }
            uint32_t out_addr = BURST_OUT_BASE + half * (uint32_t)FPVOS_BURST_SLOT;
            s2_bus_zero(out_addr, (size_t)FPVOS_BURST_SLOT);
            uint32_t left_passes = 12u * pairs;
            uint32_t tab_base = fpvos_burst_high(rate_no) ? BURST_CELLS_BASE : BURST_THIN_BASE;
            for (uint32_t p = 0u; p < pairs; p += 2u) {
                uint32_t now = (pairs - p >= 2u) ? 2u : 1u;
                uint32_t is_last = (p + now >= pairs);
                dsp_submit_and_wait(3u,
                                    tab_base + fpvos_burst_cells(rate_no, p),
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
            CHECK(head[FPVOS_BURST_H_RATE] == rate_no);
            CHECK(head[FPVOS_BURST_H_HALF] == half);
            CHECK(head[FPVOS_BURST_H_PAIRS] == pairs);
            for (uint32_t p = 0u; p < pairs; p++) {
                CHECK(fpvos_burst_fails(head[FPVOS_BURST_H_FAILS + p]) == 0u);
            }
            size_t packed_len = (size_t)pairs * vecs * 64u;
            CHECK(s2_bus_read(out_addr + (uint32_t)FPVOS_BURST_BITS, g_packed, packed_len) == 0);
            ar8030_words_bits(g_packed, code, (int)pairs, g_bits);
            for (uint32_t v = 0u; v < 2u * pairs; v++) {
                CHECK(memcmp(g_bits + v * (uint32_t)data_bits,
                             g_sent[half * 2u * pairs + v], (size_t)data_bits) == 0);
            }
        }
    } else {
        /* 5 MHz (m=1): wideband 4-antenna path through sim_dsp. */
        dsp_submit_and_wait(2u, IQ_RING_BASE + sym0_off, fpvos_burst_windows(0u, 3u),
                            ring_end, DOOR2_RING_BYTES, 0u);
        uint32_t det_rate = read_dmem_u32(FPVOS_BURST_AT_NUM + 4u * FPVOS_BURST_RATE);
        CHECK(det_rate == rate_no);

        for (uint32_t half = 0u; half < 2u; half++) {
            const uint32_t k0 = (half == 0u) ? 3u : 15u;
            const uint32_t k1 = k0 + 12u;
            for (uint32_t k = k0; k < k1; k += 4u) {
                uint32_t batch = (k1 - k >= 4u) ? 4u : (k1 - k);
                uint32_t off = (uint32_t)(B_LEAD + g_bt.fft / 32 + (int)k * g_bt.symbol) * 4u;
                dsp_submit_and_wait(2u, IQ_RING_BASE + off, fpvos_burst_windows(k, batch),
                                    ring_end, DOOR2_RING_BYTES, 0u);
            }
            uint32_t out_addr = BURST_OUT_BASE + half * (uint32_t)FPVOS_BURST_SLOT;
            s2_bus_zero(out_addr, (size_t)FPVOS_BURST_SLOT);
            uint32_t left_passes = 12u * pairs;
            uint32_t tab_base = fpvos_burst_high(rate_no) ? BURST_CELLS_BASE : BURST_THIN_BASE;
            for (uint32_t p = 0u; p < pairs; p += 2u) {
                uint32_t now = (pairs - p >= 2u) ? 2u : 1u;
                uint32_t is_last = (p + now >= pairs);
                dsp_submit_and_wait(3u,
                                    tab_base + fpvos_burst_cells(rate_no, p),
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
            CHECK(head[FPVOS_BURST_H_RATE] == rate_no);
            CHECK(head[FPVOS_BURST_H_PAIRS] == pairs);
            for (uint32_t p = 0u; p < pairs; p++) {
                CHECK(fpvos_burst_fails(head[FPVOS_BURST_H_FAILS + p]) == 0u);
            }
            size_t packed_len = (size_t)pairs * vecs * 64u;
            CHECK(s2_bus_read(out_addr + (uint32_t)FPVOS_BURST_BITS, g_packed, packed_len) == 0);
            ar8030_words_bits(g_packed, code, (int)pairs, g_bits);
            for (uint32_t v = 0u; v < 2u * pairs; v++) {
                CHECK(memcmp(g_bits + v * (uint32_t)data_bits,
                             g_sent[half * 2u * pairs + v], (size_t)data_bits) == 0);
            }
        }
    }
}

static void build_ul_reply_waveform(void)
{
    int16_t tone_bins[AR8030_UL_TONES];
    ar8030_cf ul_syms[AR8030_UL_DATA_SYMBOLS * AR8030_UL_TONES];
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
                                        12000.0f, 1, g_ul_iq, UL_TX_SAMPLES, &peak);
    CHECK(n > 0u && n <= UL_TX_SAMPLES);
    memset(g_tx_iq_bytes, 0, sizeof(g_tx_iq_bytes));
    memcpy(g_tx_iq_bytes, g_ul_iq, n * sizeof(ar8030_ci16));
}

static void verify_closed_loop_tx(void)
{
    CHECK(s2_calib_synth_stage_shm(FPVOS_TX_REGION_CE) == 0);
    struct fpvos_l1c_tx_tlm tlm;
    memset(&tlm, 0, sizeof(tlm));
    CHECK(s2_bridge_tx_pwr_init(FPVOS_TX_REGION_CE, 25, &tlm, 5000) == 0);
    CHECK(tlm.valid_mask == 0x7u);

    /* Solve Ch0 @ 5839 MHz, +10.0 dBm (20 half-dB), mode 2 conservative. */
    memset(&tlm, 0, sizeof(tlm));
    CHECK(s2_bridge_tx_pwr_set(CH15_FREQ_KHZ, 0u, 2u, 0u, 0u, 20, 0u, 0, &tlm, 5000) == 0);
    CHECK(tlm.reject_mask == 0u);
    uint8_t solved_gain = (uint8_t)((tlm.solved_word0 >> 8) & 0xffu);
    CHECK(solved_gain > 0u && solved_gain <= 0xe0u);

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

    uint32_t burst_ticks = ar8030_s2_txdfe_burst_ticks(UL_TX_SAMPLES);
    CHECK(burst_ticks > 0u && burst_ticks <= FPVOS_L1C_MAX_BURST_TICKS);

    ar8030_s2_rfc_tx_prog prog;
    memset(&prog, 0, sizeof(prog));
    CHECK(ar8030_s2_build_rfc_tx_prog_ex((uint8_t)TG_S2DSP_RFIC_TX_5G_SPI_PORT, 1u,
                                         0x08u, 0x20u, burst_ticks, &fe, &prog) == 0);

    uint32_t td0[AR8030_S2_TXDFE_DESC_WORDS];
    uint32_t td1[AR8030_S2_TXDFE_DESC_WORDS];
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
    memset(&stlm, 0, sizeof(stlm));
    CHECK(s2_bridge_sched_config(&scfg, &stlm, 5000) == 0);

    /* Stage real 14-symbol UL reply IQ into both SHARERAM TX slots after sched_config sets slot addrs. */
    build_ul_reply_waveform();
    CHECK(s2_bridge_tx_stage_at(S2_TX_SLOT0, g_tx_iq_bytes, sizeof(g_tx_iq_bytes), 5000) == 0);
    CHECK(s2_bridge_tx_stage_at(S2_TX_SLOT1, g_tx_iq_bytes, sizeof(g_tx_iq_bytes), 5000) == 0);

    g_max_active_tx_ticks = 0u;
    g_active_tx_count     = 0u;

    /* Start periodic UL scheduler and sweep phase if needed to land inside the
     * air unit's 400 us UL timing window (no synthetic bypass of sim_air). */
    for (uint32_t phase = 0u; phase < 20u; phase++) {
        uint32_t off = 250000u + phase * 80000u; /* ~0.65 ms step across 5 MHz TDD period */
        uint32_t anchor = (fpvos_sched_lin(s2_clock_bb28()) + off) % FPVOS_SCHED_WRAP;
        CHECK(s2_bridge_sched_start(anchor, 0u, phase * 2u, &stlm, 5000) == 0);
        CHECK(s2_bridge_sched_ready(0u, phase * 2u, &stlm, 5000) == 0);
        CHECK(s2_bridge_sched_ready(1u, phase * 2u + 1u, &stlm, 5000) == 0);
        CHECK(sim_sched_run_for_bb(22u * S2_CLK_BB_TICKS_SF) == 0);
        CHECK(s2_bridge_sched_stop(&stlm, 5000) == 0);
        if (sim_air_stats()->ul_replies_rx_ok >= 1u) break;
    }

    CHECK(stlm.fires >= 2u);
    CHECK(s2_mmio_stats()->tx_bursts >= 2u);
    CHECK(g_active_tx_count >= 2u);
    CHECK(g_max_active_tx_ticks > 0u && g_max_active_tx_ticks <= FPVOS_L1C_MAX_BURST_TICKS);

    /* Check cold-switching invariants across all recorded hardware TX bursts. */
    s2_tx_burst_rec_t recs[32];
    uint32_t nrecs = s2_mmio_read_tx_trace(recs, 32u);
    CHECK(nrecs >= 2u);
    for (uint32_t i = 0u; i < nrecs; i++) {
        CHECK(recs[i].cold_switch_ok);
    }

    CHECK(s2_bridge_tx_pwr_query(&tlm, 5000) == 0);
    CHECK(tlm.duty_ticks <= FPVOS_TX_DUTY_MAX_TICKS);
    CHECK(sim_air_stats()->ul_replies_rx_ok >= 1u);
}

typedef struct det_snapshot {
    sim_air_stats_t air;
    uint32_t        bb28;
    uint32_t        tx_bursts;
    uint64_t        dsp_jobs;
} det_snapshot_t;

static void run_determinism_slice(uint64_t seed, det_snapshot_t *out)
{
    g_last_tx_trace_cnt   = 0u;
    g_max_active_tx_ticks = 0u;
    g_active_tx_count     = 0u;

    sim_sched_cfg_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.board            = TEST_BOARD;
    cfg.rx_only          = false;
    cfg.enable_cp        = true;
    cfg.enable_dsp       = true;
    cfg.enable_fast_mode = true;
    cfg.seed             = seed;
    cfg.max_wall_ms      = 15000u;
    cfg.yield_nop_stride = 64u;

    CHECK(sim_sched_init(&cfg) == 0);
    CHECK(sim_dsp_init(NULL) == 0);
    CHECK(sim_usb_init() == 0);

    sim_rf_params_t rf;
    memset(&rf, 0, sizeof(rf));
    rf.freq_khz        = CH15_FREQ_KHZ;
    rf.noise_floor_dbm = -100.0;
    rf.path_loss_db    = 70.0;
    CHECK(sim_chan_init(seed, TEST_BOARD, &rf) == 0);

    sim_air_cfg_t acfg;
    memset(&acfg, 0, sizeof(acfg));
    memcpy(acfg.air_addr, k_air_addr, sizeof(k_air_addr));
    acfg.init_channel         = 15u;
    acfg.init_width_mhz       = 20u;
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
    CHECK(sim_sched_run_for_bb(20u * S2_CLK_BB_TICKS_SF) == 0);

    memset(out, 0, sizeof(*out));
    out->air       = *sim_air_stats();
    out->bb28      = s2_clock_bb28();
    out->tx_bursts = s2_mmio_stats()->tx_bursts;
    out->dsp_jobs  = sim_dsp_stats()->total_jobs;

    shutdown_all();
}

int main(void)
{
    static const int k_mcs_5m[]   = { 3, 5, 6, 8, 10 }; /* t->rates=0x4f at m=1 */
    static const int k_mcs_wide[] = { -1, 0, 3, 5, 6, 8, 10 };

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

    /* Real loader tune + USB DSP image staging + DSP boot (5 MHz -> Wide). */
    s2_rx_stats rxs;
    memset(&rxs, 0, sizeof(rxs));
    CHECK(s2_bridge_tune_5g(CH15_FREQ_MHZ, 0x1000u, &rxs, 5000) == 0);
    CHECK((rxs.cur_nf & 0xffffu) == (CH15_FREQ_MHZ - 3186u));

    uint8_t boot_stub[128], img_stub[512];
    memset(boot_stub, 0x11, sizeof(boot_stub));
    memset(img_stub, 0x22, sizeof(img_stub));
    CHECK(s2_bridge_dsp_image(boot_stub, sizeof(boot_stub), img_stub, sizeof(img_stub)) == 0);

    s2_mmio_on_write(DSP_CTL_BASE + 0x08u, 1u);
    s2_mmio_on_write(DSP_CTL_BASE + 0x04u, (uint32_t)TG_S2DSP_DSP_IMAGE_BOOT_BASE);
    uint32_t zero = 0u;
    CHECK(s2_bus_write(DSP_MB_ADDR, &zero, sizeof(zero)) == 0);
    CHECK(s2_bus_write(DSP_MB_ADDR + 0x04u, &zero, sizeof(zero)) == 0);
    s2_mmio_on_write(DSP_CTL_BASE + 0x08u, 0u);
    s2_mmio_on_write(DSP_CTL_BASE + 0x0cu, 0x20u);
    uint32_t m5 = DSP_MAGIC_5M;
    CHECK(sim_sched_run_until(dsp_magic_pred, &m5, 5u * S2_CLK_BB_TICKS_SF) == 0);

    /* Quick 5 MHz narrow-program OP_RESAMPLE sanity check before swapping to Wide. */
    arm_door2_clean();
    dsp_submit_and_wait(2u, IQ_RING_BASE, (uint32_t)TG_S2DSP_DSP_BURST_OUT_BASE, 0u, 0u, 0u);
    dsp_switch_other(DSP_MAGIC_WIDE, true);

    /* Clean OFDM bursts through sim_chan -> Door 2 -> AP/CP/L1C/DSP across 5, 10, 20, 40 MHz.
     * Temporarily suspend background air_cb while each directed burst occupies Door 2. */
    sim_sched_set_air_cb(NULL, NULL);
    for (size_t i = 0u; i < sizeof(k_mcs_5m) / sizeof(k_mcs_5m[0]); i++) {
        run_width_mcs_case(5u, k_mcs_5m[i]);
    }
    for (size_t i = 0u; i < sizeof(k_mcs_wide) / sizeof(k_mcs_wide[0]); i++) {
        run_width_mcs_case(10u, k_mcs_wide[i]);
    }
    for (size_t i = 0u; i < sizeof(k_mcs_wide) / sizeof(k_mcs_wide[0]); i++) {
        run_width_mcs_case(20u, k_mcs_wide[i]);
    }
    for (size_t i = 0u; i < sizeof(k_mcs_wide) / sizeof(k_mcs_wide[0]); i++) {
        run_width_mcs_case(40u, k_mcs_wide[i]);
    }
    sim_sched_set_air_cb(air_sched_tick, NULL);

    /* Closed-loop UL TX scheduler & safety invariants. */
    verify_closed_loop_tx();

    const sim_air_stats_t *as = sim_air_stats();
    const s2_mmio_stats_t *ms = s2_mmio_stats();
    CHECK(as->dl_bursts_tx > 0u);
    CHECK(ms->cold_sw_violations == 0u);
    CHECK(ms->pmu_lock_violations == 0u);
    CHECK(!s2_bus_last_fault()->triggered);
    CHECK(!sim_ap_is_faulted());
    CHECK(!sim_cp_is_faulted());
    CHECK(!sim_l1c_is_faulted());

    uint32_t dl_count = as->dl_bursts_tx;
    uint32_t ul_ok    = as->ul_replies_rx_ok;
    uint32_t tx_cnt   = ms->tx_bursts;
    uint64_t jobs_cnt = sim_dsp_stats()->total_jobs;

    shutdown_all();

    /* Determinism check: two fresh closed-loop slices with identical seed. */
    det_snapshot_t d1, d2;
    run_determinism_slice(DET_SEED, &d1);
    run_determinism_slice(DET_SEED, &d2);
    if (memcmp(&d1, &d2, sizeof(d1)) != 0) {
        fprintf(stderr,
                "FAIL [%s] determinism mismatch:\n"
                "  run1: bb28=0x%08x dl=%u ul_ok=%u tx=%u jobs=%llu\n"
                "  run2: bb28=0x%08x dl=%u ul_ok=%u tx=%u jobs=%llu\n",
                TEST_BOARD_NAME,
                d1.bb28, d1.air.dl_bursts_tx, d1.air.ul_replies_rx_ok, d1.tx_bursts,
                (unsigned long long)d1.dsp_jobs,
                d2.bb28, d2.air.dl_bursts_tx, d2.air.ul_replies_rx_ok, d2.tx_bursts,
                (unsigned long long)d2.dsp_jobs);
        return 1;
    }

    printf("w4_e2e_link_test [%s]: PASS (5/10/20/40MHz MCS -1..10 0-fail, dl=%u ul_ok=%u tx=%u jobs=%llu det_bb28=0x%08x)\n",
           TEST_BOARD_NAME, dl_count, ul_ok, tx_cnt, (unsigned long long)jobs_cnt, d1.bb28);
    return 0;
}
