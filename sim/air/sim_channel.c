/* SPDX-License-Identifier: MIT */
/*
 * sim_channel.c — Deterministic 4-antenna complex baseband RF channel engine.
 *
 * Implements AWGN, Rician/Rayleigh multipath with Hann-windowed sinc fractional
 * delay (matching test/ar8030_burst_fade.c), SFO resampling, CFO + intra-burst
 * linear carrier sway, spatially coherent rank-1 co-channel interferer (ULA
 * half-wavelength steering), Rapp-like PA AM/AM compression, sparse phase spurs,
 * per-antenna DC offsets, TX->RX leakage during UL replies, and RFIC/FEM RX
 * gain attenuation coupled directly to s2_mmio_rfic_gain_byte() and RF_GPIO.
 */
#include "sim_channel.h"

#include <math.h>
#include <string.h>

#include "fpvos_l1c_lite.h"
#include "tg_fpvos_contract.h"
#include "../hal/s2_clock.h"
#include "../hal/s2_mmio.h"

#define SIM_CHAN_PI              3.14159265358979323846
#define SIM_CHAN_TWO_PI          (2.0 * SIM_CHAN_PI)
#define SIM_CHAN_ANTS            4u
#define SIM_CHAN_MAX_TAPS        8u

/* Nominal link-budget calibration points:
 *   - Air unit nominal TX power matches sim_air.h default (+14 dBm, 25 mW).
 *   - At 0 dB RFIC gain, ADC 12-bit RMS full scale (2048 counts) corresponds to -13 dBm,
 *     so at L1C's default +25 dB mid-range gain and 70 dB path loss (-56 dBm RX),
 *     mean I^2+Q^2 is ~66,500 (right near FPVOS_GAIN_TARGET = 50,000), while 40 dB path
 *     loss clips strongly and 95 dB path loss sits comfortably above the noise floor at +45 dB. */
#define SIM_CHAN_NOM_AIR_TX_DBM  14.0
#define SIM_CHAN_NOM_UL_TX_DBM   14.0
#define SIM_CHAN_ADC_FS_COUNTS   2048.0
#define SIM_CHAN_ADC_FS_0DB_DBM  (-13.0)
#define SIM_CHAN_DEFAULT_GAIN_DB 25.0
#define SIM_CHAN_LNA_BYP_DB      18.0
#define SIM_CHAN_CLIP_MIN        (-2048.0)
#define SIM_CHAN_CLIP_MAX        2047.0
#define SIM_CHAN_LEAK_MIN_DB     (-150.0)
#define SIM_CHAN_REF_BW_HZ       11200000.0

/* Hardware register addresses (aligned with sim/hal/s2_mmio.c) */
#define SIM_REG_DUMP_DMA_LEN     0x50020028u
#define SIM_REG_DUMP_DMA_BASE    0x5002002cu
#define SIM_REG_DUMP_DMA_STOP    0x50020038u
#define SIM_REG_RF_GPIO_BANK1    0x5200c814u
#define SIM_REG_RXDFE_LANE0_EN   0x520410a0u
#define SIM_REG_RXDFE_LANE_STEP  0x00001000u
#define SIM_REG_DOOR2_CTL        0x52110024u
#define SIM_REG_DOOR2_ADDR0      0x52110028u
#define SIM_REG_DOOR2_LEN0       0x5211002cu
#define SIM_REG_DOOR2_ARM        0x521100d0u

/* Tiled processing geometry (zero dynamic allocation, safe under small thread stacks) */
#define SIM_CHAN_TILE            4096u
#define SIM_CHAN_MP_TAPS         16
#define SIM_CHAN_MP_HALF         (SIM_CHAN_MP_TAPS / 2 - 1) /* 7 */
#define SIM_CHAN_SFO_TAPS        32
#define SIM_CHAN_SFO_HALF        (SIM_CHAN_SFO_TAPS / 2 - 1) /* 15 */
#define SIM_CHAN_MP_MARGIN       128u
#define SIM_CHAN_MAX_DELAY_SAMP  ((double)(SIM_CHAN_MP_MARGIN - (uint32_t)SIM_CHAN_MP_TAPS))
#define SIM_CHAN_TILE_PAD        (SIM_CHAN_TILE + 2u * SIM_CHAN_MP_MARGIN)

typedef struct {
    double re;
    double im;
} sim_cd;

typedef struct {
    double delay_samp;
    double hz;
    sim_cd gain[SIM_CHAN_ANTS];
    int    whole;
    double w[SIM_CHAN_MP_TAPS];
} sim_mp_tap;

typedef struct {
    bool     use_door2;
    bool     valid;
    uint32_t ant_mask;
    uint32_t n_active;
    uint32_t slot_ant[2];
    /* Door 2 */
    uint32_t d2_base[SIM_CHAN_ANTS];
    uint32_t d2_ring_words[SIM_CHAN_ANTS];
    uint32_t d2_cursor;
    uint32_t d2_wr_cnt;
    /* DUMP_DMA */
    uint32_t dma_base;
    uint32_t dma_len;
    uint32_t dma_off;
} sim_rx_sink;

typedef struct {
    bool            initialized;
    s2_board_t      board;
    sim_rf_params_t p;

    /* Separate deterministic xoshiro256** streams */
    uint64_t        seed;
    uint64_t        rng_noise[4];
    bool            has_spare_gauss;
    double          spare_gauss;

    /* Reference baseband timestamp for continuous CFO / Doppler phase */
    bool            origin_set;
    uint64_t        origin_bb64;

    /* Cached multipath realization & windowed-sinc FIR weights */
    sim_mp_tap      taps[SIM_CHAN_MAX_TAPS];
    uint32_t        tap_count;
    uint32_t        cached_tap_fs;
    bool            taps_dirty;

    /* Door 2 cursor sync against monotonic DOOR2_WR_CNT across stop/re-arm */
    bool            d2_synced;
    uint32_t        last_d2_arms;
    uint32_t        last_d2_wr_cnt;
    uint32_t        d2_wr0;
} sim_chan_state;

static sim_chan_state g_ch;

/* Fixed static scratch buffers (single-owner scheduler, zero heap leaks) */
static sim_cd      g_tile_src[SIM_CHAN_ANTS][SIM_CHAN_TILE_PAD];
static ar8030_ci16 g_tile_out[SIM_CHAN_ANTS][SIM_CHAN_TILE];
static uint8_t     g_dma_out[SIM_CHAN_TILE * 8u];

/* ---- Deterministic xoshiro256** PRNG (NO rand() / time()) ---- */

static uint64_t splitmix64(uint64_t *state)
{
    uint64_t z = (*state += 0x9e3779b97f4a7c15ULL);
    z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
    z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
    return z ^ (z >> 31);
}

static void rng_seed(uint64_t s[4], uint64_t seed)
{
    uint64_t sm = seed;
    s[0] = splitmix64(&sm);
    s[1] = splitmix64(&sm);
    s[2] = splitmix64(&sm);
    s[3] = splitmix64(&sm);
    if ((s[0] | s[1] | s[2] | s[3]) == 0ULL) {
        s[0] = 0x9e3779b97f4a7c15ULL;
    }
}

static inline uint64_t rotl64(uint64_t x, int k)
{
    return (x << k) | (x >> (64 - k));
}

static uint64_t rng_u64(uint64_t s[4])
{
    const uint64_t result = rotl64(s[1] * 5ULL, 7) * 9ULL;
    const uint64_t t = s[1] << 17;
    s[2] ^= s[0];
    s[3] ^= s[1];
    s[1] ^= s[2];
    s[0] ^= s[3];
    s[2] ^= t;
    s[3] = rotl64(s[3], 45);
    return result;
}

static double rng_uniform(uint64_t s[4])
{
    return (double)(rng_u64(s) >> 11) * (1.0 / 9007199254740992.0);
}

static double rng_gauss_noise(void)
{
    if (g_ch.has_spare_gauss) {
        g_ch.has_spare_gauss = false;
        return g_ch.spare_gauss;
    }
    double u1 = rng_uniform(g_ch.rng_noise);
    if (u1 < 1e-15) u1 = 1e-15;
    double u2 = rng_uniform(g_ch.rng_noise);
    double mag = sqrt(-2.0 * log(u1));
    double ang = SIM_CHAN_TWO_PI * u2;
    g_ch.spare_gauss = mag * sin(ang);
    g_ch.has_spare_gauss = true;
    return mag * cos(ang);
}

/* ---- Complex math helpers ---- */

static inline sim_cd cd_turn(double rad)
{
    return (sim_cd){ cos(rad), sin(rad) };
}

static inline sim_cd cd_mul(sim_cd a, sim_cd b)
{
    return (sim_cd){ a.re * b.re - a.im * b.im, a.re * b.im + a.im * b.re };
}

static inline double clamp_d(double v, double lo, double hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static inline double wrap_rad(double rad)
{
    double w = fmod(rad, SIM_CHAN_TWO_PI);
    return w;
}

static inline int16_t quant_clip12(double v)
{
    return (int16_t)lround(clamp_d(v, SIM_CHAN_CLIP_MIN, SIM_CHAN_CLIP_MAX));
}

static inline int8_t quant_clip8_from_12(int16_t v)
{
    int32_t s = (int32_t)v >> 4;
    if (s < -128) s = -128;
    if (s > 127)  s = 127;
    return (int8_t)s;
}

/* ---- RFIC / FEM gain lookup ---- */

static bool fem_pa_active(uint32_t b1)
{
    return (((b1 >> 2) & 0x07u) == 5u) || (((b1 >> 5) & 0x07u) == 5u);
}

static bool fem_lna_is_bypassed(s2_board_t board, uint32_t ant, uint32_t b1)
{
    /* Only evaluate LNA bypass when RX GPIO bank 1 holds an active RX pattern. */
    if (b1 == 0u || fem_pa_active(b1)) return false;

    /* G3 (zv902): ANT0=0x01/0x00, ANT1=0x02/0x00, ANT2=0x08/0x18, ANT3=0x40/0xc0.
     * N3 (zv300): ANT0=0x08/0x18, ANT1=0x40/0xc0, ANT2=0x01/0x00, ANT3=0x02/0x00. */
    uint32_t slot = (board == S2_BOARD_N3) ? (ant ^ 2u) : ant;
    switch (slot) {
    case 0u: return (b1 & 0x01u) == 0u;
    case 1u: return (b1 & 0x02u) == 0u;
    case 2u: return (b1 & 0x18u) == 0x18u;
    case 3u: return (b1 & 0xc0u) == 0xc0u;
    default: return false;
    }
}

static double rfic_total_rx_gain_db(uint32_t ant)
{
    uint8_t gb = s2_mmio_rfic_gain_byte((uint8_t)ant);
    double gain_db = SIM_CHAN_DEFAULT_GAIN_DB;
    if (gb != 0u) {
        for (uint32_t s = 0u; s < FPVOS_L1C_GAIN_STEPS; s++) {
            if (fpvos_l1c_gain_lut_byte(s) == gb) {
                gain_db = (double)(FPVOS_L1C_GAIN_DB_MAX - 2 * (int32_t)s);
                break;
            }
        }
    }
    uint32_t b1 = s2_mmio_on_read_shadow(SIM_REG_RF_GPIO_BANK1, NULL) & 0xffu;
    if (fem_lna_is_bypassed(g_ch.board, ant, b1)) {
        gain_db -= SIM_CHAN_LNA_BYP_DB;
    }
    return gain_db;
}

static double dbm_to_adc_rms(double p_dbm, double rfic_gain_db)
{
    double dbfs = (p_dbm + rfic_gain_db) - SIM_CHAN_ADC_FS_0DB_DBM;
    return SIM_CHAN_ADC_FS_COUNTS * pow(10.0, dbfs / 20.0);
}

/* ---- Multipath tap synthesis (matching test/ar8030_burst_fade.c) ---- */

static void rebuild_tap_weights(uint32_t sample_rate_hz)
{
    if (sample_rate_hz == 0u) return;
    double fs = (double)sample_rate_hz;
    for (uint32_t t = 0u; t < g_ch.tap_count; t++) {
        double delay_ns = g_ch.p.tap_delay_ns[t];
        if (delay_ns < 0.0) delay_ns = 0.0;
        double d = delay_ns * 1e-9 * fs;
        if (d > SIM_CHAN_MAX_DELAY_SAMP) d = SIM_CHAN_MAX_DELAY_SAMP;
        g_ch.taps[t].delay_samp = d;
        g_ch.taps[t].whole = (int)floor(d);
        double part = d - (double)g_ch.taps[t].whole;
        double wsum = 0.0;
        for (int k = 0; k < SIM_CHAN_MP_TAPS; k++) {
            double at = (double)(k - SIM_CHAN_MP_HALF) - part;
            double sinc = (fabs(at) < 1e-9) ? 1.0 : sin(SIM_CHAN_PI * at) / (SIM_CHAN_PI * at);
            double win = 0.5 + 0.5 * cos(SIM_CHAN_TWO_PI * at / (double)SIM_CHAN_MP_TAPS);
            double wt = sinc * win;
            g_ch.taps[t].w[k] = wt;
            wsum += wt;
        }
        if (fabs(wsum) > 1e-9) {
            for (int k = 0; k < SIM_CHAN_MP_TAPS; k++) g_ch.taps[t].w[k] /= wsum;
        }
    }
    g_ch.cached_tap_fs = sample_rate_hz;
}

static void rebuild_taps(uint32_t sample_rate_hz)
{
    uint32_t n = g_ch.p.n_taps;
    if (n > SIM_CHAN_MAX_TAPS) n = SIM_CHAN_MAX_TAPS;
    g_ch.tap_count = n;
    if (n == 0u) {
        g_ch.cached_tap_fs = sample_rate_hz;
        g_ch.taps_dirty = false;
        return;
    }

    /* Dedicated RNG stream so updating CFO/interferer never disturbs tap realization. */
    uint64_t rng_tap[4];
    rng_seed(rng_tap, g_ch.seed ^ 0x517cc1b727220a95ULL);

    double p_lin[SIM_CHAN_MAX_TAPS];
    double p_sum = 0.0;
    for (uint32_t t = 0u; t < n; t++) {
        p_lin[t] = pow(10.0, g_ch.p.tap_power_db[t] / 10.0);
        if (p_lin[t] < 0.0 || !isfinite(p_lin[t])) p_lin[t] = 0.0;
        p_sum += p_lin[t];
    }
    if (p_sum <= 0.0) {
        p_lin[0] = 1.0;
        for (uint32_t t = 1u; t < n; t++) p_lin[t] = 0.0;
        p_sum = 1.0;
    }

    for (uint32_t t = 0u; t < n; t++) {
        double mag = sqrt(p_lin[t] / p_sum);
        double ang_d = SIM_CHAN_TWO_PI * rng_uniform(rng_tap);
        g_ch.taps[t].hz = g_ch.p.doppler_hz * cos(ang_d);
        for (uint32_t a = 0u; a < SIM_CHAN_ANTS; a++) {
            sim_cd c = cd_turn(SIM_CHAN_TWO_PI * rng_uniform(rng_tap));
            g_ch.taps[t].gain[a] = (sim_cd){ c.re * mag, c.im * mag };
        }
    }

    rebuild_tap_weights(sample_rate_hz);
    g_ch.taps_dirty = false;
}

static bool tap_params_changed(const sim_rf_params_t *a, const sim_rf_params_t *b)
{
    uint32_t na = (a->n_taps > SIM_CHAN_MAX_TAPS) ? SIM_CHAN_MAX_TAPS : a->n_taps;
    uint32_t nb = (b->n_taps > SIM_CHAN_MAX_TAPS) ? SIM_CHAN_MAX_TAPS : b->n_taps;
    if (na != nb) return true;
    if (a->doppler_hz != b->doppler_hz) return true;
    for (uint32_t t = 0u; t < na; t++) {
        if (a->tap_delay_ns[t] != b->tap_delay_ns[t]) return true;
        if (a->tap_power_db[t] != b->tap_power_db[t]) return true;
    }
    return false;
}

/* ---- Door 2 / DUMP_DMA sink resolution & ring write helpers ---- */

static bool read_l1c_mbox(struct fpvos_l1c_mbox *mb)
{
    memset(mb, 0, sizeof(*mb));
    return s2_bus_read(FPVOS_L1C_MBOX_GLOBAL, mb, sizeof(*mb)) == 0;
}

static bool is_valid_shm_range(uint32_t base, uint32_t len_bytes)
{
    if (len_bytes == 0u || base < S2_SHARERAM_BASE) return false;
    uint64_t end = (uint64_t)base + (uint64_t)len_bytes;
    return end <= ((uint64_t)S2_SHARERAM_BASE + (uint64_t)S2_SHARERAM_SIZE);
}

static bool resolve_rx_sink(sim_rx_sink *out)
{
    memset(out, 0, sizeof(*out));
    struct fpvos_l1c_mbox mb;
    bool have_mb = read_l1c_mbox(&mb);

    uint32_t d2_arm = s2_mmio_on_read_shadow(SIM_REG_DOOR2_ARM, NULL);
    if ((d2_arm & 1u) != 0u) {
        out->use_door2 = true;
        uint32_t ctl = s2_mmio_on_read_shadow(SIM_REG_DOOR2_CTL, NULL);
        out->ant_mask = (ctl >> 4) & 0x0fu;
        if (out->ant_mask == 0u) out->ant_mask = 0x0fu;
        for (uint32_t l = 0u; l < SIM_CHAN_ANTS; l++) {
            uint32_t wa = s2_mmio_on_read_shadow(SIM_REG_DOOR2_ADDR0 + 8u * l, NULL);
            uint32_t rw = s2_mmio_on_read_shadow(SIM_REG_DOOR2_LEN0 + 8u * l, NULL);
            out->d2_base[l] = wa ? (wa << 2)
                                 : ((uint32_t)TG_S2DSP_IQ_RING_BASE + l * FPVOS_L1C_DOOR2_LANE_STRIDE);
            if (rw == 0u) rw = FPVOS_L1C_DOOR2_RING_WORDS;
            if (rw > (FPVOS_L1C_DOOR2_LANE_STRIDE / 4u)) {
                rw = FPVOS_L1C_DOOR2_RING_LONG;
            }
            out->d2_ring_words[l] = rw;
            if (!is_valid_shm_range(out->d2_base[l], rw * 4u)) return false;
        }

        uint32_t arms = s2_mmio_stats()->door2_arms;
        uint32_t wr_cnt = s2_mmio_door2_wr_cnt();
        uint32_t rw0 = out->d2_ring_words[0];
        if (!g_ch.d2_synced || arms != g_ch.last_d2_arms) {
            if (have_mb && mb.door2_en != 0u &&
                (uint32_t)(wr_cnt - mb.door2_wr0) < rw0 &&
                (!g_ch.d2_synced || (int32_t)(mb.door2_wr0 - g_ch.last_d2_wr_cnt) >= 0)) {
                g_ch.d2_wr0 = mb.door2_wr0;
            } else {
                g_ch.d2_wr0 = wr_cnt;
            }
            g_ch.last_d2_arms = arms;
            g_ch.d2_synced = true;
        }
        out->d2_wr_cnt = wr_cnt;
        out->d2_cursor = (uint32_t)(wr_cnt - g_ch.d2_wr0) % rw0;
        out->n_active = SIM_CHAN_ANTS;
        out->valid = true;
        return true;
    }

    uint32_t dma_stop = s2_mmio_on_read_shadow(SIM_REG_DUMP_DMA_STOP, NULL);
    uint32_t dma_len  = s2_mmio_on_read_shadow(SIM_REG_DUMP_DMA_LEN, NULL);
    uint32_t dma_base = s2_mmio_on_read_shadow(SIM_REG_DUMP_DMA_BASE, NULL);
    if (dma_stop != 0u || dma_len < 8u || dma_base == 0u) return false;
    if (!s2_sim_is_dma_addr(dma_base) || !s2_sim_is_dma_addr(dma_base + dma_len - 1u)) {
        return false;
    }

    uint32_t mask = (have_mb ? (mb.ant_mask & 0x0fu) : 0u);
    if (mask == 0u) {
        for (uint32_t l = 0u; l < SIM_CHAN_ANTS; l++) {
            if (s2_mmio_on_read_shadow(SIM_REG_RXDFE_LANE0_EN + l * SIM_REG_RXDFE_LANE_STEP, NULL) & 1u) {
                mask |= (1u << l);
            }
        }
    }
    if (mask == 0u) mask = 0x03u;

    out->use_door2 = false;
    out->ant_mask  = mask;
    out->dma_base  = dma_base;
    out->dma_len   = dma_len;
    uint32_t wr_ptr = s2_mmio_dump_dma_wr_ptr();
    if (wr_ptr >= dma_base && wr_ptr < dma_base + dma_len) {
        out->dma_off = (wr_ptr - dma_base) % dma_len;
    } else {
        out->dma_off = 0u;
    }
    for (uint32_t a = 0u; a < SIM_CHAN_ANTS; a++) {
        if (mask & (1u << a)) {
            if (out->n_active < 2u) out->slot_ant[out->n_active] = a;
            out->n_active++;
        }
    }
    out->valid = true;
    return true;
}

static void write_tile_to_sink(sim_rx_sink *sink, uint32_t n)
{
    if (n == 0u || !sink->valid) return;

    if (sink->use_door2) {
        for (uint32_t l = 0u; l < SIM_CHAN_ANTS; l++) {
            if (!(sink->ant_mask & (1u << l))) continue;
            uint32_t rw = sink->d2_ring_words[l];
            uint32_t pos = sink->d2_cursor % rw;
            uint32_t rem = n;
            uint32_t src_off = 0u;
            while (rem > 0u) {
                uint32_t chunk = rw - pos;
                if (chunk > rem) chunk = rem;
                (void)s2_bus_write(sink->d2_base[l] + pos * 4u,
                                   &g_tile_out[l][src_off],
                                   (size_t)chunk * sizeof(ar8030_ci16));
                src_off += chunk;
                rem -= chunk;
                pos = (pos + chunk) % rw;
            }
        }
        sink->d2_cursor = (sink->d2_cursor + n) % sink->d2_ring_words[0];
        return;
    }

    /* DUMP_DMA 8-byte/sample interleaved packing (matching rxdfe.c / sim_dsp.c) */
    if (sink->n_active > 2u) {
        for (uint32_t i = 0u; i < n; i++) {
            int8_t *dst = (int8_t *)(void *)(g_dma_out + i * 8u);
            for (uint32_t a = 0u; a < SIM_CHAN_ANTS; a++) {
                if (sink->ant_mask & (1u << a)) {
                    dst[2u * a]      = quant_clip8_from_12(g_tile_out[a][i].i);
                    dst[2u * a + 1u] = quant_clip8_from_12(g_tile_out[a][i].q);
                } else {
                    dst[2u * a]      = 0;
                    dst[2u * a + 1u] = 0;
                }
            }
        }
    } else {
        uint32_t a0 = sink->slot_ant[0];
        uint32_t a1 = (sink->n_active >= 2u) ? sink->slot_ant[1] : a0;
        for (uint32_t i = 0u; i < n; i++) {
            int16_t *dst = (int16_t *)(void *)(g_dma_out + i * 8u);
            dst[0] = g_tile_out[a0][i].i;
            dst[1] = g_tile_out[a0][i].q;
            if (sink->n_active >= 2u) {
                dst[2] = g_tile_out[a1][i].i;
                dst[3] = g_tile_out[a1][i].q;
            } else {
                dst[2] = 0;
                dst[3] = 0;
            }
        }
    }

    uint32_t bytes_rem = n * 8u;
    uint32_t byte_off = 0u;
    uint32_t pos = sink->dma_off % sink->dma_len;
    while (bytes_rem > 0u) {
        uint32_t chunk = sink->dma_len - pos;
        if (chunk > bytes_rem) chunk = bytes_rem;
        (void)s2_bus_write(sink->dma_base + pos, g_dma_out + byte_off, chunk);
        byte_off += chunk;
        bytes_rem -= chunk;
        pos = (pos + chunk) % sink->dma_len;
    }
    sink->dma_off = pos;
}

static void commit_sink(const sim_rx_sink *sink, uint32_t n_samples)
{
    if (!sink->valid || n_samples == 0u) return;
    if (sink->use_door2) {
        s2_mmio_door2_commit_samples(n_samples);
        g_ch.last_d2_wr_cnt = s2_mmio_door2_wr_cnt();
    } else {
        s2_mmio_dump_dma_commit_bytes(n_samples * 8u);
    }
}

/* ---- Signal analysis & PA AM/AM compression ---- */

static double compute_active_mean_pwr(const ar8030_ci16 *iq, uint32_t len)
{
    if (!iq || len == 0u) return 0.0;
    double peak = 0.0;
    for (uint32_t i = 0u; i < len; i++) {
        double p = (double)iq[i].i * (double)iq[i].i + (double)iq[i].q * (double)iq[i].q;
        if (p > peak) peak = p;
    }
    if (peak <= 0.0) return 0.0;
    double thr = peak * 1e-4;
    double sum = 0.0;
    uint32_t cnt = 0u;
    for (uint32_t i = 0u; i < len; i++) {
        double p = (double)iq[i].i * (double)iq[i].i + (double)iq[i].q * (double)iq[i].q;
        if (p >= thr) {
            sum += p;
            cnt++;
        }
    }
    return (cnt > 0u) ? (sum / (double)cnt) : 0.0;
}

static double compute_pa_renorm(const ar8030_ci16 *iq, uint32_t len, double mean_p, double k)
{
    if (k <= 0.0 || mean_p <= 0.0 || !iq || len == 0u) return 1.0;
    double thr = mean_p * 1e-3;
    double in_sum = 0.0;
    double out_sum = 0.0;
    for (uint32_t i = 0u; i < len; i++) {
        double p = (double)iq[i].i * (double)iq[i].i + (double)iq[i].q * (double)iq[i].q;
        if (p >= thr) {
            double u = p / mean_p;
            in_sum += p;
            out_sum += p / (1.0 + k * u);
        }
    }
    return (out_sum > 0.0) ? sqrt(in_sum / out_sum) : 1.0;
}

static inline sim_cd eval_air_sample(const ar8030_ci16 *iq, uint32_t len, int64_t idx,
                                     double norm_scale, double mean_p, double pa_k, double pa_renorm)
{
    if (!iq || idx < 0 || idx >= (int64_t)len) return (sim_cd){ 0.0, 0.0 };
    double re = (double)iq[idx].i;
    double im = (double)iq[idx].q;
    double g = norm_scale;
    if (pa_k > 0.0 && mean_p > 0.0) {
        double u = (re * re + im * im) / mean_p;
        g *= pa_renorm / sqrt(1.0 + pa_k * u);
    }
    return (sim_cd){ re * g, im * g };
}

/* ---- Core RF impairment & antenna mixing engine ---- */

typedef struct {
    uint64_t start_bb64;
    uint32_t n_samples;
    uint32_t sample_rate_hz;
    uint32_t air_rate_hz;
    bool     has_signal;
    bool     goggle_tx_active;
    bool     replay_mode;
    /* Per-antenna scales */
    double   sig_scale[SIM_CHAN_ANTS];
    double   noise_sigma[SIM_CHAN_ANTS];
    double   int_scale[SIM_CHAN_ANTS];
    sim_cd   int_steer[SIM_CHAN_ANTS];
    double   leak_sigma[SIM_CHAN_ANTS];
    /* Spur frequencies (rad/sample at sample_rate_hz) and amplitudes */
    bool     spur_on[2];
    double   spur_w[2];
    double   spur_amp[2];
    double   spur_phi[2];
    /* Timing / frequency */
    double   t0_sec;
    double   cfo_hz;
    double   sway_hz_per_s;
    double   srate;
    double   bw_scale;
    bool     need_resample;
    bool     need_multipath;
    bool     need_cfo;
    bool     need_dyn_rot;
} sim_burst_ctx;

static void prepare_burst_ctx(sim_burst_ctx *ctx, uint64_t start_bb64, uint32_t n_samples,
                              uint32_t sample_rate_hz, uint32_t air_rate_hz,
                              bool has_signal, bool goggle_tx_active,
                              bool replay_mode, double replay_rms)
{
    memset(ctx, 0, sizeof(*ctx));
    ctx->start_bb64       = start_bb64;
    ctx->n_samples        = n_samples;
    ctx->sample_rate_hz   = sample_rate_hz;
    ctx->air_rate_hz      = air_rate_hz ? air_rate_hz : sample_rate_hz;
    ctx->has_signal       = has_signal;
    ctx->goggle_tx_active = goggle_tx_active;
    ctx->replay_mode      = replay_mode;

    if (!g_ch.origin_set) {
        g_ch.origin_bb64 = start_bb64;
        g_ch.origin_set = true;
    }
    if (g_ch.taps_dirty) {
        rebuild_taps(sample_rate_hz);
    } else if (g_ch.cached_tap_fs != sample_rate_hz) {
        rebuild_tap_weights(sample_rate_hz);
    }

    ctx->t0_sec = (double)((int64_t)(start_bb64 - g_ch.origin_bb64)) / (double)S2_CLK_BB_HZ;
    ctx->cfo_hz = (double)g_ch.p.cfo_hz;
    ctx->sway_hz_per_s = (double)g_ch.p.sway_hz_per_ms * 1000.0;

    double ratio = (double)ctx->air_rate_hz / (double)sample_rate_hz;
    ctx->srate = ratio * (1.0 + (double)g_ch.p.sfo_ppm * 1e-6);
    ctx->bw_scale = (ctx->air_rate_hz > sample_rate_hz)
                  ? ((double)sample_rate_hz / (double)ctx->air_rate_hz)
                  : 1.0;
    ctx->need_resample = (ctx->air_rate_hz != sample_rate_hz) || (g_ch.p.sfo_ppm != 0);
    ctx->need_multipath = (g_ch.tap_count > 0u);

    /* Sparse phase spur frequencies tied to AR8030 subcarrier spacing */
    double fft_len = (ctx->air_rate_hz >= 20000000u) ? 2048.0
                   : (ctx->air_rate_hz >= 10000000u) ? 1024.0
                   : 512.0;
    for (int s = 0; s < 2; s++) {
        if (g_ch.p.spur_lag[s] > 0u && g_ch.p.spur_dbc[s] > -120.0) {
            double f_spur = (double)g_ch.p.spur_lag[s] * (double)ctx->air_rate_hz / fft_len;
            double amp = pow(10.0, g_ch.p.spur_dbc[s] / 20.0);
            if (amp > 1.0) amp = 1.0;
            ctx->spur_on[s]  = true;
            ctx->spur_w[s]   = SIM_CHAN_TWO_PI * f_spur / (double)sample_rate_hz;
            ctx->spur_amp[s] = amp;
            ctx->spur_phi[s] = (s == 0) ? 0.37 : 1.91; /* deterministic distinct phases */
        }
    }

    ctx->need_dyn_rot = (g_ch.p.sway_hz_per_ms != 0) || ctx->spur_on[0] || ctx->spur_on[1];
    ctx->need_cfo = (g_ch.p.cfo_hz != 0) || ctx->need_dyn_rot;

    double rx_nom_dbm = SIM_CHAN_NOM_AIR_TX_DBM - g_ch.p.path_loss_db;
    bool leak_on = goggle_tx_active &&
                   g_ch.p.tx_rx_leakage_db < 0.0 &&
                   g_ch.p.tx_rx_leakage_db > SIM_CHAN_LEAK_MIN_DB;
    double leak_dbm = SIM_CHAN_NOM_UL_TX_DBM + g_ch.p.tx_rx_leakage_db;
    double ula_sin = sin(g_ch.p.interferer_aoa_rad);

    for (uint32_t a = 0u; a < SIM_CHAN_ANTS; a++) {
        double rfic_db = rfic_total_rx_gain_db(a);
        double ant_db  = g_ch.p.rx_ant_gain_db[a];
        if (replay_mode) {
            double ant_lin = pow(10.0, ant_db / 20.0);
            ctx->sig_scale[a] = ant_lin;
            if (replay_rms > 0.0) {
                double n_rms = replay_rms * ant_lin * pow(10.0, (g_ch.p.noise_floor_dbm - rx_nom_dbm) / 20.0);
                ctx->noise_sigma[a] = n_rms / sqrt(2.0);
                if (g_ch.p.interferer_on) {
                    double i_rms = replay_rms * ant_lin * pow(10.0, -g_ch.p.interferer_sir_db / 20.0);
                    ctx->int_scale[a] = i_rms / sqrt(2.0);
                }
            } else {
                double n_rms = dbm_to_adc_rms(g_ch.p.noise_floor_dbm, rfic_db);
                ctx->noise_sigma[a] = n_rms / sqrt(2.0);
                if (g_ch.p.interferer_on) {
                    double i_dbm = rx_nom_dbm + ant_db - g_ch.p.interferer_sir_db;
                    ctx->int_scale[a] = dbm_to_adc_rms(i_dbm, rfic_db) / sqrt(2.0);
                }
            }
        } else {
            ctx->sig_scale[a]   = dbm_to_adc_rms(rx_nom_dbm + ant_db, rfic_db);
            ctx->noise_sigma[a] = dbm_to_adc_rms(g_ch.p.noise_floor_dbm, rfic_db) / sqrt(2.0);
            if (g_ch.p.interferer_on) {
                double i_dbm = rx_nom_dbm + ant_db - g_ch.p.interferer_sir_db;
                ctx->int_scale[a] = dbm_to_adc_rms(i_dbm, rfic_db) / sqrt(2.0);
            }
        }
        if (g_ch.p.interferer_on) {
            ctx->int_steer[a] = cd_turn(SIM_CHAN_PI * (double)a * ula_sin);
        }
        if (leak_on) {
            ctx->leak_sigma[a] = dbm_to_adc_rms(leak_dbm, rfic_db) / sqrt(2.0);
        }
    }
}

static sim_cd eval_resampled_sample(const ar8030_ci16 *iq, uint32_t air_len,
                                    double norm_scale, double mean_p, double pa_k, double pa_renorm,
                                    int64_t n_global, double srate, double bw_scale)
{
    double pos = (double)n_global * srate;
    int64_t base = (int64_t)floor(pos);
    double frac = pos - (double)base;
    double re = 0.0, im = 0.0, wsum = 0.0;
    for (int k = -SIM_CHAN_SFO_HALF; k <= SIM_CHAN_SFO_HALF + 1; k++) {
        double dx = (double)k - frac;
        double arg = dx * bw_scale;
        double sinc = (fabs(arg) < 1e-9) ? 1.0 : sin(SIM_CHAN_PI * arg) / (SIM_CHAN_PI * arg);
        double win = 0.5 + 0.5 * cos(SIM_CHAN_TWO_PI * dx / (double)SIM_CHAN_SFO_TAPS);
        double wt = sinc * win;
        wsum += wt;
        sim_cd s = eval_air_sample(iq, air_len, base + (int64_t)k, norm_scale, mean_p, pa_k, pa_renorm);
        re += wt * s.re;
        im += wt * s.im;
    }
    if (fabs(wsum) > 1e-9) {
        re /= wsum;
        im /= wsum;
    }
    return (sim_cd){ re, im };
}

static void render_tile_samples(const sim_burst_ctx *ctx, uint32_t n_base, uint32_t tile_len,
                                bool per_ant_src)
{
    double fs = (double)ctx->sample_rate_hz;
    sim_cd tap_cur[SIM_CHAN_MAX_TAPS][SIM_CHAN_ANTS];
    sim_cd tap_step[SIM_CHAN_MAX_TAPS];
    if (ctx->has_signal && ctx->need_multipath) {
        double t_tile = ctx->t0_sec + (double)n_base / fs;
        for (uint32_t t = 0u; t < g_ch.tap_count; t++) {
            double phi = wrap_rad(SIM_CHAN_TWO_PI * g_ch.taps[t].hz * t_tile);
            sim_cd rot_t = cd_turn(phi);
            tap_step[t] = cd_turn(SIM_CHAN_TWO_PI * g_ch.taps[t].hz / fs);
            for (uint32_t a = 0u; a < SIM_CHAN_ANTS; a++) {
                tap_cur[t][a] = cd_mul(g_ch.taps[t].gain[a], rot_t);
            }
        }
    }

    sim_cd cfo_rot = { 1.0, 0.0 };
    sim_cd cfo_step = { 1.0, 0.0 };
    if (ctx->has_signal && ctx->need_cfo && !ctx->need_dyn_rot) {
        double t_tile = ctx->t0_sec + (double)n_base / fs;
        cfo_rot = cd_turn(wrap_rad(SIM_CHAN_TWO_PI * ctx->cfo_hz * t_tile));
        cfo_step = cd_turn(SIM_CHAN_TWO_PI * ctx->cfo_hz / fs);
    }

    double base_cfo_phi = wrap_rad(SIM_CHAN_TWO_PI * ctx->cfo_hz * ctx->t0_sec);

    for (uint32_t i = 0u; i < tile_len; i++) {
        uint32_t n_abs = n_base + i;
        sim_cd rot = { 1.0, 0.0 };
        if (ctx->has_signal && ctx->need_cfo) {
            if (ctx->need_dyn_rot) {
                double t_b = (double)n_abs / fs;
                double phi = base_cfo_phi + SIM_CHAN_TWO_PI * (ctx->cfo_hz * t_b + 0.5 * ctx->sway_hz_per_s * t_b * t_b);
                if (ctx->spur_on[0]) {
                    phi += 2.0 * ctx->spur_amp[0] * cos(ctx->spur_w[0] * (double)n_abs + ctx->spur_phi[0]);
                }
                if (ctx->spur_on[1]) {
                    phi += 2.0 * ctx->spur_amp[1] * cos(ctx->spur_w[1] * (double)n_abs + ctx->spur_phi[1]);
                }
                rot = cd_turn(wrap_rad(phi));
            } else {
                rot = cfo_rot;
                cfo_rot = cd_mul(cfo_rot, cfo_step);
            }
        }

        sim_cd z_int = { 0.0, 0.0 };
        if (g_ch.p.interferer_on) {
            z_int.re = rng_gauss_noise();
            z_int.im = rng_gauss_noise();
        }

        for (uint32_t a = 0u; a < SIM_CHAN_ANTS; a++) {
            double re = 0.0, im = 0.0;

            if (ctx->has_signal) {
                sim_cd sig = { 0.0, 0.0 };
                uint32_t src_a = per_ant_src ? a : 0u;
                if (ctx->need_multipath) {
                    for (uint32_t t = 0u; t < g_ch.tap_count; t++) {
                        int base_idx = (int)SIM_CHAN_MP_MARGIN + (int)i - g_ch.taps[t].whole;
                        double tre = 0.0, tim = 0.0;
                        for (int k = 0; k < SIM_CHAN_MP_TAPS; k++) {
                            int idx = base_idx - (k - SIM_CHAN_MP_HALF);
                            double wt = g_ch.taps[t].w[k];
                            tre += wt * g_tile_src[src_a][idx].re;
                            tim += wt * g_tile_src[src_a][idx].im;
                        }
                        sim_cd g = tap_cur[t][a];
                        sig.re += tre * g.re - tim * g.im;
                        sig.im += tre * g.im + tim * g.re;
                        tap_cur[t][a] = cd_mul(g, tap_step[t]);
                    }
                } else {
                    sig = g_tile_src[src_a][SIM_CHAN_MP_MARGIN + i];
                }
                sig = cd_mul(sig, rot);
                re += sig.re * ctx->sig_scale[a];
                im += sig.im * ctx->sig_scale[a];
            }

            if (g_ch.p.interferer_on) {
                sim_cd iv = cd_mul(z_int, ctx->int_steer[a]);
                re += iv.re * ctx->int_scale[a];
                im += iv.im * ctx->int_scale[a];
            }

            if (ctx->leak_sigma[a] > 0.0) {
                re += rng_gauss_noise() * ctx->leak_sigma[a];
                im += rng_gauss_noise() * ctx->leak_sigma[a];
            }

            if (ctx->noise_sigma[a] > 0.0) {
                re += rng_gauss_noise() * ctx->noise_sigma[a];
                im += rng_gauss_noise() * ctx->noise_sigma[a];
            }

            re += (double)g_ch.p.dc_offset_i[a];
            im += (double)g_ch.p.dc_offset_q[a];

            g_tile_out[a][i].i = quant_clip12(re);
            g_tile_out[a][i].q = quant_clip12(im);
        }
    }
}

/* ---- Public API ---- */

int sim_chan_init(uint64_t seed, s2_board_t board, const sim_rf_params_t *p)
{
    if (!p) return -1;
    memset(&g_ch, 0, sizeof(g_ch));
    g_ch.initialized = true;
    g_ch.board       = board;
    g_ch.seed        = seed;
    g_ch.p           = *p;
    if (g_ch.p.n_taps > SIM_CHAN_MAX_TAPS) g_ch.p.n_taps = SIM_CHAN_MAX_TAPS;
    rng_seed(g_ch.rng_noise, seed);
    g_ch.has_spare_gauss = false;
    g_ch.origin_set      = false;
    g_ch.taps_dirty      = true;
    g_ch.d2_synced       = false;
    return 0;
}

void sim_chan_update(const sim_rf_params_t *p)
{
    if (!p) return;
    if (!g_ch.initialized) {
        (void)sim_chan_init(1ULL, S2_BOARD_G3, p);
        return;
    }
    if (tap_params_changed(&g_ch.p, p)) {
        g_ch.taps_dirty = true;
    }
    g_ch.p = *p;
    if (g_ch.p.n_taps > SIM_CHAN_MAX_TAPS) g_ch.p.n_taps = SIM_CHAN_MAX_TAPS;
}

static void set_level(sim_chan_burst_t *b)
{
    b->mean_p    = compute_active_mean_pwr(b->iq, b->n_samples);
    b->pa_renorm = compute_pa_renorm(b->iq, b->n_samples, b->mean_p, g_ch.p.pa_compression_k);
}

/* `n_samples` from sample `from` of the burst on, counted at the goggles' rate. No level: nothing but noise */
static void push_dl(const sim_chan_burst_t *b, uint32_t from, uint32_t n_samples,
                    uint32_t sample_rate_hz, bool goggle_tx_active)
{
    sim_rx_sink sink;
    if (!resolve_rx_sink(&sink)) return;

    const bool has_signal = b->mean_p > 0.0;
    const double norm_scale = has_signal ? 1.0 / sqrt(b->mean_p) : 0.0;

    sim_burst_ctx ctx;
    prepare_burst_ctx(&ctx, b->start_bb64, from + n_samples, sample_rate_hz, b->rate_hz,
                      has_signal, goggle_tx_active, false, 0.0);

    for (uint32_t done = 0u; done < n_samples; done += SIM_CHAN_TILE) {
        const uint32_t n_base = from + done;
        uint32_t tile_len = n_samples - done;
        if (tile_len > SIM_CHAN_TILE) tile_len = SIM_CHAN_TILE;

        if (ctx.has_signal) {
            uint32_t fill_len = tile_len + 2u * SIM_CHAN_MP_MARGIN;
            for (uint32_t j = 0u; j < fill_len; j++) {
                int64_t n_global = (int64_t)n_base + (int64_t)j - (int64_t)SIM_CHAN_MP_MARGIN;
                if (ctx.need_resample) {
                    g_tile_src[0][j] = eval_resampled_sample(
                        b->iq, b->n_samples, norm_scale, b->mean_p, g_ch.p.pa_compression_k, b->pa_renorm,
                        n_global, ctx.srate, ctx.bw_scale);
                } else {
                    g_tile_src[0][j] = eval_air_sample(
                        b->iq, b->n_samples, n_global, norm_scale, b->mean_p,
                        g_ch.p.pa_compression_k, b->pa_renorm);
                }
            }
        }

        render_tile_samples(&ctx, n_base, tile_len, false);
        write_tile_to_sink(&sink, tile_len);
    }

    commit_sink(&sink, n_samples);
}

void sim_chan_push_dl_samples(uint64_t start_bb64, uint32_t n_samples,
                              uint32_t sample_rate_hz,
                              const ar8030_ci16 *air_iq, uint32_t air_rate_hz,
                              bool air_active, bool goggle_tx_active)
{
    if (!g_ch.initialized || n_samples == 0u || sample_rate_hz == 0u) return;

    uint32_t eff_air_rate = air_rate_hz ? air_rate_hz : sample_rate_hz;
    sim_chan_burst_t b = { .iq = air_iq, .rate_hz = eff_air_rate, .start_bb64 = start_bb64 };
    b.n_samples = (eff_air_rate == sample_rate_hz)
                ? n_samples
                : (uint32_t)ceil((double)n_samples * (double)eff_air_rate / (double)sample_rate_hz);
    if (air_active) set_level(&b);

    push_dl(&b, 0u, n_samples, sample_rate_hz, goggle_tx_active);
}

void sim_chan_burst_begin(sim_chan_burst_t *b, uint64_t start_bb64, const ar8030_ci16 *iq,
                          uint32_t n_samples, uint32_t rate_hz)
{
    *b = (sim_chan_burst_t){ .iq = iq, .n_samples = n_samples, .rate_hz = rate_hz, .start_bb64 = start_bb64 };
    set_level(b);
}

void sim_chan_push_dl_piece(const sim_chan_burst_t *b, uint32_t from, uint32_t n_samples,
                            bool goggle_tx_active)
{
    if (!g_ch.initialized || n_samples == 0u || b->rate_hz == 0u) return;
    push_dl(b, from, n_samples, b->rate_hz, goggle_tx_active);
}

void sim_chan_replay_iq(uint64_t start_bb64, uint32_t n_samples,
                        uint32_t sample_rate_hz,
                        const ar8030_ci16 *const iq_per_ant[4],
                        bool apply_rf_impairments)
{
    if (!g_ch.initialized || n_samples == 0u || sample_rate_hz == 0u || !iq_per_ant) return;

    sim_rx_sink sink;
    if (!resolve_rx_sink(&sink)) return;

    if (!apply_rf_impairments) {
        for (uint32_t n_base = 0u; n_base < n_samples; n_base += SIM_CHAN_TILE) {
            uint32_t tile_len = n_samples - n_base;
            if (tile_len > SIM_CHAN_TILE) tile_len = SIM_CHAN_TILE;
            for (uint32_t a = 0u; a < SIM_CHAN_ANTS; a++) {
                if (iq_per_ant[a]) {
                    memcpy(g_tile_out[a], iq_per_ant[a] + n_base,
                           (size_t)tile_len * sizeof(ar8030_ci16));
                } else {
                    memset(g_tile_out[a], 0, (size_t)tile_len * sizeof(ar8030_ci16));
                }
            }
            write_tile_to_sink(&sink, tile_len);
        }
        commit_sink(&sink, n_samples);
        return;
    }

    double p_sum = 0.0;
    uint32_t p_cnt = 0u;
    double mean_p_ant[SIM_CHAN_ANTS] = { 0.0, 0.0, 0.0, 0.0 };
    double renorm_ant[SIM_CHAN_ANTS] = { 1.0, 1.0, 1.0, 1.0 };
    for (uint32_t a = 0u; a < SIM_CHAN_ANTS; a++) {
        if (!iq_per_ant[a]) continue;
        mean_p_ant[a] = compute_active_mean_pwr(iq_per_ant[a], n_samples);
        if (mean_p_ant[a] > 0.0) {
            p_sum += mean_p_ant[a];
            p_cnt++;
            renorm_ant[a] = compute_pa_renorm(iq_per_ant[a], n_samples, mean_p_ant[a],
                                              g_ch.p.pa_compression_k);
        }
    }
    double replay_rms = (p_cnt > 0u) ? sqrt(p_sum / (double)p_cnt) : 0.0;

    sim_burst_ctx ctx;
    prepare_burst_ctx(&ctx, start_bb64, n_samples, sample_rate_hz, sample_rate_hz,
                      p_cnt > 0u, false, true, replay_rms);

    for (uint32_t n_base = 0u; n_base < n_samples; n_base += SIM_CHAN_TILE) {
        uint32_t tile_len = n_samples - n_base;
        if (tile_len > SIM_CHAN_TILE) tile_len = SIM_CHAN_TILE;

        if (ctx.has_signal) {
            uint32_t fill_len = tile_len + 2u * SIM_CHAN_MP_MARGIN;
            for (uint32_t a = 0u; a < SIM_CHAN_ANTS; a++) {
                if (!iq_per_ant[a]) {
                    memset(g_tile_src[a], 0, (size_t)fill_len * sizeof(sim_cd));
                    continue;
                }
                for (uint32_t j = 0u; j < fill_len; j++) {
                    int64_t n_global = (int64_t)n_base + (int64_t)j - (int64_t)SIM_CHAN_MP_MARGIN;
                    if (ctx.need_resample) {
                        g_tile_src[a][j] = eval_resampled_sample(
                            iq_per_ant[a], n_samples, 1.0, mean_p_ant[a],
                            g_ch.p.pa_compression_k, renorm_ant[a],
                            n_global, ctx.srate, ctx.bw_scale);
                    } else {
                        g_tile_src[a][j] = eval_air_sample(
                            iq_per_ant[a], n_samples, n_global, 1.0, mean_p_ant[a],
                            g_ch.p.pa_compression_k, renorm_ant[a]);
                    }
                }
            }
        }

        render_tile_samples(&ctx, n_base, tile_len, true);
        write_tile_to_sink(&sink, tile_len);
    }

    commit_sink(&sink, n_samples);
}

double sim_chan_eval_ul_snr_db(double goggle_tx_dbm, uint32_t bw_mhz)
{
    double bw_hz = SIM_CHAN_REF_BW_HZ;
    if (bw_mhz == 5u)       bw_hz = 5600000.0;
    else if (bw_mhz == 10u) bw_hz = 11200000.0;
    else if (bw_mhz == 20u) bw_hz = 22400000.0;
    else if (bw_mhz == 40u) bw_hz = 44800000.0;
    else if (bw_mhz > 0u)   bw_hz = (double)bw_mhz * 1120000.0;

    double noise_ref = g_ch.initialized ? g_ch.p.noise_floor_dbm : -97.5;
    double path_loss = g_ch.initialized ? g_ch.p.path_loss_db : 70.0;
    double noise_bw_dbm = noise_ref + 10.0 * log10(bw_hz / SIM_CHAN_REF_BW_HZ);
    double rx_dbm = goggle_tx_dbm - path_loss;
    return rx_dbm - noise_bw_dbm;
}
