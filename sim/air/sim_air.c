/* SPDX-License-Identifier: MIT */
/*
 * sim_air.c — Clean-room behavioral AR8030/fpvOS air-unit state machine and
 * real OFDM/LDPC downlink burst synthesizer.
 *
 * Reuses repository clean-room kernels directly:
 *   - ar8030_burst_tables_make / ar8030_burst_cell (service/ar8030_burst.c)
 *   - ar8030_ifft / ar8030_gen_pilots_5m (service/ar8030_dsp_rx.c)
 *   - ar8030_ldpc_checks / ar8030_ldpc_syndrome_at / ar8030_ldpc_turns /
 *     ar8030_interleaver / ar8030_data_scrambler (service/ar8030_ldpc.c)
 *   - ar8030_rates_wide (service/ar8030_rx_wide.c)
 *   - open8030_crc16 / open8030_crc8_update (service/open8030_mac.c)
 *   - fpvos_burst.h, fpvos_wide.h, fpvos_hop.h, fpvos_width.h
 *
 * Zero rand() calls: all synthetic payload/header randomness uses a local
 * deterministic xoshiro256** PRNG seeded from sim_air_cfg_t.
 */
#include "sim_air.h"

#include <math.h>
#include <string.h>

#include "ar8030_burst.h"
#include "ar8030_dsp_rx.h"
#include "ar8030_phy.h"
#include "ar8030_rx_wide.h"
#include "ar8030_stream.h"
#include "fpvos_burst.h"
#include "fpvos_hop.h"
#include "fpvos_wide.h"
#include "fpvos_width.h"
#include "open8030_mac.h"
#include "../hal/s2_clock.h"

/* ---- Constants ---- */
#define AIR_DEFAULT_CHANNEL       15u
#define AIR_DEFAULT_UL_LOSS_MS    1000u
#define AIR_DEFAULT_TX_DBM        14
#define AIR_UL_OFFSET_5M_US       3298
#define AIR_UL_TIMING_TOL_US      400
#define AIR_UL_MIN_SNR_DB         2.0
#define AIR_TX_MAX_BURST_TICKS    245760u /* 2.000 ms @ 122.88 MHz */
#define AIR_PUSH_CHUNK_MAX        4096u
#define AIR_MAX_BURST_SAMPLES     (3968u + 27u * 2176u + 256u) /* 62,976 samples @ 40 MHz */
#define AIR_DL_TARGET_RMS         300.0f
#define AIR_ADC_CLIP              2047.0f
#define AIR_HEADER_ROT_RE         ((float)FPVOS_BURST_SYM0_RE / 32768.0f) /* 0.832733 */
#define AIR_HEADER_ROT_IM         ((float)FPVOS_BURST_SYM0_IM / 32768.0f) /* 0.553680 */
#define AIR_SYM0_LOUDER           1.5f /* symbol 0 against the others, 10 to 40 MHz, as recorded */
#define AIR_LDPC_N                AR8030_LDPC_N
#define AIR_LDPC_Z                AR8030_LDPC_Z
#define AIR_MAX_HALF_WORDS        AR8030_BURST_WORDS /* 48 */
#define AIR_MAX_HALF_BYTES        ((AIR_MAX_HALF_WORDS * 1728u) / 8u) /* 10,368 B */

/* Uplink 15.36 MS/s header energy-window bounds (LEAD=5us, SHORT=91.4us, TRN=182.9us, HDR=194.3us). */
#define AIR_UL_HDR_START_15M36    4290u
#define AIR_UL_HDR_END_15M36      7274u

/* Air-unit link states matching fpvos_link_heard() and open8030_parse_ap_full(). */
enum air_link_state {
    AIR_STATE_IDLE_PAIRING = 0,
    AIR_STATE_IDLE_BEACON  = 1,
    AIR_STATE_LINKED       = 2,
};

/* Default synthetic peer ground address when linked via UL reply. */
static const uint8_t k_default_ground[4] = { 0x47u, 0x33u, 0x53u, 0x31u };

/* ---- Deterministic local xoshiro256** PRNG (zero rand() calls) ---- */
struct xoshiro256ss {
    uint64_t s[4];
};

static uint64_t rotl64(uint64_t x, int k)
{
    return (x << k) | (x >> (64 - k));
}

static uint64_t splitmix64(uint64_t *state)
{
    uint64_t z = (*state += 0x9e3779b97f4a7c15ull);
    z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ull;
    z = (z ^ (z >> 27)) * 0x94d049bb133111ebull;
    return z ^ (z >> 31);
}

static void prng_seed(struct xoshiro256ss *rng, uint64_t seed)
{
    uint64_t sm = seed ? seed : 0x51a123456789abcdull;
    rng->s[0] = splitmix64(&sm);
    rng->s[1] = splitmix64(&sm);
    rng->s[2] = splitmix64(&sm);
    rng->s[3] = splitmix64(&sm);
}

static uint64_t prng_next(struct xoshiro256ss *rng)
{
    const uint64_t result = rotl64(rng->s[1] * 5u, 7) * 9u;
    const uint64_t t = rng->s[1] << 17;
    rng->s[2] ^= rng->s[0];
    rng->s[3] ^= rng->s[1];
    rng->s[1] ^= rng->s[2];
    rng->s[0] ^= rng->s[3];
    rng->s[2] ^= t;
    rng->s[3] = rotl64(rng->s[3], 45);
    return result;
}

/* ---- Module state (static BSS: zero heap allocations, leak-free) ---- */
struct sim_air_state {
    bool                initialized;
    bool                powered;
    bool                time_seeded;
    sim_air_cfg_t       cfg;
    sim_rf_params_t     rf;
    sim_air_stats_t     stats;
    enum air_link_state link_state;
    uint8_t             ground_addr[4];
    uint8_t             air_id; /* air[0] ^ air[1] ^ air[2] ^ air[3] */

    struct xoshiro256ss rng;

    /* Burst timing & sample-grid accumulator (exact rational ratio vs 122.88 MHz). */
    uint64_t            last_step_bb;
    uint64_t            origin_bb;
    uint64_t            pushed_samples;
    uint32_t            sample_rate_hz;
    uint64_t            next_burst_bb;
    uint32_t            next_burst_frac; /* Q8 ticks */

    /* Active burst emission state. */
    bool                burst_valid;
    uint64_t            cur_burst_start_bb;
    uint64_t            cur_burst_end_bb;
    uint32_t            cur_burst_len;
    uint32_t            cur_burst_tx_off;
    sim_chan_burst_t    burst;
    bool                has_prev_burst;
    uint64_t            prev_burst_start_bb;
    uint32_t            cur_burst_ul_off_ticks;
    uint32_t            prev_burst_ul_off_ticks;

    /* Uplink tracking & ARQ reply-header-only repeat state. */
    bool                cur_burst_acked;
    bool                prev_burst_acked;
    bool                has_arq_prev;
    uint8_t             arq_width_mhz;
    int8_t              arq_mcs;
    uint16_t            arq_half_words;
    uint16_t            arq_data_bits;
    uint8_t             arq_prev_h1[AIR_MAX_HALF_WORDS][AIR_LDPC_N];
    uint8_t             arq_last_h0[AIR_MAX_HALF_WORDS][AIR_LDPC_N];
    uint8_t             arq_last_h1[AIR_MAX_HALF_WORDS][AIR_LDPC_N];
    uint64_t            last_ul_ok_bb;
    uint64_t            last_goggle_tx_start_bb;
    uint64_t            last_goggle_tx_end_bb;
    bool                have_goggle_tx;

    /* Channel hop countdown (fpvos_hop.h). */
    uint8_t             hop_target_ch;
    uint8_t             hop_countdown;
    bool                hop_switch_pending;

    /* Width switch countdown (fpvos_wide.h). */
    uint8_t             width_target_mhz;
    uint8_t             width_countdown;
    bool                width_switch_pending;

    /* MAC / telemetry / video sequence counters. */
    uint8_t             mac_seq;
    uint8_t             outband_seq;
    uint8_t             tlm_seq;
    uint16_t            pic_counter;
    uint64_t            video_pts_us;

    /* Cached LDPC encoder pivot & turn tables (indexed by ar8030_ldpc_rate). */
    bool                ldpc_init;
    int                 ldpc_left[3];
    int                 ldpc_turns[3][AR8030_LDPC_COLS];

    /* Cached sym0 Gold LFSR sequences (fpvos_burst_seq). */
    bool                sym0_init;
    uint8_t             sym0_u[FPVOS_BURST_PERIOD];
    uint8_t             sym0_v[FPVOS_BURST_PERIOD];

    /* Current burst-width tables (rebuilt only when the link's m changes). */
    ar8030_burst_tables tbl;
};

static struct sim_air_state g_air;

/* Scratch buffers (static to avoid large stack frames). */
static ar8030_ci16 g_burst_iq[AIR_MAX_BURST_SAMPLES];
static ar8030_cf   g_air_cf[AIR_MAX_BURST_SAMPLES];
static ar8030_cf   g_fft_bins[2048];
static float       g_point[24][AR8030_BURST_TONES][2];
static uint8_t     g_is_data[24][AR8030_BURST_TONES];
static uint8_t     g_high[24][AR8030_BURST_TONES][2];
static uint8_t     g_cw[2 * AIR_MAX_HALF_WORDS][AIR_LDPC_N];
static uint8_t     g_half_buf[2][AIR_MAX_HALF_BYTES];
static uint8_t     g_white[AIR_MAX_HALF_WORDS * 1728u];
static uint16_t    g_narrow_map[12 * AIR_LDPC_N];
static uint16_t    g_narrow_pilots[24 * AR8030_WIDE_PILOTS];
static int8_t      g_narrow_signs[24 * AR8030_WIDE_PILOTS];
static uint16_t    g_narrow_data[24 * AR8030_WIDE_DATA_TONES];
static uint16_t    g_wide_pilots[24 * AR8030_PILOTS_MOST];
static int8_t      g_wide_signs[24 * AR8030_PILOTS_MOST];
static uint16_t    g_wide_data[24 * AR8030_DATA_MOST];
static uint8_t     g_wide_in[24 * AR8030_DATA_MOST];
static uint8_t     g_wide_q[24 * AR8030_DATA_MOST];

/* ---- Pure helpers ---- */
static int width_valid(uint8_t mhz)
{
    return mhz == 5u || mhz == 10u || mhz == 20u || mhz == 40u;
}

static int width_to_m(uint8_t mhz)
{
    return mhz == 40u ? 4 : (int)(mhz / 5u);
}

static uint32_t width_sample_rate(uint8_t mhz)
{
    return mhz == 40u ? 44800000u : mhz == 5u ? 11200000u : 22400000u; /* as the goggles take them */
}

/* Ahead of symbol 0 (fpvos_wide_shape.before), in samples */
static int lead_samples(void)
{
    return 31 * g_air.tbl.fft / 16;
}

static int64_t lead_ticks(void)
{
    return (int64_t)lead_samples() * (int64_t)S2_CLK_BB_HZ / (int64_t)width_sample_rate(g_air.stats.cur_width_mhz);
}

static int mcs_to_rate_no(int8_t mcs)
{
    for (int r = 0; r < AR8030_RATES_WIDE; r++) {
        if (ar8030_rates_wide[r] == mcs) return r + 1;
    }
    return 0;
}

static ar8030_ldpc_rate ldpc_rate_of(int8_t mcs)
{
    if (mcs == 10) return AR8030_LDPC_R23;
    if (mcs == 5 || mcs == 8) return AR8030_LDPC_R34;
    return AR8030_LDPC_R12;
}

static uint64_t us_to_bb_ticks(uint64_t us)
{
    return (us * 12288ull + 50ull) / 100ull;
}

static uint32_t ul_offset_ticks_for_width(uint8_t mhz)
{
    int32_t us = AIR_UL_OFFSET_5M_US + fpvos_width_shift((int)mhz);
    if (us < 0) us = 0;
    return (uint32_t)us_to_bb_ticks((uint64_t)us);
}

static uint32_t period_q8_for_width(uint8_t mhz)
{
    return mhz == 40u ? 133178799u : 177229057u;
}

static uint64_t samples_since_origin(uint64_t now_bb64, uint64_t origin_bb, uint32_t sr)
{
    if (now_bb64 <= origin_bb) return 0u;
    uint64_t dt = now_bb64 - origin_bb;
    /* Exact reduced ratios: sr / 122,880,000 = 35/384 (11.2M), 35/192 (22.4M), 35/96 (44.8M). */
    uint64_t den = (sr == 44800000u) ? 96u : (sr == 22400000u) ? 192u : 384u;
    uint64_t q = dt / den;
    uint64_t r = dt % den;
    return q * 35u + (r * 35u) / den;
}

static void rebase_sample_clock(uint64_t now_bb64, uint32_t new_sr)
{
    g_air.origin_bb      = now_bb64;
    g_air.pushed_samples = 0u;
    g_air.sample_rate_hz = new_sr;
}

static void advance_period(uint64_t *bb, uint32_t *frac, uint32_t period_q8)
{
    uint32_t f = *frac + period_q8;
    *bb += (uint64_t)(f >> 8);
    *frac = f & 0xffu;
}

static void wr_le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)((v >> 8) & 0xffu);
}

static void wr_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)((v >> 8) & 0xffu);
    p[2] = (uint8_t)((v >> 16) & 0xffu);
    p[3] = (uint8_t)((v >> 24) & 0xffu);
}

static void wr_le64(uint8_t *p, uint64_t v)
{
    wr_le32(p, (uint32_t)(v & 0xffffffffu));
    wr_le32(p + 4, (uint32_t)(v >> 32));
}

/* ---- LDPC encoder (reusing ar8030_ldpc_syndrome_at, matching test/ar8030_burst_test.c) ---- */
static void ldpc_tables_init(void)
{
    if (g_air.ldpc_init) return;
    static const ar8030_ldpc_rate k_rates[3] = { AR8030_LDPC_R12, AR8030_LDPC_R34, AR8030_LDPC_R23 };
    for (int ri = 0; ri < 3; ri++) {
        ar8030_ldpc_rate rate = k_rates[ri];
        int checks = ar8030_ldpc_checks(rate);
        int rows   = checks / AIR_LDPC_Z;
        int k      = AIR_LDPC_N - checks;
        uint8_t one[AIR_LDPC_N];
        uint8_t unit[AR8030_LDPC_CHECKS];
        memset(one, 0, sizeof(one));
        one[k] = 1u;
        (void)ar8030_ldpc_syndrome_at(rate, one, NULL, unit);
        int left = 0;
        for (int i = 0; i < AIR_LDPC_Z; i++) {
            int odd = 0;
            for (int r = 0; r < rows; r++) odd ^= unit[r * AIR_LDPC_Z + i];
            if (odd) {
                left = i;
                break;
            }
        }
        g_air.ldpc_left[ri] = left;
        ar8030_ldpc_turns(rate, g_air.ldpc_turns[ri]);
    }
    g_air.ldpc_init = true;
}

static void ldpc_encode_cw(ar8030_ldpc_rate rate, uint8_t word[AIR_LDPC_N])
{
    ldpc_tables_init();
    const int checks = ar8030_ldpc_checks(rate);
    const int rows   = checks / AIR_LDPC_Z;
    const int k      = AIR_LDPC_N - checks;
    const int left   = g_air.ldpc_left[(int)rate];
    uint8_t sum[AR8030_LDPC_CHECKS];

    memset(word + k, 0, (size_t)checks);
    (void)ar8030_ldpc_syndrome_at(rate, word, NULL, sum);
    for (int i = 0; i < AIR_LDPC_Z; i++) {
        uint8_t acc = 0u;
        for (int r = 0; r < rows; r++) acc ^= sum[r * AIR_LDPC_Z + i];
        word[k + (i - left + AIR_LDPC_Z) % AIR_LDPC_Z] ^= acc;
    }
    (void)ar8030_ldpc_syndrome_at(rate, word, NULL, sum);
    for (int r = 0; r + 1 < rows; r++) {
        for (int i = 0; i < AIR_LDPC_Z; i++) {
            uint8_t prev = r ? word[k + r * AIR_LDPC_Z + i] : 0u;
            word[k + (r + 1) * AIR_LDPC_Z + i] = (uint8_t)(sum[r * AIR_LDPC_Z + i] ^ prev);
        }
    }
}

/* ---- Open8030 MAC / FE A5 Telemetry / 0x80 Video Record builders ---- */
static uint8_t build_ap_full_outband(uint8_t out[48])
{
    memset(out, 0, 48u);
    uint8_t total = 32u;
    out[1] = g_air.outband_seq++;
    out[3] = 0x01u; /* mode */
    out[4] = 0x01u; /* slot 0 bitmap */
    out[6] = g_air.stats.cur_channel;
    out[7] = g_air.stats.cur_channel;
    memcpy(out + 8, g_air.cfg.air_addr, 4u);

    if (g_air.link_state == AIR_STATE_IDLE_PAIRING) {
        wr_le16(out + 12, 1u | 8u); /* slot==1, pairing bit */
        wr_le32(out + 28, 0u);
        total = 32u;
    } else if (g_air.link_state == AIR_STATE_IDLE_BEACON) {
        wr_le16(out + 12, 1u);      /* slot==1, non-pairing */
        wr_le32(out + 28, 0x04u);   /* ext bit 2: allowed_peers */
        out[32] = 1u;
        memcpy(out + 33, g_air.ground_addr, 4u);
        total = 37u;
    } else {
        wr_le16(out + 12, 5u);      /* slot==5, linked */
        wr_le32(out + 28, 0x01u);   /* ext bit 0: peer assignment */
        out[32] = 11u;              /* bit 0 set & satisfies open8030_parse_ap_ext() len check */
        memcpy(out + 35, g_air.ground_addr, 4u);
        total = 44u;                /* >= 43 B per fpvos_link_heard() */
    }

    out[0] = total;
    out[2] = 0u;
    out[2] = open8030_crc8_update(0u, out, total);
    return total;
}

static size_t build_tlm_fea5(uint8_t *out, size_t cap, uint32_t burst_idx)
{
    if (g_air.link_state != AIR_STATE_LINKED) return 0u;
    if ((burst_idx & 3u) == 3u) {
        /* Type 4: version / KA / low_setting (7 + 16 = 23 bytes). */
        const size_t body = 16u;
        if (cap < 7u + body) return 0u;
        uint8_t *p = out;
        memset(p, 0, 7u + body);
        uint16_t nf = (uint16_t)(body << 4);
        p[0] = 0xfeu;
        p[1] = 0xa5u;
        p[3] = g_air.tlm_seq++;
        p[4] = (uint8_t)(nf & 0xffu);
        p[5] = (uint8_t)((nf >> 8) & 0xffu);
        p[2] = (uint8_t)((p[3] + p[4] + p[5]) & 0xffu);
        p[6] = 4u;
        p[7] = 'K';
        p[8] = 'A';
        p[9] = 1u;
        p[10] = 0xc0u; /* fine_power | p864 */
        p[21] = g_air.cfg.armed ? 0u : 1u;
        return 7u + body;
    }

    /* Type 5: periodic air report (7 + 39 = 46 bytes). */
    const size_t body = 39u;
    if (cap < 7u + body) return 0u;
    uint8_t *p = out;
    memset(p, 0, 7u + body);
    uint16_t nf = (uint16_t)(body << 4);
    p[0] = 0xfeu;
    p[1] = 0xa5u;
    p[3] = g_air.tlm_seq++;
    p[4] = (uint8_t)(nf & 0xffu);
    p[5] = (uint8_t)((nf >> 8) & 0xffu);
    p[2] = (uint8_t)((p[3] + p[4] + p[5]) & 0xffu);
    p[6] = 5u;
    p[7] = 45u; /* 45 C SoC temp */
    uint16_t mw = (g_air.cfg.tx_power_dbm >= 25) ? 400u :
                  (g_air.cfg.tx_power_dbm >= 22) ? 200u :
                  (g_air.cfg.tx_power_dbm >= 19) ? 100u : 25u;
    wr_le16(p + 15, mw);
    p[35] = (uint8_t)((g_air.cfg.armed ? 0u : 1u) | (g_air.cfg.enable_video_pattern ? 2u : 0u));
    int dbm4 = (int)g_air.cfg.tx_power_dbm * 4;
    if (dbm4 < 4) dbm4 = 4;
    if (dbm4 > 255) dbm4 = 255;
    p[36] = (uint8_t)dbm4;
    p[43] = 0u; /* no_picture */
    p[44] = 0u; /* not_sent */
    return 7u + body;
}

/* Build a valid 00 00 01 0x80 H.265-like video record matching ar8030_record_validate(). */
static size_t build_video_rec(uint8_t *out, size_t cap)
{
    /* Minimal Annex B H.265-like NAL sequence (VPS/SPS/PPS/IDR slice), multiple of 4 bytes. */
    static const uint8_t k_nal_prefix[] = {
        0x00u, 0x00u, 0x00u, 0x01u, 0x40u, 0x01u, 0x0cu, 0x01u, /* VPS header */
        0x00u, 0x00u, 0x00u, 0x01u, 0x42u, 0x01u, 0x01u, 0x01u, /* SPS header */
        0x00u, 0x00u, 0x00u, 0x01u, 0x44u, 0x01u, 0xc0u, 0x73u, /* PPS header */
        0x00u, 0x00u, 0x00u, 0x01u, 0x26u, 0x01u, 0xafu, 0x80u, /* IDR_W_RADL */
    };
    const size_t overhead = 3u + AR8030_REC_HEADER_LEN + 6u + 4u; /* start + hdr + ext + trailer = 55 B */
    if (cap < overhead + sizeof(k_nal_prefix)) return 0u;

    size_t pay_len = cap - overhead;
    if (pay_len > 256u) pay_len = 256u;
    pay_len &= ~(size_t)3u;
    if (pay_len < sizeof(k_nal_prefix)) return 0u;

    out[0] = 0x00u;
    out[1] = 0x00u;
    out[2] = 0x01u;
    uint8_t *rec = out + 3u;
    memset(rec, 0, AR8030_REC_HEADER_LEN + 6u);

    rec[0] = AR8030_REC_HEADER_MAGIC;
    wr_le32(rec + 4, (uint32_t)pay_len);
    rec[AR8030_REC_FPS]      = 60u;
    rec[AR8030_REC_FEATURES] = AR8030_FEATURE_TIMES;
    wr_le16(rec + 12, g_air.pic_counter++);
    wr_le16(rec + AR8030_REC_WIDTH,  1920u);
    wr_le16(rec + AR8030_REC_HEIGHT, 1080u);
    wr_le64(rec + AR8030_REC_PTS,    g_air.video_pts_us);
    g_air.video_pts_us += 16667u;
    rec[31] = 6u; /* TLV extension length */
    rec[AR8030_REC_SLICE] = AR8030_SLICE_LAST;
    rec[AR8030_REC_TAG]   = 'K';
    wr_le16(rec + AR8030_REC_T_ENCODED, 800u); /* 8.0 ms */
    wr_le16(rec + AR8030_REC_T_QUEUED,  200u); /* 2.0 ms */

    unsigned sum = 0u;
    for (size_t i = 2u; i < AR8030_REC_HEADER_LEN; i++) sum += rec[i];
    rec[1] = (uint8_t)(sum & 0xffu);

    uint8_t *pay = rec + AR8030_REC_HEADER_LEN + 6u;
    memcpy(pay, k_nal_prefix, sizeof(k_nal_prefix));
    for (size_t i = sizeof(k_nal_prefix); i < pay_len; i++) {
        pay[i] = (uint8_t)(prng_next(&g_air.rng) & 0xffu);
    }
    /* Avoid accidental start-code emulation in synthetic filler (keep deterministic). */
    for (size_t i = sizeof(k_nal_prefix); i + 2u < pay_len; i++) {
        if (pay[i] == 0u && pay[i + 1u] == 0u && pay[i + 2u] <= 3u) pay[i + 2u] = 0x5au;
    }

    uint32_t x = 0u;
    size_t full_words = pay_len & ~(size_t)3u;
    for (size_t i = 0u; i < pay_len; i++) {
        unsigned shift = (i < full_words) ? (unsigned)(8u * (i & 3u)) : 0u;
        x ^= (uint32_t)pay[i] << shift;
    }
    rec[AR8030_REC_HEADER_LEN + 0u] = 6u;
    rec[AR8030_REC_HEADER_LEN + 1u] = 2u;
    wr_le32(rec + AR8030_REC_HEADER_LEN + 2u, x);

    uint8_t *trl = pay + pay_len;
    trl[0] = 0xeeu;
    trl[1] = 0x29u;
    trl[2] = 0x55u;
    trl[3] = 0x9fu;
    return overhead + pay_len;
}

static size_t build_mac_packet(uint8_t *out, size_t max_len, uint8_t seq, bool include_pay, uint32_t burst_idx)
{
    uint8_t outband[48];
    uint8_t ob_len = build_ap_full_outband(outband);
    size_t  ob_aln = ((size_t)ob_len + 3u) & ~(size_t)3u;

    uint8_t tlm[64];
    size_t  tlm_len = 0u;
    uint8_t vid[320];
    size_t  vid_len = 0u;
    uint8_t desc_cnt = 0u;

    if (include_pay && g_air.cfg.enable_video_pattern && g_air.link_state == AIR_STATE_LINKED) {
        size_t base_hdr = 8u + 4u + ob_aln;
        if (max_len >= base_hdr + 46u) {
            tlm_len = build_tlm_fea5(tlm, sizeof(tlm), burst_idx);
            if (tlm_len > 0u) desc_cnt++;
        }
        size_t used2 = 8u + (size_t)(desc_cnt + 1u) * 4u + ob_aln + tlm_len;
        if (max_len >= used2 + 96u) {
            size_t avail = max_len - used2;
            vid_len = build_video_rec(vid, avail < sizeof(vid) ? avail : sizeof(vid));
            if (vid_len > 0u) desc_cnt++;
        }
    }

    size_t hdr_len = 8u + (size_t)desc_cnt * 4u;
    size_t total   = hdr_len + ob_aln + tlm_len + vid_len;
    if (total > max_len) {
        /* Fallback to control-only 0x58 packet. */
        desc_cnt = 0u;
        tlm_len = vid_len = 0u;
        hdr_len = 8u;
        total   = hdr_len + ob_aln;
        if (total > max_len) return 0u;
    }

    memset(out, 0, total);
    out[0] = OPEN8030_MAC_MAGIC;
    out[1] = 0u;
    out[4] = seq;
    out[5] = 0u;
    out[6] = ob_len;
    out[7] = desc_cnt;

    uint8_t di = 0u;
    if (tlm_len > 0u) wr_le32(out + 8u + (size_t)(di++) * 4u, 3u | ((uint32_t)tlm_len << 12));
    if (vid_len > 0u) wr_le32(out + 8u + (size_t)(di++) * 4u, 4u | ((uint32_t)vid_len << 12));

    uint16_t hdr_crc = open8030_crc16(out, hdr_len);
    wr_le16(out + 2, hdr_crc);

    memcpy(out + hdr_len, outband, ob_len);
    size_t pos = hdr_len + ob_aln;
    if (tlm_len > 0u) {
        memcpy(out + pos, tlm, tlm_len);
        pos += tlm_len;
    }
    if (vid_len > 0u) {
        memcpy(out + pos, vid, vid_len);
        pos += vid_len;
    }
    return total;
}

static void build_half_block(uint8_t *buf, size_t half_bytes, uint8_t seq, bool include_pay, uint32_t burst_idx)
{
    memset(buf, 0, half_bytes);
    if (half_bytes < 7u) return;
    size_t max_mac = half_bytes - 7u;
    size_t mac_len = build_mac_packet(buf + 5u, max_mac, seq, include_pay, burst_idx);
    buf[0] = (uint8_t)((mac_len >> 8) & 0xffu);
    buf[1] = (uint8_t)(mac_len & 0xffu);
    buf[2] = 0u;
    buf[3] = 0u;
    buf[4] = (uint8_t)((seq & 0x0fu) << 4);
    uint16_t crc = open8030_crc16(buf, half_bytes - 2u);
    buf[half_bytes - 2u] = (uint8_t)((crc >> 8) & 0xffu);
    buf[half_bytes - 1u] = (uint8_t)(crc & 0xffu);
}

static void encode_half_to_cw(int8_t mcs, int words, const uint8_t *buf, uint8_t dst[][AIR_LDPC_N])
{
    ar8030_ldpc_rate rate = ldpc_rate_of(mcs);
    int data_bits = AIR_LDPC_N - ar8030_ldpc_checks(rate);
    size_t total_bits = (size_t)words * (size_t)data_bits;
    ar8030_data_scrambler(g_white, total_bits);

    for (int w = 0; w < words; w++) {
        uint8_t *word = dst[w];
        for (int i = 0; i < data_bits; i++) {
            size_t idx = (size_t)w * (size_t)data_bits + (size_t)i;
            uint8_t b = (uint8_t)(((buf[idx >> 3] >> (7u - (idx & 7u))) & 1u) ^ g_white[idx]);
            word[i] = b;
        }
        ldpc_encode_cw(rate, word);
    }
}

/* ---- Header control overlays: rate marks, hop countdown, width-switch says ---- */
/* The whole control message when there is no hop: command 1, or 5 as the air unit leaves for another width, with the bits of it that
 * overlay_says() knows. Left out, its bits are anything, and one announcement in eight reads as command 4, a hop. */
static void overlay_width(uint8_t mhz, uint32_t on, bool announce, float *hdr_re)
{
    uint8_t m[7] = { 0u, announce ? 5u : 1u, announce ? 3u << 1 : 0u, 0u, announce ? 8u : 0u, 0u, 0u };
    m[0] = fpvos_hop_check(m);
    const uint16_t (*at)[4] = fpvos_hop_places(mhz);
    for (unsigned i = 0u; i < FPVOS_HOP_BITS; i++) {
        const unsigned bit = ((unsigned)m[i >> 3] >> (i & 7u)) & 1u;
        for (unsigned k = 0u; k < FPVOS_HOP_COPIES; k++) {
            hdr_re[on + (at[i][k] & 0x7fffu)] = (bit ^ (at[i][k] >> 15)) ? -1.0f : 1.0f;
        }
    }
}

static void overlay_says(uint8_t mhz, uint32_t tones, bool announce, float *hdr_re)
{
    if (mhz == 10u) return; /* 10 MHz has no known width-change announcement tones. */
    const uint16_t *at = (mhz == 5u) ? k_fpvos_says5 : k_fpvos_says20;
    uint32_t n = (mhz == 5u) ? 6u : 32u;
    for (uint32_t i = 0u; i < n; i++) {
        uint32_t idx = at[i] & 0x7fffu;
        if (idx >= 2u * tones) continue;
        /* Normal polarity matches bit 15 (1 -> negative); announcing inverts every tone. */
        bool neg = ((at[i] >> 15) != 0u) ^ announce;
        hdr_re[idx] = neg ? -1.0f : 1.0f;
    }
}

static void overlay_hop(uint8_t mhz, uint32_t tones, uint32_t on, uint8_t target_ch, uint8_t count, float *hdr_re)
{
    uint8_t m[7];
    memset(m, 0, sizeof(m));
    m[1] = (uint8_t)(FPVOS_HOP_COMMAND | ((count & 15u) << 4));
    m[2] = (uint8_t)((count >> 4) | (3u << 1));
    m[3] = 0x70u;
    m[4] = target_ch;
    m[5] = 0u;
    m[6] = 0x08u;
    m[0] = fpvos_hop_check(m);

    const uint16_t (*at)[4] = fpvos_hop_places(mhz);
    for (unsigned i = 0u; i < FPVOS_HOP_BITS; i++) {
        /* 5 MHz shares identical 4-tone groups on paired bits (see test/fpvos_hop_test.c). */
        int same = (i + 1u < FPVOS_HOP_BITS && memcmp(at[i], at[i + 1u], sizeof(at[i])) == 0);
        for (unsigned k = 0u; k < FPVOS_HOP_COPIES; k++) {
            unsigned from = (same && k >= 2u) ? (i + 1u) : i;
            unsigned bit  = (m[from >> 3] >> (from & 7u)) & 1u;
            uint32_t idx  = at[i][k] & 0x7fffu;
            const uint32_t own = tones - 2u * on;
            if (idx >= 2u * own) continue;
            hdr_re[idx / own * tones + on + idx % own] = (bit ^ (at[i][k] >> 15)) ? -1.0f : 1.0f;
        }
        i += (unsigned)same;
    }
}

/* ---- Real OFDM + LDPC burst synthesis ---- */
static void synthesize_current_burst(bool is_arq_dup)
{
    const uint8_t mhz   = g_air.stats.cur_width_mhz;
    const int8_t  mcs   = g_air.stats.cur_mcs;
    const int     m     = width_to_m(mhz);
    const int     n     = g_air.tbl.tones;          /* a row of the DSP's */
    const int     on    = FPVOS_BURST_ON(m);        /* the link's own first tone in it: 10 MHz is the middle of 20 */
    const int     fft   = g_air.tbl.fft;
    const int     cp    = fft / 16;
    const int     sym   = g_air.tbl.symbol;
    const int     lead  = lead_samples();
    const int     rate_no = mcs_to_rate_no(mcs);
    const int     r     = rate_no - 1;
    const int     pairs = (int)fpvos_burst_pairs((uint32_t)rate_no, (uint32_t)m);
    const int     words = (mcs == -1 && m == 1) ? 1 : (2 * pairs);
    const int     bits  = (mcs == 10) ? 6 : (mcs == 6 || mcs == 8) ? 4 : (mcs == 3 || mcs == 5) ? 2 : 1;
    const int     each  = (bits > 1) ? (bits / 2) : 1;
    const ar8030_ldpc_rate lrate = ldpc_rate_of(mcs);
    const int     data_bits = AIR_LDPC_N - ar8030_ldpc_checks(lrate);
    const size_t  half_bytes = (size_t)words * (size_t)data_bits / 8u;
    const int     nd    = m * AR8030_WIDE_DATA_TONES;
    const int     np    = g_air.tbl.m * FPVOS_BURST_PILOTS;
    const int     twice = (mcs == -1);
    const int     own   = twice ? (nd / 2) : nd;

    ldpc_tables_init();
    if (!g_air.sym0_init) {
        fpvos_burst_seq(g_air.sym0_u, g_air.sym0_v);
        g_air.sym0_init = true;
    }

    /* Populate the two half-burst codeword arrays (with real ARQ repeat rule when active). */
    bool can_dup = is_arq_dup && g_air.has_arq_prev &&
                   g_air.arq_width_mhz == mhz &&
                   g_air.arq_mcs == mcs &&
                   g_air.arq_half_words == (uint16_t)words &&
                   g_air.arq_data_bits == (uint16_t)data_bits;

    if (can_dup) {
        /* Real ARQ rule: half 0 = 2nd half of burst b-1, half 1 = 1st half of burst b. */
        memcpy(&g_cw[0],     g_air.arq_prev_h1, (size_t)words * AIR_LDPC_N);
        memcpy(&g_cw[words], g_air.arq_last_h0, (size_t)words * AIR_LDPC_N);
        g_air.stats.dup_retransmits++;
    } else {
        uint8_t seq0 = g_air.mac_seq++;
        uint8_t seq1 = g_air.mac_seq++;
        build_half_block(g_half_buf[0], half_bytes, seq0, true,  g_air.stats.dl_bursts_tx);
        build_half_block(g_half_buf[1], half_bytes, seq1, false, g_air.stats.dl_bursts_tx);
        encode_half_to_cw(mcs, words, g_half_buf[0], &g_cw[0]);
        encode_half_to_cw(mcs, words, g_half_buf[1], &g_cw[words]);

        /* Save halves for potential ARQ repeat on next missed reply. */
        if (g_air.has_arq_prev && g_air.arq_half_words == (uint16_t)words) {
            memcpy(g_air.arq_prev_h1, g_air.arq_last_h1, (size_t)words * AIR_LDPC_N);
        } else {
            memcpy(g_air.arq_prev_h1, &g_cw[words], (size_t)words * AIR_LDPC_N);
        }
        memcpy(g_air.arq_last_h0, &g_cw[0],     (size_t)words * AIR_LDPC_N);
        memcpy(g_air.arq_last_h1, &g_cw[words], (size_t)words * AIR_LDPC_N);
        g_air.arq_width_mhz  = mhz;
        g_air.arq_mcs        = mcs;
        g_air.arq_half_words = (uint16_t)words;
        g_air.arq_data_bits  = (uint16_t)data_bits;
        g_air.has_arq_prev   = true;
    }

    /* Map codewords onto 24 data symbols (matching test/ar8030_burst_test.c + 5 MHz interleaver). */
    const uint16_t *data_tbl = NULL;
    if (m == 1) {
        ar8030_gen_pilots_5m(g_narrow_pilots, g_narrow_signs, g_narrow_data);
        (void)ar8030_interleaver(mcs, g_narrow_map);
        data_tbl = g_narrow_data;
    } else {
        ar8030_tones_wide((int)mhz, g_wide_pilots, g_wide_signs, g_wide_data, g_wide_in, g_wide_q);
        data_tbl = g_wide_data;
    }

    memset(g_is_data, 0, sizeof(g_is_data));
    memset(g_high, 0, sizeof(g_high));
    for (int d = 0; d < 24; d++) {
        for (int i = 0; i < n; i++) {
            g_point[d][i][0] = 1.0f;
            g_point[d][i][1] = 1.0f;
        }
    }

    const int *turn = g_air.ldpc_turns[(int)lrate];
    const float qpsk_s  = 1.0f / sqrtf(2.0f);
    const float qam16_s = 1.0f / sqrtf(10.0f);
    const float qam64_s = 1.0f / sqrtf(42.0f);
    static const float k_size6[4] = { 3.0f, 5.0f, 1.0f, 7.0f };

    for (int half = 0; half < 2; half++) {
        for (int w = 0; w < words; w++) {
            const uint8_t *word = g_cw[half * words + w];
            for (int i = 0; i < AIR_LDPC_N; i++) {
                if (m == 1) {
                    int at   = (int)g_narrow_map[w * AIR_LDPC_N + i];
                    int s    = at / (own * bits);
                    int b    = at % bits;
                    int d    = half * 12 + s;
                    int up   = word[i] ^ (i >= data_bits);
                    int pl   = (b % each) * 2 + (b / each);
                    int a    = pl % 2;
                    for (int again = 0; again <= twice; again++) {
                        int j    = (at / bits) % own + again * own;
                        int tone = data_tbl[s * nd + j];
                        g_is_data[d][tone] = (uint8_t)(mcs > 0);
                        if (mcs == 3 || mcs == 5) g_point[d][tone][a] = qpsk_s;
                        if (pl < 2) {
                            g_point[d][tone][a] *= (up ^ g_air.tbl.turned[d][tone] ^ (a == 0 && d % 2 == 0)) ? 1.0f : -1.0f;
                        } else if (mcs == 10) {
                            g_high[d][tone][a] |= (uint8_t)(up << (pl / 2 - 1));
                        } else {
                            g_point[d][tone][a] *= (up ? 3.0f : 1.0f) * qam16_s;
                        }
                    }
                } else {
                    int bit = (i / AIR_LDPC_Z) * AIR_LDPC_Z + (i % AIR_LDPC_Z + turn[i / AIR_LDPC_Z]) % AIR_LDPC_Z;
                    int up  = word[bit] ^ (bit >= data_bits);
                    for (int again = 0; again <= twice; again++) {
                        int at    = ar8030_burst_cell(&g_air.tbl, rate_no, w % pairs, again, i);
                        int plane = at / (12 * n);
                        int d     = half * 12 + (at / n + (w < pairs ? 0 : 6)) % 12;
                        int tone  = at % n;
                        int a     = plane % 2;
                        g_is_data[d][tone] = (uint8_t)(mcs > 0);
                        if (mcs == 3 || mcs == 5) g_point[d][tone][a] = qpsk_s;
                        if (plane < 2) {
                            g_point[d][tone][a] *= (up ^ g_air.tbl.turned[d][tone] ^ (a == 0 && d % 2 == 0)) ? 1.0f : -1.0f;
                        } else if (mcs == 10) {
                            g_high[d][tone][a] |= (uint8_t)(up << (plane / 2 - 1));
                        } else {
                            g_point[d][tone][a] *= (up ? 3.0f : 1.0f) * qam16_s;
                        }
                    }
                }
            }
        }
    }

    if (mcs == 10) {
        for (int d = 0; d < 24; d++) {
            for (int i = 0; i < n; i++) {
                for (int a = 0; a < 2; a++) {
                    g_point[d][i][a] *= k_size6[g_high[d][i][a]] * qam64_s;
                }
            }
        }
    }

    /* Build header symbols 1 and 2 BPSK tones (background PRNG, says normal, rate marks, hop, says announce). */
    float hdr_re[2 * AR8030_BURST_TONES];
    for (int i = 0; i < 2 * n; i++) hdr_re[i] = (prng_next(&g_air.rng) >> 63) ? 1.0f : -1.0f;

    overlay_width(mhz, (uint32_t)on, g_air.width_countdown > 0u && g_air.width_countdown <= 2u, hdr_re);
    overlay_says(mhz, (uint32_t)n, false, hdr_re);

    for (int mk = 0; mk < g_air.tbl.marks; mk++) {
        int idx = g_air.tbl.mark[mk].at;
        if (idx < 2 * n && (g_air.tbl.rates >> r & 1)) {
            hdr_re[idx] = ((g_air.tbl.mark[mk].positive >> r) & 1u) ? 1.0f : -1.0f;
        }
    }

    if (g_air.hop_countdown > 0u) {
        overlay_hop(mhz, (uint32_t)n, (uint32_t)on, g_air.hop_target_ch, g_air.hop_countdown, hdr_re);
    }
    if (g_air.width_countdown > 0u && g_air.width_countdown <= 2u) {
        overlay_says(mhz, (uint32_t)n, true, hdr_re);
    }

    /* Symbol 0 XOR id: air[0]^air[1]^air[2]^air[3] when linked, 0 when unlinked. */
    const int sym0_id = (g_air.link_state == AIR_STATE_LINKED) ? (int)g_air.air_id : 0;
    const bool wide_rot = (mhz >= 10u);

    const uint32_t total_len = (uint32_t)(lead + 27 * sym);
    memset(g_air_cf, 0, (size_t)total_len * sizeof(g_air_cf[0]));

    for (int s = 0; s < 27; s++) {
        memset(g_fft_bins, 0, (size_t)fft * sizeof(g_fft_bins[0]));
        for (int i = on; i < n - on; i++) {
            ar8030_cf *to = &g_fft_bins[i < n / 2 ? fft - n / 2 + i : i - n / 2 + 1];
            if (s == 0) {
                float sg = (float)fpvos_burst_sym0(g_air.sym0_u, g_air.sym0_v, m, sym0_id, i - on);
                if (wide_rot) {
                    *to = (ar8030_cf){ sg * AIR_SYM0_LOUDER * AIR_HEADER_ROT_RE, sg * AIR_SYM0_LOUDER * AIR_HEADER_ROT_IM };
                } else {
                    *to = (ar8030_cf){ sg, 0.0f };
                }
            } else if (s < 3) {
                float v = hdr_re[(s - 1) * n + i];
                if (wide_rot) {
                    *to = (ar8030_cf){ v * AIR_HEADER_ROT_RE, v * AIR_HEADER_ROT_IM };
                } else {
                    *to = (ar8030_cf){ v, 0.0f };
                }
            } else {
                *to = (ar8030_cf){ g_point[s - 3][i][0], g_is_data[s - 3][i] ? g_point[s - 3][i][1] : 0.0f };
            }
        }
        if (s >= 3) {
            for (int j = 0; j < np; j++) {
                int i = g_air.tbl.pilots[s - 3][j];
                if (g_air.tbl.signs[s - 3][j] == 0) continue;
                g_fft_bins[i < n / 2 ? fft - n / 2 + i : i - n / 2 + 1] = (ar8030_cf){ (float)g_air.tbl.signs[s - 3][j], 0.0f };
            }
        }
        ar8030_ifft(g_fft_bins, fft);
        for (int i = 0; i < sym; i++) {
            g_air_cf[lead + s * sym + i] = g_fft_bins[(i + fft - cp) % fft];
        }
    }

    /* Scale burst to AIR_DL_TARGET_RMS and clip to 12-bit signed ADC range. */
    double pwr = 0.0;
    for (uint32_t i = (uint32_t)lead; i < total_len; i++) {
        pwr += (double)g_air_cf[i].re * (double)g_air_cf[i].re +
               (double)g_air_cf[i].im * (double)g_air_cf[i].im;
    }
    double rms = sqrt(pwr / (double)(27 * sym));
    float scale = (rms > 1e-9) ? (AIR_DL_TARGET_RMS / (float)rms) : 0.0f;

    memset(g_burst_iq, 0, (size_t)lead * sizeof(g_burst_iq[0]));
    for (uint32_t i = (uint32_t)lead; i < total_len; i++) {
        float re = g_air_cf[i].re * scale;
        float im = g_air_cf[i].im * scale;
        if (re > AIR_ADC_CLIP) re = AIR_ADC_CLIP;
        else if (re < -AIR_ADC_CLIP) re = -AIR_ADC_CLIP;
        if (im > AIR_ADC_CLIP) im = AIR_ADC_CLIP;
        else if (im < -AIR_ADC_CLIP) im = -AIR_ADC_CLIP;
        g_burst_iq[i].i = (int16_t)lrintf(re);
        g_burst_iq[i].q = (int16_t)lrintf(im);
    }

    /* Ahead of it symbol 0 goes on backwards: the bridge looks for the beginning of that. */
    for (int i = lead - 1; i >= 0; i--) g_burst_iq[i] = g_burst_iq[i + fft];

    g_air.cur_burst_len = total_len;
    g_air.burst_valid   = true;
    g_air.stats.dl_bursts_tx++;
}

/* ---- Link / hop / width transitions ---- */
static void apply_channel_change(uint8_t new_ch)
{
    uint32_t mhz = fpvos_hop_mhz(new_ch);
    if (!mhz) return;
    g_air.stats.cur_channel = new_ch;
    g_air.rf.freq_khz = mhz * 1000u;
    sim_chan_update(&g_air.rf);
    g_air.stats.channel_hops++;
}

static void apply_width_change(uint8_t new_mhz, uint64_t now_bb64, bool from_link_drop)
{
    uint8_t old_mhz = g_air.stats.cur_width_mhz;
    if (new_mhz == old_mhz) return;

    const int64_t old_lead = lead_ticks();
    int new_m = width_to_m(new_mhz);
    if (g_air.tbl.link != new_m) {
        (void)ar8030_burst_tables_make(&g_air.tbl, new_m);
    }
    g_air.stats.cur_width_mhz = new_mhz;
    g_air.stats.width_switches++;
    g_air.has_arq_prev = false; /* codeword counts/lengths changed across width */

    if (!from_link_drop) {
        /* Exact timing transition matching fpvos_wide_carry() + fpvos_wide_stops() + fpvos_width_shift(). */
        int32_t stop_us  = (int32_t)fpvos_wide_stops(old_mhz, new_mhz);
        int32_t shift_d  = fpvos_width_shift((int)old_mhz) - fpvos_width_shift((int)new_mhz);
        int32_t shorter  = (new_mhz == 40u && old_mhz != 40u) ? -(int32_t)FPVOS_WIDE_SHORTER
                         : (new_mhz != 40u && old_mhz == 40u) ?  (int32_t)FPVOS_WIDE_SHORTER : 0;
        int64_t adj      = (int64_t)shorter + (int64_t)us_to_bb_ticks((uint64_t)stop_us)
                         + (int64_t)shift_d * 12288 / 100;
        /* That is from symbol 0 to symbol 0, and a burst begins ahead of it: at 40 MHz by half as much. */
        adj += old_lead - lead_ticks();
        int64_t cand     = (int64_t)g_air.next_burst_bb + adj;
        if (cand < (int64_t)g_air.cur_burst_end_bb) {
            cand = (int64_t)g_air.cur_burst_end_bb + (int64_t)us_to_bb_ticks((uint64_t)stop_us);
        }
        g_air.next_burst_bb = (uint64_t)cand;
    }

    rebase_sample_clock(now_bb64, width_sample_rate(new_mhz));
}

static void check_link_loss(uint64_t now_bb64)
{
    if (g_air.link_state != AIR_STATE_LINKED) return;
    uint64_t timeout_bb = us_to_bb_ticks((uint64_t)g_air.cfg.ul_loss_timeout_ms * 1000ull);
    if (now_bb64 > g_air.last_ul_ok_bb && (now_bb64 - g_air.last_ul_ok_bb) >= timeout_bb) {
        g_air.link_state   = g_air.cfg.pairing_mode ? AIR_STATE_IDLE_PAIRING : AIR_STATE_IDLE_BEACON;
        g_air.stats.linked = false;
        g_air.stats.link_drops++;
        g_air.has_arq_prev       = false;
        g_air.cur_burst_acked    = false;
        g_air.hop_countdown      = 0u;
        g_air.hop_switch_pending = false;
        g_air.width_countdown    = 0u;
        g_air.width_switch_pending = false;
        if (g_air.stats.cur_width_mhz != 5u) {
            apply_width_change(5u, now_bb64, true);
        }
    }
}

static int16_t rd_le16_unaligned(const uint8_t *p)
{
    uint16_t u = (uint16_t)p[0] | ((uint16_t)p[1] << 8);
    return (int16_t)u;
}

static bool ul_header_intact(const uint8_t *iq_15m36, uint32_t n_samples)
{
    if (!iq_15m36 || n_samples < 4u) return true; /* No raw IQ supplied: rely on rec + SNR. */

    if (n_samples < AIR_UL_HDR_END_15M36) {
        /* Short synthetic buffer: check average power across the supplied samples. */
        double pwr = 0.0;
        for (uint32_t i = 0u; i < n_samples; i++) {
            double si = (double)rd_le16_unaligned(iq_15m36 + (size_t)i * 4u);
            double sq = (double)rd_le16_unaligned(iq_15m36 + (size_t)i * 4u + 2u);
            pwr += si * si + sq * sq;
        }
        return (pwr / (double)n_samples) >= 100.0;
    }

    double hdr_pwr = 0.0;
    for (uint32_t i = AIR_UL_HDR_START_15M36; i < AIR_UL_HDR_END_15M36; i++) {
        double si = (double)rd_le16_unaligned(iq_15m36 + (size_t)i * 4u);
        double sq = (double)rd_le16_unaligned(iq_15m36 + (size_t)i * 4u + 2u);
        hdr_pwr += si * si + sq * sq;
    }
    hdr_pwr /= (double)(AIR_UL_HDR_END_15M36 - AIR_UL_HDR_START_15M36);

    double data_pwr = 0.0;
    uint32_t data_n = n_samples - AIR_UL_HDR_END_15M36;
    if (data_n > 0u) {
        for (uint32_t i = AIR_UL_HDR_END_15M36; i < n_samples; i++) {
            double si = (double)rd_le16_unaligned(iq_15m36 + (size_t)i * 4u);
            double sq = (double)rd_le16_unaligned(iq_15m36 + (size_t)i * 4u + 2u);
            data_pwr += si * si + sq * sq;
        }
        data_pwr /= (double)data_n;
    }

    if (hdr_pwr < 100.0) return false;
    /* Spoilt/blanked header with intact data tail fails header-only ACK check. */
    if (data_pwr > 2500.0 && hdr_pwr < 0.0225 * data_pwr) return false;
    return true;
}

static double estimate_goggle_tx_dbm(const s2_tx_burst_rec_t *rec)
{
    if (rec->fem_b1_peak == 0u) return -10.0; /* FEM PA off */
    uint8_t gain = (rec->rfic_gain_ch0 >= rec->rfic_gain_ch1) ? rec->rfic_gain_ch0 : rec->rfic_gain_ch1;
    if (gain <= 0x15u) {
        /* ar8030_tx.h safe bench range 0x00..0x15 maps to ~+6..+12 dBm. */
        return 6.0 + (double)gain * (6.0 / 21.0);
    }
    double dbm = 12.0 + (double)(gain - 0x15u) * 0.25;
    return (dbm > 23.0) ? 23.0 : dbm;
}

static void push_span(uint64_t start_bb64, uint64_t end_bb64)
{
    if (end_bb64 <= start_bb64) return;
    const uint32_t sr = g_air.sample_rate_hz;
    uint64_t n_end = samples_since_origin(end_bb64, g_air.origin_bb, sr);
    if (n_end <= g_air.pushed_samples) return;

    uint64_t total_n = n_end - g_air.pushed_samples;
    uint64_t cur_bb  = start_bb64;

    while (total_n > 0u) {
        uint32_t chunk = (total_n > AIR_PUSH_CHUNK_MAX) ? AIR_PUSH_CHUNK_MAX : (uint32_t)total_n;
        bool goggle_tx = g_air.have_goggle_tx &&
                         cur_bb >= g_air.last_goggle_tx_start_bb &&
                         cur_bb <  g_air.last_goggle_tx_end_bb;

        if (g_air.powered && g_air.burst_valid &&
            cur_bb >= g_air.cur_burst_start_bb &&
            g_air.cur_burst_tx_off < g_air.cur_burst_len) {
            uint32_t rem = g_air.cur_burst_len - g_air.cur_burst_tx_off;
            if (chunk > rem) chunk = rem;
            sim_chan_push_dl_piece(&g_air.burst, g_air.cur_burst_tx_off, chunk, goggle_tx);
            g_air.cur_burst_tx_off += chunk;
        } else {
            sim_chan_push_dl_samples(cur_bb, chunk, sr, NULL, sr, false, goggle_tx);
        }

        g_air.pushed_samples += chunk;
        total_n -= chunk;
        cur_bb += ((uint64_t)chunk * (uint64_t)S2_CLK_BB_HZ + sr / 2u) / sr;
    }
}

/* ---- Public API ---- */
int sim_air_init(const sim_air_cfg_t *cfg, sim_rf_params_t *rf)
{
    if (!cfg) return -1;
    uint8_t ch  = cfg->init_channel ? cfg->init_channel : AIR_DEFAULT_CHANNEL;
    uint8_t mhz = cfg->init_width_mhz ? cfg->init_width_mhz : 5u;
    if (!fpvos_hop_mhz(ch) || !width_valid(mhz) || mcs_to_rate_no(cfg->init_mcs) == 0) {
        return -1;
    }

    memset(&g_air, 0, sizeof(g_air));
    g_air.cfg = *cfg;
    g_air.cfg.init_channel   = ch;
    g_air.cfg.init_width_mhz = mhz;
    if (!g_air.cfg.tx_power_dbm)       g_air.cfg.tx_power_dbm       = AIR_DEFAULT_TX_DBM;
    if (!g_air.cfg.ul_loss_timeout_ms) g_air.cfg.ul_loss_timeout_ms = AIR_DEFAULT_UL_LOSS_MS;

    g_air.air_id = (uint8_t)(cfg->air_addr[0] ^ cfg->air_addr[1] ^ cfg->air_addr[2] ^ cfg->air_addr[3]);
    memcpy(g_air.ground_addr, k_default_ground, 4u);

    uint64_t seed = ((uint64_t)cfg->air_addr[0] << 24) |
                    ((uint64_t)cfg->air_addr[1] << 16) |
                    ((uint64_t)cfg->air_addr[2] << 8)  |
                    ((uint64_t)cfg->air_addr[3]);
    seed ^= ((uint64_t)ch << 40) ^ ((uint64_t)mhz << 48) ^ ((uint64_t)(uint8_t)cfg->init_mcs << 56);
    prng_seed(&g_air.rng, seed);

    g_air.link_state = (cfg->pairing_mode && ch == 15u) ? AIR_STATE_IDLE_PAIRING : AIR_STATE_IDLE_BEACON;
    g_air.stats.cur_channel   = ch;
    g_air.stats.cur_width_mhz = mhz;
    g_air.stats.cur_mcs       = cfg->init_mcs;
    g_air.stats.linked        = false;

    if (rf) {
        g_air.rf = *rf;
    } else {
        g_air.rf.noise_floor_dbm = -97.5;
        g_air.rf.path_loss_db    = 65.0;
    }
    g_air.rf.freq_khz = fpvos_hop_mhz(ch) * 1000u;
    if (rf) rf->freq_khz = g_air.rf.freq_khz;

    if (ar8030_burst_tables_make(&g_air.tbl, width_to_m(mhz)) != 0) {
        return -1;
    }
    g_air.sample_rate_hz = width_sample_rate(mhz);
    g_air.powered        = true;
    g_air.initialized    = true;
    return 0;
}

void sim_air_step(uint64_t now_bb64)
{
    if (!g_air.initialized) return;

    if (!g_air.time_seeded) {
        g_air.time_seeded   = true;
        g_air.last_step_bb  = now_bb64;
        g_air.next_burst_bb = now_bb64;
        g_air.last_ul_ok_bb = now_bb64;
        rebase_sample_clock(now_bb64, width_sample_rate(g_air.stats.cur_width_mhz));
    }

    if (now_bb64 < g_air.last_step_bb) return;

    uint64_t cursor = g_air.last_step_bb;
    while (cursor < now_bb64) {
        check_link_loss(cursor);

        /* Emit a new DL burst if we reached its TDD boundary. */
        if (g_air.powered && cursor >= g_air.next_burst_bb) {
            /* Save previous burst metadata for UL reply timing check. */
            if (g_air.burst_valid) {
                g_air.has_prev_burst          = true;
                g_air.prev_burst_start_bb     = g_air.cur_burst_start_bb;
                g_air.prev_burst_ul_off_ticks = g_air.cur_burst_ul_off_ticks;
                g_air.prev_burst_acked        = g_air.cur_burst_acked;
                if (g_air.link_state == AIR_STATE_LINKED && !g_air.cur_burst_acked) {
                    g_air.stats.ul_replies_missed++;
                }
            }

            uint8_t cur_mhz = g_air.stats.cur_width_mhz;
            bool    do_dup  = (g_air.link_state == AIR_STATE_LINKED &&
                               g_air.burst_valid && !g_air.cur_burst_acked);

            g_air.cur_burst_start_bb     = g_air.next_burst_bb;
            g_air.cur_burst_tx_off       = 0u;
            g_air.cur_burst_ul_off_ticks = ul_offset_ticks_for_width(cur_mhz);
            g_air.cur_burst_acked        = false;

            synthesize_current_burst(do_dup);

            uint32_t sr = g_air.sample_rate_hz;
            uint64_t dur_bb = ((uint64_t)g_air.cur_burst_len * (uint64_t)S2_CLK_BB_HZ + sr - 1u) / sr;
            g_air.cur_burst_end_bb = g_air.cur_burst_start_bb + dur_bb;
            sim_chan_burst_begin(&g_air.burst, g_air.cur_burst_start_bb, g_burst_iq, g_air.cur_burst_len, sr);

            /* Advance TDD slot grid before applying post-burst hop/width changes. */
            advance_period(&g_air.next_burst_bb, &g_air.next_burst_frac, period_q8_for_width(cur_mhz));

            /* Post-burst countdown updates (apply channel/width change after burst finishes). */
            if (g_air.hop_countdown > 0u) {
                g_air.hop_countdown--;
                if (g_air.hop_countdown == 0u) {
                    g_air.hop_switch_pending = true;
                }
            }
            if (g_air.width_countdown > 0u) {
                g_air.width_countdown--;
                if (g_air.width_countdown == 0u) {
                    g_air.width_switch_pending = true;
                }
            }
        }

        uint64_t next_ev = now_bb64;
        if (g_air.powered && g_air.next_burst_bb > cursor && g_air.next_burst_bb < next_ev) {
            next_ev = g_air.next_burst_bb;
        }
        if (g_air.powered && g_air.burst_valid &&
            g_air.cur_burst_end_bb > cursor && g_air.cur_burst_end_bb < next_ev) {
            next_ev = g_air.cur_burst_end_bb;
        }

        push_span(cursor, next_ev);
        cursor = next_ev;

        if (g_air.burst_valid && cursor >= g_air.cur_burst_end_bb) {
            if (g_air.hop_switch_pending) {
                g_air.hop_switch_pending = false;
                apply_channel_change(g_air.hop_target_ch);
            }
            if (g_air.width_switch_pending) {
                g_air.width_switch_pending = false;
                apply_width_change(g_air.width_target_mhz, cursor, false);
            }
        }
    }

    g_air.last_step_bb = now_bb64;
}

void sim_air_on_goggle_tx(const s2_tx_burst_rec_t *rec, const uint8_t *iq_15m36, uint32_t n_samples)
{
    if (!g_air.initialized || !g_air.powered || !rec) return;

    if (!rec->loopback_pa_off) {
        g_air.have_goggle_tx          = true;
        g_air.last_goggle_tx_start_bb = rec->start_bb;
        g_air.last_goggle_tx_end_bb   = rec->end_bb;
    }

    /* Safety & hardware validity gates: PA-OFF loopback, cold-switch, 2.0 ms hard TX cap. */
    if (rec->loopback_pa_off || !rec->cold_switch_ok ||
        rec->duration_ticks == 0u || rec->duration_ticks > AIR_TX_MAX_BURST_TICKS) {
        g_air.stats.ul_replies_missed++;
        return;
    }

    /* Check timing window against current or previous DL burst. */
    const uint64_t tol_bb = us_to_bb_ticks(AIR_UL_TIMING_TOL_US);
    bool match_cur = false;
    bool match_prev = false;

    if (g_air.burst_valid) {
        uint64_t exp_cur = g_air.cur_burst_start_bb + g_air.cur_burst_ul_off_ticks;
        uint64_t diff = (rec->start_bb >= exp_cur) ? (rec->start_bb - exp_cur) : (exp_cur - rec->start_bb);
        if (diff <= tol_bb) match_cur = true;
    }
    if (!match_cur && g_air.has_prev_burst) {
        uint64_t exp_prev = g_air.prev_burst_start_bb + g_air.prev_burst_ul_off_ticks;
        uint64_t diff = (rec->start_bb >= exp_prev) ? (rec->start_bb - exp_prev) : (exp_prev - rec->start_bb);
        if (diff <= tol_bb) match_prev = true;
    }
    if (!match_cur && !match_prev) {
        g_air.stats.ul_replies_missed++;
        return;
    }

    /* Evaluate UL SNR at air unit (UL reply is always 5 MHz narrowband). */
    double tx_dbm = estimate_goggle_tx_dbm(rec);
    double snr_db = sim_chan_eval_ul_snr_db(tx_dbm, 5u);
    if (snr_db < AIR_UL_MIN_SNR_DB) {
        g_air.stats.ul_replies_missed++;
        return;
    }

    /* ARQ reply-header-only rule: only header symbol integrity determines ACK. */
    if (!ul_header_intact(iq_15m36, n_samples)) {
        g_air.stats.ul_replies_missed++;
        return;
    }

    if (match_cur) g_air.cur_burst_acked = true;
    else           g_air.prev_burst_acked = true;

    g_air.stats.ul_replies_rx_ok++;
    g_air.last_ul_ok_bb = rec->start_bb;

    /* Pairing (CH 15 only) / idle beacon -> LINKED transition. */
    if (g_air.link_state == AIR_STATE_IDLE_PAIRING) {
        if (g_air.stats.cur_channel == 15u) {
            g_air.link_state   = AIR_STATE_LINKED;
            g_air.stats.linked = true;
        }
    } else if (g_air.link_state == AIR_STATE_IDLE_BEACON) {
        g_air.link_state   = AIR_STATE_LINKED;
        g_air.stats.linked = true;
    }
}

void sim_air_request_hop(uint8_t target_channel, uint8_t countdown_bursts)
{
    if (!g_air.initialized || !fpvos_hop_mhz(target_channel)) return;
    if (countdown_bursts == 0u) countdown_bursts = 16u;
    if (countdown_bursts > 16u) countdown_bursts = 16u;
    g_air.hop_target_ch = target_channel;
    g_air.hop_countdown = countdown_bursts;
}

void sim_air_request_width(uint8_t target_mhz, uint8_t countdown_bursts)
{
    if (!g_air.initialized || !width_valid(target_mhz)) return;
    if (target_mhz == g_air.stats.cur_width_mhz) return;
    if (countdown_bursts == 0u) countdown_bursts = 2u;
    g_air.width_target_mhz = target_mhz;
    g_air.width_countdown  = countdown_bursts;
}

void sim_air_set_powered(bool on)
{
    if (!g_air.initialized) return;
    g_air.powered = on;
    if (!on) {
        g_air.burst_valid     = false;
        g_air.cur_burst_acked = false;
    }
}

int sim_air_set_mcs(int8_t mcs)
{
    if (!g_air.initialized || mcs_to_rate_no(mcs) == 0) return -1;
    if (g_air.stats.cur_mcs != mcs) {
        g_air.stats.cur_mcs = mcs;
        g_air.has_arq_prev  = false;
    }
    return 0;
}

const sim_air_stats_t *sim_air_stats(void)
{
    return &g_air.stats;
}
