/*
 * fpvos_twin.c — the link on the PC, with the modem's own firmware: how many of the air unit's packets come, and where the others were lost.
 *
 * What runs is the real code of the bridge (ap_fpvos.c) and of the chip that reads the headers (cp_fpvos.c), at the chip's own addresses. The
 * DSP's work is its C model's (service/ar8030_burst.c), which is the same to the bit from the transformed symbols on. The bursts are whole
 * ones, with packets in them, through reflections, at four of six antennas, with the converter's 12 bits. So what is lost here is lost because the
 * code could not read it in time, not because a rule here says so. Modelled are, after what was measured on the goggles:
 *   - how long the DSP and the header chip take for a job, and about how long the bridge does (a basic block 0.012 us, a register 0.03);
 *   - the radio chip: its mailbox, gain, antenna switches, sample ring, and when it takes and sends a reply;
 *   - the air unit: its clock, what it sends again when it has heard no reply, how long it takes to another rate or width, and its stop there.
 * Not in it: links of 5 MHz (a flight that falls back to one ends there), motors' and power supplies' noise on the carrier but for a slow
 * sway, a squashed transmitter, hops, the USB's delays, the video.
 *
 * What it has been held against: the lost bursts at steps up in width of 2026-12-31 come back when that day's correction is taken out. That a gain left
 * over from before a try of another antenna loses whole bursts does not show here.
 *
 * Linux only, for the memory. test/fpvos_twin.sh builds it, and makes the short runs that CI does. By hand: twin [name=value ...], see k_opt below.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#define _GNU_SOURCE
#include "fpvos_twin.h"

#include <execinfo.h>
#include <math.h>
#include <setjmp.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>

#include "../gen/tg_fpvos_contract.h"
#include "ar8030_burst.h"
#include "ar8030_rx_wide.h"
#include "fpvos_ant_sel.h"
#include "fpvos_combine.h"
#include "fpvos_cp_mrc.h"
#include "fpvos_hop.h"
#include "fpvos_l1c_lite.h"
#include "fpvos_lost.h"
#include "fpvos_reply_layout.h"
#include "fpvos_rate.h"
#include "fpvos_tx_sched.h"
#include "fpvos_wide.h"
#include "fpvos_width.h"
#include "open8030_mac.h"

#define PI_D 3.14159265358979323846
enum { L = AR8030_LDPC_N, LEAD = 2048, TONES = AR8030_BURST_TONES, ANTS = 4, PHYS = FPVOS_ANT_PHYS_COUNT, PATHS = 7, NOISE = 1 << 20 };

int burst_test_air(const ar8030_burst_tables *t, int mcs, int which, int echo, uint32_t seed, ar8030_cf *air, uint8_t (*sent)[L]);
extern void (*burst_test_bits)(int half, int word, int data, uint8_t *bits);
extern const int8_t *burst_test_head;

/* ---- What can be set ---- */
static double o_secs = 3, o_seed = 1, o_mhz = 20, o_most = 40, o_mcs = 6, o_fixed = 0, o_level = -60, o_speed = 5, o_k = 8, o_spread = 40, o_cfo = 2000, o_sway = 60,
              o_far = 0, o_near = 0, o_turn = 0, o_shade = 0, o_antennas = 1, o_say = 0, o_deaf = 0, o_slow = 1, o_back = 12, o_leap = 0, o_flap = 0, o_full = 1750, o_kick = 0, o_evm = 0, o_allow = -1, o_stray = 0;
static const struct { const char *name; double *v; const char *what; } k_opt[] = {
    { "secs", &o_secs, "how long" }, { "seed", &o_seed, "" }, { "mhz", &o_mhz, "the width it begins with" }, { "most", &o_most, "the widest allowed" },
    { "mcs", &o_mcs, "the rate it begins with" }, { "fixed", &o_fixed, "1: and keeps" }, { "level", &o_level, "dBm at an antenna, at the start" },
    { "speed", &o_speed, "m/s" }, { "k", &o_k, "the direct path over the reflections, dB" }, { "spread", &o_spread, "how late those are, ns" },
    { "cfo", &o_cfo, "the air unit's carrier, Hz" }, { "sway", &o_sway, "and how far that sways, Hz" },
    { "near", &o_near, "a flight: from here, m (then `level` is that at 10 m)" }, { "far", &o_far, "to there and back, at `speed`" },
    { "turn", &o_turn, "turns a second of the air unit: its antenna's level by its angle" }, { "back", &o_back, "how much weaker behind, dB" },
    { "shade", &o_shade, "dB, now and then something in the way" }, { "antennas", &o_antennas, "0: no change of antennas" },
    { "deaf", &o_deaf, "so many % of our replies are not heard" }, { "slow", &o_slow, "the bridge's own time, times this" },
    { "leap", &o_leap, "dB, up and down again every other second, at once" }, { "flap", &o_flap, "ms: from 20 to 40 MHz and back so often" },
    { "stray", &o_stray, "us: the first burst after a change of width is anywhere up to so far off its time, either way; 0: as measured" },
    { "full", &o_full, "the most amplitude the radio gives (s2-docs: rms 487, 1065, 1540, 1725, 8 dB more gain each time); 0: no such limit" },
    { "evm", &o_evm, "dB: what the air unit sends beside its signal is so much weaker, in the signal's own band; 0: nothing" },
    { "kick", &o_kick, "dB: a lane is so much louder than it should be for 30 ms after a change of its antenna" }, { "allow", &o_allow, "exit 1 if more whole bursts are lost, or the link" },
    { "say", &o_say, "1: each loss; 2: each burst; 3: each header; 4: each job" },
};

/* ---- Time and memory ---- */
double twin_us;
static double  g_next, g_until;
static long    g_blocks, g_regs;
static jmp_buf g_out;
static int     g_in, g_link_lost;
static double  g_to_five; /* the bridge asked for 5 MHz: the end */
static void world(void);
static inline void on(double us) {
    twin_us += us;
    if (twin_us >= g_next && !g_in) world();
}
void twin_wait(double us) { on(us); }
void __sanitizer_cov_trace_pc(void) {
    g_blocks++;
    on(0.012 * o_slow);
}
#define MEM(at)  (*(volatile uint32_t *)(uintptr_t)(at))
#define DMEM(at) MEM((uint32_t)TG_S2DSP_DSP_DMEM_AXI + (at))
#define MB       ((volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL)
#define SC       ((struct fpvos_sched *)(uintptr_t)FPVOS_SCHED_BASE)
#define CP       ((volatile struct fpvos_cp_ctrl *)(uintptr_t)TG_S2DSP_CP_CTRL_GLOBAL)

static double   g_cap_us, g_rate = 11.2;    /* the ring began then; MS/s */
static uint32_t g_wr0, g_ring_words = 44800u;
static int64_t  written(void) { const int64_t n = (int64_t)((twin_us - g_cap_us) * g_rate); return n < 0 ? 0 : n & ~15ll; }

volatile uint32_t *twin_reg(uintptr_t at) {
    g_regs++;
    on(0.03 * o_slow);
    if (at == 0x52000028u) {
        const uint64_t t = (uint64_t)(twin_us * 122.88);
        MEM(at) = (uint32_t)(t / 122880u % 1024u) << 20 | (uint32_t)(t % 122880u);
    } else if (at == 0xe0001004u) {
        MEM(at) = (uint32_t)(uint64_t)(twin_us * 416.0);
    } else if (at == (uint32_t)TG_S2DSP_RXDFE_DOOR2_WR_CNT) {
        MEM(at) = g_wr0 + (uint32_t)written();
    }
    return (volatile uint32_t *)at;
}

static uint64_t g_rng = 88172645463325252ull;
static double uniform(void) {
    g_rng ^= g_rng << 13, g_rng ^= g_rng >> 7, g_rng ^= g_rng << 17;
    return (double)(g_rng >> 11) / 9007199254740992.0;
}
static double normal(void) { return sqrt(-2.0 * log(1.0 - uniform())) * cos(2.0 * PI_D * uniform()); }

/* ---- Where the air unit is, and what each antenna gets of it ---- */
static struct { double angle, delay, phase[PHYS], size; } g_path[PATHS]; /* us */
static double g_phys_db[PHYS], g_phys_at[PHYS];
static struct { double at, len, db; } g_shade[400];
static int    g_shades;
static double g_near_free; /* until then no new one */

static double metres(double us) { /* flown */ return o_speed * us * 1e-6; }
static double away(double us) {
    if (o_far <= o_near) return 0.0;
    const double all = o_far - o_near, x = fmod(metres(us), 2.0 * all);
    return o_near + (x < all ? x : 2.0 * all - x);
}
static double level_at(int phys, double us) {
    double db = o_level + g_phys_db[phys];
    if (o_far > o_near) db -= 20.0 * log10(fmax(away(us), 1.0) / 10.0);
    if (o_turn > 0.0) { /* it turns, and so do we, slower */
        const double a = 2.0 * PI_D * o_turn * us * 1e-6;
        db -= o_back * 0.25 * (1.0 - cos(a)) + o_back * 0.25 * (1.0 - cos(a * 0.23 + g_phys_at[phys]));
    }
    for (int i = 0; i < g_shades; i++) {
        const double in = us - g_shade[i].at, edge = 60e3;
        if (in <= 0.0 || in >= g_shade[i].len) continue;
        db -= g_shade[i].db * fmin(1.0, fmin(in, g_shade[i].len - in) / edge);
    }
    if (o_leap != 0.0 && fmod(us, 2e6) >= 1e6) db += o_leap;
    return db;
}
static void air_make(void) {
    const double k = pow(10.0, o_k / 10.0), direct = k / (1.0 + k);
    double all = 0.0;
    for (int p = 1; p < PATHS; p++) all += g_path[p].size = -log(1.0 - uniform());
    for (int p = 0; p < PATHS; p++) {
        g_path[p].size = sqrt(p ? g_path[p].size / all * (1.0 - direct) : direct);
        g_path[p].delay = p ? -o_spread * 1e-3 * log(1.0 - uniform()) : 0.0;
        g_path[p].angle = 2.0 * PI_D * uniform();
        for (int a = 0; a < PHYS; a++) g_path[p].phase[a] = 2.0 * PI_D * uniform();
    }
    for (int a = 0; a < PHYS; a++) g_phys_db[a] = -6.0 * uniform(), g_phys_at[a] = a * PI_D / 3.0;
    for (double at = 1.5e6; o_shade > 0.0 && g_shades < 400; g_shades++) {
        g_shade[g_shades].at = at, g_shade[g_shades].len = 150e3 + 900e3 * uniform(), g_shade[g_shades].db = o_shade * (0.4 + 0.6 * uniform());
        at += g_shade[g_shades].len + 3e6 * uniform();
    }
}

/* ---- The air unit ---- */
typedef struct {
    int      n, mhz, mcs, says, copy, first, heard, replied, looked, halves[2], fits, probe, gained, hot;
    double   at, looked_at;     /* symbol 0's prefix begins */
    long     pos;               /* its first packet; the second is the next one */
    int      made, lanes;       /* its samples; bit a: antenna a's */
} burst;
enum { KEPT = 8, WAVE = 3968 + 27 * 2176 + 64 };
static burst g_burst[KEPT];
static ar8030_cf g_wave[3][WAVE], g_at_ant[3][PHYS][WAVE];
static int   g_wave_of[3] = { -1, -1, -1 };
static ar8030_burst_tables g_tab[2];        /* 10 MHz; 20 and 40 */
static float g_noise[NOISE];
static const ar8030_burst_tables *table(int mhz) { return &g_tab[mhz != 10]; }

static struct {
    double next, rate_at, wide_at;
    int    n, mhz, mcs, to_mcs, to_mhz, leaves; /* leaves: so many more bursts here */
    uint32_t asked;                             /* the last request for a width */
} g_air;
static double air_period(int mhz) { return (mhz == 40 ? 133178799.0 : 177229057.0) / 256.0 / 122.88 * (1.0 + 3e-6); }

static const burst *g_made_of;
static uint8_t g_white[16 * 8 * 8];
static void packet_bits(int half, int word, int data, uint8_t *bits) { /* fpvos_lost_number() reads it */
    uint8_t raw[5 + 8 + 4] = { 0 }, *m = raw + 5;
    if (word || data < (int)(8 * sizeof raw)) return;
    m[0] = 0x58, m[4] = (uint8_t)(g_made_of->pos + half), m[7] = 1;
    const uint16_t crc = open8030_crc16(m, 12);
    m[2] = (uint8_t)crc, m[3] = (uint8_t)(crc >> 8);
    for (size_t i = 0; i < 8 * sizeof raw; i++) bits[i] = (raw[i / 8] >> (7 - i % 8) & 1) ^ g_white[i];
}
static void head_tones(const burst *b, int8_t *tone) {
    const int on = FPVOS_BURST_ON(b->mhz == 10 ? 2 : 4);
    static const int8_t k_sign[2] = { 1, -1 };
    for (int i = 0; i < TONES; i++) tone[i] = k_sign[(i * 7919 + i / 5) >> 2 & 1];
    /* The control message (fpvos_hop.h): command 1, or 5 as it leaves, length 3 and the width. (These four bits are what k_fpvos_says20 has, 8 tones each.) */
    const uint8_t m[7] = { 0, b->says ? 5 : 1, b->says ? 6 : 0, 0, b->says ? 8 : 0, 0, 0 };
    const uint16_t (*at)[4] = fpvos_hop_places((uint32_t)b->mhz);
    for (int i = 0; i < FPVOS_HOP_BITS; i++) for (int c = 0; c < 4; c++) tone[on + (at[i][c] & 0x7fff)] = (at[i][c] >> 15) != (m[i / 8] >> i % 8 & 1) ? -1 : 1;
    for (int i = 0; b->mhz >= 20 && i < 32; i++) tone[on + (k_fpvos_says20[i] & 0x7fff)] = (k_fpvos_says20[i] & 0x8000 ? -1 : 1) * (b->says ? -1 : 1);
}

/* A burst's samples at the air unit's rate, `before` of them ahead of it; and what an antenna gets of them, for a signal of 1 */
static int wave_of(burst *b) {
    const int slot = b->n % 3, fft = 2048, before = 3968;
    if (g_wave_of[slot] == b->n) return slot;
    static ar8030_cf air[LEAD + 27 * 2176 + 512];
    static uint8_t sent[2 * AR8030_BURST_WORDS][L];
    static int8_t tone[TONES];
    ar8030_cf *w = g_wave[slot];
    head_tones(b, tone);
    g_made_of = b;
    burst_test_bits = packet_bits;
    burst_test_head = tone;
    (void)burst_test_air(table(b->mhz), b->mcs, 0, 0, 1000003u * (uint32_t)o_seed + 77u + (uint32_t)b->n, air, sent);
    double sum = 0.0;
    for (int i = 0; i < 27 * 2176; i++) sum += air[LEAD + i].re * air[LEAD + i].re + air[LEAD + i].im * air[LEAD + i].im;
    const double size = 1.0 / sqrt(sum / (27.0 * 2176.0)), rate = b->mhz == 40 ? 44.8 : 22.4;
    /* The carrier: our radio is tuned 480 kHz beside it, and the air unit's own is off by `cfo` and sways */
    const double lo = fpvos_wide_step(&(fpvos_wide_shape){ .per_ms = (uint32_t)(rate * 1000.0) }, 0) / 4294967296.0;
    double phase = fmod((lo * rate + o_cfo * 1e-6) * b->at, 1.0);
    static uint32_t dirt;
    const int tones = b->mhz == 10 ? 864 : 1728;
    const float dirty = o_evm == 0.0 ? 0.0f : (float)(pow(10.0, -fabs(o_evm) / 20.0) * sqrt((double)fft / tones / 2.0) / size); /* (white, so more than the band has) */
    for (int i = 0; i < WAVE; i++) {
        const int k = i - before;
        ar8030_cf v = k >= 27 * 2176 ? (ar8030_cf){ 0.0f, 0.0f } : air[LEAD + (k < 0 ? (k + 2 * fft) % fft : k)];
        if (dirty > 0.0f) dirt = dirt * 1664525u + 1013904223u, v.re += dirty * g_noise[dirt >> 12 & (NOISE - 1)], v.im += dirty * g_noise[(dirt >> 12) + 77771u & (NOISE - 1)];
        const double t = b->at + k / rate, a = 2.0 * PI_D * phase, c = cos(a) * size, s = sin(a) * size;
        w[i] = (ar8030_cf){ (float)(v.re * c - v.im * s), (float)(v.re * s + v.im * c) };
        phase += lo + (o_cfo + o_sway * sin(2.0 * PI_D * 113.0 * t * 1e-6)) * 1e-6 / rate;
    }
    g_wave_of[slot] = b->n;
    b->lanes = 0;
    return slot;
}
static const ar8030_cf *at_antenna(burst *b, int phys) {
    const int slot = wave_of(b);
    ar8030_cf *y = g_at_ant[slot][phys];
    if (b->lanes >> phys & 1) return y;
    const double rate = b->mhz == 40 ? 44.8 : 22.4, x = metres(b->at) / (299792458.0 / 5839.0e6);
    memset(y, 0, WAVE * sizeof *y);
    for (int p = 0; p < PATHS; p++) {
        const int late = (int)lround(g_path[p].delay * rate);
        const double turns = (cos(g_path[p].angle) - cos(g_path[0].angle)); /* (the direct path's is taken for the carrier's) */
        double a = g_path[p].phase[phys] + 2.0 * PI_D * fmod(x * turns, 1.0);
        const double step = 2.0 * PI_D * turns * o_speed / (299792458.0 / 5839.0e6) * 1e-6 / rate;
        for (int from = 0; from < WAVE; from += 64) { /* it turns by a thousandth of a turn in that time */
            const float c = (float)(cos(a) * g_path[p].size), s = (float)(sin(a) * g_path[p].size);
            for (int i = from > late ? from : late; i < from + 64 && i < WAVE; i++) {
                const ar8030_cf v = g_wave[slot][i - late];
                y[i].re += v.re * c - v.im * s, y[i].im += v.re * s + v.im * c;
            }
            a += 64.0 * step;
        }
    }
    b->lanes |= 1 << phys;
    return y;
}

/* ---- The radio's lanes: gain and antenna from when on ---- */
typedef struct { double at; int step, phys; } lane_is;
static double g_kick[ANTS]; /* until then */
static lane_is g_lane[ANTS][4];
static const lane_is *lane_at(int a, double us) {
    int i = 0;
    while (i < 3 && g_lane[a][i].at > us) i++;
    return &g_lane[a][i];
}
static void lane_set(int a, int step, int phys) {
    if (g_lane[a][0].step == step && g_lane[a][0].phys == phys) return;
    memmove(&g_lane[a][1], &g_lane[a][0], 3 * sizeof g_lane[a][0]);
    if (o_kick != 0.0 && g_lane[a][0].phys != phys) g_kick[a] = twin_us + 30e3;
    g_lane[a][0] = (lane_is){ twin_us, step, phys };
    burst *b = &g_burst[(g_air.n + KEPT - 1) % KEPT];
    b->gained |= 1;
}
static double counts(double dbm, int step) { return 158000.0 * pow(10.0, (dbm + 85.0 - 2.0 * step) / 10.0); } /* fpvos_ant_level(), the mean of I^2 + Q^2 */

/* `n` samples of lane a, from the capture's sample `first` on */
static const double k_off[ANTS][2] = { { -7, 3 }, { 11, -5 }, { 4, -9 }, { -6, 8 } };
static void samples(int a, int64_t first, int n, ar8030_ci16 *to) {
    static float re[4096], im[4096];
    const double t0 = g_cap_us + (double)first / g_rate;
    const lane_is *is = lane_at(a, t0 + n / g_rate);
    const double more = t0 < g_kick[a] ? pow(10.0, o_kick / 10.0) : 1.0;
    const double hiss = sqrt((more * counts(-174.0 + 5.0 + 60.0 + 10.0 * log10(g_rate), is->step) + 20.0) / 2.0);
    const uint32_t at = (uint32_t)(first * 2 + a * 262147);
    for (int i = 0; i < n; i++) re[i] = g_noise[(at + 2u * (uint32_t)i) & (NOISE - 1)] * (float)hiss, im[i] = g_noise[(at + 2u * (uint32_t)i + 1u) & (NOISE - 1)] * (float)hiss;
    for (int back = 0; back < KEPT - 1; back++) {
        burst *b = &g_burst[(g_air.n + 2 * KEPT - 1 - back) % KEPT];
        if (!b->mhz) continue;
        const double rate = b->mhz == 40 ? 44.8 : 22.4, begins = b->at - 3968.0 / rate, ends = b->at + (27 * 2176 + 64) / rate;
        if (ends <= t0 || begins >= t0 + n / g_rate) continue;
        const ar8030_cf *y = at_antenna(b, is->phys);
        const float size = (float)sqrt(more * counts(level_at(is->phys, b->at), is->step));
        const int same = fabs(rate - g_rate) < 1.0;
        const long off = lround((t0 - begins) * rate);
        for (int i = 0; i < n; i++) {
            const long k = off + (same ? i : lround(i * rate / g_rate));
            if (k >= 0 && k < WAVE) re[i] += y[k].re * size, im[i] += y[k].im * size;
        }
    }
    const float full = (float)(1.0 / (o_full * o_full));
    for (int i = 0; o_full > 0.0 && i < n; i++) { /* the radio's own amplifiers give no more than that, whatever the converter could take */
        const float x = (re[i] * re[i] + im[i] * im[i]) * full, y = x < 0.02f ? 1.0f : 1.0f / sqrtf(sqrtf(1.0f + x * x));
        re[i] *= y, im[i] *= y;
    }
    for (int i = 0; i < n; i++) {
        const float u = re[i] + (float)k_off[a][0], v = im[i] + (float)k_off[a][1];
        to[i].i = (int16_t)(u > 2047.0f ? 2047 : u < -2048.0f ? -2048 : (int)floorf(u + 0.5f));
        to[i].q = (int16_t)(v > 2047.0f ? 2047 : v < -2048.0f ? -2048 : (int)floorf(v + 0.5f));
    }
}
/* What the ring holds from word `place` on, read at `us`: each place has the newest sample that was written there */
static double ring_read(int a, uint32_t place, int n, double us, ar8030_ci16 *to) {
    const int64_t w = (int64_t)((us - g_cap_us) * g_rate) & ~15ll, ring = g_ring_words;
    const int64_t s0 = w - 1 - ((w - 1 - place) % ring + ring) % ring; /* the newest at the first place */
    const int whole = s0 + n <= w ? n : (int)(w - s0);
    samples(a, s0, whole, to);
    if (whole < n) samples(a, s0 + whole - ring, n - whole, to + whole);
    return g_cap_us + (double)s0 / g_rate;
}

/* ---- The DSP ---- */
static struct {
    double  done;                           /* 0: nothing to do */
    uint32_t magic;                         /* the program that runs once the job is done */
    int     mhz10;
    ar8030_burst_state st;
    ar8030_ci16 raw[FPVOS_BURST_RAW_MOST][ANTS][TONES], stash[24][TONES];
    burst  *of[2];                          /* whose halves these are */
    int     last;                           /* the symbol last taken in */
} g_dsp;
static burst *burst_near(double us) {
    burst *best = 0;
    for (int i = 0; i < KEPT; i++) if (g_burst[i].mhz && (!best || fabs(g_burst[i].at - us) < fabs(best->at - us))) best = &g_burst[i];
    return best;
}
static uint32_t place_of(uint32_t at) { return (at - (uint32_t)TG_S2DSP_IQ_RING_BASE) / 4u; }
static void shifted(ar8030_ci16 *x, int n, int up) {
    for (int i = 0; i < n; i++) {
        x[i].i = up < 0 ? (int16_t)(x[i].i >> -up) : (int16_t)(uint16_t)((uint32_t)x[i].i << up);
        x[i].q = up < 0 ? (int16_t)(x[i].q >> -up) : (int16_t)(uint16_t)((uint32_t)x[i].q << up);
    }
}
static double dsp_measure(void) {
    static ar8030_ci16 x[ANTS][FPVOS_WIDE_TAKEN];
    const uint32_t at = place_of(DMEM(0x108));
    int32_t raw[FPVOS_COMB_RAW4_WORDS] = { 5 };
    for (int a = 0; a < ANTS; a++) (void)ring_read(a, at, FPVOS_WIDE_TAKEN, twin_us + 2.0, x[a]);
    int64_t p[ANTS] = { 0 }, c[6][2] = { { 0 } }, sum[ANTS][2] = { { 0 } }, clip[ANTS] = { 0 };
    for (int n = 0; n < (int)FPVOS_WIDE_TAKEN; n++) for (int i = 0, k = 0; i < ANTS; i++) {
        const int u = x[i][n].i, v = x[i][n].q;
        p[i] += u * u + v * v, sum[i][0] += u, sum[i][1] += v;
        clip[i] += (u >= 2047 || u <= -2048) + (v >= 2047 || v <= -2048);
        for (int j = i + 1; j < ANTS; j++, k++) c[k][0] += u * x[j][n].i + v * x[j][n].q, c[k][1] += v * x[j][n].i - u * x[j][n].q;
    }
    for (int i = 0; i < ANTS; i++) raw[1 + i] = (int32_t)(p[i] / 32), raw[17 + 2 * i] = (int32_t)sum[i][0], raw[18 + 2 * i] = (int32_t)sum[i][1], raw[25 + i] = (int32_t)clip[i];
    burst *next = burst_near(twin_us + 230.0);
    for (int i = 0; next && i < ANTS; i++) if (p[i] / FPVOS_WIDE_TAKEN > 1100000) next->hot |= 1 << i; /* the measured curve is bent by a dB there */
    for (int k = 0; k < 6; k++) raw[5 + 2 * k] = (int32_t)(c[k][0] / 32), raw[6 + 2 * k] = (int32_t)(c[k][1] / 32);
    for (int i = 0; i < FPVOS_COMB_RAW4_WORDS; i++) DMEM(FPVOS_BURST_AT_COV4 + 4 * i) = (uint32_t)raw[i];
    return 12.0;
}
static double dsp_symbols(void) {
    static ar8030_ci16 x[2048], y[ANTS][TONES], z[TONES];
    const ar8030_burst_tables *t = &g_tab[!g_dsp.mhz10];
    const uint32_t a0 = DMEM(0x108), a1 = DMEM(0x10c), k0 = a1 & 0xffu, n = a1 >> 8 & 0xffu;
    uint32_t turns[FPVOS_BURST_TURN_WORDS4];
    ar8030_ci16 dc[ANTS];
    const int on = FPVOS_BURST_ON(t->link);
    const double took_ant = 11.2; /* an antenna's window transformed */
    double us = 6.0;
    for (int i = 0; i < FPVOS_BURST_TURN_WORDS4; i++) turns[i] = DMEM(FPVOS_BURST_AT_TURNS + 4 * i);
    for (int a = 0; a < ANTS; a++) dc[a] = (ar8030_ci16){ (int16_t)(DMEM(FPVOS_BURST_AT_DC + 4 * a) & 0xffffu), (int16_t)(DMEM(FPVOS_BURST_AT_DC + 4 * a) >> 16) };
    for (int i = 0; i < FPVOS_BURST_NUM_WORDS; i++) g_dsp.st.num[i] = (int32_t)DMEM(FPVOS_BURST_AT_NUM + 4 * i);
    g_dsp.st.near = (int)(DMEM(FPVOS_BURST_AT_NUM + 4 * FPVOS_BURST_BEND) >> 24);
    if (DMEM(FPVOS_BURST_AT_CP_MRC) != 1u) { fprintf(stderr, "twin: the bridge does not use the header chip\n"); exit(2); }
    const uint32_t wbuf = DMEM(FPVOS_BURST_AT_CP_W_ADDR);
    const fpvos_cp_ci16 *w[ANTS], *in[ANTS];
    for (int a = 0; a < ANTS; a++) w[a] = (const fpvos_cp_ci16 *)(uintptr_t)(wbuf + (uint32_t)a * FPVOS_CP_W_ANT_STRIDE);
    for (uint32_t j = 0; j < n; j++) {
        const uint32_t k = k0 + j;
        const int samples_in = !(a1 & (FPVOS_BURST_KEPT | FPVOS_BURST_JOIN));
        if (samples_in) {
            for (int a = 0; a < ANTS; a++) {
                const double at = ring_read(a, (place_of(a0) + j * (uint32_t)t->symbol) % g_ring_words, t->fft, twin_us + us + 3.0, x);
                ar8030_burst_row_ant(t, turns, dc[a], x, 1, y[a]);
                memset(y[a], 0, (size_t)on * sizeof(ar8030_ci16)), memset(y[a] + TONES - on, 0, (size_t)on * sizeof(ar8030_ci16));
                if (!a) {
                    burst *b = burst_near(at - (k * 2176.0 + 64.0) / g_rate);
                    if (k == 0u || k == 3u) g_dsp.of[0] = b;
                    if (k == 15u) g_dsp.of[1] = b;
                    if (k == 0u && b) b->looked++, b->looked_at = at - 64.0 / g_rate - b->at;
                }
            }
            us += took_ant * ANTS;
        }
        if (k < 3u) {
            if (k == 0u) {
                const uint32_t excl = DMEM(FPVOS_BURST_AT_CP_EXCL);
                int seen = 0, up;
                for (int a = 0; a < ANTS; a++) for (int i = 0; !(excl >> a & 1u) && i < TONES; i++) seen |= (y[a][i].i ^ (y[a][i].i >> 15)) | (y[a][i].q ^ (y[a][i].q >> 15));
                up = seen >= 16384 ? -2 : seen >= 8192 ? -1 : 0;
                for (; up < 6 && seen < 4096; up++) seen *= 2;
                g_dsp.st.num[FPVOS_BURST_UP] = up;
            }
            for (int a = 0; a < ANTS; a++) {
                shifted(y[a], TONES, g_dsp.st.num[FPVOS_BURST_UP]);
                memcpy((void *)(uintptr_t)(DMEM(FPVOS_BURST_AT_CP_YHEAD) + (k * ANTS + (uint32_t)a) * TONES * 4u), y[a], sizeof y[a]);
            }
            continue;
        }
        const int d = (int)k - 3;
        if (a1 & FPVOS_BURST_RAW) {
            memcpy(g_dsp.raw[d], y, sizeof y);
            continue;
        }
        if (!(a1 & FPVOS_BURST_KEPT)) {
            if (a1 & FPVOS_BURST_JOIN) memcpy(y, g_dsp.raw[d], sizeof y);
            for (int a = 0; a < ANTS; a++) shifted(y[a], TONES, g_dsp.st.num[FPVOS_BURST_UP]), in[a] = (const fpvos_cp_ci16 *)y[a];
            fpvos_cp_mrc_combine_row(in, w, ANTS, TONES, (fpvos_cp_ci16 *)z);
            us += a1 & FPVOS_BURST_JOIN ? 14.0 : a1 & FPVOS_BURST_KEEP ? 0.0 : 0.0;
            if (a1 & FPVOS_BURST_KEEP) {
                memcpy(g_dsp.stash[d], z, sizeof z);
                continue;
            }
        } else {
            memcpy(z, g_dsp.stash[d], sizeof z);
            us += 23.6;
        }
        if (d == 0) for (int i = 0; i < TONES; i++) g_dsp.st.power[i] = i < on || i >= TONES - on ? 0 : (int16_t)(MEM(wbuf + FPVOS_CP_W_POWER_OFF + 4u * (uint32_t)i) & 0xffffu);
        ar8030_burst_symbol_eq(t, &g_dsp.st, (int)k, z);
        g_dsp.last = (int)k;
        us += 9.0;
    }
    for (int i = 0; i < FPVOS_BURST_NUM_WORDS; i++) DMEM(FPVOS_BURST_AT_NUM + 4 * i) = (uint32_t)g_dsp.st.num[i];
    return us;
}
static double dsp_correct(void) {
    const ar8030_burst_tables *t = &g_tab[!g_dsp.mhz10];
    const uint32_t a1 = DMEM(0x10c), p0 = a1 & 0xffu, n = a1 >> 8, to = DMEM(0x118), half = g_dsp.last > 14, rate = DMEM(FPVOS_BURST_AT_NUM + 4 * FPVOS_BURST_RATE);
    const uint32_t harq_load = DMEM(FPVOS_BURST_AT_HARQ_LOAD), harq_save = DMEM(FPVOS_BURST_AT_HARQ_SAVE);
    const uint32_t harq_mask = DMEM(FPVOS_BURST_AT_HARQ_MASK), harq_shift = DMEM(FPVOS_BURST_AT_HARQ_SHIFT);
    int passes = (int)DMEM(0x114), took = 0;
    uint32_t at = DMEM(0x110);
    if (p0 == 0u) for (int i = 0; i < FPVOS_BURST_HEAD_WORDS; i++) DMEM(FPVOS_BURST_AT_HEAD + 4 * i) = 0u;
    for (int i = 0; i < FPVOS_BURST_NUM_WORDS; i++) g_dsp.st.num[i] = (int32_t)DMEM(FPVOS_BURST_AT_NUM + 4 * i);
    for (uint32_t p = p0; p < p0 + n; p++, at += 64u * FPVOS_BURST_VECS(rate)) {
        uint32_t word;
        const int do_load = (harq_load != 0u && ((harq_mask >> p) & 1u));
        const int16_t (*cin)[L] = do_load ? (const int16_t (*)[L])(uintptr_t)(harq_load + p * 9216u) : NULL;
        int16_t (*sout)[L] = harq_save != 0u ? (int16_t (*)[L])(uintptr_t)(harq_save + p * 9216u) : NULL;
        const int took1 = ar8030_burst_pair_harq(t, &g_dsp.st, (int)p, passes - took, cin, harq_shift, sout, &word, (uint8_t *)(uintptr_t)at);
        took += took1;
        DMEM(FPVOS_BURST_AT_HEAD + 4 * (FPVOS_BURST_H_FAILS + p)) = word;
    }
    DMEM(FPVOS_BURST_AT_HEAD + 4 * FPVOS_BURST_H_RATE) = rate;
    DMEM(FPVOS_BURST_AT_HEAD + 4 * FPVOS_BURST_H_HALF) = half;
    DMEM(FPVOS_BURST_AT_HEAD + 4 * FPVOS_BURST_H_PAIRS) = fpvos_burst_pairs(rate, (uint32_t)t->link);
    if (to) for (int i = 0; i < FPVOS_BURST_NUM_WORDS + FPVOS_BURST_HEAD_WORDS; i++)
        MEM(to + 4u * (uint32_t)i) = DMEM(i < FPVOS_BURST_NUM_WORDS ? FPVOS_BURST_AT_NUM + 4 * i : FPVOS_BURST_AT_HEAD + 4 * (i - FPVOS_BURST_NUM_WORDS));
    return (rate == 7u ? 9.0 : 7.4) * n + 7.3 * took; /* measured 2026-12-29: 7.1 to 7.7, 8.7 to 9.4, a pass 6.6 to 7.7 */
}
static double dsp_job(uint32_t op) {
    const uint32_t wide = (uint32_t)TG_S2DSP_DSP_MAGIC ^ FPVOS_BURST_MAGIC;
    switch (op) {
    case 1: return dsp_measure();
    case 2: return dsp_symbols();
    case 3: return dsp_correct();
    case 6: { /* a reply's symbol: anything but nothing */
        const uint32_t to = DMEM(0x10c);
        for (uint32_t i = 0; i < FPVOS_SLOT_SYM_SAMPLES; i++) MEM(to + 4u * i) = 0x00640064u;
        return 22.0;
    }
    case FPVOS_BURST_OP_LINK: g_dsp.mhz10 = DMEM(0x108) != 0u; break;
    case 9:
        g_dsp.magic = wide; /* (from here there is no way back to 5 MHz) */
        g_dsp.mhz10 = 0;
        break;
    default: fprintf(stderr, "twin: the DSP is asked for job %u\n", op); exit(2);
    }
    for (int w = 0; w < 2; w++) for (int i = 0; i < TONES; i++) { /* the symbols 0 there are */
        const int s = g_tab[!g_dsp.mhz10].sym0[w][i];
        DMEM(FPVOS_BURST_AT_SYM0 + 4 * (w * TONES + i)) = ((uint32_t)(s * FPVOS_BURST_SYM0_RE) & 0xffffu) | (uint32_t)(s * FPVOS_BURST_SYM0_IM) << 16;
    }
    return 300.0;
}

/* ---- The radio chip ---- */
static struct { double cmd_done, tx_at, tx_end; int head_seen; uint32_t slot; } g_l1c;
static void l1c_do(void) {
    const uint32_t op = MB->req_op, a0 = MB->req_args[0], a1 = MB->req_args[1], a2 = MB->req_args[2];
    uint32_t mask = a0 & 15u, steps = a1;
    if (op == FPVOS_L1C_CMD_SET_RATE) {
        g_rate = a0 == FPVOS_L1C_RATE_44M8 ? 44.8 : a0 == FPVOS_L1C_RATE_22M4 ? 22.4 : 11.2;
        g_cap_us = twin_us;
        g_wr0 += 1234560u;
        g_ring_words = a1 & FPVOS_L1C_FLAG_LONG && a0 != FPVOS_L1C_RATE_11M2 ? 71680u : 44800u;
        MB->door2_en = (a1 & FPVOS_L1C_FLAG_DOOR2) != 0u;
        MB->door2_ring_words = g_ring_words;
        MB->door2_wr0 = g_wr0;
        MB->rate_mode = a0;
        mask = 0u;
    } else if (op == FPVOS_L1C_CMD_SET_ANT_SW) {
        mask = 0u;
        if (!(a0 & 0x100u)) {
            MB->fem_lna_mask = (MB->fem_lna_mask & ~0xff0000u) | (a0 & 0x3fu) << 16;
            for (int a = 2; a < ANTS; a++) lane_set(a, g_lane[a][0].step, (int)fpvos_ant_phys((uint32_t)a, a0 & 3u));
            if (a1 & 4u) mask = a1 >> 8 & 15u, steps = a2;
        }
    } else if (op != FPVOS_L1C_CMD_SET_GAIN_STEPS) {
        mask = 0u;
    }
    for (int a = 0; a < ANTS; a++) if (mask >> a & 1u) {
        const int step = (int)(steps >> 8 * a & 63u);
        lane_set(a, step, g_lane[a][0].phys);
        MB->gain_idx[a] = (uint8_t)step;
    }
}
static double air_ticks(uint32_t lin) { /* linear ticks to the time nearest to now */
    const double now = fmod(twin_us * 122.88, (double)FPVOS_SCHED_WRAP);
    double d = lin - now;
    if (d > FPVOS_SCHED_WRAP / 2) d -= FPVOS_SCHED_WRAP;
    if (d < -(double)(FPVOS_SCHED_WRAP / 2)) d += FPVOS_SCHED_WRAP;
    return twin_us + d / 122.88;
}
static void air_hears(double tx, uint32_t slot);
static void l1c(void) {
    if (g_l1c.tx_end > 0.0) {
        if (!g_l1c.head_seen && twin_us >= g_l1c.tx_at + FPVOS_SLOT_SYM_AT / 4 / 5.6 - 6.0) {
            g_l1c.head_seen = 1;
            air_hears(g_l1c.tx_at, SC->slot[g_l1c.slot].addr);
        }
        if (twin_us < g_l1c.tx_end) return;
        g_l1c.tx_end = 0.0;
        if (SC->slot[g_l1c.slot].state == FPVOS_SLOT_PLAYING) SC->slot[g_l1c.slot].state = FPVOS_SLOT_FREE;
        SC->done++;
    }
    if (g_l1c.cmd_done > 0.0) {
        if (twin_us < g_l1c.cmd_done) return;
        g_l1c.cmd_done = 0.0;
        l1c_do();
        if (o_say > 3) printf("%9.3f ms: radio has done command %u\n", twin_us / 1000.0, MB->req_op);
        MB->rsp_status = FPVOS_L1C_OK;
        MB->rsp_seq = MB->req_seq;
    } else if (MB->req_seq != MB->rsp_seq) {
        g_l1c.cmd_done = twin_us + (MB->req_op == FPVOS_L1C_CMD_SET_RATE ? 350.0 : 40.0); /* (with the header chip's start a change of width takes 1,087 us from 20 to 40 MHz, as traced on the goggles on 2026-12-31) */
        return;
    }
    struct fpvos_sched *sc = SC; /* tx_poll_sched() of dsp/m7/l1c/txdfe.c */
    if (sc->enable != FPVOS_SCHED_MAGIC) return;
    if (sc->anchor_gen != sc->cur_gen) sc->next_tx = sc->anchor_tx, sc->next_frac = sc->anchor_frac, sc->cur_gen = sc->anchor_gen;
    const uint32_t now = (uint32_t)fmod(twin_us * 122.88, (double)FPVOS_SCHED_WRAP);
    uint32_t tx = sc->next_tx, frac = sc->next_frac, rem = 0u;
    for (int n = 0; n < 4; n++) {
        rem = fpvos_sched_sub(tx, now);
        if (rem >= 3000u && rem < FPVOS_SCHED_WRAP / 2u) break;
        sc->late++;
        fpvos_sched_advance(&tx, &frac, sc->period_q8);
    }
    sc->next_tx = tx, sc->next_frac = frac;
    if (rem >= FPVOS_SCHED_WRAP / 2u || rem > 90000u) return;
    const uint32_t seq = sc->consume_seq, k = seq & 1u;
    if (sc->slot[k].state != FPVOS_SLOT_READY || sc->slot[k].seq != seq) {
        if (rem > 16000u) return;
        sc->misses++;
    } else {
        sc->slot[k].state = FPVOS_SLOT_PLAYING;
        sc->last_slot = k;
        sc->consume_seq = seq + 1u;
        sc->fires++;
        g_l1c.tx_at = air_ticks(tx);
        g_l1c.tx_end = g_l1c.tx_at + (sc->burst_ticks + 6000u) / 122.88;
        g_l1c.head_seen = 0;
        g_l1c.slot = k;
    }
    fpvos_sched_advance(&tx, &frac, sc->period_q8);
    sc->next_tx = tx, sc->next_frac = frac;
}

/* ---- What the air unit makes of our replies, and what it sends next ---- */
static struct { long sent, heard, blank, stray, deaf; double off; } g_reply;
static void air_hears(double tx, uint32_t slot) {
    burst *b = 0;
    for (int i = 0; i < KEPT; i++) {
        burst *c = &g_burst[i];
        if (c->mhz && fabs(tx - c->at - 3245.0 - fpvos_width_shift(c->mhz)) < 40.0) b = c;
    }
    g_reply.sent++;
    uint32_t some = 0u;
    for (uint32_t i = 0; i < 2u * FPVOS_SLOT_SYM_SAMPLES; i++) some |= MEM(slot + FPVOS_SLOT_SYM_AT + 4u * i);
    if (!b) { g_reply.stray++; return; }
    g_reply.off = tx - b->at - 3245.0 - fpvos_width_shift(b->mhz);
    b->replied = 1;
    if (!some) { g_reply.blank++; b->replied = 2; return; }
    if (uniform() * 100.0 < o_deaf) { g_reply.deaf++; return; }
    b->heard = 1;
    g_reply.heard++;
    const uint32_t rate = MEM(slot + FPVOS_SLOT_MSG_AT + 4 * TWIN_W_RATE), width = MEM(slot + FPVOS_SLOT_MSG_AT + 4 * TWIN_W_ASKS);
    if (rate && !(rate & TWIN_TELLS)) {
        const int mcs = k_fpvos_rate[(rate & 0xffu) - 1u].mcs;
        if (mcs != g_air.to_mcs) g_air.to_mcs = mcs, g_air.rate_at = twin_us + 60e3; /* 60 ms from the request to the rate */
    }
    if (width == 2u) g_to_five = twin_us; /* (that width is not here) */
    if (width >= 3u && width <= 5u) {
        const int mhz = 5 << (width - 2u);
        if (mhz != g_air.to_mhz && !g_air.leaves) g_air.to_mhz = mhz, g_air.wide_at = twin_us + 60e3;
    }
}

/* ---- What is counted ---- */
enum { SEEN_MOST = 1 << 18 };
static uint8_t g_came[SEEN_MOST];           /* packet by packet: 1: it came whole; 2: too late */
static long    g_blocks_told, g_top = -1;
static struct { long pos, until; } g_wait[64];
static int     g_waits;
static long    g_late;
static struct { long bursts, halves[2], whole, first_lost, probe, gain, change, near, change_bursts, changes, unlooked, header, breaks, empty, passes, told, hot, hot_lost; } g_sum;
static twin_ap g_seen;
static double  g_last_break = -1e9;
static double  g_by_mhz[3], g_by_mcs[FPVOS_RATES], g_t_probe;

static void came(long pos) { /* as the host does: a packet that is missing is waited for for five blocks (fpvos_order.h) */
    if (pos < 0 || pos >= SEEN_MOST) return;
    if (g_came[pos] == 0) g_came[pos] = 1;
    for (int i = 0; i < g_waits; i++) if (g_wait[i].pos == pos) g_wait[i--] = g_wait[--g_waits];
    if (g_top < 0) { g_top = pos; return; }
    for (long p = g_top + 1; p < pos && g_waits < 64; p++) if (!g_came[p]) g_wait[g_waits].pos = p, g_wait[g_waits++].until = g_blocks_told + FPVOS_LOST_WAIT;
    if (pos > g_top) g_top = pos;
}
static void block_told(void) {
    g_blocks_told++;
    for (int i = 0; i < g_waits; i++) {
        if (g_blocks_told < g_wait[i].until) continue;
        g_came[g_wait[i].pos] = 2;
        g_late++;
        if (twin_us - g_last_break > 100e3) g_sum.breaks++;
        g_last_break = twin_us;
        if (o_say) printf("%9.3f ms: packet %ld is lost for good\n", twin_us / 1000.0, g_wait[i].pos);
        g_wait[i--] = g_wait[--g_waits];
    }
}
static double g_usb_done;
void twin_usb_sent(uint32_t at, uint32_t bytes) {
    g_usb_done = twin_us + 8.0 + bytes / 400.0;
    if (bytes != FPVOS_BURST_SLOT) return;
    const volatile uint32_t *h = (const volatile uint32_t *)(uintptr_t)at, *num = h + 16, *head = num + FPVOS_BURST_HEAD;
    const uint32_t rate = head[FPVOS_BURST_H_RATE], pairs = head[FPVOS_BURST_H_PAIRS], half = head[FPVOS_BURST_H_HALF];
    if (!rate || rate > FPVOS_BURST_RATES) return;
    uint32_t wrong = !pairs;
    for (uint32_t p = 0; p < pairs; p++) wrong |= fpvos_burst_fails(head[FPVOS_BURST_H_FAILS + p]), g_sum.passes += fpvos_burst_took(head[FPVOS_BURST_H_FAILS + p]);
    g_sum.told++;
    burst *b = g_dsp.of[half & 1u];
    if (!wrong) {
        uint8_t seq = 0;
        if (fpvos_lost_number((const volatile uint16_t *)(num) + FPVOS_BURST_BITS / 2, FPVOS_BURST_VECS(rate), &seq) != 1u) { /* (nothing at all is a code word too) */
            g_sum.empty++;
            block_told();
            return;
        }
        if (b) {
            const long pos = b->pos + (long)half;
            if (seq != (uint8_t)pos) { fprintf(stderr, "twin: burst %d, half %u: packet %u instead of %ld\n", b->n, half, seq, pos); exit(2); }
            b->halves[half & 1u] = 1;
            came(pos);
        }
    } else if (b) {
        b->halves[half & 1u] = -1;
    }
    block_told();
}

static void burst_over(burst *b) { /* two bursts later: nothing more comes of it */
    static double change_at = -1e9;
    if (b->first) change_at = b->at;
    const int lost0 = b->halves[0] != 1, lost1 = b->halves[1] != 1, change = b->at - change_at < 40e3;
    if (b->at < 200e3) return;
    g_sum.bursts++;
    g_sum.changes += b->first;
    g_sum.hot += b->hot != 0;
    if (!lost0 && !lost1) return;
    g_sum.hot_lost += b->hot != 0;
    g_sum.halves[0] += lost0, g_sum.halves[1] += lost1, g_sum.whole += lost0 && lost1;
    if (b->first) g_sum.first_lost++;
    if (change) g_sum.change++;
    else if (b->probe) g_sum.probe++;
    else if (b->gained) g_sum.gain++;
    if (!b->looked) g_sum.unlooked++;
    else if (!b->halves[0] && !b->halves[1]) g_sum.header++;
    if (o_say) printf("%9.3f ms: burst %d (%d MHz, MCS %d, %.0f dBm)%s%s%s%s%s: %s and %s, looked at %d times, last %+.1f us, reply %s\n", b->at / 1000.0, b->n, b->mhz, b->mcs, level_at(0, b->at),
                      b->first ? ", the first here" : "", change ? ", after a change of width" : "", b->probe ? ", a try of another antenna" : "", b->copy ? ", a copy" : "", b->hot ? ", overdriven" : "",
                      b->halves[0] == 1 ? "whole" : b->halves[0] ? "wrong" : "not read", b->halves[1] == 1 ? "whole" : b->halves[1] ? "wrong" : "not read",
                      b->looked, b->looked_at, b->heard ? "heard" : b->replied == 2 ? "taken back" : b->replied ? "not heard" : "none");
}

static void air_sends(void) {
    burst *last = g_air.n ? &g_burst[(g_air.n - 1) % KEPT] : 0;
    burst b = { .n = g_air.n, .at = g_air.next };
    if (g_air.n >= 2) burst_over(&g_burst[(g_air.n - 2) % KEPT]);
    int first = 0;
    if (g_air.leaves && --g_air.leaves == 0) { /* another width: a stop, and the clock goes on */
        const int from = g_air.mhz, to = g_air.to_mhz;
        const double stray = o_stray > 0 ? o_stray * (2.0 * uniform() - 1.0) : uniform() < 0.07 ? 14.0 + 6.0 * uniform() : 5.0 * (2.0 * uniform() - 1.0);
        b.at += (to == 40 && from != 40 ? -1400.0 : to != 40 && from == 40 ? 1400.0 : 0.0) + fpvos_wide_stops((uint32_t)from, (uint32_t)to)
                - (fpvos_width_shift(to) - fpvos_width_shift(from)) + stray;
        g_air.mhz = to;
        first = 1;
    }
    if (!g_air.leaves && g_air.to_mhz != g_air.mhz && twin_us >= g_air.wide_at) g_air.leaves = 2; /* this one and the next say so */
    if (g_air.to_mcs != g_air.mcs && twin_us >= g_air.rate_at) g_air.mcs = g_air.to_mcs;
    b.mhz = g_air.mhz, b.mcs = g_air.mcs, b.first = first, b.says = g_air.leaves != 0;
    if (!last) b.pos = 0;
    else if (last->heard || first) b.pos = last->pos + 2; /* (the last one at a width gets no reply and is not sent again; nor is the first at the next) */
    else if (last->copy || last->first) b.pos = last->first ? last->pos + 2 : last->pos, b.copy = !last->first;
    else b.pos = last->pos ? last->pos - 1 : 0, b.copy = 1;      /* fpvos_again.h: the second half of the one before, and its first */
    b.probe = (int)g_seen.probing;
    g_burst[g_air.n % KEPT] = b;
    g_air.n++;
    g_air.next = b.at + air_period(b.mhz);
    g_by_mhz[b.mhz == 40 ? 2 : b.mhz == 20] += air_period(b.mhz) * 1e-6;
    g_by_mcs[fpvos_rate_index(b.mcs)] += air_period(b.mhz) * 1e-6;
    if (o_say > 1) printf("%9.3f ms: sends burst %d, %d MHz, MCS %d, packets %ld and %ld%s%s\n", b.at / 1000.0, b.n, b.mhz, b.mcs, b.pos, b.pos + 1, b.copy ? ", a copy" : "", b.says ? ", and says that it goes" : "");
}

/* ---- Everything but the bridge, up to now ---- */
static double   g_cp_done, g_share[ANTS], g_shares;
static uint32_t g_cp_seen;
static double   g_cp_us = 512.0;
static void world(void) {
    g_in = 1;
    g_next = twin_us + 0.5;
    if (twin_us >= g_until) { g_in = 0; longjmp(g_out, 1); }
    while (twin_us + 700.0 >= g_air.next) air_sends(); /* (its pattern ahead of the burst takes 177 us) */
    const uint32_t op = DMEM(0x104);
    if (g_dsp.done > 0.0) {
        if (twin_us >= g_dsp.done) g_dsp.done = 0.0, DMEM(0x104) = 0u, DMEM(0x100) = g_dsp.magic;
    } else if (op) {
        g_dsp.done = twin_us + dsp_job(op);
        if (o_say > 3) printf("%9.3f ms: DSP job %u, %08x, until %.3f\n", twin_us / 1000.0, op, DMEM(0x10c), g_dsp.done / 1000.0);
    }
    if (g_cp_done > 0.0) {
        if (twin_us >= g_cp_done) {
            g_cp_done = 0.0;
            twin_cp_job();
            g_cp_seen = CP->ack_seq;
            for (int a = 0; a < ANTS; a++) if (g_seen.taken) g_share[a] += CP->out_share_q8[a] / 256.0;
            g_shares += g_seen.taken != 0u;
            if (o_say > 2 && CP->req_flags & FPVOS_CP_F_NEED_SAYS) {
                const volatile uint32_t *said = (const volatile uint32_t *)(uintptr_t)CP->req_said_addr + TONES;
                printf("%9.3f ms: header: command %u, leaves: %d\n", twin_us / 1000.0, fpvos_hop_command(20, said), fpvos_wide_says(20, said));
            }
            if (o_say > 2) printf("%9.3f ms: header: excluded %x, shares %u %u %u %u, m %u, signs %d, along %d of %d, power %d, rate %d, slopes %d %d\n", twin_us / 1000.0, CP->req_clip_mask, CP->out_share_q8[0], CP->out_share_q8[1], CP->out_share_q8[2], CP->out_share_q8[3], CP->req_m, CP->out_signs, CP->out_along, CP->out_all, CP->out_power_sum, CP->out_rate, CP->out_slope[0], CP->out_slope[1]);
        }
    } else if (CP->req_seq != g_cp_seen) {
        g_cp_done = twin_us + (CP->req_flags & FPVOS_CP_REQ_HEADER ? g_cp_us + 8.0 * uniform() : 170.0);
    }
    l1c();
    if (g_usb_done > 0.0 && twin_us >= g_usb_done) g_usb_done = 0.0, twin_usb_done();
    static double look;
    if (twin_us >= look) {
        look = twin_us + 50.0;
        const twin_ap was = g_seen;
        static double flap = 600e3;
        if (o_flap > 0.0 && twin_us >= flap) flap += 1e3 * o_flap, twin_ap_flap();
        twin_ap_look(&g_seen);
        g_t_probe += g_seen.probing ? 50e-6 : 0.0;
        if (g_seen.probing) g_burst[(g_air.n + KEPT - 1) % KEPT].probe = 1;
        if (g_to_five > 0.0) { g_in = 0; longjmp(g_out, 1); }
        if (was.mhz && !g_seen.mhz) { g_link_lost = 1; g_in = 0; longjmp(g_out, 1); }
        if (o_say && (was.overruns != g_seen.overruns || was.finds != g_seen.finds || was.gap != g_seen.gap || was.width != g_seen.width || was.rate_target != g_seen.rate_target))
            printf("%9.3f ms: bridge at %u MHz, wants %u MHz and rate %u, overruns %u, searches %u, gap %u\n", twin_us / 1000.0, g_seen.mhz, g_seen.width, g_seen.rate_target, g_seen.overruns & 0xfffu, g_seen.finds, g_seen.gap);
    }
    g_in = 0;
}

static void map(uintptr_t at, size_t n) {
    void *p = mmap((void *)at, n, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE | MAP_NORESERVE, -1, 0);
    if (p == (void *)at) return;
    fprintf(stderr, "twin: no room at %lx\n", (unsigned long)at);
    exit(2);
}
static void stuck(int sig) {
    void *b[32];
    fprintf(stderr, "twin: signal %d at %.1f us\n", sig, twin_us);
    backtrace_symbols_fd(b, backtrace(b, 32), 2);
    _exit(3);
}

int main(int argc, char **argv) {
    for (int i = 1; i < argc; i++) {
        size_t k = 0;
        const char *eq = strchr(argv[i], '=');
        while (eq && k < sizeof k_opt / sizeof *k_opt && (strlen(k_opt[k].name) != (size_t)(eq - argv[i]) || memcmp(k_opt[k].name, argv[i], (size_t)(eq - argv[i])))) k++;
        if (!eq || k == sizeof k_opt / sizeof *k_opt) {
            for (k = 0; k < sizeof k_opt / sizeof *k_opt; k++) fprintf(stderr, "%-9s %8g  %s\n", k_opt[k].name, *k_opt[k].v, k_opt[k].what);
            return 2;
        }
        *k_opt[k].v = atof(eq + 1);
    }
    signal(SIGSEGV, stuck), signal(SIGBUS, stuck), signal(SIGALRM, stuck);
    alarm((unsigned)(30.0 + 30.0 * o_secs));
    map(0x40000000u, 0x35000000u);
    map(0xe0000000u, 0x00100000u);
    g_rng ^= (uint64_t)(o_seed * 7919.0) * 0x9e3779b97f4a7c15ull;
    for (int i = 0; i < 20; i++) (void)uniform();
    for (int i = 0; i < NOISE; i++) g_noise[i] = (float)normal();
    ar8030_data_scrambler(g_white, sizeof g_white);
    if (ar8030_burst_tables_make(&g_tab[0], 2) || ar8030_burst_tables_make(&g_tab[1], 4)) return 2;
    air_make();

    twin_us = 1000.0;
    g_air.next = 1500.0 + 5000.0 * uniform();
    g_air.mhz = g_air.to_mhz = (int)o_mhz;
    g_air.mcs = g_air.to_mcs = (int)o_mcs;
    for (int a = 0; a < ANTS; a++) {
        const int step = (int)fmin(43.0, fmax(0.0, floor((level_at(0, 0.0) + 82.0) / 2.0)));
        for (int i = 0; i < 4; i++) g_lane[a][i] = (lane_is){ -1.0, step, (int)fpvos_ant_phys((uint32_t)a, 0u) };
        MB->gain_idx[a] = (uint8_t)step;
    }
    MB->state = FPVOS_L1C_STATE_RUNNING;
    twin_cp_ready();
    DMEM(0x100) = g_dsp.magic = (uint32_t)TG_S2DSP_DSP_MAGIC;
    g_until = o_secs * 1e6;
    const twin_start start = { (uint32_t)o_mhz, (uint32_t)o_most, (uint32_t)fpvos_rate_index((int)o_mcs), (int)o_fixed, (int)o_antennas, 0 };
    if (!setjmp(g_out)) {
        twin_ap_run(&start);
        fprintf(stderr, "twin: the bridge ended the stream at %.0f us: %s\n", twin_us, twin_ap_why());
        return 1;
    }
    long lost = g_late, all = 0;
    for (long p = 0; p <= g_top; p++) all++;
    printf("%.1f s%s: %ld bursts, halves not read %ld + %ld (whole bursts %ld), %ld packets of %ld lost for good, %ld breaks\n", twin_us * 1e-6, g_link_lost ? ", LINK LOST" : g_to_five > 0.0 ? ", then on to 5 MHz" : "", g_sum.bursts, g_sum.halves[0], g_sum.halves[1],
           g_sum.whole, lost, all, g_sum.breaks);
    printf("  bursts with a loss: in 40 ms after a change of width %ld (the first one %ld of %ld), else in a try of another antenna %ld, else as a gain changed %ld; never looked at %ld, no more than the header %ld\n",
           g_sum.change, g_sum.first_lost, g_sum.changes, g_sum.probe, g_sum.gain, g_sum.unlooked, g_sum.header);
    printf("  %.1f passes a half burst; bursts that overdrive a lane %ld, %ld of them with a loss\n  time at 10, 20, 40 MHz %.1f %.1f %.1f s; at MCS", (double)g_sum.passes / g_sum.told, g_sum.hot, g_sum.hot_lost, g_by_mhz[0], g_by_mhz[1], g_by_mhz[2]);
    for (int i = 0; i < FPVOS_RATES; i++) printf(" %d: %.1f", k_fpvos_rate[i].mcs, g_by_mcs[i]);
    printf(" s\n  replies %ld, heard %ld, taken back %ld, at no burst's time %ld; the last %+.1f us off; scheduler: missed %u, late %u\n", g_reply.sent, g_reply.heard, g_reply.blank, g_reply.stray, g_reply.off, SC->misses, SC->late);
    printf("  bridge: overruns %u, searches %u, looks %u, asked %u, short of time %u, changes of width %u, of rate %u down; tries of an antenna %u (%.1f %% of the time), switches %u; gain steps %u %u %u %u; shares %.2f %.2f %.2f %.2f\n",
           g_seen.overruns & 0xfffu, g_seen.finds, g_seen.looks, g_seen.asked, g_seen.short_of, g_seen.moves, g_seen.falls, g_seen.probes, 1e8 * g_t_probe / twin_us, g_seen.switches, g_seen.down[0], g_seen.down[1], g_seen.down[2], g_seen.down[3], g_share[0] / g_shares, g_share[1] / g_shares, g_share[2] / g_shares, g_share[3] / g_shares);
    if (o_say) printf("  %ld basic blocks, %ld registers\n", g_blocks, g_regs);
    return g_link_lost || (o_allow >= 0.0 && (double)g_sum.whole > o_allow);
}
