/*
 * ar8030_burst.c — our burst DSP image's work in C. See ar8030_burst.h.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "ar8030_burst.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "ar8030_rx_wide.h"

enum { L = AR8030_LDPC_N, Z = AR8030_LDPC_Z, S = FPVOS_BURST_HALF, MOST = AR8030_BURST_TONES };

static ar8030_ldpc_rate rate_code(int rate) { return rate == 7 ? AR8030_LDPC_R23 : rate == 2 || rate == 4 ? AR8030_LDPC_R34 : AR8030_LDPC_R12; }
/* The word of a pair's table that bit i's cell is in, and how far up */
static size_t cell_at(int rate, int pair, int half, int i) { return fpvos_burst_cells((uint32_t)rate, (uint32_t)pair) / 4u + (size_t)(half * FPVOS_BURST_THIN + i / 32 * 16 + i % 16); }
static int cell_up(int i) { return i % 32 / 16 * 16; }

int ar8030_burst_tables_make(ar8030_burst_tables *t, int link) {
    const int m = link, on = FPVOS_BURST_ON(link); /* (all but `t` is the link's own here) */
    static uint16_t pilots[24 * AR8030_BURST_PILOTS], data[24 * AR8030_DATA_MOST];
    static int8_t signs[24 * AR8030_BURST_PILOTS];
    static uint8_t in_phase[24 * AR8030_DATA_MOST], quadrature[24 * AR8030_DATA_MOST];
    static uint32_t map[AR8030_BURST_WORDS * L];
    static uint16_t narrow[12 * L]; /* MCS 10 */
    if (m != 1 && m != 2 && m != 4) return -1;
    memset(t, 0, sizeof *t);
    t->link = link;
    t->m = m == 1 ? 1 : 4;
    t->tones = t->m * FPVOS_BURST_TONES;
    t->fft = t->m == 4 ? 2048 : 1024;
    t->symbol = t->fft + t->fft / 16;
    const int np = m * FPVOS_BURST_PILOTS, nd = m * AR8030_WIDE_DATA_TONES, mhz = 5 * m, mid = 216 * m + 1;
    if (m == 1) ar8030_gen_pilots_5m(pilots, signs, data);
    else ar8030_tones_wide(mhz, pilots, signs, data, in_phase, quadrature);
    if (m > 1) { /* places to a row's: without the first, which is not used, and the middle */
        for (int i = 0; i < 24 * np; i++) pilots[i] = (uint16_t)(pilots[i] - 1 - (pilots[i] > mid));
        for (int i = 0; i < 24 * nd; i++) data[i] = (uint16_t)(data[i] - 1 - (data[i] > mid));
    }
    uint8_t seq[FPVOS_BURST_PERIOD] = { 0, 0, 0, 1, 0, 1, 1, 1, 0, 0, 0 }, u[FPVOS_BURST_PERIOD], v[FPVOS_BURST_PERIOD]; /* ar8030_tone_signs() */
    for (int i = 11; i < FPVOS_BURST_PERIOD; i++) seq[i] = seq[i - 11] ^ seq[i - 2];
    const int before = m == 1 ? -216 : m == 2 ? 0 : 432;
    for (int s = 0; s < 24; s++) {
        for (int i = 0; i < t->m * FPVOS_BURST_PILOTS; i++) { /* 18 apart, the missing tone in the middle counted: so they go on outside the link's */
            const int own = i - on / 18, at = pilots[s * np] + 18 * i;
            t->pilots[s][i] = (uint16_t)(at - (at > t->tones / 2));
            if (own < 0 || own >= np) continue;
            if (t->pilots[s][i] != pilots[s * np + own] + on) return -1;
            t->signs[s][i] = signs[s * np + own];
        }
        for (int i = 0; i < t->tones; i++) {
            const int tone = i - t->tones / 2 + (i >= t->tones / 2);
            t->turned[s][i] = !seq[(tone - s - before + 2 * FPVOS_BURST_PERIOD) % FPVOS_BURST_PERIOD];
        }
    }
    fpvos_burst_seq(u, v);
    for (int w = 0; w < 2; w++) for (int i = 0; i < m * FPVOS_BURST_TONES; i++) t->sym0[w][on + i] = (int8_t)fpvos_burst_sym0(u, v, m, w ? 0 : FPVOS_BURST_ID_BUILT, i);
    if (m == 1) {
        t->rates = 0x4f;
        for (int i = 0; i < FPVOS_MARKS; i++) { /* there: 3, 5, 6, 8, 10 */
            const unsigned was = ar8030_rate_marks[i].positive;
            t->mark[t->marks].at = ar8030_rate_marks[i].at;
            t->mark[t->marks++].positive = (uint8_t)((was >> 2 & 3u) | (was & 3u) << 2 | (was >> 4 & 1u) << 6);
        }
    } else {
        t->rates = 0x7f;
        const ar8030_mark_wide *k = m == 4 ? ar8030_marks_20m : ar8030_marks_10m;
        for (int i = 0; i < (m == 4 ? AR8030_MARKS_20M : AR8030_MARKS_10M); i++) {
            t->mark[t->marks].at = (uint16_t)(k[i].tone + t->tones / 2 - (k[i].tone > 0));
            t->mark[t->marks++].positive = k[i].positive;
        }
    }
    for (int r = 0; r < FPVOS_BURST_RATES; r++) {
        if (!(t->rates >> r & 1)) continue;
        const int mcs = ar8030_rates_wide[r], pairs = (int)fpvos_burst_pairs((uint32_t)r + 1u, (uint32_t)m), words = 2 * pairs, twice = mcs == -1;
        const int bits = r == 6 ? 6 : r < 2 ? 4 : r < 4 ? 2 : 1, own = twice ? nd / 2 : nd, all = S * own * bits, each = bits > 1 ? bits / 2 : 1;
        int turn[AR8030_LDPC_COLS];
        ar8030_ldpc_turns(rate_code(r + 1), turn);
        if (m == 1) {
            if (ar8030_interleaver(mcs, narrow) != words) return -1;
            for (int i = 0; i < words * L; i++) map[i] = narrow[i];
        } else if (ar8030_interleaver_wide(mhz, mcs, map) != words) return -1;
        for (int p = 0; p < pairs; p++) {
            for (int i = 0; i < L; i++) {
                const int from = p * L + i / Z * Z + (i % Z + turn[i / Z]) % Z, at = (int)map[from], s = at / (own * bits), b = at % bits;
                if ((int)map[from + pairs * L] != (at + all / 2) % all) return -1;
                for (int half = 0; half <= twice; half++) {
                    const int j = at / bits % own + half * own;
                    if (data[s * nd + j] != data[(s + 12) * nd + j]) return -1;
                    const int tone = data[s * nd + j] + on;
                    const uint32_t cell = (uint32_t)(r == 6 ? ((b / 2 * (S / 2) + s % (S / 2)) * t->tones + tone) | s / (S / 2) << 15 :
                                                     ((r < 2 ? b / 2 : b % each * 2 + b / each) * S + s) * t->tones + tone);
                    if (cell > 0xffffu || (fpvos_burst_high((uint32_t)r + 1u) && b % 2 != FPVOS_BURST_ODD(from))) return -1;
                    (fpvos_burst_high((uint32_t)r + 1u) ? t->cells : t->thin)[cell_at(r + 1, p, half, i)] |= cell << cell_up(i);
                }
            }
        }
    }
    return 0;
}

int ar8030_burst_cell(const ar8030_burst_tables *t, int rate, int pair, int half, int i) {
    const int high = (int)fpvos_burst_high((uint32_t)rate), cell = (int)((high ? t->cells : t->thin)[cell_at(rate, pair, half, i)] >> cell_up(i) & 0xffffu);
    if (!high) return cell;
    int turn[AR8030_LDPC_COLS];
    ar8030_ldpc_turns(rate_code(rate), turn);
    const int odd = FPVOS_BURST_ODD(i + turn[i / Z]);
    if (rate < 3) return cell + 2 * S * t->tones * odd;
    const int at = cell & 0x7fff, bit = at / (S / 2 * t->tones) * 2 + odd; /* I's three bits, then Q's */
    return ((bit % 3 * 2 + bit / 3) * S + (cell >> 15) * (S / 2)) * t->tones + at % (S / 2 * t->tones);
}

int ar8030_burst_sym0_row(int m, uint8_t id, uint32_t row[MOST]) {
    uint8_t u[FPVOS_BURST_PERIOD], v[FPVOS_BURST_PERIOD];
    fpvos_burst_seq(u, v);
    for (int i = 0; i < m * FPVOS_BURST_TONES; i++) {
        const int sign = fpvos_burst_sym0(u, v, m, id, i);
        row[i] = ((uint32_t)(sign * FPVOS_BURST_SYM0_RE) & 0xffffu) | (uint32_t)(sign * FPVOS_BURST_SYM0_IM) << 16;
    }
    return m * FPVOS_BURST_TONES;
}

static ar8030_ci16 half_word(uint32_t w) { return (ar8030_ci16){ (int16_t)(w & 0xffffu), (int16_t)(w >> 16) }; }
/* a * conj(b) / 32768 and a * b / 32768, rounded down */
static ar8030_ci16 mulc16(ar8030_ci16 a, ar8030_ci16 b) {
    return (ar8030_ci16){ (int16_t)((a.i * b.i + a.q * b.q) >> 15), (int16_t)((a.q * b.i - a.i * b.q) >> 15) };
}
static ar8030_ci16 mul16(ar8030_ci16 a, ar8030_ci16 b) {
    return (ar8030_ci16){ (int16_t)((a.i * b.i - a.q * b.q) >> 15), (int16_t)((a.i * b.q + a.q * b.i) >> 15) };
}
static int16_t clip16(float v) { return (int16_t)(v > 32767.0f ? 32767 : v < -32768.0f ? -32768 : (int)floorf(v + 0.5f)); }

void ar8030_burst_row(const ar8030_burst_tables *t, const uint32_t turns[FPVOS_BURST_TURN_WORDS], const ar8030_ci16 dc[2], const ar8030_ci16 (*x)[2], ar8030_ci16 *row) {
    const ar8030_ci16 *const each[2] = { &x[0][0], &x[0][1] };
    ar8030_burst_row_n(t, turns, dc, each, 2, 2, row);
}

void ar8030_burst_bend(ar8030_ci16 v[2048], int k, uint32_t b[FPVOS_BEND_WORDS]) {
    enum { N = 2048 };
    const uint32_t how = b[FPVOS_BEND_HOW];
    const int up = 1 << b[FPVOS_BEND_UP], sums = 1 << b[FPVOS_BEND_UP_SUMS], limit = half_word(b[FPVOS_BEND_LIMIT]).i;
    const ar8030_ci16 a = half_word(b[FPVOS_BEND_A]), sq = half_word(b[FPVOS_BEND_B]);
    if ((how & FPVOS_BEND_SIZES) && (k == 3 || k == 4)) {
        int32_t s = 0, ss = 0;
        for (int i = 0; i < N; i++) {
            const ar8030_ci16 p = { (int16_t)(mulc16(v[i], v[i]).i * sums), 0 };
            s += (uint16_t)p.i, ss += (uint16_t)mulc16(p, p).i;
        }
        b[FPVOS_BEND_SIZE + 2 * (k - 3)] = (uint32_t)s, b[FPVOS_BEND_SIZE + 2 * (k - 3) + 1] = (uint32_t)ss;
    }
    if (!(how & FPVOS_BEND_ON)) return;
    for (int i = 0; i < N; i++) {
        const int16_t p = mulc16(v[i], v[i]).i;
        const ar8030_ci16 q = { (int16_t)(p * up), 0 }, t = mul16(sq, q);
        const ar8030_ci16 f = { p < limit ? (int16_t)(t.i + a.i) : (int16_t)0, (int16_t)(t.q + a.q) }, g = mul16(f, q);
        const ar8030_ci16 d = mul16(v[i], g);
        v[i] = (ar8030_ci16){ (int16_t)(v[i].i + d.i * 16), (int16_t)(v[i].q + d.q * 16) };
    }
}

void ar8030_burst_row_ant(const ar8030_burst_tables *t, const uint32_t *turns, ar8030_ci16 dc, const ar8030_ci16 *x, int stride, ar8030_ci16 *row) {
    static ar8030_cf z[2048];
    const int n = t->fft, half = t->tones / 2, times = 1 << turns[FPVOS_BURST_TIMES];
    for (int k = 0; k < n; k++) {
        const ar8030_ci16 s = x[k * stride], v = { (int16_t)(s.i * times - dc.i), (int16_t)(s.q * times - dc.q) };
        /* Carrier derotation only (unity antenna weight: COARSE[0] is expected to be unity-weight carrier turn). */
        const ar8030_ci16 w = mul16(half_word(turns[FPVOS_BURST_FINE + k % 64]), half_word(turns[FPVOS_BURST_COARSE + k / 64]));
        const ar8030_ci16 p = mul16(v, w);
        z[(k - n / 32) & (n - 1)] = (ar8030_cf){ (float)p.i, (float)p.q };
    }
    ar8030_fft(z, n);
    for (int i = 0; i < t->tones; i++) {
        const ar8030_cf v = z[i < half ? n - half + i : i - half + 1];
        row[i] = (ar8030_ci16){ clip16(v.re * 8.0f / (float)n), clip16(v.im * 8.0f / (float)n) };
    }
}

void ar8030_burst_row_n(const ar8030_burst_tables *t, const uint32_t *turns, const ar8030_ci16 *dc, const ar8030_ci16 *const *x, int ants, int stride, ar8030_ci16 *row) {
    ar8030_burst_row_bent(t, turns, dc, x, ants, stride, 0, 0, row);
}
void ar8030_burst_row_bent(const ar8030_burst_tables *t, const uint32_t *turns, const ar8030_ci16 *dc, const ar8030_ci16 *const *x, int ants, int stride, int sym,
                           uint32_t *b, ar8030_ci16 *row) {
    static ar8030_cf z[2048];
    static ar8030_ci16 s16[2048];
    const int n = t->fft, half = t->tones / 2, times = 1 << turns[FPVOS_BURST_TIMES];
    for (int k = 0; k < n; k++) {
        int re = 0, im = 0;
        for (int a = 0; a < ants; a++) {
            const ar8030_ci16 s = x[a][k * stride], v = { (int16_t)(s.i * times - dc[a].i), (int16_t)(s.q * times - dc[a].q) };
            const ar8030_ci16 w = mul16(half_word(turns[FPVOS_BURST_FINE + k % 64]), half_word(turns[fpvos_burst_coarse((uint32_t)a) + k / 64])), p = mul16(v, w);
            re += p.i, im += p.q;
        }
        s16[k] = (ar8030_ci16){ (int16_t)re, (int16_t)im };
    }
    if (b && n == 2048) ar8030_burst_bend(s16, sym, b);
    for (int k = 0; k < n; k++) z[(k - n / 32) & (n - 1)] = (ar8030_cf){ (float)s16[k].i, (float)s16[k].q };
    ar8030_fft(z, n);
    for (int i = 0; i < t->tones; i++) {
        const ar8030_cf v = z[i < half ? n - half + i : i - half + 1];
        row[i] = (ar8030_ci16){ clip16(v.re * 8.0f / (float)n), clip16(v.im * 8.0f / (float)n) };
    }
}

/* A raised cosine over 11 tones, sum 2, mirrored at the ends */
static void smooth(const ar8030_ci16 *x, ar8030_ci16 *y, int n) {
    static const int16_t w[6] = { 10922, 10191, 8192, 5461, 2731, 732 };
    for (int t = 0; t < n; t++) {
        ar8030_ci16 sum = mulc16(x[t], (ar8030_ci16){ w[0], 0 });
        for (int i = 1; i < 6; i++) {
            const ar8030_ci16 a = x[t - i < 0 ? i - t : t - i], b = x[t + i >= n ? 2 * n - 2 - t - i : t + i];
            const ar8030_ci16 p = mulc16((ar8030_ci16){ (int16_t)(a.i + b.i), (int16_t)(a.q + b.q) }, (ar8030_ci16){ w[i], 0 });
            sum.i = (int16_t)(sum.i + p.i);
            sum.q = (int16_t)(sum.q + p.q);
        }
        y[t] = sum;
    }
}
/* That over the link's own tones, and nothing beside them */
static void smooth_own(const ar8030_burst_tables *t, const ar8030_ci16 *x, ar8030_ci16 *y) {
    const int on = FPVOS_BURST_ON(t->link);
    memset(y, 0, (size_t)t->tones * sizeof *y);
    smooth(x + on, y + on, t->link * FPVOS_BURST_TONES);
}

static void channel(const ar8030_burst_tables *t, ar8030_burst_state *st) {
    static ar8030_ci16 first[MOST], sum[MOST], h[MOST];
    const int n = t->tones;
    int32_t *num = st->num;
    for (int i = 0; i < n; i++) {
        const int s = t->sym0[st->signs][i];
        first[i] = mulc16(st->head[0][i], (ar8030_ci16){ (int16_t)(s * FPVOS_BURST_SYM0_RE), (int16_t)(s * FPVOS_BURST_SYM0_IM) });
    }
    smooth_own(t, first, h);
    memcpy(sum, first, sizeof sum);
    for (int s = 1; s < 3; s++) {
        for (int i = 0; i < n; i++) {
            const ar8030_ci16 v = st->head[s][i];
            const int m = mulc16(v, h[i]).i < 0 ? -1 : 0;
            sum[i].i = (int16_t)(sum[i].i + (v.i ^ m) - m);
            sum[i].q = (int16_t)(sum[i].q + (v.q ^ m) - m);
        }
    }
    smooth_own(t, sum, st->h);
    num[FPVOS_BURST_SLOPE] = num[FPVOS_BURST_SLOPE + 1] = num[FPVOS_BURST_POWER] = num[FPVOS_BURST_ALONG] = num[FPVOS_BURST_ALL] = 0;
    for (int i = 0; i < n; i++) {
        const ar8030_ci16 slope = mulc16(i + 1 < n ? st->h[i + 1] : (ar8030_ci16){ 0, 0 }, st->h[i]);
        for (int s = 0; s < 3; s++) st->said[s][i] = mulc16(s ? st->head[s][i] : first[i], st->h[i]);
        num[FPVOS_BURST_SLOPE] += slope.i;
        num[FPVOS_BURST_SLOPE + 1] += slope.q;
        num[FPVOS_BURST_POWER] += st->power[i] = mulc16(st->h[i], st->h[i]).i;
        num[FPVOS_BURST_ALONG] += st->said[0][i].i;
        num[FPVOS_BURST_ALL] += abs(st->said[0][i].i) + abs(st->said[0][i].q);
    }
}

static void header(const ar8030_burst_tables *t, ar8030_burst_state *st) {
    int32_t *num = st->num;
    channel(t, st);
    const int32_t along = num[FPVOS_BURST_ALONG], all = num[FPVOS_BURST_ALL];
    if (!FPVOS_SYM0_SURE(along, all)) { /* the other symbol 0, if it fits better */
        st->signs ^= 1;
        channel(t, st);
        if ((num[FPVOS_BURST_ALONG] >> 11) * (all >> 11) < (along >> 11) * (num[FPVOS_BURST_ALL] >> 11)) {
            st->signs ^= 1;
            channel(t, st);
        }
    }
    num[FPVOS_BURST_SIGNS] = st->signs;
    int32_t sum[AR8030_RATES_WIDE] = { 0 }, most = INT32_MIN;
    for (int k = 0; k < t->marks; k++) {
        const int at = t->mark[k].at, v = st->said[1 + at / t->tones][at % t->tones].i;
        for (int r = 0; r < AR8030_RATES_WIDE; r++) sum[r] += t->mark[k].positive >> r & 1 ? v : -v;
    }
    for (int r = 0; r < AR8030_RATES_WIDE; r++) if ((t->rates >> r & 1) && sum[r] > most) most = sum[r], num[FPVOS_BURST_RATE] = r + 1;
    /* The points' scale, by the channel's power: the pilots' sum should be a 792nd of it. As in ar8030_soft_words(), where the
     * strongest symbol gives it; so one may be louder here, by half in power and still scaled in full. */
    const int32_t power = num[FPVOS_BURST_POWER] / t->link, mean = power >> 4, due = (power >> 9) * 21183 >> 15;
    num[FPVOS_BURST_LESS] = mean > 5829 ? 191010960 / mean : 32767;
    if (num[FPVOS_BURST_RATE] == 7) num[FPVOS_BURST_LESS] = num[FPVOS_BURST_LESS] * 31978 >> 15; /* 4 / sqrt(42), not 2 / sqrt(10) */
    int up = -8;
    for (uint32_t high = ((uint32_t)(due * due) + (uint32_t)(due * due) / 2u) >> 8; up < 15 && high < 1u << 23; up++) high <<= 1;
    num[FPVOS_BURST_SHIFT] = up;
    num[FPVOS_BURST_DUE] = due;
}

/* What a symbol's pilots say about the channel now. Reflections that move turn against the direct path, up to twice in a
 * burst, and other tones by other angles: what the header told is then no longer true at the end (test/ar8030_burst_fade.c).
 *
 * Each pilot, turned back and sized by the pilots' sum so that all together are what the channel makes them, tells how far h is off at
 * its tone. That is smoothed over 7 pilots, and taken over in part: in a straight line between two places 16 tones apart, a vector.
 * Only the shape follows: how loud and how turned a symbol is as a whole the sum goes on telling, as the borders of the points and the
 * weight of a symbol hang on it.
 *
 * How much is taken over: of noise alone the smoothing leaves 3/16 of the power, 0.43 of the size, of a channel that has moved nearly
 * all. The less is left, the less there is to follow, and the more following would only bring noise into h.
 *
 * All in 16 bits, as on the DSP. */
#ifndef FOLLOW_LITTLE
#define FOLLOW_LITTLE 31 /* 1/64 of the size left: a 16th is taken over */
#define FOLLOW_SOME   36 /* a quarter, above that half */
#endif
#define REST_MOST     14000 /* a tone can become 1.7 times as strong as the header had it; twice this and the largest step fit into 16 bits on the DSP */
static ar8030_ci16 add16(ar8030_ci16 a, ar8030_ci16 b) { return (ar8030_ci16){ (int16_t)(a.i + b.i), (int16_t)(a.q + b.q) }; }
static ar8030_ci16 sub16(ar8030_ci16 a, ar8030_ci16 b) { return (ar8030_ci16){ (int16_t)(a.i - b.i), (int16_t)(a.q - b.q) }; }
static int32_t doubled(int32_t *re, int32_t *im) { /* up to 14 bits; how often */
    int32_t seen = (*re ^ (*re >> 31)) | (*im ^ (*im >> 31)), n = 0;
    for (; n < 6 && seen < 8192; n++) seen *= 2, *re *= 2, *im *= 2;
    return n;
}
static void follow(const ar8030_burst_tables *t, ar8030_burst_state *st, int d, const ar8030_ci16 *row) {
    static const int16_t w[4] = { 8192, 6992, 4096, 1200 }; /* a raised cosine, sum 1 */
    const int np = t->m * FPVOS_BURST_PILOTS, due = st->num[FPVOS_BURST_DUE];
    ar8030_ci16 x[AR8030_BURST_PILOTS], was[AR8030_BURST_PILOTS], off[AR8030_BURST_PILOTS], even[AR8030_BURST_PILOTS], node[MOST / 16 + 1];
    int32_t raw = 0, left = 0, re = 0, im = 0;
    for (int j = 0; j < np; j++) {
        x[j] = row[t->pilots[d][j]], was[j] = st->h[t->pilots[d][j]];
        const ar8030_ci16 v = mulc16(x[j], was[j]);
        re += v.i * t->signs[d][j], im += v.q * t->signs[d][j];
    }
    re *= t->m / t->link, im *= t->m / t->link; /* (10 MHz: half of the pilots are there) */
    re >>= 4 + t->m / 2, im >>= 4 + t->m / 2; /* / 16 m */
    const int32_t half = due << doubled(&re, &im) >> 1, size = (int32_t)(((uint32_t)(re * re) + (uint32_t)(im * im)) >> 13);
    if (half > 32767 || size < 4096 || size < half * half >> 13) return; /* below half of what it should be a symbol tells nothing */
    const int32_t r = half * 22528 / size; /* 15 bits */
    const ar8030_ci16 g = { (int16_t)(re * r >> 13), (int16_t)(im * r >> 13) };
    for (int j = 0; j < np; j++) { /* in units of 4 */
        const ar8030_ci16 z = mulc16(x[j], g);
        const int s = t->signs[d][j];
        off[j].i = (int16_t)(2 * s * z.i - (was[j].i >> 2));
        off[j].q = (int16_t)(2 * s * z.q - (was[j].q >> 2));
        raw += abs(off[j].i) + abs(off[j].q);
    }
    for (int j = 0; j < np; j++) {
        even[j] = mulc16(off[j], (ar8030_ci16){ w[0], 0 });
        for (int k = 1; k < 4; k++) /* mirrored at the ends */
            even[j] = add16(even[j], mulc16(add16(off[j - k < 0 ? k - j : j - k], off[j + k >= np ? 2 * np - 2 - j - k : j + k]), (ar8030_ci16){ w[k], 0 }));
        left += abs(even[j].i) + abs(even[j].q);
    }
    /* Every 16th tone, between the pilots around it; they are 18 apart, the missing one in the middle counted */
    const int first = t->pilots[d][0];
    for (int v = 0; v <= t->tones / 16; v++) {
        const int at = 16 * v + (16 * v >= t->tones / 2) - first, j = at < 0 ? 0 : at / 18 < np - 1 ? at / 18 : np - 1, k = j + 1 < np ? j + 1 : j;
        node[v] = add16(even[j], mulc16(sub16(even[k], even[j]), (ar8030_ci16){ (int16_t)(at < 0 ? 0 : (at - 18 * j) * 1820 & 32767), 0 }));
    }
    const int up = 64 * left < FOLLOW_LITTLE * raw ? -2 : 64 * left < FOLLOW_SOME * raw ? 0 : 1;
    for (int i = 0; i < t->tones; i++) {
        const ar8030_ci16 a = node[i / 16], c = add16(a, mulc16(sub16(node[i / 16 + 1], a), (ar8030_ci16){ (int16_t)(i % 16 * 2048), 0 }));
        st->h[i] = add16(st->h[i], (ar8030_ci16){ (int16_t)(up < 0 ? c.i >> 2 : c.i * (1 << up)), (int16_t)(up < 0 ? c.q >> 2 : c.q * (1 << up)) });
        st->power[i] = mulc16(st->h[i], st->h[i]).i;
    }
}

/* The same behind the CP's weights, 20 and 40 MHz. Those are the header's for the whole burst, and what has become of the channel since is one number a
 * tone, `rest`: the combined signal by what the header promised, `told`. It is smooth over the tones, so every 16th is enough. (Until 2026-12-31 the CP made
 * new weights of the pilots: at 40 MHz one set a burst came in time, and second halves were lost close by and fast.)
 *
 * As in follow() each pilot, turned back and sized by all of them together, tells how far off that is. What it tells is counted in the received signal,
 * smoothed, and only then divided by what was promised around there: so weak tones do not drown the others. */
static ar8030_ci16 rest_at(const ar8030_burst_state *st, int i) {
    const ar8030_ci16 a = st->rest[i / 16];
    return add16(a, mulc16(sub16(st->rest[i / 16 + 1], a), (ar8030_ci16){ (int16_t)(i % 16 * 2048), 0 }));
}
static int16_t part(int v, int of) { /* 2048 times v / of, less than 1 */
    int n = abs(v), q = 0;
    if (of < 16) of = 16;
    if (n > of - 1) n = of - 1;
    for (int i = 0; i < 11; i++) {
        n = 2 * n - of, q = 2 * q + (n >= 0);
        if (n < 0) n += of;
    }
    return (int16_t)(v < 0 ? -q : q);
}
static int16_t within(int v) { return (int16_t)(v > REST_MOST ? REST_MOST : v < -REST_MOST ? -REST_MOST : v); }
void ar8030_burst_rest(const ar8030_burst_tables *t, ar8030_burst_state *st, int d, ar8030_ci16 *row) {
    static const int16_t w[4] = { 8192, 6992, 4096, 1200 };
    const int np = t->m * FPVOS_BURST_PILOTS, due = st->num[FPVOS_BURST_DUE];
    ar8030_ci16 x[AR8030_BURST_PILOTS], was[AR8030_BURST_PILOTS], off[AR8030_BURST_PILOTS], even[AR8030_BURST_PILOTS];
    int16_t told[AR8030_BURST_PILOTS];
    int32_t raw = 0, left = 0, re = 0, im = 0;
    if (d == 0) {
        memcpy(st->told, st->power, sizeof st->told);
        for (int v = 0; v <= t->tones / 16; v++) st->rest[v] = (ar8030_ci16){ 8192, 0 };
    }
    for (int j = 0; j < np; j++) {
        const int at = t->pilots[d][j];
        x[j] = row[at], was[j] = rest_at(st, at), told[j] = st->told[at];
        const ar8030_ci16 v = mulc16(x[j], was[j]);
        re += v.i * t->signs[d][j], im += v.q * t->signs[d][j];
    }
    re *= t->m / t->link, im *= t->m / t->link;
    re >>= 3 + t->m / 2, im >>= 3 + t->m / 2; /* / 8 m: the products are half of what the row will be */
    const int32_t half = due << doubled(&re, &im) >> 1, size = (int32_t)(((uint32_t)(re * re) + (uint32_t)(im * im)) >> 13);
    if (half <= 32767 && size >= 4096 && size >= half * half >> 15) { /* a quarter here: with the header's weights the antennas come apart in time */
        const int32_t r = half * 22528 / size;
        const ar8030_ci16 g = { (int16_t)(re * r >> 13), (int16_t)(im * r >> 13) };
        for (int j = 0; j < np; j++) { /* in units of 4 */
            const ar8030_ci16 z = mulc16(x[j], g), h = mulc16(was[j], (ar8030_ci16){ told[j], 0 });
            const int s = t->signs[d][j];
            off[j] = (ar8030_ci16){ (int16_t)(2 * s * z.i - h.i), (int16_t)(2 * s * z.q - h.q) };
            raw += abs(off[j].i) + abs(off[j].q);
        }
        for (int j = 0; j < np; j++) {
            int16_t of = mulc16((ar8030_ci16){ (int16_t)(told[j] >> 2), 0 }, (ar8030_ci16){ w[0], 0 }).i;
            even[j] = mulc16(off[j], (ar8030_ci16){ w[0], 0 });
            for (int k = 1; k < 4; k++) {
                const int a = j - k < 0 ? k - j : j - k, b = j + k >= np ? 2 * np - 2 - j - k : j + k;
                even[j] = add16(even[j], mulc16(add16(off[a], off[b]), (ar8030_ci16){ w[k], 0 }));
                of = (int16_t)(of + mulc16((ar8030_ci16){ (int16_t)((told[a] >> 2) + (told[b] >> 2)), 0 }, (ar8030_ci16){ w[k], 0 }).i);
            }
            left += abs(even[j].i) + abs(even[j].q);
            even[j] = (ar8030_ci16){ part(even[j].i, of), part(even[j].q, of) };
        }
        const int first = t->pilots[d][0], up = 64 * left < FOLLOW_LITTLE * raw ? -2 : 64 * left < FOLLOW_SOME * raw ? 0 : 1;
        for (int v = 0; v <= t->tones / 16; v++) {
            const int at = 16 * v + (16 * v >= t->tones / 2) - first, j = at < 0 ? 0 : at / 18 < np - 1 ? at / 18 : np - 1, k = j + 1 < np ? j + 1 : j;
            const ar8030_ci16 a = add16(even[j], mulc16(sub16(even[k], even[j]), (ar8030_ci16){ (int16_t)(at < 0 ? 0 : (at - 18 * j) * 1820 & 32767), 0 }));
            st->rest[v] = (ar8030_ci16){ within(st->rest[v].i + (up < 0 ? a.i >> 2 : a.i * (1 << up))), within(st->rest[v].q + (up < 0 ? a.q >> 2 : a.q * (1 << up))) };
        }
    }
    for (int i = 0; i < t->tones; i++) { /* both at half the size: a tone can become stronger */
        const ar8030_ci16 c = rest_at(st, i), z = mulc16(row[i], c);
        row[i] = (ar8030_ci16){ (int16_t)(z.i * 2), (int16_t)(z.q * 2) };
        st->power[i] = (int16_t)(mulc16((ar8030_ci16){ st->told[i], 0 }, (ar8030_ci16){ (int16_t)(mulc16(c, c).i * 2), 0 }).i * 4);
    }
}

static int16_t low16(int32_t v) { return (int16_t)(uint16_t)(uint32_t)v; }
void ar8030_burst_still_spur(int n, int near, int six, const int16_t *power, int32_t f, uint32_t d0, uint32_t d1, ar8030_ci16 *x) {
    static ar8030_ci16 row[MOST + 32], off[MOST], sum[MOST]; /* `row` has nothing at both its ends; that a tone is missing in the middle is left out */
    ar8030_ci16 *const p = row + 16, c[2 * 8 + 1];
    int16_t lane[16] = { 0 }, all = 0;
    const uint32_t spurs[2] = { d0, d1 };
    memset(row, 0, sizeof row), memset(sum, 0, sizeof sum);
    for (int i = 0; i < n; i++) { /* the points, at one and three times half the border (`six`: 1, 3, 5, 7 times a quarter), and what is off, times 32. Pilots count as points: they are few */
        const int border = power[i] * f >> 15, v[2] = { x[i].i, x[i].q };
        int16_t o[2], e[2];
        for (int a = 0; a < 2; a++) {
            const int s = v[a] < 0 ? -1 : 0, over = (v[a] ^ s) - border, up = over < 0 ? -1 : 0, half = border >> 1, far = half - (over ^ up) < 0 ? half : 0;
            const int at = six ? border + (((border >> 2) + far) ^ up) : half + (border - (v[a] ^ s) < 0 ? border : 0);
            o[a] = (int16_t)(low16(at * 32) ^ s), e[a] = low16(v[a] * 32 - o[a]);
        }
        p[i] = (ar8030_ci16){ o[0], o[1] }, off[i] = (ar8030_ci16){ e[0], e[1] };
    }
    if (near > 0) {
        /* Every other 16 tones are enough to tell the parts */
        for (int i = 0; i < n; i += i % 16 == 15 ? 17 : 1) lane[i % 16] = low16(lane[i % 16] + (mulc16(p[i], p[i]).i >> 3));
        for (int l = 0; l < 16; l++) all = low16(all + (lane[l] >> 5));
        const int16_t less = (int16_t)(all < 1025 ? 32767 : (1 << 25) / all);
        for (int k = 1; k <= 2 * near; k++) { /* a phase only: the part from k tones below is minus the conjugate of the one from above */
            int16_t re[16] = { 0 }, im[16] = { 0 };
            ar8030_ci16 both = { 0, 0 };
            for (int i = 0; i < n; i += i % 16 == 15 ? 17 : 1) {
                const ar8030_ci16 u = mulc16(off[i], p[i - k]), v = mulc16(off[i], p[i + k]);
                re[i % 16] = low16(re[i % 16] + u.i - v.i), im[i % 16] = low16(im[i % 16] + u.q + v.q);
            }
            for (int l = 0; l < 16; l++) both = add16(both, (ar8030_ci16){ (int16_t)(re[l] >> 4), (int16_t)(im[l] >> 4) });
            c[k] = mulc16(both, (ar8030_ci16){ less, 0 });
        }
        for (int k = 1; k <= 2 * near; k++)
            for (int i = 0; i < n; i++) sum[i] = add16(sum[i], sub16(mul16(p[i - k], c[k]), mulc16(p[i + k], c[k])));
    }
    /* Sparse complex (AM+PM) pass for up to two active lags d in [13..431] (e.g. cold buck/VCO spurs).
     * Each lag estimates independent complex coefficients c_lo (from i-d) and c_hi (from i+d) over
     * vector-aligned interior tones [i_lo, n-i_lo) with stride-2 vectors (matching the PM loop's
     * 16-lane Q15 arithmetic with zero out-of-bounds reads and zero extra DMEM buffers). */
    for (int s_idx = 0; s_idx < 2; s_idx++) {
        const int d = (int)spurs[s_idx];
        if (d < (int)FPVOS_BEND_SPUR_MIN || d > (int)FPVOS_BEND_SPUR_MAX) continue;
        const int i_lo = (d + 15) & ~15;
        const int i_hi = n - i_lo;
        if (i_hi <= i_lo) continue;
        int16_t pl[16] = { 0 }, lo_r[16] = { 0 }, lo_i[16] = { 0 }, hi_r[16] = { 0 }, hi_i[16] = { 0 };
        for (int i = i_lo; i < i_hi; i += i % 16 == 15 ? 17 : 1) {
            const int l = i & 15;
            pl[l] = low16(pl[l] + (mulc16(p[i], p[i]).i >> 4));
            const ar8030_ci16 u = mulc16(off[i], p[i - d]);
            const ar8030_ci16 v = mulc16(off[i], p[i + d]);
            lo_r[l] = low16(lo_r[l] + u.i), lo_i[l] = low16(lo_i[l] + u.q);
            hi_r[l] = low16(hi_r[l] + v.i), hi_i[l] = low16(hi_i[l] + v.q);
        }
        int16_t all_s = 0;
        ar8030_ci16 bl = { 0, 0 }, bh = { 0, 0 };
        for (int l = 0; l < 16; l++) {
            all_s = low16(all_s + (pl[l] >> 4));
            bl = add16(bl, (ar8030_ci16){ (int16_t)(lo_r[l] >> 4), (int16_t)(lo_i[l] >> 4) });
            bh = add16(bh, (ar8030_ci16){ (int16_t)(hi_r[l] >> 4), (int16_t)(hi_i[l] >> 4) });
        }
        const int16_t less_s = (int16_t)(all_s < 2049 ? 32767 : (1 << 26) / all_s);
        const ar8030_ci16 c_lo = mulc16(bl, (ar8030_ci16){ less_s, 0 });
        const ar8030_ci16 c_hi = mulc16(bh, (ar8030_ci16){ less_s, 0 });
        for (int i = i_lo; i < n; i++) sum[i] = add16(sum[i], mul16(p[i - d], c_lo));
        for (int i = 0; i < n - i_lo; i++) sum[i] = add16(sum[i], mul16(p[i + d], c_hi));
    }
    for (int i = 0; i < n; i++) x[i] = sub16(x[i], (ar8030_ci16){ (int16_t)(low16(sum[i].i + 16) >> 5), (int16_t)(low16(sum[i].q + 16) >> 5) });
}
void ar8030_burst_still(int n, int near, int six, const int16_t *power, int32_t f, ar8030_ci16 *x) {
    ar8030_burst_still_spur(n, near, six, power, f, 0u, 0u, x);
}

void ar8030_burst_symbol(const ar8030_burst_tables *t, ar8030_burst_state *st, const uint32_t turns[FPVOS_BURST_TURN_WORDS], int k, ar8030_ci16 *x) {
    const int n = t->tones, on = FPVOS_BURST_ON(t->link);
    int32_t *num = st->num;
    memset(x, 0, (size_t)on * sizeof *x), memset(x + n - on, 0, (size_t)on * sizeof *x); /* who else is on the air there is not looked at */
    if (k == 0) { /* its highest bit to bit 12 */
        int seen = 0, up;
        for (int i = 0; i < n; i++) seen |= (x[i].i ^ (x[i].i >> 15)) | (x[i].q ^ (x[i].q >> 15));
        up = seen >= 16384 ? -2 : seen >= 8192 ? -1 : 0;
        for (; up < 6 && seen < 4096; up++) seen *= 2;
        num[FPVOS_BURST_UP] = up;
    }
    const int up = num[FPVOS_BURST_UP];
    for (int i = 0; i < n; i++) {
        x[i].i = up < 0 ? (int16_t)(x[i].i >> -up) : (int16_t)(uint16_t)((uint32_t)x[i].i << up);
        x[i].q = up < 0 ? (int16_t)(x[i].q >> -up) : (int16_t)(uint16_t)((uint32_t)x[i].q << up);
    }
    if (k < 3) {
        for (int i = 0; i < n; i++) st->head[k][i] = mulc16(x[i], half_word(turns[FPVOS_BURST_LEAD + k]));
        if (k == 2) header(t, st);
        return;
    }
    const int d = k - 3, s = d % S, np = t->m * FPVOS_BURST_PILOTS, by_m = t->m / 2;
    int32_t c[2] = { 0, 0 };
    if (st->follow) follow(t, st, d, x);
    for (int i = 0; i < n; i++) x[i] = mulc16(x[i], st->h[i]);
    for (int j = 0; j < np; j++) {
        c[0] += x[t->pilots[d][j]].i * t->signs[d][j];
        c[1] += x[t->pilots[d][j]].q * t->signs[d][j];
    }
    c[0] *= t->m / t->link, c[1] *= t->m / t->link;
    int32_t re = c[0] >> (4 + by_m), im = c[1] >> (4 + by_m);
    const uint32_t size = (uint32_t)(re * re + im * im);
    const int32_t twice = doubled(&re, &im);
    const ar8030_ci16 by = { (int16_t)re, (int16_t)im };
    int32_t *out = num + FPVOS_BURST_SUMS + 4 * d;
    out[0] = c[0];
    out[1] = c[1];
    out[2] = (int32_t)(((uint32_t)re & 0xffffu) | (uint32_t)im << 16);
    out[3] = twice;

    /* One louder than that is scaled by half, or a quarter ...: its points are where they belong, and all it loses is weight against the others. (Until
     * 2026-12-27 its borders stayed behind and its points ran over: a signal that got twice as loud within a burst was lost, however clean.) With twice the
     * power it should have, something has happened in it or right before (fpvos_ease.h), and it is not to be trusted much: an eighth of the weight. */
    int shift = num[FPVOS_BURST_SHIFT];
    uint32_t scaled = shift < 9 ? size >> (9 - shift) : size << (shift - 9);
    if ((int32_t)(size >> 1) >= num[FPVOS_BURST_DUE] * num[FPVOS_BURST_DUE]) scaled >>= 3, shift -= 3;
    for (; scaled >> 15; scaled >>= 1) shift--;
    const int left = shift - twice;
    const int32_t q = (int32_t)scaled;
    const int32_t f = q * num[FPVOS_BURST_LESS] >> 15, limit = q * AR8030_SOFT_LIMIT >> 15;
    for (int i = 0; i < n; i++) {
        const ar8030_ci16 z = mulc16(x[i], by);
        x[i].i = left < 0 ? (int16_t)(z.i >> -left) : low16((int32_t)((uint32_t)z.i << left));
        x[i].q = left < 0 ? (int16_t)(z.q >> -left) : low16((int32_t)((uint32_t)z.q << left));
    }
    if ((st->near || st->spur[0] || st->spur[1]) && fpvos_burst_high((uint32_t)num[FPVOS_BURST_RATE])) ar8030_burst_still_spur(n, st->near, num[FPVOS_BURST_RATE] == 7, st->power, f, st->spur[0], st->spur[1], x);
    for (int i = 0; i < n; i++) {
        const int m = -(int)t->turned[d][i], border = st->power[i] * f >> 15;
        const int v[2] = { x[i].i, x[i].q };
        for (int a = 0; a < 2; a++) {
            const int mm = (a == 0 && s % 2 == 0 ? ~m : m) ^ (v[a] < 0 ? -1 : 0), all = abs(v[a]), over = all - border, amount = all < limit ? all : limit;
            st->soft[a][s][i] = (int16_t)((amount ^ mm) - mm);
            st->soft[2 + a][s][i] = (int16_t)(over < limit ? over : limit);
            st->soft[4 + a][s][i] = (int16_t)(abs(st->soft[2 + a][s][i]) - (border >> 1));
        }
    }
}

void ar8030_burst_symbol_eq(const ar8030_burst_tables *t, ar8030_burst_state *st, int k, ar8030_ci16 *x) {
    if (k < 3) return;
    const int n = t->tones, d = k - 3, s = d % S, np = t->m * FPVOS_BURST_PILOTS, by_m = t->m / 2;
    int32_t *num = st->num;
    int32_t c[2] = { 0, 0 };
    if (t->m == 4) ar8030_burst_rest(t, st, d, x);
    for (int j = 0; j < np; j++) {
        c[0] += x[t->pilots[d][j]].i * t->signs[d][j];
        c[1] += x[t->pilots[d][j]].q * t->signs[d][j];
    }
    c[0] *= t->m / t->link, c[1] *= t->m / t->link;
    int32_t re = c[0] >> (4 + by_m), im = c[1] >> (4 + by_m);
    const uint32_t size = (uint32_t)(re * re + im * im);
    const int32_t twice = doubled(&re, &im);
    const ar8030_ci16 by = { (int16_t)re, (int16_t)im };
    int32_t *out = num + FPVOS_BURST_SUMS + 4 * d;
    out[0] = c[0];
    out[1] = c[1];
    out[2] = (int32_t)(((uint32_t)re & 0xffffu) | (uint32_t)im << 16);
    out[3] = twice;

    /* A louder one: as in ar8030_burst_symbol(), but only the first is not to be trusted. The weights here do not follow the size, so all
     * behind it would count for little; there the samples may run over until they are eased. */
    int shift = num[FPVOS_BURST_SHIFT];
    uint32_t scaled = shift < 9 ? size >> (9 - shift) : size << (shift - 9);
    const uint32_t before = d ? st->was : 0u;
    st->was = size;
    if ((int32_t)(size >> 1) >= num[FPVOS_BURST_DUE] * num[FPVOS_BURST_DUE] && size >> 1 >= before) scaled >>= 3, shift -= 3;
    for (; scaled >> 15; scaled >>= 1) shift--;
    const int left = shift - twice;
    const int32_t q = (int32_t)scaled;
    const int32_t f = q * num[FPVOS_BURST_LESS] >> 15, limit = q * AR8030_SOFT_LIMIT >> 15;
    for (int i = 0; i < n; i++) {
        const ar8030_ci16 z = mulc16(x[i], by);
        x[i].i = left < 0 ? (int16_t)(z.i >> -left) : low16((int32_t)((uint32_t)z.i << left));
        x[i].q = left < 0 ? (int16_t)(z.q >> -left) : low16((int32_t)((uint32_t)z.q << left));
    }
    if ((st->near || st->spur[0] || st->spur[1]) && fpvos_burst_high((uint32_t)num[FPVOS_BURST_RATE])) ar8030_burst_still_spur(n, st->near, num[FPVOS_BURST_RATE] == 7, st->power, f, st->spur[0], st->spur[1], x);
    for (int i = 0; i < n; i++) {
        const int m = -(int)t->turned[d][i], border = st->power[i] * f >> 15;
        const int v[2] = { x[i].i, x[i].q };
        for (int a = 0; a < 2; a++) {
            const int mm = (a == 0 && s % 2 == 0 ? ~m : m) ^ (v[a] < 0 ? -1 : 0), all = abs(v[a]), over = all - border, amount = all < limit ? all : limit;
            st->soft[a][s][i] = (int16_t)((amount ^ mm) - mm);
            st->soft[2 + a][s][i] = (int16_t)(over < limit ? over : limit);
            st->soft[4 + a][s][i] = (int16_t)(abs(st->soft[2 + a][s][i]) - (border >> 1));
        }
    }
}

void ar8030_burst_llr(const ar8030_burst_tables *t, const ar8030_burst_state *st, int pair, int16_t llr[2][L]) {
    const int rate = st->num[FPVOS_BURST_RATE], data = L - ar8030_ldpc_checks(rate_code(rate));
    int turn[AR8030_LDPC_COLS];
    ar8030_ldpc_turns(rate_code(rate), turn);
    for (int i = 0; i < L; i++) {
        const int to = i / Z * Z + (i % Z + turn[i / Z]) % Z;
        int sum[2] = { 0, 0 };
        for (int half = 0; half <= (rate == 6); half++) {
            const int at = ar8030_burst_cell(t, rate, pair, half, i);
            const int plane = at / (S * t->tones), s = at / t->tones % S, tone = at % t->tones;
            for (int w = 0; w < 2; w++) sum[w] += st->soft[plane][(s + 6 * w) % S][tone];
        }
        for (int w = 0; w < 2; w++) llr[w][to] = (int16_t)(to < data ? -sum[w] : sum[w]);
    }
}

int ar8030_burst_pair_harq(const ar8030_burst_tables *t, const ar8030_burst_state *st, int pair, int passes,
                           const int16_t cached_in[2][L], uint32_t harq_shift,
                           int16_t save_out[2][L], uint32_t *fails_at, uint8_t *out) {
    const int r = st->num[FPVOS_BURST_RATE] - 1;
    const int hopeless = r == 6 ? 330 : r == 1 || r == 3 ? 260 : 500, tries = r == 4 || r == 5 ? FPVOS_BURST_MOST_BASE : FPVOS_BURST_MOST;
    const ar8030_ldpc_rate rate = rate_code(r + 1);
    const int bits = L - ar8030_ldpc_checks(rate), from = bits / 16, to = (from + 15) / 16;
    uint16_t (*packed)[32] = (uint16_t (*)[32])(void *)out;
    int16_t llr[2][L];
    uint8_t word[2][L];
    int fails[2], most = passes < tries ? passes : tries, n = 0;
    memset(out, 0, (size_t)to * sizeof *packed);
    ar8030_burst_llr(t, st, pair, llr);
    if (cached_in) {
        for (int v = 0; v < 2; v++) {
            for (int i = 0; i < L; i++) {
                int32_t c = cached_in[v][i], f = llr[v][i];
                if (harq_shift == 1u) c >>= 1;
                else if (harq_shift == 2u) f >>= 1;
                int32_t s = c + f;
                if (s > 4000) s = 4000;
                if (s < -4000) s = -4000;
                llr[v][i] = (int16_t)s;
            }
        }
    }
    for (int v = 0; v < 2; v++) {
        for (int i = 0; i < L; i++) word[v][i] = llr[v][i] < 0;
        fails[v] = ar8030_ldpc_syndrome_at(rate, word[v], NULL, NULL);
    }
    if (fails[0] > hopeless && fails[1] > hopeless) most = 0;
    for (; n < most && (fails[0] || fails[1]);) {
        n++;
        for (int v = 0; v < 2; v++) if (fails[v]) fails[v] = ar8030_ldpc_decode_word_at(rate, llr[v], NULL, n, word[v], NULL);
    }
    if (save_out && (fails[0] || fails[1])) memcpy(save_out, llr, sizeof llr);
    *fails_at = (uint32_t)fails[0] | (uint32_t)n << 12 | (uint32_t)fails[1] << 16;
    for (int v = 0; v < 2; v++) {
        for (int i = 0; i < bits; i++) {
            uint16_t *w = &packed[i / 16 % to][2 * (i % 16) + v];
            *w = (uint16_t)(*w >> 1 | word[v][i] << 15);
        }
    }
    return n;
}

int ar8030_burst_pair(const ar8030_burst_tables *t, const ar8030_burst_state *st, int pair, int passes, uint32_t *fails_at, uint8_t *out) {
    return ar8030_burst_pair_harq(t, st, pair, passes, NULL, 0u, NULL, fails_at, out);
}

int ar8030_burst_decode(const ar8030_burst_tables *t, const ar8030_burst_state *st, int half, int passes, uint32_t *head, uint8_t *out) {
    const int r = st->num[FPVOS_BURST_RATE] - 1, pairs = (int)fpvos_burst_pairs((uint32_t)r + 1u, (uint32_t)t->link);
    const size_t each = 64u * FPVOS_BURST_VECS((uint32_t)r + 1u);
    int left = 0;
    memset(head, 0, FPVOS_BURST_HEAD_WORDS * sizeof *head);
    for (int p = 0; p < pairs; p++) {
        uint32_t *w = &head[FPVOS_BURST_H_FAILS + p];
        passes -= ar8030_burst_pair(t, st, p, passes, w, out + (size_t)p * each);
        left += (*w & 0xfffu) != 0u;
        left += *w >> 16 != 0u;
    }
    head[FPVOS_BURST_H_RATE] = (uint32_t)r + 1u;
    head[FPVOS_BURST_H_HALF] = (uint32_t)half;
    head[FPVOS_BURST_H_PAIRS] = (uint32_t)pairs;
    return left;
}
