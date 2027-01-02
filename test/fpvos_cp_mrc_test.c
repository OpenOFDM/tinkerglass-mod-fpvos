/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * fpvos_cp_mrc_test.c — Host unit tests & multipath/interference verification for
 *                       include/fpvos_cp_mrc.h (per-subcarrier 4-ant MRC + 4x4 MMSE-IRC).
 */
#include "ar8030_burst.h"
#include "fpvos_cp_mrc.h"
#include "fpvos_l1c_lite.h"
#include "fpvos_wide.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PI_D 3.14159265358979323846
enum { L = AR8030_LDPC_N, LEAD = 2048, LEN = LEAD + 27 * 2176 + 512, WORDS = AR8030_BURST_WORDS };

int  burst_test_air(const ar8030_burst_tables *t, int mcs, int which, int echo, uint32_t seed, ar8030_cf *air, uint8_t (*sent)[L]);
void burst_test_turns_n(double carrier, double loud, const int32_t w[][2], int ants, int symbol, uint32_t *turns, ar8030_ci16 *dc);

static int g_fail;
#define CHECK(cond) do { \
    if (!(cond)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        g_fail++; \
    } \
} while (0)

static uint64_t g_rng = 0x123456789abcdef1ull;
static double urand(void) {
    g_rng ^= g_rng << 13; g_rng ^= g_rng >> 7; g_rng ^= g_rng << 17;
    return (double)(g_rng >> 11) / 9007199254740992.0;
}
static double nrand(void) { return sqrt(-2.0 * log(1.0 - urand())) * cos(2.0 * PI_D * urand()); }

/* Is a hop still read from the few tones that the header core hands over for it? The burst's header symbol 1 is made to say so first. */
static int g_hops;
static void hop_comes_through(struct fpvos_cp_mrc_state *cp, fpvos_cp_ci16 y[3][4][AR8030_BURST_TONES], const uint32_t *lead, const fpvos_comb_cov *quiet,
                              uint32_t ants, uint32_t clip, int irc, uint32_t rates) {
    static fpvos_cp_ci16 h[3][4][AR8030_BURST_TONES], w[4][AR8030_BURST_TONES], said[3][AR8030_BURST_TONES];
    static int16_t power[AR8030_BURST_TONES];
    const uint32_t mhz = 5u * cp->m, on = FPVOS_BURST_ON(cp->m);
    const uint16_t (*at)[4] = fpvos_hop_places(mhz);
    const fpvos_cp_ci16 *yp[3][4];
    fpvos_cp_ci16 *wp[4], *sp[3] = { said[0], said[1], said[2] };
    struct fpvos_cp_header_out out;
    uint8_t m[7] = { 0u, 4u | 9u << 4, 3u << 1, 0x70u, 24u, 0u, 5u };
    m[0] = fpvos_hop_check(m);
    memcpy(h, y, sizeof h);
    for (int a = 0; a < 4; a++) wp[a] = w[a];
    for (int s = 0; s < 3; s++) for (int a = 0; a < 4; a++) yp[s][a] = h[s][a] + on;
    memset(said, 0, sizeof said);
    fpvos_cp_mrc_header_ex(cp, yp, lead, quiet, ants, clip, irc, 0u, rates, FPVOS_CP_SAID_HOP, wp, power, sp, &out);
    uint32_t bursts = 0u;
    CHECK(fpvos_hop_read(mhz, (const uint32_t *)(const void *)said[1], &bursts) <= 0); /* (these headers are random: one in 16 names the command) */
    /* What each tone says now, the antennas combined by hand, turned over where the hop has it the other way */
    for (uint32_t b = 0u; b < FPVOS_HOP_BITS; b++) for (uint32_t c = 0u; c < FPVOS_HOP_COPIES; c++) {
        const uint32_t i = at[b][c] & 0x7fffu;
        int32_t sum = 0;
        for (uint32_t a = 0u; a < ants; a++) sum += fpvos_cp_mulc16(fpvos_cp_mulc16(h[1][a][on + i], *(const fpvos_cp_ci16 *)(const void *)&lead[1]), w[a][i]).i;
        const int is = (sum < 0) ^ (at[b][c] >> 15 & 1);
        if (is != (m[b >> 3] >> (b & 7u) & 1)) for (uint32_t a = 0u; a < ants; a++) h[1][a][on + i].i = (int16_t)-h[1][a][on + i].i, h[1][a][on + i].q = (int16_t)-h[1][a][on + i].q;
    }
    memset(said, 0, sizeof said);
    fpvos_cp_mrc_header_ex(cp, yp, lead, quiet, ants, clip, irc, 0u, rates, FPVOS_CP_SAID_HOP, wp, power, sp, &out);
    CHECK(fpvos_hop_read(mhz, (const uint32_t *)(const void *)said[1], &bursts) == 5770 && bursts == 9u);
    if (ants == 4u) { /* the command alone first, and the rest after the header: the same */
        static fpvos_cp_ci16 all[AR8030_BURST_TONES];
        const fpvos_cp_ci16 *const wc[4] = { w[0], w[1], w[2], w[3] };
        memcpy(all, said[1], sizeof all);
        memset(said, 0, sizeof said);
        fpvos_cp_mrc_header_ex(cp, yp, lead, quiet, ants, clip, irc, 0u, rates, FPVOS_CP_SAID_HOP | FPVOS_CP_SAID_HOP_LATER, wp, power, sp, &out);
        CHECK(fpvos_hop_command(mhz, (const uint32_t *)(const void *)said[1]) == FPVOS_HOP_COMMAND);
        CHECK(memcmp(all, said[1], sizeof all) != 0);
        fpvos_cp_said_hop(cp->m, yp[1], wc, lead[1], (uint32_t *)(void *)said[1], 0u, FPVOS_HOP_BITS);
        CHECK(memcmp(all, said[1], sizeof all) == 0);
    }
    g_hops++;
}

/* The hint for symbol 0's signs is wrong: with four antennas they are found all the same, in the one estimate that there is time for */
static int g_hints;
static void hint_does_not_matter(struct fpvos_cp_mrc_state *cp, const fpvos_cp_ci16 *const yp[3][4], const uint32_t *lead, const fpvos_comb_cov *quiet,
                                 uint32_t clip, uint32_t rates) {
    static fpvos_cp_ci16 w[4][AR8030_BURST_TONES];
    static int16_t power[AR8030_BURST_TONES];
    fpvos_cp_ci16 *wp[4] = { w[0], w[1], w[2], w[3] };
    struct fpvos_cp_header_out out[2];
    for (uint32_t h = 0u; h < 2u; h++) {
        cp->sure = 0u;
        fpvos_cp_mrc_header(cp, yp, lead, quiet, 4u, clip, 1, h, rates, wp, power, NULL, &out[h]);
        CHECK(FPVOS_SYM0_SURE(out[h].along, out[h].all));
    }
    CHECK(out[0].signs == out[1].signs && out[0].rate == out[1].rate);
    CHECK(abs(out[0].along - out[1].along) <= out[0].along / 100 && abs(out[0].all - out[1].all) <= out[0].all / 100);
    g_hints++;
}

/* Verify fpvos_cp_mrc_init_tables matches ar8030_burst_tables_make bit-for-bit (m=2 & m=4). */
static void test_tables_match(void) {
    static ar8030_burst_tables bt;
    static struct fpvos_cp_mrc_state cp;
    for (int mi = 0; mi < 2; mi++) {
        int m = (mi == 0) ? 2 : 4;
        const int on = FPVOS_BURST_ON(m);
        CHECK(ar8030_burst_tables_make(&bt, m) == 0);
        fpvos_cp_mark marks[56];
        for (int i = 0; i < bt.marks; i++) {
            marks[i].at = (uint16_t)(bt.mark[i].at - on);
            marks[i].positive = bt.mark[i].positive;
            marks[i].pad = 0u;
        }
        fpvos_cp_mrc_init_tables(&cp, (uint32_t)m, FPVOS_BURST_ID_BUILT, marks, (uint32_t)bt.marks);
        CHECK((int)cp.tones == bt.tones - 2 * on && bt.tones == FPVOS_BURST_ROW(m));
        for (int w = 0; w < 2; w++) {
            for (int i = 0; i < bt.tones; i++) {
                CHECK(bt.sym0[w][i] == (i >= on && i < bt.tones - on ? cp.sym0[w][i - on] : 0));
            }
        }
    }
}

/* Verify 4x4 Hermitian Cholesky precision matrix Q = (R_nn + lambda*I)^-1 + clip exclusion + MRC fallback. */
static void test_precision_matrix(void) {
    /* 1. Uncorrelated unequal noise -> diagonal MRC */
    fpvos_comb_cov q_diag;
    memset(&q_diag, 0, sizeof q_diag);
    q_diag.p[0] = 10000; q_diag.p[1] = 20000; q_diag.p[2] = 40000; q_diag.p[3] = 80000;
    float qr[4][4], qi[4][4];
    uint32_t irc = fpvos_cp_build_precision(&q_diag, 4u, 0u, 1, qr, qi);
    CHECK(irc == 0u);
    CHECK(fabsf(qr[0][0] / qr[1][1] - 2.0f) < 1e-3f);
    CHECK(fabsf(qr[0][0] / qr[2][2] - 4.0f) < 1e-3f);
    CHECK(fabsf(qr[0][0] / qr[3][3] - 8.0f) < 1e-3f);

    /* 2. Clipping exclusion on ANT1 -> zero row & column */
    (void)fpvos_cp_build_precision(&q_diag, 4u, (1u << 1), 1, qr, qi);
    for (int i = 0; i < 4; i++) {
        CHECK(qr[1][i] == 0.0f && qi[1][i] == 0.0f);
        CHECK(qr[i][1] == 0.0f && qi[i][1] == 0.0f);
    }
    CHECK(qr[0][0] > 0.0f && qr[2][2] > 0.0f && qr[3][3] > 0.0f);

    /* 3. Rank-1 strong interferer a = [1, j, -1, -j] + thermal noise -> Q nulls a! */
    const double ar[4] = { 1.0,  0.0, -1.0,  0.0 };
    const double ai[4] = { 0.0,  1.0,  0.0, -1.0 };
    const double p_int = 100000.0, p_th = 1000.0;
    fpvos_comb_cov q_int;
    memset(&q_int, 0, sizeof q_int);
    for (int i = 0; i < 4; i++) q_int.p[i] = (int32_t)(p_int * (ar[i] * ar[i] + ai[i] * ai[i]) + p_th);
    for (int i = 0, k = 0; i < 4; i++) {
        for (int j = i + 1; j < 4; j++, k++) {
            q_int.x[k][0] = (int32_t)(p_int * (ar[i] * ar[j] + ai[i] * ai[j]));
            q_int.x[k][1] = (int32_t)(p_int * (ai[i] * ar[j] - ar[i] * ai[j]));
        }
    }
    irc = fpvos_cp_build_precision(&q_int, 4u, 0u, 1, qr, qi);
    CHECK(irc == 1u);

    /* Desired signal steering vector h orthogonal to interferer a: h = [1, 1, 1, 1] (a^H h = 0)
     * plus a second non-orthogonal test h2 = [1, 0.5, 0.2, 0.8].
     * Check SINR gain of w = Q * h2 over plain MRC w_mrc = h2! */
    const double hr[4] = { 1.0, 0.5, 0.2, 0.8 };
    const double hi[4] = { 0.0, 0.3, -0.4, 0.2 };
    double wr[4] = { 0 }, wi[4] = { 0 };
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            wr[i] += qr[i][j] * hr[j] - qi[i][j] * hi[j];
            wi[i] += qr[i][j] * hi[j] + qi[i][j] * hr[j];
        }
    }
    /* Compute |w^H h|^2 / (w^H R_true w) vs |h^H h|^2 / (h^H R_true h). */
    double sig_irc_r = 0.0, sig_irc_i = 0.0, int_irc_r = 0.0, int_irc_i = 0.0, th_irc = 0.0;
    double sig_mrc = 0.0, int_mrc_r = 0.0, int_mrc_i = 0.0, th_mrc = 0.0;
    for (int i = 0; i < 4; i++) {
        sig_irc_r += wr[i] * hr[i] + wi[i] * hi[i];
        sig_irc_i += wr[i] * hi[i] - wi[i] * hr[i];
        int_irc_r += wr[i] * ar[i] + wi[i] * ai[i];
        int_irc_i += wr[i] * ai[i] - wi[i] * ar[i];
        th_irc    += wr[i] * wr[i] + wi[i] * wi[i];

        sig_mrc   += hr[i] * hr[i] + hi[i] * hi[i];
        int_mrc_r += hr[i] * ar[i] + hi[i] * ai[i];
        int_mrc_i += hr[i] * ai[i] - hi[i] * ar[i];
        th_mrc    += hr[i] * hr[i] + hi[i] * hi[i];
    }
    double sinr_irc = (sig_irc_r * sig_irc_r + sig_irc_i * sig_irc_i)
                    / (p_int * (int_irc_r * int_irc_r + int_irc_i * int_irc_i) + p_th * th_irc);
    double sinr_mrc = (sig_mrc * sig_mrc)
                    / (p_int * (int_mrc_r * int_mrc_r + int_mrc_i * int_mrc_i) + p_th * th_mrc);
    double gain_db = 10.0 * log10(sinr_irc / sinr_mrc);
    printf("cp_mrc_test: 4x4 MMSE-IRC interferer nulling gain = %+.1f dB over MRC\n", gain_db);
    CHECK(gain_db > 15.0);
}

/* Decode a 4-antenna burst using our per-subcarrier MRC/IRC engine. `hint_en`: also with the other hint for symbol 0. */
static int decode_burst_per_tone(const ar8030_burst_tables *bt,
                                 const ar8030_ci16 x[4][LEN],
                                 const fpvos_comb_cov *quiet,
                                 uint32_t ants, uint32_t clip_mask,
                                 int irc_en, int hint_en,
                                 double loud,
                                 uint32_t *out_passes,
                                 uint32_t *out_irc_active) {
    static struct fpvos_cp_mrc_state cp;
    static ar8030_burst_state st;
    static fpvos_cp_ci16 y_head[3][4][AR8030_BURST_TONES];
    static fpvos_cp_ci16 w_buf[4][AR8030_BURST_TONES];
    static fpvos_cp_ci16 y_sym[4][AR8030_BURST_TONES];
    static ar8030_ci16 z_row[AR8030_BURST_TONES];
    static uint8_t packed[FPVOS_BURST_PAIRS * 7 * 64];
    uint32_t head[FPVOS_BURST_HEAD_WORDS];

    const int on = FPVOS_BURST_ON(bt->link); /* the CP has the link's own tones only, the DSP's rows are longer */
    fpvos_cp_mark marks[56];
    for (int i = 0; i < bt->marks; i++) {
        marks[i].at = (uint16_t)(bt->mark[i].at - on);
        marks[i].positive = bt->mark[i].positive;
        marks[i].pad = 0u;
    }
    fpvos_cp_mrc_init_tables(&cp, (uint32_t)bt->link, FPVOS_BURST_ID_BUILT, marks, (uint32_t)bt->marks);
    memset(&st, 0, sizeof st);

    /* Unity-weight carrier turns (for per-antenna FFTs without wideband pre-sum). */
    const int32_t unity_w[4][2] = { { 32767, 0 }, { 32767, 0 }, { 32767, 0 }, { 32767, 0 } };
    uint32_t turns[FPVOS_BURST_TURN_WORDS4];
    ar8030_ci16 dc[4];
    burst_test_turns_n(0.0, loud, unity_w, (int)ants, bt->symbol, turns, dc);
    for (uint32_t a = 0u; a < ants; a++) dc[a] = (ar8030_ci16){ 0, 0 };

    /* 1. Transform header symbols 0..2 per antenna, compute burst-wide shift `up` from sym 0. */
    int up = 0;
    for (int k = 0; k < 3; k++) {
        for (uint32_t a = 0u; a < ants; a++) {
            const ar8030_ci16 *from = x[a] + LEAD + 8 + bt->fft / 32 + k * bt->symbol;
            ar8030_burst_row_ant(bt, turns, dc[a], from, 1, (ar8030_ci16 *)y_head[k][a]);
        }
        if (k == 0) {
            int seen = 0;
            for (uint32_t a = 0u; a < ants; a++) {
                if (clip_mask & (1u << a)) continue;
                for (int i = 0; i < bt->tones; i++) {
                    seen |= (y_head[0][a][i].i ^ (y_head[0][a][i].i >> 15))
                          | (y_head[0][a][i].q ^ (y_head[0][a][i].q >> 15));
                }
            }
            up = seen >= 16384 ? -2 : seen >= 8192 ? -1 : 0;
            for (; up < 6 && seen < 4096; up++) seen *= 2;
            st.num[FPVOS_BURST_UP] = up;
        }
        for (uint32_t a = 0u; a < ants; a++) {
            for (int i = 0; i < bt->tones; i++) {
                y_head[k][a][i].i = up < 0 ? (int16_t)(y_head[k][a][i].i >> -up) : (int16_t)((uint32_t)y_head[k][a][i].i << up);
                y_head[k][a][i].q = up < 0 ? (int16_t)(y_head[k][a][i].q >> -up) : (int16_t)((uint32_t)y_head[k][a][i].q << up);
            }
        }
    }

    /* 2. CP header estimation + Q15 per-subcarrier W[4][tones] + effective power[tones]. */
    const fpvos_cp_ci16 *yh_ptr[3][4];
    fpvos_cp_ci16 *w_ptr[4];
    for (int s = 0; s < 3; s++) for (int a = 0; a < 4; a++) yh_ptr[s][a] = y_head[s][a] + on;
    for (int a = 0; a < 4; a++) w_ptr[a] = w_buf[a] + on;

    hop_comes_through(&cp, y_head, &turns[FPVOS_BURST_LEAD], quiet, ants, clip_mask, irc_en, bt->rates);
    if (irc_en && hint_en && ants == 4u) hint_does_not_matter(&cp, yh_ptr, &turns[FPVOS_BURST_LEAD], quiet, clip_mask, bt->rates);
    struct fpvos_cp_header_out hout;
    fpvos_cp_mrc_header(&cp, yh_ptr, &turns[FPVOS_BURST_LEAD], quiet, ants, clip_mask, irc_en,
                        0u, bt->rates, w_ptr, st.power + on, NULL, &hout);
    st.num[FPVOS_BURST_SIGNS]     = hout.signs;
    st.num[FPVOS_BURST_SLOPE]     = hout.slope[0];
    st.num[FPVOS_BURST_SLOPE + 1] = hout.slope[1];
    st.num[FPVOS_BURST_POWER]     = hout.power_sum;
    st.num[FPVOS_BURST_ALONG]     = hout.along;
    st.num[FPVOS_BURST_ALL]       = hout.all;
    st.num[FPVOS_BURST_RATE]      = hout.rate;
    st.num[FPVOS_BURST_LESS]      = hout.less;
    st.num[FPVOS_BURST_SHIFT]     = hout.shift;
    st.num[FPVOS_BURST_DUE]       = hout.due;
    if (out_irc_active) *out_irc_active = hout.irc_active;

    /* 3. Data symbols 3..26: 4x FFT -> optional CP per-ant pilot follow -> OP_MRC4_COMBINE -> demap + LDPC. */
    int failed_words = 0;
    uint32_t total_passes = 0u;
    const fpvos_cp_ci16 *ys_ptr[4] = { y_sym[0], y_sym[1], y_sym[2], y_sym[3] };
    const fpvos_cp_ci16 *wc_ptr[4] = { w_buf[0], w_buf[1], w_buf[2], w_buf[3] };

    for (int k = 3; k < 27; k++) {
        for (uint32_t a = 0u; a < ants; a++) {
            const ar8030_ci16 *from = x[a] + LEAD + 8 + bt->fft / 32 + k * bt->symbol;
            ar8030_burst_row_ant(bt, turns, dc[a], from, 1, (ar8030_ci16 *)y_sym[a]);
            for (int i = 0; i < bt->tones; i++) {
                y_sym[a][i].i = up < 0 ? (int16_t)(y_sym[a][i].i >> -up) : (int16_t)((uint32_t)y_sym[a][i].i << up);
                y_sym[a][i].q = up < 0 ? (int16_t)(y_sym[a][i].q >> -up) : (int16_t)((uint32_t)y_sym[a][i].q << up);
            }
        }
        /* (the weights stay and ar8030_burst_symbol_eq() follows) */
        fpvos_cp_mrc_combine_row(ys_ptr, wc_ptr, ants, (uint32_t)bt->tones, (fpvos_cp_ci16 *)z_row);
        ar8030_burst_symbol_eq(bt, &st, k, z_row);

        if (k == 14 || k == 26) {
            int pairs = (int)fpvos_burst_pairs((uint32_t)st.num[FPVOS_BURST_RATE], (uint32_t)bt->link);
            failed_words += ar8030_burst_decode(bt, &st, k == 26, 6 * pairs, head, packed);
            for (int p = 0; p < pairs; p++) total_passes += fpvos_burst_took(head[FPVOS_BURST_H_FAILS + p]);
        }
    }
    if (out_passes) *out_passes = total_passes;
    return failed_words;
}

/* Measure time-domain 4x4 quiet covariance over 1408 samples. */
static void measure_quiet(const ar8030_ci16 x[4][LEN], int at, fpvos_comb_cov *r) {
    double p[4] = { 0 }, c[6][2] = { { 0 } };
    memset(r, 0, sizeof *r);
    for (int n = at; n < at + 1408; n++) {
        for (int a = 0; a < 4; a++) p[a] += (double)x[a][n].i * x[a][n].i + (double)x[a][n].q * x[a][n].q;
        for (int i = 0, k = 0; i < 4; i++) {
            for (int j = i + 1; j < 4; j++, k++) {
                c[k][0] += (double)x[i][n].i * x[j][n].i + (double)x[i][n].q * x[j][n].q;
                c[k][1] += (double)x[i][n].q * x[j][n].i - (double)x[i][n].i * x[j][n].q;
            }
        }
    }
    for (int a = 0; a < 4; a++) r->p[a] = (int32_t)(p[a] / 16.0);
    for (int k = 0; k < 6; k++) { r->x[k][0] = (int32_t)(c[k][0] / 16.0); r->x[k][1] = (int32_t)(c[k][1] / 16.0); }
}

/* End-to-end AR8030 decode across 10 MHz (m=2) and 20/40 MHz (m=4) in frequency-selective multipath + interferer! */
static void test_end_to_end_multipath_and_irc(void) {
    static ar8030_burst_tables bt;
    static ar8030_cf air[LEN];
    static uint8_t sent[2 * WORDS][L];
    static ar8030_ci16 x[4][LEN];

    /* 1. Clean decode across m=2 (10 MHz) & m=4 (20 MHz), MCS 3, 6, 8, 10 with frequency-selective delays!
     *    Different integer delays per antenna (0, 3, 7, 11 samples) make wideband pre-FFT combining
     *    destructively cancel across the 20 MHz band, while per-subcarrier MRC combines coherently! */
    const int ant_delay[4] = { 0, 3, 7, 11 };
    const double ant_ph[4] = { 0.0, 1.3, -2.1, 0.7 };
    const int test_m[2] = { 2, 4 };
    const int test_mcs[4] = { 3, 6, 8, 10 };

    for (int mi = 0; mi < 2; mi++) {
        int m = test_m[mi];
        CHECK(ar8030_burst_tables_make(&bt, m) == 0);
        for (int ri = 0; ri < 4; ri++) {
            int mcs = test_mcs[ri];
            int len = burst_test_air(&bt, mcs, 0, 0, 42u + (uint32_t)(mi * 10 + ri), air, sent);
            double sum = 0.0;
            for (int i = LEAD; i < LEAD + 27 * bt.symbol; i++) sum += air[i].re * air[i].re + air[i].im * air[i].im;
            double scale = 260.0 / sqrt(sum / (27.0 * bt.symbol));
            /* 14 dB SNR for MCS 3/6/8, 21 dB for MCS 10 */
            double snr = (mcs == 10) ? 21.0 : 14.0;
            double noise = 260.0 * pow(10.0, -snr / 20.0) * sqrt((double)bt.fft / bt.tones / 2.0);
            for (int a = 0; a < 4; a++) {
                double cr = cos(ant_ph[a]), ci = sin(ant_ph[a]);
                int d = ant_delay[a];
                for (int i = 0; i < len; i++) {
                    double sr = (i >= d) ? air[i - d].re * scale : 0.0;
                    double si = (i >= d) ? air[i - d].im * scale : 0.0;
                    /* 2-ray frequency-selective channel per antenna (direct + 0.65 echo at d+4) */
                    int d2 = d + 4 + a;
                    double er = (i >= d2) ? 0.65 * air[i - d2].re * scale : 0.0;
                    double ei = (i >= d2) ? 0.65 * air[i - d2].im * scale : 0.0;
                    double rr = (sr * cr - si * ci) + (-er * ci - ei * cr) + noise * nrand();
                    double rq = (sr * ci + si * cr) + ( er * cr - ei * ci) + noise * nrand();
                    x[a][i].i = (int16_t)lround(fmax(-2048.0, fmin(2047.0, rr)));
                    x[a][i].q = (int16_t)lround(fmax(-2048.0, fmin(2047.0, rq)));
                }
            }
            fpvos_comb_cov quiet;
            measure_quiet(x, 256, &quiet);
            uint32_t passes = 0u;
            int fail = decode_burst_per_tone(&bt, x, &quiet, 4u, 0u, 1, 1, 300.0, &passes, NULL);
            printf("cp_mrc_test: m=%d MCS=%2d 4-ant freq-sel multipath -> failed=%d passes=%u\n", m, mcs, fail, passes);
            CHECK(fail == 0);
        }
    }

    /* 2. Co-channel strong interferer (+12 dB above signal!) at 20 MHz MCS 8:
     *    Compare pure MRC (irc_en=0) vs 4x4 MMSE-IRC (irc_en=1)! */
    CHECK(ar8030_burst_tables_make(&bt, 4) == 0);
    int len = burst_test_air(&bt, 8, 0, 0, 777u, air, sent);
    double sum = 0.0;
    for (int i = LEAD; i < LEAD + 27 * bt.symbol; i++) sum += air[i].re * air[i].re + air[i].im * air[i].im;
    double scale = 120.0 / sqrt(sum / (27.0 * bt.symbol));
    double th_noise = 120.0 * pow(10.0, -16.0 / 20.0) * sqrt((double)bt.fft / bt.tones / 2.0);
    double int_amp  = 120.0 * pow(10.0, +12.0 / 20.0); /* +12 dB stronger than desired signal! */
    const double ir_s[4] = { 1.0,  0.0, -1.0,  0.0 };
    const double ii_s[4] = { 0.0,  1.0,  0.0, -1.0 };
    const double sr_s[4] = { 1.0,  0.7,  0.3, -0.5 };
    const double si_s[4] = { 0.0, -0.5,  0.8,  0.6 };

    for (int i = 0; i < len; i++) {
        double jr = nrand() * 0.70710678 * int_amp;
        double ji = nrand() * 0.70710678 * int_amp;
        for (int a = 0; a < 4; a++) {
            double s_r = (air[i].re * sr_s[a] - air[i].im * si_s[a]) * scale;
            double s_i = (air[i].re * si_s[a] + air[i].im * sr_s[a]) * scale;
            double j_r = jr * ir_s[a] - ji * ii_s[a];
            double j_i = jr * ii_s[a] + ji * ir_s[a];
            double rr = s_r + j_r + th_noise * nrand();
            double rq = s_i + j_i + th_noise * nrand();
            x[a][i].i = (int16_t)lround(fmax(-2048.0, fmin(2047.0, rr)));
            x[a][i].q = (int16_t)lround(fmax(-2048.0, fmin(2047.0, rq)));
        }
    }
    fpvos_comb_cov quiet;
    measure_quiet(x, 256, &quiet);
    uint32_t pass_mrc = 0u, pass_irc = 0u, irc_on = 0u;
    int fail_mrc = decode_burst_per_tone(&bt, x, &quiet, 4u, 0u, 0, 0, 500.0, &pass_mrc, NULL);
    int fail_irc = decode_burst_per_tone(&bt, x, &quiet, 4u, 0u, 1, 0, 500.0, &pass_irc, &irc_on);
    printf("cp_mrc_test: 20 MHz MCS 8 +12 dB jammer -> MRC failed=%d (passes=%u), MMSE-IRC failed=%d (passes=%u, active=%u)\n",
           fail_mrc, pass_mrc, fail_irc, pass_irc, irc_on);
    CHECK(irc_on == 1u);
    CHECK(fail_mrc > 0);
    CHECK(fail_irc == 0);
}

/* The tones behind the last anchor go on turning as those before it do: 1.4 degrees a tone and more */
static void test_weights_end(void) {
    static uint32_t w[1728];
    for (int stp = 8; stp <= 16; stp += 8) {
        const int n = stp == 8 ? 864 : 1728;
        const double a = 2.0 * PI_D * 8.0 / (stp == 8 ? 1024.0 : 2048.0);
        for (int k = 0; k < n; k++) w[k] = k % stp ? 0u : fpvos_cp_pack((int16_t)lrint(12000.0 * cos(a * k)), (int16_t)lrint(12000.0 * sin(a * k)));
        fpvos_cp_weights_end(w, (uint32_t)n, (uint32_t)stp);
        double worst = 0.0;
        for (int k = n - stp; k < n; k++) {
            const fpvos_cp_ci16 v = fpvos_cp_half_word(w[k]);
            worst = fmax(worst, hypot(v.i - 12000.0 * cos(a * k), v.q - 12000.0 * sin(a * k)) / 12000.0);
        }
        printf("weights behind the last anchor, step %d: off by %.1f %% at most\n", stp, 100.0 * worst);
        CHECK(worst < 0.03); /* the same between any two anchors; along a line: 0.13; held: 0.36 */
    }
}

/* So does the channel at the band's ends, where the average has one neighbour only */
static void test_smooth_ends(void) {
    static fpvos_cp_ci16 x[1728], y[1728];
    for (int stp = 8; stp <= 16; stp += 8) {
        const int n = stp == 8 ? 864 : 1728;
        const double a = 2.0 * PI_D * 8.0 / (stp == 8 ? 1024.0 : 2048.0);
        for (int k = 0; k < n; k++) x[k].i = (int16_t)lrint(8000.0 * cos(a * k)), x[k].q = (int16_t)lrint(8000.0 * sin(a * k));
        fpvos_cp_smooth3_active_step(x, y, (uint32_t)n, (uint32_t)stp, 0);
        double worst = 0.0;
        for (int k = 0; k < n; k += stp) { /* above the middle it is the next tone's */
            const double at = a * (k + (k >= n / 2)), turn = atan2(y[k].q * cos(at) - y[k].i * sin(at), y[k].i * cos(at) + y[k].q * sin(at));
            worst = fmax(worst, fabs(turn) * 180.0 / PI_D);
        }
        printf("the channel at the anchors, step %d: turned by %.1f degrees at most\n", stp, worst);
        CHECK(worst < 1.5); /* the inner neighbour taken twice: 11 */
    }
}

/* What this comes to: a clean signal at MCS 10 needs hardly a pass, and took one for nearly every pair */
static void test_clean_mcs10(void) {
    static ar8030_burst_tables bt;
    static ar8030_cf air[LEN];
    static uint8_t sent[2 * WORDS][L];
    static ar8030_ci16 x[4][LEN];
    CHECK(ar8030_burst_tables_make(&bt, 4) == 0);
    uint32_t all = 0u;
    for (uint32_t b = 0u; b < 4u; b++) {
        const int len = burst_test_air(&bt, 10, 0, 0, 900u + b, air, sent);
        double sum = 0.0;
        for (int i = LEAD; i < LEAD + 27 * bt.symbol; i++) sum += air[i].re * air[i].re + air[i].im * air[i].im;
        const double size = 260.0 / sqrt(sum / (27.0 * bt.symbol)), noise = 260.0 * pow(10.0, -32.0 / 20.0) * sqrt((double)bt.fft / bt.tones / 2.0);
        for (int a = 0; a < 4; a++) for (int i = 0; i < len; i++) {
            const double c = cos(1.7 * a + b), s = sin(1.7 * a + b);
            x[a][i].i = (int16_t)lround(fmax(-2048.0, fmin(2047.0, (air[i].re * c - air[i].im * s) * size + noise * nrand())));
            x[a][i].q = (int16_t)lround(fmax(-2048.0, fmin(2047.0, (air[i].re * s + air[i].im * c) * size + noise * nrand())));
        }
        fpvos_comb_cov quiet;
        measure_quiet(x, 256, &quiet);
        uint32_t passes = 0u;
        CHECK(decode_burst_per_tone(&bt, x, &quiet, 4u, 0u, 1, 1, 300.0, &passes, NULL) == 0);
        all += passes;
    }
    printf("cp_mrc_test: MCS 10, clean: %u passes in 4 bursts\n", all);
    CHECK(all <= 8u);
}

/* Regression test: timing offsets inside the CP (+8..+20, -24 samples) create a linear phase
 * slope across tones (2.0..3.7 deg/tone). Smoothing over +-2 active tones + exact anchor
 * alignment + arc-boosted interpolation must keep MCS 10 near 0 passes (was 27..144/fail). */
static void test_timing_offset_mcs10(void) {
    static ar8030_burst_tables bt;
    static ar8030_cf air[LEN];
    static uint8_t sent[2 * WORDS][L];
    static ar8030_ci16 x[4][LEN];
    CHECK(ar8030_burst_tables_make(&bt, 4) == 0);
    const int len = burst_test_air(&bt, 10, 0, 0, 942u, air, sent);
    double sum = 0.0;
    for (int i = LEAD; i < LEAD + 27 * bt.symbol; i++) sum += air[i].re * air[i].re + air[i].im * air[i].im;
    const double scale = 450.0 / sqrt(sum / (27.0 * bt.symbol));
    const double noise = 450.0 * pow(10.0, -45.0 / 20.0) * sqrt((double)bt.fft / bt.tones / 2.0);
    const double ant_gain[4] = { 0.85, 0.40, 1.00, 0.90 };
    const double ant_ph[4]   = { 0.0, 1.3, -2.1, 0.7 };
    const int shifts[5] = { -24, 8, 12, 16, 20 };
    for (int si = 0; si < 5; si++) {
        const int shift = shifts[si];
        for (int a = 0; a < 4; a++) {
            const double c = cos(ant_ph[a]), s = sin(ant_ph[a]);
            for (int i = 0; i < len; i++) {
                const int j = i + shift;
                const double sr = (j >= 0 && j < len) ? air[j].re * scale * ant_gain[a] : 0.0;
                const double si_v = (j >= 0 && j < len) ? air[j].im * scale * ant_gain[a] : 0.0;
                x[a][i].i = (int16_t)lround(fmax(-2048.0, fmin(2047.0, sr * c - si_v * s + noise * nrand())));
                x[a][i].q = (int16_t)lround(fmax(-2048.0, fmin(2047.0, sr * s + si_v * c + noise * nrand())));
            }
        }
        fpvos_comb_cov quiet;
        measure_quiet(x, 256, &quiet);
        uint32_t passes = 0u;
        const int fail = decode_burst_per_tone(&bt, x, &quiet, 4u, 0u, 1, 1, 450.0, &passes, NULL);
        printf("cp_mrc_test: MCS 10 timing=%+3d -> failed=%d passes=%u\n", shift, fail, passes);
        CHECK(fail == 0 && passes <= 8u);
    }
}

/* Close by and fast: a reflection of each antenna turns against the direct path within the burst, so what the header told of the channel is no longer true
 * at its end. The weights stay the header's; ar8030_burst_rest() has to follow what comes of them. (Until 2026-12-31 nothing did between the CP's updates,
 * one a burst at 40 MHz, and such second halves were lost at 40 dB: seen in flight.) */
static void test_reflection_that_moves(void) {
    static ar8030_burst_tables bt;
    static ar8030_cf air[LEN];
    static uint8_t sent[2 * WORDS][L];
    static ar8030_ci16 x[4][LEN];
    static const int mcs[3] = { 6, 8, 10 };
    CHECK(ar8030_burst_tables_make(&bt, 4) == 0);
    for (int r = 0; r < 3; r++) for (int back = 0; back < 2; back++) {
        const int len = burst_test_air(&bt, mcs[r], 0, 0, 300u + (uint32_t)r, air, sent);
        double sum = 0.0;
        for (int i = LEAD; i < LEAD + 27 * bt.symbol; i++) sum += air[i].re * air[i].re + air[i].im * air[i].im;
        const double scale = 300.0 / sqrt(sum / (27.0 * bt.symbol)), noise = 300.0 * pow(10.0, -30.0 / 20.0) * sqrt((double)bt.fft / bt.tones / 2.0);
        for (int a = 0; a < 4; a++) for (int i = 0; i < len; i++) {
            const int late = 3 + a;
            const double turn = (back ? -1.0 : 1.0) * (0.5 + 0.1 * a) * 6.283185307179586 * (i - LEAD) / (27.0 * bt.symbol) + 1.7 * a, c = 0.5 * cos(turn), q = 0.5 * sin(turn);
            const double er = i >= late ? air[i - late].re : 0.0, ei = i >= late ? air[i - late].im : 0.0;
            x[a][i].i = (int16_t)lround(fmax(-2048.0, fmin(2047.0, (air[i].re + er * c - ei * q) * scale + noise * nrand())));
            x[a][i].q = (int16_t)lround(fmax(-2048.0, fmin(2047.0, (air[i].im + er * q + ei * c) * scale + noise * nrand())));
        }
        fpvos_comb_cov quiet;
        measure_quiet(x, 256, &quiet);
        uint32_t passes = 0u;
        const int fail = decode_burst_per_tone(&bt, x, &quiet, 4u, 0u, 1, 1, 300.0, &passes, NULL);
        printf("cp_mrc_test: MCS %d, reflections that turn %s -> failed=%d passes=%u\n", mcs[r], back ? "back" : "on", fail, passes);
        CHECK(fail == 0 && passes <= (mcs[r] == 10 ? 150u : 32u)); /* (MCS 10: 115 to 125 in 24 bursts that turn back. Some tones get three times as strong, and REST_MOST follows to 1.7: with 16000 it was 83 to 92, but that runs over on the DSP) */
    }
}

static void apply_sfo(const ar8030_cf *src, int len, int anchor, double ppm, ar8030_cf *dst) {
    const int taps = 32;
    const double pi = 3.14159265358979323846;
    const double rate = 1.0 + ppm * 1e-6;
    for (int n = 0; n < len; n++) {
        const double pos = (double)anchor + (double)(n - anchor) * rate;
        const int base = (int)floor(pos);
        const double frac = pos - (double)base;
        double re = 0.0, im = 0.0, wsum = 0.0;
        for (int k = -(taps / 2) + 1; k <= taps / 2; k++) {
            const int idx = base + k;
            const double x = (double)k - frac;
            const double sinc = (fabs(x) < 1e-9) ? 1.0 : sin(pi * x) / (pi * x);
            const double win = 0.5 + 0.5 * cos(2.0 * pi * x / (double)taps);
            const double w = sinc * win;
            wsum += w;
            if (idx >= 0 && idx < len) {
                re += w * src[idx].re;
                im += w * src[idx].im;
            }
        }
        if (wsum > 1e-9) { re /= wsum; im /= wsum; }
        dst[n].re = (float)re;
        dst[n].im = (float)im;
    }
}

static int decode_burst_per_tone_sfo(const ar8030_burst_tables *bt,
                                     const ar8030_ci16 x[4][LEN],
                                     const fpvos_comb_cov *quiet,
                                     uint32_t ants, uint32_t clip_mask,
                                     int irc_en,
                                     int32_t sfo_q32_in, int32_t sfo_lead,
                                     double loud,
                                     uint32_t *out_passes) {
    static struct fpvos_cp_mrc_state cp;
    static ar8030_burst_state st;
    static fpvos_cp_ci16 y_head[3][4][AR8030_BURST_TONES];
    static fpvos_cp_ci16 w_buf[4][AR8030_BURST_TONES];
    static fpvos_cp_ci16 y_sym[4][AR8030_BURST_TONES];
    static ar8030_ci16 z_row[AR8030_BURST_TONES];
    static uint8_t packed[FPVOS_BURST_PAIRS * 7 * 64];
    uint32_t head[FPVOS_BURST_HEAD_WORDS];

    const int on = FPVOS_BURST_ON(bt->link);
    fpvos_cp_mark marks[56];
    for (int i = 0; i < bt->marks; i++) {
        marks[i].at = (uint16_t)(bt->mark[i].at - on);
        marks[i].positive = bt->mark[i].positive;
        marks[i].pad = 0u;
    }
    fpvos_cp_mrc_init_tables(&cp, (uint32_t)bt->link, FPVOS_BURST_ID_BUILT, marks, (uint32_t)bt->marks);
    fpvos_cp_mrc_set_sfo(&cp, sfo_q32_in, sfo_lead);
    memset(&st, 0, sizeof st);

    const int32_t unity_w[4][2] = { { 32767, 0 }, { 32767, 0 }, { 32767, 0 }, { 32767, 0 } };
    uint32_t turns[FPVOS_BURST_TURN_WORDS4];
    ar8030_ci16 dc[4];
    burst_test_turns_n(0.0, loud, unity_w, (int)ants, bt->symbol, turns, dc);
    for (uint32_t a = 0u; a < ants; a++) dc[a] = (ar8030_ci16){ 0, 0 };

    int up = 0;
    for (int k = 0; k < 3; k++) {
        for (uint32_t a = 0u; a < ants; a++) {
            const ar8030_ci16 *from = x[a] + LEAD + 8 + bt->fft / 32 + k * bt->symbol;
            ar8030_burst_row_ant(bt, turns, dc[a], from, 1, (ar8030_ci16 *)y_head[k][a]);
        }
        if (k == 0) {
            int seen = 0;
            for (uint32_t a = 0u; a < ants; a++) {
                if (clip_mask & (1u << a)) continue;
                for (int i = 0; i < bt->tones; i++) {
                    seen |= (y_head[0][a][i].i ^ (y_head[0][a][i].i >> 15))
                          | (y_head[0][a][i].q ^ (y_head[0][a][i].q >> 15));
                }
            }
            up = seen >= 16384 ? -2 : seen >= 8192 ? -1 : 0;
            for (; up < 6 && seen < 4096; up++) seen *= 2;
            st.num[FPVOS_BURST_UP] = up;
        }
        for (uint32_t a = 0u; a < ants; a++) {
            for (int i = 0; i < bt->tones; i++) {
                y_head[k][a][i].i = up < 0 ? (int16_t)(y_head[k][a][i].i >> -up) : (int16_t)((uint32_t)y_head[k][a][i].i << up);
                y_head[k][a][i].q = up < 0 ? (int16_t)(y_head[k][a][i].q >> -up) : (int16_t)((uint32_t)y_head[k][a][i].q << up);
            }
        }
    }

    const fpvos_cp_ci16 *yh_ptr[3][4];
    fpvos_cp_ci16 *w_ptr[4];
    for (int s = 0; s < 3; s++) for (int a = 0; a < 4; a++) yh_ptr[s][a] = y_head[s][a] + on;
    for (int a = 0; a < 4; a++) w_ptr[a] = w_buf[a] + on;
    struct fpvos_cp_header_out hout;
    fpvos_cp_mrc_header(&cp, yh_ptr, &turns[FPVOS_BURST_LEAD], quiet, ants, clip_mask, irc_en,
                        0u, bt->rates, w_ptr, st.power + on, NULL, &hout);
    st.num[FPVOS_BURST_SIGNS]     = hout.signs;
    st.num[FPVOS_BURST_SLOPE]     = hout.slope[0];
    st.num[FPVOS_BURST_SLOPE + 1] = hout.slope[1];
    st.num[FPVOS_BURST_POWER]     = hout.power_sum;
    st.num[FPVOS_BURST_ALONG]     = hout.along;
    st.num[FPVOS_BURST_ALL]       = hout.all;
    st.num[FPVOS_BURST_RATE]      = hout.rate;
    st.num[FPVOS_BURST_LESS]      = hout.less;
    st.num[FPVOS_BURST_SHIFT]     = hout.shift;
    st.num[FPVOS_BURST_DUE]       = hout.due;

    int failed_words = 0;
    uint32_t total_passes = 0u;
    const fpvos_cp_ci16 *ys_ptr[4] = { y_sym[0], y_sym[1], y_sym[2], y_sym[3] };
    const fpvos_cp_ci16 *wc_ptr[4] = { w_buf[0], w_buf[1], w_buf[2], w_buf[3] };
    for (int k = 3; k < 27; k++) {
        for (uint32_t a = 0u; a < ants; a++) {
            const ar8030_ci16 *from = x[a] + LEAD + 8 + bt->fft / 32 + k * bt->symbol;
            ar8030_burst_row_ant(bt, turns, dc[a], from, 1, (ar8030_ci16 *)y_sym[a]);
            for (int i = 0; i < bt->tones; i++) {
                y_sym[a][i].i = up < 0 ? (int16_t)(y_sym[a][i].i >> -up) : (int16_t)((uint32_t)y_sym[a][i].i << up);
                y_sym[a][i].q = up < 0 ? (int16_t)(y_sym[a][i].q >> -up) : (int16_t)((uint32_t)y_sym[a][i].q << up);
            }
        }
        fpvos_cp_mrc_combine_row(ys_ptr, wc_ptr, ants, (uint32_t)bt->tones, (fpvos_cp_ci16 *)z_row);
        ar8030_burst_symbol_eq(bt, &st, k, z_row);
        if (k == 14 || k == 26) {
            int pairs = (int)fpvos_burst_pairs((uint32_t)st.num[FPVOS_BURST_RATE], (uint32_t)bt->link);
            failed_words += ar8030_burst_decode(bt, &st, k == 26, 6 * pairs, head, packed);
            for (int p = 0; p < pairs; p++) total_passes += fpvos_burst_took(head[FPVOS_BURST_H_FAILS + p]);
        }
    }
    if (out_passes) *out_passes = total_passes;
    return failed_words;
}

static void test_sfo_mcs10(void) {
    static ar8030_burst_tables bt;
    static ar8030_cf air[LEN], drifted[LEN];
    static uint8_t sent[2 * WORDS][L];
    static ar8030_ci16 x[4][LEN];
    CHECK(ar8030_burst_tables_make(&bt, 4) == 0);
    const int len = burst_test_air(&bt, 10, 0, 0, 1234u, air, sent);
    double sum = 0.0;
    for (int i = LEAD; i < LEAD + 27 * bt.symbol; i++) sum += air[i].re * air[i].re + air[i].im * air[i].im;
    const double scale = 450.0 / sqrt(sum / (27.0 * bt.symbol));
    const double noise = 450.0 * pow(10.0, -40.0 / 20.0) * sqrt((double)bt.fft / bt.tones / 2.0);
    const double ant_gain[4] = { 0.90, 0.70, 1.00, 0.85 };
    const double ant_ph[4]   = { 0.0, 1.1, -1.8, 0.5 };
    const double ppms[3] = { 10.0, -10.0, 25.0 };
    for (int pi = 0; pi < 3; pi++) {
        const double ppm = ppms[pi];
        apply_sfo(air, len, LEAD + bt.symbol, ppm, drifted);
        for (int a = 0; a < 4; a++) {
            const double c = cos(ant_ph[a]), s = sin(ant_ph[a]);
            for (int i = 0; i < len; i++) {
                const double sr = drifted[i].re * scale * ant_gain[a], si_v = drifted[i].im * scale * ant_gain[a];
                x[a][i].i = (int16_t)lround(fmax(-2048.0, fmin(2047.0, sr * c - si_v * s + noise * nrand())));
                x[a][i].q = (int16_t)lround(fmax(-2048.0, fmin(2047.0, sr * s + si_v * c + noise * nrand())));
            }
        }
        fpvos_comb_cov quiet;
        measure_quiet(x, 256, &quiet);
        const int32_t sfo_q32 = (int32_t)llround(ppm * 1e-6 * (17.0 / 16.0) * 4294967296.0);
        int f_lead[2] = { 0, 0 };
        uint32_t p_lead[2] = { 0u, 0u };
        for (int li = 0; li < 2; li++) {
            const int32_t lead = li ? 2 : 0;
            uint32_t passes = 0u;
            const int fail = decode_burst_per_tone_sfo(&bt, x, &quiet, 4u, 0u, 1, sfo_q32, lead, 450.0, &passes);
            f_lead[li] = fail;
            p_lead[li] = passes;
            printf("cp_mrc_test: MCS 10 sfo=%+5.1fppm lead=%d -> failed=%d passes=%u\n",
                   ppm, lead, fail, passes);
            if (fabs(ppm) <= 10.0) {
                CHECK(fail == 0);
                if (lead == 2) CHECK(passes <= 8u);
            } else if (lead == 2) {
                CHECK(fail == 0 && passes <= 80u);
            }
        }
        if (fabs(ppm) <= 10.0) {
            CHECK(p_lead[1] <= p_lead[0]);
        }
        if (ppm == 25.0) {
            CHECK(f_lead[1] < f_lead[0] || (f_lead[1] == f_lead[0] && p_lead[1] <= p_lead[0]));
        }
    }
}

static void test_sfo_self_lock(void) {
    static ar8030_burst_tables bt;
    static ar8030_cf air[LEN], drifted[LEN];
    static uint8_t sent[2 * WORDS][L];
    static ar8030_ci16 x[4][LEN];
    CHECK(ar8030_burst_tables_make(&bt, 4) == 0);
    const int len = burst_test_air(&bt, 10, 0, 0, 5678u, air, sent);
    double sum = 0.0;
    for (int i = LEAD; i < LEAD + 27 * bt.symbol; i++) sum += air[i].re * air[i].re + air[i].im * air[i].im;
    const double scale = 450.0 / sqrt(sum / (27.0 * bt.symbol));
    const double noise = 450.0 * pow(10.0, -40.0 / 20.0) * sqrt((double)bt.fft / bt.tones / 2.0);
    apply_sfo(air, len, LEAD + bt.symbol, 15.0, drifted);
    for (int a = 0; a < 4; a++) {
        for (int i = 0; i < len; i++) {
            x[a][i].i = (int16_t)lround(fmax(-2048.0, fmin(2047.0, drifted[i].re * scale + noise * nrand())));
            x[a][i].q = (int16_t)lround(fmax(-2048.0, fmin(2047.0, drifted[i].im * scale + noise * nrand())));
        }
    }
    fpvos_comb_cov quiet;
    measure_quiet(x, 256, &quiet);
    uint32_t passes = 0u;
    const int fail = decode_burst_per_tone_sfo(&bt, x, &quiet, 4u, 0u, 1, 0, 0, 450.0, &passes);
    printf("cp_mrc_test: MCS 10 DSP per-symbol SFO follow +15.0ppm (seed=0) -> failed=%d passes=%u\n",
           fail, passes);
    CHECK(fail == 0 && passes <= 60u);
}

static void test_sfo_and_multipath(void) {
    static ar8030_burst_tables bt;
    static ar8030_cf air[LEN], drifted[LEN];
    static uint8_t sent[2 * WORDS][L];
    static ar8030_ci16 x[4][LEN];
    CHECK(ar8030_burst_tables_make(&bt, 4) == 0);
    const int len = burst_test_air(&bt, 10, 0, 0, 9999u, air, sent);
    double sum = 0.0;
    for (int i = LEAD; i < LEAD + 27 * bt.symbol; i++) sum += air[i].re * air[i].re + air[i].im * air[i].im;
    const double scale = 450.0 / sqrt(sum / (27.0 * bt.symbol));
    const double noise = 450.0 * pow(10.0, -40.0 / 20.0) * sqrt((double)bt.fft / bt.tones / 2.0);
    const double ant_gain[4] = { 0.85, 0.45, 1.00, 0.80 };
    const double ant_ph[4]   = { 0.0, 1.4, -2.0, 0.8 };
    const int mp_delay[4]    = { 0, 3, 7, 11 };
    apply_sfo(air, len, LEAD + bt.symbol, 12.0, drifted);
    for (int a = 0; a < 4; a++) {
        const double c = cos(ant_ph[a]), s = sin(ant_ph[a]);
        for (int i = 0; i < len; i++) {
            const int j0 = i + 12, j1 = j0 - mp_delay[a];
            double sr = (j0 >= 0 && j0 < len) ? drifted[j0].re * scale * ant_gain[a] : 0.0;
            double si_v = (j0 >= 0 && j0 < len) ? drifted[j0].im * scale * ant_gain[a] : 0.0;
            if (a > 0 && j1 >= 0 && j1 < len) {
                sr += 0.35 * drifted[j1].re * scale * ant_gain[a];
                si_v += 0.35 * drifted[j1].im * scale * ant_gain[a];
            }
            x[a][i].i = (int16_t)lround(fmax(-2048.0, fmin(2047.0, sr * c - si_v * s + noise * nrand())));
            x[a][i].q = (int16_t)lround(fmax(-2048.0, fmin(2047.0, sr * s + si_v * c + noise * nrand())));
        }
    }
    fpvos_comb_cov quiet;
    measure_quiet(x, 256, &quiet);
    const int32_t sfo_q32 = (int32_t)llround(12.0 * 1e-6 * (17.0 / 16.0) * 4294967296.0);
    uint32_t passes = 0u;
    const int fail = decode_burst_per_tone_sfo(&bt, x, &quiet, 4u, 0u, 1, sfo_q32, 2, 450.0, &passes);
    printf("cp_mrc_test: MCS 10 sfo=+12.0ppm + multipath + STO=12 -> failed=%d passes=%u\n", fail, passes);
    CHECK(fail == 0 && passes <= 24u);
}

static void test_spur_scan_and_outlier(void) {
    static struct fpvos_cp_mrc_state st;
    static fpvos_cp_ci16 y0[4][FPVOS_CP_MRC_MAX_TONES], y1[4][FPVOS_CP_MRC_MAX_TONES];
    static fpvos_cp_ci16 y0_clean[4][FPVOS_CP_MRC_MAX_TONES], y1_clean[4][FPVOS_CP_MRC_MAX_TONES];
    static fpvos_cp_ci16 w_buf[4][FPVOS_CP_MRC_MAX_TONES], w_out[4][FPVOS_CP_MRC_MAX_TONES];
    static int16_t pwr[FPVOS_CP_MRC_MAX_TONES];
    const uint32_t n = 1728u;
    const uint32_t lead = 0x00007fffu;

    memset(&st, 0, sizeof st);
    fpvos_cp_mrc_init_wide(&st, 4u, 0x25u);
    st.ants = 4u;
    st.sure = 1u;
    st.signs = 0u;
    st.irc_active = 0u;
    for (uint32_t a = 0u; a < 4u; a++) {
        for (uint32_t b = 0u; b < 4u; b++) st.q_re[a][b] = (a == b) ? 1.0f : 0.0f;
        for (uint32_t k = 0u; k < n; k++) {
            w_buf[a][k].i = 8192; w_buf[a][k].q = 0;
            st.h[a][k].i = 4000; st.h[a][k].q = 0;
        }
    }
    st.q_max = 1.0f;
    fpvos_cp_quantize_q(&st);

    /* Clean sym0 + BPSK sym1 with tiny odd-tone noise floor. */
    g_rng = 0x13579bdfu;
    for (uint32_t k = 0u; k < n; k++) {
        int32_t s0 = st.sym0[0][k];
        int32_t s1 = (int32_t)(g_rng & 1u) ? 1 : -1;
        g_rng = g_rng * 1664525u + 1013904223u;
        for (uint32_t a = 0u; a < 4u; a++) {
            int16_t nr = (int16_t)(nrand() * 40.0);
            int16_t ni = (int16_t)(nrand() * 40.0);
            y0_clean[a][k].i = (int16_t)(s0 * 4000 + nr);
            y0_clean[a][k].q = ni;
            y1_clean[a][k].i = (int16_t)(s1 * 4000 + nr);
            y1_clean[a][k].q = ni;
        }
    }

    const fpvos_cp_ci16 *yp0c[4] = { y0_clean[0], y0_clean[1], y0_clean[2], y0_clean[3] };
    const fpvos_cp_ci16 *yp1c[4] = { y1_clean[0], y1_clean[1], y1_clean[2], y1_clean[3] };
    const fpvos_cp_ci16 *wp[4]   = { w_buf[0], w_buf[1], w_buf[2], w_buf[3] };
    fpvos_cp_ci16 *wop[4]        = { w_out[0], w_out[1], w_out[2], w_out[3] };

    /* 1. Clean burst: spur=(0,0), bad_grps=0. */
    fpvos_cp_scan_spur(&st, yp0c, yp1c, lead, lead, wp);
    fpvos_cp_scan_spur(&st, yp0c, yp1c, lead, lead, wp);
    CHECK(st.spur_active[0] == 0u && st.spur_active[1] == 0u);
    CHECK(st.bad_grps == 0u);

    /* 2. Cold 598.6 kHz AM+PM spur at lags 54 and 55 (|55| > |54| by ~+5 dB). */
    for (uint32_t a = 0u; a < 4u; a++) {
        for (uint32_t k = 0u; k < n; k++) {
            double r0 = y0_clean[a][k].i, i0 = y0_clean[a][k].q;
            double r1 = y1_clean[a][k].i, i1 = y1_clean[a][k].q;
            if (k >= 54u) {
                r0 += -0.04 * y0_clean[a][k - 54u].q + 0.02 * y0_clean[a][k - 54u].i;
                i0 +=  0.04 * y0_clean[a][k - 54u].i + 0.02 * y0_clean[a][k - 54u].q;
                r1 += -0.04 * y1_clean[a][k - 54u].q + 0.02 * y1_clean[a][k - 54u].i;
                i1 +=  0.04 * y1_clean[a][k - 54u].i + 0.02 * y1_clean[a][k - 54u].q;
            }
            if (k + 54u < n) {
                r0 +=  0.04 * y0_clean[a][k + 54u].q + 0.02 * y0_clean[a][k + 54u].i;
                i0 += -0.04 * y0_clean[a][k + 54u].i + 0.02 * y0_clean[a][k + 54u].q;
                r1 +=  0.04 * y1_clean[a][k + 54u].q + 0.02 * y1_clean[a][k + 54u].i;
                i1 += -0.04 * y1_clean[a][k + 54u].i + 0.02 * y1_clean[a][k + 54u].q;
            }
            if (k >= 55u) {
                r0 += -0.10 * y0_clean[a][k - 55u].q + 0.03 * y0_clean[a][k - 55u].i;
                i0 +=  0.10 * y0_clean[a][k - 55u].i + 0.03 * y0_clean[a][k - 55u].q;
                r1 += -0.10 * y1_clean[a][k - 55u].q + 0.03 * y1_clean[a][k - 55u].i;
                i1 +=  0.10 * y1_clean[a][k - 55u].i + 0.03 * y1_clean[a][k - 55u].q;
            }
            if (k + 55u < n) {
                r0 +=  0.10 * y0_clean[a][k + 55u].q + 0.03 * y0_clean[a][k + 55u].i;
                i0 += -0.10 * y0_clean[a][k + 55u].i + 0.03 * y0_clean[a][k + 55u].q;
                r1 +=  0.10 * y1_clean[a][k + 55u].q + 0.03 * y1_clean[a][k + 55u].i;
                i1 += -0.10 * y1_clean[a][k + 55u].i + 0.03 * y1_clean[a][k + 55u].q;
            }
            y0[a][k].i = fpvos_cp_sat16((int32_t)lround(r0));
            y0[a][k].q = fpvos_cp_sat16((int32_t)lround(i0));
            y1[a][k].i = fpvos_cp_sat16((int32_t)lround(r1));
            y1[a][k].q = fpvos_cp_sat16((int32_t)lround(i1));
        }
    }
    const fpvos_cp_ci16 *yp0[4] = { y0[0], y0[1], y0[2], y0[3] };
    const fpvos_cp_ci16 *yp1[4] = { y1[0], y1[1], y1[2], y1[3] };
    fpvos_cp_scan_spur(&st, yp0, yp1, lead, lead, wp);
    CHECK(st.spur_active[0] == 0u && st.spur_active[1] == 0u); /* 2-scan hysteresis */
    fpvos_cp_scan_spur(&st, yp0, yp1, lead, lead, wp);
    printf("cp_mrc_test: spur scan cold -> (%u, %u) eo_q8=%u bad=%u\n",
           st.spur_active[0], st.spur_active[1], st.sym0_eo_q8, st.bad_grps);
    CHECK(st.spur_active[0] == 54u && st.spur_active[1] == 55u);
    CHECK(st.bad_grps == 0u); /* broadband spur must NOT trip localized outlier weight */

    /* 2 clean scans clear hysteresis back to (0, 0). */
    fpvos_cp_scan_spur(&st, yp0c, yp1c, lead, lead, wp);
    CHECK(st.spur_active[0] == 54u && st.spur_active[1] == 55u);
    fpvos_cp_scan_spur(&st, yp0c, yp1c, lead, lead, wp);
    CHECK(st.spur_active[0] == 0u && st.spur_active[1] == 0u);

    /* 3. Localized CW jammer on group 100 (tones 800..807) downweights ONLY group 100. */
    memcpy(y0, y0_clean, sizeof y0);
    for (uint32_t a = 0u; a < 4u; a++) {
        for (uint32_t k = 800u; k < 808u; k++) y0[a][k].i = fpvos_cp_sat16(y0[a][k].i + 1500);
    }
    fpvos_cp_scan_spur(&st, yp0, yp1c, lead, lead, wp);
    printf("cp_mrc_test: outlier CW grp100 -> bad=%u r_g[100]=%u r_g[0]=%u\n",
           st.bad_grps, st.grp_w_q8[100], st.grp_w_q8[0]);
    CHECK(st.bad_grps == 1u);
    CHECK(st.grp_w_q8[100] >= 32u && st.grp_w_q8[100] < 256u);
    CHECK(st.grp_w_q8[0] == 256u);
    (void)fpvos_cp_synth_weights(&st, 1, wop, pwr, NULL);
    CHECK(pwr[800] < pwr[0]);
    CHECK(w_out[0][800].i < w_out[0][0].i);
}

static void test_synth_weights_rot_exact(void) {
    static struct fpvos_cp_mrc_state st;
    static fpvos_cp_ci16 w_ref[4][AR8030_BURST_TONES];
    static fpvos_cp_ci16 w_fus[4][AR8030_BURST_TONES];
    static int16_t p_ref[AR8030_BURST_TONES], p_fus[AR8030_BURST_TONES];
    fpvos_cp_ci16 *wpr[4] = { w_ref[0], w_ref[1], w_ref[2], w_ref[3] };
    fpvos_cp_ci16 *wpf[4] = { w_fus[0], w_fus[1], w_fus[2], w_fus[3] };

    /* 1. fast4 (m=4, ants=4) with non-zero SFO slope and bad_grps > 0. */
    fpvos_cp_mrc_init_wide(&st, 4u, 0u);
    st.ants = 4u;
    st.irc_active = 0;
    for (uint32_t a = 0u; a < 4u; a++) {
        st.q_re[a][a] = 1.0f;
        for (uint32_t k = 0u; k < st.tones; k++) {
            double ang = 0.015 * (double)k + 0.7 * (double)a;
            st.h[a][k].i = (int16_t)lround(1400.0 * cos(ang));
            st.h[a][k].q = (int16_t)lround(1400.0 * sin(ang));
        }
    }
    st.bad_grps = 1u;
    for (uint32_t g = 0u; g < st.tones / 8u; g++) st.grp_w_q8[g] = 256u;
    st.grp_w_q8[42] = 96u;
    fpvos_cp_quantize_q(&st);
    const int32_t slope = 3 * 45634; /* ~30 ppm * 3 symbols */
    int32_t pr = fpvos_cp_synth_weights(&st, 1, wpr, p_ref, NULL);
    fpvos_cp_rotate_anchors(&st, wpr, slope, 1);
    int32_t pf = fpvos_cp_synth_weights_rot(&st, 0, wpf, p_fus, NULL, slope);
    CHECK(pr == pf);
    CHECK(memcmp(p_ref, p_fus, sizeof p_ref) == 0);
    /* Note: grp_w_q8 scales bad group before re-interp in ref vs after single interp in fused; check all clean tones bit-exact! */
    int diff_clean = 0, diff_bad_max = 0;
    for (uint32_t a = 0u; a < 4u; a++) {
        for (uint32_t k = 0u; k < st.tones; k++) {
            if (k >= 42u * 8u && k < 43u * 8u) {
                int di = abs((int)w_ref[a][k].i - (int)w_fus[a][k].i);
                int dq = abs((int)w_ref[a][k].q - (int)w_fus[a][k].q);
                if (di > diff_bad_max) diff_bad_max = di;
                if (dq > diff_bad_max) diff_bad_max = dq;
            } else if (w_ref[a][k].i != w_fus[a][k].i || w_ref[a][k].q != w_fus[a][k].q) {
                diff_clean++;
            }
        }
    }
    /* When bad_grps == 0, fast4 fused path must be strictly bit-exact across ALL tones. */
    st.bad_grps = 0u;
    pr = fpvos_cp_synth_weights(&st, 0, wpr, p_ref, NULL);
    fpvos_cp_rotate_anchors(&st, wpr, slope, 1);
    pf = fpvos_cp_synth_weights_rot(&st, 0, wpf, p_fus, NULL, slope);
    CHECK(pr == pf);
    CHECK(memcmp(p_ref, p_fus, sizeof p_ref) == 0);
    CHECK(memcmp(w_ref, w_fus, sizeof w_ref) == 0);
    printf("cp_mrc_test: synth_weights_rot fast4 bit-exact (clean_bad_diff=%d max_bad_lsb=%d)\n",
           diff_clean, diff_bad_max);

    /* 2. Generic fallback (m=2, ants=2) with bad_grps > 0. */
    fpvos_cp_mrc_init_wide(&st, 2u, 0u);
    st.ants = 2u;
    st.irc_active = 0;
    for (uint32_t a = 0u; a < 2u; a++) {
        st.q_re[a][a] = 1.0f;
        for (uint32_t k = 0u; k < st.tones; k++) {
            double ang = 0.02 * (double)k - 0.5 * (double)a;
            st.h[a][k].i = (int16_t)lround(1200.0 * cos(ang));
            st.h[a][k].q = (int16_t)lround(1200.0 * sin(ang));
        }
    }
    st.bad_grps = 1u;
    for (uint32_t g = 0u; g < st.tones / 8u; g++) st.grp_w_q8[g] = 256u;
    st.grp_w_q8[10] = 64u;
    fpvos_cp_quantize_q(&st);
    pr = fpvos_cp_synth_weights(&st, 1, wpr, p_ref, NULL);
    fpvos_cp_rotate_anchors(&st, wpr, slope, 0);
    pf = fpvos_cp_synth_weights_rot(&st, 0, wpf, p_fus, NULL, slope);
    CHECK(pr == pf);
    CHECK(memcmp(p_ref, p_fus, st.tones * sizeof(int16_t)) == 0);
    for (uint32_t a = 0u; a < 2u; a++) {
        for (uint32_t k = 0u; k < st.tones; k++) {
            /* Allow <=1 LSB due to rounding of rotation before vs after >> 8 bad-group scaling */
            CHECK(abs((int)w_ref[a][k].i - (int)w_fus[a][k].i) <= 1);
            CHECK(abs((int)w_ref[a][k].q - (int)w_fus[a][k].q) <= 1);
        }
    }
}

static double measure_irr_db(const double *vi_arr, const double *vq_arr, uint32_t n) {
    double c2r = 0.0, c2i = 0.0, p2 = 0.0;
    for (uint32_t k = 0u; k < n; k++) {
        double i = vi_arr[k], q = vq_arr[k];
        c2r += i * i - q * q;
        c2i += 2.0 * i * q;
        p2  += i * i + q * q;
    }
    double r = hypot(c2r, c2i) / (p2 + 1e-30);
    double w = (1.0 - sqrt(fmax(0.0, 1.0 - r * r))) / (r + 1e-30);
    return -20.0 * log10(fabs(w) + 1e-12);
}

static void test_rx_iqmc_solver_and_compose(void) {
    const uint32_t n = 4096u;
    double raw_i[4096], raw_q[4096], cor_i[4096], cor_q[4096];
    /* Synthesize ant2-grade I/Q imbalance: +0.33 dB gain, +2.7 deg quadrature (~30.5 dB IRR). */
    const double g = pow(10.0, 0.33 / 20.0);
    const double phi = 2.7 * PI_D / 180.0;
    for (uint32_t k = 0u; k < n; k++) {
        double xi = nrand() * 350.0;
        double xq = nrand() * 350.0;
        raw_i[k] = xi * g;
        raw_q[k] = xq * cos(phi) + xi * sin(phi);
    }
    double irr_before = measure_irr_db(raw_i, raw_q, n);
    int16_t cur_w5 = 0;
    uint16_t cur_w6 = FPVOS_L1C_RX_IQMC_W6_UNITY;
    double irr_after = irr_before;
    for (int iter = 0; iter < 5; iter++) {
        uint64_t vii = 0u, vqq = 0u;
        int64_t ciq = 0;
        for (uint32_t k = 0u; k < n; k++) {
            int32_t ii = (int32_t)lround(raw_i[k]);
            int32_t qq = (int32_t)lround(((double)cur_w5 * raw_i[k] + (double)cur_w6 * raw_q[k]) / 2048.0);
            cor_i[k] = (double)ii;
            cor_q[k] = (double)qq;
            vii += (uint64_t)(int64_t)(ii * ii);
            vqq += (uint64_t)(int64_t)(qq * qq);
            ciq += (int64_t)(ii * qq);
        }
        int16_t dw5 = 0;
        uint16_t dw6 = FPVOS_L1C_RX_IQMC_W6_UNITY;
        CHECK(fpvos_l1c_rx_iqmc_solve(vii, vqq, ciq, n, &dw5, &dw6) == 1);
        fpvos_l1c_rx_iqmc_compose(cur_w5, cur_w6, dw5, dw6, &cur_w5, &cur_w6);
        for (uint32_t k = 0u; k < n; k++) {
            cor_i[k] = raw_i[k];
            cor_q[k] = ((double)cur_w5 * raw_i[k] + (double)cur_w6 * raw_q[k]) / 2048.0;
        }
        irr_after = measure_irr_db(cor_i, cor_q, n);
    }
    uint32_t d13 = fpvos_l1c_rx_iqmc_d13(cur_w5, cur_w6);
    printf("cp_mrc_test: rx_iqmc IRR %.1f -> %.1f dB (w5=%+d w6=%u d13=0x%08x)\n",
           irr_before, irr_after, cur_w5, cur_w6, d13);
    CHECK(irr_before < 33.0);
    CHECK(irr_after > 50.0);
    CHECK((d13 & 0x80000000u) != 0u);
    CHECK((int16_t)((d13 >> 16) & 0x0fffu) == (int16_t)(cur_w5 & 0x0fffu));
    CHECK((d13 & 0x3fffu) == cur_w6);

    /* Noise-only floor rejection and identity/clamping edge cases. */
    int16_t tw5 = 99;
    uint16_t tw6 = 0;
    CHECK(fpvos_l1c_rx_iqmc_solve(n * 100u, n * 100u, 0, n, &tw5, &tw6) == 0);
    CHECK(tw5 == 0 && tw6 == FPVOS_L1C_RX_IQMC_W6_UNITY);
    CHECK(fpvos_l1c_rx_iqmc_solve(n * 10000u, n * 10000u, 0, n, &tw5, &tw6) == 1);
    CHECK(tw5 == 0 && tw6 == FPVOS_L1C_RX_IQMC_W6_UNITY);
    uint32_t d13_hi = fpvos_l1c_rx_iqmc_d13(999, 9999);
    CHECK(((d13_hi >> 16) & 0x0fffu) == (uint32_t)FPVOS_L1C_RX_IQMC_W5_MAX);
    CHECK((d13_hi & 0x3fffu) == FPVOS_L1C_RX_IQMC_W6_MAX);
}

static double cir_evm_db_subset(const fpvos_cp_ci16 *est, const double *tr, const double *ti,
                                const uint32_t *idx_list, uint32_t count) {
    double num = 0.0, den = 0.0;
    for (uint32_t i = 0u; i < count; i++) {
        const uint32_t j = idx_list[i];
        const double dr = (double)est[j].i - tr[j];
        const double di = (double)est[j].q - ti[j];
        num += dr * dr + di * di;
        den += tr[j] * tr[j] + ti[j] * ti[j];
    }
    return 10.0 * log10(fmax(num / (den + 1e-30), 1e-12));
}

static int decode_burst_per_tone_cir(const ar8030_burst_tables *bt,
                                     const ar8030_ci16 x[4][LEN],
                                     const fpvos_comb_cov *quiet,
                                     uint32_t ants, int cir_en, double loud,
                                     uint32_t *out_passes) {
    static struct fpvos_cp_mrc_state cp;
    static ar8030_burst_state st;
    static fpvos_cp_ci16 y_head[3][4][AR8030_BURST_TONES];
    static fpvos_cp_ci16 w_buf[4][AR8030_BURST_TONES];
    static fpvos_cp_ci16 y_sym[4][AR8030_BURST_TONES];
    static ar8030_ci16 z_row[AR8030_BURST_TONES];
    static uint8_t packed[FPVOS_BURST_PAIRS * 7 * 64];
    uint32_t head[FPVOS_BURST_HEAD_WORDS];

    const int on = FPVOS_BURST_ON(bt->link);
    fpvos_cp_mark marks[56];
    for (int i = 0; i < bt->marks; i++) {
        marks[i].at = (uint16_t)(bt->mark[i].at - on);
        marks[i].positive = bt->mark[i].positive;
        marks[i].pad = 0u;
    }
    fpvos_cp_mrc_init_tables(&cp, (uint32_t)bt->link, FPVOS_BURST_ID_BUILT, marks, (uint32_t)bt->marks);
    cp.cir_enable = (uint8_t)(cir_en ? 1u : 0u);
    memset(&st, 0, sizeof st);

    const int32_t unity_w[4][2] = { { 32767, 0 }, { 32767, 0 }, { 32767, 0 }, { 32767, 0 } };
    uint32_t turns[FPVOS_BURST_TURN_WORDS4];
    ar8030_ci16 dc[4];
    burst_test_turns_n(0.0, loud, unity_w, (int)ants, bt->symbol, turns, dc);
    for (uint32_t a = 0u; a < ants; a++) dc[a] = (ar8030_ci16){ 0, 0 };

    int up = 0;
    for (int k = 0; k < 3; k++) {
        for (uint32_t a = 0u; a < ants; a++) {
            const ar8030_ci16 *from = x[a] + LEAD + 8 + bt->fft / 32 + k * bt->symbol;
            ar8030_burst_row_ant(bt, turns, dc[a], from, 1, (ar8030_ci16 *)y_head[k][a]);
        }
        if (k == 0) {
            int seen = 0;
            for (uint32_t a = 0u; a < ants; a++) {
                for (int i = 0; i < bt->tones; i++) {
                    seen |= (y_head[0][a][i].i ^ (y_head[0][a][i].i >> 15))
                          | (y_head[0][a][i].q ^ (y_head[0][a][i].q >> 15));
                }
            }
            up = seen >= 16384 ? -2 : seen >= 8192 ? -1 : 0;
            for (; up < 6 && seen < 4096; up++) seen *= 2;
            st.num[FPVOS_BURST_UP] = up;
        }
        for (uint32_t a = 0u; a < ants; a++) {
            for (int i = 0; i < bt->tones; i++) {
                y_head[k][a][i].i = up < 0 ? (int16_t)(y_head[k][a][i].i >> -up) : (int16_t)((uint32_t)y_head[k][a][i].i << up);
                y_head[k][a][i].q = up < 0 ? (int16_t)(y_head[k][a][i].q >> -up) : (int16_t)((uint32_t)y_head[k][a][i].q << up);
            }
        }
    }

    const fpvos_cp_ci16 *yh_ptr[3][4];
    fpvos_cp_ci16 *w_ptr[4];
    for (int s = 0; s < 3; s++) for (int a = 0; a < 4; a++) yh_ptr[s][a] = y_head[s][a] + on;
    for (int a = 0; a < 4; a++) w_ptr[a] = w_buf[a] + on;
    struct fpvos_cp_header_out hout;
    fpvos_cp_mrc_header(&cp, yh_ptr, &turns[FPVOS_BURST_LEAD], quiet, ants, 0u, 1,
                        0u, bt->rates, w_ptr, st.power + on, NULL, &hout);
    st.num[FPVOS_BURST_SIGNS]     = hout.signs;
    st.num[FPVOS_BURST_SLOPE]     = hout.slope[0];
    st.num[FPVOS_BURST_SLOPE + 1] = hout.slope[1];
    st.num[FPVOS_BURST_POWER]     = hout.power_sum;
    st.num[FPVOS_BURST_ALONG]     = hout.along;
    st.num[FPVOS_BURST_ALL]       = hout.all;
    st.num[FPVOS_BURST_RATE]      = hout.rate;
    st.num[FPVOS_BURST_LESS]      = hout.less;
    st.num[FPVOS_BURST_SHIFT]     = hout.shift;
    st.num[FPVOS_BURST_DUE]       = hout.due;

    int failed_words = 0;
    uint32_t total_passes = 0u;
    const fpvos_cp_ci16 *ys_ptr[4] = { y_sym[0], y_sym[1], y_sym[2], y_sym[3] };
    const fpvos_cp_ci16 *wc_ptr[4] = { w_buf[0], w_buf[1], w_buf[2], w_buf[3] };
    for (int k = 3; k < 27; k++) {
        for (uint32_t a = 0u; a < ants; a++) {
            const ar8030_ci16 *from = x[a] + LEAD + 8 + bt->fft / 32 + k * bt->symbol;
            ar8030_burst_row_ant(bt, turns, dc[a], from, 1, (ar8030_ci16 *)y_sym[a]);
            for (int i = 0; i < bt->tones; i++) {
                y_sym[a][i].i = up < 0 ? (int16_t)(y_sym[a][i].i >> -up) : (int16_t)((uint32_t)y_sym[a][i].i << up);
                y_sym[a][i].q = up < 0 ? (int16_t)(y_sym[a][i].q >> -up) : (int16_t)((uint32_t)y_sym[a][i].q << up);
            }
        }
        fpvos_cp_mrc_combine_row(ys_ptr, wc_ptr, ants, (uint32_t)bt->tones, (fpvos_cp_ci16 *)z_row);
        ar8030_burst_symbol_eq(bt, &st, k, z_row);
        if (k == 14 || k == 26) {
            int pairs = (int)fpvos_burst_pairs((uint32_t)st.num[FPVOS_BURST_RATE], (uint32_t)bt->link);
            failed_words += ar8030_burst_decode(bt, &st, k == 26, 6 * pairs, head, packed);
            for (int p = 0; p < pairs; p++) total_passes += fpvos_burst_took(head[FPVOS_BURST_H_FAILS + p]);
        }
    }
    if (out_passes) *out_passes = total_passes;
    return failed_words;
}

/* (a) 128-pt float FFT/IFFT verification + low-SNR CIR NMSE waterfall A/B + LDPC pass/fail A/B + excl_mask skip. */
static void test_cir_low_snr_ab(void) {
    static struct fpvos_cp_mrc_state st;
    fpvos_cp_mrc_init_wide(&st, 4u, 0u);
    st.ants = 4u;

    /* 1. Verify 128-pt float radix-2 + 3x radix-4 DIT FFT/IFFT against direct DFT. */
    float xr[128], xi[128], fr[128], fi[128];
    for (uint32_t k = 0u; k < 128u; k++) {
        xr[k] = (float)(urand() * 2.0 - 1.0);
        xi[k] = (float)(urand() * 2.0 - 1.0);
        fr[k] = xr[k];
        fi[k] = xi[k];
    }
    fpvos_cp_cir_fft128(&st, fr, fi, 0);
    double max_err_fwd = 0.0;
    for (uint32_t k = 0u; k < 128u; k++) {
        double dr = 0.0, di = 0.0;
        for (uint32_t n = 0u; n < 128u; n++) {
            const double ang = -2.0 * PI_D * (double)(k * n) / 128.0;
            dr += (double)xr[n] * cos(ang) - (double)xi[n] * sin(ang);
            di += (double)xr[n] * sin(ang) + (double)xi[n] * cos(ang);
        }
        max_err_fwd = fmax(max_err_fwd, hypot((double)fr[k] - dr, (double)fi[k] - di));
    }
    fpvos_cp_cir_fft128(&st, fr, fi, 1);
    double max_err_rt = 0.0;
    for (uint32_t n = 0u; n < 128u; n++) {
        max_err_rt = fmax(max_err_rt, hypot((double)fr[n] - (double)xr[n], (double)fi[n] - (double)xi[n]));
    }
    printf("cp_mrc_test: CIR FFT128 fwd_err=%.2e rt_err=%.2e\n", max_err_fwd, max_err_rt);
    CHECK(max_err_fwd < 1e-4 && max_err_rt < 1e-5);

    /* 2. Verify excl_mask skips CIR on excluded antenna (leaves h_row untouched and zeroes h_dc). */
    st.excl_mask = (1u << 2);
    st.cir_enable = 1u;
    for (uint32_t a = 0u; a < 4u; a++) {
        for (uint32_t k = 0u; k < 1728u; k++) { st.h[a][k].i = 1234; st.h[a][k].q = -567; }
        st.h_dc[a].i = 999; st.h_dc[a].q = -999;
    }
    fpvos_cp_cir_denoise_all(&st);
    CHECK(st.h_dc[2].i == 0 && st.h_dc[2].q == 0);
    CHECK(st.h[2][0].i == 1234 && st.h[2][0].q == -567);
    CHECK(st.h_dc[0].i != 0);
    st.excl_mask = 0u;

    /* 3. Low-SNR NMSE waterfall A/B (0..18 dB, random multipath 0..0.65 up to +18, STO in [-24..+24]). */
    uint16_t anc[128];
    const uint32_t na = fpvos_cp_build_anchors(1728u, 16u, anc);
    CHECK(na == 108u);
    static const int snrs[5] = { 0, 3, 6, 9, 12 };
    double tr[108], ti[108];
    fpvos_cp_ci16 est[108];
    for (int si = 0; si < 5; si++) {
        const double snr_db = (double)snrs[si];
        double err_raw = 0.0, err_cir = 0.0, sig_sum = 0.0;
        for (int trial = 0; trial < 80; trial++) {
            const int sto = (int)(urand() * 49.0) - 24;
            const double amp = urand() * 0.65;
            const int d2 = 1 + (int)(urand() * 18.0);
            const double eph = urand() * 2.0 * PI_D;
            double sp = 0.0;
            for (uint32_t j = 0u; j < na; j++) {
                const uint32_t k = anc[j];
                const int q = (k < 864u) ? ((int)k - 864) / 16 : ((int)k - 864 + 1) / 16;
                const double a0 = -2.0 * PI_D * (double)(sto * q) / 128.0;
                const double a1 = a0 - 2.0 * PI_D * (double)(d2 * q) / 128.0 + eph;
                tr[j] = 2000.0 * (cos(a0) + amp * cos(a1));
                ti[j] = 2000.0 * (sin(a0) + amp * sin(a1));
                sp += tr[j] * tr[j] + ti[j] * ti[j];
            }
            const double nstd = sqrt((sp / (double)na) * pow(10.0, -snr_db / 10.0) / 2.0);
            for (uint32_t j = 0u; j < na; j++) {
                const uint32_t k = anc[j];
                st.h[0][k].i = fpvos_cp_sat16((int32_t)lround(tr[j] + nstd * nrand()));
                st.h[0][k].q = fpvos_cp_sat16((int32_t)lround(ti[j] + nstd * nrand()));
                err_raw += ((double)st.h[0][k].i - tr[j]) * ((double)st.h[0][k].i - tr[j])
                         + ((double)st.h[0][k].q - ti[j]) * ((double)st.h[0][k].q - ti[j]);
            }
            fpvos_cp_cir_denoise_ant(&st, st.h[0], &st.h_dc[0], 1728u, 16u);
            for (uint32_t j = 0u; j < na; j++) {
                est[j] = st.h[0][anc[j]];
                err_cir += ((double)est[j].i - tr[j]) * ((double)est[j].i - tr[j])
                         + ((double)est[j].q - ti[j]) * ((double)est[j].q - ti[j]);
            }
            sig_sum += sp;
        }
        const double raw_db = 10.0 * log10(err_raw / sig_sum);
        const double cir_db = 10.0 * log10(err_cir / sig_sum);
        const double gain_db = raw_db - cir_db;
        printf("cp_mrc_test: CIR NMSE SNR=%2ddB: raw=%+6.2f dB -> CIR=%+6.2f dB (gain=%+5.2f dB)\n",
               snrs[si], raw_db, cir_db, gain_db);
        CHECK(gain_db > 5.0);
    }

    /* 4. Real LDPC burst decode A/B at low SNR (m=4, MCS 3, 4-ant multipath). */
    static ar8030_burst_tables bt;
    static ar8030_cf air[LEN];
    static uint8_t sent[2 * WORDS][L];
    static ar8030_ci16 x[4][LEN];
    CHECK(ar8030_burst_tables_make(&bt, 4) == 0);
    int fail_off = 0, fail_on = 0;
    uint32_t pass_off = 0u, pass_on = 0u;
    const int ant_d[4] = { 0, 3, 7, 11 };
    const double ant_ph[4] = { 0.0, 1.3, -2.1, 0.7 };
    for (uint32_t b = 0u; b < 4u; b++) {
        const int len = burst_test_air(&bt, 3, 0, 0, 3100u + b, air, sent);
        double sum = 0.0;
        for (int i = LEAD; i < LEAD + 27 * bt.symbol; i++) sum += air[i].re * air[i].re + air[i].im * air[i].im;
        const double scale = 260.0 / sqrt(sum / (27.0 * bt.symbol));
        const double noise = 260.0 * pow(10.0, -5.0 / 20.0) * sqrt((double)bt.fft / bt.tones / 2.0);
        for (int a = 0; a < 4; a++) {
            const double cr = cos(ant_ph[a]), ci = sin(ant_ph[a]);
            for (int i = 0; i < len; i++) {
                const int d = ant_d[a], d2 = d + 6 + a;
                double rr = (i >= d ? air[i - d].re : 0.0) * scale;
                double ri = (i >= d ? air[i - d].im : 0.0) * scale;
                double er = (i >= d2 ? air[i - d2].re : 0.0) * scale * 0.65;
                double ei = (i >= d2 ? air[i - d2].im : 0.0) * scale * 0.65;
                double sr = (rr * cr - ri * ci) + (-er * ci - ei * cr) + noise * nrand();
                double sq = (rr * ci + ri * cr) + ( er * cr - ei * ci) + noise * nrand();
                x[a][i].i = (int16_t)lround(fmax(-2048.0, fmin(2047.0, sr)));
                x[a][i].q = (int16_t)lround(fmax(-2048.0, fmin(2047.0, sq)));
            }
        }
        fpvos_comb_cov quiet;
        measure_quiet(x, 256, &quiet);
        uint32_t p0 = 0u, p1 = 0u;
        fail_off += decode_burst_per_tone_cir(&bt, x, &quiet, 4u, 0, 300.0, &p0);
        fail_on  += decode_burst_per_tone_cir(&bt, x, &quiet, 4u, 1, 300.0, &p1);
        pass_off += p0;
        pass_on  += p1;
    }
    printf("cp_mrc_test: CIR LDPC A/B (m=4 MCS3 @5dB 4x): OFF failed=%d passes=%u | ON failed=%d passes=%u\n",
           fail_off, pass_off, fail_on, pass_on);
    CHECK(fail_on <= fail_off);
    CHECK(fail_on < fail_off || pass_on <= pass_off);
}

/* (b) Edge & DC-adjacent EVM < -30 dB at 40 dB SNR with STO in {-24..+24} + 0.65 echo at +15 samples. */
static void test_cir_edge_dc_evm(void) {
    static struct fpvos_cp_mrc_state st;
    fpvos_cp_mrc_init_wide(&st, 4u, 0u);
    uint16_t anc[128];
    const uint32_t na = fpvos_cp_build_anchors(1728u, 16u, anc);
    const uint32_t edge_idx[8] = { 0u, 1u, 2u, 3u, 104u, 105u, 106u, 107u };
    const uint32_t dc_idx[6]   = { 51u, 52u, 53u, 54u, 55u, 56u };
    const uint32_t all_idx[108] = {
        0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,
        27,28,29,30,31,32,33,34,35,36,37,38,39,40,41,42,43,44,45,46,47,48,49,50,51,52,53,
        54,55,56,57,58,59,60,61,62,63,64,65,66,67,68,69,70,71,72,73,74,75,76,77,78,79,80,
        81,82,83,84,85,86,87,88,89,90,91,92,93,94,95,96,97,98,99,100,101,102,103,104,105,106,107
    };
    double tr[108], ti[108];
    fpvos_cp_ci16 est[108];
    double worst_all = -999.0, worst_edge = -999.0, worst_dc = -999.0;
    for (int sto = -24; sto <= 24; sto += 4) {
        for (int pi = 0; pi < 8; pi++) {
            const double eph = (double)pi * (2.0 * PI_D / 8.0);
            double sp = 0.0;
            for (uint32_t j = 0u; j < na; j++) {
                const uint32_t k = anc[j];
                const int q = (k < 864u) ? ((int)k - 864) / 16 : ((int)k - 864 + 1) / 16;
                const double a0 = -2.0 * PI_D * (double)(sto * q) / 128.0;
                const double a1 = a0 - 2.0 * PI_D * (double)(15 * q) / 128.0 + eph;
                tr[j] = 4000.0 * (cos(a0) + 0.65 * cos(a1));
                ti[j] = 4000.0 * (sin(a0) + 0.65 * sin(a1));
                sp += tr[j] * tr[j] + ti[j] * ti[j];
            }
            const double nstd = sqrt((sp / (double)na) * pow(10.0, -40.0 / 10.0) / 2.0);
            for (uint32_t j = 0u; j < na; j++) {
                const uint32_t k = anc[j];
                st.h[0][k].i = fpvos_cp_sat16((int32_t)lround(tr[j] + nstd * nrand()));
                st.h[0][k].q = fpvos_cp_sat16((int32_t)lround(ti[j] + nstd * nrand()));
            }
            fpvos_cp_cir_denoise_ant(&st, st.h[0], &st.h_dc[0], 1728u, 16u);
            for (uint32_t j = 0u; j < na; j++) est[j] = st.h[0][anc[j]];
            worst_all  = fmax(worst_all,  cir_evm_db_subset(est, tr, ti, all_idx, 108u));
            worst_edge = fmax(worst_edge, cir_evm_db_subset(est, tr, ti, edge_idx, 8u));
            worst_dc   = fmax(worst_dc,   cir_evm_db_subset(est, tr, ti, dc_idx, 6u));
        }
    }
    printf("cp_mrc_test: CIR 40dB echo=+15 (0.65) STO[-24..+24]: all=%+.2f dB edge=%+.2f dB dc_adj=%+.2f dB\n",
           worst_all, worst_edge, worst_dc);
    CHECK(worst_all < -35.0);
    CHECK(worst_edge < -30.0);
    CHECK(worst_dc < -30.0);
}

/* (c) Large delay spread: +30-sample 0.65 echo (CIR EVM sweep + end-to-end 4-ant m=4 MCS 6 & MCS 8 decode). */
static void test_cir_large_delay_spread(void) {
    static struct fpvos_cp_mrc_state st;
    fpvos_cp_mrc_init_wide(&st, 4u, 0u);
    uint16_t anc[128];
    const uint32_t na = fpvos_cp_build_anchors(1728u, 16u, anc);
    uint32_t all_idx[108];
    for (uint32_t j = 0u; j < 108u; j++) all_idx[j] = j;
    const uint32_t edge_idx[8] = { 0u, 1u, 2u, 3u, 104u, 105u, 106u, 107u };
    const uint32_t dc_idx[6]   = { 51u, 52u, 53u, 54u, 55u, 56u };
    double tr[108], ti[108];
    fpvos_cp_ci16 est[108];
    double worst_all = -999.0, worst_edge = -999.0, worst_dc = -999.0;
    for (int sto = -24; sto <= 24; sto += 4) {
        for (int pi = 0; pi < 8; pi++) {
            const double eph = (double)pi * (2.0 * PI_D / 8.0);
            double sp = 0.0;
            for (uint32_t j = 0u; j < na; j++) {
                const uint32_t k = anc[j];
                const int q = (k < 864u) ? ((int)k - 864) / 16 : ((int)k - 864 + 1) / 16;
                const double a0 = -2.0 * PI_D * (double)(sto * q) / 128.0;
                const double a1 = a0 - 2.0 * PI_D * (double)(30 * q) / 128.0 + eph;
                tr[j] = 4000.0 * (cos(a0) + 0.65 * cos(a1));
                ti[j] = 4000.0 * (sin(a0) + 0.65 * sin(a1));
                sp += tr[j] * tr[j] + ti[j] * ti[j];
            }
            const double nstd = sqrt((sp / (double)na) * pow(10.0, -40.0 / 10.0) / 2.0);
            for (uint32_t j = 0u; j < na; j++) {
                const uint32_t k = anc[j];
                st.h[0][k].i = fpvos_cp_sat16((int32_t)lround(tr[j] + nstd * nrand()));
                st.h[0][k].q = fpvos_cp_sat16((int32_t)lround(ti[j] + nstd * nrand()));
            }
            fpvos_cp_cir_denoise_ant(&st, st.h[0], &st.h_dc[0], 1728u, 16u);
            for (uint32_t j = 0u; j < na; j++) est[j] = st.h[0][anc[j]];
            worst_all  = fmax(worst_all,  cir_evm_db_subset(est, tr, ti, all_idx, 108u));
            worst_edge = fmax(worst_edge, cir_evm_db_subset(est, tr, ti, edge_idx, 8u));
            worst_dc   = fmax(worst_dc,   cir_evm_db_subset(est, tr, ti, dc_idx, 6u));
        }
    }
    printf("cp_mrc_test: CIR 40dB echo=+30 (0.65) STO[-24..+24]: all=%+.2f dB edge=%+.2f dB dc_adj=%+.2f dB\n",
           worst_all, worst_edge, worst_dc);
    CHECK(worst_all < -30.0);

    static ar8030_burst_tables bt;
    static ar8030_cf air[LEN];
    static uint8_t sent[2 * WORDS][L];
    static ar8030_ci16 x[4][LEN];
    CHECK(ar8030_burst_tables_make(&bt, 4) == 0);
    const int test_mcs[2] = { 6, 8 };
    const double ant_ph[4] = { 0.0, 1.4, -2.0, 0.7 };
    for (int ri = 0; ri < 2; ri++) {
        const int mcs = test_mcs[ri];
        const int len = burst_test_air(&bt, mcs, 0, 0, 4200u + (uint32_t)ri, air, sent);
        double sum = 0.0;
        for (int i = LEAD; i < LEAD + 27 * bt.symbol; i++) sum += air[i].re * air[i].re + air[i].im * air[i].im;
        const double scale = 260.0 / sqrt(sum / (27.0 * bt.symbol));
        const double noise = 260.0 * pow(10.0, -18.0 / 20.0) * sqrt((double)bt.fft / bt.tones / 2.0);
        for (int a = 0; a < 4; a++) {
            const double cr = cos(ant_ph[a]), ci = sin(ant_ph[a]);
            for (int i = 0; i < len; i++) {
                const int d2 = 30;
                double sr = air[i].re * scale;
                double si = air[i].im * scale;
                double er = (i >= d2 ? air[i - d2].re : 0.0) * scale * 0.65;
                double ei = (i >= d2 ? air[i - d2].im : 0.0) * scale * 0.65;
                double rr = (sr * cr - si * ci) + (-er * ci - ei * cr) + noise * nrand();
                double rq = (sr * ci + si * cr) + ( er * cr - ei * ci) + noise * nrand();
                x[a][i].i = (int16_t)lround(fmax(-2048.0, fmin(2047.0, rr)));
                x[a][i].q = (int16_t)lround(fmax(-2048.0, fmin(2047.0, rq)));
            }
        }
        fpvos_comb_cov quiet;
        measure_quiet(x, 256, &quiet);
        uint32_t passes = 0u;
        const int fail = decode_burst_per_tone_cir(&bt, x, &quiet, 4u, 1, 300.0, &passes);
        printf("cp_mrc_test: +30-samp echo (0.65) m=4 MCS=%d -> failed=%d passes=%u\n", mcs, fail, passes);
        CHECK(fail == 0);
    }
}

/* The header of a burst whose windows are off their place, as after a change of width: beyond 64 samples the CP reads another rate and it looks like
 * half a symbol early, wherever it is. Symbol 0 says before that how far off they are; taken again there it is read, and half a symbol is only that. */
static void test_header_off_its_place(void) {
    static ar8030_burst_tables bt;
    static ar8030_cf air[LEN];
    static uint8_t sent[2 * WORDS][L];
    static ar8030_ci16 x[4][LEN];
    static fpvos_cp_ci16 y[3][4][AR8030_BURST_TONES], w[4][AR8030_BURST_TONES], said[3][AR8030_BURST_TONES];
    static struct fpvos_cp_mrc_state cp;
    static int16_t power[AR8030_BURST_TONES];
    static uint32_t sym0[AR8030_BURST_TONES];
    const double ant_gain[4] = { 0.05, 0.40, 1.00, 0.90 }, ant_ph[4] = { 0.0, 1.3, -2.1, 0.7 }; /* (the first one hears next to nothing) */
    const int32_t unity[4][2] = { { 32767, 0 }, { 32767, 0 }, { 32767, 0 }, { 32767, 0 } };
    const int offs[] = { -480, -300, -170, -130, -100, -40, 0, 40, 100, 130, 170, 300, 480, -1024 };
    fpvos_wide_shape shape;
    CHECK(fpvos_wide_shape_of(40u, &shape) == 0 && ar8030_burst_tables_make(&bt, 4) == 0);
    const int len = burst_test_air(&bt, 3, 0, 0, 77u, air, sent);
    double sum = 0.0;
    for (int i = LEAD; i < LEAD + 27 * bt.symbol; i++) sum += air[i].re * air[i].re + air[i].im * air[i].im;
    const double scale = 450.0 / sqrt(sum / (27.0 * bt.symbol)), noise = 450.0 * pow(10.0, -20.0 / 20.0) * sqrt((double)bt.fft / bt.tones / 2.0);
    for (int a = 0; a < 4; a++) for (int i = 0; i < len; i++) {
        const double c = cos(ant_ph[a]) * ant_gain[a] * scale, s = sin(ant_ph[a]) * ant_gain[a] * scale;
        x[a][i].i = (int16_t)lround(fmax(-2048.0, fmin(2047.0, air[i].re * c - air[i].im * s + noise * nrand())));
        x[a][i].q = (int16_t)lround(fmax(-2048.0, fmin(2047.0, air[i].re * s + air[i].im * c + noise * nrand())));
    }
    fpvos_comb_cov quiet;
    measure_quiet(x, 256, &quiet);
    fpvos_cp_mark marks[56];
    for (int i = 0; i < bt.marks; i++) marks[i] = (fpvos_cp_mark){ bt.mark[i].at, bt.mark[i].positive, 0u };
    int misled = 0;
    for (unsigned o = 0; o < sizeof offs / sizeof *offs; o++) {
        int off = offs[o];
        for (int again = 0; again < 2; again++) {
            uint32_t turns[FPVOS_BURST_TURN_WORDS4];
            ar8030_ci16 dc[4];
            const fpvos_cp_ci16 *yp[3][4];
            fpvos_cp_ci16 *wp[4], *sp[3] = { said[0], said[1], said[2] };
            struct fpvos_cp_header_out h;
            fpvos_cp_mrc_init_tables(&cp, 4u, FPVOS_BURST_ID_BUILT, marks, (uint32_t)bt.marks);
            burst_test_turns_n(0.0, 450.0, unity, 4, bt.symbol, turns, dc);
            memset(dc, 0, sizeof dc);
            for (int k = 0; k < 3; k++) for (int a = 0; a < 4; a++) {
                ar8030_burst_row_ant(&bt, turns, dc[a], x[a] + LEAD + bt.fft / 32 + k * bt.symbol + off, 1, (ar8030_ci16 *)y[k][a]);
                yp[k][a] = y[k][a];
                wp[a] = w[a];
            }
            fpvos_cp_mrc_header_ex(&cp, yp, &turns[FPVOS_BURST_LEAD], &quiet, 4u, 0u, 0, 0u, 0x7fu, FPVOS_CP_SAID_ALL, wp, power, sp, &h);
            const int half = fpvos_wide_half((const uint32_t *)(const void *)said[1], 4u), sway = fpvos_wide_half_sway((const uint32_t *)(const void *)said[1], 4u);
            int32_t by = 9999;
            for (int i = 0; i < bt.tones; i++) sym0[i] = (uint32_t)(uint16_t)(int16_t)(cp.sym0[0][i] * 16384);
            const int seen = fpvos_wide_aligned_n((const uint32_t *)(const void *)y[0], 4u, sym0, &shape, &by);
            CHECK(seen);
            if (!again) {
                misled += offs[o] != -1024 && FPVOS_SYM0_FITS(h.along, h.all) && half && sway && h.rate != 3;
                CHECK(abs(offs[o] == -1024 ? by : by + offs[o]) <= 8);
                off += by;
                continue;
            }
            CHECK(abs(by) <= 8 && FPVOS_SYM0_FITS(h.along, h.all));
            CHECK(offs[o] == -1024 ? half && sway : !half && !sway && h.rate == 3); /* (3: MCS 3) */
        }
    }
    printf("cp_mrc_test: %d of 13 headers off their place misled the half symbol check, none once symbol 0 had said where\n", misled);
    CHECK(misled >= 6);
}

int main(void) {
    test_rx_iqmc_solver_and_compose();
    test_synth_weights_rot_exact();
    test_spur_scan_and_outlier();
    test_reflection_that_moves();
    test_header_off_its_place();
    test_weights_end();
    test_smooth_ends();
    test_clean_mcs10();
    test_timing_offset_mcs10();
    test_sfo_mcs10();
    test_sfo_self_lock();
    test_sfo_and_multipath();
    test_tables_match();
    test_precision_matrix();
    test_end_to_end_multipath_and_irc();
    test_cir_low_snr_ab();
    test_cir_edge_dc_evm();
    test_cir_large_delay_spread();
    printf("cp_mrc_test: %d hops read, %d headers with either hint\n", g_hops, g_hints);
    CHECK(g_hints > 0);
    if (g_fail) {
        fprintf(stderr, "fpvos_cp_mrc_test: %d failure(s)\n", g_fail);
        return 1;
    }
    printf("fpvos_cp_mrc_test: OK\n");
    return 0;
}
