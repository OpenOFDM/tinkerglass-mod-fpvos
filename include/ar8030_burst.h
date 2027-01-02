/*
 * ar8030_burst.h — our burst DSP image's work in C (dsp/ceva/build_fpvos_burst.py), and the tables it needs. From the
 * transformed symbols on it is the same to the bit.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_AR8030_BURST_H
#define FPVOS_AR8030_BURST_H

#include "ar8030_dsp_rx.h"
#include "fpvos_bend.h"
#include "fpvos_burst.h"

#ifdef __cplusplus
extern "C" {
#endif

enum { AR8030_BURST_TONES = 4 * FPVOS_BURST_TONES, AR8030_BURST_PILOTS = 4 * FPVOS_BURST_PILOTS, AR8030_BURST_WORDS = 2 * FPVOS_BURST_PAIRS, AR8030_BURST_MARKS = 56 };

/* What the DSP has in its memory for a width */
typedef struct {
    int      m, tones, fft, symbol;                                     /* 432 m; samples, at 11.2 MS/s for m = 1, else 22.4 or 44.8 */
    int      link;                                                      /* the link's own m. 10 MHz (2) has the program of 20 and 40, m = 4: its tones are the
                                                                         * middle half of a row, FPVOS_BURST_ON(2) on, the others are 0 and so are their pilots' signs */
    uint16_t pilots[24][AR8030_BURST_PILOTS];                           /* places in a row */
    int8_t   signs[24][AR8030_BURST_PILOTS];
    uint8_t  turned[24][AR8030_BURST_TONES];                            /* 1: Q is turned over; I half that is too, but not in even symbols */
    int8_t   sym0[2][AR8030_BURST_TONES];
    int      marks;
    struct { uint16_t at; uint8_t positive; } mark[AR8030_BURST_MARKS]; /* place, from symbol 1's first on; at rate r + 1 (bit r) */
    uint8_t  rates;                                                     /* those known at this width: bit r is rate r + 1 */
    uint32_t cells[FPVOS_BURST_CELLS_ALL], thin[FPVOS_BURST_THIN_ALL];  /* MCS 6, 8, 10; the others */
} ar8030_burst_tables;
int  ar8030_burst_tables_make(ar8030_burst_tables *t, int link); /* 1, 2 or 4. 0, or -1. sym0[0] is FPVOS_BURST_ID_BUILT's */
/* Which soft value is bit i of a pair's earlier word (the later one's is six symbols on): plane * 12 * tones + symbol * tones + tone. `half`: at
 * MCS -1 0 or 1, for either of the two that are added */
int  ar8030_burst_cell(const ar8030_burst_tables *t, int rate, int pair, int half, int i);
/* Symbol 0 of the air unit `id` as the image holds it (its first row, the link's own tones only). Returns how many words. */
int  ar8030_burst_sym0_row(int m, uint8_t id, uint32_t row[AR8030_BURST_TONES]);

typedef struct {
    ar8030_ci16 head[3][AR8030_BURST_TONES], said[3][AR8030_BURST_TONES], h[AR8030_BURST_TONES];
    int16_t     power[AR8030_BURST_TONES];
    int16_t     soft[6][FPVOS_BURST_HALF][AR8030_BURST_TONES]; /* I, Q; how far their sizes are over the border; how far those are from the next one (MCS 10) */
    int32_t     num[FPVOS_BURST_NUM_WORDS]; /* FPVOS_BURST_* */
    int         signs;                      /* symbol 0 as it was last */
    int         follow;                     /* set by the caller: `h` and `power` follow the pilots from symbol to symbol */
    int         near;                       /* set by the caller: FPVOS_BEND_NEAR, ar8030_burst_still() at MCS 6, 8 and 10 */
    uint16_t    spur[2];                    /* set by the caller: sparse complex AM+PM lags (0=off, 13..431) */
    uint32_t    was;                        /* the size of the last data symbol's pilots */
    int16_t     told[AR8030_BURST_TONES];   /* ar8030_burst_symbol_eq(), 20 and 40 MHz: `power` as the header had it, */
    ar8030_ci16 rest[AR8030_BURST_TONES / 16 + 1]; /* and what the channel has become since, at every 16th tone, 8192 = as it was */
} ar8030_burst_state;

/* A symbol's window (fft samples, two antennas') to a row. `dc`: the antennas' own, shifted up like the samples, from where there is no
 * signal: the window's mean has a good part of the tones beside it. The DSP's transform rounds otherwise, by a unit or two. */
void ar8030_burst_row(const ar8030_burst_tables *t, const uint32_t turns[FPVOS_BURST_TURN_WORDS], const ar8030_ci16 dc[2], const ar8030_ci16 (*x)[2], ar8030_ci16 *row);
/* The same of `ants` antennas (up to FPVOS_BURST_ANTS_MOST; more than two: `turns` has FPVOS_BURST_TURN_WORDS4 words): antenna a's sample k is
 * x[a][k * stride]. With four each has a ring of its own, stride 1. */
void ar8030_burst_row_n(const ar8030_burst_tables *t, const uint32_t *turns, const ar8030_ci16 *dc, const ar8030_ci16 *const *x, int ants, int stride, ar8030_ci16 *row);
/* fpvos_bend.h, as the DSP does it, on the antennas' sum of symbol k: first the sums, which go to `bend`, then the correction */
void ar8030_burst_bend(ar8030_ci16 v[2048], int k, uint32_t bend[FPVOS_BEND_WORDS]);
/* ar8030_burst_row_n() with that before the transform, if there is a `bend` and the transform is that long */
void ar8030_burst_row_bent(const ar8030_burst_tables *t, const uint32_t *turns, const ar8030_ci16 *dc, const ar8030_ci16 *const *x, int ants, int stride, int k,
                           uint32_t *bend, ar8030_ci16 *row);
/* fpvos_bend.h: the phase's movement within a data symbol taken out of its `n` tones, by 16-QAM's points, or 64-QAM's (`six`): the parts of the tones up to 2 * `near`
 * (at most 8) away. `x` is scaled like the soft values, f * power / 2^15 is the border between the points. */
void ar8030_burst_still(int n, int near, int six, const int16_t *power, int32_t f, ar8030_ci16 *x);
/* Like ar8030_burst_still(), plus up to two sparse complex (AM+PM) TX spur lags d0, d1 in [13..431] (0 = off). */
void ar8030_burst_still_spur(int n, int near, int six, const int16_t *power, int32_t f, uint32_t d0, uint32_t d1, ar8030_ci16 *x);
/* Symbol k's row (it is changed). After 14 and 26 a half burst's soft values are complete. */
void ar8030_burst_symbol(const ar8030_burst_tables *t, ar8030_burst_state *st, const uint32_t turns[FPVOS_BURST_TURN_WORDS], int k, ar8030_ci16 *row);
/* Transform a single antenna's window (fft samples, unity weight) with DC removal + carrier derotation into tone bins. */
void ar8030_burst_row_ant(const ar8030_burst_tables *t, const uint32_t *turns, ar8030_ci16 dc, const ar8030_ci16 *x, int stride, ar8030_ci16 *row);
/* Process data symbol k >= 3 whose row `x` is ALREADY per-subcarrier MRC/IRC combined (`Z[k] = sum_a Y_a * conj(W_a)`),
 * with `st->power[]` and `st->num[RATE/LESS/SHIFT/DUE]` populated by CP (`fpvos_cp_mrc_header()`). At 20 and 40 MHz the row and `power` follow the
 * pilots from symbol to symbol: the weights are the header's for the whole burst. */
void ar8030_burst_symbol_eq(const ar8030_burst_tables *t, ar8030_burst_state *st, int k, ar8030_ci16 *x);
/* The first part of that, 20 and 40 MHz: data symbol d's row turned back by what has become of the channel since the header, and `power` with it */
void ar8030_burst_rest(const ar8030_burst_tables *t, ar8030_burst_state *st, int d, ar8030_ci16 *row);
/* A pair's soft bits, as the decoder begins: [word][bit], > 0: a 0 */
void ar8030_burst_llr(const ar8030_burst_tables *t, const ar8030_burst_state *st, int pair, int16_t llr[2][AR8030_LDPC_N]);
/* One pair corrected, with so many passes at most: its word at FPVOS_BURST_H_FAILS, and its FPVOS_BURST_VECS() * 64 bytes. Returns the passes it took. */
int  ar8030_burst_pair(const ar8030_burst_tables *t, const ar8030_burst_state *st, int pair, int passes, uint32_t *fails, uint8_t *packed);
/* Same as ar8030_burst_pair(), with optional HARQ Chase soft-combining (cached_in: 2x2304 int16 LLRs, shift: 0=1:1, 1=(cached>>1)+fresh, 2=cached+(fresh>>1))
 * and optional LLR caching on failure (save_out: 2x2304 int16 LLRs written iff *fails != 0). */
int  ar8030_burst_pair_harq(const ar8030_burst_tables *t, const ar8030_burst_state *st, int pair, int passes,
                            const int16_t cached_in[2][AR8030_LDPC_N], uint32_t harq_shift,
                            int16_t save_out[2][AR8030_LDPC_N], uint32_t *fails, uint8_t *packed);
/* Half a burst corrected, with so many passes at most: FPVOS_BURST_HEAD_WORDS words, then the bits. Returns the words left wrong. */
int  ar8030_burst_decode(const ar8030_burst_tables *t, const ar8030_burst_state *st, int half, int passes, uint32_t *head, uint8_t *packed);

#ifdef __cplusplus
}
#endif
#endif
