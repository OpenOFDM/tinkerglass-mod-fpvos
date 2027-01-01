/*
 * fpvos_kept.h — the power that goes with a symbol that was combined earlier than it is read.
 *
 * At 20 MHz the DSP combines the second half's symbols as they come and keeps them (FPVOS_BURST_KEEP), and reads them once the first half is
 * corrected (FPVOS_BURST_KEPT). Meanwhile the CP goes on following the pilots: these twelve symbols have been combined with several sets of
 * weights, and each set has a power for every tone, which says where the borders of 16-QAM and 64-QAM are and what a tone is worth. They were all
 * read with the power of the last one. In flights with an N3 up to 2027-01-01 the second halves failed 5 to 17 times as often as the first ones,
 * which are read at once; with this, 1.1 times (docs/status.md).
 *
 * So the CP leaves every set's power in a row of its own, and a job reads only symbols of one set, with its row. The rows are where the
 * first half's symbols are kept at 40 MHz, where all are (so not there).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_KEPT_H
#define FPVOS_KEPT_H

#include <stdint.h>

#define FPVOS_KEPT_FROM     15u     /* the second half's first symbol, and how many it has */
#define FPVOS_KEPT_SYMS     12u
#define FPVOS_KEPT_ROWS     12u     /* sets until one is written over: the rows before symbol 15's */
#define FPVOS_KEPT_STEP     8192u   /* from row to row */

typedef struct {
    uint32_t gen[FPVOS_KEPT_SYMS];  /* which set each of them was combined with */
} fpvos_kept;

static inline uint32_t fpvos_kept_row(uint32_t base, uint32_t gen) { return base + gen % FPVOS_KEPT_ROWS * FPVOS_KEPT_STEP; }

/* Symbols k to k + n - 1 are combined with set `gen` */
static inline void fpvos_kept_with(fpvos_kept *s, uint32_t k, uint32_t n, uint32_t gen) {
    for (uint32_t i = k; i < k + n; i++)
        if (i >= FPVOS_KEPT_FROM && i < FPVOS_KEPT_FROM + FPVOS_KEPT_SYMS) s->gen[i - FPVOS_KEPT_FROM] = gen;
}

/* How many from symbol k on, `most` at most, were combined with the same set, `*gen`; 0: k is not one of them */
static inline uint32_t fpvos_kept_same(const fpvos_kept *s, uint32_t k, uint32_t most, uint32_t *gen) {
    if (k < FPVOS_KEPT_FROM || k >= FPVOS_KEPT_FROM + FPVOS_KEPT_SYMS) return 0u;
    uint32_t n = 0u;
    *gen = s->gen[k - FPVOS_KEPT_FROM];
    while (n < most && k + n < FPVOS_KEPT_FROM + FPVOS_KEPT_SYMS && s->gen[k + n - FPVOS_KEPT_FROM] == *gen) n++;
    return n;
}

/* Is set `gen`'s row written (`done`: the last one that is), and not written over since, nor about to be? */
static inline int fpvos_kept_there(uint32_t done, uint32_t gen) { return done - gen < FPVOS_KEPT_ROWS - 1u; }

#endif /* FPVOS_KEPT_H */
