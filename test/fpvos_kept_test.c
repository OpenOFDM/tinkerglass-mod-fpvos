/*
 * fpvos_kept_test.c — a kept symbol is read with the power of the weights it was combined with, whatever the two processors' times.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#undef NDEBUG
#include <assert.h>
#include <stdio.h>

#include "fpvos_kept.h"

static uint32_t g_rng = 2463534242u;
static uint32_t upto(uint32_t n) { g_rng ^= g_rng << 13, g_rng ^= g_rng >> 17, g_rng ^= g_rng << 5; return g_rng % n; }

/* Bursts as the bridge takes them: a new set of weights now and then, its power's row a moment later, one or two symbols a job; then they are read.
 * Returns how many were read with another set's power; `old`: as it was, all with the last one's */
static uint32_t bursts(uint32_t count, uint32_t every, int old, uint32_t *jobs, uint32_t *fell_back) {
    static uint32_t row[FPVOS_KEPT_ROWS];   /* which set's power is in it */
    fpvos_kept s = { { 0u } };
    uint32_t gen = 0u, done = 0u, wrong = 0u, with[FPVOS_KEPT_SYMS];
    *jobs = *fell_back = 0u;
    for (uint32_t b = 0u; b < count; b++) {
        uint32_t since = 0u;                /* symbols since the last set: one takes the CP more than two */
        gen++;                              /* the header's */
        for (uint32_t k = 3u; k < 27u;) {
            const uint32_t end = k < 15u ? 15u : 27u, n = end - k > 1u ? 1u + upto(2u) : 1u;
            if (done != gen) row[(fpvos_kept_row(0u, gen)) / FPVOS_KEPT_STEP] = gen, done = gen; /* the row before it is there: a job takes longer */
            if (k >= 15u) {
                for (uint32_t i = k; i < k + n; i++) with[i - 15u] = gen;
                fpvos_kept_with(&s, k, n, gen);
            }
            k += n, since += n;
            if (k < 27u && since >= 2u && !upto(every)) gen++, since = 0u;
        }
        const int late = !upto(8u);         /* the last update of all comes while they are read, its row perhaps only then */
        if (late) gen++;
        for (uint32_t k = 15u; k < 27u;) {
            uint32_t n = 27u - k < 4u ? 27u - k : 4u, of = gen, g = 0u;
            const uint32_t same = fpvos_kept_same(&s, k, n, &g);
            assert(same >= 1u && same <= n && g == with[k - 15u]);
            if (!old && same && fpvos_kept_there(done, g)) n = same, of = row[fpvos_kept_row(0u, g) / FPVOS_KEPT_STEP];
            else ++*fell_back;
            for (uint32_t i = k; i < k + n; i++) wrong += of != with[i - 15u];
            k += n, ++*jobs;
            if (late && done != gen && !upto(2u)) row[fpvos_kept_row(0u, gen) / FPVOS_KEPT_STEP] = gen, done = gen;
        }
    }
    return wrong;
}

int main(void) {
    uint32_t jobs, back;
    for (uint32_t every = 1u; every <= 4u; every++) { /* an update as soon as there can be one, to one in four of these times */
        assert(bursts(20000u, every, 0, &jobs, &back) == 0u && back == 0u && jobs <= 20000u * 12u);
        assert(bursts(20000u, every, 1, &jobs, &back) > 20000u); /* as it was: one and more a burst */
    }
    /* the rows lie where symbols 3 to 14 would be kept, and never on symbol 15's */
    for (uint32_t g = 0u; g < 100u; g++) assert(fpvos_kept_row(0u, g) % FPVOS_KEPT_STEP == 0u && fpvos_kept_row(0u, g) + FPVOS_KEPT_STEP <= (FPVOS_KEPT_FROM - 3u) * FPVOS_KEPT_STEP);
    /* no row yet, or one that has been written over: as it was */
    assert(!fpvos_kept_there(0u, 1u) && !fpvos_kept_there(6u, 7u) && fpvos_kept_there(7u, 7u) && fpvos_kept_there(17u, 7u) && !fpvos_kept_there(18u, 7u));
    assert(fpvos_kept_there(3u, 0xfffffffeu) && !fpvos_kept_there(0xfffffffeu, 3u));
    fpvos_kept s;
    uint32_t g;
    fpvos_kept_with(&s, 13u, 20u, 5u); /* only the second half's */
    assert(fpvos_kept_same(&s, 15u, 4u, &g) == 4u && g == 5u && fpvos_kept_same(&s, 25u, 4u, &g) == 2u && !fpvos_kept_same(&s, 14u, 4u, &g) && !fpvos_kept_same(&s, 27u, 4u, &g));
    printf("fpvos_kept_test: ok\n");
    return 0;
}
