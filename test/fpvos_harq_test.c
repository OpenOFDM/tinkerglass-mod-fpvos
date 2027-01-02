/*
 * fpvos_harq_test.c — Host unit tests for include/fpvos_harq.h + real ar8030_ldpc.c Chase gain.
 *
 * Build & run:
 *   zig cc -std=c11 -Wall -Wextra -Werror -O2 -Iinclude service/ar8030_ldpc.c test/fpvos_harq_test.c -lm -o fpvos_harq_test
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ar8030_phy.h"
#include "fpvos_harq.h"

#define CHECK(expr) do { \
    if (!(expr)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #expr); \
        exit(1); \
    } \
} while (0)

/* Deterministic PRNG (xorshift64*) for reproducible tests */
static uint64_t g_rng = 0x123456789abcdef0ULL;
static uint32_t rng_u32(void) {
    uint64_t x = g_rng;
    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    g_rng = x;
    return (uint32_t)((x * 2685821657736338717ULL) >> 32);
}

static double rng_gauss(void) {
    double u1 = ((double)(rng_u32() + 1u)) / 4294967297.0;
    double u2 = ((double)(rng_u32())) / 4294967296.0;
    return sqrt(-2.0 * log(u1)) * cos(6.283185307179586 * u2);
}

static int16_t clamp_cap(int32_t v) {
    if (v > 4000) return 4000;
    if (v < -4000) return -4000;
    return (int16_t)v;
}

static void test_tlm_and_shift(void) {
    CHECK(sizeof(struct fpvos_harq_tlm) == 64u);
    CHECK(FPVOS_HARQ_TLM_MAGIC == 0x51524148u);
    CHECK(FPVOS_HARQ_SLOTS == 3u);
    CHECK(FPVOS_HARQ_MAX_PAIRS == 16u);
    CHECK(FPVOS_HARQ_SLOT_BYTES == 155648u);
    CHECK(0x7300c000u + FPVOS_HARQ_SLOTS * FPVOS_HARQ_SLOT_BYTES <= 0x73080000u);

    CHECK(fpvos_harq_shift(100, 100) == FPVOS_HARQ_SHIFT_EQUAL);
    CHECK(fpvos_harq_shift(130, 100) == FPVOS_HARQ_SHIFT_EQUAL);
    CHECK(fpvos_harq_shift(70, 100) == FPVOS_HARQ_SHIFT_EQUAL);
    CHECK(fpvos_harq_shift(131, 100) == FPVOS_HARQ_SHIFT_OLD);
    CHECK(fpvos_harq_shift(160, 100) == FPVOS_HARQ_SHIFT_OLD);
    CHECK(fpvos_harq_shift(69, 100) == FPVOS_HARQ_SHIFT_NEW);
    CHECK(fpvos_harq_shift(40, 100) == FPVOS_HARQ_SHIFT_NEW);
    CHECK(fpvos_harq_shift(161, 100) == FPVOS_HARQ_SHIFT_SKIP);
    CHECK(fpvos_harq_shift(39, 100) == FPVOS_HARQ_SHIFT_SKIP);
    printf("[ok] tlm layout & SNR shift table\n");
}

static void test_eviction_and_no_alias(void) {
    struct fpvos_harq_state h;
    fpvos_harq_init(&h, 0x7300c000u);
    CHECK(h.tlm.magic == FPVOS_HARQ_TLM_MAGIC);

    /* Fill 4 failed half-bursts -> slot 0 evicted on 4th */
    for (int i = 0; i < 4; i++) {
        uint32_t blk0 = fpvos_harq_begin_burst(&h, (uint32_t)(1000 + i * 100));
        fpvos_harq_begin_half(&h, blk0, 1u, 4u, 16u, 120);
        int saved = fpvos_harq_finish_half(&h, blk0, 1u, 4u, 16u, 0x0001u, 0xfffeu, 120, 1, (uint8_t)(10 + i));
        CHECK(saved == 1);
    }
    CHECK(h.tlm.saved == 4u);
    /* Slot with seq=10 must have been evicted, seq=11..13 remain */
    uint32_t cur = h.blk_seq;
    CHECK(!fpvos_harq_match_seq(&h, cur, 10u, 1u, 4u, 16u, 120));
    /* Test tight spacing using H0 and H1 of consecutive bursts */
    fpvos_harq_reset(&h, 0x7300c000u);
    CHECK(h.tlm.resets == 1u);
    uint32_t b0 = fpvos_harq_begin_burst(&h, 100u);
    uint32_t b1 = fpvos_harq_begin_burst(&h, 200u);
    uint32_t seq_blks[4] = { b0, b0 + 1u, b1, b1 + 1u };
    for (int i = 0; i < 4; i++) {
        fpvos_harq_begin_half(&h, seq_blks[i], 1u, 4u, 16u, 100);
        CHECK(fpvos_harq_finish_half(&h, seq_blks[i], 1u, 4u, 16u, 0x0002u, 0xfffdu, 100, 1, (uint8_t)(20 + i)) == 1);
    }
    CHECK(fpvos_harq_match_seq(&h, b1 + 2u, 20u, 1u, 4u, 16u, 100) == 0); /* evicted */
    CHECK(fpvos_harq_match_seq(&h, b1 + 2u, 21u, 1u, 4u, 16u, 100) == 1); /* age 3 <= 5, still cached */
    CHECK(h.active_save_slot != h.cur.slot_idx); /* never overwrites active load slot! */
    printf("[ok] 3-slot eviction & save/load slot non-aliasing\n");
}

static void test_spoil_plus3_both_halves(void) {
    struct fpvos_harq_state h;
    fpvos_harq_init(&h, 0x7300c000u);

    /* Burst B-1 */
    uint32_t bm1 = fpvos_harq_begin_burst(&h, 1000u);
    fpvos_harq_begin_half(&h, bm1, 2u, 4u, 16u, 150);
    fpvos_harq_finish_half(&h, bm1, 2u, 4u, 16u, 0u, 0xffffu, 150, 1, 50u); /* H0(B-1) OK */
    fpvos_harq_begin_half(&h, bm1 + 1u, 2u, 4u, 16u, 150);
    /* H1(B-1) fails pair 0 and pair 5 (blind: !has_seq), other 14 pairs pass! */
    uint32_t fails_h1 = (1u << 0) | (1u << 5);
    fpvos_harq_finish_half(&h, bm1 + 1u, 2u, 4u, 16u, fails_h1, 0xffffu & ~fails_h1, 150, 0, 0u);

    /* Burst B: H0(B) fails pair 0, 3, 7 (blind), H1(B) passes */
    uint32_t b0 = fpvos_harq_begin_burst(&h, 2000u);
    fpvos_harq_begin_half(&h, b0, 2u, 4u, 16u, 150);
    uint32_t fails_h0 = (1u << 0) | (1u << 3) | (1u << 7);
    fpvos_harq_finish_half(&h, b0, 2u, 4u, 16u, fails_h0, 0xffffu & ~fails_h0, 150, 0, 0u);
    CHECK(fpvos_harq_note_spoil(&h, 2000u) == 1); /* spoil reply R(B) */
    fpvos_harq_begin_half(&h, b0 + 1u, 2u, 4u, 16u, 150);
    fpvos_harq_finish_half(&h, b0 + 1u, 2u, 4u, 16u, 0u, 0xffffu, 150, 1, 52u);

    /* Burst B+1: H0(B+1) must deterministically match H1(B-1) (+3 blocks, blind!) */
    uint32_t bp1 = fpvos_harq_begin_burst(&h, 3000u);
    const struct fpvos_harq_plan *p0 = fpvos_harq_begin_half(&h, bp1, 2u, 4u, 16u, 160);
    CHECK(p0->match_kind == FPVOS_HARQ_MATCH_SPOIL);
    CHECK(p0->blind == 1u);
    CHECK(p0->chase_mask == fails_h1);
    CHECK(p0->skip_mask == (0xffffu & ~fails_h1));
    CHECK(p0->shift == FPVOS_HARQ_SHIFT_EQUAL);
    CHECK(p0->load_addr == 0x7300c000u);
    CHECK(h.active_save_slot != p0->slot_idx);
    fpvos_harq_finish_half(&h, bp1, 2u, 4u, 16u, 0u, 0xffffu, 160, 1, 51u);

    /* H1(B+1) must deterministically match H0(B) (+3 blocks, blind!) */
    const struct fpvos_harq_plan *p1 = fpvos_harq_begin_half(&h, bp1 + 1u, 2u, 4u, 16u, 195);
    CHECK(p1->match_kind == FPVOS_HARQ_MATCH_SPOIL);
    CHECK(p1->blind == 1u);
    CHECK(p1->chase_mask == fails_h0);
    CHECK(p1->skip_mask == (0xffffu & ~fails_h0));
    CHECK(p1->shift == FPVOS_HARQ_SHIFT_OLD); /* +45 -> shift cached >> 1 */
    CHECK(p1->load_addr == 0x7300c000u + FPVOS_HARQ_SLOT_BYTES);
    fpvos_harq_finish_half(&h, bp1 + 1u, 2u, 4u, 16u, 0u, 0xffffu, 195, 1, 53u);

    CHECK(h.tlm.matched_spoil == 2u);
    CHECK(h.tlm.chase_ok == 2u);
    CHECK(h.tlm.blind_ok == 2u);
    CHECK(h.tlm.chase_fail == 0u);
    printf("[ok] deterministic +3 block spoilt-reply match (H0 & H1, blind_ok=2)\n");
}

static void test_3slot_pinned_expect_and_mcs10_bypass(void) {
    struct fpvos_harq_state h;
    fpvos_harq_init(&h, 0x7300c000u);

    /* Worst-case consecutive failures: H1(B-1)->slot0, H0(B)->slot1, H1(B)->slot2 */
    uint32_t bm1 = fpvos_harq_begin_burst(&h, 1000u);
    fpvos_harq_begin_half(&h, bm1, 2u, 4u, 16u, 150);
    fpvos_harq_finish_half(&h, bm1, 2u, 4u, 16u, 0u, 0xffffu, 150, 1, 10u);
    fpvos_harq_begin_half(&h, bm1 + 1u, 2u, 4u, 16u, 150);
    fpvos_harq_finish_half(&h, bm1 + 1u, 2u, 4u, 16u, 0x0001u, 0xfffeu, 150, 0, 0u); /* slot 0 */

    uint32_t b0 = fpvos_harq_begin_burst(&h, 2000u);
    fpvos_harq_begin_half(&h, b0, 2u, 4u, 16u, 150);
    fpvos_harq_finish_half(&h, b0, 2u, 4u, 16u, 0x0002u, 0xfffdu, 150, 0, 0u); /* slot 1 */
    CHECK(fpvos_harq_note_spoil(&h, 2000u) == 1);
    fpvos_harq_begin_half(&h, b0 + 1u, 2u, 4u, 16u, 150);
    fpvos_harq_finish_half(&h, b0 + 1u, 2u, 4u, 16u, 0x0004u, 0xfffbu, 150, 0, 0u); /* slot 2 */

    /* H0(B+1) matches slot 0; active_save_slot MUST skip slot 1 (pinned by expect[1]) -> slot 2! */
    uint32_t bp1 = fpvos_harq_begin_burst(&h, 3000u);
    const struct fpvos_harq_plan *p0 = fpvos_harq_begin_half(&h, bp1, 2u, 4u, 16u, 150);
    CHECK(p0->match_kind == FPVOS_HARQ_MATCH_SPOIL);
    CHECK(p0->slot_idx == 0u);
    CHECK(h.active_save_slot == 2u);
    fpvos_harq_finish_half(&h, bp1, 2u, 4u, 16u, 0x0008u, 0xfff7u, 150, 0, 0u); /* overwrites slot 2 */

    /* H1(B+1) STILL matches H0(B) in slot 1 cleanly! */
    const struct fpvos_harq_plan *p1 = fpvos_harq_begin_half(&h, bp1 + 1u, 2u, 4u, 16u, 150);
    CHECK(p1->match_kind == FPVOS_HARQ_MATCH_SPOIL);
    CHECK(p1->slot_idx == 1u);
    CHECK(p1->chase_mask == 0x0002u);
    fpvos_harq_finish_half(&h, bp1 + 1u, 2u, 4u, 16u, 0u, 0xffffu, 150, 1, 13u);

    /* MCS 10 (pairs == 24 > FPVOS_HARQ_MAX_PAIRS) gracefully bypasses without corrupting slots */
    uint32_t bm = fpvos_harq_begin_burst(&h, 4000u);
    const struct fpvos_harq_plan *pm = fpvos_harq_begin_half(&h, bm, 7u, 4u, 24u, 150);
    CHECK(pm->match_kind == FPVOS_HARQ_MATCH_NONE);
    CHECK(pm->load_addr == 0u && pm->chase_mask == 0u && pm->skip_mask == 0u);
    CHECK(fpvos_harq_match_seq(&h, bm, 13u, 7u, 4u, 24u, 150) == 0);
    CHECK(fpvos_harq_finish_half(&h, bm, 7u, 4u, 24u, 0x0001u, 0xfffffeu, 150, 1, 14u) == 0);
    printf("[ok] 3-slot pinned expect protection & MCS 10 (24-pair) bypass\n");
}

static void test_seq_match_and_gates(void) {
    struct fpvos_harq_state h;
    fpvos_harq_init(&h, 0x7300c000u);

    uint32_t b0 = fpvos_harq_begin_burst(&h, 100u);
    fpvos_harq_begin_half(&h, b0, 2u, 4u, 16u, 140); /* MCS 8 (rate=2), 20 MHz (m=4) */
    uint32_t fails = (1u << 2) | (1u << 11);
    fpvos_harq_finish_half(&h, b0, 2u, 4u, 16u, fails, 0xffffu & ~fails, 140, 1, 77u);

    /* Reject rate mismatch */
    CHECK(!fpvos_harq_match_seq(&h, b0 + 3u, 77u, 1u, 4u, 16u, 140));
    /* Reject width mismatch */
    CHECK(!fpvos_harq_match_seq(&h, b0 + 3u, 77u, 2u, 2u, 8u, 140));
    /* Reject age > 5 */
    CHECK(!fpvos_harq_match_seq(&h, b0 + 6u, 77u, 2u, 4u, 16u, 140));
    /* Accept age == 5 with weaker fresh SNR -> shift fresh >> 1 */
    CHECK(fpvos_harq_match_seq(&h, b0 + 5u, 77u, 2u, 4u, 16u, 100));
    CHECK(h.cur.match_kind == FPVOS_HARQ_MATCH_SEQ);
    CHECK(h.cur.chase_mask == fails);
    CHECK(h.cur.skip_mask == ((0xffffu & ~fails) & ~1u)); /* pair 0 NOT skipped on seq match */
    CHECK(h.cur.shift == FPVOS_HARQ_SHIFT_NEW); /* -40 -> shift fresh >> 1 */
    fpvos_harq_finish_half(&h, b0 + 5u, 2u, 4u, 16u, 1u << 11, 0xffffu & ~(1u << 11), 100, 1, 77u);
    CHECK(h.tlm.chase_fail == 1u);

    /* Wrap-safe age check across uint32_t 0xFFFFFFFF */
    fpvos_harq_reset(&h, 0x7300c000u);
    h.blk_seq = 0xfffffffdu;
    uint32_t bw = fpvos_harq_begin_burst(&h, 500u); /* blk0 = 0xfffffffd */
    fpvos_harq_begin_half(&h, bw, 1u, 4u, 16u, 100);
    fpvos_harq_finish_half(&h, bw, 1u, 4u, 16u, 0x0004u, 0xfffbu, 100, 1, 99u);
    CHECK(fpvos_harq_match_seq(&h, bw + 4u, 99u, 1u, 4u, 16u, 100) == 1); /* wraps cleanly to 1 */

    /* > 6 dB SNR gap skips combining weaker copy, still allows hard-skip */
    CHECK(h.tlm.matched_seq == 2u);
    fpvos_harq_finish_half(&h, bw + 4u, 1u, 4u, 16u, 0u, 0xffffu, 100, 1, 99u);
    CHECK(fpvos_harq_match_seq(&h, bw + 5u, 99u, 1u, 4u, 16u, 180) == 1); /* +80 > +60 */
    CHECK(h.cur.load_addr == 0u && h.cur.chase_mask == 0u);
    CHECK(h.cur.skip_mask == (0xfffbu & ~1u));
    printf("[ok] seq match, MCS/width/age gates, uint32 wrap, >6dB skip\n");
}

static double measure_threshold_db(ar8030_ldpc_rate rate, int chase_copies, int trials) {
    uint8_t dec[AR8030_LDPC_N];
    int16_t llr[AR8030_LDPC_N];

    /* Sweep Es/N0 to find ~50% FER crossing */
    double lo = -6.0, hi = 6.0;
    for (int step = 0; step < 12; step++) {
        double esn0_db = 0.5 * (lo + hi);
        double sigma = sqrt(0.5 / pow(10.0, esn0_db / 10.0));
        double scale = 64.0; /* BPSK LLR scaling matching DSP Pairs.raw magnitude */
        int fails = 0;
        for (int t = 0; t < trials; t++) {
            /* All-zero codeword (linear code, symmetric BPSK AWGN channel) */
            for (int i = 0; i < AR8030_LDPC_N; i++) {
                double sum = 0.0;
                for (int c = 0; c < chase_copies; c++) {
                    double y = 1.0 + sigma * rng_gauss();
                    sum += y * scale;
                }
                llr[i] = clamp_cap((int32_t)lrint(sum));
            }
            int syn = ar8030_ldpc_decode_word_at(rate, llr, NULL, 12, dec, NULL);
            if (syn != 0) fails++;
        }
        if ((double)fails / (double)trials > 0.5) lo = esn0_db;
        else hi = esn0_db;
    }
    return 0.5 * (lo + hi);
}

static void test_ldpc_chase_gain(void) {
    struct { ar8030_ldpc_rate rate; const char *name; } rates[] = {
        { AR8030_LDPC_R12, "r1/2" },
        { AR8030_LDPC_R23, "r2/3" },
        { AR8030_LDPC_R34, "r3/4" },
    };
    for (int i = 0; i < 3; i++) {
        double t1 = measure_threshold_db(rates[i].rate, 1, 100);
        double t2 = measure_threshold_db(rates[i].rate, 2, 100);
        double gain = t1 - t2;
        printf("[ok] LDPC %s 50%%-FER: 1-copy=%.2f dB, 2-copy Chase=%.2f dB, gain=+%.2f dB\n",
               rates[i].name, t1, t2, gain);
        CHECK(gain >= 2.7 && gain <= 3.3);
    }
}

int main(void) {
    test_tlm_and_shift();
    test_eviction_and_no_alias();
    test_spoil_plus3_both_halves();
    test_3slot_pinned_expect_and_mcs10_bypass();
    test_seq_match_and_gates();
    test_ldpc_chase_gain();
    printf("ALL fpvos_harq_test CHECKS PASSED!\n");
    return 0;
}
