/* When AUTO LEAVE leaves its channel, and for which: against what flights looked like, and against jammers.
 *   cc -std=c11 -Wall -Wextra -Werror -Iinclude -Igen test/fpvos_jam_test.c -o /tmp/fpvos_jam_test
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#undef NDEBUG
#include <assert.h>

#include "fpvos_jam.h"

/* A second of bursts: dB over the noise, steps the gain is down on `ants` of the antennas, halves lost in a hundred */
static fpvos_jam_seen second(int bursts, int over, int down, int ants, int lost) {
    fpvos_jam_seen s = { 0 };
    for (int b = 0; b < bursts; b++) for (uint32_t half = 0; half < 2u; half++) {
        uint32_t h[FPVOS_BURST_HEAD_WORDS] = { [FPVOS_BURST_H_RATE] = 2u, [FPVOS_BURST_H_HALF] = half, [FPVOS_BURST_H_PAIRS] = 16u }, gain[4];
        for (int a = 0; a < 4; a++) gain[a] = 1u << 31 | (uint32_t)(a < ants ? down : 0) << 24;
        if (rand() % 100 < lost) h[FPVOS_BURST_H_FAILS + 3] = 1u;
        fpvos_jam_half(&s, h, over ? (uint32_t)(over + rand() % 5 - 2) : 0u, gain);
    }
    return s;
}

int main(void) {
    const fpvos_ch_levels lv = { 1, { 62.f, 58.f, 64.f, 105.f }, { 60.f, 57.f, 61.f, 99.f } }, unknown = { 0 }; /* 5740, 5770, 5805, 5839 */
    fpvos_jam j = { 0 };
    uint64_t t = 1000000u;
    const fpvos_jam_seen fine = second(178, 43, 24, 4, 12), far = second(170, 8, 2, 4, 30), one = second(178, 14, 24, 1, 10), few = second(20, 14, 24, 4, 60);
    const fpvos_jam_seen narrow = second(178, 0, 24, 4, 60), none = { 0 }, hum = second(178, 14, 24, 4, 0), jam = second(178, 14, 24, 4, 10);
    assert(fine.bursts == 178u && fine.halves == 356u && fine.failed && !fine.jammed && !far.jammed && !one.jammed && !narrow.bursts && jam.jammed == 178u);
    /* Never for a strong signal however much is lost, a weak one, one antenna, a few bursts, 5 MHz, a pause, or something that does no harm */
    const fpvos_jam_seen *const calm[] = { &fine, &far, &one, &few, &narrow, &none, &hum };
    for (int k = 0; k < 7; k++) for (int i = 0; i < 300; i++) assert(!fpvos_jam_step(&j, &lv, t += 1000000u, 24, calm[k]));
    for (int i = 0; i < 300; i++) assert(!fpvos_jam_step(&j, &lv, t += 1000000u, 24, i % 4 ? &fine : &jam)); /* nor for a second of it now and then */
    /* Jammed: gone in the third second, to the quietest of the others; there too: not at once, and not back */
    static const struct { int is, to, after; } k[] = { { 24, 23, 3 }, { 23, 25, 20 }, { 25, 15, 20 } };
    for (int i = 0; i < 3; i++) {
        int s = 0, to = 0;
        for (; !to; s++) to = fpvos_jam_step(&j, &lv, t += 1000000u, k[i].is, &jam);
        assert(to == k[i].to && s == k[i].after);
    }
    int s = 0, to = 0;
    for (; !to; s++) to = fpvos_jam_step(&j, &lv, t += 1000000u, 15, &jam);
    assert(s > 60 && to == 24);                 /* all are: the first one again after two minutes */
    /* Not measured before: the farthest one */
    j = (fpvos_jam){ 0 };
    for (to = 0; !to; ) to = fpvos_jam_step(&j, &unknown, t += 1000000u, 23, &jam);
    assert(to == 15);
    /* AUTO alone never leaves */
    fpvos_place a = { 0 };
    while (fpvos_place_step(&a, FPVOS_CH_AUTO, 1, 15, &unknown, 40) != FPVOS_PLACE_THERE) { }
    assert(!fpvos_place_leave(&a, 24));
    /* On the way: told to go there, not the list once more, and it is there. While it is on its way somewhere, or with another choice, it is not told */
    fpvos_place p = { 0 };
    assert(!fpvos_place_leave(&p, 24));
    while (fpvos_place_step(&p, FPVOS_CH_LEAVE, 1, 15, &unknown, 40) != FPVOS_PLACE_THERE) assert(!fpvos_place_leave(&p, 24));
    assert(fpvos_place_leave(&p, 24) && !fpvos_place_leave(&p, 23));
    assert(fpvos_place_step(&p, FPVOS_CH_LEAVE, 1, 15, &unknown, 14) == FPVOS_PLACE_GO && p.to == 24);
    assert(fpvos_place_step(&p, FPVOS_CH_LEAVE, 1, 15, &unknown, 14) == FPVOS_PLACE_NOTHING);
    assert(fpvos_place_step(&p, FPVOS_CH_LEAVE, 1, 24, &unknown, 14) == FPVOS_PLACE_THERE);
    assert(fpvos_place_step(&p, 25, 1, 24, &unknown, 40) == FPVOS_PLACE_LIST && !fpvos_place_leave(&p, 23));
    while (fpvos_place_step(&p, 25, 1, 25, &unknown, 40) != FPVOS_PLACE_THERE) { }
    assert(!fpvos_place_leave(&p, 23));         /* one channel is stayed on, whatever is there */
    printf("fpvos_jam_test: ok\n");
    return 0;
}
