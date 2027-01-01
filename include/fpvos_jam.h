/*
 * fpvos_jam.h — is the channel jammed, and which one to go to: AUTO LEAVE in the channel list.
 *
 * AUTO goes to the quietest channel once, when the link begins. Under AUTO HOP the air unit goes by itself, by what is not known here. This is in between: the
 * goggles, which hear what is wrong, tell it to go, and only if all of this holds in three of the last four seconds, in three tenths of the bursts: the gain is
 * well down on two antennas, so what comes in is strong; the signal is all the same less than JAM_CLEAN over what comes in between the bursts, so that
 * is neither the receiver's own noise nor a signal that is only far away; and half bursts get lost. What is on the air only during the bursts is not seen, and at
 * 5 MHz nothing is known of the time between them: nothing is done then.
 *
 * Pure logic with no I/O or clock, for the host test.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_JAM_H
#define FPVOS_JAM_H

#include "fpvos_burst.h"
#include "fpvos_channels.h"

#define FPVOS_JAM_DOWN     10u        /* steps of 2 dB that the gain is down */
#define FPVOS_JAM_CLEAN    25u        /* dB, all antennas together. In flights with a Lite+ close by it was 38 and more at full power */
#define FPVOS_JAM_LEAST    50u        /* bursts in a second, to say anything */
#define FPVOS_JAM_AGAIN_US 20000000u  /* no other move for so long */
#define FPVOS_JAM_AVOID_US 120000000u /* and not back to that channel */

/* Counted as the half bursts come, on one thread; another one reads them */
typedef struct { uint32_t bursts, jammed, halves, failed; } fpvos_jam_seen;

/* A half burst of a wide link: `h` its header words (FPVOS_BURST_H_*); `over`: dB over the noise, 0: not known; `gain`: S2_FIQ_RXGAIN's words */
static inline void fpvos_jam_half(fpvos_jam_seen *s, const uint32_t *h, uint32_t over, const uint32_t gain[4]) {
    const uint32_t rate = h[FPVOS_BURST_H_RATE], pairs = h[FPVOS_BURST_H_PAIRS];
    if (rate - 1u >= FPVOS_BURST_RATES || pairs - 1u >= FPVOS_BURST_PAIRS || !over) return;
    uint32_t bad = 0u, down = 0u;
    for (uint32_t p = 0u; p < pairs; p++) bad |= fpvos_burst_fails(h[FPVOS_BURST_H_FAILS + p]);
    s->halves++;
    s->failed += bad != 0u;
    if (h[FPVOS_BURST_H_HALF] & 1u) return;
    for (uint32_t a = 0u; a < 4u; a++) down += gain[a] >> 31 && (gain[a] >> 24 & 0x7fu) >= FPVOS_JAM_DOWN;
    s->bursts++;
    s->jammed += down >= 2u && over < FPVOS_JAM_CLEAN;
}

typedef struct {
    uint32_t bad;               /* a bit a second */
    uint64_t moved;
    uint64_t avoid[FPVOS_NCH];  /* until then */
} fpvos_jam;

/* Once a second, linked: the channel to go to, 0: stay. `s`: the last second; `l`: how loud they were before the link */
static inline int fpvos_jam_step(fpvos_jam *j, const fpvos_ch_levels *l, uint64_t t, int now, const fpvos_jam_seen *s) {
    const int is = fpvos_ch_row(now);
    if (is < 0 || !s->bursts) return 0; /* (a second without any says nothing either way) */
    j->bad = j->bad << 1 | (s->bursts >= FPVOS_JAM_LEAST && s->jammed * 10u >= s->bursts * 3u && s->failed * 50u >= s->halves);
    if (!(j->bad & 1u) || __builtin_popcount(j->bad & 15u) < 3 || (j->moved && t - j->moved < FPVOS_JAM_AGAIN_US)) return 0;
    int to = -1;
    for (int i = 0; i < FPVOS_NCH; i++) {
        if (i == is || t < j->avoid[i]) continue;
        /* the quietest; if that was not measured the farthest, as what jams is wide */
        if (to < 0 || (l->known ? l->mean[i] < l->mean[to] : abs(FPVOS_CH[i].mhz - FPVOS_CH[is].mhz) > abs(FPVOS_CH[to].mhz - FPVOS_CH[is].mhz))) to = i;
    }
    if (to < 0) return 0;
    j->bad = 0u;
    j->moved = t;
    j->avoid[is] = t + FPVOS_JAM_AVOID_US;
    return FPVOS_CH[to].index;
}

#endif /* FPVOS_JAM_H */
