/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * w4_stream_ap.c — The bridge (dsp/m7/ap_fpvos.c, as it is) for w4_stream_test.c, in place of
 * ap_fpvos_sim.o. Behind it what puts it on a wide link without a login: that needs its statics.
 */
#include "../../dsp/m7/ap_fpvos.c"

#include "w4_stream_ap.h"

/* Messages the host would send; nobody here reads them, but without them the bridge answers nothing and asks for nothing */
static void host_says(uint32_t kind, uint32_t count, uint32_t word)
{
    for (uint32_t i = 0u; i <= FPVOS_LOOP_WORDS; i++) g_loop.in[i] = 0u;
    g_loop.in[0] = word;
    const uint32_t head = FPVOS_SAY_HEAD(kind, count, (g_loop.last + 1u) & 0xffffu);
    g_loop.in[FPVOS_LOOP_WORDS] = fpvos_loop_check(head, g_loop.in);
    (void)fpvos_loop_order(&g_loop, head);
}

static void order_width(uint32_t mhz)
{
    fpvos_width *w = &g_loop.width;
    for (w->step = 0; w->step + 1 < w->steps && w->at[w->step] != (int)mhz;) w->step++;
    w->waits = 1; /* else the policy takes the order back: the air unit is not there yet */
    w->since = g_loop.now;
    g_loop.go = g_burst_go = FPVOS_BURST_ORDER | mhz;
    g_loop.go_new = 0u;
}

bool w4_ap_begin(uint32_t mhz, uint32_t rate, uint32_t most)
{
    if (g_dsp_state != DSP_RUNS || !g_rr_fast) return false;

    for (uint32_t b = 0u; b < FPVOS_SAY_BITS; b++) host_says(b, 0u, 1u << b);
    host_says(FPVOS_SAY_ALWAYS, 0u, 1u);
    for (uint32_t r = 0u; r < FPVOS_RATES; r++) {
        for (uint32_t set = 0u; set < FPVOS_SAY_RATE_SETS; set++) {
            host_says(FPVOS_SAY_RATE, FPVOS_SAY_RATE_AT(r, set & 1u, set >> 1), r + 1u);
        }
    }
    for (uint32_t w = 2u; w <= FPVOS_SAY_KEY; w++) host_says(FPVOS_SAY_WIDTH, w, w);
    host_says(FPVOS_SAY_WIDTHS, FPVOS_WIDTHS(1u, most, 0u), 0u);
    host_says(FPVOS_SAY_POLICY, FPVOS_POLICY(1u, 0u, rate, 1u), 0u); /* no other rate */
    host_says(FPVOS_SAY_ANT_MODE, 1u | 1u << 3, 0u);
    host_says(FPVOS_SAY_GO, 0u, 0u);

    /* The air unit has been found and followed at 5 MHz, and has just left for the wide link */
    g_loop.now = 1000u * (uint64_t)ap_now_ms();
    fpvos_rate_go(&g_loop.rate, (int)rate, g_loop.now);
    g_loop.width.from = 0;
    order_width(mhz);
    g_seek_on = g_ul_known = 1u;
    g_muted = 0u;
    g_track.missed = 2u;
    g_track.step = 0;
    for (uint32_t w = 10u; w <= 40u; w *= 2u) BURST_SHIFT(w) = (uint32_t)(int32_t)(fpvos_width_shift((int)w) * 122.88);
    g_ul_after = ((int32_t)(3245 * 122.88) - 351) * 256; /* a reply is on the air 3,285 us after a burst of 20 MHz */
    g_rxg_fix = RXGAIN_AUTO;
    g_rxg_due = 1u;

    volatile struct fpvos_sched *sc = SCHED;
    sc->flags = FPVOS_SCHED_F_LIVE;
    sc->period_q8 = 177229057u;
    sc->burst_ticks = (uint32_t)(FPVOS_SLOT_SAMPLES / 5.6 * 122.88);
    for (uint32_t k = 0u; k < 2u; k++) {
        sc->slot[k].addr = TXDFE_WIN_MIN + 0x10000u * k;
        sc->slot[k].nsamp = FPVOS_SLOT_SAMPLES;
    }
    return true;
}

void w4_ap_width(uint32_t mhz)
{
    order_width(mhz);
    g_loop.width_asked = 0u;
}

void w4_ap_look(w4_ap_state_t *to)
{
    to->mhz      = g_burst_mhz;
    to->taken    = g_b.t.taken;
    to->finds    = g_b.finds;
    to->overruns = g_b.overruns & 0xfffu;
}
