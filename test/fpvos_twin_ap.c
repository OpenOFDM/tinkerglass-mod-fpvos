/*
 * fpvos_twin_ap.c — the bridge's firmware as it is (dsp/m7/ap_fpvos.c), for the simulated link: see fpvos_twin.c. Only the USB below it is
 * replaced, and it begins on a wide link, as after a login.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "fpvos_twin.h"

#define S2_REG32(at) (*twin_reg((uintptr_t)(at)))
#define CM7_ASM(x)   __sync_synchronize()
#define S2_CRT0_H

/* The USB, as far as the bridge sees it */
#define S2_DWC3_H
#define S2_DWC3_DMA_POOL_BASE 0x61128000u
#define S2_DWC3_BULK_TX_CAP   4096u
struct s2_dwc3_dma_area { uint8_t bulk_rx_buf[16384], bulk_tx_buf[4096]; };
struct s2_dwc3_dev {
    volatile struct s2_dwc3_dma_area *dma;
    uint32_t speed, configured;
    volatile uint32_t ep1_out_busy, ep1_out_done, ep1_out_len, ep1_in_busy;
};
static void twin_begin(void);
static inline uint32_t s2_dwc3_poll(struct s2_dwc3_dev *d) { (void)d; twin_wait(0.1); return 0u; }
static inline int s2_dwc3_init(struct s2_dwc3_dev *d, uint32_t at) { d->dma = (volatile struct s2_dwc3_dma_area *)(uintptr_t)at; d->configured = 1u; return 0; }
static inline int s2_dwc3_bulk_rx_arm(struct s2_dwc3_dev *d, uint32_t n) { (void)n; d->ep1_out_busy = 1u; twin_begin(); return 0; }
static inline int s2_dwc3_bulk_tx_start_zlp(struct s2_dwc3_dev *d, uint32_t at, uint32_t n, int zlp) { (void)zlp; d->ep1_in_busy = 1u; twin_usb_sent(at, n); return 0; }
static inline int s2_dwc3_bulk_tx_start(struct s2_dwc3_dev *d, uint32_t at, uint32_t n) { return s2_dwc3_bulk_tx_start_zlp(d, at, n, 0); }
static inline void s2_dwc3_bulk_tx_abort(struct s2_dwc3_dev *d) { d->ep1_in_busy = 0u; }

#define main twin_ap_main
#include "../dsp/m7/ap_fpvos.c"
#undef main

void twin_usb_done(void) { g_usb.ep1_in_busy = 0u; }

static twin_start g_twin;
static uint32_t   g_twin_begun, g_twin_no;
static void twin_say(uint32_t kind, uint32_t count, uint32_t word, uint32_t v) {
    for (uint32_t i = 0u; i <= FPVOS_LOOP_WORDS; i++) g_loop.in[i] = 0u;
    if (word) g_loop.in[word] = v;
    const uint32_t head = FPVOS_SAY_HEAD(kind, count, ++g_twin_no);
    g_loop.in[FPVOS_LOOP_WORDS] = fpvos_loop_check(head, g_loop.in);
    (void)fpvos_loop_order(&g_loop, head);
}
/* The stream has begun: the state as it is when the air unit has gone from 5 MHz to a wide link */
static void twin_begin(void) {
    if (g_twin_begun) return;
    g_twin_begun = 1u;
    g_twin_no = 0u;
    for (uint32_t b = 0u; b < 16u; b++) twin_say(b, 0u, TWIN_W_NUMBER, 1u << b % 8u);
    twin_say(FPVOS_SAY_ALWAYS, 0u, TWIN_W_ALWAYS, 1u);
    for (uint32_t r = 0u; r < FPVOS_RATES; r++) for (uint32_t set = 0u; set < 4u; set++)
        twin_say(FPVOS_SAY_RATE, r | set << 3, TWIN_W_RATE, (r + 1u) | (set & 1u ? TWIN_TELLS : 0u));
    for (uint32_t w = 2u; w <= FPVOS_SAY_KEY; w++) twin_say(FPVOS_SAY_WIDTH, w, TWIN_W_ASKS, w);
    twin_say(FPVOS_SAY_WIDTHS, FPVOS_WIDTHS(1u, g_twin.most, 0u), 0u, 0u);
    twin_say(FPVOS_SAY_POLICY, FPVOS_POLICY(1u, !g_twin.fixed_rate, g_twin.fixed_rate ? g_twin.rate : (uint32_t)FPVOS_RATES - 1u, 1u), 0u, 0u);
    if (g_twin.antennas) twin_say(FPVOS_SAY_ANT_MODE, 1u | 1u << 3, 0u, 0u);
    twin_say(FPVOS_SAY_GO, 0u, 0u, 0u);

    fpvos_width *w = &g_loop.width;
    for (w->step = 0; w->step + 1 < w->steps && w->at[w->step] != (int)g_twin.mhz;) w->step++;
    w->waits = 0;
    w->from = 0;
    w->since = 1000u * (uint64_t)ap_now_ms();
    g_loop.now = w->since;
    fpvos_rate_go(&g_loop.rate, (int)g_twin.rate, g_loop.now);
    g_loop.go = g_burst_go = FPVOS_BURST_ORDER | g_twin.mhz;

    g_seek_on = g_ul_known = 1u;
    g_muted = 0u;
    g_track.missed = 2u;
    g_track.step = g_twin.narrow;
    for (uint32_t mhz = 10u; mhz <= 40u; mhz *= 2u) BURST_SHIFT(mhz) = (uint32_t)(int32_t)(fpvos_width_shift((int)mhz) * 122.88);
    g_ul_after = ((int32_t)(3245 * 122.88) - 351) * 256; /* fpvos_again.h: the reply is on the air 3,285 us after a burst of 20 MHz */
    g_rxg_fix = RXGAIN_AUTO;
    g_rxg_due = 1u;
    g_bench = FPVOS_RXGAIN_CP_MRC_40M; /* fpvos_twin.c models the CP-MRC path only */

    struct fpvos_sched *sc = SCHED;
    sc->flags = FPVOS_SCHED_F_LIVE;
    sc->period_q8 = 177229057u;
    sc->burst_ticks = (uint32_t)(FPVOS_SLOT_SAMPLES / 5.6 * 122.88);
    for (uint32_t k = 0u; k < 2u; k++) sc->slot[k].addr = TXDFE_WIN_MIN + 0x10000u * k, sc->slot[k].nsamp = FPVOS_SLOT_SAMPLES;
}

void twin_ap_run(const twin_start *s) {
    static const struct fpvs_req req = { FPVS_MAGIC, CMD_STREAM_DUPLEX, 1u | STREAM_F_RING | STREAM_F_DDC | STREAM_F_QUAD, DUPLEX_CONTINUOUS };
    g_twin = *s;
    g_twin_begun = 0u;
    g_cyc_per_ms = AP_CYC_PER_MS;
    g_ms_last_cyc = cm7_cycles();
    (void)s2_dwc3_init(&g_usb, S2_DWC3_DMA_POOL_BASE);
    g_usb.ep1_out_busy = g_usb.ep1_in_busy = 0u;
    RX_RATE2 = FIQ_MAGIC;
    g_dsp_state = DSP_RUNS;
    DSP_DMEM(DSP_MB) = DSP_MB_MAGIC;
    handle_fpvs_cmd(&req);
}

/* A test: on to the other one of 20 and 40 MHz, as the policy would do it */
void twin_ap_flap(void) {
    fpvos_width *w = &g_loop.width;
    fpvos_width_seen seen = { .linked = 1, .mhz = (int)g_burst_mhz, .sure = 1, .mcs = k_fpvos_rate[g_loop.rate.target].mcs, .passes = g_loop.passes };
    for (uint32_t i = 0u; i < sizeof g_loop.blocks / sizeof *g_loop.blocks; i++) seen.halves += g_loop.blocks[i], seen.bad += g_loop.failed[i];
    if (w->steps < 3 || w->waits || !w->step) return;
    fpvos_width_go(w, 3 - w->step, seen.mcs, g_loop.now, &seen);
    g_loop.key_down = w->at[w->step] == 20;
    g_loop.go = FPVOS_BURST_ORDER | (uint32_t)w->at[w->step];
    g_loop.go_new = 1u;
    g_loop.width_asked = 0u;
}

void twin_ap_look(twin_ap *to) {
    to->mhz = g_burst_mhz, to->taken = g_b.t.taken, to->missed = g_b.t.missed, to->overruns = g_b.overruns, to->finds = g_b.finds;
    to->anchored = g_b.anchored, to->gap = g_b.gap, to->state = g_b.state, to->step = g_b.t.step, to->place = g_b.placed;
    to->probing = g_ant_sel.probing, to->rx_b2 = g_ant_sel.rx_b2, to->probes = g_ant_sel.probes, to->switches = g_ant_sel.rx_switches;
    to->looks = g_early.looks, to->asked = g_early.asked, to->guessed = g_early.guessed, to->spoilt = g_early.spoilt, to->short_of = g_early.short_of;
    to->not_asked = g_early.not_asked;
    for (uint32_t a = 0u; a < 4u; a++) to->down[a] = g_rxg_base[a] + g_rxg[a].down;
    to->rate_target = (uint32_t)g_loop.rate.target, to->falls = g_loop.falls, to->moves = g_loop.moves;
    to->width = (uint32_t)g_loop.width.at[g_loop.width.step], to->waits = (uint32_t)g_loop.width.waits;
}
const char *twin_ap_why(void) {
    static char s[160];
    __builtin_snprintf(s, sizeof s, "tx_err %x, end %u, next cmd %u, configured %u, dsp %u, mhz %u, go %x", g_stream_tx_err, g_duplex_end, g_dx_next_cmd, g_usb.configured, g_dsp_state, g_burst_mhz, g_burst_go);
    return s;
}
