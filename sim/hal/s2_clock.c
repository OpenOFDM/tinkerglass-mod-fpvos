/* SPDX-License-Identifier: MIT */
/*
 * s2_clock.c — Unified 122.88 MHz BB_TIMER_0, per-core cycle counters, optional XO
 * drift injection, deterministic discrete-event queue, and weak cooperative hooks.
 */
#include "s2_clock.h"

#include <string.h>

#define S2_CLOCK_MAX_EVENTS 64u
#define S2_CLOCK_NUM_CORES  5u
#define S2_NOP_YIELD_STRIDE 64u

#if defined(__GNUC__) || defined(__clang__)
#define S2_WEAK __attribute__((weak))
#else
#define S2_WEAK
#endif

struct s2_clock_ev {
    bool        active;
    uint64_t    at_bb64;
    s2_clock_cb cb;
    void       *ctx;
};

struct s2_clock_state {
    uint64_t           bb_ticks64;
    uint32_t           core_mhz[S2_CLOCK_NUM_CORES];
    uint64_t           core_cycles[S2_CLOCK_NUM_CORES];
    uint64_t           cyc_to_bb_rem[S2_CLOCK_NUM_CORES];
    uint64_t           bb_to_cyc_rem[S2_CLOCK_NUM_CORES];
    uint64_t           us_to_bb_rem;
    int32_t            ppm_drift;
    int64_t            ppm_rem;
    uint32_t           nop_accum;
    bool               bb_frozen;
    bool               firing;
    struct s2_clock_ev events[S2_CLOCK_MAX_EVENTS];
};

static struct s2_clock_state g_clk;

S2_WEAK void s2_sim_yield(void) {}
S2_WEAK bool s2_sim_should_stop(void) { return false; }
S2_WEAK void s2_sim_report_fault(s2_core_id core) { (void)core; }

static uint32_t clamp_core_idx(s2_core_id core)
{
    uint32_t idx = (uint32_t)core;
    return (idx < S2_CLOCK_NUM_CORES) ? idx : 0u;
}

static uint32_t eff_mhz(uint32_t idx)
{
    uint32_t m = g_clk.core_mhz[idx];
    return (m > 0u) ? m : S2_CLK_AP_MHZ;
}

static void init_defaults(uint64_t seed_bb_ticks)
{
    memset(&g_clk, 0, sizeof(g_clk));
    g_clk.bb_ticks64 = seed_bb_ticks;
    g_clk.core_mhz[S2_CORE_HOST] = S2_CLK_AP_MHZ;
    g_clk.core_mhz[S2_CORE_AP]   = S2_CLK_AP_MHZ;
    g_clk.core_mhz[S2_CORE_CP]   = S2_CLK_CP_MHZ_BOOT;
    g_clk.core_mhz[S2_CORE_L1C]  = S2_CLK_L1C_MHZ;
    g_clk.core_mhz[S2_CORE_DSP]  = S2_CLK_DSP_MHZ;
}

void s2_clock_init(uint64_t seed_bb_ticks)
{
    init_defaults(seed_bb_ticks);
}

void s2_clock_reset(uint64_t seed_bb_ticks)
{
    init_defaults(seed_bb_ticks);
}

uint64_t s2_clock_bb_ticks64(void)
{
    return g_clk.bb_ticks64;
}

uint32_t s2_clock_bb28(void)
{
    uint64_t wrapped = g_clk.bb_ticks64 % (uint64_t)S2_CLK_BB_WRAP;
    uint32_t sf      = (uint32_t)(wrapped / S2_CLK_BB_TICKS_SF);
    uint32_t tick    = (uint32_t)(wrapped % S2_CLK_BB_TICKS_SF);
    return (sf << 20) | tick;
}

uint32_t s2_clock_bb_cycle(void)
{
    return (uint32_t)(g_clk.bb_ticks64 & 0xffffffffu);
}

uint32_t s2_clock_core_mhz(s2_core_id core)
{
    return eff_mhz(clamp_core_idx(core));
}

void s2_clock_set_core_mhz(s2_core_id core, uint32_t mhz)
{
    if (mhz == 0u) return;
    g_clk.core_mhz[clamp_core_idx(core)] = mhz;
}

void s2_sim_set_bb_frozen(bool frozen)
{
    g_clk.bb_frozen = frozen;
}

void s2_clock_set_ppm_drift(int32_t ppm)
{
    g_clk.ppm_drift = ppm;
}

static void advance_bb_raw(uint64_t dt)
{
    if (g_clk.bb_frozen || dt == 0u) return;
    if (g_clk.ppm_drift != 0) {
        int64_t adj = g_clk.ppm_rem + (int64_t)dt * (int64_t)g_clk.ppm_drift;
        int64_t delta = adj / 1000000;
        g_clk.ppm_rem = adj - delta * 1000000;
        int64_t total = (int64_t)dt + delta;
        dt = (total > 0) ? (uint64_t)total : 0u;
    }
    if (dt == 0u) return;

    uint64_t target = g_clk.bb_ticks64 + dt;
    if (g_clk.firing) {
        g_clk.bb_ticks64 = target;
        return;
    }

    g_clk.firing = true;
    for (;;) {
        int best = -1;
        uint64_t best_at = UINT64_MAX;
        for (uint32_t i = 0u; i < S2_CLOCK_MAX_EVENTS; i++) {
            if (!g_clk.events[i].active) continue;
            if (g_clk.events[i].at_bb64 <= target &&
                g_clk.events[i].at_bb64 < best_at) {
                best_at = g_clk.events[i].at_bb64;
                best    = (int)i;
            }
        }
        if (best < 0) break;
        if (best_at > g_clk.bb_ticks64) {
            g_clk.bb_ticks64 = best_at;
        }
        s2_clock_cb cb  = g_clk.events[best].cb;
        void       *ctx = g_clk.events[best].ctx;
        g_clk.events[best].active = false;
        g_clk.events[best].cb     = NULL;
        g_clk.events[best].ctx    = NULL;
        if (cb) cb(g_clk.bb_ticks64, ctx);
    }
    if (target > g_clk.bb_ticks64) {
        g_clk.bb_ticks64 = target;
    }
    g_clk.firing = false;
}

uint32_t s2_sim_cycles(void)
{
    uint32_t idx = clamp_core_idx(s2_bus_current_core());
    return (uint32_t)(g_clk.core_cycles[idx] & 0xffffffffu);
}

void s2_sim_advance_cycles(uint32_t cycles)
{
    if (cycles == 0u) return;
    uint32_t idx = clamp_core_idx(s2_bus_current_core());
    uint32_t mhz = eff_mhz(idx);
    g_clk.core_cycles[idx] += (uint64_t)cycles;

    uint64_t den = (uint64_t)mhz * 100u;
    uint64_t acc = g_clk.cyc_to_bb_rem[idx] + (uint64_t)cycles * 12288u;
    uint64_t dt  = acc / den;
    g_clk.cyc_to_bb_rem[idx] = acc % den;
    if (dt > 0u) advance_bb_raw(dt);
}

void s2_sim_advance_us(uint32_t us)
{
    if (us == 0u) return;
    uint32_t idx = clamp_core_idx(s2_bus_current_core());
    uint32_t mhz = eff_mhz(idx);
    g_clk.core_cycles[idx] += (uint64_t)us * (uint64_t)mhz;

    uint64_t acc = g_clk.us_to_bb_rem + (uint64_t)us * 12288u;
    uint64_t dt  = acc / 100u;
    g_clk.us_to_bb_rem = acc % 100u;
    if (dt > 0u) advance_bb_raw(dt);
}

void s2_sim_advance_bb(uint32_t bb_ticks)
{
    if (bb_ticks == 0u) return;
    uint32_t idx = clamp_core_idx(s2_bus_current_core());
    uint32_t mhz = eff_mhz(idx);
    uint64_t acc = g_clk.bb_to_cyc_rem[idx] + (uint64_t)bb_ticks * (uint64_t)mhz * 100u;
    uint64_t dc  = acc / 12288u;
    g_clk.bb_to_cyc_rem[idx] = acc % 12288u;
    g_clk.core_cycles[idx] += dc;

    advance_bb_raw((uint64_t)bb_ticks);
}

void s2_sim_on_nop(void)
{
    s2_sim_advance_cycles(1u);
    if (++g_clk.nop_accum >= S2_NOP_YIELD_STRIDE) {
        g_clk.nop_accum = 0u;
        s2_sim_yield();
    }
}

int s2_clock_schedule(uint64_t at_bb64, s2_clock_cb cb, void *ctx)
{
    if (!cb) return -1;
    for (uint32_t i = 0u; i < S2_CLOCK_MAX_EVENTS; i++) {
        if (!g_clk.events[i].active) {
            g_clk.events[i].active  = true;
            g_clk.events[i].at_bb64 = at_bb64;
            g_clk.events[i].cb      = cb;
            g_clk.events[i].ctx     = ctx;
            return 0;
        }
    }
    return -1;
}
