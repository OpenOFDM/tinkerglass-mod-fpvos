/* SPDX-License-Identifier: MIT */
/*
 * sim_sched.c — Deterministic lock-step token-passing scheduler for Sparrow2
 * co-simulation, weak hook overrides, and wall-clock anti-deadlock watchdog.
 */
#define _POSIX_C_SOURCE 200809L

#include "sim_sched.h"
#include "sim_ap.h"
#include "sim_cp.h"
#include "sim_l1c.h"
#include "../hal/s2_bus.h"
#include "../hal/s2_clock.h"
#include "../hal/s2_mmio.h"
#include "../../gen/tg_fpvos_contract.h"
#include "../../include/fpvos_cp_mrc.h"
#include "../../include/fpvos_l1c_lite.h"

#include <inttypes.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#if defined(__GNUC__) || defined(__clang__)
#define S2_SCHED_WEAK __attribute__((weak))
#else
#define S2_SCHED_WEAK
#endif

#define SIM_DSP_MB_ADDR ((uint32_t)TG_S2DSP_DSP_DMEM_AXI + 0x100u)

/* Weak defaults matching sim/DESIGN.md §4.1 and §6.2 so sim_sched links cleanly
 * even when sim_dsp.o or sim_usb.o are not wired in standalone core tests. */
S2_SCHED_WEAK void     sim_dsp_step(uint64_t now_bb64) { (void)now_bb64; }
S2_SCHED_WEAK bool     sim_dsp_is_running(void) { return false; }
S2_SCHED_WEAK bool     sim_dsp_is_burst_mode(void) { return false; }
S2_SCHED_WEAK void     sim_usb_pump(uint64_t now_bb64) { (void)now_bb64; }
S2_SCHED_WEAK bool     sim_usb_is_enumerated(void) { return false; }
S2_SCHED_WEAK uint32_t sim_usb_last_speed(void) { return 0u; }

struct sim_sched_progress {
    uint64_t bb_ticks;
    uint32_t cp_hb;
    uint32_t cp_ack;
    uint32_t cp_req;
    uint32_t l1c_hb;
    uint32_t l1c_req;
    uint32_t l1c_rsp;
    uint32_t dsp_jobs;
    uint32_t door2_wr_cnt;
    uint32_t dump_dma_wr_ptr;
};

struct sim_sched_state {
    bool                      initialized;
    sim_sched_cfg_t           cfg;
    sim_sched_air_cb          air_cb;
    void                     *air_ctx;
    _Atomic bool              stop_flag;
    _Atomic int               fault_core;
    uint32_t                  light_yield_accum;
    uint64_t                  rounds;
    uint64_t                  yields;
    struct sim_sched_progress last_prog;
};

static struct sim_sched_state g_sched;

static const char *core_name(s2_core_id core)
{
    switch (core) {
    case S2_CORE_HOST: return "HOST";
    case S2_CORE_AP:   return "AP";
    case S2_CORE_CP:   return "CP";
    case S2_CORE_L1C:  return "L1C";
    case S2_CORE_DSP:  return "DSP";
    default:           return "UNKNOWN";
    }
}

static uint64_t wall_now_ms(void)
{
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) return 0u;
    return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)(ts.tv_nsec / 1000000L);
}

static void snapshot_progress(struct sim_sched_progress *p)
{
    memset(p, 0, sizeof(*p));
    p->bb_ticks = s2_clock_bb_ticks64();
    p->door2_wr_cnt    = s2_mmio_door2_wr_cnt();
    p->dump_dma_wr_ptr = s2_mmio_dump_dma_wr_ptr();

    const volatile struct fpvos_cp_ctrl *cp =
        (const volatile struct fpvos_cp_ctrl *)s2_sim_phys_ptr((uint32_t)TG_S2DSP_CP_CTRL_GLOBAL);
    if (cp) {
        p->cp_hb  = cp->heartbeat;
        p->cp_ack = cp->ack_seq;
        p->cp_req = cp->req_seq;
    }
    const volatile struct fpvos_l1c_mbox *l1c =
        (const volatile struct fpvos_l1c_mbox *)s2_sim_phys_ptr((uint32_t)FPVOS_L1C_MBOX_GLOBAL);
    if (l1c) {
        p->l1c_hb  = l1c->heartbeat;
        p->l1c_req = l1c->req_seq;
        p->l1c_rsp = l1c->rsp_seq;
    }
    const volatile uint32_t *dsp_mb =
        (const volatile uint32_t *)s2_sim_phys_ptr(SIM_DSP_MB_ADDR);
    if (dsp_mb) {
        p->dsp_jobs = dsp_mb[7]; /* DSP_MB + 0x1c */
    }
}

static bool progress_advanced(const struct sim_sched_progress *a,
                              const struct sim_sched_progress *b)
{
    return a->bb_ticks        != b->bb_ticks        ||
           a->cp_hb           != b->cp_hb           ||
           a->cp_ack          != b->cp_ack          ||
           a->cp_req          != b->cp_req          ||
           a->l1c_hb          != b->l1c_hb          ||
           a->l1c_req         != b->l1c_req         ||
           a->l1c_rsp         != b->l1c_rsp         ||
           a->dsp_jobs        != b->dsp_jobs        ||
           a->door2_wr_cnt    != b->door2_wr_cnt    ||
           a->dump_dma_wr_ptr != b->dump_dma_wr_ptr;
}

static void trigger_stop_and_dump(const char *reason)
{
    if (reason) {
        fprintf(stderr, "[sim_sched] STOP: %s\n", reason);
    }
    sim_sched_dump_state();
    atomic_store_explicit(&g_sched.stop_flag, true, memory_order_release);
    sim_ap_request_stop();
}

static bool check_faults(void)
{
    const s2_bus_fault_t *bf = s2_bus_last_fault();
    if (bf && bf->triggered) {
        trigger_stop_and_dump("bus fault");
        return true;
    }
    int fc = atomic_load_explicit(&g_sched.fault_core, memory_order_acquire);
    if (fc != (int)S2_CORE_HOST) {
        trigger_stop_and_dump("core fault reported");
        return true;
    }
    if (sim_ap_is_faulted() || sim_cp_is_faulted() || sim_l1c_is_faulted()) {
        trigger_stop_and_dump("core fault state");
        return true;
    }
    return false;
}

static int sched_round(uint64_t cap_bb)
{
    if (atomic_load_explicit(&g_sched.stop_flag, memory_order_acquire)) {
        return -1;
    }

    uint64_t bb_before = s2_clock_bb_ticks64();
    if (sim_ap_is_active()) {
        (void)sim_ap_step_turn();
        g_sched.yields++;
        if (check_faults()) return -1;
        if (atomic_load_explicit(&g_sched.stop_flag, memory_order_acquire)) return -1;
    }

    uint64_t bb_after = s2_clock_bb_ticks64();
    uint64_t elapsed  = (bb_after >= bb_before) ? (bb_after - bb_before) : 0u;
    uint32_t quantum  = g_sched.cfg.quantum_bb ? g_sched.cfg.quantum_bb : SIM_SCHED_DEFAULT_QUANTUM_BB;
    if (elapsed < (uint64_t)quantum) {
        uint64_t step = (uint64_t)quantum - elapsed;
        if (cap_bb > 0u) {
            if (bb_after >= cap_bb) {
                step = 0u;
            } else if (step > cap_bb - bb_after) {
                step = cap_bb - bb_after;
            }
        }
        if (step > 0u) {
            s2_bus_set_current_core(S2_CORE_HOST);
            s2_sim_advance_bb((uint32_t)step);
        }
    }

    uint64_t now = s2_clock_bb_ticks64();
    s2_bus_set_current_core(S2_CORE_HOST);
    s2_mmio_tick(now);
    sim_l1c_step(now);
    sim_cp_step(now);
    if (g_sched.cfg.enable_dsp) {
        sim_dsp_step(now);
    }
    sim_usb_pump(now);
    if (g_sched.air_cb) {
        g_sched.air_cb(now, g_sched.air_ctx);
    }
    s2_bus_flush_mmio();
    s2_bus_set_current_core(S2_CORE_HOST);

    g_sched.rounds++;
    if (check_faults()) return -1;
    return 0;
}

int sim_sched_init(const sim_sched_cfg_t *cfg)
{
    if (!cfg) return -1;
    if (g_sched.initialized) {
        sim_sched_shutdown();
    }

    memset(&g_sched, 0, sizeof(g_sched));
    g_sched.cfg = *cfg;
    if (g_sched.cfg.max_wall_ms == 0u) {
        g_sched.cfg.max_wall_ms = SIM_SCHED_DEFAULT_MAX_WALL_MS;
    }
    if (g_sched.cfg.yield_nop_stride == 0u) {
        g_sched.cfg.yield_nop_stride = SIM_SCHED_DEFAULT_NOP_STRIDE;
    }
    if (g_sched.cfg.quantum_bb == 0u) {
        g_sched.cfg.quantum_bb = SIM_SCHED_DEFAULT_QUANTUM_BB;
    }
    atomic_store_explicit(&g_sched.stop_flag, false, memory_order_release);
    atomic_store_explicit(&g_sched.fault_core, (int)S2_CORE_HOST, memory_order_release);

    if (s2_bus_init(g_sched.cfg.board, g_sched.cfg.rx_only) != 0) {
        return -1;
    }
    s2_clock_init(0u);
    s2_bus_set_current_core(S2_CORE_HOST);

    if (sim_l1c_init() != 0) {
        s2_bus_shutdown();
        return -1;
    }
    if (sim_cp_init(g_sched.cfg.enable_cp) != 0) {
        s2_bus_shutdown();
        return -1;
    }

    s2_bus_flush_mmio();
    s2_bus_set_current_core(S2_CORE_HOST);
    snapshot_progress(&g_sched.last_prog);
    g_sched.initialized = true;
    return 0;
}

void sim_sched_shutdown(void)
{
    if (!g_sched.initialized && !sim_ap_is_active()) return;

    atomic_store_explicit(&g_sched.stop_flag, true, memory_order_release);
    sim_ap_request_stop();
    sim_ap_join();

    if (g_sched.initialized) {
        s2_bus_shutdown();
    }
    g_sched.initialized       = false;
    g_sched.air_cb            = NULL;
    g_sched.air_ctx           = NULL;
    g_sched.light_yield_accum = 0u;
    g_sched.rounds            = 0u;
    g_sched.yields            = 0u;
}

void sim_sched_set_air_cb(sim_sched_air_cb cb, void *ctx)
{
    g_sched.air_cb  = cb;
    g_sched.air_ctx = ctx;
}

void sim_sched_set_quantum_bb(uint32_t quantum_bb)
{
    g_sched.cfg.quantum_bb = quantum_bb ? quantum_bb : SIM_SCHED_DEFAULT_QUANTUM_BB;
}

uint32_t sim_sched_quantum_bb(void)
{
    return g_sched.cfg.quantum_bb ? g_sched.cfg.quantum_bb : SIM_SCHED_DEFAULT_QUANTUM_BB;
}

void sim_sched_yield(void)
{
    if (sim_ap_is_current_thread()) {
        sim_ap_yield_to_sched();
    } else {
        s2_bus_flush_mmio();
    }
}

void sim_sched_yield_light(void)
{
    uint32_t stride = g_sched.cfg.yield_nop_stride ? g_sched.cfg.yield_nop_stride
                                                   : SIM_SCHED_DEFAULT_NOP_STRIDE;
    if (++g_sched.light_yield_accum >= stride) {
        g_sched.light_yield_accum = 0u;
        sim_sched_yield();
    }
}

bool sim_sched_should_stop(void)
{
    if (atomic_load_explicit(&g_sched.stop_flag, memory_order_acquire)) {
        return true;
    }
    return sim_ap_is_current_thread() && sim_ap_is_stop_requested();
}

void sim_sched_report_fault(s2_core_id core)
{
    atomic_store_explicit(&g_sched.fault_core, (int)core, memory_order_release);
    if (core == S2_CORE_AP)  sim_ap_mark_faulted();
    if (core == S2_CORE_CP)  sim_cp_mark_faulted();
    if (core == S2_CORE_L1C) sim_l1c_mark_faulted();
    atomic_store_explicit(&g_sched.stop_flag, true, memory_order_release);
    sim_ap_request_stop();
}

int sim_sched_run_for_bb(uint64_t bb_ticks)
{
    if (!g_sched.initialized) return -1;
    if (atomic_load_explicit(&g_sched.stop_flag, memory_order_acquire)) return -1;

    uint64_t start_bb   = s2_clock_bb_ticks64();
    uint64_t target_bb  = start_bb + bb_ticks;
    if (g_sched.cfg.max_bb_ticks > 0u && target_bb > g_sched.cfg.max_bb_ticks) {
        target_bb = g_sched.cfg.max_bb_ticks;
    }

    uint64_t start_wall    = wall_now_ms();
    uint64_t progress_wall = start_wall;
    snapshot_progress(&g_sched.last_prog);

    while (s2_clock_bb_ticks64() < target_bb) {
        if (sched_round(target_bb) != 0) {
            return -1;
        }
        if ((g_sched.rounds & 63u) == 0u) {
            uint64_t now_wall = wall_now_ms();
            struct sim_sched_progress cur;
            snapshot_progress(&cur);
            if (progress_advanced(&cur, &g_sched.last_prog)) {
                g_sched.last_prog = cur;
                progress_wall     = now_wall;
            }
            uint64_t max_w = (uint64_t)g_sched.cfg.max_wall_ms;
            if ((now_wall - progress_wall) >= max_w || (now_wall - start_wall) >= max_w) {
                trigger_stop_and_dump("wall-clock watchdog timeout in sim_sched_run_for_bb");
                return -1;
            }
        }
    }

    if (g_sched.cfg.max_bb_ticks > 0u &&
        start_bb + bb_ticks > g_sched.cfg.max_bb_ticks &&
        s2_clock_bb_ticks64() >= g_sched.cfg.max_bb_ticks) {
        return -2;
    }
    return 0;
}

int sim_sched_run_until(bool (*pred)(void *ctx), void *ctx, uint64_t max_bb_ticks)
{
    if (!g_sched.initialized) return -1;
    if (pred && pred(ctx)) return 0;
    if (atomic_load_explicit(&g_sched.stop_flag, memory_order_acquire)) return -1;

    uint64_t start_bb = s2_clock_bb_ticks64();
    uint64_t limit_bb = (max_bb_ticks > 0u) ? (start_bb + max_bb_ticks) : 0u;
    if (g_sched.cfg.max_bb_ticks > 0u &&
        (limit_bb == 0u || limit_bb > g_sched.cfg.max_bb_ticks)) {
        limit_bb = g_sched.cfg.max_bb_ticks;
    }

    uint64_t start_wall    = wall_now_ms();
    uint64_t progress_wall = start_wall;
    snapshot_progress(&g_sched.last_prog);

    for (;;) {
        if (limit_bb > 0u && s2_clock_bb_ticks64() >= limit_bb) {
            return -2;
        }
        if (sched_round(limit_bb) != 0) {
            return -1;
        }
        if (pred && pred(ctx)) {
            return 0;
        }
        if ((g_sched.rounds & 63u) == 0u) {
            uint64_t now_wall = wall_now_ms();
            struct sim_sched_progress cur;
            snapshot_progress(&cur);
            if (progress_advanced(&cur, &g_sched.last_prog)) {
                g_sched.last_prog = cur;
                progress_wall     = now_wall;
            }
            uint64_t max_w = (uint64_t)g_sched.cfg.max_wall_ms;
            if ((now_wall - progress_wall) >= max_w || (now_wall - start_wall) >= max_w) {
                trigger_stop_and_dump("wall-clock watchdog timeout in sim_sched_run_until");
                return -1;
            }
        }
    }
}

void sim_sched_dump_state(void)
{
    uint64_t bb64 = s2_clock_bb_ticks64();
    uint32_t bb28 = s2_clock_bb28();
    int fc = atomic_load_explicit(&g_sched.fault_core, memory_order_acquire);
    fprintf(stderr,
            "=== sim_sched_dump_state ===\n"
            "  core=%s stop=%d fault_core=%s rounds=%" PRIu64 " yields=%" PRIu64
            " bb64=%" PRIu64 " bb28=0x%08x quantum_bb=%u\n",
            core_name(s2_bus_current_core()),
            (int)atomic_load_explicit(&g_sched.stop_flag, memory_order_acquire),
            core_name((s2_core_id)fc),
            g_sched.rounds, g_sched.yields,
            bb64, bb28, sim_sched_quantum_bb());

    const s2_bus_fault_t *bf = s2_bus_last_fault();
    if (bf && bf->triggered) {
        fprintf(stderr,
                "  BUS_FAULT: core=%s addr=0x%08x size=%u write=%d reason=%s\n",
                core_name(bf->core), bf->addr, bf->size, (int)bf->is_write,
                bf->reason ? bf->reason : "(null)");
    }

    fprintf(stderr, "  AP:  active=%d faulted=%d\n",
            (int)sim_ap_is_active(), (int)sim_ap_is_faulted());

    if (g_sched.initialized) {
        const volatile struct fpvos_cp_ctrl *cp =
            (const volatile struct fpvos_cp_ctrl *)s2_sim_phys_ptr((uint32_t)TG_S2DSP_CP_CTRL_GLOBAL);
        if (cp) {
            fprintf(stderr,
                    "  CP:  magic=0x%08x ready=%u hb=%u req=%u ack=%u w_gen=%u w_slot=%u busy=%d faulted=%d cfsr=0x%08x hfsr=0x%08x\n",
                    cp->magic, cp->ready, cp->heartbeat, cp->req_seq, cp->ack_seq,
                    cp->w_gen, cp->w_slot, (int)sim_cp_is_busy(), (int)sim_cp_is_faulted(),
                    cp->fault_cfsr, cp->fault_hfsr);
        }

        const volatile struct fpvos_l1c_mbox *l1c =
            (const volatile struct fpvos_l1c_mbox *)s2_sim_phys_ptr((uint32_t)FPVOS_L1C_MBOX_GLOBAL);
        if (l1c) {
            fprintf(stderr,
                    "  L1C: magic=0x%08x state=%u hb=%u req=%u rsp=%u st=%u khz=%u rate=%u mask=0x%x alive=%d faulted=%d\n",
                    l1c->magic, l1c->state, l1c->heartbeat, l1c->req_seq, l1c->rsp_seq,
                    l1c->rsp_status, l1c->center_khz, l1c->rate_mode, l1c->ant_mask,
                    (int)sim_l1c_is_alive(), (int)sim_l1c_is_faulted());
        }

        const volatile uint32_t *dsp_mb =
            (const volatile uint32_t *)s2_sim_phys_ptr(SIM_DSP_MB_ADDR);
        if (dsp_mb) {
            fprintf(stderr,
                    "  DSP: magic=0x%08x op=%u jobs=%u running=%d burst=%d\n",
                    dsp_mb[0], dsp_mb[1], dsp_mb[7],
                    (int)sim_dsp_is_running(), (int)sim_dsp_is_burst_mode());
        }
    }

    const s2_mmio_stats_t *ms = s2_mmio_stats();
    fprintf(stderr,
            "  USB: enumerated=%d speed=%u\n"
            "  MMIO: door2_wr=%u dma_wr=0x%08x spi=%u tx=%u dsp_kicks=%u tx_forb=%u tx_dac=%u pmu_lock=%u cold_sw=%u pmu_rmw=%u\n",
            (int)sim_usb_is_enumerated(), sim_usb_last_speed(),
            s2_mmio_door2_wr_cnt(), s2_mmio_dump_dma_wr_ptr(),
            ms->spi_txns, ms->tx_bursts, ms->dsp_kicks,
            ms->tx_forbidden_hits, ms->tx_dac_hits,
            ms->pmu_lock_violations, ms->cold_sw_violations, ms->pmu_rmw_clobbers);
}

/* Strong overrides of the weak runtime hooks defined in sim/hal/s2_clock.c.
 * Note: s2_sim_on_nop() is currently a non-weak symbol in sim/hal/s2_clock.c:213
 * (advances 1 cycle and calls s2_sim_yield() every 64 nops), so we intentionally
 * do not emit a duplicate strong definition here. */
void s2_sim_yield(void)
{
    sim_sched_yield();
}

bool s2_sim_should_stop(void)
{
    return sim_sched_should_stop();
}

void s2_sim_report_fault(s2_core_id core)
{
    sim_sched_report_fault(core);
}
