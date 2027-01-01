/* SPDX-License-Identifier: MIT */
/*
 * sim_cp.c — Non-blocking wrapper around dsp/m7/cp_fpvos.c with silicon-calibrated
 * latency modeling so AP's cp_run_header() interleaves burst_ahead() DSP jobs.
 */
#include "sim_cp.h"
#include "../hal/s2_bus.h"
#include "../hal/s2_clock.h"
#include "../../gen/tg_fpvos_contract.h"
#include "../../include/fpvos_cp_mrc.h"

#include <stddef.h>

#define SIM_CP_RESET_US 5u

extern void s2_cp_sim_init(void);
extern void s2_cp_sim_step(void);

struct sim_cp_state {
    bool     initialized;
    bool     enabled;
    bool     faulted;
    uint32_t hdr_us;
    uint32_t hdr_hop_us;
    uint32_t pil_us;

    uint32_t tracked_seq;
    bool     pending;
    bool     exec_staged;
    uint32_t pending_seq;
    uint32_t pending_flags;
    uint32_t target_ack_seq;
    uint32_t target_w_gen;
    uint64_t complete_at_bb;
};

static struct sim_cp_state g_cp = {
    .initialized = false,
    .enabled     = false,
    .faulted     = false,
    .hdr_us      = SIM_CP_DEFAULT_HDR_US,
    .hdr_hop_us  = SIM_CP_DEFAULT_HDR_HOP_US,
    .pil_us      = SIM_CP_DEFAULT_PIL_US,
};

static uint64_t us_to_bb_ceil(uint32_t us)
{
    if (us == 0u) return 0u;
    return ((uint64_t)us * (uint64_t)S2_CLK_BB_HZ + 999999ULL) / 1000000ULL;
}

static volatile struct fpvos_cp_ctrl *cp_ctrl_ptr(void)
{
    return (volatile struct fpvos_cp_ctrl *)s2_sim_phys_ptr((uint32_t)TG_S2DSP_CP_CTRL_GLOBAL);
}

static bool header_decoded_hop(uint32_t m, uint32_t said_addr)
{
    if ((m != 2u && m != 4u) || said_addr == 0u) return false;
    const uint32_t base = (uint32_t)TG_S2DSP_CP_MRC_SHM_BASE;
    const uint32_t end  = base + 0x40000u;
    const uint32_t row_bytes = m * FPVOS_BURST_TONES * (uint32_t)sizeof(fpvos_cp_ci16);
    if (said_addr < base || said_addr > end || (end - said_addr) < 3u * row_bytes) {
        return false;
    }
    const volatile uint32_t *said1 =
        (const volatile uint32_t *)s2_sim_phys_ptr(said_addr + row_bytes);
    if (!said1) return false;
    return fpvos_hop_command(5u * m, said1) == FPVOS_HOP_COMMAND;
}

static uint32_t request_latency_us(uint32_t flags)
{
    if (flags & FPVOS_CP_REQ_RESET)  return SIM_CP_RESET_US;
    if (flags & FPVOS_CP_REQ_HEADER) return g_cp.hdr_us;
    if (flags & FPVOS_CP_REQ_PILOTS) return g_cp.pil_us;
    return 0u;
}

int sim_cp_init(bool enabled)
{
    uint32_t hdr_us     = g_cp.hdr_us;
    uint32_t hdr_hop_us = g_cp.hdr_hop_us;
    uint32_t pil_us     = g_cp.pil_us;

    g_cp.initialized    = true;
    g_cp.enabled        = enabled;
    g_cp.faulted        = false;
    g_cp.hdr_us         = hdr_us;
    g_cp.hdr_hop_us     = hdr_hop_us;
    g_cp.pil_us         = pil_us;
    g_cp.tracked_seq    = 0u;
    g_cp.pending        = false;
    g_cp.exec_staged    = false;
    g_cp.pending_seq    = 0u;
    g_cp.pending_flags  = 0u;
    g_cp.target_ack_seq = 0u;
    g_cp.target_w_gen   = 0u;
    g_cp.complete_at_bb = 0u;

    if (!enabled) {
        /* Leave CP unbooted (magic == 0, ready == 0) so AP wideband fallback path is testable. */
        s2_bus_zero((uint32_t)TG_S2DSP_CP_CTRL_GLOBAL, sizeof(struct fpvos_cp_ctrl));
        return 0;
    }

    s2_core_id prev = s2_bus_current_core();
    s2_bus_set_current_core(S2_CORE_CP);
    s2_cp_sim_init();
    s2_bus_flush_mmio();
    s2_bus_set_current_core(prev);

    volatile struct fpvos_cp_ctrl *ctrl = cp_ctrl_ptr();
    if (!ctrl || ctrl->magic != FPVOS_CP_MRC_MAGIC || ctrl->ready != 1u) {
        return -1;
    }
    return 0;
}

void sim_cp_set_latency(uint32_t hdr_us, uint32_t hdr_hop_us, uint32_t pil_us)
{
    g_cp.hdr_us     = hdr_us;
    g_cp.hdr_hop_us = hdr_hop_us;
    g_cp.pil_us     = pil_us;
}

void sim_cp_step(uint64_t now_bb64)
{
    if (!g_cp.initialized || !g_cp.enabled || g_cp.faulted) return;

    volatile struct fpvos_cp_ctrl *ctrl = cp_ctrl_ptr();
    if (!ctrl) return;

    if (ctrl->fault_cfsr != 0u || ctrl->fault_hfsr != 0u) {
        g_cp.faulted = true;
        return;
    }

    if (!g_cp.pending) {
        uint32_t req = ctrl->req_seq;
        if (req != g_cp.tracked_seq) {
            g_cp.pending        = true;
            g_cp.exec_staged    = false;
            g_cp.pending_seq    = req;
            g_cp.pending_flags  = ctrl->req_flags;
            g_cp.complete_at_bb = now_bb64 + us_to_bb_ceil(request_latency_us(g_cp.pending_flags));
        } else {
            s2_core_id prev = s2_bus_current_core();
            s2_bus_set_current_core(S2_CORE_CP);
            s2_cp_sim_step();
            s2_bus_flush_mmio();
            s2_bus_set_current_core(prev);
            if (ctrl->fault_cfsr != 0u || ctrl->fault_hfsr != 0u) {
                g_cp.faulted = true;
            }
            return;
        }
    }

    if (now_bb64 < g_cp.complete_at_bb) {
        return;
    }

    if (g_cp.exec_staged) {
        ctrl->w_gen   = g_cp.target_w_gen;
        ctrl->ack_seq = g_cp.target_ack_seq;
        g_cp.tracked_seq = g_cp.pending_seq;
        g_cp.pending     = false;
        g_cp.exec_staged = false;
        return;
    }

    uint32_t prev_ack   = ctrl->ack_seq;
    uint32_t prev_w_gen = ctrl->w_gen;
    uint32_t req_m      = ctrl->req_m;
    uint32_t req_said   = ctrl->req_said_addr;
    uint32_t flags      = g_cp.pending_flags;

    s2_core_id prev = s2_bus_current_core();
    s2_bus_set_current_core(S2_CORE_CP);
    s2_cp_sim_step();
    s2_bus_flush_mmio();
    s2_bus_set_current_core(prev);

    if (ctrl->fault_cfsr != 0u || ctrl->fault_hfsr != 0u) {
        g_cp.faulted = true;
    }

    /* When FPVOS_CP_F_HOP_LATER is clear and the header decoded a hop message,
     * hold back ack_seq/w_gen for hdr_hop_us ticks so the header path reflects
     * the silicon hop-decode overhead. Nobody else holds the turn token here. */
    if (!g_cp.faulted &&
        (flags & FPVOS_CP_REQ_HEADER) &&
        !(flags & FPVOS_CP_REQ_RESET) &&
        !(flags & FPVOS_CP_F_HOP_LATER) &&
        g_cp.hdr_hop_us > 0u &&
        header_decoded_hop(req_m, req_said)) {
        g_cp.target_ack_seq = ctrl->ack_seq;
        g_cp.target_w_gen   = ctrl->w_gen;
        ctrl->ack_seq       = prev_ack;
        ctrl->w_gen         = prev_w_gen;
        g_cp.exec_staged    = true;
        g_cp.complete_at_bb = now_bb64 + us_to_bb_ceil(g_cp.hdr_hop_us);
        return;
    }

    g_cp.tracked_seq = g_cp.pending_seq;
    g_cp.pending     = false;
    g_cp.exec_staged = false;
}

bool sim_cp_is_ready(void)
{
    if (!g_cp.initialized || !g_cp.enabled || g_cp.faulted) return false;
    volatile struct fpvos_cp_ctrl *ctrl = cp_ctrl_ptr();
    return ctrl && ctrl->magic == FPVOS_CP_MRC_MAGIC && ctrl->ready == 1u;
}

bool sim_cp_is_faulted(void)
{
    if (g_cp.faulted) return true;
    if (!g_cp.initialized || !g_cp.enabled) return false;
    volatile struct fpvos_cp_ctrl *ctrl = cp_ctrl_ptr();
    return ctrl && (ctrl->fault_cfsr != 0u || ctrl->fault_hfsr != 0u);
}

void sim_cp_mark_faulted(void)
{
    g_cp.faulted = true;
}

bool sim_cp_is_busy(void)
{
    return g_cp.pending;
}
