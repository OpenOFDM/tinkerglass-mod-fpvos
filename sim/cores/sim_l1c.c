/* SPDX-License-Identifier: MIT */
/*
 * sim_l1c.c — Non-blocking wrapper around dsp/m7/l1c_fpvos.c.
 */
#include "sim_l1c.h"
#include "../hal/s2_bus.h"
#include "../hal/s2_clock.h"
#include "../../include/fpvos_l1c_lite.h"

#include <stddef.h>

extern void s2_l1c_sim_init(void);
extern void s2_l1c_sim_step(void);

struct sim_l1c_state {
    bool     initialized;
    bool     faulted;
    bool     hb_stalled;
    uint32_t last_heartbeat;
    uint64_t hb_advances;
    uint64_t steps_run;
    uint64_t last_hb_bb;
};

static struct sim_l1c_state g_l1c;

static volatile struct fpvos_l1c_mbox *l1c_mbox_ptr(void)
{
    return (volatile struct fpvos_l1c_mbox *)s2_sim_phys_ptr((uint32_t)FPVOS_L1C_MBOX_GLOBAL);
}

int sim_l1c_init(void)
{
    g_l1c.initialized    = true;
    g_l1c.faulted        = false;
    g_l1c.hb_stalled     = false;
    g_l1c.last_heartbeat = 0u;
    g_l1c.hb_advances    = 0u;
    g_l1c.steps_run      = 0u;
    g_l1c.last_hb_bb     = s2_clock_bb_ticks64();

    s2_core_id prev = s2_bus_current_core();
    s2_bus_set_current_core(S2_CORE_L1C);
    s2_l1c_sim_init();
    s2_bus_flush_mmio();
    s2_bus_set_current_core(prev);

    volatile struct fpvos_l1c_mbox *mb = l1c_mbox_ptr();
    if (!mb || mb->magic != FPVOS_L1C_MAGIC || mb->state == FPVOS_L1C_STATE_FAULT) {
        g_l1c.faulted = true;
        return -1;
    }
    g_l1c.last_heartbeat = mb->heartbeat;
    return 0;
}

void sim_l1c_step(uint64_t now_bb64)
{
    if (!g_l1c.initialized || g_l1c.faulted) return;

    volatile struct fpvos_l1c_mbox *mb = l1c_mbox_ptr();
    if (!mb) {
        g_l1c.faulted = true;
        return;
    }
    uint32_t prev_hb = mb->heartbeat;

    s2_core_id prev = s2_bus_current_core();
    s2_bus_set_current_core(S2_CORE_L1C);
    s2_l1c_sim_step();
    s2_bus_flush_mmio();
    s2_bus_set_current_core(prev);

    g_l1c.steps_run++;
    if (mb->heartbeat != prev_hb) {
        g_l1c.last_heartbeat = mb->heartbeat;
        g_l1c.hb_advances++;
        g_l1c.last_hb_bb = now_bb64;
        g_l1c.hb_stalled = false;
    } else {
        g_l1c.hb_stalled = true;
    }

    if (mb->state == FPVOS_L1C_STATE_FAULT ||
        mb->fault_cfsr != 0u ||
        mb->fault_hfsr != 0u) {
        g_l1c.faulted = true;
    }
}

bool sim_l1c_is_alive(void)
{
    if (!g_l1c.initialized || g_l1c.faulted || g_l1c.hb_stalled) return false;
    volatile struct fpvos_l1c_mbox *mb = l1c_mbox_ptr();
    if (!mb || mb->magic != FPVOS_L1C_MAGIC || mb->state == FPVOS_L1C_STATE_FAULT) {
        return false;
    }
    return (g_l1c.steps_run == 0u) || (g_l1c.hb_advances > 0u);
}

bool sim_l1c_is_faulted(void)
{
    if (g_l1c.faulted) return true;
    if (!g_l1c.initialized) return false;
    volatile struct fpvos_l1c_mbox *mb = l1c_mbox_ptr();
    return mb && (mb->state == FPVOS_L1C_STATE_FAULT ||
                  mb->fault_cfsr != 0u ||
                  mb->fault_hfsr != 0u);
}

void sim_l1c_mark_faulted(void)
{
    g_l1c.faulted = true;
}

uint32_t sim_l1c_heartbeat(void)
{
    return g_l1c.last_heartbeat;
}

uint64_t sim_l1c_hb_advances(void)
{
    return g_l1c.hb_advances;
}
