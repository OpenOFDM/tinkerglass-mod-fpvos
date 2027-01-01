/* SPDX-License-Identifier: MIT */
/*
 * s2_clock.h — Unified 122.88 MHz BB_TIMER_0, per-core cycle counters, optional XO drift,
 * deterministic discrete-event callback queue, and weak cooperative runtime hooks.
 */
#ifndef S2_CLOCK_H
#define S2_CLOCK_H

#include <stdbool.h>
#include <stdint.h>
#include "s2_bus.h"

#define S2_CLK_BB_HZ         122880000u  /* BB_TIMER_0: 1024 sf x 122,880 ticks = 0x3ff1dfff */
#define S2_CLK_BB_TICKS_SF   122880u
#define S2_CLK_BB_WRAP       (1024u * 122880u) /* 125,829,120 */
#define S2_CLK_AP_MHZ        416u        /* ap_fpvos.c:45 AP_CYC_PER_MS = 416000u */
#define S2_CLK_CP_MHZ_BOOT   416u        /* LK default prior to cp_clk_init_624() */
#define S2_CLK_CP_MHZ_624    624u        /* cp_fpvos.c:379 PMU+0x114 = 0x00f00010u (1248/2) */
#define S2_CLK_L1C_MHZ       390u        /* rxdfe.c:529 comment (390 MHz CM7) */
#define S2_CLK_DSP_MHZ       819u        /* 63 * 26 MHz / 2 via DSP_PLL 0x40004020 */
#define S2_CLK_AFE_MHZ       247u        /* AFE_CORE +0x120 = 0x25 (N=38) */

void     s2_clock_init(uint64_t seed_bb_ticks);
void     s2_clock_reset(uint64_t seed_bb_ticks);
uint64_t s2_clock_bb_ticks64(void);
uint32_t s2_clock_bb28(void);            /* ((sf % 1024) << 20) | (tick % 122880) */
uint32_t s2_clock_bb_cycle(void);        /* 0x5200002c free-running linear 122.88 MHz */
uint32_t s2_clock_core_mhz(s2_core_id core);
void     s2_clock_set_core_mhz(s2_core_id core, uint32_t mhz);

/* Called by cm7_cycles() / cm7_delay_cycles() / rfic_delay_us() / cm7_nop() */
uint32_t s2_sim_cycles(void);
void     s2_sim_advance_cycles(uint32_t cycles);
void     s2_sim_advance_us(uint32_t us);
void     s2_sim_advance_bb(uint32_t bb_ticks);
void     s2_sim_on_nop(void);            /* advances 1 core cycle; batches yield every N nops */
void     s2_sim_set_bb_frozen(bool frozen);
void     s2_clock_set_ppm_drift(int32_t ppm);

/* Event callbacks triggered when BB_TIMER reaches `at_bb64` */
typedef void (*s2_clock_cb)(uint64_t now_bb64, void *ctx);
int s2_clock_schedule(uint64_t at_bb64, s2_clock_cb cb, void *ctx);

/* Weak cooperative runtime hooks (overridden by sim/cores/sim_sched.c in Wave 3) */
void s2_sim_yield(void);
bool s2_sim_should_stop(void);
void s2_sim_report_fault(s2_core_id core);

#endif /* S2_CLOCK_H */
