/* SPDX-License-Identifier: MIT */
/*
 * sim_sched.h — Deterministic lock-step token-passing scheduler for Sparrow2
 * co-simulation (AP pthread + CP + L1C + DSP + USB + optional Air callback).
 */
#ifndef SIM_SCHED_H
#define SIM_SCHED_H

#include <stdbool.h>
#include <stdint.h>
#include "../hal/s2_bus.h"

#define SIM_SCHED_DEFAULT_QUANTUM_BB  614u   /* ~5.0 us @ 122.88 MHz */
#define SIM_SCHED_DEFAULT_MAX_WALL_MS 10000u /* 10 s hard anti-deadlock timeout */
#define SIM_SCHED_DEFAULT_NOP_STRIDE  64u

typedef void (*sim_sched_air_cb)(uint64_t now_bb64, void *ctx);

typedef struct sim_sched_cfg {
    s2_board_t board;
    bool       rx_only;
    bool       enable_cp;          /* false tests AP wideband fallback */
    bool       enable_dsp;         /* true = bit-exact CEVA-XC C reference model */
    bool       enable_fast_mode;   /* true skips cosmetic idle spins while preserving virtual timestamps */
    uint64_t   seed;               /* deterministic PRNG seed */
    uint32_t   max_wall_ms;        /* hard anti-deadlock wall timeout (default 10000 ms) */
    uint64_t   max_bb_ticks;       /* hard virtual-time cap (0 = unlimited) */
    uint32_t   yield_nop_stride;   /* yield every N nop/poll ops (default 64) */
    uint32_t   quantum_bb;         /* virtual ticks per scheduler round (default 614 ~ 5 us) */
} sim_sched_cfg_t;

int  sim_sched_init(const sim_sched_cfg_t *cfg);
void sim_sched_shutdown(void);

/* Optional Wave 4 air-unit step callback (invoked every scheduler round) */
void     sim_sched_set_air_cb(sim_sched_air_cb cb, void *ctx);
void     sim_sched_set_quantum_bb(uint32_t quantum_bb);
uint32_t sim_sched_quantum_bb(void);

/* Cooperative runtime hooks called from s2_sim_port.h / cm7_wfi() / cm7_nop() */
void sim_sched_yield(void);        /* AP yields token -> scheduler steps L1C, CP, DSP, USB, Air -> returns to AP */
void sim_sched_yield_light(void);  /* yields only once per yield_nop_stride */
bool sim_sched_should_stop(void);
void sim_sched_report_fault(s2_core_id core);

/* Pump entire 4-core + USB + Air system until `bb_ticks` virtual ticks elapse or stop/deadlock */
int  sim_sched_run_for_bb(uint64_t bb_ticks);
int  sim_sched_run_until(bool (*pred)(void *ctx), void *ctx, uint64_t max_bb_ticks);

/* Deadlock/liveness dump (prints current core, bb28, mailbox seqs, USB & MMIO state) */
void sim_sched_dump_state(void);

#endif /* SIM_SCHED_H */
