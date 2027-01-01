/* SPDX-License-Identifier: MIT */
/*
 * sim_ap.h — Cooperative pthread wrapper around dsp/m7/ap_fpvos.c (s2_ap_sim_entry).
 *
 * AP executes on a single POSIX pthread synchronized by a turn token with sim_sched
 * so AP and the scheduler/other cores never execute concurrently (zero data races).
 */
#ifndef SIM_AP_H
#define SIM_AP_H

#include <stdbool.h>
#include <stdint.h>

int  sim_ap_start(void);
void sim_ap_request_stop(void);
void sim_ap_join(void);
bool sim_ap_is_faulted(void);

/* Internal turn-handoff & state helpers used by sim_sched */
bool sim_ap_is_active(void);
bool sim_ap_is_current_thread(void);
bool sim_ap_is_stop_requested(void);
bool sim_ap_step_turn(void);
void sim_ap_yield_to_sched(void);
void sim_ap_mark_faulted(void);
int  sim_ap_exit_code(void);

#endif /* SIM_AP_H */
