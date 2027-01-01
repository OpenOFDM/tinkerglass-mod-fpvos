/* SPDX-License-Identifier: MIT */
/*
 * sim_l1c.h — Non-blocking wrapper around dsp/m7/l1c_fpvos.c with liveness
 * (magic + heartbeat progression) and fault-state tracking.
 */
#ifndef SIM_L1C_H
#define SIM_L1C_H

#include <stdbool.h>
#include <stdint.h>

int  sim_l1c_init(void);
void sim_l1c_step(uint64_t now_bb64);
bool sim_l1c_is_alive(void);
bool sim_l1c_is_faulted(void);

/* Internal/diagnostic helpers */
void     sim_l1c_mark_faulted(void);
uint32_t sim_l1c_heartbeat(void);
uint64_t sim_l1c_hb_advances(void);

#endif /* SIM_L1C_H */
