/* SPDX-License-Identifier: MIT */
/*
 * sim_cp.h — Non-blocking wrapper around dsp/m7/cp_fpvos.c with silicon-calibrated
 * header / hop-in-header / scattered-pilot latency modeling.
 */
#ifndef SIM_CP_H
#define SIM_CP_H

#include <stdbool.h>
#include <stdint.h>

#define SIM_CP_DEFAULT_HDR_US     515u
#define SIM_CP_DEFAULT_HDR_HOP_US  92u
#define SIM_CP_DEFAULT_PIL_US     284u

/* hdr_us:     header processing latency (default 515 us)
 * hdr_hop_us: extra hop-in-header latency when FPVOS_CP_F_HOP_LATER is clear (default 92 us)
 * pil_us:     scattered-pilot update latency (default 284 us) */
int  sim_cp_init(bool enabled);
void sim_cp_step(uint64_t now_bb64);
void sim_cp_set_latency(uint32_t hdr_us, uint32_t hdr_hop_us, uint32_t pil_us);
bool sim_cp_is_ready(void);
bool sim_cp_is_faulted(void);

/* Internal/diagnostic helpers */
void sim_cp_mark_faulted(void);
bool sim_cp_is_busy(void);

#endif /* SIM_CP_H */
