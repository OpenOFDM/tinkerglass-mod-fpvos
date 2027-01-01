/* SPDX-License-Identifier: MIT */
/*
 * sim_dsp.h — Bit-exact CEVA-XC DSP wrapper around service/ar8030_dsp_rx.c,
 * service/ar8030_burst.c, and include/fpvos_combine.h with silicon-calibrated
 * completion latency scheduling.
 */
#ifndef SIM_DSP_H
#define SIM_DSP_H

#include <stdbool.h>
#include <stdint.h>

typedef struct sim_dsp_latency {
    uint32_t boot_us;          /* DSP boot to DSP_MB_MAGIC */
    uint32_t swap_us;          /* DSP_OP_OTHER program switch */
    uint32_t op_ring_block_us; /* OP_RING_BLOCK (11,200 ci16 split copy) */
    uint32_t op_resample_us;   /* 5.6 MS/s DDC */
    uint32_t op_seek_us;       /* OP_SEEK preamble/CP search */
    uint32_t op_bins_us;       /* OP_BINS FFT (+10 us/LDPC pass when MB_SOFT=64) */
    uint32_t op_gather_us;     /* OP_GATHER / GATHER4 / GATHER4_P16 */
    uint32_t op_reply_us;      /* OP_REPLY 1 OFDM symbol */
    uint32_t burst_sym_10m_us; /* Wide 10 MHz symbol */
    uint32_t burst_sym_20m_us; /* Wide 20 MHz symbol */
    uint32_t burst_sym_40m_us; /* Wide 40 MHz symbol */
    uint32_t burst_hdr_us;     /* Wide header finish overhead (sym 2) */
    uint32_t burst_pair_us;    /* MCS 6/8 fixed overhead per pair */
    uint32_t burst_pair10_us;  /* MCS 10 fixed overhead per pair */
    uint32_t burst_pass_us;    /* per LDPC pass incl. syndrome check */
    uint32_t burst_spur_us;    /* per active sparse spur lag */
} sim_dsp_latency_t;

typedef struct sim_dsp_stats {
    uint64_t total_jobs;
    uint32_t max_latency_us;
    uint32_t program_swaps;
    uint32_t last_op;
    uint32_t last_prog_magic;
    uint32_t ldpc_passes;
    uint32_t ceva_verify_checks;
} sim_dsp_stats_t;

/* Optional hook invoked when S2SIM_CEVA_VERIFY=1 (never spawns processes by itself). */
typedef void (*sim_dsp_verify_cb)(uint32_t prog_magic, uint32_t op,
                                  const uint32_t args[5], uint32_t lat_us, void *ctx);

void sim_dsp_default_latency(sim_dsp_latency_t *out);
int  sim_dsp_init(const sim_dsp_latency_t *lat);
void sim_dsp_shutdown(void);

void sim_dsp_set_air_id(uint8_t xor_id);     /* updates sym0 table matching s2_bridge_burst_sym0 */
void sim_dsp_set_wide_m(int m);              /* optional override: 1, 2, 4, or 0 = auto from L1C/CP */
void sim_dsp_load_maps(const uint32_t *maps, uint32_t words);
void sim_dsp_set_verify_cb(sim_dsp_verify_cb cb, void *ctx);

void sim_dsp_on_kick(uint32_t boot_vec);     /* schedules magic publish after boot_us */
void sim_dsp_step(uint64_t now_bb64);        /* executes queued DSP_MB jobs & clears DSP_MB+4 at completion tick */

bool sim_dsp_is_running(void);
bool sim_dsp_is_burst_mode(void);
const sim_dsp_stats_t *sim_dsp_stats(void);

#endif /* SIM_DSP_H */
