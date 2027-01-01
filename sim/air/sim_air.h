/* SPDX-License-Identifier: MIT */
/*
 * sim_air.h — Clean-room behavioral AR8030/fpvOS air-unit state machine and
 * real OFDM/LDPC downlink burst generator for the Sparrow2 co-simulator.
 *
 * Implements the authoritative contract in sim/DESIGN.md §5.2.
 */
#ifndef SIM_AIR_H
#define SIM_AIR_H

#include <stdbool.h>
#include <stdint.h>

#include "../hal/s2_mmio.h"
#include "sim_channel.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct sim_air_cfg {
    uint8_t  air_addr[4];          /* XOR yields sym0 id (FPVOS_BURST_SYM0) */
    uint8_t  init_channel;         /* default 15 (5839 MHz) */
    uint8_t  init_width_mhz;       /* 5, 10, 20, or 40 */
    int8_t   init_mcs;             /* -1, 0, 3, 5, 6, 8, 10 */
    int8_t   tx_power_dbm;         /* default +14 dBm (25 mW) */
    bool     pairing_mode;         /* CH 15 only; answers any ground addr until paired */
    bool     armed;
    bool     enable_video_pattern; /* deterministic synthetic MAC/OSD/0x80 video w/ valid CRCs */
    uint32_t ul_loss_timeout_ms;   /* default 1000 ms without reply -> drop link & return to 5 MHz */
} sim_air_cfg_t;

typedef struct sim_air_stats {
    uint32_t dl_bursts_tx;
    uint32_t ul_replies_rx_ok;
    uint32_t ul_replies_missed;
    uint32_t dup_retransmits;
    uint32_t width_switches;
    uint32_t channel_hops;
    uint32_t link_drops;
    uint8_t  cur_width_mhz;
    int8_t   cur_mcs;
    uint8_t  cur_channel;
    bool     linked;
} sim_air_stats_t;

/* Initialize air unit FSM and update rf->freq_khz for cfg->init_channel.
 * Returns 0 on success, -1 on invalid config. */
int  sim_air_init(const sim_air_cfg_t *cfg, sim_rf_params_t *rf);

/* Advance virtual air-unit time to now_bb64, emitting TDD DL bursts and inter-burst
 * silence into sim_chan_push_dl_piece() / sim_chan_push_dl_samples(). */
void sim_air_step(uint64_t now_bb64);

/* Evaluate a goggles UL TX burst against reply timing, cold-switching, PA-OFF loopback,
 * uplink SNR, and reply-header integrity (ARQ reply-header-only ACK rule). */
void sim_air_on_goggle_tx(const s2_tx_burst_rec_t *rec, const uint8_t *iq_15m36, uint32_t n_samples);

/* Schedule a channel hop announcement (countdown_bursts clamped to 1..16; 0 -> 16). */
void sim_air_request_hop(uint8_t target_channel, uint8_t countdown_bursts);

/* Schedule a link-width switch (5/10/20/40 MHz; 0 -> 2 bursts). Last 2 bursts emit
 * k_fpvos_says5 / k_fpvos_says20 header announcements (10 MHz has none). */
void sim_air_request_width(uint8_t target_mhz, uint8_t countdown_bursts);

/* Power the air unit on or off (off emits silence and ignores UL replies). */
void sim_air_set_powered(bool on);

/* Optional helper for tests: change active downlink MCS (-1, 0, 3, 5, 6, 8, 10).
 * Returns 0 on success, -1 if unsupported. */
int  sim_air_set_mcs(int8_t mcs);

/* Read-only snapshot of cumulative air-unit statistics and link state. */
const sim_air_stats_t *sim_air_stats(void);

#ifdef __cplusplus
}
#endif

#endif /* SIM_AIR_H */
