/* SPDX-License-Identifier: MIT */
/*
 * sim_channel.h — Deterministic 4-antenna complex baseband RF channel engine
 * for the Sparrow2 host co-simulator (sim/DESIGN.md §5.1).
 *
 * Models:
 *   - Deterministic xoshiro256** PRNG seeded solely via sim_chan_init()
 *   - AWGN scaled from noise_floor_dbm, path_loss_db, and rx_ant_gain_db[4]
 *   - RFIC RX gain attenuation & external FEM LNA bypass from s2_mmio_rfic_gain_byte()
 *   - Rician/Rayleigh multipath (<= 8 taps) with per-antenna phase & windowed-sinc delay
 *   - Carrier frequency offset (cfo_hz), sample clock offset (sfo_ppm), and
 *     intra-burst linear carrier sway (sway_hz_per_ms)
 *   - Spatially coherent co-channel interferer for 4x4 MMSE-IRC vs MRC testing
 *   - PA AM/AM compression (pa_compression_k) and sparse phase spurs (spur_lag/dbc)
 *   - Per-antenna DC offsets and TX->RX leakage during UL reply (goggle_tx_active)
 *
 * Writes quantized complex int16 samples directly into Door 2 planar rings
 * (0x732e0000 + lane * 286720, honoring DOOR2_RING_WORDS / DOOR2_RING_LONG and
 * monotonic s2_mmio_door2_commit_samples()) or DUMP_DMA interleaved ring
 * (s2_mmio_dump_dma_commit_bytes()).
 */
#ifndef SIM_CHANNEL_H
#define SIM_CHANNEL_H

#include <stdbool.h>
#include <stdint.h>
#include "../../include/ar8030_dsp_rx.h"
#include "../hal/s2_bus.h"

typedef struct sim_rf_params {
    uint32_t freq_khz;
    double   noise_floor_dbm;      /* e.g. -103.5 dBm @ 11.2 MHz + 6 dB NF = -97.5 dBm */
    double   path_loss_db;         /* free-space/bench loss, e.g. 40..95 dB */
    double   rx_ant_gain_db[4];    /* per-antenna static imbalance */
    int32_t  cfo_hz;               /* carrier frequency offset */
    int32_t  sfo_ppm;              /* sample clock offset (TX vs RX) */
    int32_t  sway_hz_per_ms;       /* intra-burst linear carrier sway (vibration) */
    /* Multipath fading (0 taps = AWGN-only) */
    uint32_t n_taps;
    double   tap_delay_ns[8];
    double   tap_power_db[8];
    double   doppler_hz;
    /* Co-channel interferer (for 4x4 MMSE-IRC validation) */
    bool     interferer_on;
    double   interferer_sir_db;    /* e.g. -12.0 for +12 dB interferer */
    double   interferer_aoa_rad;
    /* Analog/TX impairments */
    double   pa_compression_k;     /* 0 = linear; >0 applies smooth AM/AM squash (fpvos_bend) */
    uint16_t spur_lag[2];          /* 0 = off, else 13..431 */
    double   spur_dbc[2];
    int16_t  dc_offset_i[4];
    int16_t  dc_offset_q[4];
    double   tx_rx_leakage_db;     /* coupling during UL reply (neg dB e.g. -25.0; 0 or <=-150 off) */
} sim_rf_params_t;

int  sim_chan_init(uint64_t seed, s2_board_t board, const sim_rf_params_t *p);
void sim_chan_update(const sim_rf_params_t *p);

/* The goggles' oscillator is 480,062.5 Hz off the channel, and the bridge takes that out of every burst (fpvos_wide_step()):
 * sim_rf_params_t.cfo_hz for a link that the bridge itself receives. */
#define SIM_RX_LO_CFO_HZ (-480062)

/* Synthesize 4-antenna complex int16 samples at active RXDFE rate (11.2/15.36/22.4/44.8 MS/s)
 * and write directly into Door 2 planar rings (0x732e0000 + l*286720) or DUMP_DMA interleaved ring. */
void sim_chan_push_dl_samples(uint64_t start_bb64, uint32_t n_samples,
                              uint32_t sample_rate_hz,
                              const ar8030_ci16 *air_iq, uint32_t air_rate_hz,
                              bool air_active, bool goggle_tx_active);

/* One burst that is pushed in pieces, as the air unit sends it. Level, multipath, sway, spurs and the sample clock's offset are those of
 * the whole burst, whatever the pieces: with sim_chan_push_dl_samples() each piece would be a burst of its own. */
typedef struct sim_chan_burst {
    const ar8030_ci16 *iq;
    uint32_t           n_samples;
    uint32_t           rate_hz;
    uint64_t           start_bb64;
    double             mean_p;     /* of all its samples */
    double             pa_renorm;  /* for pa_compression_k as it was at the beginning */
} sim_chan_burst_t;

void sim_chan_burst_begin(sim_chan_burst_t *b, uint64_t start_bb64, const ar8030_ci16 *iq,
                          uint32_t n_samples, uint32_t rate_hz);
/* Its samples from..from + n_samples - 1 */
void sim_chan_push_dl_piece(const sim_chan_burst_t *b, uint32_t from, uint32_t n_samples,
                            bool goggle_tx_active);

/* Replay recorded 4-antenna planar complex int16 IQ buffers into Door 2 or DUMP_DMA ring.
 * `iq_per_ant[a]` points to `n_samples` complex int16 samples for antenna `a` (NULL -> zeros).
 * When `apply_rf_impairments` is true, applies active RF channel impairments on top of the
 * recorded waveforms; otherwise writes samples verbatim (clamping to int8 for 4-ant DUMP_DMA)
 * and advances Door 2 / DUMP_DMA commit counters. */
void sim_chan_replay_iq(uint64_t start_bb64, uint32_t n_samples,
                        uint32_t sample_rate_hz,
                        const ar8030_ci16 *const iq_per_ant[4],
                        bool apply_rf_impairments);

/* Compute SNR (dB) seen at air unit for a goggles UL TX burst */
double sim_chan_eval_ul_snr_db(double goggle_tx_dbm, uint32_t bw_mhz);

#endif /* SIM_CHANNEL_H */
