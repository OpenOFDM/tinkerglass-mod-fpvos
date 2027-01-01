/* SPDX-License-Identifier: MIT */
/*
 * s2_calib_synth.h — Purely synthetic clean-room calibration blob generators
 * for host simulation (ZERO proprietary DJI calibration data).
 *
 * Conforms strictly to the open parsers in include/fpvos_tx_pwr.h and
 * include/fpvos_l1c_lite.h.
 */
#ifndef S2_CALIB_SYNTH_H
#define S2_CALIB_SYNTH_H

#include <stdint.h>

#define S2_CALIB_PWR_BYTES  8192u  /* FPVOS_TX_PWR_BLOCK_BYTES */
#define S2_CALIB_RFNV_BYTES 10240u /* FPVOS_TX_RFNV_BYTES */
#define S2_CALIB_AMT_BYTES  24576u /* FPVOS_TX_AMT_BYTES */

/* Compute CRC-16/CCITT-FALSE (poly 0x1021, init 0xffff) for synthetic blob headers */
uint16_t s2_calib_crc16(const uint8_t *data, uint32_t len);

/* Generate a synthetic 8 KiB pwr.bin active region slice (region_id: 0=FCC, 1=CE, ...) */
void s2_calib_synth_pwr(uint8_t out[S2_CALIB_PWR_BYTES], uint32_t region_id);

/* Generate a synthetic 10 KiB rf_nvram.bin payload (flat curves, valid 79-pt gain LUT & 23-pt temp curve) */
void s2_calib_synth_rfnv(uint8_t out[S2_CALIB_RFNV_BYTES]);

/* Generate a synthetic 24 KiB amt.bin payload (bit 7 cal flag set, flat TX/RX trims) */
void s2_calib_synth_amt(uint8_t out[S2_CALIB_AMT_BYTES]);

/* Stage all three synthetic blobs directly into guest SHARERAM (0x73000000 / 0x73002800 / 0x73005000).
 * Returns 0 on success, -1 if guest bus is not initialized or out of range. */
int s2_calib_synth_stage_shm(uint32_t region_id);

#endif /* S2_CALIB_SYNTH_H */
