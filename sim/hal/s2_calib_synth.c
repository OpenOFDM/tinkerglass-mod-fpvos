/* SPDX-License-Identifier: MIT */
/*
 * s2_calib_synth.c — Purely synthetic clean-room calibration blob generators.
 *
 * Generates structurally valid pwr.bin region slice (8 KiB), rf_nvram.bin (10 KiB),
 * and amt.bin (24 KiB) matching include/fpvos_tx_pwr.h and include/fpvos_l1c_lite.h
 * using flat synthetic curves and CRC-16/CCITT-FALSE headers. Zero vendor data.
 */
#include "s2_calib_synth.h"
#include "s2_bus.h"

#include "../../include/fpvos_tx_pwr.h"

#include <string.h>

static void wr16le(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)((v >> 8) & 0xffu);
}

static void wr32le(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)((v >> 8) & 0xffu);
    p[2] = (uint8_t)((v >> 16) & 0xffu);
    p[3] = (uint8_t)((v >> 24) & 0xffu);
}

uint16_t s2_calib_crc16(const uint8_t *data, uint32_t len)
{
    uint16_t crc = 0xffffu;
    for (uint32_t i = 0u; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (uint32_t b = 0u; b < 8u; b++) {
            if (crc & 0x8000u) crc = (uint16_t)((crc << 1) ^ 0x1021u);
            else               crc = (uint16_t)(crc << 1);
        }
    }
    return crc;
}

void s2_calib_synth_pwr(uint8_t out[S2_CALIB_PWR_BYTES], uint32_t region_id)
{
    memset(out, 0, S2_CALIB_PWR_BYTES);

    /* Synthetic flat regulatory ceiling (0.5 dB units): FCC=+20.0 dBm, CE/other=+12.5 dBm */
    int8_t ceil_hdb = (region_id == FPVOS_TX_REGION_FCC) ? 40 : 25;

    for (uint32_t mode = 0u; mode < 10u; mode++) {
        int8_t val = (mode == 2u && region_id == FPVOS_TX_REGION_FCC) ? 25 : ceil_hdb;
        memset(out + FPVOS_TX_PWR_B3_OFF + mode * 255u, (uint8_t)val, 255u);
        memset(out + FPVOS_TX_PWR_B4_OFF + mode * 150u, (uint8_t)val, 150u);
        memset(out + FPVOS_TX_PWR_B5_OFF + mode * 50u,  (uint8_t)val, 50u);
    }

    /* Clean-room synthetic header ("SPWR", version 1, region_id, CRC-16 over body) */
    out[0] = 'S'; out[1] = 'P'; out[2] = 'W'; out[3] = 'R';
    out[4] = 1u;
    out[5] = (uint8_t)(region_id & 0xffu);
    wr16le(out + 6u, s2_calib_crc16(out + 8u, S2_CALIB_PWR_BYTES - 8u));
}

void s2_calib_synth_rfnv(uint8_t out[S2_CALIB_RFNV_BYTES])
{
    memset(out, 0, S2_CALIB_RFNV_BYTES);

    /* Populate Bands 3, 4, and 5 with flat synthetic offsets, monotonic gain LUT, and temp curve */
    for (uint32_t band = 3u; band <= 5u; band++) {
        /* Antenna path offsets = 0 (0.25 dB units) */
        memset(out + FPVOS_TX_RFNV_ANT_OFF + band * 8u, 0, 8u);

        /* 79-entry TX gain LUT: idx 0 = 0xe0 (shift 0) .. idx 78 = 0x18 (shift 2) */
        uint8_t *gtbl = out + FPVOS_TX_RFNV_GAIN_TBL + band * 0x13cu;
        for (uint32_t i = 0u; i < 79u; i++) {
            uint32_t rfic_g = 0xe0u - (i * (0xe0u - 0x18u) + 39u) / 78u;
            uint32_t shift  = (i >= 68u) ? 2u : ((i >= 58u) ? 1u : 0u);
            wr32le(gtbl + i * 4u, (shift << 28) | rfic_g);
        }

        /* 23-point flat thermal delta curve (-50..+82 C, 6 C step, 0.0 dB delta) */
        out[FPVOS_TX_RFNV_TEMP_EN + band] = 1u;
        uint8_t *curve = out + FPVOS_TX_RFNV_TEMP_CURVE + band * 46u;
        for (uint32_t i = 0u; i < 23u; i++) {
            int8_t tc = (int8_t)(-50 + (int32_t)(i * 6u));
            curve[i * 2u]      = (uint8_t)tc;
            curve[i * 2u + 1u] = 0u;
        }
    }

    /* Clean-room synthetic header ("SRNV", version 1, CRC-16 over body) */
    out[0] = 'S'; out[1] = 'R'; out[2] = 'N'; out[3] = 'V';
    out[4] = 1u;
    out[5] = 0u;
    wr16le(out + 6u, s2_calib_crc16(out + 8u, S2_CALIB_RFNV_BYTES - 8u));
}

void s2_calib_synth_amt(uint8_t out[S2_CALIB_AMT_BYTES])
{
    memset(out, 0, S2_CALIB_AMT_BYTES);

    /* Bit 7 = factory-calibrated flag */
    out[FPVOS_TX_AMT_FLAGS_OFF] = 0x80u;

    /* TX step (2 MHz) and calibration temp (25 C, enabled) for Bands 3..5, ants 0..3 */
    for (uint32_t band = 3u; band <= 5u; band++) {
        for (uint32_t a = 0u; a < 4u; a++) {
            out[FPVOS_TX_AMT_STEP_BASE + band * 8u + a] = 2u;
            out[FPVOS_TX_AMT_TEMP_BASE + band * 16u + a * 2u]      = 25u;
            out[FPVOS_TX_AMT_TEMP_BASE + band * 16u + a * 2u + 1u] = 1u;
        }
    }

    /* RX Band-4 flatness trim step (10 MHz) for all 6 antennas (LNA on/bypass trim pairs stay 0) */
    for (uint32_t a = 0u; a < 6u; a++) {
        out[0x007cu + a] = 10u;
    }

    /* Clean-room synthetic header ("SAMT", version 1, CRC-16 over body) */
    out[0] = 'S'; out[1] = 'A'; out[2] = 'M'; out[3] = 'T';
    out[4] = 1u;
    out[5] = 0u;
    wr16le(out + 6u, s2_calib_crc16(out + 8u, S2_CALIB_AMT_BYTES - 8u));
}

int s2_calib_synth_stage_shm(uint32_t region_id)
{
    uint8_t pwr[S2_CALIB_PWR_BYTES];
    uint8_t rfnv[S2_CALIB_RFNV_BYTES];
    uint8_t amt[S2_CALIB_AMT_BYTES];

    s2_calib_synth_pwr(pwr, region_id);
    s2_calib_synth_rfnv(rfnv);
    s2_calib_synth_amt(amt);

    if (s2_bus_write(FPVOS_TX_PWR_TABLE_ADDR, pwr, sizeof(pwr)) != 0) return -1;
    if (s2_bus_write(FPVOS_TX_RF_NVRAM_ADDR, rfnv, sizeof(rfnv)) != 0) return -1;
    if (s2_bus_write(FPVOS_TX_AMT_TABLE_ADDR, amt, sizeof(amt)) != 0) return -1;
    return 0;
}
