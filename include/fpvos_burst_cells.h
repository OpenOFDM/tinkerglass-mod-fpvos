/* Where the code words' tables of the wide links (fpvos_burst.h, FPVOS_BURST_PLANES) lie in SHARERAM. The host puts them there, the bridge names them
 * in the DSP's job 3. 20 and 40 MHz have the same ones. 10 MHz has its own, half as many, and both have to be there at once: the modem goes from
 * one width to the other by itself. There is no room for them in one piece, so each rate has a place of its own.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef FPVOS_BURST_CELLS_H
#define FPVOS_BURST_CELLS_H

#include "fpvos_burst.h"
#include "../gen/tg_fpvos_contract.h"

#define FPVOS_BURST_TABLE     (4u * FPVOS_BURST_THIN)   /* bytes, one */

/* So many a rate has: a pair's one, at MCS -1 two */
static inline uint32_t fpvos_burst_cells_n(uint32_t rate, uint32_t link) { return fpvos_burst_pairs(rate, link) * (rate == 6u ? 2u : 1u); }

/* The first one of a rate at 10 MHz */
static inline uint32_t fpvos_burst_cells10(uint32_t rate) {
    return rate == 1u ? (uint32_t)TG_S2DSP_DSP_BURST10_HIGH_BASE
         : rate == 2u ? (uint32_t)TG_S2DSP_DSP_BURST10_HIGH_BASE + 8u * FPVOS_BURST_TABLE
         : rate == 7u ? (uint32_t)TG_S2DSP_DSP_BURST10_TEN_BASE
         : rate == 3u ? (uint32_t)TG_S2DSP_DSP_BURST10_TEN_BASE + 12u * FPVOS_BURST_TABLE
         : rate == 4u ? (uint32_t)TG_S2DSP_DSP_BURST10_FIVE_BASE
         : rate == 5u ? (uint32_t)TG_S2DSP_DSP_BURST10_SLOW_BASE
                      : (uint32_t)TG_S2DSP_DSP_BURST10_SLOW_BASE + 2u * FPVOS_BURST_TABLE;
}

/* A pair's, `link` as in fpvos_burst.h */
static inline uint32_t fpvos_burst_cells_at(uint32_t rate, uint32_t pair, uint32_t link) {
    if (link == 2u) return fpvos_burst_cells10(rate) + pair * (rate == 6u ? 2u : 1u) * FPVOS_BURST_TABLE;
    return (fpvos_burst_high(rate) ? (uint32_t)TG_S2DSP_DSP_BURST_CELLS_BASE : (uint32_t)TG_S2DSP_DSP_BURST_THIN_BASE) + fpvos_burst_cells(rate, pair);
}

/* Is all of this in one of those tables' places? The bridge lets the host write there. */
static inline int fpvos_burst_cells_in(uint32_t addr, uint32_t len) {
    const uint32_t thin = (uint32_t)TG_S2DSP_DSP_BURST_THIN_BASE, all = 4u * FPVOS_BURST_THIN_ALL;
    if (addr >= thin && len <= all && addr - thin <= all - len) return 1; /* (addr + len can go round) */
    for (uint32_t r = 1u; r <= FPVOS_BURST_RATES; r++) {
        const uint32_t at = fpvos_burst_cells10(r), n = fpvos_burst_cells_n(r, 2u) * FPVOS_BURST_TABLE;
        if (addr >= at && len <= n && addr - at <= n - len) return 1;
    }
    return 0;
}

/* They end before what lies behind them */
typedef char fpvos_burst_cells_fit[(uint32_t)TG_S2DSP_DSP_BURST_THIN_BASE + 4u * FPVOS_BURST_THIN_ALL <= (uint32_t)TG_S2DSP_DSP_BURST10_HIGH_BASE &&
                                   (uint32_t)TG_S2DSP_DSP_BURST10_HIGH_BASE + 16u * FPVOS_BURST_TABLE <= (uint32_t)TG_S2DSP_CP_MRC_SHM_BASE &&
                                   (uint32_t)TG_S2DSP_CP_MRC_WBUF_BASE + 0x9000u <= (uint32_t)TG_S2DSP_DSP_BURST10_TEN_BASE &&
                                   (uint32_t)TG_S2DSP_DSP_BURST10_TEN_BASE + 16u * FPVOS_BURST_TABLE <= (uint32_t)TG_S2DSP_CP_MRC_STASH_BASE &&
                                   (uint32_t)TG_S2DSP_DSP_MAPS2_BASE + 4u * 9u * 1152u <= (uint32_t)TG_S2DSP_DSP_BURST10_FIVE_BASE &&
                                   (uint32_t)TG_S2DSP_DSP_BURST10_FIVE_BASE + 4u * FPVOS_BURST_TABLE <= (uint32_t)TG_S2DSP_DSP_IMAGE_BOOT_BASE &&
                                   (uint32_t)TG_S2DSP_CP_MRC_STASH_BASE + 24u * 8192u <= (uint32_t)TG_S2DSP_DSP_BURST10_SLOW_BASE &&
                                   (uint32_t)TG_S2DSP_DSP_BURST10_SLOW_BASE + 4u * FPVOS_BURST_TABLE <= (uint32_t)TG_S2DSP_DSP_BURST_BASE ? 1 : -1];

#endif
