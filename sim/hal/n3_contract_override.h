/* SPDX-License-Identifier: MIT */
/*
 * n3_contract_override.h — Force-included override targeting DJI Goggles N3 (zv300)
 * for host co-simulation, with optional FPVOS_SIM_RX_ONLY=1 override.
 *
 * Includes the checked-in Goggles 3 (zv902) contract first so its include guard
 * blocks later relative includes of "../../gen/tg_fpvos_contract.h", then redefines
 * the zv300-varying s2dsp macros from sim/DESIGN.md section 2.3.
 */
#ifndef S2_N3_CONTRACT_OVERRIDE_H
#define S2_N3_CONTRACT_OVERRIDE_H

#include "../../gen/tg_fpvos_contract.h"

#undef TG_S2DSP_BOARD_N3
#define TG_S2DSP_BOARD_N3 1

#undef TG_S2DSP_RFIC_RX_5G_SPI_PORT
#define TG_S2DSP_RFIC_RX_5G_SPI_PORT 1

#undef TG_S2DSP_TX_LIVE
#if defined(FPVOS_SIM_RX_ONLY) && (FPVOS_SIM_RX_ONLY != 0)
#define TG_S2DSP_TX_LIVE 0
#else
#define TG_S2DSP_TX_LIVE 1
#endif

#undef TG_S2DSP_FEM_5G_TX
#define TG_S2DSP_FEM_5G_TX 20

#undef TG_S2DSP_FEM_5G_TX_CH1
#define TG_S2DSP_FEM_5G_TX_CH1 160

#undef TG_S2DSP_FEM_5G_TX_BOTH
#define TG_S2DSP_FEM_5G_TX_BOTH 180

#undef TG_S2DSP_TXDFE_5G_LANE
#define TG_S2DSP_TXDFE_5G_LANE 0

#undef TG_S2DSP_TXDFE_5G_MMIO
#define TG_S2DSP_TXDFE_5G_MMIO 0x52081000u

#undef TG_S2DSP_AFE_TX_5G_MMIO
#define TG_S2DSP_AFE_TX_5G_MMIO 0x48059400u

#undef TG_S2DSP_LK_QUIET_MS
#define TG_S2DSP_LK_QUIET_MS 3

#endif /* S2_N3_CONTRACT_OVERRIDE_H */
