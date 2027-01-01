/* SPDX-License-Identifier: MIT */
/*
 * w4_n3_rxonly_test.c — Wave 4 Goggles N3 (zv300) RX-only safety test.
 *
 * Linked with M7_OBJS_N3RX (FPVOS_SIM_BOARD_N3, FPVOS_SIM_RX_ONLY=1, TG_S2DSP_TX_LIVE=0).
 * Verifies:
 *   - Full AP + CP + L1C + DSP + sim_usb + sim_chan + sim_air boot in RX-only mode
 *   - Tune CH 15 (5839 MHz) via real service/s2_loader.c over sim_usb
 *   - RX sample ingestion via sim_air + sim_chan_push_dl_samples()
 *   - Attempting to arm a live TX scheduler (s2_bridge_sched_config / start) and
 *     L1C TX power init are cleanly rejected
 *   - tx_forbidden_hits == 0 (neither 0x52080000..0x5209ffff nor 0x520b0000..0x520b0fff)
 *   - tx_dac_hits == 0       (neither 0x480580a0..0x480580ac nor 0x48059400..0x480597ff)
 *   - tx_bursts == 0, pmu_lock_violations == 0, cold_sw_violations == 0
 */
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "s2_bus.h"
#include "s2_calib_synth.h"
#include "s2_clock.h"
#include "s2_mmio.h"
#include "sim_air.h"
#include "sim_ap.h"
#include "sim_channel.h"
#include "sim_cp.h"
#include "sim_dsp.h"
#include "sim_l1c.h"
#include "sim_sched.h"
#include "sim_usb.h"

#include "ar8030_tx.h"
#include "fpvos_cp_mrc.h"
#include "fpvos_l1c_lite.h"
#include "fpvos_tx_pwr.h"
#include "fpvos_tx_sched.h"
#include "fpvos_wide.h"
#include "s2_loader.h"
#include "tg_fpvos_contract.h"

#define TEST_SEED        0x4e3352584f4e4c59ull
#define CH15_FREQ_MHZ    5839u
#define CH15_FREQ_KHZ    5839000u
#define CH15_EXPECT_NF   (CH15_FREQ_MHZ - 3186u)
#define RX_PUSH_SAMPLES  11200u
#define N3_TX_NSAMP      20480u
#define N3_TX_BURST_TKS  204800u
#define N3_LAT_TOTAL     ((uint32_t)TG_S2DSP_RFC_START_LATENCY_TICKS)

static ar8030_ci16 g_rx_iq[RX_PUSH_SAMPLES];

static void shutdown_all(void)
{
    sim_sched_set_air_cb(NULL, NULL);
    sim_usb_shutdown();
    sim_dsp_shutdown();
    sim_sched_shutdown();
}

#define CHECK(cond) do { \
    if (!(cond)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        sim_sched_dump_state(); \
        shutdown_all(); \
        exit(1); \
    } \
} while (0)

static bool boot_ready_pred(void *ctx)
{
    (void)ctx;
    struct fpvos_l1c_mbox l1c;
    struct fpvos_cp_ctrl  cp;
    struct fpvos_l1c_temp tp;

    if (s2_bus_read(FPVOS_L1C_MBOX_GLOBAL, &l1c, sizeof(l1c)) != 0) return false;
    if (s2_bus_read(TG_S2DSP_CP_CTRL_GLOBAL, &cp, sizeof(cp)) != 0) return false;
    if (s2_bus_read(FPVOS_L1C_TEMP_GLOBAL, &tp, sizeof(tp)) != 0) return false;

    return l1c.magic == FPVOS_L1C_MAGIC &&
           l1c.afe_locked == 1u &&
           cp.magic == FPVOS_CP_MRC_MAGIC &&
           cp.ready == 1u &&
           tp.magic == FPVOS_L1C_TEMP_MAGIC &&
           tp.pa0_seq != 0u && tp.pa1_seq != 0u && tp.die_seq != 0u &&
           sim_usb_is_enumerated();
}

static void air_sched_tick(uint64_t now_bb64, void *ctx)
{
    (void)ctx;
    sim_air_step(now_bb64);
}

typedef struct l1c_wait_ctx {
    uint32_t seq;
} l1c_wait_ctx_t;

static bool l1c_rsp_pred(void *ctx)
{
    const l1c_wait_ctx_t *w = (const l1c_wait_ctx_t *)ctx;
    uint32_t rsp = 0u;
    if (s2_bus_read(FPVOS_L1C_MBOX_GLOBAL + offsetof(struct fpvos_l1c_mbox, rsp_seq),
                    &rsp, sizeof(rsp)) != 0) {
        return false;
    }
    return rsp == w->seq;
}

int main(void)
{
    /* Sanity-check compile-time N3 RX-only contract override. */
    CHECK(TG_S2DSP_BOARD_N3 == 1);
    CHECK(TG_S2DSP_TX_LIVE == 0);

    sim_sched_cfg_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.board            = S2_BOARD_N3;
    cfg.rx_only          = true;
    cfg.enable_cp        = true;
    cfg.enable_dsp       = true;
    cfg.enable_fast_mode = true;
    cfg.seed             = TEST_SEED;
    cfg.max_wall_ms      = 15000u;
    cfg.max_bb_ticks     = 0u;
    cfg.yield_nop_stride = 64u;

    CHECK(sim_sched_init(&cfg) == 0);
    CHECK(sim_dsp_init(NULL) == 0);
    CHECK(sim_usb_init() == 0);

    sim_rf_params_t rf;
    memset(&rf, 0, sizeof(rf));
    rf.freq_khz        = CH15_FREQ_KHZ;
    rf.noise_floor_dbm = -97.5;
    rf.path_loss_db    = 55.0;
    for (int a = 0; a < 4; a++) rf.rx_ant_gain_db[a] = 0.0;

    CHECK(sim_chan_init(TEST_SEED, S2_BOARD_N3, &rf) == 0);

    sim_air_cfg_t air_cfg;
    memset(&air_cfg, 0, sizeof(air_cfg));
    air_cfg.air_addr[0]          = 0x11u;
    air_cfg.air_addr[1]          = 0x22u;
    air_cfg.air_addr[2]          = 0x33u;
    air_cfg.air_addr[3]          = 0x0fu;
    air_cfg.init_channel         = 15u;
    air_cfg.init_width_mhz       = 5u;
    air_cfg.init_mcs             = 6;
    air_cfg.tx_power_dbm         = 14;
    air_cfg.pairing_mode         = true;
    air_cfg.armed                = true;
    air_cfg.enable_video_pattern = true;
    air_cfg.ul_loss_timeout_ms   = 1000u;
    CHECK(sim_air_init(&air_cfg, &rf) == 0);

    sim_sched_set_air_cb(air_sched_tick, NULL);
    CHECK(sim_ap_start() == 0);
    CHECK(sim_sched_run_until(boot_ready_pred, NULL, 150u * S2_CLK_BB_TICKS_SF) == 0);
    CHECK(!sim_ap_is_faulted());
    CHECK(!sim_cp_is_faulted());
    CHECK(!sim_l1c_is_faulted());
    CHECK(sim_l1c_is_alive());

    /* Verify cold boot touched zero TX / TXDFE / TXBRP / AFE_TX registers. */
    const s2_mmio_stats_t *st = s2_mmio_stats();
    CHECK(st->tx_forbidden_hits == 0u);
    CHECK(st->tx_dac_hits == 0u);

    /* Tune CH 15 (5839 MHz) through real service/s2_loader.c over sim_usb. */
    s2_rx_stats rxs;
    memset(&rxs, 0, sizeof(rxs));
    CHECK(s2_bridge_tune_5g(CH15_FREQ_MHZ, 0u, &rxs, 5000) == 0);
    CHECK((rxs.cur_nf & 0xffffu) == CH15_EXPECT_NF);

    /* Push synthetic RX samples through sim_chan and run sim_air across multiple TDD cycles. */
    for (uint32_t i = 0u; i < RX_PUSH_SAMPLES; i++) {
        double ph = 2.0 * 3.14159265358979323846 * (double)(i % 64u) / 64.0;
        g_rx_iq[i].i = (int16_t)lround(400.0 * cos(ph));
        g_rx_iq[i].q = (int16_t)lround(400.0 * sin(ph));
    }
    sim_chan_push_dl_samples(s2_clock_bb_ticks64(), RX_PUSH_SAMPLES,
                             11200000u, g_rx_iq, 11200000u, true, false);
    CHECK(sim_sched_run_for_bb(25u * S2_CLK_BB_TICKS_SF) == 0);
    CHECK(sim_air_stats()->dl_bursts_tx > 0u);

    /* Build a structurally valid live N3 TX scheduler request so rejection is solely TX_LIVE=0. */
    CHECK(s2_calib_synth_stage_shm(FPVOS_TX_REGION_CE) == 0);

    ar8030_s2_rfc_tx_fe_opts fe;
    memset(&fe, 0, sizeof(fe));
    fe.fem_bank1_en = 1u;
    fe.fem_bank1_tx = (uint8_t)TG_S2DSP_FEM_5G_TX;
    fe.fem_bank1_rx = (uint8_t)TG_S2DSP_FEM_5G_RX;
    fe.fem_bank2_en = 0u;
    fe.tx_off_first = 1u;

    ar8030_s2_rfc_tx_prog prog;
    memset(&prog, 0, sizeof(prog));
    CHECK(ar8030_s2_build_rfc_tx_prog_ex((uint8_t)TG_S2DSP_RFIC_TX_5G_SPI_PORT, 1u,
                                         0x08u, 0x20u, N3_TX_BURST_TKS, &fe, &prog) == 0);

    uint32_t td0[AR8030_S2_TXDFE_DESC_WORDS];
    uint32_t td1[AR8030_S2_TXDFE_DESC_WORDS];
    CHECK(ar8030_s2_build_txdfe_desc(S2_TX_SLOT0, N3_TX_NSAMP, 1u, td0) == 0);
    CHECK(ar8030_s2_build_txdfe_desc(S2_TX_SLOT1, N3_TX_NSAMP, 2u, td1) == 0);

    fpvos_wide_shape ws5;
    CHECK(fpvos_wide_shape_of(5u, &ws5) == 0);

    s2_sched_cfg scfg;
    memset(&scfg, 0, sizeof(scfg));
    scfg.flags         = S2_SCHED_F_LIVE | S2_SCHED_F_WAIT;
    scfg.period_q8     = ws5.period_q8;
    scfg.lat_total     = N3_LAT_TOTAL;
    scfg.burst_ticks   = N3_TX_BURST_TKS;
    scfg.spi_words     = prog.spi_words;
    scfg.spi_cnt       = prog.spi_count;
    scfg.desc_words    = prog.desc_words;
    scfg.desc_cnt      = prog.desc_count;
    scfg.slot_addr[0]  = S2_TX_SLOT0;
    scfg.slot_addr[1]  = S2_TX_SLOT1;
    scfg.slot_nsamp[0] = N3_TX_NSAMP;
    scfg.slot_nsamp[1] = N3_TX_NSAMP;
    scfg.txdfe[0]      = td0;
    scfg.txdfe[1]      = td1;

    s2_sched_tlm tlm;
    memset(&tlm, 0, sizeof(tlm));
    int cfg_rc = s2_bridge_sched_config(&scfg, &tlm, 5000);
    CHECK(cfg_rc != 0); /* Live TX MUST be rejected on N3 RX-only (0xe000002b). */

    /* Also attempt sched_start and run 15 ms: stubbed L1C must never enable/fire TX. */
    uint32_t anchor = (fpvos_sched_lin(s2_clock_bb28()) + 400000u) % FPVOS_SCHED_WRAP;
    memset(&tlm, 0, sizeof(tlm));
    (void)s2_bridge_sched_start(anchor, 0u, 0u, &tlm, 5000);
    CHECK(sim_sched_run_for_bb(15u * S2_CLK_BB_TICKS_SF) == 0);
    CHECK(s2_bridge_sched_stop(&tlm, 5000) == 0);
    CHECK(tlm.fires == 0u);
    CHECK(tlm.done == 0u);

    /* Direct L1C RPC for TX_PWR_INIT must be rejected when RF_TX_BUILT == 0. */
    struct fpvos_l1c_mbox mb;
    CHECK(s2_bus_read(FPVOS_L1C_MBOX_GLOBAL, &mb, sizeof(mb)) == 0);
    uint32_t seq = mb.req_seq + 1u;
    if (seq == 0u) seq = 1u;
    uint32_t op = FPVOS_L1C_CMD_TX_PWR_INIT;
    uint32_t args[3] = { FPVOS_TX_REGION_CE, 25u, 0u };
    CHECK(s2_bus_write(FPVOS_L1C_MBOX_GLOBAL + offsetof(struct fpvos_l1c_mbox, req_op), &op, sizeof(op)) == 0);
    CHECK(s2_bus_write(FPVOS_L1C_MBOX_GLOBAL + offsetof(struct fpvos_l1c_mbox, req_args), args, sizeof(args)) == 0);
    CHECK(s2_bus_write(FPVOS_L1C_MBOX_GLOBAL + offsetof(struct fpvos_l1c_mbox, req_seq), &seq, sizeof(seq)) == 0);
    l1c_wait_ctx_t lw = { seq };
    CHECK(sim_sched_run_until(l1c_rsp_pred, &lw, 10u * S2_CLK_BB_TICKS_SF) == 0);
    CHECK(s2_bus_read(FPVOS_L1C_MBOX_GLOBAL, &mb, sizeof(mb)) == 0);
    CHECK(mb.rsp_status != FPVOS_L1C_OK);

    /* Final strict RX-only hardware safety assertions. */
    st = s2_mmio_stats();
    CHECK(st->tx_forbidden_hits == 0u);
    CHECK(st->tx_dac_hits == 0u);
    CHECK(st->tx_bursts == 0u);
    CHECK(st->pmu_lock_violations == 0u);
    CHECK(st->cold_sw_violations == 0u);
    CHECK(!s2_bus_last_fault()->triggered);
    CHECK(!sim_ap_is_faulted());
    CHECK(!sim_cp_is_faulted());
    CHECK(!sim_l1c_is_faulted());

    shutdown_all();
    printf("w4_n3_rxonly_test: PASS (N3 zv300 rx_only: tx_forb=0 tx_dac=0 tx_bursts=0 live_tx_rejected=1 dl_bursts=%u)\n",
           sim_air_stats()->dl_bursts_tx);
    return 0;
}
