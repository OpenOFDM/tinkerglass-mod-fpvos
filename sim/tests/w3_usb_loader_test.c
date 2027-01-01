/* SPDX-License-Identifier: MIT */
/*
 * w3_usb_loader_test.c — Wave 3 test exercising real service/s2_loader.c (-DFPVOS_SIM_USB)
 * over sim_usb into live simulated AP + CP + L1C + DSP.
 *
 * Verifies:
 *   - 4 KiB byte-exact s2_bridge_write_shm() + s2_bridge_read_shm() round-trip
 *   - s2_bridge_tune_5g(5839, ...)
 *   - s2_bridge_tx_info(), s2_bridge_tx_pwr_stage_region(),
 *     s2_bridge_tx_pwr_init(), s2_bridge_tx_pwr_query()
 *   - s2_bridge_dsp_image() + s2_bridge_dsp_status()
 *   - Fault injection: inject_zlp_every_n = 2 (bridge_xfer_ex skips ZLPs cleanly)
 *   - Fault injection: force_hs_speed = 1 (512 B MPS High-Speed fallback)
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "s2_bus.h"
#include "s2_calib_synth.h"
#include "s2_clock.h"
#include "s2_mmio.h"
#include "sim_ap.h"
#include "sim_cp.h"
#include "sim_dsp.h"
#include "sim_l1c.h"
#include "sim_sched.h"
#include "sim_usb.h"

#include "fpvos_cp_mrc.h"
#include "fpvos_l1c_lite.h"
#include "fpvos_tx_pwr.h"
#include "s2_loader.h"
#include "tg_fpvos_contract.h"

#define DWC3_SPEED_HIGH   0u
#define DWC3_SPEED_SUPER  4u
#define TEST_SEED         0x2026123100000003ull
#define SCRATCH_SHM_ADDR  ((uint32_t)TG_S2DSP_DSP_MAPS2_BASE) /* 0x73140000, in WRSHM allowlist */
#define SCRATCH_SHM_LEN   4096u
#define TUNE_FREQ_MHZ     5839u
#define TUNE_EXPECT_NF    (TUNE_FREQ_MHZ - 3186u)
#define L1C_SEARCH_HOLD   0xe11ae11bu

#define CHECK(cond) do { \
    if (!(cond)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        sim_sched_dump_state(); \
        sim_usb_shutdown(); \
        sim_dsp_shutdown(); \
        sim_sched_shutdown(); \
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

static void start_sim(uint32_t expected_speed, bool force_hs)
{
    sim_sched_cfg_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.board            = S2_BOARD_G3;
    cfg.rx_only          = false;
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
    if (force_hs) {
        sim_usb_faults_t hs;
        memset(&hs, 0, sizeof(hs));
        hs.force_hs_speed = 1u;
        sim_usb_set_faults(&hs);
    }
    CHECK(sim_ap_start() == 0);
    CHECK(sim_sched_run_until(boot_ready_pred, NULL, 150u * S2_CLK_BB_TICKS_SF) == 0);
    CHECK(sim_usb_is_enumerated());
    CHECK(sim_usb_last_speed() == expected_speed);
}

static void fill_pattern(uint8_t *buf, size_t len, uint32_t seed)
{
    uint32_t x = seed;
    for (size_t i = 0u; i < len; i++) {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        buf[i] = (uint8_t)(x & 0xffu);
    }
}

static void test_shm_roundtrip(uint32_t seed, const char *label)
{
    uint8_t tx[SCRATCH_SHM_LEN];
    uint8_t rx[SCRATCH_SHM_LEN];
    fill_pattern(tx, sizeof(tx), seed);
    memset(rx, 0xaa, sizeof(rx));

    CHECK(s2_bridge_write_shm(SCRATCH_SHM_ADDR, tx, sizeof(tx), 5000) == 0);
    CHECK(s2_bridge_read_shm(SCRATCH_SHM_ADDR, rx, sizeof(rx), 5000) == 0);
    if (memcmp(tx, rx, sizeof(tx)) != 0) {
        fprintf(stderr, "FAIL %s: 4 KiB SHM round-trip mismatch\n", label);
        sim_usb_shutdown();
        sim_dsp_shutdown();
        sim_sched_shutdown();
        exit(1);
    }
}

static void test_superspeed_suite(void)
{
    start_sim(DWC3_SPEED_SUPER, false);

    /* 1. 4 KiB SHARERAM write/read round-trip (byte-exact). */
    test_shm_roundtrip(0x13572468u, "ss_shm");

    /* 2. Tune 5G to CH 15 (5839 MHz). */
    s2_rx_stats rxs;
    memset(&rxs, 0, sizeof(rxs));
    CHECK(s2_bridge_tune_5g(TUNE_FREQ_MHZ, 0u, &rxs, 5000) == 0);
    CHECK((rxs.cur_nf & 0xffffu) == TUNE_EXPECT_NF);
    CHECK(rxs.search_br == L1C_SEARCH_HOLD);

    /* 3. TX info + synthetic calibration staging over USB WRSHM + tx_pwr init/query. */
    s2_tx_info txi;
    memset(&txi, 0, sizeof(txi));
    CHECK(s2_bridge_tx_info(&txi, 5000) == 0);
    CHECK(txi.tx_buf_base == S2_TX_BUF_BASE);
    CHECK(txi.tx_buf_max_bytes == S2_TX_MAX_SAMPLES * 4u);

    /* Stage synthetic rf_nvram.bin and amt.bin; clear pwr.bin so stage_region proves USB write. */
    CHECK(s2_calib_synth_stage_shm(FPVOS_TX_REGION_CE) == 0);
    s2_bus_zero((uint32_t)TG_S2DSP_PWR_TABLE_SHM_BASE, FPVOS_TX_PWR_BLOCK_BYTES);
    CHECK(s2_bridge_tx_pwr_stage_region(FPVOS_TX_REGION_CE, 5000) == 0);

    uint8_t expect_pwr[S2_CALIB_PWR_BYTES];
    uint8_t got_pwr[S2_CALIB_PWR_BYTES];
    s2_calib_synth_pwr(expect_pwr, FPVOS_TX_REGION_CE);
    CHECK(s2_bridge_read_shm((uint32_t)TG_S2DSP_PWR_TABLE_SHM_BASE, got_pwr, 4096u, 5000) == 0);
    CHECK(s2_bridge_read_shm((uint32_t)TG_S2DSP_PWR_TABLE_SHM_BASE + 4096u, got_pwr + 4096u, 4096u, 5000) == 0);
    CHECK(memcmp(expect_pwr, got_pwr, sizeof(expect_pwr)) == 0);

    struct fpvos_l1c_tx_tlm tlm_init, tlm_query;
    memset(&tlm_init, 0, sizeof(tlm_init));
    memset(&tlm_query, 0, sizeof(tlm_query));
    CHECK(s2_bridge_tx_pwr_init(FPVOS_TX_REGION_CE, 25, &tlm_init, 5000) == 0);
    CHECK(tlm_init.magic == FPVOS_L1C_TX_TLM_MAGIC);
    CHECK(tlm_init.valid_mask == 0x7u);
    CHECK(tlm_init.region_id == FPVOS_TX_REGION_CE);
    CHECK(tlm_init.user_cap_hdb == 25);

    CHECK(s2_bridge_tx_pwr_query(&tlm_query, 5000) == 0);
    CHECK(tlm_query.magic == FPVOS_L1C_TX_TLM_MAGIC);
    CHECK(tlm_query.valid_mask == 0x7u);
    CHECK(tlm_query.region_id == FPVOS_TX_REGION_CE);
    CHECK(tlm_query.user_cap_hdb == 25);

    /* 4. Stage synthetic clean-room DSP boot/image stub via s2_bridge_dsp_image + check status. */
    uint8_t boot_stub[256];
    uint8_t img_stub[1024];
    fill_pattern(boot_stub, sizeof(boot_stub), 0x424f4f54u);
    fill_pattern(img_stub, sizeof(img_stub), 0x44535035u);
    CHECK(s2_bridge_dsp_image(boot_stub, sizeof(boot_stub), img_stub, sizeof(img_stub)) == 0);

    uint32_t dsts[16];
    memset(dsts, 0, sizeof(dsts));
    CHECK(s2_bridge_dsp_status(dsts, 5000) == 0);
    CHECK((dsts[0] & 3u) == 1u); /* DSP_ARMED */

    /* 5. Fault injection: inject_zlp_every_n = 2 (bridge_xfer_ex skips ZLPs cleanly). */
    sim_usb_faults_t zlp;
    memset(&zlp, 0, sizeof(zlp));
    zlp.inject_zlp_every_n = 2u;
    sim_usb_set_faults(&zlp);

    test_shm_roundtrip(0xdeadbeefu, "zlp_shm");
    memset(&txi, 0, sizeof(txi));
    CHECK(s2_bridge_tx_info(&txi, 5000) == 0);
    CHECK(txi.tx_buf_base == S2_TX_BUF_BASE);
    memset(&tlm_query, 0, sizeof(tlm_query));
    CHECK(s2_bridge_tx_pwr_query(&tlm_query, 5000) == 0);
    CHECK(tlm_query.magic == FPVOS_L1C_TX_TLM_MAGIC);

    /* Clear faults before teardown. */
    sim_usb_faults_t clear_f;
    memset(&clear_f, 0, sizeof(clear_f));
    sim_usb_set_faults(&clear_f);

    const s2_mmio_stats_t *st = s2_mmio_stats();
    CHECK(st->pmu_lock_violations == 0u);
    CHECK(st->cold_sw_violations == 0u);
    CHECK(!s2_bus_last_fault()->triggered);

    sim_usb_shutdown();
    sim_dsp_shutdown();
    sim_sched_shutdown();
}

static void test_highspeed_fallback(void)
{
    /* Fault injection: force_hs_speed = 1 (512 B MPS High-Speed fallback). */
    start_sim(DWC3_SPEED_HIGH, true);

    test_shm_roundtrip(0x98765432u, "hs_shm");

    s2_tx_info txi;
    memset(&txi, 0, sizeof(txi));
    CHECK(s2_bridge_tx_info(&txi, 5000) == 0);
    CHECK(txi.tx_buf_base == S2_TX_BUF_BASE);

    uint32_t dsts[16];
    memset(dsts, 0, sizeof(dsts));
    CHECK(s2_bridge_dsp_status(dsts, 5000) == 0);

    const s2_mmio_stats_t *st = s2_mmio_stats();
    CHECK(st->pmu_lock_violations == 0u);
    CHECK(st->cold_sw_violations == 0u);
    CHECK(!s2_bus_last_fault()->triggered);

    sim_usb_shutdown();
    sim_dsp_shutdown();
    sim_sched_shutdown();
}

int main(void)
{
    test_superspeed_suite();
    test_highspeed_fallback();

    printf("w3_usb_loader_test: PASS (SS + 4KiB SHM + tune5839 + tx_pwr + dsp_image + ZLP + HS512)\n");
    return 0;
}
