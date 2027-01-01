/* SPDX-License-Identifier: MIT */
/*
 * w3_boot_ipc_test.c — Wave 3 cold-boot integration test for AP + CP + L1C + DSP + sim_usb.
 *
 * Verifies:
 *   - ap_thermal_init() completes SARADC calibration & EOC and publishes TMP1 telemetry
 *   - s2_dwc3_init() enumerates at SuperSpeed (DWC3_SPEED_SUPER == 4)
 *   - L1C publishes PF1L magic, afe_locked == 1, and advancing heartbeat
 *   - CP publishes FPCM magic, ready == 1, boosts clock to 624 MHz, and advances heartbeat
 *   - DSP_CTL kick boots CEVA-XC behavioral model to 5 MHz magic (0x44565046)
 *   - Zero PMU lock violations, zero cold-switch violations, zero bus faults
 *   - Strict determinism across two cold boots with the same seed
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "s2_bus.h"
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
#include "tg_fpvos_contract.h"

#define SARADC_BASE       ((uint32_t)TG_S2DSP_SARADC_BASE)
#define SARADC_CLK_REG    (SARADC_BASE + 0xd0u)
#define SARADC_RT_EXPECT  (0x41000u | ((104000000u / 600000u) - 1u))

#define DSP_CTL_BASE      ((uint32_t)TG_S2DSP_DSP_CTL_BASE)
#define DSP_DMEM_BASE     ((uint32_t)TG_S2DSP_DSP_DMEM_AXI)
#define DSP_MB_MAGIC_ADDR (DSP_DMEM_BASE + 0x100u)
#define DSP_MB_OP_ADDR    (DSP_DMEM_BASE + 0x104u)
#define DSP_MAGIC_5M      ((uint32_t)TG_S2DSP_DSP_MAGIC)

#define DWC3_SPEED_SS     4u
#define TEST_SEED         0x123456789abcdef0ull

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

typedef struct boot_snapshot {
    uint32_t bb28;
    uint32_t l1c_magic;
    uint32_t l1c_afe_locked;
    uint32_t l1c_hb;
    uint32_t l1c_state;
    uint32_t cp_magic;
    uint32_t cp_ready;
    uint32_t cp_hb;
    uint32_t cp_mhz;
    uint32_t temp_magic;
    uint32_t pa0_seq;
    uint32_t pa1_seq;
    uint32_t die_seq;
    int32_t  pa0_c;
    int32_t  pa1_c;
    int32_t  die_d10;
    uint32_t tlm_magic;
    uint32_t tlm_temps_word;
    uint32_t usb_speed;
    uint32_t dsp_magic;
    uint32_t dsp_kicks;
    uint32_t spi_txns;
} boot_snapshot_t;

static bool boot_ready_pred(void *ctx)
{
    (void)ctx;
    struct fpvos_l1c_mbox l1c;
    struct fpvos_cp_ctrl  cp;
    struct fpvos_l1c_temp tp;

    if (s2_bus_read(FPVOS_L1C_MBOX_GLOBAL, &l1c, sizeof(l1c)) != 0) return false;
    if (s2_bus_read(TG_S2DSP_CP_CTRL_GLOBAL, &cp, sizeof(cp)) != 0) return false;
    if (s2_bus_read(FPVOS_L1C_TEMP_GLOBAL, &tp, sizeof(tp)) != 0) return false;

    if (l1c.magic != FPVOS_L1C_MAGIC || l1c.afe_locked != 1u) return false;
    if (cp.magic != FPVOS_CP_MRC_MAGIC || cp.ready != 1u) return false;
    if (tp.magic != FPVOS_L1C_TEMP_MAGIC ||
        tp.pa0_seq == 0u || tp.pa1_seq == 0u || tp.die_seq == 0u) return false;
    if (!sim_usb_is_enumerated()) return false;
    return true;
}

typedef struct cp_hb_ctx {
    uint32_t prev_hb;
} cp_hb_ctx_t;

static bool cp_hb_pred(void *ctx)
{
    const cp_hb_ctx_t *h = (const cp_hb_ctx_t *)ctx;
    uint32_t hb = 0u;
    if (s2_bus_read(TG_S2DSP_CP_CTRL_GLOBAL + offsetof(struct fpvos_cp_ctrl, heartbeat),
                    &hb, sizeof(hb)) != 0) {
        return false;
    }
    return hb > h->prev_hb;
}

static bool dsp_boot_pred(void *ctx)
{
    (void)ctx;
    uint32_t magic = 0u;
    if (s2_bus_read(DSP_MB_MAGIC_ADDR, &magic, sizeof(magic)) != 0) return false;
    return magic == DSP_MAGIC_5M && sim_dsp_is_running();
}

static void run_cold_boot(uint64_t seed, boot_snapshot_t *snap)
{
    sim_sched_cfg_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.board            = S2_BOARD_G3;
    cfg.rx_only          = false;
    cfg.enable_cp        = true;
    cfg.enable_dsp       = true;
    cfg.enable_fast_mode = true;
    cfg.seed             = seed;
    cfg.max_wall_ms      = 10000u;
    cfg.max_bb_ticks     = 0u;
    cfg.yield_nop_stride = 64u;

    CHECK(sim_sched_init(&cfg) == 0);
    CHECK(sim_dsp_init(NULL) == 0);
    CHECK(sim_usb_init() == 0);
    CHECK(sim_ap_start() == 0);

    /* Cold boot runs real s2_dwc3_init() (40+10+10 ms delays) + ap_thermal_init() + EP0 enum. */
    const uint64_t boot_budget = 150u * S2_CLK_BB_TICKS_SF;
    CHECK(sim_sched_run_until(boot_ready_pred, NULL, boot_budget) == 0);

    /* Verify no core or bus faults occurred during cold boot. */
    CHECK(!sim_ap_is_faulted());
    CHECK(!sim_cp_is_faulted());
    CHECK(!sim_l1c_is_faulted());
    CHECK(sim_l1c_is_alive());
    CHECK(sim_cp_is_ready());
    CHECK(!s2_bus_last_fault()->triggered);

    /* Verify SARADC runtime clock configured by ap_thermal_init(). */
    CHECK(s2_mmio_on_read(SARADC_CLK_REG) == SARADC_RT_EXPECT);

    /* Verify USB SuperSpeed enumeration. */
    CHECK(sim_usb_is_enumerated());
    CHECK(sim_usb_last_speed() == DWC3_SPEED_SS);

    /* Verify CP boosted clock to 624 MHz. */
    CHECK(s2_clock_core_mhz(S2_CORE_CP) == S2_CLK_CP_MHZ_624);

    /* Snapshot initial heartbeats, then advance 5 ms virtual and confirm both advance. */
    struct fpvos_l1c_mbox l1c0, l1c1;
    struct fpvos_cp_ctrl  cp0, cp1;
    CHECK(s2_bus_read(FPVOS_L1C_MBOX_GLOBAL, &l1c0, sizeof(l1c0)) == 0);
    CHECK(s2_bus_read(TG_S2DSP_CP_CTRL_GLOBAL, &cp0, sizeof(cp0)) == 0);
    CHECK(l1c0.magic == FPVOS_L1C_MAGIC);
    CHECK(l1c0.afe_locked == 1u);
    CHECK(cp0.magic == FPVOS_CP_MRC_MAGIC);
    CHECK(cp0.ready == 1u);

    CHECK(sim_sched_run_for_bb(5u * S2_CLK_BB_TICKS_SF) == 0);

    CHECK(s2_bus_read(FPVOS_L1C_MBOX_GLOBAL, &l1c1, sizeof(l1c1)) == 0);
    CHECK(s2_bus_read(TG_S2DSP_CP_CTRL_GLOBAL, &cp1, sizeof(cp1)) == 0);
    CHECK(l1c1.heartbeat > l1c0.heartbeat);
    /* cp_fpvos.c increments heartbeat every 0x4000 (16,384) calls to s2_cp_sim_step(). */
    CHECK(cp1.ready == 1u);
    if (cp1.heartbeat == cp0.heartbeat) {
        cp_hb_ctx_t hb_ctx = { cp0.heartbeat };
        CHECK(sim_sched_run_until(cp_hb_pred, &hb_ctx, 20000u * (uint64_t)sim_sched_quantum_bb()) == 0);
        CHECK(s2_bus_read(TG_S2DSP_CP_CTRL_GLOBAL, &cp1, sizeof(cp1)) == 0);
    }
    CHECK(cp1.heartbeat > cp0.heartbeat);

    /* Verify DSP boot via real DSP_CTL MMIO kick (stall=1 -> vector -> unstall -> kick 0x20). */
    s2_mmio_on_write(DSP_CTL_BASE + 0x08u, 1u);
    s2_mmio_on_write(DSP_CTL_BASE + 0x04u, (uint32_t)TG_S2DSP_DSP_IMAGE_BOOT_BASE);
    uint32_t zero = 0u;
    CHECK(s2_bus_write(DSP_MB_MAGIC_ADDR, &zero, sizeof(zero)) == 0);
    CHECK(s2_bus_write(DSP_MB_OP_ADDR, &zero, sizeof(zero)) == 0);
    s2_mmio_on_write(DSP_CTL_BASE + 0x08u, 0u);
    s2_mmio_on_write(DSP_CTL_BASE + 0x0cu, 0x20u);
    CHECK(sim_sched_run_until(dsp_boot_pred, NULL, 5u * S2_CLK_BB_TICKS_SF) == 0);
    CHECK(sim_dsp_is_running());
    CHECK(!sim_dsp_is_burst_mode());

    /* Verify hardware safety & register hygiene invariants. */
    const s2_mmio_stats_t *st = s2_mmio_stats();
    CHECK(st->pmu_lock_violations == 0u);
    CHECK(st->cold_sw_violations == 0u);
    CHECK(st->pmu_rmw_clobbers == 0u);
    CHECK(st->dsp_kicks >= 1u);

    /* Capture snapshot for cross-run determinism verification. */
    struct fpvos_l1c_temp   tp;
    struct fpvos_l1c_tx_tlm tlm;
    uint32_t dsp_magic = 0u;
    CHECK(s2_bus_read(FPVOS_L1C_TEMP_GLOBAL, &tp, sizeof(tp)) == 0);
    CHECK(s2_bus_read(FPVOS_L1C_TX_TLM_GLOBAL, &tlm, sizeof(tlm)) == 0);
    CHECK(s2_bus_read(DSP_MB_MAGIC_ADDR, &dsp_magic, sizeof(dsp_magic)) == 0);

    CHECK(tp.magic == FPVOS_L1C_TEMP_MAGIC);
    CHECK(tp.pa0_seq >= 1u && tp.pa1_seq >= 1u && tp.die_seq >= 1u);
    CHECK(tlm.magic == FPVOS_L1C_TX_TLM_MAGIC);
    CHECK(dsp_magic == DSP_MAGIC_5M);

    memset(snap, 0, sizeof(*snap));
    snap->bb28           = s2_clock_bb28();
    snap->l1c_magic      = l1c1.magic;
    snap->l1c_afe_locked = l1c1.afe_locked;
    snap->l1c_hb         = l1c1.heartbeat;
    snap->l1c_state      = l1c1.state;
    snap->cp_magic       = cp1.magic;
    snap->cp_ready       = cp1.ready;
    snap->cp_hb          = cp1.heartbeat;
    snap->cp_mhz         = s2_clock_core_mhz(S2_CORE_CP);
    snap->temp_magic     = tp.magic;
    snap->pa0_seq        = tp.pa0_seq;
    snap->pa1_seq        = tp.pa1_seq;
    snap->die_seq        = tp.die_seq;
    snap->pa0_c          = tp.pa_ch0_c;
    snap->pa1_c          = tp.pa_ch1_c;
    snap->die_d10        = tp.soc_die_d10;
    snap->tlm_magic      = tlm.magic;
    snap->tlm_temps_word = tlm.temps_word;
    snap->usb_speed      = sim_usb_last_speed();
    snap->dsp_magic      = dsp_magic;
    snap->dsp_kicks      = st->dsp_kicks;
    snap->spi_txns       = st->spi_txns;

    sim_usb_shutdown();
    sim_dsp_shutdown();
    sim_sched_shutdown();
}

int main(void)
{
    boot_snapshot_t run1, run2;

    run_cold_boot(TEST_SEED, &run1);
    run_cold_boot(TEST_SEED, &run2);

    /* Assert bit-identical state across two cold boots with the same seed. */
    if (memcmp(&run1, &run2, sizeof(run1)) != 0) {
        fprintf(stderr,
                "FAIL determinism mismatch:\n"
                "  run1: bb28=0x%08x l1c_hb=%u cp_hb=%u seq=(%u,%u,%u) spi=%u dsp=0x%08x\n"
                "  run2: bb28=0x%08x l1c_hb=%u cp_hb=%u seq=(%u,%u,%u) spi=%u dsp=0x%08x\n",
                run1.bb28, run1.l1c_hb, run1.cp_hb, run1.pa0_seq, run1.pa1_seq, run1.die_seq,
                run1.spi_txns, run1.dsp_magic,
                run2.bb28, run2.l1c_hb, run2.cp_hb, run2.pa0_seq, run2.pa1_seq, run2.die_seq,
                run2.spi_txns, run2.dsp_magic);
        return 1;
    }

    printf("w3_boot_ipc_test: PASS (bb28=0x%08x l1c_hb=%u cp_hb=%u cp=%uMHz usb_speed=%u dsp=0x%08x)\n",
           run1.bb28, run1.l1c_hb, run1.cp_hb, run1.cp_mhz, run1.usb_speed, run1.dsp_magic);
    return 0;
}
