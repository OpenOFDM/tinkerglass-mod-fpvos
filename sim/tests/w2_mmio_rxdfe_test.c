/*
 * w2_mmio_rxdfe_test.c — Wave 2 HAL MMIO, RFIC SPI, SARADC, BB_TIMER_0,
 * Door 2, DUMP_DMA, RX-only safety guard, MDM_SEQ0 cold-switch, and DWC3 tests.
 */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "s2_bus.h"
#include "s2_clock.h"
#include "s2_mmio.h"
#include "fpvos_l1c_lite.h"
#include "fpvos_thermal.h"
#include "fpvos_tx_sched.h"

#define SPI0_BASE         0x52008800u
#define SPI1_BASE         0x52009000u
#define SPI_CFG_WRITE     0x00000780u
#define SPI_CFG_READ      0x00c00781u
#define SPI_WRITE_DONE    (1u << 1)
#define SPI_READ_DONE     (1u << 2)

#define RF_GPIO_BANK1     0x5200c814u
#define RF_GPIO_BANK2     0x5200c818u

#define SYSREG_BASE       0x48040000u
#define SARADC_BASE       0x48046000u
#define SARADC_EOC_EXT    (1u << 24)
#define SARADC_EOC_TSEN   0x000f0000u

#define PMU_BASE          0x40004000u
#define PMU_UNLOCK_MAGIC  0x00736867u

#define BB_TIMER_0        0x52000028u
#define BB_TIMER_0_CYCLE  0x5200002cu
#define BB_TIMER_0_LATCH  0x52000130u

#define DOOR2_BASE        0x52110000u
#define DOOR2_WR_CNT      0x521100e4u
#define DUMP_DMA_BASE     0x50020000u

#define MDM_SEQ0_CTRL     0x52000800u
#define MDM_SEQ0_RAM      0x5200d000u

#define DWC3_BASE         0x49000000u
#define DWC3_GSNPSID      (DWC3_BASE + 0xc120u)
#define DWC3_DCTL         (DWC3_BASE + 0xc704u)
#define DWC3_DSTS         (DWC3_BASE + 0xc70cu)
#define DWC3_DALEPENA     (DWC3_BASE + 0xc720u)
#define DWC3_DEPCMD(ep)   (DWC3_BASE + 0xc800u + ((uint32_t)(ep) << 4) + 0x0cu)
#define DWC3_DEPCMD_STARTTRANSFER 6u
#define DWC3_DEPCMD_CMDACT        (1u << 10)

#define DSP_CTL_BASE      0x500d0000u

#define CHECK(cond) do { \
    if (!(cond)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        exit(1); \
    } \
} while (0)

static int g_seq0_cb_calls;
static uint32_t g_seq0_last_n_ram;
static int g_dwc3_cb_calls;
static uint32_t g_dwc3_last_addr;
static uint32_t g_dwc3_last_val;
static int g_dsp_kick_calls;
static uint32_t g_dsp_last_vec;

static void on_seq0_fire(const uint32_t *seq_ram, uint32_t n_ram,
                         const uint32_t *spi_fifo, uint32_t n_spi, void *ctx)
{
    (void)seq_ram;
    (void)spi_fifo;
    (void)n_spi;
    (void)ctx;
    g_seq0_cb_calls++;
    g_seq0_last_n_ram = n_ram;
}

static void on_dwc3_write(uint32_t reg_addr, uint32_t val, void *ctx)
{
    (void)ctx;
    g_dwc3_cb_calls++;
    g_dwc3_last_addr = reg_addr;
    g_dwc3_last_val = val;
}

static void on_dsp_kick(uint32_t boot_vec, void *ctx)
{
    (void)ctx;
    g_dsp_kick_calls++;
    g_dsp_last_vec = boot_vec;
}

static void reset_g3(bool rx_only)
{
    CHECK(s2_bus_init(S2_BOARD_G3, rx_only) == 0);
    s2_clock_init(1000u);
    s2_mmio_init(S2_BOARD_G3, rx_only);
    s2_mmio_clear_traces();
    s2_bus_set_current_core(S2_CORE_L1C);
    s2_bus_set_strict_unmapped(true);
}

static void spi_write_nopoll_barrier(uint32_t spi_base, uint32_t ctrl,
                                     uint8_t reg, uint8_t val)
{
    *s2_bus_reg32_ptr(spi_base + 0x10u) = SPI_CFG_WRITE;
    *s2_bus_reg32_ptr(spi_base + 0x14u) = ((uint32_t)reg << 8) | val;
    *s2_bus_reg32_ptr(spi_base + 0x1cu) = ctrl | 1u;
    /* Deliberately NO cm7_dsb() before polling +0x44u (matches rfic.c:454-488). */
    uint32_t st = *s2_bus_reg32_ptr(spi_base + 0x44u);
    CHECK((st & SPI_WRITE_DONE) != 0u);
    *s2_bus_reg32_ptr(spi_base + 0x1cu) = ctrl;
    *s2_bus_reg32_ptr(spi_base + 0x50u) = SPI_WRITE_DONE;
}

static uint8_t spi_read_nopoll_barrier(uint32_t spi_base, uint32_t ctrl, uint8_t reg)
{
    *s2_bus_reg32_ptr(spi_base + 0x10u) = SPI_CFG_READ;
    *s2_bus_reg32_ptr(spi_base + 0x14u) = 0x8000u | ((uint32_t)reg << 8);
    *s2_bus_reg32_ptr(spi_base + 0x1cu) = ctrl | 1u;
    /* Deliberately NO cm7_dsb() before polling +0x44u. */
    uint32_t st = *s2_bus_reg32_ptr(spi_base + 0x44u);
    CHECK((st & SPI_READ_DONE) != 0u);
    *s2_bus_reg32_ptr(spi_base + 0x1cu) = ctrl;
    uint8_t v = *s2_bus_reg8_ptr(spi_base + 0x18u);
    *s2_bus_reg32_ptr(spi_base + 0x50u) = SPI_READ_DONE;
    *s2_bus_reg32_ptr(spi_base + 0x10u) = SPI_CFG_WRITE;
    return v;
}

static void test_subword_offset_preservation(void)
{
    reset_g3(false);
    s2_bus_set_current_core(S2_CORE_AP);
    uint32_t a = 0x60200300u;
    *s2_bus_reg32_ptr(a) = 0xa1b2c3d4u;
    CHECK(*s2_bus_reg8_ptr(a + 0u) == 0xd4u);
    CHECK(*s2_bus_reg8_ptr(a + 1u) == 0xc3u);
    CHECK(*s2_bus_reg8_ptr(a + 2u) == 0xb2u);
    CHECK(*s2_bus_reg8_ptr(a + 3u) == 0xa1u);
    CHECK(*s2_bus_reg16_ptr(a + 0u) == 0xc3d4u);
    CHECK(*s2_bus_reg16_ptr(a + 2u) == 0xa1b2u);
    *s2_bus_reg8_ptr(a + 2u) = 0x55u;
    CHECK(*s2_bus_reg32_ptr(a) == 0xa155c3d4u);
    s2_bus_shutdown();
}

static void test_rfic_spi(void)
{
    reset_g3(false);

    /* Snapshot Bank1/Bank2 GPIO state captured into SPI trace. */
    *s2_bus_reg32_ptr(RF_GPIO_BANK1) = 0x4bu;
    *s2_bus_reg32_ptr(RF_GPIO_BANK2) = 0x03u;
    s2_bus_flush_mmio();

    /* Select Bank 4 on SPI0 and write/read a register without cm7_dsb(). */
    spi_write_nopoll_barrier(SPI0_BASE, 0x00u, 0x7cu, 0x04u);
    spi_write_nopoll_barrier(SPI0_BASE, 0x00u, 0x07u, 0x5au);
    uint8_t rb0 = spi_read_nopoll_barrier(SPI0_BASE, 0x00u, 0x07u);
    CHECK(rb0 == 0x5au);

    /* Confirm 8-bit offset preservation on spi+0x18 (bytes 1..3 are zero, byte 0 == 0x5a). */
    CHECK(*s2_bus_reg8_ptr(SPI0_BASE + 0x18u) == 0x5au);
    CHECK(*s2_bus_reg8_ptr(SPI0_BASE + 0x19u) == 0x00u);

    /* Also exercise SPI1 with distinct bank/value and verify RC code injection. */
    s2_mmio_set_rfic_rc(1u, 19u);
    spi_write_nopoll_barrier(SPI1_BASE, 0x20u, 0x7cu, 0x00u);
    CHECK(spi_read_nopoll_barrier(SPI1_BASE, 0x20u, 0x02u) == (0x20u | 19u));
    spi_write_nopoll_barrier(SPI1_BASE, 0x20u, 0x7cu, 0x02u);
    spi_write_nopoll_barrier(SPI1_BASE, 0x20u, 0x17u, 0x3cu);
    CHECK(spi_read_nopoll_barrier(SPI1_BASE, 0x20u, 0x17u) == 0x3cu);

    /* Verify SPI trace capture. */
    s2_spi_txn_t trace[16];
    uint32_t n = s2_mmio_read_spi_trace(trace, 16u);
    CHECK(n >= 6u);
    CHECK(s2_mmio_stats()->spi_txns >= 6u);

    bool saw_s0_wr = false, saw_s0_rd = false, saw_s1_wr = false;
    for (uint32_t i = 0u; i < n; i++) {
        if (trace[i].port == 0u && trace[i].bank == 4u && trace[i].reg == 0x07u &&
            !trace[i].is_read && trace[i].val == 0x5au &&
            trace[i].gpio_b1 == 0x4bu && trace[i].gpio_b2 == 0x03u) {
            saw_s0_wr = true;
        }
        if (trace[i].port == 0u && trace[i].bank == 4u && trace[i].reg == 0x07u &&
            trace[i].is_read) {
            saw_s0_rd = true;
        }
        if (trace[i].port == 1u && trace[i].bank == 2u && trace[i].reg == 0x17u &&
            !trace[i].is_read && trace[i].val == 0x3cu) {
            saw_s1_wr = true;
        }
    }
    CHECK(saw_s0_wr && saw_s0_rd && saw_s1_wr);

    /* SPI fault injection makes poll return 0. */
    s2_mmio_set_spi_fail(true);
    *s2_bus_reg32_ptr(SPI0_BASE + 0x10u) = SPI_CFG_WRITE;
    *s2_bus_reg32_ptr(SPI0_BASE + 0x14u) = (0x07u << 8) | 0xa5u;
    *s2_bus_reg32_ptr(SPI0_BASE + 0x1cu) = 1u;
    CHECK((*s2_bus_reg32_ptr(SPI0_BASE + 0x44u) & SPI_WRITE_DONE) == 0u);
    s2_mmio_set_spi_fail(false);

    s2_bus_shutdown();
}

static void test_saradc_temps(void)
{
    reset_g3(false);
    s2_bus_set_current_core(S2_CORE_AP);

    /* SYSREG trim defaults to 8. */
    uint8_t trim = fpvos_saradc_sysreg_trim(*s2_bus_reg32_ptr(SYSREG_BASE + 0x38u),
                                            *s2_bus_reg32_ptr(SYSREG_BASE + 0x3cu));
    CHECK(trim == 8u);

    /* PMU unlock + SARADC clock/reset release sequence (matches ap_fpvos.c). */
    *s2_bus_reg32_ptr(PMU_BASE + 0x008u) = PMU_UNLOCK_MAGIC;
    s2_bus_flush_mmio();
    *s2_bus_reg32_ptr(PMU_BASE + 0x0b4u) = (1u << 1);
    s2_bus_flush_mmio();
    *s2_bus_reg32_ptr(PMU_BASE + 0x0b8u) = (1u << 1);
    s2_bus_flush_mmio();
    *s2_bus_reg32_ptr(PMU_BASE + 0x090u) = (1u << 1);
    s2_bus_flush_mmio();
    *s2_bus_reg32_ptr(PMU_BASE + 0x008u) = 0u;
    s2_bus_flush_mmio();

    /* Soft reset bit 0x10 in +0xd4 auto-clears on read. */
    *s2_bus_reg32_ptr(SARADC_BASE + 0xd4u) |= 0x10u;
    s2_bus_flush_mmio();
    CHECK((*s2_bus_reg32_ptr(SARADC_BASE + 0xd4u) & 0x10u) == 0u);

    /* Inject distinct PA0, PA1, and die temperatures and verify full register round-trip. */
    s2_mmio_set_temps(42, 57, 615);
    *s2_bus_reg32_ptr(SARADC_BASE + 0xdcu) |= 0x07u;
    s2_bus_flush_mmio();

    uint32_t st = *s2_bus_reg32_ptr(SARADC_BASE + 0x50u);
    CHECK((st & SARADC_EOC_EXT) != 0u);
    CHECK((st & SARADC_EOC_TSEN) == SARADC_EOC_TSEN);

    uint16_t ext_raw[12];
    for (uint32_t ch = 0u; ch < 12u; ch++) {
        ext_raw[ch] = (uint16_t)(*s2_bus_reg16_ptr(SARADC_BASE + 0x58u + 2u * ch) & 0x3ffu);
    }
    uint16_t tsen_raw[FPVOS_SARADC_TSEN_COUNT];
    for (uint32_t i = 0u; i < FPVOS_SARADC_TSEN_COUNT; i++) {
        tsen_raw[i] = (uint16_t)(*s2_bus_reg16_ptr(SARADC_BASE + 0x88u + 2u * i) & 0x3ffu);
    }

    int16_t pa0 = fpvos_ntc_raw_to_c(ext_raw[FPVOS_SARADC_CH_PA0]);
    int16_t pa1 = fpvos_ntc_raw_to_c(ext_raw[FPVOS_SARADC_CH_PA1]);
    int16_t die = fpvos_tsen_avg_d10(tsen_raw);
    CHECK(pa0 >= 40 && pa0 <= 44);
    CHECK(pa1 >= 55 && pa1 <= 59);
    CHECK(die >= 605 && die <= 625);

    /* Ensure PA0 (ch5, +0x62) and PA1 (ch4, +0x60) preserve distinct 16-bit halfword offsets. */
    CHECK(ext_raw[FPVOS_SARADC_CH_PA0] != ext_raw[FPVOS_SARADC_CH_PA1]);

    /* W1C +0x54 clears EOC bits in +0x50. */
    *s2_bus_reg32_ptr(SARADC_BASE + 0x54u) = SARADC_EOC_EXT | SARADC_EOC_TSEN;
    s2_bus_flush_mmio();
    uint32_t st_clr = *s2_bus_reg32_ptr(SARADC_BASE + 0x50u);
    CHECK((st_clr & (SARADC_EOC_EXT | SARADC_EOC_TSEN)) == 0u);

    /* Stuck SARADC fault stops EOC assertion on trigger. */
    s2_mmio_set_saradc_fault(true);
    *s2_bus_reg32_ptr(SARADC_BASE + 0xdcu) |= 0x05u;
    s2_bus_flush_mmio();
    uint32_t st_fault = *s2_bus_reg32_ptr(SARADC_BASE + 0x50u);
    CHECK((st_fault & SARADC_EOC_EXT) == 0u);
    s2_mmio_set_saradc_fault(false);

    s2_bus_shutdown();
}

static void test_bb_timer_fresh_and_latch(void)
{
    reset_g3(false);
    s2_bus_set_current_core(S2_CORE_AP);

    uint32_t t0 = fpvos_sched_lin(*s2_bus_reg32_ptr(BB_TIMER_0));
    uint32_t c0 = *s2_bus_reg32_ptr(BB_TIMER_0_CYCLE);

    /* Advance without writing latch 0x52000130 — 0x52000028 must still reflect fresh time. */
    s2_sim_advance_bb(24576u);
    uint32_t t1 = fpvos_sched_lin(*s2_bus_reg32_ptr(BB_TIMER_0));
    uint32_t c1 = *s2_bus_reg32_ptr(BB_TIMER_0_CYCLE);
    CHECK(fpvos_sched_sub(t1, t0) == 24576u);
    CHECK((uint32_t)(c1 - c0) == 24576u);

    /* Advance again and exercise explicit latch bit 0 (matches rxdfe.c:32). */
    s2_sim_advance_bb(122880u);
    *s2_bus_reg32_ptr(BB_TIMER_0_LATCH) |= 1u;
    uint32_t t2_raw = *s2_bus_reg32_ptr(BB_TIMER_0);
    CHECK(t2_raw == s2_clock_bb28());
    CHECK(fpvos_sched_sub(fpvos_sched_lin(t2_raw), t1) == 122880u);

    s2_bus_shutdown();
}

static void test_door2_monotonic(void)
{
    reset_g3(false);

    const uint32_t ring_base = 0x732e0000u;
    const uint32_t stride    = 286720u;
    const uint32_t ring_w    = 44800u;

    /* 4-register stop/config/arm sequence (matches rxdfe.c:252-274). */
    *s2_bus_reg32_ptr(DOOR2_BASE + 0xd0u) = 0u;
    *s2_bus_reg32_ptr(DOOR2_BASE + 0x24u) = 0u;
    *s2_bus_reg32_ptr(DOOR2_BASE + 0xd8u) = 0u;
    *s2_bus_reg32_ptr(DOOR2_BASE + 0xdcu) = 0u;
    for (uint32_t l = 0u; l < 4u; l++) {
        *s2_bus_reg32_ptr(DOOR2_BASE + 0x28u + 8u * l) =
            fpvos_l1c_door2_lane_addr_word(ring_base, l, stride);
        *s2_bus_reg32_ptr(DOOR2_BASE + 0x2cu + 8u * l) = ring_w;
    }
    *s2_bus_reg32_ptr(DOOR2_BASE + 0x24u) = fpvos_l1c_door2_ctl(0x0fu, FPVOS_L1C_DOOR2_BURST_20M);
    *s2_bus_reg32_ptr(DOOR2_BASE + 0xd0u) = 1u;
    s2_bus_flush_mmio();

    uint32_t w0 = *s2_bus_reg32_ptr(DOOR2_WR_CNT);
    CHECK(w0 == s2_mmio_door2_wr_cnt());
    CHECK(s2_mmio_stats()->door2_arms >= 1u);

    s2_mmio_door2_commit_samples(64u);
    uint32_t w1 = *s2_bus_reg32_ptr(DOOR2_WR_CNT);
    CHECK(w1 == w0 + 64u);
    CHECK(s2_mmio_door2_wr_cnt() == w1);

    /* Stop & re-arm: 0x521100e4 must stay monotonic (never reset to 0). */
    *s2_bus_reg32_ptr(DOOR2_BASE + 0xd0u) = 0u;
    *s2_bus_reg32_ptr(DOOR2_BASE + 0x24u) = 0u;
    *s2_bus_reg32_ptr(DOOR2_BASE + 0xd8u) = 0u;
    *s2_bus_reg32_ptr(DOOR2_BASE + 0xdcu) = 0u;
    *s2_bus_reg32_ptr(DOOR2_BASE + 0x24u) = fpvos_l1c_door2_ctl(0x0fu, FPVOS_L1C_DOOR2_BURST_20M);
    *s2_bus_reg32_ptr(DOOR2_BASE + 0xd0u) = 1u;
    s2_bus_flush_mmio();

    uint32_t w2 = *s2_bus_reg32_ptr(DOOR2_WR_CNT);
    CHECK(w2 >= w1);
    CHECK(w2 != 0u);

    s2_mmio_door2_commit_samples(32u);
    uint32_t w3 = *s2_bus_reg32_ptr(DOOR2_WR_CNT);
    CHECK(w3 == w2 + 32u);

    s2_bus_shutdown();
}

static void test_dump_dma_wrap(void)
{
    reset_g3(false);

    const uint32_t ring_base = 0x732e0000u;
    const uint32_t ring_len  = 0x00010000u; /* 64 KiB */

    *s2_bus_reg32_ptr(DUMP_DMA_BASE + 0x38u) = 1u;
    *s2_bus_reg32_ptr(DUMP_DMA_BASE + 0x38u) = 0u;
    *s2_bus_reg32_ptr(DUMP_DMA_BASE + 0x28u) = ring_len;
    *s2_bus_reg32_ptr(DUMP_DMA_BASE + 0x2cu) = ring_base;
    *s2_bus_reg32_ptr(DUMP_DMA_BASE + 0x5cu) = 0u;
    *s2_bus_reg32_ptr(DUMP_DMA_BASE + 0x30u) = 1u;
    s2_bus_flush_mmio();
    *s2_bus_reg32_ptr(DUMP_DMA_BASE + 0x30u) = 0u;
    s2_bus_flush_mmio();
    CHECK(s2_mmio_stats()->dump_dma_arms >= 1u);

    /* Commit past ring_len and verify cursor stays inside [ring_base, ring_base + ring_len). */
    s2_mmio_dump_dma_commit_bytes(0x9000u);
    uint32_t p1 = *s2_bus_reg32_ptr(DUMP_DMA_BASE + 0x5cu);
    CHECK(p1 == s2_mmio_dump_dma_wr_ptr());
    CHECK(p1 >= ring_base && p1 < ring_base + ring_len);

    s2_mmio_dump_dma_commit_bytes(0xa000u);
    uint32_t p2 = *s2_bus_reg32_ptr(DUMP_DMA_BASE + 0x5cu);
    CHECK(p2 == s2_mmio_dump_dma_wr_ptr());
    CHECK(p2 >= ring_base && p2 < ring_base + ring_len);
    CHECK(p2 == ring_base + ((0x9000u + 0xa000u) % ring_len));

    s2_bus_shutdown();
}

static void test_rx_only_guards(void)
{
    CHECK(s2_bus_init(S2_BOARD_N3, true) == 0);
    s2_clock_init(0u);
    s2_mmio_init(S2_BOARD_N3, true);
    s2_bus_set_current_core(S2_CORE_L1C);

    CHECK(s2_mmio_stats()->tx_forbidden_hits == 0u);
    CHECK(s2_mmio_stats()->tx_dac_hits == 0u);

    /* TXDFE window 0x52080000..0x5209ffff */
    *s2_bus_reg32_ptr(0x52081000u) = 0x1234u;
    s2_bus_flush_mmio();
    CHECK(s2_mmio_stats()->tx_forbidden_hits == 1u);

    /* TXBRP_TOP window 0x520b0000..0x520b0fff */
    *s2_bus_reg32_ptr(0x520b0000u) = 0x5678u;
    s2_bus_flush_mmio();
    CHECK(s2_mmio_stats()->tx_forbidden_hits == 2u);

    /* AFE TX DAC window 0x48059400..0x480597ff */
    *s2_bus_reg32_ptr(0x48059400u) = 1u;
    s2_bus_flush_mmio();
    CHECK(s2_mmio_stats()->tx_dac_hits == 1u);

    s2_bus_shutdown();
}

static void test_mdm_seq0_cold_switch(void)
{
    reset_g3(false);
    g_seq0_cb_calls = 0;
    g_seq0_last_n_ram = 0u;
    s2_mmio_set_seq0_cb(on_seq0_fire, NULL);

    /* Turn FEM#0 PA on in Bank 1 (0x14 -> f0 == 5) and attempt Bank 2 SPDT change (0x2a). */
    *s2_bus_reg32_ptr(RF_GPIO_BANK1) = 0x14u;
    s2_bus_flush_mmio();
    *s2_bus_reg32_ptr(MDM_SEQ0_RAM + 0u) = 0x2a030001u;
    *s2_bus_reg32_ptr(MDM_SEQ0_RAM + 4u) = 0x10000000u;
    *s2_bus_reg32_ptr(MDM_SEQ0_CTRL + 0x10u) = 1u;
    s2_bus_flush_mmio();
    CHECK(s2_mmio_stats()->cold_sw_violations == 1u);
    CHECK(g_seq0_cb_calls == 1);
    CHECK(g_seq0_last_n_ram >= 2u);

    /* With PA off (Bank 1 == 0), Bank 2 SPDT move is safe. */
    *s2_bus_reg32_ptr(RF_GPIO_BANK1) = 0x00u;
    s2_bus_flush_mmio();
    *s2_bus_reg32_ptr(MDM_SEQ0_CTRL + 0x10u) = 1u;
    s2_bus_flush_mmio();
    CHECK(s2_mmio_stats()->cold_sw_violations == 1u);
    CHECK(g_seq0_cb_calls == 2);

    s2_mmio_set_seq0_cb(NULL, NULL);
    s2_bus_shutdown();

    /* On N3 (zv300), logical TX port 1 maps to physical SPI0 (1 ^ 1 = 0). */
    CHECK(s2_bus_init(S2_BOARD_N3, false) == 0);
    s2_clock_init(0u);
    s2_mmio_init(S2_BOARD_N3, false);
    s2_mmio_clear_traces();
    s2_bus_set_current_core(S2_CORE_L1C);
    spi_write_nopoll_barrier(SPI0_BASE, 0x00u, 0x7cu, 0x00u);
    spi_write_nopoll_barrier(SPI0_BASE, 0x00u, 0x17u, 0x42u);
    spi_write_nopoll_barrier(SPI0_BASE, 0x00u, 0x3fu, 0x67u);
    spi_write_nopoll_barrier(SPI1_BASE, 0x20u, 0x7cu, 0x00u);
    spi_write_nopoll_barrier(SPI1_BASE, 0x20u, 0x17u, 0xeeu);
    *s2_bus_reg32_ptr(MDM_SEQ0_RAM + 0u) = 0x38840001u; /* TX gate strobe */
    *s2_bus_reg32_ptr(MDM_SEQ0_RAM + 4u) = 0x10000000u;
    *s2_bus_reg32_ptr(MDM_SEQ0_CTRL + 0x10u) = 1u;
    s2_bus_flush_mmio();
    s2_tx_burst_rec_t rec;
    CHECK(s2_mmio_read_tx_trace(&rec, 1u) == 1u);
    CHECK(rec.rfic_gain_ch0 == 0x42u);
    CHECK(rec.rfic_gain_ch1 == 0x67u);
    s2_bus_shutdown();
}

static void test_dwc3_and_dsp_ctl(void)
{
    reset_g3(false);
    s2_bus_set_current_core(S2_CORE_AP);

    g_dwc3_cb_calls = 0;
    g_dsp_kick_calls = 0;
    s2_mmio_set_dwc3_cb(on_dwc3_write, NULL);
    s2_mmio_set_dsp_kick_cb(on_dsp_kick, NULL);

    /* GSNPSID pre-seeded. */
    CHECK(*s2_bus_reg32_ptr(DWC3_GSNPSID) == 0x5533280au);

    /* Clearing DCTL.RUN_STOP asserts DSTS.DEVCTRLHLT. */
    *s2_bus_reg32_ptr(DWC3_DCTL) = 0u;
    s2_bus_flush_mmio();
    CHECK((*s2_bus_reg32_ptr(DWC3_DSTS) & (1u << 22)) != 0u);

    /* CSFTRST auto-clears. */
    *s2_bus_reg32_ptr(DWC3_DCTL) = (1u << 30);
    s2_bus_flush_mmio();
    CHECK((*s2_bus_reg32_ptr(DWC3_DCTL) & (1u << 30)) == 0u);

    /* DEPCMD CMDACT auto-clears with status 0 and nonzero rsc_idx. */
    *s2_bus_reg32_ptr(DWC3_DALEPENA) = (1u << 0) | (1u << 1) | (1u << 2) | (1u << 3);
    s2_bus_flush_mmio();
    *s2_bus_reg32_ptr(DWC3_DEPCMD(2u)) = DWC3_DEPCMD_STARTTRANSFER | DWC3_DEPCMD_CMDACT;
    s2_bus_flush_mmio();
    uint32_t cmd_rb = *s2_bus_reg32_ptr(DWC3_DEPCMD(2u));
    CHECK((cmd_rb & DWC3_DEPCMD_CMDACT) == 0u);
    CHECK(((cmd_rb >> 12) & 0xfu) == 0u);
    CHECK(((cmd_rb >> 16) & 0x7fu) != 0u);
    CHECK(g_dwc3_cb_calls >= 3);

    /* DSP_CTL kick invokes callback when unstalled. */
    *s2_bus_reg32_ptr(DSP_CTL_BASE + 0x04u) = 0x73150000u;
    s2_bus_flush_mmio();
    *s2_bus_reg32_ptr(DSP_CTL_BASE + 0x08u) = 0u;
    s2_bus_flush_mmio();
    *s2_bus_reg32_ptr(DSP_CTL_BASE + 0x0cu) = 0x20u;
    s2_bus_flush_mmio();
    CHECK(g_dsp_kick_calls == 1);
    CHECK(g_dsp_last_vec == 0x73150000u);
    CHECK(s2_mmio_stats()->dsp_kicks == 1u);

    s2_mmio_set_dwc3_cb(NULL, NULL);
    s2_mmio_set_dsp_kick_cb(NULL, NULL);
    s2_bus_shutdown();
}

int main(void)
{
    test_subword_offset_preservation();
    test_rfic_spi();
    test_saradc_temps();
    test_bb_timer_fresh_and_latch();
    test_door2_monotonic();
    test_dump_dma_wrap();
    test_rx_only_guards();
    test_mdm_seq0_cold_switch();
    test_dwc3_and_dsp_ctl();
    printf("PASS: w2_mmio_rxdfe_test\n");
    return 0;
}
