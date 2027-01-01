/*
 * w2_hal_bus_test.c — Wave 2 HAL bus, aperture, aliasing, ASLR safety,
 * handle arena, PMU unlock/hi16 masking, CP 624 MHz boost, synthetic calib,
 * and bounds fault tests.
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "s2_sim_port.h"
#include "s2_bus.h"
#include "s2_clock.h"
#include "s2_mmio.h"
#include "s2_calib_synth.h"
#include "fpvos_l1c_lite.h"
#include "fpvos_tx_pwr.h"

#define PMU_BASE          0x40004000u
#define PMU_UNLOCK_REG    (PMU_BASE + 0x008u)
#define PMU_UNLOCK_MAGIC  0x00736867u
#define PMU_CLK_SEL       (PMU_BASE + 0x0fcu)
#define PMU_CLK_DIV       (PMU_BASE + 0x114u)

#define CHECK(cond) do { \
    if (!(cond)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        exit(1); \
    } \
} while (0)

static uint8_t g_host_bss_buf[128];

static void reset_env(void)
{
    CHECK(s2_bus_init(S2_BOARD_G3, false) == 0);
    s2_clock_init(0u);
    s2_mmio_init(S2_BOARD_G3, false);
    s2_mmio_clear_traces();
    s2_bus_clear_fault();
    s2_bus_set_strict_unmapped(true);
    s2_bus_set_current_core(S2_CORE_AP);
}

static void test_apertures_and_isolation(void)
{
    static const struct {
        const char *name;
        uint32_t    base;
        uint32_t    size;
        bool        dma_ok;
    } k_ap[] = {
        { "AP DTCM",     S2_AP_DTCM_BASE,     S2_AP_DTCM_SIZE,     false },
        { "Shared SRAM", S2_SHARED_SRAM_BASE, S2_SHARED_SRAM_SIZE, true  },
        { "CP ITCM",     S2_CP_ITCM_BASE,     S2_CP_ITCM_SIZE,     true  },
        { "CP DTCM",     S2_CP_DTCM_BASE,     S2_CP_DTCM_SIZE,     true  },
        { "L1C ITCM",    S2_L1C_ITCM_BASE,    S2_L1C_ITCM_SIZE,    true  },
        { "L1C DTCM",    S2_L1C_DTCM_BASE,    S2_L1C_DTCM_SIZE,    true  },
        { "DSP DMEM",    S2_DSP_DMEM_BASE,    S2_DSP_DMEM_SIZE,    true  },
        { "SHARERAM",    S2_SHARERAM_BASE,    S2_SHARERAM_SIZE,    true  },
    };
    const size_t n = sizeof(k_ap) / sizeof(k_ap[0]);

    reset_env();

    /* Stamp distinct patterns at start and end of every aperture. */
    for (size_t i = 0u; i < n; i++) {
        uint32_t w_lo = 0x10000001u + (uint32_t)(i * 0x01010101u);
        uint32_t w_hi = 0xa5000001u + (uint32_t)(i * 0x02020202u);
        uint32_t last = k_ap[i].base + k_ap[i].size - 4u;

        CHECK(s2_sim_is_dma_addr(k_ap[i].base) == k_ap[i].dma_ok);
        CHECK(s2_sim_is_dma_addr(last) == k_ap[i].dma_ok);

        CHECK(s2_bus_write(k_ap[i].base, &w_lo, 4u) == 0);
        CHECK(s2_bus_write(last, &w_hi, 4u) == 0);

        /* Verify host <-> phys round-trip for guest addresses. */
        void *p_lo = S2_PHYS_PTR(void, k_ap[i].base);
        CHECK(p_lo != NULL);
        CHECK(S2_HOST_TO_PHYS(p_lo) == k_ap[i].base);
    }

    /* Verify readback and non-aliasing across all apertures. */
    for (size_t i = 0u; i < n; i++) {
        uint32_t want_lo = 0x10000001u + (uint32_t)(i * 0x01010101u);
        uint32_t want_hi = 0xa5000001u + (uint32_t)(i * 0x02020202u);
        uint32_t got_lo = 0u, got_hi = 0u;
        uint32_t last = k_ap[i].base + k_ap[i].size - 4u;

        if (s2_bus_read(k_ap[i].base, &got_lo, 4u) != 0 || got_lo != want_lo) {
            fprintf(stderr, "FAIL: aperture %s low mismatch got=0x%08x want=0x%08x\n",
                    k_ap[i].name, got_lo, want_lo);
            exit(1);
        }
        if (s2_bus_read(last, &got_hi, 4u) != 0 || got_hi != want_hi) {
            fprintf(stderr, "FAIL: aperture %s high mismatch got=0x%08x want=0x%08x\n",
                    k_ap[i].name, got_hi, want_hi);
            exit(1);
        }
    }

    /* Check SHARERAM overlay and TX/Door2 boundary geometry invariants. */
    CHECK(S2_SHARERAM_BASE + S2_SHARERAM_SIZE == 0x73400000u);
    CHECK(0x732e0000u + 4u * 286720u == 0x733f8000u);
    CHECK(0x7311e000u + 100u * 1024u <= 0x7313c000u);

    /* Ensure DMA check rejects boundaries outside [0x61000000..0x733fffff]. */
    CHECK(!s2_sim_is_dma_addr(0u));
    CHECK(!s2_sim_is_dma_addr(0x60ffffffu));
    CHECK(!s2_sim_is_dma_addr(0x73400000u));
    CHECK(!s2_sim_is_dma_addr(S2_HANDLE_ARENA_BASE));
    CHECK(!s2_sim_is_dma_addr(S2_HANDLE_ARENA_BASE + S2_HANDLE_SLOT_SIZE));
    CHECK(!s2_sim_is_dma_addr(S2_HANDLE_ARENA_BASE + S2_HANDLE_ARENA_SIZE - 4u));

    s2_bus_shutdown();
}

static void test_core_local_dtcm_aliasing(void)
{
    reset_env();

    const uint32_t off = 0x1c0u; /* matches FPVOS_L1C_TEMP_LOCAL offset */
    const uint32_t local_addr = S2_LOCAL_DTCM_BASE + off;

    /* Write distinct words through 0x200001c0 from AP, CP, and L1C. */
    s2_bus_set_current_core(S2_CORE_AP);
    *s2_bus_reg32_ptr(local_addr) = 0x1111aaaau;
    s2_bus_flush_mmio();

    s2_bus_set_current_core(S2_CORE_CP);
    *s2_bus_reg32_ptr(local_addr) = 0x2222bbbbu;
    s2_bus_flush_mmio();

    s2_bus_set_current_core(S2_CORE_L1C);
    *s2_bus_reg32_ptr(local_addr) = 0x3333ccccu;
    s2_bus_flush_mmio();

    /* Verify each core's local alias landed in its own global DTCM aperture. */
    uint32_t v_ap = 0u, v_cp = 0u, v_l1c = 0u;
    CHECK(s2_bus_read(S2_AP_DTCM_BASE + off, &v_ap, 4u) == 0 && v_ap == 0x1111aaaau);
    CHECK(s2_bus_read(S2_CP_DTCM_BASE + off, &v_cp, 4u) == 0 && v_cp == 0x2222bbbbu);
    CHECK(s2_bus_read(S2_L1C_DTCM_BASE + off, &v_l1c, 4u) == 0 && v_l1c == 0x3333ccccu);

    /* Verify global -> local visibility (AP writes FPVOS_L1C_TEMP_GLOBAL, L1C reads local). */
    const uint32_t magic = FPVOS_L1C_TEMP_MAGIC;
    CHECK(s2_bus_write(FPVOS_L1C_TEMP_GLOBAL, &magic, 4u) == 0);
    s2_bus_set_current_core(S2_CORE_L1C);
    CHECK(*s2_bus_reg32_ptr(FPVOS_L1C_TEMP_LOCAL) == FPVOS_L1C_TEMP_MAGIC);

    /* Verify S2_PHYS_PTR(0x20000100) also respects active core alias (CP -> 0x70200100). */
    s2_bus_set_current_core(S2_CORE_CP);
    volatile uint32_t *cp_local = S2_PHYS_PTR(volatile uint32_t, 0x20000100u);
    *cp_local = 0x4d435046u;
    uint32_t cp_glob = 0u;
    CHECK(s2_bus_read(S2_CP_DTCM_BASE + 0x100u, &cp_glob, 4u) == 0 && cp_glob == 0x4d435046u);

    s2_bus_shutdown();
}

static void test_aslr_safety_and_handle_arena(void)
{
    reset_env();

    /* Unregistered stack and BSS pointers MUST return 0u (ASLR safety for ap_fpvos.c:446). */
    uint32_t stack_buf[16];
    memset(stack_buf, 0x5a, sizeof(stack_buf));
    memset(g_host_bss_buf, 0xa5, sizeof(g_host_bss_buf));

    CHECK(s2_sim_host_to_phys(stack_buf) == 0u);
    CHECK(S2_HOST_TO_PHYS(stack_buf) == 0u);
    CHECK(s2_sim_host_to_phys(g_host_bss_buf) == 0u);
    CHECK(S2_HOST_TO_PHYS(g_host_bss_buf) == 0u);
    CHECK(s2_sim_host_to_phys(NULL) == 0u);

    /* Register host BSS buffer via handle arena (models g_loop.in @ ap_fpvos.c:2039). */
    uint32_t h = s2_bus_handle_register(g_host_bss_buf, sizeof(g_host_bss_buf));
    CHECK(h >= S2_HANDLE_ARENA_BASE && h < S2_HANDLE_ARENA_BASE + S2_HANDLE_ARENA_SIZE);
    CHECK(!s2_sim_is_dma_addr(h));

    /* Round-trip through S2_HOST_TO_PHYS and S2_PHYS_PTR. */
    CHECK(S2_HOST_TO_PHYS(g_host_bss_buf) == h);
    CHECK(S2_HOST_TO_PHYS(&g_host_bss_buf[16]) == h + 16u);
    uint8_t *mapped = S2_PHYS_PTR(uint8_t, h);
    CHECK(mapped == g_host_bss_buf);
    CHECK(mapped[0] == 0xa5u);
    mapped[7] = 0x3cu;
    CHECK(g_host_bss_buf[7] == 0x3cu);

    /* Verify L1C ring helper maps into handle arena cleanly and round-trips. */
    static uint32_t fake_l1c_ring[32];
    fake_l1c_ring[0] = 0xdeadbeefu;
    uint32_t rh = s2_sim_l1c_ring_to_global(fake_l1c_ring);
    CHECK(rh >= S2_HANDLE_ARENA_BASE && rh < S2_HANDLE_ARENA_BASE + S2_HANDLE_ARENA_SIZE);
    CHECK(!s2_sim_is_dma_addr(rh));
    uint32_t *rmap = S2_PHYS_PTR(uint32_t, rh);
    CHECK(rmap != NULL && rmap[0] == 0xdeadbeefu);

    s2_bus_shutdown();
}

static void test_pmu_unlock_hi16_and_cp624(void)
{
    reset_env();
    s2_bus_set_current_core(S2_CORE_CP);

    /* CP boots at 416 MHz prior to cp_clk_init_624(). */
    CHECK(s2_clock_core_mhz(S2_CORE_CP) == S2_CLK_CP_MHZ_BOOT);
    CHECK(s2_mmio_stats()->pmu_lock_violations == 0u);
    CHECK(s2_mmio_stats()->pmu_rmw_clobbers == 0u);

    /* Writing PMU divider while locked increments pmu_lock_violations. */
    *s2_bus_reg32_ptr(PMU_CLK_DIV) = 0x00f00010u;
    s2_bus_flush_mmio();
    CHECK(s2_mmio_stats()->pmu_lock_violations == 1u);

    /* Unlock PMU and test hi16 nibble masking on 0x400040fc and 0x40004114. */
    *s2_bus_reg32_ptr(PMU_UNLOCK_REG) = PMU_UNLOCK_MAGIC;
    s2_bus_flush_mmio();

    *s2_bus_reg32_ptr(PMU_CLK_SEL) = 0x00300020u; /* set bits [5:4] = 0b10 */
    s2_bus_flush_mmio();
    *s2_bus_reg32_ptr(PMU_CLK_SEL) = 0x00c00080u; /* set bits [7:6] = 0b10 without clobbering [5:4] */
    s2_bus_flush_mmio();
    uint32_t sel_v = *s2_bus_reg32_ptr(PMU_CLK_SEL);
    CHECK((sel_v & 0x000000f0u) == 0x000000a0u);

    /* Exact cp_clk_init_624() sequence (cp_fpvos.c:379-388). */
    *s2_bus_reg32_ptr(PMU_CLK_DIV) = 0x00f00010u;
    s2_bus_flush_mmio();
    CHECK(s2_clock_core_mhz(S2_CORE_CP) == S2_CLK_CP_MHZ_624);

    /* Write another nibble of PMU_CLK_DIV and confirm [7:4] stays 0x1. */
    *s2_bus_reg32_ptr(PMU_CLK_DIV) = 0x0f000200u;
    s2_bus_flush_mmio();
    uint32_t div_v = *s2_bus_reg32_ptr(PMU_CLK_DIV);
    CHECK((div_v & 0x000000f0u) == 0x00000010u);
    CHECK((div_v & 0x00000f00u) == 0x00000200u);
    CHECK(s2_mmio_stats()->pmu_rmw_clobbers == 0u);

    /* Writing with (val >> 16) == 0 flags pmu_rmw_clobbers. */
    *s2_bus_reg32_ptr(PMU_CLK_SEL) = 0x00000010u;
    s2_bus_flush_mmio();
    CHECK(s2_mmio_stats()->pmu_rmw_clobbers == 1u);

    *s2_bus_reg32_ptr(PMU_CLK_DIV) = 0x00000020u;
    s2_bus_flush_mmio();
    CHECK(s2_mmio_stats()->pmu_rmw_clobbers == 2u);

    /* Relock PMU cleanly. */
    *s2_bus_reg32_ptr(PMU_UNLOCK_REG) = 0u;
    s2_bus_flush_mmio();
    CHECK(s2_mmio_stats()->pmu_lock_violations == 1u);

    s2_bus_shutdown();
}

static bool has_nonzero(const uint8_t *buf, size_t n)
{
    for (size_t i = 0u; i < n; i++) {
        if (buf[i] != 0u) return true;
    }
    return false;
}

static void test_calib_synth(void)
{
    reset_env();

    uint8_t pwr[S2_CALIB_PWR_BYTES];
    uint8_t rfnv[S2_CALIB_RFNV_BYTES];
    uint8_t amt[S2_CALIB_AMT_BYTES];
    memset(pwr, 0, sizeof(pwr));
    memset(rfnv, 0, sizeof(rfnv));
    memset(amt, 0, sizeof(amt));

    s2_calib_synth_pwr(pwr, FPVOS_TX_REGION_FCC);
    s2_calib_synth_rfnv(rfnv);
    s2_calib_synth_amt(amt);

    CHECK(has_nonzero(pwr, sizeof(pwr)));
    CHECK(has_nonzero(rfnv, sizeof(rfnv)));
    CHECK(has_nonzero(amt, sizeof(amt)));

    uint32_t crc = 0u;
    uint32_t vmask = fpvos_tx_pwr_validate_blobs(pwr, rfnv, amt, &crc);
    CHECK(vmask == 0x07u);
    CHECK(crc != 0u);

    /* Stage directly into SHARERAM and validate staged copies in-place. */
    CHECK(s2_calib_synth_stage_shm(FPVOS_TX_REGION_CE) == 0);
    const volatile uint8_t *spwr  = S2_PHYS_PTR(const volatile uint8_t, FPVOS_TX_PWR_TABLE_ADDR);
    const volatile uint8_t *srfnv = S2_PHYS_PTR(const volatile uint8_t, FPVOS_TX_RF_NVRAM_ADDR);
    const volatile uint8_t *samt  = S2_PHYS_PTR(const volatile uint8_t, FPVOS_TX_AMT_TABLE_ADDR);
    uint32_t scrc = 0u;
    CHECK(fpvos_tx_pwr_validate_blobs(spwr, srfnv, samt, &scrc) == 0x07u);
    CHECK(scrc != 0u);

    s2_bus_shutdown();
}

static void test_bounds_fault_reporting(void)
{
    reset_env();

    uint32_t tmp = 0xdeadbeefu;
    /* Unmapped physical address read and write must report fault and return non-zero. */
    CHECK(s2_bus_read(0x88000000u, &tmp, 4u) != 0);
    const s2_bus_fault_t *f = s2_bus_last_fault();
    CHECK(f != NULL && f->triggered && f->addr == 0x88000000u && !f->is_write);

    s2_bus_clear_fault();
    CHECK(!s2_bus_last_fault()->triggered);

    CHECK(s2_bus_write(0x88000000u, &tmp, 4u) != 0);
    f = s2_bus_last_fault();
    CHECK(f != NULL && f->triggered && f->addr == 0x88000000u && f->is_write);

    /* OOB write straddling the end of SHARERAM must fault cleanly. */
    s2_bus_clear_fault();
    uint8_t eight[8] = { 1, 2, 3, 4, 5, 6, 7, 8 };
    CHECK(s2_bus_write(S2_SHARERAM_BASE + S2_SHARERAM_SIZE - 4u, eight, sizeof(eight)) != 0);
    f = s2_bus_last_fault();
    CHECK(f != NULL && f->triggered && f->is_write);

    /* Non-strict unmapped access should succeed without crashing after clearing. */
    s2_bus_clear_fault();
    s2_bus_set_strict_unmapped(false);
    CHECK(s2_bus_write(S2_SHARERAM_BASE, &tmp, 4u) == 0);

    s2_bus_shutdown();
}

int main(void)
{
    test_apertures_and_isolation();
    test_core_local_dtcm_aliasing();
    test_aslr_safety_and_handle_arena();
    test_pmu_unlock_hi16_and_cp624();
    test_calib_synth();
    test_bounds_fault_reporting();
    printf("PASS: w2_hal_bus_test\n");
    return 0;
}
