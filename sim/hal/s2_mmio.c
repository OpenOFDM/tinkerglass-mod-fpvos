/* SPDX-License-Identifier: MIT */
/*
 * s2_mmio.c — Clean-room behavioral register model for Sparrow2 peripherals.
 *
 * Covers PMU/CRG, PMCTRL, IOMUX/BUS_QOS, MDM_CRG, SYSREG, SARADC, AFE_CORE,
 * RFIC SPI0/1 (+ companion & read-on-poll), RF_GPIO, BB_TIMER_0, MDM_SEQ0,
 * RXDFE0..3, RXDFE_DOOR2 (monotonic wr_cnt), DUMP_DMA, TXDFE/TXBRP_TOP
 * (rx_only guards), DWC3/USB3_PHY, DSP_CTL, and Cortex-M7 PPB.
 */
#include "s2_mmio.h"
#include "s2_clock.h"

#include <string.h>

/* Base addresses */
#define PMCTRL_BASE         0x40001000u
#define PMU_BASE            0x40004000u
#define BUS_QOS_BASE        0x40005000u
#define SYSREG_BASE         0x48040000u
#define SARADC_BASE         0x48046000u
#define AFE_BASE            0x48058000u
#define DWC3_BASE           0x49000000u
#define USB3_PHY_BASE       0x49310000u
#define MDM_CRG_BASE        0x50013000u
#define DUMP_DMA_BASE       0x50020000u
#define DSP_CTL_BASE        0x500d0000u
#define MDM_TMR_BASE        0x52000000u
#define MDM_SEQ0_CTRL       0x52000800u
#define MDM_0C00_BASE       0x52000c00u
#define RFIC_SPI0_BASE      0x52008800u
#define RFIC_SPI1_BASE      0x52009000u
#define RF_GPIO_BASE        0x5200c800u
#define MDM_CLK_BASE        0x5200cc00u
#define MDM_SEQ0_RAM        0x5200d000u
#define MDM_SEQ0_SPI        0x5200d800u
#define RXDFE_GLOB_BASE     0x52040000u
#define RXDFE_LANE0_BASE    0x52041000u
#define TXDFE_BASE          0x52080000u
#define TXDFE_END           0x5209ffffu
#define TXBRP_BASE          0x520b0000u
#define TXBRP_END           0x520b0fffu
#define RFIC_COMP0_BASE     0x52100000u
#define RFIC_COMP1_BASE     0x52101000u
#define DOOR2_BASE          0x52110000u
#define PPB_BASE            0xe0000000u

#define PMU_UNLOCK_MAGIC    0x00736867u
#define SARADC_EOC_EXT      (1u << 24)
#define SARADC_EOC_TSEN     0x000f0000u
#define SPI_WRITE_DONE      (1u << 1)
#define SPI_READ_DONE       (1u << 2)
#define DWC3_GSNPSID_VAL    0x5533280au
#define DWC3_SPEED_SUPER    4u

#define SPI_TRACE_CAP       512u
#define TX_TRACE_CAP        256u
#define SEQ0_RAM_WORDS      256u
#define SEQ0_SPI_WORDS      256u
#define RXDFE_STAT_WORDS    36u
#define RXDFE_STAT_SLOTS    16u
#define TXDFE_ID_VAL        0x54584432u /* 'TXD2' */

struct s2_spi_state {
    uint32_t cfg;
    uint32_t tx_word;
    uint32_t rx_word;
    uint32_t ctrl;
    uint32_t status;
    uint32_t regs_misc[16]; /* +0x20..+0x3c */
    uint32_t comp_f0;
    bool     go_pending;
    uint8_t  bank;
    uint8_t  bcast;
    uint8_t  rc_code;
    uint8_t  bank_regs[16][256];
};

struct s2_rxdfe_lane {
    uint32_t pwr38;
    uint32_t hwpwr40;
    uint32_t enable;
    uint32_t desc_base;
    uint32_t desc_slots;
    uint32_t stat_base;
    uint32_t stat_slots;
    uint32_t submitted;
    uint32_t ticks;
    uint32_t done;
    uint32_t stat_widx;
    uint32_t extra_c4;
};

struct s2_mmio_state {
    s2_board_t      board;
    bool            rx_only;
    s2_mmio_stats_t stats;

    /* PMU & PMCTRL & MDM_CRG */
    uint32_t pmu_unlock;
    uint32_t pmu_dsp_pll;
    uint32_t pmu_afe_hs;
    uint32_t pmu_saradc_clk;
    uint32_t pmu_clk_fc;
    uint32_t pmu_clk_114;
    uint32_t pmu_clk_118;
    uint32_t pmctrl[256];
    uint32_t bus_qos[1024];

    uint32_t crg_unlock;
    uint32_t crg_clk_en;
    uint32_t crg_dsp_rst;
    uint32_t crg_rxdfe_rst;
    uint32_t crg_dma_rst;
    uint32_t crg_160;
    uint32_t crg_extra[256];

    /* SYSREG & SARADC */
    uint32_t sysreg[64];
    uint32_t saradc_stat;
    uint32_t saradc_regs[64];
    uint16_t adc_raw[12];
    uint16_t tsen_raw[5];
    bool     saradc_fault;
    bool     saradc_tsen_running;

    /* AFE_CORE (0x48058000..0x48059fff -> 2048 words) */
    uint32_t afe[2048];

    /* RFIC SPI0/1 */
    struct s2_spi_state spi[2];
    bool     spi_fail;
    int16_t  rfic_dc_i[4];
    int16_t  rfic_dc_q[4];

    /* RF_GPIO */
    uint32_t rf_gpio[64];

    /* MDM_TMR, MDM_CLK, MDM_0C00, MDM_SEQ0 */
    uint32_t mdm_tmr[128];
    uint32_t mdm_clk[64];
    uint32_t mdm_0c00[64];
    uint32_t seq0_ctrl[16];
    uint32_t seq0_ram[SEQ0_RAM_WORDS];
    uint32_t seq0_spi[SEQ0_SPI_WORDS];

    /* RXDFE */
    uint32_t rxdfe_glob[64];
    struct s2_rxdfe_lane rxdfe_lane[4];

    /* RXDFE_DOOR2 */
    uint32_t door2_regs[64];
    uint32_t door2_ctl;
    uint32_t door2_arm;
    uint32_t door2_d8;
    uint32_t door2_dc;
    uint32_t door2_wr_cnt; /* monotonic across stop/re-arm */
    uint32_t door2_cursor; /* resets to 0 on arm */
    uint32_t door2_lane_word_addr[4];
    uint32_t door2_lane_ring_words[4];

    /* DUMP_DMA */
    uint32_t dma_regs[64];
    uint32_t dma_ring_len;
    uint32_t dma_ring_base;
    uint32_t dma_stop;
    uint32_t dma_wr_ptr;
    uint32_t dma_offset;

    /* TXDFE & TXBRP_TOP */
    uint32_t txdfe_glob[64];
    uint32_t txdfe_lane[4][0x3000u / 4u];
    uint32_t txbrp[0x1000u / 4u];

    /* DWC3 & USB3_PHY */
    uint32_t dwc3_g[128]; /* [0..63]: 0xc100..0xc1ff, [64..127]: 0xc200..0xc2ff */
    uint32_t dwc3_d[64];
    uint32_t dwc3_ep[32][4];
    uint32_t dwc3_usb_speed;
    uint32_t dwc3_gevntcount;
    uint32_t usb3_phy[64];

    /* DSP_CTL */
    uint32_t dsp_boot_vec;
    uint32_t dsp_stall;
    uint32_t dsp_ctl_extra[16];
    uint32_t dsp_rst_while_unstalled;

    /* Cortex-M7 PPB (key registers) */
    uint32_t ppb_scb[64];
    uint32_t ppb_dwt_ctrl;
    uint32_t ppb_demcr;
    uint32_t ppb_dwt_lar;
    uint32_t ppb_mpu_rnr;
    uint32_t ppb_mpu_rbar[16];
    uint32_t ppb_mpu_rasr[16];
    uint32_t ppb_mpu_ctrl;

    /* Callbacks */
    s2_dsp_kick_cb   dsp_kick_cb;
    void            *dsp_kick_ctx;
    s2_seq0_fire_cb  seq0_cb;
    void            *seq0_ctx;
    s2_dwc3_event_cb dwc3_cb;
    void            *dwc3_ctx;

    /* Trace rings */
    s2_spi_txn_t      spi_trace[SPI_TRACE_CAP];
    uint32_t          spi_trace_head;
    uint32_t          spi_trace_count;
    s2_tx_burst_rec_t tx_trace[TX_TRACE_CAP];
    uint32_t          tx_trace_head;
    uint32_t          tx_trace_count;
};

static struct s2_mmio_state g_mmio;

static uint16_t encode_ntc_raw10(int16_t temp_c)
{
    /* Exact inverse of fpvos_ntc_raw_to_c() in include/fpvos_thermal.h */
    static const uint16_t k_raw[16] = {
        1005u, 993u, 976u, 950u, 915u, 868u, 810u, 742u,
         667u, 589u, 511u, 438u, 372u, 314u, 263u, 221u,
    };
    if (temp_c <= -40 || temp_c >= 140) return 0u; /* fault sentinel -> -99 C */
    if (temp_c <= -30) return k_raw[0];
    if (temp_c >= 120) return k_raw[15];
    uint32_t t_rel = (uint32_t)(temp_c + 30);
    uint32_t i     = t_rel / 10u;
    uint32_t rem   = t_rel % 10u;
    if (i >= 15u) return k_raw[15];
    uint32_t hi   = k_raw[i];
    uint32_t lo   = k_raw[i + 1u];
    uint32_t drop = ((hi - lo) * rem + 5u) / 10u;
    return (uint16_t)(hi - drop);
}

static void encode_tsen_raw10(int16_t die_d10, uint16_t out[5])
{
    /* Exact inverse of fpvos_tsen_avg_d10() in include/fpvos_thermal.h:
     * res = round(sum(650 - raw[i]) * 2000 / 3376) */
    if (die_d10 <= -400 || die_d10 >= 1400) {
        for (uint32_t i = 0u; i < 5u; i++) out[i] = 0u;
        return;
    }
    int32_t prod = (int32_t)die_d10 * 3376;
    int32_t sum_diff = (prod >= 0) ? ((prod + 1000) / 2000) : ((prod - 1000) / 2000);
    int32_t base_d = sum_diff / 5;
    int32_t rem    = sum_diff - base_d * 5;
    if (rem < 0) {
        base_d -= 1;
        rem    += 5;
    }
    for (uint32_t i = 0u; i < 5u; i++) {
        int32_t d = base_d + ((i < (uint32_t)rem) ? 1 : 0);
        int32_t v = 650 - d;
        if (v < 1) v = 1;
        if (v > 1022) v = 1022;
        out[i] = (uint16_t)v;
    }
}

static void seed_defaults(void)
{
    /* SYSREG factory SARADC trim: bit 25 set, trim = 8 in +0x38[15:12] */
    g_mmio.sysreg[0x38u / 4u] = (8u << 12);
    g_mmio.sysreg[0x3cu / 4u] = (1u << 25);

    /* Room temperature defaults (valid, well below 80/90 C throttle) */
    for (uint32_t ch = 0u; ch < 12u; ch++) g_mmio.adc_raw[ch] = 512u;
    s2_mmio_set_temps(25, 25, 350);

    /* RFIC default RC cal code 17 -> reg 0x02 reads 0x31 (RC_DONE | 17) */
    g_mmio.spi[0].rc_code = 17u;
    g_mmio.spi[1].rc_code = 17u;

    /* DWC3 defaults */
    g_mmio.dwc3_usb_speed   = DWC3_SPEED_SUPER;
    g_mmio.dwc3_g[0x20u / 4u] = DWC3_GSNPSID_VAL; /* GSNPSID @ 0xc120 */
    g_mmio.dwc3_d[0x0cu / 4u] = (1u << 22) | (g_mmio.dwc3_usb_speed & 0x07u); /* DSTS.DEVCTRLHLT */

    /* TXDFE lane IDs */
    for (uint32_t l = 0u; l < 4u; l++) g_mmio.txdfe_lane[l][0] = TXDFE_ID_VAL;

    /* DSP starts stalled */
    g_mmio.dsp_stall = 1u;
}

void s2_mmio_init(s2_board_t board, bool rx_only)
{
    memset(&g_mmio, 0, sizeof(g_mmio));
    g_mmio.board   = board;
    g_mmio.rx_only = rx_only;
    seed_defaults();
}

void s2_mmio_reset(void)
{
    s2_board_t       board     = g_mmio.board;
    bool             rx_only   = g_mmio.rx_only;
    s2_dsp_kick_cb   dk_cb     = g_mmio.dsp_kick_cb;
    void            *dk_ctx    = g_mmio.dsp_kick_ctx;
    s2_seq0_fire_cb  s0_cb     = g_mmio.seq0_cb;
    void            *s0_ctx    = g_mmio.seq0_ctx;
    s2_dwc3_event_cb dw_cb     = g_mmio.dwc3_cb;
    void            *dw_ctx    = g_mmio.dwc3_ctx;

    memset(&g_mmio, 0, sizeof(g_mmio));
    g_mmio.board        = board;
    g_mmio.rx_only      = rx_only;
    g_mmio.dsp_kick_cb  = dk_cb;
    g_mmio.dsp_kick_ctx = dk_ctx;
    g_mmio.seq0_cb      = s0_cb;
    g_mmio.seq0_ctx     = s0_ctx;
    g_mmio.dwc3_cb      = dw_cb;
    g_mmio.dwc3_ctx     = dw_ctx;
    seed_defaults();
}

static bool is_tx_forbidden_addr(uint32_t addr)
{
    return (addr >= TXDFE_BASE && addr <= TXDFE_END) ||
           (addr >= TXBRP_BASE && addr <= TXBRP_END);
}

static bool is_tx_dac_addr(uint32_t addr)
{
    return (addr >= 0x480580a0u && addr <= 0x480580acu) ||
           (addr >= 0x48059400u && addr <= 0x480597ffu);
}

static bool check_rx_only_guard(uint32_t addr, bool skip)
{
    if (!g_mmio.rx_only) return false;
    bool hit = false;
    if (is_tx_forbidden_addr(addr)) {
        if (!skip) g_mmio.stats.tx_forbidden_hits++;
        hit = true;
    } else if (is_tx_dac_addr(addr)) {
        if (!skip) g_mmio.stats.tx_dac_hits++;
        hit = true;
    }
    return hit;
}

static bool fem_pa_active(uint32_t b1)
{
    return (((b1 >> 2) & 0x07u) == 5u) || (((b1 >> 5) & 0x07u) == 5u);
}

static void record_spi_txn(uint8_t port, uint8_t bank, uint8_t reg, uint8_t val, bool is_read)
{
    g_mmio.stats.spi_txns++;
    s2_spi_txn_t *t = &g_mmio.spi_trace[g_mmio.spi_trace_head];
    t->bb_tick = s2_clock_bb_ticks64();
    t->port    = port;
    t->bank    = bank;
    t->reg     = reg;
    t->val     = val;
    t->is_read = is_read;
    t->gpio_b1 = (uint8_t)(g_mmio.rf_gpio[0x14u / 4u] & 0xffu);
    t->gpio_b2 = (uint8_t)(g_mmio.rf_gpio[0x18u / 4u] & 0xffu);
    g_mmio.spi_trace_head = (g_mmio.spi_trace_head + 1u) % SPI_TRACE_CAP;
    if (g_mmio.spi_trace_count < SPI_TRACE_CAP) g_mmio.spi_trace_count++;
}

static void execute_spi_txn(uint32_t port_idx)
{
    struct s2_spi_state *sp = &g_mmio.spi[port_idx];
    if (!sp->go_pending) return;
    sp->go_pending = false;
    sp->ctrl &= ~1u; /* bit 0 is a self-clearing GO trigger */

    if (g_mmio.spi_fail) return;

    bool is_read = ((sp->tx_word & 0x8000u) != 0u) || (sp->cfg == 0x00c00781u);
    uint8_t reg  = (uint8_t)((sp->tx_word >> 8) & 0x7fu);

    if (is_read) {
        uint8_t val;
        if (sp->bank == 0u && reg == 0x02u) {
            val = (uint8_t)(0x20u | (sp->rc_code & 0x1fu));
        } else {
            val = sp->bank_regs[sp->bank][reg];
        }
        sp->rx_word = (uint32_t)val;
        sp->status |= SPI_READ_DONE;
        record_spi_txn((uint8_t)port_idx, sp->bank, reg, val, true);
    } else {
        uint8_t val = (uint8_t)(sp->tx_word & 0xffu);
        if (reg == 0x7cu) {
            sp->bank = (uint8_t)(val & 0x0fu);
        } else if (reg == 0x78u) {
            sp->bcast = val;
        }
        sp->bank_regs[sp->bank][reg] = val;

        /* Model broadcast bank writes used for RX LPF (0x783c) and TX LPF (0x78c3) */
        if (sp->bank == 4u && (sp->bcast & 0x3cu) != 0u && reg != 0x7cu && reg != 0x78u) {
            for (uint32_t b = 4u; b <= 7u; b++) sp->bank_regs[b][reg] = val;
        } else if (sp->bank == 2u && (sp->bcast & 0xc3u) != 0u && reg != 0x7cu && reg != 0x78u) {
            sp->bank_regs[2][reg] = val;
            sp->bank_regs[3][reg] = val;
            sp->bank_regs[8][reg] = val;
            sp->bank_regs[9][reg] = val;
        }

        sp->status |= SPI_WRITE_DONE;
        record_spi_txn((uint8_t)port_idx, sp->bank, reg, val, false);
    }
}

static void record_tx_burst(const s2_tx_burst_rec_t *rec)
{
    g_mmio.stats.tx_bursts++;
    g_mmio.tx_trace[g_mmio.tx_trace_head] = *rec;
    g_mmio.tx_trace_head = (g_mmio.tx_trace_head + 1u) % TX_TRACE_CAP;
    if (g_mmio.tx_trace_count < TX_TRACE_CAP) g_mmio.tx_trace_count++;
}

static void execute_seq0(void)
{
    uint32_t n_ram = 0u;
    uint32_t n_spi = 0u;
    uint32_t cur_b1 = g_mmio.rf_gpio[0x14u / 4u] & 0xffu;
    uint32_t cur_b2 = g_mmio.rf_gpio[0x18u / 4u] & 0xffu;
    uint32_t b1_peak = 0u;
    uint32_t b2_tx   = cur_b2;
    uint32_t b2_rest = cur_b2;
    uint32_t tx_mask = 0u;
    uint32_t dur_ticks = 0u;
    bool     saw_tx_gate = false;
    bool     saw_pa_on   = false;
    bool     cold_ok     = true;
    uint64_t start_bb    = s2_clock_bb_ticks64();

    for (uint32_t i = 0u; i < SEQ0_RAM_WORDS; i++) {
        uint32_t w = g_mmio.seq0_ram[i];
        n_ram = i + 1u;
        uint32_t op = w >> 24;
        if (w == 0x10000000u) break;

        if (op == 0x00u) {
            dur_ticks += (w & 0x00ffffffu);
        } else if (op == 0x21u) {
            uint32_t pin = (w >> 16) & 0x7fu;
            int high = ((w & 0x00800000u) != 0u) ? 0 : 1;
            /* Opcode 0x21 encodes pin toggles; keep wait ticks tracked */
            (void)pin;
            (void)high;
            dur_ticks += (w & 0xffffu);
        } else if (op == 0x29u) {
            uint32_t val = (w >> 16) & 0xffu;
            cur_b1 = val;
            if (fem_pa_active(val)) {
                saw_pa_on = true;
                b1_peak = val;
            }
            dur_ticks += (w & 0xffffu);
        } else if (op == 0x2au) {
            uint32_t val = (w >> 16) & 0xffu;
            if (val != cur_b2 && fem_pa_active(cur_b1)) {
                g_mmio.stats.cold_sw_violations++;
                cold_ok = false;
            }
            if (!saw_pa_on) b2_tx = val;
            else            b2_rest = val;
            cur_b2 = val;
            dur_ticks += (w & 0xffffu);
        } else if (op == 0x38u) {
            uint32_t mask = (w >> 18) & 0x0fu;
            if ((w & 0x00800000u) != 0u) {
                saw_tx_gate = true;
                tx_mask |= mask;
            } else if ((w & 0xffffu) > 0u) {
                /* RXDFE strobe: advance lane done counts for active lanes */
                for (uint32_t l = 0u; l < 4u; l++) {
                    if (mask & (1u << l)) {
                        g_mmio.rxdfe_lane[l].done++;
                    }
                }
            }
            dur_ticks += (w & 0xffffu);
        } else if (op == 0x30u) {
            if ((w & 0x00ff0000u) != 0u) {
                saw_tx_gate = true;
                tx_mask |= (w >> 18) & 0x0fu;
            }
            dur_ticks += (w & 0xffffu);
        } else if (op == 0x90u) {
            uint32_t cnt = (w >> 16) & 0xffu;
            if (n_spi + cnt <= SEQ0_SPI_WORDS) n_spi += cnt;
            dur_ticks += (w & 0xffffu);
        } else {
            dur_ticks += (w & 0xffffu);
        }
    }

    g_mmio.rf_gpio[0x14u / 4u] = cur_b1;
    g_mmio.rf_gpio[0x18u / 4u] = cur_b2;

    if (saw_tx_gate) {
        s2_tx_burst_rec_t rec;
        memset(&rec, 0, sizeof(rec));
        rec.start_bb          = start_bb;
        rec.duration_ticks    = dur_ticks;
        rec.end_bb            = start_bb + (uint64_t)dur_ticks;
        rec.tx_lane_mask      = tx_mask;
        uint32_t tx_port = (g_mmio.board == S2_BOARD_N3) ? 0u : 1u;
        rec.rfic_gain_ch0     = g_mmio.spi[tx_port].bank_regs[0][0x17];
        rec.rfic_gain_ch1     = g_mmio.spi[tx_port].bank_regs[0][0x3f];
        rec.fem_b1_peak       = (uint8_t)b1_peak;
        rec.fem_b2_tx         = (uint8_t)b2_tx;
        rec.fem_b2_rx_restore = (uint8_t)b2_rest;
        rec.cold_switch_ok    = cold_ok;
        rec.loopback_pa_off   = !saw_pa_on;
        record_tx_burst(&rec);
    }

    if (g_mmio.seq0_cb) {
        g_mmio.seq0_cb(g_mmio.seq0_ram, n_ram, g_mmio.seq0_spi, n_spi, g_mmio.seq0_ctx);
    }
}

static uint32_t apply_hi16_mask(uint32_t cur, uint32_t val)
{
    uint32_t mask = val >> 16;
    if (mask == 0u) {
        g_mmio.stats.pmu_rmw_clobbers++;
        return cur;
    }
    return (cur & ~mask) | ((val & 0xffffu) & mask);
}

uint32_t s2_mmio_on_read_shadow(uint32_t addr, bool *hit_tx_guard)
{
    uint32_t aligned = addr & ~3u;
    bool hit = check_rx_only_guard(aligned, false);
    if (hit_tx_guard) *hit_tx_guard = hit;

    /* PMCTRL 0x40001000 */
    if (aligned >= PMCTRL_BASE && aligned < PMCTRL_BASE + 0x400u) {
        return g_mmio.pmctrl[(aligned - PMCTRL_BASE) / 4u];
    }
    /* PMU 0x40004000 */
    if (aligned >= PMU_BASE && aligned < PMU_BASE + 0x1000u) {
        uint32_t off = aligned - PMU_BASE;
        switch (off) {
        case 0x008u: return g_mmio.pmu_unlock;
        case 0x020u: return g_mmio.pmu_dsp_pll;
        case 0x028u: return g_mmio.pmu_afe_hs;
        case 0x090u: return g_mmio.pmu_saradc_clk;
        case 0x0b4u: return 0u;
        case 0x0b8u: return 0u;
        /* Return low 16 bits only so hi16 write-enable writes always differ */
        case 0x0fcu: return g_mmio.pmu_clk_fc & 0xffffu;
        case 0x114u: return g_mmio.pmu_clk_114 & 0xffffu;
        case 0x118u: return g_mmio.pmu_clk_118 & 0xffffu;
        default:     return 0u;
        }
    }
    /* BUS_QOS / IOMUX 0x40005000 */
    if (aligned >= BUS_QOS_BASE && aligned < BUS_QOS_BASE + 0x1000u) {
        return g_mmio.bus_qos[(aligned - BUS_QOS_BASE) / 4u];
    }
    /* SYSREG 0x48040000 */
    if (aligned >= SYSREG_BASE && aligned < SYSREG_BASE + 0x100u) {
        return g_mmio.sysreg[(aligned - SYSREG_BASE) / 4u];
    }
    /* SARADC 0x48046000 */
    if (aligned >= SARADC_BASE && aligned < SARADC_BASE + 0x100u) {
        uint32_t off = aligned - SARADC_BASE;
        if (off == 0x50u) return g_mmio.saradc_stat;
        if (off == 0x54u) return 0u; /* W1C */
        if (off >= 0x58u && off < 0x70u) {
            uint32_t ch = (off - 0x58u) / 2u;
            return (uint32_t)g_mmio.adc_raw[ch] | ((uint32_t)g_mmio.adc_raw[ch + 1u] << 16);
        }
        if (off >= 0x88u && off < 0x94u) {
            uint32_t i  = (off - 0x88u) / 2u;
            uint16_t hi = (i + 1u < 5u) ? g_mmio.tsen_raw[i + 1u] : 0u;
            return (uint32_t)g_mmio.tsen_raw[i] | ((uint32_t)hi << 16);
        }
        if (off == 0xd4u) {
            uint32_t v = g_mmio.saradc_regs[off / 4u];
            g_mmio.saradc_regs[off / 4u] &= ~0x10u; /* auto-clear soft reset bit 4 */
            return v & ~0x10u;
        }
        if (off == 0xdcu) return 0u; /* self-clearing trigger */
        return g_mmio.saradc_regs[off / 4u];
    }
    /* AFE_CORE 0x48058000..0x48059fff */
    if (aligned >= AFE_BASE && aligned < AFE_BASE + 0x2000u) {
        return g_mmio.afe[(aligned - AFE_BASE) / 4u];
    }
    /* DWC3 0x49000000 */
    if (aligned >= DWC3_BASE && aligned < DWC3_BASE + 0x10000u) {
        uint32_t off = aligned - DWC3_BASE;
        if (off == 0xc40cu) {
            /* Set EHB (bit 31) while non-empty so writing `4u` always differs from read value */
            uint32_t c = g_mmio.dwc3_gevntcount & 0xfffcu;
            return c ? (c | 0x80000000u) : 0u;
        }
        if (off >= 0xc100u && off < 0xc200u) return g_mmio.dwc3_g[(off - 0xc100u) / 4u];
        if (off >= 0xc200u && off < 0xc300u) return g_mmio.dwc3_g[64u + (off - 0xc200u) / 4u];
        if (off >= 0xc400u && off < 0xc410u) return g_mmio.dwc3_d[32u + (off - 0xc400u) / 4u];
        if (off >= 0xc700u && off < 0xc740u) return g_mmio.dwc3_d[(off - 0xc700u) / 4u];
        if (off >= 0xc800u && off < 0xca00u) {
            uint32_t ep  = (off - 0xc800u) >> 4;
            uint32_t reg = ((off - 0xc800u) & 0x0fu) >> 2;
            return g_mmio.dwc3_ep[ep][reg];
        }
        return 0u;
    }
    /* USB3_PHY 0x49310000 */
    if (aligned >= USB3_PHY_BASE && aligned < USB3_PHY_BASE + 0x100u) {
        return g_mmio.usb3_phy[(aligned - USB3_PHY_BASE) / 4u];
    }
    /* MDM_CRG 0x50013000 */
    if (aligned >= MDM_CRG_BASE && aligned < MDM_CRG_BASE + 0x400u) {
        uint32_t off = aligned - MDM_CRG_BASE;
        switch (off) {
        case 0x008u: return g_mmio.crg_unlock;
        case 0x00cu: return 0u;
        case 0x014u: return g_mmio.crg_clk_en;
        case 0x018u:
        case 0x01cu:
        case 0x090u:
        case 0x094u:
        case 0x0f0u:
        case 0x0f4u:
        case 0x120u:
        case 0x124u: return 0u;
        case 0x160u: return g_mmio.crg_160;
        default:     return g_mmio.crg_extra[off / 4u];
        }
    }
    /* DUMP_DMA 0x50020000 */
    if (aligned >= DUMP_DMA_BASE && aligned < DUMP_DMA_BASE + 0x100u) {
        uint32_t off = aligned - DUMP_DMA_BASE;
        switch (off) {
        case 0x28u: return g_mmio.dma_ring_len;
        case 0x2cu: return g_mmio.dma_ring_base;
        case 0x30u: return 0u; /* pulse */
        case 0x38u: return g_mmio.dma_stop;
        case 0x5cu: return g_mmio.dma_wr_ptr;
        default:    return g_mmio.dma_regs[off / 4u];
        }
    }
    /* DSP_CTL 0x500d0000 */
    if (aligned >= DSP_CTL_BASE && aligned < DSP_CTL_BASE + 0x40u) {
        uint32_t off = aligned - DSP_CTL_BASE;
        switch (off) {
        case 0x04u: return g_mmio.dsp_boot_vec;
        case 0x08u: return g_mmio.dsp_stall;
        case 0x0cu: return 0u; /* self-clearing kick */
        default:    return g_mmio.dsp_ctl_extra[off / 4u];
        }
    }
    /* MDM_TMR / BB_TIMER_0 0x52000000 */
    if (aligned >= MDM_TMR_BASE && aligned < MDM_TMR_BASE + 0x200u) {
        uint32_t off = aligned - MDM_TMR_BASE;
        if (off == 0x28u)  return s2_clock_bb28();
        if (off == 0x2cu)  return s2_clock_bb_cycle();
        if (off == 0x130u) return 0u; /* W1 latch */
        return g_mmio.mdm_tmr[off / 4u];
    }
    /* MDM_SEQ0_CTRL 0x52000800 */
    if (aligned >= MDM_SEQ0_CTRL && aligned < MDM_SEQ0_CTRL + 0x40u) {
        uint32_t off = aligned - MDM_SEQ0_CTRL;
        if (off == 0x10u) return 0u; /* self-clearing trigger */
        return g_mmio.seq0_ctrl[off / 4u];
    }
    /* MDM_0C00 0x52000c00 */
    if (aligned >= MDM_0C00_BASE && aligned < MDM_0C00_BASE + 0x100u) {
        return g_mmio.mdm_0c00[(aligned - MDM_0C00_BASE) / 4u];
    }
    /* RFIC SPI0 / SPI1 */
    if ((aligned >= RFIC_SPI0_BASE && aligned < RFIC_SPI0_BASE + 0x800u) ||
        (aligned >= RFIC_SPI1_BASE && aligned < RFIC_SPI1_BASE + 0x800u)) {
        uint32_t port = (aligned >= RFIC_SPI1_BASE) ? 1u : 0u;
        uint32_t off  = aligned - (port ? RFIC_SPI1_BASE : RFIC_SPI0_BASE);
        struct s2_spi_state *sp = &g_mmio.spi[port];
        if (off == 0x10u) return sp->cfg;
        if (off == 0x14u) return sp->tx_word;
        if (off == 0x18u) return sp->rx_word;
        if (off == 0x1cu) return sp->ctrl;
        if (off >= 0x20u && off < 0x40u) return sp->regs_misc[(off - 0x20u) / 4u];
        if (off == 0x44u) {
            execute_spi_txn(port); /* read-on-poll invariant */
            return sp->status;
        }
        if (off == 0x50u) return 0u; /* W1C */
        return 0u;
    }
    /* RF_GPIO 0x5200c800 */
    if (aligned >= RF_GPIO_BASE && aligned < RF_GPIO_BASE + 0x100u) {
        return g_mmio.rf_gpio[(aligned - RF_GPIO_BASE) / 4u];
    }
    /* MDM_CLK 0x5200cc00 */
    if (aligned >= MDM_CLK_BASE && aligned < MDM_CLK_BASE + 0x100u) {
        return g_mmio.mdm_clk[(aligned - MDM_CLK_BASE) / 4u];
    }
    /* MDM_SEQ0_RAM & SPI */
    if (aligned >= MDM_SEQ0_RAM && aligned < MDM_SEQ0_RAM + SEQ0_RAM_WORDS * 4u) {
        return g_mmio.seq0_ram[(aligned - MDM_SEQ0_RAM) / 4u];
    }
    if (aligned >= MDM_SEQ0_SPI && aligned < MDM_SEQ0_SPI + SEQ0_SPI_WORDS * 4u) {
        return g_mmio.seq0_spi[(aligned - MDM_SEQ0_SPI) / 4u];
    }
    /* RXDFE global 0x52040000 */
    if (aligned >= RXDFE_GLOB_BASE && aligned < RXDFE_GLOB_BASE + 0x100u) {
        return g_mmio.rxdfe_glob[(aligned - RXDFE_GLOB_BASE) / 4u];
    }
    /* RXDFE lanes 0..3 */
    if (aligned >= RXDFE_LANE0_BASE && aligned < RXDFE_LANE0_BASE + 0x4000u) {
        uint32_t lane = (aligned - RXDFE_LANE0_BASE) >> 12;
        uint32_t off  = (aligned - RXDFE_LANE0_BASE) & 0xfffu;
        struct s2_rxdfe_lane *rl = &g_mmio.rxdfe_lane[lane];
        switch (off) {
        case 0x38u: return rl->pwr38;
        case 0x40u: return rl->hwpwr40;
        case 0xa0u: return rl->enable;
        case 0xa4u: return rl->desc_base;
        case 0xa8u: return rl->desc_slots;
        case 0xacu: return rl->stat_base;
        case 0xb0u: return rl->stat_slots;
        case 0xb4u: return 0u; /* submit doorbell */
        case 0xb8u: return rl->ticks;
        case 0xbcu: return rl->done;
        case 0xc0u: return rl->stat_widx;
        case 0xc4u: return rl->extra_c4;
        default:    return 0u;
        }
    }
    /* TXDFE 0x52080000..0x5209ffff */
    if (aligned >= TXDFE_BASE && aligned <= TXDFE_END) {
        if (aligned < TXDFE_BASE + 0x100u) {
            return g_mmio.txdfe_glob[(aligned - TXDFE_BASE) / 4u];
        }
        if (aligned >= 0x52081000u && aligned < 0x52081000u + 4u * 0x3000u) {
            uint32_t rel  = aligned - 0x52081000u;
            uint32_t lane = rel / 0x3000u;
            uint32_t off  = rel % 0x3000u;
            return g_mmio.txdfe_lane[lane][off / 4u];
        }
        return 0u;
    }
    /* TXBRP_TOP 0x520b0000..0x520b0fff */
    if (aligned >= TXBRP_BASE && aligned <= TXBRP_END) {
        return g_mmio.txbrp[(aligned - TXBRP_BASE) / 4u];
    }
    /* RFIC companion 0x52100000 / 0x52101000 */
    if (aligned == RFIC_COMP0_BASE + 0xf0u) return g_mmio.spi[0].comp_f0;
    if (aligned == RFIC_COMP1_BASE + 0xf0u) return g_mmio.spi[1].comp_f0;
    /* RXDFE_DOOR2 0x52110000 */
    if (aligned >= DOOR2_BASE && aligned < DOOR2_BASE + 0x100u) {
        uint32_t off = aligned - DOOR2_BASE;
        if (off == 0x24u) return g_mmio.door2_ctl;
        if (off >= 0x28u && off < 0x48u) {
            uint32_t l = (off - 0x28u) >> 3;
            return ((off & 4u) == 0u) ? g_mmio.door2_lane_word_addr[l]
                                      : g_mmio.door2_lane_ring_words[l];
        }
        if (off == 0xd0u) return g_mmio.door2_arm;
        if (off == 0xd8u) return g_mmio.door2_d8;
        if (off == 0xdcu) return g_mmio.door2_dc;
        if (off == 0xe4u) return g_mmio.door2_wr_cnt; /* monotonic */
        return g_mmio.door2_regs[off / 4u];
    }
    /* Cortex-M7 PPB 0xe0000000..0xe00fffff */
    if (aligned >= PPB_BASE && aligned < PPB_BASE + 0x100000u) {
        if (aligned == 0xe0001000u) return g_mmio.ppb_dwt_ctrl;
        if (aligned == 0xe0001004u) return s2_sim_cycles();
        if (aligned == 0xe0001fb0u) return g_mmio.ppb_dwt_lar;
        if (aligned == 0xe000ed90u) return 0x00001000u; /* 16 MPU regions */
        if (aligned == 0xe000ed94u) return g_mmio.ppb_mpu_ctrl;
        if (aligned == 0xe000ed98u) return g_mmio.ppb_mpu_rnr;
        if (aligned == 0xe000ed9cu) return g_mmio.ppb_mpu_rbar[g_mmio.ppb_mpu_rnr & 15u];
        if (aligned == 0xe000eda0u) return g_mmio.ppb_mpu_rasr[g_mmio.ppb_mpu_rnr & 15u];
        if (aligned == 0xe000edfcu) return g_mmio.ppb_demcr;
        if (aligned >= 0xe000ed00u && aligned < 0xe000ee00u) {
            return g_mmio.ppb_scb[(aligned - 0xe000ed00u) / 4u];
        }
        return 0u;
    }

    return 0u;
}

uint32_t s2_mmio_on_read(uint32_t addr)
{
    return s2_mmio_on_read_shadow(addr, NULL);
}

void s2_mmio_on_write_shadow(uint32_t addr, uint32_t val, bool skip_tx_guard)
{
    uint32_t aligned = addr & ~3u;
    (void)check_rx_only_guard(aligned, skip_tx_guard);

    /* PMCTRL 0x40001000 */
    if (aligned >= PMCTRL_BASE && aligned < PMCTRL_BASE + 0x400u) {
        g_mmio.pmctrl[(aligned - PMCTRL_BASE) / 4u] = val;
        return;
    }
    /* PMU 0x40004000 */
    if (aligned >= PMU_BASE && aligned < PMU_BASE + 0x1000u) {
        uint32_t off = aligned - PMU_BASE;
        if (off == 0x008u) {
            g_mmio.pmu_unlock = val;
            return;
        }
        if (off == 0x028u) {
            /* PMU_AFE_HANDSHAKE is written by rfic.c prior to unlocking 0x40004008 */
            g_mmio.pmu_afe_hs = val;
            if (val & (1u << 24)) g_mmio.pmu_afe_hs |= (1u << 31);
            return;
        }
        if (g_mmio.pmu_unlock != PMU_UNLOCK_MAGIC) {
            g_mmio.stats.pmu_lock_violations++;
            return;
        }
        switch (off) {
        case 0x020u: {
            g_mmio.pmu_dsp_pll = val;
            if (val & (1u << 24)) g_mmio.pmu_dsp_pll |= (1u << 31);
            uint32_t mult = val & 0x0fffu;
            if (mult > 0u) s2_clock_set_core_mhz(S2_CORE_DSP, (mult * 26u) / 2u);
            return;
        }
        case 0x090u: g_mmio.pmu_saradc_clk = val; return;
        case 0x0b4u:
        case 0x0b8u: return;
        case 0x0fcu:
            g_mmio.pmu_clk_fc = apply_hi16_mask(g_mmio.pmu_clk_fc, val);
            return;
        case 0x114u: {
            uint32_t mask = val >> 16;
            g_mmio.pmu_clk_114 = apply_hi16_mask(g_mmio.pmu_clk_114, val);
            if ((mask & 0x00f0u) && (((g_mmio.pmu_clk_114 >> 4) & 0x0fu) == 1u)) {
                s2_clock_set_core_mhz(S2_CORE_CP, S2_CLK_CP_MHZ_624);
            }
            return;
        }
        case 0x118u:
            g_mmio.pmu_clk_118 = apply_hi16_mask(g_mmio.pmu_clk_118, val);
            return;
        default:
            return;
        }
    }
    /* BUS_QOS / IOMUX 0x40005000 */
    if (aligned >= BUS_QOS_BASE && aligned < BUS_QOS_BASE + 0x1000u) {
        g_mmio.bus_qos[(aligned - BUS_QOS_BASE) / 4u] = val;
        return;
    }
    /* SYSREG 0x48040000 */
    if (aligned >= SYSREG_BASE && aligned < SYSREG_BASE + 0x100u) {
        g_mmio.sysreg[(aligned - SYSREG_BASE) / 4u] = val;
        return;
    }
    /* SARADC 0x48046000 */
    if (aligned >= SARADC_BASE && aligned < SARADC_BASE + 0x100u) {
        uint32_t off = aligned - SARADC_BASE;
        if (off == 0x54u) {
            g_mmio.saradc_stat &= ~val; /* W1C */
            return;
        }
        if (off == 0xdcu) {
            if (!g_mmio.saradc_fault) {
                if (val & 0x06u) g_mmio.saradc_tsen_running = true;
                if (val & 0x05u) g_mmio.saradc_stat |= SARADC_EOC_EXT;
                if ((val & 0x02u) || g_mmio.saradc_tsen_running) {
                    g_mmio.saradc_stat |= SARADC_EOC_TSEN;
                }
            }
            return;
        }
        if (off == 0xd4u && (val & 0x10u)) {
            g_mmio.saradc_stat         = 0u;
            g_mmio.saradc_tsen_running = false;
        }
        g_mmio.saradc_regs[off / 4u] = val;
        return;
    }
    /* AFE_CORE 0x48058000..0x48059fff */
    if (aligned >= AFE_BASE && aligned < AFE_BASE + 0x2000u) {
        uint32_t off = aligned - AFE_BASE;
        g_mmio.afe[off / 4u] = val;
        if (off == 0x100u) {
            if (val & 1u) g_mmio.afe[0x180u / 4u] |= 1u;
            else          g_mmio.afe[0x180u / 4u] &= ~1u;
        }
        return;
    }
    /* DWC3 0x49000000 */
    if (aligned >= DWC3_BASE && aligned < DWC3_BASE + 0x10000u) {
        uint32_t off = aligned - DWC3_BASE;
        if (off == 0xc40cu) {
            uint32_t dec = val & 0xfffcu;
            g_mmio.dwc3_gevntcount = (g_mmio.dwc3_gevntcount > dec)
                                   ? (g_mmio.dwc3_gevntcount - dec) : 0u;
            if (g_mmio.dwc3_cb) g_mmio.dwc3_cb(aligned, val, g_mmio.dwc3_ctx);
            return;
        }
        if (off == 0xc704u) { /* DCTL */
            uint32_t v = val & ~(1u << 30); /* auto-clear CSFTRST */
            if (val & (1u << 30)) {
                g_mmio.dwc3_gevntcount = 0u;
            }
            g_mmio.dwc3_d[0x04u / 4u] = v;
            uint32_t dsts = g_mmio.dwc3_usb_speed & 0x07u;
            if ((v & (1u << 31)) == 0u) dsts |= (1u << 22); /* DEVCTRLHLT */
            g_mmio.dwc3_d[0x0cu / 4u] = dsts;
            if (g_mmio.dwc3_cb) g_mmio.dwc3_cb(aligned, val, g_mmio.dwc3_ctx);
            return;
        }
        if (off == 0xc720u) { /* DALEPENA */
            g_mmio.dwc3_d[0x20u / 4u] = val;
            if (g_mmio.dwc3_cb) g_mmio.dwc3_cb(aligned, val, g_mmio.dwc3_ctx);
            return;
        }
        if (off >= 0xc100u && off < 0xc200u) {
            g_mmio.dwc3_g[(off - 0xc100u) / 4u] = val;
            return;
        }
        if (off >= 0xc200u && off < 0xc300u) {
            g_mmio.dwc3_g[64u + (off - 0xc200u) / 4u] = val;
            return;
        }
        if (off >= 0xc400u && off < 0xc410u) {
            g_mmio.dwc3_d[32u + (off - 0xc400u) / 4u] = val;
            return;
        }
        if (off >= 0xc700u && off < 0xc740u) {
            g_mmio.dwc3_d[(off - 0xc700u) / 4u] = val;
            return;
        }
        if (off >= 0xc800u && off < 0xca00u) {
            uint32_t ep  = (off - 0xc800u) >> 4;
            uint32_t reg = ((off - 0xc800u) & 0x0fu) >> 2;
            if (reg == 3u && (val & (1u << 10))) {
                /* DEPCMD.CMDACT: clear CMDACT, status=0, nonzero rsc_idx 1..15 in [22:16] */
                uint32_t rsc = (ep & 0x0fu) + 1u;
                uint32_t resp = (val & ~((1u << 10) | (0x0fu << 12) | (0x7fu << 16)))
                              | (rsc << 16);
                g_mmio.dwc3_ep[ep][3] = resp;
                if (g_mmio.dwc3_cb) g_mmio.dwc3_cb(aligned, val, g_mmio.dwc3_ctx);
                return;
            }
            g_mmio.dwc3_ep[ep][reg] = val;
            return;
        }
        return;
    }
    /* USB3_PHY 0x49310000 */
    if (aligned >= USB3_PHY_BASE && aligned < USB3_PHY_BASE + 0x100u) {
        g_mmio.usb3_phy[(aligned - USB3_PHY_BASE) / 4u] = val;
        return;
    }
    /* MDM_CRG 0x50013000 */
    if (aligned >= MDM_CRG_BASE && aligned < MDM_CRG_BASE + 0x400u) {
        uint32_t off = aligned - MDM_CRG_BASE;
        if (off == 0x008u) {
            g_mmio.crg_unlock = val;
            return;
        }
        switch (off) {
        case 0x00cu: g_mmio.crg_clk_en |= val; return;
        case 0x018u:
        case 0x01cu:
            if ((val & 0x40u) && g_mmio.dsp_stall == 0u) {
                g_mmio.dsp_rst_while_unstalled++;
            }
            g_mmio.crg_dsp_rst |= val;
            return;
        case 0x090u:
        case 0x094u:
            g_mmio.crg_dsp_rst &= ~val;
            return;
        case 0x0f0u: g_mmio.crg_rxdfe_rst |= val; return;
        case 0x0f4u: g_mmio.crg_rxdfe_rst &= ~val; return;
        case 0x120u: g_mmio.crg_dma_rst |= val; return;
        case 0x124u: g_mmio.crg_dma_rst &= ~val; return;
        case 0x160u: g_mmio.crg_160 = val; return;
        default:     g_mmio.crg_extra[off / 4u] = val; return;
        }
    }
    /* DUMP_DMA 0x50020000 */
    if (aligned >= DUMP_DMA_BASE && aligned < DUMP_DMA_BASE + 0x100u) {
        uint32_t off = aligned - DUMP_DMA_BASE;
        switch (off) {
        case 0x28u: g_mmio.dma_ring_len  = val; return;
        case 0x2cu: g_mmio.dma_ring_base = val; return;
        case 0x30u:
            if (val & 1u) {
                g_mmio.dma_offset = 0u;
                g_mmio.dma_wr_ptr = g_mmio.dma_ring_base;
                g_mmio.stats.dump_dma_arms++;
            }
            return;
        case 0x38u: g_mmio.dma_stop = val; return;
        case 0x5cu:
            g_mmio.dma_wr_ptr = val;
            g_mmio.dma_offset = (val >= g_mmio.dma_ring_base && g_mmio.dma_ring_len > 0u)
                              ? ((val - g_mmio.dma_ring_base) % g_mmio.dma_ring_len) : 0u;
            return;
        default: g_mmio.dma_regs[off / 4u] = val; return;
        }
    }
    /* DSP_CTL 0x500d0000 */
    if (aligned >= DSP_CTL_BASE && aligned < DSP_CTL_BASE + 0x40u) {
        uint32_t off = aligned - DSP_CTL_BASE;
        switch (off) {
        case 0x04u: g_mmio.dsp_boot_vec = val; return;
        case 0x08u: g_mmio.dsp_stall    = val; return;
        case 0x0cu:
            if (val == 0x20u && g_mmio.dsp_stall == 0u) {
                g_mmio.stats.dsp_kicks++;
                if (g_mmio.dsp_kick_cb) {
                    g_mmio.dsp_kick_cb(g_mmio.dsp_boot_vec, g_mmio.dsp_kick_ctx);
                }
            }
            return;
        default: g_mmio.dsp_ctl_extra[off / 4u] = val; return;
        }
    }
    /* MDM_TMR 0x52000000 */
    if (aligned >= MDM_TMR_BASE && aligned < MDM_TMR_BASE + 0x200u) {
        uint32_t off = aligned - MDM_TMR_BASE;
        if (off == 0x130u) return; /* snapshot latch pulse */
        g_mmio.mdm_tmr[off / 4u] = val;
        return;
    }
    /* MDM_SEQ0_CTRL 0x52000800 */
    if (aligned >= MDM_SEQ0_CTRL && aligned < MDM_SEQ0_CTRL + 0x40u) {
        uint32_t off = aligned - MDM_SEQ0_CTRL;
        if (off == 0x10u) {
            if (val & 1u) execute_seq0();
            return;
        }
        g_mmio.seq0_ctrl[off / 4u] = val;
        return;
    }
    /* MDM_0C00 0x52000c00 */
    if (aligned >= MDM_0C00_BASE && aligned < MDM_0C00_BASE + 0x100u) {
        g_mmio.mdm_0c00[(aligned - MDM_0C00_BASE) / 4u] = val;
        return;
    }
    /* RFIC SPI0 / SPI1 */
    if ((aligned >= RFIC_SPI0_BASE && aligned < RFIC_SPI0_BASE + 0x800u) ||
        (aligned >= RFIC_SPI1_BASE && aligned < RFIC_SPI1_BASE + 0x800u)) {
        uint32_t port = (aligned >= RFIC_SPI1_BASE) ? 1u : 0u;
        uint32_t off  = aligned - (port ? RFIC_SPI1_BASE : RFIC_SPI0_BASE);
        struct s2_spi_state *sp = &g_mmio.spi[port];
        if (off == 0x10u) { sp->cfg = val; return; }
        if (off == 0x14u) { sp->tx_word = val; return; }
        if (off == 0x1cu) {
            sp->ctrl = val;
            if (val & 1u) sp->go_pending = true;
            return;
        }
        if (off >= 0x20u && off < 0x40u) { sp->regs_misc[(off - 0x20u) / 4u] = val; return; }
        if (off == 0x50u) { sp->status &= ~val; return; }
        return;
    }
    /* RF_GPIO 0x5200c800 */
    if (aligned >= RF_GPIO_BASE && aligned < RF_GPIO_BASE + 0x100u) {
        uint32_t off = aligned - RF_GPIO_BASE;
        if (off == 0x18u) {
            uint32_t old_b2 = g_mmio.rf_gpio[off / 4u];
            uint32_t cur_b1 = g_mmio.rf_gpio[0x14u / 4u];
            if ((val & 0xffu) != (old_b2 & 0xffu) && fem_pa_active(cur_b1)) {
                g_mmio.stats.cold_sw_violations++;
            }
        }
        g_mmio.rf_gpio[off / 4u] = val;
        return;
    }
    /* MDM_CLK 0x5200cc00 */
    if (aligned >= MDM_CLK_BASE && aligned < MDM_CLK_BASE + 0x100u) {
        g_mmio.mdm_clk[(aligned - MDM_CLK_BASE) / 4u] = val;
        return;
    }
    /* MDM_SEQ0_RAM & SPI */
    if (aligned >= MDM_SEQ0_RAM && aligned < MDM_SEQ0_RAM + SEQ0_RAM_WORDS * 4u) {
        g_mmio.seq0_ram[(aligned - MDM_SEQ0_RAM) / 4u] = val;
        return;
    }
    if (aligned >= MDM_SEQ0_SPI && aligned < MDM_SEQ0_SPI + SEQ0_SPI_WORDS * 4u) {
        g_mmio.seq0_spi[(aligned - MDM_SEQ0_SPI) / 4u] = val;
        return;
    }
    /* RXDFE global */
    if (aligned >= RXDFE_GLOB_BASE && aligned < RXDFE_GLOB_BASE + 0x100u) {
        g_mmio.rxdfe_glob[(aligned - RXDFE_GLOB_BASE) / 4u] = val;
        return;
    }
    /* RXDFE lanes 0..3 */
    if (aligned >= RXDFE_LANE0_BASE && aligned < RXDFE_LANE0_BASE + 0x4000u) {
        uint32_t lane = (aligned - RXDFE_LANE0_BASE) >> 12;
        uint32_t off  = (aligned - RXDFE_LANE0_BASE) & 0xfffu;
        struct s2_rxdfe_lane *rl = &g_mmio.rxdfe_lane[lane];
        switch (off) {
        case 0x38u: rl->pwr38      = val; return;
        case 0x40u: rl->hwpwr40    = val; return;
        case 0xa0u: rl->enable     = val; return;
        case 0xa4u: rl->desc_base  = val; return;
        case 0xa8u: rl->desc_slots = val; return;
        case 0xacu: rl->stat_base  = val; return;
        case 0xb0u: rl->stat_slots = val; return;
        case 0xb4u: rl->submitted += val; return;
        case 0xb8u: rl->ticks      = val; return;
        case 0xbcu: rl->done       = val; return;
        case 0xc0u: rl->stat_widx  = val; return;
        case 0xc4u: rl->extra_c4   = val; return;
        default:    return;
        }
    }
    /* TXDFE */
    if (aligned >= TXDFE_BASE && aligned <= TXDFE_END) {
        if (aligned < TXDFE_BASE + 0x100u) {
            g_mmio.txdfe_glob[(aligned - TXDFE_BASE) / 4u] = val;
            return;
        }
        if (aligned >= 0x52081000u && aligned < 0x52081000u + 4u * 0x3000u) {
            uint32_t rel  = aligned - 0x52081000u;
            uint32_t lane = rel / 0x3000u;
            uint32_t off  = rel % 0x3000u;
            g_mmio.txdfe_lane[lane][off / 4u] = val;
        }
        return;
    }
    /* TXBRP_TOP */
    if (aligned >= TXBRP_BASE && aligned <= TXBRP_END) {
        g_mmio.txbrp[(aligned - TXBRP_BASE) / 4u] = val;
        return;
    }
    /* RFIC companion */
    if (aligned == RFIC_COMP0_BASE + 0xf0u) { g_mmio.spi[0].comp_f0 = val; return; }
    if (aligned == RFIC_COMP1_BASE + 0xf0u) { g_mmio.spi[1].comp_f0 = val; return; }
    /* RXDFE_DOOR2 */
    if (aligned >= DOOR2_BASE && aligned < DOOR2_BASE + 0x100u) {
        uint32_t off = aligned - DOOR2_BASE;
        if (off == 0x24u) { g_mmio.door2_ctl = val; return; }
        if (off >= 0x28u && off < 0x48u) {
            uint32_t l = (off - 0x28u) >> 3;
            if ((off & 4u) == 0u) g_mmio.door2_lane_word_addr[l]  = val;
            else                  g_mmio.door2_lane_ring_words[l] = val;
            return;
        }
        if (off == 0xd0u) {
            g_mmio.door2_arm = val;
            if (val & 1u) {
                /* Cursor resets to 0 on arm, while DOOR2_WR_CNT (+0xe4) stays strictly monotonic! */
                g_mmio.door2_cursor = 0u;
                g_mmio.stats.door2_arms++;
            }
            return;
        }
        if (off == 0xd8u) { g_mmio.door2_d8 = val; return; }
        if (off == 0xdcu) { g_mmio.door2_dc = val; return; }
        if (off == 0xe4u) { return; } /* read-only hardware counter */
        g_mmio.door2_regs[off / 4u] = val;
        return;
    }
    /* Cortex-M7 PPB */
    if (aligned >= PPB_BASE && aligned < PPB_BASE + 0x100000u) {
        if (aligned == 0xe0001000u) { g_mmio.ppb_dwt_ctrl = val; return; }
        if (aligned == 0xe0001fb0u) { g_mmio.ppb_dwt_lar  = val; return; }
        if (aligned == 0xe000ed94u) { g_mmio.ppb_mpu_ctrl = val; return; }
        if (aligned == 0xe000ed98u) { g_mmio.ppb_mpu_rnr  = val; return; }
        if (aligned == 0xe000ed9cu) { g_mmio.ppb_mpu_rbar[g_mmio.ppb_mpu_rnr & 15u] = val; return; }
        if (aligned == 0xe000eda0u) { g_mmio.ppb_mpu_rasr[g_mmio.ppb_mpu_rnr & 15u] = val; return; }
        if (aligned == 0xe000edfcu) { g_mmio.ppb_demcr    = val; return; }
        if (aligned >= 0xe000ed00u && aligned < 0xe000ee00u) {
            g_mmio.ppb_scb[(aligned - 0xe000ed00u) / 4u] = val;
        }
        return;
    }
}

void s2_mmio_on_write(uint32_t addr, uint32_t val)
{
    s2_mmio_on_write_shadow(addr, val, false);
}

void s2_mmio_set_temps(int16_t pa0_c, int16_t pa1_c, int16_t die_d10)
{
    g_mmio.adc_raw[5] = encode_ntc_raw10(pa0_c); /* PA0 = SARADC ch 5 */
    g_mmio.adc_raw[4] = encode_ntc_raw10(pa1_c); /* PA1 = SARADC ch 4 */
    encode_tsen_raw10(die_d10, g_mmio.tsen_raw);
}

void s2_mmio_set_saradc_fault(bool stuck)
{
    g_mmio.saradc_fault = stuck;
    if (stuck) g_mmio.saradc_stat = 0u;
}

void s2_mmio_set_rfic_rc(uint8_t phys_port, uint8_t rc_code)
{
    if (phys_port < 2u) g_mmio.spi[phys_port].rc_code = (uint8_t)(rc_code & 0x1fu);
}

void s2_mmio_set_rfic_dc(uint8_t ant, int16_t dc_i, int16_t dc_q)
{
    if (ant < 4u) {
        g_mmio.rfic_dc_i[ant] = dc_i;
        g_mmio.rfic_dc_q[ant] = dc_q;
    }
}

void s2_mmio_set_spi_fail(bool fail)
{
    g_mmio.spi_fail = fail;
}

void s2_mmio_set_usb_speed(uint32_t dsts_speed)
{
    g_mmio.dwc3_usb_speed = dsts_speed & 0x07u;
    uint32_t hlt = g_mmio.dwc3_d[0x0cu / 4u] & (1u << 22);
    g_mmio.dwc3_d[0x0cu / 4u] = hlt | g_mmio.dwc3_usb_speed;
}

void s2_mmio_dwc3_add_evcnt(uint32_t bytes)
{
    s2_bus_flush_mmio();
    g_mmio.dwc3_gevntcount += bytes & 0xfffcu;
}

void s2_mmio_tick(uint64_t now_bb64)
{
    (void)now_bb64;
    if (!g_mmio.saradc_fault && g_mmio.saradc_tsen_running) {
        g_mmio.saradc_stat |= SARADC_EOC_TSEN;
    }
}

uint32_t s2_mmio_rfic_tuned_khz(uint8_t phys_port)
{
    s2_bus_flush_mmio();
    if (phys_port >= 2u) return 0u;
    const uint8_t *r0 = g_mmio.spi[phys_port].bank_regs[0];
    uint32_t divider = (uint32_t)r0[0x07] | (((uint32_t)r0[0x06] & 0x03u) << 8);
    uint32_t frac    = (uint32_t)r0[0x04]
                     | ((uint32_t)r0[0x05] << 8)
                     | ((((uint32_t)r0[0x06] >> 2) & 0x3fu) << 16);
    if (divider == 0u) return 0u;
    /* Inverse of fpvos_l1c_band4_pll(): (divider + 64 + frac / 2^21) * 52,000 kHz */
    uint64_t num = ((uint64_t)(divider + 64u) * (1ULL << 21) + (uint64_t)frac) * 52000ULL;
    return (uint32_t)((num + (1ULL << 20)) >> 21);
}

uint8_t s2_mmio_rfic_gain_byte(uint8_t ant)
{
    s2_bus_flush_mmio();
    if (ant >= 4u) return 0u;
    uint32_t logical_port = ant >> 1;
    uint32_t phys_port = (g_mmio.board == S2_BOARD_N3) ? (logical_port ^ 1u) : logical_port;
    uint8_t reg = (ant & 1u) ? 0x2du : 0x25u;
    return g_mmio.spi[phys_port].bank_regs[0][reg];
}

uint32_t s2_mmio_door2_wr_cnt(void)
{
    s2_bus_flush_mmio();
    return g_mmio.door2_wr_cnt;
}

uint32_t s2_mmio_dump_dma_wr_ptr(void)
{
    s2_bus_flush_mmio();
    return g_mmio.dma_wr_ptr;
}

void s2_mmio_door2_commit_samples(uint32_t n_samps_per_ant)
{
    s2_bus_flush_mmio();
    if (n_samps_per_ant == 0u) return;
    g_mmio.door2_wr_cnt += n_samps_per_ant;
    uint32_t ring_words = g_mmio.door2_lane_ring_words[0];
    if (ring_words > 0u) {
        g_mmio.door2_cursor = (g_mmio.door2_cursor + n_samps_per_ant) % ring_words;
    }
}

void s2_mmio_dump_dma_commit_bytes(uint32_t n_bytes)
{
    s2_bus_flush_mmio();
    if (n_bytes == 0u || g_mmio.dma_stop != 0u || g_mmio.dma_ring_len == 0u) return;
    g_mmio.dma_offset = (g_mmio.dma_offset + n_bytes) % g_mmio.dma_ring_len;
    g_mmio.dma_wr_ptr = g_mmio.dma_ring_base + g_mmio.dma_offset;
}

void s2_mmio_rxdfe_complete_desc(uint32_t ant_mask, uint32_t clip_stat11, uint32_t hw_pwr24)
{
    s2_bus_flush_mmio();
    for (uint32_t l = 0u; l < 4u; l++) {
        if (!(ant_mask & (1u << l))) continue;
        struct s2_rxdfe_lane *rl = &g_mmio.rxdfe_lane[l];
        rl->hwpwr40 = hw_pwr24 & 0x00ffffffu;
        uint32_t slots = rl->stat_slots ? rl->stat_slots : RXDFE_STAT_SLOTS;
        uint32_t slot  = rl->stat_widx % slots;
        if (rl->stat_base != 0u) {
            uint32_t addr = rl->stat_base + (slot * RXDFE_STAT_WORDS + 11u) * 4u;
            (void)s2_bus_write(addr, &clip_stat11, sizeof(clip_stat11));
        }
        rl->stat_widx++;
        rl->done++;
    }
}

void s2_mmio_set_dsp_kick_cb(s2_dsp_kick_cb cb, void *ctx)
{
    g_mmio.dsp_kick_cb  = cb;
    g_mmio.dsp_kick_ctx = ctx;
}

void s2_mmio_set_seq0_cb(s2_seq0_fire_cb cb, void *ctx)
{
    g_mmio.seq0_cb  = cb;
    g_mmio.seq0_ctx = ctx;
}

void s2_mmio_set_dwc3_cb(s2_dwc3_event_cb cb, void *ctx)
{
    g_mmio.dwc3_cb  = cb;
    g_mmio.dwc3_ctx = ctx;
}

const s2_mmio_stats_t *s2_mmio_stats(void)
{
    s2_bus_flush_mmio();
    return &g_mmio.stats;
}

uint32_t s2_mmio_read_spi_trace(s2_spi_txn_t *out, uint32_t max_n)
{
    s2_bus_flush_mmio();
    if (!out || max_n == 0u) return 0u;
    uint32_t n = (g_mmio.spi_trace_count < max_n) ? g_mmio.spi_trace_count : max_n;
    uint32_t start = (g_mmio.spi_trace_head + SPI_TRACE_CAP - g_mmio.spi_trace_count) % SPI_TRACE_CAP;
    for (uint32_t i = 0u; i < n; i++) {
        out[i] = g_mmio.spi_trace[(start + i) % SPI_TRACE_CAP];
    }
    return n;
}

uint32_t s2_mmio_read_tx_trace(s2_tx_burst_rec_t *out, uint32_t max_n)
{
    s2_bus_flush_mmio();
    if (!out || max_n == 0u) return 0u;
    uint32_t n = (g_mmio.tx_trace_count < max_n) ? g_mmio.tx_trace_count : max_n;
    uint32_t start = (g_mmio.tx_trace_head + TX_TRACE_CAP - g_mmio.tx_trace_count) % TX_TRACE_CAP;
    for (uint32_t i = 0u; i < n; i++) {
        out[i] = g_mmio.tx_trace[(start + i) % TX_TRACE_CAP];
    }
    return n;
}

void s2_mmio_clear_traces(void)
{
    g_mmio.spi_trace_head  = 0u;
    g_mmio.spi_trace_count = 0u;
    g_mmio.tx_trace_head   = 0u;
    g_mmio.tx_trace_count  = 0u;
}
