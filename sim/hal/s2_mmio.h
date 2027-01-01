/* SPDX-License-Identifier: MIT */
/*
 * s2_mmio.h — Clean-room behavioral MMIO register model for Sparrow2 peripherals.
 */
#ifndef S2_MMIO_H
#define S2_MMIO_H

#include <stdbool.h>
#include <stdint.h>
#include "s2_bus.h"

/* RFIC SPI transaction trace (clean-room verification of Band-4 PLL/LPF/gain/DCOC/TX-off) */
typedef struct s2_spi_txn {
    uint64_t bb_tick;
    uint8_t  port;     /* physical SPI port 0 (0x52008800) or 1 (0x52009000) */
    uint8_t  bank;
    uint8_t  reg;
    uint8_t  val;
    bool     is_read;
    uint8_t  gpio_b1;  /* RF_GPIO_BANK1 snapshot at txn time */
    uint8_t  gpio_b2;  /* RF_GPIO_BANK2 snapshot at txn time */
} s2_spi_txn_t;

typedef struct s2_tx_burst_rec {
    uint64_t start_bb;
    uint64_t end_bb;
    uint32_t duration_ticks;
    uint32_t tx_lane_mask;
    uint8_t  rfic_gain_ch0;
    uint8_t  rfic_gain_ch1;
    uint8_t  fem_b1_peak;
    uint8_t  fem_b2_tx;
    uint8_t  fem_b2_rx_restore;
    bool     cold_switch_ok;
    bool     loopback_pa_off;
    uint32_t shmem_addr;
    uint32_t n_samples;
} s2_tx_burst_rec_t;

typedef struct s2_mmio_stats {
    uint32_t tx_forbidden_hits;   /* touches to 0x52080000..0x5209ffff or 0x520b0000..0x520b0fff in rx_only */
    uint32_t tx_dac_hits;         /* touches to 0x480580a0..0x480580ac or 0x48059400..0x480597ff in rx_only */
    uint32_t pmu_lock_violations; /* writes to PMU regs while 0x40004008 != 0x00736867 */
    uint32_t cold_sw_violations;  /* SPDT 0x5200c818 changed while FEM PA on in 0x5200c814 */
    uint32_t pmu_rmw_clobbers;    /* 0x400040fc / 0x40004114 / 0x40004118 writes missing hi16 enable mask */
    uint32_t spi_txns;
    uint32_t tx_bursts;
    uint32_t dsp_kicks;
    uint32_t door2_arms;
    uint32_t dump_dma_arms;
} s2_mmio_stats_t;

void s2_mmio_init(s2_board_t board, bool rx_only);
void s2_mmio_reset(void);

/* Bus-to-MMIO dispatch entrypoints (used by s2_bus.c and direct unit tests) */
uint32_t s2_mmio_on_read(uint32_t addr);
void     s2_mmio_on_write(uint32_t addr, uint32_t val);
/* Shadow-aware variants preventing double-counting TX guard hits on write statements */
uint32_t s2_mmio_on_read_shadow(uint32_t addr, bool *hit_tx_guard);
void     s2_mmio_on_write_shadow(uint32_t addr, uint32_t val, bool skip_tx_guard);

/* Environmental / sensor injection hooks */
void s2_mmio_set_temps(int16_t pa0_c, int16_t pa1_c, int16_t die_d10);
void s2_mmio_set_saradc_fault(bool stuck);
void s2_mmio_set_rfic_rc(uint8_t phys_port, uint8_t rc_code); /* default 17 (0x31 = RC_DONE | 17) */
void s2_mmio_set_rfic_dc(uint8_t ant, int16_t dc_i, int16_t dc_q);
void s2_mmio_set_spi_fail(bool fail);
void s2_mmio_set_usb_speed(uint32_t dsts_speed); /* DWC3_SPEED_SUPER (4) or HIGH (0) */
void s2_mmio_dwc3_add_evcnt(uint32_t bytes);     /* advance DWC3_GEVNTCOUNT0 on evbuf push */

/* Peripheral progression hooks */
void     s2_mmio_tick(uint64_t now_bb64);
uint32_t s2_mmio_rfic_tuned_khz(uint8_t phys_port);
uint8_t  s2_mmio_rfic_gain_byte(uint8_t ant);
uint32_t s2_mmio_door2_wr_cnt(void);
uint32_t s2_mmio_dump_dma_wr_ptr(void);
void     s2_mmio_door2_commit_samples(uint32_t n_samps_per_ant);
void     s2_mmio_dump_dma_commit_bytes(uint32_t n_bytes);
void     s2_mmio_rxdfe_complete_desc(uint32_t ant_mask, uint32_t clip_stat11, uint32_t hw_pwr24);

/* Hooks registered by Wave 3 (sim_dsp, sim_usb) and Wave 4 (sim_air) */
typedef void (*s2_dsp_kick_cb)(uint32_t boot_vec, void *ctx);
typedef void (*s2_seq0_fire_cb)(const uint32_t *seq_ram, uint32_t n_ram,
                                const uint32_t *spi_fifo, uint32_t n_spi, void *ctx);
typedef void (*s2_dwc3_event_cb)(uint32_t reg_addr, uint32_t val, void *ctx);
void s2_mmio_set_dsp_kick_cb(s2_dsp_kick_cb cb, void *ctx);
void s2_mmio_set_seq0_cb(s2_seq0_fire_cb cb, void *ctx);
void s2_mmio_set_dwc3_cb(s2_dwc3_event_cb cb, void *ctx);

/* Trace & stats inspection */
const s2_mmio_stats_t *s2_mmio_stats(void);
uint32_t s2_mmio_read_spi_trace(s2_spi_txn_t *out, uint32_t max_n);
uint32_t s2_mmio_read_tx_trace(s2_tx_burst_rec_t *out, uint32_t max_n);
void     s2_mmio_clear_traces(void);

#endif /* S2_MMIO_H */
