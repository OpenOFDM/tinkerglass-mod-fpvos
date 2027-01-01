/* SPDX-License-Identifier: MIT */
/*
 * rxdfe.c — Standalone 4-lane RXDFE descriptor ring, 122.88 MHz BB_TIMER_0,
 * circular IQ_RING_BASE (0x732e0000) DMA pump, and optional FIQ1 (0x73280000) publisher.
 *
 * Supports 15.36 MS/s, 11.2 MS/s (5 MHz fpvOS), 22.4 MS/s (10 MHz fpvOS), 27.0 MS/s,
 * and 17.0 MS/s in 2-ant 16-bit (0x03/0x0c) or 4-ant 8-bit (0x0f) modes, with hardware
 * RXDFE DCOC enabled (d[6] bit 22 = 0).
 */
#include "s2_cm7.h"
#include "../../../include/fpvos_l1c_lite.h"

#ifndef S2_PHYS_PTR
#define S2_PHYS_PTR(T, addr)        ((T *)(uintptr_t)(addr))
#endif
#ifndef S2_L1C_LOCAL_TO_GLOBAL
#define S2_L1C_LOCAL_TO_GLOBAL(ptr) ((uint32_t)(uintptr_t)(ptr) + 0x51200000u)
#endif

#define RXDFE_GLOB_BASE   0x52040000u
#define RXDFE_LANE0_BASE  0x52041000u
#define RXDFE_LANE_STRIDE 0x00001000u
#define RXDFE_NUM_LANES   4u
#define RXDFE_POWER_REG(i)  (0x52041038u + 0x1000u * (i))
#define RXDFE_HWPWR_REG(i)  (0x52041040u + 0x1000u * (i))
#define DOOR2_BASE          ((uint32_t)TG_S2DSP_RXDFE_DOOR2_BASE)
#define DOOR2_WR_CNT        ((uint32_t)TG_S2DSP_RXDFE_DOOR2_WR_CNT)
#define DOOR2_LANE_STRIDE   ((uint32_t)TG_S2DSP_RXDFE_DOOR2_LANE_STRIDE)
#define DOOR2_RING_WORDS    ((uint32_t)TG_S2DSP_RXDFE_DOOR2_RING_WORDS)
#define DOOR2_RING_LONG     ((uint32_t)TG_S2DSP_RXDFE_DOOR2_RING_WORDS_LONG)

#define MDM_TMR_BASE      0x52000000u
#define BB_TIMER_0_REG    0x52000028u
#define BB_TIMER_0_LATCH  0x52000130u /* bit 0 = write-1 snapshot latch into 0x52000028/2c */

/* Snapshot-latch and read the live 122.88 MHz hardware baseband timer (sf[31:20]:tick[19:0]). */
static inline uint32_t bb_timer_read(void)
{
    S2_REG32(BB_TIMER_0_LATCH) |= 1u;
    cm7_dsb();
    return S2_REG32(BB_TIMER_0_REG);
}
#define MDM_SEQ0_CTRL     0x52000800u
#define MDM_SEQ0_RAM      0x5200d000u
#define MDM_CLK_BASE      0x5200cc50u
#define MDM_RST_BASE      0x50013000u
#define DUMP_DMA_BASE     0x50020000u
#define BUS_QOS_BASE      0x40005000u
#define DTCM_TO_GLOBAL    0x51200000u /* L1C DTCM 0x200xxxxx -> global 0x712xxxxx */

#define RXDFE_DESC_SLOTS  32u
#define RXDFE_STAT_SLOTS  16u
#define RXDFE_DESC_WORDS  40u
#define RXDFE_STAT_WORDS  36u
#define RXDFE_Q_TARGET    4u

#define IQ_RING_DEFAULT   ((uint32_t)TG_S2DSP_IQ_RING_BASE) /* as ap_fpvos.c's IQ_RING_BASE; four long rings end at 0x733f8000 */
#define FIQ_RING_BASE     0x73280000u
#define FIQ_RING_SLOTS    4u
#define FIQ_SLOT_BYTES    0x10000u
#define FIQ_HDR_BYTES     64u
#define FIQ_PAYLOAD_BYTES 0xf000u
#define FIQ_SEQ_TAIL_OFF  0xfffcu
#define FIQ_MAGIC_WORD    0x31514946u

__attribute__((aligned(64)))
static uint32_t g_rx_desc_ring[RXDFE_NUM_LANES][RXDFE_DESC_SLOTS][RXDFE_DESC_WORDS];

__attribute__((aligned(64)))
static uint32_t g_rx_stat_ring[RXDFE_NUM_LANES][RXDFE_STAT_SLOTS][RXDFE_STAT_WORDS];

static uint32_t g_rx_active_mask;
static uint32_t g_rx_rate_mode;
static uint32_t g_rx_resamp_step;
static uint32_t g_rx_nco_step;
static uint32_t g_rx_ring_base;
static uint32_t g_rx_ring_len;
static uint32_t g_rx_block_bytes;
static uint32_t g_rx_submitted[RXDFE_NUM_LANES];
static uint32_t g_rx_seq[RXDFE_NUM_LANES];
static uint32_t g_rx_fiq_rd_blk;
static uint32_t g_rx_door2_en;
static uint32_t g_rx_door2_wr0;
static uint32_t g_rx_door2_long;     /* asked for: FPVOS_L1C_FLAG_LONG */
static uint32_t g_rx_door2_is_long;  /* the rings as they are armed (nothing here may start as other than 0) */
static uint8_t  g_rx_iqmc_en[RXDFE_NUM_LANES];
static int16_t  g_rx_iqmc_w5[RXDFE_NUM_LANES];
static uint16_t g_rx_iqmc_w6[RXDFE_NUM_LANES];
static uint8_t  g_rx_iqmc_gen;
#define g_rx_door2_words (g_rx_door2_is_long ? DOOR2_RING_LONG : DOOR2_RING_WORDS)
static int      g_rx_timer_started;
static __attribute__((minsize)) void rxdfe_stop(void);

/* Symbolic Sparrow2 RXDFE 40-word descriptor bitfields (matching docs/SPARROW2_RXDFE.md). */
#define RXDFE_D0_SEG(cp0, fft_log2, cp1) (((uint32_t)(cp1) << 17) | ((uint32_t)(fft_log2) << 13) | (uint32_t)(cp0))
#define RXDFE_D1_SYMS(n_syms)            (0x10000000u | ((uint32_t)(n_syms) << 16))
#define RXDFE_D6_WIDE_BASE               (0x2a800000u | (3u << 20) /* IQMC byp */ | (0x1f80u << 6) /* /8 HBF */ | 0x09u /* ChFIR byp */)
#define RXDFE_D7_SHIFTS(dcoc, s3, s2, s1, s0) \
    (((uint32_t)(dcoc) << 28) | ((uint32_t)(s3) << 24) | ((uint32_t)(s2) << 20) | ((uint32_t)(s1) << 16) | ((uint32_t)(s0) << 12) | 0x00cu)
#define RXDFE_D12_IQMC_NEUTRAL           ((0x5a8u << 5) | 4u)  /* sqrt2 scale 1448, shift 4, phase 0 */
#define RXDFE_D13_IQMC_Q_UNITY           (0x80000000u | 0x0800u)
#define RXDFE_D17_AGC_CFG                (0x00117001u)         /* agc_en=1, sh=14, div=2, win=8 */
#define RXDFE_D19_Q10_UNITY_HI           (0x04000000u)
#define RXDFE_D20_Q10_UNITY_PAIR         (0x04000400u)
#define RXDFE_D24_OUT_SHIFTS(a, b, c)    (0x80000000u | ((uint32_t)(a) << 24) | ((uint32_t)(b) << 16) | ((uint32_t)(c) << 8))

static const uint32_t k_rxdfe_template[RXDFE_DESC_WORDS] = {
    RXDFE_D0_SEG(144u, 7u, 160u),        /* d[0]:  2048-pt FFT, CP0=144, CP1=160 */
    RXDFE_D1_SYMS(14u),                  /* d[1]:  14 symbols/subframe */
    0x00000000u, 0x00000000u,            /* d[2..3]: seg 1 unused */
    0x00000000u, 0x00000000u,            /* d[4..5]: seg 2 / Door2 chain */
    0x2ab79f89u,                         /* d[6]:  HBF /8, NCO on, IQMC byp, HW DCOC on */
    RXDFE_D7_SHIFTS(0xeu, 1u, 4u, 6u, 9u), /* d[7]: stage right-shifts + HW DCOC enable */
    0xc013c410u, 0xf0000000u,            /* d[8..9]: capture window len & DCOC/AGC log2 win */
    0x01ff0000u, 0x00000000u,            /* d[10..11]: 4-tap fractional delay neutral */
    RXDFE_D12_IQMC_NEUTRAL,              /* d[12]: HW IQMC neutral scale & phase=0 */
    RXDFE_D13_IQMC_Q_UNITY,              /* d[13]: HW IQMC Q gain=1.0, dc_cross=0 */
    0xa0000000u, 0x56000000u,            /* d[14..15]: stock RXDFE timing/threshold defaults */
    0x00000000u,                         /* d[16] */
    RXDFE_D17_AGC_CFG, 0x00800000u,      /* d[17..18]: digital AGC cfg & ref */
    RXDFE_D19_Q10_UNITY_HI, RXDFE_D20_Q10_UNITY_PAIR, /* d[19..20]: Q10 digital gain = 1.0 */
    RXDFE_D19_Q10_UNITY_HI, RXDFE_D20_Q10_UNITY_PAIR, /* d[21..22]: Q10 digital gain = 1.0 */
    0x10000000u,                         /* d[23] */
    RXDFE_D24_OUT_SHIFTS(8u, 8u, 8u),    /* d[24]: output right-shifts */
    0x3a000000u,                         /* d[25]: digital clipper disabled */
    0x00004780u, 0x03c656c5u, 0x06b36424u, /* d[26..28]: 3x spur notch filters (disabled) */
    0x00000000u, 0x00000000u, 0x00000000u, /* d[29..31]: NCO step, init phase */
    FPVOS_L1C_RESAMP_27M0,               /* d[32]: fractional resampler step (overwritten) */
    0x8d100000u,                         /* d[33]: resampler output log2 shift = 13 */
    0x80000400u,                         /* d[34]: d[34][19:16] saturating shift (overwritten) */
    0x0000000fu,                         /* d[35]: decimation/pack factor (overwritten) */
    0x00000000u,                         /* d[36] */
    0x13001d0bu, 0x00010136u,            /* d[37..38]: DMA/FIFO burst thresholds */
    0x78000000u,                         /* d[39]: DUMP_DMA tap/width/seq (overwritten) */
};
_Static_assert(RXDFE_D0_SEG(144u, 7u, 160u) == 0x0140e090u, "d0 template");
_Static_assert(RXDFE_D7_SHIFTS(0xeu, 1u, 4u, 6u, 9u) == 0xe146900cu, "d7 template");
_Static_assert(RXDFE_D12_IQMC_NEUTRAL == 0x0000b504u, "d12 template");
_Static_assert(RXDFE_D24_OUT_SHIFTS(8u, 8u, 8u) == 0x88080800u, "d24 template");

static inline uint32_t rxdfe_lane_base(unsigned lane)
{
    return RXDFE_LANE0_BASE + lane * RXDFE_LANE_STRIDE;
}

static __attribute__((noinline, minsize)) void rxdfe_fill_slot(unsigned lane, uint32_t slot,
                            const struct fpvos_l1c_rxdfe_cfg *rc,
                            uint32_t nco_step, uint32_t resamp_step)
{
    uint32_t *d = g_rx_desc_ring[lane][slot];
    for (unsigned i = 0u; i < RXDFE_DESC_WORDS; i++) d[i] = k_rxdfe_template[i];
    d[6]  = rc->d6;
    if (g_rx_iqmc_en[lane]) {
        /* Silicon-verified: clear ONLY d[6] bit 20 (1-tap IQMC); keep bit 21 = 1 (5-tap FIR bypassed). */
        d[6]  = (d[6] & ~0x00100000u) | 0x00200000u;
        d[13] = fpvos_l1c_rx_iqmc_d13(g_rx_iqmc_w5[lane],
                                      g_rx_iqmc_w6[lane] ? g_rx_iqmc_w6[lane] : FPVOS_L1C_RX_IQMC_W6_UNITY);
    } else {
        d[6] |= 0x00300000u;
        d[13] = RXDFE_D13_IQMC_Q_UNITY;
    }
    d[7]  = rc->d7;
    d[29] = nco_step;
    d[32] = resamp_step;
    d[35] = rc->d35;
    if (g_rx_door2_en) {
        /* Door 2 (0x52110000) production 4-ant planar 16-bit Raw Time-Domain DMA:
         *   d[0..1,5] emit 3,932,160 unstripped samples/desc (~351 ms @ 11.2 MS/s);
         *             d[5]=0x4000 (bit 14=1, bit 13=0) chains descriptors continuously.
         *   d[34] s=0 delivers x_14 >> 2 in [-2048..+2047]: strict 12-bit full scale
         *             (+24 dB SQNR over 8-bit DUMP_DMA, +12 dB headroom over 12-bit DUMP_DMA,
         *             and guaranteed never to wrap CEVA-XC sub_shift_all4 << 3 during TX leakage).
         *   d[39] bit 5 = 0 disables redundant DUMP_DMA tap. */
        d[0]  = FPVOS_L1C_DOOR2_D0;
        d[1]  = FPVOS_L1C_DOOR2_D1;
        d[5]  = FPVOS_L1C_DOOR2_D5;
        d[28] |= FPVOS_L1C_DOOR2_D28_NCO_CONT;
        d[34] = fpvos_l1c_rxdfe_d34(0u);
        d[39] = 0x78000000u | ((g_rx_seq[lane] & 0xffu) << 8);
    } else {
        d[0]  = rc->d0;
        d[1]  = rc->d1;
        uint32_t n_active = 0u;
        for (unsigned i = 0u; i < 4u; i++) if (g_rx_active_mask & (1u << i)) n_active++;
        /* DUMP_DMA 8-bit outputs sat_8((x_14 << s) >> 6): s=2 (+12 dB) slices bits[11:4] cleanly. */
        d[34] = fpvos_l1c_rxdfe_d34(n_active > 2u ? FPVOS_L1C_RXDFE_D34_SHIFT_4ANT : 0u);
        uint32_t tag = fpvos_l1c_lane_dump_tag(lane, g_rx_active_mask);
        d[39] = tag | ((g_rx_seq[lane] & 0xffu) << 8);
    }
    g_rx_seq[lane]++;
    if (g_rx_seq[lane] >= 255u) g_rx_seq[lane] = 0u;
}

static __attribute__((minsize)) void rxdfe_init_lane(unsigned lane, const struct fpvos_l1c_rxdfe_cfg *rc,
                            uint32_t nco_step, uint32_t resamp_step)
{
    uint32_t rst_bit = 1u << (lane + 1u);
    S2_REG32(MDM_RST_BASE + 0x08u) = 0x00736867u;
    S2_REG32(MDM_RST_BASE + 0xf0u) = rst_bit;
    S2_REG32(MDM_RST_BASE + 0xf4u) = rst_bit;
    S2_REG32(MDM_RST_BASE + 0xe4u) = 0x1bffu;

    for (unsigned i = 0u; i < RXDFE_STAT_SLOTS * RXDFE_STAT_WORDS; i++) {
        ((uint32_t *)g_rx_stat_ring[lane])[i] = 0u;
    }
    g_rx_seq[lane] = 0u;
    for (uint32_t s = 0u; s < RXDFE_DESC_SLOTS; s++) {
        rxdfe_fill_slot(lane, s, rc, nco_step, resamp_step);
    }

    uint32_t base = rxdfe_lane_base(lane);
    for (uint32_t off = 0x800u; off < 0xa00u; off += 4u) S2_REG32(base + off) = 0u;

    uint32_t desc_global = S2_L1C_LOCAL_TO_GLOBAL(g_rx_desc_ring[lane]);
    uint32_t stat_global = S2_L1C_LOCAL_TO_GLOBAL(g_rx_stat_ring[lane]);

    S2_REG32(base + 0xa4u) = desc_global;
    S2_REG32(base + 0xa8u) = RXDFE_DESC_SLOTS;
    S2_REG32(base + 0xacu) = stat_global;
    S2_REG32(base + 0xb0u) = RXDFE_STAT_SLOTS;
    S2_REG32(base + 0xa0u) = 1u;
    S2_REG32(base + 0xb8u) = 0u;
    S2_REG32(base + 0xbcu) = 0u;
    S2_REG32(base + 0xc0u) = 0u;
    S2_REG32(base + 0xc4u) = 0u;
    g_rx_submitted[lane] = 0u;
    cm7_dsb();
    cm7_isb();
}

static __attribute__((minsize)) void rxdfe_start_modem_timer(void)
{
    if (g_rx_timer_started) return;
    uint32_t mux = S2_REG32(MDM_CLK_BASE + 0x00u);
    S2_REG32(MDM_CLK_BASE + 0x00u) = (mux & ~3u) | 1u;
    S2_REG32(MDM_CLK_BASE + 0x0cu) = 1u;
    S2_REG32(MDM_CLK_BASE + 0x10u) = 0u;
    S2_REG32(MDM_CLK_BASE + 0x14u) = 0x1014aaaau;

    S2_REG32(MDM_TMR_BASE + 0x0048u) &= ~1u;
    S2_REG32(MDM_TMR_BASE + 0x004cu) &= ~1u;
    S2_REG32(MDM_TMR_BASE + 0x0120u) = 0u;
    S2_REG32(MDM_TMR_BASE + 0x0124u) = 0u;
    S2_REG32(MDM_TMR_BASE + 0x0054u) = 0xffffffffu;
    S2_REG32(MDM_TMR_BASE + 0x0050u) = 3u;

    /* 122.88 MHz baseband timer: 1024 subframes x 122,880 ticks (0x3ff1dfff). */
    S2_REG32(MDM_TMR_BASE + 0x0010u) = 0u;
    S2_REG32(MDM_TMR_BASE + 0x0018u) = ((0x400u - 1u) << 20) | (0x1e000u - 1u);
    S2_REG32(MDM_TMR_BASE + 0x001cu) = 0xffffu - 1u;
    S2_REG32(MDM_TMR_BASE + 0x0010u) = (1u << 10) | 1u;
    S2_REG32(MDM_TMR_BASE + 0x0130u) |= 1u;
    g_rx_timer_started = 1;
    cm7_dsb();
}

static void rxdfe_door2_stop(void)
{
    S2_REG32(DOOR2_BASE + 0xd0u) = 0u;
    S2_REG32(DOOR2_BASE + 0x24u) = 0u;
    S2_REG32(DOOR2_BASE + 0xd8u) = 1u;
    S2_REG32(DOOR2_BASE + 0xdcu) = 1u;
    cm7_dsb();
}

static __attribute__((minsize)) void rxdfe_door2_arm(uint32_t ant_mask, uint32_t ring_base,
                            uint32_t lane_stride, uint32_t ring_words)
{
    for (uint32_t off = 0x4cu; off <= 0xb4u; off += 4u) {
        S2_REG32(BUS_QOS_BASE + off) = 0x00040060u;
    }
    S2_REG32(DOOR2_BASE + 0xd0u) = 0u;
    S2_REG32(DOOR2_BASE + 0x24u) = 0u;
    S2_REG32(DOOR2_BASE + 0xd8u) = 0u;
    S2_REG32(DOOR2_BASE + 0xdcu) = 0u;
    S2_REG32(DOOR2_BASE + 0x48u) = 0u;
    for (uint32_t off = 0x4cu; off <= 0x88u; off += 4u) S2_REG32(DOOR2_BASE + off) = 0u;
    S2_REG32(DOOR2_BASE + 0x8cu) = 0u;
    for (uint32_t off = 0x90u; off <= 0xccu; off += 4u) S2_REG32(DOOR2_BASE + off) = 0x0090u;
    S2_REG32(DOOR2_BASE + 0x18u) = 0x0fu;
    S2_REG32(DOOR2_BASE + 0x10u) = 0x0au;
    S2_REG32(DOOR2_BASE + 0x14u) = 0u;
    for (unsigned l = 0u; l < RXDFE_NUM_LANES; l++) {
        S2_REG32(DOOR2_BASE + 0x28u + 8u * l) =
            fpvos_l1c_door2_lane_addr_word(ring_base, l, lane_stride);
        S2_REG32(DOOR2_BASE + 0x2cu + 8u * l) = ring_words;
    }
    S2_REG32(DOOR2_BASE + 0x24u) = fpvos_l1c_door2_ctl(ant_mask, FPVOS_L1C_DOOR2_BURST_20M);
    S2_REG32(DOOR2_BASE + 0xd0u) = 1u;
    cm7_dsb();
    cm7_isb();
    /* 0x521100e4 is monotonic across stop/re-arm while Door 2's SHARERAM write cursor resets to 0. */
    g_rx_door2_wr0 = S2_REG32(DOOR2_WR_CNT);
}

static __attribute__((minsize)) void rxdfe_arm_dump_dma(uint32_t ring_base, uint32_t ring_len)
{
    for (uint32_t off = 0x4cu; off <= 0xb4u; off += 4u) {
        S2_REG32(BUS_QOS_BASE + off) = 0x00040060u;
    }
    S2_REG32(MDM_RST_BASE + 0x08u) = 0x00736867u;
    S2_REG32(MDM_RST_BASE + 0x120u) = 3u;
    S2_REG32(MDM_RST_BASE + 0x124u) = 3u;
    cm7_dsb();
    cm7_isb();
    S2_REG32(DUMP_DMA_BASE + 0x08u) = 1u;
    S2_REG32(DUMP_DMA_BASE + 0x14u) = 0x00001000u;
    S2_REG32(DUMP_DMA_BASE + 0x18u) = 0x733c8278u;
    S2_REG32(DUMP_DMA_BASE + 0x38u) = 1u;
    rxdfe_door2_stop();
    g_rx_door2_en = 0u;
    cm7_dsb();
    cm7_isb();
    S2_REG32(DUMP_DMA_BASE + 0x38u) = 0u;
    S2_REG32(DUMP_DMA_BASE + 0x20u) = 0x55aau;
    S2_REG32(DUMP_DMA_BASE + 0x24u) = 0x00103100u;
    S2_REG32(DUMP_DMA_BASE + 0x28u) = ring_len;
    S2_REG32(DUMP_DMA_BASE + 0x2cu) = ring_base;
    S2_REG32(DUMP_DMA_BASE + 0x48u) = 0x4001e000u;
    S2_REG32(DUMP_DMA_BASE + 0x4cu) = 0x0000ffffu;
    (void)S2_REG32(DUMP_DMA_BASE + 0x5cu);
    S2_REG32(DUMP_DMA_BASE + 0x5cu) = 0u;
    S2_REG32(DUMP_DMA_BASE + 0x30u) = 1u;
    cm7_isb();
    cm7_dsb();
    S2_REG32(DUMP_DMA_BASE + 0x30u) = 0u;
    g_rx_fiq_rd_blk = 0u;
}

#define RXDFE_START_TICKS 4096u /* the list below is through */
static __attribute__((minsize)) void rxdfe_fire_start_seq(uint32_t ant_mask)
{
    uint32_t m = (ant_mask & 0x0fu) << 18;
    S2_REG32(0x52000c14u) = 0u;
    S2_REG32(0x52000c10u) = 0xffff0000u;
    S2_REG32(MDM_SEQ0_CTRL + 0x10u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x18u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x1cu) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x14u) = 0u;
    S2_REG32(MDM_CLK_BASE + 0x04u) &= ~1u;

#if defined(S2_BOARD_N3)
    uint32_t fem[3];
    n3_fem_cmds(fem); /* the amplifiers as rfic.c last chose them */
#else
    /* Preserve live per-antenna FEM LNA bypass (Bank 1) and SPDT routing (Bank 2, opcode 0x2a) from rfic.c. */
    uint32_t fem_b1 = g_fem_rx_b1 ? g_fem_rx_b1 : 0x4bu;
    uint32_t fem_b2 = g_fem_rx_b2 & 0x3fu; /* 0: both fold-up antennas */
    const uint32_t fem[3] = {
        0x2a000001u | (fem_b2 << 16),
        0x00000001u,
        0x29000001u | (fem_b1 << 16),
    };
#endif

    uint32_t seq_on[14] = {
        0x00000001u,
        fem[0], fem[1], fem[2],
        0x23890001u, 0x238b0001u, 0x238d0001u, 0x238f0001u,
        /* Only waits before the RX gate, no TX gate (0x3880) or TXDFE start (0x3001): lane 2 is our transmitter, and
         * started with nothing queued it takes no burst any more (four antennas then never logged in). */
        0x00000001u, 0x00000a8cu, 0x3800000au | m, 0x10000000u,
        0x00000001u, 0x00000001u,
    };
    for (uint32_t i = 0u; i < 14u; i++) S2_REG32(MDM_SEQ0_RAM + i * 4u) = seq_on[i];
    cm7_dsb();
    cm7_isb();

    S2_REG32(MDM_SEQ0_CTRL + 0x10u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x18u) = 0xffffffffu;
    S2_REG32(MDM_SEQ0_CTRL + 0x14u) = 0x00000010u;
    S2_REG32(MDM_SEQ0_CTRL + 0x10u) = 0x00000001u;
    cm7_dsb();
    /* The list opens the receivers after 0xa8c ticks (22 us). Our bursts are loaded into the same sequencer, up to some 700 us
     * ahead: one that had come due during a change of rate went over the list, and nothing was received until the next start
     * (open-avatar: 6 of 934 starts). So the list is let to its end, 33 us; the count is for a timer that stands still. */
    const uint32_t t0 = fpvos_sched_lin(bb_timer_read());
    for (uint32_t w = 0u; w < 8000u && fpvos_sched_sub(fpvos_sched_lin(bb_timer_read()), t0) < RXDFE_START_TICKS; w++) cm7_nop();
}

static __attribute__((noinline, minsize)) void rxdfe_strobe_boundary(void)
{
    if (g_rx_active_mask == 0u) return;

    uint32_t done_before[RXDFE_NUM_LANES] = { 0u, 0u, 0u, 0u };
    for (unsigned lane = 0u; lane < RXDFE_NUM_LANES; lane++) {
        if (!(g_rx_active_mask & (1u << lane))) continue;
        uint32_t base = rxdfe_lane_base(lane);
        done_before[lane] = S2_REG32(base + 0xbcu);
        if (g_rx_submitted[lane] - done_before[lane] <= RXDFE_Q_TARGET) {
            S2_REG32(base + 0xb4u) = 1u;
            g_rx_submitted[lane] += 1u;
        }
    }
    cm7_dsb();

    uint32_t m = (g_rx_active_mask & 0x0fu) << 18;
    S2_REG32(MDM_SEQ0_CTRL + 0x10u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x18u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x1cu) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x14u) = 0u;
    S2_REG32(MDM_SEQ0_RAM + 0x00u) = 0x00000001u;
    S2_REG32(MDM_SEQ0_RAM + 0x04u) = 0x00000001u; /* waits, as in rxdfe_fire_start_seq(): nothing for the TXDFE */
    S2_REG32(MDM_SEQ0_RAM + 0x08u) = 0x00000010u;
    S2_REG32(MDM_SEQ0_RAM + 0x0cu) = 0x3800000au | m;
    S2_REG32(MDM_SEQ0_RAM + 0x10u) = 0x10000000u;
    cm7_dsb();
    cm7_isb();
    S2_REG32(MDM_SEQ0_CTRL + 0x18u) = 0xffffffffu;
    S2_REG32(MDM_SEQ0_CTRL + 0x14u) = 0x00000010u;
    S2_REG32(MDM_SEQ0_CTRL + 0x10u) = 0x00000001u;
    cm7_dsb();

    for (uint32_t wait = 0u; wait < 4000u; wait++) {
        uint32_t ready = 1u;
        for (unsigned lane = 0u; lane < RXDFE_NUM_LANES; lane++) {
            if (!(g_rx_active_mask & (1u << lane))) continue;
            if (S2_REG32(rxdfe_lane_base(lane) + 0xbcu) == done_before[lane]) ready = 0u;
        }
        if (ready) break;
        cm7_nop();
    }
}

static __attribute__((minsize)) enum fpvos_l1c_status rxdfe_start(uint32_t ant_mask, uint32_t rate_mode,
                                         uint32_t nco_step, uint32_t custom_step,
                                         uint32_t want_door2)
{
    struct fpvos_l1c_rxdfe_cfg rc;
    if (fpvos_l1c_rate_params(rate_mode, &rc) != 0) return FPVOS_L1C_BAD_ARG;
    uint32_t mask = ant_mask & 0x0fu;
    if (mask == 0u) return FPVOS_L1C_BAD_ARG;

    uint32_t step = custom_step ? custom_step : rc.d32;
    g_rx_active_mask = mask;
    g_rx_rate_mode   = rate_mode;
    g_rx_resamp_step = step;
    g_rx_nco_step    = nco_step;
    g_rx_ring_base   = IQ_RING_DEFAULT;
    g_rx_door2_en    = (want_door2 && mask == 0x0fu && fpvos_l1c_door2_rate(rate_mode)) ? 1u : 0u;
    g_rx_block_bytes = g_rx_door2_en ? 44800u : rc.block_bytes;
    g_rx_ring_len    = g_rx_door2_en ? (DOOR2_LANE_STRIDE * 4u) : (rc.block_bytes * rc.ring_blocks);
    g_rx_door2_is_long = (g_rx_door2_en && g_rx_door2_long && rate_mode == FPVOS_L1C_RATE_44M8) ? 1u : 0u;

    rxdfe_start_modem_timer();

    for (unsigned lane = 0u; lane < RXDFE_NUM_LANES; lane++) {
        if (mask & (1u << lane)) {
            rxdfe_init_lane(lane, &rc, nco_step, step);
        } else {
            uint32_t rst_bit = 1u << (lane + 1u);
            S2_REG32(MDM_RST_BASE + 0xf0u) = rst_bit;
            cm7_dsb();
            S2_REG32(MDM_RST_BASE + 0xf4u) = rst_bit;
            cm7_dsb();
            S2_REG32(rxdfe_lane_base(lane) + 0xa0u) = 0u;
            g_rx_submitted[lane] = 0u;
            g_rx_seq[lane] = 0u;
        }
    }

    S2_REG32(RXDFE_GLOB_BASE + 0x20u) = 0xd1d1d0d0u;
    S2_REG32(RXDFE_GLOB_BASE + 0x24u) = 0xfbfbfbfbu;
    S2_REG32(RXDFE_GLOB_BASE + 0x34u) = 0xd1d1d0d0u;
    S2_REG32(RXDFE_GLOB_BASE + 0x48u) = 0xd1d1d0d0u;
    S2_REG32(RXDFE_GLOB_BASE + 0x10u) = 0xffffffffu;
    S2_REG32(RXDFE_GLOB_BASE + 0x38u) = 0xffffffffu;
    S2_REG32(RXDFE_GLOB_BASE + 0x58u) = 0x00000060u;
    S2_REG32(RXDFE_GLOB_BASE + 0x5cu) = 0x733c9278u;
    S2_REG32(RXDFE_GLOB_BASE + 0x60u) = 0x00000010u;
    cm7_dsb();

    if (g_rx_door2_en) {
        S2_REG32(DUMP_DMA_BASE + 0x38u) = 1u;
        rxdfe_door2_arm(mask, g_rx_ring_base, DOOR2_LANE_STRIDE, g_rx_door2_words);
    } else {
        rxdfe_door2_stop();
        rxdfe_arm_dump_dma(g_rx_ring_base, g_rx_ring_len);
    }

    cm7_isb();
    cm7_dsb();
    for (unsigned lane = 0u; lane < RXDFE_NUM_LANES; lane++) {
        if (mask & (1u << lane)) {
            S2_REG32(rxdfe_lane_base(lane) + 0xb4u) = RXDFE_Q_TARGET;
            g_rx_submitted[lane] = RXDFE_Q_TARGET;
        }
    }
    cm7_dsb();

    /* Align RXDFE start before a BB_TIMER_0 subframe rollover so every 1 ms block finishes
     * strictly inside one subframe (~920..935 us, ~70 us before rollover) and ring_watch()
     * never overwrites g_rr_sf[blk] across the rollover boundary (+/-1 ms timestamp jump).
     * Door 2's deeper burst pipeline (~90 us vs DUMP_DMA) starts ~100 us earlier. */
    uint32_t t_lo = g_rx_door2_en ? 100000u : 112000u;
    uint32_t t_hi = t_lo + 1000u;
    /* At 22.4 and 44.8 MS/s the bridge measures where the ring is, and has no time to lose. */
    const int any = rate_mode == FPVOS_L1C_RATE_22M4 || rate_mode == FPVOS_L1C_RATE_44M8;
    for (uint32_t w = 0u; !any && w < 400000u; w++) {
        uint32_t t = bb_timer_read() & 0xfffffu;
        if (t >= t_lo && t < t_hi) break;
        cm7_nop();
    }
    rxdfe_fire_start_seq(mask);
    return FPVOS_L1C_OK;
}

static __attribute__((minsize)) void rxdfe_switch_rate_live(uint32_t rate_mode, uint32_t custom_step, uint32_t want_door2)
{
    uint32_t mask = g_rx_active_mask;
    uint32_t nco  = g_rx_nco_step;
    if (mask == 0u) return;
    /* Sparrow2 RXDFE requires a clean lane reset to reload d[0]/d[1]/d[32] sample-rate geometry. */
    rxdfe_stop();
    (void)rxdfe_start(mask, rate_mode, nco, custom_step, want_door2);
}

static void rxdfe_poll(uint32_t done_out[4], uint32_t *dma_cursor)
{
    for (unsigned lane = 0u; lane < RXDFE_NUM_LANES; lane++) {
        if (!(g_rx_active_mask & (1u << lane))) {
            if (done_out) done_out[lane] = 0u;
            continue;
        }
        uint32_t base = rxdfe_lane_base(lane);
        uint32_t done = S2_REG32(base + 0xbcu);
        uint32_t inflight = g_rx_submitted[lane] - done;
        if (inflight < RXDFE_Q_TARGET) {
            uint32_t add = RXDFE_Q_TARGET - inflight;
            cm7_isb();
            cm7_dsb();
            S2_REG32(base + 0xb4u) = add;
            g_rx_submitted[lane] += add;
        }
        if (done_out) done_out[lane] = done;
    }
    if (dma_cursor) *dma_cursor = g_rx_door2_en ? S2_REG32(DOOR2_WR_CNT) : S2_REG32(DUMP_DMA_BASE + 0x5cu);
}

/* Read live 24-bit hardware power (RXDFE_LANE+0x40) and latest stat[11] clip counter (zero SHARERAM reads). */
static void rxdfe_read_hw_telemetry(volatile uint32_t hw_pwr[4], volatile uint32_t hw_clip[4])
{
    for (unsigned lane = 0u; lane < RXDFE_NUM_LANES; lane++) {
        if (!(g_rx_active_mask & (1u << lane))) {
            hw_pwr[lane] = 0u;
            hw_clip[lane] = 0u;
            continue;
        }
        hw_pwr[lane] = fpvos_l1c_rxdfe_hw_power(S2_REG32(RXDFE_HWPWR_REG(lane)));
        uint32_t widx = S2_REG32(rxdfe_lane_base(lane) + 0xc0u);
        uint32_t slot = (widx - 1u) & (RXDFE_STAT_SLOTS - 1u);
        hw_clip[lane] = g_rx_stat_ring[lane][slot][11];
    }
}

/* Measure genuine 12-bit mean I^2+Q^2 across the most recent completed 1 ms block in
 * IQ_RING_BASE (128 strided samples, ~1.5 us on 390 MHz CM7). Hardware RXDFE_POWER clamps to
 * full-scale 0x007fe002 when ChFIR is bypassed; reading IQ_RING gives exact post-DCOC power. */
static __attribute__((noinline)) void rxdfe_measure_power(volatile uint32_t pwr_out[4])
{
    for (unsigned a = 0u; a < 4u; a++) pwr_out[a] = 0u;
    if (g_rx_active_mask == 0u || g_rx_ring_len == 0u || g_rx_block_bytes < 1024u) return;

    if (g_rx_door2_en) {
        uint32_t wr = S2_REG32(DOOR2_WR_CNT) - g_rx_door2_wr0;
        uint32_t pos = wr % g_rx_door2_words;
        uint32_t back = 11200u;
        uint32_t idx = (pos >= back) ? (pos - back) : (g_rx_door2_words - (back - pos));
        const uint32_t step = 87u; /* 128 strided samples across the last 1 ms block */
        for (unsigned a = 0u; a < 4u; a++) {
            uint64_t s = 0u;
            uint32_t cur_idx = idx;
            uint32_t base = g_rx_ring_base + a * DOOR2_LANE_STRIDE;
            for (uint32_t k = 0u; k < 128u; k++) {
                const volatile int16_t *p = S2_PHYS_PTR(const volatile int16_t, base + cur_idx * 4u);
                s += fpvos_l1c_iq16_pwr_sample(p[0], p[1]);
                cur_idx += step;
                if (cur_idx >= g_rx_door2_words) cur_idx -= g_rx_door2_words;
            }
            pwr_out[a] = fpvos_l1c_mean_power_iq16(s);
        }
        return;
    }

    uint32_t cur = S2_REG32(DUMP_DMA_BASE + 0x5cu);
    if (cur < g_rx_ring_base || cur >= g_rx_ring_base + g_rx_ring_len) return;

    uint32_t pos = cur - g_rx_ring_base;
    uint32_t off = (pos >= g_rx_block_bytes) ? (pos - g_rx_block_bytes)
                                             : (g_rx_ring_len - (g_rx_block_bytes - pos));
    off &= ~7u;
    uint32_t stride = (g_rx_block_bytes / 128u) & ~7u;
    if (stride < 8u) stride = 8u;

    uint32_t n_active = 0u, slot_to_ant[2] = { 0u, 1u };
    for (unsigned a = 0u; a < 4u; a++) {
        if (g_rx_active_mask & (1u << a)) {
            if (n_active < 2u) slot_to_ant[n_active] = a;
            n_active++;
        }
    }

    uint64_t sum[4] = { 0u, 0u, 0u, 0u };
    if (n_active > 2u) {
        for (uint32_t k = 0u; k < 128u; k++) {
            const volatile int8_t *p = S2_PHYS_PTR(const volatile int8_t, g_rx_ring_base + off);
            sum[0] += fpvos_l1c_iq8_pwr_sample(p[0], p[1]);
            sum[1] += fpvos_l1c_iq8_pwr_sample(p[2], p[3]);
            sum[2] += fpvos_l1c_iq8_pwr_sample(p[4], p[5]);
            sum[3] += fpvos_l1c_iq8_pwr_sample(p[6], p[7]);
            off += stride;
            if (off >= g_rx_ring_len) off -= g_rx_ring_len;
        }
        for (unsigned a = 0u; a < 4u; a++) {
            if (g_rx_active_mask & (1u << a)) pwr_out[a] = fpvos_l1c_mean_power_iq8(sum[a]);
        }
    } else {
        uint32_t a0 = slot_to_ant[0], a1 = (n_active >= 2u) ? slot_to_ant[1] : a0;
        for (uint32_t k = 0u; k < 128u; k++) {
            const volatile int16_t *p = S2_PHYS_PTR(const volatile int16_t, g_rx_ring_base + off);
            sum[a0] += fpvos_l1c_iq16_pwr_sample(p[0], p[1]);
            if (n_active >= 2u) sum[a1] += fpvos_l1c_iq16_pwr_sample(p[2], p[3]);
            off += stride;
            if (off >= g_rx_ring_len) off -= g_rx_ring_len;
        }
        pwr_out[a0] = fpvos_l1c_mean_power_iq16(sum[a0]);
        if (n_active >= 2u) pwr_out[a1] = fpvos_l1c_mean_power_iq16(sum[a1]);
    }
}

/* Optional FIQ1 ring copy (0x73280000, 4 x 64 KiB) for non-ring callers such as `tx-cal`.
 * Deinterleaves one antenna from IQ_RING_BASE (8 B/sample 2-ant 16-bit) into FIQ_RING_BASE. */
static __attribute__((minsize)) void rxdfe_publish_fiq1(volatile uint32_t *l1c_shm, const volatile uint32_t rx_pwr[4])
{
    if (l1c_shm[0] != FIQ_MAGIC_WORD || g_rx_active_mask == 0u || g_rx_block_bytes != 122880u) return;
    uint32_t cur = S2_REG32(DUMP_DMA_BASE + 0x5cu);
    if (cur < g_rx_ring_base || cur >= g_rx_ring_base + g_rx_ring_len) return;
    uint32_t wr_blk = (cur - g_rx_ring_base) / g_rx_block_bytes;
    uint32_t n_blks = g_rx_ring_len / g_rx_block_bytes;
    if (wr_blk == g_rx_fiq_rd_blk) return;

    /* Catch up if more than 2 blocks behind. */
    uint32_t avail = (wr_blk + n_blks - g_rx_fiq_rd_blk) % n_blks;
    if (avail > 2u) g_rx_fiq_rd_blk = (wr_blk + n_blks - 1u) % n_blks;

    uint32_t sel = l1c_shm[1];
    uint32_t slot_off = 0u;
    if (sel < 4u && (g_rx_active_mask & (1u << sel))) {
        uint32_t idx = 0u;
        for (uint32_t a = 0u; a < sel; a++) if (g_rx_active_mask & (1u << a)) idx++;
        slot_off = (idx & 1u) * 4u;
    } else {
        sel = 0u;
        for (uint32_t a = 0u; a < 4u; a++) {
            if (g_rx_active_mask & (1u << a)) { sel = a; break; }
        }
    }

    uint32_t src = g_rx_ring_base + g_rx_fiq_rd_blk * g_rx_block_bytes + slot_off;
    g_rx_fiq_rd_blk = (g_rx_fiq_rd_blk + 1u) % n_blks;

    uint32_t next_seq = l1c_shm[8] + 1u;
    if (next_seq == 0u) next_seq = 1u;
    uint32_t slot_base = FIQ_RING_BASE + ((next_seq - 1u) & (FIQ_RING_SLOTS - 1u)) * FIQ_SLOT_BYTES;
    volatile uint32_t *hdr = S2_PHYS_PTR(volatile uint32_t, slot_base);
    uint32_t bb28 = bb_timer_read();

    hdr[0] = 0u;
    cm7_dsb();
    const volatile uint32_t *sp = S2_PHYS_PTR(const volatile uint32_t, src);
    volatile uint32_t *dp = S2_PHYS_PTR(volatile uint32_t, slot_base + FIQ_HDR_BYTES);
    for (uint32_t i = 0u; i < FIQ_PAYLOAD_BYTES / 4u; i++) dp[i] = sp[i * 2u];

    hdr[1]  = FIQ_MAGIC_WORD;
    hdr[2]  = next_seq;
    hdr[3]  = bb28;
    hdr[4]  = 0u;
    hdr[5]  = src;
    hdr[6]  = sel;
    hdr[7]  = FIQ_PAYLOAD_BYTES;
    hdr[8]  = src;
    hdr[9]  = 0u;
    hdr[10] = 0u;
    hdr[11] = 0u;
    for (uint32_t a = 0u; a < 4u; a++) hdr[12u + a] = rx_pwr[a];
    S2_REG32(slot_base + FIQ_SEQ_TAIL_OFF) = next_seq;
    cm7_dsb();
    hdr[0] = next_seq;
    cm7_dsb();

    l1c_shm[7]++;         /* iq_frames */
    l1c_shm[8]  = next_seq;
    l1c_shm[9]  = bb28;
    l1c_shm[11] = src;
    l1c_shm[16] = sel;
}

static void rxdfe_set_nco(uint32_t nco_step)
{
    g_rx_nco_step = nco_step;
    for (unsigned lane = 0u; lane < RXDFE_NUM_LANES; lane++) {
        for (uint32_t s = 0u; s < RXDFE_DESC_SLOTS; s++) g_rx_desc_ring[lane][s][29] = nco_step;
    }
    cm7_dsb();
    rxdfe_strobe_boundary();
}

static uint32_t rxdfe_iqmc_mask_word(void)
{
    uint32_t mask = 0u;
    for (unsigned l = 0u; l < RXDFE_NUM_LANES; l++) {
        if (g_rx_iqmc_en[l]) mask |= (1u << l);
    }
    return (mask & 0x0fu) | ((uint32_t)g_rx_iqmc_gen << 8);
}

static __attribute__((minsize)) uint32_t rxdfe_set_iqmc(unsigned lane, uint32_t en, int16_t w5, uint16_t w6, int strobe)
{
    lane &= 3u;
    if (en) {
        if (w5 >  FPVOS_L1C_RX_IQMC_W5_MAX) w5 =  FPVOS_L1C_RX_IQMC_W5_MAX;
        if (w5 < -FPVOS_L1C_RX_IQMC_W5_MAX) w5 = -FPVOS_L1C_RX_IQMC_W5_MAX;
        if (w6 < FPVOS_L1C_RX_IQMC_W6_MIN) w6 = FPVOS_L1C_RX_IQMC_W6_MIN;
        if (w6 > FPVOS_L1C_RX_IQMC_W6_MAX) w6 = FPVOS_L1C_RX_IQMC_W6_MAX;
        g_rx_iqmc_en[lane] = 1u;
        g_rx_iqmc_w5[lane] = w5;
        g_rx_iqmc_w6[lane] = w6;
    } else {
        g_rx_iqmc_en[lane] = 0u;
        g_rx_iqmc_w5[lane] = 0;
        g_rx_iqmc_w6[lane] = FPVOS_L1C_RX_IQMC_W6_UNITY;
    }
    uint32_t d13 = en ? fpvos_l1c_rx_iqmc_d13(w5, w6) : RXDFE_D13_IQMC_Q_UNITY;
    for (uint32_t s = 0u; s < RXDFE_DESC_SLOTS; s++) {
        if (en) g_rx_desc_ring[lane][s][6] = (g_rx_desc_ring[lane][s][6] & ~0x00100000u) | 0x00200000u;
        else    g_rx_desc_ring[lane][s][6] |= 0x00300000u;
        g_rx_desc_ring[lane][s][13] = d13;
    }
    cm7_dsb();
    if (strobe) rxdfe_strobe_boundary();
    g_rx_iqmc_gen++;
    return rxdfe_iqmc_mask_word();
}

static struct {
    uint64_t acc_ii[RXDFE_NUM_LANES];
    uint64_t acc_qq[RXDFE_NUM_LANES];
    int64_t  acc_iq[RXDFE_NUM_LANES];
    uint16_t pre_err[RXDFE_NUM_LANES];
    uint16_t post_err[RXDFE_NUM_LANES];
    uint16_t best_err[RXDFE_NUM_LANES];
    uint8_t  locked[RXDFE_NUM_LANES];
    uint8_t  bursts_a[RXDFE_NUM_LANES];
    uint32_t wait_done;
    uint32_t cooldown;
    uint32_t last_ctx;
    uint32_t updates;
    uint32_t rollbacks;
    uint32_t calls;
    uint32_t ok_bursts;
    uint32_t solves;
    uint32_t last_var;
} g_rx_iqmc_cal;

static __attribute__((noinline, minsize)) void rxdfe_iqmc_publish_tlm(void)
{
    volatile struct fpvos_rx_iqmc_tlm *t =
        (volatile struct fpvos_rx_iqmc_tlm *)(uintptr_t)FPVOS_L1C_RX_IQMC_TLM_ADDR;
    t->en_mask   = rxdfe_iqmc_mask_word();
    t->updates   = g_rx_iqmc_cal.updates;
    t->rollbacks = g_rx_iqmc_cal.rollbacks;
    for (unsigned a = 0u; a < RXDFE_NUM_LANES; a++) {
        uint16_t w6 = g_rx_iqmc_w6[a] ? g_rx_iqmc_w6[a] : FPVOS_L1C_RX_IQMC_W6_UNITY;
        t->w[a]   = ((uint32_t)w6 << 16) | (uint16_t)g_rx_iqmc_w5[a];
        t->err[a] = (uint32_t)g_rx_iqmc_cal.pre_err[a] |
                    ((uint32_t)g_rx_iqmc_cal.post_err[a] << 16);
    }
    t->calls     = g_rx_iqmc_cal.calls;
    t->ok_bursts = g_rx_iqmc_cal.ok_bursts;
    t->solves    = g_rx_iqmc_cal.solves;
    t->last_var  = g_rx_iqmc_cal.last_var;
    cm7_dsb();
    t->magic = FPVOS_L1C_RX_IQMC_TLM_MAGIC;
    cm7_dsb();
}

static __attribute__((noinline, minsize)) void rxdfe_iqmc_cal_reset(void)
{
    volatile uint8_t *p = (volatile uint8_t *)&g_rx_iqmc_cal;
    for (size_t i = 0u; i < sizeof(g_rx_iqmc_cal); i++) p[i] = 0u;
}

static __attribute__((noinline, minsize)) uint32_t rxdfe_iqmc_sample_step(uint32_t ring_off_words, uint32_t ctx_word, uint32_t wr_snap)
{
    if (!g_rx_door2_en || g_rx_active_mask != 0x0fu || g_rx_door2_words < 16384u) {
        return rxdfe_iqmc_mask_word();
    }
    g_rx_iqmc_cal.calls++;
    if (g_rx_iqmc_cal.calls == 1u || (g_rx_iqmc_cal.calls & 31u) == 0u) rxdfe_iqmc_publish_tlm();
    if (ctx_word != g_rx_iqmc_cal.last_ctx) {
        g_rx_iqmc_cal.last_ctx = ctx_word;
        g_rx_iqmc_cal.wait_done = 0u;
        g_rx_iqmc_cal.cooldown = 32u;
        for (unsigned a = 0u; a < RXDFE_NUM_LANES; a++) {
            g_rx_iqmc_cal.bursts_a[a] = 0u;
            g_rx_iqmc_cal.acc_ii[a] = 0u;
            g_rx_iqmc_cal.acc_qq[a] = 0u;
            g_rx_iqmc_cal.acc_iq[a] = 0;
        }
        return rxdfe_iqmc_mask_word();
    }
    if (g_rx_iqmc_cal.wait_done != 0u) {
        uint32_t done0 = S2_REG32(rxdfe_lane_base(0u) + 0xbcu);
        if (g_rx_iqmc_cal.wait_done > g_rx_submitted[0]) {
            /* RXDFE restarted (g_rx_submitted reset); new descriptors already carry latest d[13]. */
            g_rx_iqmc_cal.wait_done = 0u;
            g_rx_iqmc_cal.cooldown = 8u;
        } else if ((int32_t)(done0 - g_rx_iqmc_cal.wait_done) >= 0) {
            g_rx_iqmc_cal.wait_done = 0u;
            g_rx_iqmc_cal.cooldown = 8u; /* flush 2 ms Door 2 ring */
        }
        return rxdfe_iqmc_mask_word();
    }
    if (g_rx_iqmc_cal.cooldown > 0u) {
        g_rx_iqmc_cal.cooldown--;
        return rxdfe_iqmc_mask_word();
    }

    const uint32_t words  = g_rx_door2_words;
    const uint32_t off    = ring_off_words % words;
    const uint32_t stride = 23u;
    const uint32_t wr_now = S2_REG32(DOOR2_WR_CNT);
    const uint32_t delay  = wr_now - wr_snap;
    const uint32_t wr_pos = (wr_now - g_rx_door2_wr0) % words;
    const uint32_t age    = (wr_pos + words - off) % words;
    if ((wr_snap && delay > words / 2u) || age < 255u * stride + 64u || age >= words - 2048u) {
        if (g_rx_iqmc_cal.ok_bursts == 0u) {
            g_rx_iqmc_cal.last_var = ((delay & 0xffffu) << 16) | (age & 0xffffu);
        }
        return rxdfe_iqmc_mask_word();
    }
    g_rx_iqmc_cal.ok_bursts++;

    int any_ready = 0;
    for (unsigned a = 0u; a < RXDFE_NUM_LANES; a++) {
        if (g_rx_iqmc_cal.locked[a] || g_rx_iqmc_cal.bursts_a[a] >= 32u) {
            if (g_rx_iqmc_cal.bursts_a[a] >= 32u) any_ready = 1;
            continue;
        }
        int32_t sum_i = 0, sum_q = 0;
        uint32_t vii = 0u, vqq = 0u;
        int32_t ciq = 0;
        uint32_t idx = off;
        const uint32_t base = g_rx_ring_base + a * DOOR2_LANE_STRIDE;
        for (uint32_t k = 0u; k < 256u; k++) {
            const volatile int16_t *p = (const volatile int16_t *)(uintptr_t)(base + idx * 4u);
            int32_t vi = p[0], vq = p[1];
            sum_i += vi; sum_q += vq;
            vii += (uint32_t)(vi * vi);
            vqq += (uint32_t)(vq * vq);
            ciq += vi * vq;
            idx += stride;
            if (idx >= words) idx -= words;
        }
        const int32_t mi = sum_i >> 8, mq = sum_q >> 8;
        const uint32_t dc_ii = (uint32_t)(mi * mi) << 8;
        const uint32_t dc_qq = (uint32_t)(mq * mq) << 8;
        uint32_t vi256 = (vii > dc_ii) ? (vii - dc_ii) : 0u;
        uint32_t vq256 = (vqq > dc_qq) ? (vqq - dc_qq) : 0u;
        if (vi256 >= 409600u && vq256 >= 409600u && vi256 <= 64000000u && vq256 <= 64000000u) {
            g_rx_iqmc_cal.acc_ii[a] += (uint64_t)vi256;
            g_rx_iqmc_cal.acc_qq[a] += (uint64_t)vq256;
            g_rx_iqmc_cal.acc_iq[a] += (int64_t)(ciq - ((mi * mq) << 8));
            if (++g_rx_iqmc_cal.bursts_a[a] >= 32u) any_ready = 1;
        }
    }

    if (!any_ready) return rxdfe_iqmc_mask_word();

    int any_changed = 0;
    int any_solved = 0;
    for (unsigned a = 0u; a < RXDFE_NUM_LANES; a++) {
        if (g_rx_iqmc_cal.bursts_a[a] < 32u) continue;
        any_solved = 1;
        if (a == 2u) g_rx_iqmc_cal.last_var = (uint32_t)(g_rx_iqmc_cal.acc_ii[a] >> 13);
        int16_t dw5 = 0;
        uint16_t dw6 = FPVOS_L1C_RX_IQMC_W6_UNITY;
        if (fpvos_l1c_rx_iqmc_solve(g_rx_iqmc_cal.acc_ii[a], g_rx_iqmc_cal.acc_qq[a],
                                    g_rx_iqmc_cal.acc_iq[a], 8192u, &dw5, &dw6)) {
            g_rx_iqmc_cal.solves++;
            int32_t e5 = dw5 < 0 ? -dw5 : dw5;
            int32_t e6 = (int32_t)dw6 - (int32_t)FPVOS_L1C_RX_IQMC_W6_UNITY;
            if (e6 < 0) e6 = -e6;
            uint16_t err = (uint16_t)(e5 + e6);
            if (g_rx_iqmc_cal.pre_err[a] == 0u && !g_rx_iqmc_en[a]) {
                g_rx_iqmc_cal.pre_err[a] = err;
                g_rx_iqmc_cal.best_err[a] = err;
            }
            g_rx_iqmc_cal.post_err[a] = err;
            if (g_rx_iqmc_en[a] &&
                (err > (uint16_t)(g_rx_iqmc_cal.pre_err[a] + 64u) ||
                 (g_rx_iqmc_cal.best_err[a] != 0xffffu && err > (uint16_t)(g_rx_iqmc_cal.best_err[a] + 80u)))) {
                (void)rxdfe_set_iqmc(a, 0u, 0, FPVOS_L1C_RX_IQMC_W6_UNITY, 0);
                g_rx_iqmc_cal.locked[a] = 1u;
                g_rx_iqmc_cal.rollbacks++;
                g_rx_iqmc_cal.updates++;
                any_changed = 1;
            } else {
                if (err < g_rx_iqmc_cal.best_err[a]) g_rx_iqmc_cal.best_err[a] = err;
                uint16_t min_err = g_rx_iqmc_en[a] ? 12u : 32u;
                if (!g_rx_iqmc_cal.locked[a] && err >= min_err) {
                    int16_t cur_w5 = g_rx_iqmc_w5[a];
                    uint16_t cur_w6 = g_rx_iqmc_w6[a] ? g_rx_iqmc_w6[a] : FPVOS_L1C_RX_IQMC_W6_UNITY;
                    int16_t nw5 = cur_w5;
                    uint16_t nw6 = cur_w6;
                    fpvos_l1c_rx_iqmc_compose(cur_w5, cur_w6, dw5, dw6, &nw5, &nw6);
                    int32_t d5 = (int32_t)nw5 - (int32_t)cur_w5;
                    int32_t d6 = (int32_t)nw6 - (int32_t)cur_w6;
                    if (d5 < 0) d5 = -d5;
                    if (d6 < 0) d6 = -d6;
                    if (d5 >= 4 || d6 >= 4) {
                        (void)rxdfe_set_iqmc(a, 1u, nw5, nw6, 0);
                        g_rx_iqmc_cal.updates++;
                        any_changed = 1;
                    }
                }
            }
        }
        g_rx_iqmc_cal.bursts_a[a] = 0u;
        g_rx_iqmc_cal.acc_ii[a] = 0u;
        g_rx_iqmc_cal.acc_qq[a] = 0u;
        g_rx_iqmc_cal.acc_iq[a] = 0;
    }
    if (any_changed) {
        g_rx_iqmc_cal.wait_done = g_rx_submitted[0];
        for (unsigned a = 0u; a < RXDFE_NUM_LANES; a++) {
            g_rx_iqmc_cal.bursts_a[a] = 0u;
            g_rx_iqmc_cal.acc_ii[a] = 0u;
            g_rx_iqmc_cal.acc_qq[a] = 0u;
            g_rx_iqmc_cal.acc_iq[a] = 0;
        }
        rxdfe_iqmc_publish_tlm();
    } else if (any_solved) {
        g_rx_iqmc_cal.cooldown = 64u;
        rxdfe_iqmc_publish_tlm();
    }
    return rxdfe_iqmc_mask_word();
}

static __attribute__((minsize)) uint32_t rxdfe_reset_iqmc(void)
{
    for (unsigned lane = 0u; lane < RXDFE_NUM_LANES; lane++) {
        g_rx_iqmc_en[lane] = 0u;
        g_rx_iqmc_w5[lane] = 0;
        g_rx_iqmc_w6[lane] = FPVOS_L1C_RX_IQMC_W6_UNITY;
        for (uint32_t s = 0u; s < RXDFE_DESC_SLOTS; s++) {
            g_rx_desc_ring[lane][s][6] |= 0x00300000u;
            g_rx_desc_ring[lane][s][13] = RXDFE_D13_IQMC_Q_UNITY;
        }
    }
    cm7_dsb();
    g_rx_iqmc_gen++;
    rxdfe_iqmc_cal_reset();
    rxdfe_iqmc_publish_tlm();
    return rxdfe_iqmc_mask_word();
}

static void rxdfe_set_dcoc_bypass(int bypass)
{
    for (unsigned lane = 0u; lane < RXDFE_NUM_LANES; lane++) {
        for (uint32_t s = 0u; s < RXDFE_DESC_SLOTS; s++) {
            if (bypass) g_rx_desc_ring[lane][s][6] |= 0x00400000u;
            else        g_rx_desc_ring[lane][s][6] &= ~0x00400000u;
        }
    }
    cm7_dsb();
    rxdfe_strobe_boundary();
}

static __attribute__((minsize)) int rxdfe_measure_dc(uint32_t ant_mask, int32_t mean_i[4], int32_t mean_q[4])
{
    for (unsigned a = 0u; a < 4u; a++) { mean_i[a] = 0; mean_q[a] = 0; }
    uint32_t mask = (ant_mask ? ant_mask : g_rx_active_mask) & 0x0fu;
    if (mask == 0u || g_rx_active_mask == 0u || g_rx_ring_len == 0u) return 0;

    if (g_rx_door2_en) {
        uint32_t wr0 = S2_REG32(DOOR2_WR_CNT), wr1 = wr0;
        uint32_t advanced = 0u;
        for (uint32_t iter = 0u; iter < 500u; iter++) {
            rxdfe_poll((uint32_t *)0, &wr1);
            for (volatile uint32_t d = 0u; d < 64u; d++) cm7_nop();
            if ((uint32_t)(wr1 - wr0) >= 512u && iter >= 40u) { advanced = 1u; break; }
        }
        if (!advanced) return 0;
        const uint32_t n_samps = 256u;
        uint32_t pos = (wr1 - g_rx_door2_wr0) % g_rx_door2_words;
        uint32_t idx = (pos >= n_samps) ? (pos - n_samps) : (g_rx_door2_words - (n_samps - pos));
        for (unsigned a = 0u; a < 4u; a++) {
            int32_t si = 0, sq = 0;
            uint32_t cur_idx = idx;
            uint32_t base = g_rx_ring_base + a * DOOR2_LANE_STRIDE;
            for (uint32_t k = 0u; k < n_samps; k++) {
                const volatile int16_t *p = S2_PHYS_PTR(const volatile int16_t, base + cur_idx * 4u);
                si += p[0]; sq += p[1];
                if (++cur_idx >= g_rx_door2_words) cur_idx = 0u;
            }
            mean_i[a] = si / 256;
            mean_q[a] = sq / 256;
        }
        return 1;
    }

    uint32_t cur0 = S2_REG32(DUMP_DMA_BASE + 0x5cu);
    uint32_t cur1 = cur0;
    uint32_t advanced = 0u;
    for (uint32_t iter = 0u; iter < 500u; iter++) {
        rxdfe_poll((uint32_t *)0, &cur1);
        for (volatile uint32_t d = 0u; d < 64u; d++) cm7_nop();
        if (cur1 >= g_rx_ring_base && cur1 < g_rx_ring_base + g_rx_ring_len && cur0 >= g_rx_ring_base) {
            uint32_t diff = (cur1 >= cur0) ? (cur1 - cur0) : (g_rx_ring_len - (cur0 - cur1));
            if (diff >= 4096u && iter >= 40u) { advanced = 1u; break; }
        }
    }
    if (!advanced || cur1 < g_rx_ring_base || cur1 >= g_rx_ring_base + g_rx_ring_len) return 0;

    uint32_t n_active = 0u, slot_to_ant[2] = { 0u, 1u };
    for (unsigned a = 0u; a < 4u; a++) {
        if (g_rx_active_mask & (1u << a)) {
            if (n_active < 2u) slot_to_ant[n_active] = a;
            n_active++;
        }
    }

    const uint32_t n_samps = 256u;
    uint32_t pos = cur1 - g_rx_ring_base;
    uint32_t back = n_samps * 8u;
    uint32_t off = (pos >= back) ? (pos - back) : (g_rx_ring_len - (back - pos));
    off &= ~7u;

    int32_t si[4] = { 0, 0, 0, 0 }, sq[4] = { 0, 0, 0, 0 };
    if (n_active > 2u) {
        for (uint32_t k = 0u; k < n_samps; k++) {
            const volatile int8_t *p = S2_PHYS_PTR(const volatile int8_t, g_rx_ring_base + off);
            si[0] += p[0]; sq[0] += p[1];
            si[1] += p[2]; sq[1] += p[3];
            si[2] += p[4]; sq[2] += p[5];
            si[3] += p[6]; sq[3] += p[7];
            off += 8u;
            if (off >= g_rx_ring_len) off = 0u;
        }
        for (unsigned a = 0u; a < 4u; a++) { mean_i[a] = si[a] / 16; mean_q[a] = sq[a] / 16; }
    } else {
        uint32_t a0 = slot_to_ant[0], a1 = (n_active >= 2u) ? slot_to_ant[1] : a0;
        for (uint32_t k = 0u; k < n_samps; k++) {
            const volatile int16_t *p = S2_PHYS_PTR(const volatile int16_t, g_rx_ring_base + off);
            si[a0] += p[0]; sq[a0] += p[1];
            if (n_active >= 2u) { si[a1] += p[2]; sq[a1] += p[3]; }
            off += 8u;
            if (off >= g_rx_ring_len) off = 0u;
        }
        for (unsigned a = 0u; a < 4u; a++) { mean_i[a] = si[a] / 256; mean_q[a] = sq[a] / 256; }
    }
    return 1;
}

static __attribute__((minsize)) void rxdfe_stop(void)
{
    g_rx_active_mask = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x10u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x14u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x18u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x1cu) = 0u;
    S2_REG32(MDM_SEQ0_RAM + 0x00u) = 0x00000001u;
    S2_REG32(MDM_SEQ0_RAM + 0x04u) = 0x29000001u;
    S2_REG32(MDM_SEQ0_RAM + 0x08u) = 0x10000000u;
    S2_REG32(MDM_SEQ0_RAM + 0x0cu) = 0x00000001u;
    cm7_dsb();
    S2_REG32(MDM_SEQ0_CTRL + 0x18u) = 0xffffffffu;
    S2_REG32(MDM_SEQ0_CTRL + 0x14u) = 0x00000010u;
    S2_REG32(MDM_SEQ0_CTRL + 0x10u) = 0x00000001u;
    cm7_dsb();
    for (volatile uint32_t i = 0u; i < 4000u; i++) cm7_nop();
    S2_REG32(MDM_SEQ0_CTRL + 0x10u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x14u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x18u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x1cu) = 0u;
    /* The lanes first, Door 2 last: stopped while samples still come in, it can latch its error status (+0x1c = 0x08)
     * across every re-arm after that (openofdm, fw/ant4w/hook/l1c/rxdfe.c). */
    for (unsigned lane = 0u; lane < RXDFE_NUM_LANES; lane++) {
        S2_REG32(rxdfe_lane_base(lane) + 0xa0u) = 0u;
        g_rx_submitted[lane] = 0u;
        g_rx_seq[lane] = 0u;
    }
    S2_REG32(DUMP_DMA_BASE + 0x38u) = 1u;
    cm7_dsb();
    S2_REG32(MDM_RST_BASE + 0xf0u) = 0x1eu;
    S2_REG32(MDM_RST_BASE + 0x120u) = 3u;
    cm7_dsb();
    cm7_isb();
    for (volatile uint32_t i = 0u; i < 256u; i++) cm7_nop();
    S2_REG32(MDM_RST_BASE + 0xf4u) = 0x1eu;
    S2_REG32(MDM_RST_BASE + 0x124u) = 3u;
    cm7_dsb();
    cm7_isb();
    rxdfe_door2_stop();
    S2_REG32(DOOR2_BASE + 0x18u) = 0x0fu; /* clears its status */
    cm7_dsb();
    g_rx_door2_en = 0u;
}
