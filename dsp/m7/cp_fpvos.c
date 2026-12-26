/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * cp_fpvos.c — Standalone Sparrow2 CP (416 MHz Cortex-M7) per-subcarrier 4-antenna
 *              MRC + regularized 4x4 MMSE-IRC coprocessor firmware.
 *
 * Runs completely in parallel with AP (USB/scheduling), L1C (RFIC/RXDFE/TXDFE),
 * and CEVA-XC (FFT/demap/LDPC):
 *   - Control mailbox at uncached CP DTCM 0x20000100 (AP global 0x70200100)
 *   - 256 KiB SHARERAM MRC/IRC window at 0x73180000 mapped WB-WA via CP MPU + L1 D-Cache
 *   - On FPVOS_CP_REQ_HEADER: invalidates Y_HEAD, computes 4x4 regularized MMSE-IRC
 *     precision Q = (R_nn + lambda*I)^-1, per-antenna channel H[a][k], per-subcarrier
 *     Q15 weights W[a][k] + effective power[k], rate/slope/coherence, cleans W_BUF & SAID
 *   - On FPVOS_CP_REQ_PILOTS: invalidates P_PILOT (4x96 or 4x48 scattered pilots), updates
 *     per-antenna H[a][k] with joint CPE reference + 7-pilot raised-cosine smoothing,
 *     writes double-buffered W_BUF[next_slot], cleans cache, increments w_gen
 */
#define S2_CUSTOM_HARDFAULT 1
#include "s2/s2_crt0.h"
#include "s2/s2_cm7.h"
#include "s2/s2_vfp_aeabi.h"
#include "../../gen/tg_fpvos_contract.h"
#include "../../include/fpvos_cp_mrc.h"

_Static_assert((uint32_t)TG_S2DSP_CP_MRC_MAGIC == FPVOS_CP_MRC_MAGIC, "cp_mrc_magic mismatch");
_Static_assert((uint32_t)TG_S2DSP_CP_CTRL_GLOBAL == FPVOS_CP_CTRL_GLOBAL, "cp_ctrl_global mismatch");

__attribute__((section(".cp_ctrl")))
static volatile struct fpvos_cp_ctrl g_ctrl;

static struct fpvos_cp_mrc_state g_mrc;
static int16_t g_pwr16[FPVOS_CP_MRC_MAX_TONES];

static void pack_power_dup(uint32_t base, const int16_t *pwr16, uint32_t tones)
{
    uint32_t *dst = (uint32_t *)(uintptr_t)(base + FPVOS_CP_W_POWER_OFF);
    for (uint32_t k = 0u; k < tones; k++) {
        uint32_t v = (uint32_t)(uint16_t)pwr16[k];
        dst[k] = v | (v << 16);
    }
}

__attribute__((noreturn))
void HardFault_Handler(void)
{
    g_ctrl.fault_cfsr = S2_REG32(CM7_SCB_CFSR);
    g_ctrl.fault_hfsr = S2_REG32(CM7_SCB_HFSR);
    g_ctrl.ready      = 0u;
    cm7_dsb();
    for (;;) {
        cm7_nop();
    }
}

static int shm_range_ok(uint32_t addr, uint32_t len)
{
    const uint32_t base = (uint32_t)TG_S2DSP_CP_MRC_SHM_BASE;
    const uint32_t end  = base + 0x40000u; /* 256 KiB WB-WA MPU window */
    return len > 0u && addr >= base && addr <= end && (end - addr) >= len;
}

static void w_slot_ptrs(uint32_t base, fpvos_cp_ci16 *w_out[FPVOS_CP_MRC_MAX_ANTS], int16_t **pwr_out)
{
    for (uint32_t a = 0u; a < FPVOS_CP_MRC_MAX_ANTS; a++) {
        w_out[a] = (fpvos_cp_ci16 *)(uintptr_t)(base + a * FPVOS_CP_W_ANT_STRIDE);
    }
    if (pwr_out) {
        *pwr_out = (int16_t *)(uintptr_t)(base + FPVOS_CP_W_POWER_OFF);
    }
}

static void cp_load_sym0_from_dmem(struct fpvos_cp_mrc_state *st)
{
    const volatile uint32_t *dmem_sym0 =
        (const volatile uint32_t *)(uintptr_t)((uint32_t)TG_S2DSP_DSP_DMEM_AXI + FPVOS_BURST_AT_SYM0);
    const uint32_t tones = st->tones;
    for (uint32_t w = 0u; w < 2u; w++) {
        for (uint32_t i = 0u; i < tones; i++) {
            int16_t re = (int16_t)(dmem_sym0[w * tones + i] & 0xffffu);
            st->sym0[w][i] = (re > 0) ? 1 : (re < 0) ? -1 : 0;
        }
    }
}

static void handle_reset(void)
{
    uint32_t m = g_ctrl.req_m;
    uint32_t air_id = g_ctrl.req_air_id;
    if (m == 2u || m == 4u) {
        fpvos_cp_mrc_init_wide(&g_mrc, m, air_id == 0xffffffffu ? 0u : air_id);
        if (air_id == 0xffffffffu) {
            cp_load_sym0_from_dmem(&g_mrc);
            g_mrc.air_id = 0xffffffffu;
        }
    } else {
        g_mrc.valid_tables = 0u;
    }
    g_mrc.cur_slot = 0u;
    g_ctrl.w_slot  = 0u;
    g_ctrl.w_gen   = 0u;
}

static void handle_header(uint32_t flags)
{
    const uint32_t m          = g_ctrl.req_m;
    const uint32_t ants       = g_ctrl.req_ants;
    const uint32_t air_id     = g_ctrl.req_air_id;
    const uint32_t y_addr     = g_ctrl.req_y_head_addr;
    const uint32_t w_addr0    = g_ctrl.req_w_buf_addr[0];
    const uint32_t w_addr1    = g_ctrl.req_w_buf_addr[1];
    const uint32_t said_addr  = g_ctrl.req_said_addr;
    const uint32_t signs_hint = g_ctrl.req_signs_hint;
    const uint32_t clip_mask  = g_ctrl.req_clip_mask;
    const uint32_t rates_mask = g_ctrl.req_rates_mask ? g_ctrl.req_rates_mask : 0x7fu;

    if ((m != 2u && m != 4u) || ants < 1u || ants > FPVOS_CP_MRC_MAX_ANTS) return;
    const uint32_t tones      = m * FPVOS_BURST_TONES;
    const uint32_t row_bytes  = tones * (uint32_t)sizeof(fpvos_cp_ci16);
    const uint32_t head_bytes = 3u * ants * row_bytes;
    const uint32_t said_bytes = 3u * row_bytes;

    if (!shm_range_ok(y_addr, head_bytes) ||
        !shm_range_ok(w_addr0, FPVOS_CP_W_SLOT_BYTES) ||
        !shm_range_ok(w_addr1, FPVOS_CP_W_SLOT_BYTES)) {
        return;
    }

    if (!g_mrc.valid_tables || g_mrc.m != m || (air_id != 0xffffffffu && g_mrc.air_id != (air_id & 0xffu))) {
        fpvos_cp_mrc_init_wide(&g_mrc, m, air_id == 0xffffffffu ? 0u : air_id);
        if (air_id == 0xffffffffu) {
            cp_load_sym0_from_dmem(&g_mrc);
            g_mrc.air_id = 0xffffffffu;
        }
    }

    /* Snapshot AP->CP header args from uncached DTCM mailbox before computing. */
    uint32_t lead[3];
    lead[0] = g_ctrl.req_lead[0];
    lead[1] = g_ctrl.req_lead[1];
    lead[2] = g_ctrl.req_lead[2];
    fpvos_comb_cov quiet;
    for (uint32_t i = 0u; i < FPVOS_COMB_MAX; i++) {
        quiet.p[i]    = g_ctrl.req_quiet.p[i];
        quiet.clip[i] = g_ctrl.req_quiet.clip[i];
    }
    for (uint32_t k = 0u; k < FPVOS_COMB_PAIRS; k++) {
        quiet.x[k][0] = g_ctrl.req_quiet.x[k][0];
        quiet.x[k][1] = g_ctrl.req_quiet.x[k][1];
    }

    /* Invalidate D-Cache over Y_HEAD written by CEVA-XC DDMA_OUT. */
    cm7_dcache_invalidate_range(y_addr, head_bytes);

    const fpvos_cp_ci16 *y_head[3][FPVOS_CP_MRC_MAX_ANTS];
    for (uint32_t s = 0u; s < 3u; s++) {
        for (uint32_t a = 0u; a < FPVOS_CP_MRC_MAX_ANTS; a++) {
            uint32_t off = (s * ants + (a < ants ? a : 0u)) * row_bytes;
            y_head[s][a] = (const fpvos_cp_ci16 *)(uintptr_t)(y_addr + off);
        }
    }

    /* Always write header weights into slot 0 so every burst begins on a clean deterministic slot. */
    const uint32_t slot = 0u;
    fpvos_cp_ci16 *w_out[FPVOS_CP_MRC_MAX_ANTS];
    w_slot_ptrs(w_addr0, w_out, NULL);

    fpvos_cp_ci16 *said_out[3] = { NULL, NULL, NULL };
    int write_said = (said_addr != 0u && shm_range_ok(said_addr, said_bytes));
    if (write_said) {
        for (uint32_t s = 0u; s < 3u; s++) {
            said_out[s] = (fpvos_cp_ci16 *)(uintptr_t)(said_addr + s * row_bytes);
        }
    }

    const uint32_t t0 = cm7_cycles();
    struct fpvos_cp_header_out hout;
    fpvos_cp_mrc_header(&g_mrc, y_head, lead, &quiet, ants, clip_mask,
                        (flags & FPVOS_CP_F_IRC) ? 1 : 0,
                        signs_hint, rates_mask, w_out, g_pwr16,
                        write_said ? said_out : NULL, &hout);
    pack_power_dup(w_addr0, g_pwr16, tones);

    /* Clean D-Cache so CEVA-XC DDMA_IN and AP immediately see W_BUF[0] and SAID in SHARERAM. */
    cm7_dcache_clean_range(w_addr0, FPVOS_CP_W_SLOT_BYTES);
    if (write_said) {
        cm7_dcache_clean_range(said_addr, said_bytes);
    }
    const uint32_t cyc = (uint32_t)(cm7_cycles() - t0);

    g_mrc.cur_slot         = slot;
    g_ctrl.out_signs       = hout.signs;
    g_ctrl.out_slope[0]    = hout.slope[0];
    g_ctrl.out_slope[1]    = hout.slope[1];
    g_ctrl.out_power_sum   = hout.power_sum;
    g_ctrl.out_along       = hout.along;
    g_ctrl.out_all         = hout.all;
    g_ctrl.out_rate        = hout.rate;
    g_ctrl.out_less        = hout.less;
    g_ctrl.out_shift       = hout.shift;
    g_ctrl.out_due         = hout.due;
    g_ctrl.out_irc_active  = hout.irc_active;
    for (uint32_t a = 0u; a < 4u; a++) g_ctrl.out_share_q8[a] = hout.share_q8[a];

    g_ctrl.w_slot          = slot;
    g_ctrl.w_gen           = g_ctrl.w_gen + 1u;
    g_ctrl.header_cnt      = g_ctrl.header_cnt + 1u;
    g_ctrl.last_header_cyc = cyc;
    if (cyc > g_ctrl.max_header_cyc) g_ctrl.max_header_cyc = cyc;
    if (hout.irc_active) g_ctrl.irc_used_cnt = g_ctrl.irc_used_cnt + 1u;
}

static void handle_pilots(uint32_t flags)
{
    if (!(flags & FPVOS_CP_F_FOLLOW) || !g_mrc.valid_tables) return;
    const uint32_t d       = g_ctrl.req_sym_d;
    const uint32_t p_addr  = g_ctrl.req_pilot_addr;
    const uint32_t cur     = g_mrc.cur_slot & 1u;
    const uint32_t nxt     = cur ^ 1u;
    const uint32_t w_in_a  = g_ctrl.req_w_buf_addr[cur];
    const uint32_t w_out_a = g_ctrl.req_w_buf_addr[nxt];
    const uint32_t ants    = g_mrc.ants;
    const uint32_t np      = g_mrc.n_pilots;
    const uint32_t p_bytes = ants * np * (uint32_t)sizeof(fpvos_cp_ci16);

    if (d >= 24u || ants < 1u || ants > FPVOS_CP_MRC_MAX_ANTS ||
        !shm_range_ok(p_addr, p_bytes) ||
        !shm_range_ok(w_in_a, FPVOS_CP_W_SLOT_BYTES) ||
        !shm_range_ok(w_out_a, FPVOS_CP_W_SLOT_BYTES)) {
        return;
    }

    cm7_dcache_invalidate_range(p_addr, p_bytes);

    const fpvos_cp_ci16 *y_pil[FPVOS_CP_MRC_MAX_ANTS];
    for (uint32_t a = 0u; a < FPVOS_CP_MRC_MAX_ANTS; a++) {
        uint32_t off = (a < ants ? a : 0u) * np * (uint32_t)sizeof(fpvos_cp_ci16);
        y_pil[a] = (const fpvos_cp_ci16 *)(uintptr_t)(p_addr + off);
    }

    fpvos_cp_ci16 *w_in_mut[FPVOS_CP_MRC_MAX_ANTS];
    fpvos_cp_ci16 *w_out[FPVOS_CP_MRC_MAX_ANTS];
    w_slot_ptrs(w_in_a, w_in_mut, NULL);
    w_slot_ptrs(w_out_a, w_out, NULL);
    const fpvos_cp_ci16 *w_in[FPVOS_CP_MRC_MAX_ANTS] = {
        w_in_mut[0], w_in_mut[1], w_in_mut[2], w_in_mut[3]
    };

    const uint32_t t0 = cm7_cycles();
    if (fpvos_cp_mrc_follow(&g_mrc, d, y_pil, w_in, w_out, g_pwr16)) {
        pack_power_dup(w_out_a, g_pwr16, g_mrc.tones);
        cm7_dcache_clean_range(w_out_a, FPVOS_CP_W_SLOT_BYTES);
        g_mrc.cur_slot = nxt;
        g_ctrl.w_slot  = nxt;
        g_ctrl.w_gen   = g_ctrl.w_gen + 1u;
    }
    const uint32_t cyc = (uint32_t)(cm7_cycles() - t0);
    g_ctrl.pilot_cnt      = g_ctrl.pilot_cnt + 1u;
    g_ctrl.last_pilot_cyc = cyc;
}

int main(void)
{
    s2_cp_mpu_init_fpvos((uint32_t)TG_S2DSP_CP_MRC_SHM_BASE);
    cm7_dwt_init();

    volatile uint8_t *p = (volatile uint8_t *)&g_ctrl;
    for (size_t i = 0u; i < sizeof(g_ctrl); i++) p[i] = 0u;

    /* Pre-initialize 20/40 MHz tables so first burst has zero table-build latency. */
    fpvos_cp_mrc_init_wide(&g_mrc, 4u, 0u);

    g_ctrl.version = FPVOS_CP_MRC_VERSION;
    g_ctrl.ready   = 1u;
    cm7_dsb();
    g_ctrl.magic   = FPVOS_CP_MRC_MAGIC;
    cm7_dsb();

    uint32_t seen_seq = 0u;
    uint32_t spin = 0u;
    for (;;) {
        const uint32_t req = g_ctrl.req_seq;
        if (req != seen_seq) {
            const uint32_t flags = g_ctrl.req_flags;
            if (flags & FPVOS_CP_REQ_RESET)       handle_reset();
            else if (flags & FPVOS_CP_REQ_HEADER) handle_header(flags);
            else if (flags & FPVOS_CP_REQ_PILOTS) handle_pilots(flags);
            seen_seq = req;
            cm7_dsb();
            g_ctrl.ack_seq = seen_seq;
            cm7_dsb();
        }
        if ((++spin & 0x3fffu) == 0u) {
            g_ctrl.heartbeat = g_ctrl.heartbeat + 1u;
        }
    }
}
