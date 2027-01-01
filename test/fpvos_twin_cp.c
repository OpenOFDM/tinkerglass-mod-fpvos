/*
 * fpvos_twin_cp.c — the firmware of the chip that reads the headers as it is (dsp/m7/cp_fpvos.c), for the simulated link: see fpvos_twin.c.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "fpvos_twin.h"

#include <string.h>

#define CM7_ASM(x) __sync_synchronize()
#define S2_CRT0_H
#define S2_VFP_AEABI_H
#define HardFault_Handler twin_cp_fault
#define main twin_cp_main
#include "../dsp/m7/cp_fpvos.c"
#undef main

#define TWIN_CTRL ((volatile struct fpvos_cp_ctrl *)(uintptr_t)TG_S2DSP_CP_CTRL_GLOBAL)

void twin_cp_ready(void) {
    fpvos_cp_mrc_init_wide(&g_mrc, 4u, 0u);
    TWIN_CTRL->version = FPVOS_CP_MRC_VERSION;
    TWIN_CTRL->ready = 1u;
    TWIN_CTRL->magic = FPVOS_CP_MRC_MAGIC;
}
void twin_cp_job(void) {
    memcpy((void *)(uintptr_t)&g_ctrl, (const void *)(uintptr_t)TWIN_CTRL, sizeof g_ctrl);
    const uint32_t req = g_ctrl.req_seq, flags = g_ctrl.req_flags;
    if (flags & FPVOS_CP_REQ_RESET) handle_reset();
    else if (flags & FPVOS_CP_REQ_HEADER) handle_header(flags);
    g_ctrl.ack_seq = req;
    hop_rest(req);
    spur_scan_after_header();
    memcpy((void *)(uintptr_t)TWIN_CTRL, (const void *)(uintptr_t)&g_ctrl, sizeof g_ctrl);
}
