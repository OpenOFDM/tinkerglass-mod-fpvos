/* SPDX-License-Identifier: MIT */
/*
 * sim_usb_faults.h — Fault injection configuration for the Sparrow2 virtual xHCI host.
 */
#ifndef SIM_USB_FAULTS_H
#define SIM_USB_FAULTS_H

#include <stdbool.h>
#include <stdint.h>

typedef struct sim_usb_faults {
    uint32_t drop_every_n_in;       /* 0 = off; drop every N-th EP1 IN transfer (returns -EIO) */
    uint32_t inject_zlp_every_n;    /* 0 = off; prepend a 0-byte ZLP every N-th EP1 IN transfer */
    uint32_t truncate_out_after_b;  /* 0 = off; truncate EP1 OUT payload > N bytes (FPVS_FAIL_DATA) */
    bool     force_disconnect;      /* true = assert DWC3_DEVT_DISCONN and reject opens/IO */
    uint32_t stall_ep1_in_ms;       /* 0 = off; hold EP1 IN TRB draining for N virtual ms */
    uint32_t force_hs_speed;        /* 1 = 512 B MPS HS fallback, 0 = 1024 B MPS SS */
} sim_usb_faults_t;

static inline sim_usb_faults_t sim_usb_faults_none(void)
{
    sim_usb_faults_t f = { 0u, 0u, 0u, false, 0u, 0u };
    return f;
}

#endif /* SIM_USB_FAULTS_H */
