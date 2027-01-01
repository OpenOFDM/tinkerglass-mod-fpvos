/* SPDX-License-Identifier: MIT */
/*
 * sim_usb.h — Virtual xHCI host controller wired to guest s2_dwc3_dma_area
 * and host seam for service/s2_loader.c (-DFPVOS_SIM_USB).
 */
#ifndef SIM_USB_H
#define SIM_USB_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "sim_usb_faults.h"

#define SIM_USB_FD_BASE 10000

int  sim_usb_init(void);
void sim_usb_shutdown(void);
void sim_usb_set_faults(const sim_usb_faults_t *f);

/* Hook wired to s2_mmio_set_dwc3_cb(): processes DEPCMD(STARTTRANSFER/ENDTRANSFER/SETEPCONFIG),
 * DCTL(RUN_STOP/CSFTRST), DALEPENA, and GEVNTCOUNT0 decrements against real s2_dwc3_dma_area. */
void sim_usb_on_dwc3_write(uint32_t reg_addr, uint32_t val, void *ctx);

/* Pumps EP0 enumeration (USBRST -> CONNECTDONE -> GET_DESCRIPTOR -> SET_ADDRESS ->
 * SET_CONFIGURATION(1)) and pending EP1 OUT/IN TRBs whenever scheduler ticks. */
void     sim_usb_pump(uint64_t now_bb64);
bool     sim_usb_is_enumerated(void);
uint32_t sim_usb_last_speed(void);

/* Seam called by service/s2_loader.c when compiled with -DFPVOS_SIM_USB */
int  sim_usb_open_bridge(int *out_ep_in, int *out_ep_out);
int  sim_usb_close(int fd);
int  sim_usb_bulk(int fd, int ep, const void *data, unsigned len, unsigned timeout_ms);
int  sim_usb_urb_submit(int fd, int ep, void *buf, int len, unsigned flags, void *ctx);
int  sim_usb_urb_reap(int fd, void **out_ctx, int *out_actual, int *out_status, bool blocking);
int  sim_usb_urb_discard(int fd, void *ctx);
int  sim_usb_poll(int fd, int timeout_ms);
int  sim_usb_get_region_slice(uint32_t region_blk, uint8_t out[8192]);
int  sim_usb_radio_load(const void *plan, const volatile int *stop);
int  sim_usb_radio_stock(int wait);

#endif /* SIM_USB_H */
