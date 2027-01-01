/*
 * fpvos_stream_turns_test.c — s2_bridge_stream_duplex() (service/s2_loader.c): with slots piled up, what is to be sent is
 * asked for after each of them, not after the last. In place of the simulator's USB (-DFPVOS_SIM_USB), a pile that never ends.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#undef NDEBUG
#include <assert.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "s2_loader.h"
#include "../sim/usb/sim_usb.h"

#define EP_IN 0x81
static struct { void *buf, *ctx; int len; } in[64], out[16];
static unsigned in_a, in_b, out_a, out_b;
static uint32_t cmd;
static int slots, pulls, slots_at_pull, worst;
static volatile int stop;

int sim_usb_open_bridge(int *a, int *b) { *a = EP_IN; *b = 1; return 5; }
int sim_usb_close(int fd) { (void)fd; return 0; }
int sim_usb_bulk(int fd, int ep, const void *d, unsigned len, unsigned ms) {
    (void)fd; (void)ms;
    uint32_t w[4];
    if (ep != EP_IN) { memcpy(w, d, sizeof w); cmd = w[1]; return (int)len; }
    if (len != sizeof w) return -1;
    w[0] = 0x53565046u; w[1] = cmd; w[2] = 0; w[3] = S2_DUPLEX_CONTINUOUS;
    memcpy((void *)(uintptr_t)d, w, sizeof w);
    return (int)sizeof w;
}
int sim_usb_urb_submit(int fd, int ep, void *buf, int len, unsigned flags, void *ctx) {
    (void)fd; (void)flags;
    if (ep == EP_IN) { in[in_b % 64].buf = buf; in[in_b % 64].ctx = ctx; in[in_b++ % 64].len = len; }
    else { out[out_b % 16].ctx = ctx; out[out_b++ % 16].len = len; }
    return 0;
}
int sim_usb_urb_reap(int fd, void **ctx, int *actual, int *status, bool blocking) {
    (void)fd; (void)blocking;
    *status = 0;
    if (out_a != out_b) { *ctx = out[out_a % 16].ctx; *actual = out[out_a++ % 16].len; return 0; }
    if (in_a == in_b) { errno = EAGAIN; return -1; }
    memset(in[in_a % 64].buf, 0, (size_t)in[in_a % 64].len);
    *ctx = in[in_a % 64].ctx; *actual = in[in_a++ % 64].len;
    return 0;
}
int sim_usb_urb_discard(int fd, void *ctx) { (void)fd; (void)ctx; return 0; }
int sim_usb_poll(int fd, int ms) { (void)fd; (void)ms; return 1; }
int sim_usb_get_region_slice(uint32_t b, uint8_t o[8192]) { (void)b; (void)o; return -1; }
int sim_usb_radio_load(const void *p, const volatile int *s) { (void)p; (void)s; return -1; }
int sim_usb_radio_stock(int w) { (void)w; return 0; }

static int on_slot(const uint8_t *s, void *c) {
    (void)s; (void)c;
    slots++;
    if (!stop && slots - slots_at_pull > worst) /* (then nothing is asked for any more) */
        worst = slots - slots_at_pull;
    if (slots == 200) stop = 1;
    return slots > 400; /* the old loop never came back to look at `stop` */
}
static int pull(void *c, s2_duplex_pkt *p) {
    (void)c;
    pulls++;
    slots_at_pull = slots;
    p->op = S2_DUPLEX_OP_HB;
    return slots & 1; /* something to send now and then */
}

int main(void) {
    uint32_t frames = 0;
    (void)s2_bridge_stream_duplex(3, S2_DUPLEX_CONTINUOUS, on_slot, NULL, pull, NULL, &stop, &frames, 2000);
    printf("fpvos_stream_turns_test: %d slots, %d times asked, at most %d slots between\n", slots, pulls, worst);
    assert(slots >= 200 && slots < 400 && worst == 1);
    return 0;
}
