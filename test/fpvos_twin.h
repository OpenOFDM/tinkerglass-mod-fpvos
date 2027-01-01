/*
 * fpvos_twin.h — what the parts of the simulated link (fpvos_twin.c) share: the modem's memory at its own addresses, and its time.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_TWIN_H
#define FPVOS_TWIN_H

#include <stdint.h>

extern double twin_us;                      /* the time, us since the start */
volatile uint32_t *twin_reg(uintptr_t at);  /* the bridge looks at a register, or at another chip's memory: that takes time */
void twin_wait(double us);

/* fpvos_twin_ap.c: the bridge */
typedef struct {
    uint32_t mhz, taken, missed, overruns, finds, anchored, place, gap, state;
    uint32_t probing, rx_b2, probes, switches;
    uint32_t looks, asked, guessed, spoilt, short_of, not_asked;
    uint32_t down[4], rate_target, falls, moves, width, waits;
    int32_t  step;
} twin_ap;
typedef struct { uint32_t mhz, most, rate; int fixed_rate, antennas; int32_t narrow; } twin_start;
void twin_ap_run(const twin_start *s);      /* does not come back while there is a link */
void twin_ap_look(twin_ap *to);
void twin_ap_flap(void);
const char *twin_ap_why(void);
void twin_usb_sent(uint32_t at, uint32_t bytes); /* a transfer to the host begins */
void twin_usb_done(void);

/* fpvos_twin_cp.c: the chip that reads the headers */
void twin_cp_ready(void);
void twin_cp_job(void);                     /* does what its mailbox asks for, at once */

/* The messages in our replies are the host's, and the bridge does not know them: these words stand for them here */
enum { TWIN_W_NUMBER = 2, TWIN_W_ALWAYS, TWIN_W_RATE, TWIN_W_ASKS };
#define TWIN_TELLS 0x100u                   /* the rate is named, not asked for */

#endif
