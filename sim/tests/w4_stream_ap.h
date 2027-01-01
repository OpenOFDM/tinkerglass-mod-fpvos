/* SPDX-License-Identifier: MIT */
/*
 * w4_stream_ap.h — What w4_stream_test.c has to do inside the bridge (w4_stream_ap.c).
 */
#ifndef W4_STREAM_AP_H
#define W4_STREAM_AP_H

#include <stdbool.h>
#include <stdint.h>

typedef struct w4_ap_state {
    uint32_t mhz;       /* the wide link it is on, 0: none */
    uint32_t taken;     /* bursts followed since it began there */
    uint32_t finds;     /* searches for the air unit since then */
    uint32_t overruns;
} w4_ap_state_t;

/* On to a link of `mhz` at rate `rate` (k_fpvos_rate[]), `most` MHz allowed, as after a login. False while the bridge is not ready for it:
 * it starts the DSP itself. */
bool w4_ap_begin(uint32_t mhz, uint32_t rate, uint32_t most);

/* The policy has chosen that width. Before the air unit says that it goes there. */
void w4_ap_width(uint32_t mhz);

void w4_ap_look(w4_ap_state_t *to);

#endif /* W4_STREAM_AP_H */
