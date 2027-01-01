/*
 * fpvos_panel_out_test.c — service/panel_out.c against a made-up display HAL: which panels it takes, and that one left at
 * another of DJI's rates is not touched before it is locked and gets that rate back.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#undef NDEBUG
#include <assert.h>
#include <time.h>
#include <unistd.h>

static double clock_us = 1e6; /* made up too: no waiting, and the same on any computer */
static int made_up_clock(clockid_t c, struct timespec *t) {
    (void)c;
    t->tv_sec = (time_t)(clock_us / 1e6);
    t->tv_nsec = (long)((clock_us - (double)t->tv_sec * 1e6) * 1e3);
    return 0;
}
static int made_up_sleep(useconds_t us) { clock_us += us; return 0; }
#define clock_gettime made_up_clock
#define usleep made_up_sleep

#include "../service/panel_out.c"

static uint32_t now_w[T_WORDS];
static const uint32_t own[T_WORDS] = { 237600, 1920, 2040, 2084, 2135, 0, 1080, 1096, 1098, 1112, 0, 0, 0 };
static const uint32_t dji60[T_WORDS] = { 237600, 1920, 2040, 2084, 3465, 0, 1080, 1128, 1130, 1144, 0, 0, 0 };
static int sets, modes, lit = 1, refuse;

static int get(void *d, void *w) { (void)d; memcpy(w, now_w, sizeof now_w); return 0; }
static int set(void *d, void *w) { (void)d; sets++; if (refuse) return -1; memcpy(now_w, w, sizeof now_w); return 0; }
static int mode(void *d, void *w) { (void)d; (void)w; modes++; memcpy(now_w, own, sizeof own); return 0; }
static int light(void *d, unsigned char on) { (void)d; lit = on; return 0; }
static int sync_(void *d) {
    (void)d;
    const double T = (double)now_w[T_H] * now_w[T_V] * 1e3 / now_w[T_KHZ];
    clock_us = (floor(clock_us / T + 0.001) + 1.0) * T;
    return 0;
}

/* in place of libduml_hal.so */
void *dlsym(void *lib, const char *name) {
    (void)lib;
    static const struct { const char *name; void *f; } t[] = {
        { "duss_hal_display_timing_detail_get", (void *)get }, { "duss_hal_display_timing_detail_set", (void *)set },
        { "duss_hal_display_timing_set", (void *)mode }, { "duss_hal_display_output_ctrl", (void *)light },
        { "duss_hal_display_wait_sync_signal", (void *)sync_ },
    };
    for (size_t i = 0; i < sizeof t / sizeof t[0]; i++) if (!strcmp(t[i].name, name)) return t[i].f;
    return NULL;
}

static void lock(panel_out *p) { /* as panel_out_align() leaves it, without its guard process */
    memcpy(now_w, own, sizeof own);
    now_w[T_V] = 1237;
    p->h = 2135, p->v = 1237;
}

int main(void) {
    panel_out p;
    memcpy(now_w, own, sizeof own);
    assert(panel_out_open(&p, NULL, NULL) == 0 && !p.found_other);
    lock(&p);
    assert(panel_out_restore(&p) == 0 && !p.h && lit && !memcmp(now_w, own, sizeof own) && !sets);

    memcpy(now_w, dji60, sizeof dji60);
    assert(panel_out_open(&p, NULL, NULL) == 0 && p.found_other);
    assert(panel_out_restore(&p) == 0 && !sets && !memcmp(now_w, dji60, sizeof dji60)); /* never locked: never touched */
    for (int i = 0; i < 2; i++) { /* more than once in a session */
        lock(&p);
        assert(panel_out_restore(&p) == 0 && !p.h && lit && !memcmp(now_w, dji60, sizeof dji60));
    }

    lock(&p); /* it cannot be had: DJI's default */
    refuse = 1;
    assert(panel_out_restore(&p) == 0 && lit && !memcmp(now_w, own, sizeof own));

    now_w[T_W] = 1280; /* not the panel we know */
    assert(panel_out_open(&p, NULL, NULL) != 0);
    memcpy(now_w, own, sizeof own);
    now_w[T_H] = 0;
    assert(panel_out_open(&p, NULL, NULL) != 0);
    puts("fpvos_panel_out_test: ok");
    return 0;
}
