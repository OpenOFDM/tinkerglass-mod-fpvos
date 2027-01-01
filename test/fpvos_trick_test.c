/*
 * fpvos_trick_test.c — Host unit tests for freestyle trick detection,
 * combo chaining, timeout reset, library summary, and persistence round-trip.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "fpvos_trick.h"

static void feed_gyro(fpvos_trick *t, uint64_t *t_us, float gx, float gy, float gz,
                      float roll, float pitch, float yaw, int have_att, int steps, uint64_t step_us) {
    for (int i = 0; i < steps; i++) {
        *t_us += step_us;
        fpvos_trick_sample s;
        memset(&s, 0, sizeof s);
        s.gx_dps = gx;
        s.gy_dps = gy;
        s.gz_dps = gz;
        s.roll_deg = roll;
        s.pitch_deg = pitch;
        s.yaw_deg = yaw;
        s.have_att = have_att;
        s.have_gyro = 1;
        s.armed = 1;
        s.t_us = *t_us;
        fpvos_trick_update(t, &s);
    }
}

static void settle(fpvos_trick *t, uint64_t *t_us, int steps, uint64_t step_us) {
    feed_gyro(t, t_us, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1, steps, step_us);
}

static void test_flips_rolls_yaw_and_combo(void) {
    fpvos_trick tr;
    fpvos_trick_init(&tr);
    fpvos_trick_set_enabled(&tr, 1);

    uint64_t t_us = 1000000u;
    /* Initial armed sample */
    settle(&tr, &t_us, 2, 20000u);

    /* 1. Frontflip: +450 deg/s pitch for 0.80 s = 360 deg, then settle 0.16 s */
    feed_gyro(&tr, &t_us, 0.0f, 450.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0, 40, 20000u);
    settle(&tr, &t_us, 8, 20000u);

    fpvos_trick_hud h;
    fpvos_trick_snapshot(&tr, t_us, &h);
    assert(h.active == 1);
    assert(h.score == 100);
    assert(h.combo == 1);
    assert(!strcmp(h.callout, "FRONTFLIP"));
    assert(h.callout_pts == 100);
    assert(fabsf(h.callout_alpha - 1.0f) < 1e-4f);

    /* 2. Chain a Right Roll within 4.0 s -> 2x combo (100 * 2 = 200 pts, total 300) */
    feed_gyro(&tr, &t_us, 450.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0, 40, 20000u);
    settle(&tr, &t_us, 8, 20000u);
    fpvos_trick_snapshot(&tr, t_us, &h);
    assert(h.combo == 2);
    assert(h.score == 300);
    assert(!strcmp(h.callout, "RIGHT ROLL"));
    assert(h.callout_pts == 200);

    /* 3. Chain a Yaw Spin 360 within 4.0 s -> 3x combo (120 * 3 = 360 pts, total 660) */
    feed_gyro(&tr, &t_us, 0.0f, 0.0f, 450.0f, 0.0f, 0.0f, 0.0f, 0, 40, 20000u);
    settle(&tr, &t_us, 8, 20000u);
    fpvos_trick_snapshot(&tr, t_us, &h);
    assert(h.combo == 3);
    assert(h.score == 660);
    assert(!strcmp(h.callout, "YAW SPIN 360"));
    assert(h.callout_pts == 360);

    /* 4. Chain a Double Backflip (720 deg -> 250 base * 4x = 1000 pts, total 1660) */
    feed_gyro(&tr, &t_us, 0.0f, -600.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0, 60, 20000u);
    settle(&tr, &t_us, 8, 20000u);
    fpvos_trick_snapshot(&tr, t_us, &h);
    assert(h.combo == 4);
    assert(h.score == 1660);
    assert(!strcmp(h.callout, "2X BACKFLIP"));
    assert(h.callout_pts == 1000);

    /* 5. Callout fade check: at +2.0 s alpha should be ~0.5, at +2.6 s alpha == 0 */
    fpvos_trick_snapshot(&tr, tr.callout_us + 2000000u, &h);
    assert(h.callout_alpha > 0.45f && h.callout_alpha < 0.55f);
    fpvos_trick_snapshot(&tr, tr.callout_us + 2600000u, &h);
    assert(h.callout_alpha == 0.0f && h.callout[0] == '\0');

    /* 6. Combo timeout after > 4.0 s: next Left Roll should reset combo back to 1x */
    t_us += 4500000u;
    settle(&tr, &t_us, 2, 20000u);
    feed_gyro(&tr, &t_us, -450.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0, 40, 20000u);
    settle(&tr, &t_us, 8, 20000u);
    fpvos_trick_snapshot(&tr, t_us, &h);
    assert(h.combo == 1);
    assert(h.score == 1760);
    assert(!strcmp(h.callout, "LEFT ROLL"));
    assert(h.callout_pts == 100);

    printf("  [ok] flips, rolls, yaw spin, combo chaining & timeout\n");
}

static void test_split_s_powerloop_inverted_hang(void) {
    fpvos_trick tr;
    fpvos_trick_init(&tr);
    fpvos_trick_set_enabled(&tr, 1);

    uint64_t t_us = 1000000u;
    settle(&tr, &t_us, 2, 20000u);

    /* 1. Split-S: 180 deg roll (360 dps * 0.5 s), brief settle, then 180 deg pitch */
    feed_gyro(&tr, &t_us, 360.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0, 25, 20000u);
    settle(&tr, &t_us, 8, 20000u);
    feed_gyro(&tr, &t_us, 0.0f, -360.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0, 25, 20000u);
    settle(&tr, &t_us, 8, 20000u);

    fpvos_trick_hud h;
    fpvos_trick_snapshot(&tr, t_us, &h);
    assert(!strcmp(h.callout, "SPLIT-S"));
    assert(h.score == 150);

    /* 2. Powerloop: sustained pitch loop >= 1.2 s (240 dps * 1.5 s = 360 deg) */
    t_us += 5000000u; /* expire combo so score is predictable */
    settle(&tr, &t_us, 2, 20000u);
    feed_gyro(&tr, &t_us, 0.0f, -240.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0, 75, 20000u);
    settle(&tr, &t_us, 8, 20000u);
    fpvos_trick_snapshot(&tr, t_us, &h);
    assert(!strcmp(h.callout, "POWERLOOP"));
    assert(h.callout_pts == 200);

    /* 3. Inverted Hang: hold roll=175 deg for 1.6 s with low gyro rates */
    t_us += 5000000u;
    settle(&tr, &t_us, 2, 20000u);
    feed_gyro(&tr, &t_us, 0.0f, 0.0f, 0.0f, 175.0f, 0.0f, 0.0f, 1, 80, 20000u);
    fpvos_trick_snapshot(&tr, t_us, &h);
    assert(!strcmp(h.callout, "INVERTED HANG"));
    assert(h.callout_pts == 120);

    fpvos_trick_library lib;
    fpvos_trick_library_summary(&tr, &lib);
    assert(lib.total == FPVOS_TRICK_COUNT);
    assert(lib.unlocked == 3);
    assert(lib.counts[FPVOS_TRICK_SPLIT_S] == 1u);
    assert(lib.counts[FPVOS_TRICK_POWERLOOP] == 1u);
    assert(lib.counts[FPVOS_TRICK_INVERTED_HANG] == 1u);

    printf("  [ok] split-S, powerloop & inverted hang\n");
}

static void test_persistence_roundtrip(void) {
    const char *tmp_dir = getenv("TEMP");
    if (!tmp_dir || !*tmp_dir) tmp_dir = "/tmp";
    char path[320];
    snprintf(path, sizeof path, "%s/fpvos_trick_test_state.conf", tmp_dir);
    (void)remove(path);

    fpvos_trick a;
    fpvos_trick_init(&a);
    fpvos_trick_set_enabled(&a, 1);

    uint64_t t_us = 1000000u;
    settle(&a, &t_us, 2, 20000u);
    feed_gyro(&a, &t_us, 0.0f, 450.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0, 40, 20000u);
    settle(&a, &t_us, 8, 20000u);
    feed_gyro(&a, &t_us, 450.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0, 40, 20000u);
    settle(&a, &t_us, 8, 20000u);

    assert(a.best_score == 300);
    assert(fpvos_trick_save(&a, path) == 0);
    assert(a.dirty == 0);

    fpvos_trick b;
    fpvos_trick_init(&b);
    assert(fpvos_trick_load(&b, path) == 0);

    fpvos_trick_library lib;
    fpvos_trick_library_summary(&b, &lib);
    assert(lib.best_score == 300);
    assert(lib.unlocked == 2);
    assert(lib.counts[FPVOS_TRICK_FRONTFLIP] == 1u);
    assert(lib.counts[FPVOS_TRICK_RIGHT_ROLL] == 1u);

    fpvos_trick_reset_library(&b);
    fpvos_trick_library_summary(&b, &lib);
    assert(lib.best_score == 0 && lib.unlocked == 0);

    (void)remove(path);
    printf("  [ok] persistence round-trip & reset\n");
}

int main(void) {
    printf("fpvos_trick_test:\n");
    test_flips_rolls_yaw_and_combo();
    test_split_s_powerloop_inverted_hang();
    test_persistence_roundtrip();
    printf("PASS\n");
    return 0;
}
