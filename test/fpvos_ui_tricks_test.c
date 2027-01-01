/* Tricks flown in a small simulator and read as the flight controller's answers come to us: 20 or 50 a second, in bursts, some lost. The flights are
 * those of kestrel-gnd's tools/test/tricks_test.cpp (GPL-3.0).
 *
 * Parts of this file are ported from kestrel-gnd, the receiver of fpvOS (https://github.com/gehee/kestrel-gnd):
 * the flights of tools/test/tricks_test.cpp.
 * Copyright (C) 2026 gehee and the kestrel-gnd contributors.
 * Those parts are free software under the GNU General Public License, version 3, as published by the Free
 * Software Foundation, and come WITHOUT ANY WARRANTY; see LICENSES/GPL-3.0-only.txt. Changed for this mod
 * since 2026-12-31.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later AND GPL-3.0-only
 */
#include "fpvos_ui_tricks.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PI 3.14159265358979323846
enum { PITCH, YAW, ROLL };

typedef struct { int64_t rx; uint8_t d[18]; } answer;
static struct {
    fpvos_tricks t;
    int64_t us, next;
    double  down[3];
    int     ground, hz, lose; /* percent */
    double  acc_1g, per_dps;
    unsigned r;
    answer  air[16];
    int     n_air, n;
    fpvos_trick got[16];
} s;

static double rnd(void) { s.r = s.r * 1103515245u + 12345u; return (s.r >> 8 & 0xffffffu) / 16777216.0; }
static double gauss(void) { return sqrt(-2.0 * log(rnd() + 1e-9)) * cos(2 * PI * rnd()); }

static void put16(uint8_t *p, double v) {
    const int16_t i = (int16_t)lround(v > 32767 ? 32767 : v < -32768 ? -32768 : v);
    p[0] = (uint8_t)i, p[1] = (uint8_t)((uint16_t)i >> 8);
}

static void deliver(const answer *a) {
    const uint32_t before = s.t.version;
    const int64_t ms = s.t.last_ms;
    fpvos_tricks_msp(&s.t, 102u, a->d, sizeof a->d, a->rx);
    if (s.t.version != before && s.t.have_last && (s.t.last_ms != ms || !s.n) && s.n < 16) s.got[s.n++] = s.t.last;
}

/* a millisecond: turning so, degrees a second; pushed so, g */
static void feed(const double w[3], double thrust) {
    double f[3] = { 0, -thrust, 0 }, wa[3], fa[3];
    for (int i = 0; i < 3; i++) {
        if (s.ground) f[i] = -s.down[i];
        wa[i] = w[i] + 1.5 * gauss();
        fa[i] = f[i] + (s.ground ? 0.0005 : 0.05) * gauss();
    }
    if (s.us >= s.next) {
        answer a = { .rx = ((s.us + 2000) / 8333 + 1) * 8333 + 2000 + (int64_t)(rnd() * 6000) };
        const double g[3] = { wa[2], -wa[0], -wa[1] }, c[3] = { fa[2], -fa[0], -fa[1] }; /* x forward, y left, z up */
        for (int i = 0; i < 3; i++) put16(a.d + 2 * i, c[i] * s.acc_1g), put16(a.d + 6 + 2 * i, g[i] * s.per_dps);
        if (rnd() * 100.0 >= s.lose && s.n_air < 16) s.air[s.n_air++] = a;
        s.next = s.us + (s.hz == 50 ? (rnd() < 0.6 ? 25000 : 12500) : 1000000 / s.hz);
    }
    for (int i = 0; i < s.n_air;) {
        if (s.air[i].rx > s.us) { i++; continue; }
        const answer a = s.air[i];
        memmove(s.air + i, s.air + i + 1, (size_t)(--s.n_air - i) * sizeof s.air[0]);
        deliver(&a);
    }
    const double n = sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]);
    if (n > 1e-9) {
        const double ang = -n * 1e-3 * PI / 180, k[3] = { w[0] / n, w[1] / n, w[2] / n }, c = cos(ang), q = sin(ang);
        double *d = s.down;
        const double kv = k[0] * d[0] + k[1] * d[1] + k[2] * d[2];
        const double x[3] = { k[1] * d[2] - k[2] * d[1], k[2] * d[0] - k[0] * d[2], k[0] * d[1] - k[1] * d[0] };
        for (int i = 0; i < 3; i++) d[i] = d[i] * c + x[i] * q + k[i] * kv * (1 - c);
    }
    s.us += 1000;
}
static void hold(int ms, double thrust) { static const double w[3]; while (ms-- > 0) feed(w, thrust); }
static void turn(double p, double y, double r, int ms, double thrust) {
    for (int i = 0; i < ms; i++) {
        double k = i < 40 ? (i + 0.5) / 40 : 1.0;
        if (ms - i < 40) k = fmin(k, (ms - i - 0.5) / 40);
        const double w[3] = { p * k, y * k, r * k };
        feed(w, thrust);
    }
}
static void spin(int axis, double deg, double dps, double thrust) {
    double w[3] = { 0, 0, 0 };
    w[axis] = deg > 0 ? dps : -dps;
    turn(w[0], w[1], w[2], (int)lround(fabs(deg) / dps * 1000.0 + 40), thrust);
}
static void orbit(double bank, double dps, int ms) {
    spin(ROLL, bank, 150, 0.6);
    for (int i = 0; i < ms; i++) {
        const double w[3] = { dps * s.down[0], dps * s.down[1], dps * s.down[2] };
        feed(w, 1.0 / cos(bank * PI / 180));
    }
    spin(ROLL, -bank, 150, 0.6);
}
static void status(int armed) {
    uint8_t d[11] = { 0 };
    d[6] = (uint8_t)armed;
    fpvos_tricks_msp(&s.t, 101u, d, sizeof d, s.us);
}
static void fresh(int hz, int lose, unsigned seed) {
    memset(&s, 0, sizeof s);
    fpvos_tricks_init(&s.t);
    s.us = 1000000, s.down[1] = 1, s.ground = 1, s.hz = hz, s.lose = lose, s.acc_1g = seed % 2u ? 512 : 2048, s.per_dps = 16.4, s.r = seed * 7919u;
    status(0);
    hold(1500, 1.0);
    status(1);
    s.ground = 0;
    hold(700, 1.0);
}

static void backflip(void) { spin(PITCH, 360, 800, 0.6); }
static void frontflip(void) { spin(PITCH, -360, 700, 0.6); }
static void backflip2(void) { spin(PITCH, 720, 900, 0.6); }
static void backflip_fast(void) { spin(PITCH, 360, 1200, 0.6); }
static void roll1(void) { spin(ROLL, 360, 900, 0.6); }
static void roll3(void) { spin(ROLL, -1080, 1000, 0.6); }
static void roll2(void) { spin(ROLL, 720, 1500, 0.6); }
static void yaw2(void) { spin(YAW, 720, 600, 0.6); }
static void inverted(void) { spin(ROLL, 180, 500, 0.6), hold(200, 0.2), spin(YAW, 360, 500, 0.2), hold(200, 0.2), spin(ROLL, 180, 500, 0.6); }
static void loop(void) { spin(PITCH, 360, 200, 2.0); }
static void barrel(void) { turn(180, 0, 300, 1240, 1.2); }
static void trippy2(void) { turn(0, 700, 350, 1060, 0.6); }
static void splits(void) { spin(ROLL, -180, 500, 0.6), spin(PITCH, 180, 250, 1.5); }
static void orbit1(void) { orbit(70, 150, 3000); }
static void slow_yaw(void) { spin(YAW, 360, 90, 1.0); }
static void short_flip(void) { spin(PITCH, 280, 800, 0.6); }
static void wave(void) { for (int a = 0; a < 3; a++) spin(a, 90, 500, 0.6), spin(a, -90, 500, 0.6), hold(300, 1.0); }
static void busy(void) {
    for (int k = 0; k < 10; k++) turn(60 * sin(k), 80, 70 * cos(k * 1.7), 300, 1.1), turn(-60 * sin(k), -40, -70 * cos(k * 1.7), 300, 1.1);
}
static const struct { void (*fly)(void); const char *name; } FLIGHTS[] = {
    { backflip, "BACKFLIP" }, { frontflip, "FRONT FLIP" }, { backflip2, "DOUBLE BACKFLIP" }, { backflip_fast, "BACKFLIP" }, { roll1, "ROLL" },
    { roll3, "TRIPLE ROLL" }, { roll2, "DOUBLE ROLL" }, { yaw2, "DOUBLE YAW SPIN" }, { inverted, "INVERTED YAW SPIN" }, { loop, "POWER LOOP" },
    { barrel, "BARREL ROLL" }, { trippy2, "DOUBLE TRIPPY SPIN" }, { splits, "SPLIT-S" }, { orbit1, "ORBIT" },
    { slow_yaw, NULL }, { short_flip, NULL }, { wave, NULL }, { busy, NULL },
};
#define N_FLIGHTS ((int)(sizeof FLIGHTS / sizeof FLIGHTS[0]))

static int right(const char *name) { return name ? s.n == 1 && !strcmp(s.got[0].name, name) : s.n == 0; }

/* Returns how many were read as something else, out of `runs` of each */
static int all(int hz, int lose, int runs, int *of) {
    int bad = 0;
    for (int i = 0; i < N_FLIGHTS; i++) {
        int wrong = 0;
        for (int k = 1; k <= runs; k++, (*of)++) {
            fresh(hz, lose, (unsigned)k);
            FLIGHTS[i].fly();
            hold(1500, 1.0);
            wrong += !right(FLIGHTS[i].name);
        }
        if (wrong) printf("  %d a second, %d %% lost: %s wrong in %d of %d\n", hz, lose, FLIGHTS[i].name ? FLIGHTS[i].name : "nothing", wrong, runs);
        bad += wrong;
    }
    /* and the library's moves, as it shows them */
    for (int i = 0; i < FPVOS_MOVES; i++) {
        int wrong = 0;
        char name[32];
        fpvos_trick_name(fpvos_moves[i].kind, 1, fpvos_moves[i].dir, name, sizeof name);
        for (int k = 1; k <= runs; k++, (*of)++) {
            fresh(hz, lose, (unsigned)k + 50u);
            for (int g = 0; g < FPVOS_MOVE_SEGS && fpvos_moves[i].seg[g].ms; g++) {
                const fpvos_move_seg *q = &fpvos_moves[i].seg[g];
                turn(q->pitch, q->yaw, q->roll, q->ms, q->thrust);
            }
            hold(1500, 1.0);
            wrong += !right(name);
        }
        if (wrong) printf("  %d a second, %d %% lost: the library's %s wrong in %d of %d\n", hz, lose, name, wrong, runs);
        bad += wrong;
    }
    return bad;
}

static void test_names(void) {
    char n[32];
    assert(fpvos_trick_points(FPVOS_TRICK_FLIP, 1) == 100 && fpvos_trick_points(FPVOS_TRICK_FLIP, 2) == 300);
    assert(fpvos_trick_points(FPVOS_TRICK_ROLL, 3) == 600 && fpvos_trick_points(FPVOS_TRICK_ROLL, 4) == 1000);
    assert(fpvos_trick_points(FPVOS_TRICK_YAW_SPIN, 1) == 60 && fpvos_trick_points(FPVOS_TRICK_TRIPPY_SPIN, 1) == 300 && fpvos_trick_points(FPVOS_TRICK_ORBIT, 1) == 50);
    fpvos_trick_name(FPVOS_TRICK_FLIP, 2, 1, n, sizeof n), assert(!strcmp(n, "DOUBLE BACKFLIP"));
    fpvos_trick_name(FPVOS_TRICK_FLIP, 1, -1, n, sizeof n), assert(!strcmp(n, "FRONT FLIP"));
    fpvos_trick_name(FPVOS_TRICK_ROLL, 6, 1, n, sizeof n), assert(!strcmp(n, "6x ROLL"));
    fpvos_trick_name(FPVOS_TRICK_INV_YAW_SPIN, 2, 1, n, sizeof n), assert(!strcmp(n, "DOUBLE INVERTED YAW SPIN"));
    assert(fpvos_move_goal(0) == 1 && fpvos_move_goal(1) == 5 && fpvos_move_goal(49) == 50 && fpvos_move_goal(250) == 500 && fpvos_move_goal(499) == 500);
    assert(fpvos_move_goal_before(0) == 0 && fpvos_move_goal_before(1) == 1 && fpvos_move_goal_before(30) == 25 && fpvos_move_goal_before(600) == 500);
    for (int i = 0; i < FPVOS_MOVES; i++) {
        assert(fpvos_move_index(fpvos_moves[i].kind, fpvos_moves[i].dir) == i);
        assert(fpvos_move_fly(i, 60, NULL, 0) > 60 && fpvos_move_fly(i, 60, NULL, 0) < 400);
    }
}

static void test_score(void) {
    fpvos_trick_view v;
    fresh(50, 0, 1u);
    backflip(), hold(500, 1.0), roll1(), hold(600, 1.0);
    fpvos_tricks_view(&s.t, s.us / 1000, &v);
    assert(v.on && v.flying && v.combo_n == 2 && v.combo_points == 200 && v.combo_mult == 2 && v.score == 0 && v.tricks == 2);
    hold(2600, 1.0); /* the combo's time runs out: 200 points twice */
    fpvos_tricks_view(&s.t, s.us / 1000, &v);
    assert(v.combo_n == 0 && v.score == 400 && v.banked_points == 400 && v.banked_n == 2 && v.score_before == 0 && v.best == 400);
    yaw2(), hold(700 + FPVOS_CRASH_BEFORE_MS, 1.0);
    status(0); /* disarmed: the combo is banked, the card shown */
    fpvos_tricks_view(&s.t, s.us / 1000, &v);
    assert(!v.flying && v.card && v.ended.score == 400 + 180 && v.ended.tricks == 3 && v.ended.best_combo == 400 && v.ended.new_best && !strcmp(v.ended.best_trick, "DOUBLE YAW SPIN"));
    s.n = 0;
    backflip(), hold(1000, 1.0); /* turned over in the hand */
    assert(s.n == 0);
    fpvos_tricks_view(&s.t, s.us / 1000 + FPVOS_CARD_MS + 1, &v);
    assert(!v.card);
    hold(FPVOS_CRASH_AFTER_MS, 1.0);
    fpvos_tricks_mode(&s.t, FPVOS_TRICKS_ON); /* on the bench it scores then too, until it has been put down */
    backflip(), hold(1000, 1.0);
    assert(s.n == 1 && s.t.flying);
    s.down[0] = s.down[2] = 0, s.down[1] = 1, s.ground = 1;
    hold(7000, 1.0);
    assert(!s.t.flying && s.t.card && s.t.ended.score == 100 && !s.t.ended.new_best);
    char text[1024];
    static fpvos_tricks back;
    assert(s.t.save && fpvos_tricks_save(&s.t, text, sizeof text) > 0 && !s.t.save);
    fpvos_tricks_init(&back);
    fpvos_tricks_load(&back, text);
    assert(back.best == 580 && back.move[0].landed == 2 && back.move[2].landed == 1 && back.move[3].turns == 2 && !memcmp(back.move, s.t.move, sizeof back.move));
    assert(fpvos_tricks_save(&s.t, text, 40) == -1);
    fpvos_tricks_mode(&s.t, FPVOS_TRICKS_OFF);
    const uint32_t was = s.t.samples;
    s.ground = 0, backflip(), hold(500, 1.0);
    fpvos_tricks_view(&s.t, s.us / 1000, &v);
    assert(!v.on && !v.flying && !v.have_last && s.t.samples == was && v.best == 580);
}

/* A crash: it turns over, is disarmed and tumbles on; then flies again. As in a flight of 2027-01-01, with Trick Score ON */
static void test_crash(void) {
    for (int mode = FPVOS_TRICKS_AUTO; mode <= FPVOS_TRICKS_ON; mode++) {
        fpvos_trick_view v;
        fresh(50, 0, 1u);
        fpvos_tricks_mode(&s.t, mode);
        backflip(), hold(4000, 1.0); /* a real one, banked */
        assert(s.n == 1 && s.t.flight.score == 100);
        loop(), hold(600, 1.0);      /* the crash looks like one */
        assert(s.n == 2 && s.t.combo_n == 1);
        status(0);
        fpvos_tricks_view(&s.t, s.us / 1000, &v);
        assert(v.card && v.ended.score == 100 && v.ended.tricks == 1 && !strcmp(v.ended.best_trick, "BACKFLIP") && !v.have_last);
        assert(s.t.move[fpvos_move_index(FPVOS_TRICK_POWER_LOOP, 1)].landed == 0 && s.t.move[fpvos_move_index(FPVOS_TRICK_FLIP, 1)].landed == 1);
        trippy2(), hold(1000, 1.0);  /* it tumbles on */
        assert(s.t.move[fpvos_move_index(FPVOS_TRICK_TRIPPY_SPIN, 1)].landed == 0 && !s.t.flying);
        status(1);                   /* and flies again: all of that counts */
        roll1(), hold(4000, 1.0);
        assert(s.t.flight.tricks == 1 && s.t.flight.score == 100 && s.t.move[fpvos_move_index(FPVOS_TRICK_ROLL, 1)].landed == 1);
    }
}

/* A crash read as two tricks and more: all of them are taken back, those of the flight stay */
static void test_crash_of_two(void) {
    const fpvos_trick flip = { .kind = FPVOS_TRICK_FLIP, .turns = 1, .dir = 1, .points = 100, .name = "BACKFLIP" };
    const fpvos_trick big = { .kind = FPVOS_TRICK_POWER_LOOP, .turns = 1, .dir = 1, .points = 200, .name = "POWER LOOP" };
    const fpvos_trick spin3 = { .kind = FPVOS_TRICK_TRIPPY_SPIN, .turns = 3, .dir = 1, .points = 1800, .name = "TRIPLE TRIPPY SPIN" };
    const int at_flip = fpvos_move_index(FPVOS_TRICK_FLIP, 1), at_big = fpvos_move_index(FPVOS_TRICK_POWER_LOOP, 1), at_spin = fpvos_move_index(FPVOS_TRICK_TRIPPY_SPIN, 1);
    static fpvos_tricks t;
    fpvos_tricks_init(&t);
    fpvos_tricks_armed(&t, 1, 1000);
    fpvos_tricks_land(&t, &flip, 5000);
    fpvos_tricks_land(&t, &big, 6900), fpvos_tricks_land(&t, &spin3, 7600), fpvos_tricks_land(&t, &spin3, 8000);
    fpvos_tricks_armed(&t, 0, 8300);    /* the flip is 3.3 s old: that was a trick */
    assert(t.ended.score == 100 && t.ended.tricks == 1 && t.best == 100 && !strcmp(t.ended.best_trick, "BACKFLIP") && t.save);
    assert(t.move[at_flip].landed == 1 && !t.move[at_big].landed && !t.move[at_spin].landed && !t.move[at_spin].turns && !t.have_last);
    /* nothing but the crash: no flight, and nothing to keep */
    t.save = t.card = 0;
    fpvos_tricks_armed(&t, 1, 20000);
    fpvos_tricks_land(&t, &big, 25000), fpvos_tricks_land(&t, &spin3, 25900);
    fpvos_tricks_armed(&t, 0, 26400);
    assert(!t.save && !t.card && !t.flying && t.best == 100 && !t.move[at_big].landed && !t.move[at_spin].landed);
    /* more at once than are remembered: the rest stays, and nothing breaks */
    fpvos_tricks_armed(&t, 1, 40000);
    for (int i = 0; i < 11; i++) fpvos_tricks_land(&t, &flip, 41000 + i * 100);
    fpvos_tricks_armed(&t, 0, 42100);
    assert(t.ended.tricks == 11 - FPVOS_TRICKS_BACK && t.move[at_flip].landed == 1 + 11 - FPVOS_TRICKS_BACK);
}

/* Answers that come in heaps never go back in time */
static void test_heaps(void) {
    fpvos_trick_feed f;
    const int16_t acc[3] = { 0, 0, 512 }, gyro[3] = { 0 };
    double w[3], a[3];
    int64_t rx = 1000000, was = 0, at;
    srand(5);
    fpvos_trick_feed_init(&f);
    for (int i = 0; i < 20000; i++) {
        rx += rand() % 6 ? rand() % 3 : rand() % 140000;
        fpvos_trick_convert(&f, rx, acc, gyro, &at, w, a);
        assert(at > was);
        was = at;
    }
}

/* The link goes away in flight: what was flown is kept. Another air unit's flight controller may count otherwise */
static void test_gone(void) {
    fresh(50, 0, 1u);
    fpvos_tricks_msp(&s.t, 2u, (const uint8_t *)"INAV", 4u, s.us);
    s.per_dps = 1.0;
    backflip(), hold(1500, 1.0);
    assert(s.t.flying && s.t.combo_n == 1);
    fpvos_tricks_gone(&s.t, 0, s.us / 1000);
    assert(!s.t.flying && s.t.armed == -1 && s.t.best == 100 && s.t.save && s.t.move[fpvos_move_index(FPVOS_TRICK_FLIP, 1)].landed == 1 && s.t.feed.gyro_per_dps == 1.0);
    fpvos_tricks_gone(&s.t, 1, s.us / 1000);
    assert(s.t.feed.gyro_per_dps == 16.4 && s.t.best == 100);
}

/* INAV sends degrees a second, and messages cut short or of other kinds do nothing */
static void test_messages(void) {
    fresh(50, 0, 2u);
    fpvos_tricks_msp(&s.t, 2u, (const uint8_t *)"INAV", 4u, s.us);
    s.per_dps = 1.0;
    backflip(), hold(1500, 1.0);
    assert(right("BACKFLIP"));
    fpvos_tricks_msp(&s.t, 2u, (const uint8_t *)"BTFL", 4u, s.us);
    assert(s.t.feed.gyro_per_dps == 16.4);
    const uint8_t d[18] = { 0 };
    const uint32_t was = s.t.samples;
    fpvos_tricks_msp(&s.t, 102u, d, 11u, s.us), fpvos_tricks_msp(&s.t, 101u, d, 10u, s.us), fpvos_tricks_msp(&s.t, 2u, d, 3u, s.us), fpvos_tricks_msp(&s.t, 182u, d, 18u, s.us);
    assert(s.t.samples == was && s.t.armed == 1);
}

int main(void) {
    test_names();
    test_score();
    test_messages();
    test_crash();
    test_crash_of_two();
    test_heaps();
    test_gone();
    int of50 = 0, of20 = 0, of_lost = 0, of13 = 0;
    const int b50 = all(50, 0, 6, &of50), b20 = all(20, 0, 6, &of20), lost = all(20, 10, 6, &of_lost), b13 = all(20, 35, 6, &of13);
    printf("read wrong: %d of %d at 50 a second, %d of %d at 20, %d of %d at 20 with one in ten lost, %d of %d with 35 in a hundred, as flown\n", b50, of50, b20, of20, lost, of_lost, b13, of13);
    fflush(stdout);
    assert(b50 * 50 <= of50); /* 1,500 degrees a second are 37 from one answer to the next: a turn more or less, now and then */
    assert(b20 * 20 <= of20);
    assert(lost * 20 <= of_lost);
    assert(b13 * 8 <= of13); /* 6 in 10 were wrong on the original's even clock */
    printf("fpvos_ui_tricks_test: all passed\n");
    return 0;
}
