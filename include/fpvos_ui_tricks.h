/*
 * fpvos_ui_tricks.h — freestyle tricks, read from the flight controller's gyro, and the points they score.
 *
 * fpvOS's HUD > Trick Score: motion/tricks.cpp and motion/trick_moves.cpp of kestrel-gnd (github.com/gehee/kestrel-gnd, GPL-3.0) in C, with
 * their figures: what counts as which trick, the points, the combos and the library's moves. What that has for an air unit with a gyro on its
 * camera is left out: a Lite+ has none, there the air unit asks the flight controller (MSP_RAW_IMU), 20 or 50 times a second.
 *
 * Pure logic with no I/O, clock or lock, for the host test. Axes: x right, y down, z forward.
 *
 * Parts of this file are ported from kestrel-gnd, the receiver of fpvOS (https://github.com/gehee/kestrel-gnd):
 * motion/tricks.cpp, motion/trick_moves.cpp.
 * Copyright (C) 2026 gehee and the kestrel-gnd contributors.
 * Those parts are free software under the GNU General Public License, version 3, as published by the Free
 * Software Foundation, and come WITHOUT ANY WARRANTY; see LICENSES/GPL-3.0-only.txt. Changed for this mod
 * since 2026-12-31.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later AND GPL-3.0-only
 */
#ifndef FPVOS_UI_TRICKS_H
#define FPVOS_UI_TRICKS_H

#include <stddef.h>
#include <stdint.h>

typedef enum {
    FPVOS_TRICK_FLIP,       /* about the pitch axis, quick: dir 1 back (nose up), -1 front */
    FPVOS_TRICK_ROLL,       /* dir 1 right */
    FPVOS_TRICK_YAW_SPIN,   /* quick, upright */
    FPVOS_TRICK_INV_YAW_SPIN,
    FPVOS_TRICK_POWER_LOOP, /* slow, about the pitch axis, over the top */
    FPVOS_TRICK_BARREL_ROLL, /* a slow roll with the nose pulled up through it */
    FPVOS_TRICK_TRIPPY_SPIN, /* a yaw spin with a flip or a roll turning in it */
    FPVOS_TRICK_SPLIT_S,    /* half a roll, then half a loop down */
    FPVOS_TRICK_HALF_MATTY, /* half a roll, then half a loop with the nose pushed */
    FPVOS_TRICK_IMMELMANN,  /* half a loop up, then half a roll */
    FPVOS_TRICK_ORBIT,      /* banked round the vertical, slower than a spin */
    FPVOS_TRICK_SIDE_FLIP,  /* a flip with the quad on its side */
} fpvos_trick_kind;

typedef struct {
    int     kind, turns, dir, points;
    float   deg, secs, peak; /* how far, how long, the fastest in degrees a second */
    int64_t end_us;
    char    name[32];
} fpvos_trick;

int  fpvos_trick_points(int kind, int turns);
void fpvos_trick_name(int kind, int turns, int dir, char *out, size_t cap);

/* ---- the detector ---- */

#define FPVOS_TRICK_RUNS 32
typedef struct { /* one way round about one axis, without stopping */
    int     axis, sign;
    double  deg, peak;
    int64_t t0, t1;
    double  other[3];  /* each axis's turning over it */
    int     known;     /* down was known as it began */
    double  down_y0, min_down_y, mean_down_y, mean_side, vert;
} fpvos_trick_run;

typedef struct {
    struct {
        int             active, pre_sign;
        fpvos_trick_run r;
        double          deg, cum0[3], cum1[3], pre, pre_cum[3], wsum, vsum, dsum, tsum, xsum;
        int64_t         pre_t0;
    } track[3];
    struct { int active, sign; double deg, peak, tilt_sum, tsum; int64_t t0, t1; } orbit;
    int64_t         last_t, rest_us;
    int             have_last, down_known, n_pending, n_out;
    double          last_w[3], w_lp[3], a_lp[3], vib, cum[3], down[3];
    fpvos_trick_run pending[FPVOS_TRICK_RUNS];
    fpvos_trick     out[8];
} fpvos_trick_detector;

void fpvos_trick_reset(fpvos_trick_detector *d, int down);
/* Rates in rad/s, the accelerometer in g, reading up at rest */
void fpvos_trick_sample(fpvos_trick_detector *d, int64_t t_us, const double w[3], const double a[3]);
int  fpvos_trick_take(fpvos_trick_detector *d, fpvos_trick *out);

/* ---- the flight controller's answers ---- */

typedef struct {
    int     have, n, acc_1g;
    int64_t t, last_rx;
    double  period, gyro_per_dps;
} fpvos_trick_feed;
void fpvos_trick_feed_init(fpvos_trick_feed *f);
/* An answer as it came: put on an even clock, into our axes and units */
void fpvos_trick_convert(fpvos_trick_feed *f, int64_t rx_us, const int16_t acc[3], const int16_t gyro[3], int64_t *t_us, double w[3], double a[3]);

/* ---- the library ---- */

typedef struct { int ms; float pitch, yaw, roll, thrust; } fpvos_move_seg; /* degrees a second; g along the aircraft's up */
#define FPVOS_MOVE_SEGS 7
typedef struct {
    const char    *id;
    int            kind, dir, multi; /* multi: doubles and triples are tricks too */
    float          fwd;              /* m/s along the nose; 0: in place */
    const char    *how, *reads;
    fpvos_move_seg seg[FPVOS_MOVE_SEGS];
} fpvos_move;
#define FPVOS_MOVES 13
extern const fpvos_move fpvos_moves[FPVOS_MOVES];
int fpvos_move_index(int kind, int dir);
int fpvos_move_level(int i);    /* 0 beginner, 1 intermediate, 2 advanced */
int fpvos_move_goal(int landed); /* the next count to aim for */
int fpvos_move_goal_before(int landed);

typedef struct { float R[9], p[3], pitch, yaw, roll, thrust; } fpvos_move_pose; /* world from body, row by row: x right, y up, z ahead; m */
/* The move flown at `hz` poses a second. Returns how many; `out` may be NULL */
int fpvos_move_fly(int i, int hz, fpvos_move_pose *out, int cap);

/* ---- a flight's score ---- */

#define FPVOS_COMBO_MS   2500
#define FPVOS_COMBO_MOST 5
#define FPVOS_CARD_MS    10000   /* the flight's card, after disarming */
/* A crash turns the aircraft over too. What is read just before disarming is taken back, and nothing counts for a while after it */
#define FPVOS_CRASH_BEFORE_MS 1500
#define FPVOS_CRASH_AFTER_MS  5000
#define FPVOS_TRICKS_BACK 8        /* so many are remembered for that */
#define FPVOS_REST_END_US 5000000 /* not armed: at rest this long ends a flight */
enum { FPVOS_TRICKS_OFF, FPVOS_TRICKS_AUTO, FPVOS_TRICKS_ON };

typedef struct { int score, tricks, best_combo, best_points, new_best; char best_trick[32]; } fpvos_trick_flight;

typedef struct { /* what the HUD draws from */
    int     on, flying, score, best, tricks, combo_n, combo_points, combo_mult;
    int64_t combo_until_ms;
    int     have_last;
    fpvos_trick last;
    int64_t last_ms;
    int     banked_points, banked_n, score_before;
    int64_t banked_ms;
    int     card;
    int64_t card_ms;
    fpvos_trick_flight ended;
} fpvos_trick_view;

typedef struct {
    fpvos_trick_detector det;
    fpvos_trick_feed     feed;
    int      mode, armed;  /* armed: -1 not known */
    int      flying, best;
    fpvos_trick_flight flight, ended;
    int      combo_n, combo_points;
    int64_t  combo_ms;
    int      banked_points, banked_n, score_before;
    int64_t  banked_ms;
    int      have_last, card;
    fpvos_trick last;
    int64_t  last_ms, card_ms;
    struct { int landed, turns; } move[FPVOS_MOVES];
    int64_t  disarmed_ms;  /* 0: not since this began */
    struct { fpvos_trick_flight flight; int combo_n, combo_points, move, landed, turns, save; int64_t combo_ms, at_ms; } before[FPVOS_TRICKS_BACK]; /* how it was ahead of each of the last tricks */
    int      n_before;
    int      save;         /* the best or a count has changed since the last fpvos_tricks_save() */
    uint32_t version;      /* counts what is new to draw */
    uint32_t samples;      /* the gyro's answers taken */
} fpvos_tricks;

void fpvos_tricks_init(fpvos_tricks *t);
void fpvos_tricks_mode(fpvos_tricks *t, int mode);
void fpvos_tricks_armed(fpvos_tricks *t, int armed, int64_t now_ms);
/* The link has been away for long, or is with another air unit (`other`): its flight is over, and what its flight controller said no longer holds */
void fpvos_tricks_gone(fpvos_tricks *t, int other, int64_t now_ms);
/* The flight controller's messages: MSP_RAW_IMU, MSP_STATUS and MSP_FC_VARIANT; others are left alone */
void fpvos_tricks_msp(fpvos_tricks *t, unsigned cmd, const uint8_t *d, size_t n, int64_t now_us);
void fpvos_tricks_land(fpvos_tricks *t, const fpvos_trick *k, int64_t now_ms);
void fpvos_tricks_view(fpvos_tricks *t, int64_t now_ms, fpvos_trick_view *v);
/* "key=value" lines, fpvOS's keys: the best flight and each trick's counts. save: the length, -1 if it does not fit */
int  fpvos_tricks_save(fpvos_tricks *t, char *out, size_t cap);
void fpvos_tricks_load(fpvos_tricks *t, const char *text);

static inline int fpvos_combo_mult(int n) { return n < 1 ? 1 : n > FPVOS_COMBO_MOST ? FPVOS_COMBO_MOST : n; }

#endif /* FPVOS_UI_TRICKS_H */
