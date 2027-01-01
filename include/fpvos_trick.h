/*
 * fpvos_trick.h — Freestyle trick detector, combo scorer, and lifetime library.
 *
 * Pure C11 logic driven by attitude and/or gyro telemetry, with no display or
 * platform dependencies so it can be unit-tested on the host.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_TRICK_H
#define FPVOS_TRICK_H

#include <stdint.h>

typedef enum {
    FPVOS_TRICK_FRONTFLIP = 0,
    FPVOS_TRICK_BACKFLIP,
    FPVOS_TRICK_LEFT_ROLL,
    FPVOS_TRICK_RIGHT_ROLL,
    FPVOS_TRICK_YAW_SPIN,
    FPVOS_TRICK_SPLIT_S,
    FPVOS_TRICK_POWERLOOP,
    FPVOS_TRICK_INVERTED_HANG,
    FPVOS_TRICK_COUNT
} fpvos_trick_kind;

/* One telemetry sample fed into fpvos_trick_update(). */
typedef struct {
    float    roll_deg;    /* attitude roll in degrees (-180..180) */
    float    pitch_deg;   /* attitude pitch in degrees (-180..180) */
    float    yaw_deg;     /* heading/yaw in degrees (0..360 or -180..180) */
    float    gx_dps;      /* body roll rate, deg/s (+ right, - left) */
    float    gy_dps;      /* body pitch rate, deg/s (+ forward/nose-down, - back/nose-up) */
    float    gz_dps;      /* body yaw rate, deg/s */
    int      have_att;    /* 1 if roll_deg/pitch_deg/yaw_deg are valid */
    int      have_gyro;   /* 1 if gx_dps/gy_dps/gz_dps are valid */
    int      armed;       /* 1 when armed (or synthetic demo active) */
    uint64_t t_us;        /* monotonic timestamp in microseconds */
} fpvos_trick_sample;

/* Read-only snapshot for HUD rendering. */
typedef struct {
    int   active;         /* 1 when Trick Score is enabled and should be displayed */
    int   score;          /* current session score */
    int   best_score;     /* best session score (persisted) */
    int   combo;          /* current combo multiplier (1..5) */
    char  callout[32];    /* most recent trick callout, e.g. "2X BACKFLIP" */
    int   callout_pts;    /* points awarded for callout (after combo multiplier) */
    float callout_alpha;  /* 0.0..1.0, fades out over 2.5 s */
} fpvos_trick_hud;

/* Summary for the Trick Library menu row. */
typedef struct {
    int      unlocked;
    int      total;
    int      best_score;
    uint32_t counts[FPVOS_TRICK_COUNT];
} fpvos_trick_library;

typedef struct {
    float    acc;
    float    dur_s;
    float    quiet_s;
    int      active;
} fpvos_trick_axis;

typedef struct {
    int      enabled;
    int      armed_prev;
    int      have_prev;
    uint64_t prev_us;
    float    prev_roll;
    float    prev_pitch;
    float    prev_yaw;
    float    est_roll;
    float    est_pitch;

    fpvos_trick_axis roll_ax;
    fpvos_trick_axis pitch_ax;
    fpvos_trick_axis yaw_ax;

    /* Split-S staging: 180 deg roll into 180 deg pitch dive within 1.5 s */
    int      split_s_armed;
    uint64_t split_s_us;

    /* Inverted hang tracking */
    float    inv_dur_s;
    int      inv_awarded;

    /* Scoring & combo */
    int      score;
    int      best_score;
    int      combo;
    uint64_t last_trick_us;
    char     callout[32];
    int      callout_pts;
    uint64_t callout_us;

    /* Lifetime stats & persistence */
    uint32_t counts[FPVOS_TRICK_COUNT];
    int      dirty;
    char     path[320];
} fpvos_trick;

void        fpvos_trick_init(fpvos_trick *t);
void        fpvos_trick_set_enabled(fpvos_trick *t, int enabled);
void        fpvos_trick_update(fpvos_trick *t, const fpvos_trick_sample *s);
void        fpvos_trick_snapshot(const fpvos_trick *t, uint64_t now_us, fpvos_trick_hud *out);
void        fpvos_trick_library_summary(const fpvos_trick *t, fpvos_trick_library *out);
void        fpvos_trick_reset_library(fpvos_trick *t);

/* Persistence in <data_dir>/trick_state.conf (0 on success, -1 on error). */
int         fpvos_trick_load(fpvos_trick *t, const char *path);
int         fpvos_trick_save(fpvos_trick *t, const char *path);

const char *fpvos_trick_name(fpvos_trick_kind kind);
const char *fpvos_trick_key(fpvos_trick_kind kind);

#endif /* FPVOS_TRICK_H */
