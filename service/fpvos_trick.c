/*
 * fpvos_trick.c — Freestyle trick detector, combo scorer, and persistence.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "fpvos_trick.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define COMBO_WINDOW_US    4000000u  /* 4.0 s to chain combos */
#define COMBO_MAX          5
#define CALLOUT_HOLD_US    1500000u  /* 1.5 s full brightness */
#define CALLOUT_TOTAL_US   2500000u  /* 2.5 s total fade-out */
#define SPLIT_S_WINDOW_US  1500000u  /* 1.5 s between half-roll and half-pitch */

#define RATE_START_DPS     65.0f     /* angular rate to start tracking a rotation */
#define RATE_STOP_DPS      45.0f     /* below this, rotation is settling */
#define SETTLE_S           0.12f     /* quiet time to finalize an axis rotation */
#define TURN_DEG           315.0f    /* minimum degrees for a 360-degree turn */
#define HALF_MIN_DEG       135.0f    /* minimum degrees for a 180-degree half-turn */
#define HALF_MAX_DEG       255.0f    /* maximum degrees for a 180-degree half-turn */
#define POWERLOOP_MIN_S    1.20f     /* sustained loop duration threshold */
#define INVERTED_DEG       125.0f    /* |roll| or |pitch| above this is inverted */
#define INVERTED_HANG_S    1.50f     /* seconds inverted for Inverted Hang */

static const struct {
    const char *name;
    const char *key;
    int         base_pts;
} TRICK_INFO[FPVOS_TRICK_COUNT] = {
    [FPVOS_TRICK_FRONTFLIP]     = { "FRONTFLIP",     "frontflip",     100 },
    [FPVOS_TRICK_BACKFLIP]      = { "BACKFLIP",      "backflip",      100 },
    [FPVOS_TRICK_LEFT_ROLL]     = { "LEFT ROLL",     "left_roll",     100 },
    [FPVOS_TRICK_RIGHT_ROLL]    = { "RIGHT ROLL",    "right_roll",    100 },
    [FPVOS_TRICK_YAW_SPIN]      = { "YAW SPIN 360",  "yaw_spin",      120 },
    [FPVOS_TRICK_SPLIT_S]       = { "SPLIT-S",       "split_s",       150 },
    [FPVOS_TRICK_POWERLOOP]     = { "POWERLOOP",     "powerloop",     200 },
    [FPVOS_TRICK_INVERTED_HANG] = { "INVERTED HANG", "inverted_hang", 120 },
};

const char *fpvos_trick_name(fpvos_trick_kind kind) {
    return (unsigned)kind < FPVOS_TRICK_COUNT ? TRICK_INFO[kind].name : "";
}

const char *fpvos_trick_key(fpvos_trick_kind kind) {
    return (unsigned)kind < FPVOS_TRICK_COUNT ? TRICK_INFO[kind].key : "";
}

static float wrap180(float deg) {
    while (deg > 180.0f) deg -= 360.0f;
    while (deg < -180.0f) deg += 360.0f;
    return deg;
}

static void reset_detectors(fpvos_trick *t) {
    memset(&t->roll_ax, 0, sizeof t->roll_ax);
    memset(&t->pitch_ax, 0, sizeof t->pitch_ax);
    memset(&t->yaw_ax, 0, sizeof t->yaw_ax);
    t->split_s_armed = 0;
    t->split_s_us = 0u;
    t->inv_dur_s = 0.0f;
    t->inv_awarded = 0;
    t->have_prev = 0;
    t->est_roll = 0.0f;
    t->est_pitch = 0.0f;
}

void fpvos_trick_init(fpvos_trick *t) {
    memset(t, 0, sizeof *t);
    t->combo = 1;
}

void fpvos_trick_set_enabled(fpvos_trick *t, int enabled) {
    if (!t) return;
    const int on = enabled != 0;
    if (on == t->enabled) return;
    t->enabled = on;
    if (!on) reset_detectors(t);
}

static void award_trick(fpvos_trick *t, fpvos_trick_kind kind, int turns, uint64_t now_us) {
    if ((unsigned)kind >= FPVOS_TRICK_COUNT) return;

    if (t->last_trick_us && now_us >= t->last_trick_us && now_us - t->last_trick_us <= COMBO_WINDOW_US) {
        if (t->combo < COMBO_MAX) t->combo++;
    } else {
        t->combo = 1;
    }
    t->last_trick_us = now_us;

    int base = TRICK_INFO[kind].base_pts;
    if (turns >= 3) {
        turns = 3;
        base = 450;
    } else if (turns == 2) {
        base = 250;
    } else {
        turns = 1;
    }

    const int pts = base * t->combo;
    t->score += pts;
    if (t->score > t->best_score) t->best_score = t->score;
    t->counts[kind]++;
    t->dirty = 1;

    if (turns > 1) {
        snprintf(t->callout, sizeof t->callout, "%dX %s", turns, TRICK_INFO[kind].name);
    } else {
        snprintf(t->callout, sizeof t->callout, "%s", TRICK_INFO[kind].name);
    }
    t->callout_pts = pts;
    t->callout_us = now_us;
}

/* Steps one axis accumulator. Returns 1 and writes accumulated degrees + duration when a maneuver finishes. */
static int step_axis(fpvos_trick_axis *ax, float rate_dps, float dt, float *out_acc, float *out_dur) {
    const float mag = fabsf(rate_dps);
    if (!ax->active) {
        if (mag >= RATE_START_DPS) {
            ax->active = 1;
            ax->acc = rate_dps * dt;
            ax->dur_s = dt;
            ax->quiet_s = 0.0f;
        }
        return 0;
    }

    /* Strong sign reversal finishes the previous rotation immediately. */
    if (mag >= RATE_START_DPS && ((ax->acc > 30.0f && rate_dps < 0.0f) || (ax->acc < -30.0f && rate_dps > 0.0f))) {
        *out_acc = ax->acc;
        *out_dur = ax->dur_s;
        ax->acc = rate_dps * dt;
        ax->dur_s = dt;
        ax->quiet_s = 0.0f;
        return 1;
    }

    ax->acc += rate_dps * dt;
    ax->dur_s += dt;
    if (mag < RATE_STOP_DPS) {
        ax->quiet_s += dt;
    } else {
        ax->quiet_s = 0.0f;
    }

    /* Finalize on settle, triple rotation cap, or excessive duration. */
    if (ax->quiet_s >= SETTLE_S || fabsf(ax->acc) >= 1080.0f || ax->dur_s >= 3.5f) {
        *out_acc = ax->acc;
        *out_dur = ax->dur_s;
        memset(ax, 0, sizeof *ax);
        return 1;
    }
    return 0;
}

static int turns_from_deg(float deg) {
    const float a = fabsf(deg);
    if (a < TURN_DEG) return 0;
    const int n = (int)((a + 45.0f) / 360.0f);
    return n < 1 ? 1 : n > 3 ? 3 : n;
}

void fpvos_trick_update(fpvos_trick *t, const fpvos_trick_sample *s) {
    if (!t || !s || !t->enabled) return;

    /* Expire combo multiplier after 4.0 s idle. */
    if (t->last_trick_us && s->t_us > t->last_trick_us && s->t_us - t->last_trick_us > COMBO_WINDOW_US) {
        t->combo = 1;
    }

    if (!s->armed) {
        if (t->armed_prev) {
            reset_detectors(t);
            if (t->dirty && t->path[0]) (void)fpvos_trick_save(t, t->path);
        }
        t->armed_prev = 0;
        return;
    }

    if (!t->armed_prev) {
        /* Fresh armed flight: reset session score and detectors. */
        t->armed_prev = 1;
        t->score = 0;
        t->combo = 1;
        t->last_trick_us = 0u;
        t->callout[0] = 0;
        t->callout_pts = 0;
        t->callout_us = 0u;
        reset_detectors(t);
    }

    if (!t->have_prev || s->t_us <= t->prev_us) {
        t->prev_us = s->t_us;
        t->prev_roll = s->roll_deg;
        t->prev_pitch = s->pitch_deg;
        t->prev_yaw = s->yaw_deg;
        if (s->have_att) {
            t->est_roll = s->roll_deg;
            t->est_pitch = s->pitch_deg;
        }
        t->have_prev = 1;
        return;
    }

    float dt = (float)(s->t_us - t->prev_us) * 1e-6f;
    t->prev_us = s->t_us;
    if (dt > 0.50f) {
        /* Telemetry gap: resync without false spikes. */
        t->prev_roll = s->roll_deg;
        t->prev_pitch = s->pitch_deg;
        t->prev_yaw = s->yaw_deg;
        if (s->have_att) {
            t->est_roll = s->roll_deg;
            t->est_pitch = s->pitch_deg;
        }
        return;
    }
    if (dt < 0.0005f) return;

    float gx = 0.0f, gy = 0.0f, gz = 0.0f;
    if (s->have_gyro) {
        gx = s->gx_dps;
        gy = s->gy_dps;
        gz = s->gz_dps;
    } else if (s->have_att) {
        gx = wrap180(s->roll_deg - t->prev_roll) / dt;
        gy = wrap180(s->pitch_deg - t->prev_pitch) / dt;
        gz = wrap180(s->yaw_deg - t->prev_yaw) / dt;
    }

    t->prev_roll = s->roll_deg;
    t->prev_pitch = s->pitch_deg;
    t->prev_yaw = s->yaw_deg;

    if (s->have_att) {
        t->est_roll = wrap180(s->roll_deg);
        t->est_pitch = wrap180(s->pitch_deg);
    } else {
        t->est_roll = wrap180(t->est_roll + gx * dt);
        t->est_pitch = wrap180(t->est_pitch + gy * dt);
    }

    /* Expire Split-S staging window if too much time passed. */
    if (t->split_s_armed && s->t_us > t->split_s_us && s->t_us - t->split_s_us > SPLIT_S_WINDOW_US) {
        t->split_s_armed = 0;
    }

    /* 1. Roll axis: Left/Right Roll (360+) or Split-S entry (180 roll). */
    float acc = 0.0f, dur = 0.0f;
    if (step_axis(&t->roll_ax, gx, dt, &acc, &dur)) {
        const int turns = turns_from_deg(acc);
        if (turns > 0) {
            t->split_s_armed = 0;
            award_trick(t, acc >= 0.0f ? FPVOS_TRICK_RIGHT_ROLL : FPVOS_TRICK_LEFT_ROLL, turns, s->t_us);
        } else if (fabsf(acc) >= HALF_MIN_DEG && fabsf(acc) <= HALF_MAX_DEG) {
            t->split_s_armed = 1;
            t->split_s_us = s->t_us;
        }
    }

    /* 2. Pitch axis: Split-S exit (180 pitch), Powerloop (sustained 360), or Front/Backflip. */
    if (step_axis(&t->pitch_ax, gy, dt, &acc, &dur)) {
        const int turns = turns_from_deg(acc);
        if (turns > 0) {
            t->split_s_armed = 0;
            if (turns == 1 && dur >= POWERLOOP_MIN_S) {
                award_trick(t, FPVOS_TRICK_POWERLOOP, 1, s->t_us);
            } else {
                award_trick(t, acc >= 0.0f ? FPVOS_TRICK_FRONTFLIP : FPVOS_TRICK_BACKFLIP, turns, s->t_us);
            }
        } else if (t->split_s_armed && fabsf(acc) >= HALF_MIN_DEG && fabsf(acc) <= HALF_MAX_DEG) {
            t->split_s_armed = 0;
            award_trick(t, FPVOS_TRICK_SPLIT_S, 1, s->t_us);
        }
    }

    /* 3. Yaw axis: Yaw Spin 360. */
    if (step_axis(&t->yaw_ax, gz, dt, &acc, &dur)) {
        const int turns = turns_from_deg(acc);
        if (turns > 0) {
            award_trick(t, FPVOS_TRICK_YAW_SPIN, 1, s->t_us);
        }
    }

    /* 4. Inverted Hang: sustained upside-down flight without active flip/roll rates. */
    const int inverted = fabsf(t->est_roll) > INVERTED_DEG || fabsf(t->est_pitch) > INVERTED_DEG;
    if (inverted) {
        if (fabsf(gx) < 120.0f && fabsf(gy) < 120.0f) {
            t->inv_dur_s += dt;
            if (t->inv_dur_s >= INVERTED_HANG_S && !t->inv_awarded) {
                t->inv_awarded = 1;
                t->split_s_armed = 0;
                award_trick(t, FPVOS_TRICK_INVERTED_HANG, 1, s->t_us);
            }
        }
    } else {
        t->inv_dur_s = 0.0f;
        t->inv_awarded = 0;
    }
}

void fpvos_trick_snapshot(const fpvos_trick *t, uint64_t now_us, fpvos_trick_hud *out) {
    memset(out, 0, sizeof *out);
    if (!t || !t->enabled) return;

    out->active = 1;
    out->score = t->score;
    out->best_score = t->best_score;
    if (t->last_trick_us && now_us >= t->last_trick_us && now_us - t->last_trick_us <= COMBO_WINDOW_US) {
        out->combo = t->combo;
    } else {
        out->combo = 1;
    }

    if (t->callout[0] && t->callout_us && now_us >= t->callout_us) {
        const uint64_t age = now_us - t->callout_us;
        if (age < CALLOUT_TOTAL_US) {
            snprintf(out->callout, sizeof out->callout, "%s", t->callout);
            out->callout_pts = t->callout_pts;
            if (age <= CALLOUT_HOLD_US) {
                out->callout_alpha = 1.0f;
            } else {
                const float frac = (float)(age - CALLOUT_HOLD_US) / (float)(CALLOUT_TOTAL_US - CALLOUT_HOLD_US);
                out->callout_alpha = frac >= 1.0f ? 0.0f : 1.0f - frac;
            }
        }
    }
}

void fpvos_trick_library_summary(const fpvos_trick *t, fpvos_trick_library *out) {
    memset(out, 0, sizeof *out);
    out->total = FPVOS_TRICK_COUNT;
    if (!t) return;
    out->best_score = t->best_score;
    for (int i = 0; i < FPVOS_TRICK_COUNT; i++) {
        out->counts[i] = t->counts[i];
        if (t->counts[i] > 0u) out->unlocked++;
    }
}

void fpvos_trick_reset_library(fpvos_trick *t) {
    if (!t) return;
    t->score = 0;
    t->best_score = 0;
    t->combo = 1;
    t->last_trick_us = 0u;
    t->callout[0] = 0;
    t->callout_pts = 0;
    t->callout_us = 0u;
    memset(t->counts, 0, sizeof t->counts);
    t->dirty = 1;
}

int fpvos_trick_load(fpvos_trick *t, const char *path) {
    if (!t || !path || !*path) return -1;
    snprintf(t->path, sizeof t->path, "%s", path);
    FILE *f = fopen(path, "r");
    if (!f) return -1;
    char line[128];
    while (fgets(line, sizeof line, f)) {
        char *eq = strchr(line, '=');
        if (!eq) continue;
        *eq = 0;
        const char *val = eq + 1;
        char *end = NULL;
        const long v = strtol(val, &end, 10);
        if (end == val || v < 0) continue;
        if (!strcmp(line, "best_score")) {
            t->best_score = (int)v;
        } else {
            for (int i = 0; i < FPVOS_TRICK_COUNT; i++) {
                if (!strcmp(line, TRICK_INFO[i].key)) {
                    t->counts[i] = (uint32_t)v;
                    break;
                }
            }
        }
    }
    fclose(f);
    t->dirty = 0;
    return 0;
}

int fpvos_trick_save(fpvos_trick *t, const char *path) {
    if (!t || !path || !*path) return -1;
    snprintf(t->path, sizeof t->path, "%s", path);
    char tmp[336];
    snprintf(tmp, sizeof tmp, "%s.new", path);
    FILE *f = fopen(tmp, "w");
    if (!f) return -1;
    int ok = fprintf(f, "best_score=%d\n", t->best_score) > 0;
    for (int i = 0; ok && i < FPVOS_TRICK_COUNT; i++) {
        ok = fprintf(f, "%s=%u\n", TRICK_INFO[i].key, (unsigned)t->counts[i]) > 0;
    }
    if (fclose(f) != 0 || !ok) {
        (void)remove(tmp);
        return -1;
    }
    if (rename(tmp, path) != 0) {
        /* Windows rename() fails if destination exists; remove and retry. */
        (void)remove(path);
        if (rename(tmp, path) != 0) {
            (void)remove(tmp);
            return -1;
        }
    }
    t->dirty = 0;
    return 0;
}
