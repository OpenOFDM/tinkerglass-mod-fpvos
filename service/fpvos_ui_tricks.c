/*
 * fpvos_ui_tricks.c — see fpvos_ui_tricks.h.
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
#include "fpvos_ui_tricks.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PI  3.14159265358979323846
#define DEG (180.0 / PI)

enum { PITCH, YAW, ROLL };

/* A run starts when one axis turns one way faster than START (counted from where it passed PRE_DPS) and goes on while it keeps above HOLD_DPS,
 * through pauses up to PAUSE_US */
#define PRE_DPS    40.0
#define HOLD_DPS   40.0
#define MAX_RUN_US 8000000
#define HOLE_US    320000   /* a longer hole in the samples ends every run. (The original's 200 ms are three of twenty a second lost in a row) */
#define PAUSE_US   120000
static const double START[3] = { 120.0, 150.0, 150.0 };
/* A turn short by up to this still counts */
#define SHORT_DEG  50.0
/* A run is read SETTLE_US after its end, once nothing that turned with it still turns; half a roll waits SPLIT_US more, for half a loop */
#define SETTLE_US  250000
#define SPLIT_US   500000
#define FORCE_US   4000000
#define SPIN_MEAN  150.0
#define SPIN_PEAK  250.0
#define LOOP_MOST  320.0
#define LOOP_SECS  1.2
#define BARREL_MOST  450.0
#define BARREL_SECS  0.7
#define BARREL_PITCH 120.0
#define SIDE_DOWN  0.7
#define SIDE_LEAST 300.0
#define ORBIT_DPS  20.0
#define ORBIT_MOST 240.0
#define ORBIT_PAUSE_US 400000
#define ORBIT_TILT 20.0
#define ORBIT_TILT_MOST 110.0
#define ORBIT_SECS 1.5
/* Down comes from the accelerometer while the aircraft hangs still at 1 g, from the gyro the rest of the time */
#define STILL_DPS  20.0
#define ONE_G      0.06
#define DOWN_TAU   0.3
#define SMOOTH_TAU 0.03
#define QUIET_G    0.05 /* at rest on the ground: the motors' buzz is gone */
#define VIB_TAU    0.2

static double least(double a, double b) { return a < b ? a : b; }
static double most(double a, double b) { return a > b ? a : b; }
static double length(const double v[3]) { return sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }
static int turns_of(double deg) { return (int)((deg + SHORT_DEG) / 360.0); }
static int half_of(double deg) { return deg >= 140.0 && deg < 360.0 - SHORT_DEG; }
static int64_t overlap(const fpvos_trick_run *a, const fpvos_trick_run *b) {
    return (a->t1 < b->t1 ? a->t1 : b->t1) - (a->t0 > b->t0 ? a->t0 : b->t0);
}
static double secs_of(const fpvos_trick_run *r) { return (double)(r->t1 - r->t0) * 1e-6; }
static double rate_of(const fpvos_trick_run *r) { const double s = secs_of(r); return s > 0 ? r->deg / s : 0; }
static int half_roll(const fpvos_trick_run *r) { return r->axis == ROLL && half_of(r->deg); }
static int half_loop(const fpvos_trick_run *r) { return r->axis == PITCH && half_of(r->deg); }
/* j may be the half loop after half roll m, or the half roll after half loop m */
static int follows(const fpvos_trick_run *m, const fpvos_trick_run *j) {
    if ((half_roll(m) && j->axis == PITCH) || (half_loop(m) && j->axis == ROLL)) return j->t0 >= m->t0 && j->t0 <= m->t1 + SPLIT_US;
    return 0;
}
static void rotate(double v[3], const double k[3], double ang) {
    const double c = cos(ang), s = sin(ang), kv = k[0] * v[0] + k[1] * v[1] + k[2] * v[2];
    const double x[3] = { k[1] * v[2] - k[2] * v[1], k[2] * v[0] - k[0] * v[2], k[0] * v[1] - k[1] * v[0] };
    for (int i = 0; i < 3; i++) v[i] = v[i] * c + x[i] * s + k[i] * kv * (1 - c);
}
static void normalise(double v[3]) {
    const double n = length(v);
    if (n < 1e-9) { v[0] = 0, v[1] = 1, v[2] = 0; return; }
    for (int i = 0; i < 3; i++) v[i] /= n;
}

/* ---- points and names ---- */

int fpvos_trick_points(int kind, int turns) {
    static const int base[] = { 100, 100, 60, 150, 200, 150, 300, 120, 150, 150, 50, 150 };
    const int n = turns < 1 ? 1 : turns;
    /* a double is worth three singles, a triple six, a quad ten */
    return (int)lround(base[kind] * n * (1.0 + 0.5 * (n - 1)) / 10.0) * 10;
}

void fpvos_trick_name(int kind, int turns, int dir, char *out, size_t cap) {
    static const char *const what[] = { "FRONT FLIP", "ROLL", "YAW SPIN", "INVERTED YAW SPIN", "FRONT LOOP", "BARREL ROLL", "TRIPPY SPIN", "SPLIT-S",
                                        "HALF MATTY", "IMMELMANN", "ORBIT", "SIDEWAYS FLIP" };
    static const char *const times[] = { "", "", "DOUBLE ", "TRIPLE ", "QUAD " };
    const char *name = kind == FPVOS_TRICK_FLIP && dir > 0 ? "BACKFLIP" : kind == FPVOS_TRICK_POWER_LOOP && dir > 0 ? "POWER LOOP" : what[kind];
    if (turns <= 4) snprintf(out, cap, "%s%s", times[turns < 0 ? 0 : turns], name);
    else snprintf(out, cap, "%dx %s", turns, name);
}

/* ---- the detector ---- */

void fpvos_trick_reset(fpvos_trick_detector *d, int down) {
    memset(d->track, 0, sizeof d->track);
    memset(&d->orbit, 0, sizeof d->orbit);
    d->n_pending = d->have_last = 0;
    d->rest_us = 0;
    if (down) d->down_known = 0, d->down[0] = 0, d->down[1] = 1, d->down[2] = 0;
}

int fpvos_trick_take(fpvos_trick_detector *d, fpvos_trick *out) {
    if (!d->n_out) return 0;
    *out = d->out[0];
    memmove(d->out, d->out + 1, (size_t)--d->n_out * sizeof d->out[0]);
    return 1;
}

static void emit(fpvos_trick_detector *d, int kind, int turns, int dir, int64_t t0, int64_t t1, double peak, double deg) {
    if (d->n_out == (int)(sizeof d->out / sizeof d->out[0])) return;
    fpvos_trick k = { .kind = kind, .turns = turns, .dir = dir, .points = fpvos_trick_points(kind, turns), .deg = (float)deg,
                      .secs = (float)((double)(t1 - t0) * 1e-6), .peak = (float)peak, .end_us = t1 };
    fpvos_trick_name(kind, turns, dir, k.name, sizeof k.name);
    int at = d->n_out++;
    for (; at > 0 && d->out[at - 1].end_us > t1; at--) d->out[at] = d->out[at - 1]; /* in the order they ended */
    d->out[at] = k;
}

static void end_track(fpvos_trick_detector *d, int a) {
    if (!d->track[a].active) return;
    d->track[a].active = 0;
    fpvos_trick_run r = d->track[a].r;
    const double ts = d->track[a].tsum;
    r.deg = most(0.0, d->track[a].deg);
    for (int i = 0; i < 3; i++) r.other[i] = d->track[a].cum1[i] - d->track[a].cum0[i];
    r.mean_down_y = ts > 0 ? d->track[a].dsum / ts : r.down_y0;
    r.mean_side = ts > 0 ? d->track[a].xsum / ts : 0;
    r.vert = d->track[a].wsum > 0 ? d->track[a].vsum / d->track[a].wsum : 0;
    if (d->n_pending == FPVOS_TRICK_RUNS) memmove(d->pending, d->pending + 1, (size_t)--d->n_pending * sizeof d->pending[0]);
    d->pending[d->n_pending++] = r;
}

static void step_track(fpvos_trick_detector *d, int a, double v, double dt, int64_t t, const double before[3]) {
    const int s = v > 0 ? 1 : -1;
    const double mag = fabs(v);
#define K d->track[a]
    if (mag > PRE_DPS) { /* the lead-in */
        if (K.pre_sign != s) {
            K.pre_sign = s, K.pre = 0, K.pre_t0 = t;
            memcpy(K.pre_cum, before, sizeof K.pre_cum);
        }
        K.pre += mag * dt;
    } else K.pre_sign = 0, K.pre = 0;
    if (!K.active) {
        if (mag > START[a] && K.pre_sign == s) {
            memset(&K.r, 0, sizeof K.r);
            K.active = 1;
            K.r.axis = a, K.r.sign = s, K.r.t0 = K.pre_t0, K.r.t1 = t, K.r.peak = mag;
            K.r.known = d->down_known, K.r.down_y0 = K.r.min_down_y = d->down[1];
            K.deg = K.pre;
            memcpy(K.cum0, K.pre_cum, sizeof K.cum0);
            memcpy(K.cum1, d->cum, sizeof K.cum1);
            K.wsum = K.vsum = K.dsum = K.tsum = K.xsum = 0;
        }
        return;
    }
    K.deg += v * dt * K.r.sign;
    K.tsum += dt, K.dsum += d->down[1] * dt, K.xsum += fabs(d->down[0]) * dt;
    K.wsum += mag * dt, K.vsum += fabs(d->down[a]) * mag * dt;
    K.r.min_down_y = least(K.r.min_down_y, d->down[1]);
    if (s == K.r.sign && mag > HOLD_DPS) {
        K.r.t1 = t;
        K.r.peak = most(K.r.peak, mag);
        memcpy(K.cum1, d->cum, sizeof K.cum1);
    }
    if ((s != K.r.sign && mag > HOLD_DPS) || t - K.r.t1 > PAUSE_US) end_track(d, a);
    else if (t - K.r.t0 > MAX_RUN_US) {
        end_track(d, a);
        K.pre = 0, K.pre_t0 = t; /* still turning: counted from here again */
        memcpy(K.pre_cum, d->cum, sizeof K.pre_cum);
    }
#undef K
}

static void end_orbit(fpvos_trick_detector *d) {
    const int active = d->orbit.active, sign = d->orbit.sign;
    const double deg = d->orbit.deg, peak = d->orbit.peak, ts = d->orbit.tsum, tilt = ts > 0 ? d->orbit.tilt_sum / ts : 0;
    const int64_t t0 = d->orbit.t0, t1 = d->orbit.t1;
    memset(&d->orbit, 0, sizeof d->orbit);
    const double secs = (double)(t1 - t0) * 1e-6;
    const int n = turns_of(deg);
    if (!active || ts <= 0 || n < 1 || secs < ORBIT_SECS || deg / secs > ORBIT_MOST || tilt < ORBIT_TILT || tilt > ORBIT_TILT_MOST) return;
    emit(d, FPVOS_TRICK_ORBIT, n, sign, t0, t1, peak, deg);
}

/* The turn about the vertical: slower than a run starts at, so followed apart */
static void step_orbit(fpvos_trick_detector *d, const double w[3], double dt, int64_t t) {
    const double v = w[0] * d->down[0] + w[1] * d->down[1] + w[2] * d->down[2], mag = fabs(v);
    const int s = v > 0 ? 1 : -1;
    if (d->orbit.active && mag > ORBIT_DPS && s != d->orbit.sign) end_orbit(d);
    if (!d->orbit.active) {
        if (mag <= ORBIT_DPS) return;
        memset(&d->orbit, 0, sizeof d->orbit);
        d->orbit.active = 1, d->orbit.sign = s, d->orbit.t0 = d->orbit.t1 = t;
    }
    if (mag > ORBIT_DPS) {
        d->orbit.deg += mag * dt;
        d->orbit.t1 = t;
        d->orbit.peak = most(d->orbit.peak, mag);
        d->orbit.tilt_sum += acos(most(-1.0, least(1.0, d->down[1]))) * DEG * dt;
        d->orbit.tsum += dt;
    } else if (t - d->orbit.t1 > ORBIT_PAUSE_US) end_orbit(d);
}

static int by_end(const void *a, const void *b) {
    const fpvos_trick_run *x = a, *y = b;
    return x->t1 < y->t1 ? -1 : x->t1 > y->t1;
}

static void classify(fpvos_trick_detector *d, fpvos_trick_run *g, int n) {
    uint8_t used[FPVOS_TRICK_RUNS] = { 0 };
    qsort(g, (size_t)n, sizeof *g, by_end);
    int y = -1;
    for (int j = 0; j < n; j++)
        if (g[j].axis == YAW && turns_of(g[j].deg) >= 1 && rate_of(&g[j]) >= SPIN_MEAN && (y < 0 || g[j].deg > g[y].deg)) y = j;
    if (y >= 0) { /* a trippy spin: a whole flip or roll in it */
        int with = 0;
        for (int j = 0; j < n; j++) {
            const double shorter = least((double)(g[j].t1 - g[j].t0), (double)(g[y].t1 - g[y].t0));
            with |= g[j].axis != YAW && turns_of(g[j].deg) >= 1 && (double)overlap(&g[j], &g[y]) >= 0.4 * shorter;
        }
        if (with) {
            int64_t t0 = g[y].t0, t1 = g[y].t1;
            for (int j = 0; j < n; j++)
                if (j == y || (g[j].axis != YAW && overlap(&g[j], &g[y]) > 0)) {
                    used[j] = 1;
                    if (g[j].t0 < t0) t0 = g[j].t0;
                    if (g[j].t1 > t1) t1 = g[j].t1;
                }
            emit(d, FPVOS_TRICK_TRIPPY_SPIN, turns_of(g[y].deg), g[y].sign, t0, t1, g[y].peak, g[y].deg);
        }
    }
    for (int j = 0; j < n; j++) { /* a barrel roll, and the pitching inside it */
        const fpvos_trick_run *r = &g[j];
        if (used[j] || r->axis != ROLL || turns_of(r->deg) != 1 || rate_of(r) >= BARREL_MOST || secs_of(r) < BARREL_SECS || r->other[PITCH] < BARREL_PITCH) continue;
        used[j] = 1;
        for (int p = 0; p < n; p++)
            if (!used[p] && g[p].axis == PITCH && (double)overlap(&g[p], r) >= 0.5 * (double)(g[p].t1 - g[p].t0)) used[p] = 1;
        emit(d, FPVOS_TRICK_BARREL_ROLL, 1, r->sign, r->t0, r->t1, r->peak, r->deg);
    }
    for (int p = 0; p < n; p++) { /* an Immelmann: over the top from upright, then half a roll back */
        const fpvos_trick_run *q = &g[p];
        if (used[p] || !half_loop(q) || q->sign < 0 || (q->known && q->down_y0 < 0.3)) continue;
        for (int j = 0; j < n; j++) {
            const fpvos_trick_run *r = &g[j];
            if (used[j] || !half_roll(r) || (r->known && r->down_y0 > -0.3)) continue;
            if (r->t0 < q->t0 + (q->t1 - q->t0) * 4 / 10 || r->t0 > q->t1 + SPLIT_US) continue;
            used[j] = used[p] = 1;
            emit(d, FPVOS_TRICK_IMMELMANN, 1, q->sign, q->t0, r->t1, most(r->peak, q->peak), r->deg + q->deg);
            break;
        }
    }
    for (int j = 0; j < n; j++) { /* a split-S, or pushed through instead a half Matty */
        const fpvos_trick_run *r = &g[j];
        if (used[j] || !half_roll(r) || (r->known && r->down_y0 < 0.3)) continue;
        for (int p = 0; p < n; p++) {
            const fpvos_trick_run *q = &g[p];
            if (used[p] || q->axis != PITCH || q->deg < 120.0 || turns_of(q->deg) >= 1) continue;
            if (q->t0 < r->t0 + (r->t1 - r->t0) * 4 / 10 || q->t0 > r->t1 + SPLIT_US) continue;
            used[j] = used[p] = 1;
            emit(d, q->sign > 0 ? FPVOS_TRICK_SPLIT_S : FPVOS_TRICK_HALF_MATTY, 1, r->sign, r->t0, q->t1, most(r->peak, q->peak), r->deg + q->deg);
            break;
        }
    }
    for (int j = 0; j < n; j++) { /* the rest: whole turns about one axis */
        const fpvos_trick_run *r = &g[j];
        const int k = turns_of(r->deg);
        if (used[j] || k < 1) continue;
        if (r->axis == YAW) {
            if (rate_of(r) < SPIN_MEAN || r->peak < SPIN_PEAK) continue; /* slow all the way round: an orbit, not a spin */
            emit(d, r->known && r->mean_down_y < -0.4 ? FPVOS_TRICK_INV_YAW_SPIN : FPVOS_TRICK_YAW_SPIN, k, r->sign, r->t0, r->t1, r->peak, r->deg);
        } else if (r->axis == ROLL) {
            emit(d, FPVOS_TRICK_ROLL, k, r->sign, r->t0, r->t1, r->peak, r->deg);
        } else if (r->known && r->mean_side > SIDE_DOWN && rate_of(r) >= SIDE_LEAST) {
            emit(d, FPVOS_TRICK_SIDE_FLIP, k, r->sign, r->t0, r->t1, r->peak, r->deg);
        } else if (!(r->known && (r->vert > 0.6 || r->min_down_y > 0.0))) { /* pitching round while banked steeply never goes over the top */
            emit(d, secs_of(r) >= LOOP_SECS && rate_of(r) < LOOP_MOST ? FPVOS_TRICK_POWER_LOOP : FPVOS_TRICK_FLIP, k, r->sign, r->t0, r->t1, r->peak, r->deg);
        }
    }
}

static void resolve(fpvos_trick_detector *d, int64_t now) {
    while (d->n_pending) {
        /* the run that ended first, and all that turned with it */
        const int n = d->n_pending;
        const fpvos_trick_run *p = d->pending;
        uint8_t in[FPVOS_TRICK_RUNS] = { 0 };
        int first = 0;
        for (int i = 1; i < n; i++) if (p[i].t1 < p[first].t1) first = i;
        in[first] = 1;
        for (int grew = 1; grew;) {
            grew = 0;
            for (int j = 0; j < n; j++)
                for (int m = 0; !in[j] && m < n; m++)
                    if (in[m] && (overlap(&p[j], &p[m]) > 0 || follows(&p[m], &p[j]) || follows(&p[j], &p[m]))) in[j] = 1, grew = 1;
        }
        int64_t reach = 0, settled = 0;
        for (int j = 0; j < n; j++) {
            if (!in[j]) continue;
            const int64_t end = p[j].t1 + (half_roll(&p[j]) || half_loop(&p[j]) ? SPLIT_US : 0);
            if (end > reach) reach = end;
            if (end + SETTLE_US > settled) settled = end + SETTLE_US;
        }
        int wait = now < settled;
        for (int a = 0; a < 3; a++) wait |= d->track[a].active && d->track[a].r.t0 < reach;
        if (wait && now - p[first].t1 < FORCE_US) return;
        fpvos_trick_run group[FPVOS_TRICK_RUNS];
        int k = 0, rest = 0;
        for (int j = 0; j < n; j++) {
            if (in[j]) group[k++] = d->pending[j];
            else d->pending[rest++] = d->pending[j];
        }
        d->n_pending = rest;
        classify(d, group, k);
    }
}

void fpvos_trick_sample(fpvos_trick_detector *d, int64_t t, const double w_rad[3], const double a[3]) {
    const double w[3] = { w_rad[0] * DEG, w_rad[1] * DEG, w_rad[2] * DEG };
    if (d->have_last && t <= d->last_t) return;
    if (d->have_last && t - d->last_t > HOLE_US) { /* whatever was turning is lost; down is kept */
        for (int i = 0; i < 3; i++) end_track(d, i);
        end_orbit(d);
        for (int i = 0; i < 3; i++) d->track[i].pre = 0, d->track[i].pre_sign = 0;
        d->have_last = 0;
    }
    if (!d->have_last) {
        for (int i = 0; i < 3; i++) d->last_w[i] = d->w_lp[i] = w[i], d->a_lp[i] = a[i];
        d->vib = 1.0, d->last_t = t, d->have_last = 1;
        return;
    }
    const int64_t dt_us = t - d->last_t;
    const double dt = (double)dt_us * 1e-6;
    double m[3], before[3];
    for (int i = 0; i < 3; i++) m[i] = 0.5 * (d->last_w[i] + w[i]);
    const double turn = length(m); /* down is fixed in the world: seen from the aircraft it turns the other way */
    if (turn * dt / DEG > 1e-9) {
        const double k[3] = { m[0] / turn, m[1] / turn, m[2] / turn };
        rotate(d->down, k, -turn * dt / DEG);
        normalise(d->down);
    }
    const double ks = least(1.0, dt / SMOOTH_TAU);
    double dev = 0;
    for (int i = 0; i < 3; i++) {
        d->a_lp[i] += ks * (a[i] - d->a_lp[i]);
        d->w_lp[i] += ks * (w[i] - d->w_lp[i]);
        dev += (a[i] - d->a_lp[i]) * (a[i] - d->a_lp[i]);
    }
    d->vib += least(1.0, dt / VIB_TAU) * (sqrt(dev) - d->vib);
    const double an = length(d->a_lp);
    if (length(d->w_lp) < STILL_DPS && fabs(an - 1.0) < ONE_G) {
        const double kd = d->down_known ? least(1.0, dt / DOWN_TAU) : 1.0;
        for (int i = 0; i < 3; i++) d->down[i] += kd * (-d->a_lp[i] / an - d->down[i]);
        d->down_known = 1;
        normalise(d->down);
        d->rest_us = d->vib < QUIET_G ? d->rest_us + dt_us : 0;
    } else d->rest_us = 0;
    for (int i = 0; i < 3; i++) before[i] = d->cum[i], d->cum[i] += m[i] * dt;
    for (int i = 0; i < 3; i++) step_track(d, i, m[i], dt, t, before);
    if (d->down_known) step_orbit(d, m, dt, t);
    memcpy(d->last_w, w, sizeof d->last_w);
    d->last_t = t;
    resolve(d, t);
}

/* ---- the flight controller's answers ---- */

#define GYRO_PER_DPS 16.4 /* Betaflight sends the gyro's own counts; INAV degrees a second */
#define RESYNC_US 150000  /* further off the clock than this: a hole */
#define SPARSE_US 32000

void fpvos_trick_feed_init(fpvos_trick_feed *f) {
    memset(f, 0, sizeof *f);
    f->period = 20000, f->acc_1g = 512, f->gyro_per_dps = GYRO_PER_DPS;
}

void fpvos_trick_convert(fpvos_trick_feed *f, int64_t rx_us, const int16_t acc[3], const int16_t gyro[3], int64_t *t_us, double w[3], double a[3]) {
    const int64_t gap = rx_us - f->last_rx;
    if (!f->have || gap > RESYNC_US || gap < 0) f->t = f->have && gap >= 0 && f->t >= rx_us ? f->t + 1 : rx_us, f->have = 1;
    else {
        f->n++;
        f->period += ((double)gap - f->period) / (f->n < 16 ? f->n : 32);
        if (f->period < 5000) f->period = 5000;
        const double pred = (double)f->t + f->period, err = (double)rx_us - pred;
        /* Fifty a second come two at a time: their mean rate, and slowly after their arrival, as the original has it. Twenty a second lie further
         * apart than their arrival is uncertain, and some stay away (13 of 20 came in a flight with a Lite+): on an even clock a gap
         * comes out too short and the next one too long, and 6 in 10 tricks were read wrong. So they are taken as they come */
        if (f->n < 8 || f->period > SPARSE_US || (double)gap > 2.2 * f->period) f->t = rx_us > f->t ? rx_us : f->t + 1;
        else {
            const int64_t even = (int64_t)(pred + 0.05 * err);
            f->t = even > f->t ? even : f->t + 1; /* never back: the detector leaves such a one out */
        }
    }
    f->last_rx = rx_us;
    *t_us = f->t;
    if (abs(gyro[0]) < 10 * f->gyro_per_dps && abs(gyro[1]) < 10 * f->gyro_per_dps && abs(gyro[2]) < 10 * f->gyro_per_dps) {
        const double m = sqrt((double)acc[0] * acc[0] + (double)acc[1] * acc[1] + (double)acc[2] * acc[2]);
        for (int g = 256; g <= 4096; g *= 2) if (fabs(m / g - 1.0) < 0.15) f->acc_1g = g;
    }
    const double r = PI / 180.0 / f->gyro_per_dps; /* x forward, y left, z up there */
    w[0] = -gyro[1] * r, w[1] = -gyro[2] * r, w[2] = gyro[0] * r;
    a[0] = -(double)acc[1] / f->acc_1g, a[1] = -(double)acc[2] / f->acc_1g, a[2] = (double)acc[0] / f->acc_1g;
}

/* ---- the library ---- */

const fpvos_move fpvos_moves[FPVOS_MOVES] = {
    { "backflip", FPVOS_TRICK_FLIP, 1, 1, 0,
      "From a hover, punch up a little, then pull the right stick fully back: a quick turn over the top, nose up. Catch it level with throttle.",
      "a quick turn about pitch, nose up, faster than 120 deg/s",
      { { 500, 0, 0, 0, 1.6f }, { 490, 800, 0, 0, 0.25f }, { 700, 0, 0, 0, 1.3f } } },
    { "frontflip", FPVOS_TRICK_FLIP, -1, 1, 0,
      "The same the other way: right stick fully forward, nose down. Flip fast and catch it hard to lose less height.",
      "a quick turn about pitch, nose down",
      { { 500, 0, 0, 0, 1.6f }, { 560, -700, 0, 0, 0.25f }, { 700, 0, 0, 0, 1.3f } } },
    { "roll", FPVOS_TRICK_ROLL, 1, 1, 0,
      "Right stick fully to one side: a full turn about the roll axis. A little throttle before it keeps the height.",
      "a quick turn about roll, either way",
      { { 500, 0, 0, 0, 1.5f }, { 440, 0, 0, 900, 0.3f }, { 700, 0, 0, 0, 1.2f } } },
    { "yawspin", FPVOS_TRICK_YAW_SPIN, 1, 1, 0,
      "Left stick fully to one side while hovering: the quad spins flat about its yaw axis.",
      "a turn about yaw, 150 deg/s or faster, upright",
      { { 400, 0, 0, 0, 1.0f }, { 640, 0, 600, 0, 1.0f }, { 600, 0, 0, 0, 1.0f } } },
    { "invyawspin", FPVOS_TRICK_INV_YAW_SPIN, 1, 1, 0,
      "Half a roll to upside down, spin on yaw while inverted with low throttle, then half a roll back.",
      "a yaw spin while down points up",
      { { 400, 0, 0, 0, 1.5f }, { 400, 0, 0, 500, 0.2f }, { 200, 0, 0, 0, 0.2f }, { 760, 0, 500, 0, 0.2f }, { 200, 0, 0, 0, 0.2f }, { 400, 0, 0, 500, 0.4f },
        { 600, 0, 0, 0, 1.4f } } },
    { "powerloop", FPVOS_TRICK_POWER_LOOP, 1, 1, 9,
      "Flying forward, pull the right stick back slowly and hold throttle up: one big loop over the top, through a gap or around a tree.",
      "a slow turn about pitch (1.2 s or longer), over the top",
      { { 500, 0, 0, 0, 1.0f }, { 1840, 200, 0, 0, 2.0f }, { 600, 0, 0, 0, 1.0f } } },
    { "barrelroll", FPVOS_TRICK_BARREL_ROLL, 1, 0, 8,
      "A slow roll with the nose pulled up through it: roll and pitch together, the quad corkscrewing along its path.",
      "one slow roll with the nose pulled 120 degrees or more",
      { { 400, 0, 0, 0, 1.0f }, { 1240, 180, 0, 300, 1.2f }, { 600, 0, 0, 0, 1.0f } } },
    { "trippyspin", FPVOS_TRICK_TRIPPY_SPIN, 1, 1, 0,
      "A fast yaw spin with a whole roll turning through it: the horizon tumbles. The hardest to read, the highest score.",
      "a yaw spin with a whole flip or roll turning in it",
      { { 400, 0, 0, 0, 1.4f }, { 600, 0, 650, 650, 0.7f }, { 600, 0, 0, 0, 1.3f } } },
    { "splits", FPVOS_TRICK_SPLIT_S, 1, 0, 8,
      "Half a roll to inverted, then pull back: half a loop down, leaving the way you came, lower.",
      "half a roll from upright, then half a loop pulling the nose through",
      { { 500, 0, 0, 0, 1.0f }, { 400, 0, 0, -500, 0.6f }, { 760, 250, 0, 0, 1.5f }, { 700, 0, 0, 0, 1.0f } } },
    { "halfmatty", FPVOS_TRICK_HALF_MATTY, 1, 0, 8,
      "Half a roll to inverted, then push the right stick forward: the nose swings down and under, and you come out upright, flying backwards, facing "
      "where you came from.",
      "half a roll from upright, then half a loop with the nose pushed forward",
      { { 500, 0, 0, 0, 1.0f }, { 400, 0, 0, 500, 0.6f }, { 760, -250, 0, 0, 1.0f }, { 700, 0, 0, 0, 1.0f } } },
    { "immelmann", FPVOS_TRICK_IMMELMANN, 1, 0, 8,
      "The split-S the other way up: pull back and climb through half a loop until you are flat and inverted, then half a roll upright. You leave higher "
      "than you came, facing back.",
      "half a loop up from upright, then half a roll back upright",
      { { 500, 0, 0, 0, 1.0f }, { 760, 250, 0, 0, 1.6f }, { 150, 0, 0, 0, 0.5f }, { 400, 0, 0, 500, 0.8f }, { 700, 0, 0, 0, 1.0f } } },
    { "orbit", FPVOS_TRICK_ORBIT, 1, 1, 6,
      "Bank into a steady turn and keep the camera on something in the middle: a full circle at the same height and speed, roll and yaw together.",
      "a full turn about the vertical, banked over, slower than a spin",
      { { 400, 0, 0, 0, 1.0f }, { 300, 0, 0, 200, 1.0f }, { 3100, 94.6f, 73.9f, 0, 1.6f }, { 300, 0, 0, -200, 1.0f }, { 500, 0, 0, 0, 1.0f } } },
    { "sideflip", FPVOS_TRICK_SIDE_FLIP, 1, 1, 0,
      "Roll a quarter onto your side, then flip: the flip turns flat through the air, like a spin on its edge. Roll the quarter back to finish.",
      "a quick turn about pitch with the quad on its side",
      { { 500, 0, 0, 0, 1.5f }, { 340, 0, 0, 300, 0.8f }, { 490, 800, 0, 0, 0.3f }, { 340, 0, 0, -300, 0.8f }, { 600, 0, 0, 0, 1.2f } } },
};

int fpvos_move_index(int kind, int dir) {
    for (int i = 0; i < FPVOS_MOVES; i++)
        if (fpvos_moves[i].kind == kind && (kind != FPVOS_TRICK_FLIP || (dir > 0) == (fpvos_moves[i].dir > 0))) return i;
    return -1;
}

int fpvos_move_level(int i) {
    switch (fpvos_moves[i].kind) {
    case FPVOS_TRICK_TRIPPY_SPIN: return 2;
    case FPVOS_TRICK_INV_YAW_SPIN: case FPVOS_TRICK_POWER_LOOP: case FPVOS_TRICK_HALF_MATTY: case FPVOS_TRICK_IMMELMANN: case FPVOS_TRICK_SIDE_FLIP: return 1;
    default: return 0;
    }
}

static const int GOALS[] = { 1, 5, 10, 25, 50, 100, 250 };
int fpvos_move_goal(int landed) {
    for (int i = 0; i < 7; i++) if (landed < GOALS[i]) return GOALS[i];
    return (landed / 250 + 1) * 250;
}
int fpvos_move_goal_before(int landed) {
    if (landed >= 250) return landed / 250 * 250;
    int at = 0;
    for (int i = 0; i < 7 && landed >= GOALS[i]; i++) at = GOALS[i];
    return at;
}

int fpvos_move_fly(int i, int hz, fpvos_move_pose *out, int cap) {
    const fpvos_move *m = &fpvos_moves[i];
    const double dt = 1.0 / hz;
    fpvos_move_pose q;
    double vy = 0;
    int made = 0;
    memset(&q, 0, sizeof q);
    q.R[0] = q.R[4] = q.R[8] = 1;
    for (int g = 0; g < FPVOS_MOVE_SEGS && m->seg[g].ms; g++) {
        const fpvos_move_seg *s = &m->seg[g];
        const int n = (int)lround(s->ms * 1e-3 * hz);
        int ramp = (int)lround(0.04 * hz); /* each rate in and out over 40 ms */
        if (ramp > n / 2) ramp = n / 2;
        if (ramp < 1) ramp = 1;
        for (int k = 0; k < n; k++) {
            double f = k < ramp ? (k + 0.5) / ramp : 1.0;
            if (n - k < ramp) f = least(f, (n - k - 0.5) / ramp);
            /* nose up turns about -x here, a right yaw about y, right side down about -z */
            const double w[3] = { -s->pitch * f / DEG, s->yaw * f / DEG, -s->roll * f / DEG }, wn = length(w);
            if (wn > 1e-9) {
                const double x = w[0] / wn, y = w[1] / wn, z = w[2] / wn, c = cos(wn * dt), sn = sin(wn * dt), t = 1 - c;
                const double r[9] = { t * x * x + c, t * x * y - sn * z, t * x * z + sn * y, t * x * y + sn * z, t * y * y + c, t * y * z - sn * x,
                                      t * x * z - sn * y, t * y * z + sn * x, t * z * z + c };
                float a[9];
                for (int u = 0; u < 3; u++) for (int v = 0; v < 3; v++) a[u * 3 + v] = (float)(q.R[u * 3] * r[v] + q.R[u * 3 + 1] * r[3 + v] + q.R[u * 3 + 2] * r[6 + v]);
                memcpy(q.R, a, sizeof a);
            }
            if (m->fwd > 0) { /* where the nose points */
                for (int u = 0; u < 3; u++) q.p[u] += (float)(q.R[2 + 3 * u] * m->fwd * dt);
            } else { /* a hop, sprung back to the start */
                vy += ((s->thrust * q.R[4] - 1) * 9.81 * 0.5 - 1.6 * vy - 3.0 * q.p[1]) * dt;
                q.p[1] += (float)(vy * dt);
            }
            q.pitch = (float)(s->pitch * f), q.yaw = (float)(s->yaw * f), q.roll = (float)(s->roll * f), q.thrust = s->thrust;
            if (out && made < cap) out[made] = q;
            made++;
        }
    }
    return made;
}

/* ---- the score ---- */

void fpvos_tricks_init(fpvos_tricks *t) {
    memset(t, 0, sizeof *t);
    t->armed = -1, t->mode = FPVOS_TRICKS_AUTO;
    fpvos_trick_feed_init(&t->feed);
    fpvos_trick_reset(&t->det, 1);
}

static void start_flight(fpvos_tricks *t) {
    t->flying = 1;
    t->n_before = 0;
    memset(&t->flight, 0, sizeof t->flight);
    t->combo_n = t->combo_points = 0;
    t->banked_points = t->banked_n = t->score_before = 0;
    t->banked_ms = 0;
}

static void bank(fpvos_tricks *t, int64_t now_ms) {
    const int points = t->combo_points * fpvos_combo_mult(t->combo_n);
    t->score_before = t->flight.score;
    t->banked_points = points, t->banked_n = t->combo_n, t->banked_ms = now_ms;
    t->flight.score += points;
    if (t->combo_n >= 2 && points > t->flight.best_combo) t->flight.best_combo = points;
    t->combo_n = t->combo_points = 0;
    if (t->flight.score > t->best) t->best = t->flight.score, t->flight.new_best = 1;
    t->version++;
}

static void tick(fpvos_tricks *t, int64_t now_ms) {
    if (t->combo_n && now_ms - t->combo_ms > FPVOS_COMBO_MS) bank(t, now_ms);
}

/* Disarmed right after a trick: that was a crash, and so were those just before it. (Their combo cannot have been banked yet: FPVOS_COMBO_MS is longer) */
static void take_back(fpvos_tricks *t, int64_t now_ms) {
    int back = 0;
    while (t->flying && t->n_before && now_ms - t->before[t->n_before - 1].at_ms <= FPVOS_CRASH_BEFORE_MS) {
        const int n = --t->n_before, i = t->before[n].move;
        t->flight = t->before[n].flight;
        t->combo_n = t->before[n].combo_n, t->combo_points = t->before[n].combo_points, t->combo_ms = t->before[n].combo_ms;
        t->save = t->before[n].save;
        if (i >= 0) t->move[i].landed = t->before[n].landed, t->move[i].turns = t->before[n].turns;
        back++;
    }
    if (!back) return;
    t->have_last = 0;
    t->version++;
    printf("tricks: %d taken back: disarmed %d ms after %s\n", back, (int)(now_ms - t->last_ms), t->last.name);
}

static void end_flight(fpvos_tricks *t, int64_t now_ms) {
    if (!t->flying) return;
    if (t->combo_n) bank(t, now_ms);
    t->flying = 0;
    t->version++;
    if (!t->flight.tricks) return;
    t->ended = t->flight;
    t->card = 1, t->card_ms = now_ms;
    t->save = 1;
    printf("tricks: flight over - %d points, %d tricks, best combo %d, best trick %s%s\n", t->ended.score, t->ended.tricks, t->ended.best_combo,
           t->ended.best_trick, t->ended.new_best ? " - a new best" : "");
}

void fpvos_tricks_mode(fpvos_tricks *t, int mode) {
    if (mode < FPVOS_TRICKS_OFF || mode > FPVOS_TRICKS_ON || mode == t->mode) return;
    t->mode = mode;
    if (mode == FPVOS_TRICKS_OFF) { /* nothing kept or shown; the best stays */
        start_flight(t);
        t->flying = t->have_last = t->card = 0;
        fpvos_trick_reset(&t->det, 1);
    }
    t->version++;
}

void fpvos_tricks_armed(fpvos_tricks *t, int armed, int64_t now_ms) {
    const int was = t->armed;
    if (armed == was) return;
    t->armed = armed;
    if (armed == 1) {
        start_flight(t);
        fpvos_trick_reset(&t->det, 0);
        t->have_last = t->card = 0;
        t->version++;
    } else if (armed == 0 && was == 1) {
        take_back(t, now_ms);
        end_flight(t, now_ms);
        fpvos_trick_reset(&t->det, 0);  /* what it was turning through is not the next flight's */
        t->disarmed_ms = now_ms;
    }
}

void fpvos_tricks_gone(fpvos_tricks *t, int other, int64_t now_ms) {
    end_flight(t, now_ms);
    t->armed = -1;
    t->disarmed_ms = 0;
    t->have_last = 0;
    fpvos_trick_reset(&t->det, 1);
    if (other) fpvos_trick_feed_init(&t->feed); /* (the same one need not say again which firmware it has) */
    t->version++;
}

void fpvos_tricks_land(fpvos_tricks *t, const fpvos_trick *k, int64_t now_ms) {
    if (!t->flying) start_flight(t);
    tick(t, now_ms);
    const int i = fpvos_move_index(k->kind, k->dir);
    if (t->n_before == FPVOS_TRICKS_BACK) memmove(t->before, t->before + 1, (size_t)--t->n_before * sizeof t->before[0]);
#define B t->before[t->n_before]
    B.flight = t->flight, B.combo_n = t->combo_n, B.combo_points = t->combo_points, B.combo_ms = t->combo_ms, B.move = i, B.save = t->save, B.at_ms = now_ms;
    if (i >= 0) B.landed = t->move[i].landed, B.turns = t->move[i].turns;
#undef B
    t->n_before++;
    t->combo_n++, t->combo_points += k->points, t->combo_ms = now_ms;
    t->flight.tricks++;
    if (k->points > t->flight.best_points) {
        t->flight.best_points = k->points;
        memcpy(t->flight.best_trick, k->name, sizeof t->flight.best_trick);
    }
    if (i >= 0) {
        t->move[i].landed++;
        if (k->turns > t->move[i].turns) t->move[i].turns = k->turns;
        t->save = 1;
    }
    t->last = *k, t->have_last = 1, t->last_ms = now_ms, t->card = 0;
    t->version++;
}

static int16_t le16s(const uint8_t *p) { return (int16_t)(uint16_t)(p[0] | (unsigned)p[1] << 8); }

void fpvos_tricks_msp(fpvos_tricks *t, unsigned cmd, const uint8_t *d, size_t n, int64_t now_us) {
    const int64_t now_ms = now_us / 1000;
    if (cmd == 2u && n >= 4u) t->feed.gyro_per_dps = memcmp(d, "INAV", 4) ? GYRO_PER_DPS : 1.0;
    else if ((cmd == 101u || cmd == 150u) && n >= 11u) fpvos_tricks_armed(t, d[6] & 1, now_ms); /* the first of its flags is ARM */
    if (cmd != 102u || n < 12u || t->mode == FPVOS_TRICKS_OFF) return;
    int16_t acc[3], gyro[3];
    double w[3], a[3];
    int64_t at;
    fpvos_trick k;
    for (int i = 0; i < 3; i++) acc[i] = le16s(d + 2 * i), gyro[i] = le16s(d + 6 + 2 * i);
    t->samples++;
    fpvos_trick_convert(&t->feed, now_us, acc, gyro, &at, w, a);
    fpvos_trick_sample(&t->det, at, w, a);
    while (fpvos_trick_take(&t->det, &k)) {
        if (t->armed == 0 && t->mode != FPVOS_TRICKS_ON) continue; /* in a hand, not flying */
        if (t->armed == 0 && t->disarmed_ms && now_ms - t->disarmed_ms < FPVOS_CRASH_AFTER_MS) continue; /* tumbling, or being picked up */
        fpvos_tricks_land(t, &k, now_ms);
        printf("tricks: %s +%d (%.0f deg in %.2f s, peak %.0f deg/s)\n", k.name, k.points, (double)k.deg, (double)k.secs, (double)k.peak);
    }
    tick(t, now_ms);
    if (t->armed != 1 && t->flying && t->det.rest_us >= FPVOS_REST_END_US) end_flight(t, now_ms);
}

void fpvos_tricks_view(fpvos_tricks *t, int64_t now_ms, fpvos_trick_view *v) {
    tick(t, now_ms);
    if (t->card && now_ms - t->card_ms > FPVOS_CARD_MS) t->card = 0;
    memset(v, 0, sizeof *v);
    v->on = t->mode != FPVOS_TRICKS_OFF, v->flying = t->flying;
    v->score = t->flight.score, v->tricks = t->flight.tricks, v->best = t->best;
    v->combo_n = t->combo_n, v->combo_points = t->combo_points, v->combo_mult = fpvos_combo_mult(t->combo_n);
    v->combo_until_ms = t->combo_n ? t->combo_ms + FPVOS_COMBO_MS : 0;
    v->have_last = t->have_last, v->last = t->last, v->last_ms = t->last_ms;
    v->banked_points = t->banked_points, v->banked_n = t->banked_n, v->score_before = t->score_before, v->banked_ms = t->banked_ms;
    v->card = t->card, v->card_ms = t->card_ms, v->ended = t->ended;
}

int fpvos_tricks_save(fpvos_tricks *t, char *out, size_t cap) {
    int at = snprintf(out, cap, "trick_best=%d\n", t->best);
    for (int i = 0; i < FPVOS_MOVES && at >= 0 && (size_t)at < cap; i++)
        at += snprintf(out + at, cap - (size_t)at, "trick_landed_%s=%d\ntrick_turns_%s=%d\n", fpvos_moves[i].id, t->move[i].landed, fpvos_moves[i].id, t->move[i].turns);
    if (at < 0 || (size_t)at >= cap) return -1;
    t->save = 0;
    return at;
}

void fpvos_tricks_load(fpvos_tricks *t, const char *text) {
    for (const char *s = text; s && *s;) {
        char key[48];
        int v;
        if (sscanf(s, "%47[a-z_]=%d", key, &v) == 2 && v >= 0) {
            if (!strcmp(key, "trick_best")) t->best = v;
            for (int i = 0; i < FPVOS_MOVES; i++) {
                if (!strncmp(key, "trick_landed_", 13) && !strcmp(key + 13, fpvos_moves[i].id)) t->move[i].landed = v;
                if (!strncmp(key, "trick_turns_", 12) && !strcmp(key + 12, fpvos_moves[i].id)) t->move[i].turns = v;
            }
        }
        s = strchr(s, '\n');
        if (s) s++;
    }
}
