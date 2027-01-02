/*
 * fpvos_ar_pose.c — 6-DoF AR pose filter (fpvos_ar_pose.h).
 *
 * Parts of this file are ported from kestrel-gnd, the receiver of fpvOS (https://github.com/gehee/kestrel-gnd):
 * ar/pose.cpp.
 * Copyright (C) 2026 gehee and the kestrel-gnd contributors.
 * Those parts are free software under the GNU General Public License, version 3, as published by the Free
 * Software Foundation, and come WITHOUT ANY WARRANTY; see LICENSES/GPL-3.0-only.txt. Changed for this mod
 * since 2027-01-01.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later AND GPL-3.0-only
 */
#include "fpvos_ar_pose.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define KEEP_GYRO_S  5.0
#define GYRO_GAP_S   0.25
#define GYRO_AHEAD_S 0.05
#define REGAIN_S     3.0  /* after a gap in the gyro: a slower-turning sample still lines it up better */

static double angle_between_deg(fpvos_ar_quat a, fpvos_ar_quat b) {
    double r[3];
    ar_qlog(ar_qmul(ar_qconj(a), b), r);
    return sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]) / FPVOS_AR_DEG;
}

static int cmp_double(const void *a, const void *b) {
    const double da = *(const double *)a, db = *(const double *)b;
    return (da > db) - (da < db);
}

void fpvos_ar_pose_cfg_default(fpvos_ar_pose_cfg *c) {
    memset(c, 0, sizeof *c);
    c->tilt_deg = 25.0;
    c->tau_level_s = 60.0;
    c->tau_level_rest_s = 1.0;
    c->tau_north_s = 60.0;
    c->fc_delay_s = 0.03;
    c->gps_delay_s = 0.08;
    c->max_rate_dps = 60.0;
    c->heading_max_pitch = 60.0;
    c->heading_from_course = 0;
    c->course_min_speed = 5.0;
    c->course_max_turn_dps = 30.0;
    c->course_snap_n = 10;
    c->tau_course_s = 300.0;
    c->course_reject_deg = 20.0;
    c->course_distrust_deg = 45.0;
    c->course_agree_deg = 10.0;
    c->course_agree_n = 15;
    c->thrust_tau_s = 60.0;
    c->thrust_drag = 0.43;
    c->thrust_min_speed = 2.0;
    c->thrust_min_n = 150.0;
    c->thrust_max_sd_deg = 4.0;
    c->thrust_turn_s = 10.0;
    c->ekf = 1;
    c->ekf_accel = 1;
    c->ekf_fc_accel = 1;
    c->fc_acc_delay_s = 0.006;
    c->fc_acc_tilt_deg = -1.0;
    c->ekf_delay_s = 0.5;
    c->ekf_gps_pos_m = 0.15;
    c->ekf_gps_vel = 0.25;
    c->ekf_baro_m = 2.0;
    c->ekf_gate = 5.0;
    c->ekf_level_deg = 10.0;
    c->ekf_north_sd_deg = 10.0;
    c->ekf_north_sure_deg = 6.0;
    c->ekf_q_model = 1.2;
    c->ekf_q_accel = 0.1;
    c->ekf_q_coast = 3.0;
    c->ekf_q_north_dps = 0.1;
    c->stand_q_north_dps = 0.3;
    c->stand_q_level_dps = 0.3;
    c->stand_level_deg = 15.0;
    c->stand_level_n = 5;
    c->ekf_q_wind = 0.2;
    c->ekf_q_thrust = 15.0;
    c->ekf_q_push = 0.3;
    c->travel_north = 1;
    c->travel_min_speed = 4.0;
    c->travel_min_used = 40;
    c->travel_min_parallax_deg = 0.4;
    c->travel_window_s = 8.0;
    c->travel_min_n = 15;
    c->travel_gain = 0.3;
    c->travel_snap_deg = 20.0;
    c->travel_snap_n = 10;
    c->travel_snap_first_s = 6;
    c->travel_hold_s = 10.0;
    c->extrapolate_s = 0.5;
    c->stale_s = 1.5;
    c->still_turn_deg = 1.0;
    c->still_speed = 1.0;
    c->still_speed_n = 3;
    c->still_after_s = 1.0;
    c->still_jump_m = 12.0;
    c->still_lock_s = 3.0;
    c->still_resume_m = 3.0;
    c->gps_alpha = 0.4;
    c->gps_alpha_along = 0.2;
    c->ease_s = 0.07;
    c->gps_period_s = 0.1;
    c->accel_alpha = 0.5;
    c->accel_s = 0.4;
    c->gps_creep_s = 0.0003;
    c->alt_alpha = 1.0;
    c->alt_rate_alpha = 1.0;
    c->baro_pitch_m_per_deg = 0.07;
    c->baro_pitch_deg = 15.0;
    c->baro_pitch_tau_s = 2.0;
    c->alt_accel_alpha = 1.0;
}

static void end_hold(fpvos_ar_pose_filter *pf) {
    pf->hold_n = pf->hold_hn = 0;
    pf->hold_x = pf->hold_y = pf->hold_alt = 0.0;
    pf->hold_t0 = pf->hold_ht0 = -1.0;
}

void fpvos_ar_pose_configure(fpvos_ar_pose_filter *pf, const fpvos_ar_pose_cfg *c) {
    pf->cfg = *c;
    pf->mount = ar_camera_mount3(c->tilt_deg, c->yaw_deg, c->roll_deg);
    pf->fc_mount = c->fc_acc_tilt_deg >= 0.0 ? ar_camera_mount(c->fc_acc_tilt_deg) : pf->mount;
}

void fpvos_ar_pose_init(fpvos_ar_pose_filter *pf, const fpvos_ar_pose_cfg *c) {
    memset(pf, 0, sizeof *pf);
    pf->armed = 1;
    pf->compass = 1;
    pf->course_t = -1.0;
    pf->crs_prev_t = -1.0;
    pf->fc_nose_t = -1.0;
    pf->ek_fix_t = -1e9;
    fpvos_ar_pose_configure(pf, c);
    fpvos_ar_pose_reset(pf);
}

void fpvos_ar_pose_gyro_reset(fpvos_ar_pose_filter *pf) {
    pf->g_n = 0;
    pf->c = ar_qident();
    pf->level = pf->north = pf->course_ok = 0;
    pf->tv_wait_n = pf->tv_bin_n = pf->tv_hist_n = 0;
    pf->tv_have_fix = 0;
    pf->tv_turned = 0.0;
    pf->tv_seconds = 0;
    pf->tv_bin_s = pf->tv_last = -1e18;
    fpvos_ar_ekf_reset(pf);
    pf->thr_ok = pf->thr_have = 0;
    pf->thr_n = pf->thr_yy = 0.0;
    memset(pf->thr_a, 0, sizeof pf->thr_a);
    memset(pf->thr_b, 0, sizeof pf->thr_b);
    pf->course_n = 0;
    pf->last_corr_t = -1.0;
    pf->fc_off_ok = pf->regain = pf->level_off_n = 0;
}

void fpvos_ar_pose_gyro_gap(fpvos_ar_pose_filter *pf, double t) {
    if (!pf->level && !pf->regain) return; /* not lined up yet: the first attitude does it all */
    if (!pf->fc_off_ok) { fpvos_ar_pose_gyro_reset(pf); return; }
    if (!pf->regain) pf->regain_north = pf->north;
    pf->regain = 1;
    pf->regain_t = t;
    pf->regain_rate = 1e18;
    pf->level = pf->north = 0;
    /* what looks back over the gap, or is kept against the gyro as it was */
    pf->g_n = 0;
    pf->tv_wait_n = pf->tv_bin_n = pf->tv_hist_n = 0;
    pf->tv_have_fix = 0;
    pf->thr_have = 0;
}

void fpvos_ar_pose_set_stand_in(fpvos_ar_pose_filter *pf, int on) {
    pf->stand_in = on ? 1 : 0;
    pf->level_off_n = 0;
}

void fpvos_ar_pose_reset(fpvos_ar_pose_filter *pf) {
    pf->g_n = 0;
    pf->a_n = 0;
    pf->fcs_n = 0;
    pf->fu = ar_v3(0.0, 0.0, 0.0);
    pf->nf = pf->nh = 0;
    pf->still = 0;
    pf->quiet_since = -1.0;
    pf->fast_n = 1000;
    pf->raw_speed = -1.0;
    pf->fix_seen_t = -1e9;
    end_hold(pf);
    pf->last_hold_ok = 0;
    pf->fx_ok = pf->alt_ok = pf->ground_ok = 0;
    memset(&pf->gx, 0, sizeof pf->gx);
    memset(&pf->gy, 0, sizeof pf->gy);
    memset(&pf->gz, 0, sizeof pf->gz);
    fpvos_ar_ekf_reset(pf);
    pf->asked_t = -1e9;
    pf->ep_ok = 0;
    pf->ek_fix_t = -1e9;
    fpvos_ar_pose_gyro_reset(pf);
}

void fpvos_ar_pose_set_armed(fpvos_ar_pose_filter *pf, int armed) {
    armed = armed ? 1 : 0;
    if (armed != pf->armed) {
        pf->alt_ok = 0;
        pf->hold_hn = 0;
        pf->hold_alt = 0.0;
        pf->hold_ht0 = -1.0;
    }
    pf->armed = armed;
}

void fpvos_ar_pose_set_compass(fpvos_ar_pose_filter *pf, int compass) {
    pf->compass = compass ? 1 : 0;
}

static inline int course_mode(const fpvos_ar_pose_filter *pf) {
    return pf->cfg.heading_from_course || !pf->compass;
}
static inline int travel_holds(const fpvos_ar_pose_filter *pf, double t) {
    return t - pf->tv_last <= pf->cfg.travel_hold_s;
}

int fpvos_ar_pose_gyro_live(const fpvos_ar_pose_filter *pf, double t) {
    return pf->g_n > 0 && t - pf->g[pf->g_n - 1].t <= GYRO_AHEAD_S && t >= pf->g[0].t;
}

static int gyro_at(const fpvos_ar_pose_filter *pf, double t, fpvos_ar_quat *q) {
    if (pf->g_n <= 0 || t < pf->g[0].t) return 0;
    const fpvos_ar_gyro_pt *last = &pf->g[pf->g_n - 1];
    if (t >= last->t) {
        if (t - last->t > GYRO_AHEAD_S) return 0;
        if (pf->g_n < 2) { *q = last->q; return 1; }
        const fpvos_ar_gyro_pt *prev = &pf->g[pf->g_n - 2];
        if (last->t - prev->t > GYRO_GAP_S) { *q = last->q; return 1; }
        double r[3];
        ar_qlog(ar_qmul(ar_qconj(prev->q), last->q), r);
        const double k = (t - last->t) / (last->t - prev->t);
        r[0] *= k; r[1] *= k; r[2] *= k;
        *q = ar_qnorm(ar_qmul(last->q, ar_qexp(r)));
        return 1;
    }
    int lo = 0, hi = pf->g_n - 1;
    while (hi - lo > 1) {
        const int mid = (lo + hi) / 2;
        if (pf->g[mid].t <= t) lo = mid; else hi = mid;
    }
    if (pf->g[hi].t - pf->g[lo].t > GYRO_GAP_S) return 0;
    *q = ar_qslerp(pf->g[lo].q, pf->g[hi].q, (t - pf->g[lo].t) / (pf->g[hi].t - pf->g[lo].t));
    return 1;
}

static double gyro_rate_dps(const fpvos_ar_pose_filter *pf, double t) {
    const double h = 0.05;
    fpvos_ar_quat a, b;
    if (!gyro_at(pf, t - h, &a) || !gyro_at(pf, t + h, &b)) {
        if (!gyro_at(pf, t - 2.0 * h, &a) || !gyro_at(pf, t, &b)) return 1e9;
    }
    return angle_between_deg(a, b) / (2.0 * h);
}

static int quiet(const fpvos_ar_pose_filter *pf, double t) {
    if (fpvos_ar_pose_gyro_live(pf, t)) {
        fpvos_ar_quat a, b;
        if (!gyro_at(pf, t, &b)) return 0;
        for (double k = 0.25; k <= pf->cfg.still_after_s + 1e-9; k += 0.25) {
            if (!gyro_at(pf, t - k, &a)) return 0;
            if (angle_between_deg(a, b) > pf->cfg.still_turn_deg) return 0;
            b = a;
        }
        return 1;
    }
    if (pf->a_n < 3 || t - pf->a[pf->a_n - 1].t > 0.5) return 0;
    for (int i = 0; i + 1 < pf->a_n; i++) {
        if (pf->a[pf->a_n - 1].t - pf->a[i].t <= pf->cfg.still_after_s &&
            angle_between_deg(pf->a[i].q, pf->a[pf->a_n - 1].q) > 2.0 * pf->cfg.still_turn_deg)
            return 0;
    }
    return 1;
}

static void update_still(fpvos_ar_pose_filter *pf, double t) {
    if (quiet(pf, t) && pf->fast_n < pf->cfg.still_speed_n) {
        if (pf->quiet_since < 0.0) pf->quiet_since = t;
        if (!pf->still && t - pf->quiet_since >= pf->cfg.still_after_s * 0.25) {
            pf->still = 1;
            end_hold(pf);
        }
    } else {
        pf->quiet_since = -1.0;
        if (pf->still) {
            pf->still = 0;
            end_hold(pf);
        }
    }
}

/* ---- Glide ---- */

static double glide_track(const fpvos_ar_glide *gl, double at, double max_s, double *rate) {
    double d = at - gl->t;
    if (d < -max_s) d = -max_s;
    if (d > max_s) d = max_s;
    double da = d;
    if (da < 0.0) da = 0.0;
    if (da > gl->a_max_s) da = gl->a_max_s;
    if (rate) *rate = gl->v + gl->a * da;
    return gl->p + gl->v * d + gl->a * da * (d - 0.5 * da);
}

static void glide_eval(const fpvos_ar_glide *gl, double at, double tau, double max_s, double *pos, double *rate) {
    *pos = glide_track(gl, at, max_s, rate);
    const double d = at - gl->ts;
    if (tau <= 0.0 || d < 0.0 || d > 12.0 * tau) return;
    const double b = gl->od + gl->o / tau, e = exp(-d / tau);
    *pos += (gl->o + b * d) * e;
    *rate += (b - (gl->o + b * d) / tau) * e;
}

static void glide_retarget(fpvos_ar_glide *gl, double np, double nv, double na, double nt,
                           double now, double tau, double max_s, double max_jump) {
    double dp = 0.0, dv = 0.0, nr = 0.0;
    const int carry = gl->ok && tau > 0.0;
    if (carry) glide_eval(gl, now, tau, max_s, &dp, &dv);
    gl->p = np; gl->v = nv; gl->a = na; gl->t = nt; gl->ts = now;
    gl->o = carry ? dp - glide_track(gl, now, max_s, &nr) : 0.0;
    gl->od = carry ? dv - nr : 0.0;
    if (fabs(gl->o) > max_jump) gl->o = gl->od = 0.0;
    if (fabs(gl->o) < 1e-6 && fabs(gl->od) < 1e-6) gl->o = gl->od = 0.0;
    gl->ok = 1;
}

/* ---- FC accel ---- */

static int fc_acc_at(const fpvos_ar_pose_filter *pf, double t, fpvos_ar_vec3 *a) {
    if (pf->fcs_n <= 0 || t < pf->fcs[0].t) return 0;
    if (t >= pf->fcs[pf->fcs_n - 1].t) {
        if (t - pf->fcs[pf->fcs_n - 1].t > 0.08) return 0;
        *a = pf->fcs[pf->fcs_n - 1].a;
        return 1;
    }
    int lo = 0, hi = pf->fcs_n - 1;
    while (hi - lo > 1) {
        const int mid = (lo + hi) / 2;
        if (pf->fcs[mid].t <= t) lo = mid; else hi = mid;
    }
    if (pf->fcs[hi].t - pf->fcs[lo].t > 0.1) return 0;
    *a = ar_vlerp(pf->fcs[lo].a, pf->fcs[hi].a, (t - pf->fcs[lo].t) / (pf->fcs[hi].t - pf->fcs[lo].t));
    return 1;
}

void fpvos_ar_pose_fc_accel(fpvos_ar_pose_filter *pf, double t, fpvos_ar_vec3 a_flu_g) {
    t -= pf->cfg.fc_acc_delay_s;
    if (pf->fcs_n > 0 && t <= pf->fcs[pf->fcs_n - 1].t) return;
    if (pf->fcs_n >= FPVOS_AR_FCACC_MAX) {
        memmove(pf->fcs, pf->fcs + 200, (size_t)(pf->fcs_n - 200) * sizeof pf->fcs[0]);
        pf->fcs_n -= 200;
    }
    pf->fcs[pf->fcs_n++] = (fpvos_ar_fcacc_pt){
        t, ar_rotate(ar_qconj(pf->fc_mount), ar_v3(a_flu_g.x, -a_flu_g.y, -a_flu_g.z))
    };
}

void fpvos_ar_pose_gyro(fpvos_ar_pose_filter *pf, double t, fpvos_ar_quat q) {
    if (pf->g_n > 0 && t <= pf->g[pf->g_n - 1].t) {
        if (t == pf->g[pf->g_n - 1].t) pf->g[pf->g_n - 1].q = q;
        return;
    }
    if (pf->g_n >= FPVOS_AR_GYRO_MAX) {
        int drop = 0;
        while (drop < pf->g_n - 1 && pf->g[drop].t < t - KEEP_GYRO_S) drop++;
        if (drop == 0) drop = 1;
        memmove(pf->g, pf->g + drop, (size_t)(pf->g_n - drop) * sizeof pf->g[0]);
        pf->g_n -= drop;
    }
    fpvos_ar_gyro_pt *b = &pf->g[pf->g_n++];
    b->t = t; b->q = q; b->u = ar_v3(0.0, 0.0, 0.0); b->has_u = 0;
    if (pf->cfg.ekf_fc_accel && pf->g_n >= 2) {
        const fpvos_ar_gyro_pt *a = &pf->g[pf->g_n - 2];
        const double dt = b->t - a->t;
        fpvos_ar_vec3 acc;
        if (dt > 0.0 && dt < 0.25 && fc_acc_at(pf, 0.5 * (a->t + b->t), &acc)) {
            pf->fu = ar_vadd(pf->fu, ar_vmul(ar_rotate(ar_qslerp(a->q, b->q, 0.5), acc), 9.80665 * dt));
            b->u = pf->fu;
            b->has_u = 1;
        }
    }
    if (pf->g_n > 256 && pf->g[0].t < t - KEEP_GYRO_S) {
        int keep = 0;
        while (keep < pf->g_n && pf->g[keep].t < t - KEEP_GYRO_S) keep++;
        if (keep > 0) {
            memmove(pf->g, pf->g + keep, (size_t)(pf->g_n - keep) * sizeof pf->g[0]);
            pf->g_n -= keep;
        }
    }
    update_still(pf, t);
    if (!pf->cfg.ekf || (pf->regain && !pf->level)) return; /* (after a gap, until lined up again) */
    if (!pf->ek.ok && pf->level && pf->north && pf->fx_ok && pf->alt_ok && t - pf->fx_t < 1.0)
        fpvos_ar_ekf_start(pf, pf->fx_t);
    if (!pf->ek.ok) return;
    double th = pf->ek_fix_t < t ? pf->ek_fix_t : t;
    if (t - pf->cfg.ekf_delay_s > th) th = t - pf->cfg.ekf_delay_s;
    fpvos_ar_ekf_advance(pf, th);
    fpvos_ar_vec3 p, v, acc;
    if (!fpvos_ar_ekf_draws(pf) || !fpvos_ar_ekf_predict(pf, t, &p, &v, &acc)) return;
    const double now = pf->asked_t > t ? pf->asked_t : t;
    pf->gx.a_max_s = pf->gy.a_max_s = 0.1;
    glide_retarget(&pf->gx, p.x, v.x, acc.x, t, now, pf->cfg.ease_s, pf->cfg.extrapolate_s, 5.0);
    glide_retarget(&pf->gy, p.y, v.y, acc.y, t, now, pf->cfg.ease_s, pf->cfg.extrapolate_s, 5.0);
    if (!fpvos_ar_ekf_draws_height(pf)) return;
    pf->gz.a_max_s = 0.1;
    glide_retarget(&pf->gz, -p.z, -v.z, -acc.z, t, now, pf->cfg.ease_s, pf->cfg.extrapolate_s, 5.0);
}

void fpvos_ar_pose_accel(fpvos_ar_pose_filter *pf, double t, fpvos_ar_vec3 u) {
    if (pf->cfg.ekf_fc_accel || pf->g_n <= 0 || pf->g[pf->g_n - 1].t != t) return;
    pf->g[pf->g_n - 1].u = u;
    pf->g[pf->g_n - 1].has_u = 1;
}

/* ---- Travel north (optical flow) ---- */

void fpvos_ar_pose_travel(fpvos_ar_pose_filter *pf, double t1, double t2, fpvos_ar_vec3 dir, int used, double parallax90_deg) {
    if (!pf->cfg.travel_north) return;
    if (used < pf->cfg.travel_min_used || parallax90_deg < pf->cfg.travel_min_parallax_deg || !pf->level) return;
    if (pf->tv_wait_n >= FPVOS_AR_TV_WAIT_MAX) {
        memmove(pf->tv_wait, pf->tv_wait + 1, (size_t)(FPVOS_AR_TV_WAIT_MAX - 1) * sizeof pf->tv_wait[0]);
        pf->tv_wait_n = FPVOS_AR_TV_WAIT_MAX - 1;
    }
    pf->tv_wait[pf->tv_wait_n++] = (fpvos_ar_tv_wait){ t1, 0.5 * (t1 + t2), dir };
}

static int travel_median(const fpvos_ar_pose_filter *pf, double now, double yaw_now, double span, int need, double *out) {
    double b[FPVOS_AR_TV_HIST_MAX];
    int nb = 0;
    double ref = 0.0;
    for (int i = 0; i < pf->tv_hist_n; i++) {
        if (now - pf->tv_hist[i].t > span) continue;
        const double d = pf->tv_hist[i].d + ar_angle_diff(yaw_now, pf->tv_hist[i].turned);
        if (nb == 0) ref = d;
        b[nb++] = ar_angle_diff(d, ref);
    }
    if (nb < need) return 0;
    qsort(b, (size_t)nb, sizeof(double), cmp_double);
    *out = ar_angle_diff(b[nb / 2] + ref, 0.0);
    return 1;
}

static void travel_second(fpvos_ar_pose_filter *pf) {
    const double now = pf->tv_bin_s + 1.0;
    for (int i = 0; i < pf->tv_bin_n; i++) {
        if (pf->tv_hist_n >= FPVOS_AR_TV_HIST_MAX) {
            memmove(pf->tv_hist, pf->tv_hist + 1, (size_t)(FPVOS_AR_TV_HIST_MAX - 1) * sizeof pf->tv_hist[0]);
            pf->tv_hist_n = FPVOS_AR_TV_HIST_MAX - 1;
        }
        pf->tv_hist[pf->tv_hist_n++] = (fpvos_ar_tv_reading){ now, pf->tv_bin[i], pf->tv_bin_yaw[i] };
    }
    pf->tv_bin_n = 0;
    const double yaw_now = ar_heading_of(pf->c);
    int old = 0;
    while (old < pf->tv_hist_n && now - pf->tv_hist[old].t > pf->cfg.travel_window_s) old++;
    if (old > 0) {
        memmove(pf->tv_hist, pf->tv_hist + old, (size_t)(pf->tv_hist_n - old) * sizeof pf->tv_hist[0]);
        pf->tv_hist_n -= old;
    }
    double med = 0.0, turn = 0.0;
    const int early = !pf->north || pf->tv_seconds < pf->cfg.travel_snap_first_s;
    if (early && travel_median(pf, now, yaw_now, 2.0, pf->cfg.travel_snap_n, &med) &&
        (!pf->north || fabs(med) > pf->cfg.travel_snap_deg)) {
        turn = -med;
    } else if (travel_median(pf, now, yaw_now, pf->cfg.travel_window_s, pf->cfg.travel_min_n, &med)) {
        turn = -med * pf->cfg.travel_gain;
    } else {
        return;
    }
    pf->c = ar_qnorm(ar_qmul(ar_axis_angle(0.0, 0.0, 1.0, turn * FPVOS_AR_DEG), pf->c));
    if (pf->course_ok) pf->north_turned += turn * FPVOS_AR_DEG;
    pf->tv_turned += turn;
    pf->tv_seconds++;
    pf->north = 1;
    if (fabs(turn) > 5.0) fpvos_ar_ekf_north_reset(pf);
    pf->tv_last = now;
}

static void travel_fix(fpvos_ar_pose_filter *pf, double t, fpvos_ar_vec3 v) {
    const int pair = pf->tv_have_fix && t > pf->tv_fix_t && t - pf->tv_fix_t < 0.5;
    int n = 0;
    for (; n < pf->tv_wait_n && pf->tv_wait[n].tm <= t; n++) {
        const fpvos_ar_tv_wait *r = &pf->tv_wait[n];
        if (!pair || r->tm < pf->tv_fix_t) continue;
        const fpvos_ar_vec3 vm = ar_vlerp(pf->tv_fix_v, v, (r->tm - pf->tv_fix_t) / (t - pf->tv_fix_t));
        fpvos_ar_quat qg;
        if (hypot(vm.x, vm.y) < pf->cfg.travel_min_speed || !gyro_at(pf, r->t1, &qg)) continue;
        const fpvos_ar_vec3 w = ar_rotate(ar_qmul(pf->c, qg), r->dir);
        if (hypot(w.x, w.y) < 0.5) continue;
        const double d = ar_angle_diff(atan2(w.y, w.x) / FPVOS_AR_DEG, atan2(vm.y, vm.x) / FPVOS_AR_DEG);
        const double sec = floor(r->tm);
        if (sec != pf->tv_bin_s) {
            travel_second(pf);
            pf->tv_bin_s = sec;
        }
        if (pf->tv_bin_n < FPVOS_AR_TV_BIN_MAX) {
            pf->tv_bin[pf->tv_bin_n] = d;
            pf->tv_bin_yaw[pf->tv_bin_n] = ar_heading_of(pf->c);
            pf->tv_bin_n++;
        }
    }
    if (n > 0) {
        memmove(pf->tv_wait, pf->tv_wait + n, (size_t)(pf->tv_wait_n - n) * sizeof pf->tv_wait[0]);
        pf->tv_wait_n -= n;
    }
    pf->tv_have_fix = 1;
    pf->tv_fix_t = t;
    pf->tv_fix_v = v;
}

/* ---- Course north & Thrust north ---- */

static void course_north(fpvos_ar_pose_filter *pf, double t, fpvos_ar_vec3 v) {
    if (!pf->level) return;
    const double speed = hypot(v.x, v.y);
    const double course = atan2(v.y, v.x) / FPVOS_AR_DEG;
    int steady = 0;
    if (pf->crs_prev_t >= 0.0 && t - pf->crs_prev_t >= 0.8) {
        steady = t - pf->crs_prev_t <= 1.5 && fabs(ar_angle_diff(course, pf->crs_prev)) < pf->cfg.course_max_turn_dps;
        pf->crs_prev = course;
        pf->crs_prev_t = t;
    } else if (pf->crs_prev_t < 0.0 || t - pf->crs_prev_t > 1.5) {
        pf->crs_prev = course;
        pf->crs_prev_t = t;
    } else {
        steady = fabs(ar_angle_diff(course, pf->crs_prev)) < pf->cfg.course_max_turn_dps * (t - pf->crs_prev_t + 0.5);
    }
    fpvos_ar_quat qg, q1;
    const int straight = speed >= pf->cfg.course_min_speed && steady && gyro_at(pf, t, &qg) &&
                         gyro_at(pf, t - 1.0, &q1) && angle_between_deg(q1, qg) < pf->cfg.course_max_turn_dps;
    if (!straight) {
        if (!pf->course_ok) pf->course_n = 0;
        return;
    }
    const double yaw = ar_heading_of(ar_qmul(ar_qmul(pf->c, qg), ar_qconj(pf->mount)));
    const double e = ar_angle_diff(course, yaw);
    if (!pf->course_ok) {
        if (pf->course_n && fabs(ar_angle_diff(e, pf->course_first)) > 10.0) pf->course_n = 0;
        if (!pf->course_n) { pf->course_first = e; pf->course_s = pf->course_c = 0.0; }
        pf->course_n++;
        pf->course_s += sin(e * FPVOS_AR_DEG);
        pf->course_c += cos(e * FPVOS_AR_DEG);
        if (pf->course_n < pf->cfg.course_snap_n) return;
        const double mean = atan2(pf->course_s, pf->course_c);
        if (!course_mode(pf)) {
            if (fabs(mean) < pf->cfg.course_distrust_deg * FPVOS_AR_DEG) { pf->course_n = 0; return; }
            pf->agree_n = 0;
        }
        pf->c = ar_qnorm(ar_qmul(ar_axis_angle(0.0, 0.0, 1.0, mean), pf->c));
        fpvos_ar_ekf_north_reset(pf);
        pf->north = pf->course_ok = 1;
        pf->north_s = pf->course_s;
        pf->north_c = pf->course_c;
        pf->north_turned = mean;
        pf->course_t = t;
        pf->course_n = 0;
        return;
    }
    if (pf->ek.ok) return;
    if (fabs(e) > pf->cfg.course_reject_deg) return;
    double dt = t - pf->course_t;
    if (dt < 0.0) dt = 0.0;
    if (dt > 10.0) dt = 10.0;
    pf->course_t = t;
    const double keep = exp(-dt / pf->cfg.tau_course_s);
    const double a = e * FPVOS_AR_DEG + pf->north_turned;
    pf->north_s = pf->north_s * keep + sin(a);
    pf->north_c = pf->north_c * keep + cos(a);
    const double mean = atan2(pf->north_s, pf->north_c);
    const double turn = remainder(mean - pf->north_turned, 2.0 * FPVOS_AR_PI);
    pf->c = ar_qnorm(ar_qmul(ar_axis_angle(0.0, 0.0, 1.0, turn), pf->c));
    pf->north_turned += turn;
}

static int solve4(const double A[4][4], const double b[4], double x[4], double *inv00) {
    double m[4][9];
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) { m[i][j] = A[i][j]; m[i][4 + j] = (i == j) ? 1.0 : 0.0; }
        m[i][8] = b[i];
    }
    for (int c = 0; c < 4; c++) {
        int piv = c;
        for (int r = c + 1; r < 4; r++) if (fabs(m[r][c]) > fabs(m[piv][c])) piv = r;
        if (fabs(m[piv][c]) < 1e-9) return 0;
        if (piv != c) {
            for (int j = 0; j < 9; j++) { double tmp = m[piv][j]; m[piv][j] = m[c][j]; m[c][j] = tmp; }
        }
        const double d = 1.0 / m[c][c];
        for (int j = 0; j < 9; j++) m[c][j] *= d;
        for (int r = 0; r < 4; r++) {
            if (r == c) continue;
            const double f = m[r][c];
            if (f != 0.0) for (int j = 0; j < 9; j++) m[r][j] -= f * m[c][j];
        }
    }
    for (int i = 0; i < 4; i++) x[i] = m[i][8];
    *inv00 = m[0][4];
    return 1;
}

static void thrust_north(fpvos_ar_pose_filter *pf, double t, fpvos_ar_vec3 v) {
    if (pf->cfg.thrust_tau_s <= 0.0 || !pf->level) { pf->thr_have = 0; return; }
    const double dt = t - pf->thr_t;
    const fpvos_ar_vec3 v0 = pf->thr_v;
    const int pair = pf->thr_have && dt > 0.05 && dt < 0.35;
    pf->thr_have = 1;
    pf->thr_t = t;
    pf->thr_v = v;
    if (!pair) return;
    const fpvos_ar_vec3 vm = ar_vmul(ar_vadd(v, v0), 0.5);
    if (hypot(vm.x, vm.y) < pf->cfg.thrust_min_speed) return;
    fpvos_ar_quat qg;
    if (!gyro_at(pf, t - 0.5 * dt, &qg)) return;
    const fpvos_ar_vec3 g = ar_vmul(ar_vsub(v, v0), 1.0 / dt);
    const fpvos_ar_vec3 up = ar_rotate(ar_qmul(ar_qmul(pf->c, qg), ar_qconj(pf->mount)), ar_v3(0.0, 0.0, -1.0));
    if (-up.z < 0.4) return;
    const fpvos_ar_vec3 h = ar_v3(9.81 * up.x / -up.z, 9.81 * up.y / -up.z, 0.0);
    const double rows[2][4] = { { -h.y, -vm.x, 1.0, 0.0 }, { h.x, -vm.y, 0.0, 1.0 } };
    const double y[2] = { g.x - h.x, g.y - h.y };
    const double keep = exp(-dt / pf->cfg.thrust_tau_s);
    for (int i = 0; i < 4; i++) {
        pf->thr_b[i] *= keep;
        for (int j = 0; j < 4; j++) pf->thr_a[i][j] *= keep;
    }
    pf->thr_n = pf->thr_n * keep + 2.0;
    pf->thr_yy = pf->thr_yy * keep + y[0] * y[0] + y[1] * y[1];
    for (int e = 0; e < 2; e++)
        for (int i = 0; i < 4; i++) {
            pf->thr_b[i] += rows[e][i] * y[e];
            for (int j = 0; j < 4; j++) pf->thr_a[i][j] += rows[e][i] * rows[e][j];
        }
    double A[4][4], b[4], x[4], inv00 = 0.0;
    memcpy(A, pf->thr_a, sizeof A);
    memcpy(b, pf->thr_b, sizeof b);
    A[0][0] += 1e-6;
    A[1][1] += 40.0; b[1] += 40.0 * pf->cfg.thrust_drag;
    A[2][2] += 0.5;
    A[3][3] += 0.5;
    pf->thr_ok = 0;
    if (!pf->north || pf->thr_n < pf->cfg.thrust_min_n || !solve4(A, b, x, &inv00)) return;
    double fit = 0.0;
    for (int i = 0; i < 4; i++) fit += x[i] * pf->thr_b[i];
    double var = (pf->thr_yy - fit) / pf->thr_n;
    if (var < 0.5) var = 0.5;
    const double sd = sqrt(var * inv00 > 0.0 ? var * inv00 : 0.0) / FPVOS_AR_DEG;
    if (sd > pf->cfg.thrust_max_sd_deg) return;
    pf->thr_ok = 1;
    double cl = x[0];
    if (cl < -0.35) cl = -0.35;
    if (cl > 0.35) cl = 0.35;
    const double turn = cl * (1.0 - exp(-dt / pf->cfg.thrust_turn_s));
    pf->c = ar_qnorm(ar_qmul(ar_axis_angle(0.0, 0.0, 1.0, turn), pf->c));
    for (int i = 0; i < 4; i++) pf->thr_b[i] -= turn * pf->thr_a[i][0];
    if (pf->course_ok) pf->north_turned += turn;
}

/* ---- FC attitude, GPS fix, Height ---- */

void fpvos_ar_pose_fc_attitude(fpvos_ar_pose_filter *pf, double t_rx, double roll, double pitch, double heading) {
    const double t = t_rx - pf->cfg.fc_delay_s;
    const double ndt = t - pf->fc_nose_t;
    const double nk = (pf->fc_nose_t < 0.0 || ndt > 1.0 || pf->cfg.baro_pitch_tau_s <= 0.0)
                          ? 1.0 : 1.0 - exp(-(ndt > 0.0 ? ndt : 0.0) / pf->cfg.baro_pitch_tau_s);
    pf->fc_nose_down += (-pitch - pf->fc_nose_down) * nk;
    pf->fc_nose_t = t;

    const fpvos_ar_quat wc = ar_qmul(ar_from_euler(roll, pitch, heading), pf->mount);
    if (pf->a_n > 0 && t <= pf->a[pf->a_n - 1].t) return;
    if (pf->a_n >= FPVOS_AR_ATT_MAX) {
        memmove(pf->a, pf->a + 1, (size_t)(FPVOS_AR_ATT_MAX - 1) * sizeof pf->a[0]);
        pf->a_n = FPVOS_AR_ATT_MAX - 1;
    }
    pf->a[pf->a_n++] = (fpvos_ar_att_pt){ t, wc };
    if (!fpvos_ar_pose_gyro_live(pf, t)) update_still(pf, t);

    fpvos_ar_quat qg;
    if (!gyro_at(pf, t, &qg)) return;
    const double rate = gyro_rate_dps(pf, t);
    if (pf->regain) {
        /* By the first sample, however fast it turns (a late sample is a few degrees wrong, a lost turn tens), and again by each slower
         * one, until one slow enough for the rest here to go on from */
        if (rate < pf->regain_rate * 0.7) {
            pf->regain_rate = rate;
            pf->c = ar_qnorm(ar_qmul(ar_qmul(pf->fc_off, wc), ar_qconj(qg)));
            pf->level = 1;
            pf->north = pf->regain_north;
            pf->last_corr_t = t;
            for (int i = 6; i < 9; i++) pf->ek.P[i][i] += 9.0 * FPVOS_AR_DEG * FPVOS_AR_DEG;
        }
        if (rate <= pf->cfg.max_rate_dps || t - pf->regain_t > REGAIN_S) pf->regain = 0;
        return;
    }
    if (rate > pf->cfg.max_rate_dps) return;

    const double north_deg = heading;
    int have_north = !course_mode(pf) && !pf->course_ok && !pf->thr_ok && !pf->ek.ok && !travel_holds(pf, t);
    if (fabs(pitch) > pf->cfg.heading_max_pitch) have_north = 0;
    if (pf->still && pf->north) have_north = 0;
    if (!course_mode(pf) && pf->course_ok && pf->level) {
        const double yaw = ar_heading_of(ar_qmul(ar_qmul(pf->c, qg), ar_qconj(pf->mount)));
        pf->agree_n = fabs(ar_angle_diff(heading, yaw)) < pf->cfg.course_agree_deg ? pf->agree_n + 1 : 0;
        if (pf->agree_n >= pf->cfg.course_agree_n) { pf->course_ok = 0; pf->course_n = 0; }
    }

    if (!pf->level) {
        pf->c = ar_qnorm(ar_qmul(ar_qmul(ar_from_euler(roll, pitch, north_deg), pf->mount), ar_qconj(qg)));
        pf->level = 1;
        pf->north = have_north;
        pf->course_n = 0;
        pf->last_corr_t = t;
        return;
    }
    double dt = t - pf->last_corr_t;
    if (dt < 0.0) dt = 0.0;
    if (dt > 1.0) dt = 1.0;
    pf->last_corr_t = t;
    {
        const fpvos_ar_quat off = ar_qnorm(ar_qmul(ar_qmul(pf->c, qg), ar_qconj(wc)));
        pf->fc_off = pf->fc_off_ok ? ar_qslerp(pf->fc_off, off, 1.0 - exp(-dt / 0.5)) : off;
        pf->fc_off_ok = 1;
    }

    const double yaw_now = ar_heading_of(ar_qmul(ar_qmul(pf->c, qg), ar_qconj(pf->mount)));
    const fpvos_ar_quat level_c = ar_qmul(ar_qmul(ar_from_euler(roll, pitch, yaw_now), pf->mount), ar_qconj(qg));
    double r[3];
    ar_qlog(ar_qmul(level_c, ar_qconj(pf->c)), r);
    pf->level_off_n = pf->stand_in && hypot(r[0], r[1]) > pf->cfg.stand_level_deg * FPVOS_AR_DEG ? pf->level_off_n + 1 : 0;
    if (pf->level_off_n >= pf->cfg.stand_level_n) {
        pf->c = level_c;
        pf->level_off_n = 0;
        for (int i = 6; i < 9; i++) pf->ek.P[i][i] += 25.0 * FPVOS_AR_DEG * FPVOS_AR_DEG;
    } else if (fpvos_ar_ekf_draws(pf)) {
        fpvos_ar_ekf_level(pf, r[0], r[1], pf->cfg.ekf_level_deg);
    } else {
        const double tau = pf->still ? pf->cfg.tau_level_rest_s : pf->cfg.tau_level_s;
        pf->c = ar_qslerp(pf->c, level_c, 1.0 - exp(-dt / tau));
    }
    if (have_north) {
        const double yaw = ar_heading_of(ar_qmul(ar_qmul(pf->c, qg), ar_qconj(pf->mount)));
        const double g = pf->north ? 1.0 - exp(-dt / pf->cfg.tau_north_s) : 1.0;
        pf->c = ar_qnorm(ar_qmul(ar_axis_angle(0.0, 0.0, 1.0, g * ar_angle_diff(north_deg, yaw) * FPVOS_AR_DEG), pf->c));
        pf->north = 1;
    }
}

static double fix_time(fpvos_ar_pose_filter *pf, double t_rx, fpvos_ar_vec3 z, fpvos_ar_vec3 v, double speed) {
    const double T = pf->cfg.gps_period_s;
    if (T <= 0.0) return t_rx;
    double ep = t_rx;
    if (pf->ep_ok && t_rx > pf->ep_rx && t_rx - pf->ep_rx < 1.0) {
        double n = floor((t_rx - pf->ep + 0.01) / T);
        if (n < 1.0) n = 1.0;
        const fpvos_ar_vec3 m = ar_vmul(ar_vadd(v, pf->ep_v), 0.5);
        const double ms = hypot(m.x, m.y);
        if (ms > 3.0 && speed > 3.0) {
            const double flown = ((z.x - pf->ep_z.x) * m.x + (z.y - pf->ep_z.y) * m.y) / (ms * ms);
            const double nf = round(flown / T);
            if (nf >= 1.0 && fabs(flown - nf * T) < 0.3 * T && fabs(nf - n) <= 1.0) n = nf;
        }
        ep = pf->ep + n * T + pf->cfg.gps_creep_s;
        if (ep > t_rx) ep = t_rx;
        if (t_rx - ep > T + 0.05) ep = t_rx;
    }
    pf->ep_ok = 1;
    pf->ep = ep;
    pf->ep_rx = t_rx;
    pf->ep_z = z;
    pf->ep_v = v;
    return ep;
}

void fpvos_ar_pose_fix(fpvos_ar_pose_filter *pf, double t_rx, fpvos_ar_vec3 ne, double speed, double course_deg) {
    if (t_rx - pf->cfg.gps_delay_s <= pf->fix_seen_t && pf->nf) return;
    const fpvos_ar_vec3 z = ar_v3(ne.x, ne.y, 0.0);
    const int repeat = pf->nf && z.x == pf->raw_z.x && z.y == pf->raw_z.y &&
                       speed == pf->raw_speed && course_deg == pf->raw_course;
    if (t_rx - pf->cfg.gps_delay_s > pf->fix_seen_t) pf->fix_seen_t = t_rx - pf->cfg.gps_delay_s;
    pf->raw_z = z;
    pf->raw_speed = speed;
    pf->raw_course = course_deg;
    const fpvos_ar_vec3 v = ar_v3(speed * cos(course_deg * FPVOS_AR_DEG), speed * sin(course_deg * FPVOS_AR_DEG), 0.0);
    double t = t_rx - pf->cfg.gps_delay_s;
    if (!repeat) t = fix_time(pf, t_rx, z, v, speed) - pf->cfg.gps_delay_s;
    if (pf->nf && t <= pf->f_t) t = pf->f_t + 1e-3;
    pf->fast_n = speed >= pf->cfg.still_speed ? (pf->fast_n < 1000 ? pf->fast_n + 1 : 1000) : 0;
    pf->far_n = pf->still && pf->hold_n &&
                hypot(z.x - pf->hold_x / pf->hold_n, z.y - pf->hold_y / pf->hold_n) > pf->cfg.still_jump_m
                ? pf->far_n + 1 : 0;
    const int carried = pf->far_n >= 5;
    if (repeat && !carried) return;
    if (carried) {
        pf->far_n = 0;
        pf->still = 0;
        pf->quiet_since = -1.0;
        end_hold(pf);
        pf->last_hold_ok = 0;
        pf->fx_ok = 0;
    }
    update_still(pf, t);
    fpvos_ar_vec3 fp = z, fvel = v;
    if (pf->still) {
        if (!pf->hold_n && pf->last_hold_ok &&
            hypot(z.x - pf->last_hold_x, z.y - pf->last_hold_y) < pf->cfg.still_resume_m) {
            pf->hold_n = 1;
            pf->hold_x = pf->last_hold_x;
            pf->hold_y = pf->last_hold_y;
            pf->hold_t0 = t - pf->cfg.still_lock_s;
        }
        if (pf->hold_t0 < 0.0) pf->hold_t0 = t;
        if (!pf->hold_n || t - pf->hold_t0 < pf->cfg.still_lock_s) {
            pf->hold_n++;
            pf->hold_x += z.x;
            pf->hold_y += z.y;
        } else {
            pf->last_hold_ok = 1;
            pf->last_hold_x = pf->hold_x / pf->hold_n;
            pf->last_hold_y = pf->hold_y / pf->hold_n;
        }
        fp = ar_v3(pf->hold_x / pf->hold_n, pf->hold_y / pf->hold_n, 0.0);
        fvel = ar_v3(0.0, 0.0, 0.0);
        pf->fx = fp;
        pf->fv = ar_v3(0.0, 0.0, 0.0);
        pf->fa = ar_v3(0.0, 0.0, 0.0);
        pf->fx_t = t;
        pf->fx_ok = 1;
    } else {
        const double dt = t - pf->fx_t;
        const fpvos_ar_vec3 pred = ar_vadd(pf->fx, ar_vmul(ar_vadd(pf->fv, v), 0.5 * dt));
        if (!pf->fx_ok || dt > 1.0 || ar_vnorm(ar_vsub(z, pred)) > 20.0) pf->fx = z;
        else if (speed > 2.0) {
            const fpvos_ar_vec3 r = ar_vsub(z, pred), along = ar_vmul(v, 1.0 / speed);
            const double ra = r.x * along.x + r.y * along.y;
            const fpvos_ar_vec3 across = ar_vsub(r, ar_vmul(along, ra));
            pf->fx = ar_vadd(pred, ar_vadd(ar_vmul(across, pf->cfg.gps_alpha), ar_vmul(along, ra * pf->cfg.gps_alpha_along)));
        } else {
            pf->fx = ar_vadd(pred, ar_vmul(ar_vsub(z, pred), pf->cfg.gps_alpha));
        }
        if (pf->fx_ok && dt > 1e-3 && dt < 0.5)
            pf->fa = ar_vadd(pf->fa, ar_vmul(ar_vsub(ar_vmul(ar_vsub(v, pf->fv), 1.0 / dt), pf->fa), pf->cfg.accel_alpha));
        else pf->fa = ar_v3(0.0, 0.0, 0.0);
        pf->fv = v;
        pf->fx_t = t;
        pf->fx_ok = 1;
        fp = pf->fx;
        travel_fix(pf, t, v);
        if (travel_holds(pf, t)) {
            pf->thr_ok = 0;
        } else {
            if (!pf->thr_ok && !fpvos_ar_ekf_north_sure(pf)) course_north(pf, t, v);
            if (!pf->ek.ok) thrust_north(pf, t, v);
            else pf->thr_ok = 0;
        }
    }
    pf->f_t = t;
    if (pf->nf < 2) pf->nf++;
    if (pf->ek.ok && !pf->still) fpvos_ar_ekf_measure(pf, (fpvos_ar_meas){ FPVOS_AR_MEAS_FIX, t, z.x, z.y, v.x, v.y });
    pf->ek_fix_t = t;
    if (fpvos_ar_ekf_draws(pf)) return;
    const double now = pf->asked_t > t ? pf->asked_t : t;
    pf->gx.a_max_s = pf->gy.a_max_s = pf->cfg.accel_s;
    glide_retarget(&pf->gx, fp.x, fvel.x, pf->fa.x, t, now, pf->cfg.ease_s, pf->cfg.extrapolate_s, 5.0);
    glide_retarget(&pf->gy, fp.y, fvel.y, pf->fa.y, t, now, pf->cfg.ease_s, pf->cfg.extrapolate_s, 5.0);
}

void fpvos_ar_pose_height(fpvos_ar_pose_filter *pf, double t_rx, double alt_m, double vario) {
    const double t = t_rx - pf->cfg.fc_delay_s;
    if (pf->nh && t <= pf->h_t) return;
    if (pf->armed) pf->ground_ok = 0;
    else if (pf->still || !pf->ground_ok) {
        pf->ground = pf->ground_ok ? pf->ground + (alt_m - pf->ground) * 0.2 : alt_m;
        pf->ground_ok = 1;
    }
    double a = pf->armed ? alt_m : alt_m - pf->ground;
    if (!pf->armed && pf->still) a = 0.0;
    if (pf->armed && pf->cfg.baro_pitch_m_per_deg > 0.0) {
        const double ex = pf->fc_nose_down - pf->cfg.baro_pitch_deg;
        if (ex > 0.0) a -= pf->cfg.baro_pitch_m_per_deg * ex;
    }
    double h_alt = a, h_rate = vario;
    if (pf->still) {
        if (pf->hold_ht0 < 0.0) pf->hold_ht0 = t;
        if (!pf->hold_hn || t - pf->hold_ht0 < pf->cfg.still_lock_s) {
            pf->hold_hn++;
            pf->hold_alt += a;
        }
        h_alt = pf->hold_alt / pf->hold_hn;
        h_rate = 0.0;
        pf->alt = h_alt;
        pf->alt_rate = pf->alt_acc = 0.0;
    } else {
        const double dt = t - pf->alt_t;
        const int fresh = !pf->alt_ok || dt > 1.0 || dt <= 0.0;
        const double rate0 = pf->alt_rate;
        if (pf->cfg.alt_rate_alpha <= 0.0 || fresh) pf->alt_rate = vario;
        else pf->alt_rate += ((a - pf->alt_raw) / dt - pf->alt_rate) * pf->cfg.alt_rate_alpha;
        if (fresh || pf->cfg.alt_rate_alpha <= 0.0) pf->alt_acc = 0.0;
        else pf->alt_acc += ((pf->alt_rate - rate0) / dt - pf->alt_acc) * pf->cfg.alt_accel_alpha;
        const double pred = pf->alt + pf->alt_rate * (fresh ? 0.0 : dt);
        pf->alt = (fresh || fabs(a - pred) > 10.0) ? a : pred + (a - pred) * pf->cfg.alt_alpha;
        h_alt = pf->alt;
        h_rate = pf->alt_rate;
    }
    pf->alt_raw = a;
    pf->alt_t = t;
    pf->alt_ok = 1;
    pf->h_t = t;
    if (pf->nh < 2) pf->nh++;
    if (pf->ek.ok && !pf->still) fpvos_ar_ekf_measure(pf, (fpvos_ar_meas){ FPVOS_AR_MEAS_HEIGHT, t, a, pf->alt_rate, 0.0, 0.0 });
    if (fpvos_ar_ekf_draws_height(pf)) return;
    pf->gz.a_max_s = pf->cfg.accel_s;
    glide_retarget(&pf->gz, h_alt, h_rate, pf->still ? 0.0 : pf->alt_acc, t,
                   pf->asked_t > t ? pf->asked_t : t, pf->cfg.ease_s, pf->cfg.extrapolate_s, 5.0);
}

fpvos_ar_pose fpvos_ar_pose_at(fpvos_ar_pose_filter *pf, double t) {
    fpvos_ar_pose out;
    memset(&out, 0, sizeof out);
    out.q = ar_qident();
    fpvos_ar_quat qg;
    if (pf->level && gyro_at(pf, t, &qg)) {
        out.q = ar_qnorm(ar_qmul(pf->c, qg));
        out.att = 1;
        out.north = pf->north;
    } else if (pf->a_n > 0 && !fpvos_ar_pose_gyro_live(pf, t)) {
        int hi = 0;
        while (hi < pf->a_n && pf->a[hi].t <= t) hi++;
        if (hi == pf->a_n) {
            if (t - pf->a[pf->a_n - 1].t <= 0.5) { out.q = pf->a[pf->a_n - 1].q; out.att = 1; }
        } else if (hi > 0) {
            const int lo = hi - 1;
            if (pf->a[hi].t - pf->a[lo].t <= 0.5) {
                out.q = ar_qslerp(pf->a[lo].q, pf->a[hi].q, (t - pf->a[lo].t) / (pf->a[hi].t - pf->a[lo].t));
                out.att = 1;
            }
        }
        out.north = out.att && !course_mode(pf);
    }

    if (t > pf->asked_t) pf->asked_t = t;
    if (pf->gx.ok && pf->gz.ok) {
        const double f_base = pf->nf ? pf->f_t : pf->gx.t;
        const double tf = f_base > pf->fix_seen_t ? f_base : pf->fix_seen_t;
        const double th = pf->nh ? pf->h_t : pf->gz.t;
        if (t - tf <= pf->cfg.stale_s && t - th <= pf->cfg.stale_s &&
            pf->gx.t - t <= pf->cfg.extrapolate_s && pf->gz.t - t <= pf->cfg.extrapolate_s) {
            double x, vx, y, vy, alt, vz;
            glide_eval(&pf->gx, t, pf->cfg.ease_s, pf->cfg.extrapolate_s, &x, &vx);
            glide_eval(&pf->gy, t, pf->cfg.ease_s, pf->cfg.extrapolate_s, &y, &vy);
            glide_eval(&pf->gz, t, pf->cfg.ease_s, pf->cfg.extrapolate_s, &alt, &vz);
            out.p = ar_v3(x, y, -alt);
            out.v = ar_v3(vx, vy, -vz);
            out.pos = 1;
            out.still = pf->still;
        }
    }
    return out;
}
