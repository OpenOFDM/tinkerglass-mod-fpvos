/*
 * fpvos_ar_ekf.c — 16-state EKF for AR race gates (fpvos_ar_pose.h).
 *
 * Parts of this file are ported from kestrel-gnd, the receiver of fpvOS (https://github.com/gehee/kestrel-gnd):
 * ar/pose_ekf.cpp.
 * Copyright (C) 2026 gehee and the kestrel-gnd contributors.
 * Those parts are free software under the GNU General Public License, version 3, as published by the Free
 * Software Foundation, and come WITHOUT ANY WARRANTY; see LICENSES/GPL-3.0-only.txt. Changed for this mod
 * since 2027-01-01.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later AND GPL-3.0-only
 */
#include "fpvos_ar_pose.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define EKF_G  9.80665
enum { P0 = 0, V0 = 3, TH = 6, BA = 9, KD = 12, WX = 13, WY = 14, FT = 15, N = 16 };

void fpvos_ar_ekf_reset(fpvos_ar_pose_filter *pf) {
    pf->ek.ok = 0;
    pf->mq_n = 0;
}

void fpvos_ar_ekf_measure(fpvos_ar_pose_filter *pf, fpvos_ar_meas m) {
    int at = pf->mq_n;
    while (at > 0 && pf->mq[at - 1].t > m.t) at--;
    if (pf->mq_n >= FPVOS_AR_MQ_MAX) {
        if (at == 0) return;
        memmove(pf->mq, pf->mq + 1, (size_t)(FPVOS_AR_MQ_MAX - 1) * sizeof pf->mq[0]);
        pf->mq_n = FPVOS_AR_MQ_MAX - 1;
        at--;
    }
    if (at < pf->mq_n) {
        memmove(pf->mq + at + 1, pf->mq + at, (size_t)(pf->mq_n - at) * sizeof pf->mq[0]);
    }
    pf->mq[at] = m;
    pf->mq_n++;
}

void fpvos_ar_ekf_start(fpvos_ar_pose_filter *pf, double t) {
    memset(&pf->ek, 0, sizeof pf->ek);
    pf->ek.ok = 1;
    pf->ek.t = t;
    pf->ek.p = ar_v3(pf->fx.x, pf->fx.y, -pf->alt);
    pf->ek.v = ar_v3(pf->fv.x, pf->fv.y, -pf->alt_rate);
    pf->ek.k = pf->cfg.thrust_drag;
    pf->ek.f = EKF_G;
    for (int i = 0; i < 3; i++) {
        const double sp = i < 2 ? 1.0 : 0.5;
        const double sb = pf->cfg.ekf_accel ? 0.3 : 1.0;
        pf->ek.P[P0 + i][P0 + i] = sp * sp;
        pf->ek.P[V0 + i][V0 + i] = 1.0;
        pf->ek.P[BA + i][BA + i] = sb * sb;
    }
    const double sl = 2.0 * FPVOS_AR_DEG;
    const double sn = pf->cfg.ekf_north_sd_deg * FPVOS_AR_DEG;
    pf->ek.P[TH][TH] = sl * sl;
    pf->ek.P[TH + 1][TH + 1] = sl * sl;
    pf->ek.P[TH + 2][TH + 2] = sn * sn;
    pf->ek.P[KD][KD] = 0.15 * 0.15;
    pf->ek.P[WX][WX] = 16.0;
    pf->ek.P[WY][WY] = 16.0;
    pf->ek.P[FT][FT] = 9.0;
    pf->mq_n = 0;
}

static void ekf_fuse(fpvos_ar_pose_filter *pf, const double h[N], double innov, double r) {
    double ph[N], s = r;
    for (int i = 0; i < N; i++) {
        double sum = 0.0;
        for (int j = 0; j < N; j++) sum += pf->ek.P[i][j] * h[j];
        ph[i] = sum;
        s += h[i] * sum;
    }
    if (s <= 0.0) return;
    double k[N];
    for (int i = 0; i < N; i++) k[i] = ph[i] / s;
    for (int i = 0; i < N; i++)
        for (int j = 0; j < N; j++) pf->ek.P[i][j] -= k[i] * ph[j];
    for (int i = 0; i < N; i++)
        for (int j = i + 1; j < N; j++)
            pf->ek.P[i][j] = pf->ek.P[j][i] = 0.5 * (pf->ek.P[i][j] + pf->ek.P[j][i]);

    pf->ek.p.x += k[P0] * innov;
    pf->ek.p.y += k[P0 + 1] * innov;
    pf->ek.p.z += k[P0 + 2] * innov;
    pf->ek.v.x += k[V0] * innov;
    pf->ek.v.y += k[V0 + 1] * innov;
    pf->ek.v.z += k[V0 + 2] * innov;
    for (int i = 0; i < 3; i++) {
        pf->ek.th[i] += k[TH + i] * innov;
        pf->ek.ba[i] += k[BA + i] * innov;
    }
    double nk = pf->ek.k + k[KD] * innov;
    if (nk < 0.05) nk = 0.05;
    if (nk > 1.5) nk = 1.5;
    pf->ek.k = nk;
    pf->ek.wx += k[WX] * innov;
    pf->ek.wy += k[WY] * innov;
    double nf = pf->ek.f + k[FT] * innov;
    if (nf < 0.0) nf = 0.0;
    if (nf > 80.0) nf = 80.0;
    pf->ek.f = nf;
}

static void ekf_fold(fpvos_ar_pose_filter *pf) {
    if (pf->ek.th[0] == 0.0 && pf->ek.th[1] == 0.0 && pf->ek.th[2] == 0.0) return;
    pf->c = ar_qnorm(ar_qmul(ar_qexp(pf->ek.th), pf->c));
    if (pf->course_ok) pf->north_turned += pf->ek.th[2];
    pf->ek.th[0] = pf->ek.th[1] = pf->ek.th[2] = 0.0;
}

static void ekf_motion(const fpvos_ar_pose_filter *pf, const fpvos_ar_gyro_pt *a, const fpvos_ar_gyro_pt *b,
                       fpvos_ar_vec3 v, int flying, fpvos_ar_vec3 *dv, double F[N][N]) {
    const double dt = b->t - a->t;
    const fpvos_ar_quat wc = ar_qmul(pf->c, ar_qslerp(a->q, b->q, 0.5));
    const int accel = pf->cfg.ekf_accel && a->has_u && b->has_u;
    if (accel) {
        const fpvos_ar_vec3 du = ar_rotate(pf->c, ar_vsub(b->u, a->u));
        double m[9];
        ar_qmat(wc, m);
        const fpvos_ar_vec3 bias = ar_v3(
            m[0] * pf->ek.ba[0] + m[1] * pf->ek.ba[1] + m[2] * pf->ek.ba[2],
            m[3] * pf->ek.ba[0] + m[4] * pf->ek.ba[1] + m[5] * pf->ek.ba[2],
            m[6] * pf->ek.ba[0] + m[7] * pf->ek.ba[1] + m[8] * pf->ek.ba[2]);
        *dv = ar_vadd(ar_vsub(du, ar_vmul(bias, dt)), ar_v3(0.0, 0.0, EKF_G * dt));
        if (F) {
            F[V0][TH + 1] += du.z;     F[V0][TH + 2] -= du.y;
            F[V0 + 1][TH] -= du.z;     F[V0 + 1][TH + 2] += du.x;
            F[V0 + 2][TH] += du.y;     F[V0 + 2][TH + 1] -= du.x;
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 3; j++) F[V0 + i][BA + j] -= m[i * 3 + j] * dt;
        }
        return;
    }
    if (!flying) {
        *dv = ar_v3(0.0, 0.0, 0.0);
        return;
    }
    const fpvos_ar_vec3 up = ar_rotate(ar_qmul(wc, ar_qconj(pf->mount)), ar_v3(0.0, 0.0, -1.0));
    const double f = pf->ek.f, k = pf->ek.k;
    *dv = ar_v3((f * up.x - k * (v.x - pf->ek.wx) + pf->ek.ba[0]) * dt,
                (f * up.y - k * (v.y - pf->ek.wy) + pf->ek.ba[1]) * dt,
                (f * up.z + EKF_G - k * v.z + pf->ek.ba[2]) * dt);
    if (F) {
        for (int i = 0; i < 3; i++) F[V0 + i][BA + i] += dt;
        F[V0][TH + 1] += f * up.z * dt;     F[V0][TH + 2] -= f * up.y * dt;
        F[V0 + 1][TH] -= f * up.z * dt;     F[V0 + 1][TH + 2] += f * up.x * dt;
        F[V0 + 2][TH] += f * up.y * dt;     F[V0 + 2][TH + 1] -= f * up.x * dt;
        F[V0][FT] += up.x * dt;
        F[V0 + 1][FT] += up.y * dt;
        F[V0 + 2][FT] += up.z * dt;
        for (int i = 0; i < 3; i++) F[V0 + i][V0 + i] -= k * dt;
        F[V0][KD] -= (v.x - pf->ek.wx) * dt;
        F[V0 + 1][KD] -= (v.y - pf->ek.wy) * dt;
        F[V0 + 2][KD] -= v.z * dt;
        F[V0][WX] += k * dt;
        F[V0 + 1][WY] += k * dt;
    }
}

static void ekf_step(fpvos_ar_pose_filter *pf, const fpvos_ar_gyro_pt *a, const fpvos_ar_gyro_pt *b) {
    const double dt = b->t - a->t;
    if (dt <= 0.0) return;
    const int gap = dt > 0.25;
    const int flying = pf->armed && !gap;
    double F[N][N], T[N][N];
    for (int i = 0; i < N; i++)
        for (int j = 0; j < N; j++) F[i][j] = (i == j) ? 1.0 : 0.0;
    for (int i = 0; i < 3; i++) F[P0 + i][V0 + i] = dt;
    fpvos_ar_vec3 dv = ar_v3(0.0, 0.0, 0.0);
    const int accel = pf->cfg.ekf_accel && a->has_u && b->has_u && !gap;
    if (!gap) ekf_motion(pf, a, b, pf->ek.v, flying, &dv, F);
    pf->ek.p = ar_vadd(pf->ek.p, ar_vadd(ar_vmul(pf->ek.v, dt), ar_vmul(dv, 0.5 * dt)));
    pf->ek.v = ar_vadd(pf->ek.v, dv);

    for (int i = 0; i < N; i++)
        for (int j = 0; j < N; j++) {
            double s = 0.0;
            for (int k = 0; k < N; k++) s += F[i][k] * pf->ek.P[k][j];
            T[i][j] = s;
        }
    for (int i = 0; i < N; i++)
        for (int j = 0; j < N; j++) {
            double s = 0.0;
            for (int k = 0; k < N; k++) s += T[i][k] * F[j][k];
            pf->ek.P[i][j] = s;
        }

    const double qa = accel ? pf->cfg.ekf_q_accel : flying ? pf->cfg.ekf_q_model : pf->cfg.ekf_q_coast;
    pf->ek.P[V0][V0] += qa * qa * dt;
    pf->ek.P[V0 + 1][V0 + 1] += qa * qa * dt;
    pf->ek.P[V0 + 2][V0 + 2] += qa * qa * dt;
    const double qth = (pf->stand_in ? pf->cfg.stand_q_level_dps : 0.02) * FPVOS_AR_DEG;
    pf->ek.P[TH][TH] += qth * qth * dt;
    pf->ek.P[TH + 1][TH + 1] += qth * qth * dt;
    const double qn = (pf->stand_in ? pf->cfg.stand_q_north_dps : pf->cfg.ekf_q_north_dps) * FPVOS_AR_DEG;
    pf->ek.P[TH + 2][TH + 2] += qn * qn * dt;
    const double qba = accel ? 0.005 : flying ? pf->cfg.ekf_q_push : 0.0;
    for (int i = 0; i < 3; i++) pf->ek.P[BA + i][BA + i] += qba * qba * dt;
    pf->ek.P[KD][KD] += 0.002 * 0.002 * dt;
    pf->ek.P[WX][WX] += pf->cfg.ekf_q_wind * pf->cfg.ekf_q_wind * dt;
    pf->ek.P[WY][WY] += pf->cfg.ekf_q_wind * pf->cfg.ekf_q_wind * dt;
    pf->ek.P[FT][FT] += pf->cfg.ekf_q_thrust * pf->cfg.ekf_q_thrust * dt;
    pf->ek.t = b->t;
}

static void ekf_measurements(fpvos_ar_pose_filter *pf) {
    int n = 0;
    while (n < pf->mq_n && pf->mq[n].t <= pf->ek.t + 1e-6) {
        const fpvos_ar_meas *m = &pf->mq[n++];
        if (pf->still || pf->ek.t - m->t > 0.5) continue;
        const double age = pf->ek.t - m->t;
        double h[N];
        if (m->kind == FPVOS_AR_MEAS_FIX) {
            const double z[4] = { m->a + m->c * age, m->b + m->d * age, m->c, m->d };
            const int at[4] = { P0, P0 + 1, V0, V0 + 1 };
            const double off = hypot(z[0] - pf->ek.p.x, z[1] - pf->ek.p.y);
            const double psum = pf->ek.P[P0][P0] + pf->ek.P[P0 + 1][P0 + 1];
            if (off > 8.0 + 3.0 * sqrt(psum > 0.0 ? psum : 0.0)) {
                if (++pf->ek.far > 5) {
                    pf->ek.p.x = z[0]; pf->ek.p.y = z[1];
                    pf->ek.v.x = z[2]; pf->ek.v.y = z[3];
                    pf->ek.far = 0;
                }
                continue;
            }
            pf->ek.far = 0;
            for (int e = 0; e < 4; e++) {
                memset(h, 0, sizeof h);
                h[at[e]] = 1.0;
                const double sd = e < 2 ? pf->cfg.ekf_gps_pos_m : pf->cfg.ekf_gps_vel;
                double *x = e == 0 ? &pf->ek.p.x : e == 1 ? &pf->ek.p.y : e == 2 ? &pf->ek.v.x : &pf->ek.v.y;
                const double innov = z[e] - *x;
                const double s2 = pf->ek.P[at[e]][at[e]] + sd * sd;
                if (innov * innov > pf->cfg.ekf_gate * pf->cfg.ekf_gate * s2) {
                    *x = z[e];
                    for (int j = 0; j < N; j++) pf->ek.P[at[e]][j] = pf->ek.P[j][at[e]] = 0.0;
                    pf->ek.P[at[e]][at[e]] = sd * sd;
                    continue;
                }
                ekf_fuse(pf, h, innov, sd * sd);
            }
        } else if (m->kind == FPVOS_AR_MEAS_HEIGHT) {
            memset(h, 0, sizeof h);
            h[P0 + 2] = 1.0;
            ekf_fuse(pf, h, -(m->a + m->b * age) - pf->ek.p.z, pf->cfg.ekf_baro_m * pf->cfg.ekf_baro_m);
        }
    }
    if (n > 0) {
        if (n < pf->mq_n) memmove(pf->mq, pf->mq + n, (size_t)(pf->mq_n - n) * sizeof pf->mq[0]);
        pf->mq_n -= n;
    }
    ekf_fold(pf);
}

void fpvos_ar_ekf_advance(fpvos_ar_pose_filter *pf, double th) {
    if (!pf->ek.ok || pf->g_n < 2) return;
    int idx = 0;
    while (idx < pf->g_n && pf->g[idx].t <= pf->ek.t) idx++;
    if (idx == 0) {
        if (pf->g[0].t - pf->ek.t > 1.0) { fpvos_ar_ekf_reset(pf); return; }
        fpvos_ar_gyro_pt a = pf->g[0];
        a.t = pf->ek.t;
        ekf_step(pf, &a, &pf->g[0]);
        idx = 1;
    }
    for (; idx < pf->g_n; idx++) {
        const fpvos_ar_gyro_pt *a = &pf->g[idx - 1];
        const fpvos_ar_gyro_pt *b = &pf->g[idx];
        const int last = b->t > th;
        if (last && th <= pf->ek.t) break;
        fpvos_ar_gyro_pt a0 = *a, b0 = *b;
        const double span = b->t - a->t;
        if (a0.t < pf->ek.t && span > 0.0) {
            const double f = (pf->ek.t - a->t) / span;
            a0.q = ar_qslerp(a->q, b->q, f);
            if (a->has_u && b->has_u) a0.u = ar_vlerp(a->u, b->u, f);
            a0.t = pf->ek.t;
        }
        if (last && span > 0.0) {
            const double f = (th - a->t) / span;
            b0.q = ar_qslerp(a->q, b->q, f);
            if (a->has_u && b->has_u) b0.u = ar_vlerp(a->u, b->u, f);
            b0.t = th;
        }
        ekf_step(pf, &a0, &b0);
        if (pf->still) {
            pf->ek.p = ar_v3(pf->fx.x, pf->fx.y, -pf->alt);
            pf->ek.v = ar_v3(0.0, 0.0, 0.0);
            pf->ek.f = EKF_G;
            if (!pf->cfg.ekf_accel) pf->ek.ba[0] = pf->ek.ba[1] = pf->ek.ba[2] = 0.0;
            for (int i = 0; i < 6; i++) {
                for (int j = 0; j < N; j++) pf->ek.P[i][j] = pf->ek.P[j][i] = 0.0;
                pf->ek.P[i][i] = i < 3 ? 0.04 : 0.01;
            }
        }
        ekf_measurements(pf);
        if (last) break;
    }
}

void fpvos_ar_ekf_level(fpvos_ar_pose_filter *pf, double rx, double ry, double sd_deg) {
    if (!pf->ek.ok) return;
    double h[N];
    const double r = sd_deg * FPVOS_AR_DEG * sd_deg * FPVOS_AR_DEG;
    memset(h, 0, sizeof h);
    h[TH] = 1.0;
    ekf_fuse(pf, h, rx - pf->ek.th[0], r);
    memset(h, 0, sizeof h);
    h[TH + 1] = 1.0;
    ekf_fuse(pf, h, ry - pf->ek.th[1], r);
    ekf_fold(pf);
}

int fpvos_ar_ekf_north_sure(const fpvos_ar_pose_filter *pf) {
    return pf->ek.ok && pf->ek.P[TH + 2][TH + 2] >= 0.0 &&
           sqrt(pf->ek.P[TH + 2][TH + 2]) < pf->cfg.ekf_north_sure_deg * FPVOS_AR_DEG;
}

void fpvos_ar_ekf_north_reset(fpvos_ar_pose_filter *pf) {
    if (!pf->ek.ok) return;
    for (int j = 0; j < N; j++) pf->ek.P[TH + 2][j] = pf->ek.P[j][TH + 2] = 0.0;
    const double sd = pf->cfg.ekf_north_sd_deg * FPVOS_AR_DEG;
    pf->ek.P[TH + 2][TH + 2] = sd * sd;
}

int fpvos_ar_ekf_predict(const fpvos_ar_pose_filter *pf, double t, fpvos_ar_vec3 *p, fpvos_ar_vec3 *v, fpvos_ar_vec3 *acc) {
    if (!pf->ek.ok || pf->g_n < 2) return 0;
    fpvos_ar_vec3 pp = pf->ek.p, vv = pf->ek.v, aa = ar_v3(0.0, 0.0, 0.0);
    double tt = pf->ek.t;
    int idx = 0;
    while (idx < pf->g_n && pf->g[idx].t <= tt) idx++;
    if (idx == 0) idx = 1;
    for (; idx < pf->g_n && tt < t; idx++) {
        fpvos_ar_gyro_pt a = pf->g[idx - 1];
        const fpvos_ar_gyro_pt *b = &pf->g[idx];
        if (b->t - a.t > 0.25) { tt = b->t; continue; }
        if (a.t < tt) {
            const double f = (tt - a.t) / (b->t - a.t);
            a.q = ar_qslerp(a.q, b->q, f);
            if (a.has_u && b->has_u) a.u = ar_vlerp(a.u, b->u, f);
            a.t = tt;
        }
        const double dt = b->t - a.t;
        if (dt <= 0.0) continue;
        fpvos_ar_vec3 dv;
        ekf_motion(pf, &a, b, vv, pf->armed, &dv, NULL);
        aa = ar_vmul(dv, 1.0 / dt);
        const double use = dt < (t - tt) ? dt : (t - tt);
        pp = ar_vadd(pp, ar_vadd(ar_vmul(vv, use), ar_vmul(aa, 0.5 * use * use)));
        vv = ar_vadd(vv, ar_vmul(aa, use));
        tt += use;
    }
    if (t > tt) {
        double d = t - tt;
        if (d > 0.1) d = 0.1;
        pp = ar_vadd(pp, ar_vadd(ar_vmul(vv, d), ar_vmul(aa, 0.5 * d * d)));
        vv = ar_vadd(vv, ar_vmul(aa, d));
    }
    *p = pp;
    *v = vv;
    *acc = aa;
    return 1;
}

void fpvos_ar_pose_ekf_debug(const fpvos_ar_pose_filter *pf, char *buf, size_t cap) {
    if (!pf->ek.ok) { snprintf(buf, cap, "off"); return; }
    snprintf(buf, cap, "drag %.2f wind %+.1f %+.1f thrust %.1f push %+.2f %+.2f %+.2f sd: north %.1f level %.1f %.1f deg, place %.2f m",
             pf->ek.k, pf->ek.wx, pf->ek.wy, pf->ek.f, pf->ek.ba[0], pf->ek.ba[1], pf->ek.ba[2],
             sqrt(pf->ek.P[TH + 2][TH + 2] > 0 ? pf->ek.P[TH + 2][TH + 2] : 0) / FPVOS_AR_DEG,
             sqrt(pf->ek.P[TH][TH] > 0 ? pf->ek.P[TH][TH] : 0) / FPVOS_AR_DEG,
             sqrt(pf->ek.P[TH + 1][TH + 1] > 0 ? pf->ek.P[TH + 1][TH + 1] : 0) / FPVOS_AR_DEG,
             sqrt((pf->ek.P[P0][P0] + pf->ek.P[P0 + 1][P0 + 1]) > 0 ? (pf->ek.P[P0][P0] + pf->ek.P[P0 + 1][P0 + 1]) : 0));
}
