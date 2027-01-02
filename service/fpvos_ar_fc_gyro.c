/*
 * fpvos_ar_fc_gyro.c — the flight controller's gyro in place of the camera's, and the camera's place on the quad (fpvos_ar_fc_gyro.h).
 *
 * Parts of this file are ported from kestrel-gnd, the receiver of fpvOS (https://github.com/gehee/kestrel-gnd):
 * ar/fc_gyro.cpp, ar/calib.cpp.
 * Copyright (C) 2026 gehee and the kestrel-gnd contributors.
 * Those parts are free software under the GNU General Public License, version 3, as published by the Free
 * Software Foundation, and come WITHOUT ANY WARRANTY; see LICENSES/GPL-3.0-only.txt. Changed for this mod
 * since 2027-01-02.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later AND GPL-3.0-only
 */
#include "fpvos_ar_fc_gyro.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define KEEP_S         4.0
#define BIAS_BLOCK     40   /* answers: under a second */
#define BIAS_MAX_DPS   5.0  /* a gyro's own offset is less than this */
#define BIAS_NOISE_DPS 0.6  /* still: spread less than this about their mean */
#define MIN_TURN       (1.0 * FPVOS_AR_DEG) /* less says nothing of the mount */
#define MIN_USED       40

/* ---- the gyro ---- */

void fpvos_ar_fcg_init(fpvos_ar_fc_gyro *g, fpvos_ar_quat mount) {
    memset(g, 0, sizeof *g);
    g->mount = mount;
}

void fpvos_ar_fcg_add(fpvos_ar_fc_gyro *g, double t, const int16_t gyro[3]) {
    if (!isfinite(t)) return;
    t -= FPVOS_AR_FCG_LATE_S;
    if (g->n > 0 && t <= g->s[g->n - 1].t) {
        if (g->s[g->n - 1].t - t < 0.5) return; /* a repeat, or late */
        g->n = 0;                               /* the clock started over */
        g->losses++;
    }
    /* forward-left-up as sent, to forward-right-down */
    const double k = FPVOS_AR_DEG / FPVOS_AR_FCG_PER_DPS;
    const fpvos_ar_vec3 raw = ar_v3(gyro[0] * k, -gyro[1] * k, -gyro[2] * k);
    g->sum = ar_vadd(g->sum, raw);
    g->sq += ar_vdot(raw, raw);
    if (++g->bn >= BIAS_BLOCK) { /* still: the mean of a block that hardly varies is the offset */
        const fpvos_ar_vec3 m = ar_vmul(g->sum, 1.0 / g->bn);
        const double var = g->sq / g->bn - ar_vdot(m, m);
        if (ar_vnorm(m) < BIAS_MAX_DPS * FPVOS_AR_DEG && sqrt(var > 0.0 ? var : 0.0) < BIAS_NOISE_DPS * FPVOS_AR_DEG) g->bias = m;
        g->sum = ar_v3(0.0, 0.0, 0.0);
        g->sq = 0.0;
        g->bn = 0;
    }
    const fpvos_ar_vec3 w = ar_vsub(raw, g->bias);
    fpvos_ar_quat q = ar_qident();
    if (g->n > 0) {
        const fpvos_ar_fcg_pt *l = &g->s[g->n - 1];
        const double dt = t - l->t;
        q = l->q;
        if (dt > FPVOS_AR_FCG_GAP_S) {
            g->losses++;
        } else {
            const fpvos_ar_vec3 m = ar_vmul(ar_vadd(l->w, w), 0.5 * dt);
            const double r[3] = { m.x, m.y, m.z };
            q = ar_qnorm(ar_qmul(q, ar_qexp(r)));
        }
    }
    if (g->n >= FPVOS_AR_FCG_MAX) { /* the old ones, and room for more than one */
        int drop = FPVOS_AR_FCG_MAX / 4;
        while (drop < g->n - 1 && g->s[drop].t < t - KEEP_S) drop++;
        memmove(g->s, g->s + drop, (size_t)(g->n - drop) * sizeof g->s[0]);
        g->n -= drop;
    }
    g->s[g->n++] = (fpvos_ar_fcg_pt){ t, q, w, g->losses };
}

double fpvos_ar_fcg_newest(const fpvos_ar_fc_gyro *g) { return g->n > 0 ? g->s[g->n - 1].t : -1e9; }

/* The last answer not after t; -1: none */
static int before(const fpvos_ar_fc_gyro *g, double t) {
    int lo = 0, hi = g->n;
    while (lo < hi) {
        const int mid = (lo + hi) / 2;
        if (g->s[mid].t <= t) lo = mid + 1;
        else hi = mid;
    }
    return lo - 1;
}

static int airframe_at(const fpvos_ar_fc_gyro *g, double t, fpvos_ar_quat *q) {
    const int i = before(g, t);
    if (i < 0) return 0;
    const fpvos_ar_fcg_pt *a = &g->s[i];
    if (i == g->n - 1) {
        if (t - a->t > FPVOS_AR_FCG_AHEAD_S) return 0;
        const fpvos_ar_vec3 m = ar_vmul(a->w, t - a->t);
        const double r[3] = { m.x, m.y, m.z };
        *q = ar_qnorm(ar_qmul(a->q, ar_qexp(r)));
        return 1;
    }
    const fpvos_ar_fcg_pt *b = a + 1;
    if (b->t - a->t > FPVOS_AR_FCG_GAP_S) return 0;
    *q = ar_qslerp(a->q, b->q, (t - a->t) / (b->t - a->t));
    return 1;
}

int fpvos_ar_fcg_camera_at(const fpvos_ar_fc_gyro *g, double t, fpvos_ar_quat *q) {
    fpvos_ar_quat b;
    if (!airframe_at(g, t, &b)) return 0;
    *q = ar_qnorm(ar_qmul(b, g->mount));
    return 1;
}

int fpvos_ar_fcg_turn(const fpvos_ar_fc_gyro *g, double t1, double t2, fpvos_ar_quat *q) {
    fpvos_ar_quat a, b;
    if (!airframe_at(g, t1, &a) || !airframe_at(g, t2, &b)) return 0;
    if (g->s[before(g, t1)].losses != g->s[before(g, t2)].losses) return 0;
    *q = ar_qnorm(ar_qmul(ar_qconj(a), b));
    return 1;
}

/* ---- the camera's place on the quad ---- */

static fpvos_ar_vec3 rotvec(fpvos_ar_quat q) {
    double r[3];
    ar_qlog(q, r);
    return ar_v3(r[0], r[1], r[2]);
}

/* As the picture would have it through a lens `wide` degrees wide: a turn about the camera's x or y is seen as many times too large as the
 * lens is taken too wide */
static fpvos_ar_vec3 seen_through(const fpvos_ar_mount_pair *p, double wide) {
    const double k = wide / p->hfov;
    return ar_v3(p->cam.x * k, p->cam.y * k, p->cam.z);
}

/* The turn that takes each picture's to its airframe's best (Davenport's q method: the largest eigenvector of a symmetric 4x4, by repeated
 * squaring from a shift that makes it the largest) */
static int best_turn(const fpvos_ar_mount_pair *p, int n, double wide, fpvos_ar_quat *out) {
    double m[3][3] = { { 0 } }, scale = 0.0;
    for (int i = 0; i < n; i++) {
        const fpvos_ar_vec3 x = seen_through(&p[i], wide), y = p[i].body;
        const double xv[3] = { x.x, x.y, x.z }, yv[3] = { y.x, y.y, y.z };
        for (int r = 0; r < 3; r++)
            for (int c = 0; c < 3; c++) m[r][c] += yv[r] * xv[c];
        scale += ar_vnorm(x) * ar_vnorm(y);
    }
    if (!(scale > 0.0)) return 0;
    const double tr = m[0][0] + m[1][1] + m[2][2];
    const double z[3] = { m[2][1] - m[1][2], m[0][2] - m[2][0], m[1][0] - m[0][1] };
    double k[4][4];
    k[0][0] = tr;
    for (int i = 0; i < 3; i++) {
        k[0][i + 1] = k[i + 1][0] = z[i];
        for (int j = 0; j < 3; j++) k[i + 1][j + 1] = m[i][j] + m[j][i] - (i == j ? tr : 0.0);
    }
    for (int i = 0; i < 4; i++) k[i][i] += 2.0 * scale;
    for (int round = 0; round < 24; round++) {
        double s[4][4], big = 0.0;
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 4; j++) {
                s[i][j] = 0.0;
                for (int l = 0; l < 4; l++) s[i][j] += k[i][l] * k[l][j];
                if (fabs(s[i][j]) > big) big = fabs(s[i][j]);
            }
        if (!(big > 0.0)) return 0;
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 4; j++) k[i][j] = s[i][j] / big;
    }
    int c = 0;
    for (int i = 1; i < 4; i++) if (k[i][i] > k[c][c]) c = i;
    const fpvos_ar_quat q = { k[0][c], k[1][c], k[2][c], k[3][c] };
    if (!(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z > 1e-18)) return 0;
    *out = ar_qnorm(q);
    return 1;
}

static int cmp(const void *a, const void *b) {
    const double x = *(const double *)a, y = *(const double *)b;
    return (x > y) - (x < y);
}

int fpvos_ar_mount_sane(double tilt_deg, double yaw_deg, double roll_deg) {
    return tilt_deg > -30.0 && tilt_deg < 80.0 && fabs(yaw_deg) < 20.0 && fabs(roll_deg) < 20.0;
}

/* The mount and, with it, about how wide the lens is, found in turn; then without the pairs that do not fit */
static int solve(fpvos_ar_mount_learn *m) {
    int n = m->n;
    m->ok = 0;
    m->sd_deg = 99.0;
    if (n < FPVOS_AR_MOUNT_MIN_PAIRS) return 0;
    fpvos_ar_mount_pair *p = m->good;
    memcpy(p, m->p, (size_t)n * sizeof *p);
    double wide = p[n - 1].hfov, s2 = 0.0;
    fpvos_ar_quat q = ar_qident();
    for (int round = 0; round < 12; round++) {
        if (n < FPVOS_AR_MOUNT_MIN_PAIRS / 2 || !best_turn(p, n, wide, &q)) return 0;
        /* both have their noise: the ratio of their sizes, not either fitted to the other */
        double gg = 0.0, vv = 0.0;
        for (int i = 0; i < n; i++) {
            const fpvos_ar_vec3 g = ar_rotate(ar_qconj(q), p[i].body), v = seen_through(&p[i], wide);
            gg += g.x * g.x + g.y * g.y;
            vv += v.x * v.x + v.y * v.y;
        }
        if (!(vv > 0.0) || !(gg > 0.0)) return 0;
        wide *= sqrt(gg / vv);
        if (!(wide > 60.0 && wide < 200.0)) return 0;
        if (round < 8) continue; /* settled first */
        for (int i = 0; i < n; i++)
            m->e[i] = m->sorted[i] = ar_vnorm(ar_vsub(p[i].body, ar_rotate(q, seen_through(&p[i], wide)))) / ar_vnorm(p[i].body);
        qsort(m->sorted, (size_t)n, sizeof m->sorted[0], cmp);
        const double most = 3.0 * m->sorted[n / 2];
        int kept = 0;
        s2 = 0.0;
        for (int i = 0; i < n; i++) {
            if (m->e[i] > most) continue;
            const fpvos_ar_vec3 r = ar_vsub(p[i].body, ar_rotate(q, seen_through(&p[i], wide)));
            s2 += ar_vdot(r, r) / 3.0;
            p[kept++] = p[i];
        }
        const int all = kept == n;
        n = kept;
        if (all) break;
    }
    if (n < 1) return 0;
    s2 /= n;
    /* How well it is known about the axis the turns say least of: turns about one axis only leave the mount free to turn about that one */
    double c[3][3] = { { 0 } };
    for (int i = 0; i < n; i++) {
        const double v[3] = { p[i].body.x, p[i].body.y, p[i].body.z };
        for (int r = 0; r < 3; r++) for (int k = 0; k < 3; k++) c[r][k] += v[r] * v[k];
    }
    const double tr = c[0][0] + c[1][1] + c[2][2];
    fpvos_ar_vec3 v = ar_v3(0.6, 0.5, 0.62);
    double big = 0.0;
    for (int i = 0; i < 60; i++) {
        const fpvos_ar_vec3 w = ar_v3(c[0][0] * v.x + c[0][1] * v.y + c[0][2] * v.z, c[1][0] * v.x + c[1][1] * v.y + c[1][2] * v.z,
                                      c[2][0] * v.x + c[2][1] * v.y + c[2][2] * v.z);
        big = ar_vnorm(w);
        if (!(big > 0.0)) return 0;
        v = ar_vmul(w, 1.0 / big);
    }
    m->sd_deg = 2.0 * sqrt(s2 / (tr - big > 1e-12 ? tr - big : 1e-12)) / FPVOS_AR_DEG; /* (twice: neighbouring pairs err alike) */
    double r[9];
    ar_qmat(ar_qmul(q, ar_qconj(ar_camera_mount(0.0))), r);
    m->yaw_deg = atan2(r[3], r[0]) / FPVOS_AR_DEG;
    m->tilt_deg = asin(r[6] < -1.0 ? 1.0 : r[6] > 1.0 ? -1.0 : -r[6]) / FPVOS_AR_DEG;
    m->roll_deg = atan2(r[7], r[8]) / FPVOS_AR_DEG;
    m->hfov_deg = wide;
    m->ok = m->sd_deg < FPVOS_AR_MOUNT_SD_DEG && fpvos_ar_mount_sane(m->tilt_deg, m->yaw_deg, m->roll_deg);
    return m->ok;
}

void fpvos_ar_mount_init(fpvos_ar_mount_learn *m) {
    memset(m, 0, sizeof *m);
    m->sd_deg = 99.0;
    m->solved_t = -1e9;
}

int fpvos_ar_mount_seen(fpvos_ar_mount_learn *m, double t, fpvos_ar_quat airframe, fpvos_ar_quat seen, int used, double hfov_deg) {
    if (used < MIN_USED || !(hfov_deg > 60.0 && hfov_deg < 200.0)) return 0;
    const fpvos_ar_mount_pair p = { rotvec(seen), rotvec(airframe), hfov_deg };
    if (!(ar_vnorm(p.cam) > MIN_TURN && ar_vnorm(p.body) > MIN_TURN && ar_vnorm(p.body) < 1.0)) return 0;
    if (m->n >= FPVOS_AR_MOUNT_PAIRS) {
        const int drop = FPVOS_AR_MOUNT_PAIRS / 4;
        memmove(m->p, m->p + drop, (size_t)(m->n - drop) * sizeof m->p[0]);
        m->n -= drop;
    }
    m->p[m->n++] = p;
    if (t >= m->solved_t && t - m->solved_t < 1.0) return 0;
    m->solved_t = t;
    return solve(m);
}