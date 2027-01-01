/*
 * fpvos_ar_flow.c — 4-level Lucas-Kanade optical flow and gyro-aided travel direction fit (fpvos_ar_flow.h).
 *
 * Parts of this file are ported from kestrel-gnd, the receiver of fpvOS (https://github.com/gehee/kestrel-gnd):
 * ar/flow.cpp.
 * Copyright (C) 2026 gehee and the kestrel-gnd contributors.
 * Those parts are free software under the GNU General Public License, version 3, as published by the Free
 * Software Foundation, and come WITHOUT ANY WARRANTY; see LICENSES/GPL-3.0-only.txt. Changed for this mod
 * since 2027-01-01.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later AND GPL-3.0-only
 */
#include "fpvos_ar_flow.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

static inline float px_at(const float *px, int w, int h, int x, int y) {
    if (x < 0) x = 0; else if (x >= w) x = w - 1;
    if (y < 0) y = 0; else if (y >= h) y = h - 1;
    return px[(size_t)y * (size_t)w + (size_t)x];
}

static inline float px_sample(const float *px, int w, int h, float x, float y) {
    if (x < 0.0f) x = 0.0f;
    if (y < 0.0f) y = 0.0f;
    if (x > (float)w - 1.001f) x = (float)w - 1.001f;
    if (y > (float)h - 1.001f) y = (float)h - 1.001f;
    const int x0 = (int)x, y0 = (int)y;
    const float fx = x - (float)x0, fy = y - (float)y0;
    const float *p = px + (size_t)y0 * (size_t)w + (size_t)x0;
    return (p[0] * (1.0f - fx) + p[1] * fx) * (1.0f - fy) +
           (p[w] * (1.0f - fx) + p[w + 1] * fx) * fy;
}

static fpvos_ar_vec3 lens_bearing(const fpvos_ar_lens *lens, double u, double v) {
    const double dx = u - lens->cx, dy = v - lens->cy, r = sqrt(dx * dx + dy * dy);
    if (lens->kind == FPVOS_AR_LENS_PINHOLE) {
        const double n = sqrt(r * r + lens->f * lens->f);
        return ar_v3(dx / n, dy / n, lens->f / n);
    }
    const double th = r / lens->f;
    const double s = r > 1e-9 ? sin(th) / r : 1.0 / lens->f;
    return ar_v3(dx * s, dy * s, cos(th));
}

static fpvos_ar_vec3 smallest_eigenvector(double a[3][3]) {
    double v[3][3] = { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } };
    for (int sweep = 0; sweep < 30; sweep++) {
        double off = 0.0;
        for (int p = 0; p < 3; p++)
            for (int q = p + 1; q < 3; q++) off += a[p][q] * a[p][q];
        if (off < 1e-30) break;
        for (int p = 0; p < 3; p++)
            for (int q = p + 1; q < 3; q++) {
                if (fabs(a[p][q]) < 1e-300) continue;
                const double th = 0.5 * atan2(2.0 * a[p][q], a[q][q] - a[p][p]);
                const double c = cos(th), s = sin(th);
                for (int k = 0; k < 3; k++) {
                    const double akp = a[k][p], akq = a[k][q];
                    a[k][p] = c * akp - s * akq;
                    a[k][q] = s * akp + c * akq;
                }
                for (int k = 0; k < 3; k++) {
                    const double apk = a[p][k], aqk = a[q][k];
                    a[p][k] = c * apk - s * aqk;
                    a[q][k] = s * apk + c * aqk;
                }
                for (int k = 0; k < 3; k++) {
                    const double vkp = v[k][p], vkq = v[k][q];
                    v[k][p] = c * vkp - s * vkq;
                    v[k][q] = s * vkp + c * vkq;
                }
            }
    }
    int m = 0;
    for (int i = 1; i < 3; i++) if (a[i][i] < a[m][m]) m = i;
    return ar_v3(v[0][m], v[1][m], v[2][m]);
}

static int solve5(double A[5][5], double b[5], double x[5]) {
    for (int c = 0; c < 5; c++) {
        int piv = c;
        for (int r = c + 1; r < 5; r++)
            if (fabs(A[r][c]) > fabs(A[piv][c])) piv = r;
        if (fabs(A[piv][c]) < 1e-18) return 0;
        if (piv != c) {
            for (int j = 0; j < 5; j++) { double t = A[piv][j]; A[piv][j] = A[c][j]; A[c][j] = t; }
            double tb = b[piv]; b[piv] = b[c]; b[c] = tb;
        }
        for (int r = c + 1; r < 5; r++) {
            const double f = A[r][c] / A[c][c];
            for (int j = c; j < 5; j++) A[r][j] -= f * A[c][j];
            b[r] -= f * b[c];
        }
    }
    for (int r = 4; r >= 0; r--) {
        double s = b[r];
        for (int j = r + 1; j < 5; j++) s -= A[r][j] * x[j];
        x[r] = s / A[r][r];
    }
    return 1;
}

static int cmp_double_flow(const void *a, const void *b) {
    const double da = *(const double *)a, db = *(const double *)b;
    return (da > db) - (da < db);
}

void fpvos_ar_flow_cfg_default(fpvos_ar_flow_cfg *c) {
    c->max_corners = 160;
    c->min_dist = 14;
    c->block = 7;
    c->quality = 0.005;
    c->win = 15;
    c->levels = 4;
    c->iters = 20;
    c->back_px = 0.5;
    c->mask_margin = 5;
}

void fpvos_ar_flow_init(fpvos_ar_flow_tracker *ft, const fpvos_ar_flow_cfg *c) {
    memset(ft, 0, sizeof *ft);
    if (c) ft->cfg = *c;
    else fpvos_ar_flow_cfg_default(&ft->cfg);
    if (ft->cfg.levels > FPVOS_AR_FLOW_MAX_LEVELS) ft->cfg.levels = FPVOS_AR_FLOW_MAX_LEVELS;
    if (ft->cfg.max_corners > FPVOS_AR_FLOW_MAX_CORNERS) ft->cfg.max_corners = FPVOS_AR_FLOW_MAX_CORNERS;
}

static void free_pyr(fpvos_ar_pyr *p) {
    for (int i = 0; i < FPVOS_AR_FLOW_MAX_LEVELS; i++) {
        free(p->lv[i].px);
        p->lv[i].px = NULL;
        p->lv[i].cap = 0u;
    }
    p->n_levels = 0;
}

void fpvos_ar_flow_free(fpvos_ar_flow_tracker *ft) {
    free_pyr(&ft->prev);
    free_pyr(&ft->cur);
    free(ft->prev_mask);
    free(ft->ixx);
    free(ft->iyy);
    free(ft->ixy);
    free(ft->tmp);
    free(ft->score);
    memset(ft, 0, sizeof *ft);
}

void fpvos_ar_flow_reset(fpvos_ar_flow_tracker *ft) {
    ft->have = 0;
    ft->prev_has_mask = 0;
}

static int ensure_level(fpvos_ar_pyr_level *lv, int w, int h) {
    const size_t need = (size_t)w * (size_t)h;
    if (lv->cap < need) {
        float *p = realloc(lv->px, need * sizeof(float));
        if (!p) return 0;
        lv->px = p;
        lv->cap = need;
    }
    lv->w = w;
    lv->h = h;
    return 1;
}

static int build_pyr(const fpvos_ar_flow_tracker *ft, const uint8_t *grey, int w, int h, fpvos_ar_pyr *p) {
    static const float kW[4] = { 0.125f, 0.375f, 0.375f, 0.125f };
    if (!ensure_level(&p->lv[0], w, h)) return 0;
    const size_t n0 = (size_t)w * (size_t)h;
    for (size_t i = 0; i < n0; i++) p->lv[0].px[i] = (float)grey[i];
    p->n_levels = 1;
    for (int k = 1; k < ft->cfg.levels && k < FPVOS_AR_FLOW_MAX_LEVELS; k++) {
        const fpvos_ar_pyr_level *a = &p->lv[k - 1];
        const int bw = a->w / 2, bh = a->h / 2;
        if (bw < 16 || bh < 16) break;
        if (!ensure_level(&p->lv[k], bw, bh)) return 0;
        fpvos_ar_pyr_level *b = &p->lv[k];
        for (int y = 0; y < bh; y++)
            for (int x = 0; x < bw; x++) {
                float s = 0.0f;
                for (int j = 0; j < 4; j++)
                    for (int i = 0; i < 4; i++)
                        s += kW[i] * kW[j] * px_at(a->px, a->w, a->h, 2 * x - 1 + i, 2 * y - 1 + j);
                b->px[(size_t)y * (size_t)bw + (size_t)x] = s;
            }
        p->n_levels = k + 1;
    }
    return 1;
}

typedef struct { float s; int x, y; } flow_cand;

static int cmp_cand_desc(const void *a, const void *b) {
    const float sa = ((const flow_cand *)a)->s, sb = ((const flow_cand *)b)->s;
    return (sb > sa) - (sb < sa);
}

static void box_sum(float *a, float *t, int w, int h, int r) {
    memset(t, 0, (size_t)w * (size_t)h * sizeof(float));
    for (int y = 0; y < h; y++) {
        float s = 0.0f;
        const size_t o = (size_t)y * (size_t)w;
        for (int x = 0; x < w; x++) {
            s += a[o + (size_t)x];
            if (x > 2 * r) s -= a[o + (size_t)(x - 2 * r - 1)];
            if (x >= r) t[o + (size_t)(x - r)] = s;
        }
    }
    for (int x = 0; x < w; x++) {
        float s = 0.0f;
        for (int y = 0; y < h; y++) {
            s += t[(size_t)y * (size_t)w + (size_t)x];
            if (y > 2 * r) s -= t[(size_t)(y - 2 * r - 1) * (size_t)w + (size_t)x];
            if (y >= r) a[(size_t)(y - r) * (size_t)w + (size_t)x] = s;
        }
    }
}

static int find_corners(fpvos_ar_flow_tracker *ft, const fpvos_ar_pyr_level *l, const uint8_t *mask, float *xy, int max_xy) {
    const int w = l->w, h = l->h, r = ft->cfg.block / 2;
    const size_t n = (size_t)w * (size_t)h;
    if (ft->scratch_cap < n) {
        free(ft->ixx); free(ft->iyy); free(ft->ixy); free(ft->tmp); free(ft->score);
        ft->ixx = calloc(n, sizeof(float));
        ft->iyy = calloc(n, sizeof(float));
        ft->ixy = calloc(n, sizeof(float));
        ft->tmp = calloc(n, sizeof(float));
        ft->score = calloc(n, sizeof(float));
        if (!ft->ixx || !ft->iyy || !ft->ixy || !ft->tmp || !ft->score) { ft->scratch_cap = 0; return 0; }
        ft->scratch_cap = n;
    } else {
        memset(ft->ixx, 0, n * sizeof(float));
        memset(ft->iyy, 0, n * sizeof(float));
        memset(ft->ixy, 0, n * sizeof(float));
        memset(ft->score, 0, n * sizeof(float));
    }
    for (int y = 1; y < h - 1; y++)
        for (int x = 1; x < w - 1; x++) {
            const size_t i = (size_t)y * (size_t)w + (size_t)x;
            const float gx = 0.5f * (l->px[i + 1] - l->px[i - 1]);
            const float gy = 0.5f * (l->px[i + w] - l->px[i - w]);
            ft->ixx[i] = gx * gx;
            ft->iyy[i] = gy * gy;
            ft->ixy[i] = gx * gy;
        }
    box_sum(ft->ixx, ft->tmp, w, h, r);
    box_sum(ft->iyy, ft->tmp, w, h, r);
    box_sum(ft->ixy, ft->tmp, w, h, r);

    const int m1 = ft->cfg.mask_margin, m2 = ft->cfg.win / 2 + 1;
    const int m = m1 > m2 ? m1 : m2;
    float best = 0.0f;
    for (int y = m; y < h - m; y++)
        for (int x = m; x < w - m; x++) {
            const size_t i = (size_t)y * (size_t)w + (size_t)x;
            const float a = ft->ixx[i], b = ft->ixy[i], c = ft->iyy[i];
            const float disc = 0.25f * (a - c) * (a - c) + b * b;
            const float e = 0.5f * (a + c) - sqrtf(disc > 0.0f ? disc : 0.0f);
            ft->score[i] = e;
            if ((!mask || mask[i]) && e > best) best = e;
        }

    const float thr = best * (float)ft->cfg.quality;
    const int mm = ft->cfg.mask_margin;
    enum { MAX_CAND = 2048 };
    flow_cand cand[MAX_CAND];
    int n_cand = 0;
    for (int y = m; y < h - m && n_cand < MAX_CAND; y++)
        for (int x = m; x < w - m && n_cand < MAX_CAND; x++) {
            const size_t i = (size_t)y * (size_t)w + (size_t)x;
            const float e = ft->score[i];
            if (e <= thr) continue;
            if (e < ft->score[i - 1] || e < ft->score[i + 1] || e < ft->score[i - w] || e < ft->score[i + w] ||
                e < ft->score[i - w - 1] || e < ft->score[i - w + 1] || e < ft->score[i + w - 1] || e < ft->score[i + w + 1])
                continue;
            if (mask && (!mask[i] || !mask[i - (size_t)mm] || !mask[i + (size_t)mm] ||
                         !mask[i - (size_t)mm * (size_t)w] || !mask[i + (size_t)mm * (size_t)w]))
                continue;
            cand[n_cand++] = (flow_cand){ e, x, y };
        }
    if (n_cand > 1) qsort(cand, (size_t)n_cand, sizeof *cand, cmp_cand_desc);

    const int cell = ft->cfg.min_dist > 1 ? ft->cfg.min_dist : 1;
    const int cell2 = cell * cell;
    int tx[FPVOS_AR_FLOW_MAX_CORNERS], ty[FPVOS_AR_FLOW_MAX_CORNERS];
    int taken = 0;
    const int lim = ft->cfg.max_corners < max_xy ? ft->cfg.max_corners : max_xy;
    for (int ci = 0; ci < n_cand && taken < lim; ci++) {
        int near = 0;
        for (int k = 0; k < taken; k++) {
            const int dx = tx[k] - cand[ci].x, dy = ty[k] - cand[ci].y;
            if (dx * dx + dy * dy < cell2) { near = 1; break; }
        }
        if (near) continue;
        tx[taken] = cand[ci].x;
        ty[taken] = cand[ci].y;
        xy[taken * 2] = (float)cand[ci].x;
        xy[taken * 2 + 1] = (float)cand[ci].y;
        taken++;
    }
    return taken;
}

static int track_pt(const fpvos_ar_flow_tracker *ft, const fpvos_ar_pyr *a, const fpvos_ar_pyr *b,
                    float x, float y, float gx0, float gy0, float *ox, float *oy) {
    const int levels = a->n_levels < b->n_levels ? a->n_levels : b->n_levels;
    const int r = ft->cfg.win / 2;
    const int win = 2 * r + 1;
    if (win > 21) return 0;
    float tpl[21 * 21], gxs[21 * 21], gys[21 * 21];
    float dx = (gx0 - x) / (float)(1 << (levels - 1));
    float dy = (gy0 - y) / (float)(1 << (levels - 1));

    for (int k = levels - 1; k >= 0; k--) {
        const fpvos_ar_pyr_level *la = &a->lv[k];
        const fpvos_ar_pyr_level *lb = &b->lv[k];
        const float s = 1.0f / (float)(1 << k), cx = x * s, cy = y * s;
        double gxx = 0.0, gxy = 0.0, gyy = 0.0;
        int n = 0;
        for (int j = -r; j <= r; j++)
            for (int i = -r; i <= r; i++, n++) {
                const float px = cx + (float)i, py = cy + (float)j;
                tpl[n] = px_sample(la->px, la->w, la->h, px, py);
                const float gx = 0.5f * (px_sample(la->px, la->w, la->h, px + 1.0f, py) - px_sample(la->px, la->w, la->h, px - 1.0f, py));
                const float gy = 0.5f * (px_sample(la->px, la->w, la->h, px, py + 1.0f) - px_sample(la->px, la->w, la->h, px, py - 1.0f));
                gxs[n] = gx; gys[n] = gy;
                gxx += (double)gx * gx; gxy += (double)gx * gy; gyy += (double)gy * gy;
            }
        const double det = gxx * gyy - gxy * gxy;
        if (det < 1e-3 * (double)n * (double)n) {
            if (k == 0) return 0;
            dx *= 2.0f; dy *= 2.0f;
            continue;
        }
        for (int it = 0; it < ft->cfg.iters; it++) {
            double bx = 0.0, by = 0.0;
            n = 0;
            for (int j = -r; j <= r; j++)
                for (int i = -r; i <= r; i++, n++) {
                    const float d = tpl[n] - px_sample(lb->px, lb->w, lb->h, cx + dx + (float)i, cy + dy + (float)j);
                    bx += (double)d * gxs[n];
                    by += (double)d * gys[n];
                }
            const float ux = (float)((gyy * bx - gxy * by) / det);
            const float uy = (float)((gxx * by - gxy * bx) / det);
            dx += ux; dy += uy;
            if (ux * ux + uy * uy < 1e-4f) break;
        }
        if (cx + dx < (float)r || cy + dy < (float)r ||
            cx + dx > (float)(lb->w - 1 - r) || cy + dy > (float)(lb->h - 1 - r)) {
            if (k == 0) return 0;
        }
        if (k > 0) { dx *= 2.0f; dy *= 2.0f; }
    }
    *ox = x + dx;
    *oy = y + dy;
    return 1;
}

int fpvos_ar_flow_step(fpvos_ar_flow_tracker *ft, const uint8_t *grey, const uint8_t *mask,
                       int w, int h, fpvos_ar_tracked_pt *pairs, int max_pairs,
                       fpvos_ar_flow_guess_fn guess, void *guess_ctx, int *usable) {
    if (usable) *usable = 0;
    if (!build_pyr(ft, grey, w, h, &ft->cur)) return 0;
    int np = 0;
    const int can = ft->have && ft->prev.n_levels > 0 && ft->prev.lv[0].w == w && ft->prev.lv[0].h == h;
    if (can) {
        float xy[FPVOS_AR_FLOW_MAX_CORNERS * 2];
        const int nc = find_corners(ft, &ft->prev.lv[0], ft->prev_has_mask ? ft->prev_mask : NULL, xy, FPVOS_AR_FLOW_MAX_CORNERS);
        const float back2 = (float)(ft->cfg.back_px * ft->cfg.back_px);
        for (int i = 0; i < nc && np < max_pairs; i++) {
            const float x0 = xy[i * 2], y0 = xy[i * 2 + 1];
            float gx = x0, gy = y0, x1 = 0, y1 = 0, xb = 0, yb = 0;
            if (guess && !guess(x0, y0, &gx, &gy, guess_ctx)) { gx = x0; gy = y0; }
            if (!track_pt(ft, &ft->prev, &ft->cur, x0, y0, gx, gy, &x1, &y1)) continue;
            if (x1 < 0.0f || y1 < 0.0f || x1 > (float)(w - 1) || y1 > (float)(h - 1)) continue;
            if (!track_pt(ft, &ft->cur, &ft->prev, x1, y1, x1 - (gx - x0), y1 - (gy - y0), &xb, &yb)) continue;
            const float ex = xb - x0, ey = yb - y0;
            if (ex * ex + ey * ey > back2) continue;
            if (mask && !mask[(size_t)lroundf(y1) * (size_t)w + (size_t)lroundf(x1)]) continue;
            pairs[np++] = (fpvos_ar_tracked_pt){ x0, y0, x1, y1 };
        }
    }
    fpvos_ar_pyr tmp = ft->prev; ft->prev = ft->cur; ft->cur = tmp;
    if (mask) {
        const size_t sz = (size_t)w * (size_t)h;
        if (ft->prev_mask_cap < sz) {
            uint8_t *pm = realloc(ft->prev_mask, sz);
            if (pm) { ft->prev_mask = pm; ft->prev_mask_cap = sz; }
        }
        if (ft->prev_mask && ft->prev_mask_cap >= sz) {
            memcpy(ft->prev_mask, mask, sz);
            ft->prev_has_mask = 1;
        }
    } else {
        ft->prev_has_mask = 0;
    }
    ft->have = 1;
    if (usable) *usable = (can && np >= 30) ? 1 : 0;
    return np;
}

int fpvos_ar_turned_pixel(const fpvos_ar_lens *lens, fpvos_ar_quat turn, float x, float y, float *ox, float *oy) {
    const fpvos_ar_vec3 b = ar_rotate(ar_qconj(turn), lens_bearing(lens, x, y));
    double u = 0.0, v = 0.0;
    if (!ar_lens_project(lens, b, &u, &v)) return 0;
    *ox = (float)u;
    *oy = (float)v;
    return 1;
}

static void eval_residuals(const fpvos_ar_vec3 *b1, const fpvos_ar_vec3 *b2, int n,
                           fpvos_ar_quat q, fpvos_ar_vec3 dir, double *r) {
    for (int i = 0; i < n; i++) {
        const fpvos_ar_vec3 ci = ar_vcross(b1[i], ar_rotate(q, b2[i]));
        double den = ar_vnorm(ar_vcross(b1[i], dir));
        if (den < 0.15) den = 0.15;
        r[i] = ar_vdot(ci, dir) / den;
    }
}

int fpvos_ar_fit_travel(const fpvos_ar_lens *lens, const fpvos_ar_tracked_pt *pts, int n,
                        fpvos_ar_quat turn0, fpvos_ar_travel_fit *out) {
    if (n < 30) return 0;
    if (n > FPVOS_AR_FLOW_MAX_CORNERS) n = FPVOS_AR_FLOW_MAX_CORNERS;
    fpvos_ar_vec3 b1[FPVOS_AR_FLOW_MAX_CORNERS], b2[FPVOS_AR_FLOW_MAX_CORNERS];
    for (int i = 0; i < n; i++) {
        b1[i] = lens_bearing(lens, pts[i].x0, pts[i].y0);
        b2[i] = lens_bearing(lens, pts[i].x1, pts[i].y1);
    }
    const double scale = 0.5 / lens->f;
    fpvos_ar_quat turn = turn0;
    double m[3][3] = { { 0 } };
    for (int i = 0; i < n; i++) {
        const fpvos_ar_vec3 ci = ar_vcross(b1[i], ar_rotate(turn, b2[i]));
        const double v[3] = { ci.x, ci.y, ci.z };
        for (int a = 0; a < 3; a++)
            for (int b = 0; b < 3; b++) m[a][b] += v[a] * v[b];
    }
    fpvos_ar_vec3 t = smallest_eigenvector(m);

    double r0[FPVOS_AR_FLOW_MAX_CORNERS], r1[FPVOS_AR_FLOW_MAX_CORNERS];
    double J[FPVOS_AR_FLOW_MAX_CORNERS][5];
    double JtJ[5][5] = { { 0 } };

    for (int round = 0; round < 12; round++) {
        const fpvos_ar_vec3 ax = fabs(t.x) < 0.9 ? ar_v3(1.0, 0.0, 0.0) : ar_v3(0.0, 1.0, 0.0);
        fpvos_ar_vec3 u = ar_vcross(t, ax);
        u = ar_vmul(u, 1.0 / ar_vnorm(u));
        const fpvos_ar_vec3 v = ar_vcross(t, u);

        eval_residuals(b1, b2, n, turn, t, r0);
        const double eps = 1e-6;
        for (int p = 0; p < 5; p++) {
            fpvos_ar_quat q = turn;
            fpvos_ar_vec3 d = t;
            if (p < 3) {
                double w[3] = { 0, 0, 0 };
                w[p] = eps;
                q = ar_qnorm(ar_qmul(ar_qexp(w), turn));
            } else {
                d = ar_vadd(t, ar_vmul(p == 3 ? u : v, eps));
                d = ar_vmul(d, 1.0 / ar_vnorm(d));
            }
            eval_residuals(b1, b2, n, q, d, r1);
            for (int i = 0; i < n; i++) J[i][p] = (r1[i] - r0[i]) / eps;
        }
        double A[5][5] = { { 0 } }, g[5] = { 0 };
        for (int i = 0; i < n; i++) {
            const double wgt = 1.0 / (1.0 + (r0[i] / scale) * (r0[i] / scale));
            for (int a = 0; a < 5; a++) {
                g[a] -= wgt * J[i][a] * r0[i];
                for (int b = 0; b < 5; b++) A[a][b] += wgt * J[i][a] * J[i][b];
            }
        }
        memcpy(JtJ, A, sizeof JtJ);
        for (int a = 0; a < 3; a++) A[a][a] += 1.0 / (0.01 * 0.01) * 1e-6 + 1e-9;
        for (int a = 3; a < 5; a++) A[a][a] *= 1.0 + 1e-3;
        double x[5];
        if (!solve5(A, g, x)) return 0;
        double step = sqrt(x[3] * x[3] + x[4] * x[4]);
        if (step > 0.5) { x[3] *= 0.5 / step; x[4] *= 0.5 / step; }
        const double w[3] = { x[0], x[1], x[2] };
        turn = ar_qnorm(ar_qmul(ar_qexp(w), turn));
        t = ar_vadd(t, ar_vadd(ar_vmul(u, x[3]), ar_vmul(v, x[4])));
        t = ar_vmul(t, 1.0 / ar_vnorm(t));
        if (fabs(x[0]) + fabs(x[1]) + fabs(x[2]) + step < 1e-7) break;
    }

    eval_residuals(b1, b2, n, turn, t, r0);
    double along[FPVOS_AR_FLOW_MAX_CORNERS], par[FPVOS_AR_FLOW_MAX_CORNERS];
    double s2 = 0.0;
    int used = 0;
    for (int i = 0; i < n; i++) {
        const fpvos_ar_vec3 d = ar_vsub(ar_rotate(turn, b2[i]), b1[i]);
        par[i] = ar_vnorm(d) * lens->f;
        if (fabs(r0[i]) * lens->f < 1.5) {
            along[used++] = ar_vdot(d, t);
            s2 += r0[i] * r0[i];
        }
    }
    if (used < 20) return 0;
    qsort(along, (size_t)used, sizeof(double), cmp_double_flow);
    if (along[used / 2] > 0.0) t = ar_vmul(t, -1.0);
    qsort(par, (size_t)n, sizeof(double), cmp_double_flow);
    out->dir = t;
    out->turn = turn;
    out->used = used;
    out->rms_px = sqrt(s2 / used) * lens->f;
    out->parallax_px = par[n / 2];
    out->parallax90_px = par[(int)(n * 0.9)];
    const double a = JtJ[3][3], b = JtJ[3][4], d = JtJ[4][4], det = a * d - b * b;
    const double v2 = (a + d) / det * s2 / used;
    out->sd_deg = (det > 1e-30 && v2 > 0.0) ? sqrt(v2) / FPVOS_AR_DEG : 180.0;
    return 1;
}
