/*
 * fpvos_ar_render.c — Low-CPU 60 Hz AR race gates software rasterizer (fpvos_ar_render.h).
 *
 * Parts of the gate visual layout are derived from kestrel-gnd (https://github.com/gehee/kestrel-gnd, GPL-3.0):
 * ar/scene.cpp.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later AND GPL-3.0-only
 */
#define _POSIX_C_SOURCE 200809L
#include "fpvos_ar_render.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#if defined(__ARM_NEON) || defined(__aarch64__)
#include <arm_neon.h>
#define AR_HAS_NEON 1
#else
#define AR_HAS_NEON 0
#endif

#define AR_NEAR_M       0.5
#define AR_GHOST_NEAR_M 3.0
#define AR_HOOP_STEPS   40
#define AR_STREAK_S     0.4
#define AR_LINE_BELOW_M 1.25

static uint64_t render_now_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u;
}

static inline void tile_mark(uint64_t *bits, int tx, int ty) {
    if (tx < 0 || tx >= FPVOS_AR_TILES_X || ty < 0 || ty >= FPVOS_AR_TILES_YH) return;
    const int idx = ty * FPVOS_AR_TILES_X + tx;
    bits[idx >> 6] |= 1ull << (idx & 63);
}

static inline void tile_mark_rect(uint64_t *bits, int x0, int y0, int x1, int y1) {
    if (x1 < 0 || y1 < 0 || x0 >= FPVOS_AR_CANVAS_W || y0 >= FPVOS_AR_CANVAS_H) return;
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 >= FPVOS_AR_CANVAS_W) x1 = FPVOS_AR_CANVAS_W - 1;
    if (y1 >= FPVOS_AR_CANVAS_H) y1 = FPVOS_AR_CANVAS_H - 1;
    const int tx0 = x0 >> 3, tx1 = x1 >> 3, ty0 = y0 >> 3, ty1 = y1 >> 3;
    for (int ty = ty0; ty <= ty1; ty++)
        for (int tx = tx0; tx <= tx1; tx++)
            tile_mark(bits, tx, ty);
}

/* Fixed-point reciprocal table for division-free straight-alpha blending: (x * g_recip_a[a] + 32768) >> 16 */
static uint32_t g_recip_a[256];
static double g_cos16[16], g_sin16[16];
static double g_cos24[24], g_sin24[24];
static double g_cos36[36], g_sin36[36];
static int g_tables_ready = 0;

static void ar_tables_init(void) {
    if (g_tables_ready) return;
    g_recip_a[0] = 0u;
    for (uint32_t a = 1u; a < 256u; a++) g_recip_a[a] = (65536u + (a >> 1)) / a;
    for (int i = 0; i < 16; i++) {
        const double a = 2.0 * FPVOS_AR_PI * i / 16.0;
        g_cos16[i] = cos(a); g_sin16[i] = sin(a);
    }
    for (int i = 0; i < 24; i++) {
        const double a = 2.0 * FPVOS_AR_PI * i / 24.0;
        g_cos24[i] = cos(a); g_sin24[i] = sin(a);
    }
    for (int i = 0; i < 36; i++) {
        const double a = 2.0 * FPVOS_AR_PI * i / 36.0;
        g_cos36[i] = cos(a); g_sin36[i] = sin(a);
    }
    g_tables_ready = 1;
}

/* Straight-alpha ARGB8888 src-over dst (both 0xAARRGGBB), division-free. */
static inline uint32_t blend_over_u32(uint32_t dst, uint8_t sr, uint8_t sg, uint8_t sb, uint8_t sa) {
    if (sa == 0u) return dst;
    const uint32_t da = dst >> 24;
    if (sa == 255u || da == 0u) {
        return ((uint32_t)sa << 24) | ((uint32_t)sr << 16) | ((uint32_t)sg << 8) | (uint32_t)sb;
    }
    const uint32_t inv = 255u - sa;
    const uint32_t d_wt = ((da * inv + 128u) * 257u) >> 16; /* round(da * inv / 255) */
    const uint32_t out_a = sa + d_wt;
    if (out_a == 0u) return 0u;
    const uint32_t rec = g_recip_a[out_a];
    const uint32_t dr = (dst >> 16) & 0xffu, dg = (dst >> 8) & 0xffu, db = dst & 0xffu;
    const uint32_t r = ((sr * sa + dr * d_wt) * rec + 32768u) >> 16;
    const uint32_t g = ((sg * sa + dg * d_wt) * rec + 32768u) >> 16;
    const uint32_t b = ((sb * sa + db * d_wt) * rec + 32768u) >> 16;
    return (out_a << 24) | ((r > 255u ? 255u : r) << 16) | ((g > 255u ? 255u : g) << 8) | (b > 255u ? 255u : b);
}

/* Additive-style glow into straight-alpha ARGB8888: lifts RGB and raises alpha by sa. */
static inline uint32_t blend_glow_u32(uint32_t dst, uint8_t sr, uint8_t sg, uint8_t sb, uint8_t sa) {
    if (sa == 0u) return dst;
    const uint32_t da = dst >> 24;
    if (da == 0u) {
        return ((uint32_t)sa << 24) | ((uint32_t)sr << 16) | ((uint32_t)sg << 8) | (uint32_t)sb;
    }
    uint32_t out_a = da + sa;
    if (out_a > 255u) out_a = 255u;
    uint32_t dr = (dst >> 16) & 0xffu, dg = (dst >> 8) & 0xffu, db = dst & 0xffu;
    dr += (sr * sa) >> 8; if (dr > 255u) dr = 255u;
    dg += (sg * sa) >> 8; if (dg > 255u) dg = 255u;
    db += (sb * sa) >> 8; if (db > 255u) db = 255u;
    return (out_a << 24) | (dr << 16) | (dg << 8) | db;
}

/* Draw one anti-aliased capsule segment (x0,y0)-(x1,y1) with half-width `hw` (in 960x540 pixels). */
static void draw_capsule(fpvos_ar_renderer *r, float x0, float y0, float x1, float y1,
                         float hw, uint32_t rgb, float alpha, int is_glow) {
    if (alpha <= 0.004f || hw < 0.4f) return;
    const float pad = hw + 0.5f;
    int minx = (int)floorf((x0 < x1 ? x0 : x1) - pad);
    int maxx = (int)ceilf((x0 > x1 ? x0 : x1) + pad);
    int miny = (int)floorf((y0 < y1 ? y0 : y1) - pad);
    int maxy = (int)ceilf((y0 > y1 ? y0 : y1) + pad);
    if (maxx < 0 || maxy < 0 || minx >= FPVOS_AR_CANVAS_W || miny >= FPVOS_AR_CANVAS_H) return;
    if (minx < 0) minx = 0;
    if (miny < 0) miny = 0;
    if (maxx >= FPVOS_AR_CANVAS_W) maxx = FPVOS_AR_CANVAS_W - 1;
    if (maxy >= FPVOS_AR_CANVAS_H) maxy = FPVOS_AR_CANVAS_H - 1;

    const float vx = x1 - x0, vy = y1 - y0;
    const float len2 = vx * vx + vy * vy;
    const float inv_len2 = len2 > 1e-6f ? 1.0f / len2 : 0.0f;
    const float inv_hw = 1.0f / hw;
    const float hw2 = hw * hw;
    const float inner = (!is_glow && hw > 1.0f) ? (hw - 1.0f) : 0.0f;
    const float inner2 = inner * inner;
    const int has_inner = (!is_glow && hw > 1.0f);
    const uint8_t cr = (uint8_t)((rgb >> 16) & 0xffu);
    const uint8_t cg = (uint8_t)((rgb >> 8) & 0xffu);
    const uint8_t cb = (uint8_t)(rgb & 0xffu);
    const float a_scale = alpha * 255.0f;
    const int full_ia = (int)(a_scale + 0.5f);
    const uint8_t full_sa = (uint8_t)(full_ia > 255 ? 255 : (full_ia < 0 ? 0 : full_ia));
    const uint32_t full_px = ((uint32_t)full_sa << 24) | ((uint32_t)cr << 16) | ((uint32_t)cg << 8) | (uint32_t)cb;
    const int narrow_rows = (fabsf(vy) > 1e-3f && (maxx - minx) > 12);
    const float inv_vy = narrow_rows ? (1.0f / vy) : 0.0f;

    if (!narrow_rows) tile_mark_rect(r->curr_dirty, minx, miny, maxx, maxy);

#if AR_HAS_NEON
    const float32x4_t v_vx = vdupq_n_f32(vx), v_vy = vdupq_n_f32(vy);
    const float32x4_t v_inv = vdupq_n_f32(inv_len2), v_hw2 = vdupq_n_f32(hw2);
    const float32x4_t v_inner2 = vdupq_n_f32(inner2);
    const float32x4_t v_hw = vdupq_n_f32(hw), v_ihw = vdupq_n_f32(inv_hw), v_asc = vdupq_n_f32(a_scale);
    const float32x4_t v_zero = vdupq_n_f32(0.0f), v_one = vdupq_n_f32(1.0f), v_four = vdupq_n_f32(4.0f);
    const float32x4_t v_step = { 0.5f, 1.5f, 2.5f, 3.5f };
    const uint32x4_t v_full_px = vdupq_n_u32(full_px);
#endif

    for (int y = miny; y <= maxy; y++) {
        const float yc = (float)y + 0.5f;
        const float py = yc - y0;
        int rx0 = minx, rx1 = maxx;
        if (narrow_rows) {
            float ta = (py - hw) * inv_vy;
            float tb = (py + hw) * inv_vy;
            if (ta > tb) { const float tmp = ta; ta = tb; tb = tmp; }
            if (ta < 0.0f) ta = 0.0f;
            else if (ta > 1.0f) ta = 1.0f;
            if (tb < 0.0f) tb = 0.0f;
            else if (tb > 1.0f) tb = 1.0f;
            float xa = x0 + ta * vx, xb = x0 + tb * vx;
            if (xa > xb) { const float tmp = xa; xa = xb; xb = tmp; }
            rx0 = (int)floorf(xa - pad);
            rx1 = (int)ceilf(xb + pad);
            if (rx0 < minx) rx0 = minx;
            if (rx1 > maxx) rx1 = maxx;
            if (rx0 > rx1) continue;
            const int row_base = (y >> 3) * FPVOS_AR_TILES_X;
            const int tx0 = rx0 >> 3, tx1 = rx1 >> 3;
            for (int tx = tx0; tx <= tx1; tx++) {
                const int idx = row_base + tx;
                r->curr_dirty[idx >> 6] |= 1ull << (idx & 63);
            }
        }

        uint32_t *row = r->px + (size_t)y * FPVOS_AR_CANVAS_W;
        int x = rx0;
#if AR_HAS_NEON
        const float32x4_t v_py = vdupq_n_f32(py);
        const float32x4_t v_pyvy = vdupq_n_f32(py * vy);
        float32x4_t v_px = vaddq_f32(vdupq_n_f32((float)x - x0), v_step);
        for (; x + 3 <= rx1; x += 4, v_px = vaddq_f32(v_px, v_four)) {
            float32x4_t v_t = vmulq_f32(vmlaq_f32(v_pyvy, v_px, v_vx), v_inv);
            v_t = vminq_f32(v_one, vmaxq_f32(v_zero, v_t));
            const float32x4_t v_dx = vmlsq_f32(v_px, v_t, v_vx);
            const float32x4_t v_dy = vmlsq_f32(v_py, v_t, v_vy);
            const float32x4_t v_d2 = vmlaq_f32(vmulq_f32(v_dx, v_dx), v_dy, v_dy);
            const uint32x4_t mask = vcltq_f32(v_d2, v_hw2);
            if (vmaxvq_u32(mask) == 0u) continue;
            if (has_inner && vminvq_u32(vcleq_f32(v_d2, v_inner2)) != 0u) {
                const uint32x4_t dst4 = vld1q_u32(row + x);
                if (vmaxvq_u32(dst4) == 0u) {
                    vst1q_u32(row + x, v_full_px);
                } else {
                    for (int k = 0; k < 4; k++)
                        row[x + k] = blend_over_u32(row[x + k], cr, cg, cb, full_sa);
                }
                continue;
            }
            const float32x4_t v_d = vsqrtq_f32(v_d2);
            const float32x4_t v_cov = has_inner
                ? vminq_f32(v_one, vsubq_f32(v_hw, v_d))
                : vsubq_f32(v_one, vmulq_f32(v_d, v_ihw));
            const int32x4_t v_ia = vcvtnq_s32_f32(vmulq_f32(v_cov, v_asc));
            uint32_t m_arr[4];
            int32_t ia_arr[4];
            vst1q_u32(m_arr, mask);
            vst1q_s32(ia_arr, v_ia);
            if (is_glow) {
                for (int k = 0; k < 4; k++) {
                    if (!m_arr[k] || ia_arr[k] <= 0) continue;
                    const uint8_t sa = (uint8_t)(ia_arr[k] > 255 ? 255 : ia_arr[k]);
                    row[x + k] = blend_glow_u32(row[x + k], cr, cg, cb, sa);
                }
            } else {
                for (int k = 0; k < 4; k++) {
                    if (!m_arr[k] || ia_arr[k] <= 0) continue;
                    const uint8_t sa = (uint8_t)(ia_arr[k] > 255 ? 255 : ia_arr[k]);
                    row[x + k] = blend_over_u32(row[x + k], cr, cg, cb, sa);
                }
            }
        }
#endif
        const float py_vy = py * vy;
        float px = (float)x + 0.5f - x0;
        for (; x <= rx1; x++, px += 1.0f) {
            float t = (px * vx + py_vy) * inv_len2;
            if (t < 0.0f) t = 0.0f;
            else if (t > 1.0f) t = 1.0f;
            const float dx = px - t * vx, dy = py - t * vy;
            const float d2 = dx * dx + dy * dy;
            if (d2 >= hw2) continue;
            uint8_t sa;
            if (has_inner && d2 <= inner2) {
                sa = full_sa;
                if (row[x] == 0u) { row[x] = full_px; continue; }
            } else {
                const float cov = has_inner ? (hw - sqrtf(d2)) : (1.0f - sqrtf(d2) * inv_hw);
                const int ia = (int)(cov * a_scale + 0.5f);
                if (ia <= 0) continue;
                sa = (uint8_t)(ia > 255 ? 255 : ia);
            }
            row[x] = is_glow ? blend_glow_u32(row[x], cr, cg, cb, sa)
                             : blend_over_u32(row[x], cr, cg, cb, sa);
        }
    }
}

typedef struct {
    float x, y, f_over_d;
} ar_p2;

/* Project 3D world vertices once so multiple passes (rim, glow, core) reuse the same 2D coords. */
static int project_world_polyline(const fpvos_ar_lens *lens, const fpvos_ar_pose *pose,
                                  const fpvos_ar_vec3 *pts, int n, ar_p2 *p2, uint8_t *ok) {
    if (n < 2) return 0;
    if (n > 64) n = 64;
    const fpvos_ar_quat qc = ar_qconj(pose->q);
    int any = 0;
    for (int i = 0; i < n; i++) {
        const fpvos_ar_vec3 c = ar_rotate(qc, ar_vsub(pts[i], pose->p));
        const double d = ar_vnorm(c);
        double u = 0.0, v = 0.0;
        if (d < AR_NEAR_M || !ar_lens_project(lens, c, &u, &v)) {
            ok[i] = 0;
            continue;
        }
        p2[i].x = (float)u;
        p2[i].y = (float)v;
        p2[i].f_over_d = (float)(lens->f / d);
        ok[i] = 1;
        any = 1;
    }
    return any ? n : 0;
}

static void stroke_projected_polyline(fpvos_ar_renderer *r, const ar_p2 *p2, const uint8_t *ok,
                                      int n, int closed, double width_m, float min_px, float max_px,
                                      uint32_t rgb, float alpha, int is_glow, int low_detail) {
    if (n < 2 || alpha <= 0.004f) return;
    const float hw_cap = is_glow ? (low_detail ? 5.0f : 9.0f) : (low_detail ? 4.5f : 6.0f);
    if (max_px > hw_cap) max_px = hw_cap;
    if (min_px > max_px) min_px = max_px;
    const int is_soft_glow = is_glow && alpha < 0.6f;
    const float wm = (float)width_m;
    const int segs = closed ? n : n - 1;
    for (int i = 0; i < segs; i++) {
        const int j = (i + 1) % n;
        if (!ok[i] || !ok[j]) continue;
        const float dx = p2[j].x - p2[i].x, dy = p2[j].y - p2[i].y;
        const float seg_d2 = dx * dx + dy * dy;
        if (seg_d2 > (float)(FPVOS_AR_CANVAS_W * FPVOS_AR_CANVAS_W) * 0.36f) continue;
        if (is_soft_glow && (low_detail || seg_d2 > 180.0f * 180.0f)) continue;
        float wi = p2[i].f_over_d * wm;
        float wj = p2[j].f_over_d * wm;
        if (wi < min_px) wi = min_px;
        else if (wi > max_px) wi = max_px;
        if (wj < min_px) wj = min_px;
        else if (wj > max_px) wj = max_px;
        draw_capsule(r, p2[i].x, p2[i].y, p2[j].x, p2[j].y, 0.5f * (wi + wj), rgb, alpha, is_glow);
    }
}

static void draw_world_polyline(fpvos_ar_renderer *r, const fpvos_ar_lens *lens, const fpvos_ar_pose *pose,
                                const fpvos_ar_vec3 *pts, int n, int closed,
                                double width_m, float min_px, float max_px,
                                uint32_t rgb, float alpha, int is_glow, int low_detail) {
    ar_p2 p2[64];
    uint8_t ok[64];
    const int m = project_world_polyline(lens, pose, pts, n, p2, ok);
    if (m >= 2) stroke_projected_polyline(r, p2, ok, m, closed, width_m, min_px, max_px, rgb, alpha, is_glow, low_detail);
}

static void make_hoop(const fpvos_ar_gate_ned *g, double scale, fpvos_ar_vec3 *out, int steps) {
    const fpvos_ar_vec3 right = ar_gate_right(g);
    const double rad = g->size * 0.5 * scale;
    const double *ct = steps == 16 ? g_cos16 : steps == 24 ? g_cos24 : steps == 36 ? g_cos36 : NULL;
    const double *st = steps == 16 ? g_sin16 : steps == 24 ? g_sin24 : steps == 36 ? g_sin36 : NULL;
    if (ct && st) {
        for (int i = 0; i < steps; i++) {
            const double ca = ct[i] * rad, sa = st[i] * rad;
            out[i] = ar_v3(g->c.x + right.x * ca, g->c.y + right.y * ca, g->c.z - sa);
        }
        return;
    }
    for (int i = 0; i < steps; i++) {
        const double a = 2.0 * FPVOS_AR_PI * i / steps;
        const double ca = cos(a) * rad, sa = sin(a) * rad;
        out[i] = ar_v3(g->c.x + right.x * ca, g->c.y + right.y * ca, g->c.z - sa);
    }
}

/* Compact 5x7 uppercase ASCII bitmap font for AR HUD labels, timers, and banners */
static const uint8_t *ar_glyph_5x7(char c) {
    static const uint8_t SP[7] = { 0, 0, 0, 0, 0, 0, 0 };
    static const uint8_t DIG[10][7] = {
        { 0x0e, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0e }, { 0x04, 0x0c, 0x04, 0x04, 0x04, 0x04, 0x0e },
        { 0x0e, 0x11, 0x01, 0x06, 0x08, 0x10, 0x1f }, { 0x1e, 0x01, 0x01, 0x0e, 0x01, 0x01, 0x1e },
        { 0x02, 0x06, 0x0a, 0x12, 0x1f, 0x02, 0x02 }, { 0x1f, 0x10, 0x1e, 0x01, 0x01, 0x11, 0x0e },
        { 0x06, 0x08, 0x10, 0x1e, 0x11, 0x11, 0x0e }, { 0x1f, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08 },
        { 0x0e, 0x11, 0x11, 0x0e, 0x11, 0x11, 0x0e }, { 0x0e, 0x11, 0x11, 0x0f, 0x01, 0x02, 0x0c },
    };
    static const uint8_t AZ[26][7] = {
        { 0x0e, 0x11, 0x11, 0x1f, 0x11, 0x11, 0x11 }, /* A */ { 0x1e, 0x11, 0x11, 0x1e, 0x11, 0x11, 0x1e }, /* B */
        { 0x0e, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0e }, /* C */ { 0x1c, 0x12, 0x11, 0x11, 0x11, 0x12, 0x1c }, /* D */
        { 0x1f, 0x10, 0x10, 0x1e, 0x10, 0x10, 0x1f }, /* E */ { 0x1f, 0x10, 0x10, 0x1e, 0x10, 0x10, 0x10 }, /* F */
        { 0x0e, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0f }, /* G */ { 0x11, 0x11, 0x11, 0x1f, 0x11, 0x11, 0x11 }, /* H */
        { 0x0e, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0e }, /* I */ { 0x07, 0x02, 0x02, 0x02, 0x12, 0x12, 0x0c }, /* J */
        { 0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11 }, /* K */ { 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1f }, /* L */
        { 0x11, 0x1b, 0x15, 0x15, 0x11, 0x11, 0x11 }, /* M */ { 0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11 }, /* N */
        { 0x0e, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0e }, /* O */ { 0x1e, 0x11, 0x11, 0x1e, 0x10, 0x10, 0x10 }, /* P */
        { 0x0e, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0d }, /* Q */ { 0x1e, 0x11, 0x11, 0x1e, 0x14, 0x12, 0x11 }, /* R */
        { 0x0f, 0x10, 0x10, 0x0e, 0x01, 0x01, 0x1e }, /* S */ { 0x1f, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04 }, /* T */
        { 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0e }, /* U */ { 0x11, 0x11, 0x11, 0x11, 0x11, 0x0a, 0x04 }, /* V */
        { 0x11, 0x11, 0x11, 0x15, 0x15, 0x1b, 0x11 }, /* W */ { 0x11, 0x11, 0x0a, 0x04, 0x0a, 0x11, 0x11 }, /* X */
        { 0x11, 0x11, 0x0a, 0x04, 0x04, 0x04, 0x04 }, /* Y */ { 0x1f, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1f }, /* Z */
    };
    static const uint8_t DOT[7]   = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x0c, 0x0c };
    static const uint8_t COLON[7] = { 0x00, 0x0c, 0x0c, 0x00, 0x0c, 0x0c, 0x00 };
    static const uint8_t PLUS[7]  = { 0x00, 0x04, 0x04, 0x1f, 0x04, 0x04, 0x00 };
    static const uint8_t MINUS[7] = { 0x00, 0x00, 0x00, 0x1f, 0x00, 0x00, 0x00 };
    static const uint8_t SLASH[7] = { 0x01, 0x02, 0x02, 0x04, 0x08, 0x08, 0x10 };
    if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
    if (c >= '0' && c <= '9') return DIG[c - '0'];
    if (c >= 'A' && c <= 'Z') return AZ[c - 'A'];
    if (c == '.') return DOT;
    if (c == ':') return COLON;
    if (c == '+') return PLUS;
    if (c == '-') return MINUS;
    if (c == '/') return SLASH;
    return SP;
}

/* Draw uppercase string into 960x540 canvas with dark pill backing; align: 0=left, 1=center, 2=right */
static void draw_text_pill(fpvos_ar_renderer *r, const char *str, int x, int y, int scale, int align, uint32_t rgb, uint8_t bg_a) {
    if (!str || !*str || scale < 1) return;
    const int len = (int)strlen(str);
    const int gw = len * 6 * scale - scale;
    const int gh = 7 * scale;
    int lx = align == 1 ? x - gw / 2 : align == 2 ? x - gw : x;
    const int pad = 3 * scale / 2 + 2;
    const int x0 = lx - pad, y0 = y - pad, x1 = lx + gw + pad, y1 = y + gh + pad;
    if (x1 < 0 || y1 < 0 || x0 >= FPVOS_AR_CANVAS_W || y0 >= FPVOS_AR_CANVAS_H) return;
    tile_mark_rect(r->curr_dirty, x0, y0, x1, y1);
    if (bg_a > 0u) {
        for (int py = y0; py <= y1; py++) {
            if (py < 0 || py >= FPVOS_AR_CANVAS_H) continue;
            uint32_t *row = r->px + (size_t)py * FPVOS_AR_CANVAS_W;
            for (int px = x0; px <= x1; px++) {
                if (px < 0 || px >= FPVOS_AR_CANVAS_W) continue;
                row[px] = blend_over_u32(row[px], 4, 10, 18, bg_a);
            }
        }
    }
    const uint32_t fg = 0xff000000u | (rgb & 0x00ffffffu);
    for (int k = 0; k < len; k++) {
        const uint8_t *bm = ar_glyph_5x7(str[k]);
        for (int gy = 0; gy < 7; gy++) {
            for (int gx = 0; gx < 5; gx++) {
                if (!(bm[gy] & (0x10u >> gx))) continue;
                for (int sy = 0; sy < scale; sy++) {
                    const int py = y + gy * scale + sy;
                    if (py < 0 || py >= FPVOS_AR_CANVAS_H) continue;
                    for (int sx = 0; sx < scale; sx++) {
                        const int px = lx + gx * scale + sx;
                        if (px < 0 || px >= FPVOS_AR_CANVAS_W) continue;
                        r->px[(size_t)py * FPVOS_AR_CANVAS_W + (size_t)px] = fg;
                    }
                }
            }
        }
        lx += 6 * scale;
    }
}

static void draw_fill_rect(fpvos_ar_renderer *r, int x0, int y0, int x1, int y1, uint32_t rgb, uint8_t alpha) {
    if (alpha == 0u || x1 < 0 || y1 < 0 || x0 >= FPVOS_AR_CANVAS_W || y0 >= FPVOS_AR_CANVAS_H) return;
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 >= FPVOS_AR_CANVAS_W) x1 = FPVOS_AR_CANVAS_W - 1;
    if (y1 >= FPVOS_AR_CANVAS_H) y1 = FPVOS_AR_CANVAS_H - 1;
    if (x0 > x1 || y0 > y1) return;
    tile_mark_rect(r->curr_dirty, x0, y0, x1, y1);
    const uint8_t cr = (uint8_t)((rgb >> 16) & 0xffu);
    const uint8_t cg = (uint8_t)((rgb >> 8) & 0xffu);
    const uint8_t cb = (uint8_t)(rgb & 0xffu);
    for (int py = y0; py <= y1; py++) {
        uint32_t *row = r->px + (size_t)py * FPVOS_AR_CANVAS_W;
        for (int px = x0; px <= x1; px++) {
            row[px] = blend_over_u32(row[px], cr, cg, cb, alpha);
        }
    }
}

static void draw_gate_number(fpvos_ar_renderer *r, int num, int cx, int cy, uint32_t rgb) {
    char buf[16];
    snprintf(buf, sizeof buf, "%d", num);
    draw_text_pill(r, buf, cx, cy - 7, 2, 1, rgb, 165);
}

static void draw_race_hud(fpvos_ar_renderer *r, const fpvos_ar_race_text *rt, const fpvos_ar_look *look) {
    if (!rt) return;
    if (rt->perf_show) {
        char pbuf[64];
        snprintf(pbuf, sizeof pbuf, "AR %.1fMS %uT %s%s",
                 (double)rt->perf_us / 1000.0, rt->perf_tiles,
                 rt->perf_hw ? "OSD0" : "GFX1", rt->perf_low ? " LOW" : "");
        draw_text_pill(r, pbuf, 18, 16, 2, 0, look->accent, 180);
    }
    const int rx = FPVOS_AR_CANVAS_W - 18;
    int ry = 16;

    /* GPS satellite status pill (top-right): NO FIX / <8 red / <14 amber / >=14 plain */
    char gbuf[24];
    uint32_t gcol = look->text;
    if (rt->gps_fix < 2 || rt->gps_sats <= 0) {
        snprintf(gbuf, sizeof gbuf, "GPS NO FIX");
        gcol = 0xff4d40u;
    } else {
        snprintf(gbuf, sizeof gbuf, "GPS %d", rt->gps_sats);
        if (rt->gps_sats < 8) gcol = 0xff4d40u;
        else if (rt->gps_sats < 14) gcol = look->warn;
    }
    draw_text_pill(r, gbuf, rx, ry, 1, 2, gcol, 150);
    ry += 16;

    /* Lap / recording panel (top-right) */
    if (rt->recording) {
        char buf[32];
        snprintf(buf, sizeof buf, "REC %d GATES", rt->gates);
        draw_text_pill(r, buf, rx, ry, 2, 2, look->accent, 170);
        ry += 24;
    } else if (rt->show && !rt->summary_show && !rt->summary.show) {
        char buf[48], tb[20];
        if (rt->in_lap) {
            fpvos_ar_format_time(rt->lap_s, tb, sizeof tb);
            snprintf(buf, sizeof buf, "L%d %s", rt->lap_num, tb);
            draw_text_pill(r, buf, rx, ry, 2, 2, look->text, 170);
            ry += 24;
        } else if (rt->course[0]) {
            draw_text_pill(r, rt->course, rx, ry, 1, 2, look->data, 150);
            ry += 16;
        }
        if (rt->have_delta) {
            snprintf(buf, sizeof buf, "%+.2f", rt->delta_s);
            draw_text_pill(r, buf, rx, ry, 2, 2, rt->delta_s <= 0.0 ? look->accent : look->warn, 160);
            ry += 24;
        }
        if (rt->best_s > 0.0) {
            fpvos_ar_format_time(rt->best_s, tb, sizeof tb);
            snprintf(buf, sizeof buf, "BEST %s", tb);
            draw_text_pill(r, buf, rx, ry, 1, 2, look->data, 150);
        }
    }

    /* Top-center warning / flash banner */
    if (rt->no_heading) {
        draw_text_pill(r, "NO HEADING YET - FLY FORWARD", FPVOS_AR_CANVAS_W / 2, 22, 2, 1, look->warn, 185);
    } else if (rt->flash[0]) {
        draw_text_pill(r, rt->flash, FPVOS_AR_CANVAS_W / 2, 26, 2, 1, rt->flash_best ? look->accent : look->text, 185);
    }

    /* 15 s post-landing race summary card */
    if (rt->summary_show || rt->summary.show) {
        const fpvos_ar_summary *m = &rt->summary;
        const int n_laps = rt->summary_show ? rt->summary_laps : m->n_laps;
        const double best_s = rt->summary_show ? rt->summary_best_s : m->best;
        const double last_s = rt->summary_show ? rt->summary_last_s : m->last;
        const double rec_s = (rt->summary_show && rt->summary_all_best_s > 0.0)
                                 ? rt->summary_all_best_s
                                 : (m->before > 0.0 && (best_s <= 0.0 || m->before < best_s) ? m->before : best_s);
        const int new_best = rt->summary_show ? rt->summary_new_best : m->new_best;
        const char *course = (rt->summary_show && rt->summary_course[0]) ? rt->summary_course : m->course;

        /* Smooth fade-in (0.25 s) and fade-out (0.6 s) over the 15 s window */
        float fade = 1.0f;
        if (rt->summary_rem_s > 0.0) {
            const float sn = (float)(FPVOS_AR_SUMMARY_S - rt->summary_rem_s);
            const float fi = sn < 0.0f ? 0.0f : (sn > 0.25f ? 1.0f : sn / 0.25f);
            const float fo = rt->summary_rem_s > 0.6 ? 1.0f : (float)(rt->summary_rem_s / 0.6);
            fade = fi * fo;
            if (fade < 0.15f) fade = 0.15f;
        }

        const int cw = 440;
        const int has_bars = (n_laps > 0 && (m->n_laps > 0 || rt->summary_n_laps_s > 0));
        const int ch = n_laps > 0 ? (has_bars ? 152 : 120) : 104;
        const int x0 = (FPVOS_AR_CANVAS_W - cw) / 2;
        const int x1 = x0 + cw - 1;
        const int y0 = 172;
        const int y1 = y0 + ch - 1;

        /* Translucent dark card backing, 1 px accent border, and 3 px top accent bar */
        draw_fill_rect(r, x0, y0, x1, y1, 0x040a12u, (uint8_t)(205.0f * fade));
        draw_fill_rect(r, x0, y0, x1, y0 + 2, look->accent, (uint8_t)(240.0f * fade));
        draw_fill_rect(r, x0, y1, x1, y1, look->accent, (uint8_t)(120.0f * fade));
        draw_fill_rect(r, x0, y0 + 3, x0, y1 - 1, look->accent, (uint8_t)(120.0f * fade));
        draw_fill_rect(r, x1, y0 + 3, x1, y1 - 1, look->accent, (uint8_t)(120.0f * fade));

        /* Header: RACE SUMMARY + course name */
        draw_text_pill(r, "RACE SUMMARY", x0 + 16, y0 + 12, 2, 0, look->text, 0);
        if (course && course[0]) {
            char cbuf[26];
            snprintf(cbuf, sizeof cbuf, "%.25s", course);
            draw_text_pill(r, cbuf, x1 - 16, y0 + 16, 1, 2, look->data, 0);
        }
        draw_fill_rect(r, x0 + 14, y0 + 32, x1 - 14, y0 + 32, look->data, (uint8_t)(75.0f * fade));

        char buf[48], tb[20];
        if (n_laps > 0) {
            /* Row 1: LAPS <n> and optional NEW BEST badge */
            snprintf(buf, sizeof buf, "LAPS %d", n_laps);
            draw_text_pill(r, buf, x0 + 16, y0 + 42, 2, 0, look->text, 0);
            if (new_best) {
                draw_text_pill(r, "NEW BEST", x1 - 16, y0 + 42, 2, 2, look->accent, 140);
            } else if (m->avg > 0.0) {
                fpvos_ar_format_time(m->avg, tb, sizeof tb);
                snprintf(buf, sizeof buf, "AVG %s", tb);
                draw_text_pill(r, buf, x1 - 16, y0 + 42, 2, 2, look->data, 0);
            }

            /* Row 2: BEST and LAST */
            fpvos_ar_format_time(best_s, tb, sizeof tb);
            snprintf(buf, sizeof buf, "BEST %s", tb);
            draw_text_pill(r, buf, x0 + 16, y0 + 68, 2, 0, new_best ? look->accent : look->text, 0);

            fpvos_ar_format_time(last_s, tb, sizeof tb);
            snprintf(buf, sizeof buf, "LAST %s", tb);
            draw_text_pill(r, buf, x1 - 16, y0 + 68, 2, 2, look->text, 0);

            /* Row 3: RECORD (all-time best) and AVG (when NEW BEST took row 1 right) */
            if (rec_s > 0.0) {
                fpvos_ar_format_time(rec_s, tb, sizeof tb);
                snprintf(buf, sizeof buf, "RECORD %s", tb);
                draw_text_pill(r, buf, x0 + 16, y0 + 94, 2, 0, look->data, 0);
            }
            if (new_best && m->avg > 0.0) {
                fpvos_ar_format_time(m->avg, tb, sizeof tb);
                snprintf(buf, sizeof buf, "AVG %s", tb);
                draw_text_pill(r, buf, x1 - 16, y0 + 94, 2, 2, look->data, 0);
            }

            /* Compact lap-time bar strip along bottom of card */
            if (has_bars) {
                const double *larr = m->n_laps > 0 ? m->laps : rt->summary_laps_s;
                const int lcnt = m->n_laps > 0 ? m->n_laps : rt->summary_n_laps_s;
                const int shown = lcnt > 16 ? 16 : lcnt;
                const int start = lcnt - shown;
                double hi = 0.0, lo = 1e9;
                int best_idx = start;
                for (int i = start; i < lcnt; i++) {
                    if (larr[i] > hi) hi = larr[i];
                    if (larr[i] < lo) { lo = larr[i]; best_idx = i; }
                }
                const int area_w = cw - 32;
                const int gap = 4;
                int bw = (area_w - (shown - 1) * gap) / shown;
                if (bw > 24) bw = 24;
                if (bw < 4) bw = 4;
                const int base_y = y1 - 10;
                const int max_h = 26;
                for (int k = 0; k < shown; k++) {
                    const int idx = start + k;
                    const double f0 = (hi > lo) ? (0.35 + 0.65 * (larr[idx] - lo * 0.9) / (hi - lo * 0.9)) : 1.0;
                    int bh = (int)((f0 > 1.0 ? 1.0 : f0) * max_h + 0.5);
                    if (bh < 4) bh = 4;
                    const int bx0 = x0 + 16 + k * (bw + gap);
                    const int is_best = (idx == best_idx);
                    draw_fill_rect(r, bx0, base_y - bh, bx0 + bw - 1, base_y,
                                   is_best ? look->accent : look->data,
                                   (uint8_t)((is_best ? 235.0f : 175.0f) * fade));
                }
            }
        } else {
            /* Disarmed after gate pass(es) with 0 completed laps */
            draw_text_pill(r, "LAPS 0", x0 + cw / 2, y0 + 46, 2, 1, look->text, 0);
            if (rec_s > 0.0) {
                fpvos_ar_format_time(rec_s, tb, sizeof tb);
                snprintf(buf, sizeof buf, "RECORD %s", tb);
                draw_text_pill(r, buf, x0 + cw / 2, y0 + 74, 2, 1, look->data, 0);
            } else {
                draw_text_pill(r, "NO COMPLETED LAP", x0 + cw / 2, y0 + 74, 2, 1, look->data, 0);
            }
        }
    }
}

static void draw_offscreen_arrow(fpvos_ar_renderer *r, fpvos_ar_vec3 cdir, uint32_t rgb) {
    const double h = hypot(cdir.x, cdir.y);
    if (h < 1e-6) return;
    const float ux = (float)(cdir.x / h), uy = (float)(cdir.y / h);
    const float cx = FPVOS_AR_CANVAS_W * 0.5f, cy = FPVOS_AR_CANVAS_H * 0.5f;
    const float rx = cx - 44.0f, ry = cy - 32.0f;
    const float tx = fabsf(ux) > 1e-4f ? rx / fabsf(ux) : 1e9f;
    const float ty = fabsf(uy) > 1e-4f ? ry / fabsf(uy) : 1e9f;
    const float t = tx < ty ? tx : ty;
    const float tipx = cx + ux * t, tipy = cy + uy * t;
    const float px = -uy, py = ux;
    const float bx = tipx - ux * 18.0f, by = tipy - uy * 18.0f;
    draw_capsule(r, bx + px * 11.0f, by + py * 11.0f, tipx, tipy, 3.0f, 0x000000u, 0.7f, 0);
    draw_capsule(r, bx - px * 11.0f, by - py * 11.0f, tipx, tipy, 3.0f, 0x000000u, 0.7f, 0);
    draw_capsule(r, bx + px * 11.0f, by + py * 11.0f, tipx, tipy, 1.8f, rgb, 0.95f, 1);
    draw_capsule(r, bx - px * 11.0f, by - py * 11.0f, tipx, tipy, 1.8f, rgb, 0.95f, 1);
}

void fpvos_ar_render_init(fpvos_ar_renderer *r) {
    ar_tables_init();
    memset(r, 0, sizeof *r);
}

void fpvos_ar_render_clear(fpvos_ar_renderer *r) {
    for (int w = 0; w < FPVOS_AR_TILE_WORDS; w++) {
        uint64_t m = r->prev_dirty[w] | r->curr_dirty[w];
        while (m) {
            const int bit = __builtin_ctzll(m);
            m &= m - 1ull;
            const int idx = (w << 6) + bit;
            const int tx = idx % FPVOS_AR_TILES_X, ty = idx / FPVOS_AR_TILES_X;
            const int y0 = ty * FPVOS_AR_TILE_SZ;
            const int y1 = (y0 + FPVOS_AR_TILE_SZ < FPVOS_AR_CANVAS_H) ? (y0 + FPVOS_AR_TILE_SZ) : FPVOS_AR_CANVAS_H;
            for (int y = y0; y < y1; y++) {
                memset(r->px + (size_t)y * FPVOS_AR_CANVAS_W + (size_t)(tx * FPVOS_AR_TILE_SZ), 0, FPVOS_AR_TILE_SZ * 4u);
            }
        }
    }
    memset(r->prev_dirty, 0, sizeof r->prev_dirty);
    memset(r->curr_dirty, 0, sizeof r->curr_dirty);
    memset(r->union_dirty, 0, sizeof r->union_dirty);
}

void fpvos_ar_look_from_theme(fpvos_ar_look *look, int theme_idx) {
    static const struct { uint32_t text, data, accent, warn; } T[5] = {
        { 0xffffffu, 0x00e6ffu, 0xb3ff00u, 0xffb826u }, /* KESTREL */
        { 0xfff5e6u, 0xffb021u, 0xff6b1au, 0xffe838u }, /* EMBER */
        { 0xffffffu, 0x8fd4ffu, 0x00e6ffu, 0xffb826u }, /* ICE */
        { 0xffffffu, 0xcfd9deu, 0xffffffu, 0xffb826u }, /* MONO */
        { 0xffffffu, 0x7dc4ffu, 0xd46bffu, 0xffc42eu }, /* VIOLET */
    };
    if (theme_idx < 0 || theme_idx >= 5) theme_idx = 0;
    look->text = T[theme_idx].text;
    look->data = T[theme_idx].data;
    look->accent = T[theme_idx].accent;
    look->ghost = 0x7dc4ffu;
    look->warn = T[theme_idx].warn;
    look->glow_alpha = 0.5f;
    look->day_rim = 1;
    look->low_detail = 0;
}

void fpvos_ar_render_draw(fpvos_ar_renderer *r, const fpvos_ar_session *s, const fpvos_ar_pose *pose,
                          const fpvos_ar_race_text *rt, double t, const fpvos_ar_look *look) {
    ar_tables_init();
    const uint64_t t0 = render_now_us();

    /* Clear only tiles drawn on the previous frame */
    for (int w = 0; w < FPVOS_AR_TILE_WORDS; w++) {
        uint64_t m = r->prev_dirty[w];
        while (m) {
            const int bit = __builtin_ctzll(m);
            m &= m - 1ull;
            const int idx = (w << 6) + bit;
            const int tx = idx % FPVOS_AR_TILES_X, ty = idx / FPVOS_AR_TILES_X;
            const int y0 = ty * FPVOS_AR_TILE_SZ;
            const int y1 = (y0 + FPVOS_AR_TILE_SZ < FPVOS_AR_CANVAS_H) ? (y0 + FPVOS_AR_TILE_SZ) : FPVOS_AR_CANVAS_H;
            for (int y = y0; y < y1; y++) {
                memset(r->px + (size_t)y * FPVOS_AR_CANVAS_W + (size_t)(tx * FPVOS_AR_TILE_SZ), 0, FPVOS_AR_TILE_SZ * 4u);
            }
        }
    }
    memset(r->curr_dirty, 0, sizeof r->curr_dirty);

    if (s && pose && pose->att && pose->north && pose->pos && s->n_gates > 0) {
        /* Half-res lens matching 960x540 canvas */
        fpvos_ar_lens lens = s->cfg.lens;
        const double sx = (double)FPVOS_AR_CANVAS_W / (double)(lens.w > 0 ? lens.w : 1920);
        lens.w = FPVOS_AR_CANVAS_W;
        lens.h = FPVOS_AR_CANVAS_H;
        lens.f *= sx;
        lens.cx *= sx;
        lens.cy *= sx;

        const float ga = look->glow_alpha > 0.05f ? look->glow_alpha : 0.5f;
        const int next = s->race.next_gate;

        /* Racing line between consecutive gates */
        if (s->line_on && !s->recording && s->n_gates >= 2) {
            fpvos_ar_vec3 line_pts[FPVOS_AR_MAX_GATES + 1];
            for (int i = 0; i < s->n_gates; i++) {
                line_pts[i] = ar_v3(s->gates[i].c.x, s->gates[i].c.y, s->gates[i].c.z + AR_LINE_BELOW_M);
            }
            line_pts[s->n_gates] = line_pts[0];
            draw_world_polyline(r, &lens, pose, line_pts, s->n_gates + 1, 0,
                                0.14, 1.0f, 3.0f, look->data, 0.35f * ga, 1, look->low_detail);
        }

        /* Draw gates (farther/non-next first, next gate on top) */
        fpvos_ar_vec3 hoop_pts[AR_HOOP_STEPS];
        for (int pass = 0; pass < 2; pass++) {
            for (int i = 0; i < s->n_gates; i++) {
                const int is_next = (!s->recording && i == next);
                if ((pass == 0 && is_next) || (pass == 1 && !is_next)) continue;

                const fpvos_ar_gate_ned *g = &s->gates[i];
                const double dist = ar_vnorm(ar_vsub(g->c, pose->p));
                const uint32_t col = is_next ? look->accent : look->data;
                const float fade = is_next ? 1.0f : (dist > 150.0 ? 0.35f : 0.65f);
                const int gate_close = (dist < g->size * 1.25);
                const int steps = dist > 55.0 ? 16 : (dist > 22.0 ? 24 : 36);

                make_hoop(g, 1.0, hoop_pts, steps);
                ar_p2 hp2[64];
                uint8_t hok[64];
                const int hn = project_world_polyline(&lens, pose, hoop_pts, steps, hp2, hok);

                if (hn >= 2) {
                    /* Dark contrast rim in day mode */
                    if (look->day_rim) {
                        stroke_projected_polyline(r, hp2, hok, hn, 1,
                                                  0.26, 2.2f, look->low_detail ? 4.5f : 6.0f,
                                                  0x000000u, 0.55f * fade, 0, look->low_detail);
                    }
                    /* Soft glow halo (skipped in low_detail or when gate is huge/close) */
                    if (!look->low_detail && !gate_close) {
                        stroke_projected_polyline(r, hp2, hok, hn, 1,
                                                  0.30, 2.5f, 9.0f, col, 0.45f * ga * fade, 1, 0);
                    }
                    /* Bright hoop core */
                    stroke_projected_polyline(r, hp2, hok, hn, 1,
                                              0.10, 1.2f, look->low_detail ? 3.5f : 4.5f,
                                              is_next ? 0xffffffu : col, 0.92f * fade, 1, look->low_detail);
                }

                /* Sliding inner ring on next gate */
                if (is_next && !look->low_detail && !gate_close) {
                    const double ph = fmod(t * 0.9, 1.0);
                    const double sc = 0.92 - 0.55 * ph;
                    make_hoop(g, sc, hoop_pts, 24);
                    draw_world_polyline(r, &lens, pose, hoop_pts, 24, 1,
                                        0.06, 0.8f, 2.5f, col, (float)(0.55 * (1.0 - ph)) * ga, 1, 0);
                }

                /* Gate number badge above top of hoop */
                const fpvos_ar_vec3 top = ar_v3(g->c.x, g->c.y, g->c.z - g->size * 0.58);
                const fpvos_ar_vec3 ctop = ar_rotate(ar_qconj(pose->q), ar_vsub(top, pose->p));
                double u = 0.0, v = 0.0;
                if (ar_vnorm(ctop) > AR_NEAR_M && ar_lens_project(&lens, ctop, &u, &v) &&
                    ar_lens_inside(&lens, u, v, 12.0)) {
                    draw_gate_number(r, i + 1, (int)lround(u), (int)lround(v), col);
                }

                /* Off-screen arrow for next gate */
                if (is_next) {
                    const fpvos_ar_vec3 cc = ar_rotate(ar_qconj(pose->q), ar_vsub(g->c, pose->p));
                    double cu = 0.0, cv = 0.0;
                    if (!ar_lens_project(&lens, cc, &cu, &cv) || !ar_lens_inside(&lens, cu, cv, 16.0)) {
                        draw_offscreen_arrow(r, cc, col);
                    }
                }

                /* Pass flash ring */
                const double age = t - s->pass_t[i];
                if (age >= 0.0 && age < AR_STREAK_S) {
                    const float pf = (float)(1.0 - age / AR_STREAK_S);
                    make_hoop(g, 1.0 + 0.35 * (age / AR_STREAK_S), hoop_pts, 32);
                    draw_world_polyline(r, &lens, pose, hoop_pts, 32, 1,
                                        0.16, 1.5f, look->low_detail ? 3.5f : 5.5f,
                                        0xffffffu, 0.85f * pf, 1, look->low_detail);
                }
            }
        }

        /* Best-lap ghost beacon */
        fpvos_ar_vec3 gp;
        if (s->ghost_on && !s->recording && fpvos_ar_race_ghost_at(&s->race, t, &gp)) {
            const fpvos_ar_vec3 gc = ar_rotate(ar_qconj(pose->q), ar_vsub(gp, pose->p));
            const double gd = ar_vnorm(gc);
            double gu = 0.0, gv = 0.0;
            if (gd > AR_GHOST_NEAR_M && ar_lens_project(&lens, gc, &gu, &gv) && ar_lens_inside(&lens, gu, gv, 8.0)) {
                const float rad = (float)(lens.f * 0.45 / gd);
                const float rr = rad < 3.0f ? 3.0f : (rad > 14.0f ? 14.0f : rad);
                draw_capsule(r, (float)gu - rr, (float)gv, (float)gu + rr, (float)gv, 2.0f, look->ghost, 0.85f, 1);
                draw_capsule(r, (float)gu, (float)gv - rr, (float)gu, (float)gv + rr, 2.0f, look->ghost, 0.85f, 1);
            }
        }
    }

    draw_race_hud(r, rt, look);

    uint32_t cnt = 0u;
    for (int w = 0; w < FPVOS_AR_TILE_WORDS; w++) {
        r->union_dirty[w] = r->prev_dirty[w] | r->curr_dirty[w];
        r->prev_dirty[w] = r->curr_dirty[w];
        cnt += (uint32_t)__builtin_popcountll(r->union_dirty[w]);
    }
    r->dirty_tiles = cnt;
    r->last_render_us = (uint32_t)(render_now_us() - t0);
}

static inline uint32_t hud_over_ar(uint32_t ar_px, uint32_t hud_px) {
    const uint8_t ha = (uint8_t)(hud_px >> 24);
    if (ha == 0u) return ar_px;
    if (ha == 255u || (ar_px >> 24) == 0u) return hud_px;
    return blend_over_u32(ar_px, (uint8_t)(hud_px >> 16), (uint8_t)(hud_px >> 8), (uint8_t)hud_px, ha);
}

void fpvos_ar_render_blit_1080p(const fpvos_ar_renderer *r, uint32_t *dst_1080p,
                                const uint32_t *hud_over_1080p, fpvos_ink *out_ink) {
    if (!r || !dst_1080p) return;
    for (int w = 0; w < FPVOS_AR_TILE_WORDS; w++) {
        uint64_t m = r->union_dirty[w];
        while (m) {
            const int bit = __builtin_ctzll(m);
            m &= m - 1ull;
            const int idx = (w << 6) + bit;
            const int tx = idx % FPVOS_AR_TILES_X, ty = idx / FPVOS_AR_TILES_X;
            const int sx0 = tx * FPVOS_AR_TILE_SZ;
            const int sy0 = ty * FPVOS_AR_TILE_SZ;
            const int sy1 = (sy0 + FPVOS_AR_TILE_SZ < FPVOS_AR_CANVAS_H) ? (sy0 + FPVOS_AR_TILE_SZ) : FPVOS_AR_CANVAS_H;
            const int dx0 = sx0 * 2;
            const int dx1 = dx0 + FPVOS_AR_TILE_SZ * 2;

            for (int sy = sy0; sy < sy1; sy++) {
                const uint32_t *src = r->px + (size_t)sy * FPVOS_AR_CANVAS_W + (size_t)sx0;
                const int dy0 = sy * 2;
                uint32_t *d0 = dst_1080p + (size_t)dy0 * FPVOS_INK_W + (size_t)dx0;
                uint32_t *d1 = d0 + FPVOS_INK_W;
                if (out_ink) {
                    fpvos_ink_add(out_ink, dy0, dx0, dx1);
                    fpvos_ink_add(out_ink, dy0 + 1, dx0, dx1);
                }

                if (!hud_over_1080p) {
#if AR_HAS_NEON
                    uint32x4_t a = vld1q_u32(src);
                    uint32x4_t b = vld1q_u32(src + 4);
                    uint32x4_t a0 = vzip1q_u32(a, a), a1 = vzip2q_u32(a, a);
                    uint32x4_t b0 = vzip1q_u32(b, b), b1 = vzip2q_u32(b, b);
                    vst1q_u32(d0, a0); vst1q_u32(d0 + 4, a1); vst1q_u32(d0 + 8, b0); vst1q_u32(d0 + 12, b1);
                    vst1q_u32(d1, a0); vst1q_u32(d1 + 4, a1); vst1q_u32(d1 + 8, b0); vst1q_u32(d1 + 12, b1);
#else
                    for (int k = 0; k < FPVOS_AR_TILE_SZ; k++) {
                        const uint32_t v = src[k];
                        d0[k * 2] = v; d0[k * 2 + 1] = v;
                        d1[k * 2] = v; d1[k * 2 + 1] = v;
                    }
#endif
                } else {
                    const uint32_t *h0 = hud_over_1080p + (size_t)dy0 * FPVOS_INK_W + (size_t)dx0;
                    const uint32_t *h1 = h0 + FPVOS_INK_W;
#if AR_HAS_NEON
                    const uint32x4_t or0 = vorrq_u32(vorrq_u32(vld1q_u32(h0), vld1q_u32(h0 + 4)),
                                                     vorrq_u32(vld1q_u32(h0 + 8), vld1q_u32(h0 + 12)));
                    const uint32x4_t or1 = vorrq_u32(vorrq_u32(vld1q_u32(h1), vld1q_u32(h1 + 4)),
                                                     vorrq_u32(vld1q_u32(h1 + 8), vld1q_u32(h1 + 12)));
                    const uint32_t m0 = vmaxvq_u32(or0) >> 24;
                    const uint32_t m1 = vmaxvq_u32(or1) >> 24;
                    if ((m0 | m1) == 0u) {
                        uint32x4_t a = vld1q_u32(src);
                        uint32x4_t b = vld1q_u32(src + 4);
                        uint32x4_t a0 = vzip1q_u32(a, a), a1 = vzip2q_u32(a, a);
                        uint32x4_t b0 = vzip1q_u32(b, b), b1 = vzip2q_u32(b, b);
                        vst1q_u32(d0, a0); vst1q_u32(d0 + 4, a1); vst1q_u32(d0 + 8, b0); vst1q_u32(d0 + 12, b1);
                        vst1q_u32(d1, a0); vst1q_u32(d1 + 4, a1); vst1q_u32(d1 + 8, b0); vst1q_u32(d1 + 12, b1);
                    } else {
                        if (m0 == 0u) {
                            uint32x4_t a = vld1q_u32(src);
                            uint32x4_t b = vld1q_u32(src + 4);
                            vst1q_u32(d0, vzip1q_u32(a, a)); vst1q_u32(d0 + 4, vzip2q_u32(a, a));
                            vst1q_u32(d0 + 8, vzip1q_u32(b, b)); vst1q_u32(d0 + 12, vzip2q_u32(b, b));
                        } else {
                            for (int k = 0; k < FPVOS_AR_TILE_SZ; k++) {
                                const uint32_t v = src[k];
                                d0[k * 2]     = hud_over_ar(v, h0[k * 2]);
                                d0[k * 2 + 1] = hud_over_ar(v, h0[k * 2 + 1]);
                            }
                        }
                        if (m1 == 0u) {
                            uint32x4_t a = vld1q_u32(src);
                            uint32x4_t b = vld1q_u32(src + 4);
                            vst1q_u32(d1, vzip1q_u32(a, a)); vst1q_u32(d1 + 4, vzip2q_u32(a, a));
                            vst1q_u32(d1 + 8, vzip1q_u32(b, b)); vst1q_u32(d1 + 12, vzip2q_u32(b, b));
                        } else {
                            for (int k = 0; k < FPVOS_AR_TILE_SZ; k++) {
                                const uint32_t v = src[k];
                                d1[k * 2]     = hud_over_ar(v, h1[k * 2]);
                                d1[k * 2 + 1] = hud_over_ar(v, h1[k * 2 + 1]);
                            }
                        }
                    }
#else
                    uint32_t h_or = 0u;
                    for (int k = 0; k < FPVOS_AR_TILE_SZ * 2; k++) h_or |= h0[k] | h1[k];
                    if ((h_or >> 24) == 0u) {
                        for (int k = 0; k < FPVOS_AR_TILE_SZ; k++) {
                            const uint32_t v = src[k];
                            d0[k * 2] = v; d0[k * 2 + 1] = v;
                            d1[k * 2] = v; d1[k * 2 + 1] = v;
                        }
                    } else {
                        for (int k = 0; k < FPVOS_AR_TILE_SZ; k++) {
                            const uint32_t v = src[k];
                            d0[k * 2]     = hud_over_ar(v, h0[k * 2]);
                            d0[k * 2 + 1] = hud_over_ar(v, h0[k * 2 + 1]);
                            d1[k * 2]     = hud_over_ar(v, h1[k * 2]);
                            d1[k * 2 + 1] = hud_over_ar(v, h1[k * 2 + 1]);
                        }
                    }
#endif
                }
            }
        }
    }
}

void fpvos_ar_render_composite_spans(const fpvos_ar_renderer *r, uint32_t *dst_1080p,
                                     const uint32_t *hud_over_1080p, const fpvos_ink *spans) {
    if (!dst_1080p || !hud_over_1080p || !spans) return;
    if (!r) {
        fpvos_ink_copy(dst_1080p, hud_over_1080p, spans);
        return;
    }
    for (int y = 0; y < FPVOS_INK_H; y++) {
        const int ty = y >> 4;
        const int row_base = ty * FPVOS_AR_TILES_X;
        const uint32_t *ar_row = r->px + (size_t)(y >> 1) * FPVOS_AR_CANVAS_W;
        uint32_t *dst_row = dst_1080p + (size_t)y * FPVOS_INK_W;
        const uint32_t *hud_row = hud_over_1080p + (size_t)y * FPVOS_INK_W;
        for (int s = 0; s < 2; s++) {
            const int x0 = spans->from[y][s], x1 = spans->to[y][s];
            if (x0 >= x1) continue;
            /* Fast path: if no AR tile is live across this span, just copy the HUD row */
            const int tx0 = x0 >> 4, tx1 = (x1 - 1) >> 4;
            int has_ar = 0;
            for (int tx = tx0; tx <= tx1; tx++) {
                const int idx = row_base + tx;
                if (r->prev_dirty[idx >> 6] & (1ull << (idx & 63))) {
                    has_ar = 1;
                    break;
                }
            }
            if (!has_ar) {
                memcpy(dst_row + x0, hud_row + x0, (size_t)(x1 - x0) * 4u);
                continue;
            }
            int x = x0;
            if ((x & 1) && x < x1) {
                const uint32_t ar = ar_row[x >> 1];
                const uint32_t h = hud_row[x];
                dst_row[x] = (ar == 0u) ? h : ((h == 0u) ? ar : hud_over_ar(ar, h));
                x++;
            }
            for (; x + 1 < x1; x += 2) {
                const uint32_t ar = ar_row[x >> 1];
                const uint32_t h0 = hud_row[x];
                const uint32_t h1 = hud_row[x + 1];
                if (ar == 0u) {
                    dst_row[x] = h0;
                    dst_row[x + 1] = h1;
                } else {
                    dst_row[x]     = (h0 == 0u) ? ar : hud_over_ar(ar, h0);
                    dst_row[x + 1] = (h1 == 0u) ? ar : hud_over_ar(ar, h1);
                }
            }
            if (x < x1) {
                const uint32_t ar = ar_row[x >> 1];
                const uint32_t h = hud_row[x];
                dst_row[x] = (ar == 0u) ? h : ((h == 0u) ? ar : hud_over_ar(ar, h));
            }
        }
    }
}
