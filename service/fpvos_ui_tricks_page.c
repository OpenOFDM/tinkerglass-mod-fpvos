/*
 * fpvos_ui_tricks_page.c — see fpvos_ui_tricks_page.h.
 *
 * Parts of this file are ported from kestrel-gnd, the receiver of fpvOS (https://github.com/gehee/kestrel-gnd):
 * hud/hud_tricks.cpp, hud/hud_trick_library.cpp.
 * Copyright (C) 2026 gehee and the kestrel-gnd contributors.
 * Those parts are free software under the GNU General Public License, version 3, as published by the Free
 * Software Foundation, and come WITHOUT ANY WARRANTY; see LICENSES/GPL-3.0-only.txt. Changed for this mod
 * since 2026-12-31.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later AND GPL-3.0-only
 */
#include "fpvos_ui_tricks_page.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define W   FPVOS_UI_HUD_W
#define H   FPVOS_UI_HUD_H
#define PI_ 3.14159265f

#define LIME  0xb3ff00u
#define CYAN  0x00e6ffu
#define GOLD  0xffb021u
#define WHITE 0xffffffu
#define RED_  0xff4d40u
#define DARK  0x00080eu

/* A word as drawn at one size: three layers, how much of a pixel each covers: the letters, the dark edge round them, the glow round that */
typedef struct {
    char     s[96];
    int      px, w, h, pad, cap, wide; /* wide: the letters' own advance */
    unsigned used;
    uint8_t *m; /* 3 bytes a pixel */
    size_t   room;
} word_t;
typedef struct { float x, y, vx, vy, age, life, size; uint32_t rgb; int ember; } spark_t;
#define WORDS  24
#define SPARKS 300
struct fpvos_tricks_page {
    const fpvos_ui_hud *hud;
    word_t   word[WORDS];
    unsigned clock;
    uint8_t *line;    /* a word's letters while it is made */
    spark_t  spark[SPARKS];
    int      sparks;
    int64_t  trick_ms, bank_ms, best_ms, ember_ms, last_ms;
    int      path_of, path_n;
    fpvos_move_pose path[400];
};
#define LINE_W 1600
#define LINE_H 200
#define GUARD  24 /* empty rows above and below it: the glow looks that far */

fpvos_tricks_page *fpvos_tricks_page_open(const fpvos_ui_hud *h) {
    fpvos_tricks_page *p = calloc(1, sizeof *p);
    if (!p) return NULL;
    p->hud = h, p->path_of = -1;
    p->line = calloc(LINE_W, LINE_H + 2 * GUARD);
    if (!p->line) { free(p); return NULL; }
    return p;
}
void fpvos_tricks_page_close(fpvos_tricks_page *p) {
    if (!p) return;
    for (int i = 0; i < WORDS; i++) free(p->word[i].m);
    free(p->line);
    free(p);
}

/* ---- drawing: straight alpha over what is there ---- */

typedef struct {
    fpvos_tricks_page *p;
    uint32_t    *px;
    fpvos_ink *on;                 /* NULL: nobody asks */
    int          x0, y0, x1, y1;     /* nothing outside, x1 and y1 included */
    float        a, b, c, d, e, f;   /* x' = a x + c y + e, y' = b x + d y + f */
} pen_t;

/* x0..x1 and y0..y1, both ends included */
static void mark(fpvos_ink *k, int x0, int y0, int x1, int y1) {
    for (int y = y0; y <= y1; y++) fpvos_ink_add(k, y, x0, x1 + 1);
}

static float clamp01(float v) { return v < 0 ? 0 : v > 1 ? 1 : v; }
static float ease_out(float t) { t = 1 - clamp01(t); return 1 - t * t * t; }
static float ease_in_out(float t) { t = clamp01(t); return t < 0.5f ? 4 * t * t * t : 1 - powf(-2 * t + 2, 3) * 0.5f; }
static float ease_back(float t) { const float u = clamp01(t) - 1; return 1 + 2.70158f * u * u * u + 1.70158f * u * u; }

static inline void put(uint32_t *d, uint32_t rgb, unsigned a) {
    const uint32_t s = *d;
    if (!a) return;
    if (!(s >> 24) || a >= 255) { *d = rgb | (uint32_t)(a > 255 ? 255 : a) << 24; return; }
    const unsigned dw = (s >> 24) * (255 - a) / 255, oa = a + dw;
    *d = (uint32_t)oa << 24 | (((rgb >> 16 & 255) * a + (s >> 16 & 255) * dw + oa / 2) / oa) << 16 |
         (((rgb >> 8 & 255) * a + (s >> 8 & 255) * dw + oa / 2) / oa) << 8 | ((rgb & 255) * a + (s & 255) * dw + oa / 2) / oa;
}

/* A run of pixels: mostly there is nothing yet, and then it is only written. `ramp`: a colour with its alpha for each, else `one` for all */
static void run(uint32_t *d, int n, uint32_t one, const uint32_t *ramp) {
    for (int i = 0; i < n; i += 32) {
        const int m = n - i < 32 ? n - i : 32;
        uint32_t any = 0;
        for (int k = 0; k < m; k++) any |= d[i + k];
        if (any) for (int k = 0; k < m; k++) { const uint32_t c = ramp ? ramp[i + k] : one; put(&d[i + k], c & 0xffffffu, c >> 24); }
        else if (ramp) memcpy(d + i, ramp + i, (size_t)m * 4u);
        else for (int k = 0; k < m; k++) d[i + k] = one;
    }
}

static pen_t pen_of(fpvos_tricks_page *p, uint32_t *px, fpvos_ink *on) { return (pen_t){ p, px, on, 0, 0, W - 1, H - 1, 1, 0, 0, 1, 0, 0 }; }
/* scaled and turned about a point, on top of what the pen does already */
static pen_t about(pen_t q, float x, float y, float sx, float sy, float rot) {
    const float cs = cosf(rot), sn = sinf(rot), a = cs * sx, b = sn * sx, c = -sn * sy, d = cs * sy, e = x - a * x - c * y, f = y - b * x - d * y;
    pen_t r = q;
    r.a = q.a * a + q.c * b, r.b = q.b * a + q.d * b, r.c = q.a * c + q.c * d, r.d = q.b * c + q.d * d;
    r.e = q.a * e + q.c * f + q.e, r.f = q.b * e + q.d * f + q.f;
    return r;
}

/* What of a box is inside; 0: nothing. The box is marked */
static int inside(const pen_t *q, float fx0, float fy0, float fx1, float fy1, int box[4]) {
    if (!(fx1 >= (float)q->x0 && fx0 <= (float)q->x1 && fy1 >= (float)q->y0 && fy0 <= (float)q->y1)) return 0;
    box[0] = (int)fmaxf((float)q->x0, floorf(fx0)), box[1] = (int)fmaxf((float)q->y0, floorf(fy0));
    box[2] = (int)fminf((float)q->x1, ceilf(fx1)), box[3] = (int)fminf((float)q->y1, ceilf(fy1));
    if (q->on) mark(q->on, box[0], box[1], box[2], box[3]);
    return 1;
}

/* a convex shape, its edges smoothed */
static void poly(const pen_t *q, const float *v, int n, uint32_t rgb, float al) {
    float x[32], y[32], nx[32], ny[32], k[32], lx = 1e9f, ly = 1e9f, hx = -1e9f, hy = -1e9f, area = 0;
    if (al <= 0.003f || n > 32) return;
    for (int i = 0; i < n; i++) {
        x[i] = q->a * v[2 * i] + q->c * v[2 * i + 1] + q->e, y[i] = q->b * v[2 * i] + q->d * v[2 * i + 1] + q->f;
        lx = fminf(lx, x[i]), hx = fmaxf(hx, x[i]), ly = fminf(ly, y[i]), hy = fmaxf(hy, y[i]);
    }
    int box[4];
    if (!inside(q, lx - 1, ly - 1, hx + 1, hy + 1, box)) return;
    for (int i = 0; i < n; i++) { const int j = (i + 1) % n; area += x[i] * y[j] - x[j] * y[i]; }
    const float turn = area < 0 ? -1.0f : 1.0f;
    int m = 0;
    for (int i = 0; i < n; i++) { /* how far inside of each edge */
        const int j = (i + 1) % n;
        const float dx = x[j] - x[i], dy = y[j] - y[i], l = sqrtf(dx * dx + dy * dy);
        if (l < 0.01f) continue;
        nx[m] = -dy / l * turn, ny[m] = dx / l * turn, k[m] = -(nx[m] * x[i] + ny[m] * y[i]), m++;
    }
    const unsigned full = (unsigned)(255.0f * clamp01(al) + 0.5f);
    for (int j = box[1]; j <= box[3]; j++) {
        const float cy = (float)j + 0.5f;
        float from = (float)box[0], to = (float)box[2] + 1, sure = from, until = to; /* from..to: any of it; sure..until: all of it */
        int none = 0;
        for (int i = 0; i < m; i++) {
            const float at = ny[i] * cy + k[i];
            if (fabsf(nx[i]) < 1e-5f) {
                if (at < -0.5f) none = 1;
                if (at < 0.5f) sure = 1e9f;
                continue;
            }
            const float edge = (-0.5f - at) / nx[i], in = (0.5f - at) / nx[i];
            if (nx[i] > 0) from = fmaxf(from, edge - 0.5f), sure = fmaxf(sure, in - 0.5f);
            else to = fminf(to, edge + 0.5f), until = fminf(until, in + 0.5f);
        }
        if (none || from >= to) continue;
        uint32_t *row = q->px + (size_t)j * W;
        const int s0 = sure < 1e8f ? (int)ceilf(sure) : W, s1 = (int)floorf(until); /* s0 to s1 - 1: all of each */
        if (s1 > s0 && full) run(row + s0, s1 - s0, rgb | full << 24, NULL);
        for (int i = (int)from; i <= box[2] && (float)i < to; i++) {
            if (s1 > s0 && i == s0) i = s1;
            if (i > box[2] || (float)i >= to) break;
            float c = 1;
            for (int e = 0; e < m; e++) c = fminf(c, nx[e] * ((float)i + 0.5f) + ny[e] * cy + k[e] + 0.5f);
            if (c > 0) put(&row[i], rgb, (unsigned)((float)full * c + 0.5f));
        }
    }
}
static void box_(const pen_t *q, float x, float y, float w, float h, uint32_t rgb, float a) {
    const float v[8] = { x, y, x + w, y, x + w, y + h, x, y + h };
    poly(q, v, 4, rgb, a);
}
static void frame(const pen_t *q, float x, float y, float w, float h, float t, uint32_t rgb, float a) {
    box_(q, x, y, w, t, rgb, a), box_(q, x, y + h - t, w, t, rgb, a), box_(q, x, y + t, t, h - 2 * t, rgb, a), box_(q, x + w - t, y + t, t, h - 2 * t, rgb, a);
}
static void line(const pen_t *q, float x0, float y0, float x1, float y1, float w, uint32_t rgb, float a) {
    const float dx = x1 - x0, dy = y1 - y0, l = sqrtf(dx * dx + dy * dy);
    if (l < 0.01f) return;
    const float nx = -dy / l * w * 0.5f, ny = dx / l * w * 0.5f;
    const float v[8] = { x0 + nx, y0 + ny, x1 + nx, y1 + ny, x1 - nx, y1 - ny, x0 - nx, y0 - ny };
    poly(q, v, 4, rgb, a);
}
/* full in the middle, nothing at r */
static void glow(const pen_t *q, float x, float y, float r, uint32_t rgb, float a) {
    int b[4];
    if (a <= 0.003f || r <= 0.5f || !inside(q, x - r, y - r, x + r, y + r, b)) return;
    for (int j = b[1]; j <= b[3]; j++) for (int i = b[0]; i <= b[2]; i++) {
        const float dx = (float)i + 0.5f - x, dy = (float)j + 0.5f - y, d2 = dx * dx + dy * dy;
        if (d2 < r * r) put(&q->px[j * W + i], rgb, (unsigned)(255.0f * clamp01(a) * (1 - sqrtf(d2) / r)));
    }
}
/* clockwise from the top, `part` of the way round */
static void ring(const pen_t *q, float x, float y, float r, float thick, float part, uint32_t rgb, float a) {
    const float o = r + thick / 2 + 1;
    int b[4];
    if (a <= 0.003f || part <= 0 || !inside(q, x - o, y - o, x + o, y + o, b)) return;
    for (int j = b[1]; j <= b[3]; j++) for (int i = b[0]; i <= b[2]; i++) {
        const float dx = (float)i + 0.5f - x, dy = (float)j + 0.5f - y, d = sqrtf(dx * dx + dy * dy), c = clamp01(thick / 2 - fabsf(d - r) + 0.5f);
        if (c <= 0) continue;
        if (part < 1) {
            float t = atan2f(dx, -dy) / (2 * PI_);
            if (t < 0) t += 1;
            if (t > part) continue;
        }
        put(&q->px[j * W + i], rgb, (unsigned)(255.0f * clamp01(a) * c + 0.5f));
    }
}
/* along the picture's edges, `d` deep */
static void edges(const pen_t *q, float d, uint32_t rgb, float a) {
    const int n = (int)d;
    static uint32_t in[H], out[H]; /* from the edge on, and up to it */
    if (q->on) fpvos_ink_full(q->on);
    for (int i = 0; i < n; i++) {
        const uint32_t c = (uint32_t)(255.0f * clamp01(a) * (1 - ((float)i + 0.5f) / d));
        in[i] = out[n - 1 - i] = c ? rgb | c << 24 : 0u;
    }
    for (int j = 0; j < H; j++) {
        const int v = j < H - 1 - j ? j : H - 1 - j, k = v < n ? v : n; /* so far in from both sides it is the side's, then the top's */
        uint32_t *row = q->px + (size_t)j * W;
        run(row, k, 0, in);
        if (v < n) run(row + k, W - 2 * k, in[v], NULL);
        run(row + W - k, k, 0, out + n - k);
    }
}

/* ---- words ---- */

static float letters_w(const fpvos_ui_hud *h, const char *s, float px) {
    float w = 0;
    fpvos_ui_letter l;
    for (; *s; s++) if (fpvos_ui_hud_letter(h, (uint8_t)*s, &l)) w += (float)l.advance * px / (float)l.px;
    return w;
}

static word_t *word(fpvos_tricks_page *p, const char *s, int px) {
    word_t *k = &p->word[0];
    for (int i = 0; i < WORDS; i++) {
        word_t *o = &p->word[i];
        if (o->m && o->px == px && !strcmp(o->s, s)) { o->used = ++p->clock; return o; }
        if (o->used < k->used) k = o;
    }
    const float r = fmaxf(1.5f, (float)px * 0.06f), g = (float)px * 0.12f;
    const int pad = (int)ceilf(g) + 2, w = (int)ceilf(letters_w(p->hud, s, (float)px)) + 2 * pad + 2, h = (int)((float)px * 1.35f) + 2 * pad;
    if (strlen(s) >= sizeof k->s || w > LINE_W || h > LINE_H) return NULL;
    const size_t need = (size_t)w * h * 3u;
    if (need > k->room) {
        uint8_t *m = realloc(k->m, need);
        if (!m) return NULL;
        k->m = m, k->room = need;
    }
    snprintf(k->s, sizeof k->s, "%s", s);
    k->px = px, k->w = w, k->h = h, k->pad = pad, k->cap = pad + px, k->used = ++p->clock; /* cap: the row of the baseline */
    k->wide = (int)lroundf(letters_w(p->hud, s, (float)px));
    memset(p->line, 0, (size_t)w * (h + 2 * GUARD));
    uint8_t *letters = p->line + (size_t)w * GUARD;
    float pen = (float)pad;
    for (; *s; s++) {
        fpvos_ui_letter l;
        if (!fpvos_ui_hud_letter(p->hud, (uint8_t)*s, &l)) continue;
        /* made smaller (or larger) across, then down: each of our pixels is the mean of what it covers of the letter */
        static uint16_t across[160][256];
        const float sc = (float)px / (float)l.px, x0 = pen + (float)l.x * sc, y0 = (float)k->cap + (float)l.y * sc, reach = sc < 1 ? 0.5f / sc : 0.5f;
        const int i0 = (int)floorf(x0), i1 = (int)(x0 + (float)l.w * sc) + 1, j0 = (int)floorf(y0), j1 = (int)(y0 + (float)l.h * sc) + 1;
        pen += (float)l.advance * sc;
        if (!l.w || l.h > 160 || i1 - i0 >= 256) continue;
        for (int side = 0; side < 2; side++) for (int o = side ? j0 : i0; o <= (side ? j1 : i1); o++) {
            const int n = side ? l.h : l.w;
            const float mid = ((float)o + 0.5f - (side ? y0 : x0)) / sc, a = mid - reach, b = mid + reach;
            int m0 = (int)floorf(a), m1 = (int)ceilf(b) - 1;
            unsigned part[16], many = 0;
            if (m0 < 0) m0 = 0;
            if (m1 >= n) m1 = n - 1;
            if (m1 - m0 >= 16) m1 = m0 + 15;
            for (int m = m0; m <= m1; m++) part[many++] = (unsigned)(256.0f * fmaxf(0, fminf(b, (float)m + 1) - fmaxf(a, (float)m)) / (2 * reach) + 0.5f);
            if (!side) {
                for (int y = 0; y < l.h; y++) {
                    unsigned sum = 0;
                    for (unsigned m = 0; m < many; m++) sum += part[m] * l.cover[y * l.w + m0 + (int)m];
                    across[y][o - i0] = (uint16_t)(sum > 65280u ? 65280u : sum);
                }
            } else if (o >= 0 && o < h) {
                for (int i = i0; i <= i1; i++) {
                    unsigned sum = 0;
                    for (unsigned m = 0; m < many; m++) sum += part[m] * across[m0 + (int)m][i - i0];
                    sum = (sum + 32768u) >> 16;
                    if (i >= 0 && i < w && sum > letters[o * w + i]) letters[o * w + i] = (uint8_t)(sum > 255u ? 255u : sum);
                }
            }
        }
    }
    /* the edge and the glow are the letters again, eight times round about, as the original draws them */
    static const float dir[8][2] = { { 1, 0 }, { -1, 0 }, { 0, 1 }, { 0, -1 }, { 0.71f, 0.71f }, { -0.71f, 0.71f }, { 0.71f, -0.71f }, { -0.71f, -0.71f } };
    static uint16_t sum[2][LINE_W];
    for (int j = 0; j < h; j++) {
        const uint8_t *at = letters + (size_t)j * w;
        uint8_t *m = k->m + (size_t)j * w * 3u;
        memset(sum, 0, sizeof sum);
        for (int e = 0; e < 2; e++) for (int i = 0; i < 8; i++) { /* (past a row's end there is the next one's empty margin) */
            const float far_ = e ? g : r;
            const uint8_t *from = at + (int)lroundf(dir[i][1] * far_) * w + (int)lroundf(dir[i][0] * far_);
            uint16_t *to = sum[e];
            for (int n = 0; n < w; n++) to[n] = (uint16_t)(to[n] + from[n]);
        }
        for (int i = 0; i < w; i++) m[i * 3] = at[i], m[i * 3 + 1] = (uint8_t)(sum[0][i] >> 3), m[i * 3 + 2] = (uint8_t)(sum[1][i] >> 3);
    }
    return k;
}

/* `n` of eight copies laid over each other, each of them so opaque: how opaque they are together */
static void layered(uint8_t lut[256], float a) {
    for (int i = 0; i < 256; i++) lut[i] = (uint8_t)(255.0f * (1 - powf(1 - clamp01(a), 8.0f * (float)i / 255.0f)) + 0.5f);
}

/* align: 0 from x on, 1 about it, 2 up to it. `edge`: with the dark edge; `lit`: how much glow. Returns the width */
static float say(const pen_t *q, const char *s, float x, float base, float px, int align, uint32_t rgb, float a, int edge, uint32_t halo, float lit) {
    const int size = (int)lroundf(px);
    if (!s[0] || a <= 0.003f || size < 4) return 0;
    const word_t *k = word(q->p, s, size);
    if (!k) return 0;
    uint8_t dark[256], light[256];
    if (edge) layered(dark, 0.7f * a);
    if (lit > 0) layered(light, 0.16f * a * lit);
    const float left = x - (align == 1 ? (float)k->wide / 2 : align == 2 ? (float)k->wide : 0) - (float)k->pad, top = base - (float)k->cap;
    const float cx[4] = { left, left + (float)k->w, left + (float)k->w, left }, cy[4] = { top, top, top + (float)k->h, top + (float)k->h };
    float lx = 1e9f, ly = 1e9f, hx = -1e9f, hy = -1e9f;
    for (int i = 0; i < 4; i++) {
        const float u = q->a * cx[i] + q->c * cy[i] + q->e, v = q->b * cx[i] + q->d * cy[i] + q->f;
        lx = fminf(lx, u), hx = fmaxf(hx, u), ly = fminf(ly, v), hy = fmaxf(hy, v);
    }
    const float det = q->a * q->d - q->b * q->c;
    int b[4];
    if (fabsf(det) < 0.02f || !inside(q, lx, ly, hx, hy, b)) return (float)k->wide; /* edge on: nothing to see */
    const int alpha = (int)(256.0f * clamp01(a) + 0.5f), still = q->a == 1 && q->d == 1 && q->b == 0 && q->c == 0;
    const int sx = (int)lroundf(left + q->e), sy = (int)lroundf(top + q->f);
    const float ia = q->d / det, ib = -q->b / det, ic = -q->c / det, id = q->a / det;
    for (int j = b[1]; j <= b[3]; j++) {
        uint32_t *row = q->px + (size_t)j * W;
        const float py = (float)j + 0.5f - q->f, px0 = (float)b[0] + 0.5f - q->e;
        /* 1/256 of the word's pixels */
        int64_t u = (int64_t)((ia * px0 + ic * py - left - 0.5f) * 65536.0f), v = (int64_t)((ib * px0 + id * py - top - 0.5f) * 65536.0f); /* (nearly edge on they are far off) */
        const int64_t du = (int64_t)(ia * 65536.0f), dv = (int64_t)(ib * 65536.0f);
        for (int i = b[0]; i <= b[2]; i++, u += du, v += dv) {
            unsigned c[3];
            if (still) {
                const int mx = i - sx, my = j - sy;
                if (mx < 0 || my < 0 || mx >= k->w || my >= k->h) continue;
                const uint8_t *m = k->m + ((size_t)my * k->w + mx) * 3u;
                c[0] = m[0], c[1] = m[1], c[2] = m[2];
            } else {
                if (u < 0 || v < 0 || u >> 16 >= k->w - 1 || v >> 16 >= k->h - 1) continue;
                const int mx = (int)(u >> 16), my = (int)(v >> 16);
                const uint8_t *m = k->m + ((size_t)my * k->w + mx) * 3u, *n = m + k->w * 3;
                const unsigned fx = (unsigned)(u >> 8 & 255), fy = (unsigned)(v >> 8 & 255);
                const unsigned w0 = (256 - fx) * (256 - fy), w1 = fx * (256 - fy), w2 = (256 - fx) * fy, w3 = fx * fy;
                if (!(m[1] | m[2] | m[4] | m[5] | n[1] | n[2] | n[4] | n[5] | m[0] | n[3])) continue;
                for (int e = 0; e < 3; e++) c[e] = (m[e] * w0 + m[3 + e] * w1 + n[e] * w2 + n[3 + e] * w3) >> 16;
            }
            const unsigned top_ = c[0] * (unsigned)alpha >> 8;
            if (top_ < 255) {
                if (lit > 0 && c[2]) put(&row[i], halo, light[c[2]]);
                if (edge && c[1]) put(&row[i], DARK, dark[c[1]]);
            }
            if (top_) put(&row[i], rgb, top_);
        }
    }
    return (float)k->wide;
}
static float plain(const pen_t *q, const char *s, float x, float base, float px, int align, uint32_t rgb, float a) { return say(q, s, x, base, px, align, rgb, a, 0, 0, 0); }
static float bold(const pen_t *q, const char *s, float x, float base, float px, int align, uint32_t rgb, float a) { return say(q, s, x, base, px, align, rgb, a, 1, 0, 0); }

static const char *commas(int v, char out[24]) {
    char raw[16];
    const int n = snprintf(raw, sizeof raw, "%d", v < 0 ? 0 : v);
    int k = 0;
    for (int i = 0; i < n; i++) {
        if (i && (n - i) % 3 == 0) out[k++] = ',';
        out[k++] = raw[i];
    }
    out[k] = 0;
    return out;
}

/* ---- the score ---- */

/* The trick's timeline, ms from when it was read: its name does the trick, lands, holds, then its points fly up to the combo */
#define ENTER_MS   480
#define LAND_MS    440
#define HOLD_MS    1150
#define FLY_MS     300
#define ARRIVE_MS  (HOLD_MS + FLY_MS)
#define COUNT_MS   700
#define CARD_IN    250
#define CARD_OUT   600
#define FAR_       ((int64_t)1 << 40)

static float noise(uint32_t s) {
    s ^= s >> 16, s *= 0x7feb352du, s ^= s >> 15, s *= 0x846ca68bu, s ^= s >> 16;
    return (float)(s & 0xffffffu) / 16777216.0f;
}
static void burst(fpvos_tricks_page *p, float x, float y, int n, uint32_t rgb, float speed, float life, float size, uint32_t seed) {
    for (int i = 0; i < n && p->sparks < SPARKS; i++) {
        const uint32_t k = seed + (uint32_t)i * 3u;
        const float an = noise(k) * 2 * PI_, sp = speed * (0.35f + 0.65f * noise(k + 1));
        p->spark[p->sparks++] = (spark_t){ x, y, cosf(an) * sp, sinf(an) * sp * 0.7f - 150, 0, life, size * (0.6f + 0.8f * noise(k + 2)), rgb, 0 };
    }
}

typedef struct { float sx, sy, rot, dx, dy; } pose_t;
static pose_t trick_pose(const fpvos_trick *t, float age) {
    const float e = ease_out(age / ENTER_MS), dir = t->dir < 0 ? -1.0f : 1.0f, rest = 1 - e, phi = rest * (float)(t->turns < 1 ? 1 : t->turns) * 2 * PI_;
    pose_t p = { 1, 1, 0, 0, 0 };
    switch (t->kind) {
    case FPVOS_TRICK_FLIP: p.sy = cosf(phi), p.dy = -14 * sinf(phi) * dir; break;
    case FPVOS_TRICK_ROLL: p.rot = dir * phi; break;
    case FPVOS_TRICK_YAW_SPIN: p.sx = cosf(phi); break;
    case FPVOS_TRICK_INV_YAW_SPIN: p.sx = cosf(phi), p.rot = rest * PI_; break;
    case FPVOS_TRICK_POWER_LOOP: p.dx = 70 * sinf(phi) * dir, p.dy = -70 * (1 - cosf(phi)), p.rot = -phi * dir; break;
    case FPVOS_TRICK_BARREL_ROLL: p.rot = dir * phi, p.dx = 40 * rest * cosf(phi), p.dy = 40 * rest * sinf(phi); break;
    case FPVOS_TRICK_TRIPPY_SPIN: p.sx = cosf(phi), p.rot = rest * 2 * PI_ * dir; break;
    case FPVOS_TRICK_SPLIT_S: case FPVOS_TRICK_HALF_MATTY: case FPVOS_TRICK_IMMELMANN: p.rot = rest * PI_ * dir, p.sy = cosf(rest * PI_); break;
    case FPVOS_TRICK_ORBIT: p.dx = 50 * rest * sinf(phi) * dir, p.dy = -50 * rest * 0.35f * cosf(phi); break;
    case FPVOS_TRICK_SIDE_FLIP: p.sx = cosf(phi), p.rot = 0.5f * PI_ * rest * dir; break;
    }
    const float grow = (0.55f + 0.45f * ease_back(age / 420)) * (1 + 0.12f * fmaxf(0, 1 - fabsf(age - LAND_MS - 40) / 140));
    p.sx *= grow, p.sy *= grow;
    return p;
}

static int tier_of(int points) { return points >= 900 ? 3 : points >= 300 ? 2 : points >= 150 ? 1 : 0; }
static const uint32_t TIER[4] = { WHITE, LIME, CYAN, GOLD };

int fpvos_tricks_draw(fpvos_tricks_page *p, uint32_t *px, fpvos_ink *on, const fpvos_trick_view *v, int theme, int stats, int64_t now) {
    static const char *const CALL[6] = { "", "", "NICE!", "SICK!", "HUGE!", "INSANE!" };
    const float dt = p->last_ms && now > p->last_ms ? fminf(0.05f, (float)(now - p->last_ms) * 1e-3f) : 0.0f;
    p->last_ms = now;
    if (!v->on) { p->sparks = 0; return 0; }
    const int64_t age = v->have_last ? now - v->last_ms : FAR_, bq = v->banked_ms ? now - v->banked_ms : FAR_;
    const int popup = v->have_last && age < ARRIVE_MS, scoring = v->flying && (v->tricks > 0 || v->combo_n > 0);
    if (!popup && !scoring && !v->card && !p->sparks) return 0;
    const fpvos_ui_hud_theme_colours th = fpvos_ui_hud_theme_colours_of(theme);
    const pen_t pen = pen_of(p, px, on);
    const float cx = W / 2.0f, score_y = 92, ring_x = cx - 92, ring_y = 188, ring_r = 40, pop_y = H * 0.30f;
    const float called = (float)(v->banked_n >= 2 ? bq : FAR_);
    const int tier = v->have_last ? tier_of(v->last.points) : 0;
    int moving = p->sparks > 0;
    char num[24], buf[64];

    /* the newest trick's points are on their way to the combo */
    const int in_combo = v->have_last && v->combo_n > 0 && v->last_ms == v->combo_until_ms - FPVOS_COMBO_MS, on_way = in_combo && age < ARRIVE_MS;
    const int shown_n = v->combo_n - on_way, shown_p = v->combo_points - (on_way ? v->last.points : 0);
    const int64_t arrived = in_combo ? age - ARRIVE_MS : FAR_;

    if (v->have_last && age >= LAND_MS && age < HOLD_MS && p->trick_ms != v->last_ms) {
        static const int many[4] = { 14, 26, 44, 90 };
        p->trick_ms = v->last_ms;
        burst(p, cx, pop_y - 20, many[tier], TIER[tier], 700.0f + 300.0f * (float)tier, 0.9f, 4.0f + (float)tier, (uint32_t)v->last_ms);
    }
    if (called < 500 && p->bank_ms != v->banked_ms) {
        p->bank_ms = v->banked_ms;
        burst(p, cx, score_y, 70, LIME, 900, 1.1f, 5, (uint32_t)v->banked_ms);
    }
    { /* a flash round the picture: 300 points and more, and a combo */
        float a = v->have_last && tier >= 2 && age >= LAND_MS && age < 4000 ? (0.55f + 0.2f * (float)(tier - 2)) * expf(-(float)(age - LAND_MS) / 300) : 0;
        uint32_t rgb = TIER[tier];
        const float b = called < 1200 ? 0.4f * expf(-called / 300) : 0;
        if (b > a) a = b, rgb = LIME;
        if (a > 0.01f) edges(&pen, H * 0.22f, rgb, a), moving = 1;
    }
    if (scoring) {
        int shown = v->score;
        float lit = 0;
        if (bq < COUNT_MS + 750) {
            const float t = ease_out((float)(bq - 350) / COUNT_MS);
            shown = v->score_before + (int)lroundf((float)(v->score - v->score_before) * t);
            lit = 1 - clamp01((float)(bq - 350 - COUNT_MS) / 400);
            moving = 1;
        }
        const float pulse = 1 + 0.18f * fmaxf(0, 1 - fabsf((float)(bq < 5000 ? bq : 5000) - 500) / 350);
        const pen_t s = about(pen, cx, score_y, pulse, pulse, 0);
        box_(&s, cx - 170, score_y - 52, 340, 84, th.ground, 0.62f);
        frame(&s, cx - 170, score_y - 52, 340, 84, 2, th.data, 0.35f);
        plain(&s, "SCORE", cx - 150, score_y + 2, 20, 0, th.quiet, 0.95f);
        say(&s, commas(shown, num), cx + 150, score_y + 16, 58, 2, WHITE, 1, 1, LIME, lit);
        if (shown_n >= 1 && v->combo_until_ms > now) { /* the multiplier in a ring of the time left, the points beside it */
            const float left = clamp01((float)(v->combo_until_ms - now) / FPVOS_COMBO_MS);
            const uint32_t rgb = left > 0.55f ? CYAN : left > 0.25f ? GOLD : RED_;
            const float blink = left < 0.25f && sinf((float)(now % 1000) * 1e-3f * 2 * PI_ * 5) <= 0 ? 0.35f : 1.0f;
            glow(&pen, ring_x, ring_y, ring_r + 14, th.ground, 0.8f);
            ring(&pen, ring_x, ring_y, ring_r, 8, 1, WHITE, 0.12f);
            ring(&pen, ring_x, ring_y, ring_r, 14, left, rgb, 0.25f * blink);
            ring(&pen, ring_x, ring_y, ring_r, 8, left, rgb, blink);
            const float pop = arrived >= 0 && arrived < 260 ? 1 + 0.35f * (1 - (float)arrived / 260) : 1;
            const float bump = arrived >= 0 && arrived < 250 ? 1 + 0.25f * (1 - (float)arrived / 250) : 1;
            const pen_t m = about(pen, ring_x, ring_y, pop, pop, 0), n = about(pen, ring_x + 72, ring_y + 2, bump, bump, 0);
            snprintf(buf, sizeof buf, "x%d", fpvos_combo_mult(shown_n));
            say(&m, buf, ring_x, ring_y + 13, 38, 1, WHITE, 1, 1, rgb, 0.9f);
            bold(&pen, "COMBO", ring_x + 72, ring_y - 26, 18, 0, th.quiet, 1);
            const float w = bold(&n, commas(shown_p, num), ring_x + 72, ring_y + 18, 46, 0, WHITE, 1);
            if (shown_n >= 3) {
                const float t = (float)(now % 100000) * 1e-3f;
                say(&pen, "ON FIRE", ring_x + 102 + w, ring_y + 14, 24, 0, GOLD, 0.6f + 0.4f * sinf(t * 10), 1, GOLD, 0.8f);
                if (now - p->ember_ms > 45 && p->sparks < SPARKS) {
                    const uint32_t k = (uint32_t)now;
                    const float an = PI_ * (0.15f + 0.7f * noise(k)), side = noise(k + 7) < 0.5f ? -1.0f : 1.0f;
                    p->ember_ms = now;
                    p->spark[p->sparks++] = (spark_t){ ring_x + cosf(an) * (ring_r + 6) * side, ring_y + 20, (noise(k + 3) - 0.5f) * 30, -50 - 50 * noise(k + 5), 0, 0.5f,
                                                       9 + 8 * noise(k + 9), 0xff8c26u, 1 };
                }
            }
            moving = 1;
        }
        if (called < 2200) { /* a combo banked: what it is called, and what it was worth */
            const float s2 = ease_back(called / 350), a = clamp01(called / 80) * clamp01((2200 - called) / 400);
            const pen_t c = about(pen, cx, pop_y, s2, s2, -0.05f);
            say(&c, CALL[fpvos_combo_mult(v->banked_n)], cx, pop_y + 20, 120, 1, LIME, a, 1, LIME, 1);
            snprintf(buf, sizeof buf, "x%d  -  %s", fpvos_combo_mult(v->banked_n), commas(v->banked_points, num));
            bold(&c, buf, cx, pop_y + 86, 40, 1, WHITE, a);
            moving = 1;
        }
    }
    if (popup && !(called < 2200 && bq <= age)) { /* the trick just landed */
        static const float SIZE[4] = { 70, 70, 80, 92 }, LIT[4] = { 0, 0.6f, 0.85f, 1 };
        const pose_t t = trick_pose(&v->last, (float)age);
        const float out = clamp01((float)(age - HOLD_MS) / FLY_MS), a = clamp01((float)age / 120) * (1 - ease_out(out));
        float sx = 0, sy = 0;
        if (tier >= 3 && age >= LAND_MS && age < LAND_MS + 450) { /* a 900 lands hard */
            const float k = 1 - (float)(age - LAND_MS) / 450;
            sx = (noise((uint32_t)now) - 0.5f) * 18 * k, sy = (noise((uint32_t)now + 1) - 0.5f) * 12 * k;
        }
        const float y = pop_y + t.dy - 10 * ease_out(out) + sy, x = cx + t.dx + sx, sc = 1 + 0.12f * ease_out(out);
        if (tier >= 3) { /* the stamp behind it */
            const float w = letters_w(p->hud, v->last.name, SIZE[tier]) + 120, h = 132, s = ease_back((float)age / 380);
            const pen_t q = about(pen, x, y - 20, s, s, -0.04f);
            box_(&q, x - w / 2, y - 20 - h / 2, w, h, GOLD, 0.18f * a);
            frame(&q, x - w / 2 - 6, y - 26 - h / 2, w + 12, h + 12, 10, GOLD, 0.12f * a);
            frame(&q, x - w / 2, y - 20 - h / 2, w, h, 5, GOLD, 0.95f * a);
        }
        const pen_t q = about(pen, x, y - 20, t.sx * sc, t.sy * sc, t.rot - (tier >= 3 ? 0.04f : 0));
        say(&q, v->last.name, x, y, SIZE[tier], 1, TIER[tier], a, 1, TIER[tier], LIT[tier]);
        if (age >= LAND_MS - 20) { /* its points, which then fly up into the combo's */
            const float pa = (float)(age - (LAND_MS - 20)), f = ease_in_out(out), s = (0.6f + 0.4f * ease_back(pa / 260)) * (1 - 0.35f * f);
            const float x1 = cx + (ring_x + 112 - cx) * f, y1 = y + 64 + (ring_y + 18 - y - 64) * f - sinf(f * PI_) * 80;
            const pen_t n = about(pen, x1, y1 - 14, s, s, 0);
            snprintf(buf, sizeof buf, "+%d", v->last.points);
            say(&n, buf, x1, y1, 40, 1, LIME, clamp01(pa / 100) * (out < 0.85f ? 1 : 1 - (out - 0.85f) / 0.15f), 1, LIME, 0.7f);
        }
        moving = 1;
    }
    if (v->card) { /* the flight's card */
        const float ca = (float)(now - v->card_ms), a = clamp01(ca / CARD_IN) * clamp01((FPVOS_CARD_MS - ca) / CARD_OUT), s = ease_back(ca / 450);
        const float w = 1180, h = 150, x0 = cx - w / 2, y0 = stats ? 34 : H * 0.30f - h / 2, fx = x0 + 560;
        const pen_t c = about(pen, cx, y0 + h / 2, s, s, 0);
        box_(&c, x0, y0, w, h, th.ground, 0.82f * a);
        frame(&c, x0, y0, w, h, 3, LIME, 0.55f * a);
        box_(&c, x0 + 20, y0, w - 40, 4, LIME, a);
        plain(&c, "FLIGHT", x0 + 40, y0 + 58, 22, 0, th.quiet, a);
        commas((int)lroundf((float)v->ended.score * ease_out((ca - 300) / 1100)), num);
        say(&c, num, x0 + 40, y0 + 128, 74, 0, WHITE, a, 1, LIME, v->ended.new_best ? clamp01((ca - 1400) / 300) : 0);
        if (v->ended.new_best && ca >= 1450) {
            if (p->best_ms != v->card_ms) p->best_ms = v->card_ms, burst(p, x0 + 414, y0 + 100, 60, LIME, 800, 1, 5, (uint32_t)v->card_ms);
            const float b = ease_back((ca - 1450) / 300) * (1 + 0.05f * sinf(ca * 6e-3f));
            const pen_t n = about(c, x0 + 414, y0 + 98, b, b, 0);
            box_(&n, x0 + 330, y0 + 76, 168, 46, LIME, a);
            plain(&n, "NEW BEST", x0 + 414, y0 + 108, 24, 1, 0x050f17u, a);
        } else if (!v->ended.new_best && v->best > 0) {
            snprintf(buf, sizeof buf, "BEST %s", commas(v->best, num));
            plain(&c, buf, x0 + 340, y0 + 110, 22, 0, th.quiet, a * clamp01((ca - 1300) / 200));
        }
        const float f1 = a * clamp01((ca - 600) / 300), f2 = a * clamp01((ca - 820) / 300), f3 = a * clamp01((ca - 1040) / 300);
        plain(&c, "TRICKS", fx, y0 + 62, 19, 0, th.quiet, f1);
        snprintf(buf, sizeof buf, "%d", v->ended.tricks);
        bold(&c, buf, fx, y0 + 108, 34, 0, WHITE, f1);
        plain(&c, "BEST COMBO", fx + 150, y0 + 62, 19, 0, th.quiet, f2);
        bold(&c, v->ended.best_combo > 0 ? commas(v->ended.best_combo, num) : "-", fx + 150, y0 + 108, 34, 0, WHITE, f2);
        if (v->ended.best_trick[0]) {
            plain(&c, "BEST TRICK", fx + 380, y0 + 62, 19, 0, th.quiet, f3);
            bold(&c, v->ended.best_trick, fx + 380, y0 + 108, fminf(30, 30 * 220 / fmaxf(1, letters_w(p->hud, v->ended.best_trick, 30))), 0, GOLD, f3);
        }
        if (ca < 1900 || v->ended.new_best || FPVOS_CARD_MS - ca < CARD_OUT) moving = 1;
    }
    int kept = 0;
    for (int i = 0; i < p->sparks; i++) {
        spark_t k = p->spark[i];
        k.age += dt;
        if (k.age >= k.life) continue;
        const float fl = 1 - k.age / k.life;
        k.x += k.vx * dt, k.y += k.vy * dt;
        if (k.ember) k.vy -= 120 * dt, glow(&pen, k.x, k.y, k.size, k.rgb, 0.5f * fl);
        else {
            k.vx *= 1 - 2.6f * dt, k.vy = k.vy * (1 - 2.6f * dt) + 900 * dt;
            line(&pen, k.x, k.y, k.x - k.vx * 0.025f, k.y - k.vy * 0.025f, k.size * fl + 1, k.rgb, fl);
        }
        p->spark[kept++] = k;
    }
    p->sparks = kept;
    return moving || kept;
}

/* ---- the library ---- */

typedef struct { float x, y, z; } v3;
static v3 sub(v3 a, v3 b) { return (v3){ a.x - b.x, a.y - b.y, a.z - b.z }; }
static float dot3(v3 a, v3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static v3 cross(v3 a, v3 b) { return (v3){ a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x }; }
static v3 norm(v3 a) { const float m = sqrtf(dot3(a, a)); return (v3){ a.x / m, a.y / m, a.z / m }; }
static v3 world(const fpvos_move_pose *q, v3 v) {
    return (v3){ q->p[0] + q->R[0] * v.x + q->R[1] * v.y + q->R[2] * v.z, q->p[1] + q->R[3] * v.x + q->R[4] * v.y + q->R[5] * v.z,
                 q->p[2] + q->R[6] * v.x + q->R[7] * v.y + q->R[8] * v.z };
}
#define STAGE_X 750.0f
#define STAGE_Y 150.0f
#define STAGE_W 1040.0f
#define STAGE_H 540.0f
#define HZ      60
#define PAUSE   70  /* poses held at the end */

typedef struct { v3 c, eye, f, r, u; } eye_t;
static int seen(const eye_t *e, v3 q, float *x, float *y, float *z) {
    const v3 d = sub(q, e->eye);
    *z = dot3(d, e->f);
    if (*z < 0.1f) return 0;
    const float s = STAGE_H * 1.05f / *z;
    *x = STAGE_X + STAGE_W / 2 + dot3(d, e->r) * s, *y = STAGE_Y + STAGE_H * 0.6f - dot3(d, e->u) * s;
    return 1;
}
static void line3(const pen_t *q, const eye_t *e, v3 a, v3 b, float w, uint32_t rgb, float al) {
    const float da = dot3(sub(a, e->eye), e->f), db = dot3(sub(b, e->eye), e->f), near = 0.3f;
    if (da < near && db < near) return;
    if (da < near || db < near) {
        const float k = (near - da) / (db - da);
        const v3 m = { a.x + (b.x - a.x) * k, a.y + (b.y - a.y) * k, a.z + (b.z - a.z) * k };
        if (da < near) a = m;
        else b = m;
    }
    float xa, ya, za, xb, yb, zb;
    if (seen(e, a, &xa, &ya, &za) && seen(e, b, &xb, &yb, &zb)) line(q, xa, ya, xb, yb, w, rgb, al);
}

static void draw_quad(const pen_t *q, const eye_t *e, const fpvos_move_pose *s, float al, int ghost, float secs) {
    static const v3 arm[4] = { { 0.72f, 0, 0.72f }, { -0.72f, 0, 0.72f }, { 0.72f, 0, -0.72f }, { -0.72f, 0, -0.72f } };
    struct { float z; int k; } part[5];
    float ox, oy, oz, x, y, z;
    if (!seen(e, world(s, (v3){ 0, 0, 0 }), &ox, &oy, &oz)) return;
    for (int k = 0; k < 5; k++) part[k].k = k, part[k].z = seen(e, world(s, k < 4 ? arm[k] : (v3){ 0, 0.06f, 0 }), &x, &y, &z) ? z - (k == 4 ? 0.01f : 0) : 0;
    for (int i = 1; i < 5; i++) for (int j = i; j > 0 && part[j].z > part[j - 1].z; j--) { /* the far ones first */
        const float tz = part[j].z; const int tk = part[j].k;
        part[j] = part[j - 1], part[j - 1].z = tz, part[j - 1].k = tk;
    }
    for (int i = 0; i < 5; i++) {
        const int k = part[i].k;
        if (k < 4) {
            float mx, my, mz, rim[56];
            const v3 a = arm[k];
            if (!seen(e, world(s, a), &mx, &my, &mz)) continue;
            const float sc = STAGE_H / mz;
            const uint32_t rgb = k < 2 ? LIME : GOLD;
            if (ghost) line(q, ox, oy, mx, my, fmaxf(1.5f, 0.05f * sc), 0xdbe3ebu, 0.5f * al);
            else line(q, ox, oy, mx, my, fmaxf(2, 0.11f * sc), 0x29303bu, al), line(q, ox, oy, mx, my, fmaxf(1, 0.03f * sc), 0xdbe3ebu, 0.8f * al);
            int ok = 1;
            for (int n = 0; n < 28 && ok; n++) {
                const float an = (float)n * 2 * PI_ / 28;
                ok = seen(e, world(s, (v3){ a.x + 0.42f * cosf(an), 0.07f, a.z + 0.42f * sinf(an) }), &rim[2 * n], &rim[2 * n + 1], &z);
            }
            if (!ok) continue;
            poly(q, rim, 28, rgb, (ghost ? 0.08f : 0.22f) * al);
            for (int n = 0; n < 28; n++) {
                const int m = (n + 1) % 28;
                line(q, rim[2 * n], rim[2 * n + 1], rim[2 * m], rim[2 * m + 1], fmaxf(1.5f, 0.035f * sc), rgb, (ghost ? 0.3f : 0.95f) * al);
            }
            for (int b = 0; b < 2 && !ghost; b++) { /* two blades, turning */
                float px = 0, py = 0;
                for (int n = 0; n <= 6; n++, px = x, py = y) {
                    const float an = fmodf(secs * 40, 2 * PI_) + (float)k + (float)b * PI_ + (float)n * 0.09f;
                    if (!seen(e, world(s, (v3){ a.x + 0.36f * cosf(an), 0.07f, a.z + 0.36f * sinf(an) }), &x, &y, &z)) break;
                    if (n) line(q, px, py, x, y, fmaxf(2, 0.05f * sc), WHITE, 0.5f * al);
                }
            }
            if (!ghost) glow(q, mx, my, 0.16f * sc, rgb, 0.9f * al);
        } else {
            static const v3 b[4] = { { -0.2f, 0.06f, -0.34f }, { 0.2f, 0.06f, -0.34f }, { 0.2f, 0.06f, 0.34f }, { -0.2f, 0.06f, 0.34f } };
            float r[8];
            int ok = 1;
            for (int n = 0; n < 4 && ok; n++) ok = seen(e, world(s, b[n]), &r[2 * n], &r[2 * n + 1], &z);
            if (!ok) continue;
            poly(q, r, 4, ghost ? 0xdbe3ebu : 0x29303bu, (ghost ? 0.25f : 1) * al);
            for (int n = 0; n < 4; n++) line(q, r[2 * n], r[2 * n + 1], r[(2 * n + 2) % 8], r[(2 * n + 3) % 8], 2, ghost ? 0xdbe3ebu : CYAN, (ghost ? 0.4f : 0.9f) * al);
            if (!ghost && seen(e, world(s, (v3){ 0, 0.14f, 0.4f }), &x, &y, &z)) glow(q, x, y, 0.13f * STAGE_H / z, CYAN, al), glow(q, x, y, 0.05f * STAGE_H / z, WHITE, al);
        }
    }
}

/* rows from one colour to another, over all that is there */
static void ground(const pen_t *q, float y0, float y1, uint32_t c0, uint32_t c1) {
    for (int j = (int)y0; j < (int)y1; j++) {
        const float t = ((float)j - y0) / (y1 - y0);
        uint32_t rgb = 0xff000000u, *row = q->px + (size_t)j * W;
        for (int sh = 0; sh < 24; sh += 8) rgb |= (uint32_t)((float)(c0 >> sh & 255) * (1 - t) + (float)(c1 >> sh & 255) * t + 0.5f) << sh;
        for (int i = q->x0; i <= q->x1; i++) row[i] = rgb;
    }
    if (q->on) mark(q->on, q->x0, (int)y0, q->x1, (int)y1 - 1);
}
static void haze(const pen_t *q, float y0, float y1, float a0, float a1) {
    for (int j = (int)fmaxf(y0, (float)q->y0); j < (int)y1 && j <= q->y1; j++) {
        const unsigned a = (unsigned)(255.0f * (a0 + (a1 - a0) * ((float)j - y0) / (y1 - y0)));
        for (int i = q->x0; i <= q->x1; i++) put(&q->px[j * W + i], 0xa1dbffu, a);
    }
}

static const uint32_t LEVEL_RGB[3] = { LIME, CYAN, GOLD };
static float fit(const fpvos_ui_hud *h, const char *s, float px, float most) { const float w = letters_w(h, s, px); return w > most ? px * most / w : px; }
static float wrapped(const pen_t *q, const char *s, float x, float y, float most, float px, float step, uint32_t rgb) {
    char ln[96] = "", word_[40], test[140];
    while (*s) {
        int n = 0;
        while (*s == ' ') s++;
        while (*s && *s != ' ' && n < 39) word_[n++] = *s++;
        word_[n] = 0;
        if (!n) break;
        snprintf(test, sizeof test, "%s%s%s", ln, ln[0] ? " " : "", word_);
        if (ln[0] && (letters_w(q->p->hud, test, px) > most || strlen(test) >= sizeof ln)) {
            plain(q, ln, x, y, px, 0, rgb, 1);
            y += step;
            snprintf(ln, sizeof ln, "%s", word_);
        } else snprintf(ln, sizeof ln, "%.95s", test);
    }
    if (ln[0]) plain(q, ln, x, y, px, 0, rgb, 1);
    return y;
}

void fpvos_tricks_library(fpvos_tricks_page *p, uint32_t *px, int theme, int sel, const fpvos_move_count count[FPVOS_MOVES]) {
    const fpvos_ui_hud_theme_colours th = fpvos_ui_hud_theme_colours_of(theme);
    const fpvos_ui_hud *h = p->hud;
    const pen_t q = pen_of(p, px, NULL);
    char buf[96], name[32];
    int landed = 0;
    for (int i = 0; i < W * H; i++) px[i] = th.ground | 140u << 24;
    box_(&q, 90, 50, 1740, 980, th.ground, 0.9f);
    frame(&q, 90, 50, 1740, 980, 2, CYAN, 0.25f);
    bold(&q, "TRICK LIBRARY", 140, 118, 40, 0, th.text, 1);
    for (int i = 0; i < FPVOS_MOVES; i++) landed += count[i].landed > 0;
    snprintf(buf, sizeof buf, "%d / %d LANDED", landed, FPVOS_MOVES);
    plain(&q, buf, 700, 118, 24, 2, LIME, 1);
    const float row = 820.0f / FPVOS_MOVES, fs = fminf(28, row * 0.44f);
    for (int i = 0; i < FPVOS_MOVES; i++) {
        const float y = 150 + (float)i * row, dy = y + row * 0.5f - 4, base = y + row * 0.5f + fs * 0.32f, d[8] = { 162, dy - 9, 171, dy, 162, dy + 9, 153, dy };
        const int on = i == sel;
        if (on) {
            for (int j = 0; j < 29; j++) box_(&q, 130 + 20 * (float)j, y, 20, row - 8, CYAN, 0.28f - 0.009f * (float)j);
            box_(&q, 130, y + 8, 6, row - 24, CYAN, 1);
        }
        if (count[i].landed) poly(&q, d, 4, LEVEL_RGB[fpvos_move_level(i)], 1);
        else for (int e = 0; e < 4; e++) line(&q, d[2 * e], d[2 * e + 1], d[(2 * e + 2) % 8], d[(2 * e + 3) % 8], 2, th.quiet, 0.6f);
        fpvos_trick_name(fpvos_moves[i].kind, 1, fpvos_moves[i].dir, name, sizeof name);
        snprintf(buf, sizeof buf, "%d", fpvos_trick_points(fpvos_moves[i].kind, 1));
        plain(&q, name, 188, base, fs, 0, on ? th.text : count[i].landed ? 0xdbe3ebu : th.quiet, 1);
        plain(&q, buf, 690, base, fs - 2, 2, on ? LIME : th.quiet, 1);
    }
    plain(&q, "UP / DOWN: choose    OK: again    BACK: close", 140, 1000, 20, 0, th.quiet, 1);
    const fpvos_move *m = &fpvos_moves[sel];
    const float y = wrapped(&q, m->how, STAGE_X + 6, STAGE_Y + STAGE_H + 60, 640, 26, 38, th.text);
    plain(&q, "READ AS", STAGE_X + 6, y + 50, 18, 0, th.quiet, 1);
    wrapped(&q, m->reads, STAGE_X + 6, y + 80, 640, 21, 28, th.quiet);
    static const char *const stick[2] = { "THROTTLE / YAW", "PITCH / ROLL" };
    for (int i = 0; i < 2; i++) {
        const float cx = STAGE_X + 760 + 180 * (float)i, cy = STAGE_Y + STAGE_H + 130;
        glow(&q, cx, cy, 70, WHITE, 0.05f);
        ring(&q, cx, cy, 70, 3, 1, th.quiet, 0.45f);
        plain(&q, stick[i], cx, cy + 102, 18, 1, th.quiet, 1);
    }
    (void)h;
}

void fpvos_tricks_library_fly(fpvos_tricks_page *p, uint32_t *px, fpvos_ink *on, int theme, int sel, const fpvos_move_count *count, float secs) {
    static const char *const LEVEL[3] = { "BEGINNER", "INTERMEDIATE", "ADVANCED" };
    const fpvos_ui_hud_theme_colours th = fpvos_ui_hud_theme_colours_of(theme);
    const fpvos_move *m = &fpvos_moves[sel];
    if (p->path_of != sel) {
        p->path_n = fpvos_move_fly(sel, HZ, p->path, (int)(sizeof p->path / sizeof p->path[0]));
        if (p->path_n > (int)(sizeof p->path / sizeof p->path[0])) p->path_n = (int)(sizeof p->path / sizeof p->path[0]);
        p->path_of = sel;
    }
    const fpvos_move_pose *path = p->path;
    int at = (int)(secs * HZ) % (p->path_n + PAUSE);
    if (at >= p->path_n) at = p->path_n - 1;
    pen_t q = pen_of(p, px, on);
    q.x0 = (int)STAGE_X, q.y0 = (int)STAGE_Y, q.x1 = (int)(STAGE_X + STAGE_W) - 1, q.y1 = (int)(STAGE_Y + STAGE_H) - 1;

    /* the camera looks at the middle of the way, far enough off for all of it, and drifts round it */
    v3 lo = { 1e9f, 1e9f, 1e9f }, hi = { -1e9f, -1e9f, -1e9f };
    for (int i = 0; i < p->path_n; i++) {
        lo = (v3){ fminf(lo.x, path[i].p[0]), fminf(lo.y, path[i].p[1]), fminf(lo.z, path[i].p[2]) };
        hi = (v3){ fmaxf(hi.x, path[i].p[0]), fmaxf(hi.y, path[i].p[1]), fmaxf(hi.z, path[i].p[2]) };
    }
    eye_t e;
    e.c = (v3){ (lo.x + hi.x) / 2, (lo.y + hi.y) / 2, (lo.z + hi.z) / 2 };
    const float far_ = fmaxf(2.2f, fmaxf(hi.x - lo.x, fmaxf(hi.y - lo.y, hi.z - lo.z))) * 1.05f + 2.6f, ang = 0.75f + 0.25f * sinf(secs * 0.35f);
    e.eye = (v3){ e.c.x + far_ * 0.88f * sinf(ang), e.c.y + far_ * 0.34f, e.c.z - far_ * 0.88f * cosf(ang) };
    e.f = norm(sub(e.c, e.eye)), e.r = norm(cross(e.f, (v3){ 0, 1, 0 })), e.u = cross(e.r, e.f);
    const float dist = sqrtf(dot3(sub(e.c, e.eye), sub(e.c, e.eye))), gy = lo.y - 1.1f;
    float hx, hy, hz, horizon = STAGE_Y + STAGE_H * 0.45f;
    if (seen(&e, (v3){ e.eye.x + e.f.x * 400, e.eye.y, e.eye.z + e.f.z * 400 }, &hx, &hy, &hz)) horizon = fmaxf(STAGE_Y + 4, fminf(STAGE_Y + STAGE_H - 4, hy));
    horizon = floorf(horizon);
    ground(&q, STAGE_Y, horizon, 0x0d2945u, 0x2e5c80u);
    ground(&q, horizon, STAGE_Y + STAGE_H, 0x1c3324u, 0x0d1a12u);
    haze(&q, horizon - 50, horizon, 0, 0.22f);
    haze(&q, horizon, horizon + 18, 0.18f, 0);
    for (int k = -14; k <= 14; k++) for (int dir = 0; dir < 2; dir++) for (int s = 0; s < 7; s++) { /* the grid, fading into the distance */
        const float a0 = -14 + 4.0f * (float)s, a1 = a0 + 4;
        const v3 g0 = dir ? (v3){ e.c.x + a0, gy, e.c.z + (float)k } : (v3){ e.c.x + (float)k, gy, e.c.z + a0 };
        const v3 g1 = dir ? (v3){ e.c.x + a1, gy, e.c.z + (float)k } : (v3){ e.c.x + (float)k, gy, e.c.z + a1 };
        const v3 mid = { (g0.x + g1.x) / 2, gy, (g0.z + g1.z) / 2 };
        const float fog = fmaxf(0.05f, fminf(1, 1 - (dot3(sub(mid, e.eye), e.f) - dist) / 14));
        line3(&q, &e, g0, g1, 1.5f, 0x78c7a1u, (k ? 0.22f : 0.35f) * fog);
    }
    for (int j = at > 90 ? at - 90 : 1; j <= at; j++) { /* its trail */
        const float k = 1 - (float)(at - j) / 90;
        const v3 a = { path[j - 1].p[0], path[j - 1].p[1], path[j - 1].p[2] }, b = { path[j].p[0], path[j].p[1], path[j].p[2] };
        line3(&q, &e, a, b, 8 + 14 * k, CYAN, 0.10f * k);
        line3(&q, &e, a, b, 2 + 4 * k, CYAN, 0.75f * k);
    }
    float x, y, z;
    if (seen(&e, (v3){ path[at].p[0], gy, path[at].p[2] }, &x, &y, &z)) { /* its shadow */
        float o[32];
        const float r = 720 / fmaxf(3, z);
        for (int k = 0; k < 16; k++) o[2 * k] = x + r * cosf((float)k * PI_ / 8), o[2 * k + 1] = y + r * 0.3f * sinf((float)k * PI_ / 8);
        poly(&q, o, 16, 0, 0.4f);
    }
    for (int k = 5; k >= 1; k--) if (at - k * 14 >= 0) draw_quad(&q, &e, &path[at - k * 14], 0.12f + 0.07f * (float)(5 - k), 1, secs);
    draw_quad(&q, &e, &path[at], 1, 0, secs);
    frame(&q, STAGE_X, STAGE_Y, STAGE_W, STAGE_H, 2, CYAN, 0.3f);

    char buf[96], name[48];
    fpvos_trick_name(m->kind, 1, m->dir, name, sizeof name);
    const float size = fit(p->hud, name, 54, STAGE_W - 392), row = STAGE_Y + 16 + size + 22, right = STAGE_X + STAGE_W - 34;
    bold(&q, name, STAGE_X + 34, STAGE_Y + 16 + size, size, 0, th.text, 1);
    const int lv = fpvos_move_level(sel);
    const float lw = letters_w(p->hud, LEVEL[lv], 20) + 30;
    frame(&q, STAGE_X + 34, row, lw, 34, 2, LEVEL_RGB[lv], 1);
    plain(&q, LEVEL[lv], STAGE_X + 34 + lw / 2, row + 24, 20, 1, LEVEL_RGB[lv], 1);
    float pill = STAGE_X + 48 + lw;
    for (int k = 1; k <= (m->multi ? 3 : 1); k++) {
        snprintf(buf, sizeof buf, "%s%d", k == 1 ? "" : k == 2 ? "DOUBLE " : "TRIPLE ", fpvos_trick_points(m->kind, k));
        const float w = letters_w(p->hud, buf, 20) + 24;
        box_(&q, pill, row, w, 34, k == 1 ? LIME : GOLD, 1);
        plain(&q, buf, pill + w / 2, row + 24, 20, 1, 0x0a1208u, 1);
        pill += w + 10;
    }
    const int goal = fpvos_move_goal(count->landed), before = fpvos_move_goal_before(count->landed);
    if (count->landed) snprintf(buf, sizeof buf, "LANDED %d", count->landed);
    else snprintf(buf, sizeof buf, "NOT LANDED YET");
    bold(&q, buf, right, STAGE_Y + 62, 26, 2, count->landed ? CYAN : th.quiet, 1);
    const float part = clamp01((float)(count->landed - before) / (float)(goal > before ? goal - before : 1));
    box_(&q, right - 300, STAGE_Y + 80, 300, 10, WHITE, 0.12f);
    if (part > 0) box_(&q, right - 300, STAGE_Y + 80, fmaxf(10, 300 * part), 10, LIME, 1);
    snprintf(buf, sizeof buf, "NEXT: %d", goal);
    plain(&q, buf, right, STAGE_Y + 116, 18, 2, th.quiet, 1);
    if (count->turns > 1) {
        fpvos_trick_name(m->kind, count->turns, m->dir, name, sizeof name);
        snprintf(buf, sizeof buf, "BEST: %s", name);
        say(&q, buf, right, STAGE_Y + STAGE_H - 24, 22, 2, GOLD, 1, 1, GOLD, 0.5f);
    }
    /* the sticks (mode 2) */
    const pen_t all = pen_of(p, px, on);
    const fpvos_move_pose *s = &path[at];
    const float push[2][2] = { { s->yaw / 700, -(s->thrust - 1) / 1.1f }, { s->roll / 900, s->pitch / 800 } };
    for (int i = 0; i < 2; i++) {
        const float u = fmaxf(-1, fminf(1, push[i][0])), v = fmaxf(-1, fminf(1, push[i][1])), cx = STAGE_X + 760 + 180 * (float)i, cy = STAGE_Y + STAGE_H + 130;
        const float kx = cx + u * 54, ky = cy + v * 54;
        const int lit = fabsf(u) > 0.2f || fabsf(v) > 0.2f;
        float o[32];
        line(&all, cx, cy, kx, ky, 8, WHITE, 0.35f);
        if (lit) glow(&all, kx, ky, 34, LIME, 0.5f);
        for (int k = 0; k < 16; k++) o[2 * k] = kx + 17 * cosf((float)k * PI_ / 8), o[2 * k + 1] = ky + 17 * sinf((float)k * PI_ / 8);
        poly(&all, o, 16, lit ? LIME : 0xdbe3ebu, 1);
    }
}
