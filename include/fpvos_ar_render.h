/*
 * fpvos_ar_render.h — Low-CPU 60 Hz AR race gates software rasterizer for Goggles 3 / N3 PLANE_GFX1.
 *
 * Renders directly from projected 2D gate polylines into a 960x540 straight-alpha ARGB8888 canvas
 * tracked by a 120x68 (8x8 px) dirty-tile bitmask, then 2x-upsamples only dirty tiles (NEON on
 * AArch64) into the 1920x1080 overlay plane. Skips full-gate translucent panes to keep fill-rate
 * under ~2-6% of the screen (~1-2 ms/frame on Cortex-A55).
 *
 * Gate visual design derived from kestrel-gnd (https://github.com/gehee/kestrel-gnd, GPL-3.0):
 * ar/scene.cpp.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later AND GPL-3.0-only
 */
#ifndef FPVOS_AR_RENDER_H
#define FPVOS_AR_RENDER_H

#include <stdint.h>

#include "fpvos_ar_session.h"
#include "fpvos_layers.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FPVOS_AR_CANVAS_W  960
#define FPVOS_AR_CANVAS_H  540
#define FPVOS_AR_TILE_SZ   8
#define FPVOS_AR_TILES_X   (FPVOS_AR_CANVAS_W / FPVOS_AR_TILE_SZ) /* 120 */
#define FPVOS_AR_TILES_Y   (FPVOS_AR_CANVAS_H / FPVOS_AR_TILE_SZ) /* 67.5 -> 68 */
#define FPVOS_AR_TILES_YH  ((FPVOS_AR_CANVAS_H + FPVOS_AR_TILE_SZ - 1) / FPVOS_AR_TILE_SZ) /* 68 */
#define FPVOS_AR_TILE_WORDS (((FPVOS_AR_TILES_X * FPVOS_AR_TILES_YH) + 63) / 64)

typedef struct {
    uint32_t accent;   /* 0x00RRGGBB: next gate */
    uint32_t data;     /* 0x00RRGGBB: upcoming gates & line */
    uint32_t ghost;    /* 0x00RRGGBB: best-lap ghost */
    uint32_t text;     /* 0x00RRGGBB: labels / lap timer */
    uint32_t warn;     /* 0x00RRGGBB: warnings / no-heading */
    float    glow_alpha; /* 0..1, default 0.5 */
    int      day_rim;    /* 1: draw dark rim under glow for bright sky */
    int      low_detail; /* 1: budget guard active (skip extra glow/rings) */
} fpvos_ar_look;

typedef struct {
    uint32_t px[FPVOS_AR_CANVAS_W * FPVOS_AR_CANVAS_H]; /* 960x540 straight-alpha ARGB8888 (2.07 MB) */
    uint64_t prev_dirty[FPVOS_AR_TILE_WORDS];
    uint64_t curr_dirty[FPVOS_AR_TILE_WORDS];
    uint64_t union_dirty[FPVOS_AR_TILE_WORDS];
    uint32_t last_render_us;
    uint32_t dirty_tiles;
} fpvos_ar_renderer;

void fpvos_ar_render_init(fpvos_ar_renderer *r);
void fpvos_ar_render_clear(fpvos_ar_renderer *r);
void fpvos_ar_look_from_theme(fpvos_ar_look *look, int theme_idx);

/* Draw the AR gates, racing line, ghost, pass streaks, and gate numbers into r->px (960x540).
 * Clears previously dirty tiles automatically. */
void fpvos_ar_render_draw(fpvos_ar_renderer *r, const fpvos_ar_session *s, const fpvos_ar_pose *pose,
                          const fpvos_ar_race_text *rt, double t, const fpvos_ar_look *look);

/* Expand dirty 8x8 AR tiles 2x into the 1920x1080 straight-alpha `dst` framebuffer, compositing
 * `hud_over` (optional, may be NULL) on top where `hud_over` has non-zero alpha.
 * Adds all modified 1080p spans into `out_ink` (optional) for fpvos_video_overlay_show_dirty(). */
void fpvos_ar_render_blit_1080p(const fpvos_ar_renderer *r, uint32_t *dst_1080p,
                                const uint32_t *hud_over_1080p, fpvos_ink *out_ink);

/* Composite `hud_over_1080p` over the current 960x540 AR canvas into `dst_1080p`,
 * touching only the spans listed in `spans`. */
void fpvos_ar_render_composite_spans(const fpvos_ar_renderer *r, uint32_t *dst_1080p,
                                     const uint32_t *hud_over_1080p, const fpvos_ink *spans);

#ifdef __cplusplus
}
#endif

#endif /* FPVOS_AR_RENDER_H */
