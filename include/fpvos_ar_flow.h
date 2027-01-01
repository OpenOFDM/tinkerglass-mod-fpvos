/*
 * fpvos_ar_flow.h — Self-contained 4-level Lucas-Kanade optical flow and gyro-aided travel direction fit.
 *
 * Parts of this file are ported from kestrel-gnd, the receiver of fpvOS (https://github.com/gehee/kestrel-gnd):
 * ar/flow.hpp.
 * Copyright (C) 2026 gehee and the kestrel-gnd contributors.
 * Those parts are free software under the GNU General Public License, version 3, as published by the Free
 * Software Foundation, and come WITHOUT ANY WARRANTY; see LICENSES/GPL-3.0-only.txt. Changed for this mod
 * since 2027-01-01.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later AND GPL-3.0-only
 */
#ifndef FPVOS_AR_FLOW_H
#define FPVOS_AR_FLOW_H

#include <stddef.h>
#include <stdint.h>

#include "fpvos_ar_geom.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FPVOS_AR_FLOW_MAX_LEVELS  4
#define FPVOS_AR_FLOW_MAX_CORNERS 200

typedef struct {
    int    max_corners;
    int    min_dist;
    int    block;
    double quality;
    int    win;
    int    levels;
    int    iters;
    double back_px;
    int    mask_margin;
} fpvos_ar_flow_cfg;

typedef struct {
    float x0, y0, x1, y1;
} fpvos_ar_tracked_pt;

typedef struct {
    int    w, h;
    float *px;
    size_t cap;
} fpvos_ar_pyr_level;

typedef struct {
    fpvos_ar_pyr_level lv[FPVOS_AR_FLOW_MAX_LEVELS];
    int                n_levels;
} fpvos_ar_pyr;

typedef struct {
    fpvos_ar_flow_cfg cfg;
    int               have;
    fpvos_ar_pyr      prev, cur;
    uint8_t          *prev_mask;
    size_t            prev_mask_cap;
    int               prev_has_mask;
    /* Scratch buffers for corners() */
    float            *ixx, *iyy, *ixy, *tmp, *score;
    size_t            scratch_cap;
} fpvos_ar_flow_tracker;

typedef int (*fpvos_ar_flow_guess_fn)(float x, float y, float *gx, float *gy, void *ctx);

typedef struct {
    fpvos_ar_vec3 dir;
    fpvos_ar_quat turn;
    int           used;
    double        rms_px;
    double        parallax_px;
    double        parallax90_px;
    double        sd_deg;
} fpvos_ar_travel_fit;

void fpvos_ar_flow_cfg_default(fpvos_ar_flow_cfg *c);
void fpvos_ar_flow_init(fpvos_ar_flow_tracker *ft, const fpvos_ar_flow_cfg *c);
void fpvos_ar_flow_free(fpvos_ar_flow_tracker *ft);
void fpvos_ar_flow_reset(fpvos_ar_flow_tracker *ft);

/* Track corners from previous greyscale frame into `grey` (w x h). Returns number of tracked pairs
 * (and sets *usable = 1 when >= 30 pairs). */
int  fpvos_ar_flow_step(fpvos_ar_flow_tracker *ft, const uint8_t *grey, const uint8_t *mask,
                        int w, int h, fpvos_ar_tracked_pt *pairs, int max_pairs,
                        fpvos_ar_flow_guess_fn guess, void *guess_ctx, int *usable);

int  fpvos_ar_turned_pixel(const fpvos_ar_lens *lens, fpvos_ar_quat turn, float x, float y, float *ox, float *oy);
int  fpvos_ar_fit_travel(const fpvos_ar_lens *lens, const fpvos_ar_tracked_pt *pts, int n_pts,
                         fpvos_ar_quat turn0, fpvos_ar_travel_fit *out);

#ifdef __cplusplus
}
#endif

#endif /* FPVOS_AR_FLOW_H */
