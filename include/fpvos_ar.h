/*
 * fpvos_ar.h — AR race gates runtime coordinator for fpvos_view (Goggles 3 / N3).
 *
 * Bridges the air unit's SEI streams (kestrel-air-IMU1 / kestrel-air-MSP1), Betaflight MSP
 * telemetry (USER1 course button, GPS, baro, attitude, compass), the C11 AR core (pose/EKF/race),
 * and the 960x540 dirty-tile NEON renderer.
 *
 * Parts of this module are ported from kestrel-gnd (https://github.com/gehee/kestrel-gnd, GPL-3.0):
 * hud/osd_ar.cpp.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later AND GPL-3.0-only
 */
#ifndef FPVOS_AR_H
#define FPVOS_AR_H

#include <stddef.h>
#include <stdint.h>

#include "fpvos_ar_imu.h"
#include "fpvos_ar_render.h"
#include "fpvos_ar_session.h"
#include "fpvos_layers.h"
#include "fpvos_ui_air.h"
#include "video_out.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct fpvos_ar fpvos_ar;

fpvos_ar *fpvos_ar_create(const char *data_dir);
void      fpvos_ar_destroy(fpvos_ar *ar);

/* Settings updated from UI menu / config */
void fpvos_ar_set_enabled(fpvos_ar *ar, int enabled);
void fpvos_ar_set_fov(fpvos_ar *ar, int fov_deg);
void fpvos_ar_set_record(fpvos_ar *ar, int record_kar);
void fpvos_ar_set_ghost(fpvos_ar *ar, int ghost_on);
void fpvos_ar_set_theme(fpvos_ar *ar, int theme_idx);
int  fpvos_ar_enabled(const fpvos_ar *ar);

/* Returns 1 only when live optical-flow AR is active (AR enabled and not in DEMO mode). */
int  fpvos_ar_needs_luma(const fpvos_ar *ar);

/* Select or act on a course from the menu: 0=none, -1=record new, -2=finish rec, -3=restart gate 1, -4=demo, >=1=course-<N> */
void fpvos_ar_menu_course(fpvos_ar *ar, int action_val);

typedef struct {
    char   id[32];
    char   name[32];
    int    gates;
    double best_s;
    int    selected;
} fpvos_ar_course_entry;

/* List saved courses (gate count, best lap time, and whether currently selected). */
int  fpvos_ar_list_courses(fpvos_ar *ar, fpvos_ar_course_entry *out, int max_out);

/* Select a saved course by id (e.g. "course-1"), exiting DEMO mode. */
void fpvos_ar_select_course(fpvos_ar *ar, const char *id);

/* Query AR course runtime flags for the menu (recording, demo mode, active course name). */
void fpvos_ar_status(fpvos_ar *ar, int *recording, int *demo_mode, char *course_name, size_t cap);

/* Feed Annex-B picture SEI (IMU1 + MSP1) from receiver thread */
void fpvos_ar_on_au(fpvos_ar *ar, const uint8_t *annexb, size_t len, int turned, uint64_t mono_us);

/* Feed displayed video frame capture timestamp (air clock, us) and wall time (us) */
void fpvos_ar_on_picture(fpvos_ar *ar, uint64_t air_cap_us, uint64_t wall_us);

/* Throttled NV12 luma tap (from video_out.c): shrinks to ~480px wide and runs ar/flow on a low-prio thread */
void fpvos_ar_on_luma(const uint8_t *y_plane, int w, int h, int stride, uint64_t air_cap_us, void *ctx);

/* Feed decoded FC telemetry snapshot (called from UI thread) */
void fpvos_ar_on_fc(fpvos_ar *ar, const fpvos_ui_fc *fc, uint64_t wall_us);

/* Send a command ("race", "record", "drop", "finish", "cancel", "select <id>", "none", "ghost on|off") */
int  fpvos_ar_command(fpvos_ar *ar, const char *cmd, char *reply, size_t reply_cap);

/* 60 Hz render tick from ui_mover: renders AR into 960x540 dirty tiles and blits 2x onto dst_1080p
 * underneath hud_over_1080p. Returns 1 if any pixels changed (dirty spans added to out_ink). */
int  fpvos_ar_render_tick(fpvos_ar *ar, uint32_t *dst_1080p, const uint32_t *hud_over_1080p,
                          fpvos_ink *out_ink, uint64_t wall_us);

/* Composite `hud_over_1080p` over the current AR canvas into `dst_1080p` for `spans` only. */
void fpvos_ar_composite_spans(fpvos_ar *ar, uint32_t *dst_1080p,
                              const uint32_t *hud_over_1080p, const fpvos_ink *spans);

/* Preferred zero-upsample hardware path: pushes dirty 960x540 tiles directly to dedicated OSD0
 * plane (hardware-scaled 2x to 1080p by LCDC). Returns 1 if handled on OSD0, 0 if caller should
 * fall back to fpvos_ar_render_tick() on GFX1. */
int  fpvos_ar_render_tick_hw(fpvos_ar *ar, fpvos_video_out *vout, uint64_t wall_us);

#ifdef __cplusplus
}
#endif

#endif /* FPVOS_AR_H */
