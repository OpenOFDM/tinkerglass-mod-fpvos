/*
 * fpvos_ar_session.h — AR racing session orchestrator, PictureClock, HudLead, and .kar recorder/replayer.
 *
 * Parts of this file are ported from kestrel-gnd, the receiver of fpvOS (https://github.com/gehee/kestrel-gnd):
 * ar/session.hpp.
 * Copyright (C) 2026 gehee and the kestrel-gnd contributors.
 * Those parts are free software under the GNU General Public License, version 3, as published by the Free
 * Software Foundation, and come WITHOUT ANY WARRANTY; see LICENSES/GPL-3.0-only.txt. Changed for this mod
 * since 2027-01-01.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later AND GPL-3.0-only
 */
#ifndef FPVOS_AR_SESSION_H
#define FPVOS_AR_SESSION_H

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#include "fpvos_ar_course.h"
#include "fpvos_ar_geom.h"
#include "fpvos_ar_pose.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FPVOS_AR_SUMMARY_S     15.0
#define FPVOS_AR_FLIGHT_LAPS   64
#define FPVOS_AR_LEAD_KEEP     64

typedef struct {
    int    have;
    double newest;
    double stale_since;
} fpvos_ar_pclock;

void fpvos_ar_pclock_init(fpvos_ar_pclock *pc);
/* Returns 1 if timestamp `t` was accepted, 0 if stale (*use holds newest). */
int  fpvos_ar_pclock_take(fpvos_ar_pclock *pc, double t, double wall, double *use);

typedef struct {
    uint64_t gen[16];
    double   t[16];
    double   got[FPVOS_AR_LEAD_KEEP];
    int      n, at;
    uint64_t last_gen;
    double   last_t;
    double   lead;
} fpvos_ar_hud_lead;

void   fpvos_ar_lead_init(fpvos_ar_hud_lead *hl);
void   fpvos_ar_lead_drawn(fpvos_ar_hud_lead *hl, uint64_t gen, double t);
void   fpvos_ar_lead_lit(fpvos_ar_hud_lead *hl, uint64_t gen, double t);
static inline double fpvos_ar_lead_s(const fpvos_ar_hud_lead *hl) { return hl->lead; }

typedef struct {
    int    show;
    char   course[48];
    double laps[FPVOS_AR_FLIGHT_LAPS];
    int    n_laps;
    double best, avg, last, total, before;
    int    new_best;
    double since;
} fpvos_ar_summary;

typedef struct {
    int              show;
    int              recording;
    int              no_heading;
    int              gps_fix;
    int              gps_sats;
    int              gates;
    int              next_gate;
    int              in_lap;
    int              lap_num;
    double           lap_s;
    double           best_s;
    int              have_delta;
    double           delta_s;
    char             course[48];
    char             flash[80];
    int              flash_best;
    int              perf_show;
    uint32_t         perf_us;
    uint32_t         perf_tiles;
    int              perf_hw;  /* 1: OSD0 hardware-scaled, 0: GFX1 NEON fallback */
    int              perf_low; /* 1: budget guard low_detail */
    fpvos_ar_summary summary;
    /* 15 s post-landing race summary card */
    int              summary_show;
    int              summary_laps;
    double           summary_best_s;
    double           summary_last_s;
    double           summary_all_best_s;
    int              summary_new_best;
    char             summary_course[48];
    double           summary_rem_s;
    double           summary_laps_s[3];
    int              summary_n_laps_s;
} fpvos_ar_race_text;

typedef struct {
    fpvos_ar_pose_cfg pose;
    fpvos_ar_lens     lens;
    double            gate_size_m;
    double            drop_dist_m;
    char              library_dir[192];
} fpvos_ar_session_cfg;

typedef struct {
    fpvos_ar_session_cfg cfg;
    fpvos_ar_pose_filter pf;
    fpvos_ar_geo         geo;
    fpvos_ar_race        race;
    fpvos_ar_gate_ned    gates[FPVOS_AR_MAX_GATES];
    int                  n_gates;
    fpvos_ar_gate        pending[FPVOS_AR_MAX_GATES];
    int                  n_pending;
    double               pass_t[FPVOS_AR_MAX_GATES];
    fpvos_ar_vec3        pass_p[FPVOS_AR_MAX_GATES];
    int                  recording;
    int                  ghost_on;
    int                  line_on;
    int                  day_mode;
    char                 course_id[48];
    char                 course_name[48];
    char                 before_id[48];
    double               course_best;
    double               flight_laps[FPVOS_AR_FLIGHT_LAPS];
    int                  n_flight_laps;
    int                  n_flight_gates;
    double               flight_best_before;
    fpvos_ar_summary     summary;
    double               landed_t;
    double               summary_until;
    double               flash_until, flash_lap;
    int                  flash_best;
    char                 notice[80];
    double               notice_until;
    double               last_t;
    int                  armed;        /* -1 unknown, 0 disarmed, 1 armed */
    int                  compass_flag; /* -1 unknown, 0 no, 1 yes */
    int                  gps_fix, gps_sats;
    int                  alt0_ok;
    double               alt0;
    FILE                *rec;
    int                  playing;
    fpvos_ar_race_event  events[FPVOS_AR_RACE_EV_MAX];
    int                  n_events;
} fpvos_ar_session;

void fpvos_ar_session_cfg_default(fpvos_ar_session_cfg *c);
void fpvos_ar_session_init(fpvos_ar_session *s, const fpvos_ar_session_cfg *c);
void fpvos_ar_session_record(fpvos_ar_session *s, FILE *f);
void fpvos_ar_session_set_tilt(fpvos_ar_session *s, double deg);
/* How the camera sits on the quad, degrees: up, right, clockwise. */
void fpvos_ar_session_set_mount(fpvos_ar_session *s, double t, double tilt_deg, double yaw_deg, double roll_deg);
/* The flight controller's gyro stands in for the camera's (fpvos_ar_fc_gyro.h): what comes by fpvos_ar_session_gyro is that from now on,
 * and is lined up anew. */
void fpvos_ar_session_set_stand_in(fpvos_ar_session *s, double t, int on);

/* Sensor & FC inputs */
void fpvos_ar_session_gyro(fpvos_ar_session *s, double t, fpvos_ar_quat q);
void fpvos_ar_session_gyro_reset(fpvos_ar_session *s, double t);
void fpvos_ar_session_gyro_gap(fpvos_ar_session *s, double t); /* some of it was lost: fpvos_ar_pose_gyro_gap */
void fpvos_ar_session_accel(fpvos_ar_session *s, double t, fpvos_ar_vec3 u, double samples, double sum_g2);
void fpvos_ar_session_travel(fpvos_ar_session *s, double t1, double t2, fpvos_ar_vec3 dir, int used, double parallax90_deg);
void fpvos_ar_session_fc_attitude(fpvos_ar_session *s, double t, double roll, double pitch, double heading);
void fpvos_ar_session_gps(fpvos_ar_session *s, double t, double lat, double lon, int fix, int sats, double speed, double course);
void fpvos_ar_session_gps_ned(fpvos_ar_session *s, double t, fpvos_ar_vec3 ne, int fix, int sats, double speed, double course);
void fpvos_ar_session_gps_alt(fpvos_ar_session *s, double t, double alt_m);
void fpvos_ar_session_height(fpvos_ar_session *s, double t, double alt_m, double vario);
void fpvos_ar_session_fc_imu(fpvos_ar_session *s, double t, const int16_t acc[3], const int16_t gyro[3]);
void fpvos_ar_session_imu_raw(fpvos_ar_session *s, double t, const float w[3], const float a[3]);
void fpvos_ar_session_fc_answer(fpvos_ar_session *s, double t, int cmd, const uint8_t *p, int n);
void fpvos_ar_session_set_armed(fpvos_ar_session *s, double t, int armed);
void fpvos_ar_session_set_compass(fpvos_ar_session *s, double t, int compass);

/* Commands ("select <id>", "none", "delete <id>", "record", "drop [dist]", "undo", "finish", "cancel", "race", "ghost on|off") */
int  fpvos_ar_session_command(fpvos_ar_session *s, double t, const char *cmd, char *reply, size_t reply_cap);

/* Advance race for picture at time `t`; fills current pose and HUD race text. */
void fpvos_ar_session_step(fpvos_ar_session *s, double t, fpvos_ar_pose *pose_out, fpvos_ar_race_text *text_out);

/* Replay one .kar line; if it is an 'F' frame line, writes timestamp to *frame_t and returns 2. Returns 1 on other valid lines, 0 on unknown/comment. */
int  fpvos_ar_session_play(fpvos_ar_session *s, const char *line, double *frame_t);

#ifdef __cplusplus
}
#endif

#endif /* FPVOS_AR_SESSION_H */
