/*
 * fpvos_ar_course.h — AR race gates course, location-indexed library, and lap/ghost race engine.
 *
 * Parts of this file are ported from kestrel-gnd, the receiver of fpvOS (https://github.com/gehee/kestrel-gnd):
 * ar/course.hpp, ar/library.hpp, ar/race.hpp.
 * Copyright (C) 2026 gehee and the kestrel-gnd contributors.
 * Those parts are free software under the GNU General Public License, version 3, as published by the Free
 * Software Foundation, and come WITHOUT ANY WARRANTY; see LICENSES/GPL-3.0-only.txt. Changed for this mod
 * since 2027-01-01.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later AND GPL-3.0-only
 */
#ifndef FPVOS_AR_COURSE_H
#define FPVOS_AR_COURSE_H

#include <stddef.h>
#include <stdint.h>

#include "fpvos_ar_geom.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FPVOS_AR_MAX_GATES      32
#define FPVOS_AR_MAX_COURSES    64
#define FPVOS_AR_RACE_PATH_MAX  2048 /* 204 s at 10 Hz */
#define FPVOS_AR_RACE_EV_MAX    8

#define FPVOS_AR_MAX_GATE_TOP_M 120.0
#define FPVOS_AR_MIN_GATE_H_M   2.0
#define FPVOS_AR_GATE_CLEAR_M   0.5
#define FPVOS_AR_RACE_MARGIN_M  1.5

typedef struct {
    int           att;
    int           north;
    int           pos;
    int           still;
    fpvos_ar_quat q;
    fpvos_ar_vec3 p, v;
} fpvos_ar_pose;

static inline fpvos_ar_vec3 fpvos_ar_pose_forward(const fpvos_ar_pose *p) {
    return ar_rotate(p->q, ar_v3(0.0, 0.0, 1.0));
}

typedef struct {
    double lat, lon, height, heading, size;
} fpvos_ar_gate;

typedef struct {
    fpvos_ar_vec3 c;
    double        heading, size;
} fpvos_ar_gate_ned;

static inline fpvos_ar_vec3 ar_gate_right(const fpvos_ar_gate_ned *g) {
    return ar_v3(-sin(g->heading * FPVOS_AR_DEG), cos(g->heading * FPVOS_AR_DEG), 0.0);
}
static inline fpvos_ar_vec3 ar_gate_normal(const fpvos_ar_gate_ned *g) {
    return ar_v3(cos(g->heading * FPVOS_AR_DEG), sin(g->heading * FPVOS_AR_DEG), 0.0);
}
static inline double ar_min_gate_centre(double size_m) {
    const double h = size_m * 0.5 + FPVOS_AR_GATE_CLEAR_M;
    return h > FPVOS_AR_MIN_GATE_H_M ? h : FPVOS_AR_MIN_GATE_H_M;
}

/* Course I/O and geometry */
int               fpvos_ar_load_course(const char *path, fpvos_ar_gate *gates, int max_gates);
int               fpvos_ar_save_course(const char *path, const fpvos_ar_gate *gates, int n_gates, const char *header);
fpvos_ar_gate_ned fpvos_ar_gate_to_ned(const fpvos_ar_geo *geo, const fpvos_ar_gate *g);
fpvos_ar_gate     fpvos_ar_ned_to_gate(const fpvos_ar_geo *geo, const fpvos_ar_gate_ned *g);
int               fpvos_ar_drop_gate(const fpvos_ar_pose *pose, double dist_m, double size_m, int n_gates,
                                     fpvos_ar_gate_ned *out, const char **why);
void              fpvos_ar_smooth_headings(fpvos_ar_gate_ned *gates, int n_gates);
double            fpvos_ar_distance_m(double lat0, double lon0, double lat1, double lon1);

/* Library */
typedef struct {
    char    id[48];
    char    name[48];
    int     gates;
    double  lat, lon;
    double  length_m;
    int64_t recorded;
    double  best_s;
    double  dist_m; /* -1 if not queried via nearby */
} fpvos_ar_course_info;

fpvos_ar_course_info fpvos_ar_describe_course(const fpvos_ar_gate *gates, int n_gates);
int fpvos_ar_lib_list(const char *dir, fpvos_ar_course_info *out, int max_out);
int fpvos_ar_lib_nearby(const char *dir, double lat, double lon, double radius_m, fpvos_ar_course_info *out, int max_out);
int fpvos_ar_lib_find(const char *dir, const char *id, fpvos_ar_course_info *info);
int fpvos_ar_lib_load(const char *dir, const char *id, fpvos_ar_gate *gates, int max_gates);
int fpvos_ar_lib_add(const char *dir, const fpvos_ar_gate *gates, int n_gates, int64_t now_s, char *out_id, size_t id_cap);
int fpvos_ar_lib_remove(const char *dir, const char *id);
int fpvos_ar_lib_set_best(const char *dir, const char *id, double best_s);
int fpvos_ar_lib_import(const char *dir, const char *old_file, int64_t now_s);

/* Race engine */
enum { FPVOS_AR_EV_PASS = 0, FPVOS_AR_EV_LAP_START = 1, FPVOS_AR_EV_LAP = 2 };

typedef struct {
    int    kind;
    int    gate;
    double t;
    double lap_s;
    int    best;
} fpvos_ar_race_event;

typedef struct {
    double        t;
    fpvos_ar_vec3 p;
} fpvos_ar_path_sample;

typedef struct {
    fpvos_ar_gate_ned    gates[FPVOS_AR_MAX_GATES];
    int                  n_gates;
    int                  next_gate;
    int                  in_lap;
    double               lap_t0, best_s, last_s;
    int                  laps;
    int                  have_prev;
    double               prev_t;
    fpvos_ar_vec3        prev_p;
    fpvos_ar_path_sample path[FPVOS_AR_RACE_PATH_MAX];
    int                  path_n;
    fpvos_ar_path_sample best_path[FPVOS_AR_RACE_PATH_MAX];
    int                  best_path_n;
    double               split[FPVOS_AR_MAX_GATES];
    double               best_split[FPVOS_AR_MAX_GATES];
    int                  has_best_split;
    double               delta_s;
    int                  have_delta;
} fpvos_ar_race;

void   fpvos_ar_race_init(fpvos_ar_race *r);
void   fpvos_ar_race_set_gates(fpvos_ar_race *r, const fpvos_ar_gate_ned *gates, int n_gates);
void   fpvos_ar_race_restart(fpvos_ar_race *r);
int    fpvos_ar_race_step(fpvos_ar_race *r, double t, fpvos_ar_vec3 p, fpvos_ar_race_event *ev, int max_ev);
int    fpvos_ar_race_ghost_at(const fpvos_ar_race *r, double t, fpvos_ar_vec3 *out);
void   fpvos_ar_format_time(double sec, char *buf, size_t cap);

#ifdef __cplusplus
}
#endif

#endif /* FPVOS_AR_COURSE_H */
