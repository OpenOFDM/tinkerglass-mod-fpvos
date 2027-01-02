/*
 * fpvos_ar_fc_gyro.h — AR with air units whose camera has no gyro (Ascent Lite+, Nexus X5, GT Pro): the flight controller's gyro
 * (MSP_RAW_IMU, 50 to 75 answers a second in the video's kestrel-air-MSP1 SEI) stands in for the camera's, and how the camera sits
 * on the quad is learned from how the pictures turn against it.
 *
 * Parts of this file are ported from kestrel-gnd, the receiver of fpvOS (https://github.com/gehee/kestrel-gnd):
 * ar/fc_gyro.hpp, ar/calib.hpp.
 * Copyright (C) 2026 gehee and the kestrel-gnd contributors.
 * Those parts are free software under the GNU General Public License, version 3, as published by the Free
 * Software Foundation, and come WITHOUT ANY WARRANTY; see LICENSES/GPL-3.0-only.txt. Changed for this mod
 * since 2027-01-02.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later AND GPL-3.0-only
 */
#ifndef FPVOS_AR_FC_GYRO_H
#define FPVOS_AR_FC_GYRO_H

#include <stddef.h>
#include <stdint.h>

#include "fpvos_ar_geom.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FPVOS_AR_FCG_PER_DPS 16.4   /* Betaflight's gyro in MSP_RAW_IMU: counts a degree a second */
#define FPVOS_AR_FCG_GAP_S   0.12   /* answers farther apart than this: the turn between is not known */
#define FPVOS_AR_FCG_AHEAD_S 0.066  /* carried on past the newest at its rate for this long */
#define FPVOS_AR_FCG_LATE_S  0.006  /* an answer's gyro was measured this much before the answer is stamped */
#define FPVOS_AR_FCG_MAX     512    /* some 7 s of answers */

typedef struct {
    double        t;
    fpvos_ar_quat q;
    fpvos_ar_vec3 w;       /* rad/s, the offset taken off */
    uint32_t      losses;
} fpvos_ar_fcg_pt;

typedef struct {
    fpvos_ar_fcg_pt s[FPVOS_AR_FCG_MAX];
    int             n;
    uint32_t        losses;
    fpvos_ar_vec3   bias, sum; /* its offset, learned while it hardly turns */
    double          sq;
    int             bn;
    fpvos_ar_quat   mount;     /* how the camera sits on the airframe: may be set at any time */
} fpvos_ar_fc_gyro;

void fpvos_ar_fcg_init(fpvos_ar_fc_gyro *g, fpvos_ar_quat mount);
/* An answer's gyro as sent (forward, left, up), come at t: the air unit's clock, seconds. */
void fpvos_ar_fcg_add(fpvos_ar_fc_gyro *g, double t, const int16_t gyro[3]);
double fpvos_ar_fcg_newest(const fpvos_ar_fc_gyro *g); /* -1e9: none */
/* The camera's orientation at t from an arbitrary start. 0: no answers around t. */
int  fpvos_ar_fcg_camera_at(const fpvos_ar_fc_gyro *g, double t, fpvos_ar_quat *q);
/* The airframe's turn from t1 to t2, as its axes at t1 see the ones at t2. 0 over a gap. */
int  fpvos_ar_fcg_turn(const fpvos_ar_fc_gyro *g, double t1, double t2, fpvos_ar_quat *q);

#define FPVOS_AR_MOUNT_PAIRS     800
#define FPVOS_AR_MOUNT_MIN_PAIRS 60
#define FPVOS_AR_MOUNT_SD_DEG    0.7  /* known this well: taken */
#define FPVOS_AR_MOUNT_MOVED_DEG 2.0  /* this far from what was known: the camera was moved, or it is another quad */

typedef struct { fpvos_ar_vec3 cam, body; double hfov; } fpvos_ar_mount_pair; /* one turn, rad: as the picture has it, as the airframe */

typedef struct {
    fpvos_ar_mount_pair p[FPVOS_AR_MOUNT_PAIRS], good[FPVOS_AR_MOUNT_PAIRS];
    double              e[FPVOS_AR_MOUNT_PAIRS], sorted[FPVOS_AR_MOUNT_PAIRS];
    int                 n;
    double              solved_t;
    /* the last solution */
    int                 ok;
    double              tilt_deg, yaw_deg, roll_deg, sd_deg;
    double              hfov_deg;  /* about how wide the lens is, by the same turns */
} fpvos_ar_mount_learn;

int  fpvos_ar_mount_sane(double tilt_deg, double yaw_deg, double roll_deg);
void fpvos_ar_mount_init(fpvos_ar_mount_learn *m);
/* Between two pictures, the second from t: the airframe's turn (fpvos_ar_fcg_turn) and the camera's as seen with the lens taken as
 * hfov_deg wide (fpvos_ar_fit_travel's, and how many points agree with it).
 * Returns 1 when it has been solved anew (once a second) and is known well enough. */
int  fpvos_ar_mount_seen(fpvos_ar_mount_learn *m, double t, fpvos_ar_quat airframe, fpvos_ar_quat seen, int used, double hfov_deg);

#ifdef __cplusplus
}
#endif

#endif /* FPVOS_AR_FC_GYRO_H */