/*
 * fpvos_ar_pose.h — 6-DoF AR pose filter and 16-state EKF (camera gyro + GPS + baro + FC accel/attitude + optical flow).
 *
 * Parts of this file are ported from kestrel-gnd, the receiver of fpvOS (https://github.com/gehee/kestrel-gnd):
 * ar/pose.hpp.
 * Copyright (C) 2026 gehee and the kestrel-gnd contributors.
 * Those parts are free software under the GNU General Public License, version 3, as published by the Free
 * Software Foundation, and come WITHOUT ANY WARRANTY; see LICENSES/GPL-3.0-only.txt. Changed for this mod
 * since 2027-01-01.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later AND GPL-3.0-only
 */
#ifndef FPVOS_AR_POSE_H
#define FPVOS_AR_POSE_H

#include <stddef.h>
#include <stdint.h>

#include "fpvos_ar_course.h"
#include "fpvos_ar_geom.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FPVOS_AR_GYRO_MAX    512
#define FPVOS_AR_FCACC_MAX   400
#define FPVOS_AR_ATT_MAX     8
#define FPVOS_AR_MQ_MAX      64
#define FPVOS_AR_TV_WAIT_MAX 256
#define FPVOS_AR_TV_BIN_MAX  64
#define FPVOS_AR_TV_HIST_MAX 256

typedef struct {
    double tilt_deg;
    double yaw_deg, roll_deg;      /* and the few degrees it sits askew */
    double tau_level_s;
    double tau_level_rest_s;
    double tau_north_s;
    double fc_delay_s;
    double gps_delay_s;
    double max_rate_dps;
    double heading_max_pitch;
    int    heading_from_course;
    double course_min_speed;
    double course_max_turn_dps;
    int    course_snap_n;
    double tau_course_s;
    double course_reject_deg;
    double course_distrust_deg;
    double course_agree_deg;
    int    course_agree_n;
    double thrust_tau_s;
    double thrust_drag;
    double thrust_min_speed;
    double thrust_min_n;
    double thrust_max_sd_deg;
    double thrust_turn_s;
    int    ekf;
    int    ekf_accel;
    int    ekf_fc_accel;
    double fc_acc_delay_s;
    double fc_acc_tilt_deg;
    double ekf_delay_s;
    double ekf_gps_pos_m;
    double ekf_gps_vel;
    double ekf_baro_m;
    double ekf_gate;
    double ekf_level_deg;
    double ekf_north_sd_deg;
    double ekf_north_sure_deg;
    double ekf_q_model;
    double ekf_q_accel;
    double ekf_q_coast;
    double ekf_q_north_dps;
    /* With the flight controller's gyro standing in for the camera's, which is some times less exact: */
    double stand_q_north_dps;
    double stand_q_level_dps;
    double stand_level_deg;        /* so far off the flight controller's level, */
    int    stand_level_n;          /* so many times in a row: that level */
    double ekf_q_wind;
    double ekf_q_thrust;
    double ekf_q_push;
    int    travel_north;
    double travel_min_speed;
    int    travel_min_used;
    double travel_min_parallax_deg;
    double travel_window_s;
    int    travel_min_n;
    double travel_gain;
    double travel_snap_deg;
    int    travel_snap_n;
    int    travel_snap_first_s;
    double travel_hold_s;
    double extrapolate_s;
    double stale_s;
    double still_turn_deg;
    double still_speed;
    int    still_speed_n;
    double still_after_s;
    double still_jump_m;
    double still_lock_s;
    double still_resume_m;
    double gps_alpha;
    double gps_alpha_along;
    double ease_s;
    double gps_period_s;
    double accel_alpha;
    double accel_s;
    double gps_creep_s;
    double alt_alpha;
    double alt_rate_alpha;
    double baro_pitch_m_per_deg;
    double baro_pitch_deg;
    double baro_pitch_tau_s;
    double alt_accel_alpha;
} fpvos_ar_pose_cfg;

typedef struct {
    double        t;
    fpvos_ar_quat q;
    fpvos_ar_vec3 u;
    int           has_u;
} fpvos_ar_gyro_pt;

typedef struct {
    double        t;
    fpvos_ar_quat q;
} fpvos_ar_att_pt;

typedef struct {
    double        t;
    fpvos_ar_vec3 a;
} fpvos_ar_fcacc_pt;

typedef struct {
    int    ok;
    double p, v, a, t;
    double o, od, ts;
    double a_max_s;
} fpvos_ar_glide;

typedef struct {
    int           ok;
    double        t;
    fpvos_ar_vec3 p, v;
    double        th[3];
    double        ba[3];
    double        k, wx, wy, f;
    int           far;
    double        P[16][16];
} fpvos_ar_ekf;

enum { FPVOS_AR_MEAS_FIX = 0, FPVOS_AR_MEAS_HEIGHT = 1 };

typedef struct {
    int    kind;
    double t, a, b, c, d;
} fpvos_ar_meas;

typedef struct {
    double        t1, tm;
    fpvos_ar_vec3 dir;
} fpvos_ar_tv_wait;

typedef struct {
    double t, d, turned;
} fpvos_ar_tv_reading;

typedef struct {
    fpvos_ar_pose_cfg   cfg;
    fpvos_ar_quat       mount, fc_mount;
    fpvos_ar_fcacc_pt   fcs[FPVOS_AR_FCACC_MAX];
    int                 fcs_n;
    fpvos_ar_vec3       fu;
    fpvos_ar_gyro_pt    g[FPVOS_AR_GYRO_MAX];
    int                 g_n;
    fpvos_ar_att_pt     a[FPVOS_AR_ATT_MAX];
    int                 a_n;
    int                 nf, nh;
    double              f_t, h_t;
    fpvos_ar_glide      gx, gy, gz;
    fpvos_ar_ekf        ek;
    fpvos_ar_tv_wait    tv_wait[FPVOS_AR_TV_WAIT_MAX];
    int                 tv_wait_n;
    int                 tv_have_fix;
    double              tv_fix_t;
    fpvos_ar_vec3       tv_fix_v;
    double              tv_bin[FPVOS_AR_TV_BIN_MAX];
    double              tv_bin_yaw[FPVOS_AR_TV_BIN_MAX];
    int                 tv_bin_n;
    fpvos_ar_tv_reading tv_hist[FPVOS_AR_TV_HIST_MAX];
    int                 tv_hist_n;
    double              tv_bin_s, tv_last, tv_turned;
    int                 tv_seconds;
    double              ek_fix_t;
    fpvos_ar_meas       mq[FPVOS_AR_MQ_MAX];
    int                 mq_n;
    double              asked_t;
    int                 ep_ok;
    double              ep, ep_rx;
    fpvos_ar_vec3       ep_z, ep_v;
    fpvos_ar_quat       c;
    int                 level, north, course_ok;
    int                 thr_ok, thr_have;
    double              thr_t, thr_n, thr_yy;
    double              thr_a[4][4], thr_b[4];
    fpvos_ar_vec3       thr_v;
    int                 agree_n;
    double              last_corr_t;
    int                 still, armed, compass;
    int                 stand_in, level_off_n;
    /* This pose against the flight controller's attitude, smoothed; and, after a gap in the gyro, being lined up by it again: since
     * when, whether north was known, how fast the best sample so far was turning */
    fpvos_ar_quat       fc_off;
    int                 fc_off_ok, regain, regain_north;
    double              regain_t, regain_rate;
    int                 course_n;
    double              course_s, course_c, course_first, course_t;
    double              crs_prev, crs_prev_t;
    double              north_s, north_c, north_turned;
    double              quiet_since;
    int                 fast_n;
    int                 hold_n, hold_hn;
    double              hold_x, hold_y, hold_alt;
    double              hold_t0, hold_ht0;
    int                 far_n;
    fpvos_ar_vec3       raw_z;
    double              raw_speed, raw_course;
    double              fix_seen_t;
    int                 last_hold_ok;
    double              last_hold_x, last_hold_y;
    int                 fx_ok, alt_ok, ground_ok;
    fpvos_ar_vec3       fx, fv, fa;
    double              fx_t, alt, alt_t, ground;
    double              alt_raw, alt_rate, alt_acc;
    double              fc_nose_down, fc_nose_t;
} fpvos_ar_pose_filter;

void          fpvos_ar_pose_cfg_default(fpvos_ar_pose_cfg *c);
void          fpvos_ar_pose_init(fpvos_ar_pose_filter *pf, const fpvos_ar_pose_cfg *c);
void          fpvos_ar_pose_configure(fpvos_ar_pose_filter *pf, const fpvos_ar_pose_cfg *c);
void          fpvos_ar_pose_reset(fpvos_ar_pose_filter *pf);
void          fpvos_ar_pose_gyro_reset(fpvos_ar_pose_filter *pf);
/* Samples of the gyro lost before t (the video gone for a moment): how the camera turned meanwhile is not known. The place, the height and
 * what is known of north are kept; the orientation is lined up again on the flight controller's attitude. */
void          fpvos_ar_pose_gyro_gap(fpvos_ar_pose_filter *pf, double t);
void          fpvos_ar_pose_gyro(fpvos_ar_pose_filter *pf, double t, fpvos_ar_quat q);
void          fpvos_ar_pose_accel(fpvos_ar_pose_filter *pf, double t, fpvos_ar_vec3 u);
void          fpvos_ar_pose_fc_accel(fpvos_ar_pose_filter *pf, double t, fpvos_ar_vec3 a_flu_g);
void          fpvos_ar_pose_travel(fpvos_ar_pose_filter *pf, double t1, double t2, fpvos_ar_vec3 dir, int used, double parallax90_deg);
void          fpvos_ar_pose_fc_attitude(fpvos_ar_pose_filter *pf, double t_rx, double roll, double pitch, double heading);
void          fpvos_ar_pose_fix(fpvos_ar_pose_filter *pf, double t_rx, fpvos_ar_vec3 ne, double speed, double course_deg);
void          fpvos_ar_pose_height(fpvos_ar_pose_filter *pf, double t_rx, double alt_m, double vario);
void          fpvos_ar_pose_set_armed(fpvos_ar_pose_filter *pf, int armed);
void          fpvos_ar_pose_set_stand_in(fpvos_ar_pose_filter *pf, int on);
void          fpvos_ar_pose_set_compass(fpvos_ar_pose_filter *pf, int compass);
fpvos_ar_pose fpvos_ar_pose_at(fpvos_ar_pose_filter *pf, double t);
int           fpvos_ar_pose_gyro_live(const fpvos_ar_pose_filter *pf, double t);
void          fpvos_ar_pose_ekf_debug(const fpvos_ar_pose_filter *pf, char *buf, size_t cap);

/* Internal EKF hooks (service/fpvos_ar_ekf.c) */
void fpvos_ar_ekf_reset(fpvos_ar_pose_filter *pf);
void fpvos_ar_ekf_start(fpvos_ar_pose_filter *pf, double t);
void fpvos_ar_ekf_measure(fpvos_ar_pose_filter *pf, fpvos_ar_meas m);
void fpvos_ar_ekf_advance(fpvos_ar_pose_filter *pf, double th);
void fpvos_ar_ekf_level(fpvos_ar_pose_filter *pf, double rx, double ry, double sd_deg);
void fpvos_ar_ekf_north_reset(fpvos_ar_pose_filter *pf);
int  fpvos_ar_ekf_north_sure(const fpvos_ar_pose_filter *pf);
int  fpvos_ar_ekf_predict(const fpvos_ar_pose_filter *pf, double t, fpvos_ar_vec3 *p, fpvos_ar_vec3 *v, fpvos_ar_vec3 *acc);

static inline int fpvos_ar_ekf_draws(const fpvos_ar_pose_filter *pf) { return pf->ek.ok && !pf->still; }
static inline int fpvos_ar_ekf_draws_height(const fpvos_ar_pose_filter *pf) { return fpvos_ar_ekf_draws(pf) && pf->cfg.ekf_accel; }

#ifdef __cplusplus
}
#endif

#endif /* FPVOS_AR_POSE_H */
