/*
 * fpvos_ar_imu.h — Air-unit 1000 Hz camera IMU stream (kestrel-air-IMU1 SEI) and
 * air-clock-stamped flight controller MSP answers (kestrel-air-MSP1 SEI).
 *
 * Parts of this file are ported from kestrel-gnd, the receiver of fpvOS (https://github.com/gehee/kestrel-gnd):
 * motion/imu_stream.hpp, radio/air_imu.hpp, base/fc_answers.hpp.
 * Copyright (C) 2026 gehee and the kestrel-gnd contributors.
 * Those parts are free software under the GNU General Public License, version 3, as published by the Free
 * Software Foundation, and come WITHOUT ANY WARRANTY; see LICENSES/GPL-3.0-only.txt. Changed for this mod
 * since 2027-01-01.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later AND GPL-3.0-only
 */
#ifndef FPVOS_AR_IMU_H
#define FPVOS_AR_IMU_H

#include <pthread.h>
#include <stddef.h>
#include <stdint.h>

#include "fpvos_ar_geom.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FPVOS_AR_IMU_RING     4096u
#define FPVOS_AR_IMU_RAW_MAX  4096u
#define FPVOS_AR_FC_RING      512u

typedef struct {
    int64_t  t_us;
    uint16_t cmd;
    uint8_t  n;
    uint8_t  p[64];
} fpvos_ar_fc_answer;

typedef struct {
    int64_t t;
    float   w[3];
    float   a[3];
} fpvos_ar_imu_raw;

typedef struct {
    int64_t       t;
    fpvos_ar_quat q;
    double        w[3];  /* camera-frame gyro rate, rad/s */
    double        u[3];  /* integrated specific force in start frame, m/s */
    double        a[3];  /* accel in camera axes, g */
    double        n, g2; /* sample count and sum of |a|^2 */
} fpvos_ar_imu_entry;

typedef struct {
    pthread_mutex_t    mu;
    fpvos_ar_imu_entry ring[FPVOS_AR_IMU_RING];
    size_t             head, count;
    fpvos_ar_quat      q;
    double             u[3], n, g2;
    int                angle; /* 0 or 180 */
    uint64_t           samples, messages, resets, gaps;
    int64_t            last_rx_ms;
    double             acc_lp[3];
    int64_t            still_us;
    double             bias[3];
    int                bias_fixed;
    double             blk_sum[3], blk_sq;
    int                blk_n;
    int                tap;
    fpvos_ar_imu_raw   raw[FPVOS_AR_IMU_RAW_MAX];
    size_t             raw_n;
    /* Air-clock-stamped FC answers from kestrel-air-MSP1 SEI */
    fpvos_ar_fc_answer fc[FPVOS_AR_FC_RING];
    size_t             fc_head, fc_count;
} fpvos_ar_imu;

void fpvos_ar_imu_init(fpvos_ar_imu *s);
void fpvos_ar_imu_destroy(fpvos_ar_imu *s);
void fpvos_ar_imu_reset(fpvos_ar_imu *s);
void fpvos_ar_imu_test_fix_bias(fpvos_ar_imu *s, const double dps[3]);

/* Parse trailing SEI NAL units (kestrel-air-IMU1 & kestrel-air-MSP1) from an Annex-B picture.
 * `turned`: 1 if camera is rotated 180 deg. `rx_ms`: monotonic ms on goggles.
 * Returns bitmask: bit 0 = IMU1 seen, bit 1 = MSP1 seen. */
int fpvos_ar_imu_feed_picture(fpvos_ar_imu *s, const uint8_t *annexb, size_t len, int turned, int64_t rx_ms);

/* Direct NAL parsers (2-byte HEVC NAL header first, no start code). */
int fpvos_ar_imu_feed_sei_nal(fpvos_ar_imu *s, const uint8_t *nal, size_t len, int turned, int64_t rx_ms);

/* Lookups by air-unit CLOCK_MONOTONIC timestamp (us). */
int fpvos_ar_imu_orientation_at(fpvos_ar_imu *s, int64_t t_us, fpvos_ar_quat *out);
int fpvos_ar_imu_velocity_at(fpvos_ar_imu *s, int64_t t_us, double u[3], double *samples, double *sum_g2);
int fpvos_ar_imu_resting_down(fpvos_ar_imu *s, double down[3]);
int64_t fpvos_ar_imu_extend_stamp(fpvos_ar_imu *s, uint32_t cap32);
uint64_t fpvos_ar_imu_resets(fpvos_ar_imu *s);
uint64_t fpvos_ar_imu_messages(fpvos_ar_imu *s); /* with the camera's gyro, so far: none from a camera without one */

/* Raw IMU tap for .kar recording. */
void   fpvos_ar_imu_raw_tap(fpvos_ar_imu *s, int on);
size_t fpvos_ar_imu_take_raw(fpvos_ar_imu *s, fpvos_ar_imu_raw *out, size_t cap);

/* Drain air-clock-stamped FC answers from kestrel-air-MSP1 SEI. */
size_t fpvos_ar_imu_take_fc(fpvos_ar_imu *s, fpvos_ar_fc_answer *out, size_t cap);

#ifdef __cplusplus
}
#endif

#endif /* FPVOS_AR_IMU_H */
