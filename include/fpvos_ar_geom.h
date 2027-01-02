/*
 * fpvos_ar_geom.h — AR race gates geometry, quaternions, flat-earth NED projection, and fisheye/pinhole lens.
 *
 * Parts of this file are ported from kestrel-gnd, the receiver of fpvOS (https://github.com/gehee/kestrel-gnd):
 * ar/geom.hpp, ar/lens.hpp, motion/quat.hpp.
 * Copyright (C) 2026 gehee and the kestrel-gnd contributors.
 * Those parts are free software under the GNU General Public License, version 3, as published by the Free
 * Software Foundation, and come WITHOUT ANY WARRANTY; see LICENSES/GPL-3.0-only.txt. Changed for this mod
 * since 2027-01-01.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later AND GPL-3.0-only
 */
#ifndef FPVOS_AR_GEOM_H
#define FPVOS_AR_GEOM_H

#include <math.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FPVOS_AR_PI  3.14159265358979323846
#define FPVOS_AR_DEG (FPVOS_AR_PI / 180.0)

typedef struct {
    double x, y, z;
} fpvos_ar_vec3;

typedef struct {
    double w, x, y, z;
} fpvos_ar_quat;

static inline fpvos_ar_vec3 ar_v3(double x, double y, double z) {
    fpvos_ar_vec3 v = { x, y, z };
    return v;
}
static inline fpvos_ar_vec3 ar_vadd(fpvos_ar_vec3 a, fpvos_ar_vec3 b) { return ar_v3(a.x + b.x, a.y + b.y, a.z + b.z); }
static inline fpvos_ar_vec3 ar_vsub(fpvos_ar_vec3 a, fpvos_ar_vec3 b) { return ar_v3(a.x - b.x, a.y - b.y, a.z - b.z); }
static inline fpvos_ar_vec3 ar_vmul(fpvos_ar_vec3 a, double k) { return ar_v3(a.x * k, a.y * k, a.z * k); }
static inline double ar_vdot(fpvos_ar_vec3 a, fpvos_ar_vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline double ar_vnorm(fpvos_ar_vec3 a) { return sqrt(ar_vdot(a, a)); }
static inline fpvos_ar_vec3 ar_vlerp(fpvos_ar_vec3 a, fpvos_ar_vec3 b, double f) { return ar_vadd(a, ar_vmul(ar_vsub(b, a), f)); }
static inline fpvos_ar_vec3 ar_vcross(fpvos_ar_vec3 a, fpvos_ar_vec3 b) {
    return ar_v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}

static inline fpvos_ar_quat ar_qident(void) {
    fpvos_ar_quat q = { 1.0, 0.0, 0.0, 0.0 };
    return q;
}

static inline fpvos_ar_quat ar_qconj(fpvos_ar_quat q) {
    fpvos_ar_quat r = { q.w, -q.x, -q.y, -q.z };
    return r;
}

static inline fpvos_ar_quat ar_qnorm(fpvos_ar_quat q) {
    const double n = sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    if (n < 1e-15) return ar_qident();
    const double inv = 1.0 / n;
    fpvos_ar_quat r = { q.w * inv, q.x * inv, q.y * inv, q.z * inv };
    return r;
}

static inline fpvos_ar_quat ar_qmul(fpvos_ar_quat a, fpvos_ar_quat b) {
    fpvos_ar_quat r = {
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w
    };
    return r;
}

static inline fpvos_ar_quat ar_qexp(const double v[3]) {
    const double th = sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    if (th < 1e-12) {
        fpvos_ar_quat r = { 1.0, 0.5 * v[0], 0.5 * v[1], 0.5 * v[2] };
        return ar_qnorm(r);
    }
    const double s = sin(0.5 * th) / th;
    fpvos_ar_quat r = { cos(0.5 * th), v[0] * s, v[1] * s, v[2] * s };
    return r;
}

static inline void ar_qlog(fpvos_ar_quat q, double out[3]) {
    if (q.w < 0.0) { q.w = -q.w; q.x = -q.x; q.y = -q.y; q.z = -q.z; }
    const double vn = sqrt(q.x * q.x + q.y * q.y + q.z * q.z);
    if (vn < 1e-12) {
        out[0] = 2.0 * q.x; out[1] = 2.0 * q.y; out[2] = 2.0 * q.z;
        return;
    }
    const double k = 2.0 * atan2(vn, q.w) / vn;
    out[0] = q.x * k; out[1] = q.y * k; out[2] = q.z * k;
}

static inline void ar_qmat(fpvos_ar_quat q, double m[9]) {
    const double xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
    const double xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
    const double wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;
    m[0] = 1.0 - 2.0 * (yy + zz); m[1] = 2.0 * (xy - wz);       m[2] = 2.0 * (xz + wy);
    m[3] = 2.0 * (xy + wz);       m[4] = 1.0 - 2.0 * (xx + zz); m[5] = 2.0 * (yz - wx);
    m[6] = 2.0 * (xz - wy);       m[7] = 2.0 * (yz + wx);       m[8] = 1.0 - 2.0 * (xx + yy);
}

static inline fpvos_ar_quat ar_qslerp(fpvos_ar_quat a, fpvos_ar_quat b, double f) {
    double d = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
    if (d < 0.0) {
        b.w = -b.w; b.x = -b.x; b.y = -b.y; b.z = -b.z;
        d = -d;
    }
    if (d > 0.9995) {
        fpvos_ar_quat r = {
            a.w + (b.w - a.w) * f, a.x + (b.x - a.x) * f,
            a.y + (b.y - a.y) * f, a.z + (b.z - a.z) * f
        };
        return ar_qnorm(r);
    }
    if (d > 1.0) d = 1.0;
    const double th = acos(d), s = sin(th);
    const double wa = sin((1.0 - f) * th) / s, wb = sin(f * th) / s;
    fpvos_ar_quat r = {
        a.w * wa + b.w * wb, a.x * wa + b.x * wb,
        a.y * wa + b.y * wb, a.z * wa + b.z * wb
    };
    return ar_qnorm(r);
}

static inline fpvos_ar_vec3 ar_rotate(fpvos_ar_quat q, fpvos_ar_vec3 v) {
    double m[9];
    ar_qmat(q, m);
    return ar_v3(m[0] * v.x + m[1] * v.y + m[2] * v.z,
                 m[3] * v.x + m[4] * v.y + m[5] * v.z,
                 m[6] * v.x + m[7] * v.y + m[8] * v.z);
}

static inline fpvos_ar_quat ar_axis_angle(double x, double y, double z, double a) {
    const double s = sin(a * 0.5);
    fpvos_ar_quat q = { cos(a * 0.5), x * s, y * s, z * s };
    return q;
}

static inline fpvos_ar_quat ar_from_matrix(const double m[9]) {
    fpvos_ar_quat q;
    const double tr = m[0] + m[4] + m[8];
    if (tr > 0.0) {
        const double s = sqrt(tr + 1.0) * 2.0;
        q.w = 0.25 * s; q.x = (m[7] - m[5]) / s; q.y = (m[2] - m[6]) / s; q.z = (m[3] - m[1]) / s;
    } else if (m[0] > m[4] && m[0] > m[8]) {
        const double s = sqrt(1.0 + m[0] - m[4] - m[8]) * 2.0;
        q.w = (m[7] - m[5]) / s; q.x = 0.25 * s; q.y = (m[1] + m[3]) / s; q.z = (m[2] + m[6]) / s;
    } else if (m[4] > m[8]) {
        const double s = sqrt(1.0 + m[4] - m[0] - m[8]) * 2.0;
        q.w = (m[2] - m[6]) / s; q.x = (m[1] + m[3]) / s; q.y = 0.25 * s; q.z = (m[5] + m[7]) / s;
    } else {
        const double s = sqrt(1.0 + m[8] - m[0] - m[4]) * 2.0;
        q.w = (m[3] - m[1]) / s; q.x = (m[2] + m[6]) / s; q.y = (m[5] + m[7]) / s; q.z = 0.25 * s;
    }
    return ar_qnorm(q);
}

static inline fpvos_ar_quat ar_from_euler(double roll_deg, double pitch_deg, double heading_deg) {
    return ar_qmul(ar_axis_angle(0.0, 0.0, 1.0, heading_deg * FPVOS_AR_DEG),
                   ar_qmul(ar_axis_angle(0.0, 1.0, 0.0, pitch_deg * FPVOS_AR_DEG),
                           ar_axis_angle(1.0, 0.0, 0.0, roll_deg * FPVOS_AR_DEG)));
}

static inline double ar_heading_of(fpvos_ar_quat q) {
    double m[9];
    ar_qmat(q, m);
    const double h = atan2(m[3], m[0]) / FPVOS_AR_DEG;
    return h < 0.0 ? h + 360.0 : h;
}

static inline fpvos_ar_quat ar_camera_mount(double tilt_deg) {
    const double a = tilt_deg * FPVOS_AR_DEG, c = cos(a), s = sin(a);
    const double m[9] = { 0.0, s, c, 1.0, 0.0, 0.0, 0.0, c, -s };
    return ar_from_matrix(m);
}

/* With how far it looks to the right and leans clockwise */
static inline fpvos_ar_quat ar_camera_mount3(double tilt_deg, double yaw_deg, double roll_deg) {
    if (yaw_deg == 0.0 && roll_deg == 0.0) return ar_camera_mount(tilt_deg);
    return ar_qmul(ar_from_euler(roll_deg, tilt_deg, yaw_deg), ar_camera_mount(0.0));
}

static inline double ar_angle_diff(double a, double b) {
    double d = fmod(a - b, 360.0);
    if (d > 180.0) d -= 360.0;
    if (d < -180.0) d += 360.0;
    return d;
}

/* Flat-earth NED origin (Earth radius 6,371,000 m) */
typedef struct {
    double lat0, lon0, k_lon;
    int    set;
} fpvos_ar_geo;

static inline void ar_geo_set_origin(fpvos_ar_geo *g, double lat, double lon) {
    g->lat0 = lat;
    g->lon0 = lon;
    g->k_lon = 6371000.0 * FPVOS_AR_DEG * cos(lat * FPVOS_AR_DEG);
    g->set = 1;
}

static inline fpvos_ar_vec3 ar_geo_to_ned(const fpvos_ar_geo *g, double lat, double lon, double height_m) {
    return ar_v3((lat - g->lat0) * 6371000.0 * FPVOS_AR_DEG, (lon - g->lon0) * g->k_lon, -height_m);
}

static inline void ar_geo_to_latlon(const fpvos_ar_geo *g, fpvos_ar_vec3 p, double *lat, double *lon) {
    *lat = g->lat0 + p.x / (6371000.0 * FPVOS_AR_DEG);
    *lon = g->lon0 + p.y / g->k_lon;
}

/* Equidistant fisheye / pinhole lens */
enum { FPVOS_AR_LENS_FISHEYE = 0, FPVOS_AR_LENS_PINHOLE = 1 };

typedef struct {
    int    kind;
    int    w, h;
    double f;
    double cx, cy;
    double max_deg;
} fpvos_ar_lens;

static inline fpvos_ar_lens ar_lens_fisheye_hfov(int w, int h, double hfov_deg) {
    fpvos_ar_lens l;
    l.kind = FPVOS_AR_LENS_FISHEYE;
    l.w = w;
    l.h = h;
    l.cx = w * 0.5;
    l.cy = h * 0.5;
    l.f = (w * 0.5) / (hfov_deg * 0.5 * FPVOS_AR_DEG);
    l.max_deg = 100.0;
    return l;
}

static inline int ar_lens_project(const fpvos_ar_lens *l, fpvos_ar_vec3 c, double *u, double *v) {
    if (l->kind == FPVOS_AR_LENS_PINHOLE) {
        if (c.z < 0.05 * sqrt(c.x * c.x + c.y * c.y + c.z * c.z)) return 0;
        *u = l->cx + l->f * c.x / c.z;
        *v = l->cy + l->f * c.y / c.z;
        return 1;
    }
    const double r = sqrt(c.x * c.x + c.y * c.y);
    const double theta = atan2(r, c.z);
    if (theta > l->max_deg * FPVOS_AR_DEG) return 0;
    if (r < 1e-12) {
        *u = l->cx;
        *v = l->cy;
        return 1;
    }
    const double k = l->f * theta / r;
    *u = l->cx + k * c.x;
    *v = l->cy + k * c.y;
    return 1;
}

static inline int ar_lens_inside(const fpvos_ar_lens *l, double u, double v, double margin) {
    return u >= margin && v >= margin && u <= l->w - margin && v <= l->h - margin;
}

#ifdef __cplusplus
}
#endif

#endif /* FPVOS_AR_GEOM_H */
