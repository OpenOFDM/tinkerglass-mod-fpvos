/*
 * fpvos_ar_fc_gyro_test.c — AR with a camera that has no gyro: the flight controller's in its place, a gap in it, the camera's place on the
 * quad from turns, and the whole of fpvos_ar.c with pictures drawn through a tilted camera and the answers in the video's SEI.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later AND GPL-3.0-only
 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include "fpvos_ar.h"
#include "fpvos_ar_fc_gyro.h"
#include "fpvos_ar_flow.h"

/* fpvos_ar.c's ways to the hardware */
int  fpvos_video_ar_plane_open(fpvos_video_out *v, int w, int h) { (void)v, (void)w, (void)h; return -1; }
int  fpvos_video_ar_plane_push(fpvos_video_out *v, const uint32_t *argb, int w, int h,
                               const uint64_t *dirty_tiles, int tiles_x, int tiles_y, int tile_sz) {
    (void)v, (void)argb, (void)w, (void)h, (void)dirty_tiles, (void)tiles_x, (void)tiles_y, (void)tile_sz;
    return -1;
}
void fpvos_video_ar_plane_close(fpvos_video_out *v) { (void)v; }

#define T0 100.0

static double apart_deg(fpvos_ar_quat a, fpvos_ar_quat b) {
    double r[3];
    ar_qlog(ar_qmul(ar_qconj(a), b), r);
    return sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]) / FPVOS_AR_DEG;
}

/* A flight: two seconds at rest, then turning about all three */
static fpvos_ar_quat attitude(double t) {
    const double s = t - T0 - 2.0;
    if (s <= 0.0) return ar_from_euler(0.0, 0.0, 0.0);
    return ar_from_euler(30.0 * sin(1.9 * s), 12.0 * sin(1.3 * s), 40.0 * sin(0.9 * s));
}

/* What the flight controller's gyro says at t, as sent: forward, left, up; with an offset of its own */
static void gyro_at(double t, int16_t g[3]) {
    const double h = 0.002, off[3] = { 1.5, -1.0, 0.7 };
    double r[3];
    ar_qlog(ar_qmul(ar_qconj(attitude(t - h)), attitude(t + h)), r);
    const double dps[3] = { r[0], -r[1], -r[2] };
    for (int i = 0; i < 3; i++) g[i] = (int16_t)lround((dps[i] / (2.0 * h) / FPVOS_AR_DEG + off[i]) * FPVOS_AR_FCG_PER_DPS);
}

static void test_gyro(void) {
    static fpvos_ar_fc_gyro g;
    const fpvos_ar_quat mount = ar_camera_mount3(31.0, 1.5, -2.0);
    fpvos_ar_fcg_init(&g, mount);
    fpvos_ar_quat q;
    assert(!fpvos_ar_fcg_camera_at(&g, T0, &q));
    for (int i = 0; i < 1200; i++) {
        const double t = T0 + i / 60.0;
        int16_t v[3];
        gyro_at(t, v);
        fpvos_ar_fcg_add(&g, t + FPVOS_AR_FCG_LATE_S, v);
        if (t < T0 + 4.0) continue;
        assert(fpvos_ar_fcg_turn(&g, t - 1.0, t, &q));
        assert(apart_deg(q, ar_qmul(ar_qconj(attitude(t - 1.0)), attitude(t))) < 0.5);
        /* the camera's turn is the same one about its own axes */
        fpvos_ar_quat a, b;
        assert(fpvos_ar_fcg_camera_at(&g, t - 0.155, &a) && fpvos_ar_fcg_camera_at(&g, t, &b));
        assert(apart_deg(ar_qmul(ar_qconj(a), b),
                         ar_qmul(ar_qconj(ar_qmul(attitude(t - 0.155), mount)), ar_qmul(attitude(t), mount))) < 0.3);
    }
    /* ahead of the newest for a moment, not for long; a repeat changes nothing; no turn over a gap */
    const double end = fpvos_ar_fcg_newest(&g);
    assert(fpvos_ar_fcg_camera_at(&g, end + 0.05, &q) && !fpvos_ar_fcg_camera_at(&g, end + 0.08, &q));
    const int n = g.n;
    const int16_t zero[3] = { 0, 0, 0 };
    fpvos_ar_fcg_add(&g, end, zero);
    assert(g.n == n && g.losses == 0u);
    fpvos_ar_fcg_add(&g, end + 0.5, zero);
    fpvos_ar_fcg_add(&g, end + 0.52, zero);
    assert(g.losses == 1u);
    assert(!fpvos_ar_fcg_turn(&g, end - 0.1, end + 0.51, &q) && !fpvos_ar_fcg_camera_at(&g, end + 0.2, &q));
    /* the air unit started over: its clock too */
    fpvos_ar_fcg_add(&g, 5.0, zero);
    assert(g.n == 1 && g.losses == 2u);
    printf("  [ok] the flight controller's gyro\n");
}

static double noise(void) { /* about -1..1 */
    static uint32_t x = 12345u;
    x = x * 1664525u + 1013904223u;
    return (double)(x >> 8) / 8388608.0 - 1.0;
}

static void test_mount_from_turns(void) {
    static fpvos_ar_mount_learn m;
    const fpvos_ar_quat mount = ar_camera_mount3(27.0, -3.0, 2.0);
    const double wide = 118.0, set = 128.0;
    fpvos_ar_mount_init(&m);
    int known = 0;
    for (int i = 0; i < 300; i++) {
        const double t = T0 + 2.0 + i * 0.15;
        const fpvos_ar_quat air = ar_qmul(ar_qconj(attitude(t - 0.15)), attitude(t));
        double r[3];
        ar_qlog(ar_qmul(ar_qmul(ar_qconj(mount), air), mount), r);
        /* seen through a lens taken as wider than it is, with noise, and every tenth one wrong */
        r[0] *= set / wide, r[1] *= set / wide;
        for (int k = 0; k < 3; k++) r[k] += noise() * (i % 10 == 9 ? 6.0 : 0.15) * FPVOS_AR_DEG;
        assert(!fpvos_ar_mount_seen(&m, t, air, ar_qexp(r), 20, set)); /* too few points agree */
        known |= fpvos_ar_mount_seen(&m, t, air, ar_qexp(r), 90, set);
        if (known && m.ok) assert(apart_deg(ar_camera_mount3(m.tilt_deg, m.yaw_deg, m.roll_deg), mount) < 1.5);
    }
    assert(known && m.ok && m.sd_deg < 0.5);
    assert(fabs(m.tilt_deg - 27.0) < 0.3 && fabs(m.yaw_deg + 3.0) < 0.3 && fabs(m.roll_deg - 2.0) < 0.3);
    assert(fabs(m.hfov_deg - wide) < 2.0);

    /* turns about one axis only say nothing of the mount about that one: never taken */
    fpvos_ar_mount_init(&m);
    for (int i = 0; i < 300; i++) {
        const fpvos_ar_quat air = ar_axis_angle(0.0, 0.0, 1.0, 5.0 * FPVOS_AR_DEG * (i % 2 ? 1.0 : -1.0));
        double r[3];
        ar_qlog(ar_qmul(ar_qmul(ar_qconj(mount), air), mount), r);
        for (int k = 0; k < 3; k++) r[k] += noise() * 0.15 * FPVOS_AR_DEG;
        assert(!fpvos_ar_mount_seen(&m, T0 + i * 0.15, air, ar_qexp(r), 90, set));
    }
    printf("  [ok] the camera's place on the quad from turns\n");
}

/* A gap in the gyro: the view is lined up again by the next attitude, and north is kept */
static void test_gap(void) {
    static fpvos_ar_session s;
    static fpvos_ar_fc_gyro g;
    fpvos_ar_session_cfg c;
    fpvos_ar_session_cfg_default(&c);
    fpvos_ar_session_init(&s, &c);
    fpvos_ar_session_set_mount(&s, T0, 31.0, 1.5, -2.0);
    fpvos_ar_session_set_stand_in(&s, T0, 1);
    const fpvos_ar_quat mount = ar_camera_mount3(31.0, 1.5, -2.0);
    fpvos_ar_fcg_init(&g, mount);
    uint32_t losses = 0u;
    int checked = 0, back = 0;
    for (int i = 0; i < 1200; i++) {
        const double t = T0 + i / 60.0;
        if (t > T0 + 10.0 && t < T0 + 10.6) continue; /* no video */
        int16_t v[3];
        gyro_at(t, v);
        fpvos_ar_fcg_add(&g, t + FPVOS_AR_FCG_LATE_S, v);
        if (g.losses != losses) losses = g.losses, fpvos_ar_session_gyro_gap(&s, t);
        fpvos_ar_quat q;
        assert(fpvos_ar_fcg_camera_at(&g, t, &q));
        fpvos_ar_session_gyro(&s, t, q);
        if (i % 6 == 0) {
            double m[9];
            ar_qmat(attitude(t - c.pose.fc_delay_s), m);
            fpvos_ar_session_fc_attitude(&s, t, atan2(m[7], m[8]) / FPVOS_AR_DEG, asin(-m[6]) / FPVOS_AR_DEG, atan2(m[3], m[0]) / FPVOS_AR_DEG);
        }
        fpvos_ar_pose p;
        fpvos_ar_race_text rt;
        fpvos_ar_session_step(&s, t, &p, &rt);
        if (t < T0 + 1.0 || (t >= T0 + 10.6 && t < T0 + 10.8)) continue;
        assert(p.att && p.north);
        assert(apart_deg(p.q, ar_qmul(attitude(t), mount)) < 4.0);
        checked++;
        back += t > T0 + 11.0;
    }
    assert(losses == 1u && checked > 1000 && back > 500);
    printf("  [ok] a gap in it\n");
}

/* ---- the whole of it ---- */

#define PW 480
#define PH 270

static double lattice(int x, int y, int z) {
    uint32_t h = (uint32_t)x * 73856093u ^ (uint32_t)y * 19349663u ^ (uint32_t)z * 83492791u;
    h = (h ^ (h >> 13)) * 1274126177u;
    return (double)((h ^ (h >> 16)) & 0xffffu) / 65535.0;
}

static double grain(fpvos_ar_vec3 p) {
    const double fx = floor(p.x), fy = floor(p.y), fz = floor(p.z), x = p.x - fx, y = p.y - fy, z = p.z - fz;
    double v = 0.0;
    for (int i = 0; i < 8; i++)
        v += lattice((int)fx + (i & 1), (int)fy + (i >> 1 & 1), (int)fz + (i >> 2)) *
             ((i & 1) ? x : 1.0 - x) * ((i >> 1 & 1) ? y : 1.0 - y) * ((i >> 2) ? z : 1.0 - z);
    return v;
}

/* What the camera sees at t, flying about inside a speckled ball of 30 m */
static void draw(uint8_t *px, double t, fpvos_ar_quat mount, double hfov) {
    const double s = t - T0, R = 30.0;
    const fpvos_ar_lens l = ar_lens_fisheye_hfov(PW, PH, hfov);
    const fpvos_ar_quat q = ar_qmul(attitude(t), mount);
    const fpvos_ar_vec3 at = ar_v3(9.0 * sin(0.8 * s), 7.0 * sin(1.1 * s), 3.0 * sin(0.7 * s));
    for (int y = 0; y < PH; y++)
        for (int x = 0; x < PW; x++) {
            const double dx = x - l.cx, dy = y - l.cy, r = hypot(dx, dy), th = r / l.f, k = r > 1e-9 ? sin(th) / r : 1.0 / l.f;
            const fpvos_ar_vec3 d = ar_rotate(q, ar_v3(dx * k, dy * k, cos(th)));
            const double b = ar_vdot(at, d), far = -b + sqrt(b * b + R * R - ar_vdot(at, at));
            const fpvos_ar_vec3 p = ar_vadd(at, ar_vmul(d, far));
            px[y * PW + x] = (uint8_t)(20.0 + 130.0 * grain(ar_vmul(p, 0.4)) + 80.0 * grain(ar_vmul(p, 0.9)));
        }
}

/* An access unit whose SEI carries one MSP_RAW_IMU answer */
static size_t unit(uint8_t *out, double t) {
    uint8_t p[16 + 13 + 7 + 18];
    size_t n = 0;
    memset(p, 0, sizeof p);
    memcpy(p, "kestrel-air-MSP1", 16);
    p[16] = 1u;
    const uint64_t pts = (uint64_t)llround(t * 1e6);
    for (int i = 0; i < 8; i++) p[20 + i] = (uint8_t)(pts >> (8 * i));
    p[28] = 1u;
    const int32_t dt = (int32_t)(FPVOS_AR_FCG_LATE_S * 1e6);
    for (int i = 0; i < 4; i++) p[29 + i] = (uint8_t)((uint32_t)dt >> (8 * i));
    p[33] = 102u;
    p[35] = 18u;
    int16_t g[3];
    gyro_at(t, g);
    p[36 + 5] = 0x08; /* 2048: 1 g up */
    for (int i = 0; i < 3; i++) p[42 + 2 * i] = (uint8_t)((uint16_t)g[i] & 0xffu), p[43 + 2 * i] = (uint8_t)((uint16_t)g[i] >> 8);
    static const uint8_t slice[] = { 0, 0, 1, 2, 1, 0x55, 0x55, 0, 0, 1, 39 << 1, 1, 5, sizeof p };
    memcpy(out, slice, sizeof slice);
    n = sizeof slice;
    for (size_t i = 0, zeros = 0; i < sizeof p; i++) { /* no start code within */
        if (zeros >= 2u && p[i] <= 3u) out[n++] = 3u, zeros = 0u;
        out[n++] = p[i];
        zeros = p[i] ? 0u : zeros + 1u;
    }
    out[n++] = 0x80u;
    return n;
}

static int read_mount(const char *dir, double m[4]) {
    char path[200], line[160];
    snprintf(path, sizeof path, "%s/ar_state.conf", dir);
    FILE *f = fopen(path, "r");
    int ok = 0;
    while (f && fgets(line, sizeof line, f)) ok |= sscanf(line, "cam_mount=%lf %lf %lf %lf", &m[0], &m[1], &m[2], &m[3]) == 4;
    if (f) fclose(f);
    return ok;
}

static void test_whole(const char *dir) {
    const fpvos_ar_quat mount = ar_camera_mount3(31.0, 1.5, -2.0);
    static uint8_t px[PW * PH], au[256];
    uint32_t *fb = calloc((size_t)FPVOS_INK_W * FPVOS_INK_H, sizeof *fb);
    fpvos_ar *ar = fpvos_ar_create(dir);
    assert(fb && ar);
    fpvos_ar_set_fov(ar, 128);
    fpvos_ar_set_record(ar, 0);
    fpvos_ar_set_enabled(ar, 1);
    double m[4] = { 0 }, took = 0.0;
    int found = 0;
    for (int i = 0; i < 60 * 60 && !found; i++) {
        const double t = T0 + i / 60.0;
        const uint64_t cap = (uint64_t)llround(t * 1e6), wall = cap + 30000u;
        fpvos_ar_on_au(ar, au, unit(au, t), 0, wall);
        fpvos_ar_on_picture(ar, cap, wall);
        fpvos_ink ink;
        fpvos_ink_reset(&ink);
        (void)fpvos_ar_render_tick(ar, fb, NULL, &ink, wall);
        if (i % 9 == 0) {
            draw(px, t, mount, 124.0);
            fpvos_ar_on_luma(px, PW, PH, PW, cap, ar);
            found = read_mount(dir, m);
            took = t - T0;
        }
        usleep(5000); /* the worker is a thread of its own */
    }
    fpvos_ar_destroy(ar);
    free(fb);
    assert(found);
    printf("  after %.0f s: tilt %.2f yaw %.2f roll %.2f +-%.2f (31, 1.5, -2)\n", took, m[0], m[1], m[2], m[3]);
    assert(apart_deg(ar_camera_mount3(m[0], m[1], m[2]), mount) < 1.5);

    /* kept for the next flight */
    ar = fpvos_ar_create(dir);
    assert(ar);
    fpvos_ar_select_course(ar, "none-such");
    fpvos_ar_menu_course(ar, 0); /* writes the state again */
    fpvos_ar_destroy(ar);
    double again[4];
    assert(read_mount(dir, again) && again[0] == m[0] && again[1] == m[1] && again[2] == m[2]);
    printf("  [ok] learned from pictures and the video's SEI, and kept\n");
}

int main(void) {
    printf("fpvos_ar_fc_gyro_test:\n");
    test_gyro();
    test_mount_from_turns();
    test_gap();
    char dir[] = "/tmp/fpvos_ar_fcg_XXXXXX";
    assert(mkdtemp(dir));
    test_whole(dir);
    char path[200];
    snprintf(path, sizeof path, "%s/ar_state.conf", dir);
    (void)remove(path);
    snprintf(path, sizeof path, "%s/ar_courses", dir);
    (void)rmdir(path);
    (void)rmdir(dir);
    printf("PASS\n");
    return 0;
}