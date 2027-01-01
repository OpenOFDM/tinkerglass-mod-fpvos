/*
 * fpvos_ar_test.c — Host unit tests for the C11 AR race gates port (geom, IMU/SEI, course, race, pose/EKF, flow, renderer).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later AND GPL-3.0-only
 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "fpvos_ar_course.h"
#include "fpvos_ar_flow.h"
#include "fpvos_ar_geom.h"
#include "fpvos_ar_imu.h"
#include "fpvos_ar_pose.h"
#include "fpvos_ar_render.h"
#include "fpvos_ar_session.h"

static void test_geom_and_lens(void) {
    /* Quat exp/log roundtrip */
    const double v[3] = { 0.15, -0.25, 0.40 };
    const fpvos_ar_quat q = ar_qexp(v);
    double out[3];
    ar_qlog(q, out);
    for (int i = 0; i < 3; i++) assert(fabs(out[i] - v[i]) < 1e-9);

    /* Fisheye lens project */
    const fpvos_ar_lens l = ar_lens_fisheye_hfov(1920, 1080, 128.0);
    double u = 0, vv = 0;
    assert(ar_lens_project(&l, ar_v3(0, 0, 10), &u, &vv));
    assert(fabs(u - 960.0) < 1e-6 && fabs(vv - 540.0) < 1e-6);

    /* Geo NED roundtrip */
    fpvos_ar_geo geo = { 0 };
    ar_geo_set_origin(&geo, 37.5, -122.2);
    const fpvos_ar_vec3 p = ar_geo_to_ned(&geo, 37.5009, -122.1991, 12.0);
    double lat = 0, lon = 0;
    ar_geo_to_latlon(&geo, p, &lat, &lon);
    assert(fabs(lat - 37.5009) < 1e-7 && fabs(lon - (-122.1991)) < 1e-7);
    assert(fabs(p.z - (-12.0)) < 1e-9);
    printf("  [ok] geom & lens\n");
}

static void test_race_and_course(void) {
    fpvos_ar_gate_ned gates[2] = {
        { ar_v3(0.0, 0.0, -5.0), 0.0, 6.0 },
        { ar_v3(50.0, 0.0, -5.0), 0.0, 6.0 },
    };
    fpvos_ar_race r;
    fpvos_ar_race_init(&r);
    fpvos_ar_race_set_gates(&r, gates, 2);

    fpvos_ar_race_event ev[FPVOS_AR_RACE_EV_MAX];
    int n = 0;
    /* Cross gate 0 at t=1.0 */
    n = fpvos_ar_race_step(&r, 0.5, ar_v3(-5.0, 0.0, -5.0), ev, FPVOS_AR_RACE_EV_MAX);
    assert(n == 0);
    n = fpvos_ar_race_step(&r, 1.5, ar_v3(5.0, 0.0, -5.0), ev, FPVOS_AR_RACE_EV_MAX);
    assert(n == 1 && ev[0].kind == FPVOS_AR_EV_LAP_START && fabs(ev[0].t - 1.0) < 1e-6);
    assert(r.next_gate == 1 && r.in_lap == 1);

    /* Cross gate 1 at t=6.0 */
    n = fpvos_ar_race_step(&r, 5.5, ar_v3(45.0, 0.0, -5.0), ev, FPVOS_AR_RACE_EV_MAX);
    assert(n == 0);
    n = fpvos_ar_race_step(&r, 6.5, ar_v3(55.0, 0.0, -5.0), ev, FPVOS_AR_RACE_EV_MAX);
    assert(n == 1 && ev[0].kind == FPVOS_AR_EV_PASS && ev[0].gate == 1);
    assert(r.next_gate == 0);

    /* Return outside gate 0 (y = 20 m > 4.5 m half-extent), then finish lap across gate 0 at t=11.0 (10.0 s lap) */
    assert(fpvos_ar_race_step(&r, 7.5, ar_v3(55.0, 20.0, -5.0), ev, FPVOS_AR_RACE_EV_MAX) == 0);
    assert(fpvos_ar_race_step(&r, 9.0, ar_v3(25.0, 20.0, -5.0), ev, FPVOS_AR_RACE_EV_MAX) == 0);
    assert(fpvos_ar_race_step(&r, 10.0, ar_v3(-5.0, 20.0, -5.0), ev, FPVOS_AR_RACE_EV_MAX) == 0);
    assert(fpvos_ar_race_step(&r, 10.5, ar_v3(-5.0, 0.0, -5.0), ev, FPVOS_AR_RACE_EV_MAX) == 0);
    n = fpvos_ar_race_step(&r, 11.5, ar_v3(5.0, 0.0, -5.0), ev, FPVOS_AR_RACE_EV_MAX);
    assert(n == 2 && ev[0].kind == FPVOS_AR_EV_LAP && fabs(ev[0].lap_s - 10.0) < 1e-6 && ev[0].best == 1);
    assert(r.laps == 1 && fabs(r.best_s - 10.0) < 1e-6);
    printf("  [ok] race & course\n");
}

static void test_pose_ekf_and_render(void) {
    fpvos_ar_session_cfg sc;
    fpvos_ar_session_cfg_default(&sc);
    fpvos_ar_session s;
    fpvos_ar_session_init(&s, &sc);

    /* Fly north at 10 m/s, height 8 m, heading 0 deg for 5 seconds */
    for (int i = 0; i <= 250; i++) {
        const double t = i * 0.02;
        fpvos_ar_session_gyro(&s, t, ar_qident());
        if (i % 2 == 0) fpvos_ar_session_fc_attitude(&s, t, 0.0, 0.0, 0.0);
        if (i % 5 == 0) {
            fpvos_ar_session_gps(&s, t, 37.5 + (10.0 * t) / (6371000.0 * FPVOS_AR_DEG), -122.2, 3, 16, 10.0, 0.0);
            fpvos_ar_session_height(&s, t, 8.0, 0.0);
        }
    }

    fpvos_ar_pose pose;
    fpvos_ar_race_text rt;
    fpvos_ar_session_step(&s, 5.0, &pose, &rt);
    assert(pose.att && pose.north && pose.pos);
    assert(fabs(pose.p.x - 50.0) < 3.0);
    assert(fabs(pose.p.z - (-8.0)) < 1.5);

    /* Drop a gate 20 m ahead and render it on 960x540 -> 1080p */
    char rep[80];
    assert(fpvos_ar_session_command(&s, 5.0, "drop 20", rep, sizeof rep));
    assert(s.n_gates == 1);

    fpvos_ar_renderer *ren = calloc(1, sizeof *ren);
    uint32_t *fb = calloc(FPVOS_INK_W * FPVOS_INK_H, sizeof(uint32_t));
    assert(ren && fb);
    fpvos_ar_render_init(ren);
    fpvos_ar_look look;
    fpvos_ar_look_from_theme(&look, 0);
    fpvos_ar_render_draw(ren, &s, &pose, &rt, 5.0, &look);
    assert(ren->dirty_tiles > 0 && ren->dirty_tiles < 2000); /* < 25% of 8160 tiles */

    fpvos_ink ink;
    fpvos_ink_reset(&ink);
    fpvos_ar_render_blit_1080p(ren, fb, NULL, &ink);
    size_t lit = 0;
    for (size_t i = 0; i < (size_t)FPVOS_INK_W * FPVOS_INK_H; i++)
        if (fb[i] >> 24) lit++;
    assert(lit > 500);
    printf("  [ok] pose/EKF & 960x540 dirty-tile render (dirty_tiles=%u/8160, lit_px=%zu)\n",
           ren->dirty_tiles, lit);
    free(fb);
    free(ren);
}

int main(void) {
    printf("fpvos_ar_test:\n");
    test_geom_and_lens();
    test_race_and_course();
    test_pose_ekf_and_render();
    printf("PASS\n");
    return 0;
}
