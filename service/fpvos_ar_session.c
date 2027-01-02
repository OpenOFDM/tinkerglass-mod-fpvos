/*
 * fpvos_ar_session.c — AR racing session orchestrator, PictureClock, HudLead, and .kar I/O (fpvos_ar_session.h).
 *
 * Parts of this file are ported from kestrel-gnd, the receiver of fpvOS (https://github.com/gehee/kestrel-gnd):
 * ar/session.cpp.
 * Copyright (C) 2026 gehee and the kestrel-gnd contributors.
 * Those parts are free software under the GNU General Public License, version 3, as published by the Free
 * Software Foundation, and come WITHOUT ANY WARRANTY; see LICENSES/GPL-3.0-only.txt. Changed for this mod
 * since 2027-01-01.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later AND GPL-3.0-only
 */
#include "fpvos_ar_session.h"

#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define AR_MIN_SATS 6
#define AR_FLASH_S  3.0
#define AR_NOTICE_S 2.0
#define PCLOCK_STALE_S   0.5
#define PCLOCK_RESTART_S 2.0
#define LEAD_MAX_S       0.05

static int cmp_d(const void *a, const void *b) {
    const double da = *(const double *)a, db = *(const double *)b;
    return (da > db) - (da < db);
}

/* ---- PictureClock ---- */

void fpvos_ar_pclock_init(fpvos_ar_pclock *pc) {
    memset(pc, 0, sizeof *pc);
    pc->stale_since = -1.0;
}

int fpvos_ar_pclock_take(fpvos_ar_pclock *pc, double t, double wall, double *use) {
    if (pc->have && t < pc->newest - PCLOCK_STALE_S) {
        if (pc->stale_since < 0.0) pc->stale_since = wall;
        if (wall - pc->stale_since < PCLOCK_RESTART_S) { *use = pc->newest; return 0; }
        pc->newest = t;
    } else {
        pc->newest = (pc->have && pc->newest > t) ? pc->newest : t;
        pc->have = 1;
    }
    pc->stale_since = -1.0;
    *use = t;
    return 1;
}

/* ---- HudLead ---- */

void fpvos_ar_lead_init(fpvos_ar_hud_lead *hl) {
    memset(hl, 0, sizeof *hl);
    hl->last_t = -1.0;
}

void fpvos_ar_lead_drawn(fpvos_ar_hud_lead *hl, uint64_t gen, double t) {
    hl->gen[gen % 16u] = gen;
    hl->t[gen % 16u] = t;
}

void fpvos_ar_lead_lit(fpvos_ar_hud_lead *hl, uint64_t gen, double t) {
    if (gen == hl->last_gen && t == hl->last_t) return;
    hl->last_gen = gen;
    hl->last_t = t;
    if (!gen || hl->gen[gen % 16u] != gen) return;
    const double d = t - hl->t[gen % 16u];
    if (d < 0.0 || d > LEAD_MAX_S) return;
    hl->got[hl->at] = d;
    hl->at = (hl->at + 1) % FPVOS_AR_LEAD_KEEP;
    if (hl->n < FPVOS_AR_LEAD_KEEP) hl->n++;
    if (hl->n < 8) return;
    double s[FPVOS_AR_LEAD_KEEP];
    memcpy(s, hl->got, (size_t)hl->n * sizeof(double));
    qsort(s, (size_t)hl->n, sizeof(double), cmp_d);
    hl->lead = s[hl->n / 2];
}

/* ---- Session ---- */

void fpvos_ar_session_cfg_default(fpvos_ar_session_cfg *c) {
    memset(c, 0, sizeof *c);
    fpvos_ar_pose_cfg_default(&c->pose);
    c->lens = ar_lens_fisheye_hfov(1920, 1080, 128.0);
    c->gate_size_m = 6.0;
    c->drop_dist_m = 15.0;
}

static void session_set_gates(fpvos_ar_session *s, const fpvos_ar_gate_ned *g, int n, double t) {
    if (n < 0) n = 0;
    if (n > FPVOS_AR_MAX_GATES) n = FPVOS_AR_MAX_GATES;
    if (n > 0 && g) memcpy(s->gates, g, (size_t)n * sizeof *g);
    s->n_gates = n;
    fpvos_ar_race_set_gates(&s->race, s->gates, n);
    for (int i = 0; i < FPVOS_AR_MAX_GATES; i++) {
        s->pass_t[i] = -1e9;
        s->pass_p[i] = ar_v3(0.0, 0.0, 0.0);
    }
    if (s->rec && !s->playing) {
        fprintf(s->rec, "KC %.4f\n", t);
        for (int i = 0; i < n; i++) {
            fprintf(s->rec, "K %.2f %.2f %.2f %.1f %.1f\n",
                    s->gates[i].c.x, s->gates[i].c.y, -s->gates[i].c.z, s->gates[i].heading, s->gates[i].size);
        }
    }
}

void fpvos_ar_session_init(fpvos_ar_session *s, const fpvos_ar_session_cfg *c) {
    memset(s, 0, sizeof *s);
    s->cfg = *c;
    fpvos_ar_pose_init(&s->pf, &c->pose);
    fpvos_ar_race_init(&s->race);
    s->line_on = 1;
    s->day_mode = 1;
    s->armed = -1;
    s->compass_flag = -1;
    s->last_t = -1.0;
    s->landed_t = -1.0;
    s->flash_until = -1.0;
    s->notice_until = -1.0;
    for (int i = 0; i < FPVOS_AR_MAX_GATES; i++) s->pass_t[i] = -1e9;
}

void fpvos_ar_session_record(fpvos_ar_session *s, FILE *f) {
    s->rec = f;
    if (!f) return;
    fprintf(f, "# kar 1\n");
    fprintf(f, "LM 0 %.2f %.2f %.2f\n", s->cfg.pose.tilt_deg, s->cfg.pose.yaw_deg, s->cfg.pose.roll_deg);
    if (s->pf.stand_in) fprintf(f, "T 0 1\n");
    if (s->n_gates > 0) session_set_gates(s, s->gates, s->n_gates, 0.0);
}

void fpvos_ar_session_set_tilt(fpvos_ar_session *s, double deg) {
    if (fabs(deg - s->cfg.pose.tilt_deg) < 0.5) return;
    s->cfg.pose.tilt_deg = deg;
    fpvos_ar_pose_configure(&s->pf, &s->cfg.pose);
}

void fpvos_ar_session_set_mount(fpvos_ar_session *s, double t, double tilt_deg, double yaw_deg, double roll_deg) {
    fpvos_ar_pose_cfg *c = &s->cfg.pose;
    if (c->tilt_deg == tilt_deg && c->yaw_deg == yaw_deg && c->roll_deg == roll_deg) return;
    c->tilt_deg = tilt_deg;
    c->yaw_deg = yaw_deg;
    c->roll_deg = roll_deg;
    fpvos_ar_pose_configure(&s->pf, c);
    if (s->rec && !s->playing) fprintf(s->rec, "LM %.4f %.2f %.2f %.2f\n", t, tilt_deg, yaw_deg, roll_deg);
}

static void session_put_away(fpvos_ar_session *s, double t) {
    s->n_pending = 0;
    s->course_best = 0.0;
    s->course_id[0] = 0;
    s->course_name[0] = 0;
    session_set_gates(s, NULL, 0, t);
}

static int session_select(fpvos_ar_session *s, const char *id, double t, char *reply, size_t rcap) {
    fpvos_ar_gate g[FPVOS_AR_MAX_GATES];
    fpvos_ar_course_info info;
    const int ng = fpvos_ar_lib_load(s->cfg.library_dir, id, g, FPVOS_AR_MAX_GATES);
    if (ng <= 0 || !fpvos_ar_lib_find(s->cfg.library_dir, id, &info)) {
        if (reply && rcap) snprintf(reply, rcap, "no course %s", id);
        return 0;
    }
    session_put_away(s, t);
    snprintf(s->course_id, sizeof s->course_id, "%s", id);
    snprintf(s->course_name, sizeof s->course_name, "%s", info.name);
    s->course_best = info.best_s;
    if (s->geo.set) {
        fpvos_ar_gate_ned gn[FPVOS_AR_MAX_GATES];
        for (int i = 0; i < ng; i++) gn[i] = fpvos_ar_gate_to_ned(&s->geo, &g[i]);
        session_set_gates(s, gn, ng, t);
    } else {
        memcpy(s->pending, g, (size_t)ng * sizeof *g);
        s->n_pending = ng;
    }
    if (reply && rcap) snprintf(reply, rcap, "%s: %d %s", info.name, info.gates, info.gates == 1 ? "gate" : "gates");
    return 1;
}

static void session_clock(fpvos_ar_session *s, double t) {
    if (s->last_t >= 0.0 && t < s->last_t - 1.0) {
        fpvos_ar_pose_reset(&s->pf);
        fpvos_ar_race_restart(&s->race);
        for (int i = 0; i < FPVOS_AR_MAX_GATES; i++) {
            s->pass_t[i] = -1e9;
            s->pass_p[i] = ar_v3(0.0, 0.0, 0.0);
        }
        s->flash_until = s->notice_until = -1.0;
        s->landed_t = -1.0;
        s->summary_until = 0.0;
        s->last_t = t;
        return;
    }
    if (t > s->last_t) s->last_t = t;
}

void fpvos_ar_session_gyro(fpvos_ar_session *s, double t, fpvos_ar_quat q) {
    session_clock(s, t);
    fpvos_ar_pose_gyro(&s->pf, t, q);
    if (s->rec && !s->playing) fprintf(s->rec, "G %.4f %.6f %.6f %.6f %.6f\n", t, q.w, q.x, q.y, q.z);
}

void fpvos_ar_session_gyro_reset(fpvos_ar_session *s, double t) {
    session_clock(s, t);
    fpvos_ar_pose_gyro_reset(&s->pf);
    if (s->rec && !s->playing) fprintf(s->rec, "Z %.4f\n", t);
}

void fpvos_ar_session_gyro_gap(fpvos_ar_session *s, double t) {
    session_clock(s, t);
    fpvos_ar_pose_gyro_gap(&s->pf, t);
    if (s->rec && !s->playing) fprintf(s->rec, "J %.4f\n", t);
}

void fpvos_ar_session_set_stand_in(fpvos_ar_session *s, double t, int on) {
    on = on ? 1 : 0;
    if (on == s->pf.stand_in) return;
    session_clock(s, t);
    fpvos_ar_pose_gyro_reset(&s->pf);
    fpvos_ar_pose_set_stand_in(&s->pf, on);
    if (s->rec && !s->playing) fprintf(s->rec, "T %.4f %d\n", t, on);
}

void fpvos_ar_session_accel(fpvos_ar_session *s, double t, fpvos_ar_vec3 u, double samples, double sum_g2) {
    session_clock(s, t);
    fpvos_ar_pose_accel(&s->pf, t, u);
    if (s->rec && !s->playing) fprintf(s->rec, "U %.4f %.4f %.4f %.4f %.0f %.4f\n", t, u.x, u.y, u.z, samples, sum_g2);
}

void fpvos_ar_session_travel(fpvos_ar_session *s, double t1, double t2, fpvos_ar_vec3 dir, int used, double parallax90_deg) {
    session_clock(s, t2);
    fpvos_ar_pose_travel(&s->pf, t1, t2, dir, used, parallax90_deg);
    if (s->rec && !s->playing) fprintf(s->rec, "D %.4f %.4f %.5f %.5f %.5f %d %.3f\n", t1, t2, dir.x, dir.y, dir.z, used, parallax90_deg);
}

void fpvos_ar_session_fc_attitude(fpvos_ar_session *s, double t, double roll, double pitch, double heading) {
    session_clock(s, t);
    fpvos_ar_pose_fc_attitude(&s->pf, t, roll, pitch, heading);
    if (s->rec && !s->playing) fprintf(s->rec, "A %.4f %.1f %.1f %.1f\n", t, roll, pitch, heading);
}

void fpvos_ar_session_gps_ned(fpvos_ar_session *s, double t, fpvos_ar_vec3 ne, int fix, int sats, double speed, double course) {
    session_clock(s, t);
    s->gps_fix = fix;
    s->gps_sats = sats;
    if (s->rec && !s->playing) fprintf(s->rec, "P %.4f %.2f %.2f %d %d %.2f %.1f\n", t, ne.x, ne.y, fix, sats, speed, course);
    if (fix < 2) return;
    fpvos_ar_pose_fix(&s->pf, t, ne, speed, course);
}

void fpvos_ar_session_gps(fpvos_ar_session *s, double t, double lat, double lon, int fix, int sats, double speed, double course) {
    session_clock(s, t);
    if (!s->geo.set) {
        if (fix < 2 || sats < AR_MIN_SATS) return;
        ar_geo_set_origin(&s->geo, lat, lon);
        if (s->n_pending > 0) {
            fpvos_ar_gate_ned gn[FPVOS_AR_MAX_GATES];
            for (int i = 0; i < s->n_pending; i++) gn[i] = fpvos_ar_gate_to_ned(&s->geo, &s->pending[i]);
            const int np = s->n_pending;
            s->n_pending = 0;
            session_set_gates(s, gn, np, t);
        }
    }
    fpvos_ar_session_gps_ned(s, t, ar_geo_to_ned(&s->geo, lat, lon, 0.0), fix, sats, speed, course);
}

void fpvos_ar_session_gps_alt(fpvos_ar_session *s, double t, double alt_m) {
    session_clock(s, t);
    if (!s->geo.set) return;
    if (!s->alt0_ok) { s->alt0 = alt_m; s->alt0_ok = 1; }
    if (s->rec && !s->playing) fprintf(s->rec, "Q %.4f %.1f\n", t, alt_m - s->alt0);
}

void fpvos_ar_session_height(fpvos_ar_session *s, double t, double alt_m, double vario) {
    session_clock(s, t);
    fpvos_ar_pose_height(&s->pf, t, alt_m, vario);
    if (s->rec && !s->playing) fprintf(s->rec, "H %.4f %.2f %.2f\n", t, alt_m, vario);
}

void fpvos_ar_session_fc_imu(fpvos_ar_session *s, double t, const int16_t acc[3], const int16_t gyro[3]) {
    if (s->rec && !s->playing)
        fprintf(s->rec, "B %.4f %d %d %d %d %d %d\n", t, acc[0], acc[1], acc[2], gyro[0], gyro[1], gyro[2]);
}

void fpvos_ar_session_imu_raw(fpvos_ar_session *s, double t, const float w[3], const float a[3]) {
    if (s->rec && !s->playing)
        fprintf(s->rec, "I %.4f %.4f %.4f %.4f %.4f %.4f %.4f\n", t, w[0], w[1], w[2], a[0], a[1], a[2]);
}

void fpvos_ar_session_fc_answer(fpvos_ar_session *s, double t, int cmd, const uint8_t *p, int n) {
    if (cmd == 102 && n >= 6) {
        int16_t a[3];
        for (int i = 0; i < 3; i++) a[i] = (int16_t)(p[2 * i] | ((uint16_t)p[2 * i + 1] << 8));
        fpvos_ar_pose_fc_accel(&s->pf, t, ar_v3(a[0] / 2048.0, a[1] / 2048.0, a[2] / 2048.0));
    }
    if (!s->rec || s->playing) return;
    char hex[129];
    int k = 0;
    for (int i = 0; i < n && i < 64; i++) k += snprintf(hex + k, sizeof hex - (size_t)k, "%02x", p[i]);
    hex[k] = 0;
    fprintf(s->rec, "S %.4f %d %s\n", t, cmd, n ? hex : "-");
}

void fpvos_ar_session_set_armed(fpvos_ar_session *s, double t, int armed) {
    session_clock(s, t);
    const int a = armed ? 1 : 0;
    if (a == s->armed) return;
    const int was = s->armed == 1;
    s->armed = a;
    fpvos_ar_pose_set_armed(&s->pf, a);
    if (a) {
        s->n_flight_laps = 0;
        s->n_flight_gates = 0;
        s->flight_best_before = s->race.best_s > 0.0 ? s->race.best_s : 0.0;
        if (s->course_best > 0.0 && (s->flight_best_before <= 0.0 || s->course_best < s->flight_best_before))
            s->flight_best_before = s->course_best;
        s->landed_t = -1.0;
        s->summary_until = 0.0;
    } else if (was) {
        fpvos_ar_race_restart(&s->race);
        if (s->n_flight_laps > 0 || s->n_flight_gates > 0) {
            fpvos_ar_summary *m = &s->summary;
            memset(m, 0, sizeof *m);
            snprintf(m->course, sizeof m->course, "%s", s->course_name);
            m->n_laps = s->n_flight_laps;
            m->before = s->flight_best_before;
            if (s->n_flight_laps > 0) {
                m->best = s->flight_laps[0];
                for (int i = 0; i < s->n_flight_laps; i++) {
                    m->laps[i] = s->flight_laps[i];
                    if (s->flight_laps[i] < m->best) m->best = s->flight_laps[i];
                    m->total += s->flight_laps[i];
                }
                m->avg = m->total / s->n_flight_laps;
                m->last = s->flight_laps[s->n_flight_laps - 1];
                m->new_best = (s->flight_best_before <= 0.0 || m->best < s->flight_best_before) ? 1 : 0;
            }
            s->landed_t = t;
            s->summary_until = t + FPVOS_AR_SUMMARY_S;
        }
    }
    if (s->rec && !s->playing) fprintf(s->rec, "R %.4f %d\n", t, s->armed);
}

void fpvos_ar_session_set_compass(fpvos_ar_session *s, double t, int compass) {
    session_clock(s, t);
    const int c = compass ? 1 : 0;
    if (c == s->compass_flag) return;
    s->compass_flag = c;
    fpvos_ar_pose_set_compass(&s->pf, c);
    if (s->rec && !s->playing) fprintf(s->rec, "M %.4f %d\n", t, s->compass_flag);
}

static int session_run(fpvos_ar_session *s, double t, const char *cmd, char *reply, size_t rcap) {
    char word[16] = { 0 }, arg[64] = { 0 };
    const int n = sscanf(cmd, "%15s %63s", word, arg);
    if (n < 1) { if (reply && rcap) snprintf(reply, rcap, "?"); return 0; }
    const int on = strstr(cmd, "off") == NULL;

    if (strcmp(word, "select") == 0) {
        if (s->playing) { s->recording = 0; snprintf(s->course_id, sizeof s->course_id, "%s", arg); if (reply && rcap) snprintf(reply, rcap, "played"); return 1; }
        if (s->recording) { if (reply && rcap) snprintf(reply, rcap, "recording: finish or cancel first"); return 0; }
        return session_select(s, arg, t, reply, rcap);
    }
    if (strcmp(word, "none") == 0) {
        s->recording = 0;
        if (!s->playing) session_put_away(s, t);
        if (reply && rcap) snprintf(reply, rcap, "no course");
        return 1;
    }
    if (strcmp(word, "delete") == 0) {
        if (s->playing) { if (reply && rcap) snprintf(reply, rcap, "played"); return 1; }
        fpvos_ar_course_info info;
        if (!fpvos_ar_lib_find(s->cfg.library_dir, arg, &info) || fpvos_ar_lib_remove(s->cfg.library_dir, arg) != 0) {
            if (reply && rcap) snprintf(reply, rcap, "no course %s", arg);
            return 0;
        }
        if (strcmp(s->course_id, arg) == 0) session_put_away(s, t);
        if (reply && rcap) snprintf(reply, rcap, "%s deleted", info.name);
        return 1;
    }
    if (strcmp(word, "record") == 0) {
        if (s->recording) { if (reply && rcap) snprintf(reply, rcap, "recording"); return 1; }
        snprintf(s->before_id, sizeof s->before_id, "%s", s->course_id);
        s->recording = 1;
        if (!s->playing) session_put_away(s, t);
        if (reply && rcap) snprintf(reply, rcap, "recording: drop the gates");
        return 1;
    }
    if (strcmp(word, "drop") == 0) {
        const int start = !s->recording;
        if (s->playing) {
            if (start) session_run(s, t, "record", reply, rcap);
            if (reply && rcap) snprintf(reply, rcap, "played");
            return 1;
        }
        const fpvos_ar_pose p = fpvos_ar_pose_at(&s->pf, t);
        fpvos_ar_gate_ned g;
        const char *why = "";
        const double dist = arg[0] ? atof(arg) : 0.0;
        if (!fpvos_ar_drop_gate(&p, dist, s->cfg.gate_size_m, start ? 0 : s->n_gates, &g, &why)) {
            if (reply && rcap) snprintf(reply, rcap, "not dropped: %s", why);
            return 0;
        }
        if (start) session_run(s, t, "record", reply, rcap);
        fpvos_ar_gate_ned all[FPVOS_AR_MAX_GATES];
        memcpy(all, s->gates, (size_t)s->n_gates * sizeof *all);
        all[s->n_gates] = g;
        session_set_gates(s, all, s->n_gates + 1, t);
        if (reply && rcap) snprintf(reply, rcap, "gate %d", s->n_gates);
        return 1;
    }
    if (strcmp(word, "undo") == 0) {
        if (!s->recording) { if (reply && rcap) snprintf(reply, rcap, "not recording"); return 0; }
        if (s->n_gates <= 0) { if (reply && rcap) snprintf(reply, rcap, "no gate to remove"); return 0; }
        if (s->playing) { if (reply && rcap) snprintf(reply, rcap, "played"); return 1; }
        const int removed = s->n_gates;
        session_set_gates(s, s->gates, s->n_gates - 1, t);
        if (reply && rcap) snprintf(reply, rcap, "gate %d removed", removed);
        return 1;
    }
    if (strcmp(word, "finish") == 0) {
        if (!s->recording) { if (reply && rcap) snprintf(reply, rcap, "not recording"); return 0; }
        s->recording = 0;
        if (s->playing) { if (reply && rcap) snprintf(reply, rcap, "played"); return 1; }
        if (s->n_gates <= 0) {
            if (reply && rcap) snprintf(reply, rcap, "nothing recorded");
            if (s->before_id[0]) { char tmp[64]; session_select(s, s->before_id, t, tmp, sizeof tmp); }
            return 0;
        }
        fpvos_ar_gate_ned all[FPVOS_AR_MAX_GATES];
        memcpy(all, s->gates, (size_t)s->n_gates * sizeof *all);
        fpvos_ar_smooth_headings(all, s->n_gates);
        session_set_gates(s, all, s->n_gates, t);
        fpvos_ar_gate g[FPVOS_AR_MAX_GATES];
        for (int i = 0; i < s->n_gates; i++) g[i] = fpvos_ar_ned_to_gate(&s->geo, &s->gates[i]);
        char id[48] = { 0 };
        const int saved = fpvos_ar_lib_add(s->cfg.library_dir, g, s->n_gates, (int64_t)time(NULL), id, sizeof id) == 0;
        fpvos_ar_course_info info;
        snprintf(s->course_id, sizeof s->course_id, "%s", saved ? id : "");
        if (saved && fpvos_ar_lib_find(s->cfg.library_dir, id, &info))
            snprintf(s->course_name, sizeof s->course_name, "%s", info.name);
        else
            snprintf(s->course_name, sizeof s->course_name, "NEW COURSE");
        if (reply && rcap)
            snprintf(reply, rcap, "%s: %d %s%s", s->course_name, s->n_gates, s->n_gates == 1 ? "gate" : "gates",
                     (!saved && s->cfg.library_dir[0]) ? " (not saved)" : "");
        return 1;
    }
    if (strcmp(word, "cancel") == 0) {
        if (!s->recording) { if (reply && rcap) snprintf(reply, rcap, "not recording"); return 0; }
        s->recording = 0;
        if (s->playing) { if (reply && rcap) snprintf(reply, rcap, "played"); return 1; }
        session_put_away(s, t);
        if (s->before_id[0]) { char tmp[64]; session_select(s, s->before_id, t, tmp, sizeof tmp); }
        if (reply && rcap) snprintf(reply, rcap, "recording cancelled");
        return 1;
    }
    if (strcmp(word, "race") == 0) {
        fpvos_ar_race_restart(&s->race);
        if (reply && rcap) snprintf(reply, rcap, "to gate 1");
        return 1;
    }
    if (strcmp(word, "ghost") == 0) {
        s->ghost_on = on;
        if (reply && rcap) snprintf(reply, rcap, "%s", on ? "ghost on" : "ghost off");
        return 1;
    }
    if (reply && rcap) snprintf(reply, rcap, "unknown: %s", word);
    return 0;
}

int fpvos_ar_session_command(fpvos_ar_session *s, double t, const char *cmd, char *reply, size_t reply_cap) {
    session_clock(s, t);
    if (s->rec && !s->playing) fprintf(s->rec, "C %.4f %s\n", t, cmd);
    char local[80] = { 0 };
    const int ok = session_run(s, t, cmd, local, sizeof local);
    if (reply && reply_cap) snprintf(reply, reply_cap, "%s", local);
    snprintf(s->notice, sizeof s->notice, "%s", local);
    s->notice_until = t + AR_NOTICE_S;
    return ok;
}

void fpvos_ar_session_step(fpvos_ar_session *s, double t, fpvos_ar_pose *pose_out, fpvos_ar_race_text *text_out) {
    session_clock(s, t);
    if (s->rec && !s->playing) fprintf(s->rec, "F %.4f\n", t);
    const fpvos_ar_pose p = fpvos_ar_pose_at(&s->pf, t);
    if (pose_out) *pose_out = p;

    s->n_events = 0;
    if (p.pos && !s->recording) {
        s->n_events = fpvos_ar_race_step(&s->race, t, p.p, s->events, FPVOS_AR_RACE_EV_MAX);
    }
    for (int i = 0; i < s->n_events; i++) {
        const fpvos_ar_race_event *e = &s->events[i];
        if (e->gate >= 0 && e->gate < s->n_gates) {
            s->pass_t[e->gate] = e->t;
            s->pass_p[e->gate] = p.p;
            if (e->kind == FPVOS_AR_EV_LAP_START || e->kind == FPVOS_AR_EV_PASS || e->kind == FPVOS_AR_EV_LAP)
                s->n_flight_gates++;
        }
        if (e->kind != FPVOS_AR_EV_LAP) continue;
        if (s->n_flight_laps < FPVOS_AR_FLIGHT_LAPS) s->flight_laps[s->n_flight_laps++] = e->lap_s;
        s->flash_until = t + AR_FLASH_S;
        s->flash_lap = e->lap_s;
        s->flash_best = e->best && (s->course_best <= 0.0 || e->lap_s < s->course_best);
        if (s->course_id[0] && (s->course_best <= 0.0 || e->lap_s < s->course_best)) {
            s->course_best = e->lap_s;
            if (!s->playing) fpvos_ar_lib_set_best(s->cfg.library_dir, s->course_id, s->course_best);
        }
    }

    if (!text_out) return;
    memset(text_out, 0, sizeof *text_out);
    text_out->show = s->n_gates > 0 || s->recording;
    text_out->recording = s->recording;
    text_out->no_heading = p.att && !p.north;
    text_out->gps_fix = s->gps_fix;
    text_out->gps_sats = s->gps_sats;
    text_out->gates = s->n_gates;
    text_out->next_gate = s->race.next_gate;
    text_out->in_lap = s->race.in_lap;
    text_out->lap_num = s->race.in_lap ? s->race.laps + 1 : 0;
    text_out->lap_s = s->race.in_lap ? (t - s->race.lap_t0) : 0.0;
    text_out->best_s = s->race.best_s;
    if (s->course_best > 0.0 && (text_out->best_s <= 0.0 || s->course_best < text_out->best_s))
        text_out->best_s = s->course_best;
    text_out->have_delta = s->race.have_delta;
    text_out->delta_s = s->race.delta_s;
    snprintf(text_out->course, sizeof text_out->course, "%s", s->course_name);
    if (s->summary_until > 0.0 && t < s->summary_until && s->armed != 1 &&
        (s->landed_t < 0.0 || t >= s->landed_t)) {
        const fpvos_ar_summary *m = &s->summary;
        text_out->summary = *m;
        text_out->summary.show = 1;
        text_out->summary.since = s->landed_t >= 0.0 ? (t - s->landed_t) : 0.0;
        text_out->summary_show = 1;
        text_out->summary_laps = m->n_laps;
        text_out->summary_best_s = m->best;
        text_out->summary_last_s = m->last;
        double all_best = text_out->best_s;
        if (m->best > 0.0 && (all_best <= 0.0 || m->best < all_best)) all_best = m->best;
        if (m->before > 0.0 && (all_best <= 0.0 || m->before < all_best)) all_best = m->before;
        text_out->summary_all_best_s = all_best;
        text_out->summary_new_best = m->new_best;
        snprintf(text_out->summary_course, sizeof text_out->summary_course, "%s", m->course);
        text_out->summary_rem_s = s->summary_until - t;
        const int n_keep = m->n_laps < 3 ? m->n_laps : 3;
        const int start = m->n_laps - n_keep;
        text_out->summary_n_laps_s = n_keep;
        for (int k = 0; k < n_keep; k++) {
            text_out->summary_laps_s[k] = m->laps[start + k];
        }
    }
    if (t < s->flash_until) {
        char tb[24];
        fpvos_ar_format_time(s->flash_lap, tb, sizeof tb);
        snprintf(text_out->flash, sizeof text_out->flash, "%s%s", s->flash_best ? "BEST LAP " : "LAP ", tb);
        text_out->flash_best = s->flash_best;
    } else if (t < s->notice_until) {
        snprintf(text_out->flash, sizeof text_out->flash, "%s", s->notice);
    }
}

static int hex_val(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

int fpvos_ar_session_play(fpvos_ar_session *s, const char *line, double *frame_t) {
    s->playing = 1;
    double t = 0, a = 0, b = 0, c = 0, d = 0, e = 0;
    int i = 0, j = 0, ret = 1;
    if (line[0] == 'G' && sscanf(line + 1, "%lf %lf %lf %lf %lf", &t, &a, &b, &c, &d) == 5) {
        fpvos_ar_session_gyro(s, t, (fpvos_ar_quat){ a, b, c, d });
    } else if (line[0] == 'U' && sscanf(line + 1, "%lf %lf %lf %lf %lf %lf", &t, &a, &b, &c, &d, &e) == 6) {
        fpvos_ar_session_accel(s, t, ar_v3(a, b, c), d, e);
    } else if (line[0] == 'D' && sscanf(line + 1, "%lf %lf %lf %lf %lf %d %lf", &t, &a, &b, &c, &d, &i, &e) == 7) {
        fpvos_ar_session_travel(s, t, a, ar_v3(b, c, d), i, e);
    } else if (line[0] == 'Z' && sscanf(line + 1, "%lf", &t) == 1) {
        fpvos_ar_session_gyro_reset(s, t);
    } else if (line[0] == 'J' && sscanf(line + 1, "%lf", &t) == 1) {
        fpvos_ar_session_gyro_gap(s, t);
    } else if (line[0] == 'T' && sscanf(line + 1, "%lf %d", &t, &i) == 2) {
        fpvos_ar_session_set_stand_in(s, t, i != 0);
    } else if (line[0] == 'L' && line[1] == 'M' && sscanf(line + 2, "%lf %lf %lf %lf", &t, &a, &b, &c) == 4) {
        fpvos_ar_session_set_mount(s, t, a, b, c);
    } else if (line[0] == 'A' && sscanf(line + 1, "%lf %lf %lf %lf", &t, &a, &b, &c) == 4) {
        fpvos_ar_session_fc_attitude(s, t, a, b, c);
    } else if (line[0] == 'P' && sscanf(line + 1, "%lf %lf %lf %d %d %lf %lf", &t, &a, &b, &i, &j, &c, &d) == 7) {
        fpvos_ar_session_gps_ned(s, t, ar_v3(a, b, 0.0), i, j, c, d);
    } else if (line[0] == 'H' && sscanf(line + 1, "%lf %lf %lf", &t, &a, &b) == 3) {
        fpvos_ar_session_height(s, t, a, b);
    } else if (line[0] == 'R' && sscanf(line + 1, "%lf %d", &t, &i) == 2) {
        fpvos_ar_session_set_armed(s, t, i != 0);
    } else if (line[0] == 'M' && sscanf(line + 1, "%lf %d", &t, &i) == 2) {
        fpvos_ar_session_set_compass(s, t, i != 0);
    } else if (line[0] == 'K' && line[1] == 'C' && sscanf(line + 2, "%lf", &t) == 1) {
        session_set_gates(s, NULL, 0, t);
    } else if (line[0] == 'K' && sscanf(line + 1, "%lf %lf %lf %lf %lf", &a, &b, &c, &d, &e) == 5) {
        fpvos_ar_gate_ned all[FPVOS_AR_MAX_GATES];
        memcpy(all, s->gates, (size_t)s->n_gates * sizeof *all);
        if (s->n_gates < FPVOS_AR_MAX_GATES) {
            all[s->n_gates] = (fpvos_ar_gate_ned){ ar_v3(a, b, -c), d, e };
            session_set_gates(s, all, s->n_gates + 1, t);
        }
    } else if (line[0] == 'C' && sscanf(line + 1, "%lf %n", &t, &i) >= 1) {
        char cmd[96], rep[80];
        snprintf(cmd, sizeof cmd, "%s", line + 1 + i);
        size_t len = strlen(cmd);
        while (len > 0u && (cmd[len - 1u] == '\n' || cmd[len - 1u] == '\r')) cmd[--len] = 0;
        fpvos_ar_session_command(s, t, cmd, rep, sizeof rep);
    } else if (line[0] == 'S' && sscanf(line + 1, "%lf %d %n", &t, &i, &j) >= 2) {
        uint8_t buf[64];
        int nb = 0;
        for (const char *h = line + 1 + j; nb < 64 && h[0] && h[1]; h += 2) {
            const int hi = hex_val(h[0]), lo = hex_val(h[1]);
            if (hi < 0 || lo < 0) break;
            buf[nb++] = (uint8_t)((hi << 4) | lo);
        }
        fpvos_ar_session_fc_answer(s, t, i, buf, nb);
    } else if (line[0] == 'F' && sscanf(line + 1, "%lf", &t) == 1) {
        if (frame_t) *frame_t = t;
        ret = 2;
    } else {
        ret = 0;
    }
    s->playing = 0;
    return ret;
}
