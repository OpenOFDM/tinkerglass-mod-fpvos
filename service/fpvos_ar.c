/*
 * fpvos_ar.c — AR race gates runtime coordinator (fpvos_ar.h).
 *
 * Parts of this file are ported from kestrel-gnd (https://github.com/gehee/kestrel-gnd, GPL-3.0):
 * hud/osd_ar.cpp.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later AND GPL-3.0-only
 */
#include "fpvos_ar.h"
#include "fpvos_ar_fc_gyro.h"
#include "fpvos_ar_flow.h"

#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <time.h>

#define AR_USER1_HOLD_US 2000000u /* 2 s hold finishes course */
#define AR_BUDGET_US     4000u    /* > 4 ms triggers low_detail / 30 Hz throttle */
#define AR_VISION_MAX_W  480
#define AR_VISION_MAX_H  360
#define AR_VISION_MAX_GAP_S 0.25
#define AR_CAM_GYRO_SHOW_S  3.0  /* the camera's gyro is given this long to show it is there */
#define AR_FC_GYRO_WAIT_MS  400  /* the flight controller's answers come with the pictures after the one they were measured at */

struct fpvos_ar {
    pthread_mutex_t   mu;
    int               enabled;
    int               record_kar;
    int               fov_deg;
    int               theme_idx;
    char              courses_dir[192];
    char              kar_dir[192];
    char              state_path[224];
    fpvos_ar_imu      imu;
    fpvos_ar_session  session;
    fpvos_ar_pclock   pclock;
    fpvos_ar_hud_lead lead;
    fpvos_ar_renderer *renderer; /* heap-allocated (~2.1 MB) only when AR is enabled */
    FILE             *rec;
    uint64_t          rec_flush_us;
    uint64_t          imu_resets;
    int               have_clock;
    int64_t           air_minus_ground;
    double            last_t;
    uint64_t          last_cap_us;
    uint64_t          frame_gen;
    int               skip_next;
    int               low_detail;
    int               hw_plane_state; /* 0: untried, 1: OSD0 open, -1: unavailable (use GFX1 fallback) */
    int               demo_mode;
    double            demo_t0;
    uint64_t          demo_log_us;
    /* USER1 course recording button state */
    int               user_known, user1, user1_held;
    uint64_t          user1_down_us;
    /* Last FC values to detect new updates */
    int               armed_prev;
    double            cam_tilt_deg;
    /* The flight controller's gyro, for a camera without one */
    fpvos_ar_fc_gyro  fcg;
    int               stand_in;       /* it is what turns the view */
    uint32_t          fcg_losses;
    uint64_t          cam_messages;
    double            cam_seen_s;     /* when the camera's last came; below 0: not looked yet */
    double            fc_tilt_deg, fc_yaw_deg, fc_roll_deg; /* that camera's place on the quad, learned from the pictures */
    double            fc_sd_deg;      /* and how well it is known; 0: not at all */
    /* Cached saved course list (refreshed lazily when courses_dirty is set) */
    fpvos_ar_course_info cached_courses[FPVOS_AR_MAX_COURSES];
    int               cached_n;
    int               courses_dirty;
    double            last_seen_best;
    /* Low-priority background optical flow worker */
    pthread_mutex_t   vmu;
    pthread_cond_t    vcv;
    pthread_t         vthread;
    int               vstarted, vquit, vhave_job, vbusy;
    uint8_t           vgrey[AR_VISION_MAX_W * AR_VISION_MAX_H];
    int               vw, vh;
    double            vt, vhfov;
    fpvos_ar_quat     vq;
    int               vstand;         /* vq is not known yet: from the flight controller's gyro, when its answers are in */
    fpvos_ar_mount_learn learn;       /* the worker's alone */
};

static double wall_to_ar_s(const fpvos_ar *ar, uint64_t wall_us) {
    if (ar->have_clock) return (double)((int64_t)wall_us + ar->air_minus_ground) * 1e-6;
    return (double)wall_us * 1e-6;
}

static void ar_save_state_locked(const fpvos_ar *ar) {
    if (!ar->state_path[0]) return;
    char tmp[256];
    snprintf(tmp, sizeof tmp, "%s.tmp", ar->state_path);
    FILE *f = fopen(tmp, "w");
    if (!f) return;
    fprintf(f, "cam_tilt_deg=%.2f\ncourse_id=%s\n", ar->cam_tilt_deg, ar->session.course_id);
    if (ar->fc_sd_deg > 0.0)
        fprintf(f, "cam_mount=%.2f %.2f %.2f %.2f\n", ar->fc_tilt_deg, ar->fc_yaw_deg, ar->fc_roll_deg, ar->fc_sd_deg);
    fclose(f);
    (void)rename(tmp, ar->state_path);
}

static void ar_load_state_locked(fpvos_ar *ar, char *last_course, size_t cap) {
    last_course[0] = 0;
    if (!ar->state_path[0]) return;
    FILE *f = fopen(ar->state_path, "r");
    if (!f) return;
    char line[128];
    while (fgets(line, (int)sizeof line, f)) {
        size_t len = strlen(line);
        while (len > 0u && (line[len - 1u] == '\n' || line[len - 1u] == '\r')) line[--len] = 0;
        if (strncmp(line, "cam_tilt_deg=", 13) == 0) {
            const double t = strtod(line + 13, NULL);
            if (t >= -10.0 && t <= 65.0) ar->cam_tilt_deg = t;
        } else if (strncmp(line, "cam_mount=", 10) == 0) {
            double a, b, c, sd;
            if (sscanf(line + 10, "%lf %lf %lf %lf", &a, &b, &c, &sd) == 4 && fpvos_ar_mount_sane(a, b, c) &&
                sd > 0.0 && sd <= FPVOS_AR_MOUNT_SD_DEG) {
                ar->fc_tilt_deg = a;
                ar->fc_yaw_deg = b;
                ar->fc_roll_deg = c;
                ar->fc_sd_deg = sd;
            }
        } else if (strncmp(line, "course_id=", 10) == 0) {
            snprintf(last_course, cap, "%.47s", line + 10);
        }
    }
    fclose(f);
}

static void ar_open_kar_locked(fpvos_ar *ar) {
    if (ar->rec || !ar->record_kar || !ar->kar_dir[0]) return;
    mkdir(ar->kar_dir, 0755);
    char path[280], name[64];
    const time_t now = time(NULL);
    struct tm tm_now;
    localtime_r(&now, &tm_now);
    strftime(name, sizeof name, "%Y%m%d-%H%M%S.kar", &tm_now);
    snprintf(path, sizeof path, "%s/%s", ar->kar_dir, name);
    ar->rec = fopen(path, "w");
    if (ar->rec) {
        fpvos_ar_session_record(&ar->session, ar->rec);
        fpvos_ar_imu_raw_tap(&ar->imu, 1);
        printf("ar: recording %s\n", path);
    }
}

static void ar_close_kar_locked(fpvos_ar *ar) {
    if (!ar->rec) return;
    fpvos_ar_imu_raw_tap(&ar->imu, 0);
    fpvos_ar_session_record(&ar->session, NULL);
    fclose(ar->rec);
    ar->rec = NULL;
}

static void ar_ensure_renderer_locked(fpvos_ar *ar) {
    if (ar->renderer) return;
    ar->renderer = calloc(1, sizeof *ar->renderer);
    if (ar->renderer) fpvos_ar_render_init(ar->renderer);
}

fpvos_ar *fpvos_ar_create(const char *data_dir) {
    fpvos_ar *ar = calloc(1, sizeof *ar);
    if (!ar) return NULL;
    pthread_mutex_init(&ar->mu, NULL);
    pthread_mutex_init(&ar->vmu, NULL);
    pthread_cond_init(&ar->vcv, NULL);
    fpvos_ar_imu_init(&ar->imu);
    fpvos_ar_pclock_init(&ar->pclock);
    fpvos_ar_lead_init(&ar->lead);
    ar->fov_deg = 128;
    ar->record_kar = 1;
    ar->armed_prev = -1;
    ar->cam_tilt_deg = 20.0;
    ar->courses_dirty = 1;

    if (data_dir && *data_dir) {
        snprintf(ar->courses_dir, sizeof ar->courses_dir, "%s/ar_courses", data_dir);
        snprintf(ar->kar_dir, sizeof ar->kar_dir, "%s/ar_logs", data_dir);
        snprintf(ar->state_path, sizeof ar->state_path, "%s/ar_state.conf", data_dir);
    }

    ar->cam_seen_s = -1.0;
    fpvos_ar_mount_init(&ar->learn);

    char last_course[48] = { 0 };
    ar_load_state_locked(ar, last_course, sizeof last_course);
    if (ar->fc_sd_deg <= 0.0) ar->fc_tilt_deg = ar->cam_tilt_deg;
    fpvos_ar_fcg_init(&ar->fcg, ar_camera_mount3(ar->fc_tilt_deg, ar->fc_yaw_deg, ar->fc_roll_deg));

    fpvos_ar_session_cfg scfg;
    fpvos_ar_session_cfg_default(&scfg);
    scfg.pose.tilt_deg = ar->cam_tilt_deg;
    snprintf(scfg.library_dir, sizeof scfg.library_dir, "%s", ar->courses_dir);
    scfg.lens = ar_lens_fisheye_hfov(1920, 1080, (double)ar->fov_deg);
    fpvos_ar_session_init(&ar->session, &scfg);
    if (last_course[0]) {
        char cmd[64], rep[80];
        snprintf(cmd, sizeof cmd, "select %s", last_course);
        (void)fpvos_ar_session_command(&ar->session, 0.0, cmd, rep, sizeof rep);
    }
    return ar;
}

void fpvos_ar_destroy(fpvos_ar *ar) {
    if (!ar) return;
    pthread_mutex_lock(&ar->vmu);
    const int started = ar->vstarted;
    ar->vquit = 1;
    pthread_cond_broadcast(&ar->vcv);
    pthread_mutex_unlock(&ar->vmu);
    if (started) pthread_join(ar->vthread, NULL);
    pthread_cond_destroy(&ar->vcv);
    pthread_mutex_destroy(&ar->vmu);
    pthread_mutex_lock(&ar->mu);
    ar_close_kar_locked(ar);
    free(ar->renderer);
    ar->renderer = NULL;
    pthread_mutex_unlock(&ar->mu);
    fpvos_ar_imu_destroy(&ar->imu);
    pthread_mutex_destroy(&ar->mu);
    free(ar);
}

void fpvos_ar_set_enabled(fpvos_ar *ar, int enabled) {
    if (!ar) return;
    enabled = enabled ? 1 : 0;
    pthread_mutex_lock(&ar->mu);
    if (enabled != ar->enabled) {
        ar->enabled = enabled;
        if (enabled) {
            ar->cam_seen_s = -1.0;
            ar_ensure_renderer_locked(ar);
            ar_open_kar_locked(ar);
        } else {
            ar_close_kar_locked(ar);
            if (ar->renderer) fpvos_ar_render_clear(ar->renderer);
        }
    }
    pthread_mutex_unlock(&ar->mu);
}

void fpvos_ar_set_fov(fpvos_ar *ar, int fov_deg) {
    if (!ar) return;
    if (fov_deg < 60) fov_deg = 60;
    if (fov_deg > 200) fov_deg = 200;
    pthread_mutex_lock(&ar->mu);
    if (ar->fov_deg != fov_deg) {
        ar->fov_deg = fov_deg;
        ar->session.cfg.lens = ar_lens_fisheye_hfov(1920, 1080, (double)fov_deg);
    }
    pthread_mutex_unlock(&ar->mu);
}

void fpvos_ar_set_record(fpvos_ar *ar, int record_kar) {
    if (!ar) return;
    pthread_mutex_lock(&ar->mu);
    ar->record_kar = record_kar ? 1 : 0;
    if (!ar->record_kar) ar_close_kar_locked(ar);
    else if (ar->enabled) ar_open_kar_locked(ar);
    pthread_mutex_unlock(&ar->mu);
}

void fpvos_ar_set_theme(fpvos_ar *ar, int theme_idx) {
    if (!ar) return;
    pthread_mutex_lock(&ar->mu);
    ar->theme_idx = theme_idx;
    pthread_mutex_unlock(&ar->mu);
}

void fpvos_ar_set_ghost(fpvos_ar *ar, int ghost_on) {
    if (!ar) return;
    pthread_mutex_lock(&ar->mu);
    ar->session.ghost_on = ghost_on ? 1 : 0;
    pthread_mutex_unlock(&ar->mu);
}

void fpvos_ar_menu_course(fpvos_ar *ar, int action_val) {
    if (!ar) return;
    if (action_val == -4) {
        pthread_mutex_lock(&ar->mu);
        ar->demo_mode = 1;
        ar->demo_t0 = -1.0;
        ar->demo_log_us = 0u;
        fpvos_ar_gate_ned g[4] = {
            { ar_v3(25.0,  0.0, -6.0),   0.0, 6.0 },
            { ar_v3(55.0, 25.0, -8.0),  90.0, 6.0 },
            { ar_v3(25.0, 50.0, -6.0), 180.0, 6.0 },
            { ar_v3(-5.0, 25.0, -7.0), 270.0, 6.0 },
        };
        fpvos_ar_smooth_headings(g, 4);
        memcpy(ar->session.gates, g, sizeof g);
        ar->session.n_gates = 4;
        ar->session.recording = 0;
        snprintf(ar->session.course_name, sizeof ar->session.course_name, "DEMO OVAL");
        fpvos_ar_race_set_gates(&ar->session.race, g, 4);
        for (int i = 0; i < 4; i++) ar->session.pass_t[i] = -1e9;
        ar->courses_dirty = 1;
        pthread_mutex_unlock(&ar->mu);
        printf("ar: DEMO (NO GPS) mode enabled\n");
        return;
    }
    char cmd[48], rep[80];
    if (action_val == 0) snprintf(cmd, sizeof cmd, "none");
    else if (action_val == -1) snprintf(cmd, sizeof cmd, "record");
    else if (action_val == -2) snprintf(cmd, sizeof cmd, "finish");
    else if (action_val == -3) snprintf(cmd, sizeof cmd, "race");
    else if (action_val >= 1) snprintf(cmd, sizeof cmd, "select course-%d", action_val);
    else return;
    pthread_mutex_lock(&ar->mu);
    ar->demo_mode = 0;
    if (fpvos_ar_session_command(&ar->session, ar->last_t, cmd, rep, sizeof rep)) {
        if (action_val >= 0 || action_val == -2) ar_save_state_locked(ar);
    }
    ar->courses_dirty = 1;
    pthread_mutex_unlock(&ar->mu);
}

int fpvos_ar_list_courses(fpvos_ar *ar, fpvos_ar_course_entry *out, int max_out) {
    if (!ar || !out || max_out <= 0) return 0;
    pthread_mutex_lock(&ar->mu);
    if (ar->courses_dirty) {
        ar->cached_n = fpvos_ar_lib_list(ar->session.cfg.library_dir, ar->cached_courses, FPVOS_AR_MAX_COURSES);
        ar->courses_dirty = 0;
    }
    const int n = ar->cached_n < max_out ? ar->cached_n : max_out;
    for (int i = 0; i < n; i++) {
        const fpvos_ar_course_info *c = &ar->cached_courses[i];
        fpvos_ar_course_entry *e = &out[i];
        memset(e, 0, sizeof *e);
        snprintf(e->id, sizeof e->id, "%s", c->id);
        snprintf(e->name, sizeof e->name, "%s", c->name[0] ? c->name : c->id);
        e->gates = c->gates;
        e->best_s = c->best_s;
        e->selected = (!ar->demo_mode && ar->session.course_id[0] && strcmp(c->id, ar->session.course_id) == 0) ? 1 : 0;
        if (e->selected && ar->session.course_best > 0.0 &&
            (e->best_s <= 0.0 || ar->session.course_best < e->best_s)) {
            e->best_s = ar->session.course_best;
        }
    }
    pthread_mutex_unlock(&ar->mu);
    return n;
}

void fpvos_ar_select_course(fpvos_ar *ar, const char *id) {
    if (!ar || !id || !*id) return;
    char cmd[64], rep[80];
    snprintf(cmd, sizeof cmd, "select %.47s", id);
    pthread_mutex_lock(&ar->mu);
    ar->demo_mode = 0;
    if (fpvos_ar_session_command(&ar->session, ar->last_t, cmd, rep, sizeof rep)) {
        ar_save_state_locked(ar);
    }
    ar->courses_dirty = 1;
    pthread_mutex_unlock(&ar->mu);
}

void fpvos_ar_status(fpvos_ar *ar, int *recording, int *demo_mode, char *course_name, size_t cap) {
    if (recording) *recording = 0;
    if (demo_mode) *demo_mode = 0;
    if (course_name && cap) course_name[0] = 0;
    if (!ar) return;
    pthread_mutex_lock(&ar->mu);
    if (recording) *recording = ar->session.recording ? 1 : 0;
    if (demo_mode) *demo_mode = ar->demo_mode ? 1 : 0;
    if (course_name && cap) {
        if (ar->demo_mode) snprintf(course_name, cap, "DEMO OVAL");
        else if (ar->session.course_id[0]) snprintf(course_name, cap, "%s", ar->session.course_name[0] ? ar->session.course_name : ar->session.course_id);
        else course_name[0] = 0;
    }
    pthread_mutex_unlock(&ar->mu);
}

int fpvos_ar_enabled(const fpvos_ar *ar) {
    if (!ar) return 0;
    return __atomic_load_n(&ar->enabled, __ATOMIC_RELAXED);
}

int fpvos_ar_needs_luma(const fpvos_ar *ar) {
    if (!ar) return 0;
    return __atomic_load_n(&ar->enabled, __ATOMIC_RELAXED) &&
           !__atomic_load_n(&ar->demo_mode, __ATOMIC_RELAXED);
}

void fpvos_ar_on_au(fpvos_ar *ar, const uint8_t *annexb, size_t len, int turned, uint64_t mono_us) {
    if (!ar || !__atomic_load_n(&ar->enabled, __ATOMIC_RELAXED)) return;
    fpvos_ar_imu_feed_picture(&ar->imu, annexb, len, turned, (int64_t)(mono_us / 1000u));
}

typedef struct {
    const fpvos_ar_lens *lens;
    fpvos_ar_quat        turn;
} ar_flow_guess_ctx;

static int ar_flow_guess(float x, float y, float *gx, float *gy, void *ctx) {
    const ar_flow_guess_ctx *g = ctx;
    return fpvos_ar_turned_pixel(g->lens, g->turn, x, y, gx, gy);
}

/* The flight controller's answers that came with the video */
static void ar_drain_fc_locked(fpvos_ar *ar) {
    fpvos_ar_fc_answer ans[64];
    const size_t n = fpvos_ar_imu_take_fc(&ar->imu, ans, 64u);
    for (size_t i = 0u; i < n; i++) {
        const double t = (double)ans[i].t_us * 1e-6;
        fpvos_ar_session_fc_answer(&ar->session, t, ans[i].cmd, ans[i].p, ans[i].n);
        if (ans[i].cmd == 102 && ans[i].n >= 12) { /* MSP_RAW_IMU: the accelerometer, then the gyro */
            int16_t g[3];
            for (int k = 0; k < 3; k++) g[k] = (int16_t)(ans[i].p[6 + 2 * k] | ((uint16_t)ans[i].p[7 + 2 * k] << 8));
            fpvos_ar_fcg_add(&ar->fcg, t, g);
        }
    }
}

/* Which gyro turns the view: the camera's where there is one, else the flight controller's */
static void ar_choose_gyro_locked(fpvos_ar *ar, double t, double wall_s, int camera) {
    const uint64_t messages = fpvos_ar_imu_messages(&ar->imu);
    if (camera || messages != ar->cam_messages || ar->cam_seen_s < 0.0 || wall_s < ar->cam_seen_s) ar->cam_seen_s = wall_s;
    ar->cam_messages = messages;
    int on = ar->stand_in;
    fpvos_ar_quat q;
    if (camera) on = 0;
    else if (!on) on = wall_s - ar->cam_seen_s > AR_CAM_GYRO_SHOW_S && fpvos_ar_fcg_camera_at(&ar->fcg, t, &q);
    if (on != ar->stand_in) {
        __atomic_store_n(&ar->stand_in, on, __ATOMIC_RELAXED);
        fpvos_ar_session_set_stand_in(&ar->session, t, on);
        if (on) fpvos_ar_session_set_mount(&ar->session, t, ar->fc_tilt_deg, ar->fc_yaw_deg, ar->fc_roll_deg);
        else fpvos_ar_session_set_mount(&ar->session, t, ar->cam_tilt_deg, 0.0, 0.0);
        ar->fcg_losses = ar->fcg.losses;
        printf("ar: the view turns by the %s gyro\n", on ? "flight controller's" : "camera's");
    }
}

/* The camera's place on the quad as the pictures have it: taken when none was known, when it is known clearly better now, or when the
 * camera has been moved (or this is another quad) */
static void ar_take_mount_locked(fpvos_ar *ar, double t, const fpvos_ar_mount_learn *m) {
    const fpvos_ar_quat now = ar_camera_mount3(m->tilt_deg, m->yaw_deg, m->roll_deg);
    double r[3];
    ar_qlog(ar_qmul(ar_qconj(ar->fcg.mount), now), r);
    const double off = sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]) / FPVOS_AR_DEG;
    if (ar->fc_sd_deg > 0.0 && off < FPVOS_AR_MOUNT_MOVED_DEG && !(m->sd_deg < 0.7 * ar->fc_sd_deg && off > 0.3)) return;
    ar->fc_tilt_deg = m->tilt_deg;
    ar->fc_yaw_deg = m->yaw_deg;
    ar->fc_roll_deg = m->roll_deg;
    ar->fc_sd_deg = m->sd_deg;
    ar->fcg.mount = now;
    fpvos_ar_session_set_mount(&ar->session, t, m->tilt_deg, m->yaw_deg, m->roll_deg);
    ar_save_state_locked(ar);
    printf("ar: camera mount from the pictures: tilt %.2f yaw %.2f roll %.2f deg, +-%.2f (lens about %.0f deg wide, set to %d)\n",
           m->tilt_deg, m->yaw_deg, m->roll_deg, m->sd_deg, m->hfov_deg, ar->fov_deg);
}

/* Until the flight controller's answers reach past t. 0: they do not come. */
static int ar_wait_fc_gyro(fpvos_ar *ar, double t) {
    for (int ms = 0; ms <= AR_FC_GYRO_WAIT_MS; ms += 10) {
        pthread_mutex_lock(&ar->mu);
        const int in = fpvos_ar_fcg_newest(&ar->fcg) >= t, on = ar->enabled && ar->stand_in;
        pthread_mutex_unlock(&ar->mu);
        if (in || !on) return in;
        pthread_mutex_lock(&ar->vmu);
        const int quit = ar->vquit;
        pthread_mutex_unlock(&ar->vmu);
        if (quit) return 0;
        const struct timespec nap = { 0, 10 * 1000 * 1000 };
        nanosleep(&nap, NULL);
    }
    return 0;
}

static void *ar_vision_worker(void *ctx) {
    fpvos_ar *ar = ctx;
    (void)setpriority(PRIO_PROCESS, 0, 10); /* low priority: never compete with RX/decode/render */
    fpvos_ar_flow_tracker ft;
    fpvos_ar_flow_init(&ft, NULL);
    uint8_t local[AR_VISION_MAX_W * AR_VISION_MAX_H];
    fpvos_ar_tracked_pt pairs[FPVOS_AR_FLOW_MAX_CORNERS];
    int have_prev = 0, prev_stand = 0;
    double prev_t = 0.0;
    fpvos_ar_quat prev_q = ar_qident();

    for (;;) {
        pthread_mutex_lock(&ar->vmu);
        while (!ar->vquit && !ar->vhave_job) pthread_cond_wait(&ar->vcv, &ar->vmu);
        if (ar->vquit) { pthread_mutex_unlock(&ar->vmu); break; }
        const int w = ar->vw, h = ar->vh;
        const double t = ar->vt, hfov = ar->vhfov;
        const fpvos_ar_quat q = ar->vq;
        const int stand = ar->vstand;
        memcpy(local, ar->vgrey, (size_t)w * (size_t)h);
        ar->vhave_job = 0;
        ar->vbusy = 1;
        pthread_mutex_unlock(&ar->vmu);

        int pair = have_prev && stand == prev_stand && t > prev_t && t - prev_t <= AR_VISION_MAX_GAP_S;
        fpvos_ar_quat turn0 = ar_qident(), airframe = ar_qident();
        if (pair && stand) {
            pair = ar_wait_fc_gyro(ar, t);
            pthread_mutex_lock(&ar->mu);
            pair = pair && fpvos_ar_fcg_turn(&ar->fcg, prev_t, t, &airframe);
            turn0 = ar_qnorm(ar_qmul(ar_qmul(ar_qconj(ar->fcg.mount), airframe), ar->fcg.mount));
            pthread_mutex_unlock(&ar->mu);
        } else if (pair) {
            turn0 = ar_qnorm(ar_qmul(ar_qconj(prev_q), q));
        }
        if (!pair) fpvos_ar_flow_reset(&ft);
        const fpvos_ar_lens lens = ar_lens_fisheye_hfov(w, h, hfov);
        ar_flow_guess_ctx gc = { &lens, turn0 };
        int usable = 0;
        const int np = fpvos_ar_flow_step(&ft, local, NULL, w, h, pairs, FPVOS_AR_FLOW_MAX_CORNERS,
                                          pair ? ar_flow_guess : NULL, &gc, &usable);
        if (pair && usable) {
            fpvos_ar_travel_fit fit;
            if (fpvos_ar_fit_travel(&lens, pairs, np, turn0, &fit)) {
                const double par90_deg = (fit.parallax90_px / lens.f) / FPVOS_AR_DEG;
                const int known = stand && fpvos_ar_mount_seen(&ar->learn, t, airframe, fit.turn, fit.used, hfov);
                pthread_mutex_lock(&ar->mu);
                if (ar->enabled) fpvos_ar_session_travel(&ar->session, prev_t, t, fit.dir, fit.used, par90_deg);
                if (ar->enabled && ar->stand_in && known) ar_take_mount_locked(ar, t, &ar->learn);
                pthread_mutex_unlock(&ar->mu);
            }
        }
        have_prev = 1;
        prev_stand = stand;
        prev_t = t;
        prev_q = q;

        pthread_mutex_lock(&ar->vmu);
        ar->vbusy = 0;
        pthread_mutex_unlock(&ar->vmu);
    }
    fpvos_ar_flow_free(&ft);
    return NULL;
}

void fpvos_ar_on_luma(const uint8_t *y_plane, int w, int h, int stride, uint64_t air_cap_us, void *ctx) {
    fpvos_ar *ar = ctx;
    if (!ar || !y_plane || w < 320 || h < 180 || stride < w || !air_cap_us) return;
    if (!fpvos_ar_needs_luma(ar)) return;

    fpvos_ar_quat q = ar_qident();
    const int stand = __atomic_load_n(&ar->stand_in, __ATOMIC_RELAXED);
    if (!stand && !fpvos_ar_imu_orientation_at(&ar->imu, (int64_t)air_cap_us, &q)) return;

    int f = w / AR_VISION_MAX_W;
    if (f < 1) f = 1;
    const int sw = w / f, sh = h / f;
    if (sw < 160 || sh < 90 || sw > AR_VISION_MAX_W || sh > AR_VISION_MAX_H) return;

    pthread_mutex_lock(&ar->vmu);
    if (ar->vbusy || ar->vhave_job || ar->vquit) { pthread_mutex_unlock(&ar->vmu); return; }
    if (!ar->vstarted) {
        if (pthread_create(&ar->vthread, NULL, ar_vision_worker, ar) == 0) ar->vstarted = 1;
        else { pthread_mutex_unlock(&ar->vmu); return; }
    }
    /* Fast row-decimated 2x2 average into staging buffer (avoids uncached byte-by-byte reads) */
    uint8_t rowbuf[4096];
    const int o = f >= 2 ? f / 2 - 1 : 0, step = f >= 2 ? 1 : 0;
    const size_t rlen = (size_t)(sw * f);
    if (rlen * 2u <= sizeof rowbuf) {
        for (int r = 0; r < sh; r++) {
            const uint8_t *src = y_plane + (size_t)(r * f + o) * (size_t)stride;
            memcpy(rowbuf, src, rlen);
            if (step) memcpy(rowbuf + rlen, src + stride, rlen);
            const uint8_t *a = rowbuf + o;
            const uint8_t *b = step ? a + rlen : a;
            uint8_t *dst = ar->vgrey + (size_t)r * (size_t)sw;
            for (int c = 0; c < sw; c++, a += f, b += f)
                dst[c] = (uint8_t)((a[0] + a[step] + b[0] + b[step] + 2) >> 2);
        }
        ar->vw = sw;
        ar->vh = sh;
        ar->vt = (double)air_cap_us * 1e-6;
        ar->vq = q;
        ar->vstand = stand;
        ar->vhfov = (double)__atomic_load_n(&ar->fov_deg, __ATOMIC_RELAXED);
        ar->vhave_job = 1;
        pthread_cond_signal(&ar->vcv);
    }
    pthread_mutex_unlock(&ar->vmu);
}

void fpvos_ar_on_picture(fpvos_ar *ar, uint64_t air_cap_us, uint64_t wall_us) {
    if (!ar || !__atomic_load_n(&ar->enabled, __ATOMIC_RELAXED) || !air_cap_us) return;
    pthread_mutex_lock(&ar->mu);
    ar->last_cap_us = air_cap_us;
    ar->air_minus_ground = (int64_t)air_cap_us - (int64_t)wall_us;
    ar->have_clock = 1;
    if (ar->frame_gen > 0u) {
        fpvos_ar_lead_lit(&ar->lead, ar->frame_gen, (double)air_cap_us * 1e-6);
    }
    pthread_mutex_unlock(&ar->mu);
}

void fpvos_ar_on_fc(fpvos_ar *ar, const fpvos_ui_fc *fc, uint64_t wall_us) {
    if (!ar || !fc || !__atomic_load_n(&ar->enabled, __ATOMIC_RELAXED)) return;
    pthread_mutex_lock(&ar->mu);
    const double t = wall_to_ar_s(ar, wall_us);

    if (fc->has_compass >= 0) fpvos_ar_session_set_compass(&ar->session, t, fc->has_compass);

    if (fc->have_flags) {
        /* Learn camera uptilt from resting gravity at arming */
        if (fc->armed && ar->armed_prev == 0) {
            double down[3];
            if (fpvos_ar_imu_resting_down(&ar->imu, down)) {
                const double tilt = atan2(down[2], down[1]) / FPVOS_AR_DEG;
                if (tilt >= -10.0 && tilt <= 65.0) {
                    ar->cam_tilt_deg = tilt;
                    if (!ar->stand_in) fpvos_ar_session_set_tilt(&ar->session, tilt);
                    ar_save_state_locked(ar);
                }
            }
        }
        ar->armed_prev = fc->armed;
        fpvos_ar_session_set_armed(&ar->session, t, fc->armed);

        /* USER1 button: tap drops a gate, 2 s hold finishes course */
        if (!ar->user_known) {
            ar->user_known = 1;
            ar->user1 = fc->user1;
        } else if (fc->user1 && !ar->user1) {
            ar->user1 = 1;
            ar->user1_held = 0;
            ar->user1_down_us = wall_us;
        } else if (fc->user1 && ar->user1 && !ar->user1_held && wall_us - ar->user1_down_us >= AR_USER1_HOLD_US) {
            ar->user1_held = 1;
            char rep[80];
            if (fpvos_ar_session_command(&ar->session, t, "finish", rep, sizeof rep)) {
                ar_save_state_locked(ar);
                ar->courses_dirty = 1;
            }
        } else if (!fc->user1 && ar->user1) {
            ar->user1 = 0;
            if (!ar->user1_held && wall_us - ar->user1_down_us >= 100000u) {
                char rep[80];
                fpvos_ar_session_command(&ar->session, t, "drop", rep, sizeof rep);
            }
        }
    }

    if (fc->heard & FPVOS_UI_FC_ATT) {
        fpvos_ar_session_fc_attitude(&ar->session, t,
                                     fc->att_roll_ddeg * 0.1,
                                     fc->att_pitch_ddeg * 0.1,
                                     (double)fc->att_heading_deg);
    }
    if (fc->heard & FPVOS_UI_FC_ALT) {
        fpvos_ar_session_height(&ar->session, t, fc->alt_cm * 0.01, 0.0);
    }
    if (fc->heard & FPVOS_UI_FC_GPS) {
        fpvos_ar_session_gps(&ar->session, t,
                             (double)fc->gps_lat_e7 * 1e-7,
                             (double)fc->gps_lon_e7 * 1e-7,
                             fc->gps_fix, fc->sats,
                             (double)fc->gps_speed_cms * 0.01,
                             (double)fc->gps_course_cd * 0.1);
        fpvos_ar_session_gps_alt(&ar->session, t, (double)fc->gps_alt_m);
    }
    if (fc->heard & FPVOS_UI_FC_IMU) {
        fpvos_ar_session_fc_imu(&ar->session, t, fc->raw_accel, fc->raw_gyro);
    }

    /* Drain air-clock-stamped MSP1 answers from video SEI */
    ar_drain_fc_locked(ar);
    /* Drain raw 1000 Hz IMU samples into .kar when recording */
    if (ar->rec) {
        fpvos_ar_imu_raw raw[256];
        const size_t nr = fpvos_ar_imu_take_raw(&ar->imu, raw, 256u);
        for (size_t i = 0u; i < nr; i++) {
            fpvos_ar_session_imu_raw(&ar->session, (double)raw[i].t * 1e-6, raw[i].w, raw[i].a);
        }
    }

    if (ar->rec && wall_us - ar->rec_flush_us >= 1000000u) {
        fflush(ar->rec);
        ar->rec_flush_us = wall_us;
    }
    pthread_mutex_unlock(&ar->mu);
}

int fpvos_ar_command(fpvos_ar *ar, const char *cmd, char *reply, size_t reply_cap) {
    if (!ar || !cmd) return 0;
    pthread_mutex_lock(&ar->mu);
    const int ok = fpvos_ar_session_command(&ar->session, ar->last_t, cmd, reply, reply_cap);
    ar->courses_dirty = 1;
    pthread_mutex_unlock(&ar->mu);
    return ok;
}

/* Shared core of a 60 Hz AR render step (called under ar->mu). Returns 1 if dirty tiles updated. */
static int ar_render_step_locked(fpvos_ar *ar, uint64_t wall_us) {
    if (!ar->enabled) return 0;
    ar_ensure_renderer_locked(ar);
    if (!ar->renderer) return 0;
    if (ar->skip_next) {
        ar->skip_next = 0;
        return 0;
    }

    const double wall_s = (double)wall_us * 1e-6;
    fpvos_ar_pose pose;
    fpvos_ar_race_text rt;
    double draw_t = wall_s;
    double use_t = wall_s;

    if (ar->demo_mode) {
        if (ar->demo_t0 < 0.0) ar->demo_t0 = wall_s;
        const double dt = wall_s - ar->demo_t0;
        /* Smooth 12 s oval passing cleanly through the 4 demo gates: center (25, 25), rx=30, ry=25 */
        const double om = 2.0 * FPVOS_AR_PI / 12.0;
        const double ang = om * dt - FPVOS_AR_PI * 0.5;
        const double px = 25.0 + 30.0 * sin(ang);
        const double py = 25.0 - 25.0 * cos(ang);
        const double pz = -6.75 - 1.0 * sin(ang);
        const double vx = 30.0 * om * cos(ang);
        const double vy = 25.0 * om * sin(ang);
        const double vz = -1.0 * om * cos(ang);
        double hdg = atan2(vy, vx) / FPVOS_AR_DEG;
        if (hdg < 0.0) hdg += 360.0;
        const double roll = 22.0; /* banked right into oval */
        const double pitch = -12.0;
        memset(&pose, 0, sizeof pose);
        pose.att = pose.north = pose.pos = 1;
        pose.p = ar_v3(px, py, pz);
        pose.v = ar_v3(vx, vy, vz);
        pose.q = ar_qmul(ar_from_euler(roll, pitch, hdg), ar_camera_mount(15.0));

        /* Step race & events directly with synthetic position */
        fpvos_ar_session *s = &ar->session;
        s->n_events = fpvos_ar_race_step(&s->race, dt, pose.p, s->events, FPVOS_AR_RACE_EV_MAX);
        for (int i = 0; i < s->n_events; i++) {
            const fpvos_ar_race_event *e = &s->events[i];
            if (e->gate >= 0 && e->gate < s->n_gates) {
                s->pass_t[e->gate] = e->t;
                s->pass_p[e->gate] = pose.p;
            }
            if (e->kind == FPVOS_AR_EV_LAP) {
                s->flash_until = dt + 3.0;
                s->flash_lap = e->lap_s;
                s->flash_best = e->best;
            }
        }
        memset(&rt, 0, sizeof rt);
        rt.show = 1;
        rt.gps_fix = 3;
        rt.gps_sats = 18;
        rt.gates = s->n_gates;
        rt.next_gate = s->race.next_gate;
        rt.in_lap = s->race.in_lap;
        rt.lap_num = s->race.in_lap ? s->race.laps + 1 : 0;
        rt.lap_s = s->race.in_lap ? (dt - s->race.lap_t0) : 0.0;
        rt.best_s = s->race.best_s;
        rt.have_delta = s->race.have_delta;
        rt.delta_s = s->race.delta_s;
        snprintf(rt.course, sizeof rt.course, "DEMO OVAL");
        if (dt < s->flash_until) {
            char tb[24];
            fpvos_ar_format_time(s->flash_lap, tb, sizeof tb);
            snprintf(rt.flash, sizeof rt.flash, "%s%s", s->flash_best ? "BEST LAP " : "LAP ", tb);
            rt.flash_best = s->flash_best;
        }
        rt.perf_show = 1;
        rt.perf_us = ar->renderer->last_render_us;
        rt.perf_tiles = ar->renderer->dirty_tiles;
        rt.perf_hw = ar->hw_plane_state == 1 ? 1 : 0;
        rt.perf_low = ar->low_detail;
        draw_t = dt;
        ar->last_t = dt;
        if (wall_us - ar->demo_log_us >= 2000000u) {
            ar->demo_log_us = wall_us;
            printf("ar: demo render=%uus tiles=%u plane=%s low=%d\n",
                   ar->renderer->last_render_us, ar->renderer->dirty_tiles,
                   ar->hw_plane_state == 1 ? "OSD0" : "GFX1", ar->low_detail);
        }
    } else {
        const uint64_t resets = fpvos_ar_imu_resets(&ar->imu);
        double raw_t = ar->have_clock ? ((double)ar->last_cap_us * 1e-6) : wall_s;
        use_t = raw_t;
        (void)fpvos_ar_pclock_take(&ar->pclock, raw_t, wall_s, &use_t);

        if (resets != ar->imu_resets) {
            ar->imu_resets = resets;
            fpvos_ar_session_gyro_reset(&ar->session, use_t);
        }

        ar_drain_fc_locked(ar); /* every picture: a gyro standing in is wanted now, not at the next look at the values */
        const int64_t t_us = (int64_t)llround(use_t * 1e6);
        fpvos_ar_quat q;
        const int camera = fpvos_ar_imu_orientation_at(&ar->imu, t_us, &q);
        ar_choose_gyro_locked(ar, use_t, wall_s, camera);
        if (ar->stand_in) {
            if (ar->fcg.losses != ar->fcg_losses) {
                ar->fcg_losses = ar->fcg.losses;
                fpvos_ar_session_gyro_gap(&ar->session, use_t);
            }
            if (fpvos_ar_fcg_camera_at(&ar->fcg, use_t, &q)) fpvos_ar_session_gyro(&ar->session, use_t, q);
        } else if (camera) {
            fpvos_ar_session_gyro(&ar->session, use_t, q);
            double u[3], samples = 0.0, sum_g2 = 0.0;
            if (fpvos_ar_imu_velocity_at(&ar->imu, t_us, u, &samples, &sum_g2)) {
                fpvos_ar_session_accel(&ar->session, use_t, ar_v3(u[0], u[1], u[2]), samples, sum_g2);
            }
        }

        draw_t = use_t + fpvos_ar_lead_s(&ar->lead);
        ar->last_t = draw_t;
        fpvos_ar_session_step(&ar->session, draw_t, &pose, &rt);
        if (ar->session.race.best_s > 0.0 && ar->session.race.best_s != ar->last_seen_best) {
            ar->last_seen_best = ar->session.race.best_s;
            ar->courses_dirty = 1;
        }
    }

    fpvos_ar_look look;
    fpvos_ar_look_from_theme(&look, ar->theme_idx);
    look.low_detail = ar->low_detail;

    fpvos_ar_render_draw(ar->renderer, &ar->session, &pose, &rt, draw_t, &look);
    ar->frame_gen++;
    fpvos_ar_lead_drawn(&ar->lead, ar->frame_gen, use_t);

    if (ar->renderer->last_render_us > AR_BUDGET_US) {
        if (!ar->low_detail) ar->low_detail = 1;
        else ar->skip_next = 1;
    } else if (ar->renderer->last_render_us < AR_BUDGET_US / 2u) {
        ar->low_detail = 0;
    }
    return ar->renderer->dirty_tiles > 0u ? 1 : 0;
}

int fpvos_ar_render_tick_hw(fpvos_ar *ar, fpvos_video_out *vout, uint64_t wall_us) {
    if (!ar || !vout || !__atomic_load_n(&ar->enabled, __ATOMIC_RELAXED)) return 0;
    pthread_mutex_lock(&ar->mu);
    if (ar->hw_plane_state < 0) { pthread_mutex_unlock(&ar->mu); return 0; }
    if (ar->hw_plane_state == 0) {
        ar->hw_plane_state = fpvos_video_ar_plane_open(vout, FPVOS_AR_CANVAS_W, FPVOS_AR_CANVAS_H) == 0 ? 1 : -1;
        if (ar->hw_plane_state < 0) { pthread_mutex_unlock(&ar->mu); return 0; }
    }
    if (ar_render_step_locked(ar, wall_us)) {
        if (fpvos_video_ar_plane_push(vout, ar->renderer->px, FPVOS_AR_CANVAS_W, FPVOS_AR_CANVAS_H,
                                      ar->renderer->union_dirty, FPVOS_AR_TILES_X, FPVOS_AR_TILES_YH,
                                      FPVOS_AR_TILE_SZ) != 0) {
            fpvos_video_ar_plane_close(vout);
            ar->hw_plane_state = -1;
            pthread_mutex_unlock(&ar->mu);
            return 0;
        }
    }
    pthread_mutex_unlock(&ar->mu);
    return 1;
}

int fpvos_ar_render_tick(fpvos_ar *ar, uint32_t *dst_1080p, const uint32_t *hud_over_1080p,
                         fpvos_ink *out_ink, uint64_t wall_us) {
    if (!ar || !dst_1080p || !__atomic_load_n(&ar->enabled, __ATOMIC_RELAXED)) return 0;
    pthread_mutex_lock(&ar->mu);
    const int dirty = ar_render_step_locked(ar, wall_us);
    if (dirty) {
        fpvos_ar_render_blit_1080p(ar->renderer, dst_1080p, hud_over_1080p, out_ink);
    }
    pthread_mutex_unlock(&ar->mu);
    return dirty;
}

void fpvos_ar_composite_spans(fpvos_ar *ar, uint32_t *dst_1080p,
                              const uint32_t *hud_over_1080p, const fpvos_ink *spans) {
    if (!dst_1080p || !hud_over_1080p || !spans) return;
    if (!ar) {
        fpvos_ink_copy(dst_1080p, hud_over_1080p, spans);
        return;
    }
    pthread_mutex_lock(&ar->mu);
    fpvos_ar_render_composite_spans(ar->renderer, dst_1080p, hud_over_1080p, spans);
    pthread_mutex_unlock(&ar->mu);
}
