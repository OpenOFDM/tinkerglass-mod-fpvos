/*
 * fpvos_ar_course.c — AR course I/O, library, and race engine (fpvos_ar_course.h).
 *
 * Parts of this file are ported from kestrel-gnd, the receiver of fpvOS (https://github.com/gehee/kestrel-gnd):
 * ar/course.cpp, ar/library.cpp, ar/race.cpp, ar/session.cpp (smooth_headings).
 * Copyright (C) 2026 gehee and the kestrel-gnd contributors.
 * Those parts are free software under the GNU General Public License, version 3, as published by the Free
 * Software Foundation, and come WITHOUT ANY WARRANTY; see LICENSES/GPL-3.0-only.txt. Changed for this mod
 * since 2027-01-01.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later AND GPL-3.0-only
 */
#define _DEFAULT_SOURCE
#include "fpvos_ar_course.h"

#include <dirent.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#define RACE_PATH_STEP_S 0.1
#define RACE_JUMP_M      60.0

int fpvos_ar_load_course(const char *path, fpvos_ar_gate *gates, int max_gates) {
    if (!path || !gates || max_gates <= 0) return -1;
    FILE *f = fopen(path, "r");
    if (!f) return -1;
    char line[256];
    int count = 0;
    while (fgets(line, (int)sizeof line, f) && count < max_gates && count < FPVOS_AR_MAX_GATES) {
        char *hash = strchr(line, '#');
        if (hash) *hash = 0;
        fpvos_ar_gate g = { 0, 0, 0, 0, 6.0 };
        const int n = sscanf(line, "%lf %lf %lf %lf %lf", &g.lat, &g.lon, &g.height, &g.heading, &g.size);
        if (n < 4) continue;
        if (n < 5 || g.size <= 0.0) g.size = 6.0;
        if (g.lat < -90.0 || g.lat > 90.0 || g.lon < -180.0 || g.lon > 180.0) continue;
        gates[count++] = g;
    }
    fclose(f);
    return count;
}

int fpvos_ar_save_course(const char *path, const fpvos_ar_gate *gates, int n_gates, const char *header) {
    if (!path || !gates || n_gates < 0) return -1;
    char tmp[320];
    if (snprintf(tmp, sizeof tmp, "%s.tmp", path) >= (int)sizeof tmp) return -1;
    FILE *f = fopen(tmp, "w");
    if (!f) return -1;
    if (header && *header) fputs(header, f);
    fprintf(f, "# lat lon height heading size (degrees, metres)\n");
    for (int i = 0; i < n_gates; i++) {
        fprintf(f, "%.8f %.8f %.1f %.1f %.1f\n",
                gates[i].lat, gates[i].lon, gates[i].height, gates[i].heading, gates[i].size);
    }
    const int ok = fflush(f) == 0 && fsync(fileno(f)) == 0;
    fclose(f);
    if (!ok) { remove(tmp); return -1; }
    return rename(tmp, path) == 0 ? 0 : -1;
}

fpvos_ar_gate_ned fpvos_ar_gate_to_ned(const fpvos_ar_geo *geo, const fpvos_ar_gate *g) {
    const double min_h = ar_min_gate_centre(g->size);
    const double h = g->height > min_h ? g->height : min_h;
    fpvos_ar_gate_ned n;
    n.c = ar_geo_to_ned(geo, g->lat, g->lon, h);
    n.heading = g->heading;
    n.size = g->size;
    return n;
}

fpvos_ar_gate fpvos_ar_ned_to_gate(const fpvos_ar_geo *geo, const fpvos_ar_gate_ned *n) {
    fpvos_ar_gate g;
    ar_geo_to_latlon(geo, n->c, &g.lat, &g.lon);
    g.height = -n->c.z;
    g.heading = n->heading;
    g.size = n->size;
    return g;
}

int fpvos_ar_drop_gate(const fpvos_ar_pose *pose, double dist_m, double size_m, int n_gates,
                       fpvos_ar_gate_ned *out, const char **why) {
    if (n_gates >= FPVOS_AR_MAX_GATES) { if (why) *why = "course full"; return 0; }
    if (!pose || !pose->pos) { if (why) *why = "no GPS"; return 0; }
    fpvos_ar_vec3 dir = ar_v3(1.0, 0.0, 0.0);
    if (pose->att && pose->north) {
        const fpvos_ar_vec3 fw = fpvos_ar_pose_forward(pose);
        const double h = hypot(fw.x, fw.y);
        if (h < 0.3) { if (why) *why = "camera straight up or down"; return 0; }
        dir = ar_v3(fw.x / h, fw.y / h, 0.0);
    } else if (dist_m > 0.0) {
        if (why) *why = "no heading";
        return 0;
    } else if (hypot(pose->v.x, pose->v.y) > 1.0) {
        const double h = hypot(pose->v.x, pose->v.y);
        dir = ar_v3(pose->v.x / h, pose->v.y / h, 0.0);
    }
    const double min_h = ar_min_gate_centre(size_m);
    const double height = (-pose->p.z > min_h) ? -pose->p.z : min_h;
    if (height + size_m * 0.5 > FPVOS_AR_MAX_GATE_TOP_M) { if (why) *why = "above 120 m"; return 0; }
    double hd = atan2(dir.y, dir.x) / FPVOS_AR_DEG;
    if (hd < 0.0) hd += 360.0;
    out->c = ar_v3(pose->p.x + dir.x * dist_m, pose->p.y + dir.y * dist_m, -height);
    out->heading = hd;
    out->size = size_m;
    return 1;
}

void fpvos_ar_smooth_headings(fpvos_ar_gate_ned *g, int n) {
    if (!g || n < 2) return;
    double hd[FPVOS_AR_MAX_GATES];
    for (int i = 0; i < n && i < FPVOS_AR_MAX_GATES; i++) {
        const fpvos_ar_vec3 d = (n == 2) ? ar_vsub(g[1].c, g[0].c) : ar_vsub(g[(i + 1) % n].c, g[(i - 1 + n) % n].c);
        if (hypot(d.x, d.y) < 0.5) { hd[i] = g[i].heading; continue; }
        double h = atan2(d.y, d.x) / FPVOS_AR_DEG;
        hd[i] = h < 0.0 ? h + 360.0 : h;
    }
    for (int i = 0; i < n && i < FPVOS_AR_MAX_GATES; i++) g[i].heading = hd[i];
}

double fpvos_ar_distance_m(double lat0, double lon0, double lat1, double lon1) {
    const double r = 6371000.0, p0 = lat0 * FPVOS_AR_DEG, p1 = lat1 * FPVOS_AR_DEG;
    const double dp = (lat1 - lat0) * FPVOS_AR_DEG, dl = (lon1 - lon0) * FPVOS_AR_DEG;
    const double sdp = sin(dp * 0.5), sdl = sin(dl * 0.5);
    const double a = sdp * sdp + cos(p0) * cos(p1) * sdl * sdl;
    return 2.0 * r * atan2(sqrt(a), sqrt(1.0 - a > 0.0 ? 1.0 - a : 0.0));
}

fpvos_ar_course_info fpvos_ar_describe_course(const fpvos_ar_gate *gates, int n) {
    fpvos_ar_course_info c;
    memset(&c, 0, sizeof c);
    c.dist_m = -1.0;
    c.gates = n;
    if (!gates || n <= 0) return c;
    for (int i = 0; i < n; i++) { c.lat += gates[i].lat; c.lon += gates[i].lon; }
    c.lat /= n;
    c.lon /= n;
    if (n > 1) {
        for (int i = 0; i < n; i++) {
            const fpvos_ar_gate *a = &gates[i], *b = &gates[(i + 1) % n];
            c.length_m += hypot(fpvos_ar_distance_m(a->lat, a->lon, b->lat, b->lon), b->height - a->height);
        }
    }
    return c;
}

static int course_number_of(const char *id) {
    return strncmp(id, "course-", 7) == 0 ? atoi(id + 7) : 0;
}

static void read_course_header(const char *path, char *name, size_t name_cap, int64_t *recorded, double *best) {
    FILE *f = fopen(path, "r");
    if (!f) return;
    char line[256];
    while (fgets(line, (int)sizeof line, f)) {
        if (line[0] != '#') break;
        char *v = line + 1;
        while (*v == ' ') v++;
        if (strncmp(v, "name ", 5) == 0) {
            v += 5;
            size_t len = strlen(v);
            while (len > 0u && (v[len - 1u] == '\n' || v[len - 1u] == '\r' || v[len - 1u] == ' ')) len--;
            if (len >= name_cap) len = name_cap - 1u;
            memcpy(name, v, len);
            name[len] = 0;
        } else if (strncmp(v, "recorded ", 9) == 0) {
            if (recorded) *recorded = strtoll(v + 9, NULL, 10);
        } else if (best && strncmp(v, "best ", 5) == 0) {
            const double b = strtod(v + 5, NULL);
            if (b > 0.0 && b < 36000.0) *best = b;
        }
    }
    fclose(f);
}

static int cmp_by_num(const void *a, const void *b) {
    const fpvos_ar_course_info *ca = a, *cb = b;
    return course_number_of(ca->id) - course_number_of(cb->id);
}

static int cmp_by_dist(const void *a, const void *b) {
    const fpvos_ar_course_info *ca = a, *cb = b;
    return (ca->dist_m > cb->dist_m) - (ca->dist_m < cb->dist_m);
}

int fpvos_ar_lib_list(const char *dir, fpvos_ar_course_info *out, int max_out) {
    if (!dir || !*dir || !out || max_out <= 0) return 0;
    DIR *d = opendir(dir);
    if (!d) return 0;
    int n = 0;
    struct dirent *e;
    while ((e = readdir(d)) != NULL && n < max_out) {
        const size_t flen = strlen(e->d_name);
        if (flen < 5u || e->d_name[0] == '.' || strcmp(e->d_name + flen - 4u, ".txt") != 0) continue;
        char id[48];
        const size_t ilen = flen - 4u;
        if (ilen >= sizeof id) continue;
        memcpy(id, e->d_name, ilen);
        id[ilen] = 0;
        char p[300];
        if (snprintf(p, sizeof p, "%s/%s.txt", dir, id) >= (int)sizeof p) continue;
        fpvos_ar_gate g[FPVOS_AR_MAX_GATES];
        const int ng = fpvos_ar_load_course(p, g, FPVOS_AR_MAX_GATES);
        if (ng <= 0) continue;
        fpvos_ar_course_info c = fpvos_ar_describe_course(g, ng);
        snprintf(c.id, sizeof c.id, "%s", id);
        snprintf(c.name, sizeof c.name, "%s", id);
        read_course_header(p, c.name, sizeof c.name, &c.recorded, &c.best_s);
        out[n++] = c;
    }
    closedir(d);
    if (n > 1) qsort(out, (size_t)n, sizeof *out, cmp_by_num);
    return n;
}

int fpvos_ar_lib_nearby(const char *dir, double lat, double lon, double radius_m, fpvos_ar_course_info *out, int max_out) {
    fpvos_ar_course_info all[FPVOS_AR_MAX_COURSES];
    const int total = fpvos_ar_lib_list(dir, all, FPVOS_AR_MAX_COURSES);
    int n = 0;
    for (int i = 0; i < total && n < max_out; i++) {
        all[i].dist_m = fpvos_ar_distance_m(lat, lon, all[i].lat, all[i].lon);
        if (all[i].dist_m <= radius_m) out[n++] = all[i];
    }
    if (n > 1) qsort(out, (size_t)n, sizeof *out, cmp_by_dist);
    return n;
}

int fpvos_ar_lib_find(const char *dir, const char *id, fpvos_ar_course_info *info) {
    if (!dir || !id || !*id || !info) return 0;
    fpvos_ar_course_info all[FPVOS_AR_MAX_COURSES];
    const int total = fpvos_ar_lib_list(dir, all, FPVOS_AR_MAX_COURSES);
    for (int i = 0; i < total; i++) {
        if (strcmp(all[i].id, id) == 0) { *info = all[i]; return 1; }
    }
    return 0;
}

int fpvos_ar_lib_load(const char *dir, const char *id, fpvos_ar_gate *gates, int max_gates) {
    if (!dir || !*dir || !id || !*id || strchr(id, '/')) return -1;
    char p[300];
    if (snprintf(p, sizeof p, "%s/%s.txt", dir, id) >= (int)sizeof p) return -1;
    return fpvos_ar_load_course(p, gates, max_gates);
}

int fpvos_ar_lib_add(const char *dir, const fpvos_ar_gate *gates, int n_gates, int64_t now_s, char *out_id, size_t id_cap) {
    if (!dir || !*dir || !gates || n_gates <= 0) return -1;
    mkdir(dir, 0755);
    fpvos_ar_course_info all[FPVOS_AR_MAX_COURSES];
    const int total = fpvos_ar_lib_list(dir, all, FPVOS_AR_MAX_COURSES);
    int mx = 0;
    for (int i = 0; i < total; i++) {
        const int num = course_number_of(all[i].id);
        if (num > mx) mx = num;
    }
    char id[48], path[300], hdr[128];
    snprintf(id, sizeof id, "course-%d", mx + 1);
    if (snprintf(path, sizeof path, "%s/%s.txt", dir, id) >= (int)sizeof path) return -1;
    snprintf(hdr, sizeof hdr, "# name COURSE %d\n# recorded %lld\n", mx + 1, (long long)now_s);
    if (fpvos_ar_save_course(path, gates, n_gates, hdr) != 0) return -1;
    if (out_id && id_cap) snprintf(out_id, id_cap, "%s", id);
    return 0;
}

int fpvos_ar_lib_remove(const char *dir, const char *id) {
    if (!dir || !*dir || !id || !*id || strchr(id, '/')) return -1;
    char p[300];
    if (snprintf(p, sizeof p, "%s/%s.txt", dir, id) >= (int)sizeof p) return -1;
    return remove(p);
}

int fpvos_ar_lib_set_best(const char *dir, const char *id, double best_s) {
    if (!dir || !*dir || !id || !*id || best_s <= 0.0) return -1;
    fpvos_ar_gate g[FPVOS_AR_MAX_GATES];
    const int ng = fpvos_ar_lib_load(dir, id, g, FPVOS_AR_MAX_GATES);
    if (ng <= 0) return -1;
    char p[300], name[48], hdr[160];
    snprintf(p, sizeof p, "%s/%s.txt", dir, id);
    snprintf(name, sizeof name, "%s", id);
    int64_t recorded = 0;
    read_course_header(p, name, sizeof name, &recorded, NULL);
    snprintf(hdr, sizeof hdr, "# name %s\n# recorded %lld\n# best %.3f\n", name, (long long)recorded, best_s);
    return fpvos_ar_save_course(p, g, ng, hdr);
}

int fpvos_ar_lib_import(const char *dir, const char *old_file, int64_t now_s) {
    if (!dir || !*dir || !old_file || !*old_file) return 0;
    fpvos_ar_course_info all[2];
    if (fpvos_ar_lib_list(dir, all, 2) > 0) return 0;
    fpvos_ar_gate g[FPVOS_AR_MAX_GATES];
    const int ng = fpvos_ar_load_course(old_file, g, FPVOS_AR_MAX_GATES);
    if (ng <= 0) return 0;
    return fpvos_ar_lib_add(dir, g, ng, now_s, NULL, 0u) == 0 ? 1 : 0;
}

/* ---- Race engine ---- */

static int gate_crosses(const fpvos_ar_gate_ned *g, fpvos_ar_vec3 a, fpvos_ar_vec3 b, double *frac) {
    const fpvos_ar_vec3 n = ar_gate_normal(g);
    const double da = ar_vdot(ar_vsub(a, g->c), n);
    const double db = ar_vdot(ar_vsub(b, g->c), n);
    if ((da < 0.0) == (db < 0.0) || da == db) return 0;
    const double f = da / (da - db);
    const fpvos_ar_vec3 x = ar_vlerp(a, b, f);
    const double half = g->size * 0.5 + FPVOS_AR_RACE_MARGIN_M;
    if (fabs(ar_vdot(ar_vsub(x, g->c), ar_gate_right(g))) > half) return 0;
    if (fabs(x.z - g->c.z) > half) return 0;
    *frac = f;
    return 1;
}

void fpvos_ar_race_init(fpvos_ar_race *r) {
    memset(r, 0, sizeof *r);
}

void fpvos_ar_race_restart(fpvos_ar_race *r) {
    r->next_gate = 0;
    r->in_lap = 0;
    r->path_n = 0;
    r->have_prev = 0;
    r->have_delta = 0;
}

void fpvos_ar_race_set_gates(fpvos_ar_race *r, const fpvos_ar_gate_ned *gates, int n_gates) {
    if (n_gates < 0) n_gates = 0;
    if (n_gates > FPVOS_AR_MAX_GATES) n_gates = FPVOS_AR_MAX_GATES;
    if (n_gates > 0 && gates) memcpy(r->gates, gates, (size_t)n_gates * sizeof *gates);
    r->n_gates = n_gates;
    r->best_s = 0.0;
    r->last_s = 0.0;
    r->laps = 0;
    r->best_path_n = 0;
    r->has_best_split = 0;
    fpvos_ar_race_restart(r);
}

int fpvos_ar_race_step(fpvos_ar_race *r, double t, fpvos_ar_vec3 p, fpvos_ar_race_event *ev, int max_ev) {
    int nev = 0;
    if (r->have_prev && t <= r->prev_t) return 0;
    if (r->n_gates <= 0 || !r->have_prev || ar_vnorm(ar_vsub(p, r->prev_p)) > RACE_JUMP_M) {
        r->have_prev = 1;
        r->prev_t = t;
        r->prev_p = p;
        return 0;
    }
    double f = 0.0;
    if (gate_crosses(&r->gates[r->next_gate], r->prev_p, p, &f)) {
        const double tc = r->prev_t + (t - r->prev_t) * f;
        const int n = r->n_gates;
        if (r->next_gate == 0) {
            if (r->in_lap) {
                const double lap_s = tc - r->lap_t0;
                const int is_best = r->best_s <= 0.0 || lap_s < r->best_s;
                if (r->best_s > 0.0) { r->delta_s = lap_s - r->best_s; r->have_delta = 1; }
                if (is_best) {
                    memcpy(r->best_split, r->split, (size_t)n * sizeof(double));
                    r->has_best_split = 1;
                    r->best_s = lap_s;
                    if (r->path_n < FPVOS_AR_RACE_PATH_MAX) {
                        r->path[r->path_n++] = (fpvos_ar_path_sample){ lap_s, ar_vlerp(r->prev_p, p, f) };
                    }
                    memcpy(r->best_path, r->path, (size_t)r->path_n * sizeof(fpvos_ar_path_sample));
                    r->best_path_n = r->path_n;
                }
                r->last_s = lap_s;
                r->laps++;
                if (ev && nev < max_ev) {
                    ev[nev++] = (fpvos_ar_race_event){ FPVOS_AR_EV_LAP, 0, tc, lap_s, is_best };
                }
            }
            if (ev && nev < max_ev) {
                ev[nev++] = (fpvos_ar_race_event){ FPVOS_AR_EV_LAP_START, 0, tc, 0.0, 0 };
            }
            r->in_lap = 1;
            r->lap_t0 = tc;
            r->path_n = 0;
            for (int i = 0; i < n; i++) r->split[i] = -1.0;
            r->split[0] = 0.0;
            r->path[r->path_n++] = (fpvos_ar_path_sample){ 0.0, ar_vlerp(r->prev_p, p, f) };
        } else {
            if (ev && nev < max_ev) {
                ev[nev++] = (fpvos_ar_race_event){ FPVOS_AR_EV_PASS, r->next_gate, tc, 0.0, 0 };
            }
            if (r->in_lap && r->next_gate < n) {
                r->split[r->next_gate] = tc - r->lap_t0;
                if (r->has_best_split && r->best_split[r->next_gate] >= 0.0) {
                    r->delta_s = r->split[r->next_gate] - r->best_split[r->next_gate];
                    r->have_delta = 1;
                }
            }
        }
        r->next_gate = (r->next_gate + 1) % n;
    }
    if (r->in_lap && r->path_n < FPVOS_AR_RACE_PATH_MAX &&
        (r->path_n == 0 || t - r->lap_t0 - r->path[r->path_n - 1].t >= RACE_PATH_STEP_S)) {
        r->path[r->path_n++] = (fpvos_ar_path_sample){ t - r->lap_t0, p };
    }
    r->prev_t = t;
    r->prev_p = p;
    return nev;
}

int fpvos_ar_race_ghost_at(const fpvos_ar_race *r, double t, fpvos_ar_vec3 *out) {
    if (!r->in_lap || r->best_path_n < 2) return 0;
    const double lt = t - r->lap_t0;
    if (lt > r->best_path[r->best_path_n - 1].t) return 0;
    int lo = 0, hi = r->best_path_n - 1;
    if (lt <= r->best_path[0].t) { *out = r->best_path[0].p; return 1; }
    while (hi - lo > 1) {
        const int mid = (lo + hi) / 2;
        if (r->best_path[mid].t <= lt) lo = mid; else hi = mid;
    }
    const double span = r->best_path[hi].t - r->best_path[lo].t;
    const double f = span > 1e-9 ? (lt - r->best_path[lo].t) / span : 0.0;
    *out = ar_vlerp(r->best_path[lo].p, r->best_path[hi].p, f);
    return 1;
}

void fpvos_ar_format_time(double sec, char *buf, size_t cap) {
    if (sec < 0.0) sec = 0.0;
    const int mins = (int)(sec / 60.0);
    const double rem = sec - mins * 60.0;
    if (mins > 0) snprintf(buf, cap, "%d:%05.2f", mins, rem);
    else snprintf(buf, cap, "%.2f", rem);
}
