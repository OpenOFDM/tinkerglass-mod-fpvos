/*
 * ar_replay.c — Host/CLI offline .kar flight-log replayer and AR renderer snapshot tool.
 *
 * Reads a recorded .kar text log (produced by fpvos_ar_session), feeds all recorded
 * IMU/GPS/baro/optical-flow/MSP/command/gate lines through fpvos_ar_session_play()
 * and fpvos_ar_session_step(), prints a summary of gates, laps, best lap, and pose
 * coverage, and optionally renders 960x540 AR frames and writes PPM (P6) snapshots.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later AND GPL-3.0-only
 */
#include "fpvos_ar_render.h"
#include "fpvos_ar_session.h"

#include <errno.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef _WIN32
#include <direct.h>
static int make_dir(const char *path) { return _mkdir(path); }
#else
#include <sys/stat.h>
static int make_dir(const char *path) { return mkdir(path, 0755); }
#endif

static void usage(const char *prog) {
    fprintf(stderr,
            "Usage: %s [options] <file.kar>\n"
            "\n"
            "Options:\n"
            "  --ppm-dir <dir>   Render 960x540 AR frames and write PPM (P6) snapshots to <dir>\n"
            "  --every <N>       Write a PPM every N frames (default: 30)\n"
            "  --max-ppm <M>     Maximum number of PPM files to write, 0 = unlimited (default: 20)\n"
            "  --render          Run fpvos_ar_render_draw() on every frame without writing PPMs\n"
            "  --fov <deg>       Horizontal camera FOV in degrees (default: 128)\n"
            "  --tilt <deg>      Initial camera uptilt in degrees (default: 20)\n"
            "  --theme <idx>     AR color theme index (default: 0)\n"
            "  --verbose, -v     Print gate passes and lap completions during replay\n"
            "  --help, -h        Show this help message\n",
            prog);
}

/* Composite straight-alpha ARGB8888 960x540 canvas onto a dark slate backdrop and write P6 PPM. */
static int write_ppm_snapshot(const char *dir, uint64_t frame_idx, const uint32_t *px, int w, int h) {
    char path[512];
    const int n = snprintf(path, sizeof path, "%s/frame_%06llu.ppm", dir, (unsigned long long)frame_idx);
    if (n <= 0 || (size_t)n >= sizeof path) return -1;

    FILE *f = fopen(path, "wb");
    if (!f) {
        fprintf(stderr, "ar_replay: cannot open %s: %s\n", path, strerror(errno));
        return -1;
    }

    fprintf(f, "P6\n%d %d\n255\n", w, h);
    uint8_t row[FPVOS_AR_CANVAS_W * 3];
    const uint32_t bg_r = 18u, bg_g = 22u, bg_b = 28u;

    for (int y = 0; y < h; y++) {
        const uint32_t *src = px + (size_t)y * (size_t)w;
        uint8_t *dst = row;
        for (int x = 0; x < w; x++) {
            const uint32_t c = src[x];
            const uint32_t a = c >> 24;
            if (a == 0u) {
                dst[0] = (uint8_t)bg_r;
                dst[1] = (uint8_t)bg_g;
                dst[2] = (uint8_t)bg_b;
            } else if (a == 255u) {
                dst[0] = (uint8_t)((c >> 16) & 0xffu);
                dst[1] = (uint8_t)((c >> 8) & 0xffu);
                dst[2] = (uint8_t)(c & 0xffu);
            } else {
                const uint32_t inv = 255u - a;
                const uint32_t sr = (c >> 16) & 0xffu;
                const uint32_t sg = (c >> 8) & 0xffu;
                const uint32_t sb = c & 0xffu;
                dst[0] = (uint8_t)((sr * a + bg_r * inv + 127u) / 255u);
                dst[1] = (uint8_t)((sg * a + bg_g * inv + 127u) / 255u);
                dst[2] = (uint8_t)((sb * a + bg_b * inv + 127u) / 255u);
            }
            dst += 3;
        }
        if (fwrite(row, 1u, (size_t)w * 3u, f) != (size_t)w * 3u) {
            fprintf(stderr, "ar_replay: write failed on %s\n", path);
            fclose(f);
            return -1;
        }
    }

    fclose(f);
    return 0;
}

typedef struct {
    uint64_t total_lines;
    uint64_t gyro, accel, flow, att, gps, baro, cmd, gate, frame;
    uint64_t frames_att, frames_north, frames_pos, frames_still;
    uint64_t gate_passes, laps_started, laps_done;
    int      max_gates;
    int      have_t;
    double   t_first, t_last;
    double   laps[256];
    int      n_laps_kept;
    double   best_lap;
    double   sum_lap;
    uint64_t render_frames;
    uint64_t render_us_sum;
    uint32_t render_us_max;
    uint64_t dirty_tiles_sum;
    uint64_t ppm_written;
} replay_stats;

static double pct(uint64_t num, uint64_t den) {
    return den > 0u ? (100.0 * (double)num / (double)den) : 0.0;
}

int main(int argc, char **argv) {
    const char *kar_path = NULL;
    const char *ppm_dir = NULL;
    int every = 30;
    int max_ppm = 20;
    int do_render = 0;
    double fov_deg = 128.0;
    double tilt_deg = 20.0;
    int theme_idx = 0;
    int verbose = 0;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--help") == 0 || strcmp(argv[i], "-h") == 0) {
            usage(argv[0]);
            return 0;
        } else if (strcmp(argv[i], "--verbose") == 0 || strcmp(argv[i], "-v") == 0) {
            verbose = 1;
        } else if (strcmp(argv[i], "--render") == 0) {
            do_render = 1;
        } else if (strcmp(argv[i], "--ppm-dir") == 0 && i + 1 < argc) {
            ppm_dir = argv[++i];
            do_render = 1;
        } else if (strcmp(argv[i], "--every") == 0 && i + 1 < argc) {
            every = atoi(argv[++i]);
            if (every < 1) every = 1;
        } else if (strcmp(argv[i], "--max-ppm") == 0 && i + 1 < argc) {
            max_ppm = atoi(argv[++i]);
            if (max_ppm < 0) max_ppm = 0;
        } else if (strcmp(argv[i], "--fov") == 0 && i + 1 < argc) {
            fov_deg = strtod(argv[++i], NULL);
        } else if (strcmp(argv[i], "--tilt") == 0 && i + 1 < argc) {
            tilt_deg = strtod(argv[++i], NULL);
        } else if (strcmp(argv[i], "--theme") == 0 && i + 1 < argc) {
            theme_idx = atoi(argv[++i]);
        } else if (argv[i][0] == '-') {
            fprintf(stderr, "ar_replay: unknown option '%s'\n", argv[i]);
            usage(argv[0]);
            return 2;
        } else if (!kar_path) {
            kar_path = argv[i];
        } else {
            fprintf(stderr, "ar_replay: unexpected argument '%s'\n", argv[i]);
            usage(argv[0]);
            return 2;
        }
    }

    if (!kar_path) {
        usage(argv[0]);
        return 2;
    }

    if (ppm_dir) {
        if (make_dir(ppm_dir) != 0 && errno != EEXIST) {
            fprintf(stderr, "ar_replay: cannot create directory '%s': %s\n", ppm_dir, strerror(errno));
            return 1;
        }
    }

    FILE *f = fopen(kar_path, "r");
    if (!f) {
        fprintf(stderr, "ar_replay: cannot open '%s': %s\n", kar_path, strerror(errno));
        return 1;
    }

    fpvos_ar_session_cfg cfg;
    fpvos_ar_session_cfg_default(&cfg);
    cfg.pose.tilt_deg = tilt_deg;
    cfg.lens = ar_lens_fisheye_hfov(1920, 1080, fov_deg);

    fpvos_ar_session *sess = calloc(1u, sizeof *sess);
    if (!sess) {
        fprintf(stderr, "ar_replay: out of memory\n");
        fclose(f);
        return 1;
    }
    fpvos_ar_session_init(sess, &cfg);

    fpvos_ar_renderer *ren = NULL;
    fpvos_ar_look look;
    fpvos_ar_look_from_theme(&look, theme_idx);
    if (do_render) {
        ren = calloc(1u, sizeof *ren);
        if (!ren) {
            fprintf(stderr, "ar_replay: out of memory allocating renderer\n");
            free(sess);
            fclose(f);
            return 1;
        }
        fpvos_ar_render_init(ren);
    }

    replay_stats st;
    memset(&st, 0, sizeof st);

    char line[1024];
    while (fgets(line, (int)sizeof line, f)) {
        st.total_lines++;
        switch (line[0]) {
        case 'G': st.gyro++; break;
        case 'U': st.accel++; break;
        case 'D': st.flow++; break;
        case 'A': st.att++; break;
        case 'P': st.gps++; break;
        case 'H': st.baro++; break;
        case 'C': st.cmd++; break;
        case 'K': if (line[1] != 'C') st.gate++; break;
        default: break;
        }

        double frame_t = 0.0;
        const int rc = fpvos_ar_session_play(sess, line, &frame_t);
        if (sess->n_gates > st.max_gates) st.max_gates = sess->n_gates;
        if (rc != 2) continue;

        st.frame++;
        if (!st.have_t) {
            st.t_first = frame_t;
            st.have_t = 1;
        }
        st.t_last = frame_t;

        fpvos_ar_pose pose;
        fpvos_ar_race_text rt;
        fpvos_ar_session_step(sess, frame_t, &pose, &rt);

        if (pose.att)   st.frames_att++;
        if (pose.north) st.frames_north++;
        if (pose.pos)   st.frames_pos++;
        if (pose.still) st.frames_still++;

        for (int i = 0; i < sess->n_events; i++) {
            const fpvos_ar_race_event *ev = &sess->events[i];
            if (ev->kind == FPVOS_AR_EV_PASS) {
                st.gate_passes++;
                if (verbose) {
                    printf("  t=%8.3fs  PASS gate %d\n", ev->t, ev->gate + 1);
                }
            } else if (ev->kind == FPVOS_AR_EV_LAP_START) {
                st.laps_started++;
                if (verbose) {
                    printf("  t=%8.3fs  LAP START (gate %d)\n", ev->t, ev->gate + 1);
                }
            } else if (ev->kind == FPVOS_AR_EV_LAP) {
                st.laps_done++;
                st.sum_lap += ev->lap_s;
                if (st.best_lap <= 0.0 || ev->lap_s < st.best_lap) st.best_lap = ev->lap_s;
                if (st.n_laps_kept < 256) st.laps[st.n_laps_kept++] = ev->lap_s;
                if (verbose) {
                    char tb[24];
                    fpvos_ar_format_time(ev->lap_s, tb, sizeof tb);
                    printf("  t=%8.3fs  LAP %llu: %s%s\n", ev->t,
                           (unsigned long long)st.laps_done, tb, ev->best ? " (BEST)" : "");
                }
            }
        }

        if (ren) {
            fpvos_ar_render_draw(ren, sess, &pose, &rt, frame_t, &look);
            st.render_frames++;
            st.render_us_sum += ren->last_render_us;
            if (ren->last_render_us > st.render_us_max) st.render_us_max = ren->last_render_us;
            st.dirty_tiles_sum += ren->dirty_tiles;

            if (ppm_dir && ((st.frame - 1u) % (uint64_t)every == 0u) &&
                (max_ppm == 0 || st.ppm_written < (uint64_t)max_ppm)) {
                if (write_ppm_snapshot(ppm_dir, st.frame - 1u, ren->px,
                                       FPVOS_AR_CANVAS_W, FPVOS_AR_CANVAS_H) == 0) {
                    st.ppm_written++;
                }
            }
        }
    }

    fclose(f);

    const double dur = st.have_t ? (st.t_last - st.t_first) : 0.0;
    printf("AR .kar Replay Summary: %s\n", kar_path);
    printf("  Lines:        %llu (G=%llu U=%llu D=%llu A=%llu P=%llu H=%llu C=%llu K=%llu F=%llu)\n",
           (unsigned long long)st.total_lines,
           (unsigned long long)st.gyro, (unsigned long long)st.accel,
           (unsigned long long)st.flow, (unsigned long long)st.att,
           (unsigned long long)st.gps,  (unsigned long long)st.baro,
           (unsigned long long)st.cmd,  (unsigned long long)st.gate,
           (unsigned long long)st.frame);
    printf("  Duration:     %.2f s (t=%.3f .. %.3f, %llu frames)\n",
           dur, st.t_first, st.t_last, (unsigned long long)st.frame);
    printf("  Gates:        %d final (%d max)\n", sess->n_gates, st.max_gates);
    printf("  Pose cover:   att=%.1f%% (%llu)  north=%.1f%% (%llu)  pos=%.1f%% (%llu)  still=%.1f%% (%llu)\n",
           pct(st.frames_att, st.frame),   (unsigned long long)st.frames_att,
           pct(st.frames_north, st.frame), (unsigned long long)st.frames_north,
           pct(st.frames_pos, st.frame),   (unsigned long long)st.frames_pos,
           pct(st.frames_still, st.frame), (unsigned long long)st.frames_still);
    printf("  Race:         %llu passes, %llu laps started, %llu laps completed\n",
           (unsigned long long)st.gate_passes,
           (unsigned long long)st.laps_started,
           (unsigned long long)st.laps_done);
    if (st.laps_done > 0u) {
        char best_s[24], avg_s[24];
        fpvos_ar_format_time(st.best_lap, best_s, sizeof best_s);
        fpvos_ar_format_time(st.sum_lap / (double)st.laps_done, avg_s, sizeof avg_s);
        printf("  Best lap:     %s   Avg lap: %s\n", best_s, avg_s);
        printf("  Lap times:   ");
        for (int i = 0; i < st.n_laps_kept; i++) {
            char tb[24];
            fpvos_ar_format_time(st.laps[i], tb, sizeof tb);
            printf(" %s", tb);
        }
        printf("\n");
    } else {
        printf("  Best lap:     -\n");
    }
    if (st.render_frames > 0u) {
        printf("  Renderer:     %llu frames, avg %.1f us (max %u us), avg %.1f dirty tiles\n",
               (unsigned long long)st.render_frames,
               (double)st.render_us_sum / (double)st.render_frames,
               st.render_us_max,
               (double)st.dirty_tiles_sum / (double)st.render_frames);
        if (ppm_dir) {
            printf("  PPM output:   %llu snapshot(s) in %s (960x540 P6)\n",
                   (unsigned long long)st.ppm_written, ppm_dir);
        }
    }

    free(ren);
    free(sess);
    return 0;
}
