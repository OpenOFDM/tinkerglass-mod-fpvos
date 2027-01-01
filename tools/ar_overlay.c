/*
 * ar_overlay.c — Host/CLI tool to composite .kar AR race gates onto DVR MP4 videos.
 *
 * Reads a recorded .kar flight log and decodes an input video via an ffmpeg pipe,
 * steps fpvos_ar_session in lockstep with each decoded video frame timestamp,
 * renders the 960x540 AR canvas via fpvos_ar_render_draw(), alpha-blends it over
 * the video frame (fast 2x path for 1920x1080), and pipes the composited frames
 * to an ffmpeg H.264 encoder (preserving the input audio stream if present).
 *
 * Zero external C library dependencies; requires only an ffmpeg binary at runtime.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later AND GPL-3.0-only
 */
#if !defined(_WIN32) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif

#include "fpvos_ar_render.h"
#include "fpvos_ar_session.h"

#include <errno.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef _WIN32
#define ar_popen(cmd, mode) _popen((cmd), (mode))
#define ar_pclose(fp)       _pclose(fp)
#define AR_POPEN_READ       "rb"
#define AR_POPEN_WRITE      "wb"
#else
#define ar_popen(cmd, mode) popen((cmd), (mode))
#define ar_pclose(fp)       pclose(fp)
#define AR_POPEN_READ       "r"
#define AR_POPEN_WRITE      "w"
#endif

static void usage(const char *prog) {
    fprintf(stderr,
            "Usage: %s --kar <file.kar> --video <in.mp4> --out <out.mp4> [options]\n"
            "\n"
            "Required:\n"
            "  --kar <file.kar>    Recorded .kar AR session file\n"
            "  --video <in.mp4>    Input DVR MP4/MKV/H265 video\n"
            "  --out <out.mp4>     Output MP4 with AR gates composited\n"
            "\n"
            "Options:\n"
            "  --width <W>         Output/processing width in pixels (default: 1920)\n"
            "  --height <H>        Output/processing height in pixels (default: 1080)\n"
            "  --fps <F>           Video frame rate in fps (default: 60.0)\n"
            "  --offset <sec>      Time offset between .kar start and video start (default: 0.0)\n"
            "  --fov <deg>         Horizontal camera FOV in degrees (default: 135)\n"
            "  --tilt <deg>        Initial camera uptilt in degrees (default: 15)\n"
            "  --theme <0..4>      AR color theme index (default: 0)\n"
            "  --ffmpeg <path>     Path to ffmpeg executable (default: ffmpeg)\n"
            "  --help, -h          Show this help message\n",
            prog);
}

/* Quote a shell argument safely for popen(). Returns 0 on success, -1 on overflow. */
static int shell_quote(char *dst, size_t cap, const char *src) {
    size_t pos = 0u;
#ifdef _WIN32
    if (pos + 1u >= cap) return -1;
    dst[pos++] = '"';
    for (const char *p = src; *p; p++) {
        if (*p == '"') {
            if (pos + 2u >= cap) return -1;
            dst[pos++] = '\\';
            dst[pos++] = '"';
        } else {
            if (pos + 1u >= cap) return -1;
            dst[pos++] = *p;
        }
    }
    if (pos + 2u >= cap) return -1;
    dst[pos++] = '"';
    dst[pos] = '\0';
#else
    if (pos + 1u >= cap) return -1;
    dst[pos++] = '\'';
    for (const char *p = src; *p; p++) {
        if (*p == '\'') {
            if (pos + 4u >= cap) return -1;
            dst[pos++] = '\'';
            dst[pos++] = '\\';
            dst[pos++] = '\'';
            dst[pos++] = '\'';
        } else {
            if (pos + 1u >= cap) return -1;
            dst[pos++] = *p;
        }
    }
    if (pos + 2u >= cap) return -1;
    dst[pos++] = '\'';
    dst[pos] = '\0';
#endif
    return 0;
}

typedef struct {
    double t;
    size_t off;
} kar_rec;

typedef struct {
    char    *buf;
    size_t   buf_len;
    size_t   buf_cap;
    kar_rec *recs;
    size_t   n_recs;
    size_t   recs_cap;
    int      have_t0;
    double   t0;
} kar_timeline;

static void kar_timeline_free(kar_timeline *tl) {
    free(tl->buf);
    free(tl->recs);
    memset(tl, 0, sizeof *tl);
}

/* Extract timestamp from a .kar line if it carries one. Returns 1 if found, 0 otherwise. */
static int kar_line_timestamp(const char *line, double *out_t, int *is_frame) {
    double t = 0.0, t2 = 0.0;
    *is_frame = 0;
    switch (line[0]) {
    case 'F':
        if (sscanf(line + 1, "%lf", &t) == 1) {
            *out_t = t;
            *is_frame = 1;
            return 1;
        }
        return 0;
    case 'D':
        if (sscanf(line + 1, "%lf %lf", &t, &t2) == 2) {
            *out_t = t2;
            return 1;
        }
        return 0;
    case 'K':
        if (line[1] == 'C' && sscanf(line + 2, "%lf", &t) == 1) {
            *out_t = t;
            return 1;
        }
        return 0;
    case 'G':
    case 'U':
    case 'Z':
    case 'A':
    case 'P':
    case 'H':
    case 'R':
    case 'M':
    case 'C':
    case 'S':
        if (sscanf(line + 1, "%lf", &t) == 1) {
            *out_t = t;
            return 1;
        }
        return 0;
    default:
        return 0;
    }
}

static int kar_timeline_load(kar_timeline *tl, const char *path) {
    memset(tl, 0, sizeof *tl);

    FILE *f = fopen(path, "r");
    if (!f) {
        fprintf(stderr, "ar_overlay: cannot open '%s': %s\n", path, strerror(errno));
        return -1;
    }

    int have_any_t = 0;
    double any_t0 = 0.0;
    double last_t = -1e30;

    char line[1024];
    while (fgets(line, (int)sizeof line, f)) {
        const size_t len = strlen(line);
        if (len == 0u) continue;

        double rec_t = last_t;
        int is_frame = 0;
        if (kar_line_timestamp(line, &rec_t, &is_frame)) {
            if (!have_any_t) {
                any_t0 = rec_t;
                have_any_t = 1;
            }
            if (is_frame && !tl->have_t0) {
                tl->t0 = rec_t;
                tl->have_t0 = 1;
            }
            last_t = rec_t;
        }

        if (tl->buf_len + len + 1u > tl->buf_cap) {
            size_t new_cap = tl->buf_cap ? tl->buf_cap * 2u : 65536u;
            while (new_cap < tl->buf_len + len + 1u) new_cap *= 2u;
            char *nb = realloc(tl->buf, new_cap);
            if (!nb) {
                fprintf(stderr, "ar_overlay: out of memory reading '%s'\n", path);
                fclose(f);
                kar_timeline_free(tl);
                return -1;
            }
            tl->buf = nb;
            tl->buf_cap = new_cap;
        }

        if (tl->n_recs == tl->recs_cap) {
            size_t new_cap = tl->recs_cap ? tl->recs_cap * 2u : 4096u;
            kar_rec *nr = realloc(tl->recs, new_cap * sizeof *nr);
            if (!nr) {
                fprintf(stderr, "ar_overlay: out of memory indexing '%s'\n", path);
                fclose(f);
                kar_timeline_free(tl);
                return -1;
            }
            tl->recs = nr;
            tl->recs_cap = new_cap;
        }

        const size_t off = tl->buf_len;
        memcpy(tl->buf + off, line, len + 1u);
        tl->buf_len += len + 1u;

        tl->recs[tl->n_recs].t = rec_t;
        tl->recs[tl->n_recs].off = off;
        tl->n_recs++;
    }

    fclose(f);

    if (!tl->have_t0 && have_any_t) {
        tl->t0 = any_t0;
        tl->have_t0 = 1;
    }
    return 0;
}

/* Blend one straight-alpha ARGB8888 pixel over an RGBA8888 destination pixel. */
static inline void blend_rgba_px(uint8_t *dst, uint32_t sr, uint32_t sg, uint32_t sb,
                                 uint32_t a, uint32_t inv) {
    dst[0] = (uint8_t)((sr * a + (uint32_t)dst[0] * inv + 127u) / 255u);
    dst[1] = (uint8_t)((sg * a + (uint32_t)dst[1] * inv + 127u) / 255u);
    dst[2] = (uint8_t)((sb * a + (uint32_t)dst[2] * inv + 127u) / 255u);
}

/* Fast 2x upsample + alpha blend from 960x540 ARGB8888 canvas onto 1920x1080 RGBA8888 frame. */
static void composite_ar_1080p(uint8_t *frame_rgba, const uint32_t *ar_px) {
    const size_t row_bytes = 1920u * 4u;
    for (int sy = 0; sy < FPVOS_AR_CANVAS_H; sy++) {
        const uint32_t *src = ar_px + (size_t)sy * FPVOS_AR_CANVAS_W;
        uint8_t *row0 = frame_rgba + (size_t)(sy * 2) * row_bytes;
        uint8_t *row1 = row0 + row_bytes;
        for (int sx = 0; sx < FPVOS_AR_CANVAS_W; sx++) {
            const uint32_t c = src[sx];
            const uint32_t a = c >> 24;
            if (a == 0u) continue;

            const uint32_t sr = (c >> 16) & 0xffu;
            const uint32_t sg = (c >> 8) & 0xffu;
            const uint32_t sb = c & 0xffu;
            const size_t dx = (size_t)sx * 8u;
            uint8_t *p00 = row0 + dx;
            uint8_t *p01 = p00 + 4;
            uint8_t *p10 = row1 + dx;
            uint8_t *p11 = p10 + 4;

            if (a == 255u) {
                p00[0] = p01[0] = p10[0] = p11[0] = (uint8_t)sr;
                p00[1] = p01[1] = p10[1] = p11[1] = (uint8_t)sg;
                p00[2] = p01[2] = p10[2] = p11[2] = (uint8_t)sb;
                p00[3] = p01[3] = p10[3] = p11[3] = 255u;
            } else {
                const uint32_t inv = 255u - a;
                blend_rgba_px(p00, sr, sg, sb, a, inv);
                blend_rgba_px(p01, sr, sg, sb, a, inv);
                blend_rgba_px(p10, sr, sg, sb, a, inv);
                blend_rgba_px(p11, sr, sg, sb, a, inv);
            }
        }
    }
}

/* General nearest-neighbor scaled alpha blend from 960x540 ARGB8888 onto WxH RGBA8888 frame. */
static void composite_ar_scaled(uint8_t *frame_rgba, int w, int h,
                                const uint32_t *ar_px, const int *x_map) {
    const size_t row_bytes = (size_t)w * 4u;
    for (int y = 0; y < h; y++) {
        const int sy = (int)((uint64_t)y * (uint64_t)FPVOS_AR_CANVAS_H / (uint64_t)h);
        const uint32_t *src = ar_px + (size_t)sy * FPVOS_AR_CANVAS_W;
        uint8_t *dst = frame_rgba + (size_t)y * row_bytes;
        for (int x = 0; x < w; x++) {
            const uint32_t c = src[x_map[x]];
            const uint32_t a = c >> 24;
            if (a == 0u) continue;

            const uint32_t sr = (c >> 16) & 0xffu;
            const uint32_t sg = (c >> 8) & 0xffu;
            const uint32_t sb = c & 0xffu;
            uint8_t *p = dst + (size_t)x * 4u;
            if (a == 255u) {
                p[0] = (uint8_t)sr;
                p[1] = (uint8_t)sg;
                p[2] = (uint8_t)sb;
                p[3] = 255u;
            } else {
                blend_rgba_px(p, sr, sg, sb, a, 255u - a);
            }
        }
    }
}

/* Read exactly n bytes from fp. Returns 1 on full read, 0 on clean EOF, -1 on error/truncation. */
static int read_frame_exact(FILE *fp, uint8_t *buf, size_t n) {
    size_t got = 0u;
    while (got < n) {
        const size_t r = fread(buf + got, 1u, n - got, fp);
        if (r == 0u) {
            if (got == 0u && feof(fp)) return 0;
            return -1;
        }
        got += r;
    }
    return 1;
}

static int write_frame_exact(FILE *fp, const uint8_t *buf, size_t n) {
    size_t sent = 0u;
    while (sent < n) {
        const size_t w = fwrite(buf + sent, 1u, n - sent, fp);
        if (w == 0u) return -1;
        sent += w;
    }
    return 0;
}

int main(int argc, char **argv) {
    const char *kar_path = NULL;
    const char *video_path = NULL;
    const char *out_path = NULL;
    const char *ffmpeg_bin = "ffmpeg";
    int width = 1920;
    int height = 1080;
    double fps = 60.0;
    double offset_s = 0.0;
    double fov_deg = 135.0;
    double tilt_deg = 15.0;
    int theme_idx = 0;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--help") == 0 || strcmp(argv[i], "-h") == 0) {
            usage(argv[0]);
            return 0;
        } else if (strcmp(argv[i], "--kar") == 0 && i + 1 < argc) {
            kar_path = argv[++i];
        } else if (strcmp(argv[i], "--video") == 0 && i + 1 < argc) {
            video_path = argv[++i];
        } else if (strcmp(argv[i], "--out") == 0 && i + 1 < argc) {
            out_path = argv[++i];
        } else if (strcmp(argv[i], "--width") == 0 && i + 1 < argc) {
            width = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--height") == 0 && i + 1 < argc) {
            height = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--fps") == 0 && i + 1 < argc) {
            fps = strtod(argv[++i], NULL);
        } else if (strcmp(argv[i], "--offset") == 0 && i + 1 < argc) {
            offset_s = strtod(argv[++i], NULL);
        } else if (strcmp(argv[i], "--fov") == 0 && i + 1 < argc) {
            fov_deg = strtod(argv[++i], NULL);
        } else if (strcmp(argv[i], "--tilt") == 0 && i + 1 < argc) {
            tilt_deg = strtod(argv[++i], NULL);
        } else if (strcmp(argv[i], "--theme") == 0 && i + 1 < argc) {
            theme_idx = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--ffmpeg") == 0 && i + 1 < argc) {
            ffmpeg_bin = argv[++i];
        } else {
            fprintf(stderr, "ar_overlay: unknown or incomplete option '%s'\n", argv[i]);
            usage(argv[0]);
            return 2;
        }
    }

    if (!kar_path || !video_path || !out_path) {
        fprintf(stderr, "ar_overlay: --kar, --video, and --out are required\n");
        usage(argv[0]);
        return 2;
    }
    if (width <= 0 || height <= 0 || width > 7680 || height > 4320) {
        fprintf(stderr, "ar_overlay: invalid dimensions %dx%d\n", width, height);
        return 2;
    }
    if (!isfinite(fps) || fps <= 0.0 || fps > 1000.0) {
        fprintf(stderr, "ar_overlay: invalid fps %.3f\n", fps);
        return 2;
    }
    if (!isfinite(fov_deg) || fov_deg <= 1.0 || fov_deg >= 179.0) {
        fprintf(stderr, "ar_overlay: invalid fov %.2f\n", fov_deg);
        return 2;
    }
    if (theme_idx < 0 || theme_idx > 4) {
        fprintf(stderr, "ar_overlay: theme must be in 0..4 (got %d)\n", theme_idx);
        return 2;
    }

    kar_timeline tl;
    if (kar_timeline_load(&tl, kar_path) != 0) {
        return 1;
    }

    char q_ffmpeg[1024], q_video[2048], q_out[2048];
    if (shell_quote(q_ffmpeg, sizeof q_ffmpeg, ffmpeg_bin) != 0 ||
        shell_quote(q_video, sizeof q_video, video_path) != 0 ||
        shell_quote(q_out, sizeof q_out, out_path) != 0) {
        fprintf(stderr, "ar_overlay: command path too long\n");
        kar_timeline_free(&tl);
        return 1;
    }

    char read_cmd[4096];
    char write_cmd[6144];
    int n_r = snprintf(read_cmd, sizeof read_cmd,
                       "%s -v error -i %s -vf scale=%d:%d -pix_fmt rgba -f rawvideo -",
                       q_ffmpeg, q_video, width, height);
    int n_w = snprintf(write_cmd, sizeof write_cmd,
                       "%s -v error -y -f rawvideo -pix_fmt rgba -s %dx%d -r %.6g -i - "
                       "-i %s -map 0:v -map 1:a? -c:v libx264 -preset fast -crf 18 "
                       "-pix_fmt yuv420p -c:a copy %s",
                       q_ffmpeg, width, height, fps, q_video, q_out);
    if (n_r <= 0 || (size_t)n_r >= sizeof read_cmd ||
        n_w <= 0 || (size_t)n_w >= sizeof write_cmd) {
        fprintf(stderr, "ar_overlay: ffmpeg command line too long\n");
        kar_timeline_free(&tl);
        return 1;
    }

    const size_t frame_bytes = (size_t)width * (size_t)height * 4u;
    uint8_t *frame_buf = malloc(frame_bytes);
    int *x_map = NULL;
    if (width != 1920 || height != 1080) {
        x_map = malloc((size_t)width * sizeof *x_map);
        if (x_map) {
            for (int x = 0; x < width; x++) {
                x_map[x] = (int)((uint64_t)x * (uint64_t)FPVOS_AR_CANVAS_W / (uint64_t)width);
            }
        }
    }

    fpvos_ar_session *sess = calloc(1u, sizeof *sess);
    fpvos_ar_renderer *ren = calloc(1u, sizeof *ren);
    if (!frame_buf || (!x_map && (width != 1920 || height != 1080)) || !sess || !ren) {
        fprintf(stderr, "ar_overlay: out of memory\n");
        free(frame_buf);
        free(x_map);
        free(sess);
        free(ren);
        kar_timeline_free(&tl);
        return 1;
    }

    fpvos_ar_session_cfg cfg;
    fpvos_ar_session_cfg_default(&cfg);
    cfg.pose.tilt_deg = tilt_deg;
    cfg.lens = ar_lens_fisheye_hfov(1920, 1080, fov_deg);
    fpvos_ar_session_init(sess, &cfg);

    fpvos_ar_render_init(ren);
    fpvos_ar_look look;
    fpvos_ar_look_from_theme(&look, theme_idx);

    FILE *reader = ar_popen(read_cmd, AR_POPEN_READ);
    if (!reader) {
        fprintf(stderr, "ar_overlay: failed to spawn ffmpeg reader: %s\n", strerror(errno));
        free(frame_buf);
        free(x_map);
        free(sess);
        free(ren);
        kar_timeline_free(&tl);
        return 1;
    }

    FILE *writer = ar_popen(write_cmd, AR_POPEN_WRITE);
    if (!writer) {
        fprintf(stderr, "ar_overlay: failed to spawn ffmpeg writer: %s\n", strerror(errno));
        ar_pclose(reader);
        free(frame_buf);
        free(x_map);
        free(sess);
        free(ren);
        kar_timeline_free(&tl);
        return 1;
    }

    size_t rec_idx = 0u;
    uint64_t frames_done = 0u;
    uint64_t gate_passes = 0u;
    uint64_t laps_done = 0u;
    double best_lap = 0.0;
    int max_gates = 0;
    int io_err = 0;

    for (;;) {
        const int rrc = read_frame_exact(reader, frame_buf, frame_bytes);
        if (rrc == 0) break;
        if (rrc < 0) {
            fprintf(stderr, "ar_overlay: unexpected EOF/read error on video pipe at frame %llu\n",
                    (unsigned long long)frames_done);
            io_err = 1;
            break;
        }

        const double t = tl.t0 + (double)frames_done / fps + offset_s;
        while (rec_idx < tl.n_recs && tl.recs[rec_idx].t <= t) {
            fpvos_ar_session_play(sess, tl.buf + tl.recs[rec_idx].off, NULL);
            if (sess->n_gates > max_gates) max_gates = sess->n_gates;
            rec_idx++;
        }

        fpvos_ar_pose pose;
        fpvos_ar_race_text rt;
        fpvos_ar_session_step(sess, t, &pose, &rt);

        for (int i = 0; i < sess->n_events; i++) {
            const fpvos_ar_race_event *ev = &sess->events[i];
            if (ev->kind == FPVOS_AR_EV_PASS) {
                gate_passes++;
            } else if (ev->kind == FPVOS_AR_EV_LAP) {
                laps_done++;
                if (best_lap <= 0.0 || ev->lap_s < best_lap) best_lap = ev->lap_s;
            }
        }

        fpvos_ar_render_draw(ren, sess, &pose, &rt, t, &look);

        if (width == 1920 && height == 1080) {
            composite_ar_1080p(frame_buf, ren->px);
        } else {
            composite_ar_scaled(frame_buf, width, height, ren->px, x_map);
        }

        if (write_frame_exact(writer, frame_buf, frame_bytes) != 0) {
            fprintf(stderr, "ar_overlay: write error on ffmpeg encoder pipe at frame %llu\n",
                    (unsigned long long)frames_done);
            io_err = 1;
            break;
        }

        frames_done++;
        if (frames_done % 60u == 0u) {
            fprintf(stderr, "ar_overlay: %llu frames (%.1fs, gates=%d, laps=%llu)\n",
                    (unsigned long long)frames_done,
                    (double)frames_done / fps,
                    sess->n_gates,
                    (unsigned long long)laps_done);
        }
    }

    const int r_status = ar_pclose(reader);
    const int w_status = ar_pclose(writer);

    printf("AR Overlay Summary:\n");
    printf("  KAR input:    %s (%zu records)\n", kar_path, tl.n_recs);
    printf("  Video input:  %s (%dx%d @ %.3g fps)\n", video_path, width, height, fps);
    printf("  Output:       %s\n", out_path);
    printf("  Frames:       %llu (%.2f s)\n",
           (unsigned long long)frames_done, (double)frames_done / fps);
    printf("  Gates:        %d final (%d max)\n", sess->n_gates, max_gates);
    printf("  Race:         %llu passes, %llu laps completed\n",
           (unsigned long long)gate_passes, (unsigned long long)laps_done);
    if (laps_done > 0u) {
        char best_s[24];
        fpvos_ar_format_time(best_lap, best_s, sizeof best_s);
        printf("  Best lap:     %s\n", best_s);
    } else {
        printf("  Best lap:     -\n");
    }

    free(frame_buf);
    free(x_map);
    free(sess);
    free(ren);
    kar_timeline_free(&tl);

    if (io_err || r_status != 0 || w_status != 0) {
        if (r_status != 0) {
            fprintf(stderr, "ar_overlay: ffmpeg reader exited with status %d\n", r_status);
        }
        if (w_status != 0) {
            fprintf(stderr, "ar_overlay: ffmpeg writer exited with status %d\n", w_status);
        }
        return 1;
    }
    return 0;
}
