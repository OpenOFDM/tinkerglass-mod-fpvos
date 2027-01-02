/*
 * fpvos_ar_imu.c — Air-unit 1000 Hz camera IMU stream & kestrel-air-MSP1 SEI parser (fpvos_ar_imu.h).
 *
 * Parts of this file are ported from kestrel-gnd, the receiver of fpvOS (https://github.com/gehee/kestrel-gnd):
 * motion/imu_stream.cpp, radio/air_imu.cpp, base/fc_answers.cpp.
 * Copyright (C) 2026 gehee and the kestrel-gnd contributors.
 * Those parts are free software under the GNU General Public License, version 3, as published by the Free
 * Software Foundation, and come WITHOUT ANY WARRANTY; see LICENSES/GPL-3.0-only.txt. Changed for this mod
 * since 2027-01-01.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later AND GPL-3.0-only
 */
#include "fpvos_ar_imu.h"

#include <math.h>
#include <string.h>

#define IMU_GAP_US       50000LL
#define IMU_BACK_JUMP_US 1000000LL

static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static uint64_t rd64(const uint8_t *p) {
    uint64_t v = 0u;
    for (int i = 7; i >= 0; i--) v = (v << 8) | p[i];
    return v;
}

static inline const fpvos_ar_imu_entry *ring_at(const fpvos_ar_imu *s, size_t i) {
    return &s->ring[(s->head + i) % FPVOS_AR_IMU_RING];
}

static void clear_locked(fpvos_ar_imu *s) {
    s->head = 0u;
    s->count = 0u;
    s->q = ar_qident();
    s->u[0] = s->u[1] = s->u[2] = 0.0;
    s->n = 0.0;
    s->g2 = 0.0;
    s->still_us = 0;
    s->blk_n = 0;
    s->blk_sq = 0.0;
    s->blk_sum[0] = s->blk_sum[1] = s->blk_sum[2] = 0.0;
}

void fpvos_ar_imu_init(fpvos_ar_imu *s) {
    memset(s, 0, sizeof *s);
    pthread_mutex_init(&s->mu, NULL);
    s->q = ar_qident();
    s->last_rx_ms = -1;
}

void fpvos_ar_imu_destroy(fpvos_ar_imu *s) {
    pthread_mutex_destroy(&s->mu);
}

void fpvos_ar_imu_reset(fpvos_ar_imu *s) {
    pthread_mutex_lock(&s->mu);
    clear_locked(s);
    s->fc_head = s->fc_count = 0u;
    s->raw_n = 0u;
    pthread_mutex_unlock(&s->mu);
}

void fpvos_ar_imu_test_fix_bias(fpvos_ar_imu *s, const double dps[3]) {
    pthread_mutex_lock(&s->mu);
    for (int i = 0; i < 3; i++) s->bias[i] = dps[i] * FPVOS_AR_DEG;
    s->bias_fixed = 1;
    pthread_mutex_unlock(&s->mu);
}

static void add_sample_locked(fpvos_ar_imu *s, int64_t t, const double g[3], const double a[3]) {
    if (!s->bias_fixed) {
        for (int i = 0; i < 3; i++) s->blk_sum[i] += g[i];
        s->blk_sq += g[0] * g[0] + g[1] * g[1] + g[2] * g[2];
        if (++s->blk_n == 250) {
            double m[3] = { s->blk_sum[0] / 250.0, s->blk_sum[1] / 250.0, s->blk_sum[2] / 250.0 };
            double var = s->blk_sq / 250.0 - (m[0] * m[0] + m[1] * m[1] + m[2] * m[2]);
            double sd_dps = sqrt(var > 0.0 ? var : 0.0) / FPVOS_AR_DEG;
            double mean_dps = sqrt(m[0] * m[0] + m[1] * m[1] + m[2] * m[2]) / FPVOS_AR_DEG;
            if (sd_dps < 0.6 && mean_dps < 4.0) {
                const double k = (s->bias[0] == 0.0 && s->bias[1] == 0.0 && s->bias[2] == 0.0) ? 1.0 : 0.2;
                for (int i = 0; i < 3; i++) s->bias[i] += k * (m[i] - s->bias[i]);
            }
            s->blk_n = 0;
            s->blk_sq = 0.0;
            s->blk_sum[0] = s->blk_sum[1] = s->blk_sum[2] = 0.0;
        }
    }

    double u[3] = { g[0] - s->bias[0], g[1] - s->bias[1], g[2] - s->bias[2] };
    double w[3] = { -u[0], u[1], -u[2] };
    double ac[3] = { -a[0], a[1], -a[2] };
    if (s->angle == 180) {
        w[0] = -w[0]; w[1] = -w[1];
        ac[0] = -ac[0]; ac[1] = -ac[1];
    }

    const double wn = sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]) / FPVOS_AR_DEG;
    const double an = sqrt(ac[0] * ac[0] + ac[1] * ac[1] + ac[2] * ac[2]);
    if (wn < 3.0 && fabs(an - 1.0) < 0.04) {
        const int64_t dt = s->count ? t - ring_at(s, s->count - 1u)->t : 0;
        if (s->still_us == 0 || dt <= 0 || dt > IMU_GAP_US) {
            for (int i = 0; i < 3; i++) s->acc_lp[i] = ac[i];
            s->still_us = 1;
        } else {
            double k = (double)dt * 1e-6 / 0.4;
            if (k > 1.0) k = 1.0;
            for (int i = 0; i < 3; i++) s->acc_lp[i] += k * (ac[i] - s->acc_lp[i]);
            s->still_us += dt;
        }
    } else {
        s->still_us = 0;
    }

    if (s->count) {
        const fpvos_ar_imu_entry *last = ring_at(s, s->count - 1u);
        if (t <= last->t) return;
        const int64_t dt = t - last->t;
        if (dt <= IMU_GAP_US) {
            const double dtv = (double)dt * 1e-6;
            double v[3];
            for (int i = 0; i < 3; i++) v[i] = 0.5 * (last->w[i] + w[i]) * dtv;
            s->q = ar_qnorm(ar_qmul(s->q, ar_qexp(v)));
            double m0[9], m1[9];
            ar_qmat(last->q, m0);
            ar_qmat(s->q, m1);
            for (int i = 0; i < 3; i++) {
                const double a0 = m0[i * 3] * last->a[0] + m0[i * 3 + 1] * last->a[1] + m0[i * 3 + 2] * last->a[2];
                const double a1 = m1[i * 3] * ac[0] + m1[i * 3 + 1] * ac[1] + m1[i * 3 + 2] * ac[2];
                s->u[i] += 0.5 * (a0 + a1) * 9.80665 * dtv;
            }
        } else {
            s->gaps++;
        }
    }

    fpvos_ar_imu_entry e;
    e.t = t;
    e.q = s->q;
    s->n += 1.0;
    s->g2 += ac[0] * ac[0] + ac[1] * ac[1] + ac[2] * ac[2];
    for (int i = 0; i < 3; i++) {
        e.w[i] = w[i];
        e.u[i] = s->u[i];
        e.a[i] = ac[i];
    }
    e.n = s->n;
    e.g2 = s->g2;

    if (s->tap && s->raw_n < FPVOS_AR_IMU_RAW_MAX) {
        fpvos_ar_imu_raw *r = &s->raw[s->raw_n++];
        r->t = t;
        for (int i = 0; i < 3; i++) {
            r->w[i] = (float)w[i];
            r->a[i] = (float)ac[i];
        }
    }

    if (s->count < FPVOS_AR_IMU_RING) {
        s->ring[(s->head + s->count) % FPVOS_AR_IMU_RING] = e;
        s->count++;
    } else {
        s->ring[s->head] = e;
        s->head = (s->head + 1u) % FPVOS_AR_IMU_RING;
    }
    s->samples++;
}

static void fc_put_locked(fpvos_ar_imu *s, const fpvos_ar_fc_answer *a) {
    if (s->fc_count < FPVOS_AR_FC_RING) {
        s->fc[(s->fc_head + s->fc_count) % FPVOS_AR_FC_RING] = *a;
        s->fc_count++;
    } else {
        s->fc[s->fc_head] = *a;
        s->fc_head = (s->fc_head + 1u) % FPVOS_AR_FC_RING;
    }
}

int fpvos_ar_imu_feed_sei_nal(fpvos_ar_imu *s, const uint8_t *nal, size_t len, int turned, int64_t rx_ms) {
    if (!s || !nal || len < 5u) return 0;
    const unsigned type = (nal[0] >> 1) & 0x3fu;
    if (type != 39u && type != 40u) return 0;

    uint8_t rb[8192];
    size_t n = 0u, zeros = 0u;
    for (size_t i = 2u; i < len && n < sizeof rb; i++) {
        const uint8_t c = nal[i];
        if (zeros >= 2u && c == 3u) { zeros = 0u; continue; }
        rb[n++] = c;
        zeros = c ? 0u : zeros + 1u;
    }

    int flags = 0;
    const int angle = turned ? 180 : 0;
    for (size_t i = 0u; i + 2u <= n && rb[i] != 0x80u;) {
        unsigned pt = 0u, ps = 0u;
        while (i < n && rb[i] == 0xffu) { pt += 255u; i++; }
        if (i >= n) break;
        pt += rb[i++];
        while (i < n && rb[i] == 0xffu) { ps += 255u; i++; }
        if (i >= n) break;
        ps += rb[i++];
        if (ps > n - i) break;
        const uint8_t *p = rb + i;
        i += ps;
        if (pt != 5u) continue;

        if (ps >= 16u + 26u && !memcmp(p, "kestrel-air-IMU1", 16) && p[16] == 1u) {
            const unsigned cnt = rd16(p + 16u + 20u);
            const double glsb = rd16(p + 16u + 22u) / 10.0;
            const double alsb = rd16(p + 16u + 24u);
            if (glsb <= 0.0 || alsb <= 0.0 || 16u + 26u + cnt * 14u > ps) continue;
            const uint64_t t0 = rd64(p + 16u + 12u);

            pthread_mutex_lock(&s->mu);
            if (s->angle != angle) {
                s->angle = angle;
                clear_locked(s);
            }
            s->messages++;
            s->last_rx_ms = rx_ms;
            for (unsigned k = 0u; k < cnt; k++) {
                const uint8_t *sp = p + 16u + 26u + k * 14u;
                const int64_t t = (int64_t)t0 + (int64_t)rd16(sp);
                if (s->count && t < ring_at(s, s->count - 1u)->t - IMU_BACK_JUMP_US) {
                    clear_locked(s);
                    s->resets++;
                }
                double g[3], a[3];
                for (int j = 0; j < 3; j++) {
                    g[j] = (double)(int16_t)rd16(sp + 2u + 2u * (size_t)j) / glsb * FPVOS_AR_DEG;
                    a[j] = (double)(int16_t)rd16(sp + 8u + 2u * (size_t)j) / alsb;
                }
                add_sample_locked(s, t, g, a);
            }
            pthread_mutex_unlock(&s->mu);
            flags |= 1;
        } else if (ps >= 16u + 13u && !memcmp(p, "kestrel-air-MSP1", 16) && p[16] == 1u) {
            const int64_t pts = (int64_t)rd64(p + 16u + 4u);
            const unsigned cnt = p[16u + 12u];
            size_t o = 16u + 13u;
            pthread_mutex_lock(&s->mu);
            for (unsigned k = 0u; k < cnt && o + 7u <= ps; k++) {
                fpvos_ar_fc_answer a;
                const int32_t dt = (int32_t)((uint32_t)p[o] | ((uint32_t)p[o + 1u] << 8) |
                                             ((uint32_t)p[o + 2u] << 16) | ((uint32_t)p[o + 3u] << 24));
                a.t_us = pts + (int64_t)dt;
                a.cmd = rd16(p + o + 4u);
                a.n = p[o + 6u];
                o += 7u;
                if (o + a.n > ps || a.n > sizeof a.p) break;
                memcpy(a.p, p + o, a.n);
                o += a.n;
                fc_put_locked(s, &a);
            }
            pthread_mutex_unlock(&s->mu);
            flags |= 2;
        }
    }
    return flags;
}

int fpvos_ar_imu_feed_picture(fpvos_ar_imu *s, const uint8_t *d, size_t len, int turned, int64_t rx_ms) {
    if (!s || !d || len < 5u) return 0;
    int flags = 0;
    size_t end = len;
    for (size_t i = len; i >= 5u; i--) {
        const size_t at = i - 5u;
        if (d[at] || d[at + 1u] || d[at + 2u] != 1u) continue;
        const unsigned type = (d[at + 3u] >> 1) & 0x3fu;
        if (type < 32u) break; /* slice: past trailing SEIs */
        if (type == 39u || type == 40u) {
            flags |= fpvos_ar_imu_feed_sei_nal(s, d + at + 3u, end - at - 3u, turned, rx_ms);
        }
        end = at;
    }
    return flags;
}

int fpvos_ar_imu_orientation_at(fpvos_ar_imu *s, int64_t t, fpvos_ar_quat *out) {
    pthread_mutex_lock(&s->mu);
    if (s->count < 2u) { pthread_mutex_unlock(&s->mu); return 0; }
    const fpvos_ar_imu_entry *first = ring_at(s, 0u);
    const fpvos_ar_imu_entry *last = ring_at(s, s->count - 1u);
    if (t < first->t) { pthread_mutex_unlock(&s->mu); return 0; }
    if (t >= last->t) {
        const int64_t d = t - last->t;
        if (d > 15000) { pthread_mutex_unlock(&s->mu); return 0; }
        double v[3] = { last->w[0] * (double)d * 1e-6, last->w[1] * (double)d * 1e-6, last->w[2] * (double)d * 1e-6 };
        *out = ar_qnorm(ar_qmul(last->q, ar_qexp(v)));
        pthread_mutex_unlock(&s->mu);
        return 1;
    }
    size_t lo = 0u, hi = s->count - 1u;
    while (hi - lo > 1u) {
        const size_t mid = (lo + hi) / 2u;
        if (ring_at(s, mid)->t <= t) lo = mid; else hi = mid;
    }
    const fpvos_ar_imu_entry *a = ring_at(s, lo);
    const fpvos_ar_imu_entry *b = ring_at(s, hi);
    if (b->t - a->t > IMU_GAP_US) { pthread_mutex_unlock(&s->mu); return 0; }
    const double f = (double)(t - a->t) / (double)(b->t - a->t);
    *out = ar_qslerp(a->q, b->q, f);
    pthread_mutex_unlock(&s->mu);
    return 1;
}

int fpvos_ar_imu_velocity_at(fpvos_ar_imu *s, int64_t t, double u[3], double *samples, double *sum_g2) {
    pthread_mutex_lock(&s->mu);
    if (s->count < 2u) { pthread_mutex_unlock(&s->mu); return 0; }
    const fpvos_ar_imu_entry *first = ring_at(s, 0u);
    const fpvos_ar_imu_entry *last = ring_at(s, s->count - 1u);
    if (t < first->t) { pthread_mutex_unlock(&s->mu); return 0; }
    if (t >= last->t) {
        const int64_t d = t - last->t;
        if (d > 15000) { pthread_mutex_unlock(&s->mu); return 0; }
        double m[9];
        ar_qmat(last->q, m);
        for (int i = 0; i < 3; i++)
            u[i] = last->u[i] + (m[i * 3] * last->a[0] + m[i * 3 + 1] * last->a[1] + m[i * 3 + 2] * last->a[2]) * 9.80665 * (double)d * 1e-6;
        *samples = last->n;
        *sum_g2 = last->g2;
        pthread_mutex_unlock(&s->mu);
        return 1;
    }
    size_t lo = 0u, hi = s->count - 1u;
    while (hi - lo > 1u) {
        const size_t mid = (lo + hi) / 2u;
        if (ring_at(s, mid)->t <= t) lo = mid; else hi = mid;
    }
    const fpvos_ar_imu_entry *a = ring_at(s, lo);
    const fpvos_ar_imu_entry *b = ring_at(s, hi);
    if (b->t - a->t > IMU_GAP_US) { pthread_mutex_unlock(&s->mu); return 0; }
    const double f = (double)(t - a->t) / (double)(b->t - a->t);
    for (int i = 0; i < 3; i++) u[i] = a->u[i] + (b->u[i] - a->u[i]) * f;
    *samples = a->n;
    *sum_g2 = a->g2;
    pthread_mutex_unlock(&s->mu);
    return 1;
}

int fpvos_ar_imu_resting_down(fpvos_ar_imu *s, double down[3]) {
    pthread_mutex_lock(&s->mu);
    if (s->still_us < 500000) { pthread_mutex_unlock(&s->mu); return 0; }
    const double n = sqrt(s->acc_lp[0] * s->acc_lp[0] + s->acc_lp[1] * s->acc_lp[1] + s->acc_lp[2] * s->acc_lp[2]);
    if (n < 0.5) { pthread_mutex_unlock(&s->mu); return 0; }
    for (int i = 0; i < 3; i++) down[i] = -s->acc_lp[i] / n;
    pthread_mutex_unlock(&s->mu);
    return 1;
}

int64_t fpvos_ar_imu_extend_stamp(fpvos_ar_imu *s, uint32_t cap32) {
    pthread_mutex_lock(&s->mu);
    if (!s->count) { pthread_mutex_unlock(&s->mu); return (int64_t)cap32; }
    const int64_t ref = ring_at(s, s->count - 1u)->t;
    pthread_mutex_unlock(&s->mu);
    const int32_t d = (int32_t)(cap32 - (uint32_t)ref);
    return ref + (int64_t)d;
}

uint64_t fpvos_ar_imu_resets(fpvos_ar_imu *s) {
    pthread_mutex_lock(&s->mu);
    const uint64_t r = s->resets;
    pthread_mutex_unlock(&s->mu);
    return r;
}

uint64_t fpvos_ar_imu_messages(fpvos_ar_imu *s) {
    pthread_mutex_lock(&s->mu);
    const uint64_t n = s->messages;
    pthread_mutex_unlock(&s->mu);
    return n;
}

void fpvos_ar_imu_raw_tap(fpvos_ar_imu *s, int on) {
    pthread_mutex_lock(&s->mu);
    s->tap = on ? 1 : 0;
    if (!s->tap) s->raw_n = 0u;
    pthread_mutex_unlock(&s->mu);
}

size_t fpvos_ar_imu_take_raw(fpvos_ar_imu *s, fpvos_ar_imu_raw *out, size_t cap) {
    pthread_mutex_lock(&s->mu);
    const size_t take = s->raw_n < cap ? s->raw_n : cap;
    if (take) {
        memcpy(out, s->raw, take * sizeof *out);
        if (take < s->raw_n) memmove(s->raw, s->raw + take, (s->raw_n - take) * sizeof *out);
        s->raw_n -= take;
    }
    pthread_mutex_unlock(&s->mu);
    return take;
}

size_t fpvos_ar_imu_take_fc(fpvos_ar_imu *s, fpvos_ar_fc_answer *out, size_t cap) {
    pthread_mutex_lock(&s->mu);
    const size_t take = s->fc_count < cap ? s->fc_count : cap;
    for (size_t i = 0u; i < take; i++) {
        out[i] = s->fc[(s->fc_head + i) % FPVOS_AR_FC_RING];
    }
    s->fc_head = (s->fc_head + take) % FPVOS_AR_FC_RING;
    s->fc_count -= take;
    pthread_mutex_unlock(&s->mu);
    return take;
}
