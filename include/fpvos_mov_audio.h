/*
 * fpvos_mov_audio.h — append an 8 kHz mono 16-bit LE PCM (sowt) audio track to a finished DJI .MOV file.
 *
 * DJI's RecordManager writes [ftyp][wide][free][mdat][moov] with moov at the very end of the file.
 * Without moving a single byte of the video mdat or rewriting video chunk offsets:
 *   1. Append a new mdat box carrying the raw 16-bit LE PCM bytes at file_end.
 *   2. Copy all child boxes of the existing moov (updating mvhd.next_track_ID) and append an audio trak
 *      (hdlr "soun", stsd "sowt", co64 pointing to the appended PCM data).
 *   3. Append the new moov box and fdatasync().
 *   4. Overwrite the old moov's 4-byte type at moov_off+4 with "free" and fdatasync().
 *
 * If power fails during steps 1-3, the original moov is untouched and the video remains playable.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_MOV_AUDIO_H
#define FPVOS_MOV_AUDIO_H

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <unistd.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t *p;
    size_t   len, cap;
    int      bad;
} fpvos_mov_buf;

static inline uint32_t fpvos_mov_be32(const uint8_t *p) {
    return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
}

static inline void fpvos_mov_put32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);  p[3] = (uint8_t)v;
}

static inline void fpvos_mov_bput(fpvos_mov_buf *b, const void *src, size_t n) {
    if (b->bad || !n) return;
    if (b->len + n > b->cap) {
        size_t cap = b->cap ? b->cap : 4096u;
        while (cap < b->len + n) cap *= 2u;
        uint8_t *q = (uint8_t *)realloc(b->p, cap);
        if (!q) { b->bad = 1; return; }
        b->p = q;
        b->cap = cap;
    }
    if (src) memcpy(b->p + b->len, src, n);
    else memset(b->p + b->len, 0, n);
    b->len += n;
}

static inline void fpvos_mov_u8(fpvos_mov_buf *b, unsigned v) { uint8_t x = (uint8_t)v; fpvos_mov_bput(b, &x, 1u); }
static inline void fpvos_mov_u16(fpvos_mov_buf *b, unsigned v) { fpvos_mov_u8(b, v >> 8); fpvos_mov_u8(b, v); }
static inline void fpvos_mov_u32(fpvos_mov_buf *b, uint32_t v) { fpvos_mov_u16(b, v >> 16); fpvos_mov_u16(b, v & 0xffffu); }
static inline void fpvos_mov_u64(fpvos_mov_buf *b, uint64_t v) { fpvos_mov_u32(b, (uint32_t)(v >> 32)); fpvos_mov_u32(b, (uint32_t)v); }
static inline void fpvos_mov_zero(fpvos_mov_buf *b, size_t n) { fpvos_mov_bput(b, NULL, n); }

static inline size_t fpvos_mov_box(fpvos_mov_buf *b, const char *type) {
    const size_t at = b->len;
    fpvos_mov_u32(b, 0u);
    fpvos_mov_bput(b, type, 4u);
    return at;
}

static inline size_t fpvos_mov_full(fpvos_mov_buf *b, const char *type, unsigned ver, uint32_t flags) {
    const size_t at = fpvos_mov_box(b, type);
    fpvos_mov_u32(b, ((uint32_t)ver << 24) | flags);
    return at;
}

static inline void fpvos_mov_end(fpvos_mov_buf *b, size_t at) {
    if (!b->bad) fpvos_mov_put32(b->p + at, (uint32_t)(b->len - at));
}

static inline int fpvos_mov_rd(int fd, uint64_t off, void *buf, size_t n) {
    uint8_t *p = (uint8_t *)buf;
    while (n) {
        const ssize_t r = pread(fd, p, n, (off_t)off);
        if (r <= 0) return -1;
        p += r; off += (uint64_t)r; n -= (size_t)r;
    }
    return 0;
}

static inline int fpvos_mov_wr(int fd, uint64_t off, const void *buf, size_t n) {
    const uint8_t *p = (const uint8_t *)buf;
    while (n) {
        const ssize_t w = pwrite(fd, p, n, (off_t)off);
        if (w <= 0) return -1;
        p += w; off += (uint64_t)w; n -= (size_t)w;
    }
    return 0;
}

/* Returns 1 if fd is a finished MOV/MP4 with a valid moov box at the end, 0 otherwise. */
static inline int fpvos_mov_has_moov_at_end(int fd, uint64_t *moov_off_out, uint64_t *moov_size_out, uint64_t *file_size_out) {
    const off_t sz = lseek(fd, 0, SEEK_END);
    if (sz < 32) return 0;
    const uint64_t end = (uint64_t)sz;
    uint64_t at = 0u, moov_off = 0u, moov_size = 0u;
    int found = 0;
    while (at + 8u <= end) {
        uint8_t h[16];
        if (fpvos_mov_rd(fd, at, h, 8u) != 0) return 0;
        uint64_t bsz = fpvos_mov_be32(h), hdr = 8u;
        if (bsz == 1u) {
            if (at + 16u > end || fpvos_mov_rd(fd, at + 8u, h + 8u, 8u) != 0) return 0;
            bsz = ((uint64_t)fpvos_mov_be32(h + 8u) << 32) | fpvos_mov_be32(h + 12u);
            hdr = 16u;
        } else if (bsz == 0u) {
            bsz = end - at;
        }
        if (bsz < hdr || bsz > end - at) return 0;
        if (!memcmp(h + 4u, "moov", 4u)) {
            moov_off = at;
            moov_size = bsz;
            found++;
        }
        at += bsz;
    }
    if (at != end || found != 1 || moov_off + moov_size != end || moov_size < 16u || moov_size > (32u << 20)) return 0;
    if (moov_off_out) *moov_off_out = moov_off;
    if (moov_size_out) *moov_size_out = moov_size;
    if (file_size_out) *file_size_out = end;
    return 1;
}

/* Append a mono 16-bit LE PCM (sowt) audio track to an open O_RDWR MOV/MP4 fd.
 * Returns 0 on success, 1 if an audio track already exists, negative on error. */
static inline int fpvos_mov_add_audio_locked(int fd, const uint8_t *pcm_le16, uint64_t n_samples, uint32_t sample_rate) {
    if (fd < 0 || !pcm_le16 || !n_samples || !sample_rate) return -1;
    uint64_t moov_off = 0u, moov_size = 0u, file_end = 0u;
    if (!fpvos_mov_has_moov_at_end(fd, &moov_off, &moov_size, &file_end)) return -2;

    uint8_t *old_moov = (uint8_t *)malloc((size_t)moov_size);
    if (!old_moov) return -3;
    if (fpvos_mov_rd(fd, moov_off, old_moov, (size_t)moov_size) != 0) { free(old_moov); return -4; }

    /* Parse old moov header size (8 or 16) */
    size_t hdr = 8u;
    if (fpvos_mov_be32(old_moov) == 1u) hdr = 16u;

    /* Walk old moov children: read mvhd (created, movie_scale, next_track_ID) and check for existing soun track */
    uint32_t created = 0u, movie_scale = 0u, max_tid = 0u;
    size_t mvhd_at = 0u, mvhd_len = 0u;
    int has_soun = 0;
    for (size_t at = hdr; at + 8u <= (size_t)moov_size;) {
        uint64_t csz = fpvos_mov_be32(old_moov + at), chdr = 8u;
        if (csz == 1u && at + 16u <= (size_t)moov_size) {
            csz = ((uint64_t)fpvos_mov_be32(old_moov + at + 8u) << 32) | fpvos_mov_be32(old_moov + at + 12u);
            chdr = 16u;
        }
        if (csz < chdr || at + csz > (size_t)moov_size) { free(old_moov); return -5; }
        if (!memcmp(old_moov + at + 4u, "mvhd", 4u) && csz >= chdr + 100u) {
            mvhd_at = at + chdr;
            mvhd_len = (size_t)(csz - chdr);
            if (old_moov[mvhd_at] == 0u) {
                created = fpvos_mov_be32(old_moov + mvhd_at + 4u);
                movie_scale = fpvos_mov_be32(old_moov + mvhd_at + 12u);
            } else if (old_moov[mvhd_at] == 1u && mvhd_len >= 112u) {
                created = fpvos_mov_be32(old_moov + mvhd_at + 8u);
                movie_scale = fpvos_mov_be32(old_moov + mvhd_at + 20u);
            }
        } else if (!memcmp(old_moov + at + 4u, "trak", 4u)) {
            /* Scan trak for tkhd (track_ID) and mdia/hdlr ("soun") */
            for (size_t t = at + chdr; t + 8u <= at + (size_t)csz;) {
                uint64_t tsz = fpvos_mov_be32(old_moov + t);
                if (tsz < 8u || t + tsz > at + (size_t)csz) break;
                if (!memcmp(old_moov + t + 4u, "tkhd", 4u) && tsz >= 32u) {
                    const uint8_t ver = old_moov[t + 8u];
                    const uint32_t tid = fpvos_mov_be32(old_moov + t + (ver == 1u ? 28u : 20u));
                    if (tid > max_tid) max_tid = tid;
                } else if (!memcmp(old_moov + t + 4u, "mdia", 4u)) {
                    for (size_t m = t + 8u; m + 8u <= t + (size_t)tsz;) {
                        uint64_t msz = fpvos_mov_be32(old_moov + m);
                        if (msz < 8u || m + msz > t + (size_t)tsz) break;
                        if (!memcmp(old_moov + m + 4u, "hdlr", 4u) && msz >= 20u &&
                            !memcmp(old_moov + m + 16u, "soun", 4u)) has_soun = 1;
                        m += (size_t)msz;
                    }
                }
                t += (size_t)tsz;
            }
        }
        at += (size_t)csz;
    }
    if (has_soun) { free(old_moov); return 1; }
    if (!movie_scale || !mvhd_at) { free(old_moov); return -6; }

    const uint32_t new_tid = max_tid + 1u;
    const uint64_t pcm_bytes = n_samples * 2u;
    const uint64_t audio_mdat_off = file_end;
    const uint64_t mdat_hdr_len = (pcm_bytes + 8u <= 0xffffffffull) ? 8u : 16u;
    const uint64_t pcm_data_off = audio_mdat_off + mdat_hdr_len;

    /* Update next_track_ID in our in-memory copy of mvhd */
    const size_t ntid_off = (old_moov[mvhd_at] == 1u) ? (mvhd_at + 108u) : (mvhd_at + 96u);
    if (ntid_off + 4u <= (size_t)moov_size && fpvos_mov_be32(old_moov + ntid_off) <= new_tid) {
        fpvos_mov_put32(old_moov + ntid_off, new_tid + 1u);
    }

    /* Build new moov: old moov children + new audio trak */
    fpvos_mov_buf b = { 0 };
    const size_t moov_box = fpvos_mov_box(&b, "moov");
    fpvos_mov_bput(&b, old_moov + hdr, (size_t)moov_size - hdr);
    free(old_moov);

    /* Audio trak (soun / sowt 8 kHz mono 16-bit LE PCM) */
    const uint32_t dur_movie = (uint32_t)((n_samples * (uint64_t)movie_scale) / sample_rate);
    const uint32_t dur_media = (uint32_t)n_samples;
    static const uint32_t k_mat[9] = { 0x10000u, 0u, 0u, 0u, 0x10000u, 0u, 0u, 0u, 0x40000000u };

    const size_t trak = fpvos_mov_box(&b, "trak");
    const size_t tkhd = fpvos_mov_full(&b, "tkhd", 0u, 7u);
    fpvos_mov_u32(&b, created); fpvos_mov_u32(&b, created);
    fpvos_mov_u32(&b, new_tid); fpvos_mov_u32(&b, 0u); fpvos_mov_u32(&b, dur_movie);
    fpvos_mov_zero(&b, 12u); fpvos_mov_u16(&b, 0x0100u); fpvos_mov_u16(&b, 0u); /* volume = 1.0 */
    for (int i = 0; i < 9; i++) fpvos_mov_u32(&b, k_mat[i]);
    fpvos_mov_u32(&b, 0u); fpvos_mov_u32(&b, 0u);
    fpvos_mov_end(&b, tkhd);

    const size_t mdia = fpvos_mov_box(&b, "mdia");
    const size_t mdhd = fpvos_mov_full(&b, "mdhd", 0u, 0u);
    fpvos_mov_u32(&b, created); fpvos_mov_u32(&b, created);
    fpvos_mov_u32(&b, sample_rate); fpvos_mov_u32(&b, dur_media);
    fpvos_mov_u16(&b, 0x55c4u); fpvos_mov_u16(&b, 0u);
    fpvos_mov_end(&b, mdhd);

    const size_t hdlr = fpvos_mov_full(&b, "hdlr", 0u, 0u);
    fpvos_mov_u32(&b, 0u); fpvos_mov_bput(&b, "soun", 4u); fpvos_mov_zero(&b, 12u);
    fpvos_mov_bput(&b, "SoundHandler", 13u);
    fpvos_mov_end(&b, hdlr);

    const size_t minf = fpvos_mov_box(&b, "minf");
    const size_t smhd = fpvos_mov_full(&b, "smhd", 0u, 0u);
    fpvos_mov_zero(&b, 4u);
    fpvos_mov_end(&b, smhd);

    const size_t dinf = fpvos_mov_box(&b, "dinf");
    const size_t dref = fpvos_mov_full(&b, "dref", 0u, 0u);
    fpvos_mov_u32(&b, 1u);
    const size_t url = fpvos_mov_full(&b, "url ", 0u, 1u);
    fpvos_mov_end(&b, url);
    fpvos_mov_end(&b, dref);
    fpvos_mov_end(&b, dinf);

    const size_t stbl = fpvos_mov_box(&b, "stbl");
    const size_t stsd = fpvos_mov_full(&b, "stsd", 0u, 0u);
    fpvos_mov_u32(&b, 1u);
    const size_t sowt = fpvos_mov_box(&b, "sowt");
    fpvos_mov_zero(&b, 6u); fpvos_mov_u16(&b, 1u);
    fpvos_mov_zero(&b, 8u);
    fpvos_mov_u16(&b, 1u); fpvos_mov_u16(&b, 16u);
    fpvos_mov_u16(&b, 0u); fpvos_mov_u16(&b, 0u);
    fpvos_mov_u32(&b, sample_rate << 16);
    fpvos_mov_end(&b, sowt);
    fpvos_mov_end(&b, stsd);

    const size_t stts = fpvos_mov_full(&b, "stts", 0u, 0u);
    fpvos_mov_u32(&b, 1u); fpvos_mov_u32(&b, (uint32_t)n_samples); fpvos_mov_u32(&b, 1u);
    fpvos_mov_end(&b, stts);

    const size_t stsc = fpvos_mov_full(&b, "stsc", 0u, 0u);
    fpvos_mov_u32(&b, 1u); fpvos_mov_u32(&b, 1u); fpvos_mov_u32(&b, (uint32_t)n_samples); fpvos_mov_u32(&b, 1u);
    fpvos_mov_end(&b, stsc);

    const size_t stsz = fpvos_mov_full(&b, "stsz", 0u, 0u);
    fpvos_mov_u32(&b, 2u); fpvos_mov_u32(&b, (uint32_t)n_samples);
    fpvos_mov_end(&b, stsz);

    const size_t co64 = fpvos_mov_full(&b, "co64", 0u, 0u);
    fpvos_mov_u32(&b, 1u); fpvos_mov_u64(&b, pcm_data_off);
    fpvos_mov_end(&b, co64);

    fpvos_mov_end(&b, stbl);
    fpvos_mov_end(&b, minf);
    fpvos_mov_end(&b, mdia);
    fpvos_mov_end(&b, trak);
    fpvos_mov_end(&b, moov_box);

    if (b.bad) { free(b.p); return -7; }

    /* Step 1: write audio mdat header + PCM data at file_end */
    uint8_t mhdr[16];
    if (mdat_hdr_len == 8u) {
        fpvos_mov_put32(mhdr, (uint32_t)(pcm_bytes + 8u));
        memcpy(mhdr + 4u, "mdat", 4u);
    } else {
        fpvos_mov_put32(mhdr, 1u);
        memcpy(mhdr + 4u, "mdat", 4u);
        const uint64_t total = pcm_bytes + 16u;
        fpvos_mov_put32(mhdr + 8u, (uint32_t)(total >> 32));
        fpvos_mov_put32(mhdr + 12u, (uint32_t)total);
    }
    int err = fpvos_mov_wr(fd, audio_mdat_off, mhdr, (size_t)mdat_hdr_len);
    if (!err) err = fpvos_mov_wr(fd, pcm_data_off, pcm_le16, (size_t)pcm_bytes);
    /* Step 2: append new moov */
    if (!err) err = fpvos_mov_wr(fd, pcm_data_off + pcm_bytes, b.p, b.len);
    free(b.p);
    if (err || fdatasync(fd) != 0) return -8;

    /* Step 3: atomically turn old moov into "free" */
    if (fpvos_mov_wr(fd, moov_off + 4u, "free", 4u) != 0) return -9;
    (void)fdatasync(fd);
    return 0;
}

static inline int fpvos_mov_add_audio(int fd, const uint8_t *pcm_le16, uint64_t n_samples, uint32_t sample_rate) {
    if (fd < 0) return -1;
    (void)flock(fd, LOCK_EX);
    const int rc = fpvos_mov_add_audio_locked(fd, pcm_le16, n_samples, sample_rate);
    (void)flock(fd, LOCK_UN);
    return rc;
}

#ifdef __cplusplus
}
#endif

#endif /* FPVOS_MOV_AUDIO_H */
