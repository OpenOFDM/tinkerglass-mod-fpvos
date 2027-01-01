/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host unit tests for Lite+ microphone audio: G.726LE 24 kbit/s decoder and PS audio record framing. */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ar8030_osd.h"
#include "ar8030_stream.h"
#include "fpvos_g726.h"
#ifndef _WIN32
#include "fpvos_mov_audio.h"
#endif

static int failed, checks;
#define CHECK(x) do { checks++; if (!(x)) { failed++; printf("FAIL %d: %s\n", __LINE__, #x); } } while (0)

static size_t pack_le3(const unsigned *codes, size_t n, uint8_t *out) {
    size_t bytes = (n * 3u + 7u) / 8u;
    memset(out, 0, bytes);
    size_t bit = 0u;
    for (size_t i = 0u; i < n; i++) {
        for (unsigned k = 0u; k < 3u; k++, bit++) {
            if ((codes[i] >> k) & 1u) out[bit / 8u] |= (uint8_t)(1u << (bit % 8u));
        }
    }
    return bytes;
}

static void test_g726(void) {
    fpvos_g726_dec dec;
    fpvos_g726_reset(&dec);
    unsigned codes[64];
    for (size_t i = 0; i < 64; i++) codes[i] = 3u;
    uint8_t bytes[24];
    size_t nb = pack_le3(codes, 64u, bytes);
    CHECK(nb == 24u);
    int16_t pcm[64];
    CHECK(fpvos_g726_decode(&dec, bytes, nb, pcm) == 64u);
    CHECK(pcm[0] == 60 && pcm[1] == 72 && pcm[2] == 80 && pcm[3] == 92);

    /* G726LE LSB-first byte order: 0xdf carries codes 7, 3 */
    const uint8_t le_byte = 0xdfu;
    fpvos_g726_dec le, ref;
    fpvos_g726_reset(&le);
    fpvos_g726_reset(&ref);
    int16_t got[2], want[2];
    CHECK(fpvos_g726_decode(&le, &le_byte, 1u, got) == 2u);
    want[0] = fpvos_g726_decode_code(&ref, 7u);
    want[1] = fpvos_g726_decode_code(&ref, 3u);
    CHECK(got[0] == want[0] && got[1] == want[1]);

    /* Silence code 7 stays near zero */
    fpvos_g726_dec quiet;
    fpvos_g726_reset(&quiet);
    unsigned sil_codes[512];
    for (size_t i = 0; i < 512; i++) sil_codes[i] = 7u;
    uint8_t sil_bytes[192];
    CHECK(pack_le3(sil_codes, 512u, sil_bytes) == 192u);
    int16_t spcm[512];
    CHECK(fpvos_g726_decode(&quiet, sil_bytes, sizeof sil_bytes, spcm) == 512u);
    int peak = 0;
    for (size_t i = 0; i < 512; i++) {
        int a = spcm[i] < 0 ? -spcm[i] : spcm[i];
        if (a > peak) peak = a;
    }
    CHECK(peak < 200);
}

typedef struct {
    int au_count;
    int audio_count;
    size_t last_audio_len;
    uint8_t last_audio[256];
} stream_sink;

static void on_au(const uint8_t *annexb, size_t len, int key, void *ctx) {
    (void)annexb; (void)len; (void)key;
    ((stream_sink *)ctx)->au_count++;
}

static void on_audio(const uint8_t *data, size_t len, void *ctx) {
    stream_sink *s = (stream_sink *)ctx;
    s->audio_count++;
    s->last_audio_len = len;
    if (len <= sizeof s->last_audio) memcpy(s->last_audio, data, len);
}

static void test_ps_audio_record(void) {
    stream_sink sink;
    memset(&sink, 0, sizeof sink);
    ar8030_video_stream vs;
    CHECK(ar8030_stream_init(&vs, on_au, NULL, &sink) == 0);
    vs.on_audio = on_audio;
    vs.audio_ctx = &sink;

    /* Build a valid 0x80 PS record with rec[3] == 2 (UAV_FRAME_TYPE_AUDIO) and 200-byte fmt 3 payload */
    uint8_t pkt[3 + 42 + 200 + 4];
    memset(pkt, 0, sizeof pkt);
    pkt[0] = 0; pkt[1] = 0; pkt[2] = 1;
    uint8_t *h = pkt + 3;
    h[0] = AR8030_REC_HEADER_MAGIC;
    h[3] = 2u; /* UAV_FRAME_TYPE_AUDIO */
    h[4] = 200u;
    unsigned sum = 0u;
    for (size_t i = 2u; i < 42u; i++) sum += h[i];
    h[1] = (uint8_t)(sum & 0xffu);

    uint8_t *pay = h + 42;
    pay[0] = 6u;
    pay[1] = 0x10u;
    pay[2] = 3u;
    pay[3] = 7u;
    pay[4] = 0xe8u; pay[5] = 0x03u; /* pts_ms = 1000 */
    memcpy(pay + 200, "\xee\x29\x55\x9f", 4u);

    ar8030_stream_push(&vs, pkt, sizeof pkt);
    CHECK(sink.audio_count == 1);
    CHECK(sink.last_audio_len == 200u);
    CHECK(sink.last_audio[1] == 0x10u && sink.last_audio[2] == 3u && sink.last_audio[3] == 7u);
    CHECK(sink.au_count == 0);
    CHECK(vs.pic_counter == -1); /* did not perturb video picture tracking */

    /* Verify AR8030_CMD_AUDIO_SEND builds a valid FE A5 frame */
    uint8_t cmd_buf[32];
    const uint8_t pl[2] = { 0u, 1u };
    int n = ar8030_build_air_cmd(5u, AR8030_CMD_AUDIO_SEND, pl, sizeof pl, cmd_buf, sizeof cmd_buf);
    CHECK(n == 14);
    CHECK(cmd_buf[0] == 0xfeu && cmd_buf[1] == 0xa5u && cmd_buf[6] == 0x2bu && cmd_buf[7] == 0u && cmd_buf[8] == 1u);

    ar8030_stream_free(&vs);
}

#ifndef _WIN32
static void test_mov_add_audio(void) {
    char path[] = "/tmp/fpvos_mov_audio_XXXXXX";
    int fd = mkstemp(path);
    CHECK(fd >= 0);
    if (fd < 0) return;

    /* Minimal valid MOV: [ftyp][mdat][moov(mvhd + vide trak)] */
    fpvos_mov_buf f = { 0 };
    size_t ftyp = fpvos_mov_box(&f, "ftyp");
    fpvos_mov_bput(&f, "qt  ", 4u); fpvos_mov_u32(&f, 0x20050300u); fpvos_mov_bput(&f, "qt  ", 4u);
    fpvos_mov_end(&f, ftyp);

    size_t mdat = fpvos_mov_box(&f, "mdat");
    fpvos_mov_zero(&f, 64u);
    fpvos_mov_end(&f, mdat);

    size_t moov = fpvos_mov_box(&f, "moov");
    size_t mvhd = fpvos_mov_full(&f, "mvhd", 0u, 0u);
    fpvos_mov_u32(&f, 12345u); fpvos_mov_u32(&f, 12345u); fpvos_mov_u32(&f, 600u); fpvos_mov_u32(&f, 600u);
    fpvos_mov_u32(&f, 0x10000u); fpvos_mov_u16(&f, 0x0100u); fpvos_mov_zero(&f, 10u);
    fpvos_mov_zero(&f, 36u); fpvos_mov_zero(&f, 24u); fpvos_mov_u32(&f, 2u);
    fpvos_mov_end(&f, mvhd);
    size_t trak = fpvos_mov_box(&f, "trak");
    size_t tkhd = fpvos_mov_full(&f, "tkhd", 0u, 7u);
    fpvos_mov_u32(&f, 12345u); fpvos_mov_u32(&f, 12345u); fpvos_mov_u32(&f, 1u); fpvos_mov_zero(&f, 68u);
    fpvos_mov_end(&f, tkhd);
    size_t mdia = fpvos_mov_box(&f, "mdia");
    size_t hdlr = fpvos_mov_full(&f, "hdlr", 0u, 0u);
    fpvos_mov_u32(&f, 0u); fpvos_mov_bput(&f, "vide", 4u); fpvos_mov_zero(&f, 12u);
    fpvos_mov_end(&f, hdlr);
    fpvos_mov_end(&f, mdia);
    fpvos_mov_end(&f, trak);
    fpvos_mov_end(&f, moov);

    CHECK(write(fd, f.p, f.len) == (ssize_t)f.len);
    free(f.p);

    uint8_t pcm[1600]; /* 800 samples = 100 ms at 8 kHz */
    memset(pcm, 0x22, sizeof pcm);
    CHECK(fpvos_mov_add_audio(fd, pcm, 800u, 8000u) == 0);
    /* Second call sees existing soun track and returns 1 without modifying */
    CHECK(fpvos_mov_add_audio(fd, pcm, 800u, 8000u) == 1);
    /* Still has a valid moov at end */
    uint64_t moff = 0, msz = 0, fend = 0;
    CHECK(fpvos_mov_has_moov_at_end(fd, &moff, &msz, &fend) == 1);
    CHECK(moff > 0 && msz > 0 && moff + msz == fend);

    close(fd);
    unlink(path);
}
#endif

int main(void) {
    test_g726();
    test_ps_audio_record();
#ifndef _WIN32
    test_mov_add_audio();
#endif
    printf("fpvos_audio_test: %d checks, %d failed\n", checks, failed);
    return failed != 0;
}
