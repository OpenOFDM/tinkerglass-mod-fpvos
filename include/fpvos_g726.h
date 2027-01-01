/*
 * fpvos_g726.h — ITU-T Rec. G.726 ADPCM decoder, 24 kbit/s (3 bits/sample, 8 kHz mono, G726LE LSB-first).
 *
 * The Ascent Lite+ microphone streams stock fmt 3 packets (G726_8K_16BIT_24kbps_MONO: 512 samples in 192 bytes,
 * 64 ms per packet, 3-bit codes packed LSB-first as FFmpeg's AV_CODEC_ID_ADPCM_G726LE reads them).
 *
 * Parts of this file are ported from kestrel-gnd, the receiver of fpvOS (https://github.com/gehee/kestrel-gnd):
 * dvr/g726.hpp (PR #51).
 * Copyright (C) 2026 gehee and the kestrel-gnd contributors.
 * Those parts are free software under the GNU General Public License, version 3, as published by the Free
 * Software Foundation, and come WITHOUT ANY WARRANTY; see LICENSES/GPL-3.0-only.txt.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later AND GPL-3.0-only
 */
#ifndef FPVOS_G726_H
#define FPVOS_G726_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t yu, yl, dms, dml, ap;
    uint32_t a1, a2, b[6];
    uint32_t pk1, pk2;
    uint32_t dq[6];  /* dq[0] = DQ1 (delay 1) .. dq[5] = DQ6 */
    uint32_t sr1, sr2; /* float11 reconstructed signal, delays 1/2 */
    uint32_t td;
} fpvos_g726_dec;

static inline void fpvos_g726_reset(fpvos_g726_dec *d) {
    d->yu = 544u;    /* delayed fast scale factor (reset value) */
    d->yl = 34816u;  /* delayed slow scale factor */
    d->dms = d->dml = d->ap = 0u;
    d->a1 = d->a2 = 0u;
    for (int n = 0; n < 6; n++) d->b[n] = 0u;
    d->pk1 = d->pk2 = 0u;
    for (int n = 0; n < 6; n++) d->dq[n] = 32u; /* float11 zero (mantissa 1<<5) */
    d->sr1 = d->sr2 = 32u;
    d->td = 0u;
}

static inline uint32_t fpvos_g726_exp(uint32_t mag) {
    uint32_t e = mag ? 1u : 0u;
    while (mag >>= 1) e++;
    return e;
}

static inline uint32_t fpvos_g726_float11(uint32_t sign, uint32_t mag) {
    const uint32_t exp = fpvos_g726_exp(mag);
    const uint32_t mant = mag == 0u ? (1u << 5) : ((mag << 6) >> exp) & 63u;
    return (sign << 10) + (exp << 6) + mant;
}

static inline uint32_t fpvos_g726_fmult(uint32_t an, uint32_t srn) {
    const uint32_t ans = an >> 15;
    const uint32_t anmag = ans == 0u ? (an >> 2) : ((16384u - (an >> 2)) & 8191u);
    const uint32_t anexp = fpvos_g726_exp(anmag);
    const uint32_t anmant = anmag == 0u ? (1u << 5) : ((anmag << 6) >> anexp) & 63u;
    const uint32_t srns = srn >> 10, srnexp = (srn >> 6) & 15u, srnmant = srn & 63u;
    const uint32_t ws = srns ^ ans;
    const uint32_t wexp = srnexp + anexp;
    const uint32_t wmant = ((srnmant * anmant) + 48u) >> 4;
    const uint32_t wmag = wexp <= 26u ? ((wmant << 7) >> (26u - wexp))
                                      : (((wmant << 7) << (wexp - 26u)) & 32767u);
    return ws == 0u ? wmag : ((65536u - wmag) & 65535u);
}

/* One 3-bit code -> one 16-bit PCM sample. */
static inline int16_t fpvos_g726_decode_code(fpvos_g726_dec *d, unsigned code) {
    const uint32_t i = code & 7u;

    /* Adaptation speed limit (LIMA) and scale factor mix (MIX). */
    const uint32_t al = d->ap >= 256u ? 64u : (d->ap >> 2);
    uint32_t y;
    {
        const uint32_t dif = (d->yu + 16384u - (d->yl >> 6)) & 16383u;
        const uint32_t difs = dif >> 13;
        const uint32_t difm = difs == 0u ? dif : ((16384u - dif) & 8191u);
        const uint32_t prodm = (difm * al) >> 6;
        const uint32_t prod = difs == 0u ? prodm : ((16384u - prodm) & 16383u);
        y = ((d->yl >> 6) + prod) & 8191u;
    }

    /* Signal estimate (ACCUM): sixth-order part SEZ, whole SE. */
    const uint32_t wa1 = fpvos_g726_fmult(d->a1, d->sr1);
    const uint32_t wa2 = fpvos_g726_fmult(d->a2, d->sr2);
    uint32_t sezi = 0u;
    for (int n = 0; n < 6; n++) sezi = (sezi + fpvos_g726_fmult(d->b[n], d->dq[n])) & 65535u;
    const uint32_t sei = (((sezi + wa2) & 65535u) + wa1) & 65535u;
    const int32_t sez = (int32_t)(int16_t)sezi >> 1;
    const int32_t se = (int32_t)(int16_t)sei >> 1;

    /* Inverse adaptive quantizer (RECONST + ADDA + ANTILOG), 24 kbit/s. */
    static const uint16_t k_dqln[8] = { 2048u, 135u, 273u, 373u, 373u, 273u, 135u, 2048u };
    const uint32_t dqs = i >> 2;
    const uint32_t dql = (k_dqln[i] + (y >> 2)) & 4095u;
    uint32_t dqmag = 0u;
    if ((dql >> 11) == 0u) {
        const uint32_t dex = (dql >> 7) & 15u, dmn = dql & 127u;
        dqmag = ((128u + dmn) << 7) >> (14u - dex);
    }
    const int32_t dq = dqs ? -(int32_t)dqmag : (int32_t)dqmag;

    /* Reconstructed signal (ADDB) and its sign against SEZ (ADDC). */
    const uint32_t sr = (uint32_t)(dq + se) & 65535u;
    const uint32_t dqsez = (uint32_t)(dq + sez) & 65535u;
    const uint32_t pk0 = dqsez >> 15;
    const uint32_t sigpk = dqsez == 0u ? 1u : 0u;

    /* Second-order predictor update (UPA1, UPA2, LIMC, LIMD). */
    uint32_t a1t, a2t;
    {
        const uint32_t pks = pk0 ^ d->pk1;
        const uint32_t uga1 = sigpk ? 0u : (pks == 0u ? 192u : 65344u);
        const uint32_t a1s = d->a1 >> 15;
        const uint32_t ula1 = a1s == 0u ? ((65536u - (d->a1 >> 8)) & 65535u)
                                        : ((65536u - ((d->a1 >> 8) + 65280u)) & 65535u);
        a1t = (d->a1 + ((uga1 + ula1) & 65535u)) & 65535u;
    }
    {
        const uint32_t pks1 = pk0 ^ d->pk1, pks2 = pk0 ^ d->pk2;
        const uint32_t uga2a = pks2 == 0u ? 16384u : 114688u;
        uint32_t fa1;
        if ((d->a1 >> 15) == 0u) fa1 = (d->a1 <= 8191u ? d->a1 : 8191u) << 2;
        else fa1 = d->a1 >= 57345u ? ((d->a1 << 2) & 131071u) : (24577u << 2);
        const uint32_t fa = pks1 == 1u ? fa1 : ((131072u - fa1) & 131071u);
        const uint32_t uga2b = (uga2a + fa) & 131071u;
        const uint32_t uga2s = uga2b >> 16;
        const uint32_t uga2 = sigpk ? 0u
                                    : (uga2s == 0u ? (uga2b >> 7) : ((uga2b >> 7) + 64512u));
        const uint32_t a2s = d->a2 >> 15;
        const uint32_t ula2 = a2s == 0u ? ((65536u - (d->a2 >> 7)) & 65535u)
                                        : ((65536u - ((d->a2 >> 7) + 65024u)) & 65535u);
        a2t = (d->a2 + ((uga2 + ula2) & 65535u)) & 65535u;
    }
    uint32_t a2p, a1p;
    if (a2t >= 32768u && a2t <= 53248u) a2p = 53248u;        /* LIMC: -0.75 */
    else if (a2t >= 12288u && a2t <= 32767u) a2p = 12288u;   /*       +0.75 */
    else a2p = a2t;
    {
        const uint32_t a1ul = (15360u + 65536u - a2p) & 65535u;
        const uint32_t a1ll = (a2p + 65536u - 15360u) & 65535u;
        if (a1t >= 32768u && a1t <= a1ll) a1p = a1ll;        /* LIMD */
        else if (a1ul <= a1t && a1t <= 32767u) a1p = a1ul;
        else a1p = a1t;
    }

    /* Sixth-order predictor update (XOR + UPB, leak 1/256 below 40k). */
    uint32_t bp[6];
    for (int n = 0; n < 6; n++) {
        const uint32_t un = dqs ^ (d->dq[n] >> 10);
        const uint32_t ugb = dqmag == 0u ? 0u : (un == 0u ? 128u : 65408u);
        const uint32_t bns = d->b[n] >> 15;
        const uint32_t ulb = bns == 0u ? ((65536u - (d->b[n] >> 8)) & 65535u)
                                       : ((65536u - ((d->b[n] >> 8) + 65280u)) & 65535u);
        bp[n] = (d->b[n] + ((ugb + ulb) & 65535u)) & 65535u;
    }

    /* Tone and transition detector (TONE, TRANS). */
    const uint32_t tdp = (a2p >= 32768u && a2p < 53760u) ? 1u : 0u;
    uint32_t tr;
    {
        const uint32_t ylint = d->yl >> 15, ylfrac = (d->yl >> 10) & 31u;
        const uint32_t thr1 = (32u + ylfrac) << ylint;
        const uint32_t thr2 = ylint > 8u ? (31u << 9) : thr1;
        const uint32_t dqthr = (thr2 + (thr2 >> 1)) >> 1;
        tr = (dqmag > dqthr && d->td == 1u) ? 1u : 0u;
    }

    /* Adaptation speed control (FUNCTF, FILTA, FILTB, SUBTC, FILTC). */
    static const uint8_t k_fi[8] = { 0u, 1u, 2u, 7u, 7u, 2u, 1u, 0u };
    const uint32_t fi = k_fi[i];
    uint32_t dmsp, dmlp, app;
    {
        const uint32_t dif = ((fi << 9) + 8192u - d->dms) & 8191u;
        const uint32_t difsx = (dif >> 12) == 0u ? (dif >> 5) : ((dif >> 5) + 3840u);
        dmsp = (difsx + d->dms) & 4095u;
    }
    {
        const uint32_t dif = ((fi << 11) + 32768u - d->dml) & 32767u;
        const uint32_t difsx = (dif >> 14) == 0u ? (dif >> 7) : ((dif >> 7) + 16128u);
        dmlp = (difsx + d->dml) & 16383u;
    }
    {
        const uint32_t dif = ((dmsp << 2) + 32768u - dmlp) & 32767u;
        const uint32_t difm = (dif >> 14) == 0u ? dif : ((32768u - dif) & 16383u);
        const uint32_t ax = (y >= 1536u && difm < (dmlp >> 3) && tdp == 0u) ? 0u : 1u;
        const uint32_t fdif = ((ax << 9) + 2048u - d->ap) & 2047u;
        const uint32_t difsx = (fdif >> 10) == 0u ? (fdif >> 4) : ((fdif >> 4) + 896u);
        app = (difsx + d->ap) & 1023u;
    }

    /* Quantizer scale factor adaptation (FUNCTW, FILTD, LIMB, FILTE). */
    static const int16_t k_wi[8] = { -4, 30, 137, 582, 582, 137, 30, -4 };
    const uint32_t wi = (uint32_t)(k_wi[i] & 4095);
    uint32_t yup, ylp;
    {
        const uint32_t dif = ((wi << 5) + 131072u - y) & 131071u;
        const uint32_t difsx = (dif >> 16) == 0u ? (dif >> 5) : ((dif >> 5) + 4096u);
        const uint32_t yut = (y + difsx) & 8191u;
        const uint32_t geul = ((yut + 11264u) & 16383u) >> 13;
        const uint32_t gell = ((yut + 15840u) & 16383u) >> 13;
        yup = gell == 1u ? 544u : (geul == 0u ? 5120u : yut);
    }
    {
        const uint32_t dif = (yup + ((1048576u - d->yl) >> 6)) & 16383u;
        const uint32_t difsx = (dif >> 13) == 0u ? dif : (dif + 507904u);
        ylp = (d->yl + difsx) & 524287u;
    }

    /* Delays, with the transition trigger (TRIGB / TRIGA) applied. */
    d->yu = yup;
    d->yl = ylp;
    d->dms = dmsp;
    d->dml = dmlp;
    d->ap = tr ? 256u : app;
    d->a1 = tr ? 0u : a1p;
    d->a2 = tr ? 0u : a2p;
    for (int n = 0; n < 6; n++) d->b[n] = tr ? 0u : bp[n];
    d->td = tr ? 0u : tdp;
    d->pk2 = d->pk1;
    d->pk1 = pk0;
    for (int n = 5; n > 0; n--) d->dq[n] = d->dq[n - 1];
    d->dq[0] = fpvos_g726_float11(dqs, dqmag);
    d->sr2 = d->sr1;
    {
        const uint32_t srs = sr >> 15;
        const uint32_t mag = srs == 0u ? sr : ((65536u - sr) & 32767u);
        d->sr1 = fpvos_g726_float11(srs, mag);
    }

    int32_t pcm = (int32_t)(int16_t)sr << 2;
    if (pcm > 32767) pcm = 32767;
    if (pcm < -32768) pcm = -32768;
    return (int16_t)pcm;
}

/* Packed G726LE bytes (LSB-first) -> PCM samples; returns sample count (bytes * 8 / 3). */
static inline size_t fpvos_g726_decode(fpvos_g726_dec *d, const uint8_t *data, size_t bytes, int16_t *out) {
    size_t n = 0u;
    unsigned acc = 0u;
    int bits = 0;
    for (size_t i = 0u; i < bytes; i++) {
        acc |= (unsigned)data[i] << bits;
        bits += 8;
        while (bits >= 3) {
            out[n++] = fpvos_g726_decode_code(d, acc & 7u);
            acc >>= 3;
            bits -= 3;
        }
    }
    return n;
}

#ifdef __cplusplus
}
#endif

#endif /* FPVOS_G726_H */
