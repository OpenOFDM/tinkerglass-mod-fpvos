/*
 * fpvos_air_pwr_test.c — how strong the air unit is asked to send, against one that does as kestrel-air and Open8030 do.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#undef NDEBUG
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "fpvos_air.h"
#include "fpvos_air_pwr.h"
#include "fpvos_reply.h"

static fpvos_air_pwr p;
static fpvos_pwr_seen seen;
static uint64_t now;

/* The air unit: its level and range, what we ask on its way there; how much its reading is off, 1/4 dB */
static struct { int level, least, most, asked, off; uint64_t at; int lose; int asks, ups, downs; } u;
static double g_way; /* the signal over the noise if it sent at 0 dBm, dB: ours alone, whatever the level */

static void begin(int most, double at_most) {
    memset(&p, 0, sizeof p);
    memset(&u, 0, sizeof u);
    seen = (fpvos_pwr_seen){ .linked = 1, .mhz = 20, .rate = 5 };
    u.level = u.most = most;
    u.least = 13;
    g_way = at_most - most;
    now = 1000000u;
    fpvos_pwr_set(&p, most, 0);
}

/* So long, a burst every 5.6 ms, a look every 50 ms, a report every 250; `sway`: the signal's own movement, dB either way */
static void run(double seconds, double sway) {
    static uint64_t look, says;
    if (look > now + 1000000u || says > now + 1000000u) look = says = 0u;
    for (const uint64_t end = now + (uint64_t)(seconds * 1e6); now < end; now += 5600u) {
        if (u.asked && now >= u.at) { /* Open8030's rule for "down": the level as it is, in its range. One level only: nothing */
            if (u.least < u.most) u.level = u.asked < u.least ? u.least : u.asked > u.most ? u.most : u.asked;
            u.asked = 0;
        }
        fpvos_pwr_burst(&p, now, (int32_t)lround(10.0 * (g_way + u.level + sway * (2.0 * rand() / RAND_MAX - 1.0))));
        if (now >= says) says = now + 250000u, fpvos_pwr_said(&p, now, 4 * u.level + u.off);
        if (now < look) continue;
        look = now + 50000u;
        const int was = p.is, want = fpvos_pwr_step(&p, now, &seen);
        if (!want) continue;
        assert(want != FPVOS_PWR_UNSAID && want == p.asked && p.is == (want < p.top ? want : p.top) && want <= p.most);
        u.asks++;
        u.ups += want > was;
        u.downs += want < was;
        if (u.lose) u.lose--;
        else u.asked = want, u.at = now + 40000u;
    }
}

int main(void) {
    /* The bytes, as Open8030's own ar_pwr_auto_word() and ar_phy_control_checksum() make them (2026-12-27, c57b7bb) */
    static const uint8_t k16[7] = { 0x04, 0x18, 0x08, 0x06, 0x21, 0, 0 }, k22[7] = { 0x1c, 0x18, 0x08, 0x66, 0x21, 0, 0 };
    uint8_t m[7];
    fpvos_reply_ctl_power(m, 16);
    assert(!memcmp(m, k16, sizeof m));
    fpvos_reply_ctl_power(m, 22);
    assert(!memcmp(m, k22, sizeof m));

    /* Put together of its bits, as the modem does: right for every level that is asked for */
    uint8_t zero[7];
    fpvos_reply_ctl_power(zero, 0);
    for (int level = FPVOS_PWR_LEAST; level <= 35; level++) {
        uint8_t sum[7];
        memcpy(sum, zero, sizeof sum);
        for (int b = 0; b < 6; b++) {
            if (!(level >> b & 1)) continue;
            fpvos_reply_ctl_power(m, 1 << b);
            for (int i = 0; i < 7; i++) sum[i] ^= m[i] ^ zero[i];
        }
        fpvos_reply_ctl_power(m, level);
        assert(!memcmp(sum, m, sizeof m) == (level != FPVOS_PWR_UNSAID));
    }

    for (uint32_t v = 1u; v < 1u << 31; v += v / 7u + 1u) assert(abs(fpvos_pwr_db10(v) - (int)lround(100.0 * log10(v))) <= 1);
    const int32_t burst[4] = { 1000 * 100 + 100, 100, 1500000000, 100 }, quiet[4] = { 100, 100, 1500000, 100 };
    assert(abs(fpvos_pwr_snr10(burst, quiet, 2u, 0u) - 300) <= 1 && abs(fpvos_pwr_snr10(burst, quiet, 4u, 0u) - 330) <= 2);
    assert(abs(fpvos_pwr_snr10(burst, quiet, 4u, 4u) - 300) <= 1 && fpvos_pwr_snr10(quiet, burst, 4u, 0u) < 0 && fpvos_pwr_snr10(burst, quiet, 4u, 15u) < 0);
    const int32_t none[4] = { 0 }, all[4] = { INT32_MAX, INT32_MAX, INT32_MAX, INT32_MAX };
    assert(fpvos_pwr_snr10(all, none, 4u, 0u) > 500);

    /* Close by: less and less, 2 dB at most at once, and it stays there */
    begin(22, 40.0);
    run(2.9, 1.0);
    assert(u.asks == 0 && u.level == 22);
    run(15.0, 1.0);
    printf("close by: %d dBm after %d requests\n", u.level, u.asks);
    assert(u.level == FPVOS_PWR_LEAST && u.ups == 0);
    int asks = u.asks;
    run(60.0, 2.0);
    assert(u.asks == asks);

    /* A GT Pro comes past the level that cannot be asked for, whichever it begins at, and may be left there by the signal */
    for (int top = 30; top <= 33; top++) for (double s = 20.0; s <= 40.0; s += 0.5) {
        begin(top, s);
        run(30.0, 1.0);
        assert(u.ups == 0 && u.level != FPVOS_PWR_UNSAID);
        if (s >= 38.0) assert(u.level <= 27);
    }
    begin(33, 40.0);
    fpvos_pwr_set(&p, 33, FPVOS_PWR_UNSAID);                /* bench */
    run(5.0, 1.0);
    assert(u.level == FPVOS_PWR_UNSAID - 1 && u.asks == 1);

    /* Far away: never less */
    begin(22, 19.0);
    run(60.0, 3.0);
    assert(u.asks == 0 && u.level == 22);

    /* No hunting: at any strength, with the signal swaying by 2 dB, it finds one level and stays at it or next to it */
    for (double s = 18.0; s <= 38.0; s += 0.5) {
        begin(22, s);
        run(20.0, 2.0);
        const int level = u.level;
        asks = u.asks;
        run(120.0, 2.0);
        assert(u.ups == 0 && abs(u.level - level) <= 1 && u.asks - asks <= 1);
    }

    /* A fade: all of it within 0.2 s, one request; back down once it is over, and not before 3 s have passed */
    begin(22, 34.0);
    run(20.0, 1.0);
    const int strong = u.level;
    assert(strong < 20);
    g_way -= 16.0;
    run(0.2, 1.0);
    assert(u.level == 22 && u.ups == 1 && p.why == FPVOS_PWR_WEAK);
    g_way += 16.0;
    run(2.8, 1.0);
    assert(u.level == 22);
    run(15.0, 1.0);
    assert(u.level == strong && u.ups == 1);

    /* Requests that get lost: its report shows it, and it is asked again */
    begin(22, 34.0);
    u.off = 3;
    u.lose = 1;
    run(4.0, 1.0);
    assert(u.asks == 1 && u.level == 22 && p.is == 20);     /* within what the reading may be off: not seen yet */
    run(20.0, 1.0);
    assert(u.level == strong);
    g_way -= 20.0;
    u.lose = 1;
    run(0.2, 1.0);
    assert(u.level == strong && p.is == 22);
    run(1.3, 1.0);
    assert(u.level == 22);                                  /* seen, and said again */

    /* A few half bursts lost while the signal is clear: not for want of power, so nothing; many, or a few with a signal that was not: all of it */
    begin(26, 44.0);
    for (int i = 0; i < 40; i++) seen.halves_bad += 4u, run(1.5, 1.0);
    printf("a few lost every 1.5 s, clear signal: %d dBm\n", u.level);
    assert(u.level <= 18 && u.ups == 0);
    for (int i = 0; i < 5; i++) seen.halves_bad += 4u, run(0.1, 1.0);
    assert(u.level == 26 && u.ups == 1 && p.why == FPVOS_PWR_FAILS);
    begin(26, 24.0);
    run(20.0, 0.5);
    assert(u.level == 24 || u.level == 25);
    seen.halves_bad += 4u;
    run(0.1, 0.5);
    assert(u.level == 26 && p.why == FPVOS_PWR_FAILS);

    /* Many lost: all of it, whatever the signal; the wait grows while that comes soon after a step down */
    begin(22, 34.0);
    run(20.0, 1.0);
    seen.halves_bad += 2u;                                  /* a single burst: no reason */
    run(1.0, 1.0);
    assert(u.level == strong);
    uint64_t waits = 0u;
    for (int i = 0; i < 4; i++) {
        while (u.level > 20) run(0.05, 1.0);
        seen.halves_bad += 8u;
        run(0.1, 1.0);
        seen.halves_bad += 8u;
        run(0.15, 1.0);
        assert(u.level == 22 && p.why == FPVOS_PWR_FAILS && p.hold >= waits);
        waits = p.hold;
    }
    assert(waits >= 8u * FPVOS_PWR_HOLD_US);

    /* The width changes: what fails then says nothing, and there is no less right after it; at 5 MHz all of it */
    begin(22, 34.0);
    run(20.0, 1.0);
    seen.changes = 1;
    seen.halves_bad += 50u;
    asks = u.asks;
    run(0.5, 1.0);
    seen.changes = 0;
    seen.mhz = 40;
    g_way -= 3.0;                                           /* twice the noise */
    run(0.9, 1.0);
    assert(u.asks == asks);
    seen.mhz = 5;
    run(0.15, 1.0);
    assert(u.level == 22 && p.why == FPVOS_PWR_NARROW);
    asks = u.asks;
    run(30.0, 1.0);
    assert(u.asks == asks + 1);                             /* (once more) */
    /* Nor while the rate moves */
    seen.mhz = 20;
    g_way += 3.0;
    for (int i = 0; i < 40; i++) seen.rate = 4 + i % 2, run(0.8, 1.0);
    assert(u.level == 22);

    /* Another link: it is at its highest again, and so are we */
    begin(22, 34.0);
    run(20.0, 1.0);
    seen.linked = 0;
    run(1.0, 1.0);
    assert(!p.on);
    u.level = u.most;
    seen.linked = 1;
    asks = u.asks;
    run(2.0, 1.0);
    assert(p.is == 22 && u.asks == asks);
    run(20.0, 1.0);
    assert(u.level == strong);
    u.level = u.most;                                       /* it lost us, and we did not notice */
    run(1.0, 1.0);
    assert(p.is >= 21);
    run(20.0, 1.0);
    assert(u.level == strong);

    /* Hot in flight: no more than 20 dBm. It is not asked for more all the time */
    begin(22, 24.0);
    u.most = u.level = 20;
    u.off = -3;
    g_way = 24.0 - 22.0;
    run(5.0, 0.2);
    assert(p.is == 19 || p.is == 20);
    g_way -= 10.0;
    run(60.0, 1.0);
    printf("hot, and weak: %d requests in a minute, %d dBm\n", u.asks, u.level);
    assert(u.level == 20 && u.asks <= 9);

    /* A fixed level, or a radio that takes no requests: given up, and no less is believed than it says */
    begin(22, 40.0);
    u.least = 22;
    run(60.0, 1.0);
    printf("no answer: given up after %d requests\n", u.asks);
    assert(u.asks <= 12 && p.why == FPVOS_PWR_NO_ANSWER && p.is == 22);
    asks = u.asks;
    run(600.0, 1.0);
    assert(u.asks == asks);

    /* A Lite+, whose detector reads 5.2 a dB: as quarters of a dBm its report says that it never goes down, and it is given up. By its own scale it is not, also
     * if that is 3 dB off between the ends; and one that is deaf is noticed all the same */
    ar8030_air_report r = { .model = "CADDX Ascent Lite+", .power = 501 };
    assert(fpvos_air_dbm(&r, 145 / 4.0f) == 26.0f && fabsf(fpvos_air_dbm(&r, 77 / 4.0f) - 13.0f) < 0.01f && fpvos_air_dbm(&r, 63.0f) == 26.0f);
    r.power = 25;
    assert(fpvos_air_dbm(&r, 145 / 4.0f) == 13.0f && fpvos_air_dbm(&r, 0.0f) == 0.0f);
    /* Ascent Nexus X5 shares the Lite+ front end and detector scale */
    ar8030_air_report nx = { .model = "Ascent Nexus X5", .power = 201 };
    assert(fpvos_air_rough(&nx));
    assert(fabsf(fpvos_air_dbm(&nx, 77 / 4.0f) - 13.0f) < 0.01f && fabsf(fpvos_air_dbm(&nx, 28.25f) - 19.88f) < 0.05f && fpvos_air_dbm(&nx, 32.0f) == 22.0f);
    nx.power = 501;
    assert(fpvos_air_dbm(&nx, 145 / 4.0f) == 26.0f);
    r.power = 501;
    for (int scale = 0; scale < 2; scale++) {
        begin(26, 44.0);
        p.rough = (uint32_t)scale;
        for (int i = 0; i < 400; i++) {
            const float read = (77.0f + (float)(u.level - 13) * 68.0f / 13.0f) / 4.0f;
            u.off = (int)lroundf(4.0f * (scale ? fpvos_air_dbm(&r, read) : read)) - 4 * u.level;
            run(0.1, 1.0);
        }
        printf("a Lite+, its reading %s: %d dBm%s\n", scale ? "by its own scale" : "as quarters", u.level, p.why == FPVOS_PWR_NO_ANSWER ? ", given up" : "");
        assert(scale ? u.level <= 18 && !p.deaf : p.why == FPVOS_PWR_NO_ANSWER && u.level == 26);
    }
    begin(26, 44.0);
    p.rough = 1u;
    for (int i = 0; i < 400; i++) u.off = u.level < 26 ? 12 : 0, run(0.1, 1.0);
    assert(u.level <= 18 && !p.deaf);
    begin(26, 44.0);
    p.rough = 1u;
    u.least = 26;
    run(60.0, 1.0);
    assert(p.why == FPVOS_PWR_NO_ANSWER && p.is == 26);
    /* A deaf Lite+ stuck at 26 asked for 23 (+12 <= OFF_ROUGH=14) must not clear p.deaf */
    begin(26, 44.0);
    p.rough = 1u;
    p.deaf = 2u;
    fpvos_pwr_ask(&p, now, 23, FPVOS_PWR_STRONG);
    fpvos_pwr_said(&p, now + FPVOS_PWR_SAYS_US, 4 * 26);
    assert(p.deaf == 2u);

    /* Not an "up to" setting, or low power while disarmed: nothing at all */
    begin(22, 40.0);
    fpvos_pwr_set(&p, 0, 0);
    run(30.0, 1.0);
    assert(u.asks == 0 && !p.on);
    fpvos_pwr_set(&p, 22, 0);                               /* armed: from the highest */
    run(1.0, 1.0);
    assert(p.on && p.is == 22);

    /* One with less than the setting, and one with more: P1 at "up to 500 mW", Lite+ */
    begin(26, 44.0);
    u.most = u.level = 23;
    u.off = 6;
    run(60.0, 1.0);
    printf("up to 500 mW, but it has 200: %d dBm\n", u.level);
    assert(u.level >= FPVOS_PWR_LEAST && u.level <= 18);
    g_way -= 25.0;
    run(0.3, 1.0);
    assert(u.level == 23);
    /* The same with an amplifier that ends well below, and nothing known of the model: it finds out, and does as if that were the setting */
    for (int most = 16; most <= 23; most++) {
        for (double s = 18.0; s <= 38.0; s += 4.0) {
            begin(26, s + 26.0 - most);
            u.most = u.level = most;
            run(40.0, 1.0);
            const int found = u.level;
            assert(p.top == most && p.is == u.level);
            asks = u.asks;
            run(60.0, 1.0);
            assert(u.level == found && u.asks - asks <= (found == most ? 7 : 1));
            begin(most, s);
            run(40.0, 1.0);
            assert(abs(u.level - found) <= 1);
            begin(26, s + 26.0 - most);                     /* and all of it when the signal is gone, even if a request is lost */
            u.most = u.level = most;
            run(40.0, 1.0);
            g_way -= 25.0;
            u.lose = 1;
            run(3.0, 1.0);
            assert(u.level == most || (u.level == most - 1 && u.level == FPVOS_PWR_LEAST)); /* 1 dB is not worth asking */
        }
    }
    begin(22, 27.0);                                        /* 2 dB down, and the request for all of it is lost: its reports do not tell */
    run(20.0, 0.5);
    assert(u.level == 20);
    g_way -= 15.0;
    u.lose = 1;
    run(0.5, 1.0);
    assert(u.level == 20 && p.is == 22);
    run(1.0, 1.0);
    assert(u.level == 22);
    begin(22, 27.0);                                        /* both lost: then only half bursts that get lost can tell */
    run(20.0, 0.5);
    g_way -= 15.0;
    u.lose = 2;
    run(12.0, 1.0);
    assert(u.level == 20 && p.is == 22);
    seen.halves_bad += 4u;
    run(0.2, 1.0);
    assert(u.level == 22);
    asks = u.asks;
    for (int i = 0; i < 60; i++) seen.halves_bad += 4u, run(1.0, 1.0); /* it goes on: not asked all the time */
    assert(u.asks - asks <= 6);
    /* It was only hot: when it has more again, that is seen, and it is not taken for deaf */
    begin(22, 21.0);
    u.most = u.level = 18;
    run(15.0, 0.2);
    assert(p.top == 18);
    u.most = u.level = 22;
    run(2.0, 0.2);
    assert(p.top == 22 && p.is == 22 && !p.deaf);
    begin(19, 40.0);                                        /* "up to 100 mW" */
    run(30.0, 1.0);
    assert(u.level == FPVOS_PWR_LEAST);

    /* Bench: that level and no other, said again if it is not there */
    begin(22, 10.0);
    fpvos_pwr_set(&p, 22, 17);
    run(2.0, 1.0);
    assert(u.level == 17 && p.why == FPVOS_PWR_FIXED);
    u.level = 22;
    run(3.0, 1.0);
    assert(u.level == 17);

    /* The receiver is deaf for a moment: no bursts, no decision */
    begin(22, 34.0);
    run(20.0, 1.0);
    asks = u.asks;
    for (int i = 0; i < 40; i++) assert(!fpvos_pwr_step(&p, now += 50000u, &seen));
    /* Rate-degraded or strained link: never step down while degraded; restore on severe degradation;
     * strained at 26 dBm & >= 42 dB SNR allows PA-EVM relief down to 22 dBm only. */
    begin(26, 46.0);
    seen.degraded = 1;
    run(10.0, 1.0);
    assert(u.level == 26);
    seen.degraded = 0;
    seen.strained = 1;
    run(15.0, 1.0);
    assert(u.level == 22); /* PA relief stopped at 22 dBm linear sweet spot */
    seen.strained = 0;
    run(15.0, 1.0);
    assert(u.level <= 18); /* unstrained strong link steps down further */
    seen.degraded = 2;
    run(0.15, 1.0);
    assert(u.level == 26 && p.why == FPVOS_PWR_WEAK);
    seen.degraded = 0;

    /* Live AUTO -> FIXED switch while stepped down: emits one-shot restore to full power and stops */
    begin(26, 46.0);
    run(20.0, 1.0);
    assert(u.level <= 18);
    fpvos_pwr_set(&p, 0, 0);
    const int32_t back = fpvos_pwr_step(&p, now += 50000u, &seen);
    assert(back == 26 && !p.on && p.why == FPVOS_PWR_FIXED);
    assert(fpvos_pwr_step(&p, now += 50000u, &seen) == 0);

    printf("fpvos_air_pwr_test: ok\n");
    return 0;
}
