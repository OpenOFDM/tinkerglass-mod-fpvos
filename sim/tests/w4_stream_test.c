/* SPDX-License-Identifier: MIT */
/*
 * w4_stream_test.c — Wave 4: the bridge itself receives the air unit.
 *
 * The other tests submit the DSP's and the CP's jobs themselves. Here s2_bridge_stream_duplex() runs, and the
 * real dsp/m7/ap_fpvos.c finds the bursts that sim_air sends, follows them, has them decoded and sends the
 * half bursts to the host, which counts them:
 *   - 20 and 40 MHz, MCS 6, 8 and 10: none is wrong or missing, and hardly any needs the error correction
 *   - changes 20 <-> 40 MHz at MCS 8, with the order given to the bridge as the air unit announces them: none
 *     is wrong, and the bridge never has to search for the air unit again
 *
 * Each case is a process of its own, because the firmware's statics are only right once after the start. As many
 * run at a time as there are processors. `w4_stream_test NAME` runs the cases whose name begins so.
 *
 * Not here: 5 and 10 MHz, the login (w4_stream_ap.c begins behind it), replies that reach the air unit, fading.
 */
#define _POSIX_C_SOURCE 200809L

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

#include "s2_bus.h"
#include "s2_clock.h"
#include "s2_mmio.h"
#include "sim_air.h"
#include "sim_ap.h"
#include "sim_channel.h"
#include "sim_cp.h"
#include "sim_dsp.h"
#include "sim_l1c.h"
#include "sim_sched.h"
#include "sim_usb.h"

#include "ar8030_rx_wide.h"
#include "fpvos_burst.h"
#include "fpvos_cp_mrc.h"
#include "fpvos_l1c_lite.h"
#include "s2_loader.h"
#include "tg_fpvos_contract.h"
#include "w4_stream_ap.h"

#if defined(FPVOS_SIM_BOARD_N3) && (FPVOS_SIM_BOARD_N3 != 0)
#define TEST_BOARD      S2_BOARD_N3
#define TEST_BOARD_NAME "N3(zv300)"
#else
#define TEST_BOARD      S2_BOARD_G3
#define TEST_BOARD_NAME "G3(zv902)"
#endif

#define CH15_FREQ_MHZ 5839u
#define MS            ((uint64_t)S2_CLK_BB_TICKS_SF)
#define BEGIN_MS      40u   /* by then the bridge has to have started the DSP */
#define EACH_MS       100u  /* between two changes of width */
#define WALL_S        150u  /* a case that hangs is killed */

typedef struct stream_case {
    const char *name;
    uint32_t    mhz, to;    /* `to`: the other width, 0: it stays */
    int         mcs;
    uint32_t    ms;
    uint8_t     seed;       /* of all that the air unit sends and of the noise */
    double      loss_db;    /* between the two */
} stream_case_t;

static const stream_case_t k_cases[] = {
    { "20 MHz MCS 6",  20u, 0u, 6,  250u, 1u, 70.0 },
    { "20 MHz MCS 8",  20u, 0u, 8,  250u, 2u, 70.0 },
    { "20 MHz MCS 10", 20u, 0u, 10, 250u, 3u, 70.0 },
    { "40 MHz MCS 6",  40u, 0u, 6,  250u, 4u, 70.0 },
    { "40 MHz MCS 8",  40u, 0u, 8,  250u, 5u, 70.0 },
    { "40 MHz MCS 10", 40u, 0u, 10, 250u, 6u, 70.0 },
    /* Not weak yet, but no longer so strong that it hides a header that is not quite as on the air */
    { "20 MHz far",    20u, 0u, 10, 250u, 7u, 85.0 },
    { "40 MHz far",    40u, 0u, 10, 250u, 8u, 85.0 },
    { "changes 1",     20u, 40u, 8, 460u, 11u, 70.0 },
    { "changes 2",     40u, 20u, 8, 460u, 12u, 70.0 },
    { "changes 3",     20u, 40u, 8, 460u, 13u, 70.0 },
    { "changes 4",     40u, 20u, 8, 460u, 14u, 70.0 },
    { "changes 5",     20u, 40u, 8, 460u, 15u, 70.0 },
    { "changes 6",     40u, 20u, 8, 460u, 16u, 70.0 },
};
#define N_CASES (sizeof(k_cases) / sizeof(k_cases[0]))

static const stream_case_t *g_case;
static uint64_t     g_t0, g_begun_at, g_end, g_next_change;
static uint32_t     g_mhz, g_sent0, g_sent, g_changes, g_finds, g_overruns;
static uint32_t     g_right, g_wrong, g_unread; /* half bursts */
static uint32_t     g_passes; /* of the error correction, over all pairs of code words */
static volatile int g_stop;

#define CHECK(cond) do { \
    if (!(cond)) { \
        fprintf(stderr, "FAIL w4_stream_test [%s] %s: %s:%d: %s\n", TEST_BOARD_NAME, g_case->name, __FILE__, __LINE__, #cond); \
        sim_sched_dump_state(); \
        exit(1); \
    } \
} while (0)

static uint32_t rate_of_mcs(int mcs)
{
    for (uint32_t r = 0u; r < AR8030_RATES_WIDE; r++) {
        if (ar8030_rates_wide[r] == mcs) return r;
    }
    return 0u;
}

static bool boot_ready_pred(void *ctx)
{
    (void)ctx;
    struct fpvos_l1c_mbox l1c;
    struct fpvos_cp_ctrl  cp;
    if (s2_bus_read(FPVOS_L1C_MBOX_GLOBAL, &l1c, sizeof(l1c)) != 0) return false;
    if (s2_bus_read((uint32_t)TG_S2DSP_CP_CTRL_GLOBAL, &cp, sizeof(cp)) != 0) return false;
    return l1c.magic == FPVOS_L1C_MAGIC && l1c.afe_locked == 1u &&
           cp.magic == FPVOS_CP_MRC_MAGIC && cp.ready == 1u && sim_usb_is_enumerated();
}

static void air_sched_tick(uint64_t now_bb64, void *ctx)
{
    (void)ctx;
    sim_air_step(now_bb64);
}

static void look(void)
{
    w4_ap_state_t now;
    w4_ap_look(&now);
    if (now.finds > g_finds) g_finds = now.finds;
    if (now.overruns > g_overruns) g_overruns = now.overruns;
}

/* What the bridge sends to the host */
static int on_slot(const uint8_t *slot, void *ctx)
{
    (void)ctx;
    uint32_t len;
    memcpy(&len, slot + 28, sizeof(len));
    if (len == S2_FIQ_BURST_BYTES && g_begun_at && !g_stop) {
        uint32_t head[FPVOS_BURST_HEAD_WORDS];
        memcpy(head, slot + 64 + 4 * FPVOS_BURST_HEAD, sizeof(head));
        const uint32_t pairs = head[FPVOS_BURST_H_PAIRS];
        if (head[FPVOS_BURST_H_RATE] != rate_of_mcs(g_case->mcs) + 1u || !pairs || pairs > FPVOS_BURST_PAIRS) {
            if (g_right) g_unread++; /* the first burst after the start can be lost */
        } else {
            uint32_t bad = 0u;
            for (uint32_t p = 0u; p < pairs; p++) {
                bad |= fpvos_burst_fails(head[FPVOS_BURST_H_FAILS + p]);
                g_passes += fpvos_burst_took(head[FPVOS_BURST_H_FAILS + p]);
            }
            if (bad) g_wrong++;
            else     g_right++;
        }
    }
    return 0;
}

/* Called all the time: what the host does, and the test's clock */
static int on_pull(void *ctx, s2_duplex_pkt *pk)
{
    (void)ctx; (void)pk;
    const uint64_t t = s2_clock_bb_ticks64();
    if (!g_begun_at) {
        if (t > g_t0 + 2u * MS && w4_ap_begin(g_mhz, rate_of_mcs(g_case->mcs), g_case->mhz > g_case->to ? g_case->mhz : g_case->to)) {
            g_begun_at    = t;
            g_sent0       = sim_air_stats()->dl_bursts_tx;
            g_end         = t + g_case->ms * MS;
            g_next_change = t + 60u * MS;
        } else if (t > g_t0 + BEGIN_MS * MS) {
            g_stop = 1;
        }
        return 0;
    }
    look();
    if (g_stop) return 0;
    if (t >= g_end) {
        g_sent = 2u * (sim_air_stats()->dl_bursts_tx - g_sent0);
        g_stop = 1;
    } else if (g_case->to && t >= g_next_change) {
        g_mhz = g_mhz == g_case->mhz ? g_case->to : g_case->mhz;
        g_next_change += EACH_MS * MS;
        g_changes++;
        w4_ap_width(g_mhz);
        sim_air_request_width((uint8_t)g_mhz, 2u);
    }
    return 0;
}

static void run_case(const stream_case_t *c)
{
    g_case = c;
    g_mhz  = c->mhz;

    sim_sched_cfg_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.board            = TEST_BOARD;
    cfg.enable_cp        = true;
    cfg.enable_dsp       = true;
    cfg.enable_fast_mode = true;
    cfg.seed             = c->seed;
    cfg.max_wall_ms      = WALL_S * 1000u;
    cfg.yield_nop_stride = 64u;
    CHECK(sim_sched_init(&cfg) == 0);
    CHECK(sim_dsp_init(NULL) == 0);
    CHECK(sim_usb_init() == 0);

    sim_rf_params_t rf;
    memset(&rf, 0, sizeof(rf));
    rf.freq_khz        = CH15_FREQ_MHZ * 1000u;
    rf.noise_floor_dbm = -100.0;
    rf.path_loss_db    = c->loss_db;
    rf.cfo_hz          = SIM_RX_LO_CFO_HZ;
    CHECK(sim_chan_init(c->seed, TEST_BOARD, &rf) == 0);

    /* The address's bytes XOR to 0: symbol 0 is then the same with and without a link */
    sim_air_cfg_t air;
    memset(&air, 0, sizeof(air));
    air.air_addr[0] = 0x11u;
    air.air_addr[1] = 0x22u;
    air.air_addr[2] = c->seed;
    air.air_addr[3] = (uint8_t)(0x11u ^ 0x22u ^ c->seed);
    sim_dsp_set_air_id(0u);
    air.init_channel         = 15u;
    air.init_width_mhz       = (uint8_t)c->mhz;
    air.init_mcs             = (int8_t)c->mcs;
    air.tx_power_dbm         = 14;
    air.armed                = true;
    air.enable_video_pattern = true;
    CHECK(sim_air_init(&air, &rf) == 0);

    CHECK(sim_ap_start() == 0);
    CHECK(sim_sched_run_until(boot_ready_pred, NULL, 150u * MS) == 0);
    s2_rx_stats rxs;
    memset(&rxs, 0, sizeof(rxs));
    CHECK(s2_bridge_tune_5g(CH15_FREQ_MHZ, 0x1000u, &rxs, 5000) == 0);
    uint8_t boot_stub[128], img_stub[512];
    memset(boot_stub, 0x11, sizeof(boot_stub));
    memset(img_stub, 0x22, sizeof(img_stub));
    CHECK(s2_bridge_dsp_image(boot_stub, sizeof(boot_stub), img_stub, sizeof(img_stub)) == 0);
    sim_sched_set_air_cb(air_sched_tick, NULL);

    g_t0 = s2_clock_bb_ticks64();
    uint32_t frames = 0u;
    (void)s2_bridge_stream_duplex(1u | S2_STREAM_F_RING | S2_STREAM_F_DDC | S2_STREAM_F_QUAD, S2_DUPLEX_CONTINUOUS,
                                  on_slot, NULL, on_pull, NULL, &g_stop, &frames, 5000);

    printf("w4_stream_test [%s] %-13s: %u half bursts sent, %u right, %u wrong, %u unread; %u changes, %u searches, %u overruns, %.1f passes a half\n",
           TEST_BOARD_NAME, c->name, g_sent, g_right, g_wrong, g_unread, g_changes, g_finds, g_overruns,
           (double)g_passes / (g_right + g_wrong ? g_right + g_wrong : 1u));
    fflush(stdout);
    CHECK(g_begun_at != 0u);
    CHECK(g_stop); /* the stream did not end by itself */
    CHECK(!s2_bus_last_fault()->triggered);
    CHECK(!sim_ap_is_faulted() && !sim_cp_is_faulted() && !sim_l1c_is_faulted());
    CHECK(s2_mmio_stats()->cold_sw_violations == 0u && s2_mmio_stats()->pmu_lock_violations == 0u);
    CHECK(g_wrong == 0u && g_unread == 0u);
    CHECK(g_right + 4u >= g_sent); /* the first burst, and the last one, still on its way */
    CHECK(g_passes <= g_right);    /* a signal like these needs hardly any correction */
    CHECK(g_finds <= 1u);          /* the one at the start */
    CHECK(sim_air_stats()->width_switches == g_changes);
    exit(0);
}

int main(int argc, char **argv)
{
    const char *only = argc > 1 ? argv[1] : "";
    long at_a_time = sysconf(_SC_NPROCESSORS_ONLN);
    if (at_a_time < 1) at_a_time = 1;

    long     running = 0;
    unsigned ran = 0u, failed = 0u;
    for (size_t i = 0u; i < N_CASES || running > 0;) {
        if (i < N_CASES && running < at_a_time) {
            const stream_case_t *c = &k_cases[i++];
            if (strncmp(c->name, only, strlen(only)) != 0) continue;
            fflush(NULL);
            const pid_t pid = fork();
            if (pid < 0) {
                perror("fork");
                return 1;
            }
            if (pid == 0) {
                alarm(WALL_S);
                run_case(c);
            }
            running++;
            ran++;
            continue;
        }
        int st = 0;
        if (wait(&st) < 0) return 1;
        running--;
        if (WIFSIGNALED(st)) fprintf(stderr, "FAIL w4_stream_test [%s]: a case ended by signal %d\n", TEST_BOARD_NAME, WTERMSIG(st));
        if (!WIFEXITED(st) || WEXITSTATUS(st) != 0) failed++;
    }
    if (failed || !ran) {
        fprintf(stderr, "w4_stream_test [%s]: FAIL (%u of %u cases)\n", TEST_BOARD_NAME, failed, ran);
        return 1;
    }
    printf("w4_stream_test [%s]: PASS (%u cases)\n", TEST_BOARD_NAME, ran);
    return 0;
}
