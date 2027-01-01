/* SPDX-License-Identifier: MIT */
/*
 * sim_ap.c — Cooperative pthread wrapper around dsp/m7/ap_fpvos.c (s2_ap_sim_entry).
 */
#define _POSIX_C_SOURCE 200809L

#include "sim_ap.h"
#include "../hal/s2_bus.h"

#include <pthread.h>
#include <stdatomic.h>
#include <stdbool.h>

extern int s2_ap_sim_entry(void);

typedef enum {
    SIM_TURN_SCHED = 0,
    SIM_TURN_AP    = 1,
} sim_turn_t;

struct sim_ap_ctx {
    pthread_mutex_t mu;
    pthread_cond_t  cv;
    pthread_t       thread;
    bool            thread_created;
    bool            ap_exited;
    sim_turn_t      turn;
    int             exit_code;
    _Atomic bool    stop_requested;
    _Atomic bool    faulted;
    _Atomic bool    active;
};

static struct sim_ap_ctx g_ap = {
    .mu             = PTHREAD_MUTEX_INITIALIZER,
    .cv             = PTHREAD_COND_INITIALIZER,
    .thread_created = false,
    .ap_exited      = false,
    .turn           = SIM_TURN_SCHED,
    .exit_code      = 0,
    .stop_requested = false,
    .faulted        = false,
    .active         = false,
};

static _Thread_local bool g_is_ap_thread = false;

static void *ap_thread_main(void *arg)
{
    (void)arg;
    g_is_ap_thread = true;

    pthread_mutex_lock(&g_ap.mu);
    while (g_ap.turn != SIM_TURN_AP &&
           !atomic_load_explicit(&g_ap.stop_requested, memory_order_acquire)) {
        pthread_cond_wait(&g_ap.cv, &g_ap.mu);
    }
    if (atomic_load_explicit(&g_ap.stop_requested, memory_order_acquire)) {
        g_ap.ap_exited = true;
        g_ap.turn      = SIM_TURN_SCHED;
        atomic_store_explicit(&g_ap.active, false, memory_order_release);
        pthread_cond_signal(&g_ap.cv);
        pthread_mutex_unlock(&g_ap.mu);
        return NULL;
    }
    pthread_mutex_unlock(&g_ap.mu);

    s2_bus_set_current_core(S2_CORE_AP);
    int rc = s2_ap_sim_entry();
    s2_bus_flush_mmio();
    s2_bus_set_current_core(S2_CORE_HOST);

    pthread_mutex_lock(&g_ap.mu);
    g_ap.exit_code = rc;
    g_ap.ap_exited = true;
    g_ap.turn      = SIM_TURN_SCHED;
    atomic_store_explicit(&g_ap.active, false, memory_order_release);
    pthread_cond_signal(&g_ap.cv);
    pthread_mutex_unlock(&g_ap.mu);
    return NULL;
}

int sim_ap_start(void)
{
    pthread_mutex_lock(&g_ap.mu);
    if (g_ap.thread_created && !g_ap.ap_exited) {
        pthread_mutex_unlock(&g_ap.mu);
        return 0;
    }
    if (g_ap.thread_created && g_ap.ap_exited) {
        pthread_t old = g_ap.thread;
        g_ap.thread_created = false;
        pthread_mutex_unlock(&g_ap.mu);
        (void)pthread_join(old, NULL);
        pthread_mutex_lock(&g_ap.mu);
    }

    g_ap.ap_exited = false;
    g_ap.turn      = SIM_TURN_SCHED;
    g_ap.exit_code = 0;
    atomic_store_explicit(&g_ap.stop_requested, false, memory_order_release);
    atomic_store_explicit(&g_ap.faulted, false, memory_order_release);

    if (pthread_create(&g_ap.thread, NULL, ap_thread_main, NULL) != 0) {
        atomic_store_explicit(&g_ap.active, false, memory_order_release);
        pthread_mutex_unlock(&g_ap.mu);
        return -1;
    }
    g_ap.thread_created = true;
    atomic_store_explicit(&g_ap.active, true, memory_order_release);
    pthread_mutex_unlock(&g_ap.mu);
    return 0;
}

void sim_ap_request_stop(void)
{
    atomic_store_explicit(&g_ap.stop_requested, true, memory_order_release);
    pthread_mutex_lock(&g_ap.mu);
    pthread_cond_broadcast(&g_ap.cv);
    pthread_mutex_unlock(&g_ap.mu);
}

void sim_ap_join(void)
{
    if (g_is_ap_thread) return;

    atomic_store_explicit(&g_ap.stop_requested, true, memory_order_release);

    pthread_mutex_lock(&g_ap.mu);
    if (!g_ap.thread_created) {
        atomic_store_explicit(&g_ap.active, false, memory_order_release);
        pthread_mutex_unlock(&g_ap.mu);
        return;
    }

    /* Hand turns back to AP until it observes stop_requested and unwinds cleanly. */
    while (!g_ap.ap_exited) {
        if (g_ap.turn == SIM_TURN_SCHED) {
            g_ap.turn = SIM_TURN_AP;
            pthread_cond_signal(&g_ap.cv);
        }
        pthread_cond_wait(&g_ap.cv, &g_ap.mu);
    }

    pthread_t th = g_ap.thread;
    g_ap.thread_created = false;
    g_ap.turn           = SIM_TURN_SCHED;
    atomic_store_explicit(&g_ap.active, false, memory_order_release);
    pthread_mutex_unlock(&g_ap.mu);

    (void)pthread_join(th, NULL);
}

bool sim_ap_is_faulted(void)
{
    return atomic_load_explicit(&g_ap.faulted, memory_order_acquire);
}

bool sim_ap_is_active(void)
{
    return atomic_load_explicit(&g_ap.active, memory_order_acquire);
}

bool sim_ap_is_current_thread(void)
{
    return g_is_ap_thread;
}

bool sim_ap_is_stop_requested(void)
{
    return atomic_load_explicit(&g_ap.stop_requested, memory_order_acquire);
}

bool sim_ap_step_turn(void)
{
    if (g_is_ap_thread) return false;

    pthread_mutex_lock(&g_ap.mu);
    if (!g_ap.thread_created || g_ap.ap_exited) {
        atomic_store_explicit(&g_ap.active, false, memory_order_release);
        pthread_mutex_unlock(&g_ap.mu);
        return false;
    }

    g_ap.turn = SIM_TURN_AP;
    pthread_cond_signal(&g_ap.cv);
    while (g_ap.turn != SIM_TURN_SCHED && !g_ap.ap_exited) {
        pthread_cond_wait(&g_ap.cv, &g_ap.mu);
    }

    bool alive = !g_ap.ap_exited;
    pthread_mutex_unlock(&g_ap.mu);
    return alive;
}

void sim_ap_yield_to_sched(void)
{
    if (!g_is_ap_thread) return;

    s2_bus_flush_mmio();
    s2_bus_set_current_core(S2_CORE_HOST);

    pthread_mutex_lock(&g_ap.mu);
    g_ap.turn = SIM_TURN_SCHED;
    pthread_cond_signal(&g_ap.cv);
    while (g_ap.turn != SIM_TURN_AP) {
        pthread_cond_wait(&g_ap.cv, &g_ap.mu);
    }
    pthread_mutex_unlock(&g_ap.mu);

    s2_bus_set_current_core(S2_CORE_AP);
}

void sim_ap_mark_faulted(void)
{
    atomic_store_explicit(&g_ap.faulted, true, memory_order_release);
}

int sim_ap_exit_code(void)
{
    pthread_mutex_lock(&g_ap.mu);
    int rc = g_ap.exit_code;
    pthread_mutex_unlock(&g_ap.mu);
    return rc;
}
