/*
 * osd_queue.h — how many of our OSD messages DJI's UI has not taken yet, counted at both ends of its queue.
 *
 * push() and took() from any thread, empty() from the feed thread only. If the count is wrong (nothing is taken for
 * OSD_QUEUE_STUCK_MS) it begins anew; if nothing was ever seen being taken, it is not used any more.
 *
 * From open-avatar (preload/osd_feed.c). Header-only so a host test can drive it. SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_OSD_QUEUE_H
#define FPVOS_OSD_QUEUE_H

#include <stdint.h>

#define OSD_QUEUE_STUCK_MS 1500

typedef struct {
    int in, out;                /* atomic */
    int seen, off;              /* the feed thread's: `out` when it last moved, and */
    int64_t since;              /* when that was */
} osd_queue;

static inline int osd_queue_left(osd_queue *q) {
    return __atomic_load_n(&q->in, __ATOMIC_ACQUIRE) - __atomic_load_n(&q->out, __ATOMIC_ACQUIRE);
}
/* Before a message goes in, so that it is never taken before it is counted; undo with push(q, -1) */
static inline void osd_queue_push(osd_queue *q, int n) { __atomic_add_fetch(&q->in, n, __ATOMIC_ACQ_REL); }
/* One was taken. Returns 1 if it was the last. */
static inline int osd_queue_took(osd_queue *q) {
    return __atomic_add_fetch(&q->out, 1, __ATOMIC_ACQ_REL) >= __atomic_load_n(&q->in, __ATOMIC_ACQUIRE);
}
/* May the next screen go in? *lost: so many were given up, 0 nearly always */
static inline int osd_queue_empty(osd_queue *q, int64_t now, int *lost) {
    *lost = 0;
    if (q->off) return 1;
    const int out = __atomic_load_n(&q->out, __ATOMIC_ACQUIRE), left = __atomic_load_n(&q->in, __ATOMIC_ACQUIRE) - out;
    if (left <= 0 || out != q->seen) {
        q->seen = out;
        q->since = now;
    }
    if (left < 0) osd_queue_push(q, -left); /* given up before, and taken after all */
    if (left <= 0) return 1;
    if (now - q->since < OSD_QUEUE_STUCK_MS) return 0;
    *lost = left;
    osd_queue_push(q, -left);
    q->since = now;
    q->off = out == 0;
    return 1;
}

#endif /* FPVOS_OSD_QUEUE_H */
