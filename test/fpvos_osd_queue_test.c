/* fpvos_osd_queue_test.c — preload/osd_queue.h. SPDX-License-Identifier: AGPL-3.0-or-later */
#undef NDEBUG
#include <assert.h>
#include <stdio.h>

#include "osd_queue.h"

int main(void) {
    int lost;
    osd_queue q = { 0 };
    assert(osd_queue_empty(&q, 0, &lost) && !lost);

    /* a screen of three: the next one waits until the last is taken */
    osd_queue_push(&q, 3);
    assert(!osd_queue_empty(&q, 10, &lost));
    assert(!osd_queue_took(&q) && !osd_queue_took(&q) && !osd_queue_empty(&q, 1400, &lost));
    assert(!osd_queue_empty(&q, 2800, &lost)); /* slow, but it moved */
    assert(osd_queue_took(&q) && osd_queue_empty(&q, 2810, &lost) && !lost);

    /* one that DJI's queue refused */
    osd_queue_push(&q, 1);
    osd_queue_push(&q, -1);
    assert(osd_queue_empty(&q, 2820, &lost));

    /* stuck: given up after a while, counted on; those taken late do not make it "emptier than empty" */
    osd_queue_push(&q, 2);
    assert(!osd_queue_empty(&q, 3000, &lost) && osd_queue_empty(&q, 2820 + OSD_QUEUE_STUCK_MS, &lost) && lost == 2 && !q.off);
    (void)osd_queue_took(&q), (void)osd_queue_took(&q);
    assert(osd_queue_empty(&q, 4400, &lost) && osd_queue_left(&q) == 0);
    osd_queue_push(&q, 1);
    assert(!osd_queue_empty(&q, 4410, &lost));

    /* the taking is never seen: not used any more, every screen goes in */
    osd_queue n = { 0 };
    assert(osd_queue_empty(&n, 0, &lost));
    osd_queue_push(&n, 5);
    assert(!osd_queue_empty(&n, 100, &lost) && osd_queue_empty(&n, OSD_QUEUE_STUCK_MS, &lost) && lost == 5 && n.off);
    osd_queue_push(&n, 5);
    assert(osd_queue_empty(&n, OSD_QUEUE_STUCK_MS + 1, &lost) && !lost);
    puts("fpvos_osd_queue_test: ok");
    return 0;
}
