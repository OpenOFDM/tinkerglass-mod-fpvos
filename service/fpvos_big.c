/*
 * fpvos_big.c — the receiver's largest buffers (fpvos_big.h).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#define _GNU_SOURCE
#include "fpvos_big.h"

#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include "tg_fpvos_contract.h"

/* ION as it was before Linux 4.12, which the N3's kernel still speaks: a handle, then a file of it */
struct ion_ask { size_t len, align; unsigned heaps, flags; int handle; };
struct ion_file { int handle, fd; };
#define ION_ALLOC _IOWR('I', 0, struct ion_ask)
#define ION_SHARE _IOWR('I', 4, struct ion_file)
#define ION_CACHED 1u

#define BIG_MOST 16
static struct { void *p; size_t bytes; } big[BIG_MOST]; /* those that are ION's */
static pthread_mutex_t big_mu = PTHREAD_MUTEX_INITIALIZER;

static void *ion_get(size_t bytes) {
    const int dev = TG_FPVOS_ION_DEV[0] ? open(TG_FPVOS_ION_DEV, O_RDWR | O_CLOEXEC) : -1;
    if (dev < 0) return NULL;
    void *p = NULL;
    struct ion_ask ask = { .len = bytes, .align = 4096u, .heaps = 1u << TG_FPVOS_ION_HEAP, .flags = ION_CACHED };
    if (ioctl(dev, ION_ALLOC, &ask) == 0) {
        struct ion_file file = { .handle = ask.handle, .fd = -1 };
        if (ioctl(dev, ION_SHARE, &file) == 0 && file.fd >= 0) {
            p = mmap(NULL, bytes, PROT_READ | PROT_WRITE, MAP_SHARED, file.fd, 0);
            if (p == MAP_FAILED) p = NULL;
            close(file.fd);
        }
    }
    const int why = errno;
    close(dev); /* the handle goes with it: the mapping alone holds the memory, and ends with the program however that ends */
    errno = why;
    return p;
}

void *fpvos_big_get(size_t bytes, const char *what) {
    if (!bytes || bytes > (size_t)1 << 30) return NULL;
    const size_t whole = (bytes + 4095u) & ~(size_t)4095u;
    pthread_mutex_lock(&big_mu);
    int i = 0;
    while (i < BIG_MOST && big[i].p) i++;
    void *p = i < BIG_MOST ? ion_get(whole) : NULL;
    if (p) big[i].p = p, big[i].bytes = whole;
    pthread_mutex_unlock(&big_mu);
    printf("big: %s: %zu kB of %s memory\n", what, whole / 1024u, p ? "the picture" : "ordinary");
    if (!p) return calloc(1, bytes);
    memset(p, 0, whole);
    return p;
}

void fpvos_big_free(void *p) {
    if (!p) return;
    size_t bytes = 0;
    pthread_mutex_lock(&big_mu);
    for (int i = 0; i < BIG_MOST; i++)
        if (big[i].p == p) bytes = big[i].bytes, big[i].p = NULL;
    pthread_mutex_unlock(&big_mu);
    if (bytes) munmap(p, bytes);
    else free(p);
}
