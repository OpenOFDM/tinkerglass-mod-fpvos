/* The receiver's large buffers (fpvos_big.h): without ION here, ordinary memory, and the same promises. With -DREAL, on the goggles:
 * ION's, and that what the processor still holds of one does not turn up in the next that has its place.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef REAL
#include "tg_fpvos_contract.h"
#undef TG_FPVOS_ION_DEV
#define TG_FPVOS_ION_DEV "/nonexistent/ion"
#endif
#include "../service/fpvos_big.c"
#undef NDEBUG
#include <assert.h>
#include <stdint.h>

#define MB ((size_t)1 << 20)

static int zero(const uint8_t *p, size_t n) {
    for (size_t i = 0; i < n; i++)
        if (p[i]) return 0;
    return 1;
}

int main(void) {
    assert(!fpvos_big_get(0, "nothing"));
    assert(!fpvos_big_get((size_t)2 << 30, "too much"));
    fpvos_big_free(NULL);
    for (int round = 0; round < 3; round++) {
        uint8_t *a = fpvos_big_get(8 * MB + 5u, "a"), *b = fpvos_big_get(3 * MB, "b");
        assert(a && b && zero(a, 8 * MB + 5u) && zero(b, 3 * MB));
        memset(a, 0xa5, 8 * MB + 5u), memset(b, 0x5a, 3 * MB); /* one does not reach into the other */
        assert(a[0] == 0xa5 && a[8 * MB + 4u] == 0xa5 && b[0] == 0x5a && b[3 * MB - 1u] == 0x5a);
#ifdef REAL
        assert(big[0].p == a && big[1].p == b);
#else
        assert(!big[0].p);
#endif
        fpvos_big_free(a), fpvos_big_free(b);
        for (int i = 0; i < BIG_MOST; i++) assert(!big[i].p);
    }
    /* more than there is a place for: still memory, and each can be given back */
    void *many[BIG_MOST + 4];
    for (int i = 0; i < BIG_MOST + 4; i++) assert((many[i] = fpvos_big_get(5000u, "many")) && zero(many[i], 5000u));
    for (int i = 0; i < BIG_MOST + 4; i++) fpvos_big_free(many[i]);
#ifdef REAL
    for (int round = 0; round < 12; round++) { /* written cached, given back at once, had again past the cache */
        uint8_t *a = fpvos_big_get(8 * MB, "written");
        memset(a, 0x77, 8 * MB);
        fpvos_big_free(a);
        const int dev = open(TG_FPVOS_ION_DEV, O_RDWR);
        struct ion_ask ask = { .len = 8 * MB, .align = 4096u, .heaps = 1u << TG_FPVOS_ION_HEAP, .flags = 0u };
        assert(dev >= 0 && ioctl(dev, ION_ALLOC, &ask) == 0);
        struct ion_file file = { .handle = ask.handle, .fd = -1 };
        assert(ioctl(dev, ION_SHARE, &file) == 0);
        uint64_t *p = mmap(NULL, 8 * MB, PROT_READ | PROT_WRITE, MAP_SHARED, file.fd, 0);
        assert(p != MAP_FAILED);
        for (size_t i = 0; i < MB; i++) p[i] = i * 0x9e3779b97f4a7c15u;
        uint8_t *push = malloc(8 * MB); /* everything else out of the cache: anything left of `a` would be written over p now */
        for (int k = 0; k < 3; k++) memset(push, k, 8 * MB);
        for (size_t i = 0; i < MB; i++) assert(p[i] == i * 0x9e3779b97f4a7c15u);
        free(push), munmap(p, 8 * MB), close(file.fd), close(dev);
    }
    printf("nothing of a buffer given back came after it\n");
#endif
    printf("fpvos_big: ok\n");
    return 0;
}
