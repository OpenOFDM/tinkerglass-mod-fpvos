/*
 * fpvos_big.h — the receiver's largest buffers, from the memory the board sets aside for pictures (ION's carveout), which Linux cannot use and
 * which is never full: 441 MB on an N3, of which a flight used 247. Mapped cached it is as fast as any. Where it is not to be had, ordinary memory.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_BIG_H
#define FPVOS_BIG_H
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif
void *fpvos_big_get(size_t bytes, const char *what); /* all zero; NULL: no memory at all */
void fpvos_big_free(void *p);                        /* NULL is allowed */
#ifdef __cplusplus
}
#endif
#endif
