/*
 * stock_build.h — which of the UI builds we know these goggles run, and what differs between them (contract.json, stock_menu).
 *
 * One package is for both firmware versions of the Goggles N3, so this is found out as it runs. On any other build there is none, and what goes by
 * these offsets stays off.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_STOCK_BUILD_H
#define FPVOS_STOCK_BUILD_H

#include <fcntl.h>
#include <stddef.h>
#include <string.h>
#include <unistd.h>

#include "tg_fpvos_contract.h"

typedef struct { const char *build; unsigned set_got, rec_literal; } stock_build;

/* By the text of build.prop, NULL: none of them */
static inline const stock_build *stock_build_of(const char *prop) {
    static const stock_build known[] = {
        { TG_STOCK_MENU_BUILD, TG_STOCK_MENU_SET_GOT, TG_STOCK_MENU_REC_LITERAL },
        { TG_STOCK_MENU_BUILD_2, TG_STOCK_MENU_SET_GOT_2, TG_STOCK_MENU_REC_LITERAL_2 },
    };
    static const char key[] = "ro.build.version.incremental=";
    while (prop) {
        if (!strncmp(prop, key, sizeof key - 1u)) {
            const char *v = prop + sizeof key - 1u;
            const size_t n = strcspn(v, "\r\n");
            for (size_t i = 0; i < sizeof known / sizeof known[0]; i++)
                if (n && strlen(known[i].build) == n && !memcmp(known[i].build, v, n)) return &known[i];
        }
        prop = strchr(prop, '\n');
        if (prop) prop++;
    }
    return NULL;
}

static inline const stock_build *stock_build_here(void) {
    static char buf[16384];
    const int fd = open("/system/build.prop", O_RDONLY | O_CLOEXEC);
    const ssize_t n = fd >= 0 ? read(fd, buf, sizeof buf - 1) : -1;
    if (fd >= 0) close(fd);
    buf[n > 0 ? n : 0] = 0;
    return stock_build_of(buf);
}

#endif
