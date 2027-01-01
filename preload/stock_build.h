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

#include <stddef.h>
#include <stdio.h>
#include <string.h>
#if defined(__ANDROID__)
#include <sys/system_properties.h>
#endif

#include "tg_fpvos_contract.h"

typedef struct { const char *build; unsigned set_got, rec_literal; } stock_build;

static inline const stock_build *stock_build_match(const char *v, size_t n) {
    static const stock_build known[] = {
        { TG_STOCK_MENU_BUILD, TG_STOCK_MENU_SET_GOT, TG_STOCK_MENU_REC_LITERAL },
        { TG_STOCK_MENU_BUILD_2, TG_STOCK_MENU_SET_GOT_2, TG_STOCK_MENU_REC_LITERAL_2 },
    };
    if (!v || !n) return NULL;
    for (size_t i = 0; i < sizeof known / sizeof known[0]; i++)
        if (strlen(known[i].build) == n && !memcmp(known[i].build, v, n)) return &known[i];
    return NULL;
}

/* By the text of build.prop, NULL: none of them */
static inline const stock_build *stock_build_of(const char *prop) {
    static const char key[] = "ro.build.version.incremental=";
    while (prop) {
        if (!strncmp(prop, key, sizeof key - 1u)) {
            const char *v = prop + sizeof key - 1u;
            const stock_build *b = stock_build_match(v, strcspn(v, "\r\n"));
            if (b) return b;
        }
        prop = strchr(prop, '\n');
        if (prop) prop++;
    }
    return NULL;
}

/* On Android read the property directly (no 16 KB buffer, no build.prop I/O); else scan build.prop line by line. */
static inline const stock_build *stock_build_here(void) {
#if defined(__ANDROID__)
    char val[PROP_VALUE_MAX];
    const int n = __system_property_get("ro.build.version.incremental", val);
    if (n > 0) return stock_build_match(val, (size_t)n);
#endif
    FILE *f = fopen("/system/build.prop", "re");
    if (!f) return NULL;
    char line[256];
    const stock_build *b = NULL;
    while (!b && fgets(line, sizeof line, f)) b = stock_build_of(line);
    fclose(f);
    return b;
}

#endif
