/* fpvos_stock_build_test.c — each firmware build gets its own offsets, any other none.
 *   cc -std=c11 -Wall -Wextra -Werror -Iinclude -Igen -Ipreload test/fpvos_stock_build_test.c -o t && ./t
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include "tg_fpvos_contract.h"
#ifdef N3 /* the checked-in header is the Goggles 3's; these are contract.json's for the N3 */
#undef TG_STOCK_MENU_BUILD
#undef TG_STOCK_MENU_SET_GOT
#undef TG_STOCK_MENU_BUILD_2
#undef TG_STOCK_MENU_SET_GOT_2
#undef TG_STOCK_MENU_REC_LITERAL_2
#define TG_STOCK_MENU_BUILD "29024"
#define TG_STOCK_MENU_SET_GOT 1189392
#define TG_STOCK_MENU_BUILD_2 "41539"
#define TG_STOCK_MENU_SET_GOT_2 400176
#define TG_STOCK_MENU_REC_LITERAL_2 1528
#endif
#include "stock_build.h"

int main(void) {
    const stock_build *b;
    char text[200];
    assert(!stock_build_of("") && !stock_build_of(NULL) && !stock_build_of("ro.build.version.incremental=\nro.x=1\n"));
    assert(!stock_build_of("ro.build.version.incremental=99999\n") && !stock_build_of("x.ro.build.version.incremental=" TG_STOCK_MENU_BUILD "\n"));
    snprintf(text, sizeof text, "ro.a=1\nro.build.version.incremental=%s\nro.b=2\n", TG_STOCK_MENU_BUILD);
    b = stock_build_of(text);
    assert(b && b->set_got == TG_STOCK_MENU_SET_GOT && b->rec_literal == TG_STOCK_MENU_REC_LITERAL);
    snprintf(text, sizeof text, "ro.build.version.incremental=%s0\n", TG_STOCK_MENU_BUILD); /* one that only begins like it */
    assert(!stock_build_of(text));
    if (*TG_STOCK_MENU_BUILD_2) {
        snprintf(text, sizeof text, "ro.build.version.incremental=%s\r\n", TG_STOCK_MENU_BUILD_2);
        b = stock_build_of(text);
        assert(b && b->set_got == TG_STOCK_MENU_SET_GOT_2 && b->rec_literal == TG_STOCK_MENU_REC_LITERAL_2 && b->set_got != TG_STOCK_MENU_SET_GOT);
    }
    printf("fpvos_stock_build_test: ok, %s%s%s\n", TG_STOCK_MENU_BUILD, *TG_STOCK_MENU_BUILD_2 ? " and " : "", TG_STOCK_MENU_BUILD_2);
    return 0;
}
