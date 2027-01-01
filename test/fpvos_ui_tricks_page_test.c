/* fpvos_ui_tricks_page_test.c: every trick's animation, edge on as well, the card and all moves of the library are drawn, stay within what they say they touch,
 * and a broken font of the score's is not used. From the repository's root; the directory is for a copy of the fonts.
 *   cc -std=c11 -Wall -Wextra -Werror -O2 -fsanitize=undefined,float-cast-overflow -fno-sanitize-recover=all -Iinclude -Igen service/fpvos_ui_hud.c \
 *      service/fpvos_ui_menu.c service/fpvos_ui_air.c service/ar8030_osd.c service/fpvos_ui_region.c service/fpvos_ui_region_data.c service/fpvos_ui_tricks.c \
 *      service/fpvos_ui_tricks_page.c test/fpvos_ui_tricks_page_test.c -lm -lz -o t && mkdir -p /tmp/fonts && ./t /tmp/fonts
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#undef NDEBUG
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <zlib.h>

#include "fpvos_ui_tricks_page.h"

#define PIXELS ((size_t)FPVOS_UI_HUD_W * FPVOS_UI_HUD_H)
static uint32_t *g_px;
static fpvos_ink g_ink;

static int blank(void) {
    for (size_t i = 0; i < PIXELS; i++) if (g_px[i]) return 0;
    return 1;
}

/* Is the name nearly edge on, so long after the trick? As trick_pose() turns it, over 480 ms */
static int edge_on(int ms, int turns) {
    const float left = 1.0f - (float)ms / 480.0f, rest = left * left * left;
    return ms < 480 && (fabsf(cosf(rest * (float)turns * 6.2831853f)) < 0.04f || fabsf(cosf(rest * 3.14159265f)) < 0.04f);
}

static void tricks(const fpvos_ui_hud *h) {
    int drawn = 0;
    for (int kind = FPVOS_TRICK_FLIP; kind <= FPVOS_TRICK_SIDE_FLIP; kind++) for (int turns = 1; turns <= 3; turns += 2) {
        fpvos_tricks_page *p = fpvos_tricks_page_open(h);
        static fpvos_tricks t;
        static fpvos_trick_view v;
        fpvos_trick k = { .kind = kind, .turns = turns, .dir = turns == 1 ? 1 : -1, .points = fpvos_trick_points(kind, turns) };
        assert(p);
        fpvos_trick_name(kind, turns, k.dir, k.name, sizeof k.name);
        fpvos_tricks_init(&t);
        fpvos_tricks_armed(&t, 1, 1000);
        fpvos_tricks_land(&t, &k, 5000);
        for (int ms = 5000; ms < 9000; ms++) {
            if (ms % (ms < 5480 ? 16 : 90) && !edge_on(ms - 5000, turns)) continue;
            fpvos_tricks_view(&t, ms, &v);
            (void)fpvos_tricks_draw(p, g_px, &g_ink, &v, kind % 3, 0, ms);
            drawn++;
            if (ms % 5 == 0) {
                fpvos_ink_clear(g_px, &g_ink);
                fpvos_ink_reset(&g_ink);
                assert(blank());
            }
        }
        fpvos_tricks_armed(&t, 0, 9000);
        for (int ms = 9000; ms < 9000 + FPVOS_CARD_MS + 200; ms += 900) fpvos_tricks_view(&t, ms, &v), (void)fpvos_tricks_draw(p, g_px, &g_ink, &v, 0, turns == 3, ms);
        fpvos_ink_clear(g_px, &g_ink);
        fpvos_ink_reset(&g_ink);
        assert(blank());
        fpvos_tricks_page_close(p);
    }
    printf("%d pictures of tricks\n", drawn);
}

static void library(const fpvos_ui_hud *h) {
    fpvos_tricks_page *p = fpvos_tricks_page_open(h);
    uint32_t *page = calloc(PIXELS, 4u);
    fpvos_move_count n[FPVOS_MOVES] = { { 0, 0 } };
    assert(p && page);
    n[1] = (fpvos_move_count){ 26, 3 }, n[2] = (fpvos_move_count){ 1000, 12 };
    for (int i = 0; i < FPVOS_MOVES; i++) {
        fpvos_tricks_library(p, page, i % 3, i, n);
        for (float s = 0.0f; s < 6.0f; s += 0.37f) {
            memcpy(g_px, page, PIXELS * 4u);
            fpvos_ink_reset(&g_ink);
            fpvos_tricks_library_fly(p, g_px, &g_ink, i % 3, i, &n[i], s);
            fpvos_ink_copy(g_px, page, &g_ink);
            assert(!memcmp(g_px, page, PIXELS * 4u));
        }
    }
    memset(g_px, 0, PIXELS * 4u);
    fpvos_ink_reset(&g_ink);
    free(page);
    fpvos_tricks_page_close(p);
}

static void copy(const char *dir, const char *name, int at, int value) {
    static uint8_t b[1 << 20];
    char from[300], to[300];
    snprintf(from, sizeof from, "assets/hud_%s.tgf", name), snprintf(to, sizeof to, "%s/hud_%s.tgf", dir, name);
    gzFile z = gzopen(from, "rb"); /* they are packed; the copy is not */
    assert(z);
    const int got = gzread(z, b, sizeof b);
    assert(gzclose(z) == Z_OK && got > 16);
    const size_t n = (size_t)got;
    FILE *f;
    if (at >= 0) b[at] = (uint8_t)value, b[at + 1] = (uint8_t)value;
    assert((f = fopen(to, "wb")) && fwrite(b, 1, n, f) == n && fclose(f) == 0);
}

/* Its letters are then those of the HUD's large font */
static void broken(const char *dir, int good_px) {
    static const char *const names[] = { "small", "mid", "label", "note", "row", "unit", "state", "big", "arena", "s19", "s20", "s23", "s36" };
    static const struct { int at, value; } bad[] = { { 0, 'x' }, { 4, 0 }, { 10, 0 }, { 10, 255 } }; /* its name, its size, none, and more letters than it holds */
    fpvos_ui_letter l;
    for (size_t i = 0; i < sizeof names / sizeof names[0]; i++) copy(dir, names[i], -1, 0);
    for (size_t i = 0; i < sizeof bad / sizeof bad[0]; i++) {
        copy(dir, "trick", bad[i].at, bad[i].value);
        fpvos_ui_hud *h = fpvos_ui_hud_open(dir);
        assert(h && fpvos_ui_hud_letter(h, 'A', &l) && l.px > 0 && l.px != good_px && l.w > 0);
        fpvos_ui_hud_close(h);
    }
}

int main(int argc, char **argv) {
    fpvos_ui_letter l;
    fpvos_ui_hud *h = fpvos_ui_hud_open("assets");
    assert(argc == 2 && h && fpvos_ui_hud_letter(h, 'A', &l) && l.px > 0);
    assert((g_px = calloc(PIXELS, 4u)));
    fpvos_ink_reset(&g_ink);
    tricks(h);
    library(h);
    broken(argv[1], l.px);
    fpvos_ui_hud_close(h);
    free(g_px);
    printf("fpvos_ui_tricks_page_test: ok\n");
    return 0;
}
