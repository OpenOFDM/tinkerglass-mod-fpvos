/*
 * fpvos_ui_tricks_page.h — fpvOS's Trick Score over the picture, and its Trick Library: hud/hud_tricks.cpp and hud/hud_trick_library.cpp of kestrel-gnd
 * (github.com/gehee/kestrel-gnd, GPL-3.0), its layout, colours and timings, drawn here by the CPU.
 *
 * Parts of this file are ported from kestrel-gnd, the receiver of fpvOS (https://github.com/gehee/kestrel-gnd):
 * hud/hud_tricks.cpp, hud/hud_trick_library.cpp.
 * Copyright (C) 2026 gehee and the kestrel-gnd contributors.
 * Those parts are free software under the GNU General Public License, version 3, as published by the Free
 * Software Foundation, and come WITHOUT ANY WARRANTY; see LICENSES/GPL-3.0-only.txt. Changed for this mod
 * since 2026-12-31.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later AND GPL-3.0-only
 */
#ifndef FPVOS_UI_TRICKS_PAGE_H
#define FPVOS_UI_TRICKS_PAGE_H

#include "fpvos_layers.h"
#include "fpvos_ui_hud.h"
#include "fpvos_ui_tricks.h"

typedef struct fpvos_tricks_page fpvos_tricks_page; /* the words as drawn, and the sparks under way */
fpvos_tricks_page *fpvos_tricks_page_open(const fpvos_ui_hud *h);
void fpvos_tricks_page_close(fpvos_tricks_page *p);

/* The score over the picture `px`; what it touches is added to `on` (NULL: not wanted). `stats`: Betaflight's own page is up, the flight's card goes to the top.
 * Returns 1 while something moves */
int fpvos_tricks_draw(fpvos_tricks_page *p, uint32_t *px, fpvos_ink *on, const fpvos_trick_view *v, int theme, int stats, int64_t now_ms);

/* The library: the page itself for the trick `sel`, over all of `px`; then, `secs` after it was chosen, the quad flying it and the sticks */
typedef struct { int landed, turns; } fpvos_move_count;
void fpvos_tricks_library(fpvos_tricks_page *p, uint32_t *px, int theme, int sel, const fpvos_move_count count[FPVOS_MOVES]);
void fpvos_tricks_library_fly(fpvos_tricks_page *p, uint32_t *px, fpvos_ink *on, int theme, int sel, const fpvos_move_count *count, float secs);

#endif /* FPVOS_UI_TRICKS_PAGE_H */
