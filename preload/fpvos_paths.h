/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Where the mod's files are, on both goggles (as paths.h of OpenOFDM). Goggles 3: the versioned layout under
 * TG_PATH_CURRENT. Goggles N3: the installed version's directory comes in TG_CURRENT_DIR (from the boot launcher, passed on to
 * apps by core.menu). Up to tinkerglass 0.4 the programs were flat /vendor/tg_fpvos_* files there; since "Unify N3 onto versioned
 * layout" (dff56f7b, 2026-12-30) it is as on the Goggles 3, and the flat files are removed. */
#ifndef FPVOS_PATHS_H
#define FPVOS_PATHS_H
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include "tg_contract.h"
#include "tg_fpvos_contract.h"

static inline const char *fpvos_current_dir(void)
{
    const char *e = getenv("TG_CURRENT_DIR");
    return e && e[0] == '/' ? e : TG_PATH_CURRENT;
}

/* The fpvos_view program; mod_dir: the mod's own directory */
static inline const char *fpvos_view_bin(char *out, size_t n, const char *mod_dir)
{
    if (TG_PATHS_VIEW_BIN[0] != '/') snprintf(out, n, "%s/%s", mod_dir, TG_PATHS_VIEW_BIN);
    else if (access(TG_PATHS_VIEW_BIN, X_OK) == 0) snprintf(out, n, "%s", TG_PATHS_VIEW_BIN);
    else snprintf(out, n, "%s/bin/fpvos_view", mod_dir);
    return out;
}
#endif
