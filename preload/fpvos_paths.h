/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Where the mod's files are, on both goggles (as paths.h of OpenOFDM). Goggles 3: the versioned layout under
 * TG_PATH_CURRENT. Goggles N3: the installed version's directory comes in TG_CURRENT_DIR (from the boot launcher, passed on to
 * apps by core.menu). Up to tinkerglass 0.4 the programs were flat /vendor/tg_* files there; since "Unify N3 onto versioned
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

/* The fpvos_view program; mod_dir: the mod's own directory, flat: TG_PATHS_VIEW_BIN */
static inline const char *fpvos_view_bin_at(char *out, size_t n, const char *mod_dir, const char *flat)
{
    if (flat[0] != '/') snprintf(out, n, "%s/%s", mod_dir, flat);
    else if (access(flat, X_OK) == 0) snprintf(out, n, "%s", flat);
    else snprintf(out, n, "%s/bin/fpvos_view", mod_dir);
    return out;
}

static inline const char *fpvos_view_bin(char *out, size_t n, const char *mod_dir)
{
    return fpvos_view_bin_at(out, n, mod_dir, TG_PATHS_VIEW_BIN);
}

/* tinkerglass's tgd binary across flat (/vendor/tg_tgd) and versioned layouts.
 * Older tinkerglass SDKs (<= 0.4) defined TG_PATH_CURRENT as /data/tinkerglass/current on zv300,
 * which tinkerglass 0.5 removes; fall back to TG_PATH_VENDOR_ROOT "/current/" TG_FILE_TGD when neither
 * the flat path nor <fpvos_current_dir()>/<TG_FILE_TGD> is executable. */
static inline const char *fpvos_tgd_bin_at(char *out, size_t n, const char *flat)
{
    if (access(flat, X_OK) == 0) {
        snprintf(out, n, "%s", flat);
        return out;
    }
    snprintf(out, n, "%s/" TG_FILE_TGD, fpvos_current_dir());
    if (access(out, X_OK) == 0) return out;
    snprintf(out, n, "%s/current/" TG_FILE_TGD, TG_PATH_VENDOR_ROOT);
    return out;
}

static inline const char *fpvos_tgd_bin(char *out, size_t n)
{
    return fpvos_tgd_bin_at(out, n, TG_PATHS_TGD);
}
#endif
