#!/usr/bin/env bash
# Stage kestrel/ (libkestrel_goggles.a, goggles.h, kestrel/assets/*) from gehee/kestrel-gnd@goggles3
# matching fpvOS's 3-stage kestrel.sh pipeline, so TinkerGlass can pack both DJI Goggles 3 (zv902)
# and DJI Goggles N3 (zv300).
#
# Usage:
#   NDK=/path/to/android-ndk ART=/path/to/art tools/build_kestrel.sh
#   cd /path/to/tinkerglass && mkdir -p mods-external && ln -sfn /path/to/tinkerglass-mod-fpvos mods-external/fpvos
#   pnpm tg dev pack --dir=/path/to/tinkerglass-mod-fpvos --platform=zv902
#   pnpm tg dev pack --dir=/path/to/tinkerglass-mod-fpvos --platform=zv300
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
KESTREL_SRC="${KESTREL_SRC:-$ROOT/../kestrel-gnd}"
KESTREL_BRANCH="${KESTREL_BRANCH:-goggles3}"
BUILD_DIR="${BUILD_DIR:-$ROOT/.kestrel-build}"
OUT_DIR="$ROOT/kestrel"
ART="${ART:-}" # optional dir with ChakraPetch-SemiBold.ttf, background.png, OFL.txt
KG_LABEL="${KG_LABEL:-2026.12}"

if [ ! -d "$KESTREL_SRC/.git" ]; then
  echo "Cloning gehee/kestrel-gnd ($KESTREL_BRANCH) into $KESTREL_SRC ..."
  git clone --depth=1 --branch "$KESTREL_BRANCH" https://github.com/gehee/kestrel-gnd.git "$KESTREL_SRC"
fi
for p in "$ROOT"/tools/patches/kestrel-*.patch; do
  [ -f "$p" ] || continue
  if git -C "$KESTREL_SRC" apply --check "$p" 2>/dev/null; then
    echo "Applying $(basename "$p") to $KESTREL_SRC ..."
    git -C "$KESTREL_SRC" apply "$p"
  fi
done
KG_REV="$(git -C "$KESTREL_SRC" rev-parse --short=8 HEAD)"

if [ -z "${NDK:-}" ]; then
  echo "error: set NDK=/path/to/android-ndk (needed for aarch64-linux-android28 cross-compile)" >&2
  exit 1
fi

VERSION=(-DKESTREL_GND_GIT_HASH_FALLBACK="$KG_REV" -DKESTREL_GND_VERSION_LABEL="$KG_LABEL")
ART_ARGS=()
if [ -n "$ART" ]; then
  [ -f "$ART/ChakraPetch-SemiBold.ttf" ] && ART_ARGS+=(-DKESTREL_UI_FONT="$ART/ChakraPetch-SemiBold.ttf")
  [ -f "$ART/background.png" ] && ART_ARGS+=(-DKESTREL_UI_BACKGROUND="$ART/background.png")
fi

# Stage 1: static Linux kestrel-modhost for Luau AR script mods (Android Bionic cannot start inside the script sandbox).
MODHOST=()
if grep -q KESTREL_MODHOST "$KESTREL_SRC/cmake/ar.cmake" 2>/dev/null; then
  if command -v aarch64-linux-gnu-gcc >/dev/null 2>&1; then
    cmake -S "$KESTREL_SRC" -B "$BUILD_DIR/modhost" -DCMAKE_BUILD_TYPE=Release -DKESTREL_HAL=goggles3 \
      -DCMAKE_SYSTEM_NAME=Linux -DCMAKE_SYSTEM_PROCESSOR=aarch64 \
      -DCMAKE_C_COMPILER=aarch64-linux-gnu-gcc -DCMAKE_CXX_COMPILER=aarch64-linux-gnu-g++ \
      -DCMAKE_C_FLAGS="-Os -ffunction-sections -fdata-sections" \
      -DCMAKE_CXX_FLAGS="-Os -ffunction-sections -fdata-sections" \
      -DCMAKE_EXE_LINKER_FLAGS="-Wl,--gc-sections" \
      "${ART_ARGS[@]}" "${VERSION[@]}"
    cmake --build "$BUILD_DIR/modhost" --target kestrel-modhost -j"$(nproc)"
    MODHOST=(-DKESTREL_MODHOST="$BUILD_DIR/modhost/kestrel-modhost")
  else
    echo "warning: aarch64-linux-gnu-gcc not found; building without kestrel-modhost (Luau AR script mods will be unavailable)" >&2
  fi
fi

# Optional: set SLIM_AR_MODS=1 to omit the 2 largest 3D-mesh built-in AR packs (~4.4 MB raw / ~2.2 MB compressed).
MODS_ARGS=()
if [ "${SLIM_AR_MODS:-0}" = "1" ]; then
  MODS_ARGS=(-DKESTREL_MODS_EXCLUDE="freestyle-playground;lockdown")
fi

# Stage 2: native host build to generate ui-assets (fonts/sprites/backgrounds).
cmake -S "$KESTREL_SRC" -B "$BUILD_DIR/host" -DCMAKE_BUILD_TYPE=Release -DKESTREL_HAL=goggles3 \
  "${ART_ARGS[@]}" "${MODS_ARGS[@]}" "${VERSION[@]}"
cmake --build "$BUILD_DIR/host" -j"$(nproc)"

LVGL="${KESTREL_LVGL:-$BUILD_DIR/host/_deps/lvgl-src}"

# Stage 3: Android NDK ARM64 cross-build (API 28 / Android 9, c++_static matching mod.json).
cmake -S "$KESTREL_SRC" -B "$BUILD_DIR/goggles" -DCMAKE_BUILD_TYPE=Release -DKESTREL_HAL=goggles3 \
  -DCMAKE_TOOLCHAIN_FILE="$NDK/build/cmake/android.toolchain.cmake" \
  -DANDROID_ABI=arm64-v8a -DANDROID_PLATFORM=android-28 -DANDROID_STL=c++_static \
  -DCMAKE_C_FLAGS="-mcpu=cortex-a55 -g0 -ffunction-sections -fdata-sections" \
  -DCMAKE_CXX_FLAGS="-mcpu=cortex-a55 -g0 -ffunction-sections -fdata-sections" \
  -DCMAKE_C_FLAGS_RELEASE="-Os -DNDEBUG" -DCMAKE_CXX_FLAGS_RELEASE="-Os -DNDEBUG" \
  -DKESTREL_LVGL_SOURCE_DIR="$LVGL" "${MODHOST[@]}" "${MODS_ARGS[@]}" "${VERSION[@]}"
cmake --build "$BUILD_DIR/goggles" --target kestrel_goggles -j"$(nproc)"

rm -rf "$OUT_DIR"
mkdir -p "$OUT_DIR/assets"
cp -f "$KESTREL_SRC/app/goggles.h" "$BUILD_DIR/goggles/libkestrel_goggles.a" "$OUT_DIR/"
python3 "$KESTREL_SRC/tools/goggles_assets.py" "$BUILD_DIR/host/ui-assets" "$OUT_DIR/assets"
if [ -n "$ART" ] && [ -f "$ART/OFL.txt" ]; then
  cp -f "$ART/OFL.txt" "$OUT_DIR/assets/kestrel_font_OFL.txt"
fi

echo "Staged kestrel/ for zv902 (G3) and zv300 (N3):"
ls -lh "$OUT_DIR/libkestrel_goggles.a" "$OUT_DIR/goggles.h"
