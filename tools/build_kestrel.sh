#!/usr/bin/env bash
# Stage kestrel/ (libkestrel_goggles.a, goggles.h, kestrel/assets/*) from gehee/kestrel-gnd@goggles3
# so `./tg dev pack` can build both DJI Goggles 3 (zv902) and DJI Goggles N3 (zv300) packages.
#
# Usage:
#   KESTREL_SRC=/path/to/kestrel-gnd NDK=/path/to/android-ndk tools/build_kestrel.sh
#   cd /path/to/tinkerglass && pnpm tg dev pack --mod /path/to/tinkerglass-mod-fpvos --target zv902
#   cd /path/to/tinkerglass && pnpm tg dev pack --mod /path/to/tinkerglass-mod-fpvos --target zv300
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
KESTREL_SRC="${KESTREL_SRC:-$ROOT/../kestrel-gnd}"
KESTREL_BRANCH="${KESTREL_BRANCH:-goggles3}"
BUILD_DIR="${BUILD_DIR:-$ROOT/.kestrel-build}"
OUT_DIR="$ROOT/kestrel"

if [ ! -d "$KESTREL_SRC/.git" ]; then
  echo "Cloning gehee/kestrel-gnd ($KESTREL_BRANCH) into $KESTREL_SRC ..."
  git clone --depth=1 --branch "$KESTREL_BRANCH" https://github.com/gehee/kestrel-gnd.git "$KESTREL_SRC"
fi

if [ -z "${NDK:-}" ]; then
  echo "error: set NDK=/path/to/android-ndk (needed for aarch64-linux-android29 cross-compile)" >&2
  exit 1
fi

cmake -S "$KESTREL_SRC" -B "$BUILD_DIR" \
  -DKESTREL_HAL=goggles3 \
  -DKESTREL_TESTS=OFF \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_TOOLCHAIN_FILE="$NDK/build/cmake/android.toolchain.cmake" \
  -DANDROID_ABI=arm64-v8a \
  -DANDROID_PLATFORM=android-29 \
  -DCMAKE_CXX_FLAGS="-O3 -mcpu=cortex-a55" \
  -DCMAKE_C_FLAGS="-O3 -mcpu=cortex-a55"

cmake --build "$BUILD_DIR" --target kestrel_goggles -j"$(nproc)"

mkdir -p "$OUT_DIR/assets"
cp -f "$KESTREL_SRC/app/goggles.h" "$OUT_DIR/goggles.h"
cp -f "$BUILD_DIR/libkestrel_goggles.a" "$OUT_DIR/libkestrel_goggles.a"
python3 "$KESTREL_SRC/tools/goggles_assets.py" "$BUILD_DIR/ui-assets" "$OUT_DIR/assets"

echo "Staged kestrel/ for zv902 (G3) and zv300 (N3):"
ls -lh "$OUT_DIR/libkestrel_goggles.a" "$OUT_DIR/goggles.h"
