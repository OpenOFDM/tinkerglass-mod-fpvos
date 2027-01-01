#!/bin/sh
# w2_arm_parity.sh — Rebuild production Sparrow2 M7 images without FPVOS_HOST_SIM
# and assert bit-identical SHA-256 against the Wave 1 baseline hashes.
set -eu

SCRIPT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
REPO_ROOT=$(CDPATH= cd -- "$SCRIPT_DIR/../.." && pwd)

for tool in clang ld.lld llvm-objcopy sha256sum wc; do
    if ! command -v "$tool" >/dev/null 2>&1; then
        echo "ERROR: required tool '$tool' not found in PATH" >&2
        exit 1
    fi
done

TMP_DIR=$(mktemp -d "${TMPDIR:-/tmp}/w2_arm_parity.XXXXXX")
trap 'rm -rf "$TMP_DIR"' EXIT INT TERM

check_image() {
    name=$1
    src=$2
    ld=$3
    max_bytes=$4
    want_sha=$5

    obj="$TMP_DIR/$name.o"
    elf="$TMP_DIR/$name.elf"
    bin="$TMP_DIR/$name.bin"

    clang --target=armv7em-none-eabi -mcpu=cortex-m7 -mthumb -mfloat-abi=soft \
        -O2 -ffreestanding -fno-builtin -std=gnu11 -Wall -Wextra -Werror \
        -I"$REPO_ROOT/gen" -c -o "$obj" "$REPO_ROOT/$src"
    ld.lld -T "$REPO_ROOT/$ld" -o "$elf" "$obj"
    llvm-objcopy -O binary "$elf" "$bin"

    size=$(wc -c < "$bin" | tr -d '[:space:]')
    got_sha=$(sha256sum "$bin" | awk '{print $1}')

    printf '%-10s %7s B (max %7s B)  sha256=%s\n' "$name" "$size" "$max_bytes" "$got_sha"

    if [ "$size" -gt "$max_bytes" ]; then
        echo "FAIL: $name size $size exceeds max $max_bytes" >&2
        exit 1
    fi
    if [ "$got_sha" != "$want_sha" ]; then
        echo "FAIL: $name sha256 mismatch" >&2
        echo "  expected: $want_sha" >&2
        echo "  actual:   $got_sha" >&2
        exit 1
    fi
}

check_image fpvos_ap  dsp/m7/ap_fpvos.c  dsp/m7/ap_fpvos.ld  307200 \
    46281838774a4615d3dd1e7fc936c306e151f1bcfdcead99a1f5bddffeeaf368
check_image fpvos_cp  dsp/m7/cp_fpvos.c  dsp/m7/cp_fpvos.ld  409600 \
    2b23c9d43fe15b57a29b45077d5dc0b2f9f0a7e3bb2a09a3e1a3da5ea22670bf
check_image fpvos_l1c dsp/m7/l1c_fpvos.c dsp/m7/l1c_fpvos.ld 307200 \
    1120eb10de186636426711dd3038a5a479d892d0dc023f2a1bd395c73346e142

echo "PASS: w2_arm_parity (all 3 ARM Cortex-M7 images match baseline SHA-256)"
