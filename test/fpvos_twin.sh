#!/bin/sh
# The simulated link (fpvos_twin.c), Linux only. fpvos_twin.sh: builds it and makes five short runs, at the same time; fpvos_twin.sh FILE: only builds it, as FILE.
# The bridge's firmware is a file of its own because it is compiled so that it tells of each basic block: that is its clock.
set -e
cd "$(dirname "$0")/.."
T=$(mktemp -d)
trap 'rm -rf "$T"' EXIT
F="-std=gnu11 -O2 -g -w -fno-pie -Iinclude -Igen"
cc $F -fsanitize-coverage=trace-pc -c test/fpvos_twin_ap.c -o "$T/ap.o"
cc $F -c test/fpvos_twin_cp.c -o "$T/cp.o"
cc $F -O3 -no-pie -DFPVOS_BURST_LIB "$T/ap.o" "$T/cp.o" test/fpvos_twin.c test/ar8030_burst_test.c service/ar8030_burst.c service/ar8030_rx_wide.c \
  service/ar8030_dsp_rx.c service/ar8030_ldpc.c service/open8030_mac.c -lm -o "$T/twin"
[ -z "$1" ] || { cp "$T/twin" "$1"; exit 0; }

run() { # NAME, then what fpvos_twin takes
  n=$1; shift
  if "$T/twin" "$@" > "$T/$n.log" 2>&1; then echo "twin: $n: ok: $(head -1 "$T/$n.log")"; else echo "twin: $n: FAILED ($*)"; cat "$T/$n.log"; touch "$T/failed"; fi
}
FAR="near=20 far=200 speed=12 turn=0.4 back=15 level=-45"
run "10 MHz"           allow=0  secs=1.5 mhz=10 most=10 mcs=8 fixed=1 &
run "40 MHz"           allow=0  secs=1.5 mhz=40 mcs=8 fixed=1 level=-45 &
run "changes of width" allow=2  secs=2.3 mhz=20 mcs=8 fixed=1 flap=300 evm=20 near=2 far=100 speed=20 turn=0.5 back=20 k=5 level=-45 seed=1 &
run "changes off time"  allow=1  secs=2.3 mhz=20 mcs=8 fixed=1 flap=300 evm=20 near=2 far=100 speed=20 turn=0.5 back=20 k=5 stray=50 level=-45 seed=1 &
run "behind something" allow=30 secs=1.9 mhz=20 evm=20 k=0 shade=30 spread=80 $FAR seed=11 &
wait
[ ! -e "$T/failed" ]
