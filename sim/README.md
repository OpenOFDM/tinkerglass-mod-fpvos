# Sparrow2 Host-Compiled Co-Simulator (`sim/`)

A clean-room, deterministic, host-compiled co-simulator for the DJI Goggles 3
(`zv902`) and Goggles N3 (`zv300`) Sparrow2 radio subsystem (`dsp/m7/` AP, CP,
and L1C firmware, CEVA-XC DSP kernels, DWC3 USB transport, and `service/s2_loader.c`).

## Scope & Limits

What this simulator **is**:
- Runs the real production C sources (`dsp/m7/ap_fpvos.c`, `cp_fpvos.c`,
  `l1c_fpvos.c`, `l1c/{rfic,rxdfe,txdfe}.c`, `service/s2_loader.c`,
  `service/ar8030_{dsp_rx,burst,tx}.c`) on a Linux host (`gcc` / `clang`) under
  `-std=c11 -Wall -Wextra -Werror`.
- Enforces hardware invariants in software: memory aperture bounds, core-local
  DTCM aliasing, PMU unlock + `hi16` enable masks, cold-switching SPDT safety,
  TX burst duration (`<= 2.0 ms`) and duty cycle (`<= 50% / 100 ms`), Door 2
  monotonic `wr_cnt`, RFIC SPI read-on-poll, and N3 RX-only hardware guards.
- Provides deterministic seeded runs (fixed `xoshiro256**` PRNG, single-owner
  cooperative token scheduler) for fast regression testing before flashing hardware.

What this simulator **is not**:
- It does **not** replace real-goggles silicon testing (`test/bench_eval.py` and
  on-air bench captures). Analog RF front-end quirks, real XO phase noise, PA
  non-linearity, CEVA-XC pipeline hazards, DMA cache effects, and USB3 PHY timing
  must still be verified on hardware.
- It contains **zero** proprietary DJI firmware dumps, decrypted `IM*H` images,
  keys, device serials, or vendor blobs. Calibration tables are strictly synthetic
  clean-room structs matching the open parsers in `include/fpvos_tx_pwr.h` and
  `include/fpvos_l1c_lite.h`.

## Architecture Overview

```text
sim/
├── DESIGN.md       # Frozen architecture contract, memory map & latency tables
├── Makefile        # Builds G3 (zv902), N3 (zv300), and N3-RX-only targets
├── hal/            # Guest bus/SRAM/TCM map, 122.88 MHz BB_TIMER_0 clock, MMIO
│                   # models (PMU, SARADC, AFE, RFIC SPI, Door 2, TXDFE, DWC3,
│                   # MDM_SEQ0, DSP_CTL), n3_contract_override.h, synthetic cal
├── cores/          # Cooperative lock-step scheduler (sim_sched), AP pthread,
│                   # non-blocking CP & L1C wrappers, CEVA-XC DSP wrapper
├── usb/            # Virtual xHCI host wired to s2_dwc3_dma_area + s2_loader seam
├── air/            # Behavioral AR8030 air unit + 4-ant RF/multipath channel
└── tests/          # Wave 2 (HAL/ARM parity), Wave 3 (boot/USB/CP-MRC), Wave 4 (E2E)
```

Board targets:
- **G3 (`zv902`)**: default checked-in `gen/tg_fpvos_contract.h`.
- **N3 (`zv300`)**: `-DFPVOS_SIM_BOARD_N3 -include hal/n3_contract_override.h`.
- **N3 RX-only**: adds `-DFPVOS_SIM_RX_ONLY=1` (`TG_S2DSP_TX_LIVE=0`).

## Building & Running (WSL2 Alpine Linux)

All host builds and tests run under WSL2 (`gcc 14.2.0` and `clang 20.1.8`).
Alpine musl lacks `libasan`/`libubsan`/`libtsan`, so sanitizers are opt-in via
`SANITIZE=1` for glibc/Ubuntu CI.

```sh
# Full Wave 2 + Wave 3 + Wave 4 suite with gcc
wsl sh -c "make -C /mnt/d/tinkerglass-mod-fpvos-s2sim/sim CC=gcc test"

# Same suite with clang
wsl sh -c "make -C /mnt/d/tinkerglass-mod-fpvos-s2sim/sim CC=clang test"

# Individual waves or binaries
wsl sh -c "make -C /mnt/d/tinkerglass-mod-fpvos-s2sim/sim test-w2"
wsl sh -c "make -C /mnt/d/tinkerglass-mod-fpvos-s2sim/sim test-w3"
wsl sh -c "make -C /mnt/d/tinkerglass-mod-fpvos-s2sim/sim test-w4"

# Build only (hal, m7-objs, cores, usb, air)
wsl sh -c "make -C /mnt/d/tinkerglass-mod-fpvos-s2sim/sim air"

# ARM firmware SHA-256 parity check (zero regression without FPVOS_HOST_SIM)
wsl sh -c "sh /mnt/d/tinkerglass-mod-fpvos-s2sim/sim/tests/w2_arm_parity.sh"

# Ubuntu / glibc CI with ASan + UBSan
make -C sim CC=clang SANITIZE=1 test

# Optional clean-room CEVA-XC cross-check hook (logs sampled job tuples)
wsl sh -c "S2SIM_CEVA_VERIFY=1 make -C /mnt/d/tinkerglass-mod-fpvos-s2sim/sim test-w3"
```

## Fault Injection & Capture Replay

- **USB faults (`usb/sim_usb_faults.h`)**: configure `sim_usb_faults_t` and pass
  to `sim_usb_set_faults()` to inject dropped IN transfers, prepended ZLPs,
  truncated OUT payloads (`FPVS_FAIL_DATA` drain path), disconnects, EP1 IN
  stalls, or High-Speed 512 B MPS fallback.
- **RF & channel impairments (`air/sim_channel.h`)**: populate `sim_rf_params_t`
  and call `sim_chan_init()` / `sim_chan_update()` to inject AWGN/path loss,
  per-antenna gain imbalance, CFO, SFO, intra-burst vibration sway, multipath
  taps with Doppler, a co-channel spatial interferer (`interferer_on`,
  `interferer_sir_db`, `interferer_aoa_rad`), PA compression/spurs, DC offsets,
  and TX-to-RX leakage.
- **Thermal & sensor faults (`hal/s2_mmio.h`)**: call `s2_mmio_set_temps(pa0_c,
  pa1_c, die_d10)` to exercise SARADC conversion -> `TMP1` publishing -> L1C
  `80/90 °C` `-6 dB` throttle, `85/95 °C` PA-off cutoff, and `< 80/90 °C`
  recovery; use `s2_mmio_set_saradc_fault(true)` or `s2_mmio_set_spi_fail(true)`
  to test stuck sensors or SPI bus failures.
- **Capture replay**: feed complex `int16` sample streams (e.g., extracted from
  bench recordings) into `sim_chan_replay_iq()` (or `sim_chan_push_dl_samples()`
  for synthesized air-unit bursts) and advance `sim_sched`. For a link that the
  bridge itself receives, set `cfo_hz = SIM_RX_LO_CFO_HZ` (`tests/w4_stream_test.c`).

## Spinning `sim/` Out Into Its Own Repository

The simulator is self-contained under `sim/` (referencing `../dsp/m7/`,
`../include/`, `../service/`, and `../gen/` via relative Makefile paths). To
export its history as a standalone repository:

```sh
git subtree split --prefix=sim -b sparrow2-sim-export
```

## Clean-Room Notice

Every file under `sim/` is original clean-room code authored against the open
repo headers and contracts (`contract.json`, `gen/tg_fpvos_contract.h`,
`include/`, `dsp/m7/`, `service/`). No proprietary DJI firmware dumps, decrypted
`IM*H` images, keys, device serials, decompiled vendor code, or Artosyn/Caddx
vendor blobs are stored or required here.
