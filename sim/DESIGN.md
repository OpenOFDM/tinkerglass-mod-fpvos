# Sparrow2 Host-Compiled Co-Simulator — Frozen Architecture Specification (`sim/DESIGN.md`)

**Status:** Frozen Wave 1 synthesis contract (authoritative for Waves 2, 3, and 4)  
**Target worktree:** `D:\tinkerglass-mod-fpvos-s2sim` (build & execute in **WSL2**, where `gcc`/`clang` are installed; Windows host has `wsl.EXE` only and no native `cc`/`gcc`/`clang` on `PATH`)  
**Authoritative truth hierarchy:** (1) live silicon-verified firmware in `dsp/m7/` and `contract.json` (`gen/tg_fpvos_contract.h`), (2) repo headers/tests/docs (`include/`, `service/`, `docs/`), (3) static KB notes in `C:\Users\mmsyl\Documents\goggles3\kb\sparrow2\`. Whenever (3) disagrees with (1), **(1) wins** and the discrepancy is logged in §8.  
**Clean-room rule:** Zero proprietary DJI firmware dumps, decrypted `IM*H` images, keys, device serials, decompiled vendor code, or Artosyn/Caddx blobs are copied into `sim/` or committed. Calibration blobs (`pwr.bin`, `rf_nvram.bin`, `amt.bin`) in host simulation are strictly **synthetic** clean-room structs conforming to the open parsers in `include/fpvos_l1c_lite.h` and `include/fpvos_tx_pwr.h`.

> **Wave 1 Input Status (Adversarial Disclosure):**  
> Only `audit_fw.md` was present on disk at `C:\Users\mmsyl\.gemini\antigravity\brain\bed21078-836c-44b7-b8a8-6859018fcd1f\scratch\audit_fw.md`. `audit_kb.md` and `audit_phy_host.md` were absent from that scratch directory. This synthesizer directly read and verified `contract.json`, `gen/tg_fpvos_contract.h`, `mod.json`, `.github/workflows/ci.yml`, `dsp/README.md`, `dsp/m7/*.{c,ld}`, `dsp/m7/l1c/*.{c,h}`, `dsp/m7/s2/*.h`, key `include/*.h` headers, `service/s2_loader.c`, `test/fpvos_l1c_n3_test.c`, `docs/{architecture,status,n3,tx_power_and_cal}.md`, and `kb/sparrow2/{SPARROW2_SOC_DATASHEET,03_ap_m7_usb_ipc,04_cp_mac_control,05_l1c_rfic_fem_gain,06_l1c_rxdfe_txdfe_dma,07_ceva_xc_radio_dsp}.md` (31 concrete claims checked; see §8).

---

## 1. Directory Layout & Strictly Disjoint Module Boundaries

Every file path below is owned by **at most one wave** so parallel work never conflicts. No existing file under `preload/`, `dsp/ceva/`, `docs/`, `gen/`, or `contract.json` is edited.

```text
sim/
├── DESIGN.md                       # [Wave 1] This frozen contract (read-only after Wave 1)
├── Makefile                        # [Wave 2] Builds G3 (zv902), N3 (zv300), N3-RX-only targets via WSL2 gcc/clang
├── hal/                            # [Wave 2] Hardware Abstraction Layer: bus, clock, MMIO, portability shim
│   ├── s2_sim_port.h               # Force-included / #ifdef FPVOS_HOST_SIM macros & core entry declarations
│   ├── n3_contract_override.h      # -include override for zv300 (Goggles N3) & optional FPVOS_SIM_RX_ONLY
│   ├── s2_bus.h / s2_bus.c         # Contiguous guest SRAM/TCM apertures, S2_PHYS_PTR/S2_HOST_TO_PHYS, handle arena
│   ├── s2_clock.h / s2_clock.c     # Unified 122.88 MHz BB_TIMER_0, per-core cycle counters, event queue
│   ├── s2_mmio.h / s2_mmio.c       # PMU/CRG, SYSREG, SARADC, AFE, RFIC SPI0/1, RF GPIO, MDM_SEQ0, RXDFE, Door2,
│   │                               # TXDFE, DUMP_DMA, DWC3, DSP_CTL, RX-only safety guards, MMIO trace log
│   └── s2_calib_synth.h / .c       # Synthetic clean-room pwr.bin / rf_nvram.bin / amt.bin generators (zero vendor data)
├── cores/                          # [Wave 3] Core wrappers & deterministic cooperative scheduler
│   ├── sim_sched.h / sim_sched.c   # Lock-step token-passing scheduler, AP fiber/pthread, deadlock watchdog
│   ├── sim_ap.h / sim_ap.c         # Compiles & wraps dsp/m7/ap_fpvos.c (separate TU -> ap_fpvos_sim.o)
│   ├── sim_cp.h / sim_cp.c         # Compiles & wraps dsp/m7/cp_fpvos.c (separate TU -> cp_fpvos_sim.o)
│   ├── sim_l1c.h / sim_l1c.c       # Compiles & wraps dsp/m7/l1c_fpvos.c (unity-includes rfic/rxdfe/txdfe -> l1c_fpvos_sim.o)
│   └── sim_dsp.h / sim_dsp.c       # Behavioral + bit-exact CEVA-XC wrapper around service/ar8030_{dsp_rx,burst}.c
├── usb/                            # [Wave 3] Mock DWC3 host controller & s2_loader.c seam
│   ├── sim_usb.h / sim_usb.c       # Virtual xHCI host wired to s2_dwc3_dma_area (evbuf, TRBs, EP0/EP1 IN/OUT, ZLP)
│   └── sim_usb_faults.h            # Fault injection knobs (short reads, ZLP bursts, disconnect, stale reply, timeout)
├── air/                            # [Wave 4] AR8030 air unit + RF/multipath channel engine
│   ├── sim_air.h / sim_air.c       # Behavioral AR8030/fpvOS air unit (5/10/20/40 MHz, MCS -1..10, hops, pairing, TDD)
│   └── sim_channel.h / .c          # 4-ant complex baseband RF channel (AWGN, multipath, CFO/SFO/sway, IRC interferer,
│                                   # TX->RX leakage, PA bend/spur, DCOC, RFIC gain/FEM LNA bypass, amt trims)
└── tests/                          # [Waves 2, 3, 4 — strictly disjoint filenames per wave]
    ├── w2_hal_bus_test.c           # [Wave 2] Aperture bounds, alignment, ASLR safety, handle arena, hi16 PMU masks
    ├── w2_mmio_rxdfe_test.c        # [Wave 2] RFIC SPI read-on-poll, Door2 monotonic wr0, BB_TIMER latch, TXBRP guard
    ├── w2_arm_parity.sh            # [Wave 2] Rebuilds ARM images w/o FPVOS_HOST_SIM, diffs SHA-256 vs baseline_arm_hashes.json
    ├── w3_boot_ipc_test.c          # [Wave 3] Cold boot AP+CP+L1C+DSP, mailboxes, SARADC thermal, DWC3 enum
    ├── w3_usb_loader_test.c        # [Wave 3] Real service/s2_loader.c over sim_usb (RDSHM/WRSHM/TUNE/DUPLEX/faults)
    ├── w3_cp_mrc_dsp_test.c        # [Wave 3] CP 4x4 MMSE-IRC + DSP op_bins/op_burst + Door2 + TX loopback PA-OFF gate
    ├── w4_e2e_link_test.c          # [Wave 4] Full closed-loop AP+CP+L1C+DSP+sim_usb+sim_air (5/10/20/40 MHz, G3 & N3)
    ├── w4_stream_test.c            # [Wave 4] The bridge receives sim_air by itself, 20/40 MHz and changes (w4_stream_ap.c: how it begins)
    ├── w4_hop_width_fade_test.c    # [Wave 4] Dynamic width switch, CH hop, Rayleigh fade, +12 dB IRC interferer, thermal cutoff
    └── w4_n3_rxonly_test.c         # [Wave 4] N3 rx-only (tx_live=0) verifies zero TX/TXDFE/TXBRP/AFE_TX touches
```

### Disjoint Write Ownership by Wave

| Wave | Allowed Writes | Forbidden Writes |
| --- | --- | --- |
| **Wave 2** (Portability + HAL) | `dsp/m7/` (exact minimal diff of §2 only), `sim/Makefile`, `sim/hal/*`, `sim/tests/w2_*` | `sim/cores/*`, `sim/usb/*`, `sim/air/*`, `service/s2_loader.c`, `contract.json`, `gen/*` |
| **Wave 3** (Cores + USB Seam) | `sim/cores/*`, `sim/usb/*`, `service/s2_loader.c` (exact `#ifdef FPVOS_SIM_USB` seam of §6 only), `sim/tests/w3_*` | `dsp/m7/*`, `sim/hal/*` (unless bug escalated), `sim/air/*` |
| **Wave 4** (Air Unit + E2E) | `sim/air/*`, `sim/tests/w4_*`, `sim/Makefile` (only adding `w4_*` targets if not pre-wired in Wave 2) | `dsp/m7/*`, `sim/hal/*`, `sim/cores/*`, `sim/usb/*`, `service/s2_loader.c` |

### Compiler & Compilation Unit Rules

- **3 strictly separate M7 translation units** (all per-core state is `static`, zero symbol collisions):
  - `ap_fpvos_sim.o` from `dsp/m7/ap_fpvos.c` — `-Iinclude -Idsp/m7` (**MUST NOT** pass `-Idsp/m7/l1c`, so `#include "s2/s2_cm7.h"` resolves correctly).
  - `cp_fpvos_sim.o` from `dsp/m7/cp_fpvos.c` — `-Iinclude -Idsp/m7` (same rule).
  - `l1c_fpvos_sim.o` from `dsp/m7/l1c_fpvos.c` — unity-includes `"l1c/rfic.c"`, `"l1c/rxdfe.c"`, and (when `RF_TX_BUILT != 0`) `"l1c/txdfe.c"`, each resolving `"s2_cm7.h"` relative to `dsp/m7/l1c/`.
- **Host compiler flags (WSL2):** `gcc 14.x` and `clang 20.x`: `-std=c11 -Wall -Wextra -Werror -O2 -DFPVOS_HOST_SIM -include sim/hal/s2_sim_port.h` (for N3 `zv300`, add `-include sim/hal/n3_contract_override.h` **before** `s2_sim_port.h` or inside it gated on `-DFPVOS_SIM_BOARD_N3`; for RX-only add `-DFPVOS_SIM_RX_ONLY=1`). Note `-Wpedantic` is NOT used because `include/fpvos_cp_mrc.h` uses GNU `may_alias` (`:1680`) and `__builtin_clz` (`:967`).
- **Sanitizer target:** `-fsanitize=address,undefined -fno-omit-frame-pointer` (plus `-fsanitize=thread` on `w3_usb_loader_test` and `w4_e2e_link_test`).
- **ARM baseline invariance:** Building `ap_fpvos.c`, `cp_fpvos.c`, and `l1c_fpvos.c` **without** `-DFPVOS_HOST_SIM` must produce **bit-identical SHA-256** to `baseline_arm_hashes.json`:
  - `fpvos_ap`: `158,132 B` / `max 163,840 B` (`128bfdadc80fb877846c2f22649fcd24c59562eb02fa8b31a0e188a199825877`)
  - `fpvos_cp`: `56,516 B` / `max 65,536 B` (`3a8d8d44fffbfd7393fa673bc48f5dc953e5a39a4f74688491ec5db21fbb094e`)
  - `fpvos_l1c`: `62,448 B` / `max 65,536 B` (`cf2ea3f7745830777cbe8c0c6848afbf25e29361634e375a3283aa8cb02aa75d`)

---

## 2. Exact Minimal `dsp/m7/` Portability Diff Spec

Every change under `dsp/m7/` is gated strictly behind `#ifdef FPVOS_HOST_SIM` (or `#ifndef S2_REG32` / `#ifndef REG32` header guards) so ARM codegen is 100% unchanged.

### 2.1 Macro Contract (Provided by `sim/hal/s2_sim_port.h`)

- **Lvalue MMIO accessors** (REQUIRED because there are **20 unary `&` sites** — 19 `&BURST_DSP(...)` in `ap_fpvos.c:2401,2406,2863,2867,2920,2922,2959,2963,3015,3030,3072,3259,3273,3360,3382,3413,3449,3522,3557` + 1 `&S2_REG32(...)` in `l1c/rfic.c:209` — and **36 compound assignments `|=`/`&=`**: `ap_fpvos.c:262,278,286,287,288,294,303,312,326` [9], `rfic.c:395,407,1158` [3], `rxdfe.c:32,220,221,232,319` [5], `txdfe.c:809` [1], `s2/s2_cm7.h:105,124,127` [3], `s2/s2_dwc3.h:242,245,249,250,334,353,601,694,695,696,796,834,837,838,871` [15]):
  ```c
  #ifdef FPVOS_HOST_SIM
  volatile uint32_t *s2_bus_reg32_ptr(uint32_t addr);
  volatile uint16_t *s2_bus_reg16_ptr(uint32_t addr);
  volatile uint8_t  *s2_bus_reg8_ptr(uint32_t addr);
  #define S2_REG32(addr) (*s2_bus_reg32_ptr((uint32_t)(addr)))
  #define S2_REG16(addr) (*s2_bus_reg16_ptr((uint32_t)(addr)))
  #define S2_REG8(addr)  (*s2_bus_reg8_ptr((uint32_t)(addr)))
  #define REG32(addr)    S2_REG32(addr)

  void    *s2_sim_phys_ptr(uint32_t addr);
  uint32_t s2_sim_host_to_phys(const volatile void *ptr);
  #define S2_PHYS_PTR(T, addr)        ((T *)s2_sim_phys_ptr((uint32_t)(addr)))
  #define S2_HOST_TO_PHYS(ptr)        (s2_sim_host_to_phys((const volatile void *)(ptr)))
  #define S2_L1C_LOCAL_TO_GLOBAL(ptr) s2_sim_l1c_ring_to_global((const volatile void *)(ptr))
  #else
  #define S2_PHYS_PTR(T, addr)        ((T *)(uintptr_t)(addr))
  #define S2_HOST_TO_PHYS(ptr)        ((uint32_t)(uintptr_t)(ptr))
  #define S2_L1C_LOCAL_TO_GLOBAL(ptr) ((uint32_t)(uintptr_t)(ptr) + 0x51200000u)
  #endif
  ```
- **Sub-word alignment:** `s2_bus_reg16_ptr(addr)` and `s2_bus_reg8_ptr(addr)` MUST preserve `addr & 3u` byte offset (used by 16-bit SARADC reads `ap_fpvos.c:206,224` and 8-bit RFIC SPI read `rfic.c:485`).
- **No-op / already-guarded files (DO NOT EDIT):**
  - `dsp/m7/s2/s2_vfp_aeabi.h:13` — already guarded (`defined(__arm__) && (defined(__SOFTFP__) || !defined(__VFP_FP__)) && !defined(__linux__)`).
  - `include/fpvos_combine.h:310-312` — already guarded (`defined(__arm__) || defined(__thumb__)`).
  - `include/fpvos_cp_mrc.h` — all 14 `__asm__` sites (`:257,262,267,272,277,282,287,292,297,359,904,915,926,939`) already have exact scalar C fallbacks under `#else`.
  - `dsp/m7/l1c/rfic.c` — zero `uintptr_t` casts; **only** `rfic_delay_us()` (`:109-112`) needs `#ifdef FPVOS_HOST_SIM` redirect to `s2_sim_advance_us(us)`.

### 2.2 Per-File Minimal Diff Checklist

| File | Lines | Exact Change (only under `#ifdef FPVOS_HOST_SIM` / `#ifndef`) |
| --- | --- | --- |
| `dsp/m7/s2/s2_crt0.h` | entire body (`:10-123`) | Wrap body in `#ifndef FPVOS_HOST_SIM` (excludes PPB writes, `VTOR` cast `:70`, GNU `[16 ... 63]` `:52`, `Reset_Handler`, `memset`/`memcpy`, `Default_Handler`). |
| `dsp/m7/l1c/s2_crt0.h` | entire body (`:9-109`) | Same `#ifndef FPVOS_HOST_SIM` wrap (excludes `:51`, `:67`, PPB/asm). |
| `dsp/m7/s2/s2_cm7.h` | `:71-234` | `S2_REG{32,16,8}` already `#ifndef`-guarded at `:11-19`. Under `#ifdef FPVOS_HOST_SIM`, replace `cm7_{dsb,isb,dmb}` → `atomic_thread_fence(memory_order_seq_cst); s2_bus_flush_mmio();`, `cm7_nop` → `s2_sim_on_nop();`, `cm7_wfi` → `s2_sim_yield();`, `cm7_irq_{disable,enable}` → no-op, `cm7_dcache_*` → no-op, `cm7_dwt_init` → no-op, `cm7_cycles` → `s2_sim_cycles()`, `cm7_delay_cycles(c)` → `s2_sim_advance_cycles(c)`, `s2_{ap,cp}_mpu_init_fpvos` → record MPU config stub (asserts 4 MiB non-cacheable `0x73000000`). |
| `dsp/m7/l1c/s2_cm7.h` | `:10-23` | Add `#ifndef S2_REG32` / `S2_REG16` / `S2_REG8` guards around `:10-12`. Under `#ifdef FPVOS_HOST_SIM`, map `cm7_{dsb,isb,dmb,nop,wfi}` identically to `s2/s2_cm7.h`. |
| `dsp/m7/s2/s2_dwc3.h` | `:211`, `:285,297,390,408,434,538,581,589,614,637,668,760,768,842`, `:790,791` | Replace all **14** `(uint32_t)(uintptr_t)` casts with `S2_HOST_TO_PHYS(...)`. Replace **2** guest casts at `:790-791` (`dma_pool_addr`) with `S2_PHYS_PTR(...)`. At `:211`, keep `cm7_delay_cycles(416000u)`? **No — do not change ARM constant `400000u`**; `s2_sim_advance_cycles(400000u)` naturally models the real 4% mismatch (~0.96 ms @ 416 MHz). |
| `dsp/m7/ap_fpvos.c` | `:43` | Wrap `#define REG32(addr)` in `#ifndef REG32`. |
| `dsp/m7/ap_fpvos.c` | `:435` | `S2_HOST_TO_PHYS(dst)` (in `usb_send_buf`). |
| `dsp/m7/ap_fpvos.c` | `:446-447` | **CRITICAL ASLR FIX:** `uint32_t addr = S2_HOST_TO_PHYS(payload);` and tighten `:447` to `if (s2_sim_is_dma_addr(addr))` (on ARM: `addr >= 0x61000000u`, on host: `addr >= 0x61000000u && addr < 0x80000000u`, returning `0u` for host stack/BSS so `send_rsp()` never misroutes host replies to `usb_send_axi()`). |
| `dsp/m7/ap_fpvos.c` | `:2039` | `g_dx_addr = S2_HOST_TO_PHYS(g_loop.in);` (registers `g_loop.in` in synthetic handle arena `0xF0000000u..`, later dereferenced via `S2_PHYS_PTR` at `:1935`). **Alternative:** direct `g_loop.in` bypass when `g_dx_sink == 3u`. Both work; handle arena keeps `:1935` uniform. |
| `dsp/m7/ap_fpvos.c` | `:4053-4057` | Compute `uint32_t tw_addr = (wire == WIRE_WORDS ? b0 + WIRE_WORDS_TLM : (wire == FIQ_CHUNK_BYTES ? b0 : b1) + (FIQ_TLM_OFF - FIQ_CHUNK_BYTES));`, pass `tw_addr` directly to `stream_tlm(tw_addr)` at `:4057`. |
| `dsp/m7/ap_fpvos.c` | Guest `uintptr_t` sites (68 lines) | Wrap all guest-address `(T *)(uintptr_t)expr` casts in `S2_PHYS_PTR(T, expr)` (incl. `:77,246,331,344,493,500,551,557,578,651,659,684,761,785,818,1149,1178,1296,1345,1511,1553,1555,1561,1596,1637,1645,1670,1676,1719,1743,1744,1769,1781,1801,1821,1893,1930,1935,2003,2129,2221,2400,2405,2488,2660,2835,3066,3071,3072,3077,3105,3207,3455,3467,3637,3678,3716,3728,3752,3767,3787,3805,3871,3888,3987,4042,4053,4130`; note `:3072` also passes `&BURST_DSP(...)` which stays unwrapped). |
| `dsp/m7/ap_fpvos.c` | **DO NOT WRAP (9 host ptrs + 1 align)** | Leave `:475, 1894, 1931, 1936, 1940, 1968, 4164` (`g_usb.dma->bulk_rx_buf`), **`:2034` (`g_loop.in` — caught in adversarial audit!)**, `:3030` (`&BURST_DSP(...)`), and `:473` (`((uintptr_t)(dst + got) & 3u) == 0u`) untouched as native host pointers! |
| `dsp/m7/ap_fpvos.c` | `:1443-1461` (`ring_copy`), `:1464-1482` (`fast_copy32`) | `#ifdef FPVOS_HOST_SIM` C fallbacks: `ring_copy` copies `d[i] = s[i << 1]` for `i < (n >> 2)`; `fast_copy32` copies `d[i] = s[i]` for `i < (nbytes_mult128 >> 2)` (**exact count, zero +64 B overshoot** — note `:1788-1789` legitimately pass `n0 = 32704` and `len - n0 ∈ {28736,18496,8256}`, all `≡ 64 mod 128`, whereas `:4037-4038` pass `32768` and `28800`). |
| `dsp/m7/ap_fpvos.c` | `:4142-4178` (`main`) | Under `#ifdef FPVOS_HOST_SIM`, rename to `s2_ap_sim_entry()` (runs on cooperative AP fiber/pthread; polls `s2_sim_yield()` inside main loop and all spin/wait loops; checks `s2_sim_should_stop()` to exit cleanly). Also reset function-local statics (`:1274 last`, `:2323 w`) or document fresh-process-per-test / lifted static reset hook. |
| `dsp/m7/cp_fpvos.c` | `:27-28` (`g_ctrl`) | Under `#ifdef FPVOS_HOST_SIM`, replace `static volatile struct fpvos_cp_ctrl g_ctrl;` with `#define g_ctrl (*S2_PHYS_PTR(volatile struct fpvos_cp_ctrl, TG_S2DSP_CP_CTRL_GLOBAL))` so AP (`:2221`) and CP alias the exact same DTCM bytes. |
| `dsp/m7/cp_fpvos.c` | `:35-57` (`cp_copy32`) | `#ifdef FPVOS_HOST_SIM` pure-C 32-bit word copy (eliminates both `(uint32_t)(uintptr_t)` casts at `:37-38` and the `__asm__` block at `:42-51`; safe for mixed host stack/BSS + SHARERAM). |
| `dsp/m7/cp_fpvos.c` | `:61,85,88,117,166,167,183,186,248,273,352` | Wrap all 11 guest-address casts in `S2_PHYS_PTR(...)`. |
| `dsp/m7/cp_fpvos.c` | `:96-105` (`HardFault_Handler`), `:391-428` (`main`) | Rename `HardFault_Handler` → `s2_cp_hardfault()` (records `CFSR`/`HFSR`, sets `ready=0`, calls `s2_sim_report_fault(S2_CORE_CP)` and returns). Split `main()` into `s2_cp_sim_init()` + `s2_cp_sim_step()` (lifting `seen_seq` `:409` and `spin` `:410` to file-scope `static`, resetting them in `s2_cp_sim_init()`). |
| `dsp/m7/l1c_fpvos.c` | `:57-65` (`g_mbox`, `g_tx_tlm`, `g_hop`, `g_temp`) | Under `#ifdef FPVOS_HOST_SIM`, redirect all 4 via `#define` to `(*S2_PHYS_PTR(..., FPVOS_L1C_{MBOX,TX_TLM,HOP,TEMP}_GLOBAL))` (`0x71200000`, `0x71200100`, `0x71200180`, `0x712001c0`). Prevents silent AP↔L1C split-brain and makes `txdfe.c:104` (`FPVOS_L1C_TEMP_LOCAL`) alias correctly! |
| `dsp/m7/l1c_fpvos.c` | `:45,191,194,199,200,290,383,445,579` | Wrap all 9 guest-address casts in `S2_PHYS_PTR(...)`. |
| `dsp/m7/l1c_fpvos.c` | `:466` | **Optional hygiene note (do NOT change ARM behavior):** currently `#if !defined(S2_BOARD_N3)` instead of `#if RF_TX_BUILT && !defined(S2_BOARD_N3)`. Harmless on `zv902` (`tx_live=1`); only matters if someone builds `zv902` RX-only. Leave unchanged for ARM parity; for N3 RX-only sim `S2_BOARD_N3` is defined so `:466` is already excluded. |
| `dsp/m7/l1c_fpvos.c` | `:534-555` (`HardFault_Handler`), `:557-676` (`main`) | Rename `HardFault_Handler` → `s2_l1c_hardfault()` (executes PA-OFF shutdown, records `CFSR`/`HFSR`/`state=FAULT`, notifies `s2_sim_report_fault(S2_CORE_L1C)`, returns instead of infinite `cm7_wfi()`). Split `main()` into `s2_l1c_sim_init()` + `s2_l1c_sim_step()` (single iteration of `:580-676` body). |
| `dsp/m7/l1c/rfic.c` | `:109-112` | Under `#ifdef FPVOS_HOST_SIM`, `rfic_delay_us(us)` calls `s2_sim_advance_us(us);` (avoids 500k nop spins). |
| `dsp/m7/l1c/rxdfe.c` | `:194-195` | Replace `(uint32_t)(uintptr_t)g_rx_{desc,stat}_ring[lane] + DTCM_TO_GLOBAL` with `S2_L1C_LOCAL_TO_GLOBAL(g_rx_{desc,stat}_ring[lane])` (backed via synthetic handle table or L1C DTCM arena so RXDFE MMIO model can read/write descriptor/status rings). |
| `dsp/m7/l1c/rxdfe.c` | `:549,580,594,639,644,645,717,757,769` | Wrap all 9 guest-address casts in `S2_PHYS_PTR(...)`. |
| `dsp/m7/l1c/txdfe.c` | `:508-509` | Replace `(uint32_t)(uintptr_t)g_txdfe_{cfg,sts}_ring[ch] + DTCM_TO_GLOBAL` with `S2_L1C_LOCAL_TO_GLOBAL(g_txdfe_{cfg,sts}_ring[ch])`. |
| `dsp/m7/l1c/txdfe.c` | `:189,190,191,216,217,218,554,633,635,729,866,867,868,933,936,945,948,962,963,1002,1092,1093` | Wrap all 22 guest-address casts in `S2_PHYS_PTR(...)`. |

> **Total narrowing casts resolved:** **26/26** (`ap=4, cp=2, rxdfe=2, txdfe=2, s2_crt0=1, l1c/s2_crt0=1, s2_dwc3=14`).  
> **`ap_fpvos.c` `other_uintptr` accounting (verified):** `79 = 1 (#define REG32 :43) + 1 (alignment :473) + 9 (already-host ptrs) + 68 (guest ptrs)`.  
> **Note on `txdfe.c:104-112`:** `tx_read_temps()` uses `S2_REG32(FPVOS_L1C_TEMP_LOCAL + off)` (`0x200001c0 + off`). In `s2_bus_reg32_ptr()`, **local DTCM `0x20000000..0x2009ffff` MUST alias per current executing core** (`s2_bus_current_core()`): AP → `0x60200000`, CP → `0x70200000`, L1C → `0x71200000`!

### 2.3 N3 (`zv300`) & RX-Only Build Overrides (`sim/hal/n3_contract_override.h`)

Checked-in `gen/tg_fpvos_contract.h` targets **Goggles 3 (`zv902`)**. Because `ap_fpvos.c:17`, `cp_fpvos.c:21`, `l1c_fpvos.c:19`, and `include/fpvos_tx_sched.h:193` use relative `#include "../../gen/tg_fpvos_contract.h"` (bypassing `-I`), `sim/hal/n3_contract_override.h` is force-included with `-include` and `#include`s `../../gen/tg_fpvos_contract.h` first, then `#undef`s and redefines the **9 `zv300`-varying `s2dsp` fields** from `contract.json` (plus optional `tx_live`):

| Macro | G3 (`zv902`, checked-in) | N3 (`zv300`) | N3 RX-only (`FPVOS_SIM_RX_ONLY=1`) |
| --- | --- | --- | --- |
| `TG_S2DSP_BOARD_N3` | `0` | `1` | `1` |
| `TG_S2DSP_RFIC_RX_5G_SPI_PORT` | `0` | `1` (note `rfic.c:124` `RF_SPI_PORT(logical) = logical ^ 1u`) | `1` |
| `TG_S2DSP_TX_LIVE` | `1` | `1` | `0` |
| `TG_S2DSP_FEM_5G_TX` | `87` (`0x57`) | `20` (`0x14`) | `20` |
| `TG_S2DSP_FEM_5G_TX_CH1` | `171` (`0xab`) | `160` (`0xa0`) | `160` |
| `TG_S2DSP_FEM_5G_TX_BOTH` | `183` (`0xb7`) | `180` (`0xb4`) | `180` |
| `TG_S2DSP_TXDFE_5G_LANE` | `2` | `0` | `0` |
| `TG_S2DSP_TXDFE_5G_MMIO` | `0x52087000u` | `0x52081000u` | `0x52081000u` |
| `TG_S2DSP_AFE_TX_5G_MMIO` | `0x48059600u` | `0x48059400u` | `0x48059400u` |
| `TG_S2DSP_LK_QUIET_MS` | `20` | `3` | `3` |

*(Invariant verified by `_Static_assert` at `dsp/m7/l1c/txdfe.c:30-31`: `TXDFE_MMIO == 0x52081000 + LANE*0x3000` and `AFE_TX_MMIO == 0x48059400 + LANE*0x100`.)*

---

## 3. Exact `sim/hal/` API & Authoritative Memory Map

### 3.1 `sim/hal/s2_bus.h`

```c
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum {
    S2_CORE_HOST = 0,
    S2_CORE_AP   = 1,
    S2_CORE_CP   = 2,
    S2_CORE_L1C  = 3,
    S2_CORE_DSP  = 4,
} s2_core_id;

typedef enum {
    S2_BOARD_G3 = 0, /* zv902 */
    S2_BOARD_N3 = 1, /* zv300 */
} s2_board_t;

typedef struct s2_bus_fault {
    bool       triggered;
    s2_core_id core;
    uint32_t   addr;
    uint32_t   size;
    bool       is_write;
    const char *reason;
} s2_bus_fault_t;

typedef struct s2_bus s2_bus_t;

int  s2_bus_init(s2_board_t board, bool rx_only);
void s2_bus_reset(void);
void s2_bus_shutdown(void);

void       s2_bus_set_current_core(s2_core_id core);
s2_core_id s2_bus_current_core(void);

/* Guest physical <-> host pointer translation (aborts/logs fault on OOB unless probe) */
void    *s2_sim_phys_ptr(uint32_t addr);
uint32_t s2_sim_host_to_phys(const volatile void *ptr);
bool     s2_sim_is_dma_addr(uint32_t addr); /* true iff addr in [0x61000000..0x733fffff] */

/* Synthetic handle table for host BSS/stack objects passed through 32-bit guest fields
 * (g_loop.in @ ap_fpvos.c:2039, g_rx_{desc,stat}_ring, g_txdfe_{cfg,sts}_ring). */
uint32_t s2_bus_handle_register(const volatile void *host_ptr, size_t size);
uint32_t s2_sim_l1c_ring_to_global(const volatile void *host_ptr);

/* Direct byte/word helpers for HAL, DSP, USB, and test inspection (bypass core-local alias) */
int  s2_bus_read(uint32_t phys_addr, void *out, size_t len);
int  s2_bus_write(uint32_t phys_addr, const void *data, size_t len);
void s2_bus_zero(uint32_t phys_addr, size_t len);

/* Lvalue MMIO accessors (preserve addr & 3u offset for 8/16-bit accesses) */
volatile uint32_t *s2_bus_reg32_ptr(uint32_t addr);
volatile uint16_t *s2_bus_reg16_ptr(uint32_t addr);
volatile uint8_t  *s2_bus_reg8_ptr(uint32_t addr);
void               s2_bus_flush_mmio(void);

/* Diagnostics & guard rails */
const s2_bus_fault_t *s2_bus_last_fault(void);
void s2_bus_clear_fault(void);
void s2_bus_set_strict_unmapped(bool strict); /* default true in tests */
```

### 3.2 `sim/hal/s2_clock.h`

```c
#pragma once
#include <stdint.h>
#include "s2_bus.h"

#define S2_CLK_BB_HZ         122880000u  /* BB_TIMER_0: 1024 sf x 122,880 ticks = 0x3ff1dfff */
#define S2_CLK_BB_TICKS_SF   122880u
#define S2_CLK_BB_WRAP       (1024u * 122880u) /* 125,829,120 */
#define S2_CLK_AP_MHZ        416u        /* ap_fpvos.c:45 AP_CYC_PER_MS = 416000u */
#define S2_CLK_CP_MHZ_BOOT   416u        /* LK default prior to cp_clk_init_624() */
#define S2_CLK_CP_MHZ_624    624u        /* cp_fpvos.c:379 PMU+0x114 = 0x00f00010u (1248/2) */
#define S2_CLK_L1C_MHZ       390u        /* rxdfe.c:529 comment (390 MHz CM7) */
#define S2_CLK_DSP_MHZ       819u        /* 63 * 26 MHz / 2 via DSP_PLL 0x40004020 */
#define S2_CLK_AFE_MHZ       247u        /* AFE_CORE +0x120 = 0x25 (N=38) */

void     s2_clock_init(uint64_t seed_bb_ticks);
void     s2_clock_reset(uint64_t seed_bb_ticks);
uint64_t s2_clock_bb_ticks64(void);
uint32_t s2_clock_bb28(void);            /* ((sf % 1024) << 20) | (tick % 122880) */
uint32_t s2_clock_bb_cycle(void);        /* 0x5200002c free-running linear 122.88 MHz */
uint32_t s2_clock_core_mhz(s2_core_id core);
void     s2_clock_set_core_mhz(s2_core_id core, uint32_t mhz);

/* Called by cm7_cycles() / cm7_delay_cycles() / rfic_delay_us() / cm7_nop() */
uint32_t s2_sim_cycles(void);
void     s2_sim_advance_cycles(uint32_t cycles);
void     s2_sim_advance_us(uint32_t us);
void     s2_sim_advance_bb(uint32_t bb_ticks);
void     s2_sim_on_nop(void);            /* advances 1 core cycle; batches yield every N nops */
void     s2_sim_set_bb_frozen(bool frozen); /* simulates rate-change timer pause if tested */
void     s2_clock_set_ppm_drift(int32_t ppm); /* optional XO drift injection */

/* Event callbacks triggered when BB_TIMER reaches `at_bb64` (used by RXDFE/TXDFE/SARADC) */
typedef void (*s2_clock_cb)(uint64_t now_bb64, void *ctx);
int s2_clock_schedule(uint64_t at_bb64, s2_clock_cb cb, void *ctx);
```

### 3.3 `sim/hal/s2_mmio.h`

```c
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "s2_bus.h"

/* RFIC SPI transaction trace (clean-room verification of Band-4 PLL/LPF/gain/DCOC/TX-off) */
typedef struct s2_spi_txn {
    uint64_t bb_tick;
    uint8_t  port;     /* physical SPI port 0 (0x52008800) or 1 (0x52009000) */
    uint8_t  bank;
    uint8_t  reg;
    uint8_t  val;
    bool     is_read;
    uint8_t  gpio_b1;  /* RF_GPIO_BANK1 snapshot at txn time */
    uint8_t  gpio_b2;  /* RF_GPIO_BANK2 snapshot at txn time */
} s2_spi_txn_t;

typedef struct s2_tx_burst_rec {
    uint64_t start_bb;
    uint64_t end_bb;
    uint32_t duration_ticks;
    uint32_t tx_lane_mask;
    uint8_t  rfic_gain_ch0;
    uint8_t  rfic_gain_ch1;
    uint8_t  fem_b1_peak;
    uint8_t  fem_b2_tx;
    uint8_t  fem_b2_rx_restore;
    bool     cold_switch_ok;
    bool     loopback_pa_off;
    uint32_t shmem_addr;
    uint32_t n_samples;
} s2_tx_burst_rec_t;

typedef struct s2_mmio_stats {
    uint32_t tx_forbidden_hits;  /* touches to 0x52080000..0x5209ffff or 0x520b0000..0x520b0fff in rx_only */
    uint32_t tx_dac_hits;        /* touches to 0x480580a0..0x480580ac or 0x48059400..0x480597ff in rx_only */
    uint32_t pmu_lock_violations;/* writes to PMU regs while 0x40004008 != 0x00736867 */
    uint32_t cold_sw_violations; /* SPDT 0x5200c818 changed while FEM PA on in 0x5200c814 */
    uint32_t pmu_rmw_clobbers;   /* 0x400040fc / 0x40004114 writes missing hi16 enable mask */
    uint32_t spi_txns;
    uint32_t tx_bursts;
    uint32_t dsp_kicks;
    uint32_t door2_arms;
    uint32_t dump_dma_arms;
} s2_mmio_stats_t;

void s2_mmio_init(s2_board_t board, bool rx_only);
void s2_mmio_reset(void);

/* Environmental / sensor injection hooks (used by air unit & fault tests) */
void s2_mmio_set_temps(int16_t pa0_c, int16_t pa1_c, int16_t die_d10); /* converts to SARADC raw 10-bit */
void s2_mmio_set_saradc_fault(bool stuck);
void s2_mmio_set_rfic_rc(uint8_t phys_port, uint8_t rc_code); /* default 17 (0x31 = RC_DONE | 17) */
void s2_mmio_set_rfic_dc(uint8_t ant, int16_t dc_i, int16_t dc_q);
void s2_mmio_set_spi_fail(bool fail);
void s2_mmio_set_usb_speed(uint32_t dsts_speed); /* DWC3_SPEED_SUPER (4) or HIGH (0) */

/* Peripheral progression hooks called by sim_sched & sim_dsp & sim_air */
void s2_mmio_tick(uint64_t now_bb64);
uint32_t s2_mmio_rfic_tuned_khz(uint8_t phys_port);
uint8_t  s2_mmio_rfic_gain_byte(uint8_t ant);
uint32_t s2_mmio_door2_wr_cnt(void);
uint32_t s2_mmio_dump_dma_wr_ptr(void);
void     s2_mmio_door2_commit_samples(uint32_t n_samps_per_ant); /* advances 0x521100e4 & wraps ring cursor */
void     s2_mmio_dump_dma_commit_bytes(uint32_t n_bytes);        /* advances 0x5002005c mod ring_len */
void     s2_mmio_rxdfe_complete_desc(uint32_t ant_mask, uint32_t clip_stat11, uint32_t hw_pwr24);

/* Hooks registered by Wave 3 (sim_dsp, sim_usb) and Wave 4 (sim_air) */
typedef void (*s2_dsp_kick_cb)(uint32_t boot_vec, void *ctx);
typedef void (*s2_seq0_fire_cb)(const uint32_t *seq_ram, uint32_t n_ram,
                                const uint32_t *spi_fifo, uint32_t n_spi, void *ctx);
typedef void (*s2_dwc3_event_cb)(uint32_t reg_addr, uint32_t val, void *ctx);
void s2_mmio_set_dsp_kick_cb(s2_dsp_kick_cb cb, void *ctx);
void s2_mmio_set_seq0_cb(s2_seq0_fire_cb cb, void *ctx);
void s2_mmio_set_dwc3_cb(s2_dwc3_event_cb cb, void *ctx);

/* Trace & stats inspection */
const s2_mmio_stats_t *s2_mmio_stats(void);
uint32_t s2_mmio_read_spi_trace(s2_spi_txn_t *out, uint32_t max_n);
uint32_t s2_mmio_read_tx_trace(s2_tx_burst_rec_t *out, uint32_t max_n);
void     s2_mmio_clear_traces(void);
```

### 3.4 Authoritative Guest Memory Map & Invariants

#### A. Physical RAM / TCM Apertures (Full Hardware Sizes per KB `SPARROW2_SOC_DATASHEET.md` §4.1–4.2)

| Global Range | Size | Aperture / Alias | Linker Budget (`dsp/m7/*.ld`) | Notes / Invariants |
| --- | ---: | --- | --- | --- |
| `0x00000000..0x00056fff` | 348 KiB | AP ITCM (local `0x00000000`) | `ap_fpvos.ld`: `0x00000400`, `0x28000` (160 KiB) | Backed for AP boot/vector reads only; code executes natively on host. |
| `0x60200000..0x6029ffff` | 640 KiB | **AP DTCM global** (AP local `0x20000000`) | `ap_fpvos.ld`: `0x6e500` (~441.25 KiB) | Confirmed by KB `DISC-01` (CP/L1C MPU R2 expose lower 512 KiB `0x60200000..0x6027ffff`). |
| `0x61000000..0x611fffff` | **2 MiB** | **Shared AXI SRAM** | `s2_ap_mpu_init_fpvos` R3 = `2M` | `0x61000000` `ipc.bin`, `0x61000400` `cp_ops`, `0x610004a8` `l1c_assert_flag`, `0x610004e8` `l1c_assert_info`, `0x61000800` `cp_nvram`, `0x61128000..0x6112e67f` `s2_dwc3_dma_area` (`0x6680` = **26,240 B**, fits 32 KiB gap before `0x61130000`), `0x61130000..0x6115ffff` `IPC_POOL`. |
| `0x70000000..0x7007ffff` | 512 KiB | CP ITCM | `cp_fpvos.ld`: `0x10000` (64 KiB; `mod.json:147` max `65536`) | Optional boot staging buffer for `s2_loader` tests. |
| `0x70200000..0x7029ffff` | 640 KiB | **CP DTCM global** (CP local `0x20000000`) | `cp_fpvos.ld`: `0x6de50` (~439.6 KiB) | **`0x70200100`**: `struct fpvos_cp_ctrl` (`TG_S2DSP_CP_CTRL_GLOBAL`). |
| `0x71000000..0x7104ffff` | 320 KiB | L1C ITCM | `l1c_fpvos.ld`: `0x4c800` (306 KiB; `mod.json:142` max `65536`) | Read-only from AP (`L1C_ITCM_RO_MIN..MAX`). |
| `0x71200000..0x7129ffff` | 640 KiB | **L1C DTCM global** (L1C local `0x20000000`) | `l1c_fpvos.ld`: `0x6f000` (444 KiB) | **`0x71200000`**: `fpvos_l1c_mbox` (`<= 0x100`, 252 B); **`0x71200100`**: `fpvos_l1c_tx_tlm` (64 B); **`0x71200180`**: `fpvos_l1c_hop` (32 B in 64 B slot); **`0x712001c0`**: `fpvos_l1c_temp` (64 B); `0x7120bd88`: `txdfe_5g_widx_axi`. |
| `0x72000000..0x7207ffff` | 512 KiB | **CEVA-XC DSP DMEM AXI** | — | `0x100` `DSP_MB`, `0x130` `STRIDE`, `0x138` `COMB`/`AT_QUAD`, `0x13c` `AT_CP_MRC`, `0x150..0x164` CP MRC ptrs, `0x200` `AT_NUM`, `0x3c0` `DSP_COV`/`AT_HEAD`, `0x480` `AT_COV`, `0x4c0` `AT_TURNS`, `0x5c0` `DSP_WEIGHTS`, `0x6d0` `AT_DC`, `0x2300` `AT_COV4`, `0x7e80` `AT_SYM0`, `0x1e000` `DSP_TAB`, `0x2b540` `AT_BEND`, `0x2c000` `PLANES`, `0x36800` `AT_SAID`. |
| `0x73000000..0x733fffff` | **4 MiB** | **SHARERAM** | Mapped Normal Non-Cacheable on AP & CP | Full breakdown in Table B below. |
| `0xF0000000..0xF0ffffff` | 16 MiB | **Synthetic Host Handle Arena** | Host-sim only | Maps host BSS/stack pointers (`g_loop.in`, optional RXDFE/TXDFE rings) to 32-bit guest tokens (`slot * 64 KiB` stride, aligned). `s2_sim_is_dma_addr()` returns **false** for this range. |

#### B. SHARERAM Sub-Region Layout (`0x73000000..0x733fffff`) & Overlap Rules

| Range | Size | Consumer / Contract Symbol | Alignment / Mutually-Exclusive Rule |
| --- | ---: | --- | --- |
| `0x73000000..0x73001fff` | 8 KiB | `pwr_table_shm_base` | Active regulatory region slice (synthetic in sim). |
| `0x73002800..0x73004fff` | 10 KiB | `rf_nvram_base` | TX/RX gain LUTs, offsets, PA temp curve (synthetic). |
| `0x73005000..0x73006255` | ~4.6 KiB data | `amt_shm_base` | Per-unit trims (`0x73005000..0x73006255` active data; `0x73005000+0x608+...`). |
| `0x73100000..0x73118fff` | 100 KiB | `tx_slot0_base` (`tx_buf_base`) | TXDFE2 Slot 0 (`<= 25,600` samples = 102,400 B, 8-B aligned). |
| `0x7311e000..0x73136fff` | 100 KiB | `tx_slot1_base` | TXDFE2 Slot 1 (CDD tail bounded at `0x7313c000` by `txdfe.c:552`). |
| `0x73140000..0x7314ffff` | 64 KiB | `dsp_maps2_base` | Second half of 5 MHz LDPC maps. |
| `0x73150000..0x731507ff` | 2 KiB | `dsp_image_boot_base` | 5 MHz DSP bootstrap (placeholder in sim). |
| `0x73150800..0x73150fff` | 2 KiB | `dsp_burst_boot_base` | Wide DSP bootstrap (placeholder in sim). |
| `0x73151000..0x7316bfff` | 108 KiB | `dsp_burst_thin_base` | `4 * 24 * 1152 = 110,592 B` thin-rate cell tables. |
| `0x73180000..0x73197fff` | 96 KiB | `cp_mrc_yhead_base` (`cp_mrc_shm_base`) | `Y_head[3][4][1728]`. **Inside CP `shm_range_ok()` `[0x73180000, 0x731c0000)`.** |
| `0x73198000..0x7319bfff` | 16 KiB | `cp_mrc_pilot_base` | Scattered pilots `4 x 96 ci16`. |
| `0x7319c000..0x731a3fff` | 32 KiB | `cp_mrc_said_base` | Header `said[3][1728]`. |
| `0x731a4000..0x731acfff` | 36 KiB | `cp_mrc_wbuf0_base` | CP `W_BUF[0]` (`0x8c00` used, `0x9000` slot, 64-B aligned). |
| `0x731ad000..0x731b5fff` | 36 KiB | `cp_mrc_wbuf1_base` | CP `W_BUF[1]` (`0x8c00` used, `0x9000` slot; ends `0x731b6000`). |
| `0x731c0000..0x731f7fff` | 224 KiB | `cp_mrc_stash_base` | DSP 24-sym `Z[3..26]` stash (40 MHz `burst_keeps_all()`). **Outside CP `shm_range_ok()`.** |
| `0x731f8000..0x73224fff` | 180 KiB | `dsp_burst_base` | Wide DSP image slot (shifted -32 KiB from `0x73200000` on 2026-12-29). |
| `0x73225000..0x73263fff` | 252 KiB | `dsp_burst_cells_base` | `4 * 56 * 1152 = 258,048 B` MCS 6/8/10 cell tables. |
| `0x73264000..0x73277fff` | 80 KiB | `dsp_burst_out_base` | `8 * 10,240 B` half-burst USB output ring. |
| `0x73278000..0x7327ffff` | 32 KiB | `dsp_burst_stash_base` | Wide DSP stash (ends flush at `0x73280000`). |
| **`0x73280000..0x732bffff`** | **256 KiB** | **`fiq_ring_base`** *(OVERLAY!)* | **MUTUALLY EXCLUSIVE with `dsp_image` + `dsp_maps` below!** Legacy/non-ring `tx-cal` `FIQ1` only (`rxdfe_publish_fiq1`). |
| **`0x73290100..0x732b26ff`** | **137.5 KiB** | **`dsp_image_base`** *(OVERLAY!)* | Active only in live DSP ring mode (conflicts with `fiq_ring`!). |
| **`0x732b2700..0x732bffff`** | **54.25 KiB** | **`dsp_maps_base`** *(OVERLAY!)* | Active only in live DSP ring mode (ends flush at `0x732c0000`). |
| `0x732c0000..0x732dffff` | 128 KiB | `AP_BOUNCE_BASE` | 2 × 64 KiB ping-pong USB3 IN slots (`ap_fpvos.c:170`). |
| `0x732e0000..0x73393fff` | 720 KiB | `iq_ring_base` (6 sf `DUMP_DMA` / `WIDE_RING`) | 6 × 122,880 B = 737,280 B (`WIDE_RING` = 716,800 B fits inside). |
| `0x732e0000..0x733f7fff` | 1,120 KiB | `iq_ring_base` (Door 2, 4 ant × `286,720 B`) | `4 * 71,680 * 4 B = 1,146,880 B`, ends **flush** at `0x733f8000`! |
| `0x733f8000..0x733f80ff` | 256 B | `MBOX_BASE` (`ap_fpvos.c:59`) | Legacy DSP worker heartbeat (`+0x30`). |
| `0x733f8100..0x733f81ff` | 256 B | `l1c_ctrl_base` | `L1C_CTRL_SHM_ADDR` (`[0]=FIQ1`, `[4]='FL1C'`, `[36]=rx_rate2`). |
| `0x733f8200..0x733f83ff` | 512 B | `l1c_rfc_cmd_base` | `struct l1c_rfc_cmd_shm` (`arm_magic='RFC1'`, 64 SPI + 32 desc). |
| `0x733f8400..0x733f84ff` | 256 B | `L1C_TXDFE_DESC_SHM` | 36-word TXDFE CFG handoff. |
| `0x733f8500..0x733f86b3` | 436 B | `tx_sched_base` | `struct fpvos_sched` (`FPVOS_SCHED_SIZE = 0x1b4u`, magic `'TXS1'`). |

> **Coarse check warning:** `ap_fpvos.c:108` sets `TXDFE_WIN_END = 0x731ffff8u` (which spans across `dsp_maps2`, `dsp_boot`, `dsp_burst_thin`, and `cp_mrc_*`!). `sim_mmio` / Wave 2 test `w2_hal_bus_test` MUST assert that live TXDFE DMA reads stay strictly inside `0x73100000..0x7313c000` (matching `txdfe.c:552`).

#### C. Mandatory Hardware Register & DMA Invariants (`sim/hal/s2_mmio.c`)

1. **Non-cacheable coherence invariant:** Both AP (`s2_cm7.h:179-180`) and CP (`s2_cm7.h:217`) map the full 4 MiB `0x73000000` as Normal Non-Cacheable RW/XN with `CM7_MPU_PRIVDEFENA = 1`. Sim memory is directly coherent on `s2_bus_flush_mmio()` + `atomic_thread_fence(memory_order_seq_cst)`. No simulated D-cache eviction is required, and `cp_fpvos.c`'s `shm_range_ok()` (`[0x73180000, 0x731c0000)`) is enforced in firmware itself.
2. **Door 2 monotonic reset invariant (`rxdfe.c:272`, `ap_fpvos.c:2492`):** `DOOR2_WR_CNT` (`0x521100e4`) is **monotonic free-running across stop/re-arm** (must NEVER reset to 0 on `rxdfe_door2_stop()`/`arm()`), advancing in multiples of 16 complex samples (`16 * 4 B` per lane). Meanwhile, Door 2's internal DMA write cursor **resets to `0`** on arm (`0x521100d0 = 1`), so ring offset is always `(wr_cnt - wr0) % ring_words`, matching `g_rx_door2_wr0 = S2_REG32(0x521100e4u)`.
3. **RFIC SPI read-on-poll invariant (`rfic.c:454-488`):** `rfic_spi_write()`/`rfic_spi_read()` omit `cm7_dsb()` before polling `spi+0x44u`. `s2_bus_reg32_ptr(spi_base + 0x44u)` MUST execute the SPI transaction immediately by reading `spi+0x10u` (`SPI_CFG_WRITE=0x780` / `SPI_CFG_READ=0xc00781`), `spi+0x14u` (`reg<<8|val` or `0x8000|reg<<8`), and `spi+0x1cu` (`control | 1`), latching read data into `spi+0x18u` (8-bit read at `rfic.c:485`), and setting `SPI_WRITE_DONE` (`0x2u`) / `SPI_READ_DONE` (`0x4u`). Clear W1C bits on write to `spi+0x50u`.
4. **PMU unlock & `hi16` mask invariant:** Unlock magic `0x00736867` on `0x40004008` (PMU_CRG) and `0x50013008` (MDM_CRG_RST). On `0x400040fc` and `0x40004114`, apply writes **per nibble gated by `val >> 16`**, and increment `pmu_rmw_clobbers` if a write has `(val >> 16) == 0`. `0x40004020` (DSP_PLL) and `0x40004028` (PMU_AFE_HANDSHAKE) assert bit 31 once bit 24 is written (`rfic.c:395-417` polls bit 31 **before** writing mult `63u`, so keep bit 31 asserted when mult updates cleanly!). `0x48058180` bit 0 asserts once `0x48058100 == 1u`.
5. **RX-only hardware safety guard (`DISC-05`):** Match `test/fpvos_l1c_n3_test.c:60-66`. When `rx_only == true`, record `tx_forbidden_hits++` on ANY access to `0x52080000..0x5209ffff` (`TXDFE`) OR `0x520b0000..0x520b0fff` (`TXBRP_TOP`), and `tx_dac_hits++` on `0x480580a0..0x480580ac` or `0x48059400..0x480597ff`.
6. **SARADC (`0x48046000`):** Auto-clear soft reset bit `0x10` in `+0xd4u` on read (`ap_fpvos.c:264`). Assert `SARADC_EOC_EXT` (`1u<<24`) and `SARADC_EOC_TSEN` (`0x000f0000u`) in `+0x50u` once triggered via `+0xdcu`; W1C on `+0x54u`. Provide 10-bit raw values at `+0x58 + 2*ch` (ch `0..11`, PA0=`5`, PA1=`4`) and `+0x88 + 2*i` (TSEN `0..4`). `SYSREG+0x3c` bit 25 + `SYSREG+0x38[15:12]` pre-seeded to `trim = 8`.
7. **BB_TIMER_0 (`0x52000028` / `0x5200002c` / `0x52000130`):** Refresh `0x52000028` (`bb28`) and `0x5200002c` (`bb_cycle`) on every read (because `ap_fpvos.c:356` reads `0x52000028` directly without writing `0x52000130`), and accept `0x52000130 |= 1u` cleanly (`rxdfe.c:32`).
8. **DWC3 (`0x49000000`):** Pre-seed `GSNPSID` (`0x4900c120`) = `0x5533280au`. Auto-clear `DCTL.CSFTRST` (`bit 30`). Assert `DSTS.DEVCTRLHLT` (`bit 22`) when `DCTL.RUN_STOP` (`bit 31`) is cleared. Clear `DEPCMD.CMDACT` (`bit 10`), zero status `[15:12]`, return nonzero `rsc_idx` in `[22:16]` (`1..15` per endpoint). Forward `GEVNTCOUNT0` writes (decrement), `DALEPENA`, `DCTL`, `DEPCMD` to `sim_usb` via `s2_dwc3_event_cb`.
9. **MDM_SEQ0 (`0x52000800`, RAM `0x5200d000`, SPI `0x5200d800`):** On trigger (`CTRL+0x10 = 1`), inspect `RAM` words for `0x29xxxxxx` (Bank 1), `0x2axxxxxx` (Bank 2), `0x38xxxxxx` (RXDFE/TXDFE strobe), `0x3001xxxx`/`0x3000xxxx` (TXDFE gate), `0x90xxxxxx` (RFIC SPI burst), and `0x10000000` (end). Validate cold-switching invariant (reject/count if `0x2a` occurs while FEM PA bits `f0==5` or `f1==5` in `0x5200c814`) and invoke `s2_seq0_fire_cb` to commit TX bursts to `sim_air` or strobe RXDFE lane `+0xbcu`.
10. **DUMP_DMA (`0x50020000`):** Record `ring_len` (`+0x28`), `ring_base` (`+0x2c`), stop (`+0x38=1`), start (`+0x30=1->0`), advance write cursor `+0x5c` within `[ring_base, ring_base + ring_len)`.
11. **DSP_CTL (`0x500d0000`):** Store boot vector (`+0x04`), stall (`+0x08`), and invoke `s2_dsp_kick_cb(boot_vec)` when kick (`+0x0c = 0x20u`) is written while unstalled (`+0x08 == 0`).

---

## 4. Exact `sim/cores/` APIs, Silicon Latency Tables & Anti-Deadlock Scheduling

### 4.1 Core & Scheduler Header APIs

#### `sim/cores/sim_sched.h`
```c
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "../hal/s2_bus.h"

typedef struct sim_sched_cfg {
    s2_board_t board;
    bool       rx_only;
    bool       enable_cp;          /* false tests AP wideband fallback */
    bool       enable_dsp;         /* true = bit-exact CEVA-XC C reference model */
    bool       enable_fast_mode;   /* true skips cosmetic idle spins while preserving virtual timestamps */
    uint64_t   seed;               /* deterministic PRNG seed */
    uint32_t   max_wall_ms;        /* hard anti-deadlock wall timeout (default 10000 ms) */
    uint64_t   max_bb_ticks;       /* hard virtual-time cap (0 = unlimited) */
    uint32_t   yield_nop_stride;   /* yield every N nop/poll ops (default 64) */
} sim_sched_cfg_t;

int  sim_sched_init(const sim_sched_cfg_t *cfg);
void sim_sched_shutdown(void);

/* Cooperative runtime hooks called from s2_sim_port.h / cm7_wfi() / cm7_nop() */
void sim_sched_yield(void);        /* AP yields token -> scheduler steps L1C, CP, DSP, USB, Air -> returns to AP */
void sim_sched_yield_light(void);  /* yields only once per yield_nop_stride */
bool sim_sched_should_stop(void);
void sim_sched_report_fault(s2_core_id core);

/* Pump entire 4-core + USB + Air system until `bb_ticks` virtual ticks elapse or stop/deadlock */
int  sim_sched_run_for_bb(uint64_t bb_ticks);
int  sim_sched_run_until(bool (*pred)(void *ctx), void *ctx, uint64_t max_bb_ticks);

/* Deadlock/liveness dump (prints current core, wait-loop tag, bb28, mailbox seqs, USB state) */
void sim_sched_dump_state(void);
```

#### `sim/cores/sim_ap.h`, `sim_cp.h`, `sim_l1c.h`, `sim_dsp.h`
```c
/* sim_ap.h — wraps dsp/m7/ap_fpvos.c (runs in cooperative pthread with mutex+condvar token handoff!) */
int  sim_ap_start(void);
void sim_ap_request_stop(void);
void sim_ap_join(void);
bool sim_ap_is_faulted(void);

/* sim_cp.h — wraps dsp/m7/cp_fpvos.c (non-blocking step + modeled latency) */
int  sim_cp_init(bool enabled);
void sim_cp_step(uint64_t now_bb64);
void sim_cp_set_latency(uint32_t hdr_us, uint32_t hdr_hop_us, uint32_t pil_us);
bool sim_cp_is_ready(void);
bool sim_cp_is_faulted(void);

/* sim_l1c.h — wraps dsp/m7/l1c_fpvos.c (non-blocking step + modeled retune/hop latency) */
int  sim_l1c_init(void);
void sim_l1c_step(uint64_t now_bb64);
bool sim_l1c_is_alive(void);
bool sim_l1c_is_faulted(void);

/* sim_dsp.h — bit-exact CEVA-XC reference model wrapping service/ar8030_{dsp_rx,burst}.c + fpvos_combine.h */
typedef struct sim_dsp_latency {
    uint32_t boot_us;              /* DSP boot to DSP_MB_MAGIC */
    uint32_t swap_us;              /* DSP_OP_OTHER program switch */
    uint32_t op_ring_block_us;
    uint32_t op_resample_us;       /* 5.6 MS/s DDC */
    uint32_t op_seek_us;
    uint32_t op_bins_us;
    uint32_t op_gather_us;
    uint32_t op_reply_us;
    uint32_t burst_sym_10m_us;
    uint32_t burst_sym_20m_us;
    uint32_t burst_sym_40m_us;
    uint32_t burst_hdr_us;
    uint32_t burst_pair_us;        /* MCS 6/8 fixed overhead per pair */
    uint32_t burst_pair10_us;      /* MCS 10 fixed overhead per pair */
    uint32_t burst_pass_us;        /* per LDPC pass incl. syndrome check */
    uint32_t burst_spur_us;        /* per active sparse spur lag */
} sim_dsp_latency_t;

int  sim_dsp_init(const sim_dsp_latency_t *lat);
void sim_dsp_set_air_id(uint8_t xor_id);     /* updates sym0 table matching s2_bridge_burst_sym0 */
void sim_dsp_load_maps(const uint32_t *maps, uint32_t words);
void sim_dsp_on_kick(uint32_t boot_vec);     /* schedules magic publish after boot_us */
void sim_dsp_step(uint64_t now_bb64);        /* executes queued DSP_MB jobs & clears DSP_MB+4 at completion tick */
bool sim_dsp_is_running(void);
bool sim_dsp_is_burst_mode(void);
```

**DSP reuse invariant:** `sim_dsp.c` MUST invoke existing clean-room C11 kernels directly rather than duplicating OFDM/LDPC math:
- **5 MHz program (`DSP_MB_MAGIC = 0x44565046`):** `ar8030_slot_ddc_run()`, `ar8030_slot_seek()`, `ar8030_slot_bins()`, `ar8030_slot_soft()`, `ar8030_slot_words()`, `fpvos_comb_read_n()`, and `ar8030_ul_*` / `fpvos_reply_layout.h` for `DSP_OP_REPLY`.
- **Wide program (`burst_magic = 0x44565046 ^ ...` / `FPVOS_BURST_MAGIC = 0xb`):** `ar8030_burst_tables_make()`, `ar8030_burst_row_n()`, `ar8030_burst_row_bent()`, `ar8030_burst_row_ant()`, `ar8030_burst_symbol()`, `ar8030_burst_symbol_eq()`, `ar8030_burst_llr()`, `ar8030_burst_decode()`, `ar8030_burst_still_spur()`.

### 4.2 Silicon-Measured Latency Tables (`G3 zv902` vs `N3 zv300`)

| Operation / Event | G3 (`zv902`) Value | Evidence Source | N3 (`zv300`) Value | Notes |
| --- | ---: | --- | ---: | --- |
| AP M7 core clock | **416 MHz** | `ap_fpvos.c:45` | **416 MHz** *(assumed = G3; same SoC)* | `AP_CYC_PER_MS = 416000u`. (`s2_dwc3.h:211` spins `400000` cyc.) |
| CP M7 core clock | **624 MHz** (`416` at cold boot) | `cp_fpvos.c:379-388`, `fpvos_cp_mrc.h:49` | **624 MHz** *(assumed = G3)* | `docs/status.md:79` pre-boost capture showed `416 MHz`; live code sets `PMU+0x114 = 0x00f00010u`. |
| L1C M7 core clock | **390 MHz** | `rxdfe.c:529` | **390 MHz** *(assumed = G3)* | Used for `cm7_cycles()` ratio. |
| CEVA-XC DSP clock | **819 MHz** | `ap_fpvos.c:1000`, `rfic.c:401` | **819 MHz** *(assumed = G3)* | `63 * 26 MHz / 2`. |
| AFE PLL / TX DAC clock | **247 MHz / 494 MHz** | `fpvos_l1c_lite.h:35`, `txdfe.c:40` | **247 MHz / 494 MHz** | `AFE_CORE +0x120 = 0x25`. |
| LK quiet time (`lk_quiet_ms`) | **20 ms** | `contract.json` | **3 ms** | `docs/n3.md:83`. |
| L1C Band-4 retune / hop | **~1.4 ms** (awake; `<15 ms` cold) | `l1c_fpvos.c:9,298`, `rfic.c:714` | **~1.4 ms** *(unmeasured separately)* | `HOP_AHEAD = 43008` ticks = **350 us** (`ap_fpvos.c:494`). |
| CP header (4-ant MRC+IRC) | **509–519 us** (`439–530` bench; `635` max) | `docs/status.md:79,224,775` | **509–519 us** *(same CP FW)* | Default sim: **515 us** (`+92 us` only if hop-in-header; `hop_rest` defers it). |
| CP scattered-pilot update | **284 us** | `docs/status.md:79,82` | **284 us** | Runs in parallel with DSP demap/LDPC. |
| DSP 5 MHz `OP_DDC` (2:1) | **~67 us** (41,982 pkts @ 624+ MHz ref) | `dsp/README.md:11` | same | Live 819 MHz faster; cap 1,100 us (`DSP_JOB_MAX_BB`). |
| DSP 5 MHz `OP_GATHER` (2-ant) | **~44 us** (27,180 pkts) | `dsp/README.md:12` | same | `OP_SEEK`: 114,216 pkts; `OP_BINS`: 63k–91.6k pkts. |
| DSP 5 MHz `OP_REPLY` (1 sym) | **~12 us** (7,526 pkts) | `dsp/README.md:23` | same | 14 symbols/reply. |
| DSP 5 MHz LDPC pass (2 words) | **10.1 / 9.9 / 10.4 us** (R1/2, R2/3, R3/4) | `dsp/README.md:26` | same | Clean MCS 6 half: ~70 us. Longest live job: 874 us. |
| DSP wide symbol (40 MHz CP-MRC) | **~48.5 us/sym** (air rate `48.57 us/sym`) | `docs/status.md:77`, `docs/architecture.md:191` | same | 10 MHz: ~9,100 pkts; 20 MHz: ~22,150 pkts (`dsp/README.md:36`). |
| DSP wide pair fixed (no passes) | **7.1–7.7 us** (MCS 6/8), **8.7–9.4 us** (MCS 10) | `docs/status.md:757-760` | same | Live `ap_fpvos.c:2164-2165`: `BURST_PAIR_US=8`, `BURST_PAIR10_US=9`. |
| DSP wide LDPC pass + check | **8.4–8.9 us** (`BURST_PASS_US=8` after 0-stall opt) | `docs/status.md:758`, `ap_fpvos.c:2158` | same | Sim default: `8 us` (configurable for stress tests, e.g. `+20%`). |
| RFC start latency (`lat_total`) | **125,740 ticks** (`1,023.3 us`) | `contract.json` (`docs/status.md:88`: ~20 us late) | **125,740 ticks** *(uses shared contract)* | `PRE_SLOT_ADVANCE=5280` (`42.97 us`), `TXDFE_ADVANCE=3348` (`27.25 us`), `MIN_TURNAROUND=2458` (`20.00 us`). |
| Cold-switch waits | **250 / 504 / 553 ticks** (`2.0 / 4.1 / 4.5 us`) | `contract.json`, `docs/tx_power_and_cal.md:94-95` | `>= 72 ticks/SPI word` (`fpvos_sched_n3_safe_cm`) | Hard enforced in `s2_mmio` validator. |
| Hard TX burst / duty cap | **<= 2.000 ms (`245,760` ticks) / <= 50% per 100 ms** | `contract.json`, `fpvos_l1c_lite.h:47` | Same | Duty window max = `6,144,000` ticks. |
| Thermal throttle / cutoff | **80/90 °C (-6 dB), 85/95 °C (PA off)** | `docs/tx_power_and_cal.md:83-85`, `docs/n3.md:17` | Same | Recovery below `80/90 °C` hysteresis. |

### 4.3 Deterministic Anti-Deadlock Scheduling Rules

1. **Single-owner token-passing (ZERO data races, reproducible under `-fsanitize=thread`):**
   - `ap_fpvos.c` runs inside **one** POSIX thread (`sim_ap`), because `CMD_STREAM_FIQ` / `CMD_STREAM_DUPLEX` (`ap_fpvos.c:3935-4074`) contain deeply nested blocking loops (unbounded when `continuous != 0`).
   - `sim_sched` owns a **single** `pthread_mutex_t` + `pthread_cond_t` turn token: either `sim_ap` holds the token **OR** the main scheduler loop holds the token (stepping `sim_l1c`, `sim_cp`, `sim_dsp`, `s2_mmio_tick`, `sim_usb`, `sim_air`). **No two cores ever execute simultaneously.**
   - Whenever `sim_ap` calls `cm7_wfi()`, `s2_sim_advance_*()`, `s2_dwc3_poll()` (every call or bounded stride), or hits `yield_nop_stride` inside `cm7_nop()`, it flushes MMIO (`s2_bus_flush_mmio()`), releases the token to `sim_sched`, and blocks until handed back.
2. **Symmetric virtual-time advancement:**
   - On every scheduler round, advance `BB_TIMER_0` by the minimum of `{next_scheduled_event, quantum_bb}` (default `quantum_bb = 614` ticks ≈ `5 us`; configurable down to `123` ticks = `1 us` for RFIC/RFC edge tests, or up to `12288` ticks = `100 us` during quiet idle).
   - **Never** advance `cm7_cycles()` without advancing `BB_TIMER_0` (and vice versa), unless `s2_sim_set_bb_frozen(true)` is explicitly requested by a test — otherwise `ap_calibrate_clock()` (`ap_fpvos.c:367`) or `rxdfe_start()` (`rxdfe.c:473`) diverges.
   - Inside `rxdfe_start()` (`rxdfe.c:473-477`), `cm7_nop()` advances `BB_TIMER_0` cleanly so the `[100000, 101000)` / `[112000, 113000)` subframe alignment window is always hit within `<= 1` ms virtual time (far below `400,000` nops).
3. **Modeled IPC/DSP completion latency (prevents zero-time spin bugs):**
   - `sim_cp_step()` observes `g_ctrl.req_seq != seen_seq` and sets `done_at_bb = now + lat_bb`, completing `handle_header` / `handle_pilots` **after** `done_at_bb` (publishing `ack_seq` and `w_gen` atomically, then `hop_rest` / `spur_scan_after_header`). Note: execute the C math right away into staging or at `done_at_bb` so AP's `cp_run_header()` loop (`ap_fpvos.c:2365`) naturally interleaves `burst_ahead()` DSP jobs while CP is busy — matching real silicon!
   - `sim_dsp_step()` similarly stamps `done_at_bb = now + op_lat_bb` and clears `DSP_MB + 4u` when `now_bb64 >= done_at_bb`.
4. **Hard deadlock watchdog:**
   - Track `last_progress_wall_ms` (updated whenever any mailbox seq, `heartbeat`, `ev_idx`, `door2_wr_cnt`, or `bb_ticks` advances) and `max_wall_ms` (default 10 s). On stall: invoke `sim_sched_dump_state()`, fail the test with non-zero exit code, request stop, and unblock `sim_ap` so `pthread_join()` always exits cleanly.
5. **Strict determinism:** No `rand()`, `gettimeofday()`, or `clock_gettime()` in simulation decisions. All noise, fading, and jitter derive exclusively from a seeded `xoshiro256**` PRNG initialized from `cfg->seed`.

---

## 5. Exact `sim/air/` APIs (AR8030 Air Unit & RF Channel)

### 5.1 `sim/air/sim_channel.h`

```c
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "../../include/ar8030_dsp_rx.h"
#include "../hal/s2_bus.h"

typedef struct sim_rf_params {
    uint32_t freq_khz;
    double   noise_floor_dbm;      /* e.g. -103.5 dBm @ 11.2 MHz + 6 dB NF = -97.5 dBm */
    double   path_loss_db;         /* free-space/bench loss, e.g. 40..95 dB */
    double   rx_ant_gain_db[4];    /* per-antenna static imbalance */
    int32_t  cfo_hz;               /* carrier frequency offset */
    int32_t  sfo_ppm;              /* sample clock offset (TX vs RX) */
    int32_t  sway_hz_per_ms;       /* intra-burst linear carrier sway (vibration) */
    /* Multipath fading (0 taps = AWGN-only) */
    uint32_t n_taps;
    double   tap_delay_ns[8];
    double   tap_power_db[8];
    double   doppler_hz;
    /* Co-channel interferer (for 4x4 MMSE-IRC validation) */
    bool     interferer_on;
    double   interferer_sir_db;    /* e.g. -12.0 for +12 dB interferer */
    double   interferer_aoa_rad;
    /* Analog/TX impairments */
    double   pa_compression_k;     /* 0 = linear; >0 applies smooth AM/AM squash (fpvos_bend) */
    uint16_t spur_lag[2];          /* 0 = off, else 13..431 */
    double   spur_dbc[2];
    int16_t  dc_offset_i[4];
    int16_t  dc_offset_q[4];
    double   tx_rx_leakage_db;     /* self-interference during UL reply (tests rx_mute/rx_off) */
} sim_rf_params_t;

int  sim_chan_init(uint64_t seed, s2_board_t board, const sim_rf_params_t *p);
void sim_chan_update(const sim_rf_params_t *p);

/* Synthesize 4-antenna complex int16 samples at active RXDFE rate (11.2/15.36/22.4/44.8 MS/s)
 * and write directly into Door 2 planar rings (0x732e0000 + l*286720) or DUMP_DMA interleaved ring. */
void sim_chan_push_dl_samples(uint64_t start_bb64, uint32_t n_samples,
                              uint32_t sample_rate_hz,
                              const ar8030_ci16 *air_iq, uint32_t air_rate_hz,
                              bool air_active, bool goggle_tx_active);

/* One burst pushed in pieces (sim_air_step()): level, multipath, sway, spurs and SFO are the whole burst's, whatever the pieces */
void sim_chan_burst_begin(sim_chan_burst_t *b, uint64_t start_bb64, const ar8030_ci16 *iq,
                          uint32_t n_samples, uint32_t rate_hz);
void sim_chan_push_dl_piece(const sim_chan_burst_t *b, uint32_t from, uint32_t n_samples,
                            bool goggle_tx_active);

/* Compute SNR (dB) seen at air unit for a goggles UL TX burst */
double sim_chan_eval_ul_snr_db(double goggle_tx_dbm, uint32_t bw_mhz);
```

### 5.2 `sim/air/sim_air.h`

```c
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "sim_channel.h"

typedef struct sim_air_cfg {
    uint8_t  air_addr[4];          /* XOR yields sym0 id (FPVOS_BURST_SYM0) */
    uint8_t  init_channel;         /* default 15 (5839 MHz) */
    uint8_t  init_width_mhz;       /* 5, 10, 20, or 40 */
    int8_t   init_mcs;             /* -1, 0, 3, 5, 6, 8, 10 */
    int8_t   tx_power_dbm;         /* default +14 dBm (25 mW) */
    bool     pairing_mode;         /* CH 15 only; answers any ground addr until paired */
    bool     armed;
    bool     enable_video_pattern; /* deterministic synthetic MAC/H.265-like payload bytes w/ valid CRC-16/XMODEM */
    uint32_t ul_loss_timeout_ms;   /* default 1000 ms without reply -> drop link & return to 5 MHz */
} sim_air_cfg_t;

typedef struct sim_air_stats {
    uint32_t dl_bursts_tx;
    uint32_t ul_replies_rx_ok;
    uint32_t ul_replies_missed;
    uint32_t dup_retransmits;
    uint32_t width_switches;
    uint32_t channel_hops;
    uint32_t link_drops;
    uint8_t  cur_width_mhz;
    int8_t   cur_mcs;
    uint8_t  cur_channel;
    bool     linked;
} sim_air_stats_t;

int  sim_air_init(const sim_air_cfg_t *cfg, sim_rf_params_t *rf);
void sim_air_step(uint64_t now_bb64); /* emits DL burst IQ into sim_chan on TDD grid */
void sim_air_on_goggle_tx(const s2_tx_burst_rec_t *rec, const uint8_t *iq_15m36, uint32_t n_samples);
void sim_air_request_hop(uint8_t target_channel, uint8_t countdown_bursts);
void sim_air_request_width(uint8_t target_mhz, uint8_t countdown_bursts);
void sim_air_set_powered(bool on);
const sim_air_stats_t *sim_air_stats(void);
```

### AR8030 Behavioral Parameters (Authoritative from `contract.json`, `fpvos_wide.h`, `docs/architecture.md`)

| Parameter | 5 MHz | 10 MHz | 20 MHz | 40 MHz |
| --- | ---: | ---: | ---: | ---: |
| Baseband rate (`per_ms`) | `5.6 MS/s` (radio `11.2 MS/s`) | `11.2 MS/s` | `22.4 MS/s` | `44.8 MS/s` |
| FFT / CP / symbol | `512 / 32 / 544` | `1024 / 64 / 1088` | `2048 / 128 / 2176` | `2048 / 128 / 2176` (2× speed) |
| Used tones (`m * 432`) | `432` (`m=1`) | `864` (`m=2`, note `contract.json` `tones_10m=866` incl. guards) | `1728` (`m=4`) | `1728` (`m=4`) |
| TDD cycle (`fpvos_wide.h:35`) | **`5,633.96 us`** (`177,229,057` Q8) | **`5,633.96 us`** | **`5,633.96 us`** | **`4,233.64 us`** (`133,178,799` Q8) |
| DL burst / UL offset | `~2.6 ms` / `3,298 us` | `~2.6 ms` (`+150 us` shift) | `~2.6 ms` (`+110 us` shift) | `~1.35 ms` (`-1,271 us` shift vs 5 MHz) |
| Ahead of symbol 0 (`fpvos_wide_shape.before`) | symbol 0 goes on backwards for 31/16 of its FFT: `177 us` (the bridge looks for where that begins) | Same | Same | `88.6 us` |
| Symbol 0's amplitude against the other symbols | `1` | `1.5` | `1.5` | `1.5` |
| Change of width | `fpvos_wide_carry()`'s distance holds from symbol 0 to symbol 0, not from where the bursts begin | Same | Same | Same |
| Control message without a hop (`fpvos_hop.h`) | command `1`; `5` in the last two bursts before another width | Same | Same | Same |
| Carrier seen by the bridge | `SIM_RX_LO_CFO_HZ` (`-480,062 Hz`) as `sim_rf_params_t.cfo_hz`: the goggles' LO is that far off, and the bridge takes it out | Same | Same | Same |
| Header angle (`FPVOS_BURST_SYM0_TURN`) | `0°` | `33.6°` (`401099233u`) | `33.6°` | `33.6°` |
| Header control message | 96-bit rate-1/2 LDPC (`52` control bits, CRC-16/XMODEM); `o = 218` | `o = 2` | `o = 1617` | `o = 1617` |
| MCS & LDPC (`n=2304, z=96`) | MCS `-1, 0, 3, 5, 6` (R1/2, R3/4) | MCS `-1..10` (R1/2, R3/4, R2/3) | MCS `-1..10` | MCS `-1..10` |
| Re-TX / Link loss | Duplicate whole block at `+3/+5/+7` on missed reply; `1,000 ms` w/o reply → drop link & return to 5 MHz | Same | Same | Same |
| Pairing channel | CH `15` (`5,839 MHz`) | — (pairs at 5 MHz only) | — | — |
| UL reply | 14 syms × 216 tones, CP=32, NCO `-480,062.5 Hz` (`5 MHz`), `1,675 us` (`<= 2,000 us` cap) | Same | Same | Same |

---

## 6. Exact `sim/usb/` Mock-USB Protocol Seam for `service/s2_loader.c`

### 6.1 Minimal Seam in `service/s2_loader.c` (Zero Android Changes)

`service/s2_loader.c` currently wraps all `s2_bridge_*` and `s2_radio_*` calls inside `#ifdef __ANDROID__` (`:75-1616`), with host `#else` stubs (`:1617-1778`) returning `-1`.

**Change:** Add `#if defined(__ANDROID__) || defined(FPVOS_SIM_USB)` at `service/s2_loader.c:75` and gate the four Android-only low-level helpers on `#ifdef FPVOS_SIM_USB`:
1. **`usb_find()` / `usb_wait()`** (`:207-254`) → `sim_usb_find(vid, pid, path)` / `sim_usb_wait(vid, pid, ms, stop)` (returns a synthetic handle fd >= 1000).
2. **`usb_bulk(fd, ep, data, len, ms)`** (`:256-259`) → `sim_usb_bulk(fd, ep, data, len, ms)` (executes real DWC3 EP1 OUT/IN TRB + `evbuf` + `GEVNTCOUNT0` handshake through `sim_sched_run_until()`, supporting ZLP `len == 0` return and short reads!).
3. **`bridge_open()` / `close(fd)`** (`:686-698`) → `sim_usb_open_bridge(&ep_in, &ep_out)` / `sim_usb_close(fd)` (only intercepts fds `>= SIM_USB_FD_BASE`, leaving real POSIX fds untouched).
4. **`stream_impl()` URB calls** (`:1219-1357`) → `sim_usb_urb_{submit,reap,discard,poll}()` (matching `USBDEVFS_SUBMITURB`, `USBDEVFS_REAPURBNDELAY`, `USBDEVFS_DISCARDURB`, `USBDEVFS_REAPURB`, `USBDEVFS_URB_ZERO_PACKET`, so **the real `s2_loader.c` `slot_wire_bytes()`, `slot_unfold()`, `sched_tlm_parse()`, `bridge_xfer_ex()` retry/drain logic, and 32-URB async ring run verbatim on the host!**).
5. **Android-only property / file paths** (`:30-33`, `:76-184`, `:261-455`): guard `<sys/system_properties.h>` and `tg_contract.h` with `#ifdef __ANDROID__`; under `FPVOS_SIM_USB`, `s2_detect_region_block()` and `read_pwr_region_slice()` delegate to `sim_usb_get_region_slice()` (backed by `s2_calib_synth`), and `s2_radio_load_volatile()` / `s2_radio_stock()` delegate to `sim_usb_radio_load()` / `sim_usb_radio_stock()` (which optionally run the full mock ROM `0x2ca3:0x0040` → fastboot `0x18d1:0xd00d` → LK `dw`/`mw`/`mc`/`chain 0x400` → DWC3 `0x1209:0x5332` state machine).

### 6.2 `sim/usb/sim_usb.h`

```c
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SIM_USB_FD_BASE 10000

typedef struct sim_usb_faults {
    uint32_t drop_every_n_in;       /* 0 = off */
    uint32_t inject_zlp_every_n;    /* tests ZLP skipping in bridge_xfer_ex */
    uint32_t truncate_out_after_b;  /* triggers FPVS_FAIL_DATA 3s drain path */
    bool     force_disconnect;      /* triggers DWC3_DEVT_DISCONN */
    uint32_t stall_ep1_in_ms;       /* tests timeouts & abort path */
    uint32_t force_hs_speed;        /* 1 = 512 B MPS HS fallback, 0 = 1024 B MPS SS */
} sim_usb_faults_t;

int  sim_usb_init(void);
void sim_usb_shutdown(void);
void sim_usb_set_faults(const sim_usb_faults_t *f);

/* Hook wired to s2_mmio_set_dwc3_cb(): processes DEPCMD(STARTTRANSFER/ENDTRANSFER/SETEPCONFIG),
 * DCTL(RUN_STOP/CSFTRST), GEVNTCOUNT0 decrements against real s2_dwc3_dma_area at 0x61128000. */
void sim_usb_on_dwc3_write(uint32_t reg_addr, uint32_t val, void *ctx);

/* Pumps EP0 enumeration (USBRST -> CONNECTDONE -> GET_DESCRIPTOR -> SET_ADDRESS -> SET_CONFIGURATION(1))
 * and pending EP1 OUT/IN TRBs whenever scheduler ticks. */
void sim_usb_pump(uint64_t now_bb64);
bool sim_usb_is_enumerated(void);
uint32_t sim_usb_last_speed(void);

/* Seam called by service/s2_loader.c when compiled with -DFPVOS_SIM_USB */
int  sim_usb_open_bridge(int *out_ep_in, int *out_ep_out);
int  sim_usb_close(int fd);
int  sim_usb_bulk(int fd, int ep, const void *data, unsigned len, unsigned timeout_ms);
int  sim_usb_urb_submit(int fd, int ep, void *buf, int len, unsigned flags, void *ctx);
int  sim_usb_urb_reap(int fd, void **out_ctx, int *out_actual, int *out_status, bool blocking);
int  sim_usb_urb_discard(int fd, void *ctx);
int  sim_usb_poll(int fd, int timeout_ms);
int  sim_usb_get_region_slice(uint32_t region_blk, uint8_t out[8192]);
int  sim_usb_radio_load(const void *plan, const volatile int *stop);
int  sim_usb_radio_stock(int wait);
```

---

## 7. Concrete Test & Acceptance Matrix (Waves 2, 3, and 4)

All host builds/tests execute in **WSL2** (`gcc` AND `clang`, `-std=c11 -Wall -Wextra -Werror`, zero warnings).

| Wave | Target | Compilers / Sanitizers | What It Verifies | Pass / Acceptance Criteria |
| :-: | --- | --- | --- | --- |
| **2** | `w2_arm_parity.sh` | ARM `clang`/`tinkerglass` (no `FPVOS_HOST_SIM`) | Zero regression to production M7 binaries | Exact SHA-256 match vs `baseline_arm_hashes.json` for `fpvos_ap`, `fpvos_cp`, `fpvos_l1c` |
| **2** | `w2_hal_bus_test` | `gcc`, `clang`, ASan+UBSan | All 6 apertures, core-local `0x20000000` aliasing (`AP->0x60200000`, `CP->0x70200000`, `L1C->0x71200000`), `S2_HOST_TO_PHYS` returning `0u` for host stack/BSS (ASLR safety!), handle arena (`g_loop.in`), SHARERAM overlay assertion, PMU `hi16` mask tracking | 0 faults, 0 leaks, 0 UB, `pmu_rmw_clobbers == 0` |
| **2** | `w2_mmio_rxdfe_test` | `gcc`, `clang`, ASan+UBSan | RFIC SPI read-on-poll (no `cm7_dsb`), 8-bit `spi+0x18` & 16-bit SARADC offset preservation, `BB_TIMER_0` fresh + `0x52000130` latch, Door 2 monotonic `0x521100e4` across stop/re-arm, RX-only guard catching both `0x52080000..0x5209ffff` and `0x520b0000..0x520b0fff` | All assertions pass; intentional RX-only violation increments `tx_forbidden_hits == 1` |
| **2** | Compile gate (`ap/cp/l1c_fpvos_sim.o`) | `gcc`, `clang` (G3, N3, N3-RX-only) | Clean compilation of real `dsp/m7/*.c` with `-std=c11 -Wall -Wextra -Werror` | **0 errors, 0 warnings** across all 3 cores × 3 board configs = 9 object builds |
| **3** | `w3_boot_ipc_test` | `gcc`, `clang`, ASan+UBSan+TSan | Full cold boot AP+CP+L1C+DSP: `ap_thermal_init` EOC, `s2_dwc3_init` SS enum, `l1c` `PF1L` heartbeat & AFE lock, `cp` `FPCM` 624 MHz & `ready=1`, `dsp_boot` `0x44565046`, 100% deterministic under same seed | Boot `< 50 ms` virtual, `< 2 s` wall; 0 races under TSan; `pmu_lock_violations == 0` |
| **3** | `w3_usb_loader_test` | `gcc`, `clang`, ASan+UBSan+TSan | Real `service/s2_loader.c` over `sim_usb`: `RDSHM`, `WRSHM` (4 KiB), `TUNE_5G`, `TX_INFO`, `TX_PWR`, `DSP_CTL`, `SCHED_CTL`, `STREAM_FIQ`, `STREAM_DUPLEX`, HS 512 B fallback, ZLP skips, `FPVS_FAIL_DATA` drain, disconnect recovery | Byte-exact SHM readback, `slot_unfold()` matches, clean recovery on every injected fault |
| **3** | `w3_cp_mrc_dsp_test` | `gcc`, `clang`, ASan+UBSan | Real AP→CP `REQ_HEADER` (4-ant) + `REQ_PILOTS`, `cp_mrc` vs host reference, `DSP_OP_OTHER` switch 5↔wide, Door 2 4-ant `burst_clock()`, `TX_LOOPBACK` PA-OFF invariant (`RF_GPIO_BANK1 == 0`) | Bit-exact `W_BUF` / `out_signs` / `out_rate` match; `cold_sw_violations == 0`; `loopback_pa_off == true` |
| **4** | `w4_e2e_link_test` (G3 & N3) | `gcc`, `clang`, ASan+UBSan | Full closed-loop link: AP+CP+L1C+DSP+`sim_usb`+`sim_air`+`sim_channel` across **5, 10, 20, 40 MHz**, MCS `-1, 0, 3, 5, 6, 8, 10`, pairing CH 15, UL replies scheduled & decoded | `0` missed bursts post-lock, `0` failed LDPC words at clean SNR, `tx_burst <= 2.0 ms`, `duty <= 50%`, `cold_sw_violations == 0`, identical trace hash across 2 runs with same `--seed` |
| **4** | `w4_hop_width_fade_test` (G3 & N3) | `gcc`, `clang`, ASan+UBSan | Dynamic width step 5→10→20→40→5 MHz, CH hop (incl. `hop_rest()` at 40 MHz), 100 ns multipath @ 20 m/s, **+12 dB co-channel interferer** (CP-MRC vs 4x4 MMSE-IRC), PA `80/85 °C` thermal throttle/cutoff/recovery, forced 1 s air-unit silence → relink | Hop followed with `0` late bursts, MMSE-IRC recovers `0` failed words where pure MRC fails, `-6 dB` throttle @ `80 °C`, hard PA-off @ `85 °C`, auto-resume `< 80 °C`, clean shutdown `< 10 s` wall |
| **4** | `w4_stream_test` (G3 & N3) | `gcc`, ASan+UBSan | The bridge's own receive loop: `s2_bridge_stream_duplex()` (`RING`, `DDC`, `QUAD`) while `ap_fpvos.c` finds, follows and decodes `sim_air`'s bursts; 20 and 40 MHz at MCS 6, 8, 10; 24 changes 20 <-> 40 MHz. Not in it: 5 and 10 MHz, the login, replies that reach the air unit, fading | No half burst wrong; none missing but the first and the last; hardly a pass of the error correction; no search after the one at the start |
| **4** | `w4_n3_rxonly_test` | `gcc`, `clang`, ASan+UBSan | `zv300` with `FPVOS_SIM_RX_ONLY=1` (`TG_S2DSP_TX_LIVE=0`) runs boot + CH 15 tune + RX capture + rejects live TX `SCHED_CTL` | `tx_forbidden_hits == 0`, `tx_dac_hits == 0`, live TX schedule rejected with error status |

---

## 8. Verified Discrepancies (Live Firmware Wins) & Adversarial Audit Corrections

### 8.1 KB / Stale-Comment vs Live Firmware (`dsp/m7/` & `contract.json`) Discrepancies

| # | Topic | Static KB / Stale Comment | Authoritative Live Firmware / `contract.json` |
| :-: | --- | --- | --- |
| D1 | **CP role & clock** | KB `04_cp_mac_control.md:33,67,72,621` says stock CP runs MAC/LMAC/HARQ with `SystemCoreClock = 600 MHz` (`624 MHz` `[OPEN]`). `docs/status.md:79` (2026-12-26) recorded `416 MHz` pre-boost. | Live `cp_fpvos.c:379-388` writes `PMU+0x114 = 0x00f00010u` (**624 MHz** = 1248/2) and runs the 4-ant MRC/IRC coprocessor (`fpvos_cp_mrc.h:49`). |
| D2 | **AP header `"no cp.img"`** | `ap_fpvos.c:5` says `"no cp.img"`. | Live `ap_fpvos.c:2221-2398` + `s2_loader.c:596-637` boot & coordinate `fpvos_cp.bin` via `0x70200100`. |
| D3 | **CP/AP MPU & SHARERAM cacheability** | KB `03_ap_m7_usb_ipc.md:25` / `04_cp_mac_control.md:92` report stock `PRIVDEFENA = 0` & unaligned AP R11 (`0x733c0000 -> 0x73380000`). Stale `cp_fpvos.c:8-9` & `fpvos_cp_mrc.h:146` say WB-WA + D-cache clean. | Live `s2/s2_cm7.h:155,179-180,193,202,217,231` + `cp_fpvos.c:231-233` enable `CM7_MPU_PRIVDEFENA` and map full 4 MiB `0x73000000` **Normal Non-Cacheable RW/XN** (zero DCIMVAC/DCCMVAC loops). |
| D4 | **N3 `tx_live`** | `l1c_fpvos.c:31` comment describes N3 with `tx_live = 0` (RX-only). | `contract.json` sets `"tx_live": { "zv902": 1, "zv300": 1 }` (both G3 & N3 transmit; RX-only is an optional build override per `docs/n3.md:54-56`). |
| D5 | **Linker comments vs lengths & `mod.json`** | `l1c_fpvos.ld:5` says `"max 64 KiB"`; `cp_fpvos.ld:5` says `"max 440 KiB"`. | `l1c_fpvos.ld:13` allocates `0x4c800` (306 KiB) while `mod.json:142` caps `fpvos_l1c_standalone.bin` at `65536`; `cp_fpvos.ld:13` allocates `0x10000` (64 KiB), matching `mod.json:147` (`65536`). |
| D6 | **RX gain LUT entries** | KB `05_l1c_rfic_fem_gain.md:311` lists 46-entry table in `rf_nvram.bin` (`0x73002b54`, entry 45 `[OPEN]`). | Live `fpvos_l1c_lite.h:47,305-315` uses **44 entries** (`0x16..0x80`, +45..-41 dB, 2 dB/step). |
| D7 | **RX-only guard gap (`DISC-05`)** | KB `SPARROW2_SOC_DATASHEET.md` notes legacy `s2_hw.h` missed `TXBRP_TOP` (`0x520b0000..0x520b0137`). | Live `test/fpvos_l1c_n3_test.c:60-61` ALREADY blocks both `0x52080000..0x5209ffff` and `0x520b0000..0x520b0fff`. `s2_mmio.c` matches. |
| D8 | **TDD cycle `period_q8` & 40 MHz** | `contract.json` `ar8030.tdd_cycle_us = 5634` (5/10/20 MHz only); `fpvos_tx_sched.h:47` comment says `177,227,162`. | Live `fpvos_wide.h:35` uses **`177229057u`** (`5633.96 us`) for 5/10/20 MHz and **`133178799u`** (`4233.64 us`) for 40 MHz. |
| D9 | **`TXDFE_WIN_END` coarse bound** | `ap_fpvos.c:108` defines `TXDFE_WIN_END = 0x731ffff8u` (spans `dsp_maps2`, `dsp_boot`, `cp_mrc_*`). | `txdfe.c:552` bounds CDD tail strictly to `0x73100000..0x7313c000`. |
| D10 | **`s2_dwc3_dma_area` size & clock** | `s2_dwc3.h:153` says `"26 KiB"`; `s2_dwc3.h:211` sleeps `400000u` cyc/ms. | Exact `sizeof` = **`0x6680 = 26,240 B`** (fits 32 KiB gap before `0x61130000`). AP runs at `416 MHz` (`AP_CYC_PER_MS = 416000u`). |
| D11 | **Hardcoded addresses outside `contract.json`** | `contract.json` intends single source of truth. | Hardcoded in `fpvos_l1c_lite.h:22,25,26,29`, `ap_fpvos.c:47-56,87-88,107-110,170`, `l1c/txdfe.c:41-43,552`, `l1c_fpvos.c:32,55`, `l1c/rxdfe.c:39`. Sim mirrors exact literals verified above. |
| D12 | **`0x51200000` retracted MMIO** | Early notes called `0x51200000` `L1C_MDM_5120`. | Both KB `SPARROW2_SOC_DATASHEET.md` and `rxdfe.c:46` confirm it is the L1C local→global DTCM alias offset (`0x200xxxxx -> 0x712xxxxx`), NOT MMIO. |
| D13 | **`BURST_PASS_US` evolution** | `docs/status.md:338,761` cite older `23 us` and `10 us` estimates. | Live `ap_fpvos.c:2158,2164,2165` use `BURST_PASS_US=8`, `BURST_PAIR_US=8`, `BURST_PAIR10_US=9` (after Pass 2 0-stall opt, 2026-12-29). |

### 8.2 Adversarial Audit Corrections Made to Wave 1 (`audit_fw.md`)

1. **Missed already-host pointer `ap_fpvos.c:2034`:** `audit_fw.md` §2.2 listed 8 already-host pointers (`:475,1894,1931,1936,1940,1968,3030,4164`) and claimed all remaining casts wrap cleanly with `S2_PHYS_PTR`. **Fixed:** `ap_fpvos.c:2034` (`g_loop.in`) is also an already-host pointer — wrapping it would crash. Total unwrapped host pointers = **9** (+ `:473` alignment check).
2. **Missed active SHARERAM overlay (`fiq_ring` ↔ `dsp_image`/`dsp_maps`):** `audit_fw.md` §6.7 flagged `TXDFE_WIN_END`, but missed that `fiq_ring_base` (`0x73280000..0x732bffff`) **directly overlaps** `dsp_image_base` (`0x73290100..0x732b26ff`) and `dsp_maps_base` (`0x732b2700..0x732bffff`) in `contract.json`. **Fixed** in §3.4B as a mutually-exclusive mode invariant.
3. **Under-sized AXI SRAM aperture (`audit_fw.md` §2.3):** Listed `0x61000000..0x6115ffff` (1.375 MiB). **Fixed** to full hardware `0x61000000..0x611fffff` (2 MiB, matching KB `SPARROW2_SOC_DATASHEET.md` §4.3 & `s2_ap_mpu_init_fpvos` R3 `CM7_RASR_SIZE_2M`).
4. **Expanded `WIDE_RING` & Door 2 long-ring flush end:** `audit_fw.md` §7 left `WIDE_RING` unexpanded. **Fixed** directly from `ap_fpvos.c:1702-1713`: `WIDE_RING = 716800u`, `WIDE_PARTS = 6u`, `WIDE_PARTS4 = 12u`, `DOOR2_LANE_STRIDE = 286720u`, `DOOR2_RING_WORDS = 44800u`, `DOOR2_RING_LONG = 71680u` (4 long rings end flush at `MBOX_BASE = 0x733f8000`).
5. **Added 3 critical MMIO/hardware invariants omitted by `audit_fw.md`:** (a) Door 2 `0x521100e4` monotonic free-running counter across stop/re-arm (`rxdfe.c:272`), (b) `BB_TIMER_0` (`0x52000028`) continuous-fresh read + `0x52000130` latch (`rxdfe.c:32`, `ap_fpvos.c:356`), (c) `PMU_DSP_PLL_CTRL` (`0x40004020`) bit-31 polled **before** mult `63u` write in `rfic.c:405-417` vs **after** in `ap_fpvos.c:1058-1067`.
6. **Corrected `mod.json` line citations:** `"max": 65536` is at `mod.json:142` (`fpvos_l1c_standalone.bin`) and `mod.json:147` (`fpvos_cp.bin`), not `:141`/`:146`.
7. **Noted `ap_fpvos.c:4082` exit reason threshold:** Loop condition at `:3936` is `idle_ms < 500u`, while `exit_why = 3u` classification at `:4082` triggers at `idle_ms >= 250u`.
8. **Noted `s2_dwc3.h:211` 4% delay discrepancy** (`400000u` cyc/ms vs `416000u` AP clock) and **exact `cp_fpvos.c:109` `shm_range_ok()` boundary** (`[0x73180000, 0x731c0000)` excludes `cp_mrc_stash_base = 0x731c0000`).
9. **Specified Windows→WSL2 toolchain constraint:** Verified native Windows `PATH` has `wsl.EXE` only (no `cc`/`gcc`/`clang`), so Wave 2–4 build/test steps target WSL2.
10. **Completed missing `audit_kb.md` & `audit_phy_host.md` scopes directly:** Added full `sim/air/` AR8030 behavioral table (§5), `sim/usb/` `s2_loader.c` exact `#ifdef FPVOS_SIM_USB` seam (§6), `sim/cores/sim_dsp.c` reuse of existing bit-exact C11 engines (§4.1), and G3/N3 silicon latency table (§4.2).
