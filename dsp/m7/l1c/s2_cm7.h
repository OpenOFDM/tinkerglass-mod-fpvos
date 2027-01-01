/* SPDX-License-Identifier: MIT */
/*
 * s2_cm7.h — Minimal ARM Cortex-M7 architectural & MMIO primitives for standalone Sparrow2 L1C.
 */
#ifndef FPVOS_S2_CM7_H
#define FPVOS_S2_CM7_H

#include <stdint.h>
#ifdef FPVOS_HOST_SIM
#include <stdatomic.h>
#endif

#ifndef S2_REG32
#define S2_REG32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))
#endif
#ifndef S2_REG16
#define S2_REG16(addr) (*(volatile uint16_t *)(uintptr_t)(addr))
#endif
#ifndef S2_REG8
#define S2_REG8(addr)  (*(volatile uint8_t  *)(uintptr_t)(addr))
#endif
#ifndef S2_PHYS_PTR
#define S2_PHYS_PTR(T, addr)        ((T *)(uintptr_t)(addr))
#endif
#ifndef S2_HOST_TO_PHYS
#define S2_HOST_TO_PHYS(ptr)        ((uint32_t)(uintptr_t)(ptr))
#endif
#ifndef S2_L1C_LOCAL_TO_GLOBAL
#define S2_L1C_LOCAL_TO_GLOBAL(ptr) ((uint32_t)(uintptr_t)(ptr) + 0x51200000u)
#endif

#define CM7_SCB_VTOR   0xe000ed08u
#define CM7_SCB_CFSR   0xe000ed28u
#define CM7_SCB_HFSR   0xe000ed2cu
#define CM7_SCB_CPACR  0xe000ed88u

#ifdef FPVOS_HOST_SIM
static inline void cm7_dsb(void) { atomic_thread_fence(memory_order_seq_cst); s2_bus_flush_mmio(); }
static inline void cm7_isb(void) { atomic_thread_fence(memory_order_seq_cst); s2_bus_flush_mmio(); }
static inline void cm7_dmb(void) { atomic_thread_fence(memory_order_seq_cst); s2_bus_flush_mmio(); }
static inline void cm7_nop(void) { s2_sim_on_nop(); }
static inline void cm7_wfi(void) { s2_sim_yield(); }
#else
static inline void cm7_dsb(void) { __asm__ volatile("dsb sy" ::: "memory"); }
static inline void cm7_isb(void) { __asm__ volatile("isb sy" ::: "memory"); }
static inline void cm7_dmb(void) { __asm__ volatile("dmb sy" ::: "memory"); }
static inline void cm7_nop(void) { __asm__ volatile("nop"); }
static inline void cm7_wfi(void) { __asm__ volatile("wfi" ::: "memory"); }
#endif /* FPVOS_HOST_SIM */

#endif /* FPVOS_S2_CM7_H */
