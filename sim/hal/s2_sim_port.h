/* SPDX-License-Identifier: MIT */
/*
 * s2_sim_port.h — Force-included portability header for -DFPVOS_HOST_SIM.
 *
 * Supplies lvalue MMIO accessors, guest/host address translation macros,
 * cooperative runtime hooks, and optional zv300 (Goggles N3) contract overrides.
 */
#ifndef S2_SIM_PORT_H
#define S2_SIM_PORT_H

#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#if defined(FPVOS_SIM_BOARD_N3) && (FPVOS_SIM_BOARD_N3 != 0)
#include "n3_contract_override.h"
#endif

#include "s2_bus.h"
#include "s2_clock.h"

#ifdef FPVOS_HOST_SIM
#ifdef S2_REG32
#undef S2_REG32
#endif
#ifdef S2_REG16
#undef S2_REG16
#endif
#ifdef S2_REG8
#undef S2_REG8
#endif
#ifdef REG32
#undef REG32
#endif

#define S2_REG32(addr) (*s2_bus_reg32_ptr((uint32_t)(addr)))
#define S2_REG16(addr) (*s2_bus_reg16_ptr((uint32_t)(addr)))
#define S2_REG8(addr)  (*s2_bus_reg8_ptr((uint32_t)(addr)))
#define REG32(addr)    S2_REG32(addr)

#define S2_PHYS_PTR(T, addr)        ((T *)s2_sim_phys_ptr((uint32_t)(addr)))
#define S2_HOST_TO_PHYS(ptr)        (s2_sim_host_to_phys((const volatile void *)(ptr)))
#define S2_L1C_LOCAL_TO_GLOBAL(ptr) (s2_sim_l1c_ring_to_global((const volatile void *)(ptr)))
#else
#define S2_PHYS_PTR(T, addr)        ((T *)(uintptr_t)(addr))
#define S2_HOST_TO_PHYS(ptr)        ((uint32_t)(uintptr_t)(ptr))
#define S2_L1C_LOCAL_TO_GLOBAL(ptr) ((uint32_t)(uintptr_t)(ptr) + 0x51200000u)
#endif

static inline bool s2_sim_is_rx_only(void)
{
#if defined(FPVOS_SIM_RX_ONLY) && (FPVOS_SIM_RX_ONLY != 0)
    return true;
#elif defined(TG_S2DSP_TX_LIVE) && (TG_S2DSP_TX_LIVE == 0)
    return true;
#else
    return false;
#endif
}

#endif /* S2_SIM_PORT_H */
