/* SPDX-License-Identifier: MIT */
/*
 * s2_bus.h — Guest physical memory map, core-local DTCM aliasing, synthetic host
 * handle arena, and lvalue MMIO shadow accessors for the Sparrow2 co-simulator.
 */
#ifndef S2_BUS_H
#define S2_BUS_H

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
    bool        triggered;
    s2_core_id  core;
    uint32_t    addr;
    uint32_t    size;
    bool        is_write;
    const char *reason;
} s2_bus_fault_t;

typedef struct s2_bus s2_bus_t;

/* Authoritative guest aperture bases and sizes (sim/DESIGN.md section 3.4A) */
#define S2_AP_ITCM_BASE      0x00000000u
#define S2_AP_ITCM_SIZE      (348u * 1024u)
#define S2_LOCAL_DTCM_BASE   0x20000000u
#define S2_LOCAL_DTCM_SIZE   (640u * 1024u)
#define S2_AP_DTCM_BASE      0x60200000u
#define S2_AP_DTCM_SIZE      (640u * 1024u)
#define S2_SHARED_SRAM_BASE  0x61000000u
#define S2_SHARED_SRAM_SIZE  (2u * 1024u * 1024u)
#define S2_CP_ITCM_BASE      0x70000000u
#define S2_CP_ITCM_SIZE      (512u * 1024u)
#define S2_CP_DTCM_BASE      0x70200000u
#define S2_CP_DTCM_SIZE      (640u * 1024u)
#define S2_L1C_ITCM_BASE     0x71000000u
#define S2_L1C_ITCM_SIZE     (320u * 1024u)
#define S2_L1C_DTCM_BASE     0x71200000u
#define S2_L1C_DTCM_SIZE     (640u * 1024u)
#define S2_DSP_DMEM_BASE     0x72000000u
#define S2_DSP_DMEM_SIZE     (512u * 1024u)
#define S2_SHARERAM_BASE     0x73000000u
#define S2_SHARERAM_SIZE     (4u * 1024u * 1024u)

#define S2_HANDLE_ARENA_BASE 0xf0000000u
#define S2_HANDLE_SLOT_SIZE  0x00010000u /* 64 KiB */
#define S2_HANDLE_SLOT_COUNT 256u
#define S2_HANDLE_ARENA_SIZE (S2_HANDLE_SLOT_SIZE * S2_HANDLE_SLOT_COUNT)

int  s2_bus_init(s2_board_t board, bool rx_only);
void s2_bus_reset(void);
void s2_bus_shutdown(void);

void       s2_bus_set_current_core(s2_core_id core);
s2_core_id s2_bus_current_core(void);

/* Guest physical <-> host pointer translation */
void    *s2_sim_phys_ptr(uint32_t addr);
uint32_t s2_sim_host_to_phys(const volatile void *ptr);
bool     s2_sim_is_dma_addr(uint32_t addr); /* true iff addr in [0x61000000..0x733fffff] */

/* Synthetic handle table for host BSS/stack objects passed through 32-bit guest fields */
uint32_t s2_bus_handle_register(const volatile void *host_ptr, size_t size);
uint32_t s2_sim_l1c_ring_to_global(const volatile void *host_ptr);

/* Direct byte/word helpers (bypass core-local alias) */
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
void s2_bus_set_strict_unmapped(bool strict);

#endif /* S2_BUS_H */
