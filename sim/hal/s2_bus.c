/* SPDX-License-Identifier: MIT */
/*
 * s2_bus.c — Guest physical RAM/TCM apertures, core-local DTCM aliasing,
 * synthetic host handle arena (ASLR-safe), and deferred-write MMIO shadow table.
 */
#include "s2_bus.h"
#include "s2_mmio.h"

#include <stdlib.h>
#include <string.h>

#define S2_NUM_APERTURES 9u
#define S2_SHADOW_SLOTS  32u

struct s2_aperture {
    uint32_t base;
    uint32_t size;
    uint8_t *raw;
    uint8_t *mem; /* 64-byte aligned */
};

struct s2_handle_slot {
    bool     used;
    uint32_t slot_count;
    uintptr_t host_base;
    size_t   size;
};

struct s2_mmio_shadow {
    bool     active;
    uint32_t aligned_addr;
    uint32_t orig_word;
    uint32_t word;
    bool     hit_tx_guard;
};

struct s2_bus {
    bool                  initialized;
    bool                  strict_unmapped;
    s2_board_t            board;
    bool                  rx_only;
    s2_core_id            cur_core;
    s2_bus_fault_t        last_fault;
    struct s2_aperture    ap[S2_NUM_APERTURES];
    struct s2_handle_slot handles[S2_HANDLE_SLOT_COUNT];
    struct s2_mmio_shadow shadow[S2_SHADOW_SLOTS];
    uint32_t              shadow_next;
    bool                  flushing;
    uint32_t              unmapped_sink;
};

static const struct {
    uint32_t base;
    uint32_t size;
} k_aperture_desc[S2_NUM_APERTURES] = {
    { S2_AP_ITCM_BASE,     S2_AP_ITCM_SIZE     },
    { S2_AP_DTCM_BASE,     S2_AP_DTCM_SIZE     },
    { S2_SHARED_SRAM_BASE, S2_SHARED_SRAM_SIZE },
    { S2_CP_ITCM_BASE,     S2_CP_ITCM_SIZE     },
    { S2_CP_DTCM_BASE,     S2_CP_DTCM_SIZE     },
    { S2_L1C_ITCM_BASE,    S2_L1C_ITCM_SIZE    },
    { S2_L1C_DTCM_BASE,    S2_L1C_DTCM_SIZE    },
    { S2_DSP_DMEM_BASE,    S2_DSP_DMEM_SIZE    },
    { S2_SHARERAM_BASE,    S2_SHARERAM_SIZE    },
};

static struct s2_bus g_bus;

static uint8_t *align64_ptr(uint8_t *p)
{
    uintptr_t addr = (uintptr_t)p;
    uintptr_t rem  = addr & 63u;
    return rem ? (p + (64u - rem)) : p;
}

static void record_fault(uint32_t addr, uint32_t size, bool is_write, const char *reason)
{
    g_bus.last_fault.triggered = true;
    g_bus.last_fault.core      = g_bus.cur_core;
    g_bus.last_fault.addr      = addr;
    g_bus.last_fault.size      = size;
    g_bus.last_fault.is_write  = is_write;
    g_bus.last_fault.reason    = reason;
}

static bool is_mmio_addr(uint32_t addr)
{
    return (addr >= 0x40000000u && addr <= 0x5fffffffu) ||
           (addr >= 0xe0000000u && addr <= 0xe00fffffu);
}

static uint32_t resolve_local_alias(uint32_t addr, bool *bad_local)
{
    if (bad_local) *bad_local = false;
    if (addr >= S2_LOCAL_DTCM_BASE && addr < S2_LOCAL_DTCM_BASE + S2_LOCAL_DTCM_SIZE) {
        uint32_t off = addr - S2_LOCAL_DTCM_BASE;
        switch (g_bus.cur_core) {
        case S2_CORE_AP:  return S2_AP_DTCM_BASE + off;
        case S2_CORE_CP:  return S2_CP_DTCM_BASE + off;
        case S2_CORE_L1C: return S2_L1C_DTCM_BASE + off;
        default:
            if (bad_local) *bad_local = true;
            return addr;
        }
    }
    return addr;
}

static uint8_t *lookup_phys_aperture(uint32_t phys_addr, uint32_t *avail_out)
{
    for (uint32_t i = 0u; i < S2_NUM_APERTURES; i++) {
        uint32_t base = g_bus.ap[i].base;
        uint32_t size = g_bus.ap[i].size;
        if (g_bus.ap[i].mem && phys_addr >= base && (phys_addr - base) < size) {
            uint32_t off = phys_addr - base;
            if (avail_out) *avail_out = size - off;
            return g_bus.ap[i].mem + off;
        }
    }
    return NULL;
}

static uint8_t *lookup_handle_arena(uint32_t addr, uint32_t *avail_out)
{
    if (addr < S2_HANDLE_ARENA_BASE) return NULL;
    uint32_t arena_off = addr - S2_HANDLE_ARENA_BASE;
    if (arena_off >= S2_HANDLE_ARENA_SIZE) return NULL;
    uint32_t slot = arena_off / S2_HANDLE_SLOT_SIZE;
    if (!g_bus.handles[slot].used) return NULL;

    /* Walk back if this slot belongs to a multi-slot allocation */
    uint32_t head = slot;
    while (head > 0u && g_bus.handles[head].slot_count == 0u) head--;
    if (!g_bus.handles[head].used || g_bus.handles[head].slot_count == 0u) return NULL;

    uint32_t byte_off = (slot - head) * S2_HANDLE_SLOT_SIZE + (arena_off % S2_HANDLE_SLOT_SIZE);
    if (byte_off >= g_bus.handles[head].size) return NULL;
    if (avail_out) *avail_out = (uint32_t)(g_bus.handles[head].size - byte_off);
    return (uint8_t *)g_bus.handles[head].host_base + byte_off;
}

int s2_bus_init(s2_board_t board, bool rx_only)
{
    s2_bus_shutdown();
    memset(&g_bus, 0, sizeof(g_bus));
    g_bus.board           = board;
    g_bus.rx_only         = rx_only;
    g_bus.strict_unmapped = true;
    g_bus.cur_core        = S2_CORE_HOST;

    for (uint32_t i = 0u; i < S2_NUM_APERTURES; i++) {
        uint32_t size = k_aperture_desc[i].size;
        uint8_t *raw  = (uint8_t *)calloc(1u, (size_t)size + 63u);
        if (!raw) {
            s2_bus_shutdown();
            return -1;
        }
        g_bus.ap[i].base = k_aperture_desc[i].base;
        g_bus.ap[i].size = size;
        g_bus.ap[i].raw  = raw;
        g_bus.ap[i].mem  = align64_ptr(raw);
    }

    g_bus.initialized = true;
    s2_mmio_init(board, rx_only);
    return 0;
}

void s2_bus_reset(void)
{
    if (!g_bus.initialized) return;
    for (uint32_t i = 0u; i < S2_NUM_APERTURES; i++) {
        if (g_bus.ap[i].mem) {
            memset(g_bus.ap[i].mem, 0, g_bus.ap[i].size);
        }
    }
    memset(g_bus.handles, 0, sizeof(g_bus.handles));
    memset(g_bus.shadow, 0, sizeof(g_bus.shadow));
    g_bus.shadow_next   = 0u;
    g_bus.flushing      = false;
    g_bus.unmapped_sink = 0u;
    g_bus.cur_core      = S2_CORE_HOST;
    memset(&g_bus.last_fault, 0, sizeof(g_bus.last_fault));
}

void s2_bus_shutdown(void)
{
    for (uint32_t i = 0u; i < S2_NUM_APERTURES; i++) {
        free(g_bus.ap[i].raw);
        g_bus.ap[i].raw = NULL;
        g_bus.ap[i].mem = NULL;
    }
    memset(&g_bus, 0, sizeof(g_bus));
}

void s2_bus_set_current_core(s2_core_id core)
{
    g_bus.cur_core = core;
}

s2_core_id s2_bus_current_core(void)
{
    return g_bus.cur_core;
}

bool s2_sim_is_dma_addr(uint32_t addr)
{
    return (addr >= 0x61000000u && addr <= 0x733fffffu);
}

void *s2_sim_phys_ptr(uint32_t addr)
{
    if (!g_bus.initialized) {
        record_fault(addr, 0u, false, "bus_not_initialized");
        return NULL;
    }
    bool bad_local = false;
    uint32_t phys = resolve_local_alias(addr, &bad_local);
    if (bad_local) {
        if (g_bus.strict_unmapped) record_fault(addr, 0u, false, "local_alias_invalid_core");
        return NULL;
    }
    uint8_t *p = lookup_phys_aperture(phys, NULL);
    if (p) return p;
    p = lookup_handle_arena(phys, NULL);
    if (p) return p;
    if (g_bus.strict_unmapped) record_fault(addr, 0u, false, "unmapped_phys_ptr");
    return NULL;
}

uint32_t s2_sim_host_to_phys(const volatile void *ptr)
{
    if (!ptr || !g_bus.initialized) return 0u;
    uintptr_t p = (uintptr_t)ptr;

    for (uint32_t i = 0u; i < S2_NUM_APERTURES; i++) {
        if (!g_bus.ap[i].mem) continue;
        uintptr_t base = (uintptr_t)g_bus.ap[i].mem;
        size_t    size = g_bus.ap[i].size;
        if (p >= base && p < base + size) {
            return g_bus.ap[i].base + (uint32_t)(p - base);
        }
    }

    for (uint32_t i = 0u; i < S2_HANDLE_SLOT_COUNT; i++) {
        if (!g_bus.handles[i].used || g_bus.handles[i].slot_count == 0u) continue;
        uintptr_t base = g_bus.handles[i].host_base;
        size_t    size = g_bus.handles[i].size;
        if (p >= base && p < base + size) {
            return S2_HANDLE_ARENA_BASE + i * S2_HANDLE_SLOT_SIZE + (uint32_t)(p - base);
        }
    }

    /* Unregistered host stack/BSS pointer: return 0u for ASLR safety */
    return 0u;
}

uint32_t s2_bus_handle_register(const volatile void *host_ptr, size_t size)
{
    if (!g_bus.initialized || !host_ptr || size == 0u) return 0u;
    uintptr_t base = (uintptr_t)host_ptr;

    /* Check if already registered */
    for (uint32_t i = 0u; i < S2_HANDLE_SLOT_COUNT; i++) {
        if (g_bus.handles[i].used && g_bus.handles[i].slot_count > 0u &&
            g_bus.handles[i].host_base == base) {
            if (size <= g_bus.handles[i].size) {
                return S2_HANDLE_ARENA_BASE + i * S2_HANDLE_SLOT_SIZE;
            }
            return 0u;
        }
    }

    size_t n_slots_sz = (size + (size_t)S2_HANDLE_SLOT_SIZE - 1u) / (size_t)S2_HANDLE_SLOT_SIZE;
    if (n_slots_sz == 0u || n_slots_sz > S2_HANDLE_SLOT_COUNT) return 0u;
    uint32_t n_slots = (uint32_t)n_slots_sz;

    for (uint32_t i = 0u; i + n_slots <= S2_HANDLE_SLOT_COUNT; i++) {
        bool free_run = true;
        for (uint32_t k = 0u; k < n_slots; k++) {
            if (g_bus.handles[i + k].used) {
                free_run = false;
                i += k;
                break;
            }
        }
        if (!free_run) continue;

        g_bus.handles[i].used       = true;
        g_bus.handles[i].slot_count = n_slots;
        g_bus.handles[i].host_base  = base;
        g_bus.handles[i].size       = size;
        for (uint32_t k = 1u; k < n_slots; k++) {
            g_bus.handles[i + k].used       = true;
            g_bus.handles[i + k].slot_count = 0u;
            g_bus.handles[i + k].host_base  = base;
            g_bus.handles[i + k].size       = 0u;
        }
        return S2_HANDLE_ARENA_BASE + i * S2_HANDLE_SLOT_SIZE;
    }

    return 0u;
}

uint32_t s2_sim_l1c_ring_to_global(const volatile void *host_ptr)
{
    if (!host_ptr) return 0u;
    uint32_t phys = s2_sim_host_to_phys(host_ptr);
    if (phys != 0u) return phys;
    return s2_bus_handle_register(host_ptr, S2_HANDLE_SLOT_SIZE);
}

static uint8_t *lookup_direct_phys(uint32_t phys_addr, uint32_t *avail_out)
{
    uint8_t *p = lookup_phys_aperture(phys_addr, avail_out);
    if (p) return p;
    return lookup_handle_arena(phys_addr, avail_out);
}

int s2_bus_read(uint32_t phys_addr, void *out, size_t len)
{
    if (!g_bus.initialized || !out) return -1;
    if (len == 0u) return 0;
    uint32_t avail = 0u;
    uint8_t *p = lookup_direct_phys(phys_addr, &avail);
    if (!p || len > (size_t)avail) {
        if (g_bus.strict_unmapped) record_fault(phys_addr, (uint32_t)len, false, "bus_read_oob");
        return -1;
    }
    memcpy(out, p, len);
    return 0;
}

int s2_bus_write(uint32_t phys_addr, const void *data, size_t len)
{
    if (!g_bus.initialized || !data) return -1;
    if (len == 0u) return 0;
    uint32_t avail = 0u;
    uint8_t *p = lookup_direct_phys(phys_addr, &avail);
    if (!p || len > (size_t)avail) {
        if (g_bus.strict_unmapped) record_fault(phys_addr, (uint32_t)len, true, "bus_write_oob");
        return -1;
    }
    memcpy(p, data, len);
    return 0;
}

void s2_bus_zero(uint32_t phys_addr, size_t len)
{
    if (!g_bus.initialized || len == 0u) return;
    uint32_t avail = 0u;
    uint8_t *p = lookup_direct_phys(phys_addr, &avail);
    if (!p || len > (size_t)avail) {
        if (g_bus.strict_unmapped) record_fault(phys_addr, (uint32_t)len, true, "bus_zero_oob");
        return;
    }
    memset(p, 0, len);
}

void s2_bus_flush_mmio(void)
{
    if (!g_bus.initialized || g_bus.flushing) return;
    g_bus.flushing = true;
    uint32_t start = g_bus.shadow_next;
    for (uint32_t i = 0u; i < S2_SHADOW_SLOTS; i++) {
        uint32_t idx = (start + i) & (S2_SHADOW_SLOTS - 1u);
        struct s2_mmio_shadow *s = &g_bus.shadow[idx];
        if (!s->active) continue;
        if (s->word != s->orig_word) {
            uint32_t addr = s->aligned_addr;
            uint32_t val  = s->word;
            bool skip_guard = s->hit_tx_guard;
            s->active       = false;
            s->hit_tx_guard = false;
            s2_mmio_on_write_shadow(addr, val, skip_guard);
        }
    }
    g_bus.flushing = false;
}

static volatile uint8_t *mmio_shadow_ptr(uint32_t addr)
{
    if (!g_bus.initialized) {
        record_fault(addr, 0u, false, "bus_not_initialized");
        g_bus.unmapped_sink = 0u;
        return (volatile uint8_t *)&g_bus.unmapped_sink;
    }
    s2_bus_flush_mmio();
    uint32_t aligned = addr & ~3u;
    uint32_t idx     = g_bus.shadow_next & (S2_SHADOW_SLOTS - 1u);
    g_bus.shadow_next = (idx + 1u) & (S2_SHADOW_SLOTS - 1u);

    struct s2_mmio_shadow *s = &g_bus.shadow[idx];
    if (s->active && s->word != s->orig_word) {
        s2_mmio_on_write_shadow(s->aligned_addr, s->word, s->hit_tx_guard);
    }

    bool hit_guard = false;
    uint32_t val = s2_mmio_on_read_shadow(aligned, &hit_guard);
    s->active       = true;
    s->aligned_addr = aligned;
    s->orig_word    = val;
    s->word         = val;
    s->hit_tx_guard = hit_guard;
    return ((volatile uint8_t *)&s->word) + (addr & 3u);
}

static volatile uint8_t *bus_byte_ptr(uint32_t addr, uint32_t size)
{
    if (!g_bus.initialized) {
        record_fault(addr, size, false, "bus_not_initialized");
        g_bus.unmapped_sink = 0u;
        return (volatile uint8_t *)&g_bus.unmapped_sink;
    }
    if (is_mmio_addr(addr)) {
        return mmio_shadow_ptr(addr);
    }
    bool bad_local = false;
    uint32_t phys = resolve_local_alias(addr, &bad_local);
    if (bad_local) {
        if (g_bus.strict_unmapped) record_fault(addr, size, false, "local_alias_invalid_core");
        g_bus.unmapped_sink = 0u;
        return (volatile uint8_t *)&g_bus.unmapped_sink;
    }
    uint32_t avail = 0u;
    uint8_t *p = lookup_direct_phys(phys, &avail);
    if (!p || (size > avail)) {
        if (g_bus.strict_unmapped) record_fault(addr, size, false, "unmapped_reg_access");
        g_bus.unmapped_sink = 0u;
        return (volatile uint8_t *)&g_bus.unmapped_sink;
    }
    return (volatile uint8_t *)p;
}

volatile uint32_t *s2_bus_reg32_ptr(uint32_t addr)
{
    if (is_mmio_addr(addr)) {
        return (volatile uint32_t *)(volatile void *)mmio_shadow_ptr(addr & ~3u);
    }
    if ((addr & 3u) != 0u) {
        record_fault(addr, 4u, false, "unaligned_reg32");
    }
    return (volatile uint32_t *)(volatile void *)bus_byte_ptr(addr, 4u);
}

volatile uint16_t *s2_bus_reg16_ptr(uint32_t addr)
{
    if (is_mmio_addr(addr)) {
        if ((addr & 1u) != 0u) {
            record_fault(addr, 2u, false, "unaligned_reg16");
        }
        return (volatile uint16_t *)(volatile void *)mmio_shadow_ptr(addr & ~1u);
    }
    return (volatile uint16_t *)(volatile void *)bus_byte_ptr(addr, 2u);
}

volatile uint8_t *s2_bus_reg8_ptr(uint32_t addr)
{
    if (is_mmio_addr(addr)) {
        return mmio_shadow_ptr(addr);
    }
    return bus_byte_ptr(addr, 1u);
}

const s2_bus_fault_t *s2_bus_last_fault(void)
{
    return &g_bus.last_fault;
}

void s2_bus_clear_fault(void)
{
    memset(&g_bus.last_fault, 0, sizeof(g_bus.last_fault));
}

void s2_bus_set_strict_unmapped(bool strict)
{
    g_bus.strict_unmapped = strict;
}
