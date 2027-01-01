/* SPDX-License-Identifier: MIT */
/*
 * sim_usb.c — Virtual xHCI host controller driving guest DWC3 EP0 enumeration,
 * EP1 OUT/IN TRB completion (including zero-copy SHARERAM IN reads, short reads,
 * and ZLP termination), fault injection, and the service/s2_loader.c host seam.
 */
#include "sim_usb.h"

#include "../hal/s2_bus.h"
#include "../hal/s2_calib_synth.h"
#include "../hal/s2_clock.h"
#include "../hal/s2_mmio.h"

#include <errno.h>
#include <string.h>
#include <unistd.h>

#ifdef __linux__
#include <linux/usbdevice_fs.h>
#define SIM_USB_URB_ZERO_PACKET USBDEVFS_URB_ZERO_PACKET
#else
#define SIM_USB_URB_ZERO_PACKET 0x40u
#endif

#if defined(__has_include)
#if __has_include("tg_fpvos_contract.h")
#include "tg_fpvos_contract.h"
#endif
#if __has_include("fpvos_tx_pwr.h")
#include "fpvos_tx_pwr.h"
#endif
#endif

#ifdef TG_S2DSP_DWC3_BASE
#define SIM_DWC3_BASE ((uint32_t)TG_S2DSP_DWC3_BASE)
#else
#define SIM_DWC3_BASE 0x49000000u
#endif

#ifdef TG_S2DSP_USB_VID
#define SIM_USB_VID ((uint16_t)TG_S2DSP_USB_VID)
#else
#define SIM_USB_VID 0x1209u
#endif

#ifdef TG_S2DSP_USB_PID
#define SIM_USB_PID ((uint16_t)TG_S2DSP_USB_PID)
#else
#define SIM_USB_PID 0x5332u
#endif

#ifdef TG_S2DSP_USB_EP_IN
#define SIM_USB_EP_IN ((int)TG_S2DSP_USB_EP_IN)
#else
#define SIM_USB_EP_IN 0x81
#endif

#ifdef TG_S2DSP_USB_EP_OUT
#define SIM_USB_EP_OUT ((int)TG_S2DSP_USB_EP_OUT)
#else
#define SIM_USB_EP_OUT 0x01
#endif

#ifdef TG_S2DSP_PWR_TABLE_SHM_BASE
#define SIM_PWR_SHM_BASE ((uint32_t)TG_S2DSP_PWR_TABLE_SHM_BASE)
#else
#define SIM_PWR_SHM_BASE 0x73000000u
#endif

#ifdef FPVOS_TX_REGION_MAX
#define SIM_PWR_REGION_MAX ((uint32_t)FPVOS_TX_REGION_MAX)
#else
#define SIM_PWR_REGION_MAX 14u
#endif

#ifdef FPVOS_TX_REGION_CE
#define SIM_PWR_REGION_CE ((uint32_t)FPVOS_TX_REGION_CE)
#else
#define SIM_PWR_REGION_CE 1u
#endif

/* DWC3 register offsets matching dsp/m7/s2/s2_dwc3.h */
#define SIM_DWC3_GEVNTADRLO0        (SIM_DWC3_BASE + 0xc400u)
#define SIM_DWC3_GEVNTADRHI0        (SIM_DWC3_BASE + 0xc404u)
#define SIM_DWC3_GEVNTSIZ0          (SIM_DWC3_BASE + 0xc408u)
#define SIM_DWC3_GEVNTCOUNT0        (SIM_DWC3_BASE + 0xc40cu)
#define SIM_DWC3_DCFG               (SIM_DWC3_BASE + 0xc700u)
#define SIM_DWC3_DCTL               (SIM_DWC3_BASE + 0xc704u)
#define SIM_DWC3_DEVTEN             (SIM_DWC3_BASE + 0xc708u)
#define SIM_DWC3_DSTS               (SIM_DWC3_BASE + 0xc70cu)
#define SIM_DWC3_DALEPENA           (SIM_DWC3_BASE + 0xc720u)
#define SIM_DWC3_DEPCMDPAR2(ep)     (SIM_DWC3_BASE + 0xc800u + ((uint32_t)(ep) << 4) + 0x00u)
#define SIM_DWC3_DEPCMDPAR1(ep)     (SIM_DWC3_BASE + 0xc800u + ((uint32_t)(ep) << 4) + 0x04u)
#define SIM_DWC3_DEPCMDPAR0(ep)     (SIM_DWC3_BASE + 0xc800u + ((uint32_t)(ep) << 4) + 0x08u)
#define SIM_DWC3_DEPCMD(ep)         (SIM_DWC3_BASE + 0xc800u + ((uint32_t)(ep) << 4) + 0x0cu)

#define SIM_DWC3_DEPCMD_SETEPCONFIG   1u
#define SIM_DWC3_DEPCMD_SETTRANSFRES  2u
#define SIM_DWC3_DEPCMD_GETEPSTATE    3u
#define SIM_DWC3_DEPCMD_SETSTALL      4u
#define SIM_DWC3_DEPCMD_CLEARSTALL    5u
#define SIM_DWC3_DEPCMD_STARTTRANSFER 6u
#define SIM_DWC3_DEPCMD_UPDATETRANSF  7u
#define SIM_DWC3_DEPCMD_ENDTRANSFER   8u
#define SIM_DWC3_DEPCMD_STARTCFG      9u
#define SIM_DWC3_DEPCMD_CMDACT        (1u << 10)

#define SIM_DWC3_TRB_HWO              (1u << 0)
#define SIM_DWC3_TRBCTL_NORMAL        1u
#define SIM_DWC3_TRBCTL_CONTROL_SETUP 2u
#define SIM_DWC3_TRBCTL_CONTROL_STAT2 3u
#define SIM_DWC3_TRBCTL_CONTROL_STAT3 4u
#define SIM_DWC3_TRBCTL_CONTROL_DATA  5u

#define SIM_DWC3_SPEED_HIGH           0u
#define SIM_DWC3_SPEED_SUPER          4u

#define SIM_DWC3_DEVT_DISCONN         0u
#define SIM_DWC3_DEVT_USBRST          1u
#define SIM_DWC3_DEVT_CONNECTDONE     2u
#define SIM_DWC3_DEPEVT_XFERCOMPLETE  1u
#define SIM_DWC3_DEPEVT_XFERNOTREADY  3u

#define SIM_USB_MAX_FDS   8u
#define SIM_USB_MAX_URBS  64u
#define SIM_USB_NUM_EPS   4u

#if defined(__GNUC__) || defined(__clang__)
#define SIM_USB_WEAK __attribute__((weak))
#else
#define SIM_USB_WEAK
#endif

/* Declared weak so sim/cores/sim_sched.c overrides it strongly when linked, while
 * standalone sim_usb unit tests still link and pump virtual time cleanly. */
SIM_USB_WEAK int sim_sched_run_until(bool (*pred)(void *ctx), void *ctx, uint64_t max_bb_ticks)
{
    uint64_t start = s2_clock_bb_ticks64();
    uint64_t step  = 614u; /* ~5 us quantum */
    for (;;) {
        sim_usb_pump(s2_clock_bb_ticks64());
        if (pred && pred(ctx)) return 0;
        if (s2_sim_should_stop()) return -1;
        uint64_t elapsed = s2_clock_bb_ticks64() - start;
        if (max_bb_ticks > 0u && elapsed >= max_bb_ticks) return -1;
        uint64_t rem = (max_bb_ticks > 0u) ? (max_bb_ticks - elapsed) : step;
        uint64_t dt  = (rem < step) ? rem : step;
        s2_sim_advance_bb((uint32_t)dt);
    }
}

/* s2_mmio_dwc3_add_evcnt() is declared in sim/hal/s2_mmio.h and implemented in s2_mmio.c. */

enum sim_enum_state {
    ENUM_IDLE = 0,
    ENUM_SEND_RESET,
    ENUM_WAIT_RESET_DRAIN,
    ENUM_WAIT_CONNECT_DRAIN,
    ENUM_STEP_START,
    ENUM_WAIT_SETUP_DONE,
    ENUM_WAIT_DATA_IN,
    ENUM_WAIT_DATA_IN_DRAIN,
    ENUM_WAIT_STATUS_ARM,
    ENUM_WAIT_STATUS_DRAIN,
    ENUM_CONFIGURED,
};

struct sim_setup_step {
    uint8_t  bmRequestType;
    uint8_t  bRequest;
    uint16_t wValue;
    uint16_t wIndex;
    uint16_t wLength;
};

struct sim_ep_state {
    bool     armed;
    bool     stalled;
    uint32_t mps;
    uint32_t trb_addr;
    uint32_t trb_bpl;
    uint32_t trb_total;
    uint32_t trb_off;
    uint32_t trb_ctl;
};

struct sim_xfer_item {
    bool     active;
    bool     done;
    bool     is_in;
    bool     is_zlp;
    bool     zlp_injected;
    int      fd;
    void    *buf;
    uint32_t total_len;
    uint32_t offset;
    unsigned flags;
    void    *ctx;
    int      status;
    int      actual;
};

struct sim_usb_state {
    bool                initialized;
    bool                pumping;
    bool                radio_loaded;
    sim_usb_faults_t    faults;

    bool                attached;
    bool                want_attach;
    bool                need_reenum;
    bool                enumerated;
    bool                configured;
    uint32_t            speed;
    uint32_t            last_speed;
    uint32_t            bulk_mps;

    uint32_t            evbuf_addr;
    uint32_t            evbuf_size;
    uint32_t            ev_wr_idx;
    uint32_t            pending_ev_bytes;
    uint32_t            ep_enabled_mask;

    enum sim_enum_state enum_state;
    uint32_t            enum_step;
    uint32_t            status_ep;
    uint8_t             enum_desc_buf[64];
    bool                enum_desc_err;

    struct sim_ep_state ep[SIM_USB_NUM_EPS];

    bool                fd_open[SIM_USB_MAX_FDS];

    /* Synchronous bulk transfer slots */
    struct sim_xfer_item sync_in;
    struct sim_xfer_item sync_out;

    /* Async URB pool and FIFO queues */
    struct sim_xfer_item urbs[SIM_USB_MAX_URBS];
    int                  in_q[SIM_USB_MAX_URBS];
    uint32_t             in_head;
    uint32_t             in_count;
    int                  out_q[SIM_USB_MAX_URBS];
    uint32_t             out_head;
    uint32_t             out_count;
    int                  done_q[SIM_USB_MAX_URBS];
    uint32_t             done_head;
    uint32_t             done_count;

    /* Fault state */
    uint32_t            in_drop_seq;
    uint32_t            in_zlp_seq;
    bool                stall_active;
    bool                stall_done;
    uint64_t            stall_until_bb;
};

static struct sim_usb_state g_usb;

static uint32_t rd_le32(const uint8_t *p)
{
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

static uint16_t rd_le16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void wr_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)((v >> 8) & 0xffu);
    p[2] = (uint8_t)((v >> 16) & 0xffu);
    p[3] = (uint8_t)((v >> 24) & 0xffu);
}

static void wr_le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)((v >> 8) & 0xffu);
}

static uint64_t ms_to_bb(uint64_t ms)
{
    if (ms > 600000ULL) ms = 600000ULL;
    return ms * (uint64_t)S2_CLK_BB_TICKS_SF;
}

static bool valid_fd(int fd)
{
    if (fd < SIM_USB_FD_BASE) return false;
    uint32_t idx = (uint32_t)(fd - SIM_USB_FD_BASE);
    return (idx < SIM_USB_MAX_FDS) && g_usb.fd_open[idx];
}

static bool fifo_push(int *q, uint32_t *head, uint32_t *count, int val)
{
    if (*count >= SIM_USB_MAX_URBS) return false;
    uint32_t tail = (*head + *count) % SIM_USB_MAX_URBS;
    q[tail] = val;
    (*count)++;
    (void)head;
    return true;
}

static int fifo_peek(const int *q, uint32_t head, uint32_t count)
{
    if (count == 0u) return -1;
    return q[head];
}

static int fifo_pop(int *q, uint32_t *head, uint32_t *count)
{
    if (*count == 0u) return -1;
    int v = q[*head];
    *head = (*head + 1u) % SIM_USB_MAX_URBS;
    (*count)--;
    return v;
}

static bool fifo_remove_idx(int *q, uint32_t *head, uint32_t *count, int target)
{
    for (uint32_t i = 0u; i < *count; i++) {
        uint32_t pos = (*head + i) % SIM_USB_MAX_URBS;
        if (q[pos] == target) {
            for (uint32_t j = i; j + 1u < *count; j++) {
                uint32_t dst = (*head + j) % SIM_USB_MAX_URBS;
                uint32_t src = (*head + j + 1u) % SIM_USB_MAX_URBS;
                q[dst] = q[src];
            }
            (*count)--;
            return true;
        }
    }
    return false;
}

static int alloc_urb_slot(void)
{
    for (uint32_t i = 0u; i < SIM_USB_MAX_URBS; i++) {
        if (!g_usb.urbs[i].active && !g_usb.urbs[i].done) return (int)i;
    }
    return -1;
}

static void refresh_evbuf_cfg(void)
{
    uint32_t lo = s2_mmio_on_read(SIM_DWC3_GEVNTADRLO0);
    uint32_t sz = s2_mmio_on_read(SIM_DWC3_GEVNTSIZ0) & 0xffffu;
    if (lo != 0u && sz >= 4u) {
        g_usb.evbuf_addr = lo;
        g_usb.evbuf_size = sz & ~3u;
    }
}

static int push_event(uint32_t evt)
{
    refresh_evbuf_cfg();
    if (g_usb.evbuf_addr == 0u || g_usb.evbuf_size < 4u) return -1;
    if (g_usb.pending_ev_bytes >= g_usb.evbuf_size) return -1;

    uint32_t ev_words = g_usb.evbuf_size / 4u;
    uint8_t raw[4];
    wr_le32(raw, evt);
    if (s2_bus_write(g_usb.evbuf_addr + g_usb.ev_wr_idx * 4u, raw, 4u) != 0) return -1;

    g_usb.ev_wr_idx = (g_usb.ev_wr_idx + 1u) % ev_words;
    g_usb.pending_ev_bytes += 4u;
    s2_mmio_dwc3_add_evcnt(4u);
    return 0;
}

static int push_dev_event(uint32_t dtype)
{
    uint32_t devten = s2_mmio_on_read(SIM_DWC3_DEVTEN);
    if (devten != 0u && (devten & (1u << dtype)) == 0u) return 0;
    return push_event(((dtype & 0x0fu) << 8) | 1u);
}

static int push_ep_event(uint32_t ep, uint32_t etype)
{
    return push_event(((etype & 0x0fu) << 6) | ((ep & 0x1fu) << 1));
}

static int read_trb(uint32_t trb_addr, uint32_t *bpl, uint32_t *size, uint32_t *ctrl)
{
    uint8_t raw[16];
    if (s2_bus_read(trb_addr, raw, sizeof(raw)) != 0) return -1;
    if (bpl)  *bpl  = rd_le32(raw + 0u);
    if (size) *size = rd_le32(raw + 8u);
    if (ctrl) *ctrl = rd_le32(raw + 12u);
    return 0;
}

static void complete_trb(uint32_t ep, uint32_t rem_size)
{
    struct sim_ep_state *e = &g_usb.ep[ep];
    uint32_t bpl = 0u, sz = 0u, ctrl = 0u;
    if (e->trb_addr != 0u && read_trb(e->trb_addr, &bpl, &sz, &ctrl) == 0) {
        uint8_t sraw[4], craw[4];
        wr_le32(sraw, rem_size & 0x00ffffffu);
        wr_le32(craw, ctrl & ~SIM_DWC3_TRB_HWO);
        (void)s2_bus_write(e->trb_addr + 8u, sraw, 4u);
        (void)s2_bus_write(e->trb_addr + 12u, craw, 4u);
    }
    e->armed     = false;
    e->trb_addr  = 0u;
    e->trb_bpl   = 0u;
    e->trb_total = 0u;
    e->trb_off   = 0u;
    e->trb_ctl   = 0u;
    (void)push_ep_event(ep, SIM_DWC3_DEPEVT_XFERCOMPLETE);
}

static void complete_async_urb(int idx, int status)
{
    struct sim_xfer_item *it = &g_usb.urbs[idx];
    if (!it->active) return;
    it->active = false;
    it->done   = true;
    it->status = status;
    it->actual = (int)it->offset;
    (void)fifo_push(g_usb.done_q, &g_usb.done_head, &g_usb.done_count, idx);
}

static void fail_all_xfers(int err)
{
    if (g_usb.sync_in.active && !g_usb.sync_in.done) {
        g_usb.sync_in.status = err;
        g_usb.sync_in.actual = (int)g_usb.sync_in.offset;
        g_usb.sync_in.done   = true;
    }
    if (g_usb.sync_out.active && !g_usb.sync_out.done) {
        g_usb.sync_out.status = err;
        g_usb.sync_out.actual = (int)g_usb.sync_out.offset;
        g_usb.sync_out.done   = true;
    }
    while (g_usb.in_count > 0u) {
        int idx = fifo_pop(g_usb.in_q, &g_usb.in_head, &g_usb.in_count);
        if (idx >= 0) complete_async_urb(idx, err);
    }
    while (g_usb.out_count > 0u) {
        int idx = fifo_pop(g_usb.out_q, &g_usb.out_head, &g_usb.out_count);
        if (idx >= 0) complete_async_urb(idx, err);
    }
}

static void reset_controller_state(bool full_reset)
{
    g_usb.attached    = false;
    g_usb.want_attach = false;
    g_usb.enumerated  = false;
    g_usb.configured  = false;
    g_usb.enum_state  = ENUM_IDLE;
    g_usb.enum_step   = 0u;
    g_usb.status_ep   = 0u;
    g_usb.enum_desc_err = false;
    g_usb.stall_active  = false;
    g_usb.stall_done    = false;
    if (full_reset) {
        g_usb.evbuf_addr       = 0u;
        g_usb.evbuf_size       = 0u;
        g_usb.ev_wr_idx        = 0u;
        g_usb.pending_ev_bytes = 0u;
        g_usb.ep_enabled_mask  = 0u;
        memset(g_usb.ep, 0, sizeof(g_usb.ep));
    } else {
        g_usb.ep[2].armed = false;
        g_usb.ep[3].armed = false;
    }
    fail_all_xfers(-ENODEV);
}

static void do_disconnect(void)
{
    if (g_usb.attached) {
        (void)push_dev_event(SIM_DWC3_DEVT_DISCONN);
    }
    g_usb.attached      = false;
    g_usb.enumerated    = false;
    g_usb.configured    = false;
    g_usb.enum_state    = ENUM_IDLE;
    g_usb.enum_step     = 0u;
    g_usb.stall_active  = false;
    g_usb.stall_done    = false;
    g_usb.ep[2].armed   = false;
    g_usb.ep[3].armed   = false;
    fail_all_xfers(-ENODEV);
}

static uint32_t build_enum_steps(bool is_ss, struct sim_setup_step steps[5])
{
    uint32_t n = 0u;
    steps[n++] = (struct sim_setup_step){ 0x80u, 0x06u, 0x0100u, 0x0000u, 18u };
    if (is_ss) {
        steps[n++] = (struct sim_setup_step){ 0x80u, 0x06u, 0x0f00u, 0x0000u, 22u };
    }
    steps[n++] = (struct sim_setup_step){ 0x80u, 0x06u, 0x0200u, 0x0000u, is_ss ? 44u : 32u };
    steps[n++] = (struct sim_setup_step){ 0x00u, 0x05u, 0x0001u, 0x0000u, 0u };
    steps[n++] = (struct sim_setup_step){ 0x00u, 0x09u, 0x0001u, 0x0000u, 0u };
    return n;
}

static bool validate_enum_desc(const struct sim_setup_step *st, const uint8_t *buf, uint32_t len, bool is_ss)
{
    uint8_t dtype = (uint8_t)(st->wValue >> 8);
    if (dtype == 0x01u) {
        if (len < 18u || buf[0] != 18u || buf[1] != 0x01u) return false;
        if (rd_le16(buf + 8u) != SIM_USB_VID || rd_le16(buf + 10u) != SIM_USB_PID) return false;
        if (buf[7] != (is_ss ? 9u : 64u)) return false;
        return true;
    }
    if (dtype == 0x0fu) {
        return (len >= 5u && buf[0] == 5u && buf[1] == 0x0fu);
    }
    if (dtype == 0x02u) {
        uint16_t want = is_ss ? 44u : 32u;
        return (len >= 9u && buf[0] == 9u && buf[1] == 0x02u && rd_le16(buf + 2u) == want);
    }
    return true;
}

static void pump_enum(void)
{
    bool is_ss = (g_usb.speed == SIM_DWC3_SPEED_SUPER);
    struct sim_setup_step steps[5];
    uint32_t n_steps = build_enum_steps(is_ss, steps);

    for (uint32_t iter = 0u; iter < 8u; iter++) {
        switch (g_usb.enum_state) {
        case ENUM_IDLE:
        case ENUM_CONFIGURED:
            return;

        case ENUM_SEND_RESET:
            refresh_evbuf_cfg();
            if (g_usb.evbuf_addr == 0u || !g_usb.ep[0].armed ||
                g_usb.ep[0].trb_ctl != SIM_DWC3_TRBCTL_CONTROL_SETUP) {
                return;
            }
            if (push_dev_event(SIM_DWC3_DEVT_USBRST) == 0) {
                g_usb.enum_state = ENUM_WAIT_RESET_DRAIN;
            }
            return;

        case ENUM_WAIT_RESET_DRAIN:
            if (g_usb.pending_ev_bytes != 0u) return;
            if (push_dev_event(SIM_DWC3_DEVT_CONNECTDONE) == 0) {
                g_usb.enum_state = ENUM_WAIT_CONNECT_DRAIN;
            }
            return;

        case ENUM_WAIT_CONNECT_DRAIN:
            if (g_usb.pending_ev_bytes != 0u) return;
            g_usb.enum_step  = 0u;
            g_usb.enum_state = ENUM_STEP_START;
            break;

        case ENUM_STEP_START: {
            if (g_usb.pending_ev_bytes != 0u) return;
            if (!g_usb.ep[0].armed || g_usb.ep[0].trb_ctl != SIM_DWC3_TRBCTL_CONTROL_SETUP) return;
            const struct sim_setup_step *st = &steps[g_usb.enum_step];
            uint8_t pkt[8];
            pkt[0] = st->bmRequestType;
            pkt[1] = st->bRequest;
            wr_le16(pkt + 2u, st->wValue);
            wr_le16(pkt + 4u, st->wIndex);
            wr_le16(pkt + 6u, st->wLength);
            if (s2_bus_write(g_usb.ep[0].trb_bpl, pkt, sizeof(pkt)) != 0) return;
            complete_trb(0u, 0u);
            g_usb.enum_state = ENUM_WAIT_SETUP_DONE;
            return;
        }

        case ENUM_WAIT_SETUP_DONE: {
            if (g_usb.pending_ev_bytes != 0u) return;
            const struct sim_setup_step *st = &steps[g_usb.enum_step];
            if (st->wLength > 0u) {
                g_usb.enum_state = ENUM_WAIT_DATA_IN;
                break;
            }
            g_usb.status_ep = 1u;
            if (push_ep_event(1u, SIM_DWC3_DEPEVT_XFERNOTREADY) == 0) {
                g_usb.enum_state = ENUM_WAIT_STATUS_ARM;
            }
            return;
        }

        case ENUM_WAIT_DATA_IN: {
            if (g_usb.pending_ev_bytes != 0u) return;
            if (!g_usb.ep[1].armed || g_usb.ep[1].trb_ctl != SIM_DWC3_TRBCTL_CONTROL_DATA) return;
            const struct sim_setup_step *st = &steps[g_usb.enum_step];
            uint32_t len = g_usb.ep[1].trb_total;
            if (len > sizeof(g_usb.enum_desc_buf)) len = sizeof(g_usb.enum_desc_buf);
            if (len > 0u && s2_bus_read(g_usb.ep[1].trb_bpl, g_usb.enum_desc_buf, len) != 0) return;
            if (!validate_enum_desc(st, g_usb.enum_desc_buf, len, is_ss)) {
                g_usb.enum_desc_err = true;
                g_usb.enum_state    = ENUM_IDLE;
                return;
            }
            complete_trb(1u, 0u);
            g_usb.enum_state = ENUM_WAIT_DATA_IN_DRAIN;
            return;
        }

        case ENUM_WAIT_DATA_IN_DRAIN:
            if (g_usb.pending_ev_bytes != 0u) return;
            g_usb.status_ep = 0u;
            if (push_ep_event(0u, SIM_DWC3_DEPEVT_XFERNOTREADY) == 0) {
                g_usb.enum_state = ENUM_WAIT_STATUS_ARM;
            }
            return;

        case ENUM_WAIT_STATUS_ARM: {
            if (g_usb.pending_ev_bytes != 0u) return;
            uint32_t sep = g_usb.status_ep;
            if (!g_usb.ep[sep].armed) return;
            uint32_t ctl = g_usb.ep[sep].trb_ctl;
            if (ctl != SIM_DWC3_TRBCTL_CONTROL_STAT2 && ctl != SIM_DWC3_TRBCTL_CONTROL_STAT3) return;
            complete_trb(sep, 0u);
            g_usb.enum_state = ENUM_WAIT_STATUS_DRAIN;
            return;
        }

        case ENUM_WAIT_STATUS_DRAIN:
            if (g_usb.pending_ev_bytes != 0u) return;
            g_usb.enum_step++;
            if (g_usb.enum_step < n_steps) {
                g_usb.enum_state = ENUM_STEP_START;
                break;
            }
            g_usb.bulk_mps = g_usb.ep[2].mps ? g_usb.ep[2].mps
                                             : (is_ss ? 1024u : 512u);
            g_usb.last_speed = g_usb.speed;
            g_usb.configured = true;
            g_usb.enumerated = true;
            g_usb.enum_state = ENUM_CONFIGURED;
            return;
        }
    }
}

static void pump_ep1_out(void)
{
    if (!g_usb.enumerated || !g_usb.ep[2].armed || g_usb.ep[2].stalled) return;
    if ((g_usb.ep_enabled_mask & (1u << 2)) == 0u) return;

    struct sim_xfer_item *it = NULL;
    int async_idx = -1;
    if (g_usb.sync_out.active && !g_usb.sync_out.done) {
        it = &g_usb.sync_out;
    } else if (g_usb.out_count > 0u) {
        async_idx = fifo_peek(g_usb.out_q, g_usb.out_head, g_usb.out_count);
        if (async_idx >= 0) it = &g_usb.urbs[async_idx];
    }
    if (!it) return;

    uint32_t trb_cap = g_usb.ep[2].trb_total;
    uint32_t bpl     = g_usb.ep[2].trb_bpl;
    uint32_t mps     = g_usb.bulk_mps ? g_usb.bulk_mps : 1024u;

    /* Inject truncated OUT fault (delivers partial payload so AP waits, then returns -EIO). */
    if (!it->is_zlp && it->offset == 0u &&
        g_usb.faults.truncate_out_after_b > 0u &&
        it->total_len > g_usb.faults.truncate_out_after_b) {
        uint32_t take = g_usb.faults.truncate_out_after_b;
        if (take > trb_cap) take = trb_cap;
        if (take > 0u && it->buf != NULL) {
            (void)s2_bus_write(bpl, it->buf, take);
        }
        it->offset = take;
        complete_trb(2u, trb_cap - take);
        if (async_idx >= 0) {
            (void)fifo_pop(g_usb.out_q, &g_usb.out_head, &g_usb.out_count);
            complete_async_urb(async_idx, -EIO);
        } else {
            it->status = -EIO;
            it->actual = (int)take;
            it->done   = true;
        }
        return;
    }

    if (it->is_zlp || it->total_len == 0u) {
        complete_trb(2u, trb_cap);
        if (async_idx >= 0) {
            (void)fifo_pop(g_usb.out_q, &g_usb.out_head, &g_usb.out_count);
            complete_async_urb(async_idx, 0);
        } else {
            it->status = 0;
            it->actual = (int)it->offset;
            it->done   = true;
        }
        return;
    }

    uint32_t rem  = it->total_len - it->offset;
    uint32_t take = (rem < trb_cap) ? rem : trb_cap;
    if (take > 0u && it->buf != NULL) {
        (void)s2_bus_write(bpl, (const uint8_t *)it->buf + it->offset, take);
    }
    it->offset += take;
    complete_trb(2u, trb_cap - take);

    if (it->offset >= it->total_len) {
        bool need_zlp = ((it->flags & SIM_USB_URB_ZERO_PACKET) != 0u) &&
                        (it->total_len > 0u) &&
                        ((it->total_len % mps) == 0u) &&
                        (take == trb_cap);
        if (need_zlp) {
            it->is_zlp = true;
            return;
        }
        if (async_idx >= 0) {
            (void)fifo_pop(g_usb.out_q, &g_usb.out_head, &g_usb.out_count);
            complete_async_urb(async_idx, 0);
        } else {
            it->status = 0;
            it->actual = (int)it->offset;
            it->done   = true;
        }
    }
}

static void pump_ep1_in(uint64_t now_bb64)
{
    if (!g_usb.enumerated || !g_usb.ep[3].armed || g_usb.ep[3].stalled) return;
    if ((g_usb.ep_enabled_mask & (1u << 3)) == 0u) return;

    struct sim_xfer_item *it = NULL;
    int async_idx = -1;
    if (g_usb.sync_in.active && !g_usb.sync_in.done) {
        it = &g_usb.sync_in;
    } else if (g_usb.in_count > 0u) {
        async_idx = fifo_peek(g_usb.in_q, g_usb.in_head, g_usb.in_count);
        if (async_idx >= 0) it = &g_usb.urbs[async_idx];
    }
    if (!it) return;

    /* Hold EP1 IN draining for stall_ep1_in_ms virtual milliseconds once triggered. */
    if (g_usb.faults.stall_ep1_in_ms > 0u && !g_usb.stall_done) {
        if (!g_usb.stall_active) {
            g_usb.stall_active   = true;
            g_usb.stall_until_bb = now_bb64 + ms_to_bb((uint64_t)g_usb.faults.stall_ep1_in_ms);
        }
        if (now_bb64 < g_usb.stall_until_bb) return;
        g_usb.stall_active = false;
        g_usb.stall_done   = true;
    }

    uint32_t trb_total = g_usb.ep[3].trb_total;
    uint32_t trb_off   = g_usb.ep[3].trb_off;
    uint32_t trb_rem   = (trb_total > trb_off) ? (trb_total - trb_off) : 0u;
    uint32_t bpl       = g_usb.ep[3].trb_bpl;
    uint32_t mps       = g_usb.bulk_mps ? g_usb.bulk_mps : 1024u;

    /* Device-sent ZLP TRB completes the active host IN request immediately. */
    if (trb_total == 0u) {
        complete_trb(3u, 0u);
        if (async_idx >= 0) {
            (void)fifo_pop(g_usb.in_q, &g_usb.in_head, &g_usb.in_count);
            complete_async_urb(async_idx, 0);
        } else {
            it->status = 0;
            it->actual = (int)it->offset;
            it->done   = true;
        }
        return;
    }

    /* Fault: prepend a spurious 0-byte ZLP without consuming the device's IN TRB. */
    if (it->offset == 0u && !it->zlp_injected && g_usb.faults.inject_zlp_every_n > 0u) {
        it->zlp_injected = true;
        g_usb.in_zlp_seq++;
        if ((g_usb.in_zlp_seq % g_usb.faults.inject_zlp_every_n) == 0u) {
            if (async_idx >= 0) {
                (void)fifo_pop(g_usb.in_q, &g_usb.in_head, &g_usb.in_count);
                complete_async_urb(async_idx, 0);
            } else {
                it->status = 0;
                it->actual = 0;
                it->done   = true;
            }
            return;
        }
    }

    /* Fault: drop every N-th EP1 IN transfer (completes device TRB, returns -EIO to host). */
    if (g_usb.faults.drop_every_n_in > 0u) {
        g_usb.in_drop_seq++;
        if ((g_usb.in_drop_seq % g_usb.faults.drop_every_n_in) == 0u) {
            complete_trb(3u, 0u);
            if (async_idx >= 0) {
                (void)fifo_pop(g_usb.in_q, &g_usb.in_head, &g_usb.in_count);
                complete_async_urb(async_idx, -EIO);
            } else {
                it->status = -EIO;
                it->actual = 0;
                it->done   = true;
            }
            return;
        }
    }

    /* Zero-copy read straight from guest AXI SRAM or SHARERAM (bpl + trb_off). */
    uint32_t host_rem = it->total_len - it->offset;
    uint32_t take     = (trb_rem < host_rem) ? trb_rem : host_rem;
    if (take > 0u && it->buf != NULL) {
        (void)s2_bus_read(bpl + trb_off, (uint8_t *)it->buf + it->offset, take);
    }
    it->offset += take;
    g_usb.ep[3].trb_off += take;

    bool trb_done  = (g_usb.ep[3].trb_off >= trb_total);
    bool short_pkt = trb_done && ((trb_total % mps) != 0u);
    if (trb_done) {
        complete_trb(3u, 0u);
    }

    if (it->offset >= it->total_len || short_pkt) {
        if (async_idx >= 0) {
            (void)fifo_pop(g_usb.in_q, &g_usb.in_head, &g_usb.in_count);
            complete_async_urb(async_idx, 0);
        } else {
            it->status = 0;
            it->actual = (int)it->offset;
            it->done   = true;
        }
    }
}

void sim_usb_on_dwc3_write(uint32_t reg_addr, uint32_t val, void *ctx)
{
    (void)ctx;
    if (!g_usb.initialized) return;

    if (reg_addr == SIM_DWC3_GEVNTCOUNT0) {
        uint32_t dec = val & 0xfffcu;
        g_usb.pending_ev_bytes = (g_usb.pending_ev_bytes > dec)
                               ? (g_usb.pending_ev_bytes - dec) : 0u;
        return;
    }

    if (reg_addr == SIM_DWC3_DCTL) {
        if (val & (1u << 30)) {
            reset_controller_state(true);
            return;
        }
        if ((val & (1u << 31)) == 0u) {
            do_disconnect();
        } else if (!g_usb.attached && !g_usb.faults.force_disconnect) {
            g_usb.want_attach = true;
        }
        return;
    }

    if (reg_addr == SIM_DWC3_DALEPENA) {
        g_usb.ep_enabled_mask = val;
        return;
    }

    if (reg_addr >= SIM_DWC3_BASE + 0xc800u && reg_addr < SIM_DWC3_BASE + 0xca00u) {
        uint32_t off = reg_addr - (SIM_DWC3_BASE + 0xc800u);
        uint32_t ep  = off >> 4;
        uint32_t reg = (off & 0x0fu) >> 2;
        if (reg != 3u || (val & SIM_DWC3_DEPCMD_CMDACT) == 0u || ep >= SIM_USB_NUM_EPS) return;

        uint32_t p0  = s2_mmio_on_read(SIM_DWC3_DEPCMDPAR0(ep));
        uint32_t p1  = s2_mmio_on_read(SIM_DWC3_DEPCMDPAR1(ep));
        uint32_t cmd = val & 0x0fu;

        switch (cmd) {
        case SIM_DWC3_DEPCMD_SETEPCONFIG:
            g_usb.ep[ep].mps = (p0 >> 3) & 0x7ffu;
            break;

        case SIM_DWC3_DEPCMD_STARTTRANSFER: {
            uint32_t bpl = 0u, sz = 0u, ctrl = 0u;
            if (read_trb(p1, &bpl, &sz, &ctrl) == 0 && (ctrl & SIM_DWC3_TRB_HWO) != 0u) {
                g_usb.ep[ep].armed     = true;
                g_usb.ep[ep].trb_addr  = p1;
                g_usb.ep[ep].trb_bpl   = bpl;
                g_usb.ep[ep].trb_total = sz & 0x00ffffffu;
                g_usb.ep[ep].trb_off   = 0u;
                g_usb.ep[ep].trb_ctl   = (ctrl >> 4) & 0x3fu;
            }
            break;
        }

        case SIM_DWC3_DEPCMD_ENDTRANSFER:
            g_usb.ep[ep].armed     = false;
            g_usb.ep[ep].trb_addr  = 0u;
            g_usb.ep[ep].trb_bpl   = 0u;
            g_usb.ep[ep].trb_total = 0u;
            g_usb.ep[ep].trb_off   = 0u;
            g_usb.ep[ep].trb_ctl   = 0u;
            break;

        case SIM_DWC3_DEPCMD_SETSTALL:
            g_usb.ep[ep].stalled = true;
            break;

        case SIM_DWC3_DEPCMD_CLEARSTALL:
            g_usb.ep[ep].stalled = false;
            break;

        default:
            break;
        }
    }
}

void sim_usb_pump(uint64_t now_bb64)
{
    if (!g_usb.initialized || g_usb.pumping) return;
    g_usb.pumping = true;

    if (g_usb.faults.force_disconnect) {
        if (g_usb.attached) do_disconnect();
        g_usb.pumping = false;
        return;
    }

    if (g_usb.need_reenum) {
        g_usb.need_reenum = false;
        do_disconnect();
        g_usb.want_attach = true;
    }

    if (!g_usb.attached) {
        uint32_t dctl = s2_mmio_on_read(SIM_DWC3_DCTL);
        if (g_usb.want_attach || (dctl & (1u << 31)) != 0u) {
            refresh_evbuf_cfg();
            if (g_usb.evbuf_addr != 0u) {
                uint32_t spd = g_usb.faults.force_hs_speed ? SIM_DWC3_SPEED_HIGH
                                                           : SIM_DWC3_SPEED_SUPER;
                g_usb.speed       = spd;
                g_usb.attached    = true;
                g_usb.want_attach = false;
                g_usb.enum_state  = ENUM_SEND_RESET;
                s2_mmio_set_usb_speed(spd);
            }
        }
    }

    if (g_usb.attached && !g_usb.enumerated) {
        pump_enum();
    }

    if (g_usb.enumerated) {
        pump_ep1_out();
        pump_ep1_in(now_bb64);
    }

    g_usb.pumping = false;
}

int sim_usb_init(void)
{
    memset(&g_usb, 0, sizeof(g_usb));
    g_usb.initialized = true;
    g_usb.speed       = SIM_DWC3_SPEED_SUPER;
    g_usb.last_speed  = SIM_DWC3_SPEED_SUPER;
    g_usb.bulk_mps    = 1024u;
    s2_mmio_set_dwc3_cb(sim_usb_on_dwc3_write, NULL);
    return 0;
}

void sim_usb_shutdown(void)
{
    if (!g_usb.initialized) return;
    s2_mmio_set_dwc3_cb(NULL, NULL);
    fail_all_xfers(-ENODEV);
    memset(&g_usb, 0, sizeof(g_usb));
}

void sim_usb_set_faults(const sim_usb_faults_t *f)
{
    sim_usb_faults_t next = f ? *f : sim_usb_faults_none();
    sim_usb_faults_t prev = g_usb.faults;
    g_usb.faults = next;

    if (next.stall_ep1_in_ms != prev.stall_ep1_in_ms) {
        g_usb.stall_active = false;
        g_usb.stall_done   = false;
    }
    if (!g_usb.initialized) return;

    if (next.force_disconnect && !prev.force_disconnect) {
        do_disconnect();
    } else if (!next.force_disconnect && prev.force_disconnect) {
        uint32_t dctl = s2_mmio_on_read(SIM_DWC3_DCTL);
        if ((dctl & (1u << 31)) != 0u) g_usb.want_attach = true;
    }

    if (next.force_hs_speed != prev.force_hs_speed) {
        if (g_usb.attached || g_usb.enumerated) {
            g_usb.need_reenum = true;
        } else {
            g_usb.speed = next.force_hs_speed ? SIM_DWC3_SPEED_HIGH : SIM_DWC3_SPEED_SUPER;
            s2_mmio_set_usb_speed(g_usb.speed);
        }
    }
}

bool sim_usb_is_enumerated(void)
{
    return g_usb.initialized && g_usb.enumerated && !g_usb.faults.force_disconnect;
}

uint32_t sim_usb_last_speed(void)
{
    return g_usb.last_speed;
}

int sim_usb_open_bridge(int *out_ep_in, int *out_ep_out)
{
    if (!g_usb.initialized || g_usb.faults.force_disconnect) {
        errno = ENODEV;
        return -1;
    }
    sim_usb_pump(s2_clock_bb_ticks64());
    if (!g_usb.enumerated) {
        errno = ENODEV;
        return -1;
    }
    for (uint32_t i = 0u; i < SIM_USB_MAX_FDS; i++) {
        if (!g_usb.fd_open[i]) {
            g_usb.fd_open[i] = true;
            if (out_ep_in)  *out_ep_in  = SIM_USB_EP_IN;
            if (out_ep_out) *out_ep_out = SIM_USB_EP_OUT;
            return SIM_USB_FD_BASE + (int)i;
        }
    }
    errno = EMFILE;
    return -1;
}

int sim_usb_close(int fd)
{
    if (fd < SIM_USB_FD_BASE) {
        return close(fd);
    }
    if (!valid_fd(fd)) {
        errno = EBADF;
        return -1;
    }
    for (uint32_t i = 0u; i < SIM_USB_MAX_URBS; i++) {
        if (g_usb.urbs[i].fd == fd) {
            if (g_usb.urbs[i].active) {
                if (g_usb.urbs[i].is_in) {
                    (void)fifo_remove_idx(g_usb.in_q, &g_usb.in_head, &g_usb.in_count, (int)i);
                } else {
                    (void)fifo_remove_idx(g_usb.out_q, &g_usb.out_head, &g_usb.out_count, (int)i);
                }
            } else if (g_usb.urbs[i].done) {
                (void)fifo_remove_idx(g_usb.done_q, &g_usb.done_head, &g_usb.done_count, (int)i);
            }
            memset(&g_usb.urbs[i], 0, sizeof(g_usb.urbs[i]));
        }
    }
    g_usb.fd_open[fd - SIM_USB_FD_BASE] = false;
    return 0;
}

static bool sync_done_pred(void *ctx)
{
    const struct sim_xfer_item *it = (const struct sim_xfer_item *)ctx;
    return it->done || !g_usb.initialized || g_usb.faults.force_disconnect;
}

int sim_usb_bulk(int fd, int ep, const void *data, unsigned len, unsigned timeout_ms)
{
    if (!valid_fd(fd)) {
        errno = EBADF;
        return -1;
    }
    if (ep != SIM_USB_EP_IN && ep != SIM_USB_EP_OUT) {
        errno = EINVAL;
        return -1;
    }
    if (len > 0u && !data) {
        errno = EINVAL;
        return -1;
    }
    if (!g_usb.initialized || g_usb.faults.force_disconnect || !g_usb.enumerated) {
        errno = ENODEV;
        return -1;
    }

    bool is_in = (ep == SIM_USB_EP_IN);
    struct sim_xfer_item *it = is_in ? &g_usb.sync_in : &g_usb.sync_out;
    if (it->active && !it->done) {
        errno = EBUSY;
        return -1;
    }

    memset(it, 0, sizeof(*it));
    it->active    = true;
    it->is_in     = is_in;
    it->fd        = fd;
    it->buf       = (void *)data;
    it->total_len = len;

    if (timeout_ms == 0u) {
        sim_usb_pump(s2_clock_bb_ticks64());
    } else {
        (void)sim_sched_run_until(sync_done_pred, it, ms_to_bb((uint64_t)timeout_ms));
    }

    if (!it->done) {
        it->active = false;
        errno = (!g_usb.initialized || g_usb.faults.force_disconnect) ? ENODEV : ETIMEDOUT;
        return -1;
    }

    int status = it->status;
    int actual = it->actual;
    it->active = false;
    it->done   = false;
    if (status != 0) {
        errno = (status < 0) ? -status : EIO;
        return -1;
    }
    return actual;
}

int sim_usb_urb_submit(int fd, int ep, void *buf, int len, unsigned flags, void *ctx)
{
    if (!valid_fd(fd)) {
        errno = EBADF;
        return -1;
    }
    if ((ep != SIM_USB_EP_IN && ep != SIM_USB_EP_OUT) || len < 0 || (len > 0 && !buf)) {
        errno = EINVAL;
        return -1;
    }
    if (!g_usb.initialized || g_usb.faults.force_disconnect || !g_usb.enumerated) {
        errno = ENODEV;
        return -1;
    }
    int idx = alloc_urb_slot();
    if (idx < 0) {
        errno = ENOSPC;
        return -1;
    }

    bool is_in = (ep == SIM_USB_EP_IN);
    struct sim_xfer_item *it = &g_usb.urbs[idx];
    memset(it, 0, sizeof(*it));
    it->active    = true;
    it->is_in     = is_in;
    it->fd        = fd;
    it->buf       = buf;
    it->total_len = (uint32_t)len;
    it->flags     = flags;
    it->ctx       = ctx;

    bool ok = is_in
            ? fifo_push(g_usb.in_q, &g_usb.in_head, &g_usb.in_count, idx)
            : fifo_push(g_usb.out_q, &g_usb.out_head, &g_usb.out_count, idx);
    if (!ok) {
        memset(it, 0, sizeof(*it));
        errno = ENOSPC;
        return -1;
    }
    return 0;
}

static bool has_done_urb_for_fd(int fd)
{
    for (uint32_t i = 0u; i < g_usb.done_count; i++) {
        uint32_t pos = (g_usb.done_head + i) % SIM_USB_MAX_URBS;
        int idx = g_usb.done_q[pos];
        if (idx >= 0 && g_usb.urbs[idx].fd == fd) return true;
    }
    return false;
}

static bool has_inflight_urb_for_fd(int fd)
{
    for (uint32_t i = 0u; i < SIM_USB_MAX_URBS; i++) {
        if (g_usb.urbs[i].active && g_usb.urbs[i].fd == fd) return true;
    }
    return false;
}

static int pop_done_urb_for_fd(int fd)
{
    for (uint32_t i = 0u; i < g_usb.done_count; i++) {
        uint32_t pos = (g_usb.done_head + i) % SIM_USB_MAX_URBS;
        int idx = g_usb.done_q[pos];
        if (idx >= 0 && g_usb.urbs[idx].fd == fd) {
            (void)fifo_remove_idx(g_usb.done_q, &g_usb.done_head, &g_usb.done_count, idx);
            return idx;
        }
    }
    return -1;
}

static bool urb_reap_pred(void *ctx)
{
    int fd = *(const int *)ctx;
    return has_done_urb_for_fd(fd) || !has_inflight_urb_for_fd(fd) ||
           !g_usb.initialized || g_usb.faults.force_disconnect;
}

int sim_usb_urb_reap(int fd, void **out_ctx, int *out_actual, int *out_status, bool blocking)
{
    if (!valid_fd(fd)) {
        errno = EBADF;
        return -1;
    }
    sim_usb_pump(s2_clock_bb_ticks64());
    if (!has_done_urb_for_fd(fd)) {
        if (!blocking) {
            errno = EAGAIN;
            return -1;
        }
        if (!has_inflight_urb_for_fd(fd)) {
            errno = ENODEV;
            return -1;
        }
        (void)sim_sched_run_until(urb_reap_pred, &fd, ms_to_bb(5000ULL));
    }

    int idx = pop_done_urb_for_fd(fd);
    if (idx < 0) {
        errno = (!g_usb.initialized || g_usb.faults.force_disconnect || !has_inflight_urb_for_fd(fd))
              ? ENODEV : EAGAIN;
        return -1;
    }
    struct sim_xfer_item *it = &g_usb.urbs[idx];
    if (out_ctx)    *out_ctx    = it->ctx;
    if (out_actual) *out_actual = it->actual;
    if (out_status) *out_status = it->status;
    memset(it, 0, sizeof(*it));
    return 0;
}

int sim_usb_urb_discard(int fd, void *ctx)
{
    if (!valid_fd(fd)) {
        errno = EBADF;
        return -1;
    }
    for (uint32_t i = 0u; i < SIM_USB_MAX_URBS; i++) {
        struct sim_xfer_item *it = &g_usb.urbs[i];
        if (!it->active || it->fd != fd || it->ctx != ctx) continue;
        if (it->is_in) {
            (void)fifo_remove_idx(g_usb.in_q, &g_usb.in_head, &g_usb.in_count, (int)i);
        } else {
            (void)fifo_remove_idx(g_usb.out_q, &g_usb.out_head, &g_usb.out_count, (int)i);
        }
        complete_async_urb((int)i, -ENOENT);
        return 0;
    }
    errno = EINVAL;
    return -1;
}

static bool urb_poll_pred(void *ctx)
{
    int fd = *(const int *)ctx;
    return has_done_urb_for_fd(fd) || !g_usb.initialized || g_usb.faults.force_disconnect;
}

int sim_usb_poll(int fd, int timeout_ms)
{
    if (!valid_fd(fd)) {
        errno = EBADF;
        return -1;
    }
    if (timeout_ms <= 0) {
        sim_usb_pump(s2_clock_bb_ticks64());
        return urb_poll_pred(&fd) ? 1 : 0;
    }
    (void)sim_sched_run_until(urb_poll_pred, &fd, ms_to_bb((uint64_t)timeout_ms));
    return urb_poll_pred(&fd) ? 1 : 0;
}

int sim_usb_get_region_slice(uint32_t region_blk, uint8_t out[8192])
{
    if (!out || region_blk > SIM_PWR_REGION_MAX) return -1;
    s2_calib_synth_pwr(out, region_blk);
    return 0;
}

static bool sim_usb_enum_pred(void *ctx)
{
    (void)ctx;
    return sim_usb_is_enumerated() || !g_usb.initialized || g_usb.faults.force_disconnect;
}

int sim_usb_radio_load(const void *plan, const volatile int *stop)
{
    if (!plan || (stop && *stop)) return -1;
    if (!g_usb.initialized) {
        if (sim_usb_init() != 0) return -1;
    }
    /* Stage synthetic CE calibration slice only if SHARERAM pwr table is still blank. */
    uint8_t probe[4] = { 0 };
    if (s2_bus_read(SIM_PWR_SHM_BASE, probe, sizeof(probe)) == 0 &&
        probe[0] == 0u && probe[1] == 0u && probe[2] == 0u && probe[3] == 0u) {
        (void)s2_calib_synth_stage_shm(SIM_PWR_REGION_CE);
    }
    g_usb.radio_loaded = true;
    if (sim_usb_is_enumerated()) return 0;
    (void)sim_sched_run_until(sim_usb_enum_pred, NULL, ms_to_bb(2000ULL));
    if (stop && *stop) return -1;
    return sim_usb_is_enumerated() ? 0 : -1;
}

int sim_usb_radio_stock(int wait)
{
    (void)wait;
    g_usb.radio_loaded = false;
    if (g_usb.initialized) {
        do_disconnect();
        sim_usb_shutdown();
    }
    return 0;
}
