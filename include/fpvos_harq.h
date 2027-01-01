/*
 * fpvos_harq.h — Freestanding 3-slot HARQ Chase Soft-Combining + Hard Codeword Merge manager.
 *
 * Pure integer C11 (zero float, zero 64-bit div/mod), shared between the bare-metal
 * Sparrow2 AP Cortex-M7 bridge (dsp/m7/ap_fpvos.c), host telemetry (service/fpvos_join.c),
 * and host unit tests (test/fpvos_harq_test.c).
 *
 * Placed strictly inside verified readable low SHARERAM (0x7300c000..0x7307dfff):
 * 0x73080000..0x730fffff (512 KiB) is an unbacked AXI hole on Sparrow2 silicon (reads hang AP).
 *
 * Each SHARERAM slot (155,648 B = 0x26000) holds:
 *   [0 .. 147,455]       16 x 9,216 B native CEVA-XC Pairs.raw int16 LLRs
 *   [147,456 .. 155,647] 8,192 B packed hard bits (up to 16 x 7 x 64 = 7,168 B)
 *
 * Covers all rates with pairs <= 16 (MCS -1, 0, 3, 5, 6, 8 at 5/10/20/40 MHz);
 * MCS 10 (pairs == 24 > 16) gracefully bypasses HARQ.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_HARQ_H
#define FPVOS_HARQ_H

#include <stdint.h>

#define FPVOS_HARQ_TLM_MAGIC   0x51524148u /* 'HARQ' */
#define FPVOS_HARQ_SLOTS       3u
#define FPVOS_HARQ_MAX_PAIRS   16u
#define FPVOS_HARQ_PAIR_BYTES  9216u
#define FPVOS_HARQ_LLR_BYTES   (FPVOS_HARQ_MAX_PAIRS * FPVOS_HARQ_PAIR_BYTES) /* 147,456 B */
#define FPVOS_HARQ_BITS_BYTES  8192u
#define FPVOS_HARQ_SLOT_BYTES  (FPVOS_HARQ_LLR_BYTES + FPVOS_HARQ_BITS_BYTES) /* 155,648 B */
#define FPVOS_HARQ_MAX_AGE     5u          /* half-burst blocks (wrap-safe subtraction) */

/* CEVA-XC FPVOS_BURST_AT_HARQ_SHIFT values */
#define FPVOS_HARQ_SHIFT_EQUAL 0u          /* |d_snr10| <= 30: cached + fresh */
#define FPVOS_HARQ_SHIFT_OLD   1u          /* +30 < d_snr10 <= +60: (cached >> 1) + fresh */
#define FPVOS_HARQ_SHIFT_NEW   2u          /* -60 <= d_snr10 < -30: cached + (fresh >> 1) */
#define FPVOS_HARQ_SHIFT_SKIP  3u          /* |d_snr10| > 60: skip combining weaker copy */

#define FPVOS_HARQ_NO_SLOT     0xffu

#define FPVOS_HARQ_MATCH_NONE  0u
#define FPVOS_HARQ_MATCH_SPOIL 1u
#define FPVOS_HARQ_MATCH_SEQ   2u

#ifndef FPVOS_HARQ_COLD
#if defined(__GNUC__) || defined(__clang__)
#define FPVOS_HARQ_COLD __attribute__((noinline, minsize))
#else
#define FPVOS_HARQ_COLD
#endif
#endif

struct fpvos_harq_tlm {
    uint32_t magic;          /* +0x00: FPVOS_HARQ_TLM_MAGIC */
    uint32_t saved;          /* +0x04: half-bursts cached with >=1 failing pair */
    uint32_t matched_spoil;  /* +0x08: +3 block deterministic spoilt-reply matches */
    uint32_t matched_seq;    /* +0x0C: Pair-0 payload seq matches */
    uint32_t chase_ok;       /* +0x10: Chase-matched half-bursts finishing with 0 fails */
    uint32_t chase_fail;     /* +0x14: Chase-matched half-bursts still failing */
    uint32_t hard_skip;      /* +0x18: pairs skipped via hard codeword merge */
    uint32_t blind_ok;       /* +0x1C: spoil matches with unknown/failed attempt-1 seq decoded OK */
    uint32_t resets;         /* +0x20: reset count */
    uint32_t rsv[7];         /* +0x24..0x3F */
};

_Static_assert(sizeof(struct fpvos_harq_tlm) == 64u, "fpvos_harq_tlm must be 64 B");
_Static_assert(FPVOS_HARQ_SLOT_BYTES == 155648u, "HARQ slot size mismatch");
_Static_assert(FPVOS_HARQ_MAX_PAIRS * 64u * 7u <= FPVOS_HARQ_BITS_BYTES, "packed bits overflow");

struct fpvos_harq_slot {
    uint32_t blk;            /* monotonic half-burst sequence number */
    uint32_t fails_mask;     /* bit p = 1 if pair p failed on saved attempt */
    uint32_t pass_mask;      /* bit p = 1 if pair p passed on saved attempt */
    int32_t  snr10;          /* signal-to-noise ratio in 0.1 dB units */
    uint8_t  valid;          /* 1 if populated */
    uint8_t  rate;           /* FPVOS_BURST_RATE (1..7) */
    uint8_t  m;              /* width multiplier (1, 2, 4) */
    uint8_t  has_seq;        /* 1 if payload seq was decoded cleanly */
    uint8_t  seq;            /* Open8030 packet seq */
    uint8_t  pairs;          /* number of pairs in this half-burst */
    uint8_t  rsv[2];
};

struct fpvos_harq_expect {
    uint32_t src_blk;        /* cached half-burst blk expected to repeat */
    uint32_t dst_blk;        /* upcoming half-burst blk carrying the repeat */
    uint8_t  valid;
    uint8_t  rsv[3];
};

struct fpvos_harq_plan {
    uint32_t load_addr;      /* SHARERAM base of cached slot's llr[0], or 0 */
    uint32_t chase_mask;     /* bitmask of pairs to Chase-combine in OP_PAIRS */
    uint32_t skip_mask;      /* bitmask of pairs already passed (hard-merge from slot.bits) */
    uint32_t shift;          /* FPVOS_HARQ_SHIFT_{EQUAL,OLD,NEW} */
    uint8_t  slot_idx;       /* matched slot index (0..3) or FPVOS_HARQ_NO_SLOT */
    uint8_t  match_kind;     /* FPVOS_HARQ_MATCH_* */
    uint8_t  blind;          /* 1 if spoil match where cached slot had !has_seq */
    uint8_t  rsv;
};

struct fpvos_harq_state {
    uint32_t base_addr;                                /* SHARERAM base (dsp_harq_base) */
    uint32_t blk_seq;                                  /* monotonic half-burst counter */
    uint8_t  next_slot;                                /* ring write cursor (0..3) */
    uint8_t  active_save_slot;                         /* reserved save slot for current half */
    uint8_t  active_rate;
    uint8_t  active_m;
    /* Track last 2 bursts' timestamps -> H0 blk_seq so burst_again(spoil_at) resolves exact B */
    uint32_t hist_at[2];
    uint32_t hist_blk0[2];
    uint8_t  hist_valid[2];
    uint8_t  hist_idx;
    uint8_t  rsv0[2];
    struct fpvos_harq_expect expect[2];                /* [0]: H0(B+1)<-H1(B-1), [1]: H1(B+1)<-H0(B) */
    struct fpvos_harq_slot   slots[FPVOS_HARQ_SLOTS];
    struct fpvos_harq_plan   cur;                      /* active plan for current half-burst */
    struct fpvos_harq_tlm    tlm;
};

static inline uint32_t fpvos_harq_slot_llr(const struct fpvos_harq_state *h, uint32_t idx) {
    uint32_t s = (idx < FPVOS_HARQ_SLOTS) ? idx : (idx % FPVOS_HARQ_SLOTS);
    return h->base_addr + s * FPVOS_HARQ_SLOT_BYTES;
}

static inline uint32_t fpvos_harq_slot_bits(const struct fpvos_harq_state *h, uint32_t idx) {
    return fpvos_harq_slot_llr(h, idx) + FPVOS_HARQ_LLR_BYTES;
}

static inline uint32_t fpvos_harq_shift(int32_t snr10_new, int32_t snr10_old) {
    int32_t d = snr10_new - snr10_old;
    if (d > 60 || d < -60) return FPVOS_HARQ_SHIFT_SKIP;
    if (d > 30) return FPVOS_HARQ_SHIFT_OLD;
    if (d < -30) return FPVOS_HARQ_SHIFT_NEW;
    return FPVOS_HARQ_SHIFT_EQUAL;
}

static inline void fpvos_harq_plan_clear(struct fpvos_harq_plan *p) {
    p->load_addr = 0u;
    p->chase_mask = 0u;
    p->skip_mask = 0u;
    p->shift = FPVOS_HARQ_SHIFT_EQUAL;
    p->slot_idx = FPVOS_HARQ_NO_SLOT;
    p->match_kind = FPVOS_HARQ_MATCH_NONE;
    p->blind = 0u;
    p->rsv = 0u;
}

static inline FPVOS_HARQ_COLD void fpvos_harq_reset(struct fpvos_harq_state *h, uint32_t base_addr) {
    uint32_t resets = h->tlm.resets + 1u;
    h->base_addr = base_addr;
    h->next_slot = 0u;
    h->active_save_slot = 0u;
    h->active_rate = 0u;
    h->active_m = 0u;
    for (uint32_t i = 0u; i < 2u; i++) {
        h->hist_at[i] = 0u;
        h->hist_blk0[i] = 0u;
        h->hist_valid[i] = 0u;
        h->expect[i].valid = 0u;
        h->expect[i].src_blk = 0u;
        h->expect[i].dst_blk = 0u;
    }
    h->hist_idx = 0u;
    for (uint32_t i = 0u; i < FPVOS_HARQ_SLOTS; i++) {
        h->slots[i].valid = 0u;
        h->slots[i].blk = 0u;
        h->slots[i].fails_mask = 0u;
        h->slots[i].pass_mask = 0u;
        h->slots[i].snr10 = 0;
        h->slots[i].rate = 0u;
        h->slots[i].m = 0u;
        h->slots[i].has_seq = 0u;
        h->slots[i].seq = 0u;
        h->slots[i].pairs = 0u;
    }
    fpvos_harq_plan_clear(&h->cur);
    h->tlm.magic = FPVOS_HARQ_TLM_MAGIC;
    h->tlm.resets = resets;
}

static inline FPVOS_HARQ_COLD void fpvos_harq_init(struct fpvos_harq_state *h, uint32_t base_addr) {
    uint32_t *w = (uint32_t *)(void *)h;
    for (uint32_t i = 0u; i < (uint32_t)(sizeof(*h) / 4u); i++) w[i] = 0u;
    h->base_addr = base_addr;
    h->blk_seq = 16u; /* non-zero start avoids edge checks against 0 */
    h->cur.slot_idx = FPVOS_HARQ_NO_SLOT;
    h->tlm.magic = FPVOS_HARQ_TLM_MAGIC;
}

/* Record the start of a burst at timestamp `burst_at`. Advances half-burst blk_seq by 2
 * so H0(B) = blk0 and H1(B) = blk0 + 1. */
static inline uint32_t fpvos_harq_begin_burst(struct fpvos_harq_state *h, uint32_t burst_at) {
    uint32_t blk0 = h->blk_seq;
    h->blk_seq += 2u;
    uint32_t k = h->hist_idx & 1u;
    h->hist_at[k] = burst_at;
    h->hist_blk0[k] = blk0;
    h->hist_valid[k] = 1u;
    h->hist_idx = (uint8_t)(k ^ 1u);
    return blk0;
}

/* Called when burst_again() spoils the reply header for burst at `spoil_at`.
 * Records deterministic +3 block expectations:
 *   H0(B+1) [blk0+2] expects H1(B-1) [blk0-1]
 *   H1(B+1) [blk0+3] expects H0(B)   [blk0]
 */
static inline FPVOS_HARQ_COLD int fpvos_harq_note_spoil(struct fpvos_harq_state *h, uint32_t spoil_at) {
    uint32_t blk0 = 0u;
    int found = 0;
    for (uint32_t i = 0u; i < 2u; i++) {
        if (h->hist_valid[i] && h->hist_at[i] == spoil_at) {
            blk0 = h->hist_blk0[i];
            found = 1;
            break;
        }
    }
    if (!found) return 0;
    h->expect[0].src_blk = blk0 - 1u;
    h->expect[0].dst_blk = blk0 + 2u;
    h->expect[0].valid = 1u;
    h->expect[1].src_blk = blk0;
    h->expect[1].dst_blk = blk0 + 3u;
    h->expect[1].valid = 1u;
    return 1;
}

static inline uint32_t fpvos_harq_slot_eligible(const struct fpvos_harq_slot *s,
                                                uint32_t cur_blk, uint8_t cur_rate, uint8_t cur_m) {
    if (!s->valid || s->rate != cur_rate || s->m != cur_m || s->fails_mask == 0u) return 0u;
    uint32_t age = (uint32_t)(cur_blk - s->blk);
    return (age >= 1u && age <= FPVOS_HARQ_MAX_AGE) ? 1u : 0u;
}

static inline void fpvos_harq_fill_plan(struct fpvos_harq_state *h, uint32_t idx,
                                        uint32_t pairs, int32_t snr10_new, uint8_t kind) {
    const struct fpvos_harq_slot *s = &h->slots[idx];
    uint32_t all_mask = (pairs >= 32u) ? 0xffffffffu : ((1u << pairs) - 1u);
    uint32_t sh = fpvos_harq_shift(snr10_new, s->snr10);
    h->cur.slot_idx = (uint8_t)idx;
    h->cur.match_kind = kind;
    h->cur.blind = (kind == FPVOS_HARQ_MATCH_SPOIL && !s->has_seq) ? 1u : 0u;
    h->cur.skip_mask = s->pass_mask & all_mask;
    if (sh == FPVOS_HARQ_SHIFT_SKIP) {
        h->cur.load_addr = 0u;
        h->cur.chase_mask = 0u;
        h->cur.shift = FPVOS_HARQ_SHIFT_EQUAL;
    } else {
        h->cur.load_addr = fpvos_harq_slot_llr(h, idx);
        h->cur.chase_mask = s->fails_mask & all_mask;
        h->cur.shift = sh;
    }
    if (kind == FPVOS_HARQ_MATCH_SPOIL) h->tlm.matched_spoil++;
    else if (kind == FPVOS_HARQ_MATCH_SEQ) h->tlm.matched_seq++;
}

/* Choose a write slot that does NOT collide with `avoid_slot` (the active load slot)
 * or any slot still pinned by a valid +3 block spoilt-reply expectation. */
static inline uint8_t fpvos_harq_pick_save_slot(struct fpvos_harq_state *h, uint8_t avoid_slot) {
    uint8_t idx = (h->next_slot < FPVOS_HARQ_SLOTS) ? h->next_slot : 0u;
    for (uint32_t tries = 0u; tries < FPVOS_HARQ_SLOTS; tries++) {
        int busy = (idx == avoid_slot);
        for (uint32_t e = 0u; !busy && e < 2u; e++) {
            if (h->expect[e].valid && h->slots[idx].valid &&
                h->slots[idx].blk == h->expect[e].src_blk) {
                busy = 1;
            }
        }
        if (!busy) break;
        idx = (uint8_t)((idx + 1u >= FPVOS_HARQ_SLOTS) ? 0u : (idx + 1u));
    }
    h->active_save_slot = idx;
    return idx;
}

/* Begin decoding half-burst `cur_blk`. Checks deterministic +3 block spoilt-reply match first
 * (works even when Pair 0 failed on attempt 1!). */
static inline FPVOS_HARQ_COLD const struct fpvos_harq_plan *
fpvos_harq_begin_half(struct fpvos_harq_state *h, uint32_t cur_blk,
                      uint8_t rate, uint8_t m, uint32_t pairs, int32_t snr10) {
    fpvos_harq_plan_clear(&h->cur);
    h->active_rate = rate;
    h->active_m = m;
    /* Expire stale expectations */
    for (uint32_t e = 0u; e < 2u; e++) {
        if (!h->expect[e].valid) continue;
        if ((int32_t)(cur_blk - h->expect[e].dst_blk) > 0) {
            h->expect[e].valid = 0u;
            continue;
        }
        if (h->expect[e].dst_blk == cur_blk) {
            uint32_t want_blk = h->expect[e].src_blk;
            h->expect[e].valid = 0u;
            if (pairs > 0u && pairs <= FPVOS_HARQ_MAX_PAIRS) {
                for (uint32_t i = 0u; i < FPVOS_HARQ_SLOTS; i++) {
                    if (h->slots[i].blk == want_blk &&
                        fpvos_harq_slot_eligible(&h->slots[i], cur_blk, rate, m)) {
                        fpvos_harq_fill_plan(h, i, pairs, snr10, FPVOS_HARQ_MATCH_SPOIL);
                        break;
                    }
                }
            }
            break;
        }
    }
    (void)fpvos_harq_pick_save_slot(h, h->cur.slot_idx);
    return &h->cur;
}

/* After Pair 0 decodes cleanly (kind == 1), try matching remaining pairs 1..pairs-1
 * against any cached failed slot with the same payload `seq`, `rate`, `m`, and age <= 5. */
static inline FPVOS_HARQ_COLD int
fpvos_harq_match_seq(struct fpvos_harq_state *h, uint32_t cur_blk,
                     uint8_t seq, uint8_t rate, uint8_t m, uint32_t pairs, int32_t snr10) {
    if (pairs == 0u || pairs > FPVOS_HARQ_MAX_PAIRS) return 0;
    if (h->cur.match_kind != FPVOS_HARQ_MATCH_NONE) return 0; /* already matched by spoil */
    uint32_t best_idx = FPVOS_HARQ_NO_SLOT;
    uint32_t best_age = FPVOS_HARQ_MAX_AGE + 1u;
    for (uint32_t i = 0u; i < FPVOS_HARQ_SLOTS; i++) {
        const struct fpvos_harq_slot *s = &h->slots[i];
        if (!s->has_seq || s->seq != seq) continue;
        if (!fpvos_harq_slot_eligible(s, cur_blk, rate, m)) continue;
        uint32_t age = (uint32_t)(cur_blk - s->blk);
        if (age < best_age) {
            best_age = age;
            best_idx = i;
        }
    }
    if (best_idx == FPVOS_HARQ_NO_SLOT) return 0;
    fpvos_harq_fill_plan(h, best_idx, pairs, snr10, FPVOS_HARQ_MATCH_SEQ);
    /* Never overwrite pair 0 (already freshly decoded!) with hard skip or stale combine. */
    h->cur.chase_mask &= ~1u;
    h->cur.skip_mask &= ~1u;
    (void)fpvos_harq_pick_save_slot(h, h->cur.slot_idx);
    return 1;
}

/* Finish a half-burst: update Chase telemetry, and if any pair failed, commit slot metadata
 * into `active_save_slot` and advance ring cursor. Returns 1 if slot metadata was committed. */
static inline FPVOS_HARQ_COLD int
fpvos_harq_finish_half(struct fpvos_harq_state *h, uint32_t cur_blk, uint8_t rate, uint8_t m,
                       uint32_t pairs, uint32_t fails_mask, uint32_t pass_mask,
                       int32_t snr10, int has_seq, uint8_t seq) {
    if (h->cur.match_kind != FPVOS_HARQ_MATCH_NONE) {
        if (fails_mask == 0u) {
            h->tlm.chase_ok++;
            if (h->cur.blind) h->tlm.blind_ok++;
        } else {
            h->tlm.chase_fail++;
        }
    }
    fpvos_harq_plan_clear(&h->cur);
    if (fails_mask == 0u || pairs == 0u || pairs > FPVOS_HARQ_MAX_PAIRS) return 0;
    uint8_t idx = (h->active_save_slot < FPVOS_HARQ_SLOTS) ? h->active_save_slot : 0u;
    struct fpvos_harq_slot *s = &h->slots[idx];
    s->blk = cur_blk;
    s->fails_mask = fails_mask;
    s->pass_mask = pass_mask;
    s->snr10 = snr10;
    s->valid = 1u;
    s->rate = rate;
    s->m = m;
    s->has_seq = has_seq ? 1u : 0u;
    s->seq = seq;
    s->pairs = (uint8_t)pairs;
    h->next_slot = (uint8_t)((idx + 1u >= FPVOS_HARQ_SLOTS) ? 0u : (idx + 1u));
    h->tlm.saved++;
    return 1;
}

static inline uint32_t fpvos_harq_save_addr(const struct fpvos_harq_state *h) {
    return fpvos_harq_slot_llr(h, h->active_save_slot);
}

static inline uint32_t fpvos_harq_save_bits_addr(const struct fpvos_harq_state *h) {
    return fpvos_harq_slot_bits(h, h->active_save_slot);
}

#endif /* FPVOS_HARQ_H */
