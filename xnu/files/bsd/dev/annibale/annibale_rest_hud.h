/*
 * Standalone Wave 3 helper for dark-standby beat coalescing (#54) and lock-free
 * chip-sleep HUD accounting (P9 / #124 / #125).
 *
 * Pure inline C11/C++17 logic with zero kernel-private dependencies so it can be
 * compiled under host ASan+UBSan, XNU C11, and XNU IOKit C++ without lock
 * contention or MMIO access on the read path.
 */
#ifndef _ANNIBALE_REST_HUD_H_
#define _ANNIBALE_REST_HUD_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Hierarchical dark-standby beat grid (#54).
 *
 * Loops with off_ms >= 1000 ms lock to integer-second boundaries; 500..999 ms
 * loops lock to half-second boundaries (coalescing with the 1000 ms loops on
 * every even tick); shorter loops stay on the 250 ms beat.
 */
#define ANNIBALE_REST_BEAT_SHORT_MS     250u
#define ANNIBALE_REST_BEAT_MED_MS       500u
#define ANNIBALE_REST_BEAT_LONG_MS      1000u

static inline uint32_t
annibale_rest_beat_ms_for(uint32_t off_ms)
{
	if (off_ms >= ANNIBALE_REST_BEAT_LONG_MS) {
		return ANNIBALE_REST_BEAT_LONG_MS;
	}
	if (off_ms >= ANNIBALE_REST_BEAT_MED_MS) {
		return ANNIBALE_REST_BEAT_MED_MS;
	}
	return ANNIBALE_REST_BEAT_SHORT_MS;
}

/*
 * Phase-locked grid deadline in caller-supplied monotonic time units (ticks or ns).
 *
 * For rest >= beat, anchor to (now / beat) * beat + ceil_grid(rest, beat) rather
 * than ceil_grid(now + rest, beat). Waking a fraction of a millisecond after a
 * beat boundary then still targets the next grid tick instead of slipping by an
 * extra +beat on every iteration. Advance one extra beat only when the remaining
 * interval would shrink below rest - beat / 2.
 */
static inline uint64_t
annibale_rest_grid_deadline(uint64_t now, uint64_t rest, uint64_t beat)
{
	if (rest == 0u) {
		return now;
	}
	if (beat == 0u) {
		return rest <= UINT64_MAX - now ? now + rest : UINT64_MAX;
	}
	if (rest < beat) {
		uint64_t sum = rest <= UINT64_MAX - now ? now + rest : UINT64_MAX;
		uint64_t rem = sum % beat;
		if (rem == 0u) {
			return sum;
		}
		uint64_t pad = beat - rem;
		return pad <= UINT64_MAX - sum ? sum + pad : UINT64_MAX;
	}

	uint64_t base = (now / beat) * beat;
	uint64_t rem = rest % beat;
	uint64_t step;
	if (rem == 0u) {
		step = rest;
	} else {
		uint64_t pad = beat - rem;
		step = pad <= UINT64_MAX - rest ? rest + pad : UINT64_MAX;
	}
	uint64_t target = step <= UINT64_MAX - base ? base + step : UINT64_MAX;
	uint64_t min_wait = rest - (beat / 2u);
	if (target <= now || (target - now) < min_wait) {
		target = beat <= UINT64_MAX - target ? target + beat : UINT64_MAX;
	}
	return target;
}

/*
 * Lock-free chip-sleep HUD ABI (32 bytes, agreed with @hud-overlay #124/#125).
 *
 * Written on panel-on transitions in annibale_panel_power() (outside any display
 * framebuffer lock); read lock-free by the HUD overlay renderer via a seqlock.
 * Dark sessions shorter than ANNIBALE_SLEEP_HUD_MIN_DARK_MS (3000 ms) are
 * ignored so brief lock/unlock cycles do not erase the previous standby sample.
 */
#ifndef _ANNIBALE_SLEEP_HUD_ABI_
#define _ANNIBALE_SLEEP_HUD_ABI_
#define ANNIBALE_SLEEP_HUD_SUPPORTED    (1u << 0)
#define ANNIBALE_SLEEP_HUD_LAST_VALID   (1u << 1)
#define ANNIBALE_SLEEP_HUD_SRC_AOSD     (1u << 2)
#define ANNIBALE_SLEEP_HUD_SRC_SS3      (1u << 3)

struct annibale_sleep_hud {
	uint32_t size;                  /* caller sets sizeof(*out); kernel writes 32 */
	uint32_t sessions;              /* completed dark sessions >= 3000 ms */
	uint32_t last_dark_ms;          /* wall duration of last qualifying dark session (ms) */
	uint32_t last_slept_ms;         /* chip-sleep duration in last session (<= last_dark_ms) */
	uint32_t last_aosd_entries;     /* delta of AOP aosd entry count in last session */
	uint32_t flags;                 /* ANNIBALE_SLEEP_HUD_* */
	uint64_t total_slept_ms;        /* cumulative slept ms across qualifying sessions */
};
#endif /* _ANNIBALE_SLEEP_HUD_ABI_ */
#define ANNIBALE_SLEEP_HUD_MIN_DARK_MS  3000u
#define ANNIBALE_SLEEP_HUD_DEF_RETRIES  4u

#if defined(__cplusplus)
static_assert(sizeof(struct annibale_sleep_hud) == 32u, "annibale_sleep_hud must be 32 bytes");
#else
_Static_assert(sizeof(struct annibale_sleep_hud) == 32u, "annibale_sleep_hud must be 32 bytes");
#endif

struct annibale_sleep_hud_state {
	uint32_t seq;                   /* seqlock counter: even = stable, odd = updating */
	uint32_t dark_start_aosd_entries;
	uint64_t dark_start_ms;
	uint64_t dark_start_aosd_ms;
	uint64_t dark_start_ss3_ms;
	struct annibale_sleep_hud snap;
	bool     supported;
	bool     dark_active;
};

static inline void
annibale_sleep_hud_init(struct annibale_sleep_hud_state *st, bool supported)
{
	if (st == NULL) {
		return;
	}
	st->seq = 0u;
	st->dark_start_aosd_entries = 0u;
	st->dark_start_ms = 0u;
	st->dark_start_aosd_ms = 0u;
	st->dark_start_ss3_ms = 0u;
	st->snap.size = (uint32_t)sizeof(struct annibale_sleep_hud);
	st->snap.sessions = 0u;
	st->snap.last_dark_ms = 0u;
	st->snap.last_slept_ms = 0u;
	st->snap.last_aosd_entries = 0u;
	st->snap.flags = supported ? ANNIBALE_SLEEP_HUD_SUPPORTED : 0u;
	st->snap.total_slept_ms = 0u;
	st->supported = supported;
	st->dark_active = false;
}

/*
 * Single-writer transition hook for annibale_panel_power(on).
 * Prefers AOP aosd residency when > 0 (e.g. ddr_sleep_mode != 0); falls back to
 * APSS SS3 residency when aosd is 0 (default ddr_sleep_mode == 0).
 */
static inline void
annibale_sleep_hud_on_panel(struct annibale_sleep_hud_state *st, bool panel_on,
    uint64_t now_ms, uint64_t aosd_ms, uint32_t aosd_entries, uint64_t ss3_ms)
{
	if (st == NULL || !st->supported) {
		return;
	}
	if (!panel_on) {
		if (!st->dark_active) {
			st->dark_active = true;
			st->dark_start_ms = now_ms;
			st->dark_start_aosd_ms = aosd_ms;
			st->dark_start_aosd_entries = aosd_entries;
			st->dark_start_ss3_ms = ss3_ms;
		}
		return;
	}
	if (!st->dark_active) {
		return;
	}
	st->dark_active = false;

	uint64_t dark_ms = now_ms >= st->dark_start_ms ? (now_ms - st->dark_start_ms) : 0u;
	if (dark_ms < ANNIBALE_SLEEP_HUD_MIN_DARK_MS) {
		return;
	}

	uint64_t d_aosd_ms = aosd_ms >= st->dark_start_aosd_ms ? (aosd_ms - st->dark_start_aosd_ms) : 0u;
	uint32_t d_aosd_entries = aosd_entries >= st->dark_start_aosd_entries
	    ? (aosd_entries - st->dark_start_aosd_entries) : 0u;
	uint64_t d_ss3_ms = ss3_ms >= st->dark_start_ss3_ms ? (ss3_ms - st->dark_start_ss3_ms) : 0u;

	uint64_t slept_ms = 0u;
	uint32_t src_flag = 0u;
	if (d_aosd_ms > 0u) {
		slept_ms = d_aosd_ms;
		src_flag = ANNIBALE_SLEEP_HUD_SRC_AOSD;
	} else if (d_ss3_ms > 0u) {
		slept_ms = d_ss3_ms;
		src_flag = ANNIBALE_SLEEP_HUD_SRC_SS3;
	}
	if (slept_ms > dark_ms) {
		slept_ms = dark_ms;
	}

	uint32_t next_sessions = st->snap.sessions < UINT32_MAX ? (st->snap.sessions + 1u) : UINT32_MAX;
	uint32_t last_dark_u32 = dark_ms > UINT32_MAX ? UINT32_MAX : (uint32_t)dark_ms;
	uint32_t last_slept_u32 = slept_ms > UINT32_MAX ? UINT32_MAX : (uint32_t)slept_ms;
	uint32_t flags = ANNIBALE_SLEEP_HUD_SUPPORTED | ANNIBALE_SLEEP_HUD_LAST_VALID | src_flag;
	uint64_t next_total = slept_ms <= UINT64_MAX - st->snap.total_slept_ms
	    ? (st->snap.total_slept_ms + slept_ms) : UINT64_MAX;

	uint32_t s = __atomic_load_n(&st->seq, __ATOMIC_RELAXED);
	__atomic_store_n(&st->seq, s + 1u, __ATOMIC_RELAXED);
	__atomic_thread_fence(__ATOMIC_RELEASE);

	__atomic_store_n(&st->snap.size, (uint32_t)sizeof(struct annibale_sleep_hud), __ATOMIC_RELAXED);
	__atomic_store_n(&st->snap.sessions, next_sessions, __ATOMIC_RELAXED);
	__atomic_store_n(&st->snap.last_dark_ms, last_dark_u32, __ATOMIC_RELAXED);
	__atomic_store_n(&st->snap.last_slept_ms, last_slept_u32, __ATOMIC_RELAXED);
	__atomic_store_n(&st->snap.last_aosd_entries, d_aosd_entries, __ATOMIC_RELAXED);
	__atomic_store_n(&st->snap.flags, flags, __ATOMIC_RELAXED);
	__atomic_store_n(&st->snap.total_slept_ms, next_total, __ATOMIC_RELAXED);

	__atomic_store_n(&st->seq, s + 2u, __ATOMIC_RELEASE);
}

/*
 * Lock-free reader safe from any context (including display overlay render).
 * Caller must pre-fill out->size = sizeof(*out). Returns false on invalid args
 * or if a concurrent update did not settle within max_retries attempts.
 */
static inline bool
annibale_sleep_hud_read(const struct annibale_sleep_hud_state *st,
    struct annibale_sleep_hud *out, uint32_t max_retries)
{
	if (st == NULL || out == NULL || out->size != (uint32_t)sizeof(struct annibale_sleep_hud)) {
		return false;
	}
	uint32_t tries = max_retries == 0u ? ANNIBALE_SLEEP_HUD_DEF_RETRIES : max_retries;
	for (uint32_t i = 0u; i < tries; i++) {
		uint32_t s1 = __atomic_load_n(&st->seq, __ATOMIC_ACQUIRE);
		if ((s1 & 1u) != 0u) {
			continue;
		}
		struct annibale_sleep_hud tmp;
		tmp.size = __atomic_load_n(&st->snap.size, __ATOMIC_RELAXED);
		tmp.sessions = __atomic_load_n(&st->snap.sessions, __ATOMIC_RELAXED);
		tmp.last_dark_ms = __atomic_load_n(&st->snap.last_dark_ms, __ATOMIC_RELAXED);
		tmp.last_slept_ms = __atomic_load_n(&st->snap.last_slept_ms, __ATOMIC_RELAXED);
		tmp.last_aosd_entries = __atomic_load_n(&st->snap.last_aosd_entries, __ATOMIC_RELAXED);
		tmp.flags = __atomic_load_n(&st->snap.flags, __ATOMIC_RELAXED);
		tmp.total_slept_ms = __atomic_load_n(&st->snap.total_slept_ms, __ATOMIC_RELAXED);
		__atomic_thread_fence(__ATOMIC_ACQUIRE);
		uint32_t s2 = __atomic_load_n(&st->seq, __ATOMIC_RELAXED);
		if (s1 == s2) {
			*out = tmp;
			return true;
		}
	}
	return false;
}

/*
 * APSS SS3 residency tracker updated strictly inside chip_may_sleep() /
 * chip_woken() under psci_sleep_lock. Provides a zero-MMIO sleep duration source
 * when ddr_sleep_mode == 0 keeps AOP aosd at 0 ms.
 */
struct annibale_ss3_tracker {
	uint64_t enter_ticks;
	uint64_t total_ticks;
	uint32_t entries;
	bool     in_ss3;
};

static inline void
annibale_ss3_tracker_init(struct annibale_ss3_tracker *tr)
{
	if (tr == NULL) {
		return;
	}
	tr->enter_ticks = 0u;
	tr->total_ticks = 0u;
	tr->entries = 0u;
	tr->in_ss3 = false;
}

static inline bool
annibale_ss3_tracker_enter(struct annibale_ss3_tracker *tr, uint64_t now_ticks)
{
	if (tr == NULL) {
		return false;
	}
	tr->enter_ticks = now_ticks;
	if (!tr->in_ss3) {
		tr->in_ss3 = true;
		return true;
	}
	return false;
}

static inline bool
annibale_ss3_tracker_exit(struct annibale_ss3_tracker *tr, uint64_t now_ticks)
{
	if (tr == NULL || !tr->in_ss3) {
		return false;
	}
	tr->in_ss3 = false;
	uint64_t delta = now_ticks >= tr->enter_ticks ? (now_ticks - tr->enter_ticks) : 0u;
	uint64_t cur = __atomic_load_n(&tr->total_ticks, __ATOMIC_RELAXED);
	uint64_t next = delta <= UINT64_MAX - cur ? (cur + delta) : UINT64_MAX;
	__atomic_store_n(&tr->total_ticks, next, __ATOMIC_RELEASE);
	uint32_t cnt = __atomic_load_n(&tr->entries, __ATOMIC_RELAXED);
	if (cnt < UINT32_MAX) {
		__atomic_store_n(&tr->entries, cnt + 1u, __ATOMIC_RELEASE);
	}
	return true;
}

static inline uint64_t
annibale_ss3_tracker_total_ms(const struct annibale_ss3_tracker *tr, uint64_t ticks_per_ms)
{
	if (tr == NULL || ticks_per_ms == 0u) {
		return 0u;
	}
	uint64_t ticks = __atomic_load_n(&tr->total_ticks, __ATOMIC_ACQUIRE);
	return ticks / ticks_per_ms;
}

#ifdef __cplusplus
}
#endif

#endif /* _ANNIBALE_REST_HUD_H_ */
