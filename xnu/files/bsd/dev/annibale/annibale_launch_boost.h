/*
 * Clean-room bounded cold-launch fast-core boost policy for foreground iOS apps.
 *
 * During cold app launch (dyld loading, static initializers, UIKit setup), the
 * launching main thread is single-threaded and CPU-bound before CoreAnimation
 * frame work intervals exist. On heterogeneous SoCs where fast cores are
 * normally parked (cpufreq_park=1), this controller tracks bounded (<= 1500 ms)
 * main-thread launch boosts with strict thermal override, automatic expiry /
 * suspend / exit / re-exec cancellation, and non-inheritance across fork() and
 * pthread_create().
 *
 * Pure freestanding C11/C++17 header with zero kernel or libc dependencies.
 */
#ifndef _ANNIBALE_LAUNCH_BOOST_H_
#define _ANNIBALE_LAUNCH_BOOST_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ANN_LAUNCH_BOOST_MAX_SLOTS      4u
#define ANN_LAUNCH_BOOST_DEFAULT_MS     1500u
#define ANN_LAUNCH_BOOST_MIN_MS         50u
#define ANN_LAUNCH_BOOST_MAX_MS         1500u

/* Match XNU <sys/spawn_internal.h> POSIX_SPAWN_PROC_TYPE_* constants. */
#define ANN_LB_PROC_TYPE_MASK           0x00000F00u
#define ANN_LB_PROC_TYPE_UNSPECIFIED    0x00000000u
#define ANN_LB_PROC_TYPE_APP_DEFAULT    0x00000100u

struct ann_launch_boost_slot {
	uint64_t tid;
	uint64_t task_id;
	uint64_t deadline;
	uint32_t target_cpu;
	bool     active;
	bool     placed;
};

struct ann_launch_boost_stats {
	uint32_t started;
	uint32_t expired;
	uint32_t canceled_suspend;
	uint32_t canceled_exit;
	uint32_t canceled_reexec;
	uint32_t canceled_thermal;
	uint32_t canceled_disable;
	uint32_t evicted;
	uint32_t thermal_refused;
	uint32_t topo_refused;
	uint32_t place_failed;
};

struct ann_launch_boost_table {
	bool                          enabled;
	uint32_t                      duration_ms;
	uint32_t                      rr_cursor;
	uint32_t                      active_count;
	struct ann_launch_boost_slot  slots[ANN_LAUNCH_BOOST_MAX_SLOTS];
	struct ann_launch_boost_stats stats;
};

enum ann_lb_cancel_reason {
	ANN_LB_CANCEL_EXPIRED = 0,
	ANN_LB_CANCEL_SUSPEND,
	ANN_LB_CANCEL_EXIT,
	ANN_LB_CANCEL_REEXEC,
	ANN_LB_CANCEL_THERMAL,
	ANN_LB_CANCEL_DISABLE,
	ANN_LB_CANCEL_EVICTED,
};

struct ann_launch_boost_action {
	uint64_t tid;
	uint64_t task_id;
	uint32_t target_cpu;
	uint32_t reason;
};

static inline size_t
ann_lb_strlen(const char *s)
{
	size_t n = 0;
	while (s[n] != '\0') {
		n++;
	}
	return n;
}

static inline bool
ann_lb_starts_with(const char *s, size_t slen, const char *prefix)
{
	size_t plen = ann_lb_strlen(prefix);
	if (slen < plen) {
		return false;
	}
	for (size_t i = 0; i < plen; i++) {
		if (s[i] != prefix[i]) {
			return false;
		}
	}
	return true;
}

static inline bool
ann_lb_ends_with(const char *s, size_t slen, const char *suffix)
{
	size_t suflen = ann_lb_strlen(suffix);
	if (slen < suflen) {
		return false;
	}
	for (size_t i = 0; i < suflen; i++) {
		if (s[slen - suflen + i] != suffix[i]) {
			return false;
		}
	}
	return true;
}

static inline bool
ann_lb_equals(const char *s, size_t slen, const char *lit)
{
	size_t llen = ann_lb_strlen(lit);
	if (slen != llen) {
		return false;
	}
	for (size_t i = 0; i < llen; i++) {
		if (s[i] != lit[i]) {
			return false;
		}
	}
	return true;
}

static inline bool
ann_lb_contains(const char *s, size_t slen, const char *needle)
{
	size_t nlen = ann_lb_strlen(needle);
	if (nlen == 0 || slen < nlen) {
		return false;
	}
	for (size_t i = 0; i + nlen <= slen; i++) {
		size_t j = 0;
		while (j < nlen && s[i + j] == needle[j]) {
			j++;
		}
		if (j == nlen) {
			return true;
		}
	}
	return false;
}

/*
 * Return true only for user-facing foreground .app bundles, excluding app
 * extensions (.appex), CoreServices/Frameworks helpers, widget/view services,
 * persistent system UI shells, suspended/throttled spawns, and non-UI daemons.
 */
static inline bool
ann_launch_boost_should_boost(const char *path, uint32_t apptype, bool suspended_or_throttled)
{
	static const char *const excluded_shells[] = {
		"SpringBoard",
		"PosterBoard",
		"InputUI",
		"Spotlight",
		"Carousel",
		"PineBoard",
		"SystemVoiceAssistant",
	};
	uint32_t masked_type = apptype & ANN_LB_PROC_TYPE_MASK;

	if (suspended_or_throttled || path == NULL || path[0] == '\0') {
		return false;
	}
	if (masked_type != ANN_LB_PROC_TYPE_UNSPECIFIED &&
	    masked_type != ANN_LB_PROC_TYPE_APP_DEFAULT) {
		return false;
	}

	size_t len = ann_lb_strlen(path);
	if (!ann_lb_contains(path, len, ".app/") || ann_lb_contains(path, len, ".appex/")) {
		return false;
	}
	if (ann_lb_starts_with(path, len, "/System/Library/CoreServices/") ||
	    ann_lb_starts_with(path, len, "/System/Library/PrivateFrameworks/") ||
	    ann_lb_starts_with(path, len, "/System/Library/Frameworks/")) {
		return false;
	}

	const char *base = path;
	for (size_t i = 0; i < len; i++) {
		if (path[i] == '/') {
			base = path + i + 1;
		}
	}
	size_t baselen = ann_lb_strlen(base);
	if (baselen == 0) {
		return false;
	}
	if (ann_lb_starts_with(base, baselen, "WidgetRenderer_") ||
	    ann_lb_ends_with(base, baselen, "UIService") ||
	    ann_lb_ends_with(base, baselen, "ViewService")) {
		return false;
	}
	for (size_t i = 0; i < sizeof(excluded_shells) / sizeof(excluded_shells[0]); i++) {
		if (ann_lb_equals(base, baselen, excluded_shells[i])) {
			return false;
		}
	}
	return true;
}

static inline uint32_t
ann_launch_boost_clamp_ms(uint32_t ms)
{
	if (ms < ANN_LAUNCH_BOOST_MIN_MS) {
		return ANN_LAUNCH_BOOST_MIN_MS;
	}
	if (ms > ANN_LAUNCH_BOOST_MAX_MS) {
		return ANN_LAUNCH_BOOST_MAX_MS;
	}
	return ms;
}

static inline void
ann_launch_boost_init(struct ann_launch_boost_table *tbl, bool enabled, uint32_t duration_ms)
{
	tbl->enabled = enabled;
	tbl->duration_ms = ann_launch_boost_clamp_ms(duration_ms);
	tbl->rr_cursor = 0;
	tbl->active_count = 0;
	for (uint32_t i = 0; i < ANN_LAUNCH_BOOST_MAX_SLOTS; i++) {
		tbl->slots[i].tid = 0;
		tbl->slots[i].task_id = 0;
		tbl->slots[i].deadline = 0;
		tbl->slots[i].target_cpu = 0;
		tbl->slots[i].active = false;
		tbl->slots[i].placed = false;
	}
	tbl->stats.started = 0;
	tbl->stats.expired = 0;
	tbl->stats.canceled_suspend = 0;
	tbl->stats.canceled_exit = 0;
	tbl->stats.canceled_reexec = 0;
	tbl->stats.canceled_thermal = 0;
	tbl->stats.canceled_disable = 0;
	tbl->stats.evicted = 0;
	tbl->stats.thermal_refused = 0;
	tbl->stats.topo_refused = 0;
	tbl->stats.place_failed = 0;
}

static inline uint32_t
ann_lb_popcount32(uint32_t mask)
{
	uint32_t count = 0;
	while (mask != 0) {
		mask &= mask - 1u;
		count++;
	}
	return count;
}

/*
 * Pick a fast CPU inside `fast_mask & allowed_mask` via round-robin.
 * Requires heterogeneous topology: at least 1 fast core and at least 1 non-fast
 * core inside `allowed_mask` (strict proper subset).
 */
static inline bool
ann_launch_boost_pick_cpu(struct ann_launch_boost_table *tbl, uint32_t fast_mask,
    uint32_t allowed_mask, uint32_t *out_cpu)
{
	uint32_t usable = fast_mask & allowed_mask;
	if (usable == 0 || usable == allowed_mask) {
		return false;
	}
	for (uint32_t step = 0; step < 32u; step++) {
		uint32_t cpu = (tbl->rr_cursor + step) & 31u;
		if ((usable & (1u << cpu)) != 0) {
			tbl->rr_cursor = (cpu + 1u) & 31u;
			*out_cpu = cpu;
			return true;
		}
	}
	return false;
}

static inline void
ann_lb_account_cancel(struct ann_launch_boost_table *tbl, uint32_t reason)
{
	switch (reason) {
	case ANN_LB_CANCEL_EXPIRED:
		tbl->stats.expired++;
		break;
	case ANN_LB_CANCEL_SUSPEND:
		tbl->stats.canceled_suspend++;
		break;
	case ANN_LB_CANCEL_EXIT:
		tbl->stats.canceled_exit++;
		break;
	case ANN_LB_CANCEL_REEXEC:
		tbl->stats.canceled_reexec++;
		break;
	case ANN_LB_CANCEL_THERMAL:
		tbl->stats.canceled_thermal++;
		break;
	case ANN_LB_CANCEL_DISABLE:
		tbl->stats.canceled_disable++;
		break;
	case ANN_LB_CANCEL_EVICTED:
		tbl->stats.evicted++;
		break;
	default:
		break;
	}
}

static inline void
ann_lb_clear_slot(struct ann_launch_boost_table *tbl, uint32_t idx, uint32_t reason,
    struct ann_launch_boost_action *out_actions, uint32_t *action_count, uint32_t max_actions)
{
	struct ann_launch_boost_slot *slot = &tbl->slots[idx];
	if (!slot->active) {
		return;
	}
	if (out_actions != NULL && action_count != NULL && *action_count < max_actions) {
		out_actions[*action_count].tid = slot->tid;
		out_actions[*action_count].task_id = slot->task_id;
		out_actions[*action_count].target_cpu = slot->target_cpu;
		out_actions[*action_count].reason = reason;
		(*action_count)++;
	}
	slot->tid = 0;
	slot->task_id = 0;
	slot->deadline = 0;
	slot->target_cpu = 0;
	slot->active = false;
	slot->placed = false;
	if (tbl->active_count > 0) {
		tbl->active_count--;
	}
	ann_lb_account_cancel(tbl, reason);
}

/*
 * Cancel all slots (used on thermal emergency or runtime disable).
 * Returns the number of cleared slots appended to `out_actions` (up to `max_actions`).
 */
static inline uint32_t
ann_launch_boost_cancel_all(struct ann_launch_boost_table *tbl, uint32_t reason,
    struct ann_launch_boost_action *out_actions, uint32_t max_actions)
{
	uint32_t count = 0;
	for (uint32_t i = 0; i < ANN_LAUNCH_BOOST_MAX_SLOTS; i++) {
		if (tbl->slots[i].active) {
			ann_lb_clear_slot(tbl, i, reason, out_actions, &count, max_actions);
		}
	}
	return count;
}

static inline uint32_t
ann_launch_boost_cancel_tid(struct ann_launch_boost_table *tbl, uint64_t tid, uint32_t reason,
    struct ann_launch_boost_action *out_actions, uint32_t max_actions)
{
	uint32_t count = 0;
	if (tid == 0) {
		return 0;
	}
	for (uint32_t i = 0; i < ANN_LAUNCH_BOOST_MAX_SLOTS; i++) {
		if (tbl->slots[i].active && tbl->slots[i].tid == tid) {
			ann_lb_clear_slot(tbl, i, reason, out_actions, &count, max_actions);
		}
	}
	return count;
}

static inline uint32_t
ann_launch_boost_cancel_task(struct ann_launch_boost_table *tbl, uint64_t task_id, uint32_t reason,
    struct ann_launch_boost_action *out_actions, uint32_t max_actions)
{
	uint32_t count = 0;
	if (task_id == 0) {
		return 0;
	}
	for (uint32_t i = 0; i < ANN_LAUNCH_BOOST_MAX_SLOTS; i++) {
		if (tbl->slots[i].active && tbl->slots[i].task_id == task_id) {
			ann_lb_clear_slot(tbl, i, reason, out_actions, &count, max_actions);
		}
	}
	return count;
}

/*
 * Advance time and enforce thermal/topology bounds.
 * Callers inspect `out_actions[0..return-1]` outside locks to unbind threads and
 * release thread references before re-parking fast cores.
 */
static inline uint32_t
ann_launch_boost_tick(struct ann_launch_boost_table *tbl, uint64_t now, bool thermal_blocked,
    uint32_t fast_mask, uint32_t allowed_mask,
    struct ann_launch_boost_action *out_actions, uint32_t max_actions)
{
	if (!tbl->enabled) {
		return ann_launch_boost_cancel_all(tbl, ANN_LB_CANCEL_DISABLE, out_actions, max_actions);
	}
	if (thermal_blocked) {
		return ann_launch_boost_cancel_all(tbl, ANN_LB_CANCEL_THERMAL, out_actions, max_actions);
	}
	uint32_t usable = fast_mask & allowed_mask;
	uint32_t count = 0;
	for (uint32_t i = 0; i < ANN_LAUNCH_BOOST_MAX_SLOTS; i++) {
		struct ann_launch_boost_slot *slot = &tbl->slots[i];
		if (!slot->active) {
			continue;
		}
		if (now >= slot->deadline || (usable & (1u << slot->target_cpu)) == 0) {
			ann_lb_clear_slot(tbl, i, ANN_LB_CANCEL_EXPIRED, out_actions, &count, max_actions);
		}
	}
	return count;
}

/*
 * Arm a bounded cold-launch boost slot for a foreground .app main thread.
 * Always produces any displaced/expired/re-exec cleanup actions in `out_cancels`
 * so the caller can unbind and release references strictly outside locks.
 */
static inline bool
ann_launch_boost_begin(struct ann_launch_boost_table *tbl, uint64_t tid, uint64_t task_id,
    uint64_t now, uint64_t duration_ticks, uint64_t max_ticks,
    uint32_t fast_mask, uint32_t allowed_mask, bool thermal_blocked,
    struct ann_launch_boost_action *out_cancels, uint32_t max_cancels, uint32_t *out_cancel_count,
    uint32_t *out_slot_idx, uint32_t *out_target_cpu)
{
	uint32_t cancels = 0;

	if (out_cancel_count != NULL) {
		*out_cancel_count = 0;
	}
	if (tid == 0 || task_id == 0 || duration_ticks == 0 || max_ticks == 0) {
		return false;
	}

	/* Any re-exec on the same task or thread clears its prior boost first. */
	for (uint32_t i = 0; i < ANN_LAUNCH_BOOST_MAX_SLOTS; i++) {
		if (tbl->slots[i].active &&
		    (tbl->slots[i].tid == tid || tbl->slots[i].task_id == task_id)) {
			ann_lb_clear_slot(tbl, i, ANN_LB_CANCEL_REEXEC, out_cancels, &cancels, max_cancels);
		}
	}

	if (!tbl->enabled) {
		if (out_cancel_count != NULL) {
			*out_cancel_count = cancels;
		}
		return false;
	}
	if (thermal_blocked) {
		tbl->stats.thermal_refused++;
		if (out_cancel_count != NULL) {
			*out_cancel_count = cancels;
		}
		return false;
	}

	uint32_t target_cpu = 0;
	if (!ann_launch_boost_pick_cpu(tbl, fast_mask, allowed_mask, &target_cpu)) {
		tbl->stats.topo_refused++;
		if (out_cancel_count != NULL) {
			*out_cancel_count = cancels;
		}
		return false;
	}

	/* Reclaim expired entries first. */
	for (uint32_t i = 0; i < ANN_LAUNCH_BOOST_MAX_SLOTS; i++) {
		if (tbl->slots[i].active && now >= tbl->slots[i].deadline) {
			ann_lb_clear_slot(tbl, i, ANN_LB_CANCEL_EXPIRED, out_cancels, &cancels, max_cancels);
		}
	}

	/* Choose an empty slot, or evict the earliest-expiring slot if full. */
	uint32_t chosen = ANN_LAUNCH_BOOST_MAX_SLOTS;
	uint32_t oldest = 0;
	for (uint32_t i = 0; i < ANN_LAUNCH_BOOST_MAX_SLOTS; i++) {
		if (!tbl->slots[i].active) {
			chosen = i;
			break;
		}
		if (tbl->slots[i].deadline < tbl->slots[oldest].deadline) {
			oldest = i;
		}
	}
	if (chosen == ANN_LAUNCH_BOOST_MAX_SLOTS) {
		chosen = oldest;
		ann_lb_clear_slot(tbl, chosen, ANN_LB_CANCEL_EVICTED, out_cancels, &cancels, max_cancels);
	}

	uint64_t bounded = duration_ticks <= max_ticks ? duration_ticks : max_ticks;
	uint64_t deadline = (UINT64_MAX - now) >= bounded ? (now + bounded) : UINT64_MAX;

	tbl->slots[chosen].tid = tid;
	tbl->slots[chosen].task_id = task_id;
	tbl->slots[chosen].deadline = deadline;
	tbl->slots[chosen].target_cpu = target_cpu;
	tbl->slots[chosen].active = true;
	tbl->slots[chosen].placed = false;
	tbl->active_count++;
	tbl->stats.started++;

	if (out_cancel_count != NULL) {
		*out_cancel_count = cancels;
	}
	if (out_slot_idx != NULL) {
		*out_slot_idx = chosen;
	}
	if (out_target_cpu != NULL) {
		*out_target_cpu = target_cpu;
	}
	return true;
}

static inline bool
ann_launch_boost_is_tid_active(const struct ann_launch_boost_table *tbl, uint64_t tid, uint64_t now)
{
	if (!tbl->enabled || tid == 0) {
		return false;
	}
	for (uint32_t i = 0; i < ANN_LAUNCH_BOOST_MAX_SLOTS; i++) {
		if (tbl->slots[i].active && tbl->slots[i].tid == tid && now < tbl->slots[i].deadline) {
			return true;
		}
	}
	return false;
}

static inline bool
ann_launch_boost_any_active(const struct ann_launch_boost_table *tbl, uint64_t now)
{
	if (!tbl->enabled || tbl->active_count == 0) {
		return false;
	}
	for (uint32_t i = 0; i < ANN_LAUNCH_BOOST_MAX_SLOTS; i++) {
		if (tbl->slots[i].active && now < tbl->slots[i].deadline) {
			return true;
		}
	}
	return false;
}

#ifdef __cplusplus
}
#endif

#endif /* _ANNIBALE_LAUNCH_BOOST_H_ */
