/* SPDX-License-Identifier: MIT */
/*
 * annibale_cpufreq_w66.h -- Wave-66/Wave-69 pure-integer (FP_ARITH=0)
 * 6-tier smooth battery thermal envelope (T1..T6), 500 ms +/-1 OPP slew
 * glider, dark-screen CPU cap, and background Prime-core isolation.
 *
 * Adapted from GIT-LINCC/nx789j-hakios-ios26 hakios_dada_cpu.c &
 * hakios_cpu_idle.c for Redmi K90 (annibale, SM8750).
 */
#ifndef _BSD_DEV_ANNIBALE_CPUFREQ_W66_H_
#define _BSD_DEV_ANNIBALE_CPUFREQ_W66_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ANN_THERM_W66_MAX_TIER          6u
#define ANN_THERM_W66_CONFIRM           2u      /* 2 consecutive 500 ms samples for T1..T5 step-up */
#define ANN_THERM_W66_BOOT_WINDOW_S     45u     /* Suppress mild T1/T2 pre-trim during warm cold boot */
#define ANN_DARK_CAP_PERF_KHZ_W66       1785600u
#define ANN_DARK_CAP_PRIME_KHZ_W66      1958400u
#define ANN_DARK_P2_SETTLE_TICKS_W66    25u

/* Wave-66/69 background Prime isolation priority bounds */
#define ANN_BG_PRIME_ISO_MAX_PRI_W66        20
#define ANN_BG_PRIME_ISO_ACTIVE_MAX_PRI_W69 10

struct ann_therm_caps_w66 {
	uint32_t perf_max_khz;
	uint32_t prime_max_khz;
	uint32_t gpu_max_idx;
	uint32_t touch_cap;
};

struct ann_therm_smooth_state_w66 {
	uint8_t  up_streak;
	uint8_t  pending_tier;
	uint32_t slew_p0_lvl;   /* 0 = unthrottled; else active slewed level + 1 */
	uint32_t slew_p1_lvl;   /* 0 = unthrottled; else active slewed level + 1 */
	uint32_t slew_gpu_idx;  /* 0 = unthrottled; else active slewed GPU idx */
};

static inline uint32_t
ann_batt_therm_tier_w66(struct ann_therm_smooth_state_w66 *st, bool enabled, int profile,
    int32_t batt_dc, uint32_t uptime_s, uint32_t prev_tier)
{
	if (!enabled || batt_dc <= -2000 || batt_dc > 1000) {
		if (st != NULL) {
			st->up_streak = 0u;
			st->pending_tier = 0u;
		}
		return 0u;
	}
	if (prev_tier > ANN_THERM_W66_MAX_TIER) {
		prev_tier = ANN_THERM_W66_MAX_TIER;
	}
	int32_t up[6];
	if (profile == 2) {
		up[0] = 418; up[1] = 430; up[2] = 440; up[3] = 448; up[4] = 454; up[5] = 460;
	} else {
		up[0] = 400; up[1] = 412; up[2] = 424; up[3] = 434; up[4] = 444; up[5] = 455;
	}

	uint32_t target = prev_tier;
	for (uint32_t t = ANN_THERM_W66_MAX_TIER; t >= 1u; t--) {
		if (batt_dc >= up[t - 1u]) {
			if (t > target) {
				target = t;
			}
			break;
		}
	}
	while (target > 0u) {
		int32_t hyst = (target == ANN_THERM_W66_MAX_TIER) ? 20 : 15;
		if (batt_dc <= up[target - 1u] - hyst) {
			target--;
		} else {
			break;
		}
	}
	if (uptime_s < ANN_THERM_W66_BOOT_WINDOW_S && prev_tier == 0u && target <= 2u) {
		target = 0u;
	}
	if (target > prev_tier && target < ANN_THERM_W66_MAX_TIER && st != NULL) {
		if (st->pending_tier == (uint8_t)target) {
			if (st->up_streak < 255u) {
				st->up_streak++;
			}
		} else {
			st->pending_tier = (uint8_t)target;
			st->up_streak = 1u;
		}
		if (st->up_streak < ANN_THERM_W66_CONFIRM) {
			return prev_tier;
		}
		st->up_streak = 0u;
		st->pending_tier = 0u;
		return target;
	}
	if (st != NULL) {
		st->up_streak = 0u;
		st->pending_tier = 0u;
	}
	return target;
}

static inline uint32_t
ann_batt_therm_ios_lvl_w66(uint32_t tier)
{
	if (tier >= 6u) {
		return 3u;
	}
	if (tier >= 4u) {
		return 2u;
	}
	if (tier >= 2u) {
		return 1u;
	}
	return 0u;
}

static inline void
ann_batt_therm_caps_w66(uint32_t tier, int profile, bool gpu_sustained,
    struct ann_therm_caps_w66 *out)
{
	bool high_headroom = (profile == 2);
	bool game_bias = high_headroom || gpu_sustained;

	out->perf_max_khz = 0u;
	out->prime_max_khz = 0u;
	out->gpu_max_idx = 0u;
	out->touch_cap = 0u;
	if (tier == 0u) {
		return;
	}
	if (tier == 1u) {
		out->perf_max_khz = high_headroom ? 2880000u : 2745600u;
		out->prime_max_khz = high_headroom ? 3283200u : 3072000u;
		out->gpu_max_idx = game_bias ? 13u : 12u;
		out->touch_cap = 0u;
	} else if (tier == 2u) {
		out->perf_max_khz = high_headroom ? 2745600u : 2572800u;
		out->prime_max_khz = high_headroom ? 3072000u : 2880000u;
		out->gpu_max_idx = game_bias ? 11u : 10u;
		out->touch_cap = 1u;
	} else if (tier == 3u) {
		out->perf_max_khz = high_headroom ? 2572800u : 2400000u;
		out->prime_max_khz = high_headroom ? 2880000u : 2668800u;
		out->gpu_max_idx = 10u;
		out->touch_cap = 1u;
	} else if (tier == 4u) {
		out->perf_max_khz = high_headroom ? 2400000u : 2227200u;
		out->prime_max_khz = high_headroom ? 2668800u : 2476800u;
		out->gpu_max_idx = 9u;
		out->touch_cap = 2u;
	} else if (tier == 5u) {
		out->perf_max_khz = high_headroom ? 2227200u : 1996800u;
		out->prime_max_khz = high_headroom ? 2476800u : 2246400u;
		out->gpu_max_idx = high_headroom ? 8u : 7u;
		out->touch_cap = 2u;
	} else {
		out->perf_max_khz = 1363200u;
		out->prime_max_khz = 1478400u;
		out->gpu_max_idx = 5u;
		out->touch_cap = 3u;
	}
}

/*
 * 500 ms +/-1 OPP slew glider eliminating sudden -25..-30% thermal cliff drops.
 * T6 emergency bypasses slew and commits immediately.
 */
static inline uint32_t
ann_therm_cap_slew_w66(uint32_t *state_p1, bool target_active, uint32_t target_lvl,
    bool emergency, uint32_t min_lvl, uint32_t unthrottled_max, bool *stepped)
{
	if (stepped != NULL) {
		*stepped = false;
	}
	if (unthrottled_max < min_lvl) {
		unthrottled_max = min_lvl;
	}
	uint32_t goal = target_active ? target_lvl : unthrottled_max;
	if (goal < min_lvl) {
		goal = min_lvl;
	}
	if (goal > unthrottled_max) {
		goal = unthrottled_max;
	}
	if (state_p1 == NULL) {
		return goal;
	}
	uint32_t cur_enc = *state_p1;
	if (cur_enc == 0u && goal >= unthrottled_max) {
		return unthrottled_max;
	}
	uint32_t cur = (cur_enc == 0u) ? unthrottled_max : (cur_enc - 1u);
	if (cur > unthrottled_max) {
		cur = unthrottled_max;
	}
	if (cur < min_lvl) {
		cur = min_lvl;
	}
	uint32_t next;
	if (emergency) {
		next = goal;
	} else if (goal < cur) {
		next = (cur > goal + 1u) ? (cur - 1u) : goal;
		if (next != goal && stepped != NULL) {
			*stepped = true;
		}
	} else if (goal > cur) {
		next = (cur + 1u < goal) ? (cur + 1u) : goal;
		if (next != goal && stepped != NULL) {
			*stepped = true;
		}
	} else {
		next = cur;
	}
	if (next >= unthrottled_max && goal >= unthrottled_max) {
		*state_p1 = 0u;
		return unthrottled_max;
	}
	*state_p1 = next + 1u;
	return next;
}

static inline uint32_t
ann_khz_to_cap_lvl_w66(uint32_t max_khz, uint32_t levels, const uint32_t *khz, uint32_t ceiling)
{
	if (max_khz == 0u || khz == NULL || levels == 0u) {
		return ceiling;
	}
	uint32_t hi = (ceiling < levels) ? ceiling : (levels - 1u);
	uint32_t best = 0u;
	for (uint32_t i = 0u; i <= hi; i++) {
		if (khz[i] <= max_khz) {
			best = i;
		} else {
			break;
		}
	}
	return best;
}

static inline uint32_t
ann_cpu_dark_cap_lvl_w66(bool enabled, int profile, uint32_t domain, bool panel_dark,
    uint32_t dark_ticks, uint32_t cur_cap, uint32_t levels, const uint32_t *khz)
{
	if (!enabled || !panel_dark || domain > 1u || khz == NULL || levels == 0u) {
		return cur_cap;
	}
	if (profile == 2 && dark_ticks < ANN_DARK_P2_SETTLE_TICKS_W66) {
		return cur_cap;
	}
	uint32_t lim_khz = (domain == 1u) ? ANN_DARK_CAP_PRIME_KHZ_W66 : ANN_DARK_CAP_PERF_KHZ_W66;
	uint32_t capped = ann_khz_to_cap_lvl_w66(lim_khz, levels, khz, cur_cap);
	return (capped < cur_cap) ? capped : cur_cap;
}

/* Wave-66/69 background Prime-core isolation helper */
static inline int
ann_w69_bg_prime_iso_max_pri(bool dark, bool active_burst)
{
	return (!dark && active_burst) ? ANN_BG_PRIME_ISO_ACTIVE_MAX_PRI_W69
	                               : ANN_BG_PRIME_ISO_MAX_PRI_W66;
}

static inline bool
ann_w69_should_isolate_bg_from_prime(int pri, bool bg_iso_en, bool dark, bool active_burst)
{
	if (!bg_iso_en) {
		return false;
	}
	return pri <= ann_w69_bg_prime_iso_max_pri(dark, active_burst);
}

#ifdef __cplusplus
}
#endif

#endif /* _BSD_DEV_ANNIBALE_CPUFREQ_W66_H_ */
