/* SPDX-License-Identifier: MIT */
/*
 * annibale_cpufreq_w73.h -- Wave-73 pure-integer (FP_ARITH=0) frame-paced
 * 30/60/90/120 FPS gaming headroom governor, 20 ms instant spike release,
 * and thermal DDR peak release.
 *
 * Adapted from GIT-LINCC/nx789j-hakios-ios26 hakios_dada_cpu.c for
 * Redmi K90 (annibale, SM8750).
 */
#ifndef _BSD_DEV_ANNIBALE_CPUFREQ_W73_H_
#define _BSD_DEV_ANNIBALE_CPUFREQ_W73_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ANN_GP_W73_SPARE_STEP_US      500000u  /* 500 ms steady headroom per -1 OPP glide */
#define ANN_GP_W73_FAST_BUSY          880u     /* 20 ms instant release threshold on busy spike */
#define ANN_GP_W73_FAST_EMA           820u     /* 20 ms instant release threshold on EMA saturation */
#define ANN_GP_W73_DDR_COOL_DC        425      /* relax peak DDR at >=42.5 C unless burst */
#define ANN_GP_W73_DDR_BURST_DC       435      /* keep peak DDR for active bursts up to 43.5 C */
#define ANN_GP_W73_CPU_WARM_DC        415      /* demand-scale CPU feed floor at >=41.5 C or paced */
#define ANN_GP_W73_CPU_HEADROOM_PCT   135ull   /* +35% headroom above smoothed CPU demand */
#define ANN_GP_W73_PERF_MIN_FLOOR     1555200ull
#define ANN_GP_W73_PRIME_MIN_FLOOR    1785600ull

struct ann_game_pace_state_w73 {
	uint32_t cap_idx;     /* 0 = unthrottled; else active GPU OPP ceiling index */
	uint32_t spare_us;    /* accumulated steady-headroom window (0..500000 us) */
	uint8_t  fps_band;    /* 0 = none, 30, 60, 90, or 120 */
	uint8_t  pad[3];
};

static inline uint8_t
ann_game_pace_detect_band_w73(uint64_t elapsed_us, uint64_t frames, bool was_capped, uint8_t prev_band)
{
	if (elapsed_us == 0ull || elapsed_us > 750000ull || frames == 0ull || frames > 120ull) {
		return 0u;
	}
	uint64_t fps_x10 = (frames * 10000000ull) / elapsed_us;
	if (was_capped && prev_band == 120u) {
		if (fps_x10 >= 1120ull && fps_x10 <= 1280ull) return 120u;
	} else if (fps_x10 >= 1160ull && fps_x10 <= 1280ull) {
		return 120u;
	}
	if (was_capped && prev_band == 90u) {
		if (fps_x10 >= 840ull && fps_x10 <= 960ull) return 90u;
	} else if (fps_x10 >= 870ull && fps_x10 <= 950ull) {
		return 90u;
	}
	if (was_capped && prev_band == 60u) {
		if (fps_x10 >= 540ull && fps_x10 <= 660ull) return 60u;
	} else if (fps_x10 >= 570ull && fps_x10 <= 650ull) {
		return 60u;
	}
	if (was_capped && prev_band == 30u) {
		if (fps_x10 >= 265ull && fps_x10 <= 335ull) return 30u;
	} else if (fps_x10 >= 280ull && fps_x10 <= 330ull) {
		return 30u;
	}
	return 0u;
}

static inline bool
ann_game_pace_fast_release_w73(struct ann_game_pace_state_w73 *st, bool gpu_burst_active,
    uint32_t gpu_busy, uint32_t gpu_ema)
{
	if (st == NULL || st->cap_idx == 0u) {
		return false;
	}
	if (gpu_burst_active || gpu_busy >= ANN_GP_W73_FAST_BUSY || gpu_ema >= ANN_GP_W73_FAST_EMA) {
		st->cap_idx = 0u;
		st->spare_us = 0u;
		st->fps_band = 0u;
		return true;
	}
	return false;
}

static inline uint32_t
ann_game_pace_update_w73(struct ann_game_pace_state_w73 *st, bool enabled, bool gpu_burst_active,
    bool slow_120, uint64_t elapsed_us, uint64_t frames, uint64_t wait_us,
    uint32_t gpu_ema, uint32_t gpu_busy, uint32_t gpu_low, uint32_t gpu_cap,
    bool *released_out)
{
	if (released_out != NULL) {
		*released_out = false;
	}
	if (st == NULL) {
		return 0u;
	}
	bool had_cap = (st->cap_idx != 0u);
	if (!enabled || gpu_burst_active || gpu_ema >= 840u || gpu_busy >= 900u || gpu_cap <= gpu_low) {
		st->cap_idx = 0u;
		st->spare_us = 0u;
		st->fps_band = 0u;
		if (had_cap && released_out != NULL) {
			*released_out = true;
		}
		return 0u;
	}
	uint8_t band = ann_game_pace_detect_band_w73(elapsed_us, frames, had_cap, st->fps_band);
	if (band == 0u || (band == 120u && slow_120)) {
		st->cap_idx = 0u;
		st->spare_us = 0u;
		st->fps_band = 0u;
		if (had_cap && released_out != NULL) {
			*released_out = true;
		}
		return 0u;
	}
	if (had_cap && st->fps_band != 0u && band > st->fps_band) {
		st->cap_idx = 0u;
		st->spare_us = 0u;
		st->fps_band = 0u;
		if (released_out != NULL) {
			*released_out = true;
		}
		return 0u;
	}

	uint32_t floor_idx, start_idx, ema_dn, ema_up;
	uint64_t wait_enter, wait_hold;
	if (band == 120u) {
		floor_idx = 10u; start_idx = 11u;
		wait_enter = 3800ull; wait_hold = 4400ull;
		ema_dn = 680u; ema_up = 760u;
	} else if (band == 90u) {
		floor_idx = 9u; start_idx = 11u;
		wait_enter = 5000ull; wait_hold = 5800ull;
		ema_dn = 660u; ema_up = 760u;
	} else if (band == 60u) {
		floor_idx = 8u; start_idx = 10u;
		wait_enter = 6500ull; wait_hold = 7800ull;
		ema_dn = 650u; ema_up = 760u;
	} else {
		floor_idx = 6u; start_idx = 9u;
		wait_enter = 9500ull; wait_hold = 12000ull;
		ema_dn = 600u; ema_up = 720u;
	}
	if (floor_idx < gpu_low) {
		floor_idx = gpu_low;
	}
	if (floor_idx >= gpu_cap) {
		st->cap_idx = 0u;
		st->spare_us = 0u;
		st->fps_band = 0u;
		return 0u;
	}

	if (!had_cap) {
		if (gpu_ema >= ema_dn || wait_us > frames * wait_enter) {
			st->spare_us = 0u;
			st->fps_band = 0u;
			return 0u;
		}
		uint32_t init_cap = (start_idx < gpu_cap) ? start_idx : (gpu_cap - 1u);
		if (init_cap < floor_idx) {
			init_cap = floor_idx;
		}
		st->cap_idx = init_cap;
		st->spare_us = 0u;
		st->fps_band = band;
		return st->cap_idx;
	}

	if (st->cap_idx > gpu_cap) {
		st->cap_idx = gpu_cap;
	}
	st->fps_band = band;

	if (gpu_ema >= ema_up || gpu_busy >= 840u || wait_us > frames * wait_hold) {
		st->spare_us = 0u;
		if (released_out != NULL) {
			*released_out = true;
		}
		if (st->cap_idx + 1u >= gpu_cap) {
			st->cap_idx = 0u;
			st->fps_band = 0u;
			return 0u;
		}
		st->cap_idx++;
		return st->cap_idx;
	}

	if (gpu_ema < ema_dn && wait_us <= frames * wait_enter) {
		uint32_t add = (elapsed_us > ANN_GP_W73_SPARE_STEP_US)
		    ? ANN_GP_W73_SPARE_STEP_US : (uint32_t)elapsed_us;
		uint32_t next_spare = st->spare_us + add;
		if (next_spare >= ANN_GP_W73_SPARE_STEP_US) {
			if (st->cap_idx > floor_idx) {
				st->cap_idx--;
				st->spare_us = 0u;
			} else {
				st->spare_us = ANN_GP_W73_SPARE_STEP_US;
			}
		} else {
			st->spare_us = next_spare;
		}
		return st->cap_idx;
	}

	st->spare_us = 0u;
	return st->cap_idx;
}

static inline uint32_t
ann_ddr_target_mhz_w73(uint32_t base_mhz, bool enabled, int profile, bool panel_dark,
    bool gpu_burst_active, uint32_t game_pace_cap, uint32_t gpu_ema, int32_t batt_dc,
    uint32_t active_mhz, bool *saved_out)
{
	if (saved_out != NULL) {
		*saved_out = false;
	}
	if (!enabled || panel_dark || profile == 2 || base_mhz <= active_mhz) {
		return base_mhz;
	}
	bool valid_batt = (batt_dc > -2000 && batt_dc <= 1000);
	if (gpu_burst_active && (!valid_batt || batt_dc < ANN_GP_W73_DDR_BURST_DC)) {
		return base_mhz;
	}
	if (game_pace_cap == 0u && gpu_ema >= 600u && (!valid_batt || batt_dc < ANN_GP_W73_DDR_COOL_DC)) {
		return base_mhz;
	}
	if (saved_out != NULL) {
		*saved_out = true;
	}
	return active_mhz;
}

static inline uint64_t
ann_cpu_burst_floor_khz_w73(uint64_t base_floor_khz, bool enabled, int profile, uint32_t domain,
    uint32_t demand_khz, bool panel_dark, bool gpu_burst_active, uint32_t game_pace_cap,
    int32_t batt_dc, bool *saved_out)
{
	if (saved_out != NULL) {
		*saved_out = false;
	}
	if (!enabled || panel_dark || profile == 2 || base_floor_khz == 0ull || gpu_burst_active ||
	    domain > 1u) {
		return base_floor_khz;
	}
	bool warm = (batt_dc >= ANN_GP_W73_CPU_WARM_DC && batt_dc <= 1000);
	if (game_pace_cap == 0u && !warm) {
		return base_floor_khz;
	}
	uint64_t min_floor = (domain == 1u) ? ANN_GP_W73_PRIME_MIN_FLOOR : ANN_GP_W73_PERF_MIN_FLOOR;
	uint64_t dem_headroom = ((uint64_t)demand_khz * ANN_GP_W73_CPU_HEADROOM_PCT) / 100ull;
	uint64_t paced = (dem_headroom > min_floor) ? dem_headroom : min_floor;
	if (paced < base_floor_khz) {
		if (saved_out != NULL) {
			*saved_out = true;
		}
		return paced;
	}
	return base_floor_khz;
}

#ifdef __cplusplus
}
#endif

#endif /* _BSD_DEV_ANNIBALE_CPUFREQ_W73_H_ */
