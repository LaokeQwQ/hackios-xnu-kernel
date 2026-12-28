/*
 * Pure C11/C++17 progressive thermal step-down policy for REDMI K90 (annibale)
 * PM8550 rear flash/torch LED (bsd/dev/annibale/annibale_torch.c).
 *
 * After #59 removed the artificial 30 s torch cutoff (default torch_max_s=0),
 * sustained flashlight use requires gradual current derating before the 45 C
 * battery hard shutoff. Combines two independent thermal axes with hysteresis:
 *   - Battery temperature (annibale_battery_temperature(), always available):
 *       rise: 40 / 42 / 44 / 46 C (> 45 C matches battery_too_hot() cutoff)
 *       fall: 38 / 40 / 42 C
 *   - Rear LED thermistor pm8550_flash_therm (0x145, ANN_ADC5_FLASH_THERM,
 *     optional when pmic_adc5=2 is active; zero MMIO when pmic_adc5=0/1):
 *       rise: 48 / 52 / 56 / 60 C
 *       fall: 45 / 49 / 53 C
 *
 * Output cap is in thousandths of torch_ma (0..1000):
 *   tier 0 = 1000, tier 1 = 750, tier 2 = 500, tier 3 = 250, tier 4 = 0 (cutoff).
 *
 * Zero hardware I/O and zero locks occur here so host tests compile and verify
 * the exact same production code under ASan/UBSan.
 */
#ifndef _ANNIBALE_TORCH_THERMAL_H_
#define _ANNIBALE_TORCH_THERMAL_H_

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TORCH_THERMAL_LEVEL_MAX          1000u
#define TORCH_THERMAL_TIER_FULL          0u
#define TORCH_THERMAL_TIER_WARM          1u
#define TORCH_THERMAL_TIER_HOT           2u
#define TORCH_THERMAL_TIER_VERY_HOT      3u
#define TORCH_THERMAL_TIER_CUTOFF        4u
#define TORCH_THERMAL_TIERS              5u

#define TORCH_THERMAL_BATT_UNKNOWN_MIN_C (-200)
#define TORCH_THERMAL_BATT_MAX_VALID_C   150
#define TORCH_THERMAL_FLASH_MIN_VALID_C  (-40)
#define TORCH_THERMAL_FLASH_MAX_VALID_C  125

struct torch_thermal_state {
	uint8_t  batt_tier;
	uint8_t  flash_tier;
	uint8_t  eff_tier;
	int      batt_c;
	int      flash_c;
	bool     batt_valid;
	bool     flash_valid;
	uint32_t step_downs;
	uint32_t cutoffs;
};

static inline void
torch_thermal_init(struct torch_thermal_state *st)
{
	if (st == NULL) {
		return;
	}
	memset(st, 0, sizeof(*st));
	st->batt_c = -273;
	st->flash_c = -273;
}

static inline uint32_t
torch_thermal_tier_cap(uint8_t tier)
{
	static const uint32_t caps[TORCH_THERMAL_TIERS] = {
		1000u, /* tier 0: full */
		750u,  /* tier 1: warm */
		500u,  /* tier 2: hot */
		250u,  /* tier 3: very hot */
		0u,    /* tier 4: cutoff */
	};

	if (tier >= TORCH_THERMAL_TIERS) {
		return 0u;
	}
	return caps[tier];
}

static inline uint32_t
torch_thermal_cap_level(uint32_t wanted_level, uint8_t tier)
{
	uint32_t cap = torch_thermal_tier_cap(tier);

	if (wanted_level == 0u || cap == 0u) {
		return 0u;
	}
	if (wanted_level > TORCH_THERMAL_LEVEL_MAX) {
		wanted_level = TORCH_THERMAL_LEVEL_MAX;
	}
	return wanted_level < cap ? wanted_level : cap;
}

static inline uint8_t
torch_thermal_step_axis(uint8_t cur_tier, int temp_c, const int rise[4], const int fall[3])
{
	uint8_t high = TORCH_THERMAL_TIER_FULL;

	if (cur_tier >= TORCH_THERMAL_TIERS) {
		cur_tier = TORCH_THERMAL_TIER_CUTOFF;
	}
	for (uint8_t t = 1u; t <= TORCH_THERMAL_TIER_CUTOFF; t++) {
		if (temp_c >= rise[t - 1u]) {
			high = t;
		}
	}
	if (high >= cur_tier) {
		return high;
	}
	/* Leaving cutoff requires dropping below the cutoff threshold; then apply hysteresis. */
	if (cur_tier == TORCH_THERMAL_TIER_CUTOFF) {
		cur_tier = TORCH_THERMAL_TIER_VERY_HOT;
		if (high >= cur_tier) {
			return high;
		}
	}
	while (cur_tier > high && cur_tier > TORCH_THERMAL_TIER_FULL) {
		if (temp_c <= fall[cur_tier - 1u]) {
			cur_tier--;
		} else {
			break;
		}
	}
	return cur_tier;
}

static inline uint8_t
torch_thermal_eval(struct torch_thermal_state *st, int batt_c, bool flash_valid, int flash_c)
{
	static const int batt_rise[4]  = { 40, 42, 44, 46 };
	static const int batt_fall[3]  = { 38, 40, 42 };
	static const int flash_rise[4] = { 48, 52, 56, 60 };
	static const int flash_fall[3] = { 45, 49, 53 };

	if (st == NULL) {
		return TORCH_THERMAL_TIER_CUTOFF;
	}
	uint8_t prev_eff = st->eff_tier;

	st->batt_c = batt_c;
	st->batt_valid = (batt_c > TORCH_THERMAL_BATT_UNKNOWN_MIN_C &&
	    batt_c <= TORCH_THERMAL_BATT_MAX_VALID_C);
	if (st->batt_valid) {
		st->batt_tier = torch_thermal_step_axis(st->batt_tier, batt_c, batt_rise, batt_fall);
	} else {
		st->batt_tier = TORCH_THERMAL_TIER_FULL;
	}

	st->flash_valid = (flash_valid &&
	    flash_c >= TORCH_THERMAL_FLASH_MIN_VALID_C &&
	    flash_c <= TORCH_THERMAL_FLASH_MAX_VALID_C);
	st->flash_c = st->flash_valid ? flash_c : -273;
	if (st->flash_valid) {
		st->flash_tier = torch_thermal_step_axis(st->flash_tier, flash_c, flash_rise, flash_fall);
	} else {
		st->flash_tier = TORCH_THERMAL_TIER_FULL;
	}

	uint8_t next_eff = st->batt_tier > st->flash_tier ? st->batt_tier : st->flash_tier;
	if (next_eff >= TORCH_THERMAL_TIER_CUTOFF && prev_eff < TORCH_THERMAL_TIER_CUTOFF) {
		st->cutoffs++;
	} else if (next_eff > prev_eff && next_eff < TORCH_THERMAL_TIER_CUTOFF) {
		st->step_downs++;
	}
	st->eff_tier = next_eff;
	return next_eff;
}

#ifdef __cplusplus
}
#endif

#endif /* _ANNIBALE_TORCH_THERMAL_H_ */
