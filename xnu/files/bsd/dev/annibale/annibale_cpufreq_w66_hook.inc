/* SPDX-License-Identifier: MIT */
/* Battery protection for annibale_cpufreq.c. State belongs to the governor thread. */
#include "annibale_cpufreq_w66.h"
#include "annibale_cpufreq_w73.h"

static uint32_t cpufreq_profile = 1u;           /* 0=eco, 1=balanced, 2=gaming */
static uint32_t cpufreq_thermal_w66 = 1u;
static struct ann_therm_smooth_state_w66 w66_therm_st;
static uint32_t w66_therm_tier;
static uint32_t w66_slew_steps;
static uint64_t w66_last_eval_abs;
static bool w66_sampled;

static void
cpufreq_w66_reset(void)
{
	w66_therm_st = (struct ann_therm_smooth_state_w66){ 0 };
	w66_therm_tier = 0;
	w66_sampled = false;
}

/*
 * One battery sample and one timebase for both domains. Advance each domain's
 * own slew slot exactly once per sample, never per wake or per cap lookup.
 * A long sleep does not supply extra confirmations or catch-up steps.
 */
static void
cpufreq_w66_update(int batt_c, uint64_t now)
{
	if (!cpufreq_thermal_w66) {
		cpufreq_w66_reset();
		return;
	}
	/* Unknown is not cool. Keep the last limits but break confirmation.
	 * The legacy hot latch enforces index 0 immediately, including hysteresis.
	 * Rebase a backwards clock without spending another 500 ms step. */
	bool rewind = w66_sampled && now < w66_last_eval_abs;
	if (rewind) {
		w66_last_eval_abs = now;
	}
	if (rewind || batt_c <= -100 || batt_thermal_state >= 2) {
		w66_therm_st.up_streak = 0;
		w66_therm_st.pending_tier = 0;
		return;
	}
	uint64_t step_abs, uptime_ns;
	nanoseconds_to_absolutetime(500ULL * NSEC_PER_MSEC, &step_abs);
	if (w66_sampled && now - w66_last_eval_abs < step_abs) {
		return;
	}
	w66_last_eval_abs = now;
	w66_sampled = true;
	absolutetime_to_nanoseconds(now, &uptime_ns);
	int profile = (int)cpufreq_profile;
	w66_therm_tier = ann_batt_therm_tier_w66(&w66_therm_st, true, profile,
	    batt_c * 10, (uint32_t)(uptime_ns / NSEC_PER_SEC), w66_therm_tier);
	struct ann_therm_caps_w66 caps;
	ann_batt_therm_caps_w66(w66_therm_tier, profile, false, &caps);
	for (uint32_t d = 0; d < PERF_DOMAINS; d++) {
		const __typeof__(perf_domain[0]) *pd = &perf_domain[d];
		if (!pd->ours || !pd->known || !pd->count) {
			continue;
		}
		uint32_t max_khz = d == 1 ? caps.prime_max_khz : caps.perf_max_khz;
		uint32_t goal = ann_khz_to_cap_lvl_w66(max_khz, pd->count, pd->khz, pd->ceiling);
		uint32_t *slot = d == 1 ? &w66_therm_st.slew_p1_lvl : &w66_therm_st.slew_p0_lvl;
		uint32_t before = *slot;
		(void)ann_therm_cap_slew_w66(slot, w66_therm_tier != 0, goal, w66_therm_tier >= 6, 0, pd->ceiling, NULL);
		if (*slot != before) {
			os_atomic_inc(&w66_slew_steps, relaxed);
		}
	}
}

static uint32_t
cpufreq_w66_refine_batt_cap(uint32_t d, uint32_t legacy_cap)
{
	uint32_t slot = d == 1 ? w66_therm_st.slew_p1_lvl : w66_therm_st.slew_p0_lvl;
	return slot ? MIN(legacy_cap, slot - 1u) : legacy_cap;
}

static bool w73_ddr_hot;

/* User controls and telemetry. No synchronized GPU/frame sample or
 * background placement policy is available to enable these two controls. */
static uint32_t cpufreq_game_pace;
static uint32_t cpufreq_bg_prime_iso;
static struct ann_game_pace_state_w73 w73_pace_st;
static uint32_t w73_ddr_saves;

/* Keep the existing thermal trim, but never infer spare bandwidth from
 * absent GPU headroom samples. 3187 is the K90's DDR/806 MHz LLCC pair. */
#define W73_DDR_THERMAL_MHZ 3187u
static uint32_t
cpufreq_w73_ddr_mhz(uint32_t base_mhz)
{
	if (!w73_ddr_hot || cpufreq_profile == 2u || base_mhz <= W73_DDR_THERMAL_MHZ) {
		return base_mhz;
	}
	os_atomic_inc(&w73_ddr_saves, relaxed);
	return W73_DDR_THERMAL_MHZ;
}

SYSCTL_INT(_kern_annibale, OID_AUTO, cpufreq_profile, CTLFLAG_RW | CTLFLAG_LOCKED,
    &cpufreq_profile, 0, "Performance profile: 0=eco, 1=balanced, 2=gaming");
SYSCTL_INT(_kern_annibale, OID_AUTO, cpufreq_thermal_w66, CTLFLAG_RW | CTLFLAG_LOCKED,
    &cpufreq_thermal_w66, 0, "Enable Wave-66 6-tier smooth battery thermal envelope & +/-1 OPP slew");
SYSCTL_INT(_kern_annibale, OID_AUTO, cpufreq_game_pace, CTLFLAG_RD | CTLFLAG_LOCKED,
    &cpufreq_game_pace, 0, "Game pacing unavailable without synchronized GPU/frame samples");
SYSCTL_INT(_kern_annibale, OID_AUTO, cpufreq_bg_prime_iso, CTLFLAG_RD | CTLFLAG_LOCKED,
    &cpufreq_bg_prime_iso, 0, "Background Prime isolation unavailable without a placement policy");

static int
cpufreq_w66_stats_sysctl SYSCTL_HANDLER_ARGS
{
	(void)oidp;
	(void)arg1;
	(void)arg2;
	uint32_t tier = batt_thermal_state >= 2 && cpufreq_thermal_w66 ?
	    ANN_THERM_W66_MAX_TIER : w66_therm_tier;
	char buf[192];
	int n = snprintf(buf, sizeof(buf),
	    "profile=%u w66=%u tier=%u ios_lvl=%u slew_steps=%u w73=%u band=%u pace_cap=%u ddr_saves=%u bg_iso=%u",
	    cpufreq_profile, cpufreq_thermal_w66, tier,
	    ann_batt_therm_ios_lvl_w66(tier), os_atomic_load(&w66_slew_steps, relaxed),
	    cpufreq_game_pace, (unsigned)w73_pace_st.fps_band, w73_pace_st.cap_idx,
	    os_atomic_load(&w73_ddr_saves, relaxed), cpufreq_bg_prime_iso);
	if (n < 0) {
		return EINVAL;
	}
	return SYSCTL_OUT(req, buf, MIN((size_t)n + 1u, sizeof(buf)));
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, cpufreq_w66_stats,
    CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, cpufreq_w66_stats_sysctl, "A",
    "Wave-66 thermal slew & Wave-73 game pacing telemetry");
