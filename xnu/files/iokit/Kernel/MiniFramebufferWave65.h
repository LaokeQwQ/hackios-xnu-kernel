/*
 * Wave-65 display stock parity helpers for K90 (pure, host-testable, FP_ARITH=0).
 * Included by MiniFramebufferFlip.inc before MiniFramebufferDim/DCS/Still.
 */
#ifndef _IOKIT_MINIFRAMEBUFFER_WAVE65_H
#define _IOKIT_MINIFRAMEBUFFER_WAVE65_H

#include <stdbool.h>
#include <stdint.h>

#define FB_W65_BL_MIN                   5u              /* qcom,mdss-dsi-bl-min-level */
#define FB_W65_BL_EYE_MIN               5u              /* K90 low-night eye-care floor */
#define FB_W65_BL_LOW_KNEE              96u             /* smooth dark-tail remap [16..96]->[5..96], >=96 identity */
#define FB_W65_BL_SDR_MAX               0x1a5eu         /* mi,max-brightness-normal (6750 -> 776.64 nits) */
#define FB_W65_BL_HBM_MAX               0x34bcu         /* K90 OTA RemapThreshold (13500 -> 1999.71 nits) */
#define FB_W65_BL_HBM_THERM_HOLD        11500u          /* OLED burn-in endurance ceiling after 10 min HBM */
#define FB_W65_HBM_ENTER_LUX_M          15000000u       /* 15,000 lux direct sunlight entry */
#define FB_W65_HBM_EXIT_LUX_M           10000000u       /* 10,000 lux exit hysteresis */
#define FB_W65_HBM_ENTER_DWELL_MS       2000ULL
#define FB_W65_HBM_EXIT_DWELL_MS        3000ULL
#define FB_W65_HBM_SUSTAIN_MAX_MS       600000ULL       /* 10 min max peak overdrive before step-down */
#define FB_W65_HBM_USER_ENTER_DBV       4500u           /* auto-HBM only when user/ALS already near bright range */
#define FB_W65_HBM_USER_EXIT_DBV        4000u           /* respect manual dim-down outdoors */
#define FB_W65_HBM_BATT_TRIP_DC         420             /* 42.0 C battery hard thermal trip */
#define FB_W65_HBM_BATT_REL_DC          395             /* 39.5 C battery thermal release */
#define FB_W65_HBM_SOC_TRIP_DC          650             /* 65.0 C SoC hard thermal trip */
#define FB_W65_HBM_SOC_REL_DC           580             /* 58.0 C SoC thermal release */

#define FB_W65_FAST_GAP_MS              25ULL           /* >= 40 FPS = active 60/120 Hz game/scroll/UI */
#define FB_W65_MOD_GAP_MS               46ULL           /* 22..40 FPS = 24/30 FPS video */
#define FB_W65_STREAK_MIN               3u              /* >= 3 consecutive fast/mod frames to promote */
#define FB_W65_IDLE_STEP1_MS            2000ULL         /* 120 -> 60 Hz after 2 s */
#define FB_W65_IDLE_STEP2_MS            5000ULL         /* 60  -> 30 Hz after 5 s */

static inline uint32_t
fb_w65_max_idle_div(uint32_t base_hz)
{
	if (base_hz >= 110u) {
		return 4u;      /* 120 -> 30 Hz */
	}
	if (base_hz >= 85u) {
		return 3u;      /* 90 -> 30 Hz */
	}
	if (base_hz >= 55u) {
		return 2u;      /* 60 -> 30 Hz */
	}
	return 1u;
}

static inline uint32_t
fb_w65_idle_ar_div(uint32_t idle_drop_en, uint32_t base_hz, uint64_t period_ns, uint64_t base_ns,
    bool panel_off_now, bool shutting_down)
{
	uint64_t ratio;

	if (idle_drop_en == 0u || panel_off_now || shutting_down || base_ns == 0ULL || period_ns <= base_ns) {
		return 1u;
	}
	if (base_hz < 60u) {
		return 1u;
	}
	ratio = (period_ns + base_ns / 2ULL) / base_ns;
	if (base_hz >= 110u) {
		if (ratio >= 4ULL) {
			return 4u;
		}
		if (ratio >= 2ULL) {
			return 2u;
		}
		return 1u;
	}
	if (base_hz >= 85u) {
		if (ratio >= 3ULL) {
			return 3u;
		}
		if (ratio >= 2ULL) {
			return 2u;
		}
		return 1u;
	}
	return ratio >= 2ULL ? 2u : 1u;
}

static inline uint32_t
fb_w65_self_idle_div(uint32_t idle_drop_en, uint32_t base_hz, uint64_t idle_active_ms,
    uint64_t idle_mod_ms, uint64_t idle_touch_ms, bool panel_off_now, bool shutting_down)
{
	uint32_t max_div = fb_w65_max_idle_div(base_hz);

	if (idle_drop_en == 0u || panel_off_now || shutting_down || max_div <= 1u) {
		return 1u;
	}
	if (idle_touch_ms < FB_W65_IDLE_STEP1_MS || idle_active_ms < FB_W65_IDLE_STEP1_MS) {
		return 1u;
	}
	if (idle_mod_ms < FB_W65_IDLE_STEP1_MS) {
		return max_div >= 2u ? 2u : 1u;
	}
	if (idle_touch_ms < FB_W65_IDLE_STEP2_MS || idle_active_ms < FB_W65_IDLE_STEP2_MS) {
		return max_div >= 2u ? 2u : 1u;
	}
	return max_div;
}

struct fb_w65_flip_tracker {
	uint64_t last_flip_ms;
	uint64_t last_active_ms;
	uint64_t last_mod_ms;
	uint32_t fast_streak;
	uint32_t mod_streak;
};

/* Classify a frame flip by cadence; returns 2=promote 120Hz, 1=promote 60Hz, 0=overlay/static (no snap). */
static inline uint32_t
fb_w65_track_flip(struct fb_w65_flip_tracker *tr, uint64_t now_ms)
{
	uint64_t dt_ms;

	if (tr == NULL) {
		return 0u;
	}
	if (tr->last_flip_ms == 0ULL || now_ms < tr->last_flip_ms) {
		tr->last_flip_ms = now_ms;
		tr->last_active_ms = now_ms;
		tr->fast_streak = 0u;
		tr->mod_streak = 0u;
		return 2u;
	}
	dt_ms = now_ms - tr->last_flip_ms;
	tr->last_flip_ms = now_ms;
	if (dt_ms <= FB_W65_FAST_GAP_MS) {
		if (tr->fast_streak < 255u) {
			tr->fast_streak++;
		}
		tr->mod_streak = 0u;
		if (tr->fast_streak >= FB_W65_STREAK_MIN) {
			tr->last_active_ms = now_ms;
			return 2u;
		}
		return 0u;
	}
	tr->fast_streak = 0u;
	if (dt_ms <= FB_W65_MOD_GAP_MS) {
		if (tr->mod_streak < 255u) {
			tr->mod_streak++;
		}
		if (tr->mod_streak >= FB_W65_STREAK_MIN) {
			tr->last_mod_ms = now_ms;
			return 1u;
		}
		return 0u;
	}
	tr->mod_streak = 0u;
	return 0u;
}

static inline uint32_t
fb_w65_low_floor_dbv(uint32_t logical_dbv, bool low_floor_en)
{
	if (logical_dbv == 0u) {
		return 0u;
	}
	if (!low_floor_en) {
		return logical_dbv < 16u ? 16u : (logical_dbv > FB_W65_BL_SDR_MAX ? FB_W65_BL_SDR_MAX : logical_dbv);
	}
	if (logical_dbv <= 16u) {
		return FB_W65_BL_EYE_MIN;
	}
	if (logical_dbv >= FB_W65_BL_LOW_KNEE) {
		return logical_dbv > FB_W65_BL_SDR_MAX ? FB_W65_BL_SDR_MAX : logical_dbv;
	}
	return FB_W65_BL_EYE_MIN +
	    ((logical_dbv - 16u) * (FB_W65_BL_LOW_KNEE - FB_W65_BL_EYE_MIN) + 40u) / 80u;
}

static inline uint8_t
fb_w65_dim_cmd_byte(bool dim_en, bool hbm_active)
{
	return (dim_en && !hbm_active) ? 0x28u : 0x20u;
}

static inline uint8_t
fb_w65_acl_cmd_byte(uint32_t acl_level)
{
	switch (acl_level) {
	case 1u:
		return 0x13u;
	case 2u:
		return 0x12u;
	case 3u:
		return 0x11u;
	default:
		return 0x10u;
	}
}

static inline uint32_t
fb_w65_vsync_cnt_for_hz(uint32_t saved_60hz_vsync, uint32_t target_hz)
{
	uint32_t cnt = saved_60hz_vsync & 0x7ffffu;
	uint32_t new_cnt = cnt;

	if (cnt < 60u || cnt > 240u) {
		return saved_60hz_vsync;
	}
	if (target_hz == 120u) {
		new_cnt = cnt / 2u;
	} else if (target_hz == 90u) {
		new_cnt = (cnt * 2u + 1u) / 3u;
	} else {
		new_cnt = cnt;
	}
	return (saved_60hz_vsync & ~0x7ffffu) | (new_cnt & 0x7ffffu);
}

/* Permit a one-frame sampling boundary, but never accept a stalled or unrelated cadence. */
static inline bool
fb_w65_refresh_matches(uint32_t frames, uint64_t elapsed_ms, uint32_t hz)
{
	if (elapsed_ms < 90u || elapsed_ms > 500u || frames == 0u) {
		return false;
	}
	uint64_t expected = (elapsed_ms * hz + 500u) / 1000u;
	return frames >= expected - 1u && frames <= expected + 1u;
}

struct fb_w65_hbm_state {
	bool     active;
	bool     therm_capped;
	uint32_t boost_dbv;
	uint64_t enter_since_ms;
	uint64_t exit_since_ms;
	uint64_t active_since_ms;
	uint32_t enter_cnt;
	uint32_t exit_cnt;
	uint32_t therm_cap_cnt;
};

struct fb_w65_outdoor {
	uint32_t mode;
	uint32_t lux_milli;
	struct fb_w65_hbm_state policy;
};

#ifdef __cplusplus
/* A negative argument leaves that setting unchanged. Serialized by bl.lock. */
extern "C" int annibale_backlight_outdoor(int mode, int lux_milli, struct fb_w65_outdoor *snapshot);
#endif

static inline uint32_t
fb_w65_hbm_lux_to_dbv(uint32_t lux_milli)
{
	if (lux_milli <= FB_W65_HBM_ENTER_LUX_M) {
		return FB_W65_BL_SDR_MAX + 1250u;
	}
	if (lux_milli >= 50000000u) {
		return FB_W65_BL_HBM_MAX;
	}
	uint64_t pos = (uint64_t)(lux_milli - FB_W65_HBM_ENTER_LUX_M);
	uint64_t start = (uint64_t)(FB_W65_BL_SDR_MAX + 1250u);
	uint64_t span = (uint64_t)FB_W65_BL_HBM_MAX - start;
	return (uint32_t)(start + (pos * span + 17500000ULL) / 35000000ULL);
}

static inline uint32_t
fb_w65_hbm_eval(struct fb_w65_hbm_state *st, uint32_t mode, uint32_t lux_milli, uint32_t user_dbv,
    int32_t batt_dc, int32_t soc_dc, bool panel_off_now, uint64_t now_ms)
{
	bool batt_valid = (batt_dc > -1000);
	bool soc_valid = (soc_dc > -1000);
	bool hot = (batt_valid && batt_dc >= FB_W65_HBM_BATT_TRIP_DC) ||
	    (soc_valid && soc_dc >= FB_W65_HBM_SOC_TRIP_DC);
	bool cooled = (!batt_valid || batt_dc <= FB_W65_HBM_BATT_REL_DC) &&
	    (!soc_valid || soc_dc <= FB_W65_HBM_SOC_REL_DC);

	if (st == NULL) {
		return 0u;
	}
	if (hot) {
		if (!st->therm_capped) {
			st->therm_capped = true;
			st->therm_cap_cnt++;
		}
	} else if (st->therm_capped && cooled) {
		st->therm_capped = false;
	}

	if (panel_off_now || mode == 0u || st->therm_capped) {
		if (st->active) {
			st->active = false;
			st->exit_cnt++;
		}
		st->boost_dbv = 0u;
		st->enter_since_ms = 0ULL;
		st->exit_since_ms = 0ULL;
		st->active_since_ms = 0ULL;
		return 0u;
	}

	if (mode == 1u) {
		uint32_t target = FB_W65_BL_HBM_MAX;
		if (!st->active) {
			st->active = true;
			st->active_since_ms = now_ms;
			st->enter_cnt++;
		}
		st->enter_since_ms = 0ULL;
		st->exit_since_ms = 0ULL;
		if (now_ms >= st->active_since_ms &&
		    (now_ms - st->active_since_ms) >= FB_W65_HBM_SUSTAIN_MAX_MS &&
		    target > FB_W65_BL_HBM_THERM_HOLD) {
			target = FB_W65_BL_HBM_THERM_HOLD;
		}
		st->boost_dbv = target;
		return target;
	}

	if (user_dbv < FB_W65_HBM_USER_EXIT_DBV) {
		if (st->active) {
			st->active = false;
			st->exit_cnt++;
		}
		st->boost_dbv = 0u;
		st->enter_since_ms = 0ULL;
		st->exit_since_ms = 0ULL;
		st->active_since_ms = 0ULL;
		return 0u;
	}

	if (!st->active) {
		st->exit_since_ms = 0ULL;
		if (lux_milli >= FB_W65_HBM_ENTER_LUX_M && user_dbv >= FB_W65_HBM_USER_ENTER_DBV) {
			if (st->enter_since_ms == 0ULL) {
				st->enter_since_ms = now_ms;
			} else if (now_ms >= st->enter_since_ms &&
			    (now_ms - st->enter_since_ms) >= FB_W65_HBM_ENTER_DWELL_MS) {
				st->active = true;
				st->active_since_ms = now_ms;
				st->enter_since_ms = 0ULL;
				st->enter_cnt++;
			}
		} else {
			st->enter_since_ms = 0ULL;
		}
		if (!st->active) {
			st->boost_dbv = 0u;
			return 0u;
		}
	} else {
		st->enter_since_ms = 0ULL;
		if (lux_milli < FB_W65_HBM_EXIT_LUX_M) {
			if (st->exit_since_ms == 0ULL) {
				st->exit_since_ms = now_ms;
			} else if (now_ms >= st->exit_since_ms &&
			    (now_ms - st->exit_since_ms) >= FB_W65_HBM_EXIT_DWELL_MS) {
				st->active = false;
				st->exit_since_ms = 0ULL;
				st->active_since_ms = 0ULL;
				st->boost_dbv = 0u;
				st->exit_cnt++;
				return 0u;
			}
		} else {
			st->exit_since_ms = 0ULL;
		}
	}

	uint32_t target = fb_w65_hbm_lux_to_dbv(lux_milli);
	if (now_ms >= st->active_since_ms &&
	    (now_ms - st->active_since_ms) >= FB_W65_HBM_SUSTAIN_MAX_MS &&
	    target > FB_W65_BL_HBM_THERM_HOLD) {
		target = FB_W65_BL_HBM_THERM_HOLD;
	}
	st->boost_dbv = target;
	return target;
}

#endif /* _IOKIT_MINIFRAMEBUFFER_WAVE65_H */
