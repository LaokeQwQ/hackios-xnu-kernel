/* State for the optional in-compositor performance overlay. */
#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "MiniFramebufferMirror.h"

#define FB_OVERLAY_WIDTH        440u
#define FB_OVERLAY_HEIGHT       180u
#define FB_OVERLAY_COMPACT_HEIGHT 36u
#define FB_OVERLAY_FRAMES       48u
#define FB_OVERLAY_WORK_FRAMES  120u
#define FB_OVERLAY_SWAP_SLOTS   16u
#define FB_OVERLAY_MAX_CPUS     16u

#define FB_OVERLAY_MODE_OFF     0u
#define FB_OVERLAY_MODE_FULL    1u
#define FB_OVERLAY_MODE_COMPACT 2u
#define FB_OVERLAY_MODE_USAGE   3u

#define FB_OVERLAY_FPS          (1u << 0)
#define FB_OVERLAY_TIMING       (1u << 1)
#define FB_OVERLAY_CPU          (1u << 2)
#define FB_OVERLAY_GPU          (1u << 3)
#define FB_OVERLAY_MEMORY       (1u << 4)
#define FB_OVERLAY_TEMP         (1u << 5)
#define FB_OVERLAY_POWER        (1u << 6)
#define FB_OVERLAY_CHARGE       (1u << 7)
#define FB_OVERLAY_ALL          255u
#define FB_OVERLAY_STRIP        (FB_OVERLAY_FPS | FB_OVERLAY_TEMP | FB_OVERLAY_POWER | FB_OVERLAY_CHARGE)

#define FB_OVERLAY_ORIENTATION_PORTRAIT         1u
#define FB_OVERLAY_ORIENTATION_LANDSCAPE_RIGHT  3u
#define FB_OVERLAY_ORIENTATION_LANDSCAPE_LEFT   4u

#define FB_OVERLAY_ROTATE_NONE  0u
#define FB_OVERLAY_ROTATE_CCW   1u
#define FB_OVERLAY_ROTATE_CW    2u

#define FB_OVERLAY_FRAME_MAX_US         999999u
#define FB_OVERLAY_AVG_WINDOW_US        500000u
#define FB_OVERLAY_JANK_WINDOW_US       1000000u
#define FB_OVERLAY_STREAM_PAUSE_US      250000u
#define FB_OVERLAY_SAMPLE_MS            125u
#define FB_OVERLAY_DEFAULT_HZ           120u
#define FB_OVERLAY_DEFAULT_BUDGET_US    8333u

/* Must match ANNIBALE_SLEEP_HUD_* in bsd/sys/annibale_rest.h and annibale_rest_hud.h. */
#define FB_OVERLAY_SLP_FLAG_SUPPORTED   (1u << 0)
#define FB_OVERLAY_SLP_FLAG_LAST_VALID  (1u << 1)
#define FB_OVERLAY_SLP_FLAG_AOSD        (1u << 2)
#define FB_OVERLAY_SLP_FLAG_SS3         (1u << 3)
#define FB_OVERLAY_SLP_MIN_DARK_MS      3000u

/* Exact 32-byte ABI mirror of struct annibale_sleep_hud in bsd/sys/annibale_rest.h. */
struct fb_overlay_sleep_raw {
	uint32_t size;
	uint32_t sessions;
	uint32_t last_dark_ms;
	uint32_t last_slept_ms;
	uint32_t last_aosd_entries;
	uint32_t flags;
	uint64_t total_slept_ms;
};

#if defined(__cplusplus)
static_assert(sizeof(struct fb_overlay_sleep_raw) == 32, "fb_overlay_sleep_raw must be 32 bytes");
static_assert(__builtin_offsetof(struct fb_overlay_sleep_raw, sessions) == 4, "sessions offset");
static_assert(__builtin_offsetof(struct fb_overlay_sleep_raw, last_dark_ms) == 8, "last_dark_ms offset");
static_assert(__builtin_offsetof(struct fb_overlay_sleep_raw, last_slept_ms) == 12, "last_slept_ms offset");
static_assert(__builtin_offsetof(struct fb_overlay_sleep_raw, last_aosd_entries) == 16, "last_aosd_entries offset");
static_assert(__builtin_offsetof(struct fb_overlay_sleep_raw, flags) == 20, "flags offset");
static_assert(__builtin_offsetof(struct fb_overlay_sleep_raw, total_slept_ms) == 24, "total_slept_ms offset");
#else
_Static_assert(sizeof(struct fb_overlay_sleep_raw) == 32, "fb_overlay_sleep_raw must be 32 bytes");
_Static_assert(__builtin_offsetof(struct fb_overlay_sleep_raw, sessions) == 4, "sessions offset");
_Static_assert(__builtin_offsetof(struct fb_overlay_sleep_raw, last_dark_ms) == 8, "last_dark_ms offset");
_Static_assert(__builtin_offsetof(struct fb_overlay_sleep_raw, last_slept_ms) == 12, "last_slept_ms offset");
_Static_assert(__builtin_offsetof(struct fb_overlay_sleep_raw, last_aosd_entries) == 16, "last_aosd_entries offset");
_Static_assert(__builtin_offsetof(struct fb_overlay_sleep_raw, flags) == 20, "flags offset");
_Static_assert(__builtin_offsetof(struct fb_overlay_sleep_raw, total_slept_ms) == 24, "total_slept_ms offset");
#endif

enum fb_overlay_sleep_source {
	FB_OVERLAY_SLP_SRC_NONE = 0,
	FB_OVERLAY_SLP_SRC_AOSD = 1,
	FB_OVERLAY_SLP_SRC_SS3  = 2,
};

struct fb_overlay_sleep_view {
	bool     supported;
	bool     valid;
	uint8_t  source;                /* enum fb_overlay_sleep_source */
	uint8_t  pct;                   /* 0..100 */
	uint32_t last_dark_ms;
	uint32_t last_slept_ms;
	uint32_t sessions;
};

static inline void
fb_overlay_sleep_eval(const struct fb_overlay_sleep_raw *raw, struct fb_overlay_sleep_view *out)
{
	memset(out, 0, sizeof(*out));
	if (raw == NULL || raw->size != sizeof(*raw) ||
	    (raw->flags & FB_OVERLAY_SLP_FLAG_SUPPORTED) == 0u) {
		return;
	}
	out->supported = true;
	out->sessions = raw->sessions;
	if ((raw->flags & FB_OVERLAY_SLP_FLAG_LAST_VALID) == 0u ||
	    raw->sessions == 0u || raw->last_dark_ms < FB_OVERLAY_SLP_MIN_DARK_MS) {
		return;
	}
	uint32_t slept = raw->last_slept_ms > raw->last_dark_ms ? raw->last_dark_ms : raw->last_slept_ms;
	uint64_t pct = ((uint64_t)slept * 100ull + (uint64_t)(raw->last_dark_ms / 2u)) / raw->last_dark_ms;

	out->valid = true;
	out->last_dark_ms = raw->last_dark_ms;
	out->last_slept_ms = slept;
	out->pct = pct > 100ull ? 100u : (uint8_t)pct;
	if ((raw->flags & FB_OVERLAY_SLP_FLAG_AOSD) != 0u) {
		out->source = FB_OVERLAY_SLP_SRC_AOSD;
	} else if ((raw->flags & FB_OVERLAY_SLP_FLAG_SS3) != 0u) {
		out->source = FB_OVERLAY_SLP_SRC_SS3;
	} else {
		out->source = FB_OVERLAY_SLP_SRC_NONE;
	}
}

#define FB_OVERLAY_PWR_STALE_EXT_US     15000000ull
#define FB_OVERLAY_PWR_STALE_BAT_US     35000000ull
#define FB_OVERLAY_PWR_BUS_STALE_US     15000000ull
#define FB_OVERLAY_PWR_FILTER_GAP_US    12000000ull
#define FB_OVERLAY_PWR_STEP_SNAP_MW     1500
#define FB_OVERLAY_PWR_DEFICIT_MA       (-50)
#define FB_OVERLAY_PWR_CHARGE_MA        50
#define FB_OVERLAY_PWR_SUSP_IBUS_MA     100

/* Must match POWER_HUD_FLAG_* in bsd/dev/annibale/annibale_charger_mca.inc. */
#define FB_OVERLAY_PWR_FLAG_VALID        (1u << 0)
#define FB_OVERLAY_PWR_FLAG_EXTERNAL     (1u << 1)
#define FB_OVERLAY_PWR_FLAG_SUSP_REQ     (1u << 2)
#define FB_OVERLAY_PWR_FLAG_SUSP_SETTLED (1u << 3)
#define FB_OVERLAY_PWR_FLAG_CHG_ENABLED  (1u << 4)
#define FB_OVERLAY_PWR_FLAG_VBUS_VALID   (1u << 5)
#define FB_OVERLAY_PWR_FLAG_IBUS_VALID   (1u << 6)
#define FB_OVERLAY_PWR_FLAG_FAULT        (1u << 7)

#define FB_OVERLAY_BAT_STATUS_CHARGING    1u
#define FB_OVERLAY_BAT_STATUS_DISCHARGING 2u
#define FB_OVERLAY_BAT_STATUS_NOT_CHG     3u
#define FB_OVERLAY_BAT_STATUS_FULL        4u

#define FB_OVERLAY_CHG_FSM_CP_ACTIVE      4u
#define FB_OVERLAY_CHG_FSM_HOLD           6u
#define FB_OVERLAY_CHG_FSM_FAULT          7u

/* Exact 64-byte ABI mirror of struct annibale_power_hud in annibale_charger_mca.inc. */
struct fb_overlay_power_raw {
	uint32_t size, seq;
	uint64_t sample_at, bus_at;
	uint32_t supply_gen;
	int32_t  soc_pct, vbat_mv, ibat_ma, temp_c;
	int32_t  vbus_mv, ibus_ma;
	uint32_t flags;
	uint8_t  status, fsm;
	int8_t   xm_type;
	uint8_t  reserved[5];
};

#if defined(__cplusplus)
static_assert(sizeof(struct fb_overlay_power_raw) == 64, "fb_overlay_power_raw must be 64 bytes");
static_assert(__builtin_offsetof(struct fb_overlay_power_raw, sample_at) == 8, "sample_at offset");
static_assert(__builtin_offsetof(struct fb_overlay_power_raw, supply_gen) == 24, "supply_gen offset");
static_assert(__builtin_offsetof(struct fb_overlay_power_raw, vbus_mv) == 44, "vbus_mv offset");
static_assert(__builtin_offsetof(struct fb_overlay_power_raw, flags) == 52, "flags offset");
static_assert(__builtin_offsetof(struct fb_overlay_power_raw, status) == 56, "status offset");
static_assert(__builtin_offsetof(struct fb_overlay_power_raw, xm_type) == 58, "xm_type offset");
#else
_Static_assert(sizeof(struct fb_overlay_power_raw) == 64, "fb_overlay_power_raw must be 64 bytes");
_Static_assert(__builtin_offsetof(struct fb_overlay_power_raw, sample_at) == 8, "sample_at offset");
_Static_assert(__builtin_offsetof(struct fb_overlay_power_raw, supply_gen) == 24, "supply_gen offset");
_Static_assert(__builtin_offsetof(struct fb_overlay_power_raw, vbus_mv) == 44, "vbus_mv offset");
_Static_assert(__builtin_offsetof(struct fb_overlay_power_raw, flags) == 52, "flags offset");
_Static_assert(__builtin_offsetof(struct fb_overlay_power_raw, status) == 56, "status offset");
_Static_assert(__builtin_offsetof(struct fb_overlay_power_raw, xm_type) == 58, "xm_type offset");
#endif

enum fb_overlay_power_mode {
	FB_OVERLAY_PWR_UNAVAIL = 0,     /* no battery driver, invalid sample, or stale */
	FB_OVERLAY_PWR_BAT,             /* physically unplugged: accurate whole-device discharge (-W) */
	FB_OVERLAY_PWR_NOCHG,           /* plugged in + settled input_suspend: accurate discharge (-W) */
	FB_OVERLAY_PWR_NOCHG_WAIT,      /* input_suspend requested, waiting for ACK + post-suspend BQ sample */
	FB_OVERLAY_PWR_CHG,             /* plugged in + charging with non-negative net battery power (+W) */
	FB_OVERLAY_PWR_LOW,             /* plugged in + not suspended, net battery deficit (< -50 mA): hide discharge W */
	FB_OVERLAY_PWR_FULL,            /* plugged in + full (status==4) + not suspended: hide discharge W */
	FB_OVERLAY_PWR_HOLD,            /* plugged in + hold / not charging + not suspended: hide discharge W */
	FB_OVERLAY_PWR_FAULT,           /* charger fault without confirmed input isolation: hide discharge W */
	FB_OVERLAY_PWR_FAULT_ISOL,      /* charger fault WITH confirmed input isolation: accurate discharge (-W) */
};

struct fb_overlay_power_filter {
	bool     have;
	uint32_t last_seq;
	uint32_t last_supply_gen;
	uint8_t  last_mode;
	uint64_t last_sample_us;
	int32_t  ema_batt_mw;
};

struct fb_overlay_power_view {
	uint8_t  mode;                  /* enum fb_overlay_power_mode */
	bool     show_batt_w;           /* true ONLY for accurate discharge (-W) or active net charge (+W) */
	bool     in_valid;              /* true when VBUS * IBUS is fresh and valid */
	bool     vbus_valid;            /* true when VBUS is fresh and valid */
	bool     cp_active;             /* true when FSM is CP_ACTIVE */
	int32_t  soc_pct;               /* 0..100 or -1 */
	int32_t  batt_mw;               /* signed mW: <= 0 in discharge modes, >= 0 in CHG */
	uint32_t in_mw;                 /* VBUS * IBUS mW when in_valid */
	int32_t  vbat_mv;               /* mV, <= 0 unknown */
	int32_t  ibat_ma;               /* signed mA */
	int32_t  vbus_mv;               /* mV when vbus_valid */
	int8_t   xm_type;               /* enum xm_charger_type or -1 */
};

/*
 * Evaluate power display policy and adaptive smoothing for a battery snapshot.
 * Invariant: negative discharge power is emitted ONLY when the battery supplies 100% of
 * system load (physically unplugged, or USB input_suspend confirmed both before and after
 * the gauge sample with IBUS <= 100 mA). CHG_ENABLE=0 without INPUT_SUSPEND=1 still feeds
 * VSYS from USB, so discharge power stays hidden (HOLD/FULL) while USB IN W is shown.
 */
static inline void
fb_overlay_power_eval(struct fb_overlay_power_filter *filter,
    const struct fb_overlay_power_raw *raw,
    uint64_t sample_age_us, uint64_t bus_age_us, uint64_t sample_us,
    struct fb_overlay_power_view *out)
{
	memset(out, 0, sizeof(*out));
	out->mode = FB_OVERLAY_PWR_UNAVAIL;
	out->soc_pct = -1;
	out->xm_type = -1;

	if (raw == NULL || raw->size != sizeof(*raw)) {
		if (filter != NULL) {
			filter->have = false;
		}
		return;
	}

	bool fault = ((raw->flags & FB_OVERLAY_PWR_FLAG_FAULT) != 0) ||
	    raw->fsm == FB_OVERLAY_CHG_FSM_FAULT;
	bool valid = raw->seq != 0 && ((raw->flags & FB_OVERLAY_PWR_FLAG_VALID) != 0) &&
	    raw->vbat_mv >= 2000 && raw->vbat_mv <= 6000;
	bool phys_external = (raw->flags & FB_OVERLAY_PWR_FLAG_EXTERNAL) != 0;
	bool susp_req = (raw->flags & FB_OVERLAY_PWR_FLAG_SUSP_REQ) != 0;
	bool susp_settled = (raw->flags & FB_OVERLAY_PWR_FLAG_SUSP_SETTLED) != 0;

	if (!valid) {
		if (fault) {
			out->mode = FB_OVERLAY_PWR_FAULT;
			if (raw->soc_pct >= 0 && raw->soc_pct <= 100 && raw->seq != 0) {
				out->soc_pct = raw->soc_pct;
			}
		}
		if (filter != NULL) {
			filter->have = false;
		}
		return;
	}

	uint64_t max_age_us = (phys_external && !susp_settled) ?
	    FB_OVERLAY_PWR_STALE_EXT_US : FB_OVERLAY_PWR_STALE_BAT_US;
	if (sample_age_us > max_age_us) {
		if (fault) {
			out->mode = FB_OVERLAY_PWR_FAULT;
		}
		if (filter != NULL) {
			filter->have = false;
		}
		return;
	}

	out->soc_pct = (raw->soc_pct >= 0 && raw->soc_pct <= 100) ? raw->soc_pct : -1;
	out->vbat_mv = raw->vbat_mv;
	out->ibat_ma = raw->ibat_ma;
	out->xm_type = raw->xm_type;
	out->cp_active = (raw->fsm == FB_OVERLAY_CHG_FSM_CP_ACTIVE);

	bool bus_fresh = bus_age_us <= FB_OVERLAY_PWR_BUS_STALE_US;
	bool vbus_ok = bus_fresh && ((raw->flags & FB_OVERLAY_PWR_FLAG_VBUS_VALID) != 0) &&
	    raw->vbus_mv > 0 && raw->vbus_mv <= 30000;
	bool ibus_ok = bus_fresh && ((raw->flags & FB_OVERLAY_PWR_FLAG_IBUS_VALID) != 0) &&
	    raw->ibus_ma >= 0 && raw->ibus_ma <= 20000;

	if (vbus_ok) {
		out->vbus_valid = true;
		out->vbus_mv = raw->vbus_mv;
		if (ibus_ok) {
			int64_t in_uw = (int64_t)raw->vbus_mv * (int64_t)raw->ibus_ma;
			out->in_valid = true;
			out->in_mw = (uint32_t)((in_uw + 500LL) / 1000LL);
		}
	}

	int64_t batt_uw = (int64_t)raw->vbat_mv * (int64_t)raw->ibat_ma;
	int32_t raw_batt_mw = (int32_t)((batt_uw + (batt_uw >= 0 ? 500LL : -500LL)) / 1000LL);
	bool ibus_isolated = !ibus_ok || raw->ibus_ma <= FB_OVERLAY_PWR_SUSP_IBUS_MA;
	bool isolated_battery = !phys_external || (susp_settled && ibus_isolated);
	bool discharge_mode = false;

	if (fault) {
		if (isolated_battery) {
			out->mode = FB_OVERLAY_PWR_FAULT_ISOL;
			discharge_mode = true;
			if (raw->ibat_ma <= FB_OVERLAY_PWR_CHARGE_MA) {
				out->show_batt_w = true;
			}
		} else {
			out->mode = FB_OVERLAY_PWR_FAULT;
		}
	} else if (!phys_external) {
		out->mode = FB_OVERLAY_PWR_BAT;
		discharge_mode = true;
		if (raw->ibat_ma <= FB_OVERLAY_PWR_CHARGE_MA) {
			out->show_batt_w = true;
		}
	} else if (susp_req || susp_settled) {
		if (susp_settled && ibus_isolated && raw->ibat_ma <= FB_OVERLAY_PWR_CHARGE_MA) {
			out->mode = FB_OVERLAY_PWR_NOCHG;
			discharge_mode = true;
			out->show_batt_w = true;
		} else {
			out->mode = FB_OVERLAY_PWR_NOCHG_WAIT;
		}
	} else if (raw->ibat_ma < FB_OVERLAY_PWR_DEFICIT_MA) {
		out->mode = FB_OVERLAY_PWR_LOW;
	} else if (raw->status == FB_OVERLAY_BAT_STATUS_FULL) {
		out->mode = FB_OVERLAY_PWR_FULL;
	} else if (raw->fsm == FB_OVERLAY_CHG_FSM_HOLD) {
		out->mode = FB_OVERLAY_PWR_HOLD;
	} else if (raw->status == FB_OVERLAY_BAT_STATUS_CHARGING ||
	    raw->fsm == FB_OVERLAY_CHG_FSM_CP_ACTIVE ||
	    raw->ibat_ma >= FB_OVERLAY_PWR_CHARGE_MA) {
		out->mode = FB_OVERLAY_PWR_CHG;
		out->show_batt_w = true;
	} else {
		out->mode = FB_OVERLAY_PWR_HOLD;
	}

	if (!out->show_batt_w) {
		if (filter != NULL) {
			filter->have = false;
		}
		return;
	}

	int32_t clamped_mw = discharge_mode ? (raw_batt_mw > 0 ? 0 : raw_batt_mw) :
	    (raw_batt_mw < 0 ? 0 : raw_batt_mw);
	if (filter == NULL) {
		out->batt_mw = clamped_mw;
		return;
	}
	if (filter->have && filter->last_seq == raw->seq &&
	    filter->last_mode == out->mode && filter->last_supply_gen == raw->supply_gen) {
		out->batt_mw = filter->ema_batt_mw;
		return;
	}
	bool can_smooth = filter->have && filter->last_mode == out->mode &&
	    filter->last_supply_gen == raw->supply_gen &&
	    sample_us >= filter->last_sample_us &&
	    (sample_us - filter->last_sample_us) <= FB_OVERLAY_PWR_FILTER_GAP_US;
	int64_t diff = (int64_t)clamped_mw - (int64_t)filter->ema_batt_mw;
	int64_t abs_diff = diff < 0 ? -diff : diff;

	if (can_smooth && abs_diff <= FB_OVERLAY_PWR_STEP_SNAP_MW) {
		int64_t sum = (int64_t)filter->ema_batt_mw + 2LL * (int64_t)clamped_mw;
		filter->ema_batt_mw = (int32_t)((sum + (sum >= 0 ? 1LL : -1LL)) / 3LL);
	} else {
		filter->ema_batt_mw = clamped_mw;
	}
	filter->have = true;
	filter->last_seq = raw->seq;
	filter->last_supply_gen = raw->supply_gen;
	filter->last_mode = out->mode;
	filter->last_sample_us = sample_us;
	out->batt_mw = filter->ema_batt_mw;
}

struct fb_overlay_swap_slot {
	bool busy;
	uint32_t swap_id;
	uint64_t began;
};

struct fb_overlay_work_ring {
	uint64_t at_us[FB_OVERLAY_WORK_FRAMES];
	uint32_t total_us[FB_OVERLAY_WORK_FRAMES];
	uint32_t eff_us[FB_OVERLAY_WORK_FRAMES];
	uint32_t ca_us[FB_OVERLAY_WORK_FRAMES];
	uint32_t fb_us[FB_OVERLAY_WORK_FRAMES];
	uint8_t  jank[FB_OVERLAY_WORK_FRAMES];
	uint32_t next;
	uint32_t count;
	uint32_t large_streak;
	uint64_t last_at_us;
	uint64_t bucket_eff_us;
	uint32_t bucket_frames;
};

static inline uint32_t
fb_overlay_clamp_us(uint32_t microseconds)
{
	return microseconds > FB_OVERLAY_FRAME_MAX_US ? FB_OVERLAY_FRAME_MAX_US : microseconds;
}

static inline uint32_t
fb_overlay_eff_to_fps_x100(uint32_t eff_us, uint32_t refresh_hz)
{
	uint32_t cap = (refresh_hz != 0 ? refresh_hz : FB_OVERLAY_DEFAULT_HZ) * 100u;

	if (eff_us == 0) {
		return 0;
	}
	uint64_t fps = 100000000ull / eff_us;
	return fps > cap ? cap : (uint32_t)fps;
}

static inline void
fb_overlay_work_record(struct fb_overlay_work_ring *ring, uint32_t ca_us, uint32_t fb_us,
    uint32_t budget_us, bool large_area, uint64_t at_us)
{
	uint32_t c = fb_overlay_clamp_us(ca_us);
	uint32_t f = fb_overlay_clamp_us(fb_us);
	uint32_t total = fb_overlay_clamp_us(c + f);
	uint32_t budget = budget_us != 0 ? budget_us : FB_OVERLAY_DEFAULT_BUDGET_US;
	uint32_t eff = total > budget ? total : budget;

	if (total == 0) {
		total = 1;
	}
	uint64_t gap = (ring->last_at_us != 0 && at_us > ring->last_at_us) ? (at_us - ring->last_at_us) : 0;
	if (large_area) {
		if (gap > 0 && gap < FB_OVERLAY_STREAM_PAUSE_US) {
			ring->large_streak++;
		} else {
			ring->large_streak = 1;
		}
		if (ring->large_streak >= 2 && gap > eff) {
			eff = (uint32_t)gap;
		}
	} else {
		ring->large_streak = 0;
	}
	ring->last_at_us = at_us;
	ring->at_us[ring->next] = at_us;
	ring->total_us[ring->next] = total;
	ring->eff_us[ring->next] = eff;
	ring->ca_us[ring->next] = c;
	ring->fb_us[ring->next] = f;
	ring->jank[ring->next] = total > budget ? 1u : 0u;
	ring->next = (ring->next + 1) % FB_OVERLAY_WORK_FRAMES;
	if (ring->count < FB_OVERLAY_WORK_FRAMES) {
		ring->count++;
	}
	ring->bucket_eff_us += eff;
	ring->bucket_frames++;
}

static inline bool
fb_overlay_work_take_bucket_fps_x100(struct fb_overlay_work_ring *ring, uint32_t refresh_hz,
    uint32_t *out_fps_x100)
{
	if (ring->bucket_frames == 0 || ring->bucket_eff_us == 0) {
		return false;
	}
	uint32_t cap = (refresh_hz != 0 ? refresh_hz : FB_OVERLAY_DEFAULT_HZ) * 100u;
	uint64_t fps = (uint64_t)ring->bucket_frames * 100000000ull / ring->bucket_eff_us;

	*out_fps_x100 = fps > cap ? cap : (uint32_t)fps;
	ring->bucket_eff_us = 0;
	ring->bucket_frames = 0;
	return true;
}

static inline void
fb_overlay_work_summary(const struct fb_overlay_work_ring *ring, uint64_t now_us, uint32_t refresh_hz,
    uint32_t *fps_x100, uint32_t *p95_us, uint32_t *p99_us, uint32_t *jank_1s,
    uint32_t *ca_avg_us, uint32_t *fb_avg_us)
{
	uint32_t sorted[FB_OVERLAY_WORK_FRAMES];
	uint32_t count = ring->count <= FB_OVERLAY_WORK_FRAMES ? ring->count : FB_OVERLAY_WORK_FRAMES;
	uint32_t cap = (refresh_hz != 0 ? refresh_hz : FB_OVERLAY_DEFAULT_HZ) * 100u;
	uint64_t sum_eff = 0, sum_ca = 0, sum_fb = 0;
	uint32_t recent = 0, janks = 0;

	*fps_x100 = *p95_us = *ca_avg_us = *fb_avg_us = 0;
	if (p99_us != NULL) {
		*p99_us = 0;
	}
	if (jank_1s != NULL) {
		*jank_1s = 0;
	}
	if (count == 0) {
		return;
	}
	for (uint32_t i = 0; i < count; i++) {
		uint32_t idx = (ring->next + FB_OVERLAY_WORK_FRAMES - 1 - i) % FB_OVERLAY_WORK_FRAMES;
		uint32_t val = ring->total_us[idx];
		uint32_t pos = i;

		while (pos > 0 && sorted[pos - 1] > val) {
			sorted[pos] = sorted[pos - 1];
			pos--;
		}
		sorted[pos] = val;

		uint64_t ts = ring->at_us[idx];
		if (ts <= now_us) {
			uint64_t age = now_us - ts;
			if (age < FB_OVERLAY_AVG_WINDOW_US) {
				sum_eff += ring->eff_us[idx];
				sum_ca += ring->ca_us[idx];
				sum_fb += ring->fb_us[idx];
				recent++;
			}
			if (ring->jank[idx] != 0 && age < FB_OVERLAY_JANK_WINDOW_US && janks < 99u) {
				janks++;
			}
		}
	}
	if (recent != 0 && sum_eff != 0) {
		uint64_t fps = (uint64_t)recent * 100000000ull / sum_eff;
		*fps_x100 = fps > cap ? cap : (uint32_t)fps;
		*ca_avg_us = (uint32_t)(sum_ca / recent);
		*fb_avg_us = (uint32_t)(sum_fb / recent);
	} else {
		/* Retain the latest rendered frame's effective rate when idle instead of dropping to zero. */
		uint32_t latest = (ring->next + FB_OVERLAY_WORK_FRAMES - 1) % FB_OVERLAY_WORK_FRAMES;
		*fps_x100 = fb_overlay_eff_to_fps_x100(ring->eff_us[latest], refresh_hz);
		*ca_avg_us = ring->ca_us[latest];
		*fb_avg_us = ring->fb_us[latest];
	}
	uint32_t p95_idx = ((count - 1) * 95 + 99) / 100;
	if (p95_idx >= count) {
		p95_idx = count - 1;
	}
	*p95_us = sorted[p95_idx];
	if (p99_us != NULL) {
		uint32_t p99_idx = ((count - 1) * 99 + 99) / 100;
		if (p99_idx >= count) {
			p99_idx = count - 1;
		}
		*p99_us = sorted[p99_idx];
	}
	if (jank_1s != NULL) {
		*jank_1s = janks;
	}
}

struct fb_overlay_layout {
	uint32_t x0, y0;
	uint32_t width, height;
	uint32_t rotation;
};

static inline bool
fb_overlay_layout_same(const struct fb_overlay_layout *a, const struct fb_overlay_layout *b)
{
	return a->x0 == b->x0 && a->y0 == b->y0 && a->width == b->width &&
	    a->height == b->height && a->rotation == b->rotation;
}

struct fb_usage_snapshot {
	int32_t soh, cycles;
	uint32_t uah, uwh, covered_ms;
	uint32_t on_ms, known_ms;
};

struct fb_overlay_metrics {
	uint32_t fps_x100;
	uint32_t refresh_hz;
	uint32_t p95_us;
	uint32_t p99_us;
	uint32_t jank_1s;
	uint32_t ca_us;
	uint32_t fb_us;
	uint32_t budget_us;
	uint32_t cpu_pct;
	uint32_t gpu_pct;
	uint32_t mem_pct;
	uint32_t cpu0_mhz;
	uint32_t cpu1_mhz;
	uint32_t gpu_mhz;
	uint32_t mem_used_mb;
	uint32_t mem_total_mb;
	int32_t cpu_c;
	int32_t gpu_c;
	int32_t battery_c;
	uint32_t cpu_cap_mask;
	bool cpu1_parked;
	struct fb_overlay_power_view power;
	struct fb_overlay_sleep_view sleep;
};

struct fb_overlay_state {
	uint32_t *pixels;
	uint32_t *rotated;
	uint32_t *shadow[2];
	bool supported;
	bool enabled;
	bool measure_swaps;          /* Lockless SwapBegin hint: full and compact only. */
	uint32_t mode;
	uint32_t items;
	bool prepared;
	bool valid[2];
	bool restore[2];
	struct fb_overlay_layout layout;
	struct fb_overlay_layout target_layout[2];
	uint32_t interface_orientation;
	uint64_t interface_at;
	uint64_t orientation_timeout;
	uint32_t motion_orientation;
	uint32_t generation;
	uint32_t rendered;
	uint32_t rendered_mode;
	uint32_t rotated_generation;
	uint32_t rotated_rotation;
	uint32_t rotated_mode;
	bool drawn[2];
	struct fb_pixel_mirror mirror;
	uint64_t sample_at;
	uint64_t sample_period;
	uint64_t usage_period;
	uint64_t last_gpu_us;
	uint64_t cpu_idle[FB_OVERLAY_MAX_CPUS];
	bool cpu_idle_valid[FB_OVERLAY_MAX_CPUS];
	struct fb_overlay_swap_slot swap_begins[FB_OVERLAY_SWAP_SLOTS];
	struct fb_overlay_work_ring work;
	uint32_t chart_history[FB_OVERLAY_FRAMES];
	uint32_t chart_next;
	uint32_t chart_count;
	struct fb_overlay_power_filter power_filter;
	struct fb_overlay_metrics metrics;
	struct fb_usage_snapshot usage;
};
