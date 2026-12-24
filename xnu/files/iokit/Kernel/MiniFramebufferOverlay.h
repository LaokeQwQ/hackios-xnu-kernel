/* State for the optional in-compositor performance overlay. */
#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "MiniFramebufferMirror.h"

#define FB_OVERLAY_WIDTH        440u
#define FB_OVERLAY_HEIGHT       150u
#define FB_OVERLAY_FRAMES       48u
#define FB_OVERLAY_SWAP_SLOTS   16u
#define FB_OVERLAY_MAX_CPUS     16u

#define FB_OVERLAY_ORIENTATION_PORTRAIT         1u
#define FB_OVERLAY_ORIENTATION_LANDSCAPE_RIGHT  3u
#define FB_OVERLAY_ORIENTATION_LANDSCAPE_LEFT   4u

#define FB_OVERLAY_ROTATE_NONE  0u
#define FB_OVERLAY_ROTATE_CCW   1u
#define FB_OVERLAY_ROTATE_CW    2u

#define FB_OVERLAY_FRAME_MAX_US         999999u
#define FB_OVERLAY_AVG_WINDOW_US        500000u
#define FB_OVERLAY_STREAM_PAUSE_US      250000u
#define FB_OVERLAY_SAMPLE_MS            125u
#define FB_OVERLAY_DEFAULT_HZ           120u
#define FB_OVERLAY_DEFAULT_BUDGET_US    8333u

struct fb_overlay_swap_slot {
	bool busy;
	uint32_t swap_id;
	uint64_t began;
};

struct fb_overlay_work_ring {
	uint64_t at_us[FB_OVERLAY_FRAMES];
	uint32_t total_us[FB_OVERLAY_FRAMES];
	uint32_t eff_us[FB_OVERLAY_FRAMES];
	uint32_t ca_us[FB_OVERLAY_FRAMES];
	uint32_t fb_us[FB_OVERLAY_FRAMES];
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
	ring->next = (ring->next + 1) % FB_OVERLAY_FRAMES;
	if (ring->count < FB_OVERLAY_FRAMES) {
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
    uint32_t *fps_x100, uint32_t *p95_us, uint32_t *ca_avg_us, uint32_t *fb_avg_us)
{
	uint32_t sorted[FB_OVERLAY_FRAMES];
	uint32_t count = ring->count <= FB_OVERLAY_FRAMES ? ring->count : FB_OVERLAY_FRAMES;
	uint32_t cap = (refresh_hz != 0 ? refresh_hz : FB_OVERLAY_DEFAULT_HZ) * 100u;
	uint64_t sum_eff = 0, sum_ca = 0, sum_fb = 0;
	uint32_t recent = 0;

	*fps_x100 = *p95_us = *ca_avg_us = *fb_avg_us = 0;
	if (count == 0) {
		return;
	}
	for (uint32_t i = 0; i < count; i++) {
		uint32_t idx = (ring->next + FB_OVERLAY_FRAMES - 1 - i) % FB_OVERLAY_FRAMES;
		uint32_t val = ring->total_us[idx];
		uint32_t pos = i;

		while (pos > 0 && sorted[pos - 1] > val) {
			sorted[pos] = sorted[pos - 1];
			pos--;
		}
		sorted[pos] = val;

		uint64_t ts = ring->at_us[idx];
		if (ts <= now_us && now_us - ts < FB_OVERLAY_AVG_WINDOW_US) {
			sum_eff += ring->eff_us[idx];
			sum_ca += ring->ca_us[idx];
			sum_fb += ring->fb_us[idx];
			recent++;
		}
	}
	if (recent != 0 && sum_eff != 0) {
		uint64_t fps = (uint64_t)recent * 100000000ull / sum_eff;
		*fps_x100 = fps > cap ? cap : (uint32_t)fps;
		*ca_avg_us = (uint32_t)(sum_ca / recent);
		*fb_avg_us = (uint32_t)(sum_fb / recent);
	} else {
		/* Retain the latest rendered frame's effective rate when idle instead of dropping to zero. */
		uint32_t latest = (ring->next + FB_OVERLAY_FRAMES - 1) % FB_OVERLAY_FRAMES;
		*fps_x100 = fb_overlay_eff_to_fps_x100(ring->eff_us[latest], refresh_hz);
		*ca_avg_us = ring->ca_us[latest];
		*fb_avg_us = ring->fb_us[latest];
	}
	uint32_t p95_idx = ((count - 1) * 95 + 99) / 100;
	if (p95_idx >= count) {
		p95_idx = count - 1;
	}
	*p95_us = sorted[p95_idx];
}

struct fb_overlay_layout {
	uint32_t x0, y0;
	uint32_t width, height;
	uint32_t rotation;
};

struct fb_usage_snapshot {
	int32_t soh, cycles;
	uint32_t uah, uwh, covered_ms;
	uint32_t on_ms, known_ms;
};

struct fb_overlay_metrics {
	uint32_t fps_x100;
	uint32_t refresh_hz;
	uint32_t p95_us;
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
	int32_t cpu_c;
	int32_t gpu_c;
	int32_t battery_c;
};

struct fb_overlay_state {
	uint32_t *pixels;
	uint32_t *rotated;
	uint32_t *shadow[2];
	bool supported;
	bool enabled;
	bool power_page;
	bool measure_swaps;          /* lockless SwapBegin hint, performance page only */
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
	uint32_t rotated_generation;
	uint32_t rotated_rotation;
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
	struct fb_overlay_metrics metrics;
	struct fb_usage_snapshot usage;
};
