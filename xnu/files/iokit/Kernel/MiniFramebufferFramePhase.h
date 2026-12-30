/*
 * Clean-room adaptive FramePhase lead controller for IOMobileFramebuffer.
 *
 * Keeps CoreAnimation's reported Presentation_time phase close to the work
 * actually needed by recent frames instead of holding a static worst-case lead.
 * All timestamps, periods, leads, and slacks use a single caller-chosen
 * monotonic unit (Mach absolute ticks in XNU or nanoseconds in host tests).
 *
 * Pure freestanding C11/C++17 header with zero kernel or libc dependencies.
 */
#ifndef _MINI_FRAMEBUFFER_FRAME_PHASE_H_
#define _MINI_FRAMEBUFFER_FRAME_PHASE_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FB_FRAME_PHASE_WINDOW           32u
#define FB_FRAME_PHASE_UPDATE_STRIDE    8u
#define FB_FRAME_PHASE_IDLE_FLUSH_MULT  6u
#define FB_FRAME_PHASE_RESET_IDLE_MULT  300u

struct fb_frame_phase {
	int64_t  samples[FB_FRAME_PHASE_WINDOW];
	int64_t  goal;
	uint64_t period;
	uint64_t lead;
	uint64_t last_glass;
	uint32_t next;
	uint32_t count;
	uint32_t missing;
	uint32_t adjustments;
	uint32_t resets;
	bool     has_last;
	bool     active;
};

static inline void
fb_frame_phase_reset(struct fb_frame_phase *fp)
{
	uint32_t adjustments = fp->adjustments;
	uint32_t resets = fp->resets;

	for (uint32_t i = 0; i < FB_FRAME_PHASE_WINDOW; i++) {
		fp->samples[i] = 0;
	}
	fp->goal = 0;
	fp->period = 0;
	fp->lead = 0;
	fp->last_glass = 0;
	fp->next = 0;
	fp->count = 0;
	fp->missing = 0;
	fp->has_last = false;
	fp->active = false;
	fp->adjustments = adjustments;
	fp->resets = resets;
}

static inline void
fb_frame_phase_init(struct fb_frame_phase *fp)
{
	fp->adjustments = 0;
	fp->resets = 0;
	fb_frame_phase_reset(fp);
}

static inline int64_t
fb_frame_phase_clamp_i64(int64_t v, int64_t lo, int64_t hi)
{
	if (v < lo) {
		return lo;
	}
	if (v > hi) {
		return hi;
	}
	return v;
}

static inline void
fb_frame_phase_sort_window(int64_t out[FB_FRAME_PHASE_WINDOW], const int64_t in[FB_FRAME_PHASE_WINDOW])
{
	for (uint32_t i = 0; i < FB_FRAME_PHASE_WINDOW; i++) {
		int64_t val = in[i];
		uint32_t j = i;
		while (j > 0 && out[j - 1] > val) {
			out[j] = out[j - 1];
			j--;
		}
		out[j] = val;
	}
}

/*
 * Effective heartbeat lead before hardware TE latch.
 * Never exceeds `ceiling_lead` even if the caller lowers the ceiling at runtime.
 */
static inline uint64_t
fb_frame_phase_lead(const struct fb_frame_phase *fp, uint64_t ceiling_lead)
{
	if (!fp->active || ceiling_lead == 0) {
		return ceiling_lead;
	}
	return fp->lead < ceiling_lead ? fp->lead : ceiling_lead;
}

static inline bool
fb_frame_phase_same_rate(uint64_t period, uint64_t ref_period)
{
	if (period == 0 || ref_period == 0) {
		return false;
	}
	/* Tolerate +/- 3.125% EMA jitter on the hardware TE period estimate;
	 * genuine refresh-rate transitions (e.g. 60 <-> 90 <-> 120 Hz) are >= 25%. */
	uint64_t diff = period > ref_period ? period - ref_period : ref_period - period;
	return diff <= (ref_period / 32u);
}

/*
 * Feed one completed swap's presentation timing into the adaptive phase window.
 *
 * - `glass`: hardware presentation/latch timestamp of this swap.
 * - `period`: panel refresh period.
 * - `ceiling_lead`: static/measured maximum lead ceiling.
 * - `slack`: signed spare time before deadline (positive = early, negative = late).
 * - `valid`: false when timing feedback is missing or from a mismatched clock.
 */
static inline void
fb_frame_phase_observe(struct fb_frame_phase *fp, uint64_t glass, uint64_t period,
    uint64_t ceiling_lead, int64_t slack, bool valid)
{
	bool same_rate = fb_frame_phase_same_rate(period, fp->period);

	/* Duplicate or out-of-order swaps on the same refresh rate keep the learned phase. */
	if (same_rate && fp->has_last && glass <= fp->last_glass) {
		return;
	}

	/* Refresh rate change, zero parameters, or long idle (> 300 refreshes) resets state. */
	bool long_idle = fp->has_last && period != 0 &&
	    (glass > fp->last_glass) &&
	    ((glass - fp->last_glass) / period > FB_FRAME_PHASE_RESET_IDLE_MULT ||
	     ((glass - fp->last_glass) / period == FB_FRAME_PHASE_RESET_IDLE_MULT &&
	      (glass - fp->last_glass) % period != 0));

	if (period == 0 || ceiling_lead == 0 || !same_rate || long_idle) {
		bool had_state = fp->has_last || fp->active || fp->count != 0;
		fb_frame_phase_reset(fp);
		if (had_state) {
			fp->resets++;
		}
		fp->period = period;
	}

	/* Retain learned phase across short pauses (> 6 refreshes), but start a fresh sample window. */
	if (fp->has_last && period != 0 && glass > fp->last_glass) {
		uint64_t delta = glass - fp->last_glass;
		if (delta / period > FB_FRAME_PHASE_IDLE_FLUSH_MULT ||
		    (delta / period == FB_FRAME_PHASE_IDLE_FLUSH_MULT && delta % period != 0)) {
			fp->next = 0;
			fp->count = 0;
		}
	}

	fp->last_glass = glass;
	fp->has_last = true;

	/* Reject missing feedback or implausible slack outside [-period, +3 * period]. */
	bool bad_slack = !valid || period == 0 || ceiling_lead == 0 ||
	    period > (uint64_t)(INT64_MAX / 4) ||
	    slack < -(int64_t)period ||
	    slack > (int64_t)(3u * period);
	if (bad_slack) {
		fp->missing++;
		if (fp->missing >= FB_FRAME_PHASE_WINDOW) {
			fb_frame_phase_reset(fp);
			fp->resets++;
			fp->period = period;
		}
		return;
	}
	fp->missing = 0;

	uint64_t cur_lead = fb_frame_phase_lead(fp, ceiling_lead);
	if (cur_lead > (uint64_t)INT64_MAX) {
		return;
	}

	fp->samples[fp->next] = (int64_t)cur_lead - slack;
	fp->next = (fp->next + 1u) % FB_FRAME_PHASE_WINDOW;
	if (fp->count < FB_FRAME_PHASE_WINDOW) {
		fp->count++;
	}
	if (fp->count < FB_FRAME_PHASE_WINDOW || (fp->next % FB_FRAME_PHASE_UPDATE_STRIDE) != 0) {
		return;
	}

	int64_t sorted[FB_FRAME_PHASE_WINDOW];
	fb_frame_phase_sort_window(sorted, fp->samples);

	int64_t floor_lead = (int64_t)(period / 8u);
	int64_t ceil_lead = (int64_t)(ceiling_lead <= (uint64_t)INT64_MAX ? ceiling_lead : (uint64_t)INT64_MAX);
	if (ceil_lead <= floor_lead) {
		fp->active = false;
		return;
	}

	/* 2nd-slowest sample ignores a single outlier; reserve max(period/5, p90-p10) for jitter. */
	int64_t tail = sorted[FB_FRAME_PHASE_WINDOW - 2u];
	int64_t p90 = sorted[(FB_FRAME_PHASE_WINDOW * 9u) / 10u];
	int64_t p10 = sorted[FB_FRAME_PHASE_WINDOW / 10u];
	int64_t spread = p90 - p10;
	int64_t min_margin = (int64_t)(period / 5u);
	int64_t margin = spread > min_margin ? spread : min_margin;
	int64_t target = fb_frame_phase_clamp_i64(tail + margin, floor_lead, ceil_lead);

	fp->goal = fp->goal != 0 ? (fp->goal * 3 + target) / 4 : target;
	int64_t goal = fb_frame_phase_clamp_i64(fp->goal, floor_lead, ceil_lead);
	int64_t old_lead = (int64_t)cur_lead;
	int64_t step = (int64_t)(period / 12u);
	if (step <= 0) {
		return;
	}

	/* Deadband + period/12 step cap prevent phase jumps that could cost a refresh. */
	if (goal > old_lead + step || goal < old_lead - step) {
		int64_t next_lead = fb_frame_phase_clamp_i64(goal, old_lead - step, old_lead + step);
		fp->lead = (uint64_t)next_lead;
		fp->active = true;
		fp->adjustments++;
	}
}

#ifdef __cplusplus
}
#endif

#endif /* _MINI_FRAMEBUFFER_FRAME_PHASE_H_ */
