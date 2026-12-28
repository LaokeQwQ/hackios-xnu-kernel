/*
 * fb_overlay=1 (card) / fb_overlay=2 (strip) / fb_overlay=3 (usage): a performance
 * monitor drawn into the scanout after the frame's layers. The pixels under it
 * are kept in ordinary memory by MiniFramebufferMirror.h, because reading the
 * write-combined panel memory for every blended pixel would cost more than the
 * overlay itself.
 */

#include <machine/machine_routines.h>
#include "MiniFramebufferOverlayRender.inc"

static TUNABLE(uint32_t, gFBOverlay, "fb_overlay", 0);

struct annibale_sleep_hud;

extern "C" bool ml_cpu_idle_time(int cpu_id, uint64_t * idle);
extern "C" void annibale_cpufreq_stats(uint32_t mhz[2], int32_t tenths[2]);
extern "C" void annibale_cpufreq_hud_state(uint32_t * cap_mask, bool * fast_parked);
extern "C" void annibale_gpu_busy_total(uint64_t * microseconds);
extern "C" void annibale_gpu_speed(uint32_t * mhz, uint32_t * changes);
extern "C" bool annibale_gpu_temperature(int32_t * tenths);
extern "C" int annibale_battery_temperature(void);
extern "C" int annibale_battery_soh(void);
extern "C" int annibale_battery_cycle_count(void);
extern "C" uint32_t annibale_discharge_totals(uint32_t *uah, uint32_t *uwh);
extern "C" uint32_t annibale_display_totals(uint32_t *on_ms);
extern "C" bool annibale_battery_power_hud(void * out, uint32_t out_size);
extern "C" bool annibale_soc_sleep_hud(struct annibale_sleep_hud * out);
extern "C" int annibale_sensors_accel_xyz(int32_t xyz[3], uint64_t * received_at);
extern uint64_t max_mem;
extern unsigned int vm_page_free_count, vm_page_pageable_external_count;

static unsigned
fb_overlay_target(void)
{
	return flip.ready ? (unsigned)(flip.shown ^ 1) : 0;
}

static bool
fb_overlay_allocate(IOMobileFramebuffer * fb)
{
	struct fb_overlay_state * overlay = &fb->fOverlay;
	/* Both flip buffers need their own underlying pixels even when allocation precedes the flip engine. */
	if (!overlay->supported || overlay->prepared) {
		return overlay->prepared;
	}
	if (overlay->pixels == NULL) {
		overlay->pixels = IONew(uint32_t, FB_OVERLAY_WIDTH * FB_OVERLAY_HEIGHT);
	}
	if (overlay->rotated == NULL) {
		overlay->rotated = IONew(uint32_t, FB_OVERLAY_WIDTH * FB_OVERLAY_HEIGHT);
	}
	for (unsigned target = 0; target < 2; target++) {
		if (overlay->shadow[target] == NULL) {
			overlay->shadow[target] = IONew(uint32_t, FB_OVERLAY_WIDTH * FB_OVERLAY_HEIGHT);
		}
	}
	overlay->prepared = overlay->pixels != NULL && overlay->rotated != NULL;
	for (unsigned target = 0; target < 2; target++) {
		overlay->prepared = overlay->prepared && overlay->shadow[target] != NULL;
	}
	if (!overlay->prepared) {
		IOLog("MiniIOMobileFramebuffer: fb_overlay: no memory for the performance overlay\n");
	}
	return overlay->prepared;
}

static int
fb_overlay_set_mode(IOMobileFramebuffer *fb, uint32_t mode)
{
	struct fb_overlay_state *overlay = &fb->fOverlay;
	if (mode > FB_OVERLAY_MODE_USAGE) {
		return EINVAL;
	}
	if (mode != FB_OVERLAY_MODE_OFF && !overlay->supported) {
		return ENOTSUP;
	}
	if (mode != FB_OVERLAY_MODE_OFF && !fb_overlay_allocate(fb)) {
		return ENOMEM;
	}
	if (overlay->mode != mode) {
		/* Enter a different sampling cadence without carrying stale counters
		 * across pages. Leave both scanout shadows intact until restored. */
		if (mode != FB_OVERLAY_MODE_OFF &&
		    (overlay->mode == FB_OVERLAY_MODE_OFF || mode == FB_OVERLAY_MODE_USAGE ||
		    overlay->mode == FB_OVERLAY_MODE_USAGE)) {
			overlay->sample_at = 0;
			bzero(&overlay->metrics, sizeof(overlay->metrics));
			overlay->metrics.cpu_c = overlay->metrics.gpu_c = overlay->metrics.battery_c = -1000;
			overlay->metrics.refresh_hz = refreshHz();
			overlay->metrics.budget_us = 1000000u / overlay->metrics.refresh_hz;
			bzero(&overlay->power_filter, sizeof(overlay->power_filter));
			bzero(&overlay->work, sizeof(overlay->work));
			overlay->chart_count = 0;
			overlay->chart_next = 0;
		}
		__atomic_store_n(&overlay->mode, mode, __ATOMIC_RELEASE);
		__atomic_store_n(&overlay->enabled, mode != FB_OVERLAY_MODE_OFF, __ATOMIC_RELEASE);
		__atomic_store_n(&overlay->measure_swaps,
		    mode == FB_OVERLAY_MODE_FULL || mode == FB_OVERLAY_MODE_COMPACT, __ATOMIC_RELEASE);
	}
	return 0;
}

void
IOMobileFramebuffer::overlayStart(void)
{
	bzero(&fOverlay, sizeof(fOverlay));
	nanoseconds_to_absolutetime(FB_OVERLAY_SAMPLE_MS * NSEC_PER_MSEC, &fOverlay.sample_period);
	/* The power page must not inherit the performance chart's sampling rate. */
	nanoseconds_to_absolutetime(NSEC_PER_SEC, &fOverlay.usage_period);
	nanoseconds_to_absolutetime(3ull * NSEC_PER_SEC, &fOverlay.orientation_timeout);
	fOverlay.supported = fPanelWidth >= FB_OVERLAY_WIDTH + 48 && fPanelHeight >= FB_OVERLAY_WIDTH + 48 &&
	    fRowBytes / sizeof(uint32_t) >= fPanelWidth;
	if (!fOverlay.supported) {
		return;
	}
	fOverlay.motion_orientation = FB_OVERLAY_ORIENTATION_PORTRAIT;
	(void)fb_overlay_set_mode(this, gFBOverlay > FB_OVERLAY_MODE_USAGE ? FB_OVERLAY_MODE_FULL : gFBOverlay);
}

static void
fb_overlay_restore_buffer(uint8_t *base, uint32_t row_bytes,
    const struct fb_overlay_layout *old, const uint32_t *shadow)
{
	for (uint32_t row = 0; row < old->height; row++) {
		uint32_t *scanout = (uint32_t *)(base + (size_t)(old->y0 + row) * row_bytes) + old->x0;

		memcpy(scanout, shadow + row * old->width, old->width * sizeof(uint32_t));
	}
}

static uint32_t
fb_overlay_motion_orientation(struct fb_overlay_state * overlay)
{
	int32_t xyz[3] = { 0 };
	uint64_t received_at = 0;
	int32_t x, y;
	int64_t ax, ay;

	if (annibale_sensors_accel_xyz(xyz, &received_at) != 0 ||
	    mach_absolute_time() - received_at > overlay->orientation_timeout) {
		return overlay->motion_orientation;
	}
	x = xyz[0];
	y = xyz[1];
	ax = x < 0 ? -(int64_t)x : x;
	ay = y < 0 ? -(int64_t)y : y;
	/* SSC uses the phone's Android axes: +x is the right edge and +y the top edge. */
	if (ax >= 6500 && ax * 3 >= ay * 4) {
		return x > 0 ? FB_OVERLAY_ORIENTATION_LANDSCAPE_RIGHT : FB_OVERLAY_ORIENTATION_LANDSCAPE_LEFT;
	}
	if (ay >= 6500 && ay * 3 >= ax * 4) {
		return FB_OVERLAY_ORIENTATION_PORTRAIT;
	}
	return overlay->motion_orientation;
}

static uint32_t
fb_overlay_effective_orientation(struct fb_overlay_state * overlay, uint64_t now)
{
	uint32_t orientation = overlay->interface_orientation;

	if (overlay->interface_at != 0 && now - overlay->interface_at < overlay->orientation_timeout) {
		return orientation == FB_OVERLAY_ORIENTATION_LANDSCAPE_RIGHT ||
		    orientation == FB_OVERLAY_ORIENTATION_LANDSCAPE_LEFT ? orientation : FB_OVERLAY_ORIENTATION_PORTRAIT;
	}
	return overlay->motion_orientation;
}

static struct fb_overlay_layout
fb_overlay_current_layout(IOMobileFramebuffer *fb, uint64_t now)
{
	struct fb_overlay_state *overlay = &fb->fOverlay;
	return fb_overlay_layout_for(fb->fPanelWidth, fb->fPanelHeight,
	    fb->fIsland.h != 0 ? (uint32_t)(fb->fIsland.y0 + fb->fIsland.h) : 0,
	    fb_overlay_effective_orientation(overlay, now), overlay->mode, overlay->items);
}

/* Presenter only, before any drawing thread starts on a frame. */
void
IOMobileFramebuffer::overlayPrepareMirror(void)
{
	unsigned target;
	uint64_t now;

	if (!fOverlay.prepared) {
		return;
	}
	target = fb_overlay_target();
	now = mach_absolute_time();
	fOverlay.layout = fb_overlay_current_layout(this, now);
	if (fOverlay.drawn[target] &&
	    (!fOverlay.enabled || !fb_overlay_layout_same(&fOverlay.target_layout[target], &fOverlay.layout))) {
		fOverlay.restore[target] = true;
	}
	/* Restore stale overlay pixels on the off-screen target before layers draw so the mirror can track the new layout directly. */
	if (fOverlay.restore[target]) {
		if (fOverlay.valid[target] && fBase != NULL) {
			fb_overlay_restore_buffer(fBase, fRowBytes, &fOverlay.target_layout[target], fOverlay.shadow[target]);
		}
		fOverlay.restore[target] = false;
		fOverlay.drawn[target] = false;
		fOverlay.valid[target] = false;
	}
	if (!fOverlay.enabled) {
		if (fbd.hud) {
			fbd_hud_unstage_guarded();
		}
		fOverlay.mirror.pixels = NULL;
		return;
	}
	if (fbd_hud_active()) {
		fOverlay.mirror.pixels = NULL;
		return;
	}
	fOverlay.mirror.pixels = fOverlay.shadow[target];
	fOverlay.mirror.x0 = (int32_t)fOverlay.layout.x0;
	fOverlay.mirror.y0 = (int32_t)fOverlay.layout.y0;
	fOverlay.mirror.width = fOverlay.layout.width;
	fOverlay.mirror.height = fOverlay.layout.height;
}

struct fb_pixel_mirror *
IOMobileFramebuffer::overlayMirror(void)
{
	return fOverlay.prepared && fOverlay.enabled && fOverlay.mirror.pixels != NULL ? &fOverlay.mirror : NULL;
}

void
IOMobileFramebuffer::overlayMarkMirrorValid(int32_t x0, int32_t y0, int32_t x1, int32_t y1)
{
	if (!fOverlay.prepared || !fOverlay.enabled || fOverlay.mirror.pixels == NULL) {
		return;
	}
	if (x0 <= fOverlay.mirror.x0 && y0 <= fOverlay.mirror.y0 &&
	    x1 >= fOverlay.mirror.x0 + (int32_t)fOverlay.mirror.width &&
	    y1 >= fOverlay.mirror.y0 + (int32_t)fOverlay.mirror.height) {
		fOverlay.valid[fb_overlay_target()] = true;
	}
}

void
IOMobileFramebuffer::overlayNoteSwapBegin(uint32_t swap_id, uint64_t began)
{
	struct fb_overlay_swap_slot *slot = &fOverlay.swap_begins[swap_id & (FB_OVERLAY_SWAP_SLOTS - 1)];

	/* A wrapped slot may still be inspected on the display thread. Never
	 * pair a previous swap ID with the next writer's timestamp, or wait. */
	if (!__atomic_test_and_set(&slot->busy, __ATOMIC_ACQUIRE)) {
		slot->began = began;
		slot->swap_id = swap_id;
		__atomic_clear(&slot->busy, __ATOMIC_RELEASE);
	}
}

static void
fb_overlay_note_work(struct fb_overlay_state *overlay, uint32_t swap_id,
    uint64_t began, uint64_t ready, uint64_t copy_began, uint64_t now,
    uint32_t budget_us, bool large_area)
{
	struct fb_overlay_swap_slot *slot = &overlay->swap_begins[swap_id & (FB_OVERLAY_SWAP_SLOTS - 1)];
	uint64_t start = began;
	uint64_t ca_ns = 0, fb_ns = 0;

	if (!__atomic_test_and_set(&slot->busy, __ATOMIC_ACQUIRE)) {
		if (slot->swap_id == swap_id && slot->began != 0 && slot->began <= ready) {
			start = slot->began;
			slot->began = 0;
		}
		__atomic_clear(&slot->busy, __ATOMIC_RELEASE);
	}
	if (ready > start) {
		absolutetime_to_nanoseconds(ready - start, &ca_ns);
	}
	if (now > copy_began) {
		absolutetime_to_nanoseconds(now - copy_began, &fb_ns);
	}
	fb_overlay_work_record(&overlay->work,
	    (uint32_t)(ca_ns / NSEC_PER_USEC),
	    (uint32_t)(fb_ns / NSEC_PER_USEC),
	    budget_us, large_area, micros(now));
}

static void
fb_overlay_prime_counters(struct fb_overlay_state * overlay)
{
	const ml_topology_info_t * topology = ml_get_topology_info();
	uint32_t cpus = topology != NULL ? topology->num_cpus : 0;

	if (cpus > FB_OVERLAY_MAX_CPUS) {
		cpus = FB_OVERLAY_MAX_CPUS;
	}
	for (uint32_t cpu = 0; cpu < cpus; cpu++) {
		overlay->cpu_idle_valid[cpu] = ml_cpu_idle_time((int)cpu, &overlay->cpu_idle[cpu]);
	}
	annibale_gpu_busy_total(&overlay->last_gpu_us);
}

void
IOMobileFramebuffer::overlaySample(uint64_t now)
{
	struct fb_overlay_metrics * metrics = &fOverlay.metrics;
	uint64_t span, span_ns, gpu_us;
	uint32_t cpu_mhz[2], changes;
	int32_t cpu_tenths[2], gpu_tenths;

	uint64_t period = fOverlay.mode == FB_OVERLAY_MODE_USAGE ? fOverlay.usage_period : fOverlay.sample_period;
	if (fOverlay.sample_at != 0 && now - fOverlay.sample_at < period) {
		return;
	}
	/* Only poll fallback orientation at the page cadence when orientd is absent or stale. */
	if (fOverlay.interface_at == 0 || now - fOverlay.interface_at >= fOverlay.orientation_timeout) {
		fOverlay.motion_orientation = fb_overlay_motion_orientation(&fOverlay);
	}
	if (fOverlay.mode == FB_OVERLAY_MODE_USAGE) {
		/* Sample on demand. No timer, I/O, string sysctl or
		 * additional CPU/GPU queries. Both history readers are nonblocking. */
		struct fb_usage_snapshot *u = &fOverlay.usage;
		u->soh = annibale_battery_soh();
		u->cycles = annibale_battery_cycle_count();
		u->covered_ms = annibale_discharge_totals(&u->uah, &u->uwh);
		u->known_ms = annibale_display_totals(&u->on_ms);
		fOverlay.sample_at = now;
		fOverlay.generation++;
		return;
	}
	if (fOverlay.sample_at == 0) {
		fb_overlay_prime_counters(&fOverlay);
		fOverlay.sample_at = now;
		fOverlay.generation++;
		return;
	}
	span = now - fOverlay.sample_at;
	if (span == 0) {
		return;
	}

	const ml_topology_info_t * topology = ml_get_topology_info();
	uint32_t cpus = topology != NULL ? topology->num_cpus : 0;
	uint64_t active = 0, possible = 0;

	if (cpus > FB_OVERLAY_MAX_CPUS) {
		cpus = FB_OVERLAY_MAX_CPUS;
	}
	for (uint32_t cpu = 0; cpu < cpus; cpu++) {
		uint64_t idle = 0;

		if (!ml_cpu_idle_time((int)cpu, &idle)) {
			fOverlay.cpu_idle_valid[cpu] = false;
			continue;
		}
		if (fOverlay.cpu_idle_valid[cpu]) {
			uint64_t idle_span = idle >= fOverlay.cpu_idle[cpu] ? idle - fOverlay.cpu_idle[cpu] : 0;

			if (idle_span > span) {
				idle_span = span;
			}
			active += span - idle_span;
			possible += span;
		}
		fOverlay.cpu_idle[cpu] = idle;
		fOverlay.cpu_idle_valid[cpu] = true;
	}
	metrics->cpu_pct = possible != 0 ? (uint32_t)(active * 100 / possible) : 0;

	annibale_gpu_busy_total(&gpu_us);
	absolutetime_to_nanoseconds(span, &span_ns);
	if (gpu_us >= fOverlay.last_gpu_us && span_ns >= 1000) {
		uint64_t span_us = span_ns / 1000;
		metrics->gpu_pct = (uint32_t)((gpu_us - fOverlay.last_gpu_us) * 100 / span_us);
		if (metrics->gpu_pct > 100) {
			metrics->gpu_pct = 100;
		}
	} else {
		metrics->gpu_pct = 0;
	}
	fOverlay.last_gpu_us = gpu_us;

	annibale_cpufreq_stats(cpu_mhz, cpu_tenths);
	metrics->cpu0_mhz = cpu_mhz[0];
	metrics->cpu1_mhz = cpu_mhz[1];
	metrics->cpu_c = -1000;
	for (unsigned domain = 0; domain < 2; domain++) {
		if (cpu_tenths[domain] > -1000 && (metrics->cpu_c == -1000 || cpu_tenths[domain] / 10 > metrics->cpu_c)) {
			metrics->cpu_c = cpu_tenths[domain] / 10;
		}
	}
	annibale_cpufreq_hud_state(&metrics->cpu_cap_mask, &metrics->cpu1_parked);
	annibale_gpu_speed(&metrics->gpu_mhz, &changes);
	metrics->gpu_c = annibale_gpu_temperature(&gpu_tenths) ? gpu_tenths / 10 : -1000;
	metrics->battery_c = annibale_battery_temperature();
	if (metrics->battery_c <= -273) {
		metrics->battery_c = -1000;
	}

	struct fb_overlay_power_raw pwr_raw;
	if (annibale_battery_power_hud(&pwr_raw, sizeof(pwr_raw))) {
		uint64_t sample_age_us = pwr_raw.sample_at == 0 ? UINT64_MAX :
		    (now > pwr_raw.sample_at ? micros(now - pwr_raw.sample_at) : 0);
		uint64_t bus_age_us = pwr_raw.bus_at == 0 ? UINT64_MAX :
		    (now > pwr_raw.bus_at ? micros(now - pwr_raw.bus_at) : 0);
		uint64_t sample_us = pwr_raw.sample_at != 0 ? micros(pwr_raw.sample_at) : 0;

		fb_overlay_power_eval(&fOverlay.power_filter, &pwr_raw,
		    sample_age_us, bus_age_us, sample_us, &metrics->power);
	}

	struct fb_overlay_sleep_raw slp_raw;
	bzero(&slp_raw, sizeof(slp_raw));
	slp_raw.size = sizeof(slp_raw);
	if (annibale_soc_sleep_hud((struct annibale_sleep_hud *)(void *)&slp_raw)) {
		fb_overlay_sleep_eval(&slp_raw, &metrics->sleep);
	}

	/* memorystatus_available_pages starts at UINT32_MAX and ml_get_machine_mem() truncates K90's 12 GiB window. */
	uint64_t memory_total = max_mem;
	uint64_t memory_reusable = ((uint64_t)vm_page_free_count + vm_page_pageable_external_count) * PAGE_SIZE;
	uint64_t memory_used = memory_total > memory_reusable ? memory_total - memory_reusable : 0;
	metrics->mem_used_mb = (uint32_t)(memory_used >> 20);
	metrics->mem_total_mb = (uint32_t)(memory_total >> 20);
	metrics->mem_pct = memory_total != 0 ? (uint32_t)(memory_used * 100 / memory_total) : 0;

	metrics->refresh_hz = refreshHz();
	metrics->budget_us = 1000000u / metrics->refresh_hz;
	fb_overlay_work_summary(&fOverlay.work, micros(now), metrics->refresh_hz,
	    &metrics->fps_x100, &metrics->p95_us, &metrics->p99_us, &metrics->jank_1s,
	    &metrics->ca_us, &metrics->fb_us);
	uint32_t bucket_fps = 0;
	if (fb_overlay_work_take_bucket_fps_x100(&fOverlay.work, metrics->refresh_hz, &bucket_fps)) {
		fOverlay.chart_history[fOverlay.chart_next] = bucket_fps;
		fOverlay.chart_next = (fOverlay.chart_next + 1) % FB_OVERLAY_FRAMES;
		if (fOverlay.chart_count < FB_OVERLAY_FRAMES) {
			fOverlay.chart_count++;
		}
	}
	fOverlay.sample_at = now;
	fOverlay.generation++;
}

static void
fb_overlay_make_input(IOMobileFramebuffer * fb, struct fb_overlay_render_input * input)
{
	struct fb_overlay_state * overlay = &fb->fOverlay;
	uint32_t count = overlay->chart_count <= FB_OVERLAY_FRAMES ? overlay->chart_count : FB_OVERLAY_FRAMES;
	uint32_t start = count == FB_OVERLAY_FRAMES ? overlay->chart_next : 0;
	uint32_t hz = overlay->metrics.refresh_hz != 0 ? overlay->metrics.refresh_hz : FB_OVERLAY_DEFAULT_HZ;

	bzero(input, sizeof(*input));
	if (overlay->mode == FB_OVERLAY_MODE_USAGE) {
		input->usage = overlay->usage;
		return;
	}
	input->items = overlay->items;
	input->fps_x100 = overlay->metrics.fps_x100;
	input->refresh_hz = hz;
	input->p95_us = overlay->metrics.p95_us;
	input->p99_us = overlay->metrics.p99_us;
	input->jank_1s = overlay->metrics.jank_1s;
	input->ca_us = overlay->metrics.ca_us;
	input->fb_us = overlay->metrics.fb_us;
	input->budget_us = overlay->metrics.budget_us != 0 ? overlay->metrics.budget_us : FB_OVERLAY_DEFAULT_BUDGET_US;
	input->cpu_pct = overlay->metrics.cpu_pct;
	input->gpu_pct = overlay->metrics.gpu_pct;
	input->mem_pct = overlay->metrics.mem_pct;
	input->cpu0_mhz = overlay->metrics.cpu0_mhz;
	input->cpu1_mhz = overlay->metrics.cpu1_mhz;
	input->gpu_mhz = overlay->metrics.gpu_mhz;
	input->mem_used_mb = overlay->metrics.mem_used_mb;
	input->mem_total_mb = overlay->metrics.mem_total_mb;
	input->cpu_c = overlay->metrics.cpu_c;
	input->gpu_c = overlay->metrics.gpu_c;
	input->battery_c = overlay->metrics.battery_c;
	input->cpu_cap_mask = overlay->metrics.cpu_cap_mask;
	input->cpu1_parked = overlay->metrics.cpu1_parked;
	input->power = overlay->metrics.power;
	input->sleep = overlay->metrics.sleep;
	input->chart_count = count;
	for (uint32_t index = 0; index < count; index++) {
		input->chart_fps_x100[index] = overlay->chart_history[(start + index) % FB_OVERLAY_FRAMES];
	}
}

static const uint32_t *
fb_overlay_render_panel_pixels(IOMobileFramebuffer * fb, const struct fb_overlay_layout * layout)
{
	struct fb_overlay_state * overlay = &fb->fOverlay;
	struct fb_overlay_render_input input;
	uint32_t src_w = layout->rotation ? layout->height : layout->width;
	uint32_t src_h = layout->rotation ? layout->width : layout->height;

	if (overlay->rendered != overlay->generation || overlay->rendered_mode != overlay->mode) {
		fb_overlay_make_input(fb, &input);
		fb_overlay_render_mode(overlay->pixels, src_w, src_h, overlay->mode, &input);
		overlay->rendered = overlay->generation;
		overlay->rendered_mode = overlay->mode;
	}
	if (layout->rotation == FB_OVERLAY_ROTATE_NONE) {
		return overlay->pixels;
	}
	if (overlay->rotated_generation != overlay->generation ||
	    overlay->rotated_rotation != layout->rotation ||
	    overlay->rotated_mode != overlay->mode) {
		for (uint32_t row = 0; row < layout->height; row++) {
			for (uint32_t column = 0; column < layout->width; column++) {
				uint32_t sx, sy;

				fb_overlay_source_coords(layout->rotation, src_w, src_h, column, row, &sx, &sy);
				overlay->rotated[row * layout->width + column] = overlay->pixels[sy * src_w + sx];
			}
		}
		overlay->rotated_generation = overlay->generation;
		overlay->rotated_rotation = layout->rotation;
		overlay->rotated_mode = overlay->mode;
	}
	return overlay->rotated;
}

/* Synchronize the DMA0 hardware HUD overlay for direct scanout (fLock held). */
bool
IOMobileFramebuffer::overlaySyncDirect(bool flush_now)
{
	if (!fOverlay.prepared || !fOverlay.enabled || !fbd.ready || fbd.hudFailed) {
		return false;
	}
	uint64_t now = mach_absolute_time();

	overlaySample(now);
	struct fb_overlay_layout layout = fb_overlay_current_layout(this, now);

	fOverlay.layout = layout;
	if (fbd.hud && fbd.hudRenderedGen == fOverlay.generation &&
	    fbd.hudRenderedMode == fOverlay.mode && fb_overlay_layout_same(&fbd.hudLayout, &layout)) {
		return true;
	}
	const uint32_t * panel_pixels = fb_overlay_render_panel_pixels(this, &layout);

	if (!fbd_hud_update(panel_pixels, &layout, flush_now)) {
		return false;
	}
	fbd.hudRenderedGen = fOverlay.generation;
	fbd.hudRenderedMode = fOverlay.mode;
	return true;
}

void
IOMobileFramebuffer::overlayRecordDirect(uint32_t swap_id, uint64_t began, uint64_t ready, uint64_t copy_began)
{
	if (!fOverlay.prepared || !fOverlay.measure_swaps) {
		return;
	}
	fb_overlay_note_work(&fOverlay, swap_id, began, ready, copy_began, mach_absolute_time(),
	    1000000u / refreshHz(), true);
}

static void
fb_overlay_hud_apply_locked(IOMobileFramebuffer * fb, bool enable)
{
	if (!fbd.ready || (!enable && !fbd.hud) || (enable && fbd.hudFailed)) {
		return;
	}
	bool wake_presenter = false;

	if (dcs.lock != NULL) {
		IOLockLock(dcs.lock);
		if (fb_pcc_mdss_awake_locked() && !panel.dark) {
			if (still.paused || (!fb->fPowerOffRequested && flip.probe_deadline == 0 &&
			    __atomic_load_n(&flip.probe_auto, __ATOMIC_ACQUIRE) != 0)) {
				panel_rate(false);
				(void)flip_restore_autorefresh();
				__atomic_store_n(&still.busy, mach_absolute_time(), __ATOMIC_RELAXED);
			}
			if (flip.pending) {
				(void)flip_taken(40000, true);
			}
			if (enable) {
				wake_presenter = fb->overlaySyncDirect(true);
			} else {
				fbd_hud_unstage(true);
				wake_presenter = true;
			}
		}
		IOLockUnlock(dcs.lock);
	} else {
		if (enable) {
			wake_presenter = fb->overlaySyncDirect(true);
		} else {
			fbd_hud_unstage(true);
			wake_presenter = true;
		}
	}
	if (wake_presenter) {
		IOLockLock(fb->fSwapLock);
		IOLockWakeup(fb->fSwapLock, fb->fSwap, false);
		IOLockUnlock(fb->fSwapLock);
	}
}

static void
fb_overlay_blend_target(IOMobileFramebuffer *fb, uint8_t *base, unsigned target)
{
	struct fb_overlay_state *overlay = &fb->fOverlay;
	const struct fb_overlay_layout *layout = &overlay->layout;
	const uint32_t *pixels = fb_overlay_render_panel_pixels(fb, layout);
	uint32_t rowbuf[FB_OVERLAY_WIDTH];

	for (uint32_t row = 0; row < layout->height; row++) {
		uint32_t *scanout = (uint32_t *)(base + (size_t)(layout->y0 + row) * fb->fRowBytes) + layout->x0;
		uint32_t *under = overlay->shadow[target] + row * layout->width;
		if (!overlay->valid[target]) {
			memcpy(under, scanout, layout->width * sizeof(uint32_t));
		}
		fb_pixel_src_over_opaque_row(rowbuf, under, pixels + row * layout->width, layout->width);
		memcpy(scanout, rowbuf, layout->width * sizeof(uint32_t));
	}
	overlay->target_layout[target] = *layout;
	overlay->valid[target] = true;
	overlay->drawn[target] = true;
}

void
IOMobileFramebuffer::overlayAfterLayers(uint32_t swap_id, uint64_t began, uint64_t ready, uint64_t copy_began)
{
	uint64_t now;

	if (!fOverlay.prepared || !fOverlay.enabled || dpuScale.active) {
		return;
	}
	/* Never force a flip on an unchanged frame: the off-screen target still holds the prior frame. */
	if (flip.ready && !flip.drew) {
		return;
	}
	now = mach_absolute_time();
	if (fOverlay.measure_swaps) {
		bool large_area = fLastAllDirty || fLastBy1 <= fLastBy0 ||
		    (uint32_t)(fLastBy1 - fLastBy0) * 3u >= fPanelHeight;
		fb_overlay_note_work(&fOverlay, swap_id, began, ready, copy_began, now,
		    1000000u / refreshHz(), large_area);
	}
	if (fbd_hud_active()) {
		(void)overlaySyncDirect(false);
		return;
	}
	overlaySample(now);
	fb_overlay_blend_target(this, fBase, fb_overlay_target());
}

/* fLock held. A settings change can arrive while no new frame is due. */
static void
fb_overlay_refresh_locked(IOMobileFramebuffer *fb)
{
	struct fb_overlay_state *overlay = &fb->fOverlay;
	unsigned shown = flip.ready ? (unsigned)flip.shown : 0;
	uint8_t *base = flip.ready ? flip.va[shown] : fb->fBase;
	if (base && overlay->drawn[shown] && overlay->valid[shown]) {
		fb_overlay_restore_buffer(base, fb->fRowBytes, &overlay->target_layout[shown], overlay->shadow[shown]);
		overlay->drawn[shown] = false;
		overlay->valid[shown] = false;
		overlay->restore[shown] = false;
	}
	fb_overlay_hud_apply_locked(fb, overlay->enabled);
	if (overlay->enabled && fb->fGraphics && base && !fbd_hud_active() && !fbd_active() && !dpuScale.active) {
		uint64_t now = mach_absolute_time();
		fb->overlaySample(now);
		overlay->layout = fb_overlay_current_layout(fb, now);
		fb_overlay_blend_target(fb, base, shown);
	}
}

static int
fb_overlay_configure(IOMobileFramebuffer *fb, uint32_t mode, uint32_t items)
{
	struct fb_overlay_state *overlay = &fb->fOverlay;
	if (items > FB_OVERLAY_ALL) {
		return EINVAL;
	}
	if (overlay->mode == mode && overlay->items == items) {
		return 0;
	}
	/* A saved performance mask does not affect either of these pages.
	 * Do not repaint or touch the direct HUD during settings replay. */
	if (overlay->mode == mode && (mode == FB_OVERLAY_MODE_OFF || mode == FB_OVERLAY_MODE_USAGE)) {
		__atomic_store_n(&overlay->items, items, __ATOMIC_RELEASE);
		return 0;
	}
	int error = fb_overlay_set_mode(fb, mode);
	if (error != 0) {
		return error;
	}
	__atomic_store_n(&overlay->items, items, __ATOMIC_RELEASE);
	for (unsigned i = 0; i < 2; i++) {
		overlay->restore[i] = overlay->drawn[i];
		if (!overlay->drawn[i]) {
			overlay->valid[i] = false;
		}
	}
	overlay->generation++;
	fb_overlay_refresh_locked(fb);
	return 0;
}

/* Called with fLock held. */
void
IOMobileFramebuffer::overlaySetEnabled(bool enabled)
{
	fb_overlay_configure(this, enabled ? FB_OVERLAY_MODE_FULL : FB_OVERLAY_MODE_OFF, fOverlay.items);
}


/* Called with fLock held. */
void
IOMobileFramebuffer::overlaySetInterfaceOrientation(uint32_t orientation)
{
	if (orientation > FB_OVERLAY_ORIENTATION_LANDSCAPE_LEFT) {
		return;
	}
	bool changed = fOverlay.interface_orientation != orientation;
	fOverlay.interface_orientation = orientation;
	fOverlay.interface_at = orientation != 0 ? mach_absolute_time() : 0;
	if (fOverlay.enabled && fOverlay.prepared && (changed || fbd.hud)) {
		fb_overlay_refresh_locked(this);
	}
}
