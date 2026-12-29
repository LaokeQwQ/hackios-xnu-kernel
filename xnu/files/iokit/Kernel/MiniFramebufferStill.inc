/*
 * A picture that stands still. The panel keeps the last frame in its own memory, but the interface was left by the
 * boot loader in autorefresh: at each of the panel's pulses it reads the whole frame out of DRAM again and sends it.
 * STILL_PAUSE_MS after the last frame, when that has been sent once, autorefresh is switched off, as the vendor's
 * driver has it whenever nothing new is shown. STILL_SLOW_MS after the last two frames that came within
 * STILL_CLOSE_MS the panel itself is told to scan at 60 Hz (6C 01; 6C 00 is 120 Hz: the timing switch commands of
 * the panel's node in the phone's device tree).
 *
 * The next frame switches autorefresh on again before it is pointed at (flip_target()), and the next pulse takes it.
 * The rate goes back up at a finger on the glass, well before the first frame of what it starts, or at the second of
 * two close frames: the seconds hand of the clock on the home screen, ten frames a second, leaves it at 60 Hz.
 *
 * Boot-arg fb_still, kern.annibale.fb_still: 0 leaves both alone, 1 only stops the sending, 2 both.
 * The state is changed with dcs.lock held. Included by MiniFramebufferFlip.inc, after MiniFramebufferDirect.inc.
 */

#define STILL_PAUSE_MS          25u             /* at 60 Hz: 16.7 ms to the pulse that takes the frame, 7.3 to send it */
#define STILL_CLOSE_MS          50u
#define STILL_SLOW_MS           1000u
#define PANEL_RATE_120          0x006cu
#define PANEL_RATE_60           0x016cu

static uint32_t gStill = 2;
static void still_touched(thread_call_param_t, thread_call_param_t);

static struct {
	thread_call_t   touched;
	uint32_t        fixed_hz;        /* nonzero after a verified live switch; not an idle slowdown */
	uint64_t        since;          /* no earlier than this is anything done, whenever the last frame was */
	uint64_t        busy;           /* the last of two close frames, or a finger */
	bool            paused;         /* flip.probe_auto is ours: autorefresh is off for a picture that stands still */
	bool            slow;           /* the panel scans at 60 Hz */
	uint32_t        pauses, slows;
} still;

static uint32_t gFBIdleDrop;     /* opt-in via fb_idle_drop or sysctl */

static struct {
	IOSimpleLock *  lock;
	thread_call_t   idle_call;
	uint32_t        idle_armed;
	uint32_t        base_reg;
	uint32_t        saved_vsync;
	uint32_t        cur_div;
	bool            snap_pending;   /* apply the wake before re-enabling autorefresh */
	uint64_t        touch_last_ms;
	uint32_t        snap_cnt, d60_cnt, d30_cnt;
	struct fb_w65_flip_tracker tr;
} still_ar;     /* still_ar_init publishes div=1 after the registers are mapped */

static bool
still_rate_fixed(void)
{
	return __atomic_load_n(&still.fixed_hz, __ATOMIC_ACQUIRE) != 0u;
}

static bool
still_paused(void)
{
	return still.paused;
}

/* The panel's own refresh rate; dcs.lock held. */
static bool
panel_rate_request(bool slow)
{
	uint32_t word = 0x80150000u | (slow ? PANEL_RATE_60 : PANEL_RATE_120);  /* last packet; 0x15, one parameter */
	const char * why;

	if (still.slow == slow) {
		return true;
	}
	why = dcs_send(&word, 1, 4);
	if (why != NULL) {
		IOLog("MiniIOMobileFramebuffer: panel rate: %s\n", why);
		return false;
	}
	still.slows += slow;
	__atomic_store_n(&still.slow, slow, __ATOMIC_RELEASE);
	return true;
}

/* Only the explicit rate transaction and final handoff may change a pinned scan rate. */
static void
panel_rate(bool slow)
{
	if (!still_rate_fixed()) {
		(void) panel_rate_request(slow);
	}
}

/* Autorefresh off, REFRESH being its register as it is; dcs.lock held. MiCode's SM8750 command encoder takes the
 * external TE away meanwhile. */
static int
flip_pause_refresh(uint32_t refresh)
{
	uint32_t base = FLIP_INTF(flip.intf);
	uint32_t paused = refresh & ~FLIP_AUTOREFRESH_ENABLE;

	/* A touch can change the divider after the caller sampled it. Publish the pause
	 * under the same short lock as the divider writers, before touching TE. */
	if (still_ar.lock != NULL) {
		IOSimpleLockLock(still_ar.lock);
		if (flip_rd(base + FLIP_INTF_AUTOREFRESH) != refresh) {
			IOSimpleLockUnlock(still_ar.lock);
			return EBUSY;
		}
	}
	flip.probe_te = flip_rd(base + FLIP_INTF_TEAR_VSYNC);
	__atomic_store_n(&flip.probe_auto, refresh, __ATOMIC_RELEASE);
	if (still_ar.lock != NULL) {
		IOSimpleLockUnlock(still_ar.lock);
	}
	flip_wr(base + FLIP_INTF_TEAR_VSYNC, flip.probe_te & ~FLIP_EXTERNAL_TE);
	/* CTL_FLUSH can clear while the DSI host is still sending pixels. */
	if (dcs_rd(DSI_STATUS) & (DSI_STATUS_DMA_BUSY | DSI_STATUS_MDP_BUSY)) {
		flip_wr(base + FLIP_INTF_TEAR_VSYNC, flip.probe_te);
		if (flip_rd(base + FLIP_INTF_TEAR_VSYNC) != flip.probe_te) {
			return EIO;
		}
		__atomic_store_n(&flip.probe_auto, 0, __ATOMIC_RELEASE);
		return EBUSY;
	}
	flip_wr(base + FLIP_INTF_AUTOREFRESH, paused);
	flip_wr(base + FLIP_INTF_TEAR_VSYNC, flip.probe_te);
	if (flip_rd(base + FLIP_INTF_AUTOREFRESH) != paused || flip_rd(base + FLIP_INTF_TEAR_VSYNC) != flip.probe_te) {
		(void)flip_restore_autorefresh();
		return EIO;
	}
	if (dcs_rd(DSI_STATUS) & DSI_STATUS_MDP_BUSY) {
		return flip_restore_autorefresh() ? EBUSY : EIO;
	}
	return 0;
}

/* When the presenter, with no swap queued and the last one (LAST_FRAME) taken, has a step to do here; 0: none. */
static uint64_t
still_due(uint64_t last_frame)
{
	uint64_t since = __atomic_load_n(&still.since, __ATOMIC_RELAXED), wait;

	if (gStill == 0 || last_frame == 0 || !flip.ready || flip.intf != 1 || flip.needStart || dim.ready ||
	    dcs.state != DCS_READY) {
		return 0;
	}
	if (!still.paused && __atomic_load_n(&flip.probe_auto, __ATOMIC_ACQUIRE) == 0) {
		nanoseconds_to_absolutetime(STILL_PAUSE_MS * NSEC_PER_MSEC, &wait);
		since = MAX(since, last_frame);
	} else if (still.paused && !still.slow && !still_rate_fixed() && gStill >= 2) {
		nanoseconds_to_absolutetime(STILL_SLOW_MS * NSEC_PER_MSEC, &wait);
		since = MAX(since, __atomic_load_n(&still.busy, __ATOMIC_RELAXED));
	} else {
		return 0;                       /* all done, or paused for a screen that is off */
	}
	return since + wait;
}

/* The step still_due() announced; the presenter's thread, its fLock held. What cannot be done now is tried again. */
static void
still_step(void)
{
	uint32_t refresh;
	bool done = false;

	IOLockLock(dcs.lock);
	if (still.paused && !still_rate_fixed()) {
		if (still.touched == NULL) {
			__atomic_store_n(&still.touched, thread_call_allocate(still_touched, NULL), __ATOMIC_RELEASE);
		}
		panel_rate(still.touched != NULL);
		done = still.slow;
	} else if (__atomic_load_n(&flip.probe_auto, __ATOMIC_ACQUIRE) == 0) {
		refresh = flip_rd(FLIP_INTF(flip.intf) + FLIP_INTF_AUTOREFRESH);
		if ((refresh & FLIP_AUTOREFRESH_ENABLE) && !flip.pending &&
		    (flip_rd(FLIP_CTL(flip.ctl) + FLIP_CTL_FLUSH) & flip.flush) == 0 &&
		    (dcs_rd(DSI_STATUS) & DSI_STATUS_DMA_BUSY) == 0) {
			still.paused = flip_pause_refresh(refresh) == 0;
			still.pauses += still.paused;
			done = still.paused;
		}
	}
	if (!done) {
		__atomic_store_n(&still.since, mach_absolute_time(), __ATOMIC_RELAXED);
	}
	IOLockUnlock(dcs.lock);
}

/* A swap is about to be shown, the one before it having been shown at LAST_FRAME. */
static void
still_frame(uint64_t last_frame)
{
	uint64_t now = mach_absolute_time(), close;

	nanoseconds_to_absolutetime(STILL_CLOSE_MS * NSEC_PER_MSEC, &close);
	if (now - last_frame >= close) {
		return;
	}
	__atomic_store_n(&still.busy, now, __ATOMIC_RELAXED);
	if (still.slow && !still_rate_fixed()) {
		IOLockLock(dcs.lock);
		panel_rate(false);
		IOLockUnlock(dcs.lock);
	}
}

/*
 * Wave-65 dynamic idle refresh drop (120 -> 60 -> 30 Hz via FLIP_INTF_AUTOREFRESH divider,
 * immune to 1-20 Hz overlays, 60 Hz video hold, <1 us touch wake) & live 60/90/120 Hz switch.
 */
static uint64_t
still_ar_now_ms(void)
{
	uint64_t ns = 0;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / NSEC_PER_MSEC;
}

/* The sample, decision and write share this lock with touch and pause. No sleeps
 * or DCS commands under the spin lock. Never overwrite a powered-down register. */
static void
still_ar_apply_locked(uint32_t target)
{
	if ((target > 1u && !__atomic_load_n(&gFBIdleDrop, __ATOMIC_RELAXED)) ||
	    !flip.ready || flip.mdss == 0 || !(still_ar.base_reg & FLIP_AUTOREFRESH_ENABLE) ||
	    __atomic_load_n(&still_ar.cur_div, __ATOMIC_RELAXED) == target) {
		return;
	}
	if (__atomic_load_n(&flip.probe_auto, __ATOMIC_ACQUIRE) != 0u) {
		if (target == 1u) {
			still_ar.snap_pending = true;
		}
		return;
	}
	uint32_t reg = FLIP_INTF(flip.intf) + FLIP_INTF_AUTOREFRESH;
	uint32_t value = target == 1u ? still_ar.base_reg : (still_ar.base_reg & ~0xffffu) | target;
	flip_wr(reg, value);
	if (flip_rd(reg) != value) {
		return;
	}
	__atomic_store_n(&still_ar.cur_div, target, __ATOMIC_RELEASE);
	still_ar.snap_pending = false;
	if (target == 1u) {
		still_ar.snap_cnt++;
	} else if (target == 2u) {
		still_ar.d60_cnt++;
	} else {
		still_ar.d30_cnt++;
	}
}

static void
still_ar_snap_1x_fast(bool touch = false)
{
	if (still_ar.lock == NULL || (touch && !__atomic_load_n(&gFBIdleDrop, __ATOMIC_RELAXED))) {
		return;
	}
	IOSimpleLockLock(still_ar.lock);
	if (touch) {
		still_ar.touch_last_ms = still_ar_now_ms();
	}
	still_ar_apply_locked(1u);
	IOSimpleLockUnlock(still_ar.lock);
}

static void
still_ar_arm_timer(uint32_t delay_ms)
{
	uint64_t deadline = 0;

	if (still_ar.idle_call == NULL || __atomic_load_n(&gFBIdleDrop, __ATOMIC_RELAXED) == 0u) {
		return;
	}
	if (__atomic_exchange_n(&still_ar.idle_armed, 1u, __ATOMIC_ACQ_REL) != 0u) {
		return;
	}
	if (delay_ms < 250u) {
		delay_ms = 250u;
	}
	clock_interval_to_deadline(delay_ms, NSEC_PER_MSEC, &deadline);
	(void) thread_call_enter_delayed(still_ar.idle_call, deadline);
}

static inline uint64_t
still_ar_elapsed(uint64_t now, uint64_t last)
{
	return last == 0 ? 60000ULL : (now > last ? now - last : 0u);
}

static void
still_ar_idle_cb(thread_call_param_t p0 __unused, thread_call_param_t p1 __unused)
{
	__atomic_store_n(&still_ar.idle_armed, 0u, __ATOMIC_RELEASE);
	if (!flip.ready || still_ar.lock == NULL || dcs.lock == NULL) {
		return;
	}
	IOLockLock(dcs.lock);
	IOSimpleLockLock(still_ar.lock);
	uint64_t now = still_ar_now_ms();
	uint64_t touch = still_ar_elapsed(now, still_ar.touch_last_ms);
	uint64_t active = still_ar_elapsed(now, still_ar.tr.last_active_ms);
	uint64_t mod = still_ar_elapsed(now, still_ar.tr.last_mod_ms);
	uint32_t hz = refreshHz();
	uint32_t enabled = __atomic_load_n(&gFBIdleDrop, __ATOMIC_RELAXED);
	uint32_t target = fb_w65_self_idle_div(enabled, hz, active, mod, touch, panel.asleep || panel.dark, false);
	still_ar_apply_locked(target);
	IOSimpleLockUnlock(still_ar.lock);
	IOLockUnlock(dcs.lock);

	if (enabled && target < fb_w65_max_idle_div(hz)) {
		uint64_t recent = touch < active ? touch : active;
		uint32_t threshold = target == 1u ? FB_W65_IDLE_STEP1_MS : FB_W65_IDLE_STEP2_MS;
		still_ar_arm_timer(recent < threshold ? (uint32_t)(threshold - recent + 50u) : 500u);
	}
}

static void
still_ar_init(void)
{
	uint32_t base = FLIP_INTF(flip.intf);

	if (still_ar.lock == NULL) {
		still_ar.lock = IOSimpleLockAlloc();
	}
	if (still_ar.idle_call == NULL) {
		still_ar.idle_call = thread_call_allocate(still_ar_idle_cb, NULL);
	}
	still_ar.base_reg = flip_rd(base + FLIP_INTF_AUTOREFRESH);
	still_ar.saved_vsync = flip_rd(base + FLIP_INTF_TEAR_VSYNC);
	__atomic_store_n(&still_ar.cur_div, 1u, __ATOMIC_RELEASE);
	if (!annibale_safe_graphics_boot() && dcs.lock != NULL && flip.intf == 1 && !flip.needStart) {
		PE_parse_boot_argn("fb_idle_drop", &gFBIdleDrop, sizeof(gFBIdleDrop));
	}
}

static void
still_note_flip_fast(void)
{
	if (still_ar.lock == NULL || !flip.ready || !__atomic_load_n(&gFBIdleDrop, __ATOMIC_RELAXED)) {
		return;
	}
	IOSimpleLockLock(still_ar.lock);
	uint32_t promo = fb_w65_track_flip(&still_ar.tr, still_ar_now_ms());
	uint32_t div = __atomic_load_n(&still_ar.cur_div, __ATOMIC_RELAXED);
	if (promo >= 2u) {
		still_ar_apply_locked(1u);
	} else if (promo == 1u && div > 2u) {
		still_ar_apply_locked(2u);
	}
	IOSimpleLockUnlock(still_ar.lock);
	if (promo != 0u || div < fb_w65_max_idle_div(refreshHz())) {
		still_ar_arm_timer(FB_W65_IDLE_STEP1_MS);
	}
}

/* dcs.lock held. A live switch is committed only after both register readback
 * and the measured frame cadence agree. A failed attempt leaves the old mode. */
static int
still_switch_locked(uint32_t target_hz)
{
	if (!flip.ready || !dcs.dsi || dcs.state != DCS_READY || flip.intf != 1 || flip.needStart ||
	    still_ar.lock == NULL || !(still_ar.base_reg & FLIP_AUTOREFRESH_ENABLE)) {
		return ENOTSUP;
	}
	if (panel.asleep || panel.dark || (!still.paused && __atomic_load_n(&flip.probe_auto, __ATOMIC_ACQUIRE))) {
		return EBUSY;
	}
	if (still.paused && !flip_restore_autorefresh()) {
		return EIO;
	}
	still_ar_snap_1x_fast();
	if (__atomic_load_n(&still_ar.cur_div, __ATOMIC_ACQUIRE) != 1u) {
		return EIO;
	}
	uint32_t reg = FLIP_INTF(flip.intf) + FLIP_INTF_TEAR_VSYNC;
	uint32_t before = flip_rd(reg);
	uint32_t next = fb_w65_vsync_cnt_for_hz(still_ar.saved_vsync, target_hz);
	bool was_slow = still.slow;
	if (!panel_rate_request(target_hz == 60u)) {
		return EIO;
	}
	flip_wr(reg, next);
	uint64_t began = still_ar_now_ms();
	uint32_t first = dcs_frames();
	IOSleep(100);
	uint32_t frames = dcs_frames() - first;
	uint64_t elapsed = still_ar_now_ms() - began;
	if (flip_rd(reg) != next || !fb_w65_refresh_matches(frames, elapsed, target_hz)) {
		flip_wr(reg, before);
		if (!panel_rate_request(was_slow) || flip_rd(reg) != before) {
			IOLog("MiniIOMobileFramebuffer: could not restore previous panel rate\n");
		}
		return EIO;
	}
	__atomic_store_n(&still.fixed_hz, target_hz, __ATOMIC_RELEASE);
	return 0;
}

static int
still_set_refresh_hz(uint32_t target_hz)
{
	if (target_hz != 60u && target_hz != 90u && target_hz != 120u) {
		return EINVAL;
	}
	if (dcs.lock == NULL || annibale_safe_graphics_boot()) {
		return ENOTSUP;
	}
	IOLockLock(dcs.lock);
	int error = still_switch_locked(target_hz);
	IOLockUnlock(dcs.lock);
	return error;
}
