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
	uint64_t        since;          /* no earlier than this is anything done, whenever the last frame was */
	uint64_t        busy;           /* the last of two close frames, or a finger */
	bool            paused;         /* flip.probe_auto is ours: autorefresh is off for a picture that stands still */
	bool            slow;           /* the panel scans at 60 Hz */
	uint32_t        pauses, slows;
} still;

static bool
still_paused(void)
{
	return still.paused;
}

/* The panel's own refresh rate; dcs.lock held. */
static void
panel_rate(bool slow)
{
	uint32_t word = 0x80150000u | (slow ? PANEL_RATE_60 : PANEL_RATE_120);  /* last packet; 0x15, one parameter */
	const char * why;

	if (still.slow == slow) {
		return;
	}
	why = dcs_send(&word, 1, 4);
	if (why != NULL) {
		IOLog("MiniIOMobileFramebuffer: panel rate: %s\n", why);
		return;
	}
	still.slows += slow;
	__atomic_store_n(&still.slow, slow, __ATOMIC_RELEASE);
}

/* Autorefresh off, REFRESH being its register as it is; dcs.lock held. MiCode's SM8750 command encoder takes the
 * external TE away meanwhile. */
static int
flip_pause_refresh(uint32_t refresh)
{
	uint32_t base = FLIP_INTF(flip.intf);
	uint32_t paused = refresh & ~FLIP_AUTOREFRESH_ENABLE;

	flip.probe_te = flip_rd(base + FLIP_INTF_TEAR_VSYNC);
	__atomic_store_n(&flip.probe_auto, refresh, __ATOMIC_RELEASE);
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
	} else if (still.paused && !still.slow && gStill >= 2) {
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
	if (still.paused) {
		if (still.touched == NULL) {
			still.touched = thread_call_allocate(still_touched, NULL);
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
	if (still.slow) {
		IOLockLock(dcs.lock);
		panel_rate(false);
		IOLockUnlock(dcs.lock);
	}
}
