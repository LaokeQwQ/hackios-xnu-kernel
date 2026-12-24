/* kern.annibale display controls and readouts. Included by MiniIOMobileFramebuffer.cpp. */

SYSCTL_DECL(_kern_annibale);

static int
fb_overlay_control SYSCTL_HANDLER_ARGS
{
	IOMobileFramebuffer *owner = gFBInstance;
	int value = 0;
	if (owner != NULL) {
		IOLockLock(owner->fLock);
		value = owner->fOverlay.power_page ? 2 : (int)owner->fOverlay.enabled;
		IOLockUnlock(owner->fLock);
	}
	int changed = 0;
	int error = sysctl_io_number(req, value, sizeof(value), &value, &changed);

	if (error != 0 || !changed) {
		return error;
	}
	if (owner == NULL) {
		return ENOTSUP;
	}
	IOLockLock(owner->fLock);
	error = owner->overlaySetMode(value);
	IOLockUnlock(owner->fLock);
	return error;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, fb_overlay, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, fb_overlay_control, "I", "0 off, 1 performance, 2 observed battery discharge and display requests");


static int
fb_overlay_orientation_control SYSCTL_HANDLER_ARGS
{
	IOMobileFramebuffer *owner = gFBInstance;
	int value = owner != NULL ? (int)owner->fOverlay.interface_orientation : 0;
	int changed = 0;
	int error = sysctl_io_number(req, value, sizeof(value), &value, &changed);

	if (error != 0 || !changed) {
		return error;
	}
	if (owner == NULL) {
		return ENOTSUP;
	}
	if (value < 0 || value > FB_OVERLAY_ORIENTATION_LANDSCAPE_LEFT) {
		return EINVAL;
	}
	IOLockLock(owner->fLock);
	owner->overlaySetInterfaceOrientation((uint32_t)value);
	IOLockUnlock(owner->fLock);
	return 0;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, fb_orientation, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, fb_overlay_orientation_control, "I", "Interface orientation for the framebuffer performance overlay");

static int
fb_display_activity SYSCTL_HANDLER_ARGS
{
	char text[384];
	uint32_t gdsc = 0, ahb = 0, mdp = 0, frames = 0, tear = 0, autorefresh = 0;
	bool readable = false;
	uint32_t intf = __atomic_load_n(&gFBIdleProbeIntf, __ATOMIC_ACQUIRE);

	if (intf != 0) {
		gdsc = *(volatile uint32_t *)(flip.dispcc + FLIP_DISP_GDSCR);
		ahb = *(volatile uint32_t *)(flip.dispcc + FLIP_DISP_AHB_CBCR);
		mdp = *(volatile uint32_t *)(flip.dispcc + FLIP_DISP_MDP_CBCR);
		/* MDSS register reads require a powered domain and running register clocks. */
		if (flip.mdss != 0 && intf >= 1 && intf <= 2 &&
		    (gdsc >> 31) != 0 && ((ahb | mdp) >> 31) == 0) {
			uint32_t base = FLIP_INTF(intf);
			frames = flip_rd(base + FLIP_INTF_FRAME_COUNT);
			tear = flip_rd(base + FLIP_INTF_TEAR_COUNT);
			autorefresh = flip_rd(base + FLIP_INTF_AUTOREFRESH);
			readable = true;
		}
	}
	int n = snprintf(text, sizeof(text), "vsync_ticks=%llu vsync_sent=%llu dcs_mode=%u brightness_requested=%u brightness_sent=%u",
	    (unsigned long long)__atomic_load_n(&gFBVSyncTicks, __ATOMIC_RELAXED),
	    (unsigned long long)__atomic_load_n(&gFBVSyncNotifications, __ATOMIC_RELAXED), gDcs,
	    MiniIOMobileFramebufferDCSWanted(), __atomic_load_n(&dcs.sent, __ATOMIC_RELAXED));
	if (n < 0 || (size_t)n >= sizeof(text)) {
		return EOVERFLOW;
	}
	int m = snprintf(text + n, sizeof(text) - (size_t)n,
	    " mdss_readable=%u intf=%u gdsc=%u ahb=%u mdp=%u frames=%u tear=%u autorefresh=%u paused=%u/%u slow=%u/%u",
	    (unsigned)readable, intf, gdsc, ahb, mdp, frames, tear, autorefresh, still.paused, still.pauses, still.slow, still.slows);
	if (m < 0 || (size_t)m >= sizeof(text) - (size_t)n) {
		return EOVERFLOW;
	}
	return SYSCTL_OUT(req, text, (size_t)n + (size_t)m + 1);
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, display_activity, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, fb_display_activity, "A", "Framebuffer notifications and DCS brightness values");

/* The panel at its full rate, refreshed or not, and the presenter to look again when it stands still. */
static void
still_over(IOMobileFramebuffer * fb, bool refresh)
{
	IOLockLock(dcs.lock);
	panel_rate(false);
	if (refresh && still.paused) {
		flip_restore_autorefresh();
	}
	__atomic_store_n(&still.busy, mach_absolute_time(), __ATOMIC_RELAXED);
	IOLockUnlock(dcs.lock);
	IOLockLock(fb->fSwapLock);
	IOLockWakeup(fb->fSwapLock, fb->fSwap, false);
	IOLockUnlock(fb->fSwapLock);
}

static void
still_touched(thread_call_param_t, thread_call_param_t)
{
	if (gFBInstance != NULL) {
		still_over(gFBInstance, false);
	}
}

/* annibale_input.c, a finger on the glass. */
extern "C" void
MiniIOMobileFramebufferTouched(void)
{
	if (__atomic_load_n(&still.slow, __ATOMIC_ACQUIRE)) {
		thread_call_enter(still.touched);
	}
}

/* fb_still, set at run time: the panel starts from a full refresh again. */
static int
fb_still_control SYSCTL_HANDLER_ARGS
{
	int value = (int)gStill, changed = 0;
	int error = sysctl_io_number(req, value, sizeof(value), &value, &changed);

	if (error != 0 || !changed) {
		return error;
	}
	if (value < 0 || value > 2 || gFBInstance == NULL || dcs.lock == NULL) {
		return value < 0 || value > 2 ? EINVAL : ENOTSUP;
	}
	gStill = (uint32_t)value;
	IOLockLock(gFBInstance->fLock);
	still_over(gFBInstance, true);
	IOLockUnlock(gFBInstance->fLock);
	return 0;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, fb_still, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, fb_still_control, "I", "While the picture stands still: 1 stops sending it to the panel, 2 has the panel scan at 60 Hz too");

/* arg1: the value; arg2: the most it may be. */
static int
fb_frameinfo_control SYSCTL_HANDLER_ARGS
{
	uint32_t *at = (uint32_t *)arg1;
	int value = (int)*at, changed = 0;
	int error = sysctl_io_number(req, value, sizeof(value), &value, &changed);

	if (error != 0 || !changed) {
		return error;
	}
	if (gFBInstance == NULL || !gFBInstance->fFrameInfoOffered) {
		return ENOTSUP;
	}
	if (value < 0 || value > arg2) {
		return EINVAL;
	}
	__atomic_store_n(at, (uint32_t)value, __ATOMIC_RELAXED);
	return 0;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, fb_frameinfo, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    &gFrameInfo, 1, fb_frameinfo_control, "I", "Tell the window server when each swap reached the panel");
SYSCTL_PROC(_kern_annibale, OID_AUTO, fb_frameinfo_hold, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    &gFrameInfoHold, 1, fb_frameinfo_control, "I", "Hold a swap that is ready early back until its refresh");
SYSCTL_PROC(_kern_annibale, OID_AUTO, fb_frameinfo_lead_us, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    &gFrameInfoLeadUs, FRAME_INFO_LEAD_MAX_US, fb_frameinfo_control, "I",
    "How long before the panel takes a frame the window server's heartbeat falls");

static int
fb_frameinfo_state SYSCTL_HANDLER_ARGS
{
	IOMobileFramebuffer *owner = gFBInstance;
	char text[160];
	unsigned clients = 0;

	for (unsigned i = 0; owner != NULL && i < FRAME_INFO_CLIENTS; i++) {
		clients += owner->fFrameInfoClients[i] != NULL;
	}
	int n = snprintf(text, sizeof(text), "offered=%u clients=%u sent=%llu unsent=%llu lead_us=%u period_ns=%llu start_ticks=%u",
	    owner != NULL && owner->fFrameInfoOffered, clients,
	    (unsigned long long)__atomic_load_n(&gFrameInfoSent, __ATOMIC_RELAXED),
	    (unsigned long long)__atomic_load_n(&gFrameInfoUnsent, __ATOMIC_RELAXED), gFrameInfoLeadUs,
	    (unsigned long long)micros(fbPanel.period * 1000), fbPanel.start);
	return n < 0 || (size_t)n >= sizeof(text) ? EOVERFLOW : SYSCTL_OUT(req, text, (size_t)n + 1);
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, fb_frameinfo_state, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, fb_frameinfo_state, "A", "Frame-info notifications and the panel's refresh period");

static int
fb_autorefresh_probe SYSCTL_HANDLER_ARGS
{
	int value = 0, changed = 0;
	int error = sysctl_io_number(req, value, sizeof(value), &value, &changed);
	if (error != 0 || !changed) {
		return error;
	}
	if (value < 1 || value > 4) {
		return EINVAL;
	}
	IOMobileFramebuffer *owner = gFBInstance;
	if (gFBIdleProbe != 2 || owner == NULL || dcs.lock == NULL) {
		return ENOTSUP;
	}
	IOLockLock(owner->fLock);
	IOLockLock(dcs.lock);
	if (value == 4) {
		error = flip_resume_probe_locked("manual", true) ? 0 : EIO;
	} else {
		static const unsigned pause_seconds[] = {0, 8, 80};
		unsigned seconds = pause_seconds[value - 1];
		error = seconds != 0 && !owner->fPowerOffRequested ? EBUSY : flip_probe_autorefresh(seconds);
	}
	IOLockUnlock(dcs.lock);
	IOLockUnlock(owner->fLock);
	return error;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, display_autorefresh_probe, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, fb_autorefresh_probe, "I", "fb_idle_probe=2: 1 samples a short pause; 2 and 3 pause up to 8 and 80 seconds; 4 resumes");
