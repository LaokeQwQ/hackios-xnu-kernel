/* kern.annibale display controls and readouts. Included by MiniIOMobileFramebuffer.cpp. */

SYSCTL_DECL(_kern_annibale);

extern "C" int annibale_backlight_format_cap(char * buf, size_t size);
extern "C" int annibale_backlight_thermal_test_get(void);
extern "C" int annibale_backlight_thermal_test_set(int temp_c);

static int
fb_overlay_control SYSCTL_HANDLER_ARGS
{
	IOMobileFramebuffer *owner = gFBInstance;
	bool items = arg2 == FB_OVERLAY_ALL;
	int value = owner == NULL ? 0 : (int)__atomic_load_n(
	    items ? &owner->fOverlay.items : &owner->fOverlay.mode, __ATOMIC_ACQUIRE);
	int changed = 0;
	int error = sysctl_io_number(req, value, sizeof(value), &value, &changed);

	if (error != 0 || !changed) {
		return error;
	}
	if (owner == NULL) {
		return ENOTSUP;
	}
	if (value < 0 || value > arg2) {
		return EINVAL;
	}
	IOLockLock(owner->fLock);
	error = fb_overlay_configure(owner, items ? owner->fOverlay.mode : (uint32_t)value,
	    items ? (uint32_t)value : owner->fOverlay.items);
	IOLockUnlock(owner->fLock);
	return error;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, fb_overlay, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, FB_OVERLAY_MODE_USAGE, fb_overlay_control, "I", "Framebuffer overlay (0=off, 1=full, 2=compact, 3=usage)");

SYSCTL_PROC(_kern_annibale, OID_AUTO, fb_overlay_items, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, FB_OVERLAY_ALL, fb_overlay_control, "I",
    "Overlay mask (0=mode default, bits 0..7: FPS, timing, CPU, GPU, memory, temperature, power, charging)");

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
	char text[512];
	uint32_t gdsc = 0, ahb = 0, mdp = 0, frames = 0, tear = 0, autorefresh = 0;
	bool readable = false;
	uint32_t intf = __atomic_load_n(&gFBIdleProbeIntf, __ATOMIC_ACQUIRE);
	IOMobileFramebuffer *owner = gFBInstance;
	unsigned relbuf_clients = 0;

	for (unsigned i = 0; owner != NULL && i < FRAME_INFO_CLIENTS; i++) {
		relbuf_clients += __atomic_load_n(&owner->fRelbufClients[i], __ATOMIC_RELAXED) != NULL;
	}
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
	int32_t ctrl = MiniIOMobileFramebufferDCSCtrlDisplay();
	int n = snprintf(text, sizeof(text), "vsync_ticks=%llu vsync_sent=%llu dcs_mode=%u brightness_requested=%u brightness_sent=%u",
	    (unsigned long long)__atomic_load_n(&gFBVSyncTicks, __ATOMIC_RELAXED),
	    (unsigned long long)__atomic_load_n(&gFBVSyncNotifications, __ATOMIC_RELAXED), gDcs,
	    MiniIOMobileFramebufferDCSWanted(), __atomic_load_n(&dcs.sent, __ATOMIC_RELAXED));
	if (n < 0 || (size_t)n >= sizeof(text)) {
		return EOVERFLOW;
	}
	int m = snprintf(text + n, sizeof(text) - (size_t)n,
	    " ctrl=%d mdss_readable=%u intf=%u gdsc=%u ahb=%u mdp=%u frames=%u tear=%u autorefresh=%u paused=%u/%u slow=%u/%u"
	    " relbuf_clients=%u relbuf_sent=%llu relbuf_dropped=%llu hbm=%u hbm_rej=%u",
	    ctrl, (unsigned)readable, intf, gdsc, ahb, mdp, frames, tear, autorefresh,
	    still.paused, still.pauses, still.slow, still.slows, relbuf_clients,
	    (unsigned long long)__atomic_load_n(&gRelbufSent, __ATOMIC_RELAXED),
	    (unsigned long long)__atomic_load_n(&gRelbufDropped, __ATOMIC_RELAXED),
	    MiniIOMobileFramebufferDCSHbmActive() ? 1u : 0u,
	    MiniIOMobileFramebufferDCSHbmRejected());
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
	if (!panel.asleep && !panel.dark) {
		panel_rate(false);
		if (refresh && (still.paused || (!fb->fPowerOffRequested && flip.probe_deadline == 0 &&
		    __atomic_load_n(&flip.probe_auto, __ATOMIC_ACQUIRE) != 0))) {
			flip_restore_autorefresh();
		}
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
	still_ar_snap_1x_fast(true);
	if (__atomic_load_n(&still.slow, __ATOMIC_ACQUIRE) && !still_rate_fixed()) {
		thread_call_t call = __atomic_load_n(&still.touched, __ATOMIC_ACQUIRE);
		if (call != NULL) {
			thread_call_enter(call);
		}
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
fb_relbuf_control SYSCTL_HANDLER_ARGS
{
	uint32_t *at = (uint32_t *)arg1;
	int value = (int)__atomic_load_n(at, __ATOMIC_RELAXED), changed = 0;
	int error = sysctl_io_number(req, value, sizeof(value), &value, &changed);

	if (error != 0 || !changed) {
		return error;
	}
	if (gFBInstance == NULL || !gFBInstance->fRelbufOffered) {
		return ENOTSUP;
	}
	if (value < 0 || value > arg2) {
		return EINVAL;
	}
	__atomic_store_n(at, (uint32_t)value, __ATOMIC_RELAXED);
	return 0;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, fb_relbuf, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    &gFBRelbuf, 1, fb_relbuf_control, "I", "Deliver type-7 RelbufInfo notifications when offered at boot");
SYSCTL_PROC(_kern_annibale, OID_AUTO, fb_relbuf_phase, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    &gRelbufPhase, 1, fb_relbuf_control, "I", "RelbufInfo t1 phase: 0 hardware latch, 1 FrameInfo shown");

static int
bl_nits_cap_state SYSCTL_HANDLER_ARGS
{
	char text[192];
	int n = annibale_backlight_format_cap(text, sizeof(text));

	return n < 0 || (size_t)n >= sizeof(text) ? EOVERFLOW : SYSCTL_OUT(req, text, (size_t)n + 1);
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, bl_nits_cap, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, bl_nits_cap_state, "A", "Backlight thermal and userland nits caps");

static int
bl_thermal_test_control SYSCTL_HANDLER_ARGS
{
	int value = annibale_backlight_thermal_test_get(), changed = 0;
	int error = sysctl_io_number(req, value, sizeof(value), &value, &changed);

	if (error != 0 || !changed) {
		return error;
	}
	if (value != -273 && (value < -40 || value > 100)) {
		return EINVAL;
	}
	return annibale_backlight_thermal_test_set(value);
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, bl_thermal_test_c, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, bl_thermal_test_control, "I", "Diagnostic board temperature override in C (-273 disables)");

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

#include "MiniFramebufferTrack3.h"

static uint32_t
fb_pcc_probe_rd(void *, uint32_t off)
{
	return flip_rd(off);
}

/* Strictly read-only SM8750 DPU 12.0 DSPP IGC/PCC/GC state snapshot (zero MMIO writes). */
static int
fb_pcc_probe_sysctl SYSCTL_HANDLER_ARGS
{
	char text[256];
	struct fb_pcc_probe_snapshot snap;

	memset(&snap, 0, sizeof(snap));
	if (dcs.lock != NULL) {
		IOLockLock(dcs.lock);
		if (!panel.asleep && !linkSleep.asleep && flip.ready && flip.mdss != 0 &&
		    flip.dispcc != 0 && flip.ctl < FB_DPU_CTL_COUNT) {
			uint32_t gdsc = *(volatile uint32_t *)(flip.dispcc + FLIP_DISP_GDSCR);
			uint32_t ahb = *(volatile uint32_t *)(flip.dispcc + FLIP_DISP_AHB_CBCR);
			uint32_t mdp = *(volatile uint32_t *)(flip.dispcc + FLIP_DISP_MDP_CBCR);
			if ((gdsc >> 31) != 0 && ((ahb | mdp) >> 31) == 0) {
				struct fb_pcc_mmio_ops ops = { fb_pcc_probe_rd, NULL, NULL };
				(void)fb_pcc_probe_read_only(&ops, flip.ctl, &snap);
			}
		}
		IOLockUnlock(dcs.lock);
	}
	int n = snprintf(text, sizeof(text),
	    "valid=%u ctl=%u dspp=0x%x igc=%#x,%#x,%#x,%#x pcc=%#x,%#x,%#x,%#x gc=%#x,%#x,%#x,%#x",
	    (unsigned)snap.valid, snap.ctl, snap.dspp_mask,
	    snap.igc_ctrl[0], snap.igc_ctrl[1], snap.igc_ctrl[2], snap.igc_ctrl[3],
	    snap.pcc_en[0], snap.pcc_en[1], snap.pcc_en[2], snap.pcc_en[3],
	    snap.gc_ctrl[0], snap.gc_ctrl[1], snap.gc_ctrl[2], snap.gc_ctrl[3]);
	if (n < 0 || (size_t)n >= sizeof(text)) {
		return EOVERFLOW;
	}
	return SYSCTL_OUT(req, text, (size_t)n + 1);
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, fb_pcc_probe, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, fb_pcc_probe_sysctl, "A", "Read-only SM8750 DPU 12.0 DSPP IGC/PCC/GC state snapshot");

static int
fb_pcc_control SYSCTL_HANDLER_ARGS
{
	IOMobileFramebuffer *owner = gFBInstance;
	int value = (int)fb_pcc_mode_get();
	int changed = 0;
	int error = sysctl_io_number(req, value, sizeof(value), &value, &changed);

	if (error != 0 || !changed) {
		return error;
	}
	if (value < 0 || value > 3) {
		return EINVAL;
	}
	if (owner == NULL) {
		return ENOTSUP;
	}
	IOLockLock(owner->fLock);
	fb_pcc_ensure_init();
	__atomic_store_n(&gFBPccMode, (uint32_t)value, __ATOMIC_RELEASE);
	fb_pcc_apply_tunable_locked((uint32_t)value);
	bool wake_swap = fb_pcc_apply_now_locked(owner->fPowerOffRequested);
	if (wake_swap && owner->fSwapLock != NULL) {
		IOLockLock(owner->fSwapLock);
		IOLockWakeup(owner->fSwapLock, owner->fSwap, false);
		IOLockUnlock(owner->fSwapLock);
	}
	IOLockUnlock(owner->fLock);
	return 0;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, fb_pcc, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, fb_pcc_control, "I", "SM8750 DPU 12.0 DSPP PCC color matrix mode (0=off, 1=auto, 2=sRGB, 3=linear)");

static int32_t
fb_s3132_to_permille(int64_t v)
{
	const int64_t lim = 100LL * FB_MATRIX_S3132_ONE;
	if (v >= lim) {
		return 100000;
	}
	if (v <= -lim) {
		return -100000;
	}
	__int128 scaled = (__int128)v * 1000;
	__int128 half = (__int128)FB_MATRIX_S3132_ONE / 2;
	__int128 q = (scaled >= 0) ? ((scaled + half) >> 32) : -((-scaled + half) >> 32);
	return (int32_t)q;
}

static int
fb_color_matrix_state SYSCTL_HANDLER_ARGS
{
	IOMobileFramebuffer *owner = gFBInstance;
	int64_t m[FB_MATRIX_ELEMENTS];
	uint32_t mode = 0, ctl = 0, dspp_mask = 0;
	bool hw_ready = false, hw_active = false, eff_linear = false, dirty = false;
	uint64_t set_calls = 0, set_color_calls = 0, hw_writes = 0, hw_bypasses = 0;
	char text[256];

	fb_matrix_fill_identity(m);
	if (owner != NULL) {
		IOLockLock(owner->fLock);
		fb_pcc_ensure_init();
		mode = fb_pcc_mode_get();
		hw_ready = gColorPCC.hw_ready;
		hw_active = gColorPCC.hw_active;
		eff_linear = fb_color_pcc_effective_linear(&gColorPCC);
		ctl = gColorPCC.ctl;
		dspp_mask = gColorPCC.dspp_mask;
		dirty = gColorPCC.dirty;
		set_calls = gColorPCC.set_calls;
		set_color_calls = gColorPCC.set_color_calls;
		hw_writes = gColorPCC.hw_writes;
		hw_bypasses = gColorPCC.hw_bypasses;
		memcpy(m, gColorPCC.stored[FB_MATRIX_TYPE_COLOR], sizeof(m));
		IOLockUnlock(owner->fLock);
	}
	int n = snprintf(text, sizeof(text),
	    "mode=%u ready=%u active=%u linear=%u ctl=%u dspp=0x%x dirty=%u set=%llu color=%llu wr=%llu byp=%llu "
	    "m9=%d,%d,%d;%d,%d,%d;%d,%d,%d",
	    mode, (unsigned)hw_ready, (unsigned)hw_active, (unsigned)eff_linear, ctl, dspp_mask, (unsigned)dirty,
	    (unsigned long long)set_calls, (unsigned long long)set_color_calls,
	    (unsigned long long)hw_writes, (unsigned long long)hw_bypasses,
	    fb_s3132_to_permille(m[0]), fb_s3132_to_permille(m[1]), fb_s3132_to_permille(m[2]),
	    fb_s3132_to_permille(m[3]), fb_s3132_to_permille(m[4]), fb_s3132_to_permille(m[5]),
	    fb_s3132_to_permille(m[6]), fb_s3132_to_permille(m[7]), fb_s3132_to_permille(m[8]));
	if (n < 0 || (size_t)n >= sizeof(text)) {
		return EOVERFLOW;
	}
	return SYSCTL_OUT(req, text, (size_t)n + 1);
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, fb_color_matrix, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, fb_color_matrix_state, "A", "IOMobileFramebufferSetMatrix(9) state and SM8750 DSPP PCC counters");

static void
fb_island_apply_locked(IOMobileFramebuffer * owner)
{
	bool wake_swap = false;

	gFBIslandCfg.gen++;
	if (dcs.lock != NULL) {
		IOLockLock(dcs.lock);
		if (!panel.asleep && !panel.dark && !linkSleep.asleep) {
			/* Keep dcs.lock held across autorefresh restore and DPU MMIO so link_sleep_due() cannot gate clocks. */
			panel_rate(false);
			if (still.paused || (!owner->fPowerOffRequested && flip.probe_deadline == 0 &&
			    __atomic_load_n(&flip.probe_auto, __ATOMIC_ACQUIRE) != 0)) {
				flip_restore_autorefresh();
			}
			__atomic_store_n(&still.busy, mach_absolute_time(), __ATOMIC_RELAXED);
			(void)fbd_island_reconfigure();
			wake_swap = true;
		}
		IOLockUnlock(dcs.lock);
	} else {
		(void)fbd_island_reconfigure();
	}
	if (wake_swap) {
		IOLockLock(owner->fSwapLock);
		IOLockWakeup(owner->fSwapLock, owner->fSwap, false);
		IOLockUnlock(owner->fSwapLock);
	}
	owner->islandMask(&owner->fIsland, owner->fPanelWidth, owner->fPanelHeight);
	if (owner->fIslandCopy.gw != 0 && owner->fIslandCopy.gh != 0) {
		owner->islandMask(&owner->fIslandCopy, owner->fIslandCopy.gw, owner->fIslandCopy.gh);
	}
	owner->fAllChangedSeq = ++owner->fRowSeq;
	flip.stale0 = 0;
	flip.stale1 = (int32_t)flip.rows;
}

static int
fb_island_control SYSCTL_HANDLER_ARGS
{
	IOMobileFramebuffer *owner = gFBInstance;
	int value = 0;
	int changed = 0;

	if (owner != NULL) {
		IOLockLock(owner->fLock);
		value = gFBIslandCfg.enabled ? 1 : 0;
		IOLockUnlock(owner->fLock);
	} else {
		value = gFBIslandCfg.enabled ? 1 : 0;
	}
	int error = sysctl_io_number(req, value, sizeof(value), &value, &changed);
	if (error != 0 || !changed) {
		return error;
	}
	if (value < 0 || value > 1) {
		return EINVAL;
	}
	if (owner == NULL) {
		return ENOTSUP;
	}
	IOLockLock(owner->fLock);
	gFBIslandCfg.enabled = (value != 0);
	fb_island_apply_locked(owner);
	IOLockUnlock(owner->fLock);
	return 0;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, fb_island, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, fb_island_control, "I", "Enable (1) or disable (0) the resting Dynamic Island black mask");

static int
fb_island_rect_control SYSCTL_HANDLER_ARGS
{
	IOMobileFramebuffer *owner = gFBInstance;
	char buf[64];
	struct fb_island_config cur;

	if (owner != NULL) {
		IOLockLock(owner->fLock);
		cur = gFBIslandCfg;
		IOLockUnlock(owner->fLock);
	} else {
		cur = gFBIslandCfg;
	}
	int n = snprintf(buf, sizeof(buf), "%d,%d,%d,%d,%d", cur.x, cur.y, cur.w, cur.h, cur.r);
	if (n < 0 || (size_t)n >= sizeof(buf)) {
		return EOVERFLOW;
	}
	if (req->newptr == USER_ADDR_NULL) {
		return SYSCTL_OUT(req, buf, (size_t)n + 1);
	}
	int error = SYSCTL_OUT(req, buf, (size_t)n + 1);
	if (error != 0) {
		return error;
	}
	if (req->newlen == 0 || req->newlen >= sizeof(buf)) {
		return EINVAL;
	}
	char in[64];
	memset(in, 0, sizeof(in));
	error = SYSCTL_IN(req, in, req->newlen);
	if (error != 0) {
		return error;
	}
	in[req->newlen] = '\0';
	for (size_t i = 0; i + 1 < req->newlen; i++) {
		if (in[i] == '\0') {
			return EINVAL;
		}
	}
	if (owner == NULL) {
		return ENOTSUP;
	}
	IOLockLock(owner->fLock);
	struct fb_island_config next = gFBIslandCfg;
	if (!fb_island_parse_rect(in, &next)) {
		IOLockUnlock(owner->fLock);
		return EINVAL;
	}
	gFBIslandCfg = next;
	fb_island_apply_locked(owner);
	IOLockUnlock(owner->fLock);
	return 0;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, fb_island_rect, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, fb_island_rect_control, "A", "Dynamic Island black mask geometry x,y,w,h,r in display pixels or 'default'");

static int
fb_idle_drop_control SYSCTL_HANDLER_ARGS
{
	int value = (int) __atomic_load_n(&gFBIdleDrop, __ATOMIC_RELAXED), changed = 0;
	int error = sysctl_io_number(req, value, sizeof(value), &value, &changed);

	if (error != 0 || !changed) {
		return error;
	}
	if (value != 0 && value != 1) {
		return EINVAL;
	}
	if (value != 0 && (!flip.ready || dcs.lock == NULL || still_ar.lock == NULL || still_ar.idle_call == NULL ||
	    flip.intf != 1 || flip.needStart || annibale_safe_graphics_boot())) {
		return ENOTSUP;
	}
	__atomic_store_n(&gFBIdleDrop, (uint32_t) value, __ATOMIC_RELEASE);
	if (value == 0) {
		(void) still_ar_snap_1x_fast();
	} else {
		still_ar_arm_timer(500u);
	}
	return 0;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, fb_idle_drop, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, fb_idle_drop_control, "I", "Wave-65 dynamic idle refresh drop (0=off, 1=120/60/30Hz)");

static int
fb_refresh_hz_control SYSCTL_HANDLER_ARGS
{
	int value = (int) refreshHz(), changed = 0;
	int error = sysctl_io_number(req, value, sizeof(value), &value, &changed);

	if (error != 0 || !changed) {
		return error;
	}
		int result = still_set_refresh_hz((uint32_t) value);
	if (result == 0 && gFBInstance != NULL) {
		IOLockLock(gFBInstance->fSwapLock);
		IOLockWakeup(gFBInstance->fSwapLock, gFBInstance->fSwap, false);
		IOLockUnlock(gFBInstance->fSwapLock);
	}
	return result;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, fb_refresh_hz, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, fb_refresh_hz_control, "I", "Wave-65 live panel refresh rate (60, 90, 120 Hz)");

static int
fb_acl_control SYSCTL_HANDLER_ARGS
{
	int value = (int) __atomic_load_n(&gFBAclLevel, __ATOMIC_RELAXED), changed = 0;
	int error = sysctl_io_number(req, value, sizeof(value), &value, &changed);

	if (error != 0 || !changed) {
		return error;
	}
	if (value < 0 || value > 3) {
		return EINVAL;
	}
	if (dcs.lock == NULL) {
		return ENOTSUP;
	}
	IOLockLock(dcs.lock);
	bool ok = !panel.asleep && !panel.dark && dcs_set_acl_locked((uint32_t) value);
	if (ok) {
		__atomic_store_n(&gFBAclLevel, (uint32_t) value, __ATOMIC_RELEASE);
	}
	IOLockUnlock(dcs.lock);
	return ok ? 0 : EIO;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, fb_acl, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, fb_acl_control, "I", "Wave-65 OLED ACL level (0=off, 1=low, 2=mid, 3=high)");

static int
fb_low_floor_control SYSCTL_HANDLER_ARGS
{
	int value = (int) __atomic_load_n(&gFBLowFloor, __ATOMIC_RELAXED), changed = 0;
	int error = sysctl_io_number(req, value, sizeof(value), &value, &changed);

	if (error != 0 || !changed) {
		return error;
	}
	if (value != 0 && value != 1) {
		return EINVAL;
	}
	__atomic_store_n(&gFBLowFloor, (uint32_t) value, __ATOMIC_RELEASE);
	if (dcs.call != NULL && dcs.state == DCS_READY) {
		thread_call_enter(dcs.call);
	}
	return 0;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, fb_low_floor, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, fb_low_floor_control, "I", "Wave-65 OLED low-brightness floor (0=off, 1=smooth dark tail)");

static int
fb_outdoor_control(struct sysctl_req * req, bool mode)
{
	struct fb_w65_outdoor current;
	int error = annibale_backlight_outdoor(-1, -1, &current);
	if (error != 0) {
		return error;
	}
	int value = (int) (mode ? current.mode : current.lux_milli), changed = 0;
	error = sysctl_io_number(req, value, sizeof(value), &value, &changed);
	if (error != 0 || !changed) {
		return error;
	}
	if (value < 0 || (mode && value > 2)) {
		return EINVAL;
	}
	return annibale_backlight_outdoor(mode ? value : -1, mode ? -1 : value, NULL);
}

static int
fb_hbm_mode_control SYSCTL_HANDLER_ARGS
{
	return fb_outdoor_control(req, true);
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, fb_hbm_mode, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, fb_hbm_mode_control, "I", "Wave-65 outdoor HBM mode (0=off, 1=force, 2=auto)");

static int
fb_als_lux_control SYSCTL_HANDLER_ARGS
{
	return fb_outdoor_control(req, false);
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, fb_als_lux, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, fb_als_lux_control, "I", "Wave-65 ALS ambient light in milli-lux for outdoor HBM");

static int
fb_hbm_state_read SYSCTL_HANDLER_ARGS
{
	char text[224];
	struct fb_w65_outdoor current;
	int error = annibale_backlight_outdoor(-1, -1, &current);
	if (error != 0) {
		return error;
	}
	uint32_t snap = 0, d60 = 0, d30 = 0;
	if (still_ar.lock != NULL) {
		IOSimpleLockLock(still_ar.lock);
		snap = still_ar.snap_cnt;
		d60 = still_ar.d60_cnt;
		d30 = still_ar.d30_cnt;
		IOSimpleLockUnlock(still_ar.lock);
	}
	int n = snprintf(text, sizeof(text),
	    "hbm=%u therm_cap=%u boost=%u mode=%u lux=%u acl=%u dim=%u hz=%u ar_div=%u snap=%u d60=%u d30=%u",
	    current.policy.active ? 1u : 0u, current.policy.therm_capped ? 1u : 0u, current.policy.boost_dbv,
	    current.mode, current.lux_milli, __atomic_load_n(&dcs.acl_sent, __ATOMIC_ACQUIRE),
	    (unsigned) __atomic_load_n(&dcs.dim_byte_sent, __ATOMIC_ACQUIRE), refreshHz(),
	    __atomic_load_n(&still_ar.cur_div, __ATOMIC_ACQUIRE), snap, d60, d30);

	return n < 0 || (size_t) n >= sizeof(text) ? EOVERFLOW : SYSCTL_OUT(req, text, (size_t) n + 1);
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, fb_hbm_state, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, fb_hbm_state_read, "A", "Wave-65 HBM, ACL, dimming, and idle refresh state");

#include "MiniFramebufferSnapshot.inc"
