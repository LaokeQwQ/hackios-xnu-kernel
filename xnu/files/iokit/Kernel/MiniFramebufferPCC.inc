/*
 * SM8750 DPU 12.0 DSPP PCC v6.0 hardware integration for Night Shift and True Tone
 * (IOMobileFramebufferSetMatrix selector 55 / GetMatrix selector 54).
 *
 * Included by MiniFramebufferFlip.inc after MiniFramebufferStill.inc.
 * Locking order matches the rest of MiniIOMobileFramebuffer: fLock -> dcs.lock.
 */
#include "MiniFramebufferColorMatrix.h"

/*
 * Boot-arg default (read-only __DATA_CONST via TUNABLE) and writable runtime mode
 * (in __DATA, mutated by kern.annibale.fb_pcc sysctl):
 *   0 = store/get matrices only (explicit fb_pcc=0, boot_defaults=0, or safe graphics boot)
 *   1 = enabled (default on normal boot), auto-detect linear (IGC+GC on) vs sRGB gamma-aware encoding
 *   2 = enabled, force sRGB gamma-aware encoding
 *   3 = enabled, force direct linear s3.15 encoding
 */
static TUNABLE(uint32_t, gFBPccBoot, "fb_pcc", 1);
static uint32_t gFBPccMode;

static struct fb_color_pcc_state gColorPCC;
static bool gColorPCCInitialized;

static uint32_t
fb_pcc_mmio_rd(void *, uint32_t off)
{
	return flip_rd(off);
}

static void
fb_pcc_mmio_wr(void *, uint32_t off, uint32_t val)
{
	flip_wr(off, val);
}

static void
fb_pcc_apply_tunable_locked(uint32_t mode)
{
	bool enable = (mode != 0u);
	uint8_t space = (mode == 2u) ? FB_PCC_SPACE_SRGB :
	    ((mode == 3u) ? FB_PCC_SPACE_LINEAR : FB_PCC_SPACE_AUTO);
	fb_color_pcc_set_policy(&gColorPCC, enable, space);
}

static uint32_t
fb_pcc_mode_get(void)
{
	if (!__atomic_load_n(&gColorPCCInitialized, __ATOMIC_ACQUIRE)) {
		if (annibale_safe_graphics_boot()) {
			return 0u;
		}
		uint32_t boot_def = 1u;
		if (PE_parse_boot_argn("boot_defaults", &boot_def, sizeof(boot_def)) && boot_def == 0u) {
			uint32_t explicit_mode = 0u;
			if (!PE_parse_boot_argn("fb_pcc", &explicit_mode, sizeof(explicit_mode))) {
				return 0u;
			}
			return explicit_mode <= 3u ? explicit_mode : 0u;
		}
		return gFBPccBoot <= 3u ? gFBPccBoot : 0u;
	}
	uint32_t mode = __atomic_load_n(&gFBPccMode, __ATOMIC_ACQUIRE);
	return mode <= 3u ? mode : 0u;
}

static void
fb_pcc_ensure_init(void)
{
	if (!gColorPCCInitialized) {
		uint32_t boot_mode = fb_pcc_mode_get();
		fb_color_pcc_init(&gColorPCC);
		__atomic_store_n(&gFBPccMode, boot_mode, __ATOMIC_RELEASE);
		fb_pcc_apply_tunable_locked(boot_mode);
		__atomic_store_n(&gColorPCCInitialized, true, __ATOMIC_RELEASE);
	}
}

static bool
fb_pcc_mdss_awake_locked(void)
{
	if (!flip.ready || flip.mdss == 0 || flip.dispcc == 0 ||
	    panel.asleep || linkSleep.asleep || flip.ctl >= FB_DPU_CTL_COUNT) {
		return false;
	}
	uint32_t gdsc = *(volatile uint32_t *)(flip.dispcc + FLIP_DISP_GDSCR);
	uint32_t ahb = *(volatile uint32_t *)(flip.dispcc + FLIP_DISP_AHB_CBCR);
	uint32_t mdp = *(volatile uint32_t *)(flip.dispcc + FLIP_DISP_MDP_CBCR);
	return (gdsc >> 31) != 0 && ((ahb | mdp) >> 31) == 0;
}

/* Called once from flip_start() (strictly read-only probe, zero MMIO writes). */
static void
fb_pcc_attach(uint32_t ctl)
{
	fb_pcc_ensure_init();
	uint32_t mode = fb_pcc_mode_get();
	fb_pcc_apply_tunable_locked(mode);
	if (flip.mdss == 0 || ctl >= FB_DPU_CTL_COUNT) {
		return;
	}
	struct fb_pcc_mmio_ops ops = { fb_pcc_mmio_rd, NULL, NULL };
	if (fb_color_pcc_attach_hw(&gColorPCC, &ops, ctl)) {
		IOLog("MiniIOMobileFramebuffer: pcc: ctl%u dspp=0x%x linear=%u mode=%u\n",
		    gColorPCC.ctl, gColorPCC.dspp_mask, (unsigned)gColorPCC.hw_linear_detected,
		    (unsigned)mode);
	}
}

/* Called from flip_program() under fLock while display is awake; returns BIT(29) or 0. */
static uint32_t
fb_pcc_flip_prepare(void)
{
	if (!gColorPCCInitialized || !fb_color_pcc_needs_hw_flush(&gColorPCC)) {
		return 0u;
	}
	struct fb_pcc_mmio_ops ops = { fb_pcc_mmio_rd, fb_pcc_mmio_wr, NULL };
	return fb_color_pcc_prepare_flush(&gColorPCC, &ops);
}

/*
 * Flush pending PCC update immediately when the panel is awake and idle (no flip
 * currently pending), so Night Shift / True Tone changes on a static screen apply
 * on the very next TE without waiting for a new swap. Caller holds fLock.
 * Returns true if autorefresh was restored from still.paused so the caller can wake
 * fSwapLock (outside dcs.lock) to re-arm still_due() after the PCC frame latches.
 */
static bool
fb_pcc_apply_now_locked(bool power_off_requested)
{
	bool woke_still = false;

	if (!gColorPCCInitialized || !flip.ready || !fb_color_pcc_needs_hw_flush(&gColorPCC)) {
		return false;
	}
	if (dcs.lock != NULL) {
		IOLockLock(dcs.lock);
	}
	if (fb_pcc_mdss_awake_locked()) {
		if (!panel.dark && (still.paused || (!power_off_requested && flip.probe_deadline == 0 &&
		    __atomic_load_n(&flip.probe_auto, __ATOMIC_ACQUIRE) != 0))) {
			panel_rate(false);
			woke_still = flip_restore_autorefresh();
			__atomic_store_n(&still.busy, mach_absolute_time(), __ATOMIC_RELAXED);
		}
		if (!flip.pending && __atomic_load_n(&flip.probe_auto, __ATOMIC_ACQUIRE) == 0) {
			struct fb_pcc_mmio_ops ops = { fb_pcc_mmio_rd, fb_pcc_mmio_wr, NULL };
			uint32_t fl = fb_color_pcc_prepare_flush(&gColorPCC, &ops);
			if (fl != 0u) {
				flip_wr(FLIP_CTL(flip.ctl) + FLIP_CTL_FLUSH, fl | FLIP_CTL_FLUSH_CTL);
				if (flip.needStart) {
					flip_wr(FLIP_CTL(flip.ctl) + FLIP_CTL_START, 1);
				}
			}
		}
	}
	if (dcs.lock != NULL) {
		IOLockUnlock(dcs.lock);
	}
	return woke_still;
}

/* Called under fLock from externalMethod selector 55. */
static bool
fb_pcc_set_matrix_locked(bool power_off_requested, uint32_t matrix_type,
    const int64_t matrix[FB_MATRIX_ELEMENTS], bool * wake_swap_out = NULL)
{
	fb_pcc_ensure_init();
	if (!fb_color_pcc_set_matrix(&gColorPCC, matrix_type, matrix)) {
		return false;
	}
	bool woke = false;
	if (matrix_type == FB_MATRIX_TYPE_COLOR) {
		woke = fb_pcc_apply_now_locked(power_off_requested);
	}
	if (wake_swap_out != NULL) {
		*wake_swap_out = woke;
	}
	return true;
}

/* Called under fLock from externalMethod selector 54. */
static bool
fb_pcc_get_matrix_locked(uint32_t matrix_type, int64_t out[FB_MATRIX_ELEMENTS])
{
	fb_pcc_ensure_init();
	return fb_color_pcc_get_matrix(&gColorPCC, matrix_type, out);
}

/*
 * Disable hardware PCC before returning to loader or powering off.
 * Other CPUs are halted in MiniIOMobileFramebufferQuiesce(); never sleeps.
 */
static bool
fb_pcc_quiesce_hw(bool wait_latch)
{
	if (!gColorPCCInitialized || !gColorPCC.hw_ready || flip.mdss == 0) {
		return true;
	}
	struct fb_pcc_mmio_ops ops = { fb_pcc_mmio_rd, fb_pcc_mmio_wr, NULL };
	uint32_t fl = fb_color_pcc_quiesce(&gColorPCC, &ops);
	if (fl == 0u) {
		return true;
	}
	flip_wr(FLIP_CTL(flip.ctl) + FLIP_CTL_FLUSH, fl | FLIP_CTL_FLUSH_CTL);
	if (flip.needStart) {
		flip_wr(FLIP_CTL(flip.ctl) + FLIP_CTL_START, 1);
	}
	if (!wait_latch) {
		return true;
	}
	for (uint32_t waited = 0; waited < 40000u; waited += 50u) {
		if ((flip_rd(FLIP_CTL(flip.ctl) + FLIP_CTL_FLUSH) & fl) == 0u) {
			return true;
		}
		delay(50);
	}
	return (flip_rd(FLIP_CTL(flip.ctl) + FLIP_CTL_FLUSH) & fl) == 0u;
}
