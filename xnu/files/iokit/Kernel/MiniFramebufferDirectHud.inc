/*
 * Dedicated SM8750 DPU 12.0 DMA0 SSPP hardware overlay for the top-right performance monitor
 * (fb_overlay=1 full 440x180, fb_overlay=2 compact 440x36) so fb_direct=1 zero-copy stays active
 * while the HUD is visible.
 *
 * Verified SM8750 DPU 12.0 contracts (mainline Linux drivers/gpu/drm/msm/disp/dpu1):
 *   - catalog/dpu_12_0_sm8750.h: SSPP_DMA0 at MDP + 0x24000 (.len = 0x344, no QSEED3 scaler).
 *   - dpu_hw_ctl.c: SSPP_DMA0 CTL_FLUSH = BIT(11) (flipPipe[4]), fetch_tbl[SSPP_DMA0] = 0
 *     (CTL_FETCH_PIPE_ACTIVE / CTL_PIPE_ACTIVE bit 0).
 *   - dpu_hw_lm.c (_set_staged_sspp): LM_BLENDx_FG_SRC_SEL_V12 pipe_type=0, pipe_id=0 -> 0x00
 *     in slot 0 (0xc000u across paired source-split LM0/LM1), staged at picture + 2 (stage 7 on
 *     K90, strictly above both vig0/vig1 main scanout on stage 5 and vig2/vig3 island on stage 6)
 *     with premultiplied SRC_OVER blending (FBD_BLEND_PREMUL = 0x600u).
 *
 * Double-buffered in one 768 KiB contiguous allocation mapped at FBD_IOVA_HUD (0x7fc00000, below
 * FBD_IOVA_ISLAND 0x7fe00000). Steady-state 120 Hz frames perform zero CPU pixel work and zero
 * MMIO writes; 8 Hz metric refreshes render into the off-screen slot, clean PoC cache, update
 * DMA0 SRC0_ADDR, and merge BIT(11) into flip_program()'s single CTL_FLUSH. Any staging failure
 * rolls back cleanly and sets fbd.hudFailed so fb_overlay falls back to the copy path while
 * leaving fb_direct=1 intact whenever fb_overlay=0.
 *
 * Included by MiniFramebufferDirect.inc.
 */
#include "MiniFramebufferOverlay.h"

#define FBD_IOVA_HUD            0x7fc00000u     /* 2 MiB window below FBD_IOVA_ISLAND */
#define FBD_HUD_SLOT_BYTES      0x60000u        /* 384 KiB per slot (covers 440x180 & 180x440 at 64 B stride) */
#define FBD_HUD_TOTAL_BYTES     (FBD_HUD_SLOT_BYTES * 2u)
#define FBD_HUD_PIPE_INDEX      4u              /* flipPipe[4] = dma0 (0x24000, flush BIT(11)) */
#define FBD_SEL_DMA(n)          (0x00u | (n))   /* DPU 12.0 LM_BLENDx_FG_SRC_SEL_V12: pipe_type=0 (DMA) */
#define FBD_CTL_DMA_FETCH_BIT(n) (1u << (n))    /* CTL_FETCH_ACTIVE / CTL_PIPE_ACTIVE: fetch_tbl[SSPP_DMA0+n] */
#define FBD_SSPP_MULTIRECT_OP   0x170u
#define FBD_HUD_STAGE_MAX       9u              /* picture + 2 must stay < DIM_LM_STAGES (11) */

static bool
fbd_hud_active(void)
{
	return fbd.hud;
}

/* Consumed once by flip_program() to latch a queued DMA0 HUD update in the same CTL_FLUSH. */
static uint32_t
fbd_hud_take_pending_flush(void)
{
	uint32_t flush = fbd.hudPendingFlush;

	fbd.hudPendingFlush = 0;
	return flush;
}

static void
fbd_hud_free(void)
{
	if (fbd.hudMapped) {
		fbs_unmap(FBD_IOVA_HUD, FBD_HUD_TOTAL_BYTES);
		(void)fbs_tlb();
		fbd.hudMapped = false;
	}
	OSSafeReleaseNULL(fbd.hudMemory);
	fbd.hudBits = NULL;
}

static bool
fbd_hud_alloc(void)
{
	if (fbd.hudMapped && fbd.hudBits != NULL) {
		return true;
	}
	if (fbd.hudMemory == NULL) {
		fbd.hudMemory = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task,
		    kIODirectionInOut | kIOMemoryPhysicallyContiguous, FBD_HUD_TOTAL_BYTES, PAGE_SIZE);
		if (fbd.hudMemory == NULL) {
			return false;
		}
		fbd.hudBits = (uint8_t *) fbd.hudMemory->getBytesNoCopy();
		if (fbd.hudBits == NULL) {
			OSSafeReleaseNULL(fbd.hudMemory);
			return false;
		}
		bzero(fbd.hudBits, FBD_HUD_TOTAL_BYTES);
	}
	uint64_t pa = fbd.hudMemory->getPhysicalSegment(0, NULL);

	if (pa == 0 || !fbs_map(FBD_IOVA_HUD, pa, FBD_HUD_TOTAL_BYTES, true) || !fbs_tlb()) {
		fbd_hud_free();
		return false;
	}
	fbd.hudMapped = true;
	return true;
}

static bool
fbd_hud_layout_valid(const struct fb_overlay_layout * layout, uint32_t * out_stride)
{
	if (layout == NULL || layout->width == 0 || layout->height == 0 ||
	    layout->x0 + layout->width > fbd.panelW || layout->y0 + layout->height > fbd.panelH) {
		return false;
	}
	uint32_t stride = ((layout->width * 4u) + 63u) & ~63u;

	if ((uint64_t) stride * layout->height > FBD_HUD_SLOT_BYTES) {
		return false;
	}
	*out_stride = stride;
	return true;
}

static uint32_t
fbd_hud_write_slot(uint32_t slot, const uint32_t * pixels, const struct fb_overlay_layout * layout, uint32_t stride)
{
	uint8_t * dst = fbd.hudBits + (size_t) slot * FBD_HUD_SLOT_BYTES;
	uint32_t row_bytes = layout->width * 4u;

	for (uint32_t y = 0; y < layout->height; y++) {
		memcpy(dst + (size_t) y * stride, pixels + (size_t) y * layout->width, row_bytes);
	}
	fbs_clean(dst, (size_t) stride * layout->height);
	return FBD_IOVA_HUD + slot * FBD_HUD_SLOT_BYTES;
}

/* Program DMA0 SSPP for 1:1 premultiplied BGRA overlay scanout. DMA pipes have no QSEED3 scaler. */
static void
fbd_hud_program_pipe(const struct fb_overlay_layout * layout, uint32_t stride, uint32_t iova, bool full_setup)
{
	uint32_t b = FLIP_MDP + flipPipe[FBD_HUD_PIPE_INDEX].base;

	if (full_setup) {
		uint32_t size = (layout->height << 16) | layout->width;

		for (unsigned i = 0; i < sizeof(fbdFetchRegs) / sizeof(fbdFetchRegs[0]); i++) {
			flip_wr(b + fbdFetchRegs[i], flip_rd(FLIP_MDP + flipPipe[0].base + fbdFetchRegs[i]));
		}
		flip_wr(b + FBD_SSPP_MULTIRECT_OP, 0);
		flip_wr(b + FLIP_SSPP_SRC_SIZE, size);
		flip_wr(b + FLIP_SSPP_SRC_XY, 0);
		flip_wr(b + FLIP_SSPP_OUT_SIZE, size);
		flip_wr(b + FLIP_SSPP_OUT_XY, (layout->y0 << 16) | layout->x0);
		flip_wr(b + FLIP_SSPP_YSTRIDE0, stride);
		flip_wr(b + FLIP_SSPP_SRC_FORMAT, dpuScale.boot[0].src_format);
		flip_wr(b + FLIP_SSPP_SRC_UNPACK_PATTERN, dpuScale.boot[0].unpack_pattern);
		flip_wr(b + FLIP_SSPP_OP_MODE, dpuScale.boot[0].op_mode);
		flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C0_LR, 0);
		flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C0_TB, 0);
		flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C0_REQ, size);
		flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C1C2_LR, 0);
		flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C1C2_TB, 0);
		flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C1C2_REQ, size);
		flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C3_LR, 0);
		flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C3_TB, 0);
		flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C3_REQ, size);
	}
	flip_wr(b + FLIP_SSPP_SRC0_ADDR, iova);
}

/* Remove DMA0 from mixer stage picture + 2 without disturbing the island stage or its fetch bits. */
static void
fbd_hud_unstage(bool may_sleep)
{
	if (!fbd.hud && fbd.hudMixers == 0 && fbd.hudFetchBits == 0) {
		return;
	}
	for (unsigned i = 0; i < fbd.hudMixers; i++) {
		flip_wr(fbd.hudStage[i] + DIM_STAGE_SRC_SEL, fbd.hudSavedSel[i]);
		flip_wr(fbd.hudStage[i] + DIM_STAGE_OP, fbd.hudSavedOp[i]);
		flip_wr(fbd.hudStage[i] + DIM_STAGE_CONST_ALPHA, fbd.hudSavedAlpha[i]);
	}
	uint32_t b = FLIP_MDP + flipPipe[FBD_HUD_PIPE_INDEX].base;

	flip_wr(b + FLIP_SSPP_SRC0_ADDR, 0);
	flip_wr(b + FLIP_SSPP_SRC_SIZE, 0);
	flip_wr(b + FLIP_SSPP_OUT_SIZE, 0);
	fbd.hudFetchBits = 0;
	if (fbd.ctlBaseSaved) {
		fbd_ctl_apply_active_pipes();
	}
	uint32_t flush = fbd.hudFlush | FLIP_CTL_FLUSH_CTL | flipPipe[FBD_HUD_PIPE_INDEX].flush;

	flip_wr(FLIP_CTL(flip.ctl) + FLIP_CTL_FLUSH, flush);
	if (flip.needStart) {
		flip_wr(FLIP_CTL(flip.ctl) + FLIP_CTL_START, 1);
	}
	(void)flip_taken(40000, may_sleep);
	fbd.hud = false;
	fbd.hudMixers = 0;
	fbd.hudPendingFlush = 0;
	fbd.hudRenderedGen = 0;
	fbd.hudRenderedMode = 0;
	if (fbd.liveBase != 0) {
		fbd.shown++;
	}
}

static bool
fbd_hud_stage(const uint32_t * pixels, const struct fb_overlay_layout * layout)
{
	uint32_t stride = 0;

	if (!fbd.ready || fbd.hudFailed || pixels == NULL || !fbd_hud_layout_valid(layout, &stride)) {
		return false;
	}
	uint32_t b = FLIP_MDP + flipPipe[FBD_HUD_PIPE_INDEX].base;

	if (flip_rd(b + FLIP_SSPP_SRC_SIZE) != 0 || flip_rd(b + FLIP_SSPP_SRC0_ADDR) != 0) {
		IOLog("MiniIOMobileFramebuffer: direct: dma0 busy, HUD uses copy path\n");
		fbd.hudFailed = true;
		return false;
	}
	uint32_t active = flip_rd(FLIP_CTL(flip.ctl) + DIM_CTL_LAYER_ACTIVE) & 0xffu;

	fbd.hudMixers = 0;
	fbd.hudFlush = FLIP_CTL_FLUSH_CTL | flipPipe[FBD_HUD_PIPE_INDEX].flush;
	for (unsigned n = 0; n < DIM_LMS && fbd.hudMixers < DIM_LMS; n++) {
		uint32_t m = FLIP_LM(n);
		uint32_t picture = DIM_LM_STAGES;

		if ((active & (1u << n)) == 0) {
			continue;
		}
		for (unsigned s = 0; s < DIM_LM_STAGES; s++) {
			uint32_t addr = m + DIM_LM_STAGE(s);

			if (!fbd_is_overlay_stage(addr) && dim_has_pipe(flip_rd(addr + DIM_STAGE_SRC_SEL))) {
				picture = s;
			}
		}
		if (picture >= FBD_HUD_STAGE_MAX) {
			fbd.hudMixers = 0;
			fbd.hudFailed = true;
			return false;
		}
		uint32_t stage = m + DIM_LM_STAGE(picture + 2u);
		uint32_t saved_sel = flip_rd(stage + DIM_STAGE_SRC_SEL);

		if (dim_has_pipe(saved_sel)) {
			fbd.hudMixers = 0;
			fbd.hudFailed = true;
			return false;
		}
		fbd.hudStage[fbd.hudMixers] = stage;
		fbd.hudSavedSel[fbd.hudMixers] = saved_sel;
		fbd.hudSavedOp[fbd.hudMixers] = flip_rd(stage + DIM_STAGE_OP);
		fbd.hudSavedAlpha[fbd.hudMixers] = flip_rd(stage + DIM_STAGE_CONST_ALPHA);
		fbd.hudFlush |= dimFlush[n];
		fbd.hudMixers++;
	}
	if (fbd.hudMixers == 0 || !fbd_hud_alloc()) {
		fbd.hudMixers = 0;
		fbd.hudFailed = true;
		return false;
	}
	uint32_t iova = fbd_hud_write_slot(0, pixels, layout, stride);
	uint32_t selector = (0xc0u << 8) | FBD_SEL_DMA(0);

	fbd_ctl_save_base();
	fbd_hud_program_pipe(layout, stride, iova, true);
	for (unsigned i = 0; i < fbd.hudMixers; i++) {
		flip_wr(fbd.hudStage[i] + DIM_STAGE_CONST_ALPHA, FBD_BLEND_ALPHA_FULL);
		flip_wr(fbd.hudStage[i] + DIM_STAGE_OP, FBD_BLEND_PREMUL);
		flip_wr(fbd.hudStage[i] + DIM_STAGE_SRC_SEL, selector);
	}
	fbd.hudFetchBits = FBD_CTL_DMA_FETCH_BIT(0);
	fbd_ctl_apply_active_pipes();
	flip_wr(FLIP_CTL(flip.ctl) + FLIP_CTL_FLUSH, fbd.hudFlush);
	if (flip.needStart) {
		flip_wr(FLIP_CTL(flip.ctl) + FLIP_CTL_START, 1);
	}
	bool ok = flip_taken(50000, true) && (flip_rd(FLIP_CTL(flip.ctl) + FLIP_CTL_FLUSH) & fbd.hudFlush) == 0;

	for (unsigned i = 0; i < fbd.hudMixers && ok; i++) {
		ok = flip_rd(fbd.hudStage[i] + DIM_STAGE_SRC_SEL) == selector &&
		    flip_rd(fbd.hudStage[i] + DIM_STAGE_OP) == FBD_BLEND_PREMUL;
	}
	if (ok) {
		ok = flip_rd(b + FLIP_SSPP_SRC_SIZE) == ((layout->height << 16) | layout->width) &&
		    flip_rd(b + FLIP_SSPP_SRC0_ADDR) == iova;
	}
	if (!ok) {
		IOLog("MiniIOMobileFramebuffer: direct: dma0 HUD readback failed, falling back to copy path\n");
		fbd_hud_unstage(true);
		fbd_hud_free();
		fbd.hudFailed = true;
		return false;
	}
	fbd.hud = true;
	fbd.hudSlot = 0;
	fbd.hudLayout = *layout;
	fbd.hudStride = stride;
	fbd.hudPendingFlush = 0;
	if (fbd.liveBase != 0) {
		fbd.shown++;
	}
	IOLog("MiniIOMobileFramebuffer: direct: hud overlay on dma0: %ux%u at %u,%u in %u mixers, flush %#x\n",
	    layout->width, layout->height, layout->x0, layout->y0, fbd.hudMixers, fbd.hudFlush);
	return true;
}

static bool
fbd_hud_update(const uint32_t * pixels, const struct fb_overlay_layout * layout, bool flush_now)
{
	uint32_t stride = 0;

	if (!fbd.ready || fbd.hudFailed || pixels == NULL || !fbd_hud_layout_valid(layout, &stride)) {
		return false;
	}
	if (!fbd.hud) {
		return fbd_hud_stage(pixels, layout);
	}
	uint32_t next_slot = fbd.hudSlot ^ 1u;
	uint32_t iova = fbd_hud_write_slot(next_slot, pixels, layout, stride);
	bool geom_changed = !fb_overlay_layout_same(&fbd.hudLayout, layout) || fbd.hudStride != stride;

	fbd_hud_program_pipe(layout, stride, iova, geom_changed);
	fbd.hudSlot = next_slot;
	fbd.hudLayout = *layout;
	fbd.hudStride = stride;
	if (fbd.liveBase != 0) {
		fbd.shown++;
	}
	uint32_t flush = flipPipe[FBD_HUD_PIPE_INDEX].flush | FLIP_CTL_FLUSH_CTL;

	if (flush_now) {
		fbd.hudPendingFlush = 0;
		flip_wr(FLIP_CTL(flip.ctl) + FLIP_CTL_FLUSH, flush);
		if (flip.needStart) {
			flip_wr(FLIP_CTL(flip.ctl) + FLIP_CTL_START, 1);
		}
		(void)flip_taken(40000, true);
	} else {
		fbd.hudPendingFlush |= flush;
	}
	return true;
}

static void
fbd_hud_unstage_guarded(void)
{
	if (!fbd.hud) {
		return;
	}
#ifdef FB_DIRECT_HOST_TEST
	fbd_hud_unstage(true);
#else
	if (dcs.lock == NULL) {
		fbd_hud_unstage(true);
		return;
	}
	IOLockLock(dcs.lock);
	if (!panel.asleep && !panel.dark && !linkSleep.asleep) {
		fbd_hud_unstage(true);
	}
	IOLockUnlock(dcs.lock);
#endif
}

static inline uint32_t
fbd_hud_blend_l10r_pixel(uint32_t under, uint32_t over)
{
	uint32_t sa = over >> 24;

	if (sa == 0u) {
		return under;
	}
	uint32_t sr = ((over >> 16) & 0xffu);
	uint32_t sg = ((over >> 8) & 0xffu);
	uint32_t sb = (over & 0xffu);
	uint32_t sr10 = (sr << 2) | (sr >> 6);
	uint32_t sg10 = (sg << 2) | (sg >> 6);
	uint32_t sb10 = (sb << 2) | (sb >> 6);

	if (sa == 255u) {
		return sb10 | (sg10 << 10) | (sr10 << 20) | (3u << 30);
	}
	uint32_t inv = 255u - sa;
	uint32_t db10 = under & 0x3ffu;
	uint32_t dg10 = (under >> 10) & 0x3ffu;
	uint32_t dr10 = (under >> 20) & 0x3ffu;
	uint32_t ob = sb10 + (db10 * inv + 127u) / 255u;
	uint32_t og = sg10 + (dg10 * inv + 127u) / 255u;
	uint32_t or_ = sr10 + (dr10 * inv + 127u) / 255u;

	if (ob > 1023u) ob = 1023u;
	if (og > 1023u) og = 1023u;
	if (or_ > 1023u) or_ = 1023u;
	return ob | (og << 10) | (or_ << 20) | (3u << 30);
}

/* Composite the active DMA0 HUD slot onto the USB screenshot mirror buffer (idle / <=1 Hz only). */
static void
fbd_hud_mirror_blend(uint8_t * dst, uint32_t dst_w, uint32_t dst_h, uint32_t dst_stride, uint32_t fmt)
{
	if (!fbd.hud || fbd.hudBits == NULL || fbd.panelW == 0 || fbd.panelH == 0) {
		return;
	}
	uint32_t w = fbd.hudLayout.width;
	uint32_t h = fbd.hudLayout.height;

	if (w == 0 || h == 0 || w > dst_w || h > dst_h) {
		return;
	}
	uint32_t x0 = (uint32_t) ((uint64_t) fbd.hudLayout.x0 * dst_w / fbd.panelW);
	uint32_t y0 = (uint32_t) ((uint64_t) fbd.hudLayout.y0 * dst_h / fbd.panelH);

	if (x0 + w > dst_w) x0 = dst_w - w;
	if (y0 + h > dst_h) y0 = dst_h - h;
	const uint8_t * src = fbd.hudBits + (size_t) fbd.hudSlot * FBD_HUD_SLOT_BYTES;
	bool l10r = (fmt == FLIP_FOURCC_L10R);

	for (uint32_t y = 0; y < h; y++) {
		const uint32_t * over = (const uint32_t *) (const void *) (src + (size_t) y * fbd.hudStride);
		uint32_t * row = (uint32_t *) (void *) (dst + (size_t) (y0 + y) * dst_stride) + x0;

		if (l10r) {
			for (uint32_t x = 0; x < w; x++) {
				row[x] = fbd_hud_blend_l10r_pixel(row[x], over[x]);
			}
		} else {
			for (uint32_t x = 0; x < w; x++) {
				row[x] = fb_pixel_src_over_opaque(row[x], over[x]);
			}
		}
	}
}
