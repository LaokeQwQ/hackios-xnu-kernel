/*
 * Experimental SM8750 detached BGRA scanout. VIG2/3 take the lower rectangle,
 * VIG0/1 take the full premultiplied UI. Both mixers have the same source split.
 * Linux dpu_12_0_sm8750.h, dpu_hw_ctl.c and dpu_hw_lm.c specify the pipes,
 * fetch and flush bits and v12 selectors. dpu_crtc.c specifies premultiplied blend.
 * All writes are under the presenter's fLock, before a single flip_program().
 */
#define FBD_UNDER_FETCH (FBD_CTL_FETCH_BIT(2) | FBD_CTL_FETCH_BIT(3))
#define FBD_UNDER_SEL   (FBD_SEL_VIG(2) | (FBD_SEL_VIG(3) << 8))
#define FBD_MAIN_SEL    (FBD_SEL_VIG(0) | (FBD_SEL_VIG(1) << 8))
#define FBD_LM_OPAQUE   0x400u      /* loader's full constant foreground, inverse for background */

/* Accept only the known dual-mixer layout, with one free stage below the UI. */
static bool
fbd_planes_available(void)
{
	if (gDim || !fbd_pipes_free(2, FBD_UNDER_FETCH) ||
	    (flip_rd(FLIP_CTL(flip.ctl) + DIM_CTL_LAYER_ACTIVE) & 0xffu) != 3u) {
		return false;
	}
	for (unsigned n = 0; n < 2; n++) {
		uint32_t lm = FLIP_LM(n);
		if (dim_has_pipe(flip_rd(lm + DIM_LM_BG_SRC_SEL))) {
			return false;
		}
		uint32_t picture = 0;
		for (unsigned i = 0; i < DIM_LM_STAGES; i++) {
			uint32_t stage = lm + DIM_LM_STAGE(i);
			uint32_t sel = flip_rd(stage + DIM_STAGE_SRC_SEL);
			if (!dim_has_pipe(sel) || fbd_is_overlay_stage(stage)) {
				continue;
			}
			if (picture || i == 0 || sel != FBD_MAIN_SEL || flip_rd(stage + DIM_STAGE_OP) != FBD_LM_OPAQUE ||
			    flip_rd(stage + DIM_STAGE_CONST_ALPHA) != FBD_BLEND_ALPHA_FULL) {
				return false;
			}
			picture = i;
		}
		if (!picture) {
			return false;
		}
		uint32_t lower = lm + DIM_LM_STAGE(picture - 1);
		if (flip_rd(lower + DIM_STAGE_SRC_SEL) != FBD_STAGE_NO_PIPE) {
			return false;
		}
		fbd.under.stage[n] = lower;
		fbd.under.savedOp[n] = flip_rd(lower + DIM_STAGE_OP);
		fbd.under.savedAlpha[n] = flip_rd(lower + DIM_STAGE_CONST_ALPHA);
	}
	return true;
}

/* Keep the extra flush bits through the latch that takes the planes off screen. */
static void
fbd_planes_retire(void)
{
	if (gFbPlanes != 1) {
		return;
	}
	fbd.previous = NULL;
	fbd.under.previous = NULL;
	if (!fbd.under.surface) {
		flip.flush &= ~fbd.under.flush;
		fbd.under.flush = 0;
	}
}

static void
fbd_planes_stage(bool enable)
{
	fbd_ctl_save_base();
	fbd.under.fetchBits = enable ? FBD_UNDER_FETCH : 0;
	fbd.under.flush = flipPipe[2].flush | flipPipe[3].flush | dimFlush[0] | dimFlush[1];
	flip.flush |= fbd.under.flush;
	for (unsigned n = 0; n < 2; n++) {
		uint32_t stage = fbd.under.stage[n];
		uint32_t ui = stage + DIM_LM_STAGE(1) - DIM_LM_STAGE(0);
		flip_wr(stage + DIM_STAGE_CONST_ALPHA, enable ? FBD_BLEND_ALPHA_FULL : fbd.under.savedAlpha[n]);
		flip_wr(stage + DIM_STAGE_OP, enable ? FBD_LM_OPAQUE : fbd.under.savedOp[n]);
		flip_wr(stage + DIM_STAGE_SRC_SEL, enable ? FBD_UNDER_SEL : FBD_STAGE_NO_PIPE);
		flip_wr(ui + DIM_STAGE_OP, enable ? FBD_BLEND_PREMUL : FBD_LM_OPAQUE);
		if (!enable) {
			uint32_t b = FLIP_MDP + flipPipe[2 + n].base;
			flip_wr(b + FLIP_SSPP_SRC0_ADDR, 0);
			flip_wr(b + FLIP_SSPP_SRC_SIZE, 0);
			flip_wr(b + FLIP_SSPP_OUT_SIZE, 0);
			flip_wr(b + FLIP_QSEED3_OFFSET + FLIP_QSEED3_OP_MODE, 0);
		}
	}
	fbd_ctl_apply_active_pipes();
}

static void
fbd_planes_disable(void)
{
	if (!fbd.under.surface) {
		return;
	}
	fbd_planes_stage(false);
	fbd.under.previous = fbd.under.surface;
	fbd.under.surface = NULL;
	fbd.under.uiSwap = 0;
}

static bool
fbd_linear_bgra(MiniIOSurface * s)
{
	return s && s->info.pixelFormat == FLIP_FOURCC_BGRA && !s->info.planeCount &&
	    s->info.bytesPerElement == 4 && s->info.width && s->info.height &&
	    s->info.width <= s->info.bytesPerRow / 4u && s->info.height <= 0xffffu &&
	    s->info.bytesPerRow <= 0xffffu && (s->info.bytesPerRow & 3u) == 0 &&
	    s->info.offset + (uint64_t) s->info.height * s->info.bytesPerRow <= s->info.allocSize;
}

/* Use the same panel edges and source crop as drawLayer(). A clipped or
 * one-sided rectangle stays on that path, as does any unsupported scale. */
static bool
fbd_planes_plan(MiniIOSurface * s, const int32_t * src, const int32_t * dst, struct dpu_scale_plan_t & plan)
{
	if (!fbd.displayW || !fbd.displayH || src[0] < 0 || src[1] < 0 || src[2] <= 0 || src[3] <= 0 ||
	    dst[0] < 0 || dst[1] < 0 || dst[2] <= 0 || dst[3] <= 0 ||
	    (uint64_t) src[0] + src[2] > s->info.width || (uint64_t) src[1] + src[3] > s->info.height ||
	    (uint64_t) dst[0] + dst[2] > fbd.displayW || (uint64_t) dst[1] + dst[3] > fbd.displayH) {
		return false;
	}
	uint32_t x0 = (uint32_t) ((uint64_t) dst[0] * fbd.panelW / fbd.displayW);
	uint32_t y0 = (uint32_t) ((uint64_t) dst[1] * fbd.panelH / fbd.displayH);
	uint32_t x1 = (uint32_t) (((uint64_t) dst[0] + dst[2]) * fbd.panelW / fbd.displayW);
	uint32_t y1 = (uint32_t) (((uint64_t) dst[1] + dst[3]) * fbd.panelH / fbd.displayH);
	uint32_t seam = dpuScale.dst_w[0];
	if (x0 >= seam || x1 <= seam || y0 >= y1 ||
	    !dpu_scale_plan(src[2], src[3], seam - x0, x1 - seam, y1 - y0, s->info.bytesPerRow,
	    FLIP_FOURCC_BGRA, dpuScale.boot[0].src_format, dpuScale.boot[0].unpack_pattern,
	    dpuScale.boot[0].op_mode, dpuScale.boot[1].op_mode, &plan)) {
		return false;
	}
	for (unsigned i = 0; i < 2; i++) {
		plan.src_x[i] += ((uint32_t) src[1] << 16) | (uint32_t) src[0];
		plan.dst_x[i] += (y0 << 16) | x0;
	}
	return true;
}

static bool
fbd_planes_show(MiniIOSurface * video, MiniIOSurface * ui, const int32_t * src, const int32_t * dst,
    uint32_t swap_id, uint32_t set)
{
	struct dpu_scale_plan_t plan;
	bool first = !fbd.under.surface;
	if (gFbPlanes != 1 || !fbd.ready || flip.pending || !fbd_linear_bgra(video) || !fbd_linear_bgra(ui) ||
	    ui == video || ui->info.width != fbd.displayW || ui->info.height != fbd.displayH ||
	    !fbd_planes_plan(video, src, dst, plan) || (first && !fbd_planes_available())) {
		return false;
	}
	uint64_t now = mach_absolute_time();
	uint32_t base = fbd_source(ui, now);
	uint32_t lower = base ? fbd_source(video, now, ui) : 0;
	if (!lower || !flip_config_scale(ui->info.width, ui->info.height, ui->info.bytesPerRow, FLIP_FOURCC_BGRA)) {
		return false;
	}
	if (first) {
		for (unsigned n = 0; n < 2; n++) {
			uint32_t b = FLIP_MDP + flipPipe[n + 2].base;
			for (unsigned i = 0; i < sizeof(fbdFetchRegs) / sizeof(fbdFetchRegs[0]); i++) {
				flip_wr(b + fbdFetchRegs[i], flip_rd(FLIP_MDP + flipPipe[0].base + fbdFetchRegs[i]));
			}
		}
		fbd_planes_stage(true);
	}
	if (first || video->info.bytesPerRow != fbd.under.stride ||
	    memcmp(fbd.under.src, src, sizeof(fbd.under.src)) || memcmp(fbd.under.dst, dst, sizeof(fbd.under.dst))) {
		dpu_program_pair(2, &plan);
		memcpy(fbd.under.src, src, sizeof(fbd.under.src));
		memcpy(fbd.under.dst, dst, sizeof(fbd.under.dst));
		fbd.under.stride = video->info.bytesPerRow;
	}
	if (video != fbd.under.surface) {
		for (unsigned n = 0; n < 2; n++) {
			flip_wr(FLIP_MDP + flipPipe[n + 2].base + FLIP_SSPP_SRC0_ADDR, lower);
		}
		if (first) {
			for (unsigned n = 0; n < 2; n++) {
				uint32_t stage = fbd.under.stage[n];
				uint32_t uiStage = stage + DIM_LM_STAGE(1) - DIM_LM_STAGE(0);
				uint32_t b = FLIP_MDP + flipPipe[n + 2].base;
				if (flip_rd(stage + DIM_STAGE_SRC_SEL) != FBD_UNDER_SEL ||
				    flip_rd(uiStage + DIM_STAGE_OP) != FBD_BLEND_PREMUL ||
				    flip_rd(b + FLIP_SSPP_SRC0_ADDR) != lower ||
				    flip_rd(b + FLIP_SSPP_SRC_XY) != plan.src_x[n] ||
				    flip_rd(b + FLIP_SSPP_OUT_XY) != plan.dst_x[n]) {
					fbd_planes_stage(false);
					return false;
				}
			}
		}
		fbd.under.previous = fbd.under.surface;
		fbd.under.surface = video;
	} else if (!(set & 1)) {
		fbd.under.reused++;
	}
	if (first || (set & 2) || ui != fbd.current) {
		fbd.under.uiSwap = swap_id;
	}
	fbd.under.frames++;
	fbd_submit(ui, base, swap_id);
	fbd_trim(now);
	return true;
}

static MiniIOSurface *
fbd_pair_ui(void)
{
	return fbd.under.surface ? fbd.current : NULL;
}

/* The display reads two surfaces. Sampling them together also covers screenshots,
 * recording and the handoff to the loader without a permanent composite buffer. */
static uint32_t
fbd_pair_pixel(uint32_t x, uint32_t y, uint32_t ui)
{
	const int32_t * dst = fbd.under.dst;
	const int32_t * src = fbd.under.src;
	uint32_t dx = x - (uint32_t) dst[0], dy = y - (uint32_t) dst[1];
	if (ui >> 24 == 255 || dx >= (uint32_t) dst[2] || dy >= (uint32_t) dst[3]) {
		return ui | 0xff000000u;
	}
	uint32_t sx = src[0] + dx * src[2] / dst[2];
	uint32_t sy = src[1] + dy * src[3] / dst[3];
	const uint8_t * row = fbd.under.surface->pixels() + (size_t) sy * fbd.under.stride;
	return fb_pixel_src_over_opaque(((const uint32_t *) (const void *) row)[sx], ui);
}

static void
fbd_copy_rows(uint8_t * to, uint32_t y0, uint32_t rows)
{
	uint32_t stride = dpuScale.stride;
	const uint8_t * src = fbd.current->pixels();
	if (!fbd.under.surface) {
		memcpy(to + (size_t) y0 * stride, src + (size_t) y0 * stride, (size_t) rows * stride);
		return;
	}
	for (uint32_t y = y0; y < y0 + rows; y++) {
		uint32_t * line = (uint32_t *) (void *) (to + (size_t) y * stride);
		const uint32_t * ui = (const uint32_t *) (const void *) (src + (size_t) y * stride);
		for (uint32_t x = 0; x < dpuScale.src_w; x++) {
			line[x] = fbd_pair_pixel(x, y, ui[x]);
		}
		bzero(line + dpuScale.src_w, stride - 4u * dpuScale.src_w);
	}
}
