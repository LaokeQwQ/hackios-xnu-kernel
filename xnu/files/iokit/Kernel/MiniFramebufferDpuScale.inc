/*
 * DPU 12.0 hardware scaling for single-layer full-screen swaps. Direct scanout
 * (fb_direct=1 by default) also needs the scaler. With fb_direct=0, fb_dpu_scale
 * selects scaled staging copies (1) or a software control with both off (0).
 *
 * When enabled on SM8750 dual-VIG split scanout (vig0 + vig1 -> lm0 + lm1), the presenter copies
 * the raw 1206x2622 BGRA8888 or l10r (BGR10A2) surface into splash_region A/B buffers and programs
 * vig0/vig1 QSEED3LITE scalers (scaler_blk at +0xa00, mainline Linux dpu_12_0_sm8750.h /
 * dpu_hw_util.c / dpu_hw_sspp.c) to scale 603+603 -> 578+578 horizontally and 2622 -> 2510
 * vertically in hardware. Any multi-layer swap, partial-rect swap, unsupported format, quiesce, or
 * poweroff restores the exact boot 1:1 1156x2510 register snapshot.
 *
 * Included by MiniFramebufferFlip.inc (and directly by host unit tests with FB_DPU_SCALE_HOST_TEST).
 */

#ifndef FB_DPU_SCALE_HOST_TEST
static TUNABLE(uint32_t, gDpuScale, "fb_dpu_scale", 0);
/*
 * Boot-arg fb_direct (MiniFramebufferDirect.inc) scans a surface out where it lies. It needs exactly
 * the scaled pipe configuration below, and the splash slots to fall back into for the frames the
 * hardware cannot take, so it turns this on with it.
 */
static TUNABLE(uint32_t, gFbDirect, "fb_direct", 1);
#endif

static inline bool
dpu_scale_enabled(void)
{
	return gDpuScale != 0 || gFbDirect != 0;
}

#define FLIP_SSPP_SRC_UNPACK_PATTERN    0x034u
#define FLIP_SSPP_SW_PIX_EXT_C0_LR      0x100u
#define FLIP_SSPP_SW_PIX_EXT_C0_TB      0x104u
#define FLIP_SSPP_SW_PIX_EXT_C0_REQ     0x108u
#define FLIP_SSPP_SW_PIX_EXT_C1C2_LR    0x110u
#define FLIP_SSPP_SW_PIX_EXT_C1C2_TB    0x114u
#define FLIP_SSPP_SW_PIX_EXT_C1C2_REQ   0x118u
#define FLIP_SSPP_SW_PIX_EXT_C3_LR      0x120u
#define FLIP_SSPP_SW_PIX_EXT_C3_TB      0x124u
#define FLIP_SSPP_SW_PIX_EXT_C3_REQ     0x128u

#define FLIP_QSEED3_OFFSET              0xa00u
#define FLIP_QSEED3_OP_MODE             0x04u
#define FLIP_QSEED3_PHASE_STEP_Y_H      0x10u
#define FLIP_QSEED3_PHASE_STEP_Y_V      0x14u
#define FLIP_QSEED3_PHASE_STEP_UV_H     0x18u
#define FLIP_QSEED3_PHASE_STEP_UV_V     0x1cu
#define FLIP_QSEED3_PRELOAD             0x20u
#define FLIP_QSEED3_DE_ADJUST_DATA_0    0x34u
#define FLIP_QSEED3_SRC_SIZE_Y_RGB_A    0x40u
#define FLIP_QSEED3_SRC_SIZE_UV         0x44u
#define FLIP_QSEED3_DST_SIZE            0x48u
#define FLIP_QSEED3_DE_LPF_BLEND        0x64u
#define FLIP_QSEED3_PHASE_INIT_Y_H      0x90u
#define FLIP_QSEED3_PHASE_INIT_Y_V      0x94u
#define FLIP_QSEED3_PHASE_INIT_UV_H     0x98u
#define FLIP_QSEED3_PHASE_INIT_UV_V     0x9cu

#define FLIP_SRC_FORMAT_DX_BIT          (1u << 14)
#define FLIP_SSPP_OP_SPLIT_ORDER        (1u << 4)       /* MDSS_MDP_OP_SPLIT_ORDER (sde_hw_sspp.c, pipe_order_version=1) */
#define FLIP_QSEED3_PHASE_SHIFT         21u
#define FLIP_QSEED3_PHASE_UNIT          (1u << FLIP_QSEED3_PHASE_SHIFT)
#define FLIP_QSEED3_PHASE_INIT_SHIFT    15u             /* QSEED3_PHASE_INIT_* is signed 21-bit S5.15 (1.0 = 1 << 15) */
#define FLIP_QSEED3_PHASE_INIT_Q21_RSHIFT (FLIP_QSEED3_PHASE_SHIFT - FLIP_QSEED3_PHASE_INIT_SHIFT)
#define FLIP_QSEED3_PHASE_INIT_MASK     0x1fffffu
#define FLIP_QSEED3_PHASE_STEP_MASK     0xffffffu
#define FLIP_QSEED3_OP_ENABLE           (1u << 0)
#define FLIP_QSEED3_OP_ALPHA_EN         (1u << 10)
#define FLIP_QSEED3_OP_DYN_EXP_DISABLE  (1u << 13)      /* SDE_DYN_EXP_DISABLE */
#define FLIP_QSEED3_OP_8BIT             (1u << 14)
#define FLIP_QSEED3_OP_FILTER_BIL       (3u << 16)
#define FLIP_QSEED3_OP_UV_FILTER_BIL    (3u << 24)      /* uv_filter_cfg = SDE_SCALE_BIL */
#define FLIP_QSEED3_OP_ALPHA_BIL        (1u << 29)
#define FLIP_QSEED3_OP_BLEND_CFG        (1u << 31)
#define FLIP_QSEED3_PRELOAD_QSEED4      ((4u << 0) | (2u << 8) | (4u << 16) | (2u << 24))
#define FLIP_QSEED3_DE_LPF_BLEND_DEF    0x3ff00000u     /* QSEED5_DEFAULT_DE_LPF_BLEND (sde_hw_util.c) */
#define FLIP_QSEED3_SEAM_OVERFETCH      4u              /* matches QSEED4_DEFAULT_PRELOAD_H = 4 */
#define FLIP_DPU_SCALE_SLOT_BYTES       0x1000000u      /* 16 MiB per A/B slot inside 43 MiB splash_region */
#define FLIP_FOURCC_BGRA                0x42475241u     /* 'BGRA' */
#define FLIP_FOURCC_L10R                0x6c313072u     /* 'l10r' (BGR10A2Unorm) */

struct dpu_pipe_saved {
	uint32_t src_size, src_xy, out_size, out_xy, ystride0;
	uint32_t src_format, unpack_pattern, op_mode;
	uint32_t pe_lr[3], pe_tb[3], pe_req[3];
	uint32_t q_op_mode, q_step_yh, q_step_yv, q_step_uvh, q_step_uvv;
	uint32_t q_preload, q_de_adj0, q_de_lpf, q_src_y, q_src_uv, q_dst;
	uint32_t q_init_yh, q_init_yv, q_init_uvh, q_init_uvv;
};

struct dpu_scale_plan_t {
	uint32_t src_x[2], src_w[2], dst_x[2], dst_w[2];
	uint32_t left_ftch[2], right_ftch[2], fetch_w[2];
	uint32_t src_h, dst_h, stride;
	uint32_t src_format, unpack_pattern, op_mode[2];
	uint32_t phase_step_h, phase_step_v;
	uint32_t init_phase_x[2], init_phase_y;
	uint32_t preload, qseed_op_mode;
	bool     scale_enable;
};

static struct {
	bool                    capable;
	bool                    active;
	bool                    logged;
	uint32_t                dst_w[2], dst_h;
	uint32_t                src_w, src_h, stride, fmt;
	struct dpu_pipe_saved   boot[2];
	uint64_t                frames;
} dpuScale;

static inline uint32_t
dpu_scale_l10r_to_bgra(uint32_t p)
{
	uint32_t b = ((p & 0x3ffu) * 255u + 511u) / 1023u;
	uint32_t g = (((p >> 10) & 0x3ffu) * 255u + 511u) / 1023u;
	uint32_t r = (((p >> 20) & 0x3ffu) * 255u + 511u) / 1023u;
	uint32_t a = ((p >> 30) & 0x3u) * 85u;

	return b | (g << 8) | (r << 16) | (a << 24);
}

static void
dpu_pipe_save(unsigned p, struct dpu_pipe_saved * s)
{
	uint32_t b = FLIP_MDP + flipPipe[p].base;
	uint32_t q = b + FLIP_QSEED3_OFFSET;

	s->src_size = flip_rd(b + FLIP_SSPP_SRC_SIZE);
	s->src_xy = flip_rd(b + FLIP_SSPP_SRC_XY);
	s->out_size = flip_rd(b + FLIP_SSPP_OUT_SIZE);
	s->out_xy = flip_rd(b + FLIP_SSPP_OUT_XY);
	s->ystride0 = flip_rd(b + FLIP_SSPP_YSTRIDE0);
	s->src_format = flip_rd(b + FLIP_SSPP_SRC_FORMAT);
	s->unpack_pattern = flip_rd(b + FLIP_SSPP_SRC_UNPACK_PATTERN);
	s->op_mode = flip_rd(b + FLIP_SSPP_OP_MODE);
	s->pe_lr[0] = flip_rd(b + FLIP_SSPP_SW_PIX_EXT_C0_LR);
	s->pe_tb[0] = flip_rd(b + FLIP_SSPP_SW_PIX_EXT_C0_TB);
	s->pe_req[0] = flip_rd(b + FLIP_SSPP_SW_PIX_EXT_C0_REQ);
	s->pe_lr[1] = flip_rd(b + FLIP_SSPP_SW_PIX_EXT_C1C2_LR);
	s->pe_tb[1] = flip_rd(b + FLIP_SSPP_SW_PIX_EXT_C1C2_TB);
	s->pe_req[1] = flip_rd(b + FLIP_SSPP_SW_PIX_EXT_C1C2_REQ);
	s->pe_lr[2] = flip_rd(b + FLIP_SSPP_SW_PIX_EXT_C3_LR);
	s->pe_tb[2] = flip_rd(b + FLIP_SSPP_SW_PIX_EXT_C3_TB);
	s->pe_req[2] = flip_rd(b + FLIP_SSPP_SW_PIX_EXT_C3_REQ);
	s->q_op_mode = flip_rd(q + FLIP_QSEED3_OP_MODE);
	s->q_step_yh = flip_rd(q + FLIP_QSEED3_PHASE_STEP_Y_H);
	s->q_step_yv = flip_rd(q + FLIP_QSEED3_PHASE_STEP_Y_V);
	s->q_step_uvh = flip_rd(q + FLIP_QSEED3_PHASE_STEP_UV_H);
	s->q_step_uvv = flip_rd(q + FLIP_QSEED3_PHASE_STEP_UV_V);
	s->q_preload = flip_rd(q + FLIP_QSEED3_PRELOAD);
	s->q_de_adj0 = flip_rd(q + FLIP_QSEED3_DE_ADJUST_DATA_0);
	s->q_de_lpf = flip_rd(q + FLIP_QSEED3_DE_LPF_BLEND);
	s->q_src_y = flip_rd(q + FLIP_QSEED3_SRC_SIZE_Y_RGB_A);
	s->q_src_uv = flip_rd(q + FLIP_QSEED3_SRC_SIZE_UV);
	s->q_dst = flip_rd(q + FLIP_QSEED3_DST_SIZE);
	s->q_init_yh = flip_rd(q + FLIP_QSEED3_PHASE_INIT_Y_H);
	s->q_init_yv = flip_rd(q + FLIP_QSEED3_PHASE_INIT_Y_V);
	s->q_init_uvh = flip_rd(q + FLIP_QSEED3_PHASE_INIT_UV_H);
	s->q_init_uvv = flip_rd(q + FLIP_QSEED3_PHASE_INIT_UV_V);
}

static void
dpu_pipe_restore(unsigned p, const struct dpu_pipe_saved * s)
{
	uint32_t b = FLIP_MDP + flipPipe[p].base;
	uint32_t q = b + FLIP_QSEED3_OFFSET;

	flip_wr(b + FLIP_SSPP_SRC_SIZE, s->src_size);
	flip_wr(b + FLIP_SSPP_SRC_XY, s->src_xy);
	flip_wr(b + FLIP_SSPP_OUT_SIZE, s->out_size);
	flip_wr(b + FLIP_SSPP_OUT_XY, s->out_xy);
	flip_wr(b + FLIP_SSPP_YSTRIDE0, s->ystride0);
	flip_wr(b + FLIP_SSPP_SRC_FORMAT, s->src_format);
	flip_wr(b + FLIP_SSPP_SRC_UNPACK_PATTERN, s->unpack_pattern);
	flip_wr(b + FLIP_SSPP_OP_MODE, s->op_mode);
	flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C0_LR, s->pe_lr[0]);
	flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C0_TB, s->pe_tb[0]);
	flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C0_REQ, s->pe_req[0]);
	flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C1C2_LR, s->pe_lr[1]);
	flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C1C2_TB, s->pe_tb[1]);
	flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C1C2_REQ, s->pe_req[1]);
	flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C3_LR, s->pe_lr[2]);
	flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C3_TB, s->pe_tb[2]);
	flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C3_REQ, s->pe_req[2]);
	flip_wr(q + FLIP_QSEED3_PHASE_INIT_Y_H, s->q_init_yh);
	flip_wr(q + FLIP_QSEED3_PHASE_INIT_Y_V, s->q_init_yv);
	flip_wr(q + FLIP_QSEED3_PHASE_INIT_UV_H, s->q_init_uvh);
	flip_wr(q + FLIP_QSEED3_PHASE_INIT_UV_V, s->q_init_uvv);
	flip_wr(q + FLIP_QSEED3_PHASE_STEP_Y_H, s->q_step_yh);
	flip_wr(q + FLIP_QSEED3_PHASE_STEP_Y_V, s->q_step_yv);
	flip_wr(q + FLIP_QSEED3_PHASE_STEP_UV_H, s->q_step_uvh);
	flip_wr(q + FLIP_QSEED3_PHASE_STEP_UV_V, s->q_step_uvv);
	flip_wr(q + FLIP_QSEED3_PRELOAD, s->q_preload);
	flip_wr(q + FLIP_QSEED3_DE_ADJUST_DATA_0, s->q_de_adj0);
	flip_wr(q + FLIP_QSEED3_DE_LPF_BLEND, s->q_de_lpf);
	flip_wr(q + FLIP_QSEED3_SRC_SIZE_Y_RGB_A, s->q_src_y);
	flip_wr(q + FLIP_QSEED3_SRC_SIZE_UV, s->q_src_uv);
	flip_wr(q + FLIP_QSEED3_DST_SIZE, s->q_dst);
	flip_wr(q + FLIP_QSEED3_OP_MODE, s->q_op_mode);
}

static bool
dpu_scale_plan(uint32_t src_w, uint32_t src_h, uint32_t dst_w0, uint32_t dst_w1, uint32_t dst_h,
    uint32_t stride, uint32_t fmt, uint32_t boot_format, uint32_t boot_unpack,
    uint32_t boot_op0, uint32_t boot_op1, struct dpu_scale_plan_t * out)
{
	bool is_l10r = fmt == FLIP_FOURCC_L10R;
	uint32_t dst_w = dst_w0 + dst_w1;

	if ((fmt != FLIP_FOURCC_BGRA && !is_l10r) || dst_w0 == 0 || dst_w1 == 0 || dst_h == 0) {
		return false;
	}
	if (src_w < dst_w || src_h < dst_h || src_w > dst_w * 4u || src_h > dst_h * 4u) {
		return false;
	}
	if (stride < src_w * 4u || (stride & 3u) != 0) {
		return false;
	}

	uint32_t step_h = (uint32_t) (((uint64_t) src_w << FLIP_QSEED3_PHASE_SHIFT) / dst_w);
	uint32_t step_v = (uint32_t) (((uint64_t) src_h << FLIP_QSEED3_PHASE_SHIFT) / dst_h);
	/* Align initial phase with mainline dpu_plane.c and Qualcomm sde_plane.c default bilinear
	 * setup (init_phase = 0 on left/vertical). QSEED3_PHASE_INIT_* is signed 21-bit S5.15
	 * (1.0 = 1 << 15); writing Q21 offsets directly shifts both pipes by +1.38 px on 1206->1156,
	 * clamping vig0's right seam columns to 602 while vig1 skips column 603. */
	int64_t seam_pos = (int64_t) dst_w0 * (int64_t) step_h;
	uint32_t split_x;
	uint32_t init_x1_s515;

	if (((uint64_t) src_w * (uint64_t) dst_w0) % (uint64_t) dst_w == 0) {
		split_x = (uint32_t) (((uint64_t) src_w * (uint64_t) dst_w0) / (uint64_t) dst_w);
		init_x1_s515 = 0u;
	} else {
		split_x = (uint32_t) (seam_pos >> FLIP_QSEED3_PHASE_SHIFT);
		int64_t rem_q21 = seam_pos - ((int64_t) split_x << FLIP_QSEED3_PHASE_SHIFT);
		init_x1_s515 = (uint32_t) ((rem_q21 + (1LL << (FLIP_QSEED3_PHASE_INIT_Q21_RSHIFT - 1u))) >>
		    FLIP_QSEED3_PHASE_INIT_Q21_RSHIFT);
		if (init_x1_s515 >= (1u << FLIP_QSEED3_PHASE_INIT_SHIFT) && split_x + 1u < src_w) {
			split_x++;
			init_x1_s515 = 0u;
		}
	}

	if (split_x == 0 || split_x >= src_w) {
		return false;
	}

	/* Bilinear sampling at the last left output (x = dst_w0 - 1) needs ceil((dst_w0 - 1) * step_h).
	 * Share split_x only when that tap reaches split_x (e.g. odd source width 1205 -> split 602). */
	int64_t last_left = (int64_t) (dst_w0 - 1u) * (int64_t) step_h;
	uint32_t last_tap = (uint32_t) ((last_left + FLIP_QSEED3_PHASE_UNIT - 1) >> FLIP_QSEED3_PHASE_SHIFT);
	uint32_t left_w = split_x + (last_tap >= split_x ? (last_tap - split_x + 1u) : 0u);
	if (left_w > src_w) {
		left_w = src_w;
	}
	/* Overlap SSPP_SRC_XY / SSPP_SRC_SIZE directly across the split seam (4 columns on each
	 * side, matching QSEED4_DEFAULT_PRELOAD_H=4) with zero SW_PIX_EXT left/right extension so
	 * DPU 12.0 fetches real neighbor pixels across the seam without depending on PE sign
	 * interpretation. Advance vig1's S5.15 init_phase_x by +left_ovf1 so x=dst_w0 still
	 * samples the exact global seam coordinate (split_x + init_x1_s515). */
	uint32_t seam_ovf = (src_w != dst_w) ? FLIP_QSEED3_SEAM_OVERFETCH : 0u;
	uint32_t avail_r = src_w - left_w;
	uint32_t right_ovf0 = seam_ovf <= avail_r ? seam_ovf : avail_r;
	uint32_t left_ovf1 = seam_ovf <= split_x ? seam_ovf : split_x;

	out->src_x[0] = 0;
	out->src_w[0] = left_w + right_ovf0;
	out->src_x[1] = split_x - left_ovf1;
	out->src_w[1] = (src_w - split_x) + left_ovf1;
	out->left_ftch[0] = 0u;
	out->right_ftch[0] = 0u;
	out->left_ftch[1] = 0u;
	out->right_ftch[1] = 0u;
	out->fetch_w[0] = out->src_w[0];
	out->fetch_w[1] = out->src_w[1];
	out->dst_x[0] = 0;
	out->dst_w[0] = dst_w0;
	out->dst_x[1] = dst_w0;
	out->dst_w[1] = dst_w1;
	out->src_h = src_h;
	out->dst_h = dst_h;
	out->stride = stride;
	out->src_format = (boot_format & ~FLIP_SRC_FORMAT_DX_BIT) | (is_l10r ? FLIP_SRC_FORMAT_DX_BIT : 0u);
	out->unpack_pattern = boot_unpack;
	out->op_mode[0] = boot_op0 & ~FLIP_SSPP_OP_SPLIT_ORDER;
	out->op_mode[1] = boot_op1 | FLIP_SSPP_OP_SPLIT_ORDER;
	out->phase_step_h = step_h & FLIP_QSEED3_PHASE_STEP_MASK;
	out->phase_step_v = step_v & FLIP_QSEED3_PHASE_STEP_MASK;
	out->init_phase_x[0] = 0u;
	out->init_phase_x[1] = ((left_ovf1 << FLIP_QSEED3_PHASE_INIT_SHIFT) + init_x1_s515) &
	    FLIP_QSEED3_PHASE_INIT_MASK;
	out->init_phase_y = 0u;
	out->preload = FLIP_QSEED3_PRELOAD_QSEED4;
	out->scale_enable = (src_w != dst_w || src_h != dst_h);
	out->qseed_op_mode = FLIP_QSEED3_OP_ALPHA_EN | FLIP_QSEED3_OP_ALPHA_BIL |
	    (is_l10r ? 0u : FLIP_QSEED3_OP_8BIT);
	if (out->scale_enable) {
		/* RGB formats (BGRA8888/BGR10A2) must not set UV filter bits (sde_hw_util.c). */
		out->qseed_op_mode |= FLIP_QSEED3_OP_ENABLE | FLIP_QSEED3_OP_DYN_EXP_DISABLE |
		    FLIP_QSEED3_OP_FILTER_BIL | FLIP_QSEED3_OP_BLEND_CFG;
	}
	return true;
}

static void
dpu_scale_init(void)
{
	dpuScale.capable = false;
	dpuScale.active = false;
	dpuScale.logged = false;
	dpuScale.frames = 0;
	if (!dpu_scale_enabled() || flip.pipes != 0x3u || flip.offset[0] != 0 || flip.offset[1] != 0) {
		return;
	}
	dpu_pipe_save(0, &dpuScale.boot[0]);
	dpu_pipe_save(1, &dpuScale.boot[1]);
	uint32_t w0 = dpuScale.boot[0].out_size & 0xffffu;
	uint32_t h0 = dpuScale.boot[0].out_size >> 16;
	uint32_t w1 = dpuScale.boot[1].out_size & 0xffffu;
	uint32_t h1 = dpuScale.boot[1].out_size >> 16;
	if (w0 == 0 || w1 == 0 || h0 == 0 || h0 != h1 ||
	    dpuScale.boot[0].out_xy != 0 || dpuScale.boot[1].out_xy != w0) {
		return;
	}
	dpuScale.dst_w[0] = w0;
	dpuScale.dst_w[1] = w1;
	dpuScale.dst_h = h0;
	dpuScale.capable = true;
#ifndef FB_DPU_SCALE_HOST_TEST
	IOLog("MiniIOMobileFramebuffer: flip: DPU QSEED3LITE scaling ready (%u+%ux%u, slot %u MiB, boot fmt %08x unpack %08x)\n",
	    w0, w1, h0, flip.slot_bytes >> 20, dpuScale.boot[0].src_format, dpuScale.boot[0].unpack_pattern);
#endif
}

static void
dpu_program_pair(unsigned first, const struct dpu_scale_plan_t * plan)
{
	for (unsigned p = 0; p < 2; p++) {
		uint32_t b = FLIP_MDP + flipPipe[first + p].base;
		uint32_t q = b + FLIP_QSEED3_OFFSET;
		uint32_t src_sz = (plan->src_h << 16) | plan->src_w[p];
		uint32_t fetch_sz = (plan->src_h << 16) | plan->fetch_w[p];
		uint32_t dst_sz = (plan->dst_h << 16) | plan->dst_w[p];
		uint32_t pe_lr = ((plan->right_ftch[p] & 0xffu) << 24) |
		    ((plan->left_ftch[p] & 0xffu) << 8);

		flip_wr(b + FLIP_SSPP_SRC_SIZE, src_sz);
		flip_wr(b + FLIP_SSPP_SRC_XY, plan->src_x[p]);
		flip_wr(b + FLIP_SSPP_OUT_SIZE, dst_sz);
		flip_wr(b + FLIP_SSPP_OUT_XY, plan->dst_x[p]);
		flip_wr(b + FLIP_SSPP_YSTRIDE0, plan->stride);
		flip_wr(b + FLIP_SSPP_SRC_FORMAT, plan->src_format);
		flip_wr(b + FLIP_SSPP_SRC_UNPACK_PATTERN, plan->unpack_pattern);
		flip_wr(b + FLIP_SSPP_OP_MODE, plan->op_mode[p]);
		flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C0_LR, pe_lr);
		flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C0_TB, 0);
		flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C0_REQ, fetch_sz);
		flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C1C2_LR, pe_lr);
		flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C1C2_TB, 0);
		flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C1C2_REQ, fetch_sz);
		flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C3_LR, pe_lr);
		flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C3_TB, 0);
		flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C3_REQ, fetch_sz);
		if (plan->scale_enable) {
			flip_wr(q + FLIP_QSEED3_PHASE_INIT_Y_H, plan->init_phase_x[p]);
			flip_wr(q + FLIP_QSEED3_PHASE_INIT_Y_V, plan->init_phase_y);
			flip_wr(q + FLIP_QSEED3_PHASE_INIT_UV_H, plan->init_phase_x[p]);
			flip_wr(q + FLIP_QSEED3_PHASE_INIT_UV_V, plan->init_phase_y);
			flip_wr(q + FLIP_QSEED3_PHASE_STEP_Y_H, plan->phase_step_h);
			flip_wr(q + FLIP_QSEED3_PHASE_STEP_Y_V, plan->phase_step_v);
			flip_wr(q + FLIP_QSEED3_PHASE_STEP_UV_H, plan->phase_step_h);
			flip_wr(q + FLIP_QSEED3_PHASE_STEP_UV_V, plan->phase_step_v);
			flip_wr(q + FLIP_QSEED3_PRELOAD, plan->preload);
			flip_wr(q + FLIP_QSEED3_DE_ADJUST_DATA_0, 0u);
			flip_wr(q + FLIP_QSEED3_DE_LPF_BLEND, FLIP_QSEED3_DE_LPF_BLEND_DEF);
			flip_wr(q + FLIP_QSEED3_SRC_SIZE_Y_RGB_A, fetch_sz);
			flip_wr(q + FLIP_QSEED3_SRC_SIZE_UV, fetch_sz);
			flip_wr(q + FLIP_QSEED3_DST_SIZE, dst_sz);
		}
		flip_wr(q + FLIP_QSEED3_OP_MODE, plan->qseed_op_mode);
	}
}

static bool
flip_config_scale(uint32_t src_w, uint32_t src_h, uint32_t stride, uint32_t fmt)
{
	struct dpu_scale_plan_t plan;

	if (!dpu_scale_enabled() || !flip.ready || !dpuScale.capable) {
		return false;
	}
	if ((uint64_t) src_h * (uint64_t) stride > (uint64_t) flip.slot_bytes) {
		return false;
	}
	if (dpuScale.active && dpuScale.src_w == src_w && dpuScale.src_h == src_h &&
	    dpuScale.stride == stride && dpuScale.fmt == fmt) {
		return true;
	}
	if (!dpu_scale_plan(src_w, src_h, dpuScale.dst_w[0], dpuScale.dst_w[1], dpuScale.dst_h,
	    stride, fmt, dpuScale.boot[0].src_format, dpuScale.boot[0].unpack_pattern,
	    dpuScale.boot[0].op_mode, dpuScale.boot[1].op_mode, &plan)) {
		return false;
	}
	dpu_program_pair(0, &plan);
	dpuScale.active = true;
	dpuScale.src_w = src_w;
	dpuScale.src_h = src_h;
	dpuScale.stride = stride;
	dpuScale.fmt = fmt;
#ifndef FB_DPU_SCALE_HOST_TEST
	if (!dpuScale.logged) {
		dpuScale.logged = true;
		IOLog("MiniIOMobileFramebuffer: flip: DPU scale active (%ux%u -> %u+%ux%u, "
		    "vig0 w=%u op=%08x init=%#x/%#x, vig1 x=%u w=%u op=%08x init=%#x/%#x, step=%#x/%#x)\n",
		    src_w, src_h, dpuScale.dst_w[0], dpuScale.dst_w[1], dpuScale.dst_h,
		    plan.src_w[0], plan.op_mode[0], plan.init_phase_x[0], plan.init_phase_y,
		    plan.src_x[1], plan.src_w[1], plan.op_mode[1], plan.init_phase_x[1], plan.init_phase_y,
		    plan.phase_step_h, plan.phase_step_v);
	}
#endif
	return true;
}

static void
flip_restore_boot_scale(void)
{
	if (!dpuScale.active) {
		return;
	}
	dpu_pipe_restore(0, &dpuScale.boot[0]);
	dpu_pipe_restore(1, &dpuScale.boot[1]);
	dpuScale.active = false;
	dpuScale.src_w = dpuScale.src_h = dpuScale.stride = dpuScale.fmt = 0;
}

static void
dpu_scale_report_scanout(uint64_t pa)
{
	if (dpuScale.active) {
		loader_set_scanout_mode(pa, dpuScale.src_w, dpuScale.src_h, dpuScale.stride, dpuScale.fmt);
	} else {
		loader_set_scanout_pa(pa);
	}
}

static bool
flip_dpu_scale_fallback(void)
{
	if (!dpuScale.active) {
		return false;
	}
	flip_restore_boot_scale();
	return true;
}

static bool
flip_dpu_scale_prepare(uint8_t * dst_buf, const uint8_t * pixels, uint32_t surf_w, uint32_t surf_h,
    uint32_t stride, uint32_t fmt, int32_t sx, int32_t sy, int32_t sw, int32_t sh,
    int32_t px0, int32_t py0, int32_t px1, int32_t py1, uint32_t panel_w, uint32_t panel_h,
    uint32_t * copy_stride_out, bool * whole_surf_out)
{
	if (!dpu_scale_enabled() || !flip.ready || !dpuScale.capable || dst_buf == NULL || pixels == NULL) {
		return false;
	}
	if (px0 != 0 || py0 != 0 || px1 != (int32_t) panel_w || py1 != (int32_t) panel_h) {
		return false;
	}
	if (sw <= 0 || sh <= 0 || sx < 0 || sy < 0 ||
	    (uint32_t) (sx + sw) > surf_w || (uint32_t) (sy + sh) > surf_h) {
		return false;
	}
	bool whole_surf = (sx == 0 && sy == 0 && (uint32_t) sw == surf_w);
	uint32_t copy_stride = whole_surf ? stride : (uint32_t) sw * 4u;

	if (!flip_config_scale((uint32_t) sw, (uint32_t) sh, copy_stride, fmt)) {
		return false;
	}
	*copy_stride_out = copy_stride;
	*whole_surf_out = whole_surf;
	return true;
}

static void
dpu_scale_copy_rows(uint8_t * dst_buf, const uint8_t * pixels, uint32_t stride, uint32_t copy_stride,
    int32_t sx, int32_t sy, int32_t r0, int32_t r1, bool whole_surf)
{
	if (r1 <= r0) {
		return;
	}
	if (whole_surf) {
		memcpy(dst_buf + (size_t) r0 * (size_t) stride,
		    pixels + (size_t) r0 * (size_t) stride,
		    (size_t) (r1 - r0) * (size_t) stride);
	} else {
		for (int32_t y = r0; y < r1; y++) {
			memcpy(dst_buf + (size_t) y * (size_t) copy_stride,
			    pixels + (size_t) (sy + y) * (size_t) stride + (size_t) sx * 4u, copy_stride);
		}
	}
}

static void
flip_dpu_scale_finish(void)
{
	flip.band0 = 0;
	flip.band1 = (int32_t) flip.rows;
	flip.drew = true;
	dpuScale.frames++;
}

static bool
flip_dpu_scale_draw(uint8_t * dst_buf, const uint8_t * pixels, uint32_t surf_w, uint32_t surf_h,
    uint32_t stride, uint32_t fmt, int32_t sx, int32_t sy, int32_t sw, int32_t sh,
    int32_t px0, int32_t py0, int32_t px1, int32_t py1, uint32_t panel_w, uint32_t panel_h)
{
	uint32_t copy_stride = 0;
	bool whole_surf = false;

	if (!flip_dpu_scale_prepare(dst_buf, pixels, surf_w, surf_h, stride, fmt,
	    sx, sy, sw, sh, px0, py0, px1, py1, panel_w, panel_h, &copy_stride, &whole_surf)) {
		return false;
	}
	dpu_scale_copy_rows(dst_buf, pixels, stride, copy_stride, sx, sy, 0, sh, whole_surf);
	flip_dpu_scale_finish();
	return true;
}

static bool
flip_dpu_scale_restore(bool poweroff)
{
	if (!dpuScale.active) {
		return false;
	}
	if (poweroff) {
		flip_restore_boot_scale();
		bzero(flip.va[0], flip.bytes);
		bzero(flip.va[1], flip.bytes);
		return true;
	}
	uint32_t panel_w = dpuScale.dst_w[0] + dpuScale.dst_w[1];
	uint32_t panel_h = dpuScale.dst_h;
	uint32_t dst_stride = dpuScale.boot[0].ystride0;
	const uint8_t * src_buf = flip.va[flip.shown];
	uint8_t * tmp_buf = flip.va[flip.shown ^ 1];
	bool is_l10r = dpuScale.fmt == FLIP_FOURCC_L10R;

	if (src_buf != NULL && tmp_buf != NULL && dst_stride >= panel_w * 4u &&
	    (uint64_t) panel_h * dst_stride <= flip.bytes) {
		for (uint32_t y = 0; y < panel_h; y++) {
			uint32_t sy = (uint32_t) ((uint64_t) y * dpuScale.src_h / panel_h);
			const uint32_t * srow = (const uint32_t *) (src_buf + (size_t) sy * dpuScale.stride);
			uint32_t * drow = (uint32_t *) (tmp_buf + (size_t) y * dst_stride);

			for (uint32_t x = 0; x < panel_w; x++) {
				uint32_t sx = (uint32_t) ((uint64_t) x * dpuScale.src_w / panel_w);
				drow[x] = is_l10r ? dpu_scale_l10r_to_bgra(srow[sx]) : srow[sx];
			}
		}
		if (flip.shown == 0) {
			memcpy(flip.va[0], tmp_buf, flip.bytes);
		}
	}
	flip_restore_boot_scale();
	return true;
}
