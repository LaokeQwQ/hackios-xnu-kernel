/*
 * Pure-integer IOMobileFramebufferSetMatrix / GetMatrix (selectors 55 / 54)
 * to SM8750 DPU 12.0 DSPP PCC v6.0 color-matrix encoder and hardware state machine.
 *
 * Strictly integer-only (no float/double or libm; XNU arm64 builds with
 * -mgeneral-regs-only) and standalone C11/C++17 so kernel code and ASan+UBSan
 * host tests execute the exact same wire decoder, gamma-aware fixed-point
 * solver, register layout, and quiesce transitions.
 *
 * Verified contracts:
 *   - 23G90 IOMobileFramebuffer.framework:
 *       _IOMobileFramebufferGetMatrix (0x2294b8a58): selector 54 (0x36),
 *       1 scalar input (matrixType), 72 B (0x48) structure output.
 *       _IOMobileFramebufferSetMatrix (0x2294b89f8): selector 55 (0x37),
 *       1 scalar input (matrixType), 72 B (0x48) structure input.
 *   - 23G90 QuartzCore.framework (0x183efeb00..0x183efebec):
 *       packs 3x3 row-major linear-RGB float matrix as 9 two's-complement
 *       signed S31.32 int64_t values (1.0 = 1LL << 32) and calls
 *       IOMobileFramebufferSetMatrix(fb, 9, matrix) for Night Shift,
 *       True Tone, and color filters.
 *   - Qualcomm SM8750 DPU 12.0 DSPP PCC v6.0 (MiniFramebufferTrack3.h and
 *       mainline Linux drivers/gpu/drm/msm/disp/dpu1/dpu_{hw_dspp,crtc}.c):
 *       18-bit two's-complement s3.15 coefficients (1.0 = 0x8000, mask 0x3ffff)
 *       at DSPP(n) + 0x1700 + 0x10 + 4 * (3 * row + col) for linear 3x3 terms,
 *       +0x64/+0x74/+0x84 for diagonal quadratic RR/GG/BB terms, armed via
 *       CTL_DSPP_n_FLUSH = BIT(4) and merged into CTL_FLUSH |= BIT(29).
 */
#ifndef _MINI_FRAMEBUFFER_COLOR_MATRIX_H_
#define _MINI_FRAMEBUFFER_COLOR_MATRIX_H_

#include "MiniFramebufferTrack3.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FB_MATRIX_TYPE_COLOR            9u
#define FB_MATRIX_SLOTS                 16u
#define FB_MATRIX_ELEMENTS              9u
#define FB_MATRIX_BYTES                 (FB_MATRIX_ELEMENTS * sizeof(int64_t)) /* 72 B */
#define FB_MATRIX_S3132_ONE             (1LL << 32)
#define FB_MATRIX_IDENTITY_TOL          (1LL << 16)     /* < 0.5 LSB of s3.15 */

#define FB_PCC_S315_ONE                 FB_PCC_UNITY_S315
#define FB_PCC_S315_MIN                 (-131072)       /* -4.0 in 18-bit s3.15 */
#define FB_PCC_S315_MAX                 131071          /* +4.0 - 2^-15 in 18-bit s3.15 */
#define FB_PCC_S315_MASK                0x3ffffu

/* Row-major 3x3 linear term offset inside DSPP PCC block (row=out RGB, col=in RGB). */
#define FB_PCC_LIN_OFF(row, col)        (0x10u + 4u * (3u * (uint32_t)(row) + (uint32_t)(col)))

enum fb_pcc_space_mode {
	FB_PCC_SPACE_AUTO   = 0u,       /* linear when IGC & GC are enabled on all active DSPPs, else sRGB */
	FB_PCC_SPACE_SRGB   = 1u,       /* force sRGB-encoded gamma-aware PCC (IGC/GC bypassed) */
	FB_PCC_SPACE_LINEAR = 2u,       /* force direct linear-light s3.15 PCC */
};

struct fb_pcc_regs {
	bool     bypass;
	uint32_t lin[3][3];             /* packed 18-bit two's-complement s3.15 */
	uint32_t quad[3];               /* diagonal RR/GG/BB packed 18-bit s3.15 */
};

struct fb_color_pcc_state {
	bool               enabled_policy;
	bool               hw_ready;
	bool               hw_active;
	bool               hw_ever_active;
	bool               hw_linear_detected;
	uint8_t            space_mode;
	bool               dirty;
	uint32_t           ctl;
	uint32_t           dspp_mask;
	int64_t            stored[FB_MATRIX_SLOTS][FB_MATRIX_ELEMENTS];
	uint16_t           stored_mask;
	struct fb_pcc_regs desired;
	struct fb_pcc_regs programmed;
	uint64_t           set_calls;
	uint64_t           set_color_calls;
	uint64_t           get_calls;
	uint64_t           hw_writes;
	uint64_t           hw_bypasses;
	uint64_t           hw_quiesces;
};

static inline void
fb_matrix_fill_identity(int64_t out[FB_MATRIX_ELEMENTS])
{
	memset(out, 0, FB_MATRIX_BYTES);
	out[0] = FB_MATRIX_S3132_ONE;
	out[4] = FB_MATRIX_S3132_ONE;
	out[8] = FB_MATRIX_S3132_ONE;
}

static inline bool
fb_matrix_is_identity(const int64_t m[FB_MATRIX_ELEMENTS])
{
	if (m == NULL) {
		return true;
	}
	for (uint32_t r = 0; r < 3u; r++) {
		for (uint32_t c = 0; c < 3u; c++) {
			int64_t target = (r == c) ? FB_MATRIX_S3132_ONE : 0;
			int64_t v = m[r * 3u + c];
			if (v < target - FB_MATRIX_IDENTITY_TOL || v > target + FB_MATRIX_IDENTITY_TOL) {
				return false;
			}
		}
	}
	return true;
}

static inline int32_t
fb_s3132_to_s315(int64_t v)
{
	const int64_t lim_lo = -((int64_t)131072 << 17);
	const int64_t lim_hi = ((int64_t)131071 << 17);

	if (v <= lim_lo) {
		return FB_PCC_S315_MIN;
	}
	if (v >= lim_hi) {
		return FB_PCC_S315_MAX;
	}
	int64_t half = (int64_t)1 << 16;
	int64_t q = (v >= 0) ? ((v + half) >> 17) : -((-v + half) >> 17);
	if (q < FB_PCC_S315_MIN) {
		return FB_PCC_S315_MIN;
	}
	if (q > FB_PCC_S315_MAX) {
		return FB_PCC_S315_MAX;
	}
	return (int32_t)q;
}

static inline uint32_t
fb_s315_pack(int32_t v)
{
	if (v < FB_PCC_S315_MIN) {
		v = FB_PCC_S315_MIN;
	} else if (v > FB_PCC_S315_MAX) {
		v = FB_PCC_S315_MAX;
	}
	return ((uint32_t)v) & FB_PCC_S315_MASK;
}

static inline uint32_t
fb_s3132_unit_to_q16(int64_t v)
{
	if (v <= 0) {
		return 0u;
	}
	if (v >= FB_MATRIX_S3132_ONE) {
		return FB_TRACK3_Q16_ONE;
	}
	uint64_t q = ((uint64_t)v + (1ULL << 15)) >> 16;
	return q > FB_TRACK3_Q16_ONE ? FB_TRACK3_Q16_ONE : (uint32_t)q;
}

static inline bool
fb_pcc_regs_is_unity(const struct fb_pcc_regs *regs)
{
	for (uint32_t c = 0; c < 3u; c++) {
		if (regs->quad[c] != 0u) {
			return false;
		}
	}
	for (uint32_t r = 0; r < 3u; r++) {
		for (uint32_t c = 0; c < 3u; c++) {
			uint32_t want = (r == c) ? (uint32_t)FB_PCC_S315_ONE : 0u;
			if (regs->lin[r][c] != want) {
				return false;
			}
		}
	}
	return true;
}

static inline bool
fb_pcc_regs_equal(const struct fb_pcc_regs *a, const struct fb_pcc_regs *b)
{
	if (a->bypass != b->bypass) {
		return false;
	}
	if (a->bypass) {
		return true;
	}
	return memcmp(a->lin, b->lin, sizeof(a->lin)) == 0 &&
	       memcmp(a->quad, b->quad, sizeof(a->quad)) == 0;
}

static inline void
fb_pcc_encode_matrix(const int64_t m[FB_MATRIX_ELEMENTS], bool linear_domain,
    struct fb_pcc_regs *out)
{
	if (out == NULL) {
		return;
	}
	memset(out, 0, sizeof(*out));
	if (m == NULL || fb_matrix_is_identity(m)) {
		out->bypass = true;
		out->lin[0][0] = (uint32_t)FB_PCC_S315_ONE;
		out->lin[1][1] = (uint32_t)FB_PCC_S315_ONE;
		out->lin[2][2] = (uint32_t)FB_PCC_S315_ONE;
		return;
	}

	if (linear_domain) {
		for (uint32_t r = 0; r < 3u; r++) {
			for (uint32_t c = 0; c < 3u; c++) {
				out->lin[r][c] = fb_s315_pack(fb_s3132_to_s315(m[r * 3u + c]));
			}
		}
		out->bypass = fb_pcc_regs_is_unity(out);
		return;
	}

	/*
	 * IGC/GC bypassed (sRGB pixel domain):
	 *  - Pure diagonal unit-bounded gains (Night Shift / white-point scaling):
	 *    use 2nd-order sRGB polynomial V' = a*V + b*V^2 per channel so dark
	 *    grays and white point match OETF(gain * EOTF(V)).
	 *  - General 3x3 matrices (True Tone chromatic adaptation, grayscale, color
	 *    filters): scale each row with 0 < row_sum < 1 by srgb_oetf(row_sum)/row_sum
	 *    so neutral grays track exact target white-point chromaticity.
	 */
	bool unit_diagonal = true;
	for (uint32_t r = 0; r < 3u && unit_diagonal; r++) {
		for (uint32_t c = 0; c < 3u; c++) {
			int64_t v = m[r * 3u + c];
			if (r != c) {
				if (v < -FB_MATRIX_IDENTITY_TOL || v > FB_MATRIX_IDENTITY_TOL) {
					unit_diagonal = false;
					break;
				}
			} else if (v < -FB_MATRIX_IDENTITY_TOL || v > FB_MATRIX_S3132_ONE + FB_MATRIX_IDENTITY_TOL) {
				unit_diagonal = false;
				break;
			}
		}
	}

	if (unit_diagonal) {
		for (uint32_t r = 0; r < 3u; r++) {
			int32_t a = 0, b = 0;
			fb_pcc_srgb_coeffs(fb_s3132_unit_to_q16(m[r * 3u + r]), &a, &b);
			out->lin[r][r] = fb_s315_pack(a);
			out->quad[r] = fb_s315_pack(b);
		}
		out->bypass = fb_pcc_regs_is_unity(out);
		return;
	}

	for (uint32_t r = 0; r < 3u; r++) {
		__int128 row_sum = (__int128)m[r * 3u + 0u] +
		    (__int128)m[r * 3u + 1u] + (__int128)m[r * 3u + 2u];
		if (row_sum > 0 && row_sum < (__int128)FB_MATRIX_S3132_ONE) {
			int32_t a = 0, b = 0;
			fb_pcc_srgb_coeffs(fb_s3132_unit_to_q16((int64_t)row_sum), &a, &b);
			__int128 target_s315 = (__int128)a + (__int128)b;
			for (uint32_t c = 0; c < 3u; c++) {
				__int128 num = (__int128)m[r * 3u + c] * target_s315;
				__int128 half = row_sum / 2;
				__int128 q = (num >= 0) ? ((num + half) / row_sum) : -((-num + half) / row_sum);
				if (q < (__int128)FB_PCC_S315_MIN) {
					q = FB_PCC_S315_MIN;
				} else if (q > (__int128)FB_PCC_S315_MAX) {
					q = FB_PCC_S315_MAX;
				}
				out->lin[r][c] = fb_s315_pack((int32_t)q);
			}
		} else {
			for (uint32_t c = 0; c < 3u; c++) {
				out->lin[r][c] = fb_s315_pack(fb_s3132_to_s315(m[r * 3u + c]));
			}
		}
	}
	out->bypass = fb_pcc_regs_is_unity(out);
}

static inline bool
fb_color_pcc_effective_linear(const struct fb_color_pcc_state *st)
{
	if (st->space_mode == FB_PCC_SPACE_LINEAR) {
		return true;
	}
	if (st->space_mode == FB_PCC_SPACE_SRGB) {
		return false;
	}
	return st->hw_linear_detected;
}

static inline void
fb_color_pcc_recompute(struct fb_color_pcc_state *st)
{
	if (st == NULL) {
		return;
	}
	fb_pcc_encode_matrix(st->stored[FB_MATRIX_TYPE_COLOR],
	    fb_color_pcc_effective_linear(st), &st->desired);
	st->dirty = !fb_pcc_regs_equal(&st->desired, &st->programmed);
}

static inline void
fb_color_pcc_init(struct fb_color_pcc_state *st)
{
	if (st == NULL) {
		return;
	}
	memset(st, 0, sizeof(*st));
	for (uint32_t i = 0; i < FB_MATRIX_SLOTS; i++) {
		fb_matrix_fill_identity(st->stored[i]);
	}
	st->desired.bypass = true;
	st->desired.lin[0][0] = (uint32_t)FB_PCC_S315_ONE;
	st->desired.lin[1][1] = (uint32_t)FB_PCC_S315_ONE;
	st->desired.lin[2][2] = (uint32_t)FB_PCC_S315_ONE;
	st->programmed = st->desired;
}

static inline bool
fb_color_pcc_attach_hw(struct fb_color_pcc_state *st, const struct fb_pcc_mmio_ops *ops,
    uint32_t ctl)
{
	struct fb_pcc_probe_snapshot snap;

	if (st == NULL || !fb_pcc_probe_read_only(ops, ctl, &snap)) {
		return false;
	}
	bool all_linear = true;
	for (uint32_t n = 0; n < FB_DPU_DSPP_COUNT; n++) {
		if ((snap.dspp_mask & (1u << n)) == 0u) {
			continue;
		}
		if ((snap.igc_ctrl[n] & 1u) == 0u || (snap.gc_ctrl[n] & 1u) == 0u) {
			all_linear = false;
			break;
		}
	}
	st->hw_ready = true;
	st->ctl = snap.ctl;
	st->dspp_mask = snap.dspp_mask;
	st->hw_linear_detected = all_linear;
	fb_color_pcc_recompute(st);
	return true;
}

static inline void
fb_color_pcc_set_policy(struct fb_color_pcc_state *st, bool enable, uint8_t space_mode)
{
	if (st == NULL) {
		return;
	}
	st->enabled_policy = enable;
	if (space_mode <= FB_PCC_SPACE_LINEAR) {
		st->space_mode = space_mode;
	}
	fb_color_pcc_recompute(st);
	if (!enable && st->hw_active) {
		st->dirty = true;
	}
}

static inline bool
fb_color_pcc_set_matrix(struct fb_color_pcc_state *st, uint32_t matrix_type,
    const int64_t m[FB_MATRIX_ELEMENTS])
{
	if (st == NULL || m == NULL || matrix_type >= FB_MATRIX_SLOTS) {
		return false;
	}
	st->set_calls++;
	memcpy(st->stored[matrix_type], m, FB_MATRIX_BYTES);
	st->stored_mask |= (uint16_t)(1u << matrix_type);
	if (matrix_type == FB_MATRIX_TYPE_COLOR) {
		st->set_color_calls++;
		fb_color_pcc_recompute(st);
	}
	return true;
}

static inline bool
fb_color_pcc_get_matrix(struct fb_color_pcc_state *st, uint32_t matrix_type,
    int64_t out[FB_MATRIX_ELEMENTS])
{
	if (st == NULL || out == NULL || matrix_type >= FB_MATRIX_SLOTS) {
		return false;
	}
	st->get_calls++;
	memcpy(out, st->stored[matrix_type], FB_MATRIX_BYTES);
	return true;
}

static inline bool
fb_color_pcc_needs_hw_flush(const struct fb_color_pcc_state *st)
{
	if (st == NULL || !st->hw_ready) {
		return false;
	}
	bool want_bypass = (!st->enabled_policy) || st->desired.bypass;
	if (want_bypass) {
		return st->hw_active;
	}
	return st->dirty || !st->hw_active || !fb_pcc_regs_equal(&st->desired, &st->programmed);
}

static inline uint32_t
fb_color_pcc_prepare_flush(struct fb_color_pcc_state *st, const struct fb_pcc_mmio_ops *ops)
{
	if (st == NULL || ops == NULL || ops->wr == NULL || !st->hw_ready) {
		return 0u;
	}
	bool want_bypass = (!st->enabled_policy) || st->desired.bypass;
	if (want_bypass) {
		if (!st->hw_active) {
			st->dirty = false;
			return 0u;
		}
		for (uint32_t n = 0; n < FB_DPU_DSPP_COUNT; n++) {
			if ((st->dspp_mask & (1u << n)) == 0u) {
				continue;
			}
			uint32_t pcc = FB_DPU_DSPP(n) + FB_DPU_DSPP_PCC_OFF;
			ops->wr(ops->ctx, pcc + FB_PCC_EN_OFF, FB_PCC_EN_DISABLE);
			ops->wr(ops->ctx, FB_DPU_CTL(st->ctl) + FB_DPU_CTL_DSPP_FLUSH(n),
			    FB_DPU_CTL_DSPP_PCC_BIT);
		}
		st->hw_active = false;
		memset(&st->programmed, 0, sizeof(st->programmed));
		st->programmed.bypass = true;
		st->programmed.lin[0][0] = (uint32_t)FB_PCC_S315_ONE;
		st->programmed.lin[1][1] = (uint32_t)FB_PCC_S315_ONE;
		st->programmed.lin[2][2] = (uint32_t)FB_PCC_S315_ONE;
		st->dirty = false;
		st->hw_bypasses++;
		return FB_DPU_CTL_FLUSH_DSPP_SUBBLK;
	}

	if (!st->dirty && st->hw_active && fb_pcc_regs_equal(&st->desired, &st->programmed)) {
		return 0u;
	}

	for (uint32_t n = 0; n < FB_DPU_DSPP_COUNT; n++) {
		if ((st->dspp_mask & (1u << n)) == 0u) {
			continue;
		}
		uint32_t pcc = FB_DPU_DSPP(n) + FB_DPU_DSPP_PCC_OFF;
		for (uint32_t i = 0; i < FB_PCC_COEFF_COUNT; i++) {
			uint32_t off = FB_PCC_COEFF_FIRST_OFF + 4u * i;
			uint32_t val = 0u;
			if (off >= 0x10u && off <= 0x30u) {
				uint32_t idx = (off - 0x10u) / 4u;
				val = st->desired.lin[idx / 3u][idx % 3u];
			} else if (off == FB_PCC_RR_DIAG_OFF) {
				val = st->desired.quad[0];
			} else if (off == FB_PCC_GG_DIAG_OFF) {
				val = st->desired.quad[1];
			} else if (off == FB_PCC_BB_DIAG_OFF) {
				val = st->desired.quad[2];
			}
			ops->wr(ops->ctx, pcc + off, val);
		}
		ops->wr(ops->ctx, pcc + FB_PCC_EN_OFF, FB_PCC_EN_ENABLE);
		ops->wr(ops->ctx, FB_DPU_CTL(st->ctl) + FB_DPU_CTL_DSPP_FLUSH(n),
		    FB_DPU_CTL_DSPP_PCC_BIT);
	}
	st->hw_active = true;
	st->hw_ever_active = true;
	st->programmed = st->desired;
	st->dirty = false;
	st->hw_writes++;
	return FB_DPU_CTL_FLUSH_DSPP_SUBBLK;
}

/*
 * Disable hardware PCC permanently for loader return / poweroff quiesce so a
 * subsequent boot-framebuffer flip_program(0) cannot re-enable PCC.
 */
static inline uint32_t
fb_color_pcc_quiesce(struct fb_color_pcc_state *st, const struct fb_pcc_mmio_ops *ops)
{
	if (st == NULL || ops == NULL || ops->wr == NULL || !st->hw_ready) {
		return 0u;
	}
	st->enabled_policy = false;
	st->dirty = false;
	if (!st->hw_active && !st->hw_ever_active) {
		return 0u;
	}
	for (uint32_t n = 0; n < FB_DPU_DSPP_COUNT; n++) {
		if ((st->dspp_mask & (1u << n)) == 0u) {
			continue;
		}
		uint32_t pcc = FB_DPU_DSPP(n) + FB_DPU_DSPP_PCC_OFF;
		ops->wr(ops->ctx, pcc + FB_PCC_EN_OFF, FB_PCC_EN_DISABLE);
		ops->wr(ops->ctx, FB_DPU_CTL(st->ctl) + FB_DPU_CTL_DSPP_FLUSH(n),
		    FB_DPU_CTL_DSPP_PCC_BIT);
	}
	st->hw_active = false;
	st->hw_ever_active = false;
	memset(&st->programmed, 0, sizeof(st->programmed));
	st->programmed.bypass = true;
	st->programmed.lin[0][0] = (uint32_t)FB_PCC_S315_ONE;
	st->programmed.lin[1][1] = (uint32_t)FB_PCC_S315_ONE;
	st->programmed.lin[2][2] = (uint32_t)FB_PCC_S315_ONE;
	st->hw_quiesces++;
	return FB_DPU_CTL_FLUSH_DSPP_SUBBLK;
}

#ifdef __cplusplus
}
#endif

#endif /* _MINI_FRAMEBUFFER_COLOR_MATRIX_H_ */
