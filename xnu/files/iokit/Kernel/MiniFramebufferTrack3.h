/*
 * Track 3 pure-integer foundation for K90 (SM8750, DPU 12.0) frame-synchronous
 * brightness and atomic DSPP PCC v6.0 EDR headroom compensation.
 *
 * Strictly integer-only (no float/double arithmetic or libm; XNU arm64 kernel
 * compiles with -mgeneral-regs-only). Pure C11/C++17 header so both XNU IOKit
 * drivers and ASan/UBSan host tests execute the exact same decoder, delta state
 * machine, sRGB quadratic solver, and SM8750 DPU 12.0 register encoder.
 *
 * Verified sources:
 *   - 23G90 IOMobileFramebuffer / QuartzCore / BrightnessControl DSC disassembly
 *     (SwapBegin 0x229493a8c, SwapSet* 0x2294952e8/0x2294babcc/0x2294953a4/
 *     0x2294bac34/0x2294bad60, QuartzCore delta writers 0x183f54930..0x183f55bc8).
 *   - K90 merged DTS (docs/analysis/data/annibale.dts.gz) and stock SM8750 DPU 12.0
 *     msm_drm.ko (dspp_pcc 0x10273c, sde_setup_dspp_pccv4 0xec254,
 *     reg_dmav1_setup_dspp_pcc_common 0xdb868, sde_ctl_parse_dt 0xf8ea0..0xf8f68,
 *     sde_hw_ctl_update_bitmask_dspp_subblk 0x109da4, sde_hw_ctl_trigger_flush_v1
 *     0x107d68, dspp_sub_blk_flush_tbl .rodata+0x827f4).
 *   - K90 OTA mdss_dsi_p11_42_0d_0a_dsc_cmd_bl.json (40-point curve, Zone 3 HBM
 *     points [33..39], RemapThreshold = 13500 / 0x34bc -> 1999.71 nits).
 *     HBM overdrive (> 0x1a5e) remains gated and unwired until R1/R3 device checks
 *     and explicit user sign-off.
 */
#ifndef _MINI_FRAMEBUFFER_TRACK3_H_
#define _MINI_FRAMEBUFFER_TRACK3_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- 23G90 SwapEnd raw 0x588-byte buffer offsets (relative to fb + 0x18) ---- */

#define FB_SWAP_RAW_MIN_BYTES           0x588u
#define FB_SWAP_OFF_BRT_FLAG            0x354u
#define FB_SWAP_OFF_BRT_VAL             0x35eu
#define FB_SWAP_OFF_LIMIT_FLAG          0x359u
#define FB_SWAP_OFF_LIMIT_VAL           0x376u
#define FB_SWAP_OFF_EDR_FLAG            0x35au
#define FB_SWAP_OFF_EDR_VAL             0x37eu
#define FB_SWAP_OFF_HEADROOM_FLAG       0x35cu
#define FB_SWAP_OFF_HEADROOM_VAL        0x3e6u
#define FB_SWAP_LAYER_MAX               4u
#define FB_SWAP_OFF_LAYER_EDR_VAL(l)    (0x534u + 9u * (uint32_t)(l))
#define FB_SWAP_OFF_LAYER_EDR_FLAG(l)   (0x53cu + 9u * (uint32_t)(l))

/* Fixed-point & clamping bounds */
#define FB_TRACK3_Q16_ONE               0x10000u
#define FB_TRACK3_NITS_MAX_MN           10000000u       /* 10000.0 nits ceiling */
#define FB_TRACK3_EDR_MAX_Q16           (16u * FB_TRACK3_Q16_ONE)

/* Validation failure bitmask bits in fb_swap_brightness.invalid_mask */
#define FB_SWAP_INV_BRT                 (1u << 0)
#define FB_SWAP_INV_LIMIT               (1u << 1)
#define FB_SWAP_INV_EDR                 (1u << 2)
#define FB_SWAP_INV_HEADROOM            (1u << 3)
#define FB_SWAP_INV_LAYER(l)            (1u << (4u + (uint32_t)(l)))

/* ---- K90 OTA Zone 3 HBM calibration constants (dormant until user unlock) ---- */

#define FB_K90_SDR_DBV_MAX              0x1a5eu         /* 6750 -> 776.64 nits */
#define FB_K90_SDR_MN_MAX               776640u
#define FB_K90_HBM_DBV_MAX              0x34bcu         /* 13500 -> 1999.71 nits */
#define FB_K90_HBM_MN_MAX               1999710u
#define FB_K90_HBM_MN_Q16               0x07cfb5c2u     /* (1999710 << 16) / 1000 */
#define FB_K90_EDR_POTENTIAL_Q16        0x00029327u     /* (1999710 << 16) / 776640 = 2.5748 */
#define FB_K90_HBM_POINT_COUNT          7u

struct fb_k90_dbv_point {
	uint16_t dbv;
	uint32_t millinits;
};

static const struct fb_k90_dbv_point kFBK90HBMPoints[FB_K90_HBM_POINT_COUNT] = {
	{ 7644u,   908530u },
	{ 8316u,  1010820u },
	{ 9632u,  1224480u },
	{ 10744u, 1412560u },
	{ 11820u, 1614980u },
	{ 12784u, 1817180u },
	{ 13500u, 1999710u },
};

/* ---- SM8750 DPU 12.0 DSPP PCC v6.0 register map (offsets from MDSS 0x0ae00000) ---- */

#define FB_DPU_MDP_OFF                  0x1000u
#define FB_DPU_CTL_COUNT                6u
#define FB_DPU_CTL(n)                   (FB_DPU_MDP_OFF + 0x15000u + 0x1000u * (uint32_t)(n))
#define FB_DPU_CTL_FLUSH                0x018u
#define FB_DPU_CTL_LAYER_ACTIVE         0x130u
#define FB_DPU_CTL_DSPP_FLUSH(n)        (0x13cu + 4u * (uint32_t)(n))
#define FB_DPU_CTL_DSPP_PCC_BIT         (1u << 4)       /* dspp_sub_blk_flush_tbl[2] = 4 */
#define FB_DPU_CTL_FLUSH_DSPP_SUBBLK    (1u << 29)      /* BIT(29) in CTL_FLUSH */

#define FB_DPU_DSPP_COUNT               4u
#define FB_DPU_DSPP(n)                  (FB_DPU_MDP_OFF + 0x54000u + 0x2000u * (uint32_t)(n))
#define FB_DPU_DSPP_IGC_OFF             0x1260u         /* IGC v5.0 */
#define FB_DPU_DSPP_PCC_OFF             0x1700u         /* PCC v6.0 */
#define FB_DPU_DSPP_GC_OFF              0x17c0u         /* GC v2.0 */

#define FB_PCC_EN_OFF                   0x00u
#define FB_PCC_EN_DISABLE               0x0u
#define FB_PCC_EN_ENABLE                0x1u
#define FB_PCC_EN_BEFORE_BIT            (1u << 16)

/* 33 s3.15 coefficient registers (+0x04..+0x84, 11 terms x 3 channels R/G/B) */
#define FB_PCC_COEFF_FIRST_OFF          0x04u
#define FB_PCC_COEFF_COUNT              33u
#define FB_PCC_R_DIAG_OFF               0x10u           /* PCC_R_OFF + 0 */
#define FB_PCC_G_DIAG_OFF               0x20u           /* PCC_G_OFF (0x1c) + 4 */
#define FB_PCC_B_DIAG_OFF               0x30u           /* PCC_B_OFF (0x28) + 8 */
#define FB_PCC_RR_DIAG_OFF              0x64u           /* PCC_RR_OFF + 0 */
#define FB_PCC_GG_DIAG_OFF              0x74u           /* PCC_GG_OFF (0x70) + 4 */
#define FB_PCC_BB_DIAG_OFF              0x84u           /* PCC_BB_OFF (0x7c) + 8 */
#define FB_PCC_UNITY_S315               0x8000          /* 1.0 in s3.15 */

/* ---- Pure-integer IEEE-754 binary64 -> rounded scaled unsigned integer ---- */

static inline bool
fb_ieee754_u64_to_scaled(uint64_t bits, uint32_t scale, uint64_t max_out,
    bool clamp_overflow, uint64_t *out)
{
	uint32_t sign = (uint32_t)(bits >> 63);
	uint32_t exp = (uint32_t)((bits >> 52) & 0x7ffu);
	uint64_t frac = bits & ((1ULL << 52) - 1ULL);

	if (out == NULL) {
		return false;
	}
	*out = 0;
	if (exp == 0x7ffu) {
		return false;                           /* NaN or +/-Inf */
	}
	if (exp == 0u && frac == 0u) {
		return true;                            /* +0.0 or -0.0 */
	}
	if (sign != 0u) {
		return false;                           /* strictly negative */
	}
	if (exp == 0u || scale == 0u) {
		return true;                            /* positive subnormal (< 2.3e-308) or scale=0 -> 0 */
	}
	uint64_t mant = (1ULL << 52) | frac;
	int32_t shift = (int32_t)exp - 1023 - 52;
	__uint128_t num = (__uint128_t)mant * (__uint128_t)scale;
	uint64_t val = 0;

	if (shift >= 0) {
		if (shift >= 64 || (num >> (64u - (uint32_t)shift)) != 0u) {
			if (!clamp_overflow) {
				return false;
			}
			*out = max_out;
			return true;
		}
		uint64_t shifted = (uint64_t)(num << (uint32_t)shift);
		if (shifted > max_out) {
			if (!clamp_overflow) {
				return false;
			}
			*out = max_out;
			return true;
		}
		val = shifted;
	} else {
		uint32_t rsh = (uint32_t)(-shift);
		if (rsh >= 128u) {
			val = 0;
		} else {
			__uint128_t half = (__uint128_t)1u << (rsh - 1u);
			__uint128_t q = (num + half) >> rsh;
			if (q > (__uint128_t)max_out) {
				if (!clamp_overflow) {
					return false;
				}
				*out = max_out;
				return true;
			}
			val = (uint64_t)q;
		}
	}
	*out = val;
	return true;
}

static inline uint64_t
fb_read_unaligned_u64(const uint8_t *p)
{
	uint64_t v = 0;
	memcpy(&v, p, sizeof(v));
	return v;
}

/* ---- SwapEnd 5-group extraction (before 0x4b4 truncation) ---- */

struct fb_swap_brightness {
	bool     has_brightness;
	bool     has_limit;
	bool     has_display_edr;
	bool     has_headroom;
	bool     has_layer_edr[FB_SWAP_LAYER_MAX];
	uint32_t invalid_mask;
	uint64_t brightness_mn;
	uint64_t limit_mn;
	uint32_t display_edr_q16;
	uint32_t headroom_q16;
	uint32_t layer_edr_q16[FB_SWAP_LAYER_MAX];
};

static inline void
fb_swap_extract_brightness(const uint8_t *raw, size_t raw_len,
    struct fb_swap_brightness *out)
{
	if (out == NULL) {
		return;
	}
	memset(out, 0, sizeof(*out));
	if (raw == NULL) {
		return;
	}

	if (raw_len >= FB_SWAP_OFF_BRT_VAL + 8u && raw[FB_SWAP_OFF_BRT_FLAG] != 0u) {
		uint64_t mn = 0;
		if (fb_ieee754_u64_to_scaled(fb_read_unaligned_u64(raw + FB_SWAP_OFF_BRT_VAL),
		    1000u, FB_TRACK3_NITS_MAX_MN, true, &mn)) {
			out->has_brightness = true;
			out->brightness_mn = mn;
		} else {
			out->invalid_mask |= FB_SWAP_INV_BRT;
		}
	}

	if (raw_len >= FB_SWAP_OFF_LIMIT_VAL + 8u && raw[FB_SWAP_OFF_LIMIT_FLAG] != 0u) {
		uint64_t mn = 0;
		if (fb_ieee754_u64_to_scaled(fb_read_unaligned_u64(raw + FB_SWAP_OFF_LIMIT_VAL),
		    1000u, FB_TRACK3_NITS_MAX_MN, true, &mn)) {
			out->has_limit = true;
			out->limit_mn = mn;
		} else {
			out->invalid_mask |= FB_SWAP_INV_LIMIT;
		}
	}

	if (raw_len >= FB_SWAP_OFF_EDR_VAL + 8u && raw[FB_SWAP_OFF_EDR_FLAG] != 0u) {
		uint64_t q16 = 0;
		if (fb_ieee754_u64_to_scaled(fb_read_unaligned_u64(raw + FB_SWAP_OFF_EDR_VAL),
		    FB_TRACK3_Q16_ONE, FB_TRACK3_EDR_MAX_Q16, true, &q16)) {
			out->has_display_edr = true;
			out->display_edr_q16 = (uint32_t)q16;
		} else {
			out->invalid_mask |= FB_SWAP_INV_EDR;
		}
	}

	if (raw_len >= FB_SWAP_OFF_HEADROOM_VAL + 8u && raw[FB_SWAP_OFF_HEADROOM_FLAG] != 0u) {
		uint64_t q16 = 0;
		if (fb_ieee754_u64_to_scaled(fb_read_unaligned_u64(raw + FB_SWAP_OFF_HEADROOM_VAL),
		    FB_TRACK3_Q16_ONE, FB_TRACK3_EDR_MAX_Q16, true, &q16)) {
			out->has_headroom = true;
			out->headroom_q16 = (uint32_t)q16;
		} else {
			out->invalid_mask |= FB_SWAP_INV_HEADROOM;
		}
	}

	for (uint32_t l = 0; l < FB_SWAP_LAYER_MAX; l++) {
		uint32_t foff = FB_SWAP_OFF_LAYER_EDR_FLAG(l);
		uint32_t voff = FB_SWAP_OFF_LAYER_EDR_VAL(l);
		if (raw_len >= (size_t)foff + 1u && raw[foff] != 0u) {
			uint64_t q16 = 0;
			if (fb_ieee754_u64_to_scaled(fb_read_unaligned_u64(raw + voff),
			    FB_TRACK3_Q16_ONE, FB_TRACK3_EDR_MAX_Q16, true, &q16)) {
				out->has_layer_edr[l] = true;
				out->layer_edr_q16[l] = (uint32_t)q16;
			} else {
				out->invalid_mask |= FB_SWAP_INV_LAYER(l);
			}
		}
	}
}

/* ---- Cross-swap delta-encoded EDR & panel brightness state machine ---- */

struct fb_frame_edr_state {
	bool     brightness_claimed;
	uint64_t active_brightness_mn;
	uint64_t active_limit_mn;
	uint32_t active_display_edr_q16;
	uint32_t active_headroom_q16;
	uint64_t swaps_seen;
	uint64_t brt_updates;
	uint64_t edr_updates;
	uint64_t headroom_updates;
	uint64_t layer_comp_updates;
	uint64_t invalid_packets;
};

struct fb_frame_edr_decision {
	bool     write_panel;
	uint64_t effective_panel_mn;
	uint32_t gain_linear_q16;
	bool     pcc_active;
};

static inline void
fb_frame_edr_init(struct fb_frame_edr_state *st)
{
	if (st == NULL) {
		return;
	}
	memset(st, 0, sizeof(*st));
	st->active_display_edr_q16 = FB_TRACK3_Q16_ONE;
	st->active_headroom_q16 = FB_TRACK3_Q16_ONE;
}

static inline void
fb_frame_edr_apply(struct fb_frame_edr_state *st, const struct fb_swap_brightness *pkt,
    uint64_t user_cap_mn, uint64_t thermal_cap_mn, uint64_t min_mn, uint64_t max_mn,
    struct fb_frame_edr_decision *out)
{
	if (st == NULL || out == NULL) {
		return;
	}
	memset(out, 0, sizeof(*out));
	out->gain_linear_q16 = FB_TRACK3_Q16_ONE;
	st->swaps_seen++;

	if (pkt != NULL) {
		if (pkt->invalid_mask != 0u) {
			st->invalid_packets++;
		}
		if (pkt->has_brightness) {
			st->brightness_claimed = true;
			st->active_brightness_mn = pkt->brightness_mn;
			st->brt_updates++;
		}
		if (pkt->has_limit) {
			st->active_limit_mn = pkt->limit_mn;
		}
		if (pkt->has_display_edr) {
			st->active_display_edr_q16 = pkt->display_edr_q16 < FB_TRACK3_Q16_ONE
			    ? FB_TRACK3_Q16_ONE : pkt->display_edr_q16;
			st->edr_updates++;
		}
		if (pkt->has_headroom) {
			st->active_headroom_q16 = pkt->headroom_q16;
			st->headroom_updates++;
		}
		for (uint32_t l = 0; l < FB_SWAP_LAYER_MAX; l++) {
			if (pkt->has_layer_edr[l]) {
				st->layer_comp_updates++;
			}
		}
	}

	if (st->brightness_claimed) {
		uint64_t mn = st->active_brightness_mn;
		if (st->active_limit_mn != 0u && mn > st->active_limit_mn) {
			mn = st->active_limit_mn;
		}
		if (user_cap_mn != 0u && mn > user_cap_mn) {
			mn = user_cap_mn;
		}
		if (thermal_cap_mn != 0u && mn > thermal_cap_mn) {
			mn = thermal_cap_mn;
		}
		if (mn < min_mn) {
			mn = min_mn;
		} else if (mn > max_mn) {
			mn = max_mn;
		}
		out->write_panel = true;
		out->effective_panel_mn = mn;
	}

	if (st->active_display_edr_q16 > FB_TRACK3_Q16_ONE) {
		if (st->active_headroom_q16 >= st->active_display_edr_q16) {
			out->gain_linear_q16 = FB_TRACK3_Q16_ONE;
		} else {
			uint64_t num = ((uint64_t)st->active_headroom_q16 << 16) +
			    (uint64_t)(st->active_display_edr_q16 >> 1);
			uint64_t g = num / (uint64_t)st->active_display_edr_q16;
			if (g > FB_TRACK3_Q16_ONE) {
				g = FB_TRACK3_Q16_ONE;
			}
			out->gain_linear_q16 = (uint32_t)g;
		}
	}
	out->pcc_active = (out->gain_linear_q16 < FB_TRACK3_Q16_ONE);
}

/* ---- Pure-integer 2nd-order sRGB diagonal PCC solver (V' = a*V + b*V^2, s3.15) ---- */

struct fb_pcc_srgb_entry {
	uint16_t a;
	uint16_t b;
};

/* 65 uniform steps over gain_linear in [0.0, 1.0] (step 1/64, max interp diff <= 6/32768). */
static const struct fb_pcc_srgb_entry kFBPccSrgbTable[65] = {
	{     0u,    0u }, {  1338u, 2971u }, {  3294u, 3061u }, {  4860u, 2996u },
	{  6184u, 2903u }, {  7342u, 2806u }, {  8381u, 2710u }, {  9329u, 2618u },
	{ 10203u, 2529u }, { 11019u, 2445u }, { 11785u, 2364u }, { 12508u, 2287u },
	{ 13195u, 2213u }, { 13850u, 2142u }, { 14477u, 2073u }, { 15078u, 2007u },
	{ 15657u, 1943u }, { 16215u, 1881u }, { 16755u, 1820u }, { 17278u, 1762u },
	{ 17785u, 1705u }, { 18278u, 1650u }, { 18757u, 1596u }, { 19224u, 1543u },
	{ 19679u, 1492u }, { 20123u, 1441u }, { 20558u, 1392u }, { 20982u, 1344u },
	{ 21398u, 1297u }, { 21805u, 1251u }, { 22204u, 1205u }, { 22595u, 1161u },
	{ 22979u, 1117u }, { 23356u, 1074u }, { 23727u, 1032u }, { 24091u,  991u },
	{ 24449u,  950u }, { 24802u,  910u }, { 25149u,  870u }, { 25490u,  831u },
	{ 25827u,  793u }, { 26159u,  755u }, { 26486u,  717u }, { 26808u,  681u },
	{ 27127u,  644u }, { 27441u,  608u }, { 27751u,  573u }, { 28057u,  538u },
	{ 28359u,  504u }, { 28658u,  469u }, { 28953u,  436u }, { 29245u,  402u },
	{ 29533u,  369u }, { 29819u,  337u }, { 30101u,  305u }, { 30380u,  273u },
	{ 30656u,  241u }, { 30929u,  210u }, { 31200u,  179u }, { 31467u,  149u },
	{ 31732u,  118u }, { 31995u,   88u }, { 32255u,   59u }, { 32513u,   29u },
	{ 32768u,    0u },
};

static inline void
fb_pcc_srgb_coeffs(uint32_t gain_q16, int32_t *a_s315, int32_t *b_s315)
{
	if (a_s315 == NULL || b_s315 == NULL) {
		return;
	}
	if (gain_q16 >= FB_TRACK3_Q16_ONE) {
		*a_s315 = FB_PCC_UNITY_S315;
		*b_s315 = 0;
		return;
	}
	uint32_t idx = gain_q16 >> 10;
	int32_t rem = (int32_t)(gain_q16 & 1023u);
	int32_t a0 = (int32_t)kFBPccSrgbTable[idx].a;
	int32_t a1 = (int32_t)kFBPccSrgbTable[idx + 1u].a;
	int32_t b0 = (int32_t)kFBPccSrgbTable[idx].b;
	int32_t b1 = (int32_t)kFBPccSrgbTable[idx + 1u].b;
	int32_t da = a1 - a0;
	int32_t db = b1 - b0;

	*a_s315 = a0 + ((da * rem + (da >= 0 ? 512 : -512)) / 1024);
	*b_s315 = b0 + ((db * rem + (db >= 0 ? 512 : -512)) / 1024);
}

/* ---- SM8750 DPU 12.0 DSPP PCC v6.0 hardware probe, atomic program & quiesce ---- */

struct fb_pcc_mmio_ops {
	uint32_t (*rd)(void *ctx, uint32_t off);
	void     (*wr)(void *ctx, uint32_t off, uint32_t val);
	void     *ctx;
};

struct fb_pcc_probe_snapshot {
	bool     valid;
	uint32_t ctl;
	uint32_t dspp_mask;
	uint32_t igc_ctrl[FB_DPU_DSPP_COUNT];
	uint32_t pcc_en[FB_DPU_DSPP_COUNT];
	uint32_t gc_ctrl[FB_DPU_DSPP_COUNT];
};

struct fb_pcc_hw_state {
	bool     ready;
	bool     enabled;
	bool     ever_enabled;
	uint32_t ctl;
	uint32_t dspp_mask;
	int32_t  last_a;
	int32_t  last_b;
	uint64_t program_count;
	uint64_t bypass_count;
};

/* Strictly read-only probe (zero MMIO writes) for Track 3 Stage 1 bringup. */
static inline bool
fb_pcc_probe_read_only(const struct fb_pcc_mmio_ops *ops, uint32_t ctl,
    struct fb_pcc_probe_snapshot *out)
{
	if (out == NULL) {
		return false;
	}
	memset(out, 0, sizeof(*out));
	if (ops == NULL || ops->rd == NULL || ctl >= FB_DPU_CTL_COUNT) {
		return false;
	}
	uint32_t active = ops->rd(ops->ctx, FB_DPU_CTL(ctl) + FB_DPU_CTL_LAYER_ACTIVE);
	uint32_t mask = active & ((1u << FB_DPU_DSPP_COUNT) - 1u);

	out->ctl = ctl;
	out->dspp_mask = mask;
	for (uint32_t n = 0; n < FB_DPU_DSPP_COUNT; n++) {
		if ((mask & (1u << n)) == 0u) {
			continue;
		}
		uint32_t base = FB_DPU_DSPP(n);
		out->igc_ctrl[n] = ops->rd(ops->ctx, base + FB_DPU_DSPP_IGC_OFF);
		out->pcc_en[n] = ops->rd(ops->ctx, base + FB_DPU_DSPP_PCC_OFF + FB_PCC_EN_OFF);
		out->gc_ctrl[n] = ops->rd(ops->ctx, base + FB_DPU_DSPP_GC_OFF);
	}
	out->valid = (mask != 0u);
	return out->valid;
}

static inline bool
fb_pcc_hw_init(struct fb_pcc_hw_state *hw, uint32_t ctl, uint32_t dspp_mask)
{
	if (hw == NULL) {
		return false;
	}
	memset(hw, 0, sizeof(*hw));
	uint32_t mask = dspp_mask & ((1u << FB_DPU_DSPP_COUNT) - 1u);
	if (ctl >= FB_DPU_CTL_COUNT || mask == 0u) {
		return false;
	}
	hw->ready = true;
	hw->ctl = ctl;
	hw->dspp_mask = mask;
	return true;
}

/*
 * Program active DSPP PCC blocks and arm CTL_DSPP_n_FLUSH = BIT(4) ahead of
 * flip_program()'s single CTL_FLUSH write. Returns FB_DPU_CTL_FLUSH_DSPP_SUBBLK
 * (BIT(29)) to OR into CTL_FLUSH when registers changed, or 0 if unchanged.
 */
static inline uint32_t
fb_pcc_prepare_flush(const struct fb_pcc_mmio_ops *ops, struct fb_pcc_hw_state *hw,
    uint32_t gain_q16)
{
	if (ops == NULL || ops->wr == NULL || hw == NULL || !hw->ready) {
		return 0u;
	}
	if (gain_q16 >= FB_TRACK3_Q16_ONE) {
		if (!hw->enabled) {
			return 0u;
		}
		for (uint32_t n = 0; n < FB_DPU_DSPP_COUNT; n++) {
			if ((hw->dspp_mask & (1u << n)) == 0u) {
				continue;
			}
			uint32_t pcc = FB_DPU_DSPP(n) + FB_DPU_DSPP_PCC_OFF;
			ops->wr(ops->ctx, pcc + FB_PCC_EN_OFF, FB_PCC_EN_DISABLE);
			ops->wr(ops->ctx, FB_DPU_CTL(hw->ctl) + FB_DPU_CTL_DSPP_FLUSH(n),
			    FB_DPU_CTL_DSPP_PCC_BIT);
		}
		hw->enabled = false;
		hw->last_a = FB_PCC_UNITY_S315;
		hw->last_b = 0;
		hw->bypass_count++;
		return FB_DPU_CTL_FLUSH_DSPP_SUBBLK;
	}

	int32_t a = 0, b = 0;
	fb_pcc_srgb_coeffs(gain_q16, &a, &b);
	if (hw->enabled && hw->last_a == a && hw->last_b == b) {
		return 0u;
	}

	for (uint32_t n = 0; n < FB_DPU_DSPP_COUNT; n++) {
		if ((hw->dspp_mask & (1u << n)) == 0u) {
			continue;
		}
		uint32_t pcc = FB_DPU_DSPP(n) + FB_DPU_DSPP_PCC_OFF;
		for (uint32_t i = 0; i < FB_PCC_COEFF_COUNT; i++) {
			uint32_t off = FB_PCC_COEFF_FIRST_OFF + 4u * i;
			uint32_t val = 0u;
			if (off == FB_PCC_R_DIAG_OFF || off == FB_PCC_G_DIAG_OFF || off == FB_PCC_B_DIAG_OFF) {
				val = (uint32_t)a;
			} else if (off == FB_PCC_RR_DIAG_OFF || off == FB_PCC_GG_DIAG_OFF || off == FB_PCC_BB_DIAG_OFF) {
				val = (uint32_t)b;
			}
			ops->wr(ops->ctx, pcc + off, val);
		}
		ops->wr(ops->ctx, pcc + FB_PCC_EN_OFF, FB_PCC_EN_ENABLE);
		ops->wr(ops->ctx, FB_DPU_CTL(hw->ctl) + FB_DPU_CTL_DSPP_FLUSH(n),
		    FB_DPU_CTL_DSPP_PCC_BIT);
	}
	hw->enabled = true;
	hw->ever_enabled = true;
	hw->last_a = a;
	hw->last_b = b;
	hw->program_count++;
	return FB_DPU_CTL_FLUSH_DSPP_SUBBLK;
}

/* Disable PCC and return BIT(29) flush mask for loader return / poweroff quiesce. */
static inline uint32_t
fb_pcc_quiesce(const struct fb_pcc_mmio_ops *ops, struct fb_pcc_hw_state *hw)
{
	if (ops == NULL || ops->wr == NULL || hw == NULL || !hw->ready) {
		return 0u;
	}
	if (!hw->enabled && !hw->ever_enabled) {
		return 0u;
	}
	for (uint32_t n = 0; n < FB_DPU_DSPP_COUNT; n++) {
		if ((hw->dspp_mask & (1u << n)) == 0u) {
			continue;
		}
		uint32_t pcc = FB_DPU_DSPP(n) + FB_DPU_DSPP_PCC_OFF;
		ops->wr(ops->ctx, pcc + FB_PCC_EN_OFF, FB_PCC_EN_DISABLE);
		ops->wr(ops->ctx, FB_DPU_CTL(hw->ctl) + FB_DPU_CTL_DSPP_FLUSH(n),
		    FB_DPU_CTL_DSPP_PCC_BIT);
	}
	hw->enabled = false;
	hw->ever_enabled = false;
	hw->last_a = FB_PCC_UNITY_S315;
	hw->last_b = 0;
	return FB_DPU_CTL_FLUSH_DSPP_SUBBLK;
}

#ifdef __cplusplus
}
#endif

#endif /* _MINI_FRAMEBUFFER_TRACK3_H_ */
