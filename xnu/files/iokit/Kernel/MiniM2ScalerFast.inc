/*
 * Fast integer fixed-point & LUT transfer paths for MiniM2Scaler (included by MiniM2Scaler.cpp).
 * Keeps full-frame BGRA -> 420f/420v division-free and handles same-size or scaled/rotated
 * 8-bit biplanar YUV range conversion (420f <-> 420v) without an RGB round-trip.
 */

struct m2_range_lut {
	uint8_t table[256];
};

static constexpr struct m2_range_lut
m2BuildFullToVideoLut(uint32_t span)
{
	struct m2_range_lut out = {};
	for (uint32_t i = 0; i < 256u; i++) {
		out.table[i] = (uint8_t)(16u + (span * i + 127u) / 255u);
	}
	return out;
}

static constexpr struct m2_range_lut
m2BuildVideoToFullLut(uint32_t span)
{
	struct m2_range_lut out = {};
	uint32_t maxCode = 16u + span;
	for (uint32_t i = 0; i < 256u; i++) {
		if (i <= 16u) {
			out.table[i] = 0u;
		} else if (i >= maxCode) {
			out.table[i] = 255u;
		} else {
			out.table[i] = (uint8_t)((255u * (i - 16u) + (span / 2u)) / span);
		}
	}
	return out;
}

static constexpr struct m2_range_lut kM2LutFullToVideoY  = m2BuildFullToVideoLut(219u);
static constexpr struct m2_range_lut kM2LutFullToVideoUV = m2BuildFullToVideoLut(224u);
static constexpr struct m2_range_lut kM2LutVideoToFullY  = m2BuildVideoToFullLut(219u);
static constexpr struct m2_range_lut kM2LutVideoToFullUV = m2BuildVideoToFullLut(224u);

/* Remap an 8-bit rectangular byte region through a 256-byte LUT (supports src == dst in-place). */
static bool
m2ApplyLutRect(const uint8_t *src, uint32_t srcPitch, uint8_t *dst, uint32_t dstPitch,
    uint32_t widthBytes, uint32_t rows, const uint8_t lut[256],
    const volatile uint32_t *abortGen, uint32_t startGen)
{
	for (uint32_t y = 0; y < rows; y++) {
		if (m2Aborted(abortGen, startGen)) {
			return false;
		}
		const uint8_t *in = src + (size_t)y * srcPitch;
		uint8_t *out = dst + (size_t)y * dstPitch;
		uint32_t x = 0;
		for (; x + 4u <= widthBytes; x += 4u) {
			out[x + 0u] = lut[in[x + 0u]];
			out[x + 1u] = lut[in[x + 1u]];
			out[x + 2u] = lut[in[x + 2u]];
			out[x + 3u] = lut[in[x + 3u]];
		}
		for (; x < widthBytes; x++) {
			out[x] = lut[in[x]];
		}
	}
	return true;
}

template <bool FullRange>
static inline uint8_t
m2BgraToLuma(int b, int g, int r)
{
	if constexpr (FullRange) {
		return (uint8_t)((77 * r + 150 * g + 29 * b + 128) >> 8);
	} else {
		return (uint8_t)clampS32(((66 * r + 129 * g + 25 * b + 128) >> 8) + 16, 16, 235);
	}
}

template <bool FullRange>
static inline void
m2BgraToChroma(int b, int g, int r, uint8_t *uv)
{
	if constexpr (FullRange) {
		uv[0] = (uint8_t)clampS32(((-43 * r - 85 * g + 128 * b + 128) >> 8) + 128, 0, 255);
		uv[1] = (uint8_t)clampS32(((128 * r - 107 * g - 21 * b + 128) >> 8) + 128, 0, 255);
	} else {
		uv[0] = (uint8_t)clampS32(((-38 * r - 74 * g + 112 * b + 128) >> 8) + 128, 16, 240);
		uv[1] = (uint8_t)clampS32(((112 * r - 94 * g - 18 * b + 128) >> 8) + 128, 16, 240);
	}
}

/*
 * Division-free full-frame BGRA -> 420f/420v writeback.
 * For dimensions <= 65535, step = ceil(2^32 * src / dst) satisfies
 * ((uint64_t)i * step) >> 32 == (uint64_t)i * src / dst bit-for-bit for all 0 <= i < dst
 * (since (dst - 1)^2 < 2^32), avoiding both per-pixel UDIV and branch mispredictions.
 * Computes chroma only for the top-left pixel of each 2x2 block.
 */
template <bool FullRange>
static IOReturn
m2FastBgraTo420(const uint8_t *sp0, uint32_t sw0, uint32_t sh0, uint32_t sbpr0,
    uint8_t *dp0, uint32_t dbpr0, uint8_t *dp1, uint32_t dbpr1,
    uint32_t dw, uint32_t dh, const volatile uint32_t *abortGen, uint32_t startGen)
{
	const bool fastScale = (sw0 <= 65535u && dw <= 65535u && sh0 <= 65535u && dh <= 65535u);
	const uint64_t stepY = fastScale ? ((((uint64_t)sh0 << 32) + dh - 1u) / dh) : 0u;
	const uint64_t stepX = fastScale ? ((((uint64_t)sw0 << 32) + dw - 1u) / dw) : 0u;
	const bool unscaledX = (sw0 == dw);

	for (uint32_t y = 0; y < dh; y++) {
		if (m2Aborted(abortGen, startGen)) {
			return kIOReturnAborted;
		}
		const uint32_t sy = fastScale ? (uint32_t)(((uint64_t)y * stepY) >> 32) :
		    (uint32_t)(((uint64_t)y * sh0) / dh);
		const uint8_t *row = sp0 + (size_t)sy * sbpr0;
		uint8_t *luma = dp0 + (size_t)y * dbpr0;

		if ((y & 1u) == 0u) {
			uint8_t *uv = dp1 + (size_t)(y >> 1) * dbpr1;
			if (unscaledX) {
				for (uint32_t x = 0; x < dw; x += 2u) {
					const uint8_t *p0 = row + (size_t)x * 4u;
					int b0 = p0[0], g0 = p0[1], r0 = p0[2];
					luma[x] = m2BgraToLuma<FullRange>(b0, g0, r0);
					m2BgraToChroma<FullRange>(b0, g0, r0, uv + x);
					luma[x + 1u] = m2BgraToLuma<FullRange>(p0[4], p0[5], p0[6]);
				}
			} else if (fastScale) {
				for (uint32_t x = 0; x < dw; x += 2u) {
					const uint32_t sx0 = (uint32_t)(((uint64_t)x * stepX) >> 32);
					const uint32_t sx1 = (uint32_t)(((uint64_t)(x + 1u) * stepX) >> 32);
					const uint8_t *p0 = row + (size_t)sx0 * 4u;
					const uint8_t *p1 = row + (size_t)sx1 * 4u;
					int b0 = p0[0], g0 = p0[1], r0 = p0[2];
					luma[x] = m2BgraToLuma<FullRange>(b0, g0, r0);
					m2BgraToChroma<FullRange>(b0, g0, r0, uv + x);
					luma[x + 1u] = m2BgraToLuma<FullRange>(p1[0], p1[1], p1[2]);
				}
			} else {
				for (uint32_t x = 0; x < dw; x += 2u) {
					const uint8_t *p0 = row + ((uint64_t)x * sw0 / dw) * 4u;
					const uint8_t *p1 = row + ((uint64_t)(x + 1u) * sw0 / dw) * 4u;
					int b0 = p0[0], g0 = p0[1], r0 = p0[2];
					luma[x] = m2BgraToLuma<FullRange>(b0, g0, r0);
					m2BgraToChroma<FullRange>(b0, g0, r0, uv + x);
					luma[x + 1u] = m2BgraToLuma<FullRange>(p1[0], p1[1], p1[2]);
				}
			}
		} else if (unscaledX) {
			for (uint32_t x = 0; x < dw; x += 2u) {
				const uint8_t *p = row + (size_t)x * 4u;
				luma[x] = m2BgraToLuma<FullRange>(p[0], p[1], p[2]);
				luma[x + 1u] = m2BgraToLuma<FullRange>(p[4], p[5], p[6]);
			}
		} else if (fastScale) {
			for (uint32_t x = 0; x < dw; x += 2u) {
				const uint32_t sx0 = (uint32_t)(((uint64_t)x * stepX) >> 32);
				const uint32_t sx1 = (uint32_t)(((uint64_t)(x + 1u) * stepX) >> 32);
				const uint8_t *p0 = row + (size_t)sx0 * 4u;
				const uint8_t *p1 = row + (size_t)sx1 * 4u;
				luma[x] = m2BgraToLuma<FullRange>(p0[0], p0[1], p0[2]);
				luma[x + 1u] = m2BgraToLuma<FullRange>(p1[0], p1[1], p1[2]);
			}
		} else {
			for (uint32_t x = 0; x < dw; x += 2u) {
				const uint8_t *p0 = row + ((uint64_t)x * sw0 / dw) * 4u;
				const uint8_t *p1 = row + ((uint64_t)(x + 1u) * sw0 / dw) * 4u;
				luma[x] = m2BgraToLuma<FullRange>(p0[0], p0[1], p0[2]);
				luma[x + 1u] = m2BgraToLuma<FullRange>(p1[0], p1[1], p1[2]);
			}
		}
	}
	return kIOReturnSuccess;
}
