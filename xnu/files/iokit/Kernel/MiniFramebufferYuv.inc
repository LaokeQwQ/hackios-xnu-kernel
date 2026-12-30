/*
 * Biplanar NV12 and P010 overlay scanout and multi-layer premultiplied srcOver
 * compositing for MiniIOMobileFramebuffer. Included by MiniIOMobileFramebuffer.cpp and by the
 * host unit test (MINI_FB_YUV_HOST_TEST).
 */

#ifndef _MINI_FRAMEBUFFER_YUV_H
#define _MINI_FRAMEBUFFER_YUV_H

#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include "MiniFramebufferMirror.h"

#ifndef FOURCC
#define FOURCC(a, b, c, d) ((uint32_t)(a) << 24 | (uint32_t)(b) << 16 | (uint32_t)(c) << 8 | (uint32_t)(d))
#endif

static inline int32_t
fbClampU8(int32_t v)
{
	return v < 0 ? 0 : (v > 255 ? 255 : v);
}

static inline bool
fbIsBiplanarYuv8(uint32_t pixelFormat, uint32_t planeCount)
{
	return planeCount == 2 &&
	    (pixelFormat == FOURCC('4', '2', '0', 'v') || pixelFormat == FOURCC('4', '2', '0', 'f'));
}

static inline bool
fbIsBiplanarYuv420(uint32_t fmt, uint32_t planes)
{
	return fbIsBiplanarYuv8(fmt, planes) || (planes == 2 &&
	    (fmt == FOURCC('x', '4', '2', '0') || fmt == FOURCC('x', 'f', '2', '0')));
}

/*
 * Convert one 8-bit YCbCr sample to opaque BGRA8888.
 * matrix uses Apple/CICP IOSurfaceYCbCrMatrix values: 1 = BT.709, 9/10 = BT.2020, 0/5/6 = BT.601.
 */
static inline uint32_t
fbYuvToBgra(uint8_t y8, uint8_t cb8, uint8_t cr8, bool fullRange, uint32_t matrix)
{
	int32_t cb = (int32_t) cb8 - 128;
	int32_t cr = (int32_t) cr8 - 128;
	int32_t r, g, b;

	if (fullRange) {
		int32_t y = (int32_t) y8;
		if (matrix == 1u) {
			r = fbClampU8(y + ((403 * cr + 128) >> 8));
			g = fbClampU8(y - ((48 * cb + 120 * cr + 128) >> 8));
			b = fbClampU8(y + ((475 * cb + 128) >> 8));
		} else if (matrix == 9u || matrix == 10u) {
			r = fbClampU8(y + ((378 * cr + 128) >> 8));
			g = fbClampU8(y - ((42 * cb + 146 * cr + 128) >> 8));
			b = fbClampU8(y + ((482 * cb + 128) >> 8));
		} else {
			r = fbClampU8(y + ((359 * cr + 128) >> 8));
			g = fbClampU8(y - ((88 * cb + 183 * cr + 128) >> 8));
			b = fbClampU8(y + ((454 * cb + 128) >> 8));
		}
	} else {
		int32_t yy = 298 * ((int32_t) y8 - 16);
		if (matrix == 1u) {
			r = fbClampU8((yy + 459 * cr + 128) >> 8);
			g = fbClampU8((yy - 55 * cb - 136 * cr + 128) >> 8);
			b = fbClampU8((yy + 541 * cb + 128) >> 8);
		} else if (matrix == 9u || matrix == 10u) {
			r = fbClampU8((yy + 430 * cr + 128) >> 8);
			g = fbClampU8((yy - 48 * cb - 166 * cr + 128) >> 8);
			b = fbClampU8((yy + 548 * cb + 128) >> 8);
		} else {
			r = fbClampU8((yy + 409 * cr + 128) >> 8);
			g = fbClampU8((yy - 100 * cb - 208 * cr + 128) >> 8);
			b = fbClampU8((yy + 516 * cb + 128) >> 8);
		}
	}
	return (uint32_t) b | ((uint32_t) g << 8) | ((uint32_t) r << 16) | 0xff000000u;
}

struct fb_yuv420_plane_view {
	const uint8_t * yBase;
	const uint8_t * uvBase;
	uint32_t        yW, yH, yBPR;
	uint32_t        uvW, uvH, uvBPR;
	bool            fullRange;
	uint32_t        matrix;
	bool            p010;
};

/* CoreVideo stores P010 components in bits 15:6 of a little-endian word.
 * Plane offsets and strides are byte counts, with no alignment assumed. */
static inline int32_t
fbP010Sample(const uint8_t *p)
{
	return ((int32_t) p[1] << 2) | (p[0] >> 6);
}

static inline uint32_t
fbP010ToBgra(const uint8_t *y, const uint8_t *uv, bool full, uint32_t matrix)
{
	/* Q12 coefficients scale the 876/896 or 1023/1023 code ranges to 255.
	 * Round only after matrix conversion to retain the low two bits. */
	struct weights { int32_t y, rCr, gCb, gCr, bCb; };
	static const struct weights coeff[3][2] = {
		{ {1192, 1634, 401, 832, 2066}, {1021, 1431, 351, 729, 1809} }, /* 601 */
		{ {1192, 1836, 218, 546, 2163}, {1021, 1608, 191, 478, 1895} }, /* 709 */
		{ {1192, 1719, 192, 666, 2193}, {1021, 1506, 168, 583, 1921} }, /* 2020 */
	};
	const struct weights *k = &coeff[matrix == 1 ? 1 : (matrix == 9 || matrix == 10) ? 2 : 0][full];
	int32_t yy = (fbP010Sample(y) - (full ? 0 : 64)) * k->y + 2048;
	int32_t cb = fbP010Sample(uv) - 512, cr = fbP010Sample(uv + 2) - 512;
	uint32_t r = fbClampU8((yy + k->rCr * cr) >> 12);
	uint32_t g = fbClampU8((yy - k->gCb * cb - k->gCr * cr) >> 12);
	uint32_t b = fbClampU8((yy + k->bCb * cb) >> 12);
	return b | (g << 8) | (r << 16) | 0xff000000u;
}

/* Nearest-neighbour sampling shares the same x coordinates down every
 * scanline. Borrow the panel-width drawLayer table under fLock, after its
 * helper rows finish, and invalidate its geometry before overwriting it.
 * No allocation and no pixel cache: video and UI contents are read afresh. */
static inline uint32_t
fbLayerColumn(int32_t x, int32_t px0, int32_t sx, int32_t sw, int64_t dw)
{
	return (uint32_t) (sx + ((int64_t) x - px0) * sw / dw);
}

static void
fbLayerColumns(uint32_t * columns, int32_t cx0, int32_t cx1, int32_t px0, int32_t sx, int32_t sw, int64_t dw)
{
	if (columns != NULL) {
		for (int32_t x = cx0; x < cx1; x++) {
			columns[x] = fbLayerColumn(x, px0, sx, sw, dw);
		}
	}
}

struct fb_bgra_overlay {
	const uint8_t *base;
	uint32_t width, height, stride;
};

/* An IOSurface can wrap caller memory with a byte offset or unaligned stride. */
static inline uint32_t
fbLoadOverlayPixel(const uint8_t *row, uint32_t column)
{
	uint32_t pixel;
	__builtin_memcpy(&pixel, row + (size_t) column * 4u, sizeof(pixel));
	return pixel;
}

/* For x < dst <= 2^16, rounding the 32.32 step up adds less than
 * dst / 2^32 <= 1 / dst to the product. Its integer part stays exact. */
static inline uint64_t
fbYuvStep(uint32_t src, uint32_t dst)
{
	return (((uint64_t) src << 32) + dst - 1u) / dst;
}

static inline uint32_t
fbYuvColumn(uint32_t x, uint32_t src, uint32_t dst, uint64_t step, bool fixed)
{
	return (uint32_t) (fixed ? ((uint64_t) x * step >> 32) : (uint64_t) x * src / dst);
}

/* A full-panel UI over the first video layer covers a transparent black background
 * outside the video. Blend before storing so the write-combined panel is never read. */
static inline __attribute__((always_inline)) bool
fbDrawYuv420Rows(uint8_t * dstBase, uint32_t dstW, uint32_t dstH, uint32_t dstRowBytes,
    const struct fb_yuv420_plane_view * v,
    int32_t sx, int32_t sy, int32_t sw, int32_t sh,
    int32_t px0, int32_t py0, int32_t px1, int32_t py1, struct fb_pixel_mirror * mirror,
    const struct fb_bgra_overlay * ui, bool fixed)
{
	if (dstBase == NULL || v == NULL || v->yBase == NULL || v->uvBase == NULL ||
	    dstW == 0 || dstH == 0 || dstRowBytes < dstW * 4u ||
	    v->yW == 0 || v->yH == 0 || v->uvW == 0 || v->uvH == 0 ||
	    v->yW > (v->yBPR >> v->p010) || v->uvW > (v->uvBPR >> (1 + v->p010))) {
		return false;
	}
	if (sw <= 0 || sh <= 0) {
		sx = sy = 0;
		sw = (int32_t) v->yW;
		sh = (int32_t) v->yH;
	}
	if (sx < 0 || sy < 0 || (uint32_t) sx >= v->yW || (uint32_t) sy >= v->yH) {
		return false;
	}
	if ((uint64_t) (uint32_t) sx + (uint64_t) (uint32_t) sw > v->yW) {
		sw = (int32_t) (v->yW - (uint32_t) sx);
	}
	if ((uint64_t) (uint32_t) sy + (uint64_t) (uint32_t) sh > v->yH) {
		sh = (int32_t) (v->yH - (uint32_t) sy);
	}
	if (sw <= 0 || sh <= 0 || px1 <= px0 || py1 <= py0) {
		return false;
	}

	int32_t cx0 = px0 < 0 ? 0 : (px0 > (int32_t) dstW ? (int32_t) dstW : px0);
	int32_t cy0 = py0 < 0 ? 0 : (py0 > (int32_t) dstH ? (int32_t) dstH : py0);
	int32_t cx1 = px1 < 0 ? 0 : (px1 > (int32_t) dstW ? (int32_t) dstW : px1);
	int32_t cy1 = py1 < 0 ? 0 : (py1 > (int32_t) dstH ? (int32_t) dstH : py1);
	if (cx1 <= cx0 || cy1 <= cy0) {
		return false;
	}

	uint32_t dw = (uint32_t) ((int64_t) px1 - px0);
	int64_t dh = (int64_t) py1 - py0;
	uint64_t videoStep = fixed ? fbYuvStep((uint32_t) sw, dw) : 0;
	uint64_t uiStep = fixed && ui ? fbYuvStep(ui->width, dstW) : 0;

	int32_t x0 = ui ? 0 : cx0, x1 = ui ? (int32_t) dstW : cx1;
	int32_t y0 = ui ? 0 : cy0, y1 = ui ? (int32_t) dstH : cy1;
	for (int32_t y = y0; y < y1; y++) {
		bool videoRow = y >= cy0 && y < cy1;
		uint32_t syRow = videoRow ? (uint32_t) (sy + ((int64_t) y - py0) * sh / dh) : 0;
		if (syRow >= v->yH) {
			syRow = v->yH - 1u;
		}
		uint32_t uvRow = syRow >> 1;
		if (uvRow >= v->uvH) {
			uvRow = v->uvH - 1u;
		}
		const uint8_t * yPtr = v->yBase + (size_t) syRow * v->yBPR;
		const uint8_t * uvPtr = v->uvBase + (size_t) uvRow * v->uvBPR;
		const uint8_t *front = ui ? ui->base + (uint64_t) y * ui->height / dstH * ui->stride : NULL;
		uint32_t * to = (uint32_t *) (dstBase + (size_t) y * dstRowBytes);
		uint32_t * mrow = NULL;
		int32_t mx0 = 0, mx1 = 0;

		if (mirror != NULL && mirror->pixels != NULL &&
		    y >= mirror->y0 && y < mirror->y0 + (int32_t) mirror->height) {
			mx0 = mirror->x0;
			mx1 = mirror->x0 + (int32_t) mirror->width;
			mrow = mirror->pixels + (uint32_t) (y - mirror->y0) * mirror->width;
		}
		if (front && !videoRow && !mrow) {
			/* Match srcOver on transparent black even if a transparent pixel carries RGB. */
			for (int32_t x = x0; x < x1; x++) {
				uint32_t column = fbYuvColumn((uint32_t) x, ui->width, dstW, uiStep, fixed);
				uint32_t sp = fbLoadOverlayPixel(front, column);
				to[x] = (sp >> 24) ? sp : 0;
			}
			continue;
		}
		for (int32_t x = x0; x < x1; x++) {
			uint32_t sp = 0;
			if (front) {
				uint32_t column = fbYuvColumn((uint32_t) x, ui->width, dstW, uiStep, fixed);
				sp = fbLoadOverlayPixel(front, column);
			}
			uint32_t px = 0;
			if (!front || ((sp >> 24) != 255u && videoRow && x >= cx0 && x < cx1)) {
				uint32_t dx = (uint32_t) ((int64_t) x - px0);
				uint32_t sxCol = (uint32_t) sx + fbYuvColumn(dx, (uint32_t) sw, dw, videoStep, fixed);
				if (sxCol >= v->yW) {
					sxCol = v->yW - 1u;
				}
				uint32_t uvCol = sxCol >> 1;
				if (uvCol >= v->uvW) {
					uvCol = v->uvW - 1u;
				}
				px = v->p010 ?
				    fbP010ToBgra(yPtr + sxCol * 2u, uvPtr + uvCol * 4u, v->fullRange, v->matrix) :
				    fbYuvToBgra(yPtr[sxCol], uvPtr[uvCol * 2u], uvPtr[uvCol * 2u + 1u], v->fullRange, v->matrix);
			}
			if (sp) {
				px = fb_pixel_src_over(px, sp);
			}
			to[x] = px;
			if (mrow != NULL && x >= mx0 && x < mx1) {
				mrow[x - mx0] = px;
			}
		}
	}
	return true;
}

static bool
fbDrawYuv420RectMirror(uint8_t * dstBase, uint32_t dstW, uint32_t dstH, uint32_t dstRowBytes,
    const struct fb_yuv420_plane_view * v,
    int32_t sx, int32_t sy, int32_t sw, int32_t sh,
    int32_t px0, int32_t py0, int32_t px1, int32_t py1, struct fb_pixel_mirror * mirror,
    const struct fb_bgra_overlay * ui)
{
	/* Keep the wide-coordinate fallback out of the per-pixel loop. */
	if (dstW <= 65536 && (int64_t) px1 - px0 <= 65536) {
		return fbDrawYuv420Rows(dstBase, dstW, dstH, dstRowBytes, v, sx, sy, sw, sh,
		    px0, py0, px1, py1, mirror, ui, true);
	}
	return fbDrawYuv420Rows(dstBase, dstW, dstH, dstRowBytes, v, sx, sy, sw, sh,
	    px0, py0, px1, py1, mirror, ui, false);
}

static bool
fbDrawYuv420Rect(uint8_t * dstBase, uint32_t dstW, uint32_t dstH, uint32_t dstRowBytes,
    const struct fb_yuv420_plane_view * v,
    int32_t sx, int32_t sy, int32_t sw, int32_t sh,
    int32_t px0, int32_t py0, int32_t px1, int32_t py1)
{
	return fbDrawYuv420RectMirror(dstBase, dstW, dstH, dstRowBytes, v, sx, sy, sw, sh,
	    px0, py0, px1, py1, NULL, NULL);
}

/*
 * Composite a single-plane 32-bit BGRA8888 (or 'l10r') rectangle over an existing BGRA8888
 * framebuffer using premultiplied srcOver.
 */
static bool
fbCompositeOverRectMirror(uint8_t * dstBase, uint32_t dstW, uint32_t dstH, uint32_t dstRowBytes,
    const uint8_t * srcBase, uint32_t srcW, uint32_t srcH, uint32_t srcRowBytes, uint32_t pixelFormat,
    int32_t sx, int32_t sy, int32_t sw, int32_t sh,
    int32_t px0, int32_t py0, int32_t px1, int32_t py1, struct fb_pixel_mirror * mirror, uint32_t * columns)
{
	if (dstBase == NULL || srcBase == NULL || dstW == 0 || dstH == 0 ||
	    dstRowBytes < dstW * 4u || srcW == 0 || srcH == 0 || srcRowBytes < srcW * 4u) {
		return false;
	}
	if (sw <= 0 || sh <= 0) {
		sx = sy = 0;
		sw = (int32_t) srcW;
		sh = (int32_t) srcH;
	}
	if (sx < 0 || sy < 0 || (uint32_t) sx >= srcW || (uint32_t) sy >= srcH) {
		return false;
	}
	if ((uint64_t) (uint32_t) sx + (uint64_t) (uint32_t) sw > srcW) {
		sw = (int32_t) (srcW - (uint32_t) sx);
	}
	if ((uint64_t) (uint32_t) sy + (uint64_t) (uint32_t) sh > srcH) {
		sh = (int32_t) (srcH - (uint32_t) sy);
	}
	if (sw <= 0 || sh <= 0 || px1 <= px0 || py1 <= py0) {
		return false;
	}

	int32_t cx0 = px0 < 0 ? 0 : (px0 > (int32_t) dstW ? (int32_t) dstW : px0);
	int32_t cy0 = py0 < 0 ? 0 : (py0 > (int32_t) dstH ? (int32_t) dstH : py0);
	int32_t cx1 = px1 < 0 ? 0 : (px1 > (int32_t) dstW ? (int32_t) dstW : px1);
	int32_t cy1 = py1 < 0 ? 0 : (py1 > (int32_t) dstH ? (int32_t) dstH : py1);
	if (cx1 <= cx0 || cy1 <= cy0) {
		return false;
	}

	bool isL10r = pixelFormat == FOURCC('l', '1', '0', 'r');
	int64_t dw = (int64_t) px1 - px0;
	int64_t dh = (int64_t) py1 - py0;
	fbLayerColumns(columns, cx0, cx1, px0, sx, sw, dw);

	for (int32_t y = cy0; y < cy1; y++) {
		uint32_t syRow = (uint32_t) (sy + ((int64_t) y - py0) * sh / dh);
		if (syRow >= srcH) {
			syRow = srcH - 1u;
		}
		const uint8_t *from = srcBase + (size_t) syRow * srcRowBytes;
		uint32_t * to = (uint32_t *) (dstBase + (size_t) y * dstRowBytes);
		uint32_t * mrow = NULL;
		int32_t mx0 = 0, mx1 = 0;

		if (mirror != NULL && mirror->pixels != NULL &&
		    y >= mirror->y0 && y < mirror->y0 + (int32_t) mirror->height) {
			mx0 = mirror->x0;
			mx1 = mirror->x0 + (int32_t) mirror->width;
			mrow = mirror->pixels + (uint32_t) (y - mirror->y0) * mirror->width;
		}
		for (int32_t x = cx0; x < cx1; x++) {
			uint32_t sxCol = columns ? columns[x] : fbLayerColumn(x, px0, sx, sw, dw);
			if (sxCol >= srcW) {
				sxCol = srcW - 1u;
			}
			uint32_t sp = fbLoadOverlayPixel(from, sxCol);
			if (isL10r) {
				uint32_t b = ((sp & 0x3ffu) * 255u + 511u) / 1023u;
				uint32_t g = (((sp >> 10) & 0x3ffu) * 255u + 511u) / 1023u;
				uint32_t r = (((sp >> 20) & 0x3ffu) * 255u + 511u) / 1023u;
				uint32_t a = ((sp >> 30) & 0x3u) * 85u;
				sp = b | (g << 8) | (r << 16) | (a << 24);
			}
			if (sp == 0u) {
				continue;
			}
			uint32_t sa = sp >> 24;
			uint32_t out_px = (sa == 255u) ? sp : fb_pixel_src_over(to[x], sp);
			to[x] = out_px;
			if (mrow != NULL && x >= mx0 && x < mx1) {
				mrow[x - mx0] = out_px;
			}
		}
	}
	return true;
}

static bool
fbCompositeOverRect(uint8_t * dstBase, uint32_t dstW, uint32_t dstH, uint32_t dstRowBytes,
    const uint8_t * srcBase, uint32_t srcW, uint32_t srcH, uint32_t srcRowBytes, uint32_t pixelFormat,
    int32_t sx, int32_t sy, int32_t sw, int32_t sh,
    int32_t px0, int32_t py0, int32_t px1, int32_t py1)
{
	return fbCompositeOverRectMirror(dstBase, dstW, dstH, dstRowBytes, srcBase, srcW, srcH, srcRowBytes,
	    pixelFormat, sx, sy, sw, sh, px0, py0, px1, py1, NULL, NULL);
}

#ifndef MINI_FB_YUV_HOST_TEST

static inline uint32_t
fbSurfaceYCbCrMatrix(const MiniIOSurface * s)
{
	if (s == NULL || s->kbase == NULL) {
		return 0;
	}
	if (s->sharedABI == MINISURF_ABI26) {
		return ((const uint8_t *) s->shared())[0x6e];
	}
	uint32_t v = 0;
	memcpy(&v, (const uint8_t *) s->shared() + 0x24, sizeof(v));
	return v;
}

static bool
fbValidateYuv420Surface(const MiniIOSurface * s, struct fb_yuv420_plane_view * out)
{
	if (s == NULL || s->kpixels == NULL || !fbIsBiplanarYuv420(s->info.pixelFormat, s->info.planeCount)) {
		return false;
	}
	const struct minisurf_plane * p0 = &s->planes[0];
	const struct minisurf_plane * p1 = &s->planes[1];
	uint32_t yW = p0->width ? p0->width : s->info.width;
	uint32_t yH = p0->height ? p0->height : s->info.height;
	uint32_t yBPR = p0->bytesPerRow ? p0->bytesPerRow : s->info.bytesPerRow;
	bool p010 = !fbIsBiplanarYuv8(s->info.pixelFormat, s->info.planeCount);
	uint32_t yBPE = p010 ? 2u : 1u;
	uint32_t uvW = p1->width;
	uint32_t uvH = p1->height;
	uint32_t uvBPR = p1->bytesPerRow;
	uint32_t uvBPE = yBPE * 2u;

	if (yW == 0 || yH == 0 || uvW == 0 || uvH == 0 ||
	    (p0->bytesPerElement && p0->bytesPerElement != yBPE) ||
	    (p1->bytesPerElement && p1->bytesPerElement != uvBPE) ||
	    yW > yBPR / yBPE || uvW > uvBPR / uvBPE) {
		return false;
	}
	uint64_t yEnd = (uint64_t) p0->offset + (uint64_t) (yH - 1u) * yBPR + (uint64_t) yW * yBPE;
	uint64_t uvEnd = (uint64_t) p1->offset + (uint64_t) (uvH - 1u) * uvBPR + (uint64_t) uvW * uvBPE;
	if (yEnd > s->info.allocSize || uvEnd > s->info.allocSize) {
		return false;
	}
	out->yBase = s->kpixels + p0->offset;
	out->uvBase = s->kpixels + p1->offset;
	out->yW = yW;
	out->yH = yH;
	out->yBPR = yBPR;
	out->uvW = uvW;
	out->uvH = uvH;
	out->uvBPR = uvBPR;
	out->p010 = p010;
	out->fullRange = s->info.pixelFormat == FOURCC('4', '2', '0', 'f') ||
	    s->info.pixelFormat == FOURCC('x', 'f', '2', '0');
	out->matrix = fbSurfaceYCbCrMatrix(s);
	return true;
}

bool
IOMobileFramebuffer::drawYuvLayer(MiniIOSurface * s, const int32_t * src, const int32_t * dst,
    bool clearBg, MiniIOSurface * ui)
{
	struct fb_yuv420_plane_view view;
	if (!fbValidateYuv420Surface(s, &view)) {
		return false;
	}
	int32_t sx = src[0], sy = src[1], sw = src[2], sh = src[3];
	int32_t dx = dst[0], dy = dst[1], dw = dst[2], dh = dst[3];
	if (sw <= 0 || sh <= 0) {
		sx = sy = 0;
		sw = (int32_t) view.yW;
		sh = (int32_t) view.yH;
	}
	if (dw <= 0 || dh <= 0) {
		dx = dy = 0;
		dw = (int32_t) fWidth;
		dh = (int32_t) fHeight;
	}
	if (sx < 0 || sy < 0 || (uint32_t) sx >= view.yW || (uint32_t) sy >= view.yH) {
		return false;
	}
	int32_t px0 = (int32_t) ((int64_t) dx * fPanelWidth / fWidth);
	int32_t py0 = (int32_t) ((int64_t) dy * fPanelHeight / fHeight);
	int32_t px1 = (int32_t) (((int64_t) dx + dw) * fPanelWidth / fWidth);
	int32_t py1 = (int32_t) (((int64_t) dy + dh) * fPanelHeight / fHeight);
	int32_t cx0 = px0 < 0 ? 0 : (px0 > (int32_t) fPanelWidth ? (int32_t) fPanelWidth : px0);
	int32_t cy0 = py0 < 0 ? 0 : (py0 > (int32_t) fPanelHeight ? (int32_t) fPanelHeight : py0);
	int32_t cx1 = px1 < 0 ? 0 : (px1 > (int32_t) fPanelWidth ? (int32_t) fPanelWidth : px1);
	int32_t cy1 = py1 < 0 ? 0 : (py1 > (int32_t) fPanelHeight ? (int32_t) fPanelHeight : py1);
	if (px1 <= px0 || py1 <= py0 || cx1 <= cx0 || cy1 <= cy0) {
		return false;
	}

	flip_dpu_scale_fallback();
	fRowHashRows = 0;
	fColumnValid = false;
	bool margins = clearBg && (cx0 > 0 || cy0 > 0 || cx1 < (int32_t) fPanelWidth || cy1 < (int32_t) fPanelHeight);
	struct fb_bgra_overlay front = {};
	if (ui) {
		front = {ui->pixels(), ui->info.width, ui->info.height, ui->info.bytesPerRow};
	} else if (margins) {
		for (uint32_t y = 0; y < fPanelHeight; y++) {
			bzero(fBase + (size_t) y * fRowBytes, (size_t) fPanelWidth * 4u);
		}
		fb_pixel_mirror_clear(overlayMirror(), 0, 0, (int32_t) fPanelWidth, (int32_t) fPanelHeight);
	}
	if (fbDrawYuv420RectMirror(fBase, fPanelWidth, fPanelHeight, fRowBytes, &view, sx, sy, sw, sh, px0, py0, px1, py1,
	    overlayMirror(), ui ? &front : NULL)) {
		if (margins) {
			overlayMarkMirrorValid(0, 0, (int32_t) fPanelWidth, (int32_t) fPanelHeight);
		} else {
			overlayMarkMirrorValid(cx0, cy0, cx1, cy1);
		}
		fIslandFresh = fIslandFresh || margins || (clearBg && islandCovers(cx0, cy0, cx1, cy1));
		flip_whole();
		/* Preserve the two layer updates in the sequence reported to the recorder. */
		fRowSeq += ui ? 2u : 1u;
		fAllChangedSeq = fRowSeq;
		fBufferSeq[flip.ready ? (flip.shown ^ 1) : 0] = fRowSeq;
		fLastBy0 = 0; fLastBy1 = (int32_t) fPanelHeight; fLastBufSeqAfter = fRowSeq; fLastAllDirty = true;
		return true;
	}
	return false;
}

static bool
fbValidOverlay(const MiniIOSurface *s)
{
	if (s == NULL || s->kpixels == NULL || s->info.bytesPerElement != 4 || s->info.planeCount != 0 ||
	    !s->info.width || !s->info.height || s->info.width > s->info.bytesPerRow / 4u) {
		return false;
	}
	return (uint64_t) s->info.offset + (uint64_t) (s->info.height - 1u) * s->info.bytesPerRow +
	       (uint64_t) s->info.width * 4u <= s->info.allocSize;
}

static bool
fbFullRect(const uint8_t *data, uint32_t width, uint32_t height)
{
	int32_t rect[4];
	memcpy(rect, data, sizeof(rect));
	return rect[2] <= 0 || rect[3] <= 0 || (rect[0] == 0 && rect[1] == 0 &&
	       (uint32_t) rect[2] == width && (uint32_t) rect[3] == height);
}

void
IOMobileFramebuffer::compositeLayerOver(MiniIOSurface * s, const int32_t * src, const int32_t * dst)
{
	if (!fbValidOverlay(s)) {
		return;
	}
	int32_t sx = src[0], sy = src[1], sw = src[2], sh = src[3];
	int32_t dx = dst[0], dy = dst[1], dw = dst[2], dh = dst[3];
	if (sw <= 0 || sh <= 0) { sx = sy = 0; sw = (int32_t) s->info.width; sh = (int32_t) s->info.height; }
	if (dw <= 0 || dh <= 0) { dx = dy = 0; dw = (int32_t) fWidth; dh = (int32_t) fHeight; }
	int32_t px0 = (int32_t) ((int64_t) dx * fPanelWidth / fWidth);
	int32_t py0 = (int32_t) ((int64_t) dy * fPanelHeight / fHeight);
	int32_t px1 = (int32_t) ((int64_t) (dx + dw) * fPanelWidth / fWidth);
	int32_t py1 = (int32_t) ((int64_t) (dy + dh) * fPanelHeight / fHeight);

	flip_dpu_scale_fallback();
	fRowHashRows = 0;
	fColumnValid = false;
	if (fbCompositeOverRectMirror(fBase, fPanelWidth, fPanelHeight, fRowBytes,
	    s->pixels(), s->info.width, s->info.height, s->info.bytesPerRow, s->info.pixelFormat,
	    sx, sy, sw, sh, px0, py0, px1, py1, overlayMirror(), fColumn)) {
		flip_whole();
		fAllChangedSeq = ++fRowSeq;
		fBufferSeq[flip.ready ? (flip.shown ^ 1) : 0] = fRowSeq;
		fLastBy0 = 0; fLastBy1 = (int32_t) fPanelHeight; fLastBufSeqAfter = fRowSeq; fLastAllDirty = true;
	}
}

/* Draw a single 32-bit layer through drawLayer(), or blend the live planes back-to-front. */
void
IOMobileFramebuffer::showLayers(const uint8_t * swap, MiniIOSurface ** surfaces, uint32_t set,
    bool report, uint32_t * layersOut, MiniIOSurface ** recordedOut, bool * clearedBlackOut, RowTiming * timing)
{
	uint32_t layers = 0, resolved = 0;
	bool hasUnderlay = false;
	bool composedUi = false;
	static bool loggedPlanar = false;

	fIslandFresh = false;
	overlayPrepareMirror();

	for (unsigned layer = 0; layer < SWAP_LAYERS; layer++) {
		uint32_t sid = swapWord(swap, SWAP_SURFACE(layer));
		if (sid != 0) {
			layers |= 1u << layer;
			if (surfaces[layer]) resolved |= 1u << layer;
		}
		for (unsigned i = 0; layer == 0 && sid != 0 && i < 8; i++) {
			if (fStatSurfaces[i] == 0 || fStatSurfaces[i] == sid) { fStatSurfaces[i] = sid; break; }
		}
	}
	*layersOut = layers;

	auto clearPanel = [&] {
		flip_dpu_scale_fallback();
		for (uint32_t y = 0; y < fPanelHeight; y++) {
			bzero(fBase + (size_t) y * fRowBytes, (size_t) fPanelWidth * 4u);
		}
		fb_pixel_mirror_clear(overlayMirror(), 0, 0, (int32_t) fPanelWidth, (int32_t) fPanelHeight);
		overlayMarkMirrorValid(0, 0, (int32_t) fPanelWidth, (int32_t) fPanelHeight);
		flip_whole();
	};
	if (layers == 0) {
		/* Removing the last plane empties the display, whichever slot it used.
		 * A fence-only swap leaves the display untouched. */
		if ((set & ((1u << SWAP_LAYERS) - 1u)) && fGraphics) {
			clearPanel();
			fAllChangedSeq = ++fRowSeq;
			fBufferSeq[flip.ready ? (flip.shown ^ 1) : 0] = fRowSeq;
			*clearedBlackOut = true;
			fLastBy0 = 0; fLastBy1 = (int32_t) fPanelHeight; fLastBufSeqAfter = fRowSeq; fLastAllDirty = true;
		}
		return;
	}

	/* In a 23G90 detached pair the alpha-bearing UI is in slot 1. The
	 * detached surface can be in slot 0 or 2. Use the snapshot, since a
	 * scrolling UI can update slot 1 alone. A planar slot 1 is video.
	 * Keep missing SIDs in layersOut for diagnostics, but do not let one
	 * in a higher slot reverse the order of the remaining pair. */
	bool uiOverZero = resolved == 0x3 &&
	    surfaces[1]->info.planeCount == 0 && surfaces[1]->info.bytesPerElement == 4;
	for (int pass = SWAP_LAYERS - 1; pass >= 0; pass--) {
		int layer = uiOverZero && pass < 2 ? 1 - pass : pass;
		uint32_t sid = swapWord(swap, SWAP_SURFACE((unsigned) layer));
		if (sid == 0) {
			continue;
		}
		int32_t src[4], dst[4];
		memcpy(src, swap + SWAP_SOURCE((unsigned) layer), sizeof(src));
		memcpy(dst, swap + SWAP_DEST((unsigned) layer), sizeof(dst));
		MiniIOSurface * s = surfaces[layer];
		if (report) {
			IOLog("MiniIOMobileFramebuffer: swap %u layer %d: surface %u%s (%ux%u '%c%c%c%c') "
			    "from %d,%d %dx%d to %d,%d %dx%d, layers set 0x%x\n", swapWord(swap, SWAP_ID), layer, sid,
			    s ? "" : " MISSING", s ? s->info.width : 0, s ? s->info.height : 0,
			    s ? (int) (s->info.pixelFormat >> 24 & 0xff) : '?', s ? (int) (s->info.pixelFormat >> 16 & 0xff) : '?',
			    s ? (int) (s->info.pixelFormat >> 8 & 0xff) : '?', s ? (int) (s->info.pixelFormat & 0xff) : '?',
			    src[0], src[1], src[2], src[3], dst[0], dst[1], dst[2], dst[3], set);
		}
		if (s == NULL || (layer == 1 && composedUi)) {
			continue;
		}
		if (fbIsBiplanarYuv420(s->info.pixelFormat, s->info.planeCount)) {
			if (!fGraphics) {
				fGraphics = true;
				PE_initialize_console(NULL, kPEGraphicsMode);
			}
			if (!loggedPlanar || layers != fLayersShown) {
				loggedPlanar = true;
				IOLog("MiniIOMobileFramebuffer: planar layer %d surface %u '%c%c%c%c' %ux%u "
				    "src=%d,%d+%dx%d dst=%d,%d+%dx%d yBPR=%u uvBPR=%u ycbcr=%u layers=0x%x\n",
				    layer, sid, (int) (s->info.pixelFormat >> 24 & 0xff),
				    (int) (s->info.pixelFormat >> 16 & 0xff), (int) (s->info.pixelFormat >> 8 & 0xff),
				    (int) (s->info.pixelFormat & 0xff), s->info.width, s->info.height,
				    src[0], src[1], src[2], src[3], dst[0], dst[1], dst[2], dst[3],
				    s->planes[0].bytesPerRow, s->planes[1].bytesPerRow, fbSurfaceYCbCrMatrix(s), layers);
			}
			MiniIOSurface *ui = NULL;
			if (((layers == 0x6 && layer == 2) || (layers == 0x3 && layer == 0)) &&
			    fbValidOverlay(surfaces[1]) &&
			    surfaces[1]->info.pixelFormat == FOURCC('B', 'G', 'R', 'A') &&
			    fbFullRect(swap + SWAP_SOURCE(1), surfaces[1]->info.width, surfaces[1]->info.height) &&
			    fbFullRect(swap + SWAP_DEST(1), fWidth, fHeight)) {
				ui = surfaces[1];
			}
			if (drawYuvLayer(s, src, dst, !hasUnderlay, ui)) {
				hasUnderlay = true;
				composedUi = ui != NULL;
			}
		} else if (s->info.bytesPerElement == 4 && s->info.planeCount == 0) {
			if (!fGraphics) {
				fGraphics = true;
				PE_initialize_console(NULL, kPEGraphicsMode);
			}
			if (hasUnderlay) {
				compositeLayerOver(s, src, dst);
			} else {
				bool clearedUnderlay = false;
				/* Transparent UI exposes the first drawn surface's margins in any slot.
				 * drawLayer clears them for single-layer frames and defaults empty dst to fullscreen. */
				if (!fSingleLayer && dst[2] > 0 && dst[3] > 0 &&
				    (dst[0] > 0 || dst[1] > 0 || (int64_t) dst[0] + dst[2] < fWidth ||
				    (int64_t) dst[1] + dst[3] < fHeight)) {
					clearPanel();
					fIslandFresh = true;
					clearedUnderlay = true;
				}
				if (drawLayer(s, src, dst, fSingleLayer ? timing : NULL) || clearedUnderlay) {
					hasUnderlay = true;
				}
			}
			if (layer == 0) {
				*recordedOut = s;
			}
		}
	}
	if (fIslandFresh) {
		islandPanel();
	}
}

#endif /* !MINI_FB_YUV_HOST_TEST */
#endif /* _MINI_FRAMEBUFFER_YUV_H */
