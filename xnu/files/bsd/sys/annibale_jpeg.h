/*
 * 23G90 AppleJPEGDriver IOKit external-method ABI and /dev/annibale-jpeg
 * kernel-to-userland bridge contract for Live Photo (M10 / #121).
 *
 * Verified against iOS 26.6.2 (23G90) CMPhoto.framework (0x1a73679d4,
 * 0x1a73d5834, 0x1a73d5934, 0x1a73e7640..0x1a73e77b0, 0x1a73c3280) and
 * JPEGH1.{videoencoder,videodecoder}.
 */
#ifndef _BSD_SYS_ANNIBALE_JPEG_H_
#define _BSD_SYS_ANNIBALE_JPEG_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/ioccom.h>

#ifdef __cplusplus
extern "C" {
#endif

/* AppleJPEGDriver IOKit UserClient external-method selectors (23G90 CMPhoto). */
#define APPLEJPEG_SEL_DECODE            1u  /* 0x58 -> 0x58 bytes */
#define APPLEJPEG_SEL_ENCODE            3u  /* 0x58 -> 0x58 bytes */
#define APPLEJPEG_SEL_ENCODE_EXT        4u  /* 0x1000 -> 0x1000 bytes (8-bit qtables / multi-tile) */
#define APPLEJPEG_SEL_ENCODE_V2         6u  /* 0xda0 -> 0xda0 bytes (16-bit qtables, 23G90 default) */
#define APPLEJPEG_SEL_DECODE_V2         7u  /* 0xda0 -> 0xda0 bytes (extended decode + crop) */

#define APPLEJPEG_PARAMS_SIZE           0x58u
#define APPLEJPEG_ENCODE_EXT_SIZE       0x1000u
#define APPLEJPEG_V2_SIZE               0xda0u
#define APPLEJPEG_DECODE_EXT_SIZE       APPLEJPEG_V2_SIZE

/* Encode flags (offset +0x20, CMPhoto 0x1a73e7614..0x1a73e7638 & 0x1a73d5b04). */
#define APPLEJPEG_FLAG_CHROMA_OPT       0x00000001u
#define APPLEJPEG_FLAG_CUSTOM_QTABLES   0x00000008u
#define APPLEJPEG_FLAG_ALT_MODE         0x00000010u

/* Subsampling values (offset +0x2c, CMPhoto 0x1a73e6d50 & 0x1a73e710c). */
#define APPLEJPEG_SUBSAMPLING_420       0u
#define APPLEJPEG_SUBSAMPLING_422       1u
#define APPLEJPEG_SUBSAMPLING_444       2u
#define APPLEJPEG_SUBSAMPLING_400       4u

/* IOKit return codes matched by CMPhoto (0x1a73e7734, 0x1a73d5928). */
#define APPLEJPEG_IORET_SUCCESS         0x00000000u
#define APPLEJPEG_IORET_BAD_ARG         0xe00002c2u  /* kIOReturnBadArgument */
#define APPLEJPEG_IORET_UNSUPPORTED     0xe00002c7u  /* kIOReturnUnsupported */
#define APPLEJPEG_IORET_NOT_READY       0xe00002d8u  /* kIOReturnNotReady */
#define APPLEJPEG_IORET_NOSPACE         0xe00002e8u  /* kIOReturnNoSpace: triggers CMPhoto quality retry */

#define APPLEJPEG_MAX_DIM               16384u

/*
 * Standard 0x58-byte parameter block shared by selectors 1 (decode) and 3 (encode).
 * On encode output, CMPhoto reads only encoded_size (+0x10).
 */
struct applejpeg_params {
	uint32_t src_surface_id;        /* +0x00 IOSurfaceGetID(src) */
	uint32_t src_alloc_size;        /* +0x04 IOSurfaceGetAllocSize(src) */
	uint32_t dst_surface_id;        /* +0x08 IOSurfaceGetID(dst) */
	uint32_t dst_alloc_size;        /* +0x0c IOSurfaceGetAllocSize(dst) */
	uint32_t encoded_size;          /* +0x10 encode output: JPEG bitstream byte length */
	uint32_t width;                 /* +0x14 active image width in pixels */
	uint32_t height;                /* +0x18 active image height in pixels */
	uint32_t quality;               /* +0x1c Apple preset 0..6, or (sub_q << 16) | 9 */
	uint32_t flags;                 /* +0x20 APPLEJPEG_FLAG_* */
	uint32_t crop_x;                /* +0x24 optional source crop origin X */
	uint32_t crop_y;                /* +0x28 optional source crop origin Y */
	uint32_t subsampling;           /* +0x2c APPLEJPEG_SUBSAMPLING_* */
	uint32_t reserved_30[9];        /* +0x30..+0x53 decode/driver metadata & callback tag */
	uint32_t version;               /* +0x54 CMPhoto sets 1 on encode */
};

/*
 * Extended 0x1000-byte encode block for selector 4 (CMPhoto 0x1a73d5aa0..0x1a73d5b30).
 * Quantization tables are 8x8 natural (row-major) order, verified against 0x1a74cf394.
 */
struct applejpeg_encode_ext {
	struct applejpeg_params base;   /* +0x000..+0x057 */
	uint32_t multi_tile;            /* +0x058 1 if multi-tile requested */
	uint8_t  luma_qtable[64];       /* +0x05c..+0x09b natural-order luma quantization matrix */
	uint8_t  chroma_qtable[64];     /* +0x09c..+0x0db natural-order chroma quantization matrix */
	uint8_t  reserved_dc[0x1000u - 0xdcu];
};

/*
 * Extended 0xda0-byte encode block for selector 6 (23G90 CMPhoto 0x1a73e30f0, 0x1a7456d00).
 * Quantization tables are 64 LE uint16_t entries in 8x8 natural (row-major) order.
 */
struct applejpeg_encode_v2 {
	struct applejpeg_params base;   /* +0x000..+0x057 */
	uint32_t multi_tile;            /* +0x058 1 if multi-tile requested */
	uint16_t luma_qtable16[64];     /* +0x05c..+0x0db natural-order 16-bit luma qtable */
	uint16_t chroma_qtable16[64];   /* +0x0dc..+0x15b natural-order 16-bit chroma qtable */
	uint8_t  flags2;                /* +0x15c optional chroma mode flag (0x1a73e31e0) */
	uint8_t  reserved_15d[APPLEJPEG_V2_SIZE - 0x15du];
};

/*
 * Extended 0xda0-byte decode block for selector 7 (23G90 CMPhoto 0x1a7371760..0x1a7371864).
 */
struct applejpeg_decode_v2 {
	struct applejpeg_params base;   /* +0x000..+0x057 */
	uint32_t full_h;                /* +0x058 full output height when cropped */
	uint32_t crop_enabled;          /* +0x05c 1 if crop rect is active */
	uint32_t crop_x;                /* +0x060 crop origin X */
	uint32_t crop_y;                /* +0x064 crop origin Y */
	uint32_t crop_w;                /* +0x068 crop width */
	uint32_t crop_h;                /* +0x06c crop height */
	uint8_t  reserved_70[APPLEJPEG_V2_SIZE - 0x70u];
};

#ifdef __cplusplus
#define APPLEJPEG_STATIC_ASSERT(cond, msg) static_assert(cond, msg)
#else
#define APPLEJPEG_STATIC_ASSERT(cond, msg) _Static_assert(cond, msg)
#endif

APPLEJPEG_STATIC_ASSERT(sizeof(struct applejpeg_params) == APPLEJPEG_PARAMS_SIZE, "applejpeg_params size");
APPLEJPEG_STATIC_ASSERT(sizeof(struct applejpeg_encode_ext) == APPLEJPEG_ENCODE_EXT_SIZE, "applejpeg_encode_ext size");
APPLEJPEG_STATIC_ASSERT(sizeof(struct applejpeg_encode_v2) == APPLEJPEG_V2_SIZE, "applejpeg_encode_v2 size");
APPLEJPEG_STATIC_ASSERT(sizeof(struct applejpeg_decode_v2) == APPLEJPEG_V2_SIZE, "applejpeg_decode_v2 size");
APPLEJPEG_STATIC_ASSERT(__builtin_offsetof(struct applejpeg_params, encoded_size) == 0x10u, "encoded_size offset");
APPLEJPEG_STATIC_ASSERT(__builtin_offsetof(struct applejpeg_params, width) == 0x14u, "width offset");
APPLEJPEG_STATIC_ASSERT(__builtin_offsetof(struct applejpeg_params, quality) == 0x1cu, "quality offset");
APPLEJPEG_STATIC_ASSERT(__builtin_offsetof(struct applejpeg_params, crop_x) == 0x24u, "crop_x offset");
APPLEJPEG_STATIC_ASSERT(__builtin_offsetof(struct applejpeg_params, subsampling) == 0x2cu, "subsampling offset");
APPLEJPEG_STATIC_ASSERT(__builtin_offsetof(struct applejpeg_params, version) == 0x54u, "version offset");
APPLEJPEG_STATIC_ASSERT(__builtin_offsetof(struct applejpeg_encode_ext, multi_tile) == 0x58u, "multi_tile offset");
APPLEJPEG_STATIC_ASSERT(__builtin_offsetof(struct applejpeg_encode_ext, luma_qtable) == 0x5cu, "luma_qtable offset");
APPLEJPEG_STATIC_ASSERT(__builtin_offsetof(struct applejpeg_encode_ext, chroma_qtable) == 0x9cu, "chroma_qtable offset");
APPLEJPEG_STATIC_ASSERT(__builtin_offsetof(struct applejpeg_encode_v2, luma_qtable16) == 0x5cu, "v2 luma_qtable16 offset");
APPLEJPEG_STATIC_ASSERT(__builtin_offsetof(struct applejpeg_encode_v2, chroma_qtable16) == 0xdcu, "v2 chroma_qtable16 offset");
APPLEJPEG_STATIC_ASSERT(__builtin_offsetof(struct applejpeg_encode_v2, flags2) == 0x15cu, "v2 flags2 offset");
APPLEJPEG_STATIC_ASSERT(__builtin_offsetof(struct applejpeg_decode_v2, crop_enabled) == 0x5cu, "dec_v2 crop_enabled offset");
APPLEJPEG_STATIC_ASSERT(__builtin_offsetof(struct applejpeg_decode_v2, crop_x) == 0x60u, "dec_v2 crop_x offset");
APPLEJPEG_STATIC_ASSERT(__builtin_offsetof(struct applejpeg_decode_v2, crop_h) == 0x6cu, "dec_v2 crop_h offset");

/* /dev/annibale-jpeg root-only userland worker bridge ioctls. */
#define ANNIBALE_JPEG_DEVICE            "/dev/annibale-jpeg"
#define ANNIBALE_JPEG_DEFAULT_TIMEOUT_MS 5000u

struct annibale_jpeg_job {
	uint64_t job_id;
	uint32_t selector;              /* APPLEJPEG_SEL_DECODE / ENCODE / ENCODE_EXT */
	uint32_t io_return;             /* worker fills APPLEJPEG_IORET_* on completion */
	uint32_t struct_size;           /* 0x58 or 0x1000 */
	uint32_t reserved;
	struct applejpeg_encode_ext payload;
};

struct annibale_jpeg_stats {
	uint64_t encode_ok;
	uint64_t encode_nospace;
	uint64_t encode_err;
	uint64_t decode_ok;
	uint64_t decode_err;
	uint64_t timeouts;
	uint32_t worker_connected;
	uint32_t reserved;
};

#define ANNIBALE_JPEG_IOC_WAIT_JOB      _IOWR('J', 1, struct annibale_jpeg_job)
#define ANNIBALE_JPEG_IOC_COMPLETE_JOB  _IOW('J', 2, struct annibale_jpeg_job)
#define ANNIBALE_JPEG_IOC_GET_STATS     _IOR('J', 3, struct annibale_jpeg_stats)

/* Unpack CMPhoto quality word (0x1a73e7414: low 16 bits == 9 -> upper 16 bits hold preset). */
static inline uint32_t
applejpeg_unpack_quality(uint32_t raw_quality)
{
	uint32_t q = ((raw_quality & 0xffffu) == 9u) ? (raw_quality >> 16) : raw_quality;
	return q > 6u ? 6u : q;
}

/* Fail-closed validation of AppleJPEGDriver encode selector 3 / 4 / 6 requests. */
static inline uint32_t
applejpeg_validate_encode_req(uint32_t selector, const struct applejpeg_encode_ext *ext, size_t in_size)
{
	if (ext == NULL) return APPLEJPEG_IORET_BAD_ARG;
	if (selector == APPLEJPEG_SEL_ENCODE) {
		if (in_size != APPLEJPEG_PARAMS_SIZE) return APPLEJPEG_IORET_BAD_ARG;
	} else if (selector == APPLEJPEG_SEL_ENCODE_EXT) {
		if (in_size != APPLEJPEG_ENCODE_EXT_SIZE) return APPLEJPEG_IORET_BAD_ARG;
	} else if (selector == APPLEJPEG_SEL_ENCODE_V2) {
		if (in_size != APPLEJPEG_V2_SIZE) return APPLEJPEG_IORET_BAD_ARG;
	} else {
		return APPLEJPEG_IORET_UNSUPPORTED;
	}
	const struct applejpeg_params *p = &ext->base;
	if (p->src_surface_id == 0u || p->dst_surface_id == 0u ||
	    p->src_alloc_size == 0u || p->dst_alloc_size == 0u) {
		return APPLEJPEG_IORET_BAD_ARG;
	}
	if (p->width == 0u || p->height == 0u ||
	    p->width > APPLEJPEG_MAX_DIM || p->height > APPLEJPEG_MAX_DIM) {
		return APPLEJPEG_IORET_BAD_ARG;
	}
	if (p->crop_x > APPLEJPEG_MAX_DIM || p->crop_y > APPLEJPEG_MAX_DIM) {
		return APPLEJPEG_IORET_BAD_ARG;
	}
	if (p->subsampling != APPLEJPEG_SUBSAMPLING_420 &&
	    p->subsampling != APPLEJPEG_SUBSAMPLING_422 &&
	    p->subsampling != APPLEJPEG_SUBSAMPLING_444 &&
	    p->subsampling != APPLEJPEG_SUBSAMPLING_400) {
		return APPLEJPEG_IORET_UNSUPPORTED;
	}
	if (p->version != 0u && p->version != 1u) {
		return APPLEJPEG_IORET_UNSUPPORTED;
	}
	if (selector == APPLEJPEG_SEL_ENCODE_EXT && (p->flags & APPLEJPEG_FLAG_CUSTOM_QTABLES) != 0u) {
		for (size_t i = 0; i < 64u; i++) {
			if (ext->luma_qtable[i] == 0u || ext->chroma_qtable[i] == 0u) {
				return APPLEJPEG_IORET_BAD_ARG;
			}
		}
	}
	if (selector == APPLEJPEG_SEL_ENCODE_V2 && (p->flags & APPLEJPEG_FLAG_CUSTOM_QTABLES) != 0u) {
		const struct applejpeg_encode_v2 *v2 = (const struct applejpeg_encode_v2 *)(const void *)ext;
		for (size_t i = 0; i < 64u; i++) {
			uint16_t ql = v2->luma_qtable16[i];
			uint16_t qc = v2->chroma_qtable16[i];
			if (ql == 0u || qc == 0u) {
				return APPLEJPEG_IORET_BAD_ARG;
			}
			if (ql > 255u || qc > 255u) {
				return APPLEJPEG_IORET_UNSUPPORTED;
			}
		}
	}
	return APPLEJPEG_IORET_SUCCESS;
}

/* Fail-closed validation of AppleJPEGDriver decode selector 1 / 7 requests. */
static inline uint32_t
applejpeg_validate_decode_req(uint32_t selector, const struct applejpeg_params *p, size_t in_size)
{
	if (p == NULL) return APPLEJPEG_IORET_BAD_ARG;
	if (selector == APPLEJPEG_SEL_DECODE) {
		if (in_size != APPLEJPEG_PARAMS_SIZE) return APPLEJPEG_IORET_BAD_ARG;
	} else if (selector == APPLEJPEG_SEL_DECODE_V2) {
		if (in_size != APPLEJPEG_V2_SIZE) return APPLEJPEG_IORET_BAD_ARG;
	} else {
		return APPLEJPEG_IORET_UNSUPPORTED;
	}
	if (p->src_surface_id == 0u || p->dst_surface_id == 0u ||
	    p->src_alloc_size == 0u || p->dst_alloc_size == 0u) {
		return APPLEJPEG_IORET_BAD_ARG;
	}
	/* Async stripe callbacks (+0x30) are declined so callers fall back cleanly. */
	if (p->reserved_30[0] != 0u || p->reserved_30[1] != 0u) {
		return APPLEJPEG_IORET_UNSUPPORTED;
	}
	if (selector == APPLEJPEG_SEL_DECODE_V2) {
		const struct applejpeg_decode_v2 *dv2 = (const struct applejpeg_decode_v2 *)(const void *)p;
		if (dv2->crop_enabled != 0u) {
			if (dv2->crop_w == 0u || dv2->crop_h == 0u ||
			    dv2->crop_x > APPLEJPEG_MAX_DIM || dv2->crop_y > APPLEJPEG_MAX_DIM ||
			    dv2->crop_w > APPLEJPEG_MAX_DIM || dv2->crop_h > APPLEJPEG_MAX_DIM) {
				return APPLEJPEG_IORET_BAD_ARG;
			}
		}
	}
	return APPLEJPEG_IORET_SUCCESS;
}

#ifdef KERNEL
void annibale_jpeg_init(void);
bool annibale_jpeg_is_enabled(void);
uint32_t annibale_jpeg_submit_job(uint32_t selector, struct applejpeg_encode_ext *io_payload,
    uint32_t struct_size, uint32_t timeout_ms);
#endif

#ifdef __cplusplus
}
#endif

#endif /* _BSD_SYS_ANNIBALE_JPEG_H_ */
