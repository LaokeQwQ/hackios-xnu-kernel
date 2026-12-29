/* SPDX-License-Identifier: MIT */
/*
 * annibale_fairplay_abi.h -- Shared UAPI ABI constants, data structures,
 * handle encoding, and secure-zero/endian helpers for the in-kernel
 * FairPlay 4 KB per-page decryption engine (/dev/hakios_fp).
 *
 * Adapted from GIT-LINCC/nx789j-hakios-ios26 HakiosFairPlayCore.h for
 * Redmi K90 (annibale, SM8750, XNU-12377), keeping binary-identical UAPI
 * ioctl ABI with userspace FairPlay registrars and injectors.
 */
#ifndef _BSD_DEV_ANNIBALE_FAIRPLAY_ABI_H_
#define _BSD_DEV_ANNIBALE_FAIRPLAY_ABI_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#if !defined(KERNEL) && !defined(HAKIOS_FP_NO_STDLIB)
#include <stdlib.h>
#endif

#if defined(HAKIOS_FP_USERSPACE)
#include <sys/ioctl.h>
#elif defined(KERNEL) && !defined(HAKIOS_FP_NO_IOCCOM)
#include <sys/ioccom.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

#if defined(__clang__) || defined(__GNUC__)
#define HAKIOS_FP_UNUSED __attribute__((unused))
#else
#define HAKIOS_FP_UNUSED
#endif

/* ============================================================================
 * Constants, Shared UAPI ABI Limits & Status Codes
 * ============================================================================ */

#define HAKIOS_FP_ABI_MAGIC               0x484B4650u /* "HKFP" */
#define HAKIOS_FP_ABI_VERSION             1u

#define HAKIOS_FP_PAGE_SIZE               4096u
#define HAKIOS_FP_PAGE_SHIFT              12u
#define HAKIOS_FP_PAGE_MASK               4095u

#define HAKIOS_FP_KEY_BYTES               16u
#define HAKIOS_FP_IV_BYTES                16u
#define HAKIOS_FP_AES128_RK_BYTES         176u
#define HAKIOS_FP_RECORD_BYTES            32u         /* [0..15]=wrapped16, [16..31]=page_iv16 */

#define HAKIOS_FP_CPU_TYPE_ARM64          0x0100000Cu
#define HAKIOS_FP_SUBTYPE_MASK            0x00FFFFFFu

#define HAKIOS_FP_MAX_ENTRIES             512u        /* Main binary + Frameworks + PlugIns */
#define HAKIOS_FP_MAX_PAGES_PER_ENT       262144u     /* 1 GiB encrypted code = 8 MiB records */
#define HAKIOS_FP_MAX_PAGES_PER_ENTRY     HAKIOS_FP_MAX_PAGES_PER_ENT
#define HAKIOS_FP_MAX_TOTAL_REC_MEM       (64u * 1024u * 1024u) /* 64 MiB global ceiling */
#define HAKIOS_FP_MAX_TOTAL_RECORD_BYTES  HAKIOS_FP_MAX_TOTAL_REC_MEM
#define HAKIOS_FP_MAX_SUPF_ARCHS          32u
#define HAKIOS_FP_MAX_SUPF_BYTES          (64u * 1024u * 1024u)

#define HAKIOS_FP_REFCNT_MAX              0x7FFFFFFFu
#define HAKIOS_FP_GEN_MAX                 0x0000FFFFFFFFFFFFULL

/* Registration & entry flags (unknown bits are rejected fail-closed) */
#define HAKIOS_FP_FLAG_NONE               0u
#define HAKIOS_FP_FLAG_REPLACE            (1u << 0)   /* Allow replacing differing entry on same key */
#define HAKIOS_FP_FLAG_ZERO_IV            (1u << 1)   /* Force all-zero 16B CBC IV instead of rec.page_iv */
#define HAKIOS_FP_VALID_FLAGS             (HAKIOS_FP_FLAG_REPLACE | HAKIOS_FP_FLAG_ZERO_IV)
#define HAKIOS_FP_ENTRY_FLAGS_MASK        (HAKIOS_FP_FLAG_ZERO_IV)

typedef enum hakios_fp_err {
	HAKIOS_FP_OK              =   0,
	HAKIOS_FP_ERR_INVAL       =  -1,
	HAKIOS_FP_ERR_BOUNDS      =  -2,
	HAKIOS_FP_ERR_NOT_FOUND   =  -3,
	HAKIOS_FP_ERR_FULL        =  -4,
	HAKIOS_FP_ERR_NOMEM       =  -5,
	HAKIOS_FP_ERR_FORMAT      =  -6,
	HAKIOS_FP_ERR_UNENCRYPTED =  -7,
	HAKIOS_FP_ERR_BUSY        =  -8,
	HAKIOS_FP_ERR_CRYPTO      =  -9,
	HAKIOS_FP_ERR_EXISTS      = -10,
	HAKIOS_FP_ERR_STALE       = -11,
} hakios_fp_err_t;

/* ============================================================================
 * Shared Userspace-Kernel UAPI ioctl ABI (/dev/hakios_fp)
 * ============================================================================ */

/* sizeof == 96 bytes, naturally aligned, zero implicit padding */
struct hakios_fp_reg_req {
	uint32_t magic;             /* +0:  HAKIOS_FP_ABI_MAGIC */
	uint32_t version;           /* +4:  HAKIOS_FP_ABI_VERSION */
	uint32_t flags;             /* +8:  HAKIOS_FP_FLAG_* */
	uint32_t dev;               /* +12: stat.st_dev == va.va_fsid */
	uint64_t ino;               /* +16: stat.st_ino == va.va_fileid */
	uint64_t file_size;         /* +24: stat.st_size == va.va_data_size */
	uint64_t slice_offset;      /* +32: slice byte offset in file (Thin=0, 4K aligned) */
	uint32_t cpu_type;          /* +40: e.g. 0x0100000C (CPU_TYPE_ARM64) */
	uint32_t cpu_subtype;       /* +44: Mach-O header cpusubtype */
	uint32_t cryptoff;          /* +48: LC_ENCRYPTION_INFO_64.cryptoff (4K aligned) */
	uint32_t cryptsize;         /* +52: == page_count * 4096 && > 0 */
	uint32_t page_count;        /* +56: in [1, HAKIOS_FP_MAX_PAGES_PER_ENT] */
	uint32_t reserved0;         /* +60: must be 0 */
	uint8_t  work16[16];        /* +64: SINF-derived 16B working key */
	uint64_t records_user_addr; /* +80: userspace packed uint8_t[page_count][32] ptr */
	uint64_t records_bytes;     /* +88: must == (uint64_t)page_count * 32ULL */
};

/* sizeof == 32 bytes */
struct hakios_fp_unreg_req {
	uint32_t magic;             /* +0:  HAKIOS_FP_ABI_MAGIC */
	uint32_t version;           /* +4:  HAKIOS_FP_ABI_VERSION */
	uint32_t dev;               /* +8:  stat.st_dev == va.va_fsid */
	uint32_t cpu_type;          /* +12: 0 = remove all slices for (dev, ino) */
	uint64_t ino;               /* +16: stat.st_ino == va.va_fileid */
	uint32_t cpu_subtype;       /* +24: Mach-O cpusubtype (when cpu_type != 0) */
	uint32_t reserved0;         /* +28: must be 0 */
};

/* sizeof == 80 bytes */
struct hakios_fp_stats {
	uint32_t magic;
	uint32_t version;
	uint32_t reg_count;
	uint32_t max_entries;
	uint64_t total_pages;
	uint64_t total_rec_bytes;
	uint64_t hit_attach;
	uint64_t miss_attach;
	uint64_t pages_decrypted;
	uint64_t decrypt_errors;
	uint64_t idempotent_hits;
	uint64_t unreg_count;
};

#if defined(HAKIOS_FP_USERSPACE) || (defined(KERNEL) && !defined(HAKIOS_FP_NO_IOCCOM))
#define HAKIOS_FP_IOC_REGISTER   _IOW('F', 1, struct hakios_fp_reg_req)
#define HAKIOS_FP_IOC_UNREGISTER _IOW('F', 2, struct hakios_fp_unreg_req)
#define HAKIOS_FP_IOC_FLUSH_ALL  _IO('F', 3)
#define HAKIOS_FP_IOC_GET_STATS  _IOR('F', 4, struct hakios_fp_stats)
#endif

/* ============================================================================
 * Core In-Kernel Engine Data Structures
 * ============================================================================ */

typedef struct HakiosFpSliceKey {
	int32_t  fsid_val0;
	int32_t  fsid_val1;
	uint64_t fileid;
	uint64_t slice_offset;
} HakiosFpSliceKey;

typedef struct HakiosFpPageRecord {
	uint8_t wrapped16[HAKIOS_FP_KEY_BYTES];
	uint8_t page_iv[HAKIOS_FP_IV_BYTES];
} HakiosFpPageRecord;

typedef struct HakiosFpRegParams {
	HakiosFpSliceKey          key;
	uint64_t                  file_size;
	uint32_t                  cpu_type;
	uint32_t                  cpu_subtype;
	uint32_t                  cryptoff;
	uint32_t                  cryptsize;
	uint32_t                  flags;
	uint32_t                  page_count;
	uint8_t                   work16[HAKIOS_FP_KEY_BYTES];
	const HakiosFpPageRecord *records;
} HakiosFpRegParams;

typedef struct HakiosFpMemOps {
	void *(*alloc_fn)(size_t bytes, void *ctx);
	void  (*free_fn)(void *ptr, size_t bytes, void *ctx);
	void   *ctx;
} HakiosFpMemOps;

typedef struct HakiosFpLockOps {
	void (*lock_fn)(void *ctx);
	void (*unlock_fn)(void *ctx);
	void  *ctx;
} HakiosFpLockOps;

typedef struct HakiosFpStats {
	uint64_t reg_count;
	uint64_t reg_total;
	uint64_t reg_replaced;
	uint64_t reg_removed;
	uint64_t idempotent_hits;
	uint64_t hit_attach;
	uint64_t miss_attach;
	uint64_t pages_decrypted;
	uint64_t decrypt_errors;
	uint64_t total_pages;
	uint64_t total_record_bytes;
} HakiosFpStats;

typedef struct HakiosFpPageSnapshot {
	uint64_t           page_file_offset;
	uint32_t           flags;
	uint32_t           reserved0;
	uint8_t            work_rk[HAKIOS_FP_AES128_RK_BYTES];
	HakiosFpPageRecord record;
} HakiosFpPageSnapshot;

typedef struct HakiosFpEntry {
	HakiosFpSliceKey    key;
	uint64_t            file_size;
	uint32_t            cpu_type;
	uint32_t            cpu_subtype;
	uint32_t            cryptoff;
	uint32_t            cryptsize;
	uint32_t            page_count;
	uint32_t            flags;
	uint64_t            crypt_file_start;
	uint64_t            crypt_file_end;
	uint64_t            generation;
	uint64_t            handle;
	uint8_t             work_rk[HAKIOS_FP_AES128_RK_BYTES];
	HakiosFpPageRecord *records;
	size_t              records_bytes;
	HakiosFpMemOps      mem_ops;
	uint32_t            refcnt;
	uint32_t            pager_bound;
	uint64_t            pages_decrypted;
	uint64_t            decrypt_errors;
} HakiosFpEntry;

typedef struct HakiosFpRegistry {
	HakiosFpEntry  *slots[HAKIOS_FP_MAX_ENTRIES];
	HakiosFpMemOps  mem_ops;
	HakiosFpLockOps lock_ops;
	HakiosFpStats   stats;
	uint64_t        next_generation;
	uint64_t        max_total_record_bytes;
	uint32_t        max_entries;
	uint32_t        spinlock;
} HakiosFpRegistry;

typedef struct HakiosFpSupfArch {
	uint32_t cpu_type;
	uint32_t cpu_subtype;
	uint32_t page_count;
	size_t   records_offset;
	bool     has_sig_sha1;
	uint8_t  sig_sha1[20];
} HakiosFpSupfArch;

typedef struct HakiosFpSupf {
	uint8_t          variant; /* 3 or 5 */
	size_t           arch_count;
	HakiosFpSupfArch archs[HAKIOS_FP_MAX_SUPF_ARCHS];
} HakiosFpSupf;

#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(sizeof(struct hakios_fp_reg_req) == 96u,
    "struct hakios_fp_reg_req must be exactly 96 bytes with zero padding");
_Static_assert(sizeof(struct hakios_fp_unreg_req) == 32u,
    "struct hakios_fp_unreg_req must be exactly 32 bytes with zero padding");
_Static_assert(sizeof(struct hakios_fp_stats) == 80u,
    "struct hakios_fp_stats must be exactly 80 bytes with zero padding");
_Static_assert(sizeof(HakiosFpPageRecord) == HAKIOS_FP_RECORD_BYTES,
    "HakiosFpPageRecord must be exactly 32 bytes with zero padding");
_Static_assert(sizeof(HakiosFpSliceKey) == 24u,
    "HakiosFpSliceKey must be exactly 24 bytes with zero padding");
_Static_assert(sizeof(HakiosFpPageSnapshot) == 224u,
    "HakiosFpPageSnapshot must be compact (224 bytes)");
#endif

/* ============================================================================
 * Secure Zeroization, Handle Encoding & Safe Endianness Helpers
 * ============================================================================ */

static inline void
hakios_fp_secure_zero(void *ptr, size_t len)
{
	if (ptr == NULL || len == 0u) {
		return;
	}
	volatile uint8_t *p = (volatile uint8_t *)ptr;
	for (size_t i = 0u; i < len; i++) {
		p[i] = 0u;
	}
#if defined(__clang__) || defined(__GNUC__)
	__asm__ __volatile__("" : : "r"(ptr) : "memory");
#endif
}

static inline uint16_t
hakios_fp_rd_be16(const uint8_t *p)
{
	return (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

static inline uint32_t
hakios_fp_rd_be32(const uint8_t *p)
{
	return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
	       ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

static inline uint32_t
hakios_fp_rd_le32(const uint8_t *p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
	       ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline void
hakios_fp_wr_be16(uint8_t *p, uint16_t v)
{
	p[0] = (uint8_t)(v >> 8);
	p[1] = (uint8_t)(v & 0xffu);
}

static inline void
hakios_fp_wr_be32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)(v >> 24);
	p[1] = (uint8_t)((v >> 16) & 0xffu);
	p[2] = (uint8_t)((v >> 8) & 0xffu);
	p[3] = (uint8_t)(v & 0xffu);
}

static inline void
hakios_fp_wr_be64(uint8_t *p, uint64_t v)
{
	p[0] = (uint8_t)(v >> 56);
	p[1] = (uint8_t)((v >> 48) & 0xffu);
	p[2] = (uint8_t)((v >> 40) & 0xffu);
	p[3] = (uint8_t)((v >> 32) & 0xffu);
	p[4] = (uint8_t)((v >> 24) & 0xffu);
	p[5] = (uint8_t)((v >> 16) & 0xffu);
	p[6] = (uint8_t)((v >> 8) & 0xffu);
	p[7] = (uint8_t)(v & 0xffu);
}

static inline void
hakios_fp_wr_le32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)(v & 0xffu);
	p[1] = (uint8_t)((v >> 8) & 0xffu);
	p[2] = (uint8_t)((v >> 16) & 0xffu);
	p[3] = (uint8_t)((v >> 24) & 0xffu);
}

static inline uint32_t
hakios_fp_rotl32(uint32_t x, unsigned n)
{
	return (x << n) | (x >> (32u - n));
}

static inline uint32_t
hakios_fp_rotr32(uint32_t x, unsigned n)
{
	return (x >> n) | (x << (32u - n));
}

static inline uint64_t
hakios_fp_handle_make(uint64_t generation, uint32_t slot_idx)
{
	if (generation == 0ULL || generation > HAKIOS_FP_GEN_MAX ||
	    slot_idx >= HAKIOS_FP_MAX_ENTRIES) {
		return 0ULL;
	}
	return (generation << 16) | (uint64_t)(slot_idx + 1u);
}

static inline bool
hakios_fp_handle_decode(uint64_t handle, uint32_t *slot_idx_out, uint64_t *gen_out)
{
	uint32_t raw_slot = (uint32_t)(handle & 0xFFFFULL);
	uint64_t gen = handle >> 16;
	if (raw_slot == 0u || raw_slot > HAKIOS_FP_MAX_ENTRIES || gen == 0ULL) {
		return false;
	}
	if (slot_idx_out != NULL) {
		*slot_idx_out = raw_slot - 1u;
	}
	if (gen_out != NULL) {
		*gen_out = gen;
	}
	return true;
}

static inline HakiosFpSliceKey
hakios_fp_key_make(int32_t fsid_val0, int32_t fsid_val1, uint64_t fileid, uint64_t slice_offset)
{
	HakiosFpSliceKey k;
	k.fsid_val0 = fsid_val0;
	k.fsid_val1 = fsid_val1;
	k.fileid = fileid;
	k.slice_offset = slice_offset;
	return k;
}

static inline HakiosFpSliceKey
hakios_fp_key_from_dev_ino(uint32_t dev, uint64_t ino, uint64_t slice_offset)
{
	return hakios_fp_key_make((int32_t)dev, 0, ino, slice_offset);
}

static inline bool
hakios_fp_key_equal(const HakiosFpSliceKey *a, const HakiosFpSliceKey *b)
{
	return (a->fsid_val0 == b->fsid_val0) &&
	       (a->fsid_val1 == b->fsid_val1) &&
	       (a->fileid == b->fileid) &&
	       (a->slice_offset == b->slice_offset);
}

#ifdef __cplusplus
}
#endif

#endif /* _BSD_DEV_ANNIBALE_FAIRPLAY_ABI_H_ */
