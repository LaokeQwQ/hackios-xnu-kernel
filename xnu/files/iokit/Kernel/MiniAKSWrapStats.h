/*
 * MiniAKSWrapStats.h - Read-only S23 Phase 0B telemetry for AppleKeyStore
 * kAKSWrapKey (0x0a), kAKSUnwrapKey (0x0b), and kAKSCreateBag (0x02).
 *
 * Pure C/C++ header so both MiniAppleKeyStore.cpp and host ASan+UBSan tests
 * compile the exact same logic.
 *
 * Safety invariants:
 * - Zero key bytes or plaintext/ciphertext buffers are accepted, stored, or logged.
 * - Fixed-size static table (zero dynamic allocation, safe under a leaf lock).
 * - Process names are sanitized to printable non-whitespace ASCII.
 */

#ifndef _MINI_AKS_WRAP_STATS_H_
#define _MINI_AKS_WRAP_STATS_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#ifdef KERNEL
#include <libkern/libkern.h>
#else
#include <stdio.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define MINI_AKS_WRAP_STATS_SLOTS   32u
#define MINI_AKS_WRAP_PROC_LEN      24u
#define MINI_AKS_WRAP_OP_WRAP       0u
#define MINI_AKS_WRAP_OP_UNWRAP     1u
#define MINI_AKS_WRAP_NO_HANDLE     (-1)
#define MINI_AKS_WRAP_NO_CLASS      0xffffffffu

typedef struct {
	uint8_t  used;
	uint8_t  op;
	uint8_t  used_desc;
	uint8_t  pad;
	int32_t  handle;
	uint32_t key_class;
	uint32_t in_len;
	uint64_t ok_calls;
	uint64_t err_calls;
	char     proc[MINI_AKS_WRAP_PROC_LEN];
} MiniAKSWrapBucket;

typedef struct {
	uint64_t wrap_ok;
	uint64_t wrap_err;
	uint64_t unwrap_ok;
	uint64_t unwrap_err;
	uint64_t create_bag_calls;
	uint64_t non_sys_handle_calls;
	uint64_t non_32b_key_calls;
	uint64_t non_securityd_calls;
	uint64_t high_class_calls;
	uint64_t missing_scalar_calls;
	uint64_t desc_calls;
	uint64_t overflow_calls;
	uint32_t class_mask;
	uint32_t bucket_count;
	MiniAKSWrapBucket buckets[MINI_AKS_WRAP_STATS_SLOTS];
} MiniAKSWrapStats;

static inline void
mini_aks_wrap_stats_sanitize_proc(const char *src, char dst[MINI_AKS_WRAP_PROC_LEN])
{
	size_t out = 0u;

	if (src != NULL) {
		for (size_t i = 0u; src[i] != '\0' && out + 1u < MINI_AKS_WRAP_PROC_LEN; i++) {
			unsigned char c = (unsigned char)src[i];
			dst[out++] = (c >= 0x21u && c <= 0x7eu) ? (char)c : '_';
		}
	}
	if (out == 0u) {
		dst[0] = '?';
		dst[1] = '\0';
	} else {
		dst[out] = '\0';
	}
}

static inline void
mini_aks_wrap_stats_record_create_bag(MiniAKSWrapStats *st)
{
	if (st != NULL) {
		st->create_bag_calls++;
	}
}

static inline void
mini_aks_wrap_stats_record(MiniAKSWrapStats *st, uint8_t op, const char *proc,
    bool has_handle, int32_t handle, bool has_class, uint32_t key_class,
    uint32_t in_len, bool used_desc, bool ok)
{
	char clean_proc[MINI_AKS_WRAP_PROC_LEN];
	int32_t eff_handle;
	uint32_t eff_class;
	uint8_t eff_desc;

	if (st == NULL) {
		return;
	}
	mini_aks_wrap_stats_sanitize_proc(proc, clean_proc);
	eff_handle = has_handle ? handle : MINI_AKS_WRAP_NO_HANDLE;
	eff_class = has_class ? key_class : MINI_AKS_WRAP_NO_CLASS;
	eff_desc = used_desc ? 1u : 0u;

	if (op == MINI_AKS_WRAP_OP_WRAP) {
		if (ok) {
			st->wrap_ok++;
		} else {
			st->wrap_err++;
		}
		if (in_len != 32u) {
			st->non_32b_key_calls++;
		}
	} else {
		if (ok) {
			st->unwrap_ok++;
		} else {
			st->unwrap_err++;
		}
		if (in_len != 40u) {
			st->non_32b_key_calls++;
		}
	}

	if (!has_handle || handle != 0) {
		st->non_sys_handle_calls++;
	}
	if (strcmp(clean_proc, "securityd") != 0) {
		st->non_securityd_calls++;
	}
	if (!has_handle || !has_class) {
		st->missing_scalar_calls++;
	}
	if (has_class) {
		st->class_mask |= (1u << (key_class & 0x1fu));
		if (key_class >= 0x20u) {
			st->high_class_calls++;
		}
	}
	if (used_desc) {
		st->desc_calls++;
	}

	for (uint32_t i = 0u; i < st->bucket_count && i < MINI_AKS_WRAP_STATS_SLOTS; i++) {
		MiniAKSWrapBucket *b = &st->buckets[i];
		if (b->used && b->op == op && b->used_desc == eff_desc &&
		    b->handle == eff_handle && b->key_class == eff_class &&
		    b->in_len == in_len && strcmp(b->proc, clean_proc) == 0) {
			if (ok) {
				b->ok_calls++;
			} else {
				b->err_calls++;
			}
			return;
		}
	}

	if (st->bucket_count < MINI_AKS_WRAP_STATS_SLOTS) {
		MiniAKSWrapBucket *b = &st->buckets[st->bucket_count++];
		memset(b, 0, sizeof(*b));
		b->used = 1u;
		b->op = op;
		b->used_desc = eff_desc;
		b->handle = eff_handle;
		b->key_class = eff_class;
		b->in_len = in_len;
		memcpy(b->proc, clean_proc, sizeof(b->proc));
		if (ok) {
			b->ok_calls = 1u;
		} else {
			b->err_calls = 1u;
		}
	} else {
		st->overflow_calls++;
	}
}

static inline size_t
mini_aks_wrap_stats_format(const MiniAKSWrapStats *st, char *buf, size_t cap)
{
	if (buf == NULL || cap == 0u) {
		return 0u;
	}
	if (st == NULL) {
		buf[0] = '\0';
		return 0u;
	}

	int n = snprintf(buf, cap,
	    "wrap=%llu/%llu unwrap=%llu/%llu create_bag=%llu "
	    "non_sys=%llu non_32b=%llu non_secd=%llu hi_cls=%llu "
	    "miss_sc=%llu desc=%llu cls_mask=0x%x ovf=%llu buckets=%u",
	    (unsigned long long)st->wrap_ok, (unsigned long long)st->wrap_err,
	    (unsigned long long)st->unwrap_ok, (unsigned long long)st->unwrap_err,
	    (unsigned long long)st->create_bag_calls,
	    (unsigned long long)st->non_sys_handle_calls,
	    (unsigned long long)st->non_32b_key_calls,
	    (unsigned long long)st->non_securityd_calls,
	    (unsigned long long)st->high_class_calls,
	    (unsigned long long)st->missing_scalar_calls,
	    (unsigned long long)st->desc_calls,
	    (unsigned)st->class_mask,
	    (unsigned long long)st->overflow_calls,
	    (unsigned)st->bucket_count);
	if (n < 0) {
		buf[0] = '\0';
		return 0u;
	}
	size_t off = ((size_t)n >= cap) ? (cap - 1u) : (size_t)n;

	for (uint32_t i = 0u; i < st->bucket_count && i < MINI_AKS_WRAP_STATS_SLOTS; i++) {
		const MiniAKSWrapBucket *b = &st->buckets[i];
		if (!b->used || off + 1u >= cap) {
			break;
		}
		int m = snprintf(buf + off, cap - off,
		    "\n%u:%c %s h=%d c=%u l=%u%s ok=%llu err=%llu",
		    (unsigned)i,
		    b->op == MINI_AKS_WRAP_OP_WRAP ? 'w' : 'u',
		    b->proc,
		    (int)b->handle,
		    (unsigned)b->key_class,
		    (unsigned)b->in_len,
		    b->used_desc ? " d=1" : "",
		    (unsigned long long)b->ok_calls,
		    (unsigned long long)b->err_calls);
		if (m < 0) {
			break;
		}
		if ((size_t)m >= cap - off) {
			off = cap - 1u;
			break;
		}
		off += (size_t)m;
	}
	buf[off] = '\0';
	return off;
}

#ifdef __cplusplus
}
#endif

#endif /* _MINI_AKS_WRAP_STATS_H_ */
