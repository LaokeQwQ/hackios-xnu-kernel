/* SPDX-License-Identifier: MIT */
/*
 * annibale_fairplay_core.h -- Pure-integer (FP_ARITH=0), zero-hot-path-alloc
 * FairPlay 4 KB per-page decryption engine & bounded registry state machine
 * for Redmi K90 (annibale, XNU-12377 apple_protect_pager / text_crypter_create).
 *
 * Adapted from GIT-LINCC/nx789j-hakios-ios26 HakiosFairPlayCore.h and split
 * across annibale_fairplay_abi.h + annibale_fairplay_crypto.inc to satisfy
 * K90's 1200-line per-file discipline.
 */
#ifndef _BSD_DEV_ANNIBALE_FAIRPLAY_CORE_H_
#define _BSD_DEV_ANNIBALE_FAIRPLAY_CORE_H_

#include "annibale_fairplay_abi.h"

#ifdef __cplusplus
extern "C" {
#endif

#include "annibale_fairplay_crypto.inc"

/* ============================================================================
 * UAPI Request Validation Helpers
 * ============================================================================ */

static inline int32_t
hakios_fp_validate_reg_req(const struct hakios_fp_reg_req *req)
{
	if (req == NULL) {
		return HAKIOS_FP_ERR_INVAL;
	}
	if (req->magic != HAKIOS_FP_ABI_MAGIC || req->version != HAKIOS_FP_ABI_VERSION) {
		return HAKIOS_FP_ERR_FORMAT;
	}
	if (req->reserved0 != 0u || (req->flags & ~HAKIOS_FP_VALID_FLAGS) != 0u) {
		return HAKIOS_FP_ERR_INVAL;
	}
	if (req->ino == 0ULL || req->file_size == 0ULL || req->records_user_addr == 0ULL) {
		return HAKIOS_FP_ERR_INVAL;
	}
	if ((req->slice_offset & (uint64_t)HAKIOS_FP_PAGE_MASK) != 0ULL ||
	    (req->cryptoff & HAKIOS_FP_PAGE_MASK) != 0u ||
	    req->cryptsize == 0u || (req->cryptsize & HAKIOS_FP_PAGE_MASK) != 0u) {
		return HAKIOS_FP_ERR_INVAL;
	}
	uint32_t expected_pages = req->cryptsize >> HAKIOS_FP_PAGE_SHIFT;
	if (req->page_count == 0u || req->page_count != expected_pages) {
		return HAKIOS_FP_ERR_INVAL;
	}
	if (req->page_count > HAKIOS_FP_MAX_PAGES_PER_ENT) {
		return HAKIOS_FP_ERR_BOUNDS;
	}
	uint64_t expected_rec_bytes = (uint64_t)req->page_count << 5;
	if (req->records_bytes != expected_rec_bytes ||
	    req->records_bytes > HAKIOS_FP_MAX_TOTAL_REC_MEM) {
		return HAKIOS_FP_ERR_BOUNDS;
	}
	if (req->slice_offset > UINT64_MAX - (uint64_t)req->cryptoff) {
		return HAKIOS_FP_ERR_BOUNDS;
	}
	uint64_t crypt_start = req->slice_offset + (uint64_t)req->cryptoff;
	if (crypt_start > UINT64_MAX - (uint64_t)req->cryptsize) {
		return HAKIOS_FP_ERR_BOUNDS;
	}
	uint64_t crypt_end = crypt_start + (uint64_t)req->cryptsize;
	if (crypt_end > req->file_size) {
		return HAKIOS_FP_ERR_BOUNDS;
	}
	return HAKIOS_FP_OK;
}

static inline int32_t
hakios_fp_validate_unreg_req(const struct hakios_fp_unreg_req *req)
{
	if (req == NULL) {
		return HAKIOS_FP_ERR_INVAL;
	}
	if (req->magic != HAKIOS_FP_ABI_MAGIC || req->version != HAKIOS_FP_ABI_VERSION) {
		return HAKIOS_FP_ERR_FORMAT;
	}
	if (req->reserved0 != 0u || req->ino == 0ULL) {
		return HAKIOS_FP_ERR_INVAL;
	}
	return HAKIOS_FP_OK;
}

static inline int32_t
hakios_fp_reg_params_from_req(const struct hakios_fp_reg_req *req,
    const HakiosFpPageRecord *copied_records, HakiosFpRegParams *out)
{
	if (out == NULL || copied_records == NULL) {
		return HAKIOS_FP_ERR_INVAL;
	}
	int32_t rc = hakios_fp_validate_reg_req(req);
	if (rc != HAKIOS_FP_OK) {
		return rc;
	}
	memset(out, 0, sizeof(*out));
	out->key = hakios_fp_key_from_dev_ino(req->dev, req->ino, req->slice_offset);
	out->file_size = req->file_size;
	out->cpu_type = req->cpu_type;
	out->cpu_subtype = req->cpu_subtype;
	out->cryptoff = req->cryptoff;
	out->cryptsize = req->cryptsize;
	out->flags = req->flags;
	out->page_count = req->page_count;
	memcpy(out->work16, req->work16, HAKIOS_FP_KEY_BYTES);
	out->records = copied_records;
	return HAKIOS_FP_OK;
}

/* ============================================================================
 * Internal Allocator, Lock & Refcount Helpers
 * ============================================================================ */

#if !defined(KERNEL) && !defined(HAKIOS_FP_NO_STDLIB)
static inline void *
hakios_fp_default_alloc(size_t bytes, void *ctx)
{
	(void)ctx;
	return calloc(1u, bytes);
}

static inline void
hakios_fp_default_free(void *ptr, size_t bytes, void *ctx)
{
	(void)bytes;
	(void)ctx;
	free(ptr);
}
#endif

static inline void
hakios_fp_cpu_relax(void)
{
#if defined(__aarch64__) || defined(__arm64__)
	__asm__ __volatile__("yield" ::: "memory");
#elif defined(__x86_64__) || defined(__i386__)
	__asm__ __volatile__("pause" ::: "memory");
#else
	__asm__ __volatile__("" ::: "memory");
#endif
}

static inline void
hakios_fp_reg_lock(HakiosFpRegistry *reg)
{
	if (reg->lock_ops.lock_fn != NULL) {
		reg->lock_ops.lock_fn(reg->lock_ops.ctx);
		return;
	}
	while (__atomic_exchange_n(&reg->spinlock, 1u, __ATOMIC_ACQUIRE) != 0u) {
		while (__atomic_load_n(&reg->spinlock, __ATOMIC_RELAXED) != 0u) {
			hakios_fp_cpu_relax();
		}
	}
}

static inline void
hakios_fp_reg_unlock(HakiosFpRegistry *reg)
{
	if (reg->lock_ops.unlock_fn != NULL) {
		reg->lock_ops.unlock_fn(reg->lock_ops.ctx);
		return;
	}
	__atomic_store_n(&reg->spinlock, 0u, __ATOMIC_RELEASE);
}

static inline void
hakios_fp_entry_destroy_unlocked(HakiosFpEntry *entry)
{
	if (entry == NULL) {
		return;
	}
	void (*free_fn)(void *, size_t, void *) = entry->mem_ops.free_fn;
	void *alloc_ctx = entry->mem_ops.ctx;
	HakiosFpPageRecord *recs = entry->records;
	size_t recs_bytes = entry->records_bytes;

	if (recs != NULL) {
		hakios_fp_secure_zero(recs, recs_bytes);
		if (free_fn != NULL) {
			free_fn(recs, recs_bytes, alloc_ctx);
		}
	}
	hakios_fp_secure_zero(entry, sizeof(*entry));
	if (free_fn != NULL) {
		free_fn(entry, sizeof(*entry), alloc_ctx);
	}
}

static inline bool
hakios_fp_entry_retain(HakiosFpEntry *entry)
{
	if (entry == NULL) {
		return false;
	}
	uint32_t cur = __atomic_load_n(&entry->refcnt, __ATOMIC_RELAXED);
	for (;;) {
		if (cur == 0u || cur >= HAKIOS_FP_REFCNT_MAX) {
			return false;
		}
		if (__atomic_compare_exchange_n(&entry->refcnt, &cur, cur + 1u,
		    true, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) {
			return true;
		}
	}
}

static inline void
hakios_fp_entry_release(HakiosFpEntry *entry)
{
	if (entry == NULL) {
		return;
	}
	uint32_t prev = __atomic_fetch_sub(&entry->refcnt, 1u, __ATOMIC_ACQ_REL);
	if (prev != 1u) {
		return;
	}
	hakios_fp_entry_destroy_unlocked(entry);
}

static inline bool
hakios_fp_entry_bind_pager(HakiosFpEntry *entry)
{
	if (entry == NULL) {
		return false;
	}
	uint32_t expected = 0u;
	if (__atomic_compare_exchange_n(&entry->pager_bound, &expected, 1u,
	    false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
		if (!hakios_fp_entry_retain(entry)) {
			__atomic_store_n(&entry->pager_bound, 0u, __ATOMIC_RELEASE);
			return false;
		}
		return true;
	}
	return false;
}

static inline void
hakios_fp_entry_unbind_pager(HakiosFpEntry *entry)
{
	if (entry == NULL) {
		return;
	}
	uint32_t prev = __atomic_exchange_n(&entry->pager_bound, 0u, __ATOMIC_ACQ_REL);
	if (prev != 0u) {
		hakios_fp_entry_release(entry);
	}
}

/* ============================================================================
 * Hot-Path 4 KB Page Decryption (O(1), 0 Heap Alloc, 0 printf, 0 Lock)
 * ============================================================================ */

static inline void
hakios_fp_note_decrypt_ok(HakiosFpEntry *entry, HakiosFpStats *stats)
{
	if (entry != NULL) {
		(void)__atomic_fetch_add(&entry->pages_decrypted, 1ULL, __ATOMIC_RELAXED);
	}
	if (stats != NULL) {
		(void)__atomic_fetch_add(&stats->pages_decrypted, 1ULL, __ATOMIC_RELAXED);
	}
}

static inline void
hakios_fp_note_decrypt_err(HakiosFpEntry *entry, HakiosFpStats *stats)
{
	if (entry != NULL) {
		(void)__atomic_fetch_add(&entry->decrypt_errors, 1ULL, __ATOMIC_RELAXED);
	}
	if (stats != NULL) {
		(void)__atomic_fetch_add(&stats->decrypt_errors, 1ULL, __ATOMIC_RELAXED);
	}
}

static inline int32_t
hakios_fp_snapshot_page_unlocked(const HakiosFpRegistry *reg, uint64_t handle,
    uint64_t src_file_offset, HakiosFpPageSnapshot *snap_out)
{
	if (reg == NULL || snap_out == NULL) {
		return HAKIOS_FP_ERR_INVAL;
	}
	if ((src_file_offset & (uint64_t)HAKIOS_FP_PAGE_MASK) != 0ULL) {
		return HAKIOS_FP_ERR_INVAL;
	}
	uint32_t slot_idx = 0u;
	uint64_t gen = 0ULL;
	if (!hakios_fp_handle_decode(handle, &slot_idx, &gen)) {
		return HAKIOS_FP_ERR_STALE;
	}
	uint32_t limit = reg->max_entries;
	if (limit > HAKIOS_FP_MAX_ENTRIES) {
		limit = HAKIOS_FP_MAX_ENTRIES;
	}
	if (slot_idx >= limit) {
		return HAKIOS_FP_ERR_STALE;
	}
	const HakiosFpEntry *e = reg->slots[slot_idx];
	if (e == NULL || e->generation != gen || e->records == NULL) {
		return HAKIOS_FP_ERR_STALE;
	}
	if (src_file_offset >= e->key.slice_offset && src_file_offset < e->crypt_file_start) {
		return HAKIOS_FP_ERR_UNENCRYPTED;
	}
	if (src_file_offset < e->crypt_file_start || src_file_offset >= e->crypt_file_end) {
		return HAKIOS_FP_ERR_BOUNDS;
	}
	uint32_t page_index = (uint32_t)((src_file_offset - e->crypt_file_start) >> HAKIOS_FP_PAGE_SHIFT);
	if (page_index >= e->page_count) {
		return HAKIOS_FP_ERR_BOUNDS;
	}
	snap_out->page_file_offset = src_file_offset;
	snap_out->flags = e->flags;
	snap_out->reserved0 = 0u;
	memcpy(snap_out->work_rk, e->work_rk, HAKIOS_FP_AES128_RK_BYTES);
	snap_out->record = e->records[page_index];
	return HAKIOS_FP_OK;
}

static inline int32_t
hakios_fp_snapshot_page(HakiosFpRegistry *reg, uint64_t handle,
    uint64_t src_file_offset, HakiosFpPageSnapshot *snap_out)
{
	if (reg == NULL || snap_out == NULL) {
		return HAKIOS_FP_ERR_INVAL;
	}
	hakios_fp_reg_lock(reg);
	int32_t rc = hakios_fp_snapshot_page_unlocked(reg, handle, src_file_offset, snap_out);
	hakios_fp_reg_unlock(reg);
	if (rc != HAKIOS_FP_OK && rc != HAKIOS_FP_ERR_UNENCRYPTED) {
		hakios_fp_note_decrypt_err(NULL, &reg->stats);
	}
	return rc;
}

static inline int32_t
hakios_fp_decrypt_page_with_snap(const HakiosFpPageSnapshot *snap,
    const uint8_t *src4k, uint8_t *dst4k, HakiosFpStats *stats)
{
	if (snap == NULL || src4k == NULL || dst4k == NULL) {
		hakios_fp_note_decrypt_err(NULL, stats);
		return HAKIOS_FP_ERR_INVAL;
	}
	uint8_t page_key[HAKIOS_FP_KEY_BYTES];
	uint8_t page_rk[HAKIOS_FP_AES128_RK_BYTES];
	int32_t rc = hakios_fp_derive_page_key_rk(snap->record.wrapped16,
	    snap->page_file_offset, snap->work_rk, page_key);
	if (rc != HAKIOS_FP_OK) {
		hakios_fp_secure_zero(page_key, sizeof(page_key));
		hakios_fp_note_decrypt_err(NULL, stats);
		return rc;
	}
	hakios_fp_aes128_expand_key(page_key, page_rk);
	hakios_fp_secure_zero(page_key, sizeof(page_key));

	const uint8_t *iv = ((snap->flags & HAKIOS_FP_FLAG_ZERO_IV) != 0u)
	    ? NULL : snap->record.page_iv;
	rc = hakios_fp_aes128_cbc_decrypt_rk(page_rk, iv, src4k, dst4k, HAKIOS_FP_PAGE_SIZE);
	hakios_fp_secure_zero(page_rk, sizeof(page_rk));

	if (rc != HAKIOS_FP_OK) {
		hakios_fp_note_decrypt_err(NULL, stats);
		return rc;
	}
	hakios_fp_note_decrypt_ok(NULL, stats);
	return HAKIOS_FP_OK;
}

static inline int32_t
hakios_fp_decrypt_page_with_snap_and_wipe(HakiosFpPageSnapshot *snap,
    const uint8_t *src4k, uint8_t *dst4k, HakiosFpStats *stats)
{
	int32_t rc = hakios_fp_decrypt_page_with_snap(snap, src4k, dst4k, stats);
	if (snap != NULL) {
		hakios_fp_secure_zero(snap, sizeof(*snap));
	}
	return rc;
}

static inline int32_t
hakios_fp_decrypt_page_by_index(HakiosFpEntry *entry, uint32_t page_index,
    const uint8_t *src4k, uint8_t *dst4k, HakiosFpStats *stats)
{
	if (entry == NULL || src4k == NULL || dst4k == NULL || entry->records == NULL) {
		hakios_fp_note_decrypt_err(entry, stats);
		return HAKIOS_FP_ERR_INVAL;
	}
	if (page_index >= entry->page_count) {
		hakios_fp_note_decrypt_err(entry, stats);
		return HAKIOS_FP_ERR_BOUNDS;
	}
	uint64_t rel_bytes = (uint64_t)page_index << HAKIOS_FP_PAGE_SHIFT;
	if (rel_bytes > UINT64_MAX - entry->crypt_file_start) {
		hakios_fp_note_decrypt_err(entry, stats);
		return HAKIOS_FP_ERR_BOUNDS;
	}
	uint64_t page_file_off = entry->crypt_file_start + rel_bytes;
	const HakiosFpPageRecord *rec = &entry->records[page_index];

	uint8_t page_key[HAKIOS_FP_KEY_BYTES];
	uint8_t page_rk[HAKIOS_FP_AES128_RK_BYTES];
	int32_t rc = hakios_fp_derive_page_key_rk(rec->wrapped16, page_file_off,
	    entry->work_rk, page_key);
	if (rc != HAKIOS_FP_OK) {
		hakios_fp_secure_zero(page_key, sizeof(page_key));
		hakios_fp_note_decrypt_err(entry, stats);
		return rc;
	}
	hakios_fp_aes128_expand_key(page_key, page_rk);
	hakios_fp_secure_zero(page_key, sizeof(page_key));

	const uint8_t *iv = ((entry->flags & HAKIOS_FP_FLAG_ZERO_IV) != 0u)
	    ? NULL : rec->page_iv;
	rc = hakios_fp_aes128_cbc_decrypt_rk(page_rk, iv, src4k, dst4k, HAKIOS_FP_PAGE_SIZE);
	hakios_fp_secure_zero(page_rk, sizeof(page_rk));

	if (rc != HAKIOS_FP_OK) {
		hakios_fp_note_decrypt_err(entry, stats);
		return rc;
	}
	hakios_fp_note_decrypt_ok(entry, stats);
	return HAKIOS_FP_OK;
}

static inline int32_t
hakios_fp_decrypt_page_ex(HakiosFpEntry *entry, uint64_t page_rel_off,
    const uint8_t *src4k, uint8_t *dst4k, HakiosFpStats *stats)
{
	if (entry == NULL || src4k == NULL || dst4k == NULL) {
		hakios_fp_note_decrypt_err(entry, stats);
		return HAKIOS_FP_ERR_INVAL;
	}
	if ((page_rel_off & (uint64_t)HAKIOS_FP_PAGE_MASK) != 0ULL) {
		hakios_fp_note_decrypt_err(entry, stats);
		return HAKIOS_FP_ERR_INVAL;
	}
	if (page_rel_off >= (uint64_t)entry->cryptsize) {
		hakios_fp_note_decrypt_err(entry, stats);
		return HAKIOS_FP_ERR_BOUNDS;
	}
	uint32_t page_index = (uint32_t)(page_rel_off >> HAKIOS_FP_PAGE_SHIFT);
	return hakios_fp_decrypt_page_by_index(entry, page_index, src4k, dst4k, stats);
}

static inline int32_t
hakios_fp_decrypt_page(HakiosFpEntry *entry, uint64_t page_rel_off,
    const uint8_t *src4k, uint8_t *dst4k)
{
	return hakios_fp_decrypt_page_ex(entry, page_rel_off, src4k, dst4k, NULL);
}

static inline int32_t
hakios_fp_decrypt_page_at_file_offset(HakiosFpEntry *entry, uint64_t src_file_offset,
    const uint8_t *src4k, uint8_t *dst4k, HakiosFpStats *stats)
{
	if (entry == NULL || src4k == NULL || dst4k == NULL) {
		hakios_fp_note_decrypt_err(entry, stats);
		return HAKIOS_FP_ERR_INVAL;
	}
	if ((src_file_offset & (uint64_t)HAKIOS_FP_PAGE_MASK) != 0ULL) {
		hakios_fp_note_decrypt_err(entry, stats);
		return HAKIOS_FP_ERR_INVAL;
	}
	if (src_file_offset >= entry->key.slice_offset &&
	    src_file_offset < entry->crypt_file_start) {
		return HAKIOS_FP_ERR_UNENCRYPTED;
	}
	if (src_file_offset < entry->crypt_file_start ||
	    src_file_offset >= entry->crypt_file_end) {
		hakios_fp_note_decrypt_err(entry, stats);
		return HAKIOS_FP_ERR_BOUNDS;
	}
	uint64_t rel = src_file_offset - entry->crypt_file_start;
	uint32_t page_index = (uint32_t)(rel >> HAKIOS_FP_PAGE_SHIFT);
	return hakios_fp_decrypt_page_by_index(entry, page_index, src4k, dst4k, stats);
}

static inline int32_t
hakios_fp_decrypt_page_at_slice_offset(HakiosFpEntry *entry, uint64_t slice_rel_off,
    const uint8_t *src4k, uint8_t *dst4k, HakiosFpStats *stats)
{
	if (entry == NULL || src4k == NULL || dst4k == NULL) {
		hakios_fp_note_decrypt_err(entry, stats);
		return HAKIOS_FP_ERR_INVAL;
	}
	if (slice_rel_off > UINT64_MAX - entry->key.slice_offset) {
		hakios_fp_note_decrypt_err(entry, stats);
		return HAKIOS_FP_ERR_BOUNDS;
	}
	return hakios_fp_decrypt_page_at_file_offset(entry,
	    entry->key.slice_offset + slice_rel_off, src4k, dst4k, stats);
}

static inline int
hakios_fp_pager_decrypt_page(const void *src_vaddr, void *dst_vaddr,
    uint64_t src_file_offset, HakiosFpEntry *entry, HakiosFpStats *stats)
{
	const uint8_t *src4k = (const uint8_t *)src_vaddr;
	uint8_t *dst4k = (uint8_t *)dst_vaddr;
	int32_t rc = hakios_fp_decrypt_page_at_file_offset(entry, src_file_offset,
	    src4k, dst4k, stats);
	if (rc == HAKIOS_FP_ERR_UNENCRYPTED) {
		if (src4k != dst4k) {
			memcpy(dst4k, src4k, HAKIOS_FP_PAGE_SIZE);
		}
		return 0;
	}
	return (int)rc;
}

static inline int
hakios_fp_pager_decrypt_handle(HakiosFpRegistry *reg, uint64_t handle,
    const void *src_vaddr, void *dst_vaddr, uint64_t src_file_offset)
{
	if (reg == NULL || src_vaddr == NULL || dst_vaddr == NULL) {
		if (reg != NULL) {
			hakios_fp_note_decrypt_err(NULL, &reg->stats);
		}
		return (int)HAKIOS_FP_ERR_INVAL;
	}
	HakiosFpPageSnapshot snap;
	int32_t rc = hakios_fp_snapshot_page(reg, handle, src_file_offset, &snap);
	if (rc == HAKIOS_FP_ERR_UNENCRYPTED) {
		if (src_vaddr != dst_vaddr) {
			memcpy(dst_vaddr, src_vaddr, HAKIOS_FP_PAGE_SIZE);
		}
		return 0;
	}
	if (rc != HAKIOS_FP_OK) {
		return (int)rc;
	}
	return (int)hakios_fp_decrypt_page_with_snap_and_wipe(
	    &snap, (const uint8_t *)src_vaddr, (uint8_t *)dst_vaddr, &reg->stats);
}

/* ============================================================================
 * Registry Validation & Lifecycle State Machine
 * ============================================================================ */

static inline int32_t
hakios_fp_validate_reg_params(const HakiosFpRegParams *p)
{
	if (p == NULL || p->records == NULL) {
		return HAKIOS_FP_ERR_INVAL;
	}
	if (p->key.fileid == 0ULL) {
		return HAKIOS_FP_ERR_INVAL;
	}
	if ((p->flags & ~HAKIOS_FP_VALID_FLAGS) != 0u) {
		return HAKIOS_FP_ERR_INVAL;
	}
	if ((p->key.slice_offset & (uint64_t)HAKIOS_FP_PAGE_MASK) != 0ULL) {
		return HAKIOS_FP_ERR_INVAL;
	}
	if ((p->cryptoff & HAKIOS_FP_PAGE_MASK) != 0u) {
		return HAKIOS_FP_ERR_INVAL;
	}
	if (p->cryptsize == 0u || (p->cryptsize & HAKIOS_FP_PAGE_MASK) != 0u) {
		return HAKIOS_FP_ERR_INVAL;
	}
	uint32_t expected_pages = p->cryptsize >> HAKIOS_FP_PAGE_SHIFT;
	if (p->page_count == 0u || p->page_count != expected_pages) {
		return HAKIOS_FP_ERR_INVAL;
	}
	if (p->page_count > HAKIOS_FP_MAX_PAGES_PER_ENT) {
		return HAKIOS_FP_ERR_BOUNDS;
	}
	if (p->key.slice_offset > UINT64_MAX - (uint64_t)p->cryptoff) {
		return HAKIOS_FP_ERR_BOUNDS;
	}
	uint64_t crypt_start = p->key.slice_offset + (uint64_t)p->cryptoff;
	if (crypt_start > UINT64_MAX - (uint64_t)p->cryptsize) {
		return HAKIOS_FP_ERR_BOUNDS;
	}
	if (p->file_size > 0ULL && crypt_start + (uint64_t)p->cryptsize > p->file_size) {
		return HAKIOS_FP_ERR_BOUNDS;
	}
	return HAKIOS_FP_OK;
}

static inline int32_t
hakios_fp_registry_init(HakiosFpRegistry *reg, const HakiosFpMemOps *mem_ops,
    const HakiosFpLockOps *lock_ops)
{
	if (reg == NULL) {
		return HAKIOS_FP_ERR_INVAL;
	}
	memset(reg, 0, sizeof(*reg));
	if (mem_ops != NULL && mem_ops->alloc_fn != NULL && mem_ops->free_fn != NULL) {
		reg->mem_ops = *mem_ops;
	} else if (mem_ops != NULL && (mem_ops->alloc_fn != NULL || mem_ops->free_fn != NULL)) {
		return HAKIOS_FP_ERR_INVAL;
	} else {
#if !defined(KERNEL) && !defined(HAKIOS_FP_NO_STDLIB)
		reg->mem_ops.alloc_fn = hakios_fp_default_alloc;
		reg->mem_ops.free_fn = hakios_fp_default_free;
		reg->mem_ops.ctx = NULL;
#else
		return HAKIOS_FP_ERR_INVAL;
#endif
	}
	if (lock_ops != NULL && lock_ops->lock_fn != NULL && lock_ops->unlock_fn != NULL) {
		reg->lock_ops = *lock_ops;
	} else if (lock_ops != NULL && (lock_ops->lock_fn != NULL || lock_ops->unlock_fn != NULL)) {
		return HAKIOS_FP_ERR_INVAL;
	}
	reg->max_entries = HAKIOS_FP_MAX_ENTRIES;
	reg->max_total_record_bytes = HAKIOS_FP_MAX_TOTAL_REC_MEM;
	reg->next_generation = 0ULL;
	reg->spinlock = 0u;
	return HAKIOS_FP_OK;
}

static inline void
hakios_fp_registry_get_stats(const HakiosFpRegistry *reg, HakiosFpStats *out)
{
	if (reg == NULL || out == NULL) {
		return;
	}
	out->reg_count = __atomic_load_n(&reg->stats.reg_count, __ATOMIC_ACQUIRE);
	out->reg_total = __atomic_load_n(&reg->stats.reg_total, __ATOMIC_RELAXED);
	out->reg_replaced = __atomic_load_n(&reg->stats.reg_replaced, __ATOMIC_RELAXED);
	out->reg_removed = __atomic_load_n(&reg->stats.reg_removed, __ATOMIC_RELAXED);
	out->idempotent_hits = __atomic_load_n(&reg->stats.idempotent_hits, __ATOMIC_RELAXED);
	out->hit_attach = __atomic_load_n(&reg->stats.hit_attach, __ATOMIC_RELAXED);
	out->miss_attach = __atomic_load_n(&reg->stats.miss_attach, __ATOMIC_RELAXED);
	out->pages_decrypted = __atomic_load_n(&reg->stats.pages_decrypted, __ATOMIC_RELAXED);
	out->decrypt_errors = __atomic_load_n(&reg->stats.decrypt_errors, __ATOMIC_RELAXED);
	out->total_pages = __atomic_load_n(&reg->stats.total_pages, __ATOMIC_RELAXED);
	out->total_record_bytes = __atomic_load_n(&reg->stats.total_record_bytes, __ATOMIC_RELAXED);
}

static inline void
hakios_fp_export_uapi_stats(const HakiosFpRegistry *reg, struct hakios_fp_stats *out)
{
	if (reg == NULL || out == NULL) {
		return;
	}
	HakiosFpStats s;
	hakios_fp_registry_get_stats(reg, &s);
	out->magic = HAKIOS_FP_ABI_MAGIC;
	out->version = HAKIOS_FP_ABI_VERSION;
	out->reg_count = (uint32_t)s.reg_count;
	out->max_entries = reg->max_entries;
	out->total_pages = s.total_pages;
	out->total_rec_bytes = s.total_record_bytes;
	out->hit_attach = s.hit_attach;
	out->miss_attach = s.miss_attach;
	out->pages_decrypted = s.pages_decrypted;
	out->decrypt_errors = s.decrypt_errors;
	out->idempotent_hits = s.idempotent_hits;
	out->unreg_count = s.reg_removed;
}

static inline bool
hakios_fp_entry_content_identical(const HakiosFpEntry *existing, const HakiosFpEntry *cand)
{
	if (existing == NULL || cand == NULL) {
		return false;
	}
	if (!hakios_fp_key_equal(&existing->key, &cand->key) ||
	    existing->file_size != cand->file_size ||
	    existing->cpu_type != cand->cpu_type ||
	    existing->cpu_subtype != cand->cpu_subtype ||
	    existing->cryptoff != cand->cryptoff ||
	    existing->cryptsize != cand->cryptsize ||
	    existing->page_count != cand->page_count ||
	    existing->flags != cand->flags ||
	    existing->records_bytes != cand->records_bytes) {
		return false;
	}
	if (memcmp(existing->work_rk, cand->work_rk, HAKIOS_FP_KEY_BYTES) != 0) {
		return false;
	}
	return memcmp(existing->records, cand->records, existing->records_bytes) == 0;
}

static inline int32_t
hakios_fp_registry_register_impl(HakiosFpRegistry *reg, const HakiosFpRegParams *params,
    bool require_replace_flag, uint64_t *handle_out, uint64_t *generation_out)
{
	if (handle_out != NULL) {
		*handle_out = 0ULL;
	}
	if (generation_out != NULL) {
		*generation_out = 0ULL;
	}
	if (reg == NULL || reg->mem_ops.alloc_fn == NULL || reg->mem_ops.free_fn == NULL) {
		return HAKIOS_FP_ERR_INVAL;
	}
	int32_t verr = hakios_fp_validate_reg_params(params);
	if (verr != HAKIOS_FP_OK) {
		return verr;
	}
	size_t rec_bytes = (size_t)params->page_count * sizeof(HakiosFpPageRecord);
	if ((uint64_t)rec_bytes > reg->max_total_record_bytes) {
		return HAKIOS_FP_ERR_BOUNDS;
	}

	HakiosFpEntry *entry = (HakiosFpEntry *)reg->mem_ops.alloc_fn(
	    sizeof(HakiosFpEntry), reg->mem_ops.ctx);
	if (entry == NULL) {
		return HAKIOS_FP_ERR_NOMEM;
	}
	memset(entry, 0, sizeof(*entry));

	HakiosFpPageRecord *recs = (HakiosFpPageRecord *)reg->mem_ops.alloc_fn(
	    rec_bytes, reg->mem_ops.ctx);
	if (recs == NULL) {
		reg->mem_ops.free_fn(entry, sizeof(HakiosFpEntry), reg->mem_ops.ctx);
		return HAKIOS_FP_ERR_NOMEM;
	}
	memcpy(recs, params->records, rec_bytes);

	entry->key = params->key;
	entry->file_size = params->file_size;
	entry->cpu_type = params->cpu_type;
	entry->cpu_subtype = params->cpu_subtype;
	entry->cryptoff = params->cryptoff;
	entry->cryptsize = params->cryptsize;
	entry->page_count = params->page_count;
	entry->flags = params->flags & HAKIOS_FP_ENTRY_FLAGS_MASK;
	entry->crypt_file_start = params->key.slice_offset + (uint64_t)params->cryptoff;
	entry->crypt_file_end = entry->crypt_file_start + (uint64_t)params->cryptsize;
	hakios_fp_aes128_expand_key(params->work16, entry->work_rk);
	entry->records = recs;
	entry->records_bytes = rec_bytes;
	entry->mem_ops = reg->mem_ops;
	__atomic_store_n(&entry->refcnt, 1u, __ATOMIC_RELAXED);
	__atomic_store_n(&entry->pager_bound, 0u, __ATOMIC_RELAXED);
	__atomic_store_n(&entry->pages_decrypted, 0ULL, __ATOMIC_RELAXED);
	__atomic_store_n(&entry->decrypt_errors, 0ULL, __ATOMIC_RELAXED);

	HakiosFpEntry *old_entry = NULL;
	bool idempotent_hit = false;
	int32_t rc = HAKIOS_FP_OK;
	uint64_t assigned_gen = 0ULL;
	uint64_t assigned_handle = 0ULL;

	hakios_fp_reg_lock(reg);
	uint32_t limit = reg->max_entries;
	if (limit > HAKIOS_FP_MAX_ENTRIES) {
		limit = HAKIOS_FP_MAX_ENTRIES;
	}
	int32_t match_idx = -1;
	int32_t free_idx = -1;
	for (uint32_t i = 0u; i < limit; i++) {
		HakiosFpEntry *cur = reg->slots[i];
		if (cur == NULL) {
			if (free_idx < 0) {
				free_idx = (int32_t)i;
			}
			continue;
		}
		if (hakios_fp_key_equal(&cur->key, &entry->key)) {
			match_idx = (int32_t)i;
			break;
		}
	}

	uint64_t cur_rec_bytes = __atomic_load_n(&reg->stats.total_record_bytes, __ATOMIC_RELAXED);
	uint64_t cur_pages = __atomic_load_n(&reg->stats.total_pages, __ATOMIC_RELAXED);

	if (match_idx >= 0) {
		HakiosFpEntry *existing = reg->slots[match_idx];
		if (hakios_fp_entry_content_identical(existing, entry)) {
			idempotent_hit = true;
			assigned_gen = existing->generation;
			assigned_handle = existing->handle;
			(void)__atomic_fetch_add(&reg->stats.idempotent_hits, 1ULL, __ATOMIC_RELAXED);
		} else if (require_replace_flag && (params->flags & HAKIOS_FP_FLAG_REPLACE) == 0u) {
			rc = HAKIOS_FP_ERR_EXISTS;
		} else {
			uint64_t base_bytes = (cur_rec_bytes >= (uint64_t)existing->records_bytes)
			    ? (cur_rec_bytes - (uint64_t)existing->records_bytes) : 0ULL;
			uint64_t base_pages = (cur_pages >= (uint64_t)existing->page_count)
			    ? (cur_pages - (uint64_t)existing->page_count) : 0ULL;
			if ((uint64_t)rec_bytes > reg->max_total_record_bytes - base_bytes) {
				rc = HAKIOS_FP_ERR_BOUNDS;
			} else if (reg->next_generation >= HAKIOS_FP_GEN_MAX) {
				rc = HAKIOS_FP_ERR_BUSY;
			} else {
				old_entry = existing;
				assigned_gen = ++reg->next_generation;
				assigned_handle = hakios_fp_handle_make(assigned_gen, (uint32_t)match_idx);
				entry->generation = assigned_gen;
				entry->handle = assigned_handle;
				reg->slots[match_idx] = entry;
				__atomic_store_n(&reg->stats.total_record_bytes,
				    base_bytes + (uint64_t)rec_bytes, __ATOMIC_RELAXED);
				__atomic_store_n(&reg->stats.total_pages,
				    base_pages + (uint64_t)entry->page_count, __ATOMIC_RELAXED);
				(void)__atomic_fetch_add(&reg->stats.reg_total, 1ULL, __ATOMIC_RELAXED);
				(void)__atomic_fetch_add(&reg->stats.reg_replaced, 1ULL, __ATOMIC_RELAXED);
			}
		}
	} else if (free_idx < 0) {
		rc = HAKIOS_FP_ERR_FULL;
	} else if ((uint64_t)rec_bytes > reg->max_total_record_bytes - cur_rec_bytes) {
		rc = HAKIOS_FP_ERR_BOUNDS;
	} else if (reg->next_generation >= HAKIOS_FP_GEN_MAX) {
		rc = HAKIOS_FP_ERR_BUSY;
	} else {
		assigned_gen = ++reg->next_generation;
		assigned_handle = hakios_fp_handle_make(assigned_gen, (uint32_t)free_idx);
		entry->generation = assigned_gen;
		entry->handle = assigned_handle;
		reg->slots[free_idx] = entry;
		__atomic_store_n(&reg->stats.total_record_bytes,
		    cur_rec_bytes + (uint64_t)rec_bytes, __ATOMIC_RELAXED);
		__atomic_store_n(&reg->stats.total_pages,
		    cur_pages + (uint64_t)entry->page_count, __ATOMIC_RELAXED);
		(void)__atomic_fetch_add(&reg->stats.reg_count, 1ULL, __ATOMIC_RELEASE);
		(void)__atomic_fetch_add(&reg->stats.reg_total, 1ULL, __ATOMIC_RELAXED);
	}
	hakios_fp_reg_unlock(reg);

	if (rc != HAKIOS_FP_OK || idempotent_hit) {
		hakios_fp_entry_destroy_unlocked(entry);
	}
	if (old_entry != NULL) {
		hakios_fp_entry_release(old_entry);
	}
	if (rc == HAKIOS_FP_OK) {
		if (handle_out != NULL) {
			*handle_out = assigned_handle;
		}
		if (generation_out != NULL) {
			*generation_out = assigned_gen;
		}
	}
	return rc;
}

static inline int32_t
hakios_fp_registry_register(HakiosFpRegistry *reg, const HakiosFpRegParams *params,
    uint64_t *generation_out)
{
	return hakios_fp_registry_register_impl(reg, params, false, NULL, generation_out);
}

static inline int32_t
hakios_fp_registry_register_req(HakiosFpRegistry *reg, const struct hakios_fp_reg_req *req,
    const HakiosFpPageRecord *copied_records, uint64_t *handle_out)
{
	HakiosFpRegParams rp;
	int32_t rc = hakios_fp_reg_params_from_req(req, copied_records, &rp);
	if (rc != HAKIOS_FP_OK) {
		return rc;
	}
	rc = hakios_fp_registry_register_impl(reg, &rp, true, handle_out, NULL);
	hakios_fp_secure_zero(rp.work16, sizeof(rp.work16));
	return rc;
}

static inline int32_t
hakios_fp_registry_unregister(HakiosFpRegistry *reg, const HakiosFpSliceKey *key)
{
	if (reg == NULL || key == NULL) {
		return HAKIOS_FP_ERR_INVAL;
	}
	HakiosFpEntry *removed = NULL;

	hakios_fp_reg_lock(reg);
	uint32_t limit = reg->max_entries;
	if (limit > HAKIOS_FP_MAX_ENTRIES) {
		limit = HAKIOS_FP_MAX_ENTRIES;
	}
	for (uint32_t i = 0u; i < limit; i++) {
		HakiosFpEntry *cur = reg->slots[i];
		if (cur != NULL && hakios_fp_key_equal(&cur->key, key)) {
			removed = cur;
			reg->slots[i] = NULL;
			uint64_t cur_bytes = __atomic_load_n(&reg->stats.total_record_bytes,
			    __ATOMIC_RELAXED);
			uint64_t next_bytes = (cur_bytes >= (uint64_t)cur->records_bytes)
			    ? (cur_bytes - (uint64_t)cur->records_bytes) : 0ULL;
			uint64_t cur_pages = __atomic_load_n(&reg->stats.total_pages, __ATOMIC_RELAXED);
			uint64_t next_pages = (cur_pages >= (uint64_t)cur->page_count)
			    ? (cur_pages - (uint64_t)cur->page_count) : 0ULL;
			__atomic_store_n(&reg->stats.total_record_bytes, next_bytes, __ATOMIC_RELAXED);
			__atomic_store_n(&reg->stats.total_pages, next_pages, __ATOMIC_RELAXED);
			(void)__atomic_fetch_sub(&reg->stats.reg_count, 1ULL, __ATOMIC_RELEASE);
			(void)__atomic_fetch_add(&reg->stats.reg_removed, 1ULL, __ATOMIC_RELAXED);
			break;
		}
	}
	hakios_fp_reg_unlock(reg);

	if (removed == NULL) {
		return HAKIOS_FP_ERR_NOT_FOUND;
	}
	hakios_fp_entry_release(removed);
	return HAKIOS_FP_OK;
}

static inline uint32_t
hakios_fp_registry_unregister_inode(HakiosFpRegistry *reg,
    int32_t fsid_val0, int32_t fsid_val1, uint64_t fileid)
{
	if (reg == NULL || fileid == 0ULL) {
		return 0u;
	}
	uint32_t total_removed = 0u;
	for (;;) {
		HakiosFpEntry *removed = NULL;
		hakios_fp_reg_lock(reg);
		uint32_t limit = reg->max_entries;
		if (limit > HAKIOS_FP_MAX_ENTRIES) {
			limit = HAKIOS_FP_MAX_ENTRIES;
		}
		for (uint32_t i = 0u; i < limit; i++) {
			HakiosFpEntry *cur = reg->slots[i];
			if (cur != NULL &&
			    cur->key.fsid_val0 == fsid_val0 &&
			    cur->key.fsid_val1 == fsid_val1 &&
			    cur->key.fileid == fileid) {
				removed = cur;
				reg->slots[i] = NULL;
				uint64_t cur_bytes = __atomic_load_n(&reg->stats.total_record_bytes,
				    __ATOMIC_RELAXED);
				uint64_t next_bytes = (cur_bytes >= (uint64_t)cur->records_bytes)
				    ? (cur_bytes - (uint64_t)cur->records_bytes) : 0ULL;
				uint64_t cur_pages = __atomic_load_n(&reg->stats.total_pages,
				    __ATOMIC_RELAXED);
				uint64_t next_pages = (cur_pages >= (uint64_t)cur->page_count)
				    ? (cur_pages - (uint64_t)cur->page_count) : 0ULL;
				__atomic_store_n(&reg->stats.total_record_bytes,
				    next_bytes, __ATOMIC_RELAXED);
				__atomic_store_n(&reg->stats.total_pages,
				    next_pages, __ATOMIC_RELAXED);
				(void)__atomic_fetch_sub(&reg->stats.reg_count, 1ULL, __ATOMIC_RELEASE);
				(void)__atomic_fetch_add(&reg->stats.reg_removed, 1ULL, __ATOMIC_RELAXED);
				break;
			}
		}
		hakios_fp_reg_unlock(reg);
		if (removed == NULL) {
			break;
		}
		hakios_fp_entry_release(removed);
		total_removed++;
	}
	return total_removed;
}

static inline int32_t
hakios_fp_registry_unregister_req(HakiosFpRegistry *reg,
    const struct hakios_fp_unreg_req *req, uint32_t *removed_out)
{
	if (removed_out != NULL) {
		*removed_out = 0u;
	}
	if (reg == NULL) {
		return HAKIOS_FP_ERR_INVAL;
	}
	int32_t vrc = hakios_fp_validate_unreg_req(req);
	if (vrc != HAKIOS_FP_OK) {
		return vrc;
	}
	if (req->cpu_type == 0u) {
		uint32_t n = hakios_fp_registry_unregister_inode(reg, (int32_t)req->dev, 0, req->ino);
		if (removed_out != NULL) {
			*removed_out = n;
		}
		return (n > 0u) ? HAKIOS_FP_OK : HAKIOS_FP_ERR_NOT_FOUND;
	}

	HakiosFpEntry *removed = NULL;
	uint32_t masked_sub = req->cpu_subtype & HAKIOS_FP_SUBTYPE_MASK;

	hakios_fp_reg_lock(reg);
	uint32_t limit = reg->max_entries;
	if (limit > HAKIOS_FP_MAX_ENTRIES) {
		limit = HAKIOS_FP_MAX_ENTRIES;
	}
	int32_t exact_idx = -1;
	int32_t masked_idx = -1;
	for (uint32_t i = 0u; i < limit; i++) {
		HakiosFpEntry *cur = reg->slots[i];
		if (cur == NULL ||
		    cur->key.fsid_val0 != (int32_t)req->dev ||
		    cur->key.fsid_val1 != 0 ||
		    cur->key.fileid != req->ino ||
		    cur->cpu_type != req->cpu_type) {
			continue;
		}
		if (cur->cpu_subtype == req->cpu_subtype) {
			exact_idx = (int32_t)i;
			break;
		}
		if (masked_idx < 0 &&
		    (cur->cpu_subtype & HAKIOS_FP_SUBTYPE_MASK) == masked_sub) {
			masked_idx = (int32_t)i;
		}
	}
	int32_t idx = (exact_idx >= 0) ? exact_idx : masked_idx;
	if (idx >= 0) {
		removed = reg->slots[idx];
		reg->slots[idx] = NULL;
		uint64_t cur_bytes = __atomic_load_n(&reg->stats.total_record_bytes, __ATOMIC_RELAXED);
		uint64_t next_bytes = (cur_bytes >= (uint64_t)removed->records_bytes)
		    ? (cur_bytes - (uint64_t)removed->records_bytes) : 0ULL;
		uint64_t cur_pages = __atomic_load_n(&reg->stats.total_pages, __ATOMIC_RELAXED);
		uint64_t next_pages = (cur_pages >= (uint64_t)removed->page_count)
		    ? (cur_pages - (uint64_t)removed->page_count) : 0ULL;
		__atomic_store_n(&reg->stats.total_record_bytes, next_bytes, __ATOMIC_RELAXED);
		__atomic_store_n(&reg->stats.total_pages, next_pages, __ATOMIC_RELAXED);
		(void)__atomic_fetch_sub(&reg->stats.reg_count, 1ULL, __ATOMIC_RELEASE);
		(void)__atomic_fetch_add(&reg->stats.reg_removed, 1ULL, __ATOMIC_RELAXED);
	}
	hakios_fp_reg_unlock(reg);

	if (removed == NULL) {
		return HAKIOS_FP_ERR_NOT_FOUND;
	}
	hakios_fp_entry_release(removed);
	if (removed_out != NULL) {
		*removed_out = 1u;
	}
	return HAKIOS_FP_OK;
}

static inline uint64_t
hakios_fp_lookup_handle_unlocked(HakiosFpRegistry *reg,
    int32_t fsid_val0, int32_t fsid_val1, uint64_t fileid, uint64_t file_size,
    uint32_t cpu_type, uint32_t cpu_subtype)
{
	if (reg == NULL || fileid == 0ULL) {
		return 0ULL;
	}
	uint32_t limit = reg->max_entries;
	if (limit > HAKIOS_FP_MAX_ENTRIES) {
		limit = HAKIOS_FP_MAX_ENTRIES;
	}
	const HakiosFpEntry *exact = NULL;
	const HakiosFpEntry *masked = NULL;
	const HakiosFpEntry *sole = NULL;
	uint32_t inode_matches = 0u;
	uint32_t masked_sub = cpu_subtype & HAKIOS_FP_SUBTYPE_MASK;

	for (uint32_t i = 0u; i < limit; i++) {
		const HakiosFpEntry *cur = reg->slots[i];
		if (cur == NULL ||
		    cur->key.fsid_val0 != fsid_val0 ||
		    cur->key.fsid_val1 != fsid_val1 ||
		    cur->key.fileid != fileid) {
			continue;
		}
		if (file_size > 0ULL && cur->file_size > 0ULL && cur->file_size != file_size) {
			continue;
		}
		inode_matches++;
		sole = cur;
		if (cpu_type != 0u && cur->cpu_type == cpu_type) {
			if (cur->cpu_subtype == cpu_subtype) {
				exact = cur;
				break;
			}
			if (masked == NULL &&
			    (cur->cpu_subtype & HAKIOS_FP_SUBTYPE_MASK) == masked_sub) {
				masked = cur;
			}
		}
	}
	const HakiosFpEntry *chosen = exact;
	if (chosen == NULL && masked != NULL) {
		chosen = masked;
	} else if (chosen == NULL && cpu_type == 0u && inode_matches == 1u) {
		chosen = sole;
	}
	if (chosen != NULL) {
		(void)__atomic_fetch_add(&reg->stats.hit_attach, 1ULL, __ATOMIC_RELAXED);
		return chosen->handle;
	}
	(void)__atomic_fetch_add(&reg->stats.miss_attach, 1ULL, __ATOMIC_RELAXED);
	return 0ULL;
}

static inline uint64_t
hakios_fp_registry_lookup_handle(HakiosFpRegistry *reg,
    int32_t fsid_val0, int32_t fsid_val1, uint64_t fileid, uint64_t file_size,
    uint32_t cpu_type, uint32_t cpu_subtype)
{
	if (reg == NULL || fileid == 0ULL) {
		return 0ULL;
	}
	hakios_fp_reg_lock(reg);
	uint64_t h = hakios_fp_lookup_handle_unlocked(
	    reg, fsid_val0, fsid_val1, fileid, file_size, cpu_type, cpu_subtype);
	hakios_fp_reg_unlock(reg);
	return h;
}

static inline HakiosFpEntry *
hakios_fp_registry_attach(HakiosFpRegistry *reg, const HakiosFpSliceKey *key)
{
	if (reg == NULL || key == NULL) {
		return NULL;
	}
	HakiosFpEntry *found = NULL;

	hakios_fp_reg_lock(reg);
	uint32_t limit = reg->max_entries;
	if (limit > HAKIOS_FP_MAX_ENTRIES) {
		limit = HAKIOS_FP_MAX_ENTRIES;
	}
	for (uint32_t i = 0u; i < limit; i++) {
		HakiosFpEntry *cur = reg->slots[i];
		if (cur != NULL && hakios_fp_key_equal(&cur->key, key)) {
			if (hakios_fp_entry_retain(cur)) {
				found = cur;
			}
			break;
		}
	}
	hakios_fp_reg_unlock(reg);

	if (found != NULL) {
		(void)__atomic_fetch_add(&reg->stats.hit_attach, 1ULL, __ATOMIC_RELAXED);
	} else {
		(void)__atomic_fetch_add(&reg->stats.miss_attach, 1ULL, __ATOMIC_RELAXED);
	}
	return found;
}

#include "annibale_fairplay_registry_ext.inc"

#ifdef __cplusplus
}
#endif

#endif /* _BSD_DEV_ANNIBALE_FAIRPLAY_CORE_H_ */
