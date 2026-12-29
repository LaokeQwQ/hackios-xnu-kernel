/* SPDX-License-Identifier: MIT */
/*
 * annibale_fairplay_registry_ext.inc -- Registry attach/lookup & teardown helpers
 * included by annibale_fairplay_core.h.
 */

static inline HakiosFpEntry *
hakios_fp_registry_attach_cpu(HakiosFpRegistry *reg,
    int32_t fsid_val0, int32_t fsid_val1, uint64_t fileid,
    uint32_t cpu_type, uint32_t cpu_subtype)
{
	if (reg == NULL || fileid == 0ULL) {
		return NULL;
	}
	HakiosFpEntry *found = NULL;

	hakios_fp_reg_lock(reg);
	uint32_t limit = reg->max_entries;
	if (limit > HAKIOS_FP_MAX_ENTRIES) {
		limit = HAKIOS_FP_MAX_ENTRIES;
	}
	HakiosFpEntry *cand_masked = NULL;
	HakiosFpEntry *cand_sole = NULL;
	uint32_t inode_matches = 0u;
	uint32_t masked_sub = cpu_subtype & HAKIOS_FP_SUBTYPE_MASK;

	for (uint32_t i = 0u; i < limit; i++) {
		HakiosFpEntry *cur = reg->slots[i];
		if (cur == NULL ||
		    cur->key.fsid_val0 != fsid_val0 ||
		    cur->key.fsid_val1 != fsid_val1 ||
		    cur->key.fileid != fileid) {
			continue;
		}
		inode_matches++;
		cand_sole = cur;
		if (cpu_type != 0u && cur->cpu_type == cpu_type) {
			if (cur->cpu_subtype == cpu_subtype) {
				found = cur;
				break;
			}
			if (cand_masked == NULL &&
			    (cur->cpu_subtype & HAKIOS_FP_SUBTYPE_MASK) == masked_sub) {
				cand_masked = cur;
			}
		}
	}
	if (found == NULL && cand_masked != NULL) {
		found = cand_masked;
	} else if (found == NULL && cpu_type == 0u && inode_matches == 1u) {
		found = cand_sole;
	}
	if (found != NULL && !hakios_fp_entry_retain(found)) {
		found = NULL;
	}
	hakios_fp_reg_unlock(reg);

	if (found != NULL) {
		(void)__atomic_fetch_add(&reg->stats.hit_attach, 1ULL, __ATOMIC_RELAXED);
	} else {
		(void)__atomic_fetch_add(&reg->stats.miss_attach, 1ULL, __ATOMIC_RELAXED);
	}
	return found;
}

static inline HakiosFpEntry *
hakios_fp_registry_attach_by_file_offset(HakiosFpRegistry *reg,
    int32_t fsid_val0, int32_t fsid_val1, uint64_t fileid, uint64_t file_offset)
{
	if (reg == NULL || fileid == 0ULL) {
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
		if (cur != NULL &&
		    cur->key.fsid_val0 == fsid_val0 &&
		    cur->key.fsid_val1 == fsid_val1 &&
		    cur->key.fileid == fileid &&
		    file_offset >= cur->crypt_file_start &&
		    file_offset < cur->crypt_file_end) {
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

static inline uint32_t
hakios_fp_registry_flush_all(HakiosFpRegistry *reg)
{
	if (reg == NULL) {
		return 0u;
	}
	uint32_t flushed = 0u;
	for (;;) {
		HakiosFpEntry *e = NULL;
		hakios_fp_reg_lock(reg);
		uint32_t limit = reg->max_entries;
		if (limit > HAKIOS_FP_MAX_ENTRIES) {
			limit = HAKIOS_FP_MAX_ENTRIES;
		}
		for (uint32_t i = 0u; i < limit; i++) {
			if (reg->slots[i] != NULL) {
				e = reg->slots[i];
				reg->slots[i] = NULL;
				uint64_t cur_bytes = __atomic_load_n(&reg->stats.total_record_bytes,
				    __ATOMIC_RELAXED);
				uint64_t next_bytes = (cur_bytes >= (uint64_t)e->records_bytes)
				    ? (cur_bytes - (uint64_t)e->records_bytes) : 0ULL;
				uint64_t cur_pages = __atomic_load_n(&reg->stats.total_pages,
				    __ATOMIC_RELAXED);
				uint64_t next_pages = (cur_pages >= (uint64_t)e->page_count)
				    ? (cur_pages - (uint64_t)e->page_count) : 0ULL;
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
		if (e == NULL) {
			break;
		}
		hakios_fp_entry_release(e);
		flushed++;
	}
	return flushed;
}

static inline void
hakios_fp_registry_destroy(HakiosFpRegistry *reg)
{
	(void)hakios_fp_registry_flush_all(reg);
}
