/* SPDX-License-Identifier: MIT */
#ifndef ANNIBALE_UFS_GEOM_H
#define ANNIBALE_UFS_GEOM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Shared version-3 mailbox wire format. Keep the size and offsets stable.
 * A new loader marks a read-only media handle or incomplete inventory so
 * the native driver cannot mistake an unavailable write path for a grant. */
#define BLOCK_MAX_PARTS         160
#define BLOCK_PART_UNIT         1u
#define BLOCK_PART_NO_WRITE     2u
#define ANNIBALE_UFS_BLOCK_BYTES 4096ULL

struct loader_block_part {
	char name[36];
	uint32_t block_size;
	uint64_t blocks;
	uint64_t start_lba;
	uint16_t unit;             /* Index of parent Block I/O device; 0xffff if unmatched. */
	uint8_t lun;               /* 0xff on firmware without a UFS messaging node. */
	uint8_t flags;
	uint32_t reserved;
};
_Static_assert(sizeof(struct loader_block_part) == 64 &&
    offsetof(struct loader_block_part, start_lba) == 48, "loader block ABI");

static inline bool
annibale_ufs_name_is(const volatile struct loader_block_part *p, const char *name)
{
	for (size_t i = 0; i < sizeof(p->name); ++i) {
		if (p->name[i] != name[i]) {
			return false;
		}
		if (name[i] == '\0') {
			return true;
		}
	}
	return false;
}

/*
 * Both firmware Block I/O and the XNU driver's native path use this exact
 * half-open interval check. On K90 the data partitions share unit 0 with
 * userdata. Where the firmware omits a LUN, require the same device-path
 * parent throughout; native writes additionally require a proven LUN 0.
 * No multiplication, truncating end address, or 160-entry kernel stack copy.
 */
static inline bool
annibale_ufs_verify_writable_part(const volatile struct loader_block_part *table,
    uint32_t count, uint32_t index)
{
	if (table == NULL || count > BLOCK_MAX_PARTS || index >= count) {
		return false;
	}
	const volatile struct loader_block_part *t = &table[index];
	const bool var = annibale_ufs_name_is(t, "darwin_var");
	const uint64_t start = t->start_lba, size = t->blocks;
	if (t->unit != 0 || (t->lun != 0 && t->lun != 0xff) || t->flags != 0 ||
	    (!var && !annibale_ufs_name_is(t, "darwin_nvram"))) {
		return false;
	}
	if (var ? (size < (4ULL << 30) / ANNIBALE_UFS_BLOCK_BYTES ||
	    size > (512ULL << 30) / ANNIBALE_UFS_BLOCK_BYTES) :
	    size != (32ULL << 20) / ANNIBALE_UFS_BLOCK_BYTES) {
		return false;
	}
	uint64_t limit = 0;
	for (uint32_t i = 0; i < count; ++i) {
		const volatile struct loader_block_part *p = &table[i];
		if (p->unit != t->unit || !(p->flags & BLOCK_PART_UNIT)) {
			continue;
		}
		if (limit != 0 || p->flags != BLOCK_PART_UNIT || p->lun != t->lun ||
		    p->block_size != ANNIBALE_UFS_BLOCK_BYTES || p->start_lba != 0 ||
		    p->blocks == 0 || p->blocks > UINT64_MAX / ANNIBALE_UFS_BLOCK_BYTES) {
			return false;
		}
		limit = p->blocks;
	}
	if (start == 0 || start >= limit || size > limit - start) {
		return false;
	}
	bool found_userdata = false;
	for (uint32_t i = 0; i < count; ++i) {
		const volatile struct loader_block_part *p = &table[i];
		if (p->flags & BLOCK_PART_UNIT) {
			continue;
		}
		if (i != index && annibale_ufs_name_is(p, var ? "darwin_var" : "darwin_nvram")) {
			return false; /* ambiguous target, even across units */
		}
		if (p->unit != t->unit) {
			if (p->lun == 0 || p->unit == 0xffff) {
				return false; /* unresolved parent or conflicting unit mapping */
			}
			continue;
		}
		uint64_t first = p->start_lba, blocks = p->blocks;
		if (p->lun != t->lun || p->block_size != ANNIBALE_UFS_BLOCK_BYTES ||
		    first == 0 || first >= limit || blocks == 0 || blocks > limit - first) {
			return false;
		}
		if (i != index && first < start + size && start < first + blocks) {
			return false;
		}
		if (annibale_ufs_name_is(p, "userdata")) {
			if (found_userdata || start < first + blocks) {
				return false;
			}
			found_userdata = true;
		}
	}
	return found_userdata;
}

#endif

