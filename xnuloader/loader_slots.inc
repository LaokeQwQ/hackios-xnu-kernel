/* A raw unit index is assigned in firmware enumeration order. It is not
 * a LUN. Prefer a unique explicit LUN consistent with the named partition;
 * without a LUN node, require a unique device-path parent instead. */
static efi_block_io *
lun_get_bio(uint16_t target_lun, const char *probe_part)
{
	uint16_t parent = 0xffff;
	efi_block_io *match = NULL;
	for (uint32_t i = 0; i < block_shared.parts; i++) {
		if ((block_shared.part[i].flags & BLOCK_PART_UNIT) ||
		    !str_eq(block_shared.part[i].name, probe_part)) continue;
		if (parent != 0xffff || block_shared.part[i].unit == 0xffff) return NULL;
		parent = block_shared.part[i].unit;
	}
	for (uint32_t i = 0; i < block_shared.parts; i++) {
		if (!(block_shared.part[i].flags & BLOCK_PART_UNIT)) continue;
		uint16_t lun = block_shared.part[i].lun;
		int same = parent != 0xffff && block_shared.part[i].unit == parent;
		if (lun != target_lun && !same) continue;
		if (match || !block_bios[i] || (parent != 0xffff && !same) ||
		    (lun != target_lun && lun != 0xff)) return NULL;
		match = block_bios[i];
	}
	return match;
}

static efi_block_io *
lun4_get_bio(void)
{
	return lun_get_bio(4, "boot_a");
}

static uint32_t
gpt_swap_ab_type_guids(uint8_t *entries, uint32_t num_entries, uint32_t entry_size, char target_slot)
{
	/* Qualcomm inactive slot PartitionTypeGUID: 77036cd4-03d5-42bb-8ed1-37e5a88baa34 */
	static const uint8_t inactive_guid[16] = {
		0xd4, 0x6c, 0x03, 0x77, 0xd5, 0x03, 0xbb, 0x42,
		0x8e, 0xd1, 0x37, 0xe5, 0xa8, 0x8b, 0xaa, 0x34
	};
	uint32_t swapped = 0;
	for (uint32_t i = 0; i < num_entries; i++) {
		uint8_t *ei = entries + i * entry_size;
		const uint8_t *pi = ei + 56;
		uint32_t len = 0;
		while (len < 35 && (pi[len * 2] != 0 || pi[len * 2 + 1] != 0)) len++;
		if (len < 3 || pi[(len - 2) * 2] != '_' || pi[(len - 2) * 2 + 1] != 0 ||
		    pi[(len - 1) * 2] != 'a' || pi[(len - 1) * 2 + 1] != 0) {
			continue;
		}
		for (uint32_t j = 0; j < num_entries; j++) {
			uint8_t *ej = entries + j * entry_size;
			const uint8_t *pj = ej + 56;
			if (pj[len * 2] != 0 || pj[len * 2 + 1] != 0 ||
			    pj[(len - 2) * 2] != '_' || pj[(len - 2) * 2 + 1] != 0 ||
			    pj[(len - 1) * 2] != 'b' || pj[(len - 1) * 2 + 1] != 0) {
				continue;
			}
			if (memcmp(pi, pj, (len - 2) * 2) == 0) {
				uint8_t *et = (target_slot == 'b') ? ej : ei;
				uint8_t *eo = (target_slot == 'b') ? ei : ej;
				/* Only swap A/B pairs where the target slot currently holds the inactive GUID. */
				if (memcmp(et, inactive_guid, 16) == 0 && memcmp(eo, inactive_guid, 16) != 0) {
					uint8_t tmp[16];
					memcpy(tmp, ei, 16);
					memcpy(ei, ej, 16);
					memcpy(ej, tmp, 16);
					swapped++;
					int is_boot = (len == 6 && pi[0] == 'b' && pi[2] == 'o' && pi[4] == 'o' && pi[6] == 't');
					uint64_t keep_t = *(uint64_t *)(et + 48) & 0x1000000000000001ULL;
					uint64_t keep_o = *(uint64_t *)(eo + 48) & 0x1000000000000001ULL;
					*(uint64_t *)(et + 48) = is_boot ? 0x006f000000000000ULL : (keep_t | 0x007f000000000000ULL);
					*(uint64_t *)(eo + 48) = is_boot ? 0x006a000000000000ULL : (keep_o | 0x00c4000000000000ULL);
				}
				break;
			}
		}
	}
	return swapped;
}

/* A LUN match is meaningful only while the underlying raw medium still
 * matches discovery. A retry must not adopt a replacement media ID. */
static int
slot_unit_current(efi_block_io *bio, int writing)
{
	if (!bio || !bio->media || !bio->media->present || bio->media->logical || !bio->read_blocks) return 0;
	if (writing && (bio->media->read_only || !bio->write_blocks || !bio->flush_blocks)) return 0;
	for (uint32_t i = 0; i < block_shared.parts; ++i) {
		if (block_bios[i] != bio || !(block_shared.part[i].flags & BLOCK_PART_UNIT)) continue;
		return (!writing || block_shared.part[i].flags == BLOCK_PART_UNIT) &&
		    bio->media->media_id == block_media_ids[i] &&
		    bio->media->block_size == block_shared.part[i].block_size &&
		    block_shared.part[i].blocks && bio->media->last_block == block_shared.part[i].blocks - 1;
	}
	return 0;
}

static int
slot_write_blocks(efi_block_io *bio, uint32_t id, uint64_t lba, uint64_t blocks, uint32_t bs, uint8_t *data)
{
	if (!slot_unit_current(bio, 1)) return 0;
	if (EFI_ERROR(bio->write_blocks(bio, id, lba, blocks * bs, data))) {
		if (blocks == 1) return 0;
		for (uint64_t b = 0; b < blocks; ++b) {
			if (!slot_unit_current(bio, 1) ||
			    EFI_ERROR(bio->write_blocks(bio, id, lba + b, bs, data + b * bs))) return 0;
		}
	}
	return slot_unit_current(bio, 1);
}

/* The firmware can acknowledge a write and a flush without updating a
 * copy. Check each block against the exact proposed bytes, including the
 * second sector of a 512-byte table. Keep the expected array intact until
 * both GPT copies have been verified. This is never run from a getvar. */
static int
slot_copy_matches(efi_block_io *bio, uint32_t media_id, uint32_t bs,
    uint64_t header_lba, uint64_t entries_lba, uint64_t blocks, const uint8_t *header)
{
	static uint8_t check[4096] __attribute__((aligned(4096)));
	if (!bs || bs > sizeof(check) || blocks > sizeof(ufs_buffer) / bs) return 0;
	for (uint64_t i = 0; i <= blocks; ++i) {
		const uint8_t *want = i == blocks ? header : ufs_buffer + i * bs;
		uint64_t lba = i == blocks ? header_lba : entries_lba + i;
		for (uint32_t b = 0; b < bs; ++b) check[b] = (uint8_t)~want[b];
		if (!slot_unit_current(bio, 1) || EFI_ERROR(bio->read_blocks(bio, media_id, lba, bs, check)) ||
		    memcmp(check, want, bs)) return 0;
	}
	return slot_unit_current(bio, 1);
}

static uint8_t *
slot_backup_header(uint8_t *header, uint32_t bs, uint64_t blocks)
{
	static uint8_t backup[4096] __attribute__((aligned(4096)));
	uint64_t end = *(uint64_t *)(header + 32);
	memcpy(backup, header, bs);
	*(uint64_t *)(backup + 24) = end;
	*(uint64_t *)(backup + 32) = 1;
	*(uint64_t *)(backup + 72) = end - blocks;
	*(uint32_t *)(backup + 16) = 0;
	*(uint32_t *)(backup + 16) = ufs_crc32(backup, *(uint32_t *)(header + 12));
	return backup;
}

static int
gpt_write_slot_entries(efi_block_io *bio, uint8_t *header, uint64_t num_blocks,
    uint32_t entries_crc)
{
	uint32_t bs = bio->media->block_size;
	uint32_t media_id = bio->media->media_id;
	uint32_t hdr_size = *(uint32_t *)(header + 12);
	uint64_t entries_lba = *(uint64_t *)(header + 72);
	uint64_t backup_lba = *(uint64_t *)(header + 32);
	uint64_t backup_entries_lba = backup_lba - num_blocks;

	*(uint32_t *)(header + 88) = entries_crc;
	*(uint32_t *)(header + 16) = 0;
	*(uint32_t *)(header + 16) = ufs_crc32(header, hdr_size);
	uint8_t *backup = slot_backup_header(header, bs, num_blocks);

	/* A retry uses the primary entries and their CRC to detect an interrupted update. */
	return slot_write_blocks(bio, media_id, backup_entries_lba, num_blocks, bs, ufs_buffer) &&
	    slot_write_blocks(bio, media_id, backup_lba, 1, bs, backup) &&
	    !EFI_ERROR(bio->flush_blocks(bio)) &&
	    slot_copy_matches(bio, media_id, bs, backup_lba, backup_entries_lba, num_blocks, backup) &&
	    slot_write_blocks(bio, media_id, entries_lba, num_blocks, bs, ufs_buffer) &&
	    slot_write_blocks(bio, media_id, 1, 1, bs, header) &&
	    !EFI_ERROR(bio->flush_blocks(bio)) &&
	    slot_copy_matches(bio, media_id, bs, 1, entries_lba, num_blocks, header);
}

/* Snapshot the two boot attributes only. USB can run while XNU owns the UFS controller. */
static struct {
	uint8_t attr[2];
	int valid;
} slot_snapshot;

/* The UFS device path names LUN4 on newer firmware. If it lacks the LUN node,
 * require both boot partitions to identify the same raw unit. Enumeration order alone is insufficient. */
static int
slot_is_lun4(efi_block_io *bio)
{
	if (!bio) return 0;
	for (uint32_t i = 0; i < block_shared.parts; i++) {
		if (!(block_shared.part[i].flags & BLOCK_PART_UNIT) || block_bios[i] != bio) continue;
		if (block_shared.part[i].lun != 0xff) return block_shared.part[i].lun == 4;
		uint16_t unit = block_shared.part[i].unit;
		int found = 0;
		for (uint32_t j = 0; j < block_shared.parts; j++) {
			if (block_shared.part[j].unit != unit || (block_shared.part[j].flags & BLOCK_PART_UNIT)) continue;
			if (str_eq(block_shared.part[j].name, "boot_a")) found |= 1;
			if (str_eq(block_shared.part[j].name, "boot_b")) found |= 2;
		}
		return unit != 0xffff && found == 3;
	}
	return 0;
}

/* The header and ufs_buffer stay live only until the next table read. */
static uint8_t slot_header[4096] __attribute__((aligned(4096)));
struct slot_table {
	uint32_t count, size;
	uint64_t bytes, blocks;
	int header_shape, verified;
};

static int
gpt_read_slot_table(efi_block_io *bio, struct slot_table *table, int snapshot_only)
{
	uint8_t *header = slot_header;
	if (!slot_unit_current(bio, !snapshot_only)) return 0;
	uint32_t bs = bio->media->block_size;
	if (bs < 512 || bs > sizeof(slot_header) || bio->media->last_block < 2 ||
	    EFI_ERROR(bio->read_blocks(bio, bio->media->media_id, 1, bs, header)) ||
	    !slot_unit_current(bio, !snapshot_only) || memcmp(header, "EFI PART", 8) != 0) return 0;

	uint32_t header_size = *(uint32_t *)(header + 12);
	uint64_t backup_lba = *(uint64_t *)(header + 32);
	uint64_t first_usable = *(uint64_t *)(header + 40);
	uint64_t last_usable = *(uint64_t *)(header + 48);
	uint64_t entries_lba = *(uint64_t *)(header + 72);
	uint32_t num_entries = *(uint32_t *)(header + 80);
	uint32_t entry_size = *(uint32_t *)(header + 84);
	uint64_t total_bytes = (uint64_t)num_entries * entry_size;
	if (header_size < 92 || header_size > bs || entry_size < 128 || entry_size % 8 ||
	    total_bytes == 0 || total_bytes > sizeof(ufs_buffer)) return 0;

	uint64_t num_blocks = (total_bytes + bs - 1) / bs;
	if (num_blocks * bs > sizeof(ufs_buffer) || entries_lba < 2 ||
	    entries_lba > first_usable || first_usable - entries_lba < num_blocks ||
	    last_usable < first_usable || backup_lba != bio->media->last_block ||
	    backup_lba <= last_usable || backup_lba - last_usable <= num_blocks) return 0;

	/* A torn slot update is handled by the existing synchronization path. Its
	 * input must never be published as a verified fastboot snapshot. */
	uint32_t saved_crc = *(uint32_t *)(header + 16);
	*(uint32_t *)(header + 16) = 0;
	int shape = *(uint64_t *)(header + 24) == 1 && *(uint32_t *)(header + 8) == 0x10000u &&
	    !(entry_size & (entry_size - 1)) && !(bs & (bs - 1));
	int valid = shape && ufs_crc32(header, header_size) == saved_crc;
	*(uint32_t *)(header + 16) = saved_crc;
	if (snapshot_only) {
		/* Limit startup to one header and one array request. */
		if (!valid || EFI_ERROR(bio->read_blocks(bio, bio->media->media_id, entries_lba,
		    num_blocks * bs, ufs_buffer))) return 0;
	} else if (EFI_ERROR(safe_read_blocks(bio, entries_lba, num_blocks, bs, ufs_buffer))) {
		return 0;
	}
	if (!slot_unit_current(bio, !snapshot_only)) return 0;
	table->count = num_entries;
	table->size = entry_size;
	table->bytes = total_bytes;
	table->blocks = num_blocks;
	table->header_shape = shape;
	table->verified = valid && ufs_crc32(ufs_buffer, total_bytes) == *(uint32_t *)(header + 88);
	return 1;
}

static int
slot_boot_attrs(const struct slot_table *table, uint8_t *attr)
{
	static const uint8_t unused[16] = { 0 };
	uint8_t *boot[2] = { NULL, NULL };
	uint64_t first = *(uint64_t *)(slot_header + 40), last = *(uint64_t *)(slot_header + 48);

	for (uint32_t i = 0; i < table->count; i++) {
		uint8_t *entry = ufs_buffer + i * table->size;
		int slot = gpt_match_name(entry, "boot_a") ? 0 : gpt_match_name(entry, "boot_b") ? 1 : -1;
		if (slot < 0) continue;
		uint64_t start = *(uint64_t *)(entry + 32), end = *(uint64_t *)(entry + 40);
		if (boot[slot] || !memcmp(entry, unused, 16) || start < first || end < start || end > last) return 0;
		boot[slot] = entry;
	}
	if (!boot[0] || !boot[1] || (*(uint64_t *)(boot[0] + 32) <= *(uint64_t *)(boot[1] + 40) &&
	    *(uint64_t *)(boot[1] + 32) <= *(uint64_t *)(boot[0] + 40))) return 0;
	/* Qualcomm PartitionTableUpdate.h: GPT bits 48..49 priority, 50 active,
	 * 51..53 retries, 54 successful, 55 unbootable. */
	if (attr) {
		attr[0] = boot[0][54];
		attr[1] = boot[1][54];
	}
	return 1;
}

static void
slot_publish(const struct slot_table *table)
{
	slot_snapshot.valid = table->verified && slot_boot_attrs(table, slot_snapshot.attr);
}

static void
slot_snapshot_start(void)
{
	struct slot_table table;
	slot_snapshot.valid = 0;
	if (running_live || kernel_resources_held || firmware_fault || held_irq_masked) return;
	efi_block_io *bio = lun4_get_bio();
	if (slot_is_lun4(bio) && gpt_read_slot_table(bio, &table, 1)) slot_publish(&table);
}

/* Qualcomm PartitionTableUpdate.h: bits 48..49 priority, 50 active, 55 unbootable.
 * An unbootable slot cannot be reported as current-slot; equal or zero priorities fail closed. */
static char
slot_active_from_attrs(uint8_t a, uint8_t b)
{
	unsigned pa = ((a & 4u) && !(a & 0x80u)) ? ((a & 3u) + 1u) : 0u;
	unsigned pb = ((b & 4u) && !(b & 0x80u)) ? ((b & 3u) + 1u) : 0u;
	if (pa == pb) return 0;
	return pa > pb ? 'a' : 'b';
}

/* A recognized key with a NULL value must receive FAIL. The active GPT slot can
 * differ from loader_slot when LK launched the loader in RAM. */
static int
slot_getvar(const char *name, const char **value)
{
	static const char retry[8][2] = { "0", "1", "2", "3", "4", "5", "6", "7" };
	*value = NULL;
	if (str_eq(name, "current-slot")) {
		if (slot_snapshot.valid) {
			char cur = slot_active_from_attrs(slot_snapshot.attr[0], slot_snapshot.attr[1]);
			if (cur == 'a') *value = "a";
			else if (cur == 'b') *value = "b";
		}
		return 1;
	}
	for (unsigned i = 0; i < 2; i++) {
		uint8_t attr = slot_snapshot.attr[i];
		const char *answer;
		if (str_eq(name, i ? "slot-retry-count:b" : "slot-retry-count:a")) answer = retry[(attr >> 3) & 7];
		else if (str_eq(name, i ? "slot-successful:b" : "slot-successful:a")) answer = (attr & 0x40) ? "yes" : "no";
		else if (str_eq(name, i ? "slot-unbootable:b" : "slot-unbootable:a")) answer = (attr & 0x80) ? "yes" : "no";
		else continue;
		if (slot_snapshot.valid) *value = answer;
		return 1;
	}
	return 0;
}

static int
gpt_apply_slot(efi_block_io *bio, char target_slot, int has_boot)
{
	struct slot_table table;
	if (has_boot) slot_snapshot.valid = 0;
	if (!gpt_read_slot_table(bio, &table, 0) || !table.header_shape ||
	    ufs_crc32(ufs_buffer, table.bytes) != *(uint32_t *)(slot_header + 88) ||
	    (has_boot && !slot_boot_attrs(&table, NULL))) return 0;
	uint32_t num_entries = table.count, entry_size = table.size;
	uint8_t *header = slot_header;
	/* A bad primary CRC alone cannot distinguish a torn checksum from
	 * wrong geometry or a different disk GUID. Only repair the canonical
	 * layout when the untouched secondary header and array corroborate it. */
	if (!table.verified) {
		uint64_t end = bio->media->last_block;
		uint32_t bs = bio->media->block_size;
		if (*(uint64_t *)(header + 72) != 2 ||
		    !slot_copy_matches(bio, bio->media->media_id, bs, end, end - table.blocks, table.blocks,
		    slot_backup_header(header, bs, table.blocks))) return 0;
	}
	uint32_t swapped = gpt_swap_ab_type_guids(ufs_buffer, num_entries, entry_size, target_slot);
	if (has_boot) {
		uint8_t *boot_a = gpt_find_entry(ufs_buffer, num_entries, entry_size, "boot_a");
		uint8_t *boot_b = gpt_find_entry(ufs_buffer, num_entries, entry_size, "boot_b");
		if (!boot_a || !boot_b) return 0;
		*(uint64_t *)(boot_a + 48) = target_slot == 'a' ? 0x006f000000000000ULL : 0x006a000000000000ULL;
		*(uint64_t *)(boot_b + 48) = target_slot == 'b' ? 0x006f000000000000ULL : 0x006a000000000000ULL;
	}

	uint32_t entries_crc = ufs_crc32(ufs_buffer, table.bytes);
	if (!table.verified || entries_crc != *(uint32_t *)(header + 88)) {
		if (!gpt_write_slot_entries(bio, header, table.blocks, entries_crc)) return 0;
		table.verified = table.header_shape;
	} else if (EFI_ERROR(bio->flush_blocks(bio)) || !slot_unit_current(bio, 1)) {
		return 0;
	}
	if (has_boot && slot_is_lun4(bio)) slot_publish(&table);
	print("slot: LUN %d Slot %s GPT synchronized (swapped=%d)\n",
	    (uint64_t)(has_boot ? 4 : 0), target_slot == 'a' ? "a" : "b", (uint64_t)swapped);
	return 1;
}

static int
slot_apply_active(char target_slot)
{
	if (target_slot != 'a' && target_slot != 'b') return 0;
	if (running_live || kernel_resources_held || firmware_fault || held_irq_masked) {
		slot_snapshot.valid = 0;
		return 0;
	}
	efi_block_io *boot = lun4_get_bio(), *data = lun_get_bio(0, "super");
	struct slot_table preflight;
	/* Reject an unusable second target before modifying the first GPT.
	 * gpt_apply_slot reads each table again into the shared scratch buffer. */
	int ok = boot != data && slot_is_lun4(boot) && slot_unit_current(boot, 1) &&
	    slot_unit_current(data, 1) && gpt_read_slot_table(data, &preflight, 1) && preflight.verified &&
	    gpt_apply_slot(boot, target_slot, 1) && gpt_apply_slot(data, target_slot, 0);
	if (!ok) slot_snapshot.valid = 0;
	return ok;
}

static void
slot_maintain_current(void)
{
	if (kernel_resources_held) {
		/* a kernel without a proven return may still own the storage controller (LC rules) */
		print("slot: loader GPT left as it is: kernel resources are held\n");
		return;
	}
	if (!loader_slot) return;
	if (!slot_snapshot.valid) {
		print("slot: loader GPT left as it is: slot snapshot unavailable\n");
		return;
	}
	char active = slot_active_from_attrs(slot_snapshot.attr[0], slot_snapshot.attr[1]);
	if (active != loader_slot) {
		/* Do not overwrite Android's active GPT slot (or a fallback state) without a Boot LUN switch. */
		print("slot: loader GPT left as it is: active slot is %s, not %s\n",
		    active == 'a' ? "a" : active == 'b' ? "b" : "unknown",
		    loader_slot == 'a' ? "a" : "b");
		return;
	}
	if (!slot_apply_active(loader_slot))
		print("slot: could not maintain loader GPT\n");
}
