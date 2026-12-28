/*
 * Directory enumeration with direct B-tree hash seek (included by apfs_lib.c).
 *
 * On hashed volumes (all iOS/macOS APFS volumes), directory records sort by
 * (parent_id, APFS_TYPE_DIR_REC, name_hash, strcmp(name)).  apfs_readdir_from()
 * seeks directly to the first record at or after start_hash so paginated
 * readdir() runs in O(N) total work instead of O(N^2) rescanning from record 0.
 */
#pragma once

int
apfs_readdir_from(struct apfs_vol *vol, uint64_t dir_id, uint32_t start_hash,
    apfs_dir_hashed_cb cb, void *ctx)
{
	struct apfs_cursor cur;
	struct apfs_rec rec;
	int error;

	if (vol->hashed_names && start_hash != 0) {
		struct seek_target t = {
			.obj_id = dir_id,
			.type = APFS_TYPE_DIR_REC,
			.with_nlh = true,
			.nlh = start_hash << APFS_J_DREC_HASH_SHIFT,
		};

		if (start_hash > (0xffffffffu >> APFS_J_DREC_HASH_SHIFT)) {
			return 0;
		}
		error = seek_to(&vol->tree, &t, &cur);
	} else {
		error = apfs_seek(&vol->tree, dir_id, APFS_TYPE_DIR_REC, &cur);
	}
	if (error) {
		return error;
	}
	for (;;) {
		char name[256];
		uint32_t name_len;
		uint32_t name_hash = 0;
		uint64_t file_id;
		uint8_t d_type;

		error = apfs_cursor_next(&cur, &rec);
		if (error == ENOENT) {
			return 0;
		}
		if (error) {
			return error;
		}
		if (rec.obj_id != dir_id || rec.type != APFS_TYPE_DIR_REC) {
			return 0;
		}
		/*
		 * iOS uses the hashed key: a word holding the name's length and a hash of it,
		 * then the name.  The plain key has a 16-bit length instead; both are handled
		 * so that a volume made elsewhere still reads.
		 */
		if (vol->hashed_names) {
			uint32_t nlh;

			if (rec.key_len < 12) {
				return EIO;
			}
			nlh = le32(rec.key + 8);
			name_hash = nlh >> APFS_J_DREC_HASH_SHIFT;
			if (name_hash < start_hash) {
				continue;
			}
			name_len = nlh & APFS_J_DREC_LEN_MASK;
			if (name_len == 0 || 12 + name_len > rec.key_len) {
				return EIO;
			}
			if (name_len > sizeof(name)) {
				return EIO;
			}
			memcpy(name, rec.key + 12, name_len);
		} else {
			if (rec.key_len < 10) {
				return EIO;
			}
			name_len = le16(rec.key + 8);
			if (name_len == 0 || 10 + name_len > rec.key_len) {
				return EIO;
			}
			if (name_len > sizeof(name)) {
				return EIO;
			}
			memcpy(name, rec.key + 10, name_len);
		}
		name_len--;                     /* the stored length counts the zero byte */
		name[name_len] = '\0';
		if (rec.val == NULL || rec.val_len < 18) {
			return EIO;
		}
		file_id = le64(rec.val);
		d_type = (uint8_t)(le16(rec.val + 16) & APFS_DREC_TYPE_MASK);
		error = cb(ctx, name, name_len, name_hash, file_id, d_type);
		if (error) {
			return error;
		}
	}
}

struct apfs_readdir_plain_ctx {
	apfs_dir_cb cb;
	void       *ctx;
};

static int
apfs_readdir_plain_cb(void *ctx, const char *name, size_t name_len,
    uint32_t name_hash, uint64_t file_id, uint8_t d_type)
{
	struct apfs_readdir_plain_ctx *pc = ctx;

	(void)name_hash;
	return pc->cb(pc->ctx, name, name_len, file_id, d_type);
}

int
apfs_readdir(struct apfs_vol *vol, uint64_t dir_id, apfs_dir_cb cb, void *ctx)
{
	struct apfs_readdir_plain_ctx pc = { .cb = cb, .ctx = ctx };

	return apfs_readdir_from(vol, dir_id, 0, apfs_readdir_plain_cb, &pc);
}
