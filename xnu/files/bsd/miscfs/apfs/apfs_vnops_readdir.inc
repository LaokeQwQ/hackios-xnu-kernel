/*
 * APFS directory enumeration with O(N) hash-cookie B-tree seek and native
 * VNODE_READDIR_EXTENDED / VNODE_READDIR_REQSEEKOFF / VNODE_READDIR_SEEKOFF32
 * support (included by apfs_vnops.c).
 *
 * Cookie layout (strictly monotonic, non-negative off_t):
 *   0                          : "."
 *   1                          : ".."
 *   63-bit mode (default):
 *     ((hash + 1) << 24) | sub : on-disk hashed record (22-bit hash, 24-bit
 *                                collision ordinal within that hash bucket)
 *     (1ULL << 24) + ord       : on-disk unhashed record (ordinal fallback)
 *     0x4000000000000000 + idx : synthetic directory slot am_synth[idx]
 *     0x7fffffffffffffff       : EOF
 *   31-bit mode (VNODE_READDIR_SEEKOFF32):
 *     ((hash + 1) << 8) | sub  : on-disk hashed record (22-bit hash, 8-bit sub)
 *     (1ULL << 8) + ord        : on-disk unhashed record
 *     0x70000000 + idx         : synthetic directory slot am_synth[idx]
 *     0x7fffffff               : EOF
 *
 * A 1-entry pending staging slot lets every emitted struct direntry carry the
 * exact cookie of the immediately following entry (or EOF) in d_seekoff, and
 * sets uio_offset to the exact cookie of the next unemitted entry.
 */
#pragma once

#define APFS_DIRSIZ(namlen) \
	((sizeof(struct dirent) - (MAXNAMLEN + 1)) + (((namlen) + 1 + 3) & ~3))

/* Matches XNU bsd/vfs/vfs_syscalls.c DIRENT64_LEN and native macOS APFS. */
#define APFS_DIRENT64_LEN(namlen) \
	((sizeof(struct direntry) + (namlen) - (MAXPATHLEN - 1) + 7) & ~7)

#define APFS_RD_COOKIE_DOT      0ULL
#define APFS_RD_COOKIE_DOTDOT   1ULL
#define APFS_RD_HASH_MAX        0x3fffffu

#define APFS_RD_64_HASH_SHIFT   24u
#define APFS_RD_64_SUB_MASK     0x00ffffffULL
#define APFS_RD_64_DISK_BASE    (1ULL << APFS_RD_64_HASH_SHIFT)
#define APFS_RD_64_SYNTH_BASE   0x4000000000000000ULL
#define APFS_RD_64_EOF          0x7fffffffffffffffULL

#define APFS_RD_32_HASH_SHIFT   8u
#define APFS_RD_32_SUB_MASK     0x000000ffULL
#define APFS_RD_32_DISK_BASE    (1ULL << APFS_RD_32_HASH_SHIFT)
#define APFS_RD_32_SYNTH_BASE   0x70000000ULL
#define APFS_RD_32_EOF          0x7fffffffULL

struct apfs_rd_ctx {
	struct apfs_mount *rd_am;       /* whose identifiers the entries carry (apfs_graft_ino) */
	struct uio *rd_uio;
	uint64_t    rd_start;           /* incoming resume cookie */
	uint64_t    rd_next;            /* next cookie to store in uio_offset */
	uint32_t    rd_start_hash;      /* starting 22-bit hash for hashed B-tree seek */
	uint32_t    rd_start_sub;       /* starting collision ordinal inside rd_start_hash */
	uint64_t    rd_start_ord;       /* starting ordinal for unhashed volumes */
	uint64_t    rd_cur_ord;         /* current ordinal for unhashed volumes */
	uint32_t    rd_cur_hash;        /* hash of previous disk entry visited */
	uint32_t    rd_cur_sub;         /* collision ordinal of current disk entry */
	int         rd_count;
	int         rd_error;
	bool        rd_extended;        /* VNODE_READDIR_EXTENDED: struct direntry */
	bool        rd_seek32;          /* VNODE_READDIR_SEEKOFF32: 31-bit cookies */
	bool        rd_hashed;          /* vol->hashed_names */
	bool        rd_have_hash;       /* at least one disk entry visited */
	bool        rd_full;            /* stopped because uio had no room for next entry */
	bool        rd_has_pending;     /* one staged entry awaiting its next_cookie */
	uint16_t    rd_pend_namelen;
	uint8_t     rd_pend_dtype;
	uint64_t    rd_pend_fileid;
	uint64_t    rd_pend_cookie;
	char        rd_pend_name[MAXNAMLEN + 1];
};

static inline uint32_t
apfs_rd_hash_shift(const struct apfs_rd_ctx *rc)
{
	return rc->rd_seek32 ? APFS_RD_32_HASH_SHIFT : APFS_RD_64_HASH_SHIFT;
}

static inline uint64_t
apfs_rd_sub_mask(const struct apfs_rd_ctx *rc)
{
	return rc->rd_seek32 ? APFS_RD_32_SUB_MASK : APFS_RD_64_SUB_MASK;
}

static inline uint64_t
apfs_rd_disk_base(const struct apfs_rd_ctx *rc)
{
	return rc->rd_seek32 ? APFS_RD_32_DISK_BASE : APFS_RD_64_DISK_BASE;
}

static inline uint64_t
apfs_rd_synth_base(const struct apfs_rd_ctx *rc)
{
	return rc->rd_seek32 ? APFS_RD_32_SYNTH_BASE : APFS_RD_64_SYNTH_BASE;
}

static inline uint64_t
apfs_rd_eof_cookie(const struct apfs_rd_ctx *rc)
{
	return rc->rd_seek32 ? APFS_RD_32_EOF : APFS_RD_64_EOF;
}

static inline uint64_t
apfs_rd_hash_cookie(const struct apfs_rd_ctx *rc, uint32_t hash, uint32_t sub)
{
	return (((uint64_t)hash + 1ULL) << apfs_rd_hash_shift(rc)) | (uint64_t)sub;
}

static inline uint16_t
apfs_rd_reclen(const struct apfs_rd_ctx *rc, size_t name_len)
{
	return rc->rd_extended
	    ? (uint16_t)APFS_DIRENT64_LEN(name_len)
	    : (uint16_t)APFS_DIRSIZ(name_len);
}

static int
apfs_rd_emit_pending(struct apfs_rd_ctx *rc, uint64_t next_cookie)
{
	uint16_t reclen;

	if (!rc->rd_has_pending) {
		return 0;
	}
	reclen = apfs_rd_reclen(rc, rc->rd_pend_namelen);
	if (uio_resid(rc->rd_uio) < (user_ssize_t)reclen) {
		rc->rd_full = true;
		rc->rd_next = rc->rd_pend_cookie;
		return EEXIST;
	}
	if (rc->rd_extended) {
		struct direntry de64;

		bzero(&de64, reclen);
		de64.d_ino = apfs_graft_ino(rc->rd_am, rc->rd_pend_fileid);
		de64.d_seekoff = next_cookie;
		de64.d_reclen = reclen;
		de64.d_namlen = rc->rd_pend_namelen;
		de64.d_type = rc->rd_pend_dtype;
		memcpy(de64.d_name, rc->rd_pend_name, rc->rd_pend_namelen);
		rc->rd_error = uiomove((caddr_t)&de64, reclen, rc->rd_uio);
	} else {
		struct dirent de;

		bzero(&de, reclen);
		de.d_fileno = (ino_t)apfs_graft_ino(rc->rd_am, rc->rd_pend_fileid);
		de.d_reclen = reclen;
		de.d_type = rc->rd_pend_dtype;
		de.d_namlen = (uint8_t)rc->rd_pend_namelen;
		memcpy(de.d_name, rc->rd_pend_name, rc->rd_pend_namelen);
		rc->rd_error = uiomove((caddr_t)&de, reclen, rc->rd_uio);
	}
	if (rc->rd_error != 0) {
		return EEXIST;
	}
	rc->rd_count++;
	rc->rd_next = next_cookie;
	rc->rd_has_pending = false;
	return 0;
}

static int
apfs_rd_push(struct apfs_rd_ctx *rc, const char *name, size_t name_len,
    uint64_t file_id, uint8_t d_type, uint64_t cookie)
{
	uint16_t reclen;
	int error;

	if (name_len > MAXNAMLEN) {
		return 0;               /* cannot be named through this interface; skip it */
	}
	error = apfs_rd_emit_pending(rc, cookie);
	if (error != 0) {
		return error;
	}
	reclen = apfs_rd_reclen(rc, name_len);
	if (uio_resid(rc->rd_uio) < (user_ssize_t)reclen) {
		rc->rd_full = true;
		rc->rd_next = cookie;
		return EEXIST;          /* stop immediately without reading another B-tree record */
	}
	memcpy(rc->rd_pend_name, name, name_len);
	rc->rd_pend_name[name_len] = '\0';
	rc->rd_pend_namelen = (uint16_t)name_len;
	rc->rd_pend_dtype = d_type;
	rc->rd_pend_fileid = file_id;
	rc->rd_pend_cookie = cookie;
	rc->rd_has_pending = true;
	return 0;
}

static int
apfs_readdir_cb(void *ctx, const char *name, size_t name_len, uint32_t name_hash,
    uint64_t file_id, uint8_t d_type)
{
	struct apfs_rd_ctx *rc = ctx;
	uint64_t cookie;

	if (rc->rd_hashed) {
		if (!rc->rd_have_hash || name_hash != rc->rd_cur_hash) {
			rc->rd_have_hash = true;
			rc->rd_cur_hash = name_hash;
			rc->rd_cur_sub = 0;
		} else {
			rc->rd_cur_sub++;
		}
		if (name_hash < rc->rd_start_hash) {
			return 0;
		}
		if (name_hash == rc->rd_start_hash && rc->rd_cur_sub < rc->rd_start_sub) {
			return 0;
		}
		if (rc->rd_cur_sub > apfs_rd_sub_mask(rc)) {
			rc->rd_error = EOVERFLOW;
			return EEXIST;
		}
		cookie = apfs_rd_hash_cookie(rc, name_hash, rc->rd_cur_sub);
	} else {
		uint64_t ord = rc->rd_cur_ord++;
		uint64_t max_ord = apfs_rd_synth_base(rc) - apfs_rd_disk_base(rc);

		if (ord < rc->rd_start_ord) {
			return 0;
		}
		if (ord >= max_ord) {
			rc->rd_error = EOVERFLOW;
			return EEXIST;
		}
		cookie = apfs_rd_disk_base(rc) + ord;
	}
	return apfs_rd_push(rc, name, name_len, file_id, d_type, cookie);
}

static int
apfs_vnop_readdir(struct vnop_readdir_args *ap)
{
	vnode_t vp = ap->a_vp;
	struct apfs_mount *am = APFS_VP_MOUNT(vp);
	struct apfs_node *an = APFS_VP(vp);
	struct apfs_rd_ctx rc;
	off_t start_off;
	uint64_t disk_base, synth_base, eof_cookie;
	uint32_t synth_start = 0;
	bool skip_disk = false;
	int error = 0;

	if ((ap->a_flags & VNODE_READDIR_REQSEEKOFF) != 0 &&
	    (ap->a_flags & VNODE_READDIR_EXTENDED) == 0) {
		return EINVAL;
	}
	if (!vnode_isdir(vp)) {
		return ENOTDIR;
	}
	start_off = uio_offset(ap->a_uio);
	if (start_off < 0) {
		return EINVAL;
	}

	bzero(&rc, sizeof(rc));
	rc.rd_am = am;
	rc.rd_uio = ap->a_uio;
	rc.rd_start = (uint64_t)start_off;
	rc.rd_next = rc.rd_start;
	rc.rd_extended = (ap->a_flags & VNODE_READDIR_EXTENDED) != 0;
	rc.rd_seek32 = (ap->a_flags & VNODE_READDIR_SEEKOFF32) != 0;
	rc.rd_hashed = am->am_vol.hashed_names;

	disk_base = apfs_rd_disk_base(&rc);
	synth_base = apfs_rd_synth_base(&rc);
	eof_cookie = apfs_rd_eof_cookie(&rc);

	if (rc.rd_start >= eof_cookie) {
		if (ap->a_eofflag != NULL) {
			*ap->a_eofflag = 1;
		}
		if (ap->a_numdirent != NULL) {
			*ap->a_numdirent = 0;
		}
		return 0;
	}

	/* Decode resume cursor across ".", "..", on-disk B-tree, and synthetic entries. */
	if (rc.rd_start >= synth_base) {
		uint64_t sidx = rc.rd_start - synth_base;

		skip_disk = true;
		synth_start = (sidx > APFS_SYNTH_MAX) ? APFS_SYNTH_MAX : (uint32_t)sidx;
	} else if (rc.rd_start >= disk_base) {
		if (rc.rd_hashed) {
			uint64_t raw_hash = (rc.rd_start >> apfs_rd_hash_shift(&rc)) - 1ULL;

			if (raw_hash > APFS_RD_HASH_MAX) {
				skip_disk = true;
			} else {
				rc.rd_start_hash = (uint32_t)raw_hash;
				rc.rd_start_sub = (uint32_t)(rc.rd_start & apfs_rd_sub_mask(&rc));
			}
		} else {
			rc.rd_start_ord = rc.rd_start - disk_base;
		}
	}

	if (rc.rd_start <= APFS_RD_COOKIE_DOT) {
		error = apfs_rd_push(&rc, ".", 1, an->an_id, DT_DIR, APFS_RD_COOKIE_DOT);
	}
	if (error == 0 && rc.rd_start <= APFS_RD_COOKIE_DOTDOT) {
		error = apfs_rd_push(&rc, "..", 2, an->an_parent, DT_DIR, APFS_RD_COOKIE_DOTDOT);
	}
	if (error == 0) {
		uint32_t i;

		apfs_lock_shared(am);
		if (!skip_disk && an->an_id < APFS_SYNTH_BASE) {
			error = apfs_readdir_from(&am->am_vol, an->an_id, rc.rd_start_hash,
			    apfs_readdir_cb, &rc);
		}
		for (i = synth_start; error == 0 && i < am->am_nsynth; i++) {
			if (am->am_synth[i].parent == an->an_id) {
				error = apfs_rd_push(&rc, am->am_synth[i].name,
				    strlen(am->am_synth[i].name), am->am_synth[i].id, DT_DIR,
				    synth_base + (uint64_t)i);
			}
		}
		apfs_unlock_shared(am);
	}
	if (error == 0) {
		error = apfs_rd_emit_pending(&rc, eof_cookie);
	}
	if (error == EEXIST) {
		error = 0;              /* we stopped it ourselves */
	}
	if (rc.rd_error != 0) {
		return rc.rd_error;
	}
	if (error != 0) {
		return error;
	}
	if (rc.rd_count > 0) {
		uio_setoffset(ap->a_uio, (off_t)rc.rd_next);
	} else if (!rc.rd_full) {
		uio_setoffset(ap->a_uio, (off_t)eof_cookie);
	}
	if (ap->a_eofflag != NULL) {
		*ap->a_eofflag = rc.rd_full ? 0 : 1;
	}
	if (ap->a_numdirent != NULL) {
		*ap->a_numdirent = rc.rd_count;
	}
	return 0;
}
