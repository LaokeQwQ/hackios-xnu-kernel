#ifndef _ANNIBALE_ADSP_APPS_STD_PERSIST_INC_
#define _ANNIBALE_ADSP_APPS_STD_PERSIST_INC_

/*
 * Read-only ext4 UFS "persist" partition reader + virtual sensor registry VFS + RAM overlay
 * for ADSP FastRPC apps_std fallback. Never writes to UFS persist.
 */

#ifndef ADSP_APPS_STD_PERSIST_HOST_TEST
extern int annibale_ufs_part_read(const char *part_name, uint64_t offset, void *buf, uint64_t len);
#endif

enum {
	ADSP_EXT4_SB_OFF              = 1024u,
	ADSP_EXT4_SB_SIZE             = 1024u,
	ADSP_EXT4_MAGIC               = 0xEF53u,
	ADSP_EXT4_ROOT_INO            = 2u,
	ADSP_EXT4_EXTENTS_FL          = 0x00080000u,
	ADSP_EXT4_EXT_MAGIC           = 0xF30Au,
	ADSP_EXT4_INCOMPAT_64BIT      = 0x0080u,
	ADSP_EXT4_MAX_BLK_SIZE        = 4096u,
	ADSP_EXT4_CACHE_SLOTS         = 8u,
	ADSP_EXT4_MAX_PATH_DEPTH      = 16u,
	ADSP_EXT4_MAX_EXT_DEPTH       = 5u,
	ADSP_PERSIST_MODE_REG         = 0100644u,
	ADSP_PERSIST_MODE_DIR         = 0040755u,
	ADSP_PERSIST_MAX_JSON         = 192u,
	ADSP_PERSIST_JSON_LST_CAP     = 12288u,
	ADSP_PERSIST_MAX_OVERLAY      = 64u,
	ADSP_PERSIST_MAX_VIRT_DIRS    = 16u,
	ADSP_PERSIST_OVERLAY_MAX_FILE = 256u * 1024u,
};
#define ADSP_PERSIST_DEFAULT_MTIME 1230768000LL

struct adsp_ext4_stat { uint32_t ino; uint64_t size; int64_t mtime; bool is_dir, is_reg; };
struct adsp_ext4_dirent { uint32_t ino; uint8_t file_type; char name[256]; };
struct adsp_ext4_dir_cursor { uint32_t dir_ino; uint64_t dir_size, byte_off; };
struct adsp_ext4_cache_slot { bool valid; uint64_t pblock, lru; uint8_t data[ADSP_EXT4_MAX_BLK_SIZE]; };

struct adsp_ext4_fs {
	bool                        mounted;
	uint32_t                    block_size, inodes_count, blocks_per_group, inodes_per_group, group_count;
	uint64_t                    blocks_count, cache_seq;
	uint16_t                    inode_size, desc_size;
	struct adsp_ext4_cache_slot cache[ADSP_EXT4_CACHE_SLOTS];
	uint8_t                     blk_buf[ADSP_EXT4_MAX_BLK_SIZE], ext_buf[ADSP_EXT4_MAX_BLK_SIZE];
	uint8_t                     ind_buf[ADSP_EXT4_MAX_BLK_SIZE], dind_buf[ADSP_EXT4_MAX_BLK_SIZE];
};

struct adsp_persist_json_ent { char name[64]; int64_t mtime; uint64_t size; };
struct adsp_persist_overlay {
	bool used, deleted; char path[APPS_STD_PATH_MAX];
	uint8_t *data; uint32_t len, cap; int64_t mtime; uint64_t access_seq;
};
struct adsp_persist_vfs {
	bool                         ready, logged;
	struct adsp_ext4_fs          ext4;
	uint32_t                     persist_reg_files, json_count, json_lst_len, virt_dir_count;
	struct adsp_persist_json_ent json_entries[ADSP_PERSIST_MAX_JSON];
	char                         json_lst[ADSP_PERSIST_JSON_LST_CAP];
	uint64_t                     overlay_seq;
	struct adsp_persist_overlay  overlays[ADSP_PERSIST_MAX_OVERLAY];
	char                         virt_dirs[ADSP_PERSIST_MAX_VIRT_DIRS][APPS_STD_PATH_MAX];
};

static struct adsp_persist_vfs adsp_persist_state;
static const char adsp_persist_virt_cfg[] =
    "version=7\nfile=input=json.lst\nfile=output=/mnt/vendor/persist/sensors/registry/registry\n";
static const char adsp_persist_empty_json[] = "{}\n";

static inline uint16_t adsp_ext4_le16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static inline uint32_t adsp_ext4_le32(const uint8_t *p) {
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static inline bool adsp_ext4_read_raw(uint64_t off, void *buf, uint64_t len) {
	return len == 0ULL || annibale_ufs_part_read("persist", off, buf, len) == 0;
}

static bool adsp_ext4_read_pblock_cached(struct adsp_ext4_fs *fs, uint64_t pblock, uint8_t *dst) {
	uint32_t victim = 0u;
	uint64_t best_lru = UINT64_MAX;
	if (pblock >= fs->blocks_count) return false;
	for (uint32_t i = 0u; i < ADSP_EXT4_CACHE_SLOTS; i++) {
		if (fs->cache[i].valid && fs->cache[i].pblock == pblock) {
			fs->cache[i].lru = ++fs->cache_seq;
			memcpy(dst, fs->cache[i].data, fs->block_size);
			return true;
		}
		if (!fs->cache[i].valid) { victim = i; best_lru = 0ULL; }
		else if (best_lru && fs->cache[i].lru < best_lru) { best_lru = fs->cache[i].lru; victim = i; }
	}
	if (!adsp_ext4_read_raw(pblock * (uint64_t)fs->block_size, fs->cache[victim].data, fs->block_size)) return false;
	fs->cache[victim].valid = true; fs->cache[victim].pblock = pblock; fs->cache[victim].lru = ++fs->cache_seq;
	memcpy(dst, fs->cache[victim].data, fs->block_size);
	return true;
}

static bool adsp_ext4_mount(struct adsp_ext4_fs *fs) {
	uint8_t sb[ADSP_EXT4_SB_SIZE];
	memset(fs, 0, sizeof(*fs));
	if (!adsp_ext4_read_raw(ADSP_EXT4_SB_OFF, sb, sizeof(sb))) return false;
	if (adsp_ext4_le16(sb + 0x38u) != ADSP_EXT4_MAGIC) return false;
	uint32_t log_blk = adsp_ext4_le32(sb + 0x18u);
	if (log_blk > 2u) return false;
	uint32_t blk_sz = 1024u << log_blk, inodes = adsp_ext4_le32(sb + 0x00u);
	uint32_t bpg = adsp_ext4_le32(sb + 0x20u), ipg = adsp_ext4_le32(sb + 0x28u);
	uint16_t isz = adsp_ext4_le32(sb + 0x4Cu) >= 1u ? adsp_ext4_le16(sb + 0x58u) : 128u, dsz = 32u;
	uint64_t blocks = adsp_ext4_le32(sb + 0x04u);
	if (adsp_ext4_le32(sb + 0x60u) & ADSP_EXT4_INCOMPAT_64BIT) {
		uint16_t d = adsp_ext4_le16(sb + 0xFEu);
		if (d >= 32u && d <= 64u) dsz = d;
		blocks |= ((uint64_t)adsp_ext4_le32(sb + 0x150u) << 32);
	}
	if (inodes < 2u || blocks < 2ULL || !bpg || !ipg || isz < 128u || isz > 1024u || (isz & 3u)) return false;
	uint64_t ng = (blocks + bpg - 1ULL) / bpg;
	if (!ng || ng > 65536ULL) return false;
	fs->mounted = true; fs->block_size = blk_sz; fs->inodes_count = inodes; fs->blocks_count = blocks;
	fs->blocks_per_group = bpg; fs->inodes_per_group = ipg; fs->inode_size = isz; fs->desc_size = dsz;
	fs->group_count = (uint32_t)ng;
	return true;
}

static bool adsp_ext4_read_inode_raw(struct adsp_ext4_fs *fs, uint32_t ino, uint8_t raw[128]) {
	if (!fs->mounted || !ino || ino > fs->inodes_count) return false;
	uint32_t grp = (ino - 1u) / fs->inodes_per_group, idx = (ino - 1u) % fs->inodes_per_group;
	if (grp >= fs->group_count) return false;
	uint64_t gdt_off = (fs->block_size == 1024u ? 2048ULL : fs->block_size) + (uint64_t)grp * fs->desc_size;
	uint8_t gd[64] = {0};
	if (!adsp_ext4_read_raw(gdt_off, gd, fs->desc_size)) return false;
	uint64_t itab = adsp_ext4_le32(gd + 0x08u);
	if (fs->desc_size >= 64u) itab |= ((uint64_t)adsp_ext4_le32(gd + 0x28u) << 32);
	if (!itab || itab >= fs->blocks_count) return false;
	return adsp_ext4_read_raw(itab * fs->block_size + (uint64_t)idx * fs->inode_size, raw, 128u);
}

static void adsp_ext4_decode_stat(uint32_t ino, const uint8_t raw[128], struct adsp_ext4_stat *st) {
	uint16_t m = adsp_ext4_le16(raw);
	uint32_t hi = ((m & 0xF000u) == 0x8000u) ? adsp_ext4_le32(raw + 0x6Cu) : 0u;
	st->ino = ino; st->size = ((uint64_t)hi << 32) | adsp_ext4_le32(raw + 0x04u);
	st->mtime = (int64_t)(int32_t)adsp_ext4_le32(raw + 0x10u);
	st->is_dir = ((m & 0xF000u) == 0x4000u); st->is_reg = ((m & 0xF000u) == 0x8000u);
}

static bool adsp_ext4_map_extent(struct adsp_ext4_fs *fs, const uint8_t raw[128], uint32_t lblock,
    uint64_t *pblock_out, bool *hole_out) {
	const uint8_t *node = raw + 0x28u;
	uint32_t cap = 60u;
	uint16_t prev = 0xFFFFu;
	*pblock_out = 0ULL; *hole_out = true;
	for (unsigned step = 0u; step <= ADSP_EXT4_MAX_EXT_DEPTH; step++) {
		uint16_t mag = adsp_ext4_le16(node), ent = adsp_ext4_le16(node + 2u), dep = adsp_ext4_le16(node + 6u);
		if (mag != ADSP_EXT4_EXT_MAGIC || dep > ADSP_EXT4_MAX_EXT_DEPTH || (uint32_t)ent > (cap - 12u) / 12u) return false;
		if (prev != 0xFFFFu && dep != prev - 1u) return false;
		prev = dep;
		if (dep == 0u) {
			for (uint16_t i = 0u; i < ent; i++) {
				const uint8_t *e = node + 12u + (size_t)i * 12u;
				uint32_t eb = adsp_ext4_le32(e), er = adsp_ext4_le16(e + 4u);
				bool unwr = (er > 32768u);
				uint32_t el = unwr ? (er - 32768u) : er;
				if (el && lblock >= eb && lblock - eb < el) {
					if (unwr) { *hole_out = true; return true; }
					uint64_t pb = (((uint64_t)adsp_ext4_le16(e + 6u) << 32) | adsp_ext4_le32(e + 8u)) + (lblock - eb);
					if (pb >= fs->blocks_count) return false;
					*pblock_out = pb; *hole_out = false; return true;
				}
			}
			return true;
		}
		int m = -1;
		for (uint16_t i = 0u; i < ent; i++) {
			if (adsp_ext4_le32(node + 12u + (size_t)i * 12u) <= lblock) m = (int)i;
			else break;
		}
		if (m < 0) return true;
		const uint8_t *ix = node + 12u + (size_t)m * 12u;
		uint64_t leaf = ((uint64_t)adsp_ext4_le16(ix + 8u) << 32) | adsp_ext4_le32(ix + 4u);
		if (!leaf || leaf >= fs->blocks_count || !adsp_ext4_read_raw(leaf * fs->block_size, fs->ext_buf, fs->block_size)) return false;
		node = fs->ext_buf; cap = fs->block_size;
	}
	return false;
}

static bool adsp_ext4_map_legacy(struct adsp_ext4_fs *fs, const uint8_t raw[128], uint32_t lblock,
    uint64_t *pblock_out, bool *hole_out) {
	uint32_t ptrs = fs->block_size / 4u, pb32 = 0u;
	*pblock_out = 0ULL; *hole_out = true;
	if (lblock < 12u) {
		pb32 = adsp_ext4_le32(raw + 0x28u + (size_t)lblock * 4u);
	} else if (lblock < 12u + ptrs) {
		uint32_t ind = adsp_ext4_le32(raw + 0x28u + 48u);
		if (!ind) return true;
		if ((uint64_t)ind >= fs->blocks_count || !adsp_ext4_read_raw((uint64_t)ind * fs->block_size, fs->ind_buf, fs->block_size)) return false;
		pb32 = adsp_ext4_le32(fs->ind_buf + (size_t)(lblock - 12u) * 4u);
	} else {
		uint64_t rem = (uint64_t)lblock - 12ULL - ptrs;
		if (rem >= (uint64_t)ptrs * ptrs) return false;
		uint32_t dind = adsp_ext4_le32(raw + 0x28u + 52u);
		if (!dind) return true;
		if ((uint64_t)dind >= fs->blocks_count || !adsp_ext4_read_raw((uint64_t)dind * fs->block_size, fs->dind_buf, fs->block_size)) return false;
		uint32_t ind = adsp_ext4_le32(fs->dind_buf + (size_t)(rem / ptrs) * 4u);
		if (!ind) return true;
		if ((uint64_t)ind >= fs->blocks_count || !adsp_ext4_read_raw((uint64_t)ind * fs->block_size, fs->ind_buf, fs->block_size)) return false;
		pb32 = adsp_ext4_le32(fs->ind_buf + (size_t)(rem % ptrs) * 4u);
	}
	if (!pb32) return true;
	if ((uint64_t)pb32 >= fs->blocks_count) return false;
	*pblock_out = pb32; *hole_out = false;
	return true;
}

static bool adsp_ext4_read_lblock(struct adsp_ext4_fs *fs, const uint8_t raw[128], uint32_t lblock, uint8_t *dst) {
	uint64_t pb = 0ULL;
	bool hole = true;
	bool ok = (adsp_ext4_le32(raw + 0x20u) & ADSP_EXT4_EXTENTS_FL) ?
	    adsp_ext4_map_extent(fs, raw, lblock, &pb, &hole) : adsp_ext4_map_legacy(fs, raw, lblock, &pb, &hole);
	if (!ok) return false;
	if (hole) { memset(dst, 0, fs->block_size); return true; }
	return adsp_ext4_read_pblock_cached(fs, pb, dst);
}

static int adsp_ext4_read_file(struct adsp_ext4_fs *fs, uint32_t ino, uint64_t off, uint8_t *dst, size_t len, size_t *out) {
	uint8_t raw[128];
	struct adsp_ext4_stat st;
	size_t done = 0u;
	if (out) *out = 0u;
	if (!fs->mounted || !dst || !adsp_ext4_read_inode_raw(fs, ino, raw)) return EIO;
	adsp_ext4_decode_stat(ino, raw, &st);
	if (off >= st.size || !len) return 0;
	uint64_t want = (st.size - off < len) ? (st.size - off) : len;
	while (done < (size_t)want) {
		uint64_t cur = off + done, lb = cur / fs->block_size;
		uint32_t ib = (uint32_t)(cur % fs->block_size);
		size_t take = fs->block_size - ib;
		if (lb > 0xFFFFFFFFULL) return EIO;
		if (take > (size_t)want - done) take = (size_t)want - done;
		if (!adsp_ext4_read_lblock(fs, raw, (uint32_t)lb, fs->blk_buf)) return EIO;
		memcpy(dst + done, fs->blk_buf + ib, take);
		done += take;
	}
	if (out) *out = done;
	return 0;
}

static int adsp_ext4_readdir(struct adsp_ext4_fs *fs, struct adsp_ext4_dir_cursor *cur, struct adsp_ext4_dirent *ent, bool *eof) {
	uint8_t raw[128];
	*eof = true;
	if (!fs->mounted || cur->byte_off >= cur->dir_size) return 0;
	if (!adsp_ext4_read_inode_raw(fs, cur->dir_ino, raw)) return EIO;
	while (cur->byte_off < cur->dir_size) {
		uint64_t lb = cur->byte_off / fs->block_size;
		uint32_t ib = (uint32_t)(cur->byte_off % fs->block_size), rem = fs->block_size - ib;
		if (lb > 0xFFFFFFFFULL) return EIO;
		if (rem < 8u) { cur->byte_off += rem; continue; }
		if (!adsp_ext4_read_lblock(fs, raw, (uint32_t)lb, fs->blk_buf)) return EIO;
		const uint8_t *p = fs->blk_buf + ib;
		uint32_t eino = adsp_ext4_le32(p);
		uint16_t rlen = adsp_ext4_le16(p + 4u);
		uint8_t nlen = p[6];
		if (rlen < 8u || (rlen & 3u) || rlen > rem) return EIO;
		cur->byte_off += rlen;
		if (eino && nlen && (uint32_t)nlen <= (uint32_t)rlen - 8u) {
			size_t n = nlen < sizeof(ent->name) - 1u ? nlen : sizeof(ent->name) - 1u;
			ent->ino = eino; ent->file_type = p[7];
			memcpy(ent->name, p + 8u, n); ent->name[n] = '\0';
			*eof = false;
			return 0;
		}
	}
	return 0;
}

static bool adsp_ext4_lookup(struct adsp_ext4_fs *fs, const char *path, struct adsp_ext4_stat *st_out) {
	uint8_t raw[128];
	struct adsp_ext4_stat cst;
	uint32_t cino = ADSP_EXT4_ROOT_INO;
	unsigned depth = 0u;
	if (!fs->mounted || !path || !adsp_ext4_read_inode_raw(fs, cino, raw)) return false;
	adsp_ext4_decode_stat(cino, raw, &cst);
	for (const char *p = path; *p != '\0';) {
		char comp[256]; size_t clen = 0u;
		while (*p == '/') p++;
		if (*p == '\0') break;
		if (++depth > ADSP_EXT4_MAX_PATH_DEPTH || !cst.is_dir) return false;
		while (*p != '\0' && *p != '/') { if (clen + 1u >= sizeof(comp)) return false; comp[clen++] = *p++; }
		comp[clen] = '\0';
		if (clen == 1u && comp[0] == '.') continue;
		struct adsp_ext4_dir_cursor dcur = { cino, cst.size, 0ULL };
		struct adsp_ext4_dirent ent;
		bool eof = false, found = false;
		while (adsp_ext4_readdir(fs, &dcur, &ent, &eof) == 0 && !eof) {
			if (strcmp(ent.name, comp) == 0) { cino = ent.ino; found = true; break; }
		}
		if (!found || !adsp_ext4_read_inode_raw(fs, cino, raw)) return false;
		adsp_ext4_decode_stat(cino, raw, &cst);
	}
	*st_out = cst;
	return true;
}

static bool adsp_persist_ends_with(const char *s, const char *suf) {
	size_t sl = strlen(s), fl = strlen(suf);
	return sl >= fl && strcmp(s + (sl - fl), suf) == 0;
}

static const char *adsp_persist_find_substr(const char *hay, const char *needle) {
	size_t nl = strlen(needle);
	if (!nl) return hay;
	for (const char *p = hay; *p != '\0'; p++) if (*p == needle[0] && strncmp(p, needle, nl) == 0) return p;
	return NULL;
}

static void adsp_persist_norm_path(const char *in, char *out, size_t cap) {
	const char *sp[24]; size_t sl[24], depth = 0u, w = 0u;
	if (!cap) return;
	if (!in || !in[0]) { out[0] = '\0'; return; }
	for (const char *p = in; *p != '\0';) {
		while (*p == '/') p++;
		if (*p == '\0') break;
		const char *s = p;
		while (*p != '\0' && *p != '/') p++;
		size_t n = (size_t)(p - s);
		if (n == 1u && s[0] == '.') continue;
		if (n == 2u && s[0] == '.' && s[1] == '.') { if (depth) depth--; continue; }
		if (n == 8u && memcmp(s, "registry", 8u) == 0 && depth >= 2u &&
		    sl[depth - 1u] == 8u && memcmp(sp[depth - 1u], "registry", 8u) == 0 &&
		    sl[depth - 2u] == 8u && memcmp(sp[depth - 2u], "registry", 8u) == 0) continue;
		if (depth < 24u) { sp[depth] = s; sl[depth] = n; depth++; }
	}
	if (in[0] == '/' && w + 1u < cap) out[w++] = '/';
	for (size_t i = 0u; i < depth; i++) {
		if (i && w + 1u < cap) out[w++] = '/';
		for (size_t j = 0u; j < sl[i] && w + 1u < cap; j++) out[w++] = sp[i][j];
	}
	out[w] = '\0';
}

static const char *adsp_persist_rel(const char *norm) {
	static const char pfx[] = "/private/var/annibale/persist";
	size_t pl = sizeof(pfx) - 1u;
	if (strcmp(norm, pfx) == 0) return "";
	return (strncmp(norm, pfx, pl) == 0 && norm[pl] == '/') ? (norm + pl + 1u) : NULL;
}

/* Classify virtual RO paths under /private/var/annibale/{vendor,odm}/: 1=cfg 2=json.lst 3=dir 4=json */
static int adsp_persist_virt_kind(const char *norm, const char **json_out) {
	static const char *const v_root[] = { "/private/var/annibale/vendor", "/private/var/annibale/odm" };
	if (json_out) *json_out = NULL;
	for (unsigned i = 0u; i < 2u; i++) {
		size_t pl = strlen(v_root[i]);
		if (strncmp(norm, v_root[i], pl) != 0) continue;
		const char *sub = norm + pl;
		if (sub[0] == '\0' || strcmp(sub, "/etc") == 0 || strcmp(sub, "/etc/sensors") == 0 ||
		    strcmp(sub, "/etc/sensors/config") == 0) return 3;
		if (strcmp(sub, "/etc/sensors/sns_reg_config") == 0 ||
		    strcmp(sub, "/etc/sensors/config/sns_reg_config") == 0) return 1;
		if (strcmp(sub, "/etc/sensors/config/json.lst") == 0 ||
		    strcmp(sub, "/etc/sensors/json.lst") == 0) return 2;
		if (strncmp(sub, "/etc/sensors/config/", 20u) == 0 && strchr(sub + 20u, '/') == NULL &&
		    adsp_persist_ends_with(sub + 20u, ".json")) {
			if (json_out) *json_out = sub + 20u;
			return 4;
		}
	}
	return 0;
}

static int adsp_persist_find_json(const struct adsp_persist_vfs *vfs, const char *name) {
	for (uint32_t i = 0u; i < vfs->json_count; i++) if (strcmp(vfs->json_entries[i].name, name) == 0) return (int)i;
	return -1;
}

static void adsp_persist_add_json_stem(struct adsp_persist_vfs *vfs, const char *base, int64_t mtime, uint64_t size) {
	if (vfs->json_count >= ADSP_PERSIST_MAX_JSON || !base || !base[0]) return;
	const char *dj = adsp_persist_find_substr(base, ".json");
	if (!dj) return;
	size_t nlen = (size_t)(dj - base) + 5u;
	if (nlen >= sizeof(vfs->json_entries[0].name)) return;
	char jname[64];
	memcpy(jname, base, nlen); jname[nlen] = '\0';
	if (adsp_persist_find_json(vfs, jname) >= 0) return;
	(void)strlcpy(vfs->json_entries[vfs->json_count].name, jname, sizeof(vfs->json_entries[0].name));
	vfs->json_entries[vfs->json_count].mtime = mtime ? mtime : ADSP_PERSIST_DEFAULT_MTIME;
	vfs->json_entries[vfs->json_count].size = size ? size : (uint64_t)(sizeof(adsp_persist_empty_json) - 1u);
	vfs->json_count++;
	if ((size_t)vfs->json_lst_len + nlen + 2u <= sizeof(vfs->json_lst)) {
		memcpy(vfs->json_lst + vfs->json_lst_len, jname, nlen);
		vfs->json_lst_len += (uint32_t)nlen;
		vfs->json_lst[vfs->json_lst_len++] = '\n';
		vfs->json_lst[vfs->json_lst_len] = '\0';
	}
}

static uint64_t adsp_persist_parse_u64(const char *s, bool *ok) {
	uint64_t v = 0ULL; bool any = false; *ok = false;
	if (!s) return 0ULL;
	while (*s == ' ' || *s == '\t') s++;
	while (*s >= '0' && *s <= '9') {
		uint64_t d = (uint64_t)(*s++ - '0');
		if (v > (UINT64_MAX - d) / 10ULL) return 0ULL;
		v = v * 10ULL + d; any = true;
	}
	*ok = any; return v;
}

static void adsp_persist_parse_csv_line(struct adsp_persist_vfs *vfs, char *line) {
	while (*line == ' ' || *line == '\t') line++;
	if (!*line || *line == '#') return;
	int64_t mtime = 0; uint64_t fsz = 0ULL;
	char *c1 = strchr(line, ',');
	if (c1) {
		*c1++ = '\0';
		char *c2 = strchr(c1, ',');
		if (c2) *c2++ = '\0';
		bool ok1 = false, ok2 = false;
		uint64_t v1 = adsp_persist_parse_u64(c1, &ok1), v2 = c2 ? adsp_persist_parse_u64(c2, &ok2) : 0ULL;
		if (ok1) { if (v1 >= 1000000000ULL) mtime = (int64_t)v1; else if (v1) fsz = v1; }
		if (ok2) { if (v2 >= 1000000000ULL) mtime = (int64_t)v2; else if (v2 && !fsz) fsz = v2; }
	}
	char *slash = strrchr(line, '/');
	adsp_persist_add_json_stem(vfs, slash ? (slash + 1) : line, mtime, fsz);
}

static void adsp_persist_index(struct adsp_persist_vfs *vfs) {
	struct adsp_ext4_stat st;
	if (adsp_ext4_lookup(&vfs->ext4, "sensors/registry/parsed_file_list.csv", &st) && st.is_reg) {
		uint8_t chunk[512]; char line[160]; size_t lpos = 0u;
		uint64_t off = 0ULL, limit = st.size > 65536ULL ? 65536ULL : st.size;
		while (off < limit) {
			size_t got = 0u, ask = (limit - off < sizeof(chunk)) ? (size_t)(limit - off) : sizeof(chunk);
			if (adsp_ext4_read_file(&vfs->ext4, st.ino, off, chunk, ask, &got) != 0 || !got) break;
			off += got;
			for (size_t i = 0u; i < got; i++) {
				char c = (char)chunk[i];
				if (c == '\r' || c == '\n') {
					if (lpos) { line[lpos] = '\0'; adsp_persist_parse_csv_line(vfs, line); lpos = 0u; }
				} else if (lpos + 1u < sizeof(line)) line[lpos++] = c;
			}
		}
		if (lpos) { line[lpos] = '\0'; adsp_persist_parse_csv_line(vfs, line); }
	}
	if (adsp_ext4_lookup(&vfs->ext4, "sensors/registry/registry", &st) && st.is_dir) {
		struct adsp_ext4_dir_cursor cur = { st.ino, st.size, 0ULL };
		struct adsp_ext4_dirent ent;
		bool eof = false, fb = (vfs->json_count == 0u);
		while (adsp_ext4_readdir(&vfs->ext4, &cur, &ent, &eof) == 0 && !eof) {
			if (strcmp(ent.name, ".") == 0 || strcmp(ent.name, "..") == 0) continue;
			vfs->persist_reg_files++;
			if (fb) adsp_persist_add_json_stem(vfs, ent.name, ADSP_PERSIST_DEFAULT_MTIME, 0ULL);
		}
	}
	vfs->ready = (vfs->persist_reg_files > 0u || vfs->json_count > 0u);
}

static void adsp_persist_overlay_free(struct adsp_persist_overlay *ov) {
	if (ov->data && ov->cap) kfree_data(ov->data, ov->cap);
	memset(ov, 0, sizeof(*ov));
}

static int adsp_persist_overlay_find(const struct adsp_persist_vfs *vfs, const char *norm) {
	for (uint32_t i = 0u; i < ADSP_PERSIST_MAX_OVERLAY; i++)
		if (vfs->overlays[i].used && strcmp(vfs->overlays[i].path, norm) == 0) return (int)i;
	return -1;
}

static int adsp_persist_overlay_alloc(struct adsp_persist_vfs *vfs, const char *norm) {
	int idx = adsp_persist_overlay_find(vfs, norm);
	if (idx >= 0) { vfs->overlays[idx].access_seq = ++vfs->overlay_seq; return idx; }
	for (uint32_t i = 0u; i < ADSP_PERSIST_MAX_OVERLAY; i++) if (!vfs->overlays[i].used) { idx = (int)i; break; }
	for (unsigned pass = 0u; pass < 2u && idx < 0; pass++) {
		uint64_t best = UINT64_MAX;
		for (uint32_t i = 0u; i < ADSP_PERSIST_MAX_OVERLAY; i++) {
			if (pass == 0u && adsp_persist_ends_with(vfs->overlays[i].path, "parsed_file_list.csv")) continue;
			if (vfs->overlays[i].access_seq < best) { best = vfs->overlays[i].access_seq; idx = (int)i; }
		}
	}
	if (idx < 0) return -1;
	adsp_persist_overlay_free(&vfs->overlays[idx]);
	vfs->overlays[idx].used = true; vfs->overlays[idx].mtime = ADSP_PERSIST_DEFAULT_MTIME;
	vfs->overlays[idx].access_seq = ++vfs->overlay_seq;
	(void)strlcpy(vfs->overlays[idx].path, norm, sizeof(vfs->overlays[idx].path));
	return idx;
}

static bool adsp_persist_vfs_ready(void) {
	struct adsp_persist_vfs *vfs = &adsp_persist_state;
	if (vfs->ready) return true;
	if (!adsp_ext4_mount(&vfs->ext4)) return false;
	vfs->persist_reg_files = vfs->json_count = vfs->json_lst_len = 0u;
	vfs->json_lst[0] = '\0';
	adsp_persist_index(vfs);
	if (vfs->ready && !vfs->logged) {
		vfs->logged = true;
		say("fastrpc: apps_std persist ext4 fallback ready (blk=%u reg_files=%u json=%u)\n",
		    vfs->ext4.block_size, vfs->persist_reg_files, vfs->json_count);
	}
	return vfs->ready;
}

static bool adsp_persist_has_virt_dir(const struct adsp_persist_vfs *vfs, const char *norm) {
	for (uint32_t i = 0u; i < vfs->virt_dir_count; i++) if (strcmp(vfs->virt_dirs[i], norm) == 0) return true;
	return false;
}

static int adsp_persist_vfs_load(const char *local, uint8_t **data_out, uint64_t *size_out) {
	struct adsp_persist_vfs *vfs = &adsp_persist_state;
	char norm[APPS_STD_PATH_MAX];
	*data_out = NULL; *size_out = 0ULL;
	if (!vfs->ready) return ENOENT;
	adsp_persist_norm_path(local, norm, sizeof(norm));
	int ov = adsp_persist_overlay_find(vfs, norm);
	if (ov >= 0) {
		if (vfs->overlays[ov].deleted) return ENOENT;
		vfs->overlays[ov].access_seq = ++vfs->overlay_seq;
		uint32_t sz = vfs->overlays[ov].len;
		if (sz) {
			uint8_t *b = (uint8_t *)kalloc_data(sz, Z_WAITOK);
			if (!b) return ENOMEM;
			memcpy(b, vfs->overlays[ov].data, sz);
			*data_out = b;
		}
		*size_out = sz; return 0;
	}
	const char *rel = adsp_persist_rel(norm);
	if (rel) {
		struct adsp_ext4_stat st;
		if (!adsp_ext4_lookup(&vfs->ext4, rel, &st)) return ENOENT;
		if (st.is_dir) return EISDIR;
		if (!st.is_reg || st.size > APPS_STD_READ_MAX) return EFBIG;
		if (st.size) {
			uint8_t *b = (uint8_t *)kalloc_data((size_t)st.size, Z_WAITOK);
			if (!b) return ENOMEM;
			size_t got = 0u;
			int err = adsp_ext4_read_file(&vfs->ext4, st.ino, 0ULL, b, (size_t)st.size, &got);
			if (err || got != (size_t)st.size) { kfree_data(b, (size_t)st.size); return err ? err : EIO; }
			*data_out = b;
		}
		*size_out = st.size; return 0;
	}
	const char *jn = NULL, *src = NULL; size_t slen = 0u;
	int vk = adsp_persist_virt_kind(norm, &jn);
	if (vk == 1) { src = adsp_persist_virt_cfg; slen = sizeof(adsp_persist_virt_cfg) - 1u; }
	else if (vk == 2) { src = vfs->json_lst; slen = vfs->json_lst_len; }
	else if (vk == 4 && adsp_persist_find_json(vfs, jn) >= 0) { src = adsp_persist_empty_json; slen = sizeof(adsp_persist_empty_json) - 1u; }
	else return vk == 3 ? EISDIR : ENOENT;
	if (slen) {
		uint8_t *b = (uint8_t *)kalloc_data(slen, Z_WAITOK);
		if (!b) return ENOMEM;
		memcpy(b, src, slen); *data_out = b;
	}
	*size_out = slen; return 0;
}

static int adsp_persist_vfs_write(const char *local, const uint8_t *data, uint64_t len,
    uint64_t offset, bool append, bool create, bool truncate) {
	struct adsp_persist_vfs *vfs = &adsp_persist_state;
	char norm[APPS_STD_PATH_MAX];
	if (!vfs->ready) return ENOENT;
	adsp_persist_norm_path(local, norm, sizeof(norm));
	const char *rel = adsp_persist_rel(norm);
	if (!rel) return EROFS;
	int idx = adsp_persist_overlay_find(vfs, norm);
	bool fresh = (idx < 0);
	if (fresh) {
		if (!create) return ENOENT;
		if ((idx = adsp_persist_overlay_alloc(vfs, norm)) < 0) return ENOSPC;
	}
	struct adsp_persist_overlay *ov = &vfs->overlays[idx];
	if (truncate) { ov->len = 0u; ov->deleted = false; }
	else if (fresh && !ov->deleted) {
		struct adsp_ext4_stat st;
		if (adsp_ext4_lookup(&vfs->ext4, rel, &st) && st.is_reg && st.size && st.size <= ADSP_PERSIST_OVERLAY_MAX_FILE) {
			uint8_t *seed = (uint8_t *)kalloc_data((size_t)st.size, Z_WAITOK);
			if (!seed) return ENOMEM;
			size_t got = 0u;
			if (adsp_ext4_read_file(&vfs->ext4, st.ino, 0ULL, seed, (size_t)st.size, &got) == 0) {
				ov->data = seed; ov->len = (uint32_t)got; ov->cap = (uint32_t)st.size; ov->mtime = st.mtime;
			} else kfree_data(seed, (size_t)st.size);
		}
	}
	ov->deleted = false; ov->access_seq = ++vfs->overlay_seq;
	if (!len) return 0;
	uint64_t pos = append ? (uint64_t)ov->len : offset;
	if (pos > ADSP_PERSIST_OVERLAY_MAX_FILE || len > ADSP_PERSIST_OVERLAY_MAX_FILE - pos) return EFBIG;
	uint32_t end = (uint32_t)(pos + len);
	if (end > ov->cap) {
		uint32_t ncap = ov->cap ? ov->cap : 256u;
		while (ncap < end) ncap = (ncap <= ADSP_PERSIST_OVERLAY_MAX_FILE / 2u) ? (ncap * 2u) : ADSP_PERSIST_OVERLAY_MAX_FILE;
		uint8_t *nb = (uint8_t *)kalloc_data(ncap, Z_WAITOK);
		if (!nb) return ENOMEM;
		memset(nb, 0, ncap);
		if (ov->data && ov->len) memcpy(nb, ov->data, ov->len);
		if (ov->data && ov->cap) kfree_data(ov->data, ov->cap);
		ov->data = nb; ov->cap = ncap;
	}
	memcpy(ov->data + pos, data, (size_t)len);
	if (end > ov->len) ov->len = end;
	return 0;
}

static void adsp_persist_fill_stat(struct apps_std_stat_wire *st, uint64_t ino, uint32_t mode, uint64_t size, int64_t mtime) {
	memset(st, 0, sizeof(*st));
	st->dev = 1u; st->ino = ino; st->mode = mode; st->nlink = (mode & 0040000u) ? 2u : 1u;
	st->size = size; st->atime = st->mtime = st->ctime = mtime;
}

static int adsp_persist_vfs_stat(const char *local, struct apps_std_stat_wire *st) {
	struct adsp_persist_vfs *vfs = &adsp_persist_state;
	char norm[APPS_STD_PATH_MAX];
	if (!vfs->ready) return ENOENT;
	adsp_persist_norm_path(local, norm, sizeof(norm));
	int ov = adsp_persist_overlay_find(vfs, norm);
	if (ov >= 0) {
		if (vfs->overlays[ov].deleted) return ENOENT;
		adsp_persist_fill_stat(st, 0x80000u + (uint64_t)ov, ADSP_PERSIST_MODE_REG, vfs->overlays[ov].len, vfs->overlays[ov].mtime);
		return 0;
	}
	const char *rel = adsp_persist_rel(norm);
	if (rel) {
		struct adsp_ext4_stat est;
		if (adsp_ext4_lookup(&vfs->ext4, rel, &est)) {
			adsp_persist_fill_stat(st, est.ino, est.is_dir ? ADSP_PERSIST_MODE_DIR : ADSP_PERSIST_MODE_REG,
			    est.size, est.mtime ? est.mtime : ADSP_PERSIST_DEFAULT_MTIME);
			return 0;
		}
		if (adsp_persist_has_virt_dir(vfs, norm)) {
			adsp_persist_fill_stat(st, 0x90000u, ADSP_PERSIST_MODE_DIR, 4096ULL, ADSP_PERSIST_DEFAULT_MTIME);
			return 0;
		}
		return ENOENT;
	}
	const char *jn = NULL;
	int vk = adsp_persist_virt_kind(norm, &jn);
	if (vk == 1) adsp_persist_fill_stat(st, 0x70001u, ADSP_PERSIST_MODE_REG, sizeof(adsp_persist_virt_cfg) - 1u, ADSP_PERSIST_DEFAULT_MTIME);
	else if (vk == 2) adsp_persist_fill_stat(st, 0x70002u, ADSP_PERSIST_MODE_REG, vfs->json_lst_len, ADSP_PERSIST_DEFAULT_MTIME);
	else if (vk == 3) adsp_persist_fill_stat(st, 0x70010u, ADSP_PERSIST_MODE_DIR, 4096ULL, ADSP_PERSIST_DEFAULT_MTIME);
	else if (vk == 4) {
		int ji = adsp_persist_find_json(vfs, jn);
		if (ji < 0) return ENOENT;
		adsp_persist_fill_stat(st, 0x71000u + (uint64_t)ji, ADSP_PERSIST_MODE_REG, vfs->json_entries[ji].size, vfs->json_entries[ji].mtime);
	} else return ENOENT;
	return 0;
}

static bool adsp_persist_blob_push(uint8_t **blob, uint32_t *blen, uint32_t *bcap, uint32_t ino, const char *name) {
	size_t nlen = strlen(name);
	if (nlen > 254u) nlen = 254u;
	uint32_t need = 6u + (uint32_t)nlen;
	if (*blen + need > *bcap) {
		uint32_t ncap = *bcap ? (*bcap * 2u) : 4096u;
		while (ncap < *blen + need) ncap *= 2u;
		uint8_t *nb = (uint8_t *)kalloc_data(ncap, Z_WAITOK);
		if (!nb) return false;
		if (*blob) { memcpy(nb, *blob, *blen); kfree_data(*blob, *bcap); }
		*blob = nb; *bcap = ncap;
	}
	memcpy(*blob + *blen, &ino, 4u); (*blob)[*blen + 4u] = (uint8_t)nlen;
	memcpy(*blob + *blen + 5u, name, nlen); (*blob)[*blen + 5u + nlen] = '\0';
	*blen += need; return true;
}

static bool adsp_persist_blob_has(const uint8_t *blob, uint32_t blen, const char *name) {
	size_t nlen = strlen(name);
	for (uint32_t at = 0u; at + 6u <= blen;) {
		uint8_t l = blob[at + 4u];
		if (at + 6u + l > blen) break;
		if (l == nlen && memcmp(blob + at + 5u, name, nlen) == 0) return true;
		at += 6u + l;
	}
	return false;
}

static int adsp_persist_vfs_listdir(const char *local, uint8_t **blob_out, uint32_t *len_out) {
	struct adsp_persist_vfs *vfs = &adsp_persist_state;
	char norm[APPS_STD_PATH_MAX];
	uint8_t *blob = NULL; uint32_t blen = 0u, bcap = 0u; int err = 0;
	*blob_out = NULL; *len_out = 0u;
	if (!vfs->ready) return ENOENT;
	adsp_persist_norm_path(local, norm, sizeof(norm));
	const char *rel = adsp_persist_rel(norm);
	if (rel) {
		struct adsp_ext4_stat st;
		bool ext_dir = adsp_ext4_lookup(&vfs->ext4, rel, &st);
		if (ext_dir && !st.is_dir) return ENOTDIR;
		if (!ext_dir && !adsp_persist_has_virt_dir(vfs, norm)) return ENOENT;
		if (ext_dir) {
			struct adsp_ext4_dir_cursor cur = { st.ino, st.size, 0ULL };
			struct adsp_ext4_dirent ent; bool eof = false;
			while ((err = adsp_ext4_readdir(&vfs->ext4, &cur, &ent, &eof)) == 0 && !eof) {
				char full[APPS_STD_PATH_MAX];
				int n = snprintf(full, sizeof(full), "%s/%s", norm, ent.name);
				if (n > 0 && (size_t)n < sizeof(full)) {
					int ov = adsp_persist_overlay_find(vfs, full);
					if (ov >= 0 && vfs->overlays[ov].deleted) continue;
				}
				if (!adsp_persist_blob_push(&blob, &blen, &bcap, ent.ino, ent.name)) { err = ENOMEM; break; }
			}
		} else if (!adsp_persist_blob_push(&blob, &blen, &bcap, 0x90000u, ".") ||
		    !adsp_persist_blob_push(&blob, &blen, &bcap, 0x90001u, "..")) err = ENOMEM;
		size_t nlen = strlen(norm);
		for (uint32_t i = 0u; !err && i < ADSP_PERSIST_MAX_OVERLAY; i++) {
			const struct adsp_persist_overlay *ov = &vfs->overlays[i];
			if (!ov->used || ov->deleted || strncmp(ov->path, norm, nlen) != 0 || ov->path[nlen] != '/') continue;
			const char *child = ov->path + nlen + 1u;
			if (!child[0] || strchr(child, '/')) continue;
			if (!adsp_persist_blob_has(blob, blen, child) &&
			    !adsp_persist_blob_push(&blob, &blen, &bcap, 0x80000u + i, child)) err = ENOMEM;
		}
	} else if (strcmp(norm, "/private/var/annibale/odm/etc/sensors/config") == 0 ||
	    strcmp(norm, "/private/var/annibale/vendor/etc/sensors/config") == 0) {
		if (!adsp_persist_blob_push(&blob, &blen, &bcap, 0x70010u, ".") ||
		    !adsp_persist_blob_push(&blob, &blen, &bcap, 0x70011u, "..") ||
		    !adsp_persist_blob_push(&blob, &blen, &bcap, 0x70002u, "json.lst")) err = ENOMEM;
		for (uint32_t i = 0u; !err && i < vfs->json_count; i++)
			if (!adsp_persist_blob_push(&blob, &blen, &bcap, 0x71000u + i, vfs->json_entries[i].name)) err = ENOMEM;
	} else return ENOENT;
	if (err) { if (blob) kfree_data(blob, bcap); return err; }
	if (blen) {
		uint8_t *exact = (uint8_t *)kalloc_data(blen, Z_WAITOK);
		if (!exact) { kfree_data(blob, bcap); return ENOMEM; }
		memcpy(exact, blob, blen); kfree_data(blob, bcap);
		*blob_out = exact; *len_out = blen;
	}
	return 0;
}

static int adsp_persist_vfs_unlink(const char *local) {
	struct adsp_persist_vfs *vfs = &adsp_persist_state;
	char norm[APPS_STD_PATH_MAX];
	if (!vfs->ready) return ENOENT;
	adsp_persist_norm_path(local, norm, sizeof(norm));
	const char *rel = adsp_persist_rel(norm);
	if (!rel) return EROFS;
	struct adsp_ext4_stat st;
	bool in_ext4 = adsp_ext4_lookup(&vfs->ext4, rel, &st) && st.is_reg;
	int idx = adsp_persist_overlay_find(vfs, norm);
	if (idx >= 0) {
		if (vfs->overlays[idx].deleted) return ENOENT;
		if (!in_ext4) adsp_persist_overlay_free(&vfs->overlays[idx]);
		else {
			if (vfs->overlays[idx].data && vfs->overlays[idx].cap) kfree_data(vfs->overlays[idx].data, vfs->overlays[idx].cap);
			vfs->overlays[idx].data = NULL; vfs->overlays[idx].cap = vfs->overlays[idx].len = 0u;
			vfs->overlays[idx].deleted = true;
		}
		return 0;
	}
	if (!in_ext4) return ENOENT;
	if ((idx = adsp_persist_overlay_alloc(vfs, norm)) < 0) return ENOSPC;
	vfs->overlays[idx].deleted = true;
	return 0;
}

static int adsp_persist_vfs_mkdir(const char *local) {
	struct adsp_persist_vfs *vfs = &adsp_persist_state;
	struct apps_std_stat_wire st;
	char norm[APPS_STD_PATH_MAX];
	if (!vfs->ready) return ENOENT;
	if (adsp_persist_vfs_stat(local, &st) == 0) return EEXIST;
	adsp_persist_norm_path(local, norm, sizeof(norm));
	if (!adsp_persist_rel(norm)) return EROFS;
	if (vfs->virt_dir_count < ADSP_PERSIST_MAX_VIRT_DIRS)
		(void)strlcpy(vfs->virt_dirs[vfs->virt_dir_count++], norm, APPS_STD_PATH_MAX);
	return 0;
}

#ifdef ADSP_APPS_STD_PERSIST_HOST_TEST
static void adsp_persist_vfs_reset(void) {
	for (uint32_t i = 0u; i < ADSP_PERSIST_MAX_OVERLAY; i++) adsp_persist_overlay_free(&adsp_persist_state.overlays[i]);
	memset(&adsp_persist_state, 0, sizeof(adsp_persist_state));
}
#endif

#endif /* _ANNIBALE_ADSP_APPS_STD_PERSIST_INC_ */
