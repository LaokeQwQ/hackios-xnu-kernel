/*
 * clonefile(2) builds distinct inodes and streams. Their file extents refer to the
 * same physical runs until a write. Hard links inside a tree become separate files.
 * Included by apfs_write.c after apfs_wxattr.inc.
 */
#pragma once

#define WCL_MAX_ITEMS    262144          /* objects in one tree */
#define WCL_CHUNK        WVAL_MAX        /* inline attributes and symlink targets */
#define WCL_NONE         UINT32_MAX

struct wcl_item {
	uint64_t src;
	uint64_t made;                  /* the copy, once made */
	uint32_t parent;                /* the index of its directory's item; WCL_NONE for the top */
	uint16_t namelen;
	uint8_t  dtype;
	char     name[256];
};

struct wcl {
	struct apfs_wtx *w;
	struct wcl_item *items;
	uint32_t         n, cap;
	uint32_t         dir;           /* the item readdir is filling in */
	uint64_t         blocks;        /* metadata reserve for the extent records */
	int              error;
};

static int
wcl_add(struct wcl *c, uint64_t src, uint32_t parent, const char *name, size_t len, uint8_t dtype)
{
	if (len > 255) {
		return ENAMETOOLONG;
	}
	if (c->n == c->cap) {
		uint32_t cap = c->cap ? c->cap * 2 : 64;
		struct wcl_item *more;

		if (cap > WCL_MAX_ITEMS) {
			return E2BIG;
		}
		more = apfs_alloc((size_t)cap * sizeof(*more));
		if (more == NULL) {
			return ENOMEM;
		}
		if (c->items != NULL) {
			memcpy(more, c->items, (size_t)c->n * sizeof(*more));
			apfs_free(c->items, (size_t)c->cap * sizeof(*more));
		}
		c->items = more;
		c->cap = cap;
	}
	struct wcl_item *it = &c->items[c->n++];

	it->src = src;
	it->made = 0;
	it->parent = parent;
	it->namelen = (uint16_t)len;
	it->dtype = dtype;
	memcpy(it->name, name, len);
	it->name[len] = 0;
	return 0;
}

static int
wcl_entry(void *ctx, const char *name, size_t len, uint64_t id, uint8_t dtype)
{
	struct wcl *c = ctx;

	c->error = wcl_add(c, id, c->dir, name, len, dtype);
	return c->error;
}

/* A single long file extent can span many reference records after another
 * clone is edited. Budget for those records before creating the destination. */
static int
wcl_count_stream(struct wcl *c, uint64_t stream, uint64_t alloced)
{
	struct apfs_wtx *w = c->w;

	for (uint64_t off = 0; off < alloced;) {
		struct wext e;
		int error = we_find(w, stream, off, &e);

		if (error || e.logical != off || e.len > alloced - off) {
			return EIO;
		}
		c->blocks++;
		if (e.phys != 0) {
			uint64_t left = e.len / w->bs;
			for (uint64_t p = e.phys; left != 0;) {
				struct wpe r;

				error = wpe_find(w, &w->eref, p, &r);
				if (error || r.refs == INT32_MAX) {
					return error ? EIO : EOVERFLOW;
				}
				if (r.end - p >= left) {
					break;
				}
				c->blocks++;
				left -= r.end - p;
				p = r.end;
			}
		}
		off += e.len;
	}
	return 0;
}

static int
wcl_xattr_count(void *ctx, const char *name, size_t len, const struct apfs_xattr *xa)
{
	struct wcl *c = ctx;

	(void)name;
	(void)len;
	c->blocks++;
	if (xa->flags & APFS_XATTR_DATA_STREAM) {
		return xa->data_len < 48 ? EIO : wcl_count_stream(c, xa->stream_id, w_le64(xa->data + 16));
	}
	return 0;
}

/* Every object of the tree, parents before children, and a metadata budget independent of file sizes. */
static int
wcl_collect(struct wcl *c)
{
	struct winode *i = apfs_alloc(sizeof(*i));
	int error = i == NULL ? ENOMEM : 0;

	for (uint32_t k = 0; error == 0 && k < c->n; k++) {
		error = wi_load(c->w, c->items[k].src, i);
		if (error) {
			break;
		}
		if (wi_isdir(i)) {
			c->dir = k;
			c->error = 0;
			error = apfs_readdir(c->w->vol, c->items[k].src, wcl_entry, c);
			if (error == 0) {
				error = c->error;
			}
		} else if ((wi_mode(i) & APFS_S_IFMT) == APFS_S_IFREG && wi_xf(i, APFS_INO_EXT_TYPE_DSTREAM) != NULL) {
			uint64_t size, alloced;

			wi_dstream(i, &size, &alloced);
			error = wcl_count_stream(c, w_le64(i->f + WINO_PRIVATE), alloced);
		}
		if (error == 0) {
			error = apfs_xattr_list(c->w->vol, c->items[k].src, wcl_xattr_count, c);
		}
	}
	if (i != NULL) {
		apfs_free(i, sizeof(*i));
	}
	return error;
}

static int
wcl_stream(struct apfs_wtx *w, uint64_t src, uint64_t dst, uint64_t alloced)
{
	for (uint64_t off = 0; off < alloced;) {
		struct wext e;
		int error = we_find(w, src, off, &e);

		if (error || e.logical != off || e.len > alloced - off) {
			return EIO;
		}
		if (e.phys != 0) {
			error = wpe_change(w, e.phys, e.len / w->bs, true);
		}
		if (!error) {
			error = we_put(w, dst, &e);
		}
		if (error) {
			return error;
		}
		off += e.len;
	}
	return 0;
}

static int
wcl_data(struct apfs_wtx *w, struct winode *si, uint64_t dst)
{
	uint64_t size, alloced;
	wi_dstream(si, &size, &alloced);
	if (alloced == 0) {
		return 0;
	}
	struct winode *di = apfs_alloc(sizeof(*di));
	int error = di == NULL ? ENOMEM : wi_load(w, dst, di);

	if (!error) {
		error = wi_stream(w, di, true);
	}
	if (!error) {
		error = wcl_stream(w, w_le64(si->f + WINO_PRIVATE), dst, alloced);
	}
	if (!error) {
		error = wi_set_dstream(di, size, alloced);
	}
	if (!error) {
		error = wi_set_sparse(di, wi_sparse(si));
	}
	uint64_t flags = APFS_INODE_WAS_CLONED | APFS_INODE_WAS_EVER_CLONED;
	if (!error && (wi_flags(si) & flags) != flags) {
		wi_set_flag(si, flags, true);
		error = wi_store(w, si);
	}
	if (!error) {
		wi_set_flag(di, flags, true);
		error = wi_store(w, di);
	}
	if (di != NULL) {
		apfs_free(di, sizeof(*di));
	}
	return error;
}

/* Inline values fit the scratch block. Out-of-line attributes get separate stream
 * IDs so replacing or removing a resource fork drops only this inode's references. */
static int
wcl_xattrs(struct apfs_wtx *w, uint64_t src, uint64_t dst, uint8_t *v)
{
	uint8_t probe[WTX_KEYMAX], key[WTX_KEYMAX];
	uint16_t pl = wk_simple(probe, src, APFS_TYPE_XATTR), kl, vl;
	struct winode *di = NULL;
	int error;

	for (bool after = false;; after = true) {
		error = wr_next(w, &w->fs, src, APFS_TYPE_XATTR, probe, pl, after, key, &kl, v, &vl, WVAL_MAX);
		if (error == ENOENT) {
			error = di == NULL ? 0 : wi_store(w, di);
			break;
		}
		if (error || kl < 12 || w_le16(key + 8) != kl - 10 || key[kl - 1] != 0 || vl < 4) {
			error = EIO;
			break;
		}
		memcpy(probe, key, kl);
		pl = kl;
		const char *name = (const char *)key + 10;
		if (strncmp(name, "com.apple.fs.", 13) == 0) {
			continue;
		}
		if (di == NULL) {
			di = apfs_alloc(sizeof(*di));
			error = di == NULL ? ENOMEM : wi_load(w, dst, di);
			if (error) {
				break;
			}
		}
		if (w_le16(v) & APFS_XATTR_DATA_STREAM) {
			if (vl < 52) {
				error = EIO;
				break;
			}
			uint64_t stream = w->vol->next_obj_id++;
			error = wcl_stream(w, w_le64(v + 4), stream, w_le64(v + 20));
			if (error) {
				break;
			}
			w_put_le64(v + 4, stream);
		}
		wx_set_flag(di, name, true);
		wk_simple(key, dst, APFS_TYPE_XATTR);
		error = wbt_put(w, &w->fs, key, kl, v, vl);
		if (error) {
			break;
		}
	}
	if (di != NULL) {
		apfs_free(di, sizeof(*di));
	}
	return error;
}

/* One object of the tree, in the directory its parent's copy is. */
static int
wcl_make(struct wcl *c, uint32_t k, uint64_t top_dir, const struct apfs_wattr *top, uint32_t flags,
    struct winode *si, uint8_t *buf)
{
	struct apfs_wtx *w = c->w;
	struct wcl_item *it = &c->items[k];
	struct apfs_wnew a = { 0 };
	struct apfs_wattr t = { 0 };
	uint64_t dir = it->parent == WCL_NONE ? top_dir : c->items[it->parent].made;
	size_t tl = 0;
	int error = wi_load(w, it->src, si);

	if (error) {
		return error;
	}
	a.mode = wi_mode(si);
	a.uid = w_le32(si->f + WINO_UID);
	a.gid = w_le32(si->f + WINO_GID);
	a.pclass = w_le32(si->f + WINO_PCLASS);
	if (wi_xf(si, APFS_INO_EXT_TYPE_RDEV) != NULL) {
		a.rdev = w_le32(wi_xf(si, APFS_INO_EXT_TYPE_RDEV)->data);
	}
	if ((top->set & APFS_WA_UID) && (k == 0 || (flags & APFS_WCLONE_OWNER))) {
		a.uid = top->uid;
	}
	if ((top->set & APFS_WA_GID) && (k == 0 || (flags & APFS_WCLONE_OWNER))) {
		a.gid = top->gid;
	}
	if (k == 0 && (top->set & APFS_WA_MODE)) {
		a.mode = (uint16_t)((a.mode & APFS_S_IFMT) | (top->mode & 07777));
	}
	if ((a.mode & APFS_S_IFMT) == APFS_S_IFLNK) {
		error = apfs_readlink(w->vol, it->src, (char *)buf, WCL_CHUNK, &tl);
		a.target = (const char *)buf;
		a.target_len = tl;
	}
	if (error == 0) {
		error = apfs_w_create(w, dir, it->name, it->namelen, &a, &it->made);
	}
	if (error == 0 && (a.mode & APFS_S_IFMT) == APFS_S_IFREG) {
		error = wcl_data(w, si, it->made);
	}
	if (error == 0) {
		error = wcl_xattrs(w, it->src, it->made, buf);
	}
	if (error == 0) {
		t.set = APFS_WA_FLAGS | APFS_WA_CRTIME | APFS_WA_MTIME | APFS_WA_ATIME | APFS_WA_NOWGEN;
		t.flags = k == 0 && (top->set & APFS_WA_FLAGS) ? top->flags : w_le32(si->f + WINO_BSDFLAGS);
		t.crtime = w_le64(si->f + WINO_CRTIME);
		t.mtime = w_le64(si->f + WINO_MTIME);
		t.atime = w_le64(si->f + WINO_ATIME);
		error = apfs_w_setattr(w, it->made, &t);
	}
	return error;
}

int
apfs_w_clone(struct apfs_wtx *w, uint64_t src, uint64_t dir, const char *name, size_t len,
    const struct apfs_wattr *top, uint32_t flags, uint64_t *id)
{
	struct wcl c = { .w = w };
	struct winode *si = apfs_alloc(sizeof(*si));
	uint8_t *buf = apfs_alloc(WCL_CHUNK);
	struct wdent d;
	int error = (si == NULL || buf == NULL) ? ENOMEM : wop_begin(w, 0);

	if (error == 0) {
		error = wname_ok(name, len);
	}
	if (error == 0) {
		error = wdir_check(w, dir);
	}
	if (error == 0) {
		error = wd_lookup(w, dir, name, len, &d);
		error = error == 0 ? EEXIST : (error == ENOENT ? 0 : error);
	}
	if (error == 0) {
		error = wcl_add(&c, src, WCL_NONE, name, len, 0);
	}
	if (error == 0) {
		error = wcl_collect(&c);
	}
	/* a directory copied into itself would never end */
	for (uint32_t k = 0; error == 0 && k < c.n; k++) {
		if (c.items[k].src == dir) {
			error = EINVAL;
		}
	}
	if (error == 0) {
		error = wop_begin(w, c.blocks + (uint64_t)c.n * 4);
	}
	/* from the first change on, a failure is the transaction's */
	for (uint32_t k = 0; error == 0 && k < c.n; k++) {
		error = wcl_make(&c, k, dir, top, flags, si, buf);
		if (error) {
			apfs_wtx_poison(w, error);
			error = EIO;
		}
	}
	if (error == 0) {
		*id = c.items[0].made;
	}
	if (c.items != NULL) {
		apfs_free(c.items, (size_t)c.cap * sizeof(*c.items));
	}
	if (si != NULL) {
		apfs_free(si, sizeof(*si));
	}
	if (buf != NULL) {
		apfs_free(buf, WCL_CHUNK);
	}
	return error;
}
