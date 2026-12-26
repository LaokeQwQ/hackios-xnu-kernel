/*
 * Physical extent references, included by apfs_wfs.inc. A file extent can span several
 * reference records after a partial overwrite of its clone. Only the last reference
 * returns a run to the space manager. All offsets here are container blocks.
 */
#pragma once

struct wpe {
	uint64_t start, end, owner;
	uint32_t refs;
};

static int
wpe_find(struct apfs_wtx *w, struct wtree *tree, uint64_t p, struct wpe *r)
{
	uint8_t probe[8], k[WTX_KEYMAX], v[20];
	uint16_t kl, vl;
	int error = wbt_floor(w, tree, probe, wk_simple(probe, p, APFS_TYPE_EXTENT), k, &kl, v, &vl, sizeof(v));

	if (error) {
		return error;
	}
	if (kl != 8 || wk_type(k) != APFS_TYPE_EXTENT || vl != sizeof(v) ||
	    w_le64(v) >> APFS_PEXT_KIND_SHIFT != WKIND_NEW) {
		apfs_log("write: eref malformed at phys %llu (kl=%u type=%u vl=%u)\n",
		    (unsigned long long)p, kl, kl >= 8 ? wk_type(k) : 0u, vl);
		return EIO;
	}
	r->start = wk_id(k);
	uint64_t blocks = w_le64(v) & APFS_PEXT_LEN_MASK;

	r->owner = w_le64(v + 8);
	r->refs = w_le32(v + 16);
	if (r->refs == 0 || r->refs > INT32_MAX || !blocks_are_free_ground(w->nx, r->start, blocks)) {
		apfs_log("write: eref invalid at phys %llu (start=%llu blks=%llu refs=%u)\n",
		    (unsigned long long)p, (unsigned long long)r->start,
		    (unsigned long long)blocks, r->refs);
		return EIO;
	}
	r->end = r->start + blocks;
	return p >= r->start && p < r->end ? 0 : ENOENT;
}

static int
wpe_put(struct apfs_wtx *w, uint64_t phys, uint64_t blocks, uint64_t owner, uint32_t refs)
{
	uint8_t k[8], v[20];

	w_put_le64(v, blocks | (WKIND_NEW << APFS_PEXT_KIND_SHIFT));
	w_put_le64(v + 8, owner);
	w_put_le32(v + 16, refs);
	return wbt_put(w, &w->eref, k, wk_simple(k, phys, APFS_TYPE_EXTENT), v, sizeof(v));
}

static int
wpe_drop_last(struct apfs_wtx *w, uint64_t phys, uint64_t blocks, bool remove_key)
{
	uint8_t k[8];
	int error = remove_key ? wbt_del(w, &w->eref, k, wk_simple(k, phys, APFS_TYPE_EXTENT)) : 0;

	if (error == 0) {
		error = wsp_free_later(w, phys, blocks, true);
	}
	if (error == 0) {
		w->vol->alloc_count -= blocks;
		wvsb_add(w, VSB_FREED, (int64_t)blocks);
	}
	return error;
}

/* Keep the original allocating stream as owner, including after it drops its reference. */
static int
wpe_change(struct apfs_wtx *w, uint64_t p, uint64_t blocks, bool retain)
{
	while (blocks != 0) {
		struct wpe r;
		int error = wpe_find(w, &w->eref, p, &r);

		if (error) {
			apfs_log("write: eref %s phys %llu (+%llu) failed (%d)\n",
			    retain ? "retain" : "release", (unsigned long long)p,
			    (unsigned long long)blocks, error);
			return error == ENOENT ? EIO : error;
		}
		if (retain && r.refs == INT32_MAX) {
			return EOVERFLOW;
		}
		uint64_t n = blocks < r.end - p ? blocks : r.end - p;

		if (p != r.start) {
			error = wpe_put(w, r.start, p - r.start, r.owner, r.refs);
		}
		if (!error && p + n < r.end) {
			error = wpe_put(w, p + n, r.end - p - n, r.owner, r.refs);
		}
		if (!error) {
			if (!retain && r.refs == 1) {
				error = wpe_drop_last(w, p, n, p == r.start);
			} else {
				error = wpe_put(w, p, n, r.owner, retain ? r.refs + 1 : r.refs - 1);
			}
		}
		if (error) {
			return error;
		}
		p += n;
		blocks -= n;
	}
	return 0;
}

/* Extending a logical extent must not reset the counts of an already split range. */
static bool
wpe_extendable(struct apfs_wtx *w, const struct wext *e, uint64_t stream)
{
	struct wpe r;

	return wpe_find(w, &w->eref, e->phys, &r) == 0 && r.refs == 1 && r.owner == stream &&
	       r.start == e->phys && r.end - r.start == e->len / w->bs;
}

/* A reference dropped in this transaction is still live in the last checkpoint. */
static int
wpe_write_run(struct apfs_wtx *w, uint64_t stream, uint64_t p, uint64_t *n, bool *shared)
{
	struct wpe r;
	int error = wpe_find(w, &w->eref, p, &r);

	if (error) {
		apfs_log("write: eref write_run stream %llu phys %llu failed (%d)\n",
		    (unsigned long long)stream, (unsigned long long)p, error);
		return error == ENOENT ? EIO : error;
	}
	if (*n > r.end - p) {
		*n = r.end - p;
	}
	*shared = r.refs > 1;
	if (!*shared && w->open && w->eref.root != w->saved_vol.extentref_oid) {
		struct wtree committed = w->eref;

		committed.root = committed.root_oid = w->saved_vol.extentref_oid;
		error = wpe_find(w, &committed, p, &r);
		if (error == ENOENT) {
			return 0;
		}
		if (error) {
			return error;
		}
		if (*n > r.end - p) {
			*n = r.end - p;
		}
		/* A clone can outlive its source before either change reaches disk.
		 * The previous checkpoint then has just one reference, to the source. */
		*shared = r.refs > 1 || r.owner != stream;
	}
	return 0;
}

/* Only the edges of a partial write need their previous bytes. The caller supplies
 * all other bytes and completes the data writes before publishing the checkpoint. */
static int
we_copy_block(struct apfs_wtx *w, uint64_t from, uint64_t to)
{
	uint8_t *buf = apfs_alloc(w->bs);
	int error = buf == NULL ? ENOMEM : w->nx->dev.read(w->nx->dev.ctx, from * w->bs, buf, w->bs);

	if (!error) {
		error = w->nx->dev.write(w->nx->dev.ctx, to * w->bs, buf, w->bs);
	}
	if (buf != NULL) {
		apfs_free(buf, w->bs);
	}
	return error;
}

static int
we_detach(struct apfs_wtx *w, uint64_t stream, uint64_t off, uint64_t len, uint64_t *phys, uint64_t *blocks)
{
	struct wext e;
	uint64_t p, n, start = off - off % w->bs;
	int error = we_find(w, stream, start, &e);

	if (error) {
		return error;
	}
	error = wtx_begin(w);
	if (error) {
		return error;
	}
	error = wsp_alloc(w, 0, *blocks, &p, &n);
	if (error) {
		return error;
	}
	if (start != off) {
		error = we_copy_block(w, *phys, p);
	}
	uint64_t end = start + n * w->bs;
	if (!error && len < end - off && (n > 1 || start == off)) {
		error = we_copy_block(w, *phys + n - 1, p + n - 1);
	}
	if (!error) {
		w->vol->alloc_count += n;
		wvsb_add(w, VSB_ALLOCED, (int64_t)n);
		error = wpe_put(w, p, n, stream, 1);
	}
	if (!error) {
		error = wpe_change(w, *phys, n, false);
	}
	if (!error && e.logical < start) {
		struct wext pre = { e.logical, start - e.logical, e.phys };

		error = we_put(w, stream, &pre);
	}
	if (!error) {
		struct wext mid = { start, n * w->bs, p };

		error = we_put(w, stream, &mid);
	}
	if (!error && end < e.logical + e.len) {
		struct wext post = { end, e.logical + e.len - end, *phys + n };

		error = we_put(w, stream, &post);
	}
	*phys = p;
	*blocks = n;
	return error;
}
