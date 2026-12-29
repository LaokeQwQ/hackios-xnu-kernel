/*
 * The space manager as a transaction uses it (included by apfs_write.c).
 *
 * Every chunk of 8 * block_size blocks has a bitmap block in the internal pool; chunk-info
 * blocks (CIBs) say where each bitmap is and how many blocks are free, and the spaceman
 * object lists the CIBs (or, on a container with more of them than fit, cib-address blocks
 * that do).  At commit every changed bitmap and CIB goes to a fresh internal-pool block, the
 * internal pool's own bitmap to the next slot of its ring, and the spaceman object into the
 * checkpoint.  The old copies stay intact until the new checkpoint is live.
 *
 * Bitmaps are read when first needed and then kept for the life of the mount (one block per
 * 128 MiB of a 4 KiB-block container).  Blocks freed by the open transaction stay set in the
 * bitmaps until the commit, so nothing the live checkpoint uses is handed out again.
 *
 * The free queues are left as they are: this code frees blocks straight into the bitmaps at
 * the commit that frees them, which is safe because only the newest checkpoint is ever
 * mounted.  A container whose internal-pool bitmap takes more than one block, or whose
 * spaceman object more than one block, is refused.
 */
#pragma once

#define SM_CHUNK_COUNT   56
#define SM_CIB_COUNT     64
#define SM_CAB_COUNT     68
#define SM_FREE_COUNT    72
#define SM_ADDR_OFFSET   80
#define SM_IP_BLOCKS     152
#define SM_IP_BM_SIZE    160
#define SM_IP_BM_BLOCKS  164
#define SM_IP_BM_BASE    168
#define SM_IP_BASE       176
#define SM_IP_FREE_HEAD  320
#define SM_IP_FREE_TAIL  322
#define SM_IP_XID_OFF    324
#define SM_IP_BITMAP_OFF 328
#define SM_IP_NEXT_OFF   332

static int
wsp_read(struct apfs_wtx *w, uint64_t addr, uint8_t *buf, bool object)
{
	const uint8_t *blk;
	int error;

	if (object) {
		error = wtx_read(w, addr, &blk);
		if (error == 0) {
			memcpy(buf, blk, w->bs);
		}
		return error;
	}
	return w->nx->dev.read(w->nx->dev.ctx, addr * (uint64_t)w->bs, buf, w->bs);
}

/* The spaceman object of the live checkpoint, and everything it points to but the bitmaps. */
int
wsp_load(struct apfs_wtx *w)
{
	struct wspace *sp = &w->sp;
	struct apfs_nx *nx = w->nx;
	uint8_t *cpm = NULL, *blk = NULL;
	uint64_t sm_addr = 0;
	int error = 0;

	memset(sp, 0, sizeof(*sp));
	cpm = apfs_alloc(w->bs);
	blk = apfs_alloc(w->bs);
	if (cpm == NULL || blk == NULL) {
		error = ENOMEM;
		goto out;
	}
	/* the checkpoint map of the live checkpoint: the blocks before its superblock */
	for (uint32_t i = 0; i + 1 < nx->xp_desc_len && sm_addr == 0; i++) {
		uint64_t at = nx->xp_desc_base + (nx->xp_desc_index + i) % nx->xp_desc_blocks;
		uint32_t count;

		error = nx->dev.read(nx->dev.ctx, at * (uint64_t)w->bs, cpm, w->bs);
		if (error) {
			goto out;
		}
		if (!apfs_checksum_ok(cpm, w->bs) ||
		    (w_le32(cpm + 24) & APFS_OBJECT_TYPE_MASK) != APFS_OBJECT_TYPE_CHECKPOINT_MAP) {
			error = EIO;
			goto out;
		}
		count = w_le32(cpm + 36);
		if (count > (w->bs - 40) / 40) {
			error = EIO;
			goto out;
		}
		for (uint32_t m = 0; m < count; m++) {
			const uint8_t *e = cpm + 40 + 40 * m;

			if ((w_le32(e) & APFS_OBJECT_TYPE_MASK) == APFS_OBJECT_TYPE_SPACEMAN) {
				sp->sm_size = w_le32(e + 8);
				sp->sm_oid = w_le64(e + 24);
				sm_addr = w_le64(e + 32);
			}
		}
	}
	if (sm_addr == 0) {
		error = EIO;
		goto out;
	}
	if (sp->sm_size != w->bs) {
		apfs_log("write: a spaceman object of %u bytes is not handled\n", sp->sm_size);
		error = EOPNOTSUPP;
		goto out;
	}
	sp->sm = apfs_alloc(w->bs);
	if (sp->sm == NULL) {
		error = ENOMEM;
		goto out;
	}
	error = nx->dev.read(nx->dev.ctx, sm_addr * (uint64_t)w->bs, sp->sm, w->bs);
	if (error) {
		goto out;
	}
	if (!apfs_checksum_ok(sp->sm, w->bs) || w_le32(sp->sm + 32) != w->bs) {
		error = EIO;
		goto out;
	}
	sp->per_chunk = w_le32(sp->sm + 36);
	sp->per_cib = w_le32(sp->sm + 40);
	sp->per_cab = w_le32(sp->sm + 44);
	sp->block_count = w_le64(sp->sm + 48);
	sp->chunk_count = w_le64(sp->sm + SM_CHUNK_COUNT);
	sp->cib_count = w_le32(sp->sm + SM_CIB_COUNT);
	sp->cab_count = w_le32(sp->sm + SM_CAB_COUNT);
	sp->free_count = w_le64(sp->sm + SM_FREE_COUNT);
	sp->ip_blocks = w_le64(sp->sm + SM_IP_BLOCKS);
	sp->ip_bm_size = w_le32(sp->sm + SM_IP_BM_SIZE);
	sp->ip_bm_blocks = w_le32(sp->sm + SM_IP_BM_BLOCKS);
	sp->ip_bm_base = w_le64(sp->sm + SM_IP_BM_BASE);
	sp->ip_base = w_le64(sp->sm + SM_IP_BASE);
	if (sp->per_chunk != w->bs * 8 || sp->per_cib == 0 || sp->per_cib > (w->bs - 40) / 32 ||
	    sp->block_count > nx->block_count || sp->chunk_count == 0 ||
	    sp->chunk_count != (sp->block_count + sp->per_chunk - 1) / sp->per_chunk ||
	    sp->cib_count != (sp->chunk_count + sp->per_cib - 1) / sp->per_cib ||
	    sp->ip_bm_size != 1 || sp->ip_blocks > (uint64_t)w->bs * 8 || sp->ip_bm_blocks == 0 ||
	    w_le32(sp->sm + SM_ADDR_OFFSET) > w->bs - 8 ||
	    w_le32(sp->sm + SM_IP_NEXT_OFF) > w->bs - 2 * sp->ip_bm_blocks ||
	    w_le32(sp->sm + SM_IP_BITMAP_OFF) > w->bs - 2 || w_le32(sp->sm + SM_IP_XID_OFF) > w->bs - 8 ||
	    w_le16(sp->sm + SM_IP_FREE_HEAD) >= sp->ip_bm_blocks ||
	    w_le16(sp->sm + SM_IP_FREE_TAIL) >= sp->ip_bm_blocks) {
		apfs_log("write: a space manager this code does not handle\n");
		error = EOPNOTSUPP;
		goto out;
	}
	sp->chunks = apfs_alloc(sp->chunk_count * sizeof(*sp->chunks));
	sp->cib_addr = apfs_alloc(sp->cib_count * sizeof(*sp->cib_addr));
	sp->cib_dirty = apfs_alloc(sp->cib_count * sizeof(*sp->cib_dirty));
	if (sp->chunks == NULL || sp->cib_addr == NULL || sp->cib_dirty == NULL) {
		error = ENOMEM;
		goto out;
	}
	if (sp->cab_count == 0) {
		uint32_t off = w_le32(sp->sm + SM_ADDR_OFFSET);

		if ((uint64_t)off + 8ull * sp->cib_count > w->bs) {
			error = EIO;
			goto out;
		}
		for (uint32_t i = 0; i < sp->cib_count; i++) {
			sp->cib_addr[i] = w_le64(sp->sm + off + 8 * i);
		}
	} else {
		uint32_t off = w_le32(sp->sm + SM_ADDR_OFFSET), at = 0;

		if (sp->cab_count != (sp->cib_count + sp->per_cab - 1) / sp->per_cab ||
		    (uint64_t)off + 8ull * sp->cab_count > w->bs) {
			error = EIO;
			goto out;
		}
		sp->cab_addr = apfs_alloc(sp->cab_count * sizeof(*sp->cab_addr));
		if (sp->cab_addr == NULL) {
			error = ENOMEM;
			goto out;
		}
		for (uint32_t c = 0; c < sp->cab_count; c++) {
			uint32_t n;

			sp->cab_addr[c] = w_le64(sp->sm + off + 8 * c);
			error = wsp_read(w, sp->cab_addr[c], blk, true);
			if (error) {
				goto out;
			}
			n = w_le32(blk + 36);
			if (w_le32(blk + 32) != c || n > (w->bs - 40) / 8 || at + n > sp->cib_count) {
				error = EIO;
				goto out;
			}
			for (uint32_t i = 0; i < n; i++) {
				sp->cib_addr[at++] = w_le64(blk + 40 + 8 * i);
			}
		}
		if (at != sp->cib_count) {
			error = EIO;
			goto out;
		}
	}
	for (uint32_t c = 0, ci = 0; c < sp->cib_count; c++) {
		uint32_t n;

		error = wsp_read(w, sp->cib_addr[c], blk, true);
		if (error) {
			goto out;
		}
		n = w_le32(blk + 36);
		if (!apfs_checksum_ok(blk, w->bs) || w_le32(blk + 32) != c || n > sp->per_cib ||
		    ci + n > sp->chunk_count) {
			error = EIO;
			goto out;
		}
		for (uint32_t i = 0; i < n; i++, ci++) {
			const uint8_t *e = blk + 40 + 32 * i;
			struct wchunk *ch = &sp->chunks[ci];

			ch->xid = w_le64(e);
			ch->addr = w_le64(e + 8);
			ch->blocks = w_le32(e + 16);
			ch->free = w_le32(e + 20);
			ch->bitmap_addr = w_le64(e + 24);
			if (ch->addr != (uint64_t)ci * sp->per_chunk || ch->blocks > sp->per_chunk ||
			    ch->free > ch->blocks || ch->addr + ch->blocks > sp->block_count) {
				error = EIO;
				goto out;
			}
		}
		if (c + 1 == sp->cib_count && ci != sp->chunk_count) {
			error = EIO;
			goto out;
		}
	}
	sp->ip_bm = apfs_alloc(w->bs);
	if (sp->ip_bm == NULL) {
		error = ENOMEM;
		goto out;
	}
	{
		uint16_t slot = w_le16(sp->sm + w_le32(sp->sm + SM_IP_BITMAP_OFF));

		if (slot >= sp->ip_bm_blocks) {
			error = EIO;
			goto out;
		}
		error = wsp_read(w, sp->ip_bm_base + slot, sp->ip_bm, false);
	}
out:
	if (cpm != NULL) {
		apfs_free(cpm, w->bs);
	}
	if (blk != NULL) {
		apfs_free(blk, w->bs);
	}
	if (error) {
		wsp_unload(w);
	}
	return error;
}

static void
wsp_release(struct wspace *sp, uint32_t bs)
{
	if (sp->chunks != NULL) {
		for (uint64_t i = 0; i < sp->chunk_count; i++) {
			if (sp->chunks[i].bitmap != NULL) {
				apfs_free(sp->chunks[i].bitmap, bs);
			}
		}
		apfs_free(sp->chunks, sp->chunk_count * sizeof(*sp->chunks));
	}
	if (sp->cib_addr != NULL) {
		apfs_free(sp->cib_addr, sp->cib_count * sizeof(*sp->cib_addr));
	}
	if (sp->cib_dirty != NULL) {
		apfs_free(sp->cib_dirty, sp->cib_count * sizeof(*sp->cib_dirty));
	}
	if (sp->cab_addr != NULL) {
		apfs_free(sp->cab_addr, sp->cab_count * sizeof(*sp->cab_addr));
	}
	if (sp->sm != NULL) {
		apfs_free(sp->sm, bs);
	}
	if (sp->ip_bm != NULL) {
		apfs_free(sp->ip_bm, bs);
	}
	if (sp->freed != NULL) {
		apfs_free(sp->freed, sp->freed_cap * sizeof(*sp->freed));
	}
	if (sp->ip_freed != NULL) {
		apfs_free(sp->ip_freed, sp->ip_freed_cap * sizeof(*sp->ip_freed));
	}
	memset(sp, 0, sizeof(*sp));
}

void
wsp_unload(struct apfs_wtx *w)
{
	wsp_release(&w->sp, w->bs);
}

static int
wsp_bitmap(struct apfs_wtx *w, struct wchunk *ch)
{
	if (ch->bitmap != NULL) {
		return 0;
	}
	ch->bitmap = apfs_alloc(w->bs);
	if (ch->bitmap == NULL) {
		return ENOMEM;
	}
	if (ch->bitmap_addr == 0) {
		return 0;                       /* no bitmap yet: every block free */
	}
	int error = wsp_read(w, ch->bitmap_addr, ch->bitmap, false);

	if (error) {
		apfs_free(ch->bitmap, w->bs);
		ch->bitmap = NULL;
	}
	return error;
}

static inline bool
bit_get(const uint8_t *bm, uint32_t i)
{
	return (bm[i >> 3] >> (i & 7)) & 1;
}

static inline void
bit_set(uint8_t *bm, uint32_t i, bool on)
{
	if (on) {
		bm[i >> 3] |= (uint8_t)(1u << (i & 7));
	} else {
		bm[i >> 3] &= (uint8_t)~(1u << (i & 7));
	}
}

static void
wsp_mark(struct apfs_wtx *w, struct wchunk *ch, uint32_t from, uint32_t count, bool used)
{
	for (uint32_t i = from; i < from + count; i++) {
		bit_set(ch->bitmap, i, used);
	}
	if (used) {
		ch->free -= count;
		w->sp.free_count -= count;
	} else {
		ch->free += count;
		w->sp.free_count += count;
	}
	ch->dirty = true;
	w->sp.cib_dirty[(ch - w->sp.chunks) / w->sp.per_cib] = true;
}

/* The first free bit at or after `from` in a chunk's bitmap, or blocks if none. */
static uint32_t
wsp_first_free(const uint8_t *bm, uint32_t from, uint32_t blocks)
{
	uint32_t i = from;

	while (i < blocks && (i & 63) != 0) {
		if (!bit_get(bm, i)) {
			return i;
		}
		i++;
	}
	for (; i + 64 <= blocks; i += 64) {
		uint64_t word;

		memcpy(&word, bm + i / 8, 8);   /* little-endian, as the bitmap is */
		if (word != UINT64_MAX) {
			return i + (uint32_t)__builtin_ctzll(~word);
		}
	}
	for (; i < blocks; i++) {
		if (!bit_get(bm, i)) {
			return i;
		}
	}
	return blocks;
}

/*
 * Blocks just given out may still be in the metadata cache from what they held before they
 * were freed; a stream read through it (an attribute's, apfs_read_stream) would get that.
 */
static void
wsp_taken(struct apfs_wtx *w, uint64_t addr, uint64_t count)
{
	for (uint64_t i = 0; i < count; i++) {
		apfs_nx_cache_forget(w->nx, addr + i);
	}
}

/*
 * Up to `want` free blocks in a row, the first run found from the hint on: *addr, *got.
 * A run does not cross from one chunk into the next.
 */
int
wsp_alloc(struct apfs_wtx *w, uint64_t goal, uint64_t want, uint64_t *addr, uint64_t *got)
{
	struct wspace *sp = &w->sp;
	uint64_t end = sp->block_count;
	bool place = false;

	if (want == 0 || sp->free_count == 0) {
		return ENOSPC;
	}
#ifndef KERNEL
	/*
	 * apfs_w_adopt: the first allocation is the data's (we_map takes the blocks for a hole
	 * before it changes a tree), the tree nodes after it are allocated as usual.
	 */
	if (w->place != 0) {
		goal = w->place;
		w->place = 0;
		place = true;
	} else if (w->alloc_end != 0 && w->alloc_end < end) {
		end = w->alloc_end;
	}
#endif
	/* right at the goal (where the caller's last run ended), if that block is free */
	if (goal != 0 && goal < end) {
		struct wchunk *ch = &sp->chunks[goal / sp->per_chunk];
		uint32_t at = (uint32_t)(goal - ch->addr), run = 0;

		if (at < ch->blocks && ch->free > 0 && wsp_bitmap(w, ch) == 0) {
			while (run < want && at + run < ch->blocks && goal + run < end && !bit_get(ch->bitmap, at + run)) {
				run++;
			}
			if (run > 0) {
				wsp_mark(w, ch, at, run, true);
				wsp_taken(w, goal, run);
				*addr = goal;
				*got = run;
				return 0;
			}
		}
	}
	if (place) {
		return EEXIST;                  /* the blocks asked for are taken */
	}
	for (uint64_t step = 0; step < sp->chunk_count; step++) {
		struct wchunk *ch = &sp->chunks[(sp->hint + step) % sp->chunk_count];
		uint32_t at, blocks;
		int error;

		if (ch->free == 0 || ch->addr >= end) {
			continue;
		}
		blocks = (uint32_t)(end - ch->addr < ch->blocks ? end - ch->addr : ch->blocks);
		error = wsp_bitmap(w, ch);
		if (error) {
			return error;
		}
		at = wsp_first_free(ch->bitmap, 0, blocks);
		while (at < blocks) {
			uint32_t run = 1;

			/* block 0 of the container is the superblock's own */
			if (ch->addr + at == 0) {
				at = wsp_first_free(ch->bitmap, at + 1, blocks);
				continue;
			}
			while (run < want && at + run < blocks && !bit_get(ch->bitmap, at + run)) {
				run++;
			}
			wsp_mark(w, ch, at, run, true);
			wsp_taken(w, ch->addr + at, run);
			sp->hint = (uint32_t)(ch - sp->chunks);
			*addr = ch->addr + at;
			*got = run;
			return 0;
		}
	}
	return ENOSPC;
}

static struct wchunk *
wsp_chunk_of(struct apfs_wtx *w, uint64_t addr, uint64_t count)
{
	struct wspace *sp = &w->sp;
	uint64_t c = addr / sp->per_chunk;

	if (c >= sp->chunk_count || addr + count > sp->chunks[c].addr + sp->chunks[c].blocks) {
		return NULL;
	}
	return &sp->chunks[c];
}

/* Blocks the open transaction allocated and no longer needs: free again at once. */
int
wsp_free_now(struct apfs_wtx *w, uint64_t addr, uint64_t count)
{
	while (count > 0) {
		struct wchunk *ch = wsp_chunk_of(w, addr, 1);
		uint64_t here;
		int error;

		if (ch == NULL) {
			apfs_log("write: spaceman free_now out-of-range block %llu (+%llu)\n",
			    (unsigned long long)addr, (unsigned long long)count);
			return EIO;
		}
		here = ch->addr + ch->blocks - addr;
		if (here > count) {
			here = count;
		}
		error = wsp_bitmap(w, ch);
		if (error) {
			return error;
		}
		for (uint64_t i = 0; i < here; i++) {
			if (!bit_get(ch->bitmap, (uint32_t)(addr - ch->addr + i))) {
				apfs_log("write: spaceman free_now block %llu already free\n",
				    (unsigned long long)(addr + i));
				return EIO;             /* freeing what is free: a tree was misread */
			}
		}
		wsp_mark(w, ch, (uint32_t)(addr - ch->addr), (uint32_t)here, false);
		addr += here;
		count -= here;
	}
	return 0;
}

/* Blocks the live checkpoint still uses: freed when this transaction commits. */
int
wsp_free_later(struct apfs_wtx *w, uint64_t addr, uint64_t count, bool vol_owned)
{
	struct wspace *sp = &w->sp;

	if (count == 0) {
		return 0;
	}
	if (addr == 0 || addr + count > sp->block_count) {
		return EIO;
	}
	if (sp->nfreed > 0) {
		struct wfreed *last = &sp->freed[sp->nfreed - 1];

		if (last->addr + last->count == addr && last->vol_owned == vol_owned) {
			last->count += count;
			return 0;
		}
	}
	if (sp->nfreed == sp->freed_cap) {
		uint32_t cap = sp->freed_cap ? sp->freed_cap * 2 : 256;
		struct wfreed *n = apfs_alloc(cap * sizeof(*n));

		if (n == NULL) {
			return ENOMEM;
		}
		if (sp->freed != NULL) {
			memcpy(n, sp->freed, sp->nfreed * sizeof(*n));
			apfs_free(sp->freed, sp->freed_cap * sizeof(*sp->freed));
		}
		sp->freed = n;
		sp->freed_cap = cap;
	}
	sp->freed[sp->nfreed].addr = addr;
	sp->freed[sp->nfreed].count = count;
	sp->freed[sp->nfreed].vol_owned = vol_owned;
	sp->nfreed++;
	return 0;
}

/* Free blocks, less what the open transaction still has to release. */
uint64_t
wsp_free_blocks(struct apfs_wtx *w)
{
	return w->sp.free_count;
}

uint64_t
wsp_ip_free_blocks(const struct apfs_wtx *w)
{
	const struct wspace *sp = &w->sp;
	uint64_t used = 0;

	for (uint64_t i = 0; i < sp->ip_blocks; i++) {
		if (bit_get(sp->ip_bm, (uint32_t)i)) {
			used++;
		}
	}
	return sp->ip_blocks > used ? sp->ip_blocks - used : 0;
}

/* Worst-case internal-pool blocks wsp_commit() would need for dirty metadata plus extra_chunks. */
uint64_t
wsp_ip_commit_need(const struct apfs_wtx *w, uint64_t extra_chunks)
{
	const struct wspace *sp = &w->sp;
	uint64_t dirty_chunks = 0, dirty_cibs = 0;

	for (uint64_t c = 0; c < sp->chunk_count; c++) {
		if (sp->chunks[c].dirty) {
			dirty_chunks++;
		}
	}
	for (uint32_t c = 0; c < sp->cib_count; c++) {
		if (sp->cib_dirty[c]) {
			dirty_cibs++;
		}
	}
	uint64_t total_extra = extra_chunks;
	if (sp->nfreed > 0) {
		total_extra = (total_extra > UINT64_MAX - sp->nfreed) ? UINT64_MAX : total_extra + sp->nfreed;
	}
	uint64_t clean_chunks = sp->chunk_count > dirty_chunks ? sp->chunk_count - dirty_chunks : 0;
	uint64_t new_chunks = total_extra < clean_chunks ? total_extra : clean_chunks;
	uint64_t clean_cibs = sp->cib_count > dirty_cibs ? sp->cib_count - dirty_cibs : 0;
	uint64_t new_cibs = new_chunks < clean_cibs ? new_chunks : clean_cibs;
	uint64_t cabs = (dirty_cibs + new_cibs) > 0 ? sp->cab_count : 0;

	return dirty_chunks + dirty_cibs + cabs + new_chunks + new_cibs;
}

/* ------------------------------------------------------------------ the internal pool */

static int
wsp_ip_alloc(struct apfs_wtx *w, uint64_t *addr)
{
	struct wspace *sp = &w->sp;

	for (uint64_t step = 0; step < sp->ip_blocks; step++) {
		uint32_t i = (uint32_t)((sp->ip_hint + step) % sp->ip_blocks);

		if (!bit_get(sp->ip_bm, i)) {
			bit_set(sp->ip_bm, i, true);
			sp->ip_hint = i + 1;
			*addr = sp->ip_base + i;
			return 0;
		}
	}
	return ENOSPC;
}

static int
wsp_ip_free_later(struct apfs_wtx *w, uint64_t addr)
{
	struct wspace *sp = &w->sp;

	if (addr == 0) {
		return 0;
	}
	if (addr < sp->ip_base || addr >= sp->ip_base + sp->ip_blocks) {
		return EIO;
	}
	if (sp->nip_freed == sp->ip_freed_cap) {
		uint32_t cap = sp->ip_freed_cap ? sp->ip_freed_cap * 2 : 64;
		uint64_t *n = apfs_alloc(cap * sizeof(*n));

		if (n == NULL) {
			return ENOMEM;
		}
		if (sp->ip_freed != NULL) {
			memcpy(n, sp->ip_freed, sp->nip_freed * sizeof(*n));
			apfs_free(sp->ip_freed, sp->ip_freed_cap * sizeof(*n));
		}
		sp->ip_freed = n;
		sp->ip_freed_cap = cap;
	}
	sp->ip_freed[sp->nip_freed++] = addr;
	return 0;
}

/* An internal-pool block for the commit: written with the rest, raw or sealed. */
static int
wsp_ip_put(struct apfs_wtx *w, uint64_t addr, const uint8_t *data, bool raw);

/*
 * The commit's part: release what the transaction freed, then every changed bitmap and CIB
 * (and cib-address block) to new internal-pool blocks, the pool's bitmap to its next ring
 * slot, and the spaceman object updated in memory for the checkpoint.
 */
int
wsp_commit(struct apfs_wtx *w)
{
	struct wspace *sp = &w->sp;
	uint8_t *blk = NULL;
	int error = 0;

	for (uint32_t i = 0; i < sp->nfreed; i++) {
		uint64_t addr = sp->freed[i].addr, count = sp->freed[i].count;

		while (count > 0) {
			struct wchunk *ch = wsp_chunk_of(w, addr, 1);
			uint64_t here;

			if (ch == NULL) {
				apfs_log("write: spaceman commit out-of-range freed block %llu (+%llu)\n",
				    (unsigned long long)addr, (unsigned long long)count);
				return EIO;
			}
			here = ch->addr + ch->blocks - addr;
			if (here > count) {
				here = count;
			}
			error = wsp_bitmap(w, ch);
			if (error) {
				return error;
			}
			wsp_mark(w, ch, (uint32_t)(addr - ch->addr), (uint32_t)here, false);
			addr += here;
			count -= here;
		}
	}
	sp->nfreed = 0;

	blk = apfs_alloc(w->bs);
	if (blk == NULL) {
		return ENOMEM;
	}
	for (uint64_t c = 0; c < sp->chunk_count; c++) {
		struct wchunk *ch = &sp->chunks[c];
		uint64_t naddr;

		if (!ch->dirty) {
			continue;
		}
		error = wsp_ip_alloc(w, &naddr);
		if (error == 0) {
			error = wsp_ip_put(w, naddr, ch->bitmap, true);
		}
		if (error == 0) {
			error = wsp_ip_free_later(w, ch->bitmap_addr);
		}
		if (error) {
			goto out;
		}
		ch->bitmap_addr = naddr;
		ch->xid = w->xid;
		ch->dirty = false;
	}
	bool cabs_dirty = false;

	for (uint32_t c = 0; c < sp->cib_count; c++) {
		uint32_t first = c * sp->per_cib, n = sp->per_cib;
		uint64_t naddr;

		if (!sp->cib_dirty[c]) {
			continue;
		}
		if (first + n > sp->chunk_count) {
			n = (uint32_t)(sp->chunk_count - first);
		}
		memset(blk, 0, w->bs);
		w_put_le32(blk + 32, c);
		w_put_le32(blk + 36, n);
		for (uint32_t i = 0; i < n; i++) {
			const struct wchunk *ch = &sp->chunks[first + i];
			uint8_t *e = blk + 40 + 32 * i;

			w_put_le64(e, ch->xid);
			w_put_le64(e + 8, ch->addr);
			w_put_le32(e + 16, ch->blocks);
			w_put_le32(e + 20, ch->free);
			w_put_le64(e + 24, ch->bitmap_addr);
		}
		error = wsp_ip_alloc(w, &naddr);
		if (error) {
			goto out;
		}
		w_put_le64(blk + 8, naddr);
		w_put_le64(blk + 16, w->xid);
		w_put_le32(blk + 24, APFS_OBJ_PHYSICAL | APFS_OBJECT_TYPE_CIB);
		w_put_le32(blk + 28, 0);
		error = wsp_ip_put(w, naddr, blk, false);
		if (error == 0) {
			error = wsp_ip_free_later(w, sp->cib_addr[c]);
		}
		if (error) {
			goto out;
		}
		sp->cib_addr[c] = naddr;
		sp->cib_dirty[c] = false;
		cabs_dirty = true;
	}
	uint32_t off = w_le32(sp->sm + SM_ADDR_OFFSET);

	if (sp->cab_count == 0) {
		for (uint32_t c = 0; c < sp->cib_count; c++) {
			w_put_le64(sp->sm + off + 8 * c, sp->cib_addr[c]);
		}
	} else if (cabs_dirty) {
		for (uint32_t a = 0; a < sp->cab_count; a++) {
			uint32_t first = a * sp->per_cab, n = sp->per_cab;
			uint64_t naddr;

			if (first + n > sp->cib_count) {
				n = sp->cib_count - first;
			}
			memset(blk, 0, w->bs);
			w_put_le32(blk + 32, a);
			w_put_le32(blk + 36, n);
			for (uint32_t i = 0; i < n; i++) {
				w_put_le64(blk + 40 + 8 * i, sp->cib_addr[first + i]);
			}
			error = wsp_ip_alloc(w, &naddr);
			if (error) {
				goto out;
			}
			w_put_le64(blk + 8, naddr);
			w_put_le64(blk + 16, w->xid);
			w_put_le32(blk + 24, APFS_OBJ_PHYSICAL | APFS_OBJECT_TYPE_CAB);
			w_put_le32(blk + 28, 0);
			error = wsp_ip_put(w, naddr, blk, false);
			if (error == 0) {
				error = wsp_ip_free_later(w, sp->cab_addr[a]);
			}
			if (error) {
				goto out;
			}
			sp->cab_addr[a] = naddr;
			w_put_le64(sp->sm + off + 8 * a, naddr);
		}
	}

	/* the old copies are free in the pool's new bitmap: nothing allocated after this */
	for (uint32_t i = 0; i < sp->nip_freed; i++) {
		bit_set(sp->ip_bm, (uint32_t)(sp->ip_freed[i] - sp->ip_base), false);
	}
	sp->nip_freed = 0;

	/* the pool's bitmap into a free slot of its ring; the slot it was in joins the free list */
	{
		uint32_t next_off = w_le32(sp->sm + SM_IP_NEXT_OFF);
		uint32_t bm_off = w_le32(sp->sm + SM_IP_BITMAP_OFF);
		uint16_t head = w_le16(sp->sm + SM_IP_FREE_HEAD);
		uint16_t tail = w_le16(sp->sm + SM_IP_FREE_TAIL);
		uint16_t old = w_le16(sp->sm + bm_off);
		uint16_t new_head;

		if (head >= sp->ip_bm_blocks || tail >= sp->ip_bm_blocks ||
		    old >= sp->ip_bm_blocks || head == old) {
			apfs_log("write: spaceman ip bitmap ring exhausted or corrupt (h=%u t=%u old=%u n=%u)\n",
			    head, tail, old, sp->ip_bm_blocks);
			error = EIO;
			goto out;
		}
		if (head == tail) {
			/* 2-slot ring (singleton free list): old becomes the sole free slot. */
			new_head = old;
			w_put_le16(sp->sm + next_off + 2 * head, 0xffff);
			w_put_le16(sp->sm + next_off + 2 * old, 0xffff);
		} else {
			uint16_t after = w_le16(sp->sm + next_off + 2 * head);

			if (after >= sp->ip_bm_blocks || after == head || after == old) {
				apfs_log("write: spaceman ip bitmap ring next link corrupt (h=%u after=%u n=%u)\n",
				    head, after, sp->ip_bm_blocks);
				error = EIO;
				goto out;
			}
			new_head = after;
			w_put_le16(sp->sm + next_off + 2 * head, 0xffff);
			w_put_le16(sp->sm + next_off + 2 * tail, old);
			w_put_le16(sp->sm + next_off + 2 * old, 0xffff);
		}
		w_put_le16(sp->sm + SM_IP_FREE_HEAD, new_head);
		w_put_le16(sp->sm + SM_IP_FREE_TAIL, old);
		w_put_le16(sp->sm + bm_off, head);
		w_put_le64(sp->sm + w_le32(sp->sm + SM_IP_XID_OFF), w->xid);
		error = wsp_ip_put(w, sp->ip_bm_base + head, sp->ip_bm, true);
		if (error) {
			goto out;
		}
	}
	w_put_le64(sp->sm + SM_FREE_COUNT, sp->free_count);
	w_put_le64(sp->sm + 8, sp->sm_oid);
	w_put_le64(sp->sm + 16, w->xid);
	w_put_le32(sp->sm + 24, APFS_OBJ_EPHEMERAL | APFS_OBJECT_TYPE_SPACEMAN);
	w_put_le32(sp->sm + 28, 0);
out:
	apfs_free(blk, w->bs);
	return error;
}

#if !defined(KERNEL) && defined(APFS_DISPOSABLE_GROWTH)
/*
 * Host-only, for a disposable, dedicated copy of a single container. The caller
 * owns the whole backing store, including the new tail, and discards that copy on
 * failure. In particular a device length alone never establishes that contract
 * on a mounted system. Keep the old geometry and allocator intact until commit.
 */
int
apfs_w_expand_disposable(struct apfs_wtx *w, uint64_t new_blocks)
{
	if (w == NULL || w->nx == NULL || w->bs == 0 || new_blocks == 0) {
		return EINVAL;
	}
	struct apfs_nx *nx = w->nx;
	struct wspace *sp = &w->sp;
	if (w->broken || !nx->writable || nx->dev.read == NULL ||
	    nx->dev.write == NULL || nx->dev.flush == NULL) {
		return EROFS;
	}
	if (w->open || w->nblk != 0 || nx->view_xid != 0 || sp->nfreed != 0 ||
	    sp->nip_freed != 0 || w->place != 0 || w->alloc_end != 0) {
		return EBUSY;
	}
	if (nx->dev.size == 0 || nx->dev.size % w->bs != 0 ||
	    new_blocks != nx->dev.size / w->bs || new_blocks <= sp->block_count) {
		return EINVAL;
	}
	if (w->bs != APFS_NX_MINIMUM_BLOCK_SIZE || nx->block_size != w->bs ||
	    sp->sm_size != w->bs || sp->block_count == 0 || sp->ip_blocks > (uint64_t)w->bs * 8 ||
	    nx->block_count != sp->block_count || w_le64(w->nxsb + 40) != sp->block_count ||
	    w_le64(w->nxsb + 16) != nx->xid || nx->xid >= UINT64_MAX - 1 ||
	    sp->free_count > sp->block_count || sp->per_chunk != w->bs * 8 ||
	    sp->per_cib == 0 || sp->per_cib > (w->bs - 40) / 32 ||
	    sp->chunk_count != 1 + (sp->block_count - 1) / sp->per_chunk ||
	    sp->cib_count != 1 + (sp->chunk_count - 1) / sp->per_cib) {
		return EIO;
	}

	uint64_t chunks = 1 + (new_blocks - 1) / sp->per_chunk;
	uint64_t cibs = 1 + (chunks - 1) / sp->per_cib;
	uint64_t cabs = 0;
	if (sp->cab_count != 0) {
		if (sp->per_cab == 0 || sp->per_cab > (w->bs - 40) / 8 ||
		    sp->cab_count != 1 + (sp->cib_count - 1) / sp->per_cab) {
			return EIO;
		}
		cabs = 1 + (cibs - 1) / sp->per_cab;
	}

	/* Only the trailing address table may grow. Never cover the pool's ring. */
	uint32_t off = w_le32(sp->sm + SM_ADDR_OFFSET);
	if (off < SM_IP_NEXT_OFF + sizeof(uint32_t) || off > w->bs ||
	    (uint64_t)w_le32(sp->sm + SM_IP_XID_OFF) + 8 > off ||
	    (uint64_t)w_le32(sp->sm + SM_IP_BITMAP_OFF) + 2 > off ||
	    (uint64_t)w_le32(sp->sm + SM_IP_NEXT_OFF) + 2ULL * sp->ip_bm_blocks > off) {
		return EOPNOTSUPP;
	}
	/*
	 * The volume COW may dirty old chunks too. Reserve a full replacement
	 * generation, including the previously partial CIB and every CAB. Pool
	 * blocks from the previous checkpoint cannot be reused during this one.
	 */
	if ((cabs != 0 ? cabs : cibs) > (w->bs - off) / 8 ||
	    chunks + cibs + cabs > wsp_ip_free_blocks(w)) {
		return ENOSPC;
	}
	for (uint64_t i = 0; i < sp->chunk_count; i++) {
		const struct wchunk *ch = &sp->chunks[i];
		uint64_t remaining = sp->block_count - i * sp->per_chunk;
		if (ch->dirty || sp->cib_dirty[i / sp->per_cib] ||
		    ch->addr != i * sp->per_chunk ||
		    ch->blocks != (remaining < sp->per_chunk ? remaining : sp->per_chunk) ||
		    ch->free > ch->blocks) {
			return EIO;
		}
	}

	/* Copy all mutable metadata. Clean chunk bitmaps can be reread lazily. */
	struct wspace next = *sp;
	next.freed = NULL;
	next.freed_cap = 0;
	next.ip_freed = NULL;
	next.ip_freed_cap = 0;
	next.block_count = new_blocks;
	next.chunk_count = chunks;
	next.cib_count = (uint32_t)cibs;
	next.cab_count = (uint32_t)cabs;
	next.free_count += new_blocks - sp->block_count;
	next.chunks = apfs_alloc(chunks * sizeof(*next.chunks));
	next.cib_addr = apfs_alloc(cibs * sizeof(*next.cib_addr));
	next.cib_dirty = apfs_alloc(cibs * sizeof(*next.cib_dirty));
	next.cab_addr = cabs ? apfs_alloc(cabs * sizeof(*next.cab_addr)) : NULL;
	next.sm = apfs_alloc(w->bs);
	next.ip_bm = apfs_alloc(w->bs);
	uint8_t *sb = apfs_alloc(w->bs);
	int error = ENOMEM;
	if (next.chunks == NULL || next.cib_addr == NULL || next.cib_dirty == NULL ||
	    (cabs && next.cab_addr == NULL) || next.sm == NULL || next.ip_bm == NULL || sb == NULL) {
		goto done;
	}
	memcpy(sb, w->nxsb, w->bs);
	memcpy(next.sm, sp->sm, w->bs);
	memcpy(next.ip_bm, sp->ip_bm, w->bs);
	memcpy(next.cib_addr, sp->cib_addr, sp->cib_count * sizeof(*sp->cib_addr));
	if (cabs) {
		memcpy(next.cab_addr, sp->cab_addr, sp->cab_count * sizeof(*sp->cab_addr));
	}
	for (uint64_t i = 0; i < sp->chunk_count; i++) {
		next.chunks[i] = sp->chunks[i];
		next.chunks[i].bitmap = NULL;
	}
	for (uint64_t i = sp->chunk_count - 1; i < chunks; i++) {
		struct wchunk *ch = &next.chunks[i];
		ch->addr = i * sp->per_chunk;
		uint64_t rem = new_blocks - ch->addr;
		uint32_t want = (uint32_t)(rem < sp->per_chunk ? rem : sp->per_chunk);
		if (want == ch->blocks) {
			continue;
		}
		error = wsp_bitmap(w, ch);
		if (error) {
			goto done;
		}
		for (uint32_t bit = ch->blocks; bit < want; bit++) {
			bit_set(ch->bitmap, bit, false);
		}
		ch->free += want - ch->blocks;
		ch->blocks = want;
		ch->dirty = true;
		next.cib_dirty[i / sp->per_cib] = true;
	}

	w_put_le64(next.sm + 48, new_blocks);
	w_put_le64(next.sm + SM_CHUNK_COUNT, chunks);
	w_put_le32(next.sm + SM_CIB_COUNT, next.cib_count);
	w_put_le32(next.sm + SM_CAB_COUNT, next.cab_count);
	w_put_le64(next.sm + SM_FREE_COUNT, next.free_count);
	w_put_le64(sb + 40, new_blocks);

	/* Begin against the old view, never in the middle of someone else's tx. */
	error = wtx_begin(w);
	if (error) {
		goto done;
	}
	struct wspace old = *sp;
	uint8_t *old_sb = w->nxsb;
	*sp = next;
	w->nxsb = sb;
	nx->block_count = new_blocks;
	w->ops++;
	error = apfs_wtx_commit(w);
	if (error) {
		/* Commit poisoned the handle. Restore geometry, not writability.
		 * The disposable backing copy itself must not be published. */
		next = *sp;
		*sp = old;
		w->nxsb = old_sb;
		nx->block_count = old.block_count;
	} else {
		next = old;
		sb = old_sb;
	}
done:
	wsp_release(&next, w->bs);
	if (sb != NULL) {
		apfs_free(sb, w->bs);
	}
	return error;
}
#endif /* host-only disposable copy */
