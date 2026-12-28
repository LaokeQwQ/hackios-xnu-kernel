#!/usr/bin/env python3
"""Host ASan+UBSan real-volume APFS fault-injection suite (S1/S9/S35).

Exercises the real production apfs_lib.c + apfs_write.c transaction engine on
disposable APFS images created by mkapfs.py under programmable media faults:
  1. Checkpoint metadata write EIO (pre-superblock): poison, state restore, clean re-open.
  2. Checkpoint pre-superblock flush EIO: poison, previous checkpoint intact on re-open.
  3. Checkpoint container-superblock write EIO: poison, previous checkpoint intact on re-open.
  4. Checkpoint post-superblock flush EIO: poison, zero leaked dirty blocks, nx->writable=false.
  5. Disposable-volume ENOSPC exhaustion & recovery without poisoning the mount.
  6. Real-volume apfs_wtx_discard_solo() round-trip with B-tree CoW rollback + clean next commit.
  7. Mid-apfs_w_write() data-block write EIO poisons dirty transaction instead of leaking extents.
  8. 2-slot IP bitmap ring (head == tail) multi-commit rotation + corrupt ring EIO fail-closed.
  9. Clone isolation and rollback of an unlink followed by a write into the surviving clone.
"""
import os
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
APFS_DIR = ROOT / "xnu/files/bsd/miscfs/apfs"
TOOLS_APFS = ROOT / "tools/apfs"
if not (TOOLS_APFS / "mkapfs.py").is_file():
    TOOLS_APFS = ROOT.parent / "hackios-xnu-userland/tools/apfs"

HARNESS = r"""
#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include "apfs_write.h"
#include "apfs_wtx.h"

struct fault_dev {
	uint8_t *img;
	size_t   size;
	uint64_t write_calls;
	uint64_t flush_calls;
	uint64_t fail_write_on;   /* 1-based write call index to fail with EIO, 0 = none */
	uint64_t fail_flush_on;   /* 1-based flush call index to fail with EIO, 0 = none */
	uint64_t fail_addr_off;   /* exact byte offset to fail write on, UINT64_MAX = none */
	bool     fail_next_write;
};

static int fdev_read(void *ctx, uint64_t off, void *buf, size_t len) {
	struct fault_dev *d = ctx;
	if (off + len < off || off + len > d->size) {
		return EIO;
	}
	memcpy(buf, d->img + off, len);
	return 0;
}

static int fdev_write(void *ctx, uint64_t off, const void *buf, size_t len) {
	struct fault_dev *d = ctx;
	if (off + len < off || off + len > d->size) {
		return EIO;
	}
	d->write_calls++;
	if (d->fail_next_write) {
		d->fail_next_write = false;
		return EIO;
	}
	if (d->fail_write_on != 0 && d->write_calls == d->fail_write_on) {
		return EIO;
	}
	if (d->fail_addr_off != UINT64_MAX && off <= d->fail_addr_off && d->fail_addr_off < off + len) {
		return EIO;
	}
	memcpy(d->img + off, buf, len);
	return 0;
}

static int fdev_flush(void *ctx) {
	struct fault_dev *d = ctx;
	d->flush_calls++;
	if (d->fail_flush_on != 0 && d->flush_calls == d->fail_flush_on) {
		return EIO;
	}
	return 0;
}

static uint8_t *load_file(const char *path, size_t *sz_out) {
	int fd = open(path, O_RDONLY);
	assert(fd >= 0);
	struct stat st;
	assert(fstat(fd, &st) == 0 && st.st_size > 0);
	uint8_t *buf = malloc((size_t)st.st_size);
	assert(buf != NULL);
	ssize_t n = pread(fd, buf, (size_t)st.st_size, 0);
	assert(n == st.st_size);
	close(fd);
	*sz_out = (size_t)st.st_size;
	return buf;
}

static void init_fdev(struct fault_dev *fd, const uint8_t *seed, size_t sz) {
	memset(fd, 0, sizeof(*fd));
	fd->img = malloc(sz);
	assert(fd->img != NULL);
	memcpy(fd->img, seed, sz);
	fd->size = sz;
	fd->fail_addr_off = UINT64_MAX;
}

static struct apfs_dev make_dev(struct fault_dev *fd) {
	return (struct apfs_dev){
		.ctx = fd,
		.size = fd->size,
		.read = fdev_read,
		.write = fdev_write,
		.flush = fdev_flush,
	};
}

static void verify_file_bytes(struct apfs_vol *vol, const char *name, const char *expect, size_t len) {
	uint64_t fid = 0;
	uint8_t dt = 0;
	assert(apfs_lookup(vol, APFS_ROOT_DIR_INO_NUM, name, strlen(name), &fid, &dt) == 0);
	struct apfs_inode ino;
	assert(apfs_inode_get(vol, fid, &ino) == 0);
	assert(ino.size == len);
	uint8_t *buf = calloc(1, len ? len : 1);
	assert(buf != NULL);
	size_t out = 0;
	assert(apfs_read_file(vol, &ino, NULL, 0, buf, len, &out) == 0);
	assert(out == len && memcmp(buf, expect, len) == 0);
	free(buf);
}

static void verify_absent(struct apfs_vol *vol, const char *name) {
	uint64_t fid = 0;
	uint8_t dt = 0;
	assert(apfs_lookup(vol, APFS_ROOT_DIR_INO_NUM, name, strlen(name), &fid, &dt) == ENOENT);
}

/* Prepare a volume with committed "base.txt" + "keep.txt", then open tx 2 with mutations
 * (create "uncommitted.txt", remove "keep.txt", and extend "base.txt" into new blocks). */
static void setup_base_and_tx2(struct fault_dev *fd, struct apfs_nx *nx, struct apfs_vol *vol,
    struct apfs_wtx **wout, uint64_t *base_id_out, uint64_t *free_before_tx2) {
	struct apfs_dev dev = make_dev(fd);
	assert(apfs_nx_open(nx, &dev) == 0);
	assert(apfs_vol_open(nx, 0, vol) == 0);
	assert(apfs_wtx_attach(vol, wout) == 0);
	struct apfs_wtx *w = *wout;

	struct apfs_wnew fspec = { .mode = APFS_S_IFREG | 0644 };
	uint64_t base_id = 0, keep_id = 0;
	assert(apfs_w_create(w, APFS_ROOT_DIR_INO_NUM, "base.txt", 8, &fspec, &base_id) == 0);
	assert(apfs_w_write(w, base_id, 0, "checkpoint-one", 14) == 0);
	assert(apfs_w_create(w, APFS_ROOT_DIR_INO_NUM, "keep.txt", 8, &fspec, &keep_id) == 0);
	assert(apfs_w_write(w, keep_id, 0, "must-survive", 12) == 0);
	assert(apfs_wtx_commit(w) == 0);
	*base_id_out = base_id;
	*free_before_tx2 = w->sp.free_count;

	/* Tx 2: create a file, delete keep.txt, and append a new block to base.txt (uncommitted). */
	uint64_t tmp_id = 0, rem_id = 0;
	bool gone = false;
	assert(apfs_w_create(w, APFS_ROOT_DIR_INO_NUM, "uncommitted.txt", 15, &fspec, &tmp_id) == 0);
	uint8_t payload[8192];
	memset(payload, 0x5a, sizeof(payload));
	assert(apfs_w_write(w, tmp_id, 0, payload, sizeof(payload)) == 0);
	assert(apfs_w_remove(w, APFS_ROOT_DIR_INO_NUM, "keep.txt", 8, false, false, &rem_id, &gone) == 0);
	assert(gone && rem_id == keep_id);
	assert(apfs_w_write(w, base_id, 4096, payload, 4096) == 0);
	assert(apfs_wtx_dirty(w));
}

static void assert_poisoned_restored_to_base(struct fault_dev *fd, struct apfs_nx *nx,
    struct apfs_vol *vol, struct apfs_wtx *w, uint64_t free_before_tx2, bool check_disk_base) {
	assert(apfs_wtx_broken(w));
	assert(!apfs_wtx_dirty(w));
	assert(w->nblk == 0);
	assert(!nx->writable);
	assert(nx->view_xid == 0);
	assert(w->sp.nfreed == 0 && w->sp.nip_freed == 0);
	assert(w->sp.free_count == free_before_tx2);
	assert(w->fs.root == vol->tree.root);
	assert(w->omap.root == vol->omap.tree.root);
	assert(w->eref.root == vol->extentref_oid);
	assert(w->nx_omap.root == nx->omap.tree.root);
	/* In-memory read-only fallback view must cleanly see checkpoint 1! */
	verify_file_bytes(vol, "base.txt", "checkpoint-one", 14);
	verify_file_bytes(vol, "keep.txt", "must-survive", 12);
	verify_absent(vol, "uncommitted.txt");

	apfs_wtx_detach(w);
	apfs_nx_close(nx);

	if (check_disk_base) {
		/* Fresh re-open from disk must also see exact checkpoint 1! */
		struct apfs_nx nx2;
		struct apfs_vol vol2;
		struct apfs_dev dev2 = make_dev(fd);
		assert(apfs_nx_open(&nx2, &dev2) == 0);
		assert(apfs_vol_open(&nx2, 0, &vol2) == 0);
		verify_file_bytes(&vol2, "base.txt", "checkpoint-one", 14);
		verify_file_bytes(&vol2, "keep.txt", "must-survive", 12);
		verify_absent(&vol2, "uncommitted.txt");
		apfs_nx_close(&nx2);
	}
}

static void test_checkpoint_faults(const uint8_t *seed, size_t sz) {
	/* 1. Metadata/data write EIO during wtx_write_all (before flush #1 and superblock). */
	{
		struct fault_dev fd;
		struct apfs_nx nx;
		struct apfs_vol vol;
		struct apfs_wtx *w = NULL;
		uint64_t base_id = 0, free0 = 0;
		init_fdev(&fd, seed, sz);
		setup_base_and_tx2(&fd, &nx, &vol, &w, &base_id, &free0);
		fd.write_calls = 0;
		fd.fail_write_on = 1;
		assert(apfs_wtx_commit(w) == EIO);
		assert_poisoned_restored_to_base(&fd, &nx, &vol, w, free0, true);
		free(fd.img);
	}

	/* 2. Pre-superblock flush EIO (flush #1 fails after all metadata blocks wrote). */
	{
		struct fault_dev fd;
		struct apfs_nx nx;
		struct apfs_vol vol;
		struct apfs_wtx *w = NULL;
		uint64_t base_id = 0, free0 = 0;
		init_fdev(&fd, seed, sz);
		setup_base_and_tx2(&fd, &nx, &vol, &w, &base_id, &free0);
		fd.flush_calls = 0;
		fd.fail_flush_on = 1;
		assert(apfs_wtx_commit(w) == EIO);
		assert_poisoned_restored_to_base(&fd, &nx, &vol, w, free0, true);
		free(fd.img);
	}

	/* 3. Exact container-superblock ring write EIO (ck.sb_addr fails after flush #1). */
	{
		struct fault_dev fd;
		struct apfs_nx nx;
		struct apfs_vol vol;
		struct apfs_wtx *w = NULL;
		uint64_t base_id = 0, free0 = 0;
		init_fdev(&fd, seed, sz);
		setup_base_and_tx2(&fd, &nx, &vol, &w, &base_id, &free0);
		uint32_t desc_idx = nx.xp_desc_next % nx.xp_desc_blocks;
		uint64_t sb_blk = nx.xp_desc_base + (desc_idx + 1) % nx.xp_desc_blocks;
		fd.fail_addr_off = sb_blk * (uint64_t)w->bs;
		assert(apfs_wtx_commit(w) == EIO);
		assert_poisoned_restored_to_base(&fd, &nx, &vol, w, free0, true);
		free(fd.img);
	}

	/* 4. Post-superblock flush EIO (flush #2 fails). Must still poison cleanly and drop dirty blocks. */
	{
		struct fault_dev fd;
		struct apfs_nx nx;
		struct apfs_vol vol;
		struct apfs_wtx *w = NULL;
		uint64_t base_id = 0, free0 = 0;
		init_fdev(&fd, seed, sz);
		setup_base_and_tx2(&fd, &nx, &vol, &w, &base_id, &free0);
		fd.flush_calls = 0;
		fd.fail_flush_on = 2;
		assert(apfs_wtx_commit(w) == EIO);
		assert_poisoned_restored_to_base(&fd, &nx, &vol, w, free0, false);
		free(fd.img);
	}
}

static void test_real_enospc_and_recovery(const uint8_t *small_seed, size_t small_sz) {
	/* 5. Disposable small volume (512 blocks): hit ENOSPC cleanly without poisoning, delete & recover. */
	struct fault_dev fd;
	struct apfs_nx nx;
	struct apfs_vol vol;
	struct apfs_wtx *w = NULL;
	init_fdev(&fd, small_seed, small_sz);
	struct apfs_dev dev = make_dev(&fd);
	assert(apfs_nx_open(&nx, &dev) == 0);
	assert(apfs_vol_open(&nx, 0, &vol) == 0);
	assert(apfs_wtx_attach(&vol, &w) == 0);

	uint64_t initial_free = apfs_wtx_free_blocks(w);
	assert(initial_free > 16);

	struct apfs_wnew fspec = { .mode = APFS_S_IFREG | 0644 };
	uint64_t fid = 0;
	assert(apfs_w_create(w, APFS_ROOT_DIR_INO_NUM, "fill.bin", 8, &fspec, &fid) == 0);

	/* Write 16 KiB chunks until ENOSPC hits cleanly. */
	uint8_t chunk[16384];
	memset(chunk, 0x33, sizeof(chunk));
	uint64_t written = 0;
	int err = 0;
	for (int iter = 0; iter < 512; iter++) {
		err = apfs_w_write(w, fid, written, chunk, sizeof(chunk));
		if (err != 0) {
			break;
		}
		written += sizeof(chunk);
		assert(apfs_wtx_commit(w) == 0);
	}
	assert(err == ENOSPC);
	assert(!apfs_wtx_broken(w));
	assert(written > 0);

	/* Now remove fill.bin, commit, and verify space is reclaimed and new writes succeed! */
	uint64_t rem_id = 0;
	bool gone = false;
	assert(apfs_w_remove(w, APFS_ROOT_DIR_INO_NUM, "fill.bin", 8, false, false, &rem_id, &gone) == 0);
	assert(gone && rem_id == fid);
	assert(apfs_wtx_commit(w) == 0);
	assert(apfs_wtx_free_blocks(w) + 8 >= initial_free);

	uint64_t ok_id = 0;
	assert(apfs_w_create(w, APFS_ROOT_DIR_INO_NUM, "after.txt", 9, &fspec, &ok_id) == 0);
	assert(apfs_w_write(w, ok_id, 0, "recovered-ok", 12) == 0);
	assert(apfs_wtx_commit(w) == 0);
	apfs_wtx_detach(w);
	apfs_nx_close(&nx);

	/* Fresh re-open confirms clean recovery. */
	assert(apfs_nx_open(&nx, &dev) == 0);
	assert(apfs_vol_open(&nx, 0, &vol) == 0);
	verify_absent(&vol, "fill.bin");
	verify_file_bytes(&vol, "after.txt", "recovered-ok", 12);
	apfs_nx_close(&nx);
	free(fd.img);
}

static void test_real_discard_solo_and_mid_write_eio(const uint8_t *seed, size_t sz) {
	/* 6. Real-volume apfs_wtx_discard_solo() round-trip on real B-tree CoW blocks. */
	struct fault_dev fd;
	struct apfs_nx nx;
	struct apfs_vol vol;
	struct apfs_wtx *w = NULL;
	init_fdev(&fd, seed, sz);
	struct apfs_dev dev = make_dev(&fd);
	assert(apfs_nx_open(&nx, &dev) == 0);
	assert(apfs_vol_open(&nx, 0, &vol) == 0);
	assert(apfs_wtx_attach(&vol, &w) == 0);

	struct apfs_wnew fspec = { .mode = APFS_S_IFREG | 0644 };
	uint64_t fid = 0;
	assert(apfs_w_create(w, APFS_ROOT_DIR_INO_NUM, "solo.bin", 8, &fspec, &fid) == 0);
	assert(apfs_w_write(w, fid, 0, "initial", 7) == 0);
	assert(apfs_wtx_commit(w) == 0);

	uint64_t free_clean = w->sp.free_count;
	assert(!apfs_wtx_dirty(w));
	assert(apfs_w_truncate(w, fid, 65536) == 0);
	uint64_t ops_after = apfs_wtx_ops(w);
	assert(apfs_wtx_dirty(w) && w->nblk > 0);
	assert(apfs_wtx_discard_solo(w, ops_after));
	assert(!apfs_wtx_dirty(w) && !apfs_wtx_broken(w) && w->nblk == 0);
	assert(w->sp.free_count == free_clean);
	for (uint64_t c = 0; c < w->sp.chunk_count; c++) {
		assert(!w->sp.chunks[c].dirty);
	}
	verify_file_bytes(&vol, "solo.bin", "initial", 7);

	/* Subsequent real write + commit after discard_solo must succeed and persist cleanly! */
	assert(apfs_w_write(w, fid, 0, "updated-ok", 10) == 0);
	assert(apfs_wtx_commit(w) == 0);
	verify_file_bytes(&vol, "solo.bin", "updated-ok", 10);

	/* 7. Mid-apfs_w_write() dev.write EIO must poison the transaction (not leave half-written extents). */
	fd.fail_next_write = true;
	assert(apfs_w_write(w, fid, 0, "WILL-FAIL-DATA-WRITE", 20) == EIO);
	assert(apfs_wtx_broken(w) && !apfs_wtx_dirty(w) && w->nblk == 0 && !nx.writable);
	verify_file_bytes(&vol, "solo.bin", "updated-ok", 10);

	apfs_wtx_detach(w);
	apfs_nx_close(&nx);
	free(fd.img);
}

static void test_two_slot_ip_ring_and_corrupt_ring(const uint8_t *seed, size_t sz) {
	/* 8. 2-slot IP bitmap ring (head == tail): 5 consecutive commits without ASan OOB, then corrupt ring EIO. */
	struct fault_dev fd;
	struct apfs_nx nx;
	struct apfs_vol vol;
	struct apfs_wtx *w = NULL;
	init_fdev(&fd, seed, sz);
	struct apfs_dev dev = make_dev(&fd);
	assert(apfs_nx_open(&nx, &dev) == 0);
	assert(apfs_vol_open(&nx, 0, &vol) == 0);
	assert(apfs_wtx_attach(&vol, &w) == 0);

	/* Shrink spaceman IP bitmap ring in-memory to 2 slots (old=0, head=1, tail=1, next[0]=next[1]=0xffff). */
	struct wspace *sp = &w->sp;
	assert(sp->ip_bm_blocks >= 2);
	uint32_t next_off = (uint32_t)sp->sm[332] | ((uint32_t)sp->sm[333] << 8) |
	    ((uint32_t)sp->sm[334] << 16) | ((uint32_t)sp->sm[335] << 24);
	uint32_t bm_off = (uint32_t)sp->sm[328] | ((uint32_t)sp->sm[329] << 8) |
	    ((uint32_t)sp->sm[330] << 16) | ((uint32_t)sp->sm[331] << 24);
	sp->ip_bm_blocks = 2;
	sp->sm[164] = 2; sp->sm[165] = 0; sp->sm[166] = 0; sp->sm[167] = 0;
	sp->sm[bm_off] = 0; sp->sm[bm_off + 1] = 0;         /* active slot 0 */
	sp->sm[320] = 1; sp->sm[321] = 0;                   /* free head = 1 */
	sp->sm[322] = 1; sp->sm[323] = 0;                   /* free tail = 1 (singleton!) */
	sp->sm[next_off + 0] = 0xff; sp->sm[next_off + 1] = 0xff;
	sp->sm[next_off + 2] = 0xff; sp->sm[next_off + 3] = 0xff;

	struct apfs_wnew fspec = { .mode = APFS_S_IFREG | 0644 };
	for (int round = 0; round < 5; round++) {
		char nm[32];
		snprintf(nm, sizeof(nm), "ring_%d.txt", round);
		uint64_t fid = 0;
		assert(apfs_w_create(w, APFS_ROOT_DIR_INO_NUM, nm, strlen(nm), &fspec, &fid) == 0);
		assert(apfs_w_write(w, fid, 0, nm, strlen(nm)) == 0);
		assert(apfs_wtx_commit(w) == 0);
		uint16_t cur_slot = (uint16_t)(sp->sm[bm_off] | (sp->sm[bm_off + 1] << 8));
		uint16_t cur_head = (uint16_t)(sp->sm[320] | (sp->sm[321] << 8));
		uint16_t cur_tail = (uint16_t)(sp->sm[322] | (sp->sm[323] << 8));
		assert(cur_slot < 2 && cur_head < 2 && cur_tail < 2 && cur_head == cur_tail && cur_head != cur_slot);
	}

	/* Inject corrupt free-head = 0xffff: wsp_commit must fail closed with EIO (zero heap OOB read). */
	uint64_t bad_id = 0;
	assert(apfs_w_create(w, APFS_ROOT_DIR_INO_NUM, "corrupt.txt", 11, &fspec, &bad_id) == 0);
	sp->sm[320] = 0xff; sp->sm[321] = 0xff;
	assert(apfs_wtx_commit(w) == EIO);
	assert(apfs_wtx_broken(w));

	apfs_wtx_detach(w);
	apfs_nx_close(&nx);

	/* Re-open verifies all 5 pre-corruption ring commits survived intact! */
	assert(apfs_nx_open(&nx, &dev) == 0);
	assert(apfs_vol_open(&nx, 0, &vol) == 0);
	for (int round = 0; round < 5; round++) {
		char nm[32];
		snprintf(nm, sizeof(nm), "ring_%d.txt", round);
		verify_file_bytes(&vol, nm, nm, strlen(nm));
	}
	verify_absent(&vol, "corrupt.txt");
	apfs_nx_close(&nx);
	free(fd.img);
}

static uint64_t mapped_block(struct apfs_wtx *w, uint64_t id, uint64_t block) {
	uint64_t phys, run;
	assert(apfs_w_map(w, id, block * w->bs, w->bs, false, &phys, &run) == 0);
	assert(run >= w->bs);
	return phys;
}

/* The original still owns its blocks in the last checkpoint, even after its unlink
 * removed the second reference in memory. A failed commit must restore both views. */
static void test_clone_checkpoint(const uint8_t *seed, size_t sz) {
	struct fault_dev fd;
	struct apfs_nx nx;
	struct apfs_vol vol;
	struct apfs_wtx *w;
	init_fdev(&fd, seed, sz);
	struct apfs_dev dev = make_dev(&fd);
	assert(apfs_nx_open(&nx, &dev) == 0);
	assert(apfs_vol_open(&nx, 0, &vol) == 0);
	assert(apfs_wtx_attach(&vol, &w) == 0);

	enum { BS = 4096, LEN = 5 * BS };
	char original[LEN], modified[LEN];
	assert(w->bs == BS);
	for (size_t i = 0; i < LEN; i++) original[i] = (char)(i * 7 + i / BS);
	memset(original + 3 * BS, 0, BS); /* sparsely written below */
	struct apfs_wnew spec = { .mode = APFS_S_IFREG | 0644 };
	struct apfs_wattr attrs = { 0 };
	uint64_t src, dst, removed;
	bool gone;
	assert(apfs_w_create(w, APFS_ROOT_DIR_INO_NUM, "source", 6, &spec, &src) == 0);
	assert(apfs_w_write(w, src, 0, original, 3 * BS) == 0);
	assert(apfs_w_write(w, src, 4 * BS, original + 4 * BS, BS) == 0);
	const char *fork_name = "com.apple.ResourceFork";
	char fork_bytes[2 * BS + 1];
	size_t bytes_read;
	assert(apfs_w_setxattr(w, src, fork_name, original, sizeof(fork_bytes), APFS_WX_CREATE) == 0);
	assert(apfs_wtx_commit(w) == 0);

	uint64_t before = fd.write_calls;
	assert(apfs_w_clone(w, src, APFS_ROOT_DIR_INO_NUM, "clone", 5, &attrs, 0, &dst) == 0);
	assert(src != dst && fd.write_calls == before);
	assert(apfs_wtx_commit(w) == 0);
	for (unsigned i = 0; i < LEN / BS; i++) {
		uint64_t phys = mapped_block(w, src, i);
		assert((phys == 0) == (i == 3));
		assert(mapped_block(w, dst, i) == phys);
	}
	/* Out-of-line attributes share payload blocks but must not share stream IDs. */
	struct apfs_xattr src_xa, dst_xa;
	assert(apfs_xattr_lookup(&vol, src, fork_name, &src_xa) == 0);
	assert(apfs_xattr_lookup(&vol, dst, fork_name, &dst_xa) == 0);
	assert(src_xa.stream_id != 0 && dst_xa.stream_id != 0 && src_xa.stream_id != dst_xa.stream_id);
	assert(apfs_xattr_read(&vol, dst, fork_name, fork_bytes, sizeof(fork_bytes), &bytes_read) == 0);
	assert(bytes_read == sizeof(fork_bytes) && memcmp(fork_bytes, original, bytes_read) == 0);
	assert(apfs_w_rmxattr(w, dst, fork_name) == 0);
	/* A cross-block partial write detaches just the two touched blocks. */
	memcpy(modified, original, LEN);
	memcpy(modified + BS - 2, "edge", 4);
	assert(apfs_w_write(w, dst, BS - 2, "edge", 4) == 0);
	assert(apfs_wtx_commit(w) == 0);
	for (unsigned i = 0; i < LEN / BS; i++) {
		assert((mapped_block(w, src, i) == mapped_block(w, dst, i)) == (i >= 2));
	}
	verify_file_bytes(&vol, "source", original, LEN);
	verify_file_bytes(&vol, "clone", modified, LEN);

	/* Drop the source, then touch a formerly shared region before commit. */
	uint64_t shared = mapped_block(w, src, 4);
	assert(apfs_w_remove(w, APFS_ROOT_DIR_INO_NUM, "source", 6, false, false, &removed, &gone) == 0);
	assert(removed == src && gone);
	assert(apfs_w_write(w, dst, 4 * BS + 8, "lost", 4) == 0);
	assert(mapped_block(w, dst, 4) != shared);
	fd.fail_flush_on = fd.flush_calls + 1;
	assert(apfs_wtx_commit(w) == EIO);
	assert(apfs_wtx_broken(w) && !apfs_wtx_dirty(w) && !nx.writable);
	verify_file_bytes(&vol, "source", original, LEN);
	verify_file_bytes(&vol, "clone", modified, LEN);
	apfs_wtx_detach(w);
	apfs_nx_close(&nx);

	/* Re-open from the last checkpoint and complete a normal retry. */
	fd.fail_flush_on = 0;
	assert(apfs_nx_open(&nx, &dev) == 0);
	assert(apfs_vol_open(&nx, 0, &vol) == 0);
	assert(apfs_wtx_attach(&vol, &w) == 0);
	verify_file_bytes(&vol, "source", original, LEN);
	verify_file_bytes(&vol, "clone", modified, LEN);
	assert(mapped_block(w, dst, 4) == shared && mapped_block(w, src, 4) == shared);
	assert(apfs_xattr_lookup(&vol, dst, fork_name, &dst_xa) == ENOENT);
	assert(apfs_xattr_read(&vol, src, fork_name, fork_bytes, sizeof(fork_bytes), &bytes_read) == 0);
	assert(bytes_read == sizeof(fork_bytes) && memcmp(fork_bytes, original, bytes_read) == 0);
	assert(apfs_w_remove(w, APFS_ROOT_DIR_INO_NUM, "source", 6, false, false, &removed, &gone) == 0);
	assert(gone && removed == src);
	assert(apfs_w_write(w, dst, 4 * BS + 8, "kept", 4) == 0);
	memcpy(modified + 4 * BS + 8, "kept", 4);
	assert(apfs_wtx_commit(w) == 0);
	apfs_wtx_detach(w);
	apfs_nx_close(&nx);
	assert(apfs_nx_open(&nx, &dev) == 0);
	assert(apfs_vol_open(&nx, 0, &vol) == 0);
	verify_absent(&vol, "source");
	verify_file_bytes(&vol, "clone", modified, LEN);
	apfs_nx_close(&nx);
	free(fd.img);
	puts("S35 APFS shared clone, resource fork, partial writes, unlink rollback, reopen and retry passed");
}

int main(int argc, char **argv) {
	assert(argc == 3);
	size_t sz = 0, small_sz = 0;
	uint8_t *seed = load_file(argv[1], &sz);
	uint8_t *small_seed = load_file(argv[2], &small_sz);

	test_checkpoint_faults(seed, sz);
	test_clone_checkpoint(seed, sz);
	test_real_enospc_and_recovery(small_seed, small_sz);
	test_real_discard_solo_and_mid_write_eio(seed, sz);
	test_two_slot_ip_ring_and_corrupt_ring(seed, sz);

	free(seed);
	free(small_seed);
	puts("S1/S9 APFS real-volume fault-injection ASan+UBSan suite passed");
	return 0;
}
"""


def main() -> None:
    cc = os.environ.get("CC", "cc")
    asan_flags = ["-fsanitize=address,undefined", "-fno-omit-frame-pointer"]

    with tempfile.TemporaryDirectory() as tmpdir:
        tmp = Path(tmpdir)
        seed_dir = tmp / "seed"
        seed_dir.mkdir()
        img_std = tmp / "std.apfs"
        img_small = tmp / "small.apfs"
        subprocess.run([
            sys.executable, str(TOOLS_APFS / "mkapfs.py"),
            "-o", str(img_std), "--blocks", "2048", f"data={seed_dir}",
        ], check=True)
        subprocess.run([
            sys.executable, str(TOOLS_APFS / "mkapfs.py"),
            "-o", str(img_small), "--blocks", "512", f"data={seed_dir}",
        ], check=True)

        deflate_o = tmp / "apfs_deflate.o"
        subprocess.run([
            cc, "-std=c11", "-O1", "-g", *asan_flags, "-w",
            f"-I{TOOLS_APFS / 'host-shim'}",
            "-c", str(APFS_DIR / "apfs_deflate.c"), "-o", str(deflate_o),
        ], check=True)

        src = tmp / "test_apfs_fault_injection.c"
        exe = tmp / "test_apfs_fault_injection"
        src.write_text(HARNESS)
        # Match userland tools/apfs/build-tool.sh on macOS and Linux.
        if sys.platform == "darwin":
            crypto_flags = [f"-I{TOOLS_APFS / 'host-shim/commoncrypto'}"]
            crypto_libs = []
        else:
            crypto_flags = ["-include", str(TOOLS_APFS / "host-shim/linux/compat.h")]
            crypto_libs = ["-lcrypto"]
        subprocess.run([
            cc, "-std=c11", "-D_DEFAULT_SOURCE", "-O1", "-g",
            *asan_flags,
            "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter", "-Wno-unused-function",
            f"-I{APFS_DIR}", *crypto_flags,
            str(src),
            str(APFS_DIR / "apfs_lib.c"),
            str(APFS_DIR / "apfs_write.c"),
            str(APFS_DIR / "apfs_zbitmap.c"),
            str(deflate_o),
            "-lz", *crypto_libs, "-pthread",
            "-o", str(exe),
        ], check=True)
        subprocess.run([str(exe), str(img_std), str(img_small)], check=True)


if __name__ == "__main__":
    main()
