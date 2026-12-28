#!/usr/bin/env python3
"""Host ASan+UBSan tests for S18 APFS O(N) hash-cookie readdir and VNODE_READDIR_EXTENDED/REQSEEKOFF."""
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

UNIT_HARNESS = r"""
#if defined(__linux__) && !defined(_DEFAULT_SOURCE)
#define _DEFAULT_SOURCE
#endif
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/types.h>

#define MAXNAMLEN 255
#define MAXPATHLEN 1024
#define APFS_SYNTH_MAX 128
#define APFS_SYNTH_NAMELEN 256
#define APFS_SYNTH_BASE 0x0FFFFFFFFFFFF000ULL

#define DT_UNKNOWN 0
#define DT_DIR     4
#define DT_REG     8
#define DT_LNK     10

#define VNODE_READDIR_EXTENDED   0x0001
#define VNODE_READDIR_REQSEEKOFF 0x0002
#define VNODE_READDIR_SEEKOFF32  0x0004
#define VNODE_READDIR_NAMEMAX    0x0008

#if !defined(__APPLE__)
typedef ssize_t user_ssize_t;
typedef char *caddr_t;
#endif

#pragma pack(4)
struct dirent {
	uint32_t d_fileno;
	uint16_t d_reclen;
	uint8_t  d_type;
	uint8_t  d_namlen;
	char     d_name[MAXNAMLEN + 1];
};
#pragma pack()

struct direntry {
	uint64_t d_ino;
	uint64_t d_seekoff;
	uint16_t d_reclen;
	uint16_t d_namlen;
	uint8_t  d_type;
	char     d_name[MAXPATHLEN];
};

_Static_assert(sizeof(struct direntry) == 1048, "struct direntry must match XNU 12377 ABI");

struct uio {
	uint8_t *buf;
	size_t   cap;
	size_t   used;
	off_t    offset;
	int      fail_error;
};

static inline user_ssize_t uio_resid(const struct uio *u) {
	return (user_ssize_t)(u->cap - u->used);
}
static inline off_t uio_offset(const struct uio *u) { return u->offset; }
static inline void uio_setoffset(struct uio *u, off_t off) { u->offset = off; }

static int uiomove(caddr_t cp, int n, struct uio *u) {
	if (u->fail_error != 0) {
		return u->fail_error;
	}
	assert(n >= 0 && (size_t)n <= u->cap - u->used);
	memcpy(u->buf + u->used, cp, (size_t)n);
	u->used += (size_t)n;
	return 0;
}

struct apfs_synth {
	uint64_t parent;
	uint64_t id;
	bool     alias;
	char     name[APFS_SYNTH_NAMELEN];
};

struct apfs_vol {
	bool hashed_names;
};

struct apfs_mount {
	struct apfs_vol    am_vol;
	struct apfs_synth *am_synth;
	uint32_t           am_nsynth;
	uint64_t           graft_base;
	int                lock_depth;
};

struct apfs_node {
	struct apfs_mount *an_mount;
	uint64_t           an_id;
	uint64_t           an_parent;
};

struct vnode {
	bool             isdir;
	struct apfs_node node;
};
typedef struct vnode *vnode_t;

#define APFS_VP(vp)       (&(vp)->node)
#define APFS_VP_MOUNT(vp) ((vp)->node.an_mount)

static inline bool vnode_isdir(vnode_t vp) { return vp->isdir; }
static inline void apfs_lock_shared(struct apfs_mount *am) { am->lock_depth++; }
static inline void apfs_unlock_shared(struct apfs_mount *am) {
	assert(am->lock_depth > 0);
	am->lock_depth--;
}
static inline uint64_t apfs_graft_ino(const struct apfs_mount *am, uint64_t id) {
	return am->graft_base != 0 ? (am->graft_base + id) : id;
}

typedef int (*apfs_dir_hashed_cb)(void *ctx, const char *name, size_t name_len,
    uint32_t name_hash, uint64_t file_id, uint8_t d_type);

struct mock_entry {
	uint32_t hash;
	char     name[300];
	size_t   name_len;
	uint64_t file_id;
	uint8_t  d_type;
};

static struct mock_entry *g_entries;
static size_t g_nentries;
static uint64_t g_btree_seeks;
static uint64_t g_cb_visits;

static int cmp_mock_hashed(const void *a, const void *b) {
	const struct mock_entry *ea = a, *eb = b;
	if (ea->hash != eb->hash) {
		return ea->hash < eb->hash ? -1 : 1;
	}
	return strcmp(ea->name, eb->name);
}

static int cmp_mock_plain(const void *a, const void *b) {
	const struct mock_entry *ea = a, *eb = b;
	return strcmp(ea->name, eb->name);
}

static int apfs_readdir_from(struct apfs_vol *vol, uint64_t dir_id, uint32_t start_hash,
    apfs_dir_hashed_cb cb, void *ctx) {
	size_t idx = 0;

	(void)dir_id;
	g_btree_seeks++;
	if (vol->hashed_names && start_hash != 0) {
		/* Binary search simulating APFS B-tree seek_to(start_hash). */
		size_t lo = 0, hi = g_nentries;
		while (lo < hi) {
			size_t mid = lo + (hi - lo) / 2;
			if (g_entries[mid].hash < start_hash) {
				lo = mid + 1;
			} else {
				hi = mid;
			}
		}
		idx = lo;
	}
	for (; idx < g_nentries; idx++) {
		int err;
		g_cb_visits++;
		err = cb(ctx, g_entries[idx].name, g_entries[idx].name_len,
		    vol->hashed_names ? g_entries[idx].hash : 0u,
		    g_entries[idx].file_id, g_entries[idx].d_type);
		if (err != 0) {
			return err;
		}
	}
	return 0;
}

struct vnop_readdir_args {
	vnode_t     a_vp;
	struct uio *a_uio;
	int         a_flags;
	int        *a_eofflag;
	int        *a_numdirent;
};

#include "apfs_vnops_readdir.inc"

struct collected {
	char     name[MAXNAMLEN + 1];
	uint64_t ino;
	uint64_t seekoff;
	uint16_t reclen;
	uint8_t  dtype;
};

static size_t parse_ext(const uint8_t *buf, size_t used, struct collected *out, size_t cap) {
	size_t off = 0, cnt = 0;
	while (off < used) {
		struct direntry de;
		assert(used - off >= offsetof(struct direntry, d_name));
		memcpy(&de, buf + off, offsetof(struct direntry, d_name));
		assert((de.d_reclen & 7u) == 0u);
		assert(de.d_reclen >= APFS_DIRENT64_LEN(de.d_namlen));
		assert(off + de.d_reclen <= used);
		assert(de.d_namlen <= MAXNAMLEN);
		memcpy(de.d_name, buf + off + offsetof(struct direntry, d_name), de.d_namlen + 1u);
		assert(de.d_name[de.d_namlen] == '\0');
		/* Every trailing pad byte inside d_reclen must be zero (no stack info leak). */
		for (size_t p = offsetof(struct direntry, d_name) + de.d_namlen + 1u; p < de.d_reclen; p++) {
			assert(buf[off + p] == 0);
		}
		assert(cnt < cap);
		memcpy(out[cnt].name, de.d_name, de.d_namlen + 1u);
		out[cnt].ino = de.d_ino;
		out[cnt].seekoff = de.d_seekoff;
		out[cnt].reclen = de.d_reclen;
		out[cnt].dtype = de.d_type;
		cnt++;
		off += de.d_reclen;
	}
	return cnt;
}

static size_t parse_plain(const uint8_t *buf, size_t used, struct collected *out, size_t cap) {
	size_t off = 0, cnt = 0;
	while (off < used) {
		struct dirent de;
		assert(used - off >= offsetof(struct dirent, d_name));
		memcpy(&de, buf + off, offsetof(struct dirent, d_name));
		assert((de.d_reclen & 3u) == 0u);
		assert(de.d_reclen == APFS_DIRSIZ(de.d_namlen));
		assert(off + de.d_reclen <= used);
		memcpy(de.d_name, buf + off + offsetof(struct dirent, d_name), de.d_namlen + 1u);
		assert(de.d_name[de.d_namlen] == '\0');
		for (size_t p = offsetof(struct dirent, d_name) + de.d_namlen + 1u; p < de.d_reclen; p++) {
			assert(buf[off + p] == 0);
		}
		assert(cnt < cap);
		memcpy(out[cnt].name, de.d_name, de.d_namlen + 1u);
		out[cnt].ino = de.d_fileno;
		out[cnt].seekoff = 0;
		out[cnt].reclen = de.d_reclen;
		out[cnt].dtype = de.d_type;
		cnt++;
		off += de.d_reclen;
	}
	return cnt;
}

static void test_4096_linear_visits_and_layout(void) {
	const size_t N = 4096;
	struct apfs_mount am = { .am_vol = { .hashed_names = true } };
	struct vnode vp = { .isdir = true, .node = { .an_mount = &am, .an_id = 100, .an_parent = 2 } };
	g_entries = calloc(N, sizeof(*g_entries));
	assert(g_entries != NULL);
	g_nentries = N;
	for (size_t i = 0; i < N; i++) {
		/* Spread hashes monotonically with occasional intentional collisions. */
		g_entries[i].hash = (uint32_t)((i * 997u) & 0x3fffffu);
		g_entries[i].name_len = (size_t)snprintf(g_entries[i].name, sizeof(g_entries[i].name),
		    "f%07zu", i);
		g_entries[i].file_id = 1000 + i;
		g_entries[i].d_type = DT_REG;
	}
	qsort(g_entries, N, sizeof(*g_entries), cmp_mock_hashed);

	/* 8-byte names -> APFS_DIRENT64_LEN(8) = 40 B. 16 entries per page = 640 B. */
	assert(APFS_DIRENT64_LEN(1) == 32);
	assert(APFS_DIRENT64_LEN(7) == 32);
	assert(APFS_DIRENT64_LEN(8) == 40);
	assert(APFS_DIRENT64_LEN(255) == 280);

	uint8_t page[640];
	struct collected *all = calloc(N + 4, sizeof(*all));
	assert(all != NULL);
	size_t total = 0;
	off_t off = 0;
	int eof = 0;
	size_t calls = 0;
	g_btree_seeks = 0;
	g_cb_visits = 0;

	while (!eof) {
		struct uio u = { .buf = page, .cap = sizeof(page), .offset = off };
		int nd = -1;
		struct vnop_readdir_args args = {
			.a_vp = &vp,
			.a_uio = &u,
			.a_flags = VNODE_READDIR_EXTENDED | VNODE_READDIR_REQSEEKOFF,
			.a_eofflag = &eof,
			.a_numdirent = &nd,
		};
		assert(apfs_vnop_readdir(&args) == 0);
		assert(am.lock_depth == 0);
		size_t got = parse_ext(page, u.used, all + total, (N + 4) - total);
		assert((int)got == nd);
		if (got > 0) {
			/* Last emitted entry's d_seekoff MUST match uio_offset exactly. */
			assert(all[total + got - 1].seekoff == (uint64_t)u.offset);
		}
		total += got;
		off = u.offset;
		calls++;
		assert(calls <= 400);
	}
	assert(total == N + 2);
	assert(strcmp(all[0].name, ".") == 0 && all[0].ino == 100 && all[0].seekoff == 1);
	assert(strcmp(all[1].name, "..") == 0 && all[1].ino == 2);
	for (size_t i = 0; i < N; i++) {
		assert(strcmp(all[i + 2].name, g_entries[i].name) == 0);
		assert(all[i + 2].ino == g_entries[i].file_id);
		assert(all[i + 2].dtype == DT_REG);
	}
	assert(all[total - 1].seekoff == APFS_RD_64_EOF);
	assert((uint64_t)off == APFS_RD_64_EOF);
	/* O(N) proof: old code did 526,591 visits; hash-cookie cursor must be < 5,000! */
	assert(g_cb_visits <= N + calls + 8);
	assert(g_cb_visits < 5000);

	/* Post-EOF call performs zero B-tree seeks. */
	uint64_t seeks_before = g_btree_seeks;
	struct uio ueof = { .buf = page, .cap = sizeof(page), .offset = off };
	int nd = -1;
	eof = 0;
	struct vnop_readdir_args eargs = {
		.a_vp = &vp, .a_uio = &ueof,
		.a_flags = VNODE_READDIR_EXTENDED | VNODE_READDIR_REQSEEKOFF,
		.a_eofflag = &eof, .a_numdirent = &nd,
	};
	assert(apfs_vnop_readdir(&eargs) == 0);
	assert(eof == 1 && nd == 0 && ueof.used == 0);
	assert(g_btree_seeks == seeks_before);

	free(all);
	free(g_entries);
	g_entries = NULL;
	g_nentries = 0;
}

static void test_hash_collisions_and_seekdir(void) {
	struct apfs_mount am = { .am_vol = { .hashed_names = true } };
	struct vnode vp = { .isdir = true, .node = { .an_mount = &am, .an_id = 50, .an_parent = 2 } };
	struct mock_entry items[7] = {
		{ .hash = 0x0010u, .name = "alpha",  .name_len = 5, .file_id = 201, .d_type = DT_REG },
		{ .hash = 0x0020u, .name = "col_a",  .name_len = 5, .file_id = 202, .d_type = DT_REG },
		{ .hash = 0x0020u, .name = "col_b",  .name_len = 5, .file_id = 203, .d_type = DT_REG },
		{ .hash = 0x0020u, .name = "col_c",  .name_len = 5, .file_id = 204, .d_type = DT_LNK },
		{ .hash = 0x0020u, .name = "col_d",  .name_len = 5, .file_id = 205, .d_type = DT_DIR },
		{ .hash = 0x0020u, .name = "col_e",  .name_len = 5, .file_id = 206, .d_type = DT_REG },
		{ .hash = 0x3fffffu, .name = "omega", .name_len = 5, .file_id = 207, .d_type = DT_REG },
	};
	g_entries = items;
	g_nentries = 7;

	/* 1-entry-per-call (32 B buffer) across the 5-way collision bucket + max 22-bit hash 0x3fffff. */
	struct collected all[16];
	size_t total = 0;
	off_t off = 0;
	int eof = 0;
	while (!eof) {
		uint8_t buf[32];
		struct uio u = { .buf = buf, .cap = sizeof(buf), .offset = off };
		int nd = 0;
		struct vnop_readdir_args args = {
			.a_vp = &vp, .a_uio = &u,
			.a_flags = VNODE_READDIR_EXTENDED | VNODE_READDIR_REQSEEKOFF,
			.a_eofflag = &eof, .a_numdirent = &nd,
		};
		assert(apfs_vnop_readdir(&args) == 0);
		size_t got = parse_ext(buf, u.used, all + total, 16 - total);
		assert((int)got == nd);
		assert(got == 1 || (eof == 1 && got == 0));
		total += got;
		off = u.offset;
	}
	assert(total == 9);
	const char *expect[9] = { ".", "..", "alpha", "col_a", "col_b", "col_c", "col_d", "col_e", "omega" };
	for (size_t i = 0; i < 9; i++) {
		assert(strcmp(all[i].name, expect[i]) == 0);
		if (i > 0) {
			assert(all[i].seekoff > all[i - 1].seekoff);
		}
	}

	/* telldir/seekdir: seek to EVERY entry's d_seekoff and verify exact suffix. */
	for (size_t start_i = 0; start_i < 9; start_i++) {
		uint8_t big[1024];
		struct uio u = { .buf = big, .cap = sizeof(big), .offset = (off_t)all[start_i].seekoff };
		int eof2 = 0, nd2 = 0;
		struct vnop_readdir_args args = {
			.a_vp = &vp, .a_uio = &u,
			.a_flags = VNODE_READDIR_EXTENDED | VNODE_READDIR_REQSEEKOFF,
			.a_eofflag = &eof2, .a_numdirent = &nd2,
		};
		assert(apfs_vnop_readdir(&args) == 0);
		assert(eof2 == 1);
		struct collected tail[16];
		size_t got = parse_ext(big, u.used, tail, 16);
		assert(got == 9 - (start_i + 1));
		for (size_t j = 0; j < got; j++) {
			assert(strcmp(tail[j].name, expect[start_i + 1 + j]) == 0);
		}
	}

	/* Also verify VNODE_READDIR_SEEKOFF32 keeps every cookie in 0..0x7fffffff. */
	total = 0;
	off = 0;
	eof = 0;
	while (!eof) {
		uint8_t buf[64]; /* 2 entries per call */
		struct uio u = { .buf = buf, .cap = sizeof(buf), .offset = off };
		int nd = 0;
		struct vnop_readdir_args args = {
			.a_vp = &vp, .a_uio = &u,
			.a_flags = VNODE_READDIR_EXTENDED | VNODE_READDIR_REQSEEKOFF | VNODE_READDIR_SEEKOFF32,
			.a_eofflag = &eof, .a_numdirent = &nd,
		};
		assert(apfs_vnop_readdir(&args) == 0);
		size_t got = parse_ext(buf, u.used, all + total, 16 - total);
		for (size_t j = 0; j < got; j++) {
			assert(all[total + j].seekoff <= 0x7fffffffULL);
		}
		assert((uint64_t)u.offset <= 0x7fffffffULL);
		total += got;
		off = u.offset;
	}
	assert(total == 9 && (uint64_t)off == APFS_RD_32_EOF);

	g_entries = NULL;
	g_nentries = 0;
}

static void test_prefix_insert_delete_stability(void) {
	/* S18 RCA §9 regression: inserting/deleting entries in the prefix between pages
	 * must NOT cause duplicates or skips on subsequent pages. */
	struct apfs_mount am = { .am_vol = { .hashed_names = true } };
	struct vnode vp = { .isdir = true, .node = { .an_mount = &am, .an_id = 77, .an_parent = 2 } };
	struct mock_entry base[60];
	for (size_t i = 0; i < 60; i++) {
		base[i].hash = (uint32_t)(1000u + i * 10u);
		base[i].name_len = (size_t)snprintf(base[i].name, sizeof(base[i].name), "e_%03zu", i);
		base[i].file_id = 500 + i;
		base[i].d_type = DT_REG;
	}
	g_entries = base;
	g_nentries = 60;

	/* Page 1: read ".", "..", e_000..e_013 (16 entries x 32 B = 512 B). */
	uint8_t buf[512];
	struct uio u1 = { .buf = buf, .cap = sizeof(buf), .offset = 0 };
	int eof = 0, nd = 0;
	struct vnop_readdir_args a1 = {
		.a_vp = &vp, .a_uio = &u1,
		.a_flags = VNODE_READDIR_EXTENDED | VNODE_READDIR_REQSEEKOFF,
		.a_eofflag = &eof, .a_numdirent = &nd,
	};
	assert(apfs_vnop_readdir(&a1) == 0 && eof == 0 && nd == 16);
	struct collected p1[16];
	assert(parse_ext(buf, u1.used, p1, 16) == 16);
	assert(strcmp(p1[15].name, "e_013") == 0);
	off_t off_after_p1 = u1.offset;

	/* Insert 20 new entries BEFORE e_013 (hashes 10..200). Page 2 must start at e_014! */
	struct mock_entry expanded[80];
	for (size_t i = 0; i < 20; i++) {
		expanded[i].hash = (uint32_t)(10u + i * 5u);
		expanded[i].name_len = (size_t)snprintf(expanded[i].name, sizeof(expanded[i].name), "ins_%02zu", i);
		expanded[i].file_id = 900 + i;
		expanded[i].d_type = DT_REG;
	}
	memcpy(expanded + 20, base, sizeof(base));
	g_entries = expanded;
	g_nentries = 80;

	struct uio u2 = { .buf = buf, .cap = sizeof(buf), .offset = off_after_p1 };
	struct vnop_readdir_args a2 = {
		.a_vp = &vp, .a_uio = &u2,
		.a_flags = VNODE_READDIR_EXTENDED | VNODE_READDIR_REQSEEKOFF,
		.a_eofflag = &eof, .a_numdirent = &nd,
	};
	assert(apfs_vnop_readdir(&a2) == 0 && eof == 0 && nd == 16);
	struct collected p2[16];
	assert(parse_ext(buf, u2.used, p2, 16) == 16);
	assert(strcmp(p2[0].name, "e_014") == 0);
	assert(strcmp(p2[15].name, "e_029") == 0);
	off_t off_after_p2 = u2.offset;

	/* Delete the first 40 entries (ins_00..ins_19 and e_000..e_019). Page 3 must start at e_030! */
	g_entries = expanded + 40;
	g_nentries = 40;

	struct uio u3 = { .buf = buf, .cap = sizeof(buf), .offset = off_after_p2 };
	struct vnop_readdir_args a3 = {
		.a_vp = &vp, .a_uio = &u3,
		.a_flags = VNODE_READDIR_EXTENDED | VNODE_READDIR_REQSEEKOFF,
		.a_eofflag = &eof, .a_numdirent = &nd,
	};
	assert(apfs_vnop_readdir(&a3) == 0 && eof == 0 && nd == 16);
	struct collected p3[16];
	assert(parse_ext(buf, u3.used, p3, 16) == 16);
	assert(strcmp(p3[0].name, "e_030") == 0);
	assert(strcmp(p3[15].name, "e_045") == 0);

	g_entries = NULL;
	g_nentries = 0;
}

static void test_synth_graft_plain_and_edge_cases(void) {
	struct apfs_synth syn[3] = {
		{ .parent = 2, .id = APFS_SYNTH_BASE + 1, .name = "var" },
		{ .parent = 999, .id = APFS_SYNTH_BASE + 2, .name = "other" },
		{ .parent = 2, .id = APFS_SYNTH_BASE + 3, .name = "tmp" },
	};
	struct apfs_mount am = {
		.am_vol = { .hashed_names = true },
		.am_synth = syn,
		.am_nsynth = 3,
		.graft_base = (1ULL << 60), /* 64-bit Cryptex graft inode range */
	};
	struct vnode vp = { .isdir = true, .node = { .an_mount = &am, .an_id = 2, .an_parent = 1 } };
	struct mock_entry items[2] = {
		{ .hash = 0x100u, .name = "bin", .name_len = 3, .file_id = 42, .d_type = DT_DIR },
		{ .hash = 0x100u, .name = "", .name_len = 260, .file_id = 43, .d_type = DT_REG }, /* overlong -> skipped */
	};
	memset(items[1].name, 'a', 260);
	items[1].name[260] = '\0';
	g_entries = items;
	g_nentries = 2;

	/* 64-bit grafted ino preserved in EXTENDED mode + synthetic entries after disk entries. */
	uint8_t buf[512];
	struct uio u = { .buf = buf, .cap = sizeof(buf), .offset = 0 };
	int eof = 0, nd = 0;
	struct vnop_readdir_args args = {
		.a_vp = &vp, .a_uio = &u,
		.a_flags = VNODE_READDIR_EXTENDED | VNODE_READDIR_REQSEEKOFF,
		.a_eofflag = &eof, .a_numdirent = &nd,
	};
	assert(apfs_vnop_readdir(&args) == 0 && eof == 1 && nd == 5);
	struct collected out[8];
	assert(parse_ext(buf, u.used, out, 8) == 5);
	assert(strcmp(out[0].name, ".") == 0 && out[0].ino == ((1ULL << 60) + 2));
	assert(strcmp(out[1].name, "..") == 0 && out[1].ino == ((1ULL << 60) + 1));
	assert(strcmp(out[2].name, "bin") == 0 && out[2].ino == ((1ULL << 60) + 42));
	assert(out[2].seekoff == APFS_RD_64_SYNTH_BASE + 0);
	assert(strcmp(out[3].name, "var") == 0 && out[3].seekoff == APFS_RD_64_SYNTH_BASE + 2);
	assert(strcmp(out[4].name, "tmp") == 0 && out[4].seekoff == APFS_RD_64_EOF);

	/* Resuming at synthetic cookie skips B-tree completely (0 seeks). */
	g_btree_seeks = 0;
	struct uio usyn = { .buf = buf, .cap = sizeof(buf), .offset = (off_t)(APFS_RD_64_SYNTH_BASE + 2) };
	assert(apfs_vnop_readdir(&(struct vnop_readdir_args){
		.a_vp = &vp, .a_uio = &usyn, .a_flags = VNODE_READDIR_EXTENDED,
		.a_eofflag = &eof, .a_numdirent = &nd,
	}) == 0);
	assert(g_btree_seeks == 0 && eof == 1 && nd == 1);
	assert(parse_ext(buf, usyn.used, out, 8) == 1 && strcmp(out[0].name, "tmp") == 0);

	/* Standard struct dirent (flags == 0) pagination. */
	am.graft_base = 0;
	off_t off = 0;
	eof = 0;
	size_t total = 0;
	while (!eof) {
		uint8_t small[24];
		struct uio up = { .buf = small, .cap = sizeof(small), .offset = off };
		assert(apfs_vnop_readdir(&(struct vnop_readdir_args){
			.a_vp = &vp, .a_uio = &up, .a_flags = 0,
			.a_eofflag = &eof, .a_numdirent = &nd,
		}) == 0);
		size_t got = parse_plain(small, up.used, out + total, 8 - total);
		assert((int)got == nd && (got > 0 || eof == 1));
		total += got;
		off = up.offset;
	}
	assert(total == 5);

	/* Unhashed volume multi-page enumeration. */
	am.am_vol.hashed_names = false;
	am.am_nsynth = 0;
	struct mock_entry plain_items[5] = {
		{ .name = "a", .name_len = 1, .file_id = 11, .d_type = DT_REG },
		{ .name = "b", .name_len = 1, .file_id = 12, .d_type = DT_REG },
		{ .name = "c", .name_len = 1, .file_id = 13, .d_type = DT_REG },
		{ .name = "d", .name_len = 1, .file_id = 14, .d_type = DT_REG },
		{ .name = "e", .name_len = 1, .file_id = 15, .d_type = DT_REG },
	};
	qsort(plain_items, 5, sizeof(*plain_items), cmp_mock_plain);
	g_entries = plain_items;
	g_nentries = 5;
	off = 0;
	eof = 0;
	total = 0;
	while (!eof) {
		uint8_t small[64];
		struct uio up = { .buf = small, .cap = sizeof(small), .offset = off };
		assert(apfs_vnop_readdir(&(struct vnop_readdir_args){
			.a_vp = &vp, .a_uio = &up,
			.a_flags = VNODE_READDIR_EXTENDED | VNODE_READDIR_REQSEEKOFF,
			.a_eofflag = &eof, .a_numdirent = &nd,
		}) == 0);
		size_t got = parse_ext(small, up.used, out + total, 8 - total);
		total += got;
		off = up.offset;
	}
	assert(total == 7 && strcmp(out[2].name, "a") == 0 && strcmp(out[6].name, "e") == 0);

	/* Buffer too small for even 1 entry: rc=0, count=0, eof=0, uio_offset unchanged. */
	uint8_t tiny[8];
	struct uio utiny = { .buf = tiny, .cap = sizeof(tiny), .offset = 0 };
	eof = 1;
	nd = 99;
	assert(apfs_vnop_readdir(&(struct vnop_readdir_args){
		.a_vp = &vp, .a_uio = &utiny, .a_flags = VNODE_READDIR_EXTENDED,
		.a_eofflag = &eof, .a_numdirent = &nd,
	}) == 0);
	assert(eof == 0 && nd == 0 && utiny.used == 0 && utiny.offset == 0);

	/* Offset 2 skips "." and ".." cleanly. */
	struct uio u2 = { .buf = buf, .cap = sizeof(buf), .offset = 2 };
	assert(apfs_vnop_readdir(&(struct vnop_readdir_args){
		.a_vp = &vp, .a_uio = &u2, .a_flags = VNODE_READDIR_EXTENDED,
		.a_eofflag = &eof, .a_numdirent = &nd,
	}) == 0);
	assert(eof == 1 && nd == 5);
	assert(parse_ext(buf, u2.used, out, 8) == 5 && strcmp(out[0].name, "a") == 0);

	/* Error paths: negative offset, REQSEEKOFF without EXTENDED, non-dir, SEEKOFF32 >256 collisions. */
	struct uio uneg = { .buf = buf, .cap = sizeof(buf), .offset = -1 };
	assert(apfs_vnop_readdir(&(struct vnop_readdir_args){
		.a_vp = &vp, .a_uio = &uneg, .a_flags = VNODE_READDIR_EXTENDED,
	}) == EINVAL);
	struct uio ubadf = { .buf = buf, .cap = sizeof(buf), .offset = 0 };
	assert(apfs_vnop_readdir(&(struct vnop_readdir_args){
		.a_vp = &vp, .a_uio = &ubadf, .a_flags = VNODE_READDIR_REQSEEKOFF,
	}) == EINVAL);
	vp.isdir = false;
	assert(apfs_vnop_readdir(&(struct vnop_readdir_args){
		.a_vp = &vp, .a_uio = &ubadf, .a_flags = 0,
	}) == ENOTDIR);
	vp.isdir = true;

	/* SEEKOFF32 collision overflow (> 256 identical hashes -> EOVERFLOW). */
	am.am_vol.hashed_names = true;
	struct mock_entry *col260 = calloc(260, sizeof(*col260));
	assert(col260 != NULL);
	for (size_t i = 0; i < 260; i++) {
		col260[i].hash = 0x1234u;
		col260[i].name_len = (size_t)snprintf(col260[i].name, sizeof(col260[i].name), "c%03zu", i);
		col260[i].file_id = 1000 + i;
		col260[i].d_type = DT_REG;
	}
	g_entries = col260;
	g_nentries = 260;
	uint8_t huge[16384];
	struct uio u32 = { .buf = huge, .cap = sizeof(huge), .offset = 0 };
	assert(apfs_vnop_readdir(&(struct vnop_readdir_args){
		.a_vp = &vp, .a_uio = &u32,
		.a_flags = VNODE_READDIR_EXTENDED | VNODE_READDIR_REQSEEKOFF | VNODE_READDIR_SEEKOFF32,
	}) == EOVERFLOW);
	free(col260);
	g_entries = NULL;
	g_nentries = 0;
}

int main(void) {
	test_4096_linear_visits_and_layout();
	test_hash_collisions_and_seekdir();
	test_prefix_insert_delete_stability();
	test_synth_graft_plain_and_edge_cases();
	puts("S18 APFS readdir unit ASan+UBSan suite passed");
	return 0;
}
"""

BTREE_E2E_HARNESS = r"""
#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

#include "apfs_lib.h"
#include "apfs_write.h"

/* Minimal VFS glue to drive the real apfs_vnops_readdir.inc over real apfs_lib.c + apfs_write.c. */
#ifndef MAXNAMLEN
#define MAXNAMLEN 255
#endif
#ifndef MAXPATHLEN
#define MAXPATHLEN 1024
#endif
#define APFS_SYNTH_MAX 128
#define APFS_SYNTH_NAMELEN 256
#define APFS_SYNTH_BASE 0x0FFFFFFFFFFFF000ULL

#ifndef DT_DIR
#define DT_DIR 4
#define DT_REG 8
#endif

#define VNODE_READDIR_EXTENDED   0x0001
#define VNODE_READDIR_REQSEEKOFF 0x0002
#define VNODE_READDIR_SEEKOFF32  0x0004
#define VNODE_READDIR_NAMEMAX    0x0008

#if !defined(__APPLE__)
typedef ssize_t user_ssize_t;
typedef char *caddr_t;
#endif

#pragma pack(4)
struct dirent {
	uint32_t d_fileno;
	uint16_t d_reclen;
	uint8_t  d_type;
	uint8_t  d_namlen;
	char     d_name[MAXNAMLEN + 1];
};
#pragma pack()

struct direntry {
	uint64_t d_ino;
	uint64_t d_seekoff;
	uint16_t d_reclen;
	uint16_t d_namlen;
	uint8_t  d_type;
	char     d_name[MAXPATHLEN];
};

struct uio {
	uint8_t *buf;
	size_t   cap;
	size_t   used;
	off_t    offset;
};

static inline user_ssize_t uio_resid(const struct uio *u) { return (user_ssize_t)(u->cap - u->used); }
static inline off_t uio_offset(const struct uio *u) { return u->offset; }
static inline void uio_setoffset(struct uio *u, off_t off) { u->offset = off; }
static int uiomove(caddr_t cp, int n, struct uio *u) {
	assert(n >= 0 && (size_t)n <= u->cap - u->used);
	memcpy(u->buf + u->used, cp, (size_t)n);
	u->used += (size_t)n;
	return 0;
}

struct apfs_synth { uint64_t parent, id; bool alias; char name[APFS_SYNTH_NAMELEN]; };
struct apfs_mount {
	struct apfs_vol    am_vol;
	struct apfs_synth *am_synth;
	uint32_t           am_nsynth;
};
struct apfs_node {
	struct apfs_mount *an_mount;
	uint64_t           an_id;
	uint64_t           an_parent;
};
struct vnode { bool isdir; struct apfs_node node; };
typedef struct vnode *vnode_t;
#define APFS_VP(vp)       (&(vp)->node)
#define APFS_VP_MOUNT(vp) ((vp)->node.an_mount)
static inline bool vnode_isdir(vnode_t vp) { return vp->isdir; }
static inline void apfs_lock_shared(struct apfs_mount *am) { (void)am; }
static inline void apfs_unlock_shared(struct apfs_mount *am) { (void)am; }
static inline uint64_t apfs_graft_ino(const struct apfs_mount *am, uint64_t id) { (void)am; return id; }

struct vnop_readdir_args {
	vnode_t     a_vp;
	struct uio *a_uio;
	int         a_flags;
	int        *a_eofflag;
	int        *a_numdirent;
};

#include "apfs_vnops_readdir.inc"

struct fd_dev { int fd; };

static int dev_read(void *ctx, uint64_t off, void *buf, size_t len) {
	struct fd_dev *d = ctx;
	ssize_t n = pread(d->fd, buf, len, (off_t)off);
	return (n == (ssize_t)len) ? 0 : EIO;
}

static int dev_write(void *ctx, uint64_t off, const void *buf, size_t len) {
	struct fd_dev *d = ctx;
	ssize_t n = pwrite(d->fd, buf, len, (off_t)off);
	return (n == (ssize_t)len) ? 0 : EIO;
}

static int dev_flush(void *ctx) { (void)ctx; return 0; }

struct ref_list {
	char    *names[2048];
	uint64_t inos[2048];
	size_t   count;
};

static int collect_ref(void *ctx, const char *name, size_t name_len, uint64_t file_id, uint8_t d_type) {
	struct ref_list *rl = ctx;
	(void)d_type;
	assert(rl->count < 2048);
	rl->names[rl->count] = strndup(name, name_len);
	rl->inos[rl->count] = file_id;
	rl->count++;
	return 0;
}

int main(int argc, char **argv) {
	assert(argc == 5);
	const char *img_path = argv[1];
	const char *col0 = argv[2];
	const char *col1 = argv[3];
	const char *col2 = argv[4];

	int fd = open(img_path, O_RDWR);
	assert(fd >= 0);
	struct stat st;
	assert(fstat(fd, &st) == 0);

	struct fd_dev fdev = { .fd = fd };
	struct apfs_dev dev = {
		.ctx = &fdev,
		.size = (uint64_t)st.st_size,
		.read = dev_read,
		.write = dev_write,
		.flush = dev_flush,
	};
	struct apfs_nx nx;
	struct apfs_vol vol;
	assert(apfs_nx_open(&nx, &dev) == 0);
	assert(apfs_vol_open(&nx, 0, &vol) == 0);
	assert(vol.hashed_names);

	/* Verify the 3 colliding ASCII names genuinely produce the exact same 22-bit APFS hash! */
	bool fold = (vol.incompat & APFS_INCOMPAT_CASE_INSENSITIVE) != 0;
	uint32_t h0 = 0, h1 = 0, h2 = 0;
	assert(apfs_name_hash(col0, strlen(col0), fold, &h0));
	assert(apfs_name_hash(col1, strlen(col1), fold, &h1));
	assert(apfs_name_hash(col2, strlen(col2), fold, &h2));
	assert(h0 == h1 && h1 == h2);

	/* Create a multi-leaf directory with 1,200 files + the 3 colliding files. */
	struct apfs_wtx *w = NULL;
	assert(apfs_wtx_attach(&vol, &w) == 0 && w != NULL);
	struct apfs_wnew dspec = { .mode = APFS_S_IFDIR | 0755 };
	uint64_t dir_id = 0;
	assert(apfs_w_create(w, APFS_ROOT_DIR_INO_NUM, "bigdir", 6, &dspec, &dir_id) == 0);

	struct apfs_wnew fspec = { .mode = APFS_S_IFREG | 0644 };
	uint64_t fid = 0;
	const char *cols[3] = { col0, col1, col2 };
	for (int c = 0; c < 3; c++) {
		assert(apfs_w_create(w, dir_id, cols[c], strlen(cols[c]), &fspec, &fid) == 0);
	}
	for (int i = 0; i < 1200; i++) {
		char nm[32];
		int n = snprintf(nm, sizeof(nm), "item_%05d.dat", i);
		assert(apfs_w_create(w, dir_id, nm, (size_t)n, &fspec, &fid) == 0);
	}
	assert(apfs_wtx_commit(w) == 0);
	apfs_wtx_detach(w);
	apfs_nx_close(&nx);

	/* Re-open cleanly and compare apfs_vnop_readdir pagination against apfs_readdir(). */
	assert(apfs_nx_open(&nx, &dev) == 0);
	assert(apfs_vol_open(&nx, 0, &vol) == 0);

	struct ref_list ref;
	memset(&ref, 0, sizeof(ref));
	assert(apfs_readdir(&vol, dir_id, collect_ref, &ref) == 0);
	assert(ref.count == 1203);

	struct apfs_mount am = { .am_vol = vol };
	struct vnode vp = { .isdir = true, .node = { .an_mount = &am, .an_id = dir_id, .an_parent = APFS_ROOT_DIR_INO_NUM } };

	size_t seen = 0;
	off_t off = 0;
	int eof = 0;
	uint64_t col_seekoffs[3] = { 0, 0, 0 };
	int col_found = 0;
	size_t col_ref_idx[3] = { 0, 0, 0 };

	while (!eof) {
		uint8_t page[512]; /* ~12 entries per page -> ~100 pages */
		struct uio u = { .buf = page, .cap = sizeof(page), .offset = off };
		int nd = 0;
		struct vnop_readdir_args args = {
			.a_vp = &vp, .a_uio = &u,
			.a_flags = VNODE_READDIR_EXTENDED | VNODE_READDIR_REQSEEKOFF,
			.a_eofflag = &eof, .a_numdirent = &nd,
		};
		assert(apfs_vnop_readdir(&args) == 0);
		size_t pos = 0;
		int cnt = 0;
		while (pos < u.used) {
			struct direntry de;
			memcpy(&de, page + pos, offsetof(struct direntry, d_name));
			memcpy(de.d_name, page + pos + offsetof(struct direntry, d_name), de.d_namlen + 1u);
			if (seen == 0) {
				assert(strcmp(de.d_name, ".") == 0 && de.d_ino == dir_id);
			} else if (seen == 1) {
				assert(strcmp(de.d_name, "..") == 0 && de.d_ino == APFS_ROOT_DIR_INO_NUM);
			} else {
				size_t ri = seen - 2;
				assert(ri < ref.count);
				assert(strcmp(de.d_name, ref.names[ri]) == 0);
				assert(de.d_ino == ref.inos[ri]);
				if (strcmp(de.d_name, col0) == 0 || strcmp(de.d_name, col1) == 0 || strcmp(de.d_name, col2) == 0) {
					assert(col_found < 3);
					col_seekoffs[col_found] = de.d_seekoff;
					col_ref_idx[col_found] = ri;
					col_found++;
				}
			}
			seen++;
			cnt++;
			pos += de.d_reclen;
		}
		assert(cnt == nd);
		off = u.offset;
	}
	assert(seen == ref.count + 2);
	assert(col_found == 3);
	assert((uint64_t)off == APFS_RD_64_EOF);

	/* Seek directly to each colliding entry's d_seekoff and verify the immediately next entry matches! */
	for (int c = 0; c < 3; c++) {
		uint8_t page[128];
		struct uio u = { .buf = page, .cap = sizeof(page), .offset = (off_t)col_seekoffs[c] };
		int eof2 = 0, nd2 = 0;
		assert(apfs_vnop_readdir(&(struct vnop_readdir_args){
			.a_vp = &vp, .a_uio = &u,
			.a_flags = VNODE_READDIR_EXTENDED | VNODE_READDIR_REQSEEKOFF,
			.a_eofflag = &eof2, .a_numdirent = &nd2,
		}) == 0);
		size_t next_ri = col_ref_idx[c] + 1;
		if (next_ri < ref.count) {
			struct direntry de;
			assert(nd2 >= 1);
			memcpy(&de, page, offsetof(struct direntry, d_name));
			memcpy(de.d_name, page + offsetof(struct direntry, d_name), de.d_namlen + 1u);
			assert(strcmp(de.d_name, ref.names[next_ri]) == 0);
		} else {
			assert(eof2 == 1 && nd2 == 0);
		}
	}

	for (size_t i = 0; i < ref.count; i++) {
		free(ref.names[i]);
	}
	apfs_nx_close(&nx);
	close(fd);
	puts("S18 APFS real B-tree end-to-end readdir ASan+UBSan suite passed");
	return 0;
}
"""


def apfs_ascii_hash(name: str) -> int:
    """Compute exact 22-bit APFS case-folded CRC-32C hash matching apfs_lib.c."""
    table = [
        0x00000000, 0x105EC76F, 0x20BD8EDE, 0x30E349B1,
        0x417B1DBC, 0x5125DAD3, 0x61C69362, 0x7198540D,
        0x82F63B78, 0x92A8FC17, 0xA24BB5A6, 0xB21572C9,
        0xC38D26C4, 0xD3D3E1AB, 0xE330A81A, 0xF36E6F75,
    ]
    crc = 0xFFFFFFFF
    for ch in name.lower():
        cp = ord(ch)
        for b in (cp & 0xFF, (cp >> 8) & 0xFF, (cp >> 16) & 0xFF, (cp >> 24) & 0xFF):
            crc ^= b
            crc = (crc >> 4) ^ table[crc & 15]
            crc = (crc >> 4) ^ table[crc & 15]
    return crc & 0x3FFFFF


def find_three_way_collision() -> tuple[str, str, str]:
    """Deterministically find 3 short ASCII filenames with the exact same 22-bit APFS hash."""
    buckets: dict[int, list[str]] = {}
    i = 0
    while True:
        nm = f"k{i:06x}"
        h = apfs_ascii_hash(nm)
        lst = buckets.setdefault(h, [])
        lst.append(nm)
        if len(lst) == 3:
            return lst[0], lst[1], lst[2]
        i += 1


def main() -> None:
    cc = os.environ.get("CC", "cc")
    asan_flags = ["-fsanitize=address,undefined", "-fno-omit-frame-pointer"]

    with tempfile.TemporaryDirectory() as tmpdir:
        tmp = Path(tmpdir)

        # Suite 1: Unit harness directly #including apfs_vnops_readdir.inc.
        unit_c = tmp / "test_apfs_readdir_unit.c"
        unit_exe = tmp / "test_apfs_readdir_unit"
        unit_c.write_text(UNIT_HARNESS)
        subprocess.run([
            cc, "-std=c11", "-O1", "-g",
            *asan_flags,
            "-Wall", "-Wextra", "-Werror", "-Wshadow",
            f"-I{APFS_DIR}",
            str(unit_c), "-o", str(unit_exe),
        ], check=True)
        subprocess.run([str(unit_exe)], check=True)

        # Suite 2: Real on-disk APFS B-tree end-to-end test via mkapfs.py + apfs_lib.c + apfs_write.c.
        seed_dir = tmp / "seed"
        seed_dir.mkdir()
        img = tmp / "readdir_e2e.apfs"
        subprocess.run([
            sys.executable, str(TOOLS_APFS / "mkapfs.py"),
            "-o", str(img), "--blocks", "4096", f"data={seed_dir}",
        ], check=True)

        col0, col1, col2 = find_three_way_collision()

        deflate_o = tmp / "apfs_deflate.o"
        subprocess.run([
            cc, "-std=c11", "-O1", "-g", *asan_flags, "-w",
            f"-I{TOOLS_APFS / 'host-shim'}",
            "-c", str(APFS_DIR / "apfs_deflate.c"), "-o", str(deflate_o),
        ], check=True)

        e2e_c = tmp / "test_apfs_readdir_e2e.c"
        e2e_exe = tmp / "test_apfs_readdir_e2e"
        e2e_c.write_text(BTREE_E2E_HARNESS)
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
            "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
            f"-I{APFS_DIR}", *crypto_flags,
            str(e2e_c),
            str(APFS_DIR / "apfs_lib.c"),
            str(APFS_DIR / "apfs_write.c"),
            str(APFS_DIR / "apfs_zbitmap.c"),
            str(deflate_o),
            "-lz", *crypto_libs, "-pthread",
            "-o", str(e2e_exe),
        ], check=True)
        subprocess.run([str(e2e_exe), str(img), col0, col1, col2], check=True)


if __name__ == "__main__":
    main()
