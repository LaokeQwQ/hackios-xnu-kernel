#!/usr/bin/env python3
"""Host ASan+UBSan tests for APFS vnop_ioctl dir-stats and purgeable contracts."""
import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
APFS_DIR = ROOT / "xnu/files/bsd/miscfs/apfs"


def extract_ioctl_block():
    text = (APFS_DIR / "apfs_vnops_write.inc").read_text()
    h_start = text.index("struct apfs_dir_stats {")
    h_end = text.index("/* The inode record again", h_start)
    fn_start = text.index("#define APFS_DIRSTAT_QUEUE_MAX")
    fn_end = text.index("/* ------------------------------------------------------------------ attributes */", fn_start)
    # Compile the original include in its real position, not an include in the mocks.
    fpfs = text.index('#include "apfs_fpfs_compat.h"')
    assert fn_start < fpfs < fn_end
    for dependency in ("#define APFS_WCALL(", "apfs_node_refresh(struct", "apfs_parent_syncroot(struct"):
        assert text.index(dependency) < fpfs
    return text[h_start:h_end] + "\n" + text[fn_start:fn_end]


HARNESS = r"""
#if defined(__linux__) && !defined(_DEFAULT_SOURCE)
#define _DEFAULT_SOURCE
#endif
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/types.h>

#ifndef __unused
#define __unused __attribute__((unused))
#endif

#define APFS_DIRSTAT_MAX 4
#define APFS_S_IFMT 0170000
#define APFS_S_IFREG 0100000
#define APFS_S_IFDIR 0040000
#define APFS_INODE_MAINTAIN_DIR_STATS 0x00000002ULL
#define APFS_INODE_IS_SYNC_ROOT 0x00200000ULL
#define APFS_VOL_ROLE_NONE 0x0000
#define APFS_VOL_ROLE_SYSTEM 0x0001
#define APFS_VOL_ROLE_DATA 0x0040
#define APFS_WA_FLAGS 0x08u
#define APFS_WA_IFLAGS 0x200u
#define UF_COMPRESSED 0x00000020u
#define APFS_DECMPFS_XATTR_NAME "com.apple.decmpfs"
#define APFS_FPFS_HOST_TEST 1
#ifndef ENOATTR
#define ENOATTR ENODATA
#endif
#define APFS_ROOT_DIR_INO_NUM 2
#define F_FULLFSYNC 51
#define F_BARRIERFSYNC 85
#define Z_WAITOK 0
#define Z_ZERO 1

struct fsioc_cas_bsdflags { uint32_t expected_flags, new_flags, actual_flags; };
#define FSIOC_CAS_BSDFLAGS _IOWR('A', 20, struct fsioc_cas_bsdflags)

typedef struct vnode *vnode_t;
typedef void *vfs_context_t;
typedef int (*apfs_dir_cb)(void *ctx, const char *name, size_t name_len, uint64_t file_id, uint8_t d_type);

struct apfs_nx { uint32_t block_size; };
struct apfs_vol { uint16_t role; };
struct apfs_wtx; /* opaque to vnode operations */
struct apfs_wattr { uint32_t set, flags; uint64_t iflags_on, iflags_off; };
struct apfs_inode {
    uint64_t obj_id, parent_id, internal_flags, size, alloced_size;
    uint32_t bsd_flags, write_gen;
    uint16_t mode;
};
struct apfs_mount {
    struct apfs_nx am_nx;
    struct apfs_vol am_vol;
    uint64_t *am_dirstats;
    uint32_t am_ndirstats, am_dirstat_next;
    struct apfs_wtx *am_w;
};
struct apfs_node {
    struct apfs_mount *an_mount;
    uint64_t an_id;
    struct apfs_inode an_ino;
};
struct vnode { int isdir; struct apfs_node node; };
struct vnop_ioctl_args { vnode_t a_vp; u_long a_command; caddr_t a_data; int a_fflag; vfs_context_t a_context; };

#define APFS_VP(vp) (&(vp)->node)
#define vnode_isdir(vp) ((vp)->isdir != 0)
#define APFS_WCALL(am, an, other, call) ((void)(am), (void)(an), (void)(other), (call))

static void *kalloc_data(size_t sz, int flags) {
    void *p = malloc(sz ? sz : 1);
    if (p && (flags & Z_ZERO)) memset(p, 0, sz);
    return p;
}
static void kfree_data(void *p, size_t sz) { (void)sz; free(p); }
static void apfs_lock_shared(struct apfs_mount *am) { (void)am; }
static void apfs_unlock_shared(struct apfs_mount *am) { (void)am; }
static void apfs_lock_exclusive(struct apfs_mount *am) { (void)am; }
static void apfs_unlock_exclusive(struct apfs_mount *am) { (void)am; }
static struct apfs_wtx *apfs_wtx_of(struct apfs_mount *am) { return am->am_w; }
static bool mock_wtx_broken = false;
static bool apfs_wtx_broken(const struct apfs_wtx *w) { return w == NULL || mock_wtx_broken; }
static int apfs_sync_pages(vnode_t vp, bool wait) { (void)vp; (void)wait; return 0; }
static int apfs_wflush(struct apfs_mount *am) { (void)am; return 0; }
static bool apfs_has_decmpfs(struct apfs_mount *am, struct apfs_node *an) { (void)am; (void)an; return false; }
static void apfs_node_refresh(struct apfs_mount *am, struct apfs_node *an) { (void)am; (void)an; }
static void apfs_wdirty(struct apfs_mount *am, bool here) { (void)am; (void)here; }
static int apfs_w_setattr(struct apfs_wtx *w, uint64_t id, struct apfs_wattr *a) { (void)w; (void)id; (void)a; return 0; }
static uint64_t apfs_parent_syncroot(struct apfs_mount *am, struct apfs_node *an) { (void)am; (void)an; return 0; }
static int mock_xattr_set_calls = 0;
static int mock_xattr_rm_calls = 0;
static int apfs_w_setxattr(struct apfs_wtx *w, uint64_t id, const char *name, const void *data, size_t len, int flags) {
    (void)w; (void)id; (void)name; (void)data; (void)len; (void)flags;
    mock_xattr_set_calls++;
    return 0;
}
static int apfs_w_rmxattr(struct apfs_wtx *w, uint64_t id, const char *name) {
    (void)w; (void)id; (void)name;
    mock_xattr_rm_calls++;
    return 0;
}
static int apfs_graft_ioctl(vnode_t vp, u_long cmd, caddr_t data, vfs_context_t ctx) {
    (void)vp; (void)cmd; (void)data; (void)ctx; return ENOTTY;
}

/* Mock tree: dir 10 -> {file 11 (1234B), dir 12 -> {file 13 (5000B, alloc 8192)}} */
static struct apfs_inode mock_inodes[16];
static int mock_has_file13 = 0;
static unsigned files, subdirs, chain, branches, leaves;
static int missing, read_error;
static uint64_t alloc, logical;

static int apfs_inode_get(struct apfs_vol *vol, uint64_t id, struct apfs_inode *out) {
    (void)vol;
    if (id == 11 && missing) return ENOENT;
    if (id >= 100) {
        *out = (struct apfs_inode){
            .obj_id = id, .mode = id < 100000 ? APFS_S_IFDIR : APFS_S_IFREG,
            .alloced_size = alloc, .size = logical
        };
        return 0;
    }
    if (id >= 16 || mock_inodes[id].obj_id != id) return ENOENT;
    *out = mock_inodes[id];
    return 0;
}

static int apfs_readdir(struct apfs_vol *vol, uint64_t dir_id, apfs_dir_cb cb, void *ctx) {
    (void)vol;
    if (dir_id == 12 && read_error) return EIO;
    if (files || subdirs || chain || branches) {
        unsigned nf = 0, nd = 0;
        uint64_t first = 100;
        if (dir_id == 10) {
            nf = files;
            nd = chain ? 1 : subdirs + branches;
        } else if (chain && dir_id < 100 + chain - 1) {
            first = dir_id + 1;
            nd = 1;
        } else if (branches) {
            nf = leaves;
        }
        for (unsigned i = 0; i < nd; ++i) {
            int e = cb(ctx, "d", 1, first + i, 4);
            if (e) return e;
        }
        for (unsigned i = 0; i < nf; ++i) {
            int e = cb(ctx, "f", 1, 100000 + dir_id * 10000 + i, 8);
            if (e) return e;
        }
        return 0;
    }
    if (dir_id == 10) {
        if (mock_inodes[11].obj_id == 11) cb(ctx, "f1", 2, 11, 8);
        if (mock_inodes[12].obj_id == 12) cb(ctx, "sub", 3, 12, 4);
    } else if (dir_id == 12) {
        if (mock_has_file13 && mock_inodes[13].obj_id == 13) cb(ctx, "f2", 2, 13, 8);
    }
    return 0;
}
"""

TESTS = r"""
struct apfs_wtx { int dummy; };
int main(void) {
    struct apfs_wtx wtx = {0};
    struct apfs_mount am = { .am_nx = { .block_size = 4096 }, .am_w = &wtx };

    mock_inodes[10] = (struct apfs_inode){ .obj_id = 10, .mode = APFS_S_IFDIR | 0755, .write_gen = 1 };
    mock_inodes[11] = (struct apfs_inode){ .obj_id = 11, .mode = APFS_S_IFREG | 0644, .size = 1234, .alloced_size = 0, .write_gen = 1 };
    mock_inodes[12] = (struct apfs_inode){ .obj_id = 12, .mode = APFS_S_IFDIR | 0755, .write_gen = 1 };
    mock_inodes[13] = (struct apfs_inode){ .obj_id = 13, .mode = APFS_S_IFREG | 0644, .size = 5000, .alloced_size = 8192, .write_gen = 2 };

    struct vnode dir_vp = { .isdir = 1, .node = { .an_mount = &am, .an_id = 10, .an_ino = mock_inodes[10] } };
    struct vnode reg_vp = { .isdir = 0, .node = { .an_mount = &am, .an_id = 11, .an_ino = mock_inodes[11] } };

    /* A writable mount does not prove exclusive ownership of trailing blocks.
       The ioctl must neither mutate the request nor report a no-op success. */
    uint64_t size = 16ULL << 30;
    struct vnop_ioctl_args grow = { .a_vp = &dir_vp, .a_command = APFS_IOC_RESIZE_CONTAINER,
                                   .a_data = (caddr_t)&size };
    assert(apfs_vnop_ioctl(&grow) == ENOTSUP && size == (16ULL << 30));
    size = 0;
    assert(apfs_vnop_ioctl(&grow) == ENOTSUP && size == 0);
    mock_wtx_broken = true;
    assert(apfs_vnop_ioctl(&grow) == EROFS);
    mock_wtx_broken = false;

    /* 1. Purgeable ioctls match macOS APFS contract (no ENOTTY). */
    uint64_t pflags = 0xdeadbeefULL;
    struct vnop_ioctl_args ap = { .a_vp = &dir_vp, .a_command = APFS_IOC_GET_PURGEABLE_FLAGS, .a_data = (caddr_t)&pflags };
    assert(apfs_vnop_ioctl(&ap) == 0 && pflags == 0);

    struct apfs_purgeable_info pinfo;
    memset(&pinfo, 0xaa, sizeof(pinfo));
    ap = (struct vnop_ioctl_args){ .a_vp = &reg_vp, .a_command = APFS_IOC_GET_PURGEABLE_INFO, .a_data = (caddr_t)&pinfo };
    assert(apfs_vnop_ioctl(&ap) == 0);
    for (int i = 0; i < 6; i++) assert(pinfo.words[i] == 0);

    struct apfs_update_purgency up = { .words = { 1, 2, 3 } };
    ap = (struct vnop_ioctl_args){ .a_vp = &dir_vp, .a_command = APFS_IOC_UPDATE_PURGENCY, .a_data = (caddr_t)&up };
    assert(apfs_vnop_ioctl(&ap) == 0);

    struct apfs_purgeable_ext pext;
    memset(&pext, 0x77, sizeof(pext));
    ap = (struct vnop_ioctl_args){ .a_vp = &dir_vp, .a_command = APFS_IOC_GET_PURGEABLE_EXT, .a_data = (caddr_t)&pext };
    assert(apfs_vnop_ioctl(&ap) == 0 && pext.words[0] == 0 && pext.words[1] == 0);

    struct apfs_purgeable_ext_48 pext48;
    memset(&pext48, 0x88, sizeof(pext48));
    ap = (struct vnop_ioctl_args){ .a_vp = &dir_vp, .a_command = APFS_IOC_GET_PURGEABLE_EXT_48, .a_data = (caddr_t)&pext48 };
    assert(apfs_vnop_ioctl(&ap) == 0);
    for (int i = 0; i < 6; i++) assert(pext48.words[i] == 0);

    memset(&pext48, 0x99, sizeof(pext48));
    ap = (struct vnop_ioctl_args){ .a_vp = &dir_vp, .a_command = APFS_IOC_SET_PURGEABLE_EXT, .a_data = (caddr_t)&pext48 };
    assert(apfs_vnop_ioctl(&ap) == 0);
    for (int i = 0; i < 6; i++) assert(pext48.words[i] == 0);

    /* 2. Dir stats on regular file returns EINVAL. */
    uint64_t arg = 0;
    ap = (struct vnop_ioctl_args){ .a_vp = &reg_vp, .a_command = APFS_IOC_MAINTAIN_DIR_STATS, .a_data = (caddr_t)&arg };
    assert(apfs_vnop_ioctl(&ap) == EINVAL);
    struct apfs_dir_stats ds = { .version = 1 };
    ap = (struct vnop_ioctl_args){ .a_vp = &reg_vp, .a_command = APFS_IOC_GET_DIR_STATS, .a_data = (caddr_t)&ds };
    assert(apfs_vnop_ioctl(&ap) == EINVAL);

    /* 3. Dir stats on unenabled directory returns ENOTSUP (not ENOTTY). */
    ap = (struct vnop_ioctl_args){ .a_vp = &dir_vp, .a_command = APFS_IOC_GET_DIR_STATS, .a_data = (caddr_t)&ds };
    assert(apfs_vnop_ioctl(&ap) == ENOTSUP);

    /* A failed checkpoint rejects both enable calls without changing the mount or reply. */
    mock_wtx_broken = true;
    ap = (struct vnop_ioctl_args){ .a_vp = &dir_vp, .a_command = APFS_IOC_MAINTAIN_DIR_STATS, .a_data = (caddr_t)&arg };
    assert(apfs_vnop_ioctl(&ap) == EROFS);
    struct apfs_dir_stats_op set = { .version = 3, .op = APFS_DIR_STATS_OP_SET, .flags = 0x1c };
    ap = (struct vnop_ioctl_args){ .a_vp = &dir_vp, .a_command = APFS_IOC_DIR_STATS_OP, .a_data = (caddr_t)&set };
    assert(apfs_vnop_ioctl(&ap) == EROFS);
    assert(am.am_ndirstats == 0 && am.am_dirstats == NULL && set.flags == 0x1c);
    mock_wtx_broken = false;

    /* 4. Enable dir stats on dir 10 and query recursive stats. */
    ap = (struct vnop_ioctl_args){ .a_vp = &dir_vp, .a_command = APFS_IOC_MAINTAIN_DIR_STATS, .a_data = (caddr_t)&arg };
    assert(apfs_vnop_ioctl(&ap) == 0);
    memset(&ds, 0, sizeof(ds));
    ds.version = 1;
    ap = (struct vnop_ioctl_args){ .a_vp = &dir_vp, .a_command = APFS_IOC_GET_DIR_STATS, .a_data = (caddr_t)&ds };
    assert(apfs_vnop_ioctl(&ap) == 0);
    assert(ds.num_children == 2); /* f1 + sub */
    assert(ds.total_size == 4096); /* 1234 rounded to 4096 */
    uint64_t gen1 = ds.gen_count;
    assert(gen1 >= 1);

    /* 5. Adding nested file in sub increases num_children, total_size, and gen_count. */
    mock_has_file13 = 1;
    mock_inodes[12].write_gen++;
    memset(&ds, 0, sizeof(ds));
    ds.version = 1;
    assert(apfs_vnop_ioctl(&ap) == 0);
    assert(ds.num_children == 3);
    assert(ds.total_size == 4096 + 8192);
    assert(ds.gen_count > gen1);

    /* 6. Ring-buffer eviction beyond APFS_DIRSTAT_MAX does not crash or leak. */
    for (uint64_t id = 100; id < 106; id++) {
        assert(apfs_dirstat_enable(&am, id) == 0);
    }
    assert(am.am_ndirstats == APFS_DIRSTAT_MAX);

    /* 7. Pre-existing on-disk APFS_INODE_MAINTAIN_DIR_STATS works even if not in am_dirstats. */
    dir_vp.node.an_ino.internal_flags |= APFS_INODE_MAINTAIN_DIR_STATS;
    assert(apfs_vnop_ioctl(&ap) == 0);
    assert(ds.num_children == 3);

    /* No partial results on a read error or on exhausting either bounded buffer. */
#define STAT_ERROR(expected) do { \
    struct apfs_dir_stats before = ds; \
    assert(apfs_vnop_ioctl(&ap) == (expected)); \
    assert(memcmp(&ds, &before, sizeof(ds)) == 0); \
} while (0)
    read_error = 1;
    STAT_ERROR(EIO);
    read_error = 0;
    missing = 1;
    STAT_ERROR(ENOENT);
    missing = 0;
    files = APFS_DIRSTAT_BATCH_MAX;
    logical = 1;
    assert(apfs_vnop_ioctl(&ap) == 0 && ds.num_children == files && ds.total_size == files * 4096ULL);
    ++files;
    STAT_ERROR(EOVERFLOW);
    files = 0;
    subdirs = APFS_DIRSTAT_QUEUE_MAX;
    assert(apfs_vnop_ioctl(&ap) == 0 && ds.num_children == subdirs);
    ++subdirs;
    STAT_ERROR(EOVERFLOW);
    subdirs = 0;
    /* A deep tree with only one pending directory fits in the same bounded memory. */
    chain = APFS_DIRSTAT_QUEUE_MAX + 10;
    assert(apfs_vnop_ioctl(&ap) == 0 && ds.num_children == chain);
    chain = 0;
    branches = 16; /* Keep each branch within the bounded 2048-entry batch. */
    leaves = APFS_DIRSTAT_NODES_MAX / branches - 1;
    assert(apfs_vnop_ioctl(&ap) == 0 && ds.num_children == APFS_DIRSTAT_NODES_MAX);
    assert(ds.total_size == (APFS_DIRSTAT_NODES_MAX - branches) * 4096ULL);
    ++leaves;
    STAT_ERROR(EOVERFLOW);
    branches = 0;
    files = 1;
    logical = UINT64_MAX;
    STAT_ERROR(EOVERFLOW);
    alloc = UINT64_MAX / 2 + 1;
    files = 2;
    STAT_ERROR(EOVERFLOW);
    files = 0;
    assert(apfs_vnop_ioctl(&ap) == 0 && ds.num_children == 3 && ds.total_size == 12288);
    /* 8. APFS_IOC_GET_VOLUME_ROLE returns on-disk role, or DATA for writable NONE mount. */
    uint16_t role = 0;
    ap = (struct vnop_ioctl_args){ .a_vp = &dir_vp, .a_command = APFS_IOC_GET_VOLUME_ROLE, .a_data = (caddr_t)&role };
    assert(apfs_vnop_ioctl(&ap) == 0 && role == APFS_VOL_ROLE_DATA);
    am.am_vol.role = APFS_VOL_ROLE_SYSTEM;
    assert(apfs_vnop_ioctl(&ap) == 0 && role == APFS_VOL_ROLE_SYSTEM);
    am.am_vol.role = APFS_VOL_ROLE_NONE;

    /* 9. APFS_IOC_DIR_STATS_OP (SpaceAttribution SAF contract). */
    dir_vp.node.an_ino.internal_flags &= ~APFS_INODE_MAINTAIN_DIR_STATS;
    struct apfs_dir_stats_op op = { .version = 3, .op = APFS_DIR_STATS_OP_GET, .flags = 1 };
    ap = (struct vnop_ioctl_args){ .a_vp = &dir_vp, .a_command = APFS_IOC_DIR_STATS_OP, .a_data = (caddr_t)&op };
    assert(apfs_vnop_ioctl(&ap) == ENOTSUP);

    memset(&op, 0, sizeof(op));
    op.version = 3;
    op.op = APFS_DIR_STATS_OP_SET;
    op.flags = 0x1c;
    assert(apfs_vnop_ioctl(&ap) == 0);
    assert((op.flags & APFS_DIR_STATS_FLAG_SAF) != 0);

    memset(&op, 0, sizeof(op));
    op.version = 3;
    op.op = APFS_DIR_STATS_OP_GET;
    op.flags = 1;
    assert(apfs_vnop_ioctl(&ap) == 0);
    assert((op.flags & APFS_DIR_STATS_FLAG_SAF) != 0);
    assert((op.flags & 0x10ULL) == 0);
    assert((op.valid_fields & APFS_DIR_STATS_VALID_SAF) == APFS_DIR_STATS_VALID_SAF);
    assert(op.origin_id == 10 && op.dir_stats_key == 10 && op.parent_dir_stats_key == 0);
    assert(op.num_children == 3 && op.total_size == 4096 + 8192);
    assert(op.clone_size == 0 && op.purgeable_size == 0);

    /* Lookup by origin_id and by dir_stats_key on volume root. */
    memset(&op, 0, sizeof(op));
    op.version = 1;
    op.op = APFS_DIR_STATS_OP_GET;
    op.flags = 1 | APFS_DIR_STATS_FLAG_BY_INO;
    op.origin_id = 10;
    assert(apfs_vnop_ioctl(&ap) == 0 && op.dir_stats_key == 10);

    memset(&op, 0, sizeof(op));
    op.version = 1;
    op.op = APFS_DIR_STATS_OP_GET;
    op.flags = 1 | APFS_DIR_STATS_FLAG_BY_KEY;
    op.dir_stats_key = 10;
    assert(apfs_vnop_ioctl(&ap) == 0 && op.origin_id == 10 && op.parent_dir_stats_key == 0);

    /* 10. Clone info, FS purgeable, and clonegroup iterate contracts. */
    struct apfs_clone_info ci = { .flags = 0xFF, .dstream_id = 0 };
    ap = (struct vnop_ioctl_args){ .a_vp = &reg_vp, .a_command = APFS_IOC_GET_CLONE_INFO, .a_data = (caddr_t)&ci };
    assert(apfs_vnop_ioctl(&ap) == 0 && ci.flags == 0 && ci.dstream_id == 11);

    struct apfs_fs_purgeable fsp;
    memset(&fsp, 0x55, sizeof(fsp));
    ap = (struct vnop_ioctl_args){ .a_vp = &dir_vp, .a_command = APFS_IOC_GET_FS_PURGEABLE, .a_data = (caddr_t)&fsp };
    assert(apfs_vnop_ioctl(&ap) == 0 && fsp.words[0] == 0 && fsp.words[28] == 0);

    struct apfs_clonegroup_iterate cgi = {0};
    ap = (struct vnop_ioctl_args){ .a_vp = &dir_vp, .a_command = APFS_IOC_CLONEGROUP_ITERATE, .a_data = (caddr_t)&cgi };
    assert(apfs_vnop_ioctl(&ap) == ENOTSUP);

    /* 11. FPFS dataless cmpfs, sync root, and revoke children contracts. */
    uint8_t decmp_hdr[16] = {
        0x66, 0x70, 0x6d, 0x63, /* 'fpmc' */
        0x01, 0x00, 0x00, 0x80, /* 0x80000001 dataless */
        0x00, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
    };
    struct apfs_dataless_cmpfs_arg darg = { .data_ptr = (uint64_t)(uintptr_t)decmp_hdr, .data_len = sizeof(decmp_hdr) };
    ap = (struct vnop_ioctl_args){ .a_vp = &reg_vp, .a_command = APFS_IOC_SET_DATALESS_CMPFS_ATTRS, .a_data = (caddr_t)&darg };
    assert(apfs_vnop_ioctl(&ap) == 0 && mock_xattr_set_calls == 1);

    /* IOC arguments are byte buffers. Exercise valid fields at an odd address
     * as well as native alignment, without changing either 64-bit ABI. */
    _Alignas(uint64_t) unsigned char packed_arg[sizeof(darg) + 2] = { 0 };
    memcpy(packed_arg + 1, &darg, sizeof(darg));
    ap.a_data = (caddr_t)(packed_arg + 1);
    assert(apfs_vnop_ioctl(&ap) == 0 && mock_xattr_set_calls == 2);
    ap.a_data = (caddr_t)&darg;

    uint8_t bad_hdr[16] = { 0 };
    darg.data_ptr = (uint64_t)(uintptr_t)bad_hdr;
    assert(apfs_vnop_ioctl(&ap) == EINVAL);
    darg.data_len = 8;
    assert(apfs_vnop_ioctl(&ap) == EINVAL);

    uint32_t unset_arg = 0;
    ap = (struct vnop_ioctl_args){ .a_vp = &reg_vp, .a_command = APFS_IOC_UNSET_DATALESS_CMPFS_ATTRS, .a_data = (caddr_t)&unset_arg };
    assert(apfs_vnop_ioctl(&ap) == 0 && mock_xattr_rm_calls == 1);

    uint64_t rev_arg = 0;
    ap = (struct vnop_ioctl_args){ .a_vp = &reg_vp, .a_command = APFS_IOC_REVOKE_CHILDREN, .a_data = (caddr_t)&rev_arg };
    assert(apfs_vnop_ioctl(&ap) == ENOTDIR);
    ap = (struct vnop_ioctl_args){ .a_vp = &dir_vp, .a_command = APFS_IOC_REVOKE_CHILDREN, .a_data = (caddr_t)&rev_arg };
    assert(apfs_vnop_ioctl(&ap) == 0);

    uint64_t sr_id = 999;
    dir_vp.node.an_ino.internal_flags |= APFS_INODE_IS_SYNC_ROOT;
    ap = (struct vnop_ioctl_args){ .a_vp = &dir_vp, .a_command = APFS_IOC_GET_SYNC_ROOT, .a_data = (caddr_t)&sr_id };
    assert(apfs_vnop_ioctl(&ap) == 0 && sr_id == dir_vp.node.an_id);
    _Alignas(uint64_t) unsigned char packed_id[sizeof(sr_id) + 2];
    memset(packed_id, 0x5a, sizeof(packed_id));
    ap.a_data = (caddr_t)(packed_id + 1);
    assert(apfs_vnop_ioctl(&ap) == 0);
    memcpy(&sr_id, packed_id + 1, sizeof(sr_id));
    assert(sr_id == dir_vp.node.an_id && packed_id[0] == 0x5a && packed_id[sizeof(sr_id) + 1] == 0x5a);

    kfree_data(am.am_dirstats, APFS_DIRSTAT_MAX * sizeof(*am.am_dirstats));
    puts("PASS: APFS vnop_ioctl dir-stats and purgeable contract tests passed");
    return 0;
}
"""


def main():
    prod = extract_ioctl_block()
    with tempfile.TemporaryDirectory(prefix="apfs-ioctl-") as directory:
        cfile = Path(directory) / "test.c"
        binary = Path(directory) / "test"
        cfile.write_text(HARNESS + "\n" + prod + "\n" + TESTS)
        subprocess.run(
            [os.environ.get("CC", "cc"), "-std=c11", "-Wall", "-Wextra", "-Werror",
             "-Wno-unused-function", "-DKERNEL=1", "-I", str(APFS_DIR), "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
             str(cfile), "-o", str(binary)],
            check=True,
        )
        subprocess.run([str(binary)], check=True)


if __name__ == "__main__":
    main()
