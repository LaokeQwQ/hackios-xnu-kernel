#!/usr/bin/env python3
"""Host ASan+UBSan unit test for annibale_adsp_apps_std_persist.inc + annibale_adsp_apps_std.inc.

Builds a synthetic read-only ext4 UFS 'persist' partition image in memory (with both extent-tree
multi-block files and legacy direct-block files, plus 64-bit group descriptors) and verifies:
  1. Corrupt/missing superblock fails cleanly without mounting.
  2. Valid ext4 mounts, parses sensors/registry/parsed_file_list.csv (including SM8750 node names
     like 'pakala_bmi26x_0.json.bmi26x_0.accel.config') and sensors/registry/registry/.
  3. Virtual /vendor/etc/sensors/sns_reg_config, /odm/etc/sensors/config/json.lst, and matching
     mtime/size "{}\\n" .json stubs serve cleanly through adsp_fastrpc_handle_apps_std().
  4. Writes (<dir>/DIR writability probe, append to existing ext4 file, fremove tombstone, mkdir)
     succeed strictly in the RAM overlay while the backing UFS persist image stays bit-for-bit untouched.
  5. Malformed extent-tree headers fail safely with zero unbounded loops.
"""
import os
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
INC_DIR = ROOT / "xnu/files/bsd/dev/annibale"

HARNESS = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define ADSP_FASTRPC_HOST_TEST 1
#define ADSP_APPS_STD_PERSIST_HOST_TEST 1

#define say(fmt, ...) do { if (0) printf(fmt, ##__VA_ARGS__); } while (0)
#define Z_WAITOK 0
static void *kalloc_data(size_t sz, int flags) { (void)flags; return calloc(1, sz ? sz : 1); }
static void kfree_data(void *p, size_t sz) { (void)sz; free(p); }

#ifndef __APPLE__
static size_t strlcpy(char *dst, const char *src, size_t size) {
    size_t len = strlen(src);
    if (size > 0) {
        size_t copy = len >= size ? size - 1 : len;
        memcpy(dst, src, copy);
        dst[copy] = '\0';
    }
    return len;
}
static char *strnstr(const char *hay, const char *needle, size_t len) {
    size_t nlen = strlen(needle);
    if (nlen == 0) return (char *)hay;
    for (size_t i = 0; i < len && hay[i] != '\0'; i++) {
        if (i + nlen <= len && strncmp(hay + i, needle, nlen) == 0) return (char *)(hay + i);
    }
    return NULL;
}
#endif

/* Wire types matching annibale_adsp_fastrpc_rpc.inc */
struct adsp_fastrpc_rev_arg { uint8_t *pv; uint32_t len; };
struct apps_std_stat_wire {
    uint64_t dev, ino;
    uint32_t mode, nlink;
    uint64_t rdev, size;
    int64_t atime, atimensec, mtime, mtimensec, ctime, ctimensec;
};
#define ADSP_SC_METHOD(sc)  (((sc) >> 24) & 0xffu)
#define ADSP_SC_INBUFS(sc)  (((sc) >> 16) & 0xffu)
#define ADSP_SC_OUTBUFS(sc) (((sc) >> 8) & 0xffu)
#define MAKE_SC(m, ni, no)  (((uint32_t)(m) << 24) | ((uint32_t)(ni) << 16) | ((uint32_t)(no) << 8))

/* Synthetic 256 KiB UFS 'persist' ext4 image (64 blocks * 4096 B). */
#define IMG_BLK_SZ 4096u
#define IMG_BLOCKS 64u
#define IMG_BYTES  (IMG_BLK_SZ * IMG_BLOCKS)
static uint8_t g_img[IMG_BYTES];
static uint8_t g_img_ref[IMG_BYTES];
static bool g_ufs_online = false;

static int annibale_ufs_part_read(const char *part_name, uint64_t offset, void *buf, uint64_t len) {
    if (!g_ufs_online || part_name == NULL || strcmp(part_name, "persist") != 0) return ENOENT;
    if (offset >= IMG_BYTES || len > IMG_BYTES - offset) return EINVAL;
    memcpy(buf, g_img + offset, (size_t)len);
    return 0;
}

/* Forward-declare persist hooks routed by annibale_adsp_apps_std.inc in host persist mode */
static bool adsp_apps_std_store_ready(void);
static int adsp_apps_std_vfs_load(const char *local, uint8_t **data_out, uint64_t *size_out);
static int adsp_apps_std_vfs_write(const char *local, const uint8_t *data, uint64_t len,
    uint64_t offset, bool append, bool create, bool truncate);
static int adsp_apps_std_vfs_stat(const char *local, struct apps_std_stat_wire *st);
static int adsp_apps_std_vfs_listdir(const char *local, uint8_t **blob_out, uint32_t *len_out);
static int adsp_apps_std_vfs_unlink(const char *local);
static int adsp_apps_std_vfs_mkdir(const char *local);

#include "annibale_adsp_apps_std.inc"

static bool adsp_apps_std_store_ready(void) { return adsp_persist_vfs_ready(); }
static int adsp_apps_std_vfs_load(const char *l, uint8_t **d, uint64_t *s) { return adsp_persist_vfs_load(l, d, s); }
static int adsp_apps_std_vfs_write(const char *l, const uint8_t *d, uint64_t n, uint64_t o, bool a, bool c, bool t) {
    return adsp_persist_vfs_write(l, d, n, o, a, c, t);
}
static int adsp_apps_std_vfs_stat(const char *l, struct apps_std_stat_wire *st) { return adsp_persist_vfs_stat(l, st); }
static int adsp_apps_std_vfs_listdir(const char *l, uint8_t **b, uint32_t *n) { return adsp_persist_vfs_listdir(l, b, n); }
static int adsp_apps_std_vfs_unlink(const char *l) { return adsp_persist_vfs_unlink(l); }
static int adsp_apps_std_vfs_mkdir(const char *l) { return adsp_persist_vfs_mkdir(l); }

/* ---- Synthetic ext4 builder ---------------------------------------------------------------- */
static void wr16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void wr32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}

static uint8_t *inode_ptr(uint32_t ino) {
    /* Inode table placed at block 4, inode_size = 256 */
    return g_img + 4u * IMG_BLK_SZ + (size_t)(ino - 1u) * 256u;
}

static void write_inode_extent(uint32_t ino, uint16_t mode, uint64_t size, int32_t mtime,
    uint32_t pblk, uint16_t blk_cnt) {
    uint8_t *ip = inode_ptr(ino);
    memset(ip, 0, 256u);
    wr16(ip + 0x00, mode);
    wr32(ip + 0x04, (uint32_t)size);
    wr32(ip + 0x08, (uint32_t)mtime);
    wr32(ip + 0x0c, (uint32_t)mtime);
    wr32(ip + 0x10, (uint32_t)mtime);
    wr16(ip + 0x1a, (mode & 0x4000u) ? 2u : 1u);
    wr32(ip + 0x20, ADSP_EXT4_EXTENTS_FL);
    wr32(ip + 0x6c, (uint32_t)(size >> 32));
    uint8_t *ex = ip + 0x28;
    wr16(ex + 0, ADSP_EXT4_EXT_MAGIC);
    wr16(ex + 2, 1u); /* entries */
    wr16(ex + 4, 4u); /* max */
    wr16(ex + 6, 0u); /* depth 0 leaf */
    wr32(ex + 12, 0u); /* ee_block */
    wr16(ex + 16, blk_cnt); /* ee_len */
    wr16(ex + 18, 0u); /* ee_start_hi */
    wr32(ex + 20, pblk); /* ee_start_lo */
}

static void write_inode_legacy(uint32_t ino, uint16_t mode, uint32_t size, int32_t mtime, uint32_t pblk) {
    uint8_t *ip = inode_ptr(ino);
    memset(ip, 0, 256u);
    wr16(ip + 0x00, mode);
    wr32(ip + 0x04, size);
    wr32(ip + 0x08, (uint32_t)mtime);
    wr32(ip + 0x0c, (uint32_t)mtime);
    wr32(ip + 0x10, (uint32_t)mtime);
    wr16(ip + 0x1a, 1u);
    wr32(ip + 0x20, 0u); /* legacy direct blocks */
    wr32(ip + 0x28, pblk);
}

static uint32_t dir_add(uint8_t *blk, uint32_t off, uint32_t ino, uint8_t ftype, const char *name, bool last) {
    size_t nlen = strlen(name);
    uint16_t rlen = last ? (uint16_t)(IMG_BLK_SZ - off) : (uint16_t)((8u + nlen + 3u) & ~3u);
    wr32(blk + off + 0, ino);
    wr16(blk + off + 4, rlen);
    blk[off + 6] = (uint8_t)nlen;
    blk[off + 7] = ftype;
    memcpy(blk + off + 8, name, nlen);
    return off + rlen;
}

static void build_persist_ext4(void) {
    memset(g_img, 0, sizeof(g_img));
    /* Superblock at +1024: 4 KiB blocks, 64-bit group desc (64 B), inode_size = 256 */
    uint8_t *sb = g_img + 1024u;
    wr32(sb + 0x00, 32u);            /* s_inodes_count */
    wr32(sb + 0x04, IMG_BLOCKS);     /* s_blocks_count_lo */
    wr32(sb + 0x18, 2u);             /* s_log_block_size -> 4096 B */
    wr32(sb + 0x20, IMG_BLOCKS);     /* s_blocks_per_group */
    wr32(sb + 0x28, 32u);            /* s_inodes_per_group */
    wr16(sb + 0x38, ADSP_EXT4_MAGIC);
    wr32(sb + 0x4c, 1u);             /* s_rev_level = DYNAMIC */
    wr16(sb + 0x58, 256u);           /* s_inode_size */
    wr32(sb + 0x60, ADSP_EXT4_INCOMPAT_64BIT);
    wr16(sb + 0xfe, 64u);            /* s_desc_size */

    /* Group descriptor 0 at block 1 (offset 4096): inode table at block 4 */
    uint8_t *gd = g_img + IMG_BLK_SZ;
    wr32(gd + 0x08, 4u);

    /* Inodes: 2=/, 11=sensors/, 12=sensors/registry/, 13=sensors/registry/registry/,
     * 14=parsed_file_list.csv (extent), 15=bmi26x_0.accel.config (2-block extent),
     * 16=als_0.config (legacy direct block), 17=corrupt_extent.bin */
    uint32_t off;
    uint8_t *b10 = g_img + 10u * IMG_BLK_SZ;
    off = dir_add(b10, 0, 2, 2, ".", false);
    off = dir_add(b10, off, 2, 2, "..", false);
    dir_add(b10, off, 11, 2, "sensors", true);
    write_inode_extent(2, 0x41ed, IMG_BLK_SZ, 1700000000, 10, 1);

    uint8_t *b11 = g_img + 11u * IMG_BLK_SZ;
    off = dir_add(b11, 0, 11, 2, ".", false);
    off = dir_add(b11, off, 2, 2, "..", false);
    dir_add(b11, off, 12, 2, "registry", true);
    write_inode_extent(11, 0x41ed, IMG_BLK_SZ, 1700000000, 11, 1);

    uint8_t *b12 = g_img + 12u * IMG_BLK_SZ;
    off = dir_add(b12, 0, 12, 2, ".", false);
    off = dir_add(b12, off, 11, 2, "..", false);
    off = dir_add(b12, off, 13, 2, "registry", false);
    dir_add(b12, off, 14, 1, "parsed_file_list.csv", true);
    write_inode_extent(12, 0x41ed, IMG_BLK_SZ, 1700000000, 12, 1);

    uint8_t *b13 = g_img + 13u * IMG_BLK_SZ;
    off = dir_add(b13, 0, 13, 2, ".", false);
    off = dir_add(b13, off, 12, 2, "..", false);
    off = dir_add(b13, off, 15, 1, "bmi26x_0.accel.config", false);
    off = dir_add(b13, off, 16, 1, "als_0.config", false);
    dir_add(b13, off, 17, 1, "corrupt_extent.bin", true);
    write_inode_extent(13, 0x41ed, IMG_BLK_SZ, 1700000000, 13, 1);

    const char csv[] =
        "pakala_bmi26x_0.json.bmi26x_0.accel.config,1700000111,4096\n"
        "/odm/etc/sensors/config/sns_als.json,2048,1700000222\n";
    memcpy(g_img + 14u * IMG_BLK_SZ, csv, sizeof(csv) - 1u);
    write_inode_extent(14, 0x81a4, sizeof(csv) - 1u, 1700000100, 14, 1);

    /* Multi-block extent file (5000 B across blocks 15 and 16) */
    for (uint32_t i = 0; i < 5000u; i++) g_img[15u * IMG_BLK_SZ + i] = (uint8_t)((i * 31u + 7u) & 0xffu);
    write_inode_extent(15, 0x81a4, 5000u, 1700000111, 15, 2);

    /* Legacy direct-block file at block 17 */
    const char als_cfg[] = "ALS=1\n";
    memcpy(g_img + 17u * IMG_BLK_SZ, als_cfg, sizeof(als_cfg) - 1u);
    write_inode_legacy(16, 0x81a4, sizeof(als_cfg) - 1u, 1700000222, 17);

    /* Corrupted extent inode: depth 1 pointing back to itself with depth 1 (must fail cleanly) */
    write_inode_extent(17, 0x81a4, 4096u, 1700000000, 18, 1);
    uint8_t *bad_ex = inode_ptr(17) + 0x28;
    wr16(bad_ex + 6, 1u); /* depth=1 */
    wr32(bad_ex + 12, 0u);
    wr32(bad_ex + 16, 18u); /* leaf blk 18 */
    wr16(bad_ex + 20, 0u);
    uint8_t *b18 = g_img + 18u * IMG_BLK_SZ;
    wr16(b18 + 0, ADSP_EXT4_EXT_MAGIC);
    wr16(b18 + 2, 1u);
    wr16(b18 + 6, 1u); /* invalid non-decreasing depth -> must abort immediately */

    memcpy(g_img_ref, g_img, sizeof(g_img));
}

/* Helpers to call adsp_fastrpc_handle_apps_std() cleanly */
static int32_t rpc_fopen(const char *path, const char *mode, int32_t *fd_out) {
    uint32_t prim[2] = { (uint32_t)strlen(path) + 1u, (uint32_t)strlen(mode) + 1u };
    struct adsp_fastrpc_rev_arg pra[4] = {
        { (uint8_t *)prim, sizeof(prim) },
        { (uint8_t *)(uintptr_t)path, prim[0] },
        { (uint8_t *)(uintptr_t)mode, prim[1] },
        { (uint8_t *)fd_out, 4u },
    };
    return adsp_fastrpc_handle_apps_std(1u, MAKE_SC(APPS_STD_OP_FOPEN, 3u, 1u), pra);
}

static int32_t rpc_fread(int32_t fd, uint8_t *buf, uint32_t cap, uint32_t *got_out, int32_t *eof_out) {
    uint32_t in_p[2] = { (uint32_t)fd, cap };
    uint32_t out_p[2] = { 0, 0 };
    struct adsp_fastrpc_rev_arg pra[3] = {
        { (uint8_t *)in_p, sizeof(in_p) },
        { (uint8_t *)out_p, sizeof(out_p) },
        { buf, cap },
    };
    int32_t rc = adsp_fastrpc_handle_apps_std(1u, MAKE_SC(APPS_STD_OP_FREAD, 1u, 2u), pra);
    *got_out = out_p[0];
    *eof_out = (int32_t)out_p[1];
    return rc;
}

static int32_t rpc_fwrite(int32_t fd, const void *buf, uint32_t len) {
    uint32_t in_p[2] = { (uint32_t)fd, len };
    uint32_t out_p[2] = { 0, 0 };
    struct adsp_fastrpc_rev_arg pra[3] = {
        { (uint8_t *)in_p, sizeof(in_p) },
        { (uint8_t *)(uintptr_t)buf, len },
        { (uint8_t *)out_p, sizeof(out_p) },
    };
    return adsp_fastrpc_handle_apps_std(1u, MAKE_SC(APPS_STD_OP_FWRITE, 2u, 1u), pra);
}

static int32_t rpc_fclose(int32_t fd) {
    struct adsp_fastrpc_rev_arg pra[1] = { { (uint8_t *)&fd, 4u } };
    return adsp_fastrpc_handle_apps_std(1u, MAKE_SC(APPS_STD_OP_FCLOSE, 1u, 0u), pra);
}

static int32_t rpc_stat(const char *path, struct apps_std_stat_wire *st) {
    uint32_t prim[2] = { APPS_STD_EXT_STAT, (uint32_t)strlen(path) + 1u };
    struct adsp_fastrpc_rev_arg pra[3] = {
        { (uint8_t *)prim, sizeof(prim) },
        { (uint8_t *)(uintptr_t)path, prim[1] },
        { (uint8_t *)st, sizeof(*st) },
    };
    return adsp_fastrpc_handle_apps_std(1u, MAKE_SC(APPS_STD_OP_EXT, 2u, 1u), pra);
}

static int32_t rpc_name_only(uint32_t op, const char *path, uint8_t *out, uint32_t out_len) {
    uint32_t prim[1] = { (uint32_t)strlen(path) + 1u };
    struct adsp_fastrpc_rev_arg pra[3] = {
        { (uint8_t *)prim, sizeof(prim) },
        { (uint8_t *)(uintptr_t)path, prim[0] },
        { out, out_len },
    };
    return adsp_fastrpc_handle_apps_std(1u, MAKE_SC(op, 2u, out_len ? 1u : 0u), pra);
}

int main(void) {
    /* 1. Offline/corrupt persist fails cleanly */
    g_ufs_online = false;
    assert(!adsp_apps_std_store_ready());
    g_ufs_online = true;
    memset(g_img, 0, sizeof(g_img));
    assert(!adsp_apps_std_store_ready());

    /* 2. Valid ext4 mounts & indexes parsed_file_list.csv + registry dir */
    build_persist_ext4();
    adsp_persist_vfs_reset();
    assert(adsp_apps_std_store_ready());
    assert(adsp_persist_state.persist_reg_files == 3u);
    assert(adsp_persist_state.json_count == 2u);

    /* 3. Virtual /vendor/etc/sensors/sns_reg_config and /odm/etc/sensors/config/json.lst */
    int32_t fd = -1, eof = 0;
    uint32_t got = 0;
    uint8_t buf[5200];
    assert(rpc_fopen("/vendor/etc/sensors/sns_reg_config", "r", &fd) == 0);
    memset(buf, 0, sizeof(buf));
    assert(rpc_fread(fd, buf, 256u, &got, &eof) == 0 && eof == 1);
    assert(strstr((char *)buf, "version=7\n") != NULL);
    assert(strstr((char *)buf, "file=output=/mnt/vendor/persist/sensors/registry/registry\n") != NULL);
    assert(rpc_fclose(fd) == 0);

    assert(rpc_fopen("/odm/etc/sensors/config/json.lst", "r", &fd) == 0);
    memset(buf, 0, sizeof(buf));
    assert(rpc_fread(fd, buf, 256u, &got, &eof) == 0);
    assert(strstr((char *)buf, "pakala_bmi26x_0.json\n") != NULL);
    assert(strstr((char *)buf, "sns_als.json\n") != NULL);
    assert(rpc_fclose(fd) == 0);

    /* Virtual .json stubs report parsed_file_list.csv mtime/size on stat and "{}\n" on read */
    struct apps_std_stat_wire st = {0};
    assert(rpc_stat("/odm/etc/sensors/config/pakala_bmi26x_0.json", &st) == 0);
    assert(st.mtime == 1700000111LL && st.size == 4096ULL);
    assert(rpc_stat("/vendor/etc/sensors/config/sns_als.json", &st) == 0);
    assert(st.mtime == 1700000222LL && st.size == 2048ULL);
    assert(rpc_fopen("/odm/etc/sensors/config/pakala_bmi26x_0.json", "r", &fd) == 0);
    assert(rpc_fread(fd, buf, 16u, &got, &eof) == 0 && got == 3u && memcmp(buf, "{}\n", 3u) == 0);
    assert(rpc_fclose(fd) == 0);

    /* 4. Multi-block extent file + legacy direct-block file + corrupt extent safety */
    assert(rpc_fopen("/mnt/vendor/persist/sensors/registry/registry/bmi26x_0.accel.config", "r", &fd) == 0);
    assert(rpc_fread(fd, buf, 5000u, &got, &eof) == 0 && got == 5000u && eof == 0);
    for (uint32_t i = 0; i < 5000u; i++) assert(buf[i] == (uint8_t)((i * 31u + 7u) & 0xffu));
    assert(rpc_fclose(fd) == 0);

    assert(rpc_fopen("/mnt/vendor/persist/sensors/registry/registry/als_0.config", "r", &fd) == 0);
    assert(rpc_fread(fd, buf, 64u, &got, &eof) == 0 && got == 6u && memcmp(buf, "ALS=1\n", 6u) == 0);
    assert(rpc_fclose(fd) == 0);

    assert(rpc_fopen("/mnt/vendor/persist/sensors/registry/registry/corrupt_extent.bin", "r", &fd) == EIO);

    /* 5. RAM writable overlay: sns_registry_parser.c "<dir>/DIR" probe + append + unlink + mkdir */
    assert(rpc_fopen("/mnt/vendor/persist/sensors/registry/registry/DIR", "w", &fd) == 0);
    assert(rpc_fwrite(fd, "DIR", 3u) == 0);
    assert(rpc_fclose(fd) == 0);
    uint8_t exists = 0;
    assert(rpc_name_only(APPS_STD_OP_FILE_EXISTS, "/mnt/vendor/persist/sensors/registry/registry/DIR", &exists, 1u) == 0);
    assert(exists == 1u);
    assert(rpc_fopen("/mnt/vendor/persist/sensors/registry/registry/DIR", "r", &fd) == 0);
    assert(rpc_fread(fd, buf, 16u, &got, &eof) == 0 && got == 3u && memcmp(buf, "DIR", 3u) == 0);
    assert(rpc_fclose(fd) == 0);

    /* opendir/readdir merges ext4 + RAM overlay */
    uint64_t dh = 0;
    assert(rpc_name_only(APPS_STD_OP_OPENDIR, "/mnt/vendor/persist/sensors/registry/registry", (uint8_t *)&dh, 8u) == 0);
    bool saw_dir = false, saw_bmi = false;
    for (int iter = 0; iter < 32; iter++) {
        uint8_t dent[APPS_STD_DIRENT_SIZE] = {0};
        struct adsp_fastrpc_rev_arg pra[2] = { { (uint8_t *)&dh, 8u }, { dent, sizeof(dent) } };
        assert(adsp_fastrpc_handle_apps_std(1u, MAKE_SC(APPS_STD_OP_READDIR, 1u, 1u), pra) == 0);
        int32_t b_eof = 0;
        memcpy(&b_eof, dent + 260u, 4u);
        if (b_eof) break;
        const char *name = (const char *)(dent + 4u);
        if (strcmp(name, "DIR") == 0) saw_dir = true;
        if (strcmp(name, "bmi26x_0.accel.config") == 0) saw_bmi = true;
    }
    assert(saw_dir && saw_bmi);
    {
        struct adsp_fastrpc_rev_arg pra[1] = { { (uint8_t *)&dh, 8u } };
        assert(adsp_fastrpc_handle_apps_std(1u, MAKE_SC(APPS_STD_OP_CLOSEDIR, 1u, 0u), pra) == 0);
    }

    /* Append to existing ext4 file stays in RAM overlay */
    assert(rpc_fopen("/mnt/vendor/persist/sensors/registry/registry/als_0.config", "a", &fd) == 0);
    assert(rpc_fwrite(fd, "OK\n", 3u) == 0);
    assert(rpc_fclose(fd) == 0);
    assert(rpc_fopen("/mnt/vendor/persist/sensors/registry/registry/als_0.config", "r", &fd) == 0);
    assert(rpc_fread(fd, buf, 32u, &got, &eof) == 0 && got == 9u && memcmp(buf, "ALS=1\nOK\n", 9u) == 0);
    assert(rpc_fclose(fd) == 0);

    /* Unlink RAM-only file + tombstone ext4 file + mkdir checks */
    assert(rpc_name_only(APPS_STD_OP_FREMOVE, "/mnt/vendor/persist/sensors/registry/registry/DIR", NULL, 0u) == 0);
    assert(rpc_stat("/mnt/vendor/persist/sensors/registry/registry/DIR", &st) == ENOENT);
    assert(rpc_name_only(APPS_STD_OP_FREMOVE, "/mnt/vendor/persist/sensors/registry/registry/als_0.config", NULL, 0u) == 0);
    assert(rpc_stat("/mnt/vendor/persist/sensors/registry/registry/als_0.config", &st) == ENOENT);
    assert(rpc_name_only(APPS_STD_OP_MKDIR, "/mnt/vendor/persist/sensors/registry/registry", NULL, 0u) == EEXIST);
    assert(rpc_name_only(APPS_STD_OP_MKDIR, "/mnt/vendor/persist/sensors/registry/tmp_sub", NULL, 0u) == 0);
    assert(rpc_stat("/mnt/vendor/persist/sensors/registry/tmp_sub", &st) == 0);
    assert(rpc_name_only(APPS_STD_OP_MKDIR, "/vendor/etc/sensors/newdir", NULL, 0u) == EROFS);

    /* Backing UFS persist image MUST remain bit-for-bit untouched */
    assert(memcmp(g_img, g_img_ref, sizeof(g_img)) == 0);
    adsp_fastrpc_close_all_fds();
    adsp_persist_vfs_reset();
    puts("ADSP apps_std UFS persist ext4 + virtual registry + RAM overlay tests: PASS (5/5)");
    return 0;
}
'''


def main() -> int:
    with tempfile.TemporaryDirectory(prefix="adsp-persist-test-") as td:
        src = Path(td) / "test_persist.c"
        exe = Path(td) / "test_persist"
        src.write_text(HARNESS, encoding="utf-8")
        subprocess.run(
            [
                "clang",
                "-std=c11",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-fsanitize=address,undefined",
                "-fno-omit-frame-pointer",
                "-I",
                str(INC_DIR),
                str(src),
                "-o",
                str(exe),
            ],
            check=True,
        )
        env = dict(os.environ)
        env.setdefault("ASAN_OPTIONS", "detect_leaks=0")
        subprocess.run([str(exe)], check=True, env=env)
    return 0


if __name__ == "__main__":
    sys.exit(main())
