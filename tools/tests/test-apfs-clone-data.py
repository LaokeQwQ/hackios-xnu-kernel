#!/usr/bin/env python3
"""Exercise wcl_data and the APFS device callbacks on a counted memory disk."""
import os
from pathlib import Path
import shlex
import subprocess
import tempfile

APFS = Path(__file__).resolve().parents[2] / "xnu/files/bsd/miscfs/apfs"


def between(name, start, end):
    source = (APFS / name).read_text(encoding="utf-8")
    a = source.index(start)
    return source[a:source.index(end, a)]


DISK = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { BS = 4096, BASE = 3 * BS, BYTES = 8 * 1024 * 1024, SRC = 5, DST = SRC + BYTES / BS,
       B_READ, B_WRITE, NOCRED };
typedef uint64_t daddr64_t;
struct disk {
    unsigned char bytes[BASE + (DST + 1) * BS + BYTES];
    unsigned refs, headers, meta, reads, writes, started;
    unsigned read_fail, write_fail, residual, short_count, meta_fail;
};
typedef struct disk *vnode_t;
typedef struct buffer {
    vnode_t dev;
    uintptr_t data;
    uint64_t blk;
    uint32_t count, resid;
    int op;
} *buf_t;
static struct disk disk;
static int vnode_get(vnode_t v) { v->refs++; return 0; }
static void vnode_put(vnode_t v) { assert(v->refs == 1); v->refs--; }
static void vnode_startwrite(vnode_t v) { v->started++; }
static buf_t buf_alloc(vnode_t v) {
    buf_t b = calloc(1, sizeof(*b));
    assert(b && v->refs == 1);
    v->headers++;
    b->dev = v;
    return b;
}
static void buf_free(buf_t b) {
    assert(b->dev->headers == 1);
    b->dev->headers--;
    free(b);
}
static int buf_meta_bread(vnode_t v, daddr64_t block, size_t size, int cred, buf_t *out) {
    assert(size == BS && cred == NOCRED && block < sizeof(v->bytes) / BS);
    *out = buf_alloc(v);
    (*out)->data = (uintptr_t)(v->bytes + block * BS);
    return ++v->meta == v->meta_fail ? EIO : 0;
}
static int VNOP_STRATEGY(buf_t b) {
    vnode_t v = b->dev;
    assert(b->count && b->count <= 128 * 1024 && b->count % BS == 0);
    assert(b->blk * BS + b->count <= sizeof(v->bytes));
    unsigned char *p = v->bytes + b->blk * BS;
    if (b->op == B_READ) {
        if (++v->reads == v->read_fail) return EBUSY;
        if (v->reads == v->short_count) b->count -= BS;
        if (v->reads == v->residual) b->resid = BS;
        memcpy((void *)b->data, p, b->count - b->resid);
    } else {
        assert(b->op == B_WRITE);
        if (++v->writes == v->write_fail) return ENOSPC;
        memcpy(p, (const void *)b->data, b->count);
    }
    return 0;
}
#define buf_biowait(b) 0
#define buf_dataptr(b) ((b)->data)
#define buf_markinvalid(b) ((void)(b))
#define buf_brelse(b) buf_free(b)
#define buf_count(b) ((b)->count)
#define buf_resid(b) ((b)->resid)
#define buf_reset(b, op_) ((b)->op = (op_))
#define buf_setblkno(b, n) ((b)->blk = (n))
#define buf_setlblkno(b, n) assert((b)->blk == (n))
#define buf_setcount(b, n) ((b)->count = (n))
#define buf_setdataptr(b, p) ((b)->data = (p))
"""
MODEL = r"""
struct apfs_nx { struct apfs_dev dev; };
struct apfs_wtx { struct apfs_nx *nx; uint32_t bs; };
struct winode { uint64_t f[1], size, alloced; };
struct wext { uint64_t logical, len, phys; };
static struct wext extents[4];
static uint64_t max_run, truncated;
static int map_error;
#define WINO_PRIVATE 0
#define w_le64(p) (*(p))
static void wi_dstream(struct winode *i, uint64_t *size, uint64_t *alloced) {
    *size = i->size;
    *alloced = i->alloced;
}
static int apfs_w_truncate(struct apfs_wtx *w, uint64_t dst, uint64_t size) {
    assert(w->bs == BS && dst == 2);
    truncated = size;
    return 0;
}
static int we_find(struct apfs_wtx *w, uint64_t stream, uint64_t off, struct wext *e) {
    assert(w->bs == BS && stream == 1);
    for (unsigned j = 0; j < 4; ++j) {
        if (extents[j].len && extents[j].logical == off) {
            *e = extents[j];
            return 0;
        }
    }
    return EIO;
}
static int apfs_w_map(struct apfs_wtx *w, uint64_t dst, uint64_t at, uint64_t n, bool alloc,
                      uint64_t *phys, uint64_t *run) {
    assert(w->bs == BS && dst == 2 && alloc && at % BS == 0 && n % BS == 0);
    if (map_error) return map_error;
    *phys = DST + at / BS;
    *run = n < max_run ? n : max_run;
    return 0;
}
"""
CHECKS = r"""
static uint8_t scratch[WCL_CHUNK];
static uint8_t *const src = disk.bytes + BASE + SRC * BS;
static uint8_t *const dst = disk.bytes + BASE + DST * BS;
static void reset(void) {
    memset(&disk, 0, sizeof(disk));
    memset(extents, 0, sizeof(extents));
    extents[0] = (struct wext){0, BYTES, SRC};
    max_run = WCL_CHUNK;
    truncated = map_error = 0;
    for (unsigned j = 0; j < BYTES; j++) src[j] = (j * 17 + j / BS * 31 + j / 65536) % 251;
    memset(dst, 0xa5, BYTES + BS);
}
static void check(uint64_t size, bool data, int want) {
    struct apfs_devctx dev = {&disk, BS, BASE};
    struct apfs_nx nx = {.dev = {.ctx = &dev, .read = apfs_dev_read, .write = apfs_dev_write,
                               .read_data = data ? apfs_dev_read_data : NULL}};
    struct apfs_wtx tx = {&nx, BS};
    struct winode i = {{1}, size, (size + BS - 1) / BS * BS};
    int result = wcl_data(&tx, &i, 2, scratch);
    assert(result == want && !disk.refs && !disk.headers && disk.started == disk.writes);
    assert(truncated == size && dst[i.alloced] == 0xa5);
}
int main(void) {
    for (int direct = 0; direct < 2; direct++) {
        reset();
        check(BYTES, direct, 0);
        printf("8 MiB data-callback=%d meta=%u data=%u writes=%u\n",
               direct, disk.meta, disk.reads, disk.writes);
        fflush(stdout);
        assert(!memcmp(src, dst, BYTES) && disk.writes == 64);
        assert(disk.meta == (direct ? 0u : 2048u) && disk.reads == (direct ? 64u : 0u));
        reset();
        extents[0] = (struct wext){0, 3 * BS, SRC + 16};
        extents[1] = (struct wext){3 * BS, 2 * BS, 0};
        extents[2] = (struct wext){5 * BS, 5 * BS, SRC + 1};
        max_run = 2 * BS;
        check(10 * BS - 11, direct, 0);
        assert(!memcmp(dst, src + 16 * BS, 3 * BS));
        for (int j = 3 * BS; j < 5 * BS; j++) assert(dst[j] == 0xa5);
        assert(!memcmp(dst + 5 * BS, src + BS, 5 * BS) && disk.writes == 5);
        reset();
        check(0, direct, 0);
        assert(!disk.writes && !disk.meta && !disk.reads);
    }
    reset(); disk.meta_fail = 2; check(BYTES, false, EIO);
    assert(disk.meta == 2 && !disk.writes);
    reset(); disk.read_fail = 9; check(BYTES, true, EBUSY);
    assert(!disk.meta && disk.reads == 9 && disk.writes == 8);
    assert(!memcmp(src, dst, WCL_CHUNK) && dst[WCL_CHUNK] == 0xa5);
    reset(); disk.residual = 2; check(BYTES, true, EIO);
    assert(!disk.meta && !disk.writes);
    reset(); disk.short_count = 1; check(BYTES, true, EIO);
    assert(!disk.meta && !disk.writes);
    reset(); disk.write_fail = 3; check(BYTES, true, ENOSPC);
    assert(!disk.meta && disk.reads == 8 && disk.writes == 3);
    reset(); map_error = ENOSPC; check(BYTES, true, ENOSPC);
    assert(!disk.meta && !disk.reads && !disk.writes);
    reset(); max_run = 0; check(BYTES, true, EIO);
    assert(!disk.meta && !disk.reads && !disk.writes);
    puts("PASS: clone callback choice, short runs, holes, empty files, I/O errors and cleanup");
    return 0;
}
"""


def main():
    source = "\n".join([
        DISK,
        between("apfs_vfsops.c", "#define APFS_META_CHUNK", "/* ---"),
        between("apfs_vfsops_write.inc", "static int\napfs_dev_write(", "/* What the device"),
        between("apfs_lib.h", "struct apfs_dev {", "/* A cached block"),
        MODEL,
        between("apfs_wclone.inc", "#define WCL_CHUNK", "struct wcl_item {"),
        between("apfs_wclone.inc", "static int\nwcl_data(", "struct wcl_xattrs {"),
        CHECKS,
    ])
    with tempfile.TemporaryDirectory() as tmp:
        exe = Path(tmp) / "clone"
        cc = shlex.split(os.environ.get("CC", "cc"))
        subprocess.run([*cc, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                        "-x", "c", "-", "-o", str(exe)], input=source, text=True, check=True)
        subprocess.run([str(exe)], check=True, timeout=30)


if __name__ == "__main__":
    main()
