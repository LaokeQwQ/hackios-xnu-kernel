#!/usr/bin/env python3
"""Check APFS metadata-only extent clones and the data callbacks used for ordinary I/O."""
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
struct wext { uint64_t logical, len, phys; };
struct wpe { uint64_t end; uint32_t refs; };
struct apfs_wtx { uint32_t bs; int eref; };
struct wcl { struct apfs_wtx *w; uint64_t blocks; };
static struct wext extents[4], copied[4];
static uint32_t refs;
static unsigned retained, inserted, records;
static int retain_error, insert_error;

static int we_find(struct apfs_wtx *w, uint64_t stream, uint64_t off, struct wext *e) {
    assert(w->bs == BS && stream == 1);
    for (unsigned j = 0; j < 4; ++j) {
        if (extents[j].len && extents[j].logical == off) {
            *e = extents[j];
            return 0;
        }
    }
    return ENOENT;
}
static int wpe_find(struct apfs_wtx *w, int *tree, uint64_t p, struct wpe *r) {
    assert(tree == &w->eref && p >= SRC && p < DST);
    /* A logical extent can cross more than one physical reference record. */
    uint64_t split = SRC + 4;
    *r = (struct wpe){p < split ? split : DST, refs};
    records++;
    return 0;
}
static int wpe_change(struct apfs_wtx *w, uint64_t p, uint64_t blocks, bool retain) {
    assert(retain && inserted < 4 && p != 0);
    assert(p == extents[inserted].phys && blocks * w->bs == extents[inserted].len);
    retained++;
    return retain_error;
}
static int we_put(struct apfs_wtx *w, uint64_t dst, const struct wext *e) {
    assert(w->bs == BS && dst == 2 && inserted < 4);
    if (insert_error) return insert_error;
    copied[inserted++] = *e;
    return 0;
}
"""
CHECKS = r"""
static void reset(void) {
    memset(extents, 0, sizeof(extents));
    memset(copied, 0, sizeof(copied));
    extents[0] = (struct wext){0, BYTES, SRC};
    retained = inserted = records = 0;
    refs = 1;
    retain_error = insert_error = 0;
}
static void check(uint64_t allocated, int expected) {
    struct apfs_wtx tx = {.bs = BS};
    struct wcl c = {.w = &tx};
    int error = wcl_count_stream(&c, 1, allocated);
    if (!error) {
        unsigned holes = 0;
        for (unsigned j = 0; j < 4; ++j) {
            if (extents[j].logical < allocated && extents[j].len && !extents[j].phys) ++holes;
        }
        assert(c.blocks == records + holes);
        error = wcl_stream(&tx, 1, 2, allocated);
    }
    assert(error == expected);
    for (unsigned j = 0; j < inserted; ++j) {
        assert(copied[j].logical == extents[j].logical && copied[j].len == extents[j].len);
        assert(copied[j].phys == extents[j].phys);
    }
}
static void test_clone(void) {
    reset();
    check(BYTES, 0);
    assert(records == 2 && retained == 1 && inserted == 1);
    reset();
    extents[0] = (struct wext){0, 3 * BS, SRC + 16};
    extents[1] = (struct wext){3 * BS, 2 * BS, 0};
    extents[2] = (struct wext){5 * BS, 5 * BS, SRC + 1};
    check(10 * BS, 0);
    assert(records == 3 && retained == 2 && inserted == 3 && copied[1].phys == 0);
    reset();
    check(0, 0);
    assert(!records && !retained && !inserted);
    reset(); refs = INT32_MAX;
    check(BYTES, EOVERFLOW);
    assert(!retained && !inserted);
    reset();
    check(BYTES - BS, EIO);
    assert(!retained && !inserted);
    reset(); retain_error = EIO;
    check(BYTES, EIO);
    assert(retained == 1 && !inserted);
    reset(); insert_error = ENOSPC;
    check(BYTES, ENOSPC);
    assert(retained == 1 && !inserted);
}

static uint8_t scratch[BYTES];
static void check_io(int direct, int expected) {
    struct apfs_devctx dev = {&disk, BS, BASE};
    int error = direct ? apfs_dev_read_data(&dev, SRC * BS, scratch, BYTES)
                       : apfs_dev_read(&dev, SRC * BS, scratch, BYTES);
    if (!error) error = apfs_dev_write(&dev, DST * BS, scratch, BYTES);
    assert(error == expected && !disk.refs && !disk.headers && disk.started == disk.writes);
}

int main(void) {
    test_clone();
    /* Test I/O batching independently. Clones no longer issue full-file reads and writes. */
    uint8_t *src = disk.bytes + BASE + SRC * BS;
    uint8_t *dst = disk.bytes + BASE + DST * BS;
    for (int direct = 0; direct < 2; direct++) {
        memset(&disk, 0, sizeof(disk));
        for (unsigned j = 0; j < BYTES; j++) src[j] = (j * 17 + j / BS * 31 + j / 65536) % 251;
        check_io(direct, 0);
        assert(!memcmp(src, dst, BYTES) && disk.writes == 64);
        assert(disk.meta == (direct ? 0u : 2048u) && disk.reads == (direct ? 64u : 0u));
    }
    memset(&disk, 0, sizeof(disk)); disk.meta_fail = 2; check_io(0, EIO);
    assert(disk.meta == 2 && !disk.writes);
    memset(&disk, 0, sizeof(disk)); disk.read_fail = 9; check_io(1, EBUSY);
    assert(!disk.meta && disk.reads == 9 && !disk.writes);
    memset(&disk, 0, sizeof(disk)); disk.residual = 2; check_io(1, EIO);
    assert(!disk.meta && !disk.writes);
    memset(&disk, 0, sizeof(disk)); disk.short_count = 1; check_io(1, EIO);
    assert(!disk.meta && !disk.writes);
    memset(&disk, 0, sizeof(disk)); disk.write_fail = 3; check_io(1, ENOSPC);
    assert(!disk.meta && disk.reads == 64 && disk.writes == 3);
    puts("PASS: metadata-only APFS clone, split references, holes, preflight errors and device I/O");
    return 0;
}
"""


def main():
    source = "\n".join([
        DISK,
        between("apfs_vfsops.c", "#define APFS_META_CHUNK", "/* ---"),
        between("apfs_vfsops_write.inc", "static int\napfs_dev_write(", "/* What the device"),
        MODEL,
        between("apfs_wclone.inc", "static int\nwcl_count_stream(", "static int\nwcl_xattr_count("),
        between("apfs_wclone.inc", "static int\nwcl_stream(", "static int\nwcl_data("),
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
