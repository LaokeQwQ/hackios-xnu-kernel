#!/usr/bin/env python3
"""Exercise the APFS size checks, allocator, checkpoint and rollback in RAM.

No block device, filesystem image, formatter, mount or kernel required. This is
not a filesystem integration test: the volume-tree rewrite is represented by
one COW allocation. All checkpoint writes land in the fixture's callbacks.
"""
import os
import sys
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
APFS = ROOT / "xnu/files/bsd/miscfs/apfs"
SHIM = ROOT / "tools/apfs/host-shim"


def source(name):
    path = APFS / name
    assert path.stat().st_size < 500_000
    return path.read_text()


def routine(text, signature):
    start = text.index(signature)
    return text[start:text.index("\n}", start) + 2] + "\n"


def production():
    tx = source("apfs_wtx.inc").replace("#pragma once", "")
    tree = routine(tx, "static int\nwtx_finish_volume(")
    tx = tx.replace(tree, """
static int wtx_finish_volume(struct apfs_wtx *w) {
    uint64_t addr;
    uint8_t *data;
    assert(w->open && w->xid == w->nx->xid + 1 && w->nx->view_xid == w->xid);
    return wtx_new_block(w, true, &addr, &data);
}
""")
    write = source("apfs_write.c").replace('#include "apfs_wtx.inc"', tx)
    mount = source("apfs_vfsops_mount.inc")
    assert "apfs_w_expand" not in mount and "dev.size = nx_size;" in mount
    check = routine(source("apfs_lib.c"), "uint64_t\napfs_fletcher64(")
    return (write + "\n" + check.replace("le32(data + i)", "w_le32(data + i)")
            + routine(mount, "static bool\napfs_mount_extent("))


TEST = r"""
/* No real device. Capture only the published geometry and the callback order. */
struct sink {
    unsigned writes, flushes, fail_flush;
    bool fail_header;
    uint64_t blocks, xid;
};
static int memread(void *ctx, uint64_t off, void *buf, size_t len) {
    (void)ctx;
    memset(buf, 0, len);
    /* The previous tail had all out-of-range bitmap bits set. */
    if (off == 66 * 4096) memset(buf, 0xff, 32);
    if (off == 64 * 4096) {
        assert(len == 4096);
        memset((uint8_t *)buf + 1024, 0xff, len - 1024);
    }
    return 0;
}
static int memwrite(void *ctx, uint64_t off, const void *buf, size_t len) {
    struct sink *s = ctx;
    s->writes++;
    assert(len != 0 && len % 4096 == 0);
    if (!off) {
        if (s->fail_header) return EIO;
        s->blocks = w_le64((const uint8_t *)buf + 40);
        s->xid = w_le64((const uint8_t *)buf + 16);
    }
    return 0;
}
static int memflush(void *ctx) {
    struct sink *s = ctx;
    return ++s->flushes == s->fail_flush ? EIO : 0;
}
void apfs_nx_cache_flush(struct apfs_nx *nx) { (void)nx; }
void apfs_omap_cache_clear(struct apfs_nx *nx) { (void)nx; }
void apfs_nx_cache_forget(struct apfs_nx *nx, uint64_t a) { (void)nx; (void)a; }
int apfs_meta_block(struct apfs_nx *nx, uint64_t a, const uint8_t **buf) {
    (void)nx; (void)a; (void)buf;
    abort();
}

enum { BS = 4096, CHUNK = BS * 8 };
static void exercise(bool tight, unsigned fail_flush, bool fail_header, bool small_ring) {
    struct sink io = { .fail_flush = fail_flush, .fail_header = fail_header };
    uint64_t old = tight ? 32ULL * CHUNK : 40960;
    uint64_t target = tight ? 128ULL * CHUNK : old * 2;
    struct apfs_nx nx = {
        .block_count = old, .block_size = BS, .xid = 41, .writable = true,
        .dev = { .ctx = &io, .size = target * BS, .read = memread,
                 .write = memwrite, .flush = memflush },
        .xp_desc_base = 1, .xp_desc_blocks = 8, .xp_desc_len = 2, .xp_desc_next = 2,
        .xp_data_base = 10, .xp_data_blocks = small_ring ? 1 : 8,
        .xp_data_len = 1, .xp_data_next = 1,
    };
    struct apfs_vol vol = { .nx = &nx };
    struct apfs_wtx w = {
        .nx = &nx, .vol = &vol, .bs = BS, .hash = calloc(WTX_HASH, sizeof(*w.hash)),
        .nxsb = calloc(1, BS), .saved_vsb = calloc(1, BS), .vsb = calloc(1, BS),
    };
    struct wspace *p = &w.sp;
    p->sm = calloc(1, BS);
    p->sm_size = BS;
    p->per_chunk = CHUNK;
    p->per_cib = (BS - 40) / 32;
    p->chunk_count = (old + CHUNK - 1) / CHUNK;
    p->block_count = old;
    p->free_count = old - 256;
    p->chunks = calloc(p->chunk_count, sizeof(*p->chunks));
    p->cib_count = 1;
    p->cib_addr = calloc(1, sizeof(*p->cib_addr));
    p->cib_addr[0] = 65;
    p->cib_dirty = calloc(1, sizeof(*p->cib_dirty));
    p->ip_base = 64;
    p->ip_blocks = 3 * (1 + p->chunk_count);
    p->ip_bm = calloc(1, BS);
    p->ip_bm[0] = 3;
    p->ip_bm_blocks = 2;
    p->ip_bm_size = 1;
    p->ip_bm_base = 61;
    for (uint64_t i = 0; i < p->chunk_count; i++) {
        struct wchunk *c = &p->chunks[i];
        c->addr = i * CHUNK;
        c->blocks = i + 1 == p->chunk_count ? (uint32_t)(old - c->addr) : CHUNK;
        c->free = c->blocks;
    }
    p->chunks[0].free -= 256;
    p->chunks[0].bitmap_addr = tight ? 64 : 66;
    if (!tight) {
        p->ip_bm[0] |= 4;
        p->chunks[1].bitmap_addr = 64;
    }
    w_put_le16(p->sm + SM_IP_FREE_HEAD, 1);
    w_put_le16(p->sm + SM_IP_FREE_TAIL, 1);
    w_put_le32(p->sm + SM_IP_NEXT_OFF, 360);
    w_put_le32(p->sm + SM_IP_BITMAP_OFF, 352);
    w_put_le32(p->sm + SM_IP_XID_OFF, 344);
    w_put_le32(p->sm + SM_ADDR_OFFSET, 384);
    w_put_le64(p->sm + 48, old);
    w_put_le64(w.nxsb + 40, old);
    w_put_le64(w.nxsb + 16, nx.xid);

    struct wspace before = *p;
    uint8_t *header = w.nxsb;
    assert(apfs_w_expand_disposable(&w, target + 1) == EINVAL);
    assert(apfs_w_expand_disposable(&w, old - 1) == EINVAL);
    nx.dev.size = 0;
    assert(apfs_w_expand_disposable(&w, target) == EINVAL);
    nx.dev.size = target * BS;
    w.open = true;
    assert(apfs_w_expand_disposable(&w, target) == EBUSY);
    w.open = false;
    assert(!io.writes && !io.flushes && w.nxsb == header && p->chunks == before.chunks);
    int err = apfs_w_expand_disposable(&w, target);
    if (tight || fail_flush || fail_header || small_ring) {
        assert(err == ((tight || small_ring) ? ENOSPC : EIO));
        assert(nx.block_count == old && nx.xid == 41 && !nx.view_xid);
        assert(w.nxsb == header && w_le64(w.nxsb + 40) == old);
        assert(p->chunk_count == before.chunk_count && p->block_count == old);
        assert(p->sm == before.sm && p->chunks == before.chunks && p->ip_bm == before.ip_bm);
        assert(p->free_count == before.free_count && w_le64(p->sm + 48) == old);
        assert(!w.open && w.broken == !tight && nx.writable == tight);
        if (tight || small_ring) assert(!io.writes && !io.flushes);
        if (tight) assert(!w.ops && wsp_ip_free_blocks(&w) == 97);
    } else {
        assert(!err && !w.open && !w.broken && nx.writable);
        assert(nx.xid == 42 && nx.view_xid == 0 && w.commits == 1);
        assert(nx.block_count == target && p->block_count == target && p->chunk_count == 3);
        assert(io.xid == 42 && io.blocks == target && io.flushes == 3);
        assert(p->free_count == before.free_count + (target - old) - 1);
        assert(!bit_get(p->chunks[1].bitmap, 8192));
        assert(p->chunks[2].xid == nx.xid);
    }
    wsp_unload(&w);
    free(w.nxsb);
    free(w.vsb);
    free(w.saved_vsb);
    free(w.hash);
}
int main(void) {
    uint64_t extent = 77;
    assert(!apfs_mount_extent(0, 4096, 4096, 16, BS, &extent));
    assert(!apfs_mount_extent(0, 0, 4096, UINT64_MAX, BS, &extent));
    assert(!apfs_mount_extent(UINT64_MAX - 512, 0, 512, 16, BS, &extent));
    assert(!apfs_mount_extent(0, 0, 512, 16, 5000, &extent));
    assert(extent == 77);
    assert(apfs_mount_extent(65536, 1048576, 512, 16, BS, &extent));
    assert(extent == 65536); /* do not absorb a second container */
    exercise(true, 0, false, false);
    exercise(false, 0, false, false);
    exercise(false, 0, true, false);
    exercise(false, 0, false, true);
    for (unsigned n = 1; n <= 3; n++) exercise(false, n, false, false);
    puts("PASS: APFS mount extent, growth budget, checkpoint xid and fault rollback (RAM callbacks)");
    return 0;
}
"""


def main():
    common = [os.environ.get("CC", "cc"), "-std=c11", "-Wall", "-Wextra", "-Werror",
              "-Wno-unused-function", "-Wno-sign-compare", "-Wno-unused-parameter",
              "-D_POSIX_C_SOURCE=200809L", "-DENOATTR=ENODATA", "-I", str(APFS)]
    if sys.platform.startswith("linux"):
        common += ["-include", str(SHIM / "linux/compat.h"), "-I", str(SHIM)]
    subprocess.run(common + ["-fsyntax-only", str(APFS / "apfs_write.c")], check=True)
    with tempfile.TemporaryDirectory(prefix="apfs-growth-ram-") as directory:
        binary = Path(directory) / "probe"
        dead = ["-Wl,-dead_strip"] if sys.platform == "darwin" else ["-Wl,--gc-sections"]
        args = common + ["-DAPFS_DISPOSABLE_GROWTH=1", "-fsanitize=address,undefined",
                         "-ffunction-sections", "-fdata-sections", *dead, "-x", "c", "-",
                         "-o", str(binary)]
        code = "#include <assert.h>\n" + production() + TEST
        subprocess.run(args, input=code.encode(), check=True)
        subprocess.run([str(binary)], check=True)


if __name__ == "__main__":
    main()
