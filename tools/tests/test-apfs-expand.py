#!/usr/bin/env python3
"""Host-only ASan+UBSan test of apfs_w_expand_disposable on a temporary, unmounted file."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
APFS_DIR = ROOT / "xnu/files/bsd/miscfs/apfs"
SHIM_DIR = ROOT / "tools/apfs/host-shim"
MKAPFS = ROOT / "tools/apfs/mkapfs.py"

TEST_C = r"""
#define _POSIX_C_SOURCE 200809L
#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include "apfs_write.h"

struct host_dev {
    int fd;
    uint64_t bytes;
};

static int host_read(void *ctx, uint64_t off, void *buf, size_t len) {
    struct host_dev *d = (struct host_dev *)ctx;
    if (off + len > d->bytes) return EIO;
    ssize_t r = pread(d->fd, buf, len, (off_t)off);
    return (r == (ssize_t)len) ? 0 : EIO;
}

static int host_write(void *ctx, uint64_t off, const void *buf, size_t len) {
    struct host_dev *d = (struct host_dev *)ctx;
    if (off + len > d->bytes) return EIO;
    ssize_t w = pwrite(d->fd, buf, len, (off_t)off);
    return (w == (ssize_t)len) ? 0 : EIO;
}

static int host_flush(void *ctx) {
    struct host_dev *d = (struct host_dev *)ctx;
    return fsync(d->fd) == 0 ? 0 : errno;
}

int main(int argc, char **argv) {
    assert(argc == 2);
    const char *img_path = argv[1];
    struct host_dev dev = {0};
    dev.fd = open(img_path, O_RDWR);
    assert(dev.fd >= 0);

    struct stat st;
    assert(fstat(dev.fd, &st) == 0);
    dev.bytes = (uint64_t)st.st_size;
    uint64_t old_blocks = dev.bytes / 4096ULL;

    struct apfs_dev adev = {
        .ctx = &dev, .size = dev.bytes,
        .read = host_read, .read_data = host_read,
        .write = host_write, .flush = host_flush,
    };
    struct apfs_nx nx = {0};
    assert(apfs_nx_open(&nx, &adev) == 0);
    assert(nx.block_count == old_blocks);

    struct apfs_vol vol = {0};
    assert(apfs_vol_open(&nx, 0, &vol) == 0);

    struct apfs_wtx *w = NULL;
    assert(apfs_wtx_attach(&vol, &w) == 0);

    /* Create a file before expansion and commit. */
    struct apfs_wnew wn = { .mode = APFS_S_IFREG | 0644 };
    uint64_t fid = 0;
    const char payload[] = "K90 disposable APFS growth integrity marker!";
    assert(apfs_w_create(w, APFS_ROOT_DIR_INO_NUM, "marker.txt", 10, &wn, &fid) == 0);
    assert(apfs_w_write(w, fid, 0, payload, sizeof(payload)) == 0);
    assert(apfs_wtx_commit(w) == 0);

    uint64_t free_before = apfs_wtx_free_blocks(w);

    /* Extend backing image from 160 MiB (40960 blocks, 2 chunks) to 320 MiB (81920 blocks, 3 chunks). */
    uint64_t new_blocks = old_blocks * 2ULL;
    dev.bytes = new_blocks * 4096ULL;
    assert(ftruncate(dev.fd, (off_t)dev.bytes) == 0);
    nx.dev.size = dev.bytes;

    /* Reject expansion past device end. */
    assert(apfs_w_expand_disposable(w, new_blocks + 100ULL) == EINVAL);

    /* Expand to full new_blocks and commit. */
    uint64_t old_xid = nx.xid;
    assert(apfs_w_expand_disposable(w, new_blocks) == 0);
    assert(nx.xid == old_xid + 1 && !apfs_wtx_dirty(w));
    /* Reopen the expansion checkpoint itself before any other write can hide it. */
    struct apfs_dev check_dev = adev;
    check_dev.size = dev.bytes;
    struct apfs_nx check = {0};
    assert(apfs_nx_open(&check, &check_dev) == 0);
    assert(check.block_count == new_blocks && check.xid == nx.xid);
    apfs_nx_close(&check);

    uint64_t free_after = apfs_wtx_free_blocks(w);
    assert(nx.block_count == new_blocks);
    assert(free_after > free_before);

    /* Write a second file after expansion. */
    uint64_t fid2 = 0;
    const char payload2[] = "post-expand write works!";
    assert(apfs_w_create(w, APFS_ROOT_DIR_INO_NUM, "after.txt", 9, &wn, &fid2) == 0);
    assert(apfs_w_write(w, fid2, 0, payload2, sizeof(payload2)) == 0);
    assert(apfs_wtx_commit(w) == 0);

    apfs_wtx_detach(w);
    apfs_nx_close(&nx);

    /* Re-open fresh from disk and verify everything! */
    struct apfs_dev adev2 = {
        .ctx = &dev, .size = dev.bytes,
        .read = host_read, .read_data = host_read,
    };
    struct apfs_nx nx2 = {0};
    assert(apfs_nx_open(&nx2, &adev2) == 0);
    assert(nx2.block_count == new_blocks);

    struct apfs_vol vol2 = {0};
    assert(apfs_vol_open(&nx2, 0, &vol2) == 0);

    uint64_t f1 = 0, f2 = 0;
    struct apfs_inode ino1 = {0}, ino2 = {0};
    assert(apfs_lookup(&vol2, APFS_ROOT_DIR_INO_NUM, "marker.txt", 10, &f1, NULL) == 0);
    assert(apfs_inode_get(&vol2, f1, &ino1) == 0);
    assert(ino1.size == sizeof(payload));
    char rbuf[128] = {0};
    size_t got = 0;
    assert(apfs_read_file(&vol2, &ino1, NULL, 0, rbuf, sizeof(payload), &got) == 0);
    assert(got == sizeof(payload) && memcmp(rbuf, payload, sizeof(payload)) == 0);

    assert(apfs_lookup(&vol2, APFS_ROOT_DIR_INO_NUM, "after.txt", 9, &f2, NULL) == 0);
    assert(apfs_inode_get(&vol2, f2, &ino2) == 0);
    assert(ino2.size == sizeof(payload2));
    memset(rbuf, 0, sizeof(rbuf));
    assert(apfs_read_file(&vol2, &ino2, NULL, 0, rbuf, sizeof(payload2), &got) == 0);
    assert(got == sizeof(payload2) && memcmp(rbuf, payload2, sizeof(payload2)) == 0);

    apfs_nx_close(&nx2);
    close(dev.fd);
    puts("PASS: disposable APFS image grew and reopened with file contents intact (ASan+UBSan)");
    return 0;
}
"""


def main():
    with tempfile.TemporaryDirectory(prefix="apfs-expand-") as directory:
        d = Path(directory)
        img = d / "test.apfs"
        vol_dir = d / "Data"
        vol_dir.mkdir()
        # Format 160 MiB synthetic APFS image (40960 blocks -> crosses 128 MiB chunk boundary -> 2 chunks).
        subprocess.run(
            [sys.executable, str(MKAPFS), "-o", str(img), "--blocks", str(40960), f"Data={vol_dir}"],
            check=True,
        )
        stubs = d / "stubs"
        (stubs / "openssl").mkdir(parents=True)
        (stubs / "zlib.h").write_text(
            "#pragma once\n"
            "typedef void *voidpf;\n"
            "typedef unsigned char Bytef;\n"
            "typedef unsigned int uInt;\n"
            "typedef voidpf (*alloc_func)(voidpf opaque, uInt items, uInt size);\n"
            "typedef void (*free_func)(voidpf opaque, voidpf address);\n"
            "typedef struct z_stream_s { const Bytef *next_in; uInt avail_in; Bytef *next_out; uInt avail_out; unsigned long total_out; alloc_func zalloc; free_func zfree; voidpf opaque; } z_stream;\n"
            "#define Z_NULL 0\n#define Z_OK 0\n#define Z_STREAM_END 1\n#define Z_BUF_ERROR (-5)\n#define Z_NO_FLUSH 0\n#define Z_FINISH 4\n"
            "static inline int inflateInit_(z_stream *s, const char *v, int sz) { (void)s;(void)v;(void)sz; return -1; }\n"
            "#define inflateInit(s) inflateInit_((s), \"\", (int)sizeof(*(s)))\n"
            "static inline int inflateInit2_(z_stream *s, int w, const char *v, int sz) { (void)s;(void)w;(void)v;(void)sz; return -1; }\n"
            "#define inflateInit2(s, w) inflateInit2_((s), (w), \"\", (int)sizeof(*(s)))\n"
            "static inline int inflate(z_stream *s, int f) { (void)s;(void)f; return -1; }\n"
            "static inline int inflateEnd(z_stream *s) { (void)s; return 0; }\n"
            "static inline int uncompress(Bytef *dst, unsigned long *dlen, const Bytef *src, unsigned long slen) { (void)dst;(void)dlen;(void)src;(void)slen; return -1; }\n"
        )
        (stubs / "openssl" / "sha.h").write_text(
            "#pragma once\n#include <stddef.h>\n"
            "static inline unsigned char *SHA256(const unsigned char *d, size_t n, unsigned char *md) { (void)d;(void)n; return md; }\n"
        )
        cfile = d / "test_expand.c"
        binary = d / "test_expand"
        cfile.write_text(TEST_C)
        subprocess.run(
            [
                os.environ.get("CC", "cc"),
                "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
                "-Wno-sign-compare", "-Wno-unused-parameter",
                "-D_POSIX_C_SOURCE=200809L", "-DENOATTR=ENODATA", "-DAPFS_DISPOSABLE_GROWTH=1",
                "-fsanitize=address,undefined",
                "-include", str(SHIM_DIR / "linux/compat.h"),
                f"-I{SHIM_DIR}", f"-I{APFS_DIR}", f"-I{stubs}",
                str(cfile),
                str(APFS_DIR / "apfs_lib.c"),
                str(APFS_DIR / "apfs_write.c"),
                str(APFS_DIR / "apfs_deflate.c"),
                str(APFS_DIR / "apfs_zbitmap.c"),
                "-o", str(binary),
            ],
            check=True,
        )
        subprocess.run([str(binary), str(img)], check=True)


if __name__ == "__main__":
    main()
