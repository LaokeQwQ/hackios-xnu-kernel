#!/usr/bin/env python3
"""Test the production F2FS parser and shrink decisions using only memory-backed fake syscalls."""
import os
from pathlib import Path
import shlex
import subprocess
import tempfile

ANDROID = Path(__file__).resolve().parents[1] / "android"
HARNESS = r"""
#include <assert.h>
#include <stdio.h>
#include <string.h>

#define F2FS_RESIZE_HOST_TEST 1
#include "f2fs-resize.c"

enum fault {
    OK, OPEN_DEVICE, WRONG_TYPE, NO_RDEV, OPEN_MOUNT, WRONG_MOUNT, BAD_STAT,
    SHORT_EOF, READ_ERROR, DIFFERENT_COUNTS, BAD_SECOND_MAGIC, WRONG_LOG,
    IO_ERROR, UNCHANGED, POST_MISMATCH, POST_EOF, POST_UNDERRUN, ROUNDED,
    PROBE_UNEXPECTED
};

static enum fault fail;
static unsigned live, opens, reads, requests, cases;
static uint64_t request;
static char log_text[256];
static size_t log_size;

static void put_le(uint8_t *p, uint64_t value, unsigned n)
{
    for (unsigned i = 0; i < n; ++i) p[i] = (uint8_t)(value >> (8 * i));
}

static long sys4(long n, long a, long b, long c, long d)
{
    switch (n) {
    case 64: /* capture the tool's report */
        assert(a == 1 && c >= 0 && log_size + (size_t)c < sizeof log_text);
        memcpy(log_text + log_size, (const void *)b, c);
        log_size += (size_t)c;
        log_text[log_size] = 0;
        return c;
    case 56: /* openat */
        assert(a == -100);
        ++opens;
        if (opens == 1) {
            assert(!strcmp((const char *)b, "/dev/memory-only") && !c && !live);
            if (fail == OPEN_DEVICE) return -1;
            live = 1;
            return 7;
        }
        assert(opens == 2 && live == 1 && !strcmp((const char *)b, "/data") && c == 040000);
        if (fail == OPEN_MOUNT) return -1;
        live = 3;
        return 8;
    case 80: { /* fstat */
        struct arm64_stat *st = (void *)b;
        *st = (struct arm64_stat){0};
        if (a == 7) {
            assert(live == 1);
            st->mode = fail == WRONG_TYPE ? 0100000 : 0060000;
            st->rdev = fail == NO_RDEV ? 0 : 43;
        } else {
            assert(a == 8 && live == 3);
            if (fail == BAD_STAT) return -1;
            st->mode = 0040000;
            st->dev = fail == WRONG_MOUNT ? 42 : 43;
        }
        return 0;
    }
    case 67: { /* pread64: deliberately fragmented across both superblocks */
        assert(a == 7 && (live & 1) && d >= 0 && c > 0 && c + d == 8192);
        if (!d) ++reads;
        if (d && (fail == SHORT_EOF || (fail == POST_EOF && requests))) return 0;
        if (fail == READ_ERROR) return -5;
        uint8_t image[8192] = {0};
        uint64_t blocks = !requests || fail == UNCHANGED ? 8192 :
            fail == ROUNDED ? 4608 : fail == POST_UNDERRUN ? 4095 : 4096;
        for (unsigned i = 0; i < 2; ++i) {
            uint8_t *sb = image + 1024 + i * 4096;
            put_le(sb, i && fail == BAD_SECOND_MAGIC ? 0 : 0xf2f52010u, 4);
            put_le(sb + 12, fail == WRONG_LOG ? 12 : 3, 4); /* sectors per block, not block size */
            put_le(sb + 16, fail == WRONG_LOG ? 3 : 12, 4);
            bool mismatch = fail == DIFFERENT_COUNTS || (requests && fail == POST_MISMATCH);
            put_le(sb + 36, blocks + (i && mismatch), 8);
        }
        long amount = c < 701 ? c : 701;
        memcpy((void *)b, image + d, amount);
        return amount;
    }
    case 29: /* ioctl */
        assert(a == 8 && live == 3 && b == 0x4008f510L && !requests && reads == 1);
        ++requests;
        request = *(uint64_t *)c;
        if (request == (1ULL << 40)) return fail == PROBE_UNEXPECTED ? 0 : -22;
        assert(request == 4096);
        return fail == IO_ERROR ? -5 : 0;
    case 57: /* close: both descriptors must survive verification */
        assert((a == 8 && live == 3) || (a == 7 && live == 1));
        live = a == 8 ? 1 : 0;
        return 0;
    default:
        assert(0 && "unexpected syscall");
        return -1;
    }
}

static void run(enum fault problem, const char *mode, char *arg, char *limit,
                unsigned calls, int result)
{
    fail = problem;
    live = opens = reads = requests = 0;
    request = log_size = 0;
    log_text[0] = 0;
    char *args[] = {"test", "/dev/memory-only", (char *)mode, arg, limit, NULL};
    assert(f2fs_resize_main(limit ? 5 : arg ? 4 : 3, args) == result);
    assert(!live && requests == calls);
    assert((strstr(log_text, "SHRINK_VERIFIED_OK") != NULL) == (!result && !strcmp(mode, "shrink")));
    if (!result && !strcmp(mode, "shrink")) assert(reads == 2 && request == 4096);
    if (!result && !strcmp(mode, "status")) assert(opens == 1 && reads == 1 && strstr(log_text, "blocks=8192 "));
    if (!strcmp(mode, "probe")) assert(request == (1ULL << 40) && reads == 1);
    ++cases;
}

int main(void)
{
    run(OK, "status", NULL, NULL, 0, 0);
    run(OK, "probe", NULL, NULL, 1, 0);
    run(PROBE_UNEXPECTED, "probe", NULL, NULL, 1, 1);
    run(OK, "shrink", "4096", NULL, 1, 0);
    run(ROUNDED, "shrink", "4096", "4608", 1, 0);
    run(ROUNDED, "shrink", "4096", "4607", 1, 1);
    run(ROUNDED, "shrink", "4096", NULL, 1, 1);
    run(OK, "shrink", "8192", NULL, 0, 1);
    run(OK, "shrink", "4096", "4095", 0, 1);
    run(OK, "shrink", "0", NULL, 0, 2);
    run(OK, "shrink", "18446744073709551616", NULL, 0, 2);
    for (int i = OPEN_DEVICE; i <= WRONG_LOG; ++i) run((enum fault)i, "shrink", "4096", NULL, 0, 1);
    for (int i = IO_ERROR; i <= POST_UNDERRUN; ++i) run((enum fault)i, "shrink", "4096", NULL, 1, 1);
    char *legacy[] = {"test", "/data", "4096", NULL};
    assert(f2fs_resize_main(3, legacy) == 2 && !live);
    printf("PASS: F2FS %u host scenarios, synthetic dual superblocks and fake I/O only\n", cases + 1);
    return 0;
}
"""


def main():
    with tempfile.TemporaryDirectory(prefix="f2fs-host-") as tmp:
        source = Path(tmp) / "test.c"
        binary = Path(tmp) / "test"
        source.write_text(HARNESS, encoding="utf-8")
        cc = shlex.split(os.environ.get("CC", "clang"))
        subprocess.run([*cc, "-std=c11", "-O1", "-Wall", "-Wextra", "-Werror",
                        "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                        "-I", str(ANDROID), str(source), "-o", str(binary)], check=True)
        subprocess.run([str(binary)], check=True, timeout=10)


if __name__ == "__main__":
    main()
