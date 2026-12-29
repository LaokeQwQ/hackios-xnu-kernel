#!/usr/bin/env python3
"""Host ASan+UBSan tests for UFS 16-slot write fairness, Wave-71 guard, dynamic geometry, and f2fs-resize."""
import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
KERNEL_ANN = ROOT / "xnu/files/bsd/dev/annibale"
F2FS_C = ROOT / "tools/android/f2fs-resize.c"
SLOTS_INC = KERNEL_ANN / "annibale_ufshc_slots.inc"
POWER_INC = KERNEL_ANN / "annibale_ufshc_power.inc"

TEST_C = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "annibale_ufs_geom.h"

#define F2FS_RESIZE_HOST_TEST 1
#include "f2fs-resize.c"

static bool ufs_gate_never, ufs_gated, ufs_bw_on, hc_auto_h8_active, hc_in;
static bool hc_dead, hc_closed, hc_link_held;
static uint32_t hc_in_flight, taking_back;
static struct { uint32_t *take_back; } hc_loader = { &taking_back };
/* REAL_GUARDS */

static void wr_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xffu); p[1] = (uint8_t)((v >> 8) & 0xffu);
    p[2] = (uint8_t)((v >> 16) & 0xffu); p[3] = (uint8_t)((v >> 24) & 0xffu);
}
static void wr_le64(uint8_t *p, uint64_t v) {
    wr_le32(p, (uint32_t)(v & 0xffffffffu));
    wr_le32(p + 4, (uint32_t)(v >> 32));
}

/* Independent Linux f2fs_super_block fixture; do not copy parser offsets. */
static void fill_supers(uint8_t buf[8192], uint64_t count) {
    memset(buf, 0, 8192);
    for (unsigned i = 0; i < 2; ++i) {
        uint8_t *sb = buf + 1024 + i * 4096;
        wr_le32(sb, 0xf2f52010u);
        wr_le32(sb + 8, 9);    /* log_sectorsize */
        wr_le32(sb + 12, 3);   /* log_sectors_per_block */
        wr_le32(sb + 16, 12);  /* log_blocksize */
        wr_le32(sb + 20, 9);   /* log_blocks_per_seg */
        wr_le64(sb + 36, count);
    }
}

/* Replace every syscall, including openat, fstat, pread64, ioctl and output.
 * The production command parser and all pre/post checks still execute. */
static struct {
    uint8_t before[8192], after[8192];
    unsigned dev_open, mount_open, opens, reads, ioctls;
    uint32_t dev_mode, mount_mode;
    uint64_t rdev, mount_dev, requested;
    long stat_fail, ioctl_rc;
    bool truncate_after;
    char message[256];
} fs;

static void reset_fs(void) {
    memset(&fs, 0, sizeof(fs));
    fs.dev_mode = 0060600;
    fs.mount_mode = 0040755;
    fs.rdev = fs.mount_dev = 0x1234;
    fill_supers(fs.before, 4099);
    fill_supers(fs.after, 2051);
}

static long sys4(long n, long a, long b, long c, long d) {
    switch (n) {
    case 56:
        assert(a == -100 && d == 0);
        ++fs.opens;
        if (!strcmp((const char *)b, "/dev/mock")) {
            assert(c == 0 && !fs.dev_open && fs.opens == 1);
            fs.dev_open = 1;
            return 8;
        }
        assert(!strcmp((const char *)b, "/data") && c == 040000);
        assert(fs.dev_open && !fs.mount_open && fs.opens == 2);
        fs.mount_open = 1;
        return 9;
    case 80: {
        uint8_t *st = (uint8_t *)b;
        assert((a == 8 && fs.dev_open) || (a == 9 && fs.mount_open));
        if (a == fs.stat_fail) return -1;
        memset(st, 0, 128);
        wr_le64(st, a == 8 ? 1 : fs.mount_dev);
        wr_le32(st + 16, a == 8 ? fs.dev_mode : fs.mount_mode);
        wr_le64(st + 32, a == 8 ? fs.rdev : 0);
        return 0;
    }
    case 67:
        assert(a == 8 && fs.dev_open && d >= 0 && d < 8192 && c == 8192 - d);
        ++fs.reads;
        if (fs.truncate_after && fs.ioctls && d != 0) return 0;
        if (c > 3072) c = 3072; /* Each full verification needs 3 partial reads. */
        memcpy((void *)b, (fs.ioctls ? fs.after : fs.before) + d, (size_t)c);
        return c;
    case 29:
        assert(a == 9 && fs.dev_open && fs.mount_open && b == 0x4008f510L);
        assert(!fs.ioctls && fs.reads == 3);
        ++fs.ioctls;
        fs.requested = *(const uint64_t *)c;
        return fs.ioctl_rc;
    case 57:
        if (a == 9) {
            assert(fs.mount_open);
            fs.mount_open = 0;
        } else {
            assert(a == 8 && fs.dev_open);
            fs.dev_open = 0;
        }
        return 0;
    case 64:
        assert(a == 1 && c > 0 && strlen(fs.message) + (size_t)c < sizeof(fs.message));
        memcpy(fs.message + strlen(fs.message), (const void *)b, (size_t)c);
        return c;
    default:
        assert(!"unmocked syscall");
        return -1;
    }
}

static int run_fs(char *target, char *mode, char *req, char *limit, unsigned ioctls) {
    char *argv[] = {"f2fs-resize", target, mode, req, limit, NULL};
    memset(fs.message, 0, sizeof(fs.message));
    int rc = f2fs_resize_main(limit ? 5 : req ? 4 : 3, argv);
    assert(fs.ioctls == ioctls && !fs.dev_open && !fs.mount_open);
    assert((strstr(fs.message, "SHRINK_VERIFIED_OK") != NULL) ==
           (rc == 0 && !strcmp(mode, "shrink")));
    return rc;
}

static void test_f2fs_commands(void) {
    reset_fs();
    assert(run_fs("/data", "shrink", "2048", NULL, 0) == 2);
    assert(run_fs("/data", "2048", NULL, NULL, 0) == 2);
    assert(run_fs("/dev/mock", "2048", NULL, NULL, 0) == 2);
    assert(run_fs("/dev/mock", "shrink", "18446744073709553664", NULL, 0) == 2);
    assert(run_fs("/dev/mock", "shrink", "2048", "0", 0) == 2);
    assert(fs.opens == 0);

    reset_fs();
    assert(run_fs("/dev/mock", "status", NULL, NULL, 0) == 0 && fs.opens == 1);
    assert(strstr(fs.message, "F2FS_STATUS_OK blocks=4099"));
    reset_fs();
    fs.ioctl_rc = -22;
    assert(run_fs("/dev/mock", "probe", NULL, NULL, 1) == 0 && fs.requested == (1ULL << 40));

    for (int fault = 0; fault < 6; ++fault) {
        reset_fs();
        if (fault == 0) fs.dev_mode = 0100600;
        if (fault == 1) fs.stat_fail = 8;
        if (fault == 2) fs.stat_fail = 9;
        if (fault == 3) fs.mount_mode = 0100600;
        if (fault == 4) fs.mount_dev++;
        if (fault == 5) fs.mount_dev = fs.rdev = 0;
        assert(run_fs("/dev/mock", "shrink", "2048", "2051", 0) == 1 && fs.reads == 0);
    }
    reset_fs();
    fs.mount_dev++;
    assert(run_fs("/dev/mock", "probe", NULL, NULL, 0) == 1);
    reset_fs();
    wr_le32(fs.before + 5120 + 16, 13);
    assert(run_fs("/dev/mock", "shrink", "2048", NULL, 0) == 1);
    reset_fs();
    assert(run_fs("/dev/mock", "shrink", "2048", "2047", 0) == 1);

    reset_fs();
    assert(run_fs("/dev/mock", "shrink", "2048", "2051", 1) == 0);
    assert(fs.requested == 2048 && fs.reads == 6);
    reset_fs();
    fill_supers(fs.after, 2048);
    assert(run_fs("/dev/mock", "shrink", "2048", NULL, 1) == 0);
    reset_fs();
    assert(run_fs("/dev/mock", "shrink", "2048", NULL, 1) == 1);
    reset_fs();
    fill_supers(fs.after, 4099);
    assert(run_fs("/dev/mock", "shrink", "2048", "4099", 1) == 1);
    reset_fs();
    fill_supers(fs.after, 2047);
    assert(run_fs("/dev/mock", "shrink", "2048", "2051", 1) == 1);
    reset_fs();
    fs.truncate_after = true;
    assert(run_fs("/dev/mock", "shrink", "2048", "2051", 1) == 1);
    reset_fs();
    wr_le64(fs.after + 5120 + 36, 2050);
    assert(run_fs("/dev/mock", "shrink", "2048", "2051", 1) == 1);
    reset_fs();
    fs.ioctl_rc = -5;
    assert(run_fs("/dev/mock", "shrink", "2048", "2051", 1) == 1);
}

int main(void) {
    /* 1. Wave-61 16-slot write fairness cap (reserves >= 15 of 31/32 slots for reads). */
    assert(hc_write_slot_allowed(14u, 30u));
    assert(!hc_write_slot_allowed(15u, 30u));
    assert(hc_write_slot_allowed(0u, 31u));
    assert(hc_write_slot_allowed(15u, 31u));
    assert(!hc_write_slot_allowed(16u, 31u));
    assert(hc_write_slot_allowed(15u, 32u));
    assert(!hc_write_slot_allowed(16u, 32u));

    /* 2. Check the live pre-MMIO guard. The MMIO test separately exercises
       the real callback and the Hibern8/doorbell checks behind the guard. */
    hc_auto_h8_active = hc_in = true;
    assert(ufshc_clock_gate_allowed());
    taking_back = 1;
    assert(!ufshc_clock_gate_allowed());
    taking_back = 0;
    hc_in_flight = 1;
    assert(!ufshc_clock_gate_allowed());
    hc_in_flight = 0;
    hc_link_held = true;
    assert(!ufshc_clock_gate_allowed());
    hc_link_held = false;
    hc_closed = true;
    assert(!ufshc_clock_gate_allowed());
    hc_closed = false;
    ufs_gated = true;
    assert(!ufshc_clock_gate_allowed());

    /* 3. Dynamic UFS 256G / 512G / 1T partition geometry & LUN 5 / userdata guards. */
    struct loader_block_part parts[6] = {
        { .name="userdata", .block_size=4096, .start_lba=1000, .blocks=10000000 },
        { .name="darwin_var", .block_size=4096, .start_lba=10001000, .blocks=128ULL << 18 },
        { .name="darwin", .block_size=4096, .start_lba=50000000, .blocks=16ULL << 18 },
        { .name="darwin_nvram", .block_size=4096, .start_lba=60000000, .blocks=8192 },
        { .name="unit0", .block_size=4096, .flags=BLOCK_PART_UNIT, .blocks=1024ULL << 18 },
    };
#define ALLOW_COUNT(n, i) annibale_ufs_verify_writable_part(parts, (n), (i))
#define ALLOW(i) ALLOW_COUNT(5, (i))
    for (unsigned g = 256; g <= 1024; g *= 2) {
        parts[4].blocks = ((uint64_t)g << 30) / 4096;
        assert(ALLOW(1) && ALLOW(3));
        assert(!ALLOW(0) && !ALLOW(2) && !ALLOW(4) && !ALLOW(5));
    }
    /* No discovery, wrong unit, read-only, inconsistent media, alias and overlap. */
    assert(!ALLOW_COUNT(4, 1) && !ALLOW_COUNT(BLOCK_MAX_PARTS + 1, 1));
    assert(!annibale_ufs_verify_writable_part(NULL, 5, 1));
    parts[1].lun = 5;
    assert(!ALLOW(1));
    parts[1].lun = 0;
    parts[1].unit = 1;
    assert(!ALLOW(1));
    parts[1].unit = 0;
    parts[1].flags = BLOCK_PART_NO_WRITE;
    assert(!ALLOW(1));
    parts[1].flags = 0;
    parts[2].block_size = 512;
    assert(!ALLOW(1));
    parts[2].block_size = 4096;
    parts[5] = parts[0];
    assert(!ALLOW_COUNT(6, 1));
    parts[5] = parts[4];
    assert(!ALLOW_COUNT(6, 1));
    parts[5] = parts[1];
    parts[5].unit = 2;
    parts[5].lun = 2;
    assert(!ALLOW_COUNT(6, 1));
    parts[5] = parts[2];
    parts[5].start_lba = 20000000;
    assert(!ALLOW_COUNT(6, 1));
    parts[5].unit = 2;
    parts[5].lun = 2;
    assert(ALLOW_COUNT(6, 1));
    parts[1].start_lba--;
    assert(!ALLOW(1));
    parts[1].start_lba++;
    parts[3].blocks--;
    assert(!ALLOW(3));
    parts[3].blocks++;
    parts[4].blocks = parts[3].start_lba + parts[3].blocks;
    assert(ALLOW(3));
    parts[4].blocks--;
    assert(!ALLOW(3));
    parts[4].blocks = 1024ULL << 18;
    for (unsigned i=0; i<5; ++i) parts[i].lun = 0xff;
    assert(ALLOW(1) && ALLOW(3));
    parts[0].blocks = 0;
    assert(!ALLOW(1));
    parts[0].blocks = UINT64_MAX;
    assert(!ALLOW(1));
    parts[0].blocks = 10000000;
    parts[1].blocks = 513ULL << 18;
    assert(!ALLOW(1));
    parts[1].blocks = (1ULL << 52) + (4ULL << 18);
    assert(!ALLOW(1));
    parts[1].blocks = 4ULL << 18;
    parts[1].start_lba = UINT64_MAX - 1024;
    assert(!ALLOW(1));
#undef ALLOW
#undef ALLOW_COUNT

    /* 4. f2fs-resize dual superblock & shrink bounds verification. */
    uint8_t sb[8192];
    fill_supers(sb, 100000000ULL);
    struct f2fs_sb_summary sum = {0};
    assert(f2fs_parse_dual_sb(sb, sizeof(sb), &sum) && sum.block_count == 100000000ULL);
    assert(f2fs_shrink_plan_valid(sum.block_count, 80000000ULL, 80000512ULL));
    assert(!f2fs_shrink_plan_valid(sum.block_count, 100000000ULL, 100000000ULL));
    assert(!f2fs_shrink_plan_valid(sum.block_count, 80000600ULL, 80000512ULL));

    /* Mismatched backup SB rejected. */
    wr_le64(sb + 5120 + 36, 99999999ULL);
    assert(!f2fs_parse_dual_sb(sb, sizeof(sb), &sum));
    fill_supers(sb, 100000000ULL);
    assert(!f2fs_parse_dual_sb(sb, sizeof(sb) - 1, &sum));
    for (unsigned i = 0; i < 2; ++i) {
        wr_le32(sb + 1024 + i * 4096 + 12, 12);
        wr_le32(sb + 1024 + i * 4096 + 16, 0);
    }
    assert(!f2fs_parse_dual_sb(sb, sizeof(sb), &sum));
    test_f2fs_commands();

    puts("PASS: UFS fairness, Wave-71 guard, dynamic geometry & f2fs-resize ASan+UBSan tests passed");
    return 0;
}
"""


def main():
    def guard(path, name):
        source = path.read_text()
        start = source.index("static inline bool\n" + name + "(")
        return source[start:source.index("\n}", start) + 2]

    guards = guard(SLOTS_INC, "hc_write_slot_allowed") + "\n" + guard(POWER_INC, "ufshc_clock_gate_allowed")

    with tempfile.TemporaryDirectory(prefix="ufs-fair-") as directory:
        d = Path(directory)
        cfile = d / "test.c"
        binary = d / "test"
        cfile.write_text(TEST_C.replace("/* REAL_GUARDS */", guards))
        subprocess.run(
            [
                os.environ.get("CC", "cc"),
                "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
                "-fsanitize=address,undefined",
                f"-I{KERNEL_ANN}", f"-I{F2FS_C.parent}",
                str(cfile), "-o", str(binary),
            ],
            check=True,
        )
        subprocess.run([str(binary)], check=True)


if __name__ == "__main__":
    main()
