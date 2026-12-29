#!/usr/bin/env python3
"""Host ASan+UBSan tests for bsd/hfs/hfs_fpfs_compat.h primitives."""
import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
HFS_DIR = ROOT / "xnu/files/bsd/hfs"

TEST_C = r"""
#include <assert.h>
#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define HFS_FPFS_HOST_TEST 1
#include "hfs_fpfs_compat.h"

int main(void) {
    uint32_t ids[HFS_SYNCROOT_MAX_ENTRIES] = {0};
    uint32_t count = 0;
    bool changed = false;

    /* 1. Sync-root list add / contains / remove / dedup. */
    assert(hfs_syncroot_list_add(ids, &count, HFS_SYNCROOT_MAX_ENTRIES, 1u, &changed) == EINVAL);
    assert(hfs_syncroot_list_add(ids, &count, HFS_SYNCROOT_MAX_ENTRIES, 42u, &changed) == 0);
    assert(changed && count == 1 && hfs_syncroot_list_contains(ids, count, 42u));
    assert(hfs_syncroot_list_add(ids, &count, HFS_SYNCROOT_MAX_ENTRIES, 42u, &changed) == 0);
    assert(!changed && count == 1);
    assert(hfs_syncroot_list_add(ids, &count, HFS_SYNCROOT_MAX_ENTRIES, 99u, &changed) == 0);
    assert(changed && count == 2);

    /* 2. Encode & decode roundtrip. */
    uint8_t buf[HFS_SYNCROOT_MAX_BYTES];
    size_t out_len = 0;
    assert(hfs_syncroot_encode(ids, count, buf, sizeof(buf), &out_len) == 0);
    assert(out_len == sizeof(struct hfs_syncroot_disk_hdr) + 8u);

    uint32_t decoded[HFS_SYNCROOT_MAX_ENTRIES] = {0};
    uint32_t dcount = 0;
    assert(hfs_syncroot_decode(buf, out_len, decoded, HFS_SYNCROOT_MAX_ENTRIES, &dcount) == 0);
    assert(dcount == 2 && decoded[0] == 42u && decoded[1] == 99u);

    /* Corrupt magic rejected. */
    buf[0] ^= 0xffu;
    assert(hfs_syncroot_decode(buf, out_len, decoded, HFS_SYNCROOT_MAX_ENTRIES, &dcount) == EINVAL);

    /* Remove. */
    assert(hfs_syncroot_list_remove(ids, &count, 42u, &changed) == 0);
    assert(changed && count == 1 && !hfs_syncroot_list_contains(ids, count, 42u));
    assert(hfs_syncroot_list_contains(ids, count, 99u));

    /* 3. Dataless decmpfs header validation. */
    uint8_t hdr[16] = {
        0x66, 0x70, 0x6d, 0x63, /* 'fpmc' */
        0x01, 0x00, 0x00, 0x80, /* HFS_FPFS_DATALESS_CMPFS_TYPE */
        0, 0, 0, 0, 0, 0, 0, 0
    };
    assert(hfs_validate_dataless_cmpfs_hdr(hdr, sizeof(hdr)) == 0);
    hdr[4] = 0x02; /* HFS_FPFS_DATALESS_PKG_TYPE */
    assert(hfs_validate_dataless_cmpfs_hdr(hdr, sizeof(hdr)) == 0);
    hdr[4] = 0x03;
    assert(hfs_validate_dataless_cmpfs_hdr(hdr, sizeof(hdr)) == EINVAL);
    assert(hfs_validate_dataless_cmpfs_hdr(hdr, 8u) == EINVAL);

    /* 4. Dir-stats zero-fill helper. */
    struct hfs_apfs_dir_stats ds;
    memset(&ds, 0xaa, sizeof(ds));
    ds.flags = 1u;
    hfs_apfs_dirstats_fill(&ds);
    assert(ds.flags == 1u && ds.reserved == 0u && ds.total_size == 0u &&
           ds.descendants == 0u && ds.child_count == 0u);

    puts("PASS: HFS+ FPFS compat ASan+UBSan tests passed");
    return 0;
}
"""


def main():
    with tempfile.TemporaryDirectory(prefix="hfs-fpfs-") as directory:
        cfile = Path(directory) / "test.c"
        binary = Path(directory) / "test"
        cfile.write_text(TEST_C)
        subprocess.run(
            [os.environ.get("CC", "cc"), "-std=c11", "-Wall", "-Wextra", "-Werror",
             "-I", str(HFS_DIR), "-fsanitize=address,undefined",
             str(cfile), "-o", str(binary)],
            check=True,
        )
        subprocess.run([str(binary)], check=True)


if __name__ == "__main__":
    main()
