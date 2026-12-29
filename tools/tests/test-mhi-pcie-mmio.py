#!/usr/bin/env python3
"""Host ASan+UBSan unit tests for MHI PCIe MMIO offset/alignment guards (Issue #92)."""
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
MHI_DIR = ROOT / "xnu/files/bsd/dev/mhi"

TEST_C = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include "mhi_pcie_mmio.h"

int main(void) {
    const uint32_t bar_len = 0x100000u; /* BAR_MAP = 1 MiB */
    uint32_t reg = 0xdeadbeefu;

    /* 1. Exact Issue #92 reproduction: link-down 0xffffffff CHDBOFF read on QRTR IPCR_UL (ch=20) */
    assert(mhi_chdb_reg_resolve(0xffffffffu, 20u, bar_len, &reg) == false);
    assert(reg == 0u);
    assert(mhi_chdb_reg_resolve(0xffffffffu, 21u, bar_len, &reg) == false);
    assert(mhi_chdb_reg_resolve(0xffffffffu, 127u, bar_len, &reg) == false);
    /* Must never wrap 0xffffffff + 8*20 == 0x9f into an accepted doorbell */
    assert(mhi_doorbell_reg_valid(0xffffffffu + 8u * 20u, bar_len) == false);
    assert(mhi_doorbell_reg_valid(0xffffffffu + 8u * 127u, bar_len) == false);

    /* 2. ERDBOFF 0xffffffff wraparound guard (contexts() / events_ack() / events()) */
    assert(mhi_mmio_offset_valid(0xffffffffu, 8u, 16u, bar_len) == false);
    assert(mhi_erdb_reg_resolve(0xffffffffu, 0u, bar_len, &reg) == false);
    assert(mhi_erdb_reg_resolve(0xffffffffu, 1u, bar_len, &reg) == false);

    /* 3. BHIOFF 0xffffffff & misaligned guards (card_power_up() / SYS_ERR / mhi_pcie_ipcr()) */
    assert(mhi_bhi_reg_resolve(0xffffffffu, 0x28u, bar_len, &reg) == false);
    assert(mhi_bhi_reg_resolve(0xffffffffu, 0x3cu, bar_len, &reg) == false);
    assert(mhi_bhi_reg_resolve(0x101u, 0x28u, bar_len, &reg) == false);
    assert(mhi_bhi_reg_resolve(0x0fcu, 0x28u, bar_len, &reg) == false);
    assert(mhi_bhi_reg_resolve(bar_len - 0x28u, 0x28u, bar_len, &reg) == false);

    /* 4. Misaligned, below-header, overflow, and OOB channel/ring indices */
    assert(mhi_chdb_reg_resolve(0x000u, 20u, bar_len, &reg) == false);
    assert(mhi_chdb_reg_resolve(0x0f8u, 20u, bar_len, &reg) == false);
    assert(mhi_chdb_reg_resolve(0x804u, 20u, bar_len, &reg) == false); /* 4-byte, not 8-byte aligned */
    assert(mhi_chdb_reg_resolve(0x803u, 20u, bar_len, &reg) == false);
    assert(mhi_chdb_reg_resolve(0x800u, 128u, bar_len, &reg) == false);
    assert(mhi_chdb_reg_resolve(0x800u, UINT32_MAX, bar_len, &reg) == false);
    assert(mhi_chdb_reg_resolve(bar_len - 160u, 20u, bar_len, &reg) == false); /* needs 21*8=168 bytes */
    assert(mhi_erdb_reg_resolve(0x400u, 64u, bar_len, &reg) == false);
    assert(mhi_erdb_reg_resolve(0x404u, 0u, bar_len, &reg) == false);

    /* 5. Valid WCN7850 MHI offsets succeed with exact register addresses */
    assert(mhi_chdb_reg_resolve(0x800u, 20u, bar_len, &reg) == true && reg == 0x8a0u);
    assert(mhi_chdb_reg_resolve(0x800u, 21u, bar_len, &reg) == true && reg == 0x8a8u);
    assert(mhi_chdb_reg_resolve(0x800u, 127u, bar_len, &reg) == true && reg == 0xbf8u);
    assert(mhi_erdb_reg_resolve(0x400u, 0u, bar_len, &reg) == true && reg == 0x400u);
    assert(mhi_erdb_reg_resolve(0x400u, 1u, bar_len, &reg) == true && reg == 0x408u);
    assert(mhi_bhi_reg_resolve(0x100u, 0x3cu, bar_len, &reg) == true && reg == 0x100u);
    assert(mhi_bhi_reg_resolve(0x200u, 0x78u, bar_len, &reg) == true && reg == 0x200u);
    assert(mhi_doorbell_reg_valid(MHI_MMIO_CRDB_OFFSET, bar_len) == true);
    assert(mhi_doorbell_reg_valid(0x8a0u, bar_len) == true);
    assert(mhi_doorbell_reg_valid(0x0u, bar_len) == false);
    assert(mhi_doorbell_reg_valid(0x74u, bar_len) == false);
    assert(mhi_doorbell_reg_valid(bar_len - 4u, bar_len) == false);

    printf("PASS: test-mhi-pcie-mmio host ASan+UBSan assertions passed\n");
    return 0;
}
'''


def main() -> int:
    cc = shutil.which("clang") or shutil.which("gcc")
    if not cc:
        print("SKIP: no host C compiler found", file=sys.stderr)
        return 0
    with tempfile.TemporaryDirectory(prefix="mhi-mmio-test-") as td:
        src = Path(td) / "test_mhi_mmio.c"
        exe = Path(td) / "test_mhi_mmio"
        src.write_text(TEST_C, encoding="utf-8")
        cmd = [
            cc, "-std=c11", "-O1", "-g",
            "-Wall", "-Wextra", "-Werror",
            "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
            f"-I{MHI_DIR}",
            str(src), "-o", str(exe),
        ]
        subprocess.run(cmd, check=True)
        subprocess.run([str(exe)], check=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
