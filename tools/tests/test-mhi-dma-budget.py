#!/usr/bin/env python3
"""Sweep EFI 4K placements through the real PCIe planner and ADSP picker."""
from pathlib import Path
import os
import subprocess
import tempfile

KERNEL = Path(__file__).resolve().parents[2]
DEV = KERNEL / "xnu/files/bsd/dev"
FAST = DEV / "annibale/annibale_adsp_fastrpc_rpc.inc"


def picker():
    src = FAST.read_text(encoding="utf8")
    begin = src.index("static bool\nadsp_fastrpc_lowdma_pick(")
    end = src.index("\n}", begin) + 2
    sizes = src[src.index("#define ADSP_FASTRPC_HEAP_SIZE"):src.index("#define ADSP_FASTRPC_IO_MAX_BYTES")]
    return sizes + src[begin:end]


HARNESS = r"""
#include <assert.h>
#include <stdio.h>
#include "mhi_pcie_dma.h"

/* PICKER */

static uint64_t take(struct mhi_dma_arena *a, uint64_t n, uint64_t align)
{
    uint64_t pa = 0, prev = a->pa + a->used;
    assert(mhi_dma_take(a, n, align, &pa));
    assert(pa >= prev && (pa & 4095) == 0);
    assert(a->pa + a->used == pa + ((n + 4095) & ~4095ULL));
    assert(a->used <= (96ULL << 20));
    return pa;
}

static unsigned verify_phase(uint64_t base)
{
    uint64_t heap = 0, staging = 0;
    assert(adsp_fastrpc_lowdma_pick(base, 128, &heap, &staging));
    struct mhi_dma_arena a = {.pa = base, .size = annibale_wifi_dma_bytes(base, 128)};
    assert(a.size == (96ULL << 20));
    assert(a.pa + a.size <= heap && a.pa + a.size <= staging);

    take(&a, 4096, 0);                        /* MSI sink */
    take(&a, 80ULL << 20, 4096);              /* ath12k */
    for (unsigned i = 0; i < 13; i++) {
        assert((take(&a, 512U << 10, 0) & 0x7ffff) == 0);
    }
    take(&a, 4096, 0);                        /* image table */
    take(&a, 32768, 0);                       /* contexts */

    uint64_t before = a.used;
    bool dump = mhi_dma_can_arm_rddm(a);
    assert(a.used == before);
    /* Independent budget: 8 MiB alignment, dump, vector table, IPCR
       alignment, both directions and two page-rounded rings. */
    uint64_t start = (base + before + 0x7fffffULL) & ~0x7fffffULL;
    uint64_t end = start + 0x780000 + 0x8000 + 32 * 0x8000 + 2 * 4096;
    assert(dump == (end <= base + (96ULL << 20)));
    if (dump) {
        assert(take(&a, RDDM_SIZE, 0) == start);
        take(&a, RDDM_TABLE_BYTES, 0);
    }
    for (unsigned i = 0; i < 2 * IPCR_ELEMENTS; i++)
        take(&a, IPCR_BUFFER, 0);
    for (unsigned i = 0; i < 2; i++)
        take(&a, IPCR_ELEMENTS * ELEMENT, 0);
    assert(base + a.used <= heap && base + a.used <= staging);
    if (dump)
        assert(base + a.used == end);
    if (base == 0xc741b000) {
        assert(!dump && heap == 0xcd800000 && staging == 0xce400000);
        assert(base + a.used == 0xccc12000);
    }
    return dump;
}

static void boundaries(void)
{
    uint64_t pa = 7;
    struct mhi_dma_arena a = {.pa = 0xc741b000, .size = 8192};
    assert(!annibale_wifi_dma_bytes(0, 128));
    assert(!annibale_wifi_dma_bytes(0xc741b001, 128));
    assert(!annibale_wifi_dma_bytes(0xf8001000, 128));
    assert(!annibale_wifi_dma_bytes(UINT64_MAX - 4095, 128));
    assert(!annibale_wifi_dma_bytes(0xc741b000, UINT64_MAX));
    assert(annibale_wifi_dma_bytes(0xf8000000, 128) == (96ULL << 20));
    assert(!mhi_dma_take(&a, 0, 0, &pa));
    assert(!mhi_dma_take(&a, UINT64_MAX, 0, &pa));
    assert(!mhi_dma_take(&a, 1, 3, &pa));
    assert(!mhi_dma_take(&a, 1, 12288, &pa));
    assert(!mhi_dma_take(&a, 8192, 0, &pa));   /* alignment gap */
    assert(pa == 7 && a.used == 0);
    assert(mhi_dma_take(&a, 8192, 4096, &pa));
    assert(pa == a.pa && a.used == a.size);
    assert(!mhi_dma_take(&a, 1, 0, &pa));
    assert(pa == a.pa && a.used == a.size);

    /* A dump that fits alone must still yield to a single missing ring. */
    struct mhi_dma_arena exact = {.pa = 0xc0000000, .size = 0x88a000};
    assert(mhi_dma_can_arm_rddm(exact));
    exact.size -= 4096;
    assert(!mhi_dma_can_arm_rddm(exact));
    assert(exact.used == 0);
}

int main(void)
{
    boundaries();
    verify_phase(0xa8000000);
    verify_phase(0xf8000000);
    unsigned fit = 0;
    for (unsigned i = 0; i < 2048; i++)
        fit += verify_phase(0xc7000000ULL + 4096ULL * i);
    assert(fit > 0 && fit < 2048);
    printf("PASS: 2048 UEFI alignments, %u full dumps, %u skips, no ADSP overlap\n", fit, 2048 - fit);
    return 0;
}
"""


def main():
    with tempfile.TemporaryDirectory(prefix="mhi-budget-") as tmp:
        src = Path(tmp) / "layout.c"
        exe = Path(tmp) / "layout"
        src.write_text(HARNESS.replace("/* PICKER */", picker()), encoding="utf8")
        subprocess.run([os.environ.get("CC", "clang"), "-std=c11", "-Wall", "-Wextra", "-Werror",
                        "-O1", "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                        "-I", str(DEV / "mhi"), str(src), "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True, timeout=30)


if __name__ == "__main__":
    main()
