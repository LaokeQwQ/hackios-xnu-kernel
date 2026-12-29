#!/usr/bin/env python3
"""Run the real MHI DMA allocator, optional RDDM and FastRPC picker together on a host."""

import os
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DEV = ROOT / "xnu/files/bsd/dev"
MHI = DEV / "mhi"


def read(path):
    if not 0 < path.stat().st_size < 256 * 1024:
        raise ValueError(f"unexpected fixture size: {path.name}")
    return path.read_text(encoding="utf-8")


def between(text, start, stop):
    first = text.index(start)
    return text[first:text.index(stop, first)]


def defines(text, names):
    return "\n".join(line for line in text.splitlines()
                     if line.startswith("#define ") and line.split()[1] in names)


def production_code():
    fw = read(MHI / "mhi_pcie_fw.c")
    rpc = read(DEV / "annibale/annibale_adsp_fastrpc_rpc.inc")
    # Some versions define these in the driver, others in its shared layout header.
    constants = defines(fw, {"ELEMENT", "IPCR_ELEMENTS", "IPCR_BUFFER", "SEGMENT",
                             "MAX_SEGMENTS", "TCSR_SOC_HW_VERSION", "IPCR_UL", "IPCR_DL", "BAR_MAP"})
    adsp = defines(rpc, {"ADSP_FASTRPC_HEAP_SIZE", "ADSP_FASTRPC_INVOKE_BUF_SZ",
                         "ADSP_FASTRPC_STAGING_SZ"})
    includes = [line for line in fw.splitlines()
                if line in ('#include "mhi_pcie_dma.h"', '#include "mhi_pcie_mmio.h"')]
    pool_mb, = re.findall(r"-DLX_POOL_MB=(\d+)u", read(ROOT / "tools/mk-ath12k.sh"))
    ipcr = between(fw, "bool\nmhi_pcie_ipcr(void)", "\n}")
    channel = between(fw, "static bool\nchannel(struct ring *r,", "\n}")
    return "\n".join([
        f"#define RADIO_MB {pool_mb}u",
        constants, *includes, adsp,
        between(rpc, "static bool\nadsp_fastrpc_lowdma_pick(", "\n}") + "\n}",
        between(fw, "/* ---- DMA memory:", "extern void mhi_pcie_msi_init("),
        between(fw, "static uint64_t mhi_pcie_sink_pa;", "\n}") + "\n}",
        between(fw, "static bool\nstage_image(", "\n}") + "\n}",
        between(fw, "#define BHIE_RXVECADDR_LOW", "\nstatic void\nrddm_collect("),
        # Retain both mandatory allocation sites; omit controller I/O and thread start.
        between(fw, "struct ring {", "\n};") + "\n};",
        "static struct ring ul, dl;",
        between(fw, "static uint8_t *dl_buffer[", "static uint8_t dl_at["),
        "static bool channel(struct ring *r, uint32_t number, uint32_t type) {",
        "    (void)number; (void)type;",
        between(channel, "r->elements = IPCR_ELEMENTS;", "r->wp = r->pa;"),
        "    return true;\n}",
        "static bool allocate_ipcr(void) {",
        between(ipcr, "for (unsigned i = 0; i < IPCR_ELEMENTS; i++)", "annibale_qrtr_attach("),
        "    return true;\n}",
    ])


STUBS = r"""
#undef NDEBUG
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "mhi_boot.h"

typedef uintptr_t vm_offset_t;
typedef uint64_t vm_map_offset_t;
typedef size_t vm_size_t;
#define VM_PROT_DEFAULT 1
#define VM_WIMG_DEFAULT 2
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define MIB (UINT64_C(1) << 20)
#define WINDOW (128 * MIB)
#define FW_BYTES 6422592u
static const uint8_t firmware[FW_BYTES];
static uint8_t *mapping;
static uint64_t low, heap, staging, mapped, tail;
static uint32_t request_dump;
static unsigned writes, clears;
static uintptr_t bar;
static const char *phase;
static unsigned ipcr_start;

static bool PE_parse_boot_argn(const char *name, void *out, size_t bytes)
{
    if (!strcmp(name, "pcie_fw")) return false;
    if (!strcmp(name, "pcie_rddm")) {
        assert(bytes == sizeof(request_dump));
        memcpy(out, &request_dump, bytes);
        return true;
    }
    assert(!strcmp(name, "lowdma") || !strcmp(name, "lowdma_mb"));
    const uint64_t value = !strcmp(name, "lowdma") ? low : 128;
    assert(bytes == sizeof(value));
    memcpy(out, &value, bytes);
    return true;
}

static vm_offset_t io_map(vm_map_offset_t pa, vm_size_t size, unsigned flags, int prot, bool unmap)
{
    assert(pa == low && size <= WINDOW && size && !mapped);
    assert(flags == VM_WIMG_DEFAULT && prot == VM_PROT_DEFAULT && !unmap);
    mapped = size;
    return (uintptr_t)mapping;
}

static const uint8_t *annibale_image_file(const char *dir, const char *name, uint64_t *size, int *disk)
{
    assert(!strcmp(dir, "fw") && !strcmp(name, "amss20.bin"));
    *size = FW_BYTES;
    *disk = 1;
    return firmware;
}

static void checked_clear(void *ptr, size_t len);
#undef bzero /* Darwin string.h can define a fortified macro. */
#define bzero(ptr, len) checked_clear(ptr, len)
#define card_rd(reg) 0x40170200u
#define printf(...) ((void)0)
#define __builtin_arm_dsb(x) ((void)0)
static void wr(uintptr_t addr, uint32_t value)
{
    (void)addr;
    (void)value;
    writes++;
}
"""

TEST = r"""
#undef printf
#undef bzero

/* Check every attempted clear before touching host storage, including temporary
 * RDDM allocations that might later be discarded. A range may start before a
 * protected interval but still straddle its first page. */
static void checked_clear(void *ptr, size_t len)
{
    uint64_t offset = (uintptr_t)ptr - (uintptr_t)mapping;
    assert(len && len <= mapped && offset <= mapped - len);
    uint64_t pa = low + offset, end = pa + len;
    assert(pa >= tail && !(pa & 4095) && !(len & 4095));
    if ((pa < heap + ADSP_FASTRPC_HEAP_SIZE && end > heap) ||
        (pa < staging + ADSP_FASTRPC_STAGING_SZ && end > staging)) {
        unsigned n = clears - ipcr_start;
        if (!strcmp(phase, "IPCR")) phase = n >= 2 * IPCR_ELEMENTS ? "ring" : n % 2 ? "ul" : "dl";
        fprintf(stderr, "overlap %s[%u] PA=%#llx heap=%#llx staging=%#llx\n", phase, n / 2,
                (unsigned long long)pa, (unsigned long long)heap, (unsigned long long)staging);
        exit(73);
    }
    tail = end;
    clears++;
}

static void run(uint64_t base, bool enable, bool expect_dump)
{
    low = base;
    request_dump = enable;
    memset(&dma, 0, sizeof(dma));
    memset(&rddm, 0, sizeof(rddm));
    mhi_pcie_sink_pa = 0;
    mapped = writes = clears = 0;
    tail = low;
    assert(adsp_fastrpc_lowdma_pick(low, 128, &heap, &staging));
    if (base == 0xc741b000) assert(heap == 0xcd800000);
    phase = "boot";
    ipcr_start = 0;
    uint64_t pa, segments[MAX_SEGMENTS];
    uint32_t size, count;
    assert(mhi_pcie_get_sink_pa() == low);
    assert(mhi_pcie_radio_memory(RADIO_MB * MIB, &pa) && pa == low + 4096);
    assert(stage_image(segments, &size, &count) && count == 13 && size == FW_BYTES);
    assert(dma_alloc(4096, &pa));
    assert(dma_alloc(32 << 10, &pa));
    if (base == 0xc741b000) assert(segments[0] == 0xcc480000 && pa == 0xccb08000);

    phase = "rddm";
    const uint64_t used_before = dma.used;
    const unsigned clears_before = clears;
    rddm_prepare(0x100);
    const uint64_t used_after = dma.used;
    const unsigned clears_after = clears;

    ipcr_start = clears;
    phase = "IPCR";
    assert(allocate_ipcr());
    assert(clears == ipcr_start + 2 * IPCR_ELEMENTS + 2);
    assert(dma.pa + dma.used == tail && tail <= heap && tail <= staging);
    assert(mapped == 96 * MIB && dma.size == mapped && dma.used <= mapped);
    assert(ul.va && dl.va && ul.pa != dl.pa && ul.elements == IPCR_ELEMENTS && dl.elements == IPCR_ELEMENTS);
    if (base == 0xc741b000) assert(tail == 0xccc12000);
    if (expect_dump) {
        assert(rddm.va && writes == 4 && rddm.entries == RDDM_SIZE / SEGMENT);
        assert(used_after > used_before && clears_after > clears_before);
        assert(rddm.table_pa >= low && rddm.table_pa + 4096 <= low + used_after);
        const MhiBhieEntry *table = (const MhiBhieEntry *)(mapping + (rddm.table_pa - low));
        for (uint32_t i = 0; i < rddm.entries; i++) {
            assert(table[i].address == rddm.pa + (uint64_t)i * SEGMENT && table[i].size == SEGMENT);
        }
    } else {
        assert(!rddm.va && writes == 0 && used_after == used_before && clears_after == clears_before);
    }
    printf("PASS low=%#llx dump=%u armed=%u end=%#llx ADSP=%#llx\n", (unsigned long long)low,
           request_dump, (unsigned)!!writes, (unsigned long long)tail, (unsigned long long)heap);
}

int main(void)
{
    mapping = malloc(WINDOW);
    assert(mapping);
    run(0xc741b000, true, false);  /* actual fallback, previous overlap: ul[7] */
    run(0xa8000000, true, false);  /* preferred loader base */
    run(0xc772d000, true, false);  /* historical FastRPC fixture */
    run(0xc7089000, true, false);  /* short a single 4 KiB final ring */
    run(0xc708a000, true, true);   /* exact fit */
    run(0xc70c0000, true, true);   /* enough space for the complete vector and mandatory buffers */
    run(0xc70c0000, false, false);
    run(0xc741b000, false, false);
    free(mapping);
    return 0;
}
"""


def main():
    with tempfile.TemporaryDirectory(prefix="k90-mhi-dma-") as tmp:
        exe = Path(tmp) / "mhi"
        src = Path(tmp) / "mhi.c"
        src.write_text(STUBS + production_code() + TEST, encoding="utf-8")
        subprocess.run([os.environ.get("CC", "cc"), "-std=c11", "-O1", "-Wall", "-Wextra", "-Werror",
                        "-I", str(MHI), str(src), str(MHI / "mhi_boot.c"), "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True, timeout=30)


if __name__ == "__main__":
    main()
