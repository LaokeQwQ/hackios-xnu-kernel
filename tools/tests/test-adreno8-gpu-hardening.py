#!/usr/bin/env python3
"""Host ASan+UBSan contract tests for AnnibaleGPUMemory clientClose() lock yield (#79-1)
and adreno8_gpu.c GMU_PWR_CLK_STATUS debounce + pre-fail hang dump (X4 §10)."""

from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DEV = ROOT / "xnu/files/bsd/dev/adreno8"
IOKIT = ROOT / "xnu/files/iokit/Kernel"
GPU_CPP = IOKIT / "AnnibaleGPU.cpp"
GPU_MEM = IOKIT / "AnnibaleGPUMemory.inc"
GPU_WAIT = IOKIT / "AnnibaleGPUWait.inc"
GPU_SUB = IOKIT / "AnnibaleGPUSubmit.inc"
ADRENO8_GPU = DEV / "adreno8_gpu.c"


def extract_fn(source: str, name: str) -> str:
    pos = source.index("\n" + name + "(")
    start = source.rfind("\n", 0, pos - 1) + 1
    return source[start : source.index("\n}\n", pos) + 3]


MEMORY_HARNESS = r'''
#include <algorithm>
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

using IOByteCount = uint64_t;
using addr64_t = uint64_t;
using user_addr_t = uint64_t;
using vm_size_t = uint64_t;
using task_t = void *;
using vm_map_address_t = uint64_t;
using IOOptionBits = uint32_t;
using UInt32 = uint32_t;
using pid_t = int;
using IOReturn = int;
struct IOExternalMethodArguments;
enum {
    kIOReturnSuccess, kIOReturnBadArgument, kIOReturnNoMemory,
    kIOReturnNotReady, kIOReturnNotFound, kIOReturnUnsupported,
    kIOReturnVMError, kIOReturnTimeout, kIOReturnNoResources, kIOReturnNoSpace,
    kIOReturnNotPermitted
};
enum { GPU_REFUSE_NOT_READY = 1, GPU_REFUSE_NO_RANGE = 2, GPU_REFUSE_NO_TABLE = 3 };
#define GPU_KEEP_FROM (256u << 10)
#define GPU_CLIENT_QUEUES 16
enum {
    kIOMemoryMapperNone, kIODirectionInOut = 1,
    kIOMemoryPageable = 2, kIOMapWriteCombineCache = 4, kIODirectionOut = 8, kIOMemoryPurgeable = 16
};
enum { kIOMapGuardedSmall = 0x100, kIOMapReadOnly = 0x200 };
enum { kIOMemoryLedgerTagGraphics = 4, VM_LEDGER_FLAG_FROM_KERNEL = 4 };
#define TASK_NULL ((task_t) 0)
constexpr IOReturn KERN_PROTECTION_FAILURE = 100;
constexpr uint64_t PAGE_SIZE = 16384;
constexpr uint64_t NSEC_PER_USEC = 1000, NSEC_PER_MSEC = 1000000, NSEC_PER_SEC = 1000000000;
static uint64_t now;
static uint64_t mach_absolute_time() { return now; }
static void nanoseconds_to_absolutetime(uint64_t ns, uint64_t *t) { *t = ns; }
static void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) { *ns = t; }
static uint64_t round_page_64(uint64_t n) { return (n + PAGE_SIZE - 1) & ~(PAGE_SIZE - 1); }
static void IOLog(const char *, ...) {}
static void annibale_tl(const char *, ...) {}
static void proc_name(int, char *name, int size) { snprintf(name, size, "test"); }
#define TUNABLE(type, name, key, value) type name = value
#define IONew(type, count) new type[count]
#define IODelete(ptr, type, count) delete[] ptr
#define OSDynamicCast(type, ptr) dynamic_cast<type *>(ptr)
#define OSSafeReleaseNULL(ptr) do { if (ptr) { (ptr)->release(); (ptr) = nullptr; } } while (0)

struct IOLock { unsigned depth = 0; };
static IOLock gLock;
static IOLock *gGPULock = &gLock;
static unsigned gUnlockCount, gReleasesInLock, gDropsInLock, gTotalReleases, gTotalDrops;
static unsigned gStopOnUnlockAt;
static bool gGPUReported, gGPUCached, gGPUCoherent, gGPUSaidSetIova, gWaitLines;
static void (*gOnUnlock)() = nullptr;
static void IOLockLock(IOLock *l) { assert(l && l->depth++ == 0); }
static void IOLockUnlock(IOLock *l) {
    assert(l && l->depth-- == 1);
    ++gUnlockCount;
    if (gOnUnlock) gOnUnlock();
}
struct gpu_io_stat { uint64_t queueing, span; };
static void gpuLockIoctl(uint32_t) { IOLockLock(gGPULock); }
static uint64_t ioLock(struct gpu_io_stat *, uint32_t s) { gpuLockIoctl(s); return 0; }
static void ioUnlock(struct gpu_io_stat *, uint64_t) { IOLockUnlock(gGPULock); }
static void *current_proc() { return nullptr; }
static int proc_pid(void *) { return 1; }
static void *current_thread() { return nullptr; }
static uint64_t thread_tid(void *) { return 1; }
#define GPU_IMPORT_NOTICE_US 2000

class IOMemoryDescriptor {
public:
    unsigned refs = 1;
    bool freed = false;
    uint64_t size, phys_base;
    static std::vector<IOMemoryDescriptor *> all;
    static uint64_t next_phys;
    explicit IOMemoryDescriptor(uint64_t n) : size(n), phys_base(next_phys) {
        all.push_back(this);
        next_phys += ((n + 0xfffffull) & ~0xfffffull) + 0x100000;
    }
    virtual ~IOMemoryDescriptor() {}
    void retain() { assert(!freed && refs); ++refs; }
    void release() {
        assert(!freed && refs);
        ++gTotalReleases;
        if (gGPULock->depth != 0) ++gReleasesInLock;
        if (--refs == 0) freed = true;
    }
    uint64_t getLength() const { return size; }
    static IOMemoryDescriptor *withAddressRange(uint64_t, uint64_t, int, task_t) { abort(); }
    IOReturn prepare() { abort(); }
    addr64_t getPhysicalSegment(uint64_t from, IOByteCount *length, int) {
        *length = size - from;
        return phys_base + from;
    }
};
std::vector<IOMemoryDescriptor *> IOMemoryDescriptor::all;
uint64_t IOMemoryDescriptor::next_phys = 0x100000000ull;

class IOBufferMemoryDescriptor : public IOMemoryDescriptor {
public:
    using IOMemoryDescriptor::IOMemoryDescriptor;
    static IOBufferMemoryDescriptor *inTaskWithOptions(task_t, unsigned, uint64_t size, uint64_t) {
        return new IOBufferMemoryDescriptor(size);
    }
    IOReturn setOwnership(task_t, int, unsigned) { return kIOReturnSuccess; }
    IOReturn prepare() { return kIOReturnSuccess; }
};
class IOSubMemoryDescriptor : public IOMemoryDescriptor {
public:
    using IOMemoryDescriptor::IOMemoryDescriptor;
    static IOSubMemoryDescriptor *withSubRange(IOMemoryDescriptor *, uint64_t, uint64_t n, int) {
        return new IOSubMemoryDescriptor(n);
    }
};
static vm_map_address_t phystokv_range(uint64_t, vm_size_t *max_len) { *max_len = 0; return 0; }
static void bzero_phys(addr64_t, vm_size_t) {}

struct MiniIOSurface {
    IOMemoryDescriptor *memory = nullptr;
    IOMemoryDescriptor *backing = nullptr;
    uint64_t backingOffset = 0;
    unsigned held = 1;
    uint32_t drawn = 0;
    void *client = nullptr;
    struct { uint64_t allocSize; uint32_t offset, bytesPerRow, width, height, pixelFormat, planeCount; } info{};
};
enum { MINISURF_PROBE_IMPORT = 3 };
static void MiniIOSurfaceProbe(MiniIOSurface *, uint32_t, uint32_t) {}
static MiniIOSurface *MiniIOSurfaceCopy(uint32_t) { return nullptr; }
static void MiniIOSurfaceDrop(MiniIOSurface *s) {
    ++gTotalDrops;
    if (gGPULock->depth != 0) ++gDropsInLock;
    assert(s->held);
    --s->held;
}
struct IOUserClient {
    bool inactive = false;
    bool isInactive() { return inactive; }
    void terminate() { inactive = true; }
    void free() {}
};

static bool gReady = true, adreno8_gpu8_preempt = false;
static uint64_t gNextAddr = 0x40000000ull;
static bool annibale_platform_is_annibale() { return true; }
static bool annibale_gpu_ready() { return gReady; }
static uint64_t annibale_gpu_address(uint64_t size, uint32_t *) { uint64_t a = gNextAddr; gNextAddr += size; return a; }
static void adreno8_bo_report_final_no_range(uint64_t, uint32_t) {}
static void annibale_gpu_address_free(uint64_t, uint64_t) {}
static bool annibale_gpu_map(uint64_t, uint64_t, bool) { return true; }
static bool annibale_gpu_mapped() { return true; }
static bool annibale_gpu_unmap(uint64_t, uint64_t) { return !gGPUReported && gReady; }
static bool annibale_gpu_done(uint32_t) { return true; }
static uint32_t annibale_gpu_last() { return 0; }
static uint32_t annibale_gpu_last_for(int32_t) { return 0; }
static void annibale_gpu_context_release(int32_t) {}
static void annibale_gpu_to_memory(void *, uint64_t) {}
static void adreno8_context_forget_pid(int) {}
static bool gpuWait(uint32_t, uint64_t) { return true; }
'''

MEMORY_TESTS = r'''
static void reset_mem() {
    assert(gGPULock->depth == 0);
    for (auto *m : IOMemoryDescriptor::all) delete m;
    IOMemoryDescriptor::all.clear();
    gUnlockCount = gReleasesInLock = gDropsInLock = gTotalReleases = gTotalDrops = 0;
    gStopOnUnlockAt = 0;
    gOnUnlock = nullptr;
    gGPUReported = false;
    gReady = true;
    gGPUKeep = 1;
    memset(&gGPUStat, 0, sizeof(gGPUStat));
    memset(gGPUClients, 0, sizeof(gGPUClients));
}

static AnnibaleGPUUserClient make_client() {
    AnnibaleGPUUserClient c{};
    c.fBuffers = new struct gpu_buffer[GPU_BUFFERS]{};
    c.fKept = new struct gpu_kept[GPU_KEPT]{};
    c.fPid = 42;
    return c;
}

int main() {
    /* 1. Large clientClose: 90 pooled BOs + 50 surfaces + 45 retired fLeft + 60 fKept = 245 items (> 32 cap). */
    reset_mem();
    auto c = make_client();
    IOLockLock(gGPULock);
    c.enlist(true);
    IOLockUnlock(gGPULock);
    gUnlockCount = 0;

    std::vector<MiniIOSurface> surfs(50);
    for (uint32_t i = 0; i < 90; i++) {
        auto *m = new IOBufferMemoryDescriptor(PAGE_SIZE);
        c.fBuffers[i].memory = m;
        c.fBuffers[i].address = 0x10000000ull + i * PAGE_SIZE;
        c.fBuffers[i].size = PAGE_SIZE;
        c.fBuffers[i].pooled = true;
        c.fBufferCount++;
        c.fBufferBytes += PAGE_SIZE;
    }
    for (uint32_t i = 0; i < 50; i++) {
        auto *m = new IOSubMemoryDescriptor(PAGE_SIZE);
        surfs[i].held = 1;
        c.fBuffers[90 + i].memory = m;
        c.fBuffers[90 + i].surface = &surfs[i];
        c.fBuffers[90 + i].address = 0x20000000ull + i * PAGE_SIZE;
        c.fBuffers[90 + i].size = PAGE_SIZE;
        c.fBuffers[90 + i].pooled = false;
        c.fBufferCount++;
        c.fBufferBytes += PAGE_SIZE;
    }
    for (uint32_t i = 0; i < 45; i++) {
        auto *m = new IOBufferMemoryDescriptor(PAGE_SIZE);
        c.fLeft[i].memory = m;
        c.fLeft[i].address = 0x30000000ull + i * PAGE_SIZE;
        c.fLeft[i].size = PAGE_SIZE;
        c.fLeft[i].fences[0] = 1;
        c.fLeft[i].pooled = true;
    }
    c.fLeftCount = 45;
    for (uint32_t i = 0; i < 60; i++) {
        auto *m = new IOBufferMemoryDescriptor(PAGE_SIZE);
        c.fKept[i].memory = m;
        c.fKept[i].address = 0x40000000ull + i * PAGE_SIZE;
        c.fKept[i].size = PAGE_SIZE;
        c.fKeptBytes += PAGE_SIZE;
    }

    assert(c.clientClose() == kIOReturnSuccess);
    assert(gGPULock->depth == 0);
    assert(gReleasesInLock == 0 && "zero IOMemoryDescriptor::release() allowed under gGPULock");
    assert(gDropsInLock == 0 && "zero MiniIOSurfaceDrop() allowed under gGPULock");
    assert(gTotalReleases == 245 && gTotalDrops == 50);
    assert(gUnlockCount >= 14 && "clientClose must yield gGPULock in bounded batches");
    assert(c.fBufferCount == 0 && c.fBufferBytes == 0 && c.fLeftCount == 0 && c.fKeptBytes == 0);
    for (auto *m : IOMemoryDescriptor::all) assert(m->freed);
    for (auto &s : surfs) assert(s.held == 0);
    c.free();

    /* 2. GPU stops (gGPUReported=true) mid-yield during clientClose: detached batch frees, rest stays retained. */
    reset_mem();
    c = make_client();
    for (uint32_t i = 0; i < 40; i++) {
        auto *m = new IOBufferMemoryDescriptor(PAGE_SIZE);
        c.fBuffers[i].memory = m;
        c.fBuffers[i].address = 0x50000000ull + i * PAGE_SIZE;
        c.fBuffers[i].size = PAGE_SIZE;
        c.fBuffers[i].pooled = true;
        c.fBufferCount++;
        c.fBufferBytes += PAGE_SIZE;
    }
    gOnUnlock = []() {
        if (gUnlockCount == 1) gGPUReported = true;
    };
    assert(c.clientClose() == kIOReturnSuccess);
    assert(gGPULock->depth == 0);
    assert(gReleasesInLock == 0 && gDropsInLock == 0);
    assert(gTotalReleases == 16 && "only first unlocked batch freed before gGPUReported halted unmap");
    assert(c.fBufferCount == 0 && c.fLeftCount == 24 && "remaining buffers move to fLeft and stay retained");
    c.free();

    puts("AnnibaleGPUMemory clientClose batched unlock: 2 scenarios PASS");
    return 0;
}
'''


GPU_HARNESS = r'''
#include <assert.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uintptr_t vm_offset_t;

#define GMU(r) ((r) * 4u)
#define GMU_GMU2HOST_CLR 0x100u
#define GMU_GMU2HOST_INFO 0x104u
#define GMU_HOST2GMU_SET 0x108u
#define GMU_PWR_CLK_STATUS 0x10cu
#define GMU_AHB_FENCE_STATUS 0x110u
#define SMMU_SGFSR 0x048u
#define GMU_PWR_GX_UP(v) (((v) & 3u) == 0)
#define ADRENO8_MEM_READ 1u
#define ADRENO8_MEM_WRITE 2u
#define ADRENO8_MEM_EXEC 4u
#define ADRENO8_MEM_PRIV 8u
#define ADRENO8_SECURE_IOVA_START 0xf0000000u

struct adreno8_block { vm_offset_t base; uint64_t phys; uint32_t size; };
struct adreno8_memory { vm_offset_t memory; uint32_t gpu_address; uint32_t size; };
struct adreno8_space { uint32_t context; bool is_on; };

static uint32_t gmu_regs[0x30000];
static uint32_t gx_regs[0x20000];
struct adreno8_block adreno8_gpu = { (vm_offset_t)gx_regs, 0x3d00000, sizeof(gx_regs) };
struct adreno8_block adreno8_gmu = { (vm_offset_t)gmu_regs, 0x3d6a000, sizeof(gmu_regs) };
struct adreno8_block adreno8_smmu;
struct adreno8_space adreno8_gpu_space;

bool adreno8_direct_ring = false;
bool adreno8_gpu8_keep = true;
bool adreno8_gpu8_ifpc = false;
bool adreno8_gpu8_return = false;
bool adreno8_reset_required = false;
unsigned adreno8_step = 17, adreno8_newest_step = 17, adreno8_pause_ms = 0, adreno8_skip_steps = 0;

static char g_log[65536];
static size_t g_log_len;
static int adreno8_say(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    if (g_log_len < sizeof(g_log) - 1) {
        int n = vsnprintf(g_log + g_log_len, sizeof(g_log) - g_log_len, fmt, ap);
        if (n > 0) {
            size_t add = (size_t)n;
            if (g_log_len + add >= sizeof(g_log)) add = sizeof(g_log) - 1 - g_log_len;
            g_log_len += add;
        }
    }
    va_end(ap);
    return 0;
}
void loader_log_line(const char *line) { (void)line; }
static void adreno8_settle(void) {}
static bool adreno8_unit_wake(void) { return true; }
static unsigned g_sleep_calls, g_sleep_total_us;
static void adreno8_sleep_us(unsigned us) { g_sleep_calls++; g_sleep_total_us += us; }
static void adreno8_hold(bool x) { (void)x; }
static bool PE_parse_boot_argn(const char *k, void *v, unsigned s) { (void)k; (void)v; (void)s; return false; }

static uint32_t g_pwr_seq[16];
static unsigned g_pwr_seq_len, g_pwr_seq_idx, g_pwr_reads;
static bool g_gx_powered = true;
static unsigned g_gx_reads, g_gx_writes;
static bool g_hfi_ready = true, g_mem_ready = true, g_faulted = false;
static unsigned g_hfi_hang_dumps;

static uint32_t adreno8_rd(vm_offset_t addr) {
    if (addr >= (vm_offset_t)gx_regs && addr < (vm_offset_t)(gx_regs + 0x20000)) {
        assert(g_gx_powered && "GX read while collapsed");
        g_gx_reads++;
        return gx_regs[(addr - (vm_offset_t)gx_regs) / 4];
    }
    if (addr >= (vm_offset_t)gmu_regs && addr < (vm_offset_t)(gmu_regs + 0x30000)) {
        uint32_t off = (uint32_t)(addr - (vm_offset_t)gmu_regs);
        if (off == GMU_PWR_CLK_STATUS) {
            g_pwr_reads++;
            if (g_pwr_seq_idx < g_pwr_seq_len) {
                uint32_t v = g_pwr_seq[g_pwr_seq_idx++];
                g_gx_powered = GMU_PWR_GX_UP(v);
                return v;
            }
            return g_gx_powered ? 0u : 3u;
        }
        return gmu_regs[off / 4];
    }
    assert(false);
    return 0;
}
static void adreno8_wr(vm_offset_t addr, uint32_t val) {
    if (addr >= (vm_offset_t)gx_regs && addr < (vm_offset_t)(gx_regs + 0x20000)) {
        assert(g_gx_powered && "GX write while collapsed");
        g_gx_writes++;
        gx_regs[(addr - (vm_offset_t)gx_regs) / 4] = val;
        return;
    }
    if (addr >= (vm_offset_t)gmu_regs && addr < (vm_offset_t)(gmu_regs + 0x30000)) {
        gmu_regs[(addr - (vm_offset_t)gmu_regs) / 4] = val;
        return;
    }
    assert(false);
}

static uint32_t adreno8_get(const struct adreno8_block *b, const char *n, uint32_t o) { (void)b; (void)n; (void)o; return 0; }
static void adreno8_put(const struct adreno8_block *b, const char *n, uint32_t o, uint32_t v) { (void)b; (void)n; (void)o; (void)v; }
static bool adreno8_ordinary_ready(void) { return false; }
static bool adreno8_hwsched_ready(void) { return g_hfi_ready; }
static bool adreno8_gpu_memory_ready(void) { return g_mem_ready; }
static bool adreno8_gpu_faulted(void) { return g_faulted; }
static bool adreno8_hfi_poll(void) { return true; }
static bool adreno8_hwsched_raw(const uint32_t *p, uint32_t n, const char *w) { (void)p; (void)n; (void)w; return true; }
static struct adreno8_memory *adreno8_gpu_alloc(const char *n, uint32_t s, uint32_t a, uint32_t f) { (void)n; (void)s; (void)a; (void)f; return NULL; }
static bool adreno8_memory_publish(struct adreno8_memory *m, uint32_t o, uint32_t s) { (void)m; (void)o; (void)s; return true; }
static bool adreno8_memory_acquire(struct adreno8_memory *m, uint32_t o, uint32_t s) { (void)m; (void)o; (void)s; return true; }
static bool adreno8_translation_walk(struct adreno8_space *sp, uint32_t va, vm_offset_t m, uint32_t s, uint32_t f) { (void)sp; (void)va; (void)m; (void)s; (void)f; return true; }
static const uint8_t *annibale_image_file(const char *d, const char *n, uint64_t *s, int *k) { (void)d; (void)n; (void)s; (void)k; return NULL; }
static bool adreno8_space_faulted(struct adreno8_space *sp) { (void)sp; return false; }
void adreno8_context_describe_inflight(void) {}
void adreno8_hfi_hang_dump(void) { g_hfi_hang_dumps++; }
void adreno8_bo_dump_tree(uint64_t b, uint32_t i) { (void)b; (void)i; }
void adreno8_bo_describe_owner(const char *n, uint64_t a) { (void)n; (void)a; }
void adreno8_bo_dump_words(const char *w, uint64_t a, uint32_t c) { (void)w; (void)a; (void)c; }
static bool annibale_llcc_activate(uint32_t slice) { (void)slice; return true; }

#define _DEV_ADRENO8_PRIVATE_H
#define _DEV_ADRENO8_MEMORY_PRIVATE_H
#define _DEV_ADRENO8_HWSCHED_PRIVATE_H
#define _DEV_ADRENO8_CONTEXT_PRIVATE_H
#define _DEV_ADRENO8_BO_PRIVATE_H
#include "adreno8_gpu_target.c"

static void reset_gpu(void) {
    memset(gx_regs, 0, sizeof(gx_regs));
    memset(gmu_regs, 0, sizeof(gmu_regs));
    g_log[0] = '\0';
    g_log_len = 0;
    g_sleep_calls = g_sleep_total_us = 0;
    g_pwr_seq_len = g_pwr_seq_idx = g_pwr_reads = 0;
    g_gx_powered = true;
    g_gx_reads = g_gx_writes = 0;
    g_hfi_ready = g_mem_ready = true;
    g_faulted = false;
    g_hfi_hang_dumps = 0;
    gpu_state = GPU_TESTED;
    oob_requested = oob_acked = oob_held = true;
    gpu_hang_dumped = false;
    gpu_pwr_transients = 0;
}

static unsigned count_substr(const char *hay, const char *needle) {
    unsigned n = 0;
    const char *p = hay;
    while ((p = strstr(p, needle)) != NULL) {
        n++;
        p += strlen(needle);
    }
    return n;
}

int main(void) {
    /* 1. 1-sample and 3-sample transient GMU_PWR_CLK_STATUS glitch recovers without GPU_FAILED. */
    reset_gpu();
    g_pwr_seq[0] = 0x1u; g_pwr_seq[1] = 0x0u; g_pwr_seq_len = 2;
    assert(adreno8_gpu_commands_ready());
    assert(gpu_state == GPU_TESTED && g_sleep_calls == 1 && g_sleep_total_us == 15);
    assert(strstr(g_log, "transient recovered after 1 retries: pwr=0x1->0") != NULL);

    g_sleep_calls = g_sleep_total_us = 0;
    g_pwr_seq[0] = 0x2u; g_pwr_seq[1] = 0x3u; g_pwr_seq[2] = 0x1u; g_pwr_seq[3] = 0x0u;
    g_pwr_seq_len = 4; g_pwr_seq_idx = 0;
    assert(adreno8_gpu_commands_ready());
    assert(gpu_state == GPU_TESTED && g_sleep_calls == 3 && g_sleep_total_us == 45);
    assert(strstr(g_log, "transient recovered after 3 retries: pwr=0x2->0") != NULL);

    /* 2. Transient log capped at 16 entries and reset cleanly by adreno8_gpu_reset_for_recovery(). */
    reset_gpu();
    for (unsigned k = 0; k < 20; k++) {
        g_pwr_seq[0] = 0x1u; g_pwr_seq[1] = 0x0u; g_pwr_seq_len = 2; g_pwr_seq_idx = 0;
        assert(adreno8_gpu_commands_ready());
    }
    assert(gpu_pwr_transients == 20u);
    assert(count_substr(g_log, "transient recovered") == 16u);
    adreno8_gpu_reset_for_recovery();
    assert(gpu_pwr_transients == 0u);

    /* 3. Sustained 4-sample GX drop fails into GPU_FAILED and logs exact pwr=0x1/0x3 samples=4
     * without re-reading a 5th value (0x2) in gpu_status_ok(); hang_dump sees 0x2 (still collapsed)
     * and skips CP MMIO cleanly. */
    reset_gpu();
    g_pwr_seq[0] = 0x1u; g_pwr_seq[1] = 0x1u; g_pwr_seq[2] = 0x2u; g_pwr_seq[3] = 0x3u;
    g_pwr_seq[4] = 0x2u; /* distinct collapsed value consumed only by hang_dump */
    g_pwr_seq_len = 5;
    assert(!adreno8_gpu_commands_ready());
    assert(gpu_state == GPU_FAILED && g_sleep_calls == 3 && g_pwr_reads == 5);
    assert(strstr(g_log, "pwr=0x1/0x3 samples=4") != NULL);
    assert(g_hfi_hang_dumps == 1 && g_gx_reads == 0 && "collapsed GX must skip CP MMIO");

    /* 4. Prerequisite failure (hfi=0 while GX is up) skips debounce and dumps live CP before GPU_FAILED. */
    reset_gpu();
    g_hfi_ready = false;
    assert(!adreno8_gpu_commands_ready());
    assert(gpu_state == GPU_FAILED && g_sleep_calls == 0);
    assert(strstr(g_log, "hfi=0 mem=1 fault=0 pwr=0/0 samples=0") != NULL);
    assert(g_hfi_hang_dumps == 1 && g_gx_reads > 0 && "live CP snapshot must run before GPU_FAILED");
    assert(strstr(g_log, "GX is off, no CP registers") == NULL);

    /* 5. CP status fault in GPU_TESTED captures full CP hang dump BEFORE GPU_FAILED; 2nd dump is idempotent. */
    reset_gpu();
    gx_regs[GEN8_RBBM_INT_0_STATUS] = A8_GPU_ERROR_MASK;
    assert(!adreno8_gpu_commands_ready());
    assert(gpu_state == GPU_FAILED && g_hfi_hang_dumps == 1);
    assert(g_gx_reads > 10 && strstr(g_log, "GX is off, no CP registers") == NULL);
    unsigned reads_after = g_gx_reads;
    adreno8_gpu_hang_dump();
    assert(g_hfi_hang_dumps == 1 && g_gx_reads == reads_after);

    puts("adreno8_gpu X4 §10 debounce + pwr_out + pre-fail CP snapshot: 5 scenarios PASS");
    return 0;
}
'''


def build_memory_unit(memory_src: str) -> str:
    source = (
        GPU_CPP.read_text()
        .replace('#include "AnnibaleGPUSubmit.inc"', GPU_SUB.read_text())
        .replace('#include "AnnibaleGPUWait.inc"', GPU_WAIT.read_text())
    )
    uapi = source[source.index("/* Linux's include/uapi") : source.index("static IOLock * gGPULock;")]
    stats = re.search(r"static struct \{.*?\} gGPUStat;", source, re.S).group()
    records = source[source.index("struct gpu_buffer {") : source.index("class AnnibaleGPUUserClient :")]
    fields = source[source.index("\ttask_t                  fTask;") : source.index("\npublic:\n\tvirtual bool initWithTask")]
    return (
        MEMORY_HARNESS
        + uapi
        + "\n"
        + stats
        + "\n"
        + records
        + "\nstruct AnnibaleGPUUserClient : IOUserClient {\n"
        + fields
        + "\nIOReturn clientClose(); void free();\n};\n"
        + memory_src
        + MEMORY_TESTS
    )


def run_cpp(code: str, folder: Path, label: str) -> subprocess.CompletedProcess:
    src = folder / f"{label}.cpp"
    exe = folder / label
    src.write_text(code)
    subprocess.run(
        [
            "c++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
            "-Wno-unused-parameter", "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
            str(src), "-o", str(exe),
        ],
        check=True,
    )
    return subprocess.run([str(exe)], capture_output=True, text=True)


def run_gpu_c(gpu_src: str, folder: Path, label: str) -> subprocess.CompletedProcess:
    target = folder / "adreno8_gpu_target.c"
    target.write_text(gpu_src)
    src = folder / f"{label}.c"
    exe = folder / label
    src.write_text(GPU_HARNESS)
    subprocess.run(
        [
            "cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
            "-Wno-unused-parameter", "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
            "-I", str(folder), "-I", str(DEV), str(src), "-o", str(exe),
        ],
        check=True,
    )
    return subprocess.run([str(exe)], capture_output=True, text=True)


MEM_MUTATIONS = (
    ("drop-yield-buffers", "\t\t\t\tgpuGarbageYield(&garbage);\n\t\t\t\tfBuffers[i].pooled = false;", "\t\t\t\tfBuffers[i].pooled = false;"),
    ("drop-yield-reap", "\t\t\tgpuGarbageYield(&garbage);\n\t\t\tuint32_t before = fLeftCount;", "\t\t\tuint32_t before = fLeftCount;"),
    ("drop-yield-kept", "\t\t\t\tgpuGarbageYield(&garbage);\n\t\t\t\tdropKept(&fKept[i], &garbage);", "\t\t\t\tdropKept(&fKept[i], &garbage);"),
    ("unbounded-reap", "reap(&garbage, GPU_GARBAGE_CAP / 2);", "reap(&garbage, 0);"),
)

GPU_MUTATIONS = (
    ("drop-debounce-loop", "for (uint32_t i = 1; i < GPU_PWR_DEBOUNCE_SAMPLES; i++) {", "for (uint32_t i = 1; i < 1; i++) {"),
    ("drop-pwr-out-reuse", "uint32_t pwr_first = pwr_check.checked ? pwr_check.first :", "uint32_t pwr_first = false ? pwr_check.first :"),
    ("drop-pre-fail-cp-dump", '\t\tprintf("adreno8: GPU fault: RBBM_INT=%#x CP_GLOBAL=%#x\\n", interrupt, cp);\n\t\tif (gpu_state == GPU_TESTED) {\n\t\t\tadreno8_gpu_hang_dump();\n\t\t}', '\t\tprintf("adreno8: GPU fault: RBBM_INT=%#x CP_GLOBAL=%#x\\n", interrupt, cp);'),
)


def main() -> int:
    mem_src = GPU_MEM.read_text()
    gpu_src = ADRENO8_GPU.read_text()
    with tempfile.TemporaryDirectory(prefix="adreno8-gpu-hardening-") as tmp:
        folder = Path(tmp)
        (folder / "sys").mkdir()
        (folder / "sys/annibale_llcc.h").write_text((DEV.parents[1] / "sys/annibale_llcc.h").read_text())

        res = run_cpp(build_memory_unit(mem_src), folder, "mem_prod")
        if res.returncode != 0:
            raise RuntimeError(res.stdout + res.stderr)
        print(res.stdout, end="")

        for label, before, after in MEM_MUTATIONS:
            assert mem_src.count(before) == 1, f"anchor mismatch: {label}"
            mut = run_cpp(build_memory_unit(mem_src.replace(before, after, 1)), folder, f"mem_{label}")
            assert mut.returncode != 0, f"mutation survived: {label}"
        print(f"AnnibaleGPUMemory mutations rejected: {len(MEM_MUTATIONS)}")

        res = run_gpu_c(gpu_src, folder, "gpu_prod")
        if res.returncode != 0:
            raise RuntimeError(res.stdout + res.stderr)
        print(res.stdout, end="")

        for label, before, after in GPU_MUTATIONS:
            assert gpu_src.count(before) == 1, f"anchor mismatch: {label}"
            mut = run_gpu_c(gpu_src.replace(before, after, 1), folder, f"gpu_{label}")
            assert mut.returncode != 0, f"mutation survived: {label}"
        print(f"adreno8_gpu mutations rejected: {len(GPU_MUTATIONS)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
