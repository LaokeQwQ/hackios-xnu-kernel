#!/usr/bin/env python3
"""Host ASan+UBSan unit test for fb_direct: the display's apps-SMMU domain and direct scanout.

Compiles MiniFramebufferDisplaySmmu.inc and MiniFramebufferDirect.inc (with the real
MiniFramebufferDpuScale.inc and MiniFramebufferIsland.h behind them) against a mock apps SMMU, a mock
MDSS register space and mock IOSurfaces, and checks:

  1. The SMMU domain: the splash region identity-mapped in 2 MB blocks, the highest free stage-1
     context bank claimed (referenced, configured and camera-retained banks skipped), every context
     register written as annibale_iris_hw.c has them on this SMMU plus ACTLR 1 and read-only pages,
     and an independent walk of the tables the code built translating 0xfc800000 to itself.
  2. Routing: only the stream matches that name SID 0x800 move to our bank, their other S2CR bits are
     kept, a global TLB sync follows, and unroute puts the bootloader's own back.
  3. Mapping: a scattered surface mapped page by page and a 2 MB-aligned continuous one in blocks,
     both translating; unmapping clears the descriptors and invalidates the bank's TLB.
  4. A direct flip: both VIG pipes pointed at the surface's own address, QSEED3LITE programmed from the
     surface's geometry, the flush issued, and the live scanout published with the surface's physical
     address for the loader's screenshots (zero when the pages are scattered).
  5. Surface lifetime: the surface a flip named is held until a second flip after it, the map cache
     evicts only surfaces no flip is using, and an idle surface is unmapped.
  6. Fallbacks: a multi-layer or partial swap leaves direct mode, after which the pipes read the splash
     buffers again; a format the pipes do not fetch never gets there.
  7. The island overlay: its bitmap is MiniFramebufferIsland.h's coverage as premultiplied black, the
     two pipes meet at the panel's seam, the mixer stage above the picture carries both, and unstaging
     puts the stage and CTL_FETCH_ACTIVE back.
  8. Quiesce: the frame on screen downscaled into the boot framebuffer, the overlay taken out, the pipes
     back on the boot framebuffer and the bootloader's context bank back under the display's streams.

When the window server may draw into a surface again is SwapWait's: test-fb-swap-wait.py.
"""
import os
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
INC_DIR = ROOT / "xnu/files/iokit/Kernel"


def flip_function(name):
    source = (INC_DIR / "MiniFramebufferFlip.inc").read_text()
    start = source.index(f"static void\n{name}(")
    return source[start:source.index("\n}", start) + 2]


HARNESS = r'''
#include <assert.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define FB_DIRECT_HOST_TEST 1
#define FB_DPU_SCALE_HOST_TEST 1

#define PAGE_SIZE 16384u
#define FOURCC(a, b, c, d) ((uint32_t)(a) << 24 | (uint32_t)(b) << 16 | (uint32_t)(c) << 8 | (uint32_t)(d))
#define NSEC_PER_USEC 1000ull
#define NSEC_PER_MSEC 1000000ull
#define NSEC_PER_SEC 1000000000ull

typedef uintptr_t vm_offset_t;
typedef size_t vm_size_t;
typedef uint64_t addr64_t;
typedef uint64_t IOByteCount;

static uint64_t gNow = 1000000000ull;
static uint64_t mach_absolute_time(void) { return gNow; }
static void absolutetime_to_nanoseconds(uint64_t a, uint64_t *out) { *out = a; }
static void nanoseconds_to_absolutetime(uint64_t a, uint64_t *out) { *out = a; }
/* the panel refreshes at 120 Hz while anything waits: INTF_FRAME_COUNT follows the clock */
static volatile uint32_t *gFrameCount;
static uint64_t gFrameResidue;
static void advance(uint64_t ns)
{
    gNow += ns;
    gFrameResidue += ns;
    while (gFrameCount != NULL && gFrameResidue >= 8333333ull) {
        (*gFrameCount)++;
        gFrameResidue -= 8333333ull;
    }
}
static void delay(uint32_t us) { advance((uint64_t)us * 1000ull); }
static void IOSleep(uint32_t ms) { advance((uint64_t)ms * NSEC_PER_MSEC); }
static unsigned gLogs;
static char gLastLog[512];
static void IOLog(const char *format, ...)
{
    va_list args;
    va_start(args, format);
    vsnprintf(gLastLog, sizeof(gLastLog), format, args);
    va_end(args);
    gLogs++;
}
static void annibale_tl(const char *format, ...) { (void)format; }

#define IONew(type, count) ((type *)calloc((count), sizeof(type)))
#define IODelete(ptr, type, count) free(ptr)
#define bzero(p, n) memset((p), 0, (n))

/* ---- the mock apps SMMU ------------------------------------------------------------------ */

#define MOCK_SMMU_WORDS (0x100000u / 4u)
static uint32_t gSmmu[MOCK_SMMU_WORDS];
static unsigned gSmmuWrites, gRouteLocked, gRouteLockDepth;
static uint32_t gCameraBank = 0xffffffffu;
static uint64_t gAtsPar;
static bool gAtsAnswers = true;
static uint32_t gFaultPending;          /* what the bank's FSR reads after a write that clears it */

static void annibale_apps_smmu_lock(void) { assert(gRouteLockDepth == 0); gRouteLockDepth++; gRouteLocked++; }
static void annibale_apps_smmu_unlock(void) { assert(gRouteLockDepth == 1); gRouteLockDepth--; }
static bool annibale_camera_smmu_bank_retained(uint32_t bank) { return bank == gCameraBank; }

/* 4 KB table pages out of a 16 KB "kernel page", as the kernel's arena does */
#define MOCK_ARENA_PAGES 8u
static uint8_t *gArenaPages[MOCK_ARENA_PAGES];
static uint64_t gArenaPagePa[MOCK_ARENA_PAGES];
static unsigned gArenaPageCount;
static uint64_t gNextArenaPa = 0x8000000000ull;         /* above 4 GB, as kernel memory is */
static unsigned gCleans;

static void fbs_clean(const void *at, size_t bytes) { (void)at; (void)bytes; gCleans++; }

static uint8_t *gArenaKva;
static uint64_t gArenaPa;
static uint32_t gArenaLeft;

static bool fbs_arena_take(uint8_t **kva, uint64_t *pa)
{
    if (gArenaLeft == 0) {
        if (gArenaPageCount >= MOCK_ARENA_PAGES) return false;
        uint8_t *page = (uint8_t *)calloc(1, PAGE_SIZE);
        if (page == NULL) return false;
        gArenaPages[gArenaPageCount] = page;
        gArenaPagePa[gArenaPageCount] = gNextArenaPa;
        gArenaKva = page;
        gArenaPa = gNextArenaPa;
        gNextArenaPa += PAGE_SIZE;
        gArenaPageCount++;
        gArenaLeft = PAGE_SIZE;
    }
    *kva = gArenaKva;
    *pa = gArenaPa;
    gArenaKva += 0x1000u;
    gArenaPa += 0x1000u;
    gArenaLeft -= 0x1000u;
    return true;
}

/* a physical address the test wrote a table at, as a pointer */
static uint64_t *table_at(uint64_t pa)
{
    for (unsigned i = 0; i < gArenaPageCount; i++) {
        if (pa >= gArenaPagePa[i] && pa < gArenaPagePa[i] + PAGE_SIZE) {
            return (uint64_t *)(void *)(gArenaPages[i] + (pa - gArenaPagePa[i]));
        }
    }
    return NULL;
}

static uint32_t fbs_rd(uint32_t off);
static void fbs_wr(uint32_t off, uint32_t value);
static vm_offset_t ml_io_map(vm_offset_t pa, vm_size_t size) { (void)pa; (void)size; return 1; }

/* An independent walk of the tables the code built: the page or block an IOVA lands in, 0 for none. */
static uint64_t walk(uint32_t cb_off, uint32_t iova, uint64_t *pte_out)
{
    uint64_t ttbr0 = (uint64_t)fbs_rd(cb_off + 0x020u) | ((uint64_t)fbs_rd(cb_off + 0x024u) << 32);
    uint64_t *l1 = table_at(ttbr0 & 0x0000fffffffff000ull);
    if (l1 == NULL) return 0;
    uint64_t e1 = l1[(iova >> 30) & 0x1ffu];
    if ((e1 & 3ull) != 3ull) return 0;
    uint64_t *l2 = table_at(e1 & 0x0000fffffffff000ull);
    if (l2 == NULL) return 0;
    uint64_t e2 = l2[(iova >> 21) & 0x1ffu];
    if ((e2 & 3ull) == 1ull) {
        if (pte_out) *pte_out = e2;
        return (e2 & 0x0000fffffffff000ull) + (iova & 0x1fffffu);
    }
    if ((e2 & 3ull) != 3ull) return 0;
    uint64_t *l3 = table_at(e2 & 0x0000fffffffff000ull);
    if (l3 == NULL) return 0;
    uint64_t e3 = l3[(iova >> 12) & 0x1ffu];
    if ((e3 & 3ull) != 3ull) return 0;
    if (pte_out) *pte_out = e3;
    return (e3 & 0x0000fffffffff000ull) + (iova & 0xfffu);
}

static uint32_t fbs_rd(uint32_t off)
{
    assert((off & 3u) == 0 && off / 4u < MOCK_SMMU_WORDS);
    return gSmmu[off / 4u];
}

static void fbs_wr(uint32_t off, uint32_t value)
{
    assert((off & 3u) == 0 && off / 4u < MOCK_SMMU_WORDS);
    gSmmuWrites++;
    gSmmu[off / 4u] = value;
    /* the hardware clears a sync's status, and answers an address translation request */
    if (off == 0x070u) {
        gSmmu[0x074u / 4u] = 0;
    }
    if (off >= 0x20000u && (off & 0xfffu) == 0x7f0u) {
        gSmmu[(off - 0x7f0u + 0x7f4u) / 4u] = 0;
    }
    if (off >= 0x20000u && (off & 0xfffu) == 0x058u) {
        gSmmu[off / 4u] = gFaultPending;        /* FSR records faults and is write-one-to-clear */
    }
    if (off >= 0x20000u && (off & 0xfffu) == 0x800u) {
        uint32_t cb_off = off & ~0xfffu;
        uint64_t pa = walk(cb_off, value, NULL);

        gAtsPar = pa != 0 ? pa : 1ull;          /* bit 0 set: the translation faulted */
        gSmmu[(cb_off + 0x050u) / 4u] = (uint32_t)gAtsPar;
        gSmmu[(cb_off + 0x054u) / 4u] = (uint32_t)(gAtsPar >> 32);
        gSmmu[(cb_off + 0x8f0u) / 4u] = gAtsAnswers ? 0u : 1u;
    }
}

/* ---- the mock MDSS register space, as test-fb-dpu-scale.py models it ---------------------- */

#define FLIP_MDP                0x1000u
#define FLIP_CTL(n)             (FLIP_MDP + 0x15000u + 0x1000u * (n))
#define FLIP_CTL_TOP            0x014
#define FLIP_CTL_FLUSH          0x018
#define FLIP_CTL_START          0x01c
#define FLIP_CTL_INTF_ACTIVE    0x0f4
#define FLIP_CTL_FETCH_ACTIVE   0x0fc
#define FLIP_CTL_FLUSH_CTL      (1u << 17)
#define FLIP_LM(n)              (FLIP_MDP + 0x44000u + 0x1000u * (n))
#define FLIP_INTF(n)            (FLIP_MDP + 0x34000u + 0x1000u * (n))
#define FLIP_INTF_FRAME_COUNT   0xac
#define FLIP_SSPP_SRC_SIZE      0x00
#define FLIP_SSPP_SRC_XY        0x08
#define FLIP_SSPP_OUT_SIZE      0x0c
#define FLIP_SSPP_OUT_XY        0x10
#define FLIP_SSPP_SRC0_ADDR     0x14
#define FLIP_SSPP_YSTRIDE0      0x24
#define FLIP_SSPP_SRC_FORMAT    0x30
#define FLIP_SSPP_OP_MODE       0x38
#define FLIP_SPLASH_PHYS        0xfc800000UL
#define FLIP_SPLASH_SIZE        0x2b00000UL
#define FLIP_PIPES              7u

static const struct {
    const char *name;
    uint32_t base;
    uint32_t flush;
} flipPipe[FLIP_PIPES] = {
    { "vig0", 0x4000, 1u << 0 }, { "vig1", 0x6000, 1u << 1 },
    { "vig2", 0x8000, 1u << 2 }, { "vig3", 0xa000, 1u << 18 },
    { "dma0", 0x24000, 1u << 11 }, { "dma1", 0x26000, 1u << 12 },
    { "dma2", 0x28000, 1u << 24 },
};

#define MOCK_MDSS_WORDS (0x60000u / 4u)
static uint32_t gMdss[MOCK_MDSS_WORDS];
static unsigned gMdssWrites;
static bool gFlushTaken = true;         /* the display takes a flush unless a test says otherwise */

static uint32_t flip_rd(uint32_t off)
{
    assert((off & 3u) == 0 && off / 4u < MOCK_MDSS_WORDS);
    return gMdss[off / 4u];
}

static void flip_wr(uint32_t off, uint32_t value)
{
    assert((off & 3u) == 0 && off / 4u < MOCK_MDSS_WORDS);
    gMdssWrites++;
    gMdss[off / 4u] = value;
    if (off == FLIP_CTL(0) + FLIP_CTL_FLUSH && gFlushTaken) {
        gMdss[off / 4u] = 0;                            /* taken at once */
        gMdss[(FLIP_INTF(1) + FLIP_INTF_FRAME_COUNT) / 4u]++;
    }
}

static uint8_t *gSplashA, *gSplashB;

static struct {
    vm_offset_t mdss, dispcc;
    uint32_t ctl, pipes, flush, intf;
    uint32_t offset[FLIP_PIPES];
    uint64_t pa[2];
    uint8_t *va[2];
    uint32_t bytes, slot_bytes, rows;
    int shown;
    bool ready, needStart, pending, drew;
    int32_t band0, band1, stale0, stale1;
    uint64_t flips, late;
    uint32_t pending_swap;
    uint64_t due;
    uint64_t taken;
    uint32_t taken_frame;
    bool taken_valid;
} flip;

static uint32_t gDpuScale = 1;
static uint32_t gFbDirect = 1, gFbPlanes = 0, gDim = 0;

static uint64_t gScanoutPa = ~0ull;
static int gExternal;
static int annibale_battery_external(void) { return gExternal; }
static uint32_t gScanoutW, gScanoutH, gScanoutStride, gScanoutFmt;

static void loader_set_scanout_mode(uint64_t pa, uint32_t w, uint32_t h, uint32_t stride, uint32_t fmt)
{
    gScanoutPa = pa;
    gScanoutW = w;
    gScanoutH = h;
    gScanoutStride = stride;
    gScanoutFmt = fmt;
}

static void loader_set_scanout_pa(uint64_t pa) { loader_set_scanout_mode(pa, 0, 0, 0, 0); }

static bool flip_taken(uint32_t limit_us, bool may_sleep)
{
    (void)may_sleep;
    for (uint32_t waited = 0; waited <= limit_us; waited += 50) {
        if ((flip_rd(FLIP_CTL(flip.ctl) + FLIP_CTL_FLUSH) & flip.flush) == 0) {
            flip.taken = mach_absolute_time();
            flip.taken_frame = flip_rd(FLIP_INTF(flip.intf) + FLIP_INTF_FRAME_COUNT);
            flip.taken_valid = true;
            return true;
        }
        delay(50);
    }
    return false;
}

static void latched(void)
{
    assert(flip.pending && flip_taken(40000, true));
    flip.pending = false;
}

/* ---- layer mixer registers, as MiniFramebufferDim.inc names them -------------------------- */

#define DIM_LMS                 8u
#define DIM_LM_BG_SRC_SEL       0x14
#define DIM_LM_STAGES           11u
#define DIM_LM_STAGE(s)         (0x40u + 0x30u * (s))
#define DIM_STAGE_OP            0x00
#define DIM_STAGE_SRC_SEL       0x04
#define DIM_STAGE_CONST_ALPHA   0x08
#define DIM_CTL_LAYER_ACTIVE    0x130

static const uint32_t dimFlush[DIM_LMS] = { 1u << 6, 1u << 7, 1u << 8, 1u << 9, 1u << 10, 1u << 20, 1u << 21, 1u << 27 };

static inline bool dim_has_pipe(uint32_t sel)
{
    return (sel & 0xc0) != 0xc0 || (sel >> 8 & 0xc0) != 0xc0;
}

/* ---- mock IOSurfaces and the memory they are made of -------------------------------------- */

struct minisurf_result {
    uint32_t width, height, bytesPerRow, pixelFormat, planeCount, offset, allocSize;
    uint16_t bytesPerElement;
};

class IOBufferMemoryDescriptor {
public:
    static IOBufferMemoryDescriptor *inTaskWithOptions(uint32_t task, uint32_t options, uint64_t bytes,
                                                       uint64_t align);
    uint8_t *bytes;
    uint64_t capacity;
    uint64_t pa;                        /* the first segment */
    uint64_t segment;                   /* its length: capacity for continuous memory */
    int retains;
    uint8_t *getBytesNoCopy(void) { return bytes; }
    uint64_t getCapacity(void) { return capacity; }
    addr64_t getPhysicalSegment(uint64_t at, IOByteCount *length)
    {
        uint64_t left = capacity - at;
        uint64_t run = segment - (at % segment);
        if (run > left) run = left;
        if (length != NULL) *length = run;
        return pa + at;
    }
    void release(void) { retains--; }
};

class MiniIOSurface {
public:
    uint32_t sid;
    struct minisurf_result info;
    IOBufferMemoryDescriptor *memory;
    void *client;
    void *backing;
    uint8_t *kbase;
    uint32_t holders;
    uint8_t *pixels(void) { return kbase + PAGE_SIZE + info.offset; }
};

#define MOCK_SURFACES 8u
static MiniIOSurface *gSurfaces[MOCK_SURFACES];

static MiniIOSurface *MiniIOSurfaceCopy(uint32_t sid)
{
    for (unsigned i = 0; i < MOCK_SURFACES; i++) {
        if (gSurfaces[i] != NULL && gSurfaces[i]->sid == sid) {
            gSurfaces[i]->holders++;
            return gSurfaces[i];
        }
    }
    return NULL;
}

static void MiniIOSurfaceDrop(MiniIOSurface *s) { assert(s != NULL && s->holders > 0); s->holders--; }

#define OSSafeReleaseNULL(p) do { if ((p) != NULL) { (p)->release(); (p) = NULL; } } while (0)

static MiniIOSurface *make_surface(unsigned slot, uint32_t sid, uint32_t w, uint32_t h, uint32_t fmt,
                                   uint64_t pa, uint64_t segment)
{
    MiniIOSurface *s = (MiniIOSurface *)calloc(1, sizeof(MiniIOSurface));
    IOBufferMemoryDescriptor *m = (IOBufferMemoryDescriptor *)calloc(1, sizeof(IOBufferMemoryDescriptor));
    uint32_t stride = ((w * 4u) + 63u) & ~63u;
    uint64_t capacity = PAGE_SIZE + (((uint64_t)stride * h + PAGE_SIZE - 1) & ~(uint64_t)(PAGE_SIZE - 1));

    m->capacity = capacity;
    m->pa = pa;
    m->segment = segment != 0 ? segment : capacity;
    m->retains = 1;
    m->bytes = (uint8_t *)calloc(1, capacity);
    s->sid = sid;
    s->memory = m;
    s->kbase = m->bytes;
    s->holders = 1;
    s->info.width = w;
    s->info.height = h;
    s->info.bytesPerRow = stride;
    s->info.pixelFormat = fmt;
    s->info.bytesPerElement = 4;
    s->info.allocSize = (uint32_t)(capacity - PAGE_SIZE);
    gSurfaces[slot] = s;
    return s;
}

static uint32_t kernel_task;
#define kIODirectionInOut 1
#define kIOMemoryPhysicallyContiguous 2
#define kIOMemoryKernelUserShared 4

static IOBufferMemoryDescriptor *gIslandMemory;
static uint64_t gNextOverlayPa = 0x9000000000ull;

/* Contiguous overlay buffers (island and DMA0 HUD) allocated by the code under test. */
IOBufferMemoryDescriptor *IOBufferMemoryDescriptor::inTaskWithOptions(uint32_t task, uint32_t options,
                                                                      uint64_t bytes, uint64_t align)
{
    (void)task; (void)options; (void)align;
    IOBufferMemoryDescriptor *m = (IOBufferMemoryDescriptor *)calloc(1, sizeof(IOBufferMemoryDescriptor));
    m->capacity = bytes;
    m->segment = bytes;
    m->pa = gNextOverlayPa;
    gNextOverlayPa += (bytes + 0x100000ull) & ~0xfffffull;
    m->retains = 1;
    m->bytes = (uint8_t *)calloc(1, bytes);
    gIslandMemory = m;
    return m;
}

/* MiniFramebufferFlip.inc's, with the direct path's address where it has one */
static uint64_t fbd_scanout_base(uint64_t splash);
static uint32_t fbd_hud_take_pending_flush(void);

static void flip_program(int which)
{
    uint64_t base = fbd_scanout_base(flip.pa[which]);

    for (unsigned p = 0; p < FLIP_PIPES; p++) {
        if (flip.pipes & (1u << p)) {
            flip_wr(FLIP_MDP + flipPipe[p].base + FLIP_SSPP_SRC0_ADDR, (uint32_t)(base + flip.offset[p]));
        }
    }
    uint32_t hud_flush = fbd_hud_take_pending_flush();
    flip_wr(FLIP_CTL(flip.ctl) + FLIP_CTL_FLUSH, flip.flush | hud_flush);
    if (flip.needStart) {
        flip_wr(FLIP_CTL(flip.ctl) + FLIP_CTL_START, 1);
    }
}

#include "MiniFramebufferIsland.h"
#include "MiniFramebufferDpuScale.inc"
#include "MiniFramebufferDisplaySmmu.inc"
/* The host owns normal RAM, not the device's scanout aperture. */
#if !defined(__aarch64__) && !defined(__arm64__)
#define __builtin_arm_dsb(scope) __atomic_thread_fence(__ATOMIC_SEQ_CST)
#endif
#include "MiniFramebufferDirect.inc"
''' + flip_function("flip_point") + "\n" + flip_function("flip_present") + r'''

/* ---- the state the kernel's flip_start() leaves, as the K90's loader does --------------- */

#define PANEL_W 1156u
#define PANEL_H 2510u
#define DISPLAY_W 1206u
#define DISPLAY_H 2622u

static void seed_mdss(void)
{
    memset(gMdss, 0, sizeof(gMdss));
    gMdssWrites = 0;
    gFlushTaken = true;
    const uint32_t half = (PANEL_H << 16) | (PANEL_W / 2u);
    for (unsigned p = 0; p < 2; p++) {
        uint32_t b = FLIP_MDP + flipPipe[p].base;
        gMdss[(b + FLIP_SSPP_SRC_SIZE) / 4u] = half;
        gMdss[(b + FLIP_SSPP_SRC_XY) / 4u] = p == 0 ? 0u : PANEL_W / 2u;
        gMdss[(b + FLIP_SSPP_OUT_SIZE) / 4u] = half;
        gMdss[(b + FLIP_SSPP_OUT_XY) / 4u] = p == 0 ? 0u : PANEL_W / 2u;
        gMdss[(b + FLIP_SSPP_YSTRIDE0) / 4u] = PANEL_W * 4u;
        gMdss[(b + FLIP_SSPP_SRC_FORMAT) / 4u] = 0x000237ffu;
        gMdss[(b + FLIP_SSPP_SRC_UNPACK_PATTERN) / 4u] = 0x03020001u;
        gMdss[(b + FLIP_SSPP_OP_MODE) / 4u] = 0x80000000u;
    }
    /* ctl0 drives INTF_1 with lm0 and lm1, each with the picture in stage 5 (kernel-12377-rate11-w3) */
    gMdss[(FLIP_CTL(0) + FLIP_CTL_INTF_ACTIVE) / 4u] = 0x2u;
    gMdss[(FLIP_CTL(0) + FLIP_CTL_FETCH_ACTIVE) / 4u] = 0x30000u;
    gMdss[(FLIP_CTL(0) + FBD_CTL_PIPE_ACTIVE) / 4u] = 0x30000u;
    gMdss[(FLIP_MDP + flipPipe[0].base + 0x74u) / 4u] = 0x112233u;
    gMdss[(FLIP_CTL(0) + DIM_CTL_LAYER_ACTIVE) / 4u] = 0x3u;
    for (unsigned n = 0; n < 2; n++) {
        for (unsigned s = 0; s < DIM_LM_STAGES; s++) {
            gMdss[(FLIP_LM(n) + DIM_LM_STAGE(s) + DIM_STAGE_SRC_SEL) / 4u] = 0xc0c0u;
        }
        gMdss[(FLIP_LM(n) + DIM_LM_STAGE(5) + DIM_STAGE_SRC_SEL) / 4u] = 0x4140u;
        gMdss[(FLIP_LM(n) + DIM_LM_STAGE(5) + DIM_STAGE_OP) / 4u] = 0x400u;
        gMdss[(FLIP_LM(n) + DIM_LM_STAGE(5) + DIM_STAGE_CONST_ALPHA) / 4u] = 0xffff0000u;
    }
    gMdss[(FLIP_INTF(1) + FLIP_INTF_FRAME_COUNT) / 4u] = 1947u;
    gFrameCount = &gMdss[(FLIP_INTF(1) + FLIP_INTF_FRAME_COUNT) / 4u];

    memset(&flip, 0, sizeof(flip));
    flip.mdss = 1;
    flip.ctl = 0;
    flip.intf = 1;
    flip.pipes = 0x3u;
    flip.flush = flipPipe[0].flush | flipPipe[1].flush | FLIP_CTL_FLUSH_CTL;
    flip.pa[0] = FLIP_SPLASH_PHYS;
    flip.pa[1] = FLIP_SPLASH_PHYS + FLIP_DPU_SCALE_SLOT_BYTES;
    flip.va[0] = gSplashA;
    flip.va[1] = gSplashB;
    flip.bytes = PANEL_W * 4u * PANEL_H;
    flip.slot_bytes = FLIP_DPU_SCALE_SLOT_BYTES;
    flip.rows = PANEL_H;
    flip.ready = true;
    dpu_scale_init();
    assert(dpuScale.capable);
}

/* 84 context banks from 4, 64 stream matches, 4 KB pages, the display handed over at slot 3 */
static void seed_smmu(void)
{
    memset(gSmmu, 0, sizeof(gSmmu));
    gSmmuWrites = 0;
    gArenaPageCount = 0;
    gArenaLeft = 0;
    gNextArenaPa = 0x8000000000ull;
    gSmmu[0x020u / 4u] = (1u << 30) | (1u << 27) | (1u << 26) | 64u;     /* S1TS, SMS, ATOSNS, 64 matches */
    gSmmu[0x024u / 4u] = (4u << 28) | (4u << 16) | 84u;                  /* 32 pages, first_s1 4, 84 banks */
    gSmmu[0x028u / 4u] = 0x1000u;
    /* the bootloader's own display bank (1) and a few other streams in use */
    gSmmu[(0x800u + 4u * 3u) / 4u] = (1u << 31) | (0x0002u << 16) | 0x800u;
    gSmmu[(0xc00u + 4u * 3u) / 4u] = (3u << 8) | 1u;
    gSmmu[(0x800u + 4u * 5u) / 4u] = (1u << 31) | 0x1001u;
    gSmmu[(0xc00u + 4u * 5u) / 4u] = (3u << 8) | 82u;
    gSmmu[0x1000u / 4u + 1u] = 0x1f300u;                                 /* bank 1: the display's, in use */
    gSmmu[0x1800u / 4u + 1u] = 1u;
    gSmmu[0x1000u / 4u + 82u] = 0x1f300u;                                /* bank 82: the audio bypass domain */
    gSmmu[0x1800u / 4u + 82u] = 1u;
    memset(&fbs, 0, sizeof(fbs));
    fbs.base = 1;
}

static void reset_all(void)
{
    memset(&fbd, 0, sizeof(fbd));
    gNextOverlayPa = 0x9000000000ull;
    for (unsigned i = 0; i < MOCK_SURFACES; i++) gSurfaces[i] = NULL;
    seed_smmu();
    seed_mdss();
    fbd_display_size(DISPLAY_W, DISPLAY_H);
    gScanoutPa = ~0ull;
}

/* ---- 1 and 2: the domain and the routing ------------------------------------------------- */

static void test_domain(void)
{
    reset_all();
    assert(fbs_start(FLIP_SPLASH_PHYS, FLIP_SPLASH_SIZE));

    /*
     * The highest free stage-1 bank: of 84 banks, 83 is banks - 1 (the shared bypass domain audio and
     * PCIe use), 82 is configured already in this fixture, so 81 is the one.
     */
    assert(fbs.cb == 81u);
    assert(fbs.cb_off == (32u + 81u) * 0x1000u);
    assert(fbs.slot_count == 1 && fbs.slots[0] == 3);
    assert(fbs.saved_s2cr[0] == ((3u << 8) | 1u));

    /* every context register, as annibale_iris_hw.c has them on this SMMU, plus ACTLR 1 */
    assert(fbs_rd(0x1000u + 4u * fbs.cb) == 0x1f300u);
    assert(fbs_rd(0x1800u + 4u * fbs.cb) == 1u);
    assert(fbs_rd(fbs.cb_off + 0x000u) == 0x27u);
    assert(fbs_rd(fbs.cb_off + 0x004u) == 1u);
    assert(fbs_rd(fbs.cb_off + 0x010u) == 0x00038011u);
    assert(fbs_rd(fbs.cb_off + 0x030u) == 0x00803519u);
    assert(fbs_rd(fbs.cb_off + 0x038u) == 0xf404ff44u);
    assert(fbs_rd(fbs.cb_off + 0x03cu) == 0u);
    uint64_t ttbr0 = (uint64_t)fbs_rd(fbs.cb_off + 0x020u) | ((uint64_t)fbs_rd(fbs.cb_off + 0x024u) << 32);
    assert((ttbr0 >> 48) == fbs.cb && (ttbr0 & 0x0000ffffffffffffull) == fbs.root_pa);

    /*
     * The splash region identity-mapped read-only and non-cacheable: 2 MB blocks as far as they go
     * (43 MB is 21 of them) and 4 KB pages for the last megabyte, so nothing outside the region is
     * mapped at all.
     */
    assert(fbs.mapped_blocks == FLIP_SPLASH_SIZE / 0x200000u);
    assert(fbs.mapped_pages == (FLIP_SPLASH_SIZE % 0x200000u) / 0x1000u);
    assert(walk(fbs.cb_off, (uint32_t)(FLIP_SPLASH_PHYS + FLIP_SPLASH_SIZE), NULL) == 0);
    for (uint64_t at = 0; at < FLIP_SPLASH_SIZE; at += 0x100000u) {
        uint64_t pte = 0;
        uint64_t pa = walk(fbs.cb_off, (uint32_t)(FLIP_SPLASH_PHYS + at), &pte);
        assert(pa == FLIP_SPLASH_PHYS + at);
        assert((pte & (1ull << 7)) != 0);                   /* AP[2]: the display never writes */
        assert(((pte >> 2) & 7ull) == 0);                   /* MAIR index 0: Normal non-cacheable */
    }
    /* ... and the hardware agrees */
    assert(fbs_translate(FLIP_SPLASH_PHYS) == FLIP_SPLASH_PHYS);
    assert(fbs_translate(0x40000000u) == 0);                /* nothing is mapped there */

    /* routing keeps the other S2CR bits and puts the bootloader's bank back */
    assert(fbs_route());
    assert(fbs_rd(0xc00u + 4u * 3u) == ((3u << 8) | fbs.cb));
    assert(fbs_rd(0xc00u + 4u * 5u) == ((3u << 8) | 82u));   /* another driver's stream is untouched */
    assert(fbs_unroute(false));
    assert(fbs_rd(0xc00u + 4u * 3u) == ((3u << 8) | 1u));
    assert(fbs_route());
    printf("  [PASS] the display's context bank, its tables and its stream matches\n");
}

static void test_bank_choice(void)
{
    /* a stream match translates through 81 and the camera keeps 80: 79 is taken */
    reset_all();
    gCameraBank = 80u;
    gSmmu[(0x800u + 4u * 7u) / 4u] = (1u << 31) | 0x1940u;
    gSmmu[(0xc00u + 4u * 7u) / 4u] = (3u << 8) | 81u;
    assert(fbs_start(FLIP_SPLASH_PHYS, FLIP_SPLASH_SIZE));
    assert(fbs.cb == 79u);
    gCameraBank = 0xffffffffu;

    /* no stream match for the display: nothing is touched */
    reset_all();
    gSmmu[(0x800u + 4u * 3u) / 4u] = 0;
    gSmmu[(0xc00u + 4u * 3u) / 4u] = 0;
    uint32_t before = gSmmuWrites;
    assert(!fbs_start(FLIP_SPLASH_PHYS, FLIP_SPLASH_SIZE));
    assert(gSmmuWrites == before && fbs.failed && !fbs.owned);
    printf("  [PASS] banks in use are skipped and a display without a match is left alone\n");
}

/* ---- 3: mapping surfaces ----------------------------------------------------------------- */

static void test_mapping(void)
{
    reset_all();
    assert(fbs_start(FLIP_SPLASH_PHYS, FLIP_SPLASH_SIZE) && fbs_route());

    /* a continuous surface, 2 MB aligned: blocks where they fit, pages for the tail */
    MiniIOSurface *a = make_surface(0, 1, DISPLAY_W, DISPLAY_H, FLIP_FOURCC_BGRA, 0x200000000ull, 0);
    uint32_t iova = fbd_surface_iova(a, gNow);
    assert(iova == FBD_IOVA_BASE);
    assert(fbs.mapped_blocks >= FLIP_SPLASH_SIZE / 0x200000u + 6u);
    for (uint64_t at = 0; at < a->memory->getCapacity(); at += 0x1000u) {
        uint64_t pte = 0;
        assert(walk(fbs.cb_off, (uint32_t)(iova + at), &pte) == 0x200000000ull + at);
        assert(((pte >> 2) & 7ull) == 1ull);            /* MAIR index 1: Normal write-back */
    }
    assert(a->holders == 2);                            /* the maker's and the map's */

    /* a scattered one: 16 KB segments, pages only */
    MiniIOSurface *b = make_surface(1, 2, DISPLAY_W, DISPLAY_H, FLIP_FOURCC_BGRA, 0x300000000ull, PAGE_SIZE);
    uint32_t pages_before = fbs.mapped_pages;
    uint32_t iova_b = fbd_surface_iova(b, gNow);
    assert(iova_b == FBD_IOVA_BASE + FBD_IOVA_SLOT);
    assert(fbs.mapped_pages == pages_before + b->memory->getCapacity() / 0x1000u);
    assert(walk(fbs.cb_off, iova_b + 0x5000u, NULL) == 0x300000000ull + 0x5000u);

    /* unmapping clears the descriptors and gives the addresses back */
    fbd_unmap_entry(&fbd.maps[1]);
    assert(walk(fbs.cb_off, iova_b + 0x5000u, NULL) == 0);
    assert(b->holders == 1);
    /* A 2 MB-aligned continuous surface reusing a slot whose L2 entry already holds an L3 table
     * must fall back to 4 KB pages cleanly instead of failing fbs_map_block(). */
    MiniIOSurface *c = make_surface(2, 3, DISPLAY_W, DISPLAY_H, FLIP_FOURCC_BGRA, 0x400000000ull, 0);
    uint32_t iova_c = fbd_surface_iova(c, gNow);
    assert(iova_c == FBD_IOVA_BASE + FBD_IOVA_SLOT);
    assert(walk(fbs.cb_off, iova_c, NULL) == 0x400000000ull);
    assert(walk(fbs.cb_off, iova_c + 0x200000u - 0x1000u, NULL) == 0x400000000ull + 0x200000u - 0x1000u);
    fbd_unmap_entry(&fbd.maps[1]);
    assert(fbd_surface_iova(b, gNow) == FBD_IOVA_BASE + FBD_IOVA_SLOT);
    printf("  [PASS] continuous, scattered and L3-fallback surfaces mapped, translated and unmapped\n");
}

/* ---- 4, 5 and 6: flips, lifetime and fallbacks ------------------------------------------- */

static const int32_t whole_src[4] = { 0, 0, (int32_t)DISPLAY_W, (int32_t)DISPLAY_H };
static const int32_t whole_dst[4] = { 0, 0, (int32_t)DISPLAY_W, (int32_t)DISPLAY_H };

static void test_split_input(void)
{
    /* A whole surface or a crop can be narrower than the logical display by one pixel. */
    const int32_t width = DISPLAY_W - 1;
    for (unsigned crop = 0; crop < 2; crop++) {
        reset_all();
        MiniIOSurface *s = make_surface(0, 1, width + crop, DISPLAY_H,
            crop ? FLIP_FOURCC_L10R : FLIP_FOURCC_BGRA, 0x200000000ull, 0);
        const int32_t src[4] = { (int32_t)crop, 0, width, DISPLAY_H };
        bool direct = fbd_show(s, src, whole_dst, DISPLAY_W, DISPLAY_H, PANEL_W, PANEL_H, 12);
        assert(direct == !crop);
        if (crop) {
            assert(flip_dpu_scale_draw(gSplashA, s->pixels(), DISPLAY_W, DISPLAY_H,
                s->info.bytesPerRow, s->info.pixelFormat, 1, 0, width, DISPLAY_H,
                0, 0, PANEL_W, PANEL_H, PANEL_W, PANEL_H));
        }
        const uint32_t left = FLIP_MDP + flipPipe[0].base, right = FLIP_MDP + flipPipe[1].base;
        /* The last sample at x=601.479 uses column 602, which also starts the right pipe,
         * plus 4-column cross-seam SW_PIX_EXT overfetch so QSEED3 never clamps at the split. */
        assert((flip_rd(left + FLIP_SSPP_SRC_SIZE) & 0xffff) == 603);
        assert(flip_rd(left + FLIP_SSPP_SW_PIX_EXT_C0_LR) == (4u << 24));
        assert((flip_rd(left + FLIP_SSPP_SW_PIX_EXT_C0_REQ) & 0xffff) == 607);
        assert((flip_rd(left + FLIP_QSEED3_OFFSET + FLIP_QSEED3_SRC_SIZE_Y_RGB_A) & 0xffff) == 607);
        assert((flip_rd(right + FLIP_SSPP_SRC_XY) & 0xffff) == 602);
        assert(flip_rd(right + FLIP_SSPP_SW_PIX_EXT_C0_LR) == (4u << 8));
        assert((flip_rd(right + FLIP_SSPP_OUT_XY) & 0xffff) == 578);
    }
    puts("  [PASS] direct and cropped surfaces provide both source taps at the split");
}

static void test_flips(void)
{
    reset_all();
    MiniIOSurface *a = make_surface(0, 1, DISPLAY_W, DISPLAY_H, FLIP_FOURCC_BGRA, 0x200000000ull, 0);
    MiniIOSurface *b = make_surface(1, 2, DISPLAY_W, DISPLAY_H, FLIP_FOURCC_BGRA, 0x280000000ull, 0);

    if (!fbd_show(a, whole_src, whole_dst, DISPLAY_W, DISPLAY_H, PANEL_W, PANEL_H, 11)) {
        printf("  fbd_show refused: ready=%u failed=%u island=%u routed=%u owned=%u log=%s\n",
               fbd.ready, fbd.failed, fbd.island, fbs.routed, fbs.owned, gLastLog);
        assert(false);
    }
    assert(fbd.ready && fbd_active() && fbd.island);
    uint64_t base = FBD_IOVA_BASE + PAGE_SIZE;
    assert(flip_rd(FLIP_MDP + flipPipe[0].base + FLIP_SSPP_SRC0_ADDR) == base);
    assert(flip_rd(FLIP_MDP + flipPipe[1].base + FLIP_SSPP_SRC0_ADDR) == base);
    /* the surface's own geometry drives the scaler, and its pixels are what the loader reads */
    assert(dpuScale.active && dpuScale.src_w == DISPLAY_W && dpuScale.src_h == DISPLAY_H);
    assert(flip_rd(FLIP_MDP + flipPipe[0].base + FLIP_SSPP_SRC_SIZE) == ((DISPLAY_H << 16) | 603u));
    assert(flip_rd(FLIP_MDP + flipPipe[0].base + FLIP_SSPP_YSTRIDE0) == a->info.bytesPerRow);
    /* the loader reads splash memory only: a still frame is copied there while something is on the USB port */
    unsigned waiting = 1;
    memset((void *)a->pixels(), 0x5a, 4096);
    gExternal = 0;
    assert(fbd_mirror_due() == 0);
    gExternal = 1;
    assert(fbd_mirror_due() == gNow + FBD_MIRROR_AFTER_MS * NSEC_PER_MSEC);
    fbd_mirror(&waiting);
    assert(gScanoutPa == ~0ull && fbd_mirror_due() != 0);       /* a swap was waiting: nothing copied, still due */
    waiting = 0;
    fbd_mirror(&waiting);
    assert(memcmp(flip.va[flip.shown], a->pixels(), (size_t)a->info.bytesPerRow * DISPLAY_H) == 0);
    assert(gScanoutPa == flip.pa[flip.shown] && gScanoutW == DISPLAY_W && gScanoutH == DISPLAY_H);
    assert(fbd_mirror_due() == 0);                              /* the same frame is not copied twice */
    assert(gScanoutStride == a->info.bytesPerRow && gScanoutFmt == FLIP_FOURCC_BGRA);
    {
        /* frames every 33 ms never stand still for 40: the copy is due a second after the first of them all the same */
        uint64_t began = gNow, shown = fbd.shown;
        unsigned frames = 0;
        do {
            gNow += 33 * NSEC_PER_MSEC;
            fbd.shown++;
            frames++;
            assert(frames < 40);
        } while (fbd_mirror_due() > gNow);
        assert(gNow - began >= FBD_MIRROR_APART_MS * NSEC_PER_MSEC);
        waiting = 1;
        fbd_mirror(&waiting);                                   /* given up: tried again a second later, not at once */
        assert(fbd.mirrored != fbd.shown && fbd_mirror_due() > gNow);
        waiting = 0;
        fbd_mirror(&waiting);
        assert(fbd.mirrored == fbd.shown && fbd_mirror_due() == 0);
        fbd.shown = fbd.mirrored = shown;
        gNow = began;
        fbd.mirroredAt = began;
    }
    assert(flip.pending && flip.pending_swap == 11);
    assert(fbd.current == a && fbd.previous == NULL);

    latched();

    /* the next swap names the other surface; the one before it stays mapped until that flip latches */
    gNow += 8 * NSEC_PER_MSEC;
    assert(fbd_show(b, whole_src, whole_dst, DISPLAY_W, DISPLAY_H, PANEL_W, PANEL_H, 12));
    assert(fbd.current == b && fbd.previous == a);
    assert(flip_rd(FLIP_MDP + flipPipe[0].base + FLIP_SSPP_SRC0_ADDR) == FBD_IOVA_BASE + FBD_IOVA_SLOT + PAGE_SIZE);
    assert(flip.stale0 == 0 && flip.stale1 == (int32_t)flip.rows);
    latched();

    /* a third and fourth surface fit; a fifth evicts the oldest that no flip is using */
    MiniIOSurface *c = make_surface(2, 3, DISPLAY_W, DISPLAY_H, FLIP_FOURCC_BGRA, 0x300000000ull, 0);
    MiniIOSurface *d = make_surface(3, 4, DISPLAY_W, DISPLAY_H, FLIP_FOURCC_BGRA, 0x380000000ull, 0);
    MiniIOSurface *e = make_surface(4, 5, DISPLAY_W, DISPLAY_H, FLIP_FOURCC_BGRA, 0x400000000ull, 0);
    assert(fbd_surface_iova(c, gNow) != 0);
    assert(fbd_surface_iova(d, gNow + 1) != 0);
    uint64_t evictions = fbd.evictions;
    assert(fbd_surface_iova(e, gNow + 2) != 0);
    assert(fbd.evictions == evictions + 1);
    assert(c->holders == 1);                            /* the oldest that no flip is using was let go */
    assert(b->holders == 2 && fbd.current == b);        /* the one on the panel is never evicted */
    assert(a->holders == 2 && fbd.previous == a);       /* ... nor the one before it: its flip may still be out */

    /* one that no frame has come from for a second is unmapped */
    gNow += 2 * NSEC_PER_SEC;
    fbd_trim(gNow);
    assert(c->holders == 1 && d->holders == 1 && e->holders == 1);
    assert(b->holders == 2 && a->holders == 2);
    printf("  [PASS] direct flips, the scanout the loader is told about and the surfaces' lifetime\n");
}

static void test_fallbacks(void)
{
    reset_all();
    MiniIOSurface *a = make_surface(0, 1, DISPLAY_W, DISPLAY_H, FLIP_FOURCC_BGRA, 0x200000000ull, 0);
    assert(fbd_show(a, whole_src, whole_dst, DISPLAY_W, DISPLAY_H, PANEL_W, PANEL_H, 1));
    latched();
    assert(fbd_active());

    /* The old address is still on the pipes when a new surface fails to map. */
    uint32_t address = flip_rd(FLIP_MDP + flipPipe[0].base + FLIP_SSPP_SRC0_ADDR);
    MiniIOSurface *wrapped = make_surface(2, 3, DISPLAY_W, DISPLAY_H, FLIP_FOURCC_BGRA, 0x380000000ull, 0);
    wrapped->client = (void *)1;
    gNow += FBD_MAP_IDLE_NS + 1;
    assert(!fbd_show(wrapped, whole_src, whole_dst, DISPLAY_W, DISPLAY_H, PANEL_W, PANEL_H, 2));
    assert(walk(fbs.cb_off, address, NULL) == a->memory->pa + PAGE_SIZE);
    assert(a->holders == 2);
    flip_present(2);  /* no pixels drawn, so the same surface stays on screen */
    assert(fbd_active() && !flip.pending);

    const int32_t part_dst[4] = { 0, 0, (int32_t)DISPLAY_W, (int32_t)DISPLAY_H / 2 };
    assert(!fbd_show(a, whole_src, part_dst, DISPLAY_W, DISPLAY_H, PANEL_W, PANEL_H, 3));
    flip.drew = true;
    flip_present(3);
    assert(!fbd_active() && fbd.fallbacks == 1);
    assert(flip_rd(FLIP_MDP + flipPipe[0].base + FLIP_SSPP_SRC0_ADDR) == (uint32_t)flip.pa[1]);
    fbd_trim(gNow);
    assert(walk(fbs.cb_off, address, NULL) == a->memory->pa + PAGE_SIZE);
    latched();

    /* back to a whole frame, then a format the pipes do not fetch */
    assert(fbd_show(a, whole_src, whole_dst, DISPLAY_W, DISPLAY_H, PANEL_W, PANEL_H, 4));
    latched();
    MiniIOSurface *yuv = make_surface(1, 2, DISPLAY_W, DISPLAY_H, FOURCC('4', '2', '0', 'v'), 0x300000000ull, 0);
    yuv->info.planeCount = 2;
    yuv->info.bytesPerElement = 1;
    assert(!fbd_show(yuv, whole_src, whole_dst, DISPLAY_W, DISPLAY_H, PANEL_W, PANEL_H, 5));
    flip.drew = true;
    flip_present(5);
    assert(!fbd_active());
    latched();

    /* l10r is fetched, with the 10-bit format bit set */
    MiniIOSurface *wide = make_surface(3, 4, DISPLAY_W, DISPLAY_H, FLIP_FOURCC_L10R, 0x400000000ull, 0);
    gNow += FBD_MAP_IDLE_NS + 1;
    assert(fbd_show(wide, whole_src, whole_dst, DISPLAY_W, DISPLAY_H, PANEL_W, PANEL_H, 6));
    assert(walk(fbs.cb_off, address, NULL) == 0 && a->holders == 1);
    assert((flip_rd(FLIP_MDP + flipPipe[0].base + FLIP_SSPP_SRC_FORMAT) & (1u << 14)) != 0);
    printf("  [PASS] partial, multi-plane, wrapped and 10-bit swaps\n");
}

/* ---- 7: the island overlay --------------------------------------------------------------- */

static void test_island(void)
{
    reset_all();
    MiniIOSurface *a = make_surface(0, 1, DISPLAY_W, DISPLAY_H, FLIP_FOURCC_BGRA, 0x200000000ull, 0);
    assert(fbd_show(a, whole_src, whole_dst, DISPLAY_W, DISPLAY_H, PANEL_W, PANEL_H, 1));
    assert(fbd.island && fbd_island_masked());

    /* the bitmap is the island's coverage as premultiplied black */
    struct fb_island_shape shape;
    assert(fb_island_shape_for_display(DISPLAY_W, DISPLAY_H, &shape));
    for (int32_t y = 0; y < fbd.islandH; y += 7) {
        const uint32_t *row = (const uint32_t *)(const void *)(fbd.islandBits + (size_t)y * fbd.islandStride);
        for (int32_t x = 0; x < fbd.islandW; x += 5) {
            uint8_t cover = fb_island_cover(&shape, DISPLAY_W, DISPLAY_H, PANEL_W, PANEL_H,
                                            fbd.islandX0 + x, fbd.islandY0 + y);
            assert(row[x] == ((uint32_t)cover << 24));
        }
    }
    /* the two pipes meet at the panel's seam and together cover the island */
    uint32_t seam = dpuScale.dst_w[0];
    uint32_t left = FLIP_MDP + flipPipe[2].base, right = FLIP_MDP + flipPipe[3].base;
    assert((flip_rd(left + FLIP_SSPP_OUT_XY) & 0xffffu) == (uint32_t)fbd.islandX0);
    assert((flip_rd(left + FLIP_SSPP_OUT_SIZE) & 0xffffu) == seam - (uint32_t)fbd.islandX0);
    assert((flip_rd(right + FLIP_SSPP_OUT_XY) & 0xffffu) == seam);
    assert((flip_rd(right + FLIP_SSPP_OUT_SIZE) & 0xffffu) ==
           (uint32_t)(fbd.islandX0 + fbd.islandW) - seam);
    assert((flip_rd(left + FLIP_SSPP_OUT_XY) >> 16) == (uint32_t)fbd.islandY0);
    assert(flip_rd(left + FLIP_SSPP_SRC_XY) == 0);
    assert(flip_rd(right + FLIP_SSPP_SRC_XY) == seam - (uint32_t)fbd.islandX0);
    assert(flip_rd(left + FLIP_SSPP_SRC_FORMAT) == 0x000237ffu);        /* BGRA8888 with alpha */
    assert(walk(fbs.cb_off, FBD_IOVA_ISLAND, NULL) == 0x9000000000ull);

    /* one stage above the picture in both mixers, blending by the overlay's own alpha */
    assert(fbd.islandMixers == 2);
    for (unsigned i = 0; i < fbd.islandMixers; i++) {
        assert(fbd.islandStage[i] == FLIP_LM(i) + DIM_LM_STAGE(6));
        assert(flip_rd(fbd.islandStage[i] + DIM_STAGE_SRC_SEL) == ((0x43u << 8) | 0x42u));
        assert(flip_rd(fbd.islandStage[i] + DIM_STAGE_OP) == 0x600u);
        assert(flip_rd(fbd.islandStage[i] + DIM_STAGE_CONST_ALPHA) == 0xffff0000u);
    }
    assert((flip_rd(FLIP_CTL(0) + FLIP_CTL_FETCH_ACTIVE) & 0xf0000u) == 0xf0000u);
    assert((flip_rd(FLIP_CTL(0) + FBD_CTL_PIPE_ACTIVE) & 0xf0000u) == 0xf0000u);
    /* one bitmap for both pipes, each from its own column; and the fetch priorities of the pipes the loader set up */
    assert(flip_rd(left + FLIP_SSPP_SRC0_ADDR) == FBD_IOVA_ISLAND && flip_rd(right + FLIP_SSPP_SRC0_ADDR) == FBD_IOVA_ISLAND);
    assert(flip_rd(left + 0x74) == 0x112233u && flip_rd(right + 0x74) == 0x112233u);
    assert((fbd.islandFlush & (flipPipe[2].flush | flipPipe[3].flush | dimFlush[0] | dimFlush[1])) ==
           (flipPipe[2].flush | flipPipe[3].flush | dimFlush[0] | dimFlush[1]));

    fbd_island_unstage();
    assert(!fbd_island_masked());
    for (unsigned i = 0; i < 2; i++) {
        assert(flip_rd(FLIP_LM(i) + DIM_LM_STAGE(6) + DIM_STAGE_SRC_SEL) == 0xc0c0u);
        assert(flip_rd(FLIP_LM(i) + DIM_LM_STAGE(5) + DIM_STAGE_SRC_SEL) == 0x4140u);
    }
    assert(flip_rd(FLIP_CTL(0) + FLIP_CTL_FETCH_ACTIVE) == 0x30000u);
    assert(flip_rd(FLIP_CTL(0) + FBD_CTL_PIPE_ACTIVE) == 0x30000u);
    printf("  [PASS] the island overlay's bitmap, pipes, mixer stages and taking it back\n");

    /* runtime reconfigure: disable -> left-only (vig2) -> right-only (vig3) -> factory dual-pipe */
    assert(fbd_island_stage());
    assert(fbd.island);
    gFBIslandCfg.enabled = false;
    assert(fbd_island_reconfigure() && !fbd.island && !fbd_island_masked());
    assert(flip_rd(FLIP_CTL(0) + FLIP_CTL_FETCH_ACTIVE) == 0x30000u);

    /* left-only strictly left of seam (panel x < 578) */
    gFBIslandCfg.enabled = true;
    assert(fb_island_parse_rect("80,44,200,80,20", &gFBIslandCfg));
    assert(fbd_island_reconfigure() && fbd.island);
    assert(fbd.islandX0 + fbd.islandW <= (int32_t)seam);
    assert(flip_rd(FLIP_LM(0) + DIM_LM_STAGE(6) + DIM_STAGE_SRC_SEL) == ((0xc0u << 8) | 0x42u));
    assert((flip_rd(FLIP_CTL(0) + FLIP_CTL_FETCH_ACTIVE) & 0xf0000u) == 0x70000u); /* vig0,1,2 only */
    assert(flip_rd(left + FLIP_SSPP_SRC_SIZE) != 0 && flip_rd(right + FLIP_SSPP_SRC_SIZE) == 0);
    assert(flip_rd(left + FLIP_SSPP_OP_MODE) == 0x80000000u);

    /* right-only strictly right of seam (panel x >= 578) */
    assert(fb_island_parse_rect("800,44,200,80,20", &gFBIslandCfg));
    assert(fbd_island_reconfigure() && fbd.island);
    assert(fbd.islandX0 >= (int32_t)seam);
    assert(flip_rd(FLIP_LM(0) + DIM_LM_STAGE(6) + DIM_STAGE_SRC_SEL) == ((0x43u << 8) | 0xc0u));
    assert((flip_rd(FLIP_CTL(0) + FLIP_CTL_FETCH_ACTIVE) & 0xf0000u) == 0xb0000u); /* vig0,1,3 only */
    assert(flip_rd(left + FLIP_SSPP_SRC_SIZE) == 0 && flip_rd(right + FLIP_SSPP_SRC_SIZE) != 0);
    assert(flip_rd(right + FLIP_SSPP_OP_MODE) == 0x80000000u); /* solo pipe on stage: SPLIT_ORDER clear */

    /* restore factory default dual-pipe */
    assert(fb_island_parse_rect("default", &gFBIslandCfg));
    assert(fbd_island_reconfigure() && fbd.island);
    assert(fbd.islandX0 == 397 && fbd.islandY0 == 42 && fbd.islandW == 362 && fbd.islandH == 103);
    assert(flip_rd(FLIP_LM(0) + DIM_LM_STAGE(6) + DIM_STAGE_SRC_SEL) == ((0x43u << 8) | 0x42u));
    assert((flip_rd(FLIP_CTL(0) + FLIP_CTL_FETCH_ACTIVE) & 0xf0000u) == 0xf0000u);
    assert(flip_rd(left + FLIP_SSPP_OP_MODE) == 0x80000000u);
    assert(flip_rd(right + FLIP_SSPP_OP_MODE) == 0x80000010u); /* dual-pipe right SSPP sets SPLIT_ORDER */

    /* starting direct mode with island disabled succeeds cleanly without failing direct scanout */
    reset_all();
    gFBIslandCfg.enabled = false;
    gFBIslandCfg.gen++;
    MiniIOSurface *d = make_surface(0, 1, DISPLAY_W, DISPLAY_H, FLIP_FOURCC_BGRA, 0x200000000ull, 0);
    assert(fbd_show(d, whole_src, whole_dst, DISPLAY_W, DISPLAY_H, PANEL_W, PANEL_H, 1));
    assert(fbd.ready && !fbd.island && fbd.islandGen == gFBIslandCfg.gen);
    latched();

    /* (a) asleep config change (gen bumped without immediate reconfigure) reconciles on next awake fbd_show() */
    gFBIslandCfg.enabled = true;
    assert(fb_island_parse_rect("80,44,200,80,20", &gFBIslandCfg));
    gFBIslandCfg.gen++;
    assert(fbd.islandGen != gFBIslandCfg.gen && !fbd.island);
    assert(fbd_show(d, whole_src, whole_dst, DISPLAY_W, DISPLAY_H, PANEL_W, PANEL_H, 2));
    assert(fbd.island && fbd.islandGen == gFBIslandCfg.gen);
    assert(fbd.islandX0 + fbd.islandW <= (int32_t)seam);
    assert(flip_rd(FLIP_LM(0) + DIM_LM_STAGE(6) + DIM_STAGE_SRC_SEL) == ((0xc0u << 8) | 0x42u));
    latched();

    /* asleep disable also reconciles on next awake fbd_show() */
    gFBIslandCfg.enabled = false;
    gFBIslandCfg.gen++;
    assert(fbd_show(d, whole_src, whole_dst, DISPLAY_W, DISPLAY_H, PANEL_W, PANEL_H, 3));
    assert(!fbd.island && fbd.islandGen == gFBIslandCfg.gen);
    assert(flip_rd(FLIP_LM(0) + DIM_LM_STAGE(6) + DIM_STAGE_SRC_SEL) == 0xc0c0u);
    latched();

    /* (b) reconfigure failure with enabled == true forces copy-path fallback instead of unmasked direct scanout */
    gMdss[(FLIP_MDP + flipPipe[2].base + FLIP_SSPP_SRC_SIZE) / 4u] = 0x100010u; /* vig2 busy -> stage fails */
    gFBIslandCfg.enabled = true;
    assert(fb_island_parse_rect("default", &gFBIslandCfg));
    gFBIslandCfg.gen++;
    assert(!fbd_show(d, whole_src, whole_dst, DISPLAY_W, DISPLAY_H, PANEL_W, PANEL_H, 4));
    assert(!fbd.island && fbd.islandGen == gFBIslandCfg.gen);
    /* subsequent frames continue falling back cleanly until config changes and stage succeeds */
    assert(!fbd_show(d, whole_src, whole_dst, DISPLAY_W, DISPLAY_H, PANEL_W, PANEL_H, 5));
    gMdss[(FLIP_MDP + flipPipe[2].base + FLIP_SSPP_SRC_SIZE) / 4u] = 0;
    gFBIslandCfg.gen++;
    assert(fbd_show(d, whole_src, whole_dst, DISPLAY_W, DISPLAY_H, PANEL_W, PANEL_H, 6));
    assert(fbd.island && fbd.islandGen == gFBIslandCfg.gen);
    assert(fbd.islandX0 == 397 && fbd.islandY0 == 42 && fbd.islandW == 362 && fbd.islandH == 103);
    printf("  [PASS] runtime island reconfigure: disable, single-pipe vig2/vig3, asleep reconcile & failure fallback\n");
}

static void test_island_refused(void)
{
    /* vig2 is in use: fb_direct=1 keeps the copy path rather than leave the island unmasked */
    reset_all();
    gMdss[(FLIP_MDP + flipPipe[2].base + FLIP_SSPP_SRC_SIZE) / 4u] = 0x100010u;
    MiniIOSurface *a = make_surface(0, 1, DISPLAY_W, DISPLAY_H, FLIP_FOURCC_BGRA, 0x200000000ull, 0);
    assert(!fbd_show(a, whole_src, whole_dst, DISPLAY_W, DISPLAY_H, PANEL_W, PANEL_H, 1));
    assert(!fbd.ready && fbd.failed && !fbs.routed);
    assert(fbs_rd(0xc00u + 4u * 3u) == ((3u << 8) | 1u));       /* the bootloader's bank is back */

    /* fb_direct=2 asks for no overlay and runs without one */
    reset_all();
    gFbDirect = 2;
    gMdss[(FLIP_MDP + flipPipe[2].base + FLIP_SSPP_SRC_SIZE) / 4u] = 0x100010u;
    MiniIOSurface *b = make_surface(0, 1, DISPLAY_W, DISPLAY_H, FLIP_FOURCC_BGRA, 0x200000000ull, 0);
    assert(fbd_show(b, whole_src, whole_dst, DISPLAY_W, DISPLAY_H, PANEL_W, PANEL_H, 1));
    assert(fbd.ready && !fbd.island);
    gFbDirect = 1;
    printf("  [PASS] an island that cannot be staged keeps the copy path (fb_direct=2 does not)\n");
}

/* ---- 8: handing the display back --------------------------------------------------------- */

static void test_quiesce(void)
{
    reset_all();
    MiniIOSurface *a = make_surface(0, 1, DISPLAY_W, DISPLAY_H, FLIP_FOURCC_BGRA, 0x200000000ull, 0);
    for (uint32_t y = 0; y < DISPLAY_H; y++) {
        uint32_t *row = (uint32_t *)(void *)(a->pixels() + (size_t)y * a->info.bytesPerRow);
        for (uint32_t x = 0; x < DISPLAY_W; x++) {
            row[x] = 0xff000000u | (x << 8) | y;
        }
    }
    assert(fbd_show(a, whole_src, whole_dst, DISPLAY_W, DISPLAY_H, PANEL_W, PANEL_H, 7));
    latched();
    memset(gSplashA, 0, flip.bytes);

    /* on the way out preemption is off: a mutex would be a panic */
    unsigned locked = gRouteLocked;
    assert(fbd_quiesce(false));
    assert(gRouteLocked == locked && !fbs.routed);
    /* the frame on screen is in the boot framebuffer, nearest neighbour, as the loader will read it */
    for (uint32_t y = 0; y < PANEL_H; y += 97) {
        const uint32_t *to = (const uint32_t *)(const void *)(gSplashA + (size_t)y * (PANEL_W * 4u));
        uint32_t sy = (uint32_t)((uint64_t)y * DISPLAY_H / PANEL_H);
        for (uint32_t x = 0; x < PANEL_W; x += 53) {
            uint32_t sx = (uint32_t)((uint64_t)x * DISPLAY_W / PANEL_W);
            assert(to[x] == (0xff000000u | (sx << 8) | sy));
        }
    }
    assert(!fbd_active() && !fbd.island && !dpuScale.active && !fbs.routed);
    assert(flip_rd(FLIP_MDP + flipPipe[0].base + FLIP_SSPP_SRC0_ADDR) == (uint32_t)FLIP_SPLASH_PHYS);
    assert(flip_rd(FLIP_MDP + flipPipe[0].base + FLIP_SSPP_SRC_SIZE) == ((PANEL_H << 16) | (PANEL_W / 2u)));
    assert(flip_rd(FLIP_LM(0) + DIM_LM_STAGE(6) + DIM_STAGE_SRC_SEL) == 0xc0c0u);
    assert(fbs_rd(0xc00u + 4u * 3u) == ((3u << 8) | 1u));
    printf("  [PASS] quiesce: the frame into the boot framebuffer, the hardware handed back\n");
}

int main(void)
{
    gSplashA = (uint8_t *)calloc(1, FLIP_DPU_SCALE_SLOT_BYTES);
    gSplashB = (uint8_t *)calloc(1, FLIP_DPU_SCALE_SLOT_BYTES);
    test_domain();
    test_bank_choice();
    test_mapping();
    test_split_input();
    test_flips();
    test_fallbacks();
    test_island();
    test_island_refused();
    test_quiesce();
    printf("fb_direct host tests: PASS (9/9)\n");
    return 0;
}
'''


def main() -> int:
    with tempfile.TemporaryDirectory(prefix="fb-direct-test-") as td:
        src = Path(td) / "test_fb_direct.cpp"
        exe = Path(td) / "test_fb_direct"
        src.write_text(HARNESS)
        cmd = [
            "clang++",
            "-std=c++17",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-Wno-unused-function",
            "-Wno-unused-const-variable",
            "-fsanitize=address,undefined",
            "-fno-omit-frame-pointer",
            "-I",
            str(INC_DIR),
            str(src),
            "-o",
            str(exe),
        ]
        subprocess.run(cmd, check=True)
        env = dict(os.environ)
        env.setdefault("ASAN_OPTIONS", "detect_leaks=0")
        subprocess.run([str(exe)], check=True, env=env)
    return 0


if __name__ == "__main__":
    sys.exit(main())
