#!/usr/bin/env python3
"""Host ASan+UBSan and mutation verification for SM8750 DPU 12.0 DMA0 HUD overlay with fb_direct=1."""
import os
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
INC_DIR = ROOT / "xnu/files/iokit/Kernel"


def flip_function(name: str) -> str:
    source = (INC_DIR / "MiniFramebufferFlip.inc").read_text()
    start = source.index(f"static void\n{name}(")
    return source[start : source.index("\n}", start) + 2]


def overlay_functions() -> str:
    # Reuse the actual presenter and sysctl code, leaving out the sensor sampling backend.
    src = (INC_DIR / "MiniFramebufferOverlay.inc").read_text()
    sysctl = (INC_DIR / "MiniFramebufferSysctls.inc").read_text()
    return (src[src.index("static unsigned\nfb_overlay_target"):src.index("static uint32_t\nfb_overlay_motion_orientation")]
            + src[src.index("static uint32_t\nfb_overlay_effective_orientation"):src.index("static void\nfb_overlay_prime_counters")]
            + src[src.index("static void\nfb_overlay_make_input"):]
            + sysctl[sysctl.index("static int\nfb_overlay_control"):sysctl.index("SYSCTL_PROC(")])


HARNESS = r'''
#include <assert.h>
#include <errno.h>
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
static void IOLog(const char *format, ...) { (void)format; }
static void annibale_tl(const char *format, ...) { (void)format; }

#define IONew(type, count) ((type *)calloc((count), sizeof(type)))
#define IODelete(ptr, type, count) free(ptr)
#define bzero(p, n) memset((p), 0, (n))

/* ---- Mock apps SMMU ---------------------------------------------------------------------- */

#define MOCK_SMMU_WORDS (0x100000u / 4u)
static uint32_t gSmmu[MOCK_SMMU_WORDS];
static unsigned gRouteLocked, gRouteLockDepth;
static void annibale_apps_smmu_lock(void) { assert(gRouteLockDepth == 0); gRouteLockDepth++; gRouteLocked++; }
static void annibale_apps_smmu_unlock(void) { assert(gRouteLockDepth == 1); gRouteLockDepth--; }
static bool annibale_camera_smmu_bank_retained(uint32_t bank) { (void)bank; return false; }

#define MOCK_ARENA_PAGES 16u
static uint8_t *gArenaPages[MOCK_ARENA_PAGES];
static uint64_t gArenaPagePa[MOCK_ARENA_PAGES];
static unsigned gArenaPageCount;
static uint64_t gNextArenaPa = 0x8000000000ull;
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

static uint64_t *table_at(uint64_t pa)
{
    for (unsigned i = 0; i < gArenaPageCount; i++) {
        if (pa >= gArenaPagePa[i] && pa < gArenaPagePa[i] + PAGE_SIZE) {
            return (uint64_t *)(void *)(gArenaPages[i] + (pa - gArenaPagePa[i]));
        }
    }
    return NULL;
}

static uint32_t fbs_rd(uint32_t off) { return gSmmu[off / 4u]; }
static uint64_t walk(uint32_t cb_off, uint32_t iova)
{
    uint64_t ttbr0 = (uint64_t)fbs_rd(cb_off + 0x020u) | ((uint64_t)fbs_rd(cb_off + 0x024u) << 32);
    uint64_t *l1 = table_at(ttbr0 & 0x0000fffffffff000ull);
    if (l1 == NULL) return 0;
    uint64_t e1 = l1[(iova >> 30) & 0x1ffu];
    if ((e1 & 3ull) != 3ull) return 0;
    uint64_t *l2 = table_at(e1 & 0x0000fffffffff000ull);
    if (l2 == NULL) return 0;
    uint64_t e2 = l2[(iova >> 21) & 0x1ffu];
    if ((e2 & 3ull) == 1ull) return (e2 & 0x0000fffffffff000ull) + (iova & 0x1fffffu);
    if ((e2 & 3ull) != 3ull) return 0;
    uint64_t *l3 = table_at(e2 & 0x0000fffffffff000ull);
    if (l3 == NULL) return 0;
    uint64_t e3 = l3[(iova >> 12) & 0x1ffu];
    if ((e3 & 3ull) != 3ull) return 0;
    return (e3 & 0x0000fffffffff000ull) + (iova & 0xfffu);
}

static void fbs_wr(uint32_t off, uint32_t value)
{
    gSmmu[off / 4u] = value;
    if (off == 0x070u) gSmmu[0x074u / 4u] = 0;
    if (off >= 0x20000u && (off & 0xfffu) == 0x7f0u) gSmmu[(off - 0x7f0u + 0x7f4u) / 4u] = 0;
    if (off >= 0x20000u && (off & 0xfffu) == 0x058u) gSmmu[off / 4u] = 0;
    if (off >= 0x20000u && (off & 0xfffu) == 0x800u) {
        uint32_t cb_off = off & ~0xfffu;
        uint64_t pa = walk(cb_off, value);
        uint64_t par = pa != 0 ? pa : 1ull;
        gSmmu[(cb_off + 0x050u) / 4u] = (uint32_t)par;
        gSmmu[(cb_off + 0x054u) / 4u] = (uint32_t)(par >> 32);
        gSmmu[(cb_off + 0x8f0u) / 4u] = 0u;
    }
}
static vm_offset_t ml_io_map(vm_offset_t pa, vm_size_t size) { (void)pa; (void)size; return 1; }

/* ---- Mock MDSS --------------------------------------------------------------------------- */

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
static uint32_t gLastCtlFlush;
static unsigned gDma0Writes, gDma0AddrWrites, gDma0OobWrites;
static bool gFlushTaken = true;
static bool gCorruptDma0Readback = false;

static uint32_t flip_rd(uint32_t off)
{
    assert((off & 3u) == 0 && off / 4u < MOCK_MDSS_WORDS);
    return gMdss[off / 4u];
}

static void flip_wr(uint32_t off, uint32_t value)
{
    assert((off & 3u) == 0 && off / 4u < MOCK_MDSS_WORDS);
    uint32_t dma0 = FLIP_MDP + flipPipe[4].base;
    /* DMA SSPP catalog len is 0x344; writing QSEED3 (+0xa00) on DMA0 is an out-of-bounds bug! */
    if (off >= dma0 + 0x344u && off < dma0 + 0x2000u) {
        gDma0OobWrites++;
    }
    if (off >= dma0 && off < dma0 + 0x344u) {
        gDma0Writes++;
        if (off == dma0 + FLIP_SSPP_SRC0_ADDR) {
            gDma0AddrWrites++;
        }
    }
    if (gCorruptDma0Readback && off == dma0 + FLIP_SSPP_SRC0_ADDR) {
        value = 0;
    }
    gMdss[off / 4u] = value;
    if (off == FLIP_CTL(0) + FLIP_CTL_FLUSH) {
        gLastCtlFlush = value;
        if (gFlushTaken) {
            gMdss[off / 4u] = 0;
            gMdss[(FLIP_INTF(1) + FLIP_INTF_FRAME_COUNT) / 4u]++;
        }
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
    uint64_t due, taken;
    uint64_t probe_deadline;
    uint32_t probe_auto;
    uint32_t taken_frame;
    bool taken_valid;
} flip;

static uint32_t gDpuScale = 1;
static uint32_t gFbDirect = 1, gFbPlanes = 0, gDim = 0;
static int gExternal = 1;
static int annibale_battery_external(void) { return gExternal; }
static void loader_set_scanout_mode(uint64_t pa, uint32_t w, uint32_t h, uint32_t stride, uint32_t fmt)
{ (void)pa; (void)w; (void)h; (void)stride; (void)fmt; }
static void loader_set_scanout_pa(uint64_t pa) { (void)pa; }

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

#define DIM_LMS                 8u
#define DIM_LM_BG_SRC_SEL       0x14
#define DIM_LM_STAGES           11u
#define DIM_LM_STAGE(s)         (0x40u + 0x30u * (s))
#define DIM_STAGE_OP            0x00
#define DIM_STAGE_SRC_SEL       0x04
#define DIM_STAGE_CONST_ALPHA   0x08
#define DIM_CTL_LAYER_ACTIVE    0x130

static const uint32_t dimFlush[DIM_LMS] = { 1u << 6, 1u << 7, 1u << 8, 1u << 9, 1u << 10, 1u << 20, 1u << 21, 1u << 27 };
static inline bool dim_has_pipe(uint32_t sel) { return (sel & 0xc0) != 0xc0 || (sel >> 8 & 0xc0) != 0xc0; }

struct minisurf_result {
    uint32_t width, height, bytesPerRow, pixelFormat, planeCount, offset, allocSize;
    uint16_t bytesPerElement;
};

class IOBufferMemoryDescriptor {
public:
    static IOBufferMemoryDescriptor *inTaskWithOptions(uint32_t task, uint32_t options, uint64_t bytes, uint64_t align);
    uint8_t *bytes;
    uint64_t capacity, pa, segment;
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
    void *client, *backing;
    uint8_t *kbase;
    uint32_t holders;
    uint8_t *pixels(void) { return kbase + PAGE_SIZE + info.offset; }
};

#define MOCK_SURFACES 4u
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

static MiniIOSurface *make_surface(unsigned slot, uint32_t sid, uint32_t w, uint32_t h, uint32_t fmt, uint64_t pa)
{
    MiniIOSurface *s = (MiniIOSurface *)calloc(1, sizeof(MiniIOSurface));
    IOBufferMemoryDescriptor *m = (IOBufferMemoryDescriptor *)calloc(1, sizeof(IOBufferMemoryDescriptor));
    uint32_t stride = ((w * 4u) + 63u) & ~63u;
    uint64_t capacity = PAGE_SIZE + (((uint64_t)stride * h + PAGE_SIZE - 1) & ~(uint64_t)(PAGE_SIZE - 1));
    m->capacity = capacity; m->pa = pa; m->segment = capacity; m->retains = 1;
    m->bytes = (uint8_t *)calloc(1, capacity);
    s->sid = sid; s->memory = m; s->kbase = m->bytes; s->holders = 1;
    s->info.width = w; s->info.height = h; s->info.bytesPerRow = stride;
    s->info.pixelFormat = fmt; s->info.bytesPerElement = 4;
    s->info.allocSize = (uint32_t)(capacity - PAGE_SIZE);
    gSurfaces[slot] = s;
    return s;
}

static uint32_t kernel_task;
#define kIODirectionInOut 1
#define kIOMemoryPhysicallyContiguous 2
static uint64_t gNextOverlayPa = 0x9000000000ull;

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
    return m;
}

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
#include "MiniFramebufferOverlayRender.inc"
#include "MiniFramebufferDpuScale.inc"
#include "MiniFramebufferDisplaySmmu.inc"
/* Host memory is ordinary RAM; the non-ARM build lacks the CPU-specific DSB builtin. */
#if !defined(__aarch64__) && !defined(__arm64__)
#define __builtin_arm_dsb(scope) __atomic_thread_fence(__ATOMIC_SEQ_CST)
#endif
#include "MiniFramebufferDirect.inc"
''' + flip_function("flip_point") + "\n" + flip_function("flip_present") + r'''

#define PANEL_W 1156u
#define PANEL_H 2510u
#define DISPLAY_W 1206u
#define DISPLAY_H 2622u

struct IOMobileFramebuffer {
    fb_overlay_state fOverlay;
    struct { uint32_t y0, h; } fIsland;
    uint32_t fPanelWidth = PANEL_W, fPanelHeight = PANEL_H, fRowBytes = PANEL_W * 4;
    uint8_t *fBase;
    bool fGraphics = true, fPowerOffRequested, fLastAllDirty;
    int32_t fLastBy0, fLastBy1;
    void *fLock, *fSwapLock, *fSwap;
    void overlayStart();
    void overlaySetEnabled(bool);
    void overlaySetInterfaceOrientation(uint32_t);
    void overlayPrepareMirror();
    fb_pixel_mirror *overlayMirror();
    void overlayMarkMirrorValid(int32_t, int32_t, int32_t, int32_t);
    void overlayNoteSwapBegin(uint32_t, uint64_t);
    void overlaySample(uint64_t) {}
    bool overlaySyncDirect(bool);
    void overlayRecordDirect(uint32_t, uint64_t, uint64_t, uint64_t);
    void overlayAfterLayers(uint32_t, uint64_t, uint64_t, uint64_t);
};

static IOMobileFramebuffer *gFBInstance;
static uint32_t refreshHz() { return 120; }
static uint32_t gFBOverlay;
static struct { void *lock; } dcs;
static struct { bool paused; uint64_t busy; } still;
static struct { bool dark; } panel;
static uint64_t micros(uint64_t now) { return now / 1000; }
static void IOLockLock(void *) {}
static void IOLockUnlock(void *) {}
static void IOLockWakeup(void *, void *, bool) {}
static bool fb_pcc_mdss_awake_locked() { return true; }
static void panel_rate(bool) {}
static void flip_restore_autorefresh() {}

#define SYSCTL_HANDLER_ARGS (int *req, int arg2)
static int sysctl_io_number(int *req, int current, size_t, int *value, int *changed)
{
    *changed = req != NULL;
    *value = req ? *req : current;
    return 0;
}
''' + overlay_functions() + r'''

static const int32_t whole_src[4] = { 0, 0, (int32_t)DISPLAY_W, (int32_t)DISPLAY_H };
static const int32_t whole_dst[4] = { 0, 0, (int32_t)DISPLAY_W, (int32_t)DISPLAY_H };

static void reset_all(bool island_enabled)
{
    memset(&fbd, 0, sizeof(fbd));
    gFBIslandCfg = FB_ISLAND_CONFIG_INIT;
    gFBIslandCfg.enabled = island_enabled;
    gNextOverlayPa = 0x9000000000ull;
    gDma0Writes = gDma0AddrWrites = gDma0OobWrites = 0;
    gLastCtlFlush = 0;
    gFlushTaken = true;
    gCorruptDma0Readback = false;
    gCleans = 0;
    for (unsigned i = 0; i < MOCK_SURFACES; i++) gSurfaces[i] = NULL;

    memset(gSmmu, 0, sizeof(gSmmu));
    gArenaPageCount = 0; gArenaLeft = 0; gNextArenaPa = 0x8000000000ull;
    gSmmu[0x020u / 4u] = (1u << 30) | (1u << 27) | (1u << 26) | 64u;
    gSmmu[0x024u / 4u] = (4u << 28) | (4u << 16) | 84u;
    gSmmu[0x028u / 4u] = 0x1000u;
    gSmmu[(0x800u + 4u * 3u) / 4u] = (1u << 31) | (0x0002u << 16) | 0x800u;
    gSmmu[(0xc00u + 4u * 3u) / 4u] = (3u << 8) | 1u;
    gSmmu[0x1000u / 4u + 1u] = 0x1f300u; gSmmu[0x1800u / 4u + 1u] = 1u;
    memset(&fbs, 0, sizeof(fbs));
    fbs.base = 1;

    memset(gMdss, 0, sizeof(gMdss));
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
    gMdss[(FLIP_CTL(0) + FLIP_CTL_INTF_ACTIVE) / 4u] = 0x2u;
    gMdss[(FLIP_CTL(0) + FLIP_CTL_FETCH_ACTIVE) / 4u] = 0x30000u;
    gMdss[(FLIP_CTL(0) + FBD_CTL_PIPE_ACTIVE) / 4u] = 0x30000u;
    gMdss[(FLIP_MDP + flipPipe[0].base + 0x74u) / 4u] = 0xabcdefu;
    gMdss[(FLIP_CTL(0) + DIM_CTL_LAYER_ACTIVE) / 4u] = 0x3u;
    for (unsigned n = 0; n < 2; n++) {
        for (unsigned s = 0; s < DIM_LM_STAGES; s++) {
            gMdss[(FLIP_LM(n) + DIM_LM_STAGE(s) + DIM_STAGE_SRC_SEL) / 4u] = 0xc0c0u;
        }
        gMdss[(FLIP_LM(n) + DIM_LM_STAGE(5) + DIM_STAGE_SRC_SEL) / 4u] = 0x4140u;
        gMdss[(FLIP_LM(n) + DIM_LM_STAGE(5) + DIM_STAGE_OP) / 4u] = 0x400u;
        gMdss[(FLIP_LM(n) + DIM_LM_STAGE(5) + DIM_STAGE_CONST_ALPHA) / 4u] = 0xffff0000u;
    }
    gMdss[(FLIP_INTF(1) + FLIP_INTF_FRAME_COUNT) / 4u] = 100u;
    gFrameCount = &gMdss[(FLIP_INTF(1) + FLIP_INTF_FRAME_COUNT) / 4u];

    memset(&flip, 0, sizeof(flip));
    flip.mdss = 1; flip.ctl = 0; flip.intf = 1; flip.pipes = 0x3u;
    flip.flush = flipPipe[0].flush | flipPipe[1].flush | FLIP_CTL_FLUSH_CTL;
    flip.pa[0] = FLIP_SPLASH_PHYS; flip.pa[1] = FLIP_SPLASH_PHYS + FLIP_DPU_SCALE_SLOT_BYTES;
    flip.va[0] = gSplashA; flip.va[1] = gSplashB;
    flip.bytes = PANEL_W * 4u * PANEL_H; flip.slot_bytes = FLIP_DPU_SCALE_SLOT_BYTES;
    flip.rows = PANEL_H; flip.ready = true;
    dpu_scale_init();
    assert(dpuScale.capable);
    fbd_display_size(DISPLAY_W, DISPLAY_H);
}

static void fill_hud_pattern(uint32_t *buf, uint32_t w, uint32_t h, uint32_t tag)
{
    for (uint32_t y = 0; y < h; y++) {
        for (uint32_t x = 0; x < w; x++) {
            /* Corners transparent (alpha=0), interior semi-transparent premultiplied */
            if (x == 0 && y == 0) {
                buf[y * w + x] = 0x00000000u;
            } else {
                buf[y * w + x] = fb_overlay_premultiply(0x4080c0u ^ tag, 200u);
            }
        }
    }
}

static void test_stage_update_orientations_and_island_coexistence(void)
{
    reset_all(true);
    MiniIOSurface *s0 = make_surface(0, 1, DISPLAY_W, DISPLAY_H, FLIP_FOURCC_BGRA, 0x200000000ull);
    assert(fbd_ensure_ready(DISPLAY_W, DISPLAY_H, PANEL_W, PANEL_H));
    assert(fbd.ready && fbd.island);

    uint32_t *hud_buf = (uint32_t *)calloc(FB_OVERLAY_WIDTH * FB_OVERLAY_HEIGHT, sizeof(uint32_t));
    struct fb_overlay_layout port = fb_overlay_layout_for(PANEL_W, PANEL_H, 145u,
        FB_OVERLAY_ORIENTATION_PORTRAIT, FB_OVERLAY_MODE_FULL);
    assert(port.x0 == 692u && port.width == 440u && port.height == 180u);
    fill_hud_pattern(hud_buf, port.width, port.height, 0x11u);

    /* 1. Initial DMA0 staging on stage 7 above Island (stage 6) & main scanout (stage 5). */
    assert(fbd_hud_update(hud_buf, &port, false));
    assert(fbd_hud_active() && fbd.hudSlot == 0u && gDma0OobWrites == 0u);
    assert(walk(fbs.cb_off, FBD_IOVA_HUD) == fbd.hudMemory->pa);
    uint32_t dma0 = FLIP_MDP + flipPipe[4].base;
    assert(flip_rd(dma0 + FLIP_SSPP_SRC_SIZE) == ((180u << 16) | 440u));
    assert(flip_rd(dma0 + FLIP_SSPP_OUT_SIZE) == ((180u << 16) | 440u));
    assert(flip_rd(dma0 + FLIP_SSPP_OUT_XY) == ((port.y0 << 16) | port.x0));
    assert(flip_rd(dma0 + FLIP_SSPP_YSTRIDE0) == 1792u); /* 64-byte aligned */
    assert(flip_rd(dma0 + FLIP_SSPP_SRC0_ADDR) == FBD_IOVA_HUD);
    assert(flip_rd(dma0 + FBD_SSPP_MULTIRECT_OP) == 0u);
    assert(flip_rd(dma0 + 0x74u) == 0xabcdefu); /* QoS copied from vig0 */
    for (unsigned m = 0; m < 2u; m++) {
        assert(flip_rd(FLIP_LM(m) + DIM_LM_STAGE(5) + DIM_STAGE_SRC_SEL) == 0x4140u);
        assert(flip_rd(FLIP_LM(m) + DIM_LM_STAGE(6) + DIM_STAGE_SRC_SEL) == 0x4342u);
        assert(flip_rd(FLIP_LM(m) + DIM_LM_STAGE(7) + DIM_STAGE_SRC_SEL) == 0xc000u);
        assert(flip_rd(FLIP_LM(m) + DIM_LM_STAGE(7) + DIM_STAGE_OP) == FBD_BLEND_PREMUL);
        assert(flip_rd(FLIP_LM(m) + DIM_LM_STAGE(7) + DIM_STAGE_CONST_ALPHA) == FBD_BLEND_ALPHA_FULL);
    }
    assert(flip_rd(FLIP_CTL(0) + FLIP_CTL_FETCH_ACTIVE) == 0xf0001u); /* vig0..3 + dma0 */
    assert(flip_rd(FLIP_CTL(0) + FBD_CTL_PIPE_ACTIVE) == 0xf0001u);

    /* 2. Steady-state 120 Hz direct flip emits ZERO DMA0 writes and ZERO BIT(11). */
    unsigned w_before = gDma0Writes;
    assert(fbd_show(s0, whole_src, whole_dst, DISPLAY_W, DISPLAY_H, PANEL_W, PANEL_H, 10));
    assert(gDma0Writes == w_before && (gLastCtlFlush & flipPipe[4].flush) == 0u);
    flip.pending = false;

    /* 3. 8 Hz refresh (same geometry) double-buffers into slot 1 with ONLY 1 DMA0 MMIO write (SRC0_ADDR),
     *    merged atomically into the next direct flip's CTL_FLUSH! */
    fill_hud_pattern(hud_buf, port.width, port.height, 0x22u);
    unsigned addr_before = gDma0AddrWrites;
    w_before = gDma0Writes;
    assert(fbd_hud_update(hud_buf, &port, false));
    assert(fbd.hudSlot == 1u);
    assert(gDma0Writes == w_before + 1u && gDma0AddrWrites == addr_before + 1u);
    assert(flip_rd(dma0 + FLIP_SSPP_SRC0_ADDR) == FBD_IOVA_HUD + FBD_HUD_SLOT_BYTES);
    assert((fbd.hudPendingFlush & flipPipe[4].flush) != 0u);
    assert(fbd_show(s0, whole_src, whole_dst, DISPLAY_W, DISPLAY_H, PANEL_W, PANEL_H, 11));
    assert((gLastCtlFlush & flipPipe[4].flush) == flipPipe[4].flush);
    assert(fbd.hudPendingFlush == 0u);
    flip.pending = false;

    /* 4. Mode switch to compact 440x36 & Landscape Left (LM0, x0=24) & Landscape Right (LM1, x0=952). */
    struct fb_overlay_layout compact = fb_overlay_layout_for(PANEL_W, PANEL_H, 145u,
        FB_OVERLAY_ORIENTATION_PORTRAIT, FB_OVERLAY_MODE_COMPACT);
    assert(compact.width == 440u && compact.height == 36u);
    assert(fbd_hud_update(hud_buf, &compact, true));
    assert(fbd.hudSlot == 0u && flip_rd(dma0 + FLIP_SSPP_SRC_SIZE) == ((36u << 16) | 440u));

    struct fb_overlay_layout lleft = fb_overlay_layout_for(PANEL_W, PANEL_H, 145u,
        FB_OVERLAY_ORIENTATION_LANDSCAPE_LEFT, FB_OVERLAY_MODE_FULL);
    assert(lleft.x0 == 24u && lleft.width == 180u && lleft.height == 440u);
    assert(fbd_hud_update(hud_buf, &lleft, true));
    assert(flip_rd(dma0 + FLIP_SSPP_OUT_XY) == ((24u << 16) | 24u));
    assert(flip_rd(dma0 + FLIP_SSPP_YSTRIDE0) == 768u);

    struct fb_overlay_layout lright = fb_overlay_layout_for(PANEL_W, PANEL_H, 145u,
        FB_OVERLAY_ORIENTATION_LANDSCAPE_RIGHT, FB_OVERLAY_MODE_FULL);
    assert(lright.x0 == 952u && lright.width == 180u && lright.height == 440u);
    assert(fbd_hud_update(hud_buf, &lright, true));
    assert((flip_rd(dma0 + FLIP_SSPP_OUT_XY) & 0xffffu) == 952u);
    assert(gDma0OobWrites == 0u);

    /* 5. Dynamic Island OFF -> ON while HUD is active: NEVER clobbers stage 7 or dma0 fetch bit! */
    gFBIslandCfg.enabled = false;
    gFBIslandCfg.gen++;
    assert(fbd_island_reconfigure() && !fbd.island && fbd.hud);
    assert(flip_rd(FLIP_LM(0) + DIM_LM_STAGE(6) + DIM_STAGE_SRC_SEL) == 0xc0c0u);
    assert(flip_rd(FLIP_LM(0) + DIM_LM_STAGE(7) + DIM_STAGE_SRC_SEL) == 0xc000u);
    assert(flip_rd(FLIP_CTL(0) + FLIP_CTL_FETCH_ACTIVE) == 0x30001u); /* vig0,1 + dma0 */

    gFBIslandCfg.enabled = true;
    gFBIslandCfg.gen++;
    assert(fbd_island_reconfigure() && fbd.island && fbd.hud);
    assert(flip_rd(FLIP_LM(0) + DIM_LM_STAGE(6) + DIM_STAGE_SRC_SEL) == 0x4342u);
    assert(flip_rd(FLIP_LM(0) + DIM_LM_STAGE(7) + DIM_STAGE_SRC_SEL) == 0xc000u);
    assert(flip_rd(FLIP_CTL(0) + FLIP_CTL_FETCH_ACTIVE) == 0xf0001u);

    /* 6. Unstage HUD -> Island stays completely intact! */
    fbd_hud_unstage(true);
    assert(!fbd.hud && fbd.island);
    assert(flip_rd(FLIP_LM(0) + DIM_LM_STAGE(7) + DIM_STAGE_SRC_SEL) == 0xc0c0u);
    assert(flip_rd(FLIP_LM(0) + DIM_LM_STAGE(6) + DIM_STAGE_SRC_SEL) == 0x4342u);
    assert(flip_rd(dma0 + FLIP_SSPP_SRC_SIZE) == 0u && flip_rd(dma0 + FLIP_SSPP_SRC0_ADDR) == 0u);
    assert(flip_rd(FLIP_CTL(0) + FLIP_CTL_FETCH_ACTIVE) == 0xf0000u);

    /* 7. Boot with Island OFF -> HUD still takes stage 7 -> Island turns ON later on stage 6! */
    reset_all(false);
    assert(fbd_ensure_ready(DISPLAY_W, DISPLAY_H, PANEL_W, PANEL_H));
    assert(fbd.ready && !fbd.island);
    assert(fbd_hud_update(hud_buf, &port, true));
    assert(fbd.hud && flip_rd(FLIP_LM(0) + DIM_LM_STAGE(7) + DIM_STAGE_SRC_SEL) == 0xc000u);
    assert(flip_rd(FLIP_LM(0) + DIM_LM_STAGE(6) + DIM_STAGE_SRC_SEL) == 0xc0c0u);
    gFBIslandCfg.enabled = true;
    gFBIslandCfg.gen++;
    assert(fbd_island_reconfigure() && fbd.island && fbd.hud);
    assert(flip_rd(FLIP_LM(0) + DIM_LM_STAGE(6) + DIM_STAGE_SRC_SEL) == 0x4342u);
    assert(flip_rd(FLIP_LM(0) + DIM_LM_STAGE(7) + DIM_STAGE_SRC_SEL) == 0xc000u);
    assert(flip_rd(FLIP_CTL(0) + FLIP_CTL_FETCH_ACTIVE) == 0xf0001u);

    free(hud_buf);
    printf("  [PASS] DMA0 stage, 8 Hz double-buffer merge, orientations, and Island coexistence\n");
}

static void test_failure_rollback_mirror_and_quiesce(void)
{
    uint32_t *hud_buf = (uint32_t *)calloc(FB_OVERLAY_WIDTH * FB_OVERLAY_HEIGHT, sizeof(uint32_t));
    struct fb_overlay_layout port = fb_overlay_layout_for(PANEL_W, PANEL_H, 145u,
        FB_OVERLAY_ORIENTATION_PORTRAIT, FB_OVERLAY_MODE_FULL);
    fill_hud_pattern(hud_buf, port.width, port.height, 0x33u);

    /* A. Busy DMA0 refuses cleanly without disturbing Island or fb_direct. */
    reset_all(true);
    assert(fbd_ensure_ready(DISPLAY_W, DISPLAY_H, PANEL_W, PANEL_H));
    gMdss[(FLIP_MDP + flipPipe[4].base + FLIP_SSPP_SRC_SIZE) / 4u] = 0x100010u;
    assert(!fbd_hud_update(hud_buf, &port, false));
    assert(!fbd.hud && fbd.hudFailed && fbd.island);
    assert(flip_rd(FLIP_CTL(0) + FLIP_CTL_FETCH_ACTIVE) == 0xf0000u);

    /* B. Readback failure rolls back stage 7, clears BIT(0), unmaps FBD_IOVA_HUD, and keeps Island intact. */
    reset_all(true);
    assert(fbd_ensure_ready(DISPLAY_W, DISPLAY_H, PANEL_W, PANEL_H));
    gCorruptDma0Readback = true;
    assert(!fbd_hud_update(hud_buf, &port, false));
    assert(!fbd.hud && fbd.hudFailed && fbd.island);
    assert(walk(fbs.cb_off, FBD_IOVA_HUD) == 0u);
    assert(flip_rd(FLIP_LM(0) + DIM_LM_STAGE(7) + DIM_STAGE_SRC_SEL) == 0xc0c0u);
    assert(flip_rd(FLIP_CTL(0) + FLIP_CTL_FETCH_ACTIVE) == 0xf0000u);

    /* C. USB screenshot mirror blends HUD pixels cleanly on both BGRA8888 and L10R, leaving (0,0) corner intact. */
    reset_all(true);
    MiniIOSurface *s_bgra = make_surface(0, 1, DISPLAY_W, DISPLAY_H, FLIP_FOURCC_BGRA, 0x200000000ull);
    memset(s_bgra->pixels(), 0x20, (size_t)s_bgra->info.bytesPerRow * DISPLAY_H);
    assert(fbd_ensure_ready(DISPLAY_W, DISPLAY_H, PANEL_W, PANEL_H));
    assert(fbd_hud_update(hud_buf, &port, false));
    assert(fbd_show(s_bgra, whole_src, whole_dst, DISPLAY_W, DISPLAY_H, PANEL_W, PANEL_H, 20));
    flip.pending = false;
    unsigned waiting = 0;
    fbd_mirror(&waiting);
    uint32_t mx0 = (uint32_t)((uint64_t)port.x0 * DISPLAY_W / PANEL_W);
    uint32_t my0 = (uint32_t)((uint64_t)port.y0 * DISPLAY_H / PANEL_H);
    uint32_t *m_corner = (uint32_t *)(void *)(flip.va[flip.shown] + (size_t)my0 * dpuScale.stride) + mx0;
    uint32_t *m_inside = (uint32_t *)(void *)(flip.va[flip.shown] + (size_t)(my0 + 4) * dpuScale.stride) + mx0 + 4;
    assert(*m_corner == 0xff202020u); /* alpha=0 pixel preserves background (opaque) */
    assert(*m_inside != 0xff202020u); /* blended HUD pixel visibly alters screenshot mirror */

    /* Same check on 10-bit L10R surface. */
    MiniIOSurface *s_l10r = make_surface(1, 2, DISPLAY_W, DISPLAY_H, FLIP_FOURCC_L10R, 0x280000000ull);
    uint32_t *lp = (uint32_t *)(void *)s_l10r->pixels();
    for (size_t i = 0; i < (size_t)(s_l10r->info.bytesPerRow / 4u) * DISPLAY_H; i++) {
        lp[i] = (3u << 30) | (100u << 20) | (100u << 10) | 100u;
    }
    assert(fbd_show(s_l10r, whole_src, whole_dst, DISPLAY_W, DISPLAY_H, PANEL_W, PANEL_H, 21));
    flip.pending = false;
    fbd_mirror(&waiting);
    uint32_t *l_corner = (uint32_t *)(void *)(flip.va[flip.shown] + (size_t)my0 * dpuScale.stride) + mx0;
    uint32_t *l_inside = (uint32_t *)(void *)(flip.va[flip.shown] + (size_t)(my0 + 4) * dpuScale.stride) + mx0 + 4;
    assert(*l_corner == ((3u << 30) | (100u << 20) | (100u << 10) | 100u));
    assert(*l_inside != *l_corner && (*l_inside >> 30) == 3u);

    /* D. Terminal fbd_quiesce() unstages both HUD and Island with zero mutexes and restores exact boot CTL bits. */
    unsigned locked = gRouteLocked;
    assert(fbd_quiesce(false));
    assert(gRouteLocked == locked && !fbd.hud && !fbd.island && !fbs.routed);
    assert(flip_rd(FLIP_LM(0) + DIM_LM_STAGE(7) + DIM_STAGE_SRC_SEL) == 0xc0c0u);
    assert(flip_rd(FLIP_LM(0) + DIM_LM_STAGE(6) + DIM_STAGE_SRC_SEL) == 0xc0c0u);
    assert(flip_rd(FLIP_MDP + flipPipe[4].base + FLIP_SSPP_SRC_SIZE) == 0u);
    assert(flip_rd(FLIP_MDP + flipPipe[4].base + FLIP_SSPP_SRC0_ADDR) == 0u);
    assert(flip_rd(FLIP_CTL(0) + FLIP_CTL_FETCH_ACTIVE) == 0x30000u);
    assert(flip_rd(FLIP_CTL(0) + FBD_CTL_PIPE_ACTIVE) == 0x30000u);

    free(hud_buf);
    printf("  [PASS] failure rollback, BGRA/L10R screenshot mirror blend, and quiesce\n");
}

static void test_overlay_switches(void)
{
    reset_all(false);
    IOMobileFramebuffer owner = {};
    gFBInstance = &owner;
    owner.overlayStart();
    auto &o = owner.fOverlay;
    o.metrics.cpu_pct = 42;
    o.metrics.gpu_pct = 81;
    int mask = -1, mode = FB_OVERLAY_MODE_FULL;
    assert(!o.enabled && o.items == 0);
    assert(fb_overlay_control(&mask, FB_OVERLAY_ALL) == EINVAL);
    mask = 256;
    assert(fb_overlay_control(&mask, FB_OVERLAY_ALL) == EINVAL);
    mask = FB_OVERLAY_CPU;
    assert(!fb_overlay_control(&mask, FB_OVERLAY_ALL) && o.items == FB_OVERLAY_CPU && !o.enabled);

    /* With DMA0 unavailable the two software targets each own an independent background. */
    memset(gSplashA, 0x21, flip.bytes);
    memset(gSplashB, 0x32, flip.bytes);
    assert(!fb_overlay_control(&mode, FB_OVERLAY_MODE_COMPACT));
    assert(o.drawn[0] && !o.drawn[1]);
    uint32_t corner = ((o.layout.y0 + 8) * PANEL_W + o.layout.x0 + 8) * 4;
    assert(gSplashA[corner] != 0x21);
    owner.fBase = gSplashB;
    owner.overlayPrepareMirror();
    flip.drew = true;
    owner.overlayAfterLayers(1, gNow, gNow, gNow);
    assert(o.drawn[1] && gSplashB[corner] != 0x32);
    mode = FB_OVERLAY_MODE_COMPACT;
    assert(!fb_overlay_control(&mode, FB_OVERLAY_MODE_COMPACT));
    assert(gSplashA[corner] == 0x21 && o.restore[1]);
    owner.overlayPrepareMirror();
    assert(gSplashB[corner] == 0x32 && !o.drawn[1]);
    mode = 0;
    assert(!fb_overlay_control(&mode, FB_OVERLAY_MODE_COMPACT));
    assert(!o.enabled && o.items == FB_OVERLAY_CPU);
    for (unsigned i = 0; i < flip.bytes; i++) assert(gSplashA[i] == 0x21 && gSplashB[i] == 0x32);

    /* Same-size item changes must also refresh a rotated, static hardware overlay. */
    assert(fbd_ensure_ready(DISPLAY_W, DISPLAY_H, PANEL_W, PANEL_H));
    owner.overlaySetInterfaceOrientation(FB_OVERLAY_ORIENTATION_LANDSCAPE_RIGHT);
    mode = FB_OVERLAY_MODE_COMPACT;
    assert(!fb_overlay_control(&mode, FB_OVERLAY_MODE_COMPACT));
    assert(fbd.hud && fbd.hudLayout.width == 36u && fbd.hudLayout.rotation == FB_OVERLAY_ROTATE_CW);
    uint32_t prev = fbd.hudSlot;
    mask = FB_OVERLAY_GPU;
    assert(!fb_overlay_control(&mask, FB_OVERLAY_ALL) && fbd.hudSlot != prev);
    assert(memcmp(fbd.hudBits, fbd.hudBits + FBD_HUD_SLOT_BYTES, fbd.hudStride * fbd.hudLayout.height) != 0);
    for (unsigned y = 0; y < fbd.hudLayout.height; y++) {
        const uint8_t *row = fbd.hudBits + fbd.hudSlot * FBD_HUD_SLOT_BYTES + y * fbd.hudStride;
        assert(!memcmp(row, o.rotated + y * o.layout.width, o.layout.width * 4));
    }
    mask = FB_OVERLAY_ALL;
    assert(!fb_overlay_control(&mask, FB_OVERLAY_ALL));
    assert(fbd.hudLayout.width > 36u && fbd.hudLayout.height <= FB_OVERLAY_WIDTH);
    owner.overlaySetInterfaceOrientation(FB_OVERLAY_ORIENTATION_PORTRAIT);
    mask = 0;
    assert(!fb_overlay_control(&mask, FB_OVERLAY_ALL));
    assert(fbd.hudLayout.width == FB_OVERLAY_WIDTH && fbd.hudLayout.height == FB_OVERLAY_COMPACT_HEIGHT);
    MiniIOSurface *s = make_surface(0, 1, DISPLAY_W, DISPLAY_H, FLIP_FOURCC_BGRA, 0x200000000ull);
    memset(s->pixels(), 0x20, (size_t)s->info.bytesPerRow * DISPLAY_H);
    assert(fbd_show(s, whole_src, whole_dst, DISPLAY_W, DISPLAY_H, PANEL_W, PANEL_H, 22));
    flip.pending = false;
    unsigned waiting = 0;
    auto mirror_row = [&]() {
        fbd_mirror(&waiting);
        uint32_t y = o.layout.y0 * DISPLAY_H / PANEL_H + 14;
        return (uint32_t *)(void *)(flip.va[flip.shown] + (size_t)y * dpuScale.stride);
    };
    unsigned old_x = o.layout.x0 * DISPLAY_W / PANEL_W + 24;
    assert(mirror_row()[old_x] != 0x20202020u);
    mask = FB_OVERLAY_FPS;
    assert(!fb_overlay_control(&mask, FB_OVERLAY_ALL));
    unsigned new_x = o.layout.x0 * DISPLAY_W / PANEL_W + 24;
    uint32_t *row = mirror_row();
    assert(row[old_x] == 0x20202020u && row[new_x] != 0x20202020u);
    /* A custom, narrow card must not constrain the fixed-size usage page. */
    mode = FB_OVERLAY_MODE_USAGE;
    assert(!fb_overlay_control(&mode, FB_OVERLAY_MODE_USAGE));
    assert(!o.measure_swaps && o.items == FB_OVERLAY_FPS);
    assert(fbd.hudLayout.width == FB_OVERLAY_WIDTH && fbd.hudLayout.height == FB_OVERLAY_HEIGHT);
    owner.overlayRecordDirect(7, gNow, gNow, gNow);
    assert(!o.work.count);
    mode = FB_OVERLAY_MODE_COMPACT;
    assert(!fb_overlay_control(&mode, FB_OVERLAY_MODE_USAGE));
    assert(o.measure_swaps && fbd.hudLayout.width < FB_OVERLAY_WIDTH);
    owner.overlaySetEnabled(false);
    assert(mirror_row()[new_x] == 0x20202020u);
    assert(!fbd.hud && !o.enabled && !gDma0OobWrites);
    gFBInstance = NULL;
    puts("  [PASS] item bounds, idle updates, two shadow buffers and rotated DMA0 redraw");
}

int main(void)
{
    gSplashA = (uint8_t *)calloc(1, FLIP_DPU_SCALE_SLOT_BYTES);
    gSplashB = (uint8_t *)calloc(1, FLIP_DPU_SCALE_SLOT_BYTES);
    test_stage_update_orientations_and_island_coexistence();
    test_failure_rollback_mirror_and_quiesce();
    test_overlay_switches();
    printf("test-fb-direct-hud: PASS\n");
    return 0;
}
'''

MUTATIONS = [
    (
        "wrong-dma-selector",
        "MiniFramebufferDirect.inc",
        "#define FBD_SEL_DMA(n)          (0x00u | (n))",
        "#define FBD_SEL_DMA(n)          (0x40u | (n))",
    ),
    (
        "wrong-dma-fetch-bit",
        "MiniFramebufferDirect.inc",
        "#define FBD_CTL_DMA_FETCH_BIT(n) (1u << (n))",
        "#define FBD_CTL_DMA_FETCH_BIT(n) (1u << (20u + (n)))",
    ),
    (
        "collide-island-stage",
        "MiniFramebufferDirectHud.inc",
        "uint32_t stage = m + DIM_LM_STAGE(picture + 2u);",
        "uint32_t stage = m + DIM_LM_STAGE(picture + 1u);",
    ),
    (
        "drop-quiesce-hud-unstage",
        "MiniFramebufferDirect.inc",
        "if (fbd.hud) {\n\t\tfbd_hud_unstage(false);\n\t}",
        "/* mutated: leave DMA0 HUD staged on quiesce */",
    ),
    (
        "write-qseed3-on-dma0",
        "MiniFramebufferDirectHud.inc",
        "flip_wr(b + FBD_SSPP_MULTIRECT_OP, 0);",
        "flip_wr(b + FBD_SSPP_MULTIRECT_OP, 0);\n\t\tflip_wr(b + FLIP_QSEED3_OFFSET + FLIP_QSEED3_OP_MODE, 0);",
    ),
]


def main() -> int:
    with tempfile.TemporaryDirectory(prefix="fb-direct-hud-") as td:
        src = Path(td) / "test_hud.cpp"
        exe = Path(td) / "test_hud"
        src.write_text(HARNESS)
        env = dict(os.environ)
        env.setdefault("ASAN_OPTIONS", "detect_leaks=0")

        subprocess.run(
            [
                "clang++", "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror",
                "-Wno-unused-function", "-Wno-unused-const-variable",
                "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
                "-I", str(INC_DIR), str(src), "-o", str(exe),
            ],
            check=True,
        )
        subprocess.run([str(exe)], check=True, env=env)

        for name, target_file, old, new in MUTATIONS:
            mut_dir = Path(td) / f"mut_{name}"
            mut_dir.mkdir()
            orig = (INC_DIR / target_file).read_text()
            if old not in orig:
                sys.stderr.write(f"FAIL [mutation {name}]: target not found in {target_file}\n")
                return 1
            (mut_dir / target_file).write_text(orig.replace(old, new, 1))
            if target_file == "MiniFramebufferDirectHud.inc":
                # Also copy MiniFramebufferDirect.inc into mut_dir so #include "MiniFramebufferDirectHud.inc" resolves locally.
                (mut_dir / "MiniFramebufferDirect.inc").write_text((INC_DIR / "MiniFramebufferDirect.inc").read_text())
            mut_exe = mut_dir / "mut_exe"
            comp = subprocess.run(
                [
                    "clang++", "-std=c++17", "-O1", "-Wall", "-Wextra",
                    "-Wno-unused-function", "-Wno-unused-const-variable",
                    "-fsanitize=address,undefined",
                    "-I", str(mut_dir), "-I", str(INC_DIR), str(src), "-o", str(mut_exe),
                ],
                capture_output=True, text=True,
            )
            if comp.returncode != 0:
                sys.stderr.write(f"FAIL [mutation {name} compile error]: {comp.stderr}\n")
                return 1
            run = subprocess.run([str(mut_exe)], capture_output=True, text=True, env=env)
            if run.returncode == 0:
                sys.stderr.write(f"FAIL [mutation {name} survived!]\n")
                return 1
        print(f"mutations: {len(MUTATIONS)}/{len(MUTATIONS)} killed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
