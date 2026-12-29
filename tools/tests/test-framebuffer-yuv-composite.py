#!/usr/bin/env python3
"""Exercise YUV blending and non-streaming RWREC003 capture with off-screen 23G90 swaps."""

import os
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
YUV_INC = os.path.join(ROOT, "xnu", "files", "iokit", "Kernel", "MiniFramebufferYuv.inc")

HARNESS = r'''
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <initializer_list>
#include <vector>

#include "MiniFramebufferSwap.h"
#include "MiniFramebufferMirror.h"

/* Run the driver's 23G90 layer selection, blend and non-streaming recorder in memory. */
#define MINISURF_ABI26 26
#define REC_STEP 3u
#define NSEC_PER_SEC 1000000000ull
#define NSEC_PER_MSEC 1000000ull
#define IOLog(...) ((void)0)
#define PE_initialize_console(...) ((void)0)
#define annibale_tl(...) fprintf(trace, __VA_ARGS__)
#define thread_call_enter_delayed(...) abort()
#define FlushPoC_DcacheRegion(...) abort()
static FILE *trace;
static bool gRecRing;
static uint64_t loader_recording[3];
static struct { uint8_t *v_baseaddr; } vinfo;
static struct { bool ready; int shown; uint8_t *va[2]; bool drew; } flip;
static void flip_whole() { flip.drew = true; }
static void flip_dpu_scale_fallback() {}
static bool direct_active;
static bool fbd_active() { return direct_active; }
static void absolutetime_to_nanoseconds(uint64_t now, uint64_t *ns) { *ns = now; }
static void nanoseconds_to_absolutetime(uint64_t ns, uint64_t *now) { *now = ns; }
static unsigned long long micros(uint64_t now) { return now / 1000; }

struct RowTiming {};
struct minisurf_plane { uint32_t width, height, bytesPerRow, bytesPerElement, offset; };
struct MiniIOSurface {
    struct { uint32_t width, height, bytesPerRow, bytesPerElement, offset, allocSize, pixelFormat, planeCount; } info;
    minisurf_plane planes[2];
    uint8_t *kpixels, *kbase;
    uint32_t sharedABI;
    const uint8_t *shared() const { return kbase; }
    uint8_t *pixels() { return kpixels; }
};

// DRIVER_WIRE

struct IOMobileFramebuffer {
    uint8_t *fBase;
    uint32_t fWidth, fHeight, fPanelWidth, fPanelHeight, fRowBytes;
    uint32_t *fColumn;
    bool fColumnValid;
    uint32_t fLayersShown, fStatSurfaces[8], fBufferSeq[2], fRowSeq, fRowHashRows, fAllChangedSeq;
    uint32_t fLastBufSeqBefore, fLastBufSeqAfter;
    int32_t fLastBy0, fLastBy1;
    bool fGraphics, fIslandFresh, fSingleLayer, fLastAllDirty;
    bool fDiff;
    struct { bool enabled, prepared; } fOverlay;
    int fIsland;
    bool overlaySyncDirect(bool) { abort(); }
    void overlayRecordDirect(uint32_t, uint64_t, uint64_t, uint64_t) { abort(); }
    void frameInfoHold(uint32_t) {}
    bool showDirect(const uint8_t *, MiniIOSurface **, uint64_t, uint64_t, uint64_t);
    bool tryDirect(const uint8_t *swap, MiniIOSurface **surfaces) {
        // DRIVER_SINGLE_LAYER
        return showDirect(swap, surfaces, 0, 0, 0);
    }
    bool fRecScanout, fRecHeld, fRecDone, fRecWrapped;
    uint8_t *fRecBase;
    uint32_t *fRecRow;
    uint32_t fRecStreamFps;
    uint64_t fFirstFrame, fRecDurationNs, fRecStartDelayNs, fRecLastAt, fRecFirst, fRecSize, fRecUsed;
    void flushRecCache() { abort(); }
    uint64_t recBytes() const { return fRecUsed; }
    fb_pixel_mirror *mirror;
    fb_pixel_mirror *overlayMirror() { return mirror; }
    void overlayPrepareMirror() {}
    void overlayMarkMirrorValid(int32_t, int32_t, int32_t, int32_t) {}
    bool islandCovers(int32_t, int32_t, int32_t, int32_t) { return false; }
    void islandPanel() {}
    bool drawLayer(MiniIOSurface *s, const int32_t *src, const int32_t *dst, RowTiming *) {
        /* Unscaled BGRA base rows follow drawRows(). All blending runs in the driver. */
        assert(!fSingleLayer && s->info.pixelFormat == 0x42475241);
        int32_t sx = src[0], sy = src[1], sw = src[2], sh = src[3];
        int32_t dx = dst[0], dy = dst[1], dw = dst[2], dh = dst[3];
        if (sw <= 0 || sh <= 0) { sx = sy = 0; sw = (int32_t)s->info.width; sh = (int32_t)s->info.height; }
        if (dw <= 0 || dh <= 0) { dx = dy = 0; dw = (int32_t)fWidth; dh = (int32_t)fHeight; }
        assert(sw == dw && sh == dh && sw > 0 && sh > 0);
        assert(sx >= 0 && sy >= 0 && dx >= 0 && dy >= 0);
        assert(sx + sw <= (int)s->info.width && sy + sh <= (int)s->info.height);
        assert(dx + dw <= (int)fPanelWidth && dy + dh <= (int)fPanelHeight);
        for (int y = 0; y < dh; ++y) {
            auto *row = (uint32_t *)(s->pixels() + (sy + y) * s->info.bytesPerRow) + sx;
            memcpy(fBase + (dy + y) * fRowBytes + dx * 4, row, dw * 4);
            fb_pixel_mirror_row(mirror, dy + y, row, dx, dw);
        }
        flip_whole();
        return true;
    }
    bool drawYuvLayer(MiniIOSurface *, const int32_t *, const int32_t *, bool, MiniIOSurface *);
    void compositeLayerOver(MiniIOSurface *, const int32_t *, const int32_t *);
    void showLayers(const uint8_t *, MiniIOSurface **, uint32_t, bool, uint32_t *, MiniIOSurface **, bool *, RowTiming *);
    void recordScanout(uint8_t *, uint32_t, uint32_t);
    void recordFrame(const uint8_t *, MiniIOSurface *, MiniIOSurface **, bool, bool, uint64_t);
};
#include "MiniFramebufferYuv.inc"
#define FLIP_FOURCC_BGRA FOURCC('B','G','R','A')
#define FLIP_FOURCC_L10R FOURCC('l','1','0','r')
static struct { bool active; uint32_t src_w, src_h, stride, fmt; } dpuScale;
static MiniIOSurface *fbd_pair_ui() { return nullptr; }
static uint32_t fbd_pair_pixel(uint32_t, uint32_t, uint32_t) { abort(); }
// DRIVER_RECORD

/* Use the driver's direct-scanout checks with a simulated DPU. */
static unsigned gFbDirect = 1, gFbPlanes = 0;
static bool fbd_planes_show(MiniIOSurface *, MiniIOSurface *, int32_t *, int32_t *, uint32_t, uint32_t) { abort(); }
static struct { bool failed, hudFailed, hud; } fbd;
static bool fbd_ensure_ready(unsigned, unsigned, unsigned, unsigned) { abort(); }
static void fbd_hud_unstage_guarded() { abort(); }
static bool fbd_show(MiniIOSurface *, int32_t *, int32_t *, unsigned, unsigned, unsigned, unsigned, uint32_t) {
    return true;
}
static void islandMask(int *, unsigned, unsigned) {}
// DRIVER_DIRECT

static uint32_t px_bgra(uint8_t r, uint8_t g, uint8_t b, uint8_t a) {
    return (uint32_t)b | ((uint32_t)g << 8) | ((uint32_t)r << 16) | ((uint32_t)a << 24);
}

static int abs_i(int x) { return x < 0 ? -x : x; }

static void check_rgb(uint32_t px, int er, int eg, int eb, int ea, int tol, const char *label) {
    int b = (int)(px & 0xffu);
    int g = (int)((px >> 8) & 0xffu);
    int r = (int)((px >> 16) & 0xffu);
    int a = (int)((px >> 24) & 0xffu);
    if (abs_i(r - er) > tol || abs_i(g - eg) > tol || abs_i(b - eb) > tol || abs_i(a - ea) > tol) {
        fprintf(stderr, "FAIL %s: got BGRA=(%d,%d,%d,%d) expected (%d,%d,%d,%d) tol=%d\n",
            label, r, g, b, a, er, eg, eb, ea, tol);
        exit(1);
    }
}

static void test_yuv_color_accuracy(void) {
    /* 1. '420v' BT.601 (matrix=6 and default 0): black (16,128,128), white (235,128,128), red/green/blue bars */
    check_rgb(fbYuvToBgra(16, 128, 128, false, 6), 0, 0, 0, 255, 1, "420v-601-black");
    check_rgb(fbYuvToBgra(235, 128, 128, false, 6), 255, 255, 255, 255, 1, "420v-601-white");
    check_rgb(fbYuvToBgra(81, 90, 240, false, 6), 255, 0, 0, 255, 3, "420v-601-red");
    check_rgb(fbYuvToBgra(145, 54, 34, false, 6), 0, 255, 0, 255, 3, "420v-601-green");
    check_rgb(fbYuvToBgra(41, 240, 110, false, 6), 0, 0, 255, 255, 3, "420v-601-blue");
    check_rgb(fbYuvToBgra(81, 90, 240, false, 0), 255, 0, 0, 255, 3, "420v-default-red");

    /* 2. '420v' BT.709 (matrix=1): standard BT.709 limited-range primaries */
    check_rgb(fbYuvToBgra(16, 128, 128, false, 1), 0, 0, 0, 255, 1, "420v-709-black");
    check_rgb(fbYuvToBgra(235, 128, 128, false, 1), 255, 255, 255, 255, 1, "420v-709-white");
    check_rgb(fbYuvToBgra(63, 102, 240, false, 1), 255, 0, 0, 255, 3, "420v-709-red");
    check_rgb(fbYuvToBgra(173, 42, 26, false, 1), 0, 255, 0, 255, 3, "420v-709-green");
    check_rgb(fbYuvToBgra(32, 240, 118, false, 1), 0, 0, 255, 255, 3, "420v-709-blue");

    /* Verify BT.709 vs BT.601 produce distinct chroma weights for same mid-tone YCbCr */
    uint32_t c601 = fbYuvToBgra(128, 60, 200, false, 6);
    uint32_t c709 = fbYuvToBgra(128, 60, 200, false, 1);
    assert(c601 != c709);

    /* 3. '420f' full-range BT.601 and BT.709 */
    check_rgb(fbYuvToBgra(0, 128, 128, true, 6), 0, 0, 0, 255, 1, "420f-601-black");
    check_rgb(fbYuvToBgra(255, 128, 128, true, 6), 255, 255, 255, 255, 1, "420f-601-white");
    check_rgb(fbYuvToBgra(76, 85, 255, true, 6), 255, 0, 0, 255, 3, "420f-601-red");
    check_rgb(fbYuvToBgra(54, 99, 255, true, 1), 255, 0, 0, 255, 3, "420f-709-red");
}

static void test_scaling_and_bounds(void) {
    /* Odd 7x5 Y plane, 4x3 UV plane with padded strides (ASan catches any OOB read) */
    const uint32_t yW = 7, yH = 5, yBPR = 16;
    const uint32_t uvW = 4, uvH = 3, uvBPR = 16;
    uint8_t *yBuf = (uint8_t *)malloc(yH * yBPR);
    uint8_t *uvBuf = (uint8_t *)malloc(uvH * uvBPR);
    memset(yBuf, 145, yH * yBPR);
    for (uint32_t r = 0; r < uvH; r++) {
        for (uint32_t c = 0; c < uvW; c++) {
            uvBuf[r * uvBPR + c * 2] = 54;
            uvBuf[r * uvBPR + c * 2 + 1] = 34;
        }
    }
    struct fb_yuv420_plane_view v = {
        .yBase = yBuf, .uvBase = uvBuf,
        .yW = yW, .yH = yH, .yBPR = yBPR,
        .uvW = uvW, .uvH = uvH, .uvBPR = uvBPR,
        .fullRange = false, .matrix = 6, .p010 = false
    };

    const uint32_t pW = 20, pH = 12, pBPR = pW * 4;
    uint8_t *panel = (uint8_t *)calloc(pH, pBPR);

    /* Destination rect partially outside panel on all 4 edges + oversized src rect */
    bool ok = fbDrawYuv420Rect(panel, pW, pH, pBPR, &v, 0, 0, 100, 100, -4, -3, 24, 15);
    assert(ok);
    const uint32_t *p32 = (const uint32_t *)panel;
    check_rgb(p32[0], 0, 255, 0, 255, 3, "scaled-oob-top-left");
    check_rgb(p32[(pH - 1) * pW + (pW - 1)], 0, 255, 0, 255, 3, "scaled-oob-bot-right");

    /* Invalid negative src origin or completely offscreen dst must return false without touching memory */
    assert(!fbDrawYuv420Rect(panel, pW, pH, pBPR, &v, -1, 0, 4, 4, 0, 0, 10, 10));
    assert(!fbDrawYuv420Rect(panel, pW, pH, pBPR, &v, 0, 0, 4, 4, 30, 0, 40, 10));

    free(panel);
    free(yBuf);
    free(uvBuf);
}

static void test_multilayer_safari_composite(void) {
    /*
     * Simulates Safari b5r84 layers 0x6 (0 7 381 0):
     * - Panel: 32x24 BGRA8888
     * - Layer 2: '420v' 16x12 video (bright green: Y=145, Cb=54, Cr=34) scaled to dst=[4,4,24,16]
     * - Layer 1: 'BGRA' 32x24 UI with:
     *     - opaque dark chrome (20,20,20,255) outside video rect
     *     - transparent cutout (0,0,0,0) over video rect [4..28, 4..20)
     *     - semi-transparent overlay bar (premul 64,0,0,128) at y=6
     *     - opaque white play icon (255,255,255,255) at (16,12)
     */
    const uint32_t pW = 32, pH = 24, pBPR = pW * 4;
    uint8_t *panel = (uint8_t *)calloc(pH, pBPR);

    const uint32_t yW = 16, yH = 12, yBPR = 64;
    const uint32_t uvW = 8, uvH = 6, uvBPR = 64;
    uint8_t *yBuf = (uint8_t *)malloc(yH * yBPR);
    uint8_t *uvBuf = (uint8_t *)malloc(uvH * uvBPR);
    memset(yBuf, 145, yH * yBPR);
    for (uint32_t r = 0; r < uvH; r++) {
        for (uint32_t c = 0; c < uvW; c++) {
            uvBuf[r * uvBPR + c * 2] = 54;
            uvBuf[r * uvBPR + c * 2 + 1] = 34;
        }
    }
    struct fb_yuv420_plane_view v = {
        .yBase = yBuf, .uvBase = uvBuf,
        .yW = yW, .yH = yH, .yBPR = yBPR,
        .uvW = uvW, .uvH = uvH, .uvBPR = uvBPR,
        .fullRange = false, .matrix = 6, .p010 = false
    };

    uint32_t *ui = (uint32_t *)malloc(pH * pBPR);
    for (uint32_t y = 0; y < pH; y++) {
        for (uint32_t x = 0; x < pW; x++) {
            if (x >= 4 && x < 28 && y >= 4 && y < 20) {
                ui[y * pW + x] = 0u; /* transparent cutout */
            } else {
                ui[y * pW + x] = px_bgra(20, 20, 20, 255); /* opaque Safari chrome */
            }
        }
    }
    /* Semi-transparent premultiplied red strip over video at y=6, x=10 */
    ui[6 * pW + 10] = px_bgra(64, 0, 0, 128);
    /* Opaque white play button over video center at (16, 12) */
    ui[12 * pW + 16] = px_bgra(255, 255, 255, 255);

#if defined(MUTATE_SKIP_YUV)
    /* Mutation 1: old MiniIOMobileFramebuffer behavior skips planar YUV layer 2 */
    (void)v;
    assert(fbCompositeOverRect(panel, pW, pH, pBPR, (const uint8_t *)ui, pW, pH, pBPR,
        FOURCC('B','G','R','A'), 0, 0, (int32_t)pW, (int32_t)pH, 0, 0, (int32_t)pW, (int32_t)pH));
#elif defined(MUTATE_REVERSE_ORDER)
    /* Mutation 2: draw UI layer 1 first, then overwrite with YUV layer 2 */
    assert(fbCompositeOverRect(panel, pW, pH, pBPR, (const uint8_t *)ui, pW, pH, pBPR,
        FOURCC('B','G','R','A'), 0, 0, (int32_t)pW, (int32_t)pH, 0, 0, (int32_t)pW, (int32_t)pH));
    assert(fbDrawYuv420Rect(panel, pW, pH, pBPR, &v, 0, 0, (int32_t)yW, (int32_t)yH, 4, 4, 28, 20));
#else
    /* Correct back-to-front: layer 2 YUV video first, then layer 1 premultiplied BGRA UI over it */
    assert(fbDrawYuv420Rect(panel, pW, pH, pBPR, &v, 0, 0, (int32_t)yW, (int32_t)yH, 4, 4, 28, 20));
    assert(fbCompositeOverRect(panel, pW, pH, pBPR, (const uint8_t *)ui, pW, pH, pBPR,
        FOURCC('B','G','R','A'), 0, 0, (int32_t)pW, (int32_t)pH, 0, 0, (int32_t)pW, (int32_t)pH));
#endif

    const uint32_t *out = (const uint32_t *)panel;
    /* 1. Chrome outside video rect */
    check_rgb(out[1 * pW + 1], 20, 20, 20, 255, 0, "safari-chrome");
    /* 2. Video cutout pixel (alpha=0) must show bright green video */
    check_rgb(out[10 * pW + 10], 0, 255, 0, 255, 3, "safari-video-cutout");
    /* 3. Semi-transparent overlay (64,0,0,128) over green (0,255,0,255):
     *    R = 64 + 0 = 64, G = 0 + (255 * 127 + 127)/255 = 127, B = 0, A = 255 */
    check_rgb(out[6 * pW + 10], 64, 127, 0, 255, 2, "safari-semitrans-overlay");
    /* 4. Opaque white play icon over video center must stay white */
    check_rgb(out[12 * pW + 16], 255, 255, 255, 255, 0, "safari-play-icon");

    free(ui);
    free(panel);
    free(yBuf);
    free(uvBuf);
}

struct Slot {
    uint32_t sid;
    MiniIOSurface *surface;
    uint32_t dstHeight;
    uint32_t dstX = 0, dstY = 0, dstWidth = 0;
};

/* The driver draws and records each frame. The host supplies 23G90 swaps and two panel buffers. */
struct Capture {
    IOMobileFramebuffer fb = {};
    std::vector<uint32_t> panel[2];
    std::vector<uint8_t> recording;
    rec_header *header;

    Capture(uint32_t w, uint32_t h, size_t frames, const char *log) {
        flip = {};
        flip.ready = true;
        for (unsigned i = 0; i < 2; i++) {
            panel[i].resize(w * h);
            flip.va[i] = (uint8_t *)panel[i].data();
        }
        recording.resize(sizeof(rec_header) + frames * (sizeof(rec_frame) + (w / REC_STEP) * (h / REC_STEP) * 3));
        header = (rec_header *)recording.data();
        memcpy(header->magic, "RWREC003", 8);
        header->width = w / REC_STEP;
        header->height = h / REC_STEP;
        fb.fWidth = fb.fPanelWidth = w;
        fb.fHeight = fb.fPanelHeight = h;
        fb.fRowBytes = w * 4;
        fb.fGraphics = fb.fRecScanout = true;
        fb.fRecBase = recording.data();
        fb.fRecSize = recording.size();
        fb.fRecUsed = sizeof(*header);
        fb.fRecDurationNs = NSEC_PER_SEC;
        trace = fopen(log, "wb");
        assert(trace);
    }

    const uint8_t *submit(uint32_t id, uint32_t set, uint32_t clear, std::initializer_list<Slot> slots) {
        uint8_t wire[0x588] = {};
        auto put = [&](size_t offset, uint32_t value) { memcpy(wire + offset, &value, sizeof(value)); };
        put(0x98, id);
        put(0x14c, set);
        put(0x150, clear);
        MiniIOSurface *surfaces[SWAP_LAYERS] = {};
        unsigned slot = 0;
        for (const Slot &s : slots) {
            assert(slot < SWAP_LAYERS);
            if (s.sid) {
                put(0x9c + 4 * slot, s.sid);
                put(0xec + 4 * slot, 1);
                put(0xac + 16 * slot + 8, s.surface ? s.surface->info.width : fb.fWidth);
                put(0xac + 16 * slot + 12, s.surface ? s.surface->info.height : fb.fHeight);
                put(0x10c + 16 * slot, s.dstX);
                put(0x10c + 16 * slot + 4, s.dstY);
                put(0x10c + 16 * slot + 8, s.dstWidth ? s.dstWidth : fb.fWidth);
                put(0x10c + 16 * slot + 12, s.dstHeight);
                surfaces[slot] = s.surface;
            }
            slot++;
        }
        const uint8_t *swap = miniFramebufferSwapPayload(wire, sizeof(wire));
        assert(swap && swapWord(swap, SWAP_ID) == id);
        assert(swapWord(swap, SWAP_LAYERS_SET) == set && swapWord(swap, SWAP_LAYERS_CLEARED) == clear);
        assert(!fb.tryDirect(swap, surfaces));
        MiniIOSurface *recorded = nullptr;
        uint32_t layers = 0;
        bool cleared = false;
        flip.drew = false;
        fb.fBase = flip.va[flip.shown ^ 1];
        fb.fLastBufSeqBefore = fb.fBufferSeq[flip.shown ^ 1];
        fb.showLayers(swap, surfaces, swapWord(swap, SWAP_LAYERS_SET), false,
                      &layers, &recorded, &cleared, nullptr);
        assert(layers == (set & ~clear) && flip.drew && !cleared);
        flip.shown ^= 1;
        fb.fLayersShown = layers;
        uint32_t index = header->frames;
        size_t offset = fb.fRecUsed;
        fb.recordFrame(swap, recorded, surfaces, cleared, flip.drew, NSEC_PER_SEC + index * 16667000ull);
        assert(header->frames == index + 1);
        return recording.data() + offset + sizeof(rec_frame);
    }

    void finish(const char *path) {
        assert(!fclose(trace));
        assert(fb.fRecUsed == recording.size());
        FILE *out = fopen(path, "wb");
        assert(out && fwrite(recording.data(), 1, recording.size(), out) == recording.size());
        assert(!fclose(out));
    }
};

static MiniIOSurface bgra_surface(uint32_t w, uint32_t h, uint32_t *pixels) {
    MiniIOSurface s = {};
    s.info = {w, h, w * 4, 4, 0, w * h * 4, FOURCC('B','G','R','A'), 0};
    s.kpixels = (uint8_t *)pixels;
    return s;
}

static void test_single_layer_recording() {
    constexpr uint32_t w = 12, h = 6, sw = 18, sh = 9, pitch = 20;
    Capture capture(w, h, 3, "single.log");
    uint32_t row[w];
    capture.fb.fRecRow = row;
    uint8_t swap[SWAP_SIZE] = {};
    swap[SWAP_SURFACE(0)] = 147;
    swap[SWAP_LAYERS_SET] = swap[SWAP_ENABLED(0)] = 1;
    swap[SWAP_SOURCE(0) + 8] = sw;
    swap[SWAP_SOURCE(0) + 12] = sh;
    swap[SWAP_DEST(0) + 8] = w;
    swap[SWAP_DEST(0) + 12] = h;

    constexpr uint32_t gray = (1u << 20) | (1u << 10) | 1u;
    const uint32_t bgr10[] = {512u << 20, 1023u << 10, 1023u, 512 * gray,
                              3 * gray, 1023u << 20, 1020 * gray, (1023u << 20) | (256u << 10) | 3u};
    const uint8_t expected[8][3] = {{128, 0, 0}, {0, 255, 0}, {0, 0, 255}, {128, 128, 128},
                                     {1, 1, 1}, {255, 0, 0}, {254, 254, 254}, {255, 64, 1}};
    uint32_t l10r[sw * sh] = {}, bgra[sw * sh] = {};
    auto &copy = capture.panel[1];
    copy.assign(pitch * sh, 0xdeadbeef);
    flip.va[1] = (uint8_t *)copy.data();
    /* The recorder samples panel x=1,4,7,10 and y=1,4 before mapping to the 18x9 source. */
    const unsigned cols[] = {1, 6, 10, 15};
    for (unsigned i = 0; i < 8; i++) {
        unsigned x = cols[i % 4], y = i < 4 ? 1 : 6;
        l10r[y * sw + x] = copy[y * pitch + x] = (3u << 30) | bgr10[i];
        bgra[y * sw + x] = px_bgra(expected[i][0], expected[i][1], expected[i][2], 255);
    }
    auto record = [&](MiniIOSurface &s, bool direct) {
        MiniIOSurface *surfaces[SWAP_LAYERS] = {&s};
        unsigned frame = capture.header->frames;
        swap[SWAP_ID] = 1 + frame;
        gFbDirect = direct;
        direct_active = capture.fb.tryDirect(swap, surfaces);
        assert(direct_active == direct && capture.fb.fSingleLayer);
        size_t offset = capture.fb.fRecUsed;
        capture.fb.recordFrame(swap, &s, surfaces, false, true, NSEC_PER_SEC + frame * 16667000ull);
        assert(capture.header->frames == frame + 1);
        const uint8_t *rgb = capture.recording.data() + offset + sizeof(rec_frame);
        for (unsigned i = 0; i < 8; i++) {
            if (memcmp(rgb + i * 3, expected[i], 3)) {
                fprintf(stderr, "single frame %u pixel %u: got %u,%u,%u expected %u,%u,%u\n", frame, i,
                        rgb[i * 3], rgb[i * 3 + 1], rgb[i * 3 + 2], expected[i][0], expected[i][1], expected[i][2]);
                abort();
            }
        }
    };
    auto ten = bgra_surface(sw, sh, l10r);
    ten.info.pixelFormat = FLIP_FOURCC_L10R;
    auto eight = bgra_surface(sw, sh, bgra);
    record(ten, true);
    record(eight, true);
    /* The DPU reads a padded copy. Only the shown slot still contains the submitted pixels. */
    memset(l10r, 0, sizeof(l10r));
    flip.shown = 1;
    dpuScale = {true, sw, sh, pitch * 4, FLIP_FOURCC_L10R};
    record(ten, false);
    dpuScale = {};
    gFbDirect = 1;
    capture.finish("single.bin");
}

static MiniIOSurface gray_surface(uint32_t w, uint32_t h, uint8_t *pixels, uint8_t gray) {
    MiniIOSurface s = {};
    s.info = {w, h, w, 1, 0, w * h * 3 / 2, FOURCC('4','2','0','f'), 2};
    s.planes[0] = {w, h, w, 1, 0};
    s.planes[1] = {w / 2, h / 2, w, 2, w * h};
    s.kpixels = pixels;
    memset(pixels, gray, w * h);
    memset(pixels + w * h, 128, w * h / 2);
    return s;
}

/* The video rectangle extends 13 rows past the transparent window in the UI. */
static void test_video_window() {
    constexpr unsigned w = 144, h = 312, left = 36, top = 2, vw = 72, vh = 128, header = 117;
    const uint32_t chrome = px_bgra(222, 160, 96, 255);
    std::vector<uint32_t> pixels(w * h, chrome), base(vw * vh, px_bgra(96, 96, 96, 255));
    pixels[w + 1] = 0;  // Outside the video. Nothing from the previous frame should show through.
    std::vector<uint8_t> luma(vw * vh * 3 / 2);
    for (unsigned y = top; y < header; ++y) {
        for (unsigned x = left; x < left + vw; ++x)
            pixels[y * w + x] = y == 97 ? px_bgra(110, 0, 0, 128) : 0;
    }
    auto controls = bgra_surface(w, h, pixels.data());
    auto yuv = gray_surface(vw, vh, luma.data(), 96);
    auto bgra = bgra_surface(vw, vh, base.data());
    std::vector<uint32_t> mirror(w * h);
    fb_pixel_mirror view{mirror.data(), 0, 0, w, h};
    Capture capture(w, h, 5, "window.log");
    std::vector<uint32_t> columns(w);
    capture.fb.fColumn = columns.data();
    capture.fb.mirror = &view;
    auto check = [&](unsigned id, unsigned slot, MiniIOSurface *movie, bool missing = false) {
        Slot ui{1, &controls, h}, video{2, movie, vh, left, top, vw};
        Slot extra = missing ? Slot{3, nullptr, h} : Slot{};
        unsigned clear = missing ? 0 : 1u << (2 - slot);
        memset(flip.va[flip.shown ^ 1], 0xcd, w * h * 4);
        capture.fb.fColumnValid = true;
        memset(mirror.data(), 0xa5, w * h * 4);
        const uint8_t *rgb = slot == 0 ? capture.submit(id, 7, clear, {video, ui, extra}) :
                                        capture.submit(id, 7, clear, {extra, ui, video});
        const auto &panel = capture.panel[flip.shown];
        assert(panel == mirror);
        assert(!capture.fb.fColumnValid);
        auto sample = [&](unsigned x, unsigned y) {
            const uint8_t *p = rgb + 3 * ((y / REC_STEP) * (w / REC_STEP) + x / REC_STEP);
            uint32_t px = px_bgra(p[0], p[1], p[2], 255);
            assert(px == panel[y * w + x]);
            return px;
        };
        assert(sample(73, 64) == px_bgra(96, 96, 96, 255));
        assert(sample(34, 118) == chrome && sample(109, 118) == chrome && sample(73, 130) == chrome);
        check_rgb(sample(73, 118), 222, 160, 96, 255, 0, "opaque-comment-header");
        check_rgb(sample(73, 97), 158, 48, 48, 255, 0, "premultiplied-marker");
        assert(panel[w + 1] == 0);
        printf("video slot %u fmt=%08x, UI slot 1: window, marker and header matched\n", slot, movie->info.pixelFormat);
    };
    check(620, 2, &yuv);
    check(621, 0, &bgra);
    check(622, 0, &yuv);
    // A third SID can be reported but not resolved. UI must still be on top.
    check(623, 0, &yuv, true);
    check(624, 0, &bgra, true);
    capture.finish("window.bin");
}

enum class Scene { Marker, Split, SplitWhite };

static void test_two_slot_sequence(Scene scene, const char *log, const char *path) {
    constexpr uint32_t w = 672, h = 384, pixels = w * h;
    /* Slot 1 advances on every swap. Compare slot 0 omitted (507) with explicitly cleared (511). */
    struct Frame { uint32_t overlay, video, set, clear; };
    static const Frame seq[] = {
        {0, 14, 2, 0}, {147, 1, 3, 0}, {148, 2, 3, 0}, {0, 14, 2, 0},
        {148, 1, 3, 0}, {0, 2, 3, 1}, {0, 14, 2, 0}, {147, 1, 3, 0},
    };
    constexpr size_t frames = sizeof(seq) / sizeof(seq[0]);
    Capture capture(w, h, frames, log);
    static uint32_t icons[2][pixels];
    static uint8_t video[3][pixels * 3 / 2];
    for (unsigned i = 0; i < 2; i++) {
        for (unsigned y = 0; y < h; y++) {
            uint8_t shade = y < h / 2 ? 80 : 160;
            uint32_t fill = scene == Scene::Marker ? 0 : px_bgra(shade, shade, shade, 255);
            for (unsigned x = 0; x < w; x++) {
                bool mark = x >= w / 2 - 48 && x < w / 2 + 48 && y >= h / 2 - 48 && y < h / 2 + 48;
                icons[i][y * w + x] = mark ? px_bgra(184, 172 + i * 3, 156, 255) : fill;
            }
        }
    }
    for (uint32_t i = 0; i < frames; i++) {
        const Frame &spec = seq[i];
        uint8_t gray = scene == Scene::SplitWhite && spec.video == 14 ? 255 : 80 + i;
        auto ui = bgra_surface(w, h, spec.overlay ? icons[spec.overlay - 147] : nullptr);
        auto yuv = gray_surface(w, h, video[i % 3], gray);
        const uint8_t *rgb = capture.submit(501 + 2 * i, spec.set, spec.clear,
                                            {{spec.overlay, &ui, h}, {spec.video, &yuv, h}});
        constexpr uint32_t cols = w / REC_STEP, rows = h / REC_STEP;
        const uint8_t *mark = rgb + 3 * ((rows / 2) * cols + cols / 2);
        if (scene != Scene::Marker && i >= 2 && i <= 4) {
            const uint8_t base = scene == Scene::SplitWhite ? 255 : 83;
            assert(rgb[0] == (i == 3 ? base : 80));
            assert(rgb[3 * (cols * rows - 1)] == (i == 3 ? base : 160));
            printf("%s swap %u: video=%u ui=%u\n", scene == Scene::SplitWhite ? "white" : "normal",
                   501 + 2 * i, rgb[0], rgb[3 * (cols * rows - 1)]);
        }
        if (spec.overlay) {
            assert(mark[0] == 184 && mark[1] == 172 + (spec.overlay - 147) * 3 && mark[2] == 156);
            bool split = scene != Scene::Marker;
            for (unsigned c = 0; c < 3; c++) {
                assert(rgb[c] == (split ? 80 : gray));
                assert(rgb[3 * (cols * rows - 1) + c] == (split ? 160 : gray));
            }
        } else {
            for (unsigned p = 0; p < 3 * cols * rows; p++) assert(rgb[p] == gray);
        }
    }
    capture.finish(path);
}

static void test_three_slot_sequence() {
    constexpr uint32_t w = 192, h = 192, pixels = w * h;
    enum Top { Icon, Omitted, Cleared, Missing, Transparent, White };
    enum Middle { Controls, NoControls, WhiteControls };
    struct Frame {
        Top top;
        Middle middle;
        uint32_t set, clear;
        uint8_t icon, video, ui;
    };
    static const Frame seq[] = {
        {Icon,        Controls,      7, 0, 184,  80, 160},
        {Omitted,     Controls,      6, 0,  80,  80, 160},
        {Icon,        Controls,      7, 0, 184,  80, 160},
        {Cleared,     Controls,      7, 1,  80,  80, 160},
        {Missing,     Controls,      7, 0,  80,  80, 160},
        {Transparent, Controls,      7, 0,  80,  80, 160},
        {Icon,        WhiteControls, 7, 0, 184, 255, 255},
        {Omitted,     NoControls,    4, 0,  80,  80,   0},
        {White,       Controls,      7, 0, 255, 255, 255},
        {Icon,        Controls,      7, 0, 184,  80, 160},
    };
    Capture capture(w, h, sizeof(seq) / sizeof(seq[0]), "three.log");
    static uint32_t icons[pixels], controls[pixels], mirror[pixels];
    static uint8_t video[pixels * 3 / 2];
    auto top = bgra_surface(w, h, icons);
    auto middle = bgra_surface(w, h, controls);
    auto yuv = gray_surface(w, h, video, 80);
    /* A single full-screen BGRA surface must reach the simulated DPU. */
    IOMobileFramebuffer single = capture.fb;
    uint8_t swap[SWAP_SIZE] = {};
    swap[SWAP_SURFACE(0)] = 147;
    swap[SWAP_LAYERS_SET] = 1;
    swap[SWAP_ENABLED(0)] = 1;
    MiniIOSurface *one[SWAP_LAYERS] = {&top};
    assert(single.tryDirect(swap, one));
    fb_pixel_mirror copy = {mirror, 0, 0, w, h};
    capture.fb.mirror = &copy;
    unsigned id = 601;
    for (const Frame &f : seq) {
        memset(icons, f.top == White ? 255 : 0, sizeof(icons));
        if (f.top == Icon) {
            for (unsigned y = 30; y < 60; y++) {
                for (unsigned x = 30; x < 60; x++) icons[y * w + x] = px_bgra(184, 172, 156, 255);
            }
        }
        memset(controls, f.middle == WhiteControls ? 255 : 0, sizeof(controls));
        if (f.middle == Controls) {
            for (unsigned i = pixels / 2; i < pixels; i++) controls[i] = px_bgra(160, 160, 160, 255);
        }
        memset(mirror, 0x1d, sizeof(mirror));
        memset(flip.va[flip.shown ^ 1], 0xcd, sizeof(mirror));
        uint32_t sid = f.top == Omitted || f.top == Cleared ? 0 : 147;
        const uint8_t *rgb = capture.submit(id, f.set, f.clear, {
            {sid, f.top == Missing ? nullptr : &top, h},
            {f.middle == NoControls ? 0u : 8u, &middle, h}, {381, &yuv, h / 2}
        });
        assert(!memcmp(mirror, flip.va[flip.shown], sizeof(mirror)));
        auto red = [&](unsigned x, unsigned y) {
            return rgb[3 * ((y / REC_STEP) * (w / REC_STEP) + x / REC_STEP)];
        };
        assert(red(40, 40) == f.icon && red(100, 40) == f.video && red(100, 130) == f.ui);
        printf("swap %u: set=%x clr=%x icon=%u video=%u ui=%u\n", id, f.set, f.clear,
               red(40, 40), red(100, 40), red(100, 130));
        id += 2;
    }
    capture.finish("three.bin");
}

static void test_offpanel_and_failed_underlay(void) {
    constexpr uint32_t W = 64, H = 64;
    std::vector<uint32_t> panel(W * H, 0xcdcdcdcdu);
    std::vector<uint8_t> yuv_storage(W * H * 3 / 2);
    MiniIOSurface yuv = gray_surface(W, H, yuv_storage.data(), 240);
    struct fb_yuv420_plane_view view = {
        .yBase = yuv_storage.data(), .uvBase = yuv_storage.data() + W * H,
        .yW = W, .yH = H, .yBPR = W, .uvW = W / 2, .uvH = H / 2, .uvBPR = W,
        .fullRange = true, .matrix = 1u, .p010 = false,
    };
    /* Off-left (px1 <= 0) and off-top (py1 <= 0) rects must clip empty, never wrap unsigned. */
    assert(!fbDrawYuv420Rect((uint8_t *)panel.data(), W, H, W * 4, &view, 0, 0, W, H, -40, 0, -4, H));
    assert(!fbDrawYuv420Rect((uint8_t *)panel.data(), W, H, W * 4, &view, 0, 0, W, H, 0, -40, W, -4));
    for (uint32_t px : panel) assert(px == 0xcdcdcdcdu);

    std::vector<uint32_t> ui_pixels(W * H, 0u);
    for (uint32_t y = 40; y < 56; y++) {
        for (uint32_t x = 8; x < 56; x++) ui_pixels[y * W + x] = px_bgra(200, 120, 40, 255);
    }
    assert(!fbCompositeOverRect((uint8_t *)panel.data(), W, H, W * 4, (const uint8_t *)ui_pixels.data(),
        W, H, W * 4, FOURCC('B','G','R','A'), 0, 0, W, H, -32, 0, -2, H));
    assert(!fbCompositeOverRect((uint8_t *)panel.data(), W, H, W * 4, (const uint8_t *)ui_pixels.data(),
        W, H, W * 4, FOURCC('B','G','R','A'), 0, 0, W, H, 0, -32, W, -2));
    for (uint32_t px : panel) assert(px == 0xcdcdcdcdu);

    /* Off-panel or invalid YUV underlay must not set hasUnderlay, so slot 1 overwrites stale fBase. */
    MiniIOSurface ui = bgra_surface(W, H, ui_pixels.data());
    IOMobileFramebuffer fb = {};
    fb.fBase = (uint8_t *)panel.data();
    fb.fWidth = fb.fPanelWidth = W;
    fb.fHeight = fb.fPanelHeight = H;
    fb.fRowBytes = W * 4;
    fb.fGraphics = true;
    fb.fSingleLayer = false;
    MiniIOSurface *surfaces[SWAP_LAYERS] = {nullptr, &ui, &yuv, nullptr};
    for (int mode = 0; mode < 2; mode++) {
        std::fill(panel.begin(), panel.end(), 0xcdcdcdcdu);
        uint8_t wire[SWAP_SIZE] = {};
        uint32_t sid1 = 10, sid2 = 20;
        memcpy(wire + SWAP_SURFACE(1), &sid1, 4);
        memcpy(wire + SWAP_SURFACE(2), &sid2, 4);
        int32_t bad_src[4] = {mode == 1 ? -4 : 0, 0, (int32_t)W, (int32_t)H};
        int32_t bad_dst[4] = {0, mode == 0 ? -40 : 0, (int32_t)W, mode == 0 ? 32 : (int32_t)H};
        memcpy(wire + SWAP_SOURCE(2), bad_src, sizeof(bad_src));
        memcpy(wire + SWAP_DEST(2), bad_dst, sizeof(bad_dst));
        uint32_t layers = 0;
        bool cleared = false;
        MiniIOSurface *recorded = nullptr;
        fb.showLayers(wire, surfaces, 0x6u, false, &layers, &recorded, &cleared, nullptr);
        assert(layers == 0x6u && !cleared);
        /* Transparent UI cutout is clean black (0), never 0xcd stale ghosting or smeared YUV. */
        assert(panel[10 * W + 10] == 0u);
        assert(panel[48 * W + 20] == px_bgra(200, 120, 40, 255));
    }
}

int main(void) {
    assert(fbIsBiplanarYuv8(FOURCC('4','2','0','v'), 2));
    assert(fbIsBiplanarYuv8(FOURCC('4','2','0','f'), 2));
    assert(!fbIsBiplanarYuv8(FOURCC('B','G','R','A'), 0));
    assert(!fbIsBiplanarYuv8(FOURCC('4','2','0','v'), 0));
    test_yuv_color_accuracy();
    test_scaling_and_bounds();
    test_multilayer_safari_composite();
    test_single_layer_recording();
    test_video_window();
    test_two_slot_sequence(Scene::Marker, "loader.log", "recording.bin");
    test_two_slot_sequence(Scene::Split, "normal.log", "normal.bin");
    test_two_slot_sequence(Scene::SplitWhite, "white.log", "white.bin");
    test_three_slot_sequence();
    test_offpanel_and_failed_underlay();
    puts("MiniFramebufferYuv host test: 420v (BT.601/BT.709), 420f, bounds/scaling, and Safari multi-layer srcOver passed");
    return 0;
}
'''


def driver_harness():
    directory = os.path.dirname(YUV_INC)
    with open(os.path.join(directory, "MiniIOMobileFramebuffer.cpp"), encoding="utf-8") as f:
        driver = f.read()
    wire = driver[driver.index("struct rec_header {"):driver.index('extern "C" uint64_t loader_recording')]
    start = driver.index("static uint32_t\nswapWord(")
    wire += driver[start:driver.index("\n}", start) + 2]
    with open(os.path.join(directory, "MiniFramebufferRecord.inc"), encoding="utf-8") as f:
        recorder = f.read()
    methods = recorder[recorder.index("void\nIOMobileFramebuffer::recordScanout("):
                       recorder.index('extern "C" int\nannibale_fb_rec_arm(')]
    start = driver.index("fSingleLayer = swapWord(swap, SWAP_SURFACE(0))")
    single_layer = driver[start:driver.index("if (!fSingleLayer)", start)]

    def function(name, signature):
        source = (Path(directory) / name).read_text(encoding="utf-8")
        start = source.index(signature)
        return source[start:source.index("\n}", start) + 2] + "\n"

    convert = function("MiniFramebufferDpuScale.inc", "static inline uint32_t\ndpu_scale_l10r_to_bgra(")
    direct = function("MiniFramebufferDirect.inc", "static bool\nfbd_eligible(")
    direct += function("MiniFramebufferPacing.inc", "bool\nIOMobileFramebuffer::showDirect(")
    harness = HARNESS.replace("// DRIVER_WIRE", wire).replace("// DRIVER_RECORD", convert + methods)
    return harness.replace("// DRIVER_SINGLE_LAYER", single_layer).replace("// DRIVER_DIRECT", direct)


def build_and_run(tmpdir, name, extra_defines=()):
    src = os.path.join(tmpdir, f"{name}.cpp")
    exe = os.path.join(tmpdir, name)
    with open(src, "w", encoding="utf-8") as f:
        f.write(driver_harness())
    cmd = [
        "clang++", "-std=c++17", "-O1", "-g",
        "-Wall", "-Wextra", "-Werror",
        "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
        f"-I{os.path.dirname(YUV_INC)}",
        *[f"-D{d}" for d in extra_defines],
        src, "-o", exe,
    ]
    subprocess.run(cmd, check=True)
    return subprocess.run([exe], cwd=tmpdir, capture_output=True, text=True)


def check_recordings(directory):
    single = (directory / "single.log").read_bytes().splitlines()
    assert len(single) == 3
    for row, fmt in zip(single, (b"1 fmt=0x6c313072", b"1 fmt=0x42475241", b"0 fmt=0x6c313072")):
        assert row.endswith(b" resolved=0x1 en=0x1 empty_src=0x0 empty_dst=0x0 direct=" + fmt), row
    print("RWREC003: direct L10R/BGRA and padded L10R scanout matched all eight RGB samples")
    normal = (directory / "normal.log").read_bytes()
    assert normal == (directory / "white.log").read_bytes()
    rows = normal.splitlines()
    assert len(rows) == 8 and all(row.startswith(b"tl: rec ") for row in rows)
    assert b"swap 507 " in rows[3] and b"set 0x2 clr 0x0 sids 0,14,0,0" in rows[3]
    assert b"swap 511 " in rows[5] and b"set 0x3 clr 0x1 sids 0,2,0,0" in rows[5]
    assert (directory / "normal.bin").read_bytes() != (directory / "white.bin").read_bytes()
    assert (directory / "three.log").read_bytes().count(b"tl: rec ") == 10
    print(f"G51: identical traces ({len(normal)} bytes), different recordings, 10 three-slot frames matched")


def main():
    with tempfile.TemporaryDirectory(prefix="fb-yuv-test-") as tmp:
        res = build_and_run(tmp, "yuv_ok")
        if res.returncode != 0:
            sys.stderr.write(res.stdout + res.stderr)
            return 1
        print(res.stdout.strip())
        check_recordings(Path(tmp))

        for mut in ("MUTATE_SKIP_YUV", "MUTATE_REVERSE_ORDER"):
            mres = build_and_run(tmp, f"yuv_{mut.lower()}", extra_defines=(mut,))
            if mres.returncode == 0:
                sys.stderr.write(f"ERROR: mutation {mut} unexpectedly passed!\n")
                return 1
            print(f"mutation {mut}: rejected as expected ({mres.stderr.strip().splitlines()[0]})")
    print("PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
