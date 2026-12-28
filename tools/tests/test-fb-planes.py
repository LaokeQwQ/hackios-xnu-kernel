#!/usr/bin/env python3
"""Exercise the real two-plane presenter on the direct-scanout SMMU and MDSS fixture."""
import os
from pathlib import Path
import runpy
import subprocess
import tempfile

HERE = Path(__file__).parent
DIRECT = runpy.run_path(str(HERE / 'test-fb-direct.py'))
KERNEL = DIRECT['INC_DIR']


def method(source, signature):
    start = source.index(signature)
    return source[start:source.index('\n}', start) + 2] + '\n'


def harness():
    driver = (KERNEL / 'MiniIOMobileFramebuffer.cpp').read_text()
    recorder = (KERNEL / 'MiniFramebufferRecord.inc').read_text()
    pacing = (KERNEL / 'MiniFramebufferPacing.inc').read_text()
    base = DIRECT['HARNESS'].split('int main(void)')[0]
    base = base.replace('static unsigned gMdssWrites;', '''static unsigned gMdssWrites, gVideoWrites;
static bool corrupt;
''').replace('gMdssWrites++;', '''gMdssWrites++;
    if (off == FLIP_MDP + flipPipe[2].base + FLIP_SSPP_SRC0_ADDR) {
        gVideoWrites++;
        if (corrupt && value) value ^= 256;
    }''')
    base = base.replace('static char gLastLog[512];', 'static char gLastLog[512], gPlaneLog[512];').replace(
        'gLogs++;', 'if (strstr(gLastLog, ": planes:")) memcpy(gPlaneLog, gLastLog, 512); gLogs++;')
    wire = driver[driver.index('struct rec_header {'):driver.index('extern "C" uint64_t loader_recording')]
    wire += method(driver, 'static uint32_t\nswapWord(')
    return (base + wire + CLASSES + method(pacing, 'bool\nIOMobileFramebuffer::showDirect(') +
            method(recorder, 'void\nIOMobileFramebuffer::recordFrame(') + TESTS)


CLASSES = r'''
#include "MiniFramebufferSwap.h"
#include "MiniFramebufferLayers.inc"
#define PE_initialize_console(...) abort()
#define thread_call_enter_delayed(...) abort()
#define FlushPoC_DcacheRegion(...) abort()
#define REC_STEP 8u
static bool gRecRing;
static uint64_t loader_recording[3];
static unsigned long long micros(uint64_t ns) { return ns / 1000; }
static void recordPlaneOverlap(const uint8_t *, MiniIOSurface **, unsigned, unsigned) { abort(); }
struct IOMobileFramebuffer {
    uint32_t fWidth = DISPLAY_W, fHeight = DISPLAY_H, fPanelWidth = PANEL_W, fPanelHeight = PANEL_H;
    bool fGraphics = true, fDiff, fSingleLayer;
    uint32_t fRowHashRows, fRowSeq, fAllChangedSeq;
    struct { bool enabled, prepared; } fOverlay;
    bool overlaySyncDirect(bool) { abort(); }
    void overlayRecordDirect(uint32_t, uint64_t, uint64_t, uint64_t) { abort(); }
    void frameInfoHold(uint32_t) {}
    int fIsland;
    void islandMask(int *, uint32_t, uint32_t) {}
    bool showDirect(const uint8_t *, MiniIOSurface **, uint64_t, uint64_t, uint64_t);
    uint32_t fLastBy0, fLastBy1, fLastBufSeqBefore, fLastBufSeqAfter, fRecStreamFps;
    bool fRecScanout, fRecHeld, fRecDone, fRecWrapped, fLastAllDirty;
    IOBufferMemoryDescriptor *fRecDesc;
    uint8_t *fRecBase;
    uint64_t fFirstFrame, fRecDurationNs, fRecStartDelayNs, fRecLastAt, fRecFirst, fRecSize, fRecUsed;
    void flushRecCache() { abort(); }
    uint64_t recBytes() const { return fRecUsed; }
    void recordScanout(uint8_t *, uint32_t, uint32_t) { abort(); }
    void recordFrame(const uint8_t *, MiniIOSurface *, MiniIOSurface **, bool, bool, uint64_t);
};
'''

TESTS = r'''
static uint32_t reg(unsigned p, unsigned offset) { return flip_rd(FLIP_MDP + flipPipe[p].base + offset); }
static uint32_t stage(unsigned mixer, unsigned i, unsigned offset = DIM_STAGE_SRC_SEL) {
    return flip_rd(FLIP_LM(mixer) + DIM_LM_STAGE(i) + offset);
}
static void latch() { latched(); fbd_planes_retire(); }
static uint32_t pixel(const uint8_t *bytes, uint32_t stride, unsigned x, unsigned y) {
    return ((const uint32_t *)(bytes + y * stride))[x];
}
static void seed() {
    reset_all();
    for (unsigned i = 0; i < 2; ++i) flip_wr(FLIP_LM(i) + DIM_LM_BG_SRC_SEL, 0xc0c0);
    gFbPlanes = 1;
    gFbDirect = 1;
    gDim = 0;
}
static int32_t crop[] = {0, 4, 490, 863}, dst[] = {358, 81, 490, 863};
static MiniIOSurface *video(unsigned i) {
    auto *s = make_surface(i, i + 1, 496, 872, FLIP_FOURCC_BGRA, 0x200000000ull + i * 0x2000000, 0);
    for (unsigned y = 4; y < 867; ++y) {
        uint32_t *row = (uint32_t *)(s->pixels() + y * s->info.bytesPerRow);
        for (unsigned x = 0; x < 490; ++x) row[x] = 0xffc00000;
    }
    return s;
}
static MiniIOSurface *ui(unsigned i) {
    return make_surface(i, i + 1, DISPLAY_W, DISPLAY_H, FLIP_FOURCC_BGRA, 0x200000000ull + i * 0x2000000, 0);
}
static void pair() {
    seed();
    IOMobileFramebuffer fb{};
    MiniFramebufferLayers layers{};
    MiniIOSurface *layersIn[4] = {};
    auto *v = video(0), *u = ui(1), *v2 = video(2), *u2 = ui(3);
    uint32_t words[SWAP_SIZE/4] = {};
    auto request = (uint8_t *)words;
    uint8_t queued[SWAP_SIZE];
    words[SWAP_ID/4] = 1;
    words[SWAP_LAYERS_SET/4] = 3;
    words[SWAP_SURFACE(0)/4] = v->sid;
    words[SWAP_SURFACE(1)/4] = u->sid;
    words[SWAP_ENABLED(0)/4] = words[SWAP_ENABLED(1)/4] = 1;
    memcpy(request + SWAP_SOURCE(0), crop, sizeof(crop));
    memcpy(request + SWAP_DEST(0), dst, sizeof(dst));
    memcpy(request + SWAP_SOURCE(1), whole_src, sizeof(whole_src));
    memcpy(request + SWAP_DEST(1), whole_dst, sizeof(whole_dst));
    layers.snapshot(request, queued, layersIn);
    gFbPlanes = 0;
    assert(!fb.showDirect(queued, layersIn, 0, 0, 0) && !fbd.ready);
    gFbPlanes = 1;
    assert(fb.showDirect(queued, layersIn, 0, 0, 0));
    assert(fbd.current == u && fbd.under.surface == v && fbd.under.uiSwap == 1);
    assert(fbd.island && fbd.islandFirst == 5);
    for (unsigned n = 0; n < 2; ++n) {
        assert(stage(n, 4) == 0x4342 && stage(n, 5) == 0x4140 && stage(n, 6) == 0x0201);
        assert(stage(n, 5, DIM_STAGE_OP) == 0x600 && stage(n, 4, DIM_STAGE_OP) == 0x400);
        assert(fbs_translate(reg(n + 2, FLIP_SSPP_SRC0_ADDR)) == v->memory->pa + PAGE_SIZE);
        assert(fbs_translate(reg(n, FLIP_SSPP_SRC0_ADDR)) == u->memory->pa + PAGE_SIZE);
        assert(reg(n + 2, FLIP_SSPP_SRC_XY) >> 16 == 4);
        assert(reg(n + 2, FLIP_SSPP_OUT_XY) >> 16 == 81 * PANEL_H / DISPLAY_H);
        assert(reg(n + 2, FLIP_QSEED3_OFFSET + FLIP_QSEED3_OP_MODE) & FLIP_QSEED3_OP_ENABLE);
    }
    assert((reg(3, FLIP_SSPP_OUT_XY) & 65535u) == PANEL_W / 2);
    assert(flip_rd(FLIP_CTL(0) + FLIP_CTL_FETCH_ACTIVE) == 0xf0006);
    assert(flip.flush == (0x3u | 0x4u | (1u << 18) | 0xc0u | FLIP_CTL_FLUSH_CTL));
    assert(!fbd_planes_show(v2,u2,crop,dst,99,3));
    latch();
    unsigned writes = gVideoWrites;
    MiniIOSurfaceDrop(layersIn[0]); MiniIOSurfaceDrop(layersIn[1]);
    words[SWAP_ID/4] = 2;
    words[SWAP_LAYERS_SET/4] = 2;
    words[SWAP_SURFACE(1)/4] = u2->sid;
    layers.snapshot(request, queued, layersIn);
    assert(layersIn[0] == v && layersIn[1] == u2);
    assert(fb.showDirect(queued, layersIn, 0, 0, 0));
    assert(gVideoWrites == writes && fbd.under.reused == 1 && fbd.under.uiSwap == 2);
    assert(fbd.current == u2 && fbd.previous == u && fbd.under.surface == v);
    latch();
    MiniIOSurfaceDrop(layersIn[0]); MiniIOSurfaceDrop(layersIn[1]);
    words[SWAP_ID/4] = 3;
    words[SWAP_LAYERS_SET/4] = 1;
    words[SWAP_SURFACE(0)/4] = v2->sid;
    layers.snapshot(request, queued, layersIn);
    assert(fb.showDirect(queued, layersIn, 0, 0, 0));
    assert(fbd.under.uiSwap == 2 && fbd.under.surface == v2 && fbd.under.previous == v);
    MiniIOSurfaceDrop(layersIn[0]); MiniIOSurfaceDrop(layersIn[1]); layers.reset();
    advance(2 * NSEC_PER_SEC);
    fbd_trim(gNow);
    assert(v->holders == 2 && v2->holders == 2);
    latch();
    fbd_trim(gNow);
    assert(v->holders == 1 && v2->holders == 2);
    printf("paired planes and independent ownership across partial swaps: PASS\n");

    uint32_t stride = u2->info.bytesPerRow;
    ((uint32_t *)(u2->pixels() + 135 * stride))[510] = 0x80000040;
    fbd_copy_rows(gSplashB, 135, 1);
    assert(pixel(gSplashB, stride, 510, 135) == 0xff600040);
    unsigned waiting = 0;
    fbd_mirror(&waiting);
    assert(pixel(gSplashA, stride, 358, 81) == 0xffc00000);
    assert(pixel(gSplashA, stride, 510, 135) == 0xff600040);
    assert(pixel(gSplashA, stride, 357, 81) == 0xff000000);
    assert(pixel(gSplashA, stride, 848, 81) == 0xff000000);
    fb.fRecBase = (uint8_t *)calloc(1, 1024*1024);
    fb.fRecUsed = sizeof(rec_header);
    fb.fRecSize = 1024*1024;
    fb.fRecDurationNs = NSEC_PER_SEC;
    auto *header = (rec_header *)fb.fRecBase;
    header->width = 144; header->height = 313;
    for (unsigned tail = 0; tail < 2; tail++) {
        auto *sample = fb.fRecBase + fb.fRecUsed + sizeof(rec_frame) + (20*144+60)*3;
        fb.recordFrame(tail ? nullptr : queued, nullptr, nullptr, false, true, gNow + tail);
        assert(sample[0] == 192 && sample[1] == 0 && sample[2] == 0);
    }
    free(fb.fRecBase);
    printf("cropped video + premultiplied UI in snapshots, mirror and recording tail: PASS\n");

    int32_t bad[4] = {-1, 0, 1206, 2622};
    assert(!fbd_planes_show(v2, u2, crop, bad, 4, 3));
    flip.drew = false; fbd_copy_result(flip.drew); flip_present(4);
    assert(fbd.under.surface == v2 && fbd.current == u2);
    gFlushTaken = false;
    flip.drew = true; fbd_copy_result(flip.drew); flip_present(5);
    assert(fbd.under.previous == v2 && !fbd.under.surface && !fbd.current);
    assert(!flip_taken(100, false));
    fbd_trim(gNow);
    assert(v2->holders == 2);
    assert(stage(0, 4) == 0xc0c0 && stage(1, 5, DIM_STAGE_OP) == 0x400);
    assert(flip_rd(FLIP_CTL(0) + FLIP_CTL_FETCH_ACTIVE) == 0x30006);
    assert(flip_rd(FLIP_CTL(0) + FLIP_CTL_FLUSH) & (1u<<18));
    gFlushTaken = true; flip_wr(FLIP_CTL(0)+FLIP_CTL_FLUSH,0); latch();
    fbd_trim(gNow);
    assert(v2->holders == 1 && flip.flush == (3u | FLIP_CTL_FLUSH_CTL));
    assert(fbd_planes_show(v2, u2, crop, dst, 6, 3)); latch();
    assert(fbd_show(u, whole_src, whole_dst, DISPLAY_W, DISPLAY_H, PANEL_W, PANEL_H, 7)); latch();
    assert(!fbd.under.surface && fbd.current == u && stage(0, 4) == 0xc0c0);
    assert(fbd_planes_show(v, u2, crop, dst, 8, 3)); latch();
    fbd_report();
    assert(strstr(gPlaneLog, "single=1 paired=5 copied=1 skipped=1 retained_video=1"));
    fbd_copy_result(true); fbd_copy_result(true); fbd_copy_result(false); fbd_report();
    assert(strstr(gPlaneLog, "single=0 paired=0 copied=2 skipped=1 retained_video=0"));
    assert(fbd_quiesce(false));
    assert(pixel(gSplashA, PANEL_W*4, 500, 150) == 0xffc00000);
    assert(!fbs.routed && !fbd.under.surface && stage(0,4) == 0xc0c0 && stage(1,6) == 0xc0c0);
    printf("copy rollback, pending latch, single-layer restore and loader handoff: PASS\n");
}

static void refusal() {
    seed();
    auto *v = video(0), *u = ui(1);
    uint32_t dma = FLIP_MDP + flipPipe[5].base + FLIP_SSPP_SRC_SIZE;
    gDim = 1;
    assert(fbd_ensure_ready(DISPLAY_W,DISPLAY_H,PANEL_W,PANEL_H));
    assert(fbd.islandFirst == 2 && flip_rd(dma) == 0);
    seed();
    v = video(0); u = ui(1);
    flip_wr(dma, 123);
    assert(fbd_ensure_ready(DISPLAY_W,DISPLAY_H,PANEL_W,PANEL_H));
    assert(fbd.islandFirst == 2 && flip_rd(dma) == 123);
    assert(!fbd_planes_show(v,u,crop,dst,1,3));
    seed();
    v = video(0); u = ui(1);
    assert(fbd_ensure_ready(DISPLAY_W,DISPLAY_H,PANEL_W,PANEL_H));
    uint32_t busy = FLIP_LM(1) + DIM_LM_STAGE(4) + DIM_STAGE_SRC_SEL;
    flip_wr(busy, 0xc001);
    assert(!fbd_planes_show(v,u,crop,dst,2,3) && flip_rd(busy) == 0xc001);
    flip_wr(busy, 0xc0c0);
    v->client = v;
    assert(!fbd_planes_show(v,u,crop,dst,2,3));
    v->client = nullptr;
    v->info.planeCount = 2;
    assert(!fbd_planes_show(v,u,crop,dst,2,3));
    v->info.planeCount = 0;
    int32_t outside[4] = {100, 1, INT32_MAX, 21};
    assert(!fbd_planes_show(v,u,crop,outside,2,3));
    gDim = 1;
    assert(!fbd_planes_show(v,u,crop,dst,2,3));
    gDim = 0;
    corrupt = true;
    assert(!fbd_planes_show(v,u,crop,dst,2,3));
    assert(!fbd.under.surface && stage(0,4) == 0xc0c0 && stage(0,5,DIM_STAGE_OP) == 0x400);
    assert(flip_rd(FLIP_CTL(0)+FLIP_CTL_FETCH_ACTIVE) == 0x30006);
    printf("DMA and mixer contention, format, alias, bounds, dim and readback rejection: PASS\n");
}
int main() {
    gSplashA = (uint8_t *)calloc(1, FLIP_DPU_SCALE_SLOT_BYTES);
    gSplashB = (uint8_t *)calloc(1, FLIP_DPU_SCALE_SLOT_BYTES);
    pair(); refusal();
    return 0;
}
'''


def main():
    with tempfile.TemporaryDirectory(prefix='fb-planes-') as td:
        src = Path(td) / 'test.cpp'
        exe = Path(td) / 'test'
        src.write_text(harness())
        subprocess.run(['clang++', '-std=c++17', '-Wall', '-Wextra', '-Werror',
                        '-Wno-unused-function', '-Wno-unused-const-variable', '-fsanitize=address,undefined',
                        '-fno-omit-frame-pointer', '-I', str(KERNEL), str(src), '-o', str(exe)], check=True)
        env = dict(os.environ, ASAN_OPTIONS='detect_leaks=0', UBSAN_OPTIONS='halt_on_error=1')
        subprocess.run([str(exe)], env=env, check=True)


if __name__ == '__main__':
    main()
