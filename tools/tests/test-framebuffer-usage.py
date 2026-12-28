#!/usr/bin/env python3
"""Run the framebuffer mode switch, renderer and two simulated scanout buffers."""
import os
from pathlib import Path
import shlex
import subprocess
import tempfile

FB = Path(__file__).resolve().parents[2] / "xnu/files/iokit/Kernel"

HARNESS = r"""
#include <cassert>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>
#include "MiniFramebufferOverlay.h"

#define TUNABLE(type, name, key, value) type name = value
#define IOLog(...) ((void)0)
#define IONew(type, count) (fail_alloc ? nullptr : new type[count])
#ifndef bzero
#define bzero(ptr, n) memset(ptr, 0, n)
#endif
#define PAGE_SIZE 16384u
#define NSEC_PER_USEC 1000ULL
#define NSEC_PER_MSEC 1000000ULL
static uint32_t refreshHz() { return 120; }
#define NSEC_PER_SEC 1000000000ULL
static uint64_t now = NSEC_PER_SEC;
static uint64_t mach_absolute_time() { return now; }
static uint64_t micros(uint64_t t) { return t / 1000; }
static void absolutetime_to_nanoseconds(uint64_t v, uint64_t *p) { *p = v; }
static void nanoseconds_to_absolutetime(uint64_t v, uint64_t *p) { *p = v; }
static bool fail_alloc;
static unsigned perf_samples, battery_samples, display_samples, fallback_samples;
static struct { bool active; } dpuScale;
static struct {
    bool ready, drew, pending;
    unsigned shown, probe_auto;
    uint64_t probe_deadline;
    uint8_t *va[2];
} flip;
// Exercise the real software blend path. test-fb-direct-hud covers the DMA0 path.
static struct {
    bool ready, hudFailed, hud;
    uint32_t hudRenderedGen, hudRenderedMode;
    fb_overlay_layout hudLayout;
} fbd;
static bool fbd_hud_active() { return false; }
static bool fbd_active() { return false; }
static void fbd_hud_unstage_guarded() { assert(false); }
static void fbd_hud_unstage(bool) { assert(false); }
static bool fbd_hud_update(const uint32_t *, const fb_overlay_layout *, bool) { assert(false); return false; }
static struct { bool *lock; } dcs;
static struct { bool dark; } panel;
static struct { bool paused; uint64_t busy; } still;
static bool fb_pcc_mdss_awake_locked() { assert(false); return false; }
static void panel_rate(bool) { assert(false); }
static void flip_restore_autorefresh() { assert(false); }
static void flip_taken(int, bool) { assert(false); }
static void IOLockWakeup(bool *, void *, bool) { assert(false); }
struct annibale_sleep_hud;
extern "C" void annibale_cpufreq_hud_state(uint32_t *c, bool *p) { *c=0; *p=false; }
extern "C" bool annibale_battery_power_hud(void *, uint32_t) { return false; }
extern "C" bool annibale_soc_sleep_hud(annibale_sleep_hud *) { return false; }
struct ml_topology_info_t { uint32_t num_cpus; };
static const ml_topology_info_t *ml_get_topology_info() { ++perf_samples; return nullptr; }
uint64_t max_mem = 4ull << 30;
unsigned vm_page_free_count, vm_page_pageable_external_count;
extern "C" bool ml_cpu_idle_time(int, uint64_t *) { return false; }
extern "C" void annibale_cpufreq_stats(uint32_t *m, int32_t *t) { m[0]=m[1]=1200; t[0]=t[1]=360; }
extern "C" void annibale_gpu_busy_total(uint64_t *u) { *u=0; }
extern "C" void annibale_gpu_speed(uint32_t *m, uint32_t *c) { *m=500; *c=1; }
extern "C" bool annibale_gpu_temperature(int32_t *t) { *t=390; return true; }
extern "C" int annibale_battery_temperature() { return 30; }
extern "C" int annibale_battery_soh() { return 94; }
extern "C" int annibale_battery_cycle_count() { return 137; }
extern "C" uint32_t annibale_discharge_totals(uint32_t *q, uint32_t *e) {
    ++battery_samples;
    *q=1223400; *e=4817800;
    return 22065000;
}
extern "C" uint32_t annibale_display_totals(uint32_t *ms) {
    ++display_samples;
    *ms=8260000;
    return 32703000;
}
extern "C" int annibale_sensors_accel_xyz(int32_t xyz[3], uint64_t *at) {
    ++fallback_samples;
    xyz[0] = 0; xyz[1] = INT32_MIN; *at=now;
    return 0;
}
static bool held;
static void IOLockLock(bool *m) { assert(!*m); *m=true; }
static void IOLockUnlock(bool *m) { assert(*m); *m=false; }
struct IOMobileFramebuffer {
    uint32_t fPanelWidth=520, fPanelHeight=640, fRowBytes=528*4;
    uint8_t *fBase=nullptr;
    bool *fLock=&held, *fSwapLock=nullptr;
    void *fSwap=nullptr;
    bool fGraphics=true, fPowerOffRequested=false;
    bool fLastAllDirty=true;
    int fLastBy0=0, fLastBy1=640;
    struct { int y0=0, h=0; } fIsland;
    fb_overlay_state fOverlay={};
    @METHODS@
    ~IOMobileFramebuffer() {
        delete[] fOverlay.pixels;
        delete[] fOverlay.rotated;
        for (auto ptr: fOverlay.shadow) delete[] ptr;
    }
};
static IOMobileFramebuffer *gFBInstance;
struct Request { int write, value, result, fail; };
#define SYSCTL_HANDLER_ARGS (Request *req, int arg2)
static int sysctl_io_number(Request *req, int value, size_t size, int *input, int *changed) {
    assert(!held && size == sizeof(int));
    req->result=value;
    *changed=req->write;
    if (req->write) *input=req->value;
    return req->fail;
}
#include "MiniFramebufferOverlay.inc"
@MODE@
static int mode(int value=-1, int fail=0) {
    Request req={value >= 0, value, 0, fail};
    int error=fb_overlay_control(&req, FB_OVERLAY_MODE_USAGE);
    assert(!held);
    return req.write ? error : req.result;
}

int main() {
    assert(mode(3) == ENOTSUP);
    IOMobileFramebuffer small;
    small.fPanelWidth=320;
    small.overlayStart();
    assert(!small.fOverlay.supported && fb_overlay_configure(&small, 3, 0)==ENOTSUP);
    small.fPanelWidth=520; small.fRowBytes=400*4;
    small.overlayStart();
    assert(!small.fOverlay.supported);

    IOMobileFramebuffer fb;
    gFBInstance=&fb;
    fb.overlayStart();
    assert(mode()==0 && !fb.fOverlay.prepared);
    Request saved={1, FB_OVERLAY_TIMING, 0, 0};
    assert(fb_overlay_control(&saved, FB_OVERLAY_ALL)==0);
    assert(fb.fOverlay.items==FB_OVERLAY_TIMING && !fb.fOverlay.prepared && !fb.fOverlay.generation);
    saved.value=0;
    assert(fb_overlay_control(&saved, FB_OVERLAY_ALL)==0);
    assert(mode(4)==EINVAL && mode(1,EIO)==EIO && mode()==0);
    fail_alloc=true;
    assert(mode(3)==ENOMEM && !fb.fOverlay.enabled);
    fail_alloc=false;
    assert(mode(3)==0 && mode()==3);
    auto &ov=fb.fOverlay;
    const uint32_t stride=fb.fRowBytes/4;
    std::vector<uint32_t> ref(stride*fb.fPanelHeight);
    for (unsigned i=0; i<ref.size(); ++i) ref[i]=0xff000000u | ((i*3559u) & 0xffffffu);
    std::vector<uint32_t> target[2]={ref,ref};
    flip.ready=true;
    for (unsigned i=0; i<2; ++i) flip.va[i]=(uint8_t*)target[i].data();
    uint32_t sid=0;
    auto draw=[&](bool changed=true) {
        ++sid;
        if (ov.measure_swaps) fb.overlayNoteSwapBegin(sid,now-2500000);
        const unsigned next=1-flip.shown;
        fb.fBase=flip.va[next];
        flip.drew=changed;
        fb.overlayPrepareMirror();
        fb.overlayAfterLayers(sid,now-900000,now-900000,now-500000);
        if (!changed) return;
        if (ov.enabled) {
            const auto &layout=ov.layout;
            assert(ov.valid[next] && ov.drawn[next]);
            auto expected=ref;
            for (unsigned y=0; y<layout.height; y++) {
                for (unsigned x=0; x<layout.width; x++) {
                    unsigned sx=x, sy=y;
                    if (layout.rotation==FB_OVERLAY_ROTATE_CW) { sx=y; sy=layout.width-1-x; }
                    if (layout.rotation==FB_OVERLAY_ROTATE_CCW) { sx=layout.height-1-y; sy=x; }
                    unsigned at=(layout.y0+y)*stride+layout.x0+x;
                    const auto w = layout.rotation ? layout.height : layout.width;
                    const auto h = layout.rotation ? layout.width : layout.height;
                    assert(at < ref.size() && sx<w && sy<h);
                    expected[at]=fb_pixel_src_over_opaque(ref[at],ov.pixels[sy*w+sx]);
                }
            }
            assert(expected==target[next]);
        } else {
            assert(target[next]==ref);
        }
        flip.shown=next;
    };
    draw(false);
    assert(!battery_samples && !perf_samples && !ov.measure_swaps && !ov.work.count);
    draw(); draw();
    assert(ov.usage.soh==94 && ov.usage.cycles==137 && ov.usage.uah==1223400);
    assert(ov.usage.on_ms==8260000 && ov.usage.known_ms==32703000);
    assert(ov.usage.uwh==4817800 && ov.usage.covered_ms==22065000);
    auto gen=ov.generation;
    assert(mode(3)==0 && ov.generation==gen);
    for (unsigned tick=1; tick<1000; ++tick) {
        now += NSEC_PER_MSEC;
        fb.overlaySample(now);
    }
    assert(battery_samples==1 && display_samples==1 && fallback_samples==1 && !perf_samples);
    now += NSEC_PER_MSEC;
    draw();
    assert(battery_samples==2 && display_samples==2 && fallback_samples==2);
    now+=NSEC_PER_SEC;
    dpuScale.active=true;
    fb.overlayAfterLayers(sid,now-900000,now-900000,now-500000);
    assert(battery_samples==2);
    dpuScale.active=false;
    assert(!ov.work.count);
    assert(mode(1)==0 && mode()==1 && ov.measure_swaps);
    assert(ov.metrics.refresh_hz == 120 && ov.metrics.budget_us == 8333);
    draw(); draw();
    assert(perf_samples==1 && battery_samples==2);
    assert(ov.work.count==2 && ov.work.ca_us[1]==1600 && ov.work.fb_us[1]==500);
    auto &slot=ov.swap_begins[(sid+1)&(FB_OVERLAY_SWAP_SLOTS-1)];
    slot.busy=true;
    const uint32_t old_id=slot.swap_id;
    draw(); // Both producer and consumer skip a contested slot, never spin.
    assert(slot.busy && slot.swap_id==old_id && ov.work.ca_us[2]==0);
    slot.busy=false;
    assert(ov.sample_period==125*NSEC_PER_MSEC && ov.usage_period==NSEC_PER_SEC);
    assert(!ov.chart_count && ov.work.bucket_frames==3);
    now+=124*NSEC_PER_MSEC;
    fb.overlaySample(now);
    assert(!ov.chart_count && ov.work.bucket_frames==3);
    now+=NSEC_PER_MSEC;
    fb.overlaySample(now);
    assert(ov.chart_count==1 && ov.chart_history[0]==12000 && !ov.work.bucket_frames);
    // A sample with no frame must not advance the chart.
    now+=125*NSEC_PER_MSEC;
    fb.overlaySample(now);
    assert(ov.chart_count==1 && ov.chart_next==1);
    // Fill, wrap, then read back oldest first. Distinct durations make
    // stale/rotated slots and an incorrect FPS calculation observable.
    for (unsigned i=0; i<FB_OVERLAY_FRAMES+3; ++i) {
        now+=125*NSEC_PER_MSEC;
        fb_overlay_work_record(&ov.work,10000+i*300,0,8333,false,now/1000);
        fb.overlaySample(now);
    }
    struct fb_overlay_render_input chart={};
    fb_overlay_make_input(&fb,&chart);
    assert(chart.chart_count==FB_OVERLAY_FRAMES);
    for (unsigned i=0; i<chart.chart_count; ++i)
        assert(chart.chart_fps_x100[i]==100000000u/(10000+(i+3)*300));
    assert(mode(3)==0);
    assert(!ov.chart_count && !ov.chart_next);
    fb_overlay_make_input(&fb,&chart);
    assert(chart.usage.soh == 94 && !chart.chart_count);
    assert(mode(1)==0);
    fb_overlay_make_input(&fb,&chart);
    assert(!chart.usage.soh && !chart.chart_count);
    assert(mode(3)==0);
    assert(!ov.work.count && !ov.measure_swaps);
    for (auto orientation: {3u,4u,1u}) {
        fb.overlaySetInterfaceOrientation(orientation);
        draw(); draw();
        assert(mode(0)==0 && target[flip.shown]==ref);
        assert(mode(3)==0);
        draw(); draw();
    }
    Request mask={1, FB_OVERLAY_CPU, 0, 0};
    gen=ov.generation;
    assert(fb_overlay_control(&mask, FB_OVERLAY_ALL) == 0);
    assert(ov.generation==gen && ov.items==FB_OVERLAY_CPU);
    assert(ov.layout.width == FB_OVERLAY_WIDTH && ov.layout.height == FB_OVERLAY_HEIGHT);
    draw(); draw();
    assert(mode(2)==0 && mode()==2 && ov.measure_swaps);
    assert(ov.layout.width < FB_OVERLAY_WIDTH && ov.layout.height == FB_OVERLAY_COMPACT_HEIGHT);
    for (auto orientation: {3u,4u,1u}) {
        fb.overlaySetInterfaceOrientation(orientation);
        draw(); draw();
    }
    assert(mode(3)==0 && !ov.measure_swaps);
    assert(ov.items == FB_OVERLAY_CPU && ov.layout.width == FB_OVERLAY_WIDTH);
    draw(); draw();
    assert(mode(0)==0 && mode()==0);
    draw();
    assert(target[0]==ref && target[1]==ref);
    gFBOverlay=FB_OVERLAY_MODE_USAGE;
    IOMobileFramebuffer startup;
    startup.overlayStart();
    assert(startup.fOverlay.enabled && startup.fOverlay.mode == FB_OVERLAY_MODE_USAGE);
    puts("PASS: overlay readback, power samples, no forced flip, mode changes, rotations and both buffers restored");
}
"""


def main():
    cpp = (FB / "MiniIOMobileFramebuffer.cpp").read_text(encoding="utf-8")
    methods = cpp[cpp.index("void overlayStart(void);"):cpp.index("void overlaySetInterfaceOrientation(")]
    methods += "void overlaySetInterfaceOrientation(uint32_t orientation);"
    ctl = (FB / "MiniFramebufferSysctls.inc").read_text(encoding="utf-8")
    mode = ctl[ctl.index("static int\nfb_overlay_control"):ctl.index("SYSCTL_PROC(")]
    with tempfile.TemporaryDirectory(prefix="fb-usage-") as directory:
        folder = Path(directory)
        (folder / "machine").mkdir()
        (folder / "machine/machine_routines.h").touch()
        source = folder / "test.cpp"
        exe = folder / ("test.exe" if os.name == "nt" else "test")
        source.write_text(HARNESS.replace("@MODE@", mode).replace("@METHODS@", methods), encoding="utf-8")
        cxx = shlex.split(os.environ.get("CXX", "g++" if os.name == "nt" else "c++"))
        san = [] if os.name == "nt" else ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"]
        subprocess.run([*cxx, "-std=c++17", "-O1", "-Wall", "-Wextra", "-Werror", *san,
                        "-I", str(folder), "-I", str(FB), str(source), "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    main()
