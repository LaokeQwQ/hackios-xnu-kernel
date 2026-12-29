#!/usr/bin/env python3
"""Build the real Still + touch + resume path in production declaration order."""
from pathlib import Path
import subprocess
import tempfile

KERNEL = Path(__file__).resolve().parents[2] / "xnu/files/iokit/Kernel"


def source(name):
    return (KERNEL / name).read_text(encoding="utf-8")


def section(text, first, last):
    start = text.index(first)
    return text[start:text.index(last, start)]


STUB = r"""
#include <stdio.h>
#include <stdint.h>
#include <errno.h>
#include <assert.h>
#include "MiniFramebufferWave65.h"
#ifndef __unused
#define __unused __attribute__((unused))
#endif
#define NSEC_PER_MSEC 1000000ULL
#define FLIP_INTF(n) 0
#define FLIP_INTF_TEAR_VSYNC 0
#define FLIP_INTF_AUTOREFRESH 1
#define FLIP_CTL(n) 0
#define FLIP_CTL_FLUSH 2
#define FLIP_AUTOREFRESH_ENABLE (1u<<31)
#define FLIP_EXTERNAL_TE (1u<<20)
#define DSI_STATUS 0
#define DSI_STATUS_DMA_BUSY 1
#define DSI_STATUS_MDP_BUSY 2
#define MAX(x,y) (((x)>(y))?(x):(y))
#define TUNABLE(t,n,s,d) const t n = 120u /* fb_hz=120; boot tunables are not writable */
#define DCS_READY 2
using thread_call_param_t = void *;
using thread_call_t = void(*)(void*,void*);
using IOSimpleLock = int;
static int dcs_lock, spin;
struct IOMobileFramebuffer {bool fPowerOffRequested; int fSwapLock, fSwap;} instance, *gFBInstance = &instance;
static struct {int* lock; int state; unsigned dsi;} dcs = {&dcs_lock,DCS_READY,1};
static struct {bool asleep,dark;} panel;
static struct {bool ready;} dim;
static struct {unsigned probe_te,probe_auto,flush,intf,mdss,probe_deadline;bool ready,needStart,pending;} flip;
static unsigned regs[3] = {120,0x80000001u,0}, frames, writes, callbacks, increments = 12;
static uint64_t now = 10000;
static bool bus_error, inject_touch, safe;
static bool annibale_safe_graphics_boot(){return safe;}
static void PE_parse_boot_argn(const char*,void*,size_t){}
static void IOLog(const char*,...){}
static uint32_t dcs_frames(){return frames;}
static uint32_t dcs_rd(uint32_t){return 0;}
static const char* dcs_send(const uint32_t*,int,int){
    assert(!spin); ++writes; return bus_error?"timeout":nullptr;
}
static uint32_t flip_rd(uint32_t n){return regs[n];}
static void flip_wr(uint32_t n,uint32_t v){regs[n]=v;}
static uint64_t mach_absolute_time(){return now*NSEC_PER_MSEC;}
static void nanoseconds_to_absolutetime(uint64_t n,uint64_t* t){*t=n;}
static void absolutetime_to_nanoseconds(uint64_t n,uint64_t* t){*t=n;}
static void clock_interval_to_deadline(uint32_t,uint64_t,uint64_t*){}
static void IOSleep(uint32_t t){assert(!spin); now+=t; frames+=increments;}
static void thread_call_enter_delayed(thread_call_t f,uint64_t){assert(f && !spin);}
static void thread_call_enter(thread_call_t f){assert(f); ++callbacks;}
static thread_call_t thread_call_allocate(thread_call_t f,void*){return f;}
static void IOLockLock(int* l){assert(!spin && !*l);*l=1;}
static void IOLockUnlock(int* l){assert(!spin && *l);*l=0;}
static void IOLockLock(int){}
static void IOLockUnlock(int){}
static void IOLockWakeup(...){}
static IOSimpleLock* IOSimpleLockAlloc(){return &spin;}
static void IOSimpleLockLock(IOSimpleLock* l){assert(!*l);*l=1;}
extern "C" void MiniIOMobileFramebufferTouched(void);
static void IOSimpleLockUnlock(IOSimpleLock* l){
    assert(*l); *l=0;
    // Deliver a waiting touch at the precise boundary where the old idle callback
    // dropped the lock after its snapshot, but before writing the stale divider.
    if (inject_touch) {inject_touch=false; MiniIOMobileFramebufferTouched();}
}
"""

CHECK = r"""
int main(){
    flip.ready=true; flip.intf=1; flip.mdss=1;
    still_ar_init();
    assert(refreshHz()==120 && !gFBIdleDrop);
    gStill=0;
    increments=6;
    assert(still_set_refresh_hz(60)==0);
    assert(still.slow && !still.touched && refreshHz()==60);
    MiniIOMobileFramebufferTouched();
    still_frame(mach_absolute_time()-10*NSEC_PER_MSEC);
    assert(callbacks==0 && still.slow && refreshHz()==60);

    bus_error=true;
    assert(still_set_refresh_hz(120)==EIO && refreshHz()==60 && still.slow);
    bus_error=false;
    increments=12;
    assert(still_set_refresh_hz(120)==0 && refreshHz()==120 && !still.slow);
    unsigned previous=regs[0];
    assert(still_set_refresh_hz(90)==EIO && refreshHz()==120 && regs[0]==previous);
    increments=0;
    assert(still_set_refresh_hz(60)==EIO && refreshHz()==120 && !still.slow && regs[0]==previous);
    unsigned before=writes;
    panel.asleep=true;
    assert(still_set_refresh_hz(60)==EBUSY && writes==before);
    panel.asleep=false;
    dcs.dsi=0;
    assert(still_set_refresh_hz(60)==ENOTSUP && writes==before);
    dcs.dsi=1;
    safe=true;
    assert(still_set_refresh_hz(60)==ENOTSUP && writes==before);
    safe=false;

    gStill=2; gFBIdleDrop=1;
    still_note_flip_fast();
    now+=6000; inject_touch=true;
    still_ar_idle_cb(nullptr,nullptr);
    assert(still_ar.touch_last_ms==now && still_ar.cur_div==1 && (regs[1]&65535u)==1);
    now+=6000;
    still_ar_idle_cb(nullptr,nullptr);
    assert(still_ar.cur_div==4 && (regs[1]&65535u)==4);
    still_step();
    assert(still.paused && flip.probe_auto==0x80000004u);
    MiniIOMobileFramebufferTouched();
    assert(!(regs[1]&FLIP_AUTOREFRESH_ENABLE));
    still_note_flip_fast();
    assert(flip_restore_autorefresh());
    assert(!still.paused && (regs[1]&65535u)==1 && still_ar.cur_div==1);

    still_step();
    assert(still.paused);
    increments=9;
    assert(still_set_refresh_hz(90)==0);
    assert(flip_restore_autorefresh() && refreshHz()==90 && regs[0]==80 && !still.paused);
    assert(!spin && !dcs_lock);
    puts("PASS: Wave65 live rate, rollback, idle/touch ordering and first resumed frame");
}
"""


def main():
    fb = source("MiniIOMobileFramebuffer.cpp")
    flip = source("MiniFramebufferFlip.inc")
    controls = source("MiniFramebufferSysctls.inc")
    before, after = fb.split('#include "MiniFramebufferFlip.inc"')
    snippet = STUB + "\n".join(line for line in before.splitlines() if "refreshHz(void)" in line)
    snippet += "\n" + next(line for line in flip.splitlines() if line.startswith("static bool flip_restore_autorefresh("))
    snippet += '\n#include "MiniFramebufferStill.inc"\n'
    snippet += section(flip, "static bool\nflip_restore_autorefresh(", "/* The timed probe restores")
    snippet += next(line for line in after.splitlines() if line.startswith("#define kFBRefreshHz")) + "\n"
    snippet += next(line for line in after.splitlines() if "gRefreshHz," in line) + "\n"
    snippet += section(after, "static inline uint32_t\nrefreshHz(void)", "static inline uint32_t\nrecStep(void)")
    snippet += section(controls, "static void\nstill_over(", "/* fb_still, set at run time")
    with tempfile.TemporaryDirectory(prefix="wave65-live-") as tmp:
        path = Path(tmp) / "live"
        subprocess.run(["clang++", "-std=c++17", "-O1", "-fsanitize=address,undefined",
                        "-fno-sanitize-recover=all", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
                        "-I", str(KERNEL), "-x", "c++", "-", "-o", str(path)],
                       input=snippet + CHECK, text=True, check=True)
        subprocess.run([str(path)], check=True, timeout=10)


if __name__ == "__main__":
    main()
