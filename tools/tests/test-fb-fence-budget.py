#!/usr/bin/env python3
"""Exercise the real swap fence wait and drop path with simulated latch and mach clocks."""
from pathlib import Path
import os
import shlex
import subprocess
import tempfile

KERNEL = Path(__file__).resolve().parents[2] / "xnu/files/iokit/Kernel"
HARNESS = r"""
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>

#define NSEC_PER_MSEC 1000000ULL
#define NSEC_PER_USEC 1000ULL
#include "MiniFramebufferSwap.h"
struct MiniIOSurface { uint32_t drawn=1; uint64_t drawnSince=1, complete=0; };
static void IOLog(const char *, ...) {}
static void still_frame(uint64_t) {}
static void still_note_flip_fast() {}
static uint8_t front, back;
static int queue_token, fb_token;
static void *locked;
static unsigned wakes, polls, probes, acquisitions, slow_acquisition;
static uint64_t now, lock_cost, resume_cost, queue_cost;
static void IOLockLock(void *lock) {
    assert(lock && !locked);
    if (lock==&fb_token) {
        assert(++acquisitions<80);
        if (acquisitions==slow_acquisition) now+=lock_cost;
    } else if (lock==&queue_token) {
        now+=queue_cost;
        queue_cost=0;
    }
    locked=lock;
}
static void IOLockUnlock(void *lock) { assert(lock && locked==lock); locked=nullptr; }
static void IOLockWakeup(void *lock, void *, bool) { assert(lock==&queue_token && locked==lock); ++wakes; }
struct IOMobileFramebuffer {
    bool waitDrawn(MiniIOSurface *, uint64_t);
    void flipWatchdog();
    bool show(const uint8_t *, MiniIOSurface **);
    bool canSettle(const uint8_t *, MiniIOSurface **, bool);
    void finishSwapLocked();
    void swapEnded(uint32_t, bool);
    void frameInfoDone(uint32_t id, uint64_t) { assert(!locked && id==52); ++notifications; }

    void *fSwapLock=&queue_token, *fLock=&fb_token;
    uint8_t *fBase=&front;
    uint64_t fStatWaiting=0;
    bool fGPUStopSaid=false, fDrewNearest=false, copied=false;
    uint32_t fStatLost=0, fSwapFirst=0, fSwapsWaiting=2, notifications=0;
    uint32_t fInFlight[SWAPS_IN_FLIGHT]={51,52,53}, fInFlightCount=3, fOnGlass=50, fOnGlassUI=0;
};
static struct { struct { uint32_t uiSwap=0; } under; } fbd;
static bool fbd_active() { return false; }
static struct {
    bool pending, ready, taken_valid;
    uint32_t probe_auto, late, shown, flush;
    uint64_t due, watch_began, taken;
    uint32_t intf, taken_frame;
    uint8_t *va[2];
} flip;
static uint64_t taken, stopped, calls, watches, longest;
static uint64_t mach_absolute_time() { return now; }
static void nanoseconds_to_absolutetime(uint64_t ns, uint64_t *t) { *t=ns/10; }
static void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) { *ns=t*10; }
static constexpr uint64_t ms(uint64_t n) { return n*NSEC_PER_MSEC/10; }
static bool MiniIOSurfaceDrawn(MiniIOSurface *s, uint64_t timeout) {
    assert(s && ++calls<1000 && timeout<=10000);
    if (longest<timeout) longest=timeout;
    uint64_t ready=s->complete, end=now+ms(timeout);
    if (ready<=end && ready<stopped) { if (ready>now) now=ready; return true; }
    now=stopped<end ? stopped : end;
    return false;
}
static bool MiniIOSurfaceGPUStopped() { return now>=stopped; }
// Simulate a CTL that takes the preceding flush late, or not at all.
static bool flip_resume_probe(const char *) {
    assert(locked==&fb_token);
    // Test fuse only: do not let a regression hang the host.
    if (++probes>64) flip.probe_auto=1;
    if (probes==1) now+=resume_cost;
    return !flip.probe_auto;
}
// The polling loop is real. Model only the CTL register and passage of time.
#define FLIP_CTL(i) 0u
#define FLIP_CTL_FLUSH 0u
#define TUNABLE(type, name, arg, init) type name = init
static void clock_delay_until(uint64_t when) { if (when>now) now=when; }
static void delay(uint32_t us) { now+=us*NSEC_PER_USEC/10; }
static void IOSleep(uint32_t n) { now+=ms(n); }
#define FLIP_INTF(i) 0u
#define FLIP_INTF_FRAME_COUNT 0u
static uint32_t flip_rd(uint32_t) {
    assert(locked==&fb_token && flip.pending && ++polls<10000);
    return now>=taken ? 0u : flip.flush;
}
void IOMobileFramebuffer::flipWatchdog() {
    assert(!locked);
    ++watches;
    if (now>=taken) flip.pending=false;
}
/* CODE */
int main() {
    MiniIOSurface s;
    IOMobileFramebuffer fb;
    const uint64_t never=UINT64_MAX;
    const uint64_t wait=SWAP_GPU_MS;
    struct Case {
        const char *name; bool pending; uint64_t due, latch, fence, stop, end; bool result;
    };
    const Case cases[] = {
        {"ordinary",false,0,never,ms(4),never,ms(4),true},
        {"no-flip",false,0,never,never,never,ms(wait),false},
        {"lost-latch",true,0,never,never,never,ms(wait),false},
        {"early-latch",true,ms(8),ms(8),never,never,ms(wait),false},
        {"completion",true,ms(8),ms(8),ms(12),never,ms(12),true},
        {"on-boundary",true,0,never,ms(wait),never,ms(wait),true},
        {"late-fence",true,0,never,ms(wait+1),never,ms(wait),false},
        {"stopped",true,0,never,never,ms(7),ms(7),false},
        {"late-flip",true,ms(wait+100),never,never,never,ms(wait),false},
    };
    unsigned errors=0;
    for (auto c: cases) {
        flip.pending=c.pending; flip.due=c.due;
        now=calls=watches=longest=0;
        s.complete=c.fence; taken=c.latch; stopped=c.stop;
        bool actual=fb.waitDrawn(&s,now);
        if (actual!=c.result || now!=c.end || longest>wait ||
                (!strcmp(c.name,"early-latch") && watches==0)) {
            std::fprintf(stderr,"%s: elapsed=%llu ms expected=%llu result=%d wanted=%d\n",
                c.name,(unsigned long long)(now/ms(1)),(unsigned long long)(c.end/ms(1)),actual,c.result);
            ++errors;
        }
    }
    struct Frame {
        const char *name; uint64_t done[4], stop, end, polls; bool displayed;
    };
    const Frame frames[] = {
        {"no-layers",{0,0,0,0},never,0,0,true},
        {"four-ready",{ms(2),ms(5),ms(8),ms(2)},never,ms(8),4,true},
        {"four-blocked",{never,never,never,never},never,ms(wait),1,false},
        {"late-retained",{ms(wait-10),0,0,ms(wait+10)},never,ms(wait),2,false},
        {"just-in-time",{ms(wait),ms(wait),ms(1),ms(wait)},never,ms(wait),4,true},
        {"late-last",{ms(wait),ms(1),ms(wait),ms(wait+1)},never,ms(wait),4,false},
        {"stop-in-second",{ms(1),never,never,never},ms(6),ms(6),2,false},
        {"all-retained",{0,0,0,never},never,ms(wait),1,false},
    };
    for (const auto &f:frames) {
        IOMobileFramebuffer screen;
        uint8_t swap[SWAP_SIZE]={};
        uint32_t id=52, set=f.done[0] ? 1 : 0; // all other layers are carried over
        memcpy(swap+SWAP_ID,&id,sizeof(id));
        memcpy(swap+SWAP_LAYERS_SET,&set,sizeof(set));
        MiniIOSurface surfaces[SWAP_LAYERS], *layers[SWAP_LAYERS]={};
        const uint64_t base=ms(3791);
        for (unsigned i=0;i<SWAP_LAYERS;++i) {
            if (!f.done[i]) continue;
            layers[i]=&surfaces[i];
            surfaces[i].complete=f.done[i]==never ? never : base+f.done[i];
        }
        now=base; calls=watches=wakes=0; flip.pending=false;
        taken=never; stopped=f.stop==never ? never : base+f.stop;
        // An earlier nearest-neighbour frame is still awaiting an idle redraw.
        bool settle=screen.canSettle(swap,layers,true);
        bool queue=screen.fOnGlass==50 && screen.fInFlight[0]==51 && !locked;
        if (f.displayed) {
            queue=queue && screen.fInFlightCount==3 && !wakes && !screen.notifications &&
                screen.fSwapFirst==0 && screen.fSwapsWaiting==2 && !screen.fStatLost;
        } else {
            queue=queue && screen.fInFlightCount==2 && screen.fInFlight[1]==53 && wakes==2 &&
                screen.fSwapFirst==1 && screen.fSwapsWaiting==1 && screen.notifications==1 &&
                screen.fStatLost==1;
        }
        if (now-base!=f.end || calls!=f.polls || screen.copied!=f.displayed ||
                settle!=f.displayed || screen.fGPUStopSaid!=(f.stop!=never) || !queue) {
            std::fprintf(stderr,"%s: %llu ms, %llu calls, copied=%d settle=%d notified=%u queue=%d\n",
                f.name,(unsigned long long)((now-base)/ms(1)),(unsigned long long)calls,
                screen.copied,settle,screen.notifications,queue);
            ++errors;
        }
    }
    // The last swap can be alone in the queue. A lost latch must not
    // depend on a replacement arriving to let the idle watchdog run again.
    struct Target {
        const char *name;
        unsigned depth;
        uint64_t gpu, latch;
        bool paused, no_buffer, display;
        unsigned slow_lock=0;
        uint64_t cost=0, due=0, resume=0, queue=0;
    };
    const Target targets[] = {
        {"ordinary-latch",1,0,ms(6),false,false,true},
        {"late-latch",1,0,ms(119),false,false,true},
        {"single-stall",1,0,never,false,false,false},
        {"stale-latch",1,0,ms(2200),false,false,false},
        {"past-budget",1,0,ms(SWAP_HELD_MS+1),false,false,false},
        {"held-with-gpu",1,ms(wait-15),never,false,false,false},
        {"just-in-time-latch",1,ms(wait),ms(SWAP_HELD_MS),false,false,true},
        {"superseded",2,0,never,false,false,false},
        {"resume-failed",1,0,never,true,false,false},
        {"no-buffer",1,0,never,false,true,false},
        {"first-lock",1,ms(wait-15),never,false,false,false,1,ms(210)},
        {"retry-lock",1,0,never,false,false,false,2,ms(657)},
        {"lock-expired",1,0,never,false,false,false,1,ms(SWAP_HELD_MS+17)},
        {"lock-then-latch",1,0,ms(699),false,false,true,1,ms(695)},
        {"due-beyond-budget",1,0,never,false,false,false,1,ms(696),ms(711)},
        {"last-short-poll",1,0,never,false,false,false,1,ms(700)-237*NSEC_PER_USEC/10},
        {"last-late-latch",1,0,ms(701),false,false,false,2,ms(657)},
        {"resume-expired",1,0,never,false,false,false,0,0,0,ms(703)},
        {"resume-near",1,0,ms(701),false,false,false,0,0,0,ms(698)},
        {"queue-expired",1,0,never,false,false,false,0,0,0,0,ms(669)},
    };
    for (const auto &t:targets) {
        const uint64_t base=ms(7654);
        IOMobileFramebuffer screen;
        screen.fSwapsWaiting=t.depth;
        screen.fInFlightCount=1+t.depth;
        uint8_t swap[SWAP_SIZE]={};
        uint32_t id=52;
        memcpy(swap+SWAP_ID,&id,sizeof(id));
        MiniIOSurface layer;
        layer.complete=base+t.gpu;
        MiniIOSurface *layers[SWAP_LAYERS]={&layer};
        flip={};
        flip.ready=true;
        flip.flush=1;
        flip.due=t.due ? base+t.due : 0;
        acquisitions=0;
        slow_acquisition=t.slow_lock;
        lock_cost=t.cost;
        resume_cost=t.resume;
        queue_cost=t.queue;
        flip.pending=!t.no_buffer;
        flip.probe_auto=t.paused;
        flip.va[1]=t.no_buffer?nullptr:&back;
        flip.watch_began=base-1;
        stopped=never;
        taken=t.latch==never?never:base+t.latch;
        now=base; calls=watches=wakes=polls=probes=0;
        bool settle=screen.canSettle(swap,layers,true);
        uint64_t elapsed=now-base;
        bool ok=!locked && probes<=64 && screen.fOnGlass==50 && screen.fInFlight[0]==51 &&
            screen.copied==t.display && settle==t.display && acquisitions>=t.slow_lock;
        if (t.display) {
            ok=ok && flip.taken_valid && flip.taken==taken && elapsed==t.latch && screen.fBase==&back && !flip.pending && !flip.watch_began &&
                !screen.fStatLost && !screen.notifications && !wakes && screen.fSwapsWaiting==t.depth;
        } else {
            ok=ok && screen.fBase==&front && screen.fStatLost==1 && screen.notifications==1 &&
                wakes==2 && screen.fSwapsWaiting==t.depth-1 && screen.fSwapFirst==1 &&
                screen.fInFlightCount==t.depth && (t.depth==1 || screen.fInFlight[1]==53);
            if (t.paused || t.no_buffer) {
                ok=ok && !polls && !watches && !elapsed && probes==1;
            } else if (t.queue) {
                ok=ok && acquisitions==1 && probes==1 && watches && elapsed==ms(40)+t.queue;
            } else if (t.resume>=ms(SWAP_HELD_MS)) {
                ok=ok && probes==1 && !polls && watches && elapsed==t.resume;
            } else if (t.cost>=ms(SWAP_HELD_MS)) {
                // The mutex cannot be preempted. Do not start another wait after acquiring it.
                ok=ok && !polls && watches && elapsed==t.cost && flip.pending;
            } else {
                ok=ok && flip.pending && watches && !flip.taken_valid &&
                    (t.depth>1 ? (probes==1 && elapsed==ms(40)) : elapsed==ms(SWAP_HELD_MS));
            }
        }
        if (!ok) {
            std::fprintf(stderr,"%s: %llu us, polls=%u attempts=%u watchdog=%llu copied=%d settle=%d notices=%u\n",
                t.name,(unsigned long long)(elapsed*1000/ms(1)),polls,probes,(unsigned long long)watches,
                screen.copied,settle,screen.notifications);
            ++errors;
        }
    }
    flip={};
    if (errors) return 1;
    std::printf("PASS: 9 fence/latch + 8 swap cases, one %u ms GPU budget per frame\n",SWAP_GPU_MS);
    std::printf("PASS: 20 target cases, retry limit %u ms including GPU time, prior swap preserved\n",SWAP_HELD_MS);
}
"""


def fn(text, name):
    i = text.index("\n" + name + "(")
    return text[text.rindex("\n", 0, i) + 1:text.index("\n}\n", i) + 3]


def main():
    pacing = (KERNEL / "MiniFramebufferPacing.inc").read_text()
    flip = (KERNEL / "MiniFramebufferFlip.inc").read_text()
    fb = (KERNEL / "MiniIOMobileFramebuffer.cpp").read_text()
    names = ("SWAP_QUEUE", "SWAPS_IN_FLIGHT", "SWAP_HELD_MS", "SWAP_GPU_MS", "FLIP_LATCH_US", "FLIP_LATE_US", "FLIP_WATCH_MS")
    defs = [s for s in (fb + "\n" + flip).splitlines()
            if s.startswith(tuple("#define " + n + " " for n in names))]
    assert len(defs) == len(names)
    # Execute show() through target acquisition, skipping only beat pacing. Use the real dequeue,
    # in-flight bookkeeping, and presenter's idle-redraw decision on failed swaps.
    show = fn(fb, "IOMobileFramebuffer::show")
    check = show[show.index("uint32_t swap_id ="):show.index("if (gOnTheBeat)")]
    start = show.index("IOLockLock(fLock);", show.index("copy_began = began;"))
    acquire = show[start:show.index("report = fSwapsShown")]
    presenter = fn(pacing, "IOMobileFramebuffer::presenter")
    redraw = presenter[presenter.index("fDrewNearest = false;"):]
    redraw = redraw[:redraw.index("if (unsettled) {")]
    code = "\n".join((
        fn(flip, "flip_note_taken"), fn(flip, "flip_look_again"),
        next(s for s in flip.splitlines() if s.startswith("static TUNABLE(uint32_t, gFlipPollUs,")),
        fn(flip, "flip_poll_step_us"), fn(flip, "flip_taken"), fn(flip, "flip_target"), fn(fb, "swapWord"),
        fn(fb, "IOMobileFramebuffer::finishSwapLocked"), fn(pacing, "IOMobileFramebuffer::swapEnded"),
        fn(pacing, "IOMobileFramebuffer::waitDrawn"),
        "bool IOMobileFramebuffer::show(const uint8_t *swap, MiniIOSurface **surfaces) {",
        "uint32_t set=swapWord(swap,SWAP_LAYERS_SET); uint64_t began=mach_absolute_time(), ready;",
        check, acquire, "IOLockUnlock(fLock); copied=true; return true; }",
        "bool IOMobileFramebuffer::canSettle(const uint8_t *swap, MiniIOSurface **surfaces, bool unsettled) {",
        "unsigned gFilter=2; bool fFilterFrame=false; uint64_t lastFrame=0; {",
        redraw, "(void)lastFrame; return unsettled; }",
    ))
    with tempfile.TemporaryDirectory(prefix="fb-fence-") as td:
        source, binary = Path(td)/"wait.cpp", Path(td)/"wait"
        source.write_text("\n".join(defs) + "\n" + HARNESS.replace("/* CODE */", code))
        cxx = shlex.split(os.environ.get("CXX", "clang++"))
        subprocess.run([*cxx, "-std=c++17", "-Wall", "-Wextra", "-Werror", "-O1",
                        "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                        "-I", str(KERNEL), str(source), "-o", str(binary)], check=True)
        subprocess.run([str(binary)], check=True, timeout=10)


if __name__ == "__main__":
    main()

