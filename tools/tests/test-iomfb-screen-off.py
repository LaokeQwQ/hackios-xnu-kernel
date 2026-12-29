#!/usr/bin/env python3
"""Replay overlapping selector 12 calls and delayed DCS reads during screen-off."""
import os
from pathlib import Path
import shlex
import subprocess
import tempfile


KERNEL = Path(__file__).resolve().parents[2] / "xnu/files/iokit/Kernel"


def body(text, signature):
    start = text.index(signature)
    return text[start:text.index("\n}", start) + 2]


def source():
    uc = (KERNEL / "MiniFramebufferUserClient.inc").read_text()
    dcs = (KERNEL / "MiniFramebufferDCS.inc").read_text()
    selector = uc.split("case kFBMethodRequestPowerChange:", 1)[1].split("case kFBMethodNotifications:", 1)[0]
    constants = "\n".join(line for line in dcs.splitlines() if line.startswith(
        ("#define DCS_SETTLE_MS ", "#define DCS_CHECKS ", "#define DCS_LOGGED_WRITES ",
         "#define DCS_PANEL_MIN ", "#define DCS_PANEL_MAX ", "#define DCS_HBM_CHECKS ",
         "#define DCS_HBM_TOLERANCE ", "#define DCS_PANEL_HBM_MAX ")))
    return (HARNESS.replace("@CONSTANTS@", constants).replace("@POWER@", selector)
            .replace("@OFF@", body(uc, "void\nIOMobileFramebuffer::screenOff("))
            .replace("@MAX@", body(dcs, "static uint32_t\ndcs_max("))
            .replace("@EFFECTIVE@", body(dcs, "static uint32_t\ndcs_effective("))
            .replace("@RUN@", body(dcs, "static void\ndcs_run("))
            .replace("@CHECK@", body(dcs, "static void\ndcs_check(")))


HARNESS = r"""
#include <cassert>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include "MiniFramebufferWave65.h"
@CONSTANTS@

using thread_call_param_t = void *;
enum { kIOReturnSuccess, kIOReturnIOError, kMillisecondScale = 1, DCS_START, DCS_READY };
static unsigned gFBIdleProbe = 3, reads, resumes, touches;
static uint64_t now;
static bool touchOn, race, resumeOK = true;
static int requested = -2;
struct Lock { bool held; };
struct Call { uint64_t deadline; };
static Lock ownerLock, dcsLock;
static void annibale_display_request(int state) { assert(ownerLock.held); requested = state; }
static Call offCall, checkCall, writeCall;
static struct {
    Lock *lock = &dcsLock;
    Call *call = &writeCall, *check = &checkCall;
    int state = DCS_READY;
    bool canRead = true, hbm_fallback = false;
    uint32_t hbm_checks = 0, hbm_rejected = 0;
    uint32_t checks = 0, sent = 573, want = 573, writes = 0;
    uint64_t sentAt = 0, period = 8;
} dcs;
static struct { uint32_t probe_auto; } flip;
struct IOMobileFramebuffer {
    Lock *fLock = &ownerLock;
    uint32_t fLastFrameRefresh = 0, fLayersShown = 0, fScreenOffTries = 0;
    uint64_t fLastFrame = 0, fScreenOffDeadline = 0;
    Call *fScreenOffCall = &offCall;
    bool fTraceNextPowerLatch = false, fPowerOffRequested = false;
    static void screenOff(void *, void *);
};
static IOMobileFramebuffer fb;
static int request(uint64_t value, unsigned count = 1);
static void IOLockLock(Lock *lock) {
    assert(!lock->held);
    if (lock == &ownerLock) {
        assert(!dcsLock.held);
        if (race) {
            // The other client wins fLock just before our off request acquires it.
            race = false;
            assert(request(1) == kIOReturnSuccess);
        }
    }
    lock->held = true;
}
static void IOLockUnlock(Lock *lock) { assert(lock->held); lock->held = false; }
static bool still_paused() { return false; }
static void annibale_panel_power(bool on) { assert(ownerLock.held); ++touches; touchOn = on; }
static uint64_t mach_absolute_time() { return now; }
static uint64_t micros(uint64_t t) { return t * 1000; }
static void clock_interval_to_deadline(uint32_t ms, uint32_t scale, uint64_t *deadline) {
    *deadline = now + ms * scale;
}
static void thread_call_enter_delayed(Call *call, uint64_t when) { call->deadline = when; }
static void thread_call_cancel(Call *call) { call->deadline = 0; }
static void IOLog(const char *, ...) {}
static void annibale_tl(const char *, ...) {}
static bool flip_resume_probe_locked(const char *, bool) {
    assert(dcsLock.held);
    if (flip.probe_auto && resumeOK) { ++resumes; flip.probe_auto = 0; }
    return resumeOK;
}
static bool flip_resume_probe(const char *why) {
    assert(ownerLock.held);
    IOLockLock(&dcsLock);
    bool ok = flip_resume_probe_locked(why, true);
    IOLockUnlock(&dcsLock);
    return ok;
}
static int flip_probe_autorefresh(unsigned seconds, bool untilWake) {
    assert(ownerLock.held && dcsLock.held && !seconds && untilWake);
    assert(dcs.sent == DCS_PANEL_MIN && !flip.probe_auto);
    flip.probe_auto = 0x80000001u;
    return 0;
}
static void dcs_test() { assert(false); }
static uint32_t gFBLowFloor;
static bool annibale_backlight_hbm_enabled() { return false; }
@MAX@
@EFFECTIVE@
static bool dcs_write(uint32_t want, bool) {
    assert(!flip.probe_auto && dcsLock.held);
    dcs.sent = dcs_effective(want); dcs.sentAt = now; ++dcs.writes; return true;
}
static int32_t dcs_read(int reg) {
    assert(!flip.probe_auto && dcsLock.held && reg == 0x52);
    ++reads; return (int32_t)dcs.sent;
}
static int request(uint64_t value, unsigned count) {
    auto *fOwner = &fb;
    const uint64_t in[] = {value};
    struct Args { unsigned scalarInputCount; } a{count};
    auto *args = &a;
    @POWER@
}
@OFF@
@RUN@
@CHECK@
static void fireOff() {
    now = offCall.deadline; offCall.deadline = 0;
    IOMobileFramebuffer::screenOff(&fb, nullptr);
}
static void fireCheck() {
    assert(checkCall.deadline > now);
    now = checkCall.deadline; checkCall.deadline = 0;
    dcs_check(nullptr, nullptr);
}
int main() {
    assert(request(2) == kIOReturnSuccess && request(1, 0) == kIOReturnSuccess && !touches && requested == -2);
    gFBIdleProbe = 0;
    assert(request(0) == kIOReturnSuccess && touches == 1 && !touchOn && !offCall.deadline && requested == 0);
    race = true;
    assert(request(0) == kIOReturnSuccess && !race && touches == 3 && !touchOn && requested == 0);
    assert(!offCall.deadline && !ownerLock.held);
    gFBIdleProbe = 3;
    race = true;
    assert(request(0) == kIOReturnSuccess && !race && touches == 5 && fb.fPowerOffRequested);
    bool ordered = !touchOn && requested == 0;
    assert(offCall.deadline == 500);

    // The last brightness write occurs after the fade, not at the power request.
    now = 250; dcs.want = DCS_PANEL_MIN; dcs_run(nullptr, nullptr);
    assert(checkCall.deadline > offCall.deadline);
    fireOff();
    assert(flip.probe_auto);
    fireCheck();
    bool keptPaused = flip.probe_auto && !resumes && !reads && !dcs.checks && !checkCall.deadline;
    if (!ordered) std::fputs("touch and display requests disagreed\n", stderr);
    if (!keptPaused) std::fputs("delayed diagnostic read woke the display\n", stderr);
    if (!ordered || !keptPaused) return 1;

    // Real work must still restore refresh; a failed wake remains an error.
    resumeOK = false;
    assert(request(1) == kIOReturnIOError && flip.probe_auto && !fb.fPowerOffRequested && requested == -1);
    resumeOK = true;
    assert(request(1) == kIOReturnSuccess && !flip.probe_auto && touchOn && resumes == 1 && requested == 1);
    dcs.want = 573; dcs_run(nullptr, nullptr); fireCheck();
    assert(dcs.sent == 573 && reads == 1 && dcs.checks == 1);
    assert(request(0) == kIOReturnSuccess);
    dcs.want = DCS_PANEL_MIN; now += 20; dcs_run(nullptr, nullptr); fireCheck();
    assert(reads == 2 && dcs.checks == 2);
    fireOff();
    dcs.want = 343; dcs_run(nullptr, nullptr);
    assert(!flip.probe_auto && resumes == 2 && dcs.sent == 343);

    // Manual probes keep their existing resume-on-DCS contract.
    gFBIdleProbe = 2; flip.probe_auto = 0x80000001u; fireCheck();
    assert(!flip.probe_auto && resumes == 3 && reads == 3 && dcs.checks == 3);
    // Low-floor remapping must not cause a stream of identical writes.
    gFBLowFloor = 1; dcs.want = 16; now += 20;
    dcs_run(nullptr, nullptr);
    unsigned count = dcs.writes;
    assert(dcs.sent == DCS_PANEL_MIN);
    now += 20; dcs_run(nullptr, nullptr);
    assert(dcs.writes == count);
    assert(!ownerLock.held && !dcsLock.held);
    std::puts("IOMFB screen-off: touch order, delayed read, wake and brightness: ok");
}
"""


if __name__ == "__main__":
    with tempfile.TemporaryDirectory(prefix="iomfb-off-") as td:
        src = Path(td) / "off.cpp"
        exe = Path(td) / ("off.exe" if os.name == "nt" else "off")
        src.write_text(source())
        cxx = shlex.split(os.environ.get("CXX", "c++"))
        subprocess.run([*cxx, "-I", str(KERNEL), "-std=c++17", "-Wall", "-Wextra", "-Werror", str(src), "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True)
