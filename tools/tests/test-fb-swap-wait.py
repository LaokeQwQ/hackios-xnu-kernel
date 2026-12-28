#!/usr/bin/env python3
"""Host test of SwapWait's answers: which of its surfaces the window server may draw into again.

Compiles swapEnded() and swapWait() from MiniFramebufferPacing.inc as they are and walks them through
what CoreAnimation 26 does with three surfaces: a swap handed over, taken by the panel, replaced; one
that is given up; and a wait that sleeps until another thread reports the latch, or until it times out.
"""
import re
import subprocess
import tempfile
from pathlib import Path

KERNEL = Path(__file__).resolve().parents[2] / "xnu/files/iokit/Kernel"

HARNESS = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <functional>
typedef int IOReturn;
typedef uint64_t AbsoluteTime;
#define kIOReturnSuccess 0
#define kIOReturnBusy ((IOReturn) 0xe00002d5)
#define kIOReturnTimeout ((IOReturn) 0xe00002d6)
#define THREAD_UNINT 0
#define THREAD_TIMED_OUT 1
#define THREAD_AWAKENED 0
#define kMillisecondScale 1000000
struct IOLock { int held; };
static void IOLockLock(IOLock *l) { assert(l->held++ == 0); }
static void IOLockUnlock(IOLock *l) { assert(--l->held == 0); }
static int gWoken;
static void IOLockWakeup(IOLock *l, void *, bool) { assert(l->held); gWoken++; }
static std::function<void()> gMeanwhile;        /* what another thread does while this one sleeps */
static int IOLockSleepDeadline(IOLock *l, void *, AbsoluteTime, int) {
    if (!gMeanwhile) return THREAD_TIMED_OUT;
    auto other = gMeanwhile; gMeanwhile = nullptr;
    l->held--; other(); l->held++;
    return THREAD_AWAKENED;
}
static void clock_interval_to_deadline(uint32_t n, uint32_t scale, AbsoluteTime *at) { *at = (uint64_t) n * scale; }
__DEFINES__
static struct { struct { uint32_t uiSwap; } under; } fbd;
class IOMobileFramebuffer {
public:
    IOLock lock = {}, *fSwapLock = &lock;
    uint32_t fInFlight[SWAPS_IN_FLIGHT] = {}; unsigned fInFlightCount = 0; uint32_t fOnGlass = 0, fOnGlassUI = 0;
    void swapEnded(uint32_t swap, bool shown);
    IOReturn swapWait(uint32_t swap, uint32_t flags);
    void hand(uint32_t swap) { fInFlight[fInFlightCount++] = swap; }
};
__CODE__
#define SHOWN(n) fb.swapWait(n, SWAP_WAIT_POLL | SWAP_WAIT_SHOWN)
#define GONE(n) fb.swapWait(n, SWAP_WAIT_POLL)
#define IDLE() fb.swapWait(0, SWAP_WAIT_POLL | SWAP_WAIT_ALL | SWAP_WAIT_SHOWN)
int main() {
    IOMobileFramebuffer fb;
    assert(IDLE() == 0 && SHOWN(9) == 0);                       /* never handed over: nothing to wait for */
    fb.hand(1);
    assert(SHOWN(1) == kIOReturnBusy && GONE(1) == kIOReturnBusy && IDLE() == kIOReturnBusy);
    fb.swapEnded(1, true);
    assert(SHOWN(1) == 0 && GONE(1) == kIOReturnBusy && IDLE() == 0);   /* on the panel: its own surface is read */
    fb.hand(2); fb.hand(3);
    assert(SHOWN(2) == kIOReturnBusy && SHOWN(3) == kIOReturnBusy && GONE(1) == kIOReturnBusy);
    fb.swapEnded(2, true);
    assert(SHOWN(2) == 0 && GONE(1) == 0 && GONE(2) == kIOReturnBusy && SHOWN(3) == kIOReturnBusy);
    /* one that is given up frees its own surface; the one on the panel stays there */
    fb.hand(4);
    fb.swapEnded(4, false);
    assert(GONE(4) == 0 && GONE(2) == kIOReturnBusy && SHOWN(3) == kIOReturnBusy && fb.fInFlightCount == 1);
    /* a latch says every swap before it is past, the ones whose own report was missed as well */
    fb.hand(5); fb.hand(6);
    fb.swapEnded(5, true);
    assert(SHOWN(3) == 0 && GONE(3) == 0 && SHOWN(5) == 0 && SHOWN(6) == kIOReturnBusy && fb.fInFlightCount == 1);
    /* without POLL: asleep until the report, or until the time is up */
    gMeanwhile = [&] { fb.swapEnded(6, true); };
    assert(fb.swapWait(6, SWAP_WAIT_SHOWN) == 0 && !gMeanwhile);
    fb.hand(7);
    assert(fb.swapWait(7, SWAP_WAIT_SHOWN) == kIOReturnTimeout && fb.swapWait(0, SWAP_WAIT_ALL) == kIOReturnTimeout);
    assert(fb.lock.held == 0 && gWoken > 0);
    /* Video-only swaps keep the previous UI. A new UI must release the old
       buffer even when the detached picture remains unchanged. */
    fbd.under.uiSwap = 8;
    fb.hand(8); fb.swapEnded(8, true);
    fb.hand(9); fb.swapEnded(9, true);
    assert(GONE(8) == kIOReturnBusy && SHOWN(8) == 0 && GONE(9) == kIOReturnBusy);
    fb.hand(10); fb.swapEnded(10, false);
    assert(GONE(8) == kIOReturnBusy && GONE(9) == kIOReturnBusy);
    fb.hand(11);
    gMeanwhile = [&] { fbd.under.uiSwap = 11; fb.swapEnded(11, true); };
    assert(fb.swapWait(8, 0) == 0 && !gMeanwhile);
    assert(GONE(8) == 0 && GONE(9) == 0 && GONE(11) == kIOReturnBusy);
    fbd.under.uiSwap = 0;
    fb.hand(12); fb.swapEnded(12, true);
    assert(GONE(11) == 0);
    printf("test-fb-swap-wait: PASS\n");
}
'''


def cut(text: str, start: str) -> str:
    at = text.index(start)
    return text[at:text.index("\n}\n", at) + 3]


def main() -> int:
    pacing = (KERNEL / "MiniFramebufferPacing.inc").read_text()
    defines = re.findall(r"^#define SWAP(?:_WAIT_\w+|S_IN_FLIGHT|_HELD_MS)\b.*$", (KERNEL / "MiniIOMobileFramebuffer.cpp").read_text(), re.M)
    code = cut(pacing, "void\nIOMobileFramebuffer::swapEnded(") + cut(pacing, "IOReturn\nIOMobileFramebuffer::swapWait(")
    with tempfile.TemporaryDirectory(prefix="fb-swap-wait-") as td:
        source, program = Path(td) / "test.cc", Path(td) / "test"
        source.write_text(HARNESS.replace("__DEFINES__", "\n".join(defines)).replace("__CODE__", code))
        subprocess.run(["clang++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
                        str(source), "-o", str(program)], check=True)
        return subprocess.run([str(program)], check=True).returncode


if __name__ == "__main__":
    raise SystemExit(main())
