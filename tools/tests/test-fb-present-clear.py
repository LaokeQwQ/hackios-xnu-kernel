#!/usr/bin/env python3
"""Exercise the presenter's opportunistic IOSurface pool work with simulated queue pressure."""
import os
from pathlib import Path
import shlex
import subprocess
import tempfile


KERNEL = Path(__file__).resolve().parents[2] / "xnu/files/iokit/Kernel"

HARNESS = r"""
#include <algorithm>
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#ifndef __unused
#define __unused __attribute__((unused))
#endif
#define TUNABLE(type, name, arg, value) type name = value
#define PAGE_SIZE 16384
using AbsoluteTime = uint64_t;
using vm_size_t = size_t;
using vm_offset_t = uintptr_t;
using IOByteCount = size_t;
using thread_call_param_t = void *;
using thread_call_t = void *;
using IOLock = int;
constexpr int kMillisecondScale = 1, kernel_task = 0;
constexpr int kIODirectionInOut = 1, kIOMemoryKernelUserShared = 2, kIOMemoryPhysicallyContiguous = 4;
static bool locked, pending;
static unsigned waiting, wakeups;
static unsigned long long flushed;
static uint64_t now, due;

static void IOLockLock(IOLock *) { assert(!locked); locked = true; }
static void IOLockUnlock(IOLock *) { assert(locked); locked = false; }
static bool IOLockTryLock(IOLock *l) { if (locked) return false; IOLockLock(l); return true; }
static uint64_t mach_absolute_time() { return ++now; }
static void clock_interval_to_deadline(unsigned ms, int, AbsoluteTime *t) { *t = now + ms; }
static void thread_call_enter_delayed(thread_call_t t, AbsoluteTime when) {
    assert(t && !pending);
    ++wakeups;
    pending = true;
    due = when;
}
static void OSIncrementAtomic(uint32_t *v) { ++*v; }
static void IOLog(const char *, ...) {}
struct IOBufferMemoryDescriptor {
    std::vector<uint8_t> data;
    bool released = false;
    explicit IOBufferMemoryDescriptor(size_t size) : data(size, 0x96) {}
    unsigned getRetainCount() const { return 1; }
    void release() { assert(!released); released = true; }
    size_t getCapacity() const { assert(!released); return data.size(); }
    uint8_t *getBytesNoCopy() { assert(!released); return data.data(); }
    uint64_t getPhysicalSegment(size_t, size_t *size) { *size = getCapacity(); return 1; }
    static IOBufferMemoryDescriptor *inTaskWithOptions(int, int, size_t, size_t) { return nullptr; }
};
@POOL@

static void worker() {
    assert(pending && !locked);
    pending = false;
    now = due;
    surfaceMemoryClear(nullptr, nullptr);
    assert(!locked);
}
static void (*on_flush)();
extern "C" void FlushPoC_DcacheRegion(vm_offset_t addr, size_t bytes) {
    assert(!locked && bytes > 0);
    auto *base = reinterpret_cast<uint8_t *>(addr);
    assert(base[0] == 0 && base[bytes - 1] == 0);
    flushed += bytes;
    if (on_flush) {
        auto fn = on_flush;
        on_flush = nullptr;
        fn();
    }
}

static void take(IOBufferMemoryDescriptor &b) {
    auto *found = surfaceMemory(b.getCapacity());
    assert(found == &b);
    assert(std::all_of(b.data.begin(), b.data.end(), [](uint8_t byte) { return byte == 0; }));
}

int main() {
    IOLock lock = 0;
    gSurfaceKeptLock = &lock;
    gSurfaceClearing = &lock;
    const size_t size = (4864 * 2622 + 2 * PAGE_SIZE - 1) / PAGE_SIZE * PAGE_SIZE;
    IOBufferMemoryDescriptor a(size), b(size), c(size), d(size);
    auto fill = [&] {
        for (auto *item : {&a, &b, &c, &d}) {
            std::fill(item->data.begin(), item->data.end(), 0x96);
            surfaceMemoryBack(item);
        }
    };
    // Control: the delayed worker drains exactly the old full-pool workload.
    fill();
    assert(wakeups == 1 && due == 1 + SURFACE_CLEAR_MS);
    worker();
    unsigned long long drain = flushed;
    assert(drain == 4 * size && !pending);
    take(a); take(b); take(c); take(d);
    assert(flushed == drain);

    fill();
    flushed = 0;
    waiting = 1;
    MiniIOSurfaceClearKept(&waiting, 0);
    assert(!flushed && pending && wakeups == 2);
    waiting = 0;
    MiniIOSurfaceClearKept(&waiting, now);
    assert(!flushed); // No work may start when a latch is due.
    IOLockLock(&lock);
    MiniIOSurfaceClearKept(&waiting, 0); // no blocking acquisition on a contended pool
    IOLockUnlock(&lock);
    assert(!flushed);
    MiniIOSurfaceClearKept(&waiting, 0);
    assert(flushed == size && !locked);
    take(a);
    assert(flushed == size);
    worker();
    assert(flushed == drain && !pending);
    take(b); take(c); take(d);

    // A swap arrives while zeroing. Even if the timer fires while the slot
    // is busy, neither a second presenter pass nor the allocator may use a
    // partially cleared piece as clean.
    std::fill(a.data.begin(), a.data.end(), 0x96);
    surfaceMemoryBack(&a);
    flushed = 0;
    on_flush = [] {
        assert(gSurfaceKept[0].busy);
        waiting = 1;
        worker();
        assert(!gSurfaceKept[0].clear);
    };
    MiniIOSurfaceClearKept(&waiting, 0);
    unsigned long long interrupted = flushed;
    assert(interrupted == SURFACE_PRESENT_STEP && a.data.back() == 0x96);
    assert(!gSurfaceKept[0].busy && !gSurfaceKept[0].clear && pending && wakeups == 4);
    waiting = 0;
    MiniIOSurfaceClearKept(&waiting, 0);
    assert(flushed == interrupted);
    take(a);
    assert(flushed == interrupted + size);
    worker();
    assert(!pending && wakeups == 4);

    // A recycled slot is no longer deferred; an already-armed call must
    // not be rescheduled. A larger-than-display image is never speculative.
    IOBufferMemoryDescriptor huge(SURFACE_PRESENT_MAX + PAGE_SIZE);
    surfaceMemoryBack(&huge);
    surfaceMemoryBack(&a);
    flushed = 0;
    // The same queue-empty case when the latch deadline is reached after a chunk.
    MiniIOSurfaceClearKept(&waiting, now + 3);
    assert(flushed == interrupted && !gSurfaceKept[0].clear);
    assert(pending && wakeups == 5);
    worker();
    assert(!pending && wakeups == 5 && flushed == interrupted + huge.getCapacity() + size);
    take(huge); take(a);
    printf("presenter zero + cache flush bytes: full-drain=%llu queued=0 idle=%zu interrupted=%llu; "
           "deferred/allocator clears and coalesced worker OK\n", drain, size, interrupted);
}
"""


def main():
    pool = (KERNEL / "MiniIOSurfaceMemory.inc").read_text(encoding="utf-8")
    pool = pool[:pool.index("/* The window server's frames")]
    pacing = (KERNEL / "MiniFramebufferPacing.inc").read_text(encoding="utf-8")
    assert "MiniIOSurfaceClearKept(&fSwapsWaiting, flip.pending ? flip.due : 0);" in pacing
    with tempfile.TemporaryDirectory() as tmp:
        src = Path(tmp) / "presenter.cpp"
        exe = Path(tmp) / "presenter.exe"
        src.write_text(HARNESS.replace("@POOL@", pool), encoding="utf-8")
        cxx = shlex.split(os.environ.get("CXX", "c++"))
        san = [] if os.name == "nt" else ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"]
        subprocess.run([*cxx, "-std=c++17", "-Wall", "-Wextra", "-Werror", "-O2", *san,
                        str(src), "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True, timeout=30)


if __name__ == "__main__":
    main()
