#!/usr/bin/env python3
"""Exercise the two production idle caches under pressure; all mappings are simulated."""
import argparse
from pathlib import Path
import subprocess
import tempfile

DRIVER = Path(__file__).resolve().parents[2] / "xnu/files/iokit/Kernel"


def body(source, name):
    pos = source.index("\n" + name + "(")
    start = source.rindex("\n", 0, pos - 1)
    return source[start:source.index("\n}\n", pos) + 3]


PRE = r"""
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>

struct IOLock {
    unsigned tries;
    bool held, busy;
};
static IOLock gpuLock, poolLock;
static IOLock *gGPULock = &gpuLock;
static void IOLockLock(IOLock *l) { assert(l && !l->held && !l->busy); l->held = true; }
static bool IOLockTryLock(IOLock *l) {
    assert(l && !l->held);
    assert(!gpuLock.held && !poolLock.held); // never nest
    l->tries++;
    if (l->busy) return false;
    IOLockLock(l);
    return true;
}
static void IOLockUnlock(IOLock *l) { assert(l && l->held); l->held = false; }
static unsigned releases, probes, attempts, freedMappings, reaps;
static bool gGPUReported, enabled = true, ready = true;
static int *gGPUService, registered;
static uint64_t failAddress;
struct IOMemoryDescriptor {
    bool released;
    uint64_t capacity;
    uint64_t getCapacity() const { assert(!released); return capacity; }
    void release() {
        assert(!gpuLock.held && !poolLock.held && !released);
        released = true;
        releases++;
    }
};
using IOBufferMemoryDescriptor = IOMemoryDescriptor;
struct MiniIOSurface {};
static void MiniIOSurfaceDrop(MiniIOSurface *) { assert(false); }
static bool annibale_gpu_accepting() { return enabled; }
static bool annibale_gpu_ready() { ++probes; return ready && enabled; }
static bool annibale_gpu_unmap(uint64_t a, uint64_t n) {
    assert(gpuLock.held && ready && enabled && n && a);
    ++attempts;
    return a != failAddress;
}
static void annibale_gpu_address_free(uint64_t a, uint64_t n) {
    assert(gpuLock.held && a != failAddress && n);
    ++freedMappings;
}
struct gpu_garbage;
"""

CLIENT = r"""
struct AnnibaleGPUUserClient {
    gpu_kept *fKept;
    uint64_t fKeptBytes;
    bool dropKept(gpu_kept *, gpu_garbage *);
    static uint64_t jetsamReclaimAll();
    void reap(gpu_garbage *, unsigned) { reaps++; }
};
"""

CASES = r"""
static uint64_t reclaim() {
    const uint64_t n = annibale_gpu_jetsam_reclaim();
    assert(!gpuLock.held && !poolLock.held);
    return n;
}
int main() {
    constexpr uint64_t page = 16384;
    constexpr unsigned budget = GPU_GARBAGE_CAP / 2;
    static_assert(budget >= 2 && budget + 3 <= GPU_KEPT);
    assert(reclaim() == 0 && gpuLock.tries == 0 && poolLock.tries == 0);
    // The surface pool is independent of failed/unfinished GPU registration.
    gSurfaceKeptLock = &poolLock;
    IOBufferMemoryDescriptor surface[] = {{false, 13 * page}, {false, 5 * page}};
    gSurfaceKept[0].memory = &surface[0];
    gSurfaceKept[0].deferred = true;
    gSurfaceKept[0].clear = true;
    gSurfaceKept[1].memory = &surface[1];
    gSurfaceKept[1].busy = true;
    poolLock.busy = true;
    assert(reclaim() == 0 && !releases && !gpuLock.tries);
    poolLock.busy = false;
    assert(reclaim() == 13 * page && releases == 1 && !gpuLock.tries);
    assert(!gSurfaceKept[0].memory && !gSurfaceKept[0].deferred && !gSurfaceKept[0].clear);
    assert(gSurfaceKept[1].memory == &surface[1] && !surface[1].released);
    __atomic_store_n(&gGPUService, &registered, __ATOMIC_RELEASE);
    AnnibaleGPUUserClient empty{}, one{}, two{};
    gpu_kept a[GPU_KEPT]{}, b[GPU_KEPT]{};
    gGPUClients[0] = &empty;
    gGPUClients[1] = &one;
    gGPUClients[GPU_CLIENTS - 1] = &two;
    one.fKept = a;
    two.fKept = b;
    assert(!reclaim() && !reaps && !probes && !attempts);
    IOMemoryDescriptor descriptors[budget + 3]{};
    for (unsigned i = 0; i < budget + 3; ++i) {
        auto &c = i < 2 ? one : two;
        auto &k = c.fKept[GPU_KEPT - 1 - i];
        k.memory = &descriptors[i];
        k.address = (i + 1) * page;
        k.size = page;
        c.fKeptBytes += page;
    }
    gSurfaceKept[1].busy = false;
    gpuLock.busy = true;
    assert(reclaim() == 5 * page && releases == 2 && !attempts);
    gpuLock.busy = false;
    gGPUReported = true;
    assert(!reclaim() && !probes && !attempts);
    gGPUReported = false;
    enabled = false;
    assert(!reclaim() && !gGPUReported && !attempts);
    enabled = true;
    ready = false;
    assert(!reclaim() && !gGPUReported && !attempts);
    ready = true;
    poolLock.busy = true;
    assert(reclaim() == page * budget && releases == budget + 2);
    assert(!one.fKeptBytes && two.fKeptBytes == 3 * page);
    assert(!reaps && attempts == budget && freedMappings == budget);
    poolLock.busy = false;
    assert(reclaim() == 3 * page && !two.fKeptBytes && releases == budget + 5);
    assert(!reclaim() && !reaps && attempts == budget + 3);
    for (auto &d : descriptors) assert(d.released);
    // Partial success: a failed unmap keeps both the descriptor and its reserved VA.
    IOMemoryDescriptor first{}, bad{}, last{};
    a[0] = {&first, 90 * page, 2 * page, 0, 0};
    a[1] = {&bad, 92 * page, page, 0, 0};
    b[2] = {&last, 93 * page, page, 0, 0};
    one.fKeptBytes = 3 * page;
    two.fKeptBytes = page;
    failAddress = a[1].address;
    assert(reclaim() == 2 * page && first.released && gGPUReported);
    assert(!bad.released && a[1].memory == &bad && one.fKeptBytes == page);
    assert(!last.released && b[2].memory == &last && two.fKeptBytes == page);
    assert(!reclaim() && attempts == budget + 5 && freedMappings == budget + 4);
    assert(!reaps && releases == budget + 6);
    puts("PASS: pressure reclaim: publication, busy pools, clear-in-flight, readiness, cross-client budget, failed unmap, release ordering");
}
"""


def unit(root):
    main = (root / "AnnibaleGPU.cpp").read_text()
    surface = (root / "MiniIOSurfaceMemory.inc").read_text()
    mem = (root / "AnnibaleGPUMemory.inc").read_text()
    jet = (root / "AnnibaleGPUJetsam.inc").read_text()
    return "\n".join([
        PRE, main[main.index("struct gpu_kept {"):main.index("static TUNABLE(uint32_t, gGPUKeep")],
        CLIENT, mem[:mem.index("static void\ngpuGarbageDropSurface(")],
        body(mem, "gpuGarbageFlush"), body(mem, "gpuReleaseMapping"),
        body(mem, "AnnibaleGPUUserClient::dropKept"),
        surface[surface.index("#define SURFACE_KEPT "):surface.index("static thread_call_t")],
        body(surface, "MiniIOSurfaceDrainKept"), jet, CASES])


def exercise(tmp, text, label, failure=False):
    src, exe = tmp / (label + ".cpp"), tmp / label
    src.write_text(text)
    subprocess.run(["c++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
                    "-Wno-unused-variable", "-fno-omit-frame-pointer", "-fsanitize=address,undefined",
                    "-fno-sanitize-recover=all", str(src), "-o", str(exe)], check=True)
    p = subprocess.run([str(exe)], capture_output=True, text=True, timeout=10)
    if failure:
        assert p.returncode != 0 and ("assert" in p.stderr.lower() or "assertion" in p.stderr.lower()), (label, p.stderr)
    elif p.returncode:
        raise RuntimeError(label + ": " + p.stderr[:400])
    else:
        print(p.stdout, end="")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mutations", action="store_true")
    args = parser.parse_args()
    text = unit(DRIVER)
    with tempfile.TemporaryDirectory(prefix="annibale-jetsam-") as folder:
        tmp = Path(folder)
        exercise(tmp, text, "pressure")
        if args.mutations:
            changes = [
                ("unpublished", "__atomic_load_n(&gGPUService, __ATOMIC_ACQUIRE) == NULL", "false"),
                ("ignore_busy", " && !gSurfaceKept[i].busy", ""),
                ("budget", "const uint32_t budget = GPU_GARBAGE_CAP / 2;", "const uint32_t budget = GPU_GARBAGE_CAP;"),
                ("unsafe_release", "gpuGarbageReleaseMemory(garbage, k->memory);",
                 "(void)garbage; gpuGarbageReleaseMemory(NULL, k->memory);"),
                ("ignore_failure", "if (!gpuReleaseMapping(k->address, k->size)) {",
                 "if ((gpuReleaseMapping(k->address, k->size), false)) {"),
            ]
            for label, old, new in changes:
                assert text.count(old) == 1, label
                exercise(tmp, text.replace(old, new), label, failure=True)
            print(f"PASS: {len(changes)} pressure mutations detected")


if __name__ == "__main__":
    main()

