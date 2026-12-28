#!/usr/bin/env python3
"""Host ASan+UBSan contract tests for AnnibaleGPUUserClient::submitQueueClose()."""

from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
SUBMIT = ROOT / "xnu/files/iokit/Kernel/AnnibaleGPUSubmit.inc"


def extract_fn(source: str, name: str) -> str:
    pos = source.index("\n" + name + "(")
    start = source.rfind("\n", 0, pos - 1) + 1
    end = source.index("\n}\n", pos) + 3
    return source[start:end]


HARNESS = r'''
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>

using IOReturn = int;
enum { kIOReturnSuccess = 0, kIOReturnBadArgument = -1 };
enum { kMsmSubmitQueueClose = 17 };
#define GPU_CLIENT_QUEUES 16

struct IOLock { unsigned depth = 0; };
static IOLock gLock;
static IOLock *gGPULock = &gLock;
static void IOLockLock(IOLock *l) { assert(l && l->depth++ == 0); }
static void IOLockUnlock(IOLock *l) { assert(l && l->depth-- == 1); }
static void gpuLockIoctl(uint32_t) { IOLockLock(gGPULock); }

static bool gReady = true;
static uint32_t gSlotLast[16];
static unsigned gWaitCalls;
static uint32_t gLastWaitedFence;
static uint64_t gLastWaitedMs;
static unsigned gReleaseCalls;
static int32_t gLastReleasedSlot = -1;

static bool annibale_gpu_ready() { return gReady; }
static uint32_t annibale_gpu_last_for(int32_t slot) {
    assert(slot >= 0 && slot < 16);
    return gSlotLast[slot];
}
static bool gpuWait(uint32_t fence, uint64_t ms) {
    assert(gGPULock->depth == 1);
    gWaitCalls++;
    gLastWaitedFence = fence;
    gLastWaitedMs = ms;
    return true;
}
static void annibale_gpu_context_release(int32_t slot) {
    assert(gGPULock->depth == 1);
    assert(slot >= 2);
    gReleaseCalls++;
    gLastReleasedSlot = slot;
}

struct gpu_queue { uint32_t id; uint32_t prio; int32_t slot; };
struct AnnibaleGPUUserClient {
    struct gpu_queue fQueues[GPU_CLIENT_QUEUES]{};
    IOReturn submitQueueClose(uint32_t id);
};

__PRODUCTION_FN__

static void reset_state() {
    assert(gGPULock->depth == 0);
    gReady = true;
    memset(gSlotLast, 0, sizeof(gSlotLast));
    gWaitCalls = 0;
    gLastWaitedFence = 0;
    gLastWaitedMs = 0;
    gReleaseCalls = 0;
    gLastReleasedSlot = -1;
}

int main() {
    /* 1. Priority-0 slot 0 must drain active work without calling context_release. */
    reset_state();
    AnnibaleGPUUserClient c{};
    c.fQueues[0] = { 10, 0, 0 };
    gSlotLast[0] = 0x00000042u;
    assert(c.submitQueueClose(10) == kIOReturnSuccess);
    assert(c.fQueues[0].id == 0 && gWaitCalls == 1 && gLastWaitedFence == 0x42u && gLastWaitedMs == 1000);
    assert(gReleaseCalls == 0);

    /* 2. Fallback normal slot 1 must drain active work without calling context_release. */
    reset_state();
    c = {};
    c.fQueues[3] = { 11, 1, 1 };
    gSlotLast[1] = 0x08000077u;
    assert(c.submitQueueClose(11) == kIOReturnSuccess);
    assert(c.fQueues[3].id == 0 && gWaitCalls == 1 && gLastWaitedFence == 0x08000077u);
    assert(gReleaseCalls == 0);

    /* 3. Dynamic context slot >= 2 must drain active work and release context slot. */
    reset_state();
    c = {};
    c.fQueues[5] = { 12, 1, 4 };
    gSlotLast[4] = 0x20000099u;
    assert(c.submitQueueClose(12) == kIOReturnSuccess);
    assert(c.fQueues[5].id == 0 && gWaitCalls == 1 && gLastWaitedFence == 0x20000099u);
    assert(gReleaseCalls == 1 && gLastReleasedSlot == 4);

    /* 4. Dynamic slot with tail == 0 skips wait but still releases context slot. */
    reset_state();
    c = {};
    c.fQueues[1] = { 13, 1, 2 };
    gSlotLast[2] = 0;
    assert(c.submitQueueClose(13) == kIOReturnSuccess);
    assert(gWaitCalls == 0 && gReleaseCalls == 1 && gLastReleasedSlot == 2);

    /* 5. GPU not ready skips wait and release while still closing queue handle. */
    reset_state();
    gReady = false;
    c = {};
    c.fQueues[0] = { 14, 1, 3 };
    gSlotLast[3] = 0x18000011u;
    assert(c.submitQueueClose(14) == kIOReturnSuccess);
    assert(c.fQueues[0].id == 0 && gWaitCalls == 0 && gReleaseCalls == 0);

    /* 6. Zero or unknown queue id returns BadArgument. */
    reset_state();
    c = {};
    assert(c.submitQueueClose(0) == kIOReturnBadArgument);
    assert(c.submitQueueClose(99) == kIOReturnBadArgument);
    assert(gWaitCalls == 0 && gReleaseCalls == 0);

    puts("AnnibaleGPU submitQueueClose: slots 0/1/2+, idle, not-ready and invalid ids: PASS");
    return 0;
}
'''

MUTATIONS = (
    ("skip slot 0 and 1 drain", "if (found && slot >= 0 && annibale_gpu_ready())",
     "if (found && slot >= 2 && annibale_gpu_ready())"),
    ("skip context release on slot >= 2", "annibale_gpu_context_release(slot);", "(void)slot;"),
)


def run_case(fn_code: str, folder: Path, label: str) -> subprocess.CompletedProcess:
    src = folder / f"{label}.cpp"
    exe = folder / label
    src.write_text(HARNESS.replace("__PRODUCTION_FN__", fn_code))
    subprocess.run(
        ["c++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
         "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
         str(src), "-o", str(exe)],
        check=True,
    )
    return subprocess.run([str(exe)], capture_output=True, text=True)


def main() -> int:
    fn = extract_fn(SUBMIT.read_text(), "AnnibaleGPUUserClient::submitQueueClose")
    with tempfile.TemporaryDirectory(prefix="gpu-submit-close-") as tmp:
        folder = Path(tmp)
        res = run_case(fn, folder, "production")
        if res.returncode != 0:
            raise RuntimeError(res.stdout + res.stderr)
        print(res.stdout, end="")
        for label, before, after in MUTATIONS:
            assert fn.count(before) == 1, label
            mut = run_case(fn.replace(before, after, 1), folder, "mutant")
            assert mut.returncode != 0, f"mutation survived: {label}"
        print(f"AnnibaleGPU submitQueueClose mutations rejected: {len(MUTATIONS)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
