#!/usr/bin/env python3
"""Exercise the two XDCI shutdown paths with the 23G90 commandSleep precondition."""
from pathlib import Path
import subprocess
import tempfile


RUNTIME = Path(__file__).resolve().parents[2] / "xnu/files/iokit/Kernel/AnnibaleUsbRuntime.inc"
HARNESS = r'''
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <initializer_list>
#include "AnnibaleUsbDwc3Hw.h"

using thread_call_param_t = void *;
using event_t = void *;
using IOReturn = int;
enum { kIOReturnSuccess, USB_BOOT_CANCELLED, USB_OWN_RESET_REQUIRED };
static unsigned usb_core_rd(void *, unsigned reg) { return reg == DWC3_REG_DSTS ? DWC3_DSTS_DEVCTRLHLT : 0; }
static void usb_core_wr(void *, unsigned, unsigned) {}
static void usb_delay_us(void *, unsigned) {}
static void usb_boot_guard_finish(int) {}
static void thread_wakeup(event_t) {}
static void annibale_usbc_set_ucsi_rx(void *) {}
static void usb_publish_cable_resource(bool, unsigned) {}
static void IOLog(const char *, ...) {}
static bool locked;
static void lck_mtx_lock(int *) { assert(!locked); locked = true; }
static void lck_mtx_unlock(int *) { assert(locked); locked = false; }

struct OSObject {};
struct IOWorkLoop {
    bool inGate = false;
    int refs = 1;
    void retain() { ++refs; }
    void release() { assert(refs > 0); --refs; }
    using Action = IOReturn (*)(OSObject *, void *, void *, void *, void *);
    IOReturn runAction(Action fn, OSObject *target, void *provider) {
        assert(!locked && !inGate);
        inGate = true;
        IOReturn result = fn(target, provider, nullptr, nullptr, nullptr);
        assert(refs > 0);
        inGate = false;
        return result;
    }
};
struct IOService : OSObject {
    IOWorkLoop *loop = nullptr;
    IOService *provider = nullptr;
    unsigned stops = 0;
    IOWorkLoop *getWorkLoop() const { return loop; }
    void stop(IOService *nub) {
        assert(nub == provider && !locked);
        assert(loop && loop->inGate && "IOCommandGate::commandSleep outside controller gate");
        ++stops;
        // Drop the controller's reference before runAction leaves the gate.
        loop->release();
    }
};
struct AnnibaleUsbNub : IOService {
    bool detached = false;
    void unregisterInterrupt(int n) { assert(!locked && n == 0 && !detached); detached = true; }
};
static struct {
    bool quiesced, ucsi_stop;
    int *state_lock, *ucsi_rx_lock, ucsi_wait_event;
    IOService *xdci_svc;
    AnnibaleUsbNub *nub;
    unsigned conn_gen, owner_state;
    uintptr_t wrapper_va;
} gUsbRt;
static void usb_smmu_block_sid40_cb(void *) { assert(gUsbRt.nub->detached); }

@QUIESCE@

static void finish_start(IOService *xdci, AnnibaleUsbNub *nub) {
    @PUBLISH@
    assert(false && "late controller was published after shutdown");
}

int main() {
    for (bool late : {false, true}) {
        IOWorkLoop loop;
        AnnibaleUsbNub nub;
        IOService xdci;
        xdci.loop = &loop;
        xdci.provider = &nub;
        int state, rx;
        gUsbRt = {};
        gUsbRt.nub = &nub;
        gUsbRt.state_lock = &state;
        gUsbRt.ucsi_rx_lock = &rx;
        if (!late) gUsbRt.xdci_svc = &xdci;
        annibale_usb_quiesce_worker(nullptr, nullptr);
        if (late) finish_start(&xdci, &nub);
        annibale_usb_quiesce_worker(nullptr, nullptr);
        assert(!locked && gUsbRt.quiesced && !gUsbRt.xdci_svc);
        assert(xdci.stops == 1 && !loop.inGate && !loop.refs);
        assert(nub.detached && gUsbRt.owner_state == USB_OWN_RESET_REQUIRED);
    }
    puts("XDCI stop holds the work-loop gate on shutdown and late start");
}
'''


def main():
    code = RUNTIME.read_text()
    begin = code.index("/* ---- Pre-deadline clean quiesce")
    worker = code[begin:code.index("static void\nusb_schedule_pre_deadline_quiesce", begin)]
    publish = code[:code.index("gUsbRt.xdci_svc = xdci;")]
    publish = publish[publish.rindex("lck_mtx_lock(gUsbRt.state_lock);"):]
    with tempfile.TemporaryDirectory() as tmp:
        src = Path(tmp) / "quiesce.cpp"
        src.write_text(HARNESS.replace("@QUIESCE@", worker).replace("@PUBLISH@", publish))
        exe = src.with_suffix("")
        subprocess.run(["c++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-O1",
                        "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                        "-I", str(RUNTIME.parent), str(src), "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    main()
