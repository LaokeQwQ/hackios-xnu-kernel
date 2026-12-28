#!/usr/bin/env python3
"""Run the USB startup guard against a virtual clock, controller, battery and NVRAM."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DEV = ROOT / "xnu/files/bsd/dev/annibale"
KIT = ROOT / "xnu/files/iokit/Kernel"

HARNESS = r'''
#include <cassert>
#include <cerrno>
#include <cstdlib>
#include <cstdio>
#include "AnnibaleUsbTakeover.h"
using lck_mtx_t = int;
using event_t = void *;
using wait_result_t = int;
using thread_t = void *;
static thread_t const THREAD_NULL = nullptr;
static constexpr int THREAD_UNINT=1, THREAD_WAITING=2, THREAD_TIMED_OUT=3, THREAD_CONTINUE_NULL=0;
static constexpr int kSecondScale=1000000000, KERN_SUCCESS=0, RB_AUTOBOOT=0;
static int lock, failure;
static bool locked, power, shutting_down, woke, fresh, fail_thread, has_passcode;
static bool MiniAppleKeyStoreHasPasscode() { return has_passcode; }
static unsigned mmio_reads, starts, writes, flushes, readbacks, reboots;
static uint32_t address, endpoints;
static uint64_t now, deadline;
static void (*worker)(void *, wait_result_t);
static struct {
    lck_mtx_t *state_lock;
    bool quiesced, ucsi_allow_dev, cable_published;
    void *xdci_svc;
    uintptr_t wrapper_va;
} gUsbRt;
static void lck_mtx_lock(lck_mtx_t *l) { assert(l == &lock && !locked); locked = true; }
static void lck_mtx_unlock(lck_mtx_t *l) { assert(l == &lock && locked); locked = false; }
static uint32_t usb_mmio_rd32(uintptr_t va, uint32_t reg) {
    assert(locked && va && (reg == DWC3_REG_DCFG || reg == DWC3_REG_DALEPENA));
    ++mmio_reads;
    return reg == DWC3_REG_DCFG ? address : endpoints;
}
static void IOLog(const char *, ...) {}
static void thread_wakeup(event_t) { woke = true; }
static void *current_thread() { return &lock; }
static void thread_set_thread_name(void *, const char *) {}
static void thread_terminate(void *) {}
static void thread_deallocate(thread_t) {}
static int kernel_thread_start(void (*fn)(void *, wait_result_t), void *, thread_t *out) {
    ++starts;
    if (fail_thread) return ENOMEM;
    *out = &lock;
    worker = fn;
    return KERN_SUCCESS;
}
static void clock_interval_to_deadline(unsigned secs, int scale, uint64_t *dl) {
    assert(secs == 120 && scale == kSecondScale);
    *dl = now + secs;
}
static int assert_wait_deadline(event_t, int type, uint64_t dl) {
    assert(type == THREAD_UNINT);
    deadline = dl;
    return THREAD_WAITING;
}
static int thread_block(int) {
    if (woke) return 0;
    now = deadline;
    return THREAD_TIMED_OUT;
}
static int get_system_inshutdown() { return shutting_down; }
static int annibale_battery_external() { return power; }
enum { MCA_USB_REAL_TYPE, MCA_VBUS, XM_SDP, XM_CDP, XM_DCP };
static const int VBUS_PRESENT_UV = 4000000;
static int32_t charger, vbus;
static bool mca_recent(unsigned which, int32_t *out) {
    *out = which == MCA_USB_REAL_TYPE ? charger : vbus;
    return fresh;
}
@DATA_PORT@
static unsigned char nv[4096];
static unsigned annibale_nvram_bytes() { return failure == 1 ? 0 : 65536; }
#define kalloc_data(n, flags) static_cast<uint8_t *>(calloc(1, (n)))
#define kfree_data(p, n) free(p)
static int annibale_nvram_io(bool write, uint64_t offset, void *buf, uint64_t n) {
    assert(!locked && offset == 0x4000 && n == sizeof(nv));
    if (write) {
        ++writes;
        if (failure == 2) return EIO;
        memcpy(nv, buf, n);
    } else {
        assert(flushes == writes);
        ++readbacks;
        if (failure == 4) return EIO;
        memcpy(buf, nv, n);
        if (failure == 5) static_cast<unsigned char *>(buf)[0] ^= 1;
    }
    return 0;
}
static int annibale_nvram_flush() { ++flushes; return failure == 3 ? EIO : 0; }
@FASTBOOT@
static int reboot_kernel(int how, char *msg) {
    assert(!locked && how == RB_AUTOBOOT && !msg && writes == 1 && readbacks == 1);
    assert(!memcmp(nv, "ANNFAST1", 8));
    for (size_t i = 8; i < sizeof(nv); ++i) assert(!nv[i]);
    ++reboots;
    return EBUSY;
}
#include "AnnibaleUsbBootGuard.inc"

static void boot(bool host = true, bool persistent = true, bool thread_fail = false, bool dev_build = true) {
    gUsbBootState = USB_BOOT_OFF;
    gUsbRt = {&lock, false, true, true, &lock, 1};
    mmio_reads = starts = writes = flushes = readbacks = reboots = 0;
    power = fresh = true;
    woke = shutting_down = has_passcode = false;
    charger = XM_SDP;
    vbus = 5000000;
    fail_thread = thread_fail;
    now = failure = address = 0;
    endpoints = 3;
    worker = nullptr;
    annibale_usb_handoff_dt dt{};
    dt.flags = persistent ? ANNIBALE_USB_HANDOFF_PERSIST_FLAGS : ANNIBALE_USB_HANDOFF_REQ_FLAGS;
    if (host) dt.flags |= ANNIBALE_USB_HANDOFF_FLAG_FW_CONNECTED;
    if (dev_build) dt.flags |= ANNIBALE_USB_HANDOFF_FLAG_DEV_BUILD;
    usb_boot_guard_start(&dt);
    usb_boot_guard_start(&dt);
    assert(starts == (host && persistent && dev_build ? 1u : 0u));
}
static void finish(unsigned want) {
    if (worker) worker(nullptr, 0);
    usb_boot_guard_timeout();
    assert(!locked && reboots == want && writes <= 1);
    if (!failure && !want) assert(!writes);
    if (want) assert(now == 120);
}
int main() {
    boot(false); finish(0);
    boot(true, false); finish(0);
    boot(true, true, true); finish(0);
    boot(true, true, false, false); finish(0); // Formal release never arms boot guard.
    boot(); has_passcode = true; usb_boot_guard_observe();
    assert(usb_boot_guard_state() == USB_BOOT_CANCELLED); finish(0); assert(!mmio_reads);
    boot(); has_passcode = true; finish(0); // Passcode discovered at deadline cancels without reboot.
    assert(usb_boot_guard_state() == USB_BOOT_CANCELLED);
    boot(); address = 0x600860; endpoints = 0xf; usb_boot_guard_observe();
    assert(usb_boot_guard_state() == USB_BOOT_CONFIGURED);
    address = 0; endpoints = 3; usb_boot_guard_observe(); finish(0); assert(mmio_reads == 2);
    boot(); address = 8; endpoints = 0x27; finish(0);
    boot(); gUsbRt.cable_published = false; annibale_usb_mux_configured(); finish(0); assert(!mmio_reads);
    boot(); usb_boot_guard_partner(true, false); usb_boot_guard_partner(true, true); finish(0);
    boot(); usb_boot_guard_finish(USB_BOOT_CANCELLED); finish(0);
    boot(); power = false; finish(0);
    boot(); shutting_down = true; finish(0);
    boot(); gUsbRt = {}; charger = XM_DCP; finish(0);
    boot(); gUsbRt = {}; fresh = false; finish(0);
    boot(); gUsbRt = {}; vbus = 0; finish(0);
    boot(); gUsbRt = {}; charger = XM_CDP; finish(1); assert(!mmio_reads);
    boot(); usb_boot_guard_partner(false, false); finish(1);
    boot(); address = 8; endpoints = 3; finish(1); // SET_ADDRESS only.
    boot(); address = 8; endpoints = 7; finish(1); // No IN endpoint.
    boot(); address = 8; endpoints = 11; finish(1); // No OUT endpoint.
    boot(); address = 0; endpoints = 15; finish(1);
    boot(); address = endpoints = 0xffffffffU; finish(1);
    for (int f = 1; f <= 5; ++f) {
        boot(); failure = f; finish(0);
        assert(usb_boot_guard_state() == USB_BOOT_FAILED);
    }
    puts("USB boot guard: enumeration, cancellation, deadline and durable one-shot recovery passed");
}
'''


def main():
    nvram = (DEV / "annibale_nvram.inc").read_text()
    battery = (DEV / "annibale_battery.c").read_text()
    fastboot = nvram[nvram.index("#define NVRAM_FASTBOOT_AT"):nvram.index("static int\nsysctl_var_fastboot_next")]
    data_port = battery[battery.index("bool annibale_charger_data_port(void);"):].split("\n}", 1)[0] + "\n}"
    with tempfile.TemporaryDirectory() as tmp:
        src = Path(tmp) / "guard.cpp"
        src.write_text(HARNESS.replace("@FASTBOOT@", fastboot).replace("@DATA_PORT@", data_port))
        exe = Path(tmp) / "guard"
        subprocess.run(["c++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-O1", "-g",
                        "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                        "-I", str(KIT), str(src), "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    main()
