#!/usr/bin/env python3
"""Host ASan+UBSan regression test for GH #32 still_over() extracted directly from MiniFramebufferSysctls.inc."""

import os
import re
import subprocess
import sys
import tempfile

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
KERNEL_ROOT = os.path.abspath(os.path.join(SCRIPT_DIR, "..", ".."))
SYSCTLS_INC = os.path.join(KERNEL_ROOT, "xnu", "files", "iokit", "Kernel", "MiniFramebufferSysctls.inc")


def extract_still_over(src: str) -> str:
    m = re.search(r"static void\s+still_over\s*\([^\)]*\)\s*\{.*?\n\}", src, re.S)
    if not m:
        raise RuntimeError("still_over() not found in MiniFramebufferSysctls.inc")
    return m.group(0)


HARNESS_TMPL = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef struct FakeLock { int held; int locks; int unlocks; int wakeups; } IOLock;

static void IOLockLock(IOLock *l) { assert(l->held == 0); l->held = 1; l->locks++; }
static void IOLockUnlock(IOLock *l) { assert(l->held == 1); l->held = 0; l->unlocks++; }
static void IOLockWakeup(IOLock *l, void *ev, bool one) { (void)ev; (void)one; assert(l->held == 1); l->wakeups++; }

static uint64_t g_now = 1000;
static uint64_t mach_absolute_time(void) { return ++g_now; }

struct IOMobileFramebuffer {
    bool fPowerOffRequested;
    IOLock *fSwapLock;
    uint8_t fSwap[16];
};

static struct { IOLock *lock; } dcs;
static struct { bool asleep; bool dark; } panel;
static struct { bool paused; uint64_t busy; } still;
static struct { uint32_t probe_auto; uint64_t probe_deadline; } flip;

static int g_panel_rate_calls = 0;
static bool g_panel_rate_last = true;
static int g_restore_calls = 0;

static void panel_rate(bool slow) {
    assert(dcs.lock->held == 1);
    g_panel_rate_calls++;
    g_panel_rate_last = slow;
}

static bool flip_restore_autorefresh(void) {
    assert(dcs.lock->held == 1);
    g_restore_calls++;
    __atomic_store_n(&flip.probe_auto, 0u, __ATOMIC_RELEASE);
    still.paused = false;
    return true;
}

/* Extracted verbatim from MiniFramebufferSysctls.inc */
__STILL_OVER__

static void reset_state(IOLock *dcs_l, IOLock *swap_l, IOMobileFramebuffer *fb) {
    memset(dcs_l, 0, sizeof(*dcs_l));
    memset(swap_l, 0, sizeof(*swap_l));
    memset(fb, 0, sizeof(*fb));
    memset(&panel, 0, sizeof(panel));
    memset(&still, 0, sizeof(still));
    memset(&flip, 0, sizeof(flip));
    dcs.lock = dcs_l;
    fb->fSwapLock = swap_l;
    g_panel_rate_calls = 0;
    g_panel_rate_last = true;
    g_restore_calls = 0;
}

int main(void) {
    IOLock dcs_l, swap_l;
    IOMobileFramebuffer fb;

    /* Case 1: Normal still.paused == true with refresh == true -> restores autorefresh & bumps rate */
    reset_state(&dcs_l, &swap_l, &fb);
    still.paused = true;
    flip.probe_auto = 0x80000001u;
    still_over(&fb, true);
    assert(g_panel_rate_calls == 1 && !g_panel_rate_last);
    assert(g_restore_calls == 1 && flip.probe_auto == 0u && !still.paused);
    assert(still.busy != 0 && swap_l.wakeups == 1 && dcs_l.held == 0 && swap_l.held == 0);

    /* Case 2 (GH #32): flip_pause_refresh() hit EIO -> probe_auto != 0 while still.paused == false */
    reset_state(&dcs_l, &swap_l, &fb);
    still.paused = false;
    flip.probe_auto = 0x80000001u;
    still_over(&fb, true);
    assert(g_panel_rate_calls == 1 && !g_panel_rate_last);
    assert(g_restore_calls == 1 && flip.probe_auto == 0u);
    assert(swap_l.wakeups == 1);

    /* Case 3: Touch wake (refresh == false) bumps rate without restoring autorefresh */
    reset_state(&dcs_l, &swap_l, &fb);
    still.paused = true;
    flip.probe_auto = 0x80000001u;
    still_over(&fb, false);
    assert(g_panel_rate_calls == 1 && !g_panel_rate_last);
    assert(g_restore_calls == 0 && flip.probe_auto == 0x80000001u && still.paused);

    /* Case 4: Screen-off panel.asleep == true -> zero DCS panel_rate and zero autorefresh restore */
    reset_state(&dcs_l, &swap_l, &fb);
    panel.asleep = true;
    fb.fPowerOffRequested = true;
    flip.probe_auto = 0x80000001u;
    still_over(&fb, true);
    assert(g_panel_rate_calls == 0 && g_restore_calls == 0 && flip.probe_auto == 0x80000001u);

    /* Case 5: panel.dark == true -> zero DCS panel_rate and zero autorefresh restore */
    reset_state(&dcs_l, &swap_l, &fb);
    panel.dark = true;
    flip.probe_auto = 0x80000001u;
    still_over(&fb, true);
    assert(g_panel_rate_calls == 0 && g_restore_calls == 0 && flip.probe_auto == 0x80000001u);

    /* Case 6: Screen-off until_wake with gPanelSleep=0 (panel.asleep=false, fPowerOffRequested=true) -> no restore */
    reset_state(&dcs_l, &swap_l, &fb);
    fb.fPowerOffRequested = true;
    flip.probe_auto = 0x80000001u;
    still_over(&fb, true);
    assert(g_panel_rate_calls == 1 && g_restore_calls == 0 && flip.probe_auto == 0x80000001u);

    /* Case 7: Timed autorefresh probe (probe_deadline != 0) -> no premature restore */
    reset_state(&dcs_l, &swap_l, &fb);
    flip.probe_auto = 0x80000001u;
    flip.probe_deadline = 999999ULL;
    still_over(&fb, true);
    assert(g_panel_rate_calls == 1 && g_restore_calls == 0 && flip.probe_auto == 0x80000001u);

    printf("test-fb-still-over: all 7 assertions passed\n");
    return 0;
}
"""


def main():
    src = open(SYSCTLS_INC, "r", encoding="utf-8").read()
    body = extract_still_over(src)
    code = HARNESS_TMPL.replace("__STILL_OVER__", body)
    with tempfile.TemporaryDirectory() as tmp:
        cpp = os.path.join(tmp, "still_over_test.cpp")
        exe = os.path.join(tmp, "still_over_test")
        with open(cpp, "w", encoding="utf-8") as f:
            f.write(code)
        res = subprocess.run([
            "clang++", "-std=c++17", "-O2", "-g", "-fsanitize=address,undefined",
            "-fno-omit-frame-pointer", "-Wall", "-Wextra", "-Werror", "-Wshadow",
            cpp, "-o", exe,
        ], capture_output=True, text=True)
        if res.returncode != 0:
            sys.stderr.write(res.stdout + res.stderr)
            sys.exit(res.returncode)
        run = subprocess.run([exe], capture_output=True, text=True)
        if run.returncode != 0:
            sys.stderr.write(run.stdout + run.stderr)
            sys.exit(run.returncode)
        print(run.stdout.strip())


if __name__ == "__main__":
    main()
