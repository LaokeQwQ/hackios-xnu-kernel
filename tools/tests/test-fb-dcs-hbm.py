#!/usr/bin/env python3
"""Host ASan+UBSan verification for MiniFramebufferDCS.inc HBM writes, 0x52 auto-fallback, and 0x53/0x54 dimming."""

from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DCS = ROOT / "xnu/files/iokit/Kernel/MiniFramebufferDCS.inc"


def extract_func(source: str, name: str) -> str:
    m = re.search(r"(?m)^" + re.escape(name) + r"\(", source)
    if m is None:
        raise ValueError(f"missing function {name}")
    start = source.rfind("\n", 0, m.start() - 1) + 1
    brace = source.index("{", m.end())
    depth = 0
    for i in range(brace, len(source)):
        if source[i] == "{":
            depth += 1
        elif source[i] == "}":
            depth -= 1
            if depth == 0:
                return source[start : i + 1]
    raise ValueError(f"unterminated function {name}")


def main():
    src = DCS.read_text()
    defs = "\n".join(
        line for line in src.splitlines()
        if line.startswith("#define DCS_PANEL_") or line.startswith("#define DCS_HBM_")
        or line.startswith("#define DCS_CHECKS")
    )
    struct_start = src.index("enum { DCS_OFF")
    struct_end = src.index("} dcs;", struct_start) + len("} dcs;")
    dcs_state = src[struct_start:struct_end]

    funcs = "\n\n".join(
        extract_func(src, name)
        for name in (
            "dcs_max",
            "dcs_effective",
            "dcs_write",
            "dcs_set_ctrl_dimming",
            "dcs_quiesce",
            "dcs_check",
            "MiniIOMobileFramebufferDCSHbmRejected",
            "MiniIOMobileFramebufferDCSHbmActive",
        )
    )

    harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "MiniFramebufferWave65.h"

static uint32_t gFBDimDcs = 0;
static uint32_t gFBLowFloor = 0;
static bool dcs_set_ctrl_dimming(bool enable, bool verify_readback);
static bool MiniIOMobileFramebufferDCSHbmActive(void);

typedef uintptr_t vm_offset_t;
typedef struct FakeLock { int held; } IOLock;
typedef void *thread_call_t;
typedef void *thread_call_param_t;

#define NSEC_PER_USEC 1000ull
static void IOLockLock(IOLock *l) { assert(l->held == 0); l->held = 1; }
static void IOLockUnlock(IOLock *l) { assert(l->held == 1); l->held = 0; }
static void IOLog(const char *, ...) {}
static void annibale_tl(const char *, ...) {}
static uint32_t gFBIdleProbe = 0, annibale_bl_trace = 0;
static uint64_t gNow = 100000;
static uint64_t mach_absolute_time(void) { return ++gNow; }
static void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) { *ns = t * 1000ull; }
static uint64_t micros(uint64_t t) { return t; }

static bool gHbmEnabled = false;
bool annibale_backlight_hbm_enabled(void) { return gHbmEnabled; }

static struct { uint32_t probe_auto; } flip;
static bool still_paused(void) { return false; }
static unsigned gResumes = 0;
static bool gResumeOK = false;
static bool flip_resume_probe_locked(const char *reason, bool retry) {
    assert(!strcmp(reason, "dcs-read") && retry);
    ++gResumes;
    return gResumeOK;
}

struct dcs_regs { uint32_t ctrl, status, fifo, dma, trig, ints, timeout, ack, tpg; };
static const char *gNextProblem = NULL;
static const char *gNextSendErr = NULL;
static int32_t gNextRead52 = -1;
static int32_t gNextRead54 = -1;
static uint32_t gSentPackets[32][2];
static unsigned gSentLen[32];
static unsigned gSentCount = 0;
static unsigned gFailCount = 0;

static void dcs_snap(struct dcs_regs *r) { memset(r, 0, sizeof(*r)); }
static const char *dcs_problem(const struct dcs_regs *b, const struct dcs_regs *a) {
    (void)b; (void)a;
    const char *p = gNextProblem;
    gNextProblem = NULL;
    return p;
}
static const char *dcs_send(const uint32_t *words, unsigned n, uint32_t length) {
    assert(gSentCount < 32 && (n == 1 || n == 2));
    gSentPackets[gSentCount][0] = words[0];
    gSentPackets[gSentCount][1] = n > 1 ? words[1] : 0u;
    gSentLen[gSentCount] = length;
    gSentCount++;
    const char *e = gNextSendErr;
    gNextSendErr = NULL;
    return e;
}
static int32_t dcs_read(uint8_t cmd) {
    if (cmd == 0x52) return gNextRead52;
    if (cmd == 0x54) return gNextRead54;
    return -1;
}

''' + defs + "\n" + dcs_state + r'''

static void dcs_fail(const char *why) { (void)why; dcs.state = DCS_FAILED; gFailCount++; }

''' + funcs + r'''

static IOLock gDcsLock;

static void reset_dcs(void) {
    memset(&dcs, 0, sizeof(dcs));
    gDcsLock.held = 0;
    dcs.dsi = 1;
    dcs.lock = &gDcsLock;
    dcs.state = DCS_READY;
    dcs.canRead = true;
    dcs.ctrl_display = -1;
    gHbmEnabled = false;
    gNextProblem = NULL;
    gNextSendErr = NULL;
    gNextRead52 = -1;
    gNextRead54 = -1;
    gSentCount = 0;
    gFailCount = 0;
    flip.probe_auto = 0;
}

int main(void) {
    /* 1. SDR mode: > 0x1a5e clamps to 0x1a5e (51 1a 5e), HBM inactive. */
    reset_dcs();
    assert(dcs_max() == DCS_PANEL_MAX && !MiniIOMobileFramebufferDCSHbmActive());
    assert(dcs_write(0x34bc, true));
    assert(dcs.sent == DCS_PANEL_MAX && gSentCount == 1);
    assert(gSentPackets[0][0] == 0xc0390003u);
    assert(gSentPackets[0][1] == (0xff000000u | (0x5eu << 16) | (0x1au << 8) | 0x51u));

    /* 2. HBM enabled: direct 14-bit 51 hi lo up to 0x34bc, zero transition flashes, > 0x34bc clamped. */
    reset_dcs();
    gHbmEnabled = true;
    assert(dcs_max() == DCS_PANEL_HBM_MAX && MiniIOMobileFramebufferDCSHbmActive());
    assert(dcs_write(0x25a0, true));
    assert(dcs.sent == 0x25a0u && gSentCount == 1);
    assert(gSentPackets[0][1] == (0xff000000u | (0xa0u << 16) | (0x25u << 8) | 0x51u));
    assert(dcs_write(0x3fff, true));
    assert(dcs.sent == DCS_PANEL_HBM_MAX && gSentCount == 2);
    assert(gSentPackets[1][1] == (0xff000000u | (0xbcu << 16) | (0x34u << 8) | 0x51u));

    /* 3. HBM 0x52 readback within tolerance keeps HBM active and hbm_rejected == 0. */
    gNextRead52 = 0x34b8;
    dcs_check(NULL, NULL);
    assert(dcs.hbm_checks == 1 && MiniIOMobileFramebufferDCSHbmRejected() == 0 &&
           MiniIOMobileFramebufferDCSHbmActive() && dcs.sent == DCS_PANEL_HBM_MAX);

    /* 4. HBM 0x52 readback clamped by panel (<= 0x1a5e) triggers hbm_rejected + fallback to 0x1a5e. */
    gNextRead52 = (int32_t)DCS_PANEL_MAX;
    dcs_check(NULL, NULL);
    assert(dcs.hbm_checks == 2 && MiniIOMobileFramebufferDCSHbmRejected() == 1 &&
           !MiniIOMobileFramebufferDCSHbmActive() && dcs_max() == DCS_PANEL_MAX &&
           dcs.sent == DCS_PANEL_MAX);
    assert(dcs_write(0x3000, true) && dcs.sent == DCS_PANEL_MAX);

    /* 5. fb_dim_dcs (53 28 -> 0x54 DD=1 verify) and dcs_quiesce() restore (53 20). */
    reset_dcs();
    gNextRead54 = 0x28;
    assert(dcs_set_ctrl_dimming(true, true));
    assert(dcs.dim_active && dcs.ctrl_display == 0x28 && gSentCount == 1 && gSentPackets[0][0] == 0x80152853u);
    dcs_quiesce();
    assert(!dcs.dim_active && gSentCount == 2 && gSentPackets[1][0] == 0x80152053u);
    /* Second quiesce is a no-op once dim_active is cleared. */
    dcs_quiesce();
    assert(gSentCount == 2);

    /* 6. 53 28 rejected by panel (0x54 reads DD=0) clears dim_active; dcs_problem fails closed. */
    reset_dcs();
    gNextRead54 = 0x20;
    assert(!dcs_set_ctrl_dimming(true, true) && !dcs.dim_active && dcs.state == DCS_READY);
    gNextProblem = "a new DSI_ERROR";
    assert(!dcs_set_ctrl_dimming(true, true) && dcs.state == DCS_FAILED && gFailCount == 1);

    /* 7. Only an explicit timed probe may resume for readback, and a
     * failed resume consumes neither the normal nor the HBM check budget. */
    reset_dcs();
    gHbmEnabled = true;
    assert(dcs_write(0x25a0, true));
    gNextRead52 = 0x25a0;
    flip.probe_auto = 1;
    gFBIdleProbe = 3;
    dcs_check(NULL, NULL);
    assert(!gResumes && !dcs.checks && !dcs.hbm_checks);
    gFBIdleProbe = 2;
    dcs_check(NULL, NULL);
    assert(gResumes == 1 && !dcs.checks && !dcs.hbm_checks);
    gResumeOK = true;
    dcs_check(NULL, NULL);
    assert(gResumes == 2 && dcs.checks == 1 && dcs.hbm_checks == 1);

    /* 8. No fresh brightness DMA after a failed CTRL packet. */
    reset_dcs();
    gFBDimDcs = 1;
    gNextSendErr = "synthetic 0x53 failure";
    assert(!dcs_write(512, false));
    assert(dcs.state == DCS_FAILED && gSentCount == 1 && !dcs.sent);
    assert((gSentPackets[0][0] & 255u) == 0x53u);

    /* 9. Neither thermal cap nor screen-off requests may be boosted by DCS. */
    reset_dcs();
    gHbmEnabled = true;
    assert(dcs_write(1350, false) && dcs.sent == 1350);
    assert(dcs_write(DCS_PANEL_MIN, false) && dcs.sent == DCS_PANEL_MIN);
    gFBLowFloor = 1;
    uint32_t previous = 0;
    for (uint32_t i = DCS_PANEL_MIN; i <= 128; ++i) {
        uint32_t mapped = dcs_effective(i);
        assert(mapped >= previous && mapped <= i);
        previous = mapped;
    }
    printf("test-fb-dcs-hbm: all 9 scenarios passed\n");
    return 0;
}
'''

    with tempfile.TemporaryDirectory(prefix="dcs-hbm-") as tmp:
        cfile = Path(tmp) / "test.cpp"
        exe = Path(tmp) / "test"
        cfile.write_text(harness)
        subprocess.run(
            [
                "clang++", "-std=c++17", "-O1", "-g", "-fsanitize=address,undefined",
                "-fno-omit-frame-pointer", "-Wall", "-Wextra", "-Werror", "-Wshadow",
                "-I", str(ROOT / "xnu/files/iokit/Kernel"), str(cfile), "-o", str(exe),
            ],
            check=True,
        )
        subprocess.run([str(exe)], check=True, timeout=15)


if __name__ == "__main__":
    main()
