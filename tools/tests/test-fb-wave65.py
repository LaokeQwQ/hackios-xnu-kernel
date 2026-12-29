#!/usr/bin/env python3
"""Host ASan+UBSan test for Wave-65 display parity helpers (MiniFramebufferWave65.h)."""

import os
import subprocess
import tempfile

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
KERNEL_ROOT = os.path.abspath(os.path.join(SCRIPT_DIR, "..", ".."))
INC_DIR = os.path.join(KERNEL_ROOT, "xnu", "files", "iokit", "Kernel")

HARNESS = r"""
#include <assert.h>
#include <stdio.h>
#include "MiniFramebufferWave65.h"

int main(void) {
    /* 1. Idle AR divider: 120 -> 60 -> 30 Hz, 90 -> 45 -> 30 Hz, 60 -> 30 Hz */
    assert(fb_w65_max_idle_div(120) == 4);
    assert(fb_w65_max_idle_div(90) == 3);
    assert(fb_w65_max_idle_div(60) == 2);
    assert(fb_w65_self_idle_div(1, 120, 500, 5000, 500, false, false) == 1);
    assert(fb_w65_self_idle_div(1, 120, 2500, 2500, 2500, false, false) == 2);
    assert(fb_w65_self_idle_div(1, 120, 5500, 5500, 5500, false, false) == 4);
    /* Video 60 Hz hold when mod_ms < 2000 */
    assert(fb_w65_self_idle_div(1, 120, 6000, 500, 6000, false, false) == 2);
    assert(fb_w65_self_idle_div(0, 120, 6000, 6000, 6000, false, false) == 1);

    /* 2. Flip cadence tracker: 10 Hz overlay does not snap; >= 40 FPS promotes 120 Hz; 30 FPS promotes 60 Hz */
    struct fb_w65_flip_tracker tr = {0};
    assert(fb_w65_track_flip(&tr, 1000) == 2);
    for (int i = 1; i <= 5; i++) {
        assert(fb_w65_track_flip(&tr, 1000 + (uint64_t)i * 100) == 0); /* 10 Hz overlay */
    }
    assert(fb_w65_track_flip(&tr, 1616) == 0);
    assert(fb_w65_track_flip(&tr, 1632) == 0);
    assert(fb_w65_track_flip(&tr, 1648) == 0);
    assert(fb_w65_track_flip(&tr, 1664) == 2); /* 3rd consecutive fast frame promotes 120 Hz */

    tr = (struct fb_w65_flip_tracker){0};
    assert(fb_w65_track_flip(&tr, 2000) == 2);
    assert(fb_w65_track_flip(&tr, 2033) == 0);
    assert(fb_w65_track_flip(&tr, 2066) == 0);
    assert(fb_w65_track_flip(&tr, 2099) == 1); /* 3rd 30 FPS frame promotes 60 Hz */

    /* 3. Low-brightness floor, 0x53 dim byte, 0x55 ACL byte, 60/90/120 Hz vsync */
    assert(fb_w65_low_floor_dbv(0, true) == 0);
    assert(fb_w65_low_floor_dbv(16, true) == 5);
    assert(fb_w65_low_floor_dbv(96, true) == 96);
    assert(fb_w65_low_floor_dbv(56, true) > 5 && fb_w65_low_floor_dbv(56, true) < 96);
    assert(fb_w65_dim_cmd_byte(true, false) == 0x28);
    assert(fb_w65_dim_cmd_byte(true, true) == 0x20);
    assert(fb_w65_dim_cmd_byte(false, false) == 0x20);
    assert(fb_w65_acl_cmd_byte(0) == 0x10);
    assert(fb_w65_acl_cmd_byte(1) == 0x13);
    assert(fb_w65_acl_cmd_byte(2) == 0x12);
    assert(fb_w65_acl_cmd_byte(3) == 0x11);
    assert((fb_w65_vsync_cnt_for_hz(120, 120) & 0x7ffffu) == 60);
    assert((fb_w65_vsync_cnt_for_hz(120, 90) & 0x7ffffu) == 80);
    assert((fb_w65_vsync_cnt_for_hz(120, 60) & 0x7ffffu) == 120);

    /* 4. Outdoor HBM hysteresis (15k enter / 10k exit), thermal trip, 10-min burn-in guard */
    struct fb_w65_hbm_state st = {0};
    assert(fb_w65_hbm_eval(&st, 2, 16000000, 5000, 300, 400, false, 1000) == 0);
    assert(fb_w65_hbm_eval(&st, 2, 16000000, 5000, 300, 400, false, 3500) > FB_W65_BL_SDR_MAX);
    assert(st.active);
    /* Hysteresis band 12,000 lux stays active */
    assert(fb_w65_hbm_eval(&st, 2, 12000000, 5000, 300, 400, false, 4000) > FB_W65_BL_SDR_MAX);
    /* 10-min burn-in cap */
    uint32_t capped = fb_w65_hbm_eval(&st, 2, 50000000, 5000, 300, 400, false, 604000);
    assert(capped <= FB_W65_BL_HBM_THERM_HOLD);
    /* Battery >= 42.0 C thermal trip */
    assert(fb_w65_hbm_eval(&st, 2, 50000000, 5000, 420, 400, false, 605000) == 0);
    assert(st.therm_capped && !st.active);

    puts("PASS: Wave-65 display parity helpers (ASan+UBSan)");
    return 0;
}
"""

def main() -> None:
    with tempfile.TemporaryDirectory(prefix="fb-wave65-") as d:
        src = os.path.join(d, "test.c")
        exe = os.path.join(d, "test")
        with open(src, "w", encoding="utf-8", newline="\n") as f:
            f.write(HARNESS)
        subprocess.run([
            "clang", "-std=c11", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
            "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
            "-I", INC_DIR, src, "-o", exe,
        ], check=True)
        subprocess.run([exe], check=True)

if __name__ == "__main__":
    main()
