#!/usr/bin/env python3
"""Host ASan+UBSan unit test for the framebuffer performance overlay renderer and pixel mirror."""

import os
import shlex
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
KERNEL_DIR = os.path.join(ROOT, "xnu", "files", "iokit", "Kernel")

HARNESS = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "MiniFramebufferMirror.h"
#include "MiniFramebufferOverlayRender.inc"

static uint32_t channel(uint32_t px, unsigned shift) {
    return (px >> shift) & 0xffu;
}

static void test_frame_stats(void) {
    struct fb_overlay_work_ring ring = {};
    uint64_t t = 1000000ull;
    uint32_t fps = 1, p95 = 1, p99 = 1, jank = 1, ca = 1, fb = 1;

    fb_overlay_work_summary(&ring, t, 120, &fps, &p95, &p99, &jank, &ca, &fb);
    assert(fps == 0 && p95 == 0 && p99 == 0 && jank == 0 && ca == 0 && fb == 0);

    /* 10 Hz clock-second partial tick (large_area=false, 2.0 ms work) must report 120 FPS, never 10 FPS */
    for (unsigned i = 0; i < 10; i++) {
        t += 100000;
        fb_overlay_work_record(&ring, 1200, 800, 8333, false, t);
    }
    fb_overlay_work_summary(&ring, t, 120, &fps, &p95, &p99, &jank, &ca, &fb);
    assert(fps == 12000 && p95 == 2000 && p99 == 2000 && jank == 0 && ca == 1200 && fb == 800);

    /* Static screen > 2 s retains 120 FPS instead of dropping to 0 */
    fb_overlay_work_summary(&ring, t + 2000000, 120, &fps, &p95, &p99, &jank, &ca, &fb);
    assert(fps == 12000 && p95 == 2000 && p99 == 2000 && jank == 0 && ca == 1200 && fb == 800);
}

static void test_frame_window_and_pauses(void) {
    struct fb_overlay_work_ring ring = {};
    uint64_t t = 2000000ull;
    uint32_t fps = 0, p95 = 0, p99 = 0, jank = 0, ca = 0, fb = 0;

    /* 9 fast 3.0 ms frames + 1 slow 25.0 ms hitch: per-frame floor prevents average from masking the hitch */
    for (unsigned i = 0; i < 9; i++) {
        t += 8333;
        fb_overlay_work_record(&ring, 2000, 1000, 8333, true, t);
    }
    t += 25000;
    fb_overlay_work_record(&ring, 19000, 6000, 8333, true, t);
    fb_overlay_work_summary(&ring, t, 120, &fps, &p95, &p99, &jank, &ca, &fb);
    assert(fps >= 9950 && fps <= 10050);
    assert(p95 == 25000 && p99 == 25000 && jank == 1);

    /* Continuous 30 FPS full-screen game (large_area=true, 33.3 ms gap, light 5 ms compositor work) -> 30 FPS, 0 jank */
    memset(&ring, 0, sizeof(ring));
    t = 5000000ull;
    for (unsigned i = 0; i < 18; i++) {
        t += 33333;
        fb_overlay_work_record(&ring, 3000, 2000, 8333, true, t);
    }
    fb_overlay_work_summary(&ring, t, 120, &fps, &p95, &p99, &jank, &ca, &fb);
    assert(fps >= 2980 && fps <= 3020);
    assert(p95 == 5000 && p99 == 5000 && jank == 0);

    /* Continuous 60 FPS full-screen game -> 60 FPS, 0 jank */
    memset(&ring, 0, sizeof(ring));
    t = 8000000ull;
    for (unsigned i = 0; i < 32; i++) {
        t += 16667;
        fb_overlay_work_record(&ring, 3000, 2000, 8333, true, t);
    }
    fb_overlay_work_summary(&ring, t, 120, &fps, &p95, &p99, &jank, &ca, &fb);
    assert(fps >= 5980 && fps <= 6020 && jank == 0);

    /* Single full-screen tap after > 250 ms idle pause does not pull down FPS */
    t += 500000;
    fb_overlay_work_record(&ring, 2500, 1500, 8333, true, t);
    fb_overlay_work_summary(&ring, t, 120, &fps, &p95, &p99, &jank, &ca, &fb);
    assert(fps == 12000 && jank == 0);

    /* 120-frame P99 vs P95 separation + 1 s jank window expiry + 99 cap */
    memset(&ring, 0, sizeof(ring));
    t = 20000000ull;
    for (unsigned i = 0; i < 118; i++) {
        t += 8000;
        fb_overlay_work_record(&ring, 2200, 1100, 8333, true, t);
    }
    t += 18000;
    fb_overlay_work_record(&ring, 14000, 4000, 8333, true, t);
    t += 18000;
    fb_overlay_work_record(&ring, 14000, 4000, 8333, true, t);
    fb_overlay_work_summary(&ring, t, 120, &fps, &p95, &p99, &jank, &ca, &fb);
    assert(p95 == 3300 && p99 == 18000 && jank == 2);
    /* After > 1 s idle, jank_1s expires to 0 even while ring still holds the frames */
    fb_overlay_work_summary(&ring, t + 1000001ull, 120, &fps, &p95, &p99, &jank, &ca, &fb);
    assert(p99 == 18000 && jank == 0);
    /* > 99 slow frames in 1 s caps jank_1s at 99 */
    memset(&ring, 0, sizeof(ring));
    t = 30000000ull;
    for (unsigned i = 0; i < 105; i++) {
        t += 9000;
        fb_overlay_work_record(&ring, 7000, 2000, 8333, true, t);
    }
    fb_overlay_work_summary(&ring, t, 120, &fps, &p95, &p99, &jank, &ca, &fb);
    assert(jank == 99);

    /* 125 ms chart bucket aggregates frames since last sample and resets on take */
    memset(&ring, 0, sizeof(ring));
    uint32_t bucket_fps = 0;
    assert(!fb_overlay_work_take_bucket_fps_x100(&ring, 120, &bucket_fps));
    t = 12000000ull;
    for (unsigned i = 0; i < 9; i++) {
        t += 8333;
        fb_overlay_work_record(&ring, 2000, 1000, 8333, true, t);
    }
    t += 25000;
    fb_overlay_work_record(&ring, 19000, 6000, 8333, true, t);
    assert(fb_overlay_work_take_bucket_fps_x100(&ring, 120, &bucket_fps));
    assert(bucket_fps >= 9950 && bucket_fps <= 10050);
    /* Second take without new frames reports false so idle screens never push empty bars */
    assert(!fb_overlay_work_take_bucket_fps_x100(&ring, 120, &bucket_fps));
    assert(!ring.bucket_eff_us && !ring.bucket_frames);
    // Sum of durations, not the arithmetic mean of 100 and 33.33 fps.
    fb_overlay_work_record(&ring, 10000, 0, 8333, false, t+10000);
    fb_overlay_work_record(&ring, 30000, 0, 8333, false, t+40000);
    assert(fb_overlay_work_take_bucket_fps_x100(&ring, 120, &bucket_fps));
    assert(bucket_fps==5000);
    fb_overlay_work_record(&ring, 12, 10, 1, false, t+50000);
    assert(fb_overlay_work_take_bucket_fps_x100(&ring, 60, &bucket_fps));
    assert(bucket_fps==6000);
    fb_overlay_work_record(&ring, 15, 2, 1, false, t+60000);
    assert(fb_overlay_work_take_bucket_fps_x100(&ring, 0, &bucket_fps));
    assert(bucket_fps==FB_OVERLAY_DEFAULT_HZ*100u);
}

static void test_opaque_blend(void) {
    uint32_t state = 0x12345678u;
    uint32_t under[153], over[153], out[153];

    for (unsigned i = 0; i < 10000; i++) {
        state = state * 1664525u + 1013904223u;
        uint32_t dst = 0xff000000u | (state & 0xffffffu);
        state = state * 1664525u + 1013904223u;
        uint32_t src = state;
        uint32_t alpha = (i % 17 == 0) ? 0u : (i % 19 == 0) ? 255u : (src >> 24);
        uint32_t r = ((src >> 16) & 0xffu) * alpha / 255u;
        uint32_t g = ((src >> 8) & 0xffu) * alpha / 255u;
        uint32_t b = (src & 0xffu) * alpha / 255u;

        src = (alpha << 24) | (r << 16) | (g << 8) | b;
        assert(fb_pixel_src_over_opaque(dst, src) == fb_pixel_src_over(dst, src));
        if (i < 153) {
            under[i] = dst;
            over[i] = src;
        }
    }
    fb_pixel_src_over_opaque_row(out, under, over, 153);
    for (unsigned i = 0; i < 153; i++) {
        assert(out[i] == fb_pixel_src_over(under[i], over[i]));
    }
}

static void test_mirror_clipping(void) {
    uint32_t backing[12];
    uint32_t source[8];
    struct fb_pixel_mirror mirror = {
        .pixels = backing, .x0 = 10, .y0 = 5, .width = 4, .height = 3
    };

    for (unsigned i = 0; i < 12; i++) backing[i] = 0xdead0000u + i;
    for (unsigned i = 0; i < 8; i++) source[i] = 0x1000u + i;
    fb_pixel_mirror_row(&mirror, 5, source, 8, 8);
    for (unsigned i = 0; i < 4; i++) {
        assert(backing[i] == source[i + 2]);
    }
    fb_pixel_mirror_row(&mirror, 4, source, 8, 8);
    fb_pixel_mirror_store(&mirror, 9, 5, 0xffffu);
    fb_pixel_mirror_store(&mirror, 14, 5, 0xffffu);
    fb_pixel_mirror_store(&mirror, 10, 4, 0xffffu);
    for (unsigned i = 0; i < 4; i++) {
        assert(backing[i] == source[i + 2]);
    }

    fb_pixel_mirror_clear(&mirror, 12, 5, 20, 7);
    for (unsigned i = 0; i < 4; i++) {
        bool cleared = i >= 2;
        assert((backing[i] == 0) == cleared);
        assert((backing[4 + i] == 0) == cleared);
        assert(backing[8 + i] == 0xdead0000u + 8 + i);
    }
}


static void test_layout_rotation(void) {
    struct fb_overlay_layout portrait = fb_overlay_layout_for(1156, 2510, 152,
        FB_OVERLAY_ORIENTATION_PORTRAIT, FB_OVERLAY_MODE_FULL);
    struct fb_overlay_layout right = fb_overlay_layout_for(1156, 2510, 152,
        FB_OVERLAY_ORIENTATION_LANDSCAPE_RIGHT, FB_OVERLAY_MODE_FULL);
    struct fb_overlay_layout left = fb_overlay_layout_for(1156, 2510, 152,
        FB_OVERLAY_ORIENTATION_LANDSCAPE_LEFT, FB_OVERLAY_MODE_FULL);
    uint32_t sx = 0, sy = 0;

    assert(portrait.x0 == 692 && portrait.y0 == 166);
    assert(portrait.width == 440 && portrait.height == 180);
    assert(portrait.rotation == FB_OVERLAY_ROTATE_NONE);
    assert(right.x0 == 952 && right.y0 == 2046);
    assert(right.width == 180 && right.height == 440);
    assert(right.rotation == FB_OVERLAY_ROTATE_CW);
    assert(left.x0 == 24 && left.y0 == 24);
    assert(left.width == 180 && left.height == 440);
    assert(left.rotation == FB_OVERLAY_ROTATE_CCW);
    assert(!fb_overlay_layout_same(&portrait, &right));

    fb_overlay_source_coords(FB_OVERLAY_ROTATE_CCW, 440, 180, 0, 0, &sx, &sy);
    assert(sx == 439 && sy == 0);
    fb_overlay_source_coords(FB_OVERLAY_ROTATE_CCW, 440, 180, 0, 439, &sx, &sy);
    assert(sx == 0 && sy == 0);
    fb_overlay_source_coords(FB_OVERLAY_ROTATE_CW, 440, 180, 0, 0, &sx, &sy);
    assert(sx == 0 && sy == 179);
    fb_overlay_source_coords(FB_OVERLAY_ROTATE_CW, 440, 180, 179, 439, &sx, &sy);
    assert(sx == 439 && sy == 0);

    /* Compact 440x36 mode portrait & landscape geometry + CW/CCW rotation corners */
    struct fb_overlay_layout cp = fb_overlay_layout_for(1156, 2510, 152,
        FB_OVERLAY_ORIENTATION_PORTRAIT, FB_OVERLAY_MODE_COMPACT);
    struct fb_overlay_layout cr = fb_overlay_layout_for(1156, 2510, 152,
        FB_OVERLAY_ORIENTATION_LANDSCAPE_RIGHT, FB_OVERLAY_MODE_COMPACT);
    struct fb_overlay_layout cl = fb_overlay_layout_for(1156, 2510, 152,
        FB_OVERLAY_ORIENTATION_LANDSCAPE_LEFT, FB_OVERLAY_MODE_COMPACT);
    assert(cp.x0 == 692 && cp.y0 == 166 && cp.width == 440 && cp.height == 36 && cp.rotation == FB_OVERLAY_ROTATE_NONE);
    assert(cr.x0 == 1096 && cr.y0 == 2046 && cr.width == 36 && cr.height == 440 && cr.rotation == FB_OVERLAY_ROTATE_CW);
    assert(cl.x0 == 24 && cl.y0 == 24 && cl.width == 36 && cl.height == 440 && cl.rotation == FB_OVERLAY_ROTATE_CCW);
    assert(!fb_overlay_layout_same(&portrait, &cp));

    fb_overlay_source_coords(FB_OVERLAY_ROTATE_CW, 440, 36, 0, 0, &sx, &sy);
    assert(sx == 0 && sy == 35);
    fb_overlay_source_coords(FB_OVERLAY_ROTATE_CW, 440, 36, 35, 439, &sx, &sy);
    assert(sx == 439 && sy == 0);
    fb_overlay_source_coords(FB_OVERLAY_ROTATE_CCW, 440, 36, 0, 0, &sx, &sy);
    assert(sx == 439 && sy == 0);
    fb_overlay_source_coords(FB_OVERLAY_ROTATE_CCW, 440, 36, 35, 439, &sx, &sy);
    assert(sx == 0 && sy == 35);
}

static struct fb_overlay_power_raw make_raw(uint32_t seq, uint32_t flags, int32_t soc,
    int32_t vbat_mv, int32_t ibat_ma, int32_t vbus_mv, int32_t ibus_ma,
    uint8_t status, uint8_t fsm, int8_t xm_type) {
    struct fb_overlay_power_raw r = {};
    r.size = sizeof(r);
    r.seq = seq;
    r.sample_at = 1000000ull;
    r.bus_at = 1000000ull;
    r.supply_gen = 1;
    r.soc_pct = soc;
    r.vbat_mv = vbat_mv;
    r.ibat_ma = ibat_ma;
    r.temp_c = 32;
    r.vbus_mv = vbus_mv;
    r.ibus_ma = ibus_ma;
    r.flags = flags;
    r.status = status;
    r.fsm = fsm;
    r.xm_type = xm_type;
    return r;
}

static void assert_all_glyphs_present(const char *s) {
    for (size_t i = 0; s[i] != '\0'; i++) {
        if (s[i] != ' ') {
            assert(fb_overlay_glyph(s[i]) != NULL);
        }
    }
}

static void test_power_policy_and_gating(void) {
    struct fb_overlay_power_filter filt = {};
    struct fb_overlay_power_view v = {};

    /* Invalid / pre-publish / bad size / stale */
    fb_overlay_power_eval(&filt, NULL, 0, 0, 0, &v);
    assert(v.mode == FB_OVERLAY_PWR_UNAVAIL && !v.show_batt_w && !filt.have);

    struct fb_overlay_power_raw bad = make_raw(0, 0, 0, 0, 0, 0, -1, 0, 0, -1);
    fb_overlay_power_eval(&filt, &bad, 0, 0, 1000000ull, &v);
    assert(v.mode == FB_OVERLAY_PWR_UNAVAIL && !v.show_batt_w);

    bad.size = 60;
    fb_overlay_power_eval(&filt, &bad, 0, 0, 1000000ull, &v);
    assert(v.mode == FB_OVERLAY_PWR_UNAVAIL);

    /* Fault with invalid gauge sample still alerts FAULT instead of silent UNAVAIL */
    struct fb_overlay_power_raw flt_inv = make_raw(2, FB_OVERLAY_PWR_FLAG_FAULT, 82, 0, 0, 0, -1, 3,
        FB_OVERLAY_CHG_FSM_FAULT, -1);
    fb_overlay_power_eval(&filt, &flt_inv, 0, 0, 1000000ull, &v);
    assert(v.mode == FB_OVERLAY_PWR_FAULT && !v.show_batt_w && v.soc_pct == 82);

    /* 1. Pure battery discharging: accurate whole-device -W */
    struct fb_overlay_power_raw bat = make_raw(3, FB_OVERLAY_PWR_FLAG_VALID, 82, 3840, -730,
        0, -1, FB_OVERLAY_BAT_STATUS_DISCHARGING, 0, -1);
    fb_overlay_power_eval(&filt, &bat, 2000000ull, UINT64_MAX, 5000000ull, &v);
    assert(v.mode == FB_OVERLAY_PWR_BAT && v.show_batt_w && v.batt_mw == -2803 && !v.in_valid);

    /* Battery sample aged 30s (waking from panel-off rest) stays valid; >35s expires */
    fb_overlay_power_eval(&filt, &bat, 30000000ull, UINT64_MAX, 5000000ull, &v);
    assert(v.mode == FB_OVERLAY_PWR_BAT && v.show_batt_w);
    fb_overlay_power_eval(&filt, &bat, 36000000ull, UINT64_MAX, 5000000ull, &v);
    assert(v.mode == FB_OVERLAY_PWR_UNAVAIL && !v.show_batt_w && !filt.have);

    /* Unplugged tiny positive noise (+30 mA) clamps to 0 mW; unplug race (+200 mA) suppresses */
    struct fb_overlay_power_raw bat_noise = make_raw(4, FB_OVERLAY_PWR_FLAG_VALID, 82, 3840, 30,
        0, -1, FB_OVERLAY_BAT_STATUS_DISCHARGING, 0, -1);
    fb_overlay_power_eval(&filt, &bat_noise, 1000000ull, UINT64_MAX, 10000000ull, &v);
    assert(v.mode == FB_OVERLAY_PWR_BAT && v.show_batt_w && v.batt_mw == 0);
    bat_noise.ibat_ma = 200;
    fb_overlay_power_eval(&filt, &bat_noise, 1000000ull, UINT64_MAX, 11000000ull, &v);
    assert(v.mode == FB_OVERLAY_PWR_BAT && !v.show_batt_w);

    /* 2. battery_only=1 transition: SUSP_REQ without SUSP_SETTLED -> NOCHG_WAIT (no bogus discharge!) */
    struct fb_overlay_power_raw susp_wait = make_raw(5,
        FB_OVERLAY_PWR_FLAG_VALID | FB_OVERLAY_PWR_FLAG_EXTERNAL | FB_OVERLAY_PWR_FLAG_SUSP_REQ |
        FB_OVERLAY_PWR_FLAG_VBUS_VALID | FB_OVERLAY_PWR_FLAG_IBUS_VALID,
        82, 3900, 1500, 5000, 2000, FB_OVERLAY_BAT_STATUS_CHARGING, 2, 1);
    fb_overlay_power_eval(&filt, &susp_wait, 1000000ull, 1000000ull, 15000000ull, &v);
    assert(v.mode == FB_OVERLAY_PWR_NOCHG_WAIT && !v.show_batt_w);

    /* SUSP_SETTLED but IBUS still > 100 mA -> stays NOCHG_WAIT (hardware isolation guard) */
    susp_wait.seq = 6;
    susp_wait.flags |= FB_OVERLAY_PWR_FLAG_SUSP_SETTLED;
    susp_wait.ibat_ma = -400;
    susp_wait.ibus_ma = 250;
    fb_overlay_power_eval(&filt, &susp_wait, 1000000ull, 1000000ull, 16000000ull, &v);
    assert(v.mode == FB_OVERLAY_PWR_NOCHG_WAIT && !v.show_batt_w);

    /* Settled battery_only (SUSP_SETTLED + IBUS <= 100 mA + negative IBAT) -> NOCHG with exact -W */
    susp_wait.seq = 7;
    susp_wait.ibus_ma = 12;
    susp_wait.ibat_ma = -810;
    fb_overlay_power_eval(&filt, &susp_wait, 1000000ull, 1000000ull, 17000000ull, &v);
    assert(v.mode == FB_OVERLAY_PWR_NOCHG && v.show_batt_w && v.batt_mw == -3159);

    /* 3. Active charging (real K90 SDP trace point: 3617mV * +1883mA = +6.81W, 4612mV * 2287mA = 10.55W) */
    struct fb_overlay_power_raw chg = make_raw(8,
        FB_OVERLAY_PWR_FLAG_VALID | FB_OVERLAY_PWR_FLAG_EXTERNAL | FB_OVERLAY_PWR_FLAG_CHG_ENABLED |
        FB_OVERLAY_PWR_FLAG_VBUS_VALID | FB_OVERLAY_PWR_FLAG_IBUS_VALID,
        16, 3617, 1883, 4612, 2287, FB_OVERLAY_BAT_STATUS_CHARGING, 2, 1);
    fb_overlay_power_eval(&filt, &chg, 1000000ull, 1000000ull, 22000000ull, &v);
    assert(v.mode == FB_OVERLAY_PWR_CHG && v.show_batt_w && !v.cp_active);
    assert(v.batt_mw == 6811 && v.in_valid && v.in_mw == 10548);

    /* External sample > 15s expires */
    fb_overlay_power_eval(&filt, &chg, 16000000ull, 1000000ull, 22000000ull, &v);
    assert(v.mode == FB_OVERLAY_PWR_UNAVAIL && !v.show_batt_w);

    /* Brief near-zero dip (-20 mA) during active charging stays CHG and clamps to 0 mW */
    chg.seq = 9;
    chg.ibat_ma = -20;
    fb_overlay_power_eval(&filt, &chg, 1000000ull, 1000000ull, 27000000ull, &v);
    assert(v.mode == FB_OVERLAY_PWR_CHG && v.show_batt_w && v.batt_mw == 0 && v.in_valid);

    /* CP active fast charging */
    struct fb_overlay_power_raw cp = make_raw(10,
        FB_OVERLAY_PWR_FLAG_VALID | FB_OVERLAY_PWR_FLAG_EXTERNAL | FB_OVERLAY_PWR_FLAG_CHG_ENABLED |
        FB_OVERLAY_PWR_FLAG_VBUS_VALID | FB_OVERLAY_PWR_FLAG_IBUS_VALID,
        40, 4200, 11500, 11000, 5000, FB_OVERLAY_BAT_STATUS_CHARGING, FB_OVERLAY_CHG_FSM_CP_ACTIVE, 12);
    fb_overlay_power_eval(&filt, &cp, 1000000ull, 1000000ull, 32000000ull, &v);
    assert(v.mode == FB_OVERLAY_PWR_CHG && v.show_batt_w && v.cp_active);
    assert(v.batt_mw == 48300 && v.in_valid && v.in_mw == 55000);

    /* 4. Weak adapter net drain (plugged in, !SUSP_SETTLED, ibat < -50 mA): MUST hide discharge W */
    struct fb_overlay_power_raw low = make_raw(11,
        FB_OVERLAY_PWR_FLAG_VALID | FB_OVERLAY_PWR_FLAG_EXTERNAL | FB_OVERLAY_PWR_FLAG_CHG_ENABLED |
        FB_OVERLAY_PWR_FLAG_VBUS_VALID | FB_OVERLAY_PWR_FLAG_IBUS_VALID,
        16, 3800, -1056, 4871, 241, FB_OVERLAY_BAT_STATUS_CHARGING, 2, 1);
    fb_overlay_power_eval(&filt, &low, 1000000ull, 1000000ull, 37000000ull, &v);
    assert(v.mode == FB_OVERLAY_PWR_LOW && !v.show_batt_w && v.in_valid && v.in_mw == 1174);

    /* 5. FULL on USB: hide discharge W, show IN W */
    struct fb_overlay_power_raw full = make_raw(12,
        FB_OVERLAY_PWR_FLAG_VALID | FB_OVERLAY_PWR_FLAG_EXTERNAL | FB_OVERLAY_PWR_FLAG_VBUS_VALID |
        FB_OVERLAY_PWR_FLAG_IBUS_VALID,
        100, 4450, -15, 5020, 280, FB_OVERLAY_BAT_STATUS_FULL, 2, 10);
    fb_overlay_power_eval(&filt, &full, 1000000ull, 1000000ull, 42000000ull, &v);
    assert(v.mode == FB_OVERLAY_PWR_FULL && !v.show_batt_w && v.in_valid && v.in_mw == 1406);

    /* 6. HOLD (CHG_ENABLE=0 without INPUT_SUSPEND=1): USB still feeds VSYS -> MUST hide discharge W */
    struct fb_overlay_power_raw hold = make_raw(13,
        FB_OVERLAY_PWR_FLAG_VALID | FB_OVERLAY_PWR_FLAG_EXTERNAL | FB_OVERLAY_PWR_FLAG_VBUS_VALID |
        FB_OVERLAY_PWR_FLAG_IBUS_VALID,
        80, 4200, -25, 5000, 320, FB_OVERLAY_BAT_STATUS_NOT_CHG, FB_OVERLAY_CHG_FSM_HOLD, 10);
    fb_overlay_power_eval(&filt, &hold, 1000000ull, 1000000ull, 47000000ull, &v);
    assert(v.mode == FB_OVERLAY_PWR_HOLD && !v.show_batt_w && v.in_valid && v.in_mw == 1600);

    /* 7. Fault without isolation vs fault WITH confirmed isolation */
    struct fb_overlay_power_raw flt_no = make_raw(14,
        FB_OVERLAY_PWR_FLAG_VALID | FB_OVERLAY_PWR_FLAG_EXTERNAL | FB_OVERLAY_PWR_FLAG_FAULT,
        75, 3900, -500, 5000, 300, FB_OVERLAY_BAT_STATUS_NOT_CHG, FB_OVERLAY_CHG_FSM_FAULT, 1);
    fb_overlay_power_eval(&filt, &flt_no, 1000000ull, 1000000ull, 52000000ull, &v);
    assert(v.mode == FB_OVERLAY_PWR_FAULT && !v.show_batt_w);

    struct fb_overlay_power_raw flt_iso = make_raw(15,
        FB_OVERLAY_PWR_FLAG_VALID | FB_OVERLAY_PWR_FLAG_EXTERNAL | FB_OVERLAY_PWR_FLAG_SUSP_REQ |
        FB_OVERLAY_PWR_FLAG_SUSP_SETTLED | FB_OVERLAY_PWR_FLAG_FAULT | FB_OVERLAY_PWR_FLAG_IBUS_VALID,
        75, 3900, -700, 5000, 0, FB_OVERLAY_BAT_STATUS_NOT_CHG, FB_OVERLAY_CHG_FSM_FAULT, 1);
    fb_overlay_power_eval(&filt, &flt_iso, 1000000ull, 1000000ull, 57000000ull, &v);
    assert(v.mode == FB_OVERLAY_PWR_FAULT_ISOL && v.show_batt_w && v.batt_mw == -2730);

    /* Stale bus (> 15s) suppresses in_valid / vbus_valid without dropping valid battery sample */
    fb_overlay_power_eval(&filt, &chg, 1000000ull, 16000000ull, 62000000ull, &v);
    assert(v.mode == FB_OVERLAY_PWR_CHG && v.show_batt_w && !v.in_valid && !v.vbus_valid);
}

static void test_power_smoothing_and_formatting(void) {
    struct fb_overlay_power_filter filt = {};
    struct fb_overlay_power_view v = {};

    /* Smoothing: same seq at 8 Hz stays identical; small delta blends (prev+2*cur)/3; >1.5W snaps */
    struct fb_overlay_power_raw r = make_raw(100, FB_OVERLAY_PWR_FLAG_VALID, 70, 4000, -625,
        0, -1, FB_OVERLAY_BAT_STATUS_DISCHARGING, 0, -1); /* -2500 mW */
    fb_overlay_power_eval(&filt, &r, 100000ull, UINT64_MAX, 100000000ull, &v);
    assert(v.batt_mw == -2500);
    /* Repeated poll with same seq does not re-filter */
    fb_overlay_power_eval(&filt, &r, 225000ull, UINT64_MAX, 100000000ull, &v);
    assert(v.batt_mw == -2500);
    /* Small 300 mW ripple on next sample blends: (-2500 + 2*-2800 - 1) / 3 = -2700 */
    r.seq = 101;
    r.ibat_ma = -700; /* -2800 mW */
    fb_overlay_power_eval(&filt, &r, 100000ull, UINT64_MAX, 105000000ull, &v);
    assert(v.batt_mw == -2700);
    /* Large step (> 1500 mW) snaps immediately on sample 1 */
    r.seq = 102;
    r.ibat_ma = -1500; /* -6000 mW */
    fb_overlay_power_eval(&filt, &r, 100000ull, UINT64_MAX, 110000000ull, &v);
    assert(v.batt_mw == -6000);
    /* Supply generation change snaps even for small delta */
    r.seq = 103;
    r.supply_gen = 2;
    r.ibat_ma = -1400; /* -5600 mW (400 mW delta) */
    fb_overlay_power_eval(&filt, &r, 100000ull, UINT64_MAX, 115000000ull, &v);
    assert(v.batt_mw == -5600);
    /* Gap > 12s snaps even for small delta */
    r.seq = 104;
    r.ibat_ma = -1300; /* -5200 mW */
    fb_overlay_power_eval(&filt, &r, 100000ull, UINT64_MAX, 130000000ull, &v);
    assert(v.batt_mw == -5200);

    /* Watts formatting & no -0.0W/+0.0W flicker */
    char buf[24];
    fb_overlay_format_watts(buf, sizeof(buf), 0, true);
    assert(strcmp(buf, "0.0W") == 0);
    fb_overlay_format_watts(buf, sizeof(buf), -49, false);
    assert(strcmp(buf, "0.0W") == 0);
    fb_overlay_format_watts(buf, sizeof(buf), 49, true);
    assert(strcmp(buf, "0.0W") == 0);
    fb_overlay_format_watts(buf, sizeof(buf), -50, false);
    assert(strcmp(buf, "-0.1W") == 0);
    fb_overlay_format_watts(buf, sizeof(buf), 6811, true);
    assert(strcmp(buf, "+6.8W") == 0);
    fb_overlay_format_watts(buf, sizeof(buf), 99949, true);
    assert(strcmp(buf, "+99.9W") == 0);
    fb_overlay_format_watts(buf, sizeof(buf), 99950, true);
    assert(strcmp(buf, "+100W") == 0);
    fb_overlay_format_watts(buf, sizeof(buf), 120400, false);
    assert(strcmp(buf, "120W") == 0);

    /* Memory detail formatting stays <= 9 chars (108 px) */
    fb_overlay_format_mem(buf, sizeof(buf), 4600, 0);
    assert(strcmp(buf, "4.5G") == 0 && strlen(buf) <= 9);
    fb_overlay_format_mem(buf, sizeof(buf), 4710, 11776);
    assert(strcmp(buf, "4.6/11.5G") == 0 && strlen(buf) <= 9);
    fb_overlay_format_mem(buf, sizeof(buf), 10445, 11776);
    assert(strcmp(buf, "10.2/12G") == 0 && strlen(buf) <= 9);
    fb_overlay_format_mem(buf, sizeof(buf), 10445, 16384);
    assert(strcmp(buf, "10.2/16G") == 0 && strlen(buf) <= 9);

    /* Exhaustive power strip width & glyph bounds across all modes and xm_types */
    char left[16], mid[16], right[24];
    uint32_t lc, mc, rc;
    for (uint8_t mode = 0; mode <= FB_OVERLAY_PWR_FAULT_ISOL; mode++) {
        for (int8_t xt = -1; xt <= 16; xt++) {
            struct fb_overlay_power_view pv = {};
            pv.mode = mode;
            pv.show_batt_w = (mode == FB_OVERLAY_PWR_BAT || mode == FB_OVERLAY_PWR_NOCHG ||
                mode == FB_OVERLAY_PWR_CHG || mode == FB_OVERLAY_PWR_FAULT_ISOL);
            pv.in_valid = (xt % 2 == 0);
            pv.vbus_valid = (xt % 3 != 0);
            pv.cp_active = (mode == FB_OVERLAY_PWR_CHG && xt == 12);
            pv.soc_pct = 100;
            pv.batt_mw = (mode == FB_OVERLAY_PWR_CHG) ? 98500 : -98500;
            pv.in_mw = (xt == 12) ? 100000u : 55200u;
            pv.vbat_mv = 4450;
            pv.ibat_ma = (mode == FB_OVERLAY_PWR_CHG) ? 15000 : -9999;
            pv.vbus_mv = (xt == 12) ? 20000 : 11000;
            pv.xm_type = xt;

            fb_overlay_format_power_strip(&pv, left, sizeof(left), &lc,
                mid, sizeof(mid), &mc, right, sizeof(right), &rc);
            assert(strlen(left) <= 9);   /* 18 + 9*12 = 126 < 136 */
            assert(strlen(mid) <= 6);    /* 136 + 6*12 = 208 < 238 */
            assert(strlen(right) <= 15); /* 238 + 15*12 = 418 <= 422 */
            assert_all_glyphs_present(left);
            assert_all_glyphs_present(mid);
            assert_all_glyphs_present(right);
        }
    }
}

static void test_sleep_eval_and_format(void) {
    struct fb_overlay_sleep_view sv = {};
    char buf[24];
    uint32_t rgb = 0;

    /* NULL / bad size / unsupported (e.g. QEMU) -> SLP -- */
    fb_overlay_sleep_eval(NULL, &sv);
    assert(!sv.supported && !sv.valid);
    fb_overlay_format_sleep_tag(&sv, buf, sizeof(buf), &rgb);
    assert(strcmp(buf, "SLP --") == 0 && rgb == 0x8da0b5);

    struct fb_overlay_sleep_raw raw = {};
    raw.size = 28;
    raw.flags = FB_OVERLAY_SLP_FLAG_SUPPORTED | FB_OVERLAY_SLP_FLAG_LAST_VALID;
    fb_overlay_sleep_eval(&raw, &sv);
    assert(!sv.supported && !sv.valid);

    raw.size = sizeof(raw);
    raw.flags = 0;
    fb_overlay_sleep_eval(&raw, &sv);
    assert(!sv.supported && !sv.valid);

    /* Supported before first dark session or with short <3000 ms dark session */
    raw.flags = FB_OVERLAY_SLP_FLAG_SUPPORTED;
    fb_overlay_sleep_eval(&raw, &sv);
    assert(sv.supported && !sv.valid);
    fb_overlay_format_sleep_tag(&sv, buf, sizeof(buf), &rgb);
    assert(strcmp(buf, "SLP --") == 0);

    raw.flags = FB_OVERLAY_SLP_FLAG_SUPPORTED | FB_OVERLAY_SLP_FLAG_LAST_VALID | FB_OVERLAY_SLP_FLAG_SS3;
    raw.sessions = 1;
    raw.last_dark_ms = 2999;
    raw.last_slept_ms = 2500;
    fb_overlay_sleep_eval(&raw, &sv);
    assert(sv.supported && !sv.valid);

    /* Qualifying AOSD 92% 12M -> green */
    raw.flags = FB_OVERLAY_SLP_FLAG_SUPPORTED | FB_OVERLAY_SLP_FLAG_LAST_VALID | FB_OVERLAY_SLP_FLAG_AOSD;
    raw.sessions = 3;
    raw.last_dark_ms = 720000;
    raw.last_slept_ms = 662400;
    raw.last_aosd_entries = 14;
    raw.total_slept_ms = 1800000;
    fb_overlay_sleep_eval(&raw, &sv);
    assert(sv.supported && sv.valid && sv.source == FB_OVERLAY_SLP_SRC_AOSD && sv.pct == 92);
    fb_overlay_format_sleep_tag(&sv, buf, sizeof(buf), &rgb);
    assert(strcmp(buf, "AOSD 92% 12M") == 0 && rgb == 0x76e39b);
    assert(strlen(buf) <= 15);
    assert_all_glyphs_present(buf);

    /* Qualifying SS3 55% 45S -> amber */
    raw.flags = FB_OVERLAY_SLP_FLAG_SUPPORTED | FB_OVERLAY_SLP_FLAG_LAST_VALID | FB_OVERLAY_SLP_FLAG_SS3;
    raw.last_dark_ms = 45000;
    raw.last_slept_ms = 24750;
    fb_overlay_sleep_eval(&raw, &sv);
    assert(sv.valid && sv.source == FB_OVERLAY_SLP_SRC_SS3 && sv.pct == 55);
    fb_overlay_format_sleep_tag(&sv, buf, sizeof(buf), &rgb);
    assert(strcmp(buf, "SS3 55% 45S") == 0 && rgb == 0xffc95c);
    assert_all_glyphs_present(buf);

    /* 0% sleep regression -> coral-red SLP 0% 5M */
    raw.flags = FB_OVERLAY_SLP_FLAG_SUPPORTED | FB_OVERLAY_SLP_FLAG_LAST_VALID;
    raw.last_dark_ms = 300000;
    raw.last_slept_ms = 0;
    fb_overlay_sleep_eval(&raw, &sv);
    assert(sv.valid && sv.source == FB_OVERLAY_SLP_SRC_NONE && sv.pct == 0);
    fb_overlay_format_sleep_tag(&sv, buf, sizeof(buf), &rgb);
    assert(strcmp(buf, "SLP 0% 5M") == 0 && rgb == 0xff6b5f);
    assert_all_glyphs_present(buf);

    /* Clamping slept > dark and huge duration -> AOSD 100% 99H (<= 13 chars, fits 184 px) */
    raw.flags = FB_OVERLAY_SLP_FLAG_SUPPORTED | FB_OVERLAY_SLP_FLAG_LAST_VALID | FB_OVERLAY_SLP_FLAG_AOSD;
    raw.last_dark_ms = 500000000u;
    raw.last_slept_ms = 600000000u;
    fb_overlay_sleep_eval(&raw, &sv);
    assert(sv.valid && sv.pct == 100 && sv.last_slept_ms == raw.last_dark_ms);
    fb_overlay_format_sleep_tag(&sv, buf, sizeof(buf), &rgb);
    assert(strcmp(buf, "AOSD 100% 99H") == 0 && strlen(buf) <= 15 && rgb == 0x76e39b);
    assert_all_glyphs_present(buf);
}

static void fill_input(struct fb_overlay_render_input *input, uint32_t chart_fps) {
    memset(input, 0, sizeof(*input));
    input->fps_x100 = chart_fps;
    input->refresh_hz = 120;
    input->p95_us = 6500;
    input->p99_us = 7100;
    input->jank_1s = 0;
    input->ca_us = 2800;
    input->fb_us = 1500;
    input->budget_us = 8333;
    input->cpu_pct = 42;
    input->gpu_pct = 68;
    input->mem_pct = 71;
    input->cpu0_mhz = 3500;
    input->cpu1_mhz = 4300;
    input->gpu_mhz = 680;
    input->mem_used_mb = 4710;
    input->mem_total_mb = 11776;
    input->cpu_c = 58;
    input->gpu_c = 52;
    input->battery_c = 35;
    input->cpu_cap_mask = 0;
    input->cpu1_parked = false;
    input->power.mode = FB_OVERLAY_PWR_CHG;
    input->power.show_batt_w = true;
    input->power.in_valid = true;
    input->power.vbus_valid = true;
    input->power.soc_pct = 55;
    input->power.batt_mw = 14200;
    input->power.in_mw = 18000;
    input->power.vbat_mv = 4050;
    input->power.ibat_ma = 3500;
    input->power.vbus_mv = 9000;
    input->power.xm_type = 10;
    input->sleep.supported = true;
    input->sleep.valid = true;
    input->sleep.source = FB_OVERLAY_SLP_SRC_AOSD;
    input->sleep.pct = 92;
    input->sleep.last_dark_ms = 720000;
    input->sleep.last_slept_ms = 662400;
    input->sleep.sessions = 2;
    input->chart_count = FB_OVERLAY_RENDER_FRAMES;
    for (uint32_t i = 0; i < FB_OVERLAY_RENDER_FRAMES; i++) {
        input->chart_fps_x100[i] = chart_fps;
    }
}

static unsigned count_where_stride(const uint32_t *pixels, uint32_t stride,
    int x0, int y0, int x1, int y1, bool bright_green, bool bright_red, bool bright_cyan, bool opaque) {
    unsigned count = 0;
    for (int y = y0; y < y1; y++) {
        for (int x = x0; x < x1; x++) {
            uint32_t px = pixels[(uint32_t)y * stride + (uint32_t)x];
            uint32_t r = channel(px, 16), g = channel(px, 8), b = channel(px, 0), a = channel(px, 24);
            count += (!bright_green || (g > r + 20 && g > 50)) &&
                (!bright_red || (r > g + 20 && r > 50)) &&
                (!bright_cyan || (b > r + 40 && g > r + 20 && b > 80)) &&
                (!opaque || a == 255);
        }
    }
    return count;
}

static unsigned count_where(const uint32_t *pixels, int x0, int y0, int x1, int y1,
    bool bright_green, bool bright_red, bool opaque) {
    return count_where_stride(pixels, FB_OVERLAY_RENDER_WIDTH, x0, y0, x1, y1,
        bright_green, bright_red, false, opaque);
}

static void test_render(void) {
    uint32_t *pixels = new uint32_t[FB_OVERLAY_RENDER_WIDTH * FB_OVERLAY_RENDER_HEIGHT];
    struct fb_overlay_render_input input;

    fill_input(&input, 12000);
    fb_overlay_render_mode(pixels, FB_OVERLAY_RENDER_WIDTH, FB_OVERLAY_RENDER_HEIGHT,
        FB_OVERLAY_MODE_FULL, &input);
    assert(channel(pixels[0], 24) == 0);
    assert(channel(pixels[75 * FB_OVERLAY_RENDER_WIDTH + 220], 24) > 100);
    assert(count_where(pixels, 18, 25, 135, 64, false, false, true) > 80);
    /* Top-right AOSD 92% 12M renders green pixels at y=9..23 */
    assert(count_where(pixels, 238, 9, 410, 23, true, false, false) > 40);
    /* Chart at y=26..59 renders green 120 fps bars */
    unsigned green_120 = count_where(pixels, 244, 28, 416, 57, true, false, false);
    assert(green_120 > 80);
    /* No J<n> badge when jank_1s == 0 */
    assert(count_where(pixels, 192, 9, 232, 23, false, true, false) == 0);
    /* Charging power strip renders green "+14.2W" in middle column and pixels in left/right columns */
    assert(count_where(pixels, 18, 152, 126, 166, true, false, false) > 30);
    assert(count_where(pixels, 136, 152, 220, 166, true, false, false) > 30);

    /* Thermal cap, J5 coral-red jank badge ('J' glyph visible), SLP 0% red alert, and heavy draw */
    input.p99_us = 19500;
    input.jank_1s = 5;
    input.sleep.source = FB_OVERLAY_SLP_SRC_NONE;
    input.sleep.pct = 0;
    input.cpu_cap_mask = 1u;
    input.cpu_c = 92;
    input.battery_c = 43;
    input.cpu1_parked = true;
    input.power.mode = FB_OVERLAY_PWR_BAT;
    input.power.batt_mw = -6800; /* > 5.5W heavy draw -> coral-red */
    input.power.ibat_ma = -1750;
    input.power.vbat_mv = 3880;
    fb_overlay_render(pixels, FB_OVERLAY_RENDER_WIDTH, FB_OVERLAY_RENDER_HEIGHT, &input);
    /* 'J' glyph specifically renders red pixels inside [192..204, 9..23] */
    assert(count_where(pixels, 192, 9, 204, 23, false, true, false) > 10);
    /* 'SLP 0% 12M' renders red pixels at top-right */
    assert(count_where(pixels, 238, 9, 360, 23, false, true, false) > 40);
    assert(count_where(pixels, 238, 65, 320, 79, false, true, false) > 40);
    assert(count_where(pixels, 136, 152, 220, 166, false, true, false) > 30);

    fill_input(&input, 6000);
    fb_overlay_render(pixels, FB_OVERLAY_RENDER_WIDTH, FB_OVERLAY_RENDER_HEIGHT, &input);
    unsigned yellow_60 = count_where(pixels, 244, 28, 416, 57, false, false, false);
    assert(yellow_60 > 0);

    fill_input(&input, 3000);
    fb_overlay_render(pixels, FB_OVERLAY_RENDER_WIDTH, FB_OVERLAY_RENDER_HEIGHT, &input);
    unsigned red_30 = count_where(pixels, 244, 28, 416, 57, false, true, false);
    assert(red_30 > 80);
    assert(red_30 * 2 < green_120);

    memset(&input, 0, sizeof(input));
    fb_overlay_render(pixels, FB_OVERLAY_RENDER_WIDTH, FB_OVERLAY_RENDER_HEIGHT, &input);

    fb_overlay_render(pixels, FB_OVERLAY_RENDER_WIDTH - 1, FB_OVERLAY_RENDER_HEIGHT, &input);
    delete[] pixels;
}

static void test_usage(void) {
    fb_overlay_render_input in = {};
    fb_usage_text t;
    in.usage = {-1, -1, 0, 0, 0, 0, 0};
    fb_usage_format(&t, &in.usage);
    assert(!strcmp(t.soh, "--") && !strcmp(t.cycles, "--"));
    assert(!strcmp(t.mah, "--") && !strcmp(t.mwh, "--") && !strcmp(t.sampled, "--"));
    assert(!strcmp(t.on, "--") && !strcmp(t.known, "--"));
    in.usage = {0, 0, 0, 0, 1500, 0, 60000};
    fb_usage_format(&t, &in.usage);
    assert(!strcmp(t.soh, "0%") && !strcmp(t.cycles, "0") && !strcmp(t.mah, "0"));
    assert(!strcmp(t.on, "00:00:00") && !strcmp(t.known, "00:01:00"));
    assert(!strcmp(t.sampled, "00:00:01"));
    in.usage = {100, 65535, 786432000u, 3932160000u, 86400000, 86399999, 86400000};
    fb_usage_format(&t, &in.usage);
    assert(!strcmp(t.soh, "100%") && !strcmp(t.cycles, "65535"));
    assert(!strcmp(t.mah, "786432") && !strcmp(t.mwh, "3932160"));
    assert(!strcmp(t.on, "23:59:59") && !strcmp(t.known, "24:00:00"));
    assert(!strcmp(t.sampled, "24:00:00"));
    for (const char *p = "SOHCYCLESONREQUESTOFMAHOUTMWHOUTSAMPLED0123456789:%-"; *p; p++)
        assert(fb_overlay_glyph(*p) != nullptr);
    const size_t n = FB_OVERLAY_WIDTH * FB_OVERLAY_HEIGHT;
    uint32_t *px = new uint32_t[n + 2]();
    px[0] = px[n+1] = 0xdeadbeef;
    fb_overlay_render_mode(px + 1, FB_OVERLAY_WIDTH, FB_OVERLAY_HEIGHT, FB_OVERLAY_MODE_USAGE, &in);
    assert(px[0] == 0xdeadbeef && px[n+1] == px[0]);
    assert(count_where(px + 1, 18, 38, 126, 68, true, false, true) > 200);
    assert(count_where(px + 1, 276, 35, 420, 57, false, false, true) > 200);
    assert(count_where(px + 1, 137, 116, 268, 140, false, false, true) > 200);
    delete[] px;
    in.usage = {101, 65536, 1499, 2500, 2000, 10, 9};
    fb_usage_format(&t, &in.usage);
    assert(!strcmp(t.soh, "--") && !strcmp(t.cycles, "--") && !strcmp(t.on, "--"));
    assert(!strcmp(t.mah, "1") && !strcmp(t.mwh, "3"));
}

static void test_compact_render_and_bounds(void) {
    /* Exhaustive compact middle string width, non-overlap against worst-case right temps, and glyph check */
    char mid[24];
    uint32_t mid_rgb = 0;
    const int32_t worst_right_x = 426 - 11 * 12; /* "100/100/45C" or "CAP 100/45C" = 11 chars -> x=294 */

    for (uint8_t mode = 0; mode <= FB_OVERLAY_PWR_FAULT_ISOL; mode++) {
        for (int8_t xt = -1; xt <= 16; xt++) {
            for (int cp_flag = 0; cp_flag <= 1; cp_flag++) {
                struct fb_overlay_power_view pv = {};
                pv.mode = mode;
                pv.show_batt_w = (mode == FB_OVERLAY_PWR_BAT || mode == FB_OVERLAY_PWR_NOCHG ||
                    mode == FB_OVERLAY_PWR_CHG || mode == FB_OVERLAY_PWR_FAULT_ISOL);
                pv.in_valid = (xt % 2 == 0);
                pv.vbus_valid = (xt % 3 != 0);
                pv.cp_active = (mode == FB_OVERLAY_PWR_CHG && cp_flag != 0);
                pv.soc_pct = 100;
                pv.batt_mw = (mode == FB_OVERLAY_PWR_CHG) ? 99900 : -99900;
                pv.in_mw = (xt == 12) ? 120000u : 99900u;
                pv.vbat_mv = 4450;
                pv.ibat_ma = (mode == FB_OVERLAY_PWR_CHG) ? 15000 : -9999;
                pv.vbus_mv = 20000;
                pv.xm_type = xt;

                fb_overlay_format_compact_power(&pv, mid, sizeof(mid), &mid_rgb);
                assert(strlen(mid) <= 17);
                assert(72 + (int32_t)(strlen(mid) * 12u) + 12 <= worst_right_x);
                assert_all_glyphs_present(mid);
            }
        }
    }

    /* Render 440x36 compact pill and verify pixel colors across key states */
    uint32_t *pill = new uint32_t[FB_OVERLAY_RENDER_WIDTH * FB_OVERLAY_RENDER_COMPACT_HEIGHT];
    struct fb_overlay_render_input input;

    /* 1. Active charging + 120F clean -> green 120F, green +14.2/18.0W 55%, translucent pill body */
    fill_input(&input, 12000);
    fb_overlay_render_mode(pill, FB_OVERLAY_RENDER_WIDTH, FB_OVERLAY_RENDER_COMPACT_HEIGHT,
        FB_OVERLAY_MODE_COMPACT, &input);
    assert(channel(pill[0], 24) == 0);
    assert(channel(pill[18 * FB_OVERLAY_RENDER_WIDTH + 220], 24) > 100);
    assert(count_where_stride(pill, FB_OVERLAY_RENDER_WIDTH, 14, 11, 64, 25, true, false, false, false) > 30);
    assert(count_where_stride(pill, FB_OVERLAY_RENDER_WIDTH, 72, 11, 270, 25, true, false, false, false) > 80);

    /* 2. NOCG settled + jank_1s=4 + thermal CAP -> red 120F, cyan NC -2.8W 82%, red CAP 92/43C */
    input.jank_1s = 4;
    input.cpu_cap_mask = 1u;
    input.cpu_c = 92;
    input.battery_c = 43;
    input.power.mode = FB_OVERLAY_PWR_NOCHG;
    input.power.show_batt_w = true;
    input.power.batt_mw = -2800;
    input.power.soc_pct = 82;
    fb_overlay_render_compact(pill, FB_OVERLAY_RENDER_WIDTH, FB_OVERLAY_RENDER_COMPACT_HEIGHT, &input);
    assert(count_where_stride(pill, FB_OVERLAY_RENDER_WIDTH, 14, 11, 64, 25, false, true, false, false) > 30);
    assert(count_where_stride(pill, FB_OVERLAY_RENDER_WIDTH, 72, 11, 230, 25, false, false, true, false) > 60);
    assert(count_where_stride(pill, FB_OVERLAY_RENDER_WIDTH, 300, 11, 426, 25, false, true, false, false) > 50);

    /* 3. CP active -> cyan CP +48/55W 40% */
    input.jank_1s = 0;
    input.cpu_cap_mask = 0;
    input.cpu_c = 50;
    input.battery_c = 36;
    input.power.mode = FB_OVERLAY_PWR_CHG;
    input.power.cp_active = true;
    input.power.batt_mw = 48300;
    input.power.in_valid = true;
    input.power.in_mw = 55000;
    input.power.soc_pct = 40;
    fb_overlay_render_compact(pill, FB_OVERLAY_RENDER_WIDTH, FB_OVERLAY_RENDER_COMPACT_HEIGHT, &input);
    assert(count_where_stride(pill, FB_OVERLAY_RENDER_WIDTH, 72, 11, 250, 25, false, false, true, false) > 60);

    /* Wrong dimensions safely no-op */
    fb_overlay_render_compact(pill, FB_OVERLAY_RENDER_WIDTH, FB_OVERLAY_RENDER_HEIGHT, &input);
    delete[] pill;
}

static void test_overlay_items(void) {
    fb_overlay_render_input in;
    fill_input(&in, 12000);
    for (uint32_t mode = 1; mode <= 2; mode++) {
        for (uint32_t mask = 1; mask <= 255; mask++) {
            in.items = mask;
            auto layout = fb_overlay_layout_for(1156, 2510, 152, FB_OVERLAY_ORIENTATION_PORTRAIT, mode, mask);
            uint32_t w = layout.width, h = layout.height;
            assert(w && w <= 440 && h && h <= (mode == 1 ? 180u : 80u));
            assert(layout.x0 + w == 1156 - 24);
            for (uint32_t rotation = 3; rotation <= 4; rotation++) {
                auto rotated = fb_overlay_layout_for(1156, 2510, 152, rotation, mode, mask);
                assert(rotated.width == h && rotated.height == w);
                assert(rotated.x0 + h <= 1156 && rotated.y0 + w <= 2510);
            }
            uint32_t *base = new uint32_t[w * h];
            uint32_t *modified = new uint32_t[w * h];
            fb_overlay_render_mode(base, w, h, mode, &in);
            assert(base[0] == 0 && channel(base[w * (h / 2) + w / 2], 24) > 100);
            for (unsigned bit = 0; bit < 8; bit++) {
                fb_overlay_render_input alt = in;
                switch (bit) {
                case 0: alt.fps_x100 = 5000; alt.chart_count = 0; break;
                case 1: alt.jank_1s = 4; alt.p99_us = 19500; alt.ca_us = 8200; alt.fb_us = 2200; break;
                case 2: alt.cpu_pct = 100; alt.cpu1_parked = true; break;
                case 3: alt.gpu_pct = 100; alt.gpu_mhz = 1100; break;
                case 4: alt.mem_pct = 100; alt.mem_used_mb = 11776; break;
                case 5: alt.cpu_c = 98; alt.battery_c = 42; alt.cpu_cap_mask = 1; break;
                case 6: alt.power.batt_mw = 30200; alt.power.in_mw = 56000; alt.sleep.pct = 75; break;
                case 7: alt.power.soc_pct = 100; alt.power.cp_active = true; alt.power.xm_type = 12; break;
                }
                fb_overlay_render_mode(modified, w, h, mode, &alt);
                bool changed = memcmp(base, modified, w * h * sizeof(*base)) != 0;
                assert(changed == ((mask & (1u << bit)) != 0));
            }
            delete[] base;
            delete[] modified;
        }
    }
}

int main(void) {
    test_usage();
    test_frame_stats();
    test_frame_window_and_pauses();
    test_opaque_blend();
    test_mirror_clipping();
    test_layout_rotation();
    test_power_policy_and_gating();
    test_power_smoothing_and_formatting();
    test_sleep_eval_and_format();
    test_render();
    test_compact_render_and_bounds();
    test_overlay_items();
    puts("MiniFramebufferOverlay host test: frame stats/P99/jank, sleep residency, mirror, rotation, power policy, full, compact and usage renderers passed");
    return 0;
}
'''


def main():
    with tempfile.TemporaryDirectory(prefix="fb-overlay-test-") as tmp:
        src = os.path.join(tmp, "overlay.cpp")
        exe = os.path.join(tmp, "overlay.exe" if os.name == "nt" else "overlay")
        with open(src, "w", encoding="utf-8") as f:
            f.write(HARNESS)
        cmd = [
            *shlex.split(os.environ.get("CXX", "g++" if os.name == "nt" else "clang++")),
            "-std=c++17", "-O1", "-g",
            "-Wall", "-Wextra", "-Werror",
            *([] if os.name == "nt" else ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"]),
            "-fno-omit-frame-pointer",
            f"-I{KERNEL_DIR}", src, "-o", exe,
        ]
        subprocess.run(cmd, check=True)
        res = subprocess.run([exe], capture_output=True, text=True)
        if res.returncode != 0:
            sys.stderr.write(res.stdout + res.stderr)
            return 1
        print(res.stdout.strip())
    print("PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
