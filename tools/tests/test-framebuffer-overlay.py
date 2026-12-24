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
    uint32_t fps = 1, p95 = 1, ca = 1, fb = 1;

    fb_overlay_work_summary(&ring, t, 120, &fps, &p95, &ca, &fb);
    assert(fps == 0 && p95 == 0 && ca == 0 && fb == 0);

    /* 10 Hz clock-second partial tick (large_area=false, 2.0 ms work) must report 120 FPS, never 10 FPS */
    for (unsigned i = 0; i < 10; i++) {
        t += 100000;
        fb_overlay_work_record(&ring, 1200, 800, 8333, false, t);
    }
    fb_overlay_work_summary(&ring, t, 120, &fps, &p95, &ca, &fb);
    assert(fps == 12000 && p95 == 2000 && ca == 1200 && fb == 800);

    /* Static screen > 2 s retains 120 FPS instead of dropping to 0 */
    fb_overlay_work_summary(&ring, t + 2000000, 120, &fps, &p95, &ca, &fb);
    assert(fps == 12000 && p95 == 2000 && ca == 1200 && fb == 800);
}

static void test_frame_window_and_pauses(void) {
    struct fb_overlay_work_ring ring = {};
    uint64_t t = 2000000ull;
    uint32_t fps = 0, p95 = 0, ca = 0, fb = 0;

    /* 9 fast 3.0 ms frames + 1 slow 25.0 ms hitch: per-frame floor prevents average from masking the hitch */
    for (unsigned i = 0; i < 9; i++) {
        t += 8333;
        fb_overlay_work_record(&ring, 2000, 1000, 8333, true, t);
    }
    t += 25000;
    fb_overlay_work_record(&ring, 19000, 6000, 8333, true, t);
    fb_overlay_work_summary(&ring, t, 120, &fps, &p95, &ca, &fb);
    assert(fps >= 9950 && fps <= 10050);
    assert(p95 == 25000);

    /* Continuous 30 FPS full-screen game (large_area=true, 33.3 ms gap, light 5 ms compositor work) -> 30 FPS */
    memset(&ring, 0, sizeof(ring));
    t = 5000000ull;
    for (unsigned i = 0; i < 18; i++) {
        t += 33333;
        fb_overlay_work_record(&ring, 3000, 2000, 8333, true, t);
    }
    fb_overlay_work_summary(&ring, t, 120, &fps, &p95, &ca, &fb);
    assert(fps >= 2980 && fps <= 3020);
    assert(p95 == 5000);

    /* Continuous 60 FPS full-screen game -> 60 FPS */
    memset(&ring, 0, sizeof(ring));
    t = 8000000ull;
    for (unsigned i = 0; i < 32; i++) {
        t += 16667;
        fb_overlay_work_record(&ring, 3000, 2000, 8333, true, t);
    }
    fb_overlay_work_summary(&ring, t, 120, &fps, &p95, &ca, &fb);
    assert(fps >= 5980 && fps <= 6020);

    /* Single full-screen tap after > 250 ms idle pause does not pull down FPS */
    t += 500000;
    fb_overlay_work_record(&ring, 2500, 1500, 8333, true, t);
    fb_overlay_work_summary(&ring, t, 120, &fps, &p95, &ca, &fb);
    assert(fps == 12000);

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
        FB_OVERLAY_ORIENTATION_PORTRAIT);
    struct fb_overlay_layout right = fb_overlay_layout_for(1156, 2510, 152,
        FB_OVERLAY_ORIENTATION_LANDSCAPE_RIGHT);
    struct fb_overlay_layout left = fb_overlay_layout_for(1156, 2510, 152,
        FB_OVERLAY_ORIENTATION_LANDSCAPE_LEFT);
    uint32_t sx = 0, sy = 0;

    assert(portrait.x0 == 692 && portrait.y0 == 166);
    assert(portrait.width == 440 && portrait.height == 150);
    assert(portrait.rotation == FB_OVERLAY_ROTATE_NONE);
    assert(right.x0 == 982 && right.y0 == 2046);
    assert(right.width == 150 && right.height == 440);
    assert(right.rotation == FB_OVERLAY_ROTATE_CW);
    assert(left.x0 == 24 && left.y0 == 24);
    assert(left.width == 150 && left.height == 440);
    assert(left.rotation == FB_OVERLAY_ROTATE_CCW);
    assert(!fb_overlay_layout_same(&portrait, &right));

    fb_overlay_source_coords(FB_OVERLAY_ROTATE_CCW, 0, 0, &sx, &sy);
    assert(sx == 439 && sy == 0);
    fb_overlay_source_coords(FB_OVERLAY_ROTATE_CCW, 0, 439, &sx, &sy);
    assert(sx == 0 && sy == 0);
    fb_overlay_source_coords(FB_OVERLAY_ROTATE_CW, 0, 0, &sx, &sy);
    assert(sx == 0 && sy == 149);
    fb_overlay_source_coords(FB_OVERLAY_ROTATE_CW, 149, 439, &sx, &sy);
    assert(sx == 439 && sy == 0);
}

static void fill_input(struct fb_overlay_render_input *input, uint32_t chart_fps) {
    memset(input, 0, sizeof(*input));
    input->fps_x100 = chart_fps;
    input->refresh_hz = 120;
    input->p95_us = 6500;
    input->ca_us = 2800;
    input->fb_us = 1500;
    input->budget_us = 8333;
    input->cpu_pct = 42;
    input->gpu_pct = 68;
    input->mem_pct = 71;
    input->cpu0_mhz = 3500;
    input->cpu1_mhz = 4300;
    input->gpu_mhz = 680;
    input->mem_used_mb = 9300;
    input->cpu_c = 58;
    input->gpu_c = 52;
    input->battery_c = 35;
    input->chart_count = FB_OVERLAY_RENDER_FRAMES;
    for (uint32_t i = 0; i < FB_OVERLAY_RENDER_FRAMES; i++) {
        input->chart_fps_x100[i] = chart_fps;
    }
}

static unsigned count_where(const uint32_t *pixels, int x0, int y0, int x1, int y1,
    bool bright_green, bool bright_red, bool opaque) {
    unsigned count = 0;
    for (int y = y0; y < y1; y++) {
        for (int x = x0; x < x1; x++) {
            uint32_t px = pixels[y * FB_OVERLAY_RENDER_WIDTH + x];
            uint32_t r = channel(px, 16), g = channel(px, 8), a = channel(px, 24);
            count += (!bright_green || (g > r + 20 && g > 50)) &&
                (!bright_red || (r > g + 20 && r > 50)) && (!opaque || a == 255);
        }
    }
    return count;
}

static void test_render(void) {
    uint32_t *pixels = new uint32_t[FB_OVERLAY_RENDER_WIDTH * FB_OVERLAY_RENDER_HEIGHT];
    struct fb_overlay_render_input input;

    fill_input(&input, 12000);
    fb_overlay_render(pixels, FB_OVERLAY_RENDER_WIDTH, FB_OVERLAY_RENDER_HEIGHT, &input);
    assert(channel(pixels[0], 24) == 0);
    assert(channel(pixels[75 * FB_OVERLAY_RENDER_WIDTH + 220], 24) > 100);
    assert(count_where(pixels, 18, 25, 135, 64, false, false, true) > 80);
    unsigned green_120 = count_where(pixels, 244, 16, 416, 56, true, false, false);
    assert(green_120 > 120);

    fill_input(&input, 6000);
    fb_overlay_render(pixels, FB_OVERLAY_RENDER_WIDTH, FB_OVERLAY_RENDER_HEIGHT, &input);
    unsigned yellow_60 = count_where(pixels, 244, 16, 416, 56, false, false, false);
    assert(yellow_60 > 0);

    fill_input(&input, 3000);
    fb_overlay_render(pixels, FB_OVERLAY_RENDER_WIDTH, FB_OVERLAY_RENDER_HEIGHT, &input);
    unsigned red_30 = count_where(pixels, 244, 16, 416, 56, false, true, false);
    assert(red_30 > 120);
    assert(red_30 * 2 < green_120);

    memset(&input, 0, sizeof(input));
    fb_overlay_render(pixels, FB_OVERLAY_RENDER_WIDTH, FB_OVERLAY_RENDER_HEIGHT, &input);

    fb_overlay_render(pixels, FB_OVERLAY_RENDER_WIDTH - 1, FB_OVERLAY_RENDER_HEIGHT, &input);
    delete[] pixels;
}

static void test_usage(void) {
    fb_overlay_render_input in = {};
    fb_usage_text t;
    in.power_page = true;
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
    fb_overlay_render(px + 1, FB_OVERLAY_WIDTH, FB_OVERLAY_HEIGHT, &in);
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

int main(void) {
    test_usage();
    test_frame_stats();
    test_frame_window_and_pauses();
    test_opaque_blend();
    test_mirror_clipping();
    test_layout_rotation();
    test_render();
    puts("MiniFramebufferOverlay host test: power page, frame statistics, mirror clipping, rotation and renderer passed");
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
