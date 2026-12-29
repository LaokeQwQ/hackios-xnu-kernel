#!/usr/bin/env python3
"""Compare cached and scalar video + UI sampler outputs and report host costs."""
from pathlib import Path
import os
import shlex
import subprocess
import tempfile


FB = Path(__file__).resolve().parents[2] / "xnu/files/iokit/Kernel"

TEST = r"""
#include <algorithm>
#include <cassert>
#include <chrono>
#include <cstdio>
#include <vector>
#define MINI_FB_YUV_HOST_TEST
#include "MiniFramebufferYuv.inc"

using std::vector;
static uint32_t seed = 311;
static uint32_t rnd() { return seed = 1664525u * seed + 1013904223u; }

struct Output {
    vector<uint32_t> panel, mirror;
    Output(unsigned w, unsigned h) : panel((w + 3) * h, 0x8fe1a075), mirror(17 * 19, 0xabcdef12) {}
    void check(const Output &b) const { assert(panel == b.panel && mirror == b.mirror); }
};

struct Scene {
    unsigned w, h, pitch, uiW, uiH;
    vector<uint8_t> y, uv;
    vector<uint32_t> ui, columns;
    fb_yuv420_plane_view plane;
    Scene(unsigned dw, unsigned dh, unsigned sw, unsigned sh, bool p010, unsigned uw, unsigned uh)
        : w(dw), h(dh), pitch((w + 3) * 4), uiW(uw), uiH(uh),
          y((sw * (1 + p010) + 7) * sh), uv((sw * (1 + p010) + 11) * (sh / 2)),
          ui((uw + 1) * uh), columns(w, 0xffffffffu),
          plane{y.data(), uv.data(), sw, sh, sw * (1 + p010) + 7, sw / 2, sh / 2,
                sw * (1 + p010) + 11, false, 1, p010} {
        for (auto &p : y) p = rnd() >> 24;
        for (auto &p : uv) p = rnd() >> 24;
        for (unsigned row = 0; row < uiH; ++row) {
            for (unsigned x = 0; x < uiW; ++x) {
                unsigned value = row < uiH / 8 ? rnd() | 0xff000000u :
                    (row < uiH / 6 ? (rnd() & 0x7f7f7fu) | 0x80000000u : 0);
                ui[row * (uiW + 1) + x] = value;
            }
        }
    }

    // Pass NULL for the original scalar divide-at-every-pixel route.
    void render(Output &out, uint32_t *map, int left, int top, int right, int bottom,
                unsigned crop = 0, bool l10r = false) {
        auto *dst = reinterpret_cast<uint8_t *>(out.panel.data());
        fb_pixel_mirror mirror{out.mirror.data(), 3, 7, 17, 19};
        assert(fbDrawYuv420RectMirror(dst, w, h, pitch, &plane, crop, crop,
            plane.yW - crop, plane.yH - crop, left, top, right, bottom, &mirror, nullptr));
        assert(fbCompositeOverRectMirror(dst, w, h, pitch, reinterpret_cast<uint8_t *>(ui.data()),
            uiW, uiH, (uiW + 1) * 4, l10r ? FOURCC('l','1','0','r') : FOURCC('B','G','R','A'),
            0, 0, uiW, uiH, 0, 0, w, h, &mirror, map));
    }
};

static void parity() {
    for (unsigned n = 0; n < 192; ++n) {
        Scene s(49 + rnd() % 73, 45 + rnd() % 47, 43 + rnd() % 89, 47 + rnd() % 54,
                n & 1, 40 + rnd() % 72, 40 + rnd() % 89);
        s.plane.fullRange = n & 2;
        s.plane.matrix = (n % 3 == 0 ? 1 : (n % 3 == 1 ? 6 : 9));
        Output scalar(s.w, s.h), cached = scalar;
        int x = (int)(rnd() % 32) - 17, y = (int)(rnd() % 37) - 20;
        int r = (int)s.w + (int)(rnd() % 27) - 14, b = (int)s.h + (int)(rnd() % 28) - 17;
        s.render(scalar, nullptr, x, y, r, b, n % 5, n & 4);
        s.render(cached, s.columns.data(), x, y, r, b, n % 5, n & 4);
        scalar.check(cached); // includes row padding and HUD mirror
        for (unsigned i = 0; i < s.w; ++i) assert(s.columns[i] == i * s.uiW / s.w);
    }
    puts("PASS: 192 clipped/cropped NV12/P010 + BGRA/L10R pairs identical, including HUD and padding");
}

static void benchmark() {
    Scene s(1156, 2510, 1080, 1920, false, 1206, 2622);
    Output scalar(s.w, s.h), cached = scalar;
    auto measure = [&](Output &out, uint32_t *map) {
        using Clock = std::chrono::steady_clock;
        auto begin = Clock::now();
        s.render(out, map, 0, 0, s.w, s.h);
        return std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
    };
    vector<double> before, after;
    for (unsigned i = 0; i < 10; ++i) {
        s.y[i * 1024] ^= 0x80; // never reuse pixel values as a frame cache
        if (i & 1) after.push_back(measure(cached, s.columns.data()));
        before.push_back(measure(scalar, nullptr));
        if (!(i & 1)) after.push_back(measure(cached, s.columns.data()));
        scalar.check(cached);
    }
    std::sort(before.begin(), before.end());
    std::sort(after.begin(), after.end());
    printf("host 1156x2510 video+UI: horizontal divisions %u -> %u; "
           "median scalar %.3f ms, mapped %.3f ms (not panel FPS)\n", 2 * s.w * s.h, 2 * s.w,
           (before[4] + before[5]) / 2, (after[4] + after[5]) / 2);
}

int main(int argc, char **) {
    if (argc == 1) parity();
    else benchmark();
}
"""


def main():
    with tempfile.TemporaryDirectory(prefix="layer-columns-") as tmp:
        source = Path(tmp) / "columns.cpp"
        exe = Path(tmp) / "columns.exe"
        source.write_text(TEST, encoding="utf-8")
        cxx = shlex.split(os.environ.get("CXX", "c++"))
        san = [] if os.name == "nt" else ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"]
        for flags, args in ((["-O1", *san], []), (["-O2"], ["benchmark"])):
            subprocess.run([*cxx, "-std=c++17", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
                            *flags, "-I", str(FB), str(source), "-o", str(exe)], check=True)
            subprocess.run([str(exe), *args], check=True, timeout=30)


if __name__ == "__main__":
    main()
