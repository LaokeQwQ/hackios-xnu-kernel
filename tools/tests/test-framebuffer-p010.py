#!/usr/bin/env python3
"""Exercise P010 geometry and colour through the production 23G90 display path."""
from pathlib import Path
import runpy
import subprocess
import tempfile

SCENE = r'''
static void test_p010(bool full, unsigned matrix) {
    constexpr unsigned w = 854, h = 480, pitch = 1728;
    constexpr unsigned y0 = 64, uv0 = y0 + pitch * h + 128, bytes = uv0 + pitch * h / 2;
    std::vector<uint8_t> data(bytes, 0xab);
    uint8_t metadata[128] = {};
    metadata[0x6e] = matrix;
    MiniIOSurface movie = {};
    movie.info = {w, h, pitch, 2, 0, bytes,
        full ? FOURCC('x','f','2','0') : FOURCC('x','4','2','0'), 2};
    movie.planes[0] = {w, h, pitch, 2, y0};
    movie.planes[1] = {w/2, h/2, pitch, 4, uv0};
    movie.kpixels = data.data();
    movie.kbase = metadata;
    movie.sharedABI = MINISURF_ABI26;
    auto put = [&](unsigned offset, unsigned component) {
        // The low six bits are padding, even when the producer leaves them set.
        uint16_t sample = (component << 6) | 63;
        memcpy(data.data() + offset, &sample, sizeof(sample));
    };
    for (unsigned y = 0; y < h; y++) {
        for (unsigned x = 0; x < w; x++) {
            put(y0 + y * pitch + x * 2, x < 2 ? (full ? 0 : 64) : x >= w-2 ? (full ? 1023 : 940) : 511);
            if ((x | y) & 1) continue;
            bool colour = x >= 20 && x < w-20;
            put(uv0 + y / 2 * pitch + x * 2, colour ? 311 : 512);
            put(uv0 + y / 2 * pitch + x * 2 + 2, colour ? 683 : 512);
        }
    }
    put(y0 + 2*2, full ? 3 : 66);  // This code rounds up only if the low two bits survive.
    const unsigned ui = px_bgra(201, 76, 89, 255);
    std::vector<uint32_t> controls(w*h);
    for (unsigned i = w*h/2; i < w*h; ++i) controls[i] = ui;
    MiniIOSurface chrome = bgra_surface(w, h, controls.data());
    Capture capture(w, h, 2, "p010.log");
    Slot video{11, &movie, h}, mask{12, &chrome, h}, none{};
    for (unsigned i : {0u, 2u}) {
        if (i == 0) capture.submit(101, 7, 4, {video, mask, none});
        else capture.submit(102, 7, 1, {none, mask, video});
        const auto &panel = capture.panel[flip.shown];
        check_rgb(panel[0], 0, 0, 0, 255, 0, "black");
        check_rgb(panel[2], 1, 1, 1, 255, 0, "first grey");
        check_rgb(panel[w-1], 255, 255, 255, 255, 0, "white");
        assert(panel[w*h/2 + w/2] == ui);
        double kr = matrix == 1 ? .2126 : matrix == 9 ? .2627 : .299;
        double kb = matrix == 1 ? .0722 : matrix == 9 ? .0593 : .114;
        double y = (511 - (full ? 0 : 64)) * 255.0 / (full ? 1023 : 876);
        double scale = 255.0 / (full ? 1023 : 896);
        double r = y + 2*(1-kr)*(683-512)*scale, b = y + 2*(1-kb)*(311-512)*scale;
        double g = (y - kr*r - kb*b)/(1-kr-kb);
        check_rgb(panel[217*w + 601], lround(r), lround(g), lround(b), 255, 1, "P010");
    }
    capture.finish("p010.bin");
    fb_yuv420_plane_view view = {};
    assert(fbValidateYuv420Surface(&movie, &view));
    movie.info.allocSize = uv0 + pitch * (h/2-1) + w*2 - 1;
    assert(!fbValidateYuv420Surface(&movie, &view));
    movie.info.allocSize = bytes;
    movie.planes[0].bytesPerRow = w;
    assert(!fbValidateYuv420Surface(&movie, &view));
    movie.planes[0].bytesPerRow = pitch;
    movie.planes[1].bytesPerElement = 2;
    assert(!fbValidateYuv420Surface(&movie, &view));
}

int main() {
    for (bool full : {false, true})
        for (unsigned matrix : {1u, 6u, 9u}) test_p010(full, matrix);
    puts("P010: x420/xf20, 601/709/2020, padded planes, alpha window and panel bounds passed");
}
'''


def main():
    fixture = runpy.run_path(str(Path(__file__).with_name('test-framebuffer-yuv-composite.py')))
    production = fixture['driver_harness']().replace('int main(void)', 'int yuv_regressions(void)')
    with tempfile.TemporaryDirectory(prefix='fb-p010-') as tmp:
        binary = Path(tmp) / 'p010'
        subprocess.run(['clang++', '-x', 'c++', '-std=c++17', '-O1', '-Wall', '-Wextra', '-Werror',
                        '-fsanitize=address,undefined', '-fno-omit-frame-pointer',
                        '-I', Path(fixture['YUV_INC']).parent, '-o', binary, '-'],
                       input=production + SCENE, text=True, check=True)
        subprocess.run([binary], cwd=tmp, check=True)


if __name__ == '__main__':
    main()
