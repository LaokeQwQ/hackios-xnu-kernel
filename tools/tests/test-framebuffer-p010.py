#!/usr/bin/env python3
"""Exercise P010 geometry and colour through the production 23G90 display path."""
from pathlib import Path
import runpy
import subprocess
import tempfile

PROBE = r'''
/* Observe the same stores and implicit destination loads in both compositor paths. */
struct Work {
    unsigned converted, reads, writes, cleared;
} work;

struct PanelRow {
    uint32_t *p;
    PanelRow(uint32_t *row) : p(row) {}
    struct Pixel {
        uint32_t &p;
        operator uint32_t() const { ++work.reads; return p; }
        void operator=(uint32_t value) { ++work.writes; p = value; }
    };
    Pixel operator[](unsigned x) { return {p[x]}; }
};

static void clear_panel(uint8_t *base, size_t bytes) {
    work.cleared += bytes / 4;
    bzero(base, bytes);
}
#define fbP010ToBgra(...) (++work.converted, fbP010ToBgra(__VA_ARGS__))
#define fbYuvToBgra(...) (++work.converted, fbYuvToBgra(__VA_ARGS__))
'''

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

static void compare_video(bool p010, bool full, unsigned matrix, unsigned mode) {
    constexpr unsigned w = 48, h = 30, vw = 31, vh = 17, uw = 53, uh = 35;
    const unsigned bpe = p010 ? 2 : 1, yp = vw * bpe + 5, cp = (vw + 1) * bpe + 7;
    const unsigned offset = 3 + yp * vh + 2, bytes = offset + cp * ((vh + 1) / 2);
    std::vector<uint8_t> data(bytes);
    for (size_t i = 0; i < data.size(); i++) data[i] = (uint8_t)(i * 97 + i / 3);
    uint8_t metadata[128] = {};
    metadata[0x6e] = matrix;
    MiniIOSurface movie = {};
    unsigned fmt = p010 ? (full ? FOURCC('x','f','2','0') : FOURCC('x','4','2','0')) :
                          (full ? FOURCC('4','2','0','f') : FOURCC('4','2','0','v'));
    movie.info = {vw, vh, yp, bpe, 0, bytes, fmt, 2};
    movie.planes[0] = {vw, vh, yp, bpe, 3};
    movie.planes[1] = {(vw+1)/2, (vh+1)/2, cp, bpe*2, offset};
    movie.kpixels = data.data();
    movie.kbase = metadata;
    movie.sharedABI = MINISURF_ABI26;

    constexpr unsigned up = uw * 4 + 9;
    std::vector<uint8_t> ui(up * uh + 3, 0xab);
    const uint32_t colors[] = {0xff133557, 0, 0x80422018, 0x00030201, 0xff294566, 0x01010000};
    for (unsigned y = 0; y < uh; y++)
        for (unsigned x = 0; x < uw; x++)
            memcpy(ui.data() + 3 + y*up + x*4, &colors[mode == 1 ? 0 : (y*7+x) % 6], 4);
    MiniIOSurface chrome = bgra_surface(uw, uh, nullptr);
    chrome.kpixels = ui.data();
    chrome.info.offset = 3;
    chrome.info.bytesPerRow = up;
    chrome.info.allocSize = ui.size();
    if (mode == 4) chrome.info.pixelFormat = FOURCC('l','1','0','r');

    Capture cap(w, h, 2, "pair.log");
    auto &fb = cap.fb;
    fb.fWidth = uw;
    fb.fHeight = uh;
    std::vector<uint32_t> mirrors[2];
    const uint8_t *recorded[2];
    Work counts[2];
    bool island[2];
    for (unsigned pass = 0; pass < 2; pass++) {
        // The same snapshot in slot 0 exercises the original two-pass compositor.
        unsigned slot = pass ? 2 : 0;
        uint8_t wire[0x588] = {};
        auto store = [&](unsigned field, int32_t value) { memcpy(wire + 0x48 + field, &value, 4); };
        auto rect = [&](unsigned field, int x, int y, int width, int height) {
            store(field, x); store(field+4, y); store(field+8, width); store(field+12, height);
        };
        store(SWAP_ID, 18 + pass);
        store(SWAP_SURFACE(slot), 11);
        store(SWAP_SURFACE(1), 12);
        store(SWAP_ENABLED(slot), 1);
        store(SWAP_ENABLED(1), 1);
        // A slot-1-only request retains the video from the queue snapshot.
        store(SWAP_LAYERS_SET, mode == 2 ? 2u : (1u << slot) | 2u);
        if (mode != 1) {
            rect(SWAP_SOURCE(1), mode == 3 ? 2 : 0, 0, mode == 3 ? uw-2 : uw, uh);
            rect(SWAP_DEST(1), 0, 0, mode == 5 ? uw-1 : uw, uh);
            rect(SWAP_SOURCE(slot), 3, 1, vw, vh);
            rect(SWAP_DEST(slot), mode == 2 ? -3 : 4, 3, uw-7, uh-6);
        }
        const auto *swap = miniFramebufferSwapPayload(wire, sizeof(wire));
        MiniIOSurface *surfaces[SWAP_LAYERS] = {}, *source = nullptr;
        surfaces[1] = &chrome;
        surfaces[slot] = &movie;
        unsigned mask = 0;
        bool cleared = false;
        mirrors[pass].resize(15*12, 0xdecafbad);
        fb_pixel_mirror mirror = {mirrors[pass].data(), 1, 1, 15, 12};
        fb.mirror = &mirror;
        fb.fBase = flip.va[flip.shown ^ 1];
        memset(fb.fBase, pass ? 0x9a : 0x17, fb.fRowBytes * h);
        flip.drew = false;
        work = {};
        fb.showLayers(swap, surfaces, swapWord(swap, SWAP_LAYERS_SET), false,
                      &mask, &source, &cleared, nullptr);
        counts[pass] = work;
        island[pass] = fb.fIslandFresh;
        assert(flip.drew && !cleared && !source && mask == ((1u << slot) | 2u));
        flip.shown ^= 1;
        assert(fb.fLastAllDirty && !fb.fLastBy0 && fb.fLastBy1 == h);
        assert(fb.fLastBufSeqAfter == (pass + 1) * 2 && fb.fBufferSeq[flip.shown] == fb.fLastBufSeqAfter);
        recorded[pass] = cap.recording.data() + fb.fRecUsed + sizeof(rec_frame);
        fb.recordFrame(swap, source, surfaces, cleared, flip.drew, NSEC_PER_SEC + pass * 16667000ull);
        assert(cap.header->frames == pass + 1);
    }
    assert(cap.panel[0] == cap.panel[1] && mirrors[0] == mirrors[1] && island[0] == island[1]);
    assert(!memcmp(recorded[0], recorded[1], w/REC_STEP * (h/REC_STEP) * 3));
    const auto &a = counts[0], &b = counts[1];
    if (mode <= 2) {
        assert(b.writes == w*h && !b.reads && !b.cleared);
        assert(a.writes + a.cleared > b.writes && b.converted < a.converted);
        if (mode == 1) assert(!b.converted && a.converted == w*h);
        else assert(a.cleared == w*h && a.reads > 0 && b.converted > 0);
        if (p010 && !full && matrix == 1)
            printf("pair %u: conversions %u -> %u, panel reads %u -> %u, writes incl. clear %u -> %u\n",
                   mode, a.converted, b.converted, a.reads, b.reads, a.writes+a.cleared, b.writes);
    } else {
        assert(a.converted == b.converted && a.writes == b.writes && a.reads == b.reads && a.cleared == b.cleared);
    }
    cap.finish("pair.bin");
}

static void test_columns() {
    // The whole horizontal span, including clipped pixels, sets the scale.
    for (unsigned width : {1u, 3u, 1156u, 65535u, 65536u}) {
        for (unsigned source : {1u, 1080u, 1206u, 16384u}) {
            const uint64_t step = fbYuvStep(source, width);
            for (unsigned x=0; x<width; ++x)
                assert(fbYuvColumn(x, source, width, step, true) == (uint64_t)x * source / width);
        }
    }
    constexpr unsigned vw = 1080, uvw = vw/2, uw = 1206;
    uint8_t y[vw], uv[uvw*2];
    for (unsigned x=0; x<vw; ++x) { y[x] = x % 251; uv[x] = 128; }
    fb_yuv420_plane_view v = {y,uv,vw,1,vw,uvw,1,uvw*2,true,1,false};
    std::vector<uint32_t> pixels(uw*2);
    for (unsigned x=0; x<uw; ++x) pixels[uw+x] = x&1 ? 0xff000000u+x : 0x00030201u;
    fb_bgra_overlay ui = {(const uint8_t*)pixels.data(),uw,2,uw*4};
    for (unsigned w : {1156u, 65536u, 65537u}) {
        std::vector<uint32_t> panel(w*2);
        for (int x0 : {-37219, -37220, INT32_MIN}) {
            const int x1 = 28317;
            uint64_t span = (int64_t)x1 - x0;
            assert(fbDrawYuv420RectMirror((uint8_t*)panel.data(),w,2,w*4,&v,0,0,vw,1,
                                          x0,0,x1,1,nullptr,&ui));
            for (unsigned x=0; x<w; ++x) {
                uint64_t dx = (int64_t)x - x0;
                uint32_t video = x < (unsigned)x1 ? fbYuvToBgra(y[dx*vw/span],128,128,true,1) : 0;
                uint32_t top = pixels[uw + (uint64_t)x*uw/w];
                assert(panel[x] == video && panel[w+x] == fb_pixel_src_over(0,top));
            }
        }
    }
}

int main() {
    test_columns();
    for (bool full : {false, true})
        for (unsigned matrix : {1u, 6u, 9u}) test_p010(full, matrix);
    for (bool p010 : {false, true})
        for (bool full : {false, true})
            for (unsigned matrix : {1u, 6u, 9u, 10u})
                for (unsigned mode = 0; mode < 6; mode++) compare_video(p010, full, matrix, mode);
    puts("96 video/UI pairs: panel, mirror, recording and layer sequence match");
    puts("P010: x420/xf20, 601/709/2020, padded planes, alpha window and panel bounds passed");
}
'''


def main():
    fixture = runpy.run_path(str(Path(__file__).with_name('test-framebuffer-yuv-composite.py')))
    production = fixture['driver_harness']().replace('int main(void)', 'int yuv_regressions(void)')
    driver = Path(fixture['YUV_INC']).read_text()
    driver = driver.replace('struct fb_bgra_overlay {', PROBE + '\nstruct fb_bgra_overlay {')
    driver = driver.replace('uint32_t * to = (uint32_t *)', 'PanelRow to = (uint32_t *)')
    driver = driver.replace('bzero(fBase +', 'clear_panel(fBase +')
    driver += '\n#undef fbP010ToBgra\n#undef fbYuvToBgra\n'
    production = production.replace('#include "MiniFramebufferYuv.inc"', driver)
    production = production.replace('pixels() { return kpixels; }', 'pixels() { return kpixels + info.offset; }')
    with tempfile.TemporaryDirectory(prefix='fb-p010-') as tmp:
        binary = Path(tmp) / 'p010'
        subprocess.run(['clang++', '-x', 'c++', '-std=c++17', '-O1', '-Wall', '-Wextra', '-Werror',
                        '-fsanitize=address,undefined', '-fno-omit-frame-pointer',
                        '-I', Path(fixture['YUV_INC']).parent, '-o', binary, '-'],
                       input=production + SCENE, text=True, check=True)
        subprocess.run([binary], cwd=tmp, check=True)


if __name__ == '__main__':
    main()
