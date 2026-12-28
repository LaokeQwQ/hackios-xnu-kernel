#!/usr/bin/env python3
"""Exercise 23G90 SwapEnd, the locked queue copies and scanout with generated layers."""

import argparse
import runpy
import shutil
import subprocess
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
KERNEL = HERE.parents[1] / "xnu/files/iokit/Kernel"

SCENE = r"""
constexpr unsigned W = 192, H = 192;
constexpr unsigned SWAP_QUEUE = 2;
constexpr int kFBMethodSwapEnd = 5, kIOReturnSuccess = 0, kIOReturnBadArgument = -1;
static MiniIOSurface *registry[7];
static unsigned holds;

static MiniIOSurface *MiniIOSurfaceCopy(unsigned sid) {
    assert(sid > 0 && sid < 7);
    if (registry[sid]) ++holds;
    return registry[sid];
}
static void MiniIOSurfaceDrop(MiniIOSurface *) { assert(holds > 0); --holds; }
// DROP_SURFACES
#include "MiniFramebufferLayers.inc"

/* The host advances the single presenter explicitly, without kernel sleeps or interrupts. */
struct Queue {
    MiniFramebufferLayers fLayers;
    uint8_t fSwap[SWAP_QUEUE][SWAP_SIZE];
    MiniIOSurface *fSwapSurfaces[SWAP_QUEUE][SWAP_LAYERS];
    unsigned fSwapFirst, fSwapsWaiting;
    void frameInfoRequested(unsigned id, uint64_t when) { assert(when == id * 1000ull); }
    int submit(const void *wire, uint32_t size) {
        struct Args { const void *structureInput; uint32_t structureInputSize; } input{wire, size};
        auto *args = &input;
        auto *fOwner = this;
        switch (kFBMethodSwapEnd) {
            // SWAP_END
        }
    }
    void present(const uint8_t *swap, MiniFramebufferLayers &layers) {
        assert(fSwapsWaiting < SWAP_QUEUE);
        // ENQUEUE
    }
    void take(uint8_t *swap, MiniIOSurface *(&surfaces)[SWAP_LAYERS]) {
        assert(fSwapsWaiting > 0);
        // DEQUEUE
    }
    void finish() {
        // FINISH
    }
};

/* 23G90 SetLayer at 0x229494148 touches both mask bits on a null layer.
 * The ID store belongs to the non-null branch, even for two calls in one swap. */
struct Request {
    uint32_t words[0x588 / 4] = {};
    explicit Request(unsigned id) { words[0] = id * 1000; words[0x98/4] = id; }
    void layer(unsigned slot, unsigned sid, unsigned height = H) {
        unsigned bit = 1u << slot;
        words[0x14c/4] |= bit;
        if (!sid) {
            words[0x150/4] |= bit;
            memset(words + 0xac/4 + 4*slot, 0, 16);
            memset(words + 0x10c/4 + 4*slot, 0, 16);
            return;
        }
        words[0x150/4] &= ~bit;
        words[0x9c/4 + slot] = sid;
        words[0xec/4 + slot] = 1;
        words[0xac/4 + 4*slot + 2] = words[0x10c/4 + 4*slot + 2] = W;
        words[0xac/4 + 4*slot + 3] = H;
        words[0x10c/4 + 4*slot + 3] = height;
    }
};

/* SetLayer(NULL) after a non-null setter leaves a wire ID, but clears the plane. */
static void check_set_then_clear() {
    Queue q = {};
    Request req(700);
    req.layer(0, 1);
    req.layer(0, 0);
    assert(q.submit(req.words, sizeof(req.words)) == kIOReturnSuccess);
    uint8_t swap[SWAP_SIZE];
    MiniIOSurface *surfaces[SWAP_LAYERS] = {};
    q.take(swap, surfaces);
    assert(swapWord(swap, SWAP_LAYERS_SET) == 1 && swapWord(swap, SWAP_LAYERS_CLEARED) == 1);
    assert(req.words[0x9c/4] == 1 && !swapWord(swap, SWAP_SURFACE(0)) && !surfaces[0]);
    assert(!swapWord(swap, SWAP_SOURCE(0) + 8) && !swapWord(swap, SWAP_DEST(0) + 8));
    q.finish();
    drop_surfaces(surfaces);
}

/* W7: the movie advances at about 30 Hz, but a scrolling list can submit at
 * 120 Hz. Exercise admission, replacement and teardown with two frames in
 * flight. No image bytes are copied into the per-connection state. */
static void check_video_cadence() {
    Queue q = {};
    IOMobileFramebuffer fb = {};
    uint32_t panel[W*H] = {}, frames[2][(W+8)*(H/2+1)], comments[3][W*H] = {};
    fb.fBase = reinterpret_cast<uint8_t *>(panel);
    fb.fWidth = fb.fPanelWidth = W;
    fb.fHeight = fb.fPanelHeight = H;
    fb.fRowBytes = W*4;
    fb.fGraphics = true;
    constexpr unsigned header = H/2 - 12;
    MiniIOSurface movie[2] = {}, ui[3] = {};
    for (unsigned i = 0; i < 2; ++i) {
        for (unsigned p = 0; p < (W+8)*(H/2+1); ++p) frames[i][p] = px_bgra(90+i, p%(W+8), 45, 255);
        movie[i] = bgra_surface(W+8, H/2+1, frames[i]);
        registry[1+i] = &movie[i];
    }
    for (unsigned i = 0; i < 3; ++i) {
        for (unsigned p = header*W; p < W*H; ++p) comments[i][p] = px_bgra(210, 10+i, 42, 255);
        ui[i] = bgra_surface(W, H, comments[i]);
        registry[3+i] = &ui[i];
    }
    // Simulate a third SID whose producer no longer resolves. Keep the
    // submitted mask for diagnostics but never let it flip the active pair.
    registry[6] = nullptr;
    auto missing = [](unsigned i) -> unsigned {
        return i == 2 ? 4u : i == 6 ? 8u : 0u;
    };
    auto take = [&](unsigned i, MiniIOSurface *expected) {
        uint8_t swap[SWAP_SIZE];
        MiniIOSurface *surfaces[SWAP_LAYERS] = {};
        q.take(swap, surfaces);
        assert(swapWord(swap, SWAP_ID) == 900 + i);
        assert(surfaces[0] == expected && surfaces[1] == &ui[i % 3]);
        if (expected) {
            assert(swapWord(swap, SWAP_LAYERS_SET) == ((i % 4 ? 2u : 7u) | missing(i)));
            for (unsigned slot = 2; slot < SWAP_LAYERS; ++slot) {
                assert(!surfaces[slot]);
                assert(swapWord(swap, SWAP_SURFACE(slot)) == (missing(i) & (1u << slot) ? 6u : 0u));
            }
            assert(swapWord(swap, SWAP_LAYERS_CLEARED) == (i % 4 ? 0u : 4u));
            assert(swapWord(swap, SWAP_SOURCE(0)) == 6 + i / 4);
            assert(swapWord(swap, SWAP_DEST(0) + 12) == H / 2 + i / 4);
        } else {
            assert(!swapWord(swap, SWAP_SURFACE(0)) && !swapWord(swap, SWAP_SOURCE(0)));
        }
        MiniIOSurface *recorded = nullptr;
        bool cleared = false;
        unsigned layers = 0;
        fb.showLayers(swap, surfaces, swapWord(swap, SWAP_LAYERS_SET), false, &layers, &recorded, &cleared, nullptr);
        assert(!cleared && layers == ((expected ? 3u : 2u) | missing(i)));
        assert(panel[W/2] == (expected ? px_bgra(90+i/4, W/2+6+i/4, 45, 255) : 0));
        assert(panel[header*W+W/2] == px_bgra(210, 10+i%3, 42, 255));
        q.finish();
        drop_surfaces(surfaces);
    };
    for (unsigned i = 0; i < 10; ++i) {
        Request req(900 + i);
        req.layer(1, 3 + i % 3);
        if (missing(i)) req.layer(missing(i) == 4u ? 2 : 3, 6);
        if (i == 8) req.layer(0, 0);
        if (i == 0 || i == 4) {
            req.layer(0, 1 + i / 4, H / 2 + i / 4);
            req.words[0xac/4] = 6 + i / 4;
            req.words[0xac/4 + 3] = H / 2 + i / 4;
            req.layer(2, 0);
        }
        assert(q.submit(req.words, sizeof(req.words)) == kIOReturnSuccess);
        if (i) take(i - 1, i <= 8 ? &movie[(i - 1) / 4] : nullptr);
    }
    q.fLayers.reset();
    take(9, nullptr);
    assert(!q.fSwapsWaiting && !holds);
}

enum Action { Visible, Omitted, Cleared, Missing, Transparent, Restored, Full, Idle, Geometry };
struct Frame { Action action; uint8_t video, control; };
static const Frame sequence[] = {
    {Visible, 75, 163}, {Omitted, 255, 163}, {Visible, 78, 166}, {Cleared, 89, 0},
    {Restored, 255, 172}, {Transparent, 91, 0}, {Missing, 92, 0}, {Visible, 93, 178},
    {Full, 105, 0}, {Idle, 105, 0}, {Full, 255, 0}, {Visible, 110, 183},
};

struct Producer {
    uint8_t luma[W * H * 3 / 2];
    uint32_t pixels[W * H];
    MiniIOSurface video, ui;

    void send(Queue &q, unsigned index) {
        Frame f = sequence[index];
        unsigned base = 1 + 2 * (index % 3);
        Request req(701 + index);
        video = gray_surface(W, H, luma, f.video);
        ui = bgra_surface(W, H, pixels);
        for (unsigned y = 0; y < H; ++y) {
            for (unsigned x = 0; x < W; ++x) {
                bool icon = x >= 24 && x < 60 && y >= 24 && y < 60;
                pixels[y*W+x] = f.action == Transparent ? 0 :
                    icon ? px_bgra(210, 35, index, 255) : y >= H/2 ? px_bgra(f.control, 50, 40, 255) : 0;
            }
        }
        registry[base] = &video;
        registry[base+1] = f.action == Missing ? nullptr : &ui;
        if (f.action == Full) {
            req.layer(0, base);
            req.layer(1, 0);
        } else if (f.action != Idle) {
            req.layer(1, base, H/2);
            if (f.action == Cleared || f.action == Restored) req.layer(0, 0);
            if (f.action != Cleared && f.action != Omitted) req.layer(0, base+1);
        }
        assert(q.submit(req.words, sizeof(req.words)) == kIOReturnSuccess);
        memset(req.words, 0xa5, sizeof(req.words));

    }
};

static void render(Queue &q, Capture &c, unsigned index, Frame f) {
    uint8_t swap[SWAP_SIZE];
    MiniIOSurface *surfaces[SWAP_LAYERS] = {};
    q.take(swap, surfaces);
    auto &fb = c.fb;
    unsigned set = swapWord(swap, SWAP_LAYERS_SET), clr = swapWord(swap, SWAP_LAYERS_CLEARED);
    unsigned named = 0, resolved = 0, layers = 0;
    for (unsigned i = 0; i < SWAP_LAYERS; ++i) {
        if (swapWord(swap, SWAP_SURFACE(i))) named |= 1u << i;
        if (surfaces[i]) resolved |= 1u << i;
    }
    bool probe = f.action == Geometry;
    assert(swapWord(swap, SWAP_ID) == (probe ? 801 : 701) + index);
    bool videoOnly = probe || f.action == Omitted;
    assert(set == (f.action == Idle ? 0u : videoOnly ? 2u : 3u));
    assert(clr == (f.action == Full ? 2u : unsigned(f.action == Cleared)));
    assert(named == (f.action == Omitted ? 3u : (set & ~clr)));
    assert(resolved == (f.action == Missing ? 2u : named));
    assert(!fb.tryDirect(swap, surfaces));
    fb.fBase = flip.va[flip.shown ^ 1];
    memset(fb.fBase, 0xcd, W*H*4);
    fb.fLastBufSeqBefore = fb.fLastBufSeqAfter = fb.fBufferSeq[flip.shown ^ 1];
    fb.fLastBy0 = fb.fLastBy1 = -1;
    flip.drew = fb.fLastAllDirty = false;
    MiniIOSurface *recorded = nullptr;
    bool black = false;
    fb.showLayers(swap, surfaces, set, false, &layers, &recorded, &black, nullptr);
    assert(layers == named);
    if (!probe) assert(!black && flip.drew == (f.action != Idle));
    if (flip.drew) flip.shown ^= 1;
    fb.fLayersShown = layers;
    size_t offset = fb.fRecUsed;
    fb.recordFrame(swap, recorded, surfaces, black, flip.drew, NSEC_PER_SEC + index * 16667000ull);
    assert(c.header->frames == index + 1);
    const uint32_t *panel = c.panel[flip.shown].data();
    const uint8_t *rgb = c.recording.data() + offset + sizeof(rec_frame);
    auto red = [&](unsigned x, unsigned y) {
        unsigned pixel = panel[(y*REC_STEP+1)*W + x*REC_STEP+1];
        const uint8_t *sample = rgb + 3*(y*c.header->width + x);
        assert((pixel & 0xffffffu) == px_bgra(sample[0], sample[1], sample[2], 0));
        return sample[0];
    };
    unsigned icon = red(13, 13), video = red(30, 13), controls = red(30, 46);
    if (!probe) {
        bool full = f.action == Full || f.action == Idle;
        assert(video == f.video && controls == (full ? f.video : f.control));
        assert(icon == (f.control ? 210u : f.video));
        if (f.control) assert((panel[40*W+40] & 255u) == (f.action == Omitted ? index - 1 : index));
    }
    printf("%s=%u set=%x clr=%x named=%x resolved=%x drew=%d icon=%u video=%u controls=%u\n",
           probe ? "geometry" : "frame", index, set, clr, named, resolved, flip.drew, icon, video, controls);
    q.finish();
    drop_surfaces(surfaces);
}

/* The native empty-rectangle branch can leave a nonzero ID. Measure the panel
 * separately from validating the masks, since its intended coverage is unknown. */
static void check_geometry() {
    Capture capture(W, H, 6, "geometry.log");
    Queue q = {};
    uint8_t storage[W*H*3/2];
    MiniIOSurface white = gray_surface(W, H, storage, 255);
    for (unsigned i = 0; i < 6; ++i) {
        Request req(801 + i);
        req.layer(1, 3, H/2);
        if (i == 1 || i == 3) req.words[0xec/4+1] = 0;
        if (i == 2 || i == 3) {
            memset(req.words + 0xac/4+4, 0, 16);
            memset(req.words + 0x10c/4+4, 0, 16);
        }
        if (i == 4) req.words[0xac/4+4+2] = 0;
        if (i == 5) req.words[0x10c/4+4+3] = uint32_t(-1);
        registry[3] = &white;
        assert(q.submit(req.words, sizeof(req.words)) == kIOReturnSuccess);
        registry[3] = nullptr;
        render(q, capture, i, {Geometry, 255, 0});
    }
    q.fLayers.reset();
    capture.finish("geometry.bin");
}

static void check_clear_last_plane() {
    IOMobileFramebuffer fb = {};
    uint32_t panel[W*H];
    uint8_t storage[W*H*3/2];
    MiniIOSurface video = gray_surface(W, H, storage, 75);
    registry[1] = &video;
    fb.fBase = reinterpret_cast<uint8_t *>(panel);
    fb.fWidth = fb.fPanelWidth = W;
    fb.fHeight = fb.fPanelHeight = H;
    fb.fRowBytes = W*4;
    fb.fGraphics = true;
    for (unsigned slot = 0; slot < SWAP_LAYERS; ++slot) {
        Queue q = {};
        for (unsigned step = 0; step < 3; ++step) {
            Request req(1001 + step);
            if (step == 0) req.layer(slot, 1);
            if (step == 2) req.layer(slot, 0);
            assert(q.submit(req.words, sizeof(req.words)) == kIOReturnSuccess);
            uint8_t swap[SWAP_SIZE];
            MiniIOSurface *surfaces[SWAP_LAYERS] = {}, *recorded = nullptr;
            q.take(swap, surfaces);
            unsigned layers = 0;
            bool black = false;
            flip.drew = false;
            fb.showLayers(swap, surfaces, swapWord(swap, SWAP_LAYERS_SET), false, &layers, &recorded, &black, nullptr);
            assert(black == (step == 2) && flip.drew == (step != 1));
            assert((panel[W*H/2] & 255) == (step == 2 ? 0u : 75u));
            q.finish();
            drop_surfaces(surfaces);
        }
        assert(!holds);
    }
}

static void check_record_paths() {
    Capture c(W, H, 3, "paths.log");
    uint8_t swap[SWAP_SIZE];
    memset(swap, 0xff, sizeof(swap));
    auto &fb = c.fb;
    fb.fRecStreamFps = 30;
    fb.recordFrame(nullptr, nullptr, nullptr, false, true, NSEC_PER_SEC);
    assert(flushes == 2 && c.header->frames == 1 && ftell(trace) == 0);
    fb.fRecStreamFps = 0;
    fb.recordFrame(swap, nullptr, nullptr, false, true, NSEC_PER_SEC + 1);
    assert(c.header->frames == 2 && ftell(trace) == 0);
    MiniIOSurface *surfaces[SWAP_LAYERS] = {};
    fb.fLastBy0 = fb.fLastBy1 = INT32_MIN;
    fb.fLastBufSeqBefore = fb.fLastBufSeqAfter = UINT32_MAX;
    fb.recordFrame(swap, nullptr, surfaces, false, true, NSEC_PER_SEC + 2);
    assert(c.header->frames == 3 && ftell(trace) > 0 && ftell(trace) < 320);
    c.finish("paths.bin");
}

int main() {
    check_set_then_clear();
    check_video_cadence();
    check_clear_last_plane();
    check_record_paths();
    constexpr size_t n = sizeof(sequence) / sizeof(sequence[0]);
    Capture capture(W, H, n, "swap.log");
    Producer producer[3];
    Queue q = {};
    for (unsigned i = 0; i < n; ++i) {
        producer[i%3].send(q, i);
        if (i) render(q, capture, i-1, sequence[i-1]);
    }
    q.fLayers.reset();  // disconnect before the last queued frame is displayed
    render(q, capture, n-1, sequence[n-1]);
    capture.finish("swap.bin");
    check_geometry();
    assert(!q.fSwapsWaiting && !holds);
}
"""


def harness():
    source = runpy.run_path(str(HERE / "test-framebuffer-yuv-composite.py"))["driver_harness"]()
    source = source.replace("#define FlushPoC_DcacheRegion(...) abort()",
                            "static unsigned flushes;\n#define FlushPoC_DcacheRegion(...) (++flushes)")
    driver = (KERNEL / "MiniIOMobileFramebuffer.cpp").read_text()
    client = (KERNEL / "MiniFramebufferUserClient.inc").read_text()
    pacing = (KERNEL / "MiniFramebufferPacing.inc").read_text()

    def section(text, start, end):
        pos = text.index(start)
        return text[pos : text.index(end, pos)]

    scene = SCENE.replace("// SWAP_END", section(client, "case kFBMethodSwapEnd:", "case kFBMethodSwapWait:"))
    scene = scene.replace("// ENQUEUE", section(driver, "unsigned slot = (fSwapFirst", "if (fInFlightCount"))
    scene = scene.replace("// DEQUEUE", section(pacing, "memcpy(swap, fSwap[fSwapFirst]", "IOLockUnlock"))
    scene = scene.replace("// FINISH", section(driver, "fSwapFirst = (fSwapFirst + 1)", "IOLockWakeup"))
    scene = scene.replace(
        "// DROP_SURFACES", section(pacing, "static void\ndrop_surfaces(", "void\nIOMobileFramebuffer::presenter")
    )
    return source.replace("int main(void)", "int yuv_tests(void)") + scene


def check_log(work, name, first, masks):
    with (work / name).open() as f:
        for i, (resolved, enabled, src, dst) in enumerate(masks):
            line = next(f).strip()
            assert line.startswith(f"tl: rec {i} swap {first + i} "), line
            assert line.endswith(
                f" resolved={resolved:#x} en={enabled:#x} empty_src={src:#x} empty_dst={dst:#x}"
                " direct=0 fmt=0x42475241"
            ), line
            if first + i == 702:
                assert " set 0x2 clr 0x0 sids 2,3,0,0 " in line, line
            if name == "geometry.log":
                assert " set 0x2 clr 0x0 sids 0,3,0,0 " in line, line
            if first + i == 704:
                assert " set 0x3 clr 0x1 sids 0,1,0,0 " in line, line
            if first + i == 707:
                assert " set 0x3 clr 0x0 sids 2,1,0,0 " in line, line
        assert not f.readline()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out-dir", type=Path, help="Save the synthetic RWREC003 capture and tl: rec log")
    out = parser.parse_args().out_dir
    with tempfile.TemporaryDirectory(prefix="fb-swap-layers-") as tmp:
        work = Path(tmp)
        src = work / "swap.cpp"
        src.write_text(harness())
        subprocess.run(
            [
                "clang++",
                "-std=c++17",
                "-O1",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-fsanitize=address,undefined",
                "-fno-omit-frame-pointer",
                "-I",
                KERNEL,
                src,
                "-o",
                work / "swap",
            ],
            check=True,
        )
        subprocess.run([work / "swap"], cwd=work, check=True)
        check_log(
            work,
            "swap.log",
            701,
            [
                (3, 3, 0, 0),
                (3, 3, 0, 0),
                (3, 3, 0, 0),
                (2, 2, 0, 0),
                (3, 3, 0, 0),
                (3, 3, 0, 0),
                (2, 3, 0, 0),
                (3, 3, 0, 0),
                (1, 1, 0, 0),
                (0, 0, 0, 0),
                (1, 1, 0, 0),
                (3, 3, 0, 0),
            ],
        )
        check_log(
            work,
            "geometry.log",
            801,
            [
                (2, 2, 0, 0),
                (2, 0, 0, 0),
                (2, 2, 2, 2),
                (2, 0, 2, 2),
                (2, 2, 2, 0),
                (2, 2, 0, 2),
            ],
        )
        if out:
            out.mkdir(parents=True, exist_ok=True)
            for name in ("swap.bin", "swap.log", "geometry.bin", "geometry.log"):
                with (work / name).open("rb") as f, (out / name).open("xb") as dest:
                    shutil.copyfileobj(f, dest)


if __name__ == "__main__":
    main()
