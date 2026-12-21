#!/usr/bin/env python3
"""Compare incremental filtered scanout, including both overlay shadows, with a full redraw."""
import importlib.util
import os
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile


DRIVER = r"""
/* The first pixel of every row is opaque, so a zero sentinel records actual writes, not the
 * width of dirtyBand(). Restore skipped pixels before comparing the entire frame. */
static unsigned excess = 0;

static void run(int sw, int sh, int pw, int ph, int clip, bool change_filter)
{
    IOMobileFramebuffer fb, ref;
    for (auto *f : {&fb, &ref}) {
        f->fWidth = sw;
        f->fHeight = sh;
        f->fPanelWidth = pw;
        f->fPanelHeight = ph;
        f->fRowBytes = pw * 4;
        f->fColumn = IONew(uint32_t, pw);
        f->fColumnWeight = IONew(uint16_t, pw);
        if (sh == 2622) f->islandMask(&f->fIsland, pw, ph);
    }
    std::vector<uint32_t> image((sw + 4) * (sh + 2)), expected(pw * ph), saved(ph);
    MiniIOSurface surf = {};
    surf.buf = (uint8_t *)image.data();
    surf.info = {(uint32_t)sw + 4, (uint32_t)sh + 2, (uint32_t)(sw + 4) * 4, FOURCC('B','G','R','A')};
    int32_t src[4] = {2, 1, sw, sh}, dst[4] = {0, -clip, sw, sh + 2 * clip};
    int py0 = -clip * ph / sh, py1 = (sh + clip) * ph / sh;
    std::vector<uint32_t> scan[2], shadow[2];
    std::vector<bool> stale[2];
    const int mx = sh == 2622 ? 390 : 3, my = sh == 2622 ? 36 : 0;
    const int mw = 25, mh = sh == 2622 ? 124 : ph;
    fb_pixel_mirror mirror = {nullptr, mx, my, mw, (uint32_t)mh};
    fb.fTestMirror = &mirror;
    flip = {};
    flip.ready = true;
    flip.rows = flip.stale1 = ph;
    flip.band0 = INT32_MAX;
    flip.band1 = INT32_MIN;
    for (int i = 0; i < 2; i++) {
        scan[i].resize(pw * ph);
        shadow[i].resize(mw * mh);
        stale[i].resize(sh, true);
        flip.va[i] = (uint8_t *)scan[i].data();
    }
    unsigned color = 0, sparse_rows = 0, sparse_need = 0;
    auto paint = [&](int first, int last) {
        fill_band(&surf, first + 1, last + 1, 0xff001100u + (++color * 0x1715u) % 0x900000u);
        for (int r = first; r < last; r++) stale[0][r] = stale[1][r] = true;
    };
    auto step = [&](const char *label, bool sparse = false) {
        int target = flip.shown ^ 1;
        mirror.pixels = shadow[target].data();
        fb.fBase = flip_target(fb.fBase);
        for (int y = 0; y < ph; y++) {
            saved[y] = scan[target][pw * y];
            scan[target][pw * y] = 0;
        }
        gNowNs += 30 * NSEC_PER_MSEC;
        fb.drawLayer(&surf, src, dst);
        bool drew = flip.drew;
        for (int y = 0; y < ph; y++) {
            bool written = scan[target][pw * y] != 0;
            if (!written) scan[target][pw * y] = saved[y];
            if (!sparse) continue;
            int64_t at = sample_at(y - py0, sh, py1 - py0);
            unsigned r = at >> 8;
            bool need = stale[target][r] || ((at & 255) != 0 && stale[target].at(r + 1));
            sparse_rows += written;
            sparse_need += need;
            assert(!need || written);
            excess += written && !need;
        }
        if (drew) stale[target].assign(sh, false);
        flip_present();
        compute_expected(&ref, &surf, src, dst, (uint8_t *)expected.data());
        for (int y = 0; y < mh; y++) {
            const uint32_t *under = shadow[flip.shown].data() + y * mw;
            int start = (my + y) * pw + mx;
            if (memcmp(under, expected.data() + start, mw * 4)) {
                fprintf(stderr, "%s: stale shadow at %d\n", label, my + y);
                exit(1);
            }
            for (int x = 0; x < mw; x++) {
                if (drew) scan[target][start + x] = fb_pixel_src_over_opaque(under[x], 0x80241408u);
                expected[start + x] = fb_pixel_src_over_opaque(expected[start + x], 0x80241408u);
            }
        }
        if (scan[flip.shown] != expected) {
            fprintf(stderr, "%s: incremental image differs from full redraw\n", label);
            exit(1);
        }
    };
    gFilter = 2;
    fFilterFrame = true;
    paint(0, sh);
    step("cold");
    paint(0, 1);
    step("other slot");
    paint(sh - 1, sh);
    step("last row", true);
    step("unchanged");
    for (int i = 0; i < 5; i++) {
        for (int r = i; r < sh; r += 31) paint(r, r + 1);
        step("scroll sparse stripes", true);
    }
    printf("%d -> %d, clip %d: %u sparse rows drawn, %u sampled\n", sh, ph, clip, sparse_rows, sparse_need);
    fflush(stdout);
    paint(0, sh);
    step("whole frame");
    if (change_filter) {
        fFilterFrame = false;
        step("same image, nearest");
        paint(2, 4);
        step("nearest other slot");
        fFilterFrame = true;
        step("same image, bilinear");
        paint(4, 5);
        step("bilinear other slot");
    }
    for (auto *f : {&fb, &ref}) {
        free(f->fColumn);
        free(f->fColumnWeight);
        free(f->fRowChanged);
        free(f->fRowHash);
        free(f->fBlendRow);
        free(f->fIsland.cover);
        free(f->fIslandRow[0]);
    }
}

int main()
{
    run(1206, 2622, 1156, 2510, 0, false);
    run(64, 37, 56, 37, 0, false);  // integral vertical samples, horizontal filtering
    run(64, 37, 56, 85, 3, false);  // clipped enlargement
    run(64, 37, 56, 85, 0, true);   // clamped first and last samples
    if (excess) {
        fprintf(stderr, "redrew %u panel rows with no changed source samples\n", excess);
        return 1;
    }
    puts("PASS: exact dirty rows, double-buffered scanout and overlay match full redraw");
    return 0;
}
"""


def main() -> None:
    spec = importlib.util.spec_from_file_location("flip_rows", Path(__file__).with_name("test-fb-flip-rows.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    harness = mod.FB_HARNESS.split("int main(void) {", 1)[0]
    code = mod.render_fb_harness(harness, mod.ROWS_INC.read_text(),
                                 mod.extract_dpu_copy_rows(mod.DPU_SCALE_INC.read_text()))
    flags = ["-std=c++17", "-O2", "-pthread", f"-I{mod.ROWS_INC.parent}"]
    if sys.platform != "darwin":
        flags.append("-D__unused=__attribute__((unused))")
    if sys.platform != "win32":
        flags += ["-fsanitize=address,undefined", "-fno-omit-frame-pointer", "-fno-sanitize-recover=all"]
    with tempfile.TemporaryDirectory(prefix="fb-filter-rows-") as tmp:
        src = Path(tmp) / "test.cpp"
        exe = Path(tmp) / ("test.exe" if sys.platform == "win32" else "test")
        src.write_text(code + DRIVER)
        compiler = os.environ.get("CXX") or ("g++" if os.name == "nt" else "c++")
        cxx = [compiler] if os.name == "nt" and Path(compiler).is_file() else shlex.split(compiler)
        subprocess.run([*cxx, *flags, str(src), "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    main()
