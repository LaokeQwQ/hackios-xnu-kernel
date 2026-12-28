#!/usr/bin/env python3
"""Compile the production IOSurface pitch policy without requiring Metal.

Substitute a caller-supplied superclass answer. Exercise the format and usage
switch and its early copy predicate, not the GPU copy or backing reuse.
"""
import os
from pathlib import Path
import shlex
import subprocess
import tempfile

DRIVER = Path(__file__).resolve().parents[2] / "tools/userland-driver/annibalemetal_texture.inc"


def methods(source):
    code = []
    for method, name in (("iosurfaceReadOnlyTextureAlignmentBytes", "surface"),
                         ("deviceLinearReadOnlyTextureAlignmentBytes", "linear")):
        marker = "- (NSUInteger)" + method + "\n"
        assert source.count(marker) == 1
        body = source.split(marker)[1].split("\n}", 1)[0] + "\n}"
        inherited = f"[super {method}]"
        assert body.count(inherited) == 1
        code.append(f"static size_t {name}(size_t inherited)\n" + body.replace(inherited, "inherited"))
    # The rotated import has a different plane and never takes this route.
    plane = source.index("if (ann_surface_plane(s, p,")
    direct = source.index("texture = ann_texture_for_surface(", plane)
    policy = source.index("NSUInteger row_align", plane, direct)
    copy = source.index("copy = rw_surface_through_copy(", policy, direct)
    reuse = source.index("copy = rw_surface_through_copy(", copy + 1, direct)
    assert "&took, allocation_base)" in source[copy:reuse] and "return copy;" in source[copy:reuse]
    # Keep the driver's local alignment calculation and actual if statement.
    code.append("static int via_copy(struct plane took, struct shape shape) {\n"
                + source[policy:copy] + "return 1;\n    }\n    return 0;\n}")
    return "\n".join(code)


PREFIX = r"""
#include <assert.h>
#include <stddef.h>
#define MAX(a,b) ((a) > (b) ? (a) : (b))
typedef size_t NSUInteger;
struct plane { unsigned rowBytes, offset; };
struct shape { unsigned pixel_format, usage; };
enum { MTLTextureUsageShaderRead = 1, MTLTextureUsageShaderWrite = 2, MTLTextureUsageRenderTarget = 4 };
/* Distinct switch labels only; no Metal SDK or numeric format ABI needed. */
enum {
    MTLPixelFormatBGRA8Unorm, MTLPixelFormatRG32Uint, MTLPixelFormatRG32Sint, MTLPixelFormatRG32Float,
    MTLPixelFormatRGBA16Unorm, MTLPixelFormatRGBA16Snorm, MTLPixelFormatRGBA16Uint,
    MTLPixelFormatRGBA16Sint, MTLPixelFormatRGBA16Float,
    MTLPixelFormatRGBA32Uint, MTLPixelFormatRGBA32Sint, MTLPixelFormatRGBA32Float
};
"""
CASES = r"""
int main(void) {
    assert(surface(1) == 16 && surface(16) == 16);
    assert(surface(32) == 32 && surface(64) == 64);
    assert(linear(1) == 64 && linear(16) == 64 && linear(128) == 128);
    const struct shape readonly = {MTLPixelFormatBGRA8Unorm, MTLTextureUsageShaderRead};
    struct example { unsigned width, pitch, offset; int copied; };
    const struct example images[] = {
        {1206, 4832, 0, 1}, /* ScreenshotServices */
        {308, 1248, 0, 1},  /* dialer barcode */
        {40, 160, 0, 1}, {72, 288, 0, 1}, {52, 208, 0, 1},
        {1206, 4864, 0, 0}, {1206, 4864, 16, 1}, {1206, 4864, 64, 0}
    };
    for (size_t i = 0; i < sizeof(images) / sizeof(images[0]); ++i) {
        const struct example v = images[i];
        assert(v.pitch >= v.width * 4 && v.pitch % surface(16) == 0);
        assert(via_copy((struct plane){v.pitch, v.offset}, readonly) == v.copied);
    }
    /* #65: explicit image writes and unspecified usage need 16 texels
     * per row (minimum 64 B). Offsets stay 64-byte aligned for all formats. */
    const struct { unsigned format, image_pitch; } formats[] = {
        {MTLPixelFormatBGRA8Unorm, 64},
        {MTLPixelFormatRG32Uint, 128}, {MTLPixelFormatRG32Sint, 128}, {MTLPixelFormatRG32Float, 128},
        {MTLPixelFormatRGBA16Unorm, 128}, {MTLPixelFormatRGBA16Snorm, 128},
        {MTLPixelFormatRGBA16Uint, 128}, {MTLPixelFormatRGBA16Sint, 128}, {MTLPixelFormatRGBA16Float, 128},
        {MTLPixelFormatRGBA32Uint, 256}, {MTLPixelFormatRGBA32Sint, 256}, {MTLPixelFormatRGBA32Float, 256}
    };
    const struct { unsigned flags, image; } usages[] = {
        {0, 1}, {MTLTextureUsageShaderRead, 0}, {MTLTextureUsageShaderWrite, 1},
        {MTLTextureUsageShaderRead | MTLTextureUsageShaderWrite, 1},
        {MTLTextureUsageRenderTarget, 0}, {MTLTextureUsageRenderTarget | MTLTextureUsageShaderWrite, 1}
    };
    for (size_t f = 0; f < sizeof(formats) / sizeof(formats[0]); ++f) {
        for (size_t u = 0; u < sizeof(usages) / sizeof(usages[0]); ++u) {
            struct shape shape = {formats[f].format, usages[u].flags};
            unsigned alignment = usages[u].image ? formats[f].image_pitch : 64;
            for (unsigned pitch = 64; pitch <= 320; pitch += 64) {
                int copy = pitch % alignment != 0;
                assert(via_copy((struct plane){pitch, 0}, shape) == copy);
                assert(via_copy((struct plane){pitch, 64}, shape) == copy);
                assert(via_copy((struct plane){pitch, 16}, shape));
            }
        }
    }
    return 0;
}
"""


def main():
    with tempfile.TemporaryDirectory() as tmp:
        source = Path(tmp) / "surface.c"
        exe = source.with_suffix(".exe")
        source.write_text(PREFIX + methods(DRIVER.read_text(encoding="utf-8")) + CASES, encoding="utf-8")
        subprocess.run([*shlex.split(os.environ.get("CC", "cc")), "-std=c11", "-Wall", "-Wextra", "-Werror",
                        str(source), "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True, timeout=10)
    print("PASS: 8 IOSurface examples, 12 formats x 6 usages x 5 pitches x 3 offsets, both alignment queries")


if __name__ == "__main__":
    main()
