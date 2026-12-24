#!/usr/bin/env python3
"""Compile the production read-only pitch policy without requiring Metal.

Substitute a caller-supplied superclass answer. Exercise the exact predicate
selecting the copy before direct A830 import, not the GPU copy itself.
"""
import os
from pathlib import Path
import re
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
    route = re.search(r"if \((took\.rowBytes[^\n]+)\) \{\s*copy = rw_surface_through_copy\(", source)
    assert route, "missing copy route"
    plane = source.index("if (ann_surface_plane(")
    direct = source.index("texture = ann_texture_for_surface(", plane)
    assert plane < route.start() < direct
    assert "return copy;" in source[route.end():direct]
    code.append("static int via_copy(struct plane took) { return " + route[1] + "; }")
    return "\n".join(code)


PREFIX = r"""
#include <assert.h>
#include <stddef.h>
#define MAX(a,b) ((a) > (b) ? (a) : (b))
struct plane { unsigned rowBytes, offset; };
"""
CASES = r"""
int main(void) {
    assert(surface(1) == 16 && surface(16) == 16);
    assert(surface(32) == 32 && surface(64) == 64);
    assert(linear(1) == 64 && linear(16) == 64 && linear(128) == 128);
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
        assert(via_copy((struct plane){v.pitch, v.offset}) == v.copied);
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
    print("PASS: 8 IOSurface pitch/offset cases and both alignment queries")


if __name__ == "__main__":
    main()
