#!/usr/bin/env python3
"""Compile the real Metal no-copy admission code for the K90 video sizes.

The host stand-in begins where the Objective-C allocation would start. A
successful test proves the driver reaches the import/copy path, not that a
given GPU allocation succeeds or that the phone no longer flashes.
"""
import os
from pathlib import Path
import re
import shlex
import subprocess
import tempfile

DRIVER = Path(__file__).resolve().parents[2] / "tools/userland-driver"


def admission():
    source = (DRIVER / "annibalemetal_device_caps.inc").read_text(encoding="utf-8")
    start = source.index("- (id)newBufferWithBytesNoCopy:")
    body = source[source.index("\n{", start) + 2:source.index("\n}", start)]
    guard, allocate = body.split("return [[AnnibaleMetalBuffer alloc]")
    if not re.search(r"bytes:bytes\s+length:length\s+deallocator:deallocator\];\s*$", allocate):
        raise ValueError("review no-copy arguments and host boundary")
    # Translate only the Objective-C getter. Use the advertised production
    # value for the C fixture and verify it against the kernel's ceiling.
    getter = re.search(
        r"- \(uint64_t\)maxBufferLengthInternal\s*\{\s*return\s+(\d+)ULL\s*<<\s*(\d+);\s*\}",
        source,
    )
    gpu = DRIVER.parents[1] / "xnu/files/iokit/Kernel/AnnibaleGPU.cpp"
    kernel = re.search(r"^#define\s+GPU_BUFFER_MAX\s+\((\d+)u\s*<<\s*(\d+)\)",
                       gpu.read_text(encoding="utf-8"), re.M)
    if not getter or not kernel or getter.groups() != kernel.groups():
        raise ValueError("review driver and GPU buffer limits")
    selector = "[self maxBufferLengthInternal]"
    if guard.count(selector) != 1:
        raise ValueError("review Metal device getter")
    cap = int(getter[1]) << int(getter[2])
    return f"#define DEVICE_LIMIT {cap}ULL\n", guard.replace(selector, "reported_limit")


PREFIX = r"""
#include <assert.h>
#include <stdio.h>
#include <stdint.h>
#include <stddef.h>
#define nil 0
typedef size_t NSUInteger;
#define NSUIntegerMax SIZE_MAX
static NSUInteger reported_limit = DEVICE_LIMIT;
static unsigned requests;
static void rw_print(const char *fmt, ...) { (void)fmt; }
static int attempt(void *bytes, NSUInteger length, NSUInteger options) {
"""

CASES = r"""
    ++requests; /* The test stops at allocation, not at GPU submission. */
    return 1;
}

int main(void)
{
    static const struct shape { unsigned rows; size_t span, allocation; } cases[] = {
        {3170, 18259200, 0x116c000},
        {3122, 17982720, 0x1128000},
        {3200, 18432000, 0x1194000},
    };
    /* No dereference in this guard; the AIR test separately uses real buffers. */
    unsigned char token = 0;
    const size_t cap = DEVICE_LIMIT;
    assert(cap == (size_t)256 << 20);
    assert(!attempt(NULL, 4096, 0) && !attempt(&token, 0, 0));
    assert(!attempt(&token, cap + 1, 0) && !attempt(&token, SIZE_MAX, 0));
    assert(!attempt(&token, SIZE_MAX - 4094, 0));
    /* A non-aligned ceiling distinguishes raw length from rounded length. */
    reported_limit = cap - 1;
    assert(!attempt(&token, cap - 1, 0));
    reported_limit = cap;
    assert(!requests);
    assert(attempt(&token, 1, 0) && attempt(&token, 16 << 20, 0));
    unsigned refused = 0;
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        const struct shape *s = &cases[i];
        assert(s->span == (size_t)5760 * s->rows);
        assert(((s->span + 16383) & ~(size_t)16383) == s->allocation);
        if (!attempt(&token, s->allocation, 0)) {
            fprintf(stderr, "refused 1440x%u (%zu bytes)\n", s->rows, s->allocation);
            ++refused;
        }
    }
    if (refused) return 1;
    assert(attempt(&token, 18 << 20, 0));
    assert(attempt(&token, cap - 1, 0) && attempt(&token, cap, 0));
    assert(requests == 8);
    return 0;
}
"""


def main():
    cc = shlex.split(os.environ.get("CC", "gcc" if os.name == "nt" else "clang"))
    san = [] if os.name == "nt" else ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"]
    with tempfile.TemporaryDirectory(prefix="metal-nocopy-") as d:
        src = Path(d) / "video.c"
        exe = src.with_suffix(".exe" if os.name == "nt" else "")
        limits, guard = admission()
        src.write_text(limits + PREFIX + guard + CASES, encoding="utf-8")
        subprocess.run([*cc, "-std=c11", "-Wall", "-Wextra", "-Werror", "-O2",
                        *san, str(src), "-o", str(exe)], check=True)
        subprocess.run([str(exe)], timeout=10, check=True)
    print("PASS: Metal video frame lengths, page padding, device limit and oversize rejection")


if __name__ == "__main__":
    main()
