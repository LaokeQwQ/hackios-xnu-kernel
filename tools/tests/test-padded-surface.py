#!/usr/bin/env python3
"""Check IOSurface tail ownership and optional AIR symbol selection with modeled IO and dyld."""
from pathlib import Path
import subprocess
import tempfile

DRIVER = Path(__file__).resolve().parents[1] / "userland-driver"

HARNESS = r'''
#include <assert.h>
#include <dispatch/dispatch.h>
#include <dlfcn.h>
#include <mach/vm_page_size.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "annibale_drawable.h"

/* Model the K90 kernel's 16 KiB pages independently of the test host. */
#define vm_kernel_page_mask 16383ULL
struct rwa_texture { int unused; } regular, padded;
static struct ann_surface described;
static unsigned checks, calls, lookups;
static bool old_library, missing_base, refuse;
#define ann_say(...) ((void)0)
static io_connect_t ann_shared_connection(void) { return 1; }
int ann_surface_describe(io_connect_t c, uint32_t id, struct ann_surface *out,
                         char *why, size_t n) {
    (void)c; (void)id; (void)why; (void)n;
    *out = described;
    return 0;
}
static struct rwa_texture *ordinary_import(struct rwa_device *d, const struct ann_texture_shape *s,
    int id, unsigned offset, unsigned pitch, char *why, size_t n) {
    (void)d; (void)s; (void)id; (void)offset; (void)pitch; (void)why; (void)n;
    ++calls;
    return &regular;
}
static struct rwa_texture *padded_import(struct rwa_device *d, const struct ann_texture_shape *s,
    int id, unsigned offset, unsigned pitch, char *why, size_t n) {
    (void)d; (void)why; (void)n;
    assert(id == 121 && !offset && pitch == 4864 && s->width == 1206 && s->height == 2622);
    ++calls;
    return refuse ? NULL : &padded;
}
static void *symbol(void *handle, const char *name) {
    assert(handle == &regular);
    ++lookups;
    if (!strcmp(name, "rwa_texture_from_surface")) return missing_base ? NULL : ordinary_import;
    assert(!strcmp(name, "rwa_texture_from_padded_surface"));
    return old_library ? NULL : padded_import;
}
#define dlopen(path, flags) (&regular)
#define dlsym symbol
@PRODUCTION@

#define CHECK(result, ...) do { \
    struct ann_surface s = { .surface=121, .size=12753408, .rowBytes=4864, \
        .width=1206, .height=2622, .pixelFormat='BGRA' }; \
    struct ann_texture_shape t = {80,2,1206,2622,1,1,1,1,5}; \
    described=s; described.size=12763136; \
    unsigned long plane=0; int client=-1; char why[128]; calls=0; \
    __VA_ARGS__; \
    assert(ann_texture_for_surface(NULL,&s,plane,&t,&client,why,sizeof(why)) == (result)); \
    assert(!client && calls == ((result) || refuse ? 1u : 0u)); \
    ++checks; \
} while (0)

int main(int argc, char **argv) {
    assert(argc == 2);
    old_library = !strcmp(argv[1], "old");
    missing_base = !strcmp(argv[1], "missing");
    assert(ann_import_available() == !missing_base);
    if (old_library) {
        CHECK(&regular);
    } else if (missing_base) {
        CHECK(NULL);
    } else {
        CHECK(&padded);
        CHECK(&padded, t.usage=0);
        CHECK(&padded, t.pixel_format=81; t.usage=7);
        CHECK(&padded, s.pixelFormat=described.pixelFormat='l10r'; t.pixel_format=94; t.usage=4);
        CHECK(&regular, t.usage=1);
        CHECK(&regular, t.pixel_format=550);
        CHECK(&regular, t.pixel_format=94);
        CHECK(&regular, s.pixelFormat=described.pixelFormat='RGBA'; t.pixel_format=70);
        CHECK(&regular, plane=1);
        CHECK(&regular, s.planes=described.planes=1);
        CHECK(&regular, s.offset=64);
        CHECK(&regular, described.offset=64);
        CHECK(&regular, described.surface++);
        CHECK(&regular, described.width--);
        CHECK(&regular, described.height--);
        CHECK(&regular, described.rowBytes+=64);
        CHECK(&regular, t.width--);
        CHECK(&regular, t.height--);
        CHECK(&regular, t.type=3);
        CHECK(&regular, t.depth=2);
        CHECK(&regular, t.array_length=2);
        CHECK(&regular, t.mip_levels=2);
        CHECK(&regular, t.sample_count=4);
        CHECK(&regular, s.size++);
        CHECK(&regular, s.size=described.size);
        CHECK(&regular, described.size--);
        CHECK(&regular, described.size+=16384);
        CHECK(&regular, s.width=described.width=t.width=1217);
        CHECK(&regular, s.rowBytes=described.rowBytes=4832; s.size=4832*2622; described.size=round_page_kernel(s.size));
        CHECK(&regular, s.height=described.height=t.height=2624; s.size=described.size);
        /* Page rounding leaves only 64 bytes here, short of three 192-byte rows. */
        CHECK(&regular, s.width=described.width=t.width=48; s.height=described.height=t.height=85;
              s.rowBytes=described.rowBytes=192; s.size=85*192; described.size=16384);
        CHECK(NULL, described.pixelFormat='l10r');
        CHECK(NULL, described.planes=1);
        CHECK(NULL, described.size=s.size-1);
        CHECK(NULL, refuse=true);
    }
    assert(lookups == 2);
    printf("padded-surface %s: %u checks PASS\n", argv[1], checks);
}
'''


def main():
    source = (DRIVER / "annibaledrawable.m").read_text()
    policy = source[source.index("static bool\nann_surface_has_padded_rows"):source.index("/* IOSurface offsets")]
    imports = source[source.index("typedef struct rwa_texture *(*ann_import_call)"):]
    with tempfile.TemporaryDirectory(prefix="padded-surface-") as tmp:
        path = Path(tmp, "test.m")
        path.write_text(HARNESS.replace("@PRODUCTION@", policy + imports))
        binary = Path(tmp, "test")
        subprocess.run(["clang", "-fblocks", "-Wall", "-Wextra", "-Werror", "-Wno-multichar",
                        "-fsanitize=address,undefined", "-I", str(DRIVER), str(path), "-o", str(binary)], check=True)
        for mode in ("old", "missing", "new"):
            subprocess.run([str(binary), mode], check=True)


if __name__ == "__main__":
    main()
