#!/usr/bin/env python3
"""Check rotation storage selection in production draw, compute and copy code without an SDK."""

import os
from pathlib import Path
import re
import subprocess
import tempfile

DRIVER = Path(__file__).resolve().parents[1] / "userland-driver"


def part(name):
    return (DRIVER / f"annibalemetal_{name}.inc").read_text(encoding="utf-8")


def decisions():
    texture = part("texture")
    blit = part("blit")
    bodies = []
    for method in ("mesaTexture", "mesaShaderTexture"):
        body = re.search(r"- \(struct rwa_texture \*\)" + method + r"\s*(\{[^{}]*\})", texture)
        if not body:
            raise AssertionError(f"cannot extract {method}")
        bodies.append("static struct rwa_texture *" + method + "(struct view v) " + body[1])
    left = blit.index("BOOL isResolve = ")
    right = blit.index("if (mesa.texture_copy_nowait", left)
    # Translate only ObjC message sends. Keep the original expressions, indices and branches.
    copy, count = re.subn(r"\[(work->textures\[[01]\]) (mesa(?:Shader)?Texture)\]",
                          r"\2(\1)", blit[left:right])
    if count != 4:
        raise AssertionError("copy/resolve path does not bind both textures twice")
    return (PREFIX + "\n".join(bodies) + "\n#undef _texture\n#undef _rotationStorage\n" +
            "static void copy_pair(struct op *work, struct rwa_texture **a, struct rwa_texture **b) {\n" +
            copy + "\n*a = src; *b = dst;\n}\n" + TEST)


def check_bindings():
    for name, fragments in {
        "commandbuffer": [
            "fragment_textures[i] = [work->textures[i] mesaShaderTexture]",
            "vertex_textures[i] = [work->vertexTextures[i] mesaShaderTexture]",
            "color[i] = [work->color[i] mesaTexture]",
            "[work->resolve[i] mesaTexture]",
        ],
        "commandbuffer_submit": ["textures[i] = [work->textures[i] mesaShaderTexture]"],
        "compute_argencoder": ["[texture mesaShaderTexture]"],
        "blit": [
            "work->copyKind = RW_COPY_TEXTURE;",
            "w->copyKind = RW_BLIT_TEXTURE;",
            "mesa.texture_rotate([texture mesaTexture], [texture annibaleRotationStorage]",
        ],
    }.items():
        text = " ".join(part(name).split())
        for fragment in fragments:
            if fragment not in text:
                raise AssertionError(f"{name} no longer contains {fragment}")


PREFIX = r"""
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <assert.h>
typedef bool BOOL;
enum { RW_COPY_TEXTURE, RW_BLIT_TEXTURE };
struct rwa_texture { unsigned w, h; };
struct view { struct rwa_texture *logical, *physical; };
struct op { int copyKind; struct view textures[2]; };
#define _texture v.logical
#define _rotationStorage v.physical
"""

TEST = r"""
int main(void) {
    struct rwa_texture logical[2] = {{64, 13}, {92, 21}};
    struct rwa_texture physical[2] = {{13, 64}, {21, 92}};
    for (unsigned mask = 0; mask < 4; ++mask) {
        struct op op = {0};
        struct rwa_texture *expected[2];
        for (unsigned i = 0; i < 2; ++i) {
            bool rotated = (mask & (1u << i)) != 0;
            op.textures[i] = (struct view){&logical[i], rotated ? &physical[i] : NULL};
            expected[i] = rotated ? &physical[i] : &logical[i];
            assert(mesaShaderTexture(op.textures[i]) == expected[i]);
            assert(mesaTexture(op.textures[i]) == &logical[i]);
        }
        struct rwa_texture *src = NULL, *dst = NULL;
        op.copyKind = RW_COPY_TEXTURE;
        copy_pair(&op, &src, &dst);
        assert(src == expected[0] && dst == expected[1]);
        op.copyKind = RW_BLIT_TEXTURE;
        copy_pair(&op, &src, &dst);
        assert(src == &logical[0] && dst == &logical[1]);
    }
    puts("rotation storage: 4 binding combinations, explicit copy and render resolve passed");
    return 0;
}
"""


def main():
    check_bindings()
    with tempfile.TemporaryDirectory(prefix="metal-storage-") as tmp:
        src = Path(tmp) / "storage.c"
        exe = Path(tmp) / ("storage.exe" if os.name == "nt" else "storage")
        src.write_text(decisions(), encoding="utf-8")
        subprocess.run([os.environ.get("CC", "cc"), "-std=c11", "-Werror", "-Wall", "-Wextra",
                        str(src), "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    main()
