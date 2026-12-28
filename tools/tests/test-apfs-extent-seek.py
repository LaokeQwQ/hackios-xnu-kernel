#!/usr/bin/env python3
"""Compile the production APFS extent seek against a counted single-leaf B-tree."""
import os
from pathlib import Path
import shlex
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
APFS = ROOT / "xnu/files/bsd/miscfs/apfs"


def function(source: str, marker: str) -> str:
    start = source.index(marker)
    brace = source.index("{", start)
    depth = 0
    i = brace
    state = "code"
    while i < len(source):
        ch = source[i]
        nxt = source[i + 1] if i + 1 < len(source) else ""
        if state == "code":
            if ch == "/" and nxt == "*":
                state = "block"
                i += 2
                continue
            if ch == "/" and nxt == "/":
                state = "line"
                i += 2
                continue
            if ch == '"':
                state = "string"
            elif ch == "'":
                state = "char"
            elif ch == "{":
                depth += 1
            elif ch == "}":
                depth -= 1
                if depth == 0:
                    return source[start:i + 1]
        elif state == "block" and ch == "*" and nxt == "/":
            state = "code"
            i += 2
            continue
        elif state == "line" and ch == "\n":
            state = "code"
        elif state in ("string", "char"):
            if ch == "\\":
                i += 2
                continue
            if (state == "string" and ch == '"') or (state == "char" and ch == "'"):
                state = "code"
        i += 1
    raise ValueError(f"unterminated function: {marker}")


HARNESS = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define APFS_MAX_LEVELS 8
#define APFS_OBJ_ID_MASK 0x0fffffffffffffffULL
#define APFS_OBJ_TYPE_SHIFT 60
#define APFS_TYPE_FILE_EXTENT 8
#define APFS_J_DREC_LEN_MASK 0x3ffu
#define APFS_J_FILE_EXTENT_LEN_MASK 0x00ffffffffffffffULL
#define EXTENTS 8192
#define BS 4096ULL

struct apfs_nx { uint32_t block_size; };
struct apfs_btree { uint64_t root; };
struct apfs_vol {
    bool has_fext;
    struct apfs_btree tree, fext;
    struct apfs_nx *nx;
};
struct apfs_extent { uint64_t logical, length, phys; };
struct node { uint32_t nkeys; bool leaf; };
struct apfs_cursor {
    struct apfs_btree *tree;
    uint32_t depth;
    uint64_t node[APFS_MAX_LEVELS];
    uint64_t hash8[APFS_MAX_LEVELS];
    uint32_t index[APFS_MAX_LEVELS];
    bool done;
};
struct apfs_rec {
    const uint8_t *key, *val;
    uint16_t key_len, val_len;
    uint64_t obj_id;
    uint8_t type;
};

static uint8_t keys[EXTENTS][16];
static uint8_t vals[EXTENTS][24];
static uint16_t key_lengths[EXTENTS];
static uint32_t extent_count, node_entry_reads;
static uint64_t le64(const uint8_t *p) {
    uint64_t v = 0;
    for (unsigned i = 0; i < 8; ++i) v |= (uint64_t)p[i] << (8 * i);
    return v;
}
static uint32_t le32(const uint8_t *p) {
    uint32_t v = 0;
    for (unsigned i = 0; i < 4; ++i) v |= (uint32_t)p[i] << (8 * i);
    return v;
}
static uint64_t jkey_id(const uint8_t *p) { return le64(p) & APFS_OBJ_ID_MASK; }
static uint8_t jkey_type(const uint8_t *p) { return (uint8_t)(le64(p) >> APFS_OBJ_TYPE_SHIFT); }
static void put_le64(uint8_t *p, uint64_t v) {
    for (unsigned i = 0; i < 8; ++i) p[i] = (uint8_t)(v >> (8 * i));
}
static int node_at(struct apfs_btree *tree, uint64_t addr, const uint8_t **blk, struct node *n) {
    (void)tree;
    if (addr != 1) return EIO;
    *blk = (const uint8_t *)keys;
    *n = (struct node){ .nkeys = extent_count, .leaf = true };
    return 0;
}
static int node_entry(struct apfs_btree *tree, const struct node *n, uint32_t i,
    const uint8_t **kp, uint16_t *kl, const uint8_t **vp, uint16_t *vl) {
    (void)tree;
    if (i >= n->nkeys) return EIO;
    node_entry_reads++;
    *kp = keys[i]; *kl = key_lengths[i]; *vp = vals[i]; *vl = 24;
    return 0;
}
static int node_child_addr(struct apfs_btree *tree, const struct node *n, uint32_t i,
    uint64_t *addr, uint64_t *hash) {
    (void)tree; (void)n; (void)i; (void)addr; (void)hash;
    return EIO;
}
static int node_at_h(struct apfs_btree *tree, uint64_t addr, uint64_t hash,
    const uint8_t **blk, struct node *n) {
    (void)hash;
    return node_at(tree, addr, blk, n);
}
static int apfs_cursor_next(struct apfs_cursor *cur, struct apfs_rec *rec) {
    if (cur->done || cur->index[cur->depth] >= extent_count) {
        cur->done = true;
        return ENOENT;
    }
    uint32_t i = cur->index[cur->depth]++;
    rec->key = keys[i]; rec->key_len = key_lengths[i];
    rec->val = vals[i]; rec->val_len = 24;
    rec->obj_id = jkey_id(rec->key); rec->type = jkey_type(rec->key);
    return 0;
}
"""


TESTS = r"""
static void reset(unsigned n) {
    extent_count = n;
    node_entry_reads = 0;
    for (unsigned i = 0; i < n; ++i) {
        memset(keys[i], 0, sizeof(keys[i]));
        put_le64(keys[i], 100 | ((uint64_t)APFS_TYPE_FILE_EXTENT << APFS_OBJ_TYPE_SHIFT));
        put_le64(keys[i] + 8, (uint64_t)i * BS);
        put_le64(vals[i], BS);
        put_le64(vals[i] + 8, 100000 + (uint64_t)i * 2);
        key_lengths[i] = 16;
    }
}
static void reset_short_prefix(void) {
    extent_count = 16;
    node_entry_reads = 0;
    for (unsigned i = 0; i < 8; ++i) {
        memset(keys[i], 0, sizeof(keys[i]));
        put_le64(keys[i], 99 | ((uint64_t)3 << APFS_OBJ_TYPE_SHIFT));
        key_lengths[i] = 8; /* an inode key sorts before this stream's extents */
    }
    for (unsigned i = 0; i < 8; ++i) {
        unsigned at = i + 8;
        memset(keys[at], 0, sizeof(keys[at]));
        put_le64(keys[at], 100 | ((uint64_t)APFS_TYPE_FILE_EXTENT << APFS_OBJ_TYPE_SHIFT));
        put_le64(keys[at] + 8, (uint64_t)i * BS);
        put_le64(vals[at], BS);
        put_le64(vals[at] + 8, 100000 + (uint64_t)i * 2);
        key_lengths[at] = 16;
    }
}
int main(void) {
    struct apfs_nx nx = { .block_size = BS };
    struct apfs_vol vol = { .tree = { .root = 1 }, .nx = &nx };
    struct apfs_extent got = {0};
    int error;

    reset(EXTENTS);
    error = apfs_extent_at(&vol, 100, (uint64_t)5000 * BS + 123, &got);
    assert(error == 0 && got.logical == (uint64_t)5000 * BS && got.length == BS && got.phys == 110000);
    assert(node_entry_reads < 32); /* offset lookup stays logarithmic, not a 5001-record walk */

    reset(EXTENTS);
    assert(apfs_extent_at(&vol, 100, 0, &got) == 0 && got.logical == 0 && got.phys == 100000);
    assert(node_entry_reads < 32);
    reset(EXTENTS);
    assert(apfs_extent_at(&vol, 100, (uint64_t)(EXTENTS - 1) * BS + BS - 1, &got) == 0);
    assert(got.logical == (uint64_t)(EXTENTS - 1) * BS && got.phys == 100000 + (uint64_t)(EXTENTS - 1) * 2);
    assert(node_entry_reads < 32);

    reset_short_prefix();
    assert(apfs_extent_at(&vol, 100, (uint64_t)5 * BS + 17, &got) == 0);
    assert(got.logical == (uint64_t)5 * BS && got.phys == 100010);
    assert(node_entry_reads < 32);

    reset(1);
    key_lengths[0] = 8; /* a file-extent key must carry the logical offset */
    assert(apfs_extent_at(&vol, 100, 0, &got) == EIO);
    reset(1);
    put_le64(keys[0] + 8, UINT64_MAX - (BS - 1));
    assert(apfs_extent_at(&vol, 100, UINT64_MAX - (BS - 1), &got) == EIO);
    reset(1);
    nx.block_size = 0;
    assert(apfs_extent_at(&vol, 100, 0, &got) == EIO);

    puts("PASS: APFS extent offset seek, boundaries, malformed keys and overflow");
    return 0;
}
"""


def main() -> None:
    source = (APFS / "apfs_lib.c").read_text(encoding="utf-8")
    seek_target = source[source.index("struct seek_target {"):source.index("/* Below 0:", source.index("struct seek_target {"))]
    pieces = [
        HARNESS,
        seek_target,
        function(source, "static int\nseek_cmp("),
        function(source, "static int\nseek_to("),
        function(source, "int\napfs_seek("),
        (APFS / "apfs_lib_extent.inc").read_text(encoding="utf-8"),
        TESTS,
    ]
    with tempfile.TemporaryDirectory(prefix="apfs-extent-seek-") as directory:
        cfile = Path(directory) / "test.c"
        binary = Path(directory) / ("test.exe" if os.name == "nt" else "test")
        cfile.write_text("\n".join(pieces), encoding="utf-8")
        cc = shlex.split(os.environ.get("CC", "cc"))
        subprocess.run([*cc, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", str(cfile), "-o", str(binary)], check=True)
        subprocess.run([str(binary)], check=True, timeout=30)


if __name__ == "__main__":
    main()
