#!/usr/bin/env python3
"""Exercise production APFS extent seeking over a small multi-level tree model."""
import os
from pathlib import Path
import shlex
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
APFS = ROOT / "xnu/files/bsd/miscfs/apfs"
KERNEL = ROOT / "xnu/files/bsd/miscfs/apfs/apfs_lib.c"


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
#define APFS_J_FILE_EXTENT_LEN_MASK 0x00ffffffffffffffULL
#define BS 4096ULL
#define NODE_CAPACITY 32
#define MODEL_NODES 7

struct apfs_nx { uint32_t block_size; };
struct apfs_btree { uint64_t root; };
struct apfs_vol {
    bool has_fext;
    struct apfs_btree tree, fext;
    struct apfs_nx *nx;
};
struct apfs_extent { uint64_t logical, length, phys; };
struct model_entry {
    uint8_t key[16];
    uint8_t value[24];
    uint16_t key_len, value_len;
};
struct model_node {
    uint64_t addr;
    bool leaf;
    uint32_t nkeys;
    struct model_entry entries[NODE_CAPACITY];
};
struct node {
    struct model_node *model;
    uint32_t nkeys;
    bool leaf;
};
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
static struct model_node models[MODEL_NODES];
static uint32_t visits[32];

static uint64_t le64(const uint8_t *p) {
    uint64_t value = 0;
    for (unsigned i = 0; i < 8; ++i) value |= (uint64_t)p[i] << (8 * i);
    return value;
}
static uint64_t jkey_id(const uint8_t *p) { return le64(p) & APFS_OBJ_ID_MASK; }
static uint8_t jkey_type(const uint8_t *p) { return (uint8_t)(le64(p) >> APFS_OBJ_TYPE_SHIFT); }
static void put_le64(uint8_t *p, uint64_t value) {
    for (unsigned i = 0; i < 8; ++i) p[i] = (uint8_t)(value >> (8 * i));
}

static struct model_node *model_at(uint64_t addr) {
    for (unsigned i = 0; i < MODEL_NODES; ++i) {
        if (models[i].addr == addr) return &models[i];
    }
    return NULL;
}

static int node_at(struct apfs_btree *tree, uint64_t addr, const uint8_t **blk, struct node *n) {
    struct model_node *model = model_at(addr);
    (void)tree;
    if (model == NULL) return EIO;
    visits[addr % 32]++;
    *blk = (const uint8_t *)model;
    *n = (struct node){ .model = model, .nkeys = model->nkeys, .leaf = model->leaf };
    return 0;
}

static int node_at_h(struct apfs_btree *tree, uint64_t addr, uint64_t hash8,
    const uint8_t **blk, struct node *n) {
    /* This model is an un-hashed physical tree; it does not emulate sealed-node hashes. */
    (void)hash8;
    return node_at(tree, addr, blk, n);
}

static int node_entry(struct apfs_btree *tree, const struct node *n, uint32_t i,
    const uint8_t **key, uint16_t *key_len, const uint8_t **value, uint16_t *value_len) {
    struct model_entry *entry;
    (void)tree;
    if (n->model == NULL || i >= n->nkeys) return EIO;
    entry = &n->model->entries[i];
    *key = entry->key;
    *key_len = entry->key_len;
    *value = entry->value;
    *value_len = entry->value_len;
    return 0;
}

static int node_child_addr(struct apfs_btree *tree, const struct node *n, uint32_t i,
    uint64_t *addr, uint64_t *hash8) {
    const uint8_t *key, *value;
    uint16_t key_len, value_len;
    int error = node_entry(tree, n, i, &key, &key_len, &value, &value_len);
    (void)key;
    (void)key_len;
    if (error != 0 || n->leaf || value == NULL || value_len < 8) return EIO;
    *addr = le64(value);
    if (hash8 != NULL) *hash8 = 0;
    return 0;
}

static void init_node(unsigned slot, uint64_t addr, bool leaf) {
    models[slot].addr = addr;
    models[slot].leaf = leaf;
    models[slot].nkeys = 0;
}

static void add_extent(struct model_node *node, uint64_t id, uint64_t off) {
    struct model_entry *entry = &node->entries[node->nkeys++];
    assert(node->leaf && node->nkeys <= NODE_CAPACITY);
    memset(entry, 0, sizeof(*entry));
    put_le64(entry->key, id);
    put_le64(entry->key + 8, off);
    put_le64(entry->value, BS);
    put_le64(entry->value + 8, id * 1000 + (off / BS) * 2);
    entry->key_len = 16;
    entry->value_len = 16;
}

static void add_child(struct model_node *node, uint64_t id, uint64_t off, uint64_t addr) {
    struct model_entry *entry = &node->entries[node->nkeys++];
    assert(!node->leaf && node->nkeys <= NODE_CAPACITY);
    memset(entry, 0, sizeof(*entry));
    put_le64(entry->key, id);
    put_le64(entry->key + 8, off);
    put_le64(entry->value, addr);
    entry->key_len = 16;
    entry->value_len = 8;
}

static void add_range(struct model_node *node, uint64_t id, uint64_t first, uint64_t last) {
    for (uint64_t at = first; at <= last; ++at) add_extent(node, id, at * BS);
}

static void reset_fixture(void) {
    memset(models, 0, sizeof(models));
    memset(visits, 0, sizeof(visits));
    /* Seven nodes: root -> two internal nodes -> four 20–24-record leaves. */
    init_node(0, 1, false);
    init_node(1, 2, false);
    init_node(2, 3, false);
    init_node(3, 10, true);
    init_node(4, 11, true);
    init_node(5, 20, true);
    init_node(6, 21, true);

    add_range(&models[3], 100, 0, 9);
    add_range(&models[3], 101, 0, 13);
    add_range(&models[4], 101, 14, 23);
    add_range(&models[4], 102, 0, 13);
    add_range(&models[5], 102, 15, 23); /* logical block 14 is a deliberate hole */
    add_range(&models[5], 103, 0, 14);
    add_range(&models[6], 103, 15, 23);
    add_range(&models[6], 104, 0, 14);

    add_child(&models[1], 100, 0, 10);
    add_child(&models[1], 101, 14 * BS, 11);
    add_child(&models[2], 102, 15 * BS, 20);
    add_child(&models[2], 103, 15 * BS, 21);
    add_child(&models[0], 100, 0, 2);
    add_child(&models[0], 102, 15 * BS, 3);
}

"""

STUBS = r"""
static int seek_to(struct apfs_btree *tree, const struct seek_target *target,
    struct apfs_cursor *cur) {
    (void)tree; (void)target; (void)cur;
    assert(!"non-fext path must remain unreachable in this fixture");
    return EIO;
}

static int apfs_seek(struct apfs_btree *tree, uint64_t id, uint8_t type,
    struct apfs_cursor *cur) {
    (void)tree; (void)id; (void)type; (void)cur;
    assert(!"non-fext path must remain unreachable in this fixture");
    return EIO;
}
"""


TESTS = r"""
static uint64_t expected_phys(uint64_t id, uint64_t block) { return id * 1000 + block * 2; }

static void expect_extent(struct apfs_vol *vol, uint64_t id, uint64_t off,
    uint64_t logical, uint64_t phys) {
    struct apfs_extent got = {0};
    int error = apfs_extent_at(vol, id, off, &got);
    assert(error == 0);
    assert(got.logical == logical && got.length == BS && got.phys == phys);
}

int main(void) {
    struct apfs_nx nx = { .block_size = BS };
    struct apfs_vol vol = { .has_fext = true, .fext = { .root = 1 }, .nx = &nx };
    struct apfs_cursor cur;
    struct apfs_extent got = {0};

    reset_fixture();
    assert(fext_seek(&vol.fext, 100, 5 * BS, &cur) == 0);
    assert(cur.depth == 2 && cur.node[0] == 1 && cur.node[1] == 2 && cur.node[2] == 10);
    assert(cur.index[2] == 5); /* root -> internal -> leaf, not a synthetic single leaf */

    expect_extent(&vol, 100, 9 * BS + BS - 1, 9 * BS, expected_phys(100, 9));
    expect_extent(&vol, 101, 13 * BS + BS - 1, 13 * BS, expected_phys(101, 13));
    expect_extent(&vol, 101, 14 * BS, 14 * BS, expected_phys(101, 14));
    expect_extent(&vol, 102, 13 * BS + BS - 1, 13 * BS, expected_phys(102, 13));
    expect_extent(&vol, 102, 15 * BS, 15 * BS, expected_phys(102, 15));
    expect_extent(&vol, 103, 14 * BS, 14 * BS, expected_phys(103, 14));
    expect_extent(&vol, 103, 15 * BS, 15 * BS, expected_phys(103, 15));
    expect_extent(&vol, 104, 14 * BS + BS - 1, 14 * BS, expected_phys(104, 14));

    /* The hole at file 102 block 14 forces cursor-next across leaf, internal, root, internal, leaf. */
    memset(visits, 0, sizeof(visits));
    assert(apfs_extent_at(&vol, 102, 14 * BS, &got) == ENOENT);
    assert(visits[1] && visits[2] && visits[3] && visits[11] && visits[20]);

    /* Other stream IDs and end-of-tree must not be consumed as this stream's extents. */
    assert(apfs_extent_at(&vol, 99, 0, &got) == ENOENT);
    assert(apfs_extent_at(&vol, 100, 10 * BS, &got) == ENOENT);
    assert(apfs_extent_at(&vol, 104, 15 * BS, &got) == ENOENT);

    /* Malformed separator, leaf value, and child address propagate an I/O error. */
    reset_fixture();
    models[0].entries[0].key_len = 8;
    assert(apfs_extent_at(&vol, 100, 0, &got) == EIO);
    reset_fixture();
    models[3].entries[0].value_len = 8;
    assert(apfs_extent_at(&vol, 100, 0, &got) == EIO);
    reset_fixture();
    put_le64(models[0].entries[0].value, 31);
    assert(apfs_extent_at(&vol, 100, 0, &got) == EIO);

    /* Invalid extent metadata: zero length, unaligned logical offset, overflow, and zero block size. */
    reset_fixture();
    put_le64(models[3].entries[0].value, 0);
    assert(apfs_extent_at(&vol, 100, 0, &got) == EIO);
    reset_fixture();
    put_le64(models[3].entries[1].key + 8, BS + 1);
    assert(apfs_extent_at(&vol, 100, BS + 1, &got) == EIO);
    reset_fixture();
    put_le64(models[6].entries[23].key + 8, UINT64_MAX - (BS - 1));
    assert(apfs_extent_at(&vol, 104, UINT64_MAX - (BS - 1), &got) == EIO);
    reset_fixture();
    nx.block_size = 0;
    assert(apfs_extent_at(&vol, 100, 0, &got) == EIO);

    /* An empty root is a clean end-of-tree, not a malformed node. */
    reset_fixture();
    models[0].nkeys = 0;
    assert(fext_seek(&vol.fext, 100, 0, &cur) == 0 && cur.done);
    assert(apfs_extent_at(&vol, 100, 0, &got) == ENOENT);

    puts("PASS: production fext seek/cursor over root-internal-leaf physical tree model");
    return 0;
}
"""


def main() -> None:
    kernel = KERNEL.read_text(encoding="utf-8")
    extent = (APFS / "apfs_lib_extent.inc").read_text(encoding="utf-8")
    target_start = kernel.index("struct seek_target {")
    target_end = kernel.index("/* Below 0:", target_start)
    iter_start = extent.index("struct ext_iter {")
    iter_end = extent.index("static int\nfext_seek(", iter_start)
    pieces = [
        HARNESS,
        kernel[target_start:target_end],
        STUBS,
        extent[iter_start:iter_end],
        function(kernel, "int\napfs_cursor_next("),
        function(extent, "static int\nfext_seek("),
        function(extent, "static int\next_begin("),
        function(extent, "static int\next_next("),
        function(extent, "int\napfs_extent_at("),
        TESTS,
    ]
    with tempfile.TemporaryDirectory(prefix="apfs-extent-tree-seek-") as directory:
        cfile = Path(directory) / "test.c"
        binary = Path(directory) / ("test.exe" if os.name == "nt" else "test")
        cfile.write_text("\n".join(pieces), encoding="utf-8")
        cc = shlex.split(os.environ.get("CC", "cc"))
        subprocess.run([*cc, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", str(cfile), "-o", str(binary)], check=True)
        subprocess.run([str(binary)], check=True, timeout=30)


if __name__ == "__main__":
    main()
