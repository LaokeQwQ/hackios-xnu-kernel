#!/usr/bin/env python3
"""Host regression tests for HyperOS 4 firmware extraction (mk-fw-wifi/bt) and UFS check clamp."""
import gzip
import importlib.util
import json
from pathlib import Path
import struct
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
TOOLS = ROOT / "tools"
UFS_C = ROOT / "xnu/files/bsd/dev/annibale/annibale_ufs.c"
UFS_RW = ROOT / "xnu/files/bsd/dev/annibale/annibale_ufs_rw.inc"


def load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def build_fat16(files_by_dir, *, bps=512, spc=4, reserved=1, fats=2, root_entries=64, fat_sectors=4, clusters=64):
    """Build a minimal valid FAT16 image with nested directories (supports LFN + 8.3)."""
    csize = bps * spc
    fat = [0xFFF8, 0xFFFF] + [0] * clusters
    data = bytearray(clusters * csize)
    nxt = 2

    def alloc(content):
        nonlocal nxt
        if len(content) == 0:
            return 0
        count = max(1, -(-len(content) // csize))
        chain = list(range(nxt, nxt + count))
        nxt += count
        for i, c in enumerate(chain):
            fat[c] = chain[i + 1] if i + 1 < count else 0xFFFF
            piece = content[i * csize:(i + 1) * csize]
            data[(c - 2) * csize:(c - 2) * csize + len(piece)] = piece
        return chain[0]

    def dirent(long_name, short11, attr, cluster, size):
        out = bytearray()
        if long_name is not None:
            csum = 0
            for b in short11:
                csum = (((csum >> 1) | ((csum & 1) << 7)) + b) & 0xFF
            units = [ord(c) for c in long_name] + [0]
            while len(units) % 13:
                units.append(0xFFFF)
            pieces = [units[i:i + 13] for i in range(0, len(units), 13)]
            for idx in range(len(pieces), 0, -1):
                piece = pieces[idx - 1]
                ent = bytearray(32)
                ent[0] = idx | (0x40 if idx == len(pieces) else 0)
                ent[11], ent[13] = 0x0F, csum
                for k, at in enumerate([1, 3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30]):
                    struct.pack_into("<H", ent, at, piece[k])
                out += ent
        ent = bytearray(32)
        ent[0:11] = short11
        ent[11] = attr
        struct.pack_into("<H", ent, 26, cluster)
        struct.pack_into("<I", ent, 28, size)
        return out + ent

    def build_dir(tree):
        buf = bytearray()
        for idx, (name, val) in enumerate(tree.items()):
            short = f"F{idx:06d} ".encode()[:8] + b"BIN"
            if isinstance(val, dict):
                c = alloc(bytes(build_dir(val)))
                buf += dirent(name, short, 0x10, c, 0)
            else:
                c = alloc(val)
                buf += dirent(name, short, 0x20, c, len(val))
        return buf

    root = build_dir(files_by_dir)
    boot = bytearray(bps)
    struct.pack_into("<HBHBHHBH", boot, 11, bps, spc, reserved, fats, root_entries, 0, 0xF8, fat_sectors)
    fat_raw = b"".join(struct.pack("<H", v) for v in fat).ljust(fat_sectors * bps, b"\0")
    root_raw = bytes(root).ljust(root_entries * 32, b"\0")
    return bytes(boot) + fat_raw * fats + root_raw + bytes(data)


def expect_exit(fn, needle):
    try:
        fn()
    except SystemExit as exc:
        assert needle in str(exc), f"expected {needle!r} in {str(exc)!r}"
        return
    raise AssertionError(f"expected SystemExit containing {needle!r}")


def test_fw_extractors():
    wifi = load_module("mk_fw_wifi", TOOLS / "mk-fw-wifi.py")
    bt = load_module("mk_fw_bt", TOOLS / "mk-fw-bt.py")

    modem_img = build_fat16({
        "image": {
            "kiwi": {
                "amss20.bin": b"AMSS20_HYPEROS4_PAYLOAD" * 128,
                "bdwlan.e01": b"BDF_DATA" * 32,
                "empty.flag": b"",
            }
        }
    })
    bt_img = build_fat16({
        "image": {
            "hmtbtfw20.tlv": b"\x02\x00\x10\x00" + b"TLV" * 32,
            "hmtnv20.b01": b"\x04\x00\x08\x00" + b"NVM" * 16,
            "other.tlv": b"IGNORED",
        }
    })

    with tempfile.TemporaryDirectory(prefix="fw-extract-") as tmp:
        work = Path(tmp)
        modem_gz = work / "modem_a.img.gz"
        modem_gz.write_bytes(gzip.compress(modem_img))
        bt_raw = work / "bluetooth_a.img"
        bt_raw.write_bytes(bt_img)

        wifi_out = work / "wifi"
        assert wifi.main(["mk-fw-wifi.py", "extract", str(modem_gz), str(wifi_out)]) == 0
        manifest = json.loads((wifi_out / "manifest.json").read_text())
        names = {f["name"]: f["size"] for f in manifest["files"]}
        assert names["amss20.bin"] == len(b"AMSS20_HYPEROS4_PAYLOAD" * 128)
        assert names["bdwlan.e01"] == len(b"BDF_DATA" * 32)
        assert names["empty.flag"] == 0

        bt_out = work / "bt"
        assert bt.main(["mk-fw-bt.py", "extract", str(bt_raw), str(bt_out)]) == 0
        bt_manifest = json.loads((bt_out / "manifest.json").read_text())
        bt_names = {f["name"] for f in bt_manifest["files"]}
        assert bt_names == {"hmtbtfw20.tlv", "hmtnv20.b01"}

    # Reject truncated, FAT32 (root_entries=0, fat_size=0), and cyclic FAT16 images cleanly.
    expect_exit(lambda: wifi.Fat16(b"\x00" * 100), "too short")
    fat32_bpb = bytearray(1024)
    struct.pack_into("<HBHBHHBH", fat32_bpb, 11, 512, 8, 32, 2, 0, 0, 0xF8, 0)
    expect_exit(lambda: wifi.Fat16(bytes(fat32_bpb)), "FAT32 unsupported")

    bad_cycle = bytearray(modem_img)
    fat_off = 512
    # Create a 2 -> 3 -> 2 cycle in FAT1
    struct.pack_into("<HH", bad_cycle, fat_off + 2 * 2, 3, 2)
    f = wifi.Fat16(bytes(bad_cycle))
    expect_exit(lambda: f.read_chain(2), "corrupt or cyclic")


def test_ufs_check_clamp_and_hop_cap():
    ufs_c = UFS_C.read_text()
    ufs_rw = UFS_RW.read_text()
    assert "uint64_t part_bytes = ufs_part_bytes(part);" in ufs_c
    assert "if (part_bytes != 0 && bytes > part_bytes) {" in ufs_c
    assert "for (unsigned hop = 0; hop < 65536 && rem > 0 && cur >= 2 && cur < 0xfff8; hop++) {" in ufs_rw

    begin = ufs_c.index("static const struct {\n\tconst char *name;")
    end = ufs_c.index("static void\nufs_check(", begin)
    refs_src = ufs_c[begin:end]

    harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

''' + refs_src + r'''

static uint64_t clamp_ref_bytes(const char *name, uint64_t part_bytes) {
    for (unsigned r = 0; r < sizeof(ufs_references) / sizeof(ufs_references[0]); r++) {
        if (!ufs_is_reference(name, ufs_references[r].name)) {
            continue;
        }
        uint64_t bytes = ufs_references[r].bytes;
        if (part_bytes != 0 && bytes > part_bytes) {
            bytes = part_bytes;
        }
        return bytes;
    }
    return 0;
}

int main(void) {
    /* HyperOS 4 OS4.0.6.0.XPKCNXM modem_a (211,812,352 B) is smaller than HyperOS 3 reference (214,265,856 B). */
    assert(clamp_ref_bytes("modem_a", 211812352ULL) == 211812352ULL);
    assert(clamp_ref_bytes("modem_b", 211812352ULL) == 211812352ULL);
    /* Larger partitions still hash the reference length. */
    assert(clamp_ref_bytes("modem_a", 268435456ULL) == 214265856ULL);
    assert(clamp_ref_bytes("bluetooth_a", 8388608ULL) == 503808ULL);
    /* Zero partition size falls through untouched so ufs_read surfaces the error. */
    assert(clamp_ref_bytes("modem_a", 0ULL) == 214265856ULL);
    puts("ok  test-mk-fw-extract (HyperOS 4 FAT16 extraction, FAT32/cycle rejection, ufs_check clamp)");
    return 0;
}
'''
    with tempfile.TemporaryDirectory(prefix="ufs-clamp-") as tmp:
        src = Path(tmp) / "test.c"
        exe = Path(tmp) / "test"
        src.write_text(harness)
        subprocess.run([
            "cc", "-std=c11", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
            "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
            str(src), "-o", str(exe),
        ], check=True)
        subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    test_fw_extractors()
    test_ufs_check_clamp_and_hop_cap()
