#!/usr/bin/env python3
"""Exercise driver-to-kernel source identity checks without an Apple SDK."""
import os
from pathlib import Path
import runpy
import struct
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
TOOL = runpy.run_path(str(ROOT / "tools/ath_build_id.py"))
PREFIX = TOOL["PREFIX"]
verify = TOOL["verify"]
source_id = TOOL["source_id"]
GOOD = "a3" * 32
OLD = "42" * 32


def fixture(marker, kind=1):
    pad = 32 + 72 + 80
    body = b"some other const data\0" + marker
    seg = b"" if kind == 1 else b"__TEXT"
    return (struct.pack("<8I", 0xfeedfacf, 0x0100000c, 0, kind, 1, 152, 0, 0) +
            struct.pack("<II16s4Q4I", 0x19, 152, seg, 0, len(body), pad, len(body), 7, 5, 1, 0) +
            struct.pack("<16s16s2Q8I", b"__const", b"__TEXT", 0, len(body), pad, 0, 0, 0, 0, 0, 0, 0) +
            body)


def marker(text):
    return PREFIX + text.encode() + b"\0"


class BuildIdTests(unittest.TestCase):
    def setUp(self):
        td = tempfile.TemporaryDirectory()
        self.addCleanup(td.cleanup)
        self.root = Path(td.name)
        self.file = self.root / "driver-or-kernel"

    def bad(self, blob, obj=True):
        self.file.write_bytes(blob)
        with self.assertRaises(ValueError):
            verify(self.file, GOOD, object_file=obj)

    def test_exact_identity_and_artifact_type(self):
        for kind in (1, 2):
            with self.subTest(kind=kind):
                data = fixture(marker(GOOD), kind)
                self.file.write_bytes(data)
                self.assertEqual(verify(self.file, GOOD, object_file=(kind == 1)), GOOD)
                self.bad(data, obj=kind != 1)
                self.bad(fixture(marker(OLD), kind), obj=kind == 1)
                self.bad(fixture(marker(OLD), kind) + marker(GOOD), obj=kind == 1)
                self.bad(fixture(marker(GOOD) + marker(OLD), kind), obj=kind == 1)
                self.bad(fixture(marker(GOOD) + marker(GOOD), kind), obj=kind == 1)

    def test_malformed_tables_do_not_supply_identity(self):
        data = fixture(marker(GOOD))
        for offset in (0, 1, 31, 32, 40, 100, 148, 183, 184, len(data) - 1):
            self.bad(data[:offset])
        for pos, value in ((0, 0), (4, 0x01000007), (16, 8), (20, 0),
                           (36, 0), (36, 0xffffffff), (72, len(data) + 1),
                           (80, 0xffffffff), (96, 0xffffffff), (144, 0xffffffff),
                           (152, 12), (152, 0xffffffff), (168, 1)):
            edited = bytearray(data)
            struct.pack_into("<I", edited, pos, value)
            self.bad(edited)
        self.bad(data.replace(b"__const", b"__debug"))
        self.bad(data.replace(b"__TEXT", b"__DATA"))
        self.bad(data[:-1] + b"!")
        self.bad(fixture(b"") + marker(GOOD))

    def init_checkout(self):
        subprocess.run(["git", "init", "-q", str(self.root)], check=True)
        for name in (*TOOL["INPUTS"][1:], "wifi/lx/src/lx_join.c", "wifi/lx/src/lx_80211.c",
                     "wifi/lx/src/lx_80211.h", "wifi/lx/src/lx_open.h", "wifi/lx/src/foo.inc"):
            p = self.root / name
            p.parent.mkdir(parents=True, exist_ok=True)
            p.write_bytes(b"int x;\n")
        subprocess.run(["git", "-C", str(self.root), "-c", "core.autocrlf=false", "add", "-f", "--", "tools", "wifi", "xnu"], check=True)
        return source_id(self.root)

    def test_input_bytes_not_time_or_root(self):
        initial = self.init_checkout()
        for rel in ("wifi/lx/src/lx_open.h", "wifi/lx/src/foo.inc", "tools/mk-ath12k.sh",
                    "xnu/files/bsd/sys/annibale_sta.h"):
            p = self.root / rel
            before = p.stat()
            p.write_bytes(b"int y;\n")
            os.utime(p, ns=(before.st_atime_ns, before.st_mtime_ns))
            self.assertNotEqual(initial, source_id(self.root))
            p.write_bytes(b"int x;\n")
            self.assertEqual(initial, source_id(self.root))
        (self.root / "wifi/lx/src/foo.inc").unlink()
        with self.assertRaises(ValueError):
            source_id(self.root)

    def test_ignored_translation_unit_not_silent(self):
        self.init_checkout()
        (self.root / ".gitignore").write_text("private.c\n", encoding="utf8")
        (self.root / "wifi/lx/src/private.c").write_bytes(b"int x;\n")
        with self.assertRaisesRegex(ValueError, "unaccounted"):
            source_id(self.root)


if __name__ == "__main__":
    unittest.main()
