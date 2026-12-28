#!/usr/bin/env python3
"""Host tests for S8 K1 usb_inject.py, usb-bind-23G90.json, and assemble.py USB injection hook.

When the local 23G90 kernelcache and a built K90 kernel are present, uses the kernel's USB
sections or supplies the four 16 KiB-aligned sections for a pre-reservation fixture, runs
full end-to-end inject + independent reverse-decode verify, cross-checks the stamped bytes with the
real C AnnibaleUsbStamp.h validator, and verifies 10+ negative mutations (double-inject, tampered
pointer/branch/ADRP, residual 0xfffffe00 at 4-byte & 8-byte alignment, bad KC SHA-256, ABI vtable
break, dirty kalloc_type/kalloc_var views, forbidden XML keys, S_ZEROFILL / mis-aligned sections).
"""
import contextlib
import io
import json
import struct
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

KERNEL_ROOT = Path(__file__).resolve().parents[2]
WORKSPACE = KERNEL_ROOT.parent
sys.path.insert(0, str(KERNEL_ROOT / "tools"))
sys.path.insert(0, str(WORKSPACE / "tools/release"))

import usb_inject  # noqa: E402
from usb_macho import (  # noqa: E402
    KEXT_ORDER,
    LC_SEGMENT_64,
    MH_MAGIC_64,
    RESERVED_SECTIONS,
    STAMP_SIZE,
    InjectError,
    MachOImage,
    sha256_bytes,
)

BIND_PATH = KERNEL_ROOT / "tools/usb-bind-23G90.json"
KC_MACHO = KERNEL_ROOT / "out/ipsw/v57/26/kernelcache.release.v57.macho"
KC_IM4P = KERNEL_ROOT / "out/ipsw/v57/26/kernelcache.release.v57.im4p"


def find_k90_kernel() -> Path | None:
    out_dir = KERNEL_ROOT / "out"
    if not out_dir.is_dir():
        return None
    release = out_dir / "xnu12377-local.bin"
    if release.is_file():
        return release
    for cand in sorted(out_dir.glob("xnu12377-*.bin")):
        if cand.stat().st_size > 10_000_000:
            return cand
    return None


def splice_reserved_sections(k90_bytes: bytes, *, section_flags_override=None, size_override=None, align_bad=False) -> bytes:
    """Mutate real reservation headers in place on a copy, or add them when absent.

    Adds one 80-byte section_64 entry to each of __TEXT, __TEXT_EXEC, __DATA_CONST, __DATA (320 B
    total, fitting comfortably inside the 4 KiB header pad before __TEXT,__const at offset 5792)
    and appends the 544 KiB zeroed file-backed section storage at the end of the image.
    """
    m = bytearray(k90_bytes)
    magic, cputype, cpusub, filetype, ncmds, sizeofcmds, flags, resv = struct.unpack_from("<8I", m, 0)
    assert magic == MH_MAGIC_64
    assert 0 <= ncmds <= 65536

    # Parse all existing load commands and find the minimum first section file offset in __TEXT
    cmds = []
    reserved = set()
    p = 32
    first_sect_off = len(m)
    max_va_end = 0
    for _ in range(ncmds):
        cmd, cmdsize = struct.unpack_from("<II", m, p)
        blob = bytearray(m[p:p + cmdsize])
        if cmd == LC_SEGMENT_64:
            segname = blob[8:24].split(b"\0", 1)[0].decode("ascii", errors="replace")
            va, vs, fo, fs, maxp, initp, nsects, sflags = struct.unpack_from("<4Q4I", blob, 24)
            assert 0 <= nsects <= 65536 and 72 + 80 * nsects <= len(blob)
            if segname != "__LINKEDIT":
                max_va_end = max(max_va_end, va + vs)
            for k in range(nsects):
                q = 72 + 80 * k
                if segname in RESERVED_SECTIONS and blob[q:q + 16].rstrip(b"\0") == RESERVED_SECTIONS[segname][1].encode():
                    assert segname not in reserved
                    reserved.add(segname)
                    if segname in (section_flags_override or {}):
                        struct.pack_into("<I", m, p + q + 64, section_flags_override[segname])
                    if segname in (size_override or {}):
                        struct.pack_into("<Q", m, p + q + 40, size_override[segname])
                    if align_bad and segname == "__TEXT":
                        addr = struct.unpack_from("<Q", blob, q + 32)[0]
                        struct.pack_into("<Q", m, p + q + 32, addr + 0x1000)
                soff = struct.unpack_from("<I", blob, q + 48)[0]
                if soff > 0:
                    first_sect_off = min(first_sect_off, soff)
        cmds.append((cmd, blob))
        p += cmdsize

    if reserved:
        assert reserved == RESERVED_SECTIONS.keys()
        return bytes(m)
    assert 32 + sizeofcmds + 4 * 80 <= first_sect_off, "not enough Mach-O header slack for 4 test sections"

    # Append 544 KiB file-backed zero storage at 16 KiB-aligned file offset & VA (within +-128 MiB of __TEXT_EXEC!)
    align_pad = (-len(m)) & 0x3FFF
    m.extend(b"\0" * align_pad)
    next_fo = len(m)
    # Place test reserved section VAs right after highest non-LINKEDIT segment (within ~25 MiB of __TEXT_EXEC)
    next_va = (max_va_end + 0x3FFF) & ~0x3FFF

    new_cmds = bytearray()
    for cmd, blob in cmds:
        if cmd == LC_SEGMENT_64:
            segname = blob[8:24].split(b"\0", 1)[0].decode("ascii", errors="replace")
            if segname in RESERVED_SECTIONS:
                _, sectname, cap, _, _ = RESERVED_SECTIONS[segname]
                sz = size_override.get(segname, cap) if size_override else cap
                sflags = (section_flags_override or {}).get(
                    segname, 0x80000000 if segname == "__TEXT_EXEC" else 0x0
                )
                sec_va = next_va + (0x1000 if (align_bad and segname == "__TEXT") else 0)
                sec_fo = next_fo
                m.extend(b"\0" * sz)
                next_fo += sz
                next_va = (sec_va + sz + 0x3FFF) & ~0x3FFF

                # Increment nsects and cmdsize, append section_64
                old_cmdsize = struct.unpack_from("<I", blob, 4)[0]
                nsects = struct.unpack_from("<I", blob, 64)[0]
                struct.pack_into("<I", blob, 4, old_cmdsize + 80)
                struct.pack_into("<I", blob, 64, nsects + 1)
                sect64 = struct.pack(
                    "<16s16sQQIIIIIIII",
                    sectname.encode("ascii").ljust(16, b"\0"),
                    segname.encode("ascii").ljust(16, b"\0"),
                    sec_va, sz, sec_fo, 14, 0, 0, sflags, 0, 0, 0,
                )
                blob.extend(sect64)
        new_cmds.extend(blob)

    struct.pack_into("<8I", m, 0, magic, cputype, cpusub, filetype, ncmds, len(new_cmds), flags, resv)
    m[32:32 + len(new_cmds)] = new_cmds
    return bytes(m)


class UsbBindAndInjectTests(unittest.TestCase):
    def test_bind_table_schema_and_zero_apple_content(self):
        raw = BIND_PATH.read_text()
        bind = json.loads(raw)
        self.assertEqual(bind["format_version"], 1)
        self.assertEqual(bind["ios_build"], "23G90")
        self.assertEqual(len(bind["kernel_targets"]), 448)
        self.assertEqual(bind["abi"]["inherited_slot_checks"], 1835)
        self.assertEqual(bind["abi"]["controller_size"], 0x430)
        self.assertEqual(bind["abi"]["xdci_size"], 0x2638)
        self.assertEqual(bind["expected_counts"], {
            "adrp": 4625,
            "branch_kernel": 2755,
            "branch_kext": 2348,
            "hdr_vas": 77,
            "kalloc_type": 66,
            "kalloc_var": 13,
            "kmod_addr": 4,
            "mod_init": 22,
            "personalities": 6,
            "pointers": 3200,
        })
        # No Apple plist payloads or local home paths; no custom Annibale/Mini vtable dependencies.
        for forbidden in ("<dict>", "IOKitPersonalities", "/Users/", "/home/"):
            self.assertNotIn(forbidden, raw)
        for entry in bind["inherited_vtables"]:
            self.assertNotIn("Annibale", entry["base_vtable"])
            self.assertNotIn("Mini", entry["base_vtable"])

    def test_im4p_lzfse_extract_matches_local_macho(self):
        if not (KC_IM4P.is_file() and KC_MACHO.is_file()):
            self.skipTest("local 23G90 IM4P/Mach-O kernelcache not present")
        bind = json.loads(BIND_PATH.read_text())
        with tempfile.TemporaryDirectory(prefix="usb-im4p-") as td:
            out = Path(td) / "kc.macho"
            rc = usb_inject.main(["extract-kc", str(KC_IM4P), "-o", str(out), "--expect-sha256", bind["kc_sha256"]])
            self.assertEqual(rc, 0)
            self.assertEqual(out.stat().st_size, bind["kc_bytes"])
            self.assertEqual(sha256_bytes(out.read_bytes()), bind["kc_sha256"])

    def test_end_to_end_inject_verify_c_stamp_and_mutations(self):
        k90_path = find_k90_kernel()
        if not (KC_MACHO.is_file() and k90_path is not None):
            self.skipTest("local 23G90 kernelcache or built K90 kernel not present")

        kc_bytes = KC_MACHO.read_bytes()
        bind = json.loads(BIND_PATH.read_text())
        base_k90 = k90_path.read_bytes()
        spliced = splice_reserved_sections(base_k90)

        # 1. End-to-end inject + independent verify succeeds with exact counts & 0 residual VAs.
        injected, report = usb_inject.inject_bytes(kc_bytes, bind, spliced)
        self.assertEqual(report["status"], "PASS")
        self.assertEqual(report["residual_stock_vas"], 0)
        self.assertEqual(report["personalities"], 6)
        self.assertEqual(report["verified"]["pointers"], 3200)
        self.assertEqual(report["verified"]["adrp"], 4625)
        self.assertEqual(report["verified"]["branch_kernel"], 2755)
        self.assertEqual(report["verified"]["branch_kext"], 2348)
        self.assertEqual(report["verified"]["kmod_addr"], 4)
        self.assertEqual(report["verified"]["mod_init"], 22)
        self.assertEqual(report["rewrites"]["hdr_vas"], 77)

        # Standalone verify on injected bytes passes identically.
        vrep = usb_inject.verify_injected_bytes(kc_bytes, bind, injected)
        self.assertEqual(vrep["status"], "PASS")

        # 2. Cross-verify the Python-produced __usb_ro and __usb_const bytes with C AnnibaleUsbStamp.h!
        inj_img = MachOImage(injected)
        res = usb_inject.locate_reserved_sections(inj_img)
        with tempfile.TemporaryDirectory(prefix="usb-c-xcheck-") as td:
            tdp = Path(td)
            ro_va, ro_sz, ro_fo = res["__TEXT"]
            text_va, _, _ = res["__TEXT_EXEC"]
            const_va, const_sz, const_fo = res["__DATA_CONST"]
            data_va, _, _ = res["__DATA"]
            (tdp / "ro.bin").write_bytes(injected[ro_fo:ro_fo + ro_sz])
            (tdp / "const.bin").write_bytes(injected[const_fo:const_fo + const_sz])
            cfile = tdp / "xcheck.c"
            exe = tdp / "xcheck"
            cfile.write_text(f"""
#include <assert.h>
#include <stdio.h>
#include "AnnibaleUsbStamp.h"
static uint8_t ro_buf[ANNIBALE_USB_RO_CAP];
static uint8_t const_buf[ANNIBALE_USB_CONST_CAP];
int main(int argc, char **argv) {{
    assert(argc == 3);
    FILE *f1 = fopen(argv[1], "rb"); assert(fread(ro_buf, 1, sizeof(ro_buf), f1) == sizeof(ro_buf)); fclose(f1);
    FILE *f2 = fopen(argv[2], "rb"); assert(fread(const_buf, 1, sizeof(const_buf), f2) == sizeof(const_buf)); fclose(f2);
    const char *err = NULL;
    const struct annibale_usb_stamp *st = (const struct annibale_usb_stamp *)(const void *)ro_buf;
    int ok = annibale_usb_validate_stamp(st, {ro_va}ULL, {text_va}ULL, {const_va}ULL, {data_va}ULL, ro_buf, const_buf, &err);
    if (!ok) {{ fprintf(stderr, "C validator failed: %s\\n", err ? err : "null"); return 1; }}
    assert(st->mod_init_count == 22 && st->kalloc_type_count == 66 && st->kalloc_var_count == 13);
    return 0;
}}
""")
            subprocess.run(
                ["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
                 "-I", str(KERNEL_ROOT / "xnu/files/iokit/Kernel"), str(cfile), "-o", str(exe)],
                check=True,
            )
            subprocess.run([str(exe), str(tdp / "ro.bin"), str(tdp / "const.bin")], check=True)

        # 3. Negative mutations — every single one must fail!
        # 3a. Double injection refused.
        with self.assertRaisesRegex(InjectError, "non-zero"):
            usb_inject.inject_bytes(kc_bytes, bind, injected)

        # 3b. Bad KC SHA-256 refused.
        bad_bind = json.loads(json.dumps(bind))
        bad_bind["kc_sha256"] = "0" * 64
        with self.assertRaisesRegex(InjectError, "SHA-256"):
            usb_inject.inject_bytes(kc_bytes, bad_bind, spliced)

        # 3c. S_ZEROFILL, wrong capacity, and unaligned reserved sections refused.
        zf = splice_reserved_sections(base_k90, section_flags_override={"__DATA": 0x1})
        with self.assertRaisesRegex(InjectError, "S_REGULAR"):
            usb_inject.inject_bytes(kc_bytes, bind, zf)
        small = splice_reserved_sections(base_k90, size_override={"__TEXT": 0x10000})
        with self.assertRaisesRegex(InjectError, "size"):
            usb_inject.inject_bytes(kc_bytes, bind, small)
        misaligned = splice_reserved_sections(base_k90, align_bad=True)
        with self.assertRaisesRegex(InjectError, "16 KiB"):
            usb_inject.inject_bytes(kc_bytes, bind, misaligned)

        # 3d. Inherited vtable ABI break refused.
        bad_abi = json.loads(json.dumps(bind))
        bad_abi["inherited_vtables"][0]["slots"][0][1] = "__ZN9FakeClass9badMethodEv"
        with self.assertRaisesRegex(InjectError, "ABI break"):
            usb_inject.inject_bytes(kc_bytes, bad_abi, spliced)

        # 3e. Tampered chained pointer caught by verify.
        tampered = bytearray(injected)
        st = usb_inject.unpack_stamp(injected[ro_fo:ro_fo + STAMP_SIZE])
        mi0 = const_fo + st["mod_init_off"][0]
        tampered[mi0] ^= 0x04
        with self.assertRaisesRegex(InjectError, "pointer mismatch"):
            usb_inject.verify_injected_bytes(kc_bytes, bind, bytes(tampered))

        # 3f. Tampered branch target in __usb_text caught by verify.
        text_fo = res["__TEXT_EXEC"][2]
        tampered = bytearray(injected)
        for o in range(0, st["text_used"], 4):
            w = struct.unpack_from("<I", tampered, text_fo + o)[0]
            if (w & 0x7C000000) == 0x14000000:
                struct.pack_into("<I", tampered, text_fo + o, w ^ 1)
                break
        with self.assertRaisesRegex(InjectError, "branch"):
            usb_inject.verify_injected_bytes(kc_bytes, bind, bytes(tampered))

        # 3g. Tampered ADRP immediate in __usb_text caught by verify.
        tampered = bytearray(injected)
        for o in range(0, st["text_used"], 4):
            w = struct.unpack_from("<I", tampered, text_fo + o)[0]
            if (w & 0x9F000000) == 0x90000000:
                struct.pack_into("<I", tampered, text_fo + o, w ^ (1 << 5))
                break
        with self.assertRaisesRegex(InjectError, "ADRP"):
            usb_inject.verify_injected_bytes(kc_bytes, bind, bytes(tampered))

        # 3h. Residual 0xfffffe00 at BOTH 8-byte and 4-byte (non-8-byte) alignment caught!
        data_fo = res["__DATA"][2]
        for pad_off in (0x7000, 0x7004):
            tampered = bytearray(injected)
            struct.pack_into("<Q", tampered, data_fo + pad_off, 0xFFFFFE000777FCA0)
            with self.assertRaisesRegex(InjectError, "residual stock VA"):
                usb_inject.verify_injected_bytes(kc_bytes, bind, bytes(tampered))

        # 3i. Dirty kalloc_type_view and dirty kalloc_var_view caught by verify!
        tampered = bytearray(injected)
        kt0 = const_fo + st["kalloc_type_off"][0]
        struct.pack_into("<I", tampered, kt0 + 0x28, 0x8061)
        with self.assertRaisesRegex(InjectError, "kalloc_type_view"):
            usb_inject.verify_injected_bytes(kc_bytes, bind, bytes(tampered))

        tampered = bytearray(injected)
        kv0 = const_fo + st["kalloc_var_off"][0]
        struct.pack_into("<H", tampered, kv0 + 0x20, 3)
        with self.assertRaisesRegex(InjectError, "kalloc_type_var_view"):
            usb_inject.verify_injected_bytes(kc_bytes, bind, bytes(tampered))

    def test_assemble_optional_usb_bind_wiring(self):
        import assemble

        with tempfile.TemporaryDirectory(prefix="assemble-usb-") as td:
            work = Path(td)
            for name in assemble.DMGS:
                (work / f"{name}.dmg").write_bytes(b"x")
            (work / "kernelcache.macho").write_bytes(b"KC")
            dummy = work / "dummy"
            dummy.write_bytes(b"d")
            output = work / "out"
            args = SimpleNamespace(
                ipsw=work, modem=dummy, bluetooth=dummy, zap=dummy, iris=None,
                camera=None, output=output, wifi_mac_file=None, header_version=1,
            )
            empty = work / "empty"
            empty.mkdir()
            manifest = {
                "requires_factory_wifi_mac": False,
                "files": {"payload/loader-shell.img": assemble.localfiles.sha256(b"shell")},
                "usb_bind": "hackios-xnu-kernel/tools/usb-bind-23G90.json",
                "root": {"entries": []},
                "volume": "test",
                "ios": {"dmg_bytes": dict.fromkeys(assemble.DMGS, 1), "kernelcache_bytes": 2},
                "expected": {
                    "tree_sha256": assemble.localfiles.tree_digest(empty),
                    "root_sha256": assemble.localfiles.sha256(b"root"),
                    "boot_sha256": assemble.localfiles.sha256(b"boot-usb"),
                    "firmware_sha256": {},
                },
            }
            seen_cmds = []
            seen_kernels = []

            def fake_run(cmd, **kw):
                seen_cmds.append([str(c) for c in cmd])
                if any(str(c).endswith("mkapfs.py") for c in cmd):
                    Path(cmd[cmd.index("-o") + 1]).write_bytes(b"root")
                elif any(str(c).endswith("usb_inject.py") for c in cmd):
                    Path(cmd[cmd.index("-o") + 1]).write_bytes(b"injected-kernel")

            def fake_seal(root, payload, image, address=None, kernel_path=None, header_version=None):
                self.assertEqual(header_version, 1)
                seen_kernels.append(kernel_path)
                image.write_bytes(b"boot-usb")

            with (
                patch.object(assemble, "load_release", return_value=(manifest, [])),
                patch.object(assemble, "seven_zip", return_value="7zz"),
                patch.object(assemble, "extract_ios"),
                patch.object(assemble, "var_skeleton"),
                patch.object(assemble, "firmware", return_value={}),
                patch.object(assemble, "run", side_effect=fake_run),
                patch.object(assemble, "seal_boot", side_effect=fake_seal),
                contextlib.redirect_stdout(io.StringIO()),
            ):
                assemble.build(args)

            inject_calls = [c for c in seen_cmds if any(x.endswith("usb_inject.py") for x in c)]
            self.assertEqual(len(inject_calls), 1)
            self.assertIn("inject", inject_calls[0])
            self.assertEqual(len(seen_kernels), 1)
            self.assertTrue(str(seen_kernels[0]).endswith("kernel-usb.bin"))


if __name__ == "__main__":
    unittest.main()
