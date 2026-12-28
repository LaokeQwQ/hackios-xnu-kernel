#!/usr/bin/env python3
"""Pure-Python 64-bit Mach-O, IM4P/LZFSE, ARM64 decode, and stamp helpers for usb_inject.py.

Standard library only (Python 3.10+, macOS and Linux, no nm/otool).
"""
import bisect
import collections
import ctypes
import hashlib
import json
import plistlib
import shutil
import struct
import subprocess
import sys
import zlib
from pathlib import Path

KEXT_ORDER = (
    ("Common", "com.apple.driver.usb.AppleUSBCommon"),
    ("Family", "com.apple.iokit.IOUSBDeviceFamily"),
    ("XDCI", "com.apple.driver.AppleUSBXDCI"),
    ("Mux", "com.apple.driver.AppleUSBDeviceMux"),
)
PERSONALITY_KEXTS = (
    "com.apple.iokit.IOUSBDeviceFamily",
    "com.apple.driver.AppleUSBDeviceMux",
)
FORBIDDEN_PLIST_KEYS = ("CFBundleIdentifier", "CFBundleIdentifierKernel", "IOPersonalityPublisher")

RESERVED_SECTIONS = {
    "__TEXT": ("__TEXT", "__usb_ro", 0x18000, 0x1, 0x0),
    "__TEXT_EXEC": ("__TEXT_EXEC", "__usb_text", 0x58000, 0x5, 0x0),
    "__DATA_CONST": ("__DATA_CONST", "__usb_const", 0x10000, 0x1, 0x10),
    "__DATA": ("__DATA", "__usb_data", 0x08000, 0x3, 0x0),
}

STAMP_MAGIC = 0x31425355424E4E41  # "ANNBUSB1"
STAMP_VERSION = 1
STAMP_SIZE = 512
STAMP_PAGE = 0x1000
STAMP_BODY_FMT = "<QII16s32s32s4Q10I4I4I4I4I4I4I5I"
assert struct.calcsize(STAMP_BODY_FMT) == 284

MH_MAGIC_64 = 0xFEEDFACF
LC_SYMTAB = 0x2
LC_SEGMENT_64 = 0x19
LC_DYLD_CHAINED_FIXUPS = 0x80000034
LC_FILESET_ENTRY = 0x80000035
SECTION_TYPE_MASK = 0xFF
S_REGULAR = 0x0

KT_VIEW_SIZE = 64
KV_VIEW_SIZE = 80
KT_PROCESSED_BIT = 0x8000
KMOD_INFO_ADDR_OFFSET = 0x9C


class InjectError(RuntimeError):
    """Raised when any input, binding, layout, or verification check fails."""


def sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def canonical_bind_bytes(bind: dict) -> bytes:
    return json.dumps(bind, sort_keys=True, separators=(",", ":")).encode("utf-8")


# ---------------------------------------------------------------------------
# IM4P container parsing and LZFSE decompression (macOS libcompression / Linux lzfse)
# ---------------------------------------------------------------------------

def _der_tlv(buf: bytes, pos: int) -> tuple[int, int, int]:
    if pos + 2 > len(buf):
        raise InjectError("truncated DER header in IM4P")
    tag = buf[pos]
    pos += 1
    length = buf[pos]
    pos += 1
    if length & 0x80:
        n = length & 0x7F
        if n == 0 or pos + n > len(buf):
            raise InjectError("invalid DER length in IM4P")
        length = int.from_bytes(buf[pos:pos + n], "big")
        pos += n
    end = pos + length
    if end > len(buf):
        raise InjectError("DER element escapes IM4P buffer")
    return tag, pos, end


def _decode_lzfse(compressed: bytes) -> bytes:
    if sys.platform == "darwin":
        lib = ctypes.CDLL("/usr/lib/libcompression.dylib")
        fn = lib.compression_decode_buffer
        fn.argtypes = [
            ctypes.c_void_p, ctypes.c_size_t,
            ctypes.c_void_p, ctypes.c_size_t,
            ctypes.c_void_p, ctypes.c_int,
        ]
        fn.restype = ctypes.c_size_t
        cap = max(len(compressed) * 5, 16 << 20)
        for _ in range(4):
            dst = (ctypes.c_ubyte * cap)()
            got = fn(dst, cap, compressed, len(compressed), None, 0x801)
            if got == 0:
                raise InjectError("libcompression LZFSE decode failed")
            if got < cap:
                return bytes(dst[:got])
            cap *= 2
        raise InjectError("LZFSE decoded output exceeded growth limit")

    lzfse_bin = shutil.which("lzfse")
    if lzfse_bin:
        res = subprocess.run([lzfse_bin, "-decode"], input=compressed, capture_output=True, check=False)
        if res.returncode == 0 and res.stdout:
            return res.stdout
        raise InjectError(f"lzfse -decode failed: {res.stderr.decode(errors='replace')}")

    for soname in ("liblzfse.so", "liblzfse.so.1"):
        try:
            lib = ctypes.CDLL(soname)
        except OSError:
            continue
        fn = lib.lzfse_decode_buffer
        fn.argtypes = [
            ctypes.c_void_p, ctypes.c_size_t,
            ctypes.c_void_p, ctypes.c_size_t,
            ctypes.c_void_p,
        ]
        fn.restype = ctypes.c_size_t
        cap = max(len(compressed) * 5, 16 << 20)
        for _ in range(4):
            dst = (ctypes.c_ubyte * cap)()
            got = fn(dst, cap, compressed, len(compressed), None)
            if got == 0:
                raise InjectError("liblzfse decode failed")
            if got < cap:
                return bytes(dst[:got])
            cap *= 2
    raise InjectError("cannot decode LZFSE IM4P on this platform: install lzfse or pass a decompressed .macho")


def load_kernelcache_bytes(path: Path) -> bytes:
    raw = path.read_bytes()
    if len(raw) >= 4 and struct.unpack_from("<I", raw, 0)[0] == MH_MAGIC_64:
        return raw
    if len(raw) >= 16 and raw[0] == 0x30:
        tag, s, e = _der_tlv(raw, 0)
        if tag != 0x30:
            raise InjectError(f"{path}: unsupported container")
        fields = []
        p = s
        while p < e:
            ft, fs, fe = _der_tlv(raw, p)
            fields.append((ft, raw[fs:fe]))
            p = fe
        if len(fields) < 4 or fields[0][1] != b"IM4P" or fields[1][1] != b"krnl":
            raise InjectError(f"{path}: not an IM4P krnl container")
        payload = fields[3][1]
        if payload[:4] == b"\xcf\xfa\xed\xfe":
            return payload
        if payload[:3] == b"bvx":
            return _decode_lzfse(payload)
        raise InjectError(f"{path}: unsupported IM4P payload compression ({payload[:4]!r})")
    raise InjectError(f"{path}: neither a 64-bit Mach-O nor an IM4P container")


# ---------------------------------------------------------------------------
# Pure-Python 64-bit Mach-O and Fileset Kernelcache parser
# ---------------------------------------------------------------------------

class MachOImage:
    def __init__(self, data: bytes):
        self.data = data
        self.entries: dict[str, tuple[int, int]] = {}
        self.root = self.parse_header(0, collect_entries=True)
        text_segs = [va for name, va, _, _, _ in self.root["segs"] if name == "__TEXT"]
        if not text_segs and self.root["ft"] != 1:
            raise InjectError("Mach-O missing __TEXT segment")
        self.base = min(text_segs) if text_segs else (self.root["segs"][0][1] if self.root["segs"] else 0)

    def parse_header(self, off: int, *, collect_entries: bool = False) -> dict:
        m = self.data
        if off + 32 > len(m):
            raise InjectError(f"Mach-O header out of bounds at {off:#x}")
        magic, _, _, ft, ncmds, sizeofcmds, _, _ = struct.unpack_from("<8I", m, off)
        if magic != MH_MAGIC_64:
            raise InjectError(f"bad Mach-O magic {magic:#x} at {off:#x}")
        p = off + 32
        end = p + sizeofcmds
        if end > len(m):
            raise InjectError(f"Mach-O load commands escape file at {off:#x}")
        segs = []
        seg_meta = {}
        sects = []
        sym = None
        fix = None
        for _ in range(ncmds):
            cmd, cmdsize = struct.unpack_from("<II", m, p)
            if cmdsize < 8 or p + cmdsize > end:
                raise InjectError(f"malformed load command at {p:#x}")
            if cmd == LC_SEGMENT_64:
                segname = m[p + 8:p + 24].split(b"\0", 1)[0].decode("ascii", errors="replace")
                va, vs, fo, fs, maxp, initp, nsects, flags = struct.unpack_from("<4Q4I", m, p + 24)
                segs.append((segname, va, vs, fo, fs))
                seg_meta[segname] = (va, vs, fo, fs, maxp, initp, flags)
                for k in range(nsects):
                    q = p + 72 + 80 * k
                    sectname = m[q:q + 16].split(b"\0", 1)[0].decode("ascii", errors="replace")
                    s_seg = m[q + 16:q + 32].split(b"\0", 1)[0].decode("ascii", errors="replace")
                    sa, sz, soff, salign, _, _, sflags = struct.unpack_from("<QQIIIII", m, q + 32)
                    sects.append((s_seg, sectname, sa, sz, soff, salign, sflags))
            elif cmd == LC_SYMTAB:
                sym = struct.unpack_from("<4I", m, p + 8)
            elif cmd == LC_DYLD_CHAINED_FIXUPS:
                fix = struct.unpack_from("<II", m, p + 8)
            elif cmd == LC_FILESET_ENTRY and collect_entries:
                eva, efo, ido = struct.unpack_from("<QQI", m, p + 8)
                nul = m.find(b"\0", p + ido, p + cmdsize)
                if nul < 0:
                    raise InjectError("unterminated LC_FILESET_ENTRY id")
                self.entries[m[p + ido:nul].decode("ascii")] = (eva, efo)
            p += cmdsize
        return {
            "off": off,
            "ft": ft,
            "segs": segs,
            "seg_meta": seg_meta,
            "sects": sects,
            "sym": sym,
            "fix": fix,
        }

    def v2o(self, va: int) -> int | None:
        for _, v, _, o, fs in self.root["segs"]:
            if v <= va < v + fs:
                return o + (va - v)
        return None

    def external_symbols(self) -> tuple[dict[str, int], dict[int, list[str]]]:
        """Return unique global defined symbols (N_SECT | N_EXT) and reverse map (all defined)."""
        if self.root["sym"] is None:
            raise InjectError("target Mach-O has no LC_SYMTAB")
        symoff, nsyms, stroff, strsize = self.root["sym"]
        m = self.data
        if symoff + nsyms * 16 > len(m) or stroff + strsize > len(m):
            raise InjectError("LC_SYMTAB escapes target Mach-O")
        ext: dict[str, set[int]] = collections.defaultdict(set)
        by_addr: dict[int, list[str]] = collections.defaultdict(list)
        for i in range(nsyms):
            strx, n_type, n_sect, _, n_val = struct.unpack_from("<IBBHQ", m, symoff + 16 * i)
            if n_type & 0xE0:
                continue
            if (n_type & 0x0E) == 0x0E and n_sect != 0:
                end = m.find(b"\0", stroff + strx, stroff + strsize)
                if end < 0:
                    continue
                name = m[stroff + strx:end].decode("ascii", errors="replace")
                by_addr[n_val].append(name)
                if n_type & 0x01:
                    ext[name].add(n_val)
        unique: dict[str, int] = {}
        dups: dict[str, list[int]] = {}
        for name, addrs in ext.items():
            if len(addrs) == 1:
                unique[name] = next(iter(addrs))
            else:
                dups[name] = sorted(addrs)
        self._dup_ext = dups
        return unique, by_addr

    def kernel_ranges(self) -> list[tuple[int, int, str]]:
        if "com.apple.kernel" not in self.entries:
            raise InjectError("kernelcache missing com.apple.kernel entry")
        kr = self.parse_header(self.entries["com.apple.kernel"][1])
        return [(va, va + vs, name) for name, va, vs, _, _ in kr["segs"] if name != "__LINKEDIT" and vs]

    def chained_fixups_in(self, lo: int, hi: int) -> dict[int, tuple[int, int, int, int, int | None]]:
        if self.root["fix"] is None:
            raise InjectError("kernelcache missing LC_DYLD_CHAINED_FIXUPS")
        fix_off, _ = self.root["fix"]
        m = self.data
        starts_off = struct.unpack_from("<I", m, fix_off + 4)[0]
        s = fix_off + starts_off
        seg_count = struct.unpack_from("<I", m, s)[0]
        out: dict[int, tuple[int, int, int, int, int | None]] = {}
        for i in range(seg_count):
            seg_info_off = struct.unpack_from("<I", m, s + 4 + 4 * i)[0]
            if not seg_info_off:
                continue
            p = s + seg_info_off
            _, page_size, _, seg_vm_off, _, page_count = struct.unpack_from("<IHHQIH", m, p)
            sva = self.base + seg_vm_off
            starts = struct.unpack_from(f"<{page_count}H", m, p + 22)
            for pi, first_off in enumerate(starts):
                pg = sva + pi * page_size
                if first_off == 0xFFFF or pg + page_size <= lo or pg >= hi:
                    continue
                a = pg + first_off
                while True:
                    fo = self.v2o(a)
                    if fo is None:
                        raise InjectError(f"chained pointer VA {a:#x} unmapped")
                    raw = struct.unpack_from("<Q", m, fo)[0]
                    if lo <= a < hi:
                        auth = raw >> 63
                        key = (raw >> 49) & 3
                        addr_div = (raw >> 48) & 1
                        div = (raw >> 32) & 0xFFFF if auth else None
                        target = self.base + (raw & 0x3FFFFFFF)
                        out[a] = (target, auth, key, addr_div, div)
                    nxt = (raw >> 51) & 0xFFF
                    if nxt == 0:
                        break
                    a += nxt * 4
        return out


# ---------------------------------------------------------------------------
# ARM64 instruction decode, kext metadata, XML, kalloc, and stamp helpers
# ---------------------------------------------------------------------------

def in_ranges(ranges: list[tuple[int, int, str]], addr: int) -> bool:
    return any(lo <= addr < hi for lo, hi, _ in ranges)


def decode_branch_target(pc: int, insn: int) -> int:
    imm = insn & 0x03FFFFFF
    if imm & 0x02000000:
        imm -= 0x04000000
    return pc + 4 * imm


def decode_adrp_page(pc: int, insn: int) -> int:
    imm = (((insn >> 5) & 0x7FFFF) << 2) | ((insn >> 29) & 3)
    if imm & 0x100000:
        imm -= 0x200000
    return (pc & ~0xFFF) + (imm << 12)


def trace_adrp_refs(base_va: int, words: tuple[int, ...]) -> list[tuple[int, int]]:
    """Straight-line ADRP + ADD/LDR/STR consumer tracker for independent verification."""
    reg: dict[int, int] = {}
    out: list[tuple[int, int]] = []
    for i, x in enumerate(words):
        pc = base_va + 4 * i
        rd = x & 31
        rn = (x >> 5) & 31
        if (x & 0x9F000000) == 0x90000000:
            reg[rd] = decode_adrp_page(pc, x)
        elif (x & 0xFFC00000) == 0x91000000 and rn in reg and rn != 31:
            out.append((i, reg[rn] + ((x >> 10) & 0xFFF)))
            reg.pop(rd, None)
        elif (x & 0x3B000000) == 0x39000000 and rn in reg and rn != 31 and not ((x >> 26) & 1):
            out.append((i, reg[rn] + (((x >> 10) & 0xFFF) << (x >> 30))))
            if (x >> 22) & 3:
                reg.pop(rd, None)
        elif (x & 0x7C000000) == 0x14000000 or (x & 0xFE000000) == 0xD6000000:
            reg.clear()
        else:
            reg.pop(rd, None)
            if (x & 0x3A000000) == 0x28000000:
                reg.pop((x >> 10) & 31, None)
    return out


def kext_fixups(kc: MachOImage, bundle_id: str) -> tuple[dict[int, tuple[int, int, int, int, int | None]], dict]:
    if bundle_id not in kc.entries:
        raise InjectError(f"kernelcache missing fileset entry {bundle_id}")
    hdr = kc.parse_header(kc.entries[bundle_id][1])
    fix: dict[int, tuple[int, int, int, int, int | None]] = {}
    for segname, va, vs, _, _ in hdr["segs"]:
        if segname in ("__DATA", "__DATA_CONST") and vs:
            fix.update(kc.chained_fixups_in(va, va + vs))
    return fix, hdr


def vtable_runs(fix: dict[int, tuple[int, int, int, int, int | None]]) -> list[list[int]]:
    out: list[list[int]] = []
    cur: list[int] = []
    for a in sorted(fix):
        _, auth, key, addr_div, _ = fix[a]
        if auth and key == 0 and addr_div == 1:
            if cur and a == cur[-1] + 8:
                cur.append(a)
            else:
                if len(cur) > 8:
                    out.append(cur)
                cur = [a]
        else:
            if len(cur) > 8:
                out.append(cur)
            cur = []
    if len(cur) > 8:
        out.append(cur)
    return out


def k90_vtables(k90: MachOImage, ext_syms: dict[str, int], by_addr: dict[int, list[str]]) -> dict[str, list[int]]:
    """Extract __ZTV* vtable entry arrays from a K90 Mach-O kernel using pure LC_SYMTAB."""
    sorted_addrs = sorted(by_addr)
    vtables: dict[str, list[int]] = {}
    for sym, addr in ext_syms.items():
        if not sym.startswith("__ZTV") or k90.v2o(addr) is None:
            continue
        idx = bisect.bisect_right(sorted_addrs, addr)
        end_addr = sorted_addrs[idx] if idx < len(sorted_addrs) else addr + 0x2000
        slots: list[int] = []
        for x in range(addr + 16, end_addr, 8):
            fo = k90.v2o(x)
            if fo is None or fo + 8 > len(k90.data):
                break
            val = struct.unpack_from("<Q", k90.data, fo)[0]
            if val not in by_addr:
                break
            slots.append(val)
        if slots:
            vtables[sym] = slots
    return vtables


def inner_macho_header_va_fields(kc: MachOImage, bundle_id: str) -> list[tuple[int, str, int]]:
    """Return (file_va_of_field, owner_segname, orig_va) for all 0xfffffe00 VAs in the kext Mach-O header."""
    va0, off0 = kc.entries[bundle_id]
    m = kc.data
    ncmds = struct.unpack_from("<I", m, off0 + 16)[0]
    p = off0 + 32
    fields: list[tuple[int, str, int]] = []
    for _ in range(ncmds):
        cmd, cmdsize = struct.unpack_from("<II", m, p)
        if cmd == LC_SEGMENT_64:
            segname = m[p + 8:p + 24].split(b"\0", 1)[0].decode("ascii", errors="replace")
            sva = struct.unpack_from("<Q", m, p + 24)[0]
            if (sva >> 32) == 0xFFFFFE00:
                fields.append((va0 + (p + 24 - off0), segname, sva))
            nsects = struct.unpack_from("<I", m, p + 64)[0]
            for j in range(nsects):
                q = p + 72 + 80 * j
                s_seg = m[q + 16:q + 32].split(b"\0", 1)[0].decode("ascii", errors="replace")
                sa = struct.unpack_from("<Q", m, q + 32)[0]
                if (sa >> 32) == 0xFFFFFE00:
                    fields.append((va0 + (q + 32 - off0), s_seg, sa))
        p += cmdsize
    return fields


def extract_personalities_xml(kc: MachOImage) -> tuple[bytes, int]:
    """Extract the 6 USB matching personalities from __PRELINK_INFO,__info and strip bundle-id keys."""
    matches = [s for s in kc.root["sects"] if s[0] == "__PRELINK_INFO" and s[1] == "__info"]
    if len(matches) != 1:
        raise InjectError("kernelcache missing __PRELINK_INFO,__info")
    _, _, _, sz, off, _, _ = matches[0]
    raw_plist = kc.data[off:off + sz].rstrip(b"\0")
    pl = plistlib.loads(raw_plist)
    items = pl.get("_PrelinkInfoDictionary")
    if not isinstance(items, list):
        raise InjectError("__PRELINK_INFO missing _PrelinkInfoDictionary")
    by_bid = {it.get("CFBundleIdentifier"): it for it in items if isinstance(it, dict)}
    personalities = []
    for bid in PERSONALITY_KEXTS:
        entry = by_bid.get(bid)
        if entry is None:
            raise InjectError(f"__PRELINK_INFO missing {bid}")
        pers = entry.get("IOKitPersonalities", {})
        for pname in sorted(pers):
            cleaned = {k: v for k, v in pers[pname].items() if k not in FORBIDDEN_PLIST_KEYS}
            personalities.append(cleaned)
    xml_full = plistlib.dumps(personalities, fmt=plistlib.FMT_XML, sort_keys=True).decode("utf-8")
    lo = xml_full.index("<array>")
    hi = xml_full.rindex("</array>") + len("</array>")
    xml_bytes = xml_full[lo:hi].encode("utf-8")
    for bad in FORBIDDEN_PLIST_KEYS:
        if bad.encode("utf-8") in xml_bytes:
            raise InjectError(f"stripped matching XML still contains {bad}")
    return xml_bytes, len(personalities)


def check_kalloc_views(const_bytes: bytes, kt_ranges: list[tuple[int, int]], kv_ranges: list[tuple[int, int]]) -> None:
    for off, cnt in kt_ranges:
        for i in range(cnt):
            p = off + i * KT_VIEW_SIZE
            u = struct.unpack_from("<8Q", const_bytes, p)
            flags = u[5] & 0xFFFFFFFF
            if u[0] != 0 or u[1] != 0 or u[3] != 0 or u[6] != 0 or u[7] != 0 or (flags & KT_PROCESSED_BIT) != 0:
                raise InjectError(f"kalloc_type_view at __usb_const+{p:#x} not untouched")
    for off, cnt in kv_ranges:
        for i in range(cnt):
            p = off + i * KV_VIEW_SIZE
            u = struct.unpack_from("<10Q", const_bytes, p)
            ver = u[0] & 0xFFFF
            flags = u[9] & 0xFFFFFFFF
            if ver != 1 or u[1] != 0 or u[3] != 0 or u[4] != 0 or u[5] != 0 or u[6] != 0 or (flags & KT_PROCESSED_BIT) != 0:
                raise InjectError(f"kalloc_type_var_view at __usb_const+{p:#x} not untouched")


def pack_stamp(fields: dict) -> bytes:
    body = struct.pack(
        STAMP_BODY_FMT,
        STAMP_MAGIC,
        STAMP_VERSION,
        STAMP_SIZE,
        fields["ios_build"].encode("ascii")[:15].ljust(16, b"\0"),
        bytes.fromhex(fields["bind_sha256"]),
        bytes.fromhex(fields["kc_sha256"]),
        fields["ro_base_va"],
        fields["text_base_va"],
        fields["const_base_va"],
        fields["data_base_va"],
        fields["ro_used"],
        fields["text_used"],
        fields["const_used"],
        fields["data_used"],
        fields["xml_off"],
        fields["xml_len"],
        fields["mod_init_count"],
        fields["kalloc_type_count"],
        fields["kalloc_var_count"],
        len(KEXT_ORDER),
        *fields["mod_init_off"],
        *fields["mod_init_cnt"],
        *fields["kalloc_type_off"],
        *fields["kalloc_type_cnt"],
        *fields["kalloc_var_off"],
        *fields["kalloc_var_cnt"],
        fields["xdci_vtable_off"],
        fields["expected_controller_sz"],
        fields["expected_xdci_sz"],
        fields["expected_personalities"],
        0,
    )
    crc = zlib.crc32(body[:-4]) & 0xFFFFFFFF
    raw = body[:-4] + struct.pack("<I", crc) + b"\0" * (STAMP_SIZE - len(body))
    assert len(raw) == STAMP_SIZE
    return raw


def unpack_stamp(raw: bytes) -> dict:
    if len(raw) < STAMP_SIZE:
        raise InjectError("stamp buffer too short")
    vals = struct.unpack_from(STAMP_BODY_FMT, raw, 0)
    magic, ver, sz, ios_b, bsha, ksha = vals[0:6]
    if magic != STAMP_MAGIC or ver != STAMP_VERSION or sz != STAMP_SIZE:
        raise InjectError(f"invalid stamp header magic={magic:#x} ver={ver} sz={sz}")
    want_crc = vals[-1]
    got_crc = zlib.crc32(raw[:280]) & 0xFFFFFFFF
    if got_crc != want_crc:
        raise InjectError(f"stamp CRC mismatch: got {got_crc:#x}, stored {want_crc:#x}")
    return {
        "ios_build": ios_b.split(b"\0", 1)[0].decode("ascii"),
        "bind_sha256": bsha.hex(),
        "kc_sha256": ksha.hex(),
        "ro_base_va": vals[6],
        "text_base_va": vals[7],
        "const_base_va": vals[8],
        "data_base_va": vals[9],
        "ro_used": vals[10],
        "text_used": vals[11],
        "const_used": vals[12],
        "data_used": vals[13],
        "xml_off": vals[14],
        "xml_len": vals[15],
        "mod_init_count": vals[16],
        "kalloc_type_count": vals[17],
        "kalloc_var_count": vals[18],
        "kext_count": vals[19],
        "mod_init_off": list(vals[20:24]),
        "mod_init_cnt": list(vals[24:28]),
        "kalloc_type_off": list(vals[28:32]),
        "kalloc_type_cnt": list(vals[32:36]),
        "kalloc_var_off": list(vals[36:40]),
        "kalloc_var_cnt": list(vals[40:44]),
        "xdci_vtable_off": vals[44],
        "expected_controller_sz": vals[45],
        "expected_xdci_sz": vals[46],
        "expected_personalities": vals[47],
    }
