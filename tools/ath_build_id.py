#!/usr/bin/env python3
"""Identify the exact tracked K90 station inputs compiled into a build.

This is evidence against mixing local build outputs, not a signature.
No network names, profile data or build-directory paths enter the ID.
"""
from pathlib import Path
import argparse
import hashlib
import re
import struct
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
INPUTS = ("wifi/lx", "tools/ath_build_id.py", "tools/mk-ath12k.sh",
          "xnu/files/bsd/sys/annibale_lx.h", "xnu/files/bsd/sys/annibale_sta.h",
          "xnu/files/bsd/sys/annibale_qmi.h")
PREFIX = b"K90:LX:1:"


def source_id(root=ROOT):
    """Hash names and file contents, independent of absolute paths and mtimes."""
    # Include new uncommitted files for local development; release preflight
    # independently requires the kernel checkout to be clean. Ignore caches.
    files = subprocess.check_output(
        ["git", "-C", str(root), "ls-files", "-z", "--cached", "--others",
         "--exclude-standard", "--", *INPUTS]).split(b"\0")
    selected = set()
    for raw in filter(None, files):
        rel = raw.decode("utf-8")
        if rel in INPUTS or rel.endswith((".c", ".h", ".inc", ".patch", ".S")):
            selected.add(rel)
    for required in (*INPUTS[1:], "wifi/lx/src/lx_join.c", "wifi/lx/src/lx_80211.c",
                     "wifi/lx/src/lx_80211.h", "wifi/lx/src/lx_open.h"):
        if required not in selected:
            raise ValueError(f"missing station input: {required}")
    # Guard also against a newly ignored local translation unit. The build
    # consumes the same two globs without consulting the Git ignore rules.
    for group in ("wifi/lx/src", "wifi/lx/ath12k"):
        if any(p.relative_to(root).as_posix() not in selected for p in (root / group).glob("*.c")):
            raise ValueError("unaccounted station translation unit")
    result = hashlib.sha256(PREFIX)
    for rel in sorted(selected):
        f = root / rel
        if not f.is_file() or f.is_symlink():
            raise ValueError(f"missing or linked station input: {rel}")
        result.update(rel.encode("utf-8") + b"\0")
        result.update(hashlib.sha256(f.read_bytes()).digest())
    return result.hexdigest()


def verify(path, expected, *, object_file):
    """Find the ID in a file-backed ARM64 Mach-O constant section only."""
    if not re.fullmatch("[0-9a-f]{64}", expected):
        raise ValueError("invalid expected station build ID")
    if not path.is_file() or path.is_symlink():
        raise ValueError("missing or linked station artifact")
    blob = path.read_bytes()
    if len(blob) < 32:
        raise ValueError("truncated station artifact")
    magic, arch, _, kind, count, size = struct.unpack_from("<6I", blob)
    if (magic, arch, kind) != (0xfeedfacf, 0x0100000c, 1 if object_file else 2):
        raise ValueError("expected thin arm64 object" if object_file else "expected thin arm64 executable")
    start, end = 32, 32 + size
    if end > len(blob) or count > size // 8:
        raise ValueError("invalid Mach-O command table")
    ids = []
    for _ in range(count):
        if end - start < 8:
            raise ValueError("truncated load command")
        command, length = struct.unpack_from("<II", blob, start)
        if length < 8 or length % 8 or length > end - start:
            raise ValueError("invalid load command size")
        if command == 0x19:
            if length < 72:
                raise ValueError("short segment")
            file_offset, file_size = struct.unpack_from("<QQ", blob, start + 40)
            nsects = struct.unpack_from("<I", blob, start + 64)[0]
            if length != 72 + 80 * nsects or file_offset + file_size > len(blob):
                raise ValueError("invalid segment")
            segment = blob[start + 8:start + 24].rstrip(b"\0")
            for i in range(nsects):
                pos = start + 72 + i * 80
                name, parent = struct.unpack_from("<16s16s", blob, pos)
                if name.rstrip(b"\0") != b"__const" or parent.rstrip(b"\0") != b"__TEXT":
                    continue
                if segment != b"__TEXT" and not (object_file and not segment):
                    raise ValueError("mistagged station segment")
                length64, offset = struct.unpack_from("<QI", blob, pos + 40)
                flags = struct.unpack_from("<I", blob, pos + 64)[0]
                if flags & 0xff or offset < max(end, file_offset) or offset + length64 > file_offset + file_size:
                    raise ValueError("invalid constant section")
                data = blob[offset:offset + length64]
                if data.count(PREFIX) > 1:
                    raise ValueError("ambiguous station marker")
                if PREFIX in data:
                    at = data.index(PREFIX) + len(PREFIX)
                    ids.append(data[at:at + 65])
        start += length
    if start != end or ids != [expected.encode("ascii") + b"\0"]:
        raise ValueError("missing, stale or duplicate linked station build ID")
    return expected


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--object", type=Path)
    p.add_argument("--kernel", type=Path)
    args = p.parse_args()
    current = source_id()
    for path, obj in ((args.object, True), (args.kernel, False)):
        if path is not None:
            verify(path, current, object_file=obj)
    print(current)


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, subprocess.CalledProcessError) as exc:
        sys.exit(f"K90 station build: {exc}")
