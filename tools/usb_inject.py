#!/usr/bin/env python3
"""Formal S8 K1 tool: binding-table generator, offline USB injector, and reverse-decode verifier.

Pure Python 3.10+ standard library only (runs on macOS and Linux without nm/otool).
Extracts Apple's four 23G90 USB Device kexts from the user's local iOS kernelcache
(raw Mach-O or LZFSE-compressed IM4P), relocates and binds every reference into K90's
four 16 KiB-aligned reserved sections (544 KiB total), embeds the stripped matching
personalities and CRC-protected stamp, and independently reverse-decodes and verifies
the output before writing to disk.

Subcommands:
  extract-kc    Decompress an IM4P kernelcache into a raw 64-bit Mach-O
  generate-bind Build usb-bind-23G90.json from kernelcache + verified named.json + K90 kernel
  inject        Inject the four USB kexts + matching XML + stamp into a K90 kernel binary
  verify        Independently reverse-decode and verify an injected K90 kernel binary
"""
import argparse
import collections
import json
import plistlib
import struct
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from usb_macho import (  # noqa: E402
    FORBIDDEN_PLIST_KEYS,
    KEXT_ORDER,
    KMOD_INFO_ADDR_OFFSET,
    KT_VIEW_SIZE,
    KV_VIEW_SIZE,
    RESERVED_SECTIONS,
    S_REGULAR,
    SECTION_TYPE_MASK,
    STAMP_PAGE,
    STAMP_SIZE,
    InjectError,
    MachOImage,
    canonical_bind_bytes,
    check_kalloc_views,
    decode_adrp_page,
    decode_branch_target,
    extract_personalities_xml,
    in_ranges,
    inner_macho_header_va_fields,
    k90_vtables,
    kext_fixups,
    load_kernelcache_bytes,
    pack_stamp,
    sha256_bytes,
    trace_adrp_refs,
    unpack_stamp,
    vtable_runs,
)

PREFERRED_BASE_VTABLES = frozenset({
    "__ZTV8OSObject",
    "__ZTV11OSMetaClass",
    "__ZTV15IORegistryEntry",
    "__ZTV9IOService",
    "__ZTV12IOUserClient",
    "__ZTV13IOEventSource",
    "__ZTV13IOCommandPool",
    "__ZTV12IODMACommand",
    "__ZTV18IOMemoryDescriptor",
    "__ZTV24IOBufferMemoryDescriptor",
})


def cmd_generate_bind(args) -> int:
    kc_bytes = load_kernelcache_bytes(args.kc)
    kc_sha = sha256_bytes(kc_bytes)
    kc = MachOImage(kc_bytes)
    kranges = kc.kernel_ranges()

    named_raw = json.loads(args.named.read_text())
    named = {int(k, 16): v for k, v in named_raw.items()}

    observed_targets: set[int] = set()
    counts = collections.Counter()
    xdci_vtable_va = None
    xdci_vtable_div_sha = None
    kext_meta = []

    for short, bid in KEXT_ORDER:
        fix, hdr = kext_fixups(kc, bid)
        seg_list = []
        for segname, va, vs, _, _ in hdr["segs"]:
            if segname == "__LINKEDIT" or not vs:
                continue
            seg_list.append({"name": segname, "va": hex(va), "size": vs})
            if segname == "__TEXT_EXEC":
                fo = kc.v2o(va)
                assert fo is not None
                for o in range(0, (vs // 4) * 4, 4):
                    x = struct.unpack_from("<I", kc.data, fo + o)[0]
                    if (x & 0x7C000000) == 0x14000000:
                        t = decode_branch_target(va + o, x)
                        if in_ranges(kranges, t):
                            observed_targets.add(t)
                            counts["branch_kernel"] += 1
                        else:
                            counts["branch_kext"] += 1
                    elif (x & 0x9F000000) == 0x90000000:
                        counts["adrp"] += 1
            elif segname == "__DATA":
                fo = kc.v2o(va)
                assert fo is not None
                val = struct.unpack_from("<Q", kc.data, fo + KMOD_INFO_ADDR_OFFSET)[0]
                if val != kc.entries[bid][0]:
                    raise InjectError(f"{short} kmod_info.address mismatch: {val:#x} != {kc.entries[bid][0]:#x}")
                counts["kmod_addr"] += 1

        for _, t in fix.items():
            counts["pointers"] += 1
            if in_ranges(kranges, t[0]):
                observed_targets.add(t[0])

        counts["hdr_vas"] += len(inner_macho_header_va_fields(kc, bid))
        for _, secn, _, sz, _, _, _ in hdr["sects"]:
            if secn == "__mod_init_func":
                counts["mod_init"] += sz // 8
            elif secn == "__kalloc_type":
                counts["kalloc_type"] += sz // KT_VIEW_SIZE
            elif secn == "__kalloc_var":
                counts["kalloc_var"] += sz // KV_VIEW_SIZE

        if short == "XDCI":
            for run in vtable_runs(fix):
                if len(run) == 280:
                    xdci_vtable_va = run[0]
                    divs = ",".join(hex(fix[a][4]) for a in run)
                    xdci_vtable_div_sha = sha256_bytes(divs.encode("ascii"))
                    break

        kext_meta.append({"name": short, "bundle_id": bid, "segments": seg_list})

    if xdci_vtable_va is None or xdci_vtable_div_sha is None:
        raise InjectError("280-slot AppleUSBXDCI vtable not found")

    missing_names = sorted(observed_targets - set(named))
    if missing_names:
        raise InjectError(f"{len(missing_names)} kernel targets missing from {args.named}")
    kernel_targets = {hex(a): named[a] for a in sorted(observed_targets)}

    _, n_pers = extract_personalities_xml(kc)
    counts["personalities"] = n_pers

    k90 = MachOImage(args.k90_kernel.read_bytes())
    ext_syms, by_addr = k90.external_symbols()
    missing_k90 = sorted({sym for sym in kernel_targets.values() if sym not in ext_syms})
    if missing_k90:
        raise InjectError(f"reference K90 kernel missing {len(missing_k90)} external symbols: {missing_k90[:10]}")
    vtables = k90_vtables(k90, ext_syms, by_addr)

    inherited_map: dict[str, dict[int, str]] = collections.defaultdict(dict)
    inherited_total = 0
    for short, bid in KEXT_ORDER:
        fix, _ = kext_fixups(kc, bid)
        for run in vtable_runs(fix):
            if fix[run[0]][4] == 0 or len({fix[a][4] for a in run}) < len(run) * 0.8:
                continue
            inh = [(i, named[fix[a][0]]) for i, a in enumerate(run)
                   if fix[a][0] in named and "__cxa_pure" not in named[fix[a][0]]]
            if not inh:
                continue
            best_sym = max(
                vtables,
                key=lambda s: (
                    sum(1 for i, m in inh if i < len(vtables[s]) and m in by_addr[vtables[s][i]]),
                    1 if s in PREFERRED_BASE_VTABLES else 0,
                    0 if ("Annibale" in s or "Mini" in s) else 1,
                    -len(vtables[s]),
                    s,
                ),
            )
            bv = vtables[best_sym]
            for i, m in inh:
                if i >= len(bv) or m not in by_addr[bv[i]]:
                    raise InjectError(f"inherited vtable mismatch in {short} vs {best_sym}[{i}]: want {m}")
                inherited_map[best_sym][i] = m
                inherited_total += 1

    inherited_vtables = [
        {"base_vtable": base, "slots": [[idx, inherited_map[base][idx]] for idx in sorted(inherited_map[base])]}
        for base in sorted(inherited_map)
    ]

    bind = {
        "format_version": 1,
        "ios_build": args.ios_build,
        "kc_sha256": kc_sha,
        "kc_bytes": len(kc_bytes),
        "kexts": kext_meta,
        "abi": {
            "controller_size": 0x430,
            "xdci_size": 0x2638,
            "xdci_vtable_va": hex(xdci_vtable_va),
            "xdci_vtable_slots": 280,
            "xdci_vtable_div_sha256": xdci_vtable_div_sha,
            "inherited_slot_checks": inherited_total,
        },
        "expected_counts": {k: counts[k] for k in sorted(counts)},
        "kernel_targets": kernel_targets,
        "inherited_vtables": inherited_vtables,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(bind, indent=2, sort_keys=True) + "\n")
    print(
        f"generated {args.output}: targets={len(kernel_targets)} inherited_slots={inherited_total} "
        f"base_vtables={len(inherited_vtables)} counts={dict(counts)}"
    )
    return 0


def locate_reserved_sections(k90: MachOImage) -> dict[str, tuple[int, int, int]]:
    """Return {segname: (va, size, fileoff)} for all 4 reserved sections after strict checks."""
    found: dict[str, tuple[int, int, int]] = {}
    for seg_key, (want_seg, want_sect, want_cap, want_prot, want_seg_flags) in RESERVED_SECTIONS.items():
        if want_seg not in k90.root["seg_meta"]:
            raise InjectError(f"K90 kernel missing segment {want_seg}")
        _, _, _, _, _, initprot, segflags = k90.root["seg_meta"][want_seg]
        if initprot != want_prot:
            raise InjectError(f"{want_seg} initprot {initprot:#x} != expected {want_prot:#x}")
        if want_seg_flags and (segflags & want_seg_flags) != want_seg_flags:
            raise InjectError(f"{want_seg} missing required segment flags {want_seg_flags:#x}")
        matches = [s for s in k90.root["sects"] if s[0] == want_seg and s[1] == want_sect]
        if len(matches) != 1:
            raise InjectError(f"K90 kernel must have exactly one {want_seg},{want_sect} (got {len(matches)})")
        _, _, sa, sz, soff, _, sflags = matches[0]
        if (sflags & SECTION_TYPE_MASK) != S_REGULAR:
            raise InjectError(f"{want_seg},{want_sect} must be file-backed S_REGULAR (flags={sflags:#x})")
        if sz != want_cap:
            raise InjectError(f"{want_seg},{want_sect} size {sz:#x} != expected {want_cap:#x}")
        if (sa & 0x3FFF) != 0:
            raise InjectError(f"{want_seg},{want_sect} VA {sa:#x} not 16 KiB aligned")
        if soff == 0 or soff + sz > len(k90.data):
            raise InjectError(f"{want_seg},{want_sect} file range {soff:#x}+{sz:#x} out of bounds")
        found[seg_key] = (sa, sz, soff)

    by_va = sorted((va, va + sz, k) for k, (va, sz, _) in found.items())
    for (a0, a1, k0), (b0, _, k1) in zip(by_va, by_va[1:]):
        if a1 > b0:
            raise InjectError(f"reserved sections overlap in VA: {k0} and {k1}")
    by_fo = sorted((fo, fo + sz, k) for k, (_, sz, fo) in found.items())
    for (a0, a1, k0), (b0, _, k1) in zip(by_fo, by_fo[1:]):
        if a1 > b0:
            raise InjectError(f"reserved sections overlap in file: {k0} and {k1}")
    return found


def verify_k90_abi(k90: MachOImage, bind: dict) -> tuple[dict[str, int], dict[int, list[str]]]:
    ext_syms, by_addr = k90.external_symbols()
    targets: dict[int, str] = {int(k, 16): v for k, v in bind["kernel_targets"].items()}
    missing = sorted({sym for sym in targets.values() if sym not in ext_syms})
    if missing:
        dups = [sym for sym in missing if sym in getattr(k90, "_dup_ext", {})]
        if dups:
            raise InjectError(f"ambiguous duplicate external symbols in K90 kernel: {dups[:8]}")
        raise InjectError(f"K90 kernel missing {len(missing)} required external symbols: {missing[:8]}")
    vtables = k90_vtables(k90, ext_syms, by_addr)
    for entry in bind["inherited_vtables"]:
        bv_name = entry["base_vtable"]
        if bv_name not in vtables:
            raise InjectError(f"K90 kernel missing base vtable {bv_name}")
        bv = vtables[bv_name]
        for idx, want_sym in entry["slots"]:
            if idx >= len(bv) or want_sym not in by_addr[bv[idx]]:
                got = by_addr[bv[idx]][0] if idx < len(bv) else "<oob>"
                raise InjectError(f"K90 ABI break: {bv_name}[{idx}] is {got}, expected {want_sym}")
    return ext_syms, by_addr


def compute_layout(kc: MachOImage, res: dict[str, tuple[int, int, int]]):
    """Compute page-offset-preserving destination VAs for all 4 kexts inside the 4 reserved sections."""
    cur = {
        "__TEXT": res["__TEXT"][0] + STAMP_PAGE,
        "__TEXT_EXEC": res["__TEXT_EXEC"][0],
        "__DATA_CONST": res["__DATA_CONST"][0],
        "__DATA": res["__DATA"][0],
    }
    kx: dict[str, list[tuple[int, int, int, str, int]]] = {}
    for short, bid in KEXT_ORDER:
        hdr = kc.parse_header(kc.entries[bid][1])
        own = []
        for segname, va, vs, _, fs in hdr["segs"]:
            if segname == "__LINKEDIT" or not vs:
                continue
            d = cur[segname]
            d += (va - d) & 0xFFF
            cap_end = res[segname][0] + res[segname][1]
            if d + vs > cap_end:
                raise InjectError(f"{short} {segname} overflows reserved section")
            own.append((va, va + vs, d, segname, fs))
            cur[segname] = d + vs
        kx[short] = own
    used = {sn: cur[sn] - res[sn][0] for sn in RESERVED_SECTIONS}
    return kx, used


def map_kext_va(segmap: list[tuple[int, int, int, str, int]], va: int) -> int | None:
    for lo, hi, dst, _, _ in segmap:
        if lo <= va <= hi:
            return dst + (va - lo)
    return None


def verify_injected_bytes(kc_bytes: bytes, bind: dict, k90_bytes: bytes) -> dict:
    kc_sha = sha256_bytes(kc_bytes)
    if kc_sha != bind["kc_sha256"]:
        raise InjectError(f"kernelcache SHA-256 mismatch: {kc_sha} != {bind['kc_sha256']}")
    bind_sha = sha256_bytes(canonical_bind_bytes(bind))

    kc = MachOImage(kc_bytes)
    kranges = kc.kernel_ranges()
    k90 = MachOImage(k90_bytes)
    res = locate_reserved_sections(k90)
    ext_syms, by_addr = verify_k90_abi(k90, bind)
    targets: dict[int, str] = {int(k, 16): v for k, v in bind["kernel_targets"].items()}
    kx, _ = compute_layout(kc, res)
    segmap = [seg for short, _ in KEXT_ORDER for seg in kx[short]]

    ro_va, ro_cap, ro_fo = res["__TEXT"]
    text_va, text_cap, text_fo = res["__TEXT_EXEC"]
    const_va, const_cap, const_fo = res["__DATA_CONST"]
    data_va, data_cap, data_fo = res["__DATA"]

    ro_sec = k90_bytes[ro_fo:ro_fo + ro_cap]
    text_sec = k90_bytes[text_fo:text_fo + text_cap]
    const_sec = k90_bytes[const_fo:const_fo + const_cap]
    data_sec = k90_bytes[data_fo:data_fo + data_cap]

    st = unpack_stamp(ro_sec[:STAMP_SIZE])
    if st["bind_sha256"] != bind_sha or st["kc_sha256"] != kc_sha or st["ios_build"] != bind["ios_build"]:
        raise InjectError("stamp digest or ios_build mismatch")
    if (st["ro_base_va"], st["text_base_va"], st["const_base_va"], st["data_base_va"]) != (
        ro_va, text_va, const_va, data_va
    ):
        raise InjectError("stamp section base VAs do not match K90 Mach-O")
    if (st["ro_used"] > ro_cap or st["text_used"] > text_cap or
            st["const_used"] > const_cap or st["data_used"] > data_cap):
        raise InjectError("stamp used spans exceed reserved section capacities")

    x0, xlen = st["xml_off"], st["xml_len"]
    if x0 < STAMP_PAGE or x0 + xlen >= st["ro_used"] or ro_sec[x0 + xlen] != 0:
        raise InjectError("stamp XML range invalid or missing NUL terminator")
    xml_raw = ro_sec[x0:x0 + xlen]
    for bad in FORBIDDEN_PLIST_KEYS:
        if bad.encode("utf-8") in xml_raw:
            raise InjectError(f"injected XML carries forbidden key {bad}")
    parsed_xml = plistlib.loads(b'<plist version="1.0">' + xml_raw + b"</plist>")
    if not isinstance(parsed_xml, list) or len(parsed_xml) != bind["expected_counts"]["personalities"]:
        raise InjectError("injected XML does not parse to expected personality array")

    check_kalloc_views(
        const_sec,
        list(zip(st["kalloc_type_off"], st["kalloc_type_cnt"])),
        list(zip(st["kalloc_var_off"], st["kalloc_var_cnt"])),
    )
    if (sum(st["mod_init_cnt"]) != bind["expected_counts"]["mod_init"] or
            sum(st["kalloc_type_cnt"]) != bind["expected_counts"]["kalloc_type"] or
            sum(st["kalloc_var_cnt"]) != bind["expected_counts"]["kalloc_var"]):
        raise InjectError("stamp metadata counts mismatch")

    sec_bufs = {"__TEXT": (ro_va, ro_sec), "__TEXT_EXEC": (text_va, text_sec),
                "__DATA_CONST": (const_va, const_sec), "__DATA": (data_va, data_sec)}
    verified = collections.Counter()

    for idx, (short, bid) in enumerate(KEXT_ORDER):
        fix, hdr = kext_fixups(kc, bid)
        own = kx[short]

        for _, secn, sva, ssz, _, _, _ in hdr["sects"]:
            if secn == "__mod_init_func":
                rel_off = map_kext_va(segmap, sva) - const_va
                if rel_off != st["mod_init_off"][idx] or ssz // 8 != st["mod_init_cnt"][idx]:
                    raise InjectError(f"{short} mod_init_func stamp metadata mismatch")
                for i in range(ssz // 8):
                    fn_va = struct.unpack_from("<Q", const_sec, rel_off + 8 * i)[0]
                    if not (text_va <= fn_va < text_va + st["text_used"]) or (fn_va & 3) != 0:
                        raise InjectError(f"{short} mod_init_func[{i}]={fn_va:#x} out of __usb_text")
                    verified["mod_init"] += 1

        for a, t in fix.items():
            dst_va = map_kext_va(segmap, a)
            assert dst_va is not None
            owner_seg = next(s for lo, hi, _, s, _ in own if lo <= a < hi)
            s_va, s_buf = sec_bufs[owner_seg]
            got_val = struct.unpack_from("<Q", s_buf, dst_va - s_va)[0]
            want_val = ext_syms[targets[t[0]]] if in_ranges(kranges, t[0]) else map_kext_va(segmap, t[0])
            if got_val != want_val:
                raise InjectError(f"pointer mismatch in {short} at {dst_va:#x}: got {got_val:#x}, want {want_val:#x}")
            verified["pointers"] += 1

        _, _, data_dst, _, _ = next(x for x in own if x[3] == "__DATA")
        text_dst = next(x[2] for x in own if x[3] == "__TEXT")
        got_kmod = struct.unpack_from("<Q", data_sec, (data_dst - data_va) + KMOD_INFO_ADDR_OFFSET)[0]
        if got_kmod != text_dst:
            raise InjectError(f"{short} kmod_info.address {got_kmod:#x} != {text_dst:#x}")
        verified["kmod_addr"] += 1

        t_lo, t_hi, t_dst, _, _ = next(x for x in own if x[3] == "__TEXT_EXEC")
        nwords = (t_hi - t_lo) // 4
        orig_fo = kc.v2o(t_lo)
        assert orig_fo is not None
        wo = struct.unpack_from(f"<{nwords}I", kc.data, orig_fo)
        wn = struct.unpack_from(f"<{nwords}I", text_sec, t_dst - text_va)
        for i, (xo, xn) in enumerate(zip(wo, wn)):
            if (xo & 0x7C000000) == 0x14000000:
                if (xn & 0xFC000000) != (xo & 0xFC000000):
                    raise InjectError(f"{short} branch opcode changed at {t_dst + 4 * i:#x}")
                orig_t = decode_branch_target(t_lo + 4 * i, xo)
                new_t = decode_branch_target(t_dst + 4 * i, xn)
                if in_ranges(kranges, orig_t):
                    want_sym = targets[orig_t]
                    if want_sym not in by_addr.get(new_t, ()):
                        raise InjectError(f"{short} kernel branch at {t_dst + 4 * i:#x} -> {new_t:#x}, want {want_sym}")
                    verified["branch_kernel"] += 1
                else:
                    want_t = map_kext_va(segmap, orig_t)
                    if new_t != want_t:
                        raise InjectError(f"{short} kext branch at {t_dst + 4 * i:#x} -> {new_t:#x}, want {want_t:#x}")
                    verified["branch_kext"] += 1
            elif (xo & 0x9F000000) == 0x90000000:
                if (xn & 0x9F00001F) != (xo & 0x9F00001F):
                    raise InjectError(f"{short} ADRP rd/op changed at {t_dst + 4 * i:#x}")
                verified["adrp"] += 1
            elif xo != xn:
                raise InjectError(f"{short} unexpected instruction edit at {t_dst + 4 * i:#x}: {xo:#x} -> {xn:#x}")

        refs_o = trace_adrp_refs(t_lo, wo)
        refs_n = trace_adrp_refs(t_dst, wn)
        if len(refs_o) != len(refs_n):
            raise InjectError(f"{short} ADRP consumer count mismatch: {len(refs_o)} vs {len(refs_n)}")
        for (io, po), (in_, pn) in zip(refs_o, refs_n):
            want_p = map_kext_va(segmap, po)
            if io != in_ or pn != want_p:
                raise InjectError(f"{short} ADRP ref mismatch at insn {io}: got {pn:#x}, want {want_p!r}")
            verified["adrp_consumers"] += 1

    # Scan ALL 4 reserved sections at 4-byte alignment (covers 8-byte too) for zero 0xfffffe00 VAs
    for seg_key, (s_va, s_buf) in sec_bufs.items():
        for pos in range(0, len(s_buf) - 7, 4):
            val = struct.unpack_from("<Q", s_buf, pos)[0]
            if (val >> 32) == 0xFFFFFE00:
                raise InjectError(f"residual stock VA {val:#x} in {seg_key}+{pos:#x} (VA {s_va + pos:#x})")

    for key in ("pointers", "adrp", "branch_kernel", "branch_kext", "kmod_addr", "mod_init"):
        if verified[key] != bind["expected_counts"][key]:
            raise InjectError(f"verified {key}={verified[key]} != expected {bind['expected_counts'][key]}")

    return {
        "status": "PASS",
        "ios_build": st["ios_build"],
        "kc_sha256": kc_sha,
        "bind_sha256": bind_sha,
        "verified": dict(verified),
        "residual_stock_vas": 0,
        "personalities": len(parsed_xml),
        "sections_used": {
            "__usb_ro": st["ro_used"],
            "__usb_text": st["text_used"],
            "__usb_const": st["const_used"],
            "__usb_data": st["data_used"],
        },
    }


def inject_bytes(kc_bytes: bytes, bind: dict, k90_bytes: bytes) -> tuple[bytes, dict]:
    kc_sha = sha256_bytes(kc_bytes)
    if kc_sha != bind["kc_sha256"]:
        raise InjectError(f"kernelcache SHA-256 mismatch: {kc_sha} != {bind['kc_sha256']}")
    bind_sha = sha256_bytes(canonical_bind_bytes(bind))

    kc = MachOImage(kc_bytes)
    kranges = kc.kernel_ranges()
    k90 = MachOImage(k90_bytes)
    res = locate_reserved_sections(k90)
    ext_syms, _ = verify_k90_abi(k90, bind)
    targets: dict[int, str] = {int(k, 16): v for k, v in bind["kernel_targets"].items()}

    for seg_key, (_, sz, fo) in res.items():
        if any(k90_bytes[fo:fo + sz]):
            raise InjectError(f"{seg_key} reserved section is non-zero (already injected or corrupted)")

    kx, used = compute_layout(kc, res)
    segmap = [seg for short, _ in KEXT_ORDER for seg in kx[short]]

    bufs = {sn: bytearray(res[sn][1]) for sn in RESERVED_SECTIONS}
    rewrites = collections.Counter()
    mod_init_off, mod_init_cnt = [], []
    kt_off, kt_cnt = [], []
    kv_off, kv_cnt = [], []

    for short, bid in KEXT_ORDER:
        own = kx[short]
        fix, hdr = kext_fixups(kc, bid)

        mi_o = mi_c = kt_o = kt_c = kv_o = kv_c = 0
        const_base = res["__DATA_CONST"][0]
        for _, secn, sva, ssz, _, _, _ in hdr["sects"]:
            if secn == "__mod_init_func":
                mi_o = map_kext_va(segmap, sva) - const_base
                mi_c = ssz // 8
            elif secn == "__kalloc_type":
                kt_o = map_kext_va(segmap, sva) - const_base
                kt_c = ssz // KT_VIEW_SIZE
            elif secn == "__kalloc_var":
                kv_o = map_kext_va(segmap, sva) - const_base
                kv_c = ssz // KV_VIEW_SIZE
        mod_init_off.append(mi_o)
        mod_init_cnt.append(mi_c)
        kt_off.append(kt_o)
        kt_cnt.append(kt_c)
        kv_off.append(kv_o)
        kv_cnt.append(kv_c)

        for lo, hi, dst, sn, _ in own:
            fo = kc.v2o(lo)
            if fo is None:
                raise InjectError(f"{short} {sn} VA {lo:#x} unmapped in kernelcache")
            seg_data = bytearray(kc.data[fo:fo + (hi - lo)])
            for a, t in fix.items():
                if lo <= a < hi:
                    nv = ext_syms[targets[t[0]]] if in_ranges(kranges, t[0]) else map_kext_va(segmap, t[0])
                    if nv is None:
                        raise InjectError(f"{short} unmapped chained pointer target {t[0]:#x} at {a:#x}")
                    struct.pack_into("<Q", seg_data, a - lo, nv)
                    rewrites["pointers"] += 1

            if sn == "__TEXT_EXEC":
                for o in range(0, (len(seg_data) // 4) * 4, 4):
                    x = struct.unpack_from("<I", seg_data, o)[0]
                    pc, np = lo + o, dst + o
                    if (x & 0x7C000000) == 0x14000000:
                        t = decode_branch_target(pc, x)
                        if in_ranges(kranges, t):
                            nt = ext_syms[targets[t]]
                            rewrites["branch_kernel"] += 1
                        else:
                            nt = map_kext_va(segmap, t)
                            if nt is None:
                                raise InjectError(f"{short} unmapped branch target {t:#x} at {pc:#x}")
                            rewrites["branch_kext"] += 1
                        dl = nt - np
                        if (dl & 3) != 0 or not (-(1 << 27) <= dl < (1 << 27)):
                            raise InjectError(f"{short} branch out of +-128 MiB range: {dl:#x}")
                        struct.pack_into("<I", seg_data, o, (x & 0xFC000000) | ((dl >> 2) & 0x3FFFFFF))
                    elif (x & 0x9F000000) == 0x90000000:
                        pg = decode_adrp_page(pc, x)
                        cands = [(L, D) for L, H, D, _, _ in own if (L & ~0xFFF) <= pg < H]
                        if len(cands) != 1:
                            raise InjectError(f"{short} ADRP at {pc:#x} page {pg:#x} matched {len(cands)} segments")
                        q = ((pg - (cands[0][0] & ~0xFFF) + (cands[0][1] & ~0xFFF)) - (np & ~0xFFF)) >> 12
                        if not (-(1 << 20) <= q < (1 << 20)):
                            raise InjectError(f"{short} ADRP delta {q:#x} out of range")
                        enc = (x & 0x9F00001F) | ((q & 3) << 29) | (((q >> 2) & 0x7FFFF) << 5)
                        struct.pack_into("<I", seg_data, o, enc)
                        rewrites["adrp"] += 1

            elif sn == "__TEXT":
                for field_va, owner_seg, orig_va in inner_macho_header_va_fields(kc, bid):
                    off_in_seg = field_va - lo
                    if not (0 <= off_in_seg <= len(seg_data) - 8):
                        raise InjectError(f"{short} inner Mach-O field {field_va:#x} outside __TEXT")
                    new_va = 0 if owner_seg == "__LINKEDIT" else (map_kext_va(segmap, orig_va) or 0)
                    struct.pack_into("<Q", seg_data, off_in_seg, new_va)
                    rewrites["hdr_vas"] += 1

            elif sn == "__DATA":
                text_dst = next(x[2] for x in own if x[3] == "__TEXT")
                struct.pack_into("<Q", seg_data, KMOD_INFO_ADDR_OFFSET, text_dst)
                rewrites["kmod_addr"] += 1

            rel = dst - res[sn][0]
            bufs[sn][rel:rel + len(seg_data)] = seg_data

    xml_bytes, n_pers = extract_personalities_xml(kc)
    xml_off = (used["__TEXT"] + 7) & ~7
    ro_total = xml_off + len(xml_bytes) + 1
    if ro_total > res["__TEXT"][1]:
        raise InjectError(f"__TEXT,__usb_ro overflow with XML: {ro_total:#x} > {res['__TEXT'][1]:#x}")
    bufs["__TEXT"][xml_off:xml_off + len(xml_bytes)] = xml_bytes
    bufs["__TEXT"][xml_off + len(xml_bytes)] = 0
    used["__TEXT"] = ro_total

    check_kalloc_views(bytes(bufs["__DATA_CONST"]), list(zip(kt_off, kt_cnt)), list(zip(kv_off, kv_cnt)))

    xdci_vtable_va = int(bind["abi"]["xdci_vtable_va"], 16)
    xdci_vtable_dst = map_kext_va(segmap, xdci_vtable_va)
    if xdci_vtable_dst is None:
        raise InjectError("AppleUSBXDCI vtable VA unmapped")

    bufs["__TEXT"][0:STAMP_SIZE] = pack_stamp({
        "ios_build": bind["ios_build"],
        "bind_sha256": bind_sha,
        "kc_sha256": kc_sha,
        "ro_base_va": res["__TEXT"][0],
        "text_base_va": res["__TEXT_EXEC"][0],
        "const_base_va": res["__DATA_CONST"][0],
        "data_base_va": res["__DATA"][0],
        "ro_used": used["__TEXT"],
        "text_used": used["__TEXT_EXEC"],
        "const_used": used["__DATA_CONST"],
        "data_used": used["__DATA"],
        "xml_off": xml_off,
        "xml_len": len(xml_bytes),
        "mod_init_count": sum(mod_init_cnt),
        "kalloc_type_count": sum(kt_cnt),
        "kalloc_var_count": sum(kv_cnt),
        "mod_init_off": mod_init_off,
        "mod_init_cnt": mod_init_cnt,
        "kalloc_type_off": kt_off,
        "kalloc_type_cnt": kt_cnt,
        "kalloc_var_off": kv_off,
        "kalloc_var_cnt": kv_cnt,
        "xdci_vtable_off": xdci_vtable_dst - res["__DATA_CONST"][0],
        "expected_controller_sz": bind["abi"]["controller_size"],
        "expected_xdci_sz": bind["abi"]["xdci_size"],
        "expected_personalities": n_pers,
    })

    out = bytearray(k90_bytes)
    for sn, (_, sz, fo) in res.items():
        out[fo:fo + sz] = bufs[sn]
    out_bytes = bytes(out)

    report = verify_injected_bytes(kc_bytes, bind, out_bytes)
    report["rewrites"] = dict(rewrites)
    return out_bytes, report


def cmd_extract_kc(args) -> int:
    kc_bytes = load_kernelcache_bytes(args.input)
    got_sha = sha256_bytes(kc_bytes)
    if args.expect_sha256 and got_sha != args.expect_sha256.lower():
        raise InjectError(f"decompressed kernelcache SHA-256 {got_sha} != expected {args.expect_sha256}")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_bytes(kc_bytes)
    print(f"extracted {args.output}: {len(kc_bytes)} bytes, sha256 {got_sha}")
    return 0


def cmd_inject(args) -> int:
    kc_bytes = load_kernelcache_bytes(args.kc)
    bind = json.loads(args.bind.read_text())
    k90_bytes = args.kernel.read_bytes()
    out_bytes, report = inject_bytes(kc_bytes, bind, k90_bytes)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_bytes(out_bytes)
    if args.report:
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n")
    print(
        f"injected {args.output}: sha256={sha256_bytes(out_bytes)} "
        f"rewrites={report['rewrites']} residual_stock_vas=0"
    )
    return 0


def cmd_verify(args) -> int:
    kc_bytes = load_kernelcache_bytes(args.kc)
    bind = json.loads(args.bind.read_text())
    k90_bytes = args.kernel.read_bytes()
    report = verify_injected_bytes(kc_bytes, bind, k90_bytes)
    if args.report:
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n")
    print(f"verify PASS: {args.kernel} verified={report['verified']} residual_stock_vas=0")
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("extract-kc", help="decompress an IM4P kernelcache into a 64-bit Mach-O")
    p.add_argument("input", type=Path)
    p.add_argument("-o", "--output", type=Path, required=True)
    p.add_argument("--expect-sha256", default="")

    p = sub.add_parser("generate-bind", help="generate usb-bind JSON from KC + named.json + K90 kernel")
    p.add_argument("--kc", type=Path, required=True)
    p.add_argument("--named", type=Path, required=True)
    p.add_argument("--k90-kernel", type=Path, required=True)
    p.add_argument("--ios-build", default="23G90")
    p.add_argument("-o", "--output", type=Path, required=True)

    p = sub.add_parser("inject", help="inject 23G90 USB kexts + XML + stamp into K90 kernel")
    p.add_argument("--kc", type=Path, required=True)
    p.add_argument("--bind", type=Path, required=True)
    p.add_argument("--kernel", type=Path, required=True)
    p.add_argument("-o", "--output", type=Path, required=True)
    p.add_argument("--report", type=Path)

    p = sub.add_parser("verify", help="independently reverse-decode and verify an injected K90 kernel")
    p.add_argument("--kc", type=Path, required=True)
    p.add_argument("--bind", type=Path, required=True)
    p.add_argument("--kernel", type=Path, required=True)
    p.add_argument("--report", type=Path)

    args = ap.parse_args(argv)
    try:
        if args.cmd == "extract-kc":
            return cmd_extract_kc(args)
        if args.cmd == "generate-bind":
            return cmd_generate_bind(args)
        if args.cmd == "inject":
            return cmd_inject(args)
        return cmd_verify(args)
    except InjectError as exc:
        print(f"usb_inject: ERROR: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
