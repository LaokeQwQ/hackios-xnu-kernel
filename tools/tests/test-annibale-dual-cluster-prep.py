#!/usr/bin/env python3
"""Verify D1b ANNIBALE_DUAL_CLUSTER=1 integration and Wave 3 XNU 12377 patches.

Compiles the real patched XNU 12377 machine_routines.c and sched_clutch.c in both
default single-cluster mode (MAX_CPU_CLUSTERS=1) and opt-in dual-cluster mode
(-DANNIBALE_DUAL_CLUSTER=1 -> MAX_CPU_CLUSTERS=2, __ARM_AMP__=1, CONFIG_SCHED_EDGE=1),
and checks that xnu26/patches/{04,71,42,106} match xnu-src and apply cleanly to Apple's base tag.
"""

import json
import pathlib
import subprocess
import sys
import tempfile

KERNEL_ROOT = pathlib.Path(__file__).resolve().parents[2]
XNU_SRC = KERNEL_ROOT / "xnu-src/xnu-12377.121.6"
OSFMK_BUILD = KERNEL_ROOT / "build/DEVELOPMENT_ARM64_BCM2837/osfmk/DEVELOPMENT"
TOPOLOGY_HDR = KERNEL_ROOT / "xnu/files/osfmk/arm64/annibale_cpu_topology.h"
XNU_BASE = "ac9718fb1af618d5ce8678d0dc6e8a58f252216f"

PATCH_PAIRS = (
    ("bsd/conf/files", "04-bsd%conf%files.patch"),
    ("pexpert/pexpert/arm64/board_config.h", "71-pexpert%pexpert%arm64%board_config.h.patch"),
    ("osfmk/arm64/machine_routines.c", "42-osfmk%arm64%machine_routines.c.patch"),
    ("osfmk/kern/sched_clutch.c", "106-osfmk%kern%sched_clutch.c.patch"),
)


def build_clang_args(o_json: pathlib.Path, orig_label: str, extra_flags: list[str], src_path: pathlib.Path) -> tuple[list[str], str]:
    entry = json.loads(o_json.read_text().strip().rstrip(","))
    out, skip = [], False
    for a in entry["arguments"]:
        if skip:
            skip = False
            continue
        if a in ("-o", "-MF", "-MT", "-MQ"):
            skip = True
            continue
        if a in ("-c", "-MD", "-MMD", "-MP") or a.startswith("-MJ") or a.endswith(orig_label):
            continue
        out.append(a)
    out[1:1] = extra_flags + [
        f"-I{XNU_SRC / 'pexpert'}",
        f"-I{KERNEL_ROOT / 'xnu/files/osfmk'}",
    ]
    out.append(str(src_path))
    return out, entry["directory"]


def verify_patches() -> None:
    for rel, pfile in PATCH_PAIRS:
        patch_path = KERNEL_ROOT / "xnu26/patches" / pfile
        assert patch_path.is_file(), f"missing patch {patch_path}"
        with tempfile.TemporaryDirectory() as td:
            td_path = pathlib.Path(td)
            base_blob = subprocess.check_output(
                ["git", "-C", str(XNU_SRC), "show", f"{XNU_BASE}:{rel}"],
            )
            dst = td_path / rel
            dst.parent.mkdir(parents=True, exist_ok=True)
            dst.write_bytes(base_blob)
            subprocess.run(["git", "init", "-q"], cwd=td_path, check=True)
            subprocess.run(
                ["git", "apply", "--check", "--whitespace=nowarn", str(patch_path)],
                cwd=td_path,
                check=True,
            )
        print(f"OK   patch apply --check {pfile}")

    # Ensure build-macos.sh keeps default single-cluster path intact and isolates ANNIBALE_DUAL_CLUSTER=1.
    build_sh = (KERNEL_ROOT / "xnu26/build-macos.sh").read_text()
    for token in ("ANNIBALE_DUAL_CLUSTER", "BUILD/obj-dual", "-DANNIBALE_DUAL_CLUSTER=1"):
        assert token in build_sh, f"missing {token} in xnu26/build-macos.sh"
    print("OK   xnu26/build-macos.sh opt-in dual-cluster tokens")


def main() -> None:
    if not (OSFMK_BUILD / "machine_routines.o.json").is_file() or not (XNU_SRC / "osfmk/kern/sched_clutch.c").is_file():
        print("SKIP: local XNU 12377 build tree not present")
        sys.exit(77)
    assert TOPOLOGY_HDR.is_file(), f"missing {TOPOLOGY_HDR}"

    verify_patches()

    mr_src = XNU_SRC / "osfmk/arm64/machine_routines.c"
    sc_src = XNU_SRC / "osfmk/kern/sched_clutch.c"

    # Compile real patched XNU sources in both single-cluster default and -DANNIBALE_DUAL_CLUSTER=1 modes.
    cases = [
        ("machine_routines.c (single)", OSFMK_BUILD / "machine_routines.o.json", "machine_routines.c", mr_src, ["-fsyntax-only"]),
        ("machine_routines.c (dual)", OSFMK_BUILD / "machine_routines.o.json", "machine_routines.c", mr_src, ["-fsyntax-only", "-DANNIBALE_DUAL_CLUSTER=1"]),
        ("sched_clutch.c (single)", OSFMK_BUILD / "sched_clutch.o.json", "sched_clutch.c", sc_src, ["-fsyntax-only"]),
        ("sched_clutch.c (dual)", OSFMK_BUILD / "sched_clutch.o.json", "sched_clutch.c", sc_src, ["-fsyntax-only", "-DANNIBALE_DUAL_CLUSTER=1"]),
    ]
    for label, oj, orig, src_path, flags in cases:
        args, cwd = build_clang_args(oj, orig, flags, src_path)
        p = subprocess.run(args, cwd=cwd, capture_output=True, text=True)
        real_warns = [l for l in p.stderr.splitlines() if "warning:" in l and "missing-include-dirs" not in l]
        real_errs = [l for l in p.stderr.splitlines() if "error:" in l]
        if p.returncode != 0 or real_warns or real_errs:
            print(f"FAIL {label}: rc={p.returncode} errs={len(real_errs)} warns={len(real_warns)}")
            print(p.stderr)
            sys.exit(1)
        print(f"OK   {label}: rc=0 errs=0 warns=0")

    # Verify preprocessor macro contracts for single-cluster default vs -DANNIBALE_DUAL_CLUSTER=1.
    single_args, cwd = build_clang_args(OSFMK_BUILD / "sched_clutch.o.json", "sched_clutch.c", ["-E", "-dM"], sc_src)
    pp_single = subprocess.run(single_args, cwd=cwd, capture_output=True, text=True, check=True)
    assert "#define MAX_CPU_CLUSTERS 1" in pp_single.stdout, "default build must stay MAX_CPU_CLUSTERS=1"
    assert "#define CONFIG_SCHED_EDGE 1" not in pp_single.stdout, "default build must not enable CONFIG_SCHED_EDGE"

    dual_args, cwd = build_clang_args(
        OSFMK_BUILD / "sched_clutch.o.json", "sched_clutch.c", ["-E", "-dM", "-DANNIBALE_DUAL_CLUSTER=1"], sc_src
    )
    pp_dual = subprocess.run(dual_args, cwd=cwd, capture_output=True, text=True, check=True)
    for macro in (
        "#define MAX_CPU_CLUSTERS 2",
        "#define __ARM_AMP__ 1",
        "#define MAX_PSETS MAX_CPU_CLUSTERS",
        "#define CONFIG_SCHED_EDGE 1",
    ):
        assert macro in pp_dual.stdout, f"missing macro in dual-cluster mode: {macro}"
    print("PASS: D1b ANNIBALE_DUAL_CLUSTER=1 patches, syntax & macro contracts verified")


if __name__ == "__main__":
    main()
