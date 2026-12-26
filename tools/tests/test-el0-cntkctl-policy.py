#!/usr/bin/env python3
"""Host ASan+UBSan and real XNU 12377 syntax tests for EL0 CNTKCTL_EL1 policy (GH #8 / S19)."""

from pathlib import Path
import json
import subprocess
import sys
import tempfile

KERNEL_ROOT = Path(__file__).resolve().parents[2]
POLICY_H = KERNEL_ROOT / "xnu/files/osfmk/arm64/arm64_el0_cntkctl_policy.h"
MACHINE_ROUTINES_PATCH = KERNEL_ROOT / "xnu26/patches/42-osfmk%arm64%machine_routines.c.patch"
LOCORE_PATCH = KERNEL_ROOT / "xnu26/patches/80-osfmk%arm64%locore.s.patch"

HARNESS = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>

#include "arm64_el0_cntkctl_policy.h"

#define TEST_PL0PCTEN (1ULL << 0)
#define TEST_PL0VCTEN (1ULL << 1)
#define TEST_EVNTEN   (1ULL << 2)
#define TEST_EVNTI    (7ULL << 4)

int main(void) {
	/* 1. USER_TIMEBASE_NONE (K90 19.2 MHz -> 24 MHz): PL0VCTEN=1, PL0PCTEN=0, other bits intact. */
	uint64_t base = TEST_EVNTEN | TEST_EVNTI | TEST_PL0PCTEN;
	uint64_t res = arm64_cntkctl_apply_el0_policy(base, ARM64_CNTKCTL_USER_TIMEBASE_NONE,
	    TEST_PL0PCTEN, TEST_PL0VCTEN);
	assert((res & TEST_PL0VCTEN) != 0ULL);
	assert((res & TEST_PL0PCTEN) == 0ULL);
	assert((res & (TEST_EVNTEN | TEST_EVNTI)) == (TEST_EVNTEN | TEST_EVNTI));

	/* Starting from zero must still enable PL0VCTEN and keep PL0PCTEN clear. */
	res = arm64_cntkctl_apply_el0_policy(0ULL, ARM64_CNTKCTL_USER_TIMEBASE_NONE,
	    TEST_PL0PCTEN, TEST_PL0VCTEN);
	assert(res == TEST_PL0VCTEN);

	/* 2. Non-NONE user_timebase_type (upstream unscaled): sets both PL0PCTEN and PL0VCTEN. */
	res = arm64_cntkctl_apply_el0_policy(TEST_EVNTEN, 1u, TEST_PL0PCTEN, TEST_PL0VCTEN);
	assert(res == (TEST_EVNTEN | TEST_PL0PCTEN | TEST_PL0VCTEN));

	puts("PASS: arm64_el0_cntkctl_policy unit tests passed");
	return 0;
}
'''


def test_c_and_cpp() -> None:
    with tempfile.TemporaryDirectory(prefix="el0-cntkctl-") as td:
        for ext, cc, std in (("c", "clang", "-std=c11"), ("cpp", "clang++", "-std=c++17")):
            src = Path(td) / f"test.{ext}"
            exe = Path(td) / f"test_{ext}"
            src.write_text(HARNESS, encoding="utf-8")
            subprocess.run(
                [
                    cc, std, "-O1", "-g",
                    "-Wall", "-Wextra", "-Werror", "-Wshadow", "-pedantic",
                    "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                    "-I", str(POLICY_H.parent), str(src), "-o", str(exe),
                ],
                check=True,
            )
            subprocess.run([str(exe)], check=True)


def test_patch_and_xnu_temp_copy() -> None:
    mr_patch = MACHINE_ROUTINES_PATCH.read_text(encoding="utf-8")
    assert "return USER_TIMEBASE_NONE;" in mr_patch, "USER_TIMEBASE_NONE guard missing from machine_routines.c patch"
    assert "#include <arm64/arm64_el0_cntkctl_policy.h>" in mr_patch, "arm64_el0_cntkctl_policy.h include missing from patch 42"
    assert "arm64_cntkctl_apply_el0_policy(cntkctl, user_timebase_type()," in mr_patch, "arm64_cntkctl_apply_el0_policy call missing from patch 42"
    locore = LOCORE_PATCH.read_text(encoding="utf-8")
    assert "ARM64_FASTTRAP_ESR_SVC64_SWI80" in locore, "locore.s 5/4 fast-trap missing"

    xnu_src = KERNEL_ROOT / "xnu-src/xnu-12377.121.6"
    cpo = KERNEL_ROOT / "build/DEVELOPMENT_ARM64_BCM2837/osfmk/DEVELOPMENT/machine_routines.o.json"
    if not (cpo.is_file() and (xnu_src / ".git").exists()):
        print("SKIP: local XNU machine_routines.o.json or xnu-src git repo not present")
        return

    entry = json.loads(cpo.read_text(encoding="utf-8").strip().rstrip(","))
    if isinstance(entry, list):
        entry = entry[0]
    args = list(entry["arguments"])
    cwd = entry["directory"]
    filtered = []
    skip_next = False
    for a in args:
        if skip_next:
            skip_next = False
            continue
        if a in ("-o", "-MF", "-MT", "-MQ", "-MJ"):
            skip_next = True
            continue
        if a in ("-c", "-MMD", "-MD", "-MP") or a.startswith("-MJ") or a.endswith("machine_routines.c"):
            continue
        filtered.append(a)

    xnu_base = "ac9718fb1af618d5ce8678d0dc6e8a58f252216f"
    rel = "osfmk/arm64/machine_routines.c"
    with tempfile.TemporaryDirectory(prefix="xnu-mr-cntkctl-") as td:
        td_path = Path(td)
        subprocess.run(["git", "init", "-q"], cwd=td_path, check=True)
        dst = td_path / rel
        dst.parent.mkdir(parents=True, exist_ok=True)
        dst.write_bytes(
            subprocess.check_output(["git", "-C", str(xnu_src), "show", f"{xnu_base}:{rel}"])
        )
        subprocess.run(
            ["git", "apply", "--whitespace=nowarn", str(MACHINE_ROUTINES_PATCH)],
            cwd=td_path,
            check=True,
        )
        for label, extra in (("single", []), ("dual", ["-DANNIBALE_DUAL_CLUSTER=1"])):
            cmd = (
                [filtered[0]]
                + extra
                + [
                    "-fsyntax-only",
                    "-Wno-missing-include-dirs",
                    f"-I{xnu_src / 'pexpert'}",
                    f"-I{KERNEL_ROOT / 'xnu/files/osfmk'}",
                ]
                + filtered[1:]
                + [str(dst)]
            )
            p = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True)
            real_warns = [l for l in p.stderr.splitlines() if "warning:" in l and "missing-include-dirs" not in l]
            real_errs = [l for l in p.stderr.splitlines() if "error:" in l]
            if p.returncode != 0 or real_warns or real_errs:
                print(f"FAIL {label}: rc={p.returncode} errs={len(real_errs)} warns={len(real_warns)}")
                print(p.stderr)
                sys.exit(1)
            print(f"PASS: real XNU 12377 arm64 clang -fsyntax-only on patch-42 machine_routines.c ({label})")


def main() -> int:
    test_c_and_cpp()
    test_patch_and_xnu_temp_copy()
    return 0


if __name__ == "__main__":
    sys.exit(main())
