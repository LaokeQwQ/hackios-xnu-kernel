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
    locore = LOCORE_PATCH.read_text(encoding="utf-8")
    assert "ARM64_FASTTRAP_ESR_SVC64_SWI80" in locore, "locore.s 5/4 fast-trap missing"

    cpo = KERNEL_ROOT / "xnu-src/xnu-12377.121.6/BUILD/obj/DEVELOPMENT_ARM64_BCM2837/osfmk/DEVELOPMENT/machine_routines.o.json"
    mr_src = KERNEL_ROOT / "xnu-src/xnu-12377.121.6/osfmk/arm64/machine_routines.c"
    if not (cpo.is_file() and mr_src.is_file()):
        print("SKIP: local XNU machine_routines.cpo.json not present")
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
        if a in ("-c", "-MMD", "-MD") or a.endswith("machine_routines.c"):
            continue
        filtered.append(a)

    text = mr_src.read_text(encoding="utf-8")
    old_block = (
        "\tif (user_timebase_type() != USER_TIMEBASE_NONE) {\n"
        "\t\tcntkctl |= (CNTKCTL_EL1_PL0PCTEN | CNTKCTL_EL1_PL0VCTEN);\n"
        "\t} else {\n"
        "\t\tcntkctl &= ~(CNTKCTL_EL1_PL0PCTEN | CNTKCTL_EL1_PL0VCTEN);\n"
        "\t}"
    )
    new_block = (
        "\tcntkctl = arm64_cntkctl_apply_el0_policy(cntkctl, user_timebase_type(),\n"
        "\t    CNTKCTL_EL1_PL0PCTEN, CNTKCTL_EL1_PL0VCTEN);"
    )
    assert old_block in text, "expected _enable_timebase_event_stream() block not found in xnu-src machine_routines.c"
    patched = '#include "arm64_el0_cntkctl_policy.h"\n' + text.replace(old_block, new_block, 1)

    with tempfile.TemporaryDirectory(prefix="xnu-mr-cntkctl-") as td:
        tmp_c = Path(td) / "machine_routines.c"
        tmp_c.write_text(patched, encoding="utf-8")
        cmd = filtered + ["-fsyntax-only", "-Wno-missing-include-dirs", "-I", str(POLICY_H.parent), str(tmp_c)]
        subprocess.run(cmd, cwd=cwd, check=True)
    print("PASS: real XNU 12377 arm64 clang -fsyntax-only on patched machine_routines.c temp copy")


def main() -> int:
    test_c_and_cpp()
    test_patch_and_xnu_temp_copy()
    return 0


if __name__ == "__main__":
    sys.exit(main())
