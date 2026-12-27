#!/usr/bin/env python3
"""Host ASan+UBSan and XNU arm64 syntax regression tests for annibale_cpufreq_gemnoc.inc."""
import json
import os
from pathlib import Path
import shlex
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
ANNIBALE = ROOT / "xnu/files/bsd/dev/annibale"
GEMNOC_INC = ANNIBALE / "annibale_cpufreq_gemnoc.inc"
CPUFREQ_C = ANNIBALE / "annibale_cpufreq.c"

HARNESS = r'''
#include <assert.h>
#include <errno.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#ifndef __printflike
#define __printflike(a, b) __attribute__((format(printf, a, b)))
#endif

#include "annibale_cpufreq_gemnoc.inc"

struct fake_hw {
	bool     sh1_on;
	bool     sh1_fail_acquire;
	bool     sh1_fail_release;
	int      sh1_on_calls;
	int      sh1_off_calls;
	int      read_calls;
	int      fail_read_index; /* < 0 disables */
	uint32_t regs[GEMNOC_QOS_PORTS];
	uint64_t seen_phys[GEMNOC_QOS_PORTS];
};

static bool
fake_sh1_set(void *vctx, bool on)
{
	struct fake_hw *hw = (struct fake_hw *)vctx;

	if (on) {
		hw->sh1_on_calls++;
		if (hw->sh1_fail_acquire) {
			return false;
		}
		hw->sh1_on = true;
		return true;
	}
	hw->sh1_off_calls++;
	hw->sh1_on = false;
	return !hw->sh1_fail_release;
}

static bool
fake_read32(void *vctx, uint64_t phys, uint32_t *out)
{
	struct fake_hw *hw = (struct fake_hw *)vctx;
	int idx = hw->read_calls;

	/* Every MMIO read must occur strictly while SH1 is held active. */
	assert(hw->sh1_on);
	assert(phys >= GEMNOC_PHYS && phys + 4u <= GEMNOC_PHYS + GEMNOC_SIZE);
	assert((phys & 3u) == 0u);
	if (hw->fail_read_index >= 0 && idx == hw->fail_read_index) {
		return false;
	}
	assert(idx >= 0 && idx < (int)GEMNOC_QOS_PORTS);
	hw->seen_phys[idx] = phys;
	*out = hw->regs[idx];
	hw->read_calls++;
	return true;
}

static void
check_table_invariants(void)
{
	uint64_t pages[GEMNOC_MAX_PAGES];
	size_t npages = 0;
	unsigned gpu_count = 0;

	assert(GEMNOC_QOS_PORTS == 13u);
	assert(GEMNOC_QOS_CTRL_MASK == 0x01000078u);

	/* Verify exact GPU port physical addresses and qnoc-sun expected values. */
	assert(strcmp(gemnoc_qos_ports[0].name, "qnm_gpu0") == 0);
	assert(GEMNOC_PHYS + gemnoc_qos_ports[0].offset + GEMNOC_QOS_MAINCTL_LO == 0x24131008UL);
	assert(gemnoc_qos_expected_bits(&gemnoc_qos_ports[0]) == 0x01000008u);

	assert(strcmp(gemnoc_qos_ports[1].name, "qnm_gpu1") == 0);
	assert(GEMNOC_PHYS + gemnoc_qos_ports[1].offset + GEMNOC_QOS_MAINCTL_LO == 0x241b1008UL);
	assert(gemnoc_qos_expected_bits(&gemnoc_qos_ports[1]) == 0x01000008u);

	assert(strcmp(gemnoc_qos_ports[2].name, "alm_gpu_tcu") == 0);
	assert(GEMNOC_PHYS + gemnoc_qos_ports[2].offset + GEMNOC_QOS_MAINCTL_LO == 0x2423d008UL);
	assert(gemnoc_qos_expected_bits(&gemnoc_qos_ports[2]) == 0x01000010u);

	for (size_t i = 0; i < GEMNOC_QOS_PORTS; i++) {
		const struct gemnoc_qos_port *p = &gemnoc_qos_ports[i];
		uint64_t phys = GEMNOC_PHYS + (uint64_t)p->offset + GEMNOC_QOS_MAINCTL_LO;
		uint64_t page = phys & ~(uint64_t)(GEMNOC_PAGE_BYTES - 1u);
		bool found = false;

		/* Non-SH1 nodes qnm_ubwc_p (0x24249008) and qnm_lpass_gemnoc (0x24241008) must never appear. */
		assert(phys != 0x24249008UL);
		assert(phys != 0x24241008UL);
		assert(p->offset + GEMNOC_QOS_MAINCTL_LO + 4u <= GEMNOC_SIZE);
		assert(p->exp_prio <= GEMNOC_QOS_PRIO_MASK);
		assert(p->exp_urg <= 1u);
		assert(p->exp_dis <= 1u);
		if (p->is_gpu) {
			gpu_count++;
		}
		for (size_t j = i + 1u; j < GEMNOC_QOS_PORTS; j++) {
			assert(p->offset != gemnoc_qos_ports[j].offset);
		}
		for (size_t k = 0; k < npages; k++) {
			if (pages[k] == page) {
				found = true;
				break;
			}
		}
		if (!found) {
			assert(npages < GEMNOC_MAX_PAGES);
			pages[npages++] = page;
		}
	}
	assert(gpu_count == 3u);
	assert(npages == 7u);
}

static void
check_all_match_and_reserved_bits(void)
{
	struct fake_hw hw = { .fail_read_index = -1 };
	struct gemnoc_qos_ops ops = { .ctx = &hw, .sh1_set = fake_sh1_set, .read32 = fake_read32 };
	struct gemnoc_qos_snapshot snap;
	char buf[1280];

	/* Populate expected QoS bits plus unrelated high/low bits that must not break matching. */
	for (size_t i = 0; i < GEMNOC_QOS_PORTS; i++) {
		hw.regs[i] = gemnoc_qos_expected_bits(&gemnoc_qos_ports[i]) | 0xfe000007u;
	}
	assert(gemnoc_qos_capture(&ops, &snap) == 0);
	assert(!hw.sh1_on);
	assert(hw.sh1_on_calls == 1 && hw.sh1_off_calls == 1);
	assert(hw.read_calls == (int)GEMNOC_QOS_PORTS);
	assert(snap.matched == GEMNOC_QOS_PORTS && snap.diff == 0u);
	assert(snap.gpu_matched == 3u && snap.gpu_total == 3u);
	assert(snap.sh1_released);

	size_t n = gemnoc_qos_format(&snap, buf, sizeof(buf));
	assert(n > 0u && n < 1024u && n == strlen(buf));
	assert(strstr(buf, "gem_noc base=0x24100000 mask=0x01000078 ports=13 match=13 diff=00 gpu=3/3 sh1_rel=1\n") != NULL);
	assert(strstr(buf, "qnm_gpu0 0x24131008 raw=0xff00000f p=0 u=1 d=1 exp=0/1/1 ok=1\n") != NULL);
	assert(strstr(buf, "alm_gpu_tcu 0x2423d008 raw=0xff000017 p=1 u=0 d=1 exp=1/0/1 ok=1\n") != NULL);
}

static void
check_reset_defaults_and_partial_diff(void)
{
	struct fake_hw hw = { .fail_read_index = -1 };
	struct gemnoc_qos_ops ops = { .ctx = &hw, .sh1_set = fake_sh1_set, .read32 = fake_read32 };
	struct gemnoc_qos_snapshot snap;
	char buf[1280];
	size_t len_zero, len_partial;

	/* All zeros (unprogrammed reset defaults): zero ports match. */
	assert(gemnoc_qos_capture(&ops, &snap) == 0);
	assert(snap.matched == 0u && snap.diff == GEMNOC_QOS_PORTS);
	assert(snap.gpu_matched == 0u && snap.gpu_total == 3u);
	len_zero = gemnoc_qos_format(&snap, buf, sizeof(buf));
	assert(strstr(buf, "match=00 diff=13 gpu=0/3 sh1_rel=1\n") != NULL);
	assert(strstr(buf, "qnm_gpu0 0x24131008 raw=0x00000000 p=0 u=0 d=0 exp=0/1/1 ok=0\n") != NULL);

	/* Program only qnm_gpu0 + xm_gic and simulate SH1 release warning. */
	memset(&hw, 0, sizeof(hw));
	hw.fail_read_index = -1;
	hw.sh1_fail_release = true;
	hw.regs[0] = 0x01000008u;  /* qnm_gpu0 match */
	hw.regs[11] = 0x01000040u; /* xm_gic match */
	assert(gemnoc_qos_capture(&ops, &snap) == 0);
	assert(snap.matched == 2u && snap.diff == 11u);
	assert(snap.gpu_matched == 1u && snap.gpu_total == 3u);
	assert(!snap.sh1_released);
	len_partial = gemnoc_qos_format(&snap, buf, sizeof(buf));
	/* Fixed-width fields guarantee identical output length for two-pass sysctl queries. */
	assert(len_partial == len_zero);
	assert(strstr(buf, "match=02 diff=11 gpu=1/3 sh1_rel=0\n") != NULL);
}

static void
check_error_paths_and_truncation(void)
{
	struct fake_hw hw = { .fail_read_index = -1 };
	struct gemnoc_qos_ops ops = { .ctx = &hw, .sh1_set = fake_sh1_set, .read32 = fake_read32 };
	struct gemnoc_qos_snapshot snap;
	char tiny[32];

	/* NULL argument checks. */
	assert(gemnoc_qos_capture(NULL, &snap) == EINVAL);
	assert(gemnoc_qos_capture(&ops, NULL) == EINVAL);

	/* SH1 acquire failure must prevent any MMIO read and skip release. */
	hw.sh1_fail_acquire = true;
	assert(gemnoc_qos_capture(&ops, &snap) == EIO);
	assert(hw.sh1_on_calls == 1 && hw.sh1_off_calls == 0 && hw.read_calls == 0);

	/* Mid-loop map/read failure must still unconditionally release SH1. */
	memset(&hw, 0, sizeof(hw));
	hw.fail_read_index = 4;
	assert(gemnoc_qos_capture(&ops, &snap) == ENOMEM);
	assert(!hw.sh1_on);
	assert(hw.sh1_on_calls == 1 && hw.sh1_off_calls == 1 && hw.read_calls == 4);

	/* Truncation safety on tiny/zero buffers. */
	assert(gemnoc_qos_format(&snap, NULL, 16) == 0u);
	assert(gemnoc_qos_format(&snap, tiny, 0) == 0u);
	size_t n = gemnoc_qos_format(&snap, tiny, sizeof(tiny));
	assert(n == sizeof(tiny) - 1u && tiny[sizeof(tiny) - 1u] == '\0');
}

int
main(void)
{
	check_table_invariants();
	check_all_match_and_reserved_bits();
	check_reset_defaults_and_partial_diff();
	check_error_paths_and_truncation();
	puts("annibale_cpufreq_gemnoc: ok");
	return 0;
}
'''


def check_static_safety() -> None:
    inc_text = GEMNOC_INC.read_text()
    c_text = CPUFREQ_C.read_text()
    # Confirm read-only pointer discipline and zero boot-time calls.
    assert "const volatile uint32_t *" in inc_text
    assert "*(volatile uint32_t *)" not in inc_text
    assert "suser(kauth_cred_get(), NULL)" in inc_text
    assert "annibale_platform_is_annibale()" in inc_text
    assert "CTLFLAG_RD | CTLFLAG_LOCKED" in inc_text
    assert "CTLFLAG_RW" not in inc_text
    assert "gemnoc_qos_capture" not in c_text
    assert "gemnoc_qos_sysctl" not in c_text
    assert '#include "annibale_cpufreq_gemnoc.inc"' in c_text


def run_host_test() -> None:
    with tempfile.TemporaryDirectory() as tmp:
        src = Path(tmp) / "test_gemnoc.c"
        exe = Path(tmp) / "test_gemnoc"
        src.write_text(HARNESS)
        subprocess.run(
            [
                "cc",
                "-std=c11",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-Wshadow",
                "-fsanitize=address,undefined",
                "-fno-omit-frame-pointer",
                f"-I{ANNIBALE}",
                str(src),
                "-o",
                str(exe),
            ],
            check=True,
        )
        res = subprocess.run([str(exe)], check=True, capture_output=True, text=True)
        assert "annibale_cpufreq_gemnoc: ok" in res.stdout, res.stdout


def run_xnu_syntax_check() -> None:
    build_link = ROOT / "BUILD"
    if not build_link.exists():
        return
    build_root = Path(os.path.realpath(build_link))
    o_json = build_root / "DEVELOPMENT_ARM64_BCM2837/bsd/DEVELOPMENT/annibale_cpufreq.o.json"
    if not o_json.is_file():
        return
    entry = json.loads(o_json.read_text().strip().rstrip(","))
    argv = entry.get("arguments") or shlex.split(entry["command"])
    cmd = []
    skip_next = False
    for tok in argv:
        if skip_next:
            skip_next = False
            continue
        if tok in ("-o", "-MF", "-MT", "-MQ", "-MJ", "-dependency-info"):
            skip_next = True
            continue
        if tok in ("-c", "-MMD", "-MD", "-MP"):
            continue
        if tok.endswith("annibale_cpufreq.c"):
            continue
        cmd.append(tok)
    overlay_bsd = ROOT / "xnu/files/bsd"
    cmd = [
        cmd[0],
        f"-I{overlay_bsd}",
        f"-I{ANNIBALE}",
        *cmd[1:],
        "-Wshadow",
        "-H",
        "-fsyntax-only",
        str(CPUFREQ_C),
    ]
    res = subprocess.run(cmd, cwd=entry["directory"], capture_output=True, text=True)
    if res.returncode != 0:
        raise RuntimeError(f"XNU arm64 syntax check failed:\n{res.stderr}")
    gemnoc_warns = [l for l in res.stderr.splitlines() if "annibale_cpufreq_gemnoc.inc" in l and "warning:" in l]
    assert not gemnoc_warns, f"warnings in annibale_cpufreq_gemnoc.inc:\n{gemnoc_warns}"
    assert "annibale_cpufreq_gemnoc.inc" in res.stderr, "overlay annibale_cpufreq_gemnoc.inc not included"


def main() -> None:
    check_static_safety()
    run_host_test()
    run_xnu_syntax_check()
    print("PASS: test-annibale-gemnoc-qos")


if __name__ == "__main__":
    main()
