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
	int      write_calls;
	int      fail_read_call;  /* < 0 disables */
	int      fail_write_call; /* < 0 disables */
	int      sticky_port;     /* < 0 disables: ignores writes to this port index */
	uint32_t regs[GEMNOC_QOS_PORTS];
	uint64_t written_phys[GEMNOC_QOS_PORTS];
	uint32_t written_vals[GEMNOC_QOS_PORTS];
};

static int
port_index_for_phys(uint64_t phys)
{
	for (size_t i = 0; i < GEMNOC_QOS_PORTS; i++) {
		uint64_t p = GEMNOC_PHYS + (uint64_t)gemnoc_qos_ports[i].offset + GEMNOC_QOS_MAINCTL_LO;
		if (phys == p) {
			return (int)i;
		}
	}
	return -1;
}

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
	int idx = port_index_for_phys(phys);

	/* Every MMIO read must occur strictly while SH1 is held active. */
	assert(hw->sh1_on);
	assert(phys >= GEMNOC_PHYS && phys + 4u <= GEMNOC_PHYS + GEMNOC_SIZE);
	assert((phys & 3u) == 0u);
	assert(idx >= 0);
	if (hw->fail_read_call >= 0 && hw->read_calls == hw->fail_read_call) {
		return false;
	}
	*out = hw->regs[idx];
	hw->read_calls++;
	return true;
}

static bool
fake_write32(void *vctx, uint64_t phys, uint32_t val)
{
	struct fake_hw *hw = (struct fake_hw *)vctx;
	int idx = port_index_for_phys(phys);

	/* Every MMIO write must occur strictly while SH1 is held active and only on whitelisted ports. */
	assert(hw->sh1_on);
	assert(gemnoc_qos_phys_is_allowed(phys));
	assert(idx >= 0);
	if (hw->fail_write_call >= 0 && hw->write_calls == hw->fail_write_call) {
		return false;
	}
	assert(hw->write_calls < (int)GEMNOC_QOS_PORTS);
	hw->written_phys[hw->write_calls] = phys;
	hw->written_vals[hw->write_calls] = val;
	hw->write_calls++;
	if (hw->sticky_port != idx) {
		hw->regs[idx] = val;
	}
	return true;
}

static void
init_hw(struct fake_hw *hw)
{
	memset(hw, 0, sizeof(*hw));
	hw->fail_read_call = -1;
	hw->fail_write_call = -1;
	hw->sticky_port = -1;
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

	/* Whitelist must reject non-SH1 ports, non-MAINCTL_LO offsets, unaligned, and out-of-range addresses. */
	assert(!gemnoc_qos_phys_is_allowed(0x24249008UL)); /* qnm_ubwc_p (bcm_ubw0) */
	assert(!gemnoc_qos_phys_is_allowed(0x24241008UL)); /* qnm_lpass_gemnoc */
	assert(!gemnoc_qos_phys_is_allowed(0x24131000UL)); /* wrong register offset +0x00 */
	assert(!gemnoc_qos_phys_is_allowed(0x24131004UL)); /* wrong register offset +0x04 */
	assert(!gemnoc_qos_phys_is_allowed(0x2413100cUL)); /* wrong register offset +0x0c */
	assert(!gemnoc_qos_phys_is_allowed(0x2413100aUL)); /* unaligned */
	assert(!gemnoc_qos_phys_is_allowed(0x00000000UL));

	for (size_t i = 0; i < GEMNOC_QOS_PORTS; i++) {
		const struct gemnoc_qos_port *p = &gemnoc_qos_ports[i];
		uint64_t phys = GEMNOC_PHYS + (uint64_t)p->offset + GEMNOC_QOS_MAINCTL_LO;
		uint64_t page = phys & ~(uint64_t)(GEMNOC_PAGE_BYTES - 1u);
		bool found = false;

		assert(gemnoc_qos_phys_is_allowed(phys));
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
	struct fake_hw hw;
	struct gemnoc_qos_ops ops = { .ctx = &hw, .sh1_set = fake_sh1_set, .read32 = fake_read32, .write32 = NULL };
	struct gemnoc_qos_snapshot snap;
	char buf[1280];

	init_hw(&hw);
	for (size_t i = 0; i < GEMNOC_QOS_PORTS; i++) {
		hw.regs[i] = gemnoc_qos_expected_bits(&gemnoc_qos_ports[i]) | 0xfe000007u;
	}
	assert(gemnoc_qos_capture(&ops, &snap) == 0);
	assert(!hw.sh1_on);
	assert(hw.sh1_on_calls == 1 && hw.sh1_off_calls == 1);
	assert(hw.read_calls == (int)GEMNOC_QOS_PORTS && hw.write_calls == 0);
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
check_k90_live_apply_and_idempotency(void)
{
	/* Exact Wave 24 K90 live reset values from kern.annibale.gemnoc_qos. */
	static const uint32_t k90_reset[GEMNOC_QOS_PORTS] = {
		0x00020008u, /* qnm_gpu0 */
		0x00020008u, /* qnm_gpu1 */
		0x00020000u, /* alm_gpu_tcu */
		0x00020000u, /* alm_sys_tcu */
		0x00020008u, /* qnm_mnoc_hf0 (already matches) */
		0x00020008u, /* qnm_mnoc_hf1 (already matches) */
		0x00020008u, /* qnm_mnoc_sf0 (already matches) */
		0x00020008u, /* qnm_mnoc_sf1 (already matches) */
		0x00020008u, /* qnm_nsp0 */
		0x00020008u, /* qnm_nsp1 */
		0x00020008u, /* qnm_pcie */
		0x00020000u, /* xm_gic */
		0x00020008u, /* qnm_snoc_sf (already matches) */
	};
	static const uint32_t k90_after[GEMNOC_QOS_PORTS] = {
		0x01020008u, /* qnm_gpu0 */
		0x01020008u, /* qnm_gpu1 */
		0x01020010u, /* alm_gpu_tcu */
		0x01020060u, /* alm_sys_tcu */
		0x00020008u, /* qnm_mnoc_hf0 */
		0x00020008u, /* qnm_mnoc_hf1 */
		0x00020008u, /* qnm_mnoc_sf0 */
		0x00020008u, /* qnm_mnoc_sf1 */
		0x01020008u, /* qnm_nsp0 */
		0x01020008u, /* qnm_nsp1 */
		0x00020028u, /* qnm_pcie */
		0x01020040u, /* xm_gic */
		0x00020008u, /* qnm_snoc_sf */
	};
	struct fake_hw hw;
	struct gemnoc_qos_ops ro_ops = { .ctx = &hw, .sh1_set = fake_sh1_set, .read32 = fake_read32, .write32 = NULL };
	struct gemnoc_qos_ops rw_ops = { .ctx = &hw, .sh1_set = fake_sh1_set, .read32 = fake_read32, .write32 = fake_write32 };
	struct gemnoc_qos_snapshot snap;
	struct gemnoc_qos_apply_result res;
	char buf_before[1280], buf_after[1280];

	init_hw(&hw);
	memcpy(hw.regs, k90_reset, sizeof(k90_reset));

	/* Pre-apply read-only capture matches Wave 24 K90 exactly: match=05 diff=08 gpu=0/3. */
	assert(gemnoc_qos_capture(&ro_ops, &snap) == 0);
	assert(snap.matched == 5u && snap.diff == 8u && snap.gpu_matched == 0u && snap.gpu_total == 3u);
	size_t len_before = gemnoc_qos_format(&snap, buf_before, sizeof(buf_before));

	/* Apply writes strictly the 8 differing ports, skips 5 matching ports, preserves bit 17. */
	hw.read_calls = hw.write_calls = hw.sh1_on_calls = hw.sh1_off_calls = 0;
	assert(gemnoc_qos_apply(&rw_ops, &res) == 0);
	assert(!hw.sh1_on && hw.sh1_on_calls == 1 && hw.sh1_off_calls == 1);
	assert(res.written == 8u && res.already == 5u && res.verified == 8u && res.mismatch == 0u && res.sh1_released);
	assert(hw.write_calls == 8 && hw.read_calls == 13 + 8);
	for (size_t i = 0; i < GEMNOC_QOS_PORTS; i++) {
		assert(hw.regs[i] == k90_after[i]);
	}

	/* Post-apply read-only capture reports match=13 diff=00 gpu=3/3 with invariant byte length. */
	assert(gemnoc_qos_capture(&ro_ops, &snap) == 0);
	assert(snap.matched == 13u && snap.diff == 0u && snap.gpu_matched == 3u && snap.gpu_total == 3u);
	size_t len_after = gemnoc_qos_format(&snap, buf_after, sizeof(buf_after));
	assert(len_after == len_before);
	assert(strstr(buf_after, "match=13 diff=00 gpu=3/3 sh1_rel=1\n") != NULL);

	/* Second apply is a strict no-op: 0 writes, 13 already. */
	hw.write_calls = 0;
	assert(gemnoc_qos_apply(&rw_ops, &res) == 0);
	assert(res.written == 0u && res.already == 13u && res.verified == 0u && res.mismatch == 0u && hw.write_calls == 0);
}

static void
check_error_paths_mismatch_and_truncation(void)
{
	struct fake_hw hw;
	struct gemnoc_qos_ops ro_ops = { .ctx = &hw, .sh1_set = fake_sh1_set, .read32 = fake_read32, .write32 = NULL };
	struct gemnoc_qos_ops rw_ops = { .ctx = &hw, .sh1_set = fake_sh1_set, .read32 = fake_read32, .write32 = fake_write32 };
	struct gemnoc_qos_snapshot snap;
	struct gemnoc_qos_apply_result res;
	char tiny[32];

	/* NULL argument checks (including read-only ops passed to gemnoc_qos_apply). */
	init_hw(&hw);
	assert(gemnoc_qos_capture(NULL, &snap) == EINVAL);
	assert(gemnoc_qos_capture(&ro_ops, NULL) == EINVAL);
	assert(gemnoc_qos_apply(NULL, &res) == EINVAL);
	assert(gemnoc_qos_apply(&ro_ops, &res) == EINVAL); /* write32 == NULL rejected */
	assert(gemnoc_qos_apply(&rw_ops, NULL) == EINVAL);

	/* SH1 acquire failure must prevent any MMIO read/write and skip release. */
	hw.sh1_fail_acquire = true;
	assert(gemnoc_qos_capture(&ro_ops, &snap) == EIO);
	assert(hw.sh1_on_calls == 1 && hw.sh1_off_calls == 0 && hw.read_calls == 0 && hw.write_calls == 0);
	init_hw(&hw);
	hw.sh1_fail_acquire = true;
	assert(gemnoc_qos_apply(&rw_ops, &res) == EIO);
	assert(hw.sh1_on_calls == 1 && hw.sh1_off_calls == 0 && hw.read_calls == 0 && hw.write_calls == 0);

	/* Mid-loop read failure in capture must still release SH1 unconditionally. */
	init_hw(&hw);
	hw.fail_read_call = 4;
	assert(gemnoc_qos_capture(&ro_ops, &snap) == ENOMEM);
	assert(!hw.sh1_on && hw.sh1_on_calls == 1 && hw.sh1_off_calls == 1 && hw.read_calls == 4);

	/* Mid-loop write failure in apply must still release SH1 unconditionally. */
	init_hw(&hw);
	hw.fail_write_call = 2;
	assert(gemnoc_qos_apply(&rw_ops, &res) == ENOMEM);
	assert(!hw.sh1_on && hw.sh1_on_calls == 1 && hw.sh1_off_calls == 1 && res.written == 2u && res.sh1_released);

	/* Read-back mismatch on sticky/RO register increments mismatch without hiding failure. */
	init_hw(&hw);
	hw.sticky_port = 0; /* qnm_gpu0 ignores write */
	hw.sh1_fail_release = true;
	assert(gemnoc_qos_apply(&rw_ops, &res) == 0);
	assert(res.written == 13u && res.verified == 12u && res.mismatch == 1u && !res.sh1_released);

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
	check_k90_live_apply_and_idempotency();
	check_error_paths_mismatch_and_truncation();
	puts("annibale_cpufreq_gemnoc: ok");
	return 0;
}
'''


def check_static_safety() -> None:
    inc_text = GEMNOC_INC.read_text()
    c_text = CPUFREQ_C.read_text()
    # Confirm sysctl stays strictly read-only, root-only, and boot programming is explicit gemnoc_qos=1 opt-in.
    assert "const volatile uint32_t *" in inc_text
    assert "suser(kauth_cred_get(), NULL)" in inc_text
    assert "annibale_platform_is_annibale()" in inc_text
    assert "CTLFLAG_RD | CTLFLAG_LOCKED" in inc_text
    assert "CTLFLAG_RW" not in inc_text
    assert ".write32 = NULL," in inc_text
    assert 'PE_parse_boot_argn("gemnoc_qos", &wanted, sizeof(wanted)) || wanted != 1u' in inc_text
    assert "gemnoc_qos_phys_is_allowed(phys)" in inc_text
    assert "gemnoc_qos_apply_boot();" in c_text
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
