#!/usr/bin/env python3
"""Host ASan+UBSan, s8-usb-stop-report cross-check, and zero-ctor XNU compile test for S8 takeover."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
IOKIT = ROOT / "xnu/files/iokit/Kernel"
LOADER_BASE = ROOT / "xnuloader/loader_01_base_log_dt.inc"
STOP_REPORT = ROOT / "tools/s8-usb-stop-report.py"

HARNESS = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "AnnibaleUsbTakeover.h"

static struct annibale_usb_handoff_dt make_valid_dt(uint32_t mode) {
	struct annibale_usb_handoff_dt dt;
	memset(&dt, 0, sizeof(dt));
	dt.magic = ANNIBALE_USB_HANDOFF_DT_MAGIC;
	dt.version = ANNIBALE_USB_HANDOFF_DT_VERSION;
	dt.size = sizeof(dt);
	dt.mode = mode;
	dt.flags = ANNIBALE_USB_HANDOFF_REQ_FLAGS;
	dt.instance = 0x123456789abcdef1ULL;
	dt.cntfrq = 19200000ULL;
	dt.deadline_ticks = 1000000ULL + 60ULL * 19200000ULL;
	return dt;
}

static struct annibale_dwc3_raw make_sample(uint64_t tick, bool running, bool halted, bool masked, uint32_t cnt) {
	struct annibale_dwc3_raw s;
	memset(&s, 0, sizeof(s));
	s.tick = tick;
	s.tcsr_dyn = ANNIBALE_USB_TCSR_DYN_EXPECTED;
	s.gsnpsid = 0x3332200aU;
	s.dctl = running ? DWC3_DCTL_RUN_STOP : 0U;
	s.dsts = halted ? DWC3_DSTS_DEVCTRLHLT : 0U;
	s.ring_count = 1U;
	s.rings[0].adr_lo = 0x90001000U;
	s.rings[0].adr_hi = 0x00000000U;
	s.rings[0].siz = 0x1000U | (masked ? DWC3_GEVNTSIZ_INTMASK : 0U);
	s.rings[0].count = cnt;
	return s;
}

int main(int argc, char **argv) {
	const uint64_t now = 1000000ULL;
	struct annibale_usb_handoff_dt out;

	/* 1. Absent property */
	assert(annibale_usb_validate_handoff_dt(NULL, 0, now, &out) == USB_HO_ABSENT);

	/* 2. Valid stop-test and device-hs */
	struct annibale_usb_handoff_dt st = make_valid_dt(ANNIBALE_USB_HANDOFF_STOP_TEST);
	assert(annibale_usb_validate_handoff_dt(&st, sizeof(st), now, &out) == USB_HO_OK);
	assert(out.mode == ANNIBALE_USB_HANDOFF_STOP_TEST && out.instance == st.instance);

	struct annibale_usb_handoff_dt hs = make_valid_dt(ANNIBALE_USB_HANDOFF_DEVICE_HS);
	assert(annibale_usb_validate_handoff_dt(&hs, sizeof(hs), now, &out) == USB_HO_OK);
	assert(out.mode == ANNIBALE_USB_HANDOFF_DEVICE_HS);

	/* 3. Negative mutations on DT record */
	assert(annibale_usb_validate_handoff_dt(&st, sizeof(st) - 4, now, &out) == USB_HO_ERR_SIZE);
	struct annibale_usb_handoff_dt bad = st;
	bad.magic ^= 1ULL;
	assert(annibale_usb_validate_handoff_dt(&bad, sizeof(bad), now, &out) == USB_HO_ERR_MAGIC);
	bad = st; bad.version = 2U;
	assert(annibale_usb_validate_handoff_dt(&bad, sizeof(bad), now, &out) == USB_HO_ERR_VERSION);
	bad = st; bad.size = 40U;
	assert(annibale_usb_validate_handoff_dt(&bad, sizeof(bad), now, &out) == USB_HO_ERR_VERSION);
	bad = st; bad.mode = 0U;
	assert(annibale_usb_validate_handoff_dt(&bad, sizeof(bad), now, &out) == USB_HO_ERR_MODE);
	bad = st; bad.mode = 3U;
	assert(annibale_usb_validate_handoff_dt(&bad, sizeof(bad), now, &out) == USB_HO_ERR_MODE);
	for (uint32_t bit = 0; bit < 3U; bit++) {
		bad = st; bad.flags &= ~(1U << bit);
		assert(annibale_usb_validate_handoff_dt(&bad, sizeof(bad), now, &out) == USB_HO_ERR_FLAGS);
	}
	bad = st; bad.instance = 0ULL;
	assert(annibale_usb_validate_handoff_dt(&bad, sizeof(bad), now, &out) == USB_HO_ERR_INSTANCE);
	bad = st; bad.cntfrq = 0ULL;
	assert(annibale_usb_validate_handoff_dt(&bad, sizeof(bad), now, &out) == USB_HO_ERR_CLOCK);
	assert(annibale_usb_validate_handoff_dt(&st, sizeof(st), st.deadline_ticks, &out) == USB_HO_ERR_EXPIRED);
	/* device-hs requires >= 6 s remaining margin */
	assert(annibale_usb_validate_handoff_dt(&hs, sizeof(hs),
	    hs.deadline_ticks - 5ULL * hs.cntfrq, &out) == USB_HO_ERR_EXPIRED);

	/* 4. Stage policy matrix */
	assert(annibale_usb_stage_decide(false, true, USB_HO_ABSENT, NULL) == USB_STAGE_OFF);
	assert(annibale_usb_stage_decide(true, true, USB_HO_ABSENT, NULL) == USB_STAGE_D0_SURVEY);
	assert(annibale_usb_stage_decide(true, false, USB_HO_ABSENT, NULL) == USB_STAGE_D0_SURVEY);
	assert(annibale_usb_stage_decide(false, true, USB_HO_OK, &st) == USB_STAGE_R1_STOP_TEST);
	assert(annibale_usb_stage_decide(true, true, USB_HO_OK, &st) == USB_STAGE_R1_STOP_TEST);
	assert(annibale_usb_stage_decide(true, true, USB_HO_OK, &hs) == USB_STAGE_D1_DEVICE_HS);
	/* device-hs without annibale_usb=1 MUST fail closed */
	assert(annibale_usb_stage_decide(false, true, USB_HO_OK, &hs) == USB_STAGE_REJECTED);
	/* non-annibale handoff MUST fail closed */
	assert(annibale_usb_stage_decide(true, false, USB_HO_OK, &hs) == USB_STAGE_REJECTED);
	assert(annibale_usb_stage_decide(true, true, USB_HO_ERR_MAGIC, &hs) == USB_STAGE_REJECTED);

	/* 5. Pre-deadline quiesce delay */
	uint64_t qns = annibale_usb_quiesce_delay_ns(&hs, now);
	assert(qns == 55ULL * 1000000000ULL);
	assert(annibale_usb_quiesce_delay_ns(&hs, hs.deadline_ticks - 4ULL * hs.cntfrq) == 0ULL);
	assert(annibale_usb_quiesce_delay_ns(&hs, hs.deadline_ticks) == 0ULL);

	/* 5b. Stage D3 persistent opt-in DT contract */
	struct annibale_usb_handoff_dt pers = hs;
	pers.flags = ANNIBALE_USB_HANDOFF_PERSIST_FLAGS;
	pers.deadline_ticks = 0ULL;
	assert(annibale_usb_validate_handoff_dt(&pers, sizeof(pers), now + 1000000ULL * pers.cntfrq, &out) == USB_HO_OK);
	assert(annibale_usb_handoff_is_persistent(&out));
	assert(!annibale_usb_handoff_is_persistent(&hs));
	assert(annibale_usb_stage_decide(true, true, USB_HO_OK, &out) == USB_STAGE_D1_DEVICE_HS);
	assert(annibale_usb_stage_decide(false, true, USB_HO_OK, &out) == USB_STAGE_REJECTED);
	assert(annibale_usb_stage_decide(true, false, USB_HO_OK, &out) == USB_STAGE_REJECTED);
	/* Reject persistent + stop-test, persistent + non-zero deadline, or missing WDT/UFS flags */
	bad = pers; bad.mode = ANNIBALE_USB_HANDOFF_STOP_TEST;
	assert(annibale_usb_validate_handoff_dt(&bad, sizeof(bad), now, &out) == USB_HO_ERR_MODE);
	bad = pers; bad.deadline_ticks = now + 60ULL * pers.cntfrq;
	assert(annibale_usb_validate_handoff_dt(&bad, sizeof(bad), now, &out) == USB_HO_ERR_CLOCK);
	bad = pers; bad.flags &= ~ANNIBALE_USB_HANDOFF_FLAG_WDT_ARMED;
	assert(annibale_usb_validate_handoff_dt(&bad, sizeof(bad), now, &out) == USB_HO_ERR_FLAGS);
	bad = pers; bad.flags &= ~ANNIBALE_USB_HANDOFF_FLAG_UFS_BLOCK;
	assert(annibale_usb_validate_handoff_dt(&bad, sizeof(bad), now, &out) == USB_HO_ERR_FLAGS);

	/* 6. JSON stop-report formatter (good, unmasked, error) */
	struct annibale_dwc3_raw b = make_sample(100ULL, true, false, false, 0U);
	struct annibale_dwc3_raw a0 = make_sample(200ULL, false, true, true, 0U);
	struct annibale_dwc3_raw a1 = make_sample(300ULL, false, true, true, 0U);
	char json[768];
	assert(!annibale_usb_format_stop_report(0ULL, &b, &a0, &a1, json, 60U));
	assert(annibale_usb_format_stop_report(0ULL, &b, &a0, &a1, json, sizeof(json)));
	if (argc >= 4) {
		FILE *f = fopen(argv[1], "w");
		assert(f != NULL);
		fputs(json, f);
		fclose(f);

		/* Emit an unmasked after-sample for negative observation cross-check. */
		struct annibale_dwc3_raw bad_a1 = make_sample(300ULL, false, true, false, 0U);
		assert(annibale_usb_format_stop_report(0ULL, &b, &a0, &bad_a1, json, sizeof(json)));
		f = fopen(argv[2], "w");
		assert(f != NULL);
		fputs(json, f);
		fclose(f);

		/* Emit an error stop_status report (bit 63 set). */
		uint64_t err_status = (1ULL << 63) | (uint64_t)DWC3_ERR_NOT_HALTED;
		assert(annibale_usb_format_stop_report(err_status, &b, &a0, &a1, json, sizeof(json)));
		f = fopen(argv[3], "w");
		assert(f != NULL);
		fputs(json, f);
		fclose(f);
	}
	return 0;
}
"""


def check_loader_dt_parity() -> None:
    loader_txt = LOADER_BASE.read_text()
    hdr_txt = (IOKIT / "AnnibaleUsbTakeover.h").read_text()
    for token in (
        "0x31484253554e4e41ULL",
        "sizeof(struct annibale_usb_handoff_dt) == 48",
        "1u << 3",
    ):
        if token == "1u << 3":
            assert "USB_HANDOFF_FLAG_PERSISTENT" in loader_txt and "(1u << 3)" in loader_txt
            assert "ANNIBALE_USB_HANDOFF_FLAG_PERSISTENT" in hdr_txt and "(1U << 3)" in hdr_txt
            continue
        assert token in loader_txt, f"missing {token} in loader_01_base_log_dt.inc"
        assert token in hdr_txt, f"missing {token} in AnnibaleUsbTakeover.h"


def check_xnu_arm64_zero_mod_init(td: Path) -> None:
    cpo_json = ROOT / "build/DEVELOPMENT_ARM64_BCM2837/iokit/DEVELOPMENT/AnnibaleUsbInit.cpo.json"
    if not cpo_json.is_file():
        return
    raw = cpo_json.read_text().strip().rstrip(",")
    cc = json.loads(raw)
    if not Path(cc["directory"]).is_dir():
        return
    out_obj = str(td / "AnnibaleUsbInit.o")
    args = list(cc["arguments"])
    new_args: list[str] = []
    i = 0
    while i < len(args):
        a = args[i]
        if a == "-o":
            new_args.extend(["-o", out_obj])
            i += 2
            continue
        if a.endswith("AnnibaleUsbInit.cpp"):
            new_args.append(str(IOKIT / "AnnibaleUsbInit.cpp"))
            i += 1
            continue
        if a in ("-MD", "-MF", "-MT", "-MQ"):
            i += 2 if a != "-MD" else 1
            continue
        new_args.append(a)
        i += 1
    new_args[2:2] = ["-I", str(IOKIT), "-Wshadow"]
    r = subprocess.run(new_args, cwd=cc["directory"], capture_output=True, text=True, check=False)
    assert r.returncode == 0, f"XNU arm64 compile failed:\n{r.stderr}"
    usb_warns = [l for l in r.stderr.splitlines() if "AnnibaleUsb" in l]
    assert not usb_warns, f"unexpected warnings:\n{usb_warns}"
    ot = subprocess.run(["otool", "-l", out_obj], capture_output=True, text=True, check=True)
    assert "__mod_init_func" not in ot.stdout, "AnnibaleUsbInit.o must emit ZERO __mod_init_func entries"


def main() -> int:
    check_loader_dt_parity()
    with tempfile.TemporaryDirectory(prefix="annibale-usb-takeover-") as td_s:
        td = Path(td_s)
        good_json = td / "good.json"
        bad_json = td / "bad.json"
        err_json = td / "err.json"
        for lang, ext, std in (("c", "c", "-std=c11"), ("c++", "cpp", "-std=c++17")):
            src = td / f"takeover.{ext}"
            exe = td / f"takeover_{lang.replace('+', 'p')}"
            src.write_text(HARNESS)
            cc = os.environ.get("CC", "clang") if lang == "c" else os.environ.get("CXX", "clang++")
            subprocess.run(
                [cc, std, "-Wall", "-Wextra", "-Werror", "-Wshadow",
                 "-fsanitize=address,undefined", "-I", str(IOKIT), str(src), "-o", str(exe)],
                check=True,
            )
            subprocess.run([str(exe), str(good_json), str(bad_json), str(err_json)], check=True)

        # Cross-verify generated JSON directly with tools/s8-usb-stop-report.py!
        r_good = subprocess.run([sys.executable, str(STOP_REPORT), str(good_json)],
                                capture_output=True, text=True, check=False)
        assert r_good.returncode == 0, f"s8-usb-stop-report rejected good JSON:\n{r_good.stdout}\n{r_good.stderr}"
        good_out = json.loads(r_good.stdout)
        assert good_out["observations"] == ["firmware-return-success", "halted-observed"], good_out

        r_bad = subprocess.run([sys.executable, str(STOP_REPORT), str(bad_json)],
                               capture_output=True, text=True, check=False)
        assert r_bad.returncode == 0, f"s8-usb-stop-report failed to parse bad JSON:\n{r_bad.stderr}"
        bad_out = json.loads(r_bad.stdout)
        assert "event-ring0-interrupt-not-masked" in bad_out["observations"], bad_out

        r_err = subprocess.run([sys.executable, str(STOP_REPORT), str(err_json)],
                               capture_output=True, text=True, check=False)
        assert r_err.returncode == 0, f"s8-usb-stop-report failed to parse err JSON:\n{r_err.stderr}"
        err_out = json.loads(r_err.stdout)
        assert "firmware-return-error" in err_out["observations"], err_out

        check_xnu_arm64_zero_mod_init(td)

    print("test-annibale-usb-takeover: PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
