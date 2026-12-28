#!/usr/bin/env python3
"""Host ASan+UBSan, K90 DTS cross-check, and real XNU 12377 Clang test for adreno8_acd.h."""
import gzip
import json
import pathlib
import re
import subprocess
import sys
import tempfile

KERNEL_ROOT = pathlib.Path(__file__).resolve().parents[2]
TOP_ROOT = KERNEL_ROOT.parent
ADRENO8_DIR = KERNEL_ROOT / "xnu/files/bsd/dev/adreno8"
ACD_H = ADRENO8_DIR / "adreno8_acd.h"
DTS_GZ = TOP_ROOT / "docs/analysis/data/annibale.dts.gz"
BSD_BUILD = KERNEL_ROOT / "build/DEVELOPMENT_ARM64_BCM2837/bsd/DEVELOPMENT"


def verify_against_k90_dts() -> None:
    if not DTS_GZ.is_file():
        print("NOTE: K90 DTS archive absent; skipping live DTS cross-check")
        return
    with gzip.open(DTS_GZ, "rt", errors="replace") as f:
        lines = f.readlines()
    dts_pairs = []
    cur_acd = 0
    in_bin232 = False
    depth = 0
    for line in lines:
        s = line.strip()
        if s == "qcom,speed-bin = <0xe8>;":
            in_bin232 = True
            depth = 1
            continue
        if not in_bin232:
            continue
        depth += s.count("{") - s.count("}")
        if depth <= 0:
            break
        m_acd = re.search(r"qcom,acd-level = <(0x[0-9a-fA-F]+)>;", s)
        if m_acd:
            cur_acd = int(m_acd.group(1), 16)
        m_freq = re.search(r"qcom,gpu-freq = <(0x[0-9a-fA-F]+)>;", s)
        if m_freq:
            dts_pairs.append((int(m_freq.group(1), 16), cur_acd))
            cur_acd = 0
    # DTS lists fastest first; adreno8_k90_bin232_points is slowest first.
    dts_pairs.reverse()
    assert len(dts_pairs) == 14, f"expected 14 bin-232 points in DTS, got {len(dts_pairs)}"

    hdr_text = ACD_H.read_text()
    hdr_pairs = [
        (int(hz), int(lvl, 16))
        for hz, lvl in re.findall(r"\{\s*(\d+)u,\s*(0x[0-9a-fA-F]+)u\s*\}", hdr_text)
    ]
    assert hdr_pairs == dts_pairs, f"DTS mismatch:\n  hdr={hdr_pairs}\n  dts={dts_pairs}"
    print(f"OK   K90 DTS bin 0xe8 cross-check: all {len(dts_pairs)} Hz + 11 qcom,acd-level words match")


HARNESS = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "adreno8_acd.h"

static const uint32_t k90_gx_hz[ADRENO8_ACD_GX_POINTS_K90] = {
    0u,
    160000000u, 222000000u, 342000000u, 389000000u, 443000000u,
    525000000u, 607000000u, 660000000u, 734000000u, 832000000u,
    900000000u, 967000000u, 1050000000u, 1100000000u,
};

static struct adreno8_acd_candidate make_valid_cand(void) {
    struct adreno8_acd_candidate c;
    memset(&c, 0, sizeof(c));
    c.thermal_acd_enabled = true;
    c.is_gen8 = true;
    c.is_hwsched_cold_boot = true;
    c.fw_verified = true;
    c.speed_bin = ADRENO8_ACD_BIN_K90;
    c.cx_gdscr = ADRENO8_ACD_GDSC_SW_COLLAPSE; /* collapsed, POWER_ON=0 */
    c.cx_hw_ctrl = 0u;
    c.gx_count = ADRENO8_ACD_GX_POINTS_K90;
    c.gx_hz = k90_gx_hz;
    return c;
}

int main(void) {
    struct adreno8_acd_table tbl;
    struct adreno8_acd_candidate c = make_valid_cand();

    /* 1. Happy-path preflight & exact 69-DWORD / 276-byte wire layout (design §6.2). */
    assert(adreno8_acd_preflight(&c, &tbl) == ADRENO8_ACD_OK);
    assert(tbl.version == 1u);
    assert(tbl.enable_by_level == 0x7ff0u);
    assert(tbl.stride == 1u);
    assert(tbl.num_levels == 11u);
    assert(tbl.data[0] == 0xc8285ffdu);
    assert(tbl.data[10] == 0x88295ffdu);
    for (uint32_t i = 11u; i < ADRENO8_ACD_MAX_DATA_WORDS; i++) {
        assert(tbl.data[i] == 0u);
    }

    uint32_t pkt[ADRENO8_HFI_ACD_TBL_DWORDS];
    assert(adreno8_acd_build_table(1u, &tbl, c.gx_count, pkt) == ADRENO8_ACD_OK);
    assert(pkt[0] == 0x00104507u);
    assert(pkt[1] == 1u && pkt[2] == 0x7ff0u && pkt[3] == 1u && pkt[4] == 11u);
    assert(pkt[5] == 0xc8285ffdu && pkt[15] == 0x88295ffdu);
    const uint8_t *raw = (const uint8_t *)pkt;
    /* Bytes 64..275 (212 bytes) must be strictly zero (design §6.2). */
    for (size_t b = 64u; b < ADRENO8_HFI_ACD_TBL_BYTES; b++) {
        assert(raw[b] == 0u);
    }

    /* 2. FEATURE_CTRL packet & ACK validation (with and without bit 19 record flag). */
    uint32_t fctl[ADRENO8_HFI_FEATURE_CTRL_DWORDS];
    assert(adreno8_acd_build_feature_ctrl(2u, fctl) == ADRENO8_ACD_OK);
    assert(fctl[0] == ((2u << 20) | (4u << 8) | 11u));
    assert(fctl[1] == 12u && fctl[2] == 1u && fctl[3] == 0u);
    uint32_t ack_fctl_ok[4] = { 0u, fctl[0] | (1u << 19), 0u, 0u };
    assert(adreno8_acd_check_ack(fctl[0], ack_fctl_ok, 4u) == ADRENO8_ACD_OK);
    uint32_t ack_fctl_err[4] = { 0u, fctl[0], 0u, 1u };
    assert(adreno8_acd_check_ack(fctl[0], ack_fctl_err, 4u) == ADRENO8_ACD_ERR_BAD_ACK);
    assert(adreno8_acd_check_ack(fctl[0], ack_fctl_ok, 3u) == ADRENO8_ACD_ERR_BAD_ACK);
    uint32_t ack_fctl_badseq[4] = { 0u, fctl[0] ^ (1u << 20), 0u, 0u };
    assert(adreno8_acd_check_ack(fctl[0], ack_fctl_badseq, 4u) == ADRENO8_ACD_ERR_BAD_SEQ);

    uint32_t ack_tbl_ok[3] = { 0u, pkt[0], 0u };
    assert(adreno8_acd_check_ack(pkt[0], ack_tbl_ok, 3u) == ADRENO8_ACD_OK);
    uint32_t ack_tbl_fail[3] = { 0u, pkt[0], 0xfffffffeu };
    assert(adreno8_acd_check_ack(pkt[0], ack_tbl_fail, 3u) == ADRENO8_ACD_ERR_BAD_ACK);

    /* 3. AOSS QMP enable & disable 4-byte-aligned 32-byte payloads. */
    uint8_t qmp[ADRENO8_ACD_QMP_MAX_BYTES];
    uint32_t qmp_len = 0u;
    assert(adreno8_acd_qmp_payload(true, qmp, &qmp_len) == ADRENO8_ACD_OK);
    assert(qmp_len == 32u);
    assert(strcmp((const char *)qmp, "{class: gpu, res: acd, val: 1}") == 0);
    assert(qmp[30] == 0u && qmp[31] == 0u);
    assert(adreno8_acd_qmp_payload(false, qmp, &qmp_len) == ADRENO8_ACD_OK);
    assert(qmp_len == 32u && strcmp((const char *)qmp, "{class: gpu, res: acd, val: 0}") == 0);

    /* 4. Negative preflight boundaries (design §7.3). */
    c = make_valid_cand(); c.thermal_acd_enabled = false;
    assert(adreno8_acd_preflight(&c, &tbl) == ADRENO8_ACD_ERR_DISABLED);

    c = make_valid_cand(); c.is_hwsched_cold_boot = false;
    assert(adreno8_acd_preflight(&c, &tbl) == ADRENO8_ACD_ERR_NOT_HWSCHED);

    c = make_valid_cand(); c.speed_bin = 100u; /* non-232 bin rejected */
    assert(adreno8_acd_preflight(&c, &tbl) == ADRENO8_ACD_ERR_BAD_BIN);

    c = make_valid_cand(); c.fw_verified = false;
    assert(adreno8_acd_preflight(&c, &tbl) == ADRENO8_ACD_ERR_BAD_FW);

    c = make_valid_cand(); c.cx_gdscr = ADRENO8_ACD_GDSC_POWER_ON; /* CX already powered */
    assert(adreno8_acd_preflight(&c, &tbl) == ADRENO8_ACD_ERR_CX_ALREADY_ON);

    c = make_valid_cand(); c.cx_hw_ctrl = ADRENO8_ACD_GDSC_POWER_ON; /* CX HW-controlled */
    assert(adreno8_acd_preflight(&c, &tbl) == ADRENO8_ACD_ERR_CX_ALREADY_ON);

    c = make_valid_cand(); c.gx_count = 14u; /* missing speed */
    assert(adreno8_acd_preflight(&c, &tbl) == ADRENO8_ACD_ERR_BAD_TABLE_LEN);

    uint32_t dup_hz[ADRENO8_ACD_GX_POINTS_K90];
    memcpy(dup_hz, k90_gx_hz, sizeof(dup_hz));
    dup_hz[6] = dup_hz[5];
    c = make_valid_cand(); c.gx_hz = dup_hz;
    assert(adreno8_acd_preflight(&c, &tbl) == ADRENO8_ACD_ERR_DUP_OR_ORDER);

    uint32_t bad_hz[ADRENO8_ACD_GX_POINTS_K90];
    memcpy(bad_hz, k90_gx_hz, sizeof(bad_hz));
    bad_hz[14] = 1101000000u;
    c = make_valid_cand(); c.gx_hz = bad_hz;
    assert(adreno8_acd_preflight(&c, &tbl) == ADRENO8_ACD_ERR_FREQ_MISMATCH);

    /* Non-zero tail word or wrong seq rejected when building table. */
    c = make_valid_cand();
    assert(adreno8_acd_preflight(&c, &tbl) == ADRENO8_ACD_OK);
    tbl.data[11] = 1u;
    assert(adreno8_acd_build_table(1u, &tbl, c.gx_count, pkt) == ADRENO8_ACD_ERR_BAD_MASK);
    tbl.data[11] = 0u;
    assert(adreno8_acd_build_table(0u, &tbl, c.gx_count, pkt) == ADRENO8_ACD_ERR_BAD_SEQ);

    /* 5. Per-boot-generation state machine: strict ordering, latch first error, reset re-entry. */
    struct adreno8_acd_state st;
    memset(&st, 0, sizeof(st));
    adreno8_acd_state_begin_boot(&st);
    assert(st.boot_gen == 1u && st.phase == ADRENO8_ACD_PHASE_IDLE && !st.qmp_enabled);
    assert(adreno8_acd_state_advance(&st, ADRENO8_ACD_PHASE_PREFLIGHT_OK) == ADRENO8_ACD_OK);
    assert(adreno8_acd_state_advance(&st, ADRENO8_ACD_PHASE_QMP_SENT) == ADRENO8_ACD_OK);
    assert(st.qmp_enabled);
    assert(adreno8_acd_state_advance(&st, ADRENO8_ACD_PHASE_FEATURE_ACK) == ADRENO8_ACD_OK);
    assert(adreno8_acd_state_record_err(&st, ADRENO8_ACD_ERR_BAD_ACK, false) == ADRENO8_ACD_ERR_BAD_ACK);
    /* Must refuse further transitions after failure in same boot generation. */
    assert(adreno8_acd_state_advance(&st, ADRENO8_ACD_PHASE_TABLE_ACK) == ADRENO8_ACD_ERR_BAD_STATE);
    assert(st.first_err == ADRENO8_ACD_ERR_BAD_ACK);
    /* Cold reset begins gen 2 and clears prior failure/success cleanly. */
    adreno8_acd_state_begin_boot(&st);
    assert(st.boot_gen == 2u && st.phase == ADRENO8_ACD_PHASE_IDLE && st.first_err == ADRENO8_ACD_OK && !st.qmp_enabled);
    assert(adreno8_acd_state_advance(&st, ADRENO8_ACD_PHASE_PREFLIGHT_OK) == ADRENO8_ACD_OK);
    assert(adreno8_acd_state_advance(&st, ADRENO8_ACD_PHASE_QMP_SENT) == ADRENO8_ACD_OK);
    assert(adreno8_acd_state_advance(&st, ADRENO8_ACD_PHASE_FEATURE_ACK) == ADRENO8_ACD_OK);
    assert(adreno8_acd_state_advance(&st, ADRENO8_ACD_PHASE_TABLE_ACK) == ADRENO8_ACD_OK);
    assert(adreno8_acd_state_advance(&st, ADRENO8_ACD_PHASE_STARTED) == ADRENO8_ACD_OK);
    assert(adreno8_acd_state_advance(&st, ADRENO8_ACD_PHASE_DCVS_OK) == ADRENO8_ACD_OK);

    puts("adreno8 acd: ok");
    return 0;
}
'''


def check_xnu_syntax() -> None:
    oj = BSD_BUILD / "adreno8_hfi.o.json"
    if not oj.is_file():
        return
    entry = json.loads(oj.read_text().strip().rstrip(","))
    args, skip = [], False
    for a in entry["arguments"]:
        if skip:
            skip = False
            continue
        if a in ("-o", "-MF", "-MT", "-MQ"):
            skip = True
            continue
        if a in ("-c", "-MD", "-MMD", "-MP") or a.startswith("-MJ") or a.endswith("adreno8_hfi.c"):
            continue
        args.append(a)
    with tempfile.TemporaryDirectory() as td:
        probe = pathlib.Path(td) / "probe_acd.c"
        probe.write_text('#include "adreno8_acd.h"\nint probe_acd_ref(void);\nint probe_acd_ref(void) { return (int)ADRENO8_HFI_ACD_TBL_BYTES; }\n')
        cmd = [args[0], "-fsyntax-only", f"-I{ADRENO8_DIR}"] + args[1:] + [str(probe)]
        p = subprocess.run(cmd, cwd=entry["directory"], capture_output=True, text=True)
        warns = [l for l in p.stderr.splitlines() if "warning:" in l and "missing-include-dirs" not in l]
        errs = [l for l in p.stderr.splitlines() if "error:" in l]
        if p.returncode != 0 or errs or warns:
            print(p.stderr, file=sys.stderr)
            sys.exit(1)
    print("OK   real XNU 12377 arm64 clang -fsyntax-only on adreno8_acd.h: rc=0 warns=0")


def main() -> None:
    verify_against_k90_dts()
    with tempfile.TemporaryDirectory() as td:
        td_path = pathlib.Path(td)
        c_src = td_path / "t.c"
        cpp_src = td_path / "t.cpp"
        c_exe = td_path / "t_c"
        cpp_exe = td_path / "t_cpp"
        c_src.write_text(HARNESS)
        cpp_src.write_text(HARNESS)
        common = [
            "-O1", "-g", "-Wall", "-Wextra", "-Werror", "-Wshadow", "-Wconversion", "-Wpedantic",
            "-fsanitize=address,undefined", "-fno-sanitize-recover=all", f"-I{ADRENO8_DIR}",
        ]
        subprocess.run(["cc", "-std=c11", *common, "-o", str(c_exe), str(c_src)], check=True)
        subprocess.run([str(c_exe)], check=True)
        subprocess.run(["c++", "-std=c++17", *common, "-o", str(cpp_exe), str(cpp_src)], check=True)
        subprocess.run([str(cpp_exe)], check=True)
    check_xnu_syntax()


if __name__ == "__main__":
    main()
