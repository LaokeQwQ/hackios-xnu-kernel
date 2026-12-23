#!/usr/bin/env python3
"""Exercise the IPA/GSI bring-up sequencing and preflight gating."""
from pathlib import Path
import subprocess
import tempfile

source_dir = Path(__file__).resolve().parents[2] / "xnu/files/bsd/dev/annibale"
HARNESS = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "annibale_ipa_bringup.inc"
#include <sys/annibale_rest.h>
static bool ipa_busy;
void annibale_busy(enum annibale_busy who, bool busy) { assert(who == ANNIBALE_BUSY_IPA); ipa_busy = busy; }

#define ANNIBALE_RPMH_IPA_ICC_COMPLETED 1
#define ANNIBALE_RPMH_CLIENT_MODEM 1u
static int icc_result, clock_calls;
static bool clock_ok;
static uint8_t ip0_aux[8] = { 0, 0x4b };
static uint32_t annibale_cmd_db_lookup(const char *key, const uint8_t **data, uint32_t *len) {
    assert(!strcmp(key, "IP0"));
    *data = ip0_aux; *len = sizeof(ip0_aux); return 0x50100;
}
static int annibale_rpmh_ipa_icc_active(bool acquire) { assert(acquire); return icc_result; }
static bool annibale_rpmh_bcm_request(unsigned client, const char *name, unsigned x, unsigned y, bool keep) {
    assert(icc_result == ANNIBALE_RPMH_IPA_ICC_COMPLETED && client == ANNIBALE_RPMH_CLIENT_MODEM);
    assert(!strcmp(name, "IP0") && x == 0 && y == 6 && !keep);
    clock_calls++; return clock_ok;
}
/*__POWER__*/

static void test_power_order(void) {
    assert(annibale_ipa_return_safe());
    ipa_gsi_dma_active = true;
    assert(!annibale_ipa_return_safe());
    ipa_gsi_dma_active = false;
    assert(annibale_ipa_return_safe());
    ip0_aux[1] = 0;
    assert(ipa_data_power_acquire() == EINVAL && annibale_ipa_return_safe());
    ip0_aux[1] = 0x4b;
    assert(ipa_data_power_acquire() == EIO && !clock_calls && !annibale_ipa_return_safe());
    icc_result = ANNIBALE_RPMH_IPA_ICC_COMPLETED;
    assert(ipa_data_power_acquire() == EIO && clock_calls == 1 && !annibale_ipa_return_safe());
    clock_ok = true;
    assert(!ipa_data_power_acquire() && clock_calls == 2 && !annibale_ipa_return_safe());
}

static int fail_stage;   /* 0: none; else the ops index that fails */
static int calls[9];
static int ok_icc(void){ calls[0]++; return fail_stage==1?EIO:0; }
static int ok_smmu(void){ assert(calls[0] == 1); calls[1]++; return fail_stage==2?EIO:0; }
static int ok_pas(void){ assert(calls[1] == 1 && calls[3] == 0); calls[2]++; return fail_stage==3?EIO:0; }
static int ok_mmio(void){ assert(calls[2] == 1); calls[3]++; return fail_stage==4?EIO:0; }
static int ok_gsi(void){ assert(calls[3] == 1); calls[4]++; return fail_stage==5?EIO:0; }
static int ok_imm(void){ assert(calls[4] == 1); calls[5]++; return fail_stage==6?EIO:0; }
static bool waiting, qmi_waiting;
static int ok_qmi(void){ assert(calls[5] == 1); if (qmi_waiting) return EINPROGRESS; calls[6]++; return fail_stage==7?EIO:0; }
static int ok_dpm(void){ assert(calls[6] == 1); if (waiting) return EINPROGRESS; calls[7]++; return fail_stage==8?EIO:0; }
static int ok_ep(void){ assert(calls[7] == 1); calls[8]++; return fail_stage==9?EIO:0; }
static const struct ipa_bringup_ops ops = {
    ok_icc, ok_smmu, ok_pas, ok_mmio, ok_gsi, ok_imm, ok_dpm, ok_qmi, ok_ep
};
static const struct ipa_bringup_preflight good = { true, true, true, true, true, true };

static void run_to_end(struct ipa_bringup *b, const struct ipa_bringup_preflight *p)
{
    for (unsigned i = 0; i < 28 && b->stage != IPA_BRINGUP_READY &&
         b->stage != IPA_BRINGUP_HALTED && b->stage != IPA_BRINGUP_FAILED; i++)
        ipa_bringup_step(b, &ops, p);
}

static void test_preflight_gating(void)
{
    struct ipa_bringup b;
    struct ipa_bringup_preflight p;
    struct { bool ip0, bcm, quant, smmu, ee, ep; enum ipa_bringup_stop stop; } cases[] = {
        { false, true, true, true, true, true, IPA_STOP_IP0_UNRESOLVED },
        { true, false, true, true, true, true, IPA_STOP_IP0_UNRESOLVED },
        { true, true, false, true, true, true, IPA_STOP_IP0_QUANTIZE },
        { true, true, true, false, true, true, IPA_STOP_SMMU_SID },
        { true, true, true, true, false, true, IPA_STOP_GSI_EE },
        { true, true, true, true, true, false, IPA_STOP_ENDPOINTS },
    };
    for (unsigned i = 0; i < sizeof(cases)/sizeof(cases[0]); i++) {
        memset(&b, 0, sizeof(b)); memset(calls, 0, sizeof(calls));
        p = (struct ipa_bringup_preflight){ cases[i].ip0, cases[i].bcm, cases[i].quant,
            cases[i].smmu, cases[i].ee, cases[i].ep };
        run_to_end(&b, &p);
        assert(b.stage == IPA_BRINGUP_FAILED && b.stop == cases[i].stop);
        assert(!b.power_acquired && calls[0] == 0);   /* no power committed before preflight passes */
    }
}

static void test_happy_path(void)
{
    struct ipa_bringup b; memset(&b, 0, sizeof(b)); memset(calls, 0, sizeof(calls));
    fail_stage = 0;
    waiting = true;
    qmi_waiting = true;
    run_to_end(&b, &good);
    assert(b.stage == IPA_BRINGUP_QMI && !b.qmi_ready && calls[7] == 0 && calls[8] == 0);
    assert(ipa_bringup_step(&b, &ops, &good) == EINPROGRESS);
    qmi_waiting = false;
    run_to_end(&b, &good);
    assert(b.stage == IPA_BRINGUP_DPM && b.qmi_ready && !b.dpm_opened && calls[8] == 0);
    assert(ipa_bringup_step(&b, &ops, &good) == EINPROGRESS);
    waiting = false;
    run_to_end(&b, &good);
    assert(b.stage == IPA_BRINGUP_READY && b.stop == IPA_STOP_NONE);
    assert(b.power_acquired && b.smmu_mapped && b.pas_loaded && b.mmio_verified &&
           b.gsi_ready && b.imm_ready && b.qmi_ready && b.dpm_opened);
    for (unsigned i = 0; i < 9; i++) assert(calls[i] == 1);
}

static void test_stage_failure(void)
{
    struct ipa_bringup b;
    enum ipa_bringup_stop stops[] = { IPA_STOP_POWER, IPA_STOP_SMMU_SID, IPA_STOP_PAS,
        IPA_STOP_MMIO, IPA_STOP_GSI_ALLOC, IPA_STOP_GSI_IMM, IPA_STOP_QMI, IPA_STOP_DPM,
        IPA_STOP_ENDPOINTS };
    for (unsigned s = 1; s <= sizeof(stops)/sizeof(stops[0]); s++) {
        memset(&b, 0, sizeof(b)); memset(calls, 0, sizeof(calls));
        fail_stage = (int)s;
        run_to_end(&b, &good);
        assert(b.stage == IPA_BRINGUP_FAILED && b.stop == stops[s-1]);
        /* stages after the failing one are never invoked */
        for (unsigned k = s; k < sizeof(calls)/sizeof(calls[0]); k++) assert(calls[k] == 0);
        /* earlier acquired resources are retained for teardown */
        assert(b.power_acquired == (s > 1));
        assert(b.smmu_mapped == (s > 2));
        assert(b.pas_loaded == (s > 3));
        assert(b.mmio_verified == (s > 4));
        assert(b.gsi_ready == (s > 5));
        assert(b.imm_ready == (s > 6));
        assert(b.qmi_ready == (s > 7));
        assert(b.dpm_opened == (s > 8));
    }
    fail_stage = 0;
}

static void test_stage_caps(void)
{
    struct ipa_bringup b;
    memset(&b, 0, sizeof(b)); memset(calls, 0, sizeof(calls));
    b.max_stage = 1;
    run_to_end(&b, &good);
    assert(b.stage == IPA_BRINGUP_HALTED && b.stop == IPA_STOP_STAGE_CAP);
    assert(b.power_acquired && b.smmu_mapped && b.pas_loaded && b.mmio_verified &&
           !b.gsi_ready && !b.imm_ready && !b.dpm_opened && !b.qmi_ready);
    assert(calls[0] == 1 && calls[1] == 1 && calls[2] == 1 && calls[3] == 1);
    assert(calls[4] == 0 && calls[5] == 0 && calls[6] == 0 && calls[7] == 0 && calls[8] == 0);

    memset(&b, 0, sizeof(b)); memset(calls, 0, sizeof(calls));
    b.max_stage = 2;
    run_to_end(&b, &good);
    assert(b.stage == IPA_BRINGUP_HALTED && b.stop == IPA_STOP_STAGE_CAP);
    assert(b.power_acquired && b.pas_loaded && b.mmio_verified && b.gsi_ready &&
           b.imm_ready && b.qmi_ready && b.dpm_opened);
    assert(calls[7] == 1 && calls[8] == 0);

    /* Single-boot step-by-step progression across all 8 sub-stage gates (11..15, 18, 17, 16) + READY. */
    static const uint8_t seq[] = {
        IPA_STAGE_CAP_POWER, IPA_STAGE_CAP_SMMU, IPA_STAGE_CAP_PAS, IPA_STAGE_CAP_MMIO,
        IPA_STAGE_CAP_GSI, IPA_STAGE_CAP_IMM, IPA_STAGE_CAP_QMI, IPA_STAGE_CAP_DPM, 3u,
    };
    memset(&b, 0, sizeof(b)); memset(calls, 0, sizeof(calls));
    assert(ipa_bringup_set_cap(&b, 99u) == EINVAL);
    for (unsigned step = 0; step < sizeof(seq)/sizeof(seq[0]); step++) {
        assert(ipa_bringup_set_cap(&b, seq[step]) == 0);
        run_to_end(&b, &good);
        if (step + 1u < sizeof(seq)/sizeof(seq[0])) {
            assert(b.stage == IPA_BRINGUP_HALTED && b.stop == IPA_STOP_STAGE_CAP);
        } else {
            assert(b.stage == IPA_BRINGUP_READY && b.stop == IPA_STOP_NONE);
        }
        for (unsigned k = 0; k <= step; k++) assert(calls[k] == 1);
        for (unsigned k = step + 1u; k < 9u; k++) assert(calls[k] == 0);
    }
}

int main(void)
{
    test_power_order();
    uint8_t aux[8] = { 0, 0x4b };
    assert(ipa_ip0_vote(0x50100, aux, 8) == 6);
    assert(!ipa_ip0_vote(0x40100, aux, 8) && !ipa_ip0_vote(0x50100, aux, 4));
    aux[1] = 0;
    assert(!ipa_ip0_vote(0x50100, aux, 8));
    aux[0] = 1;
    assert(!ipa_ip0_vote(0x50100, aux, 8));
    test_preflight_gating();
    test_happy_path();
    test_stage_failure();
    test_stage_caps();
    printf("PASS: IPA/GSI bring-up preflight gating, QMI/stage caps, ordering and failure retention\n");
    return 0;
}
'''
with tempfile.TemporaryDirectory() as tmp:
    source = Path(tmp) / "test.c"
    exe = source.with_suffix("")
    data = (source_dir / 'annibale_ipa_data.inc').read_text()
    power = data[data.index('static bool ipa_power_started;'):data.index('/*\n * AP SID 0x4a0 S1 bypass.')]
    (Path(tmp) / "sys").mkdir()
    (Path(tmp) / "sys/annibale_rest.h").write_text((source_dir.parents[1] / "sys/annibale_rest.h").read_text())
    source.write_text(HARNESS.replace('/*__POWER__*/', power))
    subprocess.run(["clang", "-std=c17", "-Wall", "-Wextra", "-Werror",
                    "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                    "-I", str(source_dir), "-I", tmp, str(source), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
