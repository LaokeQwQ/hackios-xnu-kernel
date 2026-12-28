#!/usr/bin/env python3
"""Host tests for IPA 5.5 Q6 EE1 GSI halt, pre-shutdown HOLB, and SSR core-init latch."""
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
ANNIBALE = ROOT / "xnu/files/bsd/dev/annibale"

gsi_src = (ANNIBALE / "annibale_ipa_gsi.inc").read_text()
ep_src = (ANNIBALE / "annibale_ipa_ep.inc").read_text()
q6_src = (ANNIBALE / "annibale_ipa_q6.inc").read_text()
data_src = (ANNIBALE / "annibale_ipa_data.inc").read_text()
smem_src = (ANNIBALE / "annibale_ipa_smem_cmd.inc").read_text()

# Static wiring checks against production sources.
assert '#include "annibale_ipa_q6.inc"' in data_src
assert 'PE_parse_boot_argn("ipa_q6_halt", &ipa_q6_halt_arg' in data_src
assert '#define IPA_RX_BUF_CAP          IPA_RX_BUF_STRIDE' in data_src
assert '.on_rx_error = ipa_data_rx_err,' in smem_src
assert "bool\nannibale_ipa_ssr_ap_stopped(void)" in q6_src
assert "static bool ipa_core_inited;" in smem_src
assert "if (!ipa_core_inited) {" in smem_src and "ipa_core_inited = true;" in smem_src
assert smem_src.index("ipa_core_inited = true;") < smem_src.index("ipa_ep_apply(&ipa_device_ep_ops, &cmd_ep)")
assert "0x26000" not in q6_src.replace("0x26000 + 0x80*k", "")

HARNESS_TEMPLATE = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uintptr_t vm_offset_t;

#define IPA_GSI_HOST_TEST 1
#define IPA_Q6_HOST_TEST 1

static int ipa_bringup_lock;
static void lck_mtx_lock(int *l) { assert(*l == 0); *l = 1; }
static void lck_mtx_unlock(int *l) { assert(*l == 1); *l = 0; }
static void delay_for_interval(uint32_t interval, uint64_t scale) { (void)interval; (void)scale; }
#define NSEC_PER_USEC 1000ull
#define NSEC_PER_MSEC 1000000ull

static bool ipa_power_started;
static bool ipa_gsi_dma_active;
#define IPA_BRINGUP_GSI    15
#define IPA_BRINGUP_FAILED 99
static struct { int stage; } ipa_bringup_state = { IPA_BRINGUP_GSI };
static vm_offset_t ipa_reg_vbase;
static vm_offset_t ipa_gsi_vbase;

/* IPA endpoint register mock */
struct holb_write { uint32_t off, val; };
static struct holb_write ipa_wr_log[64];
static unsigned ipa_wr_cnt, ipa_rd_cnt;
static uint32_t mock_ep_rd(uint32_t off) { ipa_rd_cnt++; (void)off; return 1u; }
static void mock_ep_wr(uint32_t off, uint32_t val) {
    assert(ipa_wr_cnt < 64u);
    ipa_wr_log[ipa_wr_cnt++] = (struct holb_write){ off, val };
}

#include "annibale_ipa_ep.inc"
static const struct ipa_ep_ops ipa_device_ep_ops = { mock_ep_rd, mock_ep_wr };

/* GSI MMIO mock */
static uint32_t gsi_glob_en = 0x10u; /* preserve unrelated bits */
static uint32_t gsi_glob_stts;
static uint32_t gsi_scratch0 = 0x15u; /* unrelated low/high bits */
static unsigned gsi_clr_count;
static unsigned sleep_calls;
static uint32_t sleep_ms_total;

struct cmd_script {
    uint8_t status;         /* value written to SCRATCH_0 bits 7..5 */
    unsigned delay_polls;   /* polls returning 0 before writing status */
    bool gp_before_scratch; /* assert GP_INT1 while SCRATCH_0 == 0, then populate after 2ms reread */
};

static struct cmd_script scripts[32];
static unsigned script_len, script_idx;
static uint32_t cmd_log[32];
static unsigned cmd_count;
static unsigned polls_since_cmd;
static bool gp_reread_pending;
static uint8_t pending_status;
static bool active_cmd;
static unsigned active_delay;
static bool active_gp_before;

static void ipa_q6_sleep_ms(uint32_t ms) {
    sleep_calls++;
    sleep_ms_total += ms;
    if (gp_reread_pending && ms == 2u) {
        gp_reread_pending = false;
        gsi_scratch0 = (gsi_scratch0 & ~(0x7u << 5)) | ((uint32_t)(pending_status & 0x7u) << 5);
    }
}

uint32_t ipa_gsi_host_rd(uint32_t off) {
    /* Hard guard: Q6 EE 1 MMIO (0x26000..0x37fff) must NEVER be touched by the halt path. */
    assert(off < 0x26000u);
    if (off == 0x25204u) return gsi_glob_en;
    if (off == 0x25200u) {
        if (active_cmd && active_gp_before && polls_since_cmd >= active_delay) {
            gsi_glob_stts |= 0x2u;
            active_gp_before = false;
            gp_reread_pending = true;
        }
        return gsi_glob_stts;
    }
    if (off == 0x25400u) {
        if (active_cmd && !active_gp_before && !gp_reread_pending) {
            if (polls_since_cmd >= active_delay) {
                gsi_scratch0 = (gsi_scratch0 & ~(0x7u << 5)) | ((uint32_t)(pending_status & 0x7u) << 5);
                if (pending_status != 0u) gsi_glob_stts |= 0x2u;
                active_cmd = false;
            } else {
                polls_since_cmd++;
            }
        }
        return gsi_scratch0;
    }
    return 0u;
}

void ipa_gsi_host_wr(uint32_t off, uint32_t v) {
    assert(off < 0x26000u);
    if (off == 0x25204u) {
        gsi_glob_en = v;
    } else if (off == 0x25208u) {
        gsi_clr_count++;
        gsi_glob_stts &= ~v;
    } else if (off == 0x25400u) {
        gsi_scratch0 = v;
    } else if (off == 0x25018u) {
        /* GLOB_IRQ_EN bit 1 must be set and SCRATCH_0 bits 7..5 cleared before issuing command. */
        assert((gsi_glob_en & 0x2u) != 0u);
        assert(((gsi_scratch0 >> 5) & 0x7u) == 0u);
        assert((gsi_glob_stts & 0x2u) == 0u);
        assert(cmd_count < 32u);
        cmd_log[cmd_count++] = v;
        struct cmd_script s = script_idx < script_len ? scripts[script_idx++] : (struct cmd_script){ 1u, 0u, false };
        pending_status = s.status;
        active_delay = s.delay_polls;
        active_gp_before = s.gp_before_scratch;
        gp_reread_pending = false;
        polls_since_cmd = 0;
        active_cmd = true;
    }
}

#include "annibale_ipa_gsi.inc"
__Q6_SRC__

static void reset_mock(void) {
    ipa_bringup_lock = 0;
    ipa_wr_cnt = ipa_rd_cnt = 0;
    gsi_glob_en = 0x10u;
    gsi_glob_stts = 0x2u; /* stale pending bit to confirm pre-clear */
    gsi_scratch0 = 0x15u | (0x7u << 5); /* stale status to confirm pre-clear */
    gsi_clr_count = 0;
    sleep_calls = 0;
    sleep_ms_total = 0;
    script_len = script_idx = 0;
    cmd_count = 0;
    active_cmd = false;
    gp_reread_pending = false;
}

int main(void) {
    /* 1. Default ipa_q6_halt=0: disabled; halt_all returns -EOPNOTSUPP. */
    reset_mock();
    ipa_q6_halt_arg = 0;
    ipa_power_started = true;
    ipa_reg_vbase = 0x1000u;
    ipa_gsi_vbase = 0x2000u;
    assert(!annibale_ipa_q6_halt_enabled());
    assert(ipa_wr_cnt == 0);
    assert(ipa_q6_halt_all_locked() == -EOPNOTSUPP && cmd_count == 0);

    /* 2. Enabled, IPA never powered: halt_all returns 0 without MMIO. */
    reset_mock();
    ipa_q6_halt_arg = 1;
    ipa_power_started = false;
    assert(annibale_ipa_q6_halt_enabled());
    assert(ipa_wr_cnt == 0);
    assert(ipa_q6_halt_all_locked() == 0 && cmd_count == 0);

    /* 3. Enabled, IPA powered but ipa_gsi_vbase == 0 (Guard 1): halt_all fails closed with -ENODEV. */
    reset_mock();
    ipa_q6_halt_arg = 1;
    ipa_power_started = true;
    ipa_reg_vbase = 0x1000u;
    ipa_gsi_vbase = 0;
    assert(ipa_q6_halt_all_locked() == -ENODEV && cmd_count == 0 && ipa_bringup_lock == 0);

    /* 4. Pre-shutdown HOLB: writes HOL_BLOCK_EN(18..22) = 1 twice each, plus final readback barrier. */
    reset_mock();
    ipa_reg_vbase = 0x1000u;
    ipa_gsi_vbase = 0x2000u;
    ipa_q6_write_holb_locked();
    assert(ipa_wr_cnt == 10u && ipa_rd_cnt == 1u && ipa_bringup_lock == 0);
    const uint8_t eps[5] = { 18u, 19u, 20u, 21u, 22u };
    for (unsigned i = 0; i < 5u; i++) {
        uint32_t expected_off = 0x102cu + 0x80u * eps[i];
        assert(ipa_wr_log[2u * i].off == expected_off && ipa_wr_log[2u * i].val == 1u);
        assert(ipa_wr_log[2u * i + 1u].off == expected_off && ipa_wr_log[2u * i + 1u].val == 1u);
    }

    /* 5. Nominal 9-channel halt: mix of status 1 (SUCCESS), 2 (NOT_RUNNING), GP_INT1 2ms reread, and status 6 retries. */
    reset_mock();
    scripts[0] = (struct cmd_script){ 1u, 0u, false };
    scripts[1] = (struct cmd_script){ 2u, 1u, false };
    scripts[2] = (struct cmd_script){ 1u, 0u, true };  /* GP_INT1 fires before SCRATCH_0 -> 2 ms reread */
    /* ch 3: 10 retries of status 6 (AGAIN), succeeds on 11th attempt (attempt=10) */
    for (unsigned r = 0; r < 10u; r++) scripts[3u + r] = (struct cmd_script){ 6u, 0u, false };
    scripts[13] = (struct cmd_script){ 1u, 0u, false };
    for (unsigned k = 0; k < 5u; k++) scripts[14u + k] = (struct cmd_script){ (k & 1u) ? 2u : 1u, 0u, false };
    script_len = 19u;
    assert(ipa_q6_halt_all_locked() == 0 && ipa_bringup_lock == 0);
    assert(ipa_wr_cnt == 10u && ipa_rd_cnt == 1u); /* HOLB re-applied before halt loop */
    assert(cmd_count == 19u);
    /* Verify exact command words: 1 | (ch << 5) | (1 << 13) */
    assert(cmd_log[0] == (1u | (0u << 5) | (1u << 13)));
    assert(cmd_log[1] == (1u | (1u << 5) | (1u << 13)));
    assert(cmd_log[2] == (1u | (2u << 5) | (1u << 13)));
    for (unsigned r = 0; r < 11u; r++) assert(cmd_log[3u + r] == (1u | (3u << 5) | (1u << 13)));
    for (unsigned ch = 4u; ch <= 8u; ch++) assert(cmd_log[10u + ch] == (1u | (ch << 5) | (1u << 13)));
    /* Unrelated GLOB_IRQ_EN bit 4 preserved, GP_INT1 bit 1 cleared on exit */
    assert(gsi_glob_en == 0x10u);
    assert((gsi_scratch0 & 0x1fu) == 0x15u);
    assert(gsi_clr_count >= 19u * 2u);
    assert(sleep_ms_total >= 10u * 5u + 2u);

    /* 6. Retry exhaustion: 11 consecutive status 6 (AGAIN) fails with -EAGAIN and stops immediately. */
    reset_mock();
    scripts[0] = (struct cmd_script){ 1u, 0u, false };
    for (unsigned r = 0; r < 11u; r++) scripts[1u + r] = (struct cmd_script){ 6u, 0u, false };
    script_len = 12u;
    assert(ipa_q6_halt_all_locked() == -EAGAIN && cmd_count == 12u && gsi_glob_en == 0x10u && ipa_bringup_lock == 0);

    /* 7. Unexpected firmware error status (3, 4, 5, 7) fails immediately with -EIO (no retries). */
    const uint8_t bad_st[4] = { 3u, 4u, 5u, 7u };
    for (unsigned i = 0; i < 4u; i++) {
        reset_mock();
        scripts[0] = (struct cmd_script){ bad_st[i], 0u, false };
        script_len = 1u;
        assert(ipa_q6_halt_all_locked() == -EIO && cmd_count == 1u && gsi_glob_en == 0x10u);
    }

    /* 8. Timeout with no GP_INT1 fails with -ETIMEDOUT after 1252 polls; GP_INT1 with stuck 0 fails with -EIO. */
    reset_mock();
    scripts[0] = (struct cmd_script){ 0u, 2000u, false };
    script_len = 1u;
    assert(ipa_q6_halt_all_locked() == -ETIMEDOUT && cmd_count == 1u && sleep_calls == 1252u && gsi_glob_en == 0x10u);

    reset_mock();
    scripts[0] = (struct cmd_script){ 0u, 0u, true };
    script_len = 1u;
    assert(ipa_q6_halt_all_locked() == -EIO && cmd_count == 1u && gsi_glob_en == 0x10u);

    /* Flow enable extends the original command wait without reissuing it. */
    reset_mock();
    scripts[0] = (struct cmd_script){ 1u, 2600u, false };
    scripts[1] = (struct cmd_script){ 6u, 0u, false };
    script_len = 2u;
    assert(ipa_q6_command(8u, IPA_Q6_CMD_ENABLE_FLOW, NULL, NULL, NULL) == 0);
    assert(ipa_q6_command(8u, IPA_Q6_CMD_DISABLE_FLOW, NULL, NULL, NULL) == -EIO);
    assert(cmd_count == 2 && cmd_log[0] == 0x2103 && cmd_log[1] == 0x2104);

    /* 9. AP-side SSR predicate: allows restart when ipa_power_started=true & DMA stopped, blocks on active DMA or FAILED. */
    ipa_power_started = true;
    ipa_gsi_dma_active = false;
    ipa_bringup_state.stage = IPA_BRINGUP_GSI;
    assert(annibale_ipa_ssr_ap_stopped());
    ipa_gsi_dma_active = true;
    assert(!annibale_ipa_ssr_ap_stopped());
    ipa_gsi_dma_active = false;
    ipa_bringup_state.stage = IPA_BRINGUP_FAILED;
    assert(!annibale_ipa_ssr_ap_stopped());

    printf("ok  test-annibale-ipa-q6 (9 Q6 channels, HOLB, GP_INT1 reread, retries, fail-closed guards)\n");
    return 0;
}
'''

MUTATIONS = (
    ("cmd ee field", "(IPA_Q6_EE << 13)", "(0u << 13)"),
    ("status 2 not running", "status == IPA_Q6_STATUS_NOT_RUNNING", "false"),
    ("retry budget", "attempt < IPA_Q6_HALT_RETRIES", "attempt < 5u"),
    ("gsi_vbase guard", "if (ipa_gsi_vbase == 0) {", "if (false) {"),
    ("holb double write", "ipa_device_ep_ops.wr(reg, 1u);\n\t\tipa_device_ep_ops.wr(reg, 1u);", "ipa_device_ep_ops.wr(reg, 1u);"),
    ("second holb", "\tipa_q6_write_holb_locked();\n\n\tuint8_t statuses", "\tuint8_t statuses"),
    ("glob_irq_en restore", "orig_en & ~GSI_GLOB_IRQ_GP_INT1", "orig_en | GSI_GLOB_IRQ_GP_INT1"),
)


def run_build(tmp, src_text, quiet=False):
    cfile = Path(tmp) / "test.c"
    exe = Path(tmp) / "test"
    cfile.write_text(HARNESS_TEMPLATE.replace("__Q6_SRC__", src_text))
    subprocess.run([
        "cc", "-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
        "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
        "-I", str(ANNIBALE), str(cfile), "-o", str(exe),
    ], check=True)
    res = subprocess.run([str(exe)], capture_output=True, text=True)
    if not quiet:
        sys.stdout.write(res.stdout)
        sys.stderr.write(res.stderr)
    return res.returncode == 0


with tempfile.TemporaryDirectory() as tmp:
    if not run_build(tmp, q6_src):
        sys.exit("test-annibale-ipa-q6: FAILED")
    for label, old, new in MUTATIONS:
        assert q6_src.count(old) == 1, f"mutation {label} target not found once"
        assert not run_build(tmp, q6_src.replace(old, new), quiet=True), f"mutation not rejected: {label}"
    print(f"ok  test-annibale-ipa-q6 mutations ({len(MUTATIONS)}/{len(MUTATIONS)} rejected)")
