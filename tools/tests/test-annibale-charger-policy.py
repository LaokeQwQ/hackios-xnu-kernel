#!/usr/bin/env python3
"""Host unit tests covering all §11.1 charging policy, MCA transaction, thermal, antiburn, PDO and CP safety matrices."""
import os
from pathlib import Path
import subprocess
import tempfile

SOURCE = Path(__file__).resolve().parents[2] / "xnu/files/bsd/dev/annibale"

FIXTURE = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#ifndef __unused
#define __unused __attribute__((unused))
#endif

#define KERNEL 1
#define LCK_GRP_DECLARE(g, n) int g __attribute__((unused))
#define LCK_MTX_DECLARE(m, g) int m
#define LCK_SLEEP_DEFAULT 0
#define THREAD_UNINT 0
#define NSEC_PER_MSEC 1000000ULL
#define NSEC_PER_SEC 1000000000ULL
#define os_atomic_load(p, o) (*(p))
#define Z_WAITOK 0
#define kalloc_data(n, f) malloc(n)
#define kfree_data(p, n) free(p)
#define scnprintf snprintf
#define SYSCTL_DECL(...)
#define SYSCTL_PROC(...)
#define SYSCTL_OUT(r, p, n) (assert((n) <= sizeof((r)->text)), memcpy((r)->text, p, n), 0)

struct sysctl_oid;
struct sysctl_req { char text[4096]; };

static uint64_t fake_now = 1000000ULL;
static uint64_t mach_absolute_time(void) { return fake_now; }
static void nanoseconds_to_absolutetime(uint64_t ns, uint64_t *out) { *out = ns; }
static void lck_mtx_lock(int *l) { assert((*l)++ == 0); }
static void lck_mtx_unlock(int *l) { assert((*l)-- == 1); }
typedef void *event_t;
static unsigned wakeups;
static void thread_wakeup(event_t e) { (void)e; wakeups++; }
static int lck_mtx_sleep_deadline(int *l, int f, event_t e, int it, uint64_t deadline) {
    (void)f; (void)e; (void)it;
    assert(*l == 1);
    if (fake_now < deadline) fake_now = deadline;
    return 0;
}

static int battery_trace;
static uint32_t trace_refused;
static int battery_power_capture;
static int battery_only;
static bool chg_hv_enabled;
static int ext_flag;
static int annibale_battery_external(void) { return ext_flag; }
static uint64_t adc5_abs_to_ms(uint64_t abs_time) {
    uint64_t ms = abs_time / NSEC_PER_MSEC;
    return ms != 0ULL ? ms : 1ULL;
}

#include "annibale_charger_policy.inc"
#include "annibale_charger_probe.h"
#include "annibale_charger_mca.inc"
#include "annibale_charger_hv.inc"

static void put_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)((v >> 8) & 0xffu);
    p[2] = (uint8_t)((v >> 16) & 0xffu);
    p[3] = (uint8_t)((v >> 24) & 0xffu);
}

/* ---- Row 1-3: JEITA staging, hot-stop, and VBAT OVP ---- */
static void test_jeita_and_ovp(void) {
    struct charge_latch latch = { .band = -1 };
    struct charge_limits l = { 0 };
    const int32_t mv1[] = { 4200, 4201, 4150, 4149 };
    const uint32_t ma1[] = { 1376, 1032, 1032, 1376 };
    for (unsigned i = 0; i < 4; i++) {
        charge_limits_for(500, mv1[i], XM_DCP, 0, &latch, &l);
        assert(l.enable && l.ichg_ma == ma1[i] && l.iterm_ma == 374 && l.fv_mv == 4500);
    }

    latch = (struct charge_latch){ .band = -1 };
    const int32_t mv2[] = { 4049, 4050, 3920, 3919 };
    const bool en2[] = { true, false, false, true };
    for (unsigned i = 0; i < 4; i++) {
        charge_limits_for(5000, mv2[i], XM_DCP, 0, &latch, &l);
        assert(l.enable == en2[i] && l.fv_mv == 4070 && l.ichg_ma == 2000);
    }

    latch = (struct charge_latch){ .band = -1 };
    const int32_t mv3[] = { 4545, 4546, 4481, 4480 };
    const bool ovp3[] = { false, true, true, false };
    for (unsigned i = 0; i < 4; i++) {
        charge_limits_for(2500, mv3[i], XM_DCP, 0, &latch, &l);
        assert(latch.ovp == ovp3[i] && l.enable == !ovp3[i]);
    }
}

/* ---- Row 4: HVDCP3 5 V vs confirmed 9 V + external constraints ---- */
static void test_hvdcp_5v_and_9v(void) {
    struct charge_latch latch = { .band = -1 };
    struct charge_limits l = { 0 };
    struct charge_policy_constraints c = { 0 };

    /* Unconfirmed or 5 V HVDCP3 stays at DCP 1500/2000 mA. */
    charge_limits_for_ex(2500, 3900, XM_HVDCP3, 0, &c, &latch, &l);
    assert(l.enable && l.icl_ma == 1500 && l.ichg_ma == 2000);

    c.confirmed_volt_mv = 5000;
    charge_limits_for_ex(2500, 3900, XM_HVDCP3, 0, &c, &latch, &l);
    assert(l.enable && l.icl_ma == 1500 && l.ichg_ma == 2000);

    /* Confirmed 9 V HVDCP3 uses 1600/3600 mA; HVDCP2 uses 1200/2600 mA. */
    c.confirmed_volt_mv = 9000;
    charge_limits_for_ex(2500, 3900, XM_HVDCP3, 0, &c, &latch, &l);
    assert(l.enable && l.icl_ma == 1600 && l.ichg_ma == 3600);
    charge_limits_for_ex(2500, 3900, XM_HVDCP2, 0, &c, &latch, &l);
    assert(l.enable && l.icl_ma == 1200 && l.ichg_ma == 2600);

    /* Still clamped by thermal table and port budget. */
    c.thermal_level_valid = true;
    c.thermal_level = 8;
    charge_limits_for_ex(2500, 3900, XM_HVDCP3, 0, &c, &latch, &l);
    assert(l.enable && l.icl_ma == 1150 && l.ichg_ma == 2310);

    /* Verified port cap clamps SDP 2500/3000 down to standard 500 mA. */
    c = (struct charge_policy_constraints){ .port_icl_cap_ma = 500, .port_ichg_cap_ma = 500 };
    charge_limits_for_ex(2500, 3900, XM_SDP, 0, &c, &latch, &l);
    assert(l.enable && l.icl_ma == 500 && l.ichg_ma == 500);

    /* PD / PD_VERIFY / PPS 5 V vs unconfirmed vs 9 V ICL caps (K90 mca_strategy_buckchg 0x9c4). */
    const int32_t pd_types[] = { XM_PD, XM_PD_VERIFY, XM_PPS };
    for (unsigned i = 0; i < 3; i++) {
        /* Unconfirmed VBUS (0 mV) stays conservative at 1600 mA. */
        c = (struct charge_policy_constraints){ .confirmed_volt_mv = 0 };
        charge_limits_for_ex(2500, 3900, pd_types[i], 3000, &c, &latch, &l);
        assert(l.enable && l.icl_ma == 1600 && l.ichg_ma == 3000);

        /* Confirmed 5 V lifts Buck ICL to min(2500, pdo_ma), never exceeding PDO[0]. */
        c = (struct charge_policy_constraints){ .confirmed_volt_mv = 5000 };
        charge_limits_for_ex(2500, 3900, pd_types[i], 3000, &c, &latch, &l);
        assert(l.enable && l.icl_ma == 2500 && l.ichg_ma == 3000);
        charge_limits_for_ex(2500, 3900, pd_types[i], 2000, &c, &latch, &l);
        assert(l.enable && l.icl_ma == 2000 && l.ichg_ma == 3000);
        charge_limits_for_ex(2500, 3900, pd_types[i], 1500, &c, &latch, &l);
        assert(l.enable && l.icl_ma == 1500 && l.ichg_ma == 3000);
        charge_limits_for_ex(2500, 3900, pd_types[i], 0, &c, &latch, &l);
        assert(l.enable && l.icl_ma == 500 && l.ichg_ma == 3000);

        /* Confirmed 9 V clamps strictly back to K90 DTS in_pd = 1600 mA (14.4 W). */
        c = (struct charge_policy_constraints){ .confirmed_volt_mv = 9000 };
        charge_limits_for_ex(2500, 3900, pd_types[i], 3000, &c, &latch, &l);
        assert(l.enable && l.icl_ma == 1600 && l.ichg_ma == 3000);
    }

    /* Thermal table, port cap, and fault/hold still override 5 V PD 2500 mA. */
    c = (struct charge_policy_constraints){
        .confirmed_volt_mv = 5000, .thermal_level_valid = true, .thermal_level = 1,
    };
    charge_limits_for_ex(2500, 3900, XM_PD, 3000, &c, &latch, &l);
    assert(l.enable && l.icl_ma == 1800 && l.ichg_ma == 1800);
    c = (struct charge_policy_constraints){ .confirmed_volt_mv = 5000, .port_icl_cap_ma = 1200 };
    charge_limits_for_ex(2500, 3900, XM_PD_VERIFY, 3000, &c, &latch, &l);
    assert(l.enable && l.icl_ma == 1200 && l.ichg_ma == 3000);
    c = (struct charge_policy_constraints){ .confirmed_volt_mv = 5000, .force_stop = true };
    charge_limits_for_ex(2500, 3900, XM_PPS, 3000, &c, &latch, &l);
    assert(!l.enable && !l.input_suspend);
}

/* ---- Row 5: Wired thermal 15x10 table (levels 0, 1, 8, 15, 16 + mask 0x1980) ---- */
static void test_thermal_table(void) {
    struct charger_thermal_caps caps;

    /* Level 0 clears input cap and uses external chg_curr if present. */
    charger_thermal_limits(true, 0, XM_DCP, 5000, 2200, &caps);
    assert(caps.valid && !caps.has_icl && caps.has_ichg && caps.ichg_ma == 2200 && !caps.has_cp);
    charger_thermal_limits(true, 0, XM_DCP, 5000, 0, &caps);
    assert(caps.valid && !caps.has_icl && !caps.has_ichg);

    /* Level 1 (first row) and level 15 (last row). */
    charger_thermal_limits(true, 1, XM_DCP, 5000, 0, &caps);
    assert(caps.valid && caps.has_icl && caps.icl_ma == 1800 && caps.ichg_ma == 1800 && caps.cp_ma[0] == 13500);
    charger_thermal_limits(true, 1, XM_HVDCP3, 9000, 0, &caps);
    assert(caps.valid && caps.has_icl && caps.icl_ma == 1500 && caps.ichg_ma == 3000 && caps.cp_ma[5] == 13500);

    /* Level 8: 1800/1150/1800/2310, all 6 CP columns = 4000. */
    charger_thermal_limits(true, 8, XM_DCP, 5000, 0, &caps);
    assert(caps.valid && caps.icl_ma == 1800 && caps.ichg_ma == 1800);
    for (unsigned i = 0; i < 6; i++) assert(caps.cp_ma[i] == 4000);
    charger_thermal_limits(true, 8, XM_HVDCP3, 9000, 0, &caps);
    assert(caps.valid && caps.icl_ma == 1150 && caps.ichg_ma == 2310);

    /* Level 15: 1100/600/500/500, all 6 CP columns = 500. */
    charger_thermal_limits(true, 15, XM_DCP, 5000, 0, &caps);
    assert(caps.valid && caps.icl_ma == 1100 && caps.ichg_ma == 500 && caps.cp_ma[0] == 500);
    charger_thermal_limits(true, 15, XM_HVDCP3, 9000, 0, &caps);
    assert(caps.valid && caps.icl_ma == 600 && caps.ichg_ma == 500 && caps.cp_ma[5] == 500);

    /* Mask 0x1980 types (7, 8, 11, 12) clear input limit column while keeping ICHG/CP. */
    const int32_t masked[] = { XM_HVDCP3_B, XM_HVDCP3P5, XM_PD_VERIFY, XM_PPS };
    for (unsigned i = 0; i < 4; i++) {
        charger_thermal_limits(true, 8, masked[i], 9000, 0, &caps);
        assert(caps.valid && !caps.has_icl && caps.has_ichg && caps.ichg_ma == 2310 && caps.cp_ma[0] == 4000);
    }

    /* Level 16, negative, or invalid source: rejected and never relaxes. */
    charger_thermal_limits(true, 16, XM_DCP, 5000, 0, &caps);
    assert(!caps.valid && !caps.has_icl && !caps.has_ichg);
    charger_thermal_limits(true, -1, XM_DCP, 5000, 0, &caps);
    assert(!caps.valid);
    charger_thermal_limits(false, 1, XM_DCP, 5000, 0, &caps);
    assert(!caps.valid);
}

/* ---- Row 6-7: Dual-NTC connector antiburn trigger & recovery ---- */
static void test_connector_antiburn(void) {
    struct antiburn_state st = { 0 };
    struct antiburn_input in = {
        .enabled = true, .ntc0_valid = true, .ntc1_valid = true, .board_valid = true, .role_valid = true,
        .ntc0_c = 60, .ntc1_c = 58, .board_c = 51, .usb_online = true, .now_ms = 1000,
    };

    /* T=60, B=51: must NOT trigger board combo (b.le 50). */
    assert(!antiburn_evaluate(&st, &in));
    in.now_ms = 2000;
    in.board_c = 50;
    /* T=60, B=50: MUST trigger board combo. */
    assert(antiburn_evaluate(&st, &in) && st.reason == ANTIBURN_REASON_BOARD_COMB);

    /* Recovery check (row 7): T=54, rate=3 C/s -> stays latched while CID or OTG active. */
    in.now_ms = 3000; in.ntc0_c = 51; in.ntc1_c = 50; in.cid = true; in.otg = false;
    assert(antiburn_evaluate(&st, &in));
    in.now_ms = 4000; in.ntc0_c = 54; in.ntc1_c = 50; in.cid = true; in.otg = false; /* rate = +3 C/s */
    assert(antiburn_evaluate(&st, &in) && st.last_rate_c_per_s == 3);
    in.now_ms = 5000; in.ntc0_c = 51; in.ntc1_c = 50; in.cid = false; in.otg = true;
    assert(antiburn_evaluate(&st, &in));
    in.now_ms = 6000; in.ntc0_c = 54; in.ntc1_c = 50; in.cid = false; in.otg = true; /* rate = +3 C/s */
    assert(antiburn_evaluate(&st, &in));
    /* Missing NTC breaks trust and must NOT clear latch. */
    in.now_ms = 7000; in.ntc1_valid = false; in.cid = false; in.otg = false;
    assert(antiburn_evaluate(&st, &in) && !st.sensors_trusted);
    /* Re-establishing baseline on first valid sample after gap must NOT clear with fake 0 rate. */
    in.now_ms = 8000; in.ntc1_valid = true; in.ntc0_c = 51; in.ntc1_c = 50;
    assert(antiburn_evaluate(&st, &in) && !st.rate_valid);
    /* Second valid sample with T=54 < 55, rate=3 < 4, !cid, !otg clears and requests QUALIFY. */
    in.now_ms = 9000; in.ntc0_c = 54; in.ntc1_c = 50;
    assert(!antiburn_evaluate(&st, &in) && st.recovered_needs_qualify);

    /* Absolute T=65 triggers even with high board temp. */
    st = (struct antiburn_state){ 0 };
    in = (struct antiburn_input){
        .enabled = true, .ntc0_valid = true, .ntc1_valid = true, .board_valid = true, .role_valid = true,
        .ntc0_c = 40, .ntc1_c = 65, .board_c = 55, .usb_online = true, .now_ms = 1000,
    };
    assert(antiburn_evaluate(&st, &in) && st.reason == ANTIBURN_REASON_OVER_TEMP);

    /* Rate trigger: T=35 with +4 C/s triggers. */
    st = (struct antiburn_state){ 0 };
    in = (struct antiburn_input){
        .enabled = true, .ntc0_valid = true, .ntc1_valid = true, .board_valid = true, .role_valid = true,
        .ntc0_c = 31, .ntc1_c = 30, .board_c = 55, .usb_online = true, .now_ms = 1000,
    };
    assert(!antiburn_evaluate(&st, &in));
    in.now_ms = 2000; in.ntc0_c = 35;
    assert(antiburn_evaluate(&st, &in) && st.reason == ANTIBURN_REASON_RATE && st.last_rate_c_per_s == 4);
}

/* ---- 7-slot PDO parser & PPS/Fixed PD encoders (§5.5) ---- */
static void test_pdo_and_encoders(void) {
    uint8_t buf[256] = { 0 };
    /* Slot 0: Fixed 5V 3A */
    put_le32(buf + 0 * 12 + 0, 5000);
    put_le32(buf + 0 * 12 + 4, 5000);
    put_le32(buf + 0 * 12 + 8, 3000);
    /* Slot 1: empty (all zero) - must NOT be compacted */
    /* Slot 2: malformed (min > max) */
    put_le32(buf + 2 * 12 + 0, 11000);
    put_le32(buf + 2 * 12 + 4, 5000);
    put_le32(buf + 2 * 12 + 8, 3000);
    /* Slot 3: Fixed 9V 3A */
    put_le32(buf + 3 * 12 + 0, 9000);
    put_le32(buf + 3 * 12 + 4, 9000);
    put_le32(buf + 3 * 12 + 8, 3000);
    /* Slot 4: PPS 3300..11000 mV, 5000 mA */
    put_le32(buf + 4 * 12 + 0, 3300);
    put_le32(buf + 4 * 12 + 4, 11000);
    put_le32(buf + 4 * 12 + 8, 5000);
    /* Slot 5: malformed (zero current) */
    put_le32(buf + 5 * 12 + 0, 5000);
    put_le32(buf + 5 * 12 + 4, 5000);
    put_le32(buf + 5 * 12 + 8, 0);

    struct mca_pdo_table t;
    mca_parse_pdos(buf, sizeof(buf), &t);
    assert(t.valid_count == 3 && t.malformed_count == 2);
    assert(t.slots[0].valid && !t.slots[0].is_pps && t.slots[0].max_ma == 3000);
    assert(!t.slots[1].valid && !t.slots[2].valid && !t.slots[5].valid && !t.slots[6].valid);
    assert(t.slots[3].valid && !t.slots[3].is_pps && t.slots[3].max_mv == 9000);
    assert(t.slots[4].valid && t.slots[4].is_pps && t.slots[4].min_mv == 3300 && t.slots[4].max_mv == 11000);

    uint32_t wire = 0;
    /* PPS encoding: (mV/20)<<16 | (mA/50), strict step & bounds check */
    assert(mca_encode_pps_pdo(&t.slots[4], 8200, 4000, &wire));
    assert(wire == (((8200u / 20u) << 16) | (4000u / 50u)));
    assert(!mca_encode_pps_pdo(&t.slots[4], 8210, 4000, &wire)); /* off 20 mV step */
    assert(!mca_encode_pps_pdo(&t.slots[4], 8200, 4025, &wire)); /* off 50 mA step */
    assert(!mca_encode_pps_pdo(&t.slots[4], 12000, 4000, &wire)); /* above max_mv */
    assert(!mca_encode_pps_pdo(&t.slots[4], 8200, 5050, &wire));  /* above max_ma */
    assert(!mca_encode_pps_pdo(&t.slots[3], 9000, 3000, &wire));  /* fixed, not PPS */

    /* Fixed encoding */
    assert(mca_encode_fixed_pd_volt(&t.slots[3], 9000, &wire) && wire == 9000);
    assert(!mca_encode_fixed_pd_volt(&t.slots[3], 5000, &wire));
    assert(!mca_encode_fixed_pd_volt(&t.slots[4], 9000, &wire));

    /* Adapter contract selection & renegotiation clearing (§4.2) */
    struct charger_contract ctr;
    charger_select_contract(true, true, 5050000, true, XM_PD, &t, &ctr);
    assert(ctr.confirmed && ctr.source == CHG_CONTRACT_PDO_5V && ctr.voltage_mv == 5000 && ctr.current_ma == 3000);
    /* Confirmed 9 V fixed PDO matches slot 3 without fabricating when VBUS is out of range. */
    charger_select_contract(true, true, 9050000, true, XM_PD, &t, &ctr);
    assert(ctr.confirmed && ctr.source == CHG_CONTRACT_PDO_FIXED && ctr.voltage_mv == 9000 && ctr.current_ma == 3000);
    charger_select_contract(true, true, 7000000, true, XM_PD, &t, &ctr);
    assert(!ctr.confirmed && ctr.voltage_mv == 0 && ctr.current_ma == 0);
    struct mca_pdo_table empty_pdos = { 0 };
    charger_select_contract(true, true, 5050000, true, XM_PD, &empty_pdos, &ctr);
    assert(!ctr.confirmed && ctr.voltage_mv == 0 && ctr.current_ma == 0);
    charger_select_contract(true, true, 5050000, true, XM_UNKNOWN, &t, &ctr);
    assert(!ctr.confirmed);
}

/* ---- Row 8: MCA 36 B short resp, bad seq, stale gen, tx refused, write fail, short notify after fault ---- */
enum tx_behavior {
    TX_OK_REPLY,
    TX_SHORT_36B,
    TX_BAD_SEQ,
    TX_RECONNECT_STALE,
    TX_REFUSE,
    TX_FAIL_PROP,
    TX_FAULT_MID_WRITE,
};
static enum tx_behavior g_tx_mode = TX_OK_REPLY;
static uint32_t g_fail_prop;
static uint32_t g_tx_calls;
static uint32_t g_ctrl_writes;
static uint32_t g_last_en_sent;
static uint32_t g_last_susp_sent;
static uint32_t g_mock_vbus_uv = 5050000u;
static uint32_t g_mock_chgr = 0u;
static uint32_t g_mock_otg_boost = 0u;
static uint32_t g_mock_otg_gate = 0u;

static int mock_tx(const void *data, uint32_t len) {
    assert(len == sizeof(struct pmic_mca_request));
    const struct pmic_mca_request *req = (const struct pmic_mca_request *)data;
    g_tx_calls++;
    if (req->opcode == BATTMGR_OP_CHG_CTRL) {
        g_ctrl_writes++;
    }
    if (req->opcode == BATTMGR_OP_CHG_CTRL && req->property == MCA_PROP_CHG_ENABLE) {
        g_last_en_sent = req->data[0];
    }
    if (req->opcode == BATTMGR_OP_CHG_CTRL && req->property == MCA_PROP_INPUT_SUSPEND) {
        g_last_susp_sent = req->data[0];
    }
    if (g_tx_mode == TX_REFUSE) {
        return -1;
    }
    if (g_tx_mode == TX_SHORT_36B) {
        uint32_t bad[9] = { BATTMGR_OWNER, BATTMGR_TYPE_REQ, req->opcode, req->property, 0, req->seq, 5100000, 0, 0 };
        annibale_pmic_glink_rx(bad, sizeof(bad));
        return 0;
    }
    if (g_tx_mode == TX_BAD_SEQ) {
        struct pmic_mca_response resp = {
            .owner = BATTMGR_OWNER, .type = BATTMGR_TYPE_REQ, .opcode = req->opcode,
            .property = req->property, .result = 0, .seq = req->seq + 99u,
        };
        put_le32(resp.value, 5100000u);
        annibale_pmic_glink_rx(&resp, sizeof(resp));
        return 0;
    }
    if (g_tx_mode == TX_RECONNECT_STALE) {
        uint32_t old_seq = req->seq;
        annibale_pmic_glink_set_tx(mock_tx);
        struct pmic_mca_response late = {
            .owner = BATTMGR_OWNER, .type = BATTMGR_TYPE_REQ, .opcode = req->opcode,
            .property = req->property, .result = 0, .seq = old_seq,
        };
        put_le32(late.value, 5100000u);
        annibale_pmic_glink_rx(&late, sizeof(late));
        return 0;
    }
    if (g_tx_mode == TX_FAULT_MID_WRITE && req->property == MCA_PROP_ICHG) {
        /* Inject CC_SHORT_VBUS fault mid-transaction before INPUT_SUSPEND=0 / CHG_ENABLE=1! */
        uint32_t fault_notify[68] = { BATTMGR_OWNER, BATTMGR_TYPE_NOTIFY, 18, MCA_NOTIFY_CC_SHORT_VBUS, 1 };
        annibale_pmic_glink_rx(fault_notify, sizeof(fault_notify));
        /* Follow immediately with a 16 B short notification: must NOT clear fault latch. */
        uint32_t short_notify[4] = { BATTMGR_OWNER, BATTMGR_TYPE_NOTIFY, 7, MCA_NOTIFY_CC_SHORT_VBUS };
        annibale_pmic_glink_rx(short_notify, sizeof(short_notify));
    }
    struct pmic_mca_response resp = {
        .owner = BATTMGR_OWNER, .type = BATTMGR_TYPE_REQ, .opcode = req->opcode,
        .property = req->property, .result = 0, .seq = req->seq,
    };
    if (g_tx_mode == TX_FAIL_PROP && req->property == g_fail_prop) {
        resp.result = 5u;
    } else if (req->opcode == BATTMGR_OP_BAT_INFO && req->property == MCA_PROP_VBUS_UV) {
        put_le32(resp.value, g_mock_vbus_uv);
    } else if (req->opcode == BATTMGR_OP_BAT_INFO && req->property == MCA_PROP_CHG_STATUS) {
        put_le32(resp.value, g_mock_chgr);
    } else if (req->opcode == BATTMGR_OP_BAT_INFO && req->property == MCA_PROP_OTG_BOOST_EN) {
        put_le32(resp.value, g_mock_otg_boost);
    } else if (req->opcode == BATTMGR_OP_BAT_INFO && req->property == MCA_PROP_OTG_GATE_EN) {
        put_le32(resp.value, g_mock_otg_gate);
    }
    annibale_pmic_glink_rx(&resp, sizeof(resp));
    /* Duplicate reply with same seq must be counted as dup and ignored. */
    annibale_pmic_glink_rx(&resp, sizeof(resp));
    return 0;
}

static void test_mca_transactions_and_faults(void) {
    int32_t v = 0;
    annibale_pmic_glink_set_tx(mock_tx);

    /* 36 B short response rejected */
    g_tx_mode = TX_SHORT_36B;
    assert(pmic_glink_mca_read(MCA_PROP_VBUS_UV) == MCA_TXN_TIMEOUT);
    assert(pmic_glink_state.stats.short_resp >= 1 && !mca_recent(MCA_VBUS, &v));

    /* Wrong seq rejected */
    g_tx_mode = TX_BAD_SEQ;
    assert(pmic_glink_mca_read(MCA_PROP_VBUS_UV) == MCA_TXN_TIMEOUT);
    assert(pmic_glink_state.stats.bad_seq >= 1 && !mca_recent(MCA_VBUS, &v));

    /* Stale generation reply after reconnect rejected; seq stays monotonic */
    uint32_t seq_before = pmic_glink_state.seq;
    g_tx_mode = TX_RECONNECT_STALE;
    assert(pmic_glink_mca_read(MCA_PROP_VBUS_UV) == MCA_TXN_STALE_SESSION);
    assert(pmic_glink_state.seq > seq_before && !mca_recent(MCA_VBUS, &v));

    /* Refused TX counted and next valid txn succeeds */
    g_tx_mode = TX_REFUSE;
    assert(pmic_glink_mca_read(MCA_PROP_VBUS_UV) == MCA_TXN_TX_REFUSED);
    assert(trace_refused >= 1);
    g_tx_mode = TX_OK_REPLY;
    assert(pmic_glink_mca_read(MCA_PROP_VBUS_UV) == MCA_TXN_OK);
    assert(mca_recent(MCA_VBUS, &v) && v == 5050000 && pmic_glink_state.stats.dup_resp >= 1);

    /* Write failure on VTERM aborts before CHG_ENABLE=1 and does NOT commit applied */
    struct charge_limits lim = { .enable = true, .icl_ma = 1500, .ichg_ma = 2000, .fv_mv = 4480, .iterm_ma = 374 };
    g_tx_mode = TX_FAIL_PROP;
    g_fail_prop = MCA_PROP_VTERM;
    g_last_en_sent = 99;
    pmic_glink_poll_and_control(&lim);
    assert(!pmic_glink_state.applied_set && g_last_en_sent == 0);

    /* Next valid transaction succeeds and commits applied */
    g_tx_mode = TX_OK_REPLY;
    pmic_glink_poll_and_control(&lim);
    assert(pmic_glink_state.applied_set && pmic_glink_state.applied.enable && g_last_en_sent == 1);

    /* Stop failure latches stop_unconfirmed and blocks re-enable until stop succeeds */
    g_tx_mode = TX_FAIL_PROP;
    g_fail_prop = MCA_PROP_CHG_ENABLE;
    pmic_glink_poll_and_control(NULL);
    assert(pmic_glink_state.stop_unconfirmed && !pmic_glink_state.applied_set);
    g_tx_mode = TX_OK_REPLY;
    g_last_en_sent = 99;
    /* First call after stop_unconfirmed MUST only confirm stop (CHG_ENABLE=0), never re-enable yet! */
    pmic_glink_poll_and_control(&lim);
    assert(!pmic_glink_state.stop_unconfirmed && g_last_en_sent == 0);
    /* Subsequent clean sample re-enables */
    pmic_glink_poll_and_control(&lim);
    assert(pmic_glink_state.applied_set && g_last_en_sent == 1);

    /* Mid-write fault notification + trailing 16 B short notification aborts enable & keeps fault latched */
    struct charge_limits lim2 = { .enable = true, .icl_ma = 1600, .ichg_ma = 3000, .fv_mv = 4470, .iterm_ma = 374 };
    g_tx_mode = TX_FAULT_MID_WRITE;
    g_last_en_sent = 99;
    pmic_glink_poll_and_control(&lim2);
    assert((pmic_glink_state.fault_mask & CHG_FAULT_CC_SHORT_VBUS) != 0);
    assert(pmic_glink_state.stats.short_notices >= 1);
    assert(g_last_en_sent == 0);
    assert(pmic_glink_state.applied.fv_mv == 4480);

    /* Fail-closed stop path (limits == NULL) under isolated fault MUST assert INPUT_SUSPEND=1 */
    g_tx_mode = TX_OK_REPLY;
    g_last_en_sent = 99;
    g_last_susp_sent = 99;
    pmic_glink_poll_and_control(NULL);
    assert(g_last_en_sent == 0 && g_last_susp_sent == 1);
    assert(pmic_glink_state.applied.input_suspend);

    /* If INPUT_SUSPEND=1 fails in fail-closed stop path, applied_set MUST stay false for 1 s retry */
    pmic_glink_state.applied.input_suspend = false;
    g_tx_mode = TX_FAIL_PROP;
    g_fail_prop = MCA_PROP_INPUT_SUSPEND;
    g_last_en_sent = 99;
    g_last_susp_sent = 99;
    pmic_glink_poll_and_control(NULL);
    assert(g_last_en_sent == 0 && g_last_susp_sent == 1);
    assert(!pmic_glink_state.applied_set);
    g_tx_mode = TX_OK_REPLY;

    /* Explicit 0 while attached does NOT clear isolate fault until detached + confirmed safe VBUS */
    uint32_t clear_notify[68] = { BATTMGR_OWNER, BATTMGR_TYPE_NOTIFY, 18, MCA_NOTIFY_CC_SHORT_VBUS, 0 };
    annibale_pmic_glink_rx(clear_notify, sizeof(clear_notify));
    assert((pmic_glink_state.fault_mask & CHG_FAULT_CC_SHORT_VBUS) != 0);
    mca_invalidate_supply(false);
    assert((pmic_glink_state.fault_mask & CHG_FAULT_CC_SHORT_VBUS) != 0);
    mca_note_detached_vbus_safe();
    assert((pmic_glink_state.fault_mask & CHG_FAULT_CC_SHORT_VBUS) == 0);

    /* Verify mca_copy_pdos and charger_xm_to_usb_type */
    struct mca_pdo_table copied_pdos;
    mca_copy_pdos(&copied_pdos);
    assert(copied_pdos.valid_count == 0);
    assert(charger_xm_to_usb_type(true, XM_PD, false) == 6);
    assert(charger_xm_to_usb_type(true, XM_TYPEC, false) == 5);
    assert(charger_xm_to_usb_type(true, XM_CDP, false) == 3);
    assert(charger_xm_to_usb_type(true, XM_UNKNOWN, true) == 0);
    assert(charger_xm_to_usb_type(false, XM_UNKNOWN, true) == 1);

    /* Verify read-only kern.annibale.charger_state sysctl formatter (including Wave 3 CHLS & Stage 2 fields) */
    assert(MCA_TXN_TIMEOUT_NS == 500ULL * NSEC_PER_MSEC);
    pmic_glink_state.diag_chls_written = 1u;
    pmic_glink_state.diag_chls_soc = 80u;
    pmic_glink_state.diag_chls_flags = 0x02u;
    pmic_glink_state.diag_chls_gen = 3u;
    pmic_glink_state.diag_chls_hold = true;
    pmic_glink_state.diag_stage2_probed = true;
    pmic_glink_state.diag_cell_vendor = 6u;
    strcpy(pmic_glink_state.diag_cell_name, "atl");
    strcpy(pmic_glink_state.diag_dev_name, "NVT7100");
    pmic_glink_state.diag_cp_probe_status = 1u;
    pmic_glink_state.diag_cp_nlpm_high = true;
    pmic_glink_state.diag_cp_int_high = true;
    pmic_glink_state.diag_cp_errorhl = 0u;
    pmic_glink_state.diag_cp_int_reg = 0x01u;
    pmic_glink_state.diag_adc5_active = false;
    pmic_glink_state.diag_adc5_err = -1;
    struct sysctl_req req = { 0 };
    assert(charger_state_sysctl(NULL, NULL, 0, &req) == 0);
    assert(strstr(req.text, "fsm=") != NULL && strstr(req.text, "stats ok=") != NULL &&
           strstr(req.text, "pdos=") != NULL &&
           strstr(req.text, "chls=1 soc=80 flags=0x2 gen=3 hold=1") != NULL &&
           strstr(req.text, "stage2 probed=1 cell=6(atl) dev=NVT7100") != NULL &&
           strstr(req.text, "probe_st=1 nlpm=1 int=1 errhl=0 irq=0x1") != NULL &&
           strstr(req.text, "adc5 active=0 err=-1") != NULL);

    pmic_glink_state.diag_adc5_active = true;
    pmic_glink_state.diag_adc5_err = 0;
    pmic_glink_state.diag_adc5_valid_mask = 0x1fu;
    pmic_glink_state.diag_adc5_mc[0] = 31200;
    pmic_glink_state.diag_adc5_mc[1] = 30500;
    pmic_glink_state.diag_adc5_mc[2] = 32100;
    pmic_glink_state.diag_adc5_mc[3] = 33400;
    pmic_glink_state.diag_adc5_mc[4] = 34000;
    pmic_glink_state.diag_adc5_raw[0] = 0x4123u;
    pmic_glink_state.diag_adc5_raw[1] = 0x2234u;
    pmic_glink_state.diag_ab_active = false;
    pmic_glink_state.diag_ab_hv_allowed = true;
    pmic_glink_state.diag_ab_hot_valid = true;
    pmic_glink_state.diag_ab_rate_valid = true;
    pmic_glink_state.diag_ab_reason = 0u;
    pmic_glink_state.diag_ab_hot_ch = 0u;
    pmic_glink_state.diag_ab_hot_c = 31;
    pmic_glink_state.diag_ab_rate_cs = 1;
    memset(&req, 0, sizeof(req));
    assert(charger_state_sysctl(NULL, NULL, 0, &req) == 0);
    assert(strstr(req.text, "adc5 active=1 err=0 mask=0x1f usb=31200(0x4123) conn2=30500(0x2234) "
                            "quiet=32100 chg0=33400 pmih=34000 ab=0 reason=0 hv=1 hot=31(1:0) rate=1(1)") != NULL);
    assert(strstr(req.text, "otg src=0 notify=0 cp_cfg=0") != NULL);
}

/* ---- Row 9: GH #31 OTG 5 V boost skips Buck writes and passive UCSI observer ---- */
static void test_otg_boost_and_usbc_observer(void) {
    struct charge_limits lim = { .enable = true, .icl_ma = 100, .ichg_ma = 100, .fv_mv = 4480, .iterm_ma = 374 };
    annibale_pmic_glink_set_tx(mock_tx);
    g_tx_mode = TX_OK_REPLY;
    g_mock_vbus_uv = 5050000u;
    g_mock_chgr = CHGR_DISABLE;
    g_mock_otg_boost = 1u;
    g_mock_otg_gate = 1u;

    /* 1. MCA_NOTIFY_ENABLE_BOOST(1) + 0x200d=1 blocks Buck CHG_ENABLE=1 writes completely. */
    uint32_t otg_on[68] = { BATTMGR_OWNER, BATTMGR_TYPE_NOTIFY, 18, MCA_NOTIFY_ENABLE_BOOST, 1 };
    annibale_pmic_glink_rx(otg_on, sizeof(otg_on));
    uint32_t otg_cp[68] = { BATTMGR_OWNER, BATTMGR_TYPE_NOTIFY, 18, MCA_NOTIFY_OTG_CP_CONFIG, 1 };
    annibale_pmic_glink_rx(otg_cp, sizeof(otg_cp));
    assert(mca_otg_sourcing());

    g_ctrl_writes = 0;
    pmic_glink_poll_and_control(&lim);
    assert(g_ctrl_writes == 0 && !pmic_glink_state.applied_set);
    assert(pmic_glink_state.mca[MCA_OTG_BOOST_EN].valid && pmic_glink_state.mca[MCA_OTG_BOOST_EN].value == 1);
    assert(pmic_glink_state.mca[MCA_OTG_GATE_EN].valid && pmic_glink_state.mca[MCA_OTG_GATE_EN].value == 1);

    /* 2. Passive UCSI owner 32779 & Altmode 32782 RX never wake BATTMGR or bump notices. */
    uint32_t notices_before = pmic_glink_state.notices;
    uint32_t wakeups_before = wakeups;
    uint8_t ucsi_read[64] = { 0 };
    put_le32(ucsi_read + 0, ANNIBALE_GLINK_OWNER_UCSI);
    put_le32(ucsi_read + 4, 1u);
    put_le32(ucsi_read + 8, ANNIBALE_UCSI_OP_READ);
    ucsi_read[12] = 0x20u; ucsi_read[13] = 0x01u; /* UCSI v1.2 */
    put_le32(ucsi_read + 16, ANNIBALE_UCSI_CCI_COMPLETE | (9u << 8));
    /* flags = connected(bit3) | pwr_src(bit4) | usb(bit5) | UFP(2 << 13) */
    uint16_t flags = (uint16_t)((1u << 3) | (1u << 4) | (1u << 5) | (2u << 13));
    ucsi_read[28] = 0x00u; ucsi_read[29] = 0x40u; /* change = CONNECT */
    ucsi_read[30] = (uint8_t)(flags & 0xffu);
    ucsi_read[31] = (uint8_t)(flags >> 8);
    annibale_pmic_glink_rx(ucsi_read, sizeof(ucsi_read));
    assert(pmic_glink_state.notices == notices_before && wakeups == wakeups_before);
    assert(pmic_glink_state.usbc_obs.ucsi_conn_valid && pmic_glink_state.usbc_obs.ucsi_connected &&
           pmic_glink_state.usbc_obs.ucsi_partner_type == 2u &&
           pmic_glink_state.usbc_obs.ucsi_headset_kind == ANNIBALE_USBC_HS_DIGITAL_UAC);

    /* 3. OTG detach clears sourcing and allows fresh Buck programming on next real charger. */
    fake_now += NSEC_PER_SEC;
    g_mock_otg_boost = 0u;
    g_mock_otg_gate = 0u;
    g_mock_chgr = CHGR_FULLON;
    uint32_t otg_off[68] = { BATTMGR_OWNER, BATTMGR_TYPE_NOTIFY, 18, MCA_NOTIFY_ENABLE_BOOST, 0 };
    annibale_pmic_glink_rx(otg_off, sizeof(otg_off));
    assert(pmic_glink_mca_read(MCA_PROP_OTG_BOOST_EN) == MCA_TXN_OK);
    assert(pmic_glink_mca_read(MCA_PROP_OTG_GATE_EN) == MCA_TXN_OK);
    assert(!mca_otg_sourcing());
    g_ctrl_writes = 0;
    pmic_glink_poll_and_control(&lim);
    assert(g_ctrl_writes > 0 && pmic_glink_state.applied_set && pmic_glink_state.applied.enable);
    g_mock_vbus_uv = 5050000u;
    g_mock_chgr = 0u;
}

/* ---- Row 10: CP presence vs enabled, wrong mode, unknown shutdown blocks Buck ---- */
static void test_cp_safety_guards(void) {
    struct cp_hw_status cp = {
        .present = true, .enabled = false, .mode_valid = true, .chip_id = CP_CHIP_ID_SC8585, .mode = CP_MODE_DIV2,
    };
    /* Present but not enabled -> never fast-charge */
    assert(!cp_safety_allows_fastcharge(&cp) && !cp_safety_blocks_buck(&cp));

    /* Enabled with invalid mode -> never fast-charge */
    cp.enabled = true; cp.mode_valid = false;
    assert(!cp_safety_allows_fastcharge(&cp));

    /* Enabled with unknown chip ID -> never fast-charge */
    cp.mode_valid = true; cp.chip_id = 0x00;
    assert(!cp_safety_allows_fastcharge(&cp));

    /* Valid SY6541 DIV2 enabled -> allowed */
    cp.chip_id = CP_CHIP_ID_SY6541;
    assert(cp_safety_allows_fastcharge(&cp));

    /* Shutdown readback failed -> FAULT, forbids merging back into Buck */
    cp.shutdown_requested = true; cp.shutdown_confirmed = false;
    assert(!cp_safety_allows_fastcharge(&cp) && cp_safety_blocks_buck(&cp));
    assert(charger_fsm_evaluate(true, true, true, XM_PD, true, 0, &cp) == CHG_STATE_FAULT);

    /* Once shutdown is confirmed, Buck is no longer blocked */
    cp.shutdown_confirmed = true;
    assert(!cp_safety_blocks_buck(&cp));
    assert(charger_fsm_evaluate(true, true, true, XM_PD, true, 0, &cp) == CHG_STATE_BUCK);
}

/* ---- Row 11: Lock-free annibale_battery_power_hud() seqlock getter ---- */
static void test_power_hud_getter(void) {
    struct annibale_power_hud h = { 0 };
    /* Bad pointer or size rejected */
    assert(!annibale_battery_power_hud(NULL, sizeof(h)));
    assert(!annibale_battery_power_hud(&h, sizeof(h) - 1));
    assert(!annibale_battery_power_hud(&h, sizeof(h) + 1));

    /* Before first publish: seq==0, VALID==0, ibus_ma==-1, xm_type==-1; live battery_only sets SUSP_REQ */
    battery_only = 0;
    assert(annibale_battery_power_hud(&h, sizeof(h)));
    assert(h.size == 64 && h.seq == 0 && h.flags == 0 && h.ibus_ma == -1 && h.xm_type == -1);
    battery_only = 1;
    assert(annibale_battery_power_hud(&h, sizeof(h)));
    assert(h.seq == 0 && (h.flags & POWER_HUD_FLAG_SUSP_REQ) != 0 && (h.flags & POWER_HUD_FLAG_VALID) == 0);
    battery_only = 0;

    /* Normal publish increments seq and preserves exact fields */
    struct annibale_power_hud src = {
        .sample_at = 11111ULL, .bus_at = 11100ULL, .supply_gen = 3,
        .soc_pct = 77, .vbat_mv = 4120, .ibat_ma = 1450, .temp_c = 31,
        .vbus_mv = 5040, .ibus_ma = 1580,
        .flags = POWER_HUD_FLAG_VALID | POWER_HUD_FLAG_PHYS_EXTERNAL | POWER_HUD_FLAG_CHG_ENABLED |
                 POWER_HUD_FLAG_VBUS_VALID | POWER_HUD_FLAG_IBUS_VALID,
        .status = 1, .fsm = CHG_STATE_BUCK, .xm_type = XM_PD,
    };
    power_hud_publish(&src);
    assert(annibale_battery_power_hud(&h, sizeof(h)));
    assert(h.size == 64 && h.seq == 1 && h.sample_at == 11111ULL && h.bus_at == 11100ULL &&
           h.supply_gen == 3 && h.soc_pct == 77 && h.vbat_mv == 4120 && h.ibat_ma == 1450 &&
           h.temp_c == 31 && h.vbus_mv == 5040 && h.ibus_ma == 1580 &&
           h.status == 1 && h.fsm == CHG_STATE_BUCK && h.xm_type == XM_PD &&
           (h.flags & POWER_HUD_FLAG_SUSP_REQ) == 0);

    /* Live battery_only=1 ORs SUSP_REQ immediately without waiting for next sample */
    battery_only = 1;
    assert(annibale_battery_power_hud(&h, sizeof(h)));
    assert((h.flags & POWER_HUD_FLAG_SUSP_REQ) != 0 && (h.flags & POWER_HUD_FLAG_SUSP_SETTLED) == 0);
    battery_only = 0;

    /* Odd seqlock (writer in progress) returns false after bounded retries without spinning forever */
    power_hud_seqlock |= 1u;
    assert(!annibale_battery_power_hud(&h, sizeof(h)));
    power_hud_seqlock &= ~1u;
    assert(annibale_battery_power_hud(&h, sizeof(h)) && h.seq == 1);
}

/* ---- Row 12: Stage 3A opt-in fixed 9 V PD state machine & MCA wire tests ---- */
static uint32_t g_hv_writes;
static uint32_t g_hv_last_mv;
static uint32_t g_hv_tx_result;

static int mock_hv_tx(const void *data, uint32_t len) {
    assert(len == sizeof(struct pmic_mca_request));
    const struct pmic_mca_request *req = (const struct pmic_mca_request *)data;
    struct pmic_mca_response resp;
    memset(&resp, 0, sizeof(resp));
    resp.owner = BATTMGR_OWNER;
    resp.type = BATTMGR_TYPE_REQ;
    resp.opcode = req->opcode;
    resp.property = req->property;
    resp.seq = req->seq;
    if (req->opcode == BATTMGR_OP_CHG_CTRL && req->property == MCA_PROP_FIXED_PD_VOLT) {
        g_hv_writes++;
        g_hv_last_mv = charger_read_le32(req->data);
        resp.result = g_hv_tx_result;
    }
    annibale_pmic_glink_rx(&resp, sizeof(resp));
    return 0;
}

static void test_stage3a_hv_fixed_9v(void) {
    struct charger_hv_state st;
    struct charger_hv_input in;
    struct charger_hv_decision dec;
    charger_hv_state_reset(&st);

    struct charger_fixed_9v_pdo pdos[2] = {
        { 5000, 5000, 3000 },
        { 9000, 9000, 2000 },
    };
    memset(&in, 0, sizeof(in));
    in.external = true;
    in.adc5_active = true;
    in.antiburn_hv_allowed = true;
    in.limits_enable = true;
    in.applied_ok = true;
    in.applied_icl_ma = 2500;
    in.vbus_valid = true;
    in.vbus_mv = 5050;
    in.now_ms = 10000;
    charger_fixed_9v_evaluate(XM_PD, pdos, 2, true, 2500, false, true, false, 5050, true, &in.eval9v);
    assert(in.eval9v.eligible && in.eval9v.pdo_slot == 1 && in.eval9v.target_icl_ma == 1600);

    /* 1. Default opt_in_enabled=false (chg_hv=0): strictly zero HV action. */
    in.opt_in_enabled = false;
    charger_hv_stage3a_decide(&st, &in, &dec);
    assert(dec.action == CHARGER_HV_ACT_NONE && dec.reason == CHARGER_HV_REASON_DISABLED && !dec.keep_9v_icl_cap);

    /* 2. Opt-in without pmic_adc5=2 active: refused fail-closed. */
    in.opt_in_enabled = true;
    in.adc5_active = false;
    charger_hv_stage3a_decide(&st, &in, &dec);
    assert(dec.action == CHARGER_HV_ACT_NONE && dec.reason == CHARGER_HV_REASON_NO_ADC5);

    /* 3. Active ADC5 but antiburn !hv_allowed: refused fail-closed. */
    in.adc5_active = true;
    in.antiburn_hv_allowed = false;
    charger_hv_stage3a_decide(&st, &in, &dec);
    assert(dec.action == CHARGER_HV_ACT_NONE && dec.reason == CHARGER_HV_REASON_ANTIBURN);

    /* 4. Pre-9V Buck ICL clamp ordering: 2500 mA applied must clamp ICL FIRST, never request 9 V. */
    in.antiburn_hv_allowed = true;
    charger_hv_stage3a_decide(&st, &in, &dec);
    assert(dec.action == CHARGER_HV_ACT_CLAMP_ICL && dec.reason == CHARGER_HV_REASON_WAIT_ICL);
    assert(dec.keep_9v_icl_cap && dec.icl_cap_ma == 1600 && dec.want_fast_poll);

    /* 5. Once Buck ICL <= 1600 is confirmed applied: request 9000 mV. */
    in.applied_icl_ma = 1600;
    charger_hv_stage3a_decide(&st, &in, &dec);
    assert(dec.action == CHARGER_HV_ACT_REQ_9V && dec.reason == CHARGER_HV_REASON_OK && dec.want_fast_poll);

    /* 6. Waiting for VBUS rise -> confirm at 9000 mV -> steady state. */
    st.requested_mv = 9000;
    st.req_ms = 10000;
    in.now_ms = 12000;
    charger_hv_stage3a_decide(&st, &in, &dec);
    assert(dec.action == CHARGER_HV_ACT_NONE && st.confirmed_mv == 0 && dec.want_fast_poll);

    in.vbus_mv = 9020;
    charger_fixed_9v_evaluate(XM_PD, pdos, 2, true, 2500, false, true, false, 9020, true, &in.eval9v);
    charger_hv_stage3a_decide(&st, &in, &dec);
    assert(dec.action == CHARGER_HV_ACT_NONE && st.confirmed_mv == 9000 && !dec.want_fast_poll);

    /* 7. VBUS > 9800 mV OVP immediately reverts to 5000 mV and blocks session. */
    in.vbus_mv = 9850;
    charger_hv_stage3a_decide(&st, &in, &dec);
    assert(dec.action == CHARGER_HV_ACT_REVERT_5V && dec.reason == CHARGER_HV_REASON_VBUS_OVP);
    assert(st.session_blocked && st.revert_pending && st.confirmed_mv == 0 && dec.want_fast_poll);

    /* 8. Detach clears session block and pending state. */
    in.external = false;
    charger_hv_stage3a_decide(&st, &in, &dec);
    assert(dec.action == CHARGER_HV_ACT_NONE && !st.session_blocked && !st.revert_pending && st.requested_mv == 0);

    /* 9. 5 s confirmation timeout reverts to 5000 mV and blocks session. */
    in.external = true;
    in.vbus_mv = 5050;
    in.now_ms = 20000;
    charger_fixed_9v_evaluate(XM_PD, pdos, 2, true, 2500, false, true, false, 5050, true, &in.eval9v);
    st.requested_mv = 9000;
    st.req_ms = 20000;
    in.now_ms = 25000;
    charger_hv_stage3a_decide(&st, &in, &dec);
    assert(dec.action == CHARGER_HV_ACT_REVERT_5V && dec.reason == CHARGER_HV_REASON_TIMEOUT && st.session_blocked);

    /* 10. Live MCA wire orchestration through pmic_glink_hv_step() & fallback on gauge loss. */
    g_hv_writes = 0; g_hv_last_mv = 0; g_hv_tx_result = 0;
    annibale_pmic_glink_set_tx(mock_hv_tx);
    pmic_glink_state.diag_adc5_active = true;
    pmic_glink_state.diag_ab_active = false;
    pmic_glink_state.diag_ab_hv_allowed = true;
    pmic_glink_state.applied_set = true;
    pmic_glink_state.applied_gen = pmic_glink_state.glink_gen;
    pmic_glink_state.applied = (struct charge_limits){ .enable = true, .icl_ma = 1200, .ichg_ma = 3000, .fv_mv = 4480, .iterm_ma = 374 };

    struct mca_pdo_table tbl;
    memset(&tbl, 0, sizeof(tbl));
    tbl.slots[0] = (struct mca_pdo){ 5000, 5000, 3000, true, false };
    tbl.slots[1] = (struct mca_pdo){ 9000, 9000, 1200, true, false }; /* 1.2 A 9 V PDO caps ICL to 1200 mA */
    tbl.valid_count = 2;

    /* Default chg_hv_enabled=false emits zero 0x21018 writes. */
    chg_hv_enabled = false;
    uint32_t pre_cap = 0;
    assert(!pmic_glink_hv_precheck_icl_cap(2500, XM_PD, &tbl, 0, false, false, true, 5050000, &pre_cap));
    assert(!pmic_glink_hv_step(true, false, 2500, true, XM_PD, &tbl, true, 5050000, true, false, 0));
    assert(g_hv_writes == 0);

    /* Opt-in chg_hv_enabled=true caps ICL to 1200 mA and sends 9000 mV over 0x21018. */
    chg_hv_enabled = true;
    assert(pmic_glink_hv_precheck_icl_cap(2500, XM_PD, &tbl, 0, false, false, true, 5050000, &pre_cap));
    assert(pre_cap == 1200);
    fake_now = 30000ULL * NSEC_PER_MSEC;
    assert(pmic_glink_hv_step(true, false, 2500, true, XM_PD, &tbl, true, 5050000, true, false, 0));
    assert(g_hv_writes == 1 && g_hv_last_mv == 9000 && pmic_glink_state.hv.requested_mv == 9000);
    assert(pmic_glink_state.hv_req_ok == 1);

    /* VBUS rises to 9010 mV -> confirmed 9000 mV; charger_state sysctl reports hv line. */
    fake_now += NSEC_PER_SEC;
    assert(!pmic_glink_hv_step(true, false, 2500, true, XM_PD, &tbl, true, 9010000, true, false, 0));
    assert(pmic_glink_state.hv.confirmed_mv == 9000 && g_hv_writes == 1);
    struct sysctl_req sreq;
    memset(&sreq, 0, sizeof(sreq));
    assert(charger_state_sysctl(NULL, NULL, 0, &sreq) == 0);
    assert(strstr(sreq.text, "hv en=1 req=9000 conf=9000 rev=0 blk=0") != NULL);

    /* Gauge failure fallback immediately sends 5000 mV over 0x21018. */
    pmic_glink_hv_fallback_if_active();
    assert(g_hv_writes == 2 && g_hv_last_mv == 5000 && pmic_glink_state.hv.requested_mv == 5000);
    assert(pmic_glink_state.hv.confirmed_mv == 0 && !pmic_glink_state.hv.revert_pending);

    /* DSP error on 9000 mV request latches session_blocked so it never spams. */
    g_hv_tx_result = 0x100u;
    fake_now += NSEC_PER_SEC;
    assert(pmic_glink_hv_step(true, false, 2500, true, XM_PD, &tbl, true, 5050000, true, false, 0));
    assert(g_hv_writes == 3 && pmic_glink_state.hv.session_blocked && pmic_glink_state.hv_req_err == 1);
    assert(!pmic_glink_hv_step(true, false, 2500, true, XM_PD, &tbl, true, 5050000, true, false, 0));
    assert(g_hv_writes == 3);

    chg_hv_enabled = false;
    g_hv_tx_result = 0;
}

int main(void) {
    test_jeita_and_ovp();
    test_hvdcp_5v_and_9v();
    test_thermal_table();
    test_connector_antiburn();
    test_pdo_and_encoders();
    test_mca_transactions_and_faults();
    test_otg_boost_and_usbc_observer();
    test_cp_safety_guards();
    test_power_hud_getter();
    test_stage3a_hv_fixed_9v();
    printf("annibale charger policy & MCA safety suite: all 10 groups passed\n");
    return 0;
}
"""

with tempfile.TemporaryDirectory(prefix="annibale-charger-policy-") as directory:
    base = Path(directory)
    fixture, binary = base / "policy.c", base / "policy"
    fixture.write_text(FIXTURE)
    subprocess.run([os.environ.get("CC", "clang"), "-std=c11", "-Wall", "-Wextra", "-Werror",
                    "-fsanitize=address,undefined", "-I", str(SOURCE), str(fixture), "-o", str(binary)],
                   check=True)
    subprocess.run([str(binary)], check=True)
