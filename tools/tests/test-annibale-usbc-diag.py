#!/usr/bin/env python3
"""Host ASan/UBSan tests for GH #31 OTG 5 V boost guard, passive UCSI/Altmode observer, and SE3 read-only sysctl."""
import os
from pathlib import Path
import subprocess
import tempfile

SOURCE = Path(__file__).resolve().parents[2] / "xnu/files/bsd/dev/annibale"

FIXTURE = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#ifndef __unused
#define __unused __attribute__((unused))
#endif

#include "annibale_usbc_diag.h"
#include "annibale_usbc_switch.h"

static void put_le16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)((v >> 8) & 0xffu);
}

static void put_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)((v >> 8) & 0xffu);
    p[2] = (uint8_t)((v >> 16) & 0xffu);
    p[3] = (uint8_t)((v >> 24) & 0xffu);
}

static void test_otg_source_state_machine(void) {
    struct annibale_otg_source_state st;
    memset(&st, 0, sizeof(st));

    /* Clean default: not sourcing, does not poll on unplugged or real charger. */
    assert(!annibale_otg_is_sourcing(&st, false, 0, 0, false, 0, 0));
    assert(!annibale_otg_should_poll(&st, false, false, 0, false, -1));
    assert(!annibale_otg_should_poll(&st, true, true, 1, true, 3)); /* SDP charging */
    assert(!annibale_otg_should_poll(&st, true, true, 10, true, 3)); /* PD charging */

    /* Boot-with-headset-attached signature: VBUS > 4 V + XM_UNKNOWN + CHGR_DISABLE -> must poll. */
    assert(annibale_otg_should_poll(&st, true, true, 0, true, 7));
    assert(annibale_otg_should_poll(&st, true, false, 0, true, 7));
    assert(!annibale_otg_should_poll(&st, true, true, 0, true, 0)); /* CHGR_INHIBIT, not DISABLE */

    /* Direct DSP 0x200d or 0x200e readback=1 authorizes sourcing even without notification. */
    assert(annibale_otg_is_sourcing(&st, true, 1000, 1, false, 0, 0));
    assert(annibale_otg_is_sourcing(&st, false, 0, 0, true, 1000, 1));

    /* Full MCA_NOTIFY_ENABLE_BOOST(1) enables sourcing; stale older 0x200d=0 must NOT clear it. */
    annibale_otg_on_notify(&st, ANNIBALE_OTG_NOTIFY_BOOST, true, 1, 2000);
    assert(st.notify_enable_boost && st.notify_boost_count == 1 && st.notify_boost_at == 2000);
    assert(annibale_otg_should_poll(&st, false, false, 0, false, -1));
    assert(annibale_otg_is_sourcing(&st, true, 1500, 0, true, 1500, 0)); /* stale pre-notify read */

    /* Trailing short 16 B notice must NOT clear active OTG boost. */
    annibale_otg_on_notify(&st, ANNIBALE_OTG_NOTIFY_BOOST, false, 0, 2100);
    assert(st.notify_enable_boost && st.short_otg_notices == 1);

    /* Unrelated notification IDs are ignored. */
    annibale_otg_on_notify(&st, 0, true, 0, 2200);
    annibale_otg_on_notify(&st, 6, true, 1, 2200);
    assert(st.notify_enable_boost && st.notify_boost_count == 1 && st.notify_cp_count == 0);

    /* Fresh post-notify readback 0x200d=0 && 0x200e=0 clears stale notify; gate=1 keeps sourcing. */
    assert(annibale_otg_is_sourcing(&st, true, 2500, 0, true, 2500, 1));
    assert(!annibale_otg_is_sourcing(&st, true, 2500, 0, true, 2500, 0));

    /* MCA_NOTIFY_OTG_CP_CONFIG(1/0) and explicit boost=0 update cleanly. */
    annibale_otg_on_notify(&st, ANNIBALE_OTG_NOTIFY_CP_CFG, true, 1, 3000);
    assert(st.notify_otg_cp_cfg && st.notify_cp_count == 1);
    annibale_otg_on_notify(&st, ANNIBALE_OTG_NOTIFY_BOOST, true, 0, 3100);
    assert(!st.notify_enable_boost && st.notify_boost_count == 2);
    assert(!annibale_otg_is_sourcing(&st, false, 0, 0, false, 0, 0));
}

static void make_ucsi_read_rsp(uint8_t out[64], uint32_t ret_code, uint32_t cci,
    uint16_t change, uint16_t flags) {
    memset(out, 0, 64);
    put_le32(out + 0, ANNIBALE_GLINK_OWNER_UCSI);
    put_le32(out + 4, 1u);
    put_le32(out + 8, ANNIBALE_UCSI_OP_READ);
    put_le16(out + 12, 0x0120u); /* UCSI v1.2 */
    put_le32(out + 16, cci);
    put_le16(out + 28, change);
    put_le16(out + 30, flags);
    put_le32(out + 60, ret_code);
}

static void test_passive_ucsi_and_altmode_observer(void) {
    struct annibale_usbc_glink_obs obs;
    memset(&obs, 0, sizeof(obs));

    /* NULL / short packets safely ignored. */
    annibale_usbc_glink_observe(NULL, NULL, 0);
    uint8_t tiny[8] = { 0 };
    annibale_usbc_glink_observe(&obs, tiny, sizeof(tiny));
    assert(obs.ucsi_rx_count == 0 && obs.altmode_rx_count == 0 && obs.other_rx_count == 0);

    /* UCSI NOTIFY (24 B). */
    uint8_t notify[24] = { 0 };
    put_le32(notify + 0, ANNIBALE_GLINK_OWNER_UCSI);
    put_le32(notify + 4, 2u);
    put_le32(notify + 8, ANNIBALE_UCSI_OP_NOTIFY);
    put_le32(notify + 12, 0x00000001u);
    put_le32(notify + 16, 0x00000002u);
    annibale_usbc_glink_observe(&obs, notify, sizeof(notify));
    assert(obs.ucsi_rx_count == 1 && obs.ucsi_notify_count == 1 &&
           obs.ucsi_last_notify == 1u && obs.ucsi_last_receiver == 2u && !obs.ucsi_conn_valid);

    /* UCSI WRITE response (16 B). */
    uint8_t wr[16] = { 0 };
    put_le32(wr + 0, ANNIBALE_GLINK_OWNER_UCSI);
    put_le32(wr + 4, 1u);
    put_le32(wr + 8, ANNIBALE_UCSI_OP_WRITE);
    put_le32(wr + 12, 0u);
    annibale_usbc_glink_observe(&obs, wr, sizeof(wr));
    assert(obs.ucsi_write_rsp_count == 1 && obs.ucsi_last_ret == 0u);

    /* Malformed UCSI packet length counted in ucsi_bad_count. */
    uint8_t bad_ucsi[20] = { 0 };
    put_le32(bad_ucsi + 0, ANNIBALE_GLINK_OWNER_UCSI);
    put_le32(bad_ucsi + 8, ANNIBALE_UCSI_OP_READ);
    annibale_usbc_glink_observe(&obs, bad_ucsi, sizeof(bad_ucsi));
    assert(obs.ucsi_bad_count == 1);

    /* GET_CAPABILITY (len=16) must NOT overwrite connector status. */
    uint8_t rsp[64];
    make_ucsi_read_rsp(rsp, 0u, ANNIBALE_UCSI_CCI_COMPLETE | (16u << 8), 0x4000u, 0xffffu);
    annibale_usbc_glink_observe(&obs, rsp, sizeof(rsp));
    assert(obs.ucsi_read_count == 1 && !obs.ucsi_conn_valid && obs.ucsi_version == 0x0120u);

    /* GET_CONNECTOR_STATUS (len=9): digital UAC headset (UFP = 2, pwr_src = 1, usb = 1). */
    uint16_t ufp_flags = (uint16_t)(ANNIBALE_UCSI_FLAGS_CONNECTED | ANNIBALE_UCSI_FLAGS_PWR_SRC |
        ANNIBALE_UCSI_FLAGS_PARTNER_USB | (2u << ANNIBALE_UCSI_PTYPE_SHIFT));
    make_ucsi_read_rsp(rsp, 0u, ANNIBALE_UCSI_CCI_COMPLETE | (9u << 8), 0x4000u, ufp_flags);
    annibale_usbc_glink_observe(&obs, rsp, sizeof(rsp));
    assert(obs.ucsi_conn_valid && obs.ucsi_connected && obs.ucsi_power_source && obs.ucsi_usb_partner);
    assert(obs.ucsi_partner_type == 2u && obs.ucsi_headset_kind == ANNIBALE_USBC_HS_DIGITAL_UAC);

    /* GET_CONNECTOR_STATUS (len=9): passive analog AudioAccessory (6). */
    uint16_t acc_flags = (uint16_t)(ANNIBALE_UCSI_FLAGS_CONNECTED | (6u << ANNIBALE_UCSI_PTYPE_SHIFT));
    make_ucsi_read_rsp(rsp, 0u, ANNIBALE_UCSI_CCI_COMPLETE | (9u << 8), 0x4000u, acc_flags);
    annibale_usbc_glink_observe(&obs, rsp, sizeof(rsp));
    assert(obs.ucsi_connected && !obs.ucsi_power_source &&
           obs.ucsi_partner_type == 6u && obs.ucsi_headset_kind == ANNIBALE_USBC_HS_ANALOG_ACC);

    /* GET_CONNECTOR_STATUS (len=9): DFP host (1) -> HOST_CHARGER. */
    uint16_t dfp_flags = (uint16_t)(ANNIBALE_UCSI_FLAGS_CONNECTED | ANNIBALE_UCSI_FLAGS_PARTNER_USB |
        (1u << ANNIBALE_UCSI_PTYPE_SHIFT));
    make_ucsi_read_rsp(rsp, 0u, ANNIBALE_UCSI_CCI_COMPLETE | (9u << 8), 0x4000u, dfp_flags);
    annibale_usbc_glink_observe(&obs, rsp, sizeof(rsp));
    assert(obs.ucsi_partner_type == 1u && obs.ucsi_headset_kind == ANNIBALE_USBC_HS_HOST_CHARGER);

    /* Error READ response (ret_code != 0 or CCI_ERROR) preserves prior valid connector status. */
    make_ucsi_read_rsp(rsp, 5u, ANNIBALE_UCSI_CCI_COMPLETE | (9u << 8), 0, 0);
    annibale_usbc_glink_observe(&obs, rsp, sizeof(rsp));
    assert(obs.ucsi_last_ret == 5u && obs.ucsi_connected && obs.ucsi_partner_type == 1u);
    make_ucsi_read_rsp(rsp, 0u, ANNIBALE_UCSI_CCI_COMPLETE | ANNIBALE_UCSI_CCI_ERROR | (9u << 8), 0, 0);
    annibale_usbc_glink_observe(&obs, rsp, sizeof(rsp));
    assert(obs.ucsi_connected && obs.ucsi_partner_type == 1u);

    /* Altmode owner 32782 and unknown owner 32777. */
    uint8_t alt[24] = { 0 };
    put_le32(alt + 0, ANNIBALE_GLINK_OWNER_ALTMODE);
    put_le32(alt + 4, 2u);
    put_le32(alt + 8, 0x10u);
    put_le32(alt + 12, 1u);
    put_le32(alt + 16, 0xff01u);
    put_le32(alt + 20, 0x0045u);
    annibale_usbc_glink_observe(&obs, alt, sizeof(alt));
    assert(obs.altmode_rx_count == 1 && obs.altmode_last_op == 0x10u &&
           obs.altmode_last_w4 == 0xff01u && obs.altmode_last_w5 == 0x0045u);

    uint8_t other[16] = { 0 };
    put_le32(other + 0, 32777u);
    annibale_usbc_glink_observe(&obs, other, sizeof(other));
    assert(obs.other_rx_count == 1 && obs.other_last_owner == 32777u);

    /* Cross-check headset classifier parity with annibale_usbc_switch.h. */
    for (unsigned p = 0; p <= 7u; p++) {
        assert(annibale_usbc_diag_classify(false, (uint8_t)p) ==
               annibale_usbc_classify_headset(false, (uint8_t)p));
        assert(annibale_usbc_diag_classify(true, (uint8_t)p) ==
               annibale_usbc_classify_headset(true, (uint8_t)p));
    }
}

/* ---- Sysctl harness testing annibale_usbc_switch_sysctl.inc (usbc_state & usbc_switch_probe) ---- */
#define KERNEL 1
#define LCK_GRP_DECLARE(g, n) int g __attribute__((unused))
#define LCK_MTX_DECLARE(m, g) int m
#define SYSCTL_DECL(...)
#define SYSCTL_PROC(...)
#define NSEC_PER_USEC 1000ULL
#define TLMM_PIN_PHYS(n) (0x0f100000UL + 0x1000UL * (unsigned long)(n))
typedef uintptr_t vm_offset_t;
typedef size_t vm_size_t;
struct sysctl_oid;
struct sysctl_req { char text[1024]; };
#define SYSCTL_OUT(r, p, n) (assert((n) <= sizeof((r)->text)), memcpy((r)->text, p, n), 0)
#define scnprintf snprintf

static void lck_mtx_lock(int *m) { assert((*m)++ == 0); }
static void lck_mtx_unlock(int *m) { assert((*m)-- == 1); }
static void delay_for_interval(unsigned v, unsigned long long u) { (void)v; (void)u; }
static uint64_t mach_absolute_time(void) { return 5000ULL; }

static int pmic_glink_lock;
struct mca_answer { int32_t value; uint32_t result; uint64_t at; uint32_t sent; uint32_t written; uint64_t written_at; uint32_t gen; bool valid; };
enum { MCA_OTG_BOOST_EN = 0, MCA_OTG_GATE_EN = 1 };
static struct {
    struct annibale_usbc_glink_obs usbc_obs;
    struct annibale_otg_source_state otg_state;
    struct mca_answer mca[2];
    uint32_t glink_gen;
    int (*tx_fn)(const void *data, uint32_t len);
} pmic_glink_state;
static bool fake_otg_sourcing;
static bool mca_otg_sourcing_locked(uint64_t now) { (void)now; return fake_otg_sourcing; }
static bool fake_is_annibale = true;
static bool annibale_platform_is_annibale(void) { return fake_is_annibale; }
static uint32_t fake_ucsi_cb_hits;
static uint32_t fake_ucsi_cb_last_len;
static void fake_ucsi_rx_cb(const void *data, uint32_t len) {
    (void)data;
    fake_ucsi_cb_hits++;
    fake_ucsi_cb_last_len = len;
}
static uint32_t fake_tx_calls;
static int fake_glink_tx(const void *data, uint32_t len) {
    (void)data; (void)len;
    /* Verify pmic_glink_lock is NOT held during TX so inline glink_poll_rx() cannot deadlock. */
    assert(pmic_glink_lock == 0);
    fake_tx_calls++;
    return 0;
}
static void fake_s8_status(char *buf, size_t cap) {
    snprintf(buf, cap, "s8 stage=1 ho=1 own=0 cls=1");
}

/* Minimal fake TLMM GPIO44/45 pages for sysctl probe verification. */
static uint32_t fake_tlmm_sda[4];
static uint32_t fake_tlmm_scl[4];

static vm_offset_t ml_io_map(vm_offset_t phys, vm_size_t sz) {
    (void)sz;
    if (phys == TLMM_PIN_PHYS(44)) return (vm_offset_t)(uintptr_t)fake_tlmm_sda;
    if (phys == TLMM_PIN_PHYS(45)) return (vm_offset_t)(uintptr_t)fake_tlmm_scl;
    return 0;
}

#include "annibale_usbc_switch_sysctl.inc"

static void test_usbc_sysctls(void) {
    struct sysctl_req req;

    /* 1. usbc_state_sysctl formats OTG + passive UCSI/Altmode counters cleanly. */
    memset(&pmic_glink_state, 0, sizeof(pmic_glink_state));
    fake_otg_sourcing = true;
    pmic_glink_state.otg_state.notify_enable_boost = true;
    pmic_glink_state.otg_state.notify_boost_count = 1u;
    pmic_glink_state.mca[MCA_OTG_BOOST_EN].valid = true;
    pmic_glink_state.mca[MCA_OTG_BOOST_EN].value = 1;
    pmic_glink_state.usbc_obs.ucsi_rx_count = 3u;
    pmic_glink_state.usbc_obs.ucsi_conn_valid = true;
    pmic_glink_state.usbc_obs.ucsi_connected = true;
    pmic_glink_state.usbc_obs.ucsi_partner_type = 2u;
    pmic_glink_state.usbc_obs.ucsi_headset_kind = ANNIBALE_USBC_HS_DIGITAL_UAC;
    memset(&req, 0, sizeof(req));
    assert(usbc_state_sysctl(NULL, NULL, 0, &req) == 0);
    assert(strstr(req.text, "otg src=1 notify=1 cp_cfg=0 boost=1 gate=-1") != NULL);
    assert(strstr(req.text, "ucsi_conn valid=1 conn=1") != NULL);
    assert(strstr(req.text, "ptype=2 hs=1") != NULL);

    /* 1b. S8 UCSI RX hook, lock-free TX bridge, and optional s8 status line. */
    uint32_t ggen = 99u;
    assert(!annibale_usbc_glink_ready(&ggen) && ggen == 0u);
    assert(annibale_usbc_glink_send("abc", 3u) == -1);
    pmic_glink_state.glink_gen = 7u;
    pmic_glink_state.tx_fn = fake_glink_tx;
    assert(annibale_usbc_glink_ready(&ggen) && ggen == 7u);
    assert(annibale_usbc_glink_send("abc", 3u) == 0 && fake_tx_calls == 1u);
    assert(annibale_usbc_glink_send(NULL, 3u) == -1 && annibale_usbc_glink_send("a", 513u) == -1);
    annibale_usbc_set_ucsi_rx(fake_ucsi_rx_cb);
    uint8_t ntfy[24] = { 0 };
    put_le32(ntfy + 0, ANNIBALE_GLINK_OWNER_UCSI);
    put_le32(ntfy + 4, 2u);
    put_le32(ntfy + 8, ANNIBALE_UCSI_OP_NOTIFY);
    annibale_usbc_glink_observe(&pmic_glink_state.usbc_obs, ntfy, sizeof(ntfy));
    assert(fake_ucsi_cb_hits == 1u && fake_ucsi_cb_last_len == 24u);
    annibale_usbc_set_ucsi_rx(NULL);
    annibale_usbc_set_s8_status_fn(fake_s8_status);
    memset(&req, 0, sizeof(req));
    assert(usbc_state_sysctl(NULL, NULL, 0, &req) == 0);
    assert(strstr(req.text, "s8 stage=1 ho=1 own=0 cls=1\n") != NULL);
    annibale_usbc_set_s8_status_fn(NULL);

    /* 2. usbc_switch_probe_sysctl returns unsupported on non-K90 platforms without touching TLMM. */
    fake_is_annibale = false;
    fake_tlmm_sda[0] = 0x12345678u; fake_tlmm_sda[1] = 0x00000003u;
    fake_tlmm_scl[0] = 0x87654321u; fake_tlmm_scl[1] = 0x00000003u;
    memset(&req, 0, sizeof(req));
    assert(usbc_switch_probe_sysctl(NULL, NULL, 0, &req) == 0);
    assert(strcmp(req.text, "unsupported\n") == 0);
    assert(fake_tlmm_sda[0] == 0x12345678u && fake_tlmm_scl[0] == 0x87654321u);

    /* 3. On K90 when bus is stuck low (or no slave ACKs), probe fails cleanly and restores CFG+IO bit-for-bit. */
    fake_is_annibale = true;
    fake_tlmm_sda[0] = 0x000008c7u; fake_tlmm_sda[1] = 0x00000002u; /* bit 11 set, SDA input low -> busy */
    fake_tlmm_scl[0] = 0x000008c7u; fake_tlmm_scl[1] = 0x00000000u; /* SCL input low -> busy */
    memset(&req, 0, sizeof(req));
    assert(usbc_switch_probe_sysctl(NULL, NULL, 0, &req) == 0);
    assert(strstr(req.text, "err=4 probed=0") != NULL);
    assert(strstr(req.text, "sda_cfg=0x000008c7 scl_cfg=0x000008c7") != NULL);
    assert(fake_tlmm_sda[0] == 0x000008c7u && fake_tlmm_sda[1] == 0x00000002u);
    assert(fake_tlmm_scl[0] == 0x000008c7u && fake_tlmm_scl[1] == 0x00000000u);

    /* 4. On K90 when lines are idle high (SDA=1, SCL=1) and slave NACKs (SDA stays 1), probe restores CFG+IO. */
    fake_tlmm_sda[0] = 0x000000c7u; fake_tlmm_sda[1] = 0x00000003u; /* bit 0=1 (idle high), bit 1=1 */
    fake_tlmm_scl[0] = 0x000000c7u; fake_tlmm_scl[1] = 0x00000001u; /* bit 0=1 (idle high), bit 1=0 */
    memset(&req, 0, sizeof(req));
    assert(usbc_switch_probe_sysctl(NULL, NULL, 0, &req) == 0);
    assert(strstr(req.text, "err=4 probed=0") != NULL);
    assert(fake_tlmm_sda[0] == 0x000000c7u && fake_tlmm_sda[1] == 0x00000002u);
    assert(fake_tlmm_scl[0] == 0x000000c7u && fake_tlmm_scl[1] == 0x00000000u);
}

int main(void) {
    test_otg_source_state_machine();
    test_passive_ucsi_and_altmode_observer();
    test_usbc_sysctls();
    printf("annibale_usbc_diag host suite: PASS\n");
    return 0;
}
"""

with tempfile.TemporaryDirectory(prefix="annibale-usbc-diag-") as td:
    base = Path(td)
    for lang, ext, std in [("c", "c", "-std=c11"), ("c++", "cpp", "-std=c++17")]:
        src = base / f"diag.{ext}"
        exe = base / f"diag_{lang.replace('+', 'p')}"
        src.write_text(FIXTURE)
        cc = os.environ.get("CC", "clang") if lang == "c" else os.environ.get("CXX", "clang++")
        subprocess.run([cc, std, "-Wall", "-Wextra", "-Werror", "-Wshadow",
                        "-fsanitize=address,undefined", "-I", str(SOURCE),
                        str(src), "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True)
