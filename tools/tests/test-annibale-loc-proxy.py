#!/usr/bin/env python3
"""Host tests for annibale_modem_loc_proxy.inc: 0x0086 epoch conversion, 0x2e, 64-bit signal_mask, and control state machine."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
ANNIBALE = ROOT / "xnu/files/bsd/dev/annibale"

SOURCE = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "annibale_bb_pds.h"

#define NSEC_PER_SEC 1000000000ULL
#define QMI_LOC_REG_EVENTS 0x0021u
#define SLOT_LOC 5u

struct lck_mtx_t { int held; };
static struct lck_mtx_t modem_lock;
static void lck_mtx_lock(struct lck_mtx_t *l) { assert(!l->held); l->held = 1; }
static void lck_mtx_unlock(struct lck_mtx_t *l) { assert(l->held); l->held = 0; }

static uint64_t fake_now_ns = 1000000000ULL;
static uint64_t mach_absolute_time(void) { return fake_now_ns; }
static void clock_interval_to_deadline(uint32_t interval, uint32_t scale, uint64_t *result) {
    *result = fake_now_ns + (uint64_t)interval * (uint64_t)scale;
}

static struct {
    bool online;
} qmi_slots[8];
static bool loc_rev_done, loc_reg_sent, loc_reg_ok, loc_min_retried;

static struct {
    uint32_t gnss_seq, gnss_meas, gnss_signal, gnss_used;
    uint16_t gnss_cn0_max, gnss_cn0_top4;
} modem_loc_diag;

static const uint8_t *annibale_qmi_find_tlv(const uint8_t *tlvs, uint16_t tlen, uint8_t type, uint16_t *out_len) {
    uint16_t off = 0;
    while (off + 3u <= tlen) {
        uint16_t len = (uint16_t)(tlvs[off + 1] | (uint16_t)tlvs[off + 2] << 8);
        if (len > tlen - off - 3u) {
            return NULL;
        }
        if (tlvs[off] == type) {
            if (out_len) *out_len = len;
            return tlvs + off + 3u;
        }
        off = (uint16_t)(off + 3u + len);
    }
    return NULL;
}

static bool svc_qmi_read_result(const uint8_t *tlvs, uint16_t tlen, uint16_t *result, uint16_t *error) {
    uint16_t len = 0;
    const uint8_t *v = annibale_qmi_find_tlv(tlvs, tlen, 0x02u, &len);
    if (!v || len != 4u) return false;
    *result = (uint16_t)(v[0] | (uint16_t)v[1] << 8);
    *error = (uint16_t)(v[2] | (uint16_t)v[3] << 8);
    return true;
}

struct sent_msg {
    uint16_t msg;
    uint16_t txn;
    uint8_t tlvs[64];
    uint16_t tlen;
};
static struct sent_msg sent_log[64];
static uint32_t sent_count;
static uint16_t next_txn_val = 1;
static int send_fail_err;

static int modem_qmi_send_ex(unsigned slot_idx, uint16_t msg_id, const void *tlvs, uint16_t tlv_len, uint16_t *sent_txn) {
    assert(slot_idx == SLOT_LOC);
    assert(modem_lock.held);
    if (send_fail_err != 0) {
        return send_fail_err;
    }
    uint16_t txn = next_txn_val++;
    if (next_txn_val == 0) next_txn_val = 1;
    assert(sent_count < 64u && tlv_len <= sizeof(sent_log[0].tlvs));
    sent_log[sent_count].msg = msg_id;
    sent_log[sent_count].txn = txn;
    sent_log[sent_count].tlen = tlv_len;
    if (tlv_len && tlvs) memcpy(sent_log[sent_count].tlvs, tlvs, tlv_len);
    sent_count++;
    if (sent_txn) *sent_txn = txn;
    return 0;
}

static int modem_qmi_send(unsigned slot_idx, uint16_t msg_id, const void *tlvs, uint16_t tlv_len) {
    return modem_qmi_send_ex(slot_idx, msg_id, tlvs, tlv_len, NULL);
}

static void modem_loc_handle_rx(uint8_t f, uint16_t t, uint16_t m, const uint8_t *tl, uint16_t l,
    bool *a, bool *b, bool *c) {
    (void)f; (void)t; (void)m; (void)tl; (void)l; (void)a; (void)b; (void)c;
}

struct pub_meas {
    uint8_t system, seq, total;
    uint32_t signal_type, clock_ms, count;
    struct bb_pds_measurement meas[16];
};
static struct pub_meas pub_log[32];
static uint32_t pub_count;

void annibale_bb_pds_publish(const struct bb_pds_fix *fix) {
    (void)fix;
    assert(!modem_lock.held);
}

void annibale_bb_pds_publish_measurements(uint8_t system, uint32_t signal_type, uint32_t clock_ms,
    const struct bb_pds_measurement *measurements, uint32_t count, uint8_t seq, uint8_t total) {
    assert(!modem_lock.held);
    assert(pub_count < 32u && count <= 16u);
    pub_log[pub_count].system = system;
    pub_log[pub_count].signal_type = signal_type;
    pub_log[pub_count].clock_ms = clock_ms;
    pub_log[pub_count].count = count;
    pub_log[pub_count].seq = seq;
    pub_log[pub_count].total = total;
    memcpy(pub_log[pub_count].meas, measurements, count * sizeof(measurements[0]));
    pub_count++;
}

#include "annibale_modem_loc_proxy.inc"

static uint16_t put_tlv(uint8_t *buf, uint16_t off, uint8_t tag, const void *val, uint16_t len) {
    buf[off] = tag;
    buf[off + 1] = (uint8_t)len;
    buf[off + 2] = (uint8_t)(len >> 8);
    if (len && val) memcpy(buf + off + 3u, val, len);
    return (uint16_t)(off + 3u + len);
}

static void wr32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}

static void wr64(uint8_t *p, uint64_t v) {
    wr32(p, (uint32_t)v);
    wr32(p + 4, (uint32_t)(v >> 32));
}

static void fill_meas_rec(uint8_t *r, uint16_t svid, uint16_t cn0, uint32_t time_ms) {
    memset(r, 0, 90);
    r[0] = (uint8_t)svid; r[1] = (uint8_t)(svid >> 8);
    r[9] = 1;
    wr32(r + 19u, 0x10u);
    r[27] = (uint8_t)cn0; r[28] = (uint8_t)(cn0 >> 8);
    wr32(r + 35u, time_ms);
    float dop = -5.0f, dunc = 0.5f;
    memcpy(r + 47u, &dop, 4);
    memcpy(r + 51u, &dunc, 4);
}

static uint16_t build_0x86(uint8_t *buf, uint8_t seq, uint8_t total, uint32_t loc_sys, uint64_t sig_mask,
    uint8_t n1b, uint16_t sv_base_1b, uint8_t n2e, uint16_t sv_base_2e, uint8_t sub_seq, uint8_t sub_total) {
    uint16_t off = 0;
    uint8_t b4[4], b8[8], recbuf[1 + 90 * 16];
    off = put_tlv(buf, off, 0x01u, &seq, 1);
    off = put_tlv(buf, off, 0x02u, &total, 1);
    wr32(b4, loc_sys);
    off = put_tlv(buf, off, 0x03u, b4, 4);
    wr64(b8, sig_mask);
    off = put_tlv(buf, off, 0x1eu, b8, 8);
    if (sub_seq != 0) {
        off = put_tlv(buf, off, 0x36u, &sub_seq, 1);
        off = put_tlv(buf, off, 0x37u, &sub_total, 1);
    }
    if (n1b > 0) {
        recbuf[0] = n1b;
        for (uint8_t i = 0; i < n1b; i++) {
            fill_meas_rec(recbuf + 1u + 90u * i, (uint16_t)(sv_base_1b + i), (uint16_t)(300u + i), 123456u);
        }
        off = put_tlv(buf, off, 0x1bu, recbuf, (uint16_t)(1u + 90u * n1b));
    }
    if (n2e > 0) {
        recbuf[0] = n2e;
        for (uint8_t i = 0; i < n2e; i++) {
            fill_meas_rec(recbuf + 1u + 90u * i, (uint16_t)(sv_base_2e + i), (uint16_t)(400u + i), 123456u);
        }
        off = put_tlv(buf, off, 0x2eu, recbuf, (uint16_t)(1u + 90u * n2e));
    }
    return off;
}

static void reply_loc(uint16_t msg, uint16_t txn, uint16_t result, uint16_t err) {
    uint8_t tlvs[7];
    uint8_t res[4] = { (uint8_t)result, (uint8_t)(result >> 8), (uint8_t)err, (uint8_t)(err >> 8) };
    uint16_t tlen = put_tlv(tlvs, 0, 0x02u, res, 4);
    lck_mtx_lock(&modem_lock);
    annibale_pds_loc_rx(0x02u, txn, msg, tlvs, tlen);
    lck_mtx_unlock(&modem_lock);
}

static void rx_meas(const uint8_t *tlvs, uint16_t tlen) {
    lck_mtx_lock(&modem_lock);
    annibale_pds_loc_rx(0x04u, 0, PDS_LOC_GNSS_MEAS, tlvs, tlen);
    lck_mtx_unlock(&modem_lock);
}

static void reset_env(void) {
    lck_mtx_lock(&modem_lock);
    loc_reg_ok = false;
    qmi_slots[SLOT_LOC].online = false;
    pds_want_active = 0;
    pds_want_interval_ms = 1000u;
    lck_mtx_unlock(&modem_lock);
    annibale_pds_worker_step();
    sent_count = 0;
    pub_count = 0;
    pds_meas_events = pds_meas_bad = pds_meas_unsupported = 0;
    send_fail_err = 0;
    fake_now_ns = 1000000000ULL;
    lck_mtx_lock(&modem_lock);
    qmi_slots[SLOT_LOC].online = true;
    loc_reg_ok = true;
    lck_mtx_unlock(&modem_lock);
}

static void test_meas_conversion_and_epoch(void) {
    uint8_t pkt[2500];
    uint16_t len;

    reset_env();

    /* 1. Single-packet epoch with 16 SVs in 0x1b + 8 SVs in 0x2e (24 SVs) -> split 1/2 (16) + 2/2 (8). */
    len = build_0x86(pkt, 1, 1, 1u, 0x1ULL, 16, 1, 8, 17, 0, 0);
    rx_meas(pkt, len);
    annibale_pds_worker_step();
    assert(pub_count == 2);
    assert(pub_log[0].system == 1 && pub_log[0].signal_type == 1 && pub_log[0].count == 16 &&
           pub_log[0].seq == 1 && pub_log[0].total == 2 && pub_log[0].meas[15].svid == 16);
    assert(pub_log[1].system == 1 && pub_log[1].signal_type == 1 && pub_log[1].count == 8 &&
           pub_log[1].seq == 2 && pub_log[1].total == 2 &&
           pub_log[1].meas[0].svid == 17 && pub_log[1].meas[7].svid == 24 && pub_log[1].meas[7].cn0 == 407);

    /* 2. 64-bit signal_mask truncation check: upper bits set must NOT match 0x1ULL. */
    pub_count = 0;
    uint32_t unsup_before = pds_meas_unsupported;
    len = build_0x86(pkt, 1, 1, 1u, 0x0000000100000001ULL, 2, 1, 0, 0, 0, 0);
    rx_meas(pkt, len);
    annibale_pds_worker_step();
    assert(pub_count == 0 && pds_meas_unsupported == unsup_before + 1u);

    /* 3. Multi-constellation same-epoch forwarding + unsupported middle packet + while ring drain. */
    pub_count = 0;
    rx_meas(pkt, build_0x86(pkt, 1, 3, 1u, 0x1ULL, 16, 1, 2, 17, 0, 0));     /* GPS L1: 18 SVs -> 2 chunks */
    rx_meas(pkt, build_0x86(pkt, 2, 3, 1u, 0x8ULL, 3, 1, 0, 0, 0, 0));      /* GPS L5: unsupported -> 0 chunks */
    rx_meas(pkt, build_0x86(pkt, 3, 3, 6u, 0x200ULL, 5, 201, 0, 0, 0, 0));  /* BDS B1i: 5 SVs -> 1 chunk */
    /* Queue a second 1-packet epoch before worker step to verify while() drains all chunks in one step. */
    rx_meas(pkt, build_0x86(pkt, 1, 1, 6u, 0x200ULL, 0, 0, 3, 220, 0, 0));  /* 0x2e only (no 0x1b) */
    annibale_pds_worker_step();
    assert(pub_count == 4);
    assert(pub_log[0].system == 1 && pub_log[0].seq == 1 && pub_log[0].total == 3 && pub_log[0].count == 16);
    assert(pub_log[1].system == 1 && pub_log[1].seq == 2 && pub_log[1].total == 3 && pub_log[1].count == 2);
    assert(pub_log[2].system == 4 && pub_log[2].seq == 3 && pub_log[2].total == 3 && pub_log[2].count == 5 && pub_log[2].meas[0].svid == 201);
    assert(pub_log[3].system == 4 && pub_log[3].seq == 1 && pub_log[3].total == 1 && pub_log[3].count == 3 && pub_log[3].meas[0].svid == 220);

    /* 4. Sub-seq 0x36/0x37 merging on same primary seq, plus incomplete epoch discard. */
    pub_count = 0;
    rx_meas(pkt, build_0x86(pkt, 1, 2, 1u, 0x1ULL, 4, 1, 0, 0, 0, 0));
    /* Interrupted by new epoch seq=1/1 before seq=2/2 arrived -> incomplete epoch discarded. */
    rx_meas(pkt, build_0x86(pkt, 1, 1, 1u, 0x1ULL, 2, 10, 0, 0, 1, 2));
    rx_meas(pkt, build_0x86(pkt, 1, 1, 6u, 0x200ULL, 2, 210, 0, 0, 2, 2));
    annibale_pds_worker_step();
    assert(pub_count == 2);
    assert(pub_log[0].system == 1 && pub_log[0].seq == 1 && pub_log[0].total == 2 && pub_log[0].meas[0].svid == 10);
    assert(pub_log[1].system == 4 && pub_log[1].seq == 2 && pub_log[1].total == 2 && pub_log[1].meas[0].svid == 210);
}

static void test_control_state_machine(void) {
    reset_env();

    /* 1. Mutual exclusion: SET_MEAS in flight blocks SET_MODE even when pds_want_active == 1. */
    annibale_pds_set_wanted(1, 5000u);
    annibale_pds_worker_step();
    assert(sent_count == 1 && sent_log[0].msg == PDS_LOC_SET_MEAS);
    annibale_pds_worker_step();
    assert(sent_count == 1); /* Still waiting for SET_MEAS reply; SET_MODE must not be sent concurrently. */

    /* 2. SET_MEAS non-zero error sets cooldown and does NOT block SET_MODE/START. */
    reply_loc(PDS_LOC_SET_MEAS, sent_log[0].txn, 1u, 48u);
    fake_now_ns += 25000000ULL; /* +25ms */
    annibale_pds_worker_step();
    assert(sent_count == 2 && sent_log[1].msg == PDS_LOC_SET_MODE);
    annibale_pds_worker_step();
    assert(sent_count == 2); /* SET_MODE in flight -> mutually exclusive. */

    reply_loc(PDS_LOC_SET_MODE, sent_log[1].txn, 0u, 0u);
    annibale_pds_worker_step();
    assert(sent_count == 3 && sent_log[2].msg == PDS_LOC_START);
    uint32_t interval_sent = (uint32_t)sent_log[2].tlvs[21] | ((uint32_t)sent_log[2].tlvs[22] << 8) |
        ((uint32_t)sent_log[2].tlvs[23] << 16) | ((uint32_t)sent_log[2].tlvs[24] << 24);
    assert(interval_sent == 5000u);

    /* Confirm START failure triggers backoff (1s first, 2s second), and repeated same set_wanted preserves backoff. */
    reply_loc(PDS_LOC_START, sent_log[2].txn, 1u, 3u);
    fake_now_ns += 25000000ULL; /* +25ms */
    annibale_pds_set_wanted(1, 5000u); /* Same desired state -> must NOT clear backoff */
    annibale_pds_worker_step();
    assert(sent_count == 3);
    fake_now_ns += 900000000ULL; /* total +925ms < 1s */
    annibale_pds_worker_step();
    assert(sent_count == 3);
    fake_now_ns += 200000000ULL; /* >= 1s -> SET_MEAS retry now eligible (takes priority when both ready) */
    annibale_pds_worker_step();
    assert(sent_count == 4 && sent_log[3].msg == PDS_LOC_SET_MEAS);
    reply_loc(PDS_LOC_SET_MEAS, sent_log[3].txn, 0u, 0u);
    annibale_pds_worker_step();
    assert(sent_count == 5 && sent_log[4].msg == PDS_LOC_START);
    reply_loc(PDS_LOC_START, sent_log[4].txn, 0u, 0u);

    /* 3. Interval renegotiation: faster client (1000ms) joins, then leaves back to 5000ms. */
    annibale_pds_worker_step();
    assert(sent_count == 5); /* Steady state */
    annibale_pds_set_wanted(1, 1000u);
    annibale_pds_worker_step();
    assert(sent_count == 6 && sent_log[5].msg == PDS_LOC_START);
    interval_sent = (uint32_t)sent_log[5].tlvs[21] | ((uint32_t)sent_log[5].tlvs[22] << 8) |
        ((uint32_t)sent_log[5].tlvs[23] << 16) | ((uint32_t)sent_log[5].tlvs[24] << 24);
    assert(interval_sent == 1000u);
    reply_loc(PDS_LOC_START, sent_log[5].txn, 0u, 0u);

    annibale_pds_set_wanted(1, 5000u);
    annibale_pds_worker_step();
    assert(sent_count == 7 && sent_log[6].msg == PDS_LOC_START);
    interval_sent = (uint32_t)sent_log[6].tlvs[21] | ((uint32_t)sent_log[6].tlvs[22] << 8) |
        ((uint32_t)sent_log[6].tlvs[23] << 16) | ((uint32_t)sent_log[6].tlvs[24] << 24);
    assert(interval_sent == 5000u);
    reply_loc(PDS_LOC_START, sent_log[6].txn, 0u, 0u);

    /* 4. Stop clears active session and ignores stale errors once stopped. */
    annibale_pds_set_wanted(0, 1000u);
    annibale_pds_worker_step();
    assert(sent_count == 8 && sent_log[7].msg == PDS_LOC_STOP);
    reply_loc(PDS_LOC_STOP, sent_log[7].txn, 0u, 0u);
    annibale_pds_worker_step();
    assert(sent_count == 8);
}

int main(void) {
    test_meas_conversion_and_epoch();
    test_control_state_machine();
    puts("LOC proxy conversion & state machine: PASS");
    return 0;
}
'''


def main():
    with tempfile.TemporaryDirectory() as tmp:
        src = Path(tmp) / "loc_proxy.c"
        exe = Path(tmp) / "loc_proxy"
        src.write_text(SOURCE)
        subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
                        "-fsanitize=address,undefined", "-I", str(ANNIBALE), str(src), "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    main()
