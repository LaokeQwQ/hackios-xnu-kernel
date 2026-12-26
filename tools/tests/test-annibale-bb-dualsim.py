#!/usr/bin/env python3
"""Host regression tests for Wave 4 dual-SIM baseband policy and shared-port isolation.

Exercises production annibale_bb_qmux.h, annibale_bb_activation.h, and extracted functions from
AnnibaleBasebandPolicy.inc under ASan + UBSan:
  1. UIM 0x0032 extended TLV 0x12 and 0x002f response TLV 0x10/0x13 absent-slot clearing
     (and ignoring TLV 0x11 card_status_validity + non-0x0020 UIM responses).
  2. SIM hot-swap without intervening ABSENT clears stale IMSI + pending EF_IMSI reads, while
     first-boot EF_IMSI arriving before EF_ICCID is preserved.
  3. Unsupported NAS subscription (>= BBQ_NAS_SUBS) isolation: never forwards queries onto SIM 1's
     shared port, never receives SIM 1 broadcast indications, and never pins mux[0] open.
"""
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DEV = ROOT / "xnu/files/bsd/dev/annibale"
IOKIT = ROOT / "xnu/files/iokit/Kernel"

policy = (IOKIT / "AnnibaleBasebandPolicy.inc").read_text()


def excerpt(text, start, end):
    begin = text.index(start)
    return text[begin:text.index(end, begin)]


SIM_POLICY = excerpt(policy, "static uint32_t\nbb_tlv(", "static bool\nbb_bsp(")
NAS_POLICY = excerpt(policy, "#define BB_MODE_DEFAULT", "/*\n * Requests the modem has not answered.")

HARNESS = r'''
#include <cassert>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "annibale_bb_qmux.h"
#include "annibale_bb_activation.h"

struct pushed_frame {
    uint32_t channel;
    std::vector<uint8_t> bytes;
};

static struct bbq_bridge bb_qmux;
static uint8_t bb_out[4096];
static std::vector<pushed_frame> pushed;
static std::vector<std::string> logs;

static void
IOLog(const char *fmt, ...)
{
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    logs.emplace_back(buf);
}

static void
annibale_modem_kick(void)
{
}

static void
bb_push(uint32_t channel, const uint8_t *data, uint32_t len, int modem_slot = -1, void *owner = nullptr)
{
    (void)modem_slot;
    (void)owner;
    pushed.push_back({ channel, std::vector<uint8_t>(data, data + len) });
}

__SIM_POLICY__
__NAS_POLICY__

static uint32_t
make_sdu(uint8_t *out, uint8_t type, uint16_t txn, uint16_t msg, const uint8_t *tlvs, uint32_t tlen)
{
    out[0] = type;
    bbq_wr16(out + 1, txn);
    bbq_wr16(out + 3, msg);
    bbq_wr16(out + 5, tlen);
    if (tlen) {
        memcpy(out + BBQ_SDU_HDR, tlvs, tlen);
    }
    return BBQ_SDU_HDR + tlen;
}

static uint32_t
make_read_req(uint8_t *out, uint16_t txn, uint8_t sess_type, uint16_t file_id)
{
    uint8_t tlvs[] = {
        0x01, 3, 0, sess_type, 1, 0,
        0x02, 5, 0, (uint8_t)file_id, (uint8_t)(file_id >> 8), 2, 0, 0x3f,
    };
    return make_sdu(out, BBQ_REQUEST, txn, BBA_UIM_READ_TRANSPARENT, tlvs, sizeof(tlvs));
}

static uint32_t
make_read_rsp(uint8_t *out, uint16_t txn, const uint8_t *ef, uint32_t ef_len)
{
    uint8_t tlvs[64];
    const uint8_t ok[] = { 0x02, 4, 0, 0, 0, 0, 0 };
    memcpy(tlvs, ok, sizeof(ok));
    tlvs[7] = 0x11;
    bbq_wr16(tlvs + 8, (uint16_t)(2u + ef_len));
    bbq_wr16(tlvs + 10, (uint16_t)ef_len);
    memcpy(tlvs + 12, ef, ef_len);
    return make_sdu(out, BBQ_RESPONSE, txn, BBA_UIM_READ_TRANSPARENT, tlvs, 12u + ef_len);
}

static uint32_t
frame_qmi_result_err(const pushed_frame &f)
{
    assert(f.bytes.size() >= BBQ_HDR + BBQ_SDU_HDR);
    const uint8_t *sdu = f.bytes.data() + BBQ_HDR;
    uint32_t vlen = 0;
    const uint8_t *v = bbq_tlv(sdu + BBQ_SDU_HDR, bbq_rd16(sdu + 5), 0x02u, &vlen);
    assert(v != nullptr && vlen == 4u);
    return bbq_rd16(v + 2);
}

static const uint8_t *
frame_tlv(const pushed_frame &f, uint8_t tag, uint32_t *len_out)
{
    const uint8_t *sdu = f.bytes.data() + BBQ_HDR;
    return bbq_tlv(sdu + BBQ_SDU_HDR, bbq_rd16(sdu + 5), tag, len_out);
}

static uint64_t
fake_server(void *ctx, uint32_t service, uint32_t *node, uint32_t *port)
{
    (void)ctx;
    *node = 0;
    *port = 40u + service;
    return 1u;
}

static void
test_sim_hotswap_and_absent(void)
{
    memset(&bb_act, 0, sizeof(bb_act));
    memset(bb_sim_reads, 0, sizeof(bb_sim_reads));
    bb_sim_next = 0;
    pushed.clear();

    bb_act.extended = true;
    bb_act.registered = true;
    bb_act.channel = 0;
    bb_act.cid = 1;

    struct bbq_result r = {};
    r.channel = 0;
    r.service = BBA_SVC_UIM;
    r.cid = 7;

    const uint8_t ef_iccid_a[10] = { 0x98, 0x10, 0x32, 0x54, 0x76, 0x98, 0x10, 0x32, 0x54, 0xf6 };
    const uint8_t ef_iccid_b[10] = { 0x98, 0x68, 0x00, 0x21, 0x43, 0x65, 0x87, 0x09, 0x21, 0xf3 };
    const uint8_t ef_imsi_a[9] = { 0x08, 0x09, 0x10, 0x10, 0x32, 0x54, 0x76, 0x98, 0xff };
    const uint8_t ef_imsi_b[9] = { 0x08, 0x49, 0x06, 0x10, 0x21, 0x43, 0x65, 0x87, 0xff };
    uint8_t sdu[128];

    /* 1. First boot: EF_IMSI finishes before EF_ICCID on slot 0 -> must preserve IMSI once ICCID lands. */
    r.len = make_read_req(sdu, 10, 0x00, BBA_EF_IMSI);
    bb_sim_request(0, r, sdu);
    uint32_t n = make_read_rsp(sdu, 10, ef_imsi_a, sizeof(ef_imsi_a));
    bb_sim_answer(r, sdu, n);
    assert(!bb_act.slot[0].iccid_known && bb_act.slot[0].imsi_known);

    r.len = make_read_req(sdu, 11, 0x00, BBA_EF_ICCID);
    bb_sim_request(0, r, sdu);
    n = make_read_rsp(sdu, 11, ef_iccid_a, sizeof(ef_iccid_a));
    bb_sim_answer(r, sdu, n);
    assert(bb_act.slot[0].iccid_known && bb_act.slot[0].imsi_known);
    uint32_t tlen = 0;
    assert(frame_tlv(pushed.back(), 0x42, &tlen) != nullptr && tlen == 10);
    assert(frame_tlv(pushed.back(), 0x43, &tlen) != nullptr && tlen == 8);

    /* 2. Unrelated UIM response sharing txn with a pending EF_IMSI read must not consume the read entry. */
    r.len = make_read_req(sdu, 12, 0x00, BBA_EF_IMSI);
    bb_sim_request(0, r, sdu);
    uint8_t ok_tlv[] = { 0x02, 4, 0, 0, 0, 0, 0 };
    n = make_sdu(sdu, BBQ_RESPONSE, 12, 0x0024u, ok_tlv, sizeof(ok_tlv));
    bb_sim_answer(r, sdu, n);
    bool still_pending = false;
    for (const auto &q : bb_sim_reads) {
        if (q.used && q.txn == 12 && q.file == BBA_EF_IMSI) {
            still_pending = true;
        }
    }
    assert(still_pending);

    /* 3. Hot-swap without intervening ABSENT: new EF_ICCID clears old IMSI and pending EF_IMSI reads. */
    r.len = make_read_req(sdu, 13, 0x00, BBA_EF_ICCID);
    bb_sim_request(0, r, sdu);
    n = make_read_rsp(sdu, 13, ef_iccid_b, sizeof(ef_iccid_b));
    bb_sim_answer(r, sdu, n);
    assert(bb_act.slot[0].iccid_known && !bb_act.slot[0].imsi_known);
    assert(frame_tlv(pushed.back(), 0x42, &tlen) != nullptr && tlen == 10);
    assert(frame_tlv(pushed.back(), 0x43, &tlen) == nullptr);
    /* Stale in-flight txn 12 from card A is now purged and ignored if it arrives late. */
    n = make_read_rsp(sdu, 12, ef_imsi_a, sizeof(ef_imsi_a));
    bb_sim_answer(r, sdu, n);
    assert(!bb_act.slot[0].imsi_known);
    /* New card B IMSI read succeeds cleanly. */
    r.len = make_read_req(sdu, 14, 0x00, BBA_EF_IMSI);
    bb_sim_request(0, r, sdu);
    n = make_read_rsp(sdu, 14, ef_imsi_b, sizeof(ef_imsi_b));
    bb_sim_answer(r, sdu, n);
    assert(bb_act.slot[0].iccid_known && bb_act.slot[0].imsi_known);

    /* 4. Populate slot 1, then test UIM 0x0032 extended TLV 0x12 and 0x002f response TLV 0x13 removal. */
    r.len = make_read_req(sdu, 20, 0x02, BBA_EF_ICCID);
    bb_sim_request(0, r, sdu);
    n = make_read_rsp(sdu, 20, ef_iccid_a, sizeof(ef_iccid_a));
    bb_sim_answer(r, sdu, n);
    assert(bb_act.slot[1].iccid_known);

    /* TLV 0x11 on 0x0032 is card_status_validity and must not clear slot 0 or slot 1. */
    uint8_t ind_validity[] = { 0x11, 3, 0, 2, 0, 0 };
    n = make_sdu(sdu, BBQ_INDICATION, 0, BBA_UIM_STATUS_CHANGE_IND, ind_validity, sizeof(ind_validity));
    bb_sim_answer(r, sdu, n);
    assert(bb_act.slot[0].iccid_known && bb_act.slot[1].iccid_known);

    /* Extended TLV 0x12 on 0x0032 reporting slot 1 ABSENT clears slot 1 only. */
    uint8_t ind12[] = {
        0x11, 3, 0, 2, 1, 1,
        0x12, 23, 0,
        2, 0,0, 0,1,
        2, 0xff,0xff, 0xff,0xff,
        2,
        1, 0, 0, 0, 0, 0,
        0, 0, 0, 0, 0, 0,
    };
    n = make_sdu(sdu, BBQ_INDICATION, 0, BBA_UIM_STATUS_CHANGE_IND, ind12, sizeof(ind12));
    bb_sim_answer(r, sdu, n);
    assert(bb_act.slot[0].iccid_known && !bb_act.slot[1].iccid_known);
    assert(frame_tlv(pushed.back(), 0x51, &tlen) == nullptr && frame_tlv(pushed.back(), 0x46, &tlen) == nullptr);

    /* GET_CARD_STATUS (0x002f) response with extended TLV 0x13 clears slot 0 when ABSENT. */
    uint8_t rsp13[] = {
        0x02, 4, 0, 0, 0, 0, 0,
        0x12, 3, 0, 2, 1, 1,
        0x13, 23, 0,
        2, 0,0, 0,1,
        2, 0xff,0xff, 0xff,0xff,
        2,
        0, 0, 0, 0, 0, 0,
        0, 0, 0, 0, 0, 0,
    };
    n = make_sdu(sdu, BBQ_RESPONSE, 30, BBA_UIM_GET_CARD_STATUS, rsp13, sizeof(rsp13));
    bb_sim_answer(r, sdu, n);
    assert(!bb_act.slot[0].iccid_known && !bb_act.slot[0].imsi_known);
}

static void
test_tertiary_nas_isolation(void)
{
    memset(&bb_qmux, 0, sizeof(bb_qmux));
    memset(bb_rat, 0, sizeof(bb_rat));
    bbq_init(&bb_qmux, fake_server, nullptr);
    pushed.clear();
    logs.clear();

    auto alloc_nas = [&](uint32_t ch) {
        uint8_t req[] = { 1, 15, 0, 0, 0, 0, BBQ_REQUEST, 1, 0x22, 0x00, 4, 0, 0x01, 1, 0, BBQ_SERVICE_NAS };
        uint8_t out[64];
        struct bbq_result r = bbq_host(&bb_qmux, ch, req, sizeof(req), out, sizeof(out));
        assert(r.action == BBQ_REPLY && r.slot >= 0);
        return r;
    };

    struct bbq_result c_sub0 = alloc_nas(0);
    struct bbq_result c_sub2 = alloc_nas(1);

    auto send_nas = [&](const struct bbq_result &cli, uint16_t txn, uint16_t msg, const uint8_t *tlvs, uint32_t tlen) {
        uint8_t sdu[64];
        uint32_t n = make_sdu(sdu, BBQ_REQUEST, txn, msg, tlvs, tlen);
        struct bbq_result r = {};
        r.slot = cli.slot;
        r.service = BBQ_SERVICE_NAS;
        r.cid = cli.cid;
        r.message = msg;
        r.len = n;
        return bb_nas_sub_local(cli.channel, r, sdu);
    };

    /* Bind c_sub2 to subscription 2 (>= BBQ_NAS_SUBS): answered locally with error 0. */
    uint8_t sub2_tlv[] = { 0x01, 1, 0, 2 };
    assert(send_nas(c_sub2, 1, 0x45u, sub2_tlv, sizeof(sub2_tlv)));
    assert(frame_qmi_result_err(pushed.back()) == 0u);
    assert(bb_qmux.client[c_sub2.slot].nas_sub == 2u);

    /* 0x33 and 0x03 on sub 2 succeed locally; 0x24 and 0x4f return NOT_SUPPORTED locally (never hit SIM 1). */
    assert(send_nas(c_sub2, 2, 0x33u, nullptr, 0));
    assert(frame_qmi_result_err(pushed.back()) == 0u);
    assert(send_nas(c_sub2, 3, 0x03u, nullptr, 0));
    assert(frame_qmi_result_err(pushed.back()) == 0u);
    assert(send_nas(c_sub2, 4, 0x24u, nullptr, 0));
    assert(frame_qmi_result_err(pushed.back()) == BBQ_ERR_NOT_SUPPORTED);
    assert(send_nas(c_sub2, 5, 0x4fu, nullptr, 0));
    assert(frame_qmi_result_err(pushed.back()) == BBQ_ERR_NOT_SUPPORTED);

    /* Normal queries on sub 0 are still forwarded (return false). */
    assert(!send_nas(c_sub0, 6, 0x24u, nullptr, 0));

    /* Broadcast indication on mux 0 (SIM 1) reaches ONLY c_sub0, NEVER c_sub2. */
    uint8_t ind[BBQ_SDU_HDR + 4];
    uint32_t ind_len = make_sdu(ind, BBQ_INDICATION, 0, 0x24u, sub2_tlv, sizeof(sub2_tlv));
    uint8_t out[128];
    unsigned next = 0, delivered = 0;
    for (;;) {
        struct bbq_result m = bbq_mux_modem(&bb_qmux, 0u, 0u, 40u + BBQ_SERVICE_NAS, ind, ind_len, &next, out, sizeof(out));
        if (m.action != BBQ_REPLY) {
            break;
        }
        assert(m.slot == c_sub0.slot);
        delivered++;
    }
    assert(delivered == 1u);

    /* Releasing c_sub0 makes mux 0 idle even while c_sub2 (nas_sub == 2) stays open. */
    assert(!bbq_mux_idle(&bb_qmux, 0u));
    bbq_release(&bb_qmux, (unsigned)c_sub0.slot);
    assert(bbq_mux_idle(&bb_qmux, 0u));
}

int
main(void)
{
    test_sim_hotswap_and_absent();
    test_tertiary_nas_isolation();
    puts("ok  test-annibale-bb-dualsim (0x0032/0x002f extended TLV, hot-swap IMSI clear, sub>=2 NAS isolation)");
    return 0;
}
'''


def main():
    program = HARNESS.replace("__SIM_POLICY__", SIM_POLICY).replace("__NAS_POLICY__", NAS_POLICY)
    with tempfile.TemporaryDirectory(prefix="bb-dualsim-") as tmp:
        src = Path(tmp) / "test.cpp"
        exe = Path(tmp) / "test"
        src.write_text(program)
        subprocess.run([
            "c++", "-std=c++17", "-O1", "-g", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
            "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
            "-I", str(DEV), str(src), "-o", str(exe),
        ], check=True)
        subprocess.run([str(exe)], check=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
