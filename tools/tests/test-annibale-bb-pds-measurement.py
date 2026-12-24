#!/usr/bin/env python3
"""Host tests for PDS 0x91 parsed-measurement wire layout, seq/total framing, and subscription gating."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DEV = ROOT / "xnu/files/bsd/dev/annibale"
IOKIT = ROOT / "xnu/files/iokit/Kernel"

WIRE_SOURCE = r'''
#include <assert.h>
#include <stdint.h>
#include <string.h>
#include "annibale_bb_pds_wire.h"

static uint16_t rd16(const uint8_t *p) {
    return (uint16_t)(p[0] | (uint16_t)p[1] << 8);
}

static uint32_t rd32(const uint8_t *p) {
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static uint64_t rd64(const uint8_t *p) {
    return (uint64_t)rd32(p) | (uint64_t)rd32(p + 4) << 32;
}

int main(void) {
    uint8_t record[101];
    struct bb_pds_measurement measurement;

    memset(&measurement, 0, sizeof(measurement));
    measurement.svid = 201;
    measurement.cn0 = 456;
    measurement.sv_time_ms = 123456789;
    measurement.sv_time_sub_ms = 0.25f;
    measurement.sv_time_unc_ms = 0.01f;
    measurement.doppler = -12.5f;
    measurement.doppler_unc = 0.25f;
    measurement.health = 1;
    measurement.flags = BB_PDS_MEAS_CN0_VALID | BB_PDS_MEAS_CP_VALID;

    assert(bb_pds_encode_measurement(&measurement, record) == 101);
    assert(rd16(record) == 201);
    assert((rd32(record + 2) & (1u << 10)) != 0);
    assert(record[9] == 0 && record[10] == 0);
    assert(record[11] == 1);
    assert(rd16(record + 17) == 456);
    assert(rd16(record + 19) == 0);
    assert(record[21] == 1 && rd16(record + 22) == 1);
    assert(rd32(record + 24) == 123456789);
    assert(rd32(record + 28) == 0x3e800000);
    assert((rd64(record + 44) & (1ull << 27)) != 0);
    assert((rd64(record + 44) & (1u << 4)) != 0);
    assert(rd32(record + 36) == 0xc1480000);
    assert(rd32(record + 40) == 0x3e800000);

    measurement.cn0 = 0;
    assert(bb_pds_encode_measurement(&measurement, record) == 0);
    return 0;
}
'''

PDS_INC_TEST = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <vector>

#include "annibale_bb_qmux.h"

struct IOLock { int held; };
static IOLock bb_lock_obj;
static IOLock *bb_lock = &bb_lock_obj;
static void IOLockLock(IOLock *l) { assert(!l->held); l->held = 1; }
static void IOLockUnlock(IOLock *l) { assert(l->held); l->held = 0; }
static void IOLog(const char *, ...) {}

static struct bbq_bridge bb_qmux;
static uint8_t bb_out[65536];
static int wanted_active;
static uint32_t wanted_interval;

extern "C" void annibale_pds_set_wanted(int active, uint32_t interval_ms) {
    wanted_active = active;
    wanted_interval = interval_ms;
}

static uint32_t bb_qmux_channel(uint32_t qmux) { return qmux == 0 ? 1u : 2u; }

struct pushed_frame {
    uint32_t channel;
    int slot;
    uint64_t owner;
    std::vector<uint8_t> data;
};
static std::vector<pushed_frame> pushed;

static void bb_push(uint32_t channel, const uint8_t *data, uint32_t len, int modem_slot = -1, void *owner = NULL) {
    pushed.push_back({channel, modem_slot, (uint64_t)(uintptr_t)owner, std::vector<uint8_t>(data, data + len)});
}

static uint64_t fake_find_server(void *, uint32_t, uint32_t *, uint32_t *) { return 0; }
static uint64_t fake_find_loc(void *, uint32_t service, uint32_t *node, uint32_t *port) {
    if (service != BBQ_SERVICE_LOC) return 0;
    *node = 0;
    *port = 60;
    return 0x100;
}

#include "AnnibaleBasebandPds.inc"

static void open_pds_client(unsigned slot, uint8_t cid, uint64_t owner, uint32_t events, uint32_t interval_ms) {
    struct bbq_client *c = &bb_qmux.client[slot];
    memset(c, 0, sizeof(*c));
    c->state = BBQ_OPEN;
    c->channel = 0;
    c->service = BBQ_SERVICE_PDS;
    c->cid = cid;
    c->pds_proxy = 1;
    c->pds_service = 1;
    c->pds_auto = 1;
    c->pds_events = events;
    c->pds_interval_ms = interval_ms;
    c->node = 0;
    c->port = 60;
    c->generation = slot + 1u;
    c->server_generation = 0x100;
    c->owner = owner;
}

int main(void) {
    bbq_init(&bb_qmux, fake_find_server, NULL);
    bb_qmux.find_loc = fake_find_loc;

    /* Client 0: position only (0x12). Client 1: position (0x12) + measurements (0x24). */
    open_pds_client(0, 1, 0x1111, 1u << (0x12u - 0x10u), 5000u);
    open_pds_client(1, 2, 0x2222, (1u << (0x12u - 0x10u)) | (1u << (0x24u - 0x10u)), 1000u);

    bb_pds_reconcile_modem();
    assert(wanted_active == 1 && wanted_interval == 1000u);

    struct bb_pds_measurement meas[3];
    memset(meas, 0, sizeof(meas));
    for (uint32_t i = 0; i < 3; i++) {
        meas[i].svid = (uint16_t)(i + 1u);
        meas[i].cn0 = (uint16_t)(300u + i);
        meas[i].sv_time_ms = 100000u + i;
        meas[i].flags = BB_PDS_MEAS_CN0_VALID;
    }

    /* Publish 2-part epoch; only client 1 (subscribed to 0x24) should receive 0x0091. */
    pushed.clear();
    annibale_bb_pds_publish_measurements(1u, 1u, 100000u, meas, 2u, 1u, 2u);
    annibale_bb_pds_publish_measurements(1u, 1u, 100000u, meas + 2, 1u, 2u, 2u);
    assert(pushed.size() == 2);
    for (size_t k = 0; k < pushed.size(); k++) {
        const auto &f = pushed[k].data;
        assert(pushed[k].slot == 1 && pushed[k].owner == 0x2222);
        assert(f[4] == BBQ_SERVICE_PDS && f[5] == 2 && f[6] == BBQ_INDICATION);
        assert(bbq_rd16(&f[9]) == 0x0091u);
        const uint8_t *tlvs = &f[BBQ_HDR + BBQ_SDU_HDR];
        uint32_t tlen = bbq_rd16(&f[11]);
        uint32_t vlen = 0;
        const uint8_t *vseq = bbq_tlv(tlvs, tlen, 0x01u, &vlen);
        assert(vseq != NULL && vlen == 1 && vseq[0] == (uint8_t)(k + 1u));
        const uint8_t *vtot = bbq_tlv(tlvs, tlen, 0x02u, &vlen);
        assert(vtot != NULL && vlen == 1 && vtot[0] == 2u);
        const uint8_t *vmeas = bbq_tlv(tlvs, tlen, 0x1du, &vlen);
        assert(vmeas != NULL && vmeas[0] == (k == 0 ? 2u : 1u));
    }

    /* Unsubscribe client 1 from 0x24 via Set Event Report (0x0001). */
    uint8_t unsub_sdu[BBQ_SDU_HDR + 4] = { BBQ_REQUEST, 9, 0, 0x01, 0x00, 4, 0, 0x24, 1, 0, 0 };
    struct bbq_result r = {};
    r.channel = 0; r.slot = 1; r.cid = 2; r.service = BBQ_SERVICE_PDS; r.message = 0x0001u;
    pushed.clear();
    IOLockLock(bb_lock);
    assert(bb_pds_request(1u, r, unsub_sdu, 0x2222) == BB_PDS_ACCEPT);
    IOLockUnlock(bb_lock);
    assert((bb_qmux.client[1].pds_events & (1u << (0x24u - 0x10u))) == 0);
    assert((bb_qmux.client[1].pds_events & (1u << (0x12u - 0x10u))) != 0);

    pushed.clear();
    annibale_bb_pds_publish_measurements(1u, 1u, 100000u, meas, 2u, 1u, 1u);
    assert(pushed.empty());

    /* Position indication still delivers to both clients. */
    struct bb_pds_fix fix = {};
    fix.present = BB_PDS_FIX_UTC | BB_PDS_FIX_LATLON | BB_PDS_FIX_H_UNC | BB_PDS_FIX_MODE;
    fix.seq = 1;
    fix.utc_ms = 1700000000000ull;
    fix.latitude = 22.5;
    fix.longitude = 114.25;
    fix.horizontal_uncertainty = 5.0f;
    annibale_bb_pds_publish(&fix);
    assert(pushed.size() == 2);

    /* Guard invalid seq/total/count bounds. */
    pushed.clear();
    open_pds_client(1, 2, 0x2222, 1u << (0x24u - 0x10u), 1000u);
    annibale_bb_pds_publish_measurements(1u, 1u, 100000u, meas, 0u, 1u, 1u);
    annibale_bb_pds_publish_measurements(1u, 1u, 100000u, meas, 17u, 1u, 1u);
    annibale_bb_pds_publish_measurements(1u, 1u, 100000u, meas, 1u, 0u, 1u);
    annibale_bb_pds_publish_measurements(1u, 1u, 100000u, meas, 1u, 2u, 1u);
    assert(pushed.empty());

    puts("PDS measurement publish & subscription: PASS");
    return 0;
}
'''


def main():
    with tempfile.TemporaryDirectory() as tmp:
        wsrc = Path(tmp) / "measurement.c"
        wexe = Path(tmp) / "measurement"
        wsrc.write_text(WIRE_SOURCE)
        subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
                        "-I", str(DEV), str(wsrc), "-o", str(wexe)], check=True)
        subprocess.run([str(wexe)], check=True)

        psrc = Path(tmp) / "pds_inc.cpp"
        pexe = Path(tmp) / "pds_inc"
        psrc.write_text(PDS_INC_TEST)
        subprocess.run(["c++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
                        "-fsanitize=address,undefined", "-I", str(DEV), "-I", str(IOKIT),
                        str(psrc), "-o", str(pexe)], check=True)
        subprocess.run([str(pexe)], check=True)
        print("PDS parsed measurement layout: PASS")


if __name__ == "__main__":
    main()
