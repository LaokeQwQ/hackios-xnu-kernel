#!/usr/bin/env python3
"""Host ASan+UBSan tests for annibale_sensors_ssc.inc mag_cal hard-iron/soft-iron calibration & demand gating."""
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
SSC_INC = ROOT / "xnu/files/bsd/dev/annibale/annibale_sensors_ssc.inc"
SENSORS_H = ROOT / "xnu/files/bsd/sys/annibale_sensors.h"

HARNESS = r"""
#include <assert.h>
#include <errno.h>
#include <limits.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef __unused
#define __unused __attribute__((unused))
#endif

static uint64_t clock_ticks = 1000000ULL;
static uint64_t mach_absolute_time(void) { return clock_ticks; }
typedef int lck_mtx_t;
static lck_mtx_t sensors_lck;
static void lck_mtx_lock(lck_mtx_t *l) { (void)l; }
static void lck_mtx_unlock(lck_mtx_t *l) { (void)l; }
#define os_atomic_load(p, order) (*(p))
#define os_atomic_store(p, v, order) (*(p) = (v))
static bool panel_off;
static bool annibale_panel_is_off(void) { return panel_off; }
static void say(const char *fmt, ...) { (void)fmt; }

__SENSORS_H__

__ENV_CHANNELS__
static struct annibale_sensors_state sensor_state;
static uint64_t als_received_at, prox_received_at, cct_received_at;
static uint32_t front_cct_kelvin, front_cct_status, front_cct_flags, ssc_channels;
static bool prox_edge_have_last;
static uint32_t gyro_diag_enabled, mag_diag_enabled;
static void sensor_reported_locked(void) {}
static void record_environment_locked(uint32_t ch, bool from_ssc) {
    if (from_ssc) ssc_channels |= ch;
    if (ch & ENV_ALS) als_received_at = mach_absolute_time();
    if (ch & ENV_PROX) prox_received_at = mach_absolute_time();
    if (ch & ENV_CCT) cct_received_at = mach_absolute_time();
}

struct annibale_qrtr_port { int id; };
typedef void (*annibale_qrtr_receive_t)(void *, uint32_t, uint32_t, const void *, size_t);
typedef void (*annibale_qrtr_server_t)(void *, bool, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t);
struct annibale_qrtr_ops {
    struct annibale_qrtr_port *(*open)(annibale_qrtr_receive_t, annibale_qrtr_server_t, void *);
    int (*send)(struct annibale_qrtr_port *, uint32_t, uint32_t, const void *, size_t);
    int (*lookup)(struct annibale_qrtr_port *, uint32_t, uint32_t, uint32_t);
    void (*close)(struct annibale_qrtr_port *);
};
static struct annibale_qrtr_port mock_port = { 1 };
static uint32_t tx_count;
static uint8_t tx_pkts[64][256];
static size_t tx_lens[64];
static int fail_next_err;
static unsigned fail_next_at, send_calls;
void annibale_qrtr_fresh(void) {}
static struct annibale_qrtr_port *mock_open(annibale_qrtr_receive_t rx, annibale_qrtr_server_t srv, void *ctx) {
    (void)rx; (void)srv; (void)ctx; return &mock_port;
}
static int mock_send(struct annibale_qrtr_port *p, uint32_t node, uint32_t port, const void *data, size_t len) {
    (void)p; (void)node; (void)port;
    send_calls++;
    if (fail_next_at != 0 && send_calls == fail_next_at) {
        fail_next_at = 0;
        return fail_next_err;
    }
    assert(tx_count < 64 && len <= 256);
    memcpy(tx_pkts[tx_count], data, len);
    tx_lens[tx_count] = len;
    tx_count++;
    return 0;
}
static int mock_lookup(struct annibale_qrtr_port *p, uint32_t svc, uint32_t ver, uint32_t inst) {
    (void)p; (void)svc; (void)ver; (void)inst; return 0;
}
static void mock_close(struct annibale_qrtr_port *p) { (void)p; }
static const struct annibale_qrtr_ops annibale_qrtr = { mock_open, mock_send, mock_lookup, mock_close };

__SSC_INC__

static uint32_t f32_bits(float v) {
    uint32_t u = 0;
    memcpy(&u, &v, sizeof(u));
    return u;
}

static size_t build_qmi_ind(uint8_t *out, const uint8_t *pb, size_t pb_len) {
    uint16_t txn = 1, msg = QMI_SNS_CLIENT_REPORT_IND;
    uint16_t tlv2_len = (uint16_t)(2u + pb_len);
    uint16_t body_len = (uint16_t)(3u + tlv2_len);
    uint16_t plen16 = (uint16_t)pb_len;
    out[0] = QMI_HDR_TYPE_IND;
    memcpy(out + 1, &txn, 2);
    memcpy(out + 3, &msg, 2);
    memcpy(out + 5, &body_len, 2);
    out[7] = 0x02u;
    memcpy(out + 8, &tlv2_len, 2);
    memcpy(out + 10, &plen16, 2);
    memcpy(out + 12, pb, pb_len);
    return 12u + pb_len;
}

static size_t build_event_msg(uint8_t *out, size_t cap, uint64_t lo, uint64_t hi,
                              uint32_t msg_id, const uint8_t *ep, size_t ep_len) {
    uint8_t suid_b[24], ev_b[192];
    struct pb_writer sw = { suid_b, sizeof(suid_b), 0, false };
    pb_put_fixed64(&sw, 1u, lo);
    pb_put_fixed64(&sw, 2u, hi);
    struct pb_writer ew = { ev_b, sizeof(ev_b), 0, false };
    pb_put_fixed32(&ew, 1u, msg_id);
    pb_put_fixed64(&ew, 2u, 123456ULL);
    pb_put_len_delim(&ew, 3u, ep, ep_len);
    struct pb_writer mw = { out, cap, 0, false };
    pb_put_len_delim(&mw, 1u, suid_b, sw.pos);
    pb_put_len_delim(&mw, 2u, ev_b, ew.pos);
    assert(!sw.overflow && !ew.overflow && !mw.overflow);
    return mw.pos;
}

static void send_suid(uint32_t port, const char *name, uint64_t lo, uint64_t hi) {
    uint8_t sb[24], ep[64], pb[192], qmi[256];
    struct pb_writer sw = { sb, sizeof(sb), 0, false };
    pb_put_fixed64(&sw, 1u, lo);
    pb_put_fixed64(&sw, 2u, hi);
    struct pb_writer ew = { ep, sizeof(ep), 0, false };
    pb_put_len_delim(&ew, 1u, name, strlen(name));
    pb_put_len_delim(&ew, 2u, sb, sw.pos);
    size_t plen = build_event_msg(pb, sizeof(pb), SNS_SUID_LOOKUP_LOW, SNS_SUID_LOOKUP_HIGH,
        SNS_SUID_MSGID_EVENT, ep, ew.pos);
    ssc_qrtr_rx(NULL, 5u, port, qmi, build_qmi_ind(qmi, pb, plen));
}

static void send_mag(uint32_t port, uint64_t lo, uint64_t hi, float x, float y, float z, uint32_t st) {
    uint8_t ep[64], pb[192], qmi[256];
    uint32_t vals[3] = { f32_bits(x), f32_bits(y), f32_bits(z) };
    struct pb_writer ew = { ep, sizeof(ep), 0, false };
    pb_put_len_delim(&ew, 1u, vals, sizeof(vals));
    pb_put_tag(&ew, 2u, 0u);
    pb_put_varint(&ew, st);
    size_t plen = build_event_msg(pb, sizeof(pb), lo, hi, SNS_STD_SENSOR_MSGID_EVENT, ep, ew.pos);
    ssc_qrtr_rx(NULL, 5u, port, qmi, build_qmi_ind(qmi, pb, plen));
}

static void send_mag_cal(uint32_t port, uint64_t lo, uint64_t hi,
                         const float bias[3], const float *scale, const float *comp,
                         uint32_t status, bool packed) {
    uint8_t ep[128], pb[256], qmi[320];
    struct pb_writer ew = { ep, sizeof(ep), 0, false };
    if (packed) {
        uint32_t b[3] = { f32_bits(bias[0]), f32_bits(bias[1]), f32_bits(bias[2]) };
        pb_put_len_delim(&ew, 1u, b, sizeof(b));
    } else {
        for (int i = 0; i < 3; i++) pb_put_fixed32(&ew, 1u, f32_bits(bias[i]));
    }
    if (scale) {
        uint32_t s[3] = { f32_bits(scale[0]), f32_bits(scale[1]), f32_bits(scale[2]) };
        pb_put_len_delim(&ew, 2u, s, sizeof(s));
    }
    if (comp) {
        uint32_t c[9];
        for (int i = 0; i < 9; i++) c[i] = f32_bits(comp[i]);
        pb_put_len_delim(&ew, 3u, c, sizeof(c));
    }
    pb_put_tag(&ew, 4u, 0u);
    pb_put_varint(&ew, status);
    assert(!ew.overflow);
    size_t plen = build_event_msg(pb, sizeof(pb), lo, hi, SNS_CAL_MSGID_EVENT, ep, ew.pos);
    ssc_qrtr_rx(NULL, 5u, port, qmi, build_qmi_ind(qmi, pb, plen));
}

int main(void) {
    const uint64_t mag_lo = 0x1111ULL, mag_hi = 0x2222ULL;
    const uint64_t cal_lo = 0x3333ULL, cal_hi = 0x4444ULL;

    /* 1. mag_diag_enabled=0 skips both mag and mag_cal lookups (6 base lookups incl. pedometer). */
    mag_diag_enabled = 0;
    gyro_diag_enabled = 0;
    sensors_ssc_init();
    ssc_qrtr_server(NULL, true, QMI_SVC_SNS_CLIENT, 1u, 0u, 5u, 18u);
    tx_count = 0;
    sensors_ssc_tick();
    assert(tx_count == 6u);

    /* 2. mag_diag_enabled=1 looks up both mag and mag_cal (8 lookups), subscribes mag at 10 Hz + mag_cal on-change. */
    mag_diag_enabled = 1;
    ssc_qrtr_server(NULL, true, QMI_SVC_SNS_CLIENT, 1u, 0u, 5u, 19u);
    tx_count = 0;
    sensors_ssc_tick();
    assert(tx_count == 8u);

    send_suid(19u, "mag", mag_lo, mag_hi);
    send_suid(19u, "mag_cal", cal_lo, cal_hi);
    assert(ssc_mag.suid.valid && ssc_mag_cal_suid.valid);
    uint32_t before_sub = tx_count;
    sensors_ssc_tick();
    assert(tx_count == before_sub + 2u);
    /* Verify mag subscribed at 10.0 Hz (0x41200000). */
    const uint8_t mag_rate_10hz[] = { 0x0d, 0x00, 0x00, 0x20, 0x41 };
    bool saw_10hz = false;
    for (uint32_t p = before_sub; p < tx_count; p++) {
        for (size_t i = 0; i + sizeof(mag_rate_10hz) <= tx_lens[p]; i++) {
            saw_10hz |= memcmp(tx_pkts[p] + i, mag_rate_10hz, sizeof(mag_rate_10hz)) == 0;
        }
    }
    assert(saw_10hz);

    /* 3. Before mag_cal arrives, raw mag passes through untouched. */
    send_mag(19u, mag_lo, mag_hi, 120.0f, -80.0f, 55.0f, 0u);
    assert(ssc_mag.sample.sequence == 1u);
    assert(ssc_mag.sample.sensor_xyz_milli[0] == 120000);
    assert(ssc_mag.sample.sensor_xyz_milli[1] == -80000);
    assert(ssc_mag.sample.sensor_xyz_milli[2] == 55000);
    assert(ssc_mag.sample.ssc_status == 0u);

    /* 4. Unreliable mag_cal (status=0) must NOT alter raw mag. */
    const float bias_unrel[3] = { 100.0f, -50.0f, 10.0f };
    send_mag_cal(19u, cal_lo, cal_hi, bias_unrel, NULL, NULL, 0u, true);
    send_mag(19u, mag_lo, mag_hi, 120.0f, -80.0f, 55.0f, 0u);
    assert(ssc_mag.sample.sensor_xyz_milli[0] == 120000 && ssc_mag.sample.ssc_status == 0u);

    /* 5. Hard-iron bias subtraction (packed + unpacked) when status >= 1. */
    const float bias1[3] = { 100.0f, -50.0f, 15.0f };
    send_mag_cal(19u, cal_lo, cal_hi, bias1, NULL, NULL, 3u, false);
    send_mag(19u, mag_lo, mag_hi, 120.0f, -80.0f, 55.0f, 0u);
    assert(ssc_mag.sample.sensor_xyz_milli[0] == 20000);
    assert(ssc_mag.sample.sensor_xyz_milli[1] == -30000);
    assert(ssc_mag.sample.sensor_xyz_milli[2] == 40000);
    assert(ssc_mag.sample.ssc_status == 3u);

    /* 6. Soft-iron 3x3 comp_matrix * (raw - bias). */
    const float comp[9] = { 0.5f, 0.0f, 0.0f, 0.0f, 2.0f, 0.0f, 0.0f, 0.0f, 1.0f };
    send_mag_cal(19u, cal_lo, cal_hi, bias1, NULL, comp, 2u, true);
    send_mag(19u, mag_lo, mag_hi, 120.0f, -80.0f, 55.0f, 0u);
    assert(ssc_mag.sample.sensor_xyz_milli[0] == 10000);
    assert(ssc_mag.sample.sensor_xyz_milli[1] == -60000);
    assert(ssc_mag.sample.sensor_xyz_milli[2] == 40000);
    assert(ssc_mag.sample.ssc_status == 2u);

    /* 7. NaN / out-of-range bias (> 2000 uT) is rejected without overwriting valid calibration. */
    const float bad_bias[3] = { 5000.0f, 0.0f, 0.0f };
    send_mag_cal(19u, cal_lo, cal_hi, bad_bias, NULL, NULL, 3u, true);
    send_mag(19u, mag_lo, mag_hi, 120.0f, -80.0f, 55.0f, 0u);
    assert(ssc_mag.sample.sensor_xyz_milli[0] == 10000 && ssc_mag.sample.ssc_status == 2u);

    /* 8. Panel off rests BOTH mag and mag_cal; panel on resumes both. */
    uint32_t before_panel = tx_count;
    panel_off = true;
    sensors_ssc_tick();
    assert(tx_count == before_panel + 2u && ssc_streaming == 0u);
    panel_off = false;
    sensors_ssc_tick();
    assert(tx_count == before_panel + 4u && ssc_streaming == ((1u << SSC_MAG) | (1u << SSC_MAG_CAL)));

    /* 9. Permanent config failure sets ssc_failed and stops 250 ms retry spam until service restart. */
    panel_off = true;
    sensors_ssc_tick();
    panel_off = false;
    fail_next_at = send_calls + 1u;
    fail_next_err = EINVAL;
    uint32_t before_fail = send_calls;
    sensors_ssc_tick();
    assert(send_calls == before_fail + 2u && (ssc_failed & (1u << SSC_MAG)) != 0);
    uint32_t after_fail = send_calls;
    sensors_ssc_tick();
    assert(send_calls == after_fail);

    /* 10. ADSP/SNS_CLIENT restart clears mag_cal bias and ssc_failed cleanly. */
    ssc_qrtr_server(NULL, false, QMI_SVC_SNS_CLIENT, 1u, 0u, 5u, 19u);
    assert(!ssc_mag_cal_suid.valid && !ssc_mag_cal.has_bias && ssc_mag_cal.status == 0 && ssc_failed == 0);

    puts("PASS: annibale_sensors_ssc mag_cal hard/soft-iron calibration, panel rest & failure guard (ASan+UBSan)");
    return 0;
}
"""


def main() -> int:
    ssc_text = SSC_INC.read_text().replace("#include <sys/annibale_qrtr.h>", "")
    sensors_h = SENSORS_H.read_text().replace("#include <sys/ioccom.h>", "#include <sys/ioctl.h>")
    sensors_c = SSC_INC.with_name("annibale_sensors.c").read_text()
    begin = sensors_c.index("enum environment_channel {")
    channels = sensors_c[begin:sensors_c.index("};", begin) + 2]
    code = HARNESS.replace("__SENSORS_H__", sensors_h).replace("__ENV_CHANNELS__", channels).replace("__SSC_INC__", ssc_text)
    with tempfile.TemporaryDirectory(prefix="ssc-mag-cal-") as td:
        src = Path(td) / "test_ssc_mag_cal.c"
        exe = Path(td) / "test_ssc_mag_cal"
        src.write_text(code)
        subprocess.run(
            ["clang", "-std=c11", "-O1", "-g", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
             "-I", str(SSC_INC.parent), "-fsanitize=address,undefined", str(src), "-o", str(exe)],
            check=True,
        )
        return subprocess.run([str(exe)]).returncode


if __name__ == "__main__":
    sys.exit(main())
