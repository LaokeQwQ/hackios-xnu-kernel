#!/usr/bin/env python3
"""Host ASan+UBSan tests for annibale_sensors_ssc_extra.inc ADSP SSC pedometer path."""
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
SSC_INC = ROOT / "xnu/files/bsd/dev/annibale/annibale_sensors_ssc.inc"
SENSORS_H = ROOT / "xnu/files/bsd/sys/annibale_sensors.h"
SENSORS_C = ROOT / "xnu/files/bsd/dev/annibale/annibale_sensors.c"

HARNESS = r"""
#include <assert.h>
#include <errno.h>
#include <limits.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef __unused
#define __unused __attribute__((unused))
#endif

static uint64_t clock_ticks = 5000000ULL;
static uint64_t mach_absolute_time(void) { return clock_ticks; }
typedef int lck_mtx_t;
static lck_mtx_t sensors_lck;
static void lck_mtx_lock(lck_mtx_t *l) { (void)l; }
static void lck_mtx_unlock(lck_mtx_t *l) { (void)l; }
#define os_atomic_load(p, order) (*(p))
#define os_atomic_store(p, v, order) (*(p) = (v))
static bool panel_off;
static bool annibale_panel_is_off(void) { return panel_off; }
static unsigned report_wakeups;
static void sensor_reported_locked(void) { report_wakeups++; }
static void say(const char *fmt, ...) { (void)fmt; }

static int mock_euid;
static void *kauth_cred_get(void) { return NULL; }
static int suser(void *cred, void *acflag) { (void)cred; (void)acflag; return mock_euid == 0 ? 0 : EPERM; }

__SENSORS_H__

__ENV_CHANNELS__
static struct annibale_sensors_state sensor_state;
static uint64_t als_received_at, prox_received_at, cct_received_at;
static uint32_t front_cct_kelvin, front_cct_status, front_cct_flags, ssc_channels;
static bool prox_edge_have_last;
static uint32_t gyro_diag_enabled, mag_diag_enabled;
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
void annibale_qrtr_fresh(void) {}
static struct annibale_qrtr_port *mock_open(annibale_qrtr_receive_t rx, annibale_qrtr_server_t srv, void *ctx) {
    (void)rx; (void)srv; (void)ctx; return &mock_port;
}
static int mock_send(struct annibale_qrtr_port *p, uint32_t node, uint32_t port, const void *data, size_t len) {
    (void)p; (void)node; (void)port;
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

static int pedometer_ioctl(unsigned long cmd, void *data) {
    switch (cmd) {
__PEDOMETER_IOCTL_CASE__
    default:
        return ENOTTY;
    }
}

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
                              uint32_t msg_id, bool with_ticks, uint64_t ticks,
                              const uint8_t *ep, size_t ep_len) {
    uint8_t suid_b[24], ev_b[192];
    struct pb_writer sw = { suid_b, sizeof(suid_b), 0, false };
    pb_put_fixed64(&sw, 1u, lo);
    pb_put_fixed64(&sw, 2u, hi);
    struct pb_writer ew = { ev_b, sizeof(ev_b), 0, false };
    pb_put_fixed32(&ew, 1u, msg_id);
    if (with_ticks) pb_put_fixed64(&ew, 2u, ticks);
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
        SNS_SUID_MSGID_EVENT, true, 100ULL, ep, ew.pos);
    ssc_qrtr_rx(NULL, 5u, port, qmi, build_qmi_ind(qmi, pb, plen));
}

static void send_pedo_varint(uint32_t port, uint64_t lo, uint64_t hi, uint32_t msg_id,
                             uint64_t count, bool with_ticks, uint64_t ticks) {
    uint8_t ep[32], pb[192], qmi[256];
    struct pb_writer ew = { ep, sizeof(ep), 0, false };
    pb_put_tag(&ew, 1u, 0u);
    pb_put_varint(&ew, count);
    size_t plen = build_event_msg(pb, sizeof(pb), lo, hi, msg_id, with_ticks, ticks, ep, ew.pos);
    ssc_qrtr_rx(NULL, 5u, port, qmi, build_qmi_ind(qmi, pb, plen));
}

static void send_pedo_f32(uint32_t port, uint64_t lo, uint64_t hi, uint32_t bits) {
    uint8_t ep[32], pb[192], qmi[256];
    struct pb_writer ew = { ep, sizeof(ep), 0, false };
    pb_put_fixed32(&ew, 1u, bits);
    size_t plen = build_event_msg(pb, sizeof(pb), lo, hi, SNS_STD_SENSOR_MSGID_EVENT, true, 888ULL, ep, ew.pos);
    ssc_qrtr_rx(NULL, 5u, port, qmi, build_qmi_ind(qmi, pb, plen));
}

int main(void) {
    /* 1. ABI layout assertions */
    _Static_assert(sizeof(struct annibale_pedometer_snapshot_v1) == 48, "pedometer snapshot ABI size");
    _Static_assert(offsetof(struct annibale_pedometer_snapshot_v1, received_at) == 16, "received_at offset");
    _Static_assert(offsetof(struct annibale_pedometer_snapshot_v1, ssc_ticks) == 24, "ssc_ticks offset");
    _Static_assert(offsetof(struct annibale_pedometer_snapshot_v1, generation) == 32, "generation offset");
    _Static_assert(offsetof(struct annibale_pedometer_snapshot_v1, step_count) == 40, "step_count offset");
    _Static_assert(offsetof(struct annibale_pedometer_snapshot_v1, raw_step_count) == 44, "raw_step_count offset");

    /* 2. Exact float32 -> u32 converter */
    uint32_t out = 99u;
    assert(ssc_f32_bits_to_exact_u32(f32_bits(0.0f), &out) && out == 0u);
    assert(ssc_f32_bits_to_exact_u32(f32_bits(-0.0f), &out) && out == 0u);
    assert(ssc_f32_bits_to_exact_u32(f32_bits(42.0f), &out) && out == 42u);
    assert(ssc_f32_bits_to_exact_u32(f32_bits(16777216.0f), &out) && out == 16777216u);
    assert(!ssc_f32_bits_to_exact_u32(f32_bits(-1.0f), &out));
    assert(!ssc_f32_bits_to_exact_u32(f32_bits(0.5f), &out));
    assert(!ssc_f32_bits_to_exact_u32(f32_bits(12.25f), &out));
    assert(!ssc_f32_bits_to_exact_u32(0x7fc00000u, &out)); /* NaN */
    assert(!ssc_f32_bits_to_exact_u32(0x7f800000u, &out)); /* +Inf */
    assert(!ssc_f32_bits_to_exact_u32(0x4f800000u, &out)); /* 2^32 overflow */

    /* 3. Root-only + EAGAIN before online */
    struct annibale_pedometer_snapshot_v1 snap;
    mock_euid = 501;
    assert(pedometer_ioctl(ANNIBALE_SENSORS_GET_PEDOMETER_V1, &snap) == EPERM);
    mock_euid = 0;
    assert(pedometer_ioctl(ANNIBALE_SENSORS_GET_PEDOMETER_V1, &snap) == EAGAIN);

    /* 4. SNS_CLIENT online -> looks up "pedometer" and subscribes on-change (514) */
    const uint64_t pedo_lo = 0xaaaa1111ULL, pedo_hi = 0xbbbb2222ULL;
    const uint64_t acc_lo = 0xcccc3333ULL, acc_hi = 0xdddd4444ULL;
    sensors_ssc_init();
    ssc_qrtr_server(NULL, true, QMI_SVC_SNS_CLIENT, 1u, 0u, 5u, 18u);
    tx_count = 0;
    sensors_ssc_tick();
    assert(tx_count == 6u);
    const uint8_t want_pedo[] = { 0x0a, 9, 'p', 'e', 'd', 'o', 'm', 'e', 't', 'e', 'r', 0x10, 1 };
    bool asked_pedo = false;
    for (uint32_t p = 0; p < tx_count; p++) {
        for (size_t i = 0; i + sizeof(want_pedo) <= tx_lens[p]; i++) {
            asked_pedo |= memcmp(tx_pkts[p] + i, want_pedo, sizeof(want_pedo)) == 0;
        }
    }
    assert(asked_pedo);

    send_suid(18u, "pedometer", pedo_lo, pedo_hi);
    send_suid(18u, "accel", acc_lo, acc_hi);
    assert(ssc_pedometer_suid.valid && ssc_accel.suid.valid);
    uint32_t before_sub = tx_count;
    sensors_ssc_tick();
    assert(tx_count == before_sub + 2u);
    assert((ssc_streaming & (1u << SSC_PEDOMETER)) != 0u);
    const uint8_t want_oc[5] = { 0x15u, 0x02u, 0x02u, 0x00u, 0x00u };
    bool saw_oc = false;
    for (size_t i = 0; i + 5u <= tx_lens[tx_count - 1]; i++) {
        saw_oc |= memcmp(tx_pkts[tx_count - 1] + i, want_oc, 5u) == 0;
    }
    assert(saw_oc);

    /* 5. Panel off MUST rest accel but MUST keep pedometer streaming */
    uint32_t before_panel = tx_count;
    panel_off = true;
    sensors_ssc_tick();
    assert(tx_count == before_panel + 1u);
    assert((ssc_streaming & (1u << SSC_ACCEL)) == 0u);
    assert((ssc_streaming & (1u << SSC_PEDOMETER)) != 0u);
    panel_off = false;
    sensors_ssc_tick();
    assert((ssc_streaming & (1u << SSC_ACCEL)) != 0u);
    assert((ssc_streaming & (1u << SSC_PEDOMETER)) != 0u);

    /* 6. Initial sns_step_event_config (775) anchors baseline without phantom step jump */
    assert(pedometer_ioctl(ANNIBALE_SENSORS_GET_PEDOMETER_V1, &snap) == EAGAIN);
    unsigned wake_before = report_wakeups;
    clock_ticks += 1000ULL;
    send_pedo_varint(18u, pedo_lo, pedo_hi, SNS_PEDOMETER_MSGID_CONFIG, 120u, true, 77777ULL);
    assert(report_wakeups == wake_before + 1u);
    assert(pedometer_ioctl(ANNIBALE_SENSORS_GET_PEDOMETER_V1, &snap) == 0);
    assert(snap.version == ANNIBALE_PEDOMETER_SNAPSHOT_VERSION && snap.size == 48u);
    assert(snap.sequence == 1u && snap.generation == 1u);
    assert(snap.step_count == 0u && snap.raw_step_count == 120u);
    assert(snap.received_at == clock_ticks && snap.ssc_ticks == 77777ULL);
    assert(snap.flags == (ANNIBALE_PEDOMETER_FLAG_HAS_SSC_TICKS | ANNIBALE_PEDOMETER_FLAG_CONFIG_ONLY));

    /* 7. Wrong SUID / wrong port / >UINT32_MAX rejected */
    send_pedo_varint(19u, pedo_lo, pedo_hi, SNS_PEDOMETER_MSGID_EVENT, 130u, true, 77780ULL);
    send_pedo_varint(18u, acc_lo, acc_hi, SNS_PEDOMETER_MSGID_EVENT, 130u, true, 77780ULL);
    send_pedo_varint(18u, pedo_lo, pedo_hi, SNS_PEDOMETER_MSGID_EVENT, (uint64_t)UINT32_MAX + 5ULL, true, 77780ULL);
    assert(pedometer_ioctl(ANNIBALE_SENSORS_GET_PEDOMETER_V1, &snap) == 0);
    assert(snap.sequence == 1u && snap.step_count == 0u);

    /* 8. Real step increments (1028), duplicate, and without ssc_ticks */
    clock_ticks += 2000ULL;
    send_pedo_varint(18u, pedo_lo, pedo_hi, SNS_PEDOMETER_MSGID_EVENT, 125u, true, 88888ULL);
    assert(pedometer_ioctl(ANNIBALE_SENSORS_GET_PEDOMETER_V1, &snap) == 0);
    assert(snap.sequence == 2u && snap.generation == 1u);
    assert(snap.step_count == 5u && snap.raw_step_count == 125u);
    assert(snap.flags == ANNIBALE_PEDOMETER_FLAG_HAS_SSC_TICKS);

    clock_ticks += 1000ULL;
    send_pedo_varint(18u, pedo_lo, pedo_hi, SNS_PEDOMETER_MSGID_EVENT, 125u, false, 0ULL);
    assert(pedometer_ioctl(ANNIBALE_SENSORS_GET_PEDOMETER_V1, &snap) == 0);
    assert(snap.sequence == 3u && snap.step_count == 5u && snap.ssc_ticks == 0u && snap.flags == 0u);

    /* 9. Defensive 1025 float32 support (valid integer accepted, fractional/NaN/neg rejected) */
    send_pedo_f32(18u, pedo_lo, pedo_hi, f32_bits(127.5f));
    send_pedo_f32(18u, pedo_lo, pedo_hi, 0x7fc00000u);
    send_pedo_f32(18u, pedo_lo, pedo_hi, f32_bits(-3.0f));
    assert(pedometer_ioctl(ANNIBALE_SENSORS_GET_PEDOMETER_V1, &snap) == 0 && snap.step_count == 5u);
    send_pedo_f32(18u, pedo_lo, pedo_hi, f32_bits(128.0f));
    assert(pedometer_ioctl(ANNIBALE_SENSORS_GET_PEDOMETER_V1, &snap) == 0);
    assert(snap.step_count == 8u && snap.raw_step_count == 128u);

    /* 10. Counter regression mid-session rebases monotonically without underflow or step loss */
    send_pedo_varint(18u, pedo_lo, pedo_hi, SNS_PEDOMETER_MSGID_EVENT, 2u, true, 90000ULL);
    assert(pedometer_ioctl(ANNIBALE_SENSORS_GET_PEDOMETER_V1, &snap) == 0);
    assert(snap.generation == 2u && snap.step_count == 10u && snap.raw_step_count == 2u);
    assert((snap.flags & ANNIBALE_PEDOMETER_FLAG_REBASED) != 0u);

    send_pedo_varint(18u, pedo_lo, pedo_hi, SNS_PEDOMETER_MSGID_EVENT, 6u, true, 91000ULL);
    assert(pedometer_ioctl(ANNIBALE_SENSORS_GET_PEDOMETER_V1, &snap) == 0);
    assert(snap.generation == 2u && snap.step_count == 14u && snap.raw_step_count == 6u);
    assert((snap.flags & ANNIBALE_PEDOMETER_FLAG_REBASED) == 0u);

    /* 11. ADSP SNS_CLIENT restart returns EAGAIN while offline, then rebases cleanly on return */
    ssc_qrtr_server(NULL, false, QMI_SVC_SNS_CLIENT, 1u, 0u, 5u, 18u);
    assert(pedometer_ioctl(ANNIBALE_SENSORS_GET_PEDOMETER_V1, &snap) == EAGAIN);
    ssc_qrtr_server(NULL, true, QMI_SVC_SNS_CLIENT, 1u, 0u, 5u, 19u);
    sensors_ssc_tick();
    send_suid(19u, "pedometer", pedo_lo + 1u, pedo_hi + 1u);
    sensors_ssc_tick();
    send_pedo_varint(19u, pedo_lo + 1u, pedo_hi + 1u, SNS_PEDOMETER_MSGID_CONFIG, 50u, true, 1000ULL);
    assert(pedometer_ioctl(ANNIBALE_SENSORS_GET_PEDOMETER_V1, &snap) == 0);
    assert(snap.generation == 3u && snap.step_count == 14u && snap.raw_step_count == 50u);
    assert((snap.flags & (ANNIBALE_PEDOMETER_FLAG_CONFIG_ONLY | ANNIBALE_PEDOMETER_FLAG_REBASED)) ==
           (ANNIBALE_PEDOMETER_FLAG_CONFIG_ONLY | ANNIBALE_PEDOMETER_FLAG_REBASED));

    send_pedo_varint(19u, pedo_lo + 1u, pedo_hi + 1u, SNS_PEDOMETER_MSGID_EVENT, 53u, true, 2000ULL);
    assert(pedometer_ioctl(ANNIBALE_SENSORS_GET_PEDOMETER_V1, &snap) == 0);
    assert(snap.generation == 3u && snap.step_count == 17u && snap.raw_step_count == 53u);
    assert((snap.flags & ANNIBALE_PEDOMETER_FLAG_CONFIG_ONLY) == 0u);

    puts("PASS: annibale_sensors_ssc pedometer decode, rebase, panel-off continuity & ABI (ASan+UBSan)");
    return 0;
}
"""


def main() -> int:
    ssc_text = SSC_INC.read_text().replace("#include <sys/annibale_qrtr.h>", "")
    sensors_h = SENSORS_H.read_text().replace("#include <sys/ioccom.h>", "#include <sys/ioctl.h>")
    sensors_c = SENSORS_C.read_text()
    begin = sensors_c.index("enum environment_channel {")
    channels = sensors_c[begin:sensors_c.index("};", begin) + 2]
    start = sensors_c.index("\tcase ANNIBALE_SENSORS_GET_PEDOMETER_V1:")
    end = sensors_c.index("\tdefault:", start)
    code = (
        HARNESS.replace("__SENSORS_H__", sensors_h).replace("__ENV_CHANNELS__", channels)
        .replace("__SSC_INC__", ssc_text)
        .replace("__PEDOMETER_IOCTL_CASE__", sensors_c[start:end])
    )
    with tempfile.TemporaryDirectory(prefix="ssc-pedometer-") as td:
        src = Path(td) / "test_ssc_pedometer.c"
        exe = Path(td) / "test_ssc_pedometer"
        src.write_text(code)
        subprocess.run(
            ["clang", "-std=c11", "-O1", "-g", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
             "-I", str(SSC_INC.parent), "-fsanitize=address,undefined", str(src), "-o", str(exe)],
            check=True,
        )
        return subprocess.run([str(exe)]).returncode


if __name__ == "__main__":
    sys.exit(main())
