#!/usr/bin/env python3
"""Host ASan+UBSan tests for Apple80211 scan-result cursors, SCAN_SSID_LIST, SCANCACHE_CLEAR, and AWDL channel mapping."""

from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
A80211 = (ROOT / "xnu/files/bsd/dev/annibale/annibale_apple80211.c").read_text()
STA = (ROOT / "xnu/files/bsd/dev/annibale/annibale_sta.c").read_text()
WLAN = (ROOT / "xnu/files/iokit/Kernel/AnnibaleWLAN.cpp").read_text()


def section(src, start, end):
    off = src.index(start)
    return src[off:src.index(end, off)]


def extract_fn(src, sig):
    start = src.index(sig)
    begin = src.index("{", start)
    depth = 1
    end = begin + 1
    while depth:
        depth += (src[end] == "{") - (src[end] == "}")
        end += 1
    return src[start:end] + "\n"


case11 = section(A80211, "\tcase 11: {", "\tdefault:\n\t\tbreak;")
case90 = section(A80211, "\tcase 90:", "\tcase 564:")
scan_helpers = (
    extract_fn(A80211, "static bool\nchannel_supported_freq(")
    + extract_fn(A80211, "static unsigned\nchannel_number(")
    + extract_fn(A80211, "static unsigned\nchannel_frequency(")
    + extract_fn(A80211, "static void\nchannel_fill(")
    + extract_fn(A80211, "static int\ngive(")
    + extract_fn(A80211, "static int16_t\nsignal_to_noise(")
    + extract_fn(A80211, "static int\ngive_network(")
    + extract_fn(A80211, "static int\nset_scan(")
)
sta_heard_fns = (
    extract_fn(STA, "bool\nannibale_sta_heard(")
    + extract_fn(STA, "void\nannibale_sta_clear_heard(")
)
wlan_action_chan = section(WLAN, "\taction.version = 1;", "\taction.rssi = signal;")

fixture = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#define Z_WAITOK 0
#define Z_ZERO 1
#ifndef USER_ADDR_NULL
#define USER_ADDR_NULL ((user_addr_t)0)
#endif
#define NSEC_PER_MSEC 1000000ULL
#define ANNIBALE_STA_ELEMENTS_MOST 1024
#define ANNIBALE_STA_CHANNEL_PASSIVE 1u
#define ANNIBALE_STA_CHANNEL_RADAR 2u
#define CHANNEL_20MHZ 0x2u
#define CHANNEL_2GHZ 0x8u
#define CHANNEL_5GHZ 0x10u
#define CHANNEL_ACTIVE 0x80u
#define CHANNEL_DFS 0x100u

struct apple80211req {
    char req_if_name[16];
    int32_t req_type, req_val;
    uint32_t req_len;
    user_addr_t req_data;
};
struct apple80211_channel { uint32_t version, channel, flags; };
struct apple80211_scan_request {
    uint32_t version, bss_type;
    uint8_t bssid[6], unused_0[2];
    uint32_t ssid_length;
    uint8_t ssid[32];
    uint32_t scan_type, phy_mode;
    uint16_t dwell_ms, unused_1;
    uint32_t rest_ms, channel_count;
    struct apple80211_channel channels[400];
    uint64_t flags;
    uint32_t unused_2, name_count;
    uint8_t names[10][56];
    uint32_t short_ssid, unused_3;
};
struct apple80211_scan_result {
    uint32_t version;
    struct apple80211_channel channel;
    uint16_t noise_known;
    int16_t noise, snr, rssi;
    uint16_t beacon_interval, capability;
    uint8_t bssid[6];
    uint8_t rate_count, unused_0;
    uint32_t rates[15];
    uint8_t ssid_length, ssid[32], unused_1[3];
    uint32_t age_ms;
    uint8_t flags, unused_2;
    uint16_t elements_length;
    uint8_t elements[1024];
};
struct annibale_sta_bss {
    uint8_t bssid[6], ssid[32], ssid_length;
    uint16_t frequency;
    int16_t rssi, noise;
    uint16_t beacon_interval, capability;
    uint32_t age_ms;
    uint16_t elements_length;
    uint8_t elements[ANNIBALE_STA_ELEMENTS_MOST];
};
struct annibale_sta_scan {
    uint8_t ssid[32], ssid_length;
    uint16_t frequencies[64], frequency_count;
    bool passive;
    uint16_t dwell_ms;
};

static int apple80211_lock, sta_lock;
static void lck_mtx_lock(int *l) {
    assert(!*l);
    /* Verify apple80211_lock and sta_lock never nest. */
    if (l == &sta_lock) assert(!apple80211_lock);
    if (l == &apple80211_lock) assert(!sta_lock);
    *l = 1;
}
static void lck_mtx_unlock(int *l) { assert(*l); *l = 0; }
static void *kalloc_data(size_t sz, int fl) { return (fl & Z_ZERO) ? calloc(1, sz) : malloc(sz); }
static void kfree_data(void *p, size_t sz) { (void)sz; free(p); }
static int copyin(user_addr_t u, void *k, size_t n) { memcpy(k, (const void *)(uintptr_t)u, n); return 0; }
static int copyout(const void *k, user_addr_t u, size_t n) { memcpy((void *)(uintptr_t)u, k, n); return 0; }
static uint64_t mach_absolute_time(void) { return 5000000000ULL; }
static void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) { *ns = t; }

static struct { user_addr_t data; unsigned next; } result_readers[16];
static struct annibale_sta_bss heard_buf[8];
static struct annibale_sta_bss *heard = heard_buf;
static unsigned heard_count;
static struct annibale_sta_scan last_scan;
static unsigned ask_scan_calls;
static bool sta_is_present = true;
static bool inject_slot_reuse_on_eio;
static user_addr_t reused_reader_addr;

static bool annibale_sta_present(void) { return sta_is_present; }
static int annibale_sta_ask_scan(const struct annibale_sta_scan *what) {
    assert(!apple80211_lock);
    ask_scan_calls++;
    last_scan = *what;
    return 0;
}
""" + sta_heard_fns + r"""
static bool heard_wrapper(unsigned index, struct annibale_sta_bss *bss) {
    bool ok = annibale_sta_heard(index, bss);
    if (!ok && inject_slot_reuse_on_eio) {
        inject_slot_reuse_on_eio = false;
        /* Simulate SCAN_DONE clearing result_readers and a new reader claiming slot 0 before EIO cleanup. */
        lck_mtx_lock(&apple80211_lock);
        bzero(result_readers, sizeof(result_readers));
        result_readers[0].data = reused_reader_addr;
        result_readers[0].next = 1;
        lck_mtx_unlock(&apple80211_lock);
    }
    return ok;
}
#define annibale_sta_heard heard_wrapper
""" + scan_helpers + r"""
static int run_get_scan_result(struct apple80211req *request) {
    int error = 0;
    switch (request->req_type) {
""" + case11 + r"""
    default: return EOPNOTSUPP;
    }
}
#undef annibale_sta_heard

static int run_set_clear(const struct apple80211req *request) {
    switch (request->req_type) {
""" + case90 + r"""
    default: return EOPNOTSUPP;
    }
}

struct AwdlAction { uint32_t version, channel, channelFlags; };
static void map_awdl_channel(unsigned frequency, uint32_t *ch, uint32_t *flags) {
    struct AwdlAction action = {0};
""" + wlan_action_chan + r"""
    *ch = action.channel;
    *flags = action.channelFlags;
}

static void seed_bss(unsigned i, const char *name, uint16_t freq) {
    memset(&heard_buf[i], 0, sizeof(heard_buf[i]));
    heard_buf[i].ssid_length = (uint8_t)strlen(name);
    memcpy(heard_buf[i].ssid, name, heard_buf[i].ssid_length);
    heard_buf[i].frequency = freq;
    heard_buf[i].rssi = -50;
}

int main(void) {
    /* 1. Active SCAN_RESULT reader must NOT reset when another SCAN_REQ is queued mid-iteration. */
    seed_bss(0, "AP0", 2412);
    seed_bss(1, "AP1", 2437);
    seed_bss(2, "AP2", 5745);
    heard_count = 3;

    struct apple80211_scan_result out = {0};
    struct apple80211req rget = { .req_type = 11, .req_len = sizeof(out), .req_data = (user_addr_t)&out };
    out.elements_length = 1024;
    assert(run_get_scan_result(&rget) == 0 && memcmp(out.ssid, "AP0", 3) == 0);

    /* Enqueue a new scan while reader is at index 1. */
    struct apple80211_scan_request *sreq = calloc(1, sizeof(*sreq));
    sreq->version = 1;
    sreq->scan_type = 1;
    struct apple80211req rset = { .req_type = 10, .req_len = sizeof(*sreq), .req_data = (user_addr_t)sreq };
    char said[256] = {0};
    assert(set_scan(&rset, said, sizeof(said)) == 0 && ask_scan_calls == 1);

    /* Reader continues cleanly with AP1, AP2, then EIO (never re-reading AP0). */
    out.elements_length = 1024;
    assert(run_get_scan_result(&rget) == 0 && memcmp(out.ssid, "AP1", 3) == 0);
    out.elements_length = 1024;
    assert(run_get_scan_result(&rget) == 0 && memcmp(out.ssid, "AP2", 3) == 0);
    assert(run_get_scan_result(&rget) == EIO);
    assert(result_readers[0].data == 0 && result_readers[0].next == 0);

    /* 2. EIO cleanup must NOT clobber slot 0 if a concurrent reader claimed it after SCAN_DONE. */
    struct apple80211_scan_result out_b = {0};
    heard_count = 1;
    out.elements_length = 1024;
    assert(run_get_scan_result(&rget) == 0);
    inject_slot_reuse_on_eio = true;
    reused_reader_addr = (user_addr_t)&out_b;
    assert(run_get_scan_result(&rget) == EIO);
    assert(result_readers[0].data == (user_addr_t)&out_b && result_readers[0].next == 1);

    /* 3. SCANCACHE_CLEAR (90) clears heard_count and result_readers without lock nesting. */
    struct apple80211req rclr = { .req_type = 90 };
    assert(run_set_clear(&rclr) == 0);
    assert(heard_count == 0 && result_readers[0].data == 0 && result_readers[0].next == 0);
    assert(run_get_scan_result(&rget) == EIO);

    /* 4. 23G90 SCAN_SSID_LIST single-SSID directed scan extraction (names[0] +4 len, +8 ssid). */
    memset(sreq, 0, sizeof(*sreq));
    sreq->version = 1;
    sreq->scan_type = 1;
    sreq->name_count = 1;
    uint32_t ver = 1, nlen = 6;
    memcpy(sreq->names[0], &ver, 4);
    memcpy(sreq->names[0] + 4, &nlen, 4);
    memcpy(sreq->names[0] + 8, "Hidden", 6);
    assert(set_scan(&rset, said, sizeof(said)) == 0);
    assert(last_scan.ssid_length == 6 && memcmp(last_scan.ssid, "Hidden", 6) == 0);

    /* Explicit ssid takes precedence over names[0]; multi-SSID (name_count > 1) and invalid lengths fall back cleanly. */
    sreq->ssid_length = 4;
    memcpy(sreq->ssid, "Main", 4);
    assert(set_scan(&rset, said, sizeof(said)) == 0);
    assert(last_scan.ssid_length == 4 && memcmp(last_scan.ssid, "Main", 4) == 0);

    sreq->ssid_length = 0;
    sreq->name_count = 2;
    assert(set_scan(&rset, said, sizeof(said)) == 0 && last_scan.ssid_length == 0);

    sreq->name_count = 1;
    nlen = 33;
    memcpy(sreq->names[0] + 4, &nlen, 4);
    assert(set_scan(&rset, said, sizeof(said)) == 0 && last_scan.ssid_length == 0);

    /* 5. AnnibaleWLAN lx_os_awdl_action() channel mapping: no unsigned underflow on any frequency. */
    uint32_t ch = 99, fl = 99;
    map_awdl_channel(2437, &ch, &fl); assert(ch == 6 && fl == 0xa);
    map_awdl_channel(2412, &ch, &fl); assert(ch == 1 && fl == 0xa);
    map_awdl_channel(2484, &ch, &fl); assert(ch == 14 && fl == 0xa);
    map_awdl_channel(5220, &ch, &fl); assert(ch == 44 && fl == 0x12);
    map_awdl_channel(5745, &ch, &fl); assert(ch == 149 && fl == 0x12);
    map_awdl_channel(0, &ch, &fl); assert(ch == 0 && fl == 0);
    map_awdl_channel(2400, &ch, &fl); assert(ch == 0 && fl == 0);
    map_awdl_channel(5955, &ch, &fl); assert(ch == 0 && fl == 0);

    free(sreq);
    puts("Apple80211 scan cursor, SCAN_SSID_LIST, SCANCACHE_CLEAR, and AWDL channel map: PASS");
    return 0;
}
"""

with tempfile.TemporaryDirectory(prefix="a80211-scan-") as td:
    src = Path(td) / "test.c"
    exe = Path(td) / "test"
    src.write_text(fixture)
    subprocess.run(
        ["clang", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
         "-fsanitize=address,undefined", "-fno-sanitize-recover=all", str(src), "-o", str(exe)],
        check=True,
    )
    subprocess.run([str(exe)], check=True)

    for original, broken in (
        ("if (result_readers[r].data == request->req_data) {", "if (true) {"),
        ("if (asked->ssid_length == 0 && asked->name_count == 1) {", "if (false) {"),
        ("annibale_sta_clear_heard();", "(void)0;"),
        ("} else if (frequency >= 2412 && frequency < 2484) {", "} else if (false) {"),
    ):
        assert original in fixture, original
        src.write_text(fixture.replace(original, broken, 1))
        subprocess.run(
            ["clang", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function", str(src), "-o", str(exe)],
            check=True,
        )
        assert subprocess.run([str(exe)], capture_output=True).returncode != 0, original
