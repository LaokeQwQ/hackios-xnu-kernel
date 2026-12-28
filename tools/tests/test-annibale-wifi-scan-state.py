#!/usr/bin/env python3
"""Exercise LX scan completion, cache updates and the cached part of join on a virtual radio."""
import os
from pathlib import Path
import shlex
import subprocess
import tempfile


root = Path(__file__).resolve().parents[2]
lx = root / "wifi/lx/src"
header = (lx / "lx_80211.h").read_text()
mac = (lx / "lx_80211.c").read_text()
target = (lx / "lx_scan_target.inc").read_text()
band = next(line for line in header.splitlines() if line.startswith("static inline bool lx_band_supported("))



def section(source, begin, end):
    start = source.index(begin)
    return source[start:source.index(end, start)]


fixture = r"""
#include "annibale_sta.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#define ETH_ALEN 6
#define HEARD_MOST 4
#define ELEMENTS_MOST ANNIBALE_STA_ELEMENTS_MOST
#define kzalloc(size, flag) calloc(1, size)
#define kfree(p) free(p)
#ifndef bzero
#define bzero(p, n) memset(p, 0, n)
#endif
#define min(x, y) ((x) < (y) ? (x) : (y))
#define printf(...) ((void)0)
enum { IEEE80211_CHAN_DISABLED = 1, NUM_NL80211_BANDS = 4 };
enum { NL80211_BAND_2GHZ, NL80211_BAND_5GHZ };
""" + band + r"""
enum { RX_FLAG_NO_SIGNAL_VAL = 1, RX_FLAG_FAILED_FCS_CRC = 2 };
struct chan { unsigned center_freq, flags; };
struct ieee80211_supported_band { int n_channels; struct chan *channels; };
struct wiphy { struct ieee80211_supported_band *bands[4]; int mtx; };
struct ieee80211_hw { struct wiphy *wiphy; };
struct cfg80211_ssid { uint8_t ssid[32]; unsigned ssid_len; };
struct cfg80211_scan_info { bool aborted; };
struct ieee80211_rx_status { unsigned freq, flag; int signal; };
struct ieee80211_scan_request {
    struct {
        struct wiphy *wiphy;
        unsigned n_ssids, duration, n_channels;
        struct cfg80211_ssid *ssids;
        struct chan *channels[4];
    } req;
};
struct operations {
    int (*hw_scan)(struct ieee80211_hw *, void *, struct ieee80211_scan_request *);
    void (*cancel_hw_scan)(struct ieee80211_hw *, void *);
};
""" + section(header, "struct lx_heard {", "/* What a management frame") + r"""
struct lx_radio {
    struct ieee80211_hw hw;
    struct operations *ops;
    void *vif, *sta;
    int signal, weakest;
    bool awdl_offchannel, beacon_missed, joining;
    unsigned beacons;
""" + section(header, "\tvolatile int scan;", "\tunsigned width;") + r"""
    struct lx_target target;
};
static struct lx_radio radio;
static unsigned long long clock_ns = 70000000000ull;
static unsigned wakeups, cancels, submits;
static bool locked, wiphy_locked;
static enum { NORMAL, REFUSED, ASYNC, ABORTED, TIMEOUT, LATE_OK, MULTI, CANCEL } mode;
static unsigned long long lx_os_nanoseconds(void) { return clock_ns; }
static void lx_os_lock(void) { assert(!locked); locked = true; }
static void lx_os_unlock(void) { assert(locked); locked = false; }
static void lx_os_wakeup(volatile int *p) { assert(locked && p == &radio.scan); wakeups++; }
static void mutex_lock(int *p) { assert(!locked && !wiphy_locked && p == &radio.hw.wiphy->mtx); wiphy_locked = true; }
static void mutex_unlock(int *p) { assert(!locked && wiphy_locked && p == &radio.hw.wiphy->mtx); wiphy_locked = false; }
static void lx_country_follow(struct lx_radio *r) { assert(!locked && !wiphy_locked && r == &radio); }
static bool lx_os_scan_cancelled(void) { assert(locked); return mode == CANCEL; }
static void say_heard(struct lx_radio *r) { assert(!locked && !wiphy_locked && r == &radio); }
static struct lx_radio *lx_radio_of(struct ieee80211_hw *hw) { assert(hw == &radio.hw); return &radio; }
static bool is_zero_ether_addr(const uint8_t *addr) {
    static const uint8_t zero[ETH_ALEN] = {0};
    return memcmp(addr, zero, sizeof(zero)) == 0;
}
""" + section(mac, "const uint8_t *\nlx_element(", "/* A vendor's element") + \
    section(mac, "static void\nstation_signal(", '#include "lx_scan_report.inc"') + r"""
static void lx_os_sleep(volatile int *p, unsigned long long ns) {
    assert(locked && !wiphy_locked && p == &radio.scan && ns == 100000000ull);
    assert(mode == ASYNC || mode == TIMEOUT || mode == LATE_OK);
    clock_ns += ns;
    if (mode == ASYNC) {
        lx_os_unlock();
        linuxkpi_ieee80211_scan_completed(&radio.hw, NULL);
        lx_os_lock();
    }
}
static void emit(uint8_t ap, unsigned mhz, int dbm, uint8_t ds) {
    uint8_t frame[42] = { [16] = 2, [36] = 0, [37] = 1, [38] = 'X', [39] = 3, [40] = 1, [41] = ds };
    frame[16] = ap;
    struct ieee80211_rx_status rx = { mhz, 0, dbm };
    clock_ns++;
    heard(&radio, frame, ds ? sizeof(frame) : sizeof(frame) - 3, &rx);
}
static void beacon(unsigned mhz, int dbm, uint8_t ds) { emit(2, mhz, dbm, ds); }
static int submit(struct ieee80211_hw *hw, void *vif, struct ieee80211_scan_request *request) {
    assert(wiphy_locked && !locked && hw == &radio.hw && !vif);
    assert(radio.scan == 1);
    submits++;
    if (request->req.duration == 110) {
        assert(request->req.n_ssids == 0 && request->req.n_channels == 1);
        assert(request->req.channels[0]->center_freq == 5180);
    } else {
        assert(request->req.n_ssids == 1 && request->req.n_channels == 2); /* no 6 GHz */
        assert(request->req.channels[0]->center_freq == 2412);
        assert(request->req.channels[1]->center_freq == 5180);
    }
    if (mode == REFUSED) return -EBUSY;
    if (mode == NORMAL || mode == ABORTED || mode == MULTI) {
        struct cfg80211_scan_info info = { .aborted = mode == ABORTED };
        if (mode == NORMAL) {
            beacon(5180, -72, 0);
            beacon(5220, -83, 0);
        }
        if (mode == MULTI) {
            assert(request->req.ssids->ssid_len == 1 && request->req.ssids->ssid[0] == 'X');
            emit(2, 2412, -65, 1);
            emit(4, 5180, -32, 0);
        }
        linuxkpi_ieee80211_scan_completed(hw, &info);
    }
    return 0;
}
static void cancel(struct ieee80211_hw *hw, void *vif) {
    assert(!locked && wiphy_locked && hw == &radio.hw && !vif);
    cancels++;
    if (mode == LATE_OK) linuxkpi_ieee80211_scan_completed(hw, NULL);
}
""" + section(mac, "int\nlx_scan(", "/* An interface, a scan that only listens") + r"""
#define lx_tell(...) ((void)0)
""" + target + r"""
static int run(int next, const struct annibale_sta_scan *request) {
    mode = next;
    clock_ns++;
    int result = lx_scan(&radio, request->ssid, request->ssid_length, request->passive, request);
    assert(!locked && !wiphy_locked);
    return result;
}
int main(void) {
    struct chan c2[] = {{2412, 0}, {2437, IEEE80211_CHAN_DISABLED}}, c5 = {5180, 0}, c6 = {5955, 0};
    struct ieee80211_supported_band b2 = {2, c2}, b5 = {1, &c5}, b6 = {1, &c6};
    struct wiphy wiphy = {{&b2, &b5, NULL, &b6}, 0};
    struct operations ops = {submit, cancel};
    radio.hw.wiphy = &wiphy;
    radio.ops = &ops;
    struct annibale_sta_scan all = {0};
    struct annibale_sta_scan directed = { .frequencies = {5180}, .frequency_count = 1, .passive = true, .dwell_ms = 110 };
    struct annibale_sta_join network = { .ssid = {'X'}, .ssid_length = 1 };
    assert(run(REFUSED, &all) == EBUSY && radio.scan == 0 && !wakeups && !cancels);
    linuxkpi_ieee80211_scan_completed(&radio.hw, NULL);
    assert(!wakeups && radio.scan == 0);
    assert(!run(ASYNC, &all) && radio.scan == 2 && wakeups == 1);
    assert(run(ABORTED, &all) == ETIMEDOUT && radio.scan == 3 && !cancels && wakeups == 2);
    assert(run(TIMEOUT, &all) == ETIMEDOUT && radio.scan == 3 && cancels == 1);
    assert(run(LATE_OK, &all) == ETIMEDOUT && radio.scan == 3 && cancels == 2 && wakeups == 2);
    ops.cancel_hw_scan = NULL;
    assert(run(TIMEOUT, &all) == ETIMEDOUT && radio.scan == 3 && cancels == 2);

    /* A stronger 2.4 GHz observation and its DS element must not win a later 5 GHz scan. */
    beacon(2412, -21, 1);
    assert(!station_find_target(&radio, &network) && radio.target.frequency == 2412);
    assert(!run(NORMAL, &directed) && radio.scan == 2 && wakeups == 3);
    assert(radio.heard_count == 1 && !radio.heard[0].says_channel);
    assert(!station_find_target(&radio, &network) && radio.target.frequency == 5180 && radio.target.signal == -72);
    clock_ns += 60000000000ull;
    assert(!station_find_target(&radio, &network) && submits == 7);
    clock_ns++;
    mode = ASYNC;
    assert(station_find_target(&radio, &network) == ENOENT && !radio.heard_count && submits == 10);
    directed.frequencies[0] = 2437;
    assert(run(NORMAL, &directed) == EINVAL && submits == 10);
    mode = REFUSED;
    assert(station_find_target(&radio, &network) == EBUSY && !radio.collecting_target && submits == 13);

    /* A specific AP must win even when another of the same name is stronger. */
    mode = MULTI;
    network.bssid[0] = 2;
    assert(!station_find_target(&radio, &network) && submits == 14);
    assert(radio.target.address[0] == 2 && radio.target.frequency == 2412 && !radio.collecting_target);
    emit(4, 5180, -10, 0);
    assert(radio.target.address[0] == 2 && radio.target.frequency == 2412);
    assert(!station_find_target(&radio, &network) && radio.target.address[0] == 2 && submits == 14);
    network.bssid[0] = 0;
    assert(!station_find_target(&radio, &network) && radio.target.address[0] == 4 && submits == 14);
    network.bssid[0] = 6;
    assert(station_find_target(&radio, &network) == ENOENT && !radio.target.found && submits == 17);
    assert(!radio.collecting_target && !locked && !wiphy_locked);
    ops.cancel_hw_scan = cancel;
    unsigned before = cancels;
    assert(run(CANCEL, &all) == ECANCELED && cancels == before + 1 && radio.scan == 3);
    linuxkpi_ieee80211_scan_completed(&radio.hw, NULL);
    assert(radio.scan == 3);
    /* Only a valid beacon from the associated AP can clear loss. */
    uint8_t beacon[39] = { [0] = 0x80, [16] = 2, [37] = 1, [38] = 'X' };
    struct ieee80211_rx_status sample = { .freq = 2412, .signal = -55 };
    radio.target.address[0] = 4;
    radio.beacon_missed = true;
    heard(&radio, beacon, sizeof(beacon), &sample);
    assert(radio.beacon_missed);
    beacon[16] = 4;
    sample.flag = RX_FLAG_FAILED_FCS_CRC;
    heard(&radio, beacon, sizeof(beacon), &sample);
    assert(radio.beacon_missed);
    sample.flag = 0;
    heard(&radio, beacon, sizeof(beacon), &sample);
    assert(!radio.beacon_missed && !locked);
    puts("Wi-Fi scan: refusal, async, abort, timeout, cancellation, cache refresh, expiry, BSSID selection and retry passed");
}
"""

with tempfile.TemporaryDirectory() as directory:
    exe = Path(directory) / ("scan.exe" if os.name == "nt" else "scan")
    src = exe.with_suffix(".c")
    # Keep static inline helpers in a header, as in the driver itself.
    src.with_name("annibale_sta.h").write_bytes((root / "xnu/files/bsd/sys/annibale_sta.h").read_bytes())
    src.write_text(fixture)
    subprocess.run([*shlex.split(os.getenv("CC", "gcc" if os.name == "nt" else "cc")), "-std=c11", "-O2", "-UNDEBUG", "-Wall", "-Wextra", "-Werror",
                    str(src), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True, timeout=20)
