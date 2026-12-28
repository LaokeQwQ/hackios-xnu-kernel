#!/usr/bin/env python3
"""Compile the LX channel provider, STA getter and Apple80211 query paths together."""
import os
from pathlib import Path
import shlex
import subprocess
import tempfile


root = Path(__file__).resolve().parents[2]
bsd = root / "xnu/files/bsd"
api = (bsd / "dev/annibale/annibale_apple80211.c").read_text()
sta = (bsd / "dev/annibale/annibale_sta.c").read_text()
join = (root / "wifi/lx/src/lx_join.c").read_text()
header = (root / "wifi/lx/src/lx_80211.h").read_text()
band = next(line for line in header.splitlines() if line.startswith("static inline bool lx_band_supported("))


def section(source, begin, end):
    pos = source.index(begin)
    return source[pos:source.index(end, pos)]


fixture = r"""
#include "annibale_sta.h"
#include <assert.h>
#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { NL80211_BAND_2GHZ = 0, NL80211_BAND_5GHZ = 1, NL80211_BAND_6GHZ = 3, NUM_NL80211_BANDS = 4 };
enum { IEEE80211_CHAN_DISABLED = 1, IEEE80211_CHAN_NO_IR = 2, IEEE80211_CHAN_RADAR = 4 };
struct chan { unsigned center_freq, flags; };
struct ieee80211_supported_band { int n_channels; struct chan *channels; };
struct wiphy { struct ieee80211_supported_band *bands[NUM_NL80211_BANDS]; };
struct lx_radio { struct wiphy *wiphy; unsigned registered, applying; };
static struct chan c2[] = { {2412, 0}, {2437, 0}, {2462, 1}, {2484, 0}, {2483, 0} };
static struct chan c5[] = { {5180, 1}, {5220, 1}, {5745, 0}, {5785, 6}, {4920, 0}, {5181, 0} };
static struct chan c6[] = { {5955, 0} };
static struct ieee80211_supported_band b2 = {5, c2}, b5 = {6, c5}, b6 = {1, c6};
static struct wiphy wiphy = {{&b2, &b5, NULL, &b6}};
static struct lx_radio radio = {&wiphy, 1, 0}, *the_radio = &radio;

typedef const void *event_t;
static pthread_mutex_t sta_lock = PTHREAD_MUTEX_INITIALIZER, lx = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t cv = PTHREAD_COND_INITIALIZER;
static _Thread_local int has_sta, has_lx;
static bool sta_calls;
static unsigned sta_reads;
static void lck_mtx_lock(pthread_mutex_t *m) {
    assert(!has_lx && !has_sta && m == &sta_lock);
    assert(!pthread_mutex_lock(m));
    has_sta++;
}
static void lck_mtx_unlock(pthread_mutex_t *m) {
    assert(has_sta == 1 && !has_lx);
    has_sta--;
    assert(!pthread_mutex_unlock(m));
}
static void thread_wakeup(event_t ev) {
    assert(ev == &sta_calls && !has_lx && !has_sta);
    lck_mtx_lock(&sta_lock);
    assert(!pthread_cond_broadcast(&cv));
    lck_mtx_unlock(&sta_lock);
}
static void lx_os_lock(void) {
    assert(!has_lx && !has_sta);
    assert(!pthread_mutex_lock(&lx));
    has_lx++;
}
static void lx_os_unlock(void) {
    assert(has_lx == 1 && !has_sta);
    has_lx--;
    assert(!pthread_mutex_unlock(&lx));
}
""" + band + "\n" + section(join, "static unsigned\nboundary_channels(", "bool\nlx_country_applied(") + \
    section(api, "#define CHANNEL_20MHZ", "/* SCAN_REQ (10)") + \
    section(api, "static bool\nchannel_supported_freq(", "/* ---- what the caller") + r"""
static const struct annibale_sta_ops ops = { .channels = boundary_channels };
static const struct annibale_sta_ops *sta_ops = &ops;
""" + section(sta, "unsigned\nannibale_sta_channels(", "bool\nannibale_sta_address(") + r"""
#define kalloc_data(sz, flags) calloc(1, sz)
#define kfree_data(p, sz) free(p)
static int give(void *dst, const void *src, size_t n) {
    assert(!has_lx && !has_sta);
    memcpy(dst, src, n);
    return 0;
}
static int query(int kind, void *request) {
    int error;
    switch (kind) {
""" + section(api, "\tcase 27:\n\tcase 254:", "\tcase 21: ") + r"""
    default: return EINVAL;
    }
}

static _Atomic unsigned paused, resume_reader;
static unsigned held(struct annibale_sta_channel *t, unsigned n) {
    assert(!has_lx && !has_sta);
    atomic_store(&paused, 1);
    while (!atomic_load(&resume_reader)) sched_yield();
    return boundary_channels(t, n);
}
static const struct annibale_sta_ops held_ops = { .channels = held };
static void *one_reader(void *unused) {
    (void)unused;
    struct annibale_sta_channel tmp[16];
    assert(annibale_sta_channels(tmp, 16) == 0);
    return NULL;
}

static void *readloop(void *unused) {
    (void)unused;
    struct annibale_sta_channel tmp[16];
    for (unsigned i = 0; i < 20000; i++) {
        unsigned n = annibale_sta_channels(tmp, 16);
        if (n == ANNIBALE_STA_CHANNELS_UPDATING) continue;
        assert(n == 6 && tmp[0].frequency == 2412 && tmp[1].frequency == 2462 && tmp[5].frequency == 5785);
        assert((tmp[3].flags == 0 && tmp[4].flags == 1) || (tmp[3].flags == 1 && tmp[4].flags == 0));
    }
    return NULL;
}

/* Model the LX writer's split critical section, with a yield during the edit. */
static void *mutate(void *unused) {
    (void)unused;
    for (unsigned i = 0; i < 5000; i++) {
        lx_os_lock();
        radio.applying++;
        lx_os_unlock();
        c5[0].flags = (i & 1) ? 0 : IEEE80211_CHAN_NO_IR;
        if ((i & 15) == 0) sched_yield();
        c5[1].flags = (i & 1) ? IEEE80211_CHAN_NO_IR : 0;
        lx_os_lock();
        radio.applying--;
        lx_os_unlock();
    }
    return NULL;
}

int main(void) {
    struct apple80211_channels simple = {0};
    struct apple80211_channels_info detail = {0};
    assert(!query(27, &simple) && !query(207, &detail));
    assert(simple.count == 5 && simple.count == detail.count);
    assert(channel_frequency(&simple.channels[0]) == 2412);
    assert(channel_frequency(&simple.channels[2]) == 2484);
    assert(detail.number[1] == 6 && detail.number[3] == 149);
    c2[1].flags = c5[2].flags = IEEE80211_CHAN_DISABLED;
    c2[2].flags = c5[1].flags = 0;
    c5[0].flags = IEEE80211_CHAN_NO_IR;
    assert(!query(254, &simple) && !query(207, &detail));
    assert(simple.count == 6 && detail.count == 6 && detail.number[1] == 11);
    assert(detail.number[3] == 36 && detail.number[4] == 44 && detail.number[5] == 157);
    assert(!(detail.flags[3] & CHANNEL_ACTIVE) && detail.passive[3] && !detail.dfs[3]);
    assert(!(detail.flags[5] & CHANNEL_ACTIVE) && detail.passive[5] && detail.dfs[5]);
    assert(detail.flags[4] & CHANNEL_ACTIVE);
    struct annibale_sta_channel out[2] = {{0, 0}, {0xaaaa, 0xbbbb}};
    assert(!annibale_sta_channels(out, 0) && !annibale_sta_channels(NULL, 2));
    assert(annibale_sta_channels(out, 1) == 1 && out[1].frequency == 0xaaaa && out[1].flags == 0xbbbb);
    radio.applying = 1;
    assert(query(27, &simple) == EBUSY && query(254, &simple) == EBUSY && query(207, &detail) == EBUSY);
    radio.applying = 0;
    radio.registered = 0;
    assert(query(207, &detail) == ENXIO);
    radio.registered = 1;
    the_radio = NULL;
    assert(query(27, &simple) == ENXIO);
    the_radio = &radio;
    assert(!sta_reads);
    pthread_t writer, readers[4];
    assert(!pthread_create(&writer, NULL, mutate, NULL));
    for (unsigned j = 0; j < 4; j++) assert(!pthread_create(&readers[j], NULL, readloop, NULL));
    assert(!pthread_join(writer, NULL));
    for (unsigned j = 0; j < 4; j++) assert(!pthread_join(readers[j], NULL));
    assert(!sta_reads);

    /* Simulate detach between the getter's pin and the provider's reply. */
    sta_ops = &held_ops;
    pthread_t r;
    assert(!pthread_create(&r, NULL, one_reader, NULL));
    while (!atomic_load(&paused)) sched_yield();
    lck_mtx_lock(&sta_lock);
    assert(sta_reads == 1);
    sta_ops = NULL;
    atomic_store(&resume_reader, 1);
    while (sta_reads != 0) assert(!pthread_cond_wait(&cv, &sta_lock));
    lck_mtx_unlock(&sta_lock);
    assert(!pthread_join(r, NULL));
    assert(query(27, &simple) == ENXIO);
    puts("Wi-Fi channels: live 27/207/254, limits, flags, 80000 reads / 5000 updates, detach passed");
}
"""

with tempfile.TemporaryDirectory() as directory:
    exe = Path(directory) / ("channels.exe" if os.name == "nt" else "channels")
    src = exe.with_suffix(".c")
    # Keep static inline helpers in a header, as in the driver itself.
    src.with_name("annibale_sta.h").write_bytes((bsd / "sys/annibale_sta.h").read_bytes())
    src.write_text(fixture)
    subprocess.run([*shlex.split(os.getenv("CC", "gcc" if os.name == "nt" else "cc")), "-std=c11", "-pthread", "-O2", "-UNDEBUG", "-Wall", "-Wextra", "-Werror",
                    str(src), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True, timeout=30)
