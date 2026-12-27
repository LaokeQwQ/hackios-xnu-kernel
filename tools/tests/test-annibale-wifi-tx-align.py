#!/usr/bin/env python3
"""Host tests for WCN7850 TX DMA alignment, lx_station_up rollback, VHT rx_nss, and TX queue wakeups."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
LX_H = (ROOT / "wifi/lx/src/lx_80211.h").read_text()
LX_C = (ROOT / "wifi/lx/src/lx_80211.c").read_text()
LX_JOIN = (ROOT / "wifi/lx/src/lx_join.c").read_text()
ANNIBALE_LX = (ROOT / "xnu/files/bsd/dev/annibale/annibale_lx.c").read_text()
ANNIBALE_NET = (ROOT / "xnu/files/bsd/dev/annibale/annibale_net.c").read_text()
MHI_FW = (ROOT / "xnu/files/bsd/dev/mhi/mhi_pcie_fw.c").read_text()


def section(text: str, start: str, end: str) -> str:
    idx = text.index(start)
    return text[idx:text.index(end, idx)]


reserve_fn = section(LX_H, "#define LX_TX_DMA_ALIGN", "/* frames to send:")
station_up_fn = section(LX_C, "int\nlx_station_up(", "void\nlx_station_down(")
scan_wait_body = section(LX_C, "\tif (ret == 0) {\n\t\tbool aborted = false;", "\treturn (ret != 0 ? -ret")
queue_tx_src = section(ANNIBALE_LX, "#define LX_QUEUE", "static struct annibale_net_link")

# Verify structural wiring in source files.
assert "lx_frame_new_aligned(" in LX_C
assert "!ethernet && qos ? 2u : 0u" in LX_C
assert "lx_pci_wake_rings_tx();" in LX_C
assert "radio->ops->stop(hw, false);" in station_up_fn
assert "kfree(radio->vif_memory);" in station_up_fn
assert "if (((rx_map >> 2) & 3u) != 3u && sta->deflink.rx_nss < 2)" in LX_JOIN
assert "link->wireless ? 1000ULL * 1000 * 1000 : 100ULL * 1000 * 1000" in ANNIBALE_NET
assert "annibale_rest_deadline(60000, 60000)" in ANNIBALE_NET
assert "#define IPCR_OFF_MS             1000" in MHI_FW

HARNESS = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

''' + reserve_fn + r'''

/* --- Minimal mocks for lx_station_up() rollback test --- */
#define ETH_ALEN 6
#define GFP_KERNEL 0
#define NL80211_IFTYPE_STATION 2
#define IEEE80211_OFFLOAD_ENCAP_ENABLED 1
#define IEEE80211_OFFLOAD_DECAP_ENABLED 2
#define SUPPORTS_TX_ENCAP_OFFLOAD 1
#define SUPPORTS_RX_DECAP_OFFLOAD 2
#define roundup2(x, y) (((x) + ((y) - 1)) & ~((uintptr_t)(y) - 1))

static unsigned alloc_live, start_calls, stop_calls, add_calls;
static int stub_start_rc, stub_add_rc;

struct mutex { int held; };
struct wiphy { uint8_t perm_addr[ETH_ALEN]; struct mutex mtx; };
struct ieee80211_hw { struct wiphy *wiphy; size_t vif_data_size; };
struct ieee80211_vif;
struct ieee80211_bss_conf { uint8_t addr[ETH_ALEN]; struct ieee80211_vif *vif; const uint8_t *bssid; };
struct ieee80211_vif {
    int type;
    uint8_t addr[ETH_ALEN];
    unsigned offload_flags;
    struct ieee80211_bss_conf bss_conf;
    struct ieee80211_bss_conf *link_conf[1];
};
struct ieee80211_ops {
    int (*start)(struct ieee80211_hw *);
    void (*stop)(struct ieee80211_hw *, bool);
    int (*add_interface)(struct ieee80211_hw *, struct ieee80211_vif *);
};
struct lx_radio {
    struct ieee80211_hw hw;
    const struct ieee80211_ops *ops;
    struct ieee80211_vif *vif;
    void *vif_memory;
    bool started;
};

static const uint8_t no_network[ETH_ALEN] = { 0 };
static bool is_zero_ether_addr(const uint8_t *a) {
    return (a[0] | a[1] | a[2] | a[3] | a[4] | a[5]) == 0;
}
static void *kzalloc(size_t n, int gfp) { (void)gfp; alloc_live++; return calloc(1, n); }
static void kfree(void *p) { if (p) { assert(alloc_live > 0); alloc_live--; free(p); } }
static void mutex_lock(struct mutex *m) { assert(!m->held); m->held = 1; }
static void mutex_unlock(struct mutex *m) { assert(m->held); m->held = 0; }
static bool ieee80211_hw_check(struct ieee80211_hw *hw, int flag) { (void)hw; (void)flag; return false; }
#define lx_tell(...) do { } while (0)

static int op_start(struct ieee80211_hw *hw) { (void)hw; start_calls++; return stub_start_rc; }
static void op_stop(struct ieee80211_hw *hw, bool susp) { (void)hw; (void)susp; stop_calls++; }
static int op_add(struct ieee80211_hw *hw, struct ieee80211_vif *v) { (void)hw; (void)v; add_calls++; return stub_add_rc; }

''' + station_up_fn + r'''

/* --- Minimal harness for lx_scan() early hardware cancel on power-off --- */
static unsigned long long mock_ns;
static bool mock_scan_cancelled;
static unsigned scan_sleep_ticks, cancel_hw_calls, country_follow_calls;
static int mock_radio_scan_state = 1;
static unsigned scan_finish_at_tick;

struct scan_ops { void (*cancel_hw_scan)(struct ieee80211_hw *, struct ieee80211_vif *); };
struct scan_target { bool found; };
struct scan_radio {
    struct ieee80211_hw hw;
    struct ieee80211_vif *vif;
    const struct scan_ops *ops;
    int scan;
    void *sta;
    bool joining;
    struct scan_target target;
};
static void mock_cancel_hw_scan(struct ieee80211_hw *hw, struct ieee80211_vif *vif) {
    (void)hw; (void)vif; cancel_hw_calls++;
}
static void lx_os_lock(void) { }
static void lx_os_unlock(void) { }
static unsigned long long lx_os_nanoseconds(void) { return mock_ns; }
static bool lx_os_scan_cancelled(void) { return mock_scan_cancelled; }
static int lx_os_sleep(const void *addr, unsigned long long ns) {
    (void)addr;
    mock_ns += ns;
    scan_sleep_ticks++;
    if (scan_finish_at_tick && scan_sleep_ticks == scan_finish_at_tick) {
        mock_radio_scan_state = 2;
    }
    return 1;
}
static void say_heard(struct scan_radio *r) { (void)r; }
static void lx_country_follow(struct scan_radio *r) { (void)r; country_follow_calls++; }

static int run_lx_scan_wait(struct scan_radio *radio, const void *what) {
    struct ieee80211_hw *hw = &radio->hw;
    void *request = kzalloc(16, 0);
    unsigned long long began = mock_ns;
    int ret = 0;
''' + scan_wait_body.replace("radio->scan == 1", "(radio->scan = mock_radio_scan_state) == 1") + r'''
    return (ret != 0 ? -ret : radio->scan == 2 ? 0 : ETIMEDOUT);
}

/* --- Minimal mocks for annibale_lx.c TX queue conditional wakeup --- */
#define ANNIBALE_NET_FRAME_MAX 1536
#define LCK_SLEEP_DEFAULT 0
#define THREAD_UNINT 0
#ifndef __unused
#define __unused __attribute__((unused))
#endif
typedef const void *event_t;
typedef int wait_result_t;
typedef const uint8_t *mbuf_t;
static unsigned queue_wakeups;
#define LCK_MTX_DECLARE(name, grp) int name
static void lck_mtx_lock(int *l) { assert(*l == 0); *l = 1; }
static void lck_mtx_unlock(int *l) { assert(*l == 1); *l = 0; }
static void lck_mtx_sleep(int *l, int f, event_t ev, int how) { (void)l; (void)f; (void)ev; (void)how; }
static void thread_wakeup(event_t ev) { (void)ev; queue_wakeups++; }
static int mbuf_copydata(mbuf_t m, size_t off, size_t len, void *dst) { memcpy(dst, m + off, len); return 0; }
static int lx_transmit(const unsigned char *b, unsigned long l) { (void)b; (void)l; return 0; }

''' + queue_tx_src + r'''

int main(void) {
    /* 1. WCN7850 128-byte post-QoS-strip alignment across all base alignments and pull sizes. */
    for (uintptr_t base = 0x1000; base < 0x1080; base += 2) {
        for (unsigned pull = 0; pull <= 32; pull += 2) {
            unsigned r = lx_tx_reserve(base, pull);
            assert(r >= 128u && r <= 255u);
            assert(((base + r + pull) & 127u) == 0u);
            /* Tailroom check with dev_alloc_skb(length + 384): >= 129 B tailroom remains. */
            assert(384u - r >= 129u);
        }
    }
    /* Specific arm64 NET_SKB_PAD=128 + pull=2 case: reserve=254 -> (data+2) hits 128B boundary. */
    assert(lx_tx_reserve(0x1080u, 2u) == 254u);
    assert(lx_tx_reserve(0x1080u, 0u) == 128u);

    /* 2. lx_station_up() rollback when add_interface() fails after start() succeeded. */
    struct wiphy wiphy = { .perm_addr = { 0x02, 0x11, 0x22, 0x33, 0x44, 0x55 } };
    struct ieee80211_ops ops = { op_start, op_stop, op_add };
    struct lx_radio radio = { .hw = { .wiphy = &wiphy, .vif_data_size = 64 }, .ops = &ops };

    stub_start_rc = 0;
    stub_add_rc = -EINVAL;
    assert(lx_station_up(&radio) == EINVAL);
    assert(start_calls == 1 && add_calls == 1 && stop_calls == 1);
    assert(!radio.started && radio.vif == NULL && radio.vif_memory == NULL && alloc_live == 0);

    /* start() failure also frees vif_memory. */
    stub_start_rc = -ENOMEM;
    assert(lx_station_up(&radio) == ENOMEM);
    assert(!radio.started && radio.vif == NULL && radio.vif_memory == NULL && alloc_live == 0);

    /* Subsequent retry succeeds cleanly. */
    stub_start_rc = 0;
    stub_add_rc = 0;
    assert(lx_station_up(&radio) == 0);
    assert(radio.started && radio.vif != NULL && radio.vif_memory != NULL && alloc_live == 1);
    kfree(radio.vif_memory);
    radio.vif_memory = NULL;
    assert(alloc_live == 0);

    /* 3. annibale_lx.c TX queue only wakes wifi-send when sleeping, avoiding burst wakeup storms. */
    (void)lx_link_attached;
    lx_queue = calloc(LX_QUEUE, sizeof(*lx_queue));
    assert(lx_queue != NULL);
    uint8_t pkt[64] = { 0 };
    lx_queue_sleeping = true;
    assert(lx_link_transmit(pkt, sizeof(pkt)));
    assert(queue_wakeups == 1);
    lx_queue_sleeping = false;
    for (unsigned i = 0; i < 16; i++) {
        assert(lx_link_transmit(pkt, sizeof(pkt)));
    }
    assert(queue_wakeups == 1);
    assert(lx_queue_in - lx_queue_out == 17);
    free(lx_queue);
    lx_queue = NULL;

    /* 4. lx_scan() aborts early via cancel_hw_scan() when power-off cancels a station scan (what != NULL). */
    const struct scan_ops sops = { mock_cancel_hw_scan };
    struct scan_radio sr = { .hw = { .wiphy = &wiphy }, .ops = &sops, .scan = 1 };
    int dummy_what = 1;
    mock_ns = 0; scan_sleep_ticks = 0; cancel_hw_calls = 0; country_follow_calls = 0;
    mock_scan_cancelled = true; mock_radio_scan_state = 1; scan_finish_at_tick = 0;
    assert(run_lx_scan_wait(&sr, &dummy_what) == ECANCELED);
    assert(scan_sleep_ticks == 0 && cancel_hw_calls == 1 && country_follow_calls == 0 && alloc_live == 0);

    /* Internal join/standalone scan (what == NULL) must NOT abort on scan_aborted. */
    mock_ns = 0; scan_sleep_ticks = 0; cancel_hw_calls = 0; country_follow_calls = 0;
    mock_scan_cancelled = true; mock_radio_scan_state = 1; scan_finish_at_tick = 2;
    assert(run_lx_scan_wait(&sr, NULL) == 0);
    assert(scan_sleep_ticks == 2 && cancel_hw_calls == 0 && country_follow_calls == 1 && alloc_live == 0);

    printf("Wi-Fi TX align, station_up rollback, scan abort, and conditional queue wakeup passed\n");
    return 0;
}
'''

with tempfile.TemporaryDirectory() as tmp:
    src = Path(tmp) / "tx_align.c"
    exe = Path(tmp) / "tx_align"
    src.write_text(HARNESS)
    subprocess.run(
        ["clang", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
         "-fsanitize=address,undefined", str(src), "-o", str(exe)],
        check=True,
    )
    subprocess.run([str(exe)], check=True)

    # Mutation 1: fixed 128-byte reserve breaks post-QoS-strip 128B DMA alignment.
    mut1 = HARNESS.replace(
        "return (LX_TX_DMA_ALIGN + ((LX_TX_DMA_ALIGN - off) & (LX_TX_DMA_ALIGN - 1u)));",
        "return ((void)off, LX_TX_DMA_ALIGN);",
        1,
    )
    assert mut1 != HARNESS
    msrc1 = Path(tmp) / "mut1.c"
    mexe1 = Path(tmp) / "mut1"
    msrc1.write_text(mut1)
    subprocess.run(["clang", "-std=gnu11", "-Wno-unused-function", str(msrc1), "-o", str(mexe1)], check=True)
    assert subprocess.run([str(mexe1)], capture_output=True).returncode != 0, "mutation 1 unexpectedly passed"

    # Mutation 2: removing stop() rollback in lx_station_up() must fail.
    mut2 = HARNESS.replace("radio->ops->stop(hw, false);\n\t\t\tradio->started = false;", "/* mutated */", 1)
    assert mut2 != HARNESS
    msrc2 = Path(tmp) / "mut2.c"
    mexe2 = Path(tmp) / "mut2"
    msrc2.write_text(mut2)
    subprocess.run(["clang", "-std=gnu11", "-Wno-unused-function", str(msrc2), "-o", str(mexe2)], check=True)
    assert subprocess.run([str(mexe2)], capture_output=True).returncode != 0, "mutation 2 unexpectedly passed"

    # Mutation 3: removing early scan cancel check must fail.
    mut3 = HARNESS.replace("if (what != NULL && lx_os_scan_cancelled()) {", "if (false) {", 1)
    assert mut3 != HARNESS
    msrc3 = Path(tmp) / "mut3.c"
    mexe3 = Path(tmp) / "mut3"
    msrc3.write_text(mut3)
    subprocess.run(["clang", "-std=gnu11", "-Wno-unused-function", str(msrc3), "-o", str(mexe3)], check=True)
    assert subprocess.run([str(mexe3)], capture_output=True).returncode != 0, "mutation 3 unexpectedly passed"

print("ALL Wi-Fi TX align / station_up / scan abort / queue wakeup tests and 3/3 mutations passed")
