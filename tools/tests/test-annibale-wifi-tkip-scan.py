#!/usr/bin/env python3
"""Host ASan+UBSan tests for P28 TKIP group cipher and P27 6 GHz / country scan fixes.

Compiles production functions extracted directly from:
- wifi/lx/src/lx_80211.h (lx_band_supported)
- wifi/lx/src/lx_join.c (protection, request_elements, key_set, key_drop, group_rekey,
  boundary_channels, lx_country_applied)
- wifi/lx/src/lx_80211.c (lx_element, lx_vendor_element, to_ethernet,
  linuxkpi_ieee80211_rx, lx_scan)
- xnu/files/bsd/dev/annibale/annibale_apple80211.c (channel_supported_freq,
  channel_number, channel_frequency, channel_fill, get() cases 12, 27/254, 207)
"""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
LX_H_PATH = ROOT / "wifi/lx/src/lx_80211.h"
JOIN_PATH = ROOT / "wifi/lx/src/lx_join.c"
CORE_PATH = ROOT / "wifi/lx/src/lx_80211.c"
PCI_PATH = ROOT / "wifi/lx/ath12k/lx_pci.c"
A80211_PATH = ROOT / "xnu/files/bsd/dev/annibale/annibale_apple80211.c"


def extract_function(text, name):
    marker = "\n" + name + "("
    pos = text.index(marker)
    start = text.rfind("\n", 0, pos) + 1
    begin = text.index("{", pos)
    depth = 1
    end = begin + 1
    while depth:
        depth += (text[end] == "{") - (text[end] == "}")
        end += 1
    return text[start:end] + "\n"


def extract_inline(text, name):
    marker = "static inline bool " + name + "("
    start = text.index(marker)
    end = text.index("\n", start)
    return text[start:end + 1]


def extract_case(text, start_marker, end_marker):
    start = text.index(start_marker)
    end = text.index(end_marker, start)
    return text[start:end]


def main():
    lx_h = LX_H_PATH.read_text()
    join_src = JOIN_PATH.read_text()
    core_src = CORE_PATH.read_text()
    pci_src = PCI_PATH.read_text()
    a80211_src = A80211_PATH.read_text()

    # Verify lx_pci.c replaced the blind 1000 ms sleep with bounded lx_country_applied() wait.
    assert "lx_country_applied(ANNIBALE_STA_COUNTRY)" in pci_src, "lx_pci.c missing lx_country_applied wait"
    assert "lx_pause_ms(1000);" not in pci_src, "lx_pci.c still has blind 1000 ms pause"

    extracted = (
        extract_inline(lx_h, "lx_band_supported")
        + extract_function(lx_h, "lx_heard_recent")
        + extract_function(core_src, "lx_element")
        + extract_function(core_src, "lx_vendor_element")
        + extract_function(core_src, "to_ethernet")
        + extract_function(core_src, "linuxkpi_ieee80211_rx")
        + extract_function(core_src, "lx_scan")
        + extract_function(join_src, "request_elements")
        + extract_function(join_src, "protection")
        + extract_function(join_src, "key_set")
        + extract_function(join_src, "key_drop")
        + extract_function(join_src, "group_rekey")
        + extract_function(join_src, "boundary_channels")
        + extract_function(join_src, "lx_country_applied")
    )
    a80211_helpers = (
        extract_function(a80211_src, "channel_supported_freq")
        + extract_function(a80211_src, "channel_number")
        + extract_function(a80211_src, "channel_frequency")
        + extract_function(a80211_src, "channel_fill")
    )
    case12 = extract_case(a80211_src, "\tcase 12: {", "\tcase 19: {")
    case27 = extract_case(a80211_src, "\tcase 27:\n\tcase 254: {", "\tcase 207: {")
    case207 = extract_case(a80211_src, "\tcase 207: {", "\tcase 21:")

    harness = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define ETH_ALEN 6
#define GFP_KERNEL 0
#define ELEMENTS_MOST 1024
#define HEARD_MOST 16
#define ANNIBALE_STA_CHANNEL_PASSIVE 1u
#define ANNIBALE_STA_CHANNEL_RADAR 2u
#define ANNIBALE_STA_CHANNELS_UPDATING ((unsigned)-1)
#define ANNIBALE_STA_OPEN 2
#define ANNIBALE_STA_WPA2_PSK 1
#define CHANNEL_20MHZ 0x0002u
#define CHANNEL_2GHZ  0x0008u
#define CHANNEL_5GHZ  0x0010u
#define CHANNEL_ACTIVE 0x0080u
#define CHANNEL_DFS   0x0100u

enum nl80211_band { NL80211_BAND_2GHZ, NL80211_BAND_5GHZ, NL80211_BAND_60GHZ, NL80211_BAND_6GHZ, NUM_NL80211_BANDS };
enum set_key_cmd { SET_KEY, DISABLE_KEY };
#define IEEE80211_CHAN_DISABLED 1u
#define IEEE80211_CHAN_NO_IR    2u
#define IEEE80211_CHAN_RADAR    4u
#define IEEE80211_HT_CAP_SUP_WIDTH_20_40 0x0002u
#define IEEE80211_HT_CAP_SGI_40 0x0040u
#define IEEE80211_HT_CAP_SM_PS  0x000cu
#define IEEE80211_HT_CAP_SM_PS_SHIFT 2u
#define WLAN_HT_CAP_SM_PS_DISABLED 3u
#define IEEE80211_VHT_CAP_SUPP_CHAN_WIDTH_MASK 0x000cu
#define IEEE80211_VHT_CAP_SHORT_GI_160 0x0040u
#define IEEE80211_VHT_CAP_EXT_NSS_BW_MASK (3u << 30)

#define WLAN_CIPHER_SUITE_TKIP 0x000fac02u
#define WLAN_CIPHER_SUITE_CCMP 0x000fac04u
#define WLAN_KEY_LEN_TKIP 32u
#define IEEE80211_TKIP_IV_LEN 8u
#define IEEE80211_TKIP_ICV_LEN 4u
#define NL80211_TKIP_DATA_OFFSET_TX_MIC_KEY 16u
#define NL80211_TKIP_DATA_OFFSET_RX_MIC_KEY 24u
#define IEEE80211_KEY_FLAG_PAIRWISE 0x0008u

#define RX_FLAG_DECRYPTED      (1u << 1)
#define RX_FLAG_FAILED_FCS_CRC (1u << 6)
#define RX_FLAG_IV_STRIPPED    (1u << 7)
#define RX_FLAG_MMIC_ERROR     (1u << 11)
#define RX_FLAG_MMIC_STRIPPED  (1u << 12)
#define RX_FLAG_ICV_STRIPPED   (1u << 13)
#define RX_FLAG_8023           (1u << 20)

#define __containerof(ptr, type, field) ((type *)((char *)(ptr) - offsetof(type, field)))
#define lx_tell(...) ((void)0)
#define printf(...) ((void)0)
#define mutex_lock(m) ((void)(m))
#define mutex_unlock(m) ((void)(m))
#define kzalloc(sz, fl) calloc(1, (sz))
#define kfree(p) free(p)
#define kalloc_data(sz, fl) calloc(1, (sz))
#define kfree_data(p, sz) free(p)
#define Z_WAITOK 0
#define Z_ZERO 0

/* Track key scrubbing inside explicit_bzero before free */
static uint8_t last_scrubbed[64];
static size_t last_scrubbed_len;
static void test_explicit_bzero(void *p, size_t n) {
    last_scrubbed_len = n;
    memset(p, 0, n);
    if (n <= sizeof(last_scrubbed)) memcpy(last_scrubbed, p, n);
}
#define explicit_bzero(p, n) test_explicit_bzero((p), (n))

struct annibale_sta_scan {
    uint8_t ssid[32], ssid_length;
    uint16_t frequencies[64], frequency_count;
    bool passive;
    uint16_t dwell_ms;
};
struct annibale_sta_channel { uint16_t frequency, flags; };

struct mutex { int dummy; };
struct work_struct { int dummy; };
struct list_head { int dummy; };
struct napi_struct { int dummy; };
struct ieee80211_sta { uint8_t addr[6]; };
struct ieee80211_vif { struct { uint32_t basic_rates; } bss_conf; };
struct ieee80211_bitrate { unsigned bitrate; };
struct linuxkpi_ieee80211_channel { unsigned center_freq, flags; int band, max_power; };
struct ieee80211_ht_cap { bool ht_supported; uint16_t cap; uint8_t ampdu_factor, ampdu_density; uint8_t mcs[16]; };
struct ieee80211_vht_cap { bool vht_supported; uint32_t cap; uint8_t vht_mcs[8]; };
struct ieee80211_supported_band {
    int n_channels, n_bitrates;
    struct linuxkpi_ieee80211_channel *channels;
    struct ieee80211_bitrate bitrates[4];
    struct ieee80211_ht_cap ht_cap;
    struct ieee80211_vht_cap vht_cap;
};
struct linuxkpi_ieee80211_regdomain { char alpha2[3]; };
struct wiphy { struct mutex mtx; struct ieee80211_supported_band *bands[NUM_NL80211_BANDS]; };
struct ieee80211_hw { struct wiphy *wiphy; };
struct cfg80211_chan_def { struct linuxkpi_ieee80211_channel *chan; };
struct ieee80211_chanctx_conf { struct cfg80211_chan_def def; };
struct cfg80211_ssid { uint8_t ssid[32]; uint8_t ssid_len; };
struct cfg80211_scan_request {
    struct wiphy *wiphy;
    struct cfg80211_ssid *ssids;
    int n_ssids;
    unsigned duration;
    int n_channels;
    struct linuxkpi_ieee80211_channel *channels[];
};
struct ieee80211_scan_request { struct cfg80211_scan_request req; };
struct ieee80211_key_conf {
    uint32_t cipher;
    uint8_t keyidx, keylen, iv_len, icv_len;
    uint16_t flags;
    int8_t link_id;
    uint8_t key[];
};
struct ieee80211_rx_status { uint32_t flag; unsigned freq; int8_t signal; };
struct sk_buff {
    uint8_t storage[256];
    uint8_t *data;
    unsigned len;
    struct ieee80211_rx_status rxcb;
};
static struct ieee80211_rx_status *IEEE80211_SKB_RXCB(struct sk_buff *s) { return &s->rxcb; }
static uint8_t *skb_pull(struct sk_buff *s, unsigned n) { s->data += n; s->len -= n; return s->data; }
static void dev_kfree_skb_any(struct sk_buff *s) { (void)s; }

struct ieee80211_ops {
    int (*set_key)(struct ieee80211_hw *, enum set_key_cmd, struct ieee80211_vif *, struct ieee80211_sta *, struct ieee80211_key_conf *);
    int (*hw_scan)(struct ieee80211_hw *, struct ieee80211_vif *, struct ieee80211_scan_request *);
    void (*cancel_hw_scan)(struct ieee80211_hw *, struct ieee80211_vif *);
};

struct lx_heard { unsigned long long last; };
struct lx_target {
    bool found;
    uint16_t capability;
    unsigned elements_length;
    uint8_t elements[ELEMENTS_MOST];
};
struct lx_wpa {
    uint8_t pairwise[16], group[32];
    unsigned group_length, group_index;
};
struct lx_radio {
    struct wiphy *wiphy;
    struct ieee80211_hw hw;
    const struct ieee80211_ops *ops;
    struct ieee80211_vif *vif;
    struct ieee80211_sta *sta;
    struct ieee80211_chanctx_conf *channel;
    struct linuxkpi_ieee80211_regdomain *regd;
    int applying;
    bool registered;
    volatile int scan;
    unsigned long long scan_started;
    unsigned frames, others, heard_count, heard_lost, width, rekeys;
    struct lx_heard heard[HEARD_MOST];
    uint8_t want[32], want_length, rsn[24];
    struct lx_target target;
    struct lx_wpa wpa;
    struct work_struct group_work;
    int security;
    uint8_t group_cipher;
    struct ieee80211_key_conf *pairwise_key, *group_key;
    volatile bool joined, joining;
};

static struct lx_radio *the_radio;
static const uint8_t wmm[4] = { 0x00, 0x50, 0xf2, 0x02 };
static struct lx_radio *lx_radio_of(struct ieee80211_hw *hw) { return __containerof(hw, struct lx_radio, hw); }
static unsigned lx_channel_of(unsigned f) { return f < 4000 ? (f - 2407) / 5 : (f - 5000) / 5; }
static void lx_os_lock(void) {}
static void lx_os_unlock(void) {}
static void lx_os_sleep(const volatile void *p, unsigned long long ns) { (void)p; (void)ns; }
static unsigned long long lx_os_nanoseconds(void) { return 100000000000ULL; }
static bool lx_os_scan_cancelled(void) { return false; }
static void lx_awdl_receive(struct ieee80211_hw *h, const uint8_t *d, unsigned l, unsigned f, int8_t s, bool b) {
    (void)h; (void)d; (void)l; (void)f; (void)s; (void)b;
}
static void heard(struct lx_radio *r, const uint8_t *d, unsigned l, const struct ieee80211_rx_status *s) {
    (void)r; (void)d; (void)l; (void)s;
}
static void management_received(struct lx_radio *r, const uint8_t *d, unsigned l, const struct ieee80211_rx_status *s) {
    (void)r; (void)d; (void)l; (void)s;
}
static void say_heard(struct lx_radio *r) { (void)r; }
static void lx_country_follow(struct lx_radio *r) { (void)r; }

static unsigned eth_rx_count;
static uint8_t eth_rx_buf[256];
static unsigned eth_rx_len;
static void ethernet_received(struct lx_radio *r, struct sk_buff *skb) {
    (void)r;
    eth_rx_count++;
    eth_rx_len = skb->len;
    memcpy(eth_rx_buf, skb->data, skb->len);
}

''' + extracted + r'''

/* Apple80211 channel and capability checks */
struct apple80211_channel { uint32_t version, channel, flags; };
struct apple80211_channels { uint32_t version, count; struct apple80211_channel channels[400]; };
struct apple80211_channels_info {
    uint16_t count;
    uint8_t pad[0x32c];
    uint8_t number[400];
    uint8_t dfs[400], passive[400];
    uint32_t flags[400];
};
struct apple80211req { int32_t req_type; uint32_t req_len; void *req_data; };
static int give(const struct apple80211req *req, const void *data, size_t len) {
    memcpy(req->req_data, data, len < req->req_len ? len : req->req_len);
    return 0;
}
static bool mock_awdl_addr;
static bool lx_os_awdl_address(void) { return mock_awdl_addr; }
static struct annibale_sta_channel mock_sta_channels[16];
static unsigned mock_sta_channel_count;
static unsigned annibale_sta_channels(struct annibale_sta_channel *out, unsigned most) {
    unsigned n = mock_sta_channel_count < most ? mock_sta_channel_count : most;
    memcpy(out, mock_sta_channels, n * sizeof(*out));
    return n;
}
''' + a80211_helpers + r'''
static int run_a80211_get(struct apple80211req *request) {
    int error = 0;
    switch (request->req_type) {
''' + case12 + case27 + case207 + r'''
    default: return EOPNOTSUPP;
    }
}

/* Mock driver ops for key_set/key_drop and hw_scan */
struct key_record {
    enum set_key_cmd cmd;
    bool has_sta;
    uint32_t cipher;
    uint8_t keyidx, keylen, iv_len, icv_len;
    uint16_t flags;
    uint8_t key[32];
};
static struct key_record key_log[16];
static unsigned key_log_count;
static int inject_set_key_error;

static int mock_set_key(struct ieee80211_hw *hw, enum set_key_cmd cmd, struct ieee80211_vif *vif,
    struct ieee80211_sta *sta, struct ieee80211_key_conf *conf) {
    (void)hw; (void)vif;
    if (cmd == SET_KEY && inject_set_key_error != 0) {
        return inject_set_key_error;
    }
    struct key_record *rec = &key_log[key_log_count++];
    memset(rec, 0, sizeof(*rec));
    rec->cmd = cmd;
    rec->has_sta = sta != NULL;
    rec->cipher = conf->cipher;
    rec->keyidx = conf->keyidx;
    rec->keylen = conf->keylen;
    rec->iv_len = conf->iv_len;
    rec->icv_len = conf->icv_len;
    rec->flags = conf->flags;
    memcpy(rec->key, conf->key, conf->keylen <= 32 ? conf->keylen : 32);
    return 0;
}

static int last_scan_n_channels;
static unsigned last_scan_freqs[128];
static int mock_hw_scan(struct ieee80211_hw *hw, struct ieee80211_vif *vif, struct ieee80211_scan_request *req) {
    struct lx_radio *radio = lx_radio_of(hw);
    (void)vif;
    last_scan_n_channels = req->req.n_channels;
    for (int i = 0; i < req->req.n_channels && i < 128; i++) {
        last_scan_freqs[i] = req->req.channels[i]->center_freq;
    }
    radio->scan = 2;
    return 0;
}
static const struct ieee80211_ops test_ops = { .set_key = mock_set_key, .hw_scan = mock_hw_scan };

static void make_rsn(struct lx_target *t, uint8_t grp, uint8_t pair, uint8_t akm, uint8_t akm2, uint8_t rsn_cap0) {
    memset(t, 0, sizeof(*t));
    t->capability = 0x0411;
    uint8_t *e = t->elements;
    unsigned akm_count = akm2 ? 2 : 1;
    e[0] = 48;
    e[1] = (uint8_t)(16 + 4 * akm_count);
    e[2] = 1; e[3] = 0;
    e[4] = 0x00; e[5] = 0x0f; e[6] = 0xac; e[7] = grp;
    e[8] = 1; e[9] = 0;
    e[10] = 0x00; e[11] = 0x0f; e[12] = 0xac; e[13] = pair;
    e[14] = (uint8_t)akm_count; e[15] = 0;
    e[16] = 0x00; e[17] = 0x0f; e[18] = 0xac; e[19] = akm;
    unsigned off = 20;
    if (akm2) {
        e[off++] = 0x00; e[off++] = 0x0f; e[off++] = 0xac; e[off++] = akm2;
    }
    e[off++] = rsn_cap0; e[off++] = 0;
    t->elements_length = off;
}

int main(void) {
    /* 1. protection() matrix: TKIP group + CCMP pairwise accepted; unsafe modes rejected */
    struct lx_target t;
    unsigned gc = 0;
    make_rsn(&t, 2, 4, 2, 0, 0x00); /* WPA/WPA2-Mixed: TKIP group + CCMP pairwise + PSK */
    assert(protection(&t, ANNIBALE_STA_WPA2_PSK, &gc) == NULL && gc == 2);
    make_rsn(&t, 4, 4, 2, 0, 0x00); /* Pure WPA2 CCMP */
    assert(protection(&t, ANNIBALE_STA_WPA2_PSK, &gc) == NULL && gc == 4);
    make_rsn(&t, 4, 4, 2, 8, 0x80); /* WPA2/WPA3 transition (MFPC=1, MFPR=0) */
    assert(protection(&t, ANNIBALE_STA_WPA2_PSK, &gc) == NULL && gc == 4);
    make_rsn(&t, 2, 2, 2, 0, 0x00); /* TKIP-only pairwise: rejected */
    assert(protection(&t, ANNIBALE_STA_WPA2_PSK, &gc) != NULL);
    make_rsn(&t, 1, 4, 2, 0, 0x00); /* WEP40 group: rejected */
    assert(protection(&t, ANNIBALE_STA_WPA2_PSK, &gc) != NULL);
    make_rsn(&t, 8, 4, 2, 0, 0x00); /* GCMP group: rejected */
    assert(protection(&t, ANNIBALE_STA_WPA2_PSK, &gc) != NULL);
    make_rsn(&t, 4, 4, 8, 0, 0x00); /* WPA3-only SAE: rejected */
    assert(protection(&t, ANNIBALE_STA_WPA2_PSK, &gc) != NULL);
    make_rsn(&t, 4, 4, 2, 0, 0x40); /* MFPR=1 mandatory PMF: rejected */
    assert(protection(&t, ANNIBALE_STA_WPA2_PSK, &gc) != NULL);

    /* 2. request_elements() encodes TKIP group (2) + CCMP pairwise (4) */
    static struct linuxkpi_ieee80211_channel ch2[14], ch5[27], ch6[60];
    for (int i = 0; i < 14; i++) { ch2[i].center_freq = i == 13 ? 2484 : 2412 + 5 * i; ch2[i].band = NL80211_BAND_2GHZ; }
    for (int i = 0; i < 27; i++) { ch5[i].center_freq = i < 8 ? 5180 + 20 * i : i < 20 ? 5500 + 20 * (i - 8) : 5745 + 20 * (i - 20); ch5[i].band = NL80211_BAND_5GHZ; }
    for (int i = 0; i < 60; i++) { ch6[i].center_freq = i == 59 ? 5935 : 5955 + 20 * i; ch6[i].band = NL80211_BAND_6GHZ; }
    struct ieee80211_supported_band b2 = { .n_channels = 14, .n_bitrates = 2, .channels = ch2, .bitrates = { { 10 }, { 20 } } };
    struct ieee80211_supported_band b5 = { .n_channels = 27, .n_bitrates = 1, .channels = ch5, .bitrates = { { 60 } } };
    struct ieee80211_supported_band b6 = { .n_channels = 60, .n_bitrates = 1, .channels = ch6, .bitrates = { { 60 } } };
    struct wiphy wiphy = { .bands = { &b2, &b5, NULL, &b6 } };
    struct ieee80211_vif vif = { 0 };
    struct ieee80211_sta sta = { 0 };
    struct ieee80211_chanctx_conf chanctx = { .def = { .chan = &ch2[5] } };
    static struct lx_radio radio;
    memset(&radio, 0, sizeof(radio));
    radio.wiphy = &wiphy;
    radio.registered = true;
    radio.hw.wiphy = &wiphy;
    radio.ops = &test_ops;
    radio.vif = &vif;
    radio.sta = &sta;
    radio.channel = &chanctx;
    radio.security = ANNIBALE_STA_WPA2_PSK;
    radio.want_length = 4;
    memcpy(radio.want, "Home", 4);
    uint8_t ies[256];
    unsigned ies_len = request_elements(&radio, ies, 2);
    const uint8_t *rsn = lx_element(ies, ies_len, 48);
    assert(rsn != NULL && rsn[1] == 20 && rsn[7] == 2 && rsn[13] == 4 && rsn[19] == 2);

    /* 3. key_set() / key_drop() / group_rekey() with TKIP 32 B MIC byte-order swap */
    uint8_t ptk[16], tkip_gtk1[32], tkip_gtk2[32];
    for (unsigned i = 0; i < 16; i++) ptk[i] = (uint8_t)(0x10 + i);
    for (unsigned i = 0; i < 32; i++) { tkip_gtk1[i] = (uint8_t)(0x40 + i); tkip_gtk2[i] = (uint8_t)(0x80 + i); }
    int err = 0;
    radio.group_cipher = 2;
    radio.pairwise_key = key_set(&radio, ptk, 0, true, &err);
    assert(err == 0 && radio.pairwise_key != NULL && key_log_count == 1);
    assert(key_log[0].cipher == WLAN_CIPHER_SUITE_CCMP && key_log[0].keylen == 16 && key_log[0].has_sta);
    assert(memcmp(key_log[0].key, ptk, 16) == 0);

    /* Wrong GTK length for TKIP (16 != 32) must fail cleanly */
    radio.wpa.group_length = 16;
    assert(key_set(&radio, tkip_gtk1, 1, false, &err) == NULL && err == -EINVAL);
    assert(key_log_count == 1);

    /* Valid 32 B TKIP GTK: verify TX MIC (+16) <- EAPOL [+24..31], RX MIC (+24) <- EAPOL [+16..23] */
    radio.wpa.group_length = 32;
    radio.wpa.group_index = 1;
    memcpy(radio.wpa.group, tkip_gtk1, 32);
    radio.group_key = key_set(&radio, radio.wpa.group, 1, false, &err);
    assert(err == 0 && radio.group_key != NULL && key_log_count == 2);
    assert(key_log[1].cipher == WLAN_CIPHER_SUITE_TKIP && !key_log[1].has_sta);
    assert(key_log[1].keylen == 32 && key_log[1].iv_len == 8 && key_log[1].icv_len == 4 && key_log[1].flags == 0);
    assert(memcmp(key_log[1].key, tkip_gtk1, 16) == 0);
    assert(memcmp(key_log[1].key + 16, tkip_gtk1 + 24, 8) == 0);
    assert(memcmp(key_log[1].key + 24, tkip_gtk1 + 16, 8) == 0);

    /* group_rekey() installs new TKIP key (idx 2) and scrubs+drops old key (idx 1, 32 B) */
    radio.wpa.group_index = 2;
    memcpy(radio.wpa.group, tkip_gtk2, 32);
    last_scrubbed_len = 0;
    group_rekey(&radio.group_work);
    assert(radio.rekeys == 1 && radio.group_key != NULL && radio.group_key->keyidx == 2);
    assert(key_log_count == 4);
    assert(key_log[2].cmd == SET_KEY && key_log[2].keyidx == 2 && key_log[2].cipher == WLAN_CIPHER_SUITE_TKIP);
    assert(memcmp(key_log[2].key + 24, tkip_gtk2 + 16, 8) == 0);
    assert(key_log[3].cmd == DISABLE_KEY && key_log[3].keyidx == 1 && last_scrubbed_len == 32);

    /* group_rekey() driver error preserves old group_key and does NOT DISABLE_KEY */
    struct ieee80211_key_conf *saved_gtk = radio.group_key;
    inject_set_key_error = -EIO;
    radio.wpa.group_index = 3;
    last_scrubbed_len = 0;
    group_rekey(&radio.group_work);
    inject_set_key_error = 0;
    assert(radio.group_key == saved_gtk && key_log_count == 4 && last_scrubbed_len == 32);

    /* CCMP group key validation (wrong length 32 rejected, 16 accepted) */
    key_drop(&radio, &radio.group_key, false);
    assert(radio.group_key == NULL && last_scrubbed_len == 32);
    radio.group_cipher = 4;
    radio.wpa.group_length = 32;
    assert(key_set(&radio, tkip_gtk1, 1, false, &err) == NULL && err == -EINVAL);
    radio.wpa.group_length = 16;
    radio.group_key = key_set(&radio, ptk, 1, false, &err);
    assert(err == 0 && radio.group_key != NULL && radio.group_key->cipher == WLAN_CIPHER_SUITE_CCMP);
    key_drop(&radio, &radio.group_key, false);
    key_drop(&radio, &radio.pairwise_key, true);

    /* 4. linuxkpi_ieee80211_rx() + to_ethernet(): TKIP mcast undecap & MMIC/FCS drop */
    struct sk_buff skb;
    memset(&skb, 0, sizeof(skb));
    skb.data = skb.storage;
    /* 802.11 QoS Data (0x88), FromDS + Protected (0x42), DA=ff:ff:ff:ff:ff:ff, SA=11..66, QoS(2), TKIP IV(8), SNAP(8)+ARP */
    uint8_t *p = skb.data;
    p[0] = 0x88; p[1] = 0x42;
    memset(p + 4, 0xff, 6);
    for (int i = 0; i < 6; i++) p[16 + i] = (uint8_t)(0x11 + i);
    /* header = 24 + 2(QoS) + 8(TKIP IV) = 34 */
    memcpy(p + 34, "\xaa\xaa\x03\x00\x00\x00\x08\x06" "ABCD", 12);
    skb.len = 46;
    skb.rxcb.flag = RX_FLAG_DECRYPTED | RX_FLAG_MMIC_STRIPPED | RX_FLAG_ICV_STRIPPED;
    eth_rx_count = 0;
    linuxkpi_ieee80211_rx(&radio.hw, &skb, NULL, NULL, NULL);
    assert(eth_rx_count == 1 && eth_rx_len == 18);
    assert(eth_rx_buf[12] == 0x08 && eth_rx_buf[13] == 0x06 && memcmp(eth_rx_buf + 14, "ABCD", 4) == 0);

    /* RX_FLAG_MMIC_ERROR and RX_FLAG_FAILED_FCS_CRC must be dropped (both 802.11 and 802.3) */
    for (int tcase = 0; tcase < 4; tcase++) {
        memset(&skb, 0, sizeof(skb));
        skb.data = skb.storage;
        p = skb.data;
        if (tcase < 2) {
            p[0] = 0x88; p[1] = 0x42;
            memcpy(p + 34, "\xaa\xaa\x03\x00\x00\x00\x08\x00" "DATA", 12);
            skb.len = 46;
            skb.rxcb.flag = (tcase == 0) ? RX_FLAG_MMIC_ERROR : RX_FLAG_FAILED_FCS_CRC;
        } else {
            skb.len = 20;
            skb.rxcb.flag = RX_FLAG_8023 | ((tcase == 2) ? RX_FLAG_MMIC_ERROR : RX_FLAG_FAILED_FCS_CRC);
        }
        unsigned before_others = radio.others;
        linuxkpi_ieee80211_rx(&radio.hw, &skb, NULL, NULL, NULL);
        assert(eth_rx_count == 1 && radio.others == before_others + 1);
    }

    /* 5. P27: 6 GHz excluded from boundary_channels() and lx_scan() even under US regd */
    /* US: 11 channels in 2.4 GHz (ch 12..14 disabled), 27 in 5 GHz, 60 in 6 GHz */
    ch2[11].flags = ch2[12].flags = ch2[13].flags = IEEE80211_CHAN_DISABLED;
    the_radio = &radio;
    struct annibale_sta_channel ch_out[96];
    unsigned ch_count = boundary_channels(ch_out, 96);
    assert(ch_count == 38);
    for (unsigned i = 0; i < ch_count; i++) assert(ch_out[i].frequency < 5925);

    assert(lx_scan(&radio, NULL, 0, false, NULL) == 0);
    assert(last_scan_n_channels == 38);
    for (int i = 0; i < last_scan_n_channels; i++) assert(last_scan_freqs[i] < 5925);

    /* CN: 13 in 2.4 GHz (ch 14 disabled), 13 in 5 GHz, 0 in 6 GHz */
    ch2[11].flags = ch2[12].flags = 0; ch2[13].flags = IEEE80211_CHAN_DISABLED;
    for (int i = 13; i < 27; i++) ch5[i].flags = IEEE80211_CHAN_DISABLED;
    for (int i = 0; i < 60; i++) ch6[i].flags = IEEE80211_CHAN_DISABLED;
    assert(boundary_channels(ch_out, 96) == 26);
    assert(lx_scan(&radio, NULL, 0, false, NULL) == 0 && last_scan_n_channels == 26);

    /* 6. lx_country_applied() state machine */
    struct linuxkpi_ieee80211_regdomain us = { .alpha2 = "US" }, cn = { .alpha2 = "CN" };
    the_radio = NULL;
    assert(!lx_country_applied("CN"));
    the_radio = &radio;
    radio.regd = NULL;
    assert(!lx_country_applied("CN"));
    radio.regd = &us;
    assert(!lx_country_applied("CN") && lx_country_applied("US"));
    radio.regd = &cn;
    radio.applying = 1;
    assert(!lx_country_applied("CN"));
    radio.applying = 0;
    assert(lx_country_applied("CN"));

    /* 7. Apple80211 case 12 (TKIP bit 1) + case 27/207 6 GHz guard */
    uint8_t caps[21] = { 0 };
    struct apple80211req req = { .req_type = 12, .req_len = sizeof(caps), .req_data = caps };
    assert(run_a80211_get(&req) == 0);
    assert((caps[0] & (1u << 1)) != 0); /* APPLE80211_CAP_TKIP */
    assert((caps[0] & (1u << 3)) != 0); /* APPLE80211_CAP_AES_CCM */
    assert((caps[1] & (1u << 6)) != 0); /* APPLE80211_CAP_WPA2 (bit 14) */
    assert((caps[1] & (1u << 5)) == 0); /* APPLE80211_CAP_WPA1 (bit 13) stays 0 */
    assert((caps[9] & (1u << 3)) == 0); /* SAE (bit 75) stays 0 */

    mock_sta_channel_count = 5;
    mock_sta_channels[0] = (struct annibale_sta_channel){ 2412, 0 };
    mock_sta_channels[1] = (struct annibale_sta_channel){ 5180, ANNIBALE_STA_CHANNEL_PASSIVE };
    mock_sta_channels[2] = (struct annibale_sta_channel){ 5935, 0 };
    mock_sta_channels[3] = (struct annibale_sta_channel){ 5955, 0 };
    mock_sta_channels[4] = (struct annibale_sta_channel){ 7115, 0 };
    struct apple80211_channels *c27 = calloc(1, sizeof(*c27));
    req = (struct apple80211req){ .req_type = 27, .req_len = sizeof(*c27), .req_data = c27 };
    assert(run_a80211_get(&req) == 0 && c27->count == 2);
    assert(c27->channels[0].channel == 1 && (c27->channels[0].flags & CHANNEL_2GHZ));
    assert(c27->channels[1].channel == 36 && (c27->channels[1].flags & CHANNEL_5GHZ));
    free(c27);

    struct apple80211_channels_info *c207 = calloc(1, sizeof(*c207));
    req = (struct apple80211req){ .req_type = 207, .req_len = sizeof(*c207), .req_data = c207 };
    assert(run_a80211_get(&req) == 0 && c207->count == 2);
    assert(c207->number[0] == 1 && c207->number[1] == 36 && c207->passive[1] == 1);
    free(c207);

    /* Only 6 GHz channels -> ENXIO */
    mock_sta_channel_count = 1;
    mock_sta_channels[0] = (struct annibale_sta_channel){ 5955, 0 };
    c27 = calloc(1, sizeof(*c27));
    req = (struct apple80211req){ .req_type = 27, .req_len = sizeof(*c27), .req_data = c27 };
    assert(run_a80211_get(&req) == ENXIO);
    free(c27);

    puts("wifi tkip group cipher & 6 GHz scan filter: ok");
    return 0;
}
'''

    with tempfile.TemporaryDirectory() as td:
        src = Path(td) / "test.c"
        exe = Path(td) / "test"
        src.write_text(harness)
        subprocess.run(
            ["clang", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function", "-Wno-unused-parameter",
             "-fsanitize=address,undefined", "-fno-sanitize-recover=all", "-o", str(exe), str(src)],
            check=True,
        )
        subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    main()
