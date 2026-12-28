#!/usr/bin/env python3
"""Host unit tests for open Wi-Fi (ANNIBALE_STA_OPEN) join, RX, and Apple80211 AUTH_TYPE.

Compiles production functions extracted from:
- wifi/lx/src/lx_join.c (protection, request_elements, station_join, station_leave, boundary_state)
- wifi/lx/src/lx_80211.c (ethernet_received)
- xnu/files/bsd/dev/annibale/annibale_apple80211.c (get() case 2 AUTH_TYPE)
"""
from pathlib import Path
import os
import shlex
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
LX = ROOT / "wifi/lx/src"
BSD = ROOT / "xnu/files/bsd"
TEST = Path(__file__).with_name("annibale-wifi-open.c")
JOIN_PATH = LX / "lx_join.c"
CORE_PATH = LX / "lx_80211.c"
A80211_PATH = BSD / "dev/annibale/annibale_apple80211.c"


def extract_function(text, name):
    marker = "\n" + name + "("
    pos = text.index(marker)
    start = text.rfind("\nstatic ", 0, pos) + 1
    begin = text.index("{", pos)
    depth = 1
    end = begin + 1
    while depth:
        depth += (text[end] == "{") - (text[end] == "}")
        end += 1
    return text[start:end] + "\n"


def extract_auth_case(text):
    start = text.index("\tcase 2: {")
    end = text.index("\tdefault:", start)
    return text[start:end]


def body(src, signature, end):
    start = src.index(signature)
    return src[start:src.index(end, start)]


def check_explicit_policy(hdr, join, bridge, radio):
    worker = (BSD / "dev/annibale/annibale_sta.c").read_text(encoding="utf8")
    with tempfile.TemporaryDirectory() as td:
        d = Path(td)
        exe = d / ("client.exe" if os.name == "nt" else "client")
        flags = shlex.split(os.environ.get("CC", "cc"))
        flags.extend(shlex.split(os.environ.get("CFLAGS", "")))
        # Include the production credential-free intent check, network selection
        # and status flag handling. No radio is used and no network is contacted.
        (d / "structures.inc").write_text(
            body(hdr, "struct lx_heard {", "/* What a management frame") +
            "struct lx_radio { unsigned heard_count; struct lx_heard heard[HEARD_MOST]; "
            "uint8_t want[32], want_length, want_bssid[ETH_ALEN]; "
            "bool collecting_target; struct lx_target target; int security; uint16_t aid; "
            "unsigned answer_length; uint8_t answer_elements[ELEMENTS_MOST]; };\n", encoding="utf8")
        raw = body(bridge, "struct apple80211_assoc {", "/* the SSID and BSSID events")
        get = extract_auth_case(bridge)
        retain = extract_function(worker, "sta_accept_standing_locked")
        rx = body(radio, "/* association response: capabilities", "\n\t} else if (f[0] == 0xd0")
        (d / "boundary.inc").write_text(
            raw + extract_function(bridge, "assoc_26") + extract_function(bridge, "set_join") +
            "static int auth_response(const struct apple80211req *request, struct annibale_sta_state *state) {"
            " int error = ENXIO; switch (2) { " + get + "} return error; }\n" +
            retain + "static void remember_job(int error, struct annibale_sta_join join) { lck_mtx_lock(&sta_lock);"
            " bool save = !error && sta_accept_standing_locked(&join, &standing_checked);"
            " lck_mtx_unlock(&sta_lock); if (save) sta_save_standing(&join); }\n"
            "static int reply(struct lx_radio *radio, uint8_t *f, unsigned length) { unsigned status; int answer;"
            + rx + " return answer; }\n", encoding="utf8")
        subprocess.run([*flags, "-std=c11", "-UNDEBUG", "-Wall", "-Wextra", "-Werror", "-I", str(d),
                        "-I", str(LX), "-I", str(BSD), str(TEST), "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True)

    # Separate wiring checks; a portable policy test alone cannot validate the driver.
    assert "annibale_sta_open_intent(" in bridge
    assert "annibale_sta_reconnectable(" in worker
    assert "lx_open_target(" in join and "lx_open_association(" in radio
    assert "lx_open_request(" in join
    print("PASS: explicit open-network selection, no protected fallback, no automatic restore")


def main():
    join_src = JOIN_PATH.read_text()
    core_src = CORE_PATH.read_text()
    a80211_src = A80211_PATH.read_text()

    hdr = (LX / "lx_80211.h").read_text()
    check_explicit_policy(hdr, join_src, a80211_src, core_src)
    heard = body(hdr, "struct lx_heard {", "/* What a management frame")
    funcs = (
        extract_function(join_src, "request_elements")
        + extract_function(join_src, "protection")
        + extract_function(join_src, "station_leave")
        + '#include "lx_open.h"\n#include "lx_scan_target.inc"\n'
        + extract_function(join_src, "station_join")
        + extract_function(join_src, "boundary_state")
        + extract_function(core_src, "ethernet_received")
    )
    auth_case = extract_auth_case(a80211_src)

    harness = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint64_t u64;
#define ETH_ALEN 6
#define GFP_KERNEL 0
#define NL80211_BAND_2GHZ 0
#define NL80211_BAND_5GHZ 1
#define IEEE80211_CHAN_DISABLED 1
#define IEEE80211_HT_CAP_SUP_WIDTH_20_40 0x0002
#define IEEE80211_HT_CAP_SGI_40 0x0040
#define IEEE80211_HT_CAP_SM_PS 0x000c
#define IEEE80211_HT_CAP_SM_PS_SHIFT 2
#define WLAN_HT_CAP_SM_PS_DISABLED 3
#define IEEE80211_VHT_CAP_SUPP_CHAN_WIDTH_MASK 0x000c
#define IEEE80211_VHT_CAP_SHORT_GI_160 0x0040
#define IEEE80211_VHT_CAP_EXT_NSS_BW_MASK 0x00c0
#define BSS_CHANGED_BSSID 1
#define BSS_CHANGED_ASSOC 2
#define BSS_CHANGED_BEACON_INT 4
#define BSS_CHANGED_ERP_SLOT 8
#define BSS_CHANGED_ERP_PREAMBLE 16
#define BSS_CHANGED_QOS 32
#define IEEE80211_AC_VO 0
#define IEEE80211_AC_VI 1
#define IEEE80211_AC_BE 2
#define IEEE80211_AC_BK 3
#define LX_WPA_NOTHING 0
#define LX_WPA_ANSWER 1
#define LX_WPA_KEYS 2
#define LX_WPA_BAD 3
#define lx_tell(...) ((void)0)
#define printf(...) ((void)0)
#define explicit_bzero(p, n) memset((p), 0, (n))
#define roundup2(x, y) (((x) + ((y) - 1)) & ~((y) - 1))
#define INIT_WORK(w, fn) ((void)(w), (void)(fn))
#define cancel_work_sync(w) ((void)(w))
#define mutex_lock(m) ((void)(m))
#define mutex_unlock(m) ((void)(m))
#define kzalloc(sz, fl) calloc(1, (sz))
#define kfree(p) free(p)

#include <sys/annibale_sta.h>
#ifndef EAUTH
#define EAUTH 900
#endif
enum ieee80211_sta_state { IEEE80211_STA_NOTEXIST, IEEE80211_STA_NONE, IEEE80211_STA_AUTH, IEEE80211_STA_ASSOC, IEEE80211_STA_AUTHORIZED };
enum { ANSWER_NONE, ANSWER_AUTHENTICATED, ANSWER_ASSOCIATED, ANSWER_REFUSED, ANSWER_GONE };

#define ELEMENTS_MOST ANNIBALE_STA_ELEMENTS_MOST
#define HEARD_MOST 8

struct work_struct { int dummy; };
struct mutex { int dummy; };
struct sk_buff { uint8_t data[512]; unsigned len; };
struct ieee80211_bitrate { unsigned bitrate; };
struct ieee80211_ht_cap { bool ht_supported; uint16_t cap; uint8_t ampdu_factor, ampdu_density; uint8_t mcs[16]; };
struct ieee80211_vht_cap { bool vht_supported; uint32_t cap; uint8_t vht_mcs[8]; };
struct ieee80211_supported_band { int n_bitrates; struct ieee80211_bitrate bitrates[12]; struct ieee80211_ht_cap ht_cap; struct ieee80211_vht_cap vht_cap; };
struct linuxkpi_ieee80211_channel { int band; unsigned center_freq; unsigned flags; int max_power; };
struct cfg80211_chan_def { struct linuxkpi_ieee80211_channel *chan; unsigned center_freq1; };
struct ieee80211_chanctx_conf { struct cfg80211_chan_def def, min_def; uint8_t rx_chains_static, rx_chains_dynamic; };
struct wiphy { struct mutex mtx; struct ieee80211_supported_band *bands[2]; };
struct ieee80211_hw { struct wiphy *wiphy; size_t chanctx_data_size, sta_data_size; struct { uint16_t listen_interval; } conf; };
struct ieee80211_bss_conf {
    const uint8_t *bssid; uint16_t beacon_int, assoc_capability; uint8_t dtim_period;
    bool use_short_slot, use_short_preamble; uint32_t basic_rates;
    struct { struct cfg80211_chan_def oper; } chanreq;
    struct ieee80211_chanctx_conf *chanctx_conf;
};
struct ieee80211_vif_cfg { uint8_t ap_addr[6], ssid[32]; unsigned ssid_len; bool assoc, ps; uint16_t aid; };
struct ieee80211_vif { uint8_t addr[6]; struct ieee80211_bss_conf bss_conf; struct ieee80211_vif_cfg cfg; };
struct ieee80211_link_sta {
    uint8_t addr[6]; struct ieee80211_sta *sta;
    uint32_t supp_rates[2]; struct ieee80211_ht_cap ht_cap; struct ieee80211_vht_cap vht_cap; uint8_t rx_nss;
};
struct ieee80211_sta { uint8_t addr[6]; struct ieee80211_link_sta deflink, *link[1]; uint16_t aid; };
struct ieee80211_key_conf { int dummy; };
struct ieee80211_tx_queue_params { uint8_t aifs; uint16_t cw_min, cw_max, txop; bool acm; };
struct ieee80211_ops {
    int (*add_chanctx)(struct ieee80211_hw *, struct ieee80211_chanctx_conf *);
    int (*assign_vif_chanctx)(struct ieee80211_hw *, struct ieee80211_vif *, struct ieee80211_bss_conf *, struct ieee80211_chanctx_conf *);
    void (*unassign_vif_chanctx)(struct ieee80211_hw *, struct ieee80211_vif *, struct ieee80211_bss_conf *, struct ieee80211_chanctx_conf *);
    void (*remove_chanctx)(struct ieee80211_hw *, struct ieee80211_chanctx_conf *);
    int (*conf_tx)(struct ieee80211_hw *, struct ieee80211_vif *, unsigned, uint8_t, const struct ieee80211_tx_queue_params *);
};
''' + heard + r'''
struct lx_wpa {
    uint8_t pmk[32], own[6], peer[6], own_nonce[32], pairwise[16], group[16];
    const uint8_t *rsn; unsigned rsn_length, group_index, group_length;
};
struct lx_radio {
    struct ieee80211_hw hw; struct wiphy *wiphy; const struct ieee80211_ops *ops; struct ieee80211_vif *vif;
    volatile int scan;
    unsigned heard_count; struct lx_heard heard[HEARD_MOST];
    uint8_t want[32], want_length, want_bssid[ETH_ALEN]; bool collecting_target;
    unsigned width; struct lx_target target;
    struct ieee80211_sta *sta; void *sta_memory; struct ieee80211_chanctx_conf *channel;
    volatile int answer; uint16_t answer_status, aid; unsigned answer_length; uint8_t answer_elements[ELEMENTS_MOST];
    uint8_t rsn[24]; struct lx_wpa wpa; volatile int handshake; const char *handshake_why;
    unsigned pending_eapol_len; uint8_t pending_eapol[256];
    struct work_struct group_work, ba_work; volatile uint8_t ba_asked; struct { int dummy; } ba[8];
    int security;
    uint8_t group_cipher;
    struct ieee80211_key_conf *pairwise_key, *group_key;
    volatile bool joined, joining; bool beacon_missed, loss_pending;
    int reached, last_error;
    unsigned sent, sent_lost, received, received_group, rekeys, eapol, beacons;
    int8_t signal, weakest; unsigned long long joined_at;
    void *awdl_proto;
};

static const uint8_t wmm[4] = { 0x00, 0x50, 0xf2, 0x02 };
static const uint8_t no_network[6] = { 0 };
static bool power_save = true;
static struct lx_radio *the_radio;
static struct linuxkpi_ieee80211_channel test_chan = { NL80211_BAND_2GHZ, 2437, 0, 20 };

/* instrumentation */
static unsigned pmk_calls, key_set_calls, handshake_calls, net_input_calls, link_up_calls, link_down_calls;
static uint8_t last_assoc_cap0;
static uint8_t last_assoc_ies[256];
static unsigned last_assoc_ies_len;
static int state_transitions[16][2];
static unsigned state_transition_count;

static bool is_zero_ether_addr(const uint8_t *a) {
    return (a[0] | a[1] | a[2] | a[3] | a[4] | a[5]) == 0;
}
static const uint8_t *lx_element(const uint8_t *ies, unsigned len, uint8_t id) {
    for (unsigned i = 0; i + 2 <= len && i + 2 + ies[i + 1] <= len; i += 2 + ies[i + 1]) {
        if (ies[i] == id) return ies + i;
    }
    return NULL;
}
static const uint8_t *lx_vendor_element(const uint8_t *ies, unsigned len, const uint8_t *oui) {
    (void)ies; (void)len; (void)oui; return NULL;
}
static unsigned lx_channel_of(unsigned f) { return f < 4000 ? (f - 2407) / 5 : (f - 5000) / 5; }
static struct linuxkpi_ieee80211_channel *linuxkpi_ieee80211_get_channel(struct wiphy *w, unsigned f) {
    (void)w; return f == test_chan.center_freq ? &test_chan : NULL;
}
static unsigned linuxkpi_ieee80211_channel_to_frequency(unsigned ch, int band) {
    return band == NL80211_BAND_2GHZ ? 2407 + 5 * ch : 5000 + 5 * ch;
}
static void lx_os_lock(void) {}
static void lx_os_unlock(void) {}
static void lx_os_wakeup(const void *p) { (void)p; }
static void lx_os_sleep(const volatile void *p, unsigned long long ns) { (void)p; (void)ns; }
static unsigned long long lx_os_nanoseconds(void) { return 1000000000ULL; }
static void lx_pause_ms(unsigned ms) { (void)ms; }
static void lx_os_net_link(int up) { if (up) link_up_calls++; else link_down_calls++; }
static void lx_os_net_input(const uint8_t *data, unsigned len) { (void)data; (void)len; net_input_calls++; }
static int lx_station_up(struct lx_radio *r) { (void)r; return 0; }
static int lx_scan(struct lx_radio *r, const uint8_t *n, unsigned l, bool p, const void *w) { (void)r; (void)n; (void)l; (void)p; (void)w; return 0; }
static void lx_wpa_pmk(const uint8_t *p, unsigned pl, const uint8_t *s, unsigned sl, uint8_t *out) {
    (void)p; (void)pl; (void)s; (void)sl; memset(out, 0xaa, 32); pmk_calls++;
}
static unsigned lx_wpa_fingerprint(const uint8_t *pmk) { (void)pmk; return 0x1234; }
static void get_random_bytes(void *b, size_t n) { memset(b, 0x55, n); }
static void lx_handshake_message(struct lx_radio *r, const uint8_t *f, unsigned l) { (void)r; (void)f; (void)l; handshake_calls++; }
static int lx_ath12k_noise_dbm(struct ieee80211_hw *hw, unsigned f) { (void)hw; (void)f; return -95; }
static unsigned lx_ath12k_tx_rate_mbps(struct ieee80211_hw *hw, unsigned f, const uint8_t *a) { (void)hw; (void)f; (void)a; return 72; }
static void ba_handle(struct work_struct *w) { (void)w; }
static void group_rekey(struct work_struct *w) { (void)w; }
static void station_width(struct lx_radio *r, struct linuxkpi_ieee80211_channel *c, struct cfg80211_chan_def *d) {
    r->width = 20; d->chan = c; d->center_freq1 = c->center_freq;
}
static void station_abilities(struct lx_radio *r, const uint8_t *e, unsigned l) { (void)r; (void)e; (void)l; }
static void bss_changed(struct lx_radio *r, u64 what) { (void)r; (void)what; }
static void station_power_save(struct lx_radio *r, bool on) { r->vif->cfg.ps = on; }
static struct ieee80211_key_conf *key_set(struct lx_radio *r, const uint8_t *k, unsigned idx, bool pw, int *err) {
    (void)r; (void)k; (void)idx; (void)pw; key_set_calls++; *err = 0; return (struct ieee80211_key_conf *)calloc(1, sizeof(struct ieee80211_key_conf));
}
static void key_drop(struct lx_radio *r, struct ieee80211_key_conf **c, bool pw) {
    (void)r; (void)pw; free(*c); *c = NULL;
}
static int station_state(struct lx_radio *r, enum ieee80211_sta_state from, enum ieee80211_sta_state to) {
    (void)r;
    if (state_transition_count < 16) {
        state_transitions[state_transition_count][0] = from;
        state_transitions[state_transition_count][1] = to;
        state_transition_count++;
    }
    return 0;
}
static struct sk_buff tx_skb;
static uint8_t last_mgmt_subtype;
static struct sk_buff *lx_frame_new(struct lx_radio *r, unsigned len, uint8_t **bytes) {
    (void)r; memset(&tx_skb, 0, sizeof(tx_skb)); tx_skb.len = len; *bytes = tx_skb.data; return &tx_skb;
}
static uint8_t *lx_management(struct lx_radio *r, uint8_t *frame, uint8_t subtype) {
    (void)r; last_mgmt_subtype = subtype; frame[0] = subtype; return frame + 24;
}
static void skb_trim(struct sk_buff *s, unsigned len) { s->len = len; }
static void lx_frame_send(struct lx_radio *r, struct sk_buff *s) {
    if (last_mgmt_subtype == 0xb0) {
        r->answer = ANSWER_AUTHENTICATED;
    } else if (last_mgmt_subtype == 0x00) {
        last_assoc_cap0 = s->data[24];
        last_assoc_ies_len = s->len - 28;
        memcpy(last_assoc_ies, s->data + 28, last_assoc_ies_len);
        r->aid = 7;
        r->answer_length = 0;
        r->answer = ANSWER_ASSOCIATED;
    }
}
static int answer_wait(struct lx_radio *r, unsigned ms) { (void)ms; return r->answer; }

static int mock_add_chanctx(struct ieee80211_hw *h, struct ieee80211_chanctx_conf *c) { (void)h; (void)c; return 0; }
static int mock_assign_vif(struct ieee80211_hw *h, struct ieee80211_vif *v, struct ieee80211_bss_conf *b, struct ieee80211_chanctx_conf *c) { (void)h; (void)v; (void)b; (void)c; return 0; }
static void mock_unassign_vif(struct ieee80211_hw *h, struct ieee80211_vif *v, struct ieee80211_bss_conf *b, struct ieee80211_chanctx_conf *c) { (void)h; (void)v; (void)b; (void)c; }
static void mock_remove_chanctx(struct ieee80211_hw *h, struct ieee80211_chanctx_conf *c) { (void)h; (void)c; }
static int mock_conf_tx(struct ieee80211_hw *h, struct ieee80211_vif *v, unsigned l, uint8_t ac, const struct ieee80211_tx_queue_params *p) { (void)h; (void)v; (void)l; (void)ac; (void)p; return 0; }
static const struct ieee80211_ops mock_ops = { mock_add_chanctx, mock_assign_vif, mock_unassign_vif, mock_remove_chanctx, mock_conf_tx };

''' + funcs + r'''
struct apple80211req { int32_t req_type; uint32_t req_len; void *req_data; };
static int give(const struct apple80211req *req, const void *data, size_t len) {
    memcpy(req->req_data, data, len < req->req_len ? len : req->req_len);
    return 0;
}
static int check_auth_type_ioctl(const struct annibale_sta_state *state, uint32_t out[4]) {
    struct apple80211req req = { .req_type = 2, .req_len = 16, .req_data = out };
    struct apple80211req *request = &req;
    int error = 0;
    switch (request->req_type) {
''' + auth_case + r'''
    default: error = EOPNOTSUPP; break;
    }
    return error;
}

int main(void) {
    /* 1. protection() matrix */
    struct lx_target open_ap = { .capability = 0x0401 };
    const uint8_t open_ies[] = { 0, 6, 'C', 'a', 'm', 'p', 'u', 's', 1, 2, 0x82, 0x84 };
    memcpy(open_ap.elements, open_ies, sizeof(open_ies));
    open_ap.elements_length = sizeof(open_ies);

    struct lx_target wep_ap = open_ap;
    wep_ap.capability = 0x0411; /* Privacy set, no RSN */

    struct lx_target wpa2_ap = open_ap;
    wpa2_ap.capability = 0x0411;
    const uint8_t rsn_ie[] = { 48, 20, 1, 0, 0x00, 0x0f, 0xac, 4, 1, 0, 0x00, 0x0f, 0xac, 4, 1, 0, 0x00, 0x0f, 0xac, 2, 0, 0 };
    memcpy(wpa2_ap.elements + wpa2_ap.elements_length, rsn_ie, sizeof(rsn_ie));
    wpa2_ap.elements_length += sizeof(rsn_ie);

    unsigned gc = 0;
    assert(protection(&open_ap, ANNIBALE_STA_OPEN, &gc) == NULL);
    assert(protection(&wep_ap, ANNIBALE_STA_OPEN, &gc) != NULL);
    assert(protection(&wpa2_ap, ANNIBALE_STA_OPEN, &gc) != NULL);
    assert(protection(&open_ap, ANNIBALE_STA_WPA2_PSK, &gc) != NULL);
    assert(protection(&wpa2_ap, ANNIBALE_STA_WPA2_PSK, &gc) == NULL && gc == 4);

    /* 2. Full station_join() on ANNIBALE_STA_OPEN */
    struct ieee80211_supported_band band2 = { .n_bitrates = 2, .bitrates = { { 10 }, { 20 } } };
    struct wiphy wiphy = { .bands = { &band2, NULL } };
    struct ieee80211_vif vif = { .addr = { 0x02, 1, 2, 3, 4, 5 } };
    static struct lx_radio radio;
    memset(&radio, 0, sizeof(radio));
    radio.wiphy = &wiphy;
    radio.hw.wiphy = &wiphy;
    radio.ops = &mock_ops;
    radio.vif = &vif;
    radio.heard_count = 1;
    memcpy(radio.heard[0].sender, "\xaa\xbb\xcc\xdd\xee\xff", 6);
    memcpy(radio.heard[0].name, "Campus", 6);
    radio.heard[0].name_length = 6;
    radio.heard[0].frequency = 2437;
    radio.heard[0].capability = 0x0401;
    radio.heard[0].interval = 100;
    radio.heard[0].signal = -52;
    radio.heard[0].elements_length = open_ap.elements_length;
    memcpy(radio.heard[0].elements, open_ap.elements, open_ap.elements_length);
    the_radio = &radio;

    struct annibale_sta_join req = { .ssid = "Campus", .ssid_length = 6, .security = ANNIBALE_STA_OPEN };
    struct annibale_sta_join unset = req;
    unset.security = ANNIBALE_STA_UNSPECIFIED;
    assert(station_join(&radio, &unset) == ENOTSUP && !radio.joined);
    assert(station_join(&radio, &req) == 0);
    assert(radio.joined && radio.security == ANNIBALE_STA_OPEN);
    assert(pmk_calls == 0 && key_set_calls == 0 && link_up_calls == 1);
    assert(radio.pairwise_key == NULL && radio.group_key == NULL);
    assert((last_assoc_cap0 & 0x10) == 0); /* Privacy bit clear in Assoc Req */
    assert(lx_element(last_assoc_ies, last_assoc_ies_len, 48) == NULL); /* No RSN IE */
    assert(state_transition_count == 4);
    assert(state_transitions[0][0] == IEEE80211_STA_NOTEXIST && state_transitions[0][1] == IEEE80211_STA_NONE);
    assert(state_transitions[1][0] == IEEE80211_STA_NONE && state_transitions[1][1] == IEEE80211_STA_AUTH);
    assert(state_transitions[2][0] == IEEE80211_STA_AUTH && state_transitions[2][1] == IEEE80211_STA_ASSOC);
    assert(state_transitions[3][0] == IEEE80211_STA_ASSOC && state_transitions[3][1] == IEEE80211_STA_AUTHORIZED);

    /* 3. Fast path keeps open join when security matches, does NOT keep if security differs */
    assert(station_join(&radio, &req) == 0);
    assert(state_transition_count == 4 && link_up_calls == 2);
    struct annibale_sta_join mismatch = req;
    mismatch.security = ANNIBALE_STA_WPA2_PSK;
    assert(station_join(&radio, &mismatch) == ENOTSUP); /* leaves open, rejects WPA2 on open AP */
    assert(!radio.joined && link_down_calls == 1);

    /* Re-join open for RX and AUTH_TYPE tests */
    assert(station_join(&radio, &req) == 0);
    struct annibale_sta_state st;
    boundary_state(&st);
    assert(st.phase == ANNIBALE_STA_JOINED && st.security == ANNIBALE_STA_OPEN);

    /* 4. ethernet_received() on open network must not invoke 4-way handshake on 0x888e */
    struct sk_buff eapol = { .len = 20 };
    eapol.data[12] = 0x88; eapol.data[13] = 0x8e;
    ethernet_received(&radio, &eapol);
    assert(handshake_calls == 0 && net_input_calls == 1);
    radio.security = ANNIBALE_STA_WPA2_PSK;
    ethernet_received(&radio, &eapol);
    assert(handshake_calls == 1 && net_input_calls == 1);

    /* 5. Apple80211 AUTH_TYPE ioctl */
    uint32_t auth[4] = { 0 };
    st.security = ANNIBALE_STA_OPEN;
    assert(check_auth_type_ioctl(&st, auth) == 0 && auth[0] == 1 && auth[1] == 1 && auth[2] == 0);
    st.security = ANNIBALE_STA_WPA2_PSK;
    assert(check_auth_type_ioctl(&st, auth) == 0 && auth[0] == 1 && auth[1] == 1 && auth[2] == 8);
    st.phase = ANNIBALE_STA_IDLE;
    assert(check_auth_type_ioctl(&st, auth) == ENXIO);

    /* 6. request_elements() emits RSN IE only for WPA2_PSK */
    uint8_t ies_buf[256];
    radio.security = ANNIBALE_STA_OPEN;
    unsigned n_open = request_elements(&radio, ies_buf, 4);
    assert(lx_element(ies_buf, n_open, 48) == NULL);
    radio.security = ANNIBALE_STA_WPA2_PSK;
    unsigned n_wpa = request_elements(&radio, ies_buf, 4);
    assert(lx_element(ies_buf, n_wpa, 48) != NULL && n_wpa == n_open + 22);

    station_leave(&radio);
    return 0;
}
'''

    with tempfile.TemporaryDirectory(prefix="wifi-open-") as d:
        c_path = Path(d) / "wifi_open.c"
        bin_path = Path(d) / "wifi_open"
        c_path.write_text(harness)
        subprocess.run(
            ["clang", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
             "-I", str(BSD), "-I", str(LX), str(c_path), "-o", str(bin_path)],
            check=True,
        )
        subprocess.run([str(bin_path)], check=True)
    print("wifi open: protection, Assoc Req, AUTH_TYPE, RX, and fast-path checks passed")


if __name__ == "__main__":
    main()
