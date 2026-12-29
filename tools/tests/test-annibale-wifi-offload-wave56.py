#!/usr/bin/env python3
"""Host ASan+UBSan test for K90 Wi-Fi Wave-56 scan/BSS cleanup & Wave-60b RX checksum offload."""
import pathlib
import subprocess
import tempfile

ROOT = pathlib.Path(__file__).resolve().parents[2]
ANN_DIR = ROOT / "xnu" / "files" / "bsd" / "dev" / "annibale"
NET_SRC = (ANN_DIR / "annibale_net.c").read_text()

start = NET_SRC.index("static inline void\nannibale_wifi_csum_rx_flags(")
end = NET_SRC.index("\nstatic int\nsysctl_annibale_wifi_phy(", start)
CSUM_FN = NET_SRC[start:end]

TEST_C = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define ETHER_HDR_LEN        14u
#define ETHERTYPE_IP         0x0800u
#define ETHERTYPE_IPV6       0x86ddu
#define IPPROTO_TCP          6u
#define IPPROTO_UDP          17u
#define MBUF_CSUM_DID_IP     0x0001u
#define MBUF_CSUM_IP_GOOD    0x0002u
#define MBUF_CSUM_DID_DATA   0x0004u
#define MBUF_CSUM_PSEUDO_HDR 0x0008u

#include "annibale_apple80211_wave56.inc"
""" + CSUM_FN + r"""

int main(void) {
    /* 1. Wave-56 dwell tuning & power-off purge */
    assert(annibale_wifi_scan_tune_dwell(ANNIBALE_SCAN_TYPE_CACHED, 100u) == 10u);
    assert(annibale_wifi_scan_tune_dwell(ANNIBALE_SCAN_TYPE_ACTIVE, 0u) == ANNIBALE_WIFI_ACTIVE_DWELL_MS);
    assert(annibale_wifi_scan_tune_dwell(ANNIBALE_SCAN_TYPE_ACTIVE, 300u) == ANNIBALE_WIFI_MAX_DWELL_MS);
    assert(annibale_wifi_scan_tune_dwell(ANNIBALE_SCAN_TYPE_PASSIVE, 0u) == 0u);
    assert(annibale_wifi_power_off_purge_needed(false));
    assert(!annibale_wifi_power_off_purge_needed(true));

    /* 2. Wave-56 SCAN_TYPE_CACHED skip_air excluding joined AP */
    const uint8_t joined_bssid[6] = { 0x10, 0x22, 0x33, 0x44, 0x55, 0x66 };
    uint8_t bssids[3][6] = {
        { 0x10, 0x22, 0x33, 0x44, 0x55, 0x66 },
        { 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0x01 },
        { 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0x02 },
    };
    uint32_t ages_stale[3] = { 100u, 150000u, 130000u };
    assert(!annibale_wifi_scan_has_fresh_neighbor(ANNIBALE_SCAN_TYPE_CACHED, 3u, true, joined_bssid, bssids, ages_stale));
    uint32_t ages_fresh[3] = { 100u, 150000u, 5000u };
    assert(annibale_wifi_scan_has_fresh_neighbor(ANNIBALE_SCAN_TYPE_CACHED, 3u, true, joined_bssid, bssids, ages_fresh));
    assert(!annibale_wifi_scan_has_fresh_neighbor(ANNIBALE_SCAN_TYPE_ACTIVE, 3u, true, joined_bssid, bssids, ages_fresh));

    /* 3. Wave-60b RX checksum offload */
    uint8_t v4_tcp[ETHER_HDR_LEN + 20u + 20u] = { 0 };
    v4_tcp[12] = 0x08; v4_tcp[13] = 0x00;
    v4_tcp[14] = 0x45; v4_tcp[14 + 9] = IPPROTO_TCP;
    uint32_t flags = 0, data = 0;
    annibale_wifi_csum_rx_flags(v4_tcp, sizeof(v4_tcp), true, &flags, &data);
    assert(flags == (MBUF_CSUM_DID_IP | MBUF_CSUM_IP_GOOD | MBUF_CSUM_DID_DATA | MBUF_CSUM_PSEUDO_HDR));
    assert(data == 0xffffu);

    /* Disabled offload returns 0 */
    annibale_wifi_csum_rx_flags(v4_tcp, sizeof(v4_tcp), false, &flags, &data);
    assert(flags == 0u && data == 0u);

    /* Fragmented IPv4 returns 0 */
    v4_tcp[14 + 6] = 0x20;
    annibale_wifi_csum_rx_flags(v4_tcp, sizeof(v4_tcp), true, &flags, &data);
    assert(flags == 0u);

    /* IPv6 UDP returns DATA_VALID | PSEUDO_HDR */
    uint8_t v6_udp[ETHER_HDR_LEN + 40u + 8u] = { 0 };
    v6_udp[12] = 0x86; v6_udp[13] = 0xdd;
    v6_udp[14 + 6] = IPPROTO_UDP;
    annibale_wifi_csum_rx_flags(v6_udp, sizeof(v6_udp), true, &flags, &data);
    assert(flags == (MBUF_CSUM_DID_DATA | MBUF_CSUM_PSEUDO_HDR) && data == 0xffffu);

    printf("test-annibale-wifi-offload-wave56: PASS\n");
    return 0;
}
"""

def main():
    with tempfile.TemporaryDirectory() as tmp:
        src = pathlib.Path(tmp) / "test.c"
        src.write_text(TEST_C)
        for cc in ["clang", "gcc"]:
            bin_path = pathlib.Path(tmp) / f"test_{cc}"
            subprocess.run([cc, "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
                            "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                            "-I", str(ANN_DIR), str(src), "-o", str(bin_path)], check=True)
            subprocess.run([str(bin_path)], check=True)

if __name__ == "__main__":
    main()
