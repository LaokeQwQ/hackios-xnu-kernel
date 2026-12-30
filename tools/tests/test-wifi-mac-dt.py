#!/usr/bin/env python3
"""Host ASan+UBSan test for annibale_wifi_radio_address() DeviceTree fallback in annibale_lx.c."""
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
LX_C = ROOT / "xnu/files/bsd/dev/annibale/annibale_lx.c"


def extract_wifi_addr_fns(src: str) -> str:
    m = re.search(
        r"static bool\nannibale_wifi_mac_valid\(.*?\nbool\nannibale_wifi_radio_address\(.*?\n\}",
        src,
        re.S,
    )
    assert m is not None, "annibale_wifi_radio_address block not found in annibale_lx.c"
    return m.group(0)


def main() -> int:
    src = LX_C.read_text(encoding="utf-8")
    fns = extract_wifi_addr_fns(src)
    harness = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef void *DTEntry;
#define kSuccess 0

static const char *g_boot_mac = NULL;
static bool g_dt_has_chosen = false;
static bool g_dt_has_prop = false;
static uint8_t g_dt_mac[16];
static unsigned int g_dt_len = 0;

static void say(const char *fmt, ...) { (void)fmt; }

static bool PE_parse_boot_arg_str(const char *arg, char *buf, int max_len) {
    if (strcmp(arg, "wifi_mac") != 0 || g_boot_mac == NULL) return false;
    snprintf(buf, (size_t)max_len, "%s", g_boot_mac);
    return true;
}

static int SecureDTLookupEntry(const DTEntry base, const char *path, DTEntry *out) {
    (void)base;
    if (!g_dt_has_chosen || strcmp(path, "/chosen") != 0) return -1;
    *out = (DTEntry)0x1234;
    return kSuccess;
}

static int SecureDTGetProperty(const DTEntry entry, const char *name, const void **prop, unsigned int *size) {
    if (entry != (DTEntry)0x1234 || !g_dt_has_prop || strcmp(name, "mac-address-wifi0") != 0) return -1;
    *prop = g_dt_mac;
    *size = g_dt_len;
    return kSuccess;
}
""" + fns + r"""

int main(void) {
    uint8_t out[6];

    /* 1. Absent boot-arg + absent DT -> false. */
    g_boot_mac = NULL;
    g_dt_has_chosen = false;
    g_dt_has_prop = false;
    assert(!annibale_wifi_radio_address(out));

    /* 2. Absent boot-arg + valid unicast DT /chosen/mac-address-wifi0 -> succeeds. */
    g_dt_has_chosen = true;
    g_dt_has_prop = true;
    const uint8_t dt_ok[6] = { 0x02, 0x11, 0x22, 0x33, 0x44, 0x55 };
    memcpy(g_dt_mac, dt_ok, 6);
    g_dt_len = 6;
    memset(out, 0, sizeof(out));
    assert(annibale_wifi_radio_address(out));
    assert(memcmp(out, dt_ok, 6) == 0);

    /* 3. Valid boot-arg takes priority over DT. */
    g_boot_mac = "02:aa:bb:cc:dd:ee";
    const uint8_t ba_ok[6] = { 0x02, 0xaa, 0xbb, 0xcc, 0xdd, 0xee };
    memset(out, 0, sizeof(out));
    assert(annibale_wifi_radio_address(out));
    assert(memcmp(out, ba_ok, 6) == 0);

    /* 4. Invalid boot-arg falls back to valid DT. */
    g_boot_mac = "ff:ff:ff:ff:ff:ff";
    memset(out, 0, sizeof(out));
    assert(annibale_wifi_radio_address(out));
    assert(memcmp(out, dt_ok, 6) == 0);

    /* 5. Multicast, all-zero, or wrong-length DT rejected. */
    g_boot_mac = NULL;
    const uint8_t dt_mcast[6] = { 0x03, 0x11, 0x22, 0x33, 0x44, 0x55 };
    memcpy(g_dt_mac, dt_mcast, 6);
    assert(!annibale_wifi_radio_address(out));
    memset(g_dt_mac, 0, 6);
    assert(!annibale_wifi_radio_address(out));
    memcpy(g_dt_mac, dt_ok, 6);
    g_dt_len = 5;
    assert(!annibale_wifi_radio_address(out));

    puts("test-wifi-mac-dt: PASS (ASan+UBSan)");
    return 0;
}
"""
    with tempfile.TemporaryDirectory(prefix="wifi-mac-dt-") as td:
        c = Path(td) / "test.c"
        exe = Path(td) / "test"
        c.write_text(harness, encoding="utf-8")
        subprocess.run(
            ["clang", "-std=c11", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
             "-fsanitize=address,undefined", str(c), "-o", str(exe)],
            check=True,
        )
        env = dict(os.environ)
        env.setdefault("ASAN_OPTIONS", "detect_leaks=0")
        subprocess.run([str(exe)], check=True, env=env)
    return 0


if __name__ == "__main__":
    sys.exit(main())
