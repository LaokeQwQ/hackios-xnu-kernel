#!/usr/bin/env python3
"""Run the K90 client open-network policy and station dispatch offline."""
from pathlib import Path
import os
import shlex
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
LX = ROOT / "wifi/lx/src"
BSD = ROOT / "xnu/files/bsd"
TEST = Path(__file__).with_name("annibale-wifi-open.c")
join = (LX / "lx_join.c").read_text(encoding="utf8")
bridge = (BSD / "dev/annibale/annibale_apple80211.c").read_text(encoding="utf8")
worker = (BSD / "dev/annibale/annibale_sta.c").read_text(encoding="utf8")
radio = (LX / "lx_80211.c").read_text(encoding="utf8")


def body(src, signature, end):
    start = src.index(signature)
    return src[start:src.index(end, start)]


with tempfile.TemporaryDirectory() as td:
    d = Path(td)
    exe = d / ("client.exe" if os.name == "nt" else "client")
    flags = shlex.split(os.environ.get("CC", "cc"))
    flags.extend(shlex.split(os.environ.get("CFLAGS", "")))
    # Include the production credential-free intent check, network selection
    # and status flag handling. No radio is used and no network is contacted.
    hdr = (LX / "lx_80211.h").read_text(encoding="utf8")
    (d / "structures.inc").write_text(
        body(hdr, "struct lx_heard {", "/* What a management frame") +
        "struct lx_radio { unsigned heard_count; struct lx_heard heard[HEARD_MOST]; "
        "uint8_t want[32], want_length, want_bssid[ETH_ALEN]; "
        "bool collecting_target; struct lx_target target; bool open_network; uint16_t aid; "
        "unsigned answer_length; uint8_t answer_elements[ELEMENTS_MOST]; };\n", encoding="utf8")
    begin = join.index("static int\nstation_find_target(")
    (d / "selection.inc").write_text(join[begin:join.index("\n}", begin) + 2] + "\n", encoding="utf8")
    def extract(text, name):
        start = text.index("\n" + name + "(")
        return text[text.rindex("\n", 0, start) + 1:text.index("\n}", start) + 2] + "\n"

    raw = body(bridge, "struct apple80211_assoc {", "/* the SSID and BSSID events")
    get = body(bridge, "case 2: {", "\n\tdefault:")
    retain = body(worker, "/* A late disk restore", "bzero(&join, sizeof(join));")
    rx = body(radio, "/* association response: capabilities", "\n\t} else if (f[0] == 0xd0")
    (d / "boundary.inc").write_text(
        raw + extract(bridge, "assoc_26") + extract(bridge, "set_join") +
        "static int auth_response(const struct apple80211req *request, struct annibale_sta_state *state) {"
        " int error = ENXIO; switch (2) { " + get + "} return error; }\n" +
        "static void remember_job(int error, struct annibale_sta_join join) { lck_mtx_lock(&sta_lock);"
        + retain + "}\n"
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
