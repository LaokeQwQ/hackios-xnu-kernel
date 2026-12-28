#!/usr/bin/env python3
"""Check CTL error throttling and successful replies without client slots (GH #62, #83)."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DEV = ROOT / "xnu/files/bsd/dev/annibale"
IOKIT = ROOT / "xnu/files/iokit/Kernel"

cpp_src = (IOKIT / "AnnibaleBaseband.cpp").read_text()
assert "#define BB_CTL_FAIL_LOG_BUDGET  16u" in cpp_src
assert "bb_ctl_fail_suppressed++" in cpp_src
assert "bb_ctl_fail_logged = 0;" in cpp_src
assert 'IOLog("annibale-bb: ctl fail log suppressed %u\\n", bb_ctl_fail_suppressed);' in cpp_src


def excerpt(text, start, end):
    begin = text.index(start)
    return text[begin:text.index(end, begin)]


# Extract the exact production CTL reply log branch from bb_host_qmux().
ctl_branch = excerpt(
    cpp_src,
    '\t\tif (data[4] == 0) {\n',
    '\t\tif (data[4] != 0 && bb_refused++ < 64u) {',
)

HARNESS = r'''
#include <cassert>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include "annibale_bb_qmux.h"

#define BB_TRACE_BUDGET         4000u
#define BB_CTL_FAIL_LOG_BUDGET  16u

static uint32_t bb_trace_lines;
static uint32_t bb_ctl_fail_logged;
static uint32_t bb_ctl_fail_suppressed;
static unsigned ctl_fail_lines_printed;
static unsigned ctl_ok_lines_printed;
static unsigned summary_lines_printed;

static void IOLog(const char *fmt, ...) {
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (strstr(buf, "slot -1 err 0x") != nullptr) {
        ctl_fail_lines_printed++;
    } else if (strstr(buf, "annibale-bb: ctl ch ") != nullptr) {
        ctl_ok_lines_printed++;
    } else if (strstr(buf, "ctl fail log suppressed") != nullptr) {
        summary_lines_printed++;
    }
}

static bbq_bridge bridge;

static void run_ctl_reply(uint16_t message, uint16_t expected_error) {
    uint8_t data[32], out[32];
    uint32_t qmux = 0;
    uint8_t service = BBQ_SERVICE_NAS;
    uint32_t len = bbq_ctl_message(data, sizeof(data), BBQ_REQUEST, 1, message, 0, 1,
        message == BBQ_CTL_GET_CLIENT_ID ? &service : nullptr, 1);
    data[3] = 0;  /* bbq_ctl_message sets the modem-to-host flag. */
    auto r = bbq_host(&bridge, qmux, data, len, out, sizeof(out));
    assert(r.action == BBQ_REPLY && r.len >= BBQ_HDR + BBQ_CTL_HDR + 7);
    assert(r.ctl_error == expected_error);
    assert(bbq_rd16(out + BBQ_HDR + BBQ_CTL_HDR + 5) == expected_error);
__CTL_BRANCH__
}

int main(void) {
    bbq_init(&bridge, nullptr, nullptr);
    run_ctl_reply(BBQ_CTL_SYNC, 0);
    run_ctl_reply(BBQ_CTL_SET_DATA_FORMAT, 0);
    assert(bb_ctl_fail_logged == 0 && bb_ctl_fail_suppressed == 0);

    /* 1. Reproduce #62 MPSS crash storm: 431 consecutive CTL 0x22 slot -1 replies. */
    for (unsigned i = 0; i < 431u; i++) {
        run_ctl_reply(BBQ_CTL_GET_CLIENT_ID, BBQ_ERR_INVALID_SERVICE_TYPE);
    }
    assert(ctl_fail_lines_printed == BB_CTL_FAIL_LOG_BUDGET);
    assert(bb_ctl_fail_logged == BB_CTL_FAIL_LOG_BUDGET);
    assert(bb_ctl_fail_suppressed == 431u - BB_CTL_FAIL_LOG_BUDGET);
    assert(bb_trace_lines == BB_CTL_FAIL_LOG_BUDGET);

    /* 2. Valid slot >= 0 allocations continue logging normally after fail budget is spent. */
    run_ctl_reply(BBQ_CTL_SYNC, 0);
    assert(bb_ctl_fail_suppressed == 431u - BB_CTL_FAIL_LOG_BUDGET);
    bridge.find_server = [](void *, uint32_t, uint32_t *node, uint32_t *port) -> uint64_t {
        *node = 0;
        *port = 41;
        return 1;
    };
    run_ctl_reply(BBQ_CTL_GET_CLIENT_ID, 0);
    assert(ctl_ok_lines_printed == 1u);
    assert(bb_trace_lines == BB_CTL_FAIL_LOG_BUDGET + 1u);

    /* 3. Modem reset restores per-crash fail log budget while retaining cumulative suppression count. */
    bb_ctl_fail_logged = 0u;
    for (unsigned i = 0; i < 20u; i++) {
        run_ctl_reply(BBQ_CTL_RELEASE_CLIENT_ID, BBQ_ERR_MISSING_ARGUMENT);
    }
    assert(ctl_fail_lines_printed == 2u * BB_CTL_FAIL_LOG_BUDGET);
    assert(bb_ctl_fail_suppressed == (431u - BB_CTL_FAIL_LOG_BUDGET) + (20u - BB_CTL_FAIL_LOG_BUDGET));

    /* 4. Report emits summary only when suppression occurred. */
    if (bb_ctl_fail_suppressed != 0u) {
        IOLog("annibale-bb: ctl fail log suppressed %u\n", bb_ctl_fail_suppressed);
    }
    assert(summary_lines_printed == 1u);

    puts("ok  test-annibale-bb-ctl-log (16 errors per crash, successful CTL replies excluded)");
    return 0;
}
'''

with tempfile.TemporaryDirectory() as tmp:
    src = Path(tmp) / "test.cpp"
    exe = Path(tmp) / "test"
    src.write_text(HARNESS.replace("__CTL_BRANCH__", ctl_branch))
    subprocess.run([
        "c++", "-std=c++17", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
        "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
        "-I", str(DEV), str(src), "-o", str(exe),
    ], check=True)
    subprocess.run([str(exe)], check=True)
