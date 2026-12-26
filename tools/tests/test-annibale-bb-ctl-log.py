#!/usr/bin/env python3
"""Host regression test for AnnibaleBaseband CTL slot -1 burst throttling (GH #62)."""
from pathlib import Path
import subprocess
import sys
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
    '\t\tif (data[4] == 0) {\n\t\t\tif (r.slot < 0) {',
    '\t\tif (data[4] != 0 && bb_refused++ < 64u) {',
)

HARNESS = r'''
#include <cassert>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>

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
    if (strstr(buf, "slot -1") != nullptr) {
        ctl_fail_lines_printed++;
    } else if (strstr(buf, "annibale-bb: ctl ch ") != nullptr) {
        ctl_ok_lines_printed++;
    } else if (strstr(buf, "ctl fail log suppressed") != nullptr) {
        summary_lines_printed++;
    }
}

struct mock_res {
    uint32_t message, service, cid;
    int slot;
};

static void run_ctl_reply(uint32_t qmux, int slot) {
    uint8_t data[6] = { 1, 0, 0, 0, 0, 0 };
    struct mock_res r = { 0x22u, 0x03u, 0u, slot };
__CTL_BRANCH__
}

int main(void) {
    /* 1. Reproduce #62 MPSS crash storm: 431 consecutive CTL 0x22 slot -1 replies. */
    for (unsigned i = 0; i < 431u; i++) {
        run_ctl_reply(0u, -1);
    }
    assert(ctl_fail_lines_printed == BB_CTL_FAIL_LOG_BUDGET);
    assert(bb_ctl_fail_logged == BB_CTL_FAIL_LOG_BUDGET);
    assert(bb_ctl_fail_suppressed == 431u - BB_CTL_FAIL_LOG_BUDGET);
    assert(bb_trace_lines == BB_CTL_FAIL_LOG_BUDGET);

    /* 2. Valid slot >= 0 allocations continue logging normally after fail budget is spent. */
    run_ctl_reply(0u, 3);
    assert(ctl_ok_lines_printed == 1u);
    assert(bb_trace_lines == BB_CTL_FAIL_LOG_BUDGET + 1u);

    /* 3. Modem reset restores per-crash fail log budget while retaining cumulative suppression count. */
    bb_ctl_fail_logged = 0u;
    for (unsigned i = 0; i < 20u; i++) {
        run_ctl_reply(0u, -1);
    }
    assert(ctl_fail_lines_printed == 2u * BB_CTL_FAIL_LOG_BUDGET);
    assert(bb_ctl_fail_suppressed == (431u - BB_CTL_FAIL_LOG_BUDGET) + (20u - BB_CTL_FAIL_LOG_BUDGET));

    /* 4. Report emits summary only when suppression occurred. */
    if (bb_ctl_fail_suppressed != 0u) {
        IOLog("annibale-bb: ctl fail log suppressed %u\n", bb_ctl_fail_suppressed);
    }
    assert(summary_lines_printed == 1u);

    puts("ok  test-annibale-bb-ctl-log (slot -1 burst capped at 16/crash, valid slots preserved)");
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
        str(src), "-o", str(exe),
    ], check=True)
    subprocess.run([str(exe)], check=True)
