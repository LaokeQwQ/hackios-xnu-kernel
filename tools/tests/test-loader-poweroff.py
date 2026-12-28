#!/usr/bin/env python3
"""Run the production halt/return and menu dispatch paths against synthetic firmware.

The test never opens a device. IRQ restoration, timeouts and UI rendering are
covered by test-loader-lifecycle.py, test-loader-residency.py and test_boot_safety.py.
"""

import argparse
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]


def cut(source, start, end):
    pos = source.index(start)
    return source[pos:source.index(end, pos)]


def function(source, name):
    pos = source.index("\n" + name + "(")
    start = source.rindex("\nstatic ", 0, pos)
    return source[start:source.index("\n}\n", pos) + 3]


def harness():
    def read(path):
        return (ROOT / path).read_text(encoding="utf-8")

    base = read("xnuloader/loader_01_base_log_dt.inc")
    run = read("xnuloader/loader_05_layout_run_kernel.inc")
    usb = read("xnuloader/loader_06_usb_entry.inc")
    pe = read("xnu/files/iokit/Kernel/GenericARMPE.cpp")
    ret = read("xnu/files/osfmk/arm64/loader_return.c")
    patch = read("xnu26/patches/42-osfmk%arm64%machine_routines.c.patch")
    macros = re.findall(r"^#define (?:LOADER_INTENT_\w+|LOADER_RETURN_DEVICE_HELD|"
                        r"PSCI_SYSTEM_OFF|CHECKPOINT_SELFTEST)\s+\S+", base, re.M)
    assert len(macros) == 7
    for line in macros:
        if "LOADER_INTENT_" in line:
            other = re.search(r"^#define " + line.split()[1] + r"\s+\S+", ret, re.M)
            assert other and other.group().split() == line.split()
    # PEHaltRestart may return without calling the platform expert. Exercise
    # the additional statements from this exact hunk, not a model of the intent.
    fall = cut(patch, " \t\tPEHaltRestart(kPEHaltCPU);", " \twhile (1) {")
    fallback = "\n".join(line[1:] for line in fall.splitlines() if line.startswith("+"))
    assert fallback
    pieces = {
        "macros": "\n".join(macros),
        "functions": "".join(function(base, n) for n in ("print", "compose_logs",
                                                           "write_logs", "flush_log"))
                     + function(run, "set_result"),
        "guest": cut(ret, "void\nloader_return_for(bool poweroff)", "\n/* A person held")
                 + cut(ret, "void\nloader_return_by_gesture(void)", "\n/* Bring-up aid")
                 + "static int " + cut(pe, "GenericARMPE::haltRestart(unsigned int type)",
                                       "\n}\n").replace("GenericARMPE::", "") + "\n}\n",
        "fallback": fallback,
        "clear": cut(run, "\tstruct payload_info pi;\n\n", "\tif (!parse_payload(&pi, 1)")
                 .split(";", 1)[1],
        "result": cut(run, "\t/* LC-RESULT-BEGIN", "\n\tif (usb_handed_off &&"),
        "menu": cut(usb, "\tif (menu_choice == MENU_CHOICE_IOS && have_payload && !pi.usb_mode)",
                    "\n\tif (USB != NULL || usb_start())"),
        "host": cut(usb, "\t\t\tusb_run_requested = 1;", "\n\t\t\tif (!ok)"),
    }
    source = FIXTURE
    for key, code in pieces.items():
        tag = "/*@" + key + "*/"
        assert source.count(tag) == 1
        source = source.replace(tag, code)
    return source


FIXTURE = r"""
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <string.h>
#include <setjmp.h>

#define CHECK(expr) do { if (!(expr)) { fprintf(stderr, "FAIL %s\n", #expr); exit(1); } } while (0)
/*@macros*/
enum { kPEHaltCPU, kPERestartCPU, kPEUPSDelayHaltCPU, kPEPanicSync, kPEPagingOff, kPEPanicBegin,
       kPEPanicEnd, kPEPanicDiagnosticsDone, kPEPanicDiagnosticsInProgress };
enum { CTX_ELR, CTX_ESR, CTX_LOG_PA, CTX_LOG_LEN, CTX_FAR, CTX_LR, CTX_KSP };
enum { OFF = 1, RESET, FALLBACK, HALT };
static uint64_t loader_ctx[7], loader_return_intent, kernel_return_intent, reason;
static int kernel_resources_held, firmware_fault, active_watch, skip_ufs_arbitration, hc_log_skips;
static int usb_connected, usb_run_requested, usb_menu_interrupted, boot_fallback_stay;
static char log_buf[32768], out_buf[2 << 20], ktext[65536], block_buffer[1], last_result[64];
static const char *staged_data;
static uint64_t staged_len;
static uint32_t log_len;
static int queries, off_calls, no_return, blanks, guest_calls;
static int64_t status_code;
static int usb_handed_off, usb_run_reply_ok;
static jmp_buf event;
typedef uint64_t efi_status;
typedef struct bio {
    struct { unsigned block_size, media_id; } *media;
    efi_status (*read_blocks)(struct bio *, unsigned, unsigned, uint64_t, void *);
    efi_status (*write_blocks)(struct bio *, unsigned, unsigned, uint64_t, void *);
    void (*flush_blocks)(struct bio *);
} efi_block_io;
#define EFI_ERROR(x) ((x) != 0)
static efi_block_io *find_log_partition(void) { queries++; return NULL; }
static int hc_list_is_uefis(void) { CHECK(0); return 0; }
static void hc_print_state(const char *s) { (void)s; CHECK(0); }
static void put_char(char c) { if (log_len < sizeof(log_buf) - 1) log_buf[log_len++] = c; }
/*@functions*/
static void loader_return(void) { guest_calls++; }
static void annibale_usb_graceful_quiesce(void) {}
static void hv_wdt_pet_NOW(void) {}
static void MiniIOMobileFramebufferPowerOff(void) { blanks++; }
#define kprintf print
/*@guest*/
static void platform_returned(int reboot) {
    /*@fallback*/
}
static void boot_fallback_enter(void) { longjmp(event, FALLBACK); }
static void reboot(void) { longjmp(event, RESET); }
/* The physical USB/PON decision and firmware are covered separately by
 * test-loader-poweroff-log and test-annibale-pon-poweroff. Exercise the
 * actual menu here with a non-returning poweroff or a returned status. */
static int loader_handle_poweroff(void) {
    off_calls++;
    if (usb_connected && !usb_handed_off) {
        set_result("poweroff-usb", 0, 0);
        return 1;
    }
    if (no_return) longjmp(event, OFF);
    set_result("poweroff-failed", (uint64_t)status_code, 0);
    return 0;
}
static void loader_poweroff_halt(void) { longjmp(event, HALT); }
static int run_kernel(int have_cp, uint64_t checkpoint) {
    (void)have_cp;
    uint64_t slide = 0;
    /*@clear*/
    loader_ctx[CTX_ELR] = loader_return_intent;
    loader_ctx[CTX_LOG_PA] = (uint64_t)(uintptr_t)ktext;
    loader_ctx[CTX_LOG_LEN] = sizeof(ktext);
    /*@result*/
    return 1;
}
static void menu(void) {
    enum { MENU_CHOICE_IOS, menu_choice = MENU_CHOICE_IOS, have_payload = 1 };
    struct { int usb_mode; } pi = { 0 };
    /*@menu*/
}
static void host(void) {
    int have_cp = 0, cp = 0;
    /*@host*/
    CHECK(ok && !usb_run_requested && !usb_menu_interrupted);
}
static void reset_case(void) {
    usb_connected = 1;
    usb_handed_off = 0;
    usb_menu_interrupted = 1;
    queries = off_calls = no_return = blanks = guest_calls = boot_fallback_stay = 0;
    loader_return_intent = log_len = reason = kernel_resources_held = 0;
    kernel_return_intent = LOADER_INTENT_RESTART; /* previous run must not leak */
    status_code = -3;
    flush_log(); /* old stage must be replaced with this run's log */
    queries = 0;
}
static int dispatch(void) {
    int end = setjmp(event);
    if (!end) menu();
    return end;
}
static void power(int fallback, int held, int cable, int result) {
    reset_case();
    if (fallback) platform_returned(0); else haltRestart(kPEHaltCPU);
    CHECK(guest_calls == 1 && blanks == fallback);
    kernel_resources_held = held;
    if (held) { reason = 3; loader_ctx[CTX_ESR] = 4; }
    usb_connected = cable != 0;
    usb_handed_off = cable == 2;
    no_return = result == 1;
    status_code = result;
    int host = usb_connected && !usb_handed_off;
    CHECK(dispatch() == (host ? FALLBACK : no_return ? OFF : HALT));
    CHECK(off_calls == 1 && boot_fallback_stay == host);
    if (host) {
        /* No second flush may destroy the only copy of the terminal log. */
        CHECK(queries == !held);
        CHECK(staged_data == out_buf && staged_len > sizeof(ktext));
        CHECK(log_len == sizeof(log_buf) - 1 && out_buf[staged_len] == 0);
        CHECK(strstr(out_buf, "TAIL\n== END OF LOG ==\n"));
        CHECK(!strcmp(last_result, "poweroff-usb 0 0"));
    } else if (!no_return) {
        CHECK(!strcmp(last_result, result ? "poweroff-failed 18446744073709551613 0" : "poweroff-failed 0 0"));
    }
}
int main(void) {
    memset(ktext, 's', sizeof(ktext));
    memcpy(ktext + sizeof(ktext) - 4, "TAIL", 4);
    for (int f = 0; f < 2; f++) {
        for (int h = 0; h < 2; h++) {
            for (int c = 0; c < 3; c++) {
                power(f, h, c, 1); power(f, h, c, 0); power(f, h, c, -3);
            }
        }
        reset_case();
        if (f) platform_returned(1); else haltRestart(kPERestartCPU);
        CHECK(dispatch() == RESET && !off_calls && blanks == f);
    }
    reset_case(); haltRestart(kPEUPSDelayHaltCPU);
    CHECK(dispatch() == FALLBACK && off_calls == 1);
    reset_case(); loader_return_by_gesture();
    CHECK(dispatch() == FALLBACK && boot_fallback_stay && !off_calls);
    for (int r = 1; r <= 2; r++) {
        reset_case(); reason = r; haltRestart(kPEHaltCPU);
        CHECK(dispatch() == FALLBACK && !off_calls && !kernel_return_intent);
    }
    reset_case(); loader_return_intent = LOADER_INTENT_MAGIC | 127;
    CHECK(dispatch() == FALLBACK && !off_calls && !kernel_return_intent);
    CHECK(!strstr(out_buf, "asked to restart") && strstr(out_buf, "unknown kernel return intent"));
    reset_case(); loader_return_intent = 1;
    CHECK(dispatch() == FALLBACK && !off_calls && !kernel_return_intent);
    reset_case(); haltRestart(kPEHaltCPU); host();
    CHECK(!off_calls && kernel_return_intent == LOADER_INTENT_POWEROFF);
    reset_case(); haltRestart(kPERestartCPU); host();
    CHECK(!off_calls && kernel_return_intent == LOADER_INTENT_RESTART);
    return 0;
}
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mutations", action="store_true")
    parser.add_argument("--sanitize", action="store_true")
    args = parser.parse_args()
    cc = os.environ.get("CC") or shutil.which("cc") or "gcc"
    flags = ["-std=c11", "-Wall", "-Wextra", "-Werror", "-O1"]
    if args.sanitize:
        flags.append("-fsanitize=address,undefined")
    source = harness()
    with tempfile.TemporaryDirectory(prefix="loader-poweroff-") as directory:
        path = Path(directory)
        program = path / ("poweroff.exe" if os.name == "nt" else "poweroff")
        src = path / "test.c"

        def check(code, expected=None):
            src.write_text(code, encoding="utf-8")
            subprocess.run([cc, *flags, str(src), "-o", str(program)], check=True, timeout=45)
            result = subprocess.run([str(program)], capture_output=True, text=True, timeout=15)
            if expected is None:
                assert result.returncode == 0 and not result.stderr, result.stderr
            else:
                assert result.returncode == 1 and "FAIL " + expected in result.stderr, result.stderr

        check(source)
        print("PASS: 36 shutdown paths, restart, gesture, invalid returns, USB handoff and log preservation")
        if args.mutations:
            cases = [
                ("loader_return_for(!reboot);", "(void)reboot; loader_return();", "dispatch() =="),
                ("if (!usb_connected || usb_handed_off) {", "if (1) {", "queries == !held"),
                ("loader_poweroff_halt();", "reboot(); loader_poweroff_halt();", "dispatch() =="),
                ("kernel_return_intent = 0;", "", "dispatch() =="),
            ]
            for old, new, failure in cases:
                assert source.count(old) == 1, old
                check(source.replace(old, new), failure)
            print(f"PASS: {len(cases)} negative controls")


if __name__ == "__main__":
    main()
