#!/usr/bin/env python3
"""Check the staged kernel log across the one-shot loader's poweroff fallback."""
from pathlib import Path
import subprocess
import tempfile

LOADER = Path(__file__).resolve().parents[2] / "xnuloader"
base = (LOADER / "loader_01_base_log_dt.inc").read_text()
entry = (LOADER / "loader_06_usb_entry.inc").read_text()
power = (LOADER / "loader_poweroff_private.h").read_text()


def section(text, begin, end):
    start = text.index(begin)
    return text[start:text.index(end, start)]


# Run the loader's staging and console echo on a mock board with no log partition.
source = r"""
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "efi.h"
#include "../xnu/files/bsd/dev/annibale/annibale_pon_poweroff.h"
static efi_system_table table, *ST = &table;
static int kernel_resources_held, firmware_fault, active_watch, hc_log_skips;
static int skip_ufs_arbitration, usb_connected = 1, usb_handed_off = 0;
static efi_block_io *find_log_partition(void) { return NULL; }
static int hc_list_is_uefis(void) { return 1; }
static void hc_print_state(const char *when) { (void)when; }
static const char *result;
static void set_result(const char *name, uint64_t a, uint64_t b) { (void)a; (void)b; result = name; }
#define psci_call(...) 0
#define smc_call(...) 0
"""
source += section(base, "static char log_buf[", "void *\nmemset(")
source += section(base, "static int screen_quiet;", "#define READ_SYSREG")
source += section(base, "static char out_buf[", "static int hc_list_is_uefis(void);")
source += section(base, "static void\nwrite_logs(", "/* LC-WRITE-END")
source += section(base, "static void\nflush_log(", "\n}") + "\n}\n"
source += section(base, "#define LOADER_INTENT_POWEROFF", "#define LOADER_INTENT_GESTURE")
source += section(power, "static int\nloader_poweroff_execute(", "static int\nloader_handle_poweroff(")
source += r"""
static int loader_handle_poweroff(void) { return loader_poweroff_execute(usb_connected && !usb_handed_off, NULL, 0xff); }
static void loader_poweroff_halt(void) { assert(0); }
static void reboot(void) { assert(0); }
static void poweroff(void) {
    unsigned kernel_return_intent = LOADER_INTENT_POWEROFF;
"""
source += section(entry, "if (kernel_return_intent == LOADER_INTENT_RESTART)",
                  "boot_fallback_stay = kernel_return_intent")
source += r"""
}

static void check(size_t len) {
    static char kernel[1792 * 1024], saved[sizeof(out_buf)];
    static const char tail[] = "last kernel line\n";
    memset(kernel, 'k', len);
    memcpy(kernel + len - sizeof(tail) + 1, tail, sizeof(tail) - 1);
    log_len = 0;
    result = NULL;
    print("iOS asked to power off\n");
    write_logs(kernel, len);
    assert(strstr(staged_data, tail) != NULL);
    uint64_t before = staged_len;
    memcpy(saved, staged_data, before);
    poweroff();
    assert(result && strcmp(result, "poweroff-usb") == 0);
    printf("kernel=%zu staged=%llu -> %llu\n", len, (unsigned long long)before,
           (unsigned long long)staged_len);
    assert(staged_len == before && memcmp(staged_data, saved, before) == 0);
}
int main(void) {
    check(64);
    check(65536);
    kernel_resources_held = 1;
    check(1792 * 1024);
    return 0;
}
"""

with tempfile.TemporaryDirectory(prefix="loader-poweroff-log-") as tmp:
    path = Path(tmp) / "test.c"
    path.write_text(source)
    exe = path.with_suffix("")
    subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
                    "-fno-sanitize-recover=all", "-I", str(LOADER), str(path), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
