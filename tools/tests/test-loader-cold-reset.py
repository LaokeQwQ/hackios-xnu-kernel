#!/usr/bin/env python3
"""Host ASan+UBSan C11 test for xnuloader clean cold-reset and PON HARD_RESET config."""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
LOADER_SURVEY = ROOT / "xnuloader/loader_02_platform_cpu_ufs_survey.inc"
LOADER_POFF = ROOT / "xnuloader/loader_poweroff_private.h"
LOADER_USB = ROOT / "xnuloader/loader_06_usb_entry.inc"


def main():
    survey_src = LOADER_SURVEY.read_text()
    poff_src = LOADER_POFF.read_text()
    usb_src = LOADER_USB.read_text()

    for path, text in ((LOADER_SURVEY, survey_src), (LOADER_POFF, poff_src), (LOADER_USB, usb_src)):
        assert "\r\n" not in text, f"{path} must use LF line endings"
        assert len(text.splitlines()) <= 1200, f"{path} exceeds 1200 lines"

    m_reboot = re.search(r"static void loader_prepare_cold_reset\(void\);\n\nstatic void\nreboot\(void\)\n\{.*?\n\}", survey_src, re.S)
    assert m_reboot is not None, "reboot() not found in loader_02_platform_cpu_ufs_survey.inc"
    m_prep = re.search(r"static void\nloader_prepare_cold_reset\(void\)\n\{.*?\n\}", poff_src, re.S)
    assert m_prep is not None, "loader_prepare_cold_reset() not found in loader_poweroff_private.h"

    assert "if (lk_reboot || kernel_resources_held || firmware_fault || !hc_take_back(\"before the reset\"))" in usb_src
    assert "loader_prepare_cold_reset();" in usb_src

    # Replace infinite halt loops with setjmp escape so host test can verify all branches.
    reboot_fn = re.sub(
        r"for \(;;\) \{\s*\}", "longjmp(halt_env, 1);", m_reboot.group(0)
    ).replace('__asm__ volatile ("msr daifset, #0xf");', "irqs_masked++;")

    c_src = r"""
#include <assert.h>
#include <setjmp.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "annibale_pon_poweroff.h"

static jmp_buf halt_env;
static struct { uint64_t fb_base; } platform_annibale = { 0xfc800000ULL };
static struct { uint64_t fb_base; } platform_other = { 0x40000000ULL };
static const void *PLAT;
static struct { uint64_t base; } SCREEN = { 0xfc800000ULL };
static int kernel_resources_held, firmware_fault, take_back_ok = 1;
static int flushes, psci_resets, efi_resets, irqs_masked, reset_returns;
static uint8_t pon_ctl = 0x11, pon_ctl2 = 0x80;
static int pon_chan = 3;

struct loader_spmi_pon_ctx { int channel; };
static int loader_spmi_find_pon_hlos(uint8_t *owner_out) { *owner_out = 0; return pon_chan; }
static bool loader_spmi_pon_read(void *ctx, uint16_t ppid, uint8_t reg, uint8_t *buf, uint8_t len) {
    (void)ctx; (void)ppid;
    if (reg == ANNIBALE_PON_HLOS_REG_TYPE && len == 2) {
        buf[0] = ANNIBALE_PON_HLOS_EXPECTED_TYPE;
        buf[1] = ANNIBALE_PON_HLOS_EXPECTED_SUBTYPE;
        return true;
    }
    if (reg == ANNIBALE_PON_HLOS_REG_PS_HOLD_CTL && len == 1) { buf[0] = pon_ctl; return true; }
    if (reg == ANNIBALE_PON_HLOS_REG_PS_HOLD_CTL2 && len == 1) { buf[0] = pon_ctl2; return true; }
    return false;
}
static bool loader_spmi_pon_write(void *ctx, uint16_t ppid, uint8_t reg, const uint8_t *buf, uint8_t len) {
    (void)ctx; (void)ppid; (void)len;
    if (reg == ANNIBALE_PON_HLOS_REG_PS_HOLD_CTL) { pon_ctl = buf[0]; return true; }
    if (reg == ANNIBALE_PON_HLOS_REG_PS_HOLD_CTL2) { pon_ctl2 = buf[0]; return true; }
    return false;
}
static void loader_spmi_pon_delay_us(void *ctx, uint32_t us) { (void)ctx; (void)us; }

static int hc_take_back(const char *w) { (void)w; return take_back_ok; }
static void flush_log(void) { flushes++; }
static int64_t psci_reset_attempt(void) { psci_resets++; return -1; }
static void set_result(const char *s, uint64_t a, uint64_t b) { (void)s; (void)a; (void)b; }
static void sink_print(const char *fmt, ...) { (void)fmt; }
#define print sink_print

static void mock_reset_system(int type, int status, uint64_t sz, void *data) {
    (void)status; (void)sz; (void)data;
    assert(type == 0);
    efi_resets++;
    if (!reset_returns) longjmp(halt_env, 2);
}
typedef struct { void (*reset_system)(int, int, uint64_t, void *); } mock_rt_t;
static mock_rt_t rt_inst = { mock_reset_system };
static struct { mock_rt_t *rt; } st_inst = { &rt_inst };
#define ST (&st_inst)
""" + m_prep.group(0) + "\n" + reboot_fn + r"""
static void reset_state(void) {
    PLAT = &platform_annibale;
    SCREEN.base = platform_annibale.fb_base;
    kernel_resources_held = 0;
    firmware_fault = 0;
    take_back_ok = 1;
    flushes = psci_resets = efi_resets = irqs_masked = reset_returns = 0;
    pon_ctl = 0x11; pon_ctl2 = 0x80;
}

int main(void) {
    /* 1. Clean annibale reboot: flushes log, configures HARD_RESET (7), calls EfiResetCold. */
    reset_state();
    if (setjmp(halt_env) == 0) reboot();
    assert(flushes == 1 && efi_resets == 1 && psci_resets == 0);
    assert((pon_ctl & 0x0f) == ANNIBALE_PON_RST_HARD && (pon_ctl & 0xf0) == 0x10 && pon_ctl2 == 0x80);

    /* 2. Held kernel resources: skips flush/EfiResetCold, takes direct psci_reset_attempt. */
    reset_state();
    kernel_resources_held = 1;
    if (setjmp(halt_env) == 0) reboot();
    assert(flushes == 0 && efi_resets == 0 && psci_resets == 1 && irqs_masked == 1);
    assert(pon_ctl == 0x11);

    /* 3. EfiResetCold returns unexpectedly: falls back to psci_reset_attempt with HARD_RESET armed. */
    reset_state();
    reset_returns = 1;
    if (setjmp(halt_env) == 0) reboot();
    assert(flushes == 1 && efi_resets == 1 && psci_resets == 1 && irqs_masked == 1);
    assert((pon_ctl & 0x0f) == ANNIBALE_PON_RST_HARD);

    /* 4. Non-annibale platform: EfiResetCold without touching annibale PON. */
    reset_state();
    PLAT = &platform_other;
    if (setjmp(halt_env) == 0) reboot();
    assert(flushes == 1 && efi_resets == 1 && psci_resets == 0 && pon_ctl == 0x11);
    return 0;
}
"""

    with tempfile.TemporaryDirectory(prefix="loader-cold-reset-") as d:
        c_path = Path(d) / "test.c"
        bin_path = Path(d) / "test"
        c_path.write_text(c_src)
        inc = ROOT / "xnu/files/bsd/dev/annibale"
        subprocess.run(
            ["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
             "-I", str(inc), str(c_path), "-o", str(bin_path)],
            check=True,
        )
        subprocess.run([str(bin_path)], check=True)
    print("test-loader-cold-reset: PASS")


if __name__ == "__main__":
    main()
