#!/usr/bin/env python3
"""Host tests for S8 K0 one-way USB controller handoff latch and bounded watchdog.

Extracts the real UH-BEGIN..UH-END block (loader_04a_usb_handoff.inc), wdt_pet/wdt_set_ms
(loader_04_fault_payload_nvram.inc), usb_start (loader_06_usb_entry.inc), and UR-BEGIN..UR-END +
fb_reply_status (loader_06c_usb_rest.inc), compiles them with ASan+UBSan against host stubs, and
checks every precondition refusal, DRAIN/ANNFAST1 gate, one-way latch, hard-deadline watchdog
bound, forced reset on expiry/fault, IRQ mask preservation, and mkpayload.py CLI rules.
"""
from pathlib import Path
import re
import struct
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
LOADER = ROOT / "xnuloader"


def read(name):
    return (LOADER / name).read_text()


def extract_func(source, name):
    m = re.search(r"static[^;{}]*\n" + name + r"\([^;]*?\)\n\{", source)
    assert m, f"function {name} not found"
    level, pos = 1, m.end()
    while level:
        level += (source[pos] == "{") - (source[pos] == "}")
        pos += 1
    return source[m.start():pos] + "\n"


def test_c_harness():
    base_src = read("loader_01_base_log_dt.inc")
    fault_src = read("loader_04_fault_payload_nvram.inc")
    handoff_src = read("loader_04a_usb_handoff.inc")
    entry_src = read("loader_06_usb_entry.inc")
    rest_src = read("loader_06c_usb_rest.inc")

    handoff_defs = base_src[
        base_src.index("#define USB_HANDOFF_NONE"):
        base_src.index('_Static_assert(sizeof(struct annibale_usb_handoff_dt) == 48')
    ] + '_Static_assert(sizeof(struct annibale_usb_handoff_dt) == 48, "layout");\n'

    uh_code = handoff_src.split("/* UH-BEGIN", 1)[1].split("*/\n", 1)[1].split("/* UH-END */", 1)[0]
    ur_defs = "\n".join(re.findall(r"^#define USB_REST.*$", rest_src, re.M))
    ur_state = re.search(r"^static struct \{.*?^\} usb_rest;$", rest_src, re.M | re.S).group(0)
    ur_code = rest_src.split("/* UR-BEGIN", 1)[1].split("*/\n", 1)[1].split("/* UR-END */", 1)[0]
    fb_status_code = extract_func(rest_src, "fb_reply_status")
    wdt_pet_code = extract_func(fault_src, "wdt_pet")
    wdt_set_ms_code = extract_func(fault_src, "wdt_set_ms")
    usb_start_code = entry_src[entry_src.index("#define USB_EP_OUT"):entry_src.index('#include "loader_06a_screen_ui.inc"')]
    # usb_handed_off is defined in prelude; drop duplicate tentative definition in usb_start_code
    usb_start_code = usb_start_code.replace("static int usb_connected, usb_handed_off;", "static int usb_connected;")

    harness = r"""
#include <assert.h>
#include <setjmp.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "efi.h"

#define FREQ 19200000ULL
#define CHECKPOINT_SELFTEST 999
#define HOST_SILENCE_SECONDS 180
#define VIRT_WDT_PET      0x86000007u
#define VIRT_WDT_SET_TIME 0x86000008u
#define KERNEL_LIVE_MAGIC7 0x374556494c554e58ULL

static uint64_t fake_now = 1000ULL * FREQ;
static uint64_t fake_freq = FREQ;
static uint64_t reg_CNTVCT_EL0(void) { return fake_now; }
static uint64_t reg_CNTFRQ_EL0(void) { return fake_freq; }
#define READ_SYSREG(r) reg_##r()

struct platform { int id; };
static const struct platform platform_annibale = { 1 }, platform_qemu = { 2 };
static const struct platform *PLAT = &platform_annibale;
static char __ImageBase;

struct payload_info {
    int usb_mode;
    uint32_t usb_handoff;
};
struct kernel_live {
    uint64_t magic7;
    uint32_t usb_rests;
};
static struct kernel_live kernel = { KERNEL_LIVE_MAGIC7, 0 };
static const struct kernel_live *running_live = NULL;

static int wdt_armed, block_enabled, uefis_list, nvram_ok;
static int kernel_resources_held, firmware_fault, boot_fallback_stay, usb_resting;
static int usb_handed_off;
static uint64_t usb_handoff_deadline;
static uint64_t host_last_cmd, payload_bytes;
static uint64_t held_daif, held_group1;
static unsigned nvram_calls, smc_pet_calls, smc_set_calls, reset_calls, efi_usb_calls;
static uint64_t last_set_ms;
static int64_t tx_result = 4;
static jmp_buf reset_jmp;
static int trap_reset;

static int fastboot_idle_resident(void) { return 0; }
static int hc_list_is_uefis(void) { return uefis_list; }
static int nvram_fastboot_set_verified(void) { nvram_calls++; return nvram_ok; }
static void print(const char *f, ...) { (void)f; }
static uint64_t parse_number(const char *s, unsigned b) { return strtoull(s, NULL, (int)b); }
static void fb_reply(const char *c, const char *t) { (void)c; (void)t; }
static int64_t usb_tx(const uint8_t *buf, uint64_t n) { (void)buf; (void)n; return tx_result; }
static uint64_t smc_call(uint64_t id, uint64_t a1, uint64_t a2, uint64_t *r1, uint64_t *r2) {
    (void)a2; (void)r1; (void)r2;
    if (id == VIRT_WDT_PET) smc_pet_calls++;
    if (id == VIRT_WDT_SET_TIME) { smc_set_calls++; last_set_ms = a1; }
    return 0;
}
static int64_t psci_reset_attempt(void) {
    reset_calls++;
    if (trap_reset) longjmp(reset_jmp, 1);
    return 0;
}
static efi_status stub_create_event(uint32_t t, uint64_t tpl, void (*fn)(void *, void *),
    const void *ctx, const efi_guid *g, void **ev) {
    (void)t; (void)tpl; (void)fn; (void)ctx; (void)g; (void)ev;
    efi_usb_calls++;
    return EFI_ERROR_BIT;
}
static efi_status stub_locate(const efi_guid *g, void *reg, void **iface) {
    (void)g; (void)reg; (void)iface;
    efi_usb_calls++;
    return EFI_ERROR_BIT;
}
static efi_boot_services services = { .create_event_ex = stub_create_event, .locate_protocol = stub_locate };
static efi_boot_services *BS = &services;

@HANDOFF_DEFS@
@WDT_CODE@
@UH_CODE@
@USB_START_CODE@
@UR_DEFS@
@UR_STATE@
@UR_CODE@
@FB_STATUS_CODE@

static void reset_state(void) {
    PLAT = &platform_annibale;
    fake_now = 1000ULL * FREQ;
    fake_freq = FREQ;
    running_live = NULL;
    kernel.magic7 = KERNEL_LIVE_MAGIC7;
    kernel.usb_rests = 0;
    wdt_armed = 1;
    block_enabled = 1;
    uefis_list = 1;
    nvram_ok = 1;
    kernel_resources_held = 0;
    firmware_fault = 0;
    boot_fallback_stay = 0;
    usb_resting = 0;
    usb_handed_off = 0;
    usb_handoff_deadline = 0;
    usb_handoff_mode = 0;
    usb_handoff_flags = 0;
    usb_handoff_instance = 0;
    usb_run_requested = 1;
    usb_run_reply_ok = 1;
    usb_out_lost = 0;
    usb_in_lost = 0;
    usb_out_owned = 0;
    usb_in_owned = 0;
    usb_rx_queued = 0;
    usb_command_bytes = -1;
    payload_bytes = 4096;
    host_last_cmd = fake_now;
    held_daif = 0;
    held_group1 = 1;
    nvram_calls = smc_pet_calls = smc_set_calls = reset_calls = efi_usb_calls = 0;
    last_set_ms = 0;
    tx_result = 4;
    usb_rest.state = USB_AWAKE;
}

int main(void) {
    struct payload_info pi = { .usb_mode = 0, .usb_handoff = USB_HANDOFF_STOP_TEST };

    /* 1. Every precondition failure refuses without touching NVRAM or latching. */
    reset_state(); pi.usb_handoff = 0;
    assert(!usb_handoff_begin(&pi, 0, 7, 0, 60) && !usb_handed_off && nvram_calls == 0);
    pi.usb_handoff = 3;
    assert(!usb_handoff_begin(&pi, 0, 7, 0, 60) && !usb_handed_off && nvram_calls == 0);
    pi.usb_handoff = USB_HANDOFF_STOP_TEST;

    reset_state(); PLAT = &platform_qemu;
    assert(!usb_handoff_begin(&pi, 0, 7, 0, 60) && !usb_handed_off && nvram_calls == 0);
    reset_state(); usb_run_requested = 0;
    assert(!usb_handoff_begin(&pi, 0, 7, 0, 60) && !usb_handed_off && nvram_calls == 0);
    reset_state(); payload_bytes = 0;
    assert(!usb_handoff_begin(&pi, 0, 7, 0, 60) && !usb_handed_off && nvram_calls == 0);
    reset_state();
    assert(!usb_handoff_begin(&pi, CHECKPOINT_SELFTEST, 7, 0, 60) && !usb_handed_off && nvram_calls == 0);
    reset_state(); pi.usb_mode = 1;
    assert(!usb_handoff_begin(&pi, 0, 7, 0, 60) && !usb_handed_off && nvram_calls == 0);
    pi.usb_mode = 0;

    reset_state(); usb_resting = 1;
    assert(!usb_handoff_begin(&pi, 0, 7, 0, 60) && !usb_handed_off && nvram_calls == 0);
    reset_state(); kernel_resources_held = 1;
    assert(!usb_handoff_begin(&pi, 0, 7, 0, 60) && !usb_handed_off && nvram_calls == 0);
    reset_state(); firmware_fault = 1;
    assert(!usb_handoff_begin(&pi, 0, 7, 0, 60) && !usb_handed_off && nvram_calls == 0);
    reset_state(); usb_out_lost = 1;
    assert(!usb_handoff_begin(&pi, 0, 7, 0, 60) && !usb_handed_off && nvram_calls == 0);
    reset_state(); usb_in_lost = 1;
    assert(!usb_handoff_begin(&pi, 0, 7, 0, 60) && !usb_handed_off && nvram_calls == 0);

    /* DRAIN gates: OKAY IN failure, owned buffers, queued OUT, pending command */
    reset_state(); tx_result = -1; usb_run_reply_ok = fb_reply_status("OKAY", "");
    assert(!usb_run_reply_ok);
    assert(!usb_handoff_begin(&pi, 0, 7, 0, 60) && !usb_handed_off && nvram_calls == 0);
    reset_state(); usb_out_owned = 1;
    assert(!usb_handoff_begin(&pi, 0, 7, 0, 60) && !usb_handed_off && nvram_calls == 0);
    reset_state(); usb_in_owned = 1;
    assert(!usb_handoff_begin(&pi, 0, 7, 0, 60) && !usb_handed_off && nvram_calls == 0);
    reset_state(); usb_rx_queued = 1;
    assert(!usb_handoff_begin(&pi, 0, 7, 0, 60) && !usb_handed_off && nvram_calls == 0);
    reset_state(); usb_command_bytes = 5;
    assert(!usb_handoff_begin(&pi, 0, 7, 0, 60) && !usb_handed_off && nvram_calls == 0);

    /* WDT, UFS, dual-core watch, budget, overflow */
    reset_state(); wdt_armed = 0;
    assert(!usb_handoff_begin(&pi, 0, 7, 0, 60) && !usb_handed_off && nvram_calls == 0);
    reset_state(); block_enabled = 0;
    assert(!usb_handoff_begin(&pi, 0, 7, 0, 60) && !usb_handed_off && nvram_calls == 0);
    reset_state(); uefis_list = 0;
    assert(!usb_handoff_begin(&pi, 0, 7, 0, 60) && !usb_handed_off && nvram_calls == 0);
    reset_state();
    assert(!usb_handoff_begin(&pi, 0, 7, 7, 60) && !usb_handed_off && nvram_calls == 0);
    reset_state(); fake_freq = 0;
    assert(!usb_handoff_begin(&pi, 0, 7, 0, 60) && !usb_handed_off && nvram_calls == 0);
    reset_state();
    assert(!usb_handoff_begin(&pi, 0, 7, 0, 0) && !usb_handed_off && nvram_calls == 0);
    reset_state();
    assert(!usb_handoff_begin(&pi, 0, 7, 0, USB_HANDOFF_MAX_BUDGET - USB_HANDOFF_RETURN_MARGIN + 1) && !usb_handed_off && nvram_calls == 0);
    reset_state(); fake_now = ~0ULL - 10ULL * FREQ;
    assert(!usb_handoff_begin(&pi, 0, 7, 0, 60) && !usb_handed_off && nvram_calls == 0);

    /* ANNFAST1 write/readback failure refuses without latching. */
    reset_state(); nvram_ok = 0;
    assert(!usb_handoff_begin(&pi, 0, 7, 0, 60) && !usb_handed_off && !usb_resting && nvram_calls == 1);

    /* 2. Authorized latch (device-hs) & DT record serialization. */
    reset_state();
    pi.usb_handoff = USB_HANDOFF_DEVICE_HS;
    usb_run_reply_ok = fb_reply_status("OKAY", "");
    assert(usb_run_reply_ok == 1);
    uint64_t t0 = fake_now;
    assert(usb_handoff_begin(&pi, 0, 7, 0, 30) == 1);
    assert(nvram_calls == 1 && usb_handed_off == 1 && usb_resting == 1);
    assert(usb_handoff_deadline == t0 + (30ULL + USB_HANDOFF_RETURN_MARGIN) * FREQ);
    assert((usb_handoff_instance & 1ULL) == 1ULL);
    /* Second attempt while latched must fail. */
    assert(!usb_handoff_begin(&pi, 0, 7, 0, 30) && nvram_calls == 1);

    struct annibale_usb_handoff_dt dt;
    usb_handoff_fill_dt(&dt);
    assert(dt.magic == USB_HANDOFF_DT_MAGIC && dt.version == USB_HANDOFF_DT_VERSION && dt.size == 48);
    assert(dt.mode == USB_HANDOFF_DEVICE_HS);
    assert(dt.flags == (USB_HANDOFF_FLAG_FASTBOOT_MARKER | USB_HANDOFF_FLAG_WDT_ARMED | USB_HANDOFF_FLAG_UFS_BLOCK));
    assert(dt.instance == usb_handoff_instance && dt.deadline_ticks == usb_handoff_deadline && dt.cntfrq == FREQ);

    /* 3. Once latched: usb_start blocked, poll_gate marks live->usb_rests, usb_rest_run_over keeps resting. */
    assert(usb_start() == 0 && efi_usb_calls == 0);
    running_live = &kernel;
    assert(usb_handoff_poll_gate() == 1 && kernel.usb_rests == 1 && reset_calls == 0);
    usb_rest_run_over();
    assert(usb_resting == 1);

    /* 4. Non-extendable hard deadline governs wdt_pet() and wdt_set_ms(). */
    wdt_pet();
    assert(smc_pet_calls == 1);
    /* Clamp wdt_set_ms(60000) to remaining time when < 60 s left. */
    fake_now = usb_handoff_deadline - 10ULL * FREQ;
    wdt_set_ms(60000);
    assert(smc_set_calls == 1 && last_set_ms == 10000 && smc_pet_calls == 2);
    /* At/past deadline: neither wdt_pet() nor wdt_set_ms() may touch the watchdog even with live kernel. */
    fake_now = usb_handoff_deadline;
    wdt_pet();
    wdt_set_ms(30000);
    assert(smc_pet_calls == 2 && smc_set_calls == 1);

    /* 5. Expiry in usb_handoff_poll_gate() forces immediate reset. */
    trap_reset = 1;
    if (!setjmp(reset_jmp)) {
        usb_handoff_poll_gate();
        assert(0);
    }
    assert(reset_calls == 1);

    /* 6. Firmware fault before deadline also forces immediate reset without polling USB. */
    fake_now = t0 + 5ULL * FREQ;
    firmware_fault = 1;
    if (!setjmp(reset_jmp)) {
        usb_handoff_poll_gate();
        assert(0);
    }
    assert(reset_calls == 2);

    /* 7. IRQ mask helper guarantees lc_after_return() cannot unmask firmware IRQs. */
    held_daif = 0;
    held_group1 = 1;
    usb_handoff_keep_irqs_masked();
    assert((held_daif & (0xfULL << 6)) == (0xfULL << 6) && held_group1 == 0);

    puts("loader usb handoff C checks: passed");
    return 0;
}
"""
    source = (harness
              .replace("@HANDOFF_DEFS@", handoff_defs)
              .replace("@WDT_CODE@", wdt_pet_code + "\n" + wdt_set_ms_code)
              .replace("@UH_CODE@", uh_code)
              .replace("@USB_START_CODE@", usb_start_code)
              .replace("@UR_DEFS@", ur_defs)
              .replace("@UR_STATE@", ur_state)
              .replace("@UR_CODE@", ur_code)
              .replace("@FB_STATUS_CODE@", fb_status_code))

    with tempfile.TemporaryDirectory(prefix="loader-usb-handoff-") as tmp:
        cfile = Path(tmp) / "test.c"
        binary = Path(tmp) / "test"
        cfile.write_text(source)
        subprocess.run(
            ["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
             "-Wno-unused-parameter", "-Wno-unused-variable", "-fsanitize=address,undefined",
             "-I", str(LOADER), str(cfile), "-o", str(binary)],
            check=True,
        )
        subprocess.run([str(binary)], check=True)


def test_wiring_and_mkpayload():
    entry = read("loader_06_usb_entry.inc")
    layout = read("loader_05_layout_run_kernel.inc")

    poll = entry.split("usb_poll_command(void)\n{", 1)[1]
    assert poll.index("usb_handoff_poll_gate()") < poll.index("USB->handle_event")
    loop = entry.split("usb_command_loop(void)\n{", 1)[1]
    assert loop.index("if (usb_handed_off)") < loop.index("usb_rx(")
    assert "usb_run_reply_ok = fb_reply_status(\"OKAY\", \"\");" in entry

    rk = layout.split("run_kernel(int have_checkpoint", 1)[1]
    assert rk.index("usb_handoff_keep_irqs_masked()") < rk.index("lc_after_return(")
    assert rk.count("usb_handoff_finish_reset()") >= 3
    assert '"annibale-usb-handoff"' in rk

    with tempfile.TemporaryDirectory(prefix="mkpayload-handoff-") as tmp:
        td = Path(tmp)
        k = td / "kernel"
        k.write_bytes(b"K" * 64)
        out = td / "p.bin"
        subprocess.run(
            ["python3", str(LOADER / "mkpayload.py"), "-o", str(out),
             f"kernel={k}", "--usb-handoff", "stop-test"],
            check=True, capture_output=True, text=True,
        )
        blob = out.read_bytes()
        assert b"usb_handoff\0\0\0\0\0" in blob and b"stop-test\0" in blob

        # Combining --usb with --usb-handoff must fail.
        r1 = subprocess.run(
            ["python3", str(LOADER / "mkpayload.py"), "-o", str(td / "bad1.bin"),
             f"kernel={k}", "--usb", "--usb-handoff", "device-hs"],
            capture_output=True, text=True,
        )
        assert r1.returncode != 0 and "cannot combine" in r1.stderr

        # --forbid-entry usb_handoff must block --usb-handoff.
        r2 = subprocess.run(
            ["python3", str(LOADER / "mkpayload.py"), "-o", str(td / "bad2.bin"),
             f"kernel={k}", "--usb-handoff", "device-hs", "--forbid-entry", "usb_handoff"],
            capture_output=True, text=True,
        )
        assert r2.returncode != 0 and "forbid-entry" in r2.stderr

        # Passing usb_handoff= as a positional item must be rejected by FLAG_OWNED.
        r3 = subprocess.run(
            ["python3", str(LOADER / "mkpayload.py"), "-o", str(td / "bad3.bin"),
             f"kernel={k}", f"usb_handoff={k}"],
            capture_output=True, text=True,
        )
        assert r3.returncode != 0 and "FLAG_OWNED" not in r3.stderr and "--usb_handoff" in r3.stderr
    print("loader usb handoff wiring and mkpayload checks: passed")


def main():
    test_c_harness()
    test_wiring_and_mkpayload()


if __name__ == "__main__":
    main()
