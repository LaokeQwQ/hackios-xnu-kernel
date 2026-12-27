#!/usr/bin/env python3
"""Host ASan+UBSan tests and compiled mutations for mhi_pcie.c BT bring-up / ended lifecycle."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
MHI_PCIE_C = (ROOT / "xnu/files/bsd/dev/mhi/mhi_pcie.c").read_text()
MHI_PRIV_H = (ROOT / "xnu/files/bsd/dev/mhi/mhi_pcie_private.h").read_text()

assert "void annibale_bt_ios_ended(void);" in MHI_PRIV_H

tail_start = MHI_PCIE_C.index("static bool bt_early_armed;")
tail_code = MHI_PCIE_C[tail_start:]

HARNESS = r'''
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#ifndef __unused
#define __unused __attribute__((unused))
#endif

#define KERN_SUCCESS 0
#define KERN_FAILURE 5
#define PARF_PHYS 0x1c00000UL
#define DM_CORE_PHYS 0x40000000UL
#define CONF_PHYS 0x40100000UL
#define PCIE_MSI_PHYS 0x16040040ULL
#define WCN7850_DEVICE 0x1107u

typedef uintptr_t vm_offset_t;
typedef int wait_result_t;
typedef void *thread_t;
typedef int kern_return_t;

struct mhi_pcie_windows { vm_offset_t parf, phy, dm_core, gcc, tlmm; };
struct mhi_pcie_card { vm_offset_t parf, dm_core, conf; uint32_t bar0; };
struct card_pin { const char *what; unsigned pin, alt1; };
static const struct card_pin card_pins[1] = { { "wlan_en", 16, 0 } };

static vm_offset_t parf, phy, dm_core, conf, pcie_sm, gcc, tlmm;
static uint32_t power, pause_s, ep_device, ep_bar0;
static bool link_up, ep_alive;
static struct mhi_pcie_card radio_card;
static int annibale_qrtr;

/* Test control knobs */
static uint32_t mock_pcie_arg, mock_bt_arg, mock_power_arg;
static bool mock_windows_ok, mock_readable_initial, mock_readable_after_power, mock_power_up_ok;
static kern_return_t mock_thread_start_rc;
static unsigned bt_early_calls, bt_start_calls, bt_ended_calls, thread_dealloc_calls, thread_term_calls;
static bool bt_start_last_before_wlan;

static void mhi_pcie_pause(const char *what) { (void)what; }
static void survey_windows(void) {
    parf = phy = dm_core = conf = pcie_sm = gcc = tlmm = mock_windows_ok ? 0x1000UL : 0UL;
}
static unsigned readable_calls;
static bool pcie_regs_readable(bool log) {
    (void)log;
    return (++readable_calls == 1) ? mock_readable_initial : mock_readable_after_power;
}
static void show_pin(const char *w, unsigned p, unsigned a, unsigned b) { (void)w; (void)p; (void)a; (void)b; }
static bool mhi_pcie_power_up(const struct mhi_pcie_windows *w) { (void)w; return mock_power_up_ok; }
static void show_link(void) {}
static void show_root_complex(void) {}
static void show_iatu(void) {}
static uint64_t mhi_pcie_get_sink_pa(void) { return 0; }
static void mhi_pcie_msi_init(uint64_t pa) { (void)pa; }
static void probe_endpoint(void) {}
static void read_mhi(bool b) { (void)b; }
static void read_apps_smmu_header(void) {}
static void config_window(void) {}
static void annibale_qmi_set_transport(void *t) { (void)t; }
static int annibale_lx_start(void) { return 0; }
static bool mhi_pcie_firmware(const struct mhi_pcie_card *c) { (void)c; return false; }
static bool mhi_pcie_ipcr(void) { return false; }
static void mhi_pcie_wlfw(void) {}

static void annibale_bt_ios_early(void) { bt_early_calls++; }
static void annibale_bt_ios_ended(void) { bt_ended_calls++; }
static void annibale_bt_start(bool before_wlan) { bt_start_calls++; bt_start_last_before_wlan = before_wlan; }

static thread_t current_thread(void) { return (thread_t)0x1; }
static void thread_terminate(thread_t t) { (void)t; thread_term_calls++; }
static void thread_deallocate(thread_t t) { (void)t; thread_dealloc_calls++; }

static bool PE_parse_boot_argn(const char *name, void *out, size_t sz) {
    assert(sz == sizeof(uint32_t));
    if (strcmp(name, "pcie") == 0) { *(uint32_t *)out = mock_pcie_arg; return mock_pcie_arg != 0; }
    if (strcmp(name, "bt") == 0) { *(uint32_t *)out = mock_bt_arg; return mock_bt_arg != 0; }
    if (strcmp(name, "pcie_power") == 0) { *(uint32_t *)out = mock_power_arg; return true; }
    if (strcmp(name, "pcie_pause") == 0) { *(uint32_t *)out = 0; return false; }
    return false;
}

static void (*started_fn)(void *, wait_result_t);
static void *started_arg;
static kern_return_t kernel_thread_start(void (*fn)(void *, wait_result_t), void *arg, thread_t *t) {
    started_fn = fn;
    started_arg = arg;
    *t = (thread_t)0x2;
    return mock_thread_start_rc;
}

static void mock_printf(const char *fmt, ...) { (void)fmt; }
#define printf mock_printf
''' + tail_code + r'''
#undef printf

static void reset(void) {
    parf = phy = dm_core = conf = pcie_sm = gcc = tlmm = 0;
    power = pause_s = ep_device = ep_bar0 = 0;
    link_up = ep_alive = false;
    mock_pcie_arg = 10; mock_bt_arg = 4; mock_power_arg = 1;
    mock_windows_ok = true; mock_readable_initial = false; mock_readable_after_power = true;
    mock_power_up_ok = true; mock_thread_start_rc = KERN_SUCCESS;
    bt_early_calls = bt_start_calls = bt_ended_calls = thread_dealloc_calls = thread_term_calls = 0;
    readable_calls = 0; started_fn = NULL; started_arg = NULL;
    bt_early_armed = false;
}

int main(void) {
    /* 1. bt=4 + kernel_thread_start failure must call annibale_bt_ios_ended(). */
    reset();
    mock_thread_start_rc = KERN_FAILURE;
    mhi_pcie_init();
    assert(bt_early_calls == 1 && bt_ended_calls == 1 && bt_start_calls == 0 && thread_dealloc_calls == 0);

    /* 2. bt=4 + pcie=1 (steps < 2) exits early before power-up -> must call annibale_bt_ios_ended(). */
    reset();
    mock_pcie_arg = 1;
    mhi_pcie_init();
    assert(started_fn != NULL && bt_early_calls == 1 && bt_ended_calls == 0);
    started_fn(started_arg, 0);
    assert(bt_ended_calls == 1 && bt_start_calls == 0 && thread_term_calls == 1);

    /* 3. bt=4 + pcie_power=0 with unclocked RC0 (!readable) -> must call annibale_bt_ios_ended(). */
    reset();
    mock_power_arg = 0;
    mhi_pcie_init();
    started_fn(started_arg, 0);
    assert(bt_early_calls == 1 && bt_ended_calls == 1 && bt_start_calls == 0);

    /* 4. bt=4 + pcie_power=1 + mhi_pcie_power_up() failure -> must call annibale_bt_ios_ended(). */
    reset();
    mock_power_up_ok = false;
    mhi_pcie_init();
    started_fn(started_arg, 0);
    assert(bt_early_calls == 1 && bt_ended_calls == 1 && bt_start_calls == 0);

    /* 5. bt=4 + survey_windows() mapping failure -> must call annibale_bt_ios_ended(). */
    reset();
    mock_windows_ok = false;
    mhi_pcie_init();
    started_fn(started_arg, 0);
    assert(bt_early_calls == 1 && bt_ended_calls == 1 && bt_start_calls == 0);

    /* 6. bt=4 + power=1 + readable=true -> calls annibale_bt_start(false), never annibale_bt_ios_ended(). */
    reset();
    mhi_pcie_init();
    started_fn(started_arg, 0);
    assert(bt_early_calls == 1 && bt_start_calls == 1 && !bt_start_last_before_wlan && bt_ended_calls == 0);

    /* 7. bt=0 + !power -> never calls early, start, or ended. */
    reset();
    mock_bt_arg = 0; mock_power_arg = 0;
    mhi_pcie_init();
    started_fn(started_arg, 0);
    assert(bt_early_calls == 0 && bt_start_calls == 0 && bt_ended_calls == 0);

    printf("mhi_pcie BT bring-up / early-exit / thread-start-failure lifecycle passed\n");
    return 0;
}
'''

with tempfile.TemporaryDirectory(prefix="mhi-bt-lifecycle-") as td:
    c = Path(td) / "bt_life.c"
    exe = Path(td) / "bt_life"
    c.write_text(HARNESS)
    subprocess.run(
        ["clang", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
         "-fsanitize=address,undefined", "-fno-sanitize-recover=all", str(c), "-o", str(exe)],
        check=True,
    )
    subprocess.run([str(exe)], check=True)

    for label, orig, broken in [
        ("pcie_thread early-exit ended removed", "else if (bt_early_armed) {\n\t\tannibale_bt_ios_ended();\n\t}", ""),
        ("mhi_pcie_init start-failure ended removed", "else if (bt_early_armed) {\n\t\tannibale_bt_ios_ended();\n\t}\n}", "\n}"),
    ]:
        assert orig in HARNESS, f"mutation missing: {label}"
        mc = Path(td) / "mut.c"
        me = Path(td) / "mut"
        mc.write_text(HARNESS.replace(orig, broken, 1))
        subprocess.run(["clang", "-std=gnu11", "-Wno-unused-function", str(mc), "-o", str(me)], check=True)
        assert subprocess.run([str(me)], capture_output=True).returncode != 0, f"mutation passed: {label}"

print("ALL mhi_pcie BT lifecycle tests and 2/2 compiled mutations passed")
