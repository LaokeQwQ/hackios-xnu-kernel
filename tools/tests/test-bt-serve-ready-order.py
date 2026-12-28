#!/usr/bin/env python3
"""Check BT readiness is published only after worker and IRQ setup."""
from pathlib import Path
import os
import shlex
import subprocess
import tempfile

DRIVERS = Path(__file__).resolve().parents[2] / "xnu/files/bsd/dev/annibale"


def definition(source, name):
    body = source.index("\n" + name + "(")
    start = source.rindex("\n", 0, body) + 1
    return source[start:source.index("\n}", body) + 2]


stubs = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef int thread_t, wait_result_t;
#define KERN_SUCCESS 0
static void *bt_ring = (void *)1;
static int bt_serving, locked;
static int obj, *bt_ring_lock = &obj;
static void *bt_kctl = &obj;
static int btsk_nx_uuid = 1;
static bool uuid_is_null(int uuid) { return !uuid; }
static bool create_ok = true, powered, created, irq_enabled;
static unsigned fills, signals;
static void bt_say(const char *format, ...) { (void)format; }
static void annibale_bt_ios_early(void) {}
static void AnnibaleBTSetAddress(const uint8_t *address) { (void)address; }
static void AnnibaleBTSetPowerState(bool on) { assert(irq_enabled && !bt_serving); powered = on; }
static void AnnibaleBTSetTransportSpeed(uint32_t speed) { assert(speed == 115200); }
static uint32_t annibale_bt_uart_get_baud(void) { return 115200; }
static void lck_mtx_lock(int *lock) { assert(lock == &obj); assert(!locked); locked = 1; }
static void lck_mtx_unlock(int *lock) { assert(lock == &obj); assert(locked); locked = 0; }
static void ibs_start(void) { assert(locked && !bt_serving && irq_enabled && created); }
static void bt_ring_fill(void) { assert(locked && !bt_serving); fills++; }
static void bt_pump_thread(void *arg, wait_result_t result) { (void)arg; (void)result; }
static int kernel_thread_start(void (*start)(void *, wait_result_t), void *arg, thread_t *thread) {
    assert(start == bt_pump_thread && !arg && !powered && fills == 1 && !bt_serving);
    created = true;
    if (!create_ok) return 3;
    *thread = 7;
    return KERN_SUCCESS;
}
static void thread_set_thread_name(thread_t thread, const char *name) {
    assert(thread == 7 && name && !bt_serving);
}
static void thread_deallocate(thread_t thread) { assert(thread == 7); }
static void bt_pump_signal(void) {
    if (!signals) assert(irq_enabled && !bt_serving);
    else assert(irq_enabled && bt_serving);
    signals++;
}
static void annibale_bt_uart_enable_irq(void) {
    assert(created && !powered && !bt_serving && !irq_enabled);
    irq_enabled = true;
    bt_pump_signal(); /* The attached IRQ can fire before enable_irq returns. */
}
"""

cases = r"""
int main(int argc, char **argv) {
    assert(argc == 2);
    const char *mode = argv[1];
    bool incomplete = mode[0] == 'n';
    create_ok = mode[0] != 't';
    if (!strcmp(mode, "no-ring")) bt_ring = NULL;
    if (!strcmp(mode, "no-lock")) bt_ring_lock = NULL;
    if (!strcmp(mode, "no-kctl")) bt_kctl = NULL;
    if (!strcmp(mode, "no-nexus")) btsk_nx_uuid = 0;
    int error = annibale_bt_ios_serve(NULL);
    if (incomplete) {
        assert(error == ENXIO && !powered && !created && !irq_enabled && !bt_serving && !signals);
    } else if (!create_ok) {
        assert(error == EAGAIN && !powered && created && !irq_enabled && !bt_serving && !signals);
    } else {
        assert(!error && powered && created && irq_enabled && bt_serving && signals == 2);
    }
    assert(!locked);
    return 0;
}
"""

source = (DRIVERS / "annibale_bt_ios.c").read_text()
with tempfile.TemporaryDirectory(prefix="bt-serve-ready-") as temp:
    src = Path(temp) / "serve.c"
    exe = src.with_suffix(".exe" if os.name == "nt" else "")
    src.write_text("\n".join([stubs, definition(source, "annibale_bt_ios_serve"), cases]))
    cc = shlex.split(os.environ.get("CC", "gcc" if os.name == "nt" else "cc"))
    sanitizer = [] if os.name == "nt" else ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"]
    subprocess.run([*cc, "-std=c11", "-Wall", "-Wextra", "-Werror", *sanitizer,
                    str(src), "-o", str(exe)], check=True)
    for mode in ("success", "thread-failure", "no-ring", "no-lock", "no-kctl", "no-nexus"):
        subprocess.run([str(exe), mode], check=True, timeout=5)
print("PASS: BT ready is published after worker creation and IRQ enable")
