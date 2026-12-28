#!/usr/bin/env python3
"""Check BT startup and connection state when worker creation or ROM setup fails."""
from pathlib import Path
import os
import shlex
import subprocess
import tempfile

DRIVERS = Path(__file__).resolve().parents[2] / "xnu/files/bsd/dev/annibale"


def definition(source, name):
    name_start = source.index("\n" + name + "(") + 1
    start = source.rindex("\n", 0, name_start - 1) + 1
    return source[start:source.index("\n}", name_start) + 2]


STUBS = r"""
#include <assert.h>
#include <errno.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/types.h>
#ifndef __unused
#define __unused __attribute__((unused))
#endif
#include <sys/annibale_rest.h>
#include "annibale_bt_session_handoff.h"
static void bt_say(const char *fmt, ...) {
    (void)fmt;
}
static int bt_ring_lock_obj;
static int *bt_ring_lock = &bt_ring_lock_obj;
static struct bt_handoff_state bt_handoff;
static void *btsk_active_ch;
static void wakeup(void *ch) { assert(ch == &btsk_active_ch); }
static void lck_mtx_lock(int *l) { (void)l; }
static void lck_mtx_unlock(int *l) { (void)l; }
static bool busy;
void annibale_busy(enum annibale_busy who, bool yes) {
    assert(who == ANNIBALE_BUSY_BLUETOOTH && !(yes && busy));
    busy = yes;
}
#define KERN_SUCCESS 0
typedef int thread_t, wait_result_t, kern_ctl_ref, errno_t, kern_return_t;
struct sockaddr_ctl {
    unsigned sc_unit;
};
struct proc;
static int bt_serving, bt_ended, bt_kctl_up, bt_power_state = -1;
static unsigned bt_kctl_unit, bt_opens, creates, waits, runs;
static bool allocation_ok, bringup_ok;
static void bt_pump_signal(void) {}
typedef uint32_t u_int32_t;
static bool before_wlan, power_ok, dump_on_first;
static unsigned queries, resets, success_at, uart_opens, configurations, attempts_seen;
void AnnibaleBTSetPowerState(bool on) {
    bt_power_state = on ? 1 : 0;
}
static bool annibale_bt_uart_open(void) {
    assert(++uart_opens == 1);
    return true;
}
static bool annibale_bt_uart_config(uint32_t sampling) {
    assert(configurations == attempts_seen && sampling == (attempts_seen == (before_wlan ? 2u : 1u) ? 32u : 16u));
    configurations++;
    attempts_seen++;
    return true;
}
static bool annibale_bt_uart_reset(void) {
    assert(before_wlan && ++resets == attempts_seen && !creates);
    return power_ok;
}
static bool rom_version(const char *when) {
    assert(!strcmp(when, "from ROM") && !creates);
    return ++queries == success_at;
}
static void report_rom_events(void) {}
static void annibale_bt_uart_status(const char *when) { (void)when; }
static bool discard_startup_rx(void) { return dump_on_first && attempts_seen == 1; }
static unsigned annibale_bt_uart_poll(void) { return 0; }
static int current_thread(void) {
    return 1;
}
static void thread_terminate(thread_t self) {
    assert(self == 1);
}
static void thread_deallocate(thread_t self) {
    assert(self == 1);
}
static int kernel_thread_start(void (*start)(void *, wait_result_t), void *arg, thread_t *t) {
    __atomic_fetch_add(&creates, 1, __ATOMIC_RELAXED);
    if (!allocation_ok) {
        return 3;
    }
    *t = 1;
    start(arg, 0);
    return 0;
}
static void bring_up(uint32_t steps) {
    assert(steps == 4 && busy);         /* the chip does not sleep under a loop that polls the UART */
    runs++;
    if (bringup_ok) {
        __atomic_store_n(&bt_serving, 1, __ATOMIC_RELEASE);
    }
}
static void ms(unsigned n) {
    assert(n == 50);
    waits += n;
}
static bool PE_parse_boot_argn(const char *key, uint32_t *v, unsigned size) {
    assert(size == sizeof(*v));
    *v = !strcmp(key, "bt") ? 4 : 1;
    return true;
}
"""

CASES = r"""
static void *start(void *ctx) {
    (void)ctx;
    annibale_bt_start(before_wlan);
    return NULL;
}
int main(int argc, char **argv) {
    assert(argc == 2);
    allocation_ok = strcmp(argv[1], "allocation-failure") != 0;
    before_wlan = strcmp(argv[1], "late") != 0 && strcmp(argv[1], "late-dump") != 0;
    power_ok = strcmp(argv[1], "reset-failure") != 0;
    dump_on_first = strcmp(argv[1], "qca-dump-recover") == 0 || strcmp(argv[1], "late-dump") == 0;
    success_at = !strcmp(argv[1], "recover") ? 2 : !strcmp(argv[1], "fallback") ? 3 :
                 !strcmp(argv[1], "qca-dump-recover") ? 1 :
                 !strcmp(argv[1], "rom-failure") || !before_wlan || !power_ok ? 0 : 1;
    bringup_ok = success_at && allocation_ok && strcmp(argv[1], "download-failure");
    pthread_t p[32];
    for (unsigned i = 0; i < 32; i++) {
        assert(!pthread_create(&p[i], NULL, start, NULL));
    }
    for (unsigned i = 0; i < 32; i++) {
        assert(!pthread_join(p[i], NULL));
    }
    unsigned expect_attempts = !strcmp(argv[1], "qca-dump-recover") ? 2u :
        (success_at ? success_at : !power_ok ? 1u : before_wlan ? 3u : 2u);
    unsigned expect_queries = !strcmp(argv[1], "qca-dump-recover") ? 1u : expect_attempts;
    assert(uart_opens == 1 && attempts_seen == expect_attempts && queries == expect_queries);
    assert(resets == (!power_ok ? 1u : before_wlan ? expect_attempts - 1 : 0u) && waits == 50 * expect_attempts);
    waits = 0;
    void *ctx = NULL;
    struct sockaddr_ctl addr = {8};
    int err = bt_kctl_connect(0, &addr, &ctx);
    int open_err = bt_dev_open(0, 0, 0, NULL);
    printf("%s workers=%u executed=%u ready=%u ended=%u connect=%d open=%d up=%d pwr=%d waits_ms=%u\n",
           argv[1], creates, runs, bt_serving, bt_ended, err, open_err, bt_kctl_up, bt_power_state, waits);
    assert(creates == !!success_at && runs == (success_at && allocation_ok));
    assert(bt_serving == (int)bringup_ok && busy == bringup_ok);     /* (in-band sleep goes on from there) */
    assert((err == 0) == bringup_ok && (open_err == 0) == bringup_ok);
    assert(bt_ended == !bringup_ok && bt_kctl_up == bringup_ok && waits == 0);
    if (bringup_ok) {
        /* The probe above acquired the single control-socket slot. Release it
           before exercising a fresh connect and the busy-owner rejection. */
        assert(!bt_kctl_disconnect(0, addr.sc_unit, NULL) && !bt_kctl_up);
        struct sockaddr_ctl next = {9};
        assert(!bt_kctl_connect(0, &addr, &ctx));
        assert(bt_kctl_connect(0, &next, &ctx) == EBUSY);
        assert(bt_kctl_unit == 8);
        assert(!bt_kctl_disconnect(0, 8, NULL) && !bt_kctl_up);
        assert(!bt_kctl_connect(0, &next, &ctx));
        assert(!bt_kctl_disconnect(0, 8, NULL));
        assert(bt_kctl_unit == 9 && bt_kctl_up);
        assert(!bt_kctl_disconnect(0, 9, NULL) && !bt_kctl_up);
    } else {
        assert(bt_power_state == 0);
    }
    return 0;
}
"""

hci = (DRIVERS / "annibale_bt_hci.c").read_text()
ios = (DRIVERS / "annibale_bt_ios.c").read_text()
functions = [
    definition(hci, "rom_answers"),
    definition(ios, "annibale_bt_ios_ended"),
    definition(hci, "bt_thread"),
    definition(hci, "annibale_bt_start"),
    definition(ios, "bt_kctl_connect"),
    definition(ios, "bt_kctl_disconnect"),
    definition(ios, "bt_dev_open"),
]

with tempfile.TemporaryDirectory(prefix="bt-startup-state-") as tmp:
    cc = shlex.split(os.environ.get("CC", "gcc" if os.name == "nt" else "cc"))
    sanitizer = [] if os.name == "nt" else ["-fsanitize=address,undefined"]
    print("Host: ASan+UBSan" if sanitizer else "Host: Windows assertions only, sanitizers not requested")
    src = Path(tmp) / "state.c"
    exe = src.with_suffix("")
    src.write_text("\n".join([STUBS, *functions, CASES]))
    subprocess.run([*cc, "-std=c11", "-Wall", "-Wextra", "-Werror", *sanitizer,
                    "-pthread", "-I", str(DRIVERS), "-I", str(DRIVERS.parents[1]), str(src), "-o", str(exe)], check=True)
    for scenario in ("allocation-failure", "rom-failure", "download-failure", "reset-failure",
                     "success", "recover", "fallback", "qca-dump-recover", "late", "late-dump"):
        subprocess.run([str(exe), scenario], check=True, timeout=10)
