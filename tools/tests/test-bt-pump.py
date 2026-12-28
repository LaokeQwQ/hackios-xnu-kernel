#!/usr/bin/env python3
"""Run the K90 handoff and pump with controlled startup and interrupt order."""
import os
import shlex
import subprocess
import tempfile
from pathlib import Path

DRIVERS = Path(__file__).resolve().parents[2] / "xnu/files/bsd/dev/annibale"


def function(source, name):
    body = source.index("\n" + name + "(")
    start = source.rindex("\n", 0, body) + 1
    return source[start:source.index("\n}", body) + 2]


stubs = r"""
#include <assert.h>
#include <errno.h>
#include <setjmp.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#ifndef __unused
#define __unused __attribute__((unused))
#endif
#define bt_say(...) ((void)0)
#define KERN_SUCCESS 0
#define NSEC_PER_MSEC 1000000
#define THREAD_UNINT 1
#define THREAD_INTERRUPTIBLE 2
#define THREAD_AWAKENED 3
#define THREAD_CONTINUE_NULL NULL
#define os_atomic_inc(p, order) __atomic_fetch_add((p), 1, __ATOMIC_RELEASE)
#define os_atomic_load(p, order) __atomic_load_n((p), __ATOMIC_ACQUIRE)
typedef int thread_t, wait_result_t;
typedef volatile void *event_t;
static uint32_t bt_ring_in;
static volatile uint32_t bt_irq_event;
static uint8_t bt_ring_storage;
static void *bt_ring = &bt_ring_storage;
static int bt_serving, bt_ended, bt_sel, btsk_up = 1;
static int obj, *bt_ring_lock = &obj;
static void *bt_kctl = &obj;
static int btsk_nx_uuid = 1;
static bool uuid_is_null(int uuid) { return !uuid; }
static bool bt_endpoints_ready = true;
static bool irq_attached;
static int btsk_tx_retry;
static uint64_t bt_stat_irq_events, bt_stat_pumps;
static bool ibs_resting, busy = true;
#define MIN(a,b) ((a)<(b)?(a):(b))
#define ANNIBALE_BUSY_BLUETOOTH 2
static void annibale_busy(int which, bool value) { assert(which == 2 && !value); busy = value; }
static bool annibale_bt_uart_irq_ready(void) { return irq_attached; }
static uint64_t ibs_in(unsigned ms) { return ms; }
static uint64_t ibs_tend(void) { return ibs_resting ? 0 : ibs_in(500); }
static bool btsk_tx_due_locked(uint64_t *d) { (void)d; return btsk_tx_retry != 0; }
static unsigned tx_notifications;
static bool power, locked, armed, reject_thread, reject_irq;
static unsigned launches, attaches, nsignal, nmask, nunmask, drains, cleared, nnotify, ticks, exits;
static bool during_unmask, during_wait, fail_parked, resume_at_wait;
static jmp_buf idle;
static void (*entry)(void *, wait_result_t);
void annibale_bt_uart_isr(void *ctx, uint32_t id);
static void annibale_bt_ios_early(void) { if (!bt_endpoints_ready) bt_ring = NULL; }
static void AnnibaleBTSetAddress(const uint8_t *addr) { (void)addr; }
static uint32_t annibale_bt_uart_get_baud(void) { return 3000000; }
static void AnnibaleBTSetTransportSpeed(uint32_t speed) { assert(speed == 3000000); }
void AnnibaleBTSetPowerState(bool on) {
    if (on) assert(!bt_serving && !power && attaches == 1);
    else assert(!power && bt_ended);
    power = on;
}
static void lck_mtx_lock(int *l) { assert(l == &obj); assert(!locked); locked = true; }
static void lck_mtx_unlock(int *l) { assert(l == &obj); assert(locked); locked = false; }
static void bt_ring_fill(void) {
    assert(locked);
    if (bt_serving) drains++;
}
static unsigned bt_ring_used(void) { assert(locked); return drains == 2; }
static void btsk_kick(void) { assert(!locked); nnotify++; }
static void btsk_kick_tx(void) { assert(!locked && btsk_tx_retry); tx_notifications++; btsk_tx_retry = 0; }
static void wakeup(void *p) { assert(locked && p == &bt_ring_in); }
static void selwakeup(void *p) { assert(!locked && p == &bt_sel); }
static void ibs_start(void) { assert(locked && !bt_serving && attaches); }
void gic_v3_spi_mask(uint32_t id) { assert(id == BT_SE14_INTID); nmask++; }
void gic_v3_spi_unmask(uint32_t id) {
    assert(id == BT_SE14_INTID && bt_serving && !locked);
    if (++nunmask == 1 && during_unmask) annibale_bt_uart_isr(NULL, id);
}
static void annibale_bt_uart_unmask_irq(void) {
    if (irq_attached) gic_v3_spi_unmask(BT_SE14_INTID);
}
static int kernel_thread_start(void (*fn)(void *, wait_result_t), void *arg, thread_t *out) {
    assert(!arg && !bt_serving && !bt_ended && !launches && bt_endpoints_ready && !power);
    launches++;
    if (reject_thread) return 3;
    entry = fn;
    *out = 7;
    return KERN_SUCCESS;
}
static void thread_set_thread_name(thread_t t, const char *name) { assert(t == 7 && name); }
static void thread_deallocate(thread_t t) { assert(t == 7); }
static void annibale_bt_uart_enable_irq(void) {
    assert(entry && !bt_serving && !bt_ended && !attaches && !power);
    attaches++;
    if (reject_irq) return;
    irq_attached = true;
    /* An interrupt may fire before enable_irq returns. */
    annibale_bt_uart_isr(NULL, BT_SE14_INTID);
}
static thread_t current_thread(void) { return 7; }
static void thread_wakeup(event_t event) { assert(event == &bt_irq_event); nsignal++; }
static void assert_wait(event_t event, int policy) {
    assert(!armed && event == &bt_irq_event && policy == THREAD_UNINT);
    armed = true;
}
static void assert_wait_deadline(event_t event, int policy, uint64_t deadline) {
    assert_wait(event, policy);
    assert(deadline == (ibs_resting ? 0 : irq_attached ? 500 : 20));
    if (resume_at_wait && ibs_resting) {
        assert(!locked);
        ibs_resting = false;
        ++bt_irq_event;
        thread_wakeup(&bt_irq_event);
    }
    if (during_wait && !nunmask) annibale_bt_uart_isr(NULL, BT_SE14_INTID);
}
static void clear_wait(thread_t t, int reason) {
    assert(t == 7 && reason == THREAD_AWAKENED && armed);
    armed = false;
    cleared++;
}
static void thread_terminate(thread_t t) {
    assert(t == 7 && !armed && !bt_serving && bt_ended && !drains && !nunmask);
    exits++;
}
static void thread_block(void *continuation) {
    assert(!continuation && armed && !locked);
    armed = false;
    if (!bt_serving) {
        assert(!bt_ended && !drains && !nunmask);
        if (fail_parked) bt_ended = 1;
        else bt_serving = 1;
        return;
    }
    ticks++;
    longjmp(idle, 1);
}
"""

cases = r"""
int main(int argc, char **argv) {
    assert(argc == 2);
    const char *mode = argv[1];
    fail_parked = !strcmp(mode, "park-fail");
    if (fail_parked || !strcmp(mode, "park-ready")) {
        irq_attached = !fail_parked;
        if (!setjmp(idle)) bt_pump_thread(NULL, 0);
        assert(exits == fail_parked && nunmask == !fail_parked && ticks == !fail_parked);
        return 0;
    }
    bt_endpoints_ready = strcmp(mode, "endpoints") != 0;
    reject_thread = !strcmp(mode, "thread");
    resume_at_wait = !strcmp(mode, "resume-at-wait");
    ibs_resting = resume_at_wait || !strcmp(mode, "asleep");
    reject_irq = !strcmp(mode, "attach");
    during_unmask = !strcmp(mode, "irq-before-wait");
    during_wait = !strcmp(mode, "irq-after-wait");
    bool retry_tx = !strcmp(mode, "retry-tx");
    if (retry_tx) btsk_tx_retry = EAGAIN;
    int error = annibale_bt_ios_serve(NULL);
    annibale_bt_ios_ended(); /* called by the enclosing bt_thread on every exit */
    assert(!locked && !drains && !nunmask);
    assert(launches == bt_endpoints_ready && attaches == (bt_endpoints_ready && !reject_thread));
    if (!bt_endpoints_ready || reject_thread) {
        assert(!busy && !bt_serving && bt_ended && !power && nsignal && !nmask);
        assert(error == (!bt_endpoints_ready ? ENXIO : EAGAIN));
        if (entry) entry(NULL, 0);
        assert(exits == 0);
        return 0;
    }
    assert(busy && !error && entry && bt_serving && !bt_ended && power && nsignal == (irq_attached ? 2u : 1u));
    if (!setjmp(idle)) entry(NULL, 0);
    assert(tx_notifications == (unsigned)retry_tx && !btsk_tx_retry);
    unsigned extra = during_unmask || during_wait || resume_at_wait;
    assert(drains == 1 + extra && nunmask == (irq_attached && !ibs_resting ? drains - resume_at_wait : 0) &&
           nmask == (irq_attached ? 1 + extra - resume_at_wait : 0));
    assert(bt_stat_irq_events == nmask && bt_stat_pumps == drains);
    assert(cleared == extra && nnotify == extra && ticks == 1 && !exits && !armed);
    return 0;
}
"""

source = (DRIVERS / "annibale_bt_ios.c").read_text(encoding="utf-8")
private = (DRIVERS / "annibale_bt_private.h").read_text(encoding="utf-8")
uart_spi = next(line for line in private.splitlines() if line.startswith("#define ANNIBALE_BT_UART_SPI_ID "))
uart_intid = next(line for line in private.splitlines() if line.startswith("#define ANNIBALE_BT_UART_INTID "))
intid = "\n".join((uart_spi, uart_intid, "#define BT_SE14_INTID ANNIBALE_BT_UART_INTID"))
assert '#include "annibale_bt_pump.inc"' in source
sleep = (DRIVERS / "annibale_bt_sleep.inc").read_text(encoding="utf-8")
pump = function(sleep, "ibs_wait") + "\n" + (DRIVERS / "annibale_bt_pump.inc").read_text(encoding="utf-8")
with tempfile.TemporaryDirectory(prefix="bt-pump-") as temp:
    src = Path(temp) / "pump.c"
    exe = src.with_suffix(".exe" if os.name == "nt" else "")
    src.write_text("\n".join([intid, stubs, pump, function(source, "annibale_bt_ios_ended"),
                              function(source, "annibale_bt_ios_serve"), cases]))
    cc = shlex.split(os.environ.get("CC", "gcc" if os.name == "nt" else "cc"))
    san = [] if os.name == "nt" else ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"]
    subprocess.run([*cc, "-std=c11", "-Wall", "-Wextra", "-Werror",
                    *san, str(src), "-o", str(exe)],
                   check=True)
    for phase in ("endpoints", "thread", "attach", "park-fail", "park-ready", "idle",
                  "irq-before-wait", "irq-after-wait", "retry-tx", "asleep", "resume-at-wait"):
        subprocess.run([str(exe), phase], check=True, timeout=5)
print("PASS: BT endpoint, worker and IRQ failures, parked pump, arm/unmask races and idle")
