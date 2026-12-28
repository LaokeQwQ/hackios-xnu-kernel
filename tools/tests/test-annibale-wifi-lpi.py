#!/usr/bin/env python3
"""Check the Wi-Fi rings' interrupt path: the kernel's vector bookkeeping and sleep, and the thread's trust rule."""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
glue = (ROOT / "xnu/files/bsd/dev/annibale/annibale_lx.c").read_text()
bus = (ROOT / "wifi/lx/ath12k/lx_pci.c").read_text()

irq = glue[glue.index("/* ---- the radio's interrupts ---"):glue.index("/* ---- the station (sys/annibale_sta.h) ---")]
rule = bus[bus.index("static void\nlpi_judge("):bus.index("static void\nbus_looks(")]
names = "\n".join(re.findall(r"^#define (?:CE_VECTORS|DP_VECTORS|LPI_WATCH_NS|LPI_MISSES_MOST)\s+[^\n]+", bus, re.M))
names += "\n" + re.search(r"^enum ring_wake \{[^}]+\};", bus, re.M)[0]
names += "\n" + re.search(r"^struct lpi_view \{.*?^\};", bus, re.M | re.S)[0]

GLUE = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#ifndef __unused
#define __unused __attribute__((unused))
#endif

typedef int kern_return_t;
typedef const void *event_t;
typedef int wait_result_t;
enum { KERN_SUCCESS, KERN_FAILURE = 5 };
enum { THREAD_AWAKENED = 0, THREAD_TIMED_OUT = 1 };
#define THREAD_UNINT 0
#define THREAD_CONTINUE_NULL 0
#define NSEC_PER_MSEC 1000000u
#define NSEC_PER_SEC  1000000000ull
#define os_atomic_load(p, order) (*(p))
#define os_atomic_store(p, v, order) (*(p) = (v))
#define os_atomic_xchg(p, v, order) ({ __typeof__(*(p)) old_ = *(p); *(p) = (v); old_; })
#define os_atomic_or_orig(p, v, order) ({ __typeof__(*(p)) old_ = *(p); *(p) |= (v); old_; })

static void lx_irq_arrived(void *context, uint32_t intid);

/* the kernel around the glue: what happened, in order */
static char trail[64];
static void did(char what) { size_t n = strlen(trail); assert(n + 1 < sizeof(trail)); trail[n] = what; trail[n + 1] = 0; }
static int lx_lock;
static bool waiting, woken, mock_panel_off;
static event_t waited_on;
static uint64_t waited_until;
static unsigned wakeups, delays, fire_in_unlock, fire_in_block, rest_deadline_calls;
static uint32_t last_rest_ms, last_rest_off_ms;
static wait_result_t block_result;

static bool annibale_panel_is_off(void) { return mock_panel_off; }
static uint64_t annibale_rest_deadline(uint32_t ms, uint32_t off_ms)
{
    rest_deadline_calls++;
    last_rest_ms = ms;
    last_rest_off_ms = off_ms;
    return 900000000ull + (uint64_t)off_ms;
}

static uint64_t mach_absolute_time(void) { return 1000; }
static void nanoseconds_to_absolutetime(uint64_t ns, uint64_t *out) { *out = ns / 2; }
static int current_thread(void) { return 7; }
static wait_result_t assert_wait(event_t event, int how) { (void)how; did('a'); waiting = true; woken = false; waited_on = event; waited_until = 0; return 0; }
static wait_result_t assert_wait_deadline(event_t event, int how, uint64_t deadline)
{
    (void)assert_wait(event, how);
    waited_until = deadline;
    return 0;
}
static void clear_wait(int thread, int result) { assert(thread == 7 && result == THREAD_AWAKENED && waiting); did('c'); waiting = false; }
static void thread_wakeup(event_t event) { wakeups++; if (waiting && event == waited_on) { woken = true; } }
static void lck_mtx_unlock(int *lock)
{
    assert(lock == &lx_lock && waiting);        /* the lock goes only once the thread is on the wait queue */
    did('u');
    if (fire_in_unlock) {
        lx_irq_arrived(NULL, fire_in_unlock);
    }
}
static void lck_mtx_lock(int *lock) { assert(lock == &lx_lock); did('l'); }
static wait_result_t thread_block(int continuation)
{
    (void)continuation;
    assert(waiting);
    did('b');
    if (!woken && fire_in_block) {
        lx_irq_arrived(NULL, fire_in_block);
    }
    waiting = false;
    return woken ? THREAD_AWAKENED : block_result;
}
static void delay_for_interval(uint32_t count, uint32_t scale) { assert(count == 1 && scale == NSEC_PER_MSEC); delays++; }
static const void *plain_sleep_on;
static int lx_os_sleep(const void *address, unsigned long long nanoseconds) { plain_sleep_on = address; return nanoseconds != 0; }

/* the radio, the GIC and the card's MSI capability */
static bool radio = true, its_up = true, map_ok = true, raise_arrives = true;
static uint32_t option_cpu, mapped_events, mapped_cpu, unmaps, raised = ~0u;
static uint64_t target = ~0ull;
static void (*handler)(void *, uint32_t);
static bool mhi_pcie_radio(void) { return radio; }
static uint64_t mhi_pcie_get_sink_pa(void) { return 0x9f000000; }
static void mhi_pcie_msi_target(uint64_t address) { target = address; }
static int annibale_wifi_tell(const char *format, ...) { (void)format; return 0; }
static bool PE_parse_boot_argn(const char *name, void *value, int size)
{
    assert(strcmp(name, "wifi_lpi_cpu") == 0 && size == 4);
    if (option_cpu != 0) {
        memcpy(value, &option_cpu, 4);
    }
    return option_cpu != 0;
}
kern_return_t gic_v3_its_start(void) { return its_up ? KERN_SUCCESS : KERN_FAILURE; }
kern_return_t gic_v3_its_device_map(uint32_t device, uint32_t events, uint32_t first_lpi, int cpu,
    void (*function)(void *context, uint32_t intid), void *context)
{
    assert(device == 0x1401 && first_lpi == 8224 && context == NULL && mapped_events == 0);
    if (!map_ok) {
        return KERN_FAILURE;
    }
    mapped_events = events;
    mapped_cpu = (uint32_t)cpu;
    handler = function;
    return KERN_SUCCESS;
}
void gic_v3_its_device_unmap(uint32_t device) { assert(device == 0x1401 && mapped_events != 0); mapped_events = 0; unmaps++; }
kern_return_t gic_v3_its_raise(uint32_t device, uint32_t event)
{
    assert(device == 0x1401 && (mapped_events & 1u << event));
    raised = event;
    if (raise_arrives) {
        handler(NULL, 8224 + event);
    }
    return KERN_SUCCESS;
}
uint64_t gic_v3_its_doorbell(void) { return 0x16050040; }
"""

CASES = r"""
static int sleeper;

static int sleeps(unsigned long long ns, unsigned in_unlock, unsigned in_block, wait_result_t result)
{
    trail[0] = 0;
    fire_in_unlock = in_unlock;
    fire_in_block = in_block;
    block_result = result;
    wakeups = 0;
    return lx_os_irq_sleep(ns);
}

int main(void)
{
    unsigned long long address = 1;
    unsigned data = 9;

    /* Opening: nothing changes unless the GIC's part is up, the vectors are mapped and one raised by command arrives. */
    radio = false;
    assert(lx_os_irq_open(0xfff8, &sleeper, &address, &data) == ENXIO);
    radio = true;
    its_up = false;
    assert(lx_os_irq_open(0xfff8, &sleeper, &address, &data) == ENOTSUP);
    its_up = true;
    assert(lx_os_irq_open(0, &sleeper, &address, &data) == 0 && mapped_events == 0 && address == 1 && target == ~0ull);
    map_ok = false;
    assert(lx_os_irq_open(0xfff8, &sleeper, &address, &data) == EIO && lx_irq_sleeper == NULL && target == ~0ull);
    map_ok = true;
    raise_arrives = false;
    assert(lx_os_irq_open(0xfff8, &sleeper, &address, &data) == EIO && raised == 3 && delays == 100 && unmaps == 1);
    assert(mapped_events == 0 && lx_irq_sleeper == NULL && lx_irq_vectors == 0 && target == ~0ull && address == 1);
    raise_arrives = true;
    option_cpu = 2;
    assert(lx_os_irq_open(0xfff8, &sleeper, &address, &data) == 0 && mapped_events == 0xfff8 && mapped_cpu == 2);
    assert(address == 0x16050040 && data == 0 && target == 0x16050040 && lx_irq_sleeper == &sleeper);
    assert(lx_os_irq_take() == 0);              /* the vector raised by command is not handed to the driver */
    assert(lx_os_irq_open(0xfff8, &sleeper, &address, &data) == ENXIO);

    /* A vector that fires is noted; the thread is woken only when nothing was noted before. */
    wakeups = 0;
    handler(NULL, 8224 + 8);
    handler(NULL, 8224 + 8);
    handler(NULL, 8224 + 4);
    assert(wakeups == 1 && lx_os_irq_take() == 0x110 && lx_os_irq_take() == 0);
    handler(NULL, 8224 + 15);
    assert(wakeups == 2);

    /* Asleep: on the wait queue first, then the look at what has fired, then the lock given up. */
    assert(sleeps(5000000, 0, 0, THREAD_TIMED_OUT) == 2 && strcmp(trail, "ac") == 0 && waited_on == &sleeper);
    assert(waited_until == 1000 + 2500000 && lx_os_irq_take() == 0x8000);
    assert(sleeps(5000000, 0, 0, THREAD_TIMED_OUT) == 1 && strcmp(trail, "aubl") == 0 && wakeups == 0);
    assert(sleeps(5000000, 0, 0, THREAD_AWAKENED) == 0 && strcmp(trail, "aubl") == 0);      /* a transmit's wake */
    assert(sleeps(0, 0, 0, THREAD_AWAKENED) == 0 && waited_until == 0);
    /* a vector between the look and the block finds the thread waiting and ends the block at once */
    assert(sleeps(5000000, 8224 + 9, 0, THREAD_TIMED_OUT) == 2 && strcmp(trail, "aubl") == 0 && wakeups == 1);
    assert(lx_os_irq_take() == 0x200);
    assert(sleeps(1000000000, 0, 8224 + 3, THREAD_TIMED_OUT) == 2 && wakeups == 1 && lx_os_irq_take() == 0x8);

    /* Dark standby: >= 1 s watchdog coalesces onto annibale_rest_deadline; short polling sleeps stay unaligned. */
    mock_panel_off = true;
    rest_deadline_calls = 0;
    assert(sleeps(5000000, 0, 0, THREAD_TIMED_OUT) == 1 && rest_deadline_calls == 0 && waited_until == 1000 + 2500000);
    assert(sleeps(1000000000, 0, 0, THREAD_TIMED_OUT) == 1 && rest_deadline_calls == 1 &&
           last_rest_ms == 1000 && last_rest_off_ms == 1000 && waited_until == 900001000ull);
    assert(sleeps(1000000000, 0, 8224 + 8, THREAD_TIMED_OUT) == 2 && rest_deadline_calls == 2 &&
           lx_os_irq_take() == 0x100);
    mock_panel_off = false;

    /* Closing: the card's MSIs back to the sink at its next power-up, the vectors given back. */
    lx_os_irq_close();
    assert(target == 0 && mapped_events == 0 && unmaps == 2 && lx_irq_sleeper == NULL && lx_os_irq_take() == 0);
    lx_os_irq_close();
    assert(unmaps == 2);
    /* with nothing open there is no address a vector would wake: the plain sleep, and no wait on nothing */
    trail[0] = 0;
    assert(lx_os_irq_sleep(5000000) == 1 && trail[0] == 0 && plain_sleep_on == &lx_irq_sleeper);
    assert(lx_os_irq_open(0xff00, NULL, &address, &data) == 0 && mapped_events == 0xff00 && raised == 8);
    wakeups = 0;
    handler(NULL, 8224 + 8);                    /* counted only (wifi_lpi=2): nobody is woken */
    assert(wakeups == 0 && lx_os_irq_take() == 0x100);

    /* The thread's rule. Counting only: never trusted. */
    struct lpi_view v = { 0 };
    lpi_judge(&v, 0x108, 5, RING_TIMEOUT, true, false);
    lpi_judge(&v, 0, 5, RING_TIMEOUT, true, false);
    assert(v.ce_irqs == 1 && v.dp_irqs == 1 && !v.trusted && !v.failed && v.missed == 0);

    /* Driving: a copy engine's vector is enough until the data path is up, then one of its own is wanted too. */
    v = (struct lpi_view){ 0 };
    lpi_judge(&v, 0, 0, RING_TIMEOUT, false, true);
    assert(!v.trusted);
    lpi_judge(&v, 0x10, 0, RING_IRQ, false, true);
    assert(v.trusted && v.ce_irqs == 1);
    lpi_judge(&v, 0, 4, RING_SIGNAL, true, true);
    assert(!v.trusted && !v.failed && v.missed == 0);
    lpi_judge(&v, 0x800, 4, RING_IRQ, true, true);
    assert(v.trusted && v.dp_irqs == 1);

    /* Trusted: only a look by the clock that finds unannounced work is a miss; announced work forgets them. */
    lpi_judge(&v, 0, 0, RING_TIMEOUT, true, true);
    lpi_judge(&v, 0, 3, RING_SIGNAL, true, true);
    lpi_judge(&v, 0x100, 3, RING_TIMEOUT, true, true);
    assert(v.trusted && v.missed == 0);
    lpi_judge(&v, 0, 3, RING_TIMEOUT, true, true);
    lpi_judge(&v, 0x8, 3, RING_TIMEOUT, true, true);    /* (a copy engine's vector does not announce the data path's work) */
    assert(v.trusted && v.missed == 2);
    lpi_judge(&v, 0x100, 1, RING_IRQ, true, true);
    assert(v.trusted && v.missed == 0);
    for (unsigned i = 0; i < LPI_MISSES_MOST; i++) {
        assert(v.trusted && !v.failed);
        lpi_judge(&v, 0, 1, RING_TIMEOUT, true, true);
    }
    assert(!v.trusted && v.failed && v.missed == LPI_MISSES_MOST);
    lpi_judge(&v, 0x108, 1, RING_IRQ, true, true);
    assert(!v.trusted && v.failed && v.dp_irqs == 4);

    /* The sleep: a second when trusted; else as before the vectors. */
    unsigned loops = 2;
    assert(ring_sleep_ns(true, true, &loops, 5) == 1000000000ull && loops == 2);
    assert(ring_sleep_ns(true, false, &loops, 5) == 1000000000ull);
    assert(ring_sleep_ns(false, false, &loops, 5) == 20000000ull && loops == 2);
    assert(ring_sleep_ns(false, true, &loops, 5) == 1000000ull && ring_sleep_ns(false, true, &loops, 5) == 1000000ull);
    assert(loops == 0 && ring_sleep_ns(false, true, &loops, 5) == 5000000ull);
    assert(ring_sleep_ns(false, true, &loops, 10) == 10000000ull);

    /* Selective CE/DP dispatch under trusted wifi_lpi=3: pure DP LPI skips CE scans and empty/unfired DP groups. */
    assert(!ring_service_ce(true, RING_IRQ, 1u << 11));
    assert(ring_service_ce(true, RING_IRQ, 1u << 4));
    assert(ring_service_ce(true, RING_IRQ, (1u << 4) | (1u << 11)));
    assert(ring_service_ce(true, RING_IRQ, 0));
    assert(ring_service_ce(true, RING_TIMEOUT, 0));
    assert(ring_service_ce(true, RING_SIGNAL, 0));
    assert(ring_service_ce(true, RING_OTHER, 0));
    assert(ring_service_ce(false, RING_IRQ, 1u << 11));

    const unsigned wcn7850_active = 0x007fu; /* groups 0..6 active; 7..10 empty */
    assert(ring_dp_group_mask(true, RING_IRQ, 1u << 11, wcn7850_active) == (1u << 3));
    assert(ring_dp_group_mask(true, RING_IRQ, (1u << 8) | (1u << 14), wcn7850_active) == ((1u << 0) | (1u << 6)));
    assert(ring_dp_group_mask(true, RING_IRQ, 1u << 15, wcn7850_active) == 0); /* group 7 empty on WCN7850 */
    assert(ring_dp_group_mask(true, RING_IRQ, 1u << 4, wcn7850_active) == 0);  /* pure CE IRQ skips DP */
    assert(ring_dp_group_mask(true, RING_IRQ, (1u << 4) | (1u << 9), wcn7850_active) == (1u << 1));
    assert(ring_dp_group_mask(true, RING_TIMEOUT, 0, wcn7850_active) == wcn7850_active);
    assert(ring_dp_group_mask(true, RING_SIGNAL, 0, wcn7850_active) == wcn7850_active);
    assert(ring_dp_group_mask(true, RING_OTHER, 0, wcn7850_active) == wcn7850_active);
    assert(ring_dp_group_mask(true, RING_IRQ, 0, wcn7850_active) == wcn7850_active);
    assert(ring_dp_group_mask(false, RING_IRQ, 1u << 11, wcn7850_active) == wcn7850_active);
    /* Modulo-8 vector sharing for chips with >8 active groups. */
    assert(ring_dp_group_mask(true, RING_IRQ, 1u << 8, 0x0101u) == 0x0101u);
    return 0;
}
"""

with tempfile.TemporaryDirectory() as directory:
    fixture = Path(directory) / "lpi.c"
    binary = fixture.with_suffix("")
    fixture.write_text(GLUE + irq + names + "\n" + rule + CASES)
    subprocess.run(["cc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
                    "-fsanitize=address,undefined", str(fixture), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
print("Wi-Fi LPI: open and close, vector bookkeeping, race-free sleep, trust rule and selective dispatch passed")
