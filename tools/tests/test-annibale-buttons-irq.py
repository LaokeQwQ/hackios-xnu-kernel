#!/usr/bin/env python3
"""Host ASan+UBSan unit tests for annibale_buttons_irq.inc and short-press / stray-IRQ recovery."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
BTN_C = ROOT / "xnu/files/bsd/dev/annibale/annibale_buttons.c"
BTN_IRQ_INC = ROOT / "xnu/files/bsd/dev/annibale/annibale_buttons_irq.inc"

HARNESS = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef __unused
#define __unused __attribute__((unused))
#endif

#define NSEC_PER_USEC 1000ULL
#define NSEC_PER_MSEC 1000000ULL
#define NSEC_PER_SEC  1000000000ULL
#define KERN_SUCCESS 0
#define THREAD_UNINT 0
#define THREAD_AWAKENED 0
#define THREAD_CONTINUE_NULL NULL
#define relaxed __ATOMIC_RELAXED
#define acquire __ATOMIC_ACQUIRE
#define release __ATOMIC_RELEASE
#define os_atomic_load(p, mo)       __atomic_load_n((p), (mo))
#define os_atomic_store(p, v, mo)   __atomic_store_n((p), (v), (mo))
#define os_atomic_inc(p, mo)        (__atomic_fetch_add((p), 1, (mo)) + 1)
#define __builtin_arm_dsb(x)        ((void)(x))

typedef uintptr_t vm_offset_t;
typedef size_t vm_size_t;
typedef int kern_return_t;
typedef const volatile void *event_t;
typedef uint64_t clock_sec_t;
typedef uint32_t clock_usec_t;

#define ANNIBALE_BUTTON_LOCK        1
#define ANNIBALE_BUTTON_VOLUME_UP   2
#define ANNIBALE_BUTTON_VOLUME_DOWN 3
#define ANNIBALE_BUTTON_DOWN        10
#define ANNIBALE_BUTTON_UP          11

#define ARB_SYSTEM              0
#define ARB_CHNLS_PHYS          0x0c500000UL
#define CH_CMD                  0x00
#define CH_STATUS               0x08
#define STATUS_DONE             0x1
#define CMD_OPC(opc)            ((uint32_t)(opc) << 27)
#define CMD_REG(reg)            (((uint32_t)(reg) & 0xff) << 4)
#define READ_TIMEOUT_US         2000

#define REG_RT_STATUS           0x10
#define REG_INT_SET_TYPE        0x11
#define REG_INT_ENABLED         0x15
#define REG_INT_LATCHED         0x18
#define PON_KPDPWR              0x80
#define PON_RESIN               0x40
#define GPIO_LEVEL              0x01
#define POLL_MS                 16

struct peripheral {
    const char *name;
    uint16_t ppid;
    uint8_t function;
    uint16_t channel;
    bool found, exact;
    unsigned owner;
};
static struct peripheral pon = { .name = "pon", .ppid = 0x013, .function = 0x13, .channel = 1, .found = true, .exact = true, .owner = 0 };
static struct peripheral pin = { .name = "pin", .ppid = 0x18d, .function = 0x8d, .channel = 2, .found = true, .exact = true, .owner = 0 };

static uint64_t g_now = 1000ULL * NSEC_PER_MSEC;
static bool g_panel_dark = false;
static uint32_t g_pon_regs[0x200];
static uint32_t g_pin_regs[0x200];
static uint32_t g_pdc_regs[0x800];
static uint8_t g_pon_rt_status = 0;
static uint8_t g_pon_latched = 0;
static uint8_t g_pin_rt_status = GPIO_LEVEL; /* released (active low) */
static uint8_t g_pin_latched = 0;
static uint8_t g_pin_set_type = GPIO_LEVEL;

static bool g_spi_masked = false;
static unsigned g_spi_mask_calls = 0;
static unsigned g_spi_unmask_calls = 0;
static unsigned g_wakeups = 0;
static unsigned g_delay_calls = 0;
static unsigned g_wait_calls = 0;
static unsigned g_clear_wait_calls = 0;
static uint64_t g_last_wait_deadline = 0;

struct posted_event { uint32_t kind; uint32_t code; };
static struct posted_event g_events[64];
static unsigned g_event_count = 0;

static uint64_t mach_absolute_time(void) { return g_now; }
static void nanoseconds_to_absolutetime(uint64_t ns, uint64_t *out) { *out = ns; }
static void absolutetime_to_nanoseconds(uint64_t ticks, uint64_t *out) { *out = ticks; }
static void clock_get_calendar_microtime(clock_sec_t *s, clock_usec_t *u) { *s = 0; *u = 0; }
static void delay(unsigned us) { g_now += (uint64_t)us * 1000ULL; }
static void delay_for_interval(uint32_t interval, uint32_t scale) { g_delay_calls++; g_now += (uint64_t)interval * (uint64_t)scale; }
static void annibale_spmi_lock(void) {}
static void annibale_spmi_unlock(void) {}
static void thread_wakeup(event_t e) { (void)e; g_wakeups++; }
static void *current_thread(void) { return NULL; }
static void assert_wait_deadline(event_t e, int how, uint64_t d) { (void)e; (void)how; g_wait_calls++; g_last_wait_deadline = d; }
static void clear_wait(void *t, int r) { (void)t; (void)r; g_clear_wait_calls++; }
static void thread_block(void *c) { (void)c; }

static uint64_t annibale_rest_deadline(uint32_t lit_ms, uint32_t dark_ms) {
    uint32_t ms = g_panel_dark ? dark_ms : lit_ms;
    return g_now + (uint64_t)ms * NSEC_PER_MSEC;
}
static void annibale_touch_post(uint32_t kind, uint32_t code, int x, int y) {
    (void)x; (void)y;
    assert(g_event_count < 64);
    g_events[g_event_count++] = (struct posted_event){ .kind = kind, .code = code };
}

static uint32_t rd(vm_offset_t addr) { return *(volatile uint32_t *)addr; }
static void wr(vm_offset_t addr, uint32_t val) {
    *(volatile uint32_t *)addr = val;
    /* Completing SPMI write command on fake channel: mark STATUS_DONE and mirror REG_INT_LATCHED_CLR. */
    if (addr == (vm_offset_t)&g_pon_regs[CH_CMD / 4]) {
        g_pon_regs[CH_STATUS / 4] = STATUS_DONE;
        uint8_t reg = (val >> 4) & 0xff;
        if (reg == 0x14) g_pon_latched &= ~(uint8_t)(g_pon_regs[0x10 / 4] & 0xff);
    } else if (addr == (vm_offset_t)&g_pin_regs[CH_CMD / 4]) {
        g_pin_regs[CH_STATUS / 4] = STATUS_DONE;
        uint8_t reg = (val >> 4) & 0xff;
        if (reg == 0x11) g_pin_set_type = (uint8_t)(g_pin_regs[0x10 / 4] & 0xff);
        if (reg == 0x14) g_pin_latched &= ~(uint8_t)(g_pin_regs[0x10 / 4] & 0xff);
    } else if (addr == (vm_offset_t)&g_pon_regs[0x108 / 4]) {
        g_pon_regs[0x104 / 4] &= ~val;
    } else if (addr == (vm_offset_t)&g_pin_regs[0x108 / 4]) {
        g_pin_regs[0x104 / 4] &= ~val;
    }
}

static const char *spmi_read(const struct peripheral *p, uint8_t reg, uint8_t *bytes, uint32_t count) {
    assert(count == 1);
    if (p == &pon) {
        if (reg == REG_RT_STATUS) *bytes = g_pon_rt_status;
        else if (reg == REG_INT_LATCHED) *bytes = g_pon_latched;
        else *bytes = 0;
    } else {
        if (reg == REG_RT_STATUS) *bytes = g_pin_rt_status;
        else if (reg == REG_INT_LATCHED) *bytes = g_pin_latched;
        else if (reg == REG_INT_SET_TYPE) *bytes = g_pin_set_type;
        else *bytes = 0;
    }
    return NULL;
}

static vm_offset_t ml_io_map(vm_offset_t phys, vm_size_t size) {
    (void)size;
    if (phys == 0x0b220000UL) return (vm_offset_t)g_pdc_regs;
    if (phys == ARB_CHNLS_PHYS + 0x1000UL * pon.channel) return (vm_offset_t)g_pon_regs;
    if (phys == ARB_CHNLS_PHYS + 0x1000UL * pin.channel) return (vm_offset_t)g_pin_regs;
    return 0;
}

kern_return_t gic_v3_spi_attach(uint32_t intid, bool edge, void (*h)(void *, uint32_t), void *c) {
    (void)intid; (void)edge; (void)h; (void)c; return KERN_SUCCESS;
}
void gic_v3_spi_mask(uint32_t intid) { (void)intid; g_spi_masked = true; g_spi_mask_calls++; }
void gic_v3_spi_unmask(uint32_t intid) { (void)intid; g_spi_masked = false; g_spi_unmask_calls++; }

static struct button {
    const char *name;
    uint32_t record;
    bool usable, live, last, down;
    uint64_t since, released_at;
    uint32_t presses;
} power = { .name = "power", .record = ANNIBALE_BUTTON_LOCK, .usable = true, .live = true },
  volume_up = { .name = "volume up", .record = ANNIBALE_BUTTON_VOLUME_UP, .usable = true, .live = true },
  volume_down = { .name = "volume down", .record = ANNIBALE_BUTTON_VOLUME_DOWN, .usable = true, .live = true };

__BUTTON_FUNCS__

int main(void) {
    key_channel[KEY_CHANNEL_PON] = (vm_offset_t)g_pon_regs;
    key_channel[KEY_CHANNEL_PIN] = (vm_offset_t)g_pin_regs;

    /* 1. Boot probe marks IRQ trusted and clears latch without synthesizing a fake Volume Up tap. */
    g_pin_regs[CH_IRQ_STATUS / 4] = GPIO_LEVEL;
    g_pin_latched = GPIO_LEVEL;
    key_interrupt(NULL, KEY_INTID);
    key_line_prove();
    assert(key_probe_rung == 1 && key_trusted && g_pin_latched == 0);
    uint32_t answered = key_probe_rung;
    struct key_latched latched;
    key_interrupts_rearm(&answered, &latched);
    assert(latched.pon == 0 && latched.pin == 0 && g_event_count == 0);

    /* 2. Short wake press while resting (released before RT_STATUS read): synthesized DOWN+UP, never lost. */
    g_now += 500ULL * NSEC_PER_MSEC;
    g_pon_regs[CH_IRQ_STATUS / 4] = PON_KPDPWR;
    g_pon_latched = PON_KPDPWR;
    g_pon_rt_status = 0; /* already released before buttons_poll runs */
    key_interrupt(NULL, KEY_INTID);
    key_interrupts_rearm(&answered, &latched);
    assert(latched.pon == PON_KPDPWR && g_pon_latched == 0);
    buttons_poll(latched.pon, latched.pin, true /* was_resting */);
    assert(power.presses == 1 && key_latched_taps == 1 && g_event_count == 2);
    assert(g_events[0].kind == ANNIBALE_BUTTON_DOWN && g_events[0].code == ANNIBALE_BUTTON_LOCK);
    assert(g_events[1].kind == ANNIBALE_BUTTON_UP && g_events[1].code == ANNIBALE_BUTTON_LOCK);

    /* 3. Held wake press: reported immediately on poll 1 without requiring 2nd 16 ms sample; trailing release edge does not double-press. */
    g_now += 500ULL * NSEC_PER_MSEC;
    g_pon_regs[CH_IRQ_STATUS / 4] = PON_KPDPWR;
    g_pon_latched = PON_KPDPWR;
    g_pon_rt_status = PON_KPDPWR;
    key_interrupt(NULL, KEY_INTID);
    key_interrupts_rearm(&answered, &latched);
    buttons_poll(latched.pon, latched.pin, true);
    assert(power.down && power.presses == 2 && g_event_count == 3 && g_events[2].kind == ANNIBALE_BUTTON_DOWN);
    /* Release observed via 2 polls. */
    g_now += 20ULL * NSEC_PER_MSEC;
    g_pon_rt_status = 0;
    buttons_poll(0, 0, false);
    g_now += 16ULL * NSEC_PER_MSEC;
    buttons_poll(0, 0, false);
    assert(!power.down && g_event_count == 4 && g_events[3].kind == ANNIBALE_BUTTON_UP);
    /* Trailing release IRQ arrives 10 ms later (< 100 ms guard) right as thread enters rest: MUST NOT synthesize tap. */
    g_now += 10ULL * NSEC_PER_MSEC;
    g_pon_regs[CH_IRQ_STATUS / 4] = PON_KPDPWR;
    g_pon_latched = PON_KPDPWR;
    key_interrupt(NULL, KEY_INTID);
    key_interrupts_rearm(&answered, &latched);
    buttons_poll(latched.pon, latched.pin, true);
    assert(power.presses == 2 && key_latched_taps == 1 && g_event_count == 4);

    /* 4. Stray IRQ storm (64 foreign IRQs) masks temporarily WITHOUT losing key_trusted, uses dark cooldown, and auto-rearms. */
    g_panel_dark = true;
    for (unsigned i = 0; i < KEY_STRAYS; i++) {
        assert(!g_spi_masked);
        key_interrupt(NULL, KEY_INTID);
    }
    assert(g_spi_masked && key_irq_masked && key_trusted && g_spi_mask_calls == 1);
    key_interrupts_rearm(&answered, &latched);
    assert(key_unmask_at == g_now + KEY_UNMASK_MIN_MS * NSEC_PER_MSEC);
    assert(key_unmask_ms == KEY_UNMASK_MIN_MS * 2u);
    /* During dark cooldown, key_wait uses capped cooldown deadline instead of 16 ms delay_for_interval. */
    unsigned delays_before = g_delay_calls;
    key_wait(answered, true);
    assert(g_delay_calls == delays_before && g_last_wait_deadline == key_unmask_at);
    /* Advance past cooldown -> auto-rearms KEY_INTID! */
    g_now = key_unmask_at;
    key_interrupts_rearm(&answered, &latched);
    assert(!g_spi_masked && !key_irq_masked && key_irq_rearms == 1 && g_spi_unmask_calls == 1);
    /* Second consecutive storm doubles cooldown to 400 ms. */
    for (unsigned i = 0; i < KEY_STRAYS; i++) key_interrupt(NULL, KEY_INTID);
    key_interrupts_rearm(&answered, &latched);
    assert(key_unmask_at == g_now + 400ULL * NSEC_PER_MSEC);
    g_now = key_unmask_at;
    key_interrupts_rearm(&answered, &latched);
    assert(!g_spi_masked && key_irq_rearms == 2);
    /* Genuine key IRQ resets backoff back to 200 ms. */
    g_pon_regs[CH_IRQ_STATUS / 4] = PON_KPDPWR;
    g_pon_latched = PON_KPDPWR;
    key_interrupt(NULL, KEY_INTID);
    key_interrupts_rearm(&answered, &latched);
    assert(key_unmask_ms == KEY_UNMASK_MIN_MS);

    /* 5. Stale latch accumulated during masked cooldown MUST be cleared on unmask (no phantom tap). */
    for (unsigned i = 0; i < KEY_STRAYS; i++) key_interrupt(NULL, KEY_INTID);
    assert(key_irq_masked);
    key_interrupts_rearm(&answered, &latched);
    g_pon_latched = PON_KPDPWR;
    g_pin_latched = GPIO_LEVEL;
    g_now = key_unmask_at;
    key_interrupts_rearm(&answered, &latched);
    assert(!key_irq_masked && g_pon_latched == 0 && g_pin_latched == 0);
    assert(latched.pon == 0 && latched.pin == 0);

    /* 6. Partial IRQ init (PON failed while PIN succeeded) MUST NOT sleep KEY_REST_MS (no 1 Hz degradation). */
    g_panel_dark = false;
    key_channel[KEY_CHANNEL_PON] = 0;
    assert(!key_all_usable_armed());
    unsigned delays_partial = g_delay_calls;
    key_wait(answered, true);
    assert(g_delay_calls == delays_partial + 1);
    key_channel[KEY_CHANNEL_PON] = (vm_offset_t)g_pon_regs;
    assert(key_all_usable_armed());

    /* 7. Simultaneous Power + VolUp (screenshot) and Power + VolDown (SOS/poweroff) chords track independently. */
    g_now += 500ULL * NSEC_PER_MSEC;
    unsigned ev_base = g_event_count;
    g_pon_regs[CH_IRQ_STATUS / 4] = PON_KPDPWR;
    g_pin_regs[CH_IRQ_STATUS / 4] = GPIO_LEVEL;
    g_pon_latched = PON_KPDPWR;
    g_pin_latched = GPIO_LEVEL;
    g_pon_rt_status = PON_KPDPWR;
    g_pin_rt_status = 0; /* active low -> VolUp held */
    key_interrupt(NULL, KEY_INTID);
    key_interrupts_rearm(&answered, &latched);
    buttons_poll(latched.pon, latched.pin, true);
    assert(power.down && volume_up.down && !volume_down.down);
    assert(g_event_count == ev_base + 2);
    assert(g_events[ev_base].kind == ANNIBALE_BUTTON_DOWN && g_events[ev_base].code == ANNIBALE_BUTTON_LOCK);
    assert(g_events[ev_base + 1].kind == ANNIBALE_BUTTON_DOWN && g_events[ev_base + 1].code == ANNIBALE_BUTTON_VOLUME_UP);
    g_now += 100ULL * NSEC_PER_MSEC;
    g_pon_rt_status = 0;
    g_pin_rt_status = GPIO_LEVEL;
    buttons_poll(0, 0, false);
    g_now += 16ULL * NSEC_PER_MSEC;
    buttons_poll(0, 0, false);
    assert(!power.down && !volume_up.down && g_event_count == ev_base + 4);
    assert(g_events[ev_base + 2].kind == ANNIBALE_BUTTON_UP && g_events[ev_base + 2].code == ANNIBALE_BUTTON_LOCK);
    assert(g_events[ev_base + 3].kind == ANNIBALE_BUTTON_UP && g_events[ev_base + 3].code == ANNIBALE_BUTTON_VOLUME_UP);

    puts("Buttons wake IRQ (short wake tap, trailing-release guard, stray cooldown/clear, partial IRQ, chords): PASS");
    return 0;
}
'''


def extract_func(src: str, signature: str) -> str:
    return src[src.index(signature):].split("\n}\n", 1)[0] + "\n}\n"


def main() -> None:
    btn_c = BTN_C.read_text()
    btn_irq = BTN_IRQ_INC.read_text()
    funcs = (
        extract_func(btn_c, "static void\nnow_text(")
        + "\n"
        + extract_func(btn_c, "static void\nbutton_look(")
        + "\nstatic void button_look_latched(struct button *b, bool pressed, bool latched, bool was_resting);\n"
        + extract_func(btn_c, "static void\nbuttons_poll(")
        + "\n"
        + btn_irq
        + "\n"
        + extract_func(btn_c, "static void\nbutton_look_latched(")
        + "\n"
        + extract_func(btn_c, "static bool\nbutton_rests(")
    )
    code = HARNESS.replace("__BUTTON_FUNCS__", funcs)
    with tempfile.TemporaryDirectory(prefix="buttons-irq-") as td:
        src = Path(td) / "test.c"
        exe = Path(td) / "test"
        src.write_text(code)
        subprocess.run([
            "clang", "-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
            "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
            str(src), "-o", str(exe),
        ], check=True)
        subprocess.run([str(exe)], check=True, timeout=30)


if __name__ == "__main__":
    main()
