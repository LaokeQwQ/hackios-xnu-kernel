#!/usr/bin/env python3
"""Host ASan+UBSan tests and compiled mutations for #62 / P33 lock, IRQ-off log, and stuck-CPU hardening.

Compiles production functions extracted directly from:
- xnu/files/osfmk/arm64/loader_return.c (loader_log_acquire, loader_log_write, loader_log_putc,
  loader_log_line, loader_log_line_sync, loader_log_put_locked, loader_return_quiescing, loader_log_puts)
- xnu/files/bsd/dev/annibale/annibale_buttons.c (spmi_lock_bypass, annibale_spmi_lock,
  annibale_spmi_unlock, spmi_read)
- xnu/files/osfmk/arm64/annibale_stuck_cpu.h (annibale_stuck_verdict, annibale_stuck_verdict_name)
"""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
LOADER_C = (ROOT / "xnu/files/osfmk/arm64/loader_return.c").read_text()
BUTTONS_C = (ROOT / "xnu/files/bsd/dev/annibale/annibale_buttons.c").read_text()
REBOOT_INC = (ROOT / "xnu/files/bsd/dev/annibale/annibale_reboot_probe.inc").read_text()
PSCI_C = (ROOT / "xnu/files/osfmk/arm64/psci_smp.c").read_text()
STUCK_H = (ROOT / "xnu/files/osfmk/arm64/annibale_stuck_cpu.h").read_text()
PATCH_114 = (ROOT / "xnu26/patches/114-osfmk%kern%lock_ticket.c.patch").read_text()
PATCH_115 = (ROOT / "xnu26/patches/115-osfmk%kern%locks.c.patch").read_text()
SERIES = (ROOT / "xnu26/patches/series").read_text()


def extract_fn(src: str, sig: str) -> str:
    m = re.search(r"^" + re.escape(sig) + r"\(.*?^}\n", src, re.M | re.S)
    assert m is not None, f"missing function: {sig}"
    return m.group(0)


# Static contract checks across patches, reboot probe, and psci_smp.c
assert 'annibale_stuck_cpu_dump("lck_ticket_timeout", 1u << lsti->owner_cpu, true);' in PATCH_114
assert 'annibale_stuck_cpu_dump("hw_spin_timeout", 1u << lsti->owner_cpu, true);' in PATCH_115
assert "114-osfmk%kern%lock_ticket.c.patch" in SERIES
assert "115-osfmk%kern%locks.c.patch" in SERIES
assert "loader_log_putc" not in PSCI_C
assert "poke=%d" in PSCI_C
assert "LCK_MTX_DECLARE(spmi_hv_lock" in BUTTONS_C
assert "LCK_SPIN_DECLARE(spmi_hv_lock" not in BUTTONS_C
assert REBOOT_INC.index("annibale_spmi_lock();") < REBOOT_INC.index("start = mach_absolute_time();")

loader_fns = "\n".join([
    extract_fn(LOADER_C, "static bool\nloader_log_acquire"),
    extract_fn(LOADER_C, "void\nloader_log_write"),
    extract_fn(LOADER_C, "void\nloader_log_putc"),
    extract_fn(LOADER_C, "void\nloader_log_line"),
    extract_fn(LOADER_C, "void\nloader_log_line_sync"),
    extract_fn(LOADER_C, "static void\nloader_log_put_locked"),
    extract_fn(LOADER_C, "bool\nloader_return_quiescing"),
    extract_fn(LOADER_C, "static void\nloader_log_puts"),
])

buttons_fns = "\n".join([
    extract_fn(BUTTONS_C, "static bool\nspmi_lock_bypass"),
    extract_fn(BUTTONS_C, "void\nannibale_spmi_lock"),
    extract_fn(BUTTONS_C, "void\nannibale_spmi_unlock"),
    extract_fn(BUTTONS_C, "static const char *\nspmi_read"),
])

# Replace inline asm dsb in loader_log_line_sync with a counter hook for host compilation.
loader_fns = loader_fns.replace('__asm__ volatile ("dsb sy" : : : "memory");', "mock_dsb_sy();")

HARNESS = r'''
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define LOADER_LOG_SIZE 1024u
#define LOADER_LOG_HEAD 128u
#define LOADER_LOG_RING 512u
#define DAIFSC_IRQF     0x2u
#define DAIFSC_FIQF     0x1u

#define relaxed __ATOMIC_RELAXED
#define acquire __ATOMIC_ACQUIRE
#define release __ATOMIC_RELEASE

static char loader_log[LOADER_LOG_SIZE];
static uint32_t loader_log_len;
static uint32_t loader_log_ring_at;
static bool loader_log_wrapped;
static bool loader_log_linear;
static volatile bool loader_panicked;
static uint32_t loader_log_lock;

static uint64_t mock_daif;
static unsigned mock_daif_mask_count;
static unsigned mock_cmpxchg_calls;
static unsigned mock_yield_calls;
static unsigned mock_yield_release_at;
static unsigned mock_clean_calls;
static unsigned mock_clean_while_irq_off;
static unsigned mock_dsb_calls;

static uint32_t mock_atomic_load_u32(uint32_t *p) { return *p; }
static void mock_atomic_store_u32(uint32_t *p, uint32_t v) { *p = v; }
static bool mock_atomic_cmpxchg_u32(uint32_t *p, uint32_t expected, uint32_t desired) {
    mock_cmpxchg_calls++;
    if (*p == expected) {
        *p = desired;
        return true;
    }
    return false;
}

typedef void *thread_t;
#define THREAD_NULL ((thread_t)0)
static thread_t mock_atomic_load_ptr(thread_t *p) { return *p; }
static void mock_atomic_store_ptr(thread_t *p, thread_t v) { *p = v; }

#define os_atomic_load(p, mo) _Generic((p), \
    uint32_t *: mock_atomic_load_u32, \
    thread_t *: mock_atomic_load_ptr)(p)
#define os_atomic_store(p, v, mo) _Generic((p), \
    uint32_t *: mock_atomic_store_u32, \
    thread_t *: mock_atomic_store_ptr)((p), (v))
#define os_atomic_cmpxchg(p, e, d, mo) mock_atomic_cmpxchg_u32((p), (e), (d))

static uint64_t mock_rsr64(const char *reg) {
    assert(strcmp(reg, "DAIF") == 0);
    return mock_daif;
}
static void mock_wsr(const char *reg, uint64_t val) {
    assert(strcmp(reg, "DAIFSet") == 0);
    mock_daif |= (val << 6);
    mock_daif_mask_count++;
}
static void mock_wsr64(const char *reg, uint64_t val) {
    assert(strcmp(reg, "DAIF") == 0);
    mock_daif = val;
}
static void mock_yield(void) {
    mock_yield_calls++;
    if (mock_yield_release_at != 0 && mock_yield_calls == mock_yield_release_at) {
        loader_log_lock = 0;
    }
}
static void loader_cache_clean_range(uintptr_t start, uintptr_t end) {
    (void)start; (void)end;
    mock_clean_calls++;
    if ((mock_daif & ((DAIFSC_IRQF | DAIFSC_FIQF) << 6)) != 0) {
        mock_clean_while_irq_off++;
    }
}
static void mock_dsb_sy(void) { mock_dsb_calls++; }

#define __builtin_arm_rsr64(r) mock_rsr64(r)
#define __builtin_arm_wsr(r, v) mock_wsr((r), (v))
#define __builtin_arm_wsr64(r, v) mock_wsr64((r), (v))
#define __builtin_arm_yield() mock_yield()

static void loader_log_put_locked(char c);

''' + loader_fns + r'''

#undef __builtin_arm_rsr64
#undef __builtin_arm_wsr
#undef __builtin_arm_wsr64
#undef __builtin_arm_yield

/* --- Production SPMI mutex + bypass + post-lock timeout test --- */
#define NSEC_PER_USEC   1000ULL
#define READ_TIMEOUT_US 2000u
#define ARB_SYSTEM      0u
#define CH_CMD          0x00u
#define CH_STATUS       0x08u
#define CH_RDATA0       0x18u
#define CH_RDATA1       0x1cu
#define CMD_OPC(o)      ((uint32_t)(o) << 27)
#define CMD_REG(r)      ((uint32_t)(r) << 4)
#define OPC_EXT_READL   1u
#define OPC_EXT_READ    13u
#define STATUS_DONE     (1u << 0)
#define STATUS_FAILURE  (1u << 1)
#define STATUS_DENIED   (1u << 2)
#define STATUS_DROPPED  (1u << 3)

typedef uintptr_t vm_offset_t;
struct peripheral {
    const char *name;
    uint16_t ppid;
    uint8_t function;
    uint16_t channel;
    bool found, exact;
    unsigned owner;
};
static struct {
    uint64_t reads, failed, total_ns, longest_ns, last_ns;
} bus;

static uint32_t spmi_hv_lock;
static thread_t spmi_mtx_owner;
static thread_t mock_cur_thread = (thread_t)0x1000;
static bool mock_irqs_enabled = true;
static unsigned int kernel_debugger_entry_count = 0;
static unsigned mock_mtx_lock_calls, mock_mtx_unlock_calls;
static uint64_t mock_now_ns = 1000000ULL;
static uint64_t mock_lock_wait_ns = 0;
static vm_offset_t arb_obsrvr = 0x100000UL;
static unsigned mock_status_polls;
static unsigned mock_done_on_poll = 2;
static uint32_t mock_rdata0 = 0x12345678u;

static bool ml_get_interrupts_enabled(void) { return mock_irqs_enabled; }
static thread_t current_thread(void) { return mock_cur_thread; }
static void lck_mtx_lock(uint32_t *l) {
    assert(mock_irqs_enabled && kernel_debugger_entry_count == 0);
    assert(*l == 0); /* would deadlock if mutex were held by a stopped CPU */
    mock_mtx_lock_calls++;
    mock_now_ns += mock_lock_wait_ns;
    *l = 1;
}
static void lck_mtx_unlock(uint32_t *l) {
    assert(mock_irqs_enabled && kernel_debugger_entry_count == 0);
    assert(*l == 1);
    mock_mtx_unlock_calls++;
    *l = 0;
}
static uint64_t mach_absolute_time(void) { return mock_now_ns; }
static void nanoseconds_to_absolutetime(uint64_t ns, uint64_t *out) { *out = ns; }
static void absolutetime_to_nanoseconds(uint64_t ticks, uint64_t *out) { *out = ticks; }
static void wr(vm_offset_t addr, uint32_t val) { (void)addr; (void)val; mock_status_polls = 0; }
static uint32_t rd(vm_offset_t addr) {
    uint32_t off = (uint32_t)(addr & 0x1fu);
    if (off == CH_STATUS) {
        mock_status_polls++;
        mock_now_ns += 5000ULL; /* 5 us per poll */
        return mock_status_polls >= mock_done_on_poll ? STATUS_DONE : 0u;
    }
    if (off == CH_RDATA0) return mock_rdata0;
    return 0u;
}

''' + buttons_fns + r'''

/* --- Stuck-CPU verdict header --- */
''' + STUCK_H + r'''

int main(void) {
    /* 1. loader_log_write & loader_log_puts acquire lock once per string and strip '\r'. */
    mock_daif = 0; mock_daif_mask_count = 0; mock_cmpxchg_calls = 0;
    loader_log_puts("alpha\r\nbeta\n");
    assert(mock_daif == 0 && mock_daif_mask_count == 1 && mock_cmpxchg_calls == 1);
    assert(loader_log_len == 11 && memcmp(loader_log, "alpha\nbeta\n", 11) == 0);

    /* 2. TTAS loader_log_acquire avoids cmpxchg while lock is held. */
    loader_log_lock = 1;
    mock_cmpxchg_calls = 0;
    mock_yield_calls = 0;
    mock_yield_release_at = 5;
    loader_log_write("ok", 2);
    assert(mock_yield_calls == 5 && mock_cmpxchg_calls == 1 && loader_log_lock == 0);
    assert(loader_log_len == 13 && memcmp(loader_log + 11, "ok", 2) == 0);

    /* 3. loader_log_line_sync restores DAIF before cleaning up to 2 MiB of cache lines. */
    mock_daif = 0;
    mock_clean_calls = 0;
    mock_clean_while_irq_off = 0;
    mock_dsb_calls = 0;
    loader_log_line_sync("sync\n");
    assert(mock_daif == 0 && mock_clean_calls == 5 && mock_clean_while_irq_off == 0 && mock_dsb_calls == 1);
    assert(loader_log_lock == 0 && loader_log_len == 18 && memcmp(loader_log + 13, "sync\n", 5) == 0);

    /* 4. loader_return_quiescing tracks linearize and panic flags. */
    assert(!loader_return_quiescing());
    loader_log_linear = true;
    assert(loader_return_quiescing());
    loader_log_linear = false;
    loader_panicked = true;
    assert(loader_return_quiescing());
    loader_panicked = false;

    /* 5. Normal SPMI read uses sleeping mutex and does not let mutex wait eat the 2 ms bus timeout. */
    struct peripheral p = { .name = "pon", .ppid = 0x013, .function = 0x13, .channel = 3, .found = true, .exact = true };
    uint8_t out[4] = { 0 };
    mock_irqs_enabled = true;
    kernel_debugger_entry_count = 0;
    mock_mtx_lock_calls = 0;
    mock_mtx_unlock_calls = 0;
    mock_lock_wait_ns = 5000000ULL; /* 5 ms > 2 ms READ_TIMEOUT_US */
    mock_done_on_poll = 2;
    assert(spmi_read(&p, 0x10, out, 4) == NULL);
    assert(mock_mtx_lock_calls == 1 && mock_mtx_unlock_calls == 1 && spmi_hv_lock == 0 && spmi_mtx_owner == THREAD_NULL);
    assert(out[0] == 0x78 && out[1] == 0x56 && out[2] == 0x34 && out[3] == 0x12);

    /* 6. Panic / IRQ-off / loader_return quiesce bypasses mutex even if a stopped CPU left it held. */
    spmi_hv_lock = 1;
    spmi_mtx_owner = (thread_t)0xdead;
    loader_log_linear = true;
    assert(spmi_read(&p, 0x10, out, 4) == NULL);
    assert(mock_mtx_lock_calls == 1 && mock_mtx_unlock_calls == 1 && spmi_hv_lock == 1);
    loader_log_linear = false;

    kernel_debugger_entry_count = 1;
    assert(spmi_read(&p, 0x10, out, 4) == NULL);
    assert(mock_mtx_lock_calls == 1 && mock_mtx_unlock_calls == 1);
    kernel_debugger_entry_count = 0;

    mock_irqs_enabled = false;
    assert(spmi_read(&p, 0x10, out, 4) == NULL);
    assert(mock_mtx_lock_calls == 1 && mock_mtx_unlock_calls == 1);
    mock_irqs_enabled = true;
    spmi_hv_lock = 0;
    spmi_mtx_owner = THREAD_NULL;

    /* 7. Stuck-CPU verdict distinguishes IRQ-enabled (answers) vs IRQ-masked when poke=true. */
    struct annibale_stuck_view alive = { .idle_in = 10, .idle_out = 20, .irq_in = 10, .irq_out = 20, .poked = true, .poke_irqs = 1 };
    struct annibale_stuck_view masked = { .idle_in = 10, .idle_out = 20, .irq_in = 10, .irq_out = 20, .poked = true, .poke_irqs = 0 };
    struct annibale_stuck_view unpoked = { .idle_in = 10, .idle_out = 20, .irq_in = 10, .irq_out = 20, .poked = false, .poke_irqs = 5 };
    assert(annibale_stuck_verdict(&alive) == ANNIBALE_STUCK_ANSWERS);
    assert(annibale_stuck_verdict(&masked) == ANNIBALE_STUCK_IN_THREAD);
    assert(annibale_stuck_verdict(&unpoked) == ANNIBALE_STUCK_IN_THREAD);

    printf("#62/P33 lock, log DAIF/TTAS, SPMI mutex/bypass, and stuck-CPU probe checks passed\n");
    return 0;
}
'''

with tempfile.TemporaryDirectory(prefix="lock-hardening-") as td:
    c = Path(td) / "hardening.c"
    exe = Path(td) / "hardening"
    c.write_text(HARNESS)
    subprocess.run(
        ["clang", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
         "-fsanitize=address,undefined", "-fno-sanitize-recover=all", str(c), "-o", str(exe)],
        check=True,
    )
    subprocess.run([str(exe)], check=True)

    mutations = [
        (
            "DAIF restored after cache clean",
            '__builtin_arm_wsr64("DAIF", daif);\n\tloader_cache_clean_range((uintptr_t)loader_log, (uintptr_t)loader_log + len);',
            'loader_cache_clean_range((uintptr_t)loader_log, (uintptr_t)loader_log + len);\n\t__builtin_arm_wsr64("DAIF", daif);',
        ),
        (
            "TTAS relaxed load removed",
            "if (os_atomic_load(&loader_log_lock, relaxed) == 0 &&\n\t\t    os_atomic_cmpxchg(&loader_log_lock, 0, 1, acquire)) {",
            "if (os_atomic_cmpxchg(&loader_log_lock, 0, 1, acquire)) {",
        ),
        (
            "SPMI panic/return bypass removed",
            "return !ml_get_interrupts_enabled() || kernel_debugger_entry_count != 0 || loader_return_quiescing();",
            "return false;",
        ),
        (
            "spmi_read timeout captured before lock",
            "annibale_spmi_lock();\n\tstart = mach_absolute_time();",
            "start = mach_absolute_time();\n\tannibale_spmi_lock();",
        ),
    ]
    for label, orig, broken in mutations:
        assert orig in HARNESS, f"mutation target missing: {label}"
        mc = Path(td) / "mut.c"
        me = Path(td) / "mut"
        mc.write_text(HARNESS.replace(orig, broken, 1))
        subprocess.run(
            ["clang", "-std=gnu11", "-Wno-unused-function", str(mc), "-o", str(me)],
            check=True,
        )
        rc = subprocess.run([str(me)], capture_output=True).returncode
        assert rc != 0, f"mutation unexpectedly passed: {label}"

print("ALL #62/P33 lock hardening tests and 4/4 compiled mutations passed")
