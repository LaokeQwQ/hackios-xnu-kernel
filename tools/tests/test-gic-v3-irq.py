#!/usr/bin/env python3
"""Replay acknowledged GICv3 INTIDs through the production IRQ handler."""
from pathlib import Path
import re
import subprocess
import tempfile

SRC = Path(__file__).resolve().parents[2] / "xnu/files/osfmk/arm64/gic_v3_irq.c"

HARNESS = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#ifndef __unused
#define __unused __attribute__((unused))
#endif
#define TRUE true
#define ISB_SY 0
#define __builtin_arm_isb(...) ((void)0)
#define __builtin_arm_rsr64(reg) read_iar()
#define __builtin_arm_wsr64(reg, value) write_eoir(value)
#define os_atomic_inc(ptr, order) (++*(ptr))

static uint64_t gic_active_iar[1], gic_unhandled_count, gic_unhandled_lpis[1];
static uint32_t gic_last_unhandled, masked, owned_lpi;
static uint64_t pending[3], eoir[3];
static unsigned reads, completions, timers, lpi_calls;
static struct { int cpu_decrementer; } cpu_data;
#define getCpuDatap() (&cpu_data)

static uint64_t read_iar(void)
{
    assert(reads < sizeof(pending) / sizeof(*pending));
    return pending[reads++];
}

static void write_eoir(uint64_t value)
{
    assert(completions < sizeof(eoir) / sizeof(*eoir));
    assert(gic_active_iar[0] == (value | GIC_IAR_TAKEN));
    eoir[completions++] = value;
}

static int cpu_number(void) { return 0; }
static void gic_prof_sample(int cpu) { assert(cpu == 0); }
static void rtclock_intr(bool intr) { assert(intr); timers++; }
static void gic_mask(uint32_t intid) { assert(intid < 1020); masked = intid; }
static bool gic_lpi_handle(uint32_t intid, int cpu)
{
    assert(intid >= 8192 && cpu == 0 && gic_active_iar[0] == (intid | GIC_IAR_TAKEN));
    lpi_calls++;
    return intid == owned_lpi;
}
static bool gic_spi_handle(uint32_t intid, int cpu)
{
    assert(intid < 1020 && cpu == 0);
    return false;
}
static void gic_count_signal(int cpu) { assert(cpu == 0); }
static void cpu_signal_handler(void) {}
static void psci_smp_stop_here(void) {}
"""

CASES = r"""
int main(void)
{
    pending[0] = 8192;
    pending[1] = 27;
    pending[2] = 1023;
    gic_irq_handler(0, 0, 0, 0);
    assert(reads == 1 && completions == 1 && eoir[0] == 8192 && lpi_calls == 1);
    assert(gic_active_iar[0] == 0 && gic_unhandled_lpis[0] == 1);
    assert(masked == 0 && gic_unhandled_count == 0);

    gic_irq_handler(0, 0, 0, 0);
    assert(reads == 3 && completions == 2 && eoir[1] == 27 && timers == 1);
    assert(gic_active_iar[0] == 0);

    for (unsigned id = 1020; id <= 1023; id++) {
        reads = completions = 0;
        pending[0] = id;
        gic_irq_handler(0, 0, 0, 0);
        assert(reads == 1 && completions == 0 && gic_active_iar[0] == 0);
    }

    reads = completions = 0;
    pending[0] = 172;
    pending[1] = 1023;
    gic_irq_handler(0, 0, 0, 0);
    assert(reads == 2 && completions == 1 && eoir[0] == 172);
    assert(masked == 172 && gic_unhandled_count == 1 && gic_last_unhandled == 172);
    assert(gic_unhandled_lpis[0] == 1 && gic_active_iar[0] == 0);

    /* An LPI with a handler is ended like any other interrupt, and the next one is taken in the same pass. */
    reads = completions = lpi_calls = 0;
    owned_lpi = 8227;
    pending[0] = 8227;
    pending[1] = 27;
    pending[2] = 1023;
    gic_irq_handler(0, 0, 0, 0);
    assert(reads == 3 && completions == 2 && eoir[0] == 8227 && eoir[1] == 27 && lpi_calls == 1);
    assert(timers == 2 && gic_unhandled_lpis[0] == 1 && gic_active_iar[0] == 0);
}
"""

source = SRC.read_text()
macros = "\n".join(re.findall(r"^#define GIC_(?:SGI_\w+|INTID_\w+|IAR_TAKEN)\s+[^\n]+", source, re.M))


def function(signature):
    return source[source.index(signature):].split("\n}\n", 1)[0] + "\n}\n"


with tempfile.TemporaryDirectory() as directory:
    fixture = Path(directory) / "irq.c"
    binary = fixture.with_suffix("")
    fixture.write_text(macros + "\n" + HARNESS + function("static void\ngic_irq_handler(") + CASES)
    subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-fsanitize=undefined",
                    str(fixture), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
print("GICv3 IRQ dispatch passed")
