#!/usr/bin/env python3
"""Host ASan+UBSan regression tests for annibale_cpufreq_park.inc.

Verifies SPI/LPI anchor core preservation (CPU 0 on K90 cpumask=0x3f bootcpu=5,
matching gic_spi_default_route() and Wi-Fi ITS LPI affinity), immediate fast-cluster
re-parking on 95 C CPU thermal cut and >= 45 C battery thermal emergency, and strict
launch-boost unplace-before-repark ordering.
"""
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
PARK_INC = ROOT / "xnu/files/bsd/dev/annibale/annibale_cpufreq_park.inc"

HARNESS = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define MAX_CORES       8
#define PERF_DOMAINS    2
#define TICK_MS         50
#define NSEC_PER_MSEC   1000000ULL
#define MIN(a, b)       ((a) < (b) ? (a) : (b))
#define MAX(a, b)       ((a) > (b) ? (a) : (b))
#define SYSCTL_INT(...)

typedef struct {
    unsigned int num_cpus;
    struct { uint32_t phys_id; } cpus[MAX_CORES];
} ml_topology_info_t;

static struct {
    uint32_t khz[16];
    uint32_t limit;
    bool     hot;
} perf_domain[PERF_DOMAINS];

static uint8_t batt_thermal_state;

/* Deterministic event log to prove unplace-before-repark ordering. */
enum { EV_RECOMMEND = 1, EV_UNPLACE = 2, EV_APPLY = 3 };
static struct { int kind; uint32_t arg; } events[64];
static unsigned nevent;
static uint32_t last_recommended;
static bool mock_lb_active;
static bool mock_lb_unplaced;
static uint32_t mock_lb_apply_mask;
static uint32_t mock_boot_park = 1;
static bool mock_has_boot_park;

static void
nanoseconds_to_absolutetime(uint64_t ns, uint64_t *out)
{
    *out = ns;
}

static bool
PE_parse_boot_argn(const char *name, void *val, int size)
{
    if (strcmp(name, "cpufreq_park") == 0 && mock_has_boot_park && size == 4) {
        *(uint32_t *)val = mock_boot_park;
        return true;
    }
    return false;
}

static void
annibale_tl(const char *fmt, ...)
{
    (void)fmt;
}

void
sched_perfcontrol_update_recommended_cores(uint32_t recommended_cores)
{
    last_recommended = recommended_cores;
    if (nevent < 64) {
        events[nevent].kind = EV_RECOMMEND;
        events[nevent].arg = recommended_cores;
        nevent++;
    }
}

static void
launch_boost_init(uint32_t fast_mask, uint32_t allowed_mask)
{
    (void)fast_mask;
    (void)allowed_mask;
}

static bool
launch_boost_tick_and_unplace(uint64_t now, bool thermal_blocked, uint32_t fast_mask, uint32_t allowed_mask)
{
    (void)now;
    (void)fast_mask;
    (void)allowed_mask;
    if (thermal_blocked && mock_lb_active) {
        mock_lb_active = false;
        mock_lb_unplaced = true;
        if (nevent < 64) {
            events[nevent].kind = EV_UNPLACE;
            events[nevent].arg = 0;
            nevent++;
        }
    }
    return !thermal_blocked && mock_lb_active;
}

static void
launch_boost_apply_pending(uint32_t recommended_mask)
{
    mock_lb_apply_mask = recommended_mask;
    if (nevent < 64) {
        events[nevent].kind = EV_APPLY;
        events[nevent].arg = recommended_mask;
        nevent++;
    }
}

#include "annibale_cpufreq_park.inc"

static void
reset_state(const ml_topology_info_t *topo)
{
    memset(&park, 0, sizeof(park));
    memset(perf_domain, 0, sizeof(perf_domain));
    memset(events, 0, sizeof(events));
    nevent = 0;
    last_recommended = 0;
    batt_thermal_state = 0;
    park_enabled = 1;
    mock_lb_active = false;
    mock_lb_unplaced = false;
    mock_lb_apply_mask = 0;
    mock_has_boot_park = false;
    for (uint32_t i = 0; i < 16; i++) {
        perf_domain[0].khz[i] = 500000u + i * 200000u;
        perf_domain[1].khz[i] = 1000000u + i * 220000u;
    }
    perf_domain[0].limit = 15;
    perf_domain[1].limit = 15;
    park_init(topo);
}

int
main(void)
{
    /* K90 topology: CPU 0,2,4,5 medium (0x35), CPU 1,3 fast (0x0a). */
    const ml_topology_info_t k90 = {
        6, { { 0x500 }, { 0x10000 }, { 0x400 }, { 0x10100 }, { 0x300 }, { 0x200 } }
    };
    uint32_t busy[MAX_CORES] = { 0 };
    uint32_t need[PERF_DOMAINS] = { 0, 0 };

    /* 1. SPI/LPI anchor core CPU 0 is never evicted even when busiest or tied at 0. */
    reset_state(&k90);
    assert(park.medium == 0x35u && park.fast == 0x0au && park.irq_anchor == 0x01u);
    /* Saturated CPU 0 + CPU 4 -> CPU 0 kept, CPU 4 & CPU 2 evicted -> 0x2b ({0,1,3,5}). */
    busy[0] = 1000; busy[4] = 1000; busy[2] = 50; busy[5] = 50;
    assert(park_heavy_set(busy) == 0x2bu);
    /* Saturated CPU 0 + CPU 5 + CPU 2 -> CPU 0 kept, CPU 5 & CPU 2 evicted -> 0x1b ({0,1,3,4}). */
    busy[0] = 1000; busy[5] = 900; busy[2] = 800; busy[4] = 100;
    assert(park_heavy_set(busy) == 0x1bu);
    /* All-zero tie-break during launch boost -> CPU 0 still kept (evicts CPU 2 & CPU 4 -> 0x2b). */
    memset(busy, 0, sizeof(busy));
    assert(park_heavy_set(busy) == 0x2bu);
    assert((park_heavy_set(busy) & park.irq_anchor) == park.irq_anchor);

    /* 2. 2-medium + 2-fast topology preserves anchor CPU 0 and evicts only CPU 1. */
    const ml_topology_info_t small_amp = {
        4, { { 0x00000 }, { 0x00100 }, { 0x10000 }, { 0x10100 } }
    };
    reset_state(&small_amp);
    assert(park.medium == 0x03u && park.fast == 0x0cu && park.irq_anchor == 0x01u);
    busy[0] = 1000; busy[1] = 100;
    assert(park_heavy_set(busy) == 0x0du);

    /* 3. CPU1 95 C thermal cut (hot=true, limit=0) immediately re-parks cluster 1
     *    even while saturated (all_busy=true) instead of holding fast cores ON at 1017 MHz. */
    reset_state(&k90);
    memset(busy, 0, sizeof(busy));
    park_measure(busy, need, 100ULL * NSEC_PER_MSEC);
    assert(park.now == 0x35u && park_parked(1));
    for (int i = 0; i < 6; i++) busy[i] = 1000;
    need[0] = 3500000u; need[1] = 3500000u;
    park_measure(busy, need, 150ULL * NSEC_PER_MSEC);
    park_measure(busy, need, 200ULL * NSEC_PER_MSEC);
    assert(!park_parked(1) && (park.now & 0x0au) == 0x0au && (park.now & 0x01u) == 0x01u);
    /* Now cluster 1 hits 95 C cut while all cores stay 100% busy. */
    perf_domain[1].hot = true;
    perf_domain[1].limit = 0;
    park_measure(busy, need, 250ULL * NSEC_PER_MSEC);
    assert(park_parked(1) && park.now == 0x35u && last_recommended == 0x35u);
    /* Must NOT unpark again while still blocked. */
    park_measure(busy, need, 300ULL * NSEC_PER_MSEC);
    park_measure(busy, need, 350ULL * NSEC_PER_MSEC);
    assert(park_parked(1) && park.now == 0x35u);

    /* 4. park_launch_sync() unplaces launch-boosted thread STRICTLY BEFORE re-parking on thermal cut. */
    reset_state(&k90);
    memset(busy, 0, sizeof(busy));
    park_measure(busy, need, 100ULL * NSEC_PER_MSEC);
    assert(park_parked(1));
    mock_lb_active = true;
    park_launch_sync(120ULL * NSEC_PER_MSEC);
    assert(!park_parked(1) && (park.now & 0x01u) == 0x01u && mock_lb_apply_mask == park.now);
    nevent = 0;
    batt_thermal_state = 2; /* battery >= 45 C emergency */
    park_launch_sync(140ULL * NSEC_PER_MSEC);
    assert(mock_lb_unplaced && park_parked(1) && park.now == 0x35u);
    assert(nevent == 2 && events[0].kind == EV_UNPLACE && events[1].kind == EV_RECOMMEND && events[1].arg == 0x35u);

    /* 5. Battery >= 45 C also immediately re-parks in park_measure() and recovers cleanly once < 43 C. */
    reset_state(&k90);
    memset(busy, 0, sizeof(busy));
    need[0] = need[1] = 0;
    park_measure(busy, need, 100ULL * NSEC_PER_MSEC);
    for (int i = 0; i < 6; i++) busy[i] = 900;
    need[0] = 3200000u; need[1] = 3200000u;
    park_measure(busy, need, 150ULL * NSEC_PER_MSEC);
    park_measure(busy, need, 200ULL * NSEC_PER_MSEC);
    assert(!park_parked(1));
    batt_thermal_state = 2;
    park_measure(busy, need, 250ULL * NSEC_PER_MSEC);
    assert(park_parked(1) && park.now == 0x35u);
    batt_thermal_state = 1; /* warm (42 C) allows unpark bounded to boost */
    park_measure(busy, need, 300ULL * NSEC_PER_MSEC);
    park_measure(busy, need, 350ULL * NSEC_PER_MSEC);
    assert(!park_parked(1) && (park.now & 0x01u) == 0x01u);

    /* 6. cpufreq_park=0 keeps all 6 cores recommended even when fast_blocked. */
    park_enabled = 0;
    batt_thermal_state = 2;
    park_measure(busy, need, 400ULL * NSEC_PER_MSEC);
    assert(park.now == 0x3fu);

    puts("annibale cpufreq park: ok");
    return 0;
}
'''

with tempfile.TemporaryDirectory() as tmp:
    c = Path(tmp) / "test_park.c"
    exe = Path(tmp) / "test_park"
    c.write_text(HARNESS)
    subprocess.run([
        "cc", "-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
        "-Wno-unused-function", "-fsanitize=address,undefined",
        "-fno-sanitize-recover=all", "-I", str(PARK_INC.parent),
        "-o", str(exe), str(c),
    ], check=True)
    subprocess.run([str(exe)], check=True)
