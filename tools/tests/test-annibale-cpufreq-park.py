#!/usr/bin/env python3
"""Host ASan+UBSan regression tests for annibale_cpufreq_park.inc.

Verifies non-evicting 6-core burst unparking (keeping all medium cores including the
CPU 0 SPI/LPI anchor active when cluster 1 wakes), idle decay back to medium-only
parking after PARK_BACK_MS, immediate fast-cluster re-parking on 95 C CPU thermal cut
and >= 45 C battery thermal emergency, strict launch-boost unplace-before-repark
ordering, and clean cpufreq_park 1 -> 0 -> 1 runtime toggles.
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
    /* K90 topology: CPU 0,2,4,5 medium (0x35), CPU 1,3 fast (0x0a), all 6 cores = 0x3f. */
    const ml_topology_info_t k90 = {
        6, { { 0x500 }, { 0x10000 }, { 0x400 }, { 0x10100 }, { 0x300 }, { 0x200 } }
    };
    uint32_t busy[MAX_CORES] = { 0 };
    uint32_t need[PERF_DOMAINS] = { 0, 0 };

    /* 1. Boot enters managed parking on first idle tick, unparks ALL 6 cores (0x3f, zero medium
     *    eviction) on burst, holds while load >= PARK_BACK_KHZ, and re-parks to 0x35 after 1 s idle. */
    reset_state(&k90);
    assert(park.medium == 0x35u && park.fast == 0x0au && park.now == 0x3fu && !park.managed);
    park_measure(busy, need, 100ULL * NSEC_PER_MSEC);
    assert(park.managed && park.now == 0x35u && last_recommended == 0x35u && park_parked(1));

    busy[0] = 1000; busy[4] = 1000;
    need[0] = 3200000u; need[1] = 0u;
    park_measure(busy, need, 150ULL * NSEC_PER_MSEC);
    assert(park.now == 0x35u); /* hysteresis requires PARK_OUT_WINDOWS = 2 */
    park_measure(busy, need, 200ULL * NSEC_PER_MSEC);
    assert(!park_parked(1) && park.now == 0x3fu && last_recommended == 0x3fu && park.outs == 1u);

    /* Stays at 0x3f while either cluster needs >= PARK_BACK_KHZ (2000 MHz). */
    busy[0] = 400; busy[4] = 400;
    need[0] = 2100000u; need[1] = 1200000u;
    park_measure(busy, need, 800ULL * NSEC_PER_MSEC);
    assert(park.now == 0x3fu && park.light_since == 0u);

    /* Drops below PARK_BACK_KHZ -> starts idle countdown, stays 0x3f until PARK_BACK_MS, then 0x35. */
    need[0] = 1500000u; need[1] = 1500000u;
    park_measure(busy, need, 900ULL * NSEC_PER_MSEC);
    assert(park.now == 0x3fu && park.light_since == 900ULL * NSEC_PER_MSEC);
    park_measure(busy, need, 1850ULL * NSEC_PER_MSEC);
    assert(park.now == 0x3fu);
    park_measure(busy, need, 1900ULL * NSEC_PER_MSEC);
    assert(park_parked(1) && park.now == 0x35u && last_recommended == 0x35u);

    /* 2. 2-medium + 2-fast topology also unparks all 4 cores (0x0f) without evicting any medium core. */
    const ml_topology_info_t small_amp = {
        4, { { 0x00000 }, { 0x00100 }, { 0x10000 }, { 0x10100 } }
    };
    reset_state(&small_amp);
    memset(busy, 0, sizeof(busy));
    need[0] = need[1] = 0;
    park_measure(busy, need, 100ULL * NSEC_PER_MSEC);
    assert(park.medium == 0x03u && park.fast == 0x0cu && park.now == 0x03u);
    busy[0] = 900; busy[1] = 900;
    need[0] = 3100000u;
    park_measure(busy, need, 150ULL * NSEC_PER_MSEC);
    park_measure(busy, need, 200ULL * NSEC_PER_MSEC);
    assert(park.now == 0x0fu && last_recommended == 0x0fu);

    /* 3. CPU1 95 C thermal cut (hot=true, limit=0) immediately re-parks cluster 1
     *    even while all 6 cores stay saturated (all_busy=true). */
    reset_state(&k90);
    memset(busy, 0, sizeof(busy));
    need[0] = need[1] = 0;
    park_measure(busy, need, 100ULL * NSEC_PER_MSEC);
    assert(park.now == 0x35u && park_parked(1));
    for (int i = 0; i < 6; i++) busy[i] = 1000;
    need[0] = 3500000u; need[1] = 3500000u;
    park_measure(busy, need, 150ULL * NSEC_PER_MSEC);
    park_measure(busy, need, 200ULL * NSEC_PER_MSEC);
    assert(!park_parked(1) && park.now == 0x3fu);
    /* Now cluster 1 hits 95 C cut while all cores stay 100% busy. */
    perf_domain[1].hot = true;
    perf_domain[1].limit = 0;
    park_measure(busy, need, 250ULL * NSEC_PER_MSEC);
    assert(park_parked(1) && park.now == 0x35u && last_recommended == 0x35u);
    /* Must NOT unpark again while still blocked. */
    park_measure(busy, need, 300ULL * NSEC_PER_MSEC);
    park_measure(busy, need, 350ULL * NSEC_PER_MSEC);
    assert(park_parked(1) && park.now == 0x35u);

    /* 4. park_launch_sync() unparks all 6 cores (0x3f) on launch and unplaces launch-boosted thread
     *    STRICTLY BEFORE re-parking to 0x35 on thermal/battery emergency. */
    reset_state(&k90);
    memset(busy, 0, sizeof(busy));
    need[0] = need[1] = 0;
    park_measure(busy, need, 100ULL * NSEC_PER_MSEC);
    assert(park_parked(1));
    mock_lb_active = true;
    park_launch_sync(120ULL * NSEC_PER_MSEC);
    assert(!park_parked(1) && park.now == 0x3fu && mock_lb_apply_mask == 0x3fu);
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
    assert(!park_parked(1) && park.now == 0x3fu);
    batt_thermal_state = 2;
    park_measure(busy, need, 250ULL * NSEC_PER_MSEC);
    assert(park_parked(1) && park.now == 0x35u);
    batt_thermal_state = 1; /* warm (42 C) allows unpark bounded to boost */
    park_measure(busy, need, 300ULL * NSEC_PER_MSEC);
    park_measure(busy, need, 350ULL * NSEC_PER_MSEC);
    assert(!park_parked(1) && park.now == 0x3fu);

    /* 6. cpufreq_park 1 -> 0 -> 1 runtime toggle keeps 0x3f while off and re-parks cleanly when re-enabled. */
    park_enabled = 0;
    batt_thermal_state = 2;
    park_measure(busy, need, 400ULL * NSEC_PER_MSEC);
    assert(park.now == 0x3fu && !park.managed);
    batt_thermal_state = 0;
    memset(busy, 0, sizeof(busy));
    need[0] = need[1] = 0;
    park_enabled = 1;
    park_measure(busy, need, 450ULL * NSEC_PER_MSEC);
    assert(park.managed && park_parked(1) && park.now == 0x35u && last_recommended == 0x35u);

    puts("annibale cpufreq park: ok");
    return 0;
}
'''

with tempfile.TemporaryDirectory() as tmp:
    c = Path(tmp) / "test_park.c"
    exe = Path(tmp) / "test_park"
    c.write_text(HARNESS)
    subprocess.run([
        "cc", "-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Werror", "-Wshadow",
        "-Wno-unused-function", "-fsanitize=address,undefined",
        "-fno-sanitize-recover=all", "-I", str(PARK_INC.parent),
        "-o", str(exe), str(c),
    ], check=True)
    subprocess.run([str(exe)], check=True)
