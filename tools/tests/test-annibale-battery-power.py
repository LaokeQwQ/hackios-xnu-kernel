#!/usr/bin/env python3
"""Exercise the battery power capture sysctls with simulated gauge and DSP samples."""
from pathlib import Path
import os
import shlex
import subprocess
import tempfile


SOURCE = Path(__file__).resolve().parents[2] / "xnu/files/bsd/dev/annibale"
FIXTURE = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef __unused
#define __unused __attribute__((unused))
#endif
#define LCK_MTX_DECLARE(a, b) unsigned a
#define SYSCTL_PROC(...)
#define SYSCTL_INT(a, b, name, c, pointer, d, e) extern int name##_unused; enum { name##_is_int = sizeof(*(pointer)) }
#define os_atomic_load(p, o) (*(p))
#define os_atomic_store(p, v, o) (*(p) = (v))
#define Z_WAITOK 0
#define kalloc_data(n, f) malloc(n)
#define kfree_data(p, n) free(p)
#define scnprintf snprintf
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define NSEC_PER_MSEC 1000000
#define SYSCTL_OUT(r, p, n) (assert((n) <= sizeof((r)->text)), memcpy((r)->text, p, n), 0)

struct sysctl_oid;
struct sysctl_req { int write, value; char text[16384]; };
static int sysctl_io_number(struct sysctl_req *r, int value, size_t n, int *out, int *changed)
{
    (void)value;
    assert(n == sizeof(int));
    *changed = r->write;
    if (*changed)
        *out = r->value;
    return 0;
}

typedef unsigned long clock_sec_t;
typedef unsigned clock_usec_t;
static uint64_t now;
static uint64_t mach_absolute_time(void) { return now; }
static uint64_t mach_continuous_time(void) { return now; }
uint64_t annibale_soc_slept_ms(void) { return 31000; }
static void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) { *ns = t; }
static void clock_get_calendar_microtime(clock_sec_t *s, clock_usec_t *us) { *s = 123456; *us = 789000; }
static void lck_mtx_lock(unsigned *lock) { assert((*lock)++ == 0); }
static bool lck_mtx_try_lock(unsigned *lock) {
    if (*lock) return false;
    *lock = 1;
    return true;
}
static void lck_mtx_unlock(unsigned *lock) { assert((*lock)-- == 1); }
enum { MCA_VBUS, MCA_IBUS };
struct mca_answer { int32_t value; uint32_t result; uint64_t at; };
static struct { struct mca_answer mca[2]; } pmic_glink_state;
static unsigned pmic_glink_lock;
struct annibale_battery_state {
    int32_t voltage_uv, current_ua, temperature_hundredths, percent_hundredths, external, status;
};
#include "annibale_battery_power.inc"

static int capture(int value)
{
    struct sysctl_req r = { .write = 1, .value = value };
    return battery_power_capture_sysctl(NULL, NULL, 0, &r);
}

static void discharge_at(uint64_t ms, struct annibale_battery_state *s)
{
    now = ms * NSEC_PER_MSEC;
    battery_usage_sample(s);
    assert(battery_power_lock == 0);
}

static void test_discharge(void)
{
    struct sysctl_req r = {0};
    struct annibale_battery_state s = {.voltage_uv = 4000000, .current_ua = -360000, .status = 2};
    uint32_t q = 9, e = 9;
    assert(!annibale_discharge_totals(&q, &e) && !q && !e);
    discharge_at(100, &s);
    assert(!battery_usage_sysctl(NULL, NULL, 0, &r));
    assert(!strcmp(r.text, "boot_hour covered_ms discharge_uAh discharge_uWh\n"));
    discharge_at(1100, &s);
    s.current_ua = -1080000;
    discharge_at(6100, &s);
    assert(!battery_usage_sysctl(NULL, NULL, 0, &r));
    assert(strstr(r.text, "\n0 6000 1100 4400\n"));
    assert(annibale_discharge_totals(&q, &e) == 6000 && q == 1100 && e == 4400);
    lck_mtx_lock(&battery_power_lock);
    assert(!annibale_discharge_totals(&q, &e) && !q && !e && battery_power_lock);
    lck_mtx_unlock(&battery_power_lock);
    /* Break the chain on missing data, USB, charging, implausible inputs and gaps. */
    discharge_at(6200, NULL);
    discharge_at(6300, &s);
    s.external = 1; discharge_at(6400, &s);
    s.external = 0; discharge_at(6500, &s);
    s.status = 1; discharge_at(6600, &s);
    s.status = 2; discharge_at(6700, &s);
    s.current_ua = 1; discharge_at(6800, &s);
    s.current_ua = INT32_MIN; discharge_at(6900, &s);
    s.current_ua = 0; s.voltage_uv = 0; discharge_at(7000, &s);
    s.voltage_uv = 4000000; discharge_at(7100, &s);
    discharge_at(7100 + USAGE_GAP_MS + 1, &s); discharge_at(7100 + USAGE_GAP_MS + 1, &s);
    assert(discharge.rows[0].covered_ms == 6000);
    /* Screen-off resting poll cadence (30000 ms <= USAGE_GAP_MS) must be accumulated, not dropped. */
    discharge_at(7100 + USAGE_GAP_MS + 1 + 30000, &s);
    assert(discharge.rows[0].covered_ms == 36000);
    /* Two seconds on either side of the hour, ramp from 0 to 1440 mA. */
    discharge_at(USAGE_HOUR_MS - 2000, &s);
    s.current_ua = -1440000;
    discharge_at(USAGE_HOUR_MS + 2000, &s);
    assert(!battery_usage_sysctl(NULL, NULL, 0, &r));
    assert(strstr(r.text, "\n0 38000 1300 5200\n1 2000 600 2400\n"));
    now = 24 * USAGE_HOUR_MS * NSEC_PER_MSEC;
    assert(!battery_usage_sysctl(NULL, NULL, 0, &r));
    assert(!strstr(r.text, "\n0 ") && strstr(r.text, "\n1 2000 600 2400\n"));
    assert(annibale_discharge_totals(&q, &e) == 2000 && q == 600 && e == 2400);
    discharge_at(24 * USAGE_HOUR_MS, &s);
    discharge_at(24 * USAGE_HOUR_MS + 1000, &s);
    assert(!battery_usage_sysctl(NULL, NULL, 0, &r));
    assert(strstr(r.text, "\n24 1000 400 1600\n"));
    /* Backwards clock and maximum input; no residual history or precision loss. */
    s.voltage_uv = 5000000; s.current_ua = -32768000;
    for (uint64_t ms = 0; ms <= USAGE_HOUR_MS; ms += 5000) discharge_at(ms, &s);
    assert(!battery_usage_sysctl(NULL, NULL, 0, &r));
    assert(strstr(r.text, "\n0 3600000 32768000 163840000\n") && !strstr(r.text, "\n1 "));
    assert(annibale_discharge_totals(&q, &e) == 3600000 && q == 32768000 && e == 163840000);
    for (uint64_t ms = USAGE_HOUR_MS + 5000; ms < 24 * USAGE_HOUR_MS; ms += 5000)
        discharge_at(ms, &s);
    assert(annibale_discharge_totals(&q, &e) == 86400000 - 5000 && q == 786386489 && e == 3931932444u);
    assert(battery_power.count == POWER_SAMPLE_COUNT && !battery_power_capture);
}

static void display_at(uint64_t ms, int state)
{
    now = ms * NSEC_PER_MSEC;
    annibale_display_request(state);
    assert(!display_usage_lock);
}

static void test_display(void)
{
    struct sysctl_req r = {0};
    const uint64_t hr = USAGE_HOUR_MS;
    uint32_t on = 3;
    now = 10000000;
    assert(!annibale_display_totals(&on) && !on);
    assert(!display_usage_sysctl(NULL, NULL, 0, &r));
    assert(!strcmp(r.text, "boot_hour known_ms requested_on_ms\n"));
    display_at(hr - 2000, 0);
    display_at(hr - 1000, 1);
    display_at(hr - 1000, 1);
    display_at(hr + 1000, 1);
    display_at(hr + 2000, -1);
    display_at(hr + 3000, 0);
    now = (hr + 4000) * NSEC_PER_MSEC;
    for (int i = 0; i < 2; ++i) {
        assert(!display_usage_sysctl(NULL, NULL, 0, &r));
        assert(!strcmp(r.text, "boot_hour known_ms requested_on_ms\n0 2000 1000\n1 3000 2000\n"));
        assert(!display_usage_lock && display_history.ms == hr + 3000);
    }
    assert(annibale_display_totals(&on) == 5000 && on == 3000);
    lck_mtx_lock(&display_usage_lock);
    assert(!annibale_display_totals(&on) && !on && display_usage_lock);
    lck_mtx_unlock(&display_usage_lock);
    assert(display_history.ms == hr + 3000);
    display_at(2 * hr, 1);
    now = (100 * hr + 22) * NSEC_PER_MSEC;
    assert(!display_usage_sysctl(NULL, NULL, 0, &r));
    assert(!strstr(r.text, "\n76 ") && strstr(r.text, "\n77 3600000 3600000\n"));
    assert(strstr(r.text, "\n99 3600000 3600000\n100 22 22\n"));
    assert(annibale_display_totals(&on) == 23 * hr + 22 && on == 23 * hr + 22);
    display_at(100 * hr + 25, 0);
    assert(!display_usage_sysctl(NULL, NULL, 0, &r));
    assert(strstr(r.text, "\n100 25 25\n"));
    now = (100 * hr + 35) * NSEC_PER_MSEC;
    assert(!display_usage_sysctl(NULL, NULL, 0, &r));
    assert(strstr(r.text, "\n100 35 25\n"));
    display_at(800, 0);
    display_at(1200, 1);
    assert(!display_usage_sysctl(NULL, NULL, 0, &r));
    assert(!strcmp(r.text, "boot_hour known_ms requested_on_ms\n0 400 0\n"));
}

static void intervals(void)
{
    assert(battery_power_interval(5000) == 5000 && capture(1) == 0 && battery_power_interval(5000) == 5000);
    assert(capture(500) == 0 && battery_power_interval(5000) == 500 && battery_power_interval(250) == 250);
    assert(capture(19) == EINVAL && capture(5001) == EINVAL && capture(-1) == EINVAL && battery_power_interval(5000) == 500);
    assert(capture(0) == 0 && battery_power_interval(1000) == 1000);
}

int main(void)
{
    intervals();
    struct annibale_battery_state s = {
        .voltage_uv = 4431000, .current_ua = -110000, .temperature_hundredths = 4215,
        .percent_hundredths = 10000, .external = 1, .status = 4,
    };
    struct sysctl_req r = {0};
    now = 3000000;
    assert(capture(-1) == EINVAL && battery_power_capture == 0);
    assert(capture(1) == 0);
    battery_power_sample(now - 1, 100, &s);
    assert(battery_power.count == 0);
    uint64_t asked = now + 2000000;
    now = asked + 1000000;
    pmic_glink_state.mca[MCA_VBUS] = (struct mca_answer){5000000, 0, now};
    pmic_glink_state.mca[MCA_IBUS] = (struct mca_answer){710000, 0, asked - 1};
    battery_power_sample(asked, 100, &s);
    pmic_glink_state.mca[MCA_IBUS].at = now;
    battery_power_sample(asked, 100, &s);
    assert(capture(0) == 0);
    battery_power_sample(asked, 100, &s);
    assert(battery_power_report_sysctl(NULL, NULL, 0, &r) == 0);
    assert(strstr(r.text, "active=0 rows=2 limit=512\n"));
    assert(strstr(r.text, "\n6 123456789 0 0 4431000 -110000 4215 100 100 1 4 31000\n"));
    assert(strstr(r.text, "\n6 123456789 5000000 710000 4431000 -110000 4215 100 100 1 4 31000\n"));
    assert(capture(1) == 0 && battery_power.count == 0);
    for (unsigned i = 0; i < POWER_SAMPLE_COUNT + 1; i++)
        battery_power_sample(now, 100, &s);
    assert(battery_power.count == POWER_SAMPLE_COUNT && battery_power_capture == 0);
    test_discharge();
    test_display();
}
"""

with tempfile.TemporaryDirectory(prefix="annibale-power-") as directory:
    base = Path(directory)
    fixture, binary = base / "power.c", base / ("power.exe" if os.name == "nt" else "power")
    fixture.write_text(FIXTURE)
    subprocess.run([*shlex.split(os.environ.get("CC", "gcc" if os.name == "nt" else "clang")), "-std=c11", "-Wall", "-Wextra", "-Werror",
                    *([] if os.name == "nt" else ["-fsanitize=address,undefined"]),
                    "-I", str(SOURCE), str(fixture), "-o", str(binary)],
                   check=True)
    subprocess.run([str(binary)], check=True)
print("In-memory battery power capture: fresh pairs, invalid samples, capacity, hourly discharge, display requests, gaps and rollover passed")
