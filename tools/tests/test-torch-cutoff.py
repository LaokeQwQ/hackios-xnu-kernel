#!/usr/bin/env python3
"""Run the torch service with a fake PMIC and scripted temperature and request changes."""
from pathlib import Path
import argparse
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DRIVER = "xnu/files/bsd/dev/annibale/annibale_torch.c"
THERMAL_HDR = "xnu/files/bsd/dev/annibale/annibale_torch_thermal.h"
ADC5_SYS_HDR = "xnu/files/bsd/sys/annibale_spmi_adc5.h"
ADC5_PMIC_HDR = "xnu/files/bsd/dev/annibale/annibale_pmic_adc5.h"


def function(source, name):
    start = source.index("\n", source.index("\n" + name + "(") + 1)
    end = source.index("\n}", start) + len("\n}")
    signature = source.rindex("\nstatic ", 0, start)
    return source[signature:end] + "\n"


def read_file(path, revision):
    if revision:
        return subprocess.check_output(["git", "-C", str(ROOT), "show", f"{revision}:{path}"], text=True)
    return (ROOT / path).read_text()


MOCK = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <setjmp.h>
#include <string.h>
#ifndef __unused
#define __unused __attribute__((unused))
#endif
static void say(const char *fmt, ...) { (void)fmt; }
typedef void *event_t;
#define THREAD_INTERRUPTIBLE 1
#define THREAD_AWAKENED 0
#define THREAD_CONTINUE_NULL NULL
typedef int wait_result_t;
#define NSEC_PER_SEC 1000000000ULL
#define NSEC_PER_MSEC 1000000ULL
#define EIO 5
#define EINTR 4
#define THREAD_INTERRUPTED 2
#define makedev(a,b) (0)
#define devfs_make_node(...) ((void *)1)
#define cdevsw_add(...) 1
#define show_state(x) ((void)0)
#define thread_terminate(t) abort()
#define nanoseconds_to_absolutetime(ns,lim) (*(lim)=(ns))
static unsigned ticks, enables, writes, retargets;
static uint8_t last_itarget;
static bool wrong_state;
static int temp, scenario, locked, waiting;
static jmp_buf end_of_run;
static bool lit, broken, timer_cleared, cut, service_running;
static uint8_t timer_original;
static uint32_t wanted, shown, milliamps=125, max_secs=0, req_gen, ack_gen;
static int torch_hv_lck;
static bool fault;
static void lck_mtx_lock(int *lock) { (void)lock; assert(!locked); locked = 1; }
static void lck_mtx_unlock(int *lock) { (void)lock; assert(locked); locked = 0; }
static void thread_wakeup(event_t event) { (void)event; waiting = 0; }
static void assert_wait(event_t event, int mode) { (void)event; (void)mode; waiting = 1; }
static void assert_wait_timeout(event_t event, int mode, uint32_t interval, uint32_t scale) {
    (void)event; (void)mode; (void)interval; (void)scale;
    waiting = 1;
}
static void assert_wait_deadline(event_t event, int mode, uint64_t deadline) {
    (void)event; (void)mode; (void)deadline;
    waiting = 1;
}
#define current_thread() NULL
#define clear_wait(t,r) do { waiting = 0; step(); } while (0)
static uint64_t mach_absolute_time(void) { return (uint64_t)ticks * 100000000ULL; }
static bool bring_up_locked(void) { return true; }
static bool may_light(void) { return true; }
static bool flash_get(int reg, uint8_t *data, int length) {
    (void)reg;
    memset(data, 0, (size_t)length);
    return true;
}
static bool flash_put(int reg, uint8_t value) {
    assert(locked);
    writes++;
    if (reg == FLASH_EN_LED_CTRL && (value & 1)) enables++;
    if (reg == FLASH_ITARGET) {
        if (lit) retargets++;
        last_itarget = value;
    }
    return true;
}
static const char *spmi_read16(int reg, uint8_t *data, int length) {
    if (scenario == 3 && temp > 45) return "busy";
    memset(data, 0, (size_t)length);
    if (reg == FLASH_INT_RT_STS) *data = fault ? 1u : 0u;
    return NULL;
}
static const char *spmi_write16(int reg, uint8_t value) { (void)reg; (void)value; assert(locked); return NULL; }
static int annibale_battery_temperature(void) { return temp; }
static void step(void);
__unused static void wait_ms(int ms) { (void)ms; step(); }
static int thread_block(void *cont) { (void)cont; assert(waiting); waiting = 0; step(); return 0; }
#ifdef HAS_TORCH_THERMAL
#include "annibale_torch_thermal.h"
#include "sys/annibale_spmi_adc5.h"
static struct torch_thermal_state torch_therm;
static enum annibale_adc5_err fake_adc5_err = ANN_ADC5_ERR_INVAL;
static int32_t fake_flash_mc = 30000;
static bool fake_flash_valid = false;
static unsigned fake_adc5_calls = 0;
enum annibale_adc5_err annibale_adc5_read(enum annibale_adc5_chan_id id, struct annibale_adc5_reading *out) {
    assert(!locked);
    assert(id == ANN_ADC5_FLASH_THERM && out != NULL);
    fake_adc5_calls++;
    memset(out, 0, sizeof(*out));
    out->id = id;
    out->err = fake_adc5_err;
    if (fake_adc5_err == ANN_ADC5_OK && fake_flash_valid) {
        out->valid = true;
        out->temp_mc = fake_flash_mc;
        out->completed_at = mach_absolute_time() + 1ULL;
    }
    return fake_adc5_err;
}
#endif
"""

# The service is stepped at wait boundaries. A wakeup always releases the
# mutex before issuing the next request, just as an independent writer does.
CASES = r"""
static void step(void) {
    assert(!locked);
    ++ticks;
    if (scenario == 4) {
        /* Default max_secs == 0: must stay lit past 30 s (run 40 s = 400 ticks), then obey off. */
        if (ticks < 400) {
            wrong_state |= !lit || shown != 500 || enables != 1 || cut;
        } else if (ticks == 400) {
            wrong_state |= !lit || shown != 500 || enables != 1 || cut;
            request_level(0);
        } else {
            wrong_state |= lit || shown != 0 || enables != 1 || cut;
            longjmp(end_of_run, 1);
        }
        return;
    }
    if (scenario == 5) {
        /* Explicit torch_max_s=2: lit through 2.0 s (ticks 1..21), cut after tick 21 (seen at tick 22), rearms on 0. */
        if (ticks <= 21) {
            wrong_state |= !lit || shown != 500 || enables != 1;
        } else if (ticks == 22) {
            wrong_state |= lit || shown != 0 || !cut || enables != 1;
            request_level(750);  /* Stays cut until explicit 0. */
        } else if (ticks == 23) {
            wrong_state |= lit || shown != 0 || !cut || enables != 1;
            request_level(0);
            request_level(500);
        } else {
            wrong_state |= !lit || shown != 500 || cut || enables != 2;
            longjmp(end_of_run, 1);
        }
        return;
    }
    if (scenario == 6) {
        /* Synchronous apply_level() error propagation: advance ack_gen as serve_thread would. */
        ack_gen = req_gen;
        if (wanted == 0) {
            lit = false;
            shown = 0;
        } else if (cut || battery_too_hot()) {
            lit = false;
            shown = 0;
            cut = true;
        } else {
            lit = true;
            shown = wanted;
        }
        return;
    }
    if (scenario == 7) {
#ifdef HAS_TORCH_THERMAL
        /* Battery progressive step-down: 35(1000)->40(750)->42(500)->44(250)->46(0,cut) with single enable. */
        if (ticks == 1) {
            wrong_state |= !lit || shown != 1000 || enables != 1 || cut || torch_therm.eff_tier != 0;
            temp = 40;
        } else if (ticks == 2) {
            wrong_state |= !lit || shown != 750 || enables != 1 || cut || torch_therm.eff_tier != 1;
            temp = 42;
        } else if (ticks == 3) {
            wrong_state |= !lit || shown != 500 || enables != 1 || cut || torch_therm.eff_tier != 2;
            temp = 44;
        } else if (ticks == 4) {
            wrong_state |= !lit || shown != 250 || enables != 1 || cut || torch_therm.eff_tier != 3;
            wrong_state |= retargets != 3 || torch_therm.step_downs != 3;
            temp = 46;
        } else if (ticks == 5) {
            wrong_state |= lit || shown != 0 || !cut || enables != 1 || torch_therm.cutoffs != 1;
            longjmp(end_of_run, 1);
        }
#else
        longjmp(end_of_run, 1);
#endif
        return;
    }
    if (scenario == 8) {
#ifdef HAS_TORCH_THERMAL
        /* Hysteresis and recovery: 44->43 stays 250; 42->500; 41 stays 500; 40->750; 39 stays 750; 38->1000. */
        if (ticks == 1) {
            wrong_state |= !lit || shown != 250 || torch_therm.eff_tier != 3;
            temp = 43;
        } else if (ticks == 2) {
            wrong_state |= !lit || shown != 250 || torch_therm.eff_tier != 3;
            temp = 42;
        } else if (ticks == 3) {
            wrong_state |= !lit || shown != 500 || torch_therm.eff_tier != 2;
            temp = 41;
        } else if (ticks == 4) {
            wrong_state |= !lit || shown != 500 || torch_therm.eff_tier != 2;
            temp = 40;
        } else if (ticks == 5) {
            wrong_state |= !lit || shown != 750 || torch_therm.eff_tier != 1;
            temp = 39;
        } else if (ticks == 6) {
            wrong_state |= !lit || shown != 750 || torch_therm.eff_tier != 1;
            temp = 38;
        } else if (ticks == 7) {
            wrong_state |= !lit || shown != 1000 || torch_therm.eff_tier != 0 || enables != 1;
            longjmp(end_of_run, 1);
        }
#else
        longjmp(end_of_run, 1);
#endif
        return;
    }
    if (scenario == 9) {
#ifdef HAS_TORCH_THERMAL
        /* Optional pm8550_flash_therm (0x145) 1 Hz step-down with cool battery (32 C) + OOR rejection. */
        if (ticks == 1) {
            wrong_state |= !lit || shown != 1000 || fake_adc5_calls != 1;
            fake_flash_mc = 48000;
        } else if (ticks == 11) {
            wrong_state |= !lit || shown != 750 || torch_therm.flash_tier != 1 || fake_adc5_calls != 2;
            fake_flash_mc = 56000;
        } else if (ticks == 21) {
            wrong_state |= !lit || shown != 250 || torch_therm.flash_tier != 3 || fake_adc5_calls != 3;
            fake_flash_mc = 200000; /* OOR > 125 C must fail gracefully to battery-only, not false cutoff */
        } else if (ticks == 31) {
            wrong_state |= !lit || shown != 1000 || torch_therm.flash_valid || cut || fake_adc5_calls != 4;
            fake_flash_mc = 60000;
        } else if (ticks == 41) {
            wrong_state |= lit || shown != 0 || !cut || torch_therm.cutoffs != 1 || fake_adc5_calls != 5;
            longjmp(end_of_run, 1);
        }
#else
        longjmp(end_of_run, 1);
#endif
        return;
    }
    if (scenario == 10) {
#ifdef HAS_TORCH_THERMAL
        /* User request below cap stays unclipped; request above cap clamps cleanly without setting cut. */
        if (ticks == 1) {
            wrong_state |= !lit || shown != 300 || cut || torch_therm.eff_tier != 2;
            request_level(800);
        } else if (ticks == 2) {
            wrong_state |= !lit || shown != 500 || cut || enables != 1;
            request_level(200);
        } else if (ticks == 3) {
            wrong_state |= !lit || shown != 200 || cut || enables != 1;
            longjmp(end_of_run, 1);
        }
#else
        longjmp(end_of_run, 1);
#endif
        return;
    }
    if (scenario == 0) {
        wrong_state |= lit || shown != 0 || writes != 0;
    } else if (ticks == 1) {
        wrong_state |= !lit || shown != 500 || enables != 1;
        temp = scenario == 2 ? 35 : 46;
        fault = scenario == 2;
    } else if (ticks == 2 || ticks == 3) {
        wrong_state |= lit || shown != 0 || enables != 1;
        temp = 35;
        fault = false;
        if (ticks == 2) {
            request_level(750);  /* Same on request after cooling. */
        } else {
            request_level(0);
            request_level(500);
        }
    } else {
        wrong_state |= !lit || shown != 500 || enables != 2;
    }
    if (ticks == 5) longjmp(end_of_run, 1);
}

int main(int argc, char **argv) {
    (void)argc;
    scenario = atoi(argv[1]);
    if (scenario == 6) {
        service_running = true;
        temp = 46;
        wrong_state |= (apply_level(500) != EIO);
        temp = 35;
        wrong_state |= (apply_level(500) != EIO);  /* Still cut until explicit 0. */
        wrong_state |= (apply_level(0) != 0);
        wrong_state |= (apply_level(500) != 0 || shown != 500);
        wrong_state |= (apply_level(0) != 0 || shown != 0);
        printf("case %d: apply_level sync error/rearm expected states=%s\n",
            scenario, wrong_state ? "no" : "yes");
        return wrong_state;
    }
    max_secs = scenario == 5 ? 2 : 0;
    if (scenario == 0) {
        temp = 46;
        request_level(500);
    } else if (scenario == 7) {
        temp = 35;
        request_level(1000);
    } else if (scenario == 8) {
        temp = 44;
        request_level(1000);
    } else if (scenario == 9) {
#ifdef HAS_TORCH_THERMAL
        temp = 32;
        fake_adc5_err = ANN_ADC5_OK;
        fake_flash_valid = true;
        fake_flash_mc = 35000;
#endif
        request_level(1000);
    } else if (scenario == 10) {
        temp = 42;
        request_level(300);
    } else {
        temp = 35;
        request_level(500);
    }
    if (!setjmp(end_of_run)) serve_thread(NULL, 0);
    printf("case %d: enables=%u, writes=%u, final=%u, expected states=%s\n",
        scenario, enables, writes, shown, wrong_state ? "no" : "yes");
    return wrong_state;
}

"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--revision", help="git revision to compare with the working tree")
    args = parser.parse_args()
    source = read_file(DRIVER, args.revision)
    has_thermal = '#include "annibale_torch_thermal.h"' in source
    defines = "\n".join(re.findall(r"^#define (?:FLASH_|IRES_MA|TORCH_MAX_MA)[^\n]+", source, re.M))
    if has_thermal:
        defines += "\n#define HAS_TORCH_THERMAL 1"
    names = ("itarget_code", "battery_too_hot", "light_locked", "retarget_locked", "dark_locked",
             "watch_locked", "request_level", "apply_level", "torch_read_flash_ntc_unlocked", "serve_thread")
    pieces = [function(source, name) for name in names if "\n" + name + "(" in source]
    if "\nrequest_level(" not in source:
        pieces.insert(0, "static uint32_t request_level(uint32_t n) { wanted=n; thread_wakeup((event_t)&wanted); return ++req_gen; }")
    if "\napply_level(" not in source:
        pieces.append("static int apply_level(uint32_t n) { request_level(n); return 0; }\n")
    with tempfile.TemporaryDirectory() as tmp:
        base = Path(tmp)
        if has_thermal:
            (base / "annibale_torch_thermal.h").write_text(read_file(THERMAL_HDR, args.revision))
            (base / "sys").mkdir(exist_ok=True)
            (base / "dev" / "annibale").mkdir(parents=True, exist_ok=True)
            (base / "sys" / "annibale_spmi_adc5.h").write_text(read_file(ADC5_SYS_HDR, args.revision))
            (base / "dev" / "annibale" / "annibale_pmic_adc5.h").write_text(read_file(ADC5_PMIC_HDR, args.revision))
        src = base / "test.c"
        exe = src.with_suffix("")
        src.write_text(defines + "\n" + MOCK + "".join(pieces) + CASES)
        subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
                        "-I", str(base), src, "-o", exe], check=True)
        outcomes = [subprocess.run([exe, str(n)], timeout=5).returncode for n in range(11)]
        return any(outcomes)


if __name__ == "__main__":
    raise SystemExit(main())
