#!/usr/bin/env python3
"""Check the station worker's retry decisions at ordinary request boundaries."""
from pathlib import Path
import subprocess
import tempfile


source = (Path(__file__).resolve().parents[2] /
          "xnu/files/bsd/dev/annibale/annibale_sta.c").read_text()
start = source.index("static bool\nsta_wait_for_join_retry(")
wait = source[start:source.index("static void\nsta_runs(", start)]
start = source.index("error = ops->join(&join);")
attempts = source[start:source.index("\n\t\t\tlck_mtx_lock(&sta_lock);", start)]

fixture = r"""
#include <assert.h>
#include <errno.h>
#ifndef EAUTH
#define EAUTH 900 /* Darwin errno, not provided by all hosts. */
#endif
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

typedef const void *event_t;
enum { NSEC_PER_MSEC = 1000000, LCK_SLEEP_DEFAULT = 0, THREAD_UNINT = 0 };
struct annibale_sta_ops { int (*join)(int *); };
static const struct annibale_sta_ops *sta_ops;
static int sta_lock;
static bool asked_leave, asked_power, join_current;
static unsigned calls, wakes, succeed_at;
static int fail_error;
static uint64_t now;
enum action { timeout, leave, power, detach, replace, unrelated };
static enum action on_wake;

static void lck_mtx_lock(int *lock) { assert(!*lock); *lock = 1; }
static void lck_mtx_unlock(int *lock) { assert(*lock); *lock = 0; }
static uint64_t mach_absolute_time(void) { assert(sta_lock); return now; }
static void clock_interval_to_deadline(unsigned ms, unsigned scale, uint64_t *end) {
    assert(ms == 350 && scale == NSEC_PER_MSEC);
    *end = now + ms;
}
static void lck_mtx_sleep_deadline(int *lock, int mode, event_t event, int how, uint64_t end) {
    assert(*lock && !mode && !how && event == &sta_ops && end > now);
    wakes++;
    switch (on_wake) {
    case leave: asked_leave = true; break;
    case power: asked_power = true; break;
    case detach: sta_ops = NULL; break;
    case replace: join_current = false; on_wake = timeout; break;
    case unrelated: now++; on_wake = timeout; break;
    case timeout: now = end; break;
    }
}
static int associate(int *join) {
    assert(!sta_lock && *join == 1);
    return ++calls == succeed_at ? 0 : fail_error;
}
""" + wait + """
static void run(enum action action, unsigned success, bool pending, int err,
                unsigned want_calls, unsigned want_wakes, uint64_t want_time) {
    const struct annibale_sta_ops station = { associate };
    const struct annibale_sta_ops *ops = sta_ops = &station;
    int join = 1, error;
    join_current = true;
    asked_leave = pending;
    asked_power = false;
    now = calls = wakes = 0;
    succeed_at = success;
    fail_error = err;
    on_wake = action;
""" + attempts + """
    assert(!sta_lock && calls == want_calls && wakes == want_wakes && now == want_time);
}
int main(void) {
    run(timeout, 1, false, ETIMEDOUT, 1, 0, 0);
    run(timeout, 2, false, ETIMEDOUT, 2, 1, 350);
    run(timeout, 0, false, ETIMEDOUT, 3, 2, 700);
    run(timeout, 0, false, ENOENT, 3, 2, 700);
    run(timeout, 0, true, ETIMEDOUT, 1, 0, 0);
    run(leave, 0, false, ETIMEDOUT, 1, 1, 0);
    run(power, 0, false, ETIMEDOUT, 1, 1, 0);
    run(detach, 0, false, ETIMEDOUT, 1, 1, 0);
    run(replace, 0, false, ETIMEDOUT, 1, 1, 0);
    run(unrelated, 2, false, ETIMEDOUT, 2, 2, 350);
    /* Terminal auth, unsupported-security, and invalid-argument errors do not retry. */
    run(timeout, 0, false, EAUTH, 1, 0, 0);
    run(timeout, 0, false, ENOTSUP, 1, 0, 0);
    run(timeout, 0, false, EINVAL, 1, 0, 0);
}
"""

with tempfile.TemporaryDirectory() as directory:
    binary = Path(directory) / "join_retry"
    binary.with_suffix(".c").write_text(fixture)
    subprocess.run(["clang", "-std=c11", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
                    str(binary.with_suffix(".c")), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
    for original, broken in (
        ("error != EAUTH", "true"),
        ("error != ENOTSUP", "true"),
        ("error != EINVAL", "true"),
    ):
        assert original in fixture
        binary.with_suffix(".c").write_text(fixture.replace(original, broken, 1))
        subprocess.run(["clang", "-std=c11", "-Wall", "-Wextra", "-Werror",
                        str(binary.with_suffix(".c")), "-o", str(binary)], check=True)
        assert subprocess.run([str(binary)], capture_output=True).returncode != 0, original
print("station join: 13 retry, cancellation, and terminal-error cases passed")
