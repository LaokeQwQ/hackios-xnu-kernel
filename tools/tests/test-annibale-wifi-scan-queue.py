#!/usr/bin/env python3
from pathlib import Path
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[2]
source = (ROOT / "xnu/files/bsd/dev/annibale/annibale_sta.c").read_text()


def section(start, end):
    offset = source.index(start)
    return source[offset:source.index(end, offset)]


test = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <strings.h>

typedef const void *event_t;
struct annibale_sta_scan { int tag; };
struct annibale_sta_join { unsigned ssid_length; };
struct annibale_sta_state { int phase; };
struct annibale_sta_ops {
    int (*power)(bool);
    int (*scan)(const struct annibale_sta_scan *);
    void (*heard)(void (*)(void), void *);
    void (*state)(struct annibale_sta_state *);
};
enum { ANNIBALE_STA_POWER, ANNIBALE_STA_LINK, ANNIBALE_STA_SCAN_DONE };
enum { ANNIBALE_STA_IDLE, ANNIBALE_STA_JOINED };
static const struct annibale_sta_ops *sta_ops;
static bool sta_on = true;
static bool asked_power, asked_power_on, asked_join, asked_leave;
static bool power_report_pending;
static struct annibale_sta_join standing, fallback, asked_join_what;
static int sta_lock;
static unsigned heard_count, wakeups, completions;
static int completed_tags[16];
static unsigned event_count;
static int event_kinds[16], event_statuses[16];
static int stub_power_rc;
static unsigned stub_power_calls;
static bool stub_power_last_on;

static void lck_mtx_lock(int *lock) { assert(*lock == 0); *lock = 1; }
static void lck_mtx_unlock(int *lock) { assert(*lock == 1); *lock = 0; }
static void thread_wakeup(event_t ev) { assert(ev == &sta_ops && sta_lock == 0); wakeups++; }
static int power_stub(bool on) { stub_power_calls++; stub_power_last_on = on; return stub_power_rc; }
static int scan_stub(const struct annibale_sta_scan *scan) { return scan->tag; }
static void heard_one(void) { }
static void heard_stub(void (*callback)(void), void *context) { assert(callback == heard_one && context == NULL); }
static void state_stub(struct annibale_sta_state *s) { s->phase = ANNIBALE_STA_IDLE; }
static int sta_rejoin(void) { return 0; }
static void annibale_apple80211_event(int event, int status) {
    assert(sta_lock == 0 && event_count < 16);
    event_kinds[event_count] = event;
    event_statuses[event_count] = status;
    event_count++;
    if (event == ANNIBALE_STA_SCAN_DONE) {
        assert(completions < 16);
        completed_tags[completions++] = status;
    }
}
''' + section("#define ASKED_SCANS_MOST", "static struct annibale_sta_join asked_join_what") + \
    section("int\nannibale_sta_ask_power(", "int\nannibale_sta_ask_scan(") + \
    section("int\nannibale_sta_ask_scan(", "int\nannibale_sta_ask_join_standing(") + \
    section("int\nannibale_sta_ask_join(", "int\nannibale_sta_ask_leave(") + r'''
static void run_next_scan(void) {
    const struct annibale_sta_ops *ops = sta_ops;
    struct annibale_sta_scan scan;
    int error;

    assert(asked_scans_count != 0);
    lck_mtx_lock(&sta_lock);
''' + section("\t\t\tscan = asked_scans[asked_scans_head];", "\n\t\t}") + r'''
    lck_mtx_unlock(&sta_lock);
''' + section("\t\t\terror = ops->scan(&scan);", "\n\t\t}") + r'''
}

/* One worker turn covering cancelled_scans and asked_power using the exact kernel order. */
static bool run_worker_turn(void) {
    const struct annibale_sta_ops *ops = sta_ops;
    unsigned drop_scans = 0;
    bool power = false, power_on = false;
    int error = 0;

    lck_mtx_lock(&sta_lock);
    if (cancelled_scans) {
        drop_scans = cancelled_scans;
        cancelled_scans = 0;
        if (!sta_on) {
            heard_count = 0;
        }
    } else if (asked_power) {
        power = true;
        power_on = asked_power_on;
        asked_power = false;
    } else {
        lck_mtx_unlock(&sta_lock);
        return false;
    }
    lck_mtx_unlock(&sta_lock);

    if (drop_scans != 0) {
        for (unsigned i = 0; i < drop_scans; i++) {
            annibale_apple80211_event(ANNIBALE_STA_SCAN_DONE, ECANCELED);
        }
    } else if (power) {
        bool was_joined = false;
        error = ops->power(power_on);
        lck_mtx_lock(&sta_lock);
        if (error != 0 && !asked_power) {
            sta_on = !power_on;
            if (!sta_on) {
                cancelled_scans += asked_scans_count;
                asked_scans_count = 0;
                heard_count = 0;
            }
        }
        bool defer = sta_rejoin() && error == 0 && power_on && !was_joined &&
            standing.ssid_length != 0 && !asked_join;
        lck_mtx_unlock(&sta_lock);
        if (!defer) {
            annibale_apple80211_event(ANNIBALE_STA_POWER, error == 0 ? power_on : !power_on);
        }
    }
    return true;
}

int main(void) {
    const struct annibale_sta_ops ops = { power_stub, scan_stub, heard_stub, state_stub };
    sta_ops = &ops;
    for (int tag = 1; tag <= ASKED_SCANS_MOST; tag++) {
        const struct annibale_sta_scan request = { tag };
        assert(annibale_sta_ask_scan(&request) == 0);
    }
    const struct annibale_sta_scan extra = { ASKED_SCANS_MOST + 1 };
    int result = annibale_sta_ask_scan(&extra);
    run_next_scan();
    fprintf(stderr, "Full queue response %d, first scan completion %d\n", result, completed_tags[0]);
    assert(completed_tags[0] == 1);
    assert(result == EBUSY && wakeups == ASKED_SCANS_MOST);
    assert(annibale_sta_ask_scan(&extra) == 0);
    while (asked_scans_count != 0) {
        run_next_scan();
    }
    assert(completions == ASKED_SCANS_MOST + 1);
    for (unsigned index = 0; index < completions; index++) {
        assert(completed_tags[index] == (int)index + 1);
    }

    /* A join takes priority, but scans accepted on either side still need completions. */
    completions = 0;
    event_count = 0;
    const struct annibale_sta_scan before = { 10 }, after = { 11 };
    const struct annibale_sta_join join = { 1 };
    assert(annibale_sta_ask_scan(&before) == 0);
    assert(annibale_sta_ask_join(&join) == 0 && asked_join);
    assert(annibale_sta_ask_scan(&after) == 0);
    asked_join = false;
    while (asked_scans_count != 0) {
        run_next_scan();
    }
    assert(completions == 2 && completed_tags[0] == 10 && completed_tags[1] == 11);

    /* Power-off with accepted scans queued must emit SCAN_DONE(ECANCELED) before POWER(0) and clear heard_count. */
    completions = 0;
    event_count = 0;
    heard_count = 7;
    const struct annibale_sta_scan s1 = { 21 }, s2 = { 22 };
    assert(annibale_sta_ask_scan(&s1) == 0);
    assert(annibale_sta_ask_scan(&s2) == 0);
    assert(annibale_sta_ask_power(false) == 0);
    assert(!sta_on && asked_scans_count == 0 && cancelled_scans == 2 && heard_count == 0);
    assert(annibale_sta_ask_scan(&s1) == ENETDOWN);
    while (run_worker_turn()) { }
    assert(event_count == 3);
    assert(event_kinds[0] == ANNIBALE_STA_SCAN_DONE && event_statuses[0] == ECANCELED);
    assert(event_kinds[1] == ANNIBALE_STA_SCAN_DONE && event_statuses[1] == ECANCELED);
    assert(event_kinds[2] == ANNIBALE_STA_POWER && event_statuses[2] == 0);
    assert(stub_power_calls == 1 && !stub_power_last_on);

    /* Power-on then scan works cleanly with zero orphaned state. */
    completions = 0;
    event_count = 0;
    assert(annibale_sta_ask_power(true) == 0);
    while (run_worker_turn()) { }
    assert(sta_on && event_count == 1 && event_kinds[0] == ANNIBALE_STA_POWER && event_statuses[0] == 1);
    const struct annibale_sta_scan post_on = { 33 };
    assert(annibale_sta_ask_scan(&post_on) == 0);
    run_next_scan();
    assert(completions == 1 && completed_tags[0] == 33);

    /* Rapid OFF -> ON while a scan was queued still drains the cancelled scan before power-on. */
    completions = 0;
    event_count = 0;
    heard_count = 4;
    assert(annibale_sta_ask_scan(&s1) == 0);
    assert(annibale_sta_ask_power(false) == 0);
    assert(cancelled_scans == 1 && heard_count == 0);
    assert(annibale_sta_ask_power(true) == 0);
    while (run_worker_turn()) { }
    assert(event_count == 2);
    assert(event_kinds[0] == ANNIBALE_STA_SCAN_DONE && event_statuses[0] == ECANCELED);
    assert(event_kinds[1] == ANNIBALE_STA_POWER && event_statuses[1] == 1);

    /* If ops->power(true) fails, sta_on reverts to false and any racing queued scans are drained with ECANCELED. */
    completions = 0;
    event_count = 0;
    assert(annibale_sta_ask_power(false) == 0);
    while (run_worker_turn()) { }
    event_count = 0;
    stub_power_rc = EIO;
    assert(annibale_sta_ask_power(true) == 0);
    assert(annibale_sta_ask_scan(&s2) == 0);
    while (run_worker_turn()) { }
    assert(!sta_on && asked_scans_count == 0 && cancelled_scans == 0);
    assert(event_count == 2);
    assert(event_kinds[0] == ANNIBALE_STA_POWER && event_statuses[0] == 0);
    assert(event_kinds[1] == ANNIBALE_STA_SCAN_DONE && event_statuses[1] == ECANCELED);
    stub_power_rc = 0;
    return 0;
}
'''

with tempfile.TemporaryDirectory() as directory:
    path = Path(directory) / "scan_queue"
    path.with_suffix(".c").write_text(test)
    subprocess.run(["clang", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
                    str(path.with_suffix(".c")), "-o", str(path)], check=True)
    subprocess.run([str(path)], check=True)

    # Mutation check: restoring the old silent drop (removing cancelled_scans +=) must fail.
    mutated = test.replace("cancelled_scans += asked_scans_count;", "/* mutated: silent drop */", 1)
    assert mutated != test
    mpath = Path(directory) / "scan_queue_mut"
    mpath.with_suffix(".c").write_text(mutated)
    subprocess.run(["clang", "-Wall", "-Wextra", "-Wno-error", str(mpath.with_suffix(".c")), "-o", str(mpath)], check=True)
    mres = subprocess.run([str(mpath)], capture_output=True)
    assert mres.returncode != 0, "mutation (silent scan drop on power-off) unexpectedly passed"
