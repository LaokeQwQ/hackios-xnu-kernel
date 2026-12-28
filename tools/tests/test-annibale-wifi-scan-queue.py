#!/usr/bin/env python3
from pathlib import Path
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[2]
source = (ROOT / "xnu/files/bsd/dev/annibale/annibale_sta.c").read_text()


def section(start, end):
    offset = source.index(start)
    return source[offset:source.index(end, offset)]


# Run one production dispatch. Replace the idle path (sleep, saved network, scheduled AWDL) with a return.
worker = section('static void\nsta_runs(', '/* ---- the station side')
worker = (worker[worker.index('\tstatic struct annibale_sta_scan scan;'):worker.index('\tbool standing_checked')] +
          worker[worker.index('\tuint64_t next_dwell'):worker.index('\tfor (;;) {')] +
          worker[worker.index('\t\tconst struct annibale_sta_ops *ops;'):worker.index('\t\t\tif (sta_ops != NULL && !standing_checked')] +
          '            lck_mtx_unlock(&sta_lock); return false;\n        }\n' +
          worker[worker.index('\t\tops = sta_ops;'):worker.index('\t\tthread_wakeup((event_t)&sta_calls);')])

test = r'''
#include <assert.h>
#include <errno.h>
#ifndef EAUTH
#define EAUTH 900 /* Darwin errno, not provided by all hosts. */
#endif
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <strings.h>

#define HEARD_MOST 4
#define kalloc_data(size, flags) calloc(1, size)
#define kfree_data(ptr, size) free(ptr)
#define AnnibaleAWDLRequested() false
#define clock_interval_to_deadline(ms, unit, end) (*(end) = retry_ms + (ms))
#define mach_absolute_time() retry_ms
#define lck_mtx_sleep_deadline(lock, mode, event, reason, end) (retry_ms = (end))
#define annibale_wifi_tell(...) abort()
#ifndef __unused
#define __unused __attribute__((unused))
#endif

typedef const void *event_t;
struct annibale_sta_scan { int tag; };
struct annibale_sta_bss { int tag; };
struct annibale_sta_join { unsigned ssid_length; };
struct annibale_sta_state { int phase; };
struct annibale_sta_ops {
    int (*power)(bool);
    int (*scan)(const struct annibale_sta_scan *);
    void (*heard)(void (*)(const struct annibale_sta_bss *, void *), void *);
    void (*state)(struct annibale_sta_state *);
    int (*join)(const struct annibale_sta_join *);
    int (*leave)(void);
    bool (*finish_loss)(void);
    int (*awdl_listen)(unsigned);
};
enum { ANNIBALE_STA_POWER, ANNIBALE_STA_LINK, ANNIBALE_STA_SCAN_DONE, ANNIBALE_STA_JOIN_DONE };
enum { ANNIBALE_STA_IDLE, ANNIBALE_STA_JOINED };
static const struct annibale_sta_ops *sta_ops;
static bool sta_on = true, sta_calls, rejoin_enabled;
static bool asked_power, asked_power_on, asked_join, asked_leave;
static int pending_loss, sta_lock;
static unsigned asked_awdl, wakeups, completions;
static int completed_tags[16];
static unsigned event_count;
static int event_kinds[16], event_statuses[16];
static int stub_power_rc;
static unsigned stub_power_calls;
static bool stub_power_last_on;
static enum { NORMAL, IN_SCAN, IN_HEARD, POWER_OFF, LEAVE, JOIN_OFF, JOIN_LEAVE, JOIN_CYCLE, JOIN_REPLACE } interrupt_at;
static bool reopen;
static int scans_started;
static unsigned attempts[4], persisted, saves;
static int join_result[4];
static uint64_t retry_ms;
static bool radio_joined, guest_choice, standing_checked;
static bool annibale_sta_reconnectable(const struct annibale_sta_join *request) {
    return request && request->ssid_length && !guest_choice;
}

static void lck_mtx_lock(int *lock) { assert(*lock == 0); *lock = 1; }
static void lck_mtx_unlock(int *lock) { assert(*lock == 1); *lock = 0; }
static void thread_wakeup(event_t ev) { assert(ev == &sta_ops && sta_lock == 0); wakeups++; }
static void state_stub(struct annibale_sta_state *s) { s->phase = radio_joined ? ANNIBALE_STA_JOINED : ANNIBALE_STA_IDLE; }
static void sta_save_standing(const struct annibale_sta_join *request) {
    assert(!sta_lock);
    persisted = request->ssid_length;
    saves++;
}
static int sta_rejoin(void) { return rejoin_enabled; }
static void annibale_apple80211_event(int event, int status);
''' + section("#define ASKED_SCANS_MOST", "bool\nlx_os_awdl_yield(") + \
    section("static void\nheard_one(", "static void\nsta_save_standing(") + \
    section("static void\nsta_cancel_join_locked(", "static void\nsta_runs(") + \
    "int annibale_sta_ask_join(const struct annibale_sta_join *);\n" + \
    section("int\nannibale_sta_ask_power(", "static bool sta_powersave_enabled") + \
    section("bool\nannibale_sta_heard(", "void\nannibale_sta_state(") + r'''
static int power_stub(bool on) {
    stub_power_calls++;
    stub_power_last_on = on;
    if (!on) radio_joined = false;
    if (on && interrupt_at == POWER_OFF) assert(annibale_sta_ask_power(false) == 0);
    if (on && interrupt_at == LEAVE) assert(annibale_sta_ask_leave() == 0);
    return stub_power_rc;
}

static int join_stub(const struct annibale_sta_join *request) {
    unsigned id = request->ssid_length;
    assert(!sta_lock && sta_on && !asked_leave && id > 0 && id < 4);
    attempts[id]++;
    if (interrupt_at >= JOIN_OFF) {
        int action = interrupt_at;
        interrupt_at = NORMAL;
        if (action == JOIN_OFF || action == JOIN_CYCLE) assert(!annibale_sta_ask_power(false));
        if (action == JOIN_CYCLE) assert(!annibale_sta_ask_power(true));
        if (action == JOIN_LEAVE) assert(!annibale_sta_ask_leave());
        if (action == JOIN_REPLACE) assert(!annibale_sta_ask_join(&(struct annibale_sta_join){ 3 }));
        radio_joined = !join_result[id];
    }
    return join_result[id];
}

static int leave_stub(void) { assert(!sta_lock); radio_joined = false; return 0; }

static void interrupt_scan(void) {
    interrupt_at = NORMAL;
    assert(!sta_lock && annibale_sta_ask_power(false) == 0 && heard_count == 0);
    if (reopen) {
        assert(annibale_sta_ask_power(true) == 0);
        assert(annibale_sta_ask_scan(&(struct annibale_sta_scan){ 0 }) == 0);
    }
}

static int scan_stub(const struct annibale_sta_scan *scan) {
    scans_started++;
    if (interrupt_at == IN_SCAN) interrupt_scan();
    return scan->tag;
}

static void heard_stub(void (*each)(const struct annibale_sta_bss *, void *), void *context) {
    const struct annibale_sta_bss result = { scans_started };
    assert(!sta_lock);
    each(&result, context);
    if (interrupt_at == IN_HEARD) interrupt_scan();
    each(&result, context);
}

static void annibale_apple80211_event(int event, int status) {
    assert(sta_lock == 0 && event_count < 16);
    event_kinds[event_count] = event;
    event_statuses[event_count] = status;
    event_count++;
    if (event == ANNIBALE_STA_SCAN_DONE) {
        struct annibale_sta_bss bss;
        if (status == ECANCELED) assert(!annibale_sta_heard(0, &bss));
        assert(completions < 16);
        completed_tags[completions++] = status;
    }
}

static bool run_worker_turn(void) {
''' + worker + r'''
    (void)next_dwell;
    (void)social;
    return true;
}

/* 1 is the previous network. A request for 3 can arrive before the call for 2 returns. */
static void check_active_join(int action, int first, int next) {
    assert(!run_worker_turn());
    rejoin_enabled = sta_on = true;
    radio_joined = false;
    interrupt_at = action;
    standing.ssid_length = persisted = 1;
    saves = event_count = retry_ms = 0;
    bzero(attempts, sizeof(attempts));
    join_result[2] = first;
    join_result[3] = next;
    assert(!annibale_sta_ask_join(&(struct annibale_sta_join){ 2 }));
    assert(run_worker_turn());
    assert(attempts[2] == 1 && retry_ms == 0 && saves == 0 && persisted == 1);
    assert(event_count == 1 && event_kinds[0] == ANNIBALE_STA_JOIN_DONE && event_statuses[0] == ECANCELED);
    while (run_worker_turn()) {}
    assert(!asked_join && !power_report_pending && !fallback.ssid_length);
    if (action == JOIN_REPLACE) {
        assert(event_count == (next ? 4u : 3u));
        assert(event_kinds[1] == ANNIBALE_STA_JOIN_DONE && event_statuses[1] == next);
        assert(attempts[3] == (next ? 3u : 1u) && attempts[1] == (next ? 1u : 0u));
        assert(retry_ms == (next ? 700u : 0u));
        assert(saves == 1 && persisted == (next ? 1u : 3u));
    } else if (action == JOIN_CYCLE) {
        assert(attempts[1] == 1 && event_count == 4);
        assert(event_kinds[1] == ANNIBALE_STA_POWER && event_statuses[1] == 1);
        assert(saves == 1 && persisted == 1);
    } else {
        assert(!saves && persisted == 1 && !radio_joined);
        assert(event_count == (action == JOIN_OFF ? 3u : 2u));
        assert(event_kinds[1] == ANNIBALE_STA_LINK && event_statuses[1] == 0);
        if (action == JOIN_OFF) assert(event_kinds[2] == ANNIBALE_STA_POWER && !event_statuses[2]);
    }
    if (saves) {
        assert(event_kinds[event_count-2] == ANNIBALE_STA_JOIN_DONE && !event_statuses[event_count-2]);
        assert(event_kinds[event_count-1] == ANNIBALE_STA_LINK && event_statuses[event_count-1] == 1);
    }
    assert(standing.ssid_length == persisted);
}

static void check_active_scan(bool during_copy, bool cycle) {
    completions = event_count = 0;
    scans_started = 0;
    interrupt_at = during_copy ? IN_HEARD : IN_SCAN;
    reopen = cycle;
    assert(annibale_sta_ask_scan(&(struct annibale_sta_scan){ 0 }) == 0);
    assert(annibale_sta_ask_scan(&(struct annibale_sta_scan){ 1 }) == 0);
    while (run_worker_turn()) { }
    assert(event_count == (cycle ? 4u : 3u));
    assert(event_kinds[0] == ANNIBALE_STA_SCAN_DONE && event_statuses[0] == ECANCELED);
    assert(event_kinds[1] == ANNIBALE_STA_SCAN_DONE && event_statuses[1] == ECANCELED);
    assert(event_kinds[2] == ANNIBALE_STA_POWER && event_statuses[2] == cycle);
    if (cycle) {
        struct annibale_sta_bss result;
        assert(event_kinds[3] == ANNIBALE_STA_SCAN_DONE && event_statuses[3] == 0);
        assert(scans_started == 2 && heard_count == 2 && annibale_sta_heard(0, &result) && result.tag == 2);
    } else {
        assert(scans_started == 1 && !sta_on && !heard_count);
        assert(annibale_sta_ask_power(true) == 0);
        while (run_worker_turn()) { }
    }
}

static void check_rejoin(void) {
    rejoin_enabled = true;
    assert(annibale_sta_ask_power(false) == 0 && run_worker_turn());
    /* The saved network becomes available after the station has powered down. */
    const struct annibale_sta_join saved = {1};
    lck_mtx_lock(&sta_lock);
    standing.ssid_length = 0;
''' + section("if (standing.ssid_length == 0) {", "lck_mtx_unlock(&sta_lock);") + r'''
    lck_mtx_unlock(&sta_lock);
    assert(standing.ssid_length && !asked_join && !run_worker_turn());

    event_count = 0;
    interrupt_at = POWER_OFF;
    assert(annibale_sta_ask_power(true) == 0 && run_worker_turn());
    assert(!asked_join && !power_report_pending && !event_count);
    assert(run_worker_turn() && !sta_on && !stub_power_last_on && !run_worker_turn());
    assert(event_count == 1 && event_kinds[0] == ANNIBALE_STA_POWER && !event_statuses[0]);

    event_count = 0;
    interrupt_at = LEAVE;
    assert(annibale_sta_ask_power(true) == 0 && run_worker_turn());
    assert(!asked_join && !power_report_pending && asked_leave);
    assert(run_worker_turn() && !run_worker_turn());
    assert(event_count == 2 && event_kinds[0] == ANNIBALE_STA_POWER && event_statuses[0] == 1);
    assert(event_kinds[1] == ANNIBALE_STA_LINK && event_statuses[1] == 0);

    /* A subsequent normal power-on must still defer POWER until association. */
    interrupt_at = NORMAL;
    assert(annibale_sta_ask_power(false) == 0 && run_worker_turn());
    event_count = 0;
    assert(annibale_sta_ask_power(true) == 0 && run_worker_turn());
    assert(asked_join && power_report_pending && !event_count);
    assert(run_worker_turn() && !run_worker_turn());
    assert(event_count == 3 && event_kinds[0] == ANNIBALE_STA_POWER && event_statuses[0] == 1);
    assert(event_kinds[1] == ANNIBALE_STA_JOIN_DONE && event_statuses[1] == 0);
    assert(event_kinds[2] == ANNIBALE_STA_LINK && event_statuses[2] == 1);

    /* A manual choice supersedes an in-flight automatic join. Only the
     * replacement may finish power-on, and it must do so exactly once. */
    assert(!annibale_sta_ask_power(false) && run_worker_turn());
    event_count = saves = 0;
    assert(!annibale_sta_ask_power(true) && run_worker_turn());
    interrupt_at = JOIN_REPLACE;
    assert(run_worker_turn() && asked_join && power_report_pending && !saves);
    assert(event_count == 1 && event_kinds[0] == ANNIBALE_STA_JOIN_DONE && event_statuses[0] == ECANCELED);
    assert(run_worker_turn() && !run_worker_turn());
    assert(event_count == 4 && event_kinds[1] == ANNIBALE_STA_POWER && event_statuses[1] == 1);
    assert(event_kinds[2] == ANNIBALE_STA_JOIN_DONE && event_statuses[2] == 0);
    assert(event_kinds[3] == ANNIBALE_STA_LINK && event_statuses[3] == 1);
    assert(!power_report_pending && saves == 1 && persisted == 3);

    /* A queued automatic standing rejoin cancelled before dequeue emits no spurious JOIN_DONE. */
    assert(!annibale_sta_ask_power(false) && run_worker_turn());
    event_count = 0;
    assert(!annibale_sta_ask_power(true) && run_worker_turn());
    assert(asked_join && !asked_join_user && power_report_pending);
    assert(!annibale_sta_ask_power(false));
    assert(!asked_join && cancelled_joins == 0 && !power_report_pending);
    while (run_worker_turn()) { }
    assert(event_count == 1 && event_kinds[0] == ANNIBALE_STA_POWER && event_statuses[0] == 0);
    assert(!annibale_sta_ask_power(true));
    while (run_worker_turn()) { }
}

static void check_queued_user_join_cancel(void) {
    /* Queued user join cancelled by power-off emits JOIN_DONE(ECANCELED) before POWER(0) and restores standing. */
    rejoin_enabled = false;
    assert(!run_worker_turn());
    standing.ssid_length = 1;
    event_count = 0;
    assert(!annibale_sta_ask_join(&(struct annibale_sta_join){ 2 }));
    assert(asked_join && asked_join_user && standing.ssid_length == 0 && fallback.ssid_length == 1);
    assert(!annibale_sta_ask_power(false));
    assert(!asked_join && cancelled_joins == 1 && standing.ssid_length == 1 && fallback.ssid_length == 0);
    while (run_worker_turn()) { }
    assert(event_count == 2);
    assert(event_kinds[0] == ANNIBALE_STA_JOIN_DONE && event_statuses[0] == ECANCELED);
    assert(event_kinds[1] == ANNIBALE_STA_POWER && event_statuses[1] == 0);

    /* Power back on; queued user join cancelled by leave emits JOIN_DONE(ECANCELED) before LINK(0). */
    assert(!annibale_sta_ask_power(true));
    while (run_worker_turn()) { }
    event_count = 0;
    assert(!annibale_sta_ask_join(&(struct annibale_sta_join){ 2 }));
    assert(!annibale_sta_ask_leave());
    assert(!asked_join && cancelled_joins == 1 && standing.ssid_length == 1);
    while (run_worker_turn()) { }
    assert(event_count == 2);
    assert(event_kinds[0] == ANNIBALE_STA_JOIN_DONE && event_statuses[0] == ECANCELED);
    assert(event_kinds[1] == ANNIBALE_STA_LINK && event_statuses[1] == 0);

    /* Queued user join superseded by a second user join emits JOIN_DONE(ECANCELED) then runs the new join. */
    event_count = saves = 0;
    bzero(attempts, sizeof(attempts));
    join_result[3] = 0;
    assert(!annibale_sta_ask_join(&(struct annibale_sta_join){ 2 }));
    assert(!annibale_sta_ask_join(&(struct annibale_sta_join){ 3 }));
    assert(asked_join && asked_join_user && cancelled_joins == 1);
    while (run_worker_turn()) { }
    assert(attempts[2] == 0 && attempts[3] == 1 && saves == 1 && persisted == 3);
    assert(event_count == 3);
    assert(event_kinds[0] == ANNIBALE_STA_JOIN_DONE && event_statuses[0] == ECANCELED);
    assert(event_kinds[1] == ANNIBALE_STA_JOIN_DONE && event_statuses[1] == 0);
    assert(event_kinds[2] == ANNIBALE_STA_LINK && event_statuses[2] == 1);
    assert(!__atomic_load_n(&scan_aborted, __ATOMIC_ACQUIRE) || !scan_current);

    /* A successful guest selection supersedes restore without writing a default. */
    event_count = saves = 0;
    guest_choice = true;
    standing_checked = false;
    assert(annibale_sta_ask_join_standing(&(struct annibale_sta_join){ 3 }) == EINVAL);
    assert(!asked_join && standing.ssid_length == 3);
    assert(!annibale_sta_ask_join(&(struct annibale_sta_join){ 3 }));
    while (run_worker_turn()) { }
    assert(event_count == 2 && event_kinds[0] == ANNIBALE_STA_JOIN_DONE && !event_statuses[0]);
    assert(standing_checked && !standing.ssid_length && !saves && persisted == 3);
    guest_choice = false;
}

int main(void) {
    struct annibale_sta_bss results[HEARD_MOST];
    const struct annibale_sta_ops ops = { .power=power_stub, .scan=scan_stub, .heard=heard_stub, .state=state_stub,
                                          .join=join_stub, .leave=leave_stub };
    sta_ops = &ops;
    heard = results;
    for (int tag = 1; tag <= ASKED_SCANS_MOST; tag++) {
        const struct annibale_sta_scan request = { tag };
        assert(annibale_sta_ask_scan(&request) == 0);
    }
    const struct annibale_sta_scan extra = { ASKED_SCANS_MOST + 1 };
    int result = annibale_sta_ask_scan(&extra);
    assert(run_worker_turn());
    fprintf(stderr, "Full queue response %d, first scan completion %d\n", result, completed_tags[0]);
    assert(completed_tags[0] == 1);
    assert(result == EBUSY && wakeups == ASKED_SCANS_MOST);
    assert(annibale_sta_ask_scan(&extra) == 0);
    while (asked_scans_count != 0) {
        assert(run_worker_turn());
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
    assert(run_worker_turn() && !asked_join && completions == 0);
    while (asked_scans_count != 0) {
        assert(run_worker_turn());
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
    assert(run_worker_turn());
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

    /* A join accepted before power-up fails must complete without restarting the radio. */
    completions = 0;
    event_count = 0;
    assert(annibale_sta_ask_power(false) == 0);
    while (run_worker_turn()) { }
    event_count = 0;
    stub_power_rc = EIO;
    assert(annibale_sta_ask_power(true) == 0);
    assert(annibale_sta_ask_join(&(struct annibale_sta_join){ 2 }) == 0);
    assert(annibale_sta_ask_scan(&s2) == 0);
    while (run_worker_turn()) { }
    assert(!sta_on && asked_scans_count == 0 && cancelled_scans == 0);
    assert(!asked_join && !power_report_pending && standing.ssid_length == 1 && !fallback.ssid_length);
    assert(event_count == 3);
    assert(event_kinds[0] == ANNIBALE_STA_POWER && event_statuses[0] == 0);
    assert(event_kinds[1] == ANNIBALE_STA_JOIN_DONE && event_statuses[1] == EIO);
    assert(event_kinds[2] == ANNIBALE_STA_SCAN_DONE && event_statuses[2] == ECANCELED);
    stub_power_rc = 0;
    assert(annibale_sta_ask_power(true) == 0);
    while (run_worker_turn()) { }
    check_active_scan(false, false);
    check_active_scan(false, true);
    check_active_scan(true, false);
    check_active_scan(true, true);
    check_rejoin();
    check_active_join(JOIN_REPLACE, ETIMEDOUT, ETIMEDOUT);
    check_active_join(JOIN_REPLACE, 0, 0);
    check_active_join(JOIN_LEAVE, 0, 0);
    check_active_join(JOIN_OFF, 0, 0);
    check_active_join(JOIN_CYCLE, 0, 0);
    check_queued_user_join_cancel();
    return 0;
}
'''

with tempfile.TemporaryDirectory() as directory:
    path = Path(directory) / "scan_queue"
    path.with_suffix(".c").write_text(test)
    subprocess.run(["clang", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
                    str(path.with_suffix(".c")), "-o", str(path)], check=True)
    subprocess.run([str(path)], check=True)

    for original, broken in (
        ("cancelled_scans += asked_scans_count;", ""),
        ("if (notify_user && asked_join && asked_join_user) {", "if (((void)notify_user, false)) {"),
        ("if (asked_join && asked_join_user) {\n\t\tcancelled_joins++;", "if (false) {\n\t\tcancelled_joins++;"),
        ("scan_current && heard_count < HEARD_MOST", "heard_count < HEARD_MOST"),
        ("bool current = sta_ops == ops && !asked_power;", "bool current = sta_ops == ops;"),
        ("sta_ops && sta_on && !asked_power", "sta_ops && !asked_power"),
        ("if (!join_current) {", "if (false) {"),
        ("if (undo_join) {", "if (undo_join && false) {"),
    ):
        assert original in test
        path.with_suffix(".c").write_text(test.replace(original, broken, 1))
        subprocess.run(["clang", "-Wall", "-Wextra", "-Werror", str(path.with_suffix(".c")), "-o", str(path)],
                       check=True)
        assert subprocess.run([str(path)], capture_output=True).returncode != 0, original

print("station worker: scan FIFO, interrupted joins, fallback and deferred power-on passed")
