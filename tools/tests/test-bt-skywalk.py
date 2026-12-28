#!/usr/bin/env python3
"""Exercise the actual Skywalk callbacks at deterministic handoff boundaries."""
import argparse
import os
from pathlib import Path
import shlex
import subprocess
import tempfile

DRIVERS = Path(__file__).resolve().parents[2] / "xnu/files/bsd/dev/annibale"

STUBS = r"""
#include <assert.h>
#include <errno.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#ifndef __unused
#define __unused __attribute__((unused))
#endif
#define BTSK_SAY(...) do { if (0) printf(__VA_ARGS__); } while (0)
#define MIN(a,b) ((a) < (b) ? (a) : (b))
typedef int errno_t;
typedef bool boolean_t;
typedef unsigned nexus_port_t;
typedef void *kern_nexus_provider_t, *proc_t;
struct packet { uint8_t bytes[2048]; unsigned length, offset; };
struct slot { struct packet pkt; };
struct ring { struct slot slots[2]; unsigned advanced; };
struct channel { struct ring tx, rx; struct packet pool; };
typedef struct channel *kern_channel_t, *kern_nexus_t;
typedef struct ring *kern_channel_ring_t;
typedef struct slot *kern_channel_slot_t;
typedef struct packet *kern_buflet_t, *kern_packet_t, *kern_pbufpool_t;
static struct channel a, b;
static bool bt_serving = true;
#include <time.h>
#define PZERO 0
#define PCATCH 1
#ifndef ERESTART
#define ERESTART (-1)
#endif
static uint64_t bt_stat_tx_bad_packets, bt_stat_rx_attach_fail;
#define BT_RING (128u << 10)
enum { BAUD_IDLE, BAUD_WAITING, BAUD_LATE };
static int bt_baud_owner;
static uint32_t bt_ring_in, bt_ring_out, bt_ring_staged;
static uint8_t bytes[2048];
static bool pause_tx, pause_notify, switch_tx, switch_rx, fail_attach, fail_tx, close_active;
static unsigned sends, notices, frees, allocations, reclaims;
static unsigned reject_at, tx_notices;
static int transient;
static unsigned attempts;
static uint64_t tick;
static void close_old(void);
static bool finish_waiting;
#define NSEC_PER_MSEC 1000000u
static uint64_t mach_absolute_time(void) { return tick; }
static void clock_interval_to_deadline(uint32_t n, uint32_t scale, uint64_t *out)
{
    *out = tick + (uint64_t)n * scale;
}
static void replace(void);
static void begin_close(void);

/* The gate controls the test, not the driver. msleep uses a different wait
 * queue and atomically drops the simulated driver mutex, just as on XNU. */
static pthread_mutex_t driver = PTHREAD_MUTEX_INITIALIZER, *bt_ring_lock = &driver;
static pthread_cond_t waitq = PTHREAD_COND_INITIALIZER;
static _Thread_local bool locked;
static pthread_mutex_t gate = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t reached = PTHREAD_COND_INITIALIZER;
static bool paused, resume, waited, done;
static void pause_callback(void)
{
    assert(!locked);
    pthread_mutex_lock(&gate);
    paused = true;
    pthread_cond_broadcast(&reached);
    while (!resume) pthread_cond_wait(&reached, &gate);
    pthread_mutex_unlock(&gate);
}
static void lck_mtx_lock(pthread_mutex_t *l)
{
    assert(!locked && l == bt_ring_lock);
    pthread_mutex_lock(l);
    locked = true;
}
static void lck_mtx_unlock(pthread_mutex_t *l)
{
    assert(locked && l == bt_ring_lock);
    locked = false;
    pthread_mutex_unlock(l);
}
static int msleep(void *chan, pthread_mutex_t *l, int prio, const char *why, void *timeout)
{
    assert(locked && chan && l == bt_ring_lock && why);
    if (timeout) {
        struct timespec *ts = timeout;
        assert(prio == (PZERO | PCATCH) && !strcmp(why, "btskhandoff"));
        tick += (uint64_t)ts->tv_sec * 1000000000u + ts->tv_nsec;
        if (finish_waiting) {
            finish_waiting = false;
            lck_mtx_unlock(l);
            close_old();
            lck_mtx_lock(l);
        }
        return 0;
    }
    assert(prio == PZERO);
    pthread_mutex_lock(&gate);
    waited = true;
    pthread_cond_broadcast(&reached);
    pthread_mutex_unlock(&gate);
    return pthread_cond_wait(&waitq, l);
}
static void wakeup(void *chan)
{
    assert(locked && chan);
    pthread_cond_broadcast(&waitq);
}
static int kern_nexus_get_pbufpool(kern_nexus_t nx, kern_pbufpool_t *tx, kern_pbufpool_t *rx)
{
    *tx = *rx = &nx->pool;
    return 0;
}
static uint32_t kern_channel_notify(kern_channel_ring_t r, unsigned flags)
{
    assert(!locked && r && !flags);
    if (r == &a.tx || r == &b.tx) {
        assert(r == &a.tx);
        tx_notices++;
        return 0;
    }
    notices++;
    if (pause_notify) {
        assert(r == &a.rx);
        pause_callback();
    }
    return 0;
}
static kern_channel_slot_t kern_channel_get_next_slot(kern_channel_ring_t r,
    kern_channel_slot_t s, void *unused)
{
    assert(!locked && !unused);
    if (!s && r == &a.tx && reject_at)
        return r->advanced < 2 ? &r->slots[r->advanced] : NULL;
    if (!s) return &r->slots[0];
    if (s == &r->slots[1]) return NULL;
    if (switch_tx && r == &a.tx) begin_close();
    return &r->slots[1];
}
static kern_packet_t kern_channel_slot_get_packet(kern_channel_ring_t r, kern_channel_slot_t s)
{
    assert(!locked && r);
    return &s->pkt;
}
static kern_buflet_t kern_packet_get_next_buflet(kern_packet_t p, kern_buflet_t prev)
{
    assert(!prev);
    return p;
}
static uint8_t *kern_buflet_get_data_address(kern_buflet_t p) { return p->bytes; }
static unsigned kern_packet_get_data_length(kern_packet_t p) { return p->length; }
static unsigned kern_buflet_get_data_limit(kern_buflet_t p) { return sizeof(p->bytes); }
static unsigned kern_buflet_get_data_length(kern_buflet_t p) { return p->length; }
static unsigned kern_buflet_get_data_offset(kern_buflet_t p) { return p->offset; }
static int kern_buflet_set_data_offset(kern_buflet_t p, unsigned n) { p->offset = n; return 0; }
static int kern_buflet_set_data_length(kern_buflet_t p, unsigned n) { p->length = n; return 0; }
static int kern_packet_finalize(kern_packet_t p) { assert(p->length <= 1024); return 0; }
static int kern_channel_reclaim(kern_channel_ring_t r) { assert(r && !locked); ++reclaims; return 0; }
static int kern_pbufpool_alloc_nosleep(kern_pbufpool_t pool, unsigned n, kern_packet_t *p)
{
    assert(!locked && n == 1);
    ++allocations;
    *p = pool;
    if (switch_rx && pool == &a.pool && bt_ring_out == 1024) begin_close();
    return 0;
}
static void kern_pbufpool_free(kern_pbufpool_t pool, kern_packet_t p)
{
    assert(!locked && p == pool);
    frees++;
}
static int kern_channel_slot_attach_packet(kern_channel_ring_t r, kern_channel_slot_t s, kern_packet_t p)
{
    assert(locked && r);
    if (fail_attach) return EIO;
    s->pkt = *p;
    return 0;
}
static void kern_channel_advance_slot(kern_channel_ring_t r, kern_channel_slot_t last)
{
    assert(!locked);
    r->advanced = (unsigned)(last - r->slots) + 1;
}
static int bt_ios_put(const uint8_t *p, uint32_t n)
{
    assert(!locked && n == 1 && *p == 1 + sends);
    attempts++;
    if (transient && reject_at == 1 + sends)
        return transient;
    sends++;
    if (sends == 1 && pause_tx) pause_callback();
    return fail_tx ? EIO : 0;
}
static void bt_pump_signal(void) { assert(!locked); }
static void bt_ring_drop_session_locked(void) {
    assert(locked);
    bt_ring_in = bt_ring_staged = bt_ring_out = 0;
}
static uint32_t bt_ring_peek(uint8_t *p, uint32_t n)
{
    assert(locked);
    n = MIN(n, bt_ring_in - bt_ring_out);
    memcpy(p, bytes + bt_ring_out, n);
    return n;
}
"""

CASES = r"""
static void prepare(kern_channel_t ch)
{
    void *ctx = NULL;
    assert(!btsk_pre_connect(NULL, NULL, ch, 0, ch, &ctx));
    assert(!btsk_ring_init(NULL, NULL, ch, &ch->tx, true, &ctx));
    assert(!btsk_ring_init(NULL, NULL, ch, &ch->rx, false, &ctx));
}
/* Simulate pre_disconnect closing admission between two sync slots. The
 * callback owns a reference; final teardown waits until it has returned. */
static void begin_close(void)
{
    lck_mtx_lock(bt_ring_lock);
    assert(btsk_active_ch == &a && btsk_busy && !btsk_closing);
    btsk_closing = true;
    btsk_up = 0;
    lck_mtx_unlock(bt_ring_lock);
}
static void replace(void)
{
    prepare(&b);
    assert(!locked && !btsk_connected(NULL, NULL, &b));
    lck_mtx_lock(bt_ring_lock);
    bt_ring_in = bt_ring_staged = 10;
    bt_ring_out = 0;
    memset(bytes, 0x55, 10);
    lck_mtx_unlock(bt_ring_lock);
}
static void close_old(void)
{
    btsk_pre_disconnect(NULL, NULL, &a);
    btsk_ring_fini(NULL, NULL, &a.rx);
    btsk_ring_fini(NULL, NULL, &a.tx);
    btsk_disconnected(NULL, NULL, &a);
}
static void *issue(void *arg)
{
    assert(!arg);
    if (pause_tx) assert(btsk_sync_tx(NULL, NULL, &a.tx, 0) == (fail_tx ? EIO : 0));
    else btsk_kick();
    return NULL;
}
static void *handoff(void *arg)
{
    assert(!arg);
    if (close_active) btsk_disconnected(NULL, NULL, &a);
    else close_old();
    pthread_mutex_lock(&gate);
    done = true;
    pthread_cond_broadcast(&reached);
    pthread_mutex_unlock(&gate);
    return NULL;
}
static bool in_flight(void)
{
    pthread_t caller, closer;
    assert(!pthread_create(&caller, NULL, issue, NULL));
    pthread_mutex_lock(&gate);
    while (!paused) pthread_cond_wait(&reached, &gate);
    pthread_mutex_unlock(&gate);
    /* The live driver serializes sessions. Reject B during A's callback
     * rather than replacing the channel while the ring is still in use. */
    void *ctx = NULL;
    assert(btsk_pre_connect(NULL, NULL, &b, 0, &b, &ctx) == EBUSY);
    assert(!pthread_create(&closer, NULL, handoff, NULL));
    pthread_mutex_lock(&gate);
    while (!waited && !done) pthread_cond_wait(&reached, &gate);
    bool early = done;
    resume = true;
    pthread_cond_broadcast(&reached);
    pthread_mutex_unlock(&gate);
    assert(!pthread_join(caller, NULL) && !pthread_join(closer, NULL));
    return !early && waited && done;
}
int main(int argc, char **argv)
{
    assert(argc == 2);
    close_active = !strcmp(argv[1], "notify-active");
    pause_notify = close_active || !strcmp(argv[1], "notify-close");
    fail_tx = !strcmp(argv[1], "tx-failure");
    pause_tx = fail_tx || !strcmp(argv[1], "tx-inflight");
    switch_tx = !strcmp(argv[1], "tx-between");
    switch_rx = !strcmp(argv[1], "rx-between");
    if (!strcmp(argv[1], "retry-first")) { reject_at=1; transient=EAGAIN; }
    if (!strcmp(argv[1], "retry-second")) { reject_at=2; transient=ENOBUFS; }
    if (!strcmp(argv[1], "retry-handoff")) { reject_at=1; transient=EBUSY; }
    bool rapid = !strcmp(argv[1], "rapid-reopen");
    assert(rapid || pause_tx || pause_notify || switch_tx || switch_rx || reject_at);
    btsk_bufsz = 2048;
    assert(bt_handoff_kctl_claim(&bt_handoff, 1) == 0);
    if (rapid) {
        /* A partially initialized channel must not keep a pending claim.
         * A stale callback (including an empty handle) must not clear live rings. */
        void *pending = NULL;
        assert(btsk_pre_connect(NULL, NULL, &a, 0, NULL, &pending) == ENXIO);
        assert(!btsk_pre_connect(NULL, NULL, &a, 0, &a, &pending));
        assert(!btsk_ring_init(NULL, NULL, &a, &a.tx, true, &pending));
        assert(btsk_ring_init(NULL, NULL, &a, NULL, false, &pending) == EINVAL);
        assert(!btsk_txring && !bt_handoff.has_pending && !btsk_pending_ch);
    }
    prepare(&a);
    bool notify_test = pause_notify;
    pause_notify = false;
    assert(!btsk_connected(NULL, NULL, &a));
    pause_notify = notify_test;
    void *ctx = NULL;
    assert(btsk_pre_connect(NULL, NULL, &b, 0, &b, &ctx) == EBUSY);
    assert(tick == 0); /* A second channel from the same owner must fail at once. */
    if (rapid) {
        btsk_pre_disconnect(NULL, NULL, NULL);
        btsk_disconnected(NULL, NULL, NULL);
        assert(btsk_txring == &a.tx && btsk_rxring == &a.rx && btsk_up);
        /* A new control epoch may reuse the same unit before A has torn down. */
        assert(bt_handoff_kctl_release(&bt_handoff, 1));
        assert(!bt_handoff_kctl_claim(&bt_handoff, 1));
        assert(btsk_pre_connect(NULL, NULL, &b, 0, &b, &ctx) == EBUSY);
        assert(tick == (uint64_t)BT_SK_TEARDOWN_WAIT_MS * NSEC_PER_MSEC);
        assert(btsk_up && btsk_active_ch == &a && !btsk_pending_ch);
        btsk_tx_retry = EBUSY;
        finish_waiting = true;
        replace();
        assert(!finish_waiting && !btsk_tx_retry && btsk_up && btsk_active_ch == &b);
        assert(bt_handoff.active_epoch == bt_handoff.kctl_epoch);
        close_old();
        assert(btsk_txring == &b.tx && btsk_rxring == &b.rx && btsk_up);
        return 0;
    }
    notices = 0;
    for (unsigned i = 0; i != 2; ++i) {
        a.tx.slots[i].pkt.bytes[2] = (uint8_t)(i + 1);
        a.tx.slots[i].pkt.offset = 2;
        a.tx.slots[i].pkt.length = 1;
    }
    if (reject_at) {
        assert(!btsk_sync_tx(NULL, NULL, &a.tx, 0));
        assert(a.tx.advanced == reject_at - 1 && sends == reject_at - 1 && !tx_notices);
        if (transient == EBUSY) {
            bt_baud_owner = BAUD_WAITING;
            btsk_kick_tx();
            assert(!btsk_sync_tx(NULL, NULL, &a.tx, 0) && !tx_notices && attempts == 1);
            bt_baud_owner = BAUD_IDLE;
            close_old();
            replace();
            btsk_kick_tx();
            assert(!tx_notices && btsk_up && btsk_active_ch == &b);
            return 0;
        }
        if (transient == ENOBUFS) {
            bt_ring_staged = BT_RING;
            btsk_kick_tx();
            assert(!tx_notices);
            bt_ring_staged = BT_RING - 15;
            assert(!btsk_sync_tx(NULL, NULL, &a.tx, 0) && attempts == 2);
            bt_ring_staged = BT_RING - 16;
        }
        unsigned expected = 1;
        if (transient == EAGAIN) {
            const unsigned delays[] = {20, 40, 80, 160, 160, 160};
            expected = sizeof(delays) / sizeof(delays[0]);
            for (unsigned step = 0; step < expected; ++step) {
                uint64_t next = 0, sooner = tick + 1;
                assert(!btsk_tx_due_locked(&next) && next == tick + (uint64_t)delays[step] * NSEC_PER_MSEC);
                uint64_t prev = sooner;
                assert(!btsk_tx_due_locked(&sooner) && sooner == prev);
                tick += (uint64_t)delays[step] * NSEC_PER_MSEC - 1;
                for (unsigned j = 0; j < 200; ++j) {
                    btsk_kick_tx();
                    assert(!btsk_sync_tx(NULL, NULL, &a.tx, 0));
                }
                assert(tx_notices == step && attempts == step+1 && !a.tx.advanced);
                tick++;
                btsk_kick_tx(); btsk_kick_tx();
                assert(tx_notices == step + 1);
                if (step + 1 < expected) assert(!btsk_sync_tx(NULL, NULL, &a.tx, 0));
            }
        } else {
            btsk_kick_tx(); btsk_kick_tx();
        }
        assert(tx_notices == expected && !notices && !locked);
        transient = 0;
        assert(!btsk_sync_tx(NULL, NULL, &a.tx, 0));
        assert(sends == 2 && a.tx.advanced == 2);
        assert(!btsk_tx_retry && !btsk_tx_delay_ms && !btsk_tx_deadline);
        btsk_kick_tx();
        assert(tx_notices == expected);
        return 0;
    }
    if (pause_tx || pause_notify) {
        if (!in_flight()) {
            fprintf(stderr, "%s: handoff beat outstanding callback\n", argv[1]);
            return 1;
        }
    } else if (switch_tx) {
        assert(!btsk_sync_tx(NULL, NULL, &a.tx, 0));
    } else {
        bt_ring_staged = bt_ring_in = 1500;
        memset(bytes, 0x33, sizeof(bytes));
        assert(!btsk_sync_rx(NULL, NULL, &a.rx, 0));
        assert(frees == 1 && a.rx.advanced == 1 && a.rx.slots[0].pkt.length == 1024);
        assert(a.rx.slots[0].pkt.bytes[0] == 0x33 && bt_ring_out == 1024);
    }
    if ((pause_tx || switch_tx) && (sends != 1 || a.tx.advanced != 1)) {
        fprintf(stderr, "%s: sent %u slots, advanced %u\n", argv[1], sends, a.tx.advanced);
        return 1;
    }
    if (switch_tx || switch_rx) close_old();
    pause_notify = false;
    replace();
    close_old(); /* A stale close must leave B alone. */
    assert(btsk_up && btsk_active_ch == &b);
    assert(btsk_sync_tx(NULL, NULL, &a.tx, 0) == ENOTCONN);
    unsigned was = reclaims;
    assert(btsk_sync_rx(NULL, NULL, &a.rx, 0) == ENOTCONN && !bt_ring_out && reclaims == was);
    unsigned alloc_before = allocations;
    fail_attach = true;
    assert(!btsk_sync_rx(NULL, NULL, &b.rx, 0) && !bt_ring_out && !b.rx.advanced);
    fail_attach = false;
    assert(!btsk_sync_rx(NULL, NULL, &b.rx, 0) && bt_ring_out == 10 && b.rx.advanced == 1);
    assert(b.rx.slots[0].pkt.bytes[0] == 0x55);
    assert(allocations == alloc_before + 2); /* one failed attach, one retry */
    unsigned reclaimed = reclaims;
    for (unsigned i = 0; i < 1000; ++i)
        assert(!btsk_sync_rx(NULL, NULL, &b.rx, 0));
    assert(reclaims == reclaimed + 1000 && allocations == alloc_before + 2);
    pause_notify = false;
    unsigned before = notices;
    btsk_kick();
    assert(notices == before + 1);
    btsk_pre_disconnect(NULL, NULL, &b);
    btsk_kick();
    assert(notices == before + 1);
    btsk_disconnected(NULL, NULL, &b);
    return 0;
}
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=DRIVERS / "annibale_bt_ios.c",
                        help="driver and sibling implementation files to test")
    source = parser.parse_args().source
    ios = source.read_text(encoding="utf-8")
    for header in ("annibale_bt_skywalk.inc", "annibale_bt_skywalk_state.inc"):
        assert f'#include "{header}"' in ios, header
    inc = source.with_name("annibale_bt_skywalk_state.inc").read_text(encoding="utf-8")
    state = ios[ios.index("static kern_pbufpool_t btsk_rx_pp;"):ios.index("static uint32_t btsk_said;")]
    state += source.with_name("annibale_bt_skywalk.inc").read_text(encoding="utf-8")
    shared = inc[:inc.index("struct bt_termios64")]
    state += "\n".join(line for line in shared.splitlines() if "btsk_tx_slots" not in line and "bt_spec_requested" not in line)
    state += "\n" + inc[inc.index("static bool\nbt_sk_enter("):inc.index("static errno_t\nbt_kctl_setopt_impl(")]
    lifecycle = ios[ios.index("static errno_t\nbtsk_pre_connect("):ios.index("static errno_t\nbtsk_slot_init(")]
    sync = ios[ios.index("static errno_t\nbtsk_sync_tx("):ios.index("static bool\nbtsk_uuid(")]
    with tempfile.TemporaryDirectory(prefix="bt-skywalk-") as td:
        src = Path(td) / "skywalk.c"
        exe = src.with_suffix(".exe" if os.name == "nt" else "")
        src.write_text("\n".join([STUBS, state, lifecycle, sync, CASES]), encoding="utf-8")
        cc = shlex.split(os.environ.get("CC", "gcc" if os.name == "nt" else "cc"))
        checks = [] if os.name == "nt" else ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"]
        subprocess.run([*cc, "-std=c11", "-O1", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
                        "-pthread", *checks, "-I", str(source.parent), str(src), "-o", str(exe)], check=True)
        failed = []
        for scenario in ("notify-close", "notify-active", "tx-inflight", "tx-failure", "tx-between", "rx-between",
                         "retry-first", "retry-second", "retry-handoff", "rapid-reopen"):
            if subprocess.run([str(exe), scenario], timeout=5).returncode:
                failed.append(scenario)
        if failed:
            raise SystemExit("FAIL: " + ", ".join(failed))
    print("PASS: Skywalk handoff, 1000 empty syncs per RX case, first/second slot retries and stale callbacks")


if __name__ == "__main__":
    main()
