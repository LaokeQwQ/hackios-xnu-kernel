#!/usr/bin/env python3
"""Exercise the AWDL driver side of the ifnet ownership and timing contract."""
from pathlib import Path
import subprocess
import tempfile


root = Path(__file__).resolve().parents[2]
source = (root / "xnu/files/bsd/dev/annibale/annibale_net.c").read_text()
services_hdr = (root / "xnu/files/bsd/dev/annibale/annibale_awdl_services.h").read_text()


def section(start, end):
    offset = source.index(start)
    return source[offset:source.index(end, offset)]


fixture = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef int errno_t;
typedef struct ifnet { unsigned *if_snd; } *ifnet_t;
#ifndef __unused
#define __unused __attribute__((unused))
#endif
#define IFCQ_IS_EMPTY(queue) (*(queue) == 0)
#define Z_WAITOK 0
#ifndef EQFULL
#define EQFULL 106
#endif
typedef struct packet { uint64_t time; unsigned frees; uint8_t data[15]; } *mbuf_t;
enum { ETHER_HDR_LEN = 14, ANNIBALE_NET_FRAME_MAX = 1514, NSEC_PER_SEC = 1000000000,
       MBUF_DONTWAIT, DLT_EN10MB, KEV_DL_LINK_ON, KEV_DL_LINK_OFF };
static unsigned errors, sent, wakeups, taps, count, purges, cleared_nodes, sync_zeros;
static struct ifnet station, peer = { &count };
static ifnet_t net_ifp = &station, awdl_ifp = &peer;
static bool net_link_up, reconnect;
static struct { const char *name; } link = {"test"}, *net_link = &link;
static int net_tx_lock, awdl_tag, advisory;
static uint64_t now = 1, awdl_link_since;
static mbuf_t pending[32];
static void *kalloc_data(size_t sz, int fl) { (void)fl; return calloc(1, sz); }
static void kfree_data(void *p, size_t sz) { (void)sz; free(p); }
static int copyin(user_addr_t src, void *dst, size_t n) { memcpy(dst, (const void *)(uintptr_t)src, n); return 0; }
static void lck_mtx_lock(int *l) { assert(!*l); *l = 1; }
static void lck_mtx_unlock(int *l) { assert(*l); *l = 0; }
static void awdl_clear_nodes(void) { assert(net_tx_lock); cleared_nodes++; }
static void lx_os_awdl_sync(int role) { assert(!net_tx_lock); if (!role) sync_zeros++; }
static void net_link_event(ifnet_t ifp, int event) { (void)ifp; (void)event; }
static uint64_t lx_os_nanoseconds(void) { return now; }
static void annibale_sta_awdl_wake(void) { assert(!net_tx_lock); wakeups++; }
static void mbuf_freem(mbuf_t m) { assert(!m->frees); m->frees++; }
static size_t mbuf_pkthdr_len(mbuf_t m) { return sizeof(m->data); }
static int mbuf_copydata(mbuf_t m, int off, size_t n, void *dst) {
    assert(!off && n == sizeof(m->data)); memcpy(dst, m->data, n); return 0;
}
static int mbuf_tag_allocate(mbuf_t m, int id, int type, size_t n, int how, void **tag) {
    (void)id; (void)type;
    assert(n == sizeof(m->time) && how == MBUF_DONTWAIT); *tag = &m->time; return 0;
}
static int mbuf_tag_find(mbuf_t m, int id, int type, size_t *n, void **tag) {
    (void)id; (void)type;
    *tag = &m->time; *n = sizeof(m->time); return 0;
}
static void ifnet_stat_increment_out(ifnet_t p, unsigned n, unsigned bytes, unsigned err) {
    assert(p == awdl_ifp && bytes == n * 15); errors += err; sent += n;
}
static void bpf_tap_out(ifnet_t p, int type, mbuf_t m, void *h, int len) {
    (void)p; (void)type; (void)h; (void)len;
    assert(!m->frees); taps++;
}
static int ifnet_dequeue(ifnet_t p, mbuf_t *m) {
    assert(p == awdl_ifp);
    if (!count) return EAGAIN;
    *m = pending[0]; memmove(pending, pending + 1, --count * sizeof(*pending)); return 0;
}
static void ifnet_purge(ifnet_t p) {
    assert(!net_tx_lock && p == awdl_ifp);
    purges++;
    while (count) mbuf_freem(pending[--count]);
}
""" + services_hdr + section("struct awdl_service_request {", "/* A radio observation") + \
    section("static unsigned\nservice_size(", "unsigned\nlx_os_awdl_services(") + \
    section("void\nannibale_net_link_state(", "/* The interface's own thread") + r"""
static int ifnet_enqueue(ifnet_t p, mbuf_t m) {
    assert(p == awdl_ifp && count < 32);
    if (reconnect) {
        reconnect = false;
        annibale_net_link_state(false);
        now++;
        annibale_net_link_state(true);
    }
    if (advisory == ENOBUFS) mbuf_freem(m);
    else pending[count++] = m;
    return advisory;
}
""" + section("static errno_t\nawdl_enqueue(", "/* What has gone through:") + r"""
struct svc_msg {
    struct awdl_service_request hdr;
    uint8_t tlv[8];
};
int main(void) {
    uint8_t data[15];
    struct packet packets[32] = {0};
    for (int i = 0; i < 32; i++) {
        packets[i].data[12] = 0x86; packets[i].data[13] = 0xdd; packets[i].data[14] = (uint8_t)i;
    }
    assert(awdl_enqueue(awdl_ifp, &packets[0]) == ENETDOWN);
    annibale_net_link_state(true);
    assert(!lx_os_awdl_pending());
    for (int i = 1; i <= 18; i++) assert(!awdl_enqueue(awdl_ifp, &packets[i]));
    advisory = EQFULL;
    assert(awdl_enqueue(awdl_ifp, &packets[19]) == EQFULL);
    advisory = ENOBUFS;
    assert(awdl_enqueue(awdl_ifp, &packets[20]) == ENOBUFS);
    advisory = 0;
    awdl_start(awdl_ifp);
    assert(count == 19 && wakeups == 1 && !sent && lx_os_awdl_pending());
    now += 2 * NSEC_PER_SEC - 1;
    for (int i = 1; i <= 19; i++) assert(lx_os_awdl_dequeue(data, sizeof(data)) == 15 && data[14] == i);
    assert(!lx_os_awdl_pending());
    assert(!awdl_enqueue(awdl_ifp, &packets[21]));
    now += 2 * NSEC_PER_SEC;
    assert(!awdl_enqueue(awdl_ifp, &packets[22]));
    assert(lx_os_awdl_dequeue(data, sizeof(data)) == 15 && data[14] == 22);
    reconnect = true;
    assert(!awdl_enqueue(awdl_ifp, &packets[23]));
    assert(!lx_os_awdl_dequeue(data, sizeof(data)));
    assert(!awdl_enqueue(awdl_ifp, &packets[24]));
    annibale_net_link_state(false);
    assert(!count && !lx_os_awdl_dequeue(data, sizeof(data)));
    annibale_net_link_state(true);
    assert(!awdl_enqueue(awdl_ifp, &packets[25]));
    assert(lx_os_awdl_dequeue(data, sizeof(data)) == 15 && data[14] == 25);

    /* Session boundary tests: idle -> active purges pre-session noise and stamps awdl_link_since. */
    assert(!awdl_enqueue(awdl_ifp, &packets[26]));
    now += 100;
    struct svc_msg add1 = { .hdr = { .version = 1, .remove = 0, .length = 5 }, .tlv = { 1, 2, 0, 0xaa, 0xbb } };
    unsigned purges_before = purges;
    assert(annibale_awdl_services((user_addr_t)&add1, sizeof(add1.hdr) + 5) == 0);
    assert(purges == purges_before + 1 && count == 0 && awdl_link_since == now);
    /* A concurrent enqueue stamped before session start is still rejected on dequeue. */
    packets[27].time = now - 1;
    pending[count++] = &packets[27];
    assert(lx_os_awdl_dequeue(data, sizeof(data)) == 0);
    /* Active -> active (adding a second browse) must NOT purge active session packets. */
    assert(!awdl_enqueue(awdl_ifp, &packets[28]));
    struct svc_msg add2 = { .hdr = { .version = 1, .remove = 0, .length = 5 }, .tlv = { 1, 2, 0, 0xcc, 0xdd } };
    purges_before = purges;
    assert(annibale_awdl_services((user_addr_t)&add2, sizeof(add2.hdr) + 5) == 0);
    assert(purges == purges_before && count == 1);
    assert(lx_os_awdl_dequeue(data, sizeof(data)) == 15 && data[14] == 28);
    /* Active -> idle (cancel / clear all services) purges remaining session packets and clears nodes. */
    assert(!awdl_enqueue(awdl_ifp, &packets[29]));
    struct awdl_service_request clear_all = { .version = 1, .remove = 1, .length = 0 };
    purges_before = purges;
    unsigned clears_before = cleared_nodes, syncs_before = sync_zeros;
    assert(annibale_awdl_services((user_addr_t)&clear_all, sizeof(clear_all)) == 0);
    assert(purges == purges_before + 1 && count == 0 && cleared_nodes == clears_before + 1 && sync_zeros == syncs_before + 1);
    /* Quick cancel-and-retry starts a fresh session and delivers only fresh packets. */
    now += 100;
    assert(annibale_awdl_services((user_addr_t)&add1, sizeof(add1.hdr) + 5) == 0);
    assert(!awdl_enqueue(awdl_ifp, &packets[30]));
    assert(lx_os_awdl_dequeue(data, sizeof(data)) == 15 && data[14] == 30);
    assert(annibale_awdl_services((user_addr_t)&clear_all, sizeof(clear_all)) == 0);
    assert(!awdl_enqueue(awdl_ifp, &packets[31]));
    annibale_net_link_state(false);
    assert(sent == 23 && taps == sent && errors == 4);
    for (int i = 0; i < 32; i++) assert(packets[i].frees == 1);
    puts("AWDL: queue ownership, flow advisory, expiry, session purge and link change passed");
}
"""

with tempfile.TemporaryDirectory() as directory:
    path = Path(directory) / "awdl_queue"
    subprocess.run(["clang", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined", "-x", "c", "-", "-o", str(path)],
                   input=fixture, text=True, check=True)
    subprocess.run([str(path)], check=True)
    for original, broken in (
        ("purge_queue = was_active != now_active;", "purge_queue = false;"),
        ("__atomic_store_n(&awdl_link_since, lx_os_nanoseconds(), __ATOMIC_RELEASE);", "(void)0;"),
    ):
        assert original in fixture
        subprocess.run(["clang", "-Wall", "-Wextra", "-Werror", "-x", "c", "-", "-o", str(path)],
                       input=fixture.replace(original, broken, 1), text=True, check=True)
        assert subprocess.run([str(path)], capture_output=True).returncode != 0, original
