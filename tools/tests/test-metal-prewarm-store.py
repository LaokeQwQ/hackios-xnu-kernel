#!/usr/bin/env python3
"""Host ASan+UBSan contract and mutation tests for Track I1 pipeline prewarm store."""

from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DRIVER = ROOT / "tools/userland-driver"
STORE_H = DRIVER / "annibalemetal_prewarm_store.h"
POLICY_H = DRIVER / "annibalemetal_prewarm_policy.h"
PREWARM_INC = DRIVER / "annibalemetal_prewarm.inc"


def extract_fn(text: str, marker: str) -> str:
    start = text.index(marker)
    opening = text.index("{", start)
    depth = 0
    for tok in re.finditer(r'/\*.*?\*/|//[^\n]*|"(?:\\.|[^"\\])*"|\'(?:\\.|[^\'\\])*\'|[{}]',
                           text[opening:], re.S):
        if tok.group() == "{":
            depth += 1
        elif tok.group() == "}":
            depth -= 1
            if depth == 0:
                return text[start:opening + tok.end()]
    raise RuntimeError(f"unmatched braces for {marker}")


HARNESS = r'''
#include <assert.h>
#include <dirent.h>
#include <dispatch/dispatch.h>
#include <errno.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <unistd.h>

#include "annibalemetal_prewarm_store.h"

static unsigned entry_reads;
static bool fail_entry_read;
static bool counted_read(const char *p, size_t max, uint8_t **out, size_t *len) {
    if (strstr(p, "/entries/")) {
        entry_reads++;
        if (fail_entry_read) return false;
    }
    return rw_prewarm_read_file(p, max, out, len);
}
#define rw_prewarm_read_file counted_read
#include "annibalemetal_prewarm_policy.h"
#undef rw_prewarm_read_file

static volatile unsigned commit_in_flight;
static volatile unsigned rw_fg_compile_active;
static volatile int rw_prewarm_stopping;
static pthread_mutex_t rw_harvest_lock = PTHREAD_MUTEX_INITIALIZER;
static unsigned rw_harvest_nkeys;
static bool rw_harvest_prune_active;
static dispatch_semaphore_t entered, release_prune;
static unsigned prune_calls;
static pthread_t submitter;

static bool held_prune(const char *root, const struct rw_prewarm_limits *lim,
                       struct rw_prewarm_prune_stats *stats) {
    assert(!pthread_equal(submitter, pthread_self()));
    ++prune_calls;
    dispatch_semaphore_signal(entered);
    if (prune_calls == 1)
        assert(!dispatch_semaphore_wait(release_prune, dispatch_time(DISPATCH_TIME_NOW, 5*NSEC_PER_SEC)));
    return rw_prewarm_prune(root, lim, stats);
}
#define rw_prewarm_prune held_prune
__ASYNC_FNS__
#undef rw_prewarm_prune

static inline void rw_fg_compile_enter(void) {
    __atomic_add_fetch(&rw_fg_compile_active, 1u, __ATOMIC_ACQ_REL);
}
static inline void rw_fg_compile_leave(void) {
    __atomic_sub_fetch(&rw_fg_compile_active, 1u, __ATOMIC_ACQ_REL);
}
static inline bool rw_prewarm_fg_busy(void) {
    return __atomic_load_n(&rw_fg_compile_active, __ATOMIC_ACQUIRE) != 0 ||
        __atomic_load_n(&commit_in_flight, __ATOMIC_ACQUIRE) != 0;
}

__YIELD_FN__

static unsigned count_regular_files(const char *dir_path) {
    DIR *d = opendir(dir_path);
    if (d == NULL) return 0;
    unsigned n = 0;
    struct dirent *de;
    while ((de = readdir(d)) != NULL) {
        if (de->d_name[0] == '.') continue;
        char p[PATH_MAX];
        struct stat st;
        if (snprintf(p, sizeof(p), "%s/%s", dir_path, de->d_name) < (int)sizeof(p) &&
            lstat(p, &st) == 0 && S_ISREG(st.st_mode)) {
            n++;
        }
    }
    closedir(d);
    return n;
}

static bool file_exists(const char *path) {
    struct stat st;
    return stat(path, &st) == 0;
}

static void set_mtime(const char *path, time_t sec) {
    struct timeval tv[2] = { { sec, 0 }, { sec, 0 } };
    assert(utimes(path, tv) == 0);
}

static void make_key(const char *tag, uint8_t out[RW_PREWARM_SHA_BYTES]) {
    rw_prewarm_sha256(tag, strlen(tag), out);
}

static uint64_t monotonic_ms(void) {
    struct timespec ts;
    assert(clock_gettime(CLOCK_MONOTONIC, &ts) == 0);
    return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)ts.tv_nsec / 1000000ULL;
}

static void test_sanitize_and_hex(void) {
    char prog[RW_PREWARM_PROG_MAX];
    rw_prewarm_sanitize_prog("../../etc/passwd", prog);
    assert(strchr(prog, '/') == NULL);
    assert(strcmp(prog, "..") != 0 && strcmp(prog, ".") != 0);
    rw_prewarm_sanitize_prog("..", prog);
    assert(strcmp(prog, "unknown") == 0);
    rw_prewarm_sanitize_prog("", prog);
    assert(strcmp(prog, "unknown") == 0);
    rw_prewarm_sanitize_prog("backboardd", prog);
    assert(strcmp(prog, "backboardd") == 0);

    uint8_t d[32];
    assert(!rw_prewarm_hex_decode("abcd", d));
    assert(!rw_prewarm_hex_decode("zzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzz", d));
}

static void test_dedup_roundtrip_and_corruption(const char *root) {
    const uint8_t shared_v[512] = { 0x11, 0x22, 0x33, 0x44 };
    uint8_t frag1[384], frag2[384], node_bc[256];
    memset(frag1, 0xA1, sizeof(frag1));
    memset(frag2, 0xB2, sizeof(frag2));
    memset(node_bc, 0xC3, sizeof(node_bc));

    struct { uint32_t fmt; uint32_t blend; uint64_t mask; } shape1 = { 80, 1, 0x12345678ULL };
    int args0[2] = { 3, -1 };
    unsigned after1[1] = { 0 };
    struct rw_prewarm_node_in nodes[2] = {
        { .function = "stitch_a", .args = args0, .num_args = 2, .after = NULL, .num_after = 0,
          .bitcode = node_bc, .size = sizeof(node_bc) },
        { .function = "early_ret", .args = NULL, .num_args = 0, .after = after1, .num_after = 1,
          .bitcode = NULL, .size = 0 },
    };
    struct rw_prewarm_linked_in linked[1] = {
        { .name = "visible_fn", .output = 7, .nodes = nodes, .num_nodes = 2 },
    };

    uint8_t k1[32], k2[32], k3[32];
    make_key("entry-1", k1);
    make_key("entry-2", k2);
    make_key("entry-3", k3);

    assert(rw_prewarm_entry_write(root, "backboardd", k1,
        shared_v, sizeof(shared_v), "vs_main",
        frag1, sizeof(frag1), "fs_main_1",
        &shape1, sizeof(shape1), linked, 1));
    assert(rw_prewarm_entry_write(root, "backboardd", k2,
        shared_v, sizeof(shared_v), "vs_main",
        frag2, sizeof(frag2), "fs_main_2",
        &shape1, sizeof(shape1), NULL, 0));
    /* Second process reuses identical shared_v + frag1: zero extra blob files created. */
    assert(rw_prewarm_entry_write(root, "SpringBoard", k3,
        shared_v, sizeof(shared_v), "vs_main",
        frag1, sizeof(frag1), "fs_main_1",
        &shape1, sizeof(shape1), NULL, 0));

    char blobs_dir[PATH_MAX];
    snprintf(blobs_dir, sizeof(blobs_dir), "%s/blobs", root);
    /* Exactly 4 unique blobs: shared_v, frag1, frag2, node_bc. */
    assert(count_regular_files(blobs_dir) == 4u);

    /* Round-trip parse metadata + materialize blobs. */
    char hex1[65], ep1[PATH_MAX];
    rw_prewarm_hex_encode(k1, hex1);
    snprintf(ep1, sizeof(ep1), "%s/entries/backboardd/%s", root, hex1);
    uint8_t *ebuf = NULL;
    size_t elen = 0;
    assert(rw_prewarm_read_file(ep1, RW_PREWARM_MAX_ENTRY, &ebuf, &elen));

    struct rw_prewarm_entry parsed;
    /* Shape size mismatch rejected cleanly. */
    assert(!rw_prewarm_entry_parse_meta(ebuf, elen, sizeof(shape1) + 4u, &parsed));
    /* Corrupted byte fails FNV-1a checksum. */
    ebuf[20] ^= 0xffu;
    assert(!rw_prewarm_entry_parse_meta(ebuf, elen, sizeof(shape1), &parsed));
    ebuf[20] ^= 0xffu;

    assert(rw_prewarm_entry_parse_meta(ebuf, elen, sizeof(shape1), &parsed));
    assert(parsed.vair == NULL && parsed.fair == NULL);
    assert(strcmp(parsed.vname, "vs_main") == 0);
    assert(strcmp(parsed.fname, "fs_main_1") == 0);
    assert(parsed.shape_size == sizeof(shape1));
    assert(memcmp(parsed.shape, &shape1, sizeof(shape1)) == 0);
    assert(parsed.num_linked == 1u && parsed.linked[0].num_nodes == 2u);
    assert(parsed.linked[0].output == 7u);
    assert(strcmp(parsed.linked[0].nodes[0].function, "stitch_a") == 0);
    assert(parsed.linked[0].nodes[0].num_args == 2u && parsed.linked[0].nodes[0].args[1] == -1);
    assert(parsed.linked[0].nodes[1].bitcode_size == 0u);
    assert(parsed.linked[0].nodes[1].num_after == 1u && parsed.linked[0].nodes[1].after[0] == 0u);

    assert(rw_prewarm_entry_load_blobs(root, &parsed));
    assert(parsed.vair != NULL && memcmp(parsed.vair, shared_v, sizeof(shared_v)) == 0);
    assert(parsed.fair != NULL && memcmp(parsed.fair, frag1, sizeof(frag1)) == 0);
    assert(parsed.linked[0].nodes[0].bitcode != NULL &&
           memcmp(parsed.linked[0].nodes[0].bitcode, node_bc, sizeof(node_bc)) == 0);
    assert(parsed.linked[0].nodes[1].bitcode == NULL);

    /* Tamper blob on disk -> SHA-256 verification must reject it. */
    char fhex[65], fpath[PATH_MAX];
    rw_prewarm_hex_encode(parsed.fblob_sha, fhex);
    snprintf(fpath, sizeof(fpath), "%s/blobs/%s", root, fhex);
    uint8_t bad_frag[sizeof(frag1)];
    memcpy(bad_frag, frag1, sizeof(frag1));
    bad_frag[0] ^= 0x55u;
    assert(rw_prewarm_atomic_write(fpath, bad_frag, sizeof(bad_frag), false));
    assert(rw_prewarm_blob_get(root, parsed.fblob_sha, sizeof(frag1)) == NULL);
    /* Restore intact blob. */
    assert(rw_prewarm_atomic_write(fpath, frag1, sizeof(frag1), false));
    uint8_t *ok_blob = rw_prewarm_blob_get(root, parsed.fblob_sha, sizeof(frag1));
    assert(ok_blob != NULL);
    free(ok_blob);

    rw_prewarm_entry_free(&parsed);
    free(ebuf);
}

static void test_crash_quarantine_and_fail_closed(const char *root) {
    uint8_t b_shared[256], b_v1[256], b_v2[256], b_v3[256], b_other[256];
    memset(b_shared, 0x10, sizeof(b_shared));
    memset(b_v1, 0x21, sizeof(b_v1));
    memset(b_v2, 0x22, sizeof(b_v2));
    memset(b_v3, 0x23, sizeof(b_v3));
    memset(b_other, 0x99, sizeof(b_other));
    uint32_t shape = 42;

    uint8_t e1[32], e2[32], e3[32], e4[32];
    make_key("q-e1", e1);
    make_key("q-e2", e2);
    make_key("q-e3", e3);
    make_key("q-e4", e4);

    assert(rw_prewarm_entry_write(root, "crashproc", e1, b_shared, sizeof(b_shared), "v", b_v1, sizeof(b_v1), "f1", &shape, sizeof(shape), NULL, 0));
    assert(rw_prewarm_entry_write(root, "crashproc", e2, b_shared, sizeof(b_shared), "v", b_v2, sizeof(b_v2), "f2", &shape, sizeof(shape), NULL, 0));
    assert(rw_prewarm_entry_write(root, "crashproc", e3, b_shared, sizeof(b_shared), "v", b_v3, sizeof(b_v3), "f3", &shape, sizeof(shape), NULL, 0));
    assert(rw_prewarm_entry_write(root, "crashproc", e4, b_other, sizeof(b_other), "vo", b_other, sizeof(b_other), "fo", &shape, sizeof(shape), NULL, 0));

    uint8_t sha_shared[32], sha_v1[32], sha_v2[32];
    rw_prewarm_sha256(b_shared, sizeof(b_shared), sha_shared);
    rw_prewarm_sha256(b_v1, sizeof(b_v1), sha_v1);
    rw_prewarm_sha256(b_v2, sizeof(b_v2), sha_v2);

    char hex1[65], hex2[65], hex3[65], hex4[65];
    char p1[PATH_MAX], p2[PATH_MAX], p3[PATH_MAX], p4[PATH_MAX], curp[PATH_MAX];
    rw_prewarm_hex_encode(e1, hex1);
    rw_prewarm_hex_encode(e2, hex2);
    rw_prewarm_hex_encode(e3, hex3);
    rw_prewarm_hex_encode(e4, hex4);
    snprintf(p1, sizeof(p1), "%s/entries/crashproc/%s", root, hex1);
    snprintf(p2, sizeof(p2), "%s/entries/crashproc/%s", root, hex2);
    snprintf(p3, sizeof(p3), "%s/entries/crashproc/%s", root, hex3);
    snprintf(p4, sizeof(p4), "%s/entries/crashproc/%s", root, hex4);
    snprintf(curp, sizeof(curp), "%s/state/crashproc.current", root);

    /* 1. Clean compile clears sentinel -> RW_RECOVER_CLEAN. */
    struct rw_prewarm_digest_list bl1 = { 0 };
    assert(rw_prewarm_dlist_add_unique(&bl1, sha_shared));
    assert(rw_prewarm_dlist_add_unique(&bl1, sha_v1));
    assert(rw_prewarm_sentinel_write(root, "crashproc", "air-v1", e1, &bl1));
    assert(file_exists(curp));
    assert(rw_prewarm_sentinel_clear(root, "crashproc"));
    assert(!file_exists(curp));
    struct rw_prewarm_quarantine q;
    assert(rw_prewarm_recover(root, "crashproc", "air-v1", &q) == RW_RECOVER_CLEAN);
    assert(q.entries.count == 0 && q.suspects.count == 0 && q.libraries.count == 0);
    rw_prewarm_quarantine_free(&q);

    /* 2. First crash on E1 -> single-entry quarantine, blobs become suspect, E2/E3 survive. */
    assert(rw_prewarm_sentinel_write(root, "crashproc", "air-v1", e1, &bl1));
    assert(rw_prewarm_recover(root, "crashproc", "air-v1", &q) == RW_RECOVER_QUARANTINED);
    assert(!file_exists(curp));
    assert(!file_exists(p1));
    assert(file_exists(p2) && file_exists(p3) && file_exists(p4));
    assert(q.entries.count == 1u && rw_prewarm_dlist_has(&q.entries, e1));
    assert(q.suspects.count == 2u && rw_prewarm_dlist_has(&q.suspects, sha_shared));
    assert(q.libraries.count == 0u);
    assert(rw_prewarm_quarantine_blocks(&q, e1, &bl1));
    rw_prewarm_quarantine_free(&q);

    /* 3. Idempotent double-crash: crash after quarantine persisted, before current unlinked. */
    assert(rw_prewarm_sentinel_write(root, "crashproc", "air-v1", e1, &bl1));
    assert(rw_prewarm_recover(root, "crashproc", "air-v1", &q) == RW_RECOVER_QUARANTINED);
    assert(!file_exists(curp));
    /* Must NOT double-strike sha_shared into library! */
    assert(q.entries.count == 1u);
    assert(q.suspects.count == 2u && rw_prewarm_dlist_has(&q.suspects, sha_shared));
    assert(q.libraries.count == 0u);
    assert(file_exists(p2) && file_exists(p3) && file_exists(p4));
    rw_prewarm_quarantine_free(&q);

    /* 4. Second distinct crash on E2 sharing sha_shared -> promotes sha_shared to library,
     * deleting BOTH E2 and sibling E3 while preserving unrelated E4! */
    struct rw_prewarm_digest_list bl2 = { 0 };
    assert(rw_prewarm_dlist_add_unique(&bl2, sha_shared));
    assert(rw_prewarm_dlist_add_unique(&bl2, sha_v2));
    assert(rw_prewarm_sentinel_write(root, "crashproc", "air-v1", e2, &bl2));
    assert(rw_prewarm_recover(root, "crashproc", "air-v1", &q) == RW_RECOVER_QUARANTINED);
    assert(!file_exists(curp));
    assert(!file_exists(p2) && !file_exists(p3));
    assert(file_exists(p4));
    assert(q.entries.count == 2u);
    assert(q.libraries.count == 1u && rw_prewarm_dlist_has(&q.libraries, sha_shared));
    assert(!rw_prewarm_dlist_has(&q.suspects, sha_shared));
    assert(rw_prewarm_quarantine_blocks(&q, e3, &bl2));
    rw_prewarm_quarantine_free(&q);

    /* 5. Fail-closed on read-only state dir (both sentinel write and recovery). */
    char state_dir[PATH_MAX];
    snprintf(state_dir, sizeof(state_dir), "%s/state", root);
    assert(rw_prewarm_sentinel_write(root, "crashproc", "air-v1", e4, NULL));
    assert(chmod(state_dir, 0555) == 0);
    assert(!rw_prewarm_sentinel_write(root, "crashproc", "air-v1", e4, NULL));
    assert(rw_prewarm_recover(root, "crashproc", "air-v1", &q) == RW_RECOVER_FAILED);
    /* Sentinel must remain untouched when quarantine save fails! */
    assert(file_exists(curp));
    rw_prewarm_quarantine_free(&q);
    assert(chmod(state_dir, 0777) == 0);
    /* Clear the test sentinel cleanly. */
    assert(rw_prewarm_sentinel_clear(root, "crashproc"));

    /* 6. Corrupt sentinel fails closed. */
    assert(rw_prewarm_atomic_write(curp, "corrupt garbage\n", 16, false));
    assert(rw_prewarm_recover(root, "crashproc", "air-v1", &q) == RW_RECOVER_FAILED);
    rw_prewarm_quarantine_free(&q);
    assert(rw_prewarm_sentinel_clear(root, "crashproc"));

    /* 7. Narrowed cache-key & compiler-ID quarantine lifecycle:
     * drv/kernel change (same air-v1) preserves quarantine; compiler change (air-v2) clears it. */
    assert(rw_prewarm_sync_cache_key(root, "air-v1", "drv-v1"));
    assert(rw_prewarm_sync_cache_key(root, "air-v1", "drv-v2"));
    bool cleared = true;
    assert(rw_prewarm_quarantine_load(root, "crashproc", "air-v1", &q, &cleared));
    assert(!cleared && q.entries.count == 2u && q.libraries.count == 1u);
    rw_prewarm_quarantine_free(&q);

    assert(rw_prewarm_quarantine_load(root, "crashproc", "air-v2", &q, &cleared));
    assert(cleared && q.entries.count == 0u && q.libraries.count == 0u);
    assert(file_exists(p4));
    rw_prewarm_quarantine_free(&q);

    /* Obsolete-compiler sentinel cleared cleanly without false quarantine. */
    assert(rw_prewarm_sentinel_write(root, "crashproc", "air-v1", e4, NULL));
    assert(rw_prewarm_recover(root, "crashproc", "air-v2", &q) == RW_RECOVER_CLEAN);
    assert(!file_exists(curp) && file_exists(p4) && q.entries.count == 0u);
    rw_prewarm_quarantine_free(&q);

    rw_prewarm_dlist_free(&bl1);
    rw_prewarm_dlist_free(&bl2);
}

static void test_background_prune(const char *root) {
    entered = dispatch_semaphore_create(0);
    release_prune = dispatch_semaphore_create(0);
    submitter = pthread_self();
    pthread_mutex_lock(&rw_harvest_lock);
    rw_harvest_nkeys = 63;
    rw_harvest_schedule_prune(root);
    assert(!rw_harvest_prune_active);
    rw_harvest_nkeys = 64;
    rw_harvest_schedule_prune(root);
    assert(rw_harvest_prune_active);
    pthread_mutex_unlock(&rw_harvest_lock);
    assert(!dispatch_semaphore_wait(entered, dispatch_time(DISPATCH_TIME_NOW, 5*NSEC_PER_SEC)));
    /* The scan is blocked here. Writers can still acquire the lock, and two
     * threshold crossings during the scan need just one follow-up scan. */
    pthread_mutex_lock(&rw_harvest_lock);
    for (rw_harvest_nkeys = 65; rw_harvest_nkeys <= 192; rw_harvest_nkeys++)
        rw_harvest_schedule_prune(root);
    pthread_mutex_unlock(&rw_harvest_lock);
    dispatch_semaphore_signal(release_prune);
    assert(!dispatch_semaphore_wait(entered, dispatch_time(DISPATCH_TIME_NOW, 5*NSEC_PER_SEC)));
    for (unsigned i = 0; i < 5000; i++) {
        pthread_mutex_lock(&rw_harvest_lock);
        bool active = rw_harvest_prune_active;
        pthread_mutex_unlock(&rw_harvest_lock);
        if (!active) break;
        usleep(1000);
    }
    pthread_mutex_lock(&rw_harvest_lock);
    assert(!rw_harvest_prune_active && prune_calls == 2);
    rw_harvest_nkeys = 256;
    __atomic_store_n(&rw_prewarm_stopping, 1, __ATOMIC_RELEASE);
    rw_harvest_schedule_prune(root);
    assert(!rw_harvest_prune_active);
    __atomic_store_n(&rw_prewarm_stopping, 0, __ATOMIC_RELEASE);
    pthread_mutex_unlock(&rw_harvest_lock);
    dispatch_release(entered);
    dispatch_release(release_prune);
}

static void test_prune_inventory(const char *root) {
    uint8_t data[128] = {1}, key[32], sha[32];
    uint32_t shape = 7;
    make_key("kept", key);
    assert(rw_prewarm_entry_write(root, "test", key, data, sizeof(data), "v",
        NULL, 0, NULL, &shape, sizeof(shape), NULL, 0));
    char path[PATH_MAX], hex[65];
    rw_prewarm_sha256(data, sizeof(data), sha);
    rw_prewarm_hex_encode(sha, hex);
    snprintf(path, sizeof(path), "%s/blobs/%s", root, hex);
    struct rw_prewarm_prune_stats ps;
    entry_reads = 0;
    assert(rw_prewarm_prune(root, NULL, &ps));
    assert(!entry_reads && ps.bytes_before == ps.bytes_after && ps.bytes_before > sizeof(data));
    set_mtime(path, time(NULL) - 8*24*3600);
    fail_entry_read = true;
    assert(!rw_prewarm_prune(root, NULL, &ps));
    assert(file_exists(path) && entry_reads == 1);
    fail_entry_read = false;
    assert(rw_prewarm_prune(root, NULL, &ps) && entry_reads == 2 && file_exists(path));

    /* Five sparse 27 MiB orphans exercise the actual 128/96 MiB thresholds. */
    for (unsigned i = 0; i < 5; i++) {
        char orphan[PATH_MAX];
        snprintf(orphan, sizeof(orphan), "%s/blobs/%064x", root, i+1);
        int fd = open(orphan, O_WRONLY|O_CREAT|O_EXCL, 0600);
        assert(fd >= 0 && !ftruncate(fd, 27u<<20) && !close(fd));
    }
    char lock[PATH_MAX];
    snprintf(lock, sizeof(lock), "%s/state/.prune.lock", root);
    int fd = open(lock, O_RDWR);
    assert(fd >= 0 && !flock(fd, LOCK_EX|LOCK_NB));
    assert(rw_prewarm_prune(root, NULL, &ps) && !ps.bytes_before && entry_reads == 2);
    assert(!close(fd));
    assert(rw_prewarm_prune(root, NULL, &ps));
    assert(ps.bytes_before > (128u<<20) && ps.bytes_after <= (96u<<20));
    assert(ps.stage2_orphans == 2 && !ps.stage3_entries && file_exists(path));
    printf("PASS inventory 0 cold entry reads, error keeps references, %llu -> %llu bytes\n",
           (unsigned long long)ps.bytes_before, (unsigned long long)ps.bytes_after);
}

static void test_three_stage_lru_pruner(const char *root) {
    uint8_t blob_old_orph[600], blob_med_orph[1000], blob_rec_orph[800];
    uint8_t blob_shared[1200], blob_u1[1200], blob_u2[1200], blob_u3[1200];
    memset(blob_old_orph, 0x01, sizeof(blob_old_orph));
    memset(blob_med_orph, 0x02, sizeof(blob_med_orph));
    memset(blob_rec_orph, 0x03, sizeof(blob_rec_orph));
    memset(blob_shared, 0x04, sizeof(blob_shared));
    memset(blob_u1, 0x05, sizeof(blob_u1));
    memset(blob_u2, 0x06, sizeof(blob_u2));
    memset(blob_u3, 0x07, sizeof(blob_u3));

    assert(rw_prewarm_ensure_dirs(root, "pA"));
    uint8_t sha_old[32], sha_med[32], sha_rec[32], sha_sh[32], sha_u1[32], sha_u2[32], sha_u3[32];
    assert(rw_prewarm_blob_put(root, blob_old_orph, sizeof(blob_old_orph), sha_old));
    assert(rw_prewarm_blob_put(root, blob_med_orph, sizeof(blob_med_orph), sha_med));
    assert(rw_prewarm_blob_put(root, blob_rec_orph, sizeof(blob_rec_orph), sha_rec));

    char h[65], p_old[PATH_MAX], p_med[PATH_MAX], p_rec[PATH_MAX];
    rw_prewarm_hex_encode(sha_old, h); snprintf(p_old, sizeof(p_old), "%s/blobs/%s", root, h);
    rw_prewarm_hex_encode(sha_med, h); snprintf(p_med, sizeof(p_med), "%s/blobs/%s", root, h);
    rw_prewarm_hex_encode(sha_rec, h); snprintf(p_rec, sizeof(p_rec), "%s/blobs/%s", root, h);

    const time_t NOW = 100000;
    set_mtime(p_old, NOW - 200); /* > orphan_old_sec (100) */
    set_mtime(p_med, NOW - 50);  /* between grace (30) and old (100) */
    set_mtime(p_rec, NOW - 5);   /* inside recent grace (30) */

    /* Stage 1 only (total < high_water): old orphan removed unconditionally; med/rec stay. */
    struct rw_prewarm_limits lim = {
        .high_water_bytes = 5000,
        .low_water_bytes = 3000,
        .orphan_old_sec = 100,
        .recent_grace_sec = 30,
        .recent_grace_bytes = 1024,
        .now_sec = (uint64_t)NOW,
    };
    struct rw_prewarm_prune_stats ps;
    assert(rw_prewarm_prune(root, &lim, &ps));
    assert(ps.stage1_orphans == 1u && ps.stage2_orphans == 0u && ps.stage3_entries == 0u);
    assert(!file_exists(p_old) && file_exists(p_med) && file_exists(p_rec));

    /* Stage 2 + Stage 3: add 3 live entries across 2 processes pushing total > high_water. */
    uint32_t shape = 7;
    uint8_t k1[32], k2[32], k3[32];
    make_key("lru-1", k1);
    make_key("lru-2", k2);
    make_key("lru-3", k3);
    assert(rw_prewarm_entry_write(root, "pA", k1, blob_shared, sizeof(blob_shared), "v", blob_u1, sizeof(blob_u1), "f", &shape, sizeof(shape), NULL, 0));
    assert(rw_prewarm_entry_write(root, "pA", k2, blob_shared, sizeof(blob_shared), "v", blob_u2, sizeof(blob_u2), "f", &shape, sizeof(shape), NULL, 0));
    assert(rw_prewarm_entry_write(root, "pB", k3, blob_shared, sizeof(blob_shared), "v", blob_u3, sizeof(blob_u3), "f", &shape, sizeof(shape), NULL, 0));

    rw_prewarm_sha256(blob_shared, sizeof(blob_shared), sha_sh);
    rw_prewarm_sha256(blob_u1, sizeof(blob_u1), sha_u1);
    rw_prewarm_sha256(blob_u2, sizeof(blob_u2), sha_u2);
    rw_prewarm_sha256(blob_u3, sizeof(blob_u3), sha_u3);

    char ep1[PATH_MAX], ep2[PATH_MAX], ep3[PATH_MAX];
    char bp_sh[PATH_MAX], bp_u1[PATH_MAX], bp_u2[PATH_MAX], bp_u3[PATH_MAX];
    rw_prewarm_hex_encode(k1, h); snprintf(ep1, sizeof(ep1), "%s/entries/pA/%s", root, h);
    rw_prewarm_hex_encode(k2, h); snprintf(ep2, sizeof(ep2), "%s/entries/pA/%s", root, h);
    rw_prewarm_hex_encode(k3, h); snprintf(ep3, sizeof(ep3), "%s/entries/pB/%s", root, h);
    rw_prewarm_hex_encode(sha_sh, h); snprintf(bp_sh, sizeof(bp_sh), "%s/blobs/%s", root, h);
    rw_prewarm_hex_encode(sha_u1, h); snprintf(bp_u1, sizeof(bp_u1), "%s/blobs/%s", root, h);
    rw_prewarm_hex_encode(sha_u2, h); snprintf(bp_u2, sizeof(bp_u2), "%s/blobs/%s", root, h);
    rw_prewarm_hex_encode(sha_u3, h); snprintf(bp_u3, sizeof(bp_u3), "%s/blobs/%s", root, h);

    /* Make k1 oldest, k2 second, k3 newest, then touch k1 so k2 becomes the LRU victim! */
    set_mtime(ep1, NOW - 80);
    set_mtime(ep2, NOW - 60);
    set_mtime(ep3, NOW - 10);
    rw_prewarm_touch_entry(root, "pA", k1); /* mtime -> wall now (>> NOW) */

    /* Total here is 1000(med) + 800(rec) + 4*1200(live blobs) + 3*138(entries) = 7014 B.
     * Stage 2 with high=6500, low=6200: Pass 2A evicts med orphan (7014 -> 6014 <= 6200),
     * stopping before touching grace-protected rec orphan! */
    struct rw_prewarm_limits lim_s2 = lim;
    lim_s2.high_water_bytes = 6500;
    lim_s2.low_water_bytes = 6200;
    assert(rw_prewarm_prune(root, &lim_s2, &ps));
    assert(ps.stage2_orphans == 1u && ps.stage3_entries == 0u);
    assert(!file_exists(p_med) && file_exists(p_rec));

    /* Drive total below 4500 (from 6014): Pass 2B evicts grace-protected rec orphan (5214),
     * then Stage 3 evicts k2 + u2 (3876 <= 4500), keeping shared + touched k1 + newest k3! */
    struct rw_prewarm_limits lim_s3 = lim;
    lim_s3.high_water_bytes = 4500;
    lim_s3.low_water_bytes = 4800; /* clamped to high=4500 */
    assert(rw_prewarm_prune(root, &lim_s3, &ps));
    assert(ps.bytes_after <= 4500u);
    assert(ps.stage2_orphans == 1u && !file_exists(p_rec));
    assert(ps.stage3_entries == 1u && ps.stage3_blobs == 1u);
    assert(!file_exists(ep2) && !file_exists(bp_u2));
    assert(file_exists(ep1) && file_exists(bp_u1));
    assert(file_exists(ep3) && file_exists(bp_u3));
    assert(file_exists(bp_sh));
}

struct yield_ctx {
    const char *root;
    bool result;
    uint64_t elapsed_ms;
};

static void *yield_worker(void *arg) {
    struct yield_ctx *ctx = (struct yield_ctx *)arg;
    uint64_t t0 = monotonic_ms();
    ctx->result = rw_prewarm_yield_if_busy(ctx->root);
    ctx->elapsed_ms = monotonic_ms() - t0;
    return NULL;
}

static void test_yield_progress_and_stop(const char *root) {
    rw_prewarm_write_progress(root, "backboardd", "running", 12, 50, 1, 2);
    char pp[PATH_MAX];
    snprintf(pp, sizeof(pp), "%s/progress.backboardd", root);
    uint8_t *buf = NULL;
    size_t len = 0;
    assert(rw_prewarm_read_file(pp, 256, &buf, &len));
    assert(strcmp((char *)buf, "running 12 50 1 2\n") == 0);
    free(buf);

    /* Zero wait when idle. */
    struct yield_ctx c0 = { .root = root };
    uint64_t t0 = monotonic_ms();
    assert(rw_prewarm_yield_if_busy(root));
    assert(monotonic_ms() - t0 < 20u);

    /* Yields while foreground compile is active, resumes on leave. */
    rw_fg_compile_enter();
    pthread_t th;
    assert(pthread_create(&th, NULL, yield_worker, &c0) == 0);
    usleep(40000);
    rw_fg_compile_leave();
    assert(pthread_join(th, NULL) == 0);
    assert(c0.result && c0.elapsed_ms >= 30u);

    /* Yields while commit_in_flight is active. */
    struct yield_ctx c1 = { .root = root };
    __atomic_store_n(&commit_in_flight, 1u, __ATOMIC_RELEASE);
    assert(pthread_create(&th, NULL, yield_worker, &c1) == 0);
    usleep(30000);
    __atomic_store_n(&commit_in_flight, 0u, __ATOMIC_RELEASE);
    assert(pthread_join(th, NULL) == 0);
    assert(c1.result && c1.elapsed_ms >= 20u);

    /* Stop file halts prewarm cleanly. */
    char sp[PATH_MAX];
    snprintf(sp, sizeof(sp), "%s/stop", root);
    assert(rw_prewarm_atomic_write(sp, "1\n", 2, false));
    assert(rw_prewarm_stop_file_present(root));
    assert(!rw_prewarm_yield_if_busy(root));
    assert(unlink(sp) == 0);
}

static void test_stale_sentinel_temp(const char *root) {
    assert(rw_prewarm_ensure_dirs(root, "restart"));
    char old[PATH_MAX];
    snprintf(old, sizeof(old), "%s/state/restart.current.tmp.%ld.1", root, (long)getpid());
    int fd = open(old, O_CREAT | O_EXCL | O_WRONLY, 0600);
    assert(fd >= 0 && write(fd, "old", 3) == 3 && close(fd) == 0);
    uint8_t key[RW_PREWARM_SHA_BYTES] = {1};
    assert(rw_prewarm_sentinel_write(root, "restart", "air-v1", key, NULL));
    char bytes[4] = {0};
    fd = open(old, O_RDONLY);
    assert(fd >= 0 && read(fd, bytes, sizeof(bytes)) == 3 && close(fd) == 0);
    assert(!strcmp(bytes, "old"));
    assert(rw_prewarm_sentinel_clear(root, "restart"));
}

int main(int argc, char **argv) {
    assert(argc == 2);
    char d1[PATH_MAX], d2[PATH_MAX], d3[PATH_MAX], d4[PATH_MAX];
    snprintf(d1, sizeof(d1), "%s/dedup", argv[1]);
    snprintf(d2, sizeof(d2), "%s/crash", argv[1]);
    snprintf(d3, sizeof(d3), "%s/prune", argv[1]);
    snprintf(d4, sizeof(d4), "%s/yield", argv[1]);

    test_stale_sentinel_temp(argv[1]);
    test_sanitize_and_hex();
    test_dedup_roundtrip_and_corruption(d1);
    test_crash_quarantine_and_fail_closed(d2);
    test_three_stage_lru_pruner(d3);
    char inventory[PATH_MAX];
    snprintf(inventory, sizeof(inventory), "%s/inventory", argv[1]);
    test_prune_inventory(inventory);
    test_background_prune(inventory);
    assert(rw_prewarm_ensure_dirs(d4, "backboardd"));
    test_yield_progress_and_stop(d4);
    printf("PASS prewarm_store (dedup, roundtrip, crash-quarantine, fail-closed, lru-3stage, yield)\n");
    return 0;
}
'''


def build_and_run(store_text: str, policy_text: str, yield_fn: str, expect_pass: bool, label: str) -> None:
    with tempfile.TemporaryDirectory(prefix=f"prewarm-store-{label}-") as tmp:
        tdir = Path(tmp)
        (tdir / "annibalemetal_prewarm_store.h").write_text(store_text)
        (tdir / "annibalemetal_prewarm_policy.h").write_text(policy_text)
        src = tdir / "test.c"
        exe = tdir / "test"
        run_root = tdir / "run"
        run_root.mkdir()
        prewarm = PREWARM_INC.read_text()
        async_fns = "\n".join([
            next(line for line in prewarm.splitlines() if line.startswith("#define RW_HARVEST_PRUNE_INTERVAL")),
            extract_fn(prewarm, "static void\nrw_harvest_prune("),
            extract_fn(prewarm, "static void\nrw_harvest_schedule_prune("),
        ])
        src.write_text(HARNESS.replace("__YIELD_FN__", yield_fn).replace("__ASYNC_FNS__", async_fns))
        subprocess.run(
            [
                "clang", "-std=c11", "-Wall", "-Wextra", "-Werror",
                "-fsanitize=address,undefined",
                "-I", str(tdir), str(src), "-o", str(exe),
            ],
            check=True,
        )
        res = subprocess.run([str(exe), str(run_root)], capture_output=True, text=True)
        if expect_pass:
            if res.returncode != 0:
                raise AssertionError(f"{label} failed (rc={res.returncode}):\n{res.stdout}\n{res.stderr}")
            print(res.stdout, end="")
        else:
            if res.returncode == 0:
                raise AssertionError(f"mutant {label} unexpectedly PASSED!")
            print(f"PASS mutant caught: {label} (rc={res.returncode})")


def main() -> int:
    store = STORE_H.read_text()
    policy = POLICY_H.read_text()
    yield_fn = extract_fn(PREWARM_INC.read_text(), "static bool\nrw_prewarm_yield_if_busy(")

    build_and_run(store, policy, yield_fn, True, "baseline")

    store_mutations = [
        (
            "drop-blob-sha256-verify",
            "if (memcmp(actual, sha, RW_PREWARM_SHA_BYTES) != 0) {",
            "if (false && memcmp(actual, sha, RW_PREWARM_SHA_BYTES) != 0) {",
        ),
    ]
    for name, old, new in store_mutations:
        assert old in store, f"mutation anchor missing for {name}"
        build_and_run(store.replace(old, new, 1), policy, yield_fn, False, name)

    policy_mutations = [
        (
            "drop-idempotency-guard",
            "if (!rw_prewarm_dlist_has(&q->entries, crashed_key)) {",
            "if (true) {",
        ),
        (
            "drop-2strike-library-promotion",
            "if (rw_prewarm_dlist_has(&q->suspects, b)) {",
            "if (false && rw_prewarm_dlist_has(&q->suspects, b)) {",
        ),
        (
            "drop-fail-closed-quarantine-save",
            "if (!rw_prewarm_quarantine_save(root, prog_safe, q)) {\n\t\treturn RW_RECOVER_FAILED;\n\t}",
            "(void)rw_prewarm_quarantine_save(root, prog_safe, q);",
        ),
    ]
    for name, old, new in policy_mutations:
        assert old in policy, f"mutation anchor missing for {name}"
        build_and_run(store, policy.replace(old, new, 1), yield_fn, False, name)

    print("ALL PREWARM STORE TESTS & MUTATIONS PASSED")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
