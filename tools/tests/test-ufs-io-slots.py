#!/usr/bin/env python3
"""Exercise production UFS slot allocation, synchronous I/O and descriptor checks in memory."""
import os
from pathlib import Path
import subprocess
import tempfile

ANN = Path(__file__).resolve().parents[2] / "xnu/files/bsd/dev/annibale"
hc = (ANN / "annibale_ufshc.c").read_text()
rw = (ANN / "annibale_ufshc_rw.inc").read_text()


def between(text, start, end):
    pos = text.index(start)
    return text[pos:text.index(end, pos)]


# Include the queue and actual command encoders, whitelist and descriptor builders.
# No host file or physical address is used for DMA.
types = between(hc, "#define UTRD_CT_MASK", "static vm_offset_t hc;")
commands = between(rw, "#define HC_WRITE_RANGES", "static void\nhc_make_tur(")
descriptors = between(rw, "#define UCD_PRDT_ENTRIES", "extern void *buf_upl(")
sync_io = between(rw, "static int\nhc_read_blocks(", "int\nufshc_strategy_async(")
maintenance = between(rw, "int\nufshc_sync_cache(", "#endif /* _ANNIBALE_UFSHC_RW_INC_")

source = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>

typedef void *buf_t;
typedef uintptr_t vm_offset_t;
#ifndef __unused
#define __unused __attribute__((unused))
#endif
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define os_atomic_load(p, m) (*(p))
#define os_atomic_andnot(p, v, m) (*(p) &= ~(v))
#define os_atomic_or(p, v, m) (*(p) |= (v))
#define os_atomic_inc(p, m) (++(*(p)))
#define os_atomic_dec(p, m) (--(*(p)))
#define os_atomic_inc_orig(p, m) ((*(p))++)
#define os_atomic_add(p, v, m) (*(p) += (v))
#define os_atomic_cmpxchg(p, a, b, m) __sync_bool_compare_and_swap((p), (a), (b))
#define __builtin_arm_yield() assert(!"unexpected busy wait")
#define hc_say(...) ((void)0)

""" + types + r"""
static uint32_t hc_nslots = SLOTS - 2, hc_polled = SLOTS - 1, hc_slot_buffer = BLOCK;
static uint32_t hc_free, hc_in_flight, hc_write_in_flight, hc_lun_mask = 1;
static uint64_t hc_most_in_flight, hc_slot_waits, hc_slot_wait_ticks, hc_lock_ticks, hc_flight_hist[6];
static uint64_t hc_requests, hc_bytes, hc_write_requests, hc_write_errors, hc_write_bytes;
static uint32_t hc_refused, hc_hang_after, hc_hanging;
static bool hc_in = true, hc_usable = true, hc_closed, hc_dead, hc_dma_coherent;
static struct hc_slot hc_slots[SLOTS], *credit;
static uint32_t descriptors[SLOTS][8], commands[SLOTS][2048 / 4];
static uint8_t data[SLOTS][BLOCK], buffer[SLOTS * BLOCK];
static int hc_lock;
static void lck_mtx_lock(int *l) { assert(!*l); *l = 1; }
static void lck_mtx_unlock(int *l) { assert(*l); *l = 0; }
static void wakeup(void *event) { assert(hc_lock && event == &hc_free); }
static uint64_t mach_absolute_time(void) { return 1; }
static void ufshc_power_busy(void) { assert(!hc_lock && hc_in_flight); }
static void hc_leave_awake(void) { assert(hc_lock && hc_in_flight); hc_in_flight--; }
static void hc_give(struct hc_slot *s);
static void wait_for_credit(void) {
    assert(hc_lock && credit);
    hc_give(credit);
    credit = NULL;
}
#define msleep(...) wait_for_credit()
#include "annibale_ufshc_slots.inc"

static void FlushPoC_DcacheRegion(vm_offset_t va, size_t n) { assert(va && n <= BLOCK); }
static void hc_hang(uint32_t slot) { (void)slot; assert(false); }
static const char *hc_refusal_rpmb_or_query(const uint8_t *cmd, uint32_t type) {
    (void)cmd; (void)type;
    return "unexpected in this test";
}
""" + commands + descriptors + r"""

/* Model doorbells and completion, not queue selection or command formation. */
static uint32_t expected_op, peak_writes, rings;
static int submission_error, completion_error;
static bool no_submission;

static int hc_ring_for_link_state(struct hc_slot *s, bool link_probe) {
    volatile uint8_t *cmd = (volatile uint8_t *)s->ucd;
    assert(!no_submission);
    assert(!hc_lock && !link_probe && !s->is_async && cmd[16] == expected_op);
    assert(s->number > 0 && s->number <= hc_nslots && cmd[3] == s->number);
    assert(s->is_write == (expected_op != 0x28));
    assert(!s->is_write || hc_write_in_flight > 0);
    if (expected_op == 0x2a) assert(cmd[17] == 8);
    if (expected_op == 0x42) {
        assert((s->utrd[7] & 0xffff) == 1 && s->data[1] == 22 && s->data[3] == 16);
        assert(s->data[15] == 7 && s->data[19] == 2);
    }
    if (expected_op == 0x35) assert((s->utrd[7] & 0xffff) == 0);
    if (expected_op == 0x28) memset(s->data, 0xa5, BLOCK);
    if (hc_write_in_flight > peak_writes) peak_writes = hc_write_in_flight;
    rings++;
    return submission_error;
}
static int hc_ring(struct hc_slot *s) { return hc_ring_for_link_state(s, false); }
static int hc_complete(struct hc_slot *s, const char *what, bool tur) {
    assert(!hc_lock && !tur && what && !(hc_free & (1u << s->number)));
    return completion_error;
}

#define UFSHC_UTRLDBR 0x58
static uint32_t polled_rings;
static bool block_flush;
static void ufshc_power_late(void) { assert(!hc_lock); }
static uint64_t hc_us_since(uint64_t t) { (void)t; return 0; }
static uint32_t hc_read(uint32_t r) { assert(r == UFSHC_UTRLDBR); return 0; }
static bool hc_can_ring(uint32_t bit) {
    assert(bit == (1u << hc_polled));
    return !block_flush || !polled_rings;
}
static void hc_write(uint32_t r, uint32_t bit) {
    assert(!hc_lock && r == UFSHC_UTRLDBR && bit == (1u << hc_polled));
    volatile uint8_t *cmd = (volatile uint8_t *)hc_slots[hc_polled].ucd;
    assert(cmd[16] == (polled_rings ? 0x35 : 0x2a));
    polled_rings++;
}
static bool hc_answer_ok(struct hc_slot *s, bool tur) { return s->number == hc_polled && !tur; }

""" + sync_io + maintenance + r"""
static void assert_drained(void) {
    assert(hc_free == 0x7ffffffeu && !hc_in_flight && !hc_write_in_flight && !hc_lock);
}
int main(void) {
    for (uint32_t i = 0; i < SLOTS; i++) {
        hc_slots[i].number = i;
        hc_slots[i].ucd = commands[i];
        hc_slots[i].utrd = descriptors[i];
        hc_slots[i].data = data[i];
    }
    hc_free = 0x7ffffffeu;  /* reserve proof and polled slots */
    assert(ufshc_add_write_range(0, 1, 128));
    hc_closed = true;
    assert(!hc_take(true) && !hc_take_for(false, true));
    hc_closed = false;
    assert_drained();
    assert(hc_write_slot_allowed(15, 31) && !hc_write_slot_allowed(16, 31));
    assert(hc_write_slot_allowed(15, 32) && !hc_write_slot_allowed(16, 32));
    assert(hc_write_slot_allowed(0, 1) && !hc_write_slot_allowed(1, 1));

    expected_op = 0x2a;
    assert(!ufshc_write(0, BLOCK, buffer, sizeof(buffer), true));
    assert(peak_writes == 15 && rings == SLOTS && !hc_slot_waits);
    assert_drained();

    /* With 15 writes in flight, a multi-block read can still use all 15
     * remaining normal slots and drain them without waiting for a writer. */
    struct hc_slot *held[15];
    for (unsigned i = 0; i < 15; i++) {
        held[i] = hc_take_for(false, true);
        assert(held[i] && held[i]->is_write);
    }
    assert(!hc_take_for(false, true) && hc_write_in_flight == 15);
    expected_op = 0x28;
    assert(!ufshc_read(0, 37, buffer, sizeof(buffer)));
    assert(hc_most_in_flight == 30 && hc_in_flight == 15 && hc_write_in_flight == 15);
    assert(!hc_slot_waits && hc_requests == SLOTS + 1 && hc_bytes == sizeof(buffer) + BLOCK);
    for (unsigned i = 0; i < sizeof(buffer); i++) assert(buffer[i] == 0xa5);

    /* Both maintenance commands must wait for a write credit and return it. */
    expected_op = 0x35;
    credit = held[14];
    assert(!ufshc_sync_cache(0) && !credit && hc_slot_waits == 1 && hc_write_in_flight == 14);
    credit = hc_take_for(false, true);
    expected_op = 0x42;
    assert(!ufshc_unmap(0, 7, 2) && !credit && hc_slot_waits == 2 && hc_write_in_flight == 14);
    lck_mtx_lock(&hc_lock);
    for (unsigned i = 0; i < 14; i++) hc_give(held[i]);
    lck_mtx_unlock(&hc_lock);
    assert_drained();

    submission_error = ENXIO;
    assert(ufshc_unmap(0, 7, 2) == ENXIO);
    submission_error = 0;
    completion_error = EIO;
    expected_op = 0x35;
    assert(ufshc_sync_cache(0) == EIO);
    assert(ufshc_sync_cache(1) == EPERM);
    assert(ufshc_unmap(0, 127, 2) == EPERM);
    no_submission = true;
    assert(ufshc_unmap(0, UINT64_MAX, 2) == EPERM);
    assert(ufshc_unmap(0, 7, 0) == EPERM);
    no_submission = false;
    assert_drained();

    assert(!ufshc_write_polled(0, BLOCK, buffer, BLOCK) && polled_rings == 2);
    polled_rings = 0;
    assert(ufshc_write_polled(0, UINT64_MAX - BLOCK + 1, buffer, BLOCK) == EINVAL);
    assert(!polled_rings);
    block_flush = true;
    assert(ufshc_write_polled(0, BLOCK, buffer, BLOCK) == ENXIO && polled_rings == 1);
    assert_drained();
    puts("UFS production I/O: read reserve, write credits, CACHE/UNMAP, polled flush passed");
    return 0;
}
"""
source = source.replace('__asm__ volatile ("dsb sy" ::: "memory");', '__atomic_thread_fence(__ATOMIC_SEQ_CST);')
with tempfile.TemporaryDirectory() as tmp:
    src, binary = Path(tmp) / "test.c", Path(tmp) / "test"
    src.write_text(source)
    subprocess.run([
        os.environ.get("CC", "cc"), f"-I{ANN}", "-std=gnu11", "-Wall", "-Wextra", "-Werror",
        "-fsanitize=address,undefined", "-fno-sanitize-recover=all", str(src), "-o", str(binary),
    ], check=True)
    subprocess.run([str(binary)], check=True)
