#!/usr/bin/env python3
"""Host unit tests for UFS 4.0 bCaseRoughTemp (IDN 0x18) read-only query whitelist, decoding, cache, and Hibern8 safety."""
import os
from pathlib import Path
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
#include <strings.h>
#include <time.h>

#ifndef __unused
#define __unused __attribute__((unused))
#endif
#ifndef __DECONST
#define __DECONST(t, v) ((t)(uintptr_t)(v))
#endif

typedef uintptr_t vm_offset_t;
#define LCK_MTX_DECLARE(m, g) int m
#define os_atomic_load(p, o) (*(p))
#define os_atomic_inc(p, o) (++(*(p)))
#define os_atomic_dec(p, o) (--(*(p)))
#define FlushPoC_DcacheRegion(a, l) do { (void)(a); (void)(l); } while (0)
#define SYSCTL_PROC(...)
#define SYSCTL_OUT(r, p, n) (memcpy((r)->text, p, n), 0)

struct sysctl_oid;
struct sysctl_req { char text[256]; };

#define UTRD_CT_UFS      (1u << 28)
#define UTRD_DD_NONE     (0u << 25)
#define UTRD_DD_OUT      (1u << 25)
#define UTRD_DD_IN       (2u << 25)
#define UTRD_DD_MASK     (3u << 25)
#define UTRD_INT         (1u << 24)
#define OCS_SUCCESS      0x00u
#define UPIU_COMMAND     0x01u
#define UPIU_RESPONSE    0x21u
#define UPIU_FLAG_READ   0x40u
#define UPIU_FLAG_WRITE  0x20u
#define UCD_RESPONSE     0x200u
#define UFSHC_UTRLDBR    0x58u
#define UFSHC_IS         0x20u
#define TIMEOUT_MS       1000u
#define PRIBIO           0
#define THREAD_TIMED_OUT 1
typedef int wait_result_t;

struct hc_cmd {
    uint8_t  upiu[32];
    uint32_t dw0;
};

struct hc_slot {
    uint32_t number;
    uint32_t utrd[8];
    uint8_t  ucd[1024];
    uint8_t  data[4096];
};

static int hc_lck_grp __attribute__((unused));
static int hc_lock;
static bool hc_usable = true, hc_in = true, hc_dead = false, hc_closed = false;
static uint32_t hc_slot_buffer = 4096;
static uint64_t hc_spin_us = 100, hc_sleeps = 0;
static int hc_sync_waiters = 0, hc_sync_event = 0;
static bool ufs_gated = false;
static bool panel_off = false;
static uint64_t fake_us = 1000000ULL;

static uint64_t mach_absolute_time(void) { return fake_us; }
static uint64_t hc_us_since(uint64_t since) { return fake_us - since; }
static bool annibale_panel_is_off(void) { return panel_off; }
static void lck_mtx_lock(int *l) { assert((*l)++ == 0); }
static void lck_mtx_unlock(int *l) { assert((*l)-- == 1); }
static uint32_t hc_read(uint32_t reg) { (void)reg; return 0u; }
static void hc_off(void) {}
static void hc_say(const char *fmt, ...) { (void)fmt; }
static wait_result_t msleep(void *ch, int *l, int p, const char *w, struct timespec *ts) {
    (void)ch; (void)l; (void)p; (void)w; (void)ts; return 0;
}
#define __builtin_arm_yield() ((void)0)

static struct hc_slot mock_slot = { .number = 3 };
static bool mock_slots_busy = false;
static unsigned mock_takes = 0;
static unsigned mock_gives = 0;
static uint32_t mock_attr_val = 0x73u; /* 115 - 80 = +35 C */
static uint8_t mock_qresp = 0x00u;
static uint32_t mock_ocs = OCS_SUCCESS;
static const char *last_refusal = NULL;

static const char *hc_refusal_rpmb_or_query(const uint8_t *upiu, uint32_t dw0);

static struct hc_slot *hc_take(bool wait) {
    assert(!wait); /* temperature probe must never block APFS I/O */
    mock_takes++;
    if (mock_slots_busy) return NULL;
    memset(&mock_slot.utrd, 0, sizeof(mock_slot.utrd));
    memset(&mock_slot.ucd, 0, sizeof(mock_slot.ucd));
    return &mock_slot;
}
static void hc_give(struct hc_slot *s) {
    assert(s == &mock_slot);
    mock_gives++;
}
static int hc_place(struct hc_slot *s, const struct hc_cmd *c, uint32_t len) {
    assert(len == 0);
    last_refusal = hc_refusal_rpmb_or_query(c->upiu, c->dw0);
    if (last_refusal != NULL) return EPERM;
    memcpy(s->ucd, c->upiu, 32);
    return 0;
}
static int hc_ring(struct hc_slot *s) {
    s->utrd[2] = mock_ocs;
    uint8_t *r = s->ucd + UCD_RESPONSE;
    r[0] = 0x36u; /* UPIU_QUERY_RESPONSE */
    r[3] = (uint8_t)s->number;
    r[6] = mock_qresp;
    r[20] = (uint8_t)(mock_attr_val >> 24);
    r[21] = (uint8_t)(mock_attr_val >> 16);
    r[22] = (uint8_t)(mock_attr_val >> 8);
    r[23] = (uint8_t)(mock_attr_val & 0xffu);
    return 0;
}
static int hc_complete(struct hc_slot *s, const char *w, bool intr) {
    (void)s; (void)w; (void)intr; return 0;
}

#define UFSHC_TEMP_FLAG_VALID  (1u << 0)
#define UFSHC_TEMP_FLAG_CACHED (1u << 1)
#include "annibale_ufshc_rpmb.inc"

static void test_whitelist(void) {
    uint8_t u[32];
    memset(u, 0, sizeof(u));
    u[0] = UPIU_QUERY_REQUEST;
    u[5] = UPIU_QUERY_FUNC_STD_RD;
    u[12] = UPIU_QUERY_OP_READ_ATTR;
    u[13] = UFS_ATTR_IDN_CASE_ROUGH_TEMP;
    assert(hc_refusal_rpmb_or_query(u, UTRD_CT_UFS | UTRD_DD_NONE) == NULL);

    /* Reject write query function, write attr opcode, wrong IDN, non-zero idx/sel/dlen, wrong DD. */
    u[5] = 0x81u; /* STD_WR */
    assert(hc_refusal_rpmb_or_query(u, UTRD_CT_UFS | UTRD_DD_NONE) != NULL);
    u[5] = UPIU_QUERY_FUNC_STD_RD;

    u[12] = 0x04u; /* WRITE_ATTR */
    assert(hc_refusal_rpmb_or_query(u, UTRD_CT_UFS | UTRD_DD_NONE) != NULL);
    u[12] = UPIU_QUERY_OP_READ_ATTR;

    u[13] = 0x19u; /* HIGH_TEMP_BOUND not whitelisted */
    assert(hc_refusal_rpmb_or_query(u, UTRD_CT_UFS | UTRD_DD_NONE) != NULL);
    u[13] = UFS_ATTR_IDN_CASE_ROUGH_TEMP;

    u[14] = 1u; /* non-zero index */
    assert(hc_refusal_rpmb_or_query(u, UTRD_CT_UFS | UTRD_DD_NONE) != NULL);
    u[14] = 0u;

    u[15] = 1u; /* non-zero selector */
    assert(hc_refusal_rpmb_or_query(u, UTRD_CT_UFS | UTRD_DD_NONE) != NULL);
    u[15] = 0u;

    u[19] = 4u; /* non-zero dlen */
    assert(hc_refusal_rpmb_or_query(u, UTRD_CT_UFS | UTRD_DD_NONE) != NULL);
    u[19] = 0u;

    assert(hc_refusal_rpmb_or_query(u, UTRD_CT_UFS | UTRD_DD_OUT) != NULL);
}

static void test_decoder(void) {
    int32_t d = 999;
    assert(ufshc_decode_case_temp(0u, &d) == ENODATA);
    assert(ufshc_decode_case_temp(39u, &d) == ERANGE);
    assert(ufshc_decode_case_temp(40u, &d) == 0 && d == -400);
    assert(ufshc_decode_case_temp(80u, &d) == 0 && d == 0);
    assert(ufshc_decode_case_temp(115u, &d) == 0 && d == 350);
    assert(ufshc_decode_case_temp(205u, &d) == 0 && d == 1250);
    assert(ufshc_decode_case_temp(206u, &d) == ERANGE);
    assert(ufshc_decode_case_temp(0x100u, &d) == ERANGE);
}

static void test_read_cache_and_hibern8(void) {
    int32_t deci_c = 0;
    uint64_t at = 0;
    uint32_t raw = 0, flags = 0;

    /* 1. Fresh hardware query succeeds: 0x73 (115) -> 35.0 C. */
    fake_us = 10000000ULL;
    mock_takes = mock_gives = 0;
    mock_attr_val = 0x73u;
    assert(ufshc_read_case_temp(&deci_c, &at, &raw, &flags) == 0);
    assert(deci_c == 350 && raw == 0x73u && at == fake_us && flags == UFSHC_TEMP_FLAG_VALID);
    assert(mock_takes == 1 && mock_gives == 1);

    /* 2. Within 4 s cache window: zero UFS slot take, returns CACHED flag. */
    fake_us += 3000000ULL;
    assert(ufshc_read_case_temp(&deci_c, &at, &raw, &flags) == 0);
    assert(deci_c == 350 && flags == (UFSHC_TEMP_FLAG_VALID | UFSHC_TEMP_FLAG_CACHED) && mock_takes == 1);

    /* 3. After 4 s while UFS is gated in Hibern8: returns cached (< 15 s) with zero wake. */
    fake_us += 5000000ULL; /* age = 8 s */
    ufs_gated = true;
    assert(ufshc_read_case_temp(&deci_c, &at, &raw, &flags) == 0);
    assert(flags == (UFSHC_TEMP_FLAG_VALID | UFSHC_TEMP_FLAG_CACHED) && mock_takes == 1);

    /* 4. Past 15 s while panel off or UFS gated: returns EAGAIN, never wakes UFS. */
    fake_us += 10000000ULL; /* age = 18 s */
    assert(ufshc_read_case_temp(&deci_c, &at, &raw, &flags) == EAGAIN && mock_takes == 1);
    ufs_gated = false; panel_off = true;
    assert(ufshc_read_case_temp(&deci_c, &at, &raw, &flags) == EAGAIN && mock_takes == 1);
    panel_off = false;

    /* 5. Non-blocking slot busy returns EAGAIN without stalling APFS. */
    mock_slots_busy = true;
    assert(ufshc_read_case_temp(&deci_c, &at, &raw, &flags) == EAGAIN && mock_takes == 2 && mock_gives == 1);
    mock_slots_busy = false;

    /* 6. Unsupported raw=0 returns ENODATA and backs off for 60 s without spamming UFS. */
    mock_attr_val = 0u;
    assert(ufshc_read_case_temp(&deci_c, &at, &raw, &flags) == ENODATA && mock_takes == 3 && mock_gives == 2);
    fake_us += 30000000ULL;
    assert(ufshc_read_case_temp(&deci_c, &at, &raw, &flags) == ENODATA && mock_takes == 3);

    /* 7. After 60 s backoff, valid reading recovers and sysctl formats cleanly. */
    fake_us += 31000000ULL;
    mock_attr_val = 0x78u; /* 120 - 80 = +40 C */
    struct sysctl_req req;
    memset(&req, 0, sizeof(req));
    assert(ufs_temp_sysctl(NULL, NULL, 0, &req) == 0);
    assert(strstr(req.text, "valid=1 deci_c=400 raw=0x78") != NULL);
}

int main(void) {
    test_whitelist();
    test_decoder();
    test_read_cache_and_hibern8();
    printf("annibale ufs temp suite: all 3 groups passed\n");
    return 0;
}
"""

with tempfile.TemporaryDirectory(prefix="annibale-ufs-temp-") as directory:
    base = Path(directory)
    fixture, binary = base / "ufs_temp.c", base / "ufs_temp"
    fixture.write_text(FIXTURE)
    subprocess.run([os.environ.get("CC", "clang"), "-std=c11", "-Wall", "-Wextra", "-Werror",
                    "-Wno-unused-function", "-fsanitize=address,undefined",
                    "-I", str(SOURCE), str(fixture), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
