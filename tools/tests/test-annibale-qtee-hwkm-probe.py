#!/usr/bin/env python3
"""Host ASan+UBSan tests for S23 Phase 0A (read-only HWKM availability + PBKDF2)
and Phase 0B (ephemeral on-demand generate -> prepare -> derive repeatability check)."""
import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
INC = ROOT / "xnu/files/bsd/dev/annibale/annibale_qtee_hwkm_probe.inc"

HARNESS_HEAD = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef __APPLE__
#include <CommonCrypto/CommonDigest.h>
#include <CommonCrypto/CommonHMAC.h>
typedef CC_SHA256_CTX SHA256_CTX;
#define SHA256_DIGEST_LENGTH CC_SHA256_DIGEST_LENGTH
static void SHA256_Init(SHA256_CTX *c) { CC_SHA256_Init(c); }
static void SHA256_Update(SHA256_CTX *c, const void *d, size_t n) { CC_SHA256_Update(c, d, (CC_LONG)n); }
static void SHA256_Final(uint8_t *out, SHA256_CTX *c) { CC_SHA256_Final(out, c); }
#else
#error "Host test expects macOS CommonCrypto SHA256"
#endif

#define ANNIBALE_QTEE_HWKM_HOST_TEST 1

typedef uintptr_t vm_offset_t;
#define PAGE_SIZE 16384u

struct qtee_shm {
    uint8_t *va;
    uint64_t pa;
    size_t size;
    uint64_t bridge_handle;
    bool registered;
};

typedef int lck_mtx_t;
static lck_mtx_t qtee_lock;
static int qtee_lock_depth;
static int qtee_lock_acquires;
static int qtee_ready_flag = 1;
static bool qtee_shm_enabled = true;
static int qtee_shm_mode = 1;
static struct qtee_shm qtee_in_shm;
static struct qtee_shm qtee_out_shm;
static uint64_t mock_uptime_ticks = 1000000ULL;
static uint32_t mock_sleep_calls;
static uint32_t mock_dcache_flushes;
static uint32_t mock_shm_alloc_calls;
static uint32_t mock_shm_enable_calls;
static bool mock_shm_fail;
static uint8_t mock_shm_backing[PAGE_SIZE];
static const uint64_t MOCK_SHM_PA = 0x91000000ULL;

/* Mock Phase 0C VFS backing store (asserts all VFS I/O happens strictly outside qtee_lock). */
static bool mock_p0c_file_present;
static uint8_t mock_p0c_file_data[100];
static int mock_p0c_write_err;
static int mock_p0c_read_err;
static int mock_p0c_unlink_err;
static uint32_t mock_p0c_write_calls;
static uint32_t mock_p0c_read_calls;
static uint32_t mock_p0c_unlink_calls;

static void lck_mtx_lock(lck_mtx_t *m) {
    assert(m == &qtee_lock && qtee_lock_depth == 0);
    qtee_lock_depth++;
    qtee_lock_acquires++;
}
static void lck_mtx_unlock(lck_mtx_t *m) {
    assert(m == &qtee_lock && qtee_lock_depth == 1);
    qtee_lock_depth--;
}
static void IOSleep(unsigned int ms) {
    (void)ms;
    mock_sleep_calls++;
}
static void FlushPoC_DcacheRegion(vm_offset_t va, size_t length) {
    assert(va >= (vm_offset_t)mock_shm_backing);
    assert(va + length <= (vm_offset_t)(mock_shm_backing + sizeof(mock_shm_backing)));
    mock_dcache_flushes++;
}
static void read_random(void *buf, unsigned int len) {
    uint8_t *p = (uint8_t *)buf;
    for (unsigned int i = 0; i < len; i++) {
        p[i] = (uint8_t)(0xa5u ^ (i * 19u + 7u));
    }
}
static int qtee_hwkm_p0c_write_blob(const uint8_t blob[100]) {
    assert(qtee_lock_depth == 0);
    mock_p0c_write_calls++;
    if (mock_p0c_write_err != 0) {
        return mock_p0c_write_err;
    }
    memcpy(mock_p0c_file_data, blob, 100u);
    mock_p0c_file_present = true;
    return 0;
}
static int qtee_hwkm_p0c_read_blob(uint8_t blob_out[100]) {
    assert(qtee_lock_depth == 0);
    mock_p0c_read_calls++;
    if (mock_p0c_read_err != 0) {
        return mock_p0c_read_err;
    }
    if (!mock_p0c_file_present) {
        return ENOENT;
    }
    memcpy(blob_out, mock_p0c_file_data, 100u);
    return 0;
}
static int qtee_hwkm_p0c_unlink_blob(void) {
    assert(qtee_lock_depth == 0);
    mock_p0c_unlink_calls++;
    if (mock_p0c_unlink_err != 0) {
        return mock_p0c_unlink_err;
    }
    memset(mock_p0c_file_data, 0, sizeof(mock_p0c_file_data));
    mock_p0c_file_present = false;
    return 0;
}
static void qtee_shm_enable(void) {
    assert(qtee_lock_depth == 1);
    mock_shm_enable_calls++;
    qtee_shm_enabled = true;
    qtee_shm_mode = 1;
}
static int qtee_shm_alloc(struct qtee_shm *shm, size_t size) {
    assert(qtee_lock_depth == 1);
    mock_shm_alloc_calls++;
    memset(shm, 0, sizeof(*shm));
    if (mock_shm_fail) {
        return ENOMEM;
    }
    assert(size <= sizeof(mock_shm_backing));
    memset(mock_shm_backing, 0xdd, sizeof(mock_shm_backing));
    shm->va = mock_shm_backing;
    shm->pa = MOCK_SHM_PA;
    shm->size = PAGE_SIZE;
    shm->bridge_handle = 0x55aa1234ULL;
    shm->registered = qtee_shm_enabled;
    return 0;
}
static void clock_get_uptime(uint64_t *out) {
    /* Verify PBKDF2 runs outside qtee_lock. */
    assert(qtee_lock_depth == 0);
    mock_uptime_ticks += 12345000ULL; /* +12.345 ms in 1 ns ticks */
    *out = mock_uptime_ticks;
}
static void absolutetime_to_nanoseconds(uint64_t abstime, uint64_t *out) {
    *out = abstime;
}

struct smc_call_rec {
    uint64_t smc_id;
    uint64_t arginfo;
    uint64_t a0;
    uint64_t a1;
    uint64_t a2;
    uint64_t a3;
};

static struct smc_call_rec smc_log[64];
static uint32_t smc_log_count;
static int mock_scenario;
static uint32_t mock_busy_countdown;
static uint32_t mock_prep_seq;
static uint32_t mock_drv_seq;
static int mock_fail_mode;
/* Known synthetic secrets returned by mock TZ (checked never to leak into formatted text). */
static uint8_t mock_raw_lt[100];
static uint8_t mock_raw_sw[32];

static uint8_t *pa_to_mock_va(uint64_t pa, size_t len) {
    assert(pa >= MOCK_SHM_PA);
    uint64_t off = pa - MOCK_SHM_PA;
    assert(off + len <= sizeof(mock_shm_backing));
    return mock_shm_backing + off;
}

static int64_t
qtee_smc64(uint64_t smc_id, uint64_t arginfo, uint64_t a0, uint64_t a1, uint64_t a2, uint64_t a3,
    uint64_t *r1_out, uint64_t *r2_out, uint64_t *r3_out)
{
    assert(qtee_lock_depth == 1);
    assert(r2_out == NULL && r3_out == NULL);

    if (smc_log_count < 64u) {
        smc_log[smc_log_count++] = (struct smc_call_rec){ smc_id, arginfo, a0, a1, a2, a3 };
    }

    if (mock_busy_countdown > 0u) {
        mock_busy_countdown--;
        if (r1_out != NULL) *r1_out = 0u;
        return (mock_busy_countdown & 1u) ? 2 : 6;
    }

    /* Phase 0A: IS_CALL_AVAIL */
    if (smc_id == 0x42000601ULL) {
        assert(arginfo == 1ULL);
        assert(a1 == 0ULL && a2 == 0ULL && a3 == 0ULL);
        if (mock_scenario == 0) {
            if (r1_out != NULL) *r1_out = 1ULL;
            return 0;
        }
        if (mock_scenario == 1) {
            switch (a0) {
            case 0x02001007ULL: *r1_out = 1ULL; return 0;
            case 0x02001008ULL: *r1_out = 0ULL; return 0;
            case 0x02001009ULL: *r1_out = 1ULL; return -4;
            case 0x0200100aULL: *r1_out = 2ULL; return 0;
            case 0x02000c1fULL: *r1_out = 1ULL; return -1;
            default: assert(0 && "unexpected fn_id");
            }
        }
        if (mock_scenario == 2) {
            if (r1_out != NULL) *r1_out = 1ULL;
            return 2;
        }
        assert(0);
    }

    /* Phase 0B: HWKM generate / prepare / derive */
    if (smc_id == 0x42001008ULL) {
        assert(arginfo == 0x22ULL && a1 == 100u && a2 == 0u && a3 == 0u);
        if (r1_out != NULL) *r1_out = 0u;
        if (mock_fail_mode == 1) return -4;
        uint8_t *dst = pa_to_mock_va(a0, 100u);
        if (mock_fail_mode == 2) {
            memset(dst, 0, 100u);
            return 0;
        }
        memcpy(dst, mock_raw_lt, 100u);
        return 0;
    }
    if (smc_id == 0x42001009ULL) {
        assert(arginfo == 0x214ULL && a1 == 100u && a3 == 100u);
        assert(a0 != a2);
        mock_prep_seq++;
        if (r1_out != NULL) *r1_out = 0u;
        if ((mock_fail_mode == 3 && mock_prep_seq == 1u) ||
            (mock_fail_mode == 7 && mock_prep_seq == 2u)) {
            return -2;
        }
        const uint8_t *src = pa_to_mock_va(a0, 100u);
        uint8_t *dst = pa_to_mock_va(a2, 100u);
        assert(memcmp(src, mock_raw_lt, 100u) == 0);
        if ((mock_fail_mode == 4 && mock_prep_seq == 1u) ||
            (mock_fail_mode == 8 && mock_prep_seq == 2u)) {
            memset(dst, 0, 100u);
            return 0;
        }
        /* Re-wrap with per-call nonce byte at [0] so eph1 != eph2 while preserving key material. */
        uint8_t nonce = (uint8_t)(0x40u + mock_prep_seq);
        dst[0] = nonce;
        for (size_t i = 1u; i < 100u; i++) {
            dst[i] = (uint8_t)(src[i] ^ nonce);
        }
        return 0;
    }
    if (smc_id == 0x42001007ULL) {
        assert(arginfo == 0x224ULL && a1 == 100u && a3 == 32u);
        assert(a0 != a2);
        mock_drv_seq++;
        if (r1_out != NULL) *r1_out = 0u;
        if ((mock_fail_mode == 5 && mock_drv_seq == 1u) ||
            (mock_fail_mode == 9 && mock_drv_seq == 2u)) {
            return -1;
        }
        const uint8_t *eph = pa_to_mock_va(a0, 100u);
        uint8_t *dst = pa_to_mock_va(a2, 32u);
        uint8_t nonce = eph[0];
        for (size_t i = 1u; i < 100u; i++) {
            assert((uint8_t)(eph[i] ^ nonce) == mock_raw_lt[i]);
        }
        if ((mock_fail_mode == 6 && mock_drv_seq == 1u) ||
            (mock_fail_mode == 10 && mock_drv_seq == 2u)) {
            memset(dst, 0, 32u);
            return 0;
        }
        memcpy(dst, mock_raw_sw, 32u);
        if (mock_fail_mode == 11 && mock_drv_seq == 2u) {
            dst[17] ^= 0x01u; /* repeatability mismatch */
        }
        return 0;
    }

    assert(0 && "unexpected smc_id");
    return -1;
}
"""

HARNESS_TESTS = r"""
static void
reset_state(int scenario)
{
    memset(&qtee_hwkm_cache, 0, sizeof(qtee_hwkm_cache));
    memset(&qtee_hwkm_shm, 0, sizeof(qtee_hwkm_shm));
    memset(&qtee_hwkm_st_cache, 0, sizeof(qtee_hwkm_st_cache));
    memset(smc_log, 0, sizeof(smc_log));
    memset(mock_shm_backing, 0, sizeof(mock_shm_backing));
    smc_log_count = 0;
    mock_scenario = scenario;
    mock_busy_countdown = 0;
    mock_sleep_calls = 0;
    mock_dcache_flushes = 0;
    mock_shm_alloc_calls = 0;
    mock_shm_enable_calls = 0;
    mock_shm_fail = false;
    mock_prep_seq = 0;
    mock_drv_seq = 0;
    mock_fail_mode = 0;
    mock_p0c_file_present = false;
    memset(mock_p0c_file_data, 0, sizeof(mock_p0c_file_data));
    mock_p0c_write_err = 0;
    mock_p0c_read_err = 0;
    mock_p0c_unlink_err = 0;
    mock_p0c_write_calls = 0;
    mock_p0c_read_calls = 0;
    mock_p0c_unlink_calls = 0;
    qtee_lock_acquires = 0;
    qtee_shm_enabled = true;
    qtee_shm_mode = 1;
    for (size_t i = 0; i < sizeof(mock_raw_lt); i++) {
        mock_raw_lt[i] = (uint8_t)(0x31u + i);
    }
    for (size_t i = 0; i < sizeof(mock_raw_sw); i++) {
        mock_raw_sw[i] = (uint8_t)(0xc0u + i);
    }
}

static void
assert_shm_scratch_zeroed(void)
{
    for (size_t i = 0; i < QTEE_HWKM_SHM_SCRATCH_LEN; i++) {
        assert(mock_shm_backing[i] == 0u);
    }
}

static void
compute_expected_tag_hex(const uint8_t *salt, size_t salt_len,
    const char *domain, const uint8_t *data, size_t data_len, char out[33])
{
    uint8_t msg[128];
    size_t dlen = strlen(domain);
    assert(dlen + data_len <= sizeof(msg));
    memcpy(msg, domain, dlen);
    memcpy(msg + dlen, data, data_len);
    uint8_t mac[32];
    CCHmac(kCCHmacAlgSHA256, salt, salt_len, msg, dlen + data_len, mac);
    qtee_hwkm_format_hex(mac, 16u, out);
}

static void
test_phase0a(void)
{
    /* 1. Verify PBKDF2-HMAC-SHA256 against RFC 7914 / NIST vectors (c=1 and c=2). */
    assert(qtee_hwkm_pbkdf2_selftest() == 1u);
    {
        static const uint8_t expected_c2[SHA256_DIGEST_LENGTH] = {
            0xae, 0x4d, 0x0c, 0x95, 0xaf, 0x6b, 0x46, 0xd3,
            0x2d, 0x0a, 0xdf, 0xf9, 0x28, 0xf0, 0x6d, 0xd0,
            0x2a, 0x30, 0x3f, 0x8e, 0xf3, 0xc2, 0x51, 0xdf,
            0xd6, 0xe2, 0xd8, 0x5a, 0x95, 0x47, 0x4c, 0x43,
        };
        uint8_t dk[SHA256_DIGEST_LENGTH];
        qtee_hwkm_pbkdf2_sha256_32((const uint8_t *)"password", 8, (const uint8_t *)"salt", 4, 2u, dk);
        assert(memcmp(dk, expected_c2, sizeof(dk)) == 0);
        qtee_hwkm_zero(dk, sizeof(dk));
        for (size_t i = 0; i < sizeof(dk); i++) {
            assert(dk[i] == 0u);
        }
    }

    /* 2. All 5 calls available + busy retry recovery + caching (second read issues 0 SMCs). */
    reset_state(0);
    mock_busy_countdown = 2u;
    struct qtee_hwkm_probe_snapshot s = qtee_hwkm_probe_get(100u);
    assert(s.valid);
    assert(s.derive.avail == 1u && s.generate.avail == 1u &&
           s.prepare.avail == 1u && s.import_key.avail == 1u && s.shm_delete.avail == 1u);
    assert(s.pbkdf2_vec_ok == 1u && s.pbkdf2_iters == 100u && s.pbkdf2_us == 12345ULL);
    assert(mock_sleep_calls == 2u);
    assert(smc_log_count == 7u);
    assert(mock_shm_alloc_calls == 0u);
    assert(qtee_lock_depth == 0);

    char out[512];
    size_t len = qtee_hwkm_format_snapshot(&s, out, sizeof(out));
    assert(len > 0u && len < sizeof(out));
    assert(strstr(out, "hwkm_avail=1/1/1/1 shm_del=1") != NULL);
    assert(strstr(out, "derive(a=1 sr=0 r1=0x1)") != NULL);
    assert(strstr(out, "qtee(rdy=1 shm=1 mode=1)") != NULL);
    assert(strstr(out, "pbkdf2(ok=1 iter=100 us=12345)") != NULL);
    assert(strstr(out, "120fb6cf") == NULL);

    uint32_t before_smc = smc_log_count;
    uint64_t before_ticks = mock_uptime_ticks;
    struct qtee_hwkm_probe_snapshot s2 = qtee_hwkm_probe_get(100u);
    assert(smc_log_count == before_smc);
    assert(mock_uptime_ticks == before_ticks);
    assert(memcmp(&s, &s2, sizeof(s)) == 0);

    /* 3. Mixed fail-closed outcomes (r1=0, sr=-4, r1=2, sr=-1). */
    reset_state(1);
    s = qtee_hwkm_probe_get(10u);
    assert(smc_log_count == 5u);
    assert(s.derive.avail == 1u && s.derive.sr == 0 && s.derive.r1 == 1ULL);
    assert(s.generate.avail == 0u && s.generate.sr == 0 && s.generate.r1 == 0ULL);
    assert(s.prepare.avail == 0u && s.prepare.sr == -4 && s.prepare.r1 == 1ULL);
    assert(s.import_key.avail == 0u && s.import_key.sr == 0 && s.import_key.r1 == 2ULL);
    assert(s.shm_delete.avail == 0u && s.shm_delete.sr == -1 && s.shm_delete.r1 == 1ULL);

    /* 4. Sustained TZ busy exhausts retries and fails closed without hanging. */
    reset_state(2);
    s = qtee_hwkm_probe_get(10u);
    assert(smc_log_count == 5u * QTEE_HWKM_AVAIL_RETRIES);
    assert(mock_sleep_calls == 5u * QTEE_HWKM_AVAIL_RETRIES);
    assert(s.derive.avail == 0u && s.generate.avail == 0u &&
           s.prepare.avail == 0u && s.import_key.avail == 0u && s.shm_delete.avail == 0u);
    assert(s.derive.sr == -1);
}

static void
test_phase0b(void)
{
    char out[512];
    enum qtee_hwkm_st_cmd parsed_cmd = QTEE_HWKM_CMD_RUN;
    uint8_t parsed_salt[QTEE_HWKM_MAX_SALT_BYTES];
    size_t parsed_len = 0u;

    /* 1. Idle read before any run issues 0 SMCs and 0 ShmBridge allocs. */
    reset_state(0);
    struct qtee_hwkm_selftest_snapshot st = qtee_hwkm_selftest_get();
    assert(st.state == QTEE_HWKM_ST_IDLE && st.runs == 0u);
    assert(smc_log_count == 0u && mock_shm_alloc_calls == 0u);
    qtee_hwkm_format_selftest(&st, out, sizeof(out));
    assert(strcmp(out, "state=idle runs=0") == 0);

    /* 2. Command parser accepts valid forms and rejects malformed inputs cleanly. */
    assert(qtee_hwkm_parse_selftest_cmd("run", &parsed_cmd, parsed_salt, &parsed_len) == 0);
    assert(parsed_cmd == QTEE_HWKM_CMD_RUN && parsed_len == 0u);
    assert(qtee_hwkm_parse_selftest_cmd("run\n", &parsed_cmd, parsed_salt, &parsed_len) == 0);
    assert(parsed_cmd == QTEE_HWKM_CMD_RUN && parsed_len == 0u);
    assert(qtee_hwkm_parse_selftest_cmd("reset  ", &parsed_cmd, parsed_salt, &parsed_len) == 0);
    assert(parsed_cmd == QTEE_HWKM_CMD_RESET && parsed_len == 0u);
    assert(qtee_hwkm_parse_selftest_cmd("persist_clean", &parsed_cmd, parsed_salt, &parsed_len) == 0);
    assert(parsed_cmd == QTEE_HWKM_CMD_PERSIST_CLEAN && parsed_len == 0u);
    assert(qtee_hwkm_parse_selftest_cmd("run:01aBff", &parsed_cmd, parsed_salt, &parsed_len) == 0);
    assert(parsed_cmd == QTEE_HWKM_CMD_RUN && parsed_len == 3u &&
           parsed_salt[0] == 0x01u && parsed_salt[1] == 0xabu && parsed_salt[2] == 0xffu);
    assert(qtee_hwkm_parse_selftest_cmd("persist_init:deadbeef", &parsed_cmd, parsed_salt, &parsed_len) == 0);
    assert(parsed_cmd == QTEE_HWKM_CMD_PERSIST_INIT && parsed_len == 4u);
    assert(qtee_hwkm_parse_selftest_cmd("persist_check:deadbeef", &parsed_cmd, parsed_salt, &parsed_len) == 0);
    assert(parsed_cmd == QTEE_HWKM_CMD_PERSIST_CHECK && parsed_len == 4u);
    /* Reject persist_init / persist_check without an explicit batch hex salt. */
    assert(qtee_hwkm_parse_selftest_cmd("persist_init", &parsed_cmd, parsed_salt, &parsed_len) == EINVAL);
    assert(qtee_hwkm_parse_selftest_cmd("persist_init:", &parsed_cmd, parsed_salt, &parsed_len) == EINVAL);
    assert(qtee_hwkm_parse_selftest_cmd("persist_check", &parsed_cmd, parsed_salt, &parsed_len) == EINVAL);
    assert(qtee_hwkm_parse_selftest_cmd("persist_check:", &parsed_cmd, parsed_salt, &parsed_len) == EINVAL);
    assert(qtee_hwkm_parse_selftest_cmd("", &parsed_cmd, parsed_salt, &parsed_len) == EINVAL);
    assert(qtee_hwkm_parse_selftest_cmd("bogus", &parsed_cmd, parsed_salt, &parsed_len) == EINVAL);
    assert(qtee_hwkm_parse_selftest_cmd("run:", &parsed_cmd, parsed_salt, &parsed_len) == EINVAL);
    assert(qtee_hwkm_parse_selftest_cmd("run:abc", &parsed_cmd, parsed_salt, &parsed_len) == EINVAL);
    assert(qtee_hwkm_parse_selftest_cmd("run:zz", &parsed_cmd, parsed_salt, &parsed_len) == EINVAL);
    /* 33 bytes (66 hex chars) exceeds QTEE_HWKM_MAX_SALT_BYTES (32). */
    assert(qtee_hwkm_parse_selftest_cmd(
        "run:00112233445566778899aabbccddeeff00112233445566778899aabbccddeeff00",
        &parsed_cmd, parsed_salt, &parsed_len) == EINVAL);
    assert(smc_log_count == 0u && mock_shm_alloc_calls == 0u);

    /* 3. Full ephemeral generate -> prepare -> derive x2 with caller salt + busy retries. */
    reset_state(0);
    qtee_shm_enabled = false;
    qtee_shm_mode = 0; /* also verify lazy qtee_shm_enable() when invoked before qtee_init */
    mock_busy_countdown = 2u;
    const uint8_t custom_salt[4] = { 0xde, 0xad, 0xbe, 0xef };
    st = qtee_hwkm_selftest_run(custom_salt, sizeof(custom_salt));
    assert(qtee_lock_depth == 0);
    assert(st.state == QTEE_HWKM_ST_PASS && st.runs == 1u && st.shm_reg == 1u);
    assert(st.gen.ran == 1u && st.gen.sr == 0 && st.gen.nz == 1u);
    assert(st.prep1.ran == 1u && st.prep1.sr == 0 && st.prep1.nz == 1u);
    assert(st.drv1.ran == 1u && st.drv1.sr == 0 && st.drv1.nz == 1u);
    assert(st.prep2.ran == 1u && st.prep2.sr == 0 && st.prep2.nz == 1u);
    assert(st.drv2.ran == 1u && st.drv2.sr == 0 && st.drv2.nz == 1u);
    assert(st.sw_eq == 1u && st.eph_eq == 0u && st.salt_custom == 1u);
    assert(mock_shm_enable_calls == 1u && mock_shm_alloc_calls == 1u);
    assert(mock_sleep_calls == 2u);
    assert(mock_dcache_flushes >= 11u);
    /* 2 busy retries + 5 HWKM SMCs (gen, prep1, drv1, prep2, drv2) = 7 SMCs */
    assert(smc_log_count == 7u);
    assert(smc_log[2].smc_id == 0x42001008ULL && smc_log[2].arginfo == 0x22ULL);
    assert(smc_log[3].smc_id == 0x42001009ULL && smc_log[3].arginfo == 0x214ULL);
    assert(smc_log[4].smc_id == 0x42001007ULL && smc_log[4].arginfo == 0x224ULL);
    assert(smc_log[5].smc_id == 0x42001009ULL && smc_log[5].arginfo == 0x214ULL);
    assert(smc_log[6].smc_id == 0x42001007ULL && smc_log[6].arginfo == 0x224ULL);
    assert_shm_scratch_zeroed();

    size_t n = qtee_hwkm_format_selftest(&st, out, sizeof(out));
    assert(n > 0u && n < sizeof(out));
    char exp_sw_tag[33], exp_lt_tag[33];
    compute_expected_tag_hex(custom_salt, sizeof(custom_salt), "s23-hwkm-p0b-sw", mock_raw_sw, 32u, exp_sw_tag);
    compute_expected_tag_hex(custom_salt, sizeof(custom_salt), "s23-hwkm-p0b-lt", mock_raw_lt, 100u, exp_lt_tag);
    assert(strstr(out, "state=pass mode=run runs=1 vfs_err=0 shm_reg=1 key_sz=100 sec_sz=32") != NULL);
    assert(strstr(out, "sw_eq=1 eph_eq=0 salt=caller") != NULL);
    assert(strstr(out, exp_sw_tag) != NULL);
    assert(strstr(out, exp_lt_tag) != NULL);
    /* Verify zero raw key/secret hex bytes ever appear in formatted output. */
    assert(strstr(out, "c0c1c2c3") == NULL);
    assert(strstr(out, "31323334") == NULL);

    /* 4. Second run with random salt reuses the single ShmBridge page and produces rand tag. */
    st = qtee_hwkm_selftest_run(NULL, 0u);
    assert(st.state == QTEE_HWKM_ST_PASS && st.runs == 2u && st.salt_custom == 0u);
    assert(mock_shm_alloc_calls == 1u);
    assert_shm_scratch_zeroed();
    qtee_hwkm_format_selftest(&st, out, sizeof(out));
    assert(strstr(out, "salt=rand") != NULL);
    assert(strstr(out, exp_sw_tag) == NULL);

    /* 5. Reset returns to idle and leaves scratch zeroed. */
    st = qtee_hwkm_selftest_reset();
    assert(st.state == QTEE_HWKM_ST_IDLE && st.runs == 0u);
    assert_shm_scratch_zeroed();

    /* 6. ShmBridge allocation failure fails closed with fail_step=shm. */
    reset_state(0);
    mock_shm_fail = true;
    st = qtee_hwkm_selftest_run(NULL, 0u);
    assert(st.state == QTEE_HWKM_ST_FAIL && strcmp(st.fail_step, "shm") == 0);
    assert(smc_log_count == 0u);
    qtee_hwkm_format_selftest(&st, out, sizeof(out));
    assert(strstr(out, "state=fail fail_step=shm") != NULL);
    assert(strstr(out, "sw_tag=none lt_tag=none") != NULL);

    /* 7. Every HWKM step error, all-zero output, and sw1!=sw2 fails closed & wipes scratch. */
    static const struct { int mode; const char *step; } cases[] = {
        { 1, "gen" },   { 2, "gen" },
        { 3, "prep1" }, { 4, "prep1" },
        { 5, "drv1" },  { 6, "drv1" },
        { 7, "prep2" }, { 8, "prep2" },
        { 9, "drv2" },  { 10, "drv2" },
        { 11, "eq" },
    };
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        reset_state(0);
        mock_fail_mode = cases[i].mode;
        st = qtee_hwkm_selftest_run(custom_salt, sizeof(custom_salt));
        assert(qtee_lock_depth == 0);
        assert(st.state == QTEE_HWKM_ST_FAIL);
        assert(strcmp(st.fail_step, cases[i].step) == 0);
        assert_shm_scratch_zeroed();
        qtee_hwkm_format_selftest(&st, out, sizeof(out));
        assert(strstr(out, "sw_tag=none lt_tag=none") != NULL);
        assert(strstr(out, "c0c1c2c3") == NULL);
        assert(strstr(out, "31323334") == NULL);
    }
}

static void
test_phase0c_cross_reboot(void)
{
    char out1[512], out2[512];
    const uint8_t batch_salt[8] = { 0x10, 0x22, 0x34, 0x46, 0x58, 0x6a, 0x7c, 0x8e };

    /* 0. Blob must live in /private/var/db (persists across iOS reboots, unlike /private/var/tmp). */
    assert(strcmp(QTEE_HWKM_P0C_DIR_PATH, "/private/var/db") == 0);
    assert(strcmp(QTEE_HWKM_P0C_BLOB_PATH, "/private/var/db/.annibale-s23-hwkm-p0c.bin") == 0);

    /* 1. Boot 1: persist_init generates lt_key, verifies prepare->derive x2, writes 100 B blob off-lock. */
    reset_state(0);
    struct qtee_hwkm_selftest_snapshot s1 = qtee_hwkm_selftest_exec(
        QTEE_HWKM_CMD_PERSIST_INIT, batch_salt, sizeof(batch_salt));
    assert(qtee_lock_depth == 0);
    assert(s1.state == QTEE_HWKM_ST_PASS && s1.mode == QTEE_HWKM_CMD_PERSIST_INIT);
    assert(s1.gen.ran == 1u && s1.sw_eq == 1u && s1.vfs_err == 0);
    assert(mock_p0c_write_calls == 1u && mock_p0c_file_present);
    assert(memcmp(mock_p0c_file_data, mock_raw_lt, 100u) == 0);
    assert_shm_scratch_zeroed();
    qtee_hwkm_format_selftest(&s1, out1, sizeof(out1));
    assert(strstr(out1, "state=pass mode=p0c_init") != NULL);
    assert(strstr(out1, "c0c1c2c3") == NULL && strstr(out1, "31323334") == NULL);

    /* 2. Simulate full reboot: wipe all kernel RAM state while preserving the 100 B file. */
    memset(&qtee_hwkm_cache, 0, sizeof(qtee_hwkm_cache));
    memset(&qtee_hwkm_shm, 0, sizeof(qtee_hwkm_shm));
    memset(&qtee_hwkm_st_cache, 0, sizeof(qtee_hwkm_st_cache));
    memset(smc_log, 0, sizeof(smc_log));
    smc_log_count = 0;
    mock_prep_seq = 100u; /* simulate different per-boot ephemeral wrapping key */
    mock_drv_seq = 0;

    /* Boot 2: persist_check reads blob off-lock, skips generate, derives identical salted tags. */
    struct qtee_hwkm_selftest_snapshot s2 = qtee_hwkm_selftest_exec(
        QTEE_HWKM_CMD_PERSIST_CHECK, batch_salt, sizeof(batch_salt));
    assert(qtee_lock_depth == 0);
    assert(s2.state == QTEE_HWKM_ST_PASS && s2.mode == QTEE_HWKM_CMD_PERSIST_CHECK);
    assert(s2.gen.ran == 0u && s2.prep1.ran == 1u && s2.drv1.ran == 1u && s2.sw_eq == 1u);
    assert(smc_log_count == 4u); /* prep1, drv1, prep2, drv2 (zero generate SMCs) */
    assert(mock_p0c_read_calls == 1u);
    assert(memcmp(s1.sw_tag, s2.sw_tag, QTEE_HWKM_TAG_BYTES) == 0);
    assert(memcmp(s1.lt_tag, s2.lt_tag, QTEE_HWKM_TAG_BYTES) == 0);
    assert_shm_scratch_zeroed();
    qtee_hwkm_format_selftest(&s2, out2, sizeof(out2));
    assert(strstr(out2, "state=pass mode=p0c_check") != NULL);

    /* 3. persist_clean deletes file off-lock, resets cache, and is idempotent on ENOENT. */
    int cerr = -1;
    struct qtee_hwkm_selftest_snapshot s3 = qtee_hwkm_selftest_persist_clean(&cerr);
    assert(cerr == 0 && !mock_p0c_file_present && s3.state == QTEE_HWKM_ST_IDLE && s3.runs == 0u);
    assert(mock_p0c_unlink_calls == 1u);
    s3 = qtee_hwkm_selftest_persist_clean(&cerr);
    assert(cerr == 0 && s3.state == QTEE_HWKM_ST_IDLE);

    /* 4. persist_check with missing blob fails closed (vfs_rd, 0 SMCs). */
    smc_log_count = 0;
    s2 = qtee_hwkm_selftest_exec(QTEE_HWKM_CMD_PERSIST_CHECK, batch_salt, sizeof(batch_salt));
    assert(s2.state == QTEE_HWKM_ST_FAIL && strcmp(s2.fail_step, "vfs_rd") == 0 && s2.vfs_err == ENOENT);
    assert(smc_log_count == 0u);

    /* 5. persist_init with VFS write error fails closed (vfs_wr, clears tags, wipes ShmBridge). */
    reset_state(0);
    mock_p0c_write_err = EROFS;
    s1 = qtee_hwkm_selftest_exec(QTEE_HWKM_CMD_PERSIST_INIT, batch_salt, sizeof(batch_salt));
    assert(s1.state == QTEE_HWKM_ST_FAIL && strcmp(s1.fail_step, "vfs_wr") == 0 && s1.vfs_err == EROFS);
    assert_shm_scratch_zeroed();
    qtee_hwkm_format_selftest(&s1, out1, sizeof(out1));
    assert(strstr(out1, "sw_tag=none lt_tag=none") != NULL);
}

static void
test_stage3_kernel_api(void)
{
    uint8_t lt[QTEE_HWKM_KEY_SIZE];
    uint8_t sw1[QTEE_HWKM_SECRET_SIZE];
    uint8_t sw2[QTEE_HWKM_SECRET_SIZE];
    uint8_t zeros[QTEE_HWKM_KEY_SIZE];
    size_t lt_len = 0;

    memset(zeros, 0, sizeof(zeros));
    reset_state(0);

    /* Generate + repeatable prepare_and_derive across different ephemeral wrappers. */
    assert(annibale_qtee_hwkm_generate(lt, &lt_len) == 0);
    assert(lt_len == QTEE_HWKM_KEY_SIZE);
    assert(qtee_hwkm_is_nonzero(lt, lt_len) == 1u);
    assert(qtee_lock_depth == 0);
    assert_shm_scratch_zeroed();

    assert(annibale_qtee_hwkm_prepare_and_derive(lt, lt_len, sw1) == 0);
    mock_prep_seq = 77u;
    assert(annibale_qtee_hwkm_prepare_and_derive(lt, lt_len, sw2) == 0);
    assert(memcmp(sw1, sw2, sizeof(sw1)) == 0);
    assert(qtee_hwkm_is_nonzero(sw1, sizeof(sw1)) == 1u);
    assert(qtee_lock_depth == 0);
    assert_shm_scratch_zeroed();

    /* Invalid inputs fail closed and zero output. */
    memset(sw1, 0xaa, sizeof(sw1));
    assert(annibale_qtee_hwkm_prepare_and_derive(zeros, QTEE_HWKM_KEY_SIZE, sw1) == EINVAL);
    assert(memcmp(sw1, zeros, sizeof(sw1)) == 0);
    assert(annibale_qtee_hwkm_prepare_and_derive(lt, 99u, sw1) == EINVAL);
    assert(annibale_qtee_hwkm_generate(NULL, &lt_len) == EINVAL);

    /* SMC failures return EIO, zero output & ShmBridge, and release qtee_lock. */
    reset_state(0);
    mock_fail_mode = 1; /* generate */
    memset(lt, 0xbb, sizeof(lt));
    assert(annibale_qtee_hwkm_generate(lt, &lt_len) == EIO);
    assert(lt_len == 0u && memcmp(lt, zeros, sizeof(lt)) == 0);
    assert(qtee_lock_depth == 0);
    assert_shm_scratch_zeroed();

    reset_state(0);
    assert(annibale_qtee_hwkm_generate(lt, &lt_len) == 0);
    mock_fail_mode = 5; /* derive */
    memset(sw1, 0xcc, sizeof(sw1));
    assert(annibale_qtee_hwkm_prepare_and_derive(lt, lt_len, sw1) == EIO);
    assert(memcmp(sw1, zeros, sizeof(sw1)) == 0);
    assert(qtee_lock_depth == 0);
    assert_shm_scratch_zeroed();
}

int
main(void)
{
    test_phase0a();
    test_phase0b();
    test_phase0c_cross_reboot();
    test_stage3_kernel_api();
    puts("S23 Phase 0A+0B+0C + Stage 3 HWKM API ASan+UBSan checks passed");
    return 0;
}
"""


def main() -> None:
    inc_src = INC.read_text()
    with tempfile.TemporaryDirectory() as tmp:
        src = Path(tmp) / "test_qtee_hwkm_probe.c"
        exe = src.with_suffix("")
        src.write_text(HARNESS_HEAD + "\n" + inc_src + "\n" + HARNESS_TESTS)
        subprocess.run([
            os.environ.get("CC", "cc"),
            "-std=c11", "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
            "-Wall", "-Wextra", "-Werror",
            str(src), "-o", str(exe),
        ], check=True)
        subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    main()
