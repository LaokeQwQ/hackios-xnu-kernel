#!/usr/bin/env python3
"""Host ASan+UBSan tests for S23 Phase 0 read-only TrustZone HWKM availability probe."""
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
typedef CC_SHA256_CTX SHA256_CTX;
#define SHA256_DIGEST_LENGTH CC_SHA256_DIGEST_LENGTH
static void SHA256_Init(SHA256_CTX *c) { CC_SHA256_Init(c); }
static void SHA256_Update(SHA256_CTX *c, const void *d, size_t n) { CC_SHA256_Update(c, d, (CC_LONG)n); }
static void SHA256_Final(uint8_t *out, SHA256_CTX *c) { CC_SHA256_Final(out, c); }
#else
#error "Host test expects macOS CommonCrypto SHA256"
#endif

#define ANNIBALE_QTEE_HWKM_HOST_TEST 1

typedef int lck_mtx_t;
static lck_mtx_t qtee_lock;
static int qtee_lock_depth;
static int qtee_lock_acquires;
static int qtee_ready_flag = 1;
static bool qtee_shm_enabled = true;
static int qtee_shm_mode = 1;
static uint64_t mock_uptime_ticks = 1000000ULL;
static uint32_t mock_sleep_calls;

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

static int64_t
qtee_smc64(uint64_t smc_id, uint64_t arginfo, uint64_t a0, uint64_t a1, uint64_t a2, uint64_t a3,
    uint64_t *r1_out, uint64_t *r2_out, uint64_t *r3_out)
{
    assert(qtee_lock_depth == 1);
    /* Strictly read-only invariant: ONLY QCOM_SCM_INFO_IS_CALL_AVAIL is ever issued. */
    assert(smc_id == 0x42000601ULL);
    assert(arginfo == 1ULL);
    assert(a1 == 0ULL && a2 == 0ULL && a3 == 0ULL);
    assert(r2_out == NULL && r3_out == NULL);

    if (smc_log_count < 64u) {
        smc_log[smc_log_count++] = (struct smc_call_rec){ smc_id, arginfo, a0, a1, a2, a3 };
    }

    if (mock_busy_countdown > 0u) {
        mock_busy_countdown--;
        if (r1_out != NULL) *r1_out = 0u;
        return (mock_busy_countdown & 1u) ? 2 : 6;
    }

    if (mock_scenario == 0) {
        /* All 5 calls available. */
        if (r1_out != NULL) *r1_out = 1ULL;
        return 0;
    }
    if (mock_scenario == 1) {
        /* Mixed fail-closed outcomes:
         * - derive: available (sr=0, r1=1)
         * - generate: unavailable (sr=0, r1=0)
         * - prepare: EOPNOTSUPP (sr=-4, r1=1 -> must still decode avail=0!)
         * - import: unexpected r1=2 (sr=0, r1=2 -> fail-closed avail=0!)
         * - shm_delete: transport error (sr=-1, r1=1 -> avail=0!)
         */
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
        /* Exhaust all retries with TZ busy (sr=2) -> fail-closed avail=0, sr=-1. */
        if (r1_out != NULL) *r1_out = 1ULL;
        return 2;
    }
    assert(0);
    return -1;
}
"""

HARNESS_TESTS = r"""
static void
reset_state(int scenario)
{
    memset(&qtee_hwkm_cache, 0, sizeof(qtee_hwkm_cache));
    memset(smc_log, 0, sizeof(smc_log));
    smc_log_count = 0;
    mock_scenario = scenario;
    mock_busy_countdown = 0;
    mock_sleep_calls = 0;
    qtee_lock_acquires = 0;
}

int
main(void)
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
    /* 2 busy retries on derive + 5 successful IS_CALL_AVAIL calls = 7 total SMCs. */
    assert(smc_log_count == 7u);
    assert(smc_log[2].a0 == 0x02001007ULL);
    assert(smc_log[3].a0 == 0x02001008ULL);
    assert(smc_log[4].a0 == 0x02001009ULL);
    assert(smc_log[5].a0 == 0x0200100aULL);
    assert(smc_log[6].a0 == 0x02000c1fULL);
    assert(qtee_lock_depth == 0);

    char out[512];
    size_t len = qtee_hwkm_format_snapshot(&s, out, sizeof(out));
    assert(len > 0u && len < sizeof(out));
    assert(strstr(out, "hwkm_avail=1/1/1/1 shm_del=1") != NULL);
    assert(strstr(out, "derive(a=1 sr=0 r1=0x1)") != NULL);
    assert(strstr(out, "qtee(rdy=1 shm=1 mode=1)") != NULL);
    assert(strstr(out, "pbkdf2(ok=1 iter=100 us=12345)") != NULL);
    /* Ensure zero derived digest hex bytes appear in formatted output. */
    assert(strstr(out, "120fb6cf") == NULL);

    /* Cached second read issues zero additional SMCs and zero PBKDF2 runs. */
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
    len = qtee_hwkm_format_snapshot(&s, out, sizeof(out));
    assert(strstr(out, "hwkm_avail=1/0/0/0 shm_del=0") != NULL);
    assert(strstr(out, "prep(a=0 sr=-4 r1=0x1)") != NULL);

    /* 4. Sustained TZ busy exhausts retries and fails closed without hanging. */
    reset_state(2);
    s = qtee_hwkm_probe_get(10u);
    assert(smc_log_count == 5u * QTEE_HWKM_AVAIL_RETRIES);
    assert(mock_sleep_calls == 5u * QTEE_HWKM_AVAIL_RETRIES);
    assert(s.derive.avail == 0u && s.generate.avail == 0u &&
           s.prepare.avail == 0u && s.import_key.avail == 0u && s.shm_delete.avail == 0u);
    assert(s.derive.sr == -1);

    puts("S23 Phase 0 QTEE HWKM read-only availability probe ASan+UBSan checks passed");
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
