/*
 * annibale_qtee_hwkm_probe.inc - S23 Phase 0 strictly read-only TrustZone HWKM
 * availability probe and ARM CE PBKDF2-HMAC-SHA256 benchmark.
 *
 * Included by annibale_qtee.c (or standalone in host tests with
 * ANNIBALE_QTEE_HWKM_HOST_TEST defined).
 *
 * Strict safety invariants:
 * - Zero key generation, import, wrapping, or derivation SMC calls.
 * - Zero ShmBridge allocations, registrations, or deletions.
 * - Zero RPMB, UFS, APFS, NVRAM, or ICE hardware key-slot writes.
 * - Zero automatic boot execution; runs once on-demand when
 *   kern.annibale.qtee_hwkm_probe is read and caches the snapshot.
 * - Zero derived key/digest bytes logged or emitted; stack buffers wiped.
 */

#ifndef _ANNIBALE_QTEE_HWKM_PROBE_INC_
#define _ANNIBALE_QTEE_HWKM_PROBE_INC_

/* QCOM_SCM_SVC_INFO (0x06), QCOM_SCM_INFO_IS_CALL_AVAIL (0x01), ARM_SMCCC_OWNER_SIP (0x02) */
#define QTEE_SMC_IS_CALL_AVAIL          0x42000601ULL
#define QTEE_SMC_IS_CALL_AVAIL_ARGINFO  1ULL /* QCOM_SCM_ARGS(1, QCOM_SCM_VAL) */

/* 32-bit QCOM SCM function IDs passed in a0 to QCOM_SCM_INFO_IS_CALL_AVAIL */
#define QTEE_FN_ES_DERIVE_SW_SECRET     0x02001007ULL /* SMC64 0x42001007, arginfo 0x224 */
#define QTEE_FN_ES_GENERATE_ICE_KEY     0x02001008ULL /* SMC64 0x42001008, arginfo 0x22  */
#define QTEE_FN_ES_PREPARE_ICE_KEY      0x02001009ULL /* SMC64 0x42001009, arginfo 0x214 */
#define QTEE_FN_ES_IMPORT_ICE_KEY       0x0200100aULL /* SMC64 0x4200100a, arginfo 0x214 */
#define QTEE_FN_MP_SHM_BRIDGE_DELETE    0x02000c1fULL /* SMC64 0x42000c1f, arginfo 0x1   */

#define QTEE_HWKM_PBKDF2_ITERS          200000u
#define QTEE_HWKM_AVAIL_RETRIES         8u

struct qtee_hwkm_call_status {
	uint8_t  avail;
	int64_t  sr;
	uint64_t r1;
};

struct qtee_hwkm_probe_snapshot {
	bool                         valid;
	struct qtee_hwkm_call_status derive;
	struct qtee_hwkm_call_status generate;
	struct qtee_hwkm_call_status prepare;
	struct qtee_hwkm_call_status import_key;
	struct qtee_hwkm_call_status shm_delete;
	uint8_t                      pbkdf2_vec_ok;
	uint32_t                     pbkdf2_iters;
	uint64_t                     pbkdf2_us;
};

static struct qtee_hwkm_probe_snapshot qtee_hwkm_cache;

static void
qtee_hwkm_zero(void *buf, size_t len)
{
	volatile uint8_t *p = (volatile uint8_t *)buf;

	while (len-- > 0u) {
		*p++ = 0u;
	}
}

static void
qtee_hwkm_hmac_sha256(const uint8_t *key, size_t key_len,
    const uint8_t *msg, size_t msg_len,
    const uint8_t *msg2, size_t msg2_len,
    uint8_t out[SHA256_DIGEST_LENGTH])
{
	uint8_t k_pad[64];
	uint8_t inner_digest[SHA256_DIGEST_LENGTH];
	SHA256_CTX ctx;

	memset(k_pad, 0, sizeof(k_pad));
	if (key_len > sizeof(k_pad)) {
		SHA256_Init(&ctx);
		SHA256_Update(&ctx, key, key_len);
		SHA256_Final(k_pad, &ctx);
	} else if (key_len > 0u) {
		memcpy(k_pad, key, key_len);
	}

	for (size_t i = 0; i < sizeof(k_pad); i++) {
		k_pad[i] ^= 0x36u;
	}
	SHA256_Init(&ctx);
	SHA256_Update(&ctx, k_pad, sizeof(k_pad));
	if (msg_len > 0u) {
		SHA256_Update(&ctx, msg, msg_len);
	}
	if (msg2_len > 0u) {
		SHA256_Update(&ctx, msg2, msg2_len);
	}
	SHA256_Final(inner_digest, &ctx);

	for (size_t i = 0; i < sizeof(k_pad); i++) {
		k_pad[i] ^= (0x36u ^ 0x5cu);
	}
	SHA256_Init(&ctx);
	SHA256_Update(&ctx, k_pad, sizeof(k_pad));
	SHA256_Update(&ctx, inner_digest, sizeof(inner_digest));
	SHA256_Final(out, &ctx);

	qtee_hwkm_zero(k_pad, sizeof(k_pad));
	qtee_hwkm_zero(inner_digest, sizeof(inner_digest));
	qtee_hwkm_zero(&ctx, sizeof(ctx));
}

/* Single-block (32-byte DK) RFC 2898 / RFC 8018 PBKDF2-HMAC-SHA256. */
static void
qtee_hwkm_pbkdf2_sha256_32(const uint8_t *pass, size_t pass_len,
    const uint8_t *salt, size_t salt_len, uint32_t iterations,
    uint8_t dk[SHA256_DIGEST_LENGTH])
{
	static const uint8_t block_one[4] = { 0u, 0u, 0u, 1u };
	uint8_t u[SHA256_DIGEST_LENGTH];
	uint8_t acc[SHA256_DIGEST_LENGTH];

	if (iterations == 0u) {
		memset(dk, 0, SHA256_DIGEST_LENGTH);
		return;
	}
	qtee_hwkm_hmac_sha256(pass, pass_len, salt, salt_len, block_one, sizeof(block_one), u);
	memcpy(acc, u, sizeof(acc));
	for (uint32_t i = 1u; i < iterations; i++) {
		qtee_hwkm_hmac_sha256(pass, pass_len, u, sizeof(u), NULL, 0u, u);
		for (size_t b = 0; b < sizeof(acc); b++) {
			acc[b] ^= u[b];
		}
	}
	memcpy(dk, acc, sizeof(acc));
	qtee_hwkm_zero(u, sizeof(u));
	qtee_hwkm_zero(acc, sizeof(acc));
}

/* Verify RFC 7914 / NIST PBKDF2-HMAC-SHA256 ("password", "salt", c=1, dkLen=32). */
static uint8_t
qtee_hwkm_pbkdf2_selftest(void)
{
	static const uint8_t pass[] = "password";
	static const uint8_t salt[] = "salt";
	static const uint8_t expected[SHA256_DIGEST_LENGTH] = {
		0x12, 0x0f, 0xb6, 0xcf, 0xfc, 0xf8, 0xb3, 0x2c,
		0x43, 0xe7, 0x22, 0x52, 0x56, 0xc4, 0xf8, 0x37,
		0xa8, 0x65, 0x48, 0xc9, 0x2c, 0xcc, 0x35, 0x48,
		0x08, 0x05, 0x98, 0x7c, 0xb7, 0x0b, 0xe1, 0x7b,
	};
	uint8_t dk[SHA256_DIGEST_LENGTH];
	uint8_t diff = 0u;

	qtee_hwkm_pbkdf2_sha256_32(pass, sizeof(pass) - 1u, salt, sizeof(salt) - 1u, 1u, dk);
	for (size_t i = 0; i < sizeof(dk); i++) {
		diff |= (uint8_t)(dk[i] ^ expected[i]);
	}
	qtee_hwkm_zero(dk, sizeof(dk));
	return diff == 0u ? 1u : 0u;
}

static struct qtee_hwkm_call_status
qtee_hwkm_query_avail(uint64_t fn_id)
{
	struct qtee_hwkm_call_status st = { .avail = 0u, .sr = -1, .r1 = 0u };

	for (uint32_t attempt = 0u; attempt < QTEE_HWKM_AVAIL_RETRIES; attempt++) {
		uint64_t r1 = 0u;
		int64_t sr = qtee_smc64(QTEE_SMC_IS_CALL_AVAIL, QTEE_SMC_IS_CALL_AVAIL_ARGINFO,
		    fn_id, 0u, 0u, 0u, &r1, NULL, NULL);

		if (sr == 2 || sr == 6) {
			/* TrustZone busy on another core (adreno8_cx.c): brief retry. */
			IOSleep(1);
			continue;
		}
		st.sr = sr;
		st.r1 = r1;
		st.avail = (sr == 0 && r1 == 1ULL) ? 1u : 0u;
		break;
	}
	return st;
}

static uint64_t
qtee_hwkm_bench_pbkdf2_us(uint32_t iterations)
{
	static const uint8_t pass[] = "annibale-s23-bench";
	static const uint8_t salt[] = "annibale-s23-salt";
	uint8_t dk[SHA256_DIGEST_LENGTH];
	uint64_t t0 = 0u, t1 = 0u, ns = 0u;

	clock_get_uptime(&t0);
	qtee_hwkm_pbkdf2_sha256_32(pass, sizeof(pass) - 1u, salt, sizeof(salt) - 1u, iterations, dk);
	clock_get_uptime(&t1);
	qtee_hwkm_zero(dk, sizeof(dk));
	if (t1 > t0) {
		absolutetime_to_nanoseconds(t1 - t0, &ns);
	}
	return ns / 1000ULL;
}

static size_t
qtee_hwkm_format_snapshot(const struct qtee_hwkm_probe_snapshot *s, char *buf, size_t cap)
{
	int n = snprintf(buf, cap,
	    "hwkm_avail=%u/%u/%u/%u shm_del=%u "
	    "derive(a=%u sr=%lld r1=%#llx) gen(a=%u sr=%lld r1=%#llx) "
	    "prep(a=%u sr=%lld r1=%#llx) imp(a=%u sr=%lld r1=%#llx) "
	    "shmdel(a=%u sr=%lld r1=%#llx) "
	    "qtee(rdy=%d shm=%u mode=%d) pbkdf2(ok=%u iter=%u us=%llu)",
	    (unsigned)s->derive.avail, (unsigned)s->generate.avail,
	    (unsigned)s->prepare.avail, (unsigned)s->import_key.avail,
	    (unsigned)s->shm_delete.avail,
	    (unsigned)s->derive.avail, (long long)s->derive.sr, (unsigned long long)s->derive.r1,
	    (unsigned)s->generate.avail, (long long)s->generate.sr, (unsigned long long)s->generate.r1,
	    (unsigned)s->prepare.avail, (long long)s->prepare.sr, (unsigned long long)s->prepare.r1,
	    (unsigned)s->import_key.avail, (long long)s->import_key.sr, (unsigned long long)s->import_key.r1,
	    (unsigned)s->shm_delete.avail, (long long)s->shm_delete.sr, (unsigned long long)s->shm_delete.r1,
	    qtee_ready_flag, qtee_shm_enabled ? 1u : 0u, qtee_shm_mode,
	    (unsigned)s->pbkdf2_vec_ok, (unsigned)s->pbkdf2_iters, (unsigned long long)s->pbkdf2_us);

	if (n < 0) {
		return 0u;
	}
	if ((size_t)n >= cap) {
		return cap > 0u ? cap - 1u : 0u;
	}
	return (size_t)n;
}

static struct qtee_hwkm_probe_snapshot
qtee_hwkm_probe_get(uint32_t pbkdf2_iters)
{
	struct qtee_hwkm_probe_snapshot snap;

	lck_mtx_lock(&qtee_lock);
	if (qtee_hwkm_cache.valid) {
		snap = qtee_hwkm_cache;
		lck_mtx_unlock(&qtee_lock);
		return snap;
	}
	memset(&snap, 0, sizeof(snap));
	snap.derive = qtee_hwkm_query_avail(QTEE_FN_ES_DERIVE_SW_SECRET);
	snap.generate = qtee_hwkm_query_avail(QTEE_FN_ES_GENERATE_ICE_KEY);
	snap.prepare = qtee_hwkm_query_avail(QTEE_FN_ES_PREPARE_ICE_KEY);
	snap.import_key = qtee_hwkm_query_avail(QTEE_FN_ES_IMPORT_ICE_KEY);
	snap.shm_delete = qtee_hwkm_query_avail(QTEE_FN_MP_SHM_BRIDGE_DELETE);
	lck_mtx_unlock(&qtee_lock);

	/* Run CPU-only PBKDF2 outside qtee_lock so QTEE callers are never blocked. */
	snap.pbkdf2_vec_ok = qtee_hwkm_pbkdf2_selftest();
	snap.pbkdf2_iters = pbkdf2_iters;
	snap.pbkdf2_us = qtee_hwkm_bench_pbkdf2_us(pbkdf2_iters);
	snap.valid = true;

	lck_mtx_lock(&qtee_lock);
	if (!qtee_hwkm_cache.valid) {
		qtee_hwkm_cache = snap;
	} else {
		snap = qtee_hwkm_cache;
	}
	lck_mtx_unlock(&qtee_lock);
	return snap;
}

#ifndef ANNIBALE_QTEE_HWKM_HOST_TEST
static int
sysctl_qtee_hwkm_probe SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	struct qtee_hwkm_probe_snapshot snap = qtee_hwkm_probe_get(QTEE_HWKM_PBKDF2_ITERS);
	char text[512];
	size_t len = qtee_hwkm_format_snapshot(&snap, text, sizeof(text));

	return SYSCTL_OUT(req, text, len + 1u);
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, qtee_hwkm_probe, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, sysctl_qtee_hwkm_probe, "A",
    "Read-only S23 Phase 0 TrustZone HWKM availability and ARM CE PBKDF2 timing probe");
#endif

#endif /* _ANNIBALE_QTEE_HWKM_PROBE_INC_ */
