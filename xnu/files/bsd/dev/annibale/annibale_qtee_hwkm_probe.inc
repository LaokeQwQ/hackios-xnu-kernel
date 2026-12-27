/*
 * annibale_qtee_hwkm_probe.inc - S23 Phase 0 TrustZone HWKM availability probe,
 * ARM CE PBKDF2-HMAC-SHA256 benchmark, and Phase 0B on-demand ephemeral
 * generate -> prepare -> derive salted-hash repeatability check.
 *
 * Included by annibale_qtee.c (or standalone in host tests with
 * ANNIBALE_QTEE_HWKM_HOST_TEST defined).
 *
 * Strict safety invariants:
 * - Zero automatic boot execution; neither sysctl runs at boot.
 * - Reading kern.annibale.qtee_hwkm_probe issues ONLY QCOM_SCM_INFO_IS_CALL_AVAIL
 *   plus CPU-only PBKDF2-HMAC-SHA256 (zero key ops, zero ShmBridge mutations).
 * - Reading kern.annibale.qtee_hwkm_selftest issues ZERO SMCs and ZERO allocations.
 * - Writing "run" / "run:<hex_salt>" to kern.annibale.qtee_hwkm_selftest (root-only)
 *   runs a strictly ephemeral in-RAM generate -> prepare -> derive x2 check using a
 *   1-page ShmBridge scratch buffer, emits ONLY salted HMAC-SHA256 tags, and wipes
 *   all stack and ShmBridge buffers unconditionally on both pass and error paths.
 * - Zero live keybag, APFS, NVRAM, RPMB, Android partition, or ICE key-slot writes.
 * - Zero raw key, wrapped-key, or derived-secret bytes logged or emitted.
 */

#ifndef _ANNIBALE_QTEE_HWKM_PROBE_INC_
#define _ANNIBALE_QTEE_HWKM_PROBE_INC_

#if defined(KERNEL) || defined(ANNIBALE_QTEE_HWKM_HOST_TEST)

/* QCOM_SCM_SVC_INFO (0x06), QCOM_SCM_INFO_IS_CALL_AVAIL (0x01), ARM_SMCCC_OWNER_SIP (0x02) */
#define QTEE_SMC_IS_CALL_AVAIL          0x42000601ULL
#define QTEE_SMC_IS_CALL_AVAIL_ARGINFO  1ULL /* QCOM_SCM_ARGS(1, QCOM_SCM_VAL) */

/* 32-bit QCOM SCM function IDs passed in a0 to QCOM_SCM_INFO_IS_CALL_AVAIL */
#define QTEE_FN_ES_DERIVE_SW_SECRET     0x02001007ULL /* SMC64 0x42001007, arginfo 0x224 */
#define QTEE_FN_ES_GENERATE_ICE_KEY     0x02001008ULL /* SMC64 0x42001008, arginfo 0x22  */
#define QTEE_FN_ES_PREPARE_ICE_KEY      0x02001009ULL /* SMC64 0x42001009, arginfo 0x214 */
#define QTEE_FN_ES_IMPORT_ICE_KEY       0x0200100aULL /* SMC64 0x4200100a, arginfo 0x214 */
#define QTEE_FN_MP_SHM_BRIDGE_DELETE    0x02000c1fULL /* SMC64 0x42000c1f, arginfo 0x1   */

/* 64-bit QCOM SCM IDs and QCOM_SCM_ARGS encodings matching upstream Linux qcom_scm.c */
#define QTEE_SMC_ES_DERIVE_SW_SECRET    0x42001007ULL
#define QTEE_ARGINFO_ES_DERIVE          0x224ULL /* 4: RW, VAL, RW, VAL */
#define QTEE_SMC_ES_GENERATE_ICE_KEY    0x42001008ULL
#define QTEE_ARGINFO_ES_GENERATE        0x22ULL  /* 2: RW, VAL */
#define QTEE_SMC_ES_PREPARE_ICE_KEY     0x42001009ULL
#define QTEE_ARGINFO_ES_PREPARE         0x214ULL /* 4: RO, VAL, RW, VAL */

#define QTEE_HWKM_PBKDF2_ITERS          200000u
#define QTEE_HWKM_AVAIL_RETRIES         8u

/* HWKM v2 (SM8750) wrapped-key and derived-secret sizes */
#define QTEE_HWKM_KEY_SIZE              100u
#define QTEE_HWKM_SECRET_SIZE           32u
#define QTEE_HWKM_SHM_LT_OFF            0x000u
#define QTEE_HWKM_SHM_EPH_OFF           0x100u
#define QTEE_HWKM_SHM_SW_OFF            0x200u
#define QTEE_HWKM_SHM_SCRATCH_LEN       0x300u
#define QTEE_HWKM_TAG_BYTES             16u
#define QTEE_HWKM_MAX_SALT_BYTES        32u
#define QTEE_HWKM_RAND_SALT_BYTES       16u

#ifndef ANNIBALE_QTEE_HWKM_HOST_TEST
extern void read_random(void *buffer, unsigned int numBytes);
#endif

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

enum qtee_hwkm_st_state {
	QTEE_HWKM_ST_IDLE = 0,
	QTEE_HWKM_ST_PASS = 1,
	QTEE_HWKM_ST_FAIL = 2,
};

struct qtee_hwkm_step_status {
	uint8_t  ran;
	uint8_t  nz;
	int64_t  sr;
	uint64_t r1;
};

struct qtee_hwkm_selftest_snapshot {
	enum qtee_hwkm_st_state      state;
	uint32_t                     runs;
	uint8_t                      shm_reg;
	uint8_t                      sw_eq;
	uint8_t                      eph_eq;
	uint8_t                      salt_custom;
	char                         fail_step[12];
	struct qtee_hwkm_step_status gen;
	struct qtee_hwkm_step_status prep1;
	struct qtee_hwkm_step_status drv1;
	struct qtee_hwkm_step_status prep2;
	struct qtee_hwkm_step_status drv2;
	uint8_t                      sw_tag[QTEE_HWKM_TAG_BYTES];
	uint8_t                      lt_tag[QTEE_HWKM_TAG_BYTES];
};

static struct qtee_hwkm_probe_snapshot qtee_hwkm_cache;
static struct qtee_shm qtee_hwkm_shm;
static struct qtee_hwkm_selftest_snapshot qtee_hwkm_st_cache;

static void
qtee_hwkm_zero(void *buf, size_t len)
{
	volatile uint8_t *p = (volatile uint8_t *)buf;

	while (len-- > 0u) {
		*p++ = 0u;
	}
}

static uint8_t
qtee_hwkm_is_nonzero(const uint8_t *buf, size_t len)
{
	uint8_t acc = 0u;

	for (size_t i = 0u; i < len; i++) {
		acc |= buf[i];
	}
	return acc != 0u ? 1u : 0u;
}

static uint8_t
qtee_hwkm_ct_equal(const uint8_t *a, const uint8_t *b, size_t len)
{
	uint8_t diff = 0u;

	for (size_t i = 0u; i < len; i++) {
		diff |= (uint8_t)(a[i] ^ b[i]);
	}
	return diff == 0u ? 1u : 0u;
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
	uint8_t ok;

	qtee_hwkm_pbkdf2_sha256_32(pass, sizeof(pass) - 1u, salt, sizeof(salt) - 1u, 1u, dk);
	ok = qtee_hwkm_ct_equal(dk, expected, sizeof(dk));
	qtee_hwkm_zero(dk, sizeof(dk));
	return ok;
}

static int64_t
qtee_hwkm_smc_call(uint64_t smc_id, uint64_t arginfo,
    uint64_t a0, uint64_t a1, uint64_t a2, uint64_t a3, uint64_t *r1_out)
{
	int64_t sr = -1;
	uint64_t r1 = 0u;

	for (uint32_t attempt = 0u; attempt < QTEE_HWKM_AVAIL_RETRIES; attempt++) {
		r1 = 0u;
		sr = qtee_smc64(smc_id, arginfo, a0, a1, a2, a3, &r1, NULL, NULL);
		if (sr == 2 || sr == 6) {
			/* TrustZone busy on another core (adreno8_cx.c): brief retry. */
			IOSleep(1);
			sr = -1;
			r1 = 0u;
			continue;
		}
		break;
	}
	if (r1_out != NULL) {
		*r1_out = r1;
	}
	return sr;
}

static struct qtee_hwkm_call_status
qtee_hwkm_query_avail(uint64_t fn_id)
{
	struct qtee_hwkm_call_status st = { .avail = 0u, .sr = -1, .r1 = 0u };

	st.sr = qtee_hwkm_smc_call(QTEE_SMC_IS_CALL_AVAIL, QTEE_SMC_IS_CALL_AVAIL_ARGINFO,
	    fn_id, 0u, 0u, 0u, &st.r1);
	st.avail = (st.sr == 0 && st.r1 == 1ULL) ? 1u : 0u;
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

/* ---- S23 Phase 0B: on-demand ephemeral HWKM generate -> prepare -> derive check ---- */

static int
qtee_hwkm_hex_nibble(char c)
{
	if (c >= '0' && c <= '9') {
		return c - '0';
	}
	if (c >= 'a' && c <= 'f') {
		return 10 + (c - 'a');
	}
	if (c >= 'A' && c <= 'F') {
		return 10 + (c - 'A');
	}
	return -1;
}

static int
qtee_hwkm_parse_selftest_cmd(const char *cmd, uint8_t *is_reset_out,
    uint8_t salt_out[QTEE_HWKM_MAX_SALT_BYTES], size_t *salt_len_out)
{
	if (cmd == NULL || is_reset_out == NULL || salt_out == NULL || salt_len_out == NULL) {
		return EINVAL;
	}
	size_t len = strlen(cmd);
	while (len > 0u && (cmd[len - 1u] == '\n' || cmd[len - 1u] == '\r' || cmd[len - 1u] == ' ')) {
		len--;
	}
	*is_reset_out = 0u;
	*salt_len_out = 0u;

	if (len == 5u && memcmp(cmd, "reset", 5u) == 0) {
		*is_reset_out = 1u;
		return 0;
	}
	if (len == 3u && memcmp(cmd, "run", 3u) == 0) {
		return 0;
	}
	if (len > 4u && memcmp(cmd, "run:", 4u) == 0) {
		size_t hex_len = len - 4u;
		if ((hex_len & 1u) != 0u || hex_len == 0u || hex_len > QTEE_HWKM_MAX_SALT_BYTES * 2u) {
			return EINVAL;
		}
		for (size_t i = 0u; i < hex_len; i += 2u) {
			int hi = qtee_hwkm_hex_nibble(cmd[4u + i]);
			int lo = qtee_hwkm_hex_nibble(cmd[4u + i + 1u]);
			if (hi < 0 || lo < 0) {
				qtee_hwkm_zero(salt_out, QTEE_HWKM_MAX_SALT_BYTES);
				return EINVAL;
			}
			salt_out[i / 2u] = (uint8_t)((hi << 4) | lo);
		}
		*salt_len_out = hex_len / 2u;
		return 0;
	}
	return EINVAL;
}

static void
qtee_hwkm_format_hex(const uint8_t *in, size_t len, char *out)
{
	static const char hex[] = "0123456789abcdef";

	for (size_t i = 0u; i < len; i++) {
		out[i * 2u] = hex[(in[i] >> 4) & 0xfu];
		out[i * 2u + 1u] = hex[in[i] & 0xfu];
	}
	out[len * 2u] = '\0';
}

static int
qtee_hwkm_ensure_shm_locked(void)
{
	if (qtee_hwkm_shm.va != NULL) {
		return 0;
	}
	if (!qtee_shm_enabled && qtee_shm_mode == 0 &&
	    qtee_in_shm.va == NULL && qtee_out_shm.va == NULL) {
		qtee_shm_enable();
	}
	int e = qtee_shm_alloc(&qtee_hwkm_shm, PAGE_SIZE);
	if (e != 0) {
		return e;
	}
	if (qtee_hwkm_shm.va == NULL || qtee_hwkm_shm.pa == 0u ||
	    qtee_hwkm_shm.size < QTEE_HWKM_SHM_SCRATCH_LEN) {
		return ENOMEM;
	}
	return 0;
}

static void
qtee_hwkm_set_fail(struct qtee_hwkm_selftest_snapshot *s, const char *step)
{
	s->state = QTEE_HWKM_ST_FAIL;
	strlcpy(s->fail_step, step, sizeof(s->fail_step));
}

static struct qtee_hwkm_selftest_snapshot
qtee_hwkm_selftest_run(const uint8_t *caller_salt, size_t caller_salt_len)
{
	static const uint8_t sw_domain[] = "s23-hwkm-p0b-sw";
	static const uint8_t lt_domain[] = "s23-hwkm-p0b-lt";
	uint8_t lt_key[QTEE_HWKM_KEY_SIZE];
	uint8_t eph1[QTEE_HWKM_KEY_SIZE];
	uint8_t eph2[QTEE_HWKM_KEY_SIZE];
	uint8_t sw1[QTEE_HWKM_SECRET_SIZE];
	uint8_t sw2[QTEE_HWKM_SECRET_SIZE];
	uint8_t salt[QTEE_HWKM_MAX_SALT_BYTES];
	uint8_t digest[SHA256_DIGEST_LENGTH];
	size_t salt_len = 0u;
	struct qtee_hwkm_selftest_snapshot snap;

	memset(lt_key, 0, sizeof(lt_key));
	memset(eph1, 0, sizeof(eph1));
	memset(eph2, 0, sizeof(eph2));
	memset(sw1, 0, sizeof(sw1));
	memset(sw2, 0, sizeof(sw2));
	memset(salt, 0, sizeof(salt));
	memset(digest, 0, sizeof(digest));
	memset(&snap, 0, sizeof(snap));

	lck_mtx_lock(&qtee_lock);
	snap.runs = qtee_hwkm_st_cache.runs + 1u;

	if (qtee_hwkm_ensure_shm_locked() != 0) {
		qtee_hwkm_set_fail(&snap, "shm");
		goto cleanup;
	}
	snap.shm_reg = qtee_hwkm_shm.registered ? 1u : 0u;

	uint8_t *lt_va = qtee_hwkm_shm.va + QTEE_HWKM_SHM_LT_OFF;
	uint8_t *eph_va = qtee_hwkm_shm.va + QTEE_HWKM_SHM_EPH_OFF;
	uint8_t *sw_va = qtee_hwkm_shm.va + QTEE_HWKM_SHM_SW_OFF;
	uint64_t lt_pa = qtee_hwkm_shm.pa + QTEE_HWKM_SHM_LT_OFF;
	uint64_t eph_pa = qtee_hwkm_shm.pa + QTEE_HWKM_SHM_EPH_OFF;
	uint64_t sw_pa = qtee_hwkm_shm.pa + QTEE_HWKM_SHM_SW_OFF;

	/* 1. Generate ephemeral long-term wrapped key (100 B, HWKM v2). */
	qtee_hwkm_zero(qtee_hwkm_shm.va, QTEE_HWKM_SHM_SCRATCH_LEN);
	FlushPoC_DcacheRegion((vm_offset_t)qtee_hwkm_shm.va, QTEE_HWKM_SHM_SCRATCH_LEN);
	snap.gen.ran = 1u;
	snap.gen.sr = qtee_hwkm_smc_call(QTEE_SMC_ES_GENERATE_ICE_KEY, QTEE_ARGINFO_ES_GENERATE,
	    lt_pa, QTEE_HWKM_KEY_SIZE, 0u, 0u, &snap.gen.r1);
	FlushPoC_DcacheRegion((vm_offset_t)lt_va, QTEE_HWKM_KEY_SIZE);
	memcpy(lt_key, lt_va, QTEE_HWKM_KEY_SIZE);
	snap.gen.nz = qtee_hwkm_is_nonzero(lt_key, QTEE_HWKM_KEY_SIZE);
	if (snap.gen.sr != 0 || snap.gen.nz == 0u) {
		qtee_hwkm_set_fail(&snap, "gen");
		goto cleanup;
	}

	/* 2. Prepare #1: lt_key -> eph1 (100 B). */
	qtee_hwkm_zero(eph_va, QTEE_HWKM_KEY_SIZE);
	FlushPoC_DcacheRegion((vm_offset_t)qtee_hwkm_shm.va, QTEE_HWKM_SHM_SCRATCH_LEN);
	snap.prep1.ran = 1u;
	snap.prep1.sr = qtee_hwkm_smc_call(QTEE_SMC_ES_PREPARE_ICE_KEY, QTEE_ARGINFO_ES_PREPARE,
	    lt_pa, QTEE_HWKM_KEY_SIZE, eph_pa, QTEE_HWKM_KEY_SIZE, &snap.prep1.r1);
	FlushPoC_DcacheRegion((vm_offset_t)eph_va, QTEE_HWKM_KEY_SIZE);
	memcpy(eph1, eph_va, QTEE_HWKM_KEY_SIZE);
	snap.prep1.nz = qtee_hwkm_is_nonzero(eph1, QTEE_HWKM_KEY_SIZE);
	if (snap.prep1.sr != 0 || snap.prep1.nz == 0u) {
		qtee_hwkm_set_fail(&snap, "prep1");
		goto cleanup;
	}

	/* 3. Derive #1: eph1 -> sw1 (32 B). */
	qtee_hwkm_zero(sw_va, QTEE_HWKM_SECRET_SIZE);
	FlushPoC_DcacheRegion((vm_offset_t)qtee_hwkm_shm.va, QTEE_HWKM_SHM_SCRATCH_LEN);
	snap.drv1.ran = 1u;
	snap.drv1.sr = qtee_hwkm_smc_call(QTEE_SMC_ES_DERIVE_SW_SECRET, QTEE_ARGINFO_ES_DERIVE,
	    eph_pa, QTEE_HWKM_KEY_SIZE, sw_pa, QTEE_HWKM_SECRET_SIZE, &snap.drv1.r1);
	FlushPoC_DcacheRegion((vm_offset_t)sw_va, QTEE_HWKM_SECRET_SIZE);
	memcpy(sw1, sw_va, QTEE_HWKM_SECRET_SIZE);
	snap.drv1.nz = qtee_hwkm_is_nonzero(sw1, QTEE_HWKM_SECRET_SIZE);
	if (snap.drv1.sr != 0 || snap.drv1.nz == 0u) {
		qtee_hwkm_set_fail(&snap, "drv1");
		goto cleanup;
	}

	/* 4. Prepare #2 on the exact same lt_key -> eph2 (100 B). */
	memcpy(lt_va, lt_key, QTEE_HWKM_KEY_SIZE);
	qtee_hwkm_zero(eph_va, QTEE_HWKM_KEY_SIZE);
	qtee_hwkm_zero(sw_va, QTEE_HWKM_SECRET_SIZE);
	FlushPoC_DcacheRegion((vm_offset_t)qtee_hwkm_shm.va, QTEE_HWKM_SHM_SCRATCH_LEN);
	snap.prep2.ran = 1u;
	snap.prep2.sr = qtee_hwkm_smc_call(QTEE_SMC_ES_PREPARE_ICE_KEY, QTEE_ARGINFO_ES_PREPARE,
	    lt_pa, QTEE_HWKM_KEY_SIZE, eph_pa, QTEE_HWKM_KEY_SIZE, &snap.prep2.r1);
	FlushPoC_DcacheRegion((vm_offset_t)eph_va, QTEE_HWKM_KEY_SIZE);
	memcpy(eph2, eph_va, QTEE_HWKM_KEY_SIZE);
	snap.prep2.nz = qtee_hwkm_is_nonzero(eph2, QTEE_HWKM_KEY_SIZE);
	if (snap.prep2.sr != 0 || snap.prep2.nz == 0u) {
		qtee_hwkm_set_fail(&snap, "prep2");
		goto cleanup;
	}

	/* 5. Derive #2: eph2 -> sw2 (32 B). */
	qtee_hwkm_zero(sw_va, QTEE_HWKM_SECRET_SIZE);
	FlushPoC_DcacheRegion((vm_offset_t)qtee_hwkm_shm.va, QTEE_HWKM_SHM_SCRATCH_LEN);
	snap.drv2.ran = 1u;
	snap.drv2.sr = qtee_hwkm_smc_call(QTEE_SMC_ES_DERIVE_SW_SECRET, QTEE_ARGINFO_ES_DERIVE,
	    eph_pa, QTEE_HWKM_KEY_SIZE, sw_pa, QTEE_HWKM_SECRET_SIZE, &snap.drv2.r1);
	FlushPoC_DcacheRegion((vm_offset_t)sw_va, QTEE_HWKM_SECRET_SIZE);
	memcpy(sw2, sw_va, QTEE_HWKM_SECRET_SIZE);
	snap.drv2.nz = qtee_hwkm_is_nonzero(sw2, QTEE_HWKM_SECRET_SIZE);
	if (snap.drv2.sr != 0 || snap.drv2.nz == 0u) {
		qtee_hwkm_set_fail(&snap, "drv2");
		goto cleanup;
	}

	/* 6. Constant-time repeatability check and salted HMAC-SHA256 tags only. */
	snap.sw_eq = qtee_hwkm_ct_equal(sw1, sw2, QTEE_HWKM_SECRET_SIZE);
	snap.eph_eq = qtee_hwkm_ct_equal(eph1, eph2, QTEE_HWKM_KEY_SIZE);
	if (snap.sw_eq == 0u) {
		qtee_hwkm_set_fail(&snap, "eq");
		goto cleanup;
	}

	if (caller_salt != NULL && caller_salt_len > 0u && caller_salt_len <= sizeof(salt)) {
		memcpy(salt, caller_salt, caller_salt_len);
		salt_len = caller_salt_len;
		snap.salt_custom = 1u;
	} else {
		read_random(salt, QTEE_HWKM_RAND_SALT_BYTES);
		salt_len = QTEE_HWKM_RAND_SALT_BYTES;
		snap.salt_custom = 0u;
	}
	qtee_hwkm_hmac_sha256(salt, salt_len, sw_domain, sizeof(sw_domain) - 1u,
	    sw1, sizeof(sw1), digest);
	memcpy(snap.sw_tag, digest, QTEE_HWKM_TAG_BYTES);
	qtee_hwkm_hmac_sha256(salt, salt_len, lt_domain, sizeof(lt_domain) - 1u,
	    lt_key, sizeof(lt_key), digest);
	memcpy(snap.lt_tag, digest, QTEE_HWKM_TAG_BYTES);
	snap.state = QTEE_HWKM_ST_PASS;

cleanup:
	qtee_hwkm_zero(lt_key, sizeof(lt_key));
	qtee_hwkm_zero(eph1, sizeof(eph1));
	qtee_hwkm_zero(eph2, sizeof(eph2));
	qtee_hwkm_zero(sw1, sizeof(sw1));
	qtee_hwkm_zero(sw2, sizeof(sw2));
	qtee_hwkm_zero(salt, sizeof(salt));
	qtee_hwkm_zero(digest, sizeof(digest));
	if (qtee_hwkm_shm.va != NULL) {
		qtee_hwkm_zero(qtee_hwkm_shm.va, QTEE_HWKM_SHM_SCRATCH_LEN);
		FlushPoC_DcacheRegion((vm_offset_t)qtee_hwkm_shm.va, QTEE_HWKM_SHM_SCRATCH_LEN);
	}
	qtee_hwkm_st_cache = snap;
	lck_mtx_unlock(&qtee_lock);
	return snap;
}

static struct qtee_hwkm_selftest_snapshot
qtee_hwkm_selftest_reset(void)
{
	struct qtee_hwkm_selftest_snapshot snap;

	lck_mtx_lock(&qtee_lock);
	memset(&qtee_hwkm_st_cache, 0, sizeof(qtee_hwkm_st_cache));
	if (qtee_hwkm_shm.va != NULL) {
		qtee_hwkm_zero(qtee_hwkm_shm.va, QTEE_HWKM_SHM_SCRATCH_LEN);
		FlushPoC_DcacheRegion((vm_offset_t)qtee_hwkm_shm.va, QTEE_HWKM_SHM_SCRATCH_LEN);
	}
	snap = qtee_hwkm_st_cache;
	lck_mtx_unlock(&qtee_lock);
	return snap;
}

static struct qtee_hwkm_selftest_snapshot
qtee_hwkm_selftest_get(void)
{
	struct qtee_hwkm_selftest_snapshot snap;

	lck_mtx_lock(&qtee_lock);
	snap = qtee_hwkm_st_cache;
	lck_mtx_unlock(&qtee_lock);
	return snap;
}

static size_t
qtee_hwkm_format_selftest(const struct qtee_hwkm_selftest_snapshot *s, char *buf, size_t cap)
{
	int n;

	if (s == NULL || buf == NULL || cap == 0u) {
		return 0u;
	}
	if (s->state == QTEE_HWKM_ST_IDLE) {
		n = snprintf(buf, cap, "state=idle runs=%u", (unsigned)s->runs);
	} else {
		char sw_hex[QTEE_HWKM_TAG_BYTES * 2u + 1u];
		char lt_hex[QTEE_HWKM_TAG_BYTES * 2u + 1u];

		qtee_hwkm_format_hex(s->sw_tag, QTEE_HWKM_TAG_BYTES, sw_hex);
		qtee_hwkm_format_hex(s->lt_tag, QTEE_HWKM_TAG_BYTES, lt_hex);
		n = snprintf(buf, cap,
		    "state=%s%s%s runs=%u shm_reg=%u key_sz=%u sec_sz=%u "
		    "gen(r=%u sr=%lld r1=%#llx nz=%u) "
		    "prep1(r=%u sr=%lld r1=%#llx nz=%u) "
		    "drv1(r=%u sr=%lld r1=%#llx nz=%u) "
		    "prep2(r=%u sr=%lld r1=%#llx nz=%u) "
		    "drv2(r=%u sr=%lld r1=%#llx nz=%u) "
		    "sw_eq=%u eph_eq=%u salt=%s sw_tag=%s lt_tag=%s",
		    s->state == QTEE_HWKM_ST_PASS ? "pass" : "fail",
		    s->state == QTEE_HWKM_ST_FAIL ? " fail_step=" : "",
		    s->state == QTEE_HWKM_ST_FAIL ? s->fail_step : "",
		    (unsigned)s->runs, (unsigned)s->shm_reg,
		    QTEE_HWKM_KEY_SIZE, QTEE_HWKM_SECRET_SIZE,
		    (unsigned)s->gen.ran, (long long)s->gen.sr, (unsigned long long)s->gen.r1, (unsigned)s->gen.nz,
		    (unsigned)s->prep1.ran, (long long)s->prep1.sr, (unsigned long long)s->prep1.r1, (unsigned)s->prep1.nz,
		    (unsigned)s->drv1.ran, (long long)s->drv1.sr, (unsigned long long)s->drv1.r1, (unsigned)s->drv1.nz,
		    (unsigned)s->prep2.ran, (long long)s->prep2.sr, (unsigned long long)s->prep2.r1, (unsigned)s->prep2.nz,
		    (unsigned)s->drv2.ran, (long long)s->drv2.sr, (unsigned long long)s->drv2.r1, (unsigned)s->drv2.nz,
		    (unsigned)s->sw_eq, (unsigned)s->eph_eq,
		    s->salt_custom ? "caller" : "rand",
		    s->state == QTEE_HWKM_ST_PASS ? sw_hex : "none",
		    s->state == QTEE_HWKM_ST_PASS ? lt_hex : "none");
	}
	if (n < 0) {
		return 0u;
	}
	if ((size_t)n >= cap) {
		return cap - 1u;
	}
	return (size_t)n;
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

static int
sysctl_qtee_hwkm_selftest SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	struct qtee_hwkm_selftest_snapshot snap;
	char text[512];

	if (req->newptr == USER_ADDR_NULL) {
		snap = qtee_hwkm_selftest_get();
		size_t len = qtee_hwkm_format_selftest(&snap, text, sizeof(text));
		return SYSCTL_OUT(req, text, len + 1u);
	}

	char cmd[96];
	if (req->newlen == 0u || req->newlen >= sizeof(cmd)) {
		return EINVAL;
	}
	int err = SYSCTL_IN(req, cmd, req->newlen);
	if (err != 0) {
		return err;
	}
	cmd[req->newlen] = '\0';

	uint8_t is_reset = 0u;
	uint8_t salt[QTEE_HWKM_MAX_SALT_BYTES];
	size_t salt_len = 0u;
	err = qtee_hwkm_parse_selftest_cmd(cmd, &is_reset, salt, &salt_len);
	qtee_hwkm_zero(cmd, sizeof(cmd));
	if (err != 0) {
		qtee_hwkm_zero(salt, sizeof(salt));
		return err;
	}

	if (is_reset != 0u) {
		snap = qtee_hwkm_selftest_reset();
	} else {
		snap = qtee_hwkm_selftest_run(salt_len > 0u ? salt : NULL, salt_len);
	}
	qtee_hwkm_zero(salt, sizeof(salt));

	if (req->oldptr != USER_ADDR_NULL) {
		size_t len = qtee_hwkm_format_selftest(&snap, text, sizeof(text));
		return SYSCTL_OUT(req, text, len + 1u);
	}
	return 0;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, qtee_hwkm_selftest, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, sysctl_qtee_hwkm_selftest, "A",
    "On-demand S23 Phase 0B ephemeral TrustZone HWKM generate/prepare/derive repeatability check");
#endif

#endif /* defined(KERNEL) || defined(ANNIBALE_QTEE_HWKM_HOST_TEST) */

#endif /* _ANNIBALE_QTEE_HWKM_PROBE_INC_ */
