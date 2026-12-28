/*
 * SCMI performance protocol (0x13) transport, reply validation, fault recovery,
 * and periodic readback verification for annibale_cpufreq.c (which includes this).
 */

#define SCMI_SHMEM_PHYS         0x17b4e000UL
#define SCMI_SHMEM_SIZE         0x200U
#define SCMI_DOORBELL_PHYS      0x17830000UL
#define SCMI_DOORBELL_SIZE      0x300UL
#define SCMI_DOORBELL           (0x100 + 4)     /* channel 0 */
#define SHMEM_STATUS            0x04            /* bit 0: free (platform done), bit 1: error */
#define SHMEM_FLAGS             0x10            /* bit 0: interrupt when done; we poll */
#define SHMEM_LENGTH            0x14            /* bytes of header and payload */
#define SHMEM_HEADER            0x18
#define SHMEM_PAYLOAD           0x1c
#define SHMEM_MAX_LENGTH        (SCMI_SHMEM_SIZE - SHMEM_HEADER)        /* 0x1e8 */
#define SHMEM_WORDS             ((SCMI_SHMEM_SIZE - SHMEM_PAYLOAD) / 4)
#define SCMI_PERF               0x13
#define PERF_VERSION            0x0
#define PERF_ATTRIBUTES         0x1
#define PERF_DOMAIN_ATTRIBUTES  0x3
#define PERF_DESCRIBE_LEVELS    0x4
#define PERF_LEVEL_SET          0x7
#define PERF_LEVEL_GET          0x8
#define PERF_LEVEL_SET_ALLOWED  (1u << 30)
#define PERF_LEVEL_INDEXING     (1u << 25)      /* (4.0) levels are asked for and told by index */

#define SCMI_BUSY               (-100)          /* channel never came free */
#define SCMI_TIMEOUT            (-101)          /* no answer after doorbell */
#define SCMI_CHANNEL_ERROR      (-102)          /* SHMEM_STATUS error bit set */
#define SCMI_WRONG_ANSWER       (-103)          /* header / token mismatch */
#define SCMI_BAD_LENGTH         (-104)          /* length < 8, unaligned, or > 0x1e8 */

#define SCMI_FW_NOT_SUPPORTED   (-1)
#define SCMI_FW_INVALID_PARAM   (-2)
#define SCMI_FW_DENIED          (-3)
#define SCMI_FW_BUSY            (-6)

enum scmi_readback_kind {
	SCMI_RB_OK = 0,
	SCMI_RB_TRANSPORT_ERR = 1,
	SCMI_RB_FW_ERR = 2,
	SCMI_RB_SHORT = 3,
	SCMI_RB_UNKNOWN_KEY = 4,
};

static bool scmi_channel_dirty;

static bool
scmi_wait_free(uint32_t ms)
{
	uint64_t deadline;

	nanoseconds_to_absolutetime((uint64_t)ms * NSEC_PER_MSEC, &deadline);
	deadline += mach_absolute_time();
	while ((scmi_shmem[SHMEM_STATUS / 4] & 3u) == 0) {
		if (mach_absolute_time() > deadline) {
			return false;
		}
		delay_for_interval(10, NSEC_PER_USEC);
	}
	return true;
}

static bool
scmi_channel_ready_nonblocking(void)
{
	return scmi_shmem != NULL && (scmi_shmem[SHMEM_STATUS / 4] & 3u) != 0;
}

static void
scmi_channel_try_clear_dirty(void)
{
	if (scmi_channel_dirty && scmi_channel_ready_nonblocking()) {
		scmi_channel_dirty = false;
	}
}

static bool
scmi_status_is_permanent_refusal(int32_t status)
{
	return status == SCMI_FW_NOT_SUPPORTED || status == SCMI_FW_INVALID_PARAM ||
	       status == SCMI_FW_DENIED;
}

static bool
scmi_status_outcome_uncertain(int32_t status)
{
	return status == SCMI_TIMEOUT || status == SCMI_CHANNEL_ERROR ||
	       status == SCMI_WRONG_ANSWER || status == SCMI_BAD_LENGTH;
}

/*
 * One SCMI performance command: `in_words` out; on return *words holds the actual reply
 * payload word count (excluding header and status) and up to caller's initial *words are copied
 * into `out`. Validates length alignment, minimum header+status size, and max shmem bounds.
 */
static int32_t
scmi_call(uint32_t message, const uint32_t *in, uint32_t in_words, uint32_t *out, uint32_t *words)
{
	uint32_t max_out = words != NULL ? *words : 0;
	uint32_t header, raw_len, avail, copy;
	int32_t proto_status;

	if (scmi_channel_dirty) {
		if (!scmi_channel_ready_nonblocking()) {
			if (words != NULL) {
				*words = 0;
			}
			return SCMI_BUSY;
		}
		scmi_channel_dirty = false;
	}
	if (!scmi_wait_free(10)) {
		if (words != NULL) {
			*words = 0;
		}
		return SCMI_BUSY;
	}
	header = message | (SCMI_PERF << 10) | ((scmi_token++ & 0x3ffu) << 18);
	scmi_shmem[SHMEM_STATUS / 4] = 0;
	scmi_shmem[SHMEM_FLAGS / 4] = 0;
	scmi_shmem[SHMEM_LENGTH / 4] = 4u + 4u * in_words;
	scmi_shmem[SHMEM_HEADER / 4] = header;
	for (uint32_t i = 0; i < in_words; i++) {
		scmi_shmem[SHMEM_PAYLOAD / 4 + i] = in[i];
	}
	__builtin_arm_dsb(0xf);
	*scmi_doorbell = 1;
	if (!scmi_wait_free(50)) {
		scmi_channel_dirty = true;
		if (words != NULL) {
			*words = 0;
		}
		return SCMI_TIMEOUT;
	}
	if (scmi_shmem[SHMEM_STATUS / 4] & 2u) {
		scmi_channel_dirty = true;
		if (words != NULL) {
			*words = 0;
		}
		return SCMI_CHANNEL_ERROR;
	}
	if (scmi_shmem[SHMEM_HEADER / 4] != header) {
		scmi_channel_dirty = true;
		if (words != NULL) {
			*words = 0;
		}
		return SCMI_WRONG_ANSWER;
	}
	raw_len = scmi_shmem[SHMEM_LENGTH / 4];
	if (raw_len < 8u || (raw_len & 3u) != 0 || raw_len > SHMEM_MAX_LENGTH) {
		scmi_channel_dirty = true;
		if (words != NULL) {
			*words = 0;
		}
		return SCMI_BAD_LENGTH;
	}
	proto_status = (int32_t)scmi_shmem[SHMEM_PAYLOAD / 4];
	avail = (raw_len - 8u) / 4u;
	copy = MIN(avail, MIN(max_out, SHMEM_WORDS - 1u));
	if (out != NULL) {
		for (uint32_t i = 0; i < copy; i++) {
			out[i] = scmi_shmem[SHMEM_PAYLOAD / 4 + 1u + i];
		}
	}
	if (words != NULL) {
		*words = avail;
	}
	return proto_status;
}

static enum scmi_readback_kind
perf_read_level_ex(uint32_t d, uint32_t *index, uint32_t *raw_key, int32_t *raw_status, bool verbose)
{
	const __typeof__(perf_domain[0]) *pd = &perf_domain[d];
	uint32_t key = 0, words = 1;
	int32_t status = scmi_call(PERF_LEVEL_GET, &d, 1, &key, &words);

	if (raw_status != NULL) {
		*raw_status = status;
	}
	if (raw_key != NULL) {
		*raw_key = key;
	}
	if (status <= SCMI_BUSY) {
		if (verbose) {
			tell("cpufreq: SCMI domain %u: level query failed (status %d)\n", d, status);
		}
		return SCMI_RB_TRANSPORT_ERR;
	}
	if (status != 0) {
		if (verbose) {
			tell("cpufreq: SCMI domain %u: level query failed (status %d)\n", d, status);
		}
		return SCMI_RB_FW_ERR;
	}
	if (words < 1u) {
		if (verbose) {
			tell("cpufreq: SCMI domain %u: level reply has no key\n", d);
		}
		return SCMI_RB_SHORT;
	}
	for (uint32_t i = 0; i < pd->count; i++) {
		if (pd->key[i] == key) {
			if (index != NULL) {
				*index = i;
			}
			return SCMI_RB_OK;
		}
	}
	if (verbose) {
		tell("cpufreq: SCMI domain %u: unknown firmware level key %u\n", d, key);
	}
	return SCMI_RB_UNKNOWN_KEY;
}

static bool
perf_read_level(uint32_t d, uint32_t *index)
{
	return perf_read_level_ex(d, index, NULL, NULL, true) == SCMI_RB_OK;
}

/* The boost floor of domain d: its fastest level up to boost_mhz (using exact kHz). */
static void
perf_set_boost(uint32_t d)
{
	__typeof__(perf_domain[0]) *pd = &perf_domain[d];
	uint32_t boost = 0;
	uint64_t boost_khz = (uint64_t)boost_mhz * 1000ULL;

	for (uint32_t i = 0; i <= pd->ceiling && i < pd->count; i++) {
		boost = (uint64_t)pd->khz[i] <= boost_khz ? i : boost;
	}
	pd->boost = boost;
}

/* Its attributes and levels (kept, slowest first, with ceiling and boost floor) to the log. */
static void
perf_describe(uint32_t d, uint32_t version)
{
	uint32_t out[SHMEM_WORDS], words, attributes, cap = CEILING_MHZ;
	uint64_t ceiling_khz = 0;
	uint32_t entry = version >= 0x40000 ? 5 : 3;
	char name[17] = { 0 }, list[200];
	__typeof__(perf_domain[0]) *pd = &perf_domain[d];
	bool indexing;
	int32_t status;
	int at = 0;

	words = 8;
	status = scmi_call(PERF_DOMAIN_ATTRIBUTES, &d, 1, out, &words);
	if (status != 0 || words < 4) {
		tell("cpufreq: SCMI domain %u: no attributes (status %d)\n", d, status);
		return;
	}
	attributes = out[0];
	pd->rate_limit_us = out[1];
	nanoseconds_to_absolutetime((uint64_t)pd->rate_limit_us * NSEC_PER_USEC, &pd->rate_limit_abs);
	pd->set_allowed = (attributes & PERF_LEVEL_SET_ALLOWED) != 0;
	PE_parse_boot_argn("cpufreq_mhz", &cap, sizeof(cap));
	if (cap != 0) {
		if (cap > UINT32_MAX / 1000u) {
			tell("cpufreq: SCMI domain %u: cpufreq_mhz=%u overflows kHz; ignoring cap\n", d, cap);
		} else {
			ceiling_khz = (uint64_t)cap * 1000ULL;
		}
	}
	indexing = entry == 5 && (attributes & PERF_LEVEL_INDEXING);
	if (words >= 8) {
		memcpy(name, &out[4], 16);
	}
	tell("cpufreq: SCMI domain %u \"%s\": attributes %#x, rate limit %u us, sustained %u kHz at level %u\n", d, name,
	    attributes, out[1], out[2], out[3]);
	pd->count = 0;
	for (uint32_t index = 0; pd->count < MAX_LEVELS;) {
		uint32_t in[2] = { d, index }, returned, remaining;

		words = SHMEM_WORDS - 1;
		status = scmi_call(PERF_DESCRIBE_LEVELS, in, 2, out, &words);
		if (status != 0 || words < 1) {
			break;
		}
		returned = out[0] & 0xfff;
		remaining = out[0] >> 16;
		if (returned == 0 || 1 + returned * entry > words) {
			break;
		}
		for (uint32_t i = 0; i < returned && pd->count < MAX_LEVELS; i++) {
			const uint32_t *e = &out[1 + i * entry];
			uint32_t key = indexing ? e[4] : e[0], khz = entry == 5 && e[3] != 0 ? e[3] : e[0], j = pd->count++;

			for (; j > 0 && pd->khz[j - 1] > khz; j--) {
				pd->khz[j] = pd->khz[j - 1];
				pd->key[j] = pd->key[j - 1];
			}
			pd->khz[j] = khz;
			pd->key[j] = key;
		}
		index += returned;
		if (remaining == 0) {
			break;
		}
	}
	list[0] = 0;
	for (uint32_t i = 0; i < pd->count; i++) {
		if (at < (int)sizeof(list) - 16) {
			at += snprintf(list + at, sizeof(list) - at, " %u/%u", pd->khz[i] / 1000, pd->key[i]);
		}
	}
	pd->table_valid = pd->count > 0;
	pd->ceiling = pd->boost = 0;
	for (uint32_t i = 0; i < pd->count; i++) {
		pd->ceiling = ceiling_khz == 0 || (uint64_t)pd->khz[i] <= ceiling_khz ? i : pd->ceiling;
	}
	if (pd->count > 0 && ceiling_khz != 0 && (uint64_t)pd->khz[0] > ceiling_khz) {
		tell("cpufreq: SCMI domain %u: requested ceiling %llu kHz below lowest gear %u kHz; clamped to index 0\n",
		    d, (unsigned long long)ceiling_khz, pd->khz[0]);
	}
	perf_set_boost(d);
	pd->limit = pd->ceiling;
	pd->cap = pd->ceiling;
	pd->last_failed_cap = UINT32_MAX;
	tell("cpufreq: SCMI domain %u: %u levels (MHz/%s):%s\n", d, pd->count, indexing ? "index" : "value", list);
	if (pd->count == 0 || !perf_read_level(d, &pd->boot)) {
		return;
	}
	pd->now = pd->boot;
	pd->accepted_valid = true;
	pd->rb_valid = true;
	pd->rb_index = pd->boot;
	pd->rb_key = pd->key[pd->boot];
	pd->rb_at = mach_absolute_time();
	tell("cpufreq: SCMI domain %u: at %u MHz; at most %u MHz, at least %u MHz for %u ms after a touch\n", d,
	    pd->khz[pd->boot] / 1000, pd->khz[pd->ceiling] / 1000, pd->khz[pd->boost] / 1000, BOOST_MS);
	pd->known = pd->set_allowed;
}

static uint64_t
perf_retry_backoff_abs(const __typeof__(perf_domain[0]) *pd)
{
	uint32_t ms = pd->fault_streak == 0 ? 50u : pd->fault_streak == 1 ? 100u : 200u;
	uint64_t abs_delay;

	nanoseconds_to_absolutetime((uint64_t)ms * NSEC_PER_MSEC, &abs_delay);
	return MAX(abs_delay, pd->rate_limit_abs);
}

/*
 * Issue PERF_LEVEL_SET for domain d to index i. Transient SCMI failures never disable
 * future protective downclocks: they apply bounded backoff (cancelled immediately if a
 * stricter cap arrives) and clear accepted_valid on uncertain outcomes to block upscaling.
 * Returns true if an SCMI SET call was attempted on the wire.
 */
static bool
perf_go(uint32_t d, uint32_t i, uint64_t now, uint32_t boosts, bool protective)
{
	__typeof__(perf_domain[0]) *pd = &perf_domain[d];
	uint32_t in[2] = { d, pd->key[i] }, words = 0;
	bool force_set = !pd->accepted_valid || (pd->rb_valid && pd->rb_index > pd->cap);
	uint64_t began, done, ns;
	int32_t status;

	if (pd->refused || !pd->table_valid || !pd->set_allowed) {
		return false;
	}
	if (i == pd->now && !force_set) {
		return false;
	}
	/* Block upscaling while actual firmware level is unknown. */
	if (!pd->accepted_valid && !protective) {
		return false;
	}
	/* Cancel ordinary retry backoff when a stricter protective cap arrives. */
	if (protective && pd->cap < pd->last_failed_cap && pd->retry_after > pd->last_set_at + pd->rate_limit_abs) {
		pd->retry_after = pd->last_set_at + pd->rate_limit_abs;
	}
	if (pd->retry_after != 0 && now < pd->retry_after) {
		return false;
	}
	if (pd->rate_limit_abs != 0 && pd->last_set_at != 0 && now - pd->last_set_at < pd->rate_limit_abs) {
		return false;
	}
	if (pd->fault_streak > 0) {
		pd->set_retries++;
	}
	began = mach_absolute_time();
	status = scmi_call(PERF_LEVEL_SET, in, 2, NULL, &words);
	done = mach_absolute_time();
	pd->asking += done - began;
	pd->last_set_at = done;
	if (status != 0) {
		pd->last_err = status;
		pd->set_fail++;
		if (scmi_status_is_permanent_refusal(status)) {
			pd->refused = true;
			tell("cpufreq: SCMI domain %u: level %u MHz refused (status %d); %s\n", d,
			    pd->khz[i] / 1000, status, protective ? "protection unavailable" : "left as it is");
			return true;
		}
		if (scmi_status_outcome_uncertain(status)) {
			pd->accepted_valid = false;
			pd->next_get_at = done;
		}
		pd->retry_after = done + perf_retry_backoff_abs(pd);
		if (protective) {
			if (!pd->pending_protective || pd->cap < pd->last_failed_cap) {
				tell("cpufreq: SCMI domain %u: protective level %u MHz failed (status %d); retrying\n",
				    d, pd->khz[i] / 1000, status);
			}
			pd->pending_protective = true;
			pd->last_failed_cap = pd->cap;
		} else if (pd->fault_streak == 0) {
			tell("cpufreq: SCMI domain %u: level %u MHz transient error (status %d); backing off\n",
			    d, pd->khz[i] / 1000, status);
		}
		pd->fault_streak++;
		return true;
	}
	pd->now = i;
	pd->accepted_valid = true;
	pd->rb_valid = true;
	pd->rb_index = i;
	pd->rb_key = pd->key[i];
	pd->rb_at = done;
	pd->changes++;
	pd->fault_streak = 0;
	pd->retry_after = 0;
	pd->last_err = 0;
	pd->pending_protective = false;
	pd->last_failed_cap = UINT32_MAX;
	if (trace_levels) {
		absolutetime_to_nanoseconds(done, &ns);
		annibale_tl("tl: cf %u %u %u at %llu t%u w%u o%u\n", d, i, pd->khz[i] / 1000, ns / 1000,
		    boosts & 1, (boosts >> 1) & 1, (boosts >> 2) & 1);
	}
	return true;
}

/*
 * Periodic staggered observation GET in mode 1/3 (and post-fault verification GET).
 * Never chases lower firmware levels (e.g. LMh), but immediately requests a protective SET
 * if hardware reads back above the active cap.
 */
static void
perf_observe_get(uint32_t d, uint64_t now, uint32_t boosts)
{
	__typeof__(perf_domain[0]) *pd = &perf_domain[d];
	uint32_t idx = 0, key = 0;
	int32_t status = 0;
	enum scmi_readback_kind kind;

	if (!pd->ours || !pd->known || !pd->table_valid) {
		return;
	}
	kind = perf_read_level_ex(d, &idx, &key, &status, false);
	pd->rb_at = mach_absolute_time();
	pd->rb_key = key;
	if (kind != SCMI_RB_OK) {
		pd->get_fail++;
		pd->rb_valid = false;
		if (kind == SCMI_RB_UNKNOWN_KEY || kind == SCMI_RB_SHORT) {
			pd->accepted_valid = false;
		}
		pd->last_err = status != 0 ? status : -105;
		return;
	}
	pd->get_ok++;
	pd->rb_valid = true;
	pd->rb_index = idx;
	if (!pd->accepted_valid) {
		pd->now = idx;
		if (idx > pd->cap) {
			/* Hardware is still above cap: enforce protective SET before marking accepted. */
			pd->get_mismatch_high++;
			pd->pending_protective = true;
			(void)perf_go(d, MIN(pd->target, pd->cap), now, boosts, true);
		} else {
			pd->accepted_valid = true;
			pd->pending_protective = false;
			pd->last_failed_cap = UINT32_MAX;
		}
		return;
	}
	if (idx > pd->cap) {
		pd->get_mismatch_high++;
		(void)perf_go(d, MIN(pd->target, pd->cap), now, boosts, true);
	} else if (idx < pd->now) {
		pd->get_mismatch_low++;
	}
}
