/*
 * TSENS temperature sampling, per-channel CAS cache, missing-sample streak tracking,
 * and 88-byte read-only thermal snapshot publication for annibale_cpufreq.c (which includes this).
 */

_Static_assert(sizeof(struct annibale_thermal_snapshot_v1) == 88, "thermal snapshot v1 size");
_Static_assert(offsetof(struct annibale_thermal_snapshot_v1, version) == 0, "version offset");
_Static_assert(offsetof(struct annibale_thermal_snapshot_v1, size) == 4, "size offset");
_Static_assert(offsetof(struct annibale_thermal_snapshot_v1, sequence) == 8, "sequence offset");
_Static_assert(offsetof(struct annibale_thermal_snapshot_v1, captured_at) == 16, "captured_at offset");
_Static_assert(offsetof(struct annibale_thermal_snapshot_v1, peak_at) == 24, "peak_at offset");
_Static_assert(offsetof(struct annibale_thermal_snapshot_v1, peak_deci_c) == 48, "peak_deci_c offset");
_Static_assert(offsetof(struct annibale_thermal_snapshot_v1, valid_groups) == 60, "valid_groups offset");
_Static_assert(offsetof(struct annibale_thermal_snapshot_v1, raw_mask) == 64, "raw_mask offset");
_Static_assert(offsetof(struct annibale_thermal_snapshot_v1, cached_mask) == 76, "cached_mask offset");

struct tsens_masks {
	uint32_t raw;
	uint32_t cached;
	uint32_t expired;
};

struct tsens_sample_out {
	int32_t  peak_deci_c;
	uint64_t peak_at;
	uint32_t raw_mask;
	uint32_t cached_mask;
	uint32_t expired_mask;
	bool     valid;
	bool     peak_is_raw;
};

/*
 * Packed 64-bit per-channel cache: upper 48 bits hold (sample_ms + 1) so 0 unambiguously
 * means unseen even at t=0 ms with 0.0 C; lower 16 bits hold signed tenths of a degree.
 * Updated with a monotonic-timestamp CAS so concurrent governor and GPU-submit callers never
 * overwrite a fresher sample with an older one.
 */
static uint64_t tsens_seen[TSENS_GROUPS][TSENS_SENSORS];

static LCK_GRP_DECLARE(thermal_snap_lck_grp, "annibale-thermal-snap");
static LCK_MTX_DECLARE(thermal_snap_lck, &thermal_snap_lck_grp);
static struct annibale_thermal_snapshot_v1 thermal_snap;
static bool thermal_snap_enabled;

/*
 * P12 read-only TSENS TM diagnostic cache (groups 0..2, already mapped in tsens_base[]).
 * Strictly excludes write/CLEAR offsets (+0x0c, +0x18). Sampled at boot and every 30 s
 * window by the governor; sysctl kern.annibale.tsens_diag reads only this cached snapshot.
 */
#define TSENS_TM_INT_EN         0x04u
#define TSENS_TM_UPLOW_STATUS   0x08u
#define TSENS_TM_UPLOW_MASK     0x10u
#define TSENS_TM_CRIT_STATUS    0x14u
#define TSENS_TM_CRIT_MASK      0x1cu
#define TSENS_TM_UPLOW_THRESH(n) (0x20u + 4u * (n))
#define TSENS_TM_CRIT_THRESH(n)  (0x60u + 4u * (n))
#define TSENS_TM_TRDY           0xe4u
#define TSENS_TM_WDOG_LOG       0x13cu
#define TSENS_STATUS_HIT_SHIFT  17u
#define TSENS_STATUS_HIT_MASK   0x7u

struct tsens_group_diag {
	uint32_t trdy;
	uint32_t int_en;
	uint32_t uplow_status;
	uint32_t uplow_mask;
	uint32_t crit_status;
	uint32_t crit_mask;
	uint32_t wdog_log;
	uint32_t hit_bits;
	int32_t  crit_min_tenths;
	int32_t  crit_max_tenths;
	uint32_t crit_valid_count;
	bool     mapped;
};

static struct tsens_group_diag tsens_diag_cache[TSENS_GROUPS];
static uint32_t tsens_diag_seq;

static void
tsens_diag_capture(void)
{
	struct tsens_group_diag local[TSENS_GROUPS];

	bzero(local, sizeof(local));
	for (unsigned g = 0; g < TSENS_GROUPS; g++) {
		vm_offset_t base = tsens_base[g];
		int32_t cmin = NO_READING, cmax = NO_READING;
		uint32_t ccnt = 0;

		if (base == 0) {
			continue;
		}
		local[g].mapped = true;
		local[g].trdy = *(volatile uint32_t *)(base + TSENS_TM_TRDY);
		local[g].int_en = *(volatile uint32_t *)(base + TSENS_TM_INT_EN);
		local[g].uplow_status = *(volatile uint32_t *)(base + TSENS_TM_UPLOW_STATUS);
		local[g].uplow_mask = *(volatile uint32_t *)(base + TSENS_TM_UPLOW_MASK);
		local[g].crit_status = *(volatile uint32_t *)(base + TSENS_TM_CRIT_STATUS);
		local[g].crit_mask = *(volatile uint32_t *)(base + TSENS_TM_CRIT_MASK);
		local[g].wdog_log = *(volatile uint32_t *)(base + TSENS_TM_WDOG_LOG) & 0xffu;
		for (uint32_t s = tsens_groups[g].first; s <= tsens_groups[g].last; s++) {
			uint32_t raw = *(volatile uint32_t *)(base + TSENS_TM_CRIT_THRESH(s));
			uint32_t st = *(volatile uint32_t *)(base + TSENS_STATUS(s));
			int32_t ct = (int32_t)(raw << 20) >> 20;

			local[g].hit_bits |= (st >> TSENS_STATUS_HIT_SHIFT) & TSENS_STATUS_HIT_MASK;
			if (raw != 0 && raw != 0xffffffffu) {
				cmin = ccnt == 0 ? ct : MIN(cmin, ct);
				cmax = ccnt == 0 ? ct : MAX(cmax, ct);
				ccnt++;
			}
		}
		local[g].crit_min_tenths = cmin;
		local[g].crit_max_tenths = cmax;
		local[g].crit_valid_count = ccnt;
	}
	lck_mtx_lock(&thermal_snap_lck);
	memcpy(tsens_diag_cache, local, sizeof(local));
	tsens_diag_seq++;
	lck_mtx_unlock(&thermal_snap_lck);
}

static int
tsens_diag_sysctl SYSCTL_HANDLER_ARGS
{
	struct tsens_group_diag snap[TSENS_GROUPS];
	uint32_t seq;
	char text[640];
	int at = 0;

	lck_mtx_lock(&thermal_snap_lck);
	memcpy(snap, tsens_diag_cache, sizeof(snap));
	seq = tsens_diag_seq;
	lck_mtx_unlock(&thermal_snap_lck);

	if (seq == 0) {
		return SYSCTL_OUT(req, "unavailable", sizeof("unavailable"));
	}
	at = snprintf(text, sizeof(text), "seq=%u", seq);
	for (unsigned g = 0; g < TSENS_GROUPS && at < (int)sizeof(text) - 1; g++) {
		const struct tsens_group_diag *d = &snap[g];
		int n;

		if (!d->mapped) {
			n = snprintf(text + at, sizeof(text) - (size_t)at, " g%u=unmapped", g);
		} else if (d->crit_valid_count > 0) {
			uint32_t min_mag = d->crit_min_tenths < 0 ? (uint32_t)(-d->crit_min_tenths) : (uint32_t)d->crit_min_tenths;
			uint32_t max_mag = d->crit_max_tenths < 0 ? (uint32_t)(-d->crit_max_tenths) : (uint32_t)d->crit_max_tenths;

			n = snprintf(text + at, sizeof(text) - (size_t)at,
			    " g%u(trdy=%#x en=%#x cs=%#x cm=%#x us=%#x um=%#x wdog=%u cc=%u wlog=%#x hit=%#x crit=%s%u.%u..%s%u.%uC/%u)",
			    g, d->trdy & 1u, d->int_en & 7u, d->crit_status & 0xffffu, d->crit_mask & 0xffffu,
			    d->uplow_status, d->uplow_mask, (d->crit_status >> 31) & 1u, (d->crit_status >> 30) & 1u,
			    d->wdog_log & 0xffu, d->hit_bits & TSENS_STATUS_HIT_MASK,
			    d->crit_min_tenths < 0 ? "-" : "", min_mag / 10u, min_mag % 10u,
			    d->crit_max_tenths < 0 ? "-" : "", max_mag / 10u, max_mag % 10u,
			    d->crit_valid_count);
		} else {
			n = snprintf(text + at, sizeof(text) - (size_t)at,
			    " g%u(trdy=%#x en=%#x cs=%#x cm=%#x us=%#x um=%#x wdog=%u cc=%u wlog=%#x hit=%#x crit=none)",
			    g, d->trdy & 1u, d->int_en & 7u, d->crit_status & 0xffffu, d->crit_mask & 0xffffu,
			    d->uplow_status, d->uplow_mask, (d->crit_status >> 31) & 1u, (d->crit_status >> 30) & 1u,
			    d->wdog_log & 0xffu, d->hit_bits & TSENS_STATUS_HIT_MASK);
		}
		if (n > 0) {
			at = MIN(at + n, (int)sizeof(text) - 1);
		}
	}
	return SYSCTL_OUT(req, text, (size_t)at + 1u);
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, tsens_diag, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, tsens_diag_sysctl, "A", "Cached read-only TSENS TM critical/uplow threshold and status snapshot");

static inline uint64_t
tsens_abs_to_ms(uint64_t abs_ticks)
{
	uint64_t ns = 0;

	absolutetime_to_nanoseconds(abs_ticks, &ns);
	return (ns / NSEC_PER_MSEC) & 0xffffffffffffULL;
}

static inline bool
tsens_ms_to_abs(uint64_t ms, uint64_t *abs_out)
{
	if (ms > UINT64_MAX / NSEC_PER_MSEC) {
		return false;
	}
	nanoseconds_to_absolutetime(ms * NSEC_PER_MSEC, abs_out);
	return true;
}

static inline void
tsens_cache_store_monotonic(unsigned group, uint32_t s, uint64_t stamp, int32_t t)
{
	uint64_t desired = (stamp << 16) | (uint16_t)(int16_t)t;
	uint64_t cur = os_atomic_load(&tsens_seen[group][s], relaxed);

	while (cur == 0 || (cur >> 16) <= stamp) {
		if (os_atomic_cmpxchg(&tsens_seen[group][s], cur, desired, relaxed)) {
			break;
		}
		cur = os_atomic_load(&tsens_seen[group][s], relaxed);
	}
}

/* Deterministic peak tie-breaking: higher temp, then raw over cached, then newer timestamp, then smaller index. */
static inline bool
tsens_peak_better(bool have, int32_t best_t, bool best_raw, uint64_t best_at,
    int32_t t, bool is_raw, uint64_t sample_at)
{
	if (!have) {
		return true;
	}
	if (t != best_t) {
		return t > best_t;
	}
	if (is_raw != best_raw) {
		return is_raw;
	}
	if (sample_at != best_at) {
		return sample_at > best_at;
	}
	return false;
}

static bool
tsens_scan_group(unsigned group, uint64_t now, struct tsens_sample_out *out, int32_t *per)
{
	uint64_t now_ms, now_stamp;
	bool any = false, best_raw = false;
	int32_t best_t = NO_READING;
	uint64_t best_at = 0;
	struct tsens_sample_out res = { .peak_deci_c = NO_READING };

	if (per != NULL) {
		for (uint32_t s = 0; s < TSENS_SENSORS; s++) {
			per[s] = NO_READING;
		}
	}
	if (group >= TSENS_GROUPS || tsens_base[group] == 0) {
		if (out != NULL) {
			*out = res;
		}
		return false;
	}
	now_ms = tsens_abs_to_ms(now);
	now_stamp = now_ms + 1ULL;

	for (uint32_t s = tsens_groups[group].first; s <= tsens_groups[group].last; s++) {
		uint32_t status = *(volatile uint32_t *)(tsens_base[group] + TSENS_STATUS(s));
		uint64_t seen = os_atomic_load(&tsens_seen[group][s], relaxed);
		int32_t t = (int32_t)(status << 20) >> 20;
		bool is_raw = false;
		uint64_t sample_at = 0;

		if (status & TSENS_VALID) {
			is_raw = true;
			sample_at = now;
			res.raw_mask |= 1u << s;
			tsens_cache_store_monotonic(group, s, now_stamp, t);
		} else if (seen == 0) {
			continue;
		} else {
			uint64_t seen_stamp = seen >> 16;
			uint64_t ref_stamp = now_stamp;

			if (seen_stamp > ref_stamp) {
				/* Re-sample once in case another CPU stored a fresher sample while we were preempted. */
				uint64_t fresh_stamp = tsens_abs_to_ms(mach_absolute_time()) + 1ULL;
				if (seen_stamp > fresh_stamp) {
					res.expired_mask |= 1u << s;
					continue;
				}
				ref_stamp = fresh_stamp;
			}
			if (ref_stamp - seen_stamp > TSENS_STALE_MS) {
				res.expired_mask |= 1u << s;
				continue;
			}
			if (!tsens_ms_to_abs(seen_stamp - 1ULL, &sample_at)) {
				res.expired_mask |= 1u << s;
				continue;
			}
			t = (int16_t)(uint16_t)seen;
			res.cached_mask |= 1u << s;
		}
		if (per != NULL) {
			per[s] = t;
		}
		if (tsens_peak_better(any, best_t, best_raw, best_at, t, is_raw, sample_at)) {
			any = true;
			best_t = t;
			best_raw = is_raw;
			best_at = sample_at;
		}
	}
	res.valid = any;
	res.peak_deci_c = any ? best_t : NO_READING;
	res.peak_at = any ? best_at : 0;
	res.peak_is_raw = best_raw;
	if (out != NULL) {
		*out = res;
	}
	return any;
}

static bool
tsens_hottest(unsigned group, int32_t *tenths, int32_t *per, struct tsens_masks *masks)
{
	struct tsens_sample_out out;
	bool ok = tsens_scan_group(group, mach_absolute_time(), &out, per);

	if (ok && tenths != NULL) {
		*tenths = out.peak_deci_c;
	}
	if (masks != NULL) {
		masks->raw = out.raw_mask;
		masks->cached = out.cached_mask;
		masks->expired = out.expired_mask;
	}
	return ok;
}

/* For adreno8_speed_tick(): the GPU group, mapped only with cpufreq=N, sharing the exact 200 ms cache. */
bool
annibale_gpu_temperature(int32_t *tenths)
{
	return tsens_base[TSENS_GPU] != 0 && tsens_hottest(TSENS_GPU, tenths, NULL, NULL);
}

static int
temperatures(char *line, size_t size)
{
	int at = 0;

	line[0] = 0;
	for (unsigned g = 0; g < TSENS_GROUPS && at < (int)size; g++) {
		int32_t t = 0;

		at += tsens_hottest(g, &t, NULL, NULL) ?
		    snprintf(line + at, size - at, "%s%s %d.%d C", g ? ", " : "", tsens_groups[g].name,
		    t / 10, (t < 0 ? -t : t) % 10) :
		    snprintf(line + at, size - at, "%s%s no reading", g ? ", " : "", tsens_groups[g].name);
	}
	return at;
}

/* Update per-sensor continuous missing-sample streaks; open gaps survive across 30 s window boundaries. */
static void
tsens_track_gaps(uint32_t d, uint64_t now, uint32_t raw_mask)
{
	__typeof__(perf_domain[0]) *pd = &perf_domain[d];
	uint64_t stamp = tsens_abs_to_ms(now) + 1ULL;

	for (uint32_t s = tsens_groups[d].first; s <= tsens_groups[d].last; s++) {
		if (raw_mask & (1u << s)) {
			if (pd->gap_start_stamp[s] != 0) {
				uint64_t gap = stamp >= pd->gap_start_stamp[s] ? stamp - pd->gap_start_stamp[s] : 0;
				uint32_t gap32 = gap > UINT32_MAX ? UINT32_MAX : (uint32_t)gap;
				pd->gap_max_ms = MAX(pd->gap_max_ms, gap32);
				pd->gap_start_stamp[s] = 0;
			}
		} else {
			if (pd->gap_start_stamp[s] == 0) {
				pd->gap_start_stamp[s] = stamp;
				pd->gap_events++;
			} else {
				uint64_t gap = stamp >= pd->gap_start_stamp[s] ? stamp - pd->gap_start_stamp[s] : 0;
				uint32_t gap32 = gap > UINT32_MAX ? UINT32_MAX : (uint32_t)gap;
				pd->gap_max_ms = MAX(pd->gap_max_ms, gap32);
			}
		}
	}
}

static void
thermal_snapshot_publish(uint64_t captured_at, const struct tsens_sample_out samples[TSENS_GROUPS])
{
	struct annibale_thermal_snapshot_v1 next = {
		.version = ANNIBALE_THERMAL_SNAPSHOT_VERSION,
		.size = (uint32_t)sizeof(struct annibale_thermal_snapshot_v1),
		.captured_at = captured_at,
	};

	for (unsigned g = 0; g < TSENS_GROUPS; g++) {
		next.raw_mask[g] = samples[g].raw_mask;
		next.cached_mask[g] = samples[g].cached_mask;
		if (samples[g].valid) {
			next.valid_groups |= 1u << g;
			next.peak_at[g] = samples[g].peak_at;
			next.peak_deci_c[g] = samples[g].peak_deci_c;
		} else {
			next.peak_at[g] = 0;
			next.peak_deci_c[g] = 0;
		}
	}
	lck_mtx_lock(&thermal_snap_lck);
	next.sequence = thermal_snap.sequence + 1ULL;
	thermal_snap = next;
	lck_mtx_unlock(&thermal_snap_lck);
}

static void
thermal_snapshot_reset(bool enabled)
{
	lck_mtx_lock(&thermal_snap_lck);
	bzero(&thermal_snap, sizeof(thermal_snap));
	thermal_snap_enabled = enabled;
	lck_mtx_unlock(&thermal_snap_lck);
}

/* Read-only ioctl handler backing ANNIBALE_SENSORS_GET_THERMAL_V1; never touches MMIO or cache. */
int
annibale_cpufreq_thermal_snapshot(struct annibale_thermal_snapshot_v1 *out)
{
	int err = 0;

	if (out == NULL) {
		return EINVAL;
	}
	lck_mtx_lock(&thermal_snap_lck);
	if (!thermal_snap_enabled) {
		err = ENOTTY;
	} else if (thermal_snap.sequence == 0) {
		err = EAGAIN;
	} else {
		*out = thermal_snap;
	}
	lck_mtx_unlock(&thermal_snap_lck);
	return err;
}
