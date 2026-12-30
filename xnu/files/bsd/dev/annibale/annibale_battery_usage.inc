/*
 * Included by annibale_battery_power.inc. Keep the current boot hour and its
 * 23 predecessors in RAM. No timer, additional gauge command, DSP query or
 * disk trace. This is measured discharge coverage, not app attribution.
 */
#define USAGE_HOURS 24
#define USAGE_HOUR_MS 3600000ULL
/* Covers 30 s screen-off resting poll cadence (SAMPLE_REST_MS) plus jitter. */
#define USAGE_GAP_MS 35000
#define USAGE_TEXT_SIZE (128 + USAGE_HOURS * 80)

struct battery_usage_hour {
	uint64_t hour;
	uint64_t covered_ms;
	uint64_t twice_ua_ms;
	uint64_t twice_uw_ms;
};

static struct {
	struct battery_usage_hour rows[USAGE_HOURS];
	uint64_t ms, ua, uw;
	bool valid;
} discharge;

static uint64_t
battery_usage_ms(void)
{
	uint64_t ns;

	absolutetime_to_nanoseconds(mach_continuous_time(), &ns);
	return ns / NSEC_PER_MSEC;
}

/* Twice the integral from 0 to part, interpolating the endpoints of span.
 * Use 128-bit intermediate arithmetic so wide resting spans (up to USAGE_GAP_MS)
 * at max gauge power never overflow before dividing by span. */
static uint64_t
battery_usage_prefix(uint64_t a, uint64_t b, uint64_t span, uint64_t part)
{
	__uint128_t num = ((__uint128_t)2 * a * (span - part) + (__uint128_t)(a + b) * part) * part;
	return (uint64_t)(num / span);
}

/* Called by the battery thread, including a break on a failed or partial read.
 * Only count consecutive unplugged, non-charging samples. Do not extrapolate
 * across an unobserved sleep, a supply transition or a missed reading. */
static void
battery_usage_sample(const struct annibale_battery_state *s)
{
	uint64_t now = battery_usage_ms();
	bool valid = s != NULL && !s->external && s->status == 2 &&
	    s->current_ua <= 0 && s->current_ua >= -32768000 &&
	    s->voltage_uv >= 2500000 && s->voltage_uv <= 5000000;
	uint64_t ua = valid ? (uint64_t)-s->current_ua : 0;
	uint64_t uw = valid ? ua * (uint64_t)s->voltage_uv / 1000000 : 0;

	lck_mtx_lock(&battery_power_lock);
	if (now < discharge.ms) {
		memset(&discharge, 0, sizeof(discharge));
	}
	uint64_t span = now - discharge.ms;
	if (valid && discharge.valid && span != 0 && span <= USAGE_GAP_MS) {
		uint64_t hour = discharge.ms / USAGE_HOUR_MS;
		uint64_t part = (hour + 1) * USAGE_HOUR_MS - discharge.ms;
		if (part > span) {
			part = span;
		}
		uint64_t q = battery_usage_prefix(discharge.ua, ua, span, part);
		uint64_t e = battery_usage_prefix(discharge.uw, uw, span, part);
		struct battery_usage_hour *row = &discharge.rows[hour % USAGE_HOURS];
		if (row->hour != hour) {
			*row = (struct battery_usage_hour){ .hour = hour };
		}
		row->covered_ms += part;
		row->twice_ua_ms += q;
		row->twice_uw_ms += e;
		if (part < span) {
			/* The remainder is the first contribution to the next hour. */
			discharge.rows[(hour + 1) % USAGE_HOURS] = (struct battery_usage_hour){
				.hour = hour + 1, .covered_ms = span - part,
				.twice_ua_ms = (discharge.ua + ua) * span - q,
				.twice_uw_ms = (discharge.uw + uw) * span - e,
			};
		}
	}
	discharge.ms = now;
	discharge.ua = ua;
	discharge.uw = uw;
	discharge.valid = valid;
	lck_mtx_unlock(&battery_power_lock);
}

static uint32_t
battery_usage_round(uint64_t twice_integral)
{
	return (uint32_t)((twice_integral + USAGE_HOUR_MS) / (2 * USAGE_HOUR_MS));
}

/* The optional framebuffer page must never wait for the capture report or
 * access the bus. Use the identical rounded rows as battery_test. Even at
 * 32768 mA and 5 V, 24 hours sum to at most 3932160000 uWh. */
uint32_t
annibale_discharge_totals(uint32_t *uah, uint32_t *uwh)
{
	uint32_t covered = 0;
	*uah = *uwh = 0;
	if (!lck_mtx_try_lock(&battery_power_lock)) {
		return 0;
	}
	uint64_t current = battery_usage_ms() / USAGE_HOUR_MS;
	for (unsigned i = 0; i < USAGE_HOURS; ++i) {
		const struct battery_usage_hour *row = &discharge.rows[i];
		if (row->hour > current || current - row->hour >= USAGE_HOURS || !row->covered_ms) {
			continue;
		}
		covered += (uint32_t)row->covered_ms;
		*uah += battery_usage_round(row->twice_ua_ms);
		*uwh += battery_usage_round(row->twice_uw_ms);
	}
	lck_mtx_unlock(&battery_power_lock);
	return covered;
}

static int
battery_usage_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2,
    struct sysctl_req *req)
{
	char *text = kalloc_data(USAGE_TEXT_SIZE, Z_WAITOK);
	if (text == NULL) {
		return ENOMEM;
	}
	size_t used = scnprintf(text, USAGE_TEXT_SIZE, "boot_hour covered_ms discharge_uAh discharge_uWh\n");

	lck_mtx_lock(&battery_power_lock);
	uint64_t current = battery_usage_ms() / USAGE_HOUR_MS;
	uint64_t first = current >= USAGE_HOURS ? current - USAGE_HOURS + 1 : 0;
	for (uint64_t hour = first; hour <= current; hour++) {
		const struct battery_usage_hour *row = &discharge.rows[hour % USAGE_HOURS];
		if (row->hour != hour || row->covered_ms == 0) {
			continue;
		}
		used += scnprintf(text + used, USAGE_TEXT_SIZE - used, "%llu %llu %llu %llu\n",
		    (unsigned long long)hour, (unsigned long long)row->covered_ms,
		    (unsigned long long)battery_usage_round(row->twice_ua_ms),
		    (unsigned long long)battery_usage_round(row->twice_uw_ms));
	}
	lck_mtx_unlock(&battery_power_lock);
	int error = SYSCTL_OUT(req, text, used + 1);
	kfree_data(text, USAGE_TEXT_SIZE);
	return error;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, battery_usage, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, battery_usage_sysctl, "A", "Observed battery discharge per boot hour; uncovered time excluded");
