/* Standard BQ27Z561 reads on the battery thread's existing GPIO bus window. */
/*
 * One of the gauge's words, read once more when it comes as 0xffff: now and then a read of these pins
 * returns sixteen high data bits from a gauge that acknowledged. Of the words read here only Current(),
 * AverageCurrent() and CycleCount() can be 0xffff (SLUUBO7 13.1).
 */
static bool
gauge_word(uint8_t reg, uint16_t *value)
{
	if (!read_word(reg, value)) {
		return false;
	}
	if (*value != 0xffff) {
		return true;
	}
	gauge_ffff++;
	return read_word(reg, value);
}

/* RemainingCapacity(), FullChargeCapacity() and DesignCapacity() are 0..32767 mAh (SLUUBO7 13.1). */
#define GAUGE_MAH_MAX           32767

static bool
gauge_values_valid(const uint16_t *values)
{
	if (values[0] > 100 || values[1] < 2500 || values[1] > 5000 ||
	    values[3] < 2331 || values[3] > 3582 ||
	    values[4] > GAUGE_MAH_MAX || values[5] > GAUGE_MAH_MAX || values[6] > GAUGE_MAH_MAX) {
		return false;
	}
	/* RSOC is the integer percentage of full capacity (SLUUBO7 table 13-1).
	 * These are separate bus reads. Reject contradictory empty/full endpoints
	 * and let the normal bus retry take a fresh sample, not a guessed SOC.
	 * Allow a sub-percent remainder at RSOC 0 and rounding at the 97% knee. */
	if (values[5] == 0) {
		/* No denominator: an empty endpoint cannot be inferred while
		 * there is positive remaining charge. Wait for a coherent pair. */
		return values[0] != 0 || values[4] == 0;
	}
	/* A positive FCC that rounds to zero percent of design is not a
	 * usable denominator, even if the remaining word was torn with it. */
	if (values[5] * 200u < values[6]) {
		return false;
	}
	uint32_t raw = values[4] * 10000u / values[5];
	if (raw > 10100u || (raw == 0 && values[0] != 0) || (raw >= 100 && values[0] == 0) ||
	    (values[0] * 100u >= SHOWN_FULL_RAW && raw + 100u < SHOWN_FULL_RAW) ||
	    (raw >= SHOWN_FULL_RAW && (values[0] + 1u) * 100u < SHOWN_FULL_RAW)) {
		return false;
	}
	return true;
}

/*
 * TI SLUUBO7, table 13-1 and section 13.1.19: StateOfHealth() at 0x2e/2f is a
 * read-only word, 0..100 percent. This is the gauge's SOH, not an iOS health
 * estimate, a charge limit or the displayed state of charge.
 */
static int battery_soh_percent = -1;
SYSCTL_INT(_kern_annibale, OID_AUTO, battery_soh_percent, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_soh_percent, 0, "BQ27Z561 StateOfHealth in percent (0..100, -1 if unavailable)");

int
annibale_battery_soh(void)
{
	return __atomic_load_n(&battery_soh_percent, __ATOMIC_RELAXED);
}

/* No wakeups of its own. Read at most hourly on success; a failed command
 * backs off from one minute to one hour. Never change the primary read count
 * or invoke the QBG fallback for a missing optional word. */
static void
gauge_health(const uint16_t *values, bool complete)
{
	static uint64_t due;
	static unsigned retry_seconds = 60;
	uint64_t now = mach_absolute_time(), delay = 0;
	uint16_t raw = 0;
	unsigned seconds;

	if (now < due) {
		return;
	}
	if (!complete || !gauge_values_valid(values)) {
		__atomic_store_n(&battery_soh_percent, -1, __ATOMIC_RELAXED);
		return;
	}
	if (gauge_word(0x2e, &raw) && raw <= 100) {
		__atomic_store_n(&battery_soh_percent, (int)raw, __ATOMIC_RELAXED);
		seconds = 3600;
		retry_seconds = 60;
	} else {
		__atomic_store_n(&battery_soh_percent, -1, __ATOMIC_RELAXED);
		seconds = retry_seconds;
		retry_seconds = retry_seconds >= 1800 ? 3600 : retry_seconds * 2;
	}
	nanoseconds_to_absolutetime((uint64_t)seconds * NSEC_PER_SEC, &delay);
	due = now + delay;
}
