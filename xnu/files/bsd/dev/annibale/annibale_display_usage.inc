/*
 * Display power requested by iOS, not unlock time, measured panel state
 * or per-app activity. The first request establishes a baseline. No timer,
 * persistent identifiers, calendar time or dependency on battery samples.
 * Included after annibale_battery_usage.inc for its boot clock and bounds.
 */
struct display_usage_hour {
	uint64_t hour;
	uint32_t known_ms, on_ms;
};

struct display_usage_history {
	struct display_usage_hour rows[USAGE_HOURS];
	uint64_t ms;
	bool known, on;
};

static struct display_usage_history display_history;
static LCK_MTX_DECLARE(display_usage_lock, &pmic_glink_lck_grp);

/* Cap work at one ring, even if a single request lasts several days.
 * Use half-open intervals: no part of an exact boundary belongs to both. */
static void
display_usage_advance(struct display_usage_history *h, uint64_t now)
{
	if (now < h->ms) {
		memset(h, 0, sizeof(*h));
	}
	uint64_t current = now / USAGE_HOUR_MS;
	uint64_t earliest = current >= USAGE_HOURS ? (current - USAGE_HOURS + 1) * USAGE_HOUR_MS : 0;
	uint64_t at = h->ms < earliest ? earliest : h->ms;
	while (h->known && at < now) {
		uint64_t hour = at / USAGE_HOUR_MS;
		uint64_t end = (hour + 1) * USAGE_HOUR_MS;
		if (end > now) {
			end = now;
		}
		struct display_usage_hour *row = &h->rows[hour % USAGE_HOURS];
		if (row->hour != hour) {
			*row = (struct display_usage_hour){ .hour = hour };
		}
		row->known_ms += (uint32_t)(end - at);
		if (h->on) {
			row->on_ms += (uint32_t)(end - at);
		}
		at = end;
	}
	h->ms = now;
}

/* Called from selector 12. Lock order: framebuffer -> display_usage_lock.
 * Never call back into IOKit or the gauge. A failed resume opens a gap. */
void
annibale_display_request(int state)
{
	lck_mtx_lock(&display_usage_lock);
	display_usage_advance(&display_history, battery_usage_ms());
	display_history.known = state == 0 || state == 1;
	display_history.on = state == 1;
	lck_mtx_unlock(&display_usage_lock);
}

/* Include the open request up to this frame, leaving history untouched.
 * Called under fLock. A contended counter is unavailable for this refresh. */
uint32_t
annibale_display_totals(uint32_t *on_ms)
{
	uint32_t known = 0;
	*on_ms = 0;
	if (!lck_mtx_try_lock(&display_usage_lock)) {
		return 0;
	}
	struct display_usage_history view = display_history;
	uint64_t now = battery_usage_ms();
	lck_mtx_unlock(&display_usage_lock);
	display_usage_advance(&view, now);
	uint64_t current = now / USAGE_HOUR_MS;
	for (unsigned i = 0; i < USAGE_HOURS; ++i) {
		const struct display_usage_hour *row = &view.rows[i];
		if (row->hour <= current && current - row->hour < USAGE_HOURS) {
			known += row->known_ms;
			*on_ms += row->on_ms;
		}
	}
	return known;
}

static int
display_usage_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2,
    struct sysctl_req *req)
{
	char *text = kalloc_data(USAGE_TEXT_SIZE, Z_WAITOK);
	if (text == NULL) {
		return ENOMEM;
	}
	/* A reader must not split an interval in the live history. */
	lck_mtx_lock(&display_usage_lock);
	struct display_usage_history view = display_history;
	uint64_t now = battery_usage_ms();
	lck_mtx_unlock(&display_usage_lock);
	display_usage_advance(&view, now);

	size_t n = scnprintf(text, USAGE_TEXT_SIZE, "boot_hour known_ms requested_on_ms\n");
	uint64_t current = now / USAGE_HOUR_MS;
	uint64_t first = current >= USAGE_HOURS ? current - USAGE_HOURS + 1 : 0;
	for (uint64_t hour = first; hour <= current; ++hour) {
		const struct display_usage_hour *row = &view.rows[hour % USAGE_HOURS];
		if (row->hour == hour && row->known_ms) {
			n += scnprintf(text + n, USAGE_TEXT_SIZE - n, "%llu %u %u\n",
			    (unsigned long long)hour, row->known_ms, row->on_ms);
		}
	}
	int error = SYSCTL_OUT(req, text, n + 1);
	kfree_data(text, USAGE_TEXT_SIZE);
	return error;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, display_usage, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, display_usage_sysctl, "A", "Display power requests by boot hour, excluding unknown intervals");
