/*
 * Monotonic state-duration accounting and 30 s window reporting for annibale_cpufreq.c
 * (which includes this). Keeps existing parser-compatible report lines while reserving
 * suffix room so 16-gear histograms never truncate the hottest reading, and adds per-domain
 * thermal-domain accounting lines bounded strictly under REPORT_LINE (256 bytes).
 */

/*
 * Append to line[at] and say where the line ends now. snprintf returns the length the text wanted,
 * not the length that fitted, so an append to a full line has to be clamped here rather than handed
 * to the next one as a size.
 */
static int
catf(char *line, int at, size_t size, const char *format, ...) __printflike(4, 5);

static int
catf(char *line, int at, size_t size, const char *format, ...)
{
	va_list ap;
	int wanted;

	if (at < 0) {
		return 0;
	}
	if ((size_t)at >= size - 1) {
		return at;
	}
	va_start(ap, format);
	wanted = vsnprintf(line + at, size - at, format, ap);
	va_end(ap);
	return wanted < 0 ? at : MIN(at + wanted, (int)size - 1);
}

#define REPORT_LINE             256
#define REPORT_SUFFIX_RESERVE   92      /* reserves space for "; N changes, N us each; N times at the limit; hottest X.Y C" */

struct thermal_sources_domain_snap {
	uint64_t load_ms, touch_ms, wi_ms, overrun_ms, rush_ms;
	uint64_t hot_touch_ms, hot_wi_ms, hot_overrun_ms, hot_rush_ms;
	bool     valid;
};

struct thermal_sources_snap {
	uint32_t                           win;
	struct thermal_sources_domain_snap dom[PERF_DOMAINS];
};

static struct thermal_sources_snap thermal_sources_cache;

static int
thermal_sources_sysctl SYSCTL_HANDLER_ARGS
{
	struct thermal_sources_snap snap;
	char text[512];
	int at = 0;

	lck_mtx_lock(&thermal_snap_lck);
	snap = thermal_sources_cache;
	lck_mtx_unlock(&thermal_snap_lck);

	if (snap.win == 0) {
		return SYSCTL_OUT(req, "pending", sizeof("pending"));
	}
	at = snprintf(text, sizeof(text), "win=%u", snap.win);
	for (uint32_t d = 0; d < PERF_DOMAINS && at < (int)sizeof(text) - 1; d++) {
		const struct thermal_sources_domain_snap *s = &snap.dom[d];
		if (!s->valid) {
			at = catf(text, at, sizeof(text), " d%u=inactive", d);
			continue;
		}
		at = catf(text, at, sizeof(text),
		    " d%u(load=%llums touch=%llums wi=%llums ovr=%llums rush=%llums hot=%llu/%llu/%llu/%llums)",
		    d, (unsigned long long)s->load_ms, (unsigned long long)s->touch_ms,
		    (unsigned long long)s->wi_ms, (unsigned long long)s->overrun_ms,
		    (unsigned long long)s->rush_ms, (unsigned long long)s->hot_touch_ms,
		    (unsigned long long)s->hot_wi_ms, (unsigned long long)s->hot_overrun_ms,
		    (unsigned long long)s->hot_rush_ms);
	}
	return SYSCTL_OUT(req, text, (size_t)at + 1u);
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, thermal_sources, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, thermal_sources_sysctl, "A", "Last 30 s window P22 frequency-elevation and hot-tick attribution by source");

static void
perf_account_interval(uint32_t d, uint64_t now)
{
	__typeof__(perf_domain[0]) *pd = &perf_domain[d];
	uint64_t dt;

	if (pd->acct_since == 0 || now <= pd->acct_since) {
		pd->acct_since = now;
		return;
	}
	dt = now - pd->acct_since;
	pd->acct_since = now;
	if (!pd->table_valid || pd->now >= pd->count) {
		return;
	}
	if (governing) {
		if (pd->accepted_valid) {
			pd->at[pd->now] += dt;
		}
		pd->cap_active_abs += pd->cap < pd->ceiling ? dt : 0;
		pd->limited_abs += pd->request > pd->cap ? dt : 0;
		pd->unmet_abs += pd->accepted_valid && pd->now > pd->cap ? dt : 0;
		pd->unknown_abs += !pd->accepted_valid ? dt : 0;
		pd->src_load_abs += (pd->req_src_mask & REQ_SRC_LOAD) ? dt : 0;
		pd->src_touch_abs += (pd->req_src_mask & REQ_SRC_TOUCH) ? dt : 0;
		pd->src_wi_abs += (pd->req_src_mask & REQ_SRC_WI) ? dt : 0;
		pd->src_overrun_abs += (pd->req_src_mask & REQ_SRC_OVERRUN) ? dt : 0;
		pd->src_rush_abs += (pd->req_src_mask & REQ_SRC_RUSH) ? dt : 0;
		if (pd->hot) {
			pd->hot_touch_abs += (pd->req_src_mask & REQ_SRC_TOUCH) ? dt : 0;
			pd->hot_wi_abs += (pd->req_src_mask & REQ_SRC_WI) ? dt : 0;
			pd->hot_overrun_abs += (pd->req_src_mask & REQ_SRC_OVERRUN) ? dt : 0;
			pd->hot_rush_abs += (pd->req_src_mask & REQ_SRC_RUSH) ? dt : 0;
		}
	}
	pd->work += dt * pd->khz[pd->now];
}

static void
report(uint64_t span, uint64_t now)
{
	struct thermal_sources_snap src_snap;
	char line[REPORT_LINE];
	int at = 0;

	bzero(&src_snap, sizeof(src_snap));
	reports++;
	src_snap.win = reports;
	for (uint32_t d = 0; d < PERF_DOMAINS; d++) {
		__typeof__(perf_domain[0]) *pd = &perf_domain[d];
		uint64_t ns, hot_ns = 0, cap_ns = 0, lim_ns = 0, unmet_ns = 0, unk_ns = 0, rb_age_ns = 0;
		uint32_t seen = 0, swung = 0;

		if (!pd->ours || span == 0) {
			continue;
		}
		perf_account_interval(d, now);
		if (mode == 2 && pd->count != 0) {
			uint32_t level = 0;
			if (perf_read_level(d, &level)) {
				tell("cpufreq: SCMI domain %u: firmware level %u (%u kHz) at end of window %u\n",
				    d, pd->key[level], pd->khz[level], reports);
			}
		}
		if (!pd->known) {
			continue;
		}
		at = snprintf(line, sizeof(line), "cpufreq: domain %u in %llu s:", d, span / NSEC_PER_SEC);
		for (uint32_t i = 0; i < pd->count && at < (int)sizeof(line) - REPORT_SUFFIX_RESERVE; i++) {
			absolutetime_to_nanoseconds(pd->at[i], &ns);
			if (ns * 100 / span != 0) {
				at = catf(line, at, sizeof(line), " %u MHz %llu%%", pd->khz[i] / 1000, (unsigned long long)(ns * 100 / span));
			}
			pd->at[i] = 0;
		}
		for (uint32_t i = 0; i < pd->count; i++) {
			pd->at[i] = 0;
		}
		absolutetime_to_nanoseconds(pd->asking, &ns);
		if (governing) {
			at = catf(line, at, sizeof(line), "; %u changes, %llu us each; %u times at the limit; ", pd->changes,
			    pd->changes ? (unsigned long long)(ns / 1000 / pd->changes) : 0, pd->hot_entries);
		} else {
			at = catf(line, at, sizeof(line), " ");
		}
		if (pd->hottest == NO_READING) {
			at = catf(line, at, sizeof(line), "no reading");
		} else {
			at = catf(line, at, sizeof(line), "hottest %d.%d C", pd->hottest / 10,
			    (pd->hottest < 0 ? -pd->hottest : pd->hottest) % 10);
		}
		printf("%s\n", line);

		at = snprintf(line, sizeof(line), "cpufreq: domain %u window %u: ", d, reports);
		if (pd->coolest == NO_READING) {
			at = catf(line, at, sizeof(line), "no reading");
		} else {
			at = catf(line, at, sizeof(line), "coolest %d.%d C", pd->coolest / 10,
			    (pd->coolest < 0 ? -pd->coolest : pd->coolest) % 10);
		}
		at = catf(line, at, sizeof(line), "; %u by temperature, %u without a reading; %u ticks, sensor sets changed %u",
		    pd->hot_by_temp, pd->hot_by_no_reading, pd->ticks, pd->mask_changes);
		for (uint32_t s = tsens_groups[d].first; s <= tsens_groups[d].last; s++) {
			seen += pd->smin[s] != NO_READING;
			swung += pd->smin[s] != NO_READING && pd->smax[s] - pd->smin[s] >= SWING_TENTHS;
		}
		at = catf(line, at, sizeof(line), "; largest step %d.%d C, %u ticks stepped %d.%d C or more, "
		    "%u of %u sensors spread %d.%d C or more", pd->step_max / 10, pd->step_max % 10, pd->steps,
		    STEP_TENTHS / 10, STEP_TENTHS % 10, swung, seen, SWING_TENTHS / 10, SWING_TENTHS % 10);
		printf("%s\n", line);

		for (uint32_t i = 0; i < pd->count; i++) {
			absolutetime_to_nanoseconds(pd->hot_at[i], &ns);
			hot_ns += ns;
		}
		at = snprintf(line, sizeof(line), "cpufreq: domain %u hot ticks %u of %u, %llu ms of %llu ms%s", d, pd->hot_ticks,
		    pd->ticks, hot_ns / NSEC_PER_MSEC, span / NSEC_PER_MSEC, (governing || hot_ns == 0) ? ":" : "");
		if (hot_ns == 0) {
			catf(line, at, sizeof(line), " none");
		} else {
			for (uint32_t i = 0; i < pd->count && at < (int)sizeof(line) - 24; i++) {
				absolutetime_to_nanoseconds(pd->hot_at[i], &ns);
				if (governing && ns * 100 / hot_ns != 0) {
					at = catf(line, at, sizeof(line), " %u MHz %llu%%", pd->khz[i] / 1000, (unsigned long long)(ns * 100 / hot_ns));
				}
				pd->hot_at[i] = 0;
			}
			for (uint32_t i = 0; i < pd->count; i++) {
				pd->hot_at[i] = 0;
			}
		}
		printf("%s\n", line);

		if (pd->hot_sensors != 0) {
			at = snprintf(line, sizeof(line), "cpufreq: domain %u sensors at the maximum on a hot tick:", d);
			for (uint32_t s = tsens_groups[d].first; s <= tsens_groups[d].last && at < (int)sizeof(line) - 24; s++) {
				if ((pd->hot_sensors & (1u << s)) == 0) {
					continue;
				}
				at = catf(line, at, sizeof(line), " %u %d.%d-%d.%d C", s, pd->smin[s] / 10,
				    (pd->smin[s] < 0 ? -pd->smin[s] : pd->smin[s]) % 10, pd->smax[s] / 10,
				    (pd->smax[s] < 0 ? -pd->smax[s] : pd->smax[s]) % 10);
			}
			printf("%s\n", line);
		}

		uint32_t sensor_ticks = pd->ticks * (tsens_groups[d].last - tsens_groups[d].first + 1);
		uint32_t unseen = sensor_ticks - pd->raw_samples - pd->cached_samples - pd->expired_samples;
		printf("cpufreq: domain %u TSENS window %u: sensor-ticks raw %u cached %u expired %u unseen %u; "
		    "ticks with cached-only peak %u, no peak %u of %u\n", d, reports,
		    pd->raw_samples, pd->cached_samples, pd->expired_samples, unseen,
		    pd->cached_peak_ticks, pd->no_peak_ticks, pd->ticks);

		absolutetime_to_nanoseconds(pd->cap_active_abs, &cap_ns);
		absolutetime_to_nanoseconds(pd->limited_abs, &lim_ns);
		absolutetime_to_nanoseconds(pd->unmet_abs, &unmet_ns);
		absolutetime_to_nanoseconds(pd->unknown_abs, &unk_ns);
		if (pd->rb_at != 0 && now >= pd->rb_at) {
			absolutetime_to_nanoseconds(now - pd->rb_at, &rb_age_ns);
		}
		snprintf(line, sizeof(line),
		    "cpufreq: thermal-domain %u win %u: req=%u cap=%u mask=%#x tgt=%u acc=%u/%u rb=%u/%u@%llums err=%d pend=%u ref=%u",
		    d, reports, pd->request, pd->cap, pd->cap_mask, pd->target, pd->now,
		    pd->accepted_valid ? 1u : 0u, pd->rb_valid ? pd->rb_index : 99u, pd->rb_key,
		    rb_age_ns / NSEC_PER_MSEC, pd->last_err, pd->pending_protective ? 1u : 0u,
		    pd->refused ? 1u : 0u);
		printf("%s\n", line);
		snprintf(line, sizeof(line),
		    "cpufreq: thermal-domain %u win %u: cap_ms=%llu lim_ms=%llu unmet_ms=%llu unk_ms=%llu "
		    "set_fail=%u retry=%u get=%u/%u lo=%u hi=%u skip=%u gap_max=%ums/%u",
		    d, reports, cap_ns / NSEC_PER_MSEC, lim_ns / NSEC_PER_MSEC,
		    unmet_ns / NSEC_PER_MSEC, unk_ns / NSEC_PER_MSEC,
		    pd->set_fail, pd->set_retries, pd->get_ok, pd->get_fail,
		    pd->get_mismatch_low, pd->get_mismatch_high, pd->get_skipped,
		    pd->gap_max_ms, pd->gap_events);
		printf("%s\n", line);

		uint64_t s_ns = 0;
		src_snap.dom[d].valid = true;
		absolutetime_to_nanoseconds(pd->src_load_abs, &s_ns);
		src_snap.dom[d].load_ms = s_ns / NSEC_PER_MSEC;
		absolutetime_to_nanoseconds(pd->src_touch_abs, &s_ns);
		src_snap.dom[d].touch_ms = s_ns / NSEC_PER_MSEC;
		absolutetime_to_nanoseconds(pd->src_wi_abs, &s_ns);
		src_snap.dom[d].wi_ms = s_ns / NSEC_PER_MSEC;
		absolutetime_to_nanoseconds(pd->src_overrun_abs, &s_ns);
		src_snap.dom[d].overrun_ms = s_ns / NSEC_PER_MSEC;
		absolutetime_to_nanoseconds(pd->src_rush_abs, &s_ns);
		src_snap.dom[d].rush_ms = s_ns / NSEC_PER_MSEC;
		absolutetime_to_nanoseconds(pd->hot_touch_abs, &s_ns);
		src_snap.dom[d].hot_touch_ms = s_ns / NSEC_PER_MSEC;
		absolutetime_to_nanoseconds(pd->hot_wi_abs, &s_ns);
		src_snap.dom[d].hot_wi_ms = s_ns / NSEC_PER_MSEC;
		absolutetime_to_nanoseconds(pd->hot_overrun_abs, &s_ns);
		src_snap.dom[d].hot_overrun_ms = s_ns / NSEC_PER_MSEC;
		absolutetime_to_nanoseconds(pd->hot_rush_abs, &s_ns);
		src_snap.dom[d].hot_rush_ms = s_ns / NSEC_PER_MSEC;

		pd->raw_samples = 0;
		pd->cached_samples = 0;
		pd->expired_samples = 0;
		pd->cached_peak_ticks = 0;
		pd->no_peak_ticks = 0;
		pd->changes = 0;
		pd->hot_entries = 0;
		pd->hot_by_temp = 0;
		pd->hot_by_no_reading = 0;
		pd->asking = 0;
		pd->hottest = NO_READING;
		pd->coolest = NO_READING;
		pd->ticks = 0;
		pd->hot_ticks = 0;
		pd->mask_changes = 0;
		pd->hot_sensors = 0;
		pd->step_max = 0;
		pd->steps = 0;
		pd->cap_active_abs = 0;
		pd->limited_abs = 0;
		pd->unmet_abs = 0;
		pd->unknown_abs = 0;
		pd->src_load_abs = 0;
		pd->src_touch_abs = 0;
		pd->src_wi_abs = 0;
		pd->src_overrun_abs = 0;
		pd->src_rush_abs = 0;
		pd->hot_touch_abs = 0;
		pd->hot_wi_abs = 0;
		pd->hot_overrun_abs = 0;
		pd->hot_rush_abs = 0;
		pd->set_fail = 0;
		pd->set_retries = 0;
		pd->get_ok = 0;
		pd->get_fail = 0;
		pd->get_mismatch_low = 0;
		pd->get_mismatch_high = 0;
		pd->get_skipped = 0;
		pd->gap_max_ms = 0;
		pd->gap_events = 0;
		for (uint32_t s = 0; s < TSENS_SENSORS; s++) {
			pd->smin[s] = pd->smax[s] = NO_READING;
		}
	}
	lck_mtx_lock(&thermal_snap_lck);
	thermal_sources_cache = src_snap;
	lck_mtx_unlock(&thermal_snap_lck);
	at = snprintf(line, sizeof(line), "cpufreq: ");
	temperatures(line + at, sizeof(line) - at);
	printf("%s\n", line);
}
