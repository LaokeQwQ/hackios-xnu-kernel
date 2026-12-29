#ifndef _ANNIBALE_UFSHC_SLOTS_INC_
#define _ANNIBALE_UFSHC_SLOTS_INC_

/* Slot 0 and the panic slot are not part of hc_nslots. Reserve 15 ordinary
 * slots for reads where possible, but always allow one write to make progress.
 * At the default 30 ordinary slots the resulting write limit is 15. */
static inline bool
hc_write_slot_allowed(uint32_t write_in_flight, uint32_t total_slots)
{
	uint32_t cap = (total_slots > 15u) ? (total_slots - 15u) : 1u;
	if (cap > 16u) {
		cap = 16u;
	}
	return write_in_flight < cap;
}

static struct hc_slot *
hc_take_for(bool wait, bool is_write)
{
	struct hc_slot *s = NULL;
	uint64_t t0 = mach_absolute_time();

	lck_mtx_lock(&hc_lock);
	hc_lock_ticks += mach_absolute_time() - t0;
	while ((os_atomic_load(&hc_free, acquire) == 0 ||
	        (is_write && !hc_write_slot_allowed(hc_write_in_flight, hc_nslots))) &&
	       wait && !hc_closed && !hc_dead && hc_in) {
		uint64_t w0 = mach_absolute_time();

		hc_slot_waits++;
		msleep(&hc_free, &hc_lock, PRIBIO, "ufshc", NULL);
		hc_slot_wait_ticks += mach_absolute_time() - w0;
	}
	uint32_t cur = os_atomic_load(&hc_free, acquire);
	if (cur != 0 && (!is_write || hc_write_slot_allowed(hc_write_in_flight, hc_nslots)) &&
	    hc_in && !hc_closed && !hc_dead) {
		uint32_t i = (uint32_t)__builtin_ctz(cur);

		os_atomic_andnot(&hc_free, (1u << i), relaxed);
		s = &hc_slots[i];
		s->done = false;
		s->is_async = false;
		s->is_write = is_write;
		s->bp = NULL;
		if (is_write) {
			os_atomic_inc(&hc_write_in_flight, relaxed);
		}
		uint32_t f = os_atomic_inc_orig(&hc_in_flight, relaxed) + 1;
		if (f > hc_most_in_flight) {
			hc_most_in_flight = f;
		}
		hc_flight_hist[f <= 1 ? 0 : f <= 2 ? 1 : f <= 4 ? 2 : f <= 8 ? 3 : f <= 16 ? 4 : 5]++;
	}
	lck_mtx_unlock(&hc_lock);
	if (s != NULL) {
		ufshc_power_busy();
	}
	return s;
}

static struct hc_slot *
hc_take(bool wait)
{
	return hc_take_for(wait, false);
}

/* The caller holds hc_lock, as does the callout when it checks the idle deadline. */
static void
hc_give(struct hc_slot *s)
{
	uint32_t slot = (uint32_t)(s - hc_slots);
	if (s->is_write) {
		s->is_write = false;
		os_atomic_dec(&hc_write_in_flight, relaxed);
	}
	os_atomic_or(&hc_free, (1u << slot), release);
	hc_leave_awake();
	wakeup(&hc_free);
}

#endif /* _ANNIBALE_UFSHC_SLOTS_INC_ */
