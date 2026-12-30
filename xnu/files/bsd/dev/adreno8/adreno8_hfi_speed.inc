/*
 * adreno8_speed=N above 1: the GPU's speed follows its load between the floor and speed N of
 * adreno8_boot_speeds (1 the slowest). Called with each submission under AnnibaleGPU's lock and
 * acting at most every 100 ms, on the GPU time of the submissions retired since (TS_RETIRE):
 *  - up to the lowest speed from speed 3 up to N that keeps the load under 60% of that speed when
 *    that time, scaled to speed 1, is 20% of the interval or more, or at least to adreno8_touch_speed
 *    (default 6; 0: N) within adreno8_touch_ms (default 300) of a touch (annibale_cpufreq.c's boost),
 *    waking from speed 1 immediately on touch; adreno8_target sets another share than 60%;
 *  - at least to adreno8_hurry_speed (default 10; 0: not) for SPEED_HURRY_NS after the display has found that
 *    frames miss their refresh by less than a faster GPU would save (adreno8_speed_hurry());
 *  - back to the floor, adreno8_floor (default 1, 160 MHz), once it would have stayed below 10% at
 *    speed 1 for 500 ms, or down to speed 3 after 500 ms when a higher speed is no longer needed;
 *  - a thermal limit moved a step at a time, as annibale_cpufreq.c does for the processors: one
 *    speed down each tick that a GPU sensor reads 90 C or more, one up every 2 ticks while all read
 *    under 85 C; at 95 C, or without a reading, speed 1 at once. Battery >= 42 C caps at step_floor
 *    (release < 40 C) and >= 45 C caps at speed 1 (release < 43 C). The limit goes under the floor.
 * An unacknowledged vote blocks upscales with backoff while keeping thermal downclocks active.
 *
 * A GPU without a submission for SPEED_REST_NS gives its memory bandwidth back (row 0 / CN0) so the
 * chip can sleep; the next submission restores it first.
 */
#include "adreno8_governor.h"

#define SPEED_REST_NS           1000000000ull
#define SPEED_TICK_NS           100000000ull
#define SPEED_UP_PERMILLE       200
#define SPEED_TARGET_PERMILLE   600
#define SPEED_DOWN_PERMILLE     100
#define SPEED_DOWN_NS           500000000ull
#define SPEED_HOT_TENTHS        900
#define SPEED_COOL_TENTHS       850
#define SPEED_CUT_TENTHS        950
#define SPEED_BATT_WARM_C       42
#define SPEED_BATT_WARM_REL_C   40
#define SPEED_BATT_HOT_C        45
#define SPEED_BATT_HOT_REL_C    43
#define SPEED_RISE_TICKS        2
#define SPEED_DRAIN_US          20000
#define SPEED_DOWN_DRAIN_US     500
#define SPEED_DRAIN_BACKOFF_NS  50000000ull
#define SPEED_HURRY_NS          5000000000ull
#define SPEED_VOTE_BACKOFF_NS   50000000ull

uint32_t adreno8_speed_floor = 1, adreno8_touch_ms = 300;
uint32_t adreno8_touch_speed = 6, adreno8_target = SPEED_TARGET_PERMILLE;
uint32_t adreno8_hurry_speed = 10, adreno8_hurries, adreno8_governor = 1;
static uint64_t adreno8_hurried;                /* when the display last asked for it; 0: never */
static uint32_t adreno8_speed_limit, adreno8_speed_cool_ticks, adreno8_speed_cap, adreno8_speed_vote_fails;
static uint8_t adreno8_speed_batt_state;
static uint64_t adreno8_speed_ticked, adreno8_speed_busy_seen, adreno8_speed_light_since;
static uint64_t adreno8_speed_level_since, adreno8_speed_frame_done, adreno8_speed_vote_retry_at;
static uint64_t adreno8_speed_drain_retry_at, adreno8_speed_pending_at;
static uint32_t adreno8_speed_pending_want;
static bool adreno8_speed_pending_urgent;
static bool adreno8_gov_paused;
static struct adreno8_governor_state adreno8_gov;

#define SPEED_PENDING_TTL_NS (30ULL * 1000000)

/* From the display's presenter: frames under way keep missing their refresh by little. */
void
adreno8_speed_hurry(void)
{
	if (__atomic_load_n(&adreno8_governor, __ATOMIC_RELAXED) != 0) {
		return;
	}
	os_atomic_store(&adreno8_hurried, mach_absolute_time(), relaxed);
	adreno8_hurries++;
}

/* From the display's presenter (lock-free, mach_absolute_time units): a frame finished and its refresh target. */
void
adreno8_speed_frame(uint64_t since, uint64_t done, uint64_t due, uint64_t period)
{
	uint64_t since_ns, done_ns, due_ns, period_ns;
	uint32_t asked = __atomic_load_n(&adreno8_speed_asked, __ATOMIC_ACQUIRE);
	uint32_t now_speed = __atomic_load_n(&adreno8_speed_now, __ATOMIC_ACQUIRE);
	uint32_t cap = __atomic_load_n(&adreno8_speed_cap, __ATOMIC_ACQUIRE);
	uint32_t top;

	if (__atomic_load_n(&adreno8_governor, __ATOMIC_RELAXED) == 0 ||
	    !adreno8_hfi_tables_sent || asked <= 1 || asked >= adreno8_gx_count ||
	    now_speed < 1 || now_speed >= adreno8_gx_count || period == 0 || done <= since) {
		return;
	}
	absolutetime_to_nanoseconds(since, &since_ns);
	absolutetime_to_nanoseconds(done, &done_ns);
	absolutetime_to_nanoseconds(due, &due_ns);
	absolutetime_to_nanoseconds(period, &period_ns);
	top = cap >= 1 && cap < asked ? cap : asked;
	adreno8_governor_note_frame(&adreno8_gov, &adreno8_speed_frame_done,
	    __atomic_load_n(&adreno8_speed_level_since, __ATOMIC_ACQUIRE),
	    adreno8_gx_hz[now_speed] / 1000u, adreno8_gx_hz[top] / 1000u,
	    since_ns, done_ns, due_ns, period_ns);
}

/* For AnnibaleGPU's statistics: the speed voted last (the step 15 vote until a change) and the changes since. */
void
adreno8_speed_state(uint32_t *mhz, uint32_t *changes)
{
	*mhz = adreno8_gx_count > 1 ? adreno8_gx_hz[adreno8_speed_now] / 1000000 : 0;
	*changes = adreno8_speed_changes;
}

static uint32_t
adreno8_speed_batt_limit(uint32_t step_floor)
{
	int batt_c = annibale_battery_temperature();
	uint8_t next = adreno8_speed_batt_state;

	if (batt_c > -100) {
		if (batt_c >= SPEED_BATT_HOT_C)
			next = 2;
		else if (batt_c >= SPEED_BATT_WARM_C)
			next = next == 2 && batt_c >= SPEED_BATT_HOT_REL_C ? 2 : 1;
		else if (batt_c < SPEED_BATT_WARM_REL_C)
			next = 0;
		else if (next == 2 && batt_c < SPEED_BATT_HOT_REL_C)
			next = 1;
		adreno8_speed_batt_state = next;
	}
	if (adreno8_speed_batt_state == 2) {
		return 1u;
	}
	/* Prefer Wave-66's smooth slewed GPU speed cap when active instead of
	 * cliff-dropping from 1100 MHz straight to step_floor (342 MHz) at 42 C. */
	uint32_t w66_cap = annibale_cpufreq_w66_gpu_cap(adreno8_speed_asked);
	if (w66_cap != 0u) {
		return w66_cap;
	}
	return adreno8_speed_batt_state == 1 ? step_floor : adreno8_speed_asked;
}

static bool
adreno8_speed_vote(uint32_t speed, bool rest, const char *what)
{
	uint32_t msg[3] = { 1, speed, adreno8_bw_vote_word(adreno8_speeds[speed - 1].bus, rest) };

	if (!adreno8_hfi_send(30, msg, 3, what)) {
		adreno8_speed_vote_fails++;
		printf("adreno8: the vote for %s (%u MHz, row %u) was not acknowledged (fail %u); staying at %u MHz\n",
		    what, adreno8_gx_hz[speed] / 1000000, msg[2], adreno8_speed_vote_fails,
		    adreno8_gx_hz[adreno8_speed_now] / 1000000);
		return false;
	}
	adreno8_speed_vote_fails = 0;
	adreno8_speed_vote_retry_at = 0;
	adreno8_bus_resting = rest;
	return true;
}

static bool
adreno8_speed_can_apply(uint32_t want, uint64_t now_ns, bool urgent)
{
	if (want == adreno8_speed_now) {
		return false;
	}
	/* Keep protective downclocks active after a failed HFI ACK; pace only upscales with backoff. */
	if (adreno8_speed_vote_fails != 0 && want > adreno8_speed_now && now_ns < adreno8_speed_vote_retry_at) {
		return false;
	}
	if (!urgent && now_ns < adreno8_speed_drain_retry_at) {
		return false;
	}
	return true;
}

static void
adreno8_speed_apply(uint32_t want, uint64_t now, bool voluntary_down, bool urgent, bool short_drain)
{
	uint64_t now_ns;

	absolutetime_to_nanoseconds(now, &now_ns);
	if (!adreno8_speed_can_apply(want, now_ns, urgent)) {
		return;
	}
	if (voluntary_down) {
		if (!adreno8_context_drained("GPU speed down", SPEED_DOWN_DRAIN_US)) {
			return;
		}
	} else {
		uint32_t limit_us = short_drain ? SPEED_DOWN_DRAIN_US : SPEED_DRAIN_US;

		if (!adreno8_context_drained("GPU speed", limit_us)) {
			adreno8_speed_drain_retry_at = now_ns + SPEED_DRAIN_BACKOFF_NS;
			return;
		}
	}
	adreno8_speed_drain_retry_at = 0;
	if (!adreno8_speed_vote(want, false, "GPU speed")) {
		uint32_t shift = adreno8_speed_vote_fails > 0 ? MIN(adreno8_speed_vote_fails - 1u, 2u) : 0u;
		adreno8_speed_vote_retry_at = now_ns + (SPEED_VOTE_BACKOFF_NS << shift);
		return;
	}
	__atomic_store_n(&adreno8_speed_now, want, __ATOMIC_RELEASE);
	__atomic_store_n(&adreno8_speed_level_since, now_ns, __ATOMIC_RELEASE);
	adreno8_speed_changes++;
}

/*
 * Evaluate DCVS speed policy under gGPULock. When a non-voluntary speed transition is needed and
 * in_flight_fence is nonzero, record the target and return in_flight_fence so the caller can wait
 * via gpuWait() with gGPULock released before adreno8_speed_tick() applies the vote.
 */
uint32_t
adreno8_speed_prepare(uint32_t in_flight_fence)
{
	extern bool annibale_perfctl_gpu_interactive_active(uint64_t now);
	extern bool annibale_gpu_focal_active(uint64_t now);
	uint64_t now = mach_absolute_time(), now_ns, since, light, touched, touch_age, permille, busy_ns;
	uint64_t hurried = os_atomic_load(&adreno8_hurried, relaxed), hurry_age = 0;
	uint32_t want = adreno8_speed_now, floor, step_floor, load_want = adreno8_speed_now;
	uint32_t fails_before;
	int32_t tenths = 0;
	bool touch_boost, interactive_boost;
	bool gov_on = __atomic_load_n(&adreno8_governor, __ATOMIC_RELAXED) != 0;

	absolutetime_to_nanoseconds(now, &now_ns);
	if (adreno8_speed_pending_want != 0 &&
	    (now_ns < adreno8_speed_pending_at || now_ns - adreno8_speed_pending_at > SPEED_PENDING_TTL_NS)) {
		adreno8_speed_pending_want = 0;
		adreno8_speed_pending_urgent = false;
	}
	if (adreno8_speed_pending_want != 0) {
		if (in_flight_fence != 0) {
			return in_flight_fence;
		}
		uint32_t pending = adreno8_speed_pending_want;
		bool pending_urgent = adreno8_speed_pending_urgent;

		adreno8_speed_pending_want = 0;
		adreno8_speed_pending_urgent = false;
		fails_before = adreno8_speed_vote_fails;
		adreno8_speed_apply(pending, now, false, pending_urgent, true);
		if (adreno8_bus_resting && adreno8_speed_vote_fails == fails_before) {
			(void)adreno8_speed_vote(adreno8_speed_now, false, "GPU memory");
		}
		return 0u;
	}
	if (adreno8_speed_asked <= 1 || adreno8_speed_asked >= adreno8_gx_count || !adreno8_hfi_tables_sent) {
		if (adreno8_bus_resting) {
			(void)adreno8_speed_vote(adreno8_speed_now, false, "GPU memory");
		}
		return 0u;
	}
	floor = adreno8_speed_floor < 1 ? 1 : adreno8_speed_floor > adreno8_speed_asked ? adreno8_speed_asked : adreno8_speed_floor;
	step_floor = MIN(MAX(floor, 3u), adreno8_speed_asked);
	uint32_t touch_want = adreno8_touch_speed == 0 ? adreno8_speed_asked :
	    MIN(MAX(adreno8_touch_speed, step_floor), adreno8_speed_asked);
	touched = annibale_cpufreq_touched();
	absolutetime_to_nanoseconds(now - touched, &touch_age);
	touch_boost = touched != 0 && touched <= now && touch_age < (uint64_t)adreno8_touch_ms * 1000000;
	interactive_boost = touch_boost || annibale_perfctl_gpu_interactive_active(now) || annibale_gpu_focal_active(now);
	uint32_t wake_target = touch_boost ? touch_want : (interactive_boost ? step_floor : 0u);
	uint32_t therm_limit = adreno8_speed_limit != 0 ? adreno8_speed_limit : adreno8_speed_asked;
	uint32_t prev_cap = __atomic_load_n(&adreno8_speed_cap, __ATOMIC_RELAXED);
	uint32_t wake_cap = prev_cap != 0 ? MIN(therm_limit, prev_cap) : therm_limit;
	uint32_t wake_want = MIN(wake_target, wake_cap);
	absolutetime_to_nanoseconds(now - adreno8_speed_ticked, &since);
	if (gov_on && adreno8_gov_paused) {
		adreno8_gov_paused = false;
		adreno8_speed_ticked = now;
		adreno8_speed_busy_seen = __atomic_load_n(&adreno8_retired_total, __ATOMIC_RELAXED);
		permille = 0;
	} else if (adreno8_speed_ticked != 0 && since < SPEED_TICK_NS) {
		if (!adreno8_bus_resting && wake_want <= adreno8_speed_now) {
			return 0u;
		}
		permille = 0;
	} else {
		uint64_t retired = __atomic_load_n(&adreno8_retired_total, __ATOMIC_RELAXED);

		busy_ns = (retired - adreno8_speed_busy_seen) * 10000 / 192;
		if (gov_on && adreno8_speed_ticked != 0 && since != 0) {
			adreno8_governor_window_busy(&adreno8_gov, now_ns,
			    adreno8_gx_hz[adreno8_speed_now] / 1000u, busy_ns, since);
		}
		permille = adreno8_speed_ticked != 0 && since != 0 ?
		    busy_ns * 1000 / since * adreno8_gx_hz[adreno8_speed_now] / adreno8_gx_hz[1] : 0;
		adreno8_speed_ticked = now;
		adreno8_speed_busy_seen = retired;
	}
	if (adreno8_speed_limit == 0) {
		adreno8_speed_limit = adreno8_speed_asked;
	}
	if (!annibale_gpu_temperature(&tenths) || tenths >= SPEED_CUT_TENTHS) {
		adreno8_speed_limit = 1;
		adreno8_speed_cool_ticks = 0;
	} else if (tenths >= SPEED_HOT_TENTHS) {
		adreno8_speed_limit -= adreno8_speed_limit > 1;
		adreno8_speed_cool_ticks = 0;
	} else if (tenths < SPEED_COOL_TENTHS && adreno8_speed_limit < adreno8_speed_asked &&
	    ++adreno8_speed_cool_ticks >= SPEED_RISE_TICKS) {
		adreno8_speed_limit++;
		adreno8_speed_cool_ticks = 0;
	}
	uint32_t batt_limit = adreno8_speed_batt_limit(step_floor);
	if (gov_on) {
		want = adreno8_governor_select_speed(&adreno8_gov, adreno8_gx_hz, floor, step_floor,
		    adreno8_speed_asked, touch_boost, interactive_boost, touch_want);
	} else if (permille >= SPEED_UP_PERMILLE || interactive_boost) {
		load_want = touch_boost ? touch_want : step_floor;
		absolutetime_to_nanoseconds(now - MIN(hurried, now), &hurry_age);
		if (hurried != 0 && hurry_age < SPEED_HURRY_NS) {
			load_want = MAX(load_want, adreno8_hurry_speed);
		}
		while (load_want < adreno8_speed_asked &&
		    (uint64_t)adreno8_gx_hz[load_want] * MAX(adreno8_target, 100u) < permille * adreno8_gx_hz[1]) {
			load_want++;
		}
	} else if (permille < SPEED_DOWN_PERMILLE) {
		load_want = floor;
	} else {
		load_want = MIN(adreno8_speed_now, step_floor);
	}
	if (!gov_on && load_want > adreno8_speed_now) {
		want = load_want;
		adreno8_speed_light_since = 0;
	} else if (!gov_on && load_want < adreno8_speed_now) {
		if (adreno8_speed_light_since == 0) {
			adreno8_speed_light_since = now;
		}
		absolutetime_to_nanoseconds(now - adreno8_speed_light_since, &light);
		if (light >= SPEED_DOWN_NS) {
			want = load_want;
			adreno8_speed_light_since = 0;
		}
	} else {
		adreno8_speed_light_since = 0;
	}
	uint32_t cap = MIN(adreno8_speed_limit, batt_limit);
	__atomic_store_n(&adreno8_speed_cap, cap, __ATOMIC_RELEASE);
	want = MIN(MAX(want, floor), cap);
	bool voluntary_down = want < adreno8_speed_now && adreno8_speed_now <= cap;
	bool urgent = adreno8_speed_now > cap;
	if (in_flight_fence != 0 && !voluntary_down && adreno8_speed_can_apply(want, now_ns, urgent)) {
		adreno8_speed_pending_want = want;
		adreno8_speed_pending_urgent = urgent;
		adreno8_speed_pending_at = now_ns;
		return in_flight_fence;
	}
	fails_before = adreno8_speed_vote_fails;
	adreno8_speed_apply(want, now, voluntary_down, urgent, false);
	if (adreno8_bus_resting && adreno8_speed_vote_fails == fails_before) {
		(void)adreno8_speed_vote(adreno8_speed_now, false, "GPU memory");
	}
	return 0u;
}

void
adreno8_speed_tick(void)
{
	if (adreno8_speed_pending_want != 0) {
		uint64_t now = mach_absolute_time(), now_ns;

		absolutetime_to_nanoseconds(now, &now_ns);
		if (now_ns >= adreno8_speed_pending_at &&
		    now_ns - adreno8_speed_pending_at <= SPEED_PENDING_TTL_NS) {
			uint32_t want = adreno8_speed_pending_want;
			bool urgent = adreno8_speed_pending_urgent;
			uint32_t fails_before = adreno8_speed_vote_fails;

			adreno8_speed_pending_want = 0;
			adreno8_speed_pending_urgent = false;
			adreno8_speed_apply(want, now, false, urgent, true);
			if (adreno8_bus_resting && adreno8_speed_vote_fails == fails_before) {
				(void)adreno8_speed_vote(adreno8_speed_now, false, "GPU memory");
			}
			return;
		}
		adreno8_speed_pending_want = 0;
		adreno8_speed_pending_urgent = false;
	}
	(void)adreno8_speed_prepare(0u);
}

/* Only submissions call adreno8_speed_tick(); the processor governor's tick lowers an idle GPU's vote, and ends it. */
void
adreno8_speed_idle_tick(void)
{
	uint64_t now = mach_absolute_time(), touched = annibale_cpufreq_touched(), idle, touch_age;
	bool gov_on = __atomic_load_n(&adreno8_governor, __ATOMIC_RELAXED) != 0;

	if (adreno8_bus_resting) {              /* its votes are gone since a tick ago at least */
		if (adreno8_gpu8_ifpc) {
			(void)adreno8_unit_sleep();
		}
		return;
	}
	if (adreno8_speed_asked <= 1 || adreno8_speed_ticked == 0 || adreno8_speed_ticked > now) {
		return;
	}
	absolutetime_to_nanoseconds(now - adreno8_speed_ticked, &idle);
	if (adreno8_speed_now <= 1) {
		if (gov_on && !adreno8_gov_paused && idle >= SPEED_DOWN_NS) {
			adreno8_governor_pause(&adreno8_gov);
			adreno8_gov_paused = true;
		}
		/* Keep memory bandwidth and RSCC awake when adreno8_ifpc=0 holds OOB_GPU continuously. */
		if (adreno8_gpu8_ifpc && idle >= SPEED_REST_NS && adreno8_hfi_tables_sent &&
		    adreno8_context_drained("GPU rest", 1) &&
		    adreno8_speed_vote(adreno8_speed_now, true, "GPU rest")) {
			adreno8_bus_rests++;
		}
		return;
	}
	absolutetime_to_nanoseconds(touched != 0 && touched <= now ? now - touched : now, &touch_age);
	if (idle >= SPEED_DOWN_NS && touch_age >= (uint64_t)adreno8_touch_ms * 1000000) {
		uint32_t before = adreno8_speed_now;

		adreno8_speed_pending_want = 0;
		adreno8_speed_pending_urgent = false;
		if (gov_on) {
			int32_t tenths = 0;
			uint32_t floor = adreno8_speed_floor < 1 ? 1 :
			    adreno8_speed_floor > adreno8_speed_asked ? adreno8_speed_asked : adreno8_speed_floor;
			uint32_t step_floor = MIN(MAX(floor, 3u), adreno8_speed_asked);
			if (!annibale_gpu_temperature(&tenths) || tenths >= SPEED_CUT_TENTHS) {
				adreno8_speed_limit = 1;
				adreno8_speed_cool_ticks = 0;
			}
			uint32_t batt_limit = adreno8_speed_batt_limit(step_floor);
			uint32_t therm_limit = adreno8_speed_limit != 0 ? adreno8_speed_limit : adreno8_speed_asked;
			uint32_t cap = MIN(therm_limit, batt_limit);
			uint32_t target = MIN(floor, cap);
			bool urgent = adreno8_speed_now > cap;
			bool voluntary_down = !urgent && target < adreno8_speed_now;
			__atomic_store_n(&adreno8_speed_cap, cap, __ATOMIC_RELEASE);
			if (!adreno8_gov_paused) {
				adreno8_governor_pause(&adreno8_gov);
				adreno8_gov_paused = true;
			}
			if (adreno8_hfi_tables_sent) {
				adreno8_speed_apply(target, now, voluntary_down, urgent, false);
			}
			if (adreno8_speed_now < before) {
				adreno8_speed_ticked = now;
				adreno8_speed_busy_seen = __atomic_load_n(&adreno8_retired_total, __ATOMIC_RELAXED);
			}
		} else {
			adreno8_speed_tick();
		}
		if (adreno8_speed_now < before) {
			printf("adreno8: idle GPU speed %u -> %u MHz\n", adreno8_gx_hz[before] / 1000000,
			    adreno8_gx_hz[adreno8_speed_now] / 1000000);
		}
	}
}
