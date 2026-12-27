/* What the work intervals of frames tell the governor of annibale_cpufreq.c, which includes this. */

static void
atomic_max_u64(uint64_t *slot, uint64_t val)
{
	uint64_t cur = os_atomic_load(slot, relaxed);

	while (cur < val && !os_atomic_cmpxchg(slot, cur, val, relaxed)) {
		cur = os_atomic_load(slot, relaxed);
	}
}

static void
perfctl_maybe_wake(uint64_t now, bool need_ceiling)
{
	bool under = false;
	uint64_t last;

	if (!governing) {
		return;
	}
	for (uint32_t d = 0; d < PERF_DOMAINS; d++) {
		uint32_t target = need_ceiling ? perf_domain[d].ceiling : perf_domain[d].boost;

		if (perf_domain[d].ours && perf_domain[d].known && !park_parked(d) &&
		    perf_domain[d].now < MIN(target, perf_domain[d].limit)) {
			under = true;
			break;
		}
	}
	if (!under) {
		return;
	}
	last = os_atomic_load(&wi_last_wake, relaxed);
	if (last != 0 && now >= last && now - last < wi_wake_gap_abs) {
		return;
	}
	if (os_atomic_cmpxchg(&wi_last_wake, last, now, relaxed)) {
		thread_wakeup((event_t)&touch_at);
	}
}

/* The index of an interactive kind of work interval in wi_frame_at; -1 for the others. */
static int
perfctl_wi_interactive(uint32_t wi_type)
{
	return wi_type == WORK_INTERVAL_TYPE_CA_RENDER_SERVER ? 0 :
	       wi_type == WORK_INTERVAL_TYPE_CA_CLIENT ? 1 :
	       wi_type == WORK_INTERVAL_TYPE_HID_DELIVERY ? 2 :
	       wi_type == WORK_INTERVAL_TYPE_FRAME_COMPOSITOR ? 3 : -1;
}

/* Are the last two frames of kind k one of a run? */
static bool
perfctl_wi_running(int k)
{
	uint64_t last = os_atomic_load(&wi_frame_at[k][1], relaxed), before = os_atomic_load(&wi_frame_at[k][0], relaxed);

	return before != 0 && last - before <= wi_run_gap_abs;
}

/*
 * A frame of kind k (op 6 when it begins, or op 2 when one is notified as finished): is it one of a
 * run? Marks closer than wi_wake_gap_abs are taken for the same frame, which a process may report
 * both ways.
 */
static bool
perfctl_wi_frame(int k, uint64_t now)
{
	uint64_t last = os_atomic_load(&wi_frame_at[k][1], relaxed);

	if (last != 0 && now - last < wi_wake_gap_abs) {
		return perfctl_wi_running(k);
	}
	os_atomic_store(&wi_frame_at[k][0], last, relaxed);
	os_atomic_store(&wi_frame_at[k][1], now, relaxed);
	return last != 0 && now - last <= wi_run_gap_abs;
}

/*
 * Frames under way, one of the render server's and one of a client's: when each began (its interval's
 * start, 0: none) and the call that comes when it has used rush_percent of its time.
 */
static struct {
	uint64_t start;
	thread_call_t late;
} wi_open[2];

static void
perfctl_rush(thread_call_param_t kind, __unused thread_call_param_t unused)
{
	uint64_t now = mach_absolute_time();

	if (os_atomic_load(&wi_open[(uintptr_t)kind].start, relaxed) != 0) {
		atomic_max_u64(&wi_rush_until, now + wi_max_boost_abs);
		rushes++;
		thread_wakeup((event_t)&touch_at);
	}
}

static void
perfctl_rush_init(void)
{
	for (uintptr_t k = 0; k < sizeof(wi_open) / sizeof(wi_open[0]); k++) {
		wi_open[k].late = thread_call_allocate_with_priority(perfctl_rush, (thread_call_param_t)k,
		    THREAD_CALL_PRIORITY_KERNEL_HIGH);
	}
}

/* A frame of kind k begins (op 6) or is finished (op 8). */
static void
perfctl_rush_frame(uint32_t op, int k, uint64_t start, uint64_t deadline)
{
	uint32_t percent = rush_percent;

	if (k < 0 || k >= (int)(sizeof(wi_open) / sizeof(wi_open[0])) || wi_open[k].late == NULL) {
		return;
	}
	if (op == 6u && percent != 0 && percent < 100 && start != 0 && deadline > start) {
		os_atomic_store(&wi_open[k].start, start, relaxed);
		thread_call_enter_delayed(wi_open[k].late, start + (deadline - start) * percent / 100);
	} else if (op == 8u && os_atomic_load(&wi_open[k].start, relaxed) == start) {
		os_atomic_store(&wi_open[k].start, 0ULL, relaxed);
		thread_call_cancel(wi_open[k].late);
		if (os_atomic_load(&wi_open[k ^ 1].start, relaxed) == 0) {
			os_atomic_store(&wi_rush_until, 0ULL, relaxed);
		}
	}
}

static void
perfctl_record_interval(uint32_t op, uint32_t wi_type, uint64_t start, uint64_t finish, uint64_t deadline)
{
	uint64_t now;
	bool running;
	int k;

	if (!governing) {
		return;
	}
	now = mach_absolute_time();
	k = perfctl_wi_interactive(wi_type);
	perfctl_rush_frame(op, k, start, deadline);
	running = k >= 0 && (op == 6u || op == 2u ? perfctl_wi_frame(k, now) : perfctl_wi_running(k));
	if ((op == 6u || op == 7u) && k >= 0) {
		uint64_t min_until = now + wi_min_boost_abs;
		uint64_t max_until = now + wi_max_boost_abs;
		uint64_t until = deadline > min_until ? deadline : min_until;

		if (!running) {
			return;
		}
		if (until > max_until) {
			until = max_until;
		}
		atomic_max_u64(&wi_boost_until, until);
		perfctl_maybe_wake(now, false);
		return;
	}
	if ((op == 8u || op == 2u) && (running || wi_type == WORK_INTERVAL_TYPE_COREAUDIO)) {
		uint64_t elapsed = finish > start ? finish - start : 0;
		uint64_t budget = deadline > start ? deadline - start : 0;

		if ((deadline != 0 && finish > deadline) || (budget > 0 && elapsed * 100 >= budget * MAX(late_percent, 25u))) {
			atomic_max_u64(&wi_overrun_until, now + wi_overrun_abs);
			perfctl_maybe_wake(now, true);
		}
	}
}

void
annibale_perfctl_work_interval(uint32_t op, uint32_t wi_type, uint64_t start, uint64_t finish, uint64_t deadline)
{
	perfctl_record_interval(op, wi_type, start, finish, deadline);
}

static void
perfctl_wi_notify(__unused perfcontrol_state_t state, perfcontrol_work_interval_t wi)
{
	if (wi != NULL) {
		perfctl_record_interval(2u, wi->create_flags & WORK_INTERVAL_TYPE_MASK,
		    wi->start, wi->finish, wi->deadline);
	}
}

/*
 * D0 lock-free, pointer-free per-CPU scheduling observability (csw + QoS class residency).
 * Updated strictly from each CPU's own csw callback with interrupts disabled; sysctl reads
 * relaxed snapshots without locking or touching scheduler state.
 */
struct annibale_cpu_sched_stat {
	uint64_t last_ts;
	uint64_t csw_count;
	uint64_t idle_entries;
	uint64_t class_ticks[PERFCONTROL_CLASS_MAX];
	uint64_t same_pri_lat_max[PERFCONTROL_CLASS_MAX];
};
static struct annibale_cpu_sched_stat sched_cpu_stats[MAX_CORES];

static void
perfctl_csw(__unused perfcontrol_event event, uint32_t cpu_id, uint64_t timestamp,
    __unused uint32_t flags, struct perfcontrol_thread_data *offcore,
    struct perfcontrol_thread_data *oncore,
    __unused struct perfcontrol_cpu_counters *cpu_counters, __unused uint64_t *timeout_ticks)
{
	struct annibale_cpu_sched_stat *st;
	uint64_t prev;

	if (cpu_id >= MAX_CORES) {
		return;
	}
	st = &sched_cpu_stats[cpu_id];
	prev = st->last_ts;
	st->last_ts = timestamp;
	os_atomic_store(&st->csw_count, st->csw_count + 1ULL, relaxed);
	if (offcore != NULL && prev != 0 && timestamp > prev) {
		unsigned cls = (unsigned)offcore->perfctl_class;
		if (cls < PERFCONTROL_CLASS_MAX) {
			os_atomic_store(&st->class_ticks[cls],
			    st->class_ticks[cls] + (timestamp - prev), relaxed);
		}
	}
	if (oncore != NULL) {
		unsigned cls = (unsigned)oncore->perfctl_class;
		if (cls == PERFCONTROL_CLASS_IDLE) {
			os_atomic_store(&st->idle_entries, st->idle_entries + 1ULL, relaxed);
		}
		if (cls < PERFCONTROL_CLASS_MAX &&
		    oncore->scheduling_latency_at_same_basepri > st->same_pri_lat_max[cls]) {
			os_atomic_store(&st->same_pri_lat_max[cls],
			    oncore->scheduling_latency_at_same_basepri, relaxed);
		}
	}
}

/*
 * XNU's perfcontrol_class_t is not priority-ordered: REALTIME is 3, UI is 7,
 * ABOVEUI is 8, and USER_INITIATED was appended at 9 (osfmk/kern/kern_types.h).
 * Match interactive and real-time classes explicitly so UI/AboveUI/RT quantum
 * expiries are counted while idle/kernel/background/utility/non-UI stay excluded.
 */
static bool
perfctl_class_is_interactive(unsigned cls)
{
	return cls == PERFCONTROL_CLASS_REALTIME ||
	    cls == PERFCONTROL_CLASS_UI ||
	    cls == PERFCONTROL_CLASS_ABOVEUI ||
	    cls == PERFCONTROL_CLASS_USER_INITIATED;
}

/* Interrupts may be disabled and scheduler locks held here; atomic counters only. */
static void
perfctl_state_update(perfcontrol_event event, __unused uint32_t cpu_id, __unused uint64_t timestamp,
    __unused uint32_t flags, struct perfcontrol_thread_data *thr_data, __unused uint64_t *timeout_ticks)
{
	if (event == QUANTUM_EXPIRY && thr_data != NULL &&
	    perfctl_class_is_interactive((unsigned)thr_data->perfctl_class)) {
		os_atomic_inc(&ui_quantum_expiries, relaxed);
	}
}

bool
annibale_perfctl_gpu_interactive_active(uint64_t now)
{
	return governing &&
	       (now < os_atomic_load(&wi_boost_until, relaxed) ||
	        now < os_atomic_load(&wi_overrun_until, relaxed));
}

/* SCHED_PERFCONTROL_CALLBACKS_VERSION_7 leaves VERSION_10 timer hook at safe default. */
static struct sched_perfcontrol_callbacks annibale_perfctl_cbs = {
	.version = SCHED_PERFCONTROL_CALLBACKS_VERSION_7,
	.work_interval_notify = perfctl_wi_notify,
	.csw = perfctl_csw,
	.state_update = perfctl_state_update,
};
