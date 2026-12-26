/*
 * Bounded cold-launch fast-core boost integration for annibale_cpufreq.c.
 *
 * Included by annibale_cpufreq.c right before annibale_cpufreq_park.inc.
 * Coordinates with park_measure() so fast cores are unparked before placing a
 * foreground .app main thread and every boosted thread is unbound before fast
 * cores are re-parked. Thermal limits (90/82/95 C and 42/45 C battery) always
 * supersede launch boost.
 */
#include "annibale_launch_boost.h"

extern uint64_t thread_tid(thread_t thread);
extern bool annibale_thread_launch_is_stopped(thread_t thread);
extern bool annibale_thread_launch_place(thread_t thread, int target_cpu, int expected_cpu, bool bind);

void annibale_launch_boost_exec(const char *path, uint32_t apptype, bool blocked,
    thread_t main_thread, task_t task);
void annibale_launch_boost_cancel_thread(thread_t thread);

static LCK_MTX_DECLARE(launch_boost_lck, &thermal_snap_lck_grp);
static struct ann_launch_boost_table launch_boost_tbl;
static thread_t launch_boost_refs[ANN_LAUNCH_BOOST_MAX_SLOTS];
static uint32_t launch_boost_ready;
static uint32_t launch_boost_active_cnt;
static uint32_t launch_boost_fast_mask;
static uint32_t launch_boost_allowed_mask;

struct lb_pending_unplace {
	thread_t thread;
	int      expected_cpu;
	bool     was_placed;
};

struct lb_pending_place {
	thread_t thread;
	uint64_t tid;
	int      target_cpu;
};

static void
launch_boost_finish_unplace(const struct lb_pending_unplace *list, uint32_t count)
{
	for (uint32_t i = 0; i < count; i++) {
		if (list[i].thread == NULL) {
			continue;
		}
		if (list[i].was_placed) {
			(void)annibale_thread_launch_place(list[i].thread, -1, list[i].expected_cpu, false);
		}
		thread_deallocate(list[i].thread);
	}
}

static void
launch_boost_snapshot_locked(thread_t prev_refs[ANN_LAUNCH_BOOST_MAX_SLOTS],
    bool prev_placed[ANN_LAUNCH_BOOST_MAX_SLOTS],
    int prev_cpus[ANN_LAUNCH_BOOST_MAX_SLOTS])
{
	for (uint32_t i = 0; i < ANN_LAUNCH_BOOST_MAX_SLOTS; i++) {
		prev_refs[i] = launch_boost_refs[i];
		prev_placed[i] = launch_boost_tbl.slots[i].placed;
		prev_cpus[i] = (int)launch_boost_tbl.slots[i].target_cpu;
	}
}

static uint32_t
launch_boost_collect_cleared_locked(const thread_t prev_refs[ANN_LAUNCH_BOOST_MAX_SLOTS],
    const bool prev_placed[ANN_LAUNCH_BOOST_MAX_SLOTS],
    const int prev_cpus[ANN_LAUNCH_BOOST_MAX_SLOTS],
    struct lb_pending_unplace out[ANN_LAUNCH_BOOST_MAX_SLOTS])
{
	uint32_t out_n = 0;

	for (uint32_t i = 0; i < ANN_LAUNCH_BOOST_MAX_SLOTS; i++) {
		if (prev_refs[i] != NULL && launch_boost_refs[i] == prev_refs[i] &&
		    !launch_boost_tbl.slots[i].active) {
			out[out_n].thread = prev_refs[i];
			out[out_n].expected_cpu = prev_cpus[i];
			out[out_n].was_placed = prev_placed[i];
			out_n++;
			launch_boost_refs[i] = NULL;
		}
	}
	os_atomic_store(&launch_boost_active_cnt, launch_boost_tbl.active_count, release);
	return out_n;
}

static void
launch_boost_init(uint32_t fast_mask, uint32_t allowed_mask)
{
	if (os_atomic_load(&launch_boost_ready, acquire) != 0) {
		lck_mtx_lock(&launch_boost_lck);
		launch_boost_fast_mask = fast_mask;
		launch_boost_allowed_mask = allowed_mask;
		lck_mtx_unlock(&launch_boost_lck);
		return;
	}
	uint32_t cfg_en = 0;
	uint32_t cfg_ms = ANN_LAUNCH_BOOST_DEFAULT_MS;

	PE_parse_boot_argn("launch_boost", &cfg_en, sizeof(cfg_en));
	PE_parse_boot_argn("launch_boost_ms", &cfg_ms, sizeof(cfg_ms));
	lck_mtx_lock(&launch_boost_lck);
	ann_launch_boost_init(&launch_boost_tbl, cfg_en != 0, cfg_ms);
	for (uint32_t i = 0; i < ANN_LAUNCH_BOOST_MAX_SLOTS; i++) {
		launch_boost_refs[i] = NULL;
	}
	launch_boost_fast_mask = fast_mask;
	launch_boost_allowed_mask = allowed_mask;
	os_atomic_store(&launch_boost_active_cnt, 0u, release);
	os_atomic_store(&launch_boost_ready, 1u, release);
	lck_mtx_unlock(&launch_boost_lck);
}

static bool
launch_boost_tick_and_unplace(uint64_t now, bool thermal_blocked, uint32_t fast_mask, uint32_t allowed_mask)
{
	struct ann_launch_boost_action actions[ANN_LAUNCH_BOOST_MAX_SLOTS];
	struct lb_pending_unplace pending[ANN_LAUNCH_BOOST_MAX_SLOTS];
	thread_t prev_refs[ANN_LAUNCH_BOOST_MAX_SLOTS];
	bool prev_placed[ANN_LAUNCH_BOOST_MAX_SLOTS];
	int prev_cpus[ANN_LAUNCH_BOOST_MAX_SLOTS];
	uint32_t pending_n = 0;
	bool active_now = false;

	if (os_atomic_load(&launch_boost_ready, acquire) == 0) {
		return false;
	}
	if (os_atomic_load(&launch_boost_active_cnt, acquire) == 0) {
		return false;
	}

	lck_mtx_lock(&launch_boost_lck);
	launch_boost_fast_mask = fast_mask;
	launch_boost_allowed_mask = allowed_mask;
	launch_boost_snapshot_locked(prev_refs, prev_placed, prev_cpus);

	/* Auto-clear any suspended, pidsuspended, or exiting main thread. */
	for (uint32_t i = 0; i < ANN_LAUNCH_BOOST_MAX_SLOTS; i++) {
		if (launch_boost_tbl.slots[i].active && launch_boost_refs[i] != NULL &&
		    annibale_thread_launch_is_stopped(launch_boost_refs[i])) {
			uint32_t dummy = 0;
			ann_lb_clear_slot(&launch_boost_tbl, i, ANN_LB_CANCEL_SUSPEND, actions, &dummy,
			    ANN_LAUNCH_BOOST_MAX_SLOTS);
		}
	}

	(void)ann_launch_boost_tick(&launch_boost_tbl, now, thermal_blocked, fast_mask, allowed_mask,
	    actions, ANN_LAUNCH_BOOST_MAX_SLOTS);
	pending_n = launch_boost_collect_cleared_locked(prev_refs, prev_placed, prev_cpus, pending);
	active_now = !thermal_blocked && ann_launch_boost_any_active(&launch_boost_tbl, now);
	lck_mtx_unlock(&launch_boost_lck);

	launch_boost_finish_unplace(pending, pending_n);
	return active_now;
}

/* Called strictly after park_measure/park_launch_sync ensures `recommended_mask` includes fast cores. */
static void
launch_boost_apply_pending(uint32_t recommended_mask)
{
	struct lb_pending_place to_place[ANN_LAUNCH_BOOST_MAX_SLOTS];
	uint32_t count = 0;

	if (os_atomic_load(&launch_boost_ready, acquire) == 0 ||
	    os_atomic_load(&launch_boost_active_cnt, acquire) == 0) {
		return;
	}

	lck_mtx_lock(&launch_boost_lck);
	for (uint32_t i = 0; i < ANN_LAUNCH_BOOST_MAX_SLOTS; i++) {
		struct ann_launch_boost_slot *s = &launch_boost_tbl.slots[i];
		if (s->active && !s->placed && launch_boost_refs[i] != NULL &&
		    (recommended_mask & (1u << s->target_cpu)) != 0) {
			thread_reference(launch_boost_refs[i]);
			to_place[count].thread = launch_boost_refs[i];
			to_place[count].tid = s->tid;
			to_place[count].target_cpu = (int)s->target_cpu;
			count++;
		}
	}
	lck_mtx_unlock(&launch_boost_lck);

	for (uint32_t i = 0; i < count; i++) {
		bool ok = annibale_thread_launch_place(to_place[i].thread, to_place[i].target_cpu, -1, true);
		bool need_undo = false;

		lck_mtx_lock(&launch_boost_lck);
		bool found = false;
		for (uint32_t j = 0; j < ANN_LAUNCH_BOOST_MAX_SLOTS; j++) {
			struct ann_launch_boost_slot *s = &launch_boost_tbl.slots[j];
			if (s->active && s->tid == to_place[i].tid &&
			    (int)s->target_cpu == to_place[i].target_cpu) {
				found = true;
				if (ok) {
					s->placed = true;
				} else {
					launch_boost_tbl.stats.place_failed++;
				}
				break;
			}
		}
		/* Slot was canceled while unlocked: immediately undo placement so no thread stays bound. */
		if (ok && !found) {
			need_undo = true;
		}
		lck_mtx_unlock(&launch_boost_lck);

		if (need_undo) {
			(void)annibale_thread_launch_place(to_place[i].thread, -1, to_place[i].target_cpu, false);
		}
		thread_deallocate(to_place[i].thread);
	}
}

void
annibale_launch_boost_exec(const char *path, uint32_t apptype, bool blocked,
    thread_t main_thread, task_t task)
{
	struct ann_launch_boost_action cancels[ANN_LAUNCH_BOOST_MAX_SLOTS];
	struct lb_pending_unplace pending[ANN_LAUNCH_BOOST_MAX_SLOTS];
	thread_t prev_refs[ANN_LAUNCH_BOOST_MAX_SLOTS];
	bool prev_placed[ANN_LAUNCH_BOOST_MAX_SLOTS];
	int prev_cpus[ANN_LAUNCH_BOOST_MAX_SLOTS];
	uint32_t cancel_n = 0, pending_n = 0, slot_idx = 0, target_cpu = 0;
	bool eligible, armed = false;

	if (os_atomic_load(&launch_boost_ready, acquire) == 0 || main_thread == NULL || task == NULL) {
		return;
	}
	eligible = ann_launch_boost_should_boost(path, apptype, blocked);
	if (!eligible && os_atomic_load(&launch_boost_active_cnt, relaxed) == 0) {
		return;
	}

	uint64_t tid = thread_tid(main_thread);
	uint64_t task_id = (uint64_t)(uintptr_t)task;
	uint64_t now = mach_absolute_time();

	lck_mtx_lock(&launch_boost_lck);
	launch_boost_snapshot_locked(prev_refs, prev_placed, prev_cpus);
	if (!eligible) {
		(void)ann_launch_boost_cancel_task(&launch_boost_tbl, task_id, ANN_LB_CANCEL_REEXEC,
		    cancels, ANN_LAUNCH_BOOST_MAX_SLOTS);
		pending_n = launch_boost_collect_cleared_locked(prev_refs, prev_placed, prev_cpus, pending);
	} else {
		uint64_t dur_ticks = 0, max_ticks = 0;
		bool thermal_blocked = batt_thermal_state >= 2 ||
		    (perf_domain[1].hot && perf_domain[1].limit == 0);

		nanoseconds_to_absolutetime((uint64_t)launch_boost_tbl.duration_ms * NSEC_PER_MSEC, &dur_ticks);
		nanoseconds_to_absolutetime((uint64_t)ANN_LAUNCH_BOOST_MAX_MS * NSEC_PER_MSEC, &max_ticks);
		armed = ann_launch_boost_begin(&launch_boost_tbl, tid, task_id, now, dur_ticks, max_ticks,
		    launch_boost_fast_mask, launch_boost_allowed_mask, thermal_blocked,
		    cancels, ANN_LAUNCH_BOOST_MAX_SLOTS, &cancel_n, &slot_idx, &target_cpu);
		(void)target_cpu;
		pending_n = launch_boost_collect_cleared_locked(prev_refs, prev_placed, prev_cpus, pending);
		if (armed && slot_idx < ANN_LAUNCH_BOOST_MAX_SLOTS) {
			/* Eviction or re-exec may reuse slot_idx while prev_refs[slot_idx] held the old thread. */
			if (launch_boost_refs[slot_idx] != NULL && pending_n < ANN_LAUNCH_BOOST_MAX_SLOTS) {
				pending[pending_n].thread = launch_boost_refs[slot_idx];
				pending[pending_n].expected_cpu = prev_cpus[slot_idx];
				pending[pending_n].was_placed = prev_placed[slot_idx];
				pending_n++;
			}
			thread_reference(main_thread);
			launch_boost_refs[slot_idx] = main_thread;
		}
		os_atomic_store(&launch_boost_active_cnt, launch_boost_tbl.active_count, release);
	}
	lck_mtx_unlock(&launch_boost_lck);

	launch_boost_finish_unplace(pending, pending_n);
	if (armed && governing) {
		thread_wakeup((event_t)&touch_at);
	}
}

void
annibale_launch_boost_cancel_thread(thread_t thread)
{
	struct ann_launch_boost_action cancels[ANN_LAUNCH_BOOST_MAX_SLOTS];
	struct lb_pending_unplace pending[ANN_LAUNCH_BOOST_MAX_SLOTS];
	thread_t prev_refs[ANN_LAUNCH_BOOST_MAX_SLOTS];
	bool prev_placed[ANN_LAUNCH_BOOST_MAX_SLOTS];
	int prev_cpus[ANN_LAUNCH_BOOST_MAX_SLOTS];
	uint32_t pending_n = 0;

	if (thread == NULL || os_atomic_load(&launch_boost_ready, acquire) == 0 ||
	    os_atomic_load(&launch_boost_active_cnt, relaxed) == 0) {
		return;
	}
	uint64_t tid = thread_tid(thread);

	lck_mtx_lock(&launch_boost_lck);
	launch_boost_snapshot_locked(prev_refs, prev_placed, prev_cpus);
	(void)ann_launch_boost_cancel_tid(&launch_boost_tbl, tid, ANN_LB_CANCEL_EXIT,
	    cancels, ANN_LAUNCH_BOOST_MAX_SLOTS);
	pending_n = launch_boost_collect_cleared_locked(prev_refs, prev_placed, prev_cpus, pending);
	lck_mtx_unlock(&launch_boost_lck);

	launch_boost_finish_unplace(pending, pending_n);
}

static int
launch_boost_enable_sysctl SYSCTL_HANDLER_ARGS
{
	struct ann_launch_boost_action cancels[ANN_LAUNCH_BOOST_MAX_SLOTS];
	struct lb_pending_unplace pending[ANN_LAUNCH_BOOST_MAX_SLOTS];
	thread_t prev_refs[ANN_LAUNCH_BOOST_MAX_SLOTS];
	bool prev_placed[ANN_LAUNCH_BOOST_MAX_SLOTS];
	int prev_cpus[ANN_LAUNCH_BOOST_MAX_SLOTS];
	uint32_t pending_n = 0;
	int value = 0, changed = 0;

	if (os_atomic_load(&launch_boost_ready, acquire) != 0) {
		lck_mtx_lock(&launch_boost_lck);
		value = launch_boost_tbl.enabled ? 1 : 0;
		lck_mtx_unlock(&launch_boost_lck);
	}
	int error = sysctl_io_number(req, value, sizeof(value), &value, &changed);
	if (error != 0 || !changed) {
		return error;
	}
	if (value < 0 || value > 1) {
		return EINVAL;
	}
	if (os_atomic_load(&launch_boost_ready, acquire) == 0) {
		return ENOTTY;
	}
	lck_mtx_lock(&launch_boost_lck);
	launch_boost_tbl.enabled = (value != 0);
	if (!launch_boost_tbl.enabled) {
		launch_boost_snapshot_locked(prev_refs, prev_placed, prev_cpus);
		(void)ann_launch_boost_cancel_all(&launch_boost_tbl, ANN_LB_CANCEL_DISABLE,
		    cancels, ANN_LAUNCH_BOOST_MAX_SLOTS);
		pending_n = launch_boost_collect_cleared_locked(prev_refs, prev_placed, prev_cpus, pending);
	}
	lck_mtx_unlock(&launch_boost_lck);

	launch_boost_finish_unplace(pending, pending_n);
	return 0;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, launch_boost, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, launch_boost_enable_sysctl, "I", "Opt-in bounded cold-launch fast-core boost for foreground .app main threads");

static int
launch_boost_ms_sysctl SYSCTL_HANDLER_ARGS
{
	int value = (int)ANN_LAUNCH_BOOST_DEFAULT_MS, changed = 0;

	if (os_atomic_load(&launch_boost_ready, acquire) != 0) {
		lck_mtx_lock(&launch_boost_lck);
		value = (int)launch_boost_tbl.duration_ms;
		lck_mtx_unlock(&launch_boost_lck);
	}
	int error = sysctl_io_number(req, value, sizeof(value), &value, &changed);
	if (error != 0 || !changed) {
		return error;
	}
	if (value < (int)ANN_LAUNCH_BOOST_MIN_MS || value > (int)ANN_LAUNCH_BOOST_MAX_MS) {
		return EINVAL;
	}
	if (os_atomic_load(&launch_boost_ready, acquire) == 0) {
		return ENOTTY;
	}
	lck_mtx_lock(&launch_boost_lck);
	launch_boost_tbl.duration_ms = (uint32_t)value;
	lck_mtx_unlock(&launch_boost_lck);
	return 0;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, launch_boost_ms, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, launch_boost_ms_sysctl, "I", "Cold-launch boost window duration in ms (50..1500)");

static int
launch_boost_state_sysctl SYSCTL_HANDLER_ARGS
{
	struct ann_launch_boost_stats st;
	uint32_t en = 0, act = 0, ms = ANN_LAUNCH_BOOST_DEFAULT_MS;
	char text[256];

	bzero(&st, sizeof(st));
	if (os_atomic_load(&launch_boost_ready, acquire) != 0) {
		lck_mtx_lock(&launch_boost_lck);
		en = launch_boost_tbl.enabled ? 1u : 0u;
		act = launch_boost_tbl.active_count;
		ms = launch_boost_tbl.duration_ms;
		st = launch_boost_tbl.stats;
		lck_mtx_unlock(&launch_boost_lck);
	}
	int n = snprintf(text, sizeof(text),
	    "enabled=%u active=%u ms=%u started=%u expired=%u susp=%u exit=%u reexec=%u therm=%u/%u dis=%u evict=%u fail=%u",
	    en, act, ms, st.started, st.expired, st.canceled_suspend, st.canceled_exit,
	    st.canceled_reexec, st.canceled_thermal, st.thermal_refused, st.canceled_disable,
	    st.evicted, st.place_failed);
	return SYSCTL_OUT(req, text, MIN((size_t)(n > 0 ? n : 0) + 1u, sizeof(text)));
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, launch_boost_state, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, launch_boost_state_sysctl, "A", "Cold-launch fast-core boost state and cancellation counters");
