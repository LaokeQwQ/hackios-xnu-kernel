/*
 * Dual-cluster D1c/D3 thread-group preference policy, single-writer lifecycle/rollback
 * state machine, and lock-free SPSC scheduling diagnostic ring (K90 SM8750 Edge scheduler).
 *
 * Pure freestanding C11/C++17 header matching XNU 12377 osfmk/kern/{kern_types,thread_group}.h
 * and osfmk/arm/machine_routines.h contracts (docs/plan/2026-12-20-cpu-cluster-scheduling-design.md §4).
 */
#ifndef _OSFMK_ARM64_ANNIBALE_SCHED_POLICY_H
#define _OSFMK_ARM64_ANNIBALE_SCHED_POLICY_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

/* XNU 12377 perfcontrol_class_t & pset_id_t ABI constants (verified by static_assert in KERNEL). */
#define ANN_SCHED_CLASS_IDLE            1u
#define ANN_SCHED_CLASS_KERNEL          2u
#define ANN_SCHED_CLASS_REALTIME        3u
#define ANN_SCHED_CLASS_BACKGROUND      4u
#define ANN_SCHED_CLASS_UTILITY         5u
#define ANN_SCHED_CLASS_NONUI           6u
#define ANN_SCHED_CLASS_UI              7u
#define ANN_SCHED_CLASS_ABOVEUI         8u
#define ANN_SCHED_CLASS_USER_INITIATED  9u
#define ANN_SCHED_CLASS_MAX             10u

#define ANN_SCHED_PSET_INVALID          ((uint8_t)0xffu)
#define ANN_SCHED_OVERRIDE_NONE         ANN_SCHED_PSET_INVALID

/* Reserved system thread group IDs (osfmk/kern/thread_group.h). */
#define ANN_SCHED_TG_MAX_SYSTEM_ID      6ULL
#define ANN_SCHED_TG_FLAG_CRITICAL      0x4u

#define ANN_SCHED_POLICY_MAX_PENDING    64u
#define ANN_SCHED_POLICY_MAX_TRACKED    64u
#define ANN_SCHED_TRACE_RING_SIZE       64u     /* power of two */
#define ANN_SCHED_TRACE_RING_MASK       (ANN_SCHED_TRACE_RING_SIZE - 1u)
#define ANN_SCHED_MAX_TRACKED_THREADS   32u

enum ann_sched_policy_state {
	ANN_SCHED_POLICY_DISABLED = 0,
	ANN_SCHED_POLICY_ACTIVE = 1,
	ANN_SCHED_POLICY_STOPPING = 2,
};

enum ann_sched_policy_err {
	ANN_SCHED_OK = 0,
	ANN_SCHED_ERR_INVAL = -1,
	ANN_SCHED_ERR_NOT_EDGE = -2,
	ANN_SCHED_ERR_SINGLE_CLUSTER = -3,
	ANN_SCHED_ERR_SKIP_SYSTEM_TG = -4,
	ANN_SCHED_ERR_STOPPING = -5,
	ANN_SCHED_ERR_QUEUE_FULL = -6,
	ANN_SCHED_ERR_TRACK_FULL = -7,
};

struct ann_sched_policy_topology {
	bool    edge_enabled;
	uint8_t max_psets;
	bool    has_e;
	bool    has_p;
	uint8_t boot_pset;
	uint8_t e_pset;
	uint8_t p_pset;
};

struct ann_sched_pset_vector {
	uint8_t  preferred_pset;
	uint8_t  overrides[ANN_SCHED_CLASS_MAX];
	uint64_t options;       /* 0 by default (design §4.2: enqueue-only before MIGRATE_RUNNABLE) */
};

/*
 * Ops implemented by a sleepable kernel worker (NEVER invoked from csw/init/flags/deinit callbacks).
 * Caller retains TG via thread_group_find_by_id_and_retain(), checks identity/flags, applies
 * sched_perfcontrol_thread_group_preferred_psets_set(), and releases on every exit path.
 */
struct ann_sched_policy_ops {
	void  *ctx;
	void *(*retain_tg)(void *ctx, uint64_t tg_id, uint32_t *flags_out, bool *shared_out, void **mdata_out);
	void  (*release_tg)(void *ctx, void *tg_ref);
	void  (*apply_psets)(void *ctx, void *mdata, uint8_t preferred_pset,
	    const uint8_t overrides[ANN_SCHED_CLASS_MAX], uint64_t options);
};

struct ann_sched_policy_ctx {
	struct ann_sched_policy_topology topo;
	enum ann_sched_policy_state      state;
	uint32_t                         generation;
	uint64_t                         pending[ANN_SCHED_POLICY_MAX_PENDING];
	uint32_t                         pending_count;
	uint64_t                         applied[ANN_SCHED_POLICY_MAX_TRACKED];
	uint32_t                         applied_count;
	uint32_t                         stat_enqueued;
	uint32_t                         stat_deduped;
	uint32_t                         stat_dropped_full;
	uint32_t                         stat_applied;
	uint32_t                         stat_skipped_ineligible;
	uint32_t                         stat_vanished;
	uint32_t                         stat_reverted;
	uint32_t                         stat_revert_vanished;
};

static inline bool
ann_sched_topology_supports_policy(const struct ann_sched_policy_topology *t)
{
	if (t == NULL || !t->edge_enabled || t->max_psets < 2u || !t->has_e || !t->has_p) {
		return false;
	}
	if (t->e_pset >= t->max_psets || t->p_pset >= t->max_psets || t->e_pset == t->p_pset) {
		return false;
	}
	return t->boot_pset == t->e_pset || t->boot_pset == t->p_pset;
}

static inline enum ann_sched_policy_err
ann_sched_build_bg_ut_e_vector(const struct ann_sched_policy_topology *t, uint64_t options,
    struct ann_sched_pset_vector *out)
{
	if (t == NULL || out == NULL) {
		return ANN_SCHED_ERR_INVAL;
	}
	if (!t->edge_enabled || t->max_psets < 2u) {
		return ANN_SCHED_ERR_NOT_EDGE;
	}
	if (!ann_sched_topology_supports_policy(t)) {
		return ANN_SCHED_ERR_SINGLE_CLUSTER;
	}
	out->preferred_pset = t->boot_pset;
	for (uint32_t i = 0; i < ANN_SCHED_CLASS_MAX; i++) {
		out->overrides[i] = ANN_SCHED_OVERRIDE_NONE;
	}
	out->overrides[ANN_SCHED_CLASS_UTILITY] = t->e_pset;
	out->overrides[ANN_SCHED_CLASS_BACKGROUND] = t->e_pset;
	out->options = options;
	return ANN_SCHED_OK;
}

static inline enum ann_sched_policy_err
ann_sched_build_revert_vector(const struct ann_sched_policy_topology *t, struct ann_sched_pset_vector *out)
{
	if (t == NULL || out == NULL || t->boot_pset >= t->max_psets) {
		return ANN_SCHED_ERR_INVAL;
	}
	out->preferred_pset = t->boot_pset;
	for (uint32_t i = 0; i < ANN_SCHED_CLASS_MAX; i++) {
		out->overrides[i] = ANN_SCHED_OVERRIDE_NONE;
	}
	out->options = 0ULL;
	return ANN_SCHED_OK;
}

static inline bool
ann_sched_tg_eligible(uint64_t tg_id, uint32_t tg_flags, bool shared_across_tasks)
{
	if (tg_id <= ANN_SCHED_TG_MAX_SYSTEM_ID || tg_id == UINT64_MAX) {
		return false;
	}
	if ((tg_flags & ANN_SCHED_TG_FLAG_CRITICAL) != 0u || shared_across_tasks) {
		return false;
	}
	return true;
}

static inline enum ann_sched_policy_err
ann_sched_policy_start(struct ann_sched_policy_ctx *p, const struct ann_sched_policy_topology *topo)
{
	if (p == NULL || topo == NULL) {
		return ANN_SCHED_ERR_INVAL;
	}
	memset(p, 0, sizeof(*p));
	p->topo = *topo;
	if (!topo->edge_enabled || topo->max_psets < 2u) {
		p->state = ANN_SCHED_POLICY_DISABLED;
		return ANN_SCHED_ERR_NOT_EDGE;
	}
	if (!ann_sched_topology_supports_policy(topo)) {
		p->state = ANN_SCHED_POLICY_DISABLED;
		return ANN_SCHED_ERR_SINGLE_CLUSTER;
	}
	p->state = ANN_SCHED_POLICY_ACTIVE;
	p->generation = 1u;
	return ANN_SCHED_OK;
}

/* Non-blocking intake safe to call from perfcontrol callbacks (with caller-side leaf sync). */
static inline enum ann_sched_policy_err
ann_sched_policy_enqueue_tg(struct ann_sched_policy_ctx *p, uint64_t tg_id)
{
	if (p == NULL) {
		return ANN_SCHED_ERR_INVAL;
	}
	if (p->state != ANN_SCHED_POLICY_ACTIVE) {
		return ANN_SCHED_ERR_STOPPING;
	}
	if (tg_id <= ANN_SCHED_TG_MAX_SYSTEM_ID || tg_id == UINT64_MAX) {
		p->stat_skipped_ineligible++;
		return ANN_SCHED_ERR_SKIP_SYSTEM_TG;
	}
	for (uint32_t i = 0; i < p->pending_count; i++) {
		if (p->pending[i] == tg_id) {
			p->stat_deduped++;
			return ANN_SCHED_OK;
		}
	}
	for (uint32_t i = 0; i < p->applied_count; i++) {
		if (p->applied[i] == tg_id) {
			p->stat_deduped++;
			return ANN_SCHED_OK;
		}
	}
	if (p->pending_count >= ANN_SCHED_POLICY_MAX_PENDING) {
		p->stat_dropped_full++;
		return ANN_SCHED_ERR_QUEUE_FULL;
	}
	p->pending[p->pending_count++] = tg_id;
	p->stat_enqueued++;
	return ANN_SCHED_OK;
}

/* Sleepable worker drain: retains TG, validates identity/gen, applies vector, releases on all exits. */
static inline uint32_t
ann_sched_policy_drain_pending(struct ann_sched_policy_ctx *p, const struct ann_sched_policy_ops *ops,
    uint64_t options)
{
	struct ann_sched_pset_vector vec;
	uint32_t processed = 0;

	if (p == NULL || ops == NULL || ops->retain_tg == NULL || ops->release_tg == NULL ||
	    ops->apply_psets == NULL || p->state != ANN_SCHED_POLICY_ACTIVE) {
		return 0u;
	}
	if (ann_sched_build_bg_ut_e_vector(&p->topo, options, &vec) != ANN_SCHED_OK) {
		return 0u;
	}
	while (p->pending_count > 0u && p->state == ANN_SCHED_POLICY_ACTIVE) {
		uint64_t tg_id = p->pending[0];
		uint32_t flags = 0u;
		bool shared = false;
		void *mdata = NULL;
		void *tg_ref;

		if (p->pending_count > 1u) {
			memmove(&p->pending[0], &p->pending[1], (p->pending_count - 1u) * sizeof(p->pending[0]));
		}
		p->pending_count--;
		processed++;

		tg_ref = ops->retain_tg(ops->ctx, tg_id, &flags, &shared, &mdata);
		if (tg_ref == NULL) {
			p->stat_vanished++;
			continue;
		}
		if (!ann_sched_tg_eligible(tg_id, flags, shared) || mdata == NULL) {
			p->stat_skipped_ineligible++;
			ops->release_tg(ops->ctx, tg_ref);
			continue;
		}
		if (p->applied_count >= ANN_SCHED_POLICY_MAX_TRACKED) {
			p->stat_dropped_full++;
			ops->release_tg(ops->ctx, tg_ref);
			continue;
		}
		ops->apply_psets(ops->ctx, mdata, vec.preferred_pset, vec.overrides, vec.options);
		p->applied[p->applied_count++] = tg_id;
		p->stat_applied++;
		ops->release_tg(ops->ctx, tg_ref);
	}
	return processed;
}

/* Disable policy: reject new requests, drop pending, revert all still-live modified TGs to boot_pset. */
static inline enum ann_sched_policy_err
ann_sched_policy_stop_and_revert(struct ann_sched_policy_ctx *p, const struct ann_sched_policy_ops *ops)
{
	struct ann_sched_pset_vector rev;

	if (p == NULL || ops == NULL || ops->retain_tg == NULL || ops->release_tg == NULL ||
	    ops->apply_psets == NULL) {
		return ANN_SCHED_ERR_INVAL;
	}
	p->state = ANN_SCHED_POLICY_STOPPING;
	p->generation++;
	p->pending_count = 0u;

	if (ann_sched_build_revert_vector(&p->topo, &rev) != ANN_SCHED_OK) {
		p->applied_count = 0u;
		p->state = ANN_SCHED_POLICY_DISABLED;
		return ANN_SCHED_ERR_INVAL;
	}
	for (uint32_t i = 0; i < p->applied_count; i++) {
		uint32_t flags = 0u;
		bool shared = false;
		void *mdata = NULL;
		void *tg_ref = ops->retain_tg(ops->ctx, p->applied[i], &flags, &shared, &mdata);

		if (tg_ref == NULL) {
			p->stat_revert_vanished++;
			continue;
		}
		if (mdata != NULL) {
			ops->apply_psets(ops->ctx, mdata, rev.preferred_pset, rev.overrides, rev.options);
			p->stat_reverted++;
		}
		ops->release_tg(ops->ctx, tg_ref);
	}
	p->applied_count = 0u;
	p->state = ANN_SCHED_POLICY_DISABLED;
	return ANN_SCHED_OK;
}

/* ---- Lock-free SPSC diagnostic ring & gap-aware cross-pset migration tracker (§4.3 / §4.4) ---- */

enum ann_sched_trace_event {
	ANN_SCHED_EV_CSW_IN = 1,
	ANN_SCHED_EV_CSW_OUT = 2,
};

struct ann_sched_trace_rec {
	uint64_t timestamp;
	uint64_t tid;
	uint64_t tg_id;
	uint32_t seq;           /* non-zero published sequence; 0 = empty/in-progress */
	uint8_t  cls;
	uint8_t  cpu;
	uint8_t  pset;
	uint8_t  event;
};

struct ann_sched_trace_ring {
	struct ann_sched_trace_rec slots[ANN_SCHED_TRACE_RING_SIZE];
	uint32_t                   head;
	uint32_t                   tail;
	uint32_t                   next_seq;
	uint32_t                   dropped;
	uint32_t                   nested_drops;
	uint32_t                   in_write;
};

static inline void
ann_sched_trace_init(struct ann_sched_trace_ring *r)
{
	if (r == NULL) {
		return;
	}
	memset(r, 0, sizeof(*r));
	r->next_seq = 1u;
}

static inline bool
ann_sched_trace_write(struct ann_sched_trace_ring *r, uint64_t ts, uint64_t tid, uint64_t tg_id,
    uint8_t cls, uint8_t cpu, uint8_t pset, uint8_t event)
{
	uint32_t idx, seq;

	if (r == NULL) {
		return false;
	}
	if (__atomic_exchange_n(&r->in_write, 1u, __ATOMIC_ACQUIRE) != 0u) {
		r->nested_drops++;
		return false;
	}
	idx = r->head & ANN_SCHED_TRACE_RING_MASK;
	if (__atomic_load_n(&r->slots[idx].seq, __ATOMIC_ACQUIRE) != 0u) {
		r->dropped++;
		__atomic_store_n(&r->in_write, 0u, __ATOMIC_RELEASE);
		return false;
	}
	seq = r->next_seq++;
	if (seq == 0u) {
		seq = r->next_seq++;
	}
	r->slots[idx].timestamp = ts;
	r->slots[idx].tid = tid;
	r->slots[idx].tg_id = tg_id;
	r->slots[idx].cls = cls;
	r->slots[idx].cpu = cpu;
	r->slots[idx].pset = pset;
	r->slots[idx].event = event;
	r->head++;
	__atomic_store_n(&r->slots[idx].seq, seq, __ATOMIC_RELEASE);
	__atomic_store_n(&r->in_write, 0u, __ATOMIC_RELEASE);
	return true;
}

static inline bool
ann_sched_trace_read(struct ann_sched_trace_ring *r, struct ann_sched_trace_rec *out)
{
	uint32_t idx, seq;

	if (r == NULL || out == NULL) {
		return false;
	}
	idx = r->tail & ANN_SCHED_TRACE_RING_MASK;
	seq = __atomic_load_n(&r->slots[idx].seq, __ATOMIC_ACQUIRE);
	if (seq == 0u) {
		return false;
	}
	*out = r->slots[idx];
	__atomic_store_n(&r->slots[idx].seq, 0u, __ATOMIC_RELEASE);
	r->tail++;
	return true;
}

struct ann_sched_thread_track {
	uint64_t tid;
	uint64_t last_in_ts;
	uint8_t  last_pset;
	uint8_t  last_cls;
	bool     valid;
	bool     on_core;
};

struct ann_sched_window_stats {
	uint64_t class_time[ANN_SCHED_CLASS_MAX];
	uint32_t migrations;
	uint32_t gaps;
	uint32_t expected_seq;
	uint64_t window_start;
	struct ann_sched_thread_track threads[ANN_SCHED_MAX_TRACKED_THREADS];
};

static inline void
ann_sched_stats_init(struct ann_sched_window_stats *st, uint64_t start_ts)
{
	if (st == NULL) {
		return;
	}
	memset(st, 0, sizeof(*st));
	st->expected_seq = 1u;
	st->window_start = start_ts;
}

static inline void
ann_sched_stats_break_all(struct ann_sched_window_stats *st)
{
	for (uint32_t i = 0; i < ANN_SCHED_MAX_TRACKED_THREADS; i++) {
		st->threads[i].valid = false;
		st->threads[i].on_core = false;
	}
}

/* Split open on-core intervals cleanly at window boundary end_ts and return prior totals. */
static inline void
ann_sched_stats_roll_window(struct ann_sched_window_stats *st, uint64_t end_ts,
    uint64_t out_class_time[ANN_SCHED_CLASS_MAX], uint32_t *out_migrations, uint32_t *out_gaps)
{
	if (st == NULL) {
		return;
	}
	for (uint32_t i = 0; i < ANN_SCHED_MAX_TRACKED_THREADS; i++) {
		struct ann_sched_thread_track *tr = &st->threads[i];
		if (tr->valid && tr->on_core && end_ts > tr->last_in_ts && tr->last_cls < ANN_SCHED_CLASS_MAX) {
			st->class_time[tr->last_cls] += end_ts - tr->last_in_ts;
			tr->last_in_ts = end_ts;
		}
	}
	if (out_class_time != NULL) {
		memcpy(out_class_time, st->class_time, sizeof(st->class_time));
	}
	if (out_migrations != NULL) {
		*out_migrations = st->migrations;
	}
	if (out_gaps != NULL) {
		*out_gaps = st->gaps;
	}
	memset(st->class_time, 0, sizeof(st->class_time));
	st->migrations = 0u;
	st->gaps = 0u;
	st->window_start = end_ts;
}

static inline void
ann_sched_stats_consume(struct ann_sched_window_stats *st, const struct ann_sched_trace_rec *rec)
{
	struct ann_sched_thread_track *slot = NULL;

	if (st == NULL || rec == NULL) {
		return;
	}
	if (rec->seq != st->expected_seq) {
		st->gaps++;
		ann_sched_stats_break_all(st);
	}
	st->expected_seq = rec->seq + 1u;
	if (st->expected_seq == 0u) {
		st->expected_seq = 1u;
	}
	for (uint32_t i = 0; i < ANN_SCHED_MAX_TRACKED_THREADS; i++) {
		if (st->threads[i].valid && st->threads[i].tid == rec->tid) {
			slot = &st->threads[i];
			break;
		}
		if (slot == NULL && !st->threads[i].valid) {
			slot = &st->threads[i];
		}
	}
	if (slot == NULL) {
		return;
	}
	if (rec->event == ANN_SCHED_EV_CSW_IN) {
		if (slot->valid && slot->last_pset != rec->pset) {
			st->migrations++;
		}
		slot->valid = true;
		slot->tid = rec->tid;
		slot->on_core = true;
		slot->last_in_ts = rec->timestamp;
		slot->last_pset = rec->pset;
		slot->last_cls = rec->cls;
	} else if (rec->event == ANN_SCHED_EV_CSW_OUT) {
		if (slot->valid && slot->on_core && rec->timestamp > slot->last_in_ts &&
		    slot->last_cls < ANN_SCHED_CLASS_MAX) {
			st->class_time[slot->last_cls] += rec->timestamp - slot->last_in_ts;
		}
		if (slot->valid) {
			slot->on_core = false;
			slot->last_pset = rec->pset;
		}
	}
}

#ifdef __cplusplus
}
#endif

#endif /* _OSFMK_ARM64_ANNIBALE_SCHED_POLICY_H */
