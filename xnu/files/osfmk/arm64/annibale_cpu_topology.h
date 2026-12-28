/* SPDX-License-Identifier: MIT */
/*
 * REDMI K90 (annibale, SM8750) dual-cluster CPU topology classifier & Edge policy planner (P11 D1-D3).
 *
 * Pure C11 header with zero kernel dependencies when compiled with ANNIBALE_TOPOLOGY_HOST_TEST,
 * and directly includable by osfmk/arm64/machine_routines.c when building a dual-cluster
 * (ANNIBALE_DUAL_CLUSTER=1 -> MAX_CPU_CLUSTERS=2, __ARM_AMP__=1, CONFIG_SCHED_EDGE=1) candidate kernel.
 *
 * SM8750 MPIDR layout (xnuloader/platform_private.h):
 *   - Medium cores (physical 0..5, SCMI domain 0): Aff2=0, Aff1=0..5 -> 0x000..0x500 -> CLUSTER_TYPE_E
 *   - Prime cores  (physical 6..7, SCMI domain 1): Aff2=1, Aff1=0..1 -> 0x10000..0x10100 -> CLUSTER_TYPE_P
 *
 * Key invariants enforced:
 *   1. Unknown MPIDRs are rejected (never silently mapped to cluster 0).
 *   2. Duplicate MPIDRs and DT cluster-type conflicts are rejected.
 *   3. die_cluster_id = Aff2 (0 or 1) and cluster_core_id = Aff1 (0..5 or 0..1), avoiding XNU's
 *      MPIDR_CLUSTER_ID Aff1 extraction where medium core 5 (0x500) would collide with cluster 5.
 *   4. Logical cluster IDs follow first-appearance DT order (bootcpu=5 -> logical 0=E, 1=P;
 *      bootcpu=7 -> logical 0=P, 1=E). Never index psets by SCMI domain number!
 *   5. Edge matrix & thread-group preference planning handles BOTH P-boot (bootcpu=7) and
 *      E-boot (bootcpu=5, default since 2026-12-22): on E-boot, XNU's default Edge matrix sets
 *      E->P = no_spill while initializing all thread groups to boot_pset (E), which would strand
 *      P-cores at 0% utilization unless non-background E->P spill is explicitly configured.
 */
#ifndef _ARM64_ANNIBALE_CPU_TOPOLOGY_H_
#define _ARM64_ANNIBALE_CPU_TOPOLOGY_H_

#include <stdbool.h>
#include <stdint.h>

#define ANNIBALE_MAX_CPUS               8u
#define ANNIBALE_MAX_CLUSTERS           2u
#define ANNIBALE_MAX_PSETS              2u
#define ANNIBALE_EDGE_WEIGHT_SPILL      64u
#define ANNIBALE_PSET_OVERRIDE_NONE     (-1)

enum annibale_cluster_kind {
	ANNIBALE_CLUSTER_INVALID = -1,
	ANNIBALE_CLUSTER_SMP     = 0,
	ANNIBALE_CLUSTER_E       = 1,
	ANNIBALE_CLUSTER_P       = 2,
};

enum annibale_sched_bucket {
	ANNIBALE_BUCKET_FIXPRI   = 0,   /* ABOVEUI */
	ANNIBALE_BUCKET_SHARE_FG = 1,   /* UI */
	ANNIBALE_BUCKET_SHARE_IN = 2,   /* USER_INITIATED */
	ANNIBALE_BUCKET_SHARE_DF = 3,   /* NONUI */
	ANNIBALE_BUCKET_SHARE_UT = 4,   /* UTILITY */
	ANNIBALE_BUCKET_SHARE_BG = 5,   /* BACKGROUND */
	ANNIBALE_BUCKET_MAX      = 6,
};

struct annibale_mpidr_info {
	uint32_t phys_id;
	uint32_t phys_cluster;          /* Aff2: 0 = medium (SCMI 0), 1 = prime (SCMI 1) */
	uint32_t cluster_core_id;       /* Aff1: 0..5 for E, 0..1 for P */
	enum annibale_cluster_kind type;
};

struct annibale_dt_cpu_desc {
	uint32_t phys_id;
	int      dt_cluster_type_char;  /* 0 if absent, else 'E' or 'P' */
	bool     is_boot_cpu;
};

struct annibale_cpu_entry {
	uint32_t cpu_id;
	uint32_t phys_id;
	uint32_t cluster_id;
	uint32_t die_cluster_id;
	uint32_t cluster_core_id;
	int32_t  pset_id;
	enum annibale_cluster_kind type;
};

struct annibale_cluster_entry {
	uint32_t cluster_id;
	uint32_t die_cluster_id;
	uint32_t num_cpus;
	uint32_t first_cpu_id;
	uint64_t cpu_mask;
	enum annibale_cluster_kind type;
};

struct annibale_topology_result {
	uint32_t num_cpus;
	uint32_t num_clusters;
	int32_t  boot_cpu_id;
	int32_t  boot_cluster_id;
	int32_t  boot_pset_id;
	int32_t  e_pset_id;
	int32_t  p_pset_id;
	uint64_t e_cpu_mask;
	uint64_t p_cpu_mask;
	struct annibale_cpu_entry cpus[ANNIBALE_MAX_CPUS];
	struct annibale_cluster_entry clusters[ANNIBALE_MAX_CLUSTERS];
	bool     dual_class;            /* true iff both E and P psets have >= 1 CPU */
};

struct annibale_edge_link {
	uint8_t migration_weight;
	bool    migration_allowed;
	bool    steal_allowed;
};

struct annibale_edge_plan {
	bool active;                    /* false on single-class fallback */
	bool e_boot;
	int32_t boot_pset;
	int32_t e_pset;
	int32_t p_pset;
	/* [src_pset][dst_pset][bucket] */
	struct annibale_edge_link matrix[ANNIBALE_MAX_PSETS][ANNIBALE_MAX_PSETS][ANNIBALE_BUCKET_MAX];
	/* Thread-group default preferred pset and per-bucket overrides (ANNIBALE_PSET_OVERRIDE_NONE = inherit). */
	int32_t tg_preferred_pset;
	int32_t tg_bucket_override[ANNIBALE_BUCKET_MAX];
};

static inline bool
annibale_k90_classify_mpidr(uint32_t phys_id, int dt_cluster_type_char, struct annibale_mpidr_info *out)
{
	uint32_t aff0 = phys_id & 0xffu;
	uint32_t aff1 = (phys_id >> 8) & 0xffu;
	uint32_t aff2 = (phys_id >> 16) & 0xffu;
	uint32_t aff3 = (phys_id >> 24) & 0xffu;
	enum annibale_cluster_kind kind;

	if (aff3 != 0 || aff0 != 0) {
		return false;
	}
	if (aff2 == 0u && aff1 <= 5u) {
		kind = ANNIBALE_CLUSTER_E;
	} else if (aff2 == 1u && aff1 <= 1u) {
		kind = ANNIBALE_CLUSTER_P;
	} else {
		return false;
	}
	if (dt_cluster_type_char != 0) {
		if ((dt_cluster_type_char == 'E' && kind != ANNIBALE_CLUSTER_E) ||
		    (dt_cluster_type_char == 'P' && kind != ANNIBALE_CLUSTER_P) ||
		    (dt_cluster_type_char != 'E' && dt_cluster_type_char != 'P')) {
			return false;
		}
	}
	if (out != NULL) {
		out->phys_id = phys_id;
		out->phys_cluster = aff2;
		out->cluster_core_id = aff1;
		out->type = kind;
	}
	return true;
}

static inline bool
annibale_k90_build_topology(const struct annibale_dt_cpu_desc *dt_cpus, uint32_t dt_count,
    bool has_cpus_arg, uint32_t cpus_arg, bool has_cpumask_arg, uint64_t cpumask_arg,
    struct annibale_topology_result *res)
{
	int32_t phys_to_logical[ANNIBALE_MAX_CLUSTERS] = { -1, -1 };
	uint32_t cpu_limit = has_cpus_arg ? cpus_arg : ANNIBALE_MAX_CPUS;
	uint64_t mask_rem = has_cpumask_arg ? cpumask_arg : ~0ULL;

	if (res == NULL || dt_cpus == NULL || dt_count == 0) {
		return false;
	}
	if (has_cpus_arg && has_cpumask_arg) {
		return false;
	}
	if (cpu_limit == 0 || cpu_limit > ANNIBALE_MAX_CPUS) {
		return false;
	}
	if (has_cpumask_arg && cpumask_arg == 0) {
		return false;
	}
	for (uint32_t i = 0; i < ANNIBALE_MAX_CPUS; i++) {
		res->cpus[i] = (struct annibale_cpu_entry){ .pset_id = -1, .type = ANNIBALE_CLUSTER_INVALID };
	}
	for (uint32_t c = 0; c < ANNIBALE_MAX_CLUSTERS; c++) {
		res->clusters[c] = (struct annibale_cluster_entry){ .type = ANNIBALE_CLUSTER_INVALID };
	}
	res->num_cpus = 0;
	res->num_clusters = 0;
	res->boot_cpu_id = -1;
	res->boot_cluster_id = -1;
	res->boot_pset_id = -1;
	res->e_pset_id = -1;
	res->p_pset_id = -1;
	res->e_cpu_mask = 0;
	res->p_cpu_mask = 0;
	res->dual_class = false;

	for (uint32_t idx = 0; idx < dt_count; idx++) {
		bool is_boot = dt_cpus[idx].is_boot_cpu;
		bool enabled = (mask_rem & 1ULL) != 0;
		mask_rem >>= 1;

		if (is_boot && !enabled) {
			return false;
		}
		if (!is_boot && !enabled) {
			continue;
		}
		if (res->num_cpus >= cpu_limit - 1u && res->boot_cpu_id < 0 && !is_boot) {
			continue;
		}
		if (res->num_cpus >= cpu_limit) {
			break;
		}
		struct annibale_mpidr_info info;
		if (!annibale_k90_classify_mpidr(dt_cpus[idx].phys_id, dt_cpus[idx].dt_cluster_type_char, &info)) {
			return false;
		}
		for (uint32_t prev = 0; prev < res->num_cpus; prev++) {
			if (res->cpus[prev].phys_id == info.phys_id) {
				return false;
			}
		}
		int32_t logical_cluster = phys_to_logical[info.phys_cluster];
		if (logical_cluster < 0) {
			if (res->num_clusters >= ANNIBALE_MAX_CLUSTERS) {
				return false;
			}
			logical_cluster = (int32_t)res->num_clusters++;
			phys_to_logical[info.phys_cluster] = logical_cluster;
			res->clusters[logical_cluster].cluster_id = (uint32_t)logical_cluster;
			res->clusters[logical_cluster].die_cluster_id = info.phys_cluster;
			res->clusters[logical_cluster].type = info.type;
			res->clusters[logical_cluster].first_cpu_id = res->num_cpus;
		}
		uint32_t cid = res->num_cpus++;
		struct annibale_cpu_entry *ce = &res->cpus[cid];
		struct annibale_cluster_entry *cl = &res->clusters[logical_cluster];

		ce->cpu_id = cid;
		ce->phys_id = info.phys_id;
		ce->cluster_id = (uint32_t)logical_cluster;
		ce->die_cluster_id = info.phys_cluster;
		ce->cluster_core_id = info.cluster_core_id;
		ce->pset_id = logical_cluster; /* 1 pset per homogeneous cluster */
		ce->type = info.type;
		cl->num_cpus++;
		cl->cpu_mask |= 1ULL << cid;
		if (info.type == ANNIBALE_CLUSTER_E) {
			res->e_pset_id = logical_cluster;
			res->e_cpu_mask |= 1ULL << cid;
		} else {
			res->p_pset_id = logical_cluster;
			res->p_cpu_mask |= 1ULL << cid;
		}
		if (is_boot) {
			if (res->boot_cpu_id >= 0) {
				return false;
			}
			res->boot_cpu_id = (int32_t)cid;
			res->boot_cluster_id = logical_cluster;
			res->boot_pset_id = logical_cluster;
		}
	}
	if (res->boot_cpu_id < 0 || res->num_cpus == 0) {
		return false;
	}
	/* Verify exact disjoint pset partition covering all registered CPUs. */
	uint64_t expected_mask = (res->num_cpus == 64u) ? ~0ULL : ((1ULL << res->num_cpus) - 1ULL);
	if ((res->e_cpu_mask & res->p_cpu_mask) != 0) {
		return false;
	}
	if ((res->e_cpu_mask | res->p_cpu_mask) != expected_mask) {
		return false;
	}
	res->dual_class = res->e_pset_id >= 0 && res->p_pset_id >= 0 &&
	    res->e_cpu_mask != 0 && res->p_cpu_mask != 0;
	return true;
}

/*
 * Plan Edge migration/steal matrix and thread-group preferred pset overrides for either
 * P-boot (bootcpu=7) or E-boot (bootcpu=5, default on K90 since 2026-12-22).
 * Single-class topologies return active=false and all overrides=NONE.
 */
static inline void
annibale_edge_plan_policy(const struct annibale_topology_result *topo, bool enable_tg_bias,
    struct annibale_edge_plan *plan)
{
	struct annibale_edge_link free_spill = { 0u, true, true };
	struct annibale_edge_link weighted_spill = { ANNIBALE_EDGE_WEIGHT_SPILL, true, true };
	struct annibale_edge_link no_spill = { 0u, false, false };

	for (uint32_t s = 0; s < ANNIBALE_MAX_PSETS; s++) {
		for (uint32_t d = 0; d < ANNIBALE_MAX_PSETS; d++) {
			for (uint32_t b = 0; b < ANNIBALE_BUCKET_MAX; b++) {
				plan->matrix[s][d][b] = (s == d) ? free_spill : no_spill;
			}
		}
	}
	for (uint32_t b = 0; b < ANNIBALE_BUCKET_MAX; b++) {
		plan->tg_bucket_override[b] = ANNIBALE_PSET_OVERRIDE_NONE;
	}
	plan->boot_pset = topo->boot_pset_id;
	plan->e_pset = topo->e_pset_id;
	plan->p_pset = topo->p_pset_id;
	plan->tg_preferred_pset = topo->boot_pset_id;
	plan->e_boot = topo->boot_pset_id == topo->e_pset_id;
	plan->active = topo->dual_class;
	if (!topo->dual_class) {
		return;
	}
	for (uint32_t b = 0; b < ANNIBALE_BUCKET_MAX; b++) {
		/* P -> E weighted spill always permitted so saturated P cores spill cleanly to E. */
		plan->matrix[topo->p_pset_id][topo->e_pset_id][b] = weighted_spill;
		if (plan->e_boot) {
			/*
			 * On E-boot (bootcpu=5), all thread groups default to boot_pset (E). Allow
			 * E -> P spill for non-background buckets so heavy interactive/default work
			 * reaches P cores when E saturates, while keeping UT/BG strictly on E.
			 */
			bool allow_e_to_p = (b <= ANNIBALE_BUCKET_SHARE_DF);
			plan->matrix[topo->e_pset_id][topo->p_pset_id][b] = allow_e_to_p ? weighted_spill : no_spill;
		} else {
			/* On P-boot (bootcpu=7), keep stock Edge matrix: E -> P disabled. */
			plan->matrix[topo->e_pset_id][topo->p_pset_id][b] = no_spill;
		}
	}
	if (enable_tg_bias) {
		/* Selected ordinary app groups: keep UTILITY & BACKGROUND on E; interactive inherits P or E+spill. */
		plan->tg_bucket_override[ANNIBALE_BUCKET_SHARE_UT] = topo->e_pset_id;
		plan->tg_bucket_override[ANNIBALE_BUCKET_SHARE_BG] = topo->e_pset_id;
	}
}

static inline void
annibale_edge_plan_rollback(const struct annibale_topology_result *topo, struct annibale_edge_plan *plan)
{
	annibale_edge_plan_policy(topo, false, plan);
}

#endif /* _ARM64_ANNIBALE_CPU_TOPOLOGY_H_ */
