#!/usr/bin/env python3
"""Host ASan+UBSan tests for K90 SM8750 dual-cluster CPU topology classifier and Edge policy planner (P11 D1-D3)."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
INC_DIR = ROOT / "xnu/files/osfmk/arm64"

SOURCE = r'''
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "annibale_cpu_topology.h"

/* Helper: simulate xnuloader's DT order for a given bootcpu with core 0 parked by loader.
 * Order matches xnuloader/loader_05_layout_run_kernel.inc (bootcpu first, then nearest/highest). */
static void test_p_boot_permutations(void)
{
    /* Standard loader order when bootcpu=7, core 0 resident: 7, 6, 5, 4, 3, 2, 1 */
    const struct annibale_dt_cpu_desc dt_pboot[7] = {
        { 0x10100, 0, true  }, /* phys 7 (P) */
        { 0x10000, 0, false }, /* phys 6 (P) */
        { 0x00500, 0, false }, /* phys 5 (E) */
        { 0x00400, 0, false }, /* phys 4 (E) */
        { 0x00300, 0, false }, /* phys 3 (E) */
        { 0x00200, 0, false }, /* phys 2 (E) */
        { 0x00100, 0, false }, /* phys 1 (E) */
    };
    struct annibale_topology_result topo;
    struct annibale_edge_plan plan;

    /* 1. cpus=1 -> single P (0x01), dual_class=false -> Edge policy disabled */
    assert(annibale_k90_build_topology(dt_pboot, 7, true, 1, false, 0, &topo));
    assert(topo.num_cpus == 1 && topo.num_clusters == 1 && !topo.dual_class);
    assert(topo.p_cpu_mask == 0x01 && topo.e_cpu_mask == 0x00 && topo.p_pset_id == 0 && topo.e_pset_id == -1);
    annibale_edge_plan_policy(&topo, true, &plan);
    assert(!plan.active && plan.tg_bucket_override[ANNIBALE_BUCKET_SHARE_BG] == ANNIBALE_PSET_OVERRIDE_NONE);

    /* 2. cpus=2 -> P only (0x03), single-class fallback */
    assert(annibale_k90_build_topology(dt_pboot, 7, true, 2, false, 0, &topo));
    assert(topo.num_cpus == 2 && topo.num_clusters == 1 && !topo.dual_class);
    assert(topo.p_cpu_mask == 0x03 && topo.e_cpu_mask == 0x00);

    /* 3. cpus=4 -> 7,6 (P=0x03, logical 0) + 5,4 (E=0x0c, logical 1); opposite of SCMI domain order! */
    assert(annibale_k90_build_topology(dt_pboot, 7, true, 4, false, 0, &topo));
    assert(topo.num_cpus == 4 && topo.num_clusters == 2 && topo.dual_class);
    assert(topo.p_cpu_mask == 0x03 && topo.e_cpu_mask == 0x0c);
    assert(topo.p_pset_id == 0 && topo.e_pset_id == 1 && topo.boot_pset_id == 0);
    /* Verify medium core 5 (0x500) got die_cluster_id=0, cluster_core_id=5 (NOT cluster 5!). */
    assert(topo.cpus[2].phys_id == 0x500 && topo.cpus[2].die_cluster_id == 0 && topo.cpus[2].cluster_core_id == 5);
    annibale_edge_plan_policy(&topo, true, &plan);
    assert(plan.active && !plan.e_boot);
    assert(plan.matrix[0][1][ANNIBALE_BUCKET_SHARE_FG].migration_allowed &&
           plan.matrix[0][1][ANNIBALE_BUCKET_SHARE_FG].migration_weight == 64);
    assert(!plan.matrix[1][0][ANNIBALE_BUCKET_SHARE_FG].migration_allowed);
    assert(plan.tg_bucket_override[ANNIBALE_BUCKET_SHARE_UT] == 1);
    assert(plan.tg_bucket_override[ANNIBALE_BUCKET_SHARE_BG] == 1);
    assert(plan.tg_bucket_override[ANNIBALE_BUCKET_SHARE_FG] == ANNIBALE_PSET_OVERRIDE_NONE);
    annibale_edge_plan_rollback(&topo, &plan);
    assert(plan.tg_bucket_override[ANNIBALE_BUCKET_SHARE_UT] == ANNIBALE_PSET_OVERRIDE_NONE);
    assert(plan.tg_bucket_override[ANNIBALE_BUCKET_SHARE_BG] == ANNIBALE_PSET_OVERRIDE_NONE);

    /* 4. cpus=7 -> P=0x03, E=0x7c; check core 1 (0x100, Aff1=1 Aff2=0) vs core 7 (0x10100, Aff1=1 Aff2=1) */
    assert(annibale_k90_build_topology(dt_pboot, 7, true, 7, false, 0, &topo));
    assert(topo.num_cpus == 7 && topo.num_clusters == 2 && topo.dual_class);
    assert(topo.p_cpu_mask == 0x03 && topo.e_cpu_mask == 0x7c);
    assert(topo.cpus[0].phys_id == 0x10100 && topo.cpus[0].die_cluster_id == 1 && topo.cpus[0].cluster_core_id == 1 && topo.cpus[0].type == ANNIBALE_CLUSTER_P);
    assert(topo.cpus[6].phys_id == 0x00100 && topo.cpus[6].die_cluster_id == 0 && topo.cpus[6].cluster_core_id == 1 && topo.cpus[6].type == ANNIBALE_CLUSTER_E);

    /* 5. cpumask=0x15 (bits 0, 2, 4 -> phys 7, 5, 3): P=0x01, E=0x06 */
    assert(annibale_k90_build_topology(dt_pboot, 7, false, 0, true, 0x15, &topo));
    assert(topo.num_cpus == 3 && topo.num_clusters == 2 && topo.dual_class);
    assert(topo.p_cpu_mask == 0x01 && topo.e_cpu_mask == 0x06);
}

static void test_e_boot_dec22_default(void)
{
    /* K90 Dec 22+ default (cpumask=0x3f bootcpu=5): 5(E), 6(P), 4(E), 7(P), 3(E), 2(E) */
    const struct annibale_dt_cpu_desc dt_eboot[6] = {
        { 0x00500, 'E', true  },
        { 0x10000, 'P', false },
        { 0x00400, 'E', false },
        { 0x10100, 'P', false },
        { 0x00300, 'E', false },
        { 0x00200, 'E', false },
    };
    struct annibale_topology_result topo;
    struct annibale_edge_plan plan;

    assert(annibale_k90_build_topology(dt_eboot, 6, false, 0, true, 0x3f, &topo));
    assert(topo.num_cpus == 6 && topo.num_clusters == 2 && topo.dual_class);
    assert(topo.boot_pset_id == 0 && topo.e_pset_id == 0 && topo.p_pset_id == 1);
    assert(topo.e_cpu_mask == 0x35 && topo.p_cpu_mask == 0x0a);

    /* E-boot Edge plan MUST open E->P weighted spill for non-background buckets while keeping UT/BG on E. */
    annibale_edge_plan_policy(&topo, true, &plan);
    assert(plan.active && plan.e_boot);
    assert(plan.matrix[0][1][ANNIBALE_BUCKET_FIXPRI].migration_allowed);
    assert(plan.matrix[0][1][ANNIBALE_BUCKET_SHARE_FG].migration_allowed);
    assert(plan.matrix[0][1][ANNIBALE_BUCKET_SHARE_IN].migration_allowed);
    assert(plan.matrix[0][1][ANNIBALE_BUCKET_SHARE_DF].migration_allowed);
    assert(!plan.matrix[0][1][ANNIBALE_BUCKET_SHARE_UT].migration_allowed);
    assert(!plan.matrix[0][1][ANNIBALE_BUCKET_SHARE_BG].migration_allowed);
    assert(plan.matrix[1][0][ANNIBALE_BUCKET_SHARE_FG].migration_allowed);
    assert(plan.tg_bucket_override[ANNIBALE_BUCKET_SHARE_UT] == 0);
    assert(plan.tg_bucket_override[ANNIBALE_BUCKET_SHARE_BG] == 0);
}

static void test_rejection_cases(void)
{
    struct annibale_topology_result topo;
    struct annibale_mpidr_info info;

    /* Unknown MPIDRs rejected (never mapped to domain 0). */
    assert(!annibale_k90_classify_mpidr(0x00600, 0, &info));
    assert(!annibale_k90_classify_mpidr(0x10200, 0, &info));
    assert(!annibale_k90_classify_mpidr(0x20000, 0, &info));
    assert(!annibale_k90_classify_mpidr(0x00001, 0, &info));
    assert(!annibale_k90_classify_mpidr(0x01000000, 0, &info));
    /* DT cluster-type conflict rejected. */
    assert(!annibale_k90_classify_mpidr(0x00500, 'P', &info));
    assert(!annibale_k90_classify_mpidr(0x10100, 'E', &info));
    assert(!annibale_k90_classify_mpidr(0x00500, 'M', &info));
    /* Core 0 (0x000) valid E core if present. */
    assert(annibale_k90_classify_mpidr(0x00000, 'E', &info) && info.phys_cluster == 0 && info.cluster_core_id == 0);

    /* Duplicate MPIDR rejected. */
    const struct annibale_dt_cpu_desc dup[2] = {
        { 0x00500, 0, true },
        { 0x00500, 0, false },
    };
    assert(!annibale_k90_build_topology(dup, 2, false, 0, false, 0, &topo));

    /* Simultaneous cpus= and cpumask= rejected. */
    const struct annibale_dt_cpu_desc valid_one[1] = { { 0x00500, 0, true } };
    assert(!annibale_k90_build_topology(valid_one, 1, true, 1, true, 1, &topo));
    /* Empty cpumask rejected. */
    assert(!annibale_k90_build_topology(valid_one, 1, false, 0, true, 0, &topo));
    /* Boot CPU disabled in cpumask rejected. */
    const struct annibale_dt_cpu_desc boot_masked[2] = {
        { 0x00500, 0, true },
        { 0x10000, 0, false },
    };
    assert(!annibale_k90_build_topology(boot_masked, 2, false, 0, true, 0x2, &topo));
    /* Missing boot CPU rejected. */
    const struct annibale_dt_cpu_desc no_boot[1] = { { 0x00500, 0, false } };
    assert(!annibale_k90_build_topology(no_boot, 1, false, 0, false, 0, &topo));
}

int main(void)
{
    test_p_boot_permutations();
    test_e_boot_dec22_default();
    test_rejection_cases();
    puts("PASS: K90 dual-cluster CPU topology classifier and Edge policy planner (ASan+UBSan)");
    return 0;
}
'''

with tempfile.TemporaryDirectory(prefix="annibale-cpu-topology-") as tmp:
    src = Path(tmp) / "test_topo.c"
    exe = Path(tmp) / "test_topo"
    src.write_text(SOURCE)
    subprocess.run([
        "cc", "-std=c11", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
        "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
        "-I", str(INC_DIR), str(src), "-o", str(exe),
    ], check=True)
    subprocess.run([str(exe)], check=True)
