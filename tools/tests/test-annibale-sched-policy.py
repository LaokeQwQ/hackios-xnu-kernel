#!/usr/bin/env python3
"""Host ASan+UBSan and real XNU 12377 Clang verification for D1c/D3 annibale_sched_policy.h."""
import json
import pathlib
import subprocess
import sys
import tempfile

KERNEL_ROOT = pathlib.Path(__file__).resolve().parents[2]
XNU_SRC = KERNEL_ROOT / "xnu-src/xnu-12377.121.6"
OSFMK_BUILD = KERNEL_ROOT / "build/DEVELOPMENT_ARM64_BCM2837/osfmk/DEVELOPMENT"
OSFMK_HDRS = KERNEL_ROOT / "xnu/files/osfmk"

HARNESS = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "arm64/annibale_sched_policy.h"

struct mock_tg {
    uint64_t id;
    uint32_t flags;
    bool     shared;
    bool     alive;
    int      refcnt;
    uint8_t  preferred_pset;
    uint8_t  overrides[ANN_SCHED_CLASS_MAX];
    uint64_t last_options;
    unsigned apply_calls;
};

struct mock_env {
    struct mock_tg tgs[8];
    unsigned       count;
    unsigned       total_retains;
    unsigned       total_releases;
};

static void *mock_retain(void *ctx, uint64_t tg_id, uint32_t *flags_out, bool *shared_out, void **mdata_out) {
    struct mock_env *e = (struct mock_env *)ctx;
    for (unsigned i = 0; i < e->count; i++) {
        if (e->tgs[i].id == tg_id && e->tgs[i].alive) {
            e->tgs[i].refcnt++;
            e->total_retains++;
            *flags_out = e->tgs[i].flags;
            *shared_out = e->tgs[i].shared;
            *mdata_out = &e->tgs[i];
            return &e->tgs[i];
        }
    }
    return NULL;
}

static void mock_release(void *ctx, void *tg_ref) {
    struct mock_env *e = (struct mock_env *)ctx;
    struct mock_tg *tg = (struct mock_tg *)tg_ref;
    assert(tg != NULL && tg->refcnt > 0);
    tg->refcnt--;
    e->total_releases++;
}

static void mock_apply(void *ctx, void *mdata, uint8_t preferred_pset,
    const uint8_t overrides[ANN_SCHED_CLASS_MAX], uint64_t options) {
    (void)ctx;
    struct mock_tg *tg = (struct mock_tg *)mdata;
    assert(tg != NULL && tg->refcnt > 0);
    tg->preferred_pset = preferred_pset;
    memcpy(tg->overrides, overrides, ANN_SCHED_CLASS_MAX);
    tg->last_options = options;
    tg->apply_calls++;
}

static void init_mock_tg(struct mock_tg *tg, uint64_t id, uint32_t flags, bool shared, bool alive) {
    memset(tg, 0, sizeof(*tg));
    tg->id = id;
    tg->flags = flags;
    tg->shared = shared;
    tg->alive = alive;
}

int main(void) {
    struct ann_sched_policy_ctx pol;
    struct ann_sched_pset_vector vec;

    /* 1. Non-Edge / single-cluster rejection (design §5). */
    struct ann_sched_policy_topology single = { false, 1u, true, false, 0u, 0u, ANN_SCHED_PSET_INVALID };
    assert(ann_sched_policy_start(&pol, &single) == ANN_SCHED_ERR_NOT_EDGE);
    assert(pol.state == ANN_SCHED_POLICY_DISABLED);
    assert(ann_sched_build_bg_ut_e_vector(&single, 0ULL, &vec) == ANN_SCHED_ERR_NOT_EDGE);

    struct ann_sched_policy_topology p_only = { true, 2u, false, true, 0u, ANN_SCHED_PSET_INVALID, 0u };
    assert(ann_sched_policy_start(&pol, &p_only) == ANN_SCHED_ERR_SINGLE_CLUSTER);
    assert(pol.state == ANN_SCHED_POLICY_DISABLED);

    /* 2. Valid P-boot 2-pset Edge policy vector (P=0, E=1) and E-boot (E=0, P=1). */
    struct ann_sched_policy_topology p_boot = { true, 2u, true, true, 0u, 1u, 0u };
    assert(ann_sched_build_bg_ut_e_vector(&p_boot, 0ULL, &vec) == ANN_SCHED_OK);
    assert(vec.preferred_pset == 0u && vec.options == 0ULL);
    assert(vec.overrides[ANN_SCHED_CLASS_BACKGROUND] == 1u);
    assert(vec.overrides[ANN_SCHED_CLASS_UTILITY] == 1u);
    assert(vec.overrides[ANN_SCHED_CLASS_UI] == ANN_SCHED_OVERRIDE_NONE);
    assert(vec.overrides[ANN_SCHED_CLASS_ABOVEUI] == ANN_SCHED_OVERRIDE_NONE);
    assert(vec.overrides[ANN_SCHED_CLASS_USER_INITIATED] == ANN_SCHED_OVERRIDE_NONE);
    assert(vec.overrides[ANN_SCHED_CLASS_NONUI] == ANN_SCHED_OVERRIDE_NONE);

    struct ann_sched_policy_topology e_boot = { true, 2u, true, true, 0u, 0u, 1u };
    assert(ann_sched_build_bg_ut_e_vector(&e_boot, 0ULL, &vec) == ANN_SCHED_OK);
    assert(vec.preferred_pset == 0u && vec.overrides[ANN_SCHED_CLASS_BACKGROUND] == 0u);
    assert(vec.overrides[ANN_SCHED_CLASS_UTILITY] == 0u);

    /* 3. Lifecycle: system/critical/shared skip, duplicate dedup, vanished TG, and rollback on exit. */
    struct mock_env env;
    memset(&env, 0, sizeof(env));
    env.count = 5u;
    init_mock_tg(&env.tgs[0], 101ULL, 0x2u, false, true); /* normal app */
    init_mock_tg(&env.tgs[1], 102ULL, 0x2u, false, true); /* app that exits before rollback */
    init_mock_tg(&env.tgs[2], 103ULL, ANN_SCHED_TG_FLAG_CRITICAL, false, true); /* compositor */
    init_mock_tg(&env.tgs[3], 104ULL, 0x2u, true,  true); /* cross-task shared */
    init_mock_tg(&env.tgs[4], 105ULL, 0x2u, false, false); /* exited before worker ran */
    struct ann_sched_policy_ops ops = { &env, mock_retain, mock_release, mock_apply };

    assert(ann_sched_policy_start(&pol, &p_boot) == ANN_SCHED_OK);
    assert(ann_sched_policy_enqueue_tg(&pol, 0ULL) == ANN_SCHED_ERR_SKIP_SYSTEM_TG);
    assert(ann_sched_policy_enqueue_tg(&pol, 6ULL) == ANN_SCHED_ERR_SKIP_SYSTEM_TG);
    assert(ann_sched_policy_enqueue_tg(&pol, 101ULL) == ANN_SCHED_OK);
    assert(ann_sched_policy_enqueue_tg(&pol, 101ULL) == ANN_SCHED_OK); /* duplicate */
    assert(pol.stat_deduped == 1u);
    assert(ann_sched_policy_enqueue_tg(&pol, 102ULL) == ANN_SCHED_OK);
    assert(ann_sched_policy_enqueue_tg(&pol, 103ULL) == ANN_SCHED_OK);
    assert(ann_sched_policy_enqueue_tg(&pol, 104ULL) == ANN_SCHED_OK);
    assert(ann_sched_policy_enqueue_tg(&pol, 105ULL) == ANN_SCHED_OK);

    assert(ann_sched_policy_drain_pending(&pol, &ops, 0ULL) == 5u);
    assert(pol.stat_applied == 2u && pol.stat_vanished == 1u && pol.stat_skipped_ineligible == 4u);
    assert(env.tgs[0].apply_calls == 1u && env.tgs[0].overrides[ANN_SCHED_CLASS_BACKGROUND] == 1u);
    assert(env.tgs[1].apply_calls == 1u && env.tgs[1].overrides[ANN_SCHED_CLASS_UTILITY] == 1u);
    assert(env.tgs[2].apply_calls == 0u && env.tgs[3].apply_calls == 0u && env.tgs[4].apply_calls == 0u);
    assert(env.total_retains == env.total_releases);

    /* Duplicate notification for already-applied TG is deduped cleanly. */
    assert(ann_sched_policy_enqueue_tg(&pol, 101ULL) == ANN_SCHED_OK);
    assert(pol.pending_count == 0u && pol.stat_deduped == 2u);

    /* TG 102 disappears before disable/revert; TG 101 is still live and reverted cleanly. */
    env.tgs[1].alive = false;
    assert(ann_sched_policy_stop_and_revert(&pol, &ops) == ANN_SCHED_OK);
    assert(pol.state == ANN_SCHED_POLICY_DISABLED);
    assert(pol.stat_reverted == 1u && pol.stat_revert_vanished == 1u);
    assert(env.tgs[0].apply_calls == 2u && env.tgs[0].preferred_pset == 0u);
    for (uint32_t i = 0; i < ANN_SCHED_CLASS_MAX; i++) {
        assert(env.tgs[0].overrides[i] == ANN_SCHED_OVERRIDE_NONE);
    }
    assert(env.total_retains == env.total_releases);
    assert(ann_sched_policy_enqueue_tg(&pol, 101ULL) == ANN_SCHED_ERR_STOPPING);

    /* 4. Lock-free SPSC diagnostic ring + overflow drops + cross-window split + gap break. */
    struct ann_sched_trace_ring ring;
    struct ann_sched_window_stats st;
    struct ann_sched_trace_rec rec;
    ann_sched_trace_init(&ring);
    ann_sched_stats_init(&st, 1000ULL);

    /* Thread 77 runs UI on pset 0 [1000..1030], migrates to pset 1 [1040..1080] spanning window 1050. */
    assert(ann_sched_trace_write(&ring, 1000ULL, 77ULL, 101ULL, ANN_SCHED_CLASS_UI, 0u, 0u, ANN_SCHED_EV_CSW_IN));
    assert(ann_sched_trace_write(&ring, 1030ULL, 77ULL, 101ULL, ANN_SCHED_CLASS_UI, 0u, 0u, ANN_SCHED_EV_CSW_OUT));
    assert(ann_sched_trace_write(&ring, 1040ULL, 77ULL, 101ULL, ANN_SCHED_CLASS_UI, 2u, 1u, ANN_SCHED_EV_CSW_IN));
    while (ann_sched_trace_read(&ring, &rec)) {
        ann_sched_stats_consume(&st, &rec);
    }
    uint64_t win1_cls[ANN_SCHED_CLASS_MAX];
    uint32_t win1_mig = 0u, win1_gaps = 0u;
    ann_sched_stats_roll_window(&st, 1050ULL, win1_cls, &win1_mig, &win1_gaps);
    assert(win1_cls[ANN_SCHED_CLASS_UI] == 40ULL); /* 30 + (1050 - 1040) */
    assert(win1_mig == 1u && win1_gaps == 0u);

    /* Finish [1050..1080] in window 2. */
    assert(ann_sched_trace_write(&ring, 1080ULL, 77ULL, 101ULL, ANN_SCHED_CLASS_UI, 2u, 1u, ANN_SCHED_EV_CSW_OUT));
    assert(ann_sched_trace_read(&ring, &rec));
    ann_sched_stats_consume(&st, &rec);
    assert(st.class_time[ANN_SCHED_CLASS_UI] == 30ULL);

    /* Fill ring completely and verify overflow drop increments dropped without corrupting older slots. */
    for (uint32_t i = 0; i < ANN_SCHED_TRACE_RING_SIZE; i++) {
        assert(ann_sched_trace_write(&ring, 2000ULL + i, 88ULL, 101ULL, ANN_SCHED_CLASS_BACKGROUND, 0u, 0u, ANN_SCHED_EV_CSW_IN));
    }
    assert(!ann_sched_trace_write(&ring, 3000ULL, 88ULL, 101ULL, ANN_SCHED_CLASS_BACKGROUND, 0u, 0u, ANN_SCHED_EV_CSW_IN));
    assert(ring.dropped == 1u);

    /* Simulated sequence gap breaks prior migration/on-core attribution cleanly. */
    struct ann_sched_trace_rec gap_rec = { 4000ULL, 77ULL, 101ULL, st.expected_seq + 5u, ANN_SCHED_CLASS_UI, 0u, 0u, ANN_SCHED_EV_CSW_IN };
    ann_sched_stats_consume(&st, &gap_rec);
    assert(st.gaps == 1u && st.migrations == 0u); /* did NOT count false migration across gap */

    puts("annibale sched policy: ok");
    return 0;
}
'''


def check_xnu_abi_alignment() -> None:
    oj = OSFMK_BUILD / "sched_clutch.o.json"
    if not oj.is_file():
        return
    entry = json.loads(oj.read_text().strip().rstrip(","))
    base_args, skip = [], False
    for a in entry["arguments"]:
        if skip:
            skip = False
            continue
        if a in ("-o", "-MF", "-MT", "-MQ"):
            skip = True
            continue
        if a in ("-c", "-MD", "-MMD", "-MP") or a.startswith("-MJ") or a.endswith("sched_clutch.c"):
            continue
        base_args.append(a)
    probe_src = r'''
#include <kern/kern_types.h>
#include <kern/thread_group.h>
#include <arm/machine_routines.h>
#include <arm64/annibale_sched_policy.h>

_Static_assert(ANN_SCHED_CLASS_IDLE == PERFCONTROL_CLASS_IDLE, "IDLE");
_Static_assert(ANN_SCHED_CLASS_BACKGROUND == PERFCONTROL_CLASS_BACKGROUND, "BG");
_Static_assert(ANN_SCHED_CLASS_UTILITY == PERFCONTROL_CLASS_UTILITY, "UT");
_Static_assert(ANN_SCHED_CLASS_NONUI == PERFCONTROL_CLASS_NONUI, "NONUI");
_Static_assert(ANN_SCHED_CLASS_UI == PERFCONTROL_CLASS_UI, "UI");
_Static_assert(ANN_SCHED_CLASS_ABOVEUI == PERFCONTROL_CLASS_ABOVEUI, "ABOVEUI");
_Static_assert(ANN_SCHED_CLASS_USER_INITIATED == PERFCONTROL_CLASS_USER_INITIATED, "IN");
_Static_assert(ANN_SCHED_CLASS_MAX == PERFCONTROL_CLASS_MAX, "MAX");
_Static_assert(ANN_SCHED_PSET_INVALID == PSET_ID_INVALID, "PSET_ID_INVALID");
_Static_assert(ANN_SCHED_OVERRIDE_NONE == SCHED_PERFCONTROL_PREFERRED_PSET_OVERRIDE_NONE, "OVERRIDE_NONE");
_Static_assert(ANN_SCHED_TG_MAX_SYSTEM_ID == THREAD_GROUP_CELLULAR, "SYSTEM_TG");
_Static_assert(ANN_SCHED_TG_FLAG_CRITICAL == THREAD_GROUP_FLAGS_CRITICAL, "CRITICAL");
int annibale_sched_policy_xnu_abi_ok(void);
int annibale_sched_policy_xnu_abi_ok(void) { return 0; }
'''
    with tempfile.TemporaryDirectory() as td:
        probe = pathlib.Path(td) / "probe_policy.c"
        probe.write_text(probe_src)
        for mode, extra in (("single", []), ("dual", ["-DANNIBALE_DUAL_CLUSTER=1"])):
            cmd = [
                base_args[0], "-fsyntax-only",
                f"-I{XNU_SRC / 'pexpert'}", f"-I{OSFMK_HDRS}",
                *extra, *base_args[1:], str(probe),
            ]
            p = subprocess.run(cmd, cwd=entry["directory"], capture_output=True, text=True)
            warns = [l for l in p.stderr.splitlines() if "warning:" in l and "missing-include-dirs" not in l]
            errs = [l for l in p.stderr.splitlines() if "error:" in l]
            if p.returncode != 0 or errs or warns:
                print(f"FAIL XNU ABI ({mode}):\n{p.stderr}", file=sys.stderr)
                sys.exit(1)
            print(f"OK   real XNU 12377 ABI static_asserts ({mode}): rc=0 warns=0")


def main() -> None:
    with tempfile.TemporaryDirectory() as td:
        td_path = pathlib.Path(td)
        c_src = td_path / "t.c"
        cpp_src = td_path / "t.cpp"
        c_exe = td_path / "t_c"
        cpp_exe = td_path / "t_cpp"
        c_src.write_text(HARNESS)
        cpp_src.write_text(HARNESS)
        common = [
            "-O1", "-g", "-Wall", "-Wextra", "-Werror", "-Wshadow", "-Wconversion", "-Wpedantic",
            "-fsanitize=address,undefined", "-fno-sanitize-recover=all", f"-I{OSFMK_HDRS}",
        ]
        subprocess.run(["cc", "-std=c11", *common, "-o", str(c_exe), str(c_src)], check=True)
        subprocess.run([str(c_exe)], check=True)
        subprocess.run(["c++", "-std=c++17", *common, "-o", str(cpp_exe), str(cpp_src)], check=True)
        subprocess.run([str(cpp_exe)], check=True)
    check_xnu_abi_alignment()


if __name__ == "__main__":
    main()
