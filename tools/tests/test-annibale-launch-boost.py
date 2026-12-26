#!/usr/bin/env python3
"""Host tests for bounded cold-launch fast-core boost (annibale_launch_boost.h) and XNU patches.

Verifies:
1. C11 + C++17 ASan+UBSan -Wall -Wextra -Werror -Wshadow -Wconversion -Wpedantic
   across foreground .app eligibility filtering, <= 1500 ms deadline bounding,
   thermal override, suspend/exit/re-exec/disable cancellation, slot eviction,
   round-robin fast-CPU choice, and non-inheritance across fork/pthread_create.
2. git apply --check for patches 09 (bsd/kern/kern_exec.c) and 57 (osfmk/kern/thread.c)
   against Apple base ac9718fb.
3. Real XNU 12377 arm64 clang -fsyntax-only on patched osfmk/kern/thread.c (both
   default single-cluster and -DANNIBALE_DUAL_CLUSTER=1), patched bsd/kern/kern_exec.c,
   and bsd/dev/annibale/annibale_cpufreq.c.
"""
import json
import pathlib
import subprocess
import tempfile

KERNEL_ROOT = pathlib.Path(__file__).resolve().parents[2]
ANNIBALE = KERNEL_ROOT / "xnu/files/bsd/dev/annibale"
XNU_SRC = KERNEL_ROOT / "xnu-src/xnu-12377.121.6"
OSFMK_BUILD = KERNEL_ROOT / "build/DEVELOPMENT_ARM64_BCM2837/osfmk/DEVELOPMENT"
BSD_BUILD = KERNEL_ROOT / "build/DEVELOPMENT_ARM64_BCM2837/bsd/DEVELOPMENT"
XNU_BASE = "ac9718fb1af618d5ce8678d0dc6e8a58f252216f"

TEST_SRC = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include "annibale_launch_boost.h"

static void
test_eligibility_filter(void)
{
	/* User foreground .app bundles qualify (unspecified apptype or APP_DEFAULT). */
	assert(ann_launch_boost_should_boost("/Applications/Preferences.app/Preferences", 0, false));
	assert(ann_launch_boost_should_boost(
	    "/private/var/containers/Bundle/Application/UUID/WeChat.app/WeChat",
	    ANN_LB_PROC_TYPE_APP_DEFAULT, false));
	assert(ann_launch_boost_should_boost("/Applications/MobileSafari.app/MobileSafari", 0x100u, false));

	/* Non-app binaries, extensions, frameworks, CoreServices, widgets, and view services rejected. */
	assert(!ann_launch_boost_should_boost(NULL, 0, false));
	assert(!ann_launch_boost_should_boost("", 0, false));
	assert(!ann_launch_boost_should_boost("/usr/libexec/backboardd", 0, false));
	assert(!ann_launch_boost_should_boost("/Applications/Foo.app/PlugIns/Bar.appex/Bar", 0, false));
	assert(!ann_launch_boost_should_boost("/System/Library/CoreServices/SpringBoard.app/SpringBoard", 0, false));
	assert(!ann_launch_boost_should_boost("/System/Library/PrivateFrameworks/X.framework/X.app/X", 0, false));
	assert(!ann_launch_boost_should_boost("/System/Library/Frameworks/Y.framework/Y.app/Y", 0, false));
	assert(!ann_launch_boost_should_boost("/Applications/Widget.app/WidgetRenderer_Default", 0, false));
	assert(!ann_launch_boost_should_boost("/Applications/Foo.app/FooUIService", 0, false));
	assert(!ann_launch_boost_should_boost("/Applications/Foo.app/FooViewService", 0, false));

	/* Persistent system shells rejected even if under /Applications/. */
	assert(!ann_launch_boost_should_boost("/Applications/SpringBoard.app/SpringBoard", 0, false));
	assert(!ann_launch_boost_should_boost("/Applications/PosterBoard.app/PosterBoard", 0, false));
	assert(!ann_launch_boost_should_boost("/Applications/InputUI.app/InputUI", 0, false));
	assert(!ann_launch_boost_should_boost("/Applications/Spotlight.app/Spotlight", 0, false));
	assert(!ann_launch_boost_should_boost("/Applications/Carousel.app/Carousel", 0, false));
	assert(!ann_launch_boost_should_boost("/Applications/PineBoard.app/PineBoard", 0, false));
	assert(!ann_launch_boost_should_boost("/Applications/SystemVoiceAssistant.app/SystemVoiceAssistant", 0, false));

	/* Suspended/throttled spawns and non-UI/daemon/driver apptypes rejected. */
	assert(!ann_launch_boost_should_boost("/Applications/Preferences.app/Preferences", 0x100u, true));
	assert(!ann_launch_boost_should_boost("/Applications/Preferences.app/Preferences", 0x200u, false));
	assert(!ann_launch_boost_should_boost("/Applications/Preferences.app/Preferences", 0x300u, false));
	assert(!ann_launch_boost_should_boost("/Applications/Preferences.app/Preferences", 0x700u, false));
}

static void
test_lifecycle_and_safety(void)
{
	struct ann_launch_boost_table tbl;
	struct ann_launch_boost_action cancels[ANN_LAUNCH_BOOST_MAX_SLOTS];
	uint32_t cancel_n = 0, slot_idx = 0, cpu = 0;
	const uint32_t fast_mask = 0x30u;     /* CPUs 4, 5 */
	const uint32_t all_mask = 0x3fu;      /* CPUs 0..5 */
	const uint64_t ms = 1000000ULL;
	const uint64_t max_ticks = 1500ULL * ms;
	uint64_t now = 10000ULL * ms;

	/* Duration clamping to [50, 1500] ms. */
	assert(ann_launch_boost_clamp_ms(10u) == 50u);
	assert(ann_launch_boost_clamp_ms(1500u) == 1500u);
	assert(ann_launch_boost_clamp_ms(9999u) == 1500u);

	/* Default disabled refuses cleanly. */
	ann_launch_boost_init(&tbl, false, 9999u);
	assert(!tbl.enabled && tbl.duration_ms == 1500u);
	assert(!ann_launch_boost_begin(&tbl, 101u, 1001u, now, max_ticks, max_ticks,
	    fast_mask, all_mask, false, cancels, ANN_LAUNCH_BOOST_MAX_SLOTS, &cancel_n, &slot_idx, &cpu));
	assert(tbl.active_count == 0u && cancel_n == 0u);

	/* Enable: homogeneous topology (all fast or zero fast) refuses cleanly. */
	tbl.enabled = true;
	assert(!ann_launch_boost_begin(&tbl, 101u, 1001u, now, max_ticks, max_ticks,
	    fast_mask, fast_mask, false, cancels, ANN_LAUNCH_BOOST_MAX_SLOTS, &cancel_n, &slot_idx, &cpu));
	assert(!ann_launch_boost_begin(&tbl, 101u, 1001u, now, max_ticks, max_ticks,
	    0u, all_mask, false, cancels, ANN_LAUNCH_BOOST_MAX_SLOTS, &cancel_n, &slot_idx, &cpu));
	assert(tbl.stats.topo_refused == 2u && tbl.active_count == 0u);

	/* Thermal block refuses activation. */
	assert(!ann_launch_boost_begin(&tbl, 101u, 1001u, now, max_ticks, max_ticks,
	    fast_mask, all_mask, true, cancels, ANN_LAUNCH_BOOST_MAX_SLOTS, &cancel_n, &slot_idx, &cpu));
	assert(tbl.stats.thermal_refused == 1u && tbl.active_count == 0u);

	/* Arm main thread tid=101: clamps excessive duration > 1500 ms and round-robins across CPUs 4 and 5. */
	assert(ann_launch_boost_begin(&tbl, 101u, 1001u, now, 5000ULL * ms, max_ticks,
	    fast_mask, all_mask, false, cancels, ANN_LAUNCH_BOOST_MAX_SLOTS, &cancel_n, &slot_idx, &cpu));
	assert(tbl.active_count == 1u && cpu == 4u && tbl.slots[slot_idx].deadline == now + max_ticks);

	/* Non-inheritance invariant: child worker thread (tid=102) or forked child (tid=201) is never active. */
	assert(ann_launch_boost_is_tid_active(&tbl, 101u, now + 500ULL * ms));
	assert(!ann_launch_boost_is_tid_active(&tbl, 102u, now + 500ULL * ms));
	assert(!ann_launch_boost_is_tid_active(&tbl, 201u, now + 500ULL * ms));

	/* Second foreground app launch picks CPU 5 (round-robin). */
	assert(ann_launch_boost_begin(&tbl, 201u, 2001u, now + 100ULL * ms, 1000ULL * ms, max_ticks,
	    fast_mask, all_mask, false, cancels, ANN_LAUNCH_BOOST_MAX_SLOTS, &cancel_n, &slot_idx, &cpu));
	assert(tbl.active_count == 2u && cpu == 5u);

	/* Re-exec of task 1001 replaces old boost cleanly with ANN_LB_CANCEL_REEXEC. */
	assert(ann_launch_boost_begin(&tbl, 105u, 1001u, now + 200ULL * ms, 1000ULL * ms, max_ticks,
	    fast_mask, all_mask, false, cancels, ANN_LAUNCH_BOOST_MAX_SLOTS, &cancel_n, &slot_idx, &cpu));
	assert(cancel_n == 1u && cancels[0].tid == 101u && cancels[0].reason == ANN_LB_CANCEL_REEXEC);
	assert(tbl.active_count == 2u && tbl.stats.canceled_reexec == 1u);

	/* Expiry at deadline cancels only the expired slot. */
	uint32_t n_exp = ann_launch_boost_tick(&tbl, now + 1100ULL * ms, false, fast_mask, all_mask,
	    cancels, ANN_LAUNCH_BOOST_MAX_SLOTS);
	assert(n_exp == 1u && cancels[0].tid == 201u && cancels[0].reason == ANN_LB_CANCEL_EXPIRED);
	assert(tbl.active_count == 1u && ann_launch_boost_is_tid_active(&tbl, 105u, now + 1100ULL * ms));

	/* Thermal emergency cancels all remaining active slots immediately. */
	uint32_t n_th = ann_launch_boost_tick(&tbl, now + 1150ULL * ms, true, fast_mask, all_mask,
	    cancels, ANN_LAUNCH_BOOST_MAX_SLOTS);
	assert(n_th == 1u && cancels[0].tid == 105u && cancels[0].reason == ANN_LB_CANCEL_THERMAL);
	assert(tbl.active_count == 0u && !ann_launch_boost_any_active(&tbl, now + 1150ULL * ms));

	/* Fill all 4 slots and verify 5th launch evicts the earliest-expiring slot cleanly. */
	now += 2000ULL * ms;
	for (uint64_t i = 0; i < ANN_LAUNCH_BOOST_MAX_SLOTS; i++) {
		assert(ann_launch_boost_begin(&tbl, 300u + i, 3000u + i, now + i * 10ULL * ms,
		    (500ULL + i * 100ULL) * ms, max_ticks, fast_mask, all_mask, false,
		    cancels, ANN_LAUNCH_BOOST_MAX_SLOTS, &cancel_n, &slot_idx, &cpu));
	}
	assert(tbl.active_count == ANN_LAUNCH_BOOST_MAX_SLOTS);
	assert(ann_launch_boost_begin(&tbl, 399u, 3999u, now + 100ULL * ms, 1000ULL * ms, max_ticks,
	    fast_mask, all_mask, false, cancels, ANN_LAUNCH_BOOST_MAX_SLOTS, &cancel_n, &slot_idx, &cpu));
	assert(cancel_n == 1u && cancels[0].tid == 300u && cancels[0].reason == ANN_LB_CANCEL_EVICTED);
	assert(tbl.active_count == ANN_LAUNCH_BOOST_MAX_SLOTS && tbl.stats.evicted == 1u);

	/* Suspend cancellation clears only the target task; exit clears only the target tid. */
	assert(ann_launch_boost_cancel_task(&tbl, 3001u, ANN_LB_CANCEL_SUSPEND,
	    cancels, ANN_LAUNCH_BOOST_MAX_SLOTS) == 1u);
	assert(cancels[0].tid == 301u && tbl.active_count == 3u);
	assert(ann_launch_boost_cancel_tid(&tbl, 302u, ANN_LB_CANCEL_EXIT,
	    cancels, ANN_LAUNCH_BOOST_MAX_SLOTS) == 1u);
	assert(cancels[0].tid == 302u && tbl.active_count == 2u);

	/* Runtime disable clears all remaining slots cleanly. */
	tbl.enabled = false;
	assert(ann_launch_boost_tick(&tbl, now + 150ULL * ms, false, fast_mask, all_mask,
	    cancels, ANN_LAUNCH_BOOST_MAX_SLOTS) == 2u);
	assert(tbl.active_count == 0u && tbl.stats.canceled_disable == 2u);
}

int
main(void)
{
	test_eligibility_filter();
	test_lifecycle_and_safety();
	printf("annibale launch boost: ok\n");
	return 0;
}
"""


def build_clang_args(o_json: pathlib.Path, orig_suffix: str, extra: list[str], src: pathlib.Path) -> tuple[list[str], str]:
    entry = json.loads(o_json.read_text().strip().rstrip(","))
    out, skip = [], False
    for a in entry["arguments"]:
        if skip:
            skip = False
            continue
        if a in ("-o", "-MF", "-MT", "-MQ"):
            skip = True
            continue
        if a in ("-c", "-MD", "-MMD", "-MP") or a.startswith("-MJ") or a.endswith(orig_suffix):
            continue
        out.append(a)
    out[1:1] = extra
    out.extend(["-fsyntax-only", str(src)])
    return out, entry["directory"]


def check_patches_and_xnu_compile() -> None:
    if not XNU_SRC.is_dir():
        return
    with tempfile.TemporaryDirectory(prefix="xnu-launch-boost-") as tmp:
        tmp_dir = pathlib.Path(tmp)
        subprocess.run(["git", "-C", str(tmp_dir), "init", "-q"], check=True)
        for rel, patch_name in (
            ("osfmk/kern/thread.c", "57-osfmk%kern%thread.c.patch"),
            ("bsd/kern/kern_exec.c", "09-bsd%kern%kern_exec.c.patch"),
        ):
            base_text = subprocess.run(
                ["git", "-C", str(XNU_SRC), "show", f"{XNU_BASE}:{rel}"],
                check=True, capture_output=True, text=True,
            ).stdout
            dst = tmp_dir / rel
            dst.parent.mkdir(parents=True, exist_ok=True)
            dst.write_text(base_text)
            patch = KERNEL_ROOT / "xnu26/patches" / patch_name
            subprocess.run(["git", "-C", str(tmp_dir), "apply", "--check", str(patch)], check=True)
            subprocess.run(["git", "-C", str(tmp_dir), "apply", str(patch)], check=True)

        # Compile patched osfmk/kern/thread.c in both single-cluster and dual-cluster modes.
        thread_json = OSFMK_BUILD / "thread.o.json"
        if thread_json.is_file():
            for label, extra in (
                ("single", [f"-I{XNU_SRC / 'pexpert'}"]),
                ("dual", ["-DANNIBALE_DUAL_CLUSTER=1", f"-I{XNU_SRC / 'pexpert'}"]),
            ):
                cmd, cwd = build_clang_args(thread_json, "osfmk/kern/thread.c", extra, tmp_dir / "osfmk/kern/thread.c")
                res = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True)
                if res.returncode != 0:
                    raise RuntimeError(f"patched thread.c ({label}) failed:\n{res.stderr}")

        # Compile patched bsd/kern/kern_exec.c.
        exec_json = BSD_BUILD / "kern_exec.o.json"
        if exec_json.is_file():
            cmd, cwd = build_clang_args(
                exec_json, "bsd/kern/kern_exec.c", [f"-iquote{XNU_SRC / 'bsd/kern'}"],
                tmp_dir / "bsd/kern/kern_exec.c",
            )
            res = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True)
            if res.returncode != 0:
                raise RuntimeError(f"patched kern_exec.c failed:\n{res.stderr}")

        # Compile bsd/dev/annibale/annibale_cpufreq.c directly with real XNU 12377 flags.
        cpufreq_json = BSD_BUILD / "annibale_cpufreq.o.json"
        if cpufreq_json.is_file():
            cmd, cwd = build_clang_args(
                cpufreq_json,
                "annibale_cpufreq.c",
                [f"-iquote{ANNIBALE}", f"-I{KERNEL_ROOT / 'xnu/files/bsd'}"],
                ANNIBALE / "annibale_cpufreq.c",
            )
            res = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True)
            if res.returncode != 0:
                raise RuntimeError(f"annibale_cpufreq.c failed:\n{res.stderr}")


def main() -> None:
    common_flags = [
        "-Wall", "-Wextra", "-Werror", "-Wshadow", "-Wconversion", "-Wpedantic",
        "-O1", "-g", "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
        f"-I{ANNIBALE}",
    ]
    with tempfile.TemporaryDirectory(prefix="annibale-launch-boost-") as tmp:
        tmp_dir = pathlib.Path(tmp)
        for lang, ext, compiler, std in (
            ("c11", ".c", "clang", "-std=c11"),
            ("cpp17", ".cc", "clang++", "-std=c++17"),
        ):
            src = tmp_dir / f"test_{lang}{ext}"
            exe = tmp_dir / f"test_{lang}"
            src.write_text(TEST_SRC)
            subprocess.run([compiler, std, *common_flags, str(src), "-o", str(exe)], check=True)
            subprocess.run([str(exe)], check=True, timeout=30)
    check_patches_and_xnu_compile()


if __name__ == "__main__":
    main()
