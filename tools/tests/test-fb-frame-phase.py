#!/usr/bin/env python3
"""Host tests for clean-room adaptive FramePhase controller (MiniFramebufferFramePhase.h).

Verifies C11 + C++17 ASan+UBSan -Wall -Wextra -Werror -Wshadow -Wconversion -Wpedantic
across all window, outlier, spread-margin, bounded-step, idle-pause, rate-change, and
missing-feedback contracts, plus real XNU 12377 arm64 clang++ -fsyntax-only on
MiniIOMobileFramebuffer.cpp (using exact MiniIOMobileFramebuffer.cpo.json flags).
"""
import json
import pathlib
import subprocess
import tempfile

KERNEL_ROOT = pathlib.Path(__file__).resolve().parents[2]
IOKIT_KERNEL = KERNEL_ROOT / "xnu/files/iokit/Kernel"
XNU_SRC = KERNEL_ROOT / "xnu-src/xnu-12377.121.6"
IOKIT_BUILD = KERNEL_ROOT / "build/DEVELOPMENT_ARM64_BCM2837/iokit/DEVELOPMENT"

TEST_SRC = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include "MiniFramebufferFramePhase.h"

static void
step_frame(struct fb_frame_phase *fp, uint64_t *now, uint64_t period,
    uint64_t ceiling, int64_t needed, bool valid)
{
	*now += period;
	int64_t slack = (int64_t)fb_frame_phase_lead(fp, ceiling) - needed;
	fb_frame_phase_observe(fp, *now, period, ceiling, slack, valid);
}

static void
test_closed_loop(uint64_t period)
{
	struct fb_frame_phase fp;
	const uint64_t ceiling = (period * 9u) / 10u;
	uint64_t now = 1000000000ULL;

	fb_frame_phase_init(&fp);
	assert(!fp.active);
	assert(fb_frame_phase_lead(&fp, ceiling) == ceiling);

	/* Must wait for a full 32-frame window before first move. */
	for (int i = 0; i < 31; i++) {
		step_frame(&fp, &now, period, ceiling, (int64_t)(period / 5u), true);
	}
	assert(!fp.active);
	assert(fb_frame_phase_lead(&fp, ceiling) == ceiling);

	/* Frame 32 triggers first step, strictly capped at period / 12. */
	step_frame(&fp, &now, period, ceiling, (int64_t)(period / 5u), true);
	assert(fp.active);
	assert(fb_frame_phase_lead(&fp, ceiling) == ceiling - period / 12u);
	assert(fp.adjustments == 1u);

	/* Converges smoothly to needed + period/5 margin without oscillating. */
	for (int i = 0; i < 80; i++) {
		step_frame(&fp, &now, period, ceiling, (int64_t)(period / 5u), true);
	}
	uint64_t steady = fb_frame_phase_lead(&fp, ceiling);
	assert(steady >= period / 4u && steady <= period / 2u);

	/* Duplicate and out-of-order glass timestamps preserve learned phase. */
	{
		struct fb_frame_phase dup = fp;
		fb_frame_phase_observe(&dup, now, period, ceiling, 0, true);
		assert(fb_frame_phase_lead(&dup, ceiling) == steady);
		fb_frame_phase_observe(&dup, now - period, period, ceiling, 0, true);
		assert(fb_frame_phase_lead(&dup, ceiling) == steady);
	}

	/* Single outlier spike (worst of 32) is ignored by 2nd-slowest order statistic. */
	step_frame(&fp, &now, period, ceiling, (int64_t)period, true);
	for (int i = 0; i < 40; i++) {
		step_frame(&fp, &now, period, ceiling, (int64_t)(period / 5u), true);
	}
	assert(fb_frame_phase_lead(&fp, ceiling) == steady);

	/* Short gesture pause (> 6 refreshes, <= 300 refreshes) retains learned phase. */
	now += period * 10u;
	step_frame(&fp, &now, period, ceiling, (int64_t)(period / 5u), true);
	assert(fb_frame_phase_lead(&fp, ceiling) == steady);
	assert(fp.count == 1u);

	/* High frame-to-frame jitter widens p90-p10 spread and raises headroom. */
	for (int i = 0; i < 64; i++) {
		int64_t w = (i % 2) ? (int64_t)(period / 3u) : (int64_t)(period / 12u);
		step_frame(&fp, &now, period, ceiling, w, true);
	}
	assert(fb_frame_phase_lead(&fp, ceiling) > steady);

	/* Sustained heavy load raises lead up to the configured ceiling, never above. */
	for (int i = 0; i < 64; i++) {
		step_frame(&fp, &now, period, ceiling, (int64_t)((period * 4u) / 5u), true);
	}
	uint64_t heavy = fb_frame_phase_lead(&fp, ceiling);
	assert(heavy >= (period * 4u) / 5u && heavy <= ceiling);

	/* Runtime ceiling reduction clamps immediately on the very next query. */
	uint64_t lower_ceil = period / 3u;
	assert(fb_frame_phase_lead(&fp, lower_ceil) == lower_ceil);

	/* 32 invalid / missing samples cleanly reset back to the configured ceiling. */
	for (int i = 0; i < 80; i++) {
		step_frame(&fp, &now, period, ceiling, (int64_t)(period / 5u), true);
	}
	assert(fb_frame_phase_lead(&fp, ceiling) < ceiling);
	for (int i = 0; i < 32; i++) {
		step_frame(&fp, &now, period, ceiling, 0, false);
	}
	assert(!fp.active && fb_frame_phase_lead(&fp, ceiling) == ceiling);

	/* Long idle (> 300 refreshes) resets learned phase. */
	for (int i = 0; i < 80; i++) {
		step_frame(&fp, &now, period, ceiling, (int64_t)(period / 5u), true);
	}
	assert(fp.active);
	now += period * 305u;
	fb_frame_phase_observe(&fp, now, period, ceiling, 0, true);
	assert(!fp.active && fb_frame_phase_lead(&fp, ceiling) == ceiling);

	/* Refresh rate change discards old phase. */
	for (int i = 0; i < 80; i++) {
		step_frame(&fp, &now, period, ceiling, (int64_t)(period / 5u), true);
	}
	assert(fp.active);
	fb_frame_phase_observe(&fp, now + period, period / 2u, ceiling / 2u, 0, true);
	assert(!fp.active && fb_frame_phase_lead(&fp, ceiling / 2u) == ceiling / 2u);
}

static void
test_boundary_guards(void)
{
	struct fb_frame_phase fp;
	const uint64_t p120_ticks = 159253ULL; /* ~8.3 ms at 19.2 MHz */

	fb_frame_phase_init(&fp);
	/* Zero period or zero ceiling never activates or divides by zero. */
	fb_frame_phase_observe(&fp, 1000ULL, 0, 96000ULL, 1000, true);
	assert(!fp.active && fb_frame_phase_lead(&fp, 96000ULL) == 96000ULL);
	fb_frame_phase_observe(&fp, 2000ULL, p120_ticks, 0, 1000, true);
	assert(!fp.active && fb_frame_phase_lead(&fp, 0) == 0);

	/* Ceiling <= floor (period / 8) deactivates cleanly. */
	uint64_t tiny_ceil = p120_ticks / 10u;
	uint64_t now = 1000000ULL;
	for (int i = 0; i < 40; i++) {
		now += p120_ticks;
		fb_frame_phase_observe(&fp, now, p120_ticks, tiny_ceil, 500, true);
	}
	assert(!fp.active && fb_frame_phase_lead(&fp, tiny_ceil) == tiny_ceil);

	/* Out-of-range slack (< -period or > 3 * period) counts as missing and resets at 32. */
	const uint64_t ceil = (p120_ticks * 6u) / 10u;
	for (int i = 0; i < 64; i++) {
		step_frame(&fp, &now, p120_ticks, ceil, (int64_t)(p120_ticks / 5u), true);
	}
	assert(fp.active);
	for (int i = 0; i < 16; i++) {
		now += p120_ticks;
		fb_frame_phase_observe(&fp, now, p120_ticks, ceil, -(int64_t)p120_ticks - 1, true);
	}
	for (int i = 0; i < 16; i++) {
		now += p120_ticks;
		fb_frame_phase_observe(&fp, now, p120_ticks, ceil, (int64_t)(3u * p120_ticks) + 1, true);
	}
	assert(!fp.active && fb_frame_phase_lead(&fp, ceil) == ceil);
}

static void
test_period_ema_jitter(void)
{
	struct fb_frame_phase fp;
	const uint64_t nominal = 159253ULL; /* K90 120.56 Hz at 19.2 MHz */
	const uint64_t ceiling = (nominal * 9u) / 10u;
	uint64_t now = 1000000000ULL;

	fb_frame_phase_init(&fp);
	/* Simulate live TE EMA jitter (+/- 50 ticks = +/- 2.6 us every frame): must NOT reset! */
	for (int i = 0; i < 96; i++) {
		int64_t jitter = ((i % 7) - 3) * 16; /* -48..+48 ticks */
		uint64_t p = (uint64_t)((int64_t)nominal + jitter);
		now += p;
		int64_t slack = (int64_t)fb_frame_phase_lead(&fp, ceiling) - (int64_t)(nominal / 5u);
		fb_frame_phase_observe(&fp, now, p, ceiling, slack, true);
	}
	assert(fp.resets == 0u && fp.active && fb_frame_phase_lead(&fp, ceiling) < ceiling);

	/* Genuine 120 Hz -> 60 Hz mode switch (> 3.125% delta) still resets cleanly. */
	uint64_t p60 = nominal * 2u;
	now += p60;
	fb_frame_phase_observe(&fp, now, p60, ceiling * 2u, 0, true);
	assert(fp.resets == 1u && !fp.active);
}

int
main(void)
{
	test_closed_loop(1000000000ULL / 60ULL);
	test_closed_loop(1000000000ULL / 120ULL);
	test_closed_loop(159253ULL); /* K90 19.2 MHz Mach ticks at 120.56 Hz */
	test_boundary_guards();
	test_period_ema_jitter();
	printf("fb frame phase: ok\n");
	return 0;
}
"""


def check_real_xnu_syntax() -> None:
    o_json = IOKIT_BUILD / "MiniIOMobileFramebuffer.cpo.json"
    if not o_json.is_file() or not XNU_SRC.is_dir():
        return
    entry = json.loads(o_json.read_text().strip().rstrip(","))
    args = []
    skip = False
    for a in entry["arguments"]:
        if skip:
            skip = False
            continue
        if a in ("-o", "-MF", "-MT", "-MQ"):
            skip = True
            continue
        if a in ("-c", "-MD", "-MMD", "-MP") or a.startswith("-MJ") or a.endswith("MiniIOMobileFramebuffer.cpp"):
            continue
        args.append(a)
    args[1:1] = [f"-I{IOKIT_KERNEL}"]
    args.extend(["-fsyntax-only", str(IOKIT_KERNEL / "MiniIOMobileFramebuffer.cpp")])
    res = subprocess.run(args, cwd=entry["directory"], capture_output=True, text=True)
    if res.returncode != 0:
        raise RuntimeError(f"MiniIOMobileFramebuffer.cpp XNU syntax check failed:\n{res.stderr}")


def main() -> None:
    common_flags = [
        "-Wall", "-Wextra", "-Werror", "-Wshadow", "-Wconversion", "-Wpedantic",
        "-O1", "-g", "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
        f"-I{IOKIT_KERNEL}",
    ]
    with tempfile.TemporaryDirectory(prefix="fb-frame-phase-") as tmp:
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
    check_real_xnu_syntax()


if __name__ == "__main__":
    main()
