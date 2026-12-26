#!/usr/bin/env python3
"""Host ASan+UBSan C11 & C++17 tests for annibale_rest_hud.h (#54 beat grid + #124/#125 sleep HUD + SS3 tracker)."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
HDR_DIR = ROOT / "xnu/files/bsd/dev/annibale"

TEST_SRC = r"""
#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "annibale_rest_hud.h"

#define CHECK(expr) do { \
	if (!(expr)) { \
		fprintf(stderr, "FAIL %s:%d: %s\n", __func__, __LINE__, #expr); \
		return 1; \
	} \
} while (0)

static const uint64_t MS = 1000000ULL;

static int test_beat_selection(void)
{
	CHECK(annibale_rest_beat_ms_for(0u) == 250u);
	CHECK(annibale_rest_beat_ms_for(100u) == 250u);
	CHECK(annibale_rest_beat_ms_for(250u) == 250u);
	CHECK(annibale_rest_beat_ms_for(499u) == 250u);
	CHECK(annibale_rest_beat_ms_for(500u) == 500u);
	CHECK(annibale_rest_beat_ms_for(750u) == 500u);
	CHECK(annibale_rest_beat_ms_for(999u) == 500u);
	CHECK(annibale_rest_beat_ms_for(1000u) == 1000u);
	CHECK(annibale_rest_beat_ms_for(2000u) == 1000u);
	CHECK(annibale_rest_beat_ms_for(30000u) == 1000u);
	return 0;
}

static int test_grid_zero_phase_slip_100_ticks(void)
{
	/* Simulate waking 0.5 ms late after every 1000 ms beat for 100 iterations. */
	uint64_t beat = 1000ULL * MS;
	uint64_t rest = 1000ULL * MS;
	uint64_t now = 1000ULL * MS + 300000ULL; /* 1000.3 ms */

	for (uint64_t k = 0u; k < 100u; k++) {
		uint64_t d = annibale_rest_grid_deadline(now, rest, beat);
		uint64_t expected = (k + 2ULL) * beat;
		CHECK(d == expected);
		CHECK((d % beat) == 0u);
		CHECK(d > now);
		/* Next wake arrives 0.5 ms after deadline due to timer/dispatch jitter. */
		now = d + 500000ULL;
	}
	return 0;
}

static int test_grid_coalescing_and_bounds(void)
{
	/* All >= 1000 ms loops started at staggered times converge onto integer seconds. */
	uint64_t d_1s = annibale_rest_grid_deadline(1000ULL * MS + 300000ULL, 1000ULL * MS, 1000ULL * MS);
	uint64_t d_2s = annibale_rest_grid_deadline(1123ULL * MS + 700000ULL, 2000ULL * MS, 1000ULL * MS);
	uint64_t d_30s = annibale_rest_grid_deadline(1389ULL * MS + 100000ULL, 30000ULL * MS, 1000ULL * MS);
	uint64_t d_500 = annibale_rest_grid_deadline(1249ULL * MS + 800000ULL, 500ULL * MS, 500ULL * MS);
	CHECK(d_1s == 2000ULL * MS);
	CHECK(d_2s == 3000ULL * MS);
	CHECK(d_30s == 31000ULL * MS);
	CHECK(d_500 == 1500ULL * MS);
	CHECK((d_1s % (1000ULL * MS)) == 0u);
	CHECK((d_2s % (1000ULL * MS)) == 0u);
	CHECK((d_30s % (1000ULL * MS)) == 0u);
	CHECK((d_500 % (500ULL * MS)) == 0u);

	/* Early-wake guard: late in slot (1750 ms) with 1000 ms rest advances to 3000 ms (1250 ms wait). */
	CHECK(annibale_rest_grid_deadline(1750ULL * MS, 1000ULL * MS, 1000ULL * MS) == 3000ULL * MS);
	/* Exact half-beat boundary (1500 ms -> 2000 ms, 500 ms wait == rest - beat/2) stays on 2000 ms. */
	CHECK(annibale_rest_grid_deadline(1500ULL * MS, 1000ULL * MS, 1000ULL * MS) == 2000ULL * MS);
	/* Just past half-beat (1500 ms + 1 ns -> remaining < rest - beat/2) advances to 3000 ms. */
	CHECK(annibale_rest_grid_deadline(1500ULL * MS + 1ULL, 1000ULL * MS, 1000ULL * MS) == 3000ULL * MS);
	/* Exact boundary (1000 ms) targets 2000 ms. */
	CHECK(annibale_rest_grid_deadline(1000ULL * MS, 1000ULL * MS, 1000ULL * MS) == 2000ULL * MS);

	/* Non-multiple rest > beat snaps step up to integer seconds (1500 ms -> 2000 ms step). */
	CHECK(annibale_rest_grid_deadline(1000ULL * MS + 200000ULL, 1500ULL * MS, 1000ULL * MS) == 3000ULL * MS);

	/* Short loop (rest < beat): align upward to 250 ms beat >= now + rest. */
	CHECK(annibale_rest_grid_deadline(100ULL * MS, 100ULL * MS, 250ULL * MS) == 250ULL * MS);
	CHECK(annibale_rest_grid_deadline(160ULL * MS, 100ULL * MS, 250ULL * MS) == 500ULL * MS);
	CHECK(annibale_rest_grid_deadline(150ULL * MS, 100ULL * MS, 250ULL * MS) == 250ULL * MS);

	/* Defensive edge cases: rest==0, beat==0, u64 saturation. */
	CHECK(annibale_rest_grid_deadline(12345ULL, 0ULL, 1000ULL * MS) == 12345ULL);
	CHECK(annibale_rest_grid_deadline(1000ULL, 500ULL, 0ULL) == 1500ULL);
	CHECK(annibale_rest_grid_deadline(UINT64_MAX - 10ULL, 100ULL, 250ULL) == UINT64_MAX);
	CHECK(annibale_rest_grid_deadline(UINT64_MAX - 10ULL, 1000ULL, 1000ULL) == UINT64_MAX);
	return 0;
}

static int test_hud_abi_and_sessions(void)
{
	/* Verify exact 32-byte ABI layout agreed in #124/#125. */
	CHECK(sizeof(struct annibale_sleep_hud) == 32u);
	CHECK(offsetof(struct annibale_sleep_hud, size) == 0u);
	CHECK(offsetof(struct annibale_sleep_hud, sessions) == 4u);
	CHECK(offsetof(struct annibale_sleep_hud, last_dark_ms) == 8u);
	CHECK(offsetof(struct annibale_sleep_hud, last_slept_ms) == 12u);
	CHECK(offsetof(struct annibale_sleep_hud, last_aosd_entries) == 16u);
	CHECK(offsetof(struct annibale_sleep_hud, flags) == 20u);
	CHECK(offsetof(struct annibale_sleep_hud, total_slept_ms) == 24u);

	struct annibale_sleep_hud_state st;
	struct annibale_sleep_hud out;

	/* QEMU / unsupported platform: flags stay 0 regardless of panel transitions. */
	annibale_sleep_hud_init(&st, false);
	annibale_sleep_hud_on_panel(&st, false, 10000ULL, 0ULL, 0u, 0ULL);
	annibale_sleep_hud_on_panel(&st, true, 50000ULL, 30000ULL, 5u, 30000ULL);
	memset(&out, 0, sizeof(out));
	out.size = sizeof(out);
	CHECK(annibale_sleep_hud_read(&st, &out, 4u));
	CHECK(out.size == 32u && out.flags == 0u && out.sessions == 0u && out.total_slept_ms == 0u);

	/* K90 supported: initial state has SUPPORTED only. */
	annibale_sleep_hud_init(&st, true);
	out.size = sizeof(out);
	CHECK(annibale_sleep_hud_read(&st, &out, 4u));
	CHECK(out.flags == ANNIBALE_SLEEP_HUD_SUPPORTED && out.sessions == 0u);

	/* Dark session < 3000 ms (2999 ms flicker) is ignored. */
	annibale_sleep_hud_on_panel(&st, false, 10000ULL, 100ULL, 2u, 500ULL);
	/* Repeated panel_off is idempotent and does not reset dark_start_ms. */
	annibale_sleep_hud_on_panel(&st, false, 12000ULL, 200ULL, 3u, 600ULL);
	annibale_sleep_hud_on_panel(&st, true, 12999ULL, 1500ULL, 10u, 2500ULL);
	out.size = sizeof(out);
	CHECK(annibale_sleep_hud_read(&st, &out, 4u));
	CHECK(out.sessions == 0u && (out.flags & ANNIBALE_SLEEP_HUD_LAST_VALID) == 0u);

	/* Session 1: default ddr_sleep_mode=0 (aosd delta == 0), SS3 fallback active. */
	annibale_sleep_hud_on_panel(&st, false, 20000ULL, 0ULL, 0u, 1000ULL);
	annibale_sleep_hud_on_panel(&st, true, 30000ULL, 0ULL, 0u, 8500ULL);
	/* Repeated panel_on is idempotent. */
	annibale_sleep_hud_on_panel(&st, true, 35000ULL, 0ULL, 0u, 9000ULL);
	out.size = sizeof(out);
	CHECK(annibale_sleep_hud_read(&st, &out, 4u));
	CHECK(out.sessions == 1u);
	CHECK(out.last_dark_ms == 10000u && out.last_slept_ms == 7500u);
	CHECK(out.last_aosd_entries == 0u && out.total_slept_ms == 7500ULL);
	CHECK(out.flags == (ANNIBALE_SLEEP_HUD_SUPPORTED | ANNIBALE_SLEEP_HUD_LAST_VALID | ANNIBALE_SLEEP_HUD_SRC_SS3));

	/* Session 2: ddr_sleep_mode != 0 (aosd delta > 0), prefers AOSD over SS3. */
	annibale_sleep_hud_on_panel(&st, false, 40000ULL, 1000ULL, 10u, 8500ULL);
	annibale_sleep_hud_on_panel(&st, true, 100000ULL, 52000ULL, 42u, 65000ULL);
	out.size = sizeof(out);
	CHECK(annibale_sleep_hud_read(&st, &out, 4u));
	CHECK(out.sessions == 2u);
	CHECK(out.last_dark_ms == 60000u && out.last_slept_ms == 51000u);
	CHECK(out.last_aosd_entries == 32u && out.total_slept_ms == 58500ULL);
	CHECK(out.flags == (ANNIBALE_SLEEP_HUD_SUPPORTED | ANNIBALE_SLEEP_HUD_LAST_VALID | ANNIBALE_SLEEP_HUD_SRC_AOSD));

	/* Session 3: USB cable held awake (both aosd and ss3 delta == 0) -> valid 0% session. */
	annibale_sleep_hud_on_panel(&st, false, 110000ULL, 52000ULL, 42u, 65000ULL);
	annibale_sleep_hud_on_panel(&st, true, 113000ULL, 52000ULL, 42u, 65000ULL);
	out.size = sizeof(out);
	CHECK(annibale_sleep_hud_read(&st, &out, 4u));
	CHECK(out.sessions == 3u && out.last_dark_ms == 3000u && out.last_slept_ms == 0u);
	CHECK(out.flags == (ANNIBALE_SLEEP_HUD_SUPPORTED | ANNIBALE_SLEEP_HUD_LAST_VALID));
	CHECK(out.total_slept_ms == 58500ULL);

	/* Session 4: clamping slept_ms <= dark_ms when counter overshoots. */
	annibale_sleep_hud_on_panel(&st, false, 200000ULL, 52000ULL, 42u, 65000ULL);
	annibale_sleep_hud_on_panel(&st, true, 205000ULL, 52000ULL, 42u, 80000ULL);
	out.size = sizeof(out);
	CHECK(annibale_sleep_hud_read(&st, &out, 4u));
	CHECK(out.sessions == 4u && out.last_dark_ms == 5000u && out.last_slept_ms == 5000u);
	CHECK(out.total_slept_ms == 63500ULL);

	/* Brief flicker after valid sessions preserves previous snapshot untouched. */
	annibale_sleep_hud_on_panel(&st, false, 210000ULL, 52000ULL, 42u, 80000ULL);
	annibale_sleep_hud_on_panel(&st, true, 211000ULL, 52000ULL, 42u, 80500ULL);
	out.size = sizeof(out);
	CHECK(annibale_sleep_hud_read(&st, &out, 4u));
	CHECK(out.sessions == 4u && out.last_dark_ms == 5000u && out.last_slept_ms == 5000u);

	/* Argument validation and torn-read seqlock rejection. */
	out.size = 24u;
	CHECK(!annibale_sleep_hud_read(&st, &out, 4u));
	CHECK(!annibale_sleep_hud_read(NULL, &out, 4u));
	CHECK(!annibale_sleep_hud_read(&st, NULL, 4u));

	struct annibale_sleep_hud sentinel;
	memset(&sentinel, 0x5a, sizeof(sentinel));
	sentinel.size = sizeof(sentinel);
	st.seq |= 1u; /* simulate writer mid-update */
	CHECK(!annibale_sleep_hud_read(&st, &sentinel, 3u));
	CHECK(sentinel.sessions == 0x5a5a5a5au); /* caller buffer untouched on retry exhaustion */
	st.seq &= ~1u;
	CHECK(annibale_sleep_hud_read(&st, &sentinel, 3u));
	CHECK(sentinel.sessions == 4u);
	return 0;
}

static int test_ss3_tracker(void)
{
	struct annibale_ss3_tracker tr;
	const uint64_t ticks_per_ms = 24000ULL; /* 24 MHz ARM arch timer */

	annibale_ss3_tracker_init(&tr);
	CHECK(annibale_ss3_tracker_total_ms(&tr, ticks_per_ms) == 0u);
	CHECK(annibale_ss3_tracker_total_ms(&tr, 0u) == 0u);
	CHECK(!annibale_ss3_tracker_exit(&tr, 1000ULL)); /* exit without enter */

	CHECK(annibale_ss3_tracker_enter(&tr, 100ULL * ticks_per_ms));
	/* Duplicate enter returns false and refreshes start timestamp without corrupting totals. */
	CHECK(!annibale_ss3_tracker_enter(&tr, 200ULL * ticks_per_ms));
	CHECK(annibale_ss3_tracker_exit(&tr, 1200ULL * ticks_per_ms));
	CHECK(tr.entries == 1u && annibale_ss3_tracker_total_ms(&tr, ticks_per_ms) == 1000u);

	/* Backward clock tick saturates delta to 0 rather than underflowing. */
	CHECK(annibale_ss3_tracker_enter(&tr, 5000ULL * ticks_per_ms));
	CHECK(annibale_ss3_tracker_exit(&tr, 4000ULL * ticks_per_ms));
	CHECK(tr.entries == 2u && annibale_ss3_tracker_total_ms(&tr, ticks_per_ms) == 1000u);

	/* Second valid interval accumulates accurately. */
	CHECK(annibale_ss3_tracker_enter(&tr, 6000ULL * ticks_per_ms));
	CHECK(annibale_ss3_tracker_exit(&tr, 8500ULL * ticks_per_ms));
	CHECK(tr.entries == 3u && annibale_ss3_tracker_total_ms(&tr, ticks_per_ms) == 3500u);
	return 0;
}

int main(void)
{
	if (test_beat_selection() != 0) return 1;
	if (test_grid_zero_phase_slip_100_ticks() != 0) return 1;
	if (test_grid_coalescing_and_bounds() != 0) return 1;
	if (test_hud_abi_and_sessions() != 0) return 1;
	if (test_ss3_tracker() != 0) return 1;
	printf("test-annibale-rest-hud: PASS\n");
	return 0;
}
"""


def run_variant(tmp: Path, compiler: str, std_flag: str, suffix: str) -> None:
    src = tmp / f"test_rest_hud{suffix}"
    exe = tmp / f"test_rest_hud_{std_flag.replace('=', '_')}"
    src.write_text(TEST_SRC)
    cmd = [
        compiler,
        std_flag,
        "-O1",
        "-g",
        "-Wall",
        "-Wextra",
        "-Werror",
        "-Wshadow",
        "-Wconversion",
        "-Wpedantic",
        "-fsanitize=address,undefined",
        "-fno-sanitize-recover=all",
        f"-I{HDR_DIR}",
        str(src),
        "-o",
        str(exe),
    ]
    subprocess.run(cmd, check=True)
    subprocess.run([str(exe)], check=True)


def main() -> None:
    with tempfile.TemporaryDirectory(prefix="rest-hud-") as d:
        tmp = Path(d)
        run_variant(tmp, "cc", "-std=c11", ".c")
        run_variant(tmp, "c++", "-std=c++17", ".cpp")


if __name__ == "__main__":
    main()
