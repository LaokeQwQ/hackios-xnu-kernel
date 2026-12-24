#!/usr/bin/env python3
"""Host test of the loader core's sleep between two looks at the kernel (loader_03a_core_sleep.inc)."""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
SOURCE = (ROOT / "xnuloader/loader_03a_core_sleep.inc").read_text()

HARNESS = r"""
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define FREQ 19200000ULL
static uint64_t now = 1000 * FREQ, mpidr = 0x80000200;
static uint64_t reg_MPIDR_EL1(void) { return mpidr; }
static uint64_t reg_CNTFRQ_EL0(void) { return FREQ; }
static uint64_t reg_CNTVCT_EL0(void) { return now; }
#define READ_SYSREG(r) reg_##r()

struct platform { uint64_t gic_redist, gic_redist_size, gic_redist_stride; };
static const struct platform platform_annibale = { 0x16080000, 0x200000, 0x40000 }, other;
static const struct platform *PLAT = &platform_annibale;
static int held_irq_masked = 1, usb_connected = 1;
#define KERNEL_LIVE_MAGIC7      0x374556494c554e58ULL
struct kernel_live { uint64_t magic7; uint32_t system_sleeps; };
static struct kernel_live shared;
static const struct kernel_live *live;
static uint64_t seconds_since(uint64_t then) { return (now - then) / FREQ; }

@STATE@

/* The redistributor frames: enough of each to see who writes where. */
static struct { uint32_t enabled, group, waker; uint8_t priority[32]; } frames[8];
static unsigned outside;
static int wakes = 1;
static unsigned
frame_of(uint64_t at)
{
	assert(at >= 0x16080000 && at < 0x16280000);
	return (unsigned)((at - 0x16080000) / 0x40000);
}
static uint64_t
core_sleep_read64(uint64_t at)
{
	assert((at & 0x3ffff) == 8);
	unsigned f = frame_of(at);
	uint32_t affinity = f < 6 ? f << 8 : 0x10000 | (f - 6) << 8;

	return (uint64_t)affinity << 32 | (f == 7 ? 0x10 : 0);
}
static uint32_t
core_sleep_read32(uint64_t at)
{
	unsigned f = frame_of(at);

	switch (at & 0x3ffff) {
	case 0x14:
		now += 100;
		return frames[f].waker;
	case 0x10080: return frames[f].group;
	case 0x10100: return frames[f].enabled;
	}
	assert(0);
	return 0;
}
static uint8_t core_sleep_read8(uint64_t at) { return frames[frame_of(at)].priority[(at & 0x3ffff) - 0x10400]; }
static void
core_sleep_write32(uint64_t at, uint32_t v)
{
	unsigned f = frame_of(at);

	outside += f != 2;
	switch (at & 0x3ffff) {
	case 0x14: frames[f].waker = v & 2 ? 6 : wakes ? 0 : 4; return;
	case 0x10080: frames[f].group = v; return;
	case 0x10100: frames[f].enabled |= v; return;
	case 0x10180: frames[f].enabled &= ~v; return;
	}
	assert(0);
}
static void
core_sleep_write8(uint64_t at, uint8_t v)
{
	outside += frame_of(at) != 2;
	frames[frame_of(at)].priority[(at & 0x3ffff) - 0x10400] = v;
}

static uint64_t pmr = 0xf0, open_group, timer_ctl = 5, timer_cval = 0x1234;
static uint64_t core_sleep_priority_mask(uint64_t mask) { uint64_t was = pmr; pmr = mask; return was; }
static void core_sleep_interface(uint64_t open) { open_group = open; }
static uint64_t core_sleep_pending(void) { return 27; }
static void core_sleep_timer_save(void) { core_sleep.timer_control = timer_ctl; core_sleep.timer_compare = timer_cval; timer_ctl = 0; }
static void core_sleep_timer_restore(void) { timer_ctl = core_sleep.timer_control & 3; timer_cval = core_sleep.timer_compare; }
static void core_sleep_timer_set(uint64_t when) { timer_cval = when; timer_ctl = 1; }
static void core_sleep_timer_clear(void) { timer_ctl = 0; }

static enum { SLEEPS, RETURNS_AT_ONCE, DENIES, OTHERS_AWAKE } firmware;
static unsigned calls;
static uint64_t state;
static int64_t
psci_call(uint64_t function, uint64_t a1, uint64_t a2, uint64_t a3)
{
	assert(function == 0xC4000001 && (a1 == 4 || a1 == 0x01000054 || a1 == 0x0200c354) && a2 == 0 && a3 == 0);
	/* nothing but this core's timer may end the sleep, and the timer must be able to */
	assert(frames[2].enabled == 1u << 27 && (frames[2].group & 1u << 27) && frames[2].priority[27] == 0x80);
	assert(frames[2].waker == 0 && open_group == 1 && pmr > 0x80 && timer_ctl == 1 && timer_cval > now);
	calls++;
	state = a1;
	if (firmware == DENIES || (firmware == OTHERS_AWAKE && a1 != 4)) {
		return 0xfffffffd;      /* PSCI_DENIED, 32 bits as the firmware answers it */
	}
	now = firmware == SLEEPS || firmware == OTHERS_AWAKE ? timer_cval : now + 20;
	return 0;
}

@SLEEP@

static void
quiet(void)
{
	assert(open_group == 0 && timer_ctl == 0);
}

static void
found_as_left(void)
{
	assert(frames[2].enabled == 0x4800ffff && frames[2].group == 0xf7ffffff && frames[2].priority[27] == 0xa0);
	assert(pmr == 0xf0 && open_group == 0 && timer_ctl == 1 && timer_cval == 0x1234 && outside == 0);
}

int
main(void)
{
	uint64_t started = now, before;

	frames[2].enabled = 0x4800ffff;
	frames[2].group = 0xf7ffffff;
	frames[2].priority[27] = 0xa0;

	/* the start, a core that has not arrived, a talking host, another platform: no sleep, nothing touched */
	assert(core_sleep_between_rounds(live, started, 1) == 0);
	now += 61 * FREQ;
	assert(core_sleep_between_rounds(live, started, 0) == 0);
	usb_last_activity_ticks = now - FREQ;
	assert(core_sleep_between_rounds(live, started, 1) == 0);
	usb_last_activity_ticks = now - 3 * FREQ;
	PLAT = &other;
	assert(core_sleep_between_rounds(live, started, 1) == 0);
	PLAT = &platform_annibale;
	held_irq_masked = 0;
	assert(core_sleep_between_rounds(live, started, 1) == 0);
	held_irq_masked = 1;
	core_sleep.off = 1;
	assert(core_sleep_between_rounds(live, started, 1) == 0 && calls == 0);
	core_sleep.off = 0;
	core_sleep_disarm();    /* before the first sleep there is nothing to undo */
	assert(frames[2].enabled == 0x4800ffff && pmr == 0xf0 && timer_ctl == 5);

	/* with a host for a quarter of a second, without one for a second */
	before = now;
	assert(core_sleep_between_rounds(live, started, 1) == 1 && now - before - FREQ / 4 <= 200);
	quiet();
	usb_connected = 0;
	before = now;
	assert(core_sleep_between_rounds(live, started, 1) == 1 && now - before == FREQ);
	quiet();
	assert(core_sleep.naps == 2 && core_sleep.ticks == FREQ + FREQ / 4 && calls == 2);
	/* the last core of its cluster takes the cluster along; while another is awake it sleeps alone */
	assert(state == 0x01000054 && core_sleep.deep == 2);
	firmware = OTHERS_AWAKE;
	assert(core_sleep_between_rounds(live, started, 1) == 1 && calls == 4 && state == 4 && core_sleep.deep == 2 && core_sleep.denied == 0);
	/* the whole chip only if the kernel says so, one that is new enough, and then with a host as without */
	live = &shared;
	shared.system_sleeps = 1;
	assert(core_sleep_between_rounds(live, started, 1) == 1 && calls == 6 && state == 4);
	shared.magic7 = KERNEL_LIVE_MAGIC7;
	assert(core_sleep_between_rounds(live, started, 1) == 1 && calls == 9 && state == 4);
	firmware = SLEEPS;
	usb_connected = 1;
	before = now;
	assert(core_sleep_between_rounds(live, started, 1) == 1 && calls == 10 && state == 0x0200c354 && core_sleep.deep == 3);
	assert(now - before == FREQ);
	core_sleep.depth = 0;
	assert(core_sleep_between_rounds(live, started, 1) == 1 && calls == 11 && state == 4 && core_sleep.deep == 3);
	shared.system_sleeps = 0;
	usb_connected = 0;
	core_sleep_disarm();
	found_as_left();

	/* refusals now and then do no harm; a run of them ends the attempts and gives everything back */
	firmware = DENIES;
	for (int i = 0; i < 31; i++) {
		assert(core_sleep_between_rounds(live, started, 1) == 0 && !core_sleep.refused);
		quiet();
	}
	firmware = SLEEPS;
	assert(core_sleep_between_rounds(live, started, 1) == 1 && core_sleep.in_a_row == 0 && core_sleep.denied == 31);
	assert(core_sleep.last_status == 0);
	firmware = RETURNS_AT_ONCE;
	for (int i = 0; i < 32; i++) {
		assert(core_sleep_between_rounds(live, started, 1) == 0);
	}
	assert(core_sleep.refused && core_sleep.cut_short == 32 && core_sleep.last_pending == 27);
	found_as_left();
	calls = 0;
	assert(core_sleep_between_rounds(live, started, 1) == 0 && calls == 0);
	firmware = SLEEPS;
	core_sleep_run_over();          /* the next kernel's run starts anew */
	assert(core_sleep_between_rounds(live, started, 1) == 1 && calls == 1);
	core_sleep_run_over();
	found_as_left();
	calls = 0;

	/* a redistributor the firmware left asleep is woken first and put back; one that does not wake, none for this core */
	firmware = SLEEPS;
	memset(&core_sleep, 0, sizeof(core_sleep));
	frames[2].waker = 6;
	assert(core_sleep_between_rounds(live, started, 1) == 1 && calls == 1);
	core_sleep_disarm();
	assert(frames[2].waker == 6);
	found_as_left();
	calls = 0;
	wakes = 0;
	memset(&core_sleep, 0, sizeof(core_sleep));
	assert(core_sleep_between_rounds(live, started, 1) == 0 && core_sleep.refused && calls == 0 && frames[2].waker == 6);
	found_as_left();
	memset(&core_sleep, 0, sizeof(core_sleep));
	frames[2].waker = 0;
	mpidr = 0x80000700;
	assert(core_sleep_between_rounds(live, started, 1) == 0 && core_sleep.refused && calls == 0);
	found_as_left();
	puts("xnuloader core sleep: PASS");
	return 0;
}
"""


def main() -> None:
    state = SOURCE[SOURCE.index("#define CORE_SLEEP_PSCI_SUSPEND"):SOURCE.index("static int usb_connected;")]
    block = re.search(r"/\* LC-SLEEP-BEGIN.*?LC-SLEEP-END \*/", SOURCE, re.S).group(0)
    code = HARNESS.replace("@STATE@", state).replace("@SLEEP@", block)
    with tempfile.TemporaryDirectory(prefix="loader-core-sleep-") as d:
        src, exe = Path(d) / "test.c", Path(d) / "test"
        src.write_text(code)
        subprocess.run(["clang", "-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
                        "-fsanitize=address,undefined", str(src), "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    main()
