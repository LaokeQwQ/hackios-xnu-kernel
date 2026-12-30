/*
 * The clock of the processor cores on the REDMI K90 (annibale, SM8750). The CPUCP firmware sets the
 * cores' clocks and voltages; the operating system asks it for a performance level through SCMI's
 * performance protocol (0x13), one message at a time in a channel of shared memory, with a mailbox
 * doorbell after each. Domain 0 is the six cores of cluster 0, domain 1 the two of cluster 1 (stock
 * device tree: CPU0-5 clocks = <&scmi_perf 0>, CPU6-7 <&scmi_perf 1>); on the phone both name their
 * levels by index (attribute bit 25), and the boot loader leaves domain 1 at its slowest, 1017.6 MHz.
 *
 * Boot-arg cpufreq=2 only reports: the protocol, every domain with its levels and the level it is
 * at, how fast a chain of adds runs, and every 30 s the firmware levels and temperatures. cpufreq=1 runs a governor for
 * each domain with a core of ours, every TICK_MS:
 *   - the busiest of its cores decides: the slowest level that would have left it 80% busy, at once
 *     when that is faster, and only after DOWN_MS of wanting less when it is slower;
 *   - a touch keeps it at BOOST_MHZ or faster for BOOST_MS;
 *   - a frame that missed its deadline or used cpufreq_late=N percent of its time (perfctl_record_interval())
 *     raises it cpufreq_overrun=N levels above BOOST_MHZ, and N more for every PUSH_GAP_MS that such
 *     frames go on; without one it comes down a level each PUSH_HOLD_MS. cpufreq_overrun=0: the
 *     fastest level at once, for as long as frames are late;
 *   - a frame still being worked on after cpufreq_rush=N percent of its time gets cpufreq_rush_mhz=N or more
 *     until it is finished: most frames need a fraction of their time at BOOST_MHZ, a few several times that;
 *   - while a touch or frames in a run keep it up, memory is asked for cpufreq_ddr_mhz=N
 *     subject to the W73 battery thermal limit;
 *   - never faster than cpufreq_mhz=N when set (default CEILING_MHZ = 0 allows the firmware's full
 *     SCMI table, up to 3532 MHz on domain 0 and 4320 MHz on domain 1);
 *   - a thermal limit caps the level, moved a step at a time the way Linux's step_wise thermal
 *     governor moves a cooling device: clamping to the current accepted level and dropping one level
 *     on each tick that any sensor of the cluster reads HOT_TENTHS or more, rising one level after
 *     RISE_MS (200 ms) of monotonic time under RELEASE_TENTHS, held in between; at CUT_TENTHS, or
 *     without a valid reading, the limit is the slowest level at once. A sensor whose valid bit is
 *     clear stands by its last reading for TSENS_STALE_MS before it leaves the maximum.
 *     CUT_TENTHS (95 C) matches the stock K90 emerg0 passive trip (95 C, 8 C hysteresis), paired
 *     with a battery temperature ceiling (42 C warm cap to boost level, 45 C hot cap to level 0,
 *     2 C hysteresis). The optional W66 battery envelope can only lower that limit.
 *     Both domains step toward their own W66 caps once per 500 ms sample.
 * cpufreq=3 keeps the domain at the ceiling instead (still under the same temperature rule), to
 * compare with.
 *
 * Split by responsibility:
 *   - annibale_cpufreq_tsens.inc:  TSENS sampling, CAS cache, gap streaks, 88-byte snapshot
 *   - annibale_cpufreq_scmi.inc:   SCMI protocol 0x13 transport, validation, fault recovery, GET
 *   - annibale_cpufreq_w66_hook.inc: supplementary battery envelope, controls and telemetry
 *   - annibale_cpufreq_report.inc: monotonic duration accounting and 30 s window reporting
 *   - annibale_cpufreq_park.inc:   fast-core parking via sched_perfcontrol_update_recommended_cores
 *   - annibale_cpufreq_frames.inc: work-interval and rush-clock perfcontrol callbacks
 *   - annibale_cpufreq_gemnoc.inc: on-demand root-only read-only SM8750 gem_noc QoS snapshot
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <kern/thread_call.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <machine/machine_routines.h>
#include <os/atomic_private.h>
#include <pexpert/pexpert.h>
#include <sys/annibale_ddr.h>
#include <sys/annibale_input.h>
#include <sys/annibale_rest.h>
#include <sys/annibale_rpmh.h>
#include <sys/annibale_sensors.h>
#include <sys/annibale_spmi_adc5.h>
#include <sys/errno.h>
#include <sys/kauth.h>
#include <sys/sysctl.h>
#include <sys/systm.h>
#include <sys/work_interval.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void loader_log_putc(char c);
extern void loader_log_line(const char *line);
extern void annibale_tl(const char *format, ...) __printflike(1, 2);
extern bool disable_serial_output;
extern bool disable_kprintf_output;
extern bool ml_cpu_idle_time(int cpu_id, uint64_t *idle);

static uint32_t overrun_levels = 2;     /* boot-arg cpufreq_overrun; kern.annibale.cpufreq_overrun while running */
SYSCTL_DECL(_kern_annibale);
SYSCTL_INT(_kern_annibale, OID_AUTO, cpufreq_overrun, CTLFLAG_RW | CTLFLAG_LOCKED, &overrun_levels, 0,
    "Levels a late frame raises the processors by; 0: to the fastest at once");
static uint32_t late_percent = 100;     /* boot-arg cpufreq_late; kern.annibale.cpufreq_late while running */
SYSCTL_INT(_kern_annibale, OID_AUTO, cpufreq_late, CTLFLAG_RW | CTLFLAG_LOCKED, &late_percent, 0,
    "A frame is late from this share of the time it was given on");
static uint32_t rush_percent = 50;      /* boot-arg cpufreq_rush; kern.annibale.cpufreq_rush while running */
SYSCTL_INT(_kern_annibale, OID_AUTO, cpufreq_rush, CTLFLAG_RW | CTLFLAG_LOCKED, &rush_percent, 0,
    "A frame still not finished after this share of its time gets the rush clock; 0: none does");
static uint32_t trace_levels;           /* boot-arg touch_lat=1: a line in the log for every change of level */
static uint32_t rush_mhz = 2500;        /* boot-arg cpufreq_rush_mhz; kern.annibale.cpufreq_rush_mhz while running */
SYSCTL_INT(_kern_annibale, OID_AUTO, cpufreq_rush_mhz, CTLFLAG_RW | CTLFLAG_LOCKED, &rush_mhz, 0,
    "MHz the processors run at while a frame takes long");
static uint32_t ddr_mhz = 4224;         /* boot-arg cpufreq_ddr_mhz; kern.annibale.cpufreq_ddr_mhz while running */
SYSCTL_INT(_kern_annibale, OID_AUTO, cpufreq_ddr_mhz, CTLFLAG_RW | CTLFLAG_LOCKED, &ddr_mhz, 0,
    "MHz the processors ask the memory to run at while a touch or frames in a run keep them up; 0: they do not ask");
static uint32_t get_interval_ms = 500;  /* kern.annibale.cpufreq_get_ms: periodic SCMI GET interval per domain; 0 disables */
SYSCTL_INT(_kern_annibale, OID_AUTO, cpufreq_get_ms, CTLFLAG_RW | CTLFLAG_LOCKED, &get_interval_ms, 0,
    "Milliseconds between staggered SCMI PERF_LEVEL_GET observation queries per domain; 0: off");
static uint32_t rushes;
SYSCTL_INT(_kern_annibale, OID_AUTO, cpufreq_rushes, CTLFLAG_RD | CTLFLAG_LOCKED, &rushes, 0,
    "Frames that got the rush clock since boot");
static int cpufreq_boost_sysctl SYSCTL_HANDLER_ARGS;
SYSCTL_PROC(_kern_annibale, OID_AUTO, cpufreq_boost, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, cpufreq_boost_sysctl, "I", "MHz a touch and frames in a run keep the processors at");

#define PERF_DOMAINS            2
#define MAX_LEVELS              32
#define MAX_CORES               8

#define TICK_MS                 50
#define OFF_TICK_MS             1000     /* ... with the panel off, while every core is under OFF_BUSY thousandths busy */
#define OFF_BUSY                300
#define DOWN_MS                 200
#define BOOST_MS                300
#define BOOST_MHZ               1500            /* cpufreq_boost=N; a frame that needs more than this gets the rush clock */
#define MEASURE_MS              40              /* the shortest stretch the load is taken over */
#define RUSH_TICK_MS            4               /* the governor's tick while a frame rushes */
#define RUSH_HOLD_MS            20              /* brief hold after a rushing frame so back-to-back heavy frames do not sawtooth */
#define PUSH_GAP_MS             40
#define PUSH_HOLD_MS            100
#define CEILING_MHZ             0               /* 0: full SCMI level table (3532 / 4320 MHz); override with cpufreq_mhz=N */
#define BUSY_TARGET             800             /* thousandths */
#define REPORT_MS               30000
#define RISE_MS                 200             /* monotonic ms under RELEASE_TENTHS per thermal limit step up */

#define CAP_SRC_THERMAL         (1u << 0)
#define CAP_SRC_THERMAL_CUT     (1u << 1)
#define CAP_SRC_NO_READING      (1u << 2)
#define CAP_SRC_BATT_WARM       (1u << 3)
#define CAP_SRC_BATT_HOT        (1u << 4)

#define TSENS_STATUS(sensor)    (0xa0 + 4 * (sensor))   /* last reading: [11:0] signed tenths of a degree */
#define TSENS_VALID             (1u << 21)
#define TSENS_STALE_MS          200     /* a reading older than this no longer stands in for a missing one */
#define TSENS_SENSORS           15      /* sensors are numbered from 1 and the widest group ends at 14 */
#define HOT_TENTHS              900
#define RELEASE_TENTHS          820
#define CUT_TENTHS              950
#define BATT_WARM_C             42
#define BATT_WARM_RELEASE_C     40
#define BATT_HOT_C              45
#define BATT_HOT_RELEASE_C      43
#define STEP_TENTHS             50      /* a tick-to-tick move of the group maximum this large is counted */
#define SWING_TENTHS            100     /* a sensor whose own spread over a window reaches this is counted */
#define NO_READING              (-10000)

static const struct {
	const char *name;
	vm_offset_t phys;
	uint32_t first, last;   /* sensors (stock thermal-zones: cpu-0-*, cpuss-0-*; cpu-1-*, cpuss-1-*; gpuss-*) */
} tsens_groups[] = {
	{ "cluster 0", 0x0c228000, 1, 14 },
	{ "cluster 1", 0x0c229000, 1, 6 },
	{ "GPU", 0x0c22a000, 1, 8 },
};
#define TSENS_GROUPS            (sizeof(tsens_groups) / sizeof(tsens_groups[0]))
#define TSENS_GPU               2

static volatile uint32_t *scmi_shmem, *scmi_doorbell;
static uint32_t scmi_token, mode;
static vm_offset_t tsens_base[TSENS_GROUPS];
static uint64_t touch_at;                       /* mach_absolute_time() of the last touch; 0: none yet */
static uint64_t wi_boost_until, wi_overrun_until, wi_last_wake;
static uint32_t ui_quantum_expiries;
#define WI_WAKE_BOOST    1u
#define WI_WAKE_CEILING  2u
static uint32_t wi_wake_targets;
static uint64_t wi_min_boost_abs, wi_max_boost_abs, wi_overrun_abs, wi_wake_gap_abs, wi_run_gap_abs;
static uint64_t push_gap_abs, push_hold_abs, rise_abs;
static uint64_t wi_rush_until;                  /* a frame takes long: the rush clock, at most until then; 0: none */
static uint64_t fp_work_until;
/*
 * The last two frames of each interactive kind of work interval (render server, client, HID
 * delivery, compositor). Only frames that follow one another within wi_run_gap_abs raise the
 * clock: with nothing moving, the home screen is still drawn 10 times a second (kernel-12377-
 * scanlink-i1), and a boost from each of those frames kept both clusters at 2.4 GHz.
 */
static uint64_t wi_frame_at[4][2];
static bool governing;
static uint32_t boost_mhz = BOOST_MHZ;
static uint8_t batt_thermal_state;      /* 0: normal, 1: >=42 C (cap at boost), 2: >=45 C (cap at level 0) */

/* domain N is cluster N, whose sensors are tsens_groups[N]; levels slowest first */
enum {
	REQ_SRC_LOAD    = 1u << 0,
	REQ_SRC_TOUCH   = 1u << 1,
	REQ_SRC_WI      = 1u << 2,
	REQ_SRC_OVERRUN = 1u << 3,
	REQ_SRC_RUSH    = 1u << 4,
};
static struct {
	bool ours, known, table_valid, set_allowed, refused, hot;
	bool accepted_valid, rb_valid, pending_protective;
	uint32_t count, key[MAX_LEVELS], khz[MAX_LEVELS];       /* key: what LEVEL_SET takes (index or value) */
	uint32_t boot, ceiling, boost, now, limit;              /* indices into key[] and khz[]; limit: thermal cap */
	uint32_t request, req_src_mask, cap, cap_mask, target;
	uint32_t rb_index, rb_key, rate_limit_us, fault_streak, last_failed_cap;
	int32_t last_err;
	uint64_t rate_limit_abs, last_set_at, retry_after, rb_at, next_get_at;
	uint64_t eval_at, cool_abs;                             /* monotonic timebase for thermal limit recovery */
	uint64_t low_since;                                     /* since when a slower level would do; 0: not */
	uint64_t rushed_at;                                     /* last tick where rush raised the level */
	bool rushed;                                            /* raised by a rushing frame: drops after RUSH_HOLD_MS without full DOWN_MS */
	uint32_t push;                                          /* the level late frames ask for (perf_push()); 0: none */
	uint64_t pushed_at;                                     /* ... and when that last moved */
	uint64_t acct_since, work, work_before;                 /* clock (kHz) times time, all told and at last load sample */
	uint32_t mean_khz;                                      /* the mean clock of the stretch the load was taken over */
	uint64_t at[MAX_LEVELS], asking;                        /* time at each level and in LEVEL_SET, since last report */
	uint64_t cap_active_abs, limited_abs, unmet_abs, unknown_abs;
	uint64_t src_load_abs, src_touch_abs, src_wi_abs, src_overrun_abs, src_rush_abs;
	uint64_t hot_touch_abs, hot_wi_abs, hot_overrun_abs, hot_rush_abs;
	uint32_t changes, hot_entries;
	uint32_t hot_by_temp, hot_by_no_reading;
	uint32_t set_fail, set_retries, get_ok, get_fail, get_mismatch_low, get_mismatch_high, get_skipped;
	int32_t hottest, coolest;
	uint32_t ticks, hot_ticks, mask_changes, valid_mask;
	uint32_t raw_samples, cached_samples, expired_samples;
	uint32_t cached_peak_ticks, no_peak_ticks;
	uint64_t hot_at[MAX_LEVELS];
	int32_t smin[TSENS_SENSORS], smax[TSENS_SENSORS];
	uint32_t hot_sensors;
	int32_t prev, step_max;
	uint32_t steps;
	uint64_t gap_start_stamp[TSENS_SENSORS];                /* per-sensor ongoing missing-VALID streak (ms+1, 0=none) */
	uint32_t gap_max_ms, gap_events;
} perf_domain[PERF_DOMAINS];

static uint32_t reports;                /* which 30 s report this is, so a window can be placed in a run */

static void
tell(const char *format, ...) __printflike(1, 2);

/* to the loader's log as well: this runs early, and the kernel's own log of a run keeps only its end */
static void
tell(const char *format, ...)
{
	char line[256];
	va_list list;

	va_start(list, format);
	vsnprintf(line, sizeof(line), format, list);
	va_end(list);
	if (disable_serial_output || disable_kprintf_output) {
		loader_log_line(line);
	} else {
		printf("%s", line);
	}
}

/* Adds that each wait for the one before: about the core's clock in MHz. */
static uint32_t
chain_mhz(void)
{
	uint64_t x = 0, start, nanos;
	boolean_t enabled = ml_set_interrupts_enabled(FALSE);

	start = mach_absolute_time();
	for (uint32_t i = 0; i < 10000; i++) {
		__asm__ volatile (".rept 1000\n\tadd %0, %0, #1\n\t.endr" : "+r"(x));
	}
	absolutetime_to_nanoseconds(mach_absolute_time() - start, &nanos);
	ml_set_interrupts_enabled(enabled);
	return nanos ? (uint32_t)(10000000ULL * 1000 / nanos) : 0;
}

/* For adreno8_speed_tick(): the last touch, which boosts the GPU as it boosts the processors. */
uint64_t
annibale_cpufreq_touched(void)
{
	return os_atomic_load(&touch_at, relaxed);
}

#include "annibale_cpufreq_tsens.inc"
#include "annibale_cpufreq_scmi.inc"
#include "annibale_cpufreq_w66_hook.inc"

/*
 * Work-interval callbacks only need to know whether an upshift is possible.
 * Publish the governor's effective thermal and battery caps as a single
 * eligibility mask after SETs and readback. An uncertain SCMI outcome
 * must be verified before another boost. Suppressing the wake does not
 * shorten a work interval or inhibit the governor's regular tick.
 */
static bool park_parked(uint32_t d);

static void
perfctl_publish_wake_targets(void)
{
	uint32_t targets = 0;

	for (uint32_t d = 0; d < PERF_DOMAINS; d++) {
		const __typeof__(perf_domain[0]) *pd = &perf_domain[d];
		if (!pd->ours || !pd->known || pd->refused || !pd->accepted_valid ||
		    park_parked(d) || pd->now >= pd->cap || (pd->rb_valid && pd->rb_index > pd->cap)) {
			continue;
		}
		targets |= WI_WAKE_CEILING;
		if (pd->now < pd->boost) {
			targets |= WI_WAKE_BOOST;
		}
	}
	os_atomic_store(&wi_wake_targets, targets, relaxed);
}

static void
batt_thermal_update(uint64_t now)
{
	int batt_c = annibale_battery_temperature();
	int batt_dc = annibale_battery_temperature_dc();
	uint8_t next = batt_thermal_state;

	if (batt_dc <= -1000 && batt_c > -100) {
		batt_dc = batt_c * 10;
	}
	if (batt_c > -100) {
		/* Hold the previous thermal decision across an unavailable sample. */
		w73_ddr_hot = batt_dc >= ANN_GP_W73_DDR_COOL_DC;
		if (batt_c >= BATT_HOT_C) {
			next = 2;
		} else if (batt_c >= BATT_WARM_C) {
			next = next == 2 && batt_c >= BATT_HOT_RELEASE_C ? 2 : 1;
		} else if (batt_c < BATT_WARM_RELEASE_C) {
			next = 0;
		} else if (next == 2 && batt_c < BATT_HOT_RELEASE_C) {
			next = 1;
		}
		if (next != batt_thermal_state) {
			batt_thermal_state = next;
			tell("cpufreq: battery %d.%d C -> thermal cap state %u\n",
			    batt_dc / 10, batt_dc < 0 ? (-batt_dc % 10) : (batt_dc % 10), next);
		}
	}
	cpufreq_w66_update(batt_dc, now);
}

static uint32_t
batt_thermal_cap(uint32_t d)
{
	const __typeof__(perf_domain[0]) *pd = &perf_domain[d];
	/* Emergency 45 C battery hot latch always forces slowest OPP immediately. */
	if (batt_thermal_state >= 2) {
		return 0;
	}
	/* When Wave-66 is active, its 6-tier deci-degree +/-1 OPP slew envelope replaces
	 * the legacy 42 C cliff (pd->boost = 1500 MHz) so warm usage stays smooth. */
	if (cpufreq_thermal_w66) {
		return cpufreq_w66_refine_batt_cap(d, pd->ceiling);
	}
	return batt_thermal_state == 1 ? pd->boost : pd->ceiling;
}

/* The level late frames ask for in domain d, 0 without any: up while they come, down once they stop. */
static uint32_t
perf_push(uint32_t d, uint64_t now, bool overrun)
{
	__typeof__(perf_domain[0]) *pd = &perf_domain[d];
	uint32_t levels = overrun_levels;

	if (levels == 0) {
		pd->push = 0;
		return overrun ? pd->ceiling : 0;
	}
	if (overrun && (pd->push == 0 || now - pd->pushed_at >= push_gap_abs)) {
		pd->push = MIN(MAX(pd->push, pd->boost) + MIN(levels, MAX_LEVELS), pd->ceiling);
		pd->pushed_at = now;
	} else if (!overrun && pd->push != 0 && now - pd->pushed_at >= push_hold_abs) {
		pd->push = pd->push > pd->boost + 1 ? pd->push - 1 : 0;
		pd->pushed_at = now;
	}
	return pd->push;
}

/* The level the governor wants for domain d, given its busiest core's thousandths busy. */
static uint32_t
perf_want(uint32_t d, uint32_t busy, uint64_t now, uint64_t boost_abs, bool valid, int32_t t,
    bool wi_boost, bool overrun_boost, bool rush)
{
	__typeof__(perf_domain[0]) *pd = &perf_domain[d];
	uint32_t want = 0, khz = (uint32_t)((uint64_t)pd->mean_khz * busy / BUSY_TARGET);
	uint32_t bcap, cap, cap_mask = 0, push = perf_push(d, now, overrun_boost);
	uint64_t touched = os_atomic_load(&touch_at, relaxed);
	uint64_t dt_abs = pd->eval_at != 0 && now > pd->eval_at ? now - pd->eval_at : 0;
	uint64_t step_rise = rise_abs != 0 ? rise_abs : (uint64_t)RISE_MS * NSEC_PER_MSEC;
	bool was_hot = pd->hot;

	pd->eval_at = now;
	pd->hot = !valid || t >= HOT_TENTHS;
	pd->hot_entries += pd->hot && !was_hot;
	pd->hot_by_temp += pd->hot && !was_hot && valid;
	pd->hot_by_no_reading += pd->hot && !was_hot && !valid;
	if (!valid || t >= CUT_TENTHS) {
		pd->limit = 0;
		pd->cool_abs = 0;
	} else if (t >= HOT_TENTHS) {
		/* Clamp to current accepted level before stepping down so a domain running below ceiling drops at once. */
		if (pd->accepted_valid && pd->now < pd->limit) {
			pd->limit = pd->now;
		}
		if (pd->limit > 0) {
			pd->limit--;
		}
		pd->cool_abs = 0;
	} else if (t < RELEASE_TENTHS && pd->limit < pd->ceiling) {
		pd->cool_abs += dt_abs;
		if (pd->cool_abs >= step_rise) {
			pd->limit++;
			pd->cool_abs = 0;
		}
	}
	cap = pd->ceiling;
	if (pd->limit < pd->ceiling || !valid || t >= CUT_TENTHS) {
		uint32_t tbits = CAP_SRC_THERMAL | (!valid ? CAP_SRC_NO_READING : 0u) |
		    (valid && t >= CUT_TENTHS ? CAP_SRC_THERMAL_CUT : 0u);
		if (pd->limit < cap) {
			cap = pd->limit;
			cap_mask = tbits;
		} else if (pd->limit == cap) {
			cap_mask |= tbits;
		}
	}
	bcap = batt_thermal_cap(d);
	if (batt_thermal_state >= 2 || bcap < pd->ceiling) {
		uint32_t bbits = batt_thermal_state >= 2 ? CAP_SRC_BATT_HOT : CAP_SRC_BATT_WARM;
		if (bcap < cap) {
			cap = bcap;
			cap_mask = bbits;
		} else if (bcap == cap) {
			cap_mask |= bbits;
		}
	}
	pd->cap = cap;
	pd->cap_mask = cap_mask;
	if (mode == 3) {
		pd->request = pd->ceiling;
		pd->req_src_mask = pd->ceiling > 0 ? REQ_SRC_LOAD : 0u;
		return cap;
	}
	uint32_t src_mask = 0u;
	bool touch_active = touched != 0 && now - touched < boost_abs;
	while (want < pd->ceiling && pd->khz[want] < khz) {
		want++;
	}
	if (want > 0) {
		src_mask |= REQ_SRC_LOAD;
	}
	if ((touch_active || wi_boost) && want < pd->boost) {
		if (touch_active) {
			src_mask |= REQ_SRC_TOUCH;
		}
		if (wi_boost) {
			src_mask |= REQ_SRC_WI;
		}
		want = pd->boost;
	}
	if (push > want) {
		src_mask |= REQ_SRC_OVERRUN;
		want = push;
	}
	uint32_t before_rush = want;
	while (rush && want < pd->ceiling && pd->khz[want + 1] <= rush_mhz * 1000) {
		want++;
	}
	if (want > before_rush) {
		src_mask |= REQ_SRC_RUSH;
		pd->rushed = true;
		pd->rushed_at = now;
	} else if (before_rush >= pd->now && before_rush > 0) {
		pd->rushed = false;
	}
	pd->request = want;
	pd->req_src_mask = src_mask;
	return MIN(want, cap);
}

#include "annibale_cpufreq_report.inc"
#include "annibale_cpufreq_launch.inc"
#include "annibale_cpufreq_park.inc"

static void
governor_thread(void *arg __unused, wait_result_t wr __unused)
{
	const ml_topology_info_t *topology = ml_get_topology_info();
	uint64_t idle_before[MAX_CORES] = { 0 }, then = mach_absolute_time(), boost_abs, down_abs, rush_hold_abs;
	uint64_t report_ns = 0, measured = then, measure_abs, ddr_until = 0, get_abs = 0;
	uint32_t busy[PERF_DOMAINS] = { 0 };

	nanoseconds_to_absolutetime(MEASURE_MS * NSEC_PER_MSEC, &measure_abs);
	nanoseconds_to_absolutetime(BOOST_MS * NSEC_PER_MSEC, &boost_abs);
	nanoseconds_to_absolutetime(DOWN_MS * NSEC_PER_MSEC, &down_abs);
	nanoseconds_to_absolutetime(RUSH_HOLD_MS * NSEC_PER_MSEC, &rush_hold_abs);
	if (rise_abs == 0) {
		nanoseconds_to_absolutetime((uint64_t)RISE_MS * NSEC_PER_MSEC, &rise_abs);
	}
	if (get_interval_ms != 0) {
		nanoseconds_to_absolutetime((uint64_t)get_interval_ms * NSEC_PER_MSEC, &get_abs);
	}
	for (uint32_t d = 0; d < PERF_DOMAINS; d++) {
		perf_domain[d].acct_since = then;
		perf_domain[d].eval_at = then;
		if (perf_domain[d].next_get_at == 0 && get_abs != 0) {
			perf_domain[d].next_get_at = then + (get_abs / 2u) * (d + 1u);
		}
		perf_domain[d].hottest = NO_READING;
		perf_domain[d].coolest = NO_READING;
		perf_domain[d].prev = NO_READING;
		for (uint32_t s = 0; s < TSENS_SENSORS; s++) {
			perf_domain[d].smin[s] = perf_domain[d].smax[s] = NO_READING;
		}
	}
	for (unsigned int i = 0; i < topology->num_cpus && i < MAX_CORES; i++) {
		ml_cpu_idle_time((int)i, &idle_before[i]);
	}
	park_init(topology);
	for (;;) {
		uint64_t now, span, ns;
		struct tsens_sample_out samples[TSENS_GROUPS];
		int32_t per[PERF_DOMAINS][TSENS_SENSORS];
		bool protective[PERF_DOMAINS] = { false, false };
		bool urgent_set_ran = false;

		uint64_t sleep_now = mach_absolute_time();
		uint32_t tick_ms = sleep_now < os_atomic_load(&wi_rush_until, relaxed) ? RUSH_TICK_MS : TICK_MS;
		if (tick_ms > RUSH_TICK_MS) {
			uint64_t ovr_until = os_atomic_load(&wi_overrun_until, relaxed);
			for (uint32_t d = 0; d < PERF_DOMAINS; d++) {
				const __typeof__(perf_domain[0]) *pd = &perf_domain[d];
				if (pd->ours && pd->known && pd->rushed && pd->low_since != 0) {
					uint64_t hold_until = pd->rushed_at + rush_hold_abs;
					if (ovr_until > hold_until) {
						hold_until = ovr_until;
					}
					if (hold_until > sleep_now) {
						uint64_t rem_ns = 0;
						absolutetime_to_nanoseconds(hold_until - sleep_now, &rem_ns);
						uint32_t rem_ms = (uint32_t)((rem_ns + NSEC_PER_MSEC - 1) / NSEC_PER_MSEC);
						tick_ms = MIN(tick_ms, MAX(rem_ms, RUSH_TICK_MS));
					} else {
						tick_ms = MIN(tick_ms, RUSH_TICK_MS);
					}
				}
			}
		}

		/* With the panel off and little to do, the lowest clock and the temperature can wait for a common beat. */
		assert_wait_deadline((event_t)&touch_at, THREAD_UNINT,
		    annibale_rest_deadline(tick_ms, MAX(busy[0], busy[1]) < OFF_BUSY ? OFF_TICK_MS : tick_ms));
		thread_block(THREAD_CONTINUE_NULL);
		annibale_freeze_check(annibale_touch_last());
		now = mach_absolute_time();
		span = now - then;
		if (span == 0) {
			continue;
		}
		/* Parking, launch placement and both cap decisions use the same battery sample. */
		if (governing) {
			batt_thermal_update(now);
		}
		/* A tick brought forward says nothing about load: a few milliseconds of one frame read as a busy core. */
		if (now - measured >= measure_abs) {
			uint64_t window = now - measured;
			uint32_t core_busy[MAX_CORES] = { 0 }, need_khz[PERF_DOMAINS];

			bzero(busy, sizeof(busy));
			for (unsigned int i = 0; i < topology->num_cpus && i < MAX_CORES; i++) {
				uint32_t d = (topology->cpus[i].phys_id >> 16) & 0xff;
				uint64_t idle = 0, idle_span;

				if (d >= PERF_DOMAINS || !ml_cpu_idle_time((int)i, &idle)) {
					continue;
				}
				idle_span = MIN(idle - idle_before[i], window);
				idle_before[i] = idle;
				core_busy[i] = (uint32_t)((window - idle_span) * 1000 / window);
				busy[d] = MAX(busy[d], core_busy[i]);
			}
			for (uint32_t d = 0; d < PERF_DOMAINS; d++) {
				uint64_t work = perf_domain[d].work + (now - perf_domain[d].acct_since) * perf_domain[d].khz[perf_domain[d].now];

				perf_domain[d].mean_khz = (uint32_t)((work - perf_domain[d].work_before) / window);
				perf_domain[d].work_before = work;
				need_khz[d] = (uint32_t)((uint64_t)perf_domain[d].mean_khz * busy[d] / BUSY_TARGET);
			}
			park_measure(core_busy, need_khz, now);
			measured = now;
		} else {
			park_launch_sync(now);
		}
		uint32_t ui_q = os_atomic_xchg(&ui_quantum_expiries, 0, relaxed);
		bool wi_boost = now < os_atomic_load(&wi_boost_until, relaxed);
		bool overrun_boost = now < os_atomic_load(&wi_overrun_until, relaxed) || ui_q >= 2;
		bool fingerprint = now < os_atomic_load(&fp_work_until, relaxed);
		bool rush = now < os_atomic_load(&wi_rush_until, relaxed) || fingerprint;
		uint64_t touched = os_atomic_load(&touch_at, relaxed);
		uint32_t boosts = (touched != 0 && now - touched < boost_abs ? 1 : 0) |
		    (wi_boost ? 2 : 0) | (overrun_boost || rush ? 4 : 0) | (fingerprint ? 8 : 0);

		/* Sample all three TSENS groups on the same `now` and publish the read-only thermal snapshot. */
		for (unsigned g = 0; g < TSENS_GROUPS; g++) {
			(void)tsens_scan_group(g, now, &samples[g], g < PERF_DOMAINS ? per[g] : NULL);
		}
		thermal_snapshot_publish(now, samples);

		/* Update per-domain thermal stats, accounting, and desired targets before any SCMI traffic. */
		for (uint32_t d = 0; d < PERF_DOMAINS; d++) {
			__typeof__(perf_domain[0]) *pd = &perf_domain[d];
			bool valid = samples[d].valid;
			int32_t t = samples[d].peak_deci_c;
			bool hot_tick = valid && t >= HOT_TENTHS;
			uint32_t want;

			if (!pd->ours || !pd->known) {
				continue;
			}
			for (uint32_t s = tsens_groups[d].first; s <= tsens_groups[d].last; s++) {
				if (per[d][s] == NO_READING) {
					continue;
				}
				if (!(samples[d].raw_mask & (1u << s))) {
					pd->cached_samples++;
				}
				pd->smin[s] = pd->smin[s] == NO_READING ? per[d][s] : MIN(pd->smin[s], per[d][s]);
				pd->smax[s] = pd->smax[s] == NO_READING ? per[d][s] : MAX(pd->smax[s], per[d][s]);
				if (hot_tick && per[d][s] == t) {
					pd->hot_sensors |= 1u << s;
				}
			}
			tsens_track_gaps(d, now, samples[d].raw_mask);
			pd->raw_samples += __builtin_popcount(samples[d].raw_mask);
			pd->expired_samples += __builtin_popcount(samples[d].expired_mask);
			pd->cached_peak_ticks += valid && !samples[d].peak_is_raw;
			pd->no_peak_ticks += !valid;
			pd->mask_changes += pd->ticks != 0 && samples[d].raw_mask != pd->valid_mask;
			pd->valid_mask = samples[d].raw_mask;
			pd->ticks++;
			pd->hot_ticks += hot_tick;
			pd->hot_at[pd->now] += hot_tick ? now - pd->acct_since : 0;
			if (valid) {
				int32_t step;

				pd->hottest = MAX(pd->hottest, t);
				pd->coolest = pd->coolest == NO_READING ? t : MIN(pd->coolest, t);
				step = pd->prev == NO_READING ? 0 : t - pd->prev;
				step = step < 0 ? -step : step;
				pd->step_max = MAX(pd->step_max, step);
				pd->steps += step >= STEP_TENTHS;
			}
			pd->prev = valid ? t : NO_READING;
			perf_account_interval(d, now);
			if (!governing) {
				continue;
			}
			want = perf_want(d, busy[d], now, boost_abs, valid, t, wi_boost, overrun_boost, rush);
			want = park_level(d, want, pd->cap, now);
			pd->target = want;
			protective[d] = (pd->accepted_valid && pd->now > pd->cap) ||
			    (!pd->accepted_valid && pd->cap < pd->ceiling) ||
			    (pd->rb_valid && pd->rb_index > pd->cap);
		}

		/* Pass 1: execute protective downclocks before any upscaling or observation GET. */
		if (governing) {
			scmi_channel_try_clear_dirty();
			for (uint32_t d = 0; d < PERF_DOMAINS; d++) {
				__typeof__(perf_domain[0]) *pd = &perf_domain[d];

				if (!pd->ours || !pd->known || pd->refused || !protective[d]) {
					continue;
				}
				pd->low_since = 0;
				if (perf_go(d, pd->target, now, boosts, true)) {
					urgent_set_ran = true;
					pd->rushed = false;
				}
			}
			/* Pass 2: normal frequency transitions and upscaling. */
			for (uint32_t d = 0; d < PERF_DOMAINS; d++) {
				__typeof__(perf_domain[0]) *pd = &perf_domain[d];
				uint32_t want = pd->target;

				if (!pd->ours || !pd->known || pd->refused || protective[d]) {
					continue;
				}
				if (want > pd->now) {
					pd->low_since = 0;
					(void)perf_go(d, want, now, boosts, false);
				} else if (want < pd->now) {
					bool rush_expired = pd->rushed && !overrun_boost &&
					    now >= pd->rushed_at && now - pd->rushed_at >= rush_hold_abs;
					pd->low_since = pd->low_since ? pd->low_since : now;
					if (park_parked(d) || rush_expired || now - pd->low_since >= down_abs) {
						(void)perf_go(d, want, now, boosts, false);
					}
					if (pd->now == want) {
						pd->low_since = 0;
						pd->rushed &= rush;
					}
				} else {
					pd->low_since = 0;
				}
			}
			/* Pass 3: at most one observation or post-fault verification GET per tick. */
			uint32_t cfg_get_ms = get_interval_ms;
			if (cfg_get_ms != 0) {
				nanoseconds_to_absolutetime((uint64_t)cfg_get_ms * NSEC_PER_MSEC, &get_abs);
			} else {
				get_abs = 0;
			}
			if (urgent_set_ran || scmi_channel_dirty) {
				for (uint32_t d = 0; d < PERF_DOMAINS; d++) {
					__typeof__(perf_domain[0]) *pd = &perf_domain[d];
					if (pd->ours && pd->known && pd->accepted_valid && !park_parked(d) &&
					    get_abs != 0 && now >= pd->next_get_at) {
						pd->get_skipped++;
						pd->next_get_at = now + get_abs;
					}
				}
			} else {
				int pick = -1;
				for (uint32_t d = 0; d < PERF_DOMAINS; d++) {
					__typeof__(perf_domain[0]) *pd = &perf_domain[d];
					if (pd->ours && pd->known && !pd->accepted_valid && !pd->refused && now >= pd->next_get_at) {
						pick = (int)d;
						break;
					}
				}
				if (pick < 0 && get_abs != 0) {
					for (uint32_t d = 0; d < PERF_DOMAINS; d++) {
						__typeof__(perf_domain[0]) *pd = &perf_domain[d];
						if (!pd->ours || !pd->known || now < pd->next_get_at) {
							continue;
						}
						/*
						 * K90 CPUCP returns SCMI_FW_INVALID_PARAM (-2) for PERF_LEVEL_GET on a
						 * parked/power-collapsed cluster; skip routine polls while parked so we do
						 * not wake CPUCP or count spurious GET failures.
						 */
						if (park_parked(d) && !pd->pending_protective) {
							pd->next_get_at = now + get_abs;
							continue;
						}
						pick = (int)d;
						break;
					}
				}
				if (pick >= 0) {
					perf_observe_get((uint32_t)pick, now, boosts);
					perf_domain[pick].next_get_at = now +
					    (get_abs != 0 ? get_abs : perf_retry_backoff_abs(&perf_domain[pick]));
				}
			}
			perfctl_publish_wake_targets();
		}

		/*
		 * Memory clock request and GPU idle tick run strictly after CPU thermal actions so
		 * GPU HFI drain never delays an urgent processor downclock.
		 */
		ddr_until = (boosts & 3) != 0 ? now + down_abs : ddr_until;
		annibale_ddr_request(governing && now < ddr_until ? cpufreq_w73_ddr_mhz(ddr_mhz) : 0);
		AnnibaleGPUIdleSpeed();
		absolutetime_to_nanoseconds(span, &ns);
		report_ns += ns;
		then = now;
		if (report_ns >= REPORT_MS * NSEC_PER_MSEC) {
			tsens_diag_capture();
			report(report_ns, now);
			report_ns = 0;
		}
	}
}

#include "annibale_cpufreq_frames.inc"

/* The current clocks and sensor maxima for the framebuffer performance overlay; reads race the governor by a word at worst. */
void
annibale_cpufreq_stats(uint32_t mhz[2], int32_t tenths[2])
{
	for (uint32_t d = 0; d < PERF_DOMAINS; d++) {
		const __typeof__(perf_domain[0]) *pd = &perf_domain[d];

		mhz[d] = pd->ours && pd->known ? (pd->khz[pd->now] + 500) / 1000 : 0;
		tenths[d] = pd->ours && pd->known ? pd->prev : NO_READING;
	}
}

/* Lock-free thermal cap and fast-cluster park state for the framebuffer performance overlay. */
void annibale_cpufreq_hud_state(uint32_t *cap_mask, bool *fast_parked);
void
annibale_cpufreq_hud_state(uint32_t *cap_mask, bool *fast_parked)
{
	uint32_t mask = 0;

	for (uint32_t d = 0; d < PERF_DOMAINS; d++) {
		const __typeof__(perf_domain[0]) *pd = &perf_domain[d];

		if (pd->ours && pd->known) {
			mask |= pd->cap_mask;
		}
	}
	if (cap_mask != NULL) {
		*cap_mask = mask;
	}
	if (fast_parked != NULL) {
		*fast_parked = park_parked(1);
	}
}

/* Serialized sensor work starts before the first touch. Bound the request even
 * if the firmware stalls. The governor still applies thermal and battery caps. */
void
annibale_cpufreq_fingerprint(bool active)
{
	if (!governing) {
		return;
	}
	uint64_t until = 0;
	if (active) {
		uint64_t duration;
		nanoseconds_to_absolutetime(2ULL * NSEC_PER_SEC, &duration);
		until = mach_absolute_time() + duration;
	}
	os_atomic_store(&fp_work_until, until, relaxed);
	thread_wakeup((event_t)&touch_at);
}

/* A touch (annibale_input.c's touch_post()): the governor raises the level now rather than at its next tick. */
void
annibale_cpufreq_touch(void)
{
	uint64_t now = mach_absolute_time(), last = os_atomic_xchg(&touch_at, now, relaxed), boost_abs;

	nanoseconds_to_absolutetime(BOOST_MS * NSEC_PER_MSEC, &boost_abs);
	if (governing && (last == 0 || now - last >= boost_abs)) {
		thread_wakeup((event_t)&touch_at);      /* (a touch in a boost already given needs nothing more) */
	}
}

#ifdef KERNEL
static void gemnoc_qos_apply_boot(void);
#endif

void
annibale_cpufreq_init(void)
{
	const ml_topology_info_t *topology = ml_get_topology_info();
	uint32_t out[4], words, version, domains;
	char line[160];
	thread_t thread;
	int32_t status;

#ifdef KERNEL
	gemnoc_qos_apply_boot();
#endif
	annibale_spmi_adc5_init();
	if (!PE_parse_boot_argn("cpufreq", &mode, sizeof(mode)) || mode < 1 || mode > 3) {
		thermal_snapshot_reset(false);
		return;
	}
	for (unsigned g = 0; g < TSENS_GROUPS; g++) {
		tsens_base[g] = ml_io_map(tsens_groups[g].phys, 0x200);
	}
	thermal_snapshot_reset(true);
	tsens_diag_capture();
	uint32_t fast_mask = 0, allowed_mask = 0;
	for (unsigned int i = 0; i < topology->num_cpus && i < MAX_CORES; i++) {
		uint32_t cluster = (topology->cpus[i].phys_id >> 16) & 0xff;

		allowed_mask |= 1u << i;
		if (cluster == 1u) {
			fast_mask |= 1u << i;
		}
		if (cluster < PERF_DOMAINS) {
			perf_domain[cluster].ours = true;
		}
	}
	launch_boost_init(fast_mask, allowed_mask);
	scmi_shmem = (volatile uint32_t *)ml_io_map(SCMI_SHMEM_PHYS, SCMI_SHMEM_SIZE);
	scmi_doorbell = (volatile uint32_t *)(ml_io_map(SCMI_DOORBELL_PHYS, SCMI_DOORBELL_SIZE) + SCMI_DOORBELL);
	scmi_channel_dirty = false;
	temperatures(line, sizeof(line));
	tell("cpufreq: %s; SCMI channel status %#x; a chain of adds at %u MHz on core %#llx\n", line, scmi_shmem[SHMEM_STATUS / 4],
	    chain_mhz(), __builtin_arm_rsr64("MPIDR_EL1") & 0xffffff);
	PE_parse_boot_argn("cpufreq_boost", &boost_mhz, sizeof(boost_mhz));
	words = 1;
	status = scmi_call(PERF_VERSION, NULL, 0, out, &words);
	if (status != 0 || words < 1) {
		tell("cpufreq: SCMI performance protocol: no answer (status %d)\n", status);
		return;
	}
	version = out[0];
	words = 4;
	status = scmi_call(PERF_ATTRIBUTES, NULL, 0, out, &words);
	domains = status == 0 && words >= 1 ? out[0] & 0xffff : 0;
	tell("cpufreq: SCMI performance protocol %u.%u, %u domains (status %d)\n", version >> 16, version & 0xffff, domains, status);
	for (uint32_t d = 0; d < domains && d < PERF_DOMAINS; d++) {
		perf_describe(d, version);
	}
	nanoseconds_to_absolutetime(4ULL * NSEC_PER_MSEC, &wi_min_boost_abs);
	nanoseconds_to_absolutetime(25ULL * NSEC_PER_MSEC, &wi_max_boost_abs);
	nanoseconds_to_absolutetime(32ULL * NSEC_PER_MSEC, &wi_overrun_abs);
	nanoseconds_to_absolutetime(8ULL * NSEC_PER_MSEC, &wi_wake_gap_abs);
	nanoseconds_to_absolutetime(50ULL * NSEC_PER_MSEC, &wi_run_gap_abs);
	nanoseconds_to_absolutetime(PUSH_GAP_MS * NSEC_PER_MSEC, &push_gap_abs);
	nanoseconds_to_absolutetime(PUSH_HOLD_MS * NSEC_PER_MSEC, &push_hold_abs);
	nanoseconds_to_absolutetime((uint64_t)RISE_MS * NSEC_PER_MSEC, &rise_abs);
	PE_parse_boot_argn("touch_lat", &trace_levels, sizeof(trace_levels));
	PE_parse_boot_argn("cpufreq_overrun", &overrun_levels, sizeof(overrun_levels));
	PE_parse_boot_argn("cpufreq_late", &late_percent, sizeof(late_percent));
	PE_parse_boot_argn("cpufreq_rush", &rush_percent, sizeof(rush_percent));
	PE_parse_boot_argn("cpufreq_rush_mhz", &rush_mhz, sizeof(rush_mhz));
	PE_parse_boot_argn("cpufreq_ddr_mhz", &ddr_mhz, sizeof(ddr_mhz));
	perfctl_rush_init();
	governing = mode == 1 || mode == 3;
	if (governing) {
		perfctl_publish_wake_targets();
		sched_perfcontrol_register_callbacks(&annibale_perfctl_cbs, 0);
	}
	if (kernel_thread_start(governor_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_set_thread_name(thread, "cpufreq-governor");
		thread_deallocate(thread);
	}
}

static int
sched_stats_sysctl SYSCTL_HANDLER_ARGS
{
	const ml_topology_info_t *topology = ml_get_topology_info();
	uint64_t cluster_csw[PERF_DOMAINS] = { 0 };
	uint64_t cluster_ui_ns[PERF_DOMAINS] = { 0 };
	uint64_t cluster_bg_ns[PERF_DOMAINS] = { 0 };
	char text[512];
	int at = 0;

	if (topology == NULL) {
		return SYSCTL_OUT(req, "unavailable", sizeof("unavailable"));
	}
	for (unsigned int i = 0; i < topology->num_cpus && i < MAX_CORES; i++) {
		uint32_t d = (topology->cpus[i].phys_id >> 16) & 0xffu;
		uint64_t ui_ticks, bg_ticks, ui_ns = 0, bg_ns = 0;

		if (d >= PERF_DOMAINS) {
			continue;
		}
		cluster_csw[d] += os_atomic_load(&sched_cpu_stats[i].csw_count, relaxed);
		ui_ticks = os_atomic_load(&sched_cpu_stats[i].class_ticks[PERFCONTROL_CLASS_UI], relaxed) +
		    os_atomic_load(&sched_cpu_stats[i].class_ticks[PERFCONTROL_CLASS_ABOVEUI], relaxed) +
		    os_atomic_load(&sched_cpu_stats[i].class_ticks[PERFCONTROL_CLASS_USER_INITIATED], relaxed);
		bg_ticks = os_atomic_load(&sched_cpu_stats[i].class_ticks[PERFCONTROL_CLASS_UTILITY], relaxed) +
		    os_atomic_load(&sched_cpu_stats[i].class_ticks[PERFCONTROL_CLASS_BACKGROUND], relaxed);
		absolutetime_to_nanoseconds(ui_ticks, &ui_ns);
		absolutetime_to_nanoseconds(bg_ticks, &bg_ns);
		cluster_ui_ns[d] += ui_ns;
		cluster_bg_ns[d] += bg_ns;
	}
	at = snprintf(text, sizeof(text), "cpus=%u rec=%#x c0(csw=%llu ui=%llums bg=%llums) c1(csw=%llu ui=%llums bg=%llums)",
	    topology->num_cpus, park.now,
	    (unsigned long long)cluster_csw[0], (unsigned long long)(cluster_ui_ns[0] / NSEC_PER_MSEC),
	    (unsigned long long)(cluster_bg_ns[0] / NSEC_PER_MSEC),
	    (unsigned long long)cluster_csw[1], (unsigned long long)(cluster_ui_ns[1] / NSEC_PER_MSEC),
	    (unsigned long long)(cluster_bg_ns[1] / NSEC_PER_MSEC));
	return SYSCTL_OUT(req, text, MIN((size_t)at + 1u, sizeof(text)));
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, sched_stats, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, sched_stats_sysctl, "A", "Per-cluster scheduler context switch and QoS residency summary");

#ifdef KERNEL
#include "annibale_cpufreq_gemnoc.inc"
#endif

static int
cpufreq_boost_sysctl SYSCTL_HANDLER_ARGS
{
	int mhz = (int)boost_mhz, changed = 0;
	int error = sysctl_io_number(req, mhz, sizeof(mhz), &mhz, &changed);

	if (error != 0 || !changed) {
		return error;
	}
	if (mhz < 300 || mhz > 5000) {
		return EINVAL;
	}
	boost_mhz = (uint32_t)mhz;
	for (uint32_t d = 0; d < PERF_DOMAINS; d++) {
		perf_set_boost(d);
	}
	return 0;
}
