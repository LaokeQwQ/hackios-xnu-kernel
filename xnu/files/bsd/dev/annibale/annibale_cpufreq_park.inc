/*
 * Which processors take work, for annibale_cpufreq.c, which includes this.
 *
 * The two fast cores (cluster 1) cost about half as much again for the same work as the medium ones at the
 * clocks of everyday use, and a cluster switches itself off (CL5, psci_smp.c) only while none of its cores has
 * anything to do. They stay parked -- not recommended to the scheduler, as Apple's CLPC parks a cluster --
 * until a medium core has needed almost all it can give for PARK_OUT_WINDOWS measurements in a row, or all of
 * them have been busy that long. Then they take over from as many of the busiest medium cores: the threads
 * those ran are put on the fast ones, and as many cores run as before. After PARK_BACK_MS without such a
 * need the medium cores run alone again.
 *
 * All in governor_thread(). Nothing happens on a kernel that has not got both kinds of core.
 */
#define PARK_OUT_KHZ            3000000u        /* what a medium core has to need, of the 3532 MHz it can give */
#define PARK_BACK_KHZ           2000000u
#define PARK_OUT_WINDOWS        2               /* measurements, MEASURE_MS or more each */
#define PARK_ALL_BUSY           700             /* thousandths */
#define PARK_BACK_MS            1000

extern void sched_perfcontrol_update_recommended_cores(uint32_t recommended_cores);

static uint32_t park_enabled = 1;       /* boot-arg cpufreq_park; kern.annibale.cpufreq_park while running */
SYSCTL_INT(_kern_annibale, OID_AUTO, cpufreq_park, CTLFLAG_RW | CTLFLAG_LOCKED, &park_enabled, 0,
    "The fast cores stay off until the medium ones do not suffice; 0: every core takes work");
static struct {
	uint32_t fast, medium, irq_anchor, now; /* processors, a bit each: of either cluster, SPI/LPI anchor, and recommended */
	uint32_t heavy;                 /* measurements in a row that asked for the fast cores */
	uint64_t light_since, back_abs, out_at;
	uint32_t outs;
	uint32_t last_busy[MAX_CORES];
	bool     launch_active;
} park;
SYSCTL_INT(_kern_annibale, OID_AUTO, cpufreq_parked, CTLFLAG_RD | CTLFLAG_LOCKED, (int *)&park.now, 0,
    "The processors that take work, a bit each");
SYSCTL_INT(_kern_annibale, OID_AUTO, cpufreq_park_outs, CTLFLAG_RD | CTLFLAG_LOCKED, (int *)&park.outs, 0,
    "Times the fast cores were taken out since boot");

static void
park_init(const ml_topology_info_t *topology)
{
	for (unsigned int i = 0; i < topology->num_cpus && i < MAX_CORES; i++) {
		*(((topology->cpus[i].phys_id >> 16) & 0xff) == 1 ? &park.fast : &park.medium) |= 1u << i;
	}
	park.irq_anchor = park.medium & (~park.medium + 1u);
	park.now = park.fast | park.medium;
	nanoseconds_to_absolutetime(PARK_BACK_MS * NSEC_PER_MSEC, &park.back_abs);
	PE_parse_boot_argn("cpufreq_park", &park_enabled, sizeof(park_enabled));
	launch_boost_init(park.fast, park.fast | park.medium);
}

static bool
park_is_fast_blocked(void)
{
	return batt_thermal_state >= 2 ||
	    (perf_domain[1].hot && perf_domain[1].limit == 0);
}

/* Is domain d one whose cores are all parked? Nothing that asks for speed means it then. */
static bool
park_parked(uint32_t d)
{
	return d == 1 && park.fast != 0 && park.now != 0 && (park.now & park.fast) == 0;
}

/* The level for domain d in place of `want`: the slowest while parked; what the work needed that took the cores
 * out until they have been measured themselves, strictly bounded by `cap` (thermal + battery + external limits). */
static uint32_t
park_level(uint32_t d, uint32_t want, uint32_t cap, uint64_t now)
{
	const __typeof__(perf_domain[0]) *pd = &perf_domain[d];

	if (park_parked(d)) {
		return 0;
	}
	while (d == 1 && (park.launch_active ||
	    (park.out_at != 0 && now - park.out_at < 2 * TICK_MS * (park.back_abs / PARK_BACK_MS))) &&
	    want < cap && pd->khz[want] < PARK_OUT_KHZ) {
		want++;
	}
	return MIN(want, cap);
}

/*
 * The medium cores without as many of the busiest non-anchor ones as there are fast cores,
 * paired with the fast cluster. Keeps park.irq_anchor (the lowest-numbered cluster-0 core,
 * matching gic_spi_default_route() and Wi-Fi ITS LPI affinity) recommended so SPIs and LPIs
 * do not keep waking a parked C4 core.
 */
static uint32_t
park_heavy_set(const uint32_t busy[MAX_CORES])
{
	uint32_t kept = park.medium;

	for (int out = __builtin_popcount(park.fast); out > 0 && __builtin_popcount(kept) > 1; out--) {
		uint32_t evictable = kept & ~park.irq_anchor;
		int most = -1;

		if (evictable == 0) {
			break;
		}
		for (int i = 0; i < MAX_CORES; i++) {
			if ((evictable & (1u << i)) != 0 && (most < 0 || busy[i] > busy[most])) {
				most = i;
			}
		}
		kept &= ~(1u << most);
	}
	return kept | park.fast;
}

/* Sync bounded launch boosts on every governor wake so fast cores unpark immediately,
 * boosted threads are always unbound before re-parking, and thermal/battery emergency
 * cuts immediately shed fast-cluster work back to all medium cores. */
static void
park_launch_sync(uint64_t now)
{
	bool fast_blocked = park_is_fast_blocked();
	bool active = launch_boost_tick_and_unplace(now, fast_blocked, park.fast, park.fast | park.medium);

	park.launch_active = active;
	if (park.fast == 0 || park.medium == 0) {
		return;
	}
	if (fast_blocked && park_enabled && (park.now & park.fast) != 0) {
		park.now = park.medium;
		park.heavy = 0;
		park.light_since = 0;
		sched_perfcontrol_update_recommended_cores(park.medium);
		annibale_tl("tl: park %#x\n", park.medium);
		return;
	}
	if (active && park_enabled && (park.now & park.fast) == 0) {
		uint32_t want = park_heavy_set(park.last_busy);
		if (want != park.now) {
			park.now = want;
			park.heavy = 0;
			park.light_since = 0;
			park.outs++;
			park.out_at = now;
			sched_perfcontrol_update_recommended_cores(want);
			annibale_tl("tl: park %#x\n", want);
		}
	}
	if (active && (park.now & park.fast) != 0) {
		launch_boost_apply_pending(park.now);
	}
}

/* After a measurement: each processor's thousandths busy, and what the busiest of either cluster needs. */
static void
park_measure(const uint32_t busy[MAX_CORES], const uint32_t need_khz[PERF_DOMAINS], uint64_t now)
{
	uint32_t want = park.now;
	bool all_busy = true, parked;
	bool fast_blocked = park_is_fast_blocked();

	memcpy(park.last_busy, busy, sizeof(park.last_busy));
	park.launch_active = launch_boost_tick_and_unplace(now, fast_blocked, park.fast, park.fast | park.medium);
	if (park.fast == 0 || park.medium == 0) {
		return;
	}
	if (!park_enabled) {
		want = park.fast | park.medium;
	} else {
		for (int i = 0; i < MAX_CORES; i++) {
			all_busy &= (park.now & (1u << i)) == 0 || busy[i] >= PARK_ALL_BUSY;
		}
		parked = (park.now & park.fast) == 0;
		if (parked) {
			if (!fast_blocked && park.launch_active) {
				want = park_heavy_set(busy);
				park.heavy = 0;
				park.light_since = 0;
				park.outs++;
				park.out_at = now;
			} else {
				park.heavy = !fast_blocked && (need_khz[0] >= PARK_OUT_KHZ || all_busy) ? park.heavy + 1 : 0;
				if (park.heavy >= PARK_OUT_WINDOWS) {
					want = park_heavy_set(busy);
					park.heavy = 0;
					park.light_since = 0;
					park.outs++;
					park.out_at = now;
				}
			}
		} else if (fast_blocked) {
			want = park.medium;
			park.heavy = 0;
			park.light_since = 0;
		} else if (park.now == (park.fast | park.medium)) {
			want = park.launch_active ? park_heavy_set(busy) : park.medium;     /* (since boot, or since the switch was turned) */
		} else if (park.launch_active || all_busy || MAX(need_khz[0], need_khz[1]) >= PARK_BACK_KHZ) {
			park.light_since = 0;
		} else if (park.light_since == 0) {
			park.light_since = now;
		} else if (now - park.light_since >= park.back_abs) {
			want = park.medium;
		}
	}
	if (want != park.now) {
		park.now = want;
		sched_perfcontrol_update_recommended_cores(want);
		annibale_tl("tl: park %#x\n", want);
	}
	if (park.launch_active && (park.now & park.fast) != 0) {
		launch_boost_apply_pending(park.now);
	}
}
