/* Deliver audio overruns 10 ms apart with the governor parked between ticks.
   Count calls to thread_wakeup, not the number of physical CPU wakeups. */
static void audio_burst(unsigned count, unsigned expected)
{
    unsigned before = wakeups;
    uint64_t last = wi_last_wake;
    for (unsigned i = 0; i < count; i++) {
        now_ns += 10000000ULL;
        uint64_t at = now_ns;
        annibale_perfctl_work_interval(8, WORK_INTERVAL_TYPE_COREAUDIO,
            at - 9000000ULL, at, at - 1000000ULL);
        assert(wi_overrun_until == at + wi_overrun_abs);
        assert(annibale_perfctl_gpu_interactive_active(at));
    }
    assert(wakeups - before == expected);
    if (!expected) assert(wi_last_wake == last);
}

static void test_interval_wakes(void)
{
    /* A callback before the first tick can still reach the parked thread. */
    reset(1);
    annibale_cpufreq_init();
    audio_burst(1, 1);

    /* Warm battery (legacy cap w66=0): an underclocked domain can still rise to boost,
       then suppresses further wakes once at cap. */
    reset(1);
    cpufreq_thermal_w66 = 0;
    annibale_cpufreq_init();
    batt_temp_c = BATT_WARM_C;
    run(1);
    assert(batt_thermal_state == 1 && perf_domain[1].now == 0);
    audio_burst(1, 1);
    busy_now = 1000;
    run(10);
    assert(perf_domain[1].now == perf_domain[1].boost);
    audio_burst(100, 0);

    /* A hot battery blocks every upshift, even during interactive work. */
    batt_temp_c = BATT_HOT_C;
    run(1);
    assert(batt_thermal_state == 2 && !perf_domain[1].now);
    audio_burst(100, 0);
    annibale_perfctl_work_interval(6, WORK_INTERVAL_TYPE_CA_CLIENT, now_ns, 0, now_ns + 8000000ULL);
    now_ns += 16000000ULL;
    annibale_perfctl_work_interval(6, WORK_INTERVAL_TYPE_CA_CLIENT, now_ns, 0, now_ns + 8000000ULL);
    assert(wi_boost_until != 0 && wakeups == 1);
    annibale_cpufreq_touch();
    assert(wakeups == 2); /* touch handling is independent */
    run(1);
    assert(!perf_domain[1].now);

    /* The next regular tick restores eligibility as the battery cools. */
    batt_temp_c = BATT_WARM_RELEASE_C - 1;
    busy_now = 0;
    run(12);
    assert(!batt_thermal_state && !perf_domain[1].now);
    audio_burst(1, 1);
    cpufreq_thermal_w66 = 1;

    /* A SET that timed out leaves the accepted level unknown. A late
       frame must not wake the thread for an upshift until readback. */
    reset(1);
    annibale_cpufreq_init();
    set_inject_timeout = 1;
    busy_now = 1000;
    run(1);
    assert(!perf_domain[1].accepted_valid && scmi_channel_dirty);
    audio_burst(1, 0);
    shmem[1] = 1;
    level_key[1] = 0;
    busy_now = 0;
    run(1);
    assert(perf_domain[1].accepted_valid && perf_domain[1].now == 0);
    audio_burst(1, 1);

    /* A firmware refusal disables all future upshifts for this domain. */
    reset(1);
    annibale_cpufreq_init();
    deny_set = 1;
    busy_now = 1000;
    run(1);
    assert(perf_domain[1].refused && !sets);
    audio_burst(100, 0);

    /* Only the other domain can rise. When both are capped the next
       overrun cannot ask for more, even if the first level is low. */
    reset(1);
    topology.cpus[0].phys_id = 0;
    level_key[0] = 0;
    annibale_cpufreq_init();
    temp_now = CUT_TENTHS;
    run(1);
    assert(perf_domain[1].limit == 0 && perf_domain[0].limit != 0);
    audio_burst(1, 1);
    set_temperature(0, CUT_TENTHS);
    run(1);
    assert(!perf_domain[0].limit);
    audio_burst(1, 0);
    topology.cpus[0].phys_id = 0x10100;
}

static void test_rush_hold(void)
{
    /* P-PERF rush hold: no 4 ms sawtooth, no drop during active overrun, non-rush >= rush not poisoned, 95 C immediate. */
    reset(1);
    annibale_cpufreq_init();
    run(6);
    assert(now_mhz() == 1017);
    tick_step_ns = 4000000ULL;
    wi_rush_until = now_ns + 5000000ULL;
    run(1); assert(now_mhz() == 2438 && perf_domain[1].rushed);
    wi_rush_until = 0;
    run(4); assert(now_mhz() == 2438 && last_tick_ms <= 20);      /* held across 16 ms (< RUSH_HOLD_MS = 20 ms) */
    run(1); assert(now_mhz() == 1017 && !perf_domain[1].rushed); /* drops cleanly at 20 ms (<< 200 ms DOWN_MS) */
    run(1); assert(last_tick_ms == 50);                          /* returns to TICK_MS = 50 ms once rush drops */
    wi_rush_until = now_ns + 5000000ULL;
    run(1); assert(now_mhz() == 2438 && perf_domain[1].rushed);
    wi_rush_until = 0; wi_overrun_until = now_ns + 40000000ULL; perf_domain[1].boost = 4; overrun_levels = 1;
    run(6); assert(now_mhz() == 2438 && perf_domain[1].rushed);  /* !overrun_boost blocks rush drop to push=5 (2246) */
    wi_overrun_until = 0;
    run(1); assert(now_mhz() == 2246 && !perf_domain[1].rushed); /* drops once overrun clears (elapsed >= 20 ms) */
    wi_rush_until = now_ns + 20000000ULL; wi_overrun_until = now_ns + 40000000ULL; overrun_levels = 0;
    run(1); assert(now_mhz() > 2438 && !perf_domain[1].rushed);  /* overrun >= rush never poisons pd->rushed */
    temp_now = 950;
    run(1); assert(now_mhz() == 1017 && !perf_domain[1].rushed); /* 95 C thermal cut overrides immediately */
    temp_now = 400; wi_overrun_until = 0; overrun_levels = 0; tick_step_ns = 50000000ULL;
}
