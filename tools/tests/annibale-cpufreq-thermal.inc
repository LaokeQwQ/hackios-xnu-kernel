/* Full governor ticks against the host SCMI model. Domain 0 uses the
 * eight-level reproducer; domain 1 keeps the normal sixteen-level table. */
static void test_w66_rush(int temperature)
{
    const uint32_t khz[] = { 1000000, 1400000, 1900000, 2200000, 2500000, 2800000, 3000000, 3200000 };
    reset(3);
    topology.cpus[0].phys_id = 0;
    now_ns = 60 * NSEC_PER_SEC;
    level_key[0] = 7;
    park_enabled = 0;
    annibale_cpufreq_init();
    __typeof__(perf_domain[0]) *pd = &perf_domain[0];
    memcpy(pd->khz, khz, sizeof(khz));
    pd->count = sizeof(khz) / sizeof(khz[0]);
    pd->ceiling = pd->limit = 7;
    pd->boost = 6;

    tick_step_ns = RUSH_TICK_MS * NSEC_PER_MSEC;
    batt_temp_c = temperature;
    wi_rush_until = now_ns + 5 * NSEC_PER_SEC;
    run(1);
    assert(w66_therm_tier == 0 && pd->cap == (temperature == 40 ? 7u : 6u));
    run(124); /* 496 ms: neither extra wakes nor a second domain confirm the tier. */
    assert(w66_therm_tier == 0);
    run(1);
    assert(w66_therm_tier == (temperature == 40 ? 1u : 3u));
    assert(pd->cap == 6 && level_key[0] == 6 && (pd->cap_mask & CAP_SRC_BATT_WARM));
    assert(perf_domain[1].cap == (temperature == 40 ? 14u : 6u));
    run(3); /* 12 ms used to drive the 43 C cap straight down to 3. */
    assert(pd->cap == 6 && level_key[0] == 6 && w66_slew_steps == 2);
    run(122);
    assert(pd->cap == 5 && level_key[0] == 5);
    run(125);
    assert(pd->cap == 4 && level_key[0] == 4);
    run(125);
    uint32_t limit = temperature == 40 ? 4u : 3u;
    assert(pd->cap == limit && level_key[0] == limit);
    assert(perf_domain[1].cap == (temperature == 40 ? 11u : 6u));
    assert(w66_slew_steps == (temperature == 40 ? 7u : 8u));

    /* Missing samples cannot clear a previously active limit. Long gaps
     * advance at most one recovery step, even after reaching tier zero. */
    batt_temp_c = -273;
    run(126);
    assert(pd->cap == limit);
    batt_temp_c = 25;
    now_ns += 3 * NSEC_PER_SEC;
    run(1);
    assert(w66_therm_tier == 0 && pd->cap == limit + 1);
    run(3);
    assert(pd->cap == limit + 1);

    /* The hot latch and TSENS cut both preempt the smoother on this tick. */
    batt_temp_c = BATT_HOT_C;
    run(1);
    assert(!pd->cap && !level_key[0] && !level_key[1] && (pd->cap_mask & CAP_SRC_BATT_HOT));
    batt_temp_c = BATT_HOT_RELEASE_C;
    run(1);
    assert(!pd->cap && !level_key[0]);
    set_temperature(0, CUT_TENTHS);
    batt_temp_c = 25;
    run(1);
    assert(!pd->cap && !level_key[0] && (pd->cap_mask & CAP_SRC_THERMAL_CUT));
    topology.cpus[0].phys_id = 0x10100;
}

static void test_w66_timebase(void)
{
    reset(3);
    cap_given = 1;
    cap_mhz = 2000;
    annibale_cpufreq_init();
    cap_given = 0;
    batt_temp_c = 40;
    /* Deliberately non-nanosecond absolute ticks, including a valid tick 0. */
    ns_per_tick = 10;
    const uint64_t half = 500 * NSEC_PER_MSEC / ns_per_tick;
    uint64_t boot_end = ANN_THERM_W66_BOOT_WINDOW_S * NSEC_PER_SEC / ns_per_tick;
    batt_thermal_update(0);
    batt_thermal_update(boot_end - half);
    batt_thermal_update(boot_end);
    assert(w66_therm_tier == 0 && w66_therm_st.up_streak == 1);
    batt_thermal_update(boot_end + half - 1);
    assert(w66_therm_tier == 0);
    batt_thermal_update(boot_end + half);
    assert(w66_therm_tier == 1 && batt_thermal_cap(1) == 4); /* user's ceiling */
    batt_temp_c = 25;
    batt_thermal_update(0);  /* clock moved backwards; keep the last decision */
    batt_thermal_update(half - 1);
    assert(w66_therm_tier == 1);
    batt_thermal_update(half);
    assert(w66_therm_tier == 0);
    ns_per_tick = 1;
    cpufreq_thermal_w66 = 0;
    batt_temp_c = BATT_HOT_C;
    run(1);
    assert(!perf_domain[1].cap && !w66_therm_tier);
    cpufreq_thermal_w66 = 1;
}

static void test_ddr_requests(void)
{
    reset(1);
    annibale_cpufreq_init();
    uint32_t configured = ddr_mhz;
    assert(configured > W73_DDR_THERMAL_MHZ);
    annibale_cpufreq_touch();
    run(8); /* Through the post-touch DOWN_MS hold. */
    assert(ddr_asked_mhz == configured);
    annibale_cpufreq_touch();
    run(10);
    assert(!ddr_asked_mhz);
    tick_step_ns = RUSH_TICK_MS * NSEC_PER_MSEC;
    annibale_perfctl_work_interval(6, WORK_INTERVAL_TYPE_CA_CLIENT, now_ns, 0, now_ns + wi_max_boost_abs);
    run(4);
    assert(!ddr_asked_mhz); /* A single frame is not a run. */
    annibale_perfctl_work_interval(6, WORK_INTERVAL_TYPE_CA_CLIENT, now_ns, 0, now_ns + wi_max_boost_abs);
    run(1);
    assert(ddr_asked_mhz == configured);
    /* No pacing signal still leaves the pre-existing thermal limit intact. */
    batt_temp_c = 43;
    run(1);
    assert(ddr_asked_mhz == W73_DDR_THERMAL_MHZ && w73_ddr_saves == 1);
    batt_temp_c = -273;
    run(1);
    assert(ddr_asked_mhz == W73_DDR_THERMAL_MHZ);
    ddr_mhz = 2092;
    run(1);
    assert(ddr_asked_mhz == ddr_mhz);
    ddr_mhz = 0;
    run(1);
    assert(!ddr_asked_mhz);
    ddr_mhz = configured;
    batt_temp_c = 25;
    run(1);
    assert(ddr_asked_mhz == configured);
    reset(2); /* Observation only. */
    annibale_cpufreq_init();
    annibale_cpufreq_touch();
    run(1);
    assert(!ddr_asked_mhz);
}

static void test_battery_governor(void)
{
    test_w66_rush(40);
    test_w66_rush(43);
    test_w66_timebase();
    test_ddr_requests();
}
