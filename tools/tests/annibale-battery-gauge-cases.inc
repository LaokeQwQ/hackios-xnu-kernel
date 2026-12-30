/* Exercise optional readings separately from the charger policy cases. */
static void check_gauge_case(int which)
{
    if (which == 44) {
        /* A complete, genuinely zero word must replace an older positive value.
         * When BQ27Z561 SOH is valid (92%), NominalChargeCapacity reflects Design * SOH
         * while AppleRawMaxCapacity keeps raw FCC; Amperage is signed 64-bit (-200 mA). */
        readings[6] = 7100; readings[7] = 86; check_sample(2495, 25);
        assert(properties.at("DesignCapacity") == 7100 && properties.at("CycleCount") == 86);
        assert(properties.at("AppleRawMaxCapacity") == 6000 && properties.at("NominalChargeCapacity") == 6532);
        assert(properties.at("MaximumCapacityPercent") == 92);
        assert(properties64.at("Amperage") == -200 && properties64.at("InstantAmperage") == -200);
        assert(properties.at("AppleRawBatteryVoltage") == 3900 && properties.at("PermanentFailureStatus") == 0);
        assert(string_properties.at("Serial") == "ANNIBALE0001");
        assert(dict_properties.at("BatteryData").numbers.at("DesignCapacity") == 7100);
        assert(dict_properties.at("BatteryData").arrays.at("Qmax").size() == 1 &&
               dict_properties.at("BatteryData").arrays.at("Qmax")[0] == 6532);
        assert(properties.at("AppleRawCurrentCapacity") == 3600 && battery_cycles == 86);
        readings[7] = 0; readings[4] = 0; readings[0] = 0; check_sample(2495, 25);
        assert(properties.at("CycleCount") == 0 && battery_cycles == 0);
        assert(dict_properties.at("BatteryData").numbers.at("CycleCount") == 0);
        assert(properties.at("AppleRawCurrentCapacity") == 0 && battery_charge_uah == 0);
        assert(properties.at("MaxCapacity") == 100 && properties.at("CurrentCapacity") == published.percent_hundredths / 100u);
        assert(battery_full_uah == 6000000 && battery_design_uah == 7100000);
        qbg_ok = true; completed = 4; check_sample(2495, 25);
        assert(battery_cycles == 0 && properties.at("CycleCount") == 0);
    } else if (which == 45) {
        /* Partial reads neither invent a cycle nor overwrite the last measured raw values. */
        assert(battery_cycles == -1 && battery_full_uah == 0 && battery_design_uah == 0);
        qbg_ok = true; completed = 4; check_sample(2495, 25);
        assert(battery_cycles == -1 && battery_full_uah == 0 && battery_design_uah == 0);
        assert(!properties.count("CycleCount") && !properties.count("AppleRawCurrentCapacity"));
        assert(!properties.count("DesignCapacity") && !properties.count("NominalChargeCapacity"));
        completed = 5; readings[4] = 0; check_sample(2495, 25);
        assert(properties.count("AppleRawCurrentCapacity") && properties.at("AppleRawCurrentCapacity") == 0);
        assert(!properties.count("AppleRawMaxCapacity") && !properties.count("CycleCount"));
        completed = 8; readings[4] = 4200; readings[7] = 91; check_sample(2495, 25);
        completed = 4; check_sample(2495, 25);
        assert(properties.at("AppleRawCurrentCapacity") == 4200 && properties.at("CycleCount") == 91);
        assert(battery_charge_uah == 4200000);
        assert(battery_cycles == 91 && dict_properties.at("BatteryData").numbers.at("CycleCount") == 91);
    } else if (which == 46) {
        /* The gauge SOH is not either capacity, the UI percentage or an inferred ratio. */
        assert(battery_soh_percent == -1);
        soh_word = 0; readings[6] = 7100;
        check_charger(0, 2, 62, false);
        assert(soh_reads == 1 && battery_soh_percent == 0);
        assert(properties.at("DesignCapacity") == 7100 && properties.at("AppleRawMaxCapacity") == 6000);
        assert(properties.at("CurrentCapacity") == 62 && properties.at("MaxCapacity") == 100);
        soh_word = 100;
        fake_now += 3599 * NSEC_PER_SEC; check_charger(0, 2, 62, false);
        assert(soh_reads == 1 && battery_soh_percent == 0);
        fake_now += NSEC_PER_SEC; check_charger(0, 2, 62, false);
        assert(soh_reads == 2 && battery_soh_percent == 100);
    } else if (which == 47) {
        /* An optional NACK or bad word cannot discard a complete primary reading. */
        soh_ack = false; soh_word = 0; check_charger(0, 2, 62, false);
        assert(soh_reads == 1 && battery_soh_percent == -1);
        soh_ack = true; soh_word = 101;
        fake_now += 60 * NSEC_PER_SEC; check_charger(0, 2, 62, false);
        assert(soh_reads == 2 && battery_soh_percent == -1);
        soh_word = 0x0101;  /* the high byte is part of the word */
        fake_now += 120 * NSEC_PER_SEC; check_charger(0, 2, 62, false);
        assert(soh_reads == 3 && battery_soh_percent == -1);
        soh_word = 87;
        fake_now += 240 * NSEC_PER_SEC; check_charger(0, 2, 62, false);
        assert(soh_reads == 4 && battery_soh_percent == 87);
    } else if (which == 48) {
        /* Use the normal one-retry rule. A failed refresh invalidates the previous SOH. */
        soh_glitches = 1; check_sample(2495, 25);
        assert(soh_reads == 2 && gauge_ffff == 1 && battery_soh_percent == 92);
        soh_glitches = 2;
        fake_now += 3600 * NSEC_PER_SEC; check_sample(2495, 25);
        assert(soh_reads == 4 && gauge_ffff == 2 && battery_soh_percent == -1);
        fake_now += 60 * NSEC_PER_SEC; check_sample(2495, 25);
        assert(soh_reads == 5 && battery_soh_percent == 92);
    } else if (which == 49) {
        qbg_ok = true; completed = 7; check_sample(2495, 25);
        assert(soh_reads == 0 && battery_soh_percent == -1);
        completed = 8; readings[3] = 0; check_failure();
        assert(soh_reads == 0 && battery_soh_percent == -1);
        readings[3] = 2981; check_sample(2495, 25);
        assert(soh_reads == 1 && battery_soh_percent == 92);
        fake_now += 3600 * NSEC_PER_SEC; completed = 4; check_sample(2495, 25);
        assert(soh_reads == 1 && battery_soh_percent == -1);
        completed = 8; check_sample(2495, 25);
        assert(soh_reads == 2 && battery_soh_percent == 92);
    } else if (which == 50) {
        /* No retry before each deadline; saturate and reset after recovery. */
        soh_ack = false;
        check_sample(2495, 25);
        for (unsigned delay : {60u, 120u, 240u, 480u, 960u, 1920u, 3600u, 3600u}) {
            unsigned before = soh_reads;
            fake_now += (delay - 1) * NSEC_PER_SEC; check_sample(2495, 25);
            assert(soh_reads == before && battery_soh_percent == -1);
            fake_now += NSEC_PER_SEC; check_sample(2495, 25);
            assert(soh_reads == before + 1 && battery_soh_percent == -1);
        }
        soh_ack = true; fake_now += 3600 * NSEC_PER_SEC; check_sample(2495, 25);
        assert(battery_soh_percent == 92);
        soh_ack = false; fake_now += 3600 * NSEC_PER_SEC; check_sample(2495, 25);
        assert(battery_soh_percent == -1);
        soh_ack = true; fake_now += 60 * NSEC_PER_SEC; check_sample(2495, 25);
        assert(battery_soh_percent == 92);
#ifdef SPLIT_CHARGER_STAGE1
    } else if (which == 51) {
        /* IBUS is a load measurement, not an adapter rating. */
        fake_now = 1000; usb_link(false);
        replies = {{0x20002, 5050000}, {0x20004, 1200000}, {0x2001, 3}};
        gauge(60, 300, 3600, 6000); check_sample(2495, 25);
        assert(published.external && !dict_properties.at("AdapterDetails").numbers.count("Watts"));
        annibale_power_hud hud = {};
        assert(annibale_battery_power_hud(&hud, sizeof(hud)));
        assert((hud.flags & POWER_HUD_FLAG_IBUS_VALID) && hud.ibus_ma == 1200 && hud.vbus_mv == 5050);
        fake_now += NSEC_PER_SEC;
        replies = {{0x20002, 5050000}, {0x20004, 200000}, {0x2001, 3}, {0x2000c, 11}, {0x21011, 3000}};
        check_sample(2495, 25);
        assert(annibale_battery_power_hud(&hud, sizeof(hud)) && hud.ibus_ma == 200);
        assert(dict_properties.at("AdapterDetails").numbers.at("Current") == 3000);
        assert(dict_properties.at("AdapterDetails").numbers.at("Watts") == 15);
    } else if (which == 52) {
        /* A transient cached charger answer can age out before a new supply arrives. */
        fake_now = 1000; usb_link(false);
        replies = {{0x20002, 5050000}, {0x20004, 1200000}, {0x2001, 3}, {0x2000c, 11}, {0x21011, 3000}};
        check_sample(2495, 25);
        assert(dict_properties.at("AdapterDetails").numbers.at("Watts") == 15);
        fake_now += MCA_RECENT_NS + 1;
        replies = {{0x20002, 5060000}, {0x2001, 3}};
        check_sample(2495, 25);
        annibale_power_hud hud = {};
        assert(annibale_battery_power_hud(&hud, sizeof(hud)));
        assert(!(hud.flags & POWER_HUD_FLAG_IBUS_VALID) && hud.ibus_ma == -1);
        assert(!dict_properties.at("AdapterDetails").numbers.count("Watts"));
        assert(!dict_properties.at("AdapterDetails").numbers.count("Current"));
#else /* --revision: pre-contract adapters reported live values instead. */
    } else if (which == 51) {
        /* Only this sample's VBUS/IBUS answers may populate adapter measurements. */
        fake_now = 1000; replies = {{0x20002, 5050000}};
        gauge(98, -5, 6300, 6397); check_charger(1, 4, 100, true);
        assert(!dict_properties["AdapterDetails"].numbers.count("Watts"));
        assert(!dict_properties["AdapterDetails"].numbers.count("Current"));
        assert(dict_properties["AdapterDetails"].numbers["AdapterVoltage"] == 5050);
        fake_now += NSEC_PER_SEC; replies = {{0x20004, 1200000}};
        gauge(98, -5, 6300, 6397); check_charger(1, 4, 100, true);
        assert(!dict_properties["AdapterDetails"].numbers.count("Watts"));
        assert(!dict_properties["AdapterDetails"].numbers.count("AdapterVoltage"));
        assert(dict_properties["AdapterDetails"].numbers["Current"] == 1200);
        fake_now += NSEC_PER_SEC; replies = {{0x20002, 5050000}, {0x20004, 1200000}};
        gauge(98, -5, 6300, 6397); check_charger(1, 4, 100, true);
        assert(dict_properties["AdapterDetails"].numbers["Watts"] == 6);
        assert(dict_properties["AdapterDetails"].numbers["AdapterVoltage"] == 5050);
        assert(dict_properties["AdapterDetails"].numbers["Current"] == 1200);
    } else if (which == 52) {
        /* Cached and late answers keep external-connected state, but never become this sample's adapter data. */
        fake_now = 1000; replies = {{0x20002, 5050000}, {0x20004, 1200000}};
        gauge(98, -5, 6300, 6397); check_charger(1, 4, 100, true);
        assert(dict_properties["AdapterDetails"].numbers["Watts"] == 6);
        fake_now += NSEC_PER_SEC; replies.clear();
        gauge(98, -5, 6300, 6397); check_charger(1, 4, 100, true);
        assert(!dict_properties["AdapterDetails"].numbers.count("Watts"));
        assert(!dict_properties["AdapterDetails"].numbers.count("AdapterVoltage"));
        assert(!dict_properties["AdapterDetails"].numbers.count("Current"));
        answer(1, 0x20002, 0, 5050000); answer(1, 0x20004, 0, 1200000); /* late to the previous sample */
        fake_now += 1; gauge(98, -5, 6300, 6397); check_charger(1, 4, 100, true);
        assert(!dict_properties["AdapterDetails"].numbers.count("Watts"));
        assert(!dict_properties["AdapterDetails"].numbers.count("AdapterVoltage"));
        assert(!dict_properties["AdapterDetails"].numbers.count("Current"));
        fake_now += MCA_RECENT_NS + 1; gauge(98, -5, 6300, 6397); check_charger(0, 2, 100, false);
        assert(dict_properties["AdapterDetails"].numbers["FamilyCode"] == 0);
#endif
    } else if (which == 53) {
        /* A partial BQ sample can publish a valid temperature but cannot extend
           a measured discharge window through a partial gauge sample. */
        check_sample(2495, 25);
        qbg_ok = true; completed = 4; check_sample(2495, 25);
        completed = 8; check_sample(2495, 25);
        assert(usage_complete == 2 && usage_gaps == 1);
    } else if (which == 54) {
        /* Optional BQ word failures cannot alternate the primary source between gauges. */
        qbg_ok = true;
        for (completed = 4; completed <= 7; completed++) {
            for (unsigned alternate : {0u, 100u}) {
                qbg_soc = alternate; check_sample(2495, 25);
                assert(properties.at("CurrentCapacity") == 62 && battery_soc_percent == 62);
                assert(published.voltage_uv == 3900000 && published.current_ua == -200000);
                assert(battery_voltage_mv == 3900 && battery_current_ma == -200);
                assert(flags.at("BatteryInstalled") && battery_present);
            }
        }
        assert(!soh_reads && !usage_complete && usage_gaps == 8);
        completed = 4; readings[0] = 101; check_failure();
        readings[0] = 60; readings[1] = 2000; check_failure();
        readings[1] = 3900; qbg_soc = 101; check_failure();
        assert(battery_soc_percent == 62);
    } else if (which == 55) {
        /* A torn RM/FCC pair used to publish 0% then 100% on a 60% battery. */
        gauge(60, -200, 0, 6000); check_failure();
        gauge(60, -200, 3600, 1); check_failure();
        gauge(0, -200, 3600, 6000); check_failure();
        assert(!soh_reads && !battery_present && battery_soc_percent == -1);
        assert(!flags.count("BatteryInstalled") && !properties.count("CurrentCapacity"));
        gauge(60, -200, 3600, 6000); check_sample(2495, 25);
        assert(soh_reads == 1 && battery_soc_percent == 62 && properties.at("CurrentCapacity") == 62);
        gauge(60, -200, 6000, 6000); check_failure();
        assert(properties.at("CurrentCapacity") == 62 && battery_charge_uah == 3600000);
        assert(usage_complete == 1);
    } else if (which == 56) {
        /* Genuine endpoints and adjacent rounding cases, including a first real zero. */
        gauge(0, -200, 0, 6000); check_sample(2495, 25);
        assert(flags.at("BatteryInstalled") && battery_present && battery_soc_percent == 0);
        assert(properties.at("CurrentCapacity") == 0 && properties.at("MaxCapacity") == 100);
        assert(properties.at("AppleRawCurrentCapacity") == 0 && battery_charge_uah == 0);
        gauge(0, -200, 1, 6000); check_sample(2495, 25);
        assert(properties.at("CurrentCapacity") == 1);
        gauge(96, 0, 5820, 6000); check_sample(2495, 25);
        assert(properties.at("CurrentCapacity") == 100);
        gauge(100, 0, 6000, 6000); check_sample(2495, 25);
        assert(battery_soc_percent == 100 && properties.at("AppleRawCurrentCapacity") == 6000);
    } else if (which == 57) {
#ifdef SAMPLE_BOOT_RETRIES
        unsigned retries = SAMPLE_BOOT_RETRIES;
        for (int i = 0; i < 3; i++) assert(sample_interval(false, false, &retries) == 1000);
        assert(!retries && sample_interval(false, true, &retries) == 5000);
        retries = SAMPLE_BOOT_RETRIES;
        assert(sample_interval(true, false, &retries) == 5000 && !retries);
        assert(sample_interval(false, false, &retries) == 5000);
        assert(sample_interval(true, true, &retries) == 1000);
#else
        assert(false && "missing bounded startup retry");
#endif
    } else if (which == 58) {
        annibale_battery_state b = {}; b.size = sizeof(b); b.present = 1;
        b.percent_hundredths = -1; annibale_battery_report(&b);
        assert(!reports && !battery_present && battery_soc_percent == -1);
        check_sample(2495, 25);
        b.percent_hundredths = 10001; annibale_battery_report(&b);
        assert(reports == 1 && battery_soc_percent == 62 && properties.at("CurrentCapacity") == 62);
    } else if (which == 59) {
#ifdef HAS_CHLS_STAGE4
        /* Whichever gauge reports a higher voltage still protects the pack.
           Keep CHLS conservative when the raw RM/FCC pair is unavailable. */
        qbg_ok = true; completed = 4; qbg_mv = 4560;
        check_sample(2495, 25);
        assert(!last_limits.enable && battery_voltage_mv == 3900);
        qbg_mv = 3900; readings[1] = 4560;
        check_sample(2495, 25);
        assert(!last_limits.enable && battery_voltage_mv == 4560);
        readings[1] = 3900; check_sample(2495, 25);
        assert(last_limits.enable);
        fake_chls = {80u, ANNIBALE_SMC_CHLS_FLAG_NO_CHARGE_TO_FULL, 1u, 0u, 1u};
        qbg_soc = 100; check_sample(2495, 25);
        assert(!last_limits.enable && battery_soc_percent == 62);
        qbg_soc = 0; readings[0] = 85; check_sample(2495, 25);
        assert(!last_limits.enable && battery_soc_percent == 88);
        readings[0] = 60; check_sample(2495, 25);
        assert(last_limits.enable && battery_soc_percent == 62);
#endif
    } else if (which == 60) {
        /* No torn empty/full pair or impossibly small FCC may reach the UI. */
        soh_ack = false; /* verify FCC/Design fallback when SOH is unavailable */
        gauge(0, -200, 6000, 0); check_failure();
        gauge(100, -200, 1, 6000); check_failure();
        gauge(100, -200, 3600, 1); check_failure();
        assert(!battery_present && !properties.count("MaximumCapacityPercent"));
        gauge(100, -200, 6000, 6000); check_sample(2495, 25);
        assert(battery_soc_percent == 100 && properties.at("MaximumCapacityPercent") == 100);
        gauge(100, -200, 1, 1); check_failure();
        assert(properties.at("AppleRawMaxCapacity") == 6000);
        assert(properties.at("MaximumCapacityPercent") == 100); // not clamped to fake 1%
        qbg_ok = true; qbg_soc = 0; completed = 4; check_failure();
        readings[0] = 0; qbg_soc = 100; check_failure();
        assert(battery_soc_percent == 100);
#ifdef HAS_W62
    } else if (which == 61) {
        /* Full sampling path: neither a table-only SDP current nor an unconfirmed
           PD contract grants a high-power budget, even under continuous GPU load. */
        for (int type : {XM_SDP, XM_PD}) {
            replies = {{MCA_PROP_VBUS_UV, 5000000}, {MCA_PROP_CHG_STATUS, CHGR_FULLON},
                       {MCA_PROP_USB_REAL_TYPE, type}};
            for (int i = 0; i < 4; i++) {
                fake_now += NSEC_PER_SEC;
                gpu_busy_us += 550000;
                check_sample(2495, 25);
                assert(last_limits.enable && flags.at("IsCharging") && !flags.at("BypassCharging"));
            }
            assert(w62_last_gpu_pct == 55 && w62_policy.bypass_reason == ANN_CHG_BYPASS_RSN_LOW_PWR);
        }
        /* A confirmed higher-power contract may stop charging, but an old
           PDO must not count as today's confirmation if this poll missed it. */
        replies = {{MCA_PROP_VBUS_UV, 9000000}, {MCA_PROP_CHG_STATUS, CHGR_DISABLE},
                   {MCA_PROP_USB_REAL_TYPE, XM_PD}, {MCA_PROP_PDOS, 90002000}};
        stop_reply = StopReply::Applied;
        for (int i = 0; i < 3; i++) {
            fake_now += NSEC_PER_SEC; gpu_busy_us += 550000;
            check_sample(2495, 25);
        }
        assert(!last_limits.enable && flags.at("BypassCharging"));
        replies.pop_back();
        fake_now += NSEC_PER_SEC; gpu_busy_us += 550000;
        check_sample(2495, 25);
        assert(!flags.at("BypassCharging"));
    } else if (which == 62) {
        /* Requested, refused, reconnect, confirmed, then unplug during a partial read. */
        w62_chg_bypass = ANN_CHG_BYPASS_MODE_MANUAL;
        replies = {{MCA_PROP_VBUS_UV, 5000000}, {MCA_PROP_CHG_STATUS, CHGR_FULLON},
                   {MCA_PROP_USB_REAL_TYPE, XM_DCP}};
        check_sample(2495, 25);
        fake_now += NSEC_PER_SEC;
        stop_reply = StopReply::Refused; check_sample(2495, 25);
        assert(!last_limits.enable && w62_policy.bypass_active && flags.at("IsCharging"));
        assert(!flags.at("BypassCharging") && !dict_properties.at("ChargerData").numbers.at("BypassCharging"));
        fake_now += NSEC_PER_SEC;
        replies[1].second = CHGR_DISABLE;
        stop_reply = StopReply::Reconnect; check_sample(2495, 25);
        assert(!flags.at("BypassCharging"));
        fake_now += NSEC_PER_SEC;
        stop_reply = StopReply::Applied; check_sample(2495, 25);
        assert(flags.at("BypassCharging") && dict_properties.at("ChargerData").numbers.at("BypassCharging"));
        assert(!flags.at("IsCharging"));
        fake_now += NSEC_PER_SEC;
        qbg_ok = true; completed = 4;
        replies[0].second = 0; replies[2].second = XM_UNKNOWN;
        check_sample(2495, 25);
        assert(!published.external && !flags.at("BypassCharging"));
        assert(!dict_properties.at("ChargerData").numbers.at("BypassCharging"));
        assert(dict_properties.at("BatteryData").numbers.at("CycleCount") == 10);
    } else if (which == 63) {
        /* A write before the waiter sleeps must still interrupt the original deadline. */
        sysctl_req req = {80, {}};
        assert(w62_chg_limit_soc_sysctl(nullptr, nullptr, 0, &req) == 0);
        assert(pmic_glink_state.policy_changed && wakeups == 1);
        const uint64_t before = fake_now;
        assert(battery_wait(SAMPLE_MS));
        assert(!pmic_glink_state.policy_changed && fake_now - before == SAMPLE_GAP_MS * NSEC_PER_MSEC);
        assert(!battery_wait(SAMPLE_MS));
        assert(w62_chg_ctrl_stats_sysctl(nullptr, nullptr, 0, &req) == 0);
        assert(req.out.find("active=0 requested=0") != std::string::npos);
    } else if (which == 64) {
        charger_contract c = {true, CHG_CONTRACT_PDO_FIXED, 9000, 2000};
        for (int i = 0; i < 4; i++) {
            charge_limits l = {true, 1500, 2000, 4480, 374};
            fake_now += NSEC_PER_SEC; gpu_busy_us += 550000;
            bool stop = w62_evaluate_step(2500, 65, true, &c, &l);
            assert(stop == (i >= 2) && l.enable == !stop);
            assert(l.icl_ma == 1500 && l.ichg_ma == 2000 && l.fv_mv == 4480);
        }
        charge_limits low = {true, 500, 500, 4480, 374};
        assert(!w62_evaluate_step(2500, 65, true, &c, &low) && low.enable);
        w62_chg_bypass = ANN_CHG_BYPASS_MODE_MANUAL;
        charge_limits isolated = {false, 500, 500, 4480, 374};
        isolated.input_suspend = true;
        assert(!w62_evaluate_step(2500, 65, true, &c, &isolated));
        assert(!isolated.enable && isolated.input_suspend);
#endif
    } else {
        assert(false);
    }
}
