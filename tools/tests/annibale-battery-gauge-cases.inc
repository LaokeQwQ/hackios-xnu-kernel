/* Exercise optional readings separately from the charger policy cases. */
static void check_gauge_case(int which)
{
    if (which == 44) {
        /* A complete, genuinely zero word must replace an older positive value. */
        readings[6] = 7100; readings[7] = 86; check_sample(2495, 25);
        assert(properties.at("DesignCapacity") == 7100 && properties.at("CycleCount") == 86);
        assert(properties.at("AppleRawMaxCapacity") == 6000 && properties.at("NominalChargeCapacity") == 6000);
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
        /* QBG fallback can publish a valid temperature but cannot extend
           a measured discharge window through a partial gauge sample. */
        check_sample(2495, 25);
        qbg_ok = true; completed = 4; check_sample(2495, 25);
        completed = 8; check_sample(2495, 25);
        assert(usage_complete == 2 && usage_gaps == 1);
    } else {
        assert(false);
    }
}
