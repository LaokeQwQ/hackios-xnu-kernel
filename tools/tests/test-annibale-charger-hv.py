#!/usr/bin/env python3
"""End-to-end sample() host test for Stage 3A opt-in fixed 9 V PD (chg_hv=0 default vs chg_hv=1)."""
import importlib.util
from pathlib import Path
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
SPEC = importlib.util.spec_from_file_location("batt_temp", HERE / "test-battery-temperature.py")
MOD = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MOD)

HV_MAIN = r'''
int main(void) {
    auto set_all = [](int32_t usb, int32_t conn2, int32_t quiet, int32_t chg0, int32_t pmih) {
        fake_adc5[ANN_ADC5_USB_THERM] = {ANN_ADC5_OK, usb, 0x4123u, true};
        fake_adc5[ANN_ADC5_CONN_THERM2] = {ANN_ADC5_OK, conn2, 0x2234u, true};
        fake_adc5[ANN_ADC5_QUIET_THERM] = {ANN_ADC5_OK, quiet, 0x4300u, true};
        fake_adc5[ANN_ADC5_CHARGER_THERM0] = {ANN_ADC5_OK, chg0, 0x2400u, true};
        fake_adc5[ANN_ADC5_CHG_TEMP] = {ANN_ADC5_OK, pmih, 0x3500u, true};
    };
    annibale_pmic_glink_set_tx(record_tx);
    sent_log.clear();
    fake_now = 1000ULL * NSEC_PER_MSEC;
    usb_link(false);
    const std::vector<std::pair<uint32_t, int32_t>> pd_5v_with_9v_pdo = {
        {0x20002, 5050000}, {0x2001, 3}, {0x2000c, 10}, {0x21011, 90002000},
    };
    const std::vector<std::pair<uint32_t, int32_t>> pd_9v_active = {
        {0x20002, 9020000}, {0x2001, 3}, {0x2000c, 10}, {0x21011, 90002000},
    };
    replies = pd_5v_with_9v_pdo;
    gauge(55, 1200, 3300, 6000);

    /* 1. Default chg_hv=0: ADC5 antiburn ready, 5 V PD ICL lifts to 2500 mA, ZERO 0x21018 writes. */
    chg_hv_enabled = false;
    set_all(30000, 29500, 31000, 32000, 34000);
    check_charger(1, 1, 57, false);
    fake_now += NSEC_PER_SEC;
    set_all(30500, 30000, 31000, 32000, 34000);
    check_charger(1, 1, 57, false, CHARGE_PD_5V_ICL_MA, 3000);
    assert(pmic_glink_state.diag_ab_hv_allowed && sent_log.empty());

    /* 2. Opt-in chg_hv=1: applied 2500 mA clamps target ICL to 1600 mA first and holds off 9 V request. */
    chg_hv_enabled = true;
    pmic_glink_state.applied_set = true;
    pmic_glink_state.applied_gen = pmic_glink_state.glink_gen;
    pmic_glink_state.applied = {true, 2500, 3000, 4480, 374, false};
    fake_now += NSEC_PER_SEC;
    set_all(30500, 30000, 31000, 32000, 34000);
    check_charger(1, 1, 57, false, 1600, 3000);
    assert(sent_log.empty() && battery_soon && pmic_glink_state.hv.last_reason == CHARGER_HV_REASON_WAIT_ICL);

    /* 3. Once Buck ICL=1600 is confirmed applied: sample() requests 9000 mV over 0x21018. */
    pmic_glink_state.applied.icl_ma = 1600;
    fake_now += NSEC_PER_SEC;
    set_all(30500, 30000, 31000, 32000, 34000);
    check_charger(1, 1, 57, false, 1600, 3000);
    assert(sent_log.size() == 1 && sent_log[0].property == MCA_PROP_FIXED_PD_VOLT && sent_log[0].value == 9000u);
    assert(pmic_glink_state.hv.requested_mv == 9000u && battery_soon);

    /* 4. VBUS rises to 9020 mV: confirmed 9 V contract published to AdapterDetails, ICL stays 1600 mA. */
    replies = pd_9v_active;
    fake_now += NSEC_PER_SEC;
    set_all(31000, 30500, 31500, 32500, 34500);
    check_charger(1, 1, 57, false, 1600, 3000);
    assert(pmic_glink_state.hv.confirmed_mv == 9000u);
    assert(dict_properties["AdapterDetails"].numbers["AdapterVoltage"] == 9000u);
    assert(dict_properties["AdapterDetails"].numbers["Current"] == 2000u);

    /* 5. Antiburn overheat (>= 65 C) triggers immediate 5000 mV fallback on 0x21018. */
    fake_now += NSEC_PER_SEC;
    set_all(66000, 32000, 32000, 33000, 35000);
    check_charger(1, 1, 57, false, 1600, 3000);
    assert(sent_log.size() == 2 && sent_log[1].property == MCA_PROP_FIXED_PD_VOLT && sent_log[1].value == 5000u);
    assert(pmic_glink_state.hv.requested_mv == 5000u && pmic_glink_state.hv.confirmed_mv == 0u && battery_soon);

    /* 6. Gauge failure while at 9 V immediately falls back to 5000 mV via sample_note_invalid(). */
    pmic_glink_state.hv.requested_mv = 9000u;
    pmic_glink_state.hv.confirmed_mv = 9000u;
    completed = 2;
    qbg_ok = false;
    reads = restores = 0;
    assert(!sample());
    assert(sent_log.size() == 3 && sent_log[2].property == MCA_PROP_FIXED_PD_VOLT && sent_log[2].value == 5000u);
    assert(pmic_glink_state.hv.requested_mv == 5000u && pmic_glink_state.hv.confirmed_mv == 0u);

    printf("PASS: Stage 3A opt-in fixed 9 V sample() end-to-end suite passed\n");
    return 0;
}
'''

with tempfile.TemporaryDirectory(prefix="annibale-charger-hv-") as directory:
    path = Path(directory)
    base = MOD.build(None, path)
    main_idx = base.index("\nint main(")
    cpp = path / "hv_check.cpp"
    exe = path / "hv_check"
    cpp.write_text(base[:main_idx] + "\n" + HV_MAIN)
    subprocess.run([
        "c++", "-std=c++20", "-Wall", "-Wextra", "-Werror", "-Wno-missing-field-initializers",
        "-Wno-unused-function", "-fsanitize=address,undefined", "-I", str(path), str(cpp),
        "-framework", "CoreFoundation", "-framework", "IOKit", "-o", str(exe),
    ], check=True)
    subprocess.run([str(exe)], check=True)
