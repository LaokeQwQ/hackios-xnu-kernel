#!/usr/bin/env python3
"""Check outdoor brightness with the actual backlight caps and a mock DCS sink."""
from pathlib import Path
import subprocess
import tempfile

import test_challenger_m6_backlight as backlight


CHECK = r"""
#include <cassert>

int main() {
    reset();
    gFBHbm = 1;
    fb_w65_outdoor snapshot = {};
    assert(annibale_backlight_outdoor(1, 50000000, &snapshot) == 0);
    assert(!snapshot.policy.active && bl.last_v <= kBLValueMax); // no temperature yet
    bl_thermal_tick(nullptr, nullptr);
    assert(bl.last_v == kBLValueHBMMax && dcs_values.back() == bl.last_v);

    // A user ceiling and a thermal ceiling must each win over an active boost.
    bl.user_cap_mn = 150000;
    assert(annibale_backlight_outdoor(-1, 50000001, nullptr) == 0);
    assert(bl.last_millinits == 150000 && dcs_values.back() == panel_value(150000));
    bl.user_cap_mn = 0;
    annibale_backlight_thermal_test_set(40);
    assert(bl.last_millinits == 400000 && dcs_values.back() == panel_value(400000));
    annibale_backlight_thermal_test_set(45);
    assert(bl.last_millinits == 160000 && dcs_values.back() == panel_value(160000));
    annibale_backlight_thermal_test_set(25);
    assert(bl.last_v == kBLValueHBMMax);

    // Disabling boost has to issue the lower request immediately and clear the latch.
    assert(annibale_backlight_outdoor(0, -1, &snapshot) == 0);
    assert(!snapshot.policy.active && !snapshot.policy.boost_dbv && dcs_values.back() == kBLValueMax);
    // A constant lux value must still cross both timers via the existing thermal call.
    assert(annibale_backlight_outdoor(2, 50000000, &snapshot) == 0 && !snapshot.policy.active);
    host_now += 2500ULL * 1000000;
    bl_thermal_tick(nullptr, nullptr);
    assert(dcs_values.back() == kBLValueHBMMax);
    host_now += 600001ULL * 1000000;
    bl_thermal_tick(nullptr, nullptr);
    assert(dcs_values.back() <= FB_W65_BL_HBM_THERM_HOLD && dcs_values.back() > kBLValueMax);
    gBLThermalTestC = kBLThermalUnknownC; // release the earlier explicit temperature override
    host_batt_temp_c = -273;
    bl_thermal_tick(nullptr, nullptr);
    assert(dcs_values.back() <= kBLValueMax);
    assert(annibale_backlight_outdoor(-1, -1, &snapshot) == 0 && !snapshot.policy.active);
    puts("PASS: Wave65 outdoor HBM respects caps, unknown temperature, disable and steady ALS timers");
}
"""


def main():
    root = Path(__file__).resolve().parents[2]
    fixture = backlight.FIXTURE.read_text().split("static void backlight(OSObject *request)", 1)[0]
    included = backlight.extract((root / backlight.SOURCE).read_text(), (root / backlight.CAP_SOURCE).read_text())
    with tempfile.TemporaryDirectory(prefix="wave65-backlight-") as tmp:
        path = Path(tmp) / "outdoor"
        (path.parent / "compiled-backlight.inc").write_text(included)
        subprocess.run(["clang++", "-std=c++17", "-O1", "-fsanitize=address,undefined",
                        "-fno-sanitize-recover=all", "-Wno-format", "-I", str(path.parent),
                        "-I", str(backlight.FIXTURE.parent), "-I", str(root / backlight.SOURCE.parent),
                        "-x", "c++", "-", "-o", str(path)], input=fixture + CHECK, text=True, check=True)
        subprocess.run([str(path)], check=True, timeout=10)


if __name__ == "__main__":
    main()
