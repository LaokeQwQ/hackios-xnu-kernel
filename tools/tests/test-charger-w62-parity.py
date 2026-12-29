#!/usr/bin/env python3
"""Host unit tests for Wave-62 + Wave-74 charging parity (chg_bypass & chg_limit_soc)."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

SOURCE = Path(__file__).resolve().parents[2] / "xnu/files/bsd/dev/annibale"

TEST_C = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "annibale_charger_policy.inc"

static struct ann_chg_inputs_w62 base_inputs(void) {
    struct ann_chg_inputs_w62 in = {
        .bypass_mode = ANN_CHG_BYPASS_MODE_AUTO_GAME,
        .bypass_floor = ANN_CHG_BYPASS_FLOOR_DEFAULT,
        .limit_soc = ANN_CHG_LIMIT_SOC_MAX,
        .usb_online = true,
        .usb_max_mw = 18000,
        .usb_vbus_mv = 9000,
        .usb_icl_ma = 2000,
        .soc_pct = 65,
        .panel_dark = false,
        .raw_batt_dc = 320,
        .soc_temp_dc = 480,
        .gpu_busy_pct = 5,
    };
    return in;
}

static void test_manual_and_floor_hysteresis(void) {
    struct ann_chg_policy_w62 st = { 0 };
    struct ann_chg_inputs_w62 in = base_inputs();
    in.bypass_mode = ANN_CHG_BYPASS_MODE_MANUAL;
    in.soc_pct = 19;
    ann_chg_policy_step_w62(&st, &in);
    assert(st.bypass_active == 0 && st.bypass_reason == ANN_CHG_BYPASS_RSN_LOW_SOC);

    in.soc_pct = 20;
    ann_chg_policy_step_w62(&st, &in);
    assert(st.bypass_active == 1 && st.bypass_reason == ANN_CHG_BYPASS_RSN_MANUAL);
    assert(st.bypass_entries == 1);

    /* 2% floor hysteresis: stays active at 19%, drops at <= 18% */
    in.soc_pct = 19;
    ann_chg_policy_step_w62(&st, &in);
    assert(st.bypass_active == 1);

    in.soc_pct = 18;
    ann_chg_policy_step_w62(&st, &in);
    assert(st.bypass_active == 0 && st.bypass_reason == ANN_CHG_BYPASS_RSN_LOW_SOC);
    assert(st.bypass_exits == 1);

    /* Off mode clears bypass */
    in.soc_pct = 80;
    ann_chg_policy_step_w62(&st, &in);
    assert(st.bypass_active == 1);
    in.bypass_mode = ANN_CHG_BYPASS_MODE_OFF;
    ann_chg_policy_step_w62(&st, &in);
    assert(st.bypass_active == 0 && st.bypass_reason == ANN_CHG_BYPASS_RSN_NONE);
}

static void test_w74_auto_game_no_false_trigger_on_fast_charge(void) {
    struct ann_chg_policy_w62 st = { 0 };
    struct ann_chg_inputs_w62 in = base_inputs();
    /* Pure fast-charging warmth at 38.0 C with low GPU load (5%) must NEVER trigger bypass */
    in.raw_batt_dc = 385;
    in.soc_temp_dc = 500;
    in.gpu_busy_pct = 5;
    for (int i = 0; i < 10; i++) {
        ann_chg_policy_step_w62(&st, &in);
        assert(st.bypass_active == 0);
        assert(st.bypass_reason == ANN_CHG_BYPASS_RSN_IDLE);
    }

    /* Heavy gaming load: requires 2 consecutive steps (ENTER_STREAK = 2) */
    in.gpu_busy_pct = 40;
    ann_chg_policy_step_w62(&st, &in);
    assert(st.bypass_active == 0 && st.heavy_streak == 1);
    ann_chg_policy_step_w62(&st, &in);
    assert(st.bypass_active == 1 && st.bypass_reason == ANN_CHG_BYPASS_RSN_AUTO_GAME);

    /* Screen off immediately resumes charging */
    in.panel_dark = true;
    ann_chg_policy_step_w62(&st, &in);
    assert(st.bypass_active == 0 && st.bypass_reason == ANN_CHG_BYPASS_RSN_DARK);

    /* Re-enter gaming bypass, then exit promptly on light load even with residual 38 C battery warmth */
    in.panel_dark = false;
    in.gpu_busy_pct = 25;
    in.raw_batt_dc = 380;
    ann_chg_policy_step_w62(&st, &in);
    ann_chg_policy_step_w62(&st, &in);
    assert(st.bypass_active == 1);

    in.gpu_busy_pct = 10;
    in.soc_temp_dc = 540;
    ann_chg_policy_step_w62(&st, &in);
    assert(st.bypass_active == 1 && st.light_streak == 1);
    ann_chg_policy_step_w62(&st, &in);
    assert(st.bypass_active == 1 && st.light_streak == 2);
    ann_chg_policy_step_w62(&st, &in);
    assert(st.bypass_active == 0 && st.bypass_reason == ANN_CHG_BYPASS_RSN_IDLE);
}

static void test_w74_low_power_and_unplug(void) {
    struct ann_chg_policy_w62 st = { 0 };
    struct ann_chg_inputs_w62 in = base_inputs();
    in.usb_max_mw = 2500;
    in.usb_vbus_mv = 5000;
    in.usb_icl_ma = 500;
    in.gpu_busy_pct = 80;
    ann_chg_policy_step_w62(&st, &in);
    ann_chg_policy_step_w62(&st, &in);
    assert(st.bypass_active == 0 && st.bypass_reason == ANN_CHG_BYPASS_RSN_LOW_PWR);

    in.usb_max_mw = 18000;
    in.usb_vbus_mv = 9000;
    in.usb_icl_ma = 2000;
    ann_chg_policy_step_w62(&st, &in);
    ann_chg_policy_step_w62(&st, &in);
    assert(st.bypass_active == 1);

    in.usb_online = false;
    ann_chg_policy_step_w62(&st, &in);
    assert(st.bypass_active == 0 && st.bypass_reason == ANN_CHG_BYPASS_RSN_UNPLUGGED);
}

static void test_health_limit_soc_hysteresis(void) {
    struct ann_chg_policy_w62 st = { 0 };
    struct ann_chg_inputs_w62 in = base_inputs();
    in.bypass_mode = ANN_CHG_BYPASS_MODE_OFF;
    in.limit_soc = 80;

    in.soc_pct = 79;
    ann_chg_policy_step_w62(&st, &in);
    assert(st.limit_en_want == 1 && st.limit_hold_active == 0);

    in.soc_pct = 80;
    ann_chg_policy_step_w62(&st, &in);
    assert(st.limit_hold_active == 1);

    /* Hysteresis: stays held at 79..76, releases at <= 75 */
    for (int s = 79; s >= 76; s--) {
        in.soc_pct = s;
        ann_chg_policy_step_w62(&st, &in);
        assert(st.limit_hold_active == 1);
    }
    in.soc_pct = 75;
    ann_chg_policy_step_w62(&st, &in);
    assert(st.limit_hold_active == 0);

    /* Disabled at 100 or 0 */
    in.soc_pct = 90;
    ann_chg_policy_step_w62(&st, &in);
    assert(st.limit_hold_active == 1);
    in.limit_soc = 100;
    ann_chg_policy_step_w62(&st, &in);
    assert(st.limit_en_want == 0 && st.limit_hold_active == 0);
}

int main(void) {
    test_manual_and_floor_hysteresis();
    test_w74_auto_game_no_false_trigger_on_fast_charge();
    test_w74_low_power_and_unplug();
    test_health_limit_soc_hysteresis();
    printf("Wave-62/Wave-74 charger parity: all tests passed\n");
    return 0;
}
"""


def main():
    cc = os.environ.get("CC") or shutil.which("clang") or shutil.which("gcc")
    if not cc:
        raise RuntimeError("No C compiler (clang or gcc) found")
    with tempfile.TemporaryDirectory(prefix="charger-w62-") as tmp:
        tmp_path = Path(tmp)
        c_file = tmp_path / "test_w62.c"
        exe = tmp_path / ("test_w62.exe" if os.name == "nt" else "test_w62")
        c_file.write_text(TEST_C, encoding="utf-8")
        flags = [cc, "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-missing-field-initializers"]
        if os.name != "nt":
            flags.append("-fsanitize=address,undefined")
        flags += ["-I", str(SOURCE), str(c_file), "-o", str(exe)]
        subprocess.run(flags, check=True)
        subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    main()
