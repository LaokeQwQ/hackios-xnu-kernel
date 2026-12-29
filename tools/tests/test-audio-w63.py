#!/usr/bin/env python3
"""Host ASan+UBSan tests for Wave-63 annibale_guard and annibale_audio_reach_w63."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
GUARD_C = ROOT / "xnu/files/bsd/dev/annibale/annibale_guard.c"
W63_INC = ROOT / "xnu/files/bsd/dev/annibale/annibale_audio_reach_w63.inc"

TEST_MAIN = r'''
#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static uint64_t
rms_sine_after_guard(uint32_t hpf_hz, double freq_hz, int16_t amp)
{
    int16_t buf[2 * 960];
    uint64_t sum = 0;

    annibale_guard_test_reset();
    annibale_guard_set_hpf_hz(hpf_hz);
    annibale_guard_attenuation(24);
    for (int blk = 0; blk < 10; blk++) {
        for (int i = 0; i < 960; i++) {
            double t = (double)(blk * 960 + i) / 48000.0;
            int16_t s = (int16_t)(amp * sin(2.0 * 3.14159265358979323846 * freq_hz * t));
            buf[2 * i] = s;
            buf[2 * i + 1] = s;
        }
        annibale_guard_process(buf, 960);
    }
    for (int i = 0; i < 960; i++) {
        sum += (uint64_t)((int64_t)buf[2 * i] * buf[2 * i]);
    }
    return sum / 960;
}

static void
test_guard_w63(void)
{
    struct annibale_guard_report peek1, peek2, taken;
    uint64_t p180_200, p180_120;

    annibale_guard_test_reset();
    assert(annibale_guard_get_hpf_hz() == 200u);
    assert(annibale_guard_get_gain_eighths() == 0u);

    annibale_guard_set_hpf_hz(120u);
    assert(annibale_guard_get_hpf_hz() == 120u);
    annibale_guard_set_hpf_hz(999u);
    assert(annibale_guard_get_hpf_hz() == 200u);

    annibale_guard_set_gain(48u);
    assert(annibale_guard_get_gain_eighths() == 48u);
    annibale_guard_set_gain(200u);
    assert(annibale_guard_get_gain_eighths() == ANNIBALE_GUARD_MAX_GAIN);

    /* 180 Hz passes much stronger through 120 Hz HPF than 200 Hz HPF. */
    p180_200 = rms_sine_after_guard(200u, 180.0, 4000);
    p180_120 = rms_sine_after_guard(120u, 180.0, 4000);
    assert(p180_120 > p180_200);

    /* Non-destructive peek vs destructive take. */
    annibale_guard_peek_report(&peek1);
    annibale_guard_peek_report(&peek2);
    assert(peek1.blocks == 10u && peek2.blocks == 10u);
    assert(peek1.peak_in == peek2.peak_in && peek1.rms == peek2.rms);
    annibale_guard_take_report(&taken);
    assert(taken.blocks == 10u);
    annibale_guard_take_report(&taken);
    assert(taken.blocks == 0u);

    /* TFA986x PCM volume scaling & mute preserved. */
    annibale_guard_test_reset();
    annibale_guard_pcm_volume();
    annibale_guard_attenuation(ANNIBALE_GUARD_SILENT);
    int16_t pcm[8] = { 1000, -1000, 2000, -2000, 3000, -3000, 4000, -4000 };
    annibale_guard_process(pcm, 4);
    for (int i = 0; i < 8; i++) {
        assert(pcm[i] == 0);
    }
}

static void
test_reach_w63(void)
{
    int16_t stereo[6] = { 10, -10, 20, -20, 30, -30 };
    annibale_reach_apply_stereo_spin(stereo, 3, 0);
    assert(stereo[0] == 10 && stereo[1] == -10);
    annibale_reach_apply_stereo_spin(stereo, 3, 1);
    assert(stereo[0] == -10 && stereo[1] == 10);
    assert(stereo[2] == -20 && stereo[3] == 20);
    assert(stereo[4] == -30 && stereo[5] == 30);

    uint32_t atten = 0, gain = 0, hpf = 0;
    annibale_reach_guard_profile(REACH_LOUDNESS_LEGACY, 80, &atten, &gain, &hpf);
    assert(atten == 104u && gain == 0u && hpf == 200u);
    annibale_reach_guard_profile(REACH_LOUDNESS_STOCK_PARITY, 80, &atten, &gain, &hpf);
    assert(atten == 80u && gain == 48u && hpf == 120u);

    struct annibale_reach_lowlat_state st;
    annibale_reach_lowlat_reset(&st);
    assert(!annibale_reach_lowlat_eval(&st, REACH_LOWLAT_MODE_OFF, 80, false));
    assert(st.reason == REACH_LOWLAT_REASON_OFF);

    /* Auto enters at GPU >= 25% and holds for 250 periods (5 s). */
    assert(annibale_reach_lowlat_eval(&st, REACH_LOWLAT_MODE_AUTO, 25, false));
    assert(st.reason == REACH_LOWLAT_REASON_GPU_ACTIVE && st.entries == 1u);
    for (uint32_t i = 0; i < REACH_LOWLAT_GPU_HOLD_PERIODS - 1u; i++) {
        assert(annibale_reach_lowlat_eval(&st, REACH_LOWLAT_MODE_AUTO, 0, false));
    }
    assert(!annibale_reach_lowlat_eval(&st, REACH_LOWLAT_MODE_AUTO, 0, false));
    assert(st.exits == 1u);

    /* Force mode: 2-underrun/5s backoff + 15s (750-period) self-heal. */
    assert(annibale_reach_lowlat_eval(&st, REACH_LOWLAT_MODE_FORCE, 0, false));
    assert(!st.backoff_active);
    assert(annibale_reach_lowlat_eval(&st, REACH_LOWLAT_MODE_FORCE, 0, true));
    assert(!st.backoff_active);
    assert(annibale_reach_lowlat_eval(&st, REACH_LOWLAT_MODE_FORCE, 0, true));
    assert(st.backoff_active && st.backoff_count == 1u);
    for (uint32_t i = 0; i < REACH_LOWLAT_BACKOFF_HOLD - 1u; i++) {
        assert(annibale_reach_lowlat_eval(&st, REACH_LOWLAT_MODE_FORCE, 0, false));
        assert(st.backoff_active);
    }
    assert(annibale_reach_lowlat_eval(&st, REACH_LOWLAT_MODE_FORCE, 0, false));
    assert(!st.backoff_active);
}

int
main(void)
{
    test_guard_w63();
    test_reach_w63();
    printf("PASS: Wave-63 guard HPF/gain/peek, stereo spin, loudness profile, and adaptive lowlat (ASan+UBSan)\n");
    return 0;
}
'''


def main():
    with tempfile.TemporaryDirectory(prefix="audio-w63-") as tmp:
        src = Path(tmp) / "test.c"
        exe = Path(tmp) / "test"
        code = (
            "#define ANNIBALE_GUARD_HOST_TEST 1\n"
            "#define ANNIBALE_REACH_W63_HOST_TEST 1\n"
            f'#include "{GUARD_C}"\n'
            f'#include "{W63_INC}"\n'
            + TEST_MAIN
        )
        src.write_text(code, encoding="utf-8")
        subprocess.run(
            ["clang", "-std=gnu11", "-O1", "-Wall", "-Wextra", "-Werror",
             "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
             str(src), "-lm", "-o", str(exe)],
            check=True,
        )
        subprocess.run([str(exe)], check=True, timeout=10)


if __name__ == "__main__":
    main()
