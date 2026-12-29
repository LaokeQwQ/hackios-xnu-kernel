#!/usr/bin/env python3
"""Host ASan+UBSan test for PMIH010X Wave-64 sharpness-aware waveform selection (FP_ARITH=0)."""
import pathlib
import subprocess
import tempfile

ROOT = pathlib.Path(__file__).resolve().parents[2]
ANN_DIR = ROOT / "xnu" / "files" / "bsd" / "dev" / "annibale"

TEST_C = r"""
#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define ANNIBALE_AUDIO_RATE 48000
#include "annibale_haptic_data.h"
#include "annibale_haptic_stream.inc"

int main(void) {
    (void)brake_samples;
    /* 1. Pure-integer sharp_hz calculation across CoreHaptics frequencies */
    /* 265 Hz crisp sine: peak=20000, step = 2*pi*265*20000/48000 ≈ 694 */
    uint16_t h_crisp = stream_calc_sharp_hz(694u, 20000u, true, 173u);
    assert(h_crisp >= 255u && h_crisp <= 275u);

    /* 210 Hz transient: peak=20000, step = 2*pi*210*20000/48000 ≈ 550 */
    uint16_t h_trans = stream_calc_sharp_hz(550u, 20000u, true, 173u);
    assert(h_trans >= 200u && h_trans <= 220u);

    /* 160 Hz warm hold: peak=20000, step = 2*pi*160*20000/48000 ≈ 419 */
    uint16_t h_warm = stream_calc_sharp_hz(419u, 20000u, true, 173u);
    assert(h_warm >= 150u && h_warm <= 170u);

    /* DC step-from-silence guard when !crossed */
    assert(stream_calc_sharp_hz(10000u, 10000u, false, 173u) == 173u);

    /* 2. Sharpness-aware waveform selection */
    assert(stream_select_waveform_sharp(12000u, 265u, 0u, 1u) == HAPTIC_SHAPE_CRISP_TAP);
    assert(stream_select_waveform_sharp(12000u, 210u, 2u, 1u) == HAPTIC_SHAPE_TRANSIENT);
    assert(stream_select_waveform_sharp(12000u, 160u, 1u, 1u) == HAPTIC_SHAPE_WARM_HOLD);
    assert(stream_select_waveform_sharp(30000u, 265u, STREAM_TRANSIENT, 1u) == HAPTIC_SHAPE_LONG_LOOP);
    assert(stream_select_waveform_sharp(20000u, 265u, 0u, 0u) == HAPTIC_SHAPE_TRANSIENT);

    /* 3. Boost & gain scaling */
    assert(stream_scale_amp_wave64(100u, HAPTIC_SHAPE_CRISP_TAP, 1u, 100u) == 112u);
    assert(stream_scale_amp_wave64(100u, HAPTIC_SHAPE_TRANSIENT, 1u, 100u) == 106u);
    assert(stream_scale_amp_wave64(100u, HAPTIC_SHAPE_LONG_LOOP, 1u, 100u) == 100u);
    assert(stream_scale_amp_wave64(100u, HAPTIC_SHAPE_CRISP_TAP, 0u, 50u) == 50u);
    assert(stream_scale_amp_wave64(250u, HAPTIC_SHAPE_CRISP_TAP, 1u, 100u) == 255u);

    /* 4. End-to-end stream_push_pcm + stream_take_sharp */
    struct haptic_stream st;
    stream_init(&st, WF_VMAX_MV);
    int16_t pcm[512];
    for (int i = 0; i < 512; i++) {
        pcm[i] = (int16_t)(24000.0 * sin(2.0 * 3.14159265 * 260.0 * i / 48000.0));
    }
    stream_push_pcm(&st, pcm, 512u);
    stream_end(&st);
    uint8_t amp = 0, shape = 0;
    uint16_t per = 0, sharp = 0;
    assert(stream_take_sharp(&st, &amp, &per, &sharp, &shape, 1u) == 1u);
    assert(sharp >= 235u && shape == HAPTIC_SHAPE_CRISP_TAP && amp > 0u);

    printf("test-annibale-haptic-wave64: PASS\n");
    return 0;
}
"""

def main():
    with tempfile.TemporaryDirectory() as tmp:
        src = pathlib.Path(tmp) / "test.c"
        src.write_text(TEST_C)
        for cc in ["clang", "gcc"]:
            bin_path = pathlib.Path(tmp) / f"test_{cc}"
            subprocess.run([cc, "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
                            "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                            "-I", str(ANN_DIR), str(src), "-o", str(bin_path), "-lm"], check=True)
            subprocess.run([str(bin_path)], check=True)

if __name__ == "__main__":
    main()
