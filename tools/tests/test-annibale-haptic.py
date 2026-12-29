#!/usr/bin/env python3
"""Host ASan+UBSan tests of the K90 motor's drive for iOS (annibale_haptic.c, hv_haptic=4).

The stream arithmetic (annibale_haptic_stream.inc: iOS's waveform as one amplitude a motor period,
its steepest step weighed against f0, bounds) is compiled as it is; the register sequences of annibale_haptic.c
(configure, direct_start/stop, fault_free) are taken out of the driver and run against a model of
the haptics block's registers. No device is touched.
"""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DIR = ROOT / "xnu/files/bsd/dev/annibale"
DRIVER = (DIR / "annibale_haptic.c").read_text()


def extract_function(source, name):
    match = re.search(r"(?:static\s+)?(?:bool|void|uint32_t|int)\s+" + name + r"\([^;]*?\)\s*\{", source)
    assert match, f"missing {name}"
    pos, depth = match.end(), 1
    while depth:
        depth += (source[pos] == "{") - (source[pos] == "}")
        pos += 1
    return source[match.start():pos] + "\n"


FUNCTIONS = ["hap_read", "hap_put", "set_period", "boost_enable", "module_enable", "clear_faults", "configure",
             "direct_start", "direct_stop", "fault_free"]

HARNESS = r'''
#include <assert.h>
#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define ANNIBALE_AUDIO_RATE 48000
#include "annibale_haptic_data.h"
#include "annibale_haptic_stream.inc"

/* ---- the kernel around the driver's functions --------------------------------------------- */
static int level = 4;
static uint32_t vmax_ios_mv = WF_VMAX_MV;
static bool configured, playing, broken, written;
static struct { uint16_t ppid, apid; bool found, ours; uintptr_t channel; } pbuf[3] = {
    { HAP_DRIVER, 648, true, true, 1 }, { HAP_PATTERN, 649, true, true, 1 }, { HAP_BOOST, 650, true, true, 1 } };
static char said[512];
static int say(const char *format, ...) {
    va_list list;
    va_start(list, format);
    int n = vsnprintf(said, sizeof(said), format, list);
    va_end(list);
    return n;
}
static void wait_ms(uint32_t ms) { (void)ms; }
static void spin_us(uint32_t us) { (void)us; }

/* ---- the haptics block: registers and a log of every write --------------------------------- */
static uint8_t regs[0x10000];
static uint8_t sticky_fault;                    /* fault bits FAULT_CLR does not clear */
static struct { uint16_t addr; uint8_t count, bytes[8]; } log_[4096];
static unsigned logged;

static const char *spmi_write16(uint16_t ppid, uint16_t addr, const uint8_t *bytes, uint32_t count) {
    assert(count >= 1 && count <= 8);
    if (addr >> 8 == 0) {
        addr |= ppid == HAP_DRIVER ? 0xf000 : ppid == HAP_PATTERN ? 0xf100 : 0xf200;   /* callers that pass reg & 0xff */
    }
    assert((ppid == HAP_DRIVER && addr >> 8 == 0xf0) || (ppid == HAP_PATTERN && addr >> 8 == 0xf1) ||
           (ppid == HAP_BOOST && addr >> 8 == 0xf2));
    assert(logged < sizeof(log_) / sizeof(log_[0]));
    log_[logged].addr = addr;
    log_[logged].count = (uint8_t)count;
    memcpy(log_[logged].bytes, bytes, count);
    logged++;
    if (addr == HAP_CFG_FAULT_CLR) {
        regs[HAP_CFG_FAULT_STATUS] &= (uint8_t)(~bytes[0] | sticky_fault);
        return NULL;
    }
    for (uint32_t i = 0; i < count; i++) {
        regs[addr + i] = bytes[i];
    }
    return NULL;
}

static const char *spmi_read16(uint16_t ppid, uint16_t addr, uint8_t *bytes, uint32_t count) {
    (void)ppid;
    memcpy(bytes, &regs[addr], count);
    return NULL;
}

static unsigned last_write_to(uint16_t addr) {
    for (unsigned i = logged; i-- > 0;) if (log_[i].addr == addr) return i;
    return ~0u;
}

DRIVER_FUNCTIONS

/* ---- the stream's arithmetic -------------------------------------------------------------- */
static int16_t pcm[48000 * 3];
static uint16_t periods[STREAM_RING];          /* the drive period of each amplitude take_all() took */
static struct haptic_stream stream;

static uint32_t sine(int16_t *out, uint32_t count, double hz, double amplitude, uint32_t phase) {
    for (uint32_t i = 0; i < count; i++) {
        out[i] = (int16_t)lrint(amplitude * 32767 * sin(2 * M_PI * hz * (phase + i) / 48000));
    }
    return count;
}

static uint32_t take_all(uint8_t *out) {
    return stream_take_sharp(&stream, out, periods, NULL, NULL, STREAM_RING);
}

static bool on_resonance(uint32_t n) {
    for (uint32_t i = 0; i < n; i++) if (periods[i] != LRA_PERIOD_US) return false;
    return true;
}

static uint32_t max_of(const uint8_t *out, uint32_t n) {
    uint32_t top = 0;
    for (uint32_t i = 0; i < n; i++) top = out[i] > top ? out[i] : top;
    return top;
}

static uint32_t carrier_hz(void) {
    return (stream.told.crossings + stream.told.bursts) * 48000 / (2 * stream.told.voiced);
}

/* a burst as iOS renders one: 5 ms of silence, `cycles' of a sine from phase 0 (ending at a zero), 30 ms of silence */
static uint32_t burst(uint8_t *out, double amplitude, double hz, double cycles) {
    uint32_t n = (uint32_t)ceil(48000 * cycles / hz);

    stream_init(&stream, WF_VMAX_MV);
    memset(pcm, 0, sizeof(pcm));
    sine(pcm + 240, n, hz, amplitude, 0);
    stream_push_pcm(&stream, pcm, 240 + n + 1440);
    assert(!stream.burst && stream.told.bursts == 1);
    return take_all(out);
}

static uint32_t tap(uint8_t *out, double amplitude, double hz) {
    return burst(out, amplitude, hz, 1.5);
}

static void test_silence(void) {
    stream_init(&stream, WF_VMAX_MV);
    memset(pcm, 0, sizeof(pcm));
    pcm[100] = SILENT_BELOW;                    /* at the threshold is still silence */
    stream_push_pcm(&stream, pcm, 48000);
    assert(stream_queued(&stream) == 0 && !stream.burst && stream.told.bursts == 0);
}

static void test_tap(void) {
    uint8_t out[STREAM_RING];
    uint32_t n = tap(out, 24330 / 32768.0, 160);   /* the home screen's long press, run kernel-12377-s2h */

    /* 9.4 ms from its first sample: two periods of the motor, then the silent one ends it */
    assert(n == 2 && stream.told.periods == 2 && on_resonance(n));
    assert(out[0] == 175 && out[1] == 175);    /* 0.742 * 160 / 173.7 = 0.684 of 255, as version 4 */
    assert(carrier_hz() >= 150 && carrier_hz() <= 170);
    assert(tap(out, 0.5, 246) == 2 && on_resonance(2));    /* the carrier is given up */
}

/*
 * The three events of run kernel-12377-s2j, as their log lines read (peak, ~carrier, periods): the
 * app switcher's swipe 12590 at 56 Hz over 4 periods, one cycle; a long press 24355 at 161 Hz over 2,
 * a cycle and a half; a settings switch 20154 at 62 Hz over 2, one half-cycle lobe (no crossing).
 * On an iPhone the swipe is the lightest and the long press the strongest.
 */
static void test_s2j_events(void) {
    static const struct { double peak, hz, cycles; uint32_t periods, v4; } events[3] = {
        { 12590, 56, 1.0, 4, 32 },              /* 0.384 * 56 / 173.7 = 0.124 of 255 */
        { 20154, 62, 0.5, 2, 56 },              /* 0.615 * 62 / 173.7 = 0.220 */
        { 24355, 161, 1.5, 2, 176 },            /* 0.743 * 161 / 173.7 = 0.689 */
    };
    uint8_t out[STREAM_RING];
    uint32_t top[3], mv[3];

    for (int e = 0; e < 3; e++) {
        uint32_t n = burst(out, events[e].peak / 32767, events[e].hz, events[e].cycles);

        assert(n == events[e].periods);
        assert(stream.told.peak_in + 8 >= events[e].peak && stream.told.peak_in <= events[e].peak + 8);
        assert(carrier_hz() + 3 >= events[e].hz && carrier_hz() <= events[e].hz + 3);
        top[e] = max_of(out, n);
        mv[e] = top[e] * WF_VMAX_MV / HAP_AMP_FULL;
        assert(top[e] == stream.told.peak_out && stream.told.strength * HAP_AMP_FULL / 32768 <= top[e]);
        printf("s2j event %.0f/32768 at %.0f Hz: strength %u/32768 -> %u/255 (%u mV) over %u periods\n",
               events[e].peak, events[e].hz, stream.told.strength, top[e], mv[e], n);
        for (uint32_t i = 0; i < n; i++) assert(out[i] == events[e].v4);   /* as version 4 played them, s2k */
        assert(on_resonance(n) && stream.told.drive_us == LRA_PERIOD_US);
    }
    assert(top[2] > top[1] && top[1] > top[0]);    /* long press > switch > swipe */
    assert(mv[0] <= 600);
}

/* the strength stays under the burst's largest sample: above f0, and at a jump from silence */
static void test_bounds(void) {
    uint8_t out[STREAM_RING];
    uint32_t n;

    n = tap(out, 0.5, 246);                    /* 0.5 * 246 / 173.7 = 0.71 without the bound */
    assert(n == 2 && out[0] >= 126 && out[0] <= 128 && out[1] <= out[0]);
    stream_init(&stream, WF_VMAX_MV);
    memset(pcm, 0, sizeof(pcm));
    /* the swipe from its crest on (a jump from silence) to its end: the jump reads as 12590 of 32768, no more, and
     * so does the next period, which holds no crossing and takes the jump's step */
    n = (uint32_t)ceil(48000 / 56.0) - 48000 / 4 / 56;
    sine(pcm + 240, n, 56, 12590 / 32767.0, 48000 / 4 / 56);
    stream_push_pcm(&stream, pcm, 240 + n + 1440);
    n = take_all(out);
    assert(n == 3 && out[0] >= 96 && out[0] <= 98 && out[1] <= out[0] && out[2] >= 28 && out[2] <= 34);
}

/*
 * A continuous vibration: six periods on the resonance at amplitude * hz / f0, then at the carrier
 * (under LRA_F0_MIN_HZ, at most DRIVE_MAX_US) at amplitude * hz / the drive's frequency, all under
 * vmax-mv; at 56 Hz a third of the periods hold no zero crossing and take the step of the period before.
 */
static void test_continuous(double hz, double amplitude) {
    uint8_t out[STREAM_RING];
    uint32_t n, drive_us = hz >= LRA_F0_MIN_HZ ? LRA_PERIOD_US : (uint32_t)fmin(1e6 / hz, DRIVE_MAX_US) / 5 * 5;

    stream_init(&stream, WF_VMAX_MV);
    sine(pcm, 48000 * 3 / 10, hz, amplitude, 0);
    stream_push_pcm(&stream, pcm, 48000 * 3 / 10);
    n = take_all(out);
    assert(n >= 50 && stream.burst);
    for (uint32_t i = 0; i < n; i++) {
        uint32_t us = i < STREAM_TRANSIENT ? LRA_PERIOD_US : drive_us;
        double want = amplitude * hz / (us == LRA_PERIOD_US ? VIB_CAL_F0_DECIDHZ / 10.0 : 1e6 / us) * 255;

        assert(want < (us == LRA_PERIOD_US ? stream.hold : stream.hold_off) && fabs(out[i] - want) <= 0.03 * want + 0.5);
        assert((uint32_t)periods[i] + TLRA_STEP_US > us && periods[i] <= us);    /* the measured carrier, to a step */
    }
}

/*
 * iOS's charger vibration (runs s2k, s2n): 384 ms at 134 Hz, 22937 of 32768. Six periods on the
 * resonance as versions 4 and 5 played them, then the carrier, held under wf-vmax-mv only. Versions 4
 * and 5 held the rest to vmax-mv: 92/255, at 175 and at the carrier; s2n: too weak.
 */
static void test_long_low(void) {
    uint8_t out[STREAM_RING];
    uint32_t n = burst(out, 0.7, 134, 134 * 0.384);

    assert(n >= 66 && n <= 68 && stream.told.peak_in >= 22930 && stream.told.peak_in <= 22940);
    for (uint32_t i = 0; i < STREAM_TRANSIENT; i++) assert(out[i] == 138 && periods[i] == LRA_PERIOD_US);
    for (uint32_t i = STREAM_TRANSIENT; i < n; i++) {
        assert(out[i] >= 176 && out[i] <= 180 && out[i] <= stream.hold_off && periods[i] == periods[STREAM_TRANSIENT]);
        assert(1000000 / periods[i] >= 133 && 1000000 / periods[i] <= 135 && periods[i] % TLRA_STEP_US == 0);
    }
    assert(stream.told.limited == 0 && stream.told.drive_us == periods[STREAM_TRANSIENT]);

    /* with haptic_vmax_mv over wf-vmax-mv, the carrier's part still stops at wf-vmax-mv */
    stream_init(&stream, CUSTOM_VMAX_MV);
    memset(pcm, 0, sizeof(pcm));
    sine(pcm + 240, 48000 * 384 / 1000, 134, 0.7, 0);
    stream_push_pcm(&stream, pcm, 240 + 48000 * 384 / 1000 + 1440);
    uint8_t high[STREAM_RING];
    uint32_t m = take_all(high);
    assert(m == n && stream.hold_off * CUSTOM_VMAX_MV / HAP_AMP_FULL <= WF_VMAX_MV && stream.told.limited == m - STREAM_TRANSIENT);
    for (uint32_t i = STREAM_TRANSIENT; i < m; i++) assert(high[i] == stream.hold_off && periods[i] > LRA_PERIOD_US);
    printf("charger vibration, after six periods: version 4 92/255 (1298 mV) at 175 Hz, version 5 92/255 (1298 mV) at "
           "%u Hz, now %u/255 (%u mV) at %u Hz\n", 1000000 / periods[m - 1], out[n - 1], out[n - 1] * WF_VMAX_MV / HAP_AMP_FULL,
           1000000 / periods[m - 1]);
}

/* the same with the intensity curve of iOS's ConnectedToPower.ahap (Generic/Haptics/Patterns) at 129 Hz, as s2n measured */
static void test_charger_curve(void) {
    static const double at[] = { 0, 0.05, 0.1, 0.12, 0.13, 0.15, 0.16, 0.19, 0.25, 0.4 };
    static const double level[] = { 0, 0.316228, 0.774597, 1, 1, 0.707107, 0.632456, 0.5, 0.316228, 0 };
    uint8_t out[STREAM_RING];
    uint32_t n, over = 0, top = 0;

    stream_init(&stream, WF_VMAX_MV);
    memset(pcm, 0, sizeof(pcm));
    for (uint32_t i = 0; i < 48000 * 4 / 10; i++) {
        double t = i / 48000.0, k = 0;

        for (int j = 0; j < 9; j++) {
            if (t <= at[j + 1]) {
                k = level[j] + (level[j + 1] - level[j]) * (t - at[j]) / (at[j + 1] - at[j]);
                break;
            }
        }
        pcm[240 + i] = (int16_t)lrint(0.7 * k * 32767 * sin(2 * M_PI * 129 * i / 48000));
    }
    stream_push_pcm(&stream, pcm, 240 + 48000 * 4 / 10 + 2000);
    n = take_all(out);
    for (uint32_t i = STREAM_TRANSIENT; i < n; i++) {
        over += out[i] > 92;                    /* what versions 4 and 5 held down (s2n: 24) */
        top = out[i] > top ? out[i] : top;
        assert(1000000 / periods[i] >= 128 && 1000000 / periods[i] <= 131);
    }
    assert(n >= 67 && n <= 70 && over >= 15 && over <= 30 && top >= 170 && top <= 180 && stream.told.limited == 0);
    printf("charger curve: %u periods, %u of them over 92/255 (held down before), top %u/255 (%u mV) at %u Hz\n", n, over, top,
           top * WF_VMAX_MV / HAP_AMP_FULL, 1000000 / periods[n - 1]);
}

static void test_limiter(uint32_t full_scale_mv) {
    uint8_t out[STREAM_RING];
    uint32_t n, hold = HAP_AMP_FULL * VMAX_MV / full_scale_mv;

    stream_init(&stream, full_scale_mv);
    sine(pcm, 48000 / 4, 174, 1.0, 0);
    stream_push_pcm(&stream, pcm, 48000 / 4);
    n = take_all(out);
    for (uint32_t i = 0; i < STREAM_TRANSIENT; i++) assert(out[i] == 255);
    for (uint32_t i = STREAM_TRANSIENT; i < n; i++) assert(out[i] == hold);
    assert(hold * full_scale_mv / HAP_AMP_FULL <= VMAX_MV && on_resonance(n));    /* 174 Hz: the resonance's own */
    assert((stream.told.limited > 0) == (full_scale_mv > VMAX_MV));
}

/* a period, and the step between two samples, carry over writes */
static void test_chunks(void) {
    uint8_t whole[STREAM_RING], pieces[STREAM_RING];
    uint16_t whole_us[STREAM_RING];
    uint32_t a, b, total = 48000 / 5;

    sine(pcm, total, 150, 0.6, 0);
    stream_init(&stream, WF_VMAX_MV);
    stream_push_pcm(&stream, pcm, total);
    a = take_all(whole);
    memcpy(whole_us, periods, sizeof(whole_us));
    stream_init(&stream, WF_VMAX_MV);
    for (uint32_t done = 0; done < total; done += 7) {
        stream_push_pcm(&stream, pcm + done, total - done < 7 ? total - done : 7);
    }
    b = take_all(pieces);
    assert(a == b && a >= 34 && a <= 35 && !memcmp(whole, pieces, a) && !memcmp(whole_us, periods, a * 2));
    assert(periods[a - 1] > LRA_PERIOD_US);    /* 150 Hz: the carrier from the seventh period on */
}

static void test_overflow(void) {
    stream_init(&stream, WF_VMAX_MV);
    sine(pcm, 48000 * 2, 174, 0.3, 0);
    stream_push_pcm(&stream, pcm, 48000 * 2);
    assert(stream_queued(&stream) == STREAM_RING && stream.told.dropped == stream.told.periods - STREAM_RING);
    stream_flush(&stream);
    assert(stream_queued(&stream) == 0 && !stream.burst && stream.last == 0);
}

static void test_click(void) {
    uint8_t out[STREAM_RING];

    stream_init(&stream, WF_VMAX_MV);
    stream_push_click(&stream, 9);
    assert(!stream.burst && take_all(out) == 2 && out[0] == 255 && out[1] == 255);
    stream_push_click(&stream, 3);
    assert(take_all(out) == 2 && out[0] == 85 && out[1] == 85 && on_resonance(2));    /* 3/9, linear */
}

/* iOS stops writing in the middle of a burst: stream_end plays the period under way */
static void test_writer_stops(void) {
    uint8_t out[STREAM_RING];

    stream_init(&stream, WF_VMAX_MV);
    sine(pcm, 48 * 3, 174, 0.7, 0);            /* 3 ms, no silence after */
    stream_push_pcm(&stream, pcm, 48 * 3);
    assert(stream.burst && stream_queued(&stream) == 0);
    stream_end(&stream);
    assert(!stream.burst && stream.last == 0 && take_all(out) == 1 && out[0] >= 176 && out[0] <= 180);
}

/* ---- the driver's register sequences --------------------------------------------------- */
static void reset_block(void) {
    memset(regs, 0, sizeof(regs));
    sticky_fault = 0;
    logged = 0;
    broken = playing = configured = written = false;
    regs[HAP_CFG_VMAX_HDRM] = 0x80;             /* bits outside [6:0] are kept */
    regs[HAP_CFG_AUTORES_CFG] = HAP_AUTORES_EN | 0x0b;
}

static void test_configure(void) {
    reset_block();
    level = 4;
    vmax_ios_mv = WF_VMAX_MV;
    assert(configure() && configured && !broken);
    assert(regs[HAP_CFG_VMAX] == WF_VMAX_MV / VMAX_STEP_MV);
    assert(regs[HAP_CFG_VMAX_HDRM] == (0x80 | 1000 / VMAX_HDRM_STEP_MV));
    assert(regs[HAP_CFG_AUTORES_CFG] == 0x0b);
    assert(regs[HAP_CFG_DRV_WF_SEL] == 0x11 && regs[HAP_CFG_BRAKE_MODE] == 0x41);
    assert(regs[HAP_CFG_TLRA_HIGH] == (LRA_PERIOD_US / 5) >> 8 && regs[HAP_CFG_TLRA_HIGH + 1] == (uint8_t)(LRA_PERIOD_US / 5));
    assert(!memcmp(&regs[HAP_PTN_BRAKE_SAMPLES], "\xff\x3f\x1f\0\0\0\0\0", 8));
    assert(last_write_to(HAP_CFG_SPMI_PLAY) == ~0u);   /* configuring plays nothing */

    reset_block();
    vmax_ios_mv = CUSTOM_VMAX_MV;
    assert(configure());
    assert(regs[HAP_CFG_VMAX] == CUSTOM_VMAX_MV / VMAX_STEP_MV && regs[HAP_CFG_VMAX_HDRM] == (0x80 | 1500 / VMAX_HDRM_STEP_MV));

    reset_block();
    level = 3;                                  /* level 3's drive keeps the device tree's vmax-mv */
    assert(configure());
    assert(regs[HAP_CFG_VMAX] == VMAX_MV / VMAX_STEP_MV && regs[HAP_CFG_VMAX_HDRM] == (0x80 | 500 / VMAX_HDRM_STEP_MV));
    level = 4;
    vmax_ios_mv = WF_VMAX_MV;
}

static void test_direct_sequence(void) {
    reset_block();
    regs[HAP_CFG_FAULT_STATUS] = 0x04;          /* a short circuit flagged before, which clearing clears */
    assert(direct_start(200) && playing && !broken);
    assert(regs[HAP_CFG_FAULT_STATUS] == 0 && regs[HAP_PTN_DIRECT_PLAY] == 200);
    assert(regs[HAP_CFG_SPMI_PLAY] == (HAP_PLAY | HAP_SRC_DIRECT));
    assert(last_write_to(HAP_PTN_DIRECT_PLAY) < last_write_to(HAP_CFG_SPMI_PLAY));   /* the amplitude, then the play */
    assert(direct_stop(LRA_PERIOD_US) && !playing && regs[HAP_CFG_SPMI_PLAY] == HAP_SRC_DIRECT);
    assert(last_write_to(HAP_CFG_TLRA_HIGH) == ~0u);    /* on the resonance the period stays as configured */
}

/* a long burst's carrier: the period written with the play on, read back; the motor's back after the stop */
static void test_period_sequence(void) {
    reset_block();
    assert(configure() && regs[HAP_CFG_TLRA_HIGH + 1] == (uint8_t)(LRA_PERIOD_US / 5));
    assert(direct_start(200) && playing);
    assert(set_period(7460) && playing && !broken);
    assert(regs[HAP_CFG_TLRA_HIGH] == (7460 / 5) >> 8 && regs[HAP_CFG_TLRA_HIGH + 1] == (uint8_t)(7460 / 5));
    assert(last_write_to(HAP_CFG_TLRA_HIGH) > last_write_to(HAP_CFG_SPMI_PLAY));
    assert(direct_stop(7460) && !playing && !broken);
    assert(regs[HAP_CFG_TLRA_HIGH] == (LRA_PERIOD_US / 5) >> 8 && regs[HAP_CFG_TLRA_HIGH + 1] == (uint8_t)(LRA_PERIOD_US / 5));
    assert(last_write_to(HAP_CFG_TLRA_HIGH) > last_write_to(HAP_CFG_SPMI_PLAY));    /* stop, brake, then the period */
    assert(set_period(DRIVE_MAX_US) && regs[HAP_CFG_TLRA_HIGH] == (DRIVE_MAX_US / 5) >> 8);
}

static void test_faults(void) {
    reset_block();
    regs[HAP_CFG_FAULT_STATUS] = HAP_FAULT_ZX_TIMEOUT;
    sticky_fault = HAP_FAULT_ZX_TIMEOUT;        /* the zero-cross timeout alone plays on */
    assert(fault_free("in a test") && !broken);

    reset_block();
    regs[HAP_CFG_FAULT_STATUS] = 0x04;
    sticky_fault = 0x04;                        /* a short circuit that stays: given up on */
    assert(!fault_free("in a test") && broken);

    reset_block();
    regs[HAP_CFG_FAULT_STATUS] = 0x01;
    sticky_fault = 0x01;
    assert(!direct_start(100) && broken && last_write_to(HAP_CFG_SPMI_PLAY) == ~0u);
}

int main(void) {
    test_silence();
    test_tap();
    test_s2j_events();
    test_bounds();
    test_continuous(112, 8451 / 32768.0);
    test_continuous(56, 0.5);
    test_continuous(44, 0.5);
    test_continuous(150, 0.3);
    test_continuous(174, 0.3);
    test_long_low();
    test_charger_curve();
    test_limiter(WF_VMAX_MV);
    test_limiter(CUSTOM_VMAX_MV);
    test_limiter(VMAX_MV);
    test_chunks();
    test_overflow();
    test_click();
    test_writer_stops();
    test_configure();
    test_direct_sequence();
    test_period_sequence();
    test_faults();
    puts("haptic drive tests passed");
    return 0;
}
'''


def main():
    data = (DIR / "annibale_haptic_data.h").read_text()
    # the device tree's numbers the voltage bounds come from (qcom,hv-haptics@f000)
    for name, value in (("VMAX_MV", 0x514), ("WF_VMAX_MV", 0xe10), ("CUSTOM_VMAX_MV", 0x206c), ("LRA_PERIOD_US", 0x1652)):
        match = re.search(r"#define\s+" + name + r"\s+(0x[0-9a-fA-F]+|\d+)\b", data)
        assert match and int(match.group(1), 0) == value, name
    # the boot-arg can only move level 4's VMAX between vmax-mv and custom_vmax_mv
    assert re.search(r"vmax_ios_mv\s*=\s*vmax_ios_mv\s*<\s*VMAX_MV\s*\?\s*VMAX_MV\s*:\s*vmax_ios_mv\s*>\s*"
                     r"CUSTOM_VMAX_MV\s*\?\s*CUSTOM_VMAX_MV\s*:\s*vmax_ios_mv;", DRIVER)
    functions = "".join(extract_function(DRIVER, name) for name in FUNCTIONS)
    with tempfile.TemporaryDirectory() as tmp:
        source = Path(tmp) / "haptic.c"
        binary = Path(tmp) / "haptic"
        source.write_text(HARNESS.replace("DRIVER_FUNCTIONS", functions))
        subprocess.run(["cc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
                        "-fsanitize=address,undefined", "-fno-sanitize-recover=undefined", "-fno-omit-frame-pointer",
                        "-I", str(DIR), str(source), "-lm", "-o", str(binary)], check=True)
        result = subprocess.run([str(binary)], capture_output=True, text=True)
        print(result.stdout + result.stderr, end="")
        assert result.returncode == 0, result.returncode


if __name__ == "__main__":
    main()
