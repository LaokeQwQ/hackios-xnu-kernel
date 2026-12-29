#!/usr/bin/env python3
"""Offline integration: real HAL-device writer, volume ioctl, route and UAC1 host.

Only the kernel environment and controller callbacks are simulated. In
particular the worker sends packets independently of HAL writes. When
iso_submit simulates a simultaneous mute/write it checks that no lock
crosses the provider boundary. No phone, kernel SDK or audio output.
"""
from pathlib import Path
import os
import re
import shlex
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DEV = ROOT / "xnu/files/bsd/dev/annibale"
SOURCE = (DEV / "annibale_audio.c").read_text(encoding="utf-8")


def function(name, source=SOURCE):
    start = re.search(r"^(?:static )?(?:void|int|bool)\n" + name + r"\(", source, re.MULTILINE)
    assert start, name
    end = source.index("\n}", start.start())
    return source[start.start():end + 2]


HARNESS = r"""
#include <assert.h>
#include <errno.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/types.h>
#ifdef _WIN32
typedef unsigned long u_long;
typedef char *caddr_t;
#endif
#ifndef __unused
#define __unused __attribute__((unused))
#endif
#define ANNIBALE_AUDIO_RATE 48000
#define ANNIBALE_AUDIO_FRAME 4
#define ANNIBALE_AUDIO_CHANNELS 2
#ifdef _IOW
#undef _IOW
#endif
#define _IOW(group, number, type) (number)
/* ABI_INSERT */
static bool amp_success = true, intercept_switch;
static uint32_t amp_target;
static bool annibale_audio_amp_set_route(uint32_t);
#define SILENCE 8
#define QUIET_MS 500
#define NSEC_PER_MSEC 1000000
struct proc;
struct sysctl_oid;
struct sysctl_req { char text[320]; };
_Static_assert(sizeof(struct annibale_audio_volume) == 8, "volume ABI");
typedef uint32_t (*annibale_audio_sink_t)(const int16_t *, uint32_t);
static annibale_audio_sink_t audio_sink;
static bool local_owned;
static bool annibale_audio_reach_end_route(annibale_audio_sink_t sink) {
    assert(sink == audio_sink);
    return !local_owned;
}
static int audio_lock;
static void lck_mtx_lock(int *p) { assert(!*p); *p = 1; }
static void lck_mtx_unlock(int *p) { assert(*p == 1); *p = 0; }
static int SYSCTL_OUT(struct sysctl_req *out, const void *buf, size_t size) {
    assert(!audio_lock && size > 0 && size <= sizeof(out->text));
    memcpy(out->text, buf, size);
    assert(out->text[size - 1] == 0);
    return 0;
}
static uint64_t stretch_frames, stretch_latest, stretch_sound, stretch_lost;
static uint64_t stretch_last, stretch_first;
static uint32_t stretch_peak, volume_below, volume_generation;
static bool rec_fed, rec_mic, volume_muted, report_armed;
static void *report_call;
static uint64_t mach_absolute_time(void) { return 0; }
static void audio_record(const int16_t *s, uint32_t n) { (void)s; (void)n; }
static void clock_interval_to_deadline(unsigned t, unsigned u, uint64_t *p) {
    (void)t; (void)u; *p = 0;
}
static void thread_call_enter_delayed(void *c, uint64_t d) { (void)c; (void)d; }
#include "annibale_usb_route.inc"

/* Run the real AudioReach notifier. Only its wait queue and DSP mapping are fake. */
typedef void *event_t;
#ifndef __DEVOLATILE
#define __DEVOLATILE(type, ptr) ((type)(uintptr_t)(ptr))
#endif
static volatile uint8_t *reach_buffer;
static volatile uint32_t in_flight_mask, reach_vol_wake_gen;
static unsigned wakeups;
static void thread_wakeup(event_t event);

#define printf(...) ((void)sizeof(printf(__VA_ARGS__)))
/* PRODUCTION */
#undef printf

static void thread_wakeup(event_t event) {
    uint32_t below, generation;
    bool muted;
    assert(!audio_lock && reach_buffer && event == (void *)&in_flight_mask);
    /* The feeder can immediately observe the new generation, including on mute. */
    assert(annibale_audio_volume(&below, &muted, &generation));
    assert(generation == __atomic_load_n(&reach_vol_wake_gen, __ATOMIC_ACQUIRE));
    ++wakeups;
}

static bool connected, expect_detached;
static bool fail_open, reject, flip;
static unsigned live, alt, local_a, local_b, sends, cancel_count;
static unsigned length, rate, last_length;
static uint64_t now_ms;
static uint8_t config[112];
static _Alignas(64) uint8_t pool[ANNIBALE_UAC1_DEPTH][256];
static uint16_t pending[ANNIBALE_UAC1_DEPTH];
static struct annibale_uac1_ticket tickets[ANNIBALE_UAC1_DEPTH];
static uint8_t last_packet[196];
static const uint8_t descriptor[] = {
    9,2,100,0,2,3,0,0x80,50,
    9,4,0,0,0,1,1,0,0,
    9,0x24,1,0,1,30,0,1,1,
    12,0x24,2,129,1,1,0,2,3,0,0,0,
    9,0x24,3,2,2,3,0,129,0,
    9,4,1,0,0,1,2,0,0,
    9,4,1,1,1,1,2,0,0,
    7,0x24,1,129,1,1,0,
    11,0x24,2,1,2,2,16,1,0x80,0xbb,0,
    9,5,3,9,196,0,1,0,0,
    7,0x25,1,0,0,0,0
};
enum { FORMAT = 73, EP = 84, CS = 93 };
static void configure(unsigned hz, unsigned lock_ms, bool async) {
    length = sizeof(descriptor);
    assert(length == 100);
    memcpy(config, descriptor, length);
    config[FORMAT + 8] = (uint8_t)hz;
    config[FORMAT + 9] = (uint8_t)(hz >> 8);
    config[CS + 4] = lock_ms != 0;
    config[CS + 5] = (uint8_t)lock_ms;
    if (async) {
        const uint8_t endpoint[] = {9,5,0x84,0x11,3,0,1,3,0};
        config[61] = 2;
        config[EP + 3] = 5;
        config[EP + 8] = 0x84;
        memcpy(config + length, endpoint, sizeof(endpoint));
        length += sizeof(endpoint);
        config[2] = (uint8_t)length;
    }
    rate = hz;
}
static void volume(unsigned below, unsigned muted) {
    struct annibale_audio_volume v = { below, muted };
    unsigned before = wakeups;
    uint32_t next = volume_generation + 1;
    assert(!audio_ioctl(0, ANNIBALE_AUDIO_SET_VOLUME, (caddr_t)&v, 0, NULL));
    assert(volume_below == below && volume_muted == (muted != 0));
    assert(volume_generation == next && reach_vol_wake_gen == next);
    assert(wakeups == before + (reach_buffer != NULL));
}
static void reject_volume(int error) {
    struct annibale_audio_volume v = { 160, 1 };
    unsigned before = wakeups;
    uint32_t generation = volume_generation, below = volume_below;
    bool muted = volume_muted;
    assert(audio_ioctl(0, ANNIBALE_AUDIO_SET_VOLUME, (caddr_t)&v, 0, NULL) == error);
    assert(volume_below == below && volume_muted == muted && volume_generation == generation);
    assert(reach_vol_wake_gen == generation && wakeups == before && !audio_lock);
}
static int select_path(uint32_t route) {
    struct annibale_audio_route r = { route };
    uint32_t generation = reach_vol_wake_gen;
    int rc = audio_ioctl(0, ANNIBALE_AUDIO_SET_ROUTE, (caddr_t)&r, 0, NULL);
    assert(reach_vol_wake_gen == generation);
    return rc;
}
static bool annibale_audio_amp_set_route(uint32_t route) {
    assert(!audio_lock); /* amp transitions may themselves fetch the current gain */
    amp_target = route;
    if (intercept_switch) {
        intercept_switch = false;
        const int16_t pcm[] = { 8, 19 };
        unsigned before = local_b;
        assert(select_path(ANNIBALE_AUDIO_ROUTE_SPEAKER) == EBUSY);
        reject_volume(EBUSY);
        audio_play(pcm, 1);
        assert(local_b == before && usb_pcm.head == usb_pcm.tail);
    }
    return amp_success;
}
static uint32_t output_a(const int16_t *s, uint32_t n) {
    assert(audio_lock && s); local_a += n; return n;
}
static uint32_t output_b(const int16_t *s, uint32_t n) {
    assert(audio_lock && s); local_b += n; return n;
}
static void expect_route(const char *name, uint32_t buffered) {
    struct sysctl_req r;
    assert(!annibale_sound_route(NULL, NULL, 0, &r));
    assert(strstr(r.text, name));
    assert(usb_pcm.head - usb_pcm.tail == buffered);
}
static bool ctrl_start(void *ctx) { (void)ctx; return true; }
static void ctrl_stop(void *ctx) { (void)ctx; assert(!live); }
static uint64_t ctrl_clock(void *ctx) { (void)ctx; return now_ms; }
static uint32_t ctrl_speed(void *ctx) { (void)ctx; return 12000000; }
static int ctrl_control(void *ctx, const uint8_t setup[8], uint8_t *data,
                        size_t capacity, size_t *actual) {
    (void)ctx;
    assert(!audio_lock && connected && capacity == uac1_le16(setup + 6));
    *actual = capacity;
    if (setup[1] == 6 && setup[3] == 1) {
        assert(capacity == 18);
        memset(data, 0, capacity);
        data[0] = 18; data[1] = 1; data[17] = 1;
    } else if (setup[1] == 6 && setup[3] == 2) {
        assert(capacity == 9 || capacity == length);
        memcpy(data, config, capacity);
    } else if (setup[1] == 8) {
        assert(capacity == 1);
        data[0] = 3;
    } else {
        assert(setup[1] == 11 && setup[4] == 1 && !capacity && !data);
        if (fail_open && setup[2]) return -1;
        alt = setup[2];
    }
    return 0;
}
static bool ctrl_alloc(void *ctx, size_t n, size_t align, void **va, uint64_t *pa) {
    (void)ctx;
    assert(!audio_lock && n <= 256 && align == 64 && live < ANNIBALE_UAC1_DEPTH);
    *va = pool[live];
    *pa = 256 * live++;
    return true;
}
static void ctrl_free(void *ctx, void *va, uint64_t pa, size_t n) {
    (void)ctx; (void)n;
    assert(!audio_lock && live && va == pool[live - 1] && pa == 256 * (live - 1));
    --live;
    assert(!pending[live]);
}
static bool ctrl_reserve(void *ctx, const struct annibale_uac1_playback *p, uint64_t e) {
    (void)ctx;
    assert(!audio_lock && e && p->rate_hz == rate);
    return true;
}
static bool ctrl_release(void *ctx, uint64_t e, bool detached) {
    (void)ctx;
    /* The previous device is detached even if a new one has appeared. */
    assert(!audio_lock && e && expect_detached == detached);
    expect_detached = false;
    return true;
}
static bool ctrl_send(void *ctx, uint8_t ep, uint64_t addr, uint16_t n,
                      struct annibale_uac1_ticket ticket) {
    (void)ctx;
    assert(!audio_lock && ep == 3 && ticket.slot == usb_pcm.slot);
    assert(ticket.epoch == usb_pcm.epoch && ticket.index < live && alt == 1);
    unsigned i = ticket.index;
    assert(!pending[i] && addr == i * 256 && n <= sizeof(last_packet));
    ++sends;
    last_length = n;
    memcpy(last_packet, pool[i], n);
    if (flip) {
        /* Interleave the producer at the exact handoff to DMA. */
        flip = false;
        volume(0, 1);
        volume(0, 0);
        int16_t replacement[] = { 123, -456 };
        audio_play(replacement, 1);
    }
    if (reject) return false;
    pending[i] = n;
    tickets[i] = ticket;
    return true;
}
static void ctrl_cancel(void *ctx, uint8_t ep, struct annibale_uac1_ticket ticket) {
    (void)ctx;
    assert(!audio_lock && ep == 3 && pending[ticket.index]);
    ++cancel_count;
}
static void complete(unsigned i, bool ok) {
    unsigned n = pending[i];
    assert(n);
    pending[i] = 0;
    assert(annibale_usb_host_audio_complete(tickets[i], ok, ok ? n : 0));
}
static int16_t sample(unsigned i) {
    assert(2 * i + 1 < last_length);
    return (int16_t)uac1_le16(last_packet + 2 * i);
}
static void silent(void) {
    for (unsigned i = 0; i < last_length; ++i) assert(!last_packet[i]);
}
static void one(void) { assert(annibale_usb_route_submit()); complete(0, true); }
static void close_stream(void) {
    annibale_usb_route_detach();
    assert(annibale_usb_host_stop_audio() && !live);
    expect_route("sink=local", 0);
}
static void check_gain(void) {
    for (unsigned i = 0; i < 1024; ++i) {
        double exact = pow(10.0, -(double)i / 160.0) * ANNIBALE_USB_UNITY;
        assert(fabs(exact - usb_pcm_gain(i)) <= 3.0);
    }
    assert(!usb_pcm_gain(UINT32_MAX));
    puts("volume: all 1024 Q30 attenuation settings, out-of-range clamp OK");
}
static void check_switch(void) {
    const int16_t f[] = { INT16_MAX, INT16_MIN, 1234, -1234 };
    expect_route("sink=none", 0);
    annibale_audio_set_sink("A", output_a);
    assert(!annibale_usb_route_attach());
    audio_play(f, 2);
    assert(local_a == 2);
    connected = true;
    annibale_usb_host_port_event(true, 1);
    configure(48000, 0, false);
    fail_open = true;
    assert(!annibale_usb_route_attach() && !live && !alt);
    audio_play(f, 2);
    assert(local_a == 4);
    fail_open = false;
    assert(annibale_usb_route_attach() && annibale_usb_route_attach());
    audio_play(f, 2);
    expect_route("sink=usb", 0);
    one(); silent(); /* no HAL volume set yet */
    volume(0, 0); /* before the feeder maps its buffer: publish, but no event */
    assert(wakeups == 0);
    static uint8_t mapped;
    reach_buffer = &mapped;
    volume(0, 0); /* same setting is still a new HAL generation */
    assert(wakeups == 1);
    uint32_t consumed = 99;
    assert(!annibale_usb_host_audio_submit_level(1, f, 2, ANNIBALE_USB_UNITY + 1, &consumed));
    assert(!consumed);
    audio_play(f, 2);
    annibale_audio_set_sink("B", output_b);
    expect_route("sink=usb", 2);
    reject = true;
    assert(!annibale_usb_route_submit() && usb_pcm.slot == 1);
    expect_route("sink=usb", 2);
    reject = false;
    one();
    assert(sample(0) == INT16_MAX && sample(1) == INT16_MIN && sample(2) == 1234 && sample(3) == -1234);
    for (unsigned i = 4; i < 96; ++i) assert(!sample(i));
    audio_play(f, 2);
    volume(8 * 20, 0);
    one();
    assert(sample(0) == 3277 && sample(1) == -3277 && sample(2) == 123 && sample(3) == -123);
    audio_play(f, 2);
    volume(0, 1);
    audio_play(f, 2);
    volume(0, 0);
    one(); silent();
    audio_play(f, 2);
    flip = true;
    one();
    expect_route("sink=usb", 1);
    one();
    assert(sample(0) == 123 && sample(1) == -456);
    assert(!local_b && local_a == 4);
    close_stream();
    audio_play(f, 2);
    assert(local_b == 2);
    puts("route: open failure, registered fallback, mute, volume, retry and interleaved write OK");
}
static void check_receiver(void) {
    const int16_t pcm[] = { 5332, -2134, 321, -456 };
    const uint32_t receiver = ANNIBALE_AUDIO_ROUTE_RECEIVER;
    const uint32_t media = ANNIBALE_AUDIO_ROUTE_SPEAKER;
    unsigned before = local_b;
    configure(48000, 0, false);
    assert(annibale_usb_route_attach());
    volume(0, 0);
    audio_play(pcm, 2);
    expect_route("sink=usb", 2);
    assert(select_path(999) == EINVAL);
    expect_route("sink=usb", 2);
    assert(select_path(media) == 0);
    expect_route("sink=usb", 2); /* duplicate route preserves pending media */
    assert(select_path(receiver) == 0 && amp_target == receiver);
    expect_route("sink=receiver", 0);
    volume(3, 0);
    audio_play(pcm, 2);
    one(); silent();
    assert(local_b == before + 2);
    /* A DAC attached mid-call must not take over a receiver stream. */
    annibale_usb_route_detach();
    assert(annibale_usb_host_stop_audio() && !live);
    assert(annibale_usb_route_attach());
    expect_route("sink=receiver", 0);
    audio_play(pcm, 2);
    one(); silent();
    assert(local_b == before + 4);
    local_owned = true;
    assert(select_path(media) == EBUSY && amp_target == receiver);
    expect_route("sink=blocked", 0);
    audio_play(pcm, 2);
    one(); silent();
    assert(local_b == before + 4);
    local_owned = false;
    amp_success = false;
    intercept_switch = true;
    assert(select_path(media) == EIO);
    expect_route("sink=blocked", 0);
    reject_volume(EIO);
    audio_play(pcm, 2);
    one(); silent();
    assert(local_b == before + 4);
    amp_success = true;
    assert(select_path(media) == 0 && amp_target == media);
    audio_play(pcm, 2);
    one(); silent(); /* do not inherit the receiver's gain */
    volume(0, 0);
    audio_play(pcm, 2);
    one();
    assert(sample(0) == 5332 && sample(1) == -2134);
    close_stream();
    puts("route: receiver, mid-call hotplug, switch failure and independent gain OK");
    puts("AudioReach: volume publication, mapped wake and rejected switches OK");
}
static void check_fifo(void) {
    configure(48000, 2, false);
    assert(annibale_usb_route_attach());
    int16_t data[1024 * 2];
    usb_pcm.head = usb_pcm.tail = UINT32_MAX - 200;
    for (unsigned i = 0; i < 5; ++i) {
        for (unsigned j = 0; j < 2048; ++j) data[j] = (int16_t)(2048 * i + j);
        audio_play(data, 1024);
    }
    expect_route("sink=usb", 4096);
    assert(usb_pcm.dropped == 1024 && stretch_lost == 1024 && local_b == 2);
    one(); silent(); one(); silent();
    expect_route("sink=usb", 4096);
    unsigned frames = 0;
    while (frames < 4096) {
        one();
        for (unsigned j = 0; j < 96; ++j) {
            unsigned value = 2 * frames + j;
            assert(sample(j) == (int16_t)(value < 8192 ? value : 0));
        }
        frames += 48;
    }
    expect_route("sink=usb", 0);
    for (unsigned i = 0; i < ANNIBALE_UAC1_DEPTH; ++i) assert(annibale_usb_route_submit());
    unsigned before = sends;
    audio_play(data, 128);
    assert(!annibale_usb_route_submit() && sends == before);
    expect_route("sink=usb", 128);
    complete(4, true);
    assert(annibale_usb_route_submit() && sample(0) == 8192);
    expect_route("sink=usb", 80);
    annibale_usb_host_signal(false, 1);
    assert(!annibale_usb_route_submit());
    expect_route("sink=usb", 80);
    annibale_usb_host_signal(true, 1);
    connected = false;
    expect_detached = true;
    annibale_usb_host_port_event(false, 1);
    assert(!annibale_usb_route_submit());
    assert(cancel_count == ANNIBALE_UAC1_DEPTH && live);
    expect_route("sink=local", 0);
    audio_play(data, 10);
    assert(local_b == 12);
    connected = true;
    annibale_usb_host_port_event(true, 1);
    assert(!annibale_usb_route_attach());
    for (unsigned i = ANNIBALE_UAC1_DEPTH; i; --i) complete(i - 1, false);
    annibale_usb_host_poll();
    assert(!expect_detached);
    assert(annibale_usb_route_attach());
    one(); silent();
    close_stream();
    puts("FIFO: overflow, counter wrap, clock lock, full DMA, bounce, delayed replug and old PCM purge OK");
}
static void check_feedback(void) {
    configure(48000, 0, true);
    assert(annibale_usb_route_attach());
    int16_t data[192] = { 987, -654 };
    audio_play(data, 96);
    assert(!annibale_usb_route_submit());
    expect_route("sink=usb", 96);
    const uint8_t feedback[3] = {0, 0x10, 0x0c};
    assert(annibale_usb_host_audio_feedback(usb_pcm.epoch, 0, 0x84, feedback, 3));
    one();
    expect_route("sink=usb", 48);
    one();
    /* Feedback conversion adds 64 source frames of delay. */
    assert(sample(2 * 16) > 500 && sample(2 * 16 + 1) < -300);
    one(); one();
    assert(last_length == 196);
    audio_play(data, 96);
    assert(annibale_usb_route_submit());
    complete(0, false);
    assert(!annibale_usb_route_submit());
    expect_route("sink=local", 0);
    close_stream();
    puts("feedback: unavailable, variable packet, transfer failure and fallback OK");
}
static void check_foreign_stream(void) {
    configure(48000, 0, false);
    assert(annibale_usb_route_attach());
    const int16_t data[] = { 555, -555 };
    audio_play(data, 1);
    uint64_t previous = usb_pcm.epoch;
    /* Mimic an external stop/start between worker calls. A new client
     * owns this stream, even though the same peripheral is attached. */
    assert(annibale_usb_host_stop_audio());
    assert(annibale_usb_host_start_audio(config, length, 12000000, 48000));
    uint64_t next = annibale_usb_host_stream_epoch();
    assert(next && next != previous);
    assert(!annibale_usb_route_attach());
    expect_route("sink=local", 0);
    assert(!annibale_usb_route_submit());
    assert(annibale_usb_host_stream_epoch() == next && alt == 1);
    unsigned before = local_b;
    audio_play(data, 1);
    assert(local_b == before + 1);
    close_stream();
    puts("ownership: stale route purged, foreign stream preserved OK");
}
static void check_filter(void) {
    configure(44100, 0, false);
    assert(annibale_usb_route_attach());
    int16_t pcm[480 * 2];
    for (unsigned i = 0; i < 480; ++i) { pcm[i * 2] = 9000; pcm[i * 2 + 1] = -9000; }
    audio_play(pcm, 480);
    one(); one();
    assert(sample(84) != 0);
    /* No worker call between mute and unmute. The old tail must be gone. */
    volume(0, 1);
    volume(0, 0);
    one(); silent();
    audio_play(pcm, 480);
    for (unsigned i = 3; i < 10; ++i) one();
    assert(last_length == 180 && sample(0) == 9000 && sample(1) == -9000);
    uint32_t left = usb_pcm.head - usb_pcm.tail;
    assert(left == 480u - (480u - 3u * 44u * 160u / 147u));
    volume(160, 0);
    one();
    assert(sample(0) == 900 && sample(1) == -900);
    volume(0, 0);
    close_stream();
    puts("44.1 kHz: FIR mute purge, fractional phase preservation and post-converter gain OK");
}
static void check_drift(unsigned hz, int ppm) {
    enum { MS = 12000, PADDING = 960 };
    configure(hz, 0, true);
    assert(annibale_usb_route_attach());
    int16_t pcm[PADDING * 2];
    for (unsigned i = 0; i < PADDING; ++i) {
        pcm[i * 2] = 7000;
        pcm[i * 2 + 1] = -7000;
    }
    uint64_t dropped = usb_pcm.dropped, sent = usb_pcm.submitted;
    audio_play(pcm, PADDING);
    uint32_t step = (uint32_t)((uint64_t)hz * 16384 * (1000000 + ppm) / 1000000000);
    uint8_t feedback[3] = { (uint8_t)step, (uint8_t)(step >> 8), (uint8_t)(step >> 16) };
    uint64_t output = 0;
    for (unsigned i = 0; i < MS; ++i) {
        if (!(i & 7)) assert(annibale_usb_host_audio_feedback(usb_pcm.epoch, i, 0x84, feedback, 3));
        if (!(i % 10)) audio_play(pcm, 480);
        one();
        output += last_length / 4;
        if (i > 4) {
            for (unsigned j = 0; j < last_length / 2; j += 2) {
                assert(sample(j) == 7000 && sample(j + 1) == -7000);
            }
        }
    }
    assert(output == (uint64_t)step * MS / 16384);
    assert(usb_pcm.head - usb_pcm.tail == PADDING && usb_pcm.dropped == dropped);
    assert(usb_pcm.submitted - sent == 48 * MS);
    printf("drift: %u Hz, %+d ppm, 12 s, 576000 source frames, FIFO unchanged, no drops OK\n", hz, ppm);
    close_stream();
}

/* Compare a 1 kHz stereo tone against an independent floating-point
 * time axis; exercise both signs of a changing clock correction, retries
 * and the sample-phase wrap across 1 ms boundaries. */
static void check_tone(unsigned hz) {
    configure(hz, 0, true);
    assert(annibale_usb_route_attach());
    const double period = 6.28318530717958647692 / 48.0;
    uint32_t step = 0;
    double edge = 0, peak = 0;
    unsigned rejected = 0;
    for (unsigned ms = 0; ms < 512; ++ms) {
        if (!(ms & 7)) {
            unsigned scale = 991000 + ((ms * 237u) % 18001u);
            step = (uint32_t)((uint64_t)hz * 16384 * scale / 1000000000);
            uint8_t fb[3] = { (uint8_t)step, (uint8_t)(step >> 8), (uint8_t)(step >> 16) };
            assert(annibale_usb_host_audio_feedback(usb_pcm.epoch, ms, 0x84, fb, 3));
        }
        int16_t data[96];
        for (unsigned i = 0; i < 48; ++i) {
            data[2 * i] = (int16_t)lround(12000.0 * sin(i * period));
            data[2 * i + 1] = (int16_t)lround(12000.0 * cos(i * period));
        }
        audio_play(data, 48);
        if (ms % 31 == 7) {
            reject = true;
            assert(!annibale_usb_route_submit());
            reject = false;
            expect_route("sink=usb", 48);
            uint8_t first[196];
            unsigned bytes = last_length;
            memcpy(first, last_packet, bytes);
            one();
            assert(last_length == bytes && !memcmp(first, last_packet, bytes));
            ++rejected;
        } else {
            one();
        }
        double end = edge + step / 16384.0;
        unsigned outputs = (unsigned)end - (unsigned)edge;
        assert(last_length == outputs * 4 && usb_pcm.head == usb_pcm.tail);
        if (ms >= 4) {
            for (unsigned j = 0; j < outputs; ++j) {
                double position = ((unsigned)edge + j + 1.0 - edge) / (end - edge);
                double angle = period * (48.0 * position - 65.0);
                double a = fabs(sample(2 * j) - 12000.0 * sin(angle));
                double b = fabs(sample(2 * j + 1) - 12000.0 * cos(angle));
                if (a > peak) peak = a;
                if (b > peak) peak = b;
            }
        }
        edge = end;
    }
    printf("tone: %u Hz sink, peak error %.3f / 12000, %u retries\n", hz, peak, rejected);
    assert(peak < 16 && rejected);
    close_stream();
}

int main(void) {
    struct annibale_usb_host_controller provider = {
        .start = ctrl_start, .stop = ctrl_stop, .now_ms = ctrl_clock,
        .bus_bps = ctrl_speed, .control = ctrl_control, .reserve = ctrl_reserve,
        .release = ctrl_release, .iso_submit = ctrl_send, .iso_cancel = ctrl_cancel,
        .dma_alloc = ctrl_alloc, .dma_free = ctrl_free,
    };
    assert(annibale_usb_host_set_controller(&provider) && annibale_usb_host_init());
    check_gain();
    check_switch();
    check_fifo();
    check_feedback();
    check_foreign_stream();
    check_filter();
    for (unsigned i = 0; i < 2; ++i) {
        unsigned rate_hz = i ? 48000 : 44100;
        check_drift(rate_hz, 9000);
        check_drift(rate_hz, -9000);
        check_tone(rate_hz);
    }
    check_receiver();
    assert(annibale_usb_host_shutdown());
    return 0;
}
"""


def main():
    assert '#include "annibale_usb_route.inc"' in SOURCE
    route = SOURCE[SOURCE.index("enum audio_pcm_path {"):SOURCE.index("static uint8_t *rec_base;")]
    reach = (DEV / "annibale_audio_reach.c").read_text(encoding="utf-8")
    production = route + function("annibale_audio_reach_wake", reach) + "\n"
    production += "\n".join(function(name) for name in (
        "annibale_sound_route", "audio_play", "annibale_audio_set_sink", "audio_ioctl",
        "annibale_audio_volume",
    ))
    with tempfile.TemporaryDirectory(prefix="usb-route-") as temp:
        source = Path(temp) / "test.c"
        binary = Path(temp) / ("test.exe" if os.name == "nt" else "test")
        abi = (DEV.parents[1] / "sys/annibale_audio.h").read_text(encoding="utf-8")
        start = abi.index("struct annibale_audio_volume {")
        end = abi.index("\n", abi.index("#define ANNIBALE_AUDIO_SET_ROUTE", start))
        harness = HARNESS.replace("/* ABI_INSERT */", abi[start:end])
        source.write_text(harness.replace("/* PRODUCTION */", production), encoding="utf-8")
        cc = os.environ.get("CC", "gcc")
        compiler = [cc] if os.name == "nt" and Path(cc).is_file() else shlex.split(cc)
        subprocess.run([*compiler, "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-O2",
                        "-I", str(DEV), str(source), str(DEV / "annibale_usb_host.c"),
                        "-lm", "-o", str(binary)], check=True)
        subprocess.run([str(binary)], timeout=60, check=True)


if __name__ == "__main__":
    main()
