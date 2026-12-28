#!/usr/bin/env python3
"""Offline lifecycle test for the generic K90 USB host boundary.

The controller callbacks are test doubles. This covers state transitions and
ordering without claiming a real xHCI/DWC3 implementation or device support.
"""
from pathlib import Path
import os
import shlex
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
HOST = ROOT / "xnu/files/bsd/dev/annibale/annibale_usb_host.c"
INCLUDE = HOST.parent

SOURCE = r"""
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "annibale_usb_host.h"

#ifndef enqueue
#error "USB headers must preserve the kernel queue macro"
#endif

/* Kernel clients must still see the queue API after including USB. */
static void check_kernel_queue(void) {
    struct test_kern_queue queue = { 0 };
    int element;
    enqueue(&queue, &element);
    assert(queue.tail == &element);
}

/* The board's existing computer-link probe is separate from the host port. */
bool annibale_usb_host_attached(uint32_t *link) { *link = 0; return false; }

enum { FS = 12000000, DEPTH = ANNIBALE_UAC1_DEPTH };
static uint8_t config[] = {
    9, 2, 103, 0, 2, 3, 0, 0x80, 50,
    9, 4, 0, 0, 0, 1, 1, 0, 0,
    9, 0x24, 1, 0, 1, 30, 0, 1, 1,
    12, 0x24, 2, 129, 1, 1, 0, 2, 3, 0, 0, 0,
    9, 0x24, 3, 2, 2, 3, 0, 129, 0,
    9, 4, 1, 0, 0, 1, 2, 0, 0,
    9, 4, 1, 1, 1, 1, 2, 0, 0,
    7, 0x24, 1, 129, 1, 1, 0,
    14, 0x24, 2, 1, 2, 2, 16, 2, 0x44, 0xac, 0, 0x80, 0xbb, 0,
    9, 5, 3, 9, 196, 0, 1, 0, 0,
    7, 0x25, 1, 1, 0, 0, 0,
};
static uint64_t now, epoch;
static uint32_t speed = FS;
static unsigned starts, stops, live, controls, cancels, fail_at = DEPTH;
static bool connected, alias_dma, reject, hold_feedback, reset_error, short_reply, changed;
static bool reserved, busy[DEPTH];
static struct annibale_uac1_ticket tickets[DEPTH];
static _Alignas(64) uint8_t pool[DEPTH][256];

static bool start(void *ctx) { (void)ctx; ++starts; return true; }
static void stop(void *ctx) { (void)ctx; assert(!live && !reserved); ++stops; }
static uint64_t clock_ms(void *ctx) { (void)ctx; return now; }
static bool status(void *ctx, bool *out, uint32_t *link) {
    (void)ctx; *out = connected; *link = 1; return true;
}
static uint32_t rate(void *ctx) { (void)ctx; return speed; }
static int control(void *ctx, const uint8_t setup[8], uint8_t *data,
                   size_t capacity, size_t *actual) {
    (void)ctx;
    assert(connected && capacity == uac1_le16(setup + 6));
    ++controls;
    *actual = capacity;
    if (setup[1] == 6 && setup[3] == 1) {
        assert(capacity == 18);
        memset(data, 0, 18);
        data[0] = 18; data[1] = 1; data[17] = 1;
        if (short_reply) *actual = 17;
    } else if (setup[1] == 6 && setup[3] == 2) {
        assert(capacity == 9 || capacity == sizeof(config));
        memcpy(data, config, capacity);
        if (changed && capacity != 9) ++data[8];
    } else if (setup[1] == 8) {
        assert(capacity == 1); data[0] = 3;
    } else if (setup[1] == 11) {
        assert(!data && !capacity && setup[4] == 1);
        if (!setup[2] && reset_error) return -1;
    } else {
        assert(capacity == 3);
        if (setup[0] == 0xa2) {
            data[0] = 0x80; data[1] = 0xbb; data[2] = 0;
        } else {
            assert(setup[0] == 0x22 && uac1_le24(data) == 48000);
        }
    }
    return 0;
}

static bool alloc_dma(void *ctx, size_t bytes, size_t align, void **va, uint64_t *dma) {
    (void)ctx;
    assert(bytes == 256 && align == 64 && live < DEPTH);
    if (live == fail_at) return false;
    *va = pool[live];
    *dma = alias_dma ? 0 : 256 * live;
    ++live;
    return true;
}
static void free_dma(void *ctx, void *va, uint64_t dma, size_t bytes) {
    (void)ctx; (void)dma;
    assert(!reserved && live && va == pool[live-1] && bytes == 256);
    assert(!busy[live-1]);
    --live;
}
static bool reserve(void *ctx, const struct annibale_uac1_playback *plan, uint64_t id) {
    (void)ctx;
    assert(!reserved && live == DEPTH && plan->endpoint == 3 && id > epoch);
    epoch = id;
    reserved = true;
    return true;
}
static bool release(void *ctx, uint64_t id, bool detached) {
    (void)ctx;
    assert(reserved && epoch == id && live == DEPTH);
    for (unsigned i = 0; i < DEPTH; ++i) assert(!busy[i]);
    if (hold_feedback) return false;
    (void)detached;
    reserved = false;
    return true;
}
static bool send_iso(void *ctx, uint8_t ep, uint64_t dma, uint16_t bytes,
                     struct annibale_uac1_ticket t) {
    (void)ctx;
    assert(ep == 3 && t.epoch == epoch && reserved && t.index < DEPTH);
    assert(!busy[t.index] && dma == 256 * t.index && bytes == 192);
    assert(pool[t.index][0] == 0x34 && pool[t.index][1] == 0x12);
    if (reject) return false;
    busy[t.index] = true; tickets[t.index] = t;
    return true;
}
static void cancel(void *ctx, uint8_t ep, struct annibale_uac1_ticket t) {
    (void)ctx;
    assert(ep == 3 && t.epoch == epoch && busy[t.index] && tickets[t.index].slot == t.slot);
    ++cancels;
}
static void complete(unsigned i, bool success) {
    assert(busy[i]);
    busy[i] = false;
    assert(annibale_usb_host_audio_complete(tickets[i], success, success ? 192 : 0));
    assert(!annibale_usb_host_audio_complete(tickets[i], success, 192));
}
static bool open_stream(void) {
    return annibale_usb_host_start_audio(config, sizeof(config), FS, 48000);
}
static void submit(unsigned slot, bool expected) {
    int16_t pcm[96] = { 0x1234 };
    uint32_t used = 999;
    assert(annibale_usb_host_audio_submit(slot, pcm, 48, &used) == expected);
    assert(used == (expected ? 48u : 0u));
}

int main(void) {
    check_kernel_queue();
    struct annibale_usb_host_controller c = {
        .start = start, .stop = stop, .now_ms = clock_ms, .port_status = status,
        .bus_bps = rate, .control = control, .reserve = reserve, .release = release,
        .iso_submit = send_iso, .iso_cancel = cancel, .dma_alloc = alloc_dma, .dma_free = free_dma,
    };
    assert(annibale_usb_host_set_controller(&c));
    assert(annibale_usb_host_init() && starts == 1);
    connected = true;
    annibale_usb_host_poll();
    now = 99;
    annibale_usb_host_poll();
    assert(!annibale_usb_host_device_attached());
    now = 100;
    annibale_usb_host_poll();
    assert(annibale_usb_host_device_attached());
    uint64_t port_id = annibale_usb_host_epoch();
    connected = false;
    annibale_usb_host_signal(false, 0);
    now = 199;
    annibale_usb_host_poll();
    assert(annibale_usb_host_device_attached());
    connected = true;
    now = 200;
    annibale_usb_host_poll();
    assert(annibale_usb_host_get_state() == ANNIBALE_USB_HOST_ATTACHED);
    assert(annibale_usb_host_epoch() == port_id);
    connected = false;
    annibale_usb_host_poll();
    now += 100;
    annibale_usb_host_poll();
    assert(!annibale_usb_host_device_attached() && stops == 0);
    connected = true;
    now = UINT64_MAX - 50;
    annibale_usb_host_poll();
    now += 99;
    annibale_usb_host_poll();
    assert(!annibale_usb_host_device_attached());
    ++now;
    annibale_usb_host_poll();
    assert(annibale_usb_host_device_attached());
    puts("hotplug: bounce, 100 ms, counter wrap and port generation OK");

    uint8_t buffer[sizeof(config)];
    uint32_t bps;
    size_t length;
    assert(!annibale_usb_host_enumerate(buffer, sizeof(buffer)-1, &length, &bps));
    speed = 480000000;
    assert(!annibale_usb_host_enumerate(buffer, sizeof(buffer), &length, &bps));
    speed = FS; short_reply = true;
    assert(!annibale_usb_host_enumerate(buffer, sizeof(buffer), &length, &bps));
    short_reply = false; changed = true;
    assert(!annibale_usb_host_enumerate(buffer, sizeof(buffer), &length, &bps));
    assert(!length && !bps);
    changed = false;
    assert(annibale_usb_host_enumerate(buffer, sizeof(buffer), &length, &bps));
    assert(length == sizeof(config) && bps == FS && !memcmp(config, buffer, length));
    assert(!annibale_usb_host_start_audio(buffer, length, bps, 44100));
    for (fail_at = 0; fail_at < DEPTH; ++fail_at) assert(!open_stream() && !live);
    alias_dma = true;
    assert(!open_stream() && !live);
    alias_dma = false;
    puts("enumeration: speed, size, short reply, header change and 8 DMA rollback points OK");

    assert(annibale_usb_host_stream_epoch() == 0);
    assert(open_stream());
    assert(annibale_usb_host_stream_epoch() == epoch);
    annibale_usb_host_signal(false, 0);
    assert(annibale_usb_host_get_state() == ANNIBALE_USB_HOST_DEBOUNCE);
    assert(annibale_usb_host_stream_epoch() == epoch);
    annibale_usb_host_signal(true, 1);
    assert(!annibale_usb_host_set_controller(NULL));
    reject = true;
    submit(0, false);
    reject = false;
    for (unsigned i = 0; i < DEPTH; ++i) submit(i, true);
    submit(DEPTH, false);
    struct annibale_uac1_ticket old = tickets[0];
    unsigned before = controls;
    connected = false;
    annibale_usb_host_port_event(false, 0);
    assert(cancels == DEPTH && live == DEPTH && !annibale_usb_host_device_attached());
    assert(annibale_usb_host_stream_epoch() == 0);
    assert(!annibale_usb_host_stop_audio() && cancels == DEPTH);
    connected = true;
    annibale_usb_host_port_event(true, 1);
    assert(!open_stream());
    for (unsigned i = DEPTH; i > 0; --i) {
        annibale_usb_host_poll();
        assert(live == DEPTH);
        complete(i-1, false);
    }
    hold_feedback = true;
    annibale_usb_host_poll();
    assert(live == DEPTH && controls == before);
    hold_feedback = false;
    annibale_usb_host_poll();
    assert(!live && controls == before && annibale_usb_host_device_attached());
    assert(open_stream());
    submit(0, true);
    assert(annibale_usb_host_stream_epoch() == epoch && epoch > old.epoch);
    assert(!annibale_usb_host_audio_complete(old, true, 192));
    complete(0, true);
    reset_error = true;
    assert(!annibale_usb_host_stop_audio());
    assert(live == DEPTH && !open_stream());
    reset_error = false;
    assert(annibale_usb_host_stop_audio() && !live);
    assert(open_stream());
    submit(0, true);
    assert(!annibale_usb_host_shutdown() && !stops && live == DEPTH);
    complete(0, false);
    assert(annibale_usb_host_shutdown() && !live && stops == 1);
    assert(annibale_usb_host_shutdown() && stops == 1);
    puts("DMA: delayed cancellation, feedback drain, reattach, stale ticket, reset retry and shutdown OK");
    return 0;
}
"""

with tempfile.TemporaryDirectory(prefix="annibale-usb-host-") as temp:
    directory = Path(temp)
    source = directory / "host.c"
    binary = directory / "host-test"
    source.write_text(SOURCE, encoding="utf-8")
    compiler = shlex.split(os.environ.get("CC", "gcc"))
    flags = ["-std=c11", "-Wall", "-Wextra", "-Werror", "-I", str(INCLUDE)]
    fixture = Path(__file__).with_name("annibale-usb-queue-kern.fixture.h")
    # Keep the ordinary include path buildable even without the XNU macros.
    subprocess.run(compiler + flags + ["-fsyntax-only", str(HOST)], check=True)
    subprocess.run(compiler + flags + ["-include", str(fixture), str(source),
                                       str(HOST), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
