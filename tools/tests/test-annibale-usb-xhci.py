#!/usr/bin/env python3
"""Exercise the production controller, host, mixer and route against fake MMIO.

The test HC walks command, transfer and event rings using IOVAs from xHCI
registers and endpoint contexts, not the driver's private layout. It never
talks to hardware. Firmware handoff, SMMU setup and PHY/VBUS are board work.
"""
from pathlib import Path
import os
import shlex
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
INCLUDE = ROOT / "xnu/files/bsd/dev/annibale"

SOURCE = r"""
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "annibale_usb_xhci.h"

#define ANNIBALE_AUDIO_RATE 48000u
#define ANNIBALE_AUDIO_CHANNELS 2u
#define ANNIBALE_AUDIO_FRAME 4u
static int audio_lock;
static void lck_mtx_lock(int *lock) { assert(!*lock); *lock = 1; }
static void lck_mtx_unlock(int *lock) { assert(*lock); *lock = 0; }
#include "annibale_usb_route.inc"

enum {
    OP = 0x40, STATUS = OP + 4, PORT = OP + 0x400, RUN = 0x800, BELL = 0x900,
    PP = 1u << 9, CSC = 1u << 17, PRC = 1u << 21, CONNECT = 1, ENABLE = 2,
    SUCCESS = 1, SHORT = 13, OUT_DCI = 6, IN_DCI = 9
};
#define BASE 0x91800000u
#define REG(r) hc.regs[(r)/4u]
#define KIND(f) (((f) >> 10) & 63u)
#define STREAM ANNIBALE_USB_XHCI_STREAM
#define HELD ANNIBALE_USB_XHCI_HELD
#define IDLE ANNIBALE_USB_XHCI_IDLE
#define BLOCKED ANNIBALE_USB_XHCI_UNSUPPORTED
#define OFF ANNIBALE_USB_XHCI_OFF
#define DEBOUNCE ANNIBALE_USB_XHCI_DEBOUNCE

static _Alignas(4096) uint32_t memory[65536 / 4];
static const uint8_t full_config[] = {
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
    9, 5, 0x84, 0x11, 3, 0, 1, 2, 0
};
struct ring { uint32_t address, cycle; };
struct transfer { uint32_t trb, buffer, len; };
struct queue { struct transfer items[16]; unsigned head, count; };
struct test_hc {
    uint32_t regs[0x1000/4];
    uint8_t config[sizeof(full_config)];
    bool usable, stuck, reset_stuck, silent, short_data, lost, drift, bad_command;
    bool alt, active, fake_high_speed, no_feedback, unavailable, ready;
    unsigned reads, writes, barriers, doorbells, resets, stride, commands;
    unsigned descriptors, configs, blocks, frames, packets, wraps, links, nonzero;
    uint32_t events, event_count, event_cycle, cursor;
    struct ring command, ep0, out, in;
    struct queue pending[2];
    uint64_t now;
} hc;

static uint32_t *map(uint32_t address, size_t bytes) {
    assert(address >= BASE && bytes && bytes <= sizeof(memory));
    assert((address & 3u) == 0 && (size_t)(address - BASE) <= sizeof(memory) - bytes);
    return memory + (address - BASE) / 4;
}
static void post(uint32_t addr, unsigned cc, uint32_t left, unsigned type, unsigned dci) {
    uint32_t *e = map(hc.events + hc.cursor * 16u, 16);
    assert((e[3] & 1u) != hc.event_cycle);
    e[0] = addr; e[1] = 0; e[2] = (cc << 24) | left;
    e[3] = (1u << 24) | (dci << 16) | (type << 10) | hc.event_cycle;
    if (++hc.cursor == hc.event_count) {
        hc.cursor = 0;
        hc.event_cycle ^= 1u;
        ++hc.wraps;
    }
}
static uint32_t *next(struct ring *ring, unsigned kind, uint32_t *address) {
    uint32_t *trb = map(ring->address, 16);
    if (KIND(trb[3]) == 6) {
        assert(!trb[1] && (trb[3] & 3u) == (2u | ring->cycle));
        ring->address = trb[0];
        ring->cycle ^= 1u;
        ++hc.links;
        trb = map(ring->address, 16);
    }
    assert((trb[3] & 1u) == ring->cycle && KIND(trb[3]) == kind);
    *address = ring->address;
    ring->address += 16;
    return trb;
}
static struct ring pipe_context(uint32_t *ctx, unsigned type, unsigned mps) {
    assert(((ctx[1] >> 3) & 7u) == type && (ctx[1] >> 16) == mps);
    assert(ctx[2] & 1u);
    assert(!(ctx[2] & 14u) && !ctx[3]);
    if (type == 4) {
        assert((ctx[1] & 6u) == 6u && ctx[4] == 8);
    } else {
        assert(!(ctx[1] & 6u) && ctx[0] == (3u << 16));
        assert(ctx[4] == ((mps << 16) | mps));
    }
    return (struct ring){ ctx[2] & ~15u, 1 };
}
static void command(void) {
    static const unsigned types[] = { 9, 11, 13, 12 };
    uint32_t at;
    assert(hc.commands < 4);
    unsigned kind = types[hc.commands++];
    uint32_t *trb = next(&hc.command, kind, &at);
    assert(!trb[1] && (trb[3] >> 24) == (kind == 9 ? 0u : 1u));
    if (kind == 9) {
        assert(!trb[0] && ((trb[3] >> 16) & 31u) == 4);
    } else {
        uint32_t *in = map(trb[0], hc.stride * 33);
        uint32_t *slot = in + hc.stride / 4;
        uint32_t *ep0 = in + 2 * hc.stride / 4;
        if (kind != 13) {
            assert(slot[1] == 1u << 16 && ((slot[0] >> 20) & 15u) == 1);
        }
        if (kind == 11) {
            assert(in[1] == 3 && (slot[0] >> 27) == 1);
            hc.ep0 = pipe_context(ep0, 4, 8);
        } else if (kind == 13) {
            assert(in[1] == 2 && ep0[1] >> 16 == 64);
        } else {
            bool in_pipe = hc.config[2] == 112;
            assert((slot[0] >> 27) == (in_pipe ? IN_DCI : OUT_DCI));
            assert(in[1] == (1u | (1u << OUT_DCI) | (in_pipe ? 1u << IN_DCI : 0)));
            hc.out = pipe_context(in + (OUT_DCI + 1) * hc.stride / 4, 1, 196);
            if (in_pipe) hc.in = pipe_context(in + (IN_DCI + 1) * hc.stride / 4, 5, 3);
        }
    }
    if (!hc.silent) post(at, hc.bad_command ? 8 : SUCCESS, 0, 33, 0);
}
static void control(void) {
    uint32_t at, data_at = 0;
    uint32_t *trb = next(&hc.ep0, 2, &at);
    uint8_t *request = (uint8_t *)trb;
    uint16_t n = uac1_le16(request + 6);
    bool input = (request[0] & 128u) != 0;
    assert((trb[3] & 64u) && trb[2] == 8);
    assert(((trb[3] >> 16) & 3u) == (n ? (input ? 3u : 2u) : 0u));
    uint8_t *buf = NULL;
    if (n) {
        uint32_t *d = next(&hc.ep0, 3, &data_at);
        assert(!(d[1]) && (d[2] & 0x1ffffu) == n);
        assert(((d[3] >> 16) & 1u) == input);
        assert(!input || (d[3] & 4u));
        buf = (uint8_t *)map(d[0], n);
    }
    uint32_t *end = next(&hc.ep0, 4, &at);
    assert((end[3] & 32u) && ((end[3] >> 16) & 1u) == (!n || !input));
    if (request[1] == 6 && request[3] == 1) {
        const uint8_t device[18] = { 18, 1, 0, 2, 0, 0, 0, 64, [17] = 1 };
        assert(n == 8 || n == 18);
        memcpy(buf, device, n);
    } else if (request[1] == 6 && request[3] == 2) {
        assert(n == 9 || n == hc.config[2]);
        ++hc.descriptors;
        memcpy(buf, hc.config, n);
        if (hc.drift && hc.descriptors > 2) ++buf[8];
    } else if (request[1] == 9) {
        assert(!n && request[2] == 3 && hc.descriptors == 2);
        hc.active = true;
        ++hc.configs;
    } else if (request[1] == 8) {
        assert(n == 1 && hc.active);
        buf[0] = 3;
    } else if (request[1] == 11) {
        assert(hc.commands == 4 && !n && request[4] == 1);
        hc.alt = request[2] == 1;
    } else {
        assert(hc.alt && n == 3 && request[4] == 3);
        if (input) { buf[0] = 0x80; buf[1] = 0xbb; buf[2] = 0; }
        else { assert(uac1_le24(buf) == 48000); }
    }
    if (hc.short_data && n) post(data_at, SHORT, 1, 32, 1);
    post(at, SUCCESS, 0, 32, 1);
}
static void queue_iso(unsigned dci) {
    assert(hc.alt && (dci == OUT_DCI || dci == IN_DCI));
    bool input = dci == IN_DCI;
    struct queue *q = &hc.pending[input];
    uint32_t at;
    uint32_t *t = next(input ? &hc.in : &hc.out, 5, &at);
    assert((t[3] & 0x80000020u) == 0x80000020u && !t[1]);
    assert(t[2] == (input ? 3u : 192u));
    assert((t[0] & 0xffffu) + t[2] <= 65536u);
    assert(q->count < 8);
    for (unsigned i = 0; i < q->count; ++i)
        assert(q->items[(q->head + i) % 16].buffer != t[0]);
    q->items[(q->head + q->count++) % 16] = (struct transfer){ at, t[0], t[2] };
    ++hc.blocks;
}
static void service(bool input) {
    struct queue *q = &hc.pending[input];
    if (!q->count) return;
    struct transfer t = q->items[q->head];
    q->head = (q->head + 1) % 16; --q->count;
    uint8_t *p = (uint8_t *)map(t.buffer, t.len);
    if (input) {
        if (hc.no_feedback || (hc.frames % 4u)) {
            post(t.trb, SHORT, 3, 32, IN_DCI);
        } else {
            p[0] = 0; p[1] = 0; p[2] = 12;
            post(t.trb, SUCCESS, 0, 32, IN_DCI);
        }
    } else {
        ++hc.packets;
        if (uac1_le16(p) == 0x1234) ++hc.nonzero;
        post(t.trb, hc.lost ? 23 : SUCCESS, 0, 32, OUT_DCI);
    }
}
static void tick(void) {
    ++hc.frames;
    hc.now += 1000;
    service(false);
    service(true);
}
static void reset(void) {
    ++hc.resets;
    REG(OP) = 0; REG(STATUS) = 1;
    REG(PORT) &= PP | CONNECT;
    hc.alt = hc.active = false;
    hc.commands = hc.descriptors = 0;
    hc.cursor = 0; hc.event_cycle = 1;
    memset(hc.pending, 0, sizeof(hc.pending));
}
static uint32_t rd(void *ctx, uint32_t off) {
    assert(ctx == &hc && hc.usable && off % 4 == 0 && off < sizeof(hc.regs));
    ++hc.reads;
    return REG(off);
}
static void wr(void *ctx, uint32_t off, uint32_t value) {
    assert(ctx == &hc && hc.usable && off % 4 == 0 && off < sizeof(hc.regs));
    ++hc.writes;
    if (off == PORT) {
        assert((value & PP) && !(value & ENABLE));
        REG(PORT) &= ~(value & 0xfe0000u);
        if (value & 16u) {
            assert(REG(PORT) & CONNECT);
            REG(PORT) = PP | CONNECT | ENABLE | PRC | ((hc.fake_high_speed ? 3u : 1u) << 10);
            post(1u << 24, SUCCESS, 0, 34, 0);
        }
        return;
    }
    REG(off) = value;
    if (off == OP && value == 2) {
        assert(REG(STATUS) & 1u);
        if (!hc.reset_stuck) reset();
    } else if (off == OP && value == 1) {
        assert(REG(OP + 0x38) == 1 && (REG(OP + 0x18) & 1u));
        assert(REG(RUN + 0x28) == 1);
        uint32_t *dcbaa = map(REG(OP + 0x30), 16);
        uint32_t *scratch = map(dcbaa[0], 16);
        assert(scratch[0] % 4096 == 0 && scratch[2] == scratch[0] + 4096);
        assert(dcbaa[2] && !dcbaa[3]);
        uint32_t *erst = map(REG(RUN + 0x30), 16);
        hc.events = erst[0]; hc.event_count = erst[2];
        assert(hc.event_count >= 16 && hc.events == REG(RUN + 0x38));
        hc.command = (struct ring){ REG(OP + 0x18) & ~63u, 1 };
        REG(STATUS) = 0;
    } else if (off == OP && value == 0) {
        if (!hc.stuck) REG(STATUS) = 1;
    } else if (off == BELL || off == BELL + 4) {
        assert(hc.barriers > hc.doorbells && !audio_lock && REG(OP) == 1);
        ++hc.doorbells;
        if (off == BELL) { assert(!value); command(); }
        else if (value == 1) control();
        else queue_iso(value);
    }
}
static bool available(void *ctx, uint64_t generation) {
    assert(ctx == &hc && generation == 45);
    return hc.usable;
}
static uint64_t now(void *ctx) { assert(ctx == &hc); return hc.now; }
static void delay(void *ctx, uint32_t us) { assert(ctx == &hc); hc.now += us; }
static void barrier(void *ctx) { assert(ctx == &hc); ++hc.barriers; }
static struct annibale_usb_xhci_lease init(bool feedback) {
    memset(&hc, 0, sizeof(hc));
    memset(memory, 0xcd, sizeof(memory));
    hc.usable = true;
    hc.stride = feedback ? 64 : 32;
    REG(0) = 0x01100040; REG(4) = 0x01000101;
    REG(8) = 2u << 27; REG(16) = (0x280u << 16) | (feedback ? 4u : 0u);
    REG(0xa00) = 0x02000002u; REG(0xa04) = 0x20425355u;
    REG(0xa08) = 0x00000101u; REG(0xa0c) = 4;
    if (feedback) {
        REG(0xa08) |= 1u << 28;
        REG(0xa10) = (12u << 16) | (2u << 4) | 1u;
    }
    REG(20) = BELL; REG(24) = RUN; REG(OP+8) = 1;
    REG(STATUS) = 1; REG(PORT) = PP;
    memcpy(hc.config, full_config, sizeof(full_config));
    if (feedback) {
        hc.config[2] = sizeof(full_config);
        hc.config[61] = 2;
        hc.config[90] = 5;
        hc.config[95] = 0x84;
    }
    return (struct annibale_usb_xhci_lease){
        .ctx = &hc, .read32 = rd, .write32 = wr, .available = available,
        .now_us = now, .delay_us = delay, .fence = barrier,
        .span = sizeof(hc.regs), .usb2_port = 1, .slot_type = 4, .generation = 45,
        .budget_ma = 100, .dma_cpu = memory, .dma_iova = BASE, .dma_bytes = sizeof(memory)
    };
}
static enum annibale_usb_xhci_state connect_port(void) {
    REG(PORT) = PP | CONNECT | CSC;
    assert(annibale_usb_xhci_poll() == DEBOUNCE);
    hc.now += 99999;
    assert(annibale_usb_xhci_poll() == DEBOUNCE);
    ++hc.now;
    return annibale_usb_xhci_poll();
}
static void test_gate(void) {
    struct annibale_usb_xhci_lease io = init(false), bad = io;
    bad.dma_iova++;
    assert(annibale_usb_xhci_start(&bad) == OFF);
    bad = io; bad.dma_iova = 0xf0000000u;
    assert(annibale_usb_xhci_start(&bad) == OFF);
    bad = io; bad.dma_bytes--;
    assert(annibale_usb_xhci_start(&bad) == OFF);
    hc.usable = false;
    assert(annibale_usb_xhci_start(&io) == OFF && !hc.reads);
    hc.usable = true;
    REG(20) = RUN;
    assert(annibale_usb_xhci_start(&io) == OFF);
    REG(20) = BELL; REG(STATUS) = 0;
    assert(annibale_usb_xhci_start(&io) == OFF);
    REG(STATUS) = 1; REG(8) = 9u << 27;
    assert(annibale_usb_xhci_start(&io) == OFF);
    REG(8) = 2u << 27; REG(0xa00) = 0x03000002u;
    assert(annibale_usb_xhci_start(&io) == OFF);
    REG(0xa00) = 0x02000002u; REG(0xa0c) = 5;
    assert(annibale_usb_xhci_start(&io) == OFF);
    REG(0xa0c) = 4; REG(0xa08) |= 1u << 28;
    REG(0xa10) = (480u << 16) | (2u << 4) | 1u;
    assert(annibale_usb_xhci_start(&io) == OFF);
    REG(0xa00) = 0x02000102u; /* NEXT points into this capability. */
    assert(annibale_usb_xhci_start(&io) == OFF);
    REG(16) = 0xffff0000u;
    assert(annibale_usb_xhci_start(&io) == OFF);
    assert(!hc.writes && memory[0] == 0xcdcdcdcdu);
    puts("xHCI: rejected bad lease, registers, USB protocol, scratch capacity and live owner before writes");
}
static void test_stream(bool feedback) {
    struct annibale_usb_xhci_lease io = init(feedback);
    hc.now = UINT64_MAX - 20000;
    assert(annibale_usb_xhci_start(&io) == IDLE);
    assert(connect_port() == STREAM && hc.configs == 1 && usb_pcm.epoch);
    uint64_t first = usb_pcm.epoch;
    int16_t pcm[96];
    for (unsigned i = 0; i < 96; ++i) pcm[i] = 0x1234;
    usb_pcm_volume(0, false);
    for (unsigned i = 0; i < 1100; ++i) {
        assert(usb_pcm_write(pcm, 48) == 48);
        tick();
        assert(annibale_usb_xhci_poll() == STREAM);
    }
    assert(hc.wraps >= 4 && hc.links >= 16 && hc.packets >= 1096 && hc.nonzero >= 1080);
    REG(PORT) |= CSC;
    assert(annibale_usb_xhci_poll() == IDLE && !usb_pcm.epoch);
    assert(connect_port() == STREAM && usb_pcm.epoch > first);
    REG(PORT) = PP | CSC;
    assert(annibale_usb_xhci_poll() == IDLE && !usb_pcm.epoch);
    assert(annibale_usb_xhci_stop() && annibale_usb_xhci_stop());
    printf("xHCI: %s 1100 frames, %u PCM packets, %u link / %u event wraps, fast replug OK\n",
           feedback ? "feedback" : "adaptive", hc.packets, hc.links, hc.wraps);
}
static void test_rejection(void) {
    for (unsigned i = 0; i < 8; ++i) {
        struct annibale_usb_xhci_lease io = init(false);
        assert(annibale_usb_xhci_start(&io) == IDLE);
        switch (i) {
        case 0: hc.fake_high_speed = true; break;
        case 1: hc.config[8] = 51; break;
        case 2: hc.config[13] = 1; break;
        case 3: hc.silent = true; break;
        case 4: hc.short_data = true; break;
        case 5: hc.drift = true; break;
        case 6: hc.bad_command = true; break;
        case 7: hc.config[3] = 20; break;
        }
        assert(connect_port() == BLOCKED && !usb_pcm.epoch && !hc.blocks);
        assert(hc.configs == (i == 5));
        unsigned writes = hc.writes;
        hc.now += 2000000;
        assert(annibale_usb_xhci_poll() == BLOCKED && writes == hc.writes);
        assert(annibale_usb_xhci_stop());
    }
    puts("xHCI: eight rejected devices, no ISO, no retry without a connection change");
}
static void test_teardown(void) {
    struct annibale_usb_xhci_lease io = init(false);
    assert(annibale_usb_xhci_start(&io) == IDLE && connect_port() == STREAM);
    hc.lost = true;
    tick();
    assert(annibale_usb_xhci_poll() == BLOCKED && !usb_pcm.epoch);
    assert(annibale_usb_xhci_stop());
    io = init(true);
    assert(annibale_usb_xhci_start(&io) == IDLE && connect_port() == STREAM);
    hc.no_feedback = true;
    for (unsigned i = 0; i < 12; ++i) {
        tick();
        assert(annibale_usb_xhci_poll() == (i == 11 ? BLOCKED : STREAM));
    }
    assert(!hc.packets && !usb_pcm.epoch && annibale_usb_xhci_stop());
    io = init(false);
    assert(annibale_usb_xhci_start(&io) == IDLE && connect_port() == STREAM);
    hc.usable = false;
    unsigned writes = hc.writes;
    assert(annibale_usb_xhci_poll() == HELD && !usb_pcm.epoch && writes == hc.writes);
    assert(hc.pending[0].count && !annibale_usb_xhci_stop());
    hc.usable = true; hc.stuck = true;
    assert(!annibale_usb_xhci_stop() && hc.pending[0].count);
    assert(annibale_usb_xhci_start(&io) == HELD);
    hc.stuck = false; REG(STATUS) = 1;
    hc.reset_stuck = true;
    assert(!annibale_usb_xhci_stop() && hc.pending[0].count);
    hc.reset_stuck = false;
    reset();
    assert(annibale_usb_xhci_stop() && !hc.pending[0].count);
    assert(annibale_usb_xhci_start(&io) == IDLE && connect_port() == STREAM);
    assert(annibale_usb_xhci_stop());
    puts("xHCI: interval miss and stale feedback fallback; lost lease, halt and reset hold DMA");
}
int main(void) {
    test_gate();
    test_stream(false);
    test_stream(true);
    test_rejection();
    test_teardown();
    return 0;
}
"""

with tempfile.TemporaryDirectory(prefix="annibale-xhci-") as temp:
    directory = Path(temp)
    source, binary = directory / "test.c", directory / "test-xhci"
    source.write_text(SOURCE, encoding="utf-8")
    compiler = shlex.split(os.environ.get("CC", "gcc"))
    subprocess.run(compiler + [
        "-std=c11", "-Wall", "-Wextra", "-Werror", "-I", str(INCLUDE), str(source),
        str(INCLUDE / "annibale_usb_xhci.c"), str(INCLUDE / "annibale_usb_host.c"),
        "-o", str(binary)
    ], check=True)
    subprocess.run([str(binary)], check=True, timeout=30)
