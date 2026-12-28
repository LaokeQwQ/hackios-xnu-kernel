#!/usr/bin/env python3
"""Host ASan+UBSan integration test and real XNU 12377 arm64 compile check for MiniIOHIDResource."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
INC_DIR = ROOT / "xnu/files/bsd/dev/annibale"
SYS_DIR = ROOT / "xnu/files/bsd"
IOKIT_DIR = ROOT / "xnu/files/iokit/Kernel"
IOKIT_BUILD_JSON = ROOT / "build/DEVELOPMENT_ARM64_BCM2837/iokit/DEVELOPMENT/GenericARMPE.cpo.json"

HARNESS_SRC = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "annibale_ext_hid_state.h"
#include "annibale_hid_parser.h"

#define CHECK(expr) do { \
	if (!(expr)) { \
		fprintf(stderr, "FAIL %s:%d: %s\n", __func__, __LINE__, #expr); \
		return 1; \
	} \
} while (0)

struct fake_client {
	bool created;
	bool started;
	int flat_slot;
	uint64_t generation;
	uint64_t next_token;
	struct annibale_ext_hid_device_desc desc;
	struct annibale_hid_parsed parsed;
	struct annibale_hid_decode_state decode_state;
	uint32_t queue_packets;
	uint8_t last_packet[64];
	size_t last_packet_len;
};

static struct annibale_ext_hid_table g_tbl;
static struct fake_client *g_slots[ANNIBALE_EXT_HID_TOTAL_SLOTS];
static uint64_t g_now = 1000u;

static int alloc_slot(uint8_t kind, struct fake_client *c, uint8_t *out_slot)
{
	uint8_t limit = (kind == ANNIBALE_EXT_HID_KIND_KEYBOARD) ? ANNIBALE_EXT_HID_MAX_KEYBOARDS :
	    (kind == ANNIBALE_EXT_HID_KIND_POINTER) ? ANNIBALE_EXT_HID_MAX_POINTERS :
	    (kind == ANNIBALE_EXT_HID_KIND_GAMEPAD) ? ANNIBALE_EXT_HID_MAX_GAMEPADS :
	    (kind == ANNIBALE_EXT_HID_KIND_STYLUS) ? ANNIBALE_EXT_HID_MAX_STYLUSES : 0u;
	for (uint8_t s = 0u; s < limit; s++) {
		int idx = annibale_ext_hid_flat_index(kind, s);
		if (idx >= 0 && g_slots[idx] == nullptr) {
			g_slots[idx] = c;
			*out_slot = s;
			return idx;
		}
	}
	return -1;
}

static void emit_key(void *ctx, uint16_t page, uint16_t usage, bool down)
{
	struct fake_client *c = (struct fake_client *)ctx;
	annibale_ext_hid_submit_key(&g_tbl, c->desc.slot, ++g_now, page, usage, down);
}

static void emit_ptr(void *ctx, uint32_t buttons, int32_t dx, int32_t dy, int32_t sx, int32_t sy)
{
	struct fake_client *c = (struct fake_client *)ctx;
	annibale_ext_hid_submit_pointer(&g_tbl, c->desc.slot, ++g_now, buttons, dx, dy, sx, sy);
}

static const struct annibale_hid_emit_ops kOps = { emit_key, emit_ptr, nullptr, nullptr };

static bool client_create(struct fake_client *c, const uint8_t *rdesc, size_t rlen,
    uint8_t transport, uint32_t options)
{
	memset(c, 0, sizeof(*c));
	c->flat_slot = -1;
	c->next_token = 1u;
	if (!annibale_hid_parse_descriptor(rdesc, rlen, 0, 0, &c->parsed)) {
		return false;
	}
	uint8_t kind_slot = 0u;
	int flat = alloc_slot(c->parsed.kind, c, &kind_slot);
	if (flat < 0) {
		return false;
	}
	c->desc.abi_version = ANNIBALE_EXT_HID_ABI_VERSION;
	c->desc.caps = c->parsed.caps;
	c->desc.kind = c->parsed.kind;
	c->desc.transport = transport;
	c->desc.slot = kind_slot;
	c->desc.present = 1u;
	c->desc.button_count = c->parsed.button_count;
	c->desc.scroll_axes = c->parsed.scroll_axes;
	c->desc.battery_pct = ANNIBALE_EXT_HID_BATTERY_UNKNOWN;
	snprintf(c->desc.unique_id, sizeof(c->desc.unique_id), "iohidres-%u-%u", c->desc.kind, kind_slot);
	snprintf(c->desc.product_name, sizeof(c->desc.product_name), "Test BT HID");
	if (!annibale_ext_hid_desc_valid(&c->desc)) {
		g_slots[flat] = nullptr;
		return false;
	}
	c->created = true;
	c->flat_slot = flat;
	if ((options & ANNIBALE_IOHID_RESOURCE_OPT_START_SCHEDULED) == 0u) {
		c->generation = annibale_ext_hid_set_device(&g_tbl, &c->desc, ++g_now);
		c->started = (c->generation != 0u);
	}
	return true;
}

static void client_start(struct fake_client *c)
{
	if (c->created && !c->started) {
		c->generation = annibale_ext_hid_set_device(&g_tbl, &c->desc, ++g_now);
		c->started = (c->generation != 0u);
	}
}

static void client_terminate(struct fake_client *c)
{
	if (c->created) {
		if (c->started) {
			struct annibale_ext_hid_device_desc d = c->desc;
			d.present = 0u;
			(void)annibale_ext_hid_set_device(&g_tbl, &d, ++g_now);
		}
		if (c->flat_slot >= 0) {
			g_slots[c->flat_slot] = nullptr;
		}
		c->created = false;
		c->started = false;
		c->flat_slot = -1;
	}
}

static void client_deliver_led(struct fake_client *c, uint32_t led_mask)
{
	uint8_t report_id = 0u;
	uint8_t payload[8] = {};
	size_t n = annibale_hid_encode_kbd_led_report(&c->parsed, led_mask, &report_id, payload);
	if (n > 0u) {
		struct annibale_iohid_resource_queue_hdr hdr = {};
		hdr.direction = ANNIBALE_IOHID_RESOURCE_DIR_OUT;
		hdr.type = ANNIBALE_IOHID_REPORT_TYPE_OUTPUT;
		hdr.report_id_flags = ((uint32_t)report_id) << 8u;
		hdr.length = (uint32_t)n;
		hdr.token = c->next_token++;
		memcpy(c->last_packet, &hdr, sizeof(hdr));
		memcpy(c->last_packet + sizeof(hdr), payload, n);
		c->last_packet_len = sizeof(hdr) + n;
		c->queue_packets++;
	}
}

int main(void)
{
	static const uint8_t kbd_desc[] = {
		0x05, 0x01, 0x09, 0x06, 0xa1, 0x01,
		0x05, 0x07, 0x19, 0xe0, 0x29, 0xe7, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02,
		0x95, 0x01, 0x75, 0x08, 0x81, 0x01,
		0x95, 0x03, 0x75, 0x01, 0x05, 0x08, 0x19, 0x01, 0x29, 0x03, 0x91, 0x02,
		0x95, 0x01, 0x75, 0x05, 0x91, 0x01,
		0x95, 0x06, 0x75, 0x08, 0x15, 0x00, 0x25, 0x65, 0x05, 0x07, 0x19, 0x00, 0x29, 0x65, 0x81, 0x00,
		0xc0,
	};

	annibale_ext_hid_table_init(&g_tbl);
	memset(g_slots, 0, sizeof(g_slots));

	/* 1. Deferred start (StartWhenScheduled = bit 0) attaches only after Start. */
	struct fake_client c0;
	CHECK(client_create(&c0, kbd_desc, sizeof(kbd_desc), ANNIBALE_EXT_HID_TRANSPORT_BLUETOOTH,
	    ANNIBALE_IOHID_RESOURCE_OPT_START_SCHEDULED));
	CHECK(!c0.started);
	CHECK(!g_tbl.slots[c0.flat_slot].attached);
	client_start(&c0);
	CHECK(c0.started && c0.generation == 1u);
	CHECK(g_tbl.slots[c0.flat_slot].attached);

	/* 2. Key press flows into ext_hid ring, and reverse LED command produces 23G90 IODataQueue packet. */
	CHECK(annibale_ext_hid_mark_opened(&g_tbl, ANNIBALE_EXT_HID_KIND_KEYBOARD, 0, c0.generation));
	const uint8_t rep_down[8] = { 0x02, 0x00, 0x04, 0, 0, 0, 0, 0 };
	CHECK(annibale_hid_parse_report(&c0.parsed, &c0.decode_state, 0, rep_down, sizeof(rep_down), &kOps, &c0));

	struct annibale_ext_hid_event ev;
	bool saw_attach = false, saw_shift = false, saw_a = false;
	while (annibale_ext_hid_table_pop_oldest(&g_tbl, &ev)) {
		if (ev.op == ANNIBALE_EXT_HID_OP_ATTACH) saw_attach = true;
		if (ev.op == ANNIBALE_EXT_HID_OP_KEY && ev.u.key.usage == 0xe1u && ev.u.key.down) saw_shift = true;
		if (ev.op == ANNIBALE_EXT_HID_OP_KEY && ev.u.key.usage == 0x04u && ev.u.key.down) saw_a = true;
	}
	CHECK(saw_attach && saw_shift && saw_a);

	client_deliver_led(&c0, 0x02u);
	CHECK(c0.queue_packets == 1u && c0.last_packet_len == 25u);
	struct annibale_iohid_resource_queue_hdr hdr;
	memcpy(&hdr, c0.last_packet, sizeof(hdr));
	CHECK(hdr.direction == ANNIBALE_IOHID_RESOURCE_DIR_OUT);
	CHECK(hdr.type == ANNIBALE_IOHID_REPORT_TYPE_OUTPUT);
	CHECK(hdr.report_id_flags == 0u);
	CHECK(hdr.length == 1u && hdr.token == 1u);
	CHECK(c0.last_packet[24] == 0x02u);

	/* 3. Terminate synthesizes key-up releases (held keys + KBD_POWER) + detach and frees slot. */
	client_terminate(&c0);
	bool saw_detach = false, saw_up_a = false, saw_up_shift = false, saw_up_power = false;
	while (annibale_ext_hid_table_pop_oldest(&g_tbl, &ev)) {
		if (ev.op == ANNIBALE_EXT_HID_OP_KEY && !ev.u.key.down && (ev.flags & ANNIBALE_EXT_HID_EV_SYNTHETIC)) {
			if (ev.u.key.usage == 0x04u) saw_up_a = true;
			if (ev.u.key.usage == 0xe1u) saw_up_shift = true;
			if (ev.u.key.usage == ANNIBALE_HID_USAGE_KBD_POWER) saw_up_power = true;
		}
		if (ev.op == ANNIBALE_EXT_HID_OP_DETACH) saw_detach = true;
	}
	CHECK(saw_up_a && saw_up_shift && saw_up_power && saw_detach);

	/* 4. Slot exhaustion across 8 keyboards + slot reuse after terminate. */
	struct fake_client kbds[ANNIBALE_EXT_HID_MAX_KEYBOARDS + 1u];
	for (uint32_t i = 0u; i < ANNIBALE_EXT_HID_MAX_KEYBOARDS; i++) {
		CHECK(client_create(&kbds[i], kbd_desc, sizeof(kbd_desc), ANNIBALE_EXT_HID_TRANSPORT_BLUETOOTH, 0u));
		CHECK(kbds[i].desc.slot == i);
	}
	CHECK(!client_create(&kbds[ANNIBALE_EXT_HID_MAX_KEYBOARDS], kbd_desc, sizeof(kbd_desc),
	    ANNIBALE_EXT_HID_TRANSPORT_BLUETOOTH, 0u));
	client_terminate(&kbds[3]);
	CHECK(client_create(&kbds[ANNIBALE_EXT_HID_MAX_KEYBOARDS], kbd_desc, sizeof(kbd_desc),
	    ANNIBALE_EXT_HID_TRANSPORT_BLUETOOTH, 0u));
	CHECK(kbds[ANNIBALE_EXT_HID_MAX_KEYBOARDS].desc.slot == 3u);
	for (uint32_t i = 0u; i <= ANNIBALE_EXT_HID_MAX_KEYBOARDS; i++) {
		client_terminate(&kbds[i]);
	}

	puts("mini_iohid_resource harness: all tests passed");
	return 0;
}
"""


def run_host_harness() -> None:
    with tempfile.TemporaryDirectory() as td:
        src = Path(td) / "harness.cpp"
        exe = Path(td) / "harness"
        src.write_text(HARNESS_SRC)
        cmd = [
            "clang++", "-std=c++17", "-O2", "-g",
            "-Wall", "-Wextra", "-Werror", "-Wshadow",
            "-fsanitize=address,undefined",
            "-I", str(INC_DIR), "-I", str(SYS_DIR),
            str(src), "-o", str(exe),
        ]
        subprocess.run(cmd, check=True)
        subprocess.run([str(exe)], check=True)


def run_static_contract_check() -> None:
    src = (IOKIT_DIR / "MiniIOHIDResource.cpp").read_text()
    required = (
        "IOHIDResourceDeviceUserClient::getService(void)",
        "return this;",
        "IOMallocData(sizeof(*parsed))",
        "fAttaching",
    )
    for token in required:
        if token not in src:
            print(f"FAIL: missing required contract token in MiniIOHIDResource.cpp: {token}", file=sys.stderr)
            sys.exit(1)
    print("OK   MiniIOHIDResource.cpp static contract tokens verified (getService/heap/fAttaching)")


def run_xnu_compile_check() -> None:
    if not IOKIT_BUILD_JSON.is_file():
        print("NOTE: XNU iokit build json absent; skipping real arm64 compile check")
        return
    entry = json.loads(IOKIT_BUILD_JSON.read_text().strip().rstrip(","))
    args = []
    skip = False
    for a in entry["arguments"]:
        if skip:
            skip = False
            continue
        if a in ("-o", "-MF", "-MT", "-MQ"):
            skip = True
            continue
        if a in ("-c", "-MD", "-MMD", "-MP") or a.startswith("-MJ") or a.endswith("GenericARMPE.cpp"):
            continue
        args.append(a)

    base = [args[0], f"-I{IOKIT_DIR.resolve()}", "-Wshadow", "-Wframe-larger-than=2048"] + args[1:]
    with tempfile.TemporaryDirectory() as td:
        for name in ("MiniIOHIDResource.cpp", "GenericARMPE.cpp"):
            src = str((IOKIT_DIR / name).resolve())
            obj = str(Path(td) / f"{name}.cpo")
            p = subprocess.run(base + ["-c", src, "-o", obj], cwd=entry["directory"], capture_output=True, text=True)
            warns = [l for l in p.stderr.splitlines() if "warning:" in l and "missing-include-dirs" not in l]
            errs = [l for l in p.stderr.splitlines() if "error:" in l]
            if p.returncode != 0 or warns or errs:
                print(p.stderr, file=sys.stderr)
                sys.exit(1)
    print("OK   real XNU 12377 arm64 clang -Wshadow -Wframe-larger-than=2048 -c on MiniIOHIDResource.cpp & GenericARMPE.cpp: rc=0 warns=0")


def main() -> int:
    run_host_harness()
    run_static_contract_check()
    run_xnu_compile_check()
    return 0


if __name__ == "__main__":
    sys.exit(main())
