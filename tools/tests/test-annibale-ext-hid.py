#!/usr/bin/env python3
"""Host ASan+UBSan (C11 + C++17) and freestanding kernel compile tests for annibale_ext_hid.h."""
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
INC_DIR = ROOT / "xnu/files/bsd/dev/annibale"

TEST_SRC = r"""
#include <assert.h>
#include <limits.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "annibale_ext_hid_state.h"

#define CHECK(expr) do { \
	if (!(expr)) { \
		fprintf(stderr, "FAIL %s:%d: %s\n", __func__, __LINE__, #expr); \
		return 1; \
	} \
} while (0)

static struct annibale_ext_hid_device_desc make_kbd(uint8_t slot, uint16_t vid, uint16_t pid,
    uint32_t caps, const char *uuid, const char *name)
{
	struct annibale_ext_hid_device_desc d;
	memset(&d, 0, sizeof(d));
	d.abi_version = ANNIBALE_EXT_HID_ABI_VERSION;
	d.kind = ANNIBALE_EXT_HID_KIND_KEYBOARD;
	d.transport = ANNIBALE_EXT_HID_TRANSPORT_USB;
	d.slot = slot;
	d.present = 1u;
	d.vendor_id = vid;
	d.product_id = pid;
	d.caps = caps;
	d.battery_pct = ANNIBALE_EXT_HID_BATTERY_UNKNOWN;
	d.supported_modifiers = 0x92000au;
	snprintf(d.unique_id, sizeof(d.unique_id), "%s", uuid);
	snprintf(d.product_name, sizeof(d.product_name), "%s", name);
	return d;
}

static struct annibale_ext_hid_device_desc make_ptr(uint8_t slot, uint8_t buttons, uint8_t axes,
    uint8_t transport, const char *uuid, const char *name)
{
	struct annibale_ext_hid_device_desc d;
	memset(&d, 0, sizeof(d));
	d.abi_version = ANNIBALE_EXT_HID_ABI_VERSION;
	d.kind = ANNIBALE_EXT_HID_KIND_POINTER;
	d.transport = transport;
	d.slot = slot;
	d.present = 1u;
	d.vendor_id = 0x1234u;
	d.product_id = 0xabcdu;
	d.button_count = buttons;
	d.scroll_axes = axes;
	d.battery_pct = ANNIBALE_EXT_HID_BATTERY_UNKNOWN;
	snprintf(d.unique_id, sizeof(d.unique_id), "%s", uuid);
	snprintf(d.product_name, sizeof(d.product_name), "%s", name);
	return d;
}

static struct annibale_ext_hid_device_desc make_pad(uint8_t slot, uint16_t vid, uint16_t pid,
    uint32_t caps, uint8_t battery, const char *uuid, const char *name)
{
	struct annibale_ext_hid_device_desc d;
	memset(&d, 0, sizeof(d));
	d.abi_version = ANNIBALE_EXT_HID_ABI_VERSION;
	d.kind = ANNIBALE_EXT_HID_KIND_GAMEPAD;
	d.transport = ANNIBALE_EXT_HID_TRANSPORT_BLUETOOTH;
	d.slot = slot;
	d.present = 1u;
	d.vendor_id = vid;
	d.product_id = pid;
	d.caps = caps;
	d.gamepad_profile = annibale_ext_hid_classify_gamepad(vid, pid);
	d.battery_pct = battery;
	snprintf(d.unique_id, sizeof(d.unique_id), "%s", uuid);
	snprintf(d.product_name, sizeof(d.product_name), "%s", name);
	return d;
}

static struct annibale_ext_hid_device_desc make_stylus(uint8_t slot, uint32_t caps,
    const char *uuid, const char *name)
{
	struct annibale_ext_hid_device_desc d;
	memset(&d, 0, sizeof(d));
	d.abi_version = ANNIBALE_EXT_HID_ABI_VERSION;
	d.kind = ANNIBALE_EXT_HID_KIND_STYLUS;
	d.transport = ANNIBALE_EXT_HID_TRANSPORT_BLUETOOTH;
	d.slot = slot;
	d.present = 1u;
	d.vendor_id = 0x05acu;
	d.product_id = 0x0311u;
	d.caps = caps;
	d.battery_pct = 92u;
	snprintf(d.unique_id, sizeof(d.unique_id), "%s", uuid);
	snprintf(d.product_name, sizeof(d.product_name), "%s", name);
	return d;
}

static int test_keyboard_lifecycle_and_generation_isolation(void)
{
	struct annibale_ext_hid_table tbl;
	annibale_ext_hid_table_init(&tbl);

	struct annibale_ext_hid_device_desc k0 = make_kbd(0, 0x1234u, 0x5678u,
	    ANNIBALE_EXT_HID_CAP_GLOBE_KEY | ANNIBALE_EXT_HID_CAP_CONSUMER_KEYS | ANNIBALE_EXT_HID_CAP_KBD_LEDS,
	    "kbd-uuid-0001", "USB Mechanical Keyboard");
	struct annibale_ext_hid_device_desc k1 = make_kbd(1, 0x2345u, 0x6789u,
	    ANNIBALE_EXT_HID_CAP_KBD_LEDS, "kbd-uuid-0002", "Bluetooth Compact Keyboard");
	k1.transport = ANNIBALE_EXT_HID_TRANSPORT_BLUETOOTH;

	uint64_t g0 = annibale_ext_hid_set_device(&tbl, &k0, 100u);
	CHECK(g0 == 1u);
	/* Buffer keys before backboardd marks the service opened (discovery window). */
	CHECK(annibale_ext_hid_submit_key(&tbl, 0, 110u, ANNIBALE_HID_PAGE_KEYBOARD, 0x04u, true));
	CHECK(!annibale_ext_hid_submit_key(&tbl, 0, 115u, ANNIBALE_HID_PAGE_KEYBOARD, 0x04u, true)); /* dup down */
	CHECK(annibale_ext_hid_submit_key(&tbl, 0, 120u, ANNIBALE_HID_PAGE_KEYBOARD, 0x04u, false));
	CHECK(!annibale_ext_hid_submit_key(&tbl, 0, 125u, ANNIBALE_HID_PAGE_KEYBOARD, 0x04u, false)); /* stray up */

	/* Hold Left Shift + Globe (0xff00/0x03) + Consumer Layout (0x0c/0x29d). */
	CHECK(annibale_ext_hid_submit_key(&tbl, 0, 130u, ANNIBALE_HID_PAGE_KEYBOARD, ANNIBALE_HID_USAGE_KBD_LEFT_SHIFT, true));
	CHECK(annibale_ext_hid_submit_key(&tbl, 0, 135u, ANNIBALE_HID_PAGE_APPLE_VENDOR, ANNIBALE_HID_USAGE_APPLE_FN_GLOBE, true));
	CHECK(annibale_ext_hid_submit_key(&tbl, 0, 140u, ANNIBALE_HID_PAGE_CONSUMER, ANNIBALE_HID_USAGE_CONS_KBD_LAYOUT, true));

	/* In-place capability refresh keeps generation and held keys intact. */
	k0.caps ^= ANNIBALE_EXT_HID_CAP_GLOBE_KEY;
	CHECK(annibale_ext_hid_set_device(&tbl, &k0, 150u) == g0);
	CHECK(annibale_ext_hid_mark_opened(&tbl, ANNIBALE_EXT_HID_KIND_KEYBOARD, 0, g0));
	CHECK(!annibale_ext_hid_mark_opened(&tbl, ANNIBALE_EXT_HID_KIND_KEYBOARD, 0, g0 + 99u));

	/* Drain buffered discovery events in exact order. */
	int idx0 = annibale_ext_hid_flat_index(ANNIBALE_EXT_HID_KIND_KEYBOARD, 0);
	struct annibale_ext_hid_slot *s0 = &tbl.slots[idx0];
	struct annibale_ext_hid_event ev;

	CHECK(annibale_ext_hid_ring_pop(&s0->ring, &ev) && ev.op == ANNIBALE_EXT_HID_OP_ATTACH && ev.generation == g0);
	CHECK(annibale_ext_hid_ring_pop(&s0->ring, &ev) && ev.op == ANNIBALE_EXT_HID_OP_KEY &&
	    ev.u.key.usage_page == ANNIBALE_HID_PAGE_KEYBOARD && ev.u.key.usage == ANNIBALE_HID_USAGE_KBD_POWER && ev.u.key.down == 1u);
	CHECK(annibale_ext_hid_ring_pop(&s0->ring, &ev) && ev.u.key.usage == 0x04u && ev.u.key.down == 1u);
	CHECK(annibale_ext_hid_ring_pop(&s0->ring, &ev) && ev.u.key.usage == 0x04u && ev.u.key.down == 0u);
	CHECK(annibale_ext_hid_ring_pop(&s0->ring, &ev) && ev.u.key.usage == ANNIBALE_HID_USAGE_KBD_LEFT_SHIFT && ev.u.key.down == 1u);
	CHECK(annibale_ext_hid_ring_pop(&s0->ring, &ev) && ev.u.key.usage_page == ANNIBALE_HID_PAGE_APPLE_VENDOR &&
	    ev.u.key.usage == ANNIBALE_HID_USAGE_APPLE_FN_GLOBE && ev.u.key.down == 1u);
	CHECK(annibale_ext_hid_ring_pop(&s0->ring, &ev) && ev.u.key.usage_page == ANNIBALE_HID_PAGE_CONSUMER &&
	    ev.u.key.usage == ANNIBALE_HID_USAGE_CONS_KBD_LAYOUT && ev.u.key.down == 1u);
	CHECK(annibale_ext_hid_ring_pop(&s0->ring, &ev) && ev.op == ANNIBALE_EXT_HID_OP_UPDATE_PROPS && ev.generation == g0);
	CHECK(s0->ring.count == 0u);

	/* Attach second keyboard and hold Shift on both; detaching slot 0 releases only slot 0. */
	uint64_t g1 = annibale_ext_hid_set_device(&tbl, &k1, 200u);
	CHECK(g1 == 2u);
	CHECK(annibale_ext_hid_submit_key(&tbl, 1, 210u, ANNIBALE_HID_PAGE_KEYBOARD, ANNIBALE_HID_USAGE_KBD_LEFT_SHIFT, true));

	/* LED output checks + deduplication. */
	struct annibale_ext_hid_output led;
	memset(&led, 0, sizeof(led));
	led.generation = g0;
	led.kind = ANNIBALE_EXT_HID_KIND_KEYBOARD;
	led.op = ANNIBALE_EXT_HID_OUT_KBD_LED;
	led.slot = 0u;
	led.value = 0x2u; /* Caps Lock */
	CHECK(annibale_ext_hid_apply_output(&tbl, &led));
	CHECK(!annibale_ext_hid_apply_output(&tbl, &led)); /* unchanged */

	/* Detach slot 0: must release Shift, Globe, Consumer Layout, then KBD_POWER up, then OP_DETACH. */
	struct annibale_ext_hid_device_desc gone = k0;
	gone.present = 0u;
	CHECK(annibale_ext_hid_set_device(&tbl, &gone, 300u) == 0u);

	CHECK(annibale_ext_hid_ring_pop(&s0->ring, &ev) && ev.op == ANNIBALE_EXT_HID_OP_KEY &&
	    ev.u.key.usage_page == ANNIBALE_HID_PAGE_KEYBOARD && ev.u.key.usage == ANNIBALE_HID_USAGE_KBD_LEFT_SHIFT &&
	    ev.u.key.down == 0u && (ev.flags & ANNIBALE_EXT_HID_EV_SYNTHETIC));
	CHECK(annibale_ext_hid_ring_pop(&s0->ring, &ev) && ev.op == ANNIBALE_EXT_HID_OP_KEY &&
	    ev.u.key.usage_page == ANNIBALE_HID_PAGE_APPLE_VENDOR && ev.u.key.usage == ANNIBALE_HID_USAGE_APPLE_FN_GLOBE &&
	    ev.u.key.down == 0u);
	CHECK(annibale_ext_hid_ring_pop(&s0->ring, &ev) && ev.op == ANNIBALE_EXT_HID_OP_KEY &&
	    ev.u.key.usage_page == ANNIBALE_HID_PAGE_CONSUMER && ev.u.key.usage == ANNIBALE_HID_USAGE_CONS_KBD_LAYOUT &&
	    ev.u.key.down == 0u);
	CHECK(annibale_ext_hid_ring_pop(&s0->ring, &ev) && ev.op == ANNIBALE_EXT_HID_OP_KEY &&
	    ev.u.key.usage_page == ANNIBALE_HID_PAGE_KEYBOARD && ev.u.key.usage == ANNIBALE_HID_USAGE_KBD_POWER &&
	    ev.u.key.down == 0u);
	CHECK(annibale_ext_hid_ring_pop(&s0->ring, &ev) && ev.op == ANNIBALE_EXT_HID_OP_DETACH && ev.generation == g0);
	CHECK(s0->ring.count == 0u);

	/* Slot 1 remains untouched with Shift still down. */
	int idx1 = annibale_ext_hid_flat_index(ANNIBALE_EXT_HID_KIND_KEYBOARD, 1);
	CHECK(tbl.slots[idx1].attached &&
	    (tbl.slots[idx1].kbd_page7_down[ANNIBALE_HID_USAGE_KBD_LEFT_SHIFT >> 3] &
	    (1u << (ANNIBALE_HID_USAGE_KBD_LEFT_SHIFT & 7u))) != 0u);

	/* Replug slot 0: gets new generation g2; stale g0 LED command is rejected. */
	uint64_t g2 = annibale_ext_hid_set_device(&tbl, &k0, 400u);
	CHECK(g2 == 3u && g2 != g0);
	led.generation = g0;
	led.value = 0x1u;
	CHECK(!annibale_ext_hid_apply_output(&tbl, &led));
	CHECK(s0->kbd_led_mask == 0u);
	led.generation = g2;
	CHECK(annibale_ext_hid_apply_output(&tbl, &led));
	CHECK(s0->kbd_led_mask == 0x1u);
	return 0;
}

static int test_pointer_coalescing_and_button_transitions(void)
{
	struct annibale_ext_hid_table tbl;
	annibale_ext_hid_table_init(&tbl);

	struct annibale_ext_hid_device_desc m0 = make_ptr(0, 5u, 2u,
	    ANNIBALE_EXT_HID_TRANSPORT_USB, "ptr-uuid-0001", "USB Mouse");
	uint64_t g0 = annibale_ext_hid_set_device(&tbl, &m0, 100u);
	CHECK(g0 == 1u);

	int idx0 = annibale_ext_hid_flat_index(ANNIBALE_EXT_HID_KIND_POINTER, 0);
	struct annibale_ext_hid_slot *s0 = &tbl.slots[idx0];
	struct annibale_ext_hid_event ev;
	CHECK(annibale_ext_hid_ring_pop(&s0->ring, &ev) && ev.op == ANNIBALE_EXT_HID_OP_ATTACH);

	/* Out-of-range button bits above button_count (5) are masked off. */
	CHECK(annibale_ext_hid_submit_pointer(&tbl, 0, 110u, 0xffu, 0, 0, 0, 0));
	CHECK(!annibale_ext_hid_submit_pointer(&tbl, 0, 115u, 0x1fu, 0, 0, 0, 0)); /* no-op */
	CHECK(annibale_ext_hid_ring_pop(&s0->ring, &ev) && ev.u.pointer.button_mask == 0x1fu &&
	    ev.u.pointer.changed_mask == 0x1fu);

	/* Release all buttons first, then simulate 2000-sample stalled drag + final button-up. */
	CHECK(annibale_ext_hid_submit_pointer(&tbl, 0, 120u, 0u, 0, 0, 0, 0));
	CHECK(annibale_ext_hid_ring_pop(&s0->ring, &ev) && ev.u.pointer.button_mask == 0u);

	/* Start drag with button 1 down, then 2000 motion samples, then button 1 up. */
	CHECK(annibale_ext_hid_submit_pointer(&tbl, 0, 130u, 1u, 0, 0, 0, 0));
	for (int i = 0; i < 2000; i++) {
		CHECK(annibale_ext_hid_submit_pointer(&tbl, 0, 140u + (uint64_t)i, 1u,
		    ANNIBALE_EXT_HID_Q16_ONE, -2 * ANNIBALE_EXT_HID_Q16_ONE, 0, 0));
	}
	CHECK(annibale_ext_hid_submit_pointer(&tbl, 0, 3000u, 0u, 0, 0, 0, 0));
	CHECK(s0->ring.coalesced_count > 1900u);
	CHECK(s0->ring.dropped_count == 0u);

	int64_t total_dx = 0, total_dy = 0;
	bool saw_down = false, saw_up = false;
	while (annibale_ext_hid_ring_pop(&s0->ring, &ev)) {
		CHECK(ev.op == ANNIBALE_EXT_HID_OP_POINTER_REL);
		if (ev.u.pointer.changed_mask == 1u && ev.u.pointer.button_mask == 1u) {
			saw_down = true;
		} else if (ev.u.pointer.changed_mask == 1u && ev.u.pointer.button_mask == 0u) {
			saw_up = true;
		} else {
			CHECK(ev.u.pointer.button_mask == 1u && ev.u.pointer.changed_mask == 0u);
			total_dx += ev.u.pointer.dx_q16;
			total_dy += ev.u.pointer.dy_q16;
		}
	}
	CHECK(saw_down && saw_up);
	CHECK(total_dx == (int64_t)2000 * ANNIBALE_EXT_HID_Q16_ONE);
	CHECK(total_dy == (int64_t)-4000 * ANNIBALE_EXT_HID_Q16_ONE);

	/* Detach while button 2 is held synthesizes neutral button release before OP_DETACH. */
	CHECK(annibale_ext_hid_submit_pointer(&tbl, 0, 4000u, 2u, 0, 0, 0, 0));
	CHECK(annibale_ext_hid_ring_pop(&s0->ring, &ev) && ev.u.pointer.button_mask == 2u);
	m0.present = 0u;
	CHECK(annibale_ext_hid_set_device(&tbl, &m0, 4100u) == 0u);
	CHECK(annibale_ext_hid_ring_pop(&s0->ring, &ev) && ev.op == ANNIBALE_EXT_HID_OP_POINTER_REL &&
	    ev.u.pointer.button_mask == 0u && ev.u.pointer.changed_mask == 2u &&
	    (ev.flags & ANNIBALE_EXT_HID_EV_SYNTHETIC));
	CHECK(annibale_ext_hid_ring_pop(&s0->ring, &ev) && ev.op == ANNIBALE_EXT_HID_OP_DETACH);
	return 0;
}

static int test_gamepad_outputs_imu_and_replacement(void)
{
	struct annibale_ext_hid_table tbl;
	annibale_ext_hid_table_init(&tbl);

	struct annibale_ext_hid_device_desc ps5 = make_pad(0, 0x054cu, 0x0ce6u,
	    ANNIBALE_EXT_HID_CAP_PAD_HAPTICS | ANNIBALE_EXT_HID_CAP_PAD_RGB_LIGHT |
	    ANNIBALE_EXT_HID_CAP_PAD_ACCEL | ANNIBALE_EXT_HID_CAP_PAD_GYRO |
	    ANNIBALE_EXT_HID_CAP_PAD_TOUCHPAD, 80u, "pad-uuid-ps5", "DualSense Wireless Controller");
	CHECK(ps5.gamepad_profile == ANNIBALE_EXT_HID_PAD_PS5);
	CHECK(strcmp(annibale_ext_hid_gamepad_category(ps5.gamepad_profile), "ps5") == 0);

	uint64_t g0 = annibale_ext_hid_set_device(&tbl, &ps5, 100u);
	CHECK(g0 == 1u);
	int idx0 = annibale_ext_hid_flat_index(ANNIBALE_EXT_HID_KIND_GAMEPAD, 0);
	struct annibale_ext_hid_slot *s0 = &tbl.slots[idx0];
	struct annibale_ext_hid_event ev;
	CHECK(annibale_ext_hid_ring_pop(&s0->ring, &ev) && ev.op == ANNIBALE_EXT_HID_OP_ATTACH);

	/* Clamping + consumer system button split (Share -> 0x0c/0xb2). */
	int32_t axes[6] = { 2 * ANNIBALE_EXT_HID_Q16_ONE, -2 * ANNIBALE_EXT_HID_Q16_ONE,
	    0, 0, -500, 3 * ANNIBALE_EXT_HID_Q16_ONE };
	CHECK(annibale_ext_hid_submit_gamepad(&tbl, 0, 110u, ANNIBALE_PAD_BTN_A | ANNIBALE_PAD_SYS_SHARE, axes));
	CHECK(annibale_ext_hid_ring_pop(&s0->ring, &ev) && ev.op == ANNIBALE_EXT_HID_OP_GAMEPAD_STATE &&
	    ev.u.gamepad.buttons_mask == ANNIBALE_PAD_BTN_A &&
	    ev.u.gamepad.axes_q16[ANNIBALE_PAD_AXIS_LX] == ANNIBALE_EXT_HID_Q16_ONE &&
	    ev.u.gamepad.axes_q16[ANNIBALE_PAD_AXIS_LY] == ANNIBALE_EXT_HID_Q16_NEG_ONE &&
	    ev.u.gamepad.axes_q16[ANNIBALE_PAD_AXIS_L2] == 0 &&
	    ev.u.gamepad.axes_q16[ANNIBALE_PAD_AXIS_R2] == ANNIBALE_EXT_HID_Q16_ONE);
	CHECK(annibale_ext_hid_ring_pop(&s0->ring, &ev) && ev.op == ANNIBALE_EXT_HID_OP_KEY &&
	    ev.u.key.usage_page == ANNIBALE_HID_PAGE_CONSUMER &&
	    ev.u.key.usage == ANNIBALE_HID_USAGE_CONS_RECORD_SHARE && ev.u.key.down == 1u);

	/* Switching only consumer buttons emits no duplicate gamepad axis event. */
	CHECK(annibale_ext_hid_submit_gamepad(&tbl, 0, 120u, ANNIBALE_PAD_BTN_A | ANNIBALE_PAD_SYS_HOME, axes));
	CHECK(annibale_ext_hid_ring_pop(&s0->ring, &ev) && ev.op == ANNIBALE_EXT_HID_OP_KEY &&
	    ev.u.key.usage == ANNIBALE_HID_USAGE_CONS_AC_HOME && ev.u.key.down == 1u);
	CHECK(annibale_ext_hid_ring_pop(&s0->ring, &ev) && ev.op == ANNIBALE_EXT_HID_OP_KEY &&
	    ev.u.key.usage == ANNIBALE_HID_USAGE_CONS_RECORD_SHARE && ev.u.key.down == 0u);
	CHECK(s0->ring.count == 0u);

	/* Battery refresh preserves generation and held controls. */
	ps5.battery_pct = 75u;
	CHECK(annibale_ext_hid_set_device(&tbl, &ps5, 130u) == g0);
	CHECK(annibale_ext_hid_ring_pop(&s0->ring, &ev) && ev.op == ANNIBALE_EXT_HID_OP_UPDATE_PROPS);

	/* IMU gating: valid samples pass while active, overflow rejected, disable blocks samples. */
	int32_t bad_imu[3] = { INT32_MIN, 0, 0 };
	int32_t good_imu[3] = { ANNIBALE_EXT_HID_Q16_ONE / 4, -ANNIBALE_EXT_HID_Q16_ONE / 2, ANNIBALE_EXT_HID_Q16_ONE };
	CHECK(!annibale_ext_hid_submit_gamepad_imu(&tbl, 0, 140u, true, bad_imu, 1u));
	CHECK(annibale_ext_hid_submit_gamepad_imu(&tbl, 0, 145u, true, good_imu, 2u));
	CHECK(annibale_ext_hid_ring_pop(&s0->ring, &ev) && ev.op == ANNIBALE_EXT_HID_OP_GAMEPAD_IMU &&
	    (ev.flags & ANNIBALE_EXT_HID_EV_GYRO_SAMPLE) && ev.u.imu.xyz_q16[0] == good_imu[0]);

	struct annibale_ext_hid_output out;
	memset(&out, 0, sizeof(out));
	out.generation = g0;
	out.kind = ANNIBALE_EXT_HID_KIND_GAMEPAD;
	out.slot = 0u;
	out.op = ANNIBALE_EXT_HID_OUT_PAD_MOTION_EN;
	out.value = 0u;
	CHECK(annibale_ext_hid_apply_output(&tbl, &out));
	CHECK(!annibale_ext_hid_submit_gamepad_imu(&tbl, 0, 150u, true, good_imu, 3u));

	/* Motor deduplication vs transient pulses vs all-stop, plus Switch amplitude encoding. */
	CHECK(annibale_ext_hid_encode_motor_intensity(ANNIBALE_EXT_HID_PAD_XBOX, 200u, 0u) == 200u);
	CHECK(annibale_ext_hid_encode_motor_intensity(ANNIBALE_EXT_HID_PAD_SWITCH, 200u, 0u) == 0u);
	CHECK(annibale_ext_hid_encode_motor_intensity(ANNIBALE_EXT_HID_PAD_SWITCH, 120u, 180u) == 180u);

	out.op = ANNIBALE_EXT_HID_OUT_PAD_MOTOR;
	out.channel = 1u;
	out.value = 0x56u;
	out.flags = 0u;
	CHECK(annibale_ext_hid_apply_output(&tbl, &out));
	CHECK(!annibale_ext_hid_apply_output(&tbl, &out)); /* duplicate steady level skipped */
	out.flags = ANNIBALE_EXT_HID_OUT_FLAG_PULSE;
	CHECK(annibale_ext_hid_apply_output(&tbl, &out));  /* pulse always passes */
	CHECK(annibale_ext_hid_apply_output(&tbl, &out));  /* consecutive pulse also passes */
	out.channel = ANNIBALE_EXT_HID_MOTOR_ALL_STOP;
	out.value = 0u;
	out.flags = 0u;
	CHECK(annibale_ext_hid_apply_output(&tbl, &out));
	CHECK(s0->pad_motors[1] == 0u);

	/* RGB output passes on PS5, then direct replacement with Xbox (no RGB) emits neutral + rejects RGB. */
	out.op = ANNIBALE_EXT_HID_OUT_PAD_RGB;
	out.value = 0x30abefu;
	CHECK(annibale_ext_hid_apply_output(&tbl, &out));
	CHECK(!annibale_ext_hid_apply_output(&tbl, &out));

	struct annibale_ext_hid_device_desc xbox = make_pad(0, 0x045eu, 0x0b13u,
	    ANNIBALE_EXT_HID_CAP_PAD_HAPTICS, 65u, "pad-uuid-xbox", "Xbox Wireless Controller");
	uint64_t g1 = annibale_ext_hid_set_device(&tbl, &xbox, 200u);
	CHECK(g1 == 2u);
	/* Prior generation neutral state, Home key release, OP_DETACH, then new OP_ATTACH. */
	CHECK(annibale_ext_hid_ring_pop(&s0->ring, &ev) && ev.generation == g0 &&
	    ev.op == ANNIBALE_EXT_HID_OP_GAMEPAD_STATE && ev.u.gamepad.buttons_mask == 0u &&
	    ev.u.gamepad.axes_q16[ANNIBALE_PAD_AXIS_LX] == 0);
	CHECK(annibale_ext_hid_ring_pop(&s0->ring, &ev) && ev.generation == g0 &&
	    ev.op == ANNIBALE_EXT_HID_OP_KEY && ev.u.key.usage == ANNIBALE_HID_USAGE_CONS_AC_HOME &&
	    ev.u.key.down == 0u);
	CHECK(annibale_ext_hid_ring_pop(&s0->ring, &ev) && ev.generation == g0 &&
	    ev.op == ANNIBALE_EXT_HID_OP_DETACH);
	CHECK(annibale_ext_hid_ring_pop(&s0->ring, &ev) && ev.generation == g1 &&
	    ev.op == ANNIBALE_EXT_HID_OP_ATTACH);

	/* Stale g0 motor and unsupported g1 RGB are both rejected. */
	out.generation = g0;
	out.op = ANNIBALE_EXT_HID_OUT_PAD_MOTOR;
	out.channel = 0u;
	out.value = 0x44u;
	CHECK(!annibale_ext_hid_apply_output(&tbl, &out));
	out.generation = g1;
	out.op = ANNIBALE_EXT_HID_OUT_PAD_RGB;
	out.value = 0x112233u;
	CHECK(!annibale_ext_hid_apply_output(&tbl, &out));
	return 0;
}

static int test_stylus_and_validation_counterexamples(void)
{
	struct annibale_ext_hid_table tbl;
	annibale_ext_hid_table_init(&tbl);

	/* Invalid descriptor checks: bad version, slot out of range, pointer button_count 0, bad battery. */
	struct annibale_ext_hid_device_desc bad = make_ptr(0, 0u, 1u,
	    ANNIBALE_EXT_HID_TRANSPORT_USB, "bad-ptr", "Zero Button Pointer");
	CHECK(!annibale_ext_hid_desc_valid(&bad));
	bad.button_count = 3u;
	bad.slot = ANNIBALE_EXT_HID_MAX_POINTERS;
	CHECK(!annibale_ext_hid_desc_valid(&bad));
	bad.slot = 0u;
	bad.battery_pct = 101u;
	CHECK(!annibale_ext_hid_desc_valid(&bad));
	bad.battery_pct = 50u;
	bad.abi_version = 99u;
	CHECK(!annibale_ext_hid_desc_valid(&bad));

	struct annibale_ext_hid_device_desc pen = make_stylus(0,
	    ANNIBALE_EXT_HID_CAP_STYLUS_TILT | ANNIBALE_EXT_HID_CAP_STYLUS_ERASER,
	    "stylus-uuid-1", "USB-C Active Pen");
	uint64_t g0 = annibale_ext_hid_set_device(&tbl, &pen, 100u);
	CHECK(g0 == 1u);
	int idx = annibale_ext_hid_flat_index(ANNIBALE_EXT_HID_KIND_STYLUS, 0);
	struct annibale_ext_hid_slot *s = &tbl.slots[idx];
	struct annibale_ext_hid_event ev;
	CHECK(annibale_ext_hid_ring_pop(&s->ring, &ev) && ev.op == ANNIBALE_EXT_HID_OP_ATTACH);

	struct annibale_ext_hid_stylus_data sample;
	memset(&sample, 0, sizeof(sample));
	sample.x_q16 = ANNIBALE_EXT_HID_Q16_ONE / 2;
	sample.y_q16 = ANNIBALE_EXT_HID_Q16_ONE * 2; /* clamped to 1.0 */
	sample.tip_pressure_q16 = ANNIBALE_EXT_HID_Q16_ONE / 2;
	sample.in_range = 1u;
	sample.touching = 1u;
	sample.button_mask = 1u;
	CHECK(annibale_ext_hid_submit_stylus(&tbl, 0, 110u, &sample));
	CHECK(annibale_ext_hid_ring_pop(&s->ring, &ev) && ev.op == ANNIBALE_EXT_HID_OP_STYLUS_SAMPLE &&
	    ev.u.stylus.y_q16 == ANNIBALE_EXT_HID_Q16_ONE && ev.u.stylus.touching == 1u);

	/* Detach mid-stroke synthesizes clean lift (touching=0, in_range=0, button_mask=0). */
	pen.present = 0u;
	CHECK(annibale_ext_hid_set_device(&tbl, &pen, 200u) == 0u);
	CHECK(annibale_ext_hid_ring_pop(&s->ring, &ev) && ev.op == ANNIBALE_EXT_HID_OP_STYLUS_SAMPLE &&
	    (ev.flags & ANNIBALE_EXT_HID_EV_SYNTHETIC) &&
	    ev.u.stylus.touching == 0u && ev.u.stylus.in_range == 0u && ev.u.stylus.button_mask == 0u);
	CHECK(annibale_ext_hid_ring_pop(&s->ring, &ev) && ev.op == ANNIBALE_EXT_HID_OP_DETACH);
	return 0;
}

int main(void)
{
	int rc = 0;
	rc |= test_keyboard_lifecycle_and_generation_isolation();
	rc |= test_pointer_coalescing_and_button_transitions();
	rc |= test_gamepad_outputs_imu_and_replacement();
	rc |= test_stylus_and_validation_counterexamples();
	if (rc == 0) {
		printf("test-annibale-ext-hid: all checks passed\n");
	}
	return rc;
}
"""


def main() -> int:
    with tempfile.TemporaryDirectory(prefix="annibale-ext-hid-") as td:
        tmp = Path(td)
        for lang, ext, cc, std in (
            ("c", ".c", "cc", "-std=c11"),
            ("c++", ".cpp", "c++", "-std=c++17"),
        ):
            src = tmp / f"test{ext}"
            exe = tmp / f"test_{lang.replace('+', 'p')}"
            src.write_text(TEST_SRC)
            subprocess.run([
                cc, std, "-Wall", "-Wextra", "-Werror",
                "-fsanitize=address,undefined",
                "-I", str(INC_DIR), str(src), "-o", str(exe),
            ], check=True)
            subprocess.run([str(exe)], check=True, timeout=10)

        # Verify freestanding kernel compilation (C11 and C++17) with strict warnings.
        xcrun = shutil.which("xcrun")
        if xcrun and sys.platform == "darwin":
            sdk = subprocess.check_output(
                [xcrun, "--sdk", "iphoneos", "--show-sdk-path"], text=True
            ).strip()
            for lang, ext, std, extra in (
                ("c", ".c", "-std=c11", ["-Wno-pre-c11-compat"]),
                ("c++", ".cpp", "-std=c++17", ["-Wno-c++98-compat", "-Wno-c++98-compat-pedantic", "-Wno-old-style-cast"]),
            ):
                fs_src = tmp / f"kern{ext}"
                fs_src.write_text(
                    '#include "annibale_ext_hid_state.h"\n'
                    "static uint64_t check_abi(struct annibale_ext_hid_table *t, const struct annibale_ext_hid_device_desc *d) {\n"
                    "    annibale_ext_hid_table_init(t);\n"
                    "    return annibale_ext_hid_set_device(t, d, 1u);\n"
                    "}\n"
                )
                subprocess.run([
                    xcrun, "--sdk", "iphoneos", "clang", "-arch", "arm64",
                    "-isysroot", sdk, "-mkernel", std, "-Weverything", "-Werror",
                    "-Wno-padded", "-Wno-declaration-after-statement",
                    "-Wno-unsafe-buffer-usage", "-Wno-unused-function", *extra,
                    "-I", str(INC_DIR), "-fsyntax-only", str(fs_src),
                ], check=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
