#!/usr/bin/env python3
"""Host ASan+UBSan (C11 + C++17) unit & fuzz tests for annibale_hid_parser.h."""
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
INC_DIR = ROOT / "xnu/files/bsd/dev/annibale"
SYS_DIR = ROOT / "xnu/files/bsd"

TEST_SRC = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "annibale_hid_parser.h"

#define CHECK(expr) do { \
	if (!(expr)) { \
		fprintf(stderr, "FAIL %s:%d: %s\n", __func__, __LINE__, #expr); \
		return 1; \
	} \
} while (0)

struct capture_state {
	uint32_t key_count;
	struct {
		uint16_t page;
		uint16_t usage;
		bool down;
	} keys[64];
	uint32_t ptr_count;
	uint32_t ptr_buttons;
	int32_t ptr_dx;
	int32_t ptr_dy;
	int32_t ptr_sx;
	int32_t ptr_sy;
	uint32_t pad_count;
	uint32_t pad_buttons;
	int32_t pad_axes[ANNIBALE_EXT_HID_MAX_GAMEPAD_AXES];
	uint32_t sty_count;
	struct annibale_ext_hid_stylus_data sty;
};

static void cap_key(void *ctx, uint16_t page, uint16_t usage, bool down)
{
	struct capture_state *c = (struct capture_state *)ctx;
	if (c->key_count < 64u) {
		c->keys[c->key_count].page = page;
		c->keys[c->key_count].usage = usage;
		c->keys[c->key_count].down = down;
		c->key_count++;
	}
}

static void cap_ptr(void *ctx, uint32_t buttons, int32_t dx_q16, int32_t dy_q16,
    int32_t sx_q16, int32_t sy_q16)
{
	struct capture_state *c = (struct capture_state *)ctx;
	c->ptr_count++;
	c->ptr_buttons = buttons;
	c->ptr_dx = dx_q16;
	c->ptr_dy = dy_q16;
	c->ptr_sx = sx_q16;
	c->ptr_sy = sy_q16;
}

static void cap_pad(void *ctx, uint32_t buttons,
    const int32_t axes_q16[ANNIBALE_EXT_HID_MAX_GAMEPAD_AXES])
{
	struct capture_state *c = (struct capture_state *)ctx;
	c->pad_count++;
	c->pad_buttons = buttons;
	memcpy(c->pad_axes, axes_q16, sizeof(c->pad_axes));
}

static void cap_sty(void *ctx, const struct annibale_ext_hid_stylus_data *sample)
{
	struct capture_state *c = (struct capture_state *)ctx;
	c->sty_count++;
	c->sty = *sample;
}

static const struct annibale_hid_emit_ops kCapOps = {
	cap_key,
	cap_ptr,
	cap_pad,
	cap_sty,
};

static int test_queue_hdr_abi(void)
{
	CHECK(sizeof(struct annibale_iohid_resource_queue_hdr) == 24u);
	CHECK(offsetof(struct annibale_iohid_resource_queue_hdr, direction) == 0u);
	CHECK(offsetof(struct annibale_iohid_resource_queue_hdr, type) == 4u);
	CHECK(offsetof(struct annibale_iohid_resource_queue_hdr, report_id_flags) == 8u);
	CHECK(offsetof(struct annibale_iohid_resource_queue_hdr, length) == 12u);
	CHECK(offsetof(struct annibale_iohid_resource_queue_hdr, token) == 16u);
	return 0;
}

static int test_boot_keyboard_consumer_globe_and_leds(void)
{
	/* Composite BT keyboard: Report ID 1 (Boot Kbd + 5-bit LEDs), ID 2 (Consumer), ID 3 (Apple Fn). */
	static const uint8_t desc[] = {
		0x05, 0x01,       /* Usage Page (Generic Desktop) */
		0x09, 0x06,       /* Usage (Keyboard) */
		0xa1, 0x01,       /* Collection (Application) */
		0x85, 0x01,       /*   Report ID (1) */
		0x05, 0x07,       /*   Usage Page (Keyboard/Keypad) */
		0x19, 0xe0,       /*   Usage Minimum (224) */
		0x29, 0xe7,       /*   Usage Maximum (231) */
		0x15, 0x00,       /*   Logical Minimum (0) */
		0x25, 0x01,       /*   Logical Maximum (1) */
		0x75, 0x01,       /*   Report Size (1) */
		0x95, 0x08,       /*   Report Count (8) */
		0x81, 0x02,       /*   Input (Data, Var, Abs) */
		0x95, 0x01,       /*   Report Count (1) */
		0x75, 0x08,       /*   Report Size (8) */
		0x81, 0x01,       /*   Input (Const) */
		0x95, 0x05,       /*   Report Count (5) */
		0x75, 0x01,       /*   Report Size (1) */
		0x05, 0x08,       /*   Usage Page (LEDs) */
		0x19, 0x01,       /*   Usage Minimum (Num Lock) */
		0x29, 0x05,       /*   Usage Maximum (Kana) */
		0x91, 0x02,       /*   Output (Data, Var, Abs) */
		0x95, 0x01,       /*   Report Count (1) */
		0x75, 0x03,       /*   Report Size (3) */
		0x91, 0x01,       /*   Output (Const) */
		0x95, 0x06,       /*   Report Count (6) */
		0x75, 0x08,       /*   Report Size (8) */
		0x15, 0x00,       /*   Logical Minimum (0) */
		0x25, 0x65,       /*   Logical Maximum (101) */
		0x05, 0x07,       /*   Usage Page (Keyboard/Keypad) */
		0x19, 0x00,       /*   Usage Minimum (0) */
		0x29, 0x65,       /*   Usage Maximum (101) */
		0x81, 0x00,       /*   Input (Data, Array) */
		0xc0,             /* End Collection */

		0x05, 0x0c,       /* Usage Page (Consumer) */
		0x09, 0x01,       /* Usage (Consumer Control) */
		0xa1, 0x01,       /* Collection (Application) */
		0x85, 0x02,       /*   Report ID (2) */
		0x15, 0x00,       /*   Logical Minimum (0) */
		0x25, 0x01,       /*   Logical Maximum (1) */
		0x75, 0x01,       /*   Report Size (1) */
		0x95, 0x04,       /*   Report Count (4) */
		0x09, 0xe9,       /*   Usage (Volume Increment) */
		0x09, 0xea,       /*   Usage (Volume Decrement) */
		0x09, 0xcd,       /*   Usage (Play/Pause) */
		0x0a, 0x9d, 0x02, /*   Usage (AC Keyboard Layout / Globe) */
		0x81, 0x02,       /*   Input (Data, Var, Abs) */
		0x75, 0x04,       /*   Report Size (4) */
		0x95, 0x01,       /*   Report Count (1) */
		0x81, 0x01,       /*   Input (Const) */
		0xc0,             /* End Collection */

		0x06, 0x00, 0xff, /* Usage Page (Apple Vendor 0xff00) */
		0x09, 0x03,       /* Usage (Fn/Globe) */
		0xa1, 0x01,       /* Collection (Application) */
		0x85, 0x03,       /*   Report ID (3) */
		0x09, 0x03,       /*   Usage (Fn/Globe) */
		0x15, 0x00,       /*   Logical Minimum (0) */
		0x25, 0x01,       /*   Logical Maximum (1) */
		0x75, 0x01,       /*   Report Size (1) */
		0x95, 0x01,       /*   Report Count (1) */
		0x81, 0x02,       /*   Input (Data, Var, Abs) */
		0x75, 0x07,       /*   Report Size (7) */
		0x95, 0x01,       /*   Report Count (1) */
		0x81, 0x01,       /*   Input (Const) */
		0xc0,             /* End Collection */
	};

	struct annibale_hid_parsed p;
	CHECK(annibale_hid_parse_descriptor(desc, sizeof(desc), 0, 0, &p));
	CHECK(p.valid);
	CHECK(p.kind == ANNIBALE_EXT_HID_KIND_KEYBOARD);
	CHECK(p.uses_report_ids);
	CHECK((p.caps & ANNIBALE_EXT_HID_CAP_KBD_LEDS) != 0u);
	CHECK((p.caps & ANNIBALE_EXT_HID_CAP_CONSUMER_KEYS) != 0u);
	CHECK((p.caps & ANNIBALE_EXT_HID_CAP_GLOBE_KEY) != 0u);
	CHECK(p.led_map.present && p.led_map.report_id == 1u);
	CHECK(p.led_map.num_bit == 0u && p.led_map.caps_bit == 1u && p.led_map.scroll_bit == 2u);

	struct annibale_hid_decode_state st;
	memset(&st, 0, sizeof(st));
	struct capture_state cap;

	/* Press Left Shift (bit 1 -> 0xe1) + 'a' (0x04) + 'b' (0x05). */
	const uint8_t r1[] = { 0x01, 0x02, 0x00, 0x04, 0x05, 0x00, 0x00, 0x00, 0x00 };
	memset(&cap, 0, sizeof(cap));
	CHECK(annibale_hid_parse_report(&p, &st, 0, r1, sizeof(r1), &kCapOps, &cap));
	CHECK(cap.key_count == 3u);
	CHECK(cap.keys[0].page == 0x07u && cap.keys[0].usage == 0xe1u && cap.keys[0].down);
	CHECK(cap.keys[1].page == 0x07u && cap.keys[1].usage == 0x04u && cap.keys[1].down);
	CHECK(cap.keys[2].page == 0x07u && cap.keys[2].usage == 0x05u && cap.keys[2].down);

	/* Repeat identical report: zero redundant transitions emitted. */
	memset(&cap, 0, sizeof(cap));
	CHECK(annibale_hid_parse_report(&p, &st, 0, r1, sizeof(r1), &kCapOps, &cap));
	CHECK(cap.key_count == 0u);

	/* Phantom ErrorRollOver (0x01 across array): must NOT release held keys. */
	const uint8_t r_phantom[] = { 0x01, 0x02, 0x00, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01 };
	memset(&cap, 0, sizeof(cap));
	CHECK(annibale_hid_parse_report(&p, &st, 0, r_phantom, sizeof(r_phantom), &kCapOps, &cap));
	CHECK(cap.key_count == 0u);

	/* Release 'a' and Left Shift, keep 'b' (regular key releases before modifier). */
	const uint8_t r2[] = { 0x01, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00 };
	memset(&cap, 0, sizeof(cap));
	CHECK(annibale_hid_parse_report(&p, &st, 0, r2, sizeof(r2), &kCapOps, &cap));
	CHECK(cap.key_count == 2u);
	CHECK(cap.keys[0].usage == 0x04u && !cap.keys[0].down);
	CHECK(cap.keys[1].usage == 0xe1u && !cap.keys[1].down);

	/* Consumer Volume Up (bit 0 -> 0xe9) + Play/Pause (bit 2 -> 0xcd). */
	const uint8_t r_cons[] = { 0x02, 0x05 };
	memset(&cap, 0, sizeof(cap));
	CHECK(annibale_hid_parse_report(&p, &st, 0, r_cons, sizeof(r_cons), &kCapOps, &cap));
	CHECK(cap.key_count == 2u);
	CHECK(cap.keys[0].page == 0x0cu && cap.keys[0].usage == 0xe9u && cap.keys[0].down);
	CHECK(cap.keys[1].page == 0x0cu && cap.keys[1].usage == 0xcdu && cap.keys[1].down);

	/* Apple Fn/Globe press & release on Report ID 3 (must not disturb ID 1 or ID 2). */
	const uint8_t r_fn1[] = { 0x03, 0x01 };
	memset(&cap, 0, sizeof(cap));
	CHECK(annibale_hid_parse_report(&p, &st, 0, r_fn1, sizeof(r_fn1), &kCapOps, &cap));
	CHECK(cap.key_count == 1u);
	CHECK(cap.keys[0].page == 0xff00u && cap.keys[0].usage == 0x0003u && cap.keys[0].down);

	const uint8_t r_fn0[] = { 0x03, 0x00 };
	memset(&cap, 0, sizeof(cap));
	CHECK(annibale_hid_parse_report(&p, &st, 0, r_fn0, sizeof(r_fn0), &kCapOps, &cap));
	CHECK(cap.key_count == 1u);
	CHECK(cap.keys[0].page == 0xff00u && cap.keys[0].usage == 0x0003u && !cap.keys[0].down);

	/* Encode Caps Lock LED (bit 1 -> 0x02) and all 3 LEDs (0x07); report_id returned separately. */
	uint8_t led_id = 0u;
	uint8_t led_buf[8] = { 0 };
	size_t n = annibale_hid_encode_kbd_led_report(&p, 0x02u, &led_id, led_buf);
	CHECK(n == 1u && led_id == 1u && led_buf[0] == 0x02u);
	n = annibale_hid_encode_kbd_led_report(&p, 0x07u, &led_id, led_buf);
	CHECK(n == 1u && led_id == 1u && led_buf[0] == 0x07u);
	return 0;
}

static int test_nkro_bitmap_keyboard(void)
{
	/* Report-ID-less NKRO keyboard: 8 modifier bits + 120 key bitmap bits (0x00..0x77). */
	static const uint8_t desc[] = {
		0x05, 0x01, 0x09, 0x06, 0xa1, 0x01,
		0x05, 0x07, 0x19, 0xe0, 0x29, 0xe7, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02,
		0x05, 0x07, 0x19, 0x00, 0x29, 0x77, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x78, 0x81, 0x02,
		0xc0,
	};
	struct annibale_hid_parsed p;
	CHECK(annibale_hid_parse_descriptor(desc, sizeof(desc), 0, 0, &p));
	CHECK(p.kind == ANNIBALE_EXT_HID_KIND_KEYBOARD && !p.uses_report_ids);

	struct annibale_hid_decode_state st;
	memset(&st, 0, sizeof(st));
	struct capture_state cap;
	uint8_t r[16];
	memset(r, 0, sizeof(r));
	r[0] = 0x08u;          /* Left GUI (0xe3) */
	r[1] = (1u << 4);      /* Usage 0x04 ('a') */
	r[2] = (1u << 2);      /* Usage 0x0a ('g') */
	memset(&cap, 0, sizeof(cap));
	CHECK(annibale_hid_parse_report(&p, &st, 0, r, sizeof(r), &kCapOps, &cap));
	CHECK(cap.key_count == 3u);
	CHECK(cap.keys[0].usage == 0xe3u && cap.keys[0].down);
	CHECK(cap.keys[1].usage == 0x04u && cap.keys[1].down);
	CHECK(cap.keys[2].usage == 0x0au && cap.keys[2].down);

	memset(r, 0, sizeof(r));
	memset(&cap, 0, sizeof(cap));
	CHECK(annibale_hid_parse_report(&p, &st, 0, r, sizeof(r), &kCapOps, &cap));
	CHECK(cap.key_count == 3u);
	CHECK(!cap.keys[0].down && !cap.keys[1].down && !cap.keys[2].down);
	return 0;
}

static int test_mouse_12bit_and_hscroll(void)
{
	/* 5 buttons + 3 pad bits + 12-bit signed X/Y (-2047..+2047) + 8-bit Wheel + 8-bit AC Pan. */
	static const uint8_t desc[] = {
		0x05, 0x01, 0x09, 0x02, 0xa1, 0x01,
		0x09, 0x01, 0xa1, 0x00,
		0x05, 0x09, 0x19, 0x01, 0x29, 0x05, 0x15, 0x00, 0x25, 0x01, 0x95, 0x05, 0x75, 0x01, 0x81, 0x02,
		0x95, 0x01, 0x75, 0x03, 0x81, 0x01,
		0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x16, 0x01, 0xf8, 0x26, 0xff, 0x07, 0x75, 0x0c, 0x95, 0x02, 0x81, 0x06,
		0x09, 0x38, 0x15, 0x81, 0x25, 0x7f, 0x75, 0x08, 0x95, 0x01, 0x81, 0x06,
		0x05, 0x0c, 0x0a, 0x38, 0x02, 0x15, 0x81, 0x25, 0x7f, 0x75, 0x08, 0x95, 0x01, 0x81, 0x06,
		0xc0, 0xc0,
	};
	struct annibale_hid_parsed p;
	CHECK(annibale_hid_parse_descriptor(desc, sizeof(desc), 0, 0, &p));
	CHECK(p.kind == ANNIBALE_EXT_HID_KIND_POINTER);
	CHECK(p.button_count == 5u && p.scroll_axes == 2u);

	struct annibale_hid_decode_state st;
	memset(&st, 0, sizeof(st));
	struct capture_state cap;
	/* buttons = 0x15 (btn 1,3,5); dx = -12 (0xff4), dy = +25 (0x019); wheel = -2; pan = +3. */
	/* 12-bit packed: byte1 = 0xf4, byte2 = (0x9 << 4) | 0x0f = 0x9f, byte3 = 0x01. */
	const uint8_t r[] = { 0x15u, 0xf4u, 0x9fu, 0x01u, 0xfeu, 0x03u };
	memset(&cap, 0, sizeof(cap));
	CHECK(annibale_hid_parse_report(&p, &st, 0, r, sizeof(r), &kCapOps, &cap));
	CHECK(cap.ptr_count == 1u);
	CHECK(cap.ptr_buttons == 0x15u);
	CHECK(cap.ptr_dx == (-12 * ANNIBALE_EXT_HID_Q16_ONE));
	CHECK(cap.ptr_dy == (25 * ANNIBALE_EXT_HID_Q16_ONE));
	CHECK(cap.ptr_sy == (-2 * ANNIBALE_EXT_HID_Q16_ONE));
	CHECK(cap.ptr_sx == (3 * ANNIBALE_EXT_HID_Q16_ONE));
	return 0;
}

static int test_gamepad_xbox_and_ps5_profiles(void)
{
	/* Gamepad with Report ID 1: 4x16-bit sticks (0..65535), 2x10-bit triggers (0..1023),
	 * 4-bit Hat (0..7), 16 buttons, Consumer Home/Back/Menu/Record. */
	static const uint8_t desc[] = {
		0x05, 0x01, 0x09, 0x05, 0xa1, 0x01,
		0x85, 0x01,
		0x09, 0x30, 0x09, 0x31, 0x09, 0x32, 0x09, 0x35,
		0x15, 0x00, 0x27, 0xff, 0xff, 0x00, 0x00, 0x75, 0x10, 0x95, 0x04, 0x81, 0x02,
		0x05, 0x02, 0x09, 0xc5, 0x09, 0xc4,
		0x15, 0x00, 0x26, 0xff, 0x03, 0x75, 0x0a, 0x95, 0x02, 0x81, 0x02,
		0x75, 0x04, 0x95, 0x01, 0x81, 0x01, /* 4-bit pad */
		0x05, 0x01, 0x09, 0x39, 0x15, 0x00, 0x25, 0x07, 0x75, 0x04, 0x95, 0x01, 0x81, 0x42,
		0x05, 0x09, 0x19, 0x01, 0x29, 0x10, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x10, 0x81, 0x02,
		0x05, 0x0c, 0x0a, 0x23, 0x02, 0x0a, 0x24, 0x02, 0x09, 0xb2,
		0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x03, 0x81, 0x02,
		0x75, 0x05, 0x95, 0x01, 0x81, 0x01,
		0xc0,
	};
	struct annibale_hid_parsed p;
	CHECK(annibale_hid_parse_descriptor(desc, sizeof(desc), 0, 0, &p));
	CHECK(p.kind == ANNIBALE_EXT_HID_KIND_GAMEPAD);

	struct annibale_hid_decode_state st;
	memset(&st, 0, sizeof(st));
	struct capture_state cap;
	/* ID=1; LX=0 (-1.0), LY=65535 (+1.0), RX=32768 (~0), RY=32767 (~0);
	 * L2=1023 (0x3ff), R2=512 (0x200) -> 20 bits + 4 pad + 4 hat=1 (UP+RIGHT) = 28 bits (3.5 bytes -> 4 bytes? Wait:
	 * bit 0..63 = 4*16 sticks (8 bytes)
	 * bit 64..73 = L2 (10 bits) = 0x3ff
	 * bit 74..83 = R2 (10 bits) = 0x200
	 * bit 84..87 = 4 pad = 0
	 * bit 88..91 = 4 hat = 1 (UP|RIGHT)
	 * bit 92..107 = 16 buttons: bit0 (btn1=A on Xbox, X on PS5), bit3 (btn4=X on Xbox, Y on PS5), bit11 (btn12=Menu on Xbox)
	 * bit 108..110 = 3 consumer bits (Home=1, Back=0, Record=1 -> 0b101)
	 * bit 111..115 = 5 pad -> total 116 bits -> 15 bytes payload + 1 ID = 16 bytes. */
	uint8_t r[16];
	memset(r, 0, sizeof(r));
	r[0] = 0x01u;
	/* LX=0 */
	r[1] = 0x00u; r[2] = 0x00u;
	/* LY=65535 */
	r[3] = 0xffu; r[4] = 0xffu;
	/* RX=32768 */
	r[5] = 0x00u; r[6] = 0x80u;
	/* RY=32767 */
	r[7] = 0xffu; r[8] = 0x7fu;
	/* L2=1023 (bits 64..73 -> r[9]=0xff, r[10] low2=0x03); R2=512 (bits 74..83 -> bit 83=1 -> r[11] bit 3=0x08) */
	r[9] = 0xffu;
	r[10] = 0x03u;
	r[11] = 0x08u;
	/* Hat=1 at bits 88..91 (r[12] low nibble); buttons bits 92..107: btn1(b0)=1, btn4(b3)=1 -> low nibble of buttons=0x9 -> r[12] high nibble=0x9; btn12(b11)=1 -> r[13] bit 7=0x80 */
	r[12] = 0x91u;
	r[13] = 0x80u;
	/* Consumer bits 108..110 -> r[14] bits 4..6 = 0b101 -> 0x50 */
	r[14] = 0x50u;

	memset(&cap, 0, sizeof(cap));
	CHECK(annibale_hid_parse_report(&p, &st, ANNIBALE_EXT_HID_PAD_XBOX, r, sizeof(r), &kCapOps, &cap));
	CHECK(cap.pad_count == 1u);
	CHECK(cap.pad_axes[ANNIBALE_PAD_AXIS_LX] == ANNIBALE_EXT_HID_Q16_NEG_ONE);
	CHECK(cap.pad_axes[ANNIBALE_PAD_AXIS_LY] == ANNIBALE_EXT_HID_Q16_ONE);
	CHECK(cap.pad_axes[ANNIBALE_PAD_AXIS_RX] >= -2 && cap.pad_axes[ANNIBALE_PAD_AXIS_RX] <= 2);
	CHECK(cap.pad_axes[ANNIBALE_PAD_AXIS_L2] == ANNIBALE_EXT_HID_Q16_ONE);
	CHECK(cap.pad_axes[ANNIBALE_PAD_AXIS_R2] > 32700 && cap.pad_axes[ANNIBALE_PAD_AXIS_R2] < 32900);
	CHECK((cap.pad_buttons & ANNIBALE_PAD_BTN_DPAD_UP) != 0u);
	CHECK((cap.pad_buttons & ANNIBALE_PAD_BTN_DPAD_RIGHT) != 0u);
	CHECK((cap.pad_buttons & ANNIBALE_PAD_BTN_A) != 0u);
	CHECK((cap.pad_buttons & ANNIBALE_PAD_BTN_X) != 0u);
	CHECK((cap.pad_buttons & ANNIBALE_PAD_SYS_MENU) != 0u);
	CHECK((cap.pad_buttons & ANNIBALE_PAD_SYS_HOME) != 0u);
	CHECK((cap.pad_buttons & ANNIBALE_PAD_SYS_SHARE) != 0u);

	/* Same report under PS5 profile: btn1=X (Square), btn4=Y (Triangle). */
	memset(&cap, 0, sizeof(cap));
	CHECK(annibale_hid_parse_report(&p, &st, ANNIBALE_EXT_HID_PAD_PS5, r, sizeof(r), &kCapOps, &cap));
	CHECK((cap.pad_buttons & ANNIBALE_PAD_BTN_X) != 0u);
	CHECK((cap.pad_buttons & ANNIBALE_PAD_BTN_Y) != 0u);
	CHECK((cap.pad_buttons & ANNIBALE_PAD_BTN_A) == 0u);
	return 0;
}

static int test_stylus_digitizer(void)
{
	/* Stylus: Tip, Barrel, Eraser, InRange (4 bits + 4 pad), X(16), Y(16), Pressure(12+4pad), TiltX(8), TiltY(8). */
	static const uint8_t desc[] = {
		0x05, 0x0d, 0x09, 0x02, 0xa1, 0x01,
		0x09, 0x20, 0xa1, 0x00,
		0x09, 0x42, 0x09, 0x44, 0x09, 0x45, 0x09, 0x32,
		0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x04, 0x81, 0x02,
		0x75, 0x04, 0x95, 0x01, 0x81, 0x01,
		0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x15, 0x00, 0x26, 0xff, 0x7f, 0x75, 0x10, 0x95, 0x02, 0x81, 0x02,
		0x05, 0x0d, 0x09, 0x30, 0x15, 0x00, 0x26, 0xff, 0x0f, 0x75, 0x0c, 0x95, 0x01, 0x81, 0x02,
		0x75, 0x04, 0x95, 0x01, 0x81, 0x01,
		0x09, 0x3d, 0x09, 0x3e, 0x15, 0xa6, 0x25, 0x5a, 0x75, 0x08, 0x95, 0x02, 0x81, 0x02,
		0xc0, 0xc0,
	};
	struct annibale_hid_parsed p;
	CHECK(annibale_hid_parse_descriptor(desc, sizeof(desc), 0, 0, &p));
	CHECK(p.kind == ANNIBALE_EXT_HID_KIND_STYLUS);
	CHECK((p.caps & ANNIBALE_EXT_HID_CAP_STYLUS_TILT) != 0u);
	CHECK((p.caps & ANNIBALE_EXT_HID_CAP_STYLUS_ERASER) != 0u);
	CHECK((p.caps & ANNIBALE_EXT_HID_CAP_STYLUS_BARREL) != 0u);

	struct annibale_hid_decode_state st;
	memset(&st, 0, sizeof(st));
	struct capture_state cap;
	/* Tip=1, Barrel=1, Eraser=0, InRange=1 -> 0x0b; X=16384, Y=32767, Pressure=4095, TiltX=-45 (0xd3), TiltY=+90 (0x5a). */
	const uint8_t r[] = { 0x0bu, 0x00u, 0x40u, 0xffu, 0x7fu, 0xffu, 0x0fu, 0xd3u, 0x5au };
	memset(&cap, 0, sizeof(cap));
	CHECK(annibale_hid_parse_report(&p, &st, 0, r, sizeof(r), &kCapOps, &cap));
	CHECK(cap.sty_count == 1u);
	CHECK(cap.sty.in_range == 1u && cap.sty.touching == 1u && cap.sty.button_mask == 1u && cap.sty.eraser == 0u);
	CHECK(cap.sty.tip_pressure_q16 == ANNIBALE_EXT_HID_Q16_ONE);
	CHECK(cap.sty.x_q16 > 32700 && cap.sty.x_q16 < 32850);
	CHECK(cap.sty.y_q16 == ANNIBALE_EXT_HID_Q16_ONE);
	CHECK(cap.sty.tilt_x_q16 == (-45 * ANNIBALE_EXT_HID_Q16_ONE));
	CHECK(cap.sty.tilt_y_q16 == (90 * ANNIBALE_EXT_HID_Q16_ONE));
	return 0;
}

static int test_push_pop_and_malformed_descriptors(void)
{
	/* Valid Push/Pop restoring Usage Page (Keyboard). */
	static const uint8_t push_pop_ok[] = {
		0x05, 0x01, 0x09, 0x06, 0xa1, 0x01,
		0x05, 0x07, 0xa4, /* Push (page 0x07) */
		0x05, 0x08,       /* Change to LED page */
		0xb4,             /* Pop (back to 0x07) */
		0x19, 0xe0, 0x29, 0xe7, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02,
		0xc0,
	};
	struct annibale_hid_parsed p;
	CHECK(annibale_hid_parse_descriptor(push_pop_ok, sizeof(push_pop_ok), 0, 0, &p));
	CHECK(p.kind == ANNIBALE_EXT_HID_KIND_KEYBOARD && p.field_count == 1u && p.fields[0].usage_page == 0x07u);

	/* Malformed descriptors must cleanly return false without UB/OOB. */
	const uint8_t d_trunc_short[] = { 0x05 };
	const uint8_t d_trunc_long[]  = { 0xfe, 0x10, 0x01, 0x02 };
	const uint8_t d_pop_empty[]   = { 0xb4 };
	const uint8_t d_push_ovf[]    = { 0xa4, 0xa4, 0xa4, 0xa4, 0xa4, 0xa4, 0xa4, 0xa4, 0xa4 };
	const uint8_t d_unclosed[]    = { 0x05, 0x01, 0x09, 0x06, 0xa1, 0x01 };
	const uint8_t d_extra_end[]   = { 0xc0 };
	const uint8_t d_bad_size[]    = { 0x05, 0x01, 0x09, 0x06, 0xa1, 0x01, 0x75, 0x40, 0x95, 0x01, 0x81, 0x02, 0xc0 };
	const uint8_t d_no_fields[]   = { 0x05, 0x01, 0x09, 0x06, 0xa1, 0x01, 0xc0 };
	const uint8_t d_unknown[]     = { 0x06, 0x99, 0xff, 0x09, 0x01, 0xa1, 0x01, 0x75, 0x08, 0x95, 0x01, 0x81, 0x02, 0xc0 };
	const uint8_t d_zero_id[]     = { 0x05, 0x01, 0x09, 0x06, 0xa1, 0x01, 0x85, 0x00, 0x75, 0x08, 0x95, 0x01, 0x81, 0x02, 0xc0 };

	CHECK(!annibale_hid_parse_descriptor(NULL, 10, 0, 0, &p));
	CHECK(!annibale_hid_parse_descriptor(d_trunc_short, 0, 0, 0, &p));
	CHECK(!annibale_hid_parse_descriptor(d_trunc_short, sizeof(d_trunc_short), 0, 0, &p));
	CHECK(!annibale_hid_parse_descriptor(d_trunc_long, sizeof(d_trunc_long), 0, 0, &p));
	CHECK(!annibale_hid_parse_descriptor(d_pop_empty, sizeof(d_pop_empty), 0, 0, &p));
	CHECK(!annibale_hid_parse_descriptor(d_push_ovf, sizeof(d_push_ovf), 0, 0, &p));
	CHECK(!annibale_hid_parse_descriptor(d_unclosed, sizeof(d_unclosed), 0, 0, &p));
	CHECK(!annibale_hid_parse_descriptor(d_extra_end, sizeof(d_extra_end), 0, 0, &p));
	CHECK(!annibale_hid_parse_descriptor(d_bad_size, sizeof(d_bad_size), 0, 0, &p));
	CHECK(!annibale_hid_parse_descriptor(d_no_fields, sizeof(d_no_fields), 0, 0, &p));
	CHECK(!annibale_hid_parse_descriptor(d_unknown, sizeof(d_unknown), 0, 0, &p));
	CHECK(!annibale_hid_parse_descriptor(d_zero_id, sizeof(d_zero_id), 0, 0, &p));

	/* Hint fallback allows vendor descriptor when caller supplies PrimaryUsagePage/Usage. */
	CHECK(annibale_hid_parse_descriptor(d_unknown, sizeof(d_unknown), 0x01, 0x06, &p));
	CHECK(p.kind == ANNIBALE_EXT_HID_KIND_KEYBOARD);

	/* Truncated / empty reports return cleanly without crashing. */
	struct annibale_hid_decode_state st;
	memset(&st, 0, sizeof(st));
	struct capture_state cap;
	memset(&cap, 0, sizeof(cap));
	CHECK(!annibale_hid_parse_report(&p, &st, 0, NULL, 0, &kCapOps, &cap));
	CHECK(!annibale_hid_parse_report(&p, &st, 0, d_trunc_short, 0, &kCapOps, &cap));
	return 0;
}

static int test_consumer_first_and_secondary_report_guard(void)
{
	/* Bluetooth mouse whose Consumer Control collection precedes Mouse collection. */
	static const uint8_t mouse_after_cons[] = {
		0x05, 0x0c,       /* Usage Page (Consumer) */
		0x09, 0x01,       /* Usage (Consumer Control) */
		0xa1, 0x01,       /* Collection (Application) */
		0x85, 0x02,       /*   Report ID (2) */
		0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x02,
		0x09, 0xe9, 0x09, 0xea, 0x81, 0x02,
		0x75, 0x06, 0x95, 0x01, 0x81, 0x01,
		0xc0,
		0x05, 0x01,       /* Usage Page (Generic Desktop) */
		0x09, 0x02,       /* Usage (Mouse) */
		0xa1, 0x01,       /* Collection (Application) */
		0x85, 0x01,       /*   Report ID (1) */
		0x05, 0x09, 0x19, 0x01, 0x29, 0x03, 0x15, 0x00, 0x25, 0x01,
		0x75, 0x01, 0x95, 0x03, 0x81, 0x02,
		0x75, 0x05, 0x95, 0x01, 0x81, 0x01,
		0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x15, 0x81, 0x25, 0x7f,
		0x75, 0x08, 0x95, 0x02, 0x81, 0x06,
		0xc0,
	};
	struct annibale_hid_parsed p;
	CHECK(annibale_hid_parse_descriptor(mouse_after_cons, sizeof(mouse_after_cons), 0, 0, &p));
	CHECK(p.kind == ANNIBALE_EXT_HID_KIND_POINTER);
	CHECK(p.button_count == 3u);

	struct annibale_hid_decode_state st;
	memset(&st, 0, sizeof(st));
	struct capture_state cap;
	/* Secondary Consumer Report ID 2 must NOT emit a phantom zero pointer event. */
	const uint8_t cons_rep[] = { 0x02, 0x01 };
	memset(&cap, 0, sizeof(cap));
	CHECK(!annibale_hid_parse_report(&p, &st, 0, cons_rep, sizeof(cons_rep), &kCapOps, &cap));
	CHECK(cap.ptr_count == 0u);

	/* Mouse Report ID 1 decodes buttons + dx/dy cleanly. */
	const uint8_t ptr_rep[] = { 0x01, 0x01, 0x0a, 0xf6 };
	memset(&cap, 0, sizeof(cap));
	CHECK(annibale_hid_parse_report(&p, &st, 0, ptr_rep, sizeof(ptr_rep), &kCapOps, &cap));
	CHECK(cap.ptr_count == 1u && cap.ptr_buttons == 1u);
	CHECK(cap.ptr_dx == (10 << 16) && cap.ptr_dy == -(10 << 16));

	/* Extended 32-bit Local Usage (page=0x0001, usage=0x0005 Gamepad) after Consumer Control. */
	static const uint8_t pad_after_cons[] = {
		0x05, 0x0c, 0x09, 0x01, 0xa1, 0x01,
		0x85, 0x02, 0x09, 0xe9, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x01, 0x81, 0x02,
		0x75, 0x07, 0x95, 0x01, 0x81, 0x01, 0xc0,
		0x0b, 0x05, 0x00, 0x01, 0x00, /* Extended Usage: Generic Desktop / Gamepad */
		0xa1, 0x01,
		0x85, 0x01,
		0x05, 0x09, 0x19, 0x01, 0x29, 0x04, 0x15, 0x00, 0x25, 0x01,
		0x75, 0x01, 0x95, 0x04, 0x81, 0x02,
		0x75, 0x04, 0x95, 0x01, 0x81, 0x01,
		0xc0,
	};
	CHECK(annibale_hid_parse_descriptor(pad_after_cons, sizeof(pad_after_cons), 0, 0, &p));
	CHECK(p.kind == ANNIBALE_EXT_HID_KIND_GAMEPAD);

	/* Keyboard collection followed by Mouse collection retains primary Keyboard kind. */
	static const uint8_t kbd_then_mouse[] = {
		0x05, 0x01, 0x09, 0x06, 0xa1, 0x01,
		0x85, 0x01, 0x05, 0x07, 0x19, 0xe0, 0x29, 0xe7,
		0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02,
		0xc0,
		0x05, 0x01, 0x09, 0x02, 0xa1, 0x01,
		0x85, 0x02, 0x05, 0x09, 0x19, 0x01, 0x29, 0x02,
		0x75, 0x01, 0x95, 0x02, 0x81, 0x02,
		0x75, 0x06, 0x95, 0x01, 0x81, 0x01,
		0xc0,
	};
	CHECK(annibale_hid_parse_descriptor(kbd_then_mouse, sizeof(kbd_then_mouse), 0, 0, &p));
	CHECK(p.kind == ANNIBALE_EXT_HID_KIND_KEYBOARD);
	return 0;
}

int main(void)
{
	if (test_queue_hdr_abi() != 0) return 1;
	if (test_boot_keyboard_consumer_globe_and_leds() != 0) return 1;
	if (test_nkro_bitmap_keyboard() != 0) return 1;
	if (test_mouse_12bit_and_hscroll() != 0) return 1;
	if (test_gamepad_xbox_and_ps5_profiles() != 0) return 1;
	if (test_stylus_digitizer() != 0) return 1;
	if (test_push_pop_and_malformed_descriptors() != 0) return 1;
	if (test_consumer_first_and_secondary_report_guard() != 0) return 1;
	puts("annibale_hid_parser: all tests passed");
	return 0;
}
"""


def run_build_and_test(compiler: str, std_flag: str, ext: str) -> None:
    with tempfile.TemporaryDirectory() as td:
        src = Path(td) / f"test_hid_parser.{ext}"
        exe = Path(td) / f"test_hid_parser_{ext}"
        src.write_text(TEST_SRC)
        cmd = [
            compiler, std_flag, "-O2", "-g",
            "-Wall", "-Wextra", "-Werror", "-Wshadow",
            "-fsanitize=address,undefined",
            "-I", str(INC_DIR), "-I", str(SYS_DIR),
            str(src), "-o", str(exe),
        ]
        subprocess.run(cmd, check=True)
        subprocess.run([str(exe)], check=True)


def main() -> int:
    run_build_and_test("clang", "-std=c11", "c")
    run_build_and_test("clang++", "-std=c++17", "cpp")
    return 0


if __name__ == "__main__":
    sys.exit(main())
