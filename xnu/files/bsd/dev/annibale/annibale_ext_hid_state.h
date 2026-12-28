/*
 * Freestanding kernel-side external HID peripheral lifecycle, coalescing queue,
 * anti-stuck-key detach release, and generation-isolated output filter.
 *
 * Consumers (future S8 USB Host HID and P5 Bluetooth HID transports) share this
 * state engine with zero dynamic allocations and deterministic release order.
 */

#ifndef ANNIBALE_EXT_HID_STATE_H
#define ANNIBALE_EXT_HID_STATE_H

#include <string.h>
#include "../../sys/annibale_ext_hid.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---- Bounded per-slot ring queue with coalescing ------------------------- */

struct annibale_ext_hid_ring {
	struct annibale_ext_hid_event items[ANNIBALE_EXT_HID_RING_CAPACITY];
	uint32_t head;
	uint32_t count;
	uint32_t coalesced_count;
	uint32_t dropped_count;
};

static inline void
annibale_ext_hid_ring_reset(struct annibale_ext_hid_ring *r)
{
	r->head = 0u;
	r->count = 0u;
	r->coalesced_count = 0u;
	r->dropped_count = 0u;
}

static inline bool
annibale_ext_hid_ring_try_coalesce(struct annibale_ext_hid_ring *r,
    const struct annibale_ext_hid_event *ev)
{
	if (r->count == 0u) {
		return false;
	}
	uint32_t last_idx = (r->head + r->count - 1u) % ANNIBALE_EXT_HID_RING_CAPACITY;
	struct annibale_ext_hid_event *prev = &r->items[last_idx];
	if (prev->generation != ev->generation || prev->kind != ev->kind || prev->op != ev->op) {
		return false;
	}
	/*
	 * Coalesce consecutive relative pointer motion only when button state is
	 * unchanged so button transitions are never collapsed.
	 */
	if (ev->op == ANNIBALE_EXT_HID_OP_POINTER_REL &&
	    (prev->flags & ANNIBALE_EXT_HID_EV_POINTER_ABS) == 0u &&
	    (ev->flags & ANNIBALE_EXT_HID_EV_POINTER_ABS) == 0u &&
	    ev->u.pointer.changed_mask == 0u && prev->u.pointer.changed_mask == 0u &&
	    prev->u.pointer.button_mask == ev->u.pointer.button_mask) {
		prev->u.pointer.dx_q16 = annibale_ext_hid_sat_add_i32(prev->u.pointer.dx_q16,
		    ev->u.pointer.dx_q16);
		prev->u.pointer.dy_q16 = annibale_ext_hid_sat_add_i32(prev->u.pointer.dy_q16,
		    ev->u.pointer.dy_q16);
		prev->timestamp_mach = ev->timestamp_mach;
		prev->flags |= ANNIBALE_EXT_HID_EV_COALESCED;
		r->coalesced_count++;
		return true;
	}
	if (ev->op == ANNIBALE_EXT_HID_OP_POINTER_SCROLL) {
		prev->u.pointer.scroll_x_q16 = annibale_ext_hid_sat_add_i32(
		    prev->u.pointer.scroll_x_q16, ev->u.pointer.scroll_x_q16);
		prev->u.pointer.scroll_y_q16 = annibale_ext_hid_sat_add_i32(
		    prev->u.pointer.scroll_y_q16, ev->u.pointer.scroll_y_q16);
		prev->timestamp_mach = ev->timestamp_mach;
		prev->flags |= ANNIBALE_EXT_HID_EV_COALESCED;
		r->coalesced_count++;
		return true;
	}
	if (ev->op == ANNIBALE_EXT_HID_OP_GAMEPAD_STATE &&
	    prev->u.gamepad.buttons_mask == ev->u.gamepad.buttons_mask &&
	    prev->u.gamepad.touch_mask == ev->u.gamepad.touch_mask &&
	    (ev->flags & ANNIBALE_EXT_HID_EV_SYNTHETIC) == 0u) {
		prev->u.gamepad = ev->u.gamepad;
		prev->timestamp_mach = ev->timestamp_mach;
		prev->flags |= ANNIBALE_EXT_HID_EV_COALESCED;
		r->coalesced_count++;
		return true;
	}
	return false;
}

static inline bool
annibale_ext_hid_ring_push(struct annibale_ext_hid_ring *r,
    const struct annibale_ext_hid_event *ev)
{
	if (r->count >= (ANNIBALE_EXT_HID_RING_CAPACITY * 3u) / 4u) {
		if (annibale_ext_hid_ring_try_coalesce(r, ev)) {
			return true;
		}
	}
	if (r->count == ANNIBALE_EXT_HID_RING_CAPACITY) {
		if (annibale_ext_hid_ring_try_coalesce(r, ev)) {
			return true;
		}
		uint32_t evict_pos = ANNIBALE_EXT_HID_RING_CAPACITY;
		for (uint32_t i = 0u; i < r->count; i++) {
			uint32_t idx = (r->head + i) % ANNIBALE_EXT_HID_RING_CAPACITY;
			const struct annibale_ext_hid_event *cur = &r->items[idx];
			if (cur->op == ANNIBALE_EXT_HID_OP_GAMEPAD_IMU ||
			    (cur->op == ANNIBALE_EXT_HID_OP_STYLUS_SAMPLE &&
			    (cur->flags & ANNIBALE_EXT_HID_EV_SYNTHETIC) == 0u)) {
				evict_pos = i;
				break;
			}
		}
		if (evict_pos < r->count) {
			for (uint32_t i = evict_pos; i + 1u < r->count; i++) {
				uint32_t dst = (r->head + i) % ANNIBALE_EXT_HID_RING_CAPACITY;
				uint32_t src = (r->head + i + 1u) % ANNIBALE_EXT_HID_RING_CAPACITY;
				r->items[dst] = r->items[src];
			}
			r->count--;
			r->dropped_count++;
		} else {
			r->head = (r->head + 1u) % ANNIBALE_EXT_HID_RING_CAPACITY;
			r->count--;
			r->dropped_count++;
		}
	}
	uint32_t tail = (r->head + r->count) % ANNIBALE_EXT_HID_RING_CAPACITY;
	r->items[tail] = *ev;
	r->count++;
	return true;
}

static inline bool
annibale_ext_hid_ring_pop(struct annibale_ext_hid_ring *r,
    struct annibale_ext_hid_event *out)
{
	if (r->count == 0u) {
		return false;
	}
	*out = r->items[r->head];
	r->head = (r->head + 1u) % ANNIBALE_EXT_HID_RING_CAPACITY;
	r->count--;
	return true;
}

/* ---- Per-slot device state and lifecycle manager ------------------------- */

struct annibale_ext_hid_ext_key {
	uint16_t page;
	uint16_t usage;
};

struct annibale_ext_hid_slot {
	bool                                attached;
	bool                                opened_by_event_system;
	uint64_t                            generation;
	uint64_t                            last_timestamp;
	struct annibale_ext_hid_device_desc desc;
	struct annibale_ext_hid_ring        ring;

	/* Keyboard state */
	uint8_t                             kbd_page7_down[32];
	struct annibale_ext_hid_ext_key     kbd_ext_down[ANNIBALE_EXT_HID_MAX_EXT_KEYS];
	uint32_t                            kbd_ext_count;
	uint32_t                            kbd_led_mask;

	/* Pointer state */
	uint32_t                            ptr_buttons;

	/* Gamepad state */
	uint32_t                            pad_buttons;
	int32_t                             pad_axes_q16[ANNIBALE_EXT_HID_MAX_GAMEPAD_AXES];
	uint32_t                            pad_touch_mask;
	uint8_t                             pad_motors[ANNIBALE_EXT_HID_MAX_GAMEPAD_MOTORS];
	uint32_t                            pad_player_leds;
	uint32_t                            pad_rgb;
	bool                                pad_motion_active;
	bool                                pad_has_state;

	/* Stylus state */
	int32_t                             stylus_x_q16;
	int32_t                             stylus_y_q16;
	uint16_t                            stylus_buttons;
	bool                                stylus_in_range;
	bool                                stylus_touching;
	bool                                stylus_eraser;
};

struct annibale_ext_hid_table {
	uint64_t                     next_generation;
	struct annibale_ext_hid_slot slots[ANNIBALE_EXT_HID_TOTAL_SLOTS];
};

static inline void
annibale_ext_hid_table_init(struct annibale_ext_hid_table *tbl)
{
	memset(tbl, 0, sizeof(*tbl));
	tbl->next_generation = 1u;
}

static inline uint64_t
annibale_ext_hid_mono_ts(struct annibale_ext_hid_slot *s, uint64_t ts)
{
	if (ts == 0u || ts < s->last_timestamp) {
		ts = s->last_timestamp + 1u;
	}
	s->last_timestamp = ts;
	return ts;
}

static inline void
annibale_ext_hid_emit_key(struct annibale_ext_hid_slot *s, uint64_t ts,
    uint16_t page, uint16_t usage, uint32_t down, uint16_t flags)
{
	struct annibale_ext_hid_event ev;
	memset(&ev, 0, sizeof(ev));
	ev.timestamp_mach = annibale_ext_hid_mono_ts(s, ts);
	ev.generation = s->generation;
	ev.kind = s->desc.kind;
	ev.op = (uint16_t)ANNIBALE_EXT_HID_OP_KEY;
	ev.slot = s->desc.slot;
	ev.flags = flags;
	ev.u.key.usage_page = page;
	ev.u.key.usage = usage;
	ev.u.key.down = down ? 1u : 0u;
	(void)annibale_ext_hid_ring_push(&s->ring, &ev);
}

static inline void
annibale_ext_hid_release_held_on_detach(struct annibale_ext_hid_slot *s, uint64_t ts)
{
	if (!s->attached) {
		return;
	}
	if (s->desc.kind == ANNIBALE_EXT_HID_KIND_KEYBOARD) {
		for (uint32_t u = 0u; u < 256u; u++) {
			if ((s->kbd_page7_down[u >> 3] & (uint8_t)(1u << (u & 7u))) != 0u) {
				s->kbd_page7_down[u >> 3] &= (uint8_t)~(1u << (u & 7u));
				annibale_ext_hid_emit_key(s, ts, ANNIBALE_HID_PAGE_KEYBOARD,
				    (uint16_t)u, 0u, ANNIBALE_EXT_HID_EV_SYNTHETIC);
			}
		}
		for (uint32_t i = 0u; i < s->kbd_ext_count; i++) {
			annibale_ext_hid_emit_key(s, ts, s->kbd_ext_down[i].page,
			    s->kbd_ext_down[i].usage, 0u, ANNIBALE_EXT_HID_EV_SYNTHETIC);
		}
		s->kbd_ext_count = 0u;
		annibale_ext_hid_emit_key(s, ts, ANNIBALE_HID_PAGE_KEYBOARD,
		    ANNIBALE_HID_USAGE_KBD_POWER, 0u, ANNIBALE_EXT_HID_EV_SYNTHETIC);
	} else if (s->desc.kind == ANNIBALE_EXT_HID_KIND_POINTER) {
		if (s->ptr_buttons != 0u) {
			struct annibale_ext_hid_event ev;
			memset(&ev, 0, sizeof(ev));
			ev.timestamp_mach = annibale_ext_hid_mono_ts(s, ts);
			ev.generation = s->generation;
			ev.kind = s->desc.kind;
			ev.op = (uint16_t)ANNIBALE_EXT_HID_OP_POINTER_REL;
			ev.slot = s->desc.slot;
			ev.flags = ANNIBALE_EXT_HID_EV_SYNTHETIC;
			ev.u.pointer.button_mask = 0u;
			ev.u.pointer.changed_mask = s->ptr_buttons;
			s->ptr_buttons = 0u;
			(void)annibale_ext_hid_ring_push(&s->ring, &ev);
		}
	} else if (s->desc.kind == ANNIBALE_EXT_HID_KIND_GAMEPAD) {
		bool axes_nonzero = false;
		for (uint32_t i = 0u; i < ANNIBALE_EXT_HID_MAX_GAMEPAD_AXES; i++) {
			if (s->pad_axes_q16[i] != 0) {
				axes_nonzero = true;
			}
			s->pad_axes_q16[i] = 0;
		}
		if ((s->pad_buttons & (ANNIBALE_PAD_BTN_GAME_MASK | ANNIBALE_PAD_PADDLE_MASK)) != 0u ||
		    s->pad_touch_mask != 0u || axes_nonzero) {
			struct annibale_ext_hid_event ev;
			memset(&ev, 0, sizeof(ev));
			ev.timestamp_mach = annibale_ext_hid_mono_ts(s, ts);
			ev.generation = s->generation;
			ev.kind = s->desc.kind;
			ev.op = (uint16_t)ANNIBALE_EXT_HID_OP_GAMEPAD_STATE;
			ev.slot = s->desc.slot;
			ev.flags = ANNIBALE_EXT_HID_EV_SYNTHETIC;
			(void)annibale_ext_hid_ring_push(&s->ring, &ev);
		}
		static const struct {
			uint32_t bit;
			uint16_t usage;
		} sys_keys[4] = {
			{ ANNIBALE_PAD_SYS_MENU,    ANNIBALE_HID_USAGE_CONS_AC_EXIT_MENU },
			{ ANNIBALE_PAD_SYS_OPTIONS, ANNIBALE_HID_USAGE_CONS_AC_BACK_OPTS },
			{ ANNIBALE_PAD_SYS_HOME,    ANNIBALE_HID_USAGE_CONS_AC_HOME      },
			{ ANNIBALE_PAD_SYS_SHARE,   ANNIBALE_HID_USAGE_CONS_RECORD_SHARE },
		};
		for (uint32_t i = 0u; i < 4u; i++) {
			if ((s->pad_buttons & sys_keys[i].bit) != 0u) {
				annibale_ext_hid_emit_key(s, ts, ANNIBALE_HID_PAGE_CONSUMER,
				    sys_keys[i].usage, 0u, ANNIBALE_EXT_HID_EV_SYNTHETIC);
			}
		}
		s->pad_buttons = 0u;
		s->pad_touch_mask = 0u;
		memset(s->pad_motors, 0, sizeof(s->pad_motors));
		s->pad_player_leds = 0u;
		s->pad_rgb = 0u;
		s->pad_motion_active = false;
		s->pad_has_state = false;
	} else if (s->desc.kind == ANNIBALE_EXT_HID_KIND_STYLUS) {
		if (s->stylus_in_range || s->stylus_touching || s->stylus_buttons != 0u) {
			struct annibale_ext_hid_event ev;
			memset(&ev, 0, sizeof(ev));
			ev.timestamp_mach = annibale_ext_hid_mono_ts(s, ts);
			ev.generation = s->generation;
			ev.kind = s->desc.kind;
			ev.op = (uint16_t)ANNIBALE_EXT_HID_OP_STYLUS_SAMPLE;
			ev.slot = s->desc.slot;
			ev.flags = ANNIBALE_EXT_HID_EV_SYNTHETIC;
			ev.u.stylus.x_q16 = s->stylus_x_q16;
			ev.u.stylus.y_q16 = s->stylus_y_q16;
			ev.u.stylus.eraser = s->stylus_eraser ? 1u : 0u;
			s->stylus_in_range = false;
			s->stylus_touching = false;
			s->stylus_buttons = 0u;
			(void)annibale_ext_hid_ring_push(&s->ring, &ev);
		}
	}
}

static inline bool
annibale_ext_hid_same_identity(const struct annibale_ext_hid_device_desc *a,
    const struct annibale_ext_hid_device_desc *b)
{
	return a->kind == b->kind && a->slot == b->slot && a->transport == b->transport &&
	    a->vendor_id == b->vendor_id && a->product_id == b->product_id &&
	    a->gamepad_profile == b->gamepad_profile &&
	    strcmp(a->unique_id, b->unique_id) == 0;
}

static inline uint64_t
annibale_ext_hid_set_device(struct annibale_ext_hid_table *tbl,
    const struct annibale_ext_hid_device_desc *desc, uint64_t ts)
{
	if (!annibale_ext_hid_desc_valid(desc)) {
		return 0u;
	}
	int idx = annibale_ext_hid_flat_index(desc->kind, desc->slot);
	struct annibale_ext_hid_slot *s = &tbl->slots[idx];

	if (!desc->present) {
		if (!s->attached) {
			return 0u;
		}
		annibale_ext_hid_release_held_on_detach(s, ts);
		struct annibale_ext_hid_event det;
		memset(&det, 0, sizeof(det));
		det.timestamp_mach = annibale_ext_hid_mono_ts(s, ts);
		det.generation = s->generation;
		det.kind = s->desc.kind;
		det.op = (uint16_t)ANNIBALE_EXT_HID_OP_DETACH;
		det.slot = s->desc.slot;
		det.flags = ANNIBALE_EXT_HID_EV_SYNTHETIC;
		(void)annibale_ext_hid_ring_push(&s->ring, &det);
		s->attached = false;
		s->opened_by_event_system = false;
		s->desc.present = 0u;
		return 0u;
	}

	if (s->attached && annibale_ext_hid_same_identity(&s->desc, desc)) {
		s->desc = *desc;
		struct annibale_ext_hid_event upd;
		memset(&upd, 0, sizeof(upd));
		upd.timestamp_mach = annibale_ext_hid_mono_ts(s, ts);
		upd.generation = s->generation;
		upd.kind = s->desc.kind;
		upd.op = (uint16_t)ANNIBALE_EXT_HID_OP_UPDATE_PROPS;
		upd.slot = s->desc.slot;
		(void)annibale_ext_hid_ring_push(&s->ring, &upd);
		return s->generation;
	}

	if (s->attached) {
		annibale_ext_hid_release_held_on_detach(s, ts);
		struct annibale_ext_hid_event det;
		memset(&det, 0, sizeof(det));
		det.timestamp_mach = annibale_ext_hid_mono_ts(s, ts);
		det.generation = s->generation;
		det.kind = s->desc.kind;
		det.op = (uint16_t)ANNIBALE_EXT_HID_OP_DETACH;
		det.slot = s->desc.slot;
		det.flags = ANNIBALE_EXT_HID_EV_SYNTHETIC;
		(void)annibale_ext_hid_ring_push(&s->ring, &det);
	} else {
		annibale_ext_hid_ring_reset(&s->ring);
	}

	memset(s->kbd_page7_down, 0, sizeof(s->kbd_page7_down));
	s->kbd_ext_count = 0u;
	s->kbd_led_mask = 0u;
	s->ptr_buttons = 0u;
	s->pad_buttons = 0u;
	memset(s->pad_axes_q16, 0, sizeof(s->pad_axes_q16));
	s->pad_touch_mask = 0u;
	memset(s->pad_motors, 0, sizeof(s->pad_motors));
	s->pad_player_leds = 0u;
	s->pad_rgb = 0u;
	s->pad_motion_active = (desc->caps & (ANNIBALE_EXT_HID_CAP_PAD_ACCEL | ANNIBALE_EXT_HID_CAP_PAD_GYRO)) != 0u;
	s->pad_has_state = false;
	s->stylus_in_range = false;
	s->stylus_touching = false;
	s->stylus_buttons = 0u;
	s->stylus_eraser = false;

	s->attached = true;
	s->opened_by_event_system = false;
	s->generation = tbl->next_generation++;
	s->desc = *desc;

	struct annibale_ext_hid_event att;
	memset(&att, 0, sizeof(att));
	att.timestamp_mach = annibale_ext_hid_mono_ts(s, ts);
	att.generation = s->generation;
	att.kind = s->desc.kind;
	att.op = (uint16_t)ANNIBALE_EXT_HID_OP_ATTACH;
	att.slot = s->desc.slot;
	att.flags = ANNIBALE_EXT_HID_EV_SYNTHETIC;
	(void)annibale_ext_hid_ring_push(&s->ring, &att);

	if (s->desc.kind == ANNIBALE_EXT_HID_KIND_KEYBOARD) {
		annibale_ext_hid_emit_key(s, ts, ANNIBALE_HID_PAGE_KEYBOARD,
		    ANNIBALE_HID_USAGE_KBD_POWER, 1u, ANNIBALE_EXT_HID_EV_SYNTHETIC);
	}
	return s->generation;
}

static inline bool
annibale_ext_hid_mark_opened(struct annibale_ext_hid_table *tbl, uint8_t kind,
    uint8_t slot, uint64_t generation)
{
	int idx = annibale_ext_hid_flat_index(kind, slot);
	if (idx < 0) {
		return false;
	}
	struct annibale_ext_hid_slot *s = &tbl->slots[idx];
	if (!s->attached || s->generation != generation) {
		return false;
	}
	s->opened_by_event_system = true;
	return true;
}

/* ---- Input submission helpers -------------------------------------------- */

static inline bool
annibale_ext_hid_submit_key(struct annibale_ext_hid_table *tbl, uint8_t slot,
    uint64_t ts, uint16_t page, uint16_t usage, bool down)
{
	int idx = annibale_ext_hid_flat_index(ANNIBALE_EXT_HID_KIND_KEYBOARD, slot);
	if (idx < 0) {
		return false;
	}
	struct annibale_ext_hid_slot *s = &tbl->slots[idx];
	if (!s->attached) {
		return false;
	}
	if (page == ANNIBALE_HID_PAGE_KEYBOARD && usage < 256u) {
		uint8_t bit = (uint8_t)(1u << (usage & 7u));
		bool was = (s->kbd_page7_down[usage >> 3] & bit) != 0u;
		if (was == down) {
			return false;
		}
		if (down) {
			s->kbd_page7_down[usage >> 3] |= bit;
		} else {
			s->kbd_page7_down[usage >> 3] &= (uint8_t)~bit;
		}
		annibale_ext_hid_emit_key(s, ts, page, usage, down ? 1u : 0u, 0u);
		return true;
	}

	uint32_t found = s->kbd_ext_count;
	for (uint32_t i = 0u; i < s->kbd_ext_count; i++) {
		if (s->kbd_ext_down[i].page == page && s->kbd_ext_down[i].usage == usage) {
			found = i;
			break;
		}
	}
	if (down) {
		if (found < s->kbd_ext_count || s->kbd_ext_count >= ANNIBALE_EXT_HID_MAX_EXT_KEYS) {
			return false;
		}
		s->kbd_ext_down[s->kbd_ext_count].page = page;
		s->kbd_ext_down[s->kbd_ext_count].usage = usage;
		s->kbd_ext_count++;
	} else {
		if (found >= s->kbd_ext_count) {
			return false;
		}
		s->kbd_ext_count--;
		if (found < s->kbd_ext_count) {
			s->kbd_ext_down[found] = s->kbd_ext_down[s->kbd_ext_count];
		}
	}
	annibale_ext_hid_emit_key(s, ts, page, usage, down ? 1u : 0u, 0u);
	return true;
}

static inline bool
annibale_ext_hid_submit_pointer(struct annibale_ext_hid_table *tbl, uint8_t slot,
    uint64_t ts, uint32_t buttons, int32_t dx_q16, int32_t dy_q16,
    int32_t scroll_x_q16, int32_t scroll_y_q16)
{
	int idx = annibale_ext_hid_flat_index(ANNIBALE_EXT_HID_KIND_POINTER, slot);
	if (idx < 0) {
		return false;
	}
	struct annibale_ext_hid_slot *s = &tbl->slots[idx];
	if (!s->attached) {
		return false;
	}
	uint32_t valid_mask = (s->desc.button_count >= 32u) ? 0xffffffffu :
	    ((1u << s->desc.button_count) - 1u);
	uint32_t masked = buttons & valid_mask;
	uint32_t changed = masked ^ s->ptr_buttons;
	bool emitted = false;

	if (changed != 0u || dx_q16 != 0 || dy_q16 != 0) {
		struct annibale_ext_hid_event ev;
		memset(&ev, 0, sizeof(ev));
		ev.timestamp_mach = annibale_ext_hid_mono_ts(s, ts);
		ev.generation = s->generation;
		ev.kind = s->desc.kind;
		ev.op = (uint16_t)ANNIBALE_EXT_HID_OP_POINTER_REL;
		ev.slot = s->desc.slot;
		ev.u.pointer.button_mask = masked;
		ev.u.pointer.changed_mask = changed;
		ev.u.pointer.dx_q16 = dx_q16;
		ev.u.pointer.dy_q16 = dy_q16;
		s->ptr_buttons = masked;
		(void)annibale_ext_hid_ring_push(&s->ring, &ev);
		emitted = true;
	}
	if (scroll_x_q16 != 0 || scroll_y_q16 != 0) {
		struct annibale_ext_hid_event sev;
		memset(&sev, 0, sizeof(sev));
		sev.timestamp_mach = emitted ? s->last_timestamp : annibale_ext_hid_mono_ts(s, ts);
		sev.generation = s->generation;
		sev.kind = s->desc.kind;
		sev.op = (uint16_t)ANNIBALE_EXT_HID_OP_POINTER_SCROLL;
		sev.slot = s->desc.slot;
		sev.u.pointer.scroll_x_q16 = s->desc.scroll_axes >= 2u ? scroll_x_q16 : 0;
		sev.u.pointer.scroll_y_q16 = s->desc.scroll_axes >= 1u ? scroll_y_q16 : 0;
		if (sev.u.pointer.scroll_x_q16 != 0 || sev.u.pointer.scroll_y_q16 != 0) {
			(void)annibale_ext_hid_ring_push(&s->ring, &sev);
			emitted = true;
		}
	}
	return emitted;
}

static inline bool
annibale_ext_hid_submit_gamepad(struct annibale_ext_hid_table *tbl, uint8_t slot,
    uint64_t ts, uint32_t buttons_mask, const int32_t axes_q16[ANNIBALE_EXT_HID_MAX_GAMEPAD_AXES])
{
	int idx = annibale_ext_hid_flat_index(ANNIBALE_EXT_HID_KIND_GAMEPAD, slot);
	if (idx < 0 || axes_q16 == NULL) {
		return false;
	}
	struct annibale_ext_hid_slot *s = &tbl->slots[idx];
	if (!s->attached) {
		return false;
	}
	int32_t clamped[ANNIBALE_EXT_HID_MAX_GAMEPAD_AXES];
	for (uint32_t i = 0u; i < 4u; i++) {
		clamped[i] = annibale_ext_hid_clamp_q16(axes_q16[i],
		    ANNIBALE_EXT_HID_Q16_NEG_ONE, ANNIBALE_EXT_HID_Q16_ONE);
	}
	for (uint32_t i = 4u; i < 6u; i++) {
		clamped[i] = annibale_ext_hid_clamp_q16(axes_q16[i], 0, ANNIBALE_EXT_HID_Q16_ONE);
	}
	uint32_t allowed_paddles = (s->desc.caps & ANNIBALE_EXT_HID_CAP_PAD_PADDLES) != 0u ?
	    ANNIBALE_PAD_PADDLE_MASK : 0u;
	uint32_t game_bits = buttons_mask & (ANNIBALE_PAD_BTN_GAME_MASK | allowed_paddles);
	uint32_t prev_game_bits = s->pad_buttons & (ANNIBALE_PAD_BTN_GAME_MASK | ANNIBALE_PAD_PADDLE_MASK);
	uint32_t sys_bits = buttons_mask & ANNIBALE_PAD_SYS_MASK;
	uint32_t prev_sys_bits = s->pad_buttons & ANNIBALE_PAD_SYS_MASK;

	bool game_changed = !s->pad_has_state || (game_bits != prev_game_bits) ||
	    (memcmp(clamped, s->pad_axes_q16, sizeof(clamped)) != 0);
	bool emitted = false;

	if (game_changed) {
		struct annibale_ext_hid_event ev;
		memset(&ev, 0, sizeof(ev));
		ev.timestamp_mach = annibale_ext_hid_mono_ts(s, ts);
		ev.generation = s->generation;
		ev.kind = s->desc.kind;
		ev.op = (uint16_t)ANNIBALE_EXT_HID_OP_GAMEPAD_STATE;
		ev.slot = s->desc.slot;
		ev.u.gamepad.buttons_mask = game_bits;
		ev.u.gamepad.touch_mask = s->pad_touch_mask;
		memcpy(ev.u.gamepad.axes_q16, clamped, sizeof(clamped));
		memcpy(s->pad_axes_q16, clamped, sizeof(clamped));
		s->pad_has_state = true;
		(void)annibale_ext_hid_ring_push(&s->ring, &ev);
		emitted = true;
	}

	uint32_t sys_diff = sys_bits ^ prev_sys_bits;
	if (sys_diff != 0u) {
		static const struct {
			uint32_t bit;
			uint16_t usage;
		} sys_map[4] = {
			{ ANNIBALE_PAD_SYS_MENU,    ANNIBALE_HID_USAGE_CONS_AC_EXIT_MENU },
			{ ANNIBALE_PAD_SYS_OPTIONS, ANNIBALE_HID_USAGE_CONS_AC_BACK_OPTS },
			{ ANNIBALE_PAD_SYS_HOME,    ANNIBALE_HID_USAGE_CONS_AC_HOME      },
			{ ANNIBALE_PAD_SYS_SHARE,   ANNIBALE_HID_USAGE_CONS_RECORD_SHARE },
		};
		for (uint32_t i = 0u; i < 4u; i++) {
			if ((sys_diff & sys_map[i].bit) != 0u) {
				annibale_ext_hid_emit_key(s, emitted ? s->last_timestamp : ts,
				    ANNIBALE_HID_PAGE_CONSUMER, sys_map[i].usage,
				    (sys_bits & sys_map[i].bit) != 0u ? 1u : 0u, 0u);
				emitted = true;
			}
		}
	}
	s->pad_buttons = game_bits | sys_bits;
	return emitted;
}

static inline bool
annibale_ext_hid_submit_gamepad_imu(struct annibale_ext_hid_table *tbl, uint8_t slot,
    uint64_t ts, bool is_gyro, const int32_t xyz_q16[3], uint32_t seq)
{
	int idx = annibale_ext_hid_flat_index(ANNIBALE_EXT_HID_KIND_GAMEPAD, slot);
	if (idx < 0 || xyz_q16 == NULL) {
		return false;
	}
	struct annibale_ext_hid_slot *s = &tbl->slots[idx];
	uint32_t req_cap = is_gyro ? ANNIBALE_EXT_HID_CAP_PAD_GYRO : ANNIBALE_EXT_HID_CAP_PAD_ACCEL;
	if (!s->attached || !s->pad_motion_active || (s->desc.caps & req_cap) == 0u) {
		return false;
	}
	const int32_t limit = 128 * ANNIBALE_EXT_HID_Q16_ONE;
	for (uint32_t i = 0u; i < 3u; i++) {
		if (xyz_q16[i] < -limit || xyz_q16[i] > limit) {
			return false;
		}
	}
	struct annibale_ext_hid_event ev;
	memset(&ev, 0, sizeof(ev));
	ev.timestamp_mach = annibale_ext_hid_mono_ts(s, ts);
	ev.generation = s->generation;
	ev.kind = s->desc.kind;
	ev.op = (uint16_t)ANNIBALE_EXT_HID_OP_GAMEPAD_IMU;
	ev.slot = s->desc.slot;
	ev.flags = is_gyro ? ANNIBALE_EXT_HID_EV_GYRO_SAMPLE : 0u;
	ev.u.imu.xyz_q16[0] = xyz_q16[0];
	ev.u.imu.xyz_q16[1] = xyz_q16[1];
	ev.u.imu.xyz_q16[2] = xyz_q16[2];
	ev.u.imu.sequence = seq;
	return annibale_ext_hid_ring_push(&s->ring, &ev);
}

static inline bool
annibale_ext_hid_submit_stylus(struct annibale_ext_hid_table *tbl, uint8_t slot,
    uint64_t ts, const struct annibale_ext_hid_stylus_data *sample)
{
	int idx = annibale_ext_hid_flat_index(ANNIBALE_EXT_HID_KIND_STYLUS, slot);
	if (idx < 0 || sample == NULL) {
		return false;
	}
	struct annibale_ext_hid_slot *s = &tbl->slots[idx];
	if (!s->attached) {
		return false;
	}
	struct annibale_ext_hid_event ev;
	memset(&ev, 0, sizeof(ev));
	ev.timestamp_mach = annibale_ext_hid_mono_ts(s, ts);
	ev.generation = s->generation;
	ev.kind = s->desc.kind;
	ev.op = (uint16_t)ANNIBALE_EXT_HID_OP_STYLUS_SAMPLE;
	ev.slot = s->desc.slot;
	ev.u.stylus = *sample;
	ev.u.stylus.x_q16 = annibale_ext_hid_clamp_q16(sample->x_q16, 0, ANNIBALE_EXT_HID_Q16_ONE);
	ev.u.stylus.y_q16 = annibale_ext_hid_clamp_q16(sample->y_q16, 0, ANNIBALE_EXT_HID_Q16_ONE);
	ev.u.stylus.tip_pressure_q16 = annibale_ext_hid_clamp_q16(sample->tip_pressure_q16,
	    0, ANNIBALE_EXT_HID_Q16_ONE);
	ev.u.stylus.barrel_pressure_q16 = annibale_ext_hid_clamp_q16(sample->barrel_pressure_q16,
	    0, ANNIBALE_EXT_HID_Q16_ONE);
	ev.u.stylus.in_range = sample->in_range ? 1u : 0u;
	ev.u.stylus.touching = (sample->in_range && sample->touching) ? 1u : 0u;
	ev.u.stylus.eraser = ((s->desc.caps & ANNIBALE_EXT_HID_CAP_STYLUS_ERASER) != 0u &&
	    sample->eraser) ? 1u : 0u;

	s->stylus_x_q16 = ev.u.stylus.x_q16;
	s->stylus_y_q16 = ev.u.stylus.y_q16;
	s->stylus_buttons = ev.u.stylus.button_mask;
	s->stylus_in_range = ev.u.stylus.in_range != 0u;
	s->stylus_touching = ev.u.stylus.touching != 0u;
	s->stylus_eraser = ev.u.stylus.eraser != 0u;
	return annibale_ext_hid_ring_push(&s->ring, &ev);
}

/* ---- Generation-checked output command filtering (LED / Haptics / RGB) --- */

static inline bool
annibale_ext_hid_apply_output(struct annibale_ext_hid_table *tbl,
    const struct annibale_ext_hid_output *cmd)
{
	if (tbl == NULL || cmd == NULL) {
		return false;
	}
	int idx = annibale_ext_hid_flat_index((uint8_t)cmd->kind, (uint8_t)cmd->slot);
	if (idx < 0) {
		return false;
	}
	struct annibale_ext_hid_slot *s = &tbl->slots[idx];
	if (!s->attached || s->generation != cmd->generation) {
		return false;
	}

	switch (cmd->op) {
	case ANNIBALE_EXT_HID_OUT_KBD_LED:
		if (s->desc.kind != ANNIBALE_EXT_HID_KIND_KEYBOARD ||
		    (s->desc.caps & ANNIBALE_EXT_HID_CAP_KBD_LEDS) == 0u) {
			return false;
		}
		{
			uint32_t mask = cmd->value & 0x7u;
			if (s->kbd_led_mask == mask) {
				return false;
			}
			s->kbd_led_mask = mask;
			return true;
		}
	case ANNIBALE_EXT_HID_OUT_PAD_MOTOR:
		if (s->desc.kind != ANNIBALE_EXT_HID_KIND_GAMEPAD ||
		    (s->desc.caps & ANNIBALE_EXT_HID_CAP_PAD_HAPTICS) == 0u) {
			return false;
		}
		if (cmd->channel == ANNIBALE_EXT_HID_MOTOR_ALL_STOP) {
			memset(s->pad_motors, 0, sizeof(s->pad_motors));
			return true;
		}
		if (cmd->channel >= ANNIBALE_EXT_HID_MAX_GAMEPAD_MOTORS) {
			return false;
		}
		{
			uint8_t strength = cmd->value > 255u ? 255u : (uint8_t)cmd->value;
			bool is_pulse = (cmd->flags & ANNIBALE_EXT_HID_OUT_FLAG_PULSE) != 0u;
			if (!is_pulse && s->pad_motors[cmd->channel] == strength) {
				return false;
			}
			if (!is_pulse) {
				s->pad_motors[cmd->channel] = strength;
			}
			return true;
		}
	case ANNIBALE_EXT_HID_OUT_PAD_PLAYER_LED:
		if (s->desc.kind != ANNIBALE_EXT_HID_KIND_GAMEPAD) {
			return false;
		}
		{
			uint32_t mask = cmd->value & 0xfu;
			if (s->pad_player_leds == mask) {
				return false;
			}
			s->pad_player_leds = mask;
			return true;
		}
	case ANNIBALE_EXT_HID_OUT_PAD_RGB:
		if (s->desc.kind != ANNIBALE_EXT_HID_KIND_GAMEPAD ||
		    (s->desc.caps & ANNIBALE_EXT_HID_CAP_PAD_RGB_LIGHT) == 0u) {
			return false;
		}
		{
			uint32_t rgb = cmd->value & 0x00ffffffu;
			if (s->pad_rgb == rgb) {
				return false;
			}
			s->pad_rgb = rgb;
			return true;
		}
	case ANNIBALE_EXT_HID_OUT_PAD_MOTION_EN:
		if (s->desc.kind != ANNIBALE_EXT_HID_KIND_GAMEPAD ||
		    (s->desc.caps & (ANNIBALE_EXT_HID_CAP_PAD_ACCEL | ANNIBALE_EXT_HID_CAP_PAD_GYRO)) == 0u) {
			return false;
		}
		{
			bool en = cmd->value != 0u;
			if (s->pad_motion_active == en) {
				return false;
			}
			s->pad_motion_active = en;
			return true;
		}
	default:
		return false;
	}
}

/* ---- Multi-slot ordered drain, transport detach & aggregate telemetry ---- */

/*
 * Pop the oldest pending event across all 22 slots (lowest timestamp_mach,
 * breaking ties by lowest flat slot index) for strict causal read() delivery.
 */
static inline bool
annibale_ext_hid_table_pop_oldest(struct annibale_ext_hid_table *tbl,
    struct annibale_ext_hid_event *out)
{
	if (tbl == NULL || out == NULL) {
		return false;
	}
	uint32_t best = ANNIBALE_EXT_HID_TOTAL_SLOTS;
	uint64_t best_ts = 0u;
	for (uint32_t i = 0u; i < ANNIBALE_EXT_HID_TOTAL_SLOTS; i++) {
		const struct annibale_ext_hid_ring *r = &tbl->slots[i].ring;
		if (r->count == 0u) {
			continue;
		}
		uint64_t ts = r->items[r->head].timestamp_mach;
		if (best == ANNIBALE_EXT_HID_TOTAL_SLOTS || ts < best_ts) {
			best = i;
			best_ts = ts;
		}
	}
	if (best >= ANNIBALE_EXT_HID_TOTAL_SLOTS) {
		return false;
	}
	return annibale_ext_hid_ring_pop(&tbl->slots[best].ring, out);
}

static inline uint64_t
annibale_ext_hid_table_attached_mask(const struct annibale_ext_hid_table *tbl)
{
	uint64_t mask = 0u;
	if (tbl == NULL) {
		return 0u;
	}
	for (uint32_t i = 0u; i < ANNIBALE_EXT_HID_TOTAL_SLOTS; i++) {
		if (tbl->slots[i].attached) {
			mask |= (1ULL << i);
		}
	}
	return mask;
}

/*
 * Cleanly detach all slots owned by `transport` (e.g. on USB Host or Bluetooth
 * link drop), synthesizing held-key/button/stylus releases before OP_DETACH.
 */
static inline uint32_t
annibale_ext_hid_table_detach_transport(struct annibale_ext_hid_table *tbl,
    uint8_t transport, uint64_t ts)
{
	if (tbl == NULL || transport == ANNIBALE_EXT_HID_TRANSPORT_UNKNOWN) {
		return 0u;
	}
	uint32_t detached = 0u;
	for (uint32_t i = 0u; i < ANNIBALE_EXT_HID_TOTAL_SLOTS; i++) {
		struct annibale_ext_hid_slot *s = &tbl->slots[i];
		if (!s->attached || s->desc.transport != transport) {
			continue;
		}
		struct annibale_ext_hid_device_desc gone = s->desc;
		gone.present = 0u;
		(void)annibale_ext_hid_set_device(tbl, &gone, ts);
		detached++;
	}
	return detached;
}

static inline void
annibale_ext_hid_table_ring_totals(const struct annibale_ext_hid_table *tbl,
    uint64_t *coalesced_out, uint64_t *dropped_out)
{
	uint64_t c = 0u, d = 0u;
	if (tbl != NULL) {
		for (uint32_t i = 0u; i < ANNIBALE_EXT_HID_TOTAL_SLOTS; i++) {
			c += tbl->slots[i].ring.coalesced_count;
			d += tbl->slots[i].ring.dropped_count;
		}
	}
	if (coalesced_out != NULL) {
		*coalesced_out = c;
	}
	if (dropped_out != NULL) {
		*dropped_out = d;
	}
}

#ifdef __cplusplus
}
#endif

#endif /* ANNIBALE_EXT_HID_STATE_H */
