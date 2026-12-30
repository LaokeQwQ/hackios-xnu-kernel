/*
 * annibale_hid_parser.h: freestanding bounded USB/Bluetooth HID 1.11 Report
 * Descriptor parser, Input Report decoder, Keyboard LED Output Report encoder,
 * and 23G90 IOHIDResource IODataQueue header definitions.
 *
 * Bridges IOHIDUserDevice (stock bluetoothd HOGP / Classic HID and future USB
 * HID) into /dev/annibale-ext-hid (annibale_ext_hid_dev_*).
 *
 * Freestanding C11 and C++17 compatible; zero heap allocation, zero floats,
 * strict bounds checking on untrusted descriptors and input reports.
 */
#ifndef ANNIBALE_HID_PARSER_H
#define ANNIBALE_HID_PARSER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "../../sys/annibale_ext_hid.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---- 23G90 IOHIDResource ABI constants (verified against IOKit 0x197f16550) */

#define ANNIBALE_IOHID_RESOURCE_SEL_CREATE           0u
#define ANNIBALE_IOHID_RESOURCE_SEL_TERMINATE        1u
#define ANNIBALE_IOHID_RESOURCE_SEL_HANDLE_REPORT    2u
#define ANNIBALE_IOHID_RESOURCE_SEL_POST_RESULT      3u
#define ANNIBALE_IOHID_RESOURCE_SEL_START            4u
#define ANNIBALE_IOHID_RESOURCE_SEL_RELEASE_OOB      5u

#define ANNIBALE_IOHID_RESOURCE_OPT_START_SCHEDULED  (1u << 0)

#define ANNIBALE_IOHID_RESOURCE_DIR_IN               0u /* GetReport */
#define ANNIBALE_IOHID_RESOURCE_DIR_OUT              1u /* SetReport */

#define ANNIBALE_IOHID_REPORT_TYPE_INPUT             0u
#define ANNIBALE_IOHID_REPORT_TYPE_OUTPUT            1u
#define ANNIBALE_IOHID_REPORT_TYPE_FEATURE           2u

/*
 * Matches IOKit 23G90 QueueCallback (0x197f16638..0x197f166fc):
 * Inside IODataQueueEntry (which prepends a 4-byte uint32_t size field), the
 * payload begins at entry + 0x04 with this exact 24-byte header followed by
 * inline report bytes at entry + 0x1c.
 */
struct __attribute__((packed)) annibale_iohid_resource_queue_hdr {
	uint32_t direction;       /* entry + 0x04: 0=GetReport, 1=SetReport */
	uint32_t type;            /* entry + 0x08: 0=Input, 1=Output, 2=Feature */
	uint32_t report_id_flags; /* entry + 0x0c: (report_id << 8) | (oob ? 1 : 0) */
	uint32_t length;          /* entry + 0x10: report byte count */
	uint64_t token;           /* entry + 0x14: echoed to selector 3 */
};

ANNIBALE_EXT_HID_STATIC_ASSERT(sizeof(struct annibale_iohid_resource_queue_hdr) == 24u,
    "23G90 IOHIDResourceDataQueueHeader size");
ANNIBALE_EXT_HID_STATIC_ASSERT(offsetof(struct annibale_iohid_resource_queue_hdr, token) == 16u,
    "23G90 IOHIDResourceDataQueueHeader token offset");

/* ---- Bounded HID descriptor & report geometry ---------------------------- */

#define ANNIBALE_HID_MAX_DESC_BYTES     2048u
#define ANNIBALE_HID_MAX_REPORT_BYTES   512u
#define ANNIBALE_HID_MAX_FIELDS         128u
#define ANNIBALE_HID_MAX_LOCAL_USAGES   32u
#define ANNIBALE_HID_MAX_STACK_DEPTH    8u
#define ANNIBALE_HID_MAX_CURSORS        64u
#define ANNIBALE_HID_MAX_REPORT_BITS    (ANNIBALE_HID_MAX_REPORT_BYTES * 8u)
#define ANNIBALE_HID_MAX_TRACKED_EXT    16u

/* HID Main item flags (USB HID 1.11 §6.2.2.4). */
#define ANNIBALE_HID_MAIN_CONSTANT      (1u << 0)
#define ANNIBALE_HID_MAIN_VARIABLE      (1u << 1)
#define ANNIBALE_HID_MAIN_RELATIVE      (1u << 2)

/* Additional HID usage pages / usages needed for report parsing. */
#define ANNIBALE_HID_PAGE_SIMULATION    0x0002u
#define ANNIBALE_HID_USAGE_GD_JOYSTICK  0x0004u
#define ANNIBALE_HID_USAGE_GD_KEYPAD    0x0007u
#define ANNIBALE_HID_USAGE_GD_X         0x0030u
#define ANNIBALE_HID_USAGE_GD_Y         0x0031u
#define ANNIBALE_HID_USAGE_GD_Z         0x0032u
#define ANNIBALE_HID_USAGE_GD_RX        0x0033u
#define ANNIBALE_HID_USAGE_GD_RY        0x0034u
#define ANNIBALE_HID_USAGE_GD_RZ        0x0035u
#define ANNIBALE_HID_USAGE_GD_WHEEL     0x0038u
#define ANNIBALE_HID_USAGE_GD_HAT       0x0039u
#define ANNIBALE_HID_USAGE_SIM_ACCEL    0x00c4u
#define ANNIBALE_HID_USAGE_SIM_BRAKE    0x00c5u
#define ANNIBALE_HID_USAGE_CONS_AC_PAN  0x0238u
#define ANNIBALE_HID_USAGE_DIG_PRESSURE 0x0030u
#define ANNIBALE_HID_USAGE_DIG_IN_RANGE 0x0032u
#define ANNIBALE_HID_USAGE_DIG_TILT_X   0x003du
#define ANNIBALE_HID_USAGE_DIG_TILT_Y   0x003eu
#define ANNIBALE_HID_USAGE_DIG_TIP      0x0042u
#define ANNIBALE_HID_USAGE_DIG_BARREL   0x0044u
#define ANNIBALE_HID_USAGE_DIG_ERASER   0x0045u

struct annibale_hid_field {
	uint8_t  report_id;
	uint8_t  is_array;
	uint8_t  is_relative;
	uint8_t  bit_size;      /* 1..32 */
	uint16_t bit_offset;    /* bit offset within report payload (excluding report ID byte) */
	uint16_t report_count;  /* 1..256 */
	uint16_t usage_page;
	uint16_t usage_min;
	uint16_t usage_max;
	uint8_t  usage_list_count;
	uint8_t  reserved;
	uint16_t usage_list[ANNIBALE_HID_MAX_LOCAL_USAGES];
	int32_t  logical_min;
	int32_t  logical_max;
};

struct annibale_hid_led_map {
	bool     present;
	uint8_t  report_id;
	uint8_t  total_bytes;
	uint8_t  num_bit;       /* 0xff if absent */
	uint8_t  caps_bit;      /* 0xff if absent */
	uint8_t  scroll_bit;    /* 0xff if absent */
};

struct annibale_hid_parsed {
	bool     valid;
	bool     uses_report_ids;
	uint8_t  kind;          /* enum annibale_ext_hid_kind */
	uint8_t  button_count;  /* pointer buttons 1..8 */
	uint8_t  scroll_axes;   /* pointer scroll axes 0..2 */
	uint32_t caps;          /* ANNIBALE_EXT_HID_CAP_* */
	uint32_t field_count;
	struct annibale_hid_field fields[ANNIBALE_HID_MAX_FIELDS];
	struct annibale_hid_led_map led_map;
};

struct annibale_hid_ext_key {
	uint16_t page;
	uint16_t usage;
	uint8_t  report_id;
	uint8_t  reserved;
};

struct annibale_hid_decode_state {
	uint8_t  kbd_bitmap[32]; /* usages 0x00..0xff on Keyboard page 0x07 */
	uint32_t ext_count;
	struct annibale_hid_ext_key ext_keys[ANNIBALE_HID_MAX_TRACKED_EXT];
	uint32_t last_ptr_buttons;
	bool     has_last_ptr;
};

struct annibale_hid_emit_ops {
	void (*on_key)(void *ctx, uint16_t page, uint16_t usage, bool down);
	void (*on_pointer)(void *ctx, uint32_t buttons, int32_t dx_q16, int32_t dy_q16,
	    int32_t scroll_x_q16, int32_t scroll_y_q16);
	void (*on_gamepad)(void *ctx, uint32_t buttons_mask,
	    const int32_t axes_q16[ANNIBALE_EXT_HID_MAX_GAMEPAD_AXES]);
	void (*on_stylus)(void *ctx, const struct annibale_ext_hid_stylus_data *sample);
};

/* ---- Internal descriptor item helpers ------------------------------------ */

struct annibale_hid_global_state {
	uint16_t usage_page;
	uint8_t  report_id;
	uint8_t  reserved;
	int32_t  logical_min;
	int32_t  logical_max;
	uint32_t report_size;
	uint32_t report_count;
};

struct annibale_hid_local_state {
	uint16_t usages[ANNIBALE_HID_MAX_LOCAL_USAGES];
	uint32_t usage_count;
	bool     has_min;
	bool     has_max;
	uint16_t usage_min;
	uint16_t usage_max;
	uint16_t ext_usage_page;
};

struct annibale_hid_report_cursor {
	uint8_t  report_id;
	uint8_t  is_output;
	uint16_t bit_pos;
};

static inline uint32_t
annibale_hid_read_u32_le(const uint8_t *p, uint32_t n)
{
	uint32_t v = 0u;
	for (uint32_t i = 0u; i < n; i++) {
		v |= ((uint32_t)p[i]) << (i * 8u);
	}
	return v;
}

static inline int32_t
annibale_hid_read_s32_le(const uint8_t *p, uint32_t n)
{
	uint32_t u = annibale_hid_read_u32_le(p, n);
	if (n == 1u && (u & 0x80u) != 0u) {
		return (int32_t)(u | 0xffffff00u);
	}
	if (n == 2u && (u & 0x8000u) != 0u) {
		return (int32_t)(u | 0xffff0000u);
	}
	return (int32_t)u;
}

static inline uint16_t
annibale_hid_kind_from_app_usage(uint16_t page, uint16_t usage)
{
	if (page == ANNIBALE_HID_PAGE_GENERIC_DESKTOP) {
		if (usage == ANNIBALE_HID_USAGE_GD_KEYBOARD || usage == ANNIBALE_HID_USAGE_GD_KEYPAD) {
			return ANNIBALE_EXT_HID_KIND_KEYBOARD;
		}
		if (usage == ANNIBALE_HID_USAGE_GD_MOUSE || usage == ANNIBALE_HID_USAGE_GD_POINTER) {
			return ANNIBALE_EXT_HID_KIND_POINTER;
		}
		if (usage == ANNIBALE_HID_USAGE_GD_GAMEPAD || usage == ANNIBALE_HID_USAGE_GD_JOYSTICK) {
			return ANNIBALE_EXT_HID_KIND_GAMEPAD;
		}
	}
	if (page == ANNIBALE_HID_PAGE_DIGITIZER && usage == ANNIBALE_HID_USAGE_DIG_PEN) {
		return ANNIBALE_EXT_HID_KIND_STYLUS;
	}
	if (page == ANNIBALE_HID_PAGE_CONSUMER && usage == ANNIBALE_HID_USAGE_CONS_CONTROL) {
		return ANNIBALE_EXT_HID_KIND_KEYBOARD;
	}
	return ANNIBALE_EXT_HID_KIND_NONE;
}

static inline uint16_t *
annibale_hid_cursor_find(struct annibale_hid_report_cursor *cursors, uint32_t *count,
    uint32_t cap, uint8_t report_id, uint8_t is_output)
{
	for (uint32_t i = 0u; i < *count; i++) {
		if (cursors[i].report_id == report_id && cursors[i].is_output == is_output) {
			return &cursors[i].bit_pos;
		}
	}
	if (*count >= cap) {
		return NULL;
	}
	uint32_t idx = (*count)++;
	cursors[idx].report_id = report_id;
	cursors[idx].is_output = is_output;
	cursors[idx].bit_pos = 0u;
	return &cursors[idx].bit_pos;
}

static inline uint16_t
annibale_hid_field_usage_at(const struct annibale_hid_field *f, uint32_t index)
{
	if (f->usage_list_count > 0u) {
		uint32_t idx = index < f->usage_list_count ? index : (uint32_t)(f->usage_list_count - 1u);
		return f->usage_list[idx];
	}
	uint32_t u = (uint32_t)f->usage_min + index;
	if (u > f->usage_max) {
		u = f->usage_max;
	}
	return (uint16_t)u;
}

/*
 * Parse a USB/Bluetooth HID Report Descriptor into a bounded field table.
 * Returns true if the descriptor is structurally valid and describes a known
 * peripheral kind (or falls back cleanly to hint_page/hint_usage).
 */
static inline bool
annibale_hid_parse_descriptor(const uint8_t *desc, size_t len,
    uint16_t hint_page, uint16_t hint_usage, struct annibale_hid_parsed *out)
{
	if (desc == NULL || out == NULL || len == 0u || len > ANNIBALE_HID_MAX_DESC_BYTES) {
		return false;
	}
	memset(out, 0, sizeof(*out));
	out->led_map.num_bit = 0xffu;
	out->led_map.caps_bit = 0xffu;
	out->led_map.scroll_bit = 0xffu;

	struct annibale_hid_global_state g;
	struct annibale_hid_global_state stack[ANNIBALE_HID_MAX_STACK_DEPTH];
	uint32_t stack_depth = 0u;
	struct annibale_hid_local_state loc;
	struct annibale_hid_report_cursor cursors[ANNIBALE_HID_MAX_CURSORS];
	uint32_t cursor_count = 0u;
	memset(&g, 0, sizeof(g));
	memset(&loc, 0, sizeof(loc));

	uint32_t collection_depth = 0u;
	bool kind_from_consumer = false;
	bool has_wheel_v = false;
	bool has_wheel_h = false;
	uint32_t pointer_buttons = 0u;

	size_t off = 0u;
	while (off < len) {
		uint8_t prefix = desc[off++];
		if (prefix == 0xfeu) {
			/* Long item: bDataSize + bLongItemTag + data */
			if (off + 2u > len) {
				return false;
			}
			uint8_t dsz = desc[off];
			off += 2u;
			if (dsz > len - off) {
				return false;
			}
			off += dsz;
			continue;
		}

		uint32_t size_code = prefix & 0x03u;
		uint32_t dlen = (size_code == 3u) ? 4u : size_code;
		uint32_t type = (prefix >> 2u) & 0x03u;
		uint32_t tag  = (prefix >> 4u) & 0x0fu;
		if (dlen > len - off) {
			return false;
		}
		const uint8_t *data = desc + off;
		off += dlen;

		if (type == 1u) {
			/* Global item */
			uint32_t uval = annibale_hid_read_u32_le(data, dlen);
			int32_t sval = annibale_hid_read_s32_le(data, dlen);
			switch (tag) {
			case 0x0u: g.usage_page = (uint16_t)(uval & 0xffffu); break;
			case 0x1u: g.logical_min = sval; break;
			case 0x2u: g.logical_max = sval; break;
			case 0x7u: g.report_size = uval; break;
			case 0x8u:
				if (uval == 0u || uval > 255u) {
					return false;
				}
				g.report_id = (uint8_t)uval;
				out->uses_report_ids = true;
				break;
			case 0x9u: g.report_count = uval; break;
			case 0xau: /* Push */
				if (stack_depth >= ANNIBALE_HID_MAX_STACK_DEPTH) {
					return false;
				}
				stack[stack_depth++] = g;
				break;
			case 0xbu: /* Pop */
				if (stack_depth == 0u) {
					return false;
				}
				g = stack[--stack_depth];
				break;
			default:
				break;
			}
		} else if (type == 2u) {
			/* Local item (USB HID 1.11 §6.2.2.8: 32-bit items carry extended usage page in upper 16 bits). */
			uint32_t uval = annibale_hid_read_u32_le(data, dlen);
			uint16_t usage16 = (uint16_t)(uval & 0xffffu);
			if (dlen == 4u && (uval >> 16u) != 0u && (tag == 0x0u || tag == 0x1u || tag == 0x2u)) {
				loc.ext_usage_page = (uint16_t)(uval >> 16u);
			}
			switch (tag) {
			case 0x0u:
				if (loc.usage_count < ANNIBALE_HID_MAX_LOCAL_USAGES) {
					loc.usages[loc.usage_count++] = usage16;
				}
				break;
			case 0x1u:
				loc.has_min = true;
				loc.usage_min = usage16;
				break;
			case 0x2u:
				loc.has_max = true;
				loc.usage_max = usage16;
				break;
			default:
				break;
			}
		} else if (type == 0u) {
			/* Main item */
			uint32_t flags = annibale_hid_read_u32_le(data, dlen);
			uint16_t eff_page = loc.ext_usage_page != 0u ? loc.ext_usage_page : g.usage_page;
			if (tag == 0xau) {
				/* Collection */
				if (collection_depth == 0u && flags == 0x01u) {
					uint16_t app_usage = loc.usage_count > 0u ? loc.usages[0] : loc.usage_min;
					uint16_t detected = annibale_hid_kind_from_app_usage(eff_page, app_usage);
					if (detected != ANNIBALE_EXT_HID_KIND_NONE) {
						/* Let a real Pointer/Gamepad/Stylus/Keyboard collection override a
						 * leading Consumer Control collection, while keeping primary Keyboard
						 * intact when a trailing Consumer collection follows it. */
						if (out->kind == ANNIBALE_EXT_HID_KIND_NONE) {
							out->kind = (uint8_t)detected;
							kind_from_consumer = (eff_page == ANNIBALE_HID_PAGE_CONSUMER);
						} else if (kind_from_consumer && eff_page != ANNIBALE_HID_PAGE_CONSUMER) {
							out->kind = (uint8_t)detected;
							kind_from_consumer = false;
						}
					}
				}
				if (collection_depth >= 16u) {
					return false;
				}
				collection_depth++;
			} else if (tag == 0xcu) {
				/* End Collection */
				if (collection_depth == 0u) {
					return false;
				}
				collection_depth--;
			} else if (tag == 0x8u || tag == 0x9u) {
				/* Input (0x8) or Output (0x9) */
				uint8_t is_output = (tag == 0x9u) ? 1u : 0u;
				if (g.report_size > 256u || g.report_count > 512u) {
					return false;
				}
				uint32_t total_bits = g.report_size * g.report_count;
				uint16_t *bit_pos = annibale_hid_cursor_find(cursors, &cursor_count,
				    ANNIBALE_HID_MAX_CURSORS, g.report_id, is_output);
				if (bit_pos == NULL || (uint32_t)(*bit_pos) + total_bits > ANNIBALE_HID_MAX_REPORT_BITS) {
					return false;
				}
				uint16_t start_bit = *bit_pos;
				*bit_pos = (uint16_t)(*bit_pos + total_bits);

				bool is_const = (flags & ANNIBALE_HID_MAIN_CONSTANT) != 0u;
				bool is_var   = (flags & ANNIBALE_HID_MAIN_VARIABLE) != 0u;
				bool is_rel   = (flags & ANNIBALE_HID_MAIN_RELATIVE) != 0u;

				if (!is_const && g.report_size > 0u && g.report_size <= 32u && g.report_count > 0u) {
					if (is_output) {
						/* Capture LED Output Report mapping (Page 0x08). */
						if (g.usage_page == ANNIBALE_HID_PAGE_LED && is_var && g.report_size == 1u) {
							out->caps |= ANNIBALE_EXT_HID_CAP_KBD_LEDS;
							out->led_map.present = true;
							out->led_map.report_id = g.report_id;
							uint32_t end_bytes = ((uint32_t)(*bit_pos) + 7u) / 8u;
							if (end_bytes > out->led_map.total_bytes && end_bytes <= 8u) {
								out->led_map.total_bytes = (uint8_t)end_bytes;
							}
							for (uint32_t i = 0u; i < g.report_count; i++) {
								uint16_t u = 0u;
								if (loc.usage_count > 0u) {
									u = loc.usages[i < loc.usage_count ? i : loc.usage_count - 1u];
								} else if (loc.has_min) {
									u = (uint16_t)(loc.usage_min + i);
								}
								uint32_t bpos = (uint32_t)start_bit + i;
								if (bpos < 64u) {
									if (u == ANNIBALE_HID_USAGE_LED_NUM_LOCK) {
										out->led_map.num_bit = (uint8_t)bpos;
									} else if (u == ANNIBALE_HID_USAGE_LED_CAPS_LOCK) {
										out->led_map.caps_bit = (uint8_t)bpos;
									} else if (u == ANNIBALE_HID_USAGE_LED_SCROLL_LOCK) {
										out->led_map.scroll_bit = (uint8_t)bpos;
									}
								}
							}
						}
					} else if (out->field_count < ANNIBALE_HID_MAX_FIELDS) {
						struct annibale_hid_field *f = &out->fields[out->field_count++];
						memset(f, 0, sizeof(*f));
						f->report_id = g.report_id;
						f->is_array = is_var ? 0u : 1u;
						f->is_relative = is_rel ? 1u : 0u;
						f->bit_size = (uint8_t)g.report_size;
						f->bit_offset = start_bit;
						f->report_count = (uint16_t)(g.report_count > 256u ? 256u : g.report_count);
						f->usage_page = eff_page;
						f->logical_min = g.logical_min;
						f->logical_max = g.logical_max;
						if (loc.usage_count > 0u) {
							f->usage_list_count = (uint8_t)loc.usage_count;
							memcpy(f->usage_list, loc.usages, loc.usage_count * sizeof(uint16_t));
							f->usage_min = loc.usages[0];
							f->usage_max = loc.usages[loc.usage_count - 1u];
						} else if (loc.has_min) {
							f->usage_min = loc.usage_min;
							f->usage_max = loc.has_max ? loc.usage_max : loc.usage_min;
						}

						/* Track capabilities from input usages. */
						if (f->usage_page == ANNIBALE_HID_PAGE_CONSUMER) {
							out->caps |= ANNIBALE_EXT_HID_CAP_CONSUMER_KEYS;
							for (uint32_t i = 0u; i < f->report_count; i++) {
								uint16_t u = annibale_hid_field_usage_at(f, i);
								if (u == ANNIBALE_HID_USAGE_CONS_AC_PAN) {
									has_wheel_h = true;
								} else if (u == ANNIBALE_HID_USAGE_CONS_KBD_LAYOUT) {
									out->caps |= ANNIBALE_EXT_HID_CAP_GLOBE_KEY;
								}
							}
						} else if (f->usage_page == ANNIBALE_HID_PAGE_APPLE_VENDOR) {
							for (uint32_t i = 0u; i < f->report_count; i++) {
								if (annibale_hid_field_usage_at(f, i) == ANNIBALE_HID_USAGE_APPLE_FN_GLOBE) {
									out->caps |= ANNIBALE_EXT_HID_CAP_GLOBE_KEY;
								}
							}
						} else if (f->usage_page == ANNIBALE_HID_PAGE_BUTTON) {
							pointer_buttons += f->report_count;
						} else if (f->usage_page == ANNIBALE_HID_PAGE_GENERIC_DESKTOP) {
							for (uint32_t i = 0u; i < f->report_count; i++) {
								if (annibale_hid_field_usage_at(f, i) == ANNIBALE_HID_USAGE_GD_WHEEL) {
									has_wheel_v = true;
								}
							}
						} else if (f->usage_page == ANNIBALE_HID_PAGE_DIGITIZER) {
							for (uint32_t i = 0u; i < f->report_count; i++) {
								uint16_t u = annibale_hid_field_usage_at(f, i);
								if (u == ANNIBALE_HID_USAGE_DIG_TILT_X || u == ANNIBALE_HID_USAGE_DIG_TILT_Y) {
									out->caps |= ANNIBALE_EXT_HID_CAP_STYLUS_TILT;
								} else if (u == ANNIBALE_HID_USAGE_DIG_ERASER) {
									out->caps |= ANNIBALE_EXT_HID_CAP_STYLUS_ERASER;
								} else if (u == ANNIBALE_HID_USAGE_DIG_BARREL) {
									out->caps |= ANNIBALE_EXT_HID_CAP_STYLUS_BARREL;
								}
							}
						}
					}
				}
			}
			/* Clear local state after every Main item (USB HID 1.11 §6.2.2.8). */
			memset(&loc, 0, sizeof(loc));
		}
	}

	if (collection_depth != 0u || stack_depth != 0u) {
		return false;
	}
	if (out->kind == ANNIBALE_EXT_HID_KIND_NONE) {
		out->kind = (uint8_t)annibale_hid_kind_from_app_usage(hint_page, hint_usage);
	}
	if (out->kind == ANNIBALE_EXT_HID_KIND_NONE || out->field_count == 0u) {
		return false;
	}
	if (out->kind == ANNIBALE_EXT_HID_KIND_POINTER) {
		if (pointer_buttons == 0u) {
			pointer_buttons = 1u;
		}
		if (pointer_buttons > ANNIBALE_EXT_HID_MAX_POINTER_BUTTONS) {
			pointer_buttons = ANNIBALE_EXT_HID_MAX_POINTER_BUTTONS;
		}
		out->button_count = (uint8_t)pointer_buttons;
		out->scroll_axes = (uint8_t)((has_wheel_v ? 1u : 0u) + (has_wheel_h ? 1u : 0u));
	}
	out->valid = true;
	return true;
}

/* ---- Bitfield extraction & integer-only Q16.16 scaling ------------------- */

static inline bool
annibale_hid_extract_bits(const uint8_t *buf, size_t len, uint32_t bit_off, uint32_t bit_size,
    uint32_t *out_u)
{
	if (bit_size == 0u || bit_size > 32u || (uint64_t)bit_off + bit_size > (uint64_t)len * 8u) {
		return false;
	}
	uint32_t v = 0u;
	for (uint32_t i = 0u; i < bit_size; i++) {
		uint32_t pos = bit_off + i;
		uint32_t byte_i = pos >> 3u;
		uint32_t bit_i  = pos & 7u;
		if ((buf[byte_i] & (1u << bit_i)) != 0u) {
			v |= (1u << i);
		}
	}
	*out_u = v;
	return true;
}

static inline int32_t
annibale_hid_sign_extend(uint32_t u, uint32_t bit_size)
{
	if (bit_size == 0u || bit_size >= 32u) {
		return (int32_t)u;
	}
	uint32_t sign = 1u << (bit_size - 1u);
	if ((u & sign) != 0u) {
		u |= ~(sign - 1u);
	}
	return (int32_t)u;
}

static inline int32_t
annibale_hid_read_field_val(const uint8_t *buf, size_t len, uint32_t bit_off,
    uint32_t bit_size, int32_t logical_min, bool *ok)
{
	uint32_t u = 0u;
	if (!annibale_hid_extract_bits(buf, len, bit_off, bit_size, &u)) {
		*ok = false;
		return 0;
	}
	*ok = true;
	if (logical_min < 0) {
		return annibale_hid_sign_extend(u, bit_size);
	}
	return (int32_t)u;
}

static inline int32_t
annibale_hid_sat_q16(int64_t v)
{
	if (v > 0x7fffffffLL) {
		return 0x7fffffff;
	}
	if (v < -0x7fffffffLL) {
		return -0x7fffffff;
	}
	return (int32_t)v;
}

static inline int32_t
annibale_hid_norm_signed_q16(int32_t val, int32_t lmin, int32_t lmax)
{
	int64_t span = (int64_t)lmax - (int64_t)lmin;
	if (span <= 0) {
		return 0;
	}
	if (val < lmin) val = lmin;
	if (val > lmax) val = lmax;
	/* Map [lmin, lmax] -> [-65536, +65536] using pure integer math. */
	int64_t num = ((int64_t)(val - lmin) * 2LL - span) * (int64_t)ANNIBALE_EXT_HID_Q16_ONE;
	int64_t q = num / span;
	if (q > ANNIBALE_EXT_HID_Q16_ONE) q = ANNIBALE_EXT_HID_Q16_ONE;
	if (q < ANNIBALE_EXT_HID_Q16_NEG_ONE) q = ANNIBALE_EXT_HID_Q16_NEG_ONE;
	return (int32_t)q;
}

static inline int32_t
annibale_hid_norm_unsigned_q16(int32_t val, int32_t lmin, int32_t lmax)
{
	int64_t span = (int64_t)lmax - (int64_t)lmin;
	if (span <= 0) {
		return 0;
	}
	if (val < lmin) val = lmin;
	if (val > lmax) val = lmax;
	int64_t q = ((int64_t)(val - lmin) * (int64_t)ANNIBALE_EXT_HID_Q16_ONE) / span;
	if (q > ANNIBALE_EXT_HID_Q16_ONE) q = ANNIBALE_EXT_HID_Q16_ONE;
	if (q < 0) q = 0;
	return (int32_t)q;
}

static inline uint32_t
annibale_hid_hat_to_dpad(int32_t val, int32_t lmin)
{
	int32_t dir = val - lmin;
	switch (dir) {
	case 0: return ANNIBALE_PAD_BTN_DPAD_UP;
	case 1: return ANNIBALE_PAD_BTN_DPAD_UP | ANNIBALE_PAD_BTN_DPAD_RIGHT;
	case 2: return ANNIBALE_PAD_BTN_DPAD_RIGHT;
	case 3: return ANNIBALE_PAD_BTN_DPAD_DOWN | ANNIBALE_PAD_BTN_DPAD_RIGHT;
	case 4: return ANNIBALE_PAD_BTN_DPAD_DOWN;
	case 5: return ANNIBALE_PAD_BTN_DPAD_DOWN | ANNIBALE_PAD_BTN_DPAD_LEFT;
	case 6: return ANNIBALE_PAD_BTN_DPAD_LEFT;
	case 7: return ANNIBALE_PAD_BTN_DPAD_UP | ANNIBALE_PAD_BTN_DPAD_LEFT;
	default: return 0u;
	}
}

static inline uint32_t
annibale_hid_map_gamepad_button(uint8_t profile, uint16_t usage)
{
	/* Standard HID / Xbox / MFi / DualSense / Switch button numbering (Page 0x09). */
	if (profile == ANNIBALE_EXT_HID_PAD_PS4 || profile == ANNIBALE_EXT_HID_PAD_PS5) {
		switch (usage) {
		case 1u:  return ANNIBALE_PAD_BTN_X;      /* Square */
		case 2u:  return ANNIBALE_PAD_BTN_A;      /* Cross */
		case 3u:  return ANNIBALE_PAD_BTN_B;      /* Circle */
		case 4u:  return ANNIBALE_PAD_BTN_Y;      /* Triangle */
		case 5u:  return ANNIBALE_PAD_BTN_L1;
		case 6u:  return ANNIBALE_PAD_BTN_R1;
		case 9u:  return ANNIBALE_PAD_SYS_OPTIONS; /* Create / Share */
		case 10u: return ANNIBALE_PAD_SYS_MENU;    /* Options */
		case 11u: return ANNIBALE_PAD_BTN_L3;
		case 12u: return ANNIBALE_PAD_BTN_R3;
		case 13u: return ANNIBALE_PAD_SYS_HOME;    /* PS button */
		default:  return 0u;
		}
	}
	switch (usage) {
	case 1u:  return ANNIBALE_PAD_BTN_A;
	case 2u:  return ANNIBALE_PAD_BTN_B;
	case 4u:  return ANNIBALE_PAD_BTN_X;
	case 5u:  return ANNIBALE_PAD_BTN_Y;
	case 7u:  return ANNIBALE_PAD_BTN_L1;
	case 8u:  return ANNIBALE_PAD_BTN_R1;
	case 11u: return ANNIBALE_PAD_SYS_OPTIONS;
	case 12u: return ANNIBALE_PAD_SYS_MENU;
	case 13u: return ANNIBALE_PAD_SYS_HOME;
	case 14u: return ANNIBALE_PAD_BTN_L3;
	case 15u: return ANNIBALE_PAD_BTN_R3;
	default:  return 0u;
	}
}

static inline bool
annibale_hid_ext_list_has(const struct annibale_hid_ext_key *list, uint32_t count,
    uint8_t report_id, uint16_t page, uint16_t usage)
{
	for (uint32_t i = 0u; i < count; i++) {
		if (list[i].report_id == report_id && list[i].page == page && list[i].usage == usage) {
			return true;
		}
	}
	return false;
}

static inline void
annibale_hid_ext_list_add(struct annibale_hid_ext_key *list, uint32_t *count,
    uint8_t report_id, uint16_t page, uint16_t usage)
{
	if (usage == 0u || *count >= ANNIBALE_HID_MAX_TRACKED_EXT ||
	    annibale_hid_ext_list_has(list, *count, report_id, page, usage)) {
		return;
	}
	list[*count].page = page;
	list[*count].usage = usage;
	list[*count].report_id = report_id;
	list[*count].reserved = 0u;
	(*count)++;
}

/*
 * Decode a single raw HID input report using the parsed descriptor, updating
 * decode state and invoking the appropriate callback(s) in ops.
 */
static inline bool
annibale_hid_parse_report(const struct annibale_hid_parsed *parsed,
    struct annibale_hid_decode_state *st, uint8_t gamepad_profile,
    const uint8_t *report, size_t report_len,
    const struct annibale_hid_emit_ops *ops, void *ctx)
{
	if (parsed == NULL || !parsed->valid || st == NULL || report == NULL ||
	    report_len == 0u || report_len > ANNIBALE_HID_MAX_REPORT_BYTES || ops == NULL) {
		return false;
	}

	uint8_t report_id = 0u;
	const uint8_t *payload = report;
	size_t plen = report_len;
	if (parsed->uses_report_ids) {
		report_id = report[0];
		payload = report + 1u;
		plen = report_len - 1u;
		if (plen == 0u) {
			return false;
		}
	}

	bool matched_any = false;
	for (uint32_t i = 0u; i < parsed->field_count; i++) {
		if (parsed->fields[i].report_id == report_id) {
			matched_any = true;
			break;
		}
	}
	if (!matched_any) {
		return false;
	}

	if (parsed->kind == ANNIBALE_EXT_HID_KIND_KEYBOARD) {
		uint8_t new_kbd[32];
		memset(new_kbd, 0, sizeof(new_kbd));
		struct annibale_hid_ext_key new_ext[ANNIBALE_HID_MAX_TRACKED_EXT];
		uint32_t new_ext_count = 0u;
		bool saw_kbd = false;
		bool saw_ext = false;
		bool phantom_rollover = false;

		for (uint32_t fi = 0u; fi < parsed->field_count; fi++) {
			const struct annibale_hid_field *f = &parsed->fields[fi];
			if (f->report_id != report_id) {
				continue;
			}
			if (f->usage_page == ANNIBALE_HID_PAGE_KEYBOARD) {
				saw_kbd = true;
				for (uint32_t ci = 0u; ci < f->report_count; ci++) {
					uint32_t u = 0u;
					if (!annibale_hid_extract_bits(payload, plen,
					    (uint32_t)f->bit_offset + ci * f->bit_size, f->bit_size, &u)) {
						continue;
					}
					if (f->is_array) {
						/* USB HID 1.11 §B.1: ErrorRollOver (0x01) means keep prior key array. */
						if (u == 1u) {
							phantom_rollover = true;
						} else if (u >= 4u && u < 256u) {
							new_kbd[u >> 3u] |= (uint8_t)(1u << (u & 7u));
						}
					} else if (u != 0u) {
						uint16_t usage = annibale_hid_field_usage_at(f, ci);
						if (usage >= 4u && usage < 256u) {
							new_kbd[usage >> 3u] |= (uint8_t)(1u << (usage & 7u));
						}
					}
				}
			} else if (f->usage_page == ANNIBALE_HID_PAGE_CONSUMER ||
			           f->usage_page == ANNIBALE_HID_PAGE_APPLE_VENDOR) {
				saw_ext = true;
				for (uint32_t ci = 0u; ci < f->report_count; ci++) {
					uint32_t u = 0u;
					if (!annibale_hid_extract_bits(payload, plen,
					    (uint32_t)f->bit_offset + ci * f->bit_size, f->bit_size, &u)) {
						continue;
					}
					if (f->is_array) {
						if (u != 0u && u <= 0xffffu) {
							annibale_hid_ext_list_add(new_ext, &new_ext_count,
							    report_id, f->usage_page, (uint16_t)u);
						}
					} else if (u != 0u) {
						uint16_t usage = annibale_hid_field_usage_at(f, ci);
						annibale_hid_ext_list_add(new_ext, &new_ext_count,
						    report_id, f->usage_page, usage);
					}
				}
			}
		}

		if (saw_kbd && phantom_rollover) {
			/* Preserve prior non-modifier keys while keeping freshly decoded modifiers (0xe0..0xe7). */
			uint8_t mod_byte = new_kbd[0xe0u >> 3u];
			memcpy(new_kbd, st->kbd_bitmap, sizeof(new_kbd));
			new_kbd[0xe0u >> 3u] = mod_byte;
		}

		if (saw_kbd && ops->on_key != NULL) {
			/* Release regular keys before modifiers; press modifiers before regular keys. */
			for (uint32_t code = 4u; code < 256u; code++) {
				if (code >= 0xe0u && code <= 0xe7u) {
					continue;
				}
				bool was = (st->kbd_bitmap[code >> 3u] & (1u << (code & 7u))) != 0u;
				bool now = (new_kbd[code >> 3u] & (1u << (code & 7u))) != 0u;
				if (was && !now) {
					ops->on_key(ctx, ANNIBALE_HID_PAGE_KEYBOARD, (uint16_t)code, false);
				}
			}
			for (uint32_t code = 0xe0u; code <= 0xe7u; code++) {
				bool was = (st->kbd_bitmap[code >> 3u] & (1u << (code & 7u))) != 0u;
				bool now = (new_kbd[code >> 3u] & (1u << (code & 7u))) != 0u;
				if (was && !now) {
					ops->on_key(ctx, ANNIBALE_HID_PAGE_KEYBOARD, (uint16_t)code, false);
				}
			}
			for (uint32_t code = 0xe0u; code <= 0xe7u; code++) {
				bool was = (st->kbd_bitmap[code >> 3u] & (1u << (code & 7u))) != 0u;
				bool now = (new_kbd[code >> 3u] & (1u << (code & 7u))) != 0u;
				if (!was && now) {
					ops->on_key(ctx, ANNIBALE_HID_PAGE_KEYBOARD, (uint16_t)code, true);
				}
			}
			for (uint32_t code = 4u; code < 256u; code++) {
				if (code >= 0xe0u && code <= 0xe7u) {
					continue;
				}
				bool was = (st->kbd_bitmap[code >> 3u] & (1u << (code & 7u))) != 0u;
				bool now = (new_kbd[code >> 3u] & (1u << (code & 7u))) != 0u;
				if (!was && now) {
					ops->on_key(ctx, ANNIBALE_HID_PAGE_KEYBOARD, (uint16_t)code, true);
				}
			}
			memcpy(st->kbd_bitmap, new_kbd, sizeof(new_kbd));
		}

		if (saw_ext && ops->on_key != NULL) {
			struct annibale_hid_ext_key merged[ANNIBALE_HID_MAX_TRACKED_EXT];
			uint32_t merged_count = 0u;
			for (uint32_t i = 0u; i < st->ext_count; i++) {
				if (st->ext_keys[i].report_id != report_id) {
					annibale_hid_ext_list_add(merged, &merged_count,
					    st->ext_keys[i].report_id, st->ext_keys[i].page, st->ext_keys[i].usage);
				} else if (!annibale_hid_ext_list_has(new_ext, new_ext_count,
				    report_id, st->ext_keys[i].page, st->ext_keys[i].usage)) {
					ops->on_key(ctx, st->ext_keys[i].page, st->ext_keys[i].usage, false);
				}
			}
			for (uint32_t i = 0u; i < new_ext_count; i++) {
				if (!annibale_hid_ext_list_has(st->ext_keys, st->ext_count,
				    report_id, new_ext[i].page, new_ext[i].usage)) {
					ops->on_key(ctx, new_ext[i].page, new_ext[i].usage, true);
				}
				annibale_hid_ext_list_add(merged, &merged_count,
				    report_id, new_ext[i].page, new_ext[i].usage);
			}
			st->ext_count = merged_count;
			if (merged_count > 0u) {
				memcpy(st->ext_keys, merged, merged_count * sizeof(merged[0]));
			}
		}
		return true;
	}

	if (parsed->kind == ANNIBALE_EXT_HID_KIND_POINTER) {
		uint32_t buttons = st->has_last_ptr ? st->last_ptr_buttons : 0u;
		bool saw_buttons = false;
		bool saw_pointer = false;
		int64_t dx = 0, dy = 0, sx = 0, sy = 0;

		for (uint32_t fi = 0u; fi < parsed->field_count; fi++) {
			const struct annibale_hid_field *f = &parsed->fields[fi];
			if (f->report_id != report_id) {
				continue;
			}
			if (f->usage_page == ANNIBALE_HID_PAGE_BUTTON && !f->is_array) {
				saw_pointer = true;
				if (!saw_buttons) {
					buttons = 0u;
					saw_buttons = true;
				}
				for (uint32_t ci = 0u; ci < f->report_count; ci++) {
					uint32_t u = 0u;
					if (!annibale_hid_extract_bits(payload, plen,
					    (uint32_t)f->bit_offset + ci * f->bit_size, f->bit_size, &u)) {
						continue;
					}
					uint16_t b = annibale_hid_field_usage_at(f, ci);
					if (u != 0u && b >= 1u && b <= ANNIBALE_EXT_HID_MAX_POINTER_BUTTONS) {
						buttons |= (1u << (b - 1u));
					}
				}
			} else if (f->usage_page == ANNIBALE_HID_PAGE_GENERIC_DESKTOP && !f->is_array) {
				for (uint32_t ci = 0u; ci < f->report_count; ci++) {
					bool ok = false;
					int32_t val = annibale_hid_read_field_val(payload, plen,
					    (uint32_t)f->bit_offset + ci * f->bit_size, f->bit_size,
					    f->is_relative ? -1 : f->logical_min, &ok);
					if (!ok) {
						continue;
					}
					uint16_t usage = annibale_hid_field_usage_at(f, ci);
					if (usage == ANNIBALE_HID_USAGE_GD_X) { dx += val; saw_pointer = true; }
					else if (usage == ANNIBALE_HID_USAGE_GD_Y) { dy += val; saw_pointer = true; }
					else if (usage == ANNIBALE_HID_USAGE_GD_WHEEL) { sy += val; saw_pointer = true; }
				}
			} else if (f->usage_page == ANNIBALE_HID_PAGE_CONSUMER && !f->is_array) {
				for (uint32_t ci = 0u; ci < f->report_count; ci++) {
					bool ok = false;
					int32_t val = annibale_hid_read_field_val(payload, plen,
					    (uint32_t)f->bit_offset + ci * f->bit_size, f->bit_size,
					    -1, &ok);
					if (ok && annibale_hid_field_usage_at(f, ci) == ANNIBALE_HID_USAGE_CONS_AC_PAN) {
						sx += val;
						saw_pointer = true;
					}
				}
			}
		}

		if (!saw_pointer) {
			return false;
		}
		st->last_ptr_buttons = buttons;
		st->has_last_ptr = true;
		if (ops->on_pointer != NULL) {
			ops->on_pointer(ctx, buttons,
			    annibale_hid_sat_q16(dx * (int64_t)ANNIBALE_EXT_HID_Q16_ONE),
			    annibale_hid_sat_q16(dy * (int64_t)ANNIBALE_EXT_HID_Q16_ONE),
			    annibale_hid_sat_q16(sx * (int64_t)ANNIBALE_EXT_HID_Q16_ONE),
			    annibale_hid_sat_q16(sy * (int64_t)ANNIBALE_EXT_HID_Q16_ONE));
		}
		return true;
	}

	if (parsed->kind == ANNIBALE_EXT_HID_KIND_GAMEPAD) {
		uint32_t buttons = 0u;
		int32_t axes[ANNIBALE_EXT_HID_MAX_GAMEPAD_AXES] = { 0 };
		bool has_z = false;
		bool has_rx = false;
		bool saw_gamepad = false;

		for (uint32_t fi = 0u; fi < parsed->field_count; fi++) {
			const struct annibale_hid_field *f = &parsed->fields[fi];
			if (f->report_id != report_id || f->is_array) {
				continue;
			}
			if (f->usage_page == ANNIBALE_HID_PAGE_BUTTON) {
				saw_gamepad = true;
				for (uint32_t ci = 0u; ci < f->report_count; ci++) {
					uint32_t u = 0u;
					if (!annibale_hid_extract_bits(payload, plen,
					    (uint32_t)f->bit_offset + ci * f->bit_size, f->bit_size, &u) || u == 0u) {
						continue;
					}
					buttons |= annibale_hid_map_gamepad_button(gamepad_profile,
					    annibale_hid_field_usage_at(f, ci));
				}
			} else if (f->usage_page == ANNIBALE_HID_PAGE_CONSUMER) {
				for (uint32_t ci = 0u; ci < f->report_count; ci++) {
					uint16_t usage = annibale_hid_field_usage_at(f, ci);
					if (usage == ANNIBALE_HID_USAGE_CONS_AC_HOME ||
					    usage == ANNIBALE_HID_USAGE_CONS_AC_BACK_OPTS ||
					    usage == ANNIBALE_HID_USAGE_CONS_AC_EXIT_MENU ||
					    usage == ANNIBALE_HID_USAGE_CONS_RECORD_SHARE) {
						saw_gamepad = true;
					}
					uint32_t u = 0u;
					if (!annibale_hid_extract_bits(payload, plen,
					    (uint32_t)f->bit_offset + ci * f->bit_size, f->bit_size, &u) || u == 0u) {
						continue;
					}
					if (usage == ANNIBALE_HID_USAGE_CONS_AC_HOME) buttons |= ANNIBALE_PAD_SYS_HOME;
					else if (usage == ANNIBALE_HID_USAGE_CONS_AC_BACK_OPTS) buttons |= ANNIBALE_PAD_SYS_OPTIONS;
					else if (usage == ANNIBALE_HID_USAGE_CONS_AC_EXIT_MENU) buttons |= ANNIBALE_PAD_SYS_MENU;
					else if (usage == ANNIBALE_HID_USAGE_CONS_RECORD_SHARE) buttons |= ANNIBALE_PAD_SYS_SHARE;
				}
			} else if (f->usage_page == ANNIBALE_HID_PAGE_SIMULATION) {
				for (uint32_t ci = 0u; ci < f->report_count; ci++) {
					bool ok = false;
					int32_t val = annibale_hid_read_field_val(payload, plen,
					    (uint32_t)f->bit_offset + ci * f->bit_size, f->bit_size, f->logical_min, &ok);
					if (!ok) continue;
					uint16_t usage = annibale_hid_field_usage_at(f, ci);
					if (usage == ANNIBALE_HID_USAGE_SIM_BRAKE) {
						saw_gamepad = true;
						axes[ANNIBALE_PAD_AXIS_L2] = annibale_hid_norm_unsigned_q16(val, f->logical_min, f->logical_max);
					} else if (usage == ANNIBALE_HID_USAGE_SIM_ACCEL) {
						saw_gamepad = true;
						axes[ANNIBALE_PAD_AXIS_R2] = annibale_hid_norm_unsigned_q16(val, f->logical_min, f->logical_max);
					}
				}
			} else if (f->usage_page == ANNIBALE_HID_PAGE_GENERIC_DESKTOP) {
				for (uint32_t ci = 0u; ci < f->report_count; ci++) {
					bool ok = false;
					int32_t val = annibale_hid_read_field_val(payload, plen,
					    (uint32_t)f->bit_offset + ci * f->bit_size, f->bit_size, f->logical_min, &ok);
					if (!ok) continue;
					uint16_t usage = annibale_hid_field_usage_at(f, ci);
					if (usage == ANNIBALE_HID_USAGE_GD_HAT) {
						saw_gamepad = true;
						buttons |= annibale_hid_hat_to_dpad(val, f->logical_min);
					} else if (usage == ANNIBALE_HID_USAGE_GD_X) {
						saw_gamepad = true;
						axes[ANNIBALE_PAD_AXIS_LX] = annibale_hid_norm_signed_q16(val, f->logical_min, f->logical_max);
					} else if (usage == ANNIBALE_HID_USAGE_GD_Y) {
						saw_gamepad = true;
						axes[ANNIBALE_PAD_AXIS_LY] = annibale_hid_norm_signed_q16(val, f->logical_min, f->logical_max);
					} else if (usage == ANNIBALE_HID_USAGE_GD_Z) {
						saw_gamepad = true;
						has_z = true;
						axes[ANNIBALE_PAD_AXIS_RX] = annibale_hid_norm_signed_q16(val, f->logical_min, f->logical_max);
					} else if (usage == ANNIBALE_HID_USAGE_GD_RZ) {
						saw_gamepad = true;
						axes[ANNIBALE_PAD_AXIS_RY] = annibale_hid_norm_signed_q16(val, f->logical_min, f->logical_max);
					} else if (usage == ANNIBALE_HID_USAGE_GD_RX) {
						saw_gamepad = true;
						has_rx = true;
						if (has_z) {
							axes[ANNIBALE_PAD_AXIS_L2] = annibale_hid_norm_unsigned_q16(val, f->logical_min, f->logical_max);
						} else {
							axes[ANNIBALE_PAD_AXIS_RX] = annibale_hid_norm_signed_q16(val, f->logical_min, f->logical_max);
						}
					} else if (usage == ANNIBALE_HID_USAGE_GD_RY) {
						saw_gamepad = true;
						if (has_z && has_rx) {
							axes[ANNIBALE_PAD_AXIS_R2] = annibale_hid_norm_unsigned_q16(val, f->logical_min, f->logical_max);
						} else {
							axes[ANNIBALE_PAD_AXIS_RY] = annibale_hid_norm_signed_q16(val, f->logical_min, f->logical_max);
						}
					}
				}
			}
		}

		if (!saw_gamepad) {
			return false;
		}
		if (ops->on_gamepad != NULL) {
			ops->on_gamepad(ctx, buttons, axes);
		}
		return true;
	}

	if (parsed->kind == ANNIBALE_EXT_HID_KIND_STYLUS) {
		struct annibale_ext_hid_stylus_data s;
		bool saw_stylus = false;
		memset(&s, 0, sizeof(s));
		for (uint32_t fi = 0u; fi < parsed->field_count; fi++) {
			const struct annibale_hid_field *f = &parsed->fields[fi];
			if (f->report_id != report_id || f->is_array) {
				continue;
			}
			for (uint32_t ci = 0u; ci < f->report_count; ci++) {
				bool ok = false;
				int32_t val = annibale_hid_read_field_val(payload, plen,
				    (uint32_t)f->bit_offset + ci * f->bit_size, f->bit_size, f->logical_min, &ok);
				if (!ok) continue;
				uint16_t usage = annibale_hid_field_usage_at(f, ci);
				if (f->usage_page == ANNIBALE_HID_PAGE_DIGITIZER) {
					if (usage == ANNIBALE_HID_USAGE_DIG_IN_RANGE) { s.in_range = (val != 0) ? 1u : 0u; saw_stylus = true; }
					else if (usage == ANNIBALE_HID_USAGE_DIG_TIP) { s.touching = (val != 0) ? 1u : 0u; saw_stylus = true; }
					else if (usage == ANNIBALE_HID_USAGE_DIG_BARREL) {
						if (val != 0) s.button_mask |= 1u;
						saw_stylus = true;
					} else if (usage == ANNIBALE_HID_USAGE_DIG_ERASER) { s.eraser = (val != 0) ? 1u : 0u; saw_stylus = true; }
					else if (usage == ANNIBALE_HID_USAGE_DIG_PRESSURE) {
						s.tip_pressure_q16 = annibale_hid_norm_unsigned_q16(val, f->logical_min, f->logical_max);
						saw_stylus = true;
					} else if (usage == ANNIBALE_HID_USAGE_DIG_TILT_X) {
						s.tilt_x_q16 = annibale_hid_sat_q16((int64_t)val * ANNIBALE_EXT_HID_Q16_ONE);
						saw_stylus = true;
					} else if (usage == ANNIBALE_HID_USAGE_DIG_TILT_Y) {
						s.tilt_y_q16 = annibale_hid_sat_q16((int64_t)val * ANNIBALE_EXT_HID_Q16_ONE);
						saw_stylus = true;
					}
				} else if (f->usage_page == ANNIBALE_HID_PAGE_GENERIC_DESKTOP) {
					if (usage == ANNIBALE_HID_USAGE_GD_X) {
						s.x_q16 = annibale_hid_norm_unsigned_q16(val, f->logical_min, f->logical_max);
						saw_stylus = true;
					} else if (usage == ANNIBALE_HID_USAGE_GD_Y) {
						s.y_q16 = annibale_hid_norm_unsigned_q16(val, f->logical_min, f->logical_max);
						saw_stylus = true;
					}
				}
			}
		}
		if (!saw_stylus) {
			return false;
		}
		if (ops->on_stylus != NULL) {
			ops->on_stylus(ctx, &s);
		}
		return true;
	}

	return false;
}

/*
 * Encode ANNIBALE_EXT_HID_OUT_KBD_LED bitmask (bit0=Num, bit1=Caps, bit2=Scroll)
 * into a HID LED Output Report matching the descriptor's LED map.
 * Returns number of bytes written (0 if device has no LED Output Report).
 */
static inline size_t
annibale_hid_encode_kbd_led_report(const struct annibale_hid_parsed *parsed,
    uint32_t led_mask, uint8_t *out_report_id, uint8_t out_buf[8])
{
	if (parsed == NULL || !parsed->valid || !parsed->led_map.present || out_buf == NULL) {
		return 0u;
	}
	uint8_t nbytes = parsed->led_map.total_bytes;
	if (nbytes == 0u || nbytes > 8u) {
		return 0u;
	}
	memset(out_buf, 0, nbytes);
	if (out_report_id != NULL) {
		*out_report_id = parsed->led_map.report_id;
	}
	if ((led_mask & (1u << 0)) != 0u && parsed->led_map.num_bit < nbytes * 8u) {
		out_buf[parsed->led_map.num_bit >> 3u] |= (uint8_t)(1u << (parsed->led_map.num_bit & 7u));
	}
	if ((led_mask & (1u << 1)) != 0u && parsed->led_map.caps_bit < nbytes * 8u) {
		out_buf[parsed->led_map.caps_bit >> 3u] |= (uint8_t)(1u << (parsed->led_map.caps_bit & 7u));
	}
	if ((led_mask & (1u << 2)) != 0u && parsed->led_map.scroll_bit < nbytes * 8u) {
		out_buf[parsed->led_map.scroll_bit >> 3u] |= (uint8_t)(1u << (parsed->led_map.scroll_bit & 7u));
	}
	return nbytes;
}

#ifdef __cplusplus
}
#endif

#endif /* ANNIBALE_HID_PARSER_H */
