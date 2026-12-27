/*
 * Clean-room external HID peripheral ABI contract for HackiOS (K90 / iOS 26.6.2 / 23G90).
 *
 * Shared kernel/userland constants, fixed-size wire records, and classification
 * helpers for external USB (S8 Host) and Bluetooth (P5 HOGP / Classic HID)
 * keyboards, mice/pointers, game controllers, and styluses bridged into
 * backboardd's IOHIDEventSystem.
 *
 * The kernel-side bounded ring, coalescer, generation-isolated slot table, and
 * output filter live in bsd/dev/annibale/annibale_ext_hid_state.h.
 *
 * Freestanding C11 and C++17 compatible; requires only standard fixed-width types.
 */

#ifndef ANNIBALE_EXT_HID_H
#define ANNIBALE_EXT_HID_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(__cplusplus)
#define ANNIBALE_EXT_HID_STATIC_ASSERT(cond, msg) static_assert(cond, msg)
#else
#define ANNIBALE_EXT_HID_STATIC_ASSERT(cond, msg) _Static_assert(cond, msg)
#endif

/* ---- ABI version, slot limits, and bounded queue geometry ---------------- */

#define ANNIBALE_EXT_HID_ABI_VERSION          1u

#define ANNIBALE_EXT_HID_MAX_KEYBOARDS        8u
#define ANNIBALE_EXT_HID_MAX_POINTERS         8u
#define ANNIBALE_EXT_HID_MAX_GAMEPADS         4u
#define ANNIBALE_EXT_HID_MAX_STYLUSES         2u
#define ANNIBALE_EXT_HID_TOTAL_SLOTS          22u

#define ANNIBALE_EXT_HID_UNIQUE_ID_MAX        40u
#define ANNIBALE_EXT_HID_PRODUCT_NAME_MAX     128u
#define ANNIBALE_EXT_HID_RING_CAPACITY        64u
#define ANNIBALE_EXT_HID_MAX_EXT_KEYS         16u
#define ANNIBALE_EXT_HID_MAX_POINTER_BUTTONS  8u
#define ANNIBALE_EXT_HID_MAX_GAMEPAD_AXES     6u
#define ANNIBALE_EXT_HID_MAX_GAMEPAD_MOTORS   4u

/* Fixed-point 16.16 scale matching Apple IOHIDEvent scalar encoding. */
#define ANNIBALE_EXT_HID_Q16_ONE              ((int32_t)0x00010000)
#define ANNIBALE_EXT_HID_Q16_NEG_ONE          ((int32_t)-0x00010000)

/* ---- Verified 23G90 IOKit HID usage pages, usages, and event types ------- */

#define ANNIBALE_HID_PAGE_GENERIC_DESKTOP     0x0001u
#define ANNIBALE_HID_PAGE_KEYBOARD            0x0007u
#define ANNIBALE_HID_PAGE_LED                 0x0008u
#define ANNIBALE_HID_PAGE_BUTTON              0x0009u
#define ANNIBALE_HID_PAGE_CONSUMER            0x000cu
#define ANNIBALE_HID_PAGE_DIGITIZER           0x000du
#define ANNIBALE_HID_PAGE_APPLE_VENDOR        0xff00u

#define ANNIBALE_HID_USAGE_GD_POINTER         0x0001u
#define ANNIBALE_HID_USAGE_GD_MOUSE           0x0002u
#define ANNIBALE_HID_USAGE_GD_GAMEPAD         0x0005u
#define ANNIBALE_HID_USAGE_GD_KEYBOARD        0x0006u

#define ANNIBALE_HID_USAGE_KBD_POWER          0x0066u
#define ANNIBALE_HID_USAGE_KBD_LEFT_CTRL      0x00e0u
#define ANNIBALE_HID_USAGE_KBD_LEFT_SHIFT     0x00e1u
#define ANNIBALE_HID_USAGE_KBD_LEFT_ALT       0x00e2u
#define ANNIBALE_HID_USAGE_KBD_LEFT_GUI       0x00e3u
#define ANNIBALE_HID_USAGE_KBD_RIGHT_CTRL     0x00e4u
#define ANNIBALE_HID_USAGE_KBD_RIGHT_SHIFT    0x00e5u
#define ANNIBALE_HID_USAGE_KBD_RIGHT_ALT      0x00e6u
#define ANNIBALE_HID_USAGE_KBD_RIGHT_GUI      0x00e7u

#define ANNIBALE_HID_USAGE_LED_NUM_LOCK       0x0001u
#define ANNIBALE_HID_USAGE_LED_CAPS_LOCK      0x0002u
#define ANNIBALE_HID_USAGE_LED_SCROLL_LOCK    0x0003u
#define ANNIBALE_HID_USAGE_LED_PLAYER_BASE    0x004fu

#define ANNIBALE_HID_USAGE_CONS_CONTROL       0x0001u
#define ANNIBALE_HID_USAGE_CONS_POWER         0x0030u
#define ANNIBALE_HID_USAGE_CONS_RECORD_SHARE  0x00b2u
#define ANNIBALE_HID_USAGE_CONS_PLAY_PAUSE    0x00cdu
#define ANNIBALE_HID_USAGE_CONS_AC_EXIT_MENU  0x0204u
#define ANNIBALE_HID_USAGE_CONS_AC_BACK_OPTS  0x0209u
#define ANNIBALE_HID_USAGE_CONS_AC_HOME       0x0223u
#define ANNIBALE_HID_USAGE_CONS_KBD_LAYOUT    0x029du

#define ANNIBALE_HID_USAGE_DIG_PEN            0x0002u
#define ANNIBALE_HID_USAGE_DIG_TOUCH_SCREEN   0x0004u

#define ANNIBALE_HID_USAGE_APPLE_FN_GLOBE     0x0003u
#define ANNIBALE_HID_USAGE_APPLE_GC_MOTION    0x003bu
#define ANNIBALE_HID_USAGE_APPLE_GC_EXTENDED  0x0043u

/* 23G90 IOKit IOHIDEventType values verified via dsc.py disassembly. */
#define ANNIBALE_IOHID_EV_VENDOR_DEFINED      1u
#define ANNIBALE_IOHID_EV_BUTTON              2u
#define ANNIBALE_IOHID_EV_KEYBOARD            3u
#define ANNIBALE_IOHID_EV_SCROLL              6u
#define ANNIBALE_IOHID_EV_DIGITIZER           11u
#define ANNIBALE_IOHID_EV_ACCELEROMETER       13u
#define ANNIBALE_IOHID_EV_RELATIVE_POINTER    17u
#define ANNIBALE_IOHID_EV_GYRO                20u
#define ANNIBALE_IOHID_EV_GAME_CONTROLLER     35u
#define ANNIBALE_IOHID_EV_GENERIC_GESTURE     39u

/* ---- Device classes, transports, profiles, and capability bitmasks ------- */

enum annibale_ext_hid_kind {
	ANNIBALE_EXT_HID_KIND_NONE     = 0,
	ANNIBALE_EXT_HID_KIND_KEYBOARD = 1,
	ANNIBALE_EXT_HID_KIND_POINTER  = 2,
	ANNIBALE_EXT_HID_KIND_GAMEPAD  = 3,
	ANNIBALE_EXT_HID_KIND_STYLUS   = 4,
};

enum annibale_ext_hid_transport {
	ANNIBALE_EXT_HID_TRANSPORT_UNKNOWN   = 0,
	ANNIBALE_EXT_HID_TRANSPORT_USB       = 1,
	ANNIBALE_EXT_HID_TRANSPORT_BLUETOOTH = 2,
	ANNIBALE_EXT_HID_TRANSPORT_VIRTUAL   = 3,
};

enum annibale_ext_hid_gamepad_profile {
	ANNIBALE_EXT_HID_PAD_MFI    = 0,
	ANNIBALE_EXT_HID_PAD_XBOX   = 1,
	ANNIBALE_EXT_HID_PAD_PS4    = 2,
	ANNIBALE_EXT_HID_PAD_PS5    = 3,
	ANNIBALE_EXT_HID_PAD_SWITCH = 4,
};

/* Per-device capability flags (annibale_ext_hid_device_desc.caps). */
#define ANNIBALE_EXT_HID_CAP_GLOBE_KEY        (1u << 0)  /* Keyboard supports Fn/Globe key */
#define ANNIBALE_EXT_HID_CAP_CONSUMER_KEYS    (1u << 1)  /* Emits Consumer Page (0x0c) keys */
#define ANNIBALE_EXT_HID_CAP_KBD_LEDS         (1u << 2)  /* Accepts LED output reports */
#define ANNIBALE_EXT_HID_CAP_PTR_ABSOLUTE     (1u << 3)  /* Pointer can report absolute coords */
#define ANNIBALE_EXT_HID_CAP_PAD_HAPTICS      (1u << 4)  /* Gamepad has rumble/haptic motors */
#define ANNIBALE_EXT_HID_CAP_PAD_RGB_LIGHT    (1u << 5)  /* Gamepad has RGB light bar */
#define ANNIBALE_EXT_HID_CAP_PAD_ACCEL        (1u << 6)  /* Gamepad has accelerometer */
#define ANNIBALE_EXT_HID_CAP_PAD_GYRO         (1u << 7)  /* Gamepad has gyroscope */
#define ANNIBALE_EXT_HID_CAP_PAD_TOUCHPAD     (1u << 8)  /* Gamepad has 2-contact touchpad */
#define ANNIBALE_EXT_HID_CAP_PAD_PADDLES      (1u << 9)  /* Gamepad has 4 rear paddles */
#define ANNIBALE_EXT_HID_CAP_PAD_SWITCH_PAIR  (1u << 10) /* Paired Joy-Con / Pro Controller */
#define ANNIBALE_EXT_HID_CAP_STYLUS_TILT      (1u << 11) /* Stylus reports tilt/polar angles */
#define ANNIBALE_EXT_HID_CAP_STYLUS_ERASER    (1u << 12) /* Stylus supports eraser transducer */
#define ANNIBALE_EXT_HID_CAP_STYLUS_BARREL    (1u << 13) /* Stylus supports barrel double-tap */

/* Gamepad button bit positions (buttons_mask). */
#define ANNIBALE_PAD_BTN_A                    (1u << 0)
#define ANNIBALE_PAD_BTN_B                    (1u << 1)
#define ANNIBALE_PAD_BTN_X                    (1u << 2)
#define ANNIBALE_PAD_BTN_Y                    (1u << 3)
#define ANNIBALE_PAD_BTN_L1                   (1u << 4)
#define ANNIBALE_PAD_BTN_R1                   (1u << 5)
#define ANNIBALE_PAD_BTN_L3                   (1u << 8)
#define ANNIBALE_PAD_BTN_R3                   (1u << 9)
#define ANNIBALE_PAD_BTN_DPAD_UP              (1u << 12)
#define ANNIBALE_PAD_BTN_DPAD_DOWN            (1u << 13)
#define ANNIBALE_PAD_BTN_DPAD_LEFT            (1u << 14)
#define ANNIBALE_PAD_BTN_DPAD_RIGHT           (1u << 15)
#define ANNIBALE_PAD_BTN_GAME_MASK            0x0000f33fu

/* Gamepad consumer/system buttons mapped to Consumer Page events. */
#define ANNIBALE_PAD_SYS_MENU                 (1u << 16) /* Consumer 0x204 */
#define ANNIBALE_PAD_SYS_OPTIONS              (1u << 17) /* Consumer 0x209 */
#define ANNIBALE_PAD_SYS_HOME                 (1u << 18) /* Consumer 0x223 */
#define ANNIBALE_PAD_SYS_SHARE                (1u << 19) /* Consumer 0x0b2 */
#define ANNIBALE_PAD_SYS_MASK                 0x000f0000u

/* Optional rear paddles (bits 20..23). */
#define ANNIBALE_PAD_PADDLE_SHIFT             20u
#define ANNIBALE_PAD_PADDLE_MASK              (0xfu << ANNIBALE_PAD_PADDLE_SHIFT)

/* Gamepad axis indices (axes_q16[6]). */
enum annibale_ext_hid_pad_axis {
	ANNIBALE_PAD_AXIS_LX = 0,
	ANNIBALE_PAD_AXIS_LY = 1,
	ANNIBALE_PAD_AXIS_RX = 2,
	ANNIBALE_PAD_AXIS_RY = 3,
	ANNIBALE_PAD_AXIS_L2 = 4,
	ANNIBALE_PAD_AXIS_R2 = 5,
};

/* Event operation codes (annibale_ext_hid_event.op). */
enum annibale_ext_hid_event_op {
	ANNIBALE_EXT_HID_OP_NONE            = 0,
	ANNIBALE_EXT_HID_OP_ATTACH          = 1,
	ANNIBALE_EXT_HID_OP_UPDATE_PROPS    = 2,
	ANNIBALE_EXT_HID_OP_DETACH          = 3,
	ANNIBALE_EXT_HID_OP_KEY             = 4,
	ANNIBALE_EXT_HID_OP_POINTER_REL     = 5,
	ANNIBALE_EXT_HID_OP_POINTER_SCROLL  = 6,
	ANNIBALE_EXT_HID_OP_GAMEPAD_STATE   = 7,
	ANNIBALE_EXT_HID_OP_GAMEPAD_IMU     = 8,
	ANNIBALE_EXT_HID_OP_GAMEPAD_TOUCH   = 9,
	ANNIBALE_EXT_HID_OP_STYLUS_SAMPLE   = 10,
	ANNIBALE_EXT_HID_OP_STYLUS_TAP      = 11,
};

/* Event flags (annibale_ext_hid_event.flags). */
#define ANNIBALE_EXT_HID_EV_SYNTHETIC         (1u << 0) /* Synthesized on attach/detach */
#define ANNIBALE_EXT_HID_EV_COALESCED         (1u << 1) /* Merged under ring pressure */
#define ANNIBALE_EXT_HID_EV_GYRO_SAMPLE       (1u << 2) /* GAMEPAD_IMU: 0=accel, 1=gyro */
#define ANNIBALE_EXT_HID_EV_POINTER_ABS       (1u << 3) /* POINTER: absolute coordinates */

/* Output command opcodes (userland -> kernel/USB/BT). */
enum annibale_ext_hid_output_op {
	ANNIBALE_EXT_HID_OUT_NONE           = 0,
	ANNIBALE_EXT_HID_OUT_KBD_LED        = 1, /* value = bitmask: bit0=Num, bit1=Caps, bit2=Scroll */
	ANNIBALE_EXT_HID_OUT_PAD_MOTOR      = 2, /* channel=0..3 or 255=all-stop, value=0..255, flags bit0=pulse */
	ANNIBALE_EXT_HID_OUT_PAD_PLAYER_LED = 3, /* value = player LED bitmask (0..0xf) */
	ANNIBALE_EXT_HID_OUT_PAD_RGB        = 4, /* value = 0x00RRGGBB */
	ANNIBALE_EXT_HID_OUT_PAD_MOTION_EN  = 5, /* value = 0 or 1 */
};

#define ANNIBALE_EXT_HID_OUT_FLAG_PULSE       (1u << 0)
#define ANNIBALE_EXT_HID_MOTOR_ALL_STOP       0xffu
#define ANNIBALE_EXT_HID_BATTERY_UNKNOWN      0xffu

/* ---- Fixed-size kernel/userland ABI structures --------------------------- */

struct annibale_ext_hid_device_desc {
	uint32_t abi_version;
	uint32_t caps;
	uint16_t vendor_id;
	uint16_t product_id;
	uint8_t  kind;                /* enum annibale_ext_hid_kind */
	uint8_t  transport;           /* enum annibale_ext_hid_transport */
	uint8_t  slot;                /* per-kind slot index (0..max-1) */
	uint8_t  present;             /* 1=attached/updated, 0=detached */
	uint8_t  button_count;        /* pointer buttons (1..8) */
	uint8_t  scroll_axes;         /* pointer scroll axes (0..2) */
	uint8_t  gamepad_profile;     /* enum annibale_ext_hid_gamepad_profile */
	uint8_t  battery_pct;         /* 0..100 or ANNIBALE_EXT_HID_BATTERY_UNKNOWN */
	uint32_t supported_modifiers; /* HIDKeyboardSupportedModifiers mask */
	char     unique_id[ANNIBALE_EXT_HID_UNIQUE_ID_MAX];
	char     product_name[ANNIBALE_EXT_HID_PRODUCT_NAME_MAX];
};

ANNIBALE_EXT_HID_STATIC_ASSERT(sizeof(struct annibale_ext_hid_device_desc) == 192u,
    "annibale_ext_hid_device_desc ABI size");

struct annibale_ext_hid_key_data {
	uint16_t usage_page;
	uint16_t usage;
	uint32_t down;
	uint32_t modifier_mask;
	uint32_t reserved[6];
};

struct annibale_ext_hid_pointer_data {
	uint32_t button_mask;
	uint32_t changed_mask;
	int32_t  dx_q16;
	int32_t  dy_q16;
	int32_t  scroll_x_q16;
	int32_t  scroll_y_q16;
	uint16_t abs_x;
	uint16_t abs_y;
	uint32_t reserved[2];
};

struct annibale_ext_hid_gamepad_data {
	uint32_t buttons_mask;      /* game bits + paddle bits (system keys split to OP_KEY) */
	uint32_t touch_mask;        /* bit0=c0, bit1=c1, bit2=click */
	int32_t  axes_q16[ANNIBALE_EXT_HID_MAX_GAMEPAD_AXES];
	int32_t  reserved;
};

struct annibale_ext_hid_imu_data {
	int32_t  xyz_q16[3];
	uint32_t sequence;
	uint32_t reserved[5];
};

struct annibale_ext_hid_pad_touch_data {
	uint32_t contact_mask;      /* bit0=contact0, bit1=contact1, bit2=pad click */
	int32_t  xy_q16[4];         /* c0.x, c0.y, c1.x, c1.y in [-1, 1] Q16.16 */
	uint32_t reserved[4];
};

struct annibale_ext_hid_stylus_data {
	int32_t  x_q16;
	int32_t  y_q16;
	int32_t  tip_pressure_q16;
	int32_t  barrel_pressure_q16;
	int32_t  tilt_x_q16;
	int32_t  tilt_y_q16;
	uint32_t event_mask;
	uint16_t button_mask;
	uint8_t  in_range;
	uint8_t  touching;
	uint8_t  eraser;
	uint8_t  reserved[3];
};

struct annibale_ext_hid_event {
	uint64_t timestamp_mach;
	uint64_t generation;
	uint16_t kind;              /* enum annibale_ext_hid_kind */
	uint16_t op;                /* enum annibale_ext_hid_event_op */
	uint16_t slot;
	uint16_t flags;
	uint32_t reserved;
	union {
		struct annibale_ext_hid_key_data       key;
		struct annibale_ext_hid_pointer_data   pointer;
		struct annibale_ext_hid_gamepad_data   gamepad;
		struct annibale_ext_hid_imu_data       imu;
		struct annibale_ext_hid_pad_touch_data pad_touch;
		struct annibale_ext_hid_stylus_data    stylus;
		uint32_t                               raw[9];
	} u;
};

ANNIBALE_EXT_HID_STATIC_ASSERT(sizeof(struct annibale_ext_hid_event) == 64u,
    "annibale_ext_hid_event ABI size");

struct annibale_ext_hid_output {
	uint64_t generation;
	uint16_t kind;              /* enum annibale_ext_hid_kind */
	uint16_t op;                /* enum annibale_ext_hid_output_op */
	uint16_t slot;
	uint16_t flags;
	uint32_t channel;           /* motor index or 0xff for all-stop */
	uint32_t value;             /* LED bitmask, motor level 0..255, RGB 0xRRGGBB, or bool */
	uint32_t reserved[2];
};

ANNIBALE_EXT_HID_STATIC_ASSERT(sizeof(struct annibale_ext_hid_output) == 32u,
    "annibale_ext_hid_output ABI size");

/* ---- Phase 1 character device (/dev/annibale-ext-hid) ioctl records ------ */

#define ANNIBALE_EXT_HID_DEVICE "/dev/annibale-ext-hid"

struct annibale_ext_hid_slot_query {
	uint8_t                             kind;
	uint8_t                             slot;
	uint16_t                            reserved0;
	uint32_t                            reserved1;
	uint64_t                            generation;
	uint32_t                            attached;
	uint32_t                            opened;
	struct annibale_ext_hid_device_desc desc;
};

ANNIBALE_EXT_HID_STATIC_ASSERT(sizeof(struct annibale_ext_hid_slot_query) == 216u,
    "annibale_ext_hid_slot_query ABI size");

struct annibale_ext_hid_mark_opened {
	uint64_t generation;
	uint8_t  kind;
	uint8_t  slot;
	uint16_t reserved0;
	uint32_t reserved1;
};

ANNIBALE_EXT_HID_STATIC_ASSERT(sizeof(struct annibale_ext_hid_mark_opened) == 16u,
    "annibale_ext_hid_mark_opened ABI size");

struct annibale_ext_hid_stats {
	uint64_t attached_mask;
	uint64_t events_in;
	uint64_t events_out;
	uint64_t coalesced;
	uint64_t dropped;
	uint64_t output_accepted;
	uint64_t output_rejected;
};

ANNIBALE_EXT_HID_STATIC_ASSERT(sizeof(struct annibale_ext_hid_stats) == 56u,
    "annibale_ext_hid_stats ABI size");

struct annibale_ext_hid_set_device_req {
	struct annibale_ext_hid_device_desc desc;
	uint64_t                            generation;
	uint64_t                            reserved;
};

ANNIBALE_EXT_HID_STATIC_ASSERT(sizeof(struct annibale_ext_hid_set_device_req) == 208u,
    "annibale_ext_hid_set_device_req ABI size");

#if defined(_IOR) && defined(_IOW) && defined(_IOWR)
#define ANNIBALE_EXT_HID_IOC_GET_SLOT     _IOWR('H', 1, struct annibale_ext_hid_slot_query)
#define ANNIBALE_EXT_HID_IOC_MARK_OPENED  _IOW('H',  2, struct annibale_ext_hid_mark_opened)
#define ANNIBALE_EXT_HID_IOC_SEND_OUTPUT  _IOW('H',  3, struct annibale_ext_hid_output)
#define ANNIBALE_EXT_HID_IOC_GET_STATS    _IOR('H',  4, struct annibale_ext_hid_stats)
#define ANNIBALE_EXT_HID_IOC_SET_DEVICE   _IOWR('H', 5, struct annibale_ext_hid_set_device_req)
#define ANNIBALE_EXT_HID_IOC_INJECT_EVENT _IOW('H',  6, struct annibale_ext_hid_event)
#endif

/* ---- Freestanding validation & classification helpers -------------------- */

static inline int32_t
annibale_ext_hid_sat_add_i32(int32_t a, int32_t b)
{
	int64_t sum = (int64_t)a + (int64_t)b;
	if (sum > (int64_t)INT32_MAX) {
		return INT32_MAX;
	}
	if (sum < (int64_t)INT32_MIN) {
		return INT32_MIN;
	}
	return (int32_t)sum;
}

static inline int32_t
annibale_ext_hid_clamp_q16(int32_t v, int32_t lo, int32_t hi)
{
	if (v < lo) {
		return lo;
	}
	if (v > hi) {
		return hi;
	}
	return v;
}

static inline uint8_t
annibale_ext_hid_max_slots_for_kind(uint8_t kind)
{
	switch (kind) {
	case ANNIBALE_EXT_HID_KIND_KEYBOARD:
		return (uint8_t)ANNIBALE_EXT_HID_MAX_KEYBOARDS;
	case ANNIBALE_EXT_HID_KIND_POINTER:
		return (uint8_t)ANNIBALE_EXT_HID_MAX_POINTERS;
	case ANNIBALE_EXT_HID_KIND_GAMEPAD:
		return (uint8_t)ANNIBALE_EXT_HID_MAX_GAMEPADS;
	case ANNIBALE_EXT_HID_KIND_STYLUS:
		return (uint8_t)ANNIBALE_EXT_HID_MAX_STYLUSES;
	default:
		return 0u;
	}
}

static inline int
annibale_ext_hid_flat_index(uint8_t kind, uint8_t slot)
{
	if (slot >= annibale_ext_hid_max_slots_for_kind(kind)) {
		return -1;
	}
	switch (kind) {
	case ANNIBALE_EXT_HID_KIND_KEYBOARD:
		return (int)slot;
	case ANNIBALE_EXT_HID_KIND_POINTER:
		return (int)(ANNIBALE_EXT_HID_MAX_KEYBOARDS + slot);
	case ANNIBALE_EXT_HID_KIND_GAMEPAD:
		return (int)(ANNIBALE_EXT_HID_MAX_KEYBOARDS + ANNIBALE_EXT_HID_MAX_POINTERS + slot);
	case ANNIBALE_EXT_HID_KIND_STYLUS:
		return (int)(ANNIBALE_EXT_HID_MAX_KEYBOARDS + ANNIBALE_EXT_HID_MAX_POINTERS +
		    ANNIBALE_EXT_HID_MAX_GAMEPADS + slot);
	default:
		return -1;
	}
}

static inline uint8_t
annibale_ext_hid_classify_gamepad(uint16_t vendor_id, uint16_t product_id)
{
	if (vendor_id == 0x054cu) {
		if (product_id == 0x0ce6u || product_id == 0x0df2u) {
			return (uint8_t)ANNIBALE_EXT_HID_PAD_PS5;
		}
		if (product_id == 0x05c4u || product_id == 0x09ccu || product_id == 0x0ba0u) {
			return (uint8_t)ANNIBALE_EXT_HID_PAD_PS4;
		}
	}
	if (vendor_id == 0x045eu) {
		return (uint8_t)ANNIBALE_EXT_HID_PAD_XBOX;
	}
	if (vendor_id == 0x057eu) {
		return (uint8_t)ANNIBALE_EXT_HID_PAD_SWITCH;
	}
	return (uint8_t)ANNIBALE_EXT_HID_PAD_MFI;
}

static inline const char *
annibale_ext_hid_transport_name(uint8_t transport)
{
	switch (transport) {
	case ANNIBALE_EXT_HID_TRANSPORT_USB:
		return "USB";
	case ANNIBALE_EXT_HID_TRANSPORT_BLUETOOTH:
		return "Bluetooth";
	case ANNIBALE_EXT_HID_TRANSPORT_VIRTUAL:
		return "Virtual";
	default:
		return "Unknown";
	}
}

static inline const char *
annibale_ext_hid_gamepad_category(uint8_t profile)
{
	switch (profile) {
	case ANNIBALE_EXT_HID_PAD_XBOX:
		return "xbox";
	case ANNIBALE_EXT_HID_PAD_PS4:
		return "ps4";
	case ANNIBALE_EXT_HID_PAD_PS5:
		return "ps5";
	case ANNIBALE_EXT_HID_PAD_SWITCH:
		return "switch";
	default:
		return "mfi";
	}
}

static inline uint8_t
annibale_ext_hid_encode_motor_intensity(uint8_t profile, uint8_t frequency_u8, uint8_t amplitude_u8)
{
	/*
	 * 23G90 GameControllerIO passes (intensity, 0) for Xbox/DualShock/DualSense
	 * eccentric/voice-coil motors and (sharpness, intensity) for Switch linear
	 * actuators, where amplitude == 0 means stop even with nonzero sharpness.
	 */
	return profile == ANNIBALE_EXT_HID_PAD_SWITCH ? amplitude_u8 : frequency_u8;
}

static inline bool
annibale_ext_hid_desc_valid(const struct annibale_ext_hid_device_desc *d)
{
	if (d == NULL || d->abi_version != ANNIBALE_EXT_HID_ABI_VERSION) {
		return false;
	}
	if (annibale_ext_hid_flat_index(d->kind, d->slot) < 0) {
		return false;
	}
	if (d->present > 1u) {
		return false;
	}
	if (!d->present) {
		return true;
	}
	if (d->transport < ANNIBALE_EXT_HID_TRANSPORT_USB ||
	    d->transport > ANNIBALE_EXT_HID_TRANSPORT_VIRTUAL) {
		return false;
	}
	if (d->battery_pct > 100u && d->battery_pct != ANNIBALE_EXT_HID_BATTERY_UNKNOWN) {
		return false;
	}
	if (d->kind == ANNIBALE_EXT_HID_KIND_POINTER) {
		if (d->button_count == 0u || d->button_count > ANNIBALE_EXT_HID_MAX_POINTER_BUTTONS ||
		    d->scroll_axes > 2u) {
			return false;
		}
	}
	if (d->kind == ANNIBALE_EXT_HID_KIND_GAMEPAD &&
	    d->gamepad_profile > ANNIBALE_EXT_HID_PAD_SWITCH) {
		return false;
	}
	if (d->unique_id[ANNIBALE_EXT_HID_UNIQUE_ID_MAX - 1u] != '\0' ||
	    d->product_name[ANNIBALE_EXT_HID_PRODUCT_NAME_MAX - 1u] != '\0') {
		return false;
	}
	return true;
}

#ifdef KERNEL
typedef void (*annibale_ext_hid_output_fn_t)(void *ctx,
    const struct annibale_ext_hid_output *cmd);

void     annibale_ext_hid_dev_register_output_cb(uint8_t transport,
             annibale_ext_hid_output_fn_t cb, void *ctx);
uint64_t annibale_ext_hid_dev_set_device(const struct annibale_ext_hid_device_desc *desc);
uint32_t annibale_ext_hid_dev_detach_transport(uint8_t transport);
bool     annibale_ext_hid_dev_submit_key(uint8_t slot, uint16_t page, uint16_t usage, bool down);
bool     annibale_ext_hid_dev_submit_pointer(uint8_t slot, uint32_t buttons,
             int32_t dx_q16, int32_t dy_q16, int32_t scroll_x_q16, int32_t scroll_y_q16);
bool     annibale_ext_hid_dev_submit_gamepad(uint8_t slot, uint32_t buttons_mask,
             const int32_t axes_q16[ANNIBALE_EXT_HID_MAX_GAMEPAD_AXES]);
bool     annibale_ext_hid_dev_submit_gamepad_imu(uint8_t slot, bool is_gyro,
             const int32_t xyz_q16[3], uint32_t seq);
bool     annibale_ext_hid_dev_submit_stylus(uint8_t slot,
             const struct annibale_ext_hid_stylus_data *sample);
#endif

#ifdef __cplusplus
}
#endif

#endif /* ANNIBALE_EXT_HID_H */
