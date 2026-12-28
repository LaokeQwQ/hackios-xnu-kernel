/*
 * S8 real-hardware takeover contract: /chosen/annibale-usb-handoff DeviceTree record
 * validator, D0/R1/D1 stage policy, s8-usb-stop-report.py-compatible JSON formatter,
 * and pre-deadline quiesce timer math.
 *
 * Shared C11/C++17 header (zero globals, zero __mod_init_func entries).
 * Layout matches xnuloader/loader_01_base_log_dt.inc:33-54 byte-for-byte.
 */
#ifndef _ANNIBALE_USB_TAKEOVER_H_
#define _ANNIBALE_USB_TAKEOVER_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "AnnibaleUsbDwc3Hw.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Exact mirror of xnuloader/loader_01_base_log_dt.inc:33-54. */
#define ANNIBALE_USB_HANDOFF_NONE              0U
#define ANNIBALE_USB_HANDOFF_STOP_TEST         1U
#define ANNIBALE_USB_HANDOFF_DEVICE_HS         2U
#define ANNIBALE_USB_HANDOFF_DT_MAGIC          0x31484253554e4e41ULL /* "ANNUSBH1" */
#define ANNIBALE_USB_HANDOFF_DT_VERSION        1U
#define ANNIBALE_USB_HANDOFF_FLAG_FASTBOOT     (1U << 0)
#define ANNIBALE_USB_HANDOFF_FLAG_WDT_ARMED    (1U << 1)
#define ANNIBALE_USB_HANDOFF_FLAG_UFS_BLOCK    (1U << 2)
#define ANNIBALE_USB_HANDOFF_FLAG_PERSISTENT   (1U << 3)
#define ANNIBALE_USB_HANDOFF_FLAG_FW_CONNECTED (1U << 4)
#define ANNIBALE_USB_HANDOFF_FLAG_DEV_BUILD    (1U << 5)
#define ANNIBALE_USB_HANDOFF_REQ_FLAGS         (ANNIBALE_USB_HANDOFF_FLAG_FASTBOOT | \
                                                ANNIBALE_USB_HANDOFF_FLAG_WDT_ARMED | \
                                                ANNIBALE_USB_HANDOFF_FLAG_UFS_BLOCK)
#define ANNIBALE_USB_HANDOFF_PERSIST_FLAGS     (ANNIBALE_USB_HANDOFF_FLAG_WDT_ARMED | \
                                                ANNIBALE_USB_HANDOFF_FLAG_UFS_BLOCK | \
                                                ANNIBALE_USB_HANDOFF_FLAG_PERSISTENT)
#define ANNIBALE_USB_HANDOFF_MIN_MARGIN_S      6ULL  /* minimum ticks left to start D1 */
#define ANNIBALE_USB_HANDOFF_QUIESCE_LEAD_S    5ULL  /* quiesce 5 s before loader hard reset */

struct annibale_usb_handoff_dt {
	uint64_t magic;
	uint32_t version;
	uint32_t size;
	uint32_t mode;
	uint32_t flags;
	uint64_t instance;
	uint64_t deadline_ticks;
	uint64_t cntfrq;
};

#ifdef __cplusplus
static_assert(sizeof(struct annibale_usb_handoff_dt) == 48, "annibale_usb_handoff_dt must be 48 bytes");
#else
_Static_assert(sizeof(struct annibale_usb_handoff_dt) == 48, "annibale_usb_handoff_dt must be 48 bytes");
#endif

enum annibale_usb_handoff_err {
	USB_HO_OK              = 0,
	USB_HO_ABSENT          = 1,
	USB_HO_ERR_SIZE        = 2,
	USB_HO_ERR_MAGIC       = 3,
	USB_HO_ERR_VERSION     = 4,
	USB_HO_ERR_MODE        = 5,
	USB_HO_ERR_FLAGS       = 6,
	USB_HO_ERR_INSTANCE    = 7,
	USB_HO_ERR_CLOCK       = 8,
	USB_HO_ERR_EXPIRED     = 9,
};

enum annibale_usb_stage {
	USB_STAGE_OFF          = 0, /* annibale_usb=0 and no handoff -> Fastboot untouched */
	USB_STAGE_D0_SURVEY    = 1, /* annibale_usb=1, no handoff -> classes + read-only D0 survey */
	USB_STAGE_R1_STOP_TEST = 2, /* handoff=stop-test -> halt DWC3 + SMMU + JSON report, no XDCI */
	USB_STAGE_D1_DEVICE_HS = 3, /* handoff=device-hs + annibale_usb=1 -> full XDCI takeover */
	USB_STAGE_REJECTED     = 4, /* malformed/expired handoff or device-hs without annibale_usb=1 */
};

static inline bool
annibale_usb_handoff_is_persistent(const struct annibale_usb_handoff_dt *dt)
{
	return dt != NULL && (dt->flags & ANNIBALE_USB_HANDOFF_FLAG_PERSISTENT) != 0U;
}

/*
 * Validate /chosen/annibale-usb-handoff from xnuloader before touching DWC3 or SMMU.
 * Fails closed on any truncated property, wrong magic/version/mode, missing safety flags,
 * zero instance/frequency, or already-expired deadline. Stage D3 persistent opt-in records
 * carry ANNIBALE_USB_HANDOFF_FLAG_PERSISTENT, mode=DEVICE_HS, and deadline_ticks=0.
 */
static inline int
annibale_usb_validate_handoff_dt(const void *prop, size_t prop_len, uint64_t now_tick,
    struct annibale_usb_handoff_dt *out)
{
	if (prop == NULL || prop_len == 0U) {
		return USB_HO_ABSENT;
	}
	if (prop_len != sizeof(struct annibale_usb_handoff_dt)) {
		return USB_HO_ERR_SIZE;
	}
	struct annibale_usb_handoff_dt dt;
	memcpy(&dt, prop, sizeof(dt));
	if (dt.magic != ANNIBALE_USB_HANDOFF_DT_MAGIC) {
		return USB_HO_ERR_MAGIC;
	}
	if (dt.version != ANNIBALE_USB_HANDOFF_DT_VERSION || dt.size != sizeof(dt)) {
		return USB_HO_ERR_VERSION;
	}
	if (dt.mode != ANNIBALE_USB_HANDOFF_STOP_TEST && dt.mode != ANNIBALE_USB_HANDOFF_DEVICE_HS) {
		return USB_HO_ERR_MODE;
	}
	bool persistent = (dt.flags & ANNIBALE_USB_HANDOFF_FLAG_PERSISTENT) != 0U;
	if (persistent) {
		if (dt.mode != ANNIBALE_USB_HANDOFF_DEVICE_HS) {
			return USB_HO_ERR_MODE;
		}
		if ((dt.flags & ANNIBALE_USB_HANDOFF_PERSIST_FLAGS) != ANNIBALE_USB_HANDOFF_PERSIST_FLAGS) {
			return USB_HO_ERR_FLAGS;
		}
		if (dt.instance == 0ULL) {
			return USB_HO_ERR_INSTANCE;
		}
		if (dt.cntfrq == 0ULL || dt.deadline_ticks != 0ULL) {
			return USB_HO_ERR_CLOCK;
		}
		if (out != NULL) {
			*out = dt;
		}
		return USB_HO_OK;
	}
	if ((dt.flags & ANNIBALE_USB_HANDOFF_REQ_FLAGS) != ANNIBALE_USB_HANDOFF_REQ_FLAGS) {
		return USB_HO_ERR_FLAGS;
	}
	if (dt.instance == 0ULL) {
		return USB_HO_ERR_INSTANCE;
	}
	if (dt.cntfrq == 0ULL || dt.deadline_ticks == 0ULL) {
		return USB_HO_ERR_CLOCK;
	}
	if (now_tick >= dt.deadline_ticks) {
		return USB_HO_ERR_EXPIRED;
	}
	uint64_t rem = dt.deadline_ticks - now_tick;
	if (dt.mode == ANNIBALE_USB_HANDOFF_DEVICE_HS &&
	    rem / dt.cntfrq < ANNIBALE_USB_HANDOFF_MIN_MARGIN_S) {
		return USB_HO_ERR_EXPIRED;
	}
	if (out != NULL) {
		*out = dt;
	}
	return USB_HO_OK;
}

/*
 * Decide S8 execution stage from boot-arg, platform identity, and validated handoff DT.
 * Everyday boots (annibale_usb=0, no handoff) always resolve to USB_STAGE_OFF.
 * Non-annibale platforms (e.g. QEMU K2) with annibale_usb=1 stay in D0 (class-reg only)
 * and reject any handoff record.
 */
static inline enum annibale_usb_stage
annibale_usb_stage_decide(bool annibale_usb_arg, bool is_annibale,
    int handoff_err, const struct annibale_usb_handoff_dt *dt)
{
	if (handoff_err == USB_HO_ABSENT) {
		return annibale_usb_arg ? USB_STAGE_D0_SURVEY : USB_STAGE_OFF;
	}
	if (handoff_err != USB_HO_OK || dt == NULL || !is_annibale) {
		return USB_STAGE_REJECTED;
	}
	if (dt->mode == ANNIBALE_USB_HANDOFF_STOP_TEST) {
		return USB_STAGE_R1_STOP_TEST;
	}
	if (dt->mode == ANNIBALE_USB_HANDOFF_DEVICE_HS) {
		return annibale_usb_arg ? USB_STAGE_D1_DEVICE_HS : USB_STAGE_REJECTED;
	}
	return USB_STAGE_REJECTED;
}

/*
 * Compute nanoseconds until pre-deadline quiesce (5 s before xnuloader's hard reset).
 * Returns 0 if already inside the quiesce window (caller should quiesce immediately).
 */
static inline uint64_t
annibale_usb_quiesce_delay_ns(const struct annibale_usb_handoff_dt *dt, uint64_t now_tick)
{
	if (dt == NULL || dt->cntfrq == 0ULL || now_tick >= dt->deadline_ticks) {
		return 0ULL;
	}
	uint64_t lead_ticks = ANNIBALE_USB_HANDOFF_QUIESCE_LEAD_S * dt->cntfrq;
	uint64_t rem = dt->deadline_ticks - now_tick;
	if (rem <= lead_ticks) {
		return 0ULL;
	}
	uint64_t wait_ticks = rem - lead_ticks;
	uint64_t secs = wait_ticks / dt->cntfrq;
	uint64_t frac = wait_ticks % dt->cntfrq;
	return secs * 1000000000ULL + (frac * 1000000000ULL) / dt->cntfrq;
}

/* ------------------------------------------------------------------------ */
/* s8-usb-stop-report.py-compatible freestanding JSON formatter (R1 §5.4)   */
/* ------------------------------------------------------------------------ */

static inline void
annibale_usb_json_append_str(char *buf, size_t cap, size_t *pos, const char *s)
{
	while (*s != '\0' && *pos + 1U < cap) {
		buf[(*pos)++] = *s++;
	}
	if (cap > 0U) {
		buf[*pos] = '\0';
	}
}

static inline void
annibale_usb_json_append_u64(char *buf, size_t cap, size_t *pos, uint64_t val)
{
	char rev[24];
	size_t n = 0U;

	do {
		rev[n++] = (char)('0' + (val % 10ULL));
		val /= 10ULL;
	} while (val != 0ULL && n < sizeof(rev));
	while (n > 0U && *pos + 1U < cap) {
		buf[(*pos)++] = rev[--n];
	}
	if (cap > 0U) {
		buf[*pos] = '\0';
	}
}

static inline void
annibale_usb_json_append_hex(char *buf, size_t cap, size_t *pos, uint64_t val)
{
	static const char hex[] = "0123456789abcdef";
	char rev[16];
	size_t n = 0U;

	annibale_usb_json_append_str(buf, cap, pos, "\"0x");
	do {
		rev[n++] = hex[val & 0xfULL];
		val >>= 4;
	} while (val != 0ULL && n < sizeof(rev));
	while (n > 0U && *pos + 1U < cap) {
		buf[(*pos)++] = rev[--n];
	}
	annibale_usb_json_append_str(buf, cap, pos, "\"");
}

static inline void
annibale_usb_json_append_sample(char *buf, size_t cap, size_t *pos,
    const struct annibale_dwc3_raw *s)
{
	annibale_usb_json_append_str(buf, cap, pos, "{\"tick\":");
	annibale_usb_json_append_u64(buf, cap, pos, s->tick);
	annibale_usb_json_append_str(buf, cap, pos, ",\"gsnpsid\":");
	annibale_usb_json_append_hex(buf, cap, pos, s->gsnpsid);
	annibale_usb_json_append_str(buf, cap, pos, ",\"dctl\":");
	annibale_usb_json_append_hex(buf, cap, pos, s->dctl);
	annibale_usb_json_append_str(buf, cap, pos, ",\"dsts\":");
	annibale_usb_json_append_hex(buf, cap, pos, s->dsts);
	annibale_usb_json_append_str(buf, cap, pos, ",\"gevntadrlo0\":");
	annibale_usb_json_append_hex(buf, cap, pos, s->rings[0].adr_lo);
	annibale_usb_json_append_str(buf, cap, pos, ",\"gevntadrhi0\":");
	annibale_usb_json_append_hex(buf, cap, pos, s->rings[0].adr_hi);
	annibale_usb_json_append_str(buf, cap, pos, ",\"gevntsiz0\":");
	annibale_usb_json_append_hex(buf, cap, pos, s->rings[0].siz);
	annibale_usb_json_append_str(buf, cap, pos, ",\"gevntcount0\":");
	annibale_usb_json_append_hex(buf, cap, pos, s->rings[0].count);
	annibale_usb_json_append_str(buf, cap, pos, "}");
}

/*
 * Format an R1 stop-test report matching tools/s8-usb-stop-report.py's strict schema
 * (board, stop_status as 64-bit unsigned hex string, before, after[2] with exact 8-key samples).
 * Returns false if cap was too small to fit the complete JSON object.
 */
static inline bool
annibale_usb_format_stop_report(uint64_t stop_status,
    const struct annibale_dwc3_raw *before,
    const struct annibale_dwc3_raw *after0,
    const struct annibale_dwc3_raw *after1,
    char *buf, size_t cap)
{
	if (before == NULL || after0 == NULL || after1 == NULL ||
	    buf == NULL || cap < 64U) {
		return false;
	}
	size_t pos = 0U;
	buf[0] = '\0';
	annibale_usb_json_append_str(buf, cap, &pos, "{\"board\":\"annibale\",\"stop_status\":");
	annibale_usb_json_append_hex(buf, cap, &pos, stop_status);
	annibale_usb_json_append_str(buf, cap, &pos, ",\"before\":");
	annibale_usb_json_append_sample(buf, cap, &pos, before);
	annibale_usb_json_append_str(buf, cap, &pos, ",\"after\":[");
	annibale_usb_json_append_sample(buf, cap, &pos, after0);
	annibale_usb_json_append_str(buf, cap, &pos, ",");
	annibale_usb_json_append_sample(buf, cap, &pos, after1);
	annibale_usb_json_append_str(buf, cap, &pos, "]}");
	return pos + 1U < cap && pos >= 2U && buf[pos - 1U] == '}' && buf[pos - 2U] == ']';
}

#ifdef __cplusplus
}
#endif

#endif /* _ANNIBALE_USB_TAKEOVER_H_ */
