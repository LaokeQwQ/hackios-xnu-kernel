/*
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * Synopsys DWC3 two-phase self-healing recovery (RUN_STOP=0 120 ms quiet hold + CSFTRST),
 * Wave-74b DEVCTRLHLT / GEVNTCOUNT drain deadlock fix, USB2/PIPE3 PHY wake, DCTL.ULSTCHNGREQ
 * mask, and 4s enumeration stall watchdog for REDMI K90 (annibale, SM8750).
 *
 * Ported from ref-nx789j usbcdc/usb/Dwc3.c and usbcdc/kernel/QcomXnuUsbDebug.c.
 */
#ifndef _ANNIBALE_DWC3_RECOVER_H_
#define _ANNIBALE_DWC3_RECOVER_H_

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

/* Synopsys DWC3 global & device register offsets */
#define ANNIBALE_DWC3_GUSB2PHYCFG(n)     (0xc200u + 4u * (n))
#define ANNIBALE_DWC3_GUSB3PIPECTL(n)   (0xc2c0u + 4u * (n))
#define ANNIBALE_DWC3_GEVNTSIZ(n)       (0xc408u + 0x10u * (n))
#define ANNIBALE_DWC3_GEVNTCOUNT(n)     (0xc40cu + 0x10u * (n))
#define ANNIBALE_DWC3_DCTL              0xc704u
#define ANNIBALE_DWC3_DEVTEN            0xc708u
#define ANNIBALE_DWC3_DSTS              0xc70cu
#define ANNIBALE_DWC3_DALEPENA          0xc720u

/* Bitmasks */
#define ANNIBALE_DWC3_GUSB2_SUSPHY      (1u << 6)
#define ANNIBALE_DWC3_GUSB2_ENBLSLPM    (1u << 8)
#define ANNIBALE_DWC3_GUSB3_SUSPHY      (1u << 17)
#define ANNIBALE_DWC3_GEVNTSIZ_INTMASK  (1u << 31)
#define ANNIBALE_DWC3_GEVNTCOUNT_MASK   0xfffcu

#define ANNIBALE_DWC3_DCTL_RUN_STOP     (1u << 31)
#define ANNIBALE_DWC3_DCTL_CSFTRST      (1u << 30)
#define ANNIBALE_DWC3_DCTL_ULST_MASK    (0xfu << 5)
#define ANNIBALE_DWC3_DSTS_DEVCTRLHLT   (1u << 22)

/* Timings */
#define ANNIBALE_DWC3_QUIET_HOLD_US     120000ULL       /* 120 ms D+ low hold between phases */
#define ANNIBALE_DWC3_ENUM_STALL_US     4000000ULL      /* 4 s enumeration stall watchdog */

enum annibale_dwc3_recover_phase {
	ANNIBALE_DWC3_IDLE = 0,
	ANNIBALE_DWC3_QUIET_HOLD = 1,
	ANNIBALE_DWC3_RESETTING = 2,
};

enum annibale_dwc3_recover_reason {
	ANNIBALE_DWC3_REASON_IOFAIL = 1,
	ANNIBALE_DWC3_REASON_STALL = 2,
	ANNIBALE_DWC3_REASON_MANUAL = 3,
};

struct annibale_dwc3_mmio {
	void *ctx;
	uint32_t (*rd32)(void *ctx, uint32_t reg);
	void (*wr32)(void *ctx, uint32_t reg, uint32_t val);
	void (*delay_us)(void *ctx, uint32_t us);
};

struct annibale_dwc3_recover_state {
	enum annibale_dwc3_recover_phase phase;
	uint64_t hold_until_us;
	uint64_t enum_start_us;
	bool     cable_online;
	bool     configured;
	uint32_t recoveries;
	uint32_t recover_ok;
	uint32_t recover_err;
	uint32_t iofail_recoveries;
	uint32_t stall_recoveries;
	uint32_t manual_recoveries;
	uint32_t halt_timeouts;
	uint32_t csftrst_timeouts;
	uint32_t events_drained;
	uint32_t stall_watchdogs;
};

static inline void
annibale_dwc3_recover_init(struct annibale_dwc3_recover_state *st)
{
	if (st != NULL) {
		memset(st, 0, sizeof(*st));
	}
}

/* Never replay stale DCTL.ULSTCHNGREQ bits [8:5] during RUN_STOP/CSFTRST updates. */
static inline void
annibale_dwc3_dctl_write_safe(const struct annibale_dwc3_mmio *io, uint32_t val)
{
	io->wr32(io->ctx, ANNIBALE_DWC3_DCTL, val & ~ANNIBALE_DWC3_DCTL_ULST_MASK);
}

/* Acknowledge all buffered events so DWC3 hardware can assert DSTS.DEVCTRLHLT. */
static inline uint32_t
annibale_dwc3_drain_events(const struct annibale_dwc3_mmio *io, unsigned interrupts)
{
	uint32_t total = 0u;

	if (interrupts == 0u || interrupts > 32u) {
		interrupts = 1u;
	}
	for (unsigned i = 0u; i < interrupts; i++) {
		uint32_t raw = io->rd32(io->ctx, ANNIBALE_DWC3_GEVNTCOUNT(i));
		if (raw == UINT32_MAX) {
			return total;
		}
		uint32_t cnt = raw & ANNIBALE_DWC3_GEVNTCOUNT_MASK;
		if (cnt != 0u) {
			io->wr32(io->ctx, ANNIBALE_DWC3_GEVNTCOUNT(i), cnt);
			total += cnt;
		}
	}
	return total;
}

/* Wave-74b: wake USB2 + PIPE3 PHYs, mask GEVNTSIZ, clear RUN_STOP safely, and drain GEVNTCOUNT
 * on every poll iteration until DSTS.DEVCTRLHLT asserts. Returns 0 on success, -3 on timeout. */
static inline int
annibale_dwc3_halt_drain(const struct annibale_dwc3_mmio *io,
    struct annibale_dwc3_recover_state *st, unsigned interrupts, unsigned max_ms)
{
	if (io == NULL || io->rd32 == NULL || io->wr32 == NULL) {
		return -1;
	}
	if (interrupts == 0u || interrupts > 32u) {
		interrupts = 1u;
	}
	uint32_t g2 = io->rd32(io->ctx, ANNIBALE_DWC3_GUSB2PHYCFG(0));
	io->wr32(io->ctx, ANNIBALE_DWC3_GUSB2PHYCFG(0),
	    g2 & ~(ANNIBALE_DWC3_GUSB2_SUSPHY | ANNIBALE_DWC3_GUSB2_ENBLSLPM));
	uint32_t g3 = io->rd32(io->ctx, ANNIBALE_DWC3_GUSB3PIPECTL(0));
	io->wr32(io->ctx, ANNIBALE_DWC3_GUSB3PIPECTL(0), g3 & ~ANNIBALE_DWC3_GUSB3_SUSPHY);

	io->wr32(io->ctx, ANNIBALE_DWC3_DEVTEN, 0u);
	io->wr32(io->ctx, ANNIBALE_DWC3_DALEPENA, 0u);
	for (unsigned i = 0u; i < interrupts; i++) {
		uint32_t siz = io->rd32(io->ctx, ANNIBALE_DWC3_GEVNTSIZ(i));
		if (siz != UINT32_MAX) {
			io->wr32(io->ctx, ANNIBALE_DWC3_GEVNTSIZ(i), siz | ANNIBALE_DWC3_GEVNTSIZ_INTMASK);
		}
	}

	uint32_t drained = annibale_dwc3_drain_events(io, interrupts);
	if (st != NULL) {
		st->events_drained += drained;
	}
	annibale_dwc3_dctl_write_safe(io,
	    io->rd32(io->ctx, ANNIBALE_DWC3_DCTL) & ~ANNIBALE_DWC3_DCTL_RUN_STOP);

	unsigned polls = max_ms * 10u;
	if (polls == 0u) {
		polls = 100u;
	}
	for (unsigned i = 0u; i < polls; i++) {
		drained = annibale_dwc3_drain_events(io, interrupts);
		if (st != NULL) {
			st->events_drained += drained;
		}
		if ((io->rd32(io->ctx, ANNIBALE_DWC3_DSTS) & ANNIBALE_DWC3_DSTS_DEVCTRLHLT) ==
		    ANNIBALE_DWC3_DSTS_DEVCTRLHLT) {
			drained = annibale_dwc3_drain_events(io, interrupts);
			if (st != NULL) {
				st->events_drained += drained;
			}
			return 0;
		}
		if (io->delay_us != NULL) {
			io->delay_us(io->ctx, 100u);
		}
	}
	if (st != NULL) {
		st->halt_timeouts++;
	}
	return -3;
}

static inline bool
annibale_dwc3_recover_begin(const struct annibale_dwc3_mmio *io,
    struct annibale_dwc3_recover_state *st, uint32_t reason, uint64_t now_us)
{
	if (st == NULL || st->phase != ANNIBALE_DWC3_IDLE) {
		return false;
	}
	st->phase = ANNIBALE_DWC3_QUIET_HOLD;
	st->hold_until_us = now_us + ANNIBALE_DWC3_QUIET_HOLD_US;
	st->configured = false;
	st->recoveries++;
	if (reason == ANNIBALE_DWC3_REASON_IOFAIL) {
		st->iofail_recoveries++;
	} else if (reason == ANNIBALE_DWC3_REASON_STALL) {
		st->stall_recoveries++;
	} else {
		st->manual_recoveries++;
	}
	if (io != NULL) {
		(void)annibale_dwc3_halt_drain(io, st, 1u, 50u);
	}
	return true;
}

static inline bool
annibale_dwc3_recover_finish(const struct annibale_dwc3_mmio *io,
    struct annibale_dwc3_recover_state *st, uint64_t now_us)
{
	if (st == NULL || st->phase != ANNIBALE_DWC3_QUIET_HOLD || now_us < st->hold_until_us) {
		return false;
	}
	st->phase = ANNIBALE_DWC3_RESETTING;
	if (io != NULL && io->rd32 != NULL && io->wr32 != NULL) {
		uint32_t g2 = io->rd32(io->ctx, ANNIBALE_DWC3_GUSB2PHYCFG(0));
		io->wr32(io->ctx, ANNIBALE_DWC3_GUSB2PHYCFG(0),
		    g2 & ~(ANNIBALE_DWC3_GUSB2_SUSPHY | ANNIBALE_DWC3_GUSB2_ENBLSLPM));
		annibale_dwc3_dctl_write_safe(io,
		    (io->rd32(io->ctx, ANNIBALE_DWC3_DCTL) & ~ANNIBALE_DWC3_DCTL_RUN_STOP) |
		    ANNIBALE_DWC3_DCTL_CSFTRST);
		bool reset_done = false;
		for (unsigned i = 0u; i < 200u; i++) {
			if ((io->rd32(io->ctx, ANNIBALE_DWC3_DCTL) & ANNIBALE_DWC3_DCTL_CSFTRST) == 0u) {
				reset_done = true;
				break;
			}
			if (io->delay_us != NULL) {
				io->delay_us(io->ctx, 100u);
			}
		}
		if (!reset_done) {
			st->csftrst_timeouts++;
			st->recover_err++;
			st->phase = ANNIBALE_DWC3_IDLE;
			return false;
		}
	}
	st->recover_ok++;
	st->phase = ANNIBALE_DWC3_IDLE;
	st->enum_start_us = now_us;
	return true;
}

static inline bool
annibale_dwc3_enum_watchdog_due(struct annibale_dwc3_recover_state *st,
    bool cable_online, bool configured, uint64_t now_us)
{
	if (st == NULL) {
		return false;
	}
	st->cable_online = cable_online;
	st->configured = configured;
	if (!cable_online || configured || st->phase != ANNIBALE_DWC3_IDLE) {
		st->enum_start_us = cable_online && !configured ? st->enum_start_us : 0ULL;
		return false;
	}
	if (st->enum_start_us == 0ULL) {
		st->enum_start_us = now_us;
		return false;
	}
	if (now_us >= st->enum_start_us &&
	    (now_us - st->enum_start_us) >= ANNIBALE_DWC3_ENUM_STALL_US) {
		st->stall_watchdogs++;
		return true;
	}
	return false;
}

extern struct annibale_dwc3_recover_state g_annibale_dwc3_recover;

#ifdef KERNEL
#include <libkern/libkern.h>
#include <sys/errno.h>
#include <sys/sysctl.h>

extern void annibale_dwc3_request_recover(uint32_t reason);
extern bool annibale_dwc3_consume_recover_req(void);

#define ANNIBALE_DWC3_SYSCTLS_DEFINE() \
	struct annibale_dwc3_recover_state g_annibale_dwc3_recover; \
	static volatile uint32_t g_annibale_usb_recover_req; \
	void annibale_dwc3_request_recover(uint32_t reason) { \
		(void)reason; \
		__atomic_store_n(&g_annibale_usb_recover_req, 1u, __ATOMIC_RELEASE); \
	} \
	bool annibale_dwc3_consume_recover_req(void) { \
		return __atomic_exchange_n(&g_annibale_usb_recover_req, 0u, __ATOMIC_ACQ_REL) != 0u; \
	} \
	SYSCTL_DECL(_kern_annibale); \
	static int sysctl_annibale_usb_recover(__unused struct sysctl_oid *oidp, \
	    __unused void *arg1, __unused int arg2, struct sysctl_req *req) { \
		int val = (int)__atomic_load_n(&g_annibale_usb_recover_req, __ATOMIC_ACQUIRE); \
		int error = sysctl_handle_int(oidp, &val, 0, req); \
		if (error == 0 && req->newptr != USER_ADDR_NULL && val != 0) { \
			annibale_dwc3_request_recover(ANNIBALE_DWC3_REASON_MANUAL); \
		} \
		return error; \
	} \
	SYSCTL_PROC(_kern_annibale, OID_AUTO, usb_recover, \
	    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, 0, 0, \
	    sysctl_annibale_usb_recover, "I", "Trigger DWC3 two-phase USB self-heal"); \
	static int sysctl_annibale_usb_stats(__unused struct sysctl_oid *oidp, \
	    __unused void *arg1, __unused int arg2, struct sysctl_req *req) { \
		char buf[256]; \
		int len = snprintf(buf, sizeof(buf), \
		    "phase=%u online=%u cfg=%u rec=%u ok=%u err=%u iofail=%u stall=%u manual=%u " \
		    "halt_to=%u rst_to=%u ev_drained=%u wd=%u", \
		    (unsigned)g_annibale_dwc3_recover.phase, \
		    g_annibale_dwc3_recover.cable_online ? 1u : 0u, \
		    g_annibale_dwc3_recover.configured ? 1u : 0u, \
		    g_annibale_dwc3_recover.recoveries, g_annibale_dwc3_recover.recover_ok, \
		    g_annibale_dwc3_recover.recover_err, g_annibale_dwc3_recover.iofail_recoveries, \
		    g_annibale_dwc3_recover.stall_recoveries, g_annibale_dwc3_recover.manual_recoveries, \
		    g_annibale_dwc3_recover.halt_timeouts, g_annibale_dwc3_recover.csftrst_timeouts, \
		    g_annibale_dwc3_recover.events_drained, g_annibale_dwc3_recover.stall_watchdogs); \
		if (len < 0) return EINVAL; \
		if ((size_t)len >= sizeof(buf)) len = (int)sizeof(buf) - 1; \
		return SYSCTL_OUT(req, buf, (size_t)len + 1u); \
	} \
	SYSCTL_PROC(_kern_annibale, OID_AUTO, usb_stats, \
	    CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, 0, 0, \
	    sysctl_annibale_usb_stats, "A", "DWC3 USB recovery and deadlock-drain telemetry")
#endif /* KERNEL */

#endif /* _ANNIBALE_DWC3_RECOVER_H_ */
