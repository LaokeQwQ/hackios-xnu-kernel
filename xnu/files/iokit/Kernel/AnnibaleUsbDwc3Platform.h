/*
 * S8 Stage R1/D1 single-owner state machine, kernel DWC3 halt sequence, and
 * AppleUSBXDCI 15-override platform glue on top of AnnibaleUsbDwc3Hw.h and
 * AnnibaleUsbXdciVtable.h.
 *
 * Shared C11/C++17 header (zero Wave 2 dependencies, zero file-scope C++ ctors).
 * Every AppleUSBXDCI platform method conforms strictly to docs/plan/2026-12-20-native-usb-design.md
 * §4.2, §5.3, §5.4, §6.2, §6.4 and docs/analysis/2026-12-01-rca-s8-native-usb.md §5.
 */
#ifndef _ANNIBALE_USB_DWC3_PLATFORM_H_
#define _ANNIBALE_USB_DWC3_PLATFORM_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "AnnibaleUsbDwc3Hw.h"
#include "AnnibaleUsbXdciVtable.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ANNIBALE_IORETURN_SUCCESS        0
#define ANNIBALE_IORETURN_ERROR          (-536870212)   /* 0xe00002bc kIOReturnError */
#define ANNIBALE_IORETURN_NOT_READY      (-536870184)   /* 0xe00002d8 kIOReturnNotReady */
#define ANNIBALE_IORETURN_OFFLINE        (-536870183)   /* 0xe00002d9 kIOReturnOffline */
#define ANNIBALE_IORETURN_TIMEOUT        (-536870186)   /* 0xe00002d6 kIOReturnTimeout */
#define ANNIBALE_IORETURN_UNSUPPORTED    (-536870201)   /* 0xe00002c7 kIOReturnUnsupported */

/* Design doc §5.3 single-owner state machine. */
enum annibale_usb_owner_state {
	USB_OWN_FW_ACTIVE      = 0,
	USB_OWN_DRAIN          = 1,
	USB_OWN_RELEASED       = 2,
	USB_OWN_STOPPING       = 3,
	USB_OWN_HALTED         = 4,
	USB_OWN_DEVICE_IDLE    = 5,
	USB_OWN_ON_BUS         = 6,
	USB_OWN_QUIESCE        = 7,
	USB_OWN_RESET_REQUIRED = 8,
};

struct annibale_xdci_plat_ops {
	void     *ctx;
	uint32_t (*core_rd)(void *ctx, uint32_t core_off);
	void     (*core_wr)(void *ctx, uint32_t core_off, uint32_t val);
	uint32_t (*qscratch_rd)(void *ctx, uint32_t off);
	void     (*qscratch_wr)(void *ctx, uint32_t off, uint32_t val);
	uint32_t (*tcsr_rd)(void *ctx);
	uint64_t (*now_tick)(void *ctx);
	void     (*delay_us)(void *ctx, uint32_t us);
	void    *(*map_reg_window)(void *ctx, uintptr_t *va_out);
	void     (*release_reg_map)(void *ctx, void *map_obj);
	bool     (*smmu_activate_identity)(void *ctx);
	void     (*smmu_block_sid40)(void *ctx);
	void     (*irq_set_enabled)(void *ctx, bool enable);
	void     (*note_bus_state)(void *ctx, bool on_bus, uint32_t conn_gen);
	/* 23G90 AppleUSBXDCIARM::cableChangeOccurred PM transition hook (powerOn=4 / powerOverrideOn=0). */
	void     (*notify_cable_change)(void *ctx, bool allow_dev, uint32_t conn_gen);
	/* Itanium ABI teardown hooks: AppleUSBXDCI::~AppleUSBXDCI() (D2) and operator delete. */
	void     (*parent_d2)(void *self);
	void     (*delete_self)(void *self);
};

/*
 * Platform tail stored strictly at (uint8_t *)xdci_obj + ANNIBALE_XDCI_INSTANCE_SIZE (0x2638).
 * Never reuses or aliases any reserved byte inside AppleUSBXDCI [0x0000 .. 0x2637].
 */
struct annibale_xdci_platform_state {
	uint32_t                          magic;
	uint32_t                          owner_state;       /* enum annibale_usb_owner_state */
	uint32_t                          conn_gen;
	uint32_t                          power_on_count;
	uint32_t                          power_off_count;
	uint32_t                          pwrdn_scale;
	uint32_t                          rx_nump;
	uint32_t                          ring_count;
	bool                              board_ready;
	bool                              ucsi_allow_device;
	bool                              session_valid;
	bool                              map_handed_to_base;
	bool                              started;
	bool                              stopped;
	bool                              periodic_rejected;
	bool                              quiescing;
	int                               last_err;
	void                             *meta_class;
	void                             *provider;
	struct annibale_xdci_plat_ops     ops;
	struct annibale_xdci_parent_slots parents;
	struct annibale_dwc3_raw          halt_before;
	struct annibale_dwc3_raw          halt_after[2];
};

#define ANNIBALE_XDCI_PLAT_MAGIC         0x41555342U   /* "AUSB" */

static inline struct annibale_xdci_platform_state *
annibale_xdci_plat_of(void *xdci_obj)
{
	return (struct annibale_xdci_platform_state *)annibale_xdci_platform_tail(xdci_obj);
}

static inline void
annibale_xdci_sample_dwc3_raw(const struct annibale_xdci_plat_ops *ops,
    uint32_t ring_count, struct annibale_dwc3_raw *out)
{
	__builtin_memset(out, 0, sizeof(*out));
	out->tick = ops->now_tick != NULL ? ops->now_tick(ops->ctx) : 0ULL;
	out->tcsr_dyn = ops->tcsr_rd != NULL ? ops->tcsr_rd(ops->ctx) : ANNIBALE_USB_TCSR_DYN_EXPECTED;
	out->qscratch_hsphy_ctrl = ops->qscratch_rd != NULL ?
	    ops->qscratch_rd(ops->ctx, ANNIBALE_USB_QSCRATCH_HSPHY_CTRL) : 0U;
	out->gsnpsid = ops->core_rd(ops->ctx, DWC3_REG_GSNPSID);
	out->gctl = ops->core_rd(ops->ctx, DWC3_REG_GCTL);
	for (uint32_t i = 0; i < 8U; i++) {
		out->ghwparams[i] = ops->core_rd(ops->ctx, DWC3_REG_GHWPARAMS0 + 4U * i);
	}
	out->ghwparams[8] = ops->core_rd(ops->ctx, DWC3_REG_GHWPARAMS8);
	out->gusb2phycfg0 = ops->core_rd(ops->ctx, DWC3_REG_GUSB2PHYCFG0);
	out->dcfg = ops->core_rd(ops->ctx, DWC3_REG_DCFG);
	out->dctl = ops->core_rd(ops->ctx, DWC3_REG_DCTL);
	out->devten = ops->core_rd(ops->ctx, DWC3_REG_DEVTEN);
	out->dsts = ops->core_rd(ops->ctx, DWC3_REG_DSTS);
	out->dalepena = ops->core_rd(ops->ctx, DWC3_REG_DALEPENA);
	uint32_t rc = (ring_count == 0U || ring_count > DWC3_MAX_EVENT_RINGS) ? 1U : ring_count;
	out->ring_count = rc;
	for (uint32_t i = 0; i < rc; i++) {
		out->rings[i].adr_lo = ops->core_rd(ops->ctx, DWC3_REG_GEVNTADRLO(i));
		out->rings[i].adr_hi = ops->core_rd(ops->ctx, DWC3_REG_GEVNTADRHI(i));
		out->rings[i].siz = ops->core_rd(ops->ctx, DWC3_REG_GEVNTSIZ(i));
		out->rings[i].count = ops->core_rd(ops->ctx, DWC3_REG_GEVNTCOUNT(i));
	}
}

/*
 * Stage R1 / D1 kernel halt sequence (design doc §5.3 & §5.4 #2):
 *   RELEASED -> STOPPING -> HALTED (or RESET_REQUIRED on any error).
 *   1. Validate TCSR == 0x0f and capture running baseline.
 *   2. Clear DEVTEN, clear DCTL.RUN_STOP, bounded wait DSTS.DEVCTRLHLT == 1.
 *   3. Mask all active GEVNTSIZ(n) interrupts (bit 31).
 *   4. Capture two consecutive post-halt snapshots and validate via
 *      annibale_dwc3_validate_stop_pair().
 *   5. Switch Apps SMMU SID 0x40 to kernel identity context to isolate old firmware buffers.
 *   6. If enter_device_idle is true (device-hs mode), execute bounded DCTL.CSFTRST and
 *      enter DEVICE_IDLE; if false (stop-test mode), stop cleanly in HALTED.
 */
static inline int
annibale_xdci_kernel_halt_and_prepare(struct annibale_xdci_platform_state *ps, bool enter_device_idle)
{
	if (ps == NULL || ps->ops.core_rd == NULL || ps->ops.core_wr == NULL) {
		return DWC3_ERR_NULL;
	}
	if (ps->owner_state != USB_OWN_RELEASED) {
		ps->owner_state = USB_OWN_RESET_REQUIRED;
		return DWC3_ERR_NOT_RUNNING;
	}
	ps->owner_state = USB_OWN_STOPPING;

	uint32_t rings = (ps->ring_count == 0U || ps->ring_count > DWC3_MAX_EVENT_RINGS) ? 1U : ps->ring_count;
	annibale_xdci_sample_dwc3_raw(&ps->ops, rings, &ps->halt_before);
	struct annibale_dwc3_decoded dec;
	int rc = annibale_dwc3_decode_snapshot(&ps->halt_before, &dec, true);
	if (rc != DWC3_OK) {
		ps->last_err = rc;
		ps->owner_state = USB_OWN_RESET_REQUIRED;
		return rc;
	}
	ps->pwrdn_scale = dec.pwrdn_scale;
	ps->rx_nump = dec.rx_nump;

	/* Mask device events and clear RUN_STOP. */
	ps->ops.core_wr(ps->ops.ctx, DWC3_REG_DEVTEN, 0U);
	uint32_t dctl = ps->ops.core_rd(ps->ops.ctx, DWC3_REG_DCTL);
	ps->ops.core_wr(ps->ops.ctx, DWC3_REG_DCTL, dctl & ~DWC3_DCTL_RUN_STOP);

	bool halted = false;
	for (uint32_t i = 0; i < 1000U; i++) {
		uint32_t dsts = ps->ops.core_rd(ps->ops.ctx, DWC3_REG_DSTS);
		if (dsts != 0xffffffffU && (dsts & DWC3_DSTS_DEVCTRLHLT) != 0U) {
			halted = true;
			break;
		}
		if (ps->ops.delay_us != NULL) {
			ps->ops.delay_us(ps->ops.ctx, 10U);
		}
	}
	if (!halted) {
		ps->last_err = DWC3_ERR_NOT_HALTED;
		ps->owner_state = USB_OWN_RESET_REQUIRED;
		return DWC3_ERR_NOT_HALTED;
	}

	/* Mask all active event rings without clearing or consuming old firmware events. */
	for (uint32_t i = 0; i < rings; i++) {
		uint32_t siz = ps->ops.core_rd(ps->ops.ctx, DWC3_REG_GEVNTSIZ(i));
		if (i == 0U || (siz & 0xffffU) != 0U) {
			ps->ops.core_wr(ps->ops.ctx, DWC3_REG_GEVNTSIZ(i), siz | DWC3_GEVNTSIZ_INTMASK);
		}
	}

	annibale_xdci_sample_dwc3_raw(&ps->ops, rings, &ps->halt_after[0]);
	if (ps->ops.delay_us != NULL) {
		ps->ops.delay_us(ps->ops.ctx, 100U);
	}
	annibale_xdci_sample_dwc3_raw(&ps->ops, rings, &ps->halt_after[1]);

	rc = annibale_dwc3_validate_stop_pair(&ps->halt_before, &ps->halt_after[0], &ps->halt_after[1]);
	if (rc != DWC3_OK) {
		ps->last_err = rc;
		ps->owner_state = USB_OWN_RESET_REQUIRED;
		return rc;
	}

	if (ps->ops.smmu_activate_identity != NULL && !ps->ops.smmu_activate_identity(ps->ops.ctx)) {
		ps->last_err = DWC3_ERR_UNREADABLE_REG;
		ps->owner_state = USB_OWN_RESET_REQUIRED;
		return DWC3_ERR_UNREADABLE_REG;
	}

	ps->owner_state = USB_OWN_HALTED;
	if (!enter_device_idle) {
		return DWC3_OK;
	}

	/* Execute bounded DCTL.CSFTRST before entering DEVICE_IDLE. */
	ps->ops.core_wr(ps->ops.ctx, DWC3_REG_DCTL, DWC3_DCTL_CSFTRST);
	bool reset_done = false;
	for (uint32_t i = 0; i < 1000U; i++) {
		uint32_t v = ps->ops.core_rd(ps->ops.ctx, DWC3_REG_DCTL);
		if (v != 0xffffffffU && (v & DWC3_DCTL_CSFTRST) == 0U) {
			reset_done = true;
			break;
		}
		if (ps->ops.delay_us != NULL) {
			ps->ops.delay_us(ps->ops.ctx, 10U);
		}
	}
	if (!reset_done) {
		ps->last_err = DWC3_ERR_NOT_HALTED;
		ps->owner_state = USB_OWN_RESET_REQUIRED;
		return DWC3_ERR_NOT_HALTED;
	}

	ps->board_ready = true;
	ps->owner_state = USB_OWN_DEVICE_IDLE;
	return DWC3_OK;
}

static inline void
annibale_xdci_update_ucsi_role(struct annibale_xdci_platform_state *ps,
    const struct annibale_ucsi_conn_status *cs)
{
	if (ps == NULL || cs == NULL) {
		return;
	}
	bool next_allow = cs->allow_device_mode && !ps->quiescing && !ps->periodic_rejected;
	if (next_allow != ps->ucsi_allow_device) {
		ps->conn_gen++;
		ps->ucsi_allow_device = next_allow;
		if (ps->started && !ps->quiescing) {
			if (ps->ops.notify_cable_change != NULL) {
				/*
				 * Delegate to IOService PM (exact AppleUSBXDCIARM::cableChangeOccurred
				 * contract) so AppleUSBXDCI cleanly tears down or brings up endpoints,
				 * EventRing, controllerReset, and QSCRATCH VBUS without races.
				 */
				ps->ops.notify_cable_change(ps->ops.ctx, next_allow, ps->conn_gen);
			} else if (!next_allow && ps->session_valid &&
			    ps->ops.qscratch_rd != NULL && ps->ops.qscratch_wr != NULL) {
				uint32_t v = ps->ops.qscratch_rd(ps->ops.ctx, ANNIBALE_USB_QSCRATCH_HSPHY_CTRL);
				ps->ops.qscratch_wr(ps->ops.ctx, ANNIBALE_USB_QSCRATCH_HSPHY_CTRL,
				    v & ~ANNIBALE_USB_HSPHY_VBUS_BITS);
				ps->session_valid = false;
				if (ps->owner_state == USB_OWN_ON_BUS) {
					ps->owner_state = USB_OWN_DEVICE_IDLE;
				}
				if (ps->ops.note_bus_state != NULL) {
					ps->ops.note_bus_state(ps->ops.ctx, false, ps->conn_gen);
				}
			}
		}
	}
}

/* ------------------------------------------------------------------------ */
/* AppleUSBXDCI 15 Platform Vtable Overrides (slots 0,1,7,14,86,87,         */
/* 179,227,267,268,269,270,275,277,278)                                     */
/* ------------------------------------------------------------------------ */

typedef void     (*xdci_free_fn_t)(void *self);
typedef bool     (*xdci_start_fn_t)(void *self, void *provider);
typedef void     (*xdci_stop_fn_t)(void *self, void *provider);
typedef uint32_t (*xdci_def_pwr_fn_t)(void *self);
typedef int      (*xdci_ctrl_rst_fn_t)(void *self);

static void
annibale_xdci_ov_dtor_d1(void *self)
{
	struct annibale_xdci_platform_state *ps = annibale_xdci_plat_of(self);
	void (*d2_fn)(void *) = ps->ops.parent_d2;
	ps->quiescing = true;
	if (d2_fn != NULL) {
		d2_fn(self);
	}
}

static void
annibale_xdci_ov_dtor_d0(void *self)
{
	struct annibale_xdci_platform_state *ps = annibale_xdci_plat_of(self);
	void (*del_fn)(void *) = ps->ops.delete_self;
	annibale_xdci_ov_dtor_d1(self);
	if (del_fn != NULL) {
		del_fn(self);
	}
}

static void *
annibale_xdci_ov_get_meta_class(void *self)
{
	return annibale_xdci_plat_of(self)->meta_class;
}

/* Slot 14: free() — never double-release +0x430 once handed to base AppleUSBXDCI. */
static void
annibale_xdci_ov_free(void *self)
{
	struct annibale_xdci_platform_state *ps = annibale_xdci_plat_of(self);
	ps->quiescing = true;
	if (ps->ops.irq_set_enabled != NULL) {
		ps->ops.irq_set_enabled(ps->ops.ctx, false);
	}
	if (ps->ops.smmu_block_sid40 != NULL) {
		ps->ops.smmu_block_sid40(ps->ops.ctx);
	}
	ps->owner_state = USB_OWN_RESET_REQUIRED;
	if (ps->parents.free_fn != 0U) {
		((xdci_free_fn_t)ps->parents.free_fn)(self);
	}
}

/* Slot 86: start(provider) — maps 0x0a60c000 into +0x430/+0x438 then chains parent start. */
static bool
annibale_xdci_ov_start(void *self, void *provider)
{
	struct annibale_xdci_platform_state *ps = annibale_xdci_plat_of(self);
	if (ps->magic != ANNIBALE_XDCI_PLAT_MAGIC || ps->started || ps->quiescing ||
	    ps->owner_state != USB_OWN_DEVICE_IDLE || !ps->board_ready || provider == NULL ||
	    ps->ops.map_reg_window == NULL || ps->parents.start_fn == 0U) {
		return false;
	}
	uintptr_t reg_va = 0U;
	void *reg_map = ps->ops.map_reg_window(ps->ops.ctx, &reg_va);
	if (reg_map == NULL || reg_va == 0U) {
		return false;
	}
	/* Hand map ownership to base AppleUSBXDCI before entering parent start (design doc §4.2). */
	annibale_xdci_store_reg_map(self, reg_map, reg_va);
	ps->map_handed_to_base = true;
	ps->provider = provider;

	bool ok = ((xdci_start_fn_t)ps->parents.start_fn)(self, provider);
	if (!ok) {
		ps->stopped = true;
		ps->owner_state = USB_OWN_QUIESCE;
		/* Do NOT release reg_map here: base free() owns +0x430/+0x438. */
		return false;
	}
	ps->started = true;
	return true;
}

/* Slot 87: stop(provider) — idempotent teardown, drops session & masks IRQ. */
static void
annibale_xdci_ov_stop(void *self, void *provider)
{
	struct annibale_xdci_platform_state *ps = annibale_xdci_plat_of(self);
	if (ps->stopped) {
		return;
	}
	ps->stopped = true;
	ps->quiescing = true;
	if (ps->session_valid && ps->ops.qscratch_rd != NULL && ps->ops.qscratch_wr != NULL) {
		uint32_t v = ps->ops.qscratch_rd(ps->ops.ctx, ANNIBALE_USB_QSCRATCH_HSPHY_CTRL);
		ps->ops.qscratch_wr(ps->ops.ctx, ANNIBALE_USB_QSCRATCH_HSPHY_CTRL,
		    v & ~ANNIBALE_USB_HSPHY_VBUS_BITS);
		ps->session_valid = false;
	}
	if (ps->ops.irq_set_enabled != NULL) {
		ps->ops.irq_set_enabled(ps->ops.ctx, false);
	}
	if (ps->parents.stop_fn != 0U) {
		((xdci_stop_fn_t)ps->parents.stop_fn)(self, provider);
	}
	ps->owner_state = USB_OWN_RESET_REQUIRED;
}

/* Slot 179 (pure): connectedWithAccessoryCable() -> always false. */
static bool
annibale_xdci_ov_connected_with_accessory(void *self)
{
	(void)self;
	return false;
}

/* Slot 227: defaultPowerState() -> 0 when off-bus, else Family original. */
static uint32_t
annibale_xdci_ov_default_power_state(void *self)
{
	struct annibale_xdci_platform_state *ps = annibale_xdci_plat_of(self);
	if (!ps->board_ready || !ps->ucsi_allow_device || ps->quiescing || ps->periodic_rejected) {
		return 0U;
	}
	if (ps->parents.default_power_state != 0U) {
		return ((xdci_def_pwr_fn_t)ps->parents.default_power_state)(self);
	}
	return 0U;
}

/* Slot 267 (pure): connectedToUSBHost() -> true strictly on authorized Device partner. */
static bool
annibale_xdci_ov_connected_to_usb_host(void *self)
{
	struct annibale_xdci_platform_state *ps = annibale_xdci_plat_of(self);
	return ps->board_ready && ps->ucsi_allow_device && !ps->quiescing && !ps->periodic_rejected &&
	    (ps->owner_state == USB_OWN_DEVICE_IDLE || ps->owner_state == USB_OWN_ON_BUS);
}

/* Slot 268 (pure): powerOn() -> re-verify DFP role & board state, assert HS VBUS valid. */
static int
annibale_xdci_ov_power_on(void *self)
{
	struct annibale_xdci_platform_state *ps = annibale_xdci_plat_of(self);
	if (!annibale_xdci_ov_connected_to_usb_host(self)) {
		return ANNIBALE_IORETURN_NOT_READY;
	}
	if (ps->ops.qscratch_rd == NULL || ps->ops.qscratch_wr == NULL) {
		return ANNIBALE_IORETURN_ERROR;
	}
	uint32_t cur = ps->ops.qscratch_rd(ps->ops.ctx, ANNIBALE_USB_QSCRATCH_HSPHY_CTRL);
	if (cur == 0xffffffffU) {
		return ANNIBALE_IORETURN_ERROR;
	}
	ps->ops.qscratch_wr(ps->ops.ctx, ANNIBALE_USB_QSCRATCH_HSPHY_CTRL,
	    cur | ANNIBALE_USB_HSPHY_VBUS_BITS);
	uint32_t rd = ps->ops.qscratch_rd(ps->ops.ctx, ANNIBALE_USB_QSCRATCH_HSPHY_CTRL);
	if ((rd & ANNIBALE_USB_HSPHY_VBUS_BITS) != ANNIBALE_USB_HSPHY_VBUS_BITS) {
		return ANNIBALE_IORETURN_ERROR;
	}
	ps->session_valid = true;
	ps->power_on_count++;
	ps->owner_state = USB_OWN_ON_BUS;
	/*
	 * Do NOT unmask SPI 165 here: 23G90 AppleUSBXDCI::setPowerState(kPowerStateOn) invokes
	 * powerOn() BEFORE controllerReset() and AppleUSBXDCIEventRing::enable(). EventRing
	 * exclusively owns enableInterrupt(0) once the event ring is armed (critical on replug).
	 */
	if (ps->ops.note_bus_state != NULL) {
		ps->ops.note_bus_state(ps->ops.ctx, true, ps->conn_gen);
	}
	return ANNIBALE_IORETURN_SUCCESS;
}

/* Slot 269 (pure): powerOff() -> revoke HS VBUS valid & mask IRQ; fail closed on unreadable MMIO. */
static int
annibale_xdci_ov_power_off(void *self)
{
	struct annibale_xdci_platform_state *ps = annibale_xdci_plat_of(self);
	if (ps->ops.qscratch_rd == NULL || ps->ops.qscratch_wr == NULL) {
		return ANNIBALE_IORETURN_ERROR;
	}
	uint32_t cur = ps->ops.qscratch_rd(ps->ops.ctx, ANNIBALE_USB_QSCRATCH_HSPHY_CTRL);
	if (cur == 0xffffffffU) {
		return ANNIBALE_IORETURN_ERROR;
	}
	ps->ops.qscratch_wr(ps->ops.ctx, ANNIBALE_USB_QSCRATCH_HSPHY_CTRL,
	    cur & ~ANNIBALE_USB_HSPHY_VBUS_BITS);
	uint32_t rd = ps->ops.qscratch_rd(ps->ops.ctx, ANNIBALE_USB_QSCRATCH_HSPHY_CTRL);
	if ((rd & ANNIBALE_USB_HSPHY_VBUS_BITS) != 0U) {
		return ANNIBALE_IORETURN_ERROR;
	}
	ps->session_valid = false;
	ps->power_off_count++;
	if (ps->ops.irq_set_enabled != NULL) {
		ps->ops.irq_set_enabled(ps->ops.ctx, false);
	}
	if (ps->owner_state == USB_OWN_ON_BUS) {
		ps->owner_state = USB_OWN_DEVICE_IDLE;
	}
	if (ps->ops.note_bus_state != NULL) {
		ps->ops.note_bus_state(ps->ops.ctx, false, ps->conn_gen);
	}
	return ANNIBALE_IORETURN_SUCCESS;
}

/* Slot 270 (pure): initializePlatformSettings() -> single event ring [1, pwrdn_scale, rx_nump, HS]. */
static void
annibale_xdci_ov_init_platform_settings(void *self)
{
	struct annibale_xdci_platform_state *ps = annibale_xdci_plat_of(self);
	uint32_t nump = ps->rx_nump != 0U ? ps->rx_nump : 4U;
	annibale_xdci_store_params(self, 1U, ps->pwrdn_scale, nump, ANNIBALE_XDCI_MAX_SPEED_HS);
}

/* Slot 275: controllerReset() -> call base reset, then enforce SM8750 HS-only eUSB2 DWC3 quirks. */
static int
annibale_xdci_ov_controller_reset(void *self)
{
	struct annibale_xdci_platform_state *ps = annibale_xdci_plat_of(self);
	if (ps->parents.controller_reset == 0U || ps->ops.core_rd == NULL || ps->ops.core_wr == NULL) {
		return ANNIBALE_IORETURN_ERROR;
	}
	int rc = ((xdci_ctrl_rst_fn_t)ps->parents.controller_reset)(self);
	if (rc != ANNIBALE_IORETURN_SUCCESS) {
		return rc;
	}

	uint32_t gctl = ps->ops.core_rd(ps->ops.ctx, DWC3_REG_GCTL);
	uint32_t phy = ps->ops.core_rd(ps->ops.ctx, DWC3_REG_GUSB2PHYCFG0);
	uint32_t pipe = ps->ops.core_rd(ps->ops.ctx, DWC3_REG_GUSB3PIPECTL0);
	uint32_t dcfg = ps->ops.core_rd(ps->ops.ctx, DWC3_REG_DCFG);
	if (gctl == 0xffffffffU || phy == 0xffffffffU || pipe == 0xffffffffU || dcfg == 0xffffffffU) {
		return ANNIBALE_IORETURN_ERROR;
	}

	uint32_t pwr_scale = (gctl >> DWC3_GCTL_PWRDNSCALE_SHIFT) & DWC3_GCTL_PWRDNSCALE_MASK;
	ps->pwrdn_scale = pwr_scale;
	/* Force Device mode + snps,disable-clk-gating (annibale.dts.gz:25966). */
	uint32_t want_gctl = (gctl & ~(DWC3_GCTL_PRTCAP_MASK << DWC3_GCTL_PRTCAP_SHIFT)) |
	    (DWC3_GCTL_PRTCAP_DEVICE << DWC3_GCTL_PRTCAP_SHIFT) | DWC3_GCTL_DSBLCLKGTNG;
	ps->ops.core_wr(ps->ops.ctx, DWC3_REG_GCTL, want_gctl);

	/* Clear GUSB2PHYCFG0.SUSPHY & ENBLSLPM (dis_u2_susphy + usb2-lpm-disable) and GUSB3PIPECTL0.SUSPHY. */
	uint32_t want_phy = phy & ~(DWC3_GUSB2PHYCFG_SUSPHY | DWC3_GUSB2PHYCFG_ENBLSLPM);
	ps->ops.core_wr(ps->ops.ctx, DWC3_REG_GUSB2PHYCFG0, want_phy);
	uint32_t want_pipe = pipe & ~DWC3_GUSB3PIPECTL_SUSPHY;
	ps->ops.core_wr(ps->ops.ctx, DWC3_REG_GUSB3PIPECTL0, want_pipe);

	/* Restrict DCFG speed to USB 2.0 High Speed (0), disable LPMCAP (usb2-gadget-lpm-disable), set NUMP. */
	uint32_t nump = ps->rx_nump != 0U ? ps->rx_nump : 4U;
	uint32_t want_dcfg = (dcfg & ~(DWC3_DCFG_SPEED_MASK | DWC3_DCFG_LPMCAP |
	    (DWC3_DCFG_NUMP_MASK << DWC3_DCFG_NUMP_SHIFT))) |
	    DWC3_DCFG_SPEED_HS | ((nump & DWC3_DCFG_NUMP_MASK) << DWC3_DCFG_NUMP_SHIFT);
	ps->ops.core_wr(ps->ops.ctx, DWC3_REG_DCFG, want_dcfg);

	/* Update XDCI params (+0x2610) with post-reset PwrDnScale, rx_nump, and HS max speed (2). */
	annibale_xdci_store_params(self, 1U, ps->pwrdn_scale, nump, ANNIBALE_XDCI_MAX_SPEED_HS);

	/* Verify register readback before reporting reset success. */
	uint32_t rb_gctl = ps->ops.core_rd(ps->ops.ctx, DWC3_REG_GCTL);
	uint32_t rb_phy = ps->ops.core_rd(ps->ops.ctx, DWC3_REG_GUSB2PHYCFG0);
	uint32_t rb_pipe = ps->ops.core_rd(ps->ops.ctx, DWC3_REG_GUSB3PIPECTL0);
	uint32_t rb_dcfg = ps->ops.core_rd(ps->ops.ctx, DWC3_REG_DCFG);
	if (((rb_gctl >> DWC3_GCTL_PRTCAP_SHIFT) & DWC3_GCTL_PRTCAP_MASK) != DWC3_GCTL_PRTCAP_DEVICE ||
	    (rb_gctl & DWC3_GCTL_DSBLCLKGTNG) == 0U ||
	    (rb_phy & (DWC3_GUSB2PHYCFG_SUSPHY | DWC3_GUSB2PHYCFG_ENBLSLPM)) != 0U ||
	    (rb_pipe & DWC3_GUSB3PIPECTL_SUSPHY) != 0U ||
	    (rb_dcfg & (DWC3_DCFG_SPEED_MASK | DWC3_DCFG_LPMCAP)) != DWC3_DCFG_SPEED_HS) {
		return ANNIBALE_IORETURN_ERROR;
	}
	return ANNIBALE_IORETURN_SUCCESS;
}

/* Slot 277 (pure): getPeriodicBandwidthUsage() -> reads periodic count at +0x574. */
static uint32_t
annibale_xdci_ov_get_periodic_bw(void *self)
{
	return annibale_xdci_load_periodic_cnt(self);
}

/* Slot 278 (pure): updateSystemPowerManagement(usage) -> EP0+bulk only; reject non-zero. */
static void
annibale_xdci_ov_update_sys_pm(void *self, uint32_t usage)
{
	struct annibale_xdci_platform_state *ps = annibale_xdci_plat_of(self);
	if (usage != 0U) {
		ps->periodic_rejected = true;
		(void)annibale_xdci_ov_power_off(self);
	}
}

static inline void
annibale_xdci_fill_platform_overrides(struct annibale_xdci_overrides *ov)
{
	ov->dtor_d1 = (uintptr_t)annibale_xdci_ov_dtor_d1;
	ov->dtor_d0 = (uintptr_t)annibale_xdci_ov_dtor_d0;
	ov->get_meta_class = (uintptr_t)annibale_xdci_ov_get_meta_class;
	ov->free_fn = (uintptr_t)annibale_xdci_ov_free;
	ov->start_fn = (uintptr_t)annibale_xdci_ov_start;
	ov->stop_fn = (uintptr_t)annibale_xdci_ov_stop;
	ov->connected_with_accessory_cable = (uintptr_t)annibale_xdci_ov_connected_with_accessory;
	ov->default_power_state = (uintptr_t)annibale_xdci_ov_default_power_state;
	ov->connected_to_usb_host = (uintptr_t)annibale_xdci_ov_connected_to_usb_host;
	ov->power_on = (uintptr_t)annibale_xdci_ov_power_on;
	ov->power_off = (uintptr_t)annibale_xdci_ov_power_off;
	ov->init_platform_settings = (uintptr_t)annibale_xdci_ov_init_platform_settings;
	ov->controller_reset = (uintptr_t)annibale_xdci_ov_controller_reset;
	ov->get_periodic_bw_usage = (uintptr_t)annibale_xdci_ov_get_periodic_bw;
	ov->update_system_pm = (uintptr_t)annibale_xdci_ov_update_sys_pm;
}

#ifdef __cplusplus
}
#endif

#endif /* _ANNIBALE_USB_DWC3_PLATFORM_H_ */
