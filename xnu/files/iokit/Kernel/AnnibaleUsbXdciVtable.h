/*
 * S8 Stage D1 runtime-cloned 280-slot AppleUSBXDCI vtable bridge for K90 (23G90).
 *
 * Why runtime cloning instead of a 280-slot dummy C++ header with 121 undefined symbols:
 *   - All 4 Apple USB kexts are injected offline into __TEXT_EXEC,__usb_text and
 *     __DATA_CONST,__usb_const by usb_inject.py; none of their symbols exist when ld64
 *     links mach.development.bcm2837.
 *   - K90 runs arm64 without PAC (OSMetaClass.cpp:269 loads vtable entries directly).
 *   - Cloning the already-relocated 280-slot AppleUSBXDCI vtable from
 *     usb_const_start + stamp->xdci_vtable_off into a static 282-word table in __DATA:
 *       1) guarantees bit-for-bit slot fidelity across all 152 inherited IOService slots,
 *          16 XDCI/Family-overridden IOService slots, and 105 Family/XDCI slots;
 *       2) introduces zero file-scope C++ dynamic constructors (zero __mod_init_func);
 *       3) runtime-verifies all 7 expected pure virtual slots ({179, 267..270, 277..278})
 *          against __cxa_pure_virtual before any AnnibaleDwc3Xdci instance is created;
 *       4) captures parent implementation pointers (free, start, stop, defaultPowerState,
 *          controllerReset) cleanly for chaining.
 *
 * All offsets verified against 23G90 kernelcache.release.v57.macho and
 * docs/analysis/2026-12-01-rca-s8-native-usb.md §5.
 */
#ifndef _ANNIBALE_USB_XDCI_VTABLE_H_
#define _ANNIBALE_USB_XDCI_VTABLE_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "AnnibaleUsbDwc3Hw.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ANNIBALE_XDCI_VTABLE_HDR_WORDS   2U
#define ANNIBALE_XDCI_VTABLE_TOTAL_WORDS (ANNIBALE_XDCI_VTABLE_HDR_WORDS + ANNIBALE_XDCI_VTABLE_SLOTS)

/* Offsets within XDCI's __TEXT_EXEC segment (23G90: 0xfffffe000a10ced0 base). */
#define ANNIBALE_XDCI_C2_TEXT_OFF        0x28bcU   /* AppleUSBXDCI::AppleUSBXDCI(const OSMetaClass *) */
#define ANNIBALE_XDCI_D2_TEXT_OFF        0x28f0U   /* AppleUSBXDCI::~AppleUSBXDCI() */
#define ANNIBALE_XDCI_START_TEXT_OFF     0x32f4U   /* slot 86: AppleUSBXDCI::start(IOService *) */
#define ANNIBALE_XDCI_STOP_TEXT_OFF      0x3f34U   /* slot 87: AppleUSBXDCI::stop(IOService *) */
#define ANNIBALE_XDCI_FREE_TEXT_OFF      0x404cU   /* slot 14: AppleUSBXDCI::free() */
#define ANNIBALE_XDCI_RESET_TEXT_OFF     0x1055cU  /* slot 275: AppleUSBXDCI::controllerReset() */
#define ANNIBALE_XDCI_D1_TEXT_OFF        0x1e32cU  /* slot 0: AppleUSBXDCI::~AppleUSBXDCI() (D1) */
#define ANNIBALE_XDCI_VTABLE_CONST_OFF   0x06f0U   /* __ZTV12AppleUSBXDCI + 16 inside XDCI __DATA_CONST */

enum annibale_xdci_vt_err {
	XDCI_VT_OK                    = 0,
	XDCI_VT_ERR_NULL              = 1,
	XDCI_VT_ERR_BAD_ALIGN         = 2,
	XDCI_VT_ERR_OUT_OF_RANGE      = 3,
	XDCI_VT_ERR_MISSING_OVERRIDE  = 4,
	XDCI_VT_ERR_PURE_MISMATCH     = 5,
	XDCI_VT_ERR_UNEXPECTED_PURE   = 6,
	XDCI_VT_ERR_NULL_SLOT         = 7,
	XDCI_VT_ERR_TEXT_MISMATCH     = 8,
};

struct annibale_xdci_overrides {
	uintptr_t dtor_d1;                        /* slot   0 */
	uintptr_t dtor_d0;                        /* slot   1 */
	uintptr_t get_meta_class;                 /* slot   7 */
	uintptr_t free_fn;                        /* slot  14 */
	uintptr_t start_fn;                       /* slot  86 */
	uintptr_t stop_fn;                        /* slot  87 */
	uintptr_t connected_with_accessory_cable; /* slot 179 (pure) */
	uintptr_t default_power_state;            /* slot 227 */
	uintptr_t connected_to_usb_host;          /* slot 267 (pure) */
	uintptr_t power_on;                       /* slot 268 (pure) */
	uintptr_t power_off;                      /* slot 269 (pure) */
	uintptr_t init_platform_settings;         /* slot 270 (pure) */
	uintptr_t controller_reset;               /* slot 275 */
	uintptr_t get_periodic_bw_usage;          /* slot 277 (pure) */
	uintptr_t update_system_pm;               /* slot 278 (pure) */
};

struct annibale_xdci_parent_slots {
	uintptr_t free_fn;                        /* slot  14 */
	uintptr_t start_fn;                       /* slot  86 */
	uintptr_t stop_fn;                        /* slot  87 */
	uintptr_t default_power_state;            /* slot 227 */
	uintptr_t controller_reset;               /* slot 275 */
	uintptr_t periodic_traffic_active;        /* slot 276 (kept verbatim) */
};

static inline bool
annibale_xdci_is_pure_slot(uint32_t slot)
{
	return slot == ANNIBALE_XDCI_SLOT_ACCESSORY ||
	       slot == ANNIBALE_XDCI_SLOT_CONNECTED ||
	       slot == ANNIBALE_XDCI_SLOT_POWER_ON ||
	       slot == ANNIBALE_XDCI_SLOT_POWER_OFF ||
	       slot == ANNIBALE_XDCI_SLOT_INIT_PARAMS ||
	       slot == ANNIBALE_XDCI_SLOT_PERIODIC_BW ||
	       slot == ANNIBALE_XDCI_SLOT_SYS_PM;
}

/*
 * Build AnnibaleDwc3Xdci's 282-word Itanium ABI vtable from the injected 23G90
 * AppleUSBXDCI vtable (address point, i.e., __ZTV12AppleUSBXDCI + 16).
 *
 * Caller provides:
 *   - const_base / const_used: runtime __DATA_CONST,__usb_const bounds from stamp;
 *   - xdci_vtable_off: stamp->xdci_vtable_off (byte offset to address point);
 *   - pure_virtual_fn: (uintptr_t)&__cxa_pure_virtual;
 *   - ov: all 15 required platform override function pointers (must all be non-zero
 *     and distinct from pure_virtual_fn);
 *   - dst_vtable: caller-owned uintptr_t[282] (object vptr points to &dst_vtable[2]);
 *   - parents_out: receives saved parent implementation slots for super-chaining.
 */
static inline int
annibale_xdci_build_vtable(uintptr_t const_base, uint32_t const_used, uint32_t xdci_vtable_off,
    uintptr_t pure_virtual_fn, const struct annibale_xdci_overrides *ov,
    uintptr_t dst_vtable[ANNIBALE_XDCI_VTABLE_TOTAL_WORDS],
    struct annibale_xdci_parent_slots *parents_out)
{
	if (const_base == 0U || pure_virtual_fn == 0U || ov == NULL ||
	    dst_vtable == NULL || parents_out == NULL) {
		return XDCI_VT_ERR_NULL;
	}
	if ((const_base & 7U) != 0U || (xdci_vtable_off & 7U) != 0U) {
		return XDCI_VT_ERR_BAD_ALIGN;
	}
	uint64_t vt_bytes = (uint64_t)ANNIBALE_XDCI_VTABLE_SLOTS * sizeof(uintptr_t);
	if ((uint64_t)xdci_vtable_off + vt_bytes > (uint64_t)const_used) {
		return XDCI_VT_ERR_OUT_OF_RANGE;
	}

	const uintptr_t ov_ptrs[15] = {
		ov->dtor_d1, ov->dtor_d0, ov->get_meta_class, ov->free_fn,
		ov->start_fn, ov->stop_fn, ov->connected_with_accessory_cable,
		ov->default_power_state, ov->connected_to_usb_host, ov->power_on,
		ov->power_off, ov->init_platform_settings, ov->controller_reset,
		ov->get_periodic_bw_usage, ov->update_system_pm,
	};
	for (size_t i = 0; i < 15U; i++) {
		if (ov_ptrs[i] == 0U || ov_ptrs[i] == pure_virtual_fn) {
			return XDCI_VT_ERR_MISSING_OVERRIDE;
		}
	}

	const uintptr_t *src = (const uintptr_t *)(const_base + (uintptr_t)xdci_vtable_off);

	/* Pre-validate every single one of the 280 source slots against 23G90 ABI. */
	for (uint32_t s = 0; s < ANNIBALE_XDCI_VTABLE_SLOTS; s++) {
		uintptr_t entry = src[s];
		if (entry == 0U) {
			return XDCI_VT_ERR_NULL_SLOT;
		}
		bool want_pure = annibale_xdci_is_pure_slot(s);
		bool is_pure = (entry == pure_virtual_fn);
		if (want_pure && !is_pure) {
			return XDCI_VT_ERR_PURE_MISMATCH;
		}
		if (!want_pure && is_pure) {
			return XDCI_VT_ERR_UNEXPECTED_PURE;
		}
	}

	/* Itanium ABI vtable header: offset_to_top = 0, RTTI = NULL (-fapple-kext). */
	dst_vtable[0] = 0U;
	dst_vtable[1] = 0U;
	uintptr_t *slots = &dst_vtable[ANNIBALE_XDCI_VTABLE_HDR_WORDS];
	for (uint32_t s = 0; s < ANNIBALE_XDCI_VTABLE_SLOTS; s++) {
		slots[s] = src[s];
	}

	parents_out->free_fn = src[14];
	parents_out->start_fn = src[86];
	parents_out->stop_fn = src[87];
	parents_out->default_power_state = src[ANNIBALE_XDCI_SLOT_DEF_POWER];
	parents_out->controller_reset = src[ANNIBALE_XDCI_SLOT_CTRL_RESET];
	parents_out->periodic_traffic_active = src[ANNIBALE_XDCI_SLOT_PERIODIC_ACT];

	slots[0] = ov->dtor_d1;
	slots[1] = ov->dtor_d0;
	slots[7] = ov->get_meta_class;
	slots[14] = ov->free_fn;
	slots[86] = ov->start_fn;
	slots[87] = ov->stop_fn;
	slots[ANNIBALE_XDCI_SLOT_ACCESSORY] = ov->connected_with_accessory_cable;
	slots[ANNIBALE_XDCI_SLOT_DEF_POWER] = ov->default_power_state;
	slots[ANNIBALE_XDCI_SLOT_CONNECTED] = ov->connected_to_usb_host;
	slots[ANNIBALE_XDCI_SLOT_POWER_ON] = ov->power_on;
	slots[ANNIBALE_XDCI_SLOT_POWER_OFF] = ov->power_off;
	slots[ANNIBALE_XDCI_SLOT_INIT_PARAMS] = ov->init_platform_settings;
	slots[ANNIBALE_XDCI_SLOT_CTRL_RESET] = ov->controller_reset;
	slots[ANNIBALE_XDCI_SLOT_PERIODIC_BW] = ov->get_periodic_bw_usage;
	slots[ANNIBALE_XDCI_SLOT_SYS_PM] = ov->update_system_pm;

	/* Post-verify zero NULL and zero __cxa_pure_virtual slots remain. */
	for (uint32_t s = 0; s < ANNIBALE_XDCI_VTABLE_SLOTS; s++) {
		if (slots[s] == 0U) {
			return XDCI_VT_ERR_NULL_SLOT;
		}
		if (slots[s] == pure_virtual_fn) {
			return XDCI_VT_ERR_UNEXPECTED_PURE;
		}
	}
	return XDCI_VT_OK;
}

/*
 * Resolve AppleUSBXDCI::AppleUSBXDCI(const OSMetaClass *) (C2) and
 * AppleUSBXDCI::~AppleUSBXDCI() (D2) from the relocated 23G90 vtable with 4-way
 * cross-verification against slots 0 (D1), 14 (free), 86 (start), 87 (stop),
 * and 275 (controllerReset). Keeps stamp v1 ABI unchanged while rejecting any
 * layout or build drift.
 */
static inline int
annibale_xdci_resolve_c2_d2(uintptr_t const_base, uint32_t const_used, uint32_t xdci_vtable_off,
    uintptr_t text_base, uint32_t text_used, uintptr_t *c2_out, uintptr_t *d2_out)
{
	if (const_base == 0U || text_base == 0U || c2_out == NULL || d2_out == NULL) {
		return XDCI_VT_ERR_NULL;
	}
	if ((const_base & 7U) != 0U || (xdci_vtable_off & 7U) != 0U) {
		return XDCI_VT_ERR_BAD_ALIGN;
	}
	uint64_t vt_bytes = (uint64_t)ANNIBALE_XDCI_VTABLE_SLOTS * sizeof(uintptr_t);
	if ((uint64_t)xdci_vtable_off + vt_bytes > (uint64_t)const_used) {
		return XDCI_VT_ERR_OUT_OF_RANGE;
	}
	const uintptr_t *src = (const uintptr_t *)(const_base + (uintptr_t)xdci_vtable_off);
	uintptr_t d1 = src[0];
	if (d1 < text_base + (uintptr_t)ANNIBALE_XDCI_D1_TEXT_OFF) {
		return XDCI_VT_ERR_TEXT_MISMATCH;
	}
	uintptr_t xdci_text = d1 - (uintptr_t)ANNIBALE_XDCI_D1_TEXT_OFF;
	if (src[14] != xdci_text + (uintptr_t)ANNIBALE_XDCI_FREE_TEXT_OFF ||
	    src[86] != xdci_text + (uintptr_t)ANNIBALE_XDCI_START_TEXT_OFF ||
	    src[87] != xdci_text + (uintptr_t)ANNIBALE_XDCI_STOP_TEXT_OFF ||
	    src[ANNIBALE_XDCI_SLOT_CTRL_RESET] != xdci_text + (uintptr_t)ANNIBALE_XDCI_RESET_TEXT_OFF) {
		return XDCI_VT_ERR_TEXT_MISMATCH;
	}
	uintptr_t c2 = xdci_text + (uintptr_t)ANNIBALE_XDCI_C2_TEXT_OFF;
	uintptr_t d2 = xdci_text + (uintptr_t)ANNIBALE_XDCI_D2_TEXT_OFF;
	uintptr_t text_end = text_base + (uintptr_t)text_used;
	if (c2 < text_base || c2 >= text_end || d2 < text_base || d2 >= text_end ||
	    (c2 & 3U) != 0U || (d2 & 3U) != 0U) {
		return XDCI_VT_ERR_OUT_OF_RANGE;
	}
	*c2_out = c2;
	*d2_out = d2;
	return XDCI_VT_OK;
}

/*
 * 23G90 AppleUSBXDCI private field accessors (design doc §4.2 & RCA §5.1).
 * Platform-private state lives strictly at obj + ANNIBALE_XDCI_INSTANCE_SIZE (0x2638).
 */
static inline void
annibale_xdci_store_reg_map(void *xdci_obj, void *iomem_map, uintptr_t reg_va)
{
	uint8_t *base = (uint8_t *)xdci_obj;
	uintptr_t map_ptr = (uintptr_t)iomem_map;
	__builtin_memcpy(base + ANNIBALE_XDCI_OFF_REG_MAP, &map_ptr, sizeof(map_ptr));
	__builtin_memcpy(base + ANNIBALE_XDCI_OFF_REG_VA, &reg_va, sizeof(reg_va));
}

static inline void
annibale_xdci_store_params(void *xdci_obj, uint32_t num_rings, uint32_t pwrdn_scale,
    uint32_t rx_nump, uint32_t param3)
{
	uint8_t *base = (uint8_t *)xdci_obj;
	uint32_t params[4] = { num_rings, pwrdn_scale, rx_nump, param3 };
	__builtin_memcpy(base + ANNIBALE_XDCI_OFF_PARAMS, params, sizeof(params));
}

static inline uint32_t
annibale_xdci_load_periodic_cnt(const void *xdci_obj)
{
	const uint8_t *base = (const uint8_t *)xdci_obj;
	uint32_t cnt = 0U;
	__builtin_memcpy(&cnt, base + ANNIBALE_XDCI_OFF_PERIODIC_CNT, sizeof(cnt));
	return cnt;
}

static inline void *
annibale_xdci_platform_tail(void *xdci_obj)
{
	return (void *)((uint8_t *)xdci_obj + ANNIBALE_XDCI_INSTANCE_SIZE);
}

#ifdef __cplusplus
}
#endif

#endif /* _ANNIBALE_USB_XDCI_VTABLE_H_ */
