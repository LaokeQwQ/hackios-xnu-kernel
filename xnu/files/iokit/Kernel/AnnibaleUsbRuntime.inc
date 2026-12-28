/*
 * AnnibaleUsbRuntime.inc — included by AnnibaleUsbInit.cpp (S8 D0 / R1 / D1).
 *
 * Implements live SM8750 DWC3 hardware survey (D0), kernel halt + Apps SMMU SID 0x40
 * Stage-1 identity isolation (R1 stop-test), and full AppleUSBXDCI takeover (D1 device-hs)
 * including AnnibaleUsbNub (IOService), runtime-cloned 280-slot AnnibaleDwc3Xdci,
 * Gunyah-safe SMMU programming, GICv3 level-high SPI 165 handling, PMIC GLINK UCSI
 * partner authorization, AppleUSBCableType resource lifecycle, and pre-deadline quiesce.
 *
 * CRITICAL INVARIANT (design doc §4.1 #1):
 *   Zero file-scope C++ dynamic static constructors (zero __mod_init_func entries).
 *   All OSMetaClass instances and locks are initialized explicitly inside worker code.
 */
#ifndef _IOKIT_ANNIBALE_USB_RUNTIME_INC
#define _IOKIT_ANNIBALE_USB_RUNTIME_INC

extern "C" {
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <pexpert/arm64/boot.h>
#include <sys/reboot.h>

extern bool annibale_platform_is_annibale(void);
extern int annibale_fastboot_next_set(bool enable);
extern int annibale_battery_external(void);
extern bool annibale_charger_data_port(void);
extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void CleanPoC_DcacheRegion(vm_offset_t va, size_t length);
extern void annibale_apps_smmu_lock(void);
extern void annibale_apps_smmu_unlock(void);
extern bool annibale_camera_smmu_bank_retained(uint32_t bank);
extern kern_return_t gic_v3_spi_attach(uint32_t intid, bool edge,
    void (*handler)(void *context, uint32_t intid), void *context);
extern void gic_v3_spi_mask(uint32_t intid);
extern void gic_v3_spi_unmask(uint32_t intid);
extern void gic_v3_spi_detach(uint32_t intid);
extern bool gic_v3_spi_state(uint32_t intid, unsigned *enabled, unsigned *pending);
extern void annibale_usbc_set_ucsi_rx(void (*cb)(const void *data, uint32_t len));
extern bool annibale_usbc_glink_ready(uint32_t *gen_out);
extern int  annibale_usbc_glink_send(const void *data, uint32_t len);
extern void annibale_usbc_set_s8_status_fn(void (*fn)(char *buf, size_t cap));
extern void __cxa_pure_virtual(void);
}

extern bool MiniAppleKeyStoreHasPasscode(void);

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMapper.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <IOKit/IOWorkLoop.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSData.h>

#include "AnnibaleUsbDwc3Hw.h"
#include "AnnibaleUsbDwc3Platform.h"
#include "AnnibaleUsbSmmuNub.h"
#include "AnnibaleUsbTakeover.h"
#include "AnnibaleUsbUcsi.h"
#include "AnnibaleUsbXdciVtable.h"

/* Zero-static-init class-member placement new is declared directly on our subclasses below. */

/* ---- Single-instruction Gunyah-safe MMIO helpers (ESR_EL2.ISV=1) ---- */

static inline uint32_t
usb_mmio_rd32(vm_offset_t base, uint32_t off)
{
	uint32_t val;
	__asm__ volatile ("ldr %w0, [%1]" : "=r" (val) : "r" (base + off) : "memory");
	return val;
}

static inline void
usb_mmio_wr32(vm_offset_t base, uint32_t off, uint32_t val)
{
	__asm__ volatile ("str %w0, [%1]" : : "r" (val), "r" (base + off) : "memory");
	__builtin_arm_dsb(0xf);
}

static inline uint64_t
usb_read_cntvct(void)
{
	uint64_t t;
	__asm__ volatile ("mrs %0, cntvct_el0" : "=r" (t));
	return t;
}

static inline uint64_t
usb_read_cntfrq(void)
{
	uint64_t f;
	__asm__ volatile ("mrs %0, cntfrq_el0" : "=r" (f));
	return f;
}

/* Lockless busy-wait safe for loader_return() with IRQs masked and secondary CPUs stopped. */
static void
usb_spin_us_lockless(void *, uint32_t us)
{
	uint64_t freq = usb_read_cntfrq();
	if (freq == 0ULL) {
		freq = 19200000ULL;
	}
	uint64_t start = usb_read_cntvct();
	uint64_t ticks = ((uint64_t)us * freq + 999999ULL) / 1000000ULL;
	while (usb_read_cntvct() - start < ticks) {
		__asm__ volatile ("yield");
	}
}

static inline uint64_t
usb_now_ms(void)
{
	uint64_t ns = 0;
	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / 1000000ULL;
}

static void
usb_delay_us(void *, uint32_t us)
{
	delay_for_interval(us, NSEC_PER_USEC);
}

/* ---- Global POD runtime state (zero __mod_init_func entries) ---- */

#define ANNIBALE_USB_PT_ARENA_PAGES 16U
#define ANNIBALE_USB_UCSI_RING_CAP  16U

struct usb_ucsi_rx_slot {
	uint32_t len;
	uint8_t  data[UCSI_GLINK_READ_RSP_SIZE];
};

class AnnibaleUsbNub;

static struct {
	uint32_t stage;
	uint32_t handoff_err;
	uint32_t owner_state;
	uint32_t d0_err;
	uint32_t smmu_audit_err;
	uint32_t smmu_arm_err;
	uint32_t ucsi_err;
	uint32_t vtable_err;
	uint32_t gsnpsid;
	uint32_t tcsr_dyn;
	uint32_t smmu_slot;
	uint32_t smmu_cb;
	uint32_t rx_nump;
	uint32_t pwrdn_scale;
	uint32_t conn_gen;
	uint32_t cable_changes;
	uint32_t irq_count;
	bool     classes_ready;
	bool     ucsi_allow_dev;
	bool     cable_published;
	bool     quiesced;

	struct annibale_usb_handoff_dt handoff;
	vm_offset_t wrapper_va;    /* 0x0a600000 + 0x100000 (DWC3 + QSCRATCH) */
	vm_offset_t tcsr_va;       /* 0x01fc6000 + 0x1000 */
	vm_offset_t eud_en_va;     /* 0x088e2000 + 0x1000 */
	vm_offset_t eud_det_va;    /* 0x0c278000 + 0x1000 */
	vm_offset_t smmu_va;       /* 0x15000000 + 0x100000 */

	/* SMMU Stage-1 identity page tables (carved from contiguous kernel pages). */
	IOBufferMemoryDescriptor *pt_pages[ANNIBALE_USB_PT_ARENA_PAGES];
	uint32_t pt_page_count;
	uint8_t *pt_arena_kva;
	uint64_t pt_arena_pa;
	uint32_t pt_arena_left;
	struct annibale_usb_identity_pt pt;
	struct annibale_usb_smmu_ctx smmu_ctx;

	/* Cloned 280-slot AppleUSBXDCI vtable & runtime-resolved C2/D2. */
	uintptr_t xdci_vtable[ANNIBALE_XDCI_VTABLE_TOTAL_WORDS];
	struct annibale_xdci_parent_slots xdci_parents;
	uintptr_t xdci_c2_va;
	uintptr_t xdci_d2_va;

	/* Live provider & controller pointers. */
	AnnibaleUsbNub *nub;
	IOService *xdci_svc;
	struct annibale_xdci_platform_state *xdci_ps;
	thread_call_t quiesce_call;

	/* Leaf-locked UCSI RX ring & state transition mutex (quiesce vs UCSI monitor). */
	lck_grp_t *ucsi_lck_grp;
	lck_mtx_t *ucsi_rx_lock;
	lck_mtx_t *state_lock;
	struct usb_ucsi_rx_slot ucsi_ring[ANNIBALE_USB_UCSI_RING_CAP];
	uint32_t ucsi_ring_head;
	uint32_t ucsi_ring_tail;
	uint32_t ucsi_ring_drops;
	uint32_t ucsi_wait_event;
	uint32_t ucsi_glink_gen;
	bool     ucsi_stop;
	struct annibale_ucsi_ctx ucsi_ctx;

	/* Cached R1 stop-test JSON report (survives proc_kmsgbuf wrap for s8-usb-stop-report.py). */
	char     r1_stop_json[768];
} gUsbRt;

#include "AnnibaleUsbBootGuard.inc"

/* ---- Status formatter hooked into kern.annibale.usbc_state ---- */

static void
annibale_usb_format_s8_status(char *buf, size_t cap)
{
	if (buf == NULL || cap == 0U) {
		return;
	}
	uint32_t own = gUsbRt.xdci_ps != NULL ? gUsbRt.xdci_ps->owner_state : gUsbRt.owner_state;
	uint32_t pon = gUsbRt.xdci_ps != NULL ? gUsbRt.xdci_ps->power_on_count : 0U;
	uint32_t poff = gUsbRt.xdci_ps != NULL ? gUsbRt.xdci_ps->power_off_count : 0U;
	int n = snprintf(buf, cap,
	    "s8 stage=%u ho=%u own=%u cls=%u gsnpsid=%#x tcsr=%#x smmu=%u/%u/%u "
	    "ucsi=%u/%u cable=%u irq=%u gen=%u chg=%u pwr=%u/%u pers=%u q=%u guard=%u",
	    gUsbRt.stage, gUsbRt.handoff_err, own, gUsbRt.classes_ready ? 1U : 0U,
	    gUsbRt.gsnpsid, gUsbRt.tcsr_dyn, gUsbRt.smmu_audit_err, gUsbRt.smmu_slot,
	    gUsbRt.smmu_cb, gUsbRt.ucsi_err, gUsbRt.ucsi_allow_dev ? 1U : 0U,
	    gUsbRt.cable_published ? 1U : 0U, gUsbRt.irq_count, gUsbRt.conn_gen,
	    gUsbRt.cable_changes, pon, poff,
	    annibale_usb_handoff_is_persistent(&gUsbRt.handoff) ? 1U : 0U,
	    gUsbRt.quiesced ? 1U : 0U, usb_boot_guard_state());
	if (n > 0 && (size_t)n < cap &&
	    gUsbRt.stage == USB_STAGE_R1_STOP_TEST && gUsbRt.r1_stop_json[0] != '\0') {
		(void)snprintf(buf + (size_t)n, cap - (size_t)n,
		    "\ns8_stop_report %s", gUsbRt.r1_stop_json);
	} else if (n > 0 && (size_t)n < cap &&
	    gUsbRt.stage == USB_STAGE_D1_DEVICE_HS && gUsbRt.wrapper_va != 0 && !gUsbRt.quiesced) {
		unsigned spi_en = 0U, spi_pend = 0U;
		(void)gic_v3_spi_state(ANNIBALE_USB_DWC3_INTID, &spi_en, &spi_pend);
		(void)snprintf(buf + (size_t)n, cap - (size_t)n,
		    "\ns8_dwc3 dcfg=%#x dctl=%#x dsts=%#x ev=%#x/%#x spi=%u/%u",
		    usb_mmio_rd32(gUsbRt.wrapper_va, DWC3_REG_DCFG),
		    usb_mmio_rd32(gUsbRt.wrapper_va, DWC3_REG_DCTL),
		    usb_mmio_rd32(gUsbRt.wrapper_va, DWC3_REG_DSTS),
		    usb_mmio_rd32(gUsbRt.wrapper_va, DWC3_REG_GEVNTSIZ(0)),
		    usb_mmio_rd32(gUsbRt.wrapper_va, DWC3_REG_GEVNTCOUNT(0)),
		    spi_en, spi_pend);
	}
}

/* ---- MMIO mapping & Apps SMMU helpers ---- */

static bool
usb_map_mmio_once(void)
{
	if (gUsbRt.wrapper_va == 0) {
		gUsbRt.wrapper_va = ml_io_map(ANNIBALE_USB_WRAPPER_PHYS, ANNIBALE_USB_WRAPPER_SIZE);
	}
	if (gUsbRt.tcsr_va == 0) {
		gUsbRt.tcsr_va = ml_io_map(ANNIBALE_USB_TCSR_DYN_PHYS, 0x1000);
	}
	if (gUsbRt.eud_en_va == 0) {
		gUsbRt.eud_en_va = ml_io_map(ANNIBALE_USB_EUD_ENABLE_PHYS, 0x1000);
	}
	if (gUsbRt.eud_det_va == 0) {
		gUsbRt.eud_det_va = ml_io_map(ANNIBALE_USB_EUD_DETECT_PHYS, 0x1000);
	}
	if (gUsbRt.smmu_va == 0) {
		gUsbRt.smmu_va = ml_io_map(0x15000000UL, ANNIBALE_USB_SMMU_REGION_SIZE);
	}
	return gUsbRt.wrapper_va != 0 && gUsbRt.tcsr_va != 0 && gUsbRt.smmu_va != 0;
}

static uint32_t usb_core_rd(void *, uint32_t off) { return usb_mmio_rd32(gUsbRt.wrapper_va, off); }
static void usb_core_wr(void *, uint32_t off, uint32_t v) { usb_mmio_wr32(gUsbRt.wrapper_va, off, v); }
static uint32_t usb_qscratch_rd(void *, uint32_t off)
{
	return usb_mmio_rd32(gUsbRt.wrapper_va, ANNIBALE_USB_QSCRATCH_OFF + off);
}
static void usb_qscratch_wr(void *, uint32_t off, uint32_t v)
{
	usb_mmio_wr32(gUsbRt.wrapper_va, ANNIBALE_USB_QSCRATCH_OFF + off, v);
}
static uint32_t usb_tcsr_rd(void *) { return usb_mmio_rd32(gUsbRt.tcsr_va, 0U); }
static uint64_t usb_now_tick_cb(void *) { return usb_read_cntvct(); }
static uint32_t usb_smmu_rd32(void *, uint32_t off) { return usb_mmio_rd32(gUsbRt.smmu_va, off); }
static void usb_smmu_wr32(void *, uint32_t off, uint32_t v) { usb_mmio_wr32(gUsbRt.smmu_va, off, v); }
static bool usb_smmu_bank_retained(void *, uint32_t cb) { return annibale_camera_smmu_bank_retained(cb); }

static bool
usb_pt_alloc_zero_4k(void *, uint64_t **out_kva, uint64_t *out_pa)
{
	if (gUsbRt.pt_arena_left == 0U) {
		if (gUsbRt.pt_page_count >= ANNIBALE_USB_PT_ARENA_PAGES) {
			return false;
		}
		IOBufferMemoryDescriptor *mem = IOBufferMemoryDescriptor::inTaskWithOptions(
		    kernel_task, kIODirectionInOut | kIOMemoryPhysicallyContiguous, PAGE_SIZE, PAGE_SIZE);
		if (mem == NULL) {
			return false;
		}
		uint8_t *kva = (uint8_t *)mem->getBytesNoCopy();
		uint64_t pa = mem->getPhysicalSegment(0, NULL);
		if (kva == NULL || pa == 0ULL || (pa & 0xfffULL) != 0ULL || pa >= ANNIBALE_USB_PT_MAX_PA) {
			mem->release();
			return false;
		}
		bzero(kva, PAGE_SIZE);
		CleanPoC_DcacheRegion((vm_offset_t)kva, PAGE_SIZE);
		gUsbRt.pt_pages[gUsbRt.pt_page_count++] = mem;
		gUsbRt.pt_arena_kva = kva;
		gUsbRt.pt_arena_pa = pa;
		gUsbRt.pt_arena_left = PAGE_SIZE;
	}
	*out_kva = (uint64_t *)(void *)gUsbRt.pt_arena_kva;
	*out_pa = gUsbRt.pt_arena_pa;
	gUsbRt.pt_arena_kva += ANNIBALE_USB_PT_PAGE_SIZE;
	gUsbRt.pt_arena_pa += ANNIBALE_USB_PT_PAGE_SIZE;
	gUsbRt.pt_arena_left -= ANNIBALE_USB_PT_PAGE_SIZE;
	return true;
}

static bool
usb_smmu_activate_identity_cb(void *)
{
	if (PE_state.bootArgs == NULL) {
		IOLog("annibale_usb: PE_state.bootArgs unavailable for SMMU identity window\n");
		return false;
	}
	const boot_args *ba = (const boot_args *)PE_state.bootArgs;
	uint64_t ram_start = ba->physBase;
	uint64_t ram_size = ba->memSize;

	struct annibale_usb_pt_alloc_ops aops = { usb_pt_alloc_zero_4k, NULL };
	int brc = annibale_usb_smmu_build_identity(ram_start, ram_size, &aops, &gUsbRt.pt);
	if (brc != USB_SMMU_OK) {
		gUsbRt.smmu_arm_err = (uint32_t)brc;
		IOLog("annibale_usb: identity PT build failed err=%d ram=[%#llx,+%#llx)\n",
		    brc, (unsigned long long)ram_start, (unsigned long long)ram_size);
		return false;
	}
	for (uint32_t i = 0; i < gUsbRt.pt.table_count; i++) {
		CleanPoC_DcacheRegion((vm_offset_t)gUsbRt.pt.tables[i].kva, ANNIBALE_USB_PT_PAGE_SIZE);
	}
	__builtin_arm_dsb(0xf);

	struct annibale_usb_smmu_ops sops = {
		usb_smmu_rd32, usb_smmu_wr32, usb_delay_us, usb_smmu_bank_retained, NULL
	};
	annibale_apps_smmu_lock();
	int arc = annibale_usb_smmu_arm(&gUsbRt.smmu_ctx, &gUsbRt.pt, &sops, /*dwc3_halted=*/true);
	annibale_apps_smmu_unlock();
	gUsbRt.smmu_arm_err = (uint32_t)arc;
	if (arc != USB_SMMU_OK) {
		IOLog("annibale_usb: Apps SMMU SID 0x40 arm failed err=%d\n", arc);
		return false;
	}
	gUsbRt.smmu_slot = gUsbRt.smmu_ctx.smr_slot;
	gUsbRt.smmu_cb = gUsbRt.smmu_ctx.cb_index;
	IOLog("annibale_usb: Apps SMMU SID 0x40 armed slot=%u cb=%u tables=%u l2=%u l3=%u ram=[%#llx,+%#llx)\n",
	    gUsbRt.smmu_slot, gUsbRt.smmu_cb, gUsbRt.pt.table_count, gUsbRt.pt.l2_blocks,
	    gUsbRt.pt.l3_pages, (unsigned long long)ram_start, (unsigned long long)ram_size);
	return true;
}

static void
usb_smmu_block_sid40_cb(void *)
{
	if (!gUsbRt.smmu_ctx.armed && gUsbRt.smmu_ctx.cb_index == 0U) {
		return;
	}
	struct annibale_usb_smmu_ops sops = {
		usb_smmu_rd32, usb_smmu_wr32, usb_delay_us, usb_smmu_bank_retained, NULL
	};
	annibale_apps_smmu_lock();
	if (annibale_usb_smmu_check_fault(&gUsbRt.smmu_ctx, &sops)) {
		IOLog("annibale_usb: SMMU SID 0x40 fault fsr=%#x far=%#llx fsynr0=%#x\n",
		    gUsbRt.smmu_ctx.last_fsr, (unsigned long long)gUsbRt.smmu_ctx.last_far,
		    gUsbRt.smmu_ctx.last_fsynr0);
	}
	annibale_usb_smmu_quiesce(&gUsbRt.smmu_ctx, &sops);
	annibale_apps_smmu_unlock();
}

/* ---- Stage D0: Strictly read-only DWC3 + SMMU SID 0x40 survey ---- */

static void
annibale_usb_run_d0_survey(void)
{
	if (!annibale_platform_is_annibale() || !usb_map_mmio_once()) {
		return;
	}
	struct annibale_xdci_plat_ops ro_ops;
	bzero(&ro_ops, sizeof(ro_ops));
	ro_ops.core_rd = usb_core_rd;
	ro_ops.qscratch_rd = usb_qscratch_rd;
	ro_ops.tcsr_rd = usb_tcsr_rd;
	ro_ops.now_tick = usb_now_tick_cb;

	struct annibale_dwc3_raw raw;
	annibale_xdci_sample_dwc3_raw(&ro_ops, 1U, &raw);
	raw.eud_enable = gUsbRt.eud_en_va != 0 ? usb_mmio_rd32(gUsbRt.eud_en_va, 0U) : 0U;
	raw.eud_detect = gUsbRt.eud_det_va != 0 ? usb_mmio_rd32(gUsbRt.eud_det_va, 0U) : 0U;

	struct annibale_dwc3_decoded dec;
	bzero(&dec, sizeof(dec));
	int drc = annibale_dwc3_decode_snapshot(&raw, &dec, true);
	gUsbRt.d0_err = (uint32_t)drc;
	gUsbRt.gsnpsid = raw.gsnpsid;
	gUsbRt.tcsr_dyn = raw.tcsr_dyn;
	gUsbRt.pwrdn_scale = dec.pwrdn_scale;
	gUsbRt.rx_nump = dec.rx_nump;

	/* Strictly read-only Apps SMMU SID 0x40 audit under annibale_apps_smmu_lock(). */
	struct annibale_smmu_snapshot *snap = (struct annibale_smmu_snapshot *)
	    IOMallocZeroData(sizeof(*snap));
	struct annibale_smmu_audit audit;
	bzero(&audit, sizeof(audit));
	int arc = SMMU_AUDIT_ERR_NULL;
	uint32_t smmu_idr0 = 0U, smmu_idr1 = 0U;
	if (snap != NULL) {
		annibale_apps_smmu_lock();
		snap->idr0 = usb_smmu_rd32(NULL, ANNIBALE_USB_SMMU_GR0_IDR0);
		snap->idr1 = usb_smmu_rd32(NULL, ANNIBALE_USB_SMMU_GR0_IDR1);
		smmu_idr0 = snap->idr0;
		smmu_idr1 = snap->idr1;
		uint32_t n_smr = (snap->idr0 != 0xffffffffU) ? (snap->idr0 & 0xffU) : 0U;
		uint32_t n_cb = (snap->idr1 != 0xffffffffU) ? (snap->idr1 & 0xffU) : 0U;
		uint32_t gr1 = (snap->idr1 & (1U << 31)) != 0U ? 0x10000U : 0x1000U;
		if (n_smr > ANNIBALE_SMMU_MAX_SLOTS) { n_smr = ANNIBALE_SMMU_MAX_SLOTS; }
		if (n_cb > ANNIBALE_SMMU_MAX_BANKS) { n_cb = ANNIBALE_SMMU_MAX_BANKS; }
		for (uint32_t i = 0; i < n_smr; i++) {
			snap->smr[i] = usb_smmu_rd32(NULL, ANNIBALE_USB_SMMU_GR0_SMR(i));
			snap->s2cr[i] = usb_smmu_rd32(NULL, ANNIBALE_USB_SMMU_GR0_S2CR(i));
		}
		for (uint32_t b = 0; b < n_cb; b++) {
			snap->cbar[b] = usb_smmu_rd32(NULL, gr1 + ANNIBALE_USB_SMMU_GR1_CBAR(b));
			snap->cba2r[b] = usb_smmu_rd32(NULL, gr1 + ANNIBALE_USB_SMMU_GR1_CBA2R(b));
			snap->bank_reserved[b] = annibale_camera_smmu_bank_retained(b);
		}
		annibale_apps_smmu_unlock();
		arc = annibale_dwc3_smmu_audit_sid40(snap, ANNIBALE_USB_SMMU_SID, &audit);
		IOFreeData(snap, sizeof(*snap));
	}
	gUsbRt.smmu_audit_err = (uint32_t)arc;
	gUsbRt.smmu_slot = audit.existing_route ? audit.matched_slot : audit.first_free_slot;
	gUsbRt.smmu_cb = audit.first_free_bank;

	IOLog("annibale_usb: D0 survey drc=%d gsnpsid=%#x tcsr=%#x prtcap=%u pwrdn=%u nump=%u "
	    "run=%u hlt=%u vbus=%u eud=%u smmu_arc=%d idr0=%#x idr1=%#x exist=%u slot=%u s2cr=%#x free_cb=%u/%u\n",
	    drc, raw.gsnpsid, raw.tcsr_dyn, dec.prtcap, dec.pwrdn_scale, dec.rx_nump,
	    dec.run_stop ? 1U : 0U, dec.devctrlhlt ? 1U : 0U, dec.vbus_valid ? 1U : 0U,
	    dec.eud_active ? 1U : 0U, arc, smmu_idr0, smmu_idr1, audit.existing_route ? 1U : 0U,
	    gUsbRt.smmu_slot, audit.matched_s2cr, audit.first_free_bank, audit.free_bank_count);
}

/* ---- AnnibaleUsbNub : IOService (zero file-scope __mod_init_func) ---- */

#include "AnnibaleUsbNub.inc"

/* ---- AppleUSBCableType resource & platform callbacks ---- */

static void
usb_publish_cable_resource(bool on_bus, uint32_t conn_gen)
{
	if (on_bus && (gUsbRt.quiesced || !gUsbRt.ucsi_allow_dev)) {
		return;
	}
	gUsbRt.conn_gen = conn_gen;
	if (on_bus) {
		OSString *val = OSString::withCString("USBHost");
		if (val != NULL) {
			IOService::publishResource("AppleUSBCableType", val);
			val->release();
			gUsbRt.cable_published = true;
			IOLog("annibale_usb: published AppleUSBCableType=USBHost (gen=%u)\n", conn_gen);
		}
	} else if (gUsbRt.cable_published) {
		IOService *res = IOService::getResourceService();
		if (res != NULL) {
			res->removeProperty("AppleUSBCableType");
		}
		gUsbRt.cable_published = false;
		IOLog("annibale_usb: revoked AppleUSBCableType (gen=%u)\n", conn_gen);
	}
}

static void *
usb_map_reg_window_cb(void *, uintptr_t *va_out)
{
	if (gUsbRt.nub == NULL || va_out == NULL) {
		return NULL;
	}
	IOMemoryMap *map = gUsbRt.nub->mapDeviceMemoryWithIndex(0, kIOMapInhibitCache);
	if (map == NULL) {
		return NULL;
	}
	uintptr_t va = (uintptr_t)map->getVirtualAddress();
	if (va == 0U) {
		map->release();
		return NULL;
	}
	*va_out = va;
	return (void *)map;
}

static void
usb_release_reg_map_cb(void *, void *map_obj)
{
	if (map_obj != NULL) {
		((IOMemoryMap *)map_obj)->release();
	}
}

static void
usb_irq_set_enabled_cb(void *, bool enable)
{
	if (gUsbRt.nub == NULL) {
		return;
	}
	if (enable) {
		(void)gUsbRt.nub->enableInterrupt(0);
	} else {
		(void)gUsbRt.nub->disableInterrupt(0);
	}
}

static void
usb_note_bus_state_cb(void *, bool on_bus, uint32_t conn_gen)
{
	usb_publish_cable_resource(on_bus, conn_gen);
}

/*
 * Exact 23G90 AppleUSBXDCIARM::cableChangeOccurred PM transition contract:
 *   - Connect:    changePowerStateTo(4) (kPowerStateOn) + powerOverrideOffPriv()
 *   - Disconnect: revoke AppleUSBCableType + changePowerStateToPriv(0) +
 *                 changePowerStateTo(0) + powerOverrideOnPriv()
 * All IOService PM methods asynchronously enqueue onto gIOPMWorkLoop without
 * invoking setPowerState inline, so calling under gUsbRt.state_lock is deadlock-free.
 */
static void
usb_notify_cable_change_cb(void *, bool allow_dev, uint32_t conn_gen)
{
	if (gUsbRt.quiesced || gUsbRt.xdci_svc == NULL) {
		return;
	}
	gUsbRt.cable_changes++;
	if (allow_dev) {
		IOLog("annibale_usb: UCSI cable connected (gen=%u) -> powering on XDCI\n", conn_gen);
		(void)gUsbRt.xdci_svc->changePowerStateTo(4UL);
		(void)gUsbRt.xdci_svc->powerOverrideOffPriv();
	} else {
		IOLog("annibale_usb: UCSI cable disconnected (gen=%u) -> powering off XDCI\n", conn_gen);
		usb_publish_cable_resource(false, conn_gen);
		(void)gUsbRt.xdci_svc->changePowerStateToPriv(0UL);
		(void)gUsbRt.xdci_svc->changePowerStateTo(0UL);
		(void)gUsbRt.xdci_svc->powerOverrideOnPriv();
	}
}

static void
usb_xdci_parent_d2_cb(void *self)
{
	if (gUsbRt.xdci_d2_va != 0U) {
		((void (*)(void *))gUsbRt.xdci_d2_va)(self);
	}
}

static void
usb_xdci_delete_self_cb(void *self)
{
	if (self != NULL) {
		AnnibaleUsbNub::freeRaw(self,
		    ANNIBALE_XDCI_INSTANCE_SIZE + sizeof(struct annibale_xdci_platform_state));
	}
}

/* ---- Lock-safe PMIC GLINK UCSI worker (owner 32779) ---- */

static void
usb_ucsi_rx_cb(const void *data, uint32_t len)
{
	if (data == NULL || len == 0U || len > UCSI_GLINK_READ_RSP_SIZE || gUsbRt.ucsi_rx_lock == NULL) {
		return;
	}
	lck_mtx_lock(gUsbRt.ucsi_rx_lock);
	uint32_t next = (gUsbRt.ucsi_ring_head + 1U) % ANNIBALE_USB_UCSI_RING_CAP;
	if (next != gUsbRt.ucsi_ring_tail) {
		gUsbRt.ucsi_ring[gUsbRt.ucsi_ring_head].len = len;
		memcpy(gUsbRt.ucsi_ring[gUsbRt.ucsi_ring_head].data, data, len);
		gUsbRt.ucsi_ring_head = next;
	} else {
		gUsbRt.ucsi_ring_drops++;
	}
	thread_wakeup((event_t)&gUsbRt.ucsi_wait_event);
	lck_mtx_unlock(gUsbRt.ucsi_rx_lock);
}

static bool
usb_ucsi_drain_rx(void)
{
	bool any = false;
	for (;;) {
		uint32_t len = 0U;
		uint8_t pkt[UCSI_GLINK_READ_RSP_SIZE];

		lck_mtx_lock(gUsbRt.ucsi_rx_lock);
		if (gUsbRt.ucsi_ring_tail != gUsbRt.ucsi_ring_head) {
			len = gUsbRt.ucsi_ring[gUsbRt.ucsi_ring_tail].len;
			memcpy(pkt, gUsbRt.ucsi_ring[gUsbRt.ucsi_ring_tail].data, len);
			gUsbRt.ucsi_ring_tail = (gUsbRt.ucsi_ring_tail + 1U) % ANNIBALE_USB_UCSI_RING_CAP;
		}
		lck_mtx_unlock(gUsbRt.ucsi_rx_lock);
		if (len == 0U) {
			break;
		}
		(void)annibale_ucsi_on_rx(&gUsbRt.ucsi_ctx, pkt, len);
		any = true;
	}
	return any;
}

static int
usb_ucsi_tx_op(void *, const uint8_t *buf, size_t len)
{
	/* Never holds ucsi_rx_lock or pmic_glink_lock across TX (inline RX poll safe). */
	return annibale_usbc_glink_send(buf, (uint32_t)len);
}

static uint64_t
usb_ucsi_now_ms_op(void *)
{
	return usb_now_ms();
}

static uint64_t
usb_ucsi_wait_step_op(void *, uint64_t wait_deadline_ms)
{
	if (usb_ucsi_drain_rx()) {
		return usb_now_ms();
	}
	uint64_t now = usb_now_ms();
	if (now >= wait_deadline_ms || gUsbRt.ucsi_stop) {
		return now;
	}
	uint64_t step_ms = wait_deadline_ms - now;
	if (step_ms > 50ULL) {
		step_ms = 50ULL;
	}
	uint64_t dl = 0;
	clock_interval_to_deadline((uint32_t)step_ms, kMillisecondScale, &dl);
	lck_mtx_lock(gUsbRt.ucsi_rx_lock);
	if (gUsbRt.ucsi_ring_tail == gUsbRt.ucsi_ring_head && !gUsbRt.ucsi_stop) {
		assert_wait_deadline((event_t)&gUsbRt.ucsi_wait_event, THREAD_UNINT, dl);
		lck_mtx_unlock(gUsbRt.ucsi_rx_lock);
		thread_block(THREAD_CONTINUE_NULL);
	} else {
		lck_mtx_unlock(gUsbRt.ucsi_rx_lock);
	}
	(void)usb_ucsi_drain_rx();
	return usb_now_ms();
}

static void
usb_ucsi_sync_partner_to_xdci(void)
{
	if (gUsbRt.state_lock != NULL) {
		lck_mtx_lock(gUsbRt.state_lock);
	}
	if (!gUsbRt.quiesced) {
		bool allow = annibale_ucsi_device_mode_ready(&gUsbRt.ucsi_ctx);
		usb_boot_guard_partner(gUsbRt.ucsi_ctx.conn_valid, gUsbRt.ucsi_ctx.conn.connected);
		__atomic_store_n(&gUsbRt.ucsi_allow_dev, allow, __ATOMIC_RELEASE);
		if (gUsbRt.xdci_ps != NULL) {
			struct annibale_ucsi_conn_status eff;
			if (gUsbRt.ucsi_ctx.conn_valid) {
				eff = gUsbRt.ucsi_ctx.conn;
				eff.allow_device_mode = allow;
			} else {
				bzero(&eff, sizeof(eff));
			}
			annibale_xdci_update_ucsi_role(gUsbRt.xdci_ps, &eff);
		}
	}
	if (gUsbRt.state_lock != NULL) {
		lck_mtx_unlock(gUsbRt.state_lock);
	}
}

static void
usb_ucsi_monitor_thread(void *, wait_result_t)
{
	thread_set_thread_name(current_thread(), "annibale-usb-ucsi");
	struct annibale_ucsi_ops uops = { usb_ucsi_tx_op, usb_ucsi_wait_step_op, usb_ucsi_now_ms_op, NULL };
	bool last_up = gUsbRt.ucsi_ctx.link_up;
	uint32_t last_gen = gUsbRt.ucsi_glink_gen;

	while (!gUsbRt.ucsi_stop && !gUsbRt.quiesced) {
		uint32_t gen = 0U;
		bool up = annibale_usbc_glink_ready(&gen);
		if (up != last_up || (up && gen != last_gen)) {
			last_up = up;
			last_gen = gen;
			gUsbRt.ucsi_glink_gen = up ? gen : 0U;
			annibale_ucsi_on_link_change(&gUsbRt.ucsi_ctx, up);
			usb_ucsi_sync_partner_to_xdci();
		}
		if (up && !gUsbRt.ucsi_ctx.ppm_ready && !gUsbRt.ucsi_ctx.faulted) {
			uint64_t dl = usb_now_ms() + 10000ULL;
			enum annibale_ucsi_sm_status rc = annibale_ucsi_ppm_init(&gUsbRt.ucsi_ctx, &uops, dl);
			gUsbRt.ucsi_err = (uint32_t)rc;
			IOLog("annibale_usb: UCSI ppm_init rc=%u ver=%#x nconn=%u conn=%u ptype=%u flg=%#x allow_dev=%u\n",
			    (unsigned)rc, (unsigned)gUsbRt.ucsi_ctx.ucsi_version,
			    (unsigned)gUsbRt.ucsi_ctx.num_connectors,
			    gUsbRt.ucsi_ctx.conn.connected ? 1U : 0U,
			    (unsigned)gUsbRt.ucsi_ctx.conn.partner_type,
			    (unsigned)gUsbRt.ucsi_ctx.conn.flags,
			    gUsbRt.ucsi_ctx.conn.allow_device_mode ? 1U : 0U);
			usb_ucsi_sync_partner_to_xdci();
		} else if (up && gUsbRt.ucsi_ctx.ppm_ready &&
		    (gUsbRt.ucsi_ctx.conn_change_pending || gUsbRt.ucsi_ctx.notify_seen)) {
			bool polled = false;
			uint8_t cidx = 0U;
			uint64_t dl = usb_now_ms() + 5000ULL;
			enum annibale_ucsi_sm_status rc = annibale_ucsi_service_idle_notify(
			    &gUsbRt.ucsi_ctx, &uops, dl, &polled, &cidx);
			gUsbRt.ucsi_err = (uint32_t)rc;
			if (polled) {
				IOLog("annibale_usb: UCSI conn[%u] rc=%u conn=%u ptype=%u flg=%#x allow_dev=%u gen=%u\n",
				    (unsigned)cidx, (unsigned)rc, gUsbRt.ucsi_ctx.conn.connected ? 1U : 0U,
				    (unsigned)gUsbRt.ucsi_ctx.conn.partner_type,
				    (unsigned)gUsbRt.ucsi_ctx.conn.flags,
				    gUsbRt.ucsi_ctx.conn.allow_device_mode ? 1U : 0U,
				    gUsbRt.ucsi_ctx.cable_gen);
				usb_ucsi_sync_partner_to_xdci();
			}
		}
		usb_boot_guard_observe();
		(void)usb_ucsi_wait_step_op(NULL, usb_now_ms() + 250ULL);
	}
	annibale_usbc_set_ucsi_rx(NULL);
	thread_terminate(current_thread());
}

/* ---- Pre-deadline clean quiesce (5 s before xnuloader hard reset) ---- */

/* IOUSBDeviceController::stop can commandSleep waiting for its teardown callout.
 * Enter the controller's gate after dropping state_lock and keep the loop alive
 * until runAction opens the gate again. */
static void
usb_stop_xdci(IOService *xdci, IOService *provider)
{
	IOWorkLoop *loop = xdci->getWorkLoop();
	if (loop == NULL) {
		IOLog("annibale_usb: XDCI stop missing controller work loop\n");
		return;
	}
	loop->retain();
	(void)loop->runAction([](OSObject *target, void *nub, void *, void *, void *) -> IOReturn {
		static_cast<IOService *>(target)->stop(static_cast<IOService *>(nub));
		return kIOReturnSuccess;
	}, xdci, provider);
	loop->release();
}

static void
annibale_usb_quiesce_worker(thread_call_param_t, thread_call_param_t)
{
	usb_boot_guard_finish(USB_BOOT_CANCELLED);
	IOService *xdci = NULL;
	AnnibaleUsbNub *nub = NULL;

	if (gUsbRt.state_lock != NULL) {
		lck_mtx_lock(gUsbRt.state_lock);
	}
	if (gUsbRt.quiesced) {
		if (gUsbRt.state_lock != NULL) {
			lck_mtx_unlock(gUsbRt.state_lock);
		}
		return;
	}
	gUsbRt.quiesced = true;
	gUsbRt.ucsi_stop = true;
	xdci = gUsbRt.xdci_svc;
	gUsbRt.xdci_svc = NULL;
	nub = gUsbRt.nub;
	if (gUsbRt.state_lock != NULL) {
		lck_mtx_unlock(gUsbRt.state_lock);
	}
	if (gUsbRt.ucsi_rx_lock != NULL) {
		lck_mtx_lock(gUsbRt.ucsi_rx_lock);
		thread_wakeup((event_t)&gUsbRt.ucsi_wait_event);
		lck_mtx_unlock(gUsbRt.ucsi_rx_lock);
	}
	annibale_usbc_set_ucsi_rx(NULL);
	usb_publish_cable_resource(false, gUsbRt.conn_gen);

	if (xdci != NULL && nub != NULL) {
		usb_stop_xdci(xdci, nub);
	}
	if (nub != NULL) {
		(void)nub->unregisterInterrupt(0);
	}
	if (gUsbRt.wrapper_va != 0) {
		usb_core_wr(NULL, DWC3_REG_DEVTEN, 0U);
		uint32_t dctl = usb_core_rd(NULL, DWC3_REG_DCTL);
		if (dctl != 0xffffffffU) {
			usb_core_wr(NULL, DWC3_REG_DCTL, dctl & ~DWC3_DCTL_RUN_STOP);
			for (unsigned i = 0; i < 100U; i++) {
				uint32_t dsts = usb_core_rd(NULL, DWC3_REG_DSTS);
				if (dsts != 0xffffffffU && (dsts & DWC3_DSTS_DEVCTRLHLT) != 0U) {
					break;
				}
				usb_delay_us(NULL, 100U);
			}
		}
		uint32_t siz = usb_core_rd(NULL, DWC3_REG_GEVNTSIZ(0));
		if (siz != 0xffffffffU) {
			usb_core_wr(NULL, DWC3_REG_GEVNTSIZ(0), siz | DWC3_GEVNTSIZ_INTMASK);
		}
	}
	usb_smmu_block_sid40_cb(NULL);
	gUsbRt.owner_state = USB_OWN_RESET_REQUIRED;
	IOLog("annibale_usb: quiesce complete (SID 0x40 faulted, DWC3 halted)\n");
}

static void
usb_schedule_pre_deadline_quiesce(const struct annibale_usb_handoff_dt *dt)
{
	if (annibale_usb_handoff_is_persistent(dt)) {
		IOLog("annibale_usb: persistent opt-in mode (no diagnostic reset deadline)\n");
		return;
	}
	uint64_t wait_ns = annibale_usb_quiesce_delay_ns(dt, usb_read_cntvct());
	gUsbRt.quiesce_call = thread_call_allocate(annibale_usb_quiesce_worker, NULL);
	if (gUsbRt.quiesce_call == NULL) {
		return;
	}
	uint64_t delta = 0;
	nanoseconds_to_absolutetime(wait_ns, &delta);
	thread_call_enter_delayed(gUsbRt.quiesce_call, mach_absolute_time() + delta);
	IOLog("annibale_usb: scheduled pre-deadline quiesce in %llu ms\n",
	    (unsigned long long)(wait_ns / 1000000ULL));
}

/* ---- Stage D3 kernel ownership, deep-sleep, link snapshot & return quiesce hooks ---- */

extern "C" bool annibale_usb_native_owned(void);
extern "C" bool annibale_usb_native_active(void);
extern "C" bool annibale_usb_native_link_state(bool *attached_out, uint32_t *link_out);
extern "C" void annibale_usb_graceful_quiesce(void);
extern "C" bool annibale_usb_return_quiesce(bool cpus_stopped);

extern "C" bool
annibale_usb_native_owned(void)
{
	uint32_t st = __atomic_load_n(&gUsbRt.stage, __ATOMIC_ACQUIRE);
	return st == USB_STAGE_D1_DEVICE_HS || st == USB_STAGE_R1_STOP_TEST;
}

extern "C" bool
annibale_usb_native_active(void)
{
	uint32_t st = __atomic_load_n(&gUsbRt.stage, __ATOMIC_ACQUIRE);
	if (st != USB_STAGE_D1_DEVICE_HS) {
		return false;
	}
	if (__atomic_load_n(&gUsbRt.quiesced, __ATOMIC_ACQUIRE)) {
		return false;
	}
	return __atomic_load_n(&gUsbRt.ucsi_allow_dev, __ATOMIC_ACQUIRE);
}

extern "C" bool
annibale_usb_native_link_state(bool *attached_out, uint32_t *link_out)
{
	if (!annibale_usb_native_owned()) {
		return false;
	}
	bool attached = annibale_usb_native_active();
	if (attached_out != NULL) {
		*attached_out = attached;
	}
	if (link_out != NULL) {
		*link_out = attached ? 0U : 0x0fU;
	}
	return true;
}

extern "C" void
annibale_usb_graceful_quiesce(void)
{
	if (!annibale_usb_native_owned()) {
		return;
	}
	annibale_usb_quiesce_worker(NULL, NULL);
}

extern "C" bool
annibale_usb_return_quiesce(bool cpus_stopped)
{
	if (!annibale_usb_native_owned()) {
		return true;
	}
	if (gUsbRt.quiesced && gUsbRt.owner_state == USB_OWN_RESET_REQUIRED) {
		return true;
	}
	gic_v3_spi_mask(ANNIBALE_USB_DWC3_INTID);
	bool halted = true;
	if (gUsbRt.wrapper_va != 0) {
		usb_core_wr(NULL, DWC3_REG_DEVTEN, 0U);
		uint32_t dctl = usb_core_rd(NULL, DWC3_REG_DCTL);
		if (dctl != 0xffffffffU) {
			usb_core_wr(NULL, DWC3_REG_DCTL, dctl & ~DWC3_DCTL_RUN_STOP);
		}
		halted = false;
		for (unsigned i = 0; i < 100U; i++) {
			uint32_t dsts = usb_core_rd(NULL, DWC3_REG_DSTS);
			if (dsts != 0xffffffffU && (dsts & DWC3_DSTS_DEVCTRLHLT) != 0U) {
				halted = true;
				break;
			}
			usb_spin_us_lockless(NULL, 100U);
		}
		uint32_t siz = usb_core_rd(NULL, DWC3_REG_GEVNTSIZ(0));
		if (siz != 0xffffffffU) {
			usb_core_wr(NULL, DWC3_REG_GEVNTSIZ(0), siz | DWC3_GEVNTSIZ_INTMASK);
		}
	}
	bool smmu_ok = true;
	if (gUsbRt.smmu_ctx.armed || gUsbRt.smmu_ctx.cb_index != 0U) {
		if (!cpus_stopped || gUsbRt.smmu_va == 0) {
			smmu_ok = false;
		} else {
			struct annibale_usb_smmu_ops sops = {
				usb_smmu_rd32, usb_smmu_wr32, usb_spin_us_lockless,
				usb_smmu_bank_retained, NULL
			};
			annibale_usb_smmu_quiesce(&gUsbRt.smmu_ctx, &sops);
		}
	}
	gUsbRt.quiesced = true;
	gUsbRt.owner_state = USB_OWN_RESET_REQUIRED;
	return halted && smmu_ok;
}

/* ---- Stage R1 (stop-test) & Stage D1 (device-hs) ---- */

static void
usb_init_plat_ops(struct annibale_xdci_plat_ops *ops)
{
	bzero(ops, sizeof(*ops));
	ops->core_rd = usb_core_rd;
	ops->core_wr = usb_core_wr;
	ops->qscratch_rd = usb_qscratch_rd;
	ops->qscratch_wr = usb_qscratch_wr;
	ops->tcsr_rd = usb_tcsr_rd;
	ops->now_tick = usb_now_tick_cb;
	ops->delay_us = usb_delay_us;
	ops->map_reg_window = usb_map_reg_window_cb;
	ops->release_reg_map = usb_release_reg_map_cb;
	ops->smmu_activate_identity = usb_smmu_activate_identity_cb;
	ops->smmu_block_sid40 = usb_smmu_block_sid40_cb;
	ops->irq_set_enabled = usb_irq_set_enabled_cb;
	ops->note_bus_state = usb_note_bus_state_cb;
	ops->notify_cable_change = usb_notify_cable_change_cb;
	ops->parent_d2 = usb_xdci_parent_d2_cb;
	ops->delete_self = usb_xdci_delete_self_cb;
}

static void
annibale_usb_run_r1_stop_test(const struct annibale_usb_handoff_dt *dt)
{
	if (!usb_map_mmio_once()) {
		IOLog("annibale_usb: R1 stop-test failed to map MMIO\n");
		return;
	}
	usb_schedule_pre_deadline_quiesce(dt);

	struct annibale_xdci_platform_state ps;
	bzero(&ps, sizeof(ps));
	ps.magic = ANNIBALE_XDCI_PLAT_MAGIC;
	ps.owner_state = USB_OWN_RELEASED;
	ps.ring_count = 1U;
	usb_init_plat_ops(&ps.ops);

	int rc = annibale_xdci_kernel_halt_and_prepare(&ps, /*enter_device_idle=*/false);
	gUsbRt.owner_state = ps.owner_state;
	gUsbRt.gsnpsid = ps.halt_before.gsnpsid;
	gUsbRt.tcsr_dyn = ps.halt_before.tcsr_dyn;
	gUsbRt.pwrdn_scale = ps.pwrdn_scale;
	gUsbRt.rx_nump = ps.rx_nump;

	uint64_t stop_status = (rc == DWC3_OK) ? 0ULL : ((1ULL << 63) | (uint64_t)(uint32_t)rc);
	gUsbRt.r1_stop_json[0] = '\0';
	if (annibale_usb_format_stop_report(stop_status, &ps.halt_before,
	    &ps.halt_after[0], &ps.halt_after[1], gUsbRt.r1_stop_json, sizeof(gUsbRt.r1_stop_json))) {
		IOLog("annibale_usb: S8_STOP_REPORT %s\n", gUsbRt.r1_stop_json);
	}
	IOLog("annibale_usb: R1 stop-test rc=%d owner=%u inst=%#llx (awaiting bounded reset)\n",
	    rc, ps.owner_state, (unsigned long long)dt->instance);
}

static bool
usb_register_subclass_metaclasses(void)
{
	const OSSymbol *sym = OSSymbol::withCString("AppleUSBXDCI");
	if (sym == NULL) {
		return false;
	}
	const OSMetaClass *xdciSuper = OSMetaClass::getMetaClassWithName(sym);
	sym->release();
	if (xdciSuper == NULL) {
		IOLog("annibale_usb: AppleUSBXDCI OSMetaClass missing before subclass registration\n");
		return false;
	}
	void *lh = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
	if (lh == NULL) {
		return false;
	}
	gUsbNubMetaPtr = new (gUsbNubMetaBuf) AnnibaleUsbNubMetaClass();
	gXdciMetaPtr = new (gXdciMetaBuf) AnnibaleDwc3XdciMetaClass(xdciSuper);
	bool ok = OSMetaClass::checkModLoad(lh);
	OSReturn post = OSMetaClass::postModLoad(lh);
	if (!ok || post != kOSReturnSuccess) {
		IOLog("annibale_usb: subclass postModLoad failed (ok=%u ret=%#x)\n", ok ? 1U : 0U, (unsigned)post);
		return false;
	}
	return true;
}

static void
annibale_usb_run_d1_device_hs(const struct annibale_usb_stamp *st,
    const struct annibale_usb_handoff_dt *dt)
{
	/* Design doc §6.3 #2: confirm no global IOMapper intercepts IODMACommand. */
	if (IOMapper::gSystem != NULL) {
		IOLog("annibale_usb: D1 aborted (global IOMapper::gSystem present)\n");
		return;
	}
	if (!usb_map_mmio_once()) {
		IOLog("annibale_usb: D1 failed to map MMIO\n");
		return;
	}
	usb_schedule_pre_deadline_quiesce(dt);

	/* 1. Resolve AppleUSBXDCI C2/D2 (4-way cross-verified) and clone 280-slot vtable. */
	struct annibale_xdci_overrides ov;
	annibale_xdci_fill_platform_overrides(&ov);
	int rrc = annibale_xdci_resolve_c2_d2(
	    (uintptr_t)annibale_usb_const_start, st->const_used, st->xdci_vtable_off,
	    (uintptr_t)annibale_usb_text_start, st->text_used,
	    &gUsbRt.xdci_c2_va, &gUsbRt.xdci_d2_va);
	int vrc = (rrc == XDCI_VT_OK) ? annibale_xdci_build_vtable(
	    (uintptr_t)annibale_usb_const_start, st->const_used, st->xdci_vtable_off,
	    (uintptr_t)&__cxa_pure_virtual, &ov, gUsbRt.xdci_vtable, &gUsbRt.xdci_parents) : rrc;
	gUsbRt.vtable_err = (uint32_t)vrc;
	if (vrc != XDCI_VT_OK) {
		IOLog("annibale_usb: D1 vtable/C2/D2 bridge failed err=%d\n", vrc);
		return;
	}

	/* 2. Register AnnibaleUsbNub and AnnibaleDwc3Xdci OSMetaClasses cleanly. */
	if (!usb_register_subclass_metaclasses()) {
		return;
	}

	/* 3. Halt firmware DWC3, arm Apps SMMU SID 0x40 identity map, and CSFTRST -> DEVICE_IDLE. */
	struct annibale_xdci_platform_state prep;
	bzero(&prep, sizeof(prep));
	prep.magic = ANNIBALE_XDCI_PLAT_MAGIC;
	prep.owner_state = USB_OWN_RELEASED;
	prep.ring_count = 1U;
	usb_init_plat_ops(&prep.ops);

	int hrc = annibale_xdci_kernel_halt_and_prepare(&prep, /*enter_device_idle=*/true);
	gUsbRt.owner_state = prep.owner_state;
	gUsbRt.gsnpsid = prep.halt_before.gsnpsid;
	gUsbRt.tcsr_dyn = prep.halt_before.tcsr_dyn;
	gUsbRt.pwrdn_scale = prep.pwrdn_scale;
	gUsbRt.rx_nump = prep.rx_nump;
	if (hrc != DWC3_OK) {
		IOLog("annibale_usb: D1 halt+SMMU+reset failed err=%d\n", hrc);
		return;
	}

	/* 4. Start UCSI RX bridge and run bounded initial PPM init before starting XDCI. */
	gUsbRt.ucsi_lck_grp = lck_grp_alloc_init("annibale-usb-ucsi", LCK_GRP_ATTR_NULL);
	gUsbRt.ucsi_rx_lock = lck_mtx_alloc_init(gUsbRt.ucsi_lck_grp, LCK_ATTR_NULL);
	__atomic_store_n(&gUsbRt.state_lock, lck_mtx_alloc_init(gUsbRt.ucsi_lck_grp, LCK_ATTR_NULL), __ATOMIC_RELEASE);
	annibale_ucsi_init(&gUsbRt.ucsi_ctx);
	annibale_usbc_set_ucsi_rx(usb_ucsi_rx_cb);

	uint64_t glink_wait_end = usb_now_ms() + 8000ULL;
	uint32_t glink_gen = 0U;
	while (!annibale_usbc_glink_ready(&glink_gen) && usb_now_ms() < glink_wait_end && !gUsbRt.quiesced) {
		delay_for_interval(50, NSEC_PER_MSEC);
	}
	if (annibale_usbc_glink_ready(&glink_gen)) {
		gUsbRt.ucsi_glink_gen = glink_gen;
		annibale_ucsi_on_link_change(&gUsbRt.ucsi_ctx, true);
		struct annibale_ucsi_ops uops = { usb_ucsi_tx_op, usb_ucsi_wait_step_op, usb_ucsi_now_ms_op, NULL };
		enum annibale_ucsi_sm_status urc = annibale_ucsi_ppm_init(&gUsbRt.ucsi_ctx, &uops, usb_now_ms() + 8000ULL);
		gUsbRt.ucsi_err = (uint32_t)urc;
		__atomic_store_n(&gUsbRt.ucsi_allow_dev, annibale_ucsi_device_mode_ready(&gUsbRt.ucsi_ctx), __ATOMIC_RELEASE);
		usb_boot_guard_partner(gUsbRt.ucsi_ctx.conn_valid, gUsbRt.ucsi_ctx.conn.connected);
		IOLog("annibale_usb: D1 initial UCSI rc=%u ver=%#x nconn=%u conn=%u ptype=%u flg=%#x allow_dev=%u\n",
		    (unsigned)urc, (unsigned)gUsbRt.ucsi_ctx.ucsi_version,
		    (unsigned)gUsbRt.ucsi_ctx.num_connectors,
		    gUsbRt.ucsi_ctx.conn.connected ? 1U : 0U,
		    (unsigned)gUsbRt.ucsi_ctx.conn.partner_type,
		    (unsigned)gUsbRt.ucsi_ctx.conn.flags,
		    gUsbRt.ucsi_allow_dev ? 1U : 0U);
	} else {
		IOLog("annibale_usb: D1 PMIC GLINK not yet up; UCSI monitor will arm on link-up\n");
	}

	/* 5. Create and publish AnnibaleUsbNub provider (§4.2). */
	AnnibaleUsbNub *nub = (AnnibaleUsbNub *)gUsbNubMetaPtr->alloc();
	if (nub == NULL || !nub->init(NULL) || !nub->configureBoardNub()) {
		IOLog("annibale_usb: D1 AnnibaleUsbNub allocation/config failed\n");
		OSSafeReleaseNULL(nub);
		return;
	}
	IOService *plat = IOService::getPlatform();
	if (plat == NULL || !nub->attach(plat)) {
		IOLog("annibale_usb: D1 AnnibaleUsbNub attach(platform) failed\n");
		nub->release();
		return;
	}
	nub->registerService();
	gUsbRt.nub = nub;

	/* 6. Explicitly instantiate AnnibaleDwc3Xdci via AppleUSBXDCI::C2 + cloned 280-slot vtable. */
	size_t total_sz = ANNIBALE_XDCI_INSTANCE_SIZE + sizeof(struct annibale_xdci_platform_state);
	void *xdci_mem = AnnibaleUsbNub::allocRaw(total_sz);
	if (xdci_mem == NULL) {
		IOLog("annibale_usb: D1 failed to allocate AnnibaleDwc3Xdci (%lu B)\n", (unsigned long)total_sz);
		return;
	}
	bzero(xdci_mem, total_sz);
	typedef void (*xdci_c2_fn_t)(void *self, const OSMetaClass *meta);
	((xdci_c2_fn_t)gUsbRt.xdci_c2_va)(xdci_mem, gXdciMetaPtr);
	uintptr_t vptr = (uintptr_t)&gUsbRt.xdci_vtable[ANNIBALE_XDCI_VTABLE_HDR_WORDS];
	memcpy(xdci_mem, &vptr, sizeof(vptr));

	struct annibale_xdci_platform_state *ps = annibale_xdci_plat_of(xdci_mem);
	*ps = prep;
	ps->meta_class = (void *)gXdciMetaPtr;
	ps->parents = gUsbRt.xdci_parents;
	if (gUsbRt.ucsi_ctx.conn_valid) {
		annibale_xdci_update_ucsi_role(ps, &gUsbRt.ucsi_ctx.conn);
	}
	gUsbRt.xdci_ps = ps;

	IOService *xdci = (IOService *)xdci_mem;
	if (!xdci->init(NULL) || !xdci->attach(nub)) {
		IOLog("annibale_usb: D1 AnnibaleDwc3Xdci init/attach failed\n");
		gUsbRt.xdci_ps = NULL;
		xdci->release();
		return;
	}

	/* 7. Start AppleUSBXDCI first (zero startup/quiesce race), then publish and launch UCSI monitor. */
	if (gUsbRt.quiesced) {
		gUsbRt.xdci_ps = NULL;
		return;
	}
	bool started = xdci->start(nub);
	IOLog("annibale_usb: D1 AnnibaleDwc3Xdci::start(nub) -> %u (owner=%u allow_dev=%u)\n",
	    started ? 1U : 0U, ps->owner_state, ps->ucsi_allow_device ? 1U : 0U);
	if (!started) {
		gUsbRt.xdci_ps = NULL;
		return;
	}
	lck_mtx_lock(gUsbRt.state_lock);
	if (gUsbRt.quiesced) {
		lck_mtx_unlock(gUsbRt.state_lock);
		usb_stop_xdci(xdci, nub);
		return;
	}
	gUsbRt.xdci_svc = xdci;
	if (!ps->ucsi_allow_device) {
		(void)xdci->changePowerStateToPriv(0UL);
		(void)xdci->changePowerStateTo(0UL);
		(void)xdci->powerOverrideOnPriv();
	}
	lck_mtx_unlock(gUsbRt.state_lock);
	thread_t ucsi_th = THREAD_NULL;
	if (kernel_thread_start(usb_ucsi_monitor_thread, NULL, &ucsi_th) == KERN_SUCCESS) {
		thread_deallocate(ucsi_th);
	}
}

#endif /* _IOKIT_ANNIBALE_USB_RUNTIME_INC */
