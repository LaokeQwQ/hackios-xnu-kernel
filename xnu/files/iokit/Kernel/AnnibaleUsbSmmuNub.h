/*
 * AnnibaleUsbSmmuNub: S8 §6.3 Apps SMMU (0x15000000) Stage-1 identity mapper for
 * USB3_0 SID 0x40 + §4.2 AnnibaleUsbNub provider, IRQ, and +0x430/+0x438 handoff contract.
 *
 * Pure C11 / C++17 header-only module (zero globals, zero __mod_init_func entries):
 *   Part A: ARMv8 3-level 39-bit 4 KiB-granule Stage-1 identity page table builder &
 *           walker mapping ONLY XNU's DRAM window [ram_start, ram_start + ram_size)
 *           (2 MiB L2 blocks for aligned interior + 4 KiB L3 pages for edges, Normal
 *           WB-RWA, Inner Shareable, AP_UNPRIV, UXN+PXN). Everything outside (xnuloader,
 *           UEFI firmware event ring / TRBs, TZ, ADSP, MMIO) stays UNMAPPED and faults.
 *   Part B: Gunyah-safe Apps SMMU SID 0x40 programmer matching annibale_iris_hw.c
 *           (skips banks - 1 bypass bank, active S2CR CBs, retained camera CB, and
 *           Stage-1+2 banks; probes CBAR VMID readback; requires dwc3_halted == true;
 *           fails closed to S2CR_FAULT on translation fault or quiesce).
 *   Part C: AnnibaleUsbNub provider validation (device memory index 0 == 0x0a60c000+0x1000,
 *           exact 5-property contract, single-source-0 level IRQ lifecycle, single-owner
 *           +0x430/+0x438 IOMemoryMap handoff to AppleUSBXDCI).
 */
#ifndef _ANNIBALE_USB_SMMU_NUB_H_
#define _ANNIBALE_USB_SMMU_NUB_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "AnnibaleUsbDwc3Hw.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---- Part A & B: Apps SMMU (0x15000000) constants matching annibale_iris_hw.c ---- */

#define ANNIBALE_USB_SMMU_REGION_SIZE       0x00100000U /* 1 MiB at 0x15000000 */
#define ANNIBALE_USB_SMMU_GR0_IDR0          0x0020U
#define ANNIBALE_USB_SMMU_GR0_IDR1          0x0024U
#define ANNIBALE_USB_SMMU_GR0_SMR(n)        (0x0800U + 4U * (n))
#define ANNIBALE_USB_SMMU_GR0_S2CR(n)       (0x0c00U + 4U * (n))

#define ANNIBALE_USB_SMMU_GR1_CBAR(n)       (0x0000U + 4U * (n))
#define ANNIBALE_USB_SMMU_GR1_CBA2R(n)      (0x0800U + 4U * (n))

#define ANNIBALE_USB_SMMU_CB_SCTLR          0x0000U
#define ANNIBALE_USB_SMMU_CB_TTBR0          0x0020U
#define ANNIBALE_USB_SMMU_CB_TTBR1          0x0028U
#define ANNIBALE_USB_SMMU_CB_TCR            0x0030U
#define ANNIBALE_USB_SMMU_CB_TCR2           0x0010U
#define ANNIBALE_USB_SMMU_CB_MAIR0          0x0038U
#define ANNIBALE_USB_SMMU_CB_MAIR1          0x003cU
#define ANNIBALE_USB_SMMU_CB_FSR            0x0058U
#define ANNIBALE_USB_SMMU_CB_FAR_LO         0x0060U
#define ANNIBALE_USB_SMMU_CB_FAR_HI         0x0064U
#define ANNIBALE_USB_SMMU_CB_FSYNR0         0x0068U
#define ANNIBALE_USB_SMMU_CB_TLBIASID       0x0610U
#define ANNIBALE_USB_SMMU_CB_TLBSYNC        0x07f0U
#define ANNIBALE_USB_SMMU_CB_TLBSTATUS      0x07f4U

/* Verified Gunyah / SM8750 Stage-1 context encodings (annibale_iris_hw.c:457-545). */
#define ANNIBALE_USB_SMMU_CBAR_S1_BYPASS    ((1U << 16) | (0xfU << 12) | (3U << 8))
#define ANNIBALE_USB_SMMU_CBA2R_VA64        1U
#define ANNIBALE_USB_SMMU_TCR2_36B_ASID16   0x00038011U
#define ANNIBALE_USB_SMMU_TCR_39B_4K_WBISH  0x00803519U
#define ANNIBALE_USB_SMMU_MAIR0_STD         0xf404ff44U /* idx0=NC, idx1=WB-RWA, idx2=Dev */
#define ANNIBALE_USB_SMMU_SCTLR_EN          0x00000027U /* M | TRE | AFE | CFIE */
#define ANNIBALE_USB_SMMU_FSR_CLEAR_MASK    0xc00001feU
#define ANNIBALE_USB_SMMU_FSR_FAULT_MASK    0x800001feU
#define ANNIBALE_USB_SMMU_S2CR_FAULT        ((2U << 16) | (3U << 8))
#define ANNIBALE_USB_SMMU_S2CR_TRANS(cb)    ((3U << 8) | ((cb) & 0xffU))
#define ANNIBALE_USB_SMMU_SMR_VALID         (1U << 31)
#define ANNIBALE_USB_SMMU_TLBSYNC_ITERS     2000U

/* ARMv8 4 KiB-granule 39-bit Stage-1 identity page table descriptors. */
#define ANNIBALE_USB_PT_PAGE_SIZE           0x1000ULL
#define ANNIBALE_USB_PT_BLOCK_2M            0x200000ULL
#define ANNIBALE_USB_PT_DRAM_MIN_PA         0x80000000ULL
#define ANNIBALE_USB_PT_MAX_PA              (1ULL << 36) /* 64 GiB (TCR2 PASize=1) */
#define ANNIBALE_USB_PTE_ADDR_MASK          0x0000fffffffff000ULL
#define ANNIBALE_USB_PTE_TABLE              0x3ULL
#define ANNIBALE_USB_PTE_BLOCK_TYPE         0x1ULL
#define ANNIBALE_USB_PTE_PAGE_TYPE          0x3ULL
/* AttrIdx=1 (WB-RWA), AP_UNPRIV (bit 6), ISH (3<<8), AF (1<<10), nG (1<<11), UXN|PXN (3<<53). */
#define ANNIBALE_USB_PTE_ATTR_WB_XN         ((1ULL << 2) | (1ULL << 6) | (3ULL << 8) | \
                                             (1ULL << 10) | (1ULL << 11) | (3ULL << 53))
#define ANNIBALE_USB_PTE_L2_BLOCK_WB        (ANNIBALE_USB_PTE_BLOCK_TYPE | ANNIBALE_USB_PTE_ATTR_WB_XN)
#define ANNIBALE_USB_PTE_L3_PAGE_WB         (ANNIBALE_USB_PTE_PAGE_TYPE  | ANNIBALE_USB_PTE_ATTR_WB_XN)

#define ANNIBALE_USB_PT_MAX_TABLES          64U /* 1 L1 + up to 16 L2 + edge L3s <= 256 KiB */

enum annibale_usb_smmu_err {
	USB_SMMU_OK                     = 0,
	USB_SMMU_ERR_ARG                = 1,
	USB_SMMU_ERR_RANGE              = 2,
	USB_SMMU_ERR_ALLOC              = 3,
	USB_SMMU_ERR_NOT_HALTED         = 4,
	USB_SMMU_ERR_BAD_IDR            = 5,
	USB_SMMU_ERR_DUP_SMR            = 6,
	USB_SMMU_ERR_NO_SMR             = 7,
	USB_SMMU_ERR_NO_CB              = 8,
	USB_SMMU_ERR_SMR_REJECTED       = 9,
	USB_SMMU_ERR_TLBSYNC_TIMEOUT    = 10,
	USB_SMMU_ERR_SELF_WALK          = 11,
};

struct annibale_usb_pt_page {
	uint64_t *kva;
	uint64_t  pa;
};

struct annibale_usb_pt_alloc_ops {
	bool (*alloc_zero_4k)(void *opaque, uint64_t **out_kva, uint64_t *out_pa);
	void *opaque;
};

struct annibale_usb_identity_pt {
	uint64_t ram_start;
	uint64_t ram_size;
	uint64_t l1_pa;
	uint64_t *l1_kva;
	uint32_t table_count;
	uint32_t l2_blocks;
	uint32_t l3_pages;
	struct annibale_usb_pt_page tables[ANNIBALE_USB_PT_MAX_TABLES];
};

static inline uint64_t *
annibale_usb_pt_pa_to_kva(const struct annibale_usb_identity_pt *pt, uint64_t pa)
{
	uint64_t aligned = pa & ANNIBALE_USB_PTE_ADDR_MASK;
	for (uint32_t i = 0U; i < pt->table_count; i++) {
		if (pt->tables[i].pa == aligned) {
			return pt->tables[i].kva;
		}
	}
	return NULL;
}

static inline bool
annibale_usb_pt_alloc_table(struct annibale_usb_identity_pt *pt,
    const struct annibale_usb_pt_alloc_ops *ops, uint64_t **out_kva, uint64_t *out_pa)
{
	if (pt->table_count >= ANNIBALE_USB_PT_MAX_TABLES) {
		return false;
	}
	uint64_t *kva = NULL;
	uint64_t pa = 0ULL;
	if (!ops->alloc_zero_4k(ops->opaque, &kva, &pa)) {
		return false;
	}
	if (kva == NULL || (pa & 0xfffULL) != 0ULL || pa >= ANNIBALE_USB_PT_MAX_PA) {
		return false;
	}
	pt->tables[pt->table_count].kva = kva;
	pt->tables[pt->table_count].pa = pa;
	pt->table_count++;
	*out_kva = kva;
	*out_pa = pa;
	return true;
}

/* Software page-table walker proving exact IOVA == PA inside RAM and FAULT outside. */
static inline bool
annibale_usb_smmu_pt_walk(const struct annibale_usb_identity_pt *pt, uint64_t iova,
    uint64_t *out_pa, bool *out_is_2m_block)
{
	if (pt == NULL || pt->l1_kva == NULL || iova >= (1ULL << 39)) {
		return false;
	}
	uint32_t l1_idx = (uint32_t)((iova >> 30) & 0x1ffULL);
	uint64_t l1e = pt->l1_kva[l1_idx];
	if ((l1e & 0x3ULL) != ANNIBALE_USB_PTE_TABLE) {
		return false;
	}
	uint64_t *l2 = annibale_usb_pt_pa_to_kva(pt, l1e);
	if (l2 == NULL) {
		return false;
	}
	uint32_t l2_idx = (uint32_t)((iova >> 21) & 0x1ffULL);
	uint64_t l2e = l2[l2_idx];
	if ((l2e & 0x3ULL) == ANNIBALE_USB_PTE_BLOCK_TYPE) {
		if ((l2e & ANNIBALE_USB_PTE_ATTR_WB_XN) != ANNIBALE_USB_PTE_ATTR_WB_XN) {
			return false;
		}
		uint64_t pa = (l2e & 0x0000ffffffe00000ULL) | (iova & 0x1fffffULL);
		if (out_pa != NULL) {
			*out_pa = pa;
		}
		if (out_is_2m_block != NULL) {
			*out_is_2m_block = true;
		}
		return true;
	}
	if ((l2e & 0x3ULL) != ANNIBALE_USB_PTE_TABLE) {
		return false;
	}
	uint64_t *l3 = annibale_usb_pt_pa_to_kva(pt, l2e);
	if (l3 == NULL) {
		return false;
	}
	uint32_t l3_idx = (uint32_t)((iova >> 12) & 0x1ffULL);
	uint64_t l3e = l3[l3_idx];
	if ((l3e & 0x3ULL) != ANNIBALE_USB_PTE_PAGE_TYPE ||
	    (l3e & ANNIBALE_USB_PTE_ATTR_WB_XN) != ANNIBALE_USB_PTE_ATTR_WB_XN) {
		return false;
	}
	uint64_t pa = (l3e & ANNIBALE_USB_PTE_ADDR_MASK) | (iova & 0xfffULL);
	if (out_pa != NULL) {
		*out_pa = pa;
	}
	if (out_is_2m_block != NULL) {
		*out_is_2m_block = false;
	}
	return true;
}

/*
 * Build a 3-level 39-bit identity table covering strictly [ram_start, ram_start + ram_size).
 * Uses 2 MiB L2 blocks wherever aligned, and 4 KiB L3 pages for unaligned edges.
 */
static inline int
annibale_usb_smmu_build_identity(uint64_t ram_start, uint64_t ram_size,
    const struct annibale_usb_pt_alloc_ops *ops, struct annibale_usb_identity_pt *pt)
{
	if (ops == NULL || ops->alloc_zero_4k == NULL || pt == NULL) {
		return USB_SMMU_ERR_ARG;
	}
	if (ram_size == 0ULL || (ram_start & 0xfffULL) != 0ULL || (ram_size & 0xfffULL) != 0ULL ||
	    ram_start < ANNIBALE_USB_PT_DRAM_MIN_PA ||
	    ram_size > ANNIBALE_USB_PT_MAX_PA - ram_start) {
		return USB_SMMU_ERR_RANGE;
	}

	memset(pt, 0, sizeof(*pt));
	pt->ram_start = ram_start;
	pt->ram_size = ram_size;
	if (!annibale_usb_pt_alloc_table(pt, ops, &pt->l1_kva, &pt->l1_pa)) {
		return USB_SMMU_ERR_ALLOC;
	}

	uint64_t cur = ram_start;
	uint64_t end = ram_start + ram_size;
	while (cur < end) {
		uint32_t l1_idx = (uint32_t)((cur >> 30) & 0x1ffULL);
		uint64_t *l2 = NULL;
		if ((pt->l1_kva[l1_idx] & 0x3ULL) == 0ULL) {
			uint64_t l2_pa = 0ULL;
			if (!annibale_usb_pt_alloc_table(pt, ops, &l2, &l2_pa)) {
				return USB_SMMU_ERR_ALLOC;
			}
			pt->l1_kva[l1_idx] = (l2_pa & ANNIBALE_USB_PTE_ADDR_MASK) | ANNIBALE_USB_PTE_TABLE;
		} else {
			l2 = annibale_usb_pt_pa_to_kva(pt, pt->l1_kva[l1_idx]);
			if (l2 == NULL) {
				return USB_SMMU_ERR_ALLOC;
			}
		}

		uint32_t l2_idx = (uint32_t)((cur >> 21) & 0x1ffULL);
		if ((cur & (ANNIBALE_USB_PT_BLOCK_2M - 1ULL)) == 0ULL &&
		    (end - cur) >= ANNIBALE_USB_PT_BLOCK_2M &&
		    (l2[l2_idx] & 0x3ULL) == 0ULL) {
			l2[l2_idx] = (cur & 0x0000ffffffe00000ULL) | ANNIBALE_USB_PTE_L2_BLOCK_WB;
			pt->l2_blocks++;
			cur += ANNIBALE_USB_PT_BLOCK_2M;
			continue;
		}

		uint64_t *l3 = NULL;
		if ((l2[l2_idx] & 0x3ULL) == 0ULL) {
			uint64_t l3_pa = 0ULL;
			if (!annibale_usb_pt_alloc_table(pt, ops, &l3, &l3_pa)) {
				return USB_SMMU_ERR_ALLOC;
			}
			l2[l2_idx] = (l3_pa & ANNIBALE_USB_PTE_ADDR_MASK) | ANNIBALE_USB_PTE_TABLE;
		} else {
			l3 = annibale_usb_pt_pa_to_kva(pt, l2[l2_idx]);
			if (l3 == NULL) {
				return USB_SMMU_ERR_ALLOC;
			}
		}

		uint32_t l3_idx = (uint32_t)((cur >> 12) & 0x1ffULL);
		l3[l3_idx] = (cur & ANNIBALE_USB_PTE_ADDR_MASK) | ANNIBALE_USB_PTE_L3_PAGE_WB;
		pt->l3_pages++;
		cur += ANNIBALE_USB_PT_PAGE_SIZE;
	}

	/* Self-verify boundary invariants: start/last page identity-mapped, start-4K & end unmapped. */
	uint64_t pa = 0ULL;
	if (!annibale_usb_smmu_pt_walk(pt, ram_start, &pa, NULL) || pa != ram_start ||
	    !annibale_usb_smmu_pt_walk(pt, end - ANNIBALE_USB_PT_PAGE_SIZE, &pa, NULL) ||
	    pa != end - ANNIBALE_USB_PT_PAGE_SIZE ||
	    annibale_usb_smmu_pt_walk(pt, ram_start - ANNIBALE_USB_PT_PAGE_SIZE, NULL, NULL) ||
	    annibale_usb_smmu_pt_walk(pt, end, NULL, NULL) ||
	    annibale_usb_smmu_pt_walk(pt, 0x0a60c000ULL, NULL, NULL)) {
		return USB_SMMU_ERR_SELF_WALK;
	}
	return USB_SMMU_OK;
}

struct annibale_usb_smmu_ops {
	uint32_t (*rd32)(void *opaque, uint32_t off);
	void     (*wr32)(void *opaque, uint32_t off, uint32_t val);
	void     (*delay_us)(void *opaque, uint32_t us);
	bool     (*is_bank_retained)(void *opaque, uint32_t cb);
	void     *opaque;
};

struct annibale_usb_smmu_ctx {
	bool     armed;
	bool     faulted;
	uint32_t page_size;
	uint32_t num_pages;
	uint32_t num_smrs;
	uint32_t num_cbs;
	uint32_t smr_slot;
	uint32_t cb_index;
	uint32_t saved_smr;
	uint32_t saved_s2cr;
	uint32_t last_fsr;
	uint64_t last_far;
	uint32_t last_fsynr0;
};

static inline bool
annibale_usb_smmu_tlb_sync(const struct annibale_usb_smmu_ops *ops, uint32_t cb_off, uint32_t cb)
{
	ops->wr32(ops->opaque, cb_off + ANNIBALE_USB_SMMU_CB_TLBIASID, cb);
	ops->wr32(ops->opaque, cb_off + ANNIBALE_USB_SMMU_CB_TLBSYNC, 0U);
	for (uint32_t i = 0U; i < ANNIBALE_USB_SMMU_TLBSYNC_ITERS; i++) {
		if ((ops->rd32(ops->opaque, cb_off + ANNIBALE_USB_SMMU_CB_TLBSTATUS) & 1U) == 0U) {
			return true;
		}
		if (ops->delay_us != NULL) {
			ops->delay_us(ops->opaque, 2U);
		}
	}
	return false;
}

/*
 * Program Apps SMMU (0x15000000) Stage-1 identity context for USB3_0 SID 0x40.
 * Caller must hold annibale_apps_smmu_lock() and pass dwc3_halted == true.
 */
static inline int
annibale_usb_smmu_arm(struct annibale_usb_smmu_ctx *ctx,
    const struct annibale_usb_identity_pt *pt,
    const struct annibale_usb_smmu_ops *ops, bool dwc3_halted)
{
	if (ctx == NULL || pt == NULL || ops == NULL || ops->rd32 == NULL || ops->wr32 == NULL) {
		return USB_SMMU_ERR_ARG;
	}
	if (!dwc3_halted) {
		return USB_SMMU_ERR_NOT_HALTED;
	}
	if (pt->l1_pa == 0ULL || (pt->l1_pa & 0xfffULL) != 0ULL) {
		return USB_SMMU_ERR_ARG;
	}
	memset(ctx, 0, sizeof(*ctx));

	uint32_t idr0 = ops->rd32(ops->opaque, ANNIBALE_USB_SMMU_GR0_IDR0);
	uint32_t idr1 = ops->rd32(ops->opaque, ANNIBALE_USB_SMMU_GR0_IDR1);
	if (idr0 == 0xffffffffU || idr1 == 0xffffffffU) {
		return USB_SMMU_ERR_BAD_IDR;
	}
	uint32_t num_smrs = idr0 & 0xffU;
	uint32_t num_cbs = idr1 & 0xffU;
	uint32_t first_s1 = (idr1 >> 16) & 0xffU;
	uint32_t page_size = (idr1 & (1U << 31)) != 0U ? 0x10000U : 0x1000U;
	uint32_t num_pages = 1U << (((idr1 >> 28) & 0x7U) + 1U);
	if (num_smrs == 0U || num_smrs > 128U || num_cbs < 4U || num_cbs > 128U ||
	    first_s1 >= num_cbs) {
		return USB_SMMU_ERR_BAD_IDR;
	}
	ctx->page_size = page_size;
	ctx->num_pages = num_pages;
	ctx->num_smrs = num_smrs;
	ctx->num_cbs = num_cbs;

	/* Locate SID 0x40 SMR (reject duplicates or masked matches) and collect ALL TYPE_TRANS CBs. */
	int smr_usb = -1;
	int smr_free = -1;
	uint64_t used_cbs[2] = { 0ULL, 0ULL };
	for (uint32_t i = 0U; i < num_smrs; i++) {
		uint32_t smr = ops->rd32(ops->opaque, ANNIBALE_USB_SMMU_GR0_SMR(i));
		uint32_t s2cr = ops->rd32(ops->opaque, ANNIBALE_USB_SMMU_GR0_S2CR(i));
		if (smr == 0xffffffffU || s2cr == 0xffffffffU) {
			return USB_SMMU_ERR_BAD_IDR;
		}
		if ((smr & ANNIBALE_USB_SMMU_SMR_VALID) == 0U) {
			if (smr_free < 0) {
				smr_free = (int)i;
			}
			/* S8 §6.3 #2: even when SMR is invalid, TYPE_TRANS S2CR reserves its CB. */
			if (((s2cr >> 16) & 0x3U) == 0U) {
				uint32_t cb_idx = s2cr & 0x7fU;
				used_cbs[cb_idx >> 6] |= (1ULL << (cb_idx & 63U));
			}
			continue;
		}
		uint32_t sid = smr & 0x7fffU;
		uint32_t mask = (smr >> 16) & 0x7fffU;
		bool matches_usb = ((sid ^ ANNIBALE_USB_SMMU_SID) & ~mask) == 0U;
		if (matches_usb) {
			if (smr_usb >= 0 || mask != 0U) {
				return USB_SMMU_ERR_DUP_SMR;
			}
			smr_usb = (int)i;
			ctx->saved_smr = smr;
			ctx->saved_s2cr = s2cr;
		} else if (((s2cr >> 16) & 0x3U) == 0U) {
			uint32_t cb_idx = s2cr & 0x7fU;
			used_cbs[cb_idx >> 6] |= (1ULL << (cb_idx & 63U));
		}
	}
	int slot = (smr_usb >= 0) ? smr_usb : smr_free;
	if (slot < 0) {
		return USB_SMMU_ERR_NO_SMR;
	}

	/* Select an unused HLOS Stage-1 CB scanning downward from num_cbs - 2 to 2 without clobbering active banks. */
	uint32_t gr1_off = page_size;
	int chosen_cb = -1;
	for (uint32_t idx = num_cbs - 1U; idx > 1U; idx--) {
		uint32_t cb = idx - 1U;
		if (cb < first_s1 || cb >= 128U ||
		    (used_cbs[cb >> 6] & (1ULL << (cb & 63U))) != 0ULL) {
			continue;
		}
		if (ops->is_bank_retained != NULL && ops->is_bank_retained(ops->opaque, cb)) {
			continue;
		}
		if ((uint64_t)(num_pages + cb + 1U) * (uint64_t)page_size > (uint64_t)ANNIBALE_USB_SMMU_REGION_SIZE) {
			continue;
		}
		uint32_t old_cbar = ops->rd32(ops->opaque, gr1_off + ANNIBALE_USB_SMMU_GR1_CBAR(cb));
		uint32_t old_cba2r = ops->rd32(ops->opaque, gr1_off + ANNIBALE_USB_SMMU_GR1_CBA2R(cb));
		if (old_cbar == 0xffffffffU || old_cba2r == 0xffffffffU ||
		    (old_cbar & 0x20000U) != 0U) {
			continue;
		}
		uint32_t cb_off = (num_pages + cb) * page_size;
		if ((old_cbar & 0x30000U) == 0x10000U) {
			/* Already Stage-1: inspect SCTLR BEFORE writing CBAR so an active bank is never clobbered. */
			uint32_t sctlr = ops->rd32(ops->opaque, cb_off + ANNIBALE_USB_SMMU_CB_SCTLR);
			if (sctlr == 0xffffffffU || (sctlr & 1U) != 0U || old_cba2r != 0U) {
				continue;
			}
		}
		ops->wr32(ops->opaque, gr1_off + ANNIBALE_USB_SMMU_GR1_CBAR(cb),
		    ANNIBALE_USB_SMMU_CBAR_S1_BYPASS);
		uint32_t cbar = ops->rd32(ops->opaque, gr1_off + ANNIBALE_USB_SMMU_GR1_CBAR(cb));
		if (cbar == 0xffffffffU || (cbar & 0x30000U) != 0x10000U) {
			continue;
		}
		uint32_t sctlr = ops->rd32(ops->opaque, cb_off + ANNIBALE_USB_SMMU_CB_SCTLR);
		if (sctlr != 0xffffffffU && (sctlr & 1U) == 0U) {
			chosen_cb = (int)cb;
			break;
		}
		/* Unexpected active SCTLR after probing a reset bank: restore old_cbar before skipping. */
		ops->wr32(ops->opaque, gr1_off + ANNIBALE_USB_SMMU_GR1_CBAR(cb), old_cbar);
	}
	if (chosen_cb < 0) {
		return USB_SMMU_ERR_NO_CB;
	}

	uint32_t cb = (uint32_t)chosen_cb;
	uint32_t cb_off = (num_pages + cb) * page_size;
	uint32_t smr_val = ANNIBALE_USB_SMMU_SMR_VALID | ANNIBALE_USB_SMMU_SID;

	ctx->smr_slot = (uint32_t)slot;
	ctx->cb_index = cb;

	/* Fence SID 0x40 to FAULT first so no stale firmware DMA can slip through setup. */
	ops->wr32(ops->opaque, ANNIBALE_USB_SMMU_GR0_S2CR(ctx->smr_slot), ANNIBALE_USB_SMMU_S2CR_FAULT);
	ops->wr32(ops->opaque, ANNIBALE_USB_SMMU_GR0_SMR(ctx->smr_slot), smr_val);
	if (ops->rd32(ops->opaque, ANNIBALE_USB_SMMU_GR0_SMR(ctx->smr_slot)) != smr_val) {
		return USB_SMMU_ERR_SMR_REJECTED;
	}

	ops->wr32(ops->opaque, cb_off + ANNIBALE_USB_SMMU_CB_SCTLR, 0U);
	ops->wr32(ops->opaque, gr1_off + ANNIBALE_USB_SMMU_GR1_CBA2R(cb), ANNIBALE_USB_SMMU_CBA2R_VA64);
	ops->wr32(ops->opaque, gr1_off + ANNIBALE_USB_SMMU_GR1_CBAR(cb), ANNIBALE_USB_SMMU_CBAR_S1_BYPASS);
	ops->wr32(ops->opaque, cb_off + ANNIBALE_USB_SMMU_CB_TCR2, ANNIBALE_USB_SMMU_TCR2_36B_ASID16);
	ops->wr32(ops->opaque, cb_off + ANNIBALE_USB_SMMU_CB_TCR, ANNIBALE_USB_SMMU_TCR_39B_4K_WBISH);

	uint64_t ttbr0 = (pt->l1_pa & ANNIBALE_USB_PTE_ADDR_MASK) | ((uint64_t)cb << 48);
	ops->wr32(ops->opaque, cb_off + ANNIBALE_USB_SMMU_CB_TTBR0, (uint32_t)(ttbr0 & 0xffffffffULL));
	ops->wr32(ops->opaque, cb_off + ANNIBALE_USB_SMMU_CB_TTBR0 + 4U, (uint32_t)(ttbr0 >> 32));
	ops->wr32(ops->opaque, cb_off + ANNIBALE_USB_SMMU_CB_TTBR1, 0U);
	ops->wr32(ops->opaque, cb_off + ANNIBALE_USB_SMMU_CB_TTBR1 + 4U, 0U);
	ops->wr32(ops->opaque, cb_off + ANNIBALE_USB_SMMU_CB_MAIR0, ANNIBALE_USB_SMMU_MAIR0_STD);
	ops->wr32(ops->opaque, cb_off + ANNIBALE_USB_SMMU_CB_MAIR1, 0U);
	ops->wr32(ops->opaque, cb_off + ANNIBALE_USB_SMMU_CB_FSR, ANNIBALE_USB_SMMU_FSR_CLEAR_MASK);

	if (!annibale_usb_smmu_tlb_sync(ops, cb_off, cb)) {
		return USB_SMMU_ERR_TLBSYNC_TIMEOUT;
	}
	ops->wr32(ops->opaque, cb_off + ANNIBALE_USB_SMMU_CB_SCTLR, ANNIBALE_USB_SMMU_SCTLR_EN);
	ops->wr32(ops->opaque, ANNIBALE_USB_SMMU_GR0_S2CR(ctx->smr_slot),
	    ANNIBALE_USB_SMMU_S2CR_TRANS(cb));
	if (!annibale_usb_smmu_tlb_sync(ops, cb_off, cb)) {
		ops->wr32(ops->opaque, ANNIBALE_USB_SMMU_GR0_S2CR(ctx->smr_slot),
		    ANNIBALE_USB_SMMU_S2CR_FAULT);
		ops->wr32(ops->opaque, cb_off + ANNIBALE_USB_SMMU_CB_SCTLR, 0U);
		return USB_SMMU_ERR_TLBSYNC_TIMEOUT;
	}

	ctx->armed = true;
	return USB_SMMU_OK;
}

/* Fail closed to S2CR_FAULT on any SMMU translation/permission fault (design doc §1 / §6.3). */
static inline bool
annibale_usb_smmu_check_fault(struct annibale_usb_smmu_ctx *ctx,
    const struct annibale_usb_smmu_ops *ops)
{
	if (ctx == NULL || ops == NULL || ops->rd32 == NULL || ops->wr32 == NULL || !ctx->armed) {
		return false;
	}
	uint32_t cb_off = (ctx->num_pages + ctx->cb_index) * ctx->page_size;
	uint32_t fsr = ops->rd32(ops->opaque, cb_off + ANNIBALE_USB_SMMU_CB_FSR);
	if ((fsr & ANNIBALE_USB_SMMU_FSR_FAULT_MASK) == 0U) {
		return false;
	}
	uint32_t far_lo = ops->rd32(ops->opaque, cb_off + ANNIBALE_USB_SMMU_CB_FAR_LO);
	uint32_t far_hi = ops->rd32(ops->opaque, cb_off + ANNIBALE_USB_SMMU_CB_FAR_HI);
	ctx->last_fsr = fsr;
	ctx->last_far = (uint64_t)far_lo | ((uint64_t)far_hi << 32);
	ctx->last_fsynr0 = ops->rd32(ops->opaque, cb_off + ANNIBALE_USB_SMMU_CB_FSYNR0);
	ctx->faulted = true;
	ctx->armed = false;

	ops->wr32(ops->opaque, ANNIBALE_USB_SMMU_GR0_S2CR(ctx->smr_slot), ANNIBALE_USB_SMMU_S2CR_FAULT);
	ops->wr32(ops->opaque, cb_off + ANNIBALE_USB_SMMU_CB_FSR, fsr);
	ops->wr32(ops->opaque, cb_off + ANNIBALE_USB_SMMU_CB_SCTLR, 0U);
	(void)annibale_usb_smmu_tlb_sync(ops, cb_off, ctx->cb_index);
	return true;
}

static inline void
annibale_usb_smmu_quiesce(struct annibale_usb_smmu_ctx *ctx,
    const struct annibale_usb_smmu_ops *ops)
{
	if (ctx == NULL || ops == NULL || ops->rd32 == NULL || ops->wr32 == NULL ||
	    (!ctx->armed && ctx->cb_index == 0U)) {
		return;
	}
	uint32_t cb_off = (ctx->num_pages + ctx->cb_index) * ctx->page_size;
	ops->wr32(ops->opaque, ANNIBALE_USB_SMMU_GR0_S2CR(ctx->smr_slot), ANNIBALE_USB_SMMU_S2CR_FAULT);
	ops->wr32(ops->opaque, cb_off + ANNIBALE_USB_SMMU_CB_SCTLR, 0U);
	(void)annibale_usb_smmu_tlb_sync(ops, cb_off, ctx->cb_index);
	ctx->armed = false;
}

/* ---- Part C: AnnibaleUsbNub provider, IRQ, and +0x430/+0x438 handoff contract (§4.2) ---- */

#define ANNIBALE_USB_NUB_MEM_INDEX0_BASE    ANNIBALE_USB_DWC3_GLOBAL_PHYS /* 0x0a60c000 */
#define ANNIBALE_USB_NUB_MEM_INDEX0_SIZE    0x1000ULL
#define ANNIBALE_USB_NUB_CONFIG_STRING      "standardMuxOnly"
#define ANNIBALE_USB_NUB_CONFIG_LEN         16U /* 15 chars + trailing NUL */

#define ANNIBALE_USB_IRQ_TYPE_LEVEL         0U  /* kIOInterruptTypeLevel */
#define ANNIBALE_USB_RET_SUCCESS            0
#define ANNIBALE_USB_RET_BAD_ARG            ((int)0xe00002c2U)
#define ANNIBALE_USB_RET_EXCLUSIVE          ((int)0xe00002c5U)
#define ANNIBALE_USB_RET_NOT_OPEN           ((int)0xe00002cdU)

typedef void (*annibale_usb_irq_action_t)(void *target, void *refcon, void *nub, int source);

struct annibale_usb_nub_props {
	uint8_t bus_number[1];
	uint32_t bus_number_len;
	char    configuration_string[ANNIBALE_USB_NUB_CONFIG_LEN];
	uint32_t configuration_string_len;
	bool    u1_init_disable;
	bool    u2_init_disable;
	bool    has_usb2phy_suspend;    /* MUST be false (§4.2) */
	bool    has_iommu_parent;       /* MUST be false (§4.2 / §6.3) */
};

struct annibale_usb_nub_state {
	uint64_t mem0_phys;
	uint64_t mem0_size;
	struct annibale_usb_nub_props props;

	/* Source-0 level-triggered IRQ contract (§4.2). */
	bool     irq_registered;
	bool     irq_enabled;
	void    *irq_target;
	annibale_usb_irq_action_t irq_action;
	void    *irq_refcon;
	uint32_t irq_dispatched;

	/* Single-owner +0x430/+0x438 IOMemoryMap handoff tracking (§4.2). */
	bool     map_acquired;
	bool     map_handed_off_to_xdci;
	uintptr_t map_obj;
	uintptr_t map_va;
};

static inline void
annibale_usb_nub_init_default(struct annibale_usb_nub_state *nub)
{
	if (nub == NULL) {
		return;
	}
	memset(nub, 0, sizeof(*nub));
	nub->mem0_phys = ANNIBALE_USB_NUB_MEM_INDEX0_BASE;
	nub->mem0_size = ANNIBALE_USB_NUB_MEM_INDEX0_SIZE;
	nub->props.bus_number[0] = 0U;
	nub->props.bus_number_len = 1U;
	memcpy(nub->props.configuration_string, ANNIBALE_USB_NUB_CONFIG_STRING,
	    ANNIBALE_USB_NUB_CONFIG_LEN);
	nub->props.configuration_string_len = ANNIBALE_USB_NUB_CONFIG_LEN;
	nub->props.u1_init_disable = true;
	nub->props.u2_init_disable = true;
	nub->props.has_usb2phy_suspend = false;
	nub->props.has_iommu_parent = false;
}

static inline bool
annibale_usb_nub_validate(const struct annibale_usb_nub_state *nub)
{
	if (nub == NULL) {
		return false;
	}
	/* Reject wrapper base (0x0a600000) or short mapping. */
	if (nub->mem0_phys != ANNIBALE_USB_NUB_MEM_INDEX0_BASE ||
	    nub->mem0_size < ANNIBALE_USB_NUB_MEM_INDEX0_SIZE) {
		return false;
	}
	if (nub->props.bus_number_len != 1U || nub->props.bus_number[0] != 0U) {
		return false;
	}
	if (nub->props.configuration_string_len != ANNIBALE_USB_NUB_CONFIG_LEN ||
	    nub->props.configuration_string[ANNIBALE_USB_NUB_CONFIG_LEN - 1U] != '\0' ||
	    memcmp(nub->props.configuration_string, ANNIBALE_USB_NUB_CONFIG_STRING,
	        ANNIBALE_USB_NUB_CONFIG_LEN) != 0) {
		return false;
	}
	if (!nub->props.u1_init_disable || !nub->props.u2_init_disable) {
		return false;
	}
	if (nub->props.has_usb2phy_suspend || nub->props.has_iommu_parent) {
		return false;
	}
	return true;
}

static inline int
annibale_usb_nub_get_irq_type(int source, uint32_t *out_type)
{
	if (source != 0 || out_type == NULL) {
		return ANNIBALE_USB_RET_BAD_ARG;
	}
	*out_type = ANNIBALE_USB_IRQ_TYPE_LEVEL;
	return ANNIBALE_USB_RET_SUCCESS;
}

static inline int
annibale_usb_nub_register_irq(struct annibale_usb_nub_state *nub, int source,
    void *target, annibale_usb_irq_action_t action, void *refcon)
{
	if (nub == NULL || source != 0 || action == NULL) {
		return ANNIBALE_USB_RET_BAD_ARG;
	}
	if (nub->irq_registered) {
		return ANNIBALE_USB_RET_EXCLUSIVE;
	}
	nub->irq_registered = true;
	nub->irq_enabled = false;
	nub->irq_target = target;
	nub->irq_action = action;
	nub->irq_refcon = refcon;
	return ANNIBALE_USB_RET_SUCCESS;
}

static inline int
annibale_usb_nub_enable_irq(struct annibale_usb_nub_state *nub, int source)
{
	if (nub == NULL || source != 0) {
		return ANNIBALE_USB_RET_BAD_ARG;
	}
	if (!nub->irq_registered) {
		return ANNIBALE_USB_RET_NOT_OPEN;
	}
	nub->irq_enabled = true;
	return ANNIBALE_USB_RET_SUCCESS;
}

static inline int
annibale_usb_nub_disable_irq(struct annibale_usb_nub_state *nub, int source)
{
	if (nub == NULL || source != 0) {
		return ANNIBALE_USB_RET_BAD_ARG;
	}
	if (!nub->irq_registered) {
		return ANNIBALE_USB_RET_NOT_OPEN;
	}
	nub->irq_enabled = false;
	return ANNIBALE_USB_RET_SUCCESS;
}

static inline int
annibale_usb_nub_unregister_irq(struct annibale_usb_nub_state *nub, int source)
{
	if (nub == NULL || source != 0) {
		return ANNIBALE_USB_RET_BAD_ARG;
	}
	if (!nub->irq_registered) {
		return ANNIBALE_USB_RET_NOT_OPEN;
	}
	nub->irq_enabled = false;
	nub->irq_registered = false;
	nub->irq_target = NULL;
	nub->irq_action = NULL;
	nub->irq_refcon = NULL;
	return ANNIBALE_USB_RET_SUCCESS;
}

static inline bool
annibale_usb_nub_dispatch_irq(struct annibale_usb_nub_state *nub)
{
	if (nub == NULL || !nub->irq_registered || !nub->irq_enabled || nub->irq_action == NULL) {
		return false;
	}
	nub->irq_dispatched++;
	nub->irq_action(nub->irq_target, nub->irq_refcon, nub, 0);
	return true;
}

/* Single-owner +0x430/+0x438 IOMemoryMap handoff to AppleUSBXDCI (§4.2). */
static inline bool
annibale_usb_nub_map_acquire(struct annibale_usb_nub_state *nub, uintptr_t map_obj, uintptr_t map_va)
{
	if (nub == NULL || map_obj == 0U || map_va == 0U || nub->map_acquired) {
		return false;
	}
	nub->map_acquired = true;
	nub->map_handed_off_to_xdci = false;
	nub->map_obj = map_obj;
	nub->map_va = map_va;
	return true;
}

static inline bool
annibale_usb_nub_map_handoff(struct annibale_usb_nub_state *nub, uintptr_t *out_map_obj, uintptr_t *out_map_va)
{
	if (nub == NULL || !nub->map_acquired || nub->map_handed_off_to_xdci ||
	    out_map_obj == NULL || out_map_va == NULL) {
		return false;
	}
	*out_map_obj = nub->map_obj;
	*out_map_va = nub->map_va;
	nub->map_handed_off_to_xdci = true;
	return true;
}

/* Returns true ONLY if derived teardown must release the map (never after handoff to base). */
static inline bool
annibale_usb_nub_derived_should_release_map(struct annibale_usb_nub_state *nub)
{
	if (nub == NULL || !nub->map_acquired || nub->map_handed_off_to_xdci) {
		return false;
	}
	nub->map_acquired = false;
	nub->map_obj = 0U;
	nub->map_va = 0U;
	return true;
}

#ifdef __cplusplus
}
#endif

#endif /* _ANNIBALE_USB_SMMU_NUB_H_ */
