#!/usr/bin/env python3
"""Host ASan+UBSan tests (C11 & C++17) for S8 §4.2 & §6.3 AnnibaleUsbSmmuNub.h.

Exercises:
  1. 3-level 39-bit Stage-1 identity page table builder & walker (2 MiB aligned
     13 GiB DRAM window + unaligned 4 KiB-edge window; proves xnuloader, firmware
     event ring, TZ, and DWC3 MMIO fault while XNU DRAM maps IOVA == PA).
  2. Gunyah-safe Apps SMMU (0x15000000) SID 0x40 programmer (skips banks - 1 bypass,
     retained camera CB, active S2CR CB, Stage-1+2 CBAR, Gunyah-rejected CBAR, and
     active SCTLR.M=1; requires dwc3_halted == true; rejects duplicate/masked SMR;
     verifies S2CR_FAULT-first sequencing, TLBSYNC timeout recovery, FSR fault ->
     S2CR_FAULT latch, and quiesce).
  3. AnnibaleUsbNub §4.2 provider contract (0x0a60c000+0x1000 window, 5 properties,
     source-0 level IRQ lifecycle, single-owner +0x430/+0x438 map handoff).
"""
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
IOKIT = ROOT / "xnu/files/iokit/Kernel"

TEST_SRC = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "AnnibaleUsbSmmuNub.h"

/* ---- Simple 4 KiB-aligned page pool for host page-table tests ---- */
struct test_pool {
    uint64_t pages[ANNIBALE_USB_PT_MAX_TABLES][512];
    uint64_t base_pa;
    uint32_t used;
    uint32_t limit;
};

static bool
pool_alloc(void *opaque, uint64_t **out_kva, uint64_t *out_pa)
{
    struct test_pool *p = (struct test_pool *)opaque;
    if (p->used >= p->limit || p->used >= ANNIBALE_USB_PT_MAX_TABLES) {
        return false;
    }
    uint32_t idx = p->used++;
    memset(p->pages[idx], 0, 4096U);
    *out_kva = p->pages[idx];
    *out_pa = p->base_pa + (uint64_t)idx * 4096ULL;
    return true;
}

static void
test_identity_pt(void)
{
    struct test_pool *pool = (struct test_pool *)calloc(1U, sizeof(*pool));
    assert(pool != NULL);
    pool->base_pa = 0x100000000ULL;
    pool->limit = ANNIBALE_USB_PT_MAX_TABLES;
    struct annibale_usb_pt_alloc_ops aops = { pool_alloc, pool };
    struct annibale_usb_identity_pt pt;

    /* Negative range checks. */
    assert(annibale_usb_smmu_build_identity(0x90000000ULL, 0ULL, &aops, &pt) == USB_SMMU_ERR_RANGE);
    assert(annibale_usb_smmu_build_identity(0x90000100ULL, 0x200000ULL, &aops, &pt) == USB_SMMU_ERR_RANGE);
    assert(annibale_usb_smmu_build_identity(0x70000000ULL, 0x200000ULL, &aops, &pt) == USB_SMMU_ERR_RANGE);
    assert(annibale_usb_smmu_build_identity(0x90000000ULL, (1ULL << 36), &aops, &pt) == USB_SMMU_ERR_RANGE);

    /* Case 1: K90-like 13 GiB aligned DRAM window [0x90000000, 0x3d0000000). */
    const uint64_t ram_lo = 0x90000000ULL;
    const uint64_t ram_sz = 13ULL * 1024ULL * 1024ULL * 1024ULL;
    assert(annibale_usb_smmu_build_identity(ram_lo, ram_sz, &aops, &pt) == USB_SMMU_OK);
    assert(pt.l3_pages == 0U);
    assert(pt.l2_blocks == 13U * 512U);
    assert(pt.table_count == 1U + 14U); /* 1 L1 + 14 L2 covering 0x90000000..0x3cfffffff */

    uint64_t pa = 0ULL;
    bool is_2m = false;
    assert(annibale_usb_smmu_pt_walk(&pt, ram_lo, &pa, &is_2m) && pa == ram_lo && is_2m);
    assert(annibale_usb_smmu_pt_walk(&pt, ram_lo + 0x123456ULL, &pa, &is_2m) &&
        pa == ram_lo + 0x123456ULL && is_2m);
    assert(annibale_usb_smmu_pt_walk(&pt, ram_lo + ram_sz - 0x1000ULL, &pa, &is_2m) &&
        pa == ram_lo + ram_sz - 0x1000ULL && is_2m);

    /* Prove xnuloader, UEFI firmware event ring, DWC3 MMIO, SMMU MMIO, and end all FAULT. */
    assert(!annibale_usb_smmu_pt_walk(&pt, 0x0a60c000ULL, NULL, NULL));
    assert(!annibale_usb_smmu_pt_walk(&pt, 0x15000000ULL, NULL, NULL));
    assert(!annibale_usb_smmu_pt_walk(&pt, 0x80000000ULL, NULL, NULL));
    assert(!annibale_usb_smmu_pt_walk(&pt, 0x80200000ULL, NULL, NULL));
    assert(!annibale_usb_smmu_pt_walk(&pt, ram_lo - 0x1000ULL, NULL, NULL));
    assert(!annibale_usb_smmu_pt_walk(&pt, ram_lo + ram_sz, NULL, NULL));

    /* Case 2: Unaligned 4 KiB edges + 2 MiB interior: [0x901fe000, 0x90403000). */
    pool->used = 0U;
    const uint64_t e_lo = 0x901fe000ULL; /* 2 x 4 KiB before 0x90200000 */
    const uint64_t e_hi = 0x90403000ULL; /* 1 x 2 MiB block + 3 x 4 KiB tail */
    assert(annibale_usb_smmu_build_identity(e_lo, e_hi - e_lo, &aops, &pt) == USB_SMMU_OK);
    assert(pt.l2_blocks == 1U);
    assert(pt.l3_pages == 5U);
    assert(annibale_usb_smmu_pt_walk(&pt, e_lo, &pa, &is_2m) && pa == e_lo && !is_2m);
    assert(annibale_usb_smmu_pt_walk(&pt, 0x90200000ULL, &pa, &is_2m) && pa == 0x90200000ULL && is_2m);
    assert(annibale_usb_smmu_pt_walk(&pt, e_hi - 0x1000ULL, &pa, &is_2m) &&
        pa == e_hi - 0x1000ULL && !is_2m);
    assert(!annibale_usb_smmu_pt_walk(&pt, e_lo - 0x1000ULL, NULL, NULL));
    assert(!annibale_usb_smmu_pt_walk(&pt, e_hi, NULL, NULL));

    /* Case 3: Allocator exhaustion fails cleanly. */
    pool->used = 0U;
    pool->limit = 1U;
    assert(annibale_usb_smmu_build_identity(e_lo, e_hi - e_lo, &aops, &pt) == USB_SMMU_ERR_ALLOC);

    free(pool);
}

/* ---- Simulated Gunyah Apps SMMU (128 SMRs, 64 CBs, 4 KiB pages) ---- */
struct sim_smmu {
    uint32_t idr0;
    uint32_t idr1;
    uint32_t smr[128];
    uint32_t s2cr[128];
    uint32_t cbar[64];
    uint32_t cba2r[64];
    uint32_t cb_sctlr[64];
    uint32_t cb_tcr[64];
    uint32_t cb_tcr2[64];
    uint32_t cb_ttbr0_lo[64];
    uint32_t cb_ttbr0_hi[64];
    uint32_t cb_mair0[64];
    uint32_t cb_fsr[64];
    uint32_t cb_far_lo[64];
    uint32_t cb_far_hi[64];
    uint32_t cb_fsynr0[64];
    uint32_t cb_tlbstatus[64];
    uint32_t retained_cb;
    uint32_t reject_cbar_cb;
    uint32_t tlb_sync_calls;
    uint32_t fail_tlbsync_on_call;
    uint32_t wr_count;
    uint32_t cbar_writes[64];
    bool     saw_fault_before_smr;
    bool     smr_written;
};

static uint32_t
smmu_rd(void *opaque, uint32_t off)
{
    struct sim_smmu *s = (struct sim_smmu *)opaque;
    if (off == ANNIBALE_USB_SMMU_GR0_IDR0) return s->idr0;
    if (off == ANNIBALE_USB_SMMU_GR0_IDR1) return s->idr1;
    if (off >= 0x0800U && off < 0x0a00U) return s->smr[(off - 0x0800U) / 4U];
    if (off >= 0x0c00U && off < 0x0e00U) return s->s2cr[(off - 0x0c00U) / 4U];
    /* page_size=0x1000, num_pages=64 -> GR1 at 0x1000, CB[n] at (64 + n) * 0x1000. */
    if (off >= 0x1000U && off < 0x1100U) return s->cbar[(off - 0x1000U) / 4U];
    if (off >= 0x1800U && off < 0x1900U) return s->cba2r[(off - 0x1800U) / 4U];
    if (off >= 64U * 0x1000U) {
        uint32_t cb = (off / 0x1000U) - 64U;
        uint32_t ro = off & 0xfffU;
        assert(cb < 64U);
        switch (ro) {
        case ANNIBALE_USB_SMMU_CB_SCTLR: return s->cb_sctlr[cb];
        case ANNIBALE_USB_SMMU_CB_FSR: return s->cb_fsr[cb];
        case ANNIBALE_USB_SMMU_CB_FAR_LO: return s->cb_far_lo[cb];
        case ANNIBALE_USB_SMMU_CB_FAR_HI: return s->cb_far_hi[cb];
        case ANNIBALE_USB_SMMU_CB_FSYNR0: return s->cb_fsynr0[cb];
        case ANNIBALE_USB_SMMU_CB_TLBSTATUS: return s->cb_tlbstatus[cb];
        default: return 0U;
        }
    }
    return 0U;
}

static void
smmu_wr(void *opaque, uint32_t off, uint32_t val)
{
    struct sim_smmu *s = (struct sim_smmu *)opaque;
    s->wr_count++;
    if (off >= 0x0800U && off < 0x0a00U) {
        uint32_t idx = (off - 0x0800U) / 4U;
        if (s->s2cr[idx] == ANNIBALE_USB_SMMU_S2CR_FAULT) {
            s->saw_fault_before_smr = true;
        }
        s->smr[idx] = val;
        s->smr_written = true;
        return;
    }
    if (off >= 0x0c00U && off < 0x0e00U) {
        s->s2cr[(off - 0x0c00U) / 4U] = val;
        return;
    }
    if (off >= 0x1000U && off < 0x1100U) {
        uint32_t cb = (off - 0x1000U) / 4U;
        s->cbar_writes[cb]++;
        if (cb == s->reject_cbar_cb) {
            return; /* Gunyah rejects Stage-1 CBAR write on this bank */
        }
        /* Gunyah assigns VMID 0x1a in bits [7:0] on Stage-1 CBAR write. */
        s->cbar[cb] = (val & ~0xffU) | 0x1aU;
        return;
    }
    if (off >= 0x1800U && off < 0x1900U) {
        s->cba2r[(off - 0x1800U) / 4U] = val;
        return;
    }
    if (off >= 64U * 0x1000U) {
        uint32_t cb = (off / 0x1000U) - 64U;
        uint32_t ro = off & 0xfffU;
        assert(cb < 64U);
        switch (ro) {
        case ANNIBALE_USB_SMMU_CB_SCTLR: s->cb_sctlr[cb] = val; break;
        case ANNIBALE_USB_SMMU_CB_TCR: s->cb_tcr[cb] = val; break;
        case ANNIBALE_USB_SMMU_CB_TCR2: s->cb_tcr2[cb] = val; break;
        case ANNIBALE_USB_SMMU_CB_TTBR0: s->cb_ttbr0_lo[cb] = val; break;
        case ANNIBALE_USB_SMMU_CB_TTBR0 + 4U: s->cb_ttbr0_hi[cb] = val; break;
        case ANNIBALE_USB_SMMU_CB_MAIR0: s->cb_mair0[cb] = val; break;
        case ANNIBALE_USB_SMMU_CB_FSR: s->cb_fsr[cb] &= ~val; break;
        case ANNIBALE_USB_SMMU_CB_TLBSYNC:
            s->tlb_sync_calls++;
            s->cb_tlbstatus[cb] = (s->fail_tlbsync_on_call == s->tlb_sync_calls) ? 1U : 0U;
            break;
        default: break;
        }
    }
}

static bool
smmu_retained(void *opaque, uint32_t cb)
{
    return cb == ((struct sim_smmu *)opaque)->retained_cb;
}

static void
smmu_delay(void *opaque, uint32_t us)
{
    (void)opaque;
    (void)us;
}

static void
setup_sim_smmu(struct sim_smmu *s)
{
    memset(s, 0, sizeof(*s));
    s->idr0 = 128U; /* 128 SMRs */
    /* page_size=4K (bit31=0), NUMPAGENDXB=5 -> 2^6=64 pages, NUMCB=64. */
    s->idr1 = (5U << 28) | 64U;
    /* Existing UEFI SID 0x40 in slot 7 pointing at bypass bank 63. */
    s->smr[7] = ANNIBALE_USB_SMMU_SMR_VALID | ANNIBALE_USB_SMMU_SID;
    s->s2cr[7] = (3U << 8) | 63U;
    /* Other devices occupying CB 61; CB 62 retained by camera; CB 60 S1+S2; CB 59 rejected;
     * CB 58 active Stage-1 (live CBAR+CBA2R+SCTLR.M=1); invalid SMR 15 reserving CB 57 via TYPE_TRANS. */
    s->smr[10] = ANNIBALE_USB_SMMU_SMR_VALID | 0x1940U;
    s->s2cr[10] = (3U << 8) | 61U;
    s->smr[15] = 0U; /* invalid SMR, yet TYPE_TRANS S2CR reserves CB 57 per S8 §6.3 #2 */
    s->s2cr[15] = (3U << 8) | 57U;
    s->smr[16] = 0U; /* invalid SMR with Gunyah placeholder cb=0x50 >= num_cbs=64 */
    s->s2cr[16] = 0x03000050U;
    /* Set all remaining unused S2CR slots to FAULT so CB 0 isn't falsely treated as TYPE_TRANS. */
    for (uint32_t i = 0U; i < 128U; i++) {
        if (i != 7U && i != 10U && i != 15U && i != 16U) {
            s->s2cr[i] = ANNIBALE_USB_SMMU_S2CR_FAULT;
        }
    }
    s->retained_cb = 62U;
    s->cbar[60] = 0x30000U;
    s->reject_cbar_cb = 59U;
    s->cbar[58] = 0x1002cU;
    s->cba2r[58] = 1U;
    s->cb_sctlr[58] = 1U;
}

static void
test_smmu_programmer(void)
{
    struct sim_smmu sim;
    setup_sim_smmu(&sim);
    struct annibale_usb_smmu_ops ops = { smmu_rd, smmu_wr, smmu_delay, smmu_retained, &sim };
    struct annibale_usb_identity_pt pt;
    memset(&pt, 0, sizeof(pt));
    pt.l1_pa = 0x123450000ULL;

    struct annibale_usb_smmu_ctx ctx;

    /* 1. Refuses to touch SMMU when dwc3_halted == false. */
    assert(annibale_usb_smmu_arm(&ctx, &pt, &ops, false) == USB_SMMU_ERR_NOT_HALTED);
    assert(sim.wr_count == 0U);

    /* 2. Rejects duplicate SID 0x40 SMR. */
    sim.smr[12] = ANNIBALE_USB_SMMU_SMR_VALID | ANNIBALE_USB_SMMU_SID;
    assert(annibale_usb_smmu_arm(&ctx, &pt, &ops, true) == USB_SMMU_ERR_DUP_SMR);
    sim.smr[12] = 0U;

    /* 2b. Rejects 0xffffffff bus-fault reads on IDR0/SMR/S2CR. */
    sim.idr0 = 0xffffffffU;
    assert(annibale_usb_smmu_arm(&ctx, &pt, &ops, true) == USB_SMMU_ERR_BAD_IDR);
    setup_sim_smmu(&sim);
    sim.s2cr[20] = 0xffffffffU;
    assert(annibale_usb_smmu_arm(&ctx, &pt, &ops, true) == USB_SMMU_ERR_BAD_IDR);
    setup_sim_smmu(&sim);

    /* 2c. Respects IDR1 first_s1 (NUMS2CB): rejects first_s1 >= num_cbs and skips cb < first_s1. */
    sim.idr1 = (5U << 28) | (64U << 16) | 64U;
    assert(annibale_usb_smmu_arm(&ctx, &pt, &ops, true) == USB_SMMU_ERR_BAD_IDR);
    sim.idr1 = (5U << 28) | (57U << 16) | 64U; /* CBs 57..63 all unavailable -> NO_CB */
    assert(annibale_usb_smmu_arm(&ctx, &pt, &ops, true) == USB_SMMU_ERR_NO_CB);
    setup_sim_smmu(&sim);

    /* 3. Happy path picks CB 56 (skipping 63 bypass, 62 retained, 61 Iris, 60 S1+S2,
     * 59 reject, 58 active Stage-1 WITHOUT clobbering cbar[58], and 57 reserved by invalid SMR 15). */
    assert(annibale_usb_smmu_arm(&ctx, &pt, &ops, true) == USB_SMMU_OK);
    assert(ctx.armed && !ctx.faulted);
    assert(ctx.smr_slot == 7U);
    assert(ctx.cb_index == 56U);
    assert(sim.cbar_writes[58] == 0U && sim.cbar[58] == 0x1002cU);
    assert(sim.cbar_writes[57] == 0U);
    assert(sim.saw_fault_before_smr);
    assert(sim.cba2r[56] == ANNIBALE_USB_SMMU_CBA2R_VA64);
    assert((sim.cbar[56] & 0x30000U) == 0x10000U);
    assert(sim.cb_tcr2[56] == ANNIBALE_USB_SMMU_TCR2_36B_ASID16);
    assert(sim.cb_tcr[56] == ANNIBALE_USB_SMMU_TCR_39B_4K_WBISH);
    assert(sim.cb_mair0[56] == ANNIBALE_USB_SMMU_MAIR0_STD);
    assert(sim.cb_ttbr0_lo[56] == 0x23450000U);
    assert(sim.cb_ttbr0_hi[56] == (1U | (56U << 16)));
    assert(sim.cb_sctlr[56] == ANNIBALE_USB_SMMU_SCTLR_EN);
    assert(sim.s2cr[7] == ANNIBALE_USB_SMMU_S2CR_TRANS(56U));

    /* 4. No fault initially; NULL-ops guard safe; injected fault forces S2CR_FAULT and latches. */
    struct annibale_usb_smmu_ops null_ops = { NULL, NULL, NULL, NULL, NULL };
    assert(!annibale_usb_smmu_check_fault(&ctx, &null_ops));
    annibale_usb_smmu_quiesce(&ctx, &null_ops);
    assert(ctx.armed);
    assert(!annibale_usb_smmu_check_fault(&ctx, &ops));
    sim.cb_fsr[56] = 0x80000002U;
    sim.cb_far_lo[56] = 0x80200000U;
    sim.cb_far_hi[56] = 0U;
    sim.cb_fsynr0[56] = 0x11U;
    assert(annibale_usb_smmu_check_fault(&ctx, &ops));
    assert(ctx.faulted && !ctx.armed);
    assert(ctx.last_far == 0x80200000ULL && ctx.last_fsynr0 == 0x11U);
    assert(sim.s2cr[7] == ANNIBALE_USB_SMMU_S2CR_FAULT);
    assert(sim.cb_sctlr[56] == 0U);
    assert(sim.cb_fsr[56] == 0U);

    /* 5. TLBSYNC timeout on second sync fails closed to S2CR_FAULT. */
    setup_sim_smmu(&sim);
    sim.fail_tlbsync_on_call = 2U;
    assert(annibale_usb_smmu_arm(&ctx, &pt, &ops, true) == USB_SMMU_ERR_TLBSYNC_TIMEOUT);
    assert(!ctx.armed);
    assert(sim.s2cr[7] == ANNIBALE_USB_SMMU_S2CR_FAULT);
    assert(sim.cb_sctlr[56] == 0U);

    /* 6. Clean quiesce drops S2CR to FAULT and clears SCTLR. */
    setup_sim_smmu(&sim);
    assert(annibale_usb_smmu_arm(&ctx, &pt, &ops, true) == USB_SMMU_OK);
    annibale_usb_smmu_quiesce(&ctx, &ops);
    assert(!ctx.armed);
    assert(sim.s2cr[7] == ANNIBALE_USB_SMMU_S2CR_FAULT);
    assert(sim.cb_sctlr[56] == 0U);
}

static uint32_t g_irq_hits = 0U;
static void *g_irq_last_refcon = NULL;

static void
test_irq_cb(void *target, void *refcon, void *nub, int source)
{
    (void)target;
    (void)nub;
    assert(source == 0);
    g_irq_hits++;
    g_irq_last_refcon = refcon;
}

static void
test_nub_contract(void)
{
    struct annibale_usb_nub_state nub;
    annibale_usb_nub_init_default(&nub);
    assert(annibale_usb_nub_validate(&nub));

    /* Negative property / window checks. */
    nub.mem0_phys = ANNIBALE_USB_WRAPPER_PHYS; /* 0x0a600000 forbidden */
    assert(!annibale_usb_nub_validate(&nub));
    annibale_usb_nub_init_default(&nub);
    nub.mem0_size = 0x800ULL;
    assert(!annibale_usb_nub_validate(&nub));
    annibale_usb_nub_init_default(&nub);
    nub.props.configuration_string_len = 15U; /* missing trailing NUL */
    assert(!annibale_usb_nub_validate(&nub));
    annibale_usb_nub_init_default(&nub);
    nub.props.has_usb2phy_suspend = true;
    assert(!annibale_usb_nub_validate(&nub));
    annibale_usb_nub_init_default(&nub);
    nub.props.has_iommu_parent = true;
    assert(!annibale_usb_nub_validate(&nub));

    /* Source-0 level IRQ lifecycle. */
    annibale_usb_nub_init_default(&nub);
    uint32_t itype = 99U;
    assert(annibale_usb_nub_get_irq_type(1, &itype) == ANNIBALE_USB_RET_BAD_ARG);
    assert(annibale_usb_nub_get_irq_type(0, &itype) == ANNIBALE_USB_RET_SUCCESS &&
        itype == ANNIBALE_USB_IRQ_TYPE_LEVEL);
    assert(annibale_usb_nub_enable_irq(&nub, 0) == ANNIBALE_USB_RET_NOT_OPEN);

    int tok = 42;
    assert(annibale_usb_nub_register_irq(&nub, 1, &tok, test_irq_cb, &tok) == ANNIBALE_USB_RET_BAD_ARG);
    assert(annibale_usb_nub_register_irq(&nub, 0, &tok, test_irq_cb, &tok) == ANNIBALE_USB_RET_SUCCESS);
    assert(annibale_usb_nub_register_irq(&nub, 0, &tok, test_irq_cb, &tok) == ANNIBALE_USB_RET_EXCLUSIVE);
    /* Not enabled yet -> no dispatch. */
    assert(!annibale_usb_nub_dispatch_irq(&nub) && g_irq_hits == 0U);
    assert(annibale_usb_nub_enable_irq(&nub, 0) == ANNIBALE_USB_RET_SUCCESS);
    assert(annibale_usb_nub_dispatch_irq(&nub) && g_irq_hits == 1U && g_irq_last_refcon == &tok);
    assert(annibale_usb_nub_disable_irq(&nub, 0) == ANNIBALE_USB_RET_SUCCESS);
    assert(!annibale_usb_nub_dispatch_irq(&nub) && g_irq_hits == 1U);
    assert(annibale_usb_nub_unregister_irq(&nub, 0) == ANNIBALE_USB_RET_SUCCESS);
    assert(!annibale_usb_nub_dispatch_irq(&nub) && g_irq_hits == 1U);
    assert(annibale_usb_nub_unregister_irq(&nub, 0) == ANNIBALE_USB_RET_NOT_OPEN);

    /* Single-owner +0x430/+0x438 map handoff invariant. */
    assert(annibale_usb_nub_map_acquire(&nub, 0x1000U, 0x2000U));
    assert(!annibale_usb_nub_map_acquire(&nub, 0x1000U, 0x2000U));
    /* Abort before handoff -> derived releases map once. */
    assert(annibale_usb_nub_derived_should_release_map(&nub));
    assert(!annibale_usb_nub_derived_should_release_map(&nub));

    /* Acquire -> handoff to AppleUSBXDCI -> derived MUST NOT release. */
    uintptr_t obj = 0U, va = 0U;
    assert(annibale_usb_nub_map_acquire(&nub, 0x3000U, 0x4000U));
    assert(annibale_usb_nub_map_handoff(&nub, &obj, &va) && obj == 0x3000U && va == 0x4000U);
    assert(!annibale_usb_nub_map_handoff(&nub, &obj, &va));
    assert(!annibale_usb_nub_derived_should_release_map(&nub));
}

int
main(void)
{
    test_identity_pt();
    test_smmu_programmer();
    test_nub_contract();
    puts("AnnibaleUsbSmmuNub.h C11/C++17 ASan+UBSan checks: passed");
    return 0;
}
"""


def run_build(lang: str, ext: str, std_flag: str) -> None:
    with tempfile.TemporaryDirectory(prefix=f"usb-smmu-nub-{lang}-") as td:
        src = Path(td) / f"test.{ext}"
        exe = Path(td) / "test"
        src.write_text(TEST_SRC)
        compiler = "cc" if lang == "c11" else "c++"
        subprocess.run(
            [compiler, std_flag, "-Wall", "-Wextra", "-Werror",
             "-Wshorten-64-to-32", "-Wimplicit-int-conversion", "-Wshadow",
             "-fsanitize=address,undefined", "-I", str(IOKIT),
             str(src), "-o", str(exe)],
            check=True,
        )
        subprocess.run([str(exe)], check=True)


def main() -> None:
    run_build("c11", "c", "-std=c11")
    run_build("cpp17", "cpp", "-std=c++17")


if __name__ == "__main__":
    main()
