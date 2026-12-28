/*
 * The display's own address space in the apps SMMU (0x15000000, qcom,qsmmu-v500), so that the DPU can
 * fetch a window server surface where it lies instead of a copy in the splash region. Used only by
 * MiniFramebufferDirect.inc (boot-arg fb_direct); without it nothing here runs.
 *
 * Why a page table and not stream bypass: every page of kernel memory, and so of every IOSurface, is
 * above 4 GB (xnuloader's window; loader_05_layout_run_kernel.inc's lowdma comment), while the display
 * TBU emits 32-bit addresses (device tree mdp_hf_qtb@17d0000: qcom,stream-id-range = <0x800 0x400>,
 * qcom,iova-width = <0x20>) and SSPP_SRC0_ADDR is a 32-bit register. A bypassed stream could therefore
 * reach no surface at all, and a surface is in scattered 16 KB pages besides.
 *
 * What the bootloader leaves: the device tree hands SID 0x800 and 0x802 over already configured
 * (apps-smmu@15000000: qcom,handoff-smrs = <0x800 0x02>) and the display context bank carries an early
 * map of the regions in smmu_sde_iommu_region_partition, the splash region 0xfc800000 + 0x2b00000 among
 * them. That map is an identity: the loader writes the panel's pixels with the processor at physical
 * 0xfc800000 and the kernel's second buffer at physical 0xfd400000 (fb_flip=2) while the pipes read
 * those same numbers as addresses, and both show on the panel. The bank itself is left alone here; only
 * S2CR for the matched streams is pointed at a bank of our own, and our tables identity-map the splash
 * region so the frame being scanned out at that instant keeps its address.
 *
 * The context bank is a stage-1 translating domain of the shape annibale_iris_hw.c uses on this same
 * SMMU (39-bit IOVA, 4 KB granule, 3 levels, MAIR0 0xf404ff44, SCTLR 0x27, ACTLR 1 as the device tree's
 * qcom,actlr asks for SID 0x800), the one difference being that the display's pages are mapped
 * read-only: nothing in this configuration has the display write memory.
 *
 * Included by MiniFramebufferFlip.inc (and by tools/tests/test-fb-direct.py with FB_DIRECT_HOST_TEST,
 * which supplies its own register and page mocks).
 */

#define FBS_SMMU_PHYS           0x15000000UL
#define FBS_SMMU_SIZE           0x00100000UL
/*
 * The display's stream, as the device tree gives it: apps-smmu's qcom,handoff-smrs = <0x800 0x02> and
 * qcom,smmu_sde_unsec_cb's iommus = <&apps_smmu 0x800 0x02>, which is one stream match of SID 0x800
 * with mask 0x02 (0x800 and 0x802). SID 0x801, the secure display path, is not used here and is left
 * with whatever the bootloader gave it.
 */
#define FBS_DISPLAY_SID         0x0800u

#define FBS_SMMU_IDR0           0x020u
#define FBS_SMMU_IDR1           0x024u
#define FBS_SMMU_IDR2           0x028u
#define FBS_SMMU_TLBGSYNC       0x070u
#define FBS_SMMU_TLBGSTATUS     0x074u
#define FBS_SMMU_SMR(n)         (0x800u + 4u * (n))
#define FBS_SMMU_S2CR(n)        (0xc00u + 4u * (n))
#define FBS_SMMU_GR1_CBAR(b)    (4u * (b))              /* from the start of page 1 */
#define FBS_SMMU_GR1_CBA2R(b)   (0x800u + 4u * (b))

#define FBS_IDR0_S1TS           (1u << 30)
#define FBS_IDR0_SMS            (1u << 27)
#define FBS_IDR0_ATOSNS         (1u << 26)
#define FBS_SMR_VALID           (1u << 31)
#define FBS_SMR_ID_MASK         0x7fffu
#define FBS_S2CR_TYPE_MASK      (3u << 16)
#define FBS_S2CR_CB_MASK        0xffu
#define FBS_CBAR_S1             0x1f300u                /* S1_TRANS_S2_BYPASS, as annibale_iris_hw.c and camera */
#define FBS_CBAR_TYPE_MASK      0x30000u
#define FBS_CBA2R_VA64          1u

/* Context bank registers, from the start of the bank's page */
#define FBS_CB_SCTLR            0x000u
#define FBS_CB_ACTLR            0x004u
#define FBS_CB_TCR2             0x010u
#define FBS_CB_TTBR0            0x020u
#define FBS_CB_TTBR1            0x028u
#define FBS_CB_TCR              0x030u
#define FBS_CB_MAIR0            0x038u
#define FBS_CB_MAIR1            0x03cu
#define FBS_CB_PAR              0x050u
#define FBS_CB_FSR              0x058u
#define FBS_CB_FSRRESTORE       0x05cu
#define FBS_CB_FAR              0x060u
#define FBS_CB_TLBIASID         0x610u
#define FBS_CB_ATS1PR           0x800u
#define FBS_CB_ATSR             0x8f0u
#define FBS_CB_TLBSYNC          0x7f0u
#define FBS_CB_TLBSTATUS        0x7f4u

#define FBS_CB_SCTLR_ON         0x27u                   /* M | TRE | AFE | CFRE: faults abort and latch in FSR */
#define FBS_CB_ACTLR_DISPLAY    1u                      /* device tree qcom,actlr: <0x800 0x02 0x01> */
#define FBS_CB_TCR_VALUE        0x00803519u             /* T0SZ 25 (39-bit), 4 KB granule, walk WB inner-shareable */
#define FBS_CB_TCR2_VALUE       0x00038011u             /* PASize 36-bit, 16-bit ASID */
#define FBS_CB_TCR2_TBI         0x60u                   /* TBI0 and TBI1 read set whatever is written; no matter below 4 GB */
#define FBS_CB_MAIR0_VALUE      0xf404ff44u             /* idx0 Normal NC, idx1 Normal WB, idx2 Device-nGnRE */
#define FBS_CB_FSR_FAULTS       0xc00001feu
#define FBS_ATSR_ACTIVE         1u

/* Stage-1 descriptors (AArch64 long format), as annibale_iris_hw.c builds them, plus AP[2] read-only. */
#define FBS_PTE_TABLE           3ULL
#define FBS_PTE_ADDR_MASK       0x0000fffffffff000ULL
#define FBS_PTE_RO              (1ULL << 7)
#define FBS_PTE_PAGE_NC         (3ULL | (1ULL << 6) | FBS_PTE_RO | (0ULL << 2) | (3ULL << 8) | (1ULL << 10) | (1ULL << 11))
#define FBS_PTE_PAGE_WB         (3ULL | (1ULL << 6) | FBS_PTE_RO | (1ULL << 2) | (3ULL << 8) | (1ULL << 10) | (1ULL << 11))
#define FBS_PTE_BLOCK(pte)      ((pte) & ~2ULL)         /* a level-2 block instead of a level-3 page */
#define FBS_GRANULE             0x1000u
#define FBS_BLOCK               0x200000u

#define FBS_MAX_TABLES          64u                     /* one level 1, up to three level 2, the rest level 3 */
#define FBS_MAX_ARENA_PAGES     16u                     /* kernel pages the tables are carved out of */
#define FBS_MAX_SLOTS           4u                      /* stream matches that name the display */

struct fbs_table {
	uint8_t *       kva;
	uint64_t        pa;
	uint32_t        key;
	uint8_t         level;
};

static struct {
	vm_offset_t     base;                   /* the SMMU's registers */
	uint32_t        page, pages, streams, banks, first_s1;
	uint32_t        cb, cb_off;
	bool            owned;                  /* the bank is configured and ours */
	bool            routed;                 /* the display's streams point at it */
	bool            failed;                 /* something did not read back: nothing more is attempted */
	bool            can_translate;          /* IDR0.ATOSNS: a mapping can be checked by the hardware */
	uint32_t        slots[FBS_MAX_SLOTS];
	uint32_t        saved_s2cr[FBS_MAX_SLOTS];
	uint32_t        slot_count;
	struct fbs_table tables[FBS_MAX_TABLES];
	uint32_t        table_count;
	uint64_t        root_pa;
	uint8_t *       root_kva;
	/* the pages the tables are carved out of: a kernel page holds PAGE_SIZE / FBS_GRANULE of them */
	IOBufferMemoryDescriptor * pageMemory[FBS_MAX_ARENA_PAGES];
	uint32_t        page_count;
	uint8_t *       arena_kva;
	uint64_t        arena_pa;
	uint32_t        arena_left;
	uint32_t        mapped_blocks, mapped_pages;
} fbs;

#ifndef FB_DIRECT_HOST_TEST
extern "C" void annibale_apps_smmu_lock(void);          /* bsd/dev/annibale/annibale_apps_smmu.c */
extern "C" void annibale_apps_smmu_unlock(void);
extern "C" bool annibale_camera_smmu_bank_retained(uint32_t bank);
extern "C" void CleanPoC_DcacheRegion(vm_offset_t va, size_t length);

/*
 * One instruction per access, with no writeback addressing: a hypervisor that traps this MMIO cannot
 * decode a post-indexed form (ESR_EL2.ISV = 0), which is why annibale_adsp_fastrpc_smmu.inc writes
 * these two by hand as well.
 */
static inline uint32_t
fbs_rd(uint32_t off)
{
	uint32_t value;

	__asm__ volatile ("ldr %w0, [%1]" : "=r" (value) : "r" (fbs.base + off) : "memory");
	return value;
}

static inline void
fbs_wr(uint32_t off, uint32_t value)
{
	__asm__ volatile ("str %w0, [%1]" : : "r" (value), "r" (fbs.base + off) : "memory");
	__builtin_arm_dsb(0xf);
}

static inline void
fbs_clean(const void * at, size_t bytes)
{
	CleanPoC_DcacheRegion((vm_offset_t) at, bytes);
}

/* A 4 KB table out of a kernel page of its own; the page is never given back. */
static bool
fbs_arena_take(uint8_t ** kva, uint64_t * pa)
{
	if (fbs.arena_left == 0) {
		IOBufferMemoryDescriptor * memory;

		if (fbs.page_count >= sizeof(fbs.pageMemory) / sizeof(fbs.pageMemory[0])) {
			return false;
		}
		memory = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task,
		    kIODirectionInOut | kIOMemoryPhysicallyContiguous, PAGE_SIZE, PAGE_SIZE);
		if (memory == NULL) {
			return false;
		}
		fbs.arena_kva = (uint8_t *) memory->getBytesNoCopy();
		fbs.arena_pa = memory->getPhysicalSegment(0, NULL);
		if (fbs.arena_kva == NULL || fbs.arena_pa == 0 || (fbs.arena_pa & (FBS_GRANULE - 1)) != 0 ||
		    (fbs.arena_pa & ~FBS_PTE_ADDR_MASK) != 0) {
			memory->release();
			return false;
		}
		bzero(fbs.arena_kva, PAGE_SIZE);
		fbs_clean(fbs.arena_kva, PAGE_SIZE);
		fbs.pageMemory[fbs.page_count++] = memory;
		fbs.arena_left = PAGE_SIZE;
	}
	*kva = fbs.arena_kva;
	*pa = fbs.arena_pa;
	fbs.arena_kva += FBS_GRANULE;
	fbs.arena_pa += FBS_GRANULE;
	fbs.arena_left -= FBS_GRANULE;
	return true;
}
#endif /* !FB_DIRECT_HOST_TEST */

static uint64_t *
fbs_table(uint8_t level, uint32_t key, uint64_t * pa_out)
{
	for (uint32_t i = 0; i < fbs.table_count; i++) {
		if (fbs.tables[i].level == level && fbs.tables[i].key == key) {
			*pa_out = fbs.tables[i].pa;
			return (uint64_t *) (void *) fbs.tables[i].kva;
		}
	}
	if (fbs.table_count >= FBS_MAX_TABLES) {
		return NULL;
	}
	uint8_t * kva = NULL;
	uint64_t pa = 0;

	if (!fbs_arena_take(&kva, &pa)) {
		return NULL;
	}
	struct fbs_table * t = &fbs.tables[fbs.table_count++];

	t->kva = kva;
	t->pa = pa;
	t->key = key;
	t->level = level;
	*pa_out = pa;
	return (uint64_t *) (void *) kva;
}

/* The level-2 table an IOVA walks through, made if it is not there yet. */
static uint64_t *
fbs_level2(uint32_t iova)
{
	uint32_t idx1 = (iova >> 30) & 0x1ffu;
	uint64_t root_pa = 0, l2_pa = 0;
	uint64_t * l1 = fbs_table(0, 0, &root_pa);
	uint64_t * l2 = l1 != NULL ? fbs_table(1, idx1, &l2_pa) : NULL;

	if (l2 == NULL) {
		return NULL;
	}
	fbs.root_pa = root_pa;
	fbs.root_kva = (uint8_t *) (void *) l1;
	if (l1[idx1] == 0) {
		l1[idx1] = (l2_pa & FBS_PTE_ADDR_MASK) | FBS_PTE_TABLE;
		fbs_clean(&l1[idx1], sizeof(l1[idx1]));
	}
	return l2;
}

static bool
fbs_map_block(uint32_t iova, uint64_t pa, uint64_t pte)
{
	uint64_t * l2 = fbs_level2(iova);
	uint32_t idx2 = (iova >> 21) & 0x1ffu;

	if (l2 == NULL || (l2[idx2] & 3ULL) == FBS_PTE_TABLE) {
		return false;                   /* pages already live here: the caller maps pages instead */
	}
	l2[idx2] = (pa & FBS_PTE_ADDR_MASK) | FBS_PTE_BLOCK(pte);
	fbs_clean(&l2[idx2], sizeof(l2[idx2]));
	fbs.mapped_blocks++;
	return true;
}

static bool
fbs_map_page(uint32_t iova, uint64_t pa, uint64_t pte)
{
	uint64_t * l2 = fbs_level2(iova);
	uint32_t idx1 = (iova >> 30) & 0x1ffu;
	uint32_t idx2 = (iova >> 21) & 0x1ffu;
	uint32_t idx3 = (iova >> 12) & 0x1ffu;
	uint64_t l3_pa = 0;

	if (l2 == NULL || (l2[idx2] != 0 && (l2[idx2] & 3ULL) != FBS_PTE_TABLE)) {
		return false;                   /* a block already covers it */
	}
	uint64_t * l3 = fbs_table(2, (idx1 << 9) | idx2, &l3_pa);

	if (l3 == NULL) {
		return false;
	}
	if (l2[idx2] == 0) {
		l2[idx2] = (l3_pa & FBS_PTE_ADDR_MASK) | FBS_PTE_TABLE;
		fbs_clean(&l2[idx2], sizeof(l2[idx2]));
	}
	l3[idx3] = (pa & FBS_PTE_ADDR_MASK) | pte;
	fbs_clean(&l3[idx3], sizeof(l3[idx3]));
	fbs.mapped_pages++;
	return true;
}

/*
 * BYTES of physical memory at PA readable by the display at IOVA, in 2 MB blocks where both addresses
 * and the length allow and 4 KB pages otherwise. Cacheable write-back and inner-shareable for memory
 * the processors and the GPU also use (the display is a coherent master: the SMMU and the display's
 * context bank are both dma-coherent in the device tree), non-cacheable for the splash region, which
 * the processor writes through a write-combining mapping.
 */
static bool
fbs_map(uint32_t iova, uint64_t pa, uint64_t bytes, bool cached)
{
	uint64_t pte = cached ? FBS_PTE_PAGE_WB : FBS_PTE_PAGE_NC;

	if (bytes == 0 || (iova & (FBS_GRANULE - 1)) != 0 || (pa & (FBS_GRANULE - 1)) != 0 ||
	    (pa & ~FBS_PTE_ADDR_MASK) != 0 || (uint64_t) iova + bytes > 0x100000000ULL) {
		return false;
	}
	bytes = (bytes + FBS_GRANULE - 1) & ~(uint64_t) (FBS_GRANULE - 1);
	while (bytes != 0) {
		if ((iova & (FBS_BLOCK - 1)) == 0 && (pa & (FBS_BLOCK - 1)) == 0 && bytes >= FBS_BLOCK) {
			if (fbs_map_block(iova, pa, pte)) {
				iova += FBS_BLOCK;
				pa += FBS_BLOCK;
				bytes -= FBS_BLOCK;
				continue;
			}
			/* L2 slot already holds an L3 page table: fall through to 4 KB pages. */
		}
		if (!fbs_map_page(iova, pa, pte)) {
			return false;
		}
		iova += FBS_GRANULE;
		pa += FBS_GRANULE;
		bytes -= FBS_GRANULE;
	}
	return true;
}

/* The descriptors of a range cleared. The tables themselves are kept for the next mapping. */
static void
fbs_unmap(uint32_t iova, uint64_t bytes)
{
	bytes = (bytes + FBS_GRANULE - 1) & ~(uint64_t) (FBS_GRANULE - 1);
	while (bytes != 0) {
		uint32_t idx1 = (iova >> 30) & 0x1ffu;
		uint32_t idx2 = (iova >> 21) & 0x1ffu;
		uint64_t unused = 0;
		uint64_t * l2 = fbs_table(1, idx1, &unused);

		if (l2 == NULL) {
			return;
		}
		if ((l2[idx2] & 3ULL) == FBS_PTE_TABLE) {
			uint64_t * l3 = fbs_table(2, (idx1 << 9) | idx2, &unused);
			uint32_t idx3 = (iova >> 12) & 0x1ffu;

			if (l3 != NULL && l3[idx3] != 0) {
				l3[idx3] = 0;
				fbs_clean(&l3[idx3], sizeof(l3[idx3]));
				fbs.mapped_pages -= fbs.mapped_pages != 0;
			}
			iova += FBS_GRANULE;
			bytes -= bytes < FBS_GRANULE ? bytes : FBS_GRANULE;
			continue;
		}
		if (l2[idx2] != 0) {
			l2[idx2] = 0;
			fbs_clean(&l2[idx2], sizeof(l2[idx2]));
			fbs.mapped_blocks -= fbs.mapped_blocks != 0;
		}
		uint32_t step = FBS_BLOCK - (iova & (FBS_BLOCK - 1));
		iova += step;
		bytes -= bytes < step ? bytes : step;
	}
}

static bool
fbs_sync(uint32_t sync_off, uint32_t status_off)
{
	fbs_wr(sync_off, 0);
	for (uint32_t i = 0; i < 1000; i++) {
		uint32_t status = fbs_rd(status_off);

		if (status != UINT32_MAX && (status & 1u) == 0) {
			return true;
		}
		delay(10);
	}
	return false;
}

/* Our bank's translations out of the TLBs. */
static bool
fbs_tlb(void)
{
	if (!fbs.owned) {
		return false;
	}
	fbs_wr(fbs.cb_off + FBS_CB_TLBIASID, fbs.cb);
	return fbs_sync(fbs.cb_off + FBS_CB_TLBSYNC, fbs.cb_off + FBS_CB_TLBSTATUS);
}

/* FSR, and the address of the last fault; the record is cleared. */
static uint32_t
fbs_fault(uint64_t * at)
{
	uint32_t fsr;

	if (!fbs.owned) {
		return 0;
	}
	fsr = fbs_rd(fbs.cb_off + FBS_CB_FSR);
	if (at != NULL) {
		*at = (uint64_t) fbs_rd(fbs.cb_off + FBS_CB_FAR) |
		    ((uint64_t) fbs_rd(fbs.cb_off + FBS_CB_FAR + 4u) << 32);
	}
	if ((fsr & FBS_CB_FSR_FAULTS) != 0) {
		fbs_wr(fbs.cb_off + FBS_CB_FSR, FBS_CB_FSR_FAULTS);
	}
	return fsr & FBS_CB_FSR_FAULTS;
}

/*
 * What our own tables make of IOVA, asked of the hardware (SMMU_CBn_ATS1PR; IDR0.ATOSNS says it is
 * there). The answer settles the tables and the bank before any stream is pointed at them. 0 when the
 * translation is not supported or does not finish, which is not taken as a failure.
 */
static uint64_t
fbs_translate(uint32_t iova)
{
	if (!fbs.owned || !fbs.can_translate) {
		return 0;
	}
	fbs_wr(fbs.cb_off + FBS_CB_ATS1PR + 4u, 0);
	fbs_wr(fbs.cb_off + FBS_CB_ATS1PR, iova & ~(FBS_GRANULE - 1));
	for (uint32_t i = 0; i < 200; i++) {
		if ((fbs_rd(fbs.cb_off + FBS_CB_ATSR) & FBS_ATSR_ACTIVE) == 0) {
			uint64_t par = (uint64_t) fbs_rd(fbs.cb_off + FBS_CB_PAR) |
			    ((uint64_t) fbs_rd(fbs.cb_off + FBS_CB_PAR + 4u) << 32);

			return (par & 1ULL) != 0 ? 0 : par;     /* bit 0 set: the translation faulted */
		}
		delay(5);
	}
	return 0;
}

/* Every stream match that names the display, and the banks any match points at. */
static bool
fbs_scan(bool * referenced)
{
	fbs.slot_count = 0;
	for (uint32_t i = 0; i < fbs.streams; i++) {
		uint32_t smr = fbs_rd(FBS_SMMU_SMR(i));
		uint32_t s2cr = fbs_rd(FBS_SMMU_S2CR(i));

		if (smr == UINT32_MAX || s2cr == UINT32_MAX) {
			return false;
		}
		if ((s2cr & FBS_S2CR_TYPE_MASK) == 0) {
			uint32_t bank = s2cr & FBS_S2CR_CB_MASK;

			if (bank >= 128u) {
				return false;
			}
			referenced[bank] = true;
		}
		if (!(smr & FBS_SMR_VALID)) {
			continue;
		}
		uint32_t mask = (smr >> 16) & FBS_SMR_ID_MASK;

		if (((smr ^ FBS_DISPLAY_SID) & FBS_SMR_ID_MASK & ~mask) != 0) {
			continue;
		}
		if (fbs.slot_count >= FBS_MAX_SLOTS || (s2cr & FBS_S2CR_TYPE_MASK) != 0) {
			/* more matches than expected, or one that does not translate: left alone */
			return false;
		}
		fbs.slots[fbs.slot_count] = i;
		fbs.saved_s2cr[fbs.slot_count] = s2cr;
		fbs.slot_count++;
	}
	return fbs.slot_count != 0;
}

static bool
fbs_bank_free(uint32_t bank, const bool * referenced)
{
	uint32_t gr1 = fbs.page;

	if (bank < fbs.first_s1 || bank + 1 >= fbs.banks || referenced[bank] ||
	    annibale_camera_smmu_bank_retained(bank) ||
	    (fbs.pages + bank + 1) * fbs.page > FBS_SMMU_SIZE) {
		return false;
	}
	return fbs_rd(gr1 + FBS_SMMU_GR1_CBAR(bank)) == 0 && fbs_rd(gr1 + FBS_SMMU_GR1_CBA2R(bank)) == 0;
}

/* The bank as it should read back after configuration. */
static bool
fbs_bank_valid(void)
{
	uint32_t gr1 = fbs.page;
	static const struct {
		uint32_t off, value;
	} expected[] = {
		{ FBS_CB_SCTLR, FBS_CB_SCTLR_ON }, { FBS_CB_ACTLR, FBS_CB_ACTLR_DISPLAY },
		{ FBS_CB_TCR2, FBS_CB_TCR2_VALUE }, { FBS_CB_TCR, FBS_CB_TCR_VALUE },
		{ FBS_CB_MAIR0, FBS_CB_MAIR0_VALUE }, { FBS_CB_MAIR1, 0 },
	};

	if ((fbs_rd(gr1 + FBS_SMMU_GR1_CBAR(fbs.cb)) & FBS_CBAR_TYPE_MASK) != (FBS_CBAR_S1 & FBS_CBAR_TYPE_MASK) ||
	    (fbs_rd(gr1 + FBS_SMMU_GR1_CBA2R(fbs.cb)) & 0xffffu) != FBS_CBA2R_VA64) {
		return false;
	}
	for (unsigned i = 0; i < sizeof(expected) / sizeof(expected[0]); i++) {
		uint32_t value = fbs_rd(fbs.cb_off + expected[i].off);

		value &= expected[i].off == FBS_CB_TCR2 ? ~FBS_CB_TCR2_TBI : ~0u;
		if (value != expected[i].value) {
			IOLog("MiniIOMobileFramebuffer: direct: context bank %u: register %#x reads %#x, not %#x\n", fbs.cb,
			    expected[i].off, value, expected[i].value);
			return false;
		}
	}
	uint64_t ttbr0 = (uint64_t) fbs_rd(fbs.cb_off + FBS_CB_TTBR0) |
	    ((uint64_t) fbs_rd(fbs.cb_off + FBS_CB_TTBR0 + 4u) << 32);

	return ttbr0 == ((fbs.root_pa & FBS_PTE_ADDR_MASK) | ((uint64_t) fbs.cb << 48));
}

/*
 * A stage-1 bank of our own, with the tables already built: the caller holds the apps SMMU's route
 * lock, so another driver cannot take the same bank between the search and the writes that claim it.
 */
static bool
fbs_claim_bank_locked(void)
{
	bool referenced[128];
	uint32_t gr1;

	bzero(referenced, sizeof(referenced));
	if (!fbs_scan(referenced)) {
		return false;
	}
	for (uint32_t bank = fbs.banks - 2u; bank + 1 > fbs.first_s1; bank--) {
		if (fbs_bank_free(bank, referenced)) {
			fbs.cb = bank;
			fbs.cb_off = (fbs.pages + bank) * fbs.page;
			break;
		}
		if (bank == 0) {
			break;
		}
	}
	if (fbs.cb_off == 0) {
		IOLog("MiniIOMobileFramebuffer: direct: no free apps SMMU context bank for the display\n");
		return false;
	}
	gr1 = fbs.page;
	fbs_wr(gr1 + FBS_SMMU_GR1_CBA2R(fbs.cb), FBS_CBA2R_VA64);
	fbs_wr(gr1 + FBS_SMMU_GR1_CBAR(fbs.cb), FBS_CBAR_S1);
	if ((fbs_rd(gr1 + FBS_SMMU_GR1_CBA2R(fbs.cb)) & 0xffffu) != FBS_CBA2R_VA64 ||
	    (fbs_rd(gr1 + FBS_SMMU_GR1_CBAR(fbs.cb)) & FBS_CBAR_TYPE_MASK) != (FBS_CBAR_S1 & FBS_CBAR_TYPE_MASK)) {
		IOLog("MiniIOMobileFramebuffer: direct: context bank %u refused a stage-1 configuration\n", fbs.cb);
		return false;
	}
	/* the bank's pages answer only once CBAR has given it a VMID; M stays clear until the tables are in */
	uint32_t sctlr = fbs_rd(fbs.cb_off + FBS_CB_SCTLR);

	if (sctlr == UINT32_MAX || (sctlr & 1u) != 0) {
		IOLog("MiniIOMobileFramebuffer: direct: context bank %u is translating for somebody (SCTLR %#x)\n",
		    fbs.cb, sctlr);
		return false;
	}
	fbs_wr(fbs.cb_off + FBS_CB_SCTLR, 0);
	fbs_wr(fbs.cb_off + FBS_CB_FSR, FBS_CB_FSR_FAULTS);
	fbs_wr(fbs.cb_off + FBS_CB_TCR2, FBS_CB_TCR2_VALUE);
	fbs_wr(fbs.cb_off + FBS_CB_TCR, FBS_CB_TCR_VALUE);
	uint64_t ttbr0 = (fbs.root_pa & FBS_PTE_ADDR_MASK) | ((uint64_t) fbs.cb << 48);

	fbs_wr(fbs.cb_off + FBS_CB_TTBR0, (uint32_t) ttbr0);
	fbs_wr(fbs.cb_off + FBS_CB_TTBR0 + 4u, (uint32_t) (ttbr0 >> 32));
	fbs_wr(fbs.cb_off + FBS_CB_TTBR1, 0);
	fbs_wr(fbs.cb_off + FBS_CB_TTBR1 + 4u, 0);
	fbs_wr(fbs.cb_off + FBS_CB_MAIR0, FBS_CB_MAIR0_VALUE);
	fbs_wr(fbs.cb_off + FBS_CB_MAIR1, 0);
	fbs_wr(fbs.cb_off + FBS_CB_ACTLR, FBS_CB_ACTLR_DISPLAY);
	fbs_wr(fbs.cb_off + FBS_CB_SCTLR, FBS_CB_SCTLR_ON);
	fbs.owned = true;
	if (!fbs_bank_valid() || !fbs_tlb()) {
		IOLog("MiniIOMobileFramebuffer: direct: context bank %u did not take its configuration\n", fbs.cb);
		fbs_wr(fbs.cb_off + FBS_CB_SCTLR, 0);
		fbs.owned = false;
		return false;
	}
	return true;
}

/*
 * The display's own address space, with the splash region identity-mapped as the bootloader's early map
 * has it: the frame on the panel at this moment keeps its address when the streams are pointed here.
 * The streams are not moved yet (fbs_route does that), so nothing on the screen changes.
 */
static bool
fbs_start(uint64_t splash_pa, uint64_t splash_bytes)
{
	uint32_t idr0, idr1, idr2;

	if (fbs.failed || fbs.owned) {
		return fbs.owned;
	}
	if (fbs.base == 0) {
		fbs.base = ml_io_map(FBS_SMMU_PHYS, FBS_SMMU_SIZE);
	}
	if (fbs.base == 0) {
		fbs.failed = true;
		return false;
	}
	idr0 = fbs_rd(FBS_SMMU_IDR0);
	idr1 = fbs_rd(FBS_SMMU_IDR1);
	idr2 = fbs_rd(FBS_SMMU_IDR2);
	fbs.streams = idr0 & 0xffu;
	fbs.banks = idr1 & 0xffu;
	fbs.first_s1 = (idr1 >> 16) & 0xffu;
	fbs.pages = 1u << (((idr1 >> 28) & 7u) + 1u);
	fbs.page = (idr1 & (1u << 31)) ? 0x10000u : 0x1000u;
	fbs.can_translate = (idr0 & FBS_IDR0_ATOSNS) != 0;
	if (idr0 == UINT32_MAX || idr1 == UINT32_MAX || idr2 == UINT32_MAX ||
	    (idr0 & (FBS_IDR0_S1TS | FBS_IDR0_SMS)) != (FBS_IDR0_S1TS | FBS_IDR0_SMS) ||
	    fbs.streams == 0 || fbs.streams > 128u || fbs.banks < 2u || fbs.banks > 128u ||
	    fbs.first_s1 + 1u >= fbs.banks ||
	    (uint64_t) (fbs.pages + fbs.banks) * fbs.page > FBS_SMMU_SIZE) {
		IOLog("MiniIOMobileFramebuffer: direct: apps SMMU shape not usable (IDR0 %#x IDR1 %#x)\n", idr0, idr1);
		fbs.failed = true;
		return false;
	}
	/* the tables first: a bank is claimed only when there is something for it to walk */
	if (!fbs_map((uint32_t) splash_pa, splash_pa, splash_bytes, false)) {
		IOLog("MiniIOMobileFramebuffer: direct: the splash region cannot be identity-mapped\n");
		fbs.failed = true;
		return false;
	}
	annibale_apps_smmu_lock();
	bool claimed = fbs_claim_bank_locked();
	annibale_apps_smmu_unlock();
	if (!claimed) {
		fbs.failed = true;
		return false;
	}
	uint64_t par = fbs_translate((uint32_t) splash_pa);

	if (par != 0 && (par & FBS_PTE_ADDR_MASK) != (splash_pa & FBS_PTE_ADDR_MASK)) {
		IOLog("MiniIOMobileFramebuffer: direct: the hardware reads %#llx for %#llx: tables refused\n",
		    (unsigned long long) (par & FBS_PTE_ADDR_MASK), (unsigned long long) splash_pa);
		annibale_apps_smmu_lock();
		fbs_wr(fbs.cb_off + FBS_CB_SCTLR, 0);
		annibale_apps_smmu_unlock();
		fbs.owned = false;
		fbs.failed = true;
		return false;
	}
	IOLog("MiniIOMobileFramebuffer: direct: apps SMMU context bank %u for the display (%u stream matches, "
	    "%u banks from %u, %u blocks and %u pages mapped, translation check %s)\n", fbs.cb, fbs.streams,
	    fbs.banks, fbs.first_s1, fbs.mapped_blocks, fbs.mapped_pages,
	    par != 0 ? "passed" : (fbs.can_translate ? "no answer" : "unsupported"));
	return true;
}

/* The display's streams onto our bank. The addresses in the pipes keep their meaning: identity. */
static bool
fbs_route(void)
{
	if (!fbs.owned || fbs.routed) {
		return fbs.routed;
	}
	annibale_apps_smmu_lock();
	bool done = true;
	for (uint32_t i = 0; i < fbs.slot_count && done; i++) {
		uint32_t value = (fbs.saved_s2cr[i] & ~FBS_S2CR_CB_MASK) | fbs.cb;

		fbs_wr(FBS_SMMU_S2CR(fbs.slots[i]), value);
		done = fbs_rd(FBS_SMMU_S2CR(fbs.slots[i])) == value;
	}
	done = done && fbs_sync(FBS_SMMU_TLBGSYNC, FBS_SMMU_TLBGSTATUS);
	if (!done) {
		for (uint32_t i = 0; i < fbs.slot_count; i++) {
			fbs_wr(FBS_SMMU_S2CR(fbs.slots[i]), fbs.saved_s2cr[i]);
		}
		fbs_sync(FBS_SMMU_TLBGSYNC, FBS_SMMU_TLBGSTATUS);
	}
	annibale_apps_smmu_unlock();
	fbs.routed = done;
	if (!done) {
		IOLog("MiniIOMobileFramebuffer: direct: the display's stream matches would not move to bank %u\n", fbs.cb);
		fbs.failed = true;
	}
	return done;
}

/*
 * The bootloader's bank back, for the loader's own screen and for the next kernel. `alone': on the way out,
 * where no other processor runs and preemption is off, so that the mutex may not be taken and need not be.
 */
static bool
fbs_unroute(bool alone)
{
	bool done = true;

	if (!fbs.routed) {
		return true;
	}
	if (!alone) {
		annibale_apps_smmu_lock();
	}
	for (uint32_t i = 0; i < fbs.slot_count; i++) {
		fbs_wr(FBS_SMMU_S2CR(fbs.slots[i]), fbs.saved_s2cr[i]);
		done = done && fbs_rd(FBS_SMMU_S2CR(fbs.slots[i])) == fbs.saved_s2cr[i];
	}
	done = fbs_sync(FBS_SMMU_TLBGSYNC, FBS_SMMU_TLBGSTATUS) && done;
	if (!alone) {
		annibale_apps_smmu_unlock();
	}
	fbs.routed = !done;
	return done;
}
