#ifndef MHI_PCIE_DMA_H
#define MHI_PCIE_DMA_H

#include <stdbool.h>
#include <stdint.h>
#include "../annibale/annibale_lowdma.h"

#define ELEMENT                 16u
#define IPCR_ELEMENTS           16u
#define IPCR_BUFFER             0x8000u
#define RDDM_SIZE               0x780000u
#define RDDM_TABLE_BYTES        4096u

struct mhi_dma_arena {
	uintptr_t va;
	uint64_t pa, size, used;
};

static inline uint64_t
mhi_dma_page_bytes(uint64_t bytes)
{
	return (bytes + 4095) & ~4095ULL;
}

/*
 * Only bookkeeping; a copy of the arena can be used for an exact fit test.
 * Align physical addresses, not offsets: UEFI need only give us 4 KiB
 * alignment. On failure neither the cursor nor the returned PA is changed.
 * Alignment zero selects the BHI natural alignment (a power of two).
 */
static inline bool
mhi_dma_take(struct mhi_dma_arena *a, uint64_t bytes, uint64_t align, uint64_t *pa)
{
	if (a->size > ANNIBALE_WIFI_DMA_BYTES || a->used > a->size ||
	    a->pa > 0x100000000ULL - a->size || !bytes || bytes > a->size - a->used) {
		return false;
	}
	if (!align) {
		for (align = 4096; align < bytes; align <<= 1) {
		}
	}
	if (align < 4096 || (align & (align - 1)) != 0 || align > 0x100000000ULL) {
		return false;
	}
	uint64_t start = (a->pa + a->used + align - 1) & ~(align - 1);
	uint64_t end = start + mhi_dma_page_bytes(bytes);
	if (end > a->pa + a->size) {
		return false;
	}
	a->used = end - a->pa;
	*pa = start;
	return true;
}

/* RDDM is optional. Both IPCR directions and their transfer rings are not. */
static inline bool
mhi_dma_can_arm_rddm(struct mhi_dma_arena plan)
{
	uint64_t addr;
	if (!mhi_dma_take(&plan, RDDM_SIZE, 0, &addr) ||
	    !mhi_dma_take(&plan, RDDM_TABLE_BYTES, 0, &addr)) {
		return false;
	}
	for (unsigned i = 0; i < 2 * IPCR_ELEMENTS; i++) {
		if (!mhi_dma_take(&plan, IPCR_BUFFER, 0, &addr)) {
			return false;
		}
	}
	return mhi_dma_take(&plan, IPCR_ELEMENTS * ELEMENT, 0, &addr) &&
	       mhi_dma_take(&plan, IPCR_ELEMENTS * ELEMENT, 0, &addr);
}

#endif /* MHI_PCIE_DMA_H */
