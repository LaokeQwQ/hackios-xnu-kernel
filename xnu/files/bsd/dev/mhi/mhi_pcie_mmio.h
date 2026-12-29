#ifndef MHI_PCIE_MMIO_H
#define MHI_PCIE_MMIO_H

#include <stdbool.h>
#include <stdint.h>

#define MHI_MMIO_MIN_TABLE_OFFSET 0x100u
#define MHI_MMIO_CRDB_OFFSET      0x70u
#define MHI_MMIO_MAX_CHANNELS     128u
#define MHI_MMIO_MAX_EVENT_RINGS  64u

/*
 * Validate an MHI BAR0 register table offset read from PCIe MMIO.
 * Rejects link-down all-ones reads (0xffffffff), misaligned offsets, offsets
 * overlapping the fixed MHI register header (< 0x100), and arithmetic wrap.
 */
static inline bool
mhi_mmio_offset_valid(uint32_t offset, uint32_t align, uint32_t span, uint32_t bar_len)
{
	if (offset == UINT32_MAX || offset < MHI_MMIO_MIN_TABLE_OFFSET) {
		return false;
	}
	if (align < 4u || (align & (align - 1u)) != 0u || (offset & (align - 1u)) != 0u) {
		return false;
	}
	if (span == 0u || span > bar_len || offset > bar_len - span) {
		return false;
	}
	return true;
}

static inline bool
mhi_chdb_reg_resolve(uint32_t raw_chdboff, uint32_t channel, uint32_t bar_len, uint32_t *reg_out)
{
	if (reg_out != 0) {
		*reg_out = 0u;
	}
	if (channel >= MHI_MMIO_MAX_CHANNELS) {
		return false;
	}
	uint32_t span = (channel + 1u) * 8u;
	if (!mhi_mmio_offset_valid(raw_chdboff, 8u, span, bar_len)) {
		return false;
	}
	if (reg_out != 0) {
		*reg_out = raw_chdboff + channel * 8u;
	}
	return true;
}

static inline bool
mhi_erdb_reg_resolve(uint32_t raw_erdboff, uint32_t ring, uint32_t bar_len, uint32_t *reg_out)
{
	if (reg_out != 0) {
		*reg_out = 0u;
	}
	if (ring >= MHI_MMIO_MAX_EVENT_RINGS) {
		return false;
	}
	uint32_t span = (ring + 1u) * 8u;
	if (!mhi_mmio_offset_valid(raw_erdboff, 8u, span, bar_len)) {
		return false;
	}
	if (reg_out != 0) {
		*reg_out = raw_erdboff + ring * 8u;
	}
	return true;
}

static inline bool
mhi_bhi_reg_resolve(uint32_t raw_bhioff, uint32_t last_field, uint32_t bar_len, uint32_t *base_out)
{
	if (base_out != 0) {
		*base_out = 0u;
	}
	if (bar_len < 4u || last_field > bar_len - 4u || (last_field & 3u) != 0u) {
		return false;
	}
	if (!mhi_mmio_offset_valid(raw_bhioff, 4u, last_field + 4u, bar_len)) {
		return false;
	}
	if (base_out != 0) {
		*base_out = raw_bhioff;
	}
	return true;
}

static inline bool
mhi_doorbell_reg_valid(uint32_t reg, uint32_t bar_len)
{
	if (bar_len < MHI_MMIO_CRDB_OFFSET + 8u) {
		return false;
	}
	if (reg == MHI_MMIO_CRDB_OFFSET) {
		return true;
	}
	return mhi_mmio_offset_valid(reg, 8u, 8u, bar_len);
}

#endif /* MHI_PCIE_MMIO_H */
