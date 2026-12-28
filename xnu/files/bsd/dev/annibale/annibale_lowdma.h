#ifndef ANNIBALE_LOWDMA_H
#define ANNIBALE_LOWDMA_H

#include <stdint.h>

/*
 * The loader supplies one shared arena, not a private mapping per driver.
 * Wi-Fi owns only this prefix. FastRPC aligns its floor up to a MiB and
 * can hand the heap to the DSP before the radio has finished booting.
 * Keep the limit independent of thread start order and UEFI placement.
 */
#define ANNIBALE_WIFI_DMA_BYTES (96ULL << 20)

static inline uint64_t
annibale_wifi_dma_bytes(uint64_t low, uint64_t mb)
{
	if (low == 0 || (low & 4095) != 0 || mb < 32 || mb > 1024 ||
	    low > 0x100000000ULL - (mb << 20)) {
		return 0;
	}
	/* Shorter legacy windows also have consumers in the top two MiB. */
	uint64_t available = (mb - 2) << 20;
	return available < ANNIBALE_WIFI_DMA_BYTES ? available : ANNIBALE_WIFI_DMA_BYTES;
}

#endif /* ANNIBALE_LOWDMA_H */
