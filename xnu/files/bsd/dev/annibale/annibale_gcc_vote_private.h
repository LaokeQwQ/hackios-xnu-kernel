/*
 * Serialized bit-mask updates for the shared SM8750 GCC APSS clock vote register
 * (GCC_APSS_VOTE_1, physical 0x00152010), shared by IR (SE15), Bluetooth (SE14),
 * camera, and PCIe.
 *
 * Callers pass their mapped address of 0x00152010 (vote_reg). The helper performs
 * only a spinlock-protected read-modify-write and DSB, with zero waits inside.
 */
#ifndef _ANNIBALE_GCC_VOTE_PRIVATE_H_
#define _ANNIBALE_GCC_VOTE_PRIVATE_H_

#include <stdint.h>

uint32_t annibale_gcc_vote1_update(uintptr_t vote_reg, uint32_t set_mask, uint32_t clear_mask);

#endif /* _ANNIBALE_GCC_VOTE_PRIVATE_H_ */
