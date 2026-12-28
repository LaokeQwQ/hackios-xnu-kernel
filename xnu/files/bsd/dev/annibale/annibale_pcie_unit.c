/*
 * Root complex 0's request unit (RSC) and the state machine in front of it (qcom,pcie-sm, 0x01d07000).
 *
 * The chip's crystal goes off only while every request unit is asleep. This one follows the state machine, which
 * comes out of reset empty and stopped, and so awake: the vendor's pci-msm.c gives it a program from the device tree
 * (qcom,pcie-sm-seq and -branch-seq) when it starts, with or without a card. Nothing has asked it for a link then,
 * and it lets the unit sleep. The kernel's own PCIe code votes for the link's supplies from the processors' unit.
 */
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <machine/machine_routines.h>

#include "annibale_gcc_vote_private.h"

#define PCIE_SM_PHYS            0x01d07000UL
#define PCIE_SM_SIZE            0x2000UL
#define SM_BRANCHES             0x1000
#define SM_POWER                0x1040          /* overrides of its outputs, and of which of them */
#define SM_POWER_MASK           0x1048
#define SM_START                0x1090
#define GCC_UNIT_VOTE_PHYS      0x00152010UL    /* bits 20, 21: the unit's register and crystal clocks */
#define GCC_UNIT_CLOCKS         (1u << 20 | 1u << 21)

extern vm_offset_t ml_io_map(vm_offset_t physical, vm_size_t size);

static const uint32_t sm_program[] = {
	0x1c018081, 0x70074002, 0x50028000, 0x28007003, 0x80804002, 0x70021c01, 0x18001802, 0x70005000,
	0x10004000, 0x80814002, 0x18001c01, 0x1c018080, 0x00000100,
};
static const uint32_t sm_branches[] = { 0x04, 0x1c, 0x24, 0x2c, 0, 0, 0 };

static void
sm_write(vm_offset_t address, uint32_t value)
{
	*(volatile uint32_t *)address = value;
	__builtin_arm_dsb(0xf);
}

void annibale_pcie_unit_start(void);

void
annibale_pcie_unit_start(void)
{
	vm_offset_t sm = ml_io_map(PCIE_SM_PHYS, PCIE_SM_SIZE);
	vm_offset_t vote = ml_io_map(GCC_UNIT_VOTE_PHYS & ~0xfffUL, 0x1000) + (GCC_UNIT_VOTE_PHYS & 0xfff);

	(void)annibale_gcc_vote1_update(vote, GCC_UNIT_CLOCKS, 0u);
	if ((*(volatile uint32_t *)(sm + SM_START) & 1) != 0) {
		return;                 /* (a kernel before this one) */
	}
	sm_write(sm + SM_POWER, 0);
	sm_write(sm + SM_POWER_MASK, 0);
	for (unsigned i = 0; i < sizeof(sm_program) / sizeof(sm_program[0]); i++) {
		sm_write(sm + 4 * i, sm_program[i]);
	}
	for (unsigned i = 0; i < sizeof(sm_branches) / sizeof(sm_branches[0]); i++) {
		sm_write(sm + SM_BRANCHES + 4 * i, sm_branches[i]);
	}
	sm_write(sm + SM_START, 1);
	printf("pcie: the root complex's request unit may sleep\n");
}
