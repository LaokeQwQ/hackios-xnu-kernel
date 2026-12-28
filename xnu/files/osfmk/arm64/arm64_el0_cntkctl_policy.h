/*
 * arm64_el0_cntkctl_policy.h: EL0 generic-timer counter access policy for
 * _enable_timebase_event_stream() in osfmk/arm64/machine_routines.c.
 *
 * Background (GH #8 / S19):
 *   On SM8750 (19.2 MHz hardware generic timer, scaled 5/4 to 24 MHz Mach
 *   timebase via user_timebase_type() == USER_TIMEBASE_NONE + locore.s SVC
 *   fast-trap), previously clearing BOTH CNTKCTL_EL1.PL0PCTEN and
 *   CNTKCTL_EL1.PL0VCTEN caused ARMv8-A EL0 reads of CNTFRQ_EL0 and
 *   CNTVCT_EL0 (used by Go 1.26 runtime.procyieldAsm and other runtimes)
 *   to trap to EL1 and raise SIGILL.
 *
 * Empirical 23G90 DSC audit across 25+ core Apple frameworks + dyld +
 * launchd/bluetoothd/audiomxd:
 *   - 0 Apple frameworks execute MRS CNTFRQ_EL0 or MRS CNTPCT_EL0.
 *   - 100% of MRS CNTVCT_EL0 sites (libsystem_kernel, libsystem_platform,
 *     dyld) are strictly gated by commpage flags (_COMM_PAGE_USER_TIMEBASE,
 *     _COMM_PAGE_CONT_HWCLOCK) that stay 0 while USER_TIMEBASE_NONE holds.
 *
 * Policy:
 *   - Always set CNTKCTL_EL1_PL0VCTEN (EL0VCTEN = 1) so EL0 MRS CNTVCT_EL0
 *     and MRS CNTFRQ_EL0 succeed directly at consistent hardware 19.2 MHz.
 *   - Keep CNTKCTL_EL1_PL0PCTEN cleared when user_timebase_type() ==
 *     USER_TIMEBASE_NONE so EL0 CNTPCT_EL0 traps safely at EL1 instead of
 *     exposing an unguarded physical counter read under Gunyah EL2.
 *   - Keep user_timebase_type() == USER_TIMEBASE_NONE intact so all Apple
 *     Mach timebase callers continue hitting the 24 MHz 5/4 SVC fast-trap.
 */
#ifndef _ARM64_EL0_CNTKCTL_POLICY_H_
#define _ARM64_EL0_CNTKCTL_POLICY_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ARM64_CNTKCTL_USER_TIMEBASE_NONE 0u

static inline uint64_t
arm64_cntkctl_apply_el0_policy(uint64_t cntkctl, uint8_t user_tb_type,
    uint64_t pl0pcten_mask, uint64_t pl0vcten_mask)
{
	if (user_tb_type != ARM64_CNTKCTL_USER_TIMEBASE_NONE) {
		cntkctl |= (pl0pcten_mask | pl0vcten_mask);
	} else {
		cntkctl |= pl0vcten_mask;
		cntkctl &= ~pl0pcten_mask;
	}
	return cntkctl;
}

#ifdef __cplusplus
}
#endif

#endif /* _ARM64_EL0_CNTKCTL_POLICY_H_ */
