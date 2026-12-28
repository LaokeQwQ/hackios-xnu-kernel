/*
 * Shared C/C++ contract for the minimal AppleSMC service (iokit/Kernel/AnnibaleSMC.cpp).
 *
 * 23G90 powerd probes and programs native Charge Limit through AppleSMC key 'CHLS'
 * (0x43484c53) using an 80-byte (0x50) SMCKeyData_t structure on selector 2:
 *   byte[0] = target SOC percent (0 = disabled, 1..100 = active cap)
 *   byte[1] = flags (bit 0 = drain, bit 1 = noChargeToFull)
 *
 * The reader side is lock-free (single 64-bit atomic acquire load) so charging
 * policy and diagnostics can query the latest 'CHLS' state without taking IOKit locks.
 */

#ifndef _ANNIBALE_SMC_H_
#define _ANNIBALE_SMC_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ANNIBALE_SMC_CHLS_FLAG_DRAIN             0x01u
#define ANNIBALE_SMC_CHLS_FLAG_NO_CHARGE_TO_FULL 0x02u
#define ANNIBALE_SMC_CHLS_FLAG_VALID_MASK        0x03u

struct annibale_smc_charge_limit {
	uint8_t  soc;       /* 0 = disabled, 1..100 = target SOC percent */
	uint8_t  flags;     /* bit 0 = drain, bit 1 = noChargeToFull */
	uint8_t  written;   /* 1 once written via AppleSMC 'CHLS' */
	uint8_t  reserved;
	uint32_t gen;       /* monotonic write generation (0 before first write) */
};

#ifdef __cplusplus
static_assert(sizeof(struct annibale_smc_charge_limit) == 8,
    "annibale_smc_charge_limit size");
#else
_Static_assert(sizeof(struct annibale_smc_charge_limit) == 8,
    "annibale_smc_charge_limit size");
#endif

typedef void (*annibale_smc_chls_cb_t)(uint8_t soc, uint8_t flags, uint32_t gen);

bool AnnibaleSMCStart(void);
void annibale_smc_get_charge_limit(struct annibale_smc_charge_limit *out);
/* Callback must remain valid for kernel lifetime (e.g., static wake function). */
void annibale_smc_set_chls_callback(annibale_smc_chls_cb_t cb);

#ifdef __cplusplus
}
#endif

#endif /* _ANNIBALE_SMC_H_ */
