/*
 * annibale_hwkm.h - Kernel-internal SM8750 TrustZone HWKM v2 key-generation and
 * hardware-bound software-secret derivation API for MiniAppleKeyStore (S23).
 */

#ifndef _SYS_ANNIBALE_HWKM_H_
#define _SYS_ANNIBALE_HWKM_H_

#include <stddef.h>
#include <stdint.h>

#define ANNIBALE_HWKM_LT_KEY_SIZE       100u
#define ANNIBALE_HWKM_SW_SECRET_SIZE    32u

#ifdef __cplusplus
extern "C" {
#endif

#if defined(KERNEL) || defined(ANNIBALE_QTEE_HWKM_HOST_TEST)

/*
 * Generate a 100-byte TrustZone HWKM v2 long-term wrapped device key blob.
 * Returns 0 on success (and sets *len_out = 100), or an errno on failure.
 * Acquires qtee_lock internally; MUST NOT be called while holding gAKSLock.
 */
int annibale_qtee_hwkm_generate(uint8_t lt_out[ANNIBALE_HWKM_LT_KEY_SIZE], size_t *len_out);

/*
 * Prepare a persisted 100-byte HWKM long-term wrapped blob and derive its
 * deterministic 32-byte hardware-bound software secret (S_hw).
 * Returns 0 on success, or an errno on failure (sw_out is zeroed on error).
 * Acquires qtee_lock internally; MUST NOT be called while holding gAKSLock.
 */
int annibale_qtee_hwkm_prepare_and_derive(const uint8_t *lt, size_t lt_len,
    uint8_t sw_out[ANNIBALE_HWKM_SW_SECRET_SIZE]);

#endif /* defined(KERNEL) || defined(ANNIBALE_QTEE_HWKM_HOST_TEST) */

#ifdef __cplusplus
}
#endif

#endif /* _SYS_ANNIBALE_HWKM_H_ */
