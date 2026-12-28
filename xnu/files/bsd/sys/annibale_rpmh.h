/*
 * Shared SM8750 (annibale) RPMh CMD_DB lookup and Apps RSC DRV2 (0x16520000) active TCS helper.
 *
 * Serializes active TCS0..2 VRM regulator and ARC power-domain level transactions across
 * ADSP, audio smart amplifiers, CAMSS, and Iris VPU drivers.
 */
#ifndef _SYS_ANNIBALE_RPMH_H_
#define _SYS_ANNIBALE_RPMH_H_

#include <stdint.h>
#include <stdbool.h>

#ifdef KERNEL

/* RPMh VRM regulator modes (PMIC5 / PM8550 / PMH8550). */
#define ANNIBALE_RPMH_MODE_NONE 0u
#define ANNIBALE_RPMH_MODE_LPM  4u
#define ANNIBALE_RPMH_MODE_AUTO 6u
#define ANNIBALE_RPMH_MODE_HPM  7u

/* RPMh ARC power-domain corner levels (dt-bindings/power/qcom-rpmpd.h). */
#define ANNIBALE_RPMPD_LEVEL_OFF        0u
#define ANNIBALE_RPMPD_LEVEL_RETENTION  16u
#define ANNIBALE_RPMPD_LEVEL_MIN_SVS    48u
#define ANNIBALE_RPMPD_LEVEL_LOW_SVS    64u
#define ANNIBALE_RPMPD_LEVEL_SVS        128u
#define ANNIBALE_RPMPD_LEVEL_SVS_L1     192u
#define ANNIBALE_RPMPD_LEVEL_NOM        256u
#define ANNIBALE_RPMPD_LEVEL_NOM_L1     320u
#define ANNIBALE_RPMPD_LEVEL_TURBO      384u

uint32_t annibale_cmd_db_lookup(const char *name, const uint8_t **data_out, uint32_t *len_out);
void annibale_rpmh_tcs_lock(void);
void annibale_rpmh_tcs_unlock(void);
/* Caller holds the DRV2 lock. A diagnostic owns the reservation until it verifies cleanup. */
bool annibale_rpmh_tcs_reserve_diagnostic_locked(unsigned slot, const uint32_t addresses[2]);
void annibale_rpmh_tcs_finish_diagnostic_locked(unsigned slot, uint32_t retained_address);
void annibale_rpmh_arc_record_diagnostic_floors(const uint32_t addresses[2], const uint32_t levels[2]);
bool annibale_rpmh_tcs_send(const uint32_t *addrs, const uint32_t *vals, unsigned count);
bool annibale_rpmh_tcs_send_fixed(unsigned slot, const uint32_t *addrs, const uint32_t *vals, unsigned count,
    bool wait_idle);
/* annibale_rpmh_sleep.inc: the last vote sent; one with every other processor stopped. */
bool annibale_rpmh_last(uint32_t address, uint32_t *value);
bool annibale_rpmh_send_late(const uint32_t *addresses, const uint32_t *values, unsigned count);
/* The votes that go with the sleep of the whole chip: made at boot; brought up to date by the last processor to sleep. */
#define ANNIBALE_DDR_SLEEP_MC_SH_DROP   (1u << 0) /* stock MC0=BCM_GONE, SH0=0, SH0 WAKE unwaited */
#define ANNIBALE_DDR_SLEEP_PHY_LDO      (1u << 1) /* stock ldof1/ldog3 SLEEP mode=LPM, en=0 -> WAKE HPM/1 */
#define ANNIBALE_DDR_SLEEP_KEEP_SN4     (1u << 2) /* keep SN4 (pcie_anoc) at active vote in SLEEP TCS */
#define ANNIBALE_DDR_SLEEP_CLKREF_GATE  (1u << 3) /* gate TCSR_PCIE_0_CLKREF_EN while link sleeps in L1.2 */
#define ANNIBALE_DDR_SLEEP_MASK         (ANNIBALE_DDR_SLEEP_MC_SH_DROP | ANNIBALE_DDR_SLEEP_PHY_LDO | \
	ANNIBALE_DDR_SLEEP_KEEP_SN4 | ANNIBALE_DDR_SLEEP_CLKREF_GATE)
bool annibale_rpmh_sleep_start(void);
bool annibale_rpmh_sleep_ready(void);
uint32_t annibale_rpmh_sleep_mode(void);
bool annibale_rpmh_set_sleep_mode(uint32_t mode);
bool annibale_rpmh_regulator(const char *name, uint32_t mv, bool enable, uint32_t mode);
bool annibale_rpmh_arc_vote(const char *name, uint32_t min_level);
bool annibale_rpmh_bcm_vote(const char *name, uint64_t bw_bytes_per_sec, uint32_t raw_vote);

/*
 * Requests of one client; the APPS DRV2 request is their aggregate (annibale_rpmh.c). The two calls above are the
 * LEGACY client's. A level or vote of 0 withdraws the client's request.
 */
#define ANNIBALE_RPMH_CLIENT_LEGACY     0u
#define ANNIBALE_RPMH_CLIENT_MODEM      1u
#define ANNIBALE_RPMH_CLIENT_UFS        2u
#define ANNIBALE_RPMH_CLIENT_APPS       3u      /* the processors' own memory traffic: annibale_ddr.c */
#define ANNIBALE_RPMH_CLIENT_GPU        4u      /* the GMU's clock: adreno8_clock.c */
#define ANNIBALE_RPMH_CLIENT_SOCCP      5u      /* annibale_soccp.inc */
#define ANNIBALE_RPMH_CLIENT_DISPLAY    6u      /* what the lit panel needs besides its own unit's votes */
#define ANNIBALE_RPMH_CLIENT_CAMERA     7u
#define ANNIBALE_RPMH_CLIENT_VIDEO      8u
#define ANNIBALE_RPMH_CLIENTS           9u
bool annibale_rpmh_arc_request(uint32_t client, const char *name, uint32_t min_level);
bool annibale_rpmh_bcm_request(uint32_t client, const char *name, uint32_t vote_x, uint32_t vote_y, bool keepalive);
/* icc-rpmh bcm_aggregate() for one node of BCM `name`: kbps * width / divisor * 1000 / unit, with the BCM's width and
 * unit from CMD_DB. The divisor is the node's buswidth for a peak (times its channels for an average); 0 leaves the
 * width out. */
uint32_t annibale_rpmh_bcm_kbps(const char *name, uint64_t kbps, uint32_t divisor);

/* What a multimedia unit needs to read and write memory: the rails of its network, and the path's bandwidth (0 gives all
 * of it back). HF: by the network's port for units that cannot wait, the camera's and the display's. */
bool annibale_rpmh_multimedia(uint32_t client, uint64_t kbps, bool hf);

enum annibale_rpmh_ipa_icc_result {
	ANNIBALE_RPMH_IPA_ICC_NOT_SUBMITTED,
	ANNIBALE_RPMH_IPA_ICC_COMPLETED,
	ANNIBALE_RPMH_IPA_ICC_UNCONFIRMED,
};
/* The caller serializes the IPA lifetime. A completion covers only the SVS2 active-set ICC request. */
enum annibale_rpmh_ipa_icc_result annibale_rpmh_ipa_icc_active(bool acquire);

#endif /* KERNEL */

#endif /* _SYS_ANNIBALE_RPMH_H_ */
