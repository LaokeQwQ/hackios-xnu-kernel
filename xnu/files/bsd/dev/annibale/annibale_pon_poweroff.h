/*
 * Standalone Wave 3 helper for clean K90 shutdown (#40-8 / P20) and one-shot
 * darwin_nvram OS boot-next signaling (#120 P3 reboot-to-Android switcher).
 *
 * PMK8550 pon_hlos@1300 registers verified from annibale_pon_log.inc,
 * annibale.dts.gz, and K90 boot telemetry (type 0x01, subtype 0x09,
 * PS_HOLD_RST_CTL 0x52 [3:0], PS_HOLD_RST_CTL2 0x53 [7]).
 *
 * darwin_nvram block map (4096-byte blocks on 32 MiB UFS LUN 0 partition):
 *   [0x0000, 0x4000) : Apple IODTNVRAM CHRP banks (2 x 8 KiB)
 *   [0x4000, 0x5000) : Loader one-shot Fastboot latch (NVRAM_FASTBOOT_AT "ANNFAST1")
 *   [0x5000, 0x6000) : One-shot OS boot-next record (ANNIBALE_BOOT_NEXT_AT "ANNBNXT1")
 *   [0x1000000, ...) : Persistent kernel panic / klog ring (NVRAM_KLOG_AT)
 */
#ifndef _ANNIBALE_PON_POWEROFF_H_
#define _ANNIBALE_PON_POWEROFF_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- Part A: PMK8550 pon_hlos@1300 Gen3 PS_HOLD configuration ---- */

#define ANNIBALE_PON_HLOS_PPID                  0x013u
#define ANNIBALE_PON_HLOS_EE_APPS               0u
#define ANNIBALE_PON_HLOS_REG_TYPE              0x04u
#define ANNIBALE_PON_HLOS_REG_SUBTYPE           0x05u
#define ANNIBALE_PON_HLOS_REG_PS_HOLD_CTL       0x52u
#define ANNIBALE_PON_HLOS_REG_PS_HOLD_CTL2      0x53u

#define ANNIBALE_PON_HLOS_EXPECTED_TYPE         0x01u
#define ANNIBALE_PON_HLOS_EXPECTED_SUBTYPE      0x09u
#define ANNIBALE_PON_HLOS_TYPE_MASK             0x0fu
#define ANNIBALE_PON_HLOS_ENABLE_BIT            0x80u
/* Minimum 3 sleep-clock cycles (32.768 kHz ~= 91.6 us) after disabling CTL2. */
#define ANNIBALE_PON_PS_HOLD_DISABLE_DELAY_US   100u

#define ANNIBALE_PON_RST_WARM                   1u
#define ANNIBALE_PON_RST_SHUTDOWN               4u
#define ANNIBALE_PON_RST_HARD                   7u

enum annibale_pon_err {
	ANNIBALE_PON_OK = 0,
	ANNIBALE_PON_ERR_ARGS,
	ANNIBALE_PON_ERR_OWNER,
	ANNIBALE_PON_ERR_RESET_TYPE,
	ANNIBALE_PON_ERR_IDENTITY,
	ANNIBALE_PON_ERR_BUS,
	ANNIBALE_PON_ERR_READBACK
};

struct annibale_pon_ops {
	void *ctx;
	bool (*spmi_read)(void *ctx, uint16_t ppid, uint8_t reg, uint8_t *buf, uint8_t len);
	bool (*spmi_write)(void *ctx, uint16_t ppid, uint8_t reg, const uint8_t *buf, uint8_t len);
	void (*delay_us)(void *ctx, uint32_t us);
};

struct annibale_pon_ps_hold_result {
	uint8_t type;
	uint8_t subtype;
	uint8_t orig_ctl;
	uint8_t orig_ctl2;
	uint8_t final_ctl;
	uint8_t final_ctl2;
};

static inline bool
annibale_pon_reset_type_valid(uint8_t reset_type)
{
	return reset_type == ANNIBALE_PON_RST_WARM ||
	    reset_type == ANNIBALE_PON_RST_SHUTDOWN ||
	    reset_type == ANNIBALE_PON_RST_HARD;
}

/*
 * Configure PMK8550 pon_hlos PS_HOLD reset action following Qualcomm GEN3 sequence:
 *   1) Verify EE 0 ownership and exact type=0x01, subtype=0x09 (zero writes on mismatch).
 *   2) Clear CTL2[7] (disable), wait 100 us (3+ sleep clock cycles).
 *   3) RMW CTL[3:0] preserving upper nibble CTL[7:4].
 *   4) Set CTL2[7] (enable) preserving CTL2[6:0].
 *   5) Read back CTL and CTL2 and confirm exact match.
 */
static inline enum annibale_pon_err
annibale_pon_configure_ps_hold(const struct annibale_pon_ops *ops, uint8_t owner,
    uint8_t reset_type, struct annibale_pon_ps_hold_result *out)
{
	if (ops == NULL || ops->spmi_read == NULL || ops->spmi_write == NULL || ops->delay_us == NULL) {
		return ANNIBALE_PON_ERR_ARGS;
	}
	if (!annibale_pon_reset_type_valid(reset_type)) {
		return ANNIBALE_PON_ERR_RESET_TYPE;
	}
	if (owner != ANNIBALE_PON_HLOS_EE_APPS) {
		return ANNIBALE_PON_ERR_OWNER;
	}

	uint8_t id[2] = { 0u, 0u };
	if (!ops->spmi_read(ops->ctx, ANNIBALE_PON_HLOS_PPID, ANNIBALE_PON_HLOS_REG_TYPE, id, 2u)) {
		return ANNIBALE_PON_ERR_BUS;
	}
	if (id[0] != ANNIBALE_PON_HLOS_EXPECTED_TYPE || id[1] != ANNIBALE_PON_HLOS_EXPECTED_SUBTYPE) {
		if (out != NULL) {
			out->type = id[0];
			out->subtype = id[1];
		}
		return ANNIBALE_PON_ERR_IDENTITY;
	}

	uint8_t orig_ctl = 0u, orig_ctl2 = 0u;
	if (!ops->spmi_read(ops->ctx, ANNIBALE_PON_HLOS_PPID, ANNIBALE_PON_HLOS_REG_PS_HOLD_CTL, &orig_ctl, 1u) ||
	    !ops->spmi_read(ops->ctx, ANNIBALE_PON_HLOS_PPID, ANNIBALE_PON_HLOS_REG_PS_HOLD_CTL2, &orig_ctl2, 1u)) {
		return ANNIBALE_PON_ERR_BUS;
	}

	uint8_t dis_ctl2 = (uint8_t)(orig_ctl2 & (uint8_t)(~ANNIBALE_PON_HLOS_ENABLE_BIT));
	uint8_t new_ctl = (uint8_t)((orig_ctl & (uint8_t)(~ANNIBALE_PON_HLOS_TYPE_MASK)) |
	    (reset_type & ANNIBALE_PON_HLOS_TYPE_MASK));
	uint8_t new_ctl2 = (uint8_t)(orig_ctl2 | ANNIBALE_PON_HLOS_ENABLE_BIT);

	if (!ops->spmi_write(ops->ctx, ANNIBALE_PON_HLOS_PPID, ANNIBALE_PON_HLOS_REG_PS_HOLD_CTL2, &dis_ctl2, 1u)) {
		return ANNIBALE_PON_ERR_BUS;
	}
	ops->delay_us(ops->ctx, ANNIBALE_PON_PS_HOLD_DISABLE_DELAY_US);
	if (!ops->spmi_write(ops->ctx, ANNIBALE_PON_HLOS_PPID, ANNIBALE_PON_HLOS_REG_PS_HOLD_CTL, &new_ctl, 1u) ||
	    !ops->spmi_write(ops->ctx, ANNIBALE_PON_HLOS_PPID, ANNIBALE_PON_HLOS_REG_PS_HOLD_CTL2, &new_ctl2, 1u)) {
		return ANNIBALE_PON_ERR_BUS;
	}

	uint8_t rb_ctl = 0u, rb_ctl2 = 0u;
	if (!ops->spmi_read(ops->ctx, ANNIBALE_PON_HLOS_PPID, ANNIBALE_PON_HLOS_REG_PS_HOLD_CTL, &rb_ctl, 1u) ||
	    !ops->spmi_read(ops->ctx, ANNIBALE_PON_HLOS_PPID, ANNIBALE_PON_HLOS_REG_PS_HOLD_CTL2, &rb_ctl2, 1u)) {
		return ANNIBALE_PON_ERR_BUS;
	}
	if (out != NULL) {
		out->type = id[0];
		out->subtype = id[1];
		out->orig_ctl = orig_ctl;
		out->orig_ctl2 = orig_ctl2;
		out->final_ctl = rb_ctl;
		out->final_ctl2 = rb_ctl2;
	}
	if (rb_ctl != new_ctl || rb_ctl2 != new_ctl2) {
		return ANNIBALE_PON_ERR_READBACK;
	}
	return ANNIBALE_PON_OK;
}

/* ---- Part B: Loader power-off execution policy ---- */

#define ANNIBALE_PSCI_SYSTEM_OFF                0x84000008u
#define ANNIBALE_PSCI_SYSTEM_RESET              0x84000009u
#define ANNIBALE_PSCI_FEATURES                  0x8400000au
/* Mu-Silicium scm_sip_interface.h:2079-2093: monitor-mode SPMI disable + PS_HOLD deassert. */
#define ANNIBALE_TZ_POWER_SPMI_DISABLE_BUS          0x02000902u
#define ANNIBALE_TZ_POWER_SPMI_DISABLE_BUS_SMC64    0xC2000902u
#define ANNIBALE_TZ_POWER_SPMI_DISABLE_BUS_PARAM_ID 0x00000001u

enum annibale_poweroff_action {
	ANNIBALE_POWEROFF_STAY_FASTBOOT = 0,
	ANNIBALE_POWEROFF_PSCI_SYSTEM_OFF,
	ANNIBALE_POWEROFF_TZ_SPMI_PS_HOLD,
	ANNIBALE_POWEROFF_HALT_NO_REBOOT
};

/*
 * Select loader action on LOADER_INTENT_POWEROFF.
 * USB-hosted runs remain in idle Fastboot so developer automation stays attached.
 * Unplugged runs prefer PSCI_SYSTEM_OFF, then TZ SPMI+PS_HOLD only when PON
 * PS_HOLD was verified as SHUTDOWN, and never silently convert power-off into a reboot.
 */
static inline enum annibale_poweroff_action
annibale_poweroff_plan(bool usb_connected, bool psci_system_off_supported, bool pon_shutdown_verified)
{
	if (usb_connected) {
		return ANNIBALE_POWEROFF_STAY_FASTBOOT;
	}
	if (psci_system_off_supported) {
		return ANNIBALE_POWEROFF_PSCI_SYSTEM_OFF;
	}
	if (pon_shutdown_verified) {
		return ANNIBALE_POWEROFF_TZ_SPMI_PS_HOLD;
	}
	return ANNIBALE_POWEROFF_HALT_NO_REBOOT;
}

/* ---- Part C: One-shot darwin_nvram OS boot-next block codec (#120 P3) ---- */

#define ANNIBALE_BOOT_NEXT_AT                   0x5000u /* block 5; disjoint from 0x4000 ANNFAST1 */
#define ANNIBALE_BOOT_NEXT_BLOCK_BYTES          4096u
#define ANNIBALE_BOOT_NEXT_MAGIC                0x3154584e424e4e41ULL /* "ANNBNXT1" LE */
#define ANNIBALE_BOOT_NEXT_VERSION              1u
#define ANNIBALE_BOOT_NEXT_FLAG_ONE_SHOT        (1u << 0)

enum annibale_boot_next_target {
	ANNIBALE_BOOT_NEXT_NONE = 0,
	ANNIBALE_BOOT_NEXT_ANDROID = 1,
	ANNIBALE_BOOT_NEXT_FASTBOOT = 2,
	ANNIBALE_BOOT_NEXT_IOS = 3
};

struct annibale_boot_next_record {
	uint64_t magic;
	uint32_t version;
	uint32_t target;
	uint32_t flags;
	uint32_t seq;
	uint8_t  reserved[36];
	uint32_t crc32;
};

#if defined(__cplusplus)
static_assert(sizeof(struct annibale_boot_next_record) == 64u, "annibale_boot_next_record must be 64 bytes");
#else
_Static_assert(sizeof(struct annibale_boot_next_record) == 64u, "annibale_boot_next_record must be 64 bytes");
#endif

static inline uint32_t
annibale_bnxt_get_le32(const uint8_t *p)
{
	return (uint32_t)p[0] |
	    ((uint32_t)p[1] << 8) |
	    ((uint32_t)p[2] << 16) |
	    ((uint32_t)p[3] << 24);
}

static inline uint64_t
annibale_bnxt_get_le64(const uint8_t *p)
{
	return (uint64_t)annibale_bnxt_get_le32(p) |
	    ((uint64_t)annibale_bnxt_get_le32(p + 4) << 32);
}

static inline void
annibale_bnxt_put_le32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)(v & 0xffu);
	p[1] = (uint8_t)((v >> 8) & 0xffu);
	p[2] = (uint8_t)((v >> 16) & 0xffu);
	p[3] = (uint8_t)((v >> 24) & 0xffu);
}

static inline void
annibale_bnxt_put_le64(uint8_t *p, uint64_t v)
{
	annibale_bnxt_put_le32(p, (uint32_t)(v & 0xffffffffu));
	annibale_bnxt_put_le32(p + 4, (uint32_t)(v >> 32));
}

static inline uint32_t
annibale_boot_next_crc32(const uint8_t *data, size_t len)
{
	uint32_t crc = 0xffffffffu;
	for (size_t i = 0u; i < len; i++) {
		crc ^= (uint32_t)data[i];
		for (unsigned bit = 0u; bit < 8u; bit++) {
			uint32_t mask = (crc & 1u) != 0u ? 0xedb88320u : 0u;
			crc = (crc >> 1) ^ mask;
		}
	}
	return ~crc;
}

static inline bool
annibale_boot_next_target_valid(uint32_t target)
{
	return target == ANNIBALE_BOOT_NEXT_ANDROID ||
	    target == ANNIBALE_BOOT_NEXT_FASTBOOT ||
	    target == ANNIBALE_BOOT_NEXT_IOS;
}

static inline void
annibale_boot_next_clear(uint8_t *blk, size_t blk_size)
{
	if (blk == NULL) {
		return;
	}
	for (size_t i = 0u; i < blk_size; i++) {
		blk[i] = 0u;
	}
}

static inline bool
annibale_boot_next_encode(uint8_t *blk, size_t blk_size, uint32_t target, uint32_t seq)
{
	if (blk == NULL || blk_size < ANNIBALE_BOOT_NEXT_BLOCK_BYTES || !annibale_boot_next_target_valid(target)) {
		return false;
	}
	annibale_boot_next_clear(blk, blk_size);
	annibale_bnxt_put_le64(blk + 0u, ANNIBALE_BOOT_NEXT_MAGIC);
	annibale_bnxt_put_le32(blk + 8u, ANNIBALE_BOOT_NEXT_VERSION);
	annibale_bnxt_put_le32(blk + 12u, target);
	annibale_bnxt_put_le32(blk + 16u, ANNIBALE_BOOT_NEXT_FLAG_ONE_SHOT);
	annibale_bnxt_put_le32(blk + 20u, seq);
	uint32_t crc = annibale_boot_next_crc32(blk, 60u);
	annibale_bnxt_put_le32(blk + 60u, crc);
	return true;
}

static inline bool
annibale_boot_next_decode(const uint8_t *blk, size_t blk_size, struct annibale_boot_next_record *out)
{
	if (blk == NULL || blk_size < sizeof(struct annibale_boot_next_record) || out == NULL) {
		return false;
	}
	uint64_t magic = annibale_bnxt_get_le64(blk + 0u);
	uint32_t version = annibale_bnxt_get_le32(blk + 8u);
	uint32_t target = annibale_bnxt_get_le32(blk + 12u);
	uint32_t flags = annibale_bnxt_get_le32(blk + 16u);
	uint32_t seq = annibale_bnxt_get_le32(blk + 20u);
	uint32_t stored_crc = annibale_bnxt_get_le32(blk + 60u);

	if (magic != ANNIBALE_BOOT_NEXT_MAGIC ||
	    version != ANNIBALE_BOOT_NEXT_VERSION ||
	    !annibale_boot_next_target_valid(target) ||
	    flags != ANNIBALE_BOOT_NEXT_FLAG_ONE_SHOT) {
		return false;
	}
	for (size_t i = 24u; i < 60u; i++) {
		if (blk[i] != 0u) {
			return false;
		}
	}
	if (annibale_boot_next_crc32(blk, 60u) != stored_crc) {
		return false;
	}

	out->magic = magic;
	out->version = version;
	out->target = target;
	out->flags = flags;
	out->seq = seq;
	for (size_t i = 0u; i < sizeof(out->reserved); i++) {
		out->reserved[i] = 0u;
	}
	out->crc32 = stored_crc;
	return true;
}

#ifdef __cplusplus
}
#endif

#endif /* _ANNIBALE_PON_POWEROFF_H_ */
