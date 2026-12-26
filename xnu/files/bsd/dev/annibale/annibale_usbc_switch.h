/*
 * GH #31: Read-only Type-C analog switch probe (fsa4480@42 on QUPv3 SE3, GPIO44/45)
 * and Type-C wired headset classifier (digital UAC vs passive analog accessory)
 * for REDMI K90 (annibale / SM8750).
 *
 * Verified hardware topology (docs/analysis/data/annibale.dts.gz:24802-24840, 2774-2822,
 * 30883; docs/plan/2026-12-20-nonstandard-peripherals-design.md §8):
 *   - Bus: qupv3_se3_i2c (i2c@a8c000), SDA = GPIO44 (qup1_se3_l0), SCL = GPIO45 (qup1_se3_l1).
 *   - Enabled slave: fsa4480@42 (phandle 0x517, status = "ok").
 *   - Disabled slave: wcd939x_i2c@e (phandle 0x516, status = "disabled") -- do NOT probe/write.
 *   - Sound card DTS sets qcom,msm-mbhc-usbc-audio-supported = <0x00>.
 *
 * Safety invariants:
 *   - Strictly READ-ONLY: only reads registers 0x00, 0x04, 0x05, 0x06, 0x07.
 *   - Saves and restores GPIO44/GPIO45 TLMM CFG registers around any open-drain probe
 *     so qup1_se3_l0/l1 pinmux state is preserved bit-for-bit.
 *   - Never touches ldob15, I2S1, hub_i2c0 (GPIO64/65), or audio amp buses.
 *   - Never flips switch registers into analog audio mode until real chip ID, power-on
 *     defaults, Type-C AudioAccessory notification, and WCD939x/ADSP analog path are
 *     verified on hardware.
 */
#ifndef _ANNIBALE_USBC_SWITCH_H_
#define _ANNIBALE_USBC_SWITCH_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ANNIBALE_USBC_SW_SE3_PHYS        0x00a8c000ULL
#define ANNIBALE_USBC_SW_SDA_GPIO        44U
#define ANNIBALE_USBC_SW_SCL_GPIO        45U
#define ANNIBALE_USBC_SW_I2C_ADDR        0x42U

/* Read-only register subset allowed for initial K90 hardware identification. */
#define FSA4480_REG_DEVICE_ID            0x00U
#define FSA4480_REG_SWITCH_ENABLE        0x04U
#define FSA4480_REG_SWITCH_SELECT        0x05U
#define FSA4480_REG_SWITCH_STATUS0       0x06U
#define FSA4480_REG_SWITCH_STATUS1       0x07U

/* Known silicon IDs (fsa4480-i2c.ko probe+0xc0 checks 0xf6 -> DIO4485 variant). */
#define FSA4480_ID_DIO4485               0xf6U
#define FSA4480_ID_FSA4480               0x09U
#define FSA4480_ID_HL5280                0xf1U
#define FSA4480_ID_WAS4780               0x12U

/* Switch enable / select bit patterns from K90 fsa4480-i2c.ko §8.2. */
#define FSA4480_ENABLE_USB_DEFAULT       0x98U   /* chip enable + DN/DP enabled */
#define FSA4480_ENABLE_ANALOG_AUDIO      0x9fU   /* chip enable + L/R/GSBU/AGND enabled */
#define FSA4480_SELECT_USB_DEFAULT       0x18U   /* DN/DP routed to USB */
#define FSA4480_SELECT_ANALOG_AUDIO      0x00U   /* DN/DP routed to L/R analog */

#define FSA4480_STATUS0_DN_MASK          0x03U
#define FSA4480_STATUS0_DP_SHIFT         2U
#define FSA4480_STATUS0_DP_MASK          0x03U
#define FSA4480_STATUS0_ROUTE_OPEN       0x00U
#define FSA4480_STATUS0_ROUTE_USB        0x01U
#define FSA4480_STATUS0_ROUTE_AUDIO      0x02U

/* Status1 values checked by fsa4480_switch_event DP AUX branch (not audio/USB2). */
#define FSA4480_STATUS1_DP_AUX_NORM      0x1cU
#define FSA4480_STATUS1_DP_AUX_FLIP      0x23U

enum annibale_usbc_sw_chip {
	USBC_SW_CHIP_UNKNOWN = 0,
	USBC_SW_CHIP_DIO4485 = 1,   /* 0xf6 */
	USBC_SW_CHIP_FSA4480 = 2,   /* 0x09 */
	USBC_SW_CHIP_HL5280  = 3,   /* 0xf1 */
	USBC_SW_CHIP_WAS4780 = 4,   /* 0x12 */
};

enum annibale_usbc_sw_mode {
	USBC_SW_MODE_UNKNOWN = 0,
	USBC_SW_MODE_USB     = 1,
	USBC_SW_MODE_ANALOG  = 2,
	USBC_SW_MODE_OPEN    = 3,
	USBC_SW_MODE_MIXED   = 4,
};

enum annibale_usbc_headset_kind {
	USBC_HEADSET_NONE               = 0,
	USBC_HEADSET_DIGITAL_UAC        = 1, /* UFP DAC/dongle -> needs USB Host xHCI + UAC */
	USBC_HEADSET_ANALOG_ACCESSORY   = 2, /* CC Ra/Ra passive adapter -> needs fsa4480 + codec path */
	USBC_HEADSET_HOST_OR_CHARGER    = 3, /* DFP / charger / non-audio */
	USBC_HEADSET_UNKNOWN            = 4,
};

enum annibale_usbc_probe_err {
	USBC_PROBE_OK              = 0,
	USBC_PROBE_ERR_NULL        = 1,
	USBC_PROBE_ERR_SE3_BUSY    = 2,
	USBC_PROBE_ERR_USB_BUSY    = 3,
	USBC_PROBE_ERR_I2C_NACK    = 4,
};

struct annibale_usbc_sw_snapshot {
	uint8_t  device_id;
	uint8_t  switch_enable;
	uint8_t  switch_select;
	uint8_t  status0;
	uint8_t  status1;
	uint32_t saved_sda_cfg;
	uint32_t saved_scl_cfg;
	uint8_t  chip;              /* enum annibale_usbc_sw_chip */
	uint8_t  mode;              /* enum annibale_usbc_sw_mode */
	bool     dp_aux_active;
	bool     probed;
};

struct annibale_usbc_probe_ops {
	void     *ctx;
	uint32_t (*tlmm_read_cfg)(void *ctx, uint32_t gpio);
	void     (*tlmm_write_cfg)(void *ctx, uint32_t gpio, uint32_t val);
	bool     (*i2c_read_reg8)(void *ctx, uint32_t sda, uint32_t scl,
	              uint8_t addr7, uint8_t reg, uint8_t *val_out);
};

static inline uint8_t
annibale_usbc_sw_identify_chip(uint8_t dev_id)
{
	switch (dev_id) {
	case FSA4480_ID_DIO4485:
		return USBC_SW_CHIP_DIO4485;
	case FSA4480_ID_FSA4480:
		return USBC_SW_CHIP_FSA4480;
	case FSA4480_ID_HL5280:
		return USBC_SW_CHIP_HL5280;
	case FSA4480_ID_WAS4780:
		return USBC_SW_CHIP_WAS4780;
	default:
		return USBC_SW_CHIP_UNKNOWN;
	}
}

static inline uint8_t
annibale_usbc_sw_decode_mode(uint8_t status0)
{
	uint8_t dn = status0 & FSA4480_STATUS0_DN_MASK;
	uint8_t dp = (status0 >> FSA4480_STATUS0_DP_SHIFT) & FSA4480_STATUS0_DP_MASK;

	if (dn == FSA4480_STATUS0_ROUTE_USB && dp == FSA4480_STATUS0_ROUTE_USB) {
		return USBC_SW_MODE_USB;
	}
	if (dn == FSA4480_STATUS0_ROUTE_AUDIO && dp == FSA4480_STATUS0_ROUTE_AUDIO) {
		return USBC_SW_MODE_ANALOG;
	}
	if (dn == FSA4480_STATUS0_ROUTE_OPEN && dp == FSA4480_STATUS0_ROUTE_OPEN) {
		return USBC_SW_MODE_OPEN;
	}
	return USBC_SW_MODE_MIXED;
}

static inline int
annibale_usbc_sw_can_probe(bool se3_has_other_owner, bool native_usb_transition)
{
	if (se3_has_other_owner) {
		return USBC_PROBE_ERR_SE3_BUSY;
	}
	if (native_usb_transition) {
		return USBC_PROBE_ERR_USB_BUSY;
	}
	return USBC_PROBE_OK;
}

/*
 * Perform a strictly read-only 5-register probe of fsa4480@42 on SE3 (GPIO44/45).
 * Saves and unconditionally restores GPIO44/45 TLMM CFG registers even on NACK so
 * bus pinmux state is never disturbed. Emits zero I2C writes.
 */
static inline int
annibale_usbc_sw_probe_readonly(const struct annibale_usbc_probe_ops *ops,
    bool se3_has_other_owner, bool native_usb_transition,
    struct annibale_usbc_sw_snapshot *out)
{
	if (ops == NULL || out == NULL || ops->tlmm_read_cfg == NULL ||
	    ops->tlmm_write_cfg == NULL || ops->i2c_read_reg8 == NULL) {
		return USBC_PROBE_ERR_NULL;
	}
	int gate = annibale_usbc_sw_can_probe(se3_has_other_owner, native_usb_transition);
	if (gate != USBC_PROBE_OK) {
		return gate;
	}

	uint32_t sda_saved = ops->tlmm_read_cfg(ops->ctx, ANNIBALE_USBC_SW_SDA_GPIO);
	uint32_t scl_saved = ops->tlmm_read_cfg(ops->ctx, ANNIBALE_USBC_SW_SCL_GPIO);
	out->saved_sda_cfg = sda_saved;
	out->saved_scl_cfg = scl_saved;
	out->probed = false;

	static const uint8_t regs[5] = {
		FSA4480_REG_DEVICE_ID,
		FSA4480_REG_SWITCH_ENABLE,
		FSA4480_REG_SWITCH_SELECT,
		FSA4480_REG_SWITCH_STATUS0,
		FSA4480_REG_SWITCH_STATUS1,
	};
	uint8_t vals[5] = { 0, 0, 0, 0, 0 };
	bool ok = true;
	for (size_t i = 0; i < 5U; i++) {
		if (!ops->i2c_read_reg8(ops->ctx, ANNIBALE_USBC_SW_SDA_GPIO,
		    ANNIBALE_USBC_SW_SCL_GPIO, ANNIBALE_USBC_SW_I2C_ADDR, regs[i], &vals[i])) {
			ok = false;
			break;
		}
	}

	/* Always restore original GPIO44/45 TLMM CFG before returning. */
	ops->tlmm_write_cfg(ops->ctx, ANNIBALE_USBC_SW_SDA_GPIO, sda_saved);
	ops->tlmm_write_cfg(ops->ctx, ANNIBALE_USBC_SW_SCL_GPIO, scl_saved);

	if (!ok) {
		return USBC_PROBE_ERR_I2C_NACK;
	}

	out->device_id = vals[0];
	out->switch_enable = vals[1];
	out->switch_select = vals[2];
	out->status0 = vals[3];
	out->status1 = vals[4];
	out->chip = annibale_usbc_sw_identify_chip(out->device_id);
	out->mode = annibale_usbc_sw_decode_mode(out->status0);
	/* DP AUX status1 values (0x1c/0x23) are tracked separately, never used for USB2/audio routing. */
	out->dp_aux_active = (out->status1 == FSA4480_STATUS1_DP_AUX_NORM ||
	    out->status1 == FSA4480_STATUS1_DP_AUX_FLIP);
	out->probed = true;
	return USBC_PROBE_OK;
}

/*
 * Classify a Type-C attachment for #31 using UCSI partner type (design doc §6.1 /
 * nonstandard-peripherals-design §8.1).
 * Note: digital UAC headsets report UFP (2) or PoweredCable+UFP (4) and MUST NOT
 * trigger analog switch writes on fsa4480@42.
 */
static inline uint8_t
annibale_usbc_classify_headset(bool connected, uint8_t ucsi_partner_type)
{
	if (!connected) {
		return USBC_HEADSET_NONE;
	}
	switch (ucsi_partner_type) {
	case 2U: /* UCSI_PARTNER_UFP */
	case 4U: /* UCSI_PARTNER_POWERED_CABLE_UFP */
		return USBC_HEADSET_DIGITAL_UAC;
	case 6U: /* UCSI_PARTNER_AUDIO_ACCESSORY */
		return USBC_HEADSET_ANALOG_ACCESSORY;
	case 1U: /* UCSI_PARTNER_DFP */
	case 3U: /* UCSI_PARTNER_POWERED_CABLE_NO */
	case 5U: /* UCSI_PARTNER_DEBUG_ACCESSORY */
		return USBC_HEADSET_HOST_OR_CHARGER;
	default:
		return USBC_HEADSET_UNKNOWN;
	}
}

#ifdef __cplusplus
}
#endif

#endif /* _ANNIBALE_USBC_SWITCH_H_ */
