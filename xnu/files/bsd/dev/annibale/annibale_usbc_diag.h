/*
 * GH #31 / S8: Pure C11/C++17 Type-C OTG 5 V source guard and passive PMIC GLINK
 * UCSI (owner 32779) / Altmode (owner 32782) RX telemetry observer for REDMI K90
 * (annibale / SM8750).
 *
 * Verified against K90 OS3.0.303.0 vendor_dlkm/mca_qcom_subpmic_proxy.ko:
 *   - MCA_NOTIFY_ENABLE_BOOST (3) and MCA_NOTIFY_OTG_CP_CONFIG (10) fire when ADSP
 *     charger_pd enables 5 V OTG VBUS boost for a UFP peripheral (e.g. USB-C DAC
 *     headset with Rd on CC1/CC2).
 *   - MCA property 0x200d (R4, qcom_subpmic_get_otg_boost_enable_status @ 0x18d8)
 *     and 0x200e (R4, qcom_subpmic_get_otg_gate_enable_status @ 0x1888) report live
 *     OTG boost and OTG gate state.
 *   - Without this guard, 5 V OTG VBUS (> 4.0 V) causes external_power() to report
 *     ExternalConnected=true and causes Buck charger writes (CHG_ENABLE=1) while
 *     ADSP is sourcing 5 V OTG power.
 *
 * Strictly zero MMIO, zero locks, zero PMIC GLINK TX: safe for both XNU kernel
 * inclusion (annibale_charger_mca.inc) and standalone host ASan/UBSan tests.
 */
#ifndef ANNIBALE_USBC_DIAG_H
#define ANNIBALE_USBC_DIAG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

/* PMIC GLINK non-BATTMGR owners observed on PMIC_RTR_ADSP_APPS. */
#define ANNIBALE_GLINK_OWNER_UCSI        32779u  /* 0x800b: qcom,ucsi_glink */
#define ANNIBALE_GLINK_OWNER_ALTMODE     32782u  /* 0x800e: qcom,pmic_glink_altmode */

/* UCSI PMIC GLINK opcodes and exact wire sizes (matches AnnibaleUsbDwc3Hw.h). */
#define ANNIBALE_UCSI_OP_READ            0x11u
#define ANNIBALE_UCSI_OP_WRITE           0x12u
#define ANNIBALE_UCSI_OP_NOTIFY          0x13u
#define ANNIBALE_UCSI_HDR_SIZE           12u
#define ANNIBALE_UCSI_READ_RSP_SIZE      64u
#define ANNIBALE_UCSI_WRITE_RSP_SIZE     16u
#define ANNIBALE_UCSI_NOTIFY_SIZE        24u

#define ANNIBALE_UCSI_CCI_LEN(cci)       (((cci) >> 8) & 0xffu)
#define ANNIBALE_UCSI_CCI_ERROR          (1u << 30)
#define ANNIBALE_UCSI_CCI_COMPLETE       (1u << 31)
#define ANNIBALE_UCSI_CONN_STATUS_LEN    9u      /* GET_CONNECTOR_STATUS payload size */

#define ANNIBALE_UCSI_FLAGS_CONNECTED    (1u << 3)
#define ANNIBALE_UCSI_FLAGS_PWR_SRC      (1u << 4)
#define ANNIBALE_UCSI_FLAGS_PARTNER_USB  (1u << 5)
#define ANNIBALE_UCSI_PTYPE_SHIFT        13u
#define ANNIBALE_UCSI_PTYPE_MASK         0x7u

/* Headset classification matching enum annibale_usbc_headset_kind. */
#define ANNIBALE_USBC_HS_NONE            0u
#define ANNIBALE_USBC_HS_DIGITAL_UAC     1u
#define ANNIBALE_USBC_HS_ANALOG_ACC      2u
#define ANNIBALE_USBC_HS_HOST_CHARGER    3u
#define ANNIBALE_USBC_HS_UNKNOWN         4u

/* MCA OTG notification IDs and XM/CHGR constants matching annibale_charger_*.inc. */
#define ANNIBALE_OTG_NOTIFY_BOOST        3u
#define ANNIBALE_OTG_NOTIFY_CP_CFG       10u
#define ANNIBALE_OTG_XM_UNKNOWN          0
#define ANNIBALE_OTG_CHGR_DISABLE        7

struct annibale_otg_source_state {
	bool     notify_enable_boost;
	bool     notify_otg_cp_cfg;
	uint64_t notify_boost_at;
	uint64_t notify_cp_at;
	uint32_t notify_boost_count;
	uint32_t notify_cp_count;
	uint32_t short_otg_notices;
};

struct annibale_usbc_glink_obs {
	uint32_t ucsi_rx_count;
	uint32_t ucsi_notify_count;
	uint32_t ucsi_read_count;
	uint32_t ucsi_write_rsp_count;
	uint32_t ucsi_bad_count;
	uint32_t ucsi_last_op;
	uint32_t ucsi_last_len;
	uint32_t ucsi_last_ret;
	uint32_t ucsi_last_cci;
	uint32_t ucsi_last_notify;
	uint32_t ucsi_last_receiver;
	uint16_t ucsi_version;
	bool     ucsi_conn_valid;
	bool     ucsi_connected;
	bool     ucsi_power_source;
	bool     ucsi_usb_partner;
	uint8_t  ucsi_partner_type;
	uint8_t  ucsi_headset_kind;
	uint16_t ucsi_conn_change;
	uint16_t ucsi_conn_flags;
	uint32_t altmode_rx_count;
	uint32_t altmode_last_op;
	uint32_t altmode_last_len;
	uint32_t altmode_last_w3;
	uint32_t altmode_last_w4;
	uint32_t altmode_last_w5;
	uint32_t other_rx_count;
	uint32_t other_last_owner;
	void     (*ucsi_rx_cb)(const void *data, uint32_t len);
};

static inline uint16_t
annibale_usbc_diag_le16(const uint8_t *p)
{
	return (uint16_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8));
}

static inline uint32_t
annibale_usbc_diag_le32(const uint8_t *p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
	       ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline uint8_t
annibale_usbc_diag_classify(bool connected, uint8_t partner_type)
{
	if (!connected) {
		return ANNIBALE_USBC_HS_NONE;
	}
	switch (partner_type) {
	case 2u: /* UFP */
	case 4u: /* PoweredCable + UFP */
		return ANNIBALE_USBC_HS_DIGITAL_UAC;
	case 6u: /* AudioAccessory */
		return ANNIBALE_USBC_HS_ANALOG_ACC;
	case 1u: /* DFP */
	case 3u: /* PoweredCable (no UFP) */
	case 5u: /* DebugAccessory */
		return ANNIBALE_USBC_HS_HOST_CHARGER;
	default:
		return ANNIBALE_USBC_HS_UNKNOWN;
	}
}

/*
 * Update OTG source state from a PMIC GLINK BATTMGR notification.
 * Short 16 B notifications carry no value and must never clear an active boost flag.
 */
static inline void
annibale_otg_on_notify(struct annibale_otg_source_state *st, uint32_t notify_id,
    bool has_value, int32_t val, uint64_t now)
{
	if (st == NULL) {
		return;
	}
	if (notify_id != ANNIBALE_OTG_NOTIFY_BOOST && notify_id != ANNIBALE_OTG_NOTIFY_CP_CFG) {
		return;
	}
	if (!has_value) {
		st->short_otg_notices++;
		return;
	}
	if (notify_id == ANNIBALE_OTG_NOTIFY_BOOST) {
		st->notify_boost_count++;
		st->notify_enable_boost = (val != 0);
		st->notify_boost_at = now;
	} else {
		st->notify_cp_count++;
		st->notify_otg_cp_cfg = (val != 0);
		st->notify_cp_at = now;
	}
}

/*
 * Decide whether the phone is actively sourcing 5 V OTG VBUS power.
 * - Positive recent DSP readback (0x200d boost or 0x200e gate != 0) is authoritative true.
 * - A fresh 0x200d == 0 readback taken at or after the last boost notification clears
 *   a stale notification unless 0x200e gate is still non-zero.
 * - A stale 0x200d == 0 read BEFORE a newer MCA_NOTIFY_ENABLE_BOOST(1) must not mask it.
 */
static inline bool
annibale_otg_is_sourcing(const struct annibale_otg_source_state *st,
    bool boost_ok, uint64_t boost_at, int32_t boost_val,
    bool gate_ok, uint64_t gate_at, int32_t gate_val)
{
	(void)gate_at;
	if (boost_ok && boost_val != 0) {
		return true;
	}
	if (gate_ok && gate_val != 0) {
		return true;
	}
	if (st == NULL) {
		return false;
	}
	if (boost_ok && boost_val == 0 && boost_at >= st->notify_boost_at &&
	    (!gate_ok || gate_val == 0)) {
		return false;
	}
	return st->notify_enable_boost;
}

/*
 * Decide whether the battery poller should query MCA 0x200d/0x200e.
 * Zero extra GLINK reads during normal charging (known charger type or active CHGR)
 * and unplugged idle (VBUS <= 4 V). Polls only when OTG boost was notified or when
 * 5 V VBUS is present with unknown charger type and disabled CHGR (boot-with-OTG case).
 */
static inline bool
annibale_otg_should_poll(const struct annibale_otg_source_state *st,
    bool vbus_present, bool type_valid, int32_t xm_type,
    bool chgr_valid, int32_t chgr_state)
{
	if (st != NULL && (st->notify_enable_boost || st->notify_otg_cp_cfg)) {
		return true;
	}
	return vbus_present &&
	    (!type_valid || xm_type == ANNIBALE_OTG_XM_UNKNOWN) &&
	    (chgr_valid && chgr_state == ANNIBALE_OTG_CHGR_DISABLE);
}

/*
 * Passively decode a non-BATTMGR PMIC_RTR_ADSP_APPS RX packet into read-only
 * telemetry without sending any TX or altering GLINK intent ownership.
 */
static inline void
annibale_usbc_glink_observe(struct annibale_usbc_glink_obs *obs, const void *data, uint32_t len)
{
	if (obs == NULL || data == NULL || len < ANNIBALE_UCSI_HDR_SIZE) {
		return;
	}
	const uint8_t *raw = (const uint8_t *)data;
	uint32_t owner = annibale_usbc_diag_le32(raw + 0u);
	uint32_t opcode = annibale_usbc_diag_le32(raw + 8u);

	if (owner == ANNIBALE_GLINK_OWNER_UCSI) {
		obs->ucsi_rx_count++;
		obs->ucsi_last_op = opcode;
		obs->ucsi_last_len = len;
		if (opcode == ANNIBALE_UCSI_OP_NOTIFY && len == ANNIBALE_UCSI_NOTIFY_SIZE) {
			obs->ucsi_notify_count++;
			obs->ucsi_last_notify = annibale_usbc_diag_le32(raw + 12u);
			obs->ucsi_last_receiver = annibale_usbc_diag_le32(raw + 16u);
		} else if (opcode == ANNIBALE_UCSI_OP_WRITE && len == ANNIBALE_UCSI_WRITE_RSP_SIZE) {
			obs->ucsi_write_rsp_count++;
			obs->ucsi_last_ret = annibale_usbc_diag_le32(raw + 12u);
		} else if (opcode == ANNIBALE_UCSI_OP_READ && len == ANNIBALE_UCSI_READ_RSP_SIZE) {
			obs->ucsi_read_count++;
			uint32_t ret_code = annibale_usbc_diag_le32(raw + 60u);
			obs->ucsi_last_ret = ret_code;
			if (ret_code == 0u) {
				const uint8_t *buf = raw + 12u;
				uint32_t cci = annibale_usbc_diag_le32(buf + 4u);
				obs->ucsi_version = annibale_usbc_diag_le16(buf + 0u);
				obs->ucsi_last_cci = cci;
				if ((cci & ANNIBALE_UCSI_CCI_COMPLETE) != 0u &&
				    (cci & ANNIBALE_UCSI_CCI_ERROR) == 0u &&
				    ANNIBALE_UCSI_CCI_LEN(cci) == ANNIBALE_UCSI_CONN_STATUS_LEN) {
					const uint8_t *msg = buf + 16u;
					uint16_t change = annibale_usbc_diag_le16(msg + 0u);
					uint16_t flags = annibale_usbc_diag_le16(msg + 2u);
					bool conn = (flags & ANNIBALE_UCSI_FLAGS_CONNECTED) != 0u;
					uint8_t ptype = (uint8_t)((flags >> ANNIBALE_UCSI_PTYPE_SHIFT) &
					    ANNIBALE_UCSI_PTYPE_MASK);
					obs->ucsi_conn_valid = true;
					obs->ucsi_conn_change = change;
					obs->ucsi_conn_flags = flags;
					obs->ucsi_connected = conn;
					obs->ucsi_power_source = (flags & ANNIBALE_UCSI_FLAGS_PWR_SRC) != 0u;
					obs->ucsi_usb_partner = (flags & ANNIBALE_UCSI_FLAGS_PARTNER_USB) != 0u;
					obs->ucsi_partner_type = ptype;
					obs->ucsi_headset_kind = annibale_usbc_diag_classify(conn, ptype);
				}
			}
		} else {
			obs->ucsi_bad_count++;
		}
		if (obs->ucsi_rx_cb != NULL) {
			obs->ucsi_rx_cb(data, len);
		}
		return;
	}
	if (owner == ANNIBALE_GLINK_OWNER_ALTMODE) {
		obs->altmode_rx_count++;
		obs->altmode_last_op = opcode;
		obs->altmode_last_len = len;
		if (len >= 16u) {
			obs->altmode_last_w3 = annibale_usbc_diag_le32(raw + 12u);
		}
		if (len >= 20u) {
			obs->altmode_last_w4 = annibale_usbc_diag_le32(raw + 16u);
		}
		if (len >= 24u) {
			obs->altmode_last_w5 = annibale_usbc_diag_le32(raw + 20u);
		}
		return;
	}
	obs->other_rx_count++;
	obs->other_last_owner = owner;
}

#ifdef __cplusplus
}
#endif

#endif /* ANNIBALE_USBC_DIAG_H */
