/*
 * Pure C11/C++17 Stage 2 read-only hardware probe decoders, Stage 2/3 dual-NTC
 * connector antiburn evaluator, Stage 3A fixed-9V Buck eligibility checks, and
 * Stage 4 native 'CHLS' charge-limit policy helper for REDMI K90 (annibale, SM8750).
 *
 * Binary-verified against K90 OS3.0.303.0.WPKCNXM vendor_dlkm modules and K90 DTS:
 *   - bq27z561.ko: __fg_mac_read_block (0x7554), fg_get_device_name (0x3688),
 *     bq_fg_probe cell vendor table (0x9ce8..0x9df8, .rodata+0x118)
 *   - sc8581_sy6541.ko: sc8581_probe (0x6e4..0xd00), is_sy6541_cp (0x6a34),
 *     cp_get_adc_data (0x2808 SC / 0x2a84 SY, jump tables .rodata+0x0/+0x9),
 *     ops_cp_get_charge_enable (0x4044/0x40e4), ops_cp_get_mode (0x49bc/0x4a78),
 *     ops_cp_get_int_stat (0x50ec/0x521c), ops_cp_get_errorhl_stat (0x534c/0x5424),
 *     ops_cp_get_tdie (0x57f8 SC8585 / 0x592c SY6541)
 *   - mca_strategy_buckchg.ko: stategy_buckchg_is_pdo_9v (0x5b7c),
 *     strategy_buck_update_req_volt (0x5d60)
 *   - mca_connector_antiburn.ko & annibale.dts.gz (connector_antiburn L34042..34064)
 *
 * Zero hardware register writes occur here. Callers perform strictly read-only
 * I2C/TLMM/SPMI-ADC5 queries (and standard BQ27Z561 AltManufacturerAccess 0x3e
 * read-block queries) and pass raw observations into these decoders.
 */

#ifndef _ANNIBALE_CHARGER_PROBE_H_
#define _ANNIBALE_CHARGER_PROBE_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- BQ27Z561 AltManufacturerAccess (0x3e) MAC block read-only decoder ---- */

#define BQ27Z561_I2C_ADDR                0x55u
#define BQ27Z561_REG_ALT_MAC             0x3Eu
#define BQ27Z561_MAC_CMD_DEVICE_NAME     0x004Au
#define BQ27Z561_MAC_CMD_CELL_VENDOR     0x004Bu
#define BQ27Z561_MAC_RAW_LEN             36u /* 2 cmd + 32 data + 1 csum + 1 len */
#define BQ27Z561_MAC_DATA_MAX            32u
#define BQ27Z561_MAC_MIN_TOTAL_LEN       4u  /* 2 cmd + 0 data + 1 csum + 1 len */
#define BQ27Z561_MAC_MAX_TOTAL_LEN       36u
#define BQ27Z561_MAC_CSUM_OFF            34u
#define BQ27Z561_MAC_LEN_OFF             35u

enum bq_cell_vendor {
	BQ_CELL_UNKNOWN = 0,
	BQ_CELL_SAMSUNG,
	BQ_CELL_SONY,
	BQ_CELL_SANYO,
	BQ_CELL_LG,
	BQ_CELL_PANASONIC,
	BQ_CELL_ATL,
	BQ_CELL_BYD,
	BQ_CELL_TWS,
	BQ_CELL_LISHEN,
	BQ_CELL_COSLIGHT,
	BQ_CELL_DEFAULT,
	BQ_CELL_LWN,
};

struct bq_mac_block {
	uint16_t subcmd;
	uint8_t  data[BQ27Z561_MAC_DATA_MAX];
	uint8_t  data_len;
	bool     valid;
};

static inline bool
bq27z561_mac_validate(uint16_t expected_subcmd, const uint8_t raw[BQ27Z561_MAC_RAW_LEN],
    struct bq_mac_block *out)
{
	if (raw == NULL || out == NULL) {
		return false;
	}
	memset(out, 0, sizeof(*out));
	uint16_t echoed = (uint16_t)((uint32_t)raw[0] | ((uint32_t)raw[1] << 8));
	if (echoed != expected_subcmd) {
		return false;
	}
	uint8_t mac_len = raw[BQ27Z561_MAC_LEN_OFF];
	if (mac_len < BQ27Z561_MAC_MIN_TOTAL_LEN || mac_len > BQ27Z561_MAC_MAX_TOTAL_LEN) {
		return false;
	}
	/* bq27z561.ko __fg_mac_read_block: checksum = ~(sum(raw[0 .. mac_len - 3])) & 0xff */
	uint32_t sum = 0;
	uint8_t sum_bytes = (uint8_t)(mac_len - 2u);
	for (uint8_t i = 0; i < sum_bytes; i++) {
		sum += raw[i];
	}
	uint8_t expected_csum = (uint8_t)(~sum & 0xFFu);
	if (raw[BQ27Z561_MAC_CSUM_OFF] != expected_csum) {
		return false;
	}
	uint8_t payload_len = (uint8_t)(mac_len - 4u);
	if (payload_len > BQ27Z561_MAC_DATA_MAX) {
		return false;
	}
	out->subcmd = echoed;
	out->data_len = payload_len;
	if (payload_len > 0u) {
		memcpy(out->data, raw + 2u, payload_len);
	}
	out->valid = true;
	return true;
}

static inline enum bq_cell_vendor
bq27z561_decode_cell_vendor(const struct bq_mac_block *blk)
{
	if (blk == NULL || !blk->valid || blk->subcmd != BQ27Z561_MAC_CMD_CELL_VENDOR ||
	    blk->data_len < 2u) {
		return BQ_CELL_UNKNOWN;
	}
	/* bq27z561.ko bq_fg_probe 0x9d28..0x9df8: switches on data[1] ('A'..'L'). */
	switch (blk->data[1]) {
	case 'A': return BQ_CELL_SAMSUNG;
	case 'B': return BQ_CELL_SONY;
	case 'C': return BQ_CELL_SANYO;
	case 'D': return BQ_CELL_LG;
	case 'E': return BQ_CELL_PANASONIC;
	case 'F': return BQ_CELL_ATL;
	case 'G': return BQ_CELL_BYD;
	case 'H': return BQ_CELL_TWS;
	case 'I': return BQ_CELL_LISHEN;
	case 'J': return BQ_CELL_COSLIGHT;
	case 'K': return BQ_CELL_DEFAULT;
	case 'L': return BQ_CELL_LWN;
	default:  return BQ_CELL_UNKNOWN;
	}
}

static inline const char *
bq27z561_cell_vendor_name(enum bq_cell_vendor v)
{
	switch (v) {
	case BQ_CELL_SAMSUNG:   return "samsung";
	case BQ_CELL_SONY:      return "sony";
	case BQ_CELL_SANYO:     return "sanyo";
	case BQ_CELL_LG:        return "lg";
	case BQ_CELL_PANASONIC: return "panasonic";
	case BQ_CELL_ATL:       return "atl";
	case BQ_CELL_BYD:       return "byd";
	case BQ_CELL_TWS:       return "tws";
	case BQ_CELL_LISHEN:    return "lishen";
	case BQ_CELL_COSLIGHT:  return "coslight";
	case BQ_CELL_DEFAULT:   return "default";
	case BQ_CELL_LWN:       return "lwn";
	case BQ_CELL_UNKNOWN:
	default:                return "unknown";
	}
}

static inline bool
bq27z561_decode_device_name(const struct bq_mac_block *blk, char out[9])
{
	if (out == NULL) {
		return false;
	}
	memset(out, 0, 9u);
	if (blk == NULL || !blk->valid || blk->subcmd != BQ27Z561_MAC_CMD_DEVICE_NAME ||
	    blk->data_len == 0u) {
		return false;
	}
	uint8_t limit = blk->data_len < 8u ? blk->data_len : 8u;
	uint8_t n = 0;
	for (uint8_t i = 0; i < limit; i++) {
		uint8_t c = blk->data[i];
		if (c == 0u) {
			break;
		}
		if (c < 0x20u || c > 0x7Eu) {
			memset(out, 0, 9u);
			return false;
		}
		out[n++] = (char)c;
	}
	out[n] = '\0';
	return n > 0u;
}

/* ---- SC8585 / SC8581 / SC8561 / SY6541 Charge Pump read-only probe ---- */

#define CP_I2C_ADDR_DEFAULT         0x6Eu
#define CP_I2C_ADDR_ALT_HWID        0x6Fu
#define CP_TLMM_GPIO_INT            68u  /* DTS cp-int = <&tlmm 0x44 0> */
#define CP_TLMM_GPIO_NLPM           110u /* DTS cp-nlpm-gpio = <&tlmm 0x6e 0> */

#define CP_REG_DEVICE_ID            0x6Eu
#define CP_REG_SY_CHG_STAT          0x0Au /* SY6541 ops_cp_get_charge_enable: bit 1 */
#define CP_REG_SC_CHG_CTRL          0x0Bu /* SC8581/85 ops_cp_get_charge_enable: bit 7 */
#define CP_REG_WORK_MODE            0x0Eu /* SC & SY ops_cp_get_mode: bits [2:0] */
#define CP_REG_SC8585_TDIE_H        0x27u /* SC8585 ops_cp_get_tdie */
#define CP_REG_SC8585_TDIE_L        0x28u

#define CP_CHIP_ID_SY6541           0x46u
#define CP_CHIP_ID_SC8561           0x61u
#define CP_CHIP_ID_SC8581           0x81u
#define CP_CHIP_ID_SC8585           0x85u

enum cp_chip_kind {
	CP_CHIP_UNKNOWN = 0,
	CP_CHIP_SC8561  = 1,
	CP_CHIP_SC8581  = 2,
	CP_CHIP_SC8585  = 3,
	CP_CHIP_SY6541  = 5,
};

enum cp_probe_status {
	CP_PROBE_UNPROBED = 0,
	CP_PROBE_READY_IDENTIFIED,
	CP_PROBE_LPM_GPIO110_LOW,
	CP_PROBE_NACK_AWAKE,
	CP_PROBE_UNKNOWN_ID,
	CP_PROBE_STATUS_READ_FAIL,
};

struct cp_readonly_raw {
	bool    nlpm_gpio110_known;
	bool    nlpm_gpio110_high;
	bool    int_gpio68_known;
	bool    int_gpio68_high;
	bool    id_acked;
	uint8_t i2c_addr;
	uint8_t reg_6e_id;
	bool    enable_reg_ok;
	uint8_t enable_reg_val;
	bool    mode_reg_ok;
	uint8_t mode_reg_val;
};

struct cp_probe_result {
	enum cp_probe_status status;
	enum cp_chip_kind    chip;
	uint8_t              i2c_addr;
	uint8_t              chip_id;
	bool                 chg_enabled;
	bool                 chg_enabled_valid;
	uint8_t              work_mode;
	bool                 work_mode_valid;
	bool                 nlpm_high;
	bool                 int_high;
};

static inline uint8_t
cp_probe_expected_i2c_addr(bool hwid_valid, uint32_t hwid0, uint32_t hwid7)
{
	/* sc8581_sy6541.ko sc8581_probe 0x734..0x76c: only (hwid0==3 && hwid7==0x10004) uses 0x6f */
	if (hwid_valid && hwid0 == 3u && hwid7 == 0x10004u) {
		return CP_I2C_ADDR_ALT_HWID;
	}
	return CP_I2C_ADDR_DEFAULT;
}

static inline enum cp_chip_kind
cp_probe_classify_id(uint8_t reg_6e)
{
	switch (reg_6e) {
	case CP_CHIP_ID_SC8561: return CP_CHIP_SC8561;
	case CP_CHIP_ID_SC8581: return CP_CHIP_SC8581;
	case CP_CHIP_ID_SC8585: return CP_CHIP_SC8585;
	case CP_CHIP_ID_SY6541: return CP_CHIP_SY6541;
	default:                return CP_CHIP_UNKNOWN;
	}
}

static inline const char *
cp_chip_name(enum cp_chip_kind kind)
{
	switch (kind) {
	case CP_CHIP_SC8561:  return "sc8561";
	case CP_CHIP_SC8581:  return "sc8581";
	case CP_CHIP_SC8585:  return "sc8585";
	case CP_CHIP_SY6541:  return "sy6541";
	case CP_CHIP_UNKNOWN:
	default:              return "unknown";
	}
}

static inline uint8_t
cp_enable_read_reg_for(enum cp_chip_kind kind)
{
	return kind == CP_CHIP_SY6541 ? CP_REG_SY_CHG_STAT : CP_REG_SC_CHG_CTRL;
}

static inline bool
cp_decode_enable_bit(enum cp_chip_kind kind, uint8_t reg_val)
{
	if (kind == CP_CHIP_SY6541) {
		return ((reg_val >> 1) & 1u) != 0u;
	}
	return ((reg_val >> 7) & 1u) != 0u;
}

static inline void
cp_probe_decode_readonly(const struct cp_readonly_raw *raw, struct cp_probe_result *out)
{
	if (out == NULL) {
		return;
	}
	memset(out, 0, sizeof(*out));
	if (raw == NULL) {
		out->status = CP_PROBE_UNPROBED;
		return;
	}
	out->i2c_addr = raw->i2c_addr;
	out->nlpm_high = raw->nlpm_gpio110_known && raw->nlpm_gpio110_high;
	out->int_high = raw->int_gpio68_known && raw->int_gpio68_high;

	if (!raw->id_acked) {
		if (raw->nlpm_gpio110_known && !raw->nlpm_gpio110_high) {
			out->status = CP_PROBE_LPM_GPIO110_LOW;
		} else {
			out->status = CP_PROBE_NACK_AWAKE;
		}
		return;
	}

	out->chip_id = raw->reg_6e_id;
	out->chip = cp_probe_classify_id(raw->reg_6e_id);
	if (out->chip == CP_CHIP_UNKNOWN) {
		out->status = CP_PROBE_UNKNOWN_ID;
		return;
	}

	if (raw->enable_reg_ok) {
		out->chg_enabled = cp_decode_enable_bit(out->chip, raw->enable_reg_val);
		out->chg_enabled_valid = true;
	}
	if (raw->mode_reg_ok) {
		out->work_mode = (uint8_t)(raw->mode_reg_val & 0x07u);
		out->work_mode_valid = true;
	}
	if (!out->chg_enabled_valid || !out->work_mode_valid) {
		out->status = CP_PROBE_STATUS_READ_FAIL;
		return;
	}
	out->status = CP_PROBE_READY_IDENTIFIED;
}

/* ---- Stage 3A Fixed 9 V Buck Eligibility & Confirmation (for #40-4b) ---- */

#define CHARGER_FIXED_9V_MV          9000u
#define CHARGER_FIXED_9V_VBUS_MIN_MV 8200u
#define CHARGER_FIXED_9V_VBUS_MAX_MV 9800u
#define CHARGER_FIXED_9V_MIN_PDO_MA  1000u
#define CHARGER_FIXED_9V_BUCK_ICL_MA 1600u
#define CHARGER_FIXED_9V_BUCK_ICHG_MA 3000u

struct charger_fixed_9v_pdo {
	uint32_t min_mv;
	uint32_t max_mv;
	uint32_t max_ma;
};

struct charger_fixed_9v_eval {
	bool     eligible;
	bool     vbus_confirmed;
	uint8_t  pdo_slot;      /* 0..6 when eligible */
	uint32_t target_icl_ma;
	uint32_t target_ichg_ma;
};

/*
 * Evaluate whether a PD/PD_VERIFY/PPS session has an exact fixed 9000 mV PDO
 * suitable for 9 V Buck charging (14.4 W, resolving 5 V 8 W net discharge under
 * active iOS load without touching Charge Pump or PPS). Requires all safety
 * preconditions: valid temperature outside stop zones, zero faults, antiburn
 * clear, and valid non-zero 9 V fixed PDO.
 */
static inline void
charger_fixed_9v_evaluate(uint32_t xm_type, const struct charger_fixed_9v_pdo *pdos,
    uint8_t pdo_count, bool temp_valid, int32_t temp_hundredths, bool fault_active,
    bool antiburn_ok, bool battery_only, uint32_t vbus_mv, bool vbus_valid,
    struct charger_fixed_9v_eval *out)
{
	if (out == NULL) {
		return;
	}
	memset(out, 0, sizeof(*out));
	if (pdos == NULL || pdo_count == 0u || pdo_count > 7u) {
		return;
	}
	/* XM_PD (10), XM_PD_VERIFY (11), XM_PPS (12) */
	if (xm_type < 10u || xm_type > 12u) {
		return;
	}
	if (!temp_valid || temp_hundredths < -900 || temp_hundredths >= 4800) {
		return;
	}
	if (fault_active || !antiburn_ok || battery_only) {
		return;
	}
	for (uint8_t i = 0; i < pdo_count; i++) {
		if (pdos[i].min_mv == CHARGER_FIXED_9V_MV &&
		    pdos[i].max_mv == CHARGER_FIXED_9V_MV &&
		    pdos[i].max_ma >= CHARGER_FIXED_9V_MIN_PDO_MA) {
			uint32_t icl = pdos[i].max_ma;
			if (icl > CHARGER_FIXED_9V_BUCK_ICL_MA) {
				icl = CHARGER_FIXED_9V_BUCK_ICL_MA;
			}
			out->eligible = true;
			out->pdo_slot = i;
			out->target_icl_ma = icl;
			out->target_ichg_ma = CHARGER_FIXED_9V_BUCK_ICHG_MA;
			out->vbus_confirmed = vbus_valid &&
			    vbus_mv >= CHARGER_FIXED_9V_VBUS_MIN_MV &&
			    vbus_mv <= CHARGER_FIXED_9V_VBUS_MAX_MV;
			return;
		}
	}
}

/* ---- Stage 3A Opt-In Fixed 9 V Buck State Machine (chg_hv=0 default) ---- */

#define CHARGER_HV_TARGET_NONE        0u
#define CHARGER_HV_TARGET_5V_MV       5000u
#define CHARGER_HV_TARGET_9V_MV       CHARGER_FIXED_9V_MV
#define CHARGER_HV_VBUS_5V_MAX_MV     6000u
#define CHARGER_HV_CONFIRM_TIMEOUT_MS 5000ULL

enum charger_hv_action {
	CHARGER_HV_ACT_NONE      = 0,
	CHARGER_HV_ACT_CLAMP_ICL = 1, /* Wait for Buck ICL <= target_icl_ma ACK before 9 V */
	CHARGER_HV_ACT_REQ_9V    = 2, /* Send MCA_PROP_FIXED_PD_VOLT = 9000 */
	CHARGER_HV_ACT_REVERT_5V = 3, /* Send MCA_PROP_FIXED_PD_VOLT = 5000 */
};

enum charger_hv_reason {
	CHARGER_HV_REASON_DISABLED   = 0, /* chg_hv == 0 (strictly zero HV writes) */
	CHARGER_HV_REASON_OK         = 1,
	CHARGER_HV_REASON_DETACHED   = 2,
	CHARGER_HV_REASON_NO_ADC5    = 3, /* pmic_adc5 != 2 or quarantined */
	CHARGER_HV_REASON_ANTIBURN   = 4, /* dual-NTC antiburn active or !hv_allowed */
	CHARGER_HV_REASON_INELIGIBLE = 5, /* type/PDO/JEITA/fault/battery_only gate */
	CHARGER_HV_REASON_HOLD       = 6, /* CHLS hold, OVP, hot_stop, OTG, or !enable */
	CHARGER_HV_REASON_WAIT_ICL   = 7, /* Buck ICL not yet confirmed <= target_icl_ma */
	CHARGER_HV_REASON_VBUS_OVP   = 8, /* VBUS > 9800 mV -> revert + session block */
	CHARGER_HV_REASON_TIMEOUT    = 9, /* 9 V VBUS not confirmed within 5 s */
	CHARGER_HV_REASON_BLOCKED    = 10, /* Session blocked after DSP error/timeout/OVP */
};

struct charger_hv_state {
	uint32_t requested_mv;   /* 0, 5000, or 9000 */
	uint32_t confirmed_mv;   /* 0 or 9000 */
	uint64_t req_ms;         /* monotonic ms when 9000 mV write ACKed */
	bool     revert_pending; /* true until 5000 mV write ACKs or cable detaches */
	bool     session_blocked;/* blocks re-requesting 9 V for this supply_gen */
	uint8_t  last_reason;    /* enum charger_hv_reason */
	uint8_t  pdo_slot;       /* 0..6 for active 9 V fixed PDO */
	uint32_t target_icl_ma;  /* <= 1600 mA */
};

struct charger_hv_input {
	bool                        opt_in_enabled; /* chg_hv == 1 */
	bool                        external;
	bool                        otg_sourcing;
	bool                        adc5_active;
	bool                        antiburn_active;
	bool                        antiburn_hv_allowed;
	bool                        limits_enable;
	bool                        chls_hold;
	bool                        applied_ok;
	uint32_t                    applied_icl_ma;
	bool                        vbus_valid;
	uint32_t                    vbus_mv;
	uint64_t                    now_ms;
	struct charger_fixed_9v_eval eval9v;
};

struct charger_hv_decision {
	enum charger_hv_action action;
	enum charger_hv_reason reason;
	bool                   keep_9v_icl_cap;
	bool                   want_fast_poll;
	uint32_t               icl_cap_ma;
};

static inline void
charger_hv_state_reset(struct charger_hv_state *st)
{
	if (st != NULL) {
		memset(st, 0, sizeof(*st));
	}
}

/*
 * Fail-closed Stage 3A state evaluator. Enforces:
 *   1. Zero HV writes when opt_in_enabled == false (chg_hv=0 default).
 *   2. Never requests 9000 mV until Buck ICL <= target_icl_ma is confirmed applied.
 *   3. Immediately requests 5000 mV fallback on any exit, fault, antiburn, ADC5
 *      loss, CHLS/OVP/hot_stop, VBUS > 9800 mV, or 5 s confirmation timeout.
 */
static inline void
charger_hv_stage3a_decide(struct charger_hv_state *st, const struct charger_hv_input *in,
    struct charger_hv_decision *out)
{
	if (out != NULL) {
		memset(out, 0, sizeof(*out));
	}
	if (st == NULL || in == NULL || out == NULL) {
		return;
	}
	if (!in->opt_in_enabled) {
		charger_hv_state_reset(st);
		st->last_reason = (uint8_t)CHARGER_HV_REASON_DISABLED;
		out->reason = CHARGER_HV_REASON_DISABLED;
		return;
	}
	if (!in->external) {
		charger_hv_state_reset(st);
		st->last_reason = (uint8_t)CHARGER_HV_REASON_DETACHED;
		out->reason = CHARGER_HV_REASON_DETACHED;
		return;
	}

	bool hv_active = (st->requested_mv == CHARGER_HV_TARGET_9V_MV) ||
	    (st->confirmed_mv == CHARGER_HV_TARGET_9V_MV);
	uint32_t safe_icl = (in->eval9v.eligible && in->eval9v.target_icl_ma > 0u) ?
	    in->eval9v.target_icl_ma : CHARGER_FIXED_9V_BUCK_ICL_MA;

	if (st->revert_pending) {
		out->action = CHARGER_HV_ACT_REVERT_5V;
		out->reason = (enum charger_hv_reason)st->last_reason;
		out->keep_9v_icl_cap = true;
		out->icl_cap_ma = CHARGER_FIXED_9V_BUCK_ICL_MA;
		out->want_fast_poll = true;
		return;
	}
	if (hv_active && in->vbus_valid && in->vbus_mv > CHARGER_FIXED_9V_VBUS_MAX_MV) {
		st->session_blocked = true;
		st->revert_pending = true;
		st->confirmed_mv = 0u;
		st->last_reason = (uint8_t)CHARGER_HV_REASON_VBUS_OVP;
		out->action = CHARGER_HV_ACT_REVERT_5V;
		out->reason = CHARGER_HV_REASON_VBUS_OVP;
		out->keep_9v_icl_cap = true;
		out->icl_cap_ma = CHARGER_FIXED_9V_BUCK_ICL_MA;
		out->want_fast_poll = true;
		return;
	}

	enum charger_hv_reason block_reason = CHARGER_HV_REASON_OK;
	if (in->otg_sourcing || !in->limits_enable || in->chls_hold) {
		block_reason = CHARGER_HV_REASON_HOLD;
	} else if (!in->adc5_active) {
		block_reason = CHARGER_HV_REASON_NO_ADC5;
	} else if (in->antiburn_active || !in->antiburn_hv_allowed) {
		block_reason = CHARGER_HV_REASON_ANTIBURN;
	} else if (!in->eval9v.eligible) {
		block_reason = CHARGER_HV_REASON_INELIGIBLE;
	} else if (st->session_blocked) {
		block_reason = CHARGER_HV_REASON_BLOCKED;
	}

	if (block_reason != CHARGER_HV_REASON_OK) {
		st->last_reason = (uint8_t)block_reason;
		out->reason = block_reason;
		if (hv_active) {
			st->revert_pending = true;
			st->confirmed_mv = 0u;
			out->action = CHARGER_HV_ACT_REVERT_5V;
			out->keep_9v_icl_cap = true;
			out->icl_cap_ma = CHARGER_FIXED_9V_BUCK_ICL_MA;
			out->want_fast_poll = true;
		} else if (in->vbus_valid && in->vbus_mv > CHARGER_HV_VBUS_5V_MAX_MV) {
			out->keep_9v_icl_cap = true;
			out->icl_cap_ma = CHARGER_FIXED_9V_BUCK_ICL_MA;
		}
		return;
	}

	st->pdo_slot = in->eval9v.pdo_slot;
	st->target_icl_ma = safe_icl;
	out->keep_9v_icl_cap = true;
	out->icl_cap_ma = safe_icl;

	if (st->requested_mv == CHARGER_HV_TARGET_9V_MV) {
		if (in->eval9v.vbus_confirmed) {
			st->confirmed_mv = CHARGER_HV_TARGET_9V_MV;
			st->last_reason = (uint8_t)CHARGER_HV_REASON_OK;
			out->action = CHARGER_HV_ACT_NONE;
			out->reason = CHARGER_HV_REASON_OK;
			return;
		}
		st->confirmed_mv = 0u;
		if (st->req_ms != 0ULL && in->now_ms > st->req_ms &&
		    (in->now_ms - st->req_ms) >= CHARGER_HV_CONFIRM_TIMEOUT_MS) {
			st->session_blocked = true;
			st->revert_pending = true;
			st->last_reason = (uint8_t)CHARGER_HV_REASON_TIMEOUT;
			out->action = CHARGER_HV_ACT_REVERT_5V;
			out->reason = CHARGER_HV_REASON_TIMEOUT;
			out->want_fast_poll = true;
			return;
		}
		st->last_reason = (uint8_t)CHARGER_HV_REASON_OK;
		out->action = CHARGER_HV_ACT_NONE;
		out->reason = CHARGER_HV_REASON_OK;
		out->want_fast_poll = true;
		return;
	}

	/* Never request 9000 mV while Buck ICL could still be above the 9 V cap (e.g. 2500 mA). */
	if (!in->applied_ok || in->applied_icl_ma > safe_icl) {
		st->last_reason = (uint8_t)CHARGER_HV_REASON_WAIT_ICL;
		out->action = CHARGER_HV_ACT_CLAMP_ICL;
		out->reason = CHARGER_HV_REASON_WAIT_ICL;
		out->want_fast_poll = true;
		return;
	}

	st->last_reason = (uint8_t)CHARGER_HV_REASON_OK;
	out->action = CHARGER_HV_ACT_REQ_9V;
	out->reason = CHARGER_HV_REASON_OK;
	out->want_fast_poll = true;
}

/* ---- SC8585 / SC8581 / SC8561 / SY6541 Read-Only ADC & Status Decoders ---- */

#define CP_REG_INT_STAT             0x10u /* bit 0 = USB_PRESENT; bits [5:0] for int_stat 0..5 */
#define CP_REG_ADC_BASE             0x17u /* 9 channels x 2 bytes big-endian: 0x17..0x28 */
#define CP_REG_ERRORHL_STAT         0x0Au /* SC & SY ops_cp_get_errorhl_stat: bit4=high, bit3=low */

enum cp_adc_chan {
	CP_ADC_IBUS = 0, /* reg 0x17..0x18 (mA) */
	CP_ADC_VBUS = 1, /* reg 0x19..0x1a (mV) */
	CP_ADC_VUSB = 2, /* reg 0x1b..0x1c (mV) */
	CP_ADC_VWPC = 3, /* reg 0x1d..0x1e (mV) */
	CP_ADC_VOUT = 4, /* reg 0x1f..0x20 (mV) */
	CP_ADC_VBAT = 5, /* reg 0x21..0x22 (mV) */
	CP_ADC_IBAT = 6, /* reg 0x23..0x24 (SC mA; unsupported in SY cp_get_adc_data) */
	CP_ADC_TBAT = 7, /* reg 0x25..0x26 (SC 0.09766%/LSB; unsupported in SY cp_get_adc_data) */
	CP_ADC_TDIE = 8, /* reg 0x27..0x28 (cp_get_adc_data ch 8 degC on SC 0x25cc & SY 0x8a08) */
	CP_ADC_CHAN_COUNT = 9,
};

enum cp_errorhl_stat {
	CP_ERRORHL_NONE = 0,
	CP_ERRORHL_HIGH = 1, /* reg 0x0a bit 4 */
	CP_ERRORHL_LOW  = 2, /* reg 0x0a bit 3 */
};

/*
 * Map a (chip, chan) pair to its big-endian ADC register address in
 * sc8581_sy6541.ko cp_get_adc_data (0x2808 SC / 0x2a84 SY: 0x17 + 2 * chan).
 * Fails closed for unknown chips, out-of-range channels, and SY6541 IBAT/TBAT.
 * Note: SY6541 ops_cp_get_tdie (0x592c) reads 0x23/0x24 separately, whereas
 * sy6541_abnormal_charging_judge (0x8a08) calls cp_get_adc_data(ch=8 -> 0x27).
 */
static inline bool
cp_adc_reg_for_chan(enum cp_chip_kind chip, enum cp_adc_chan chan, uint8_t *out_reg)
{
	if (out_reg == NULL) {
		return false;
	}
	*out_reg = 0u;
	if ((unsigned int)chan >= (unsigned int)CP_ADC_CHAN_COUNT) {
		return false;
	}
	switch (chip) {
	case CP_CHIP_SC8561:
	case CP_CHIP_SC8581:
	case CP_CHIP_SC8585:
		*out_reg = (uint8_t)(CP_REG_ADC_BASE + 2u * (uint8_t)chan);
		return true;
	case CP_CHIP_SY6541:
		if (chan == CP_ADC_IBAT || chan == CP_ADC_TBAT) {
			return false;
		}
		*out_reg = (uint8_t)(CP_REG_ADC_BASE + 2u * (uint8_t)chan);
		return true;
	case CP_CHIP_UNKNOWN:
	default:
		return false;
	}
}

/*
 * Decode a 16-bit big-endian ADC wire pair (hi = reg, lo = reg + 1) using exact
 * integer scalers verified against sc8581_sy6541.ko cp_get_adc_data (0x2808 SC /
 * 0x2a84 SY) and sc8581_probe chip_vendor enum (1=SC8561, 2=SC8581, 3=SC8585).
 */
static inline bool
cp_adc_decode_bytes(enum cp_chip_kind chip, enum cp_adc_chan chan,
    uint8_t wire_hi, uint8_t wire_lo, int32_t *out_val)
{
	if (out_val == NULL) {
		return false;
	}
	*out_val = 0;
	if ((unsigned int)chan >= (unsigned int)CP_ADC_CHAN_COUNT) {
		return false;
	}
	uint64_t raw = ((uint64_t)wire_hi << 8) | (uint64_t)wire_lo;

	switch (chip) {
	case CP_CHIP_SC8561:
	case CP_CHIP_SC8581:
	case CP_CHIP_SC8585:
		switch (chan) {
		case CP_ADC_IBUS:
			if (chip == CP_CHIP_SC8585) {
				*out_val = (int32_t)((raw * 1875ULL) / 1000ULL);
			} else {
				*out_val = (int32_t)((raw * 15625ULL) / 10000ULL);
			}
			return true;
		case CP_ADC_VBUS:
		case CP_ADC_VUSB:
		case CP_ADC_VWPC:
			*out_val = (int32_t)((raw * 625ULL) / 100ULL);
			return true;
		case CP_ADC_VOUT:
		case CP_ADC_VBAT:
			*out_val = (int32_t)((raw * 125ULL) / 100ULL);
			return true;
		case CP_ADC_IBAT:
			*out_val = (int32_t)((raw * 3125ULL) / 1000ULL);
			return true;
		case CP_ADC_TBAT:
			*out_val = (int32_t)((raw * 9766ULL) / 100000ULL);
			return true;
		case CP_ADC_TDIE:
			*out_val = (int32_t)(raw >> 1);
			return true;
		case CP_ADC_CHAN_COUNT:
		default:
			return false;
		}
	case CP_CHIP_SY6541:
		switch (chan) {
		case CP_ADC_IBUS:
			*out_val = (int32_t)((raw * 732ULL) / 1000ULL);
			return true;
		case CP_ADC_VBUS:
		case CP_ADC_VUSB:
		case CP_ADC_VWPC:
			*out_val = (int32_t)((raw * 11718ULL) / 10000ULL);
			return true;
		case CP_ADC_VOUT:
		case CP_ADC_VBAT:
			*out_val = (int32_t)((raw * 22ULL) / 100ULL);
			return true;
		case CP_ADC_TDIE:
			*out_val = (int32_t)((raw * 495ULL) / 1000ULL) - 40;
			return true;
		case CP_ADC_IBAT:
		case CP_ADC_TBAT:
		case CP_ADC_CHAN_COUNT:
		default:
			return false;
		}
	case CP_CHIP_UNKNOWN:
	default:
		return false;
	}
}

static inline enum cp_errorhl_stat
cp_decode_errorhl_stat(uint8_t reg_0a)
{
	/* sc8581_sy6541.ko ops_cp_get_errorhl_stat (0x534c SC / 0x5424 SY): bit4 tested first */
	if ((reg_0a & (1u << 4)) != 0u) {
		return CP_ERRORHL_HIGH;
	}
	if ((reg_0a & (1u << 3)) != 0u) {
		return CP_ERRORHL_LOW;
	}
	return CP_ERRORHL_NONE;
}

static inline bool
cp_decode_int_stat_bit(uint8_t reg_10, uint8_t stat_type, bool *out_bit)
{
	/* sc8581_sy6541.ko ops_cp_get_int_stat (0x50ec SC / 0x521c SY): type 0..5 -> bits 5..0 */
	if (out_bit == NULL || stat_type > 5u) {
		return false;
	}
	*out_bit = ((reg_10 >> (5u - stat_type)) & 1u) != 0u;
	return true;
}

/* ---- Stage 2/3 Dual-NTC Connector Antiburn Evaluator (K90 DTS + ADC5) ---- */

#define CHARGER_ANTIBURN_TRIGGER_TEMP_C       65   /* DTS trigger_temp = 0x41 */
#define CHARGER_ANTIBURN_RECHARGE_TEMP_C      55   /* DTS recharge_temp = 0x37 */
#define CHARGER_ANTIBURN_MAX_BOARD_TEMP_C     50   /* DTS max_thermal_board_temp = 0x32 */
#define CHARGER_ANTIBURN_COMB_RATE_TEMP_C     35   /* DTS comb_rate_conn_trigger_temp = 0x23 */
#define CHARGER_ANTIBURN_COMB_BOARD_TEMP_C    60   /* DTS comb_sensorboard_con_trigger_temp = 0x3c */
#define CHARGER_ANTIBURN_MAX_RATE_CS          4    /* DTS max_temp_increase_rate = 4 degC/s */
#define CHARGER_ANTIBURN_MIN_RATE_BASE_C      25   /* mca_connector_antiburn.ko 0xdc0..0xddc */
#define CHARGER_ANTIBURN_MAX_SAMPLE_AGE_MS    5000ULL
#define CHARGER_ANTIBURN_MIN_VALID_MC         (-40000)
#define CHARGER_ANTIBURN_MAX_VALID_MC         150000

enum charger_antiburn_reason {
	CHARGER_ANTIBURN_NONE       = 0,
	CHARGER_ANTIBURN_TEMP_HIGH  = 1, /* T >= 65 C */
	CHARGER_ANTIBURN_BOARD_COMB = 2, /* T >= 60 C && B <= 50 C */
	CHARGER_ANTIBURN_RATE_COMB  = 3, /* T >= 35 C && R >= 4 C/s */
};

struct charger_antiburn_state {
	bool                         has_prev[2];
	int32_t                      prev_temp_c[2];
	uint64_t                     prev_ms[2];
	bool                         latched;
	enum charger_antiburn_reason trigger_reason;
};

struct charger_antiburn_input {
	bool     ntc_valid[2];    /* 0 = conn_therm (0x747), 1 = conn_therm2 (0x14b) */
	int32_t  ntc_mc[2];       /* millidegrees C from annibale_adc5_read() */
	uint64_t ntc_ms[2];       /* monotonic ms derived from reading.completed_at (0 if invalid) */
	bool     board_valid;
	int32_t  board_mc;        /* millidegrees C */
	bool     usb_online;
	bool     cid_present;
	bool     otg_active;
};

struct charger_antiburn_decision {
	bool                         active;       /* latched protection active */
	bool                         hv_allowed;   /* true only when unlatched + all sensors & rate valid */
	enum charger_antiburn_reason trigger_reason;
	int32_t                      hot_temp_c;
	int32_t                      hot_rate_cs;
	uint8_t                      hot_channel;  /* 0 or 1 when hot_valid */
	bool                         hot_valid;
	bool                         rate_valid;
};

static inline void
charger_antiburn_init(struct charger_antiburn_state *st)
{
	if (st != NULL) {
		memset(st, 0, sizeof(*st));
	}
}

static inline void
charger_antiburn_step(struct charger_antiburn_state *st,
    const struct charger_antiburn_input *in,
    struct charger_antiburn_decision *out)
{
	if (out != NULL) {
		memset(out, 0, sizeof(*out));
	}
	if (st == NULL || in == NULL || out == NULL) {
		return;
	}

	bool ch_ok[2] = { false, false };
	bool ch_rate_ok[2] = { false, false };
	int32_t ch_temp_c[2] = { 0, 0 };
	int32_t ch_rate_cs[2] = { 0, 0 };

	for (uint8_t i = 0; i < 2u; i++) {
		if (!in->ntc_valid[i] || in->ntc_ms[i] == 0ULL ||
		    in->ntc_mc[i] < CHARGER_ANTIBURN_MIN_VALID_MC ||
		    in->ntc_mc[i] > CHARGER_ANTIBURN_MAX_VALID_MC) {
			st->has_prev[i] = false;
			st->prev_temp_c[i] = 0;
			st->prev_ms[i] = 0;
			continue;
		}
		int32_t tc = in->ntc_mc[i] / 1000;
		ch_ok[i] = true;
		ch_temp_c[i] = tc;

		if (st->has_prev[i] && in->ntc_ms[i] > st->prev_ms[i]) {
			uint64_t dt_ms = in->ntc_ms[i] - st->prev_ms[i];
			if (dt_ms <= CHARGER_ANTIBURN_MAX_SAMPLE_AGE_MS) {
				if (tc < CHARGER_ANTIBURN_MIN_RATE_BASE_C) {
					ch_rate_cs[i] = 0;
				} else {
					int32_t base_c = st->prev_temp_c[i];
					if (base_c < CHARGER_ANTIBURN_MIN_RATE_BASE_C) {
						base_c = CHARGER_ANTIBURN_MIN_RATE_BASE_C;
					}
					int64_t delta_c = (int64_t)tc - (int64_t)base_c;
					ch_rate_cs[i] = (int32_t)((delta_c * 1000LL) / (int64_t)dt_ms);
				}
				ch_rate_ok[i] = true;
			}
		}
		st->prev_temp_c[i] = tc;
		st->prev_ms[i] = in->ntc_ms[i];
		st->has_prev[i] = true;
	}

	bool board_ok = in->board_valid &&
	    in->board_mc >= CHARGER_ANTIBURN_MIN_VALID_MC &&
	    in->board_mc <= CHARGER_ANTIBURN_MAX_VALID_MC;
	int32_t board_c = board_ok ? (in->board_mc / 1000) : 0;

	/* Select hotter valid NTC channel (ties choose channel 0 per reference driver). */
	if (ch_ok[0] && ch_ok[1]) {
		out->hot_channel = (ch_temp_c[1] > ch_temp_c[0]) ? 1u : 0u;
		out->hot_valid = true;
	} else if (ch_ok[0]) {
		out->hot_channel = 0u;
		out->hot_valid = true;
	} else if (ch_ok[1]) {
		out->hot_channel = 1u;
		out->hot_valid = true;
	}

	if (out->hot_valid) {
		out->hot_temp_c = ch_temp_c[out->hot_channel];
		out->rate_valid = ch_rate_ok[out->hot_channel];
		out->hot_rate_cs = out->rate_valid ? ch_rate_cs[out->hot_channel] : 0;
	}

	bool all_sensors_ok = ch_ok[0] && ch_ok[1] && board_ok;
	bool both_rates_ok = ch_rate_ok[0] && ch_rate_ok[1];
	bool just_recovered = false;

	/* Trigger check (fail-safe: a single working hot NTC can still latch protection). */
	if (!st->latched && out->hot_valid && (in->usb_online || in->cid_present)) {
		if (out->hot_temp_c >= CHARGER_ANTIBURN_TRIGGER_TEMP_C) {
			st->latched = true;
			st->trigger_reason = CHARGER_ANTIBURN_TEMP_HIGH;
		} else if (out->hot_temp_c >= CHARGER_ANTIBURN_COMB_BOARD_TEMP_C &&
		    board_ok && board_c <= CHARGER_ANTIBURN_MAX_BOARD_TEMP_C) {
			st->latched = true;
			st->trigger_reason = CHARGER_ANTIBURN_BOARD_COMB;
		} else if (out->hot_temp_c >= CHARGER_ANTIBURN_COMB_RATE_TEMP_C &&
		    out->rate_valid && out->hot_rate_cs >= CHARGER_ANTIBURN_MAX_RATE_CS) {
			st->latched = true;
			st->trigger_reason = CHARGER_ANTIBURN_RATE_COMB;
		}
	} else if (st->latched) {
		/* Recovery requires both NTCs, board temp, both channel rates safe, and no OTG/CID. */
		if (all_sensors_ok && both_rates_ok &&
		    out->hot_temp_c < CHARGER_ANTIBURN_RECHARGE_TEMP_C &&
		    ch_rate_cs[0] < CHARGER_ANTIBURN_MAX_RATE_CS &&
		    ch_rate_cs[1] < CHARGER_ANTIBURN_MAX_RATE_CS &&
		    !in->otg_active && !in->cid_present) {
			st->latched = false;
			st->trigger_reason = CHARGER_ANTIBURN_NONE;
			/* Re-establish fresh rate baselines after recovery per design §7.5. */
			st->has_prev[0] = false;
			st->has_prev[1] = false;
			just_recovered = true;
		}
	}

	out->active = st->latched;
	out->trigger_reason = st->trigger_reason;
	out->hv_allowed = !st->latched && !just_recovered && all_sensors_ok && both_rates_ok;
}

/* ---- Stage 4 Native Charge Limit ('CHLS') Policy Evaluator ---- */

enum charger_hold_reason {
	CHARGER_HOLD_NONE         = 0,
	CHARGER_HOLD_BATTERY_ONLY = 1, /* kern.annibale.battery_only=1 (explicit override) */
	CHARGER_HOLD_CHLS_LIMIT   = 2, /* AppleSMC 'CHLS' native iOS charge limit reached */
};

struct charger_chls_eval {
	bool                     inhibit_charging; /* set ENABLE_CHARGING=0 */
	bool                     suspend_input;    /* set INPUT_SUSPEND=1 (battery_only only) */
	bool                     limit_active;     /* valid active CHLS < 100% */
	bool                     drain_requested;  /* CHLS flag bit 0 observed (telemetry only) */
	enum charger_hold_reason reason;
};

/*
 * Evaluate native iOS 'CHLS' charge limit alongside kern.annibale.battery_only.
 * Only tightens charging allowance; caller still applies JEITA, OVP, fault, and
 * antiburn gates unconditionally. Preserves INPUT_SUSPEND=0 under CHLS hold so
 * AC power supplies the system without draining the battery (design §4.5 & §6).
 */
static inline void
charger_chls_evaluate(bool chls_written, uint8_t chls_soc, uint8_t chls_flags,
    int32_t shown_soc, bool external_power, bool battery_only,
    struct charger_chls_eval *out)
{
	if (out == NULL) {
		return;
	}
	memset(out, 0, sizeof(*out));
	if (battery_only) {
		out->inhibit_charging = true;
		out->suspend_input = true;
		out->reason = CHARGER_HOLD_BATTERY_ONLY;
		return;
	}
	if (!chls_written || chls_soc == 0u || chls_soc >= 100u) {
		return;
	}
	out->limit_active = true;
	out->drain_requested = (chls_flags & 0x01u) != 0u;
	if (external_power && shown_soc >= (int32_t)chls_soc) {
		out->inhibit_charging = true;
		out->suspend_input = false;
		out->reason = CHARGER_HOLD_CHLS_LIMIT;
	}
}

#ifdef __cplusplus
}
#endif

#endif /* _ANNIBALE_CHARGER_PROBE_H_ */
