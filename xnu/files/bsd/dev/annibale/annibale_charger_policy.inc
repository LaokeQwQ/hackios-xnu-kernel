/*
 * Included by annibale_battery.c (and compiled standalone by host tests).
 * Pure charging policy, Xiaomi CN Buck JEITA/type/thermal tables, 7-slot PDO
 * parsing and PD/PPS request encoders, dual-NTC connector antiburn state
 * machine, CP safety guards, adapter contract derivation, and FSM transitions.
 *
 * All constants verified against K90 (annibale) merged DTS and OS3.0.303.0
 * vendor_dlkm modules (docs/plan/2026-12-20-charging-design.md).
 */
#ifndef _ANNIBALE_CHARGER_POLICY_INC_
#define _ANNIBALE_CHARGER_POLICY_INC_

#include <limits.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/*
 * MCA_PROP_CHG_STATUS, taken as the charger state of the PM8550B/PMIH010X CHGR
 * block (BATTERY_CHARGER_STATUS_1 bits 2:0, smb5-reg.h).
 */
enum chgr_state {
	CHGR_INHIBIT, CHGR_TRICKLE, CHGR_PRECHARGE, CHGR_FULLON, CHGR_TAPER, CHGR_TERMINATE, CHGR_PAUSE,
	CHGR_DISABLE
};

/*
 * The charger's type as the DSP answers MCA 0x2000c: enum xm_charger_type of
 * Xiaomi's mca/protocol/protocol_class.h.
 */
enum xm_charger_type {
	XM_UNKNOWN, XM_SDP, XM_CDP, XM_DCP, XM_FLOAT, XM_HVDCP2, XM_HVDCP3, XM_HVDCP3_B, XM_HVDCP3P5, XM_TYPEC,
	XM_PD, XM_PD_VERIFY, XM_PPS, XM_RESERVED_13, XM_ACA, XM_OCP, XM_TYPES
};

/* Charging supervisor states (docs/plan/2026-12-20-charging-design.md §7.2). */
enum charger_fsm_state {
	CHG_STATE_DETACHED,
	CHG_STATE_QUALIFY,
	CHG_STATE_BUCK,
	CHG_STATE_NEGOTIATING,
	CHG_STATE_CP_ACTIVE,
	CHG_STATE_EXIT,
	CHG_STATE_HOLD,
	CHG_STATE_FAULT,
};

enum charger_contract_src {
	CHG_CONTRACT_NONE,
	CHG_CONTRACT_TYPE_5V,
	CHG_CONTRACT_HVDCP_9V,
	CHG_CONTRACT_PDO_5V,
	CHG_CONTRACT_PDO_FIXED,
	CHG_CONTRACT_PDO_PPS,
};

/* Latched DSP / hardware fault bits (never cleared by short 16 B notifications). */
#define CHG_FAULT_LPD           (1u << 0)
#define CHG_FAULT_CC_SHORT_VBUS (1u << 1)
#define CHG_FAULT_PPS_PTF       (1u << 2)
#define CHG_FAULT_SINK_SUSPEND  (1u << 3)
#define CHG_FAULT_CP_REVERT     (1u << 4)
#define CHG_FAULT_SBU_LPD       (1u << 5)
#define CHG_FAULT_ANTIBURN      (1u << 6)
#define CHG_FAULT_STOP_UNCONF   (1u << 7)
#define CHG_FAULT_CP_SHUTDOWN   (1u << 8)
#define CHG_FAULT_ISOLATE_MASK  (CHG_FAULT_LPD | CHG_FAULT_CC_SHORT_VBUS | CHG_FAULT_SBU_LPD | CHG_FAULT_ANTIBURN)
#define CHG_FAULT_STOP_MASK     (CHG_FAULT_ISOLATE_MASK | CHG_FAULT_SINK_SUSPEND | CHG_FAULT_STOP_UNCONF | CHG_FAULT_CP_SHUTDOWN)

/*
 * What the charger is told: charge enable (0x2003), input suspend (0x2019),
 * input current (0x2008), charge current (0x2005), float voltage (0x2007),
 * and termination current (0x2006).
 */
struct charge_limits {
	bool     enable;
	uint32_t icl_ma, ichg_ma, fv_mv, iterm_ma;
	bool     input_suspend;
};

/*
 * Buck charging by battery temperature, from the CN normal table of MiCode
 * annibale-charger-common.dtsi (mca_buckchg_jeita jeita_para with para_*
 * voltage stages). A current of 0 stops charging.
 */
#define CHARGE_BAND_MIDDLE      6       /* 23..35 C, the band the others are restrictions of */
#define CHARGE_STAGE_MV         4200    /* para_*: first current up to this battery voltage */
#define CHARGE_STAGE_HYST_MV    50      /* vbat_low_hyst, vbat_low_cold_hyst */
#define CHARGE_ITERM_COMP_MA    30      /* pmic_iterm_compensation (pmic_fv_compensation is 0) */

struct charge_band {
	int8_t   low_c, high_c;         /* [low_c, high_c) */
	uint8_t  low_hys_c, high_hys_c;
	uint16_t ma, staged_ma, fv_mv, iterm_ma;
};

static const struct charge_band charge_bands[] = {
	{ INT8_MIN, -9, 0, 0,     0,     0, 4500, 344 },
	{ -9,        3, 1, 2,   688,   535, 4500, 344 },
	{  3,        8, 1, 2,  1376,  1032, 4500, 344 },
	{  8,       13, 1, 2,  2064,  1376, 4500, 344 },
	{ 13,       18, 1, 2,  8256,  6880, 4500, 344 },
	{ 18,       23, 2, 0, 12400, 12400, 4480, 344 },
	{ 23,       35, 2, 0, 17600, 17600, 4480, 344 },
	{ 35,       40, 2, 0, 17600, 17600, 4470, 344 },
	{ 40,       48, 2, 0, 17600, 17600, 4460, 344 },
	{ 48,       55, 2, 2,  3440,  3440, 4070, 344 },
	{ 55, INT8_MAX, 2, 2,     0,     0, 4070, 344 },
};
#define CHARGE_BANDS            (sizeof(charge_bands) / sizeof(charge_bands[0]))

/*
 * Voltage stops matching Xiaomi's MCA:
 * - Hot band (fv_mv <= 4200): stop at >= fv_mv - 20 (4050 mV), resume at < fv_mv - 150 (3920 mV).
 * - Software VBAT OVP (all bands): stop at > 4530 + 15 (4545 mV), resume at <= 4530 - 50 (4480 mV).
 */
#define CHARGE_HOT_FV_MV        4200    /* ABNORMAL_BATT_FV_MAX */
#define CHARGE_HOT_STOP_MV      20      /* jeita_hot_termination_hyst */
#define CHARGE_HOT_RESUME_MV    150     /* JEITA_HOT_RECHARGE_VBAT_HYS */
#define CHARGE_VBAT_OVP_MV      4530    /* vbat_ovp_threshold_normal */
#define CHARGE_VBAT_OVP_HYS_MV  15      /* vbat_ovp_threshold_hys */
#define CHARGE_VBAT_OVP_BACK_MV 50      /* vbat_ovp_recharge_delta */

#define CHARGE_PD_NO_PDO_MA     500     /* DEFAULT_PD_CURRENT_MA: PD without a valid PDO current */
#define CHARGE_PD_5V_MV         5000    /* confirmed 5 V VBUS band */
#define CHARGE_PD_5V_MAX_UV     6000000 /* CHECK_VBUS_5V_LOW_TH: >6 V is not 5 V */
#define CHARGE_PD_5V_ICL_MA     2500    /* K90 mca_strategy_buckchg.ko:0x1900 (0x9c4) & 5 V Buck baseline */
#define CHARGE_PD_9V_ICL_MA     1600    /* K90 DTS in_pd (0x640) at 9 V (14.4 W) or unconfirmed VBUS */
#define CHARGE_HVDCP_9V_MV      9000    /* STATEGY_CHARGE_VBUS_9V */

struct charge_input {
	uint16_t icl_ma, ichg_ma;
};

/*
 * 5 V charger type limits (mca_strategy_buckchg_class CN table).
 * HVDCP2..3P5 use DCP (1500/2000) unless 9 V is explicitly confirmed
 * (mca_strategy_buckchg.ko 0x1490..0x14b4). SDP retains the 2500/3000 K90 dev-port
 * baseline (d86250f9) unless clamped by an explicit verified port budget.
 */
static const struct charge_input charge_inputs[XM_TYPES] = {
	{ 100, 100 },           /* unknown: STATEGY_INPUT_DEFAULT_VALUE */
	{ 2500, 3000 },         /* SDP: dev-port baseline unless port_icl_cap_ma clamps */
	{ 900, 900 },           /* CDP */
	{ 1500, 2000 },         /* DCP */
	{ 1000, 1000 },         /* float */
	{ 1500, 2000 }, { 1500, 2000 }, { 1500, 2000 }, { 1500, 2000 }, /* HVDCP2, 3, 3_B, 3P5 at 5 V */
	{ 1500, 2000 },         /* Type-C */
	{ 1600, 3000 }, { 1600, 3000 }, { 1600, 3000 },                 /* PD, PD_VERIFY, PPS */
	{ 500, 500 },           /* 13: default */
	{ 500, 500 },           /* ACA: default */
	{ 1000, 1000 },         /* OCP */
};

/* Confirmed 9 V HVDCP limits (used ONLY when confirmed_volt_mv == 9000). */
static const struct charge_input charge_inputs_hvdcp_9v[4] = {
	{ 1200, 2600 },         /* XM_HVDCP2 */
	{ 1600, 3600 },         /* XM_HVDCP3 */
	{ 1600, 3600 },         /* XM_HVDCP3_B */
	{ 1600, 3600 },         /* XM_HVDCP3P5 */
};

/* What a JEITA/OVP decision keeps for the next sample. */
struct charge_latch {
	int  band;              /* -1 before the first */
	bool staged;            /* the band's current above CHARGE_STAGE_MV */
	bool hot_stop, ovp;
};

/*
 * Wired thermal table: 15 levels (1..15 -> row 0..14) x 10 columns (mA),
 * verified against annibale DTS mca_charger_thermal and mca_charger_thermal.ko
 * (0x1538..0x1544, 0x1934..0x19f0).
 */
#define CHARGER_THERMAL_LEVELS          15
#define CHARGER_THERMAL_CLEAR_ICL_MASK  0x1980u /* types 7, 8, 11, 12 */

struct charger_thermal_row {
	uint16_t icl_5v, icl_9v, ichg_5v, ichg_9v;
	uint16_t cp_ma[6];      /* DIV1 s/m, DIV2 s/m, DIV4 s/m */
};

static const struct charger_thermal_row charger_thermal_table[CHARGER_THERMAL_LEVELS] = {
	{ 1800, 1500, 1800, 3000, { 13500, 13500, 13500, 13500, 13500, 13500 } }, /* level 1 */
	{ 1800, 1500, 1800, 3000, { 11000, 11000, 11000, 11000, 11000, 11000 } }, /* level 2 */
	{ 1800, 1500, 1800, 3000, {  9000,  9000,  9000,  9000,  9000,  9000 } }, /* level 3 */
	{ 1800, 1500, 1800, 3000, {  8000,  8000,  8000,  8000,  8000,  8000 } }, /* level 4 */
	{ 1800, 1500, 1800, 3000, {  7000,  7000,  7000,  7000,  7000,  7000 } }, /* level 5 */
	{ 1800, 1400, 1800, 2800, {  6000,  6000,  6000,  6000,  6000,  6000 } }, /* level 6 */
	{ 1800, 1300, 1800, 2600, {  5000,  5000,  5000,  5000,  5000,  5000 } }, /* level 7 */
	{ 1800, 1150, 1800, 2310, {  4000,  4000,  4000,  4000,  4000,  4000 } }, /* level 8 */
	{ 1700, 1100, 1700, 2200, {  3500,  3500,  3500,  3500,  3500,  3500 } }, /* level 9 */
	{ 1600, 1000, 1600, 2000, {  3000,  3000,  3000,  3000,  3000,  3000 } }, /* level 10 */
	{ 1400,  900, 1400, 1800, {  2500,  2500,  2500,  2500,  2500,  2500 } }, /* level 11 */
	{ 1200,  850, 1200, 1600, {  2000,  2000,  2000,  2000,  2000,  2000 } }, /* level 12 */
	{ 1100,  750, 1100, 1500, {  1500,  1500,  1500,  1500,  1500,  1500 } }, /* level 13 */
	{ 1100,  650, 1000, 1000, {  1000,  1000,  1000,  1000,  1000,  1000 } }, /* level 14 */
	{ 1100,  600,  500,  500, {   500,   500,   500,   500,   500,   500 } }, /* level 15 */
};

struct charger_thermal_caps {
	bool     valid;         /* false for out-of-range (<0 or >15) or stale/unknown */
	bool     has_icl;
	bool     has_ichg;
	bool     has_cp;
	uint32_t icl_ma;
	uint32_t ichg_ma;
	uint32_t cp_ma[6];
};

static inline void
charger_thermal_limits(bool level_valid, int32_t level, int32_t xm_type, uint32_t confirmed_volt_mv,
    uint32_t ext_chg_ma, struct charger_thermal_caps *out)
{
	memset(out, 0, sizeof(*out));
	if (!level_valid || level < 0 || level > CHARGER_THERMAL_LEVELS) {
		return;
	}
	out->valid = true;
	if (level == 0) {
		if (ext_chg_ma > 0) {
			out->has_ichg = true;
			out->ichg_ma = ext_chg_ma;
		}
		return;
	}
	const struct charger_thermal_row *row = &charger_thermal_table[level - 1];
	bool is_9v = (confirmed_volt_mv == CHARGE_HVDCP_9V_MV);
	bool clear_icl = xm_type >= 0 && xm_type < 32 &&
	    (((CHARGER_THERMAL_CLEAR_ICL_MASK >> (unsigned)xm_type) & 1u) != 0);

	if (!clear_icl) {
		out->has_icl = true;
		out->icl_ma = is_9v ? row->icl_9v : row->icl_5v;
	}
	out->has_ichg = true;
	out->ichg_ma = is_9v ? row->ichg_9v : row->ichg_5v;
	if (ext_chg_ma > 0 && ext_chg_ma < out->ichg_ma) {
		out->ichg_ma = ext_chg_ma;
	}
	out->has_cp = true;
	for (unsigned i = 0; i < 6; i++) {
		out->cp_ma[i] = row->cp_ma[i];
	}
}

/*
 * 7-slot PD PDO table (qcom_adsp_pd_protocol.ko: count * 12, mca_protocol_pd_class.ko: 7).
 * Empty/malformed slots are kept in place so slot index matches the PD object position.
 */
#define MCA_PDO_MAX             7
#define MCA_PDO_BYTES           (MCA_PDO_MAX * 12u)
#define MCA_PPS_MV_MIN          3000u
#define MCA_PPS_MV_MAX          21000u
#define MCA_PPS_MV_STEP         20u
#define MCA_PPS_MA_STEP         50u
#define MCA_FIXED_MV_MIN        5000u
#define MCA_FIXED_MV_MAX        20000u

struct mca_pdo {
	uint32_t min_mv;
	uint32_t max_mv;
	uint32_t max_ma;
	bool     valid;
	bool     is_pps;
};

struct mca_pdo_table {
	struct mca_pdo slots[MCA_PDO_MAX];
	uint8_t  valid_count;
	uint8_t  malformed_count;
};

static inline uint32_t
charger_read_le32(const uint8_t *p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline void
mca_parse_pdos(const uint8_t *payload, uint32_t payload_len, struct mca_pdo_table *out)
{
	memset(out, 0, sizeof(*out));
	if (payload == NULL || payload_len < MCA_PDO_BYTES) {
		return;
	}
	for (unsigned i = 0; i < MCA_PDO_MAX; i++) {
		const uint8_t *entry = payload + i * 12u;
		int32_t min_mv = (int32_t)charger_read_le32(entry + 0);
		int32_t max_mv = (int32_t)charger_read_le32(entry + 4);
		int32_t max_ma = (int32_t)charger_read_le32(entry + 8);

		if (min_mv == 0 && max_mv == 0 && max_ma == 0) {
			continue;
		}
		if (min_mv <= 0 || max_mv <= 0 || max_ma <= 0 || min_mv > max_mv) {
			out->malformed_count++;
			continue;
		}
		out->slots[i].min_mv = (uint32_t)min_mv;
		out->slots[i].max_mv = (uint32_t)max_mv;
		out->slots[i].max_ma = (uint32_t)max_ma;
		out->slots[i].valid = true;
		out->slots[i].is_pps = (min_mv < max_mv);
		out->valid_count++;
	}
}

static inline bool
mca_encode_pps_pdo(const struct mca_pdo *pdo, uint32_t req_mv, uint32_t req_ma, uint32_t *wire_out)
{
	if (pdo == NULL || wire_out == NULL || !pdo->valid || !pdo->is_pps) {
		return false;
	}
	if (req_mv < MCA_PPS_MV_MIN || req_mv > MCA_PPS_MV_MAX ||
	    req_mv < pdo->min_mv || req_mv > pdo->max_mv ||
	    req_ma == 0 || req_ma > pdo->max_ma ||
	    (req_mv % MCA_PPS_MV_STEP) != 0 || (req_ma % MCA_PPS_MA_STEP) != 0) {
		return false;
	}
	*wire_out = ((req_mv / MCA_PPS_MV_STEP) << 16) | (req_ma / MCA_PPS_MA_STEP);
	return true;
}

static inline bool
mca_encode_fixed_pd_volt(const struct mca_pdo *pdo, uint32_t req_mv, uint32_t *wire_out)
{
	if (pdo == NULL || wire_out == NULL || !pdo->valid || pdo->is_pps) {
		return false;
	}
	if (req_mv < MCA_FIXED_MV_MIN || req_mv > MCA_FIXED_MV_MAX ||
	    req_mv != pdo->min_mv || req_mv != pdo->max_mv) {
		return false;
	}
	*wire_out = req_mv;
	return true;
}

/*
 * Dual-NTC connector antiburn evaluator (mca_connector_antiburn.ko 0xc80..0xec8).
 * Triggers on:
 *   1. T >= 65 C
 *   2. T >= 60 C && board_temp <= 50 C (b.le at 0xe54)
 *   3. T >= 35 C && rate_valid && rate >= 4 C/s
 * while enabled, not latched, and (cid || usb_online).
 * Recovers only when latched, all sensors & rate valid, T < 55 C, rate < 4 C/s,
 * !otg, and !cid; recovery sets recovered_needs_qualify so caller re-qualifies.
 */
#define ANTIBURN_TRIGGER_TEMP_C         65
#define ANTIBURN_RECHARGE_TEMP_C        55
#define ANTIBURN_MAX_BOARD_TEMP_C       50
#define ANTIBURN_COMB_CONN_TEMP_C       60
#define ANTIBURN_COMB_RATE_TEMP_C       35
#define ANTIBURN_MAX_RATE_C_PER_S       4
#define ANTIBURN_MIN_CMP_TEMP_C         25

enum antiburn_reason {
	ANTIBURN_REASON_NONE,
	ANTIBURN_REASON_OVER_TEMP,
	ANTIBURN_REASON_BOARD_COMB,
	ANTIBURN_REASON_RATE,
};

struct antiburn_input {
	bool     enabled;
	bool     ntc0_valid, ntc1_valid, board_valid, role_valid;
	int32_t  ntc0_c, ntc1_c, board_c;
	bool     cid, usb_online, otg;
	uint64_t now_ms;
};

struct antiburn_state {
	bool     baseline_valid;
	bool     rate_valid;
	bool     sensors_trusted;
	bool     triggered;
	bool     recovered_needs_qualify;
	uint8_t  reason;
	int32_t  last_t0_c, last_t1_c;
	int32_t  last_hot_c, last_rate_c_per_s;
	uint64_t last_ms;
};

static inline bool
antiburn_evaluate(struct antiburn_state *st, const struct antiburn_input *in)
{
	st->recovered_needs_qualify = false;
	bool sensors_ok = in->ntc0_valid && in->ntc1_valid && in->board_valid && in->role_valid;

	if (!sensors_ok) {
		st->baseline_valid = false;
		st->rate_valid = false;
		st->sensors_trusted = false;
		return st->triggered;
	}
	st->sensors_trusted = true;
	int32_t rate0 = 0, rate1 = 0;

	if (st->baseline_valid && in->now_ms > st->last_ms) {
		int64_t dt_ms = (int64_t)(in->now_ms - st->last_ms);

		rate0 = (int32_t)(((int64_t)(in->ntc0_c - st->last_t0_c) * 1000LL) / dt_ms);
		rate1 = (int32_t)(((int64_t)(in->ntc1_c - st->last_t1_c) * 1000LL) / dt_ms);
		st->rate_valid = true;
	} else {
		st->rate_valid = false;
	}
	st->last_t0_c = in->ntc0_c;
	st->last_t1_c = in->ntc1_c;
	st->last_ms = in->now_ms;
	st->baseline_valid = true;

	unsigned hot_ch = in->ntc0_c < in->ntc1_c ? 1u : 0u;
	int32_t hot_t = hot_ch ? in->ntc1_c : in->ntc0_c;
	int32_t hot_r = hot_ch ? rate1 : rate0;
	int32_t cmp_t = hot_t > ANTIBURN_MIN_CMP_TEMP_C ? hot_t : ANTIBURN_MIN_CMP_TEMP_C;

	st->last_hot_c = hot_t;
	st->last_rate_c_per_s = hot_r;

	if (in->enabled && !st->triggered && (in->cid || in->usb_online)) {
		if (cmp_t >= ANTIBURN_TRIGGER_TEMP_C) {
			st->triggered = true;
			st->reason = ANTIBURN_REASON_OVER_TEMP;
		} else if (cmp_t >= ANTIBURN_COMB_CONN_TEMP_C && in->board_c <= ANTIBURN_MAX_BOARD_TEMP_C) {
			st->triggered = true;
			st->reason = ANTIBURN_REASON_BOARD_COMB;
		} else if (st->rate_valid && cmp_t >= ANTIBURN_COMB_RATE_TEMP_C && hot_r >= ANTIBURN_MAX_RATE_C_PER_S) {
			st->triggered = true;
			st->reason = ANTIBURN_REASON_RATE;
		}
	} else if (st->triggered && st->rate_valid && cmp_t < ANTIBURN_RECHARGE_TEMP_C &&
	    hot_r < ANTIBURN_MAX_RATE_C_PER_S && !in->otg && !in->cid) {
		st->triggered = false;
		st->reason = ANTIBURN_REASON_NONE;
		st->recovered_needs_qualify = true;
	}
	return st->triggered;
}

/*
 * Charge-pump hardware safety status (sc8581_sy6541.ko §3.2 & §7.4).
 * CP_STATE (0x201c) tracks chip presence only; fast-charge active status and
 * shutdown confirmation are evaluated separately from chip readbacks.
 */
#define CP_CHIP_ID_SY6541       0x46u
#define CP_CHIP_ID_SC8581_A     0x61u
#define CP_CHIP_ID_SC8581_B     0x81u
#define CP_CHIP_ID_SC8585       0x85u

enum cp_mode_kind {
	CP_MODE_UNKNOWN = -1,
	CP_MODE_BYPASS = 0,
	CP_MODE_DIV2 = 1,
	CP_MODE_DIV4 = 2,
};

struct cp_hw_status {
	bool     present;
	bool     enabled;
	bool     mode_valid;
	bool     shutdown_requested;
	bool     shutdown_confirmed;
	uint8_t  chip_id;
	int8_t   mode;
	uint32_t fault_bits;
};

static inline bool
cp_chip_id_known(uint8_t chip_id)
{
	return chip_id == CP_CHIP_ID_SY6541 || chip_id == CP_CHIP_ID_SC8581_A ||
	    chip_id == CP_CHIP_ID_SC8581_B || chip_id == CP_CHIP_ID_SC8585;
}

static inline bool
cp_safety_allows_fastcharge(const struct cp_hw_status *cp)
{
	if (cp == NULL || !cp->present || !cp->enabled || !cp->mode_valid ||
	    !cp_chip_id_known(cp->chip_id) || cp->fault_bits != 0 || cp->shutdown_requested) {
		return false;
	}
	return cp->mode == CP_MODE_BYPASS || cp->mode == CP_MODE_DIV2 || cp->mode == CP_MODE_DIV4;
}

static inline bool
cp_safety_blocks_buck(const struct cp_hw_status *cp)
{
	if (cp == NULL) {
		return false;
	}
	/* Unknown shutdown readback holds FAULT and forbids merging back into Buck. */
	return cp->shutdown_requested && !cp->shutdown_confirmed;
}

/*
 * The band for a temperature in hundredths of a degree. PREVIOUS (-1 for none)
 * is kept while within its hysteresis, only on the way towards CHARGE_BAND_MIDDLE:
 * a tighter band always takes over immediately at its edge.
 */
static inline unsigned
charge_band_for(int32_t hundredths, int previous)
{
	unsigned band = 0, away, was_away;

	while (band + 1 < CHARGE_BANDS && hundredths >= charge_bands[band].high_c * 100) {
		band++;
	}
	if (previous < 0 || (unsigned)previous == band) {
		return band;
	}
	const struct charge_band *was = &charge_bands[previous];
	away = band > CHARGE_BAND_MIDDLE ? band - CHARGE_BAND_MIDDLE : CHARGE_BAND_MIDDLE - band;
	was_away = (unsigned)previous > CHARGE_BAND_MIDDLE ? (unsigned)previous - CHARGE_BAND_MIDDLE :
	    CHARGE_BAND_MIDDLE - (unsigned)previous;
	if (away < was_away && hundredths >= (was->low_c - was->low_hys_c) * 100 &&
	    hundredths < (was->high_c + was->high_hys_c) * 100) {
		return (unsigned)previous;
	}
	return band;
}

struct charge_policy_constraints {
	uint32_t confirmed_volt_mv;     /* 9000 only when 9 V contract is confirmed; else 0 or 5000 */
	bool     thermal_level_valid;
	int32_t  thermal_level;
	uint32_t thermal_ext_chg_ma;
	uint32_t port_icl_cap_ma;       /* 0 = no override; else upper bound from verified port budget */
	uint32_t port_ichg_cap_ma;      /* 0 = no override */
	uint32_t fault_mask;            /* CHG_FAULT_* bits */
	bool     battery_only;          /* sysctl kern.annibale.battery_only */
	bool     force_stop;            /* missing temperature/voltage or SOC hold */
};

static inline void
charge_limits_for_ex(int32_t hundredths, int32_t vbat_mv, int32_t type, int32_t pdo_ma,
    const struct charge_policy_constraints *c, struct charge_latch *latch, struct charge_limits *limits)
{
	unsigned band = charge_band_for(hundredths, latch->band);
	const struct charge_band *b = &charge_bands[band];
	int32_t norm_type = (type >= 0 && type < XM_TYPES) ? type : XM_RESERVED_13;
	const struct charge_input *in = &charge_inputs[norm_type];
	uint32_t icl_ma = in->icl_ma, type_ichg_ma = in->ichg_ma, ma;
	uint32_t confirmed_mv = c != NULL ? c->confirmed_volt_mv : 0;

	if (norm_type >= XM_HVDCP2 && norm_type <= XM_HVDCP3P5 && confirmed_mv == CHARGE_HVDCP_9V_MV) {
		const struct charge_input *hv = &charge_inputs_hvdcp_9v[norm_type - XM_HVDCP2];

		icl_ma = hv->icl_ma;
		type_ichg_ma = hv->ichg_ma;
	}
	if ((int)band != latch->band) {
		latch->staged = vbat_mv > CHARGE_STAGE_MV;
	} else if (latch->staged ? vbat_mv < CHARGE_STAGE_MV - CHARGE_STAGE_HYST_MV : vbat_mv > CHARGE_STAGE_MV) {
		latch->staged = !latch->staged;
	}
	latch->band = (int)band;
	if (b->fv_mv > CHARGE_HOT_FV_MV || vbat_mv < b->fv_mv - CHARGE_HOT_RESUME_MV) {
		latch->hot_stop = false;
	} else if (vbat_mv >= b->fv_mv - CHARGE_HOT_STOP_MV) {
		latch->hot_stop = true;
	}
	if (vbat_mv > CHARGE_VBAT_OVP_MV + CHARGE_VBAT_OVP_HYS_MV) {
		latch->ovp = true;
	} else if (vbat_mv <= CHARGE_VBAT_OVP_MV - CHARGE_VBAT_OVP_BACK_MV) {
		latch->ovp = false;
	}
	if (norm_type >= XM_PD && norm_type <= XM_PPS) {
		uint32_t pdo = pdo_ma > 0 ? (uint32_t)pdo_ma : CHARGE_PD_NO_PDO_MA;
		uint32_t cap = (confirmed_mv == CHARGE_PD_5V_MV) ? CHARGE_PD_5V_ICL_MA : CHARGE_PD_9V_ICL_MA;

		icl_ma = pdo < cap ? pdo : cap;
	}
	ma = latch->staged ? b->staged_ma : b->ma;
	uint32_t ichg_ma = ma < type_ichg_ma ? ma : type_ichg_ma;
	bool stop_fault = false, isolate = false;

	if (c != NULL) {
		if (c->port_icl_cap_ma > 0 && c->port_icl_cap_ma < icl_ma) {
			icl_ma = c->port_icl_cap_ma;
		}
		if (c->port_ichg_cap_ma > 0 && c->port_ichg_cap_ma < ichg_ma) {
			ichg_ma = c->port_ichg_cap_ma;
		}
		if (c->thermal_level_valid) {
			struct charger_thermal_caps th;

			charger_thermal_limits(true, c->thermal_level, norm_type, confirmed_mv,
			    c->thermal_ext_chg_ma, &th);
			if (th.valid) {
				if (th.has_icl && th.icl_ma < icl_ma) {
					icl_ma = th.icl_ma;
				}
				if (th.has_ichg && th.ichg_ma < ichg_ma) {
					ichg_ma = th.ichg_ma;
				}
			}
		}
		stop_fault = c->force_stop || (c->fault_mask & CHG_FAULT_STOP_MASK) != 0;
		isolate = c->battery_only || (c->fault_mask & CHG_FAULT_ISOLATE_MASK) != 0;
	}
	limits->enable = ma != 0 && !latch->hot_stop && !latch->ovp && !stop_fault;
	limits->input_suspend = isolate;
	limits->icl_ma = icl_ma;
	limits->ichg_ma = ichg_ma;
	limits->fv_mv = b->fv_mv;
	limits->iterm_ma = b->iterm_ma + CHARGE_ITERM_COMP_MA;
}

static inline void
charge_limits_for(int32_t hundredths, int32_t vbat_mv, int32_t type, int32_t pdo_ma, struct charge_latch *latch,
    struct charge_limits *limits)
{
	charge_limits_for_ex(hundredths, vbat_mv, type, pdo_ma, NULL, latch, limits);
}

/*
 * Map Xiaomi charger type (MCA 0x2000c) to Linux POWER_SUPPLY_USB_TYPE_* used by
 * AnnibaleBattery::family_code(). When the DSP has not answered the type yet,
 * falls back to host_link ? SDP (1) : DCP (2).
 */
static inline int32_t
charger_xm_to_usb_type(bool type_valid, int32_t xm_type, bool host_link)
{
	if (!type_valid) {
		return host_link ? 1 : 2;
	}
	switch (xm_type) {
	case XM_SDP:
		return 1;
	case XM_CDP:
		return 3;
	case XM_DCP:
	case XM_HVDCP2:
	case XM_HVDCP3:
	case XM_HVDCP3_B:
	case XM_HVDCP3P5:
		return 2;
	case XM_TYPEC:
		return 5;
	case XM_PD:
	case XM_PD_VERIFY:
	case XM_PPS:
		return 6;
	default:
		return 0;       /* kIOPSFamilyCodeUSBUnknown */
	}
}

struct charger_contract {
	bool     confirmed;
	uint8_t  source;        /* enum charger_contract_src */
	uint32_t voltage_mv;
	uint32_t current_ma;
};

/*
 * Derive the confirmed adapter contract for iOS AdapterDetails (§4.2).
 * Never fabricates 5 V / 2 A when the type or PD contract is unknown or being
 * renegotiated; never depends on instantaneous IBAT so full-charge taper does
 * not alter reported adapter capability.
 */
static inline void
charger_select_contract(bool external, bool vbus_valid, int32_t vbus_uv, bool type_valid, int32_t xm_type,
    const struct mca_pdo_table *pdos, struct charger_contract *out)
{
	memset(out, 0, sizeof(*out));
	if (!external || !vbus_valid || vbus_uv <= 4000000 || !type_valid || xm_type <= XM_UNKNOWN ||
	    xm_type >= XM_TYPES) {
		return;
	}
	if (xm_type >= XM_PD && xm_type <= XM_PPS) {
		if (pdos != NULL) {
			uint32_t vbus_mv = (uint32_t)(vbus_uv / 1000);
			int best_idx = -1;
			uint32_t best_diff = UINT32_MAX;

			for (unsigned i = 0; i < MCA_PDO_MAX; i++) {
				const struct mca_pdo *slot = &pdos->slots[i];

				if (!slot->valid || slot->is_pps) {
					continue;
				}
				uint32_t mv = slot->max_mv;
				uint32_t margin = mv / 5u;
				if (vbus_mv >= mv - margin && vbus_mv <= mv + margin) {
					uint32_t diff = vbus_mv >= mv ? (vbus_mv - mv) : (mv - vbus_mv);
					if (diff < best_diff) {
						best_diff = diff;
						best_idx = (int)i;
					}
				}
			}
			if (best_idx >= 0) {
				out->confirmed = true;
				out->source = (best_idx == 0) ? CHG_CONTRACT_PDO_5V : CHG_CONTRACT_PDO_FIXED;
				out->voltage_mv = pdos->slots[best_idx].max_mv;
				out->current_ma = pdos->slots[best_idx].max_ma;
			}
		}
		return;
	}
	out->confirmed = true;
	out->source = CHG_CONTRACT_TYPE_5V;
	out->voltage_mv = 5000u;
	switch (xm_type) {
	case XM_SDP:
		out->current_ma = 500u;
		break;
	case XM_CDP:
		out->current_ma = 900u;
		break;
	case XM_FLOAT:
	case XM_OCP:
		out->current_ma = 1000u;
		break;
	case XM_DCP:
	case XM_TYPEC:
	case XM_HVDCP2:
	case XM_HVDCP3:
	case XM_HVDCP3_B:
	case XM_HVDCP3P5:
		out->current_ma = 1500u;
		break;
	default:
		out->current_ma = 500u;
		break;
	}
}

/* Compute Stage 1 supervisor state from current verified inputs (§7.2). */
static inline enum charger_fsm_state
charger_fsm_evaluate(bool external, bool temp_valid, bool type_valid, int32_t xm_type, bool limits_enable,
    uint32_t fault_mask, const struct cp_hw_status *cp)
{
	if ((fault_mask & (CHG_FAULT_ISOLATE_MASK | CHG_FAULT_STOP_UNCONF | CHG_FAULT_CP_SHUTDOWN)) != 0 ||
	    cp_safety_blocks_buck(cp)) {
		return CHG_STATE_FAULT;
	}
	if (!external) {
		return CHG_STATE_DETACHED;
	}
	if (!temp_valid || !limits_enable || (fault_mask & CHG_FAULT_SINK_SUSPEND) != 0) {
		return CHG_STATE_HOLD;
	}
	if (!type_valid || xm_type == XM_UNKNOWN) {
		return CHG_STATE_QUALIFY;
	}
	return CHG_STATE_BUCK;
}

static inline const char *
charger_fsm_name(enum charger_fsm_state st)
{
	switch (st) {
	case CHG_STATE_DETACHED:    return "detached";
	case CHG_STATE_QUALIFY:     return "qualify";
	case CHG_STATE_BUCK:        return "buck";
	case CHG_STATE_NEGOTIATING: return "negotiating";
	case CHG_STATE_CP_ACTIVE:   return "cp_active";
	case CHG_STATE_EXIT:        return "exit";
	case CHG_STATE_HOLD:        return "hold";
	case CHG_STATE_FAULT:       return "fault";
	default:                    return "unknown";
	}
}

/*
 * Wave-62 + Wave-74 charging parity: health charge limit (chg_limit_soc with
 * 5% hysteresis) and RedMagic-style bypass charging / charge separation
 * (0=off, 1=manual, 2=auto_game) with 20% SOC floor hysteresis and Wave-74
 * tightened heavy/light predicate so pure fast-charging warmth (~38 C at low
 * GPU load) never falsely triggers bypass stop.
 */
#define ANN_CHG_BYPASS_MODE_OFF         0u
#define ANN_CHG_BYPASS_MODE_MANUAL      1u
#define ANN_CHG_BYPASS_MODE_AUTO_GAME   2u

#define ANN_CHG_BYPASS_RSN_NONE         0u
#define ANN_CHG_BYPASS_RSN_MANUAL       1u
#define ANN_CHG_BYPASS_RSN_AUTO_GAME    2u
#define ANN_CHG_BYPASS_RSN_UNPLUGGED    3u
#define ANN_CHG_BYPASS_RSN_LOW_SOC      4u
#define ANN_CHG_BYPASS_RSN_DARK         5u
#define ANN_CHG_BYPASS_RSN_LOW_PWR      6u
#define ANN_CHG_BYPASS_RSN_IDLE         7u

#define ANN_CHG_BYPASS_FLOOR_MIN        15u
#define ANN_CHG_BYPASS_FLOOR_MAX        95u
#define ANN_CHG_BYPASS_FLOOR_DEFAULT    20u
#define ANN_CHG_BYPASS_HYST_SOC         2u
#define ANN_CHG_BYPASS_ENTER_STREAK     2u
#define ANN_CHG_BYPASS_EXIT_STREAK      3u
#define ANN_CHG_LIMIT_SOC_MIN           50u
#define ANN_CHG_LIMIT_SOC_MAX           100u
#define ANN_CHG_LIMIT_SOC_DELTA         5u

struct ann_chg_policy_w62 {
	uint32_t bypass_active;
	uint32_t bypass_reason;
	uint32_t heavy_streak;
	uint32_t light_streak;
	uint32_t limit_en_want;
	uint32_t limit_target_soc;
	uint32_t limit_delta_soc;
	uint32_t limit_hold_active;
	uint32_t bypass_entries;
	uint32_t bypass_exits;
};

struct ann_chg_inputs_w62 {
	uint32_t bypass_mode;
	uint32_t bypass_floor;
	uint32_t limit_soc;
	bool     usb_online;
	int64_t  usb_max_mw;
	int32_t  usb_vbus_mv;
	int32_t  usb_icl_ma;
	int32_t  soc_pct;
	bool     panel_dark;
	int32_t  raw_batt_dc;           /* 0.1 C, <= -2700 if unknown */
	int32_t  soc_temp_dc;           /* 0.1 C, <= -2700 if unknown */
	uint32_t gpu_busy_pct;          /* 0..100 */
};

static inline const char *
ann_chg_bypass_reason_name(uint32_t rsn)
{
	switch (rsn) {
	case ANN_CHG_BYPASS_RSN_NONE:      return "none";
	case ANN_CHG_BYPASS_RSN_MANUAL:    return "manual";
	case ANN_CHG_BYPASS_RSN_AUTO_GAME: return "auto_game";
	case ANN_CHG_BYPASS_RSN_UNPLUGGED: return "unplugged";
	case ANN_CHG_BYPASS_RSN_LOW_SOC:   return "low_soc";
	case ANN_CHG_BYPASS_RSN_DARK:      return "dark";
	case ANN_CHG_BYPASS_RSN_LOW_PWR:   return "low_pwr";
	case ANN_CHG_BYPASS_RSN_IDLE:      return "idle";
	default:                           return "unknown";
	}
}

static inline void
ann_chg_policy_step_w62(struct ann_chg_policy_w62 *st, const struct ann_chg_inputs_w62 *in)
{
	if (st == NULL || in == NULL) {
		return;
	}
	uint32_t floor_pct = in->bypass_floor;
	if (floor_pct < ANN_CHG_BYPASS_FLOOR_MIN) {
		floor_pct = ANN_CHG_BYPASS_FLOOR_MIN;
	} else if (floor_pct > ANN_CHG_BYPASS_FLOOR_MAX) {
		floor_pct = ANN_CHG_BYPASS_FLOOR_MAX;
	}
	int32_t floor_enter = (int32_t)floor_pct;
	int32_t floor_exit = (floor_pct > ANN_CHG_BYPASS_FLOOR_MIN) ?
	    (int32_t)(floor_pct - ANN_CHG_BYPASS_HYST_SOC) :
	    (int32_t)(ANN_CHG_BYPASS_FLOOR_MIN - ANN_CHG_BYPASS_HYST_SOC);
	bool prev_bypass = (st->bypass_active != 0u);
	bool next_bypass = false;
	uint32_t reason = ANN_CHG_BYPASS_RSN_NONE;

	/* 1. Health charge SOC limit (0 or 100 = disabled; 50..99 = enabled with 5% hysteresis) */
	if (in->limit_soc >= ANN_CHG_LIMIT_SOC_MIN && in->limit_soc < ANN_CHG_LIMIT_SOC_MAX) {
		st->limit_en_want = 1u;
		st->limit_target_soc = in->limit_soc;
		st->limit_delta_soc = ANN_CHG_LIMIT_SOC_DELTA;
		int32_t resume_soc = (int32_t)(in->limit_soc - ANN_CHG_LIMIT_SOC_DELTA);
		if (!in->usb_online || in->soc_pct < 0) {
			st->limit_hold_active = 0u;
		} else if (st->limit_hold_active != 0u) {
			if (in->soc_pct <= resume_soc) {
				st->limit_hold_active = 0u;
			}
		} else if (in->soc_pct >= (int32_t)in->limit_soc) {
			st->limit_hold_active = 1u;
		}
	} else {
		st->limit_en_want = 0u;
		st->limit_target_soc = ANN_CHG_LIMIT_SOC_MAX;
		st->limit_delta_soc = ANN_CHG_LIMIT_SOC_DELTA;
		st->limit_hold_active = 0u;
	}

	/* 2. Bypass charging (charge separation) fail-closed state machine */
	if (in->bypass_mode == ANN_CHG_BYPASS_MODE_OFF) {
		st->heavy_streak = 0u;
		st->light_streak = 0u;
		next_bypass = false;
		reason = ANN_CHG_BYPASS_RSN_NONE;
	} else if (!in->usb_online) {
		st->heavy_streak = 0u;
		st->light_streak = 0u;
		next_bypass = false;
		reason = ANN_CHG_BYPASS_RSN_UNPLUGGED;
	} else if (in->soc_pct < 0 || (!prev_bypass && in->soc_pct < floor_enter) ||
	    (prev_bypass && in->soc_pct <= floor_exit)) {
		st->heavy_streak = 0u;
		st->light_streak = 0u;
		next_bypass = false;
		reason = ANN_CHG_BYPASS_RSN_LOW_SOC;
	} else if (in->bypass_mode == ANN_CHG_BYPASS_MODE_MANUAL) {
		st->heavy_streak = 0u;
		st->light_streak = 0u;
		next_bypass = true;
		reason = ANN_CHG_BYPASS_RSN_MANUAL;
	} else {
		/* Only the confirmed, capped budget can establish available power.
		 * A voltage or type-table current by itself is not a contract. */
		bool high_pwr = in->usb_max_mw >= 10000LL;
		bool soc_valid = (in->soc_temp_dc > -2700 && in->soc_temp_dc < 1500);
		bool batt_valid = (in->raw_batt_dc > -2700 && in->raw_batt_dc < 1500);
		bool heavy = (in->gpu_busy_pct >= 35u) ||
		    (soc_valid && in->soc_temp_dc >= 680) ||
		    (in->gpu_busy_pct >= 20u &&
		        ((soc_valid && in->soc_temp_dc >= 620) ||
		         (batt_valid && in->raw_batt_dc >= 380)));
		bool light = (in->gpu_busy_pct < 15u) &&
		    (!soc_valid || in->soc_temp_dc <= 550);

		if (in->panel_dark) {
			st->heavy_streak = 0u;
			st->light_streak = 0u;
			next_bypass = false;
			reason = ANN_CHG_BYPASS_RSN_DARK;
		} else if (!high_pwr) {
			st->heavy_streak = 0u;
			st->light_streak = 0u;
			next_bypass = false;
			reason = ANN_CHG_BYPASS_RSN_LOW_PWR;
		} else if (prev_bypass) {
			st->heavy_streak = ANN_CHG_BYPASS_ENTER_STREAK;
			if (light) {
				if (st->light_streak < ANN_CHG_BYPASS_EXIT_STREAK) {
					st->light_streak++;
				}
			} else {
				st->light_streak = 0u;
			}
			if (st->light_streak >= ANN_CHG_BYPASS_EXIT_STREAK) {
				st->heavy_streak = 0u;
				next_bypass = false;
				reason = ANN_CHG_BYPASS_RSN_IDLE;
			} else {
				next_bypass = true;
				reason = ANN_CHG_BYPASS_RSN_AUTO_GAME;
			}
		} else {
			st->light_streak = 0u;
			if (heavy) {
				if (st->heavy_streak < ANN_CHG_BYPASS_ENTER_STREAK) {
					st->heavy_streak++;
				}
			} else {
				st->heavy_streak = 0u;
			}
			if (st->heavy_streak >= ANN_CHG_BYPASS_ENTER_STREAK) {
				next_bypass = true;
				reason = ANN_CHG_BYPASS_RSN_AUTO_GAME;
			} else {
				next_bypass = false;
				reason = ANN_CHG_BYPASS_RSN_IDLE;
			}
		}
	}

	if (next_bypass && !prev_bypass) {
		st->bypass_entries++;
	} else if (!next_bypass && prev_bypass) {
		st->bypass_exits++;
	}
	st->bypass_active = next_bypass ? 1u : 0u;
	st->bypass_reason = reason;
}

#endif /* _ANNIBALE_CHARGER_POLICY_INC_ */
