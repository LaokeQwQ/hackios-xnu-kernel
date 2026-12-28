/*
 * Included by annibale_battery.c after annibale_charger_mca.inc.
 * Stage 3A opt-in fixed 9 V PD (14.4 W Buck) orchestration over ADSP MCA
 * property 0x21018 (MCA_PROP_FIXED_PD_VOLT).
 *
 * Strictly fail-closed:
 * - Default chg_hv=0 executes zero 0x21018 writes and leaves 5 V Buck behavior intact.
 * - Opt-in chg_hv=1 requires active pmic_adc5=2, healthy dual-NTC antiburn
 *   (hv_allowed && !active), exact 9000/9000 mV fixed PDO, valid JEITA window
 *   (-9..48 C), zero faults, !battery_only, !chls_hold, !otg_sourcing, and a
 *   DSP-confirmed Buck ICL <= min(1600, pdo9v.max_ma) before sending 9000 mV.
 * - Any precondition drop, gauge failure, VBUS > 9800 mV, or 5 s confirmation
 *   timeout sends 5000 mV fallback with 1 s retry until confirmed or detached.
 */
#ifndef _ANNIBALE_CHARGER_HV_INC_
#define _ANNIBALE_CHARGER_HV_INC_

/* chg_hv_enabled is declared in annibale_battery.c before annibale_charger_mca.inc. */

static void
pmic_glink_hv_eval_9v(int32_t xm_type, const struct mca_pdo_table *pdos,
    bool temp_valid, int32_t temp_hundredths, uint32_t fault_mask,
    bool antiburn_ok, bool batt_only, bool vbus_valid, int32_t vbus_uv,
    struct charger_fixed_9v_eval *out)
{
	struct charger_fixed_9v_pdo wire_pdos[MCA_PDO_MAX];
	uint32_t vbus_mv = (vbus_valid && vbus_uv > 0) ? (uint32_t)(vbus_uv / 1000) : 0u;

	memset(wire_pdos, 0, sizeof(wire_pdos));
	if (pdos != NULL) {
		for (unsigned i = 0; i < MCA_PDO_MAX; i++) {
			if (pdos->slots[i].valid && !pdos->slots[i].is_pps) {
				wire_pdos[i].min_mv = pdos->slots[i].min_mv;
				wire_pdos[i].max_mv = pdos->slots[i].max_mv;
				wire_pdos[i].max_ma = pdos->slots[i].max_ma;
			}
		}
	}
	uint32_t u_type = xm_type >= 0 ? (uint32_t)xm_type : 0u;
	charger_fixed_9v_evaluate(u_type, wire_pdos, (uint8_t)MCA_PDO_MAX,
	    temp_valid, temp_hundredths, fault_mask != 0u, antiburn_ok, batt_only,
	    vbus_mv, vbus_valid && vbus_uv > 0, out);
}

/*
 * Check before charge_limits_for_ex() whether Stage 3A requires holding Buck
 * ICL at the 9 V cap (<= min(1600, pdo9v.max_ma)) rather than lifting to 5 V
 * 2500 mA. Always returns false when chg_hv == 0.
 */
static bool
pmic_glink_hv_precheck_icl_cap(int32_t temp_hundredths, int32_t xm_type,
    const struct mca_pdo_table *pdos, uint32_t fault_mask, bool chls_hold,
    bool batt_only, bool vbus_valid, int32_t vbus_uv, uint32_t *cap_ma_out)
{
	if (cap_ma_out != NULL) {
		*cap_ma_out = 0u;
	}
	if (!chg_hv_enabled) {
		return false;
	}

	lck_mtx_lock(&pmic_glink_lock);
	bool adc5_ok = pmic_glink_state.diag_adc5_active;
	bool ab_ok = adc5_ok && pmic_glink_state.diag_ab_hv_allowed && !pmic_glink_state.diag_ab_active;
	bool hv_live = pmic_glink_state.hv.requested_mv == CHARGER_HV_TARGET_9V_MV ||
	    pmic_glink_state.hv.confirmed_mv == CHARGER_HV_TARGET_9V_MV ||
	    pmic_glink_state.hv.revert_pending;
	bool blocked = pmic_glink_state.hv.session_blocked;
	uint32_t prev_cap = pmic_glink_state.hv.target_icl_ma;
	lck_mtx_unlock(&pmic_glink_lock);

	struct charger_fixed_9v_eval eval9v;
	pmic_glink_hv_eval_9v(xm_type, pdos, true, temp_hundredths, fault_mask,
	    ab_ok, batt_only, vbus_valid, vbus_uv, &eval9v);

	if (hv_live) {
		if (cap_ma_out != NULL) {
			uint32_t cap = eval9v.eligible ? eval9v.target_icl_ma :
			    (prev_cap > 0u && prev_cap <= CHARGER_FIXED_9V_BUCK_ICL_MA ? prev_cap :
			    CHARGER_FIXED_9V_BUCK_ICL_MA);
			*cap_ma_out = cap;
		}
		return true;
	}
	if (!blocked && !chls_hold && ab_ok && eval9v.eligible) {
		if (cap_ma_out != NULL) {
			*cap_ma_out = eval9v.target_icl_ma;
		}
		return true;
	}
	return false;
}

static void
pmic_glink_hv_fallback_if_active(void)
{
	if (!chg_hv_enabled) {
		return;
	}
	lck_mtx_lock(&pmic_glink_lock);
	bool need_rev = pmic_glink_state.tx_fn != NULL &&
	    (pmic_glink_state.hv.requested_mv == CHARGER_HV_TARGET_9V_MV ||
	    pmic_glink_state.hv.confirmed_mv == CHARGER_HV_TARGET_9V_MV ||
	    pmic_glink_state.hv.revert_pending);
	uint32_t gen = pmic_glink_state.glink_gen;
	uint32_t sgen = pmic_glink_state.supply_gen;
	if (need_rev) {
		pmic_glink_state.hv.revert_pending = true;
		pmic_glink_state.hv.confirmed_mv = 0u;
		pmic_glink_state.hv.last_reason = (uint8_t)CHARGER_HV_REASON_INELIGIBLE;
	}
	lck_mtx_unlock(&pmic_glink_lock);
	if (!need_rev) {
		return;
	}
	enum mca_txn_status st = pmic_glink_mca_write_u32(MCA_PROP_FIXED_PD_VOLT,
	    CHARGER_HV_TARGET_5V_MV);
	lck_mtx_lock(&pmic_glink_lock);
	if (pmic_glink_state.glink_gen == gen && pmic_glink_state.supply_gen == sgen) {
		if (st == MCA_TXN_OK) {
			pmic_glink_state.hv.requested_mv = CHARGER_HV_TARGET_5V_MV;
			pmic_glink_state.hv.confirmed_mv = 0u;
			pmic_glink_state.hv.revert_pending = false;
			pmic_glink_state.hv_rev_ok++;
		} else {
			pmic_glink_state.hv.revert_pending = true;
			pmic_glink_state.hv_rev_err++;
		}
	}
	lck_mtx_unlock(&pmic_glink_lock);
}

/*
 * Run one Stage 3A fixed 9 V transition step outside pmic_glink_lock after
 * Buck limits and Stage 2 ADC5 antiburn telemetry are updated. Returns true
 * when a 1 s follow-up sample is required (ICL clamp, 9 V confirm, or revert).
 */
static bool
pmic_glink_hv_step(bool external, bool otg_sourcing, int32_t temp_hundredths,
    bool type_valid, int32_t xm_type, const struct mca_pdo_table *pdos,
    bool vbus_valid, int32_t vbus_uv, bool limits_enable, bool chls_hold,
    uint32_t fault_mask)
{
	if (!chg_hv_enabled) {
		return false;
	}

	uint64_t now_ms = adc5_abs_to_ms(mach_absolute_time());
	struct charger_hv_input in;
	struct charger_hv_decision dec;
	struct mca_pdo req_pdo;
	uint32_t gen = 0, sgen = 0;
	bool tx_ready = false;

	memset(&in, 0, sizeof(in));
	memset(&req_pdo, 0, sizeof(req_pdo));

	lck_mtx_lock(&pmic_glink_lock);
	gen = pmic_glink_state.glink_gen;
	sgen = pmic_glink_state.supply_gen;
	tx_ready = pmic_glink_state.tx_fn != NULL;
	in.opt_in_enabled = chg_hv_enabled;
	in.external = external;
	in.otg_sourcing = otg_sourcing;
	in.adc5_active = pmic_glink_state.diag_adc5_active;
	in.antiburn_active = pmic_glink_state.diag_ab_active;
	in.antiburn_hv_allowed = pmic_glink_state.diag_ab_hv_allowed;
	in.limits_enable = limits_enable;
	in.chls_hold = chls_hold;
	in.applied_ok = pmic_glink_state.applied_set &&
	    pmic_glink_state.applied_gen == gen &&
	    pmic_glink_state.applied.enable &&
	    !pmic_glink_state.applied.input_suspend;
	in.applied_icl_ma = pmic_glink_state.applied.icl_ma;
	in.vbus_valid = vbus_valid && vbus_uv > 0;
	in.vbus_mv = in.vbus_valid ? (uint32_t)(vbus_uv / 1000) : 0u;
	in.now_ms = now_ms;

	bool ab_ok = in.adc5_active && in.antiburn_hv_allowed && !in.antiburn_active;
	pmic_glink_hv_eval_9v(type_valid ? xm_type : XM_UNKNOWN, pdos, true,
	    temp_hundredths, fault_mask, ab_ok, battery_only != 0,
	    vbus_valid, vbus_uv, &in.eval9v);

	charger_hv_stage3a_decide(&pmic_glink_state.hv, &in, &dec);
	if (dec.action == CHARGER_HV_ACT_REQ_9V && pdos != NULL &&
	    in.eval9v.pdo_slot < MCA_PDO_MAX) {
		req_pdo = pdos->slots[in.eval9v.pdo_slot];
	}
	lck_mtx_unlock(&pmic_glink_lock);

	if (!tx_ready) {
		return dec.want_fast_poll;
	}

	if (dec.action == CHARGER_HV_ACT_REQ_9V) {
		uint32_t wire_mv = 0u;

		if (!mca_encode_fixed_pd_volt(&req_pdo, CHARGER_HV_TARGET_9V_MV, &wire_mv)) {
			return false;
		}
		enum mca_txn_status st = pmic_glink_mca_write_u32(MCA_PROP_FIXED_PD_VOLT, wire_mv);
		lck_mtx_lock(&pmic_glink_lock);
		if (pmic_glink_state.glink_gen == gen && pmic_glink_state.supply_gen == sgen) {
			if (st == MCA_TXN_OK) {
				pmic_glink_state.hv.requested_mv = wire_mv;
				pmic_glink_state.hv.confirmed_mv = 0u;
				pmic_glink_state.hv.req_ms = now_ms;
				pmic_glink_state.hv_req_ok++;
			} else {
				pmic_glink_state.hv_req_err++;
				if (st == MCA_TXN_DSP_ERR) {
					pmic_glink_state.hv.session_blocked = true;
					pmic_glink_state.hv.last_reason = (uint8_t)CHARGER_HV_REASON_BLOCKED;
				}
			}
		}
		lck_mtx_unlock(&pmic_glink_lock);
		if (st == MCA_TXN_OK) {
			printf("battery: stage3a fixed PD 9000 mV requested (slot %u, ICL cap %u mA)\n",
			    (unsigned)in.eval9v.pdo_slot, (unsigned)in.eval9v.target_icl_ma);
		} else {
			printf("battery: stage3a fixed PD 9000 mV request failed (status %u)\n", (unsigned)st);
		}
		return true;
	}

	if (dec.action == CHARGER_HV_ACT_REVERT_5V) {
		enum mca_txn_status st = pmic_glink_mca_write_u32(MCA_PROP_FIXED_PD_VOLT,
		    CHARGER_HV_TARGET_5V_MV);
		lck_mtx_lock(&pmic_glink_lock);
		if (pmic_glink_state.glink_gen == gen && pmic_glink_state.supply_gen == sgen) {
			if (st == MCA_TXN_OK) {
				pmic_glink_state.hv.requested_mv = CHARGER_HV_TARGET_5V_MV;
				pmic_glink_state.hv.confirmed_mv = 0u;
				pmic_glink_state.hv.revert_pending = false;
				pmic_glink_state.hv_rev_ok++;
			} else {
				pmic_glink_state.hv.revert_pending = true;
				pmic_glink_state.hv_rev_err++;
			}
		}
		lck_mtx_unlock(&pmic_glink_lock);
		printf("battery: stage3a fixed PD fallback 5000 mV %s (reason %u)\n",
		    st == MCA_TXN_OK ? "acked" : "retry-pending", (unsigned)dec.reason);
		return true;
	}

	return dec.want_fast_poll;
}

#endif /* _ANNIBALE_CHARGER_HV_INC_ */
