/* The battery thread's wait between two samples (included by annibale_battery.c) */

/*
 * Waits INTERVAL_MS for the next sample, or less: as Xiaomi's qcom_subpmic_notify_cb() reads the supply
 * again at once on a notification, and AppleSmartBattery publishes on the charger's interrupt. Without
 * notifications from the DSP the charger's state register stands in for them. True when woken early.
 */
static bool
battery_wait(uint32_t interval_ms)
{
	static int chgr_was = -1;
	bool charges = annibale_battery_external() && !battery_only;
	uint64_t due = annibale_rest_deadline(interval_ms, interval_ms == SAMPLE_MS && !charges ? SAMPLE_REST_MS : interval_ms);
	delay_for_interval(SAMPLE_GAP_MS, NSEC_PER_MSEC);
	for (;;) {
		uint64_t until = due;
		uint32_t notices, op, id;
		int32_t value;
		bool notified;
		uint8_t status = 0;

		if (chgr_mod.found) {
			until = annibale_rest_deadline(CHGR_POLL_MS, 2 * CHGR_POLL_MS);
			until = until < due ? until : due;
		}
		lck_mtx_lock(&pmic_glink_lock);
		if (!pmic_glink_state.notified && !pmic_glink_state.chls_changed &&
		    !pmic_glink_state.policy_changed && mach_absolute_time() < until) {
			(void)lck_mtx_sleep_deadline(&pmic_glink_lock, LCK_SLEEP_DEFAULT, (event_t)&pmic_glink_state.notified,
			    THREAD_UNINT, until);
		}
		notified = pmic_glink_state.notified;
		bool chls_changed = pmic_glink_state.chls_changed;
		bool policy_changed = pmic_glink_state.policy_changed;
		pmic_glink_state.policy_changed = false;
		pmic_glink_state.notified = false;
		pmic_glink_state.chls_changed = false;
		notices = pmic_glink_state.notices;
		op = pmic_glink_state.notice_op;
		id = pmic_glink_state.notice_id;
		value = pmic_glink_state.notice_value;
		lck_mtx_unlock(&pmic_glink_lock);
		if (notified) {
			printf("battery: DSP notification %u (opcode %u, value %d, %u since boot), sampling now\n", id, op,
			    value, notices);
			return true;
		}
		if (chls_changed) {
			printf("battery: SMC CHLS charge limit updated, sampling now\n");
			return true;
		}
		if (policy_changed) {
			return true;
		}
		if (spmi_read_reg(&chgr_mod, CHGR_STATUS_1, &status)) {
			int was = chgr_was;

			chgr_was = status & CHGR_STATE_MASK;
			if (was >= 0 && chgr_was != was) {
				printf("battery: charger state %d -> %d, sampling now\n", was, chgr_was);
				return true;
			}
		}
		if (mach_absolute_time() >= due) {
			return false;
		}
	}
}
