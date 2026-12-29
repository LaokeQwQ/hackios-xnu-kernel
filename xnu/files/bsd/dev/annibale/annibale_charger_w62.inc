/*
 * Wave-62 + Wave-74 charging parity runtime glue & sysctls for K90 (annibale).
 * Included by annibale_battery.c after pmic_glink_state / pmic_glink_lock.
 */
extern bool annibale_panel_is_off(void);
extern void annibale_gpu_busy_total(uint64_t *microseconds);
extern bool annibale_gpu_temperature(int32_t *tenths);

static int w62_chg_bypass = ANN_CHG_BYPASS_MODE_AUTO_GAME;
static int w62_chg_bypass_floor = ANN_CHG_BYPASS_FLOOR_DEFAULT;
static int w62_chg_limit_soc = ANN_CHG_LIMIT_SOC_MAX;
static struct ann_chg_policy_w62 w62_policy;
static uint32_t w62_last_gpu_pct;
static int32_t w62_last_soc_temp_dc = -2730;
static uint64_t w62_prev_gpu_us;
static uint64_t w62_prev_sample_ns;
static bool w62_gpu_primed;

bool annibale_battery_bypass_active(void);

bool
annibale_battery_bypass_active(void)
{
	lck_mtx_lock(&pmic_glink_lock);
	bool active = pmic_glink_state.bypass_confirmed;
	lck_mtx_unlock(&pmic_glink_lock);
	return active;
}

static uint32_t
w62_sample_gpu_busy_pct(void)
{
	uint64_t now_ns = 0, gpu_us = 0;
	uint32_t pct = 0;

	absolutetime_to_nanoseconds(mach_absolute_time(), &now_ns);
	annibale_gpu_busy_total(&gpu_us);
	if (w62_gpu_primed && now_ns > w62_prev_sample_ns && gpu_us >= w62_prev_gpu_us) {
		uint64_t dt_us = (now_ns - w62_prev_sample_ns) / 1000ULL;
		uint64_t d_gpu = gpu_us - w62_prev_gpu_us;
		if (dt_us > 0ULL) {
			uint64_t raw = (d_gpu * 100ULL) / dt_us;
			pct = raw > 100ULL ? 100u : (uint32_t)raw;
		}
	}
	w62_prev_sample_ns = now_ns;
	w62_prev_gpu_us = gpu_us;
	w62_gpu_primed = true;
	return pct;
}

static void
w62_wake_battery_thread(void)
{
	lck_mtx_lock(&pmic_glink_lock);
	pmic_glink_state.policy_changed = true;
	thread_wakeup((event_t)&pmic_glink_state.notified);
	lck_mtx_unlock(&pmic_glink_lock);
}

static int
w62_chg_bypass_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2,
    struct sysctl_req *req)
{
	int val = os_atomic_load(&w62_chg_bypass, relaxed), changed = 0;
	int err = sysctl_io_number(req, val, sizeof(val), &val, &changed);

	if (err == 0 && changed) {
		if (val < (int)ANN_CHG_BYPASS_MODE_OFF || val > (int)ANN_CHG_BYPASS_MODE_AUTO_GAME) {
			return EINVAL;
		}
		os_atomic_store(&w62_chg_bypass, val, relaxed);
		w62_wake_battery_thread();
	}
	return err;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, chg_bypass, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, w62_chg_bypass_sysctl, "I", "Bypass charging mode: 0=off, 1=manual, 2=auto_game");

static int
w62_chg_bypass_floor_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2,
    struct sysctl_req *req)
{
	int val = os_atomic_load(&w62_chg_bypass_floor, relaxed), changed = 0;
	int err = sysctl_io_number(req, val, sizeof(val), &val, &changed);

	if (err == 0 && changed) {
		if (val < (int)ANN_CHG_BYPASS_FLOOR_MIN || val > (int)ANN_CHG_BYPASS_FLOOR_MAX) {
			return EINVAL;
		}
		os_atomic_store(&w62_chg_bypass_floor, val, relaxed);
		w62_wake_battery_thread();
	}
	return err;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, chg_bypass_floor, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, w62_chg_bypass_floor_sysctl, "I", "Bypass charging minimum SOC floor (15..95%)");

static int
w62_chg_limit_soc_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2,
    struct sysctl_req *req)
{
	int val = os_atomic_load(&w62_chg_limit_soc, relaxed), changed = 0;
	int err = sysctl_io_number(req, val, sizeof(val), &val, &changed);

	if (err == 0 && changed) {
		if (val != 0 && (val < (int)ANN_CHG_LIMIT_SOC_MIN || val > (int)ANN_CHG_LIMIT_SOC_MAX)) {
			return EINVAL;
		}
		os_atomic_store(&w62_chg_limit_soc, val, relaxed);
		w62_wake_battery_thread();
	}
	return err;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, chg_limit_soc, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, w62_chg_limit_soc_sysctl, "I", "Health charge SOC limit: 0/100=disabled, 50..99=limit with 5% hysteresis");

static int
w62_chg_ctrl_stats_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2,
    struct sysctl_req *req)
{
	char buf[256];
	struct ann_chg_policy_w62 snap;
	uint32_t gpu_pct;
	int32_t soc_dc;

	lck_mtx_lock(&pmic_glink_lock);
	snap = w62_policy;
	unsigned confirmed = pmic_glink_state.bypass_confirmed ? 1u : 0u;
	gpu_pct = w62_last_gpu_pct;
	soc_dc = w62_last_soc_temp_dc;
	lck_mtx_unlock(&pmic_glink_lock);

	size_t n = scnprintf(buf, sizeof(buf),
	    "bypass=%d active=%u requested=%u rsn=%s floor=%d limit=%u hold=%u heavy=%u light=%u ent=%u ext=%u gpu=%u%% soc_dc=%d\n",
	    os_atomic_load(&w62_chg_bypass, relaxed), confirmed, snap.bypass_active,
	    ann_chg_bypass_reason_name(snap.bypass_reason),
	    os_atomic_load(&w62_chg_bypass_floor, relaxed),
	    snap.limit_en_want ? snap.limit_target_soc : 100u, snap.limit_hold_active,
	    snap.heavy_streak, snap.light_streak, snap.bypass_entries, snap.bypass_exits,
	    gpu_pct, soc_dc);
	return SYSCTL_OUT(req, buf, n + 1);
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, chg_ctrl_stats, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, w62_chg_ctrl_stats_sysctl, "A", "Wave-62/74 bypass and health charge limit statistics");

/* Stop requests can only make the existing policy stricter. Never change
 * ICL, charge voltage, isolation or any existing thermal/fault hold. */
static bool
w62_evaluate_step(int32_t batt_temp_hundredths, int percent, bool prev_ext,
    const struct charger_contract *contract, struct charge_limits *limits)
{
	int32_t soc_temp_dc = -2730;
	if (!annibale_gpu_temperature(&soc_temp_dc)) {
		soc_temp_dc = -2730;
	}
	uint32_t gpu_pct = w62_sample_gpu_busy_pct();
	uint32_t ma = contract->confirmed ? contract->current_ma : 0u;
	uint32_t mv = contract->confirmed ? contract->voltage_mv : 0u;
	if (ma > limits->icl_ma) {
		ma = limits->icl_ma;
	}

	struct ann_chg_inputs_w62 in = {
		.bypass_mode = (uint32_t)os_atomic_load(&w62_chg_bypass, relaxed),
		.bypass_floor = (uint32_t)os_atomic_load(&w62_chg_bypass_floor, relaxed),
		.limit_soc = (uint32_t)os_atomic_load(&w62_chg_limit_soc, relaxed),
		.usb_online = prev_ext,
		.usb_max_mw = ((int64_t)mv * ma) / 1000LL,
		.usb_vbus_mv = (int32_t)mv,
		.usb_icl_ma = (int32_t)ma,
		.soc_pct = percent,
		.panel_dark = annibale_panel_is_off(),
		.raw_batt_dc = batt_temp_hundredths / 10,
		.soc_temp_dc = soc_temp_dc,
		.gpu_busy_pct = gpu_pct,
	};

	lck_mtx_lock(&pmic_glink_lock);
	ann_chg_policy_step_w62(&w62_policy, &in);
	bool requested = w62_policy.bypass_active != 0u;
	bool health_hold = w62_policy.limit_hold_active != 0u;
	bool bypass_only = requested && !health_hold && limits->enable && !limits->input_suspend;
	if (requested || health_hold) {
		limits->enable = false;
	}
	w62_last_gpu_pct = gpu_pct;
	w62_last_soc_temp_dc = soc_temp_dc;
	lck_mtx_unlock(&pmic_glink_lock);
	return bypass_only;
}
