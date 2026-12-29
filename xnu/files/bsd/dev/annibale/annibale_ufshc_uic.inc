/* UIC commands for link diagnostics and returning the controller to UEFI. */

static bool
hc_uic_list_ready(bool hand_back)
{
	return (hand_back ? hc_list_is_ours() : hc_owns_list()) &&
	       hc_read(UFSHC_UTRLDBR) == 0 && hc_read(UFSHC_UTMRLDBR) == 0 &&
	       !(hc_read(UFSHC_IS) & IS_FATAL);
}

static int
hc_uic_command(uint32_t opcode, uint32_t *result, uint32_t *value, bool hand_back)
{
	uint32_t completion = UFSHC_IS_UCCS, status;

	if (opcode == UIC_HIBERN8_ENTER) {
		completion = UFSHC_IS_UHES;
	} else if (opcode == UIC_HIBERN8_EXIT) {
		completion = UFSHC_IS_UHXS;
	}
	uint32_t ack = completion | UFSHC_IS_UCCS;
	if (!hc_uic_list_ready(hand_back)) {
		return EBUSY;
	}
	hc_link_held = true;
	ufshc_intr_set_ah8_watch(false);
	uint64_t started = mach_absolute_time();
	uint32_t timeout = hand_back ? H8_HAND_BACK_US : UIC_TIMEOUT_US;
	while (!(hc_read(UFSHC_HCS) & HCS_UCRDY)) {
		if (hc_us_since(started) >= timeout) {
			return ETIMEDOUT;
		}
		if (hand_back) {
			__builtin_arm_yield();
		} else {
			IOSleep(1);
		}
	}
	if (!hc_uic_list_ready(hand_back)) {
		return EBUSY;
	}
	hc_write(UFSHC_IS, ack);
	if (hc_read(UFSHC_IS) & ack) {
		return EIO;
	}
	hc_write(UFSHC_UICCMDARG1, opcode == UIC_DME_GET ? MPHY_TX_FSM_STATE << 16 : 0); /* TX lane 0 */
	hc_write(UFSHC_UICCMDARG2, 0);
	hc_write(UFSHC_UICCMDARG3, 0);
	hc_write(UFSHC_UICCMD, opcode);
	started = mach_absolute_time();
	while (!((status = hc_read(UFSHC_IS)) & completion)) {
		if (status & IS_FATAL) {
			return EIO;
		}
		if (hc_us_since(started) >= timeout) {
			return ETIMEDOUT;
		}
		if (hand_back) {
			__builtin_arm_yield();
		} else {
			IOSleep(1);
		}
	}
	*result = (status & UFSHC_IS_UCCS) ? hc_read(UFSHC_UICCMDARG2) & 0xffu : 0;
	*value = opcode == UIC_DME_GET ? hc_read(UFSHC_UICCMDARG3) : HCS_UPMCRS(hc_read(UFSHC_HCS));
	hc_write(UFSHC_IS, ack);
	return (status & IS_FATAL) || (hc_read(UFSHC_IS) & ack) || *result != 0 ||
	    (opcode != UIC_DME_GET && *value != UIC_PWR_LOCAL) ? EIO : 0;
}

/* Called with submissions stopped and both doorbells empty. No sleeping at loader return. */
static bool
hc_end_auto_hibern8(void)
{
	uint32_t result = UINT32_MAX, state = UINT32_MAX;

	if (!hc_uic_list_ready(true)) {
		return false;
	}
	ufshc_intr_set_ah8_watch(false);
	hc_write(UFSHC_AHIT, 0);
	if (hc_read(UFSHC_AHIT) != 0 || hc_uic_command(UIC_DME_GET, &result, &state, true) != 0) {
		return false;
	}
	if (state == MPHY_TX_FSM_HIBERN8 &&
	    (hc_uic_command(UIC_HIBERN8_EXIT, &result, &state, true) != 0 ||
	    hc_uic_command(UIC_DME_GET, &result, &state, true) != 0)) {
		return false;
	}
	if (state != MPHY_TX_FSM_ACTIVE || !hc_uic_list_ready(true)) {
		return false;
	}
	hc_auto_h8_active = hc_link_held = false;
	return true;
}

/* Best-effort link telemetry: no clock vote or explicit Hibern8 transition. */
#define UNIPRO_PA_ACTIVETXDATALANES 0x1560u
#define UNIPRO_PA_ACTIVERXDATALANES 0x1580u
#define UNIPRO_PA_TXGEAR            0x1568u
#define UNIPRO_PA_RXGEAR            0x1583u
#define UNIPRO_PA_HSSERIES          0x156Au
#define UNIPRO_PA_PWRMODE           0x1571u
/* Bound the entire sample, not each attribute: normal I/O also needs hc_lock. */
#define UIC_SAMPLE_US               5000u

#ifdef SYSCTL_PROC
static int
hc_uic_dme_get_attr(uint16_t attr, uint64_t started, uint32_t *value_out)
{
	uint32_t status, result;

	if (hc_us_since(started) >= UIC_SAMPLE_US || !hc_uic_list_ready(false) ||
	    !(hc_read(UFSHC_HCS) & HCS_UCRDY) ||
	    (hc_auto_h8_active && hc_read(UFSHC_QCOM_HW_H8_ENTER) -
	    hc_read(UFSHC_QCOM_HW_H8_EXIT) != ufs_h8_awake)) {
		return EBUSY;
	}
	hc_write(UFSHC_IS, UFSHC_IS_UCCS);
	if (hc_read(UFSHC_IS) & UFSHC_IS_UCCS) {
		return EIO;
	}
	hc_write(UFSHC_UICCMDARG1, (uint32_t)attr << 16);
	hc_write(UFSHC_UICCMDARG2, 0);
	hc_write(UFSHC_UICCMDARG3, 0);
	hc_write(UFSHC_UICCMD, UIC_DME_GET);
	while (!((status = hc_read(UFSHC_IS)) & UFSHC_IS_UCCS)) {
		if (status & IS_FATAL) {
			return EIO;
		}
		if (hc_us_since(started) >= UIC_SAMPLE_US) {
			return ETIMEDOUT;
		}
		__builtin_arm_yield();
	}
	result = hc_read(UFSHC_UICCMDARG2) & 0xffu;
	*value_out = hc_read(UFSHC_UICCMDARG3);
	hc_write(UFSHC_IS, UFSHC_IS_UCCS);
	return (status & IS_FATAL) || (hc_read(UFSHC_IS) & UFSHC_IS_UCCS) || result ? EIO : 0;
}

static int
sysctl_annibale_ufs_link SYSCTL_HANDLER_ARGS
{
	static const uint16_t attrs[] = {
		UNIPRO_PA_ACTIVETXDATALANES, UNIPRO_PA_ACTIVERXDATALANES,
		UNIPRO_PA_TXGEAR, UNIPRO_PA_RXGEAR, UNIPRO_PA_HSSERIES, UNIPRO_PA_PWRMODE,
	};
	uint32_t values[sizeof(attrs) / sizeof(attrs[0])] = { 0 };
	char buf[224];
	const char *state = "busy";
	int n;

	(void)oidp;
	(void)arg1;
	(void)arg2;
	lck_mtx_lock(&hc_lock);
	if (os_atomic_load(&ufs_gated, acquire)) {
		state = "gated";
	} else if (!hc_usable || !hc_in || hc_closed || hc_dead || *hc_loader.take_back != 0) {
		state = "unavailable";
	} else if (!hc_link_held && os_atomic_load(&hc_in_flight, relaxed) == 0) {
		uint64_t started = mach_absolute_time();

		/* The ISR must leave UCCS to this poller. Do not consume the five
		 * clear-on-read UIC error registers in a read-only sysctl. */
		hc_link_held = true;
		state = NULL;
		for (unsigned i = 0; i < sizeof(attrs) / sizeof(attrs[0]); i++) {
			if (hc_uic_dme_get_attr(attrs[i], started, &values[i]) != 0) {
				state = "busy";
				break;
			}
		}
		hc_link_held = false;
	}
	lck_mtx_unlock(&hc_lock);
	if (state != NULL) {
		n = snprintf(buf, sizeof(buf), "state=%s", state);
	} else {
		n = snprintf(buf, sizeof(buf),
		    "tx_lanes=%u rx_lanes=%u tx_gear=%u rx_gear=%u series=%u pwrmode=%#x uec=unavailable",
		    values[0], values[1], values[2], values[3], values[4], values[5]);
	}
	if (n < 0) {
		return EIO;
	}
	return SYSCTL_OUT(req, buf, MIN((size_t)n + 1, sizeof(buf)));
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, ufs_link,
    CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    0, 0, sysctl_annibale_ufs_link, "A",
    "SM8750 UFS 4.0 UniPro DME_GET link health telemetry (read-only)");
#endif
