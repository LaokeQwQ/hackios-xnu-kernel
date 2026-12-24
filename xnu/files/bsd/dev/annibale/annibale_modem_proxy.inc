#ifndef _ANNIBALE_MODEM_PROXY_INC_
#define _ANNIBALE_MODEM_PROXY_INC_

/*
 * The votes the APPS side holds for MPSS from its start until it hands over, as the phone's Android holds them
 * (annibale.dts remoteproc-mss@04080000; MiCode qcom_q6v5_pas.c / qcom_q6v5.c):
 *   - cx-supply VDD_CX_LEVEL at cx-uV-uA 0x180 (TURBO) and mx-supply VDD_MODEM_LEVEL (mss.lvl) at mx-uV-uA 0x140
 *     (NOM_L1): enable_regulators() in adsp_start(), disable_regulators() in qcom_pas_handover();
 *   - interconnect rproc_ddr (MASTER_LLCC -> SLAVE_EBI1): qcom_q6v5_prepare(), dropped in q6v5_handover_interrupt();
 *     crypto_ddr (MASTER_CRYPTO -> SLAVE_EBI1) only around the PAS calls of adsp_load(), adsp_start(), adsp_stop().
 * Neither MX (VDD_MX_LEVEL) nor the config NoC (CN0) is among them. The bandwidth stands for those two paths in the
 * BCMs they cross (CE0, SH0, MC0) at the value this driver has always used; SH0 and MC0 are keepalive BCMs
 * (drivers/interconnect/qcom/sun.c). Requests go in as the MODEM client of annibale_rpmh.c.
 *
 * Included by bsd/dev/annibale/annibale_modem.c before annibale_modem_boot.inc.
 */

#define MPSS_PROXY_BOOT_KBPS            1600000u

static const struct mpss_proxy_vote {
	const char *name;
	bool        bcm, keepalive;
	uint32_t    level;
} mpss_proxy_votes[] = {
	{ "cx.lvl",  false, false, ANNIBALE_RPMPD_LEVEL_TURBO },
	{ "mss.lvl", false, false, ANNIBALE_RPMPD_LEVEL_NOM_L1 },
	{ "CE0",     true,  false, 0 },
	{ "SH0",     true,  true,  0 },
	{ "MC0",     true,  true,  0 },
};
#define MPSS_PROXY_VOTES                (sizeof(mpss_proxy_votes) / sizeof(mpss_proxy_votes[0]))

static uint32_t mpss_proxy_held;        /* bit i: mpss_proxy_votes[i] is in */

static bool
mpss_proxy_request(unsigned i, bool on)
{
	const struct mpss_proxy_vote *v = &mpss_proxy_votes[i];
	uint32_t vote;

	if (!v->bcm) {
		return annibale_rpmh_arc_request(ANNIBALE_RPMH_CLIENT_MODEM, v->name, on ? v->level : 0u);
	}
	vote = on ? annibale_rpmh_bcm_kbps(v->name, MPSS_PROXY_BOOT_KBPS, 0) : 0u;
	return (!on || vote != 0) && annibale_rpmh_bcm_request(ANNIBALE_RPMH_CLIENT_MODEM, v->name, vote, vote, v->keepalive);
}

/* qcom_q6v5_prepare() and adsp_start(): the votes go in before the image is loaded. Returns those that did. */
static uint32_t
mpss_take_proxy_votes(void)
{
	annibale_busy(ANNIBALE_BUSY_MODEM, true);       /* (the chip's sleep would take them away) */
	for (unsigned i = 0; i < MPSS_PROXY_VOTES; i++) {
		if (mpss_proxy_request(i, true)) {
			mpss_proxy_held |= 1u << i;
		}
	}
	return mpss_proxy_held;
}

/* qcom_pas_handover(): MPSS now holds its own votes. True when none of ours is left. */
static bool
mpss_drop_proxy_votes(void)
{
	for (unsigned i = 0; i < MPSS_PROXY_VOTES; i++) {
		if ((mpss_proxy_held & (1u << i)) != 0 && mpss_proxy_request(i, false)) {
			mpss_proxy_held &= ~(1u << i);
		}
	}
	if (mpss_proxy_held == 0) {
		annibale_busy(ANNIBALE_BUSY_MODEM, false);
	}
	return mpss_proxy_held == 0;
}

#endif /* _ANNIBALE_MODEM_PROXY_INC_ */
