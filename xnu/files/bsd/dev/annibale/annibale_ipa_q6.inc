#ifndef _ANNIBALE_IPA_Q6_INC_
#define _ANNIBALE_IPA_Q6_INC_

/*
 * IPA 5.5 Q6 execution environment (EE 1) shutdown helpers for MPSS SSR recovery.
 *
 * Register layouts, channel table, and retry timing match K90 vendor ipam.ko / gsim.ko
 * (IPA_HW_v5_5 / GSI_VER_5_5):
 *   - ipa3_q6_avoid_holb (ipam.ko 0x5d00): on IPA >= 4.0, skip IPA_ENDP_INIT_CTRL_n and
 *     write IPA_ENDP_INIT_HOL_BLOCK_EN_n = 1 twice on each Q6 CONS endpoint (18..22).
 *   - ipa3_halt_q6_gsi_channels (ipam.ko 0x60f8) + gsi_halt_channel_ee (gsim.ko 0xff24):
 *     unconditionally issue GSI_GEN_EE_CMD_HALT_CHANNEL via AP EE 0 GSI_EE_GENERIC_CMD
 *     (0x25018) to all 9 Q6 EE 1 channels (0..8), judging completion solely from AP EE 0
 *     GSI_EE_0_CNTXT_SCRATCH_0 bits 7..5 (1 = SUCCESS, 2 = CHANNEL_NOT_RUNNING,
 *     6 = AGAIN -> retry up to 10x with 5 ms sleep; 313 jiffies ~= 1252 ms wait).
 *   - Q6 EE 1 MMIO (0x26000 + 0x80*k) is never read in the halt control path.
 *
 * Included by annibale_ipa_data.inc (or directly by host tests with IPA_Q6_HOST_TEST).
 */

#define IPA_Q6_EE                       1u
#define IPA_Q6_CMD_HALT_CHANNEL         1u
#define IPA_Q6_SCRATCH_SHIFT            5u
#define IPA_Q6_SCRATCH_MASK             (0x7u << IPA_Q6_SCRATCH_SHIFT)
#define IPA_Q6_STATUS_SUCCESS           1u
#define IPA_Q6_STATUS_NOT_RUNNING       2u
#define IPA_Q6_STATUS_AGAIN             6u
#define IPA_Q6_HALT_POLL_MS             1252u   /* gsim.ko 0x10020: 313 jiffies at HZ=250 */
#define IPA_Q6_HALT_RETRIES             10u     /* ipam.ko 0x60f8: initial + 10 retries */
#define IPA_Q6_HALT_RETRY_MS            5u      /* IPA_GSI_CHANNEL_HALT_MIN_SLEEP */
#define IPA_Q6_GP_INT1_REREAD_MS        2u      /* gsi.c:5033-5046 GP_INT1 scratch reread */
#define IPA_Q6_CHANNEL_COUNT            9u
#define IPA_Q6_CONS_EP_COUNT            5u

static const uint8_t ipa_q6_gsi_channels[IPA_Q6_CHANNEL_COUNT] = {
	0u, 1u, 2u, 3u, 4u, 5u, 6u, 7u, 8u,
};

/* Q6 CONS endpoints from K90 ipam.ko ipa3_ep_mapping[22] (ch 3..7 -> ep 18..22). */
static const uint8_t ipa_q6_cons_endpoints[IPA_Q6_CONS_EP_COUNT] = {
	18u, 19u, 20u, 21u, 22u,
};

static uint32_t ipa_q6_halt_arg;

#ifndef IPA_Q6_HOST_TEST
static void
ipa_q6_sleep_ms(uint32_t ms)
{
	delay_for_interval(ms, NSEC_PER_MSEC);
}
#endif

static inline uint32_t
ipa_q6_make_halt_cmd(uint8_t ch)
{
	/* gsireg_construct_gsi_ee_generic_cmd_v3_0 (gsim.ko 0x18f34):
	 * opcode[4:0] = 1, ch[12:5], ee[16:13] = 1, params[31:24] = 0. */
	return IPA_Q6_CMD_HALT_CHANNEL | (((uint32_t)ch & 0xffu) << 5) | (IPA_Q6_EE << 13);
}

bool annibale_ipa_q6_halt_enabled(void);
bool annibale_ipa_ssr_ap_stopped(void);
void annibale_ipa_q6_pre_shutdown(void);
int annibale_ipa_q6_halt_all(void);

bool
annibale_ipa_q6_halt_enabled(void)
{
	return __atomic_load_n(&ipa_q6_halt_arg, __ATOMIC_ACQUIRE) != 0u;
}

/* AP-side SSR gate when Q6 EE 1 channels have been halted; ipa_power_started stays true for loader return. */
bool
annibale_ipa_ssr_ap_stopped(void)
{
	lck_mtx_lock(&ipa_bringup_lock);
	bool stopped = !__atomic_load_n(&ipa_gsi_dma_active, __ATOMIC_ACQUIRE) &&
	               ipa_bringup_state.stage != IPA_BRINGUP_FAILED;
	lck_mtx_unlock(&ipa_bringup_lock);
	return stopped;
}

static void
ipa_q6_write_holb_locked(void)
{
	if (ipa_reg_vbase == 0) {
		return;
	}
	for (unsigned i = 0; i < IPA_Q6_CONS_EP_COUNT; i++) {
		uint32_t reg = IPA_EP_HOL_BLOCK_EN(ipa_q6_cons_endpoints[i]);
		ipa_device_ep_ops.wr(reg, 1u);
		ipa_device_ep_ops.wr(reg, 1u);
	}
	(void)ipa_device_ep_ops.rd(IPA_EP_HOL_BLOCK_EN(ipa_q6_cons_endpoints[IPA_Q6_CONS_EP_COUNT - 1u]));
}

/* Pre-shutdown HOLB mitigation before PAS_SHUTDOWN(4). Caller does not hold ipa_bringup_lock. */
void
annibale_ipa_q6_pre_shutdown(void)
{
	if (!annibale_ipa_q6_halt_enabled()) {
		return;
	}
	lck_mtx_lock(&ipa_bringup_lock);
	if (!__atomic_load_n(&ipa_power_started, __ATOMIC_ACQUIRE) || ipa_reg_vbase == 0) {
		lck_mtx_unlock(&ipa_bringup_lock);
		return;
	}
	ipa_q6_write_holb_locked();
	lck_mtx_unlock(&ipa_bringup_lock);
	printf("annibale-ipa: Q6 pre-shutdown HOLB enabled on 5 CONS endpoints (18..22)\n");
}

/*
 * Issue GSI_GEN_EE_CMD_HALT_CHANNEL to one Q6 EE 1 channel via AP EE 0 registers.
 * Runs under ipa_bringup_lock with AP GSI IRQ masked to IEOB-only (no GLOB_EE ISR race).
 */
static int
ipa_q6_halt_one(uint8_t ch, uint32_t *status_out, unsigned *attempts_out, uint32_t *stts_out)
{
	uint32_t orig_en = ipa_gsi_rd(GSI_REG_CNTXT_GLOB_IRQ_EN);
	ipa_gsi_wr(GSI_REG_CNTXT_GLOB_IRQ_EN, orig_en | GSI_GLOB_IRQ_GP_INT1);

	int rc = -ETIMEDOUT;
	uint32_t status = 0;
	uint32_t last_stts = 0;
	unsigned attempts = 0;

	for (unsigned attempt = 0; attempt <= IPA_Q6_HALT_RETRIES; attempt++) {
		attempts = attempt + 1u;
		ipa_gsi_wr(GSI_REG_CNTXT_GLOB_IRQ_CLR, GSI_GLOB_IRQ_GP_INT1);
		uint32_t sc = ipa_gsi_rd(GSI_REG_CNTXT_SCRATCH_0);
		ipa_gsi_wr(GSI_REG_CNTXT_SCRATCH_0, sc & ~IPA_Q6_SCRATCH_MASK);
		(void)ipa_gsi_rd(GSI_REG_CNTXT_SCRATCH_0);

		ipa_gsi_wr(GSI_REG_EE_GENERIC_CMD, ipa_q6_make_halt_cmd(ch));

		status = 0;
		last_stts = 0;
		bool gp_seen = false;
		for (unsigned ms = 0; ms < IPA_Q6_HALT_POLL_MS; ms++) {
			last_stts = ipa_gsi_rd(GSI_REG_CNTXT_GLOB_IRQ_STTS);
			status = (ipa_gsi_rd(GSI_REG_CNTXT_SCRATCH_0) >> IPA_Q6_SCRATCH_SHIFT) & 0x7u;
			if (status != 0u) {
				break;
			}
			if ((last_stts & GSI_GLOB_IRQ_GP_INT1) != 0u) {
				gp_seen = true;
				ipa_gsi_wr(GSI_REG_CNTXT_GLOB_IRQ_CLR, GSI_GLOB_IRQ_GP_INT1);
				ipa_q6_sleep_ms(IPA_Q6_GP_INT1_REREAD_MS);
				status = (ipa_gsi_rd(GSI_REG_CNTXT_SCRATCH_0) >> IPA_Q6_SCRATCH_SHIFT) & 0x7u;
				if (status != 0u) {
					break;
				}
				continue;
			}
			ipa_q6_sleep_ms(1u);
		}
		ipa_gsi_wr(GSI_REG_CNTXT_GLOB_IRQ_CLR, GSI_GLOB_IRQ_GP_INT1);

		if (status == IPA_Q6_STATUS_SUCCESS || status == IPA_Q6_STATUS_NOT_RUNNING) {
			rc = 0;
			break;
		}
		if (status == IPA_Q6_STATUS_AGAIN) {
			if (attempt < IPA_Q6_HALT_RETRIES) {
				ipa_q6_sleep_ms(IPA_Q6_HALT_RETRY_MS);
				continue;
			}
			rc = -EAGAIN;
			break;
		}
		rc = (status == 0u) ? (gp_seen ? -EIO : -ETIMEDOUT) : -EIO;
		break;
	}

	ipa_gsi_wr(GSI_REG_CNTXT_GLOB_IRQ_EN, orig_en & ~GSI_GLOB_IRQ_GP_INT1);
	if (status_out != NULL) {
		*status_out = status;
	}
	if (attempts_out != NULL) {
		*attempts_out = attempts;
	}
	if (stts_out != NULL) {
		*stts_out = last_stts;
	}
	return rc;
}

/*
 * Post-shutdown halt of all 9 Q6 EE 1 GSI channels after PAS_SHUTDOWN(4).
 * Returns 0 on success (or if IPA never powered on), negative errno on any failure.
 */
int
annibale_ipa_q6_halt_all(void)
{
	if (!annibale_ipa_q6_halt_enabled()) {
		return -EOPNOTSUPP;
	}
	lck_mtx_lock(&ipa_bringup_lock);
	if (!__atomic_load_n(&ipa_power_started, __ATOMIC_ACQUIRE)) {
		lck_mtx_unlock(&ipa_bringup_lock);
		return 0;
	}
	if (ipa_gsi_vbase == 0) {
		lck_mtx_unlock(&ipa_bringup_lock);
		printf("annibale-ipa: Q6 halt failed: GSI MMIO not mapped while IPA power started\n");
		return -ENODEV;
	}
	/* Stock ipam.ko ipa3_q6_post_shutdown_cleanup (0x5eb8) re-runs ipa3_q6_avoid_holb before halting. */
	ipa_q6_write_holb_locked();

	uint8_t statuses[IPA_Q6_CHANNEL_COUNT] = { 0 };
	unsigned total_retries = 0;
	for (unsigned i = 0; i < IPA_Q6_CHANNEL_COUNT; i++) {
		uint8_t ch = ipa_q6_gsi_channels[i];
		uint32_t st = 0, stts = 0;
		unsigned attempts = 0;
		int rc = ipa_q6_halt_one(ch, &st, &attempts, &stts);
		if (attempts > 1u) {
			total_retries += attempts - 1u;
		}
		if (rc != 0) {
			lck_mtx_unlock(&ipa_bringup_lock);
			printf("annibale-ipa: Q6 halt failed ch=%u status=%u attempts=%u glob_stts=%#x rc=%d\n",
			    ch, st, attempts, stts, rc);
			return rc;
		}
		statuses[i] = (uint8_t)st;
	}
	lck_mtx_unlock(&ipa_bringup_lock);
	printf("annibale-ipa: Q6 halt ok (9 ch): [%u,%u,%u,%u,%u,%u,%u,%u,%u] retries=%u\n",
	    statuses[0], statuses[1], statuses[2], statuses[3], statuses[4],
	    statuses[5], statuses[6], statuses[7], statuses[8], total_retries);
	return 0;
}

#endif /* _ANNIBALE_IPA_Q6_INC_ */
