#ifndef _ANNIBALE_MODEM_SSR_INC_
#define _ANNIBALE_MODEM_SSR_INC_

/*
 * MPSS handover and crash handling, in the order of Linux remoteproc (remoteproc_core.c: rproc_crash_handler_work,
 * rproc_trigger_recovery, rproc_stop with crashed=true) and of qcom_q6v5_pas.c for the SM8750 MPSS
 * (sm8750_mpss_resource: proxy power domains cx and mss, decrypt_shutdown, smem_host_id 1). Recovery is on, as
 * remoteproc's default, and bounded per boot.
 *
 * The proxy votes are those of annibale_modem_proxy.inc.
 *
 * Included by bsd/dev/annibale/annibale_modem.c; runs on the modem worker thread.
 */

#define MPSS_SSR_MAX_RESTARTS           3u      /* per boot */
#define MPSS_PAS_SHUTDOWN_TRIES         50u     /* qcom_pas_shutdown_poll_decrypt() */
#define MPSS_PAS_SHUTDOWN_RETRY_MS      100u    /* QCOM_PAS_DECRYPT_SHUTDOWN_DELAY_MS */
#define MPSS_STOP_ACK_MS                5000u   /* qcom_q6v5_request_stop() */
#define MPSS_STOP_ACK_STEP_MS           25u
#define MPSS_SSR_FORCE_NONE             0u
#define MPSS_SSR_FORCE_STOP_HALT        1u      /* stop + STOP_ACK + PAS_SHUTDOWN + Q6 halt only (no restart) */
#define MPSS_SSR_FORCE_RESTART          2u      /* full controlled SSR including modem_start() */
#define MPSS_SMEM_HWLOCK_OWNER          (SMEM_HOST_MPSS + 1u)   /* smem.c SMEM_HOST_ID_TO_HWSPINLOCK_ID() */
#define MPSS_QRTR_VERSION               1u
#define MPSS_QRTR_TYPE_BYE              3u
#define MPSS_QRTR_CONTROL_PORT          0xfffffffeu
#define MPSS_QRTR_OUR_NODE              1u
#define MPSS_QRTR_CONTROL_SIZE          20u     /* struct qrtr_ctrl_pkt: command and four words */

static uint32_t mpss_crash_count, mpss_restart_count;
static uint32_t mpss_ssr_force_mode;

/* Opt-in diagnostic trigger (requires ipa_q6_halt=1): 1 = stop+Q6 halt only, 2 = full SSR restart. */
static int
modem_ssr_request_force(uint32_t mode)
{
	if (!annibale_ipa_q6_halt_enabled()) {
		return EOPNOTSUPP;
	}
	if (mode != MPSS_SSR_FORCE_STOP_HALT && mode != MPSS_SSR_FORCE_RESTART) {
		return EINVAL;
	}
	if (!mpss_running || mpss_stopping) {
		return EAGAIN;
	}
	os_atomic_store(&mpss_ssr_force_mode, mode, seq_cst);
	os_atomic_store(&mpss_crashed, true, seq_cst);
	annibale_modem_kick();
	return 0;
}

#ifdef KERNEL
static int
annibale_modem_ssr_force_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1,
    __unused int arg2, struct sysctl_req *req)
{
	int val = 0, changed = 0;
	int err = sysctl_io_number(req, val, sizeof(val), &val, &changed);
	if (err != 0 || !changed) {
		return err;
	}
	if (val != (int)MPSS_SSR_FORCE_STOP_HALT && val != (int)MPSS_SSR_FORCE_RESTART) {
		return EINVAL;
	}
	return modem_ssr_request_force((uint32_t)val);
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, modem_ssr_force, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, annibale_modem_ssr_force_sysctl, "I",
    "Controlled MPSS SSR when ipa_q6_halt=1 (1=stop+Q6 halt only, 2=full restart)");
#endif

/* The worker stops RX before withdrawal. QMUX Sync can wake clients as soon as it is queued. */
static void
mpss_qrtr_stop(void)
{
	const uint32_t bye[8u + MPSS_QRTR_CONTROL_SIZE / 4u] = {
		MPSS_QRTR_VERSION, MPSS_QRTR_TYPE_BYE, QRTR_NODE_MPSS, MPSS_QRTR_CONTROL_PORT,
		0u, MPSS_QRTR_CONTROL_SIZE, MPSS_QRTR_OUR_NODE, MPSS_QRTR_CONTROL_PORT,
		MPSS_QRTR_TYPE_BYE,
	};

	annibale_ipa_modem_stop();
	annibale_qrtr_input(bye, sizeof(bye));
	annibale_qrtr_attach_node(QRTR_NODE_MPSS, NULL);
	annibale_bb_modem_reset();
}

/* What the kernel's QMI clients and the rmtfs server knew of the stopped MPSS; a restarted one opens and asks again. */
static void
modem_ssr_forget_clients(void)
{
	lck_mtx_lock(&modem_lock);
	if (modem_nas_trace_enabled()) {
		modem_nas_trace_ssr();
	}
	modem_wds_diag_cancel("mpss-ssr");
	modem_wds_diag_dms_mode(false);
	modem_uim_config_txn = 0;
	modem_pin_invalidate(true);
	modem_uim_status_txn = 0;
	modem_uim_events_reset();
	nas_serving_txn = 0;
	modem_voice_call_id = -1;
	modem_wms_forget_endpoint();
	for (unsigned i = 0; i < SLOT_COUNT; i++) {
		qmi_slots[i].queried = false;
	}
	loc_rev_done = loc_reg_sent = loc_reg_ok = loc_min_retried = loc_probe_started = loc_probe_stopped = false;
	dms_retry_count = 0;
	dms_retry_at_tick = 0;
	dms_pending_txn = 0;
	modem_loc_diag.dms_mode = UINT8_MAX;
	modem_wds_route_clear();
	for (unsigned i = 0; i < MODEM_WDS_PDP_COUNT; i++) {
		wds_pdp[i].pkt_handle = 0;
		wds_pdp[i].queried = wds_pdp[i].bound = wds_pdp[i].failed = false;
	}
	wds_pending_txn = 0;
	wds_pending_mux = 0;
	wds_refresh = WDS_REFRESH_NONE;
	if (modem_wds_manual_arg == 1 && modem_no_wds_arg != 1 && modem_bb_arg == 0) {
		for (unsigned i = 0; i < MODEM_WDS_PDP_COUNT; i++) {
			wds_pdp[i].wanted = false;
		}
		wds_refresh = WDS_REFRESH_UIM;
	}
	modem_status.state = MODEM_STATE_OFF;
	modem_status.sim_state = modem_status.reg_state = modem_status.signal_bars = modem_status.call_state = 0;
	modem_loc_diag.uim_card = modem_loc_diag.uim_err = UINT8_MAX;
	modem_status.mcc = modem_status.mnc = 0;
	modem_status.rsrp_dbm = -140;
	modem_status.ipv4_addr = modem_status.ipv4_gw = modem_status.ipv4_dns1 = modem_status.ipv4_dns2 = 0;
	strlcpy(modem_status.rat, "None", sizeof(modem_status.rat));
	modem_status.operator_name[0] = '\0';
	modem_sync_sysctls();
	rmtfs_diag_reset();
	lck_mtx_unlock(&modem_lock);
	bzero(rmtfs_callers, sizeof(rmtfs_callers));
}

/* qcom_pas_start(): the votes of a start that failed go back. */
static bool
modem_start(void)
{
	modem_bringup_sequence();
	if (!mpss_pas_fw_authed && mpss_proxy_held != 0 && os_atomic_load(&modem_pas_metadata, seq_cst) == MODEM_PAS_IDLE) {
		(void)annibale_aoss_send_msg("{class: image, res: load_state, name: modem, val: off}");
		(void)mpss_drop_proxy_votes();
		if (!mpss_pas_dtb_authed) {
			modem_dsm_unassign();
		}
	}
	return mpss_pas_fw_authed;
}

static void
modem_ssr_handle_crash(void)
{
	int64_t fw_rc = 0, dtb_rc = 0;
	uint64_t fw_res1 = 0, dtb_res1 = 0;
	unsigned fw_tries = 0;
	uint32_t lock_owner = 0, glink_rx, glink_tx;
	bool was_running = mpss_running, restart, load_state_off = false, votes_dropped = false;
	uint32_t force_mode = os_atomic_xchg(&mpss_ssr_force_mode, MPSS_SSR_FORCE_NONE, seq_cst);
	bool q6_halt = annibale_ipa_q6_halt_enabled();
	int q6_rc = 0;
	const char *outcome;

	os_atomic_store(&mpss_crashed, false, seq_cst);
	mpss_running = false;
	mpss_crash_count++;

	lck_mtx_lock(&mpss_glink_lock);
	glink_rx = mpss_glink.rx_count;
	glink_tx = mpss_glink.tx_count;
	mpss_glink.ipcrtr_open = false;
	mpss_glink.ready = false;
	lck_mtx_unlock(&mpss_glink_lock);
	if (force_mode != MPSS_SSR_FORCE_NONE) {
		printf("annibale-modem: forced SSR mode=%u step 1: qrtr/ipa stop\n", force_mode);
	}
	mpss_qrtr_stop();
	modem_ssr_forget_clients();
	modem_wds_route_remove();
	if (q6_halt) {
		if (force_mode != MPSS_SSR_FORCE_NONE) {
			printf("annibale-modem: forced SSR mode=%u step 2: Q6 pre-shutdown HOLB\n", force_mode);
		}
		annibale_ipa_q6_pre_shutdown();
	}
	if (force_mode != MPSS_SSR_FORCE_NONE && was_running) {
		uint32_t sv_before = 0, sv_now = 0, waited_ms = 0;
		bool stop_ack = false;

		(void)smp2p_mpss_read_slave(&sv_before, NULL);
		smp2p_mpss_set_stop();
		for (unsigned ms = 0; ms < MPSS_STOP_ACK_MS; ms += MPSS_STOP_ACK_STEP_MS) {
			if (smp2p_mpss_read_slave(&sv_now, NULL) &&
			    ((sv_now & ~sv_before) & (SMP2P_MPSS_STOP_ACK | SMP2P_MPSS_FATAL)) != 0) {
				stop_ack = true;
				break;
			}
			modem_sleep_ms(MPSS_STOP_ACK_STEP_MS);
			waited_ms += MPSS_STOP_ACK_STEP_MS;
		}
		printf("annibale-modem: forced SSR mode=%u step 3: SMP2P stop_ack=%d waited=%u ms (val=%#x->%#x)\n",
		    force_mode, stop_ack ? 1 : 0, waited_ms, sv_before, sv_now);
	}

	/* qcom_pas_stop(): a crashed MPSS gets no stop request (qcom_q6v5_request_stop() returns when it is not running);
	 * PAS_SHUTDOWN of the image is retried while TrustZone may still be decrypting it. */
	bool claimed = modem_pas_claim();
	bool terminal = claimed;
	while (terminal && mpss_pas_fw_authed) {
		fw_res1 = 0;
		fw_rc = annibale_tz_pas_shutdown(MPSS_FW_PAS_ID, &fw_res1, &terminal);
		mpss_pas_fw_authed = (!terminal || fw_rc != 0 || fw_res1 != 0);
		if (++fw_tries == MPSS_PAS_SHUTDOWN_TRIES || !terminal || !mpss_pas_fw_authed) {
			break;
		}
		modem_sleep_ms(MPSS_PAS_SHUTDOWN_RETRY_MS);
	}
	if (terminal && !mpss_pas_fw_authed && mpss_pas_dtb_authed) {
		dtb_rc = annibale_tz_pas_shutdown(MPSS_DTB_PAS_ID, &dtb_res1, &terminal);
		mpss_pas_dtb_authed = (!terminal || dtb_rc != 0 || dtb_res1 != 0);
	}
	/* The SCM transaction can end before both PAS resources have been released. */
	bool released = terminal && !mpss_pas_fw_authed && !mpss_pas_dtb_authed;
	if (released) {
		load_state_off = annibale_aoss_send_msg("{class: image, res: load_state, name: modem, val: off}");
		votes_dropped = mpss_drop_proxy_votes();
	}
	/* qcom_smem_bust_hwspin_lock_by_host(): the SMEM lock (TCSR mutex 3) is freed if the crashed MPSS held it. */
	if (released && tcsr_lock_base != 0) {
		lock_owner = *(volatile uint32_t *)tcsr_lock_base;
		if (lock_owner == MPSS_SMEM_HWLOCK_OWNER) {
			mmio_wr(tcsr_lock_base, 0u);
		}
	}
	if (released) {
		modem_dsm_unassign();
	}
	if (claimed) {
		modem_pas_finish(terminal);
	}

	/* rproc_crash_handler_work() recovers a processor that was running; a failed start is not retried. */
	restart = false;
	if (!terminal) {
		outcome = "left off: PAS transaction not settled";
	} else if (!was_running) {
		outcome = "left off: it had not reached READY";
	} else if (!released) {
		outcome = "left off: PAS_SHUTDOWN failed";
	} else if (mpss_stopping) {
		outcome = "left off: stop requested";
	} else if (q6_halt) {
		if (force_mode != MPSS_SSR_FORCE_NONE) {
			printf("annibale-modem: forced SSR mode=%u step 4: Q6 EE1 halt\n", force_mode);
		}
		q6_rc = annibale_ipa_q6_halt_all();
		if (q6_rc != 0) {
			outcome = "left off: IPA Q6 halt failed";
		} else if (!annibale_ipa_ssr_ap_stopped()) {
			outcome = "left off: IPA AP DMA active";
		} else if (force_mode == MPSS_SSR_FORCE_STOP_HALT) {
			outcome = "left off: stop-only diagnostic";
		} else if (mpss_restart_count >= MPSS_SSR_MAX_RESTARTS) {
			outcome = "left off: restart limit reached";
		} else {
			restart = true;
			mpss_restart_count++;
			outcome = "restarting";
		}
	} else if (!annibale_ipa_return_safe()) {
		/* Restarting MPSS while IPA 5.5 hardware is active requires halting Q6 EE GSI channels
		 * (stock ipam.ko ipa3_q6_post_shutdown_cleanup / ipa3_halt_q6_gsi_channels); otherwise a
		 * second modem_bringup_sequence() triggers a SoC HARD_RESET. */
		outcome = "left off: IPA active";
	} else if (mpss_restart_count >= MPSS_SSR_MAX_RESTARTS) {
		outcome = "left off: restart limit reached";
	} else {
		restart = true;
		mpss_restart_count++;
		outcome = "restarting";
	}
	mpss_offline = !restart;
	printf("annibale-modem: MPSS crash #%u handled: GLINK rx=%u tx=%u, PAS_SHUTDOWN modem=(%lld,%#llx) tries=%u "
	    "dtb=(%lld,%#llx), load_state off=%d, proxy votes dropped=%d, SMEM lock owner=%#x; %s (restart %u of %u)\n",
	    mpss_crash_count, glink_rx, glink_tx, fw_rc, fw_res1, fw_tries, dtb_rc, dtb_res1, load_state_off ? 1 : 0,
	    votes_dropped ? 1 : 0, lock_owner, outcome, mpss_restart_count, MPSS_SSR_MAX_RESTARTS);
	if (!restart) {
		return;
	}
	if (!modem_start()) {
		mpss_offline = true;
		printf("annibale-modem: MPSS restart %u did not start the image; left off\n", mpss_restart_count);
	}
}

/* Each worker tick: handover once MPSS is up, and the crash handler when err-fatal has risen. */
static void
modem_ssr_tick(uint32_t *smp2p_last_val)
{
	uint32_t val = 0;

	if (mpss_running && mpss_proxy_held != 0 && smp2p_mpss_read_slave(&val, NULL) &&
	    (val & (SMP2P_MPSS_HANDOVER | SMP2P_MPSS_FATAL)) == SMP2P_MPSS_HANDOVER) {
		uint32_t held = mpss_proxy_held;

		(void)mpss_drop_proxy_votes();
		if (held != mpss_proxy_held) {
			printf("annibale-modem: MPSS handover, proxy votes dropped: cx.lvl=%d mss.lvl=%d CE0=%d SH0=%d MC0=%d\n",
			    (held & ~mpss_proxy_held) & 1u, ((held & ~mpss_proxy_held) >> 1) & 1u,
			    ((held & ~mpss_proxy_held) >> 2) & 1u, ((held & ~mpss_proxy_held) >> 3) & 1u,
			    ((held & ~mpss_proxy_held) >> 4) & 1u);
		}
	}
	if (mpss_crashed) {
		modem_ssr_handle_crash();
		if (mpss_running && !mpss_crashed) {
			/* Bringup saw READY with FATAL clear between worker samples. */
			*smp2p_last_val &= ~SMP2P_MPSS_FATAL;
		}
	}
}

#endif /* _ANNIBALE_MODEM_SSR_INC_ */
