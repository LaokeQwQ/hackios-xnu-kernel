/*
 * The modem's worker thread (included by annibale_modem.c): it starts the modem and its clients, then serves the
 * queue, the services and the crash handler until the kernel stops.
 */

/* The baseband's clients have something for the modem. */
void
annibale_modem_kick(void)
{
	__atomic_add_fetch(&modem_rung, 1, __ATOMIC_RELEASE);
	thread_wakeup((event_t)(uintptr_t)&modem_rung);
}

/*
 * Until the worker has something to do again; answers how many ticks that was. The modem rings when it has
 * written to its queue or changed its state, the data path when its ring has something. Without that the worker
 * looks every tick.
 */
static unsigned
modem_worker_rest(bool is_open, uint32_t rung)
{
	static uint64_t rest_ns;                /* less than a tick, from the waits before */
	uint64_t began = mach_absolute_time(), slept;

	/* A stopped MPSS cannot reopen GLINK to drain the bridge's pending closes. */
	if (!mpss_offline && annibale_bb_pending()) {
		modem_sleep_ms(2);
		return 1;
	}
	if (!modem_rings || !is_open || annibale_ipa_modem_polls()) {
		modem_sleep_ms(is_open ? MODEM_TICK_MS : 200);
		return 1;
	}
	annibale_ipcc_wait(&modem_rung, rung, annibale_rest_deadline(4 * MODEM_TICK_MS, 20 * MODEM_TICK_MS));
	absolutetime_to_nanoseconds(mach_absolute_time() - began, &slept);
	slept += rest_ns;
	rest_ns = slept % (MODEM_TICK_MS * NSEC_PER_MSEC);
	return (unsigned)(slept / (MODEM_TICK_MS * NSEC_PER_MSEC));
}

static void
modem_worker_thread(__unused void *arg, __unused wait_result_t wres)
{
	for (unsigned w = 0; w < 75 && rootvnode == NULLVP; w++) {
		modem_sleep_ms(200);
	}

	smem_base = (volatile uint32_t *)ml_io_map_unmappable(SM8750_SMEM_PHYS, SM8750_SMEM_SIZE, VM_WIMG_WCOMB);
	ipcc_base = ml_io_map(SM8750_IPCC_MPROC_PHYS, SM8750_IPCC_MPROC_SIZE);
	tcsr_lock_base = ml_io_map(SM8750_TCSR_SPINLOCK_PHYS, 0x1000);

	modem_open_qmi_clients();
	modem_start_local_services();
	annibale_tftp_start(0u);
	(void)modem_start();
	bool smp2p_seen = false;
	uint32_t smp2p_last_val = 0, smp2p_last_flags = 0;
	modem_rings = ipcc_base != 0 && annibale_ipcc_listen(IPCC_CLIENT_MPSS, IPCC_SIG_GLINK, &modem_rung) &&
	    annibale_ipcc_listen(IPCC_CLIENT_MPSS, IPCC_SIG_SMP2P, &modem_rung);
	/* A tick is 25 ms once the link is up. `before` is the last pass's: a pass that a doorbell brings has the same. */
	for (unsigned tick = 0, before = ~0u, passed = 1; !mpss_stopping; before = tick, tick += passed) {
		bool newly_open = false, retry_hello = false, is_open = false;
		uint32_t rcid_snap = 0, intent_snap = 0, rung = __atomic_load_n(&modem_rung, __ATOMIC_ACQUIRE);

		modem_worker_glink_tick(tick, &smp2p_seen, &smp2p_last_val, &smp2p_last_flags,
		    &newly_open, &retry_hello, &is_open, &rcid_snap, &intent_snap);
		if (modem_ssr_tick(&smp2p_last_val)) {
			newly_open = retry_hello = is_open = false;
		}

		if (newly_open) {
			lck_mtx_lock(&modem_lock);
			if (modem_status.state < MODEM_STATE_GLINK_UP) {
				modem_status.state = MODEM_STATE_GLINK_UP;
				modem_sync_sysctls();
			}
			lck_mtx_unlock(&modem_lock);
			annibale_qrtr_attach_node(QRTR_NODE_MPSS, mpss_qrtr_send);
			printf("annibale-modem: SMEM GLINK IPCRTR up with MPSS (node %u, rcid=%u, intents=%u)\n",
			    QRTR_NODE_MPSS, rcid_snap, intent_snap);
		} else if (retry_hello) {
			annibale_qrtr_attach_node(QRTR_NODE_MPSS, mpss_qrtr_send);
		}

		lck_mtx_lock(&modem_lock);
		modem_tick = tick;
		if (is_open && tick / 20 != before / 20) {
			modem_enroll_poll();
			modem_qmi_poll_services();
			modem_uim_config_poll();
			modem_wds_diag_poll();
			modem_nas_subscription_poll();
			modem_pdc_poll();
		}
		if (is_open && loc_probe_started && !loc_probe_stopped && tick >= loc_stop_tick &&
		    modem_qmi_send(SLOT_LOC, QMI_LOC_STOP, loc_stop_tlvs, sizeof(loc_stop_tlvs)) == 0) {
			loc_probe_stopped = true;
			printf("annibale-modem: QMI LOC probe auto-STOP\n");
		}
		lck_mtx_unlock(&modem_lock);

		modem_nas_subscription_close(false);
		modem_pdc_close(false);
		if (is_open) {
			annibale_qrtr_fresh();
			annibale_ipa_modem_step();
			annibale_bb_poll();
			annibale_pds_worker_step();
			annibale_tftp_poll(mpss_glink_poll_rx);
		}
		if (modem_wds_manual_arg == 1) {
			modem_wds_route_reconcile();
		}
		if (tick / 400 != before / 400) {
			modem_mpss_discovery_report(tick, mpss_restart_count);
			rmtfs_diag_report(mpss_restart_count);
			if (modem_bb_arg != 0) {
				annibale_bb_report();
			}
		}
		passed = modem_worker_rest(is_open, rung);
	}
	modem_nas_subscription_close(true);
	modem_pdc_close(true);
	modem_wds_route_remove();
	lck_mtx_lock(&mpss_glink_lock);
	mpss_glink.ipcrtr_open = false;
	mpss_glink.ready = false;
	lck_mtx_unlock(&mpss_glink_lock);
	annibale_ipa_modem_stop();
	mpss_qrtr_stop();
	annibale_bb_modem_sync();
}
