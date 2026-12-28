static void check_qmux_published(unsigned count) {
    for (unsigned c : { BBB_QMUX1, BBB_QMUX2 }) {
        assert(registrations[c] == count && releases[c] == count);
    }
}

static int check_startup(const char *scenario) {
    bool early = strcmp(scenario, "early") == 0;
    bool reset = strcmp(scenario, "reset") == 0;
    if (strcmp(scenario, "disabled") == 0) modem_arg = 0;
    mpss_generation = early ? 1 : 0;
    annibale_bb_start();
    assert(dt_ready && registrations[BBB_PBL] == 1 && bb_sahara_if && !registrations[BBB_SAHARA]);
    OSSafeReleaseNULL(bb_sahara_if);
    if (!modem_arg) {
        check_qmux_published(1);
        puts("bb startup disabled: PASS");
        return 0;
    }
    if (!early) {
        /* #83: CommCenter is ready while the node 0 service table is still incomplete. */
        check_qmux_published(0);
        annibale_bb_poll();
        check_qmux_published(0);
        if (reset) {
            annibale_bb_modem_reset();
            annibale_bb_modem_sync();
        }
        mpss_generation = reset ? 2 : 1;
        for (unsigned svc : { BBQ_SERVICE_NAS, BBQ_SERVICE_UIM, BBQ_SERVICE_DMS }) {
            missing_service = svc;
            annibale_bb_poll();
            check_qmux_published(0);
        }
    }
    missing_service = 0;
    annibale_bb_poll();
    check_qmux_published(1);
    annibale_bb_poll();
    assert(bb_mpss_stops == (reset ? 1u : 0u));
    assert(bb_ch[BBB_QMUX1].count == 0 && bb_ch[BBB_QMUX2].count == 0);
    assert(!annibale_bb_pending());
    client nas = open_client(0, BBQ_SERVICE_NAS);
    client dms = open_client(0, BBQ_SERVICE_DMS);
    client uim = open_client(1, BBQ_SERVICE_UIM);
    assert(nas.cid && dms.cid && uim.cid && !bb_ctl_fail_logged && !bb_ctl_fail_suppressed);
    request(nas, 7);
    annibale_bb_poll();
    assert(sends == 1 && sent[0].node == 0 && sent[0].to == 41);
    deliver(sent[0].port, sent[0].to, BBQ_RESPONSE, bbq_rd16(sent[0].data + 1));
    got_t got[128];
    assert(drain(got) == 1 && got[0].cid == nas.cid && got[0].txn == 7);
    assert(bb_qmux.mux[0].answered == 1);
    printf("bb startup %s: PASS\n", scenario);
    return 0;
}
