static void check_qmux_published(unsigned count) {
    for (unsigned c : { BBB_QMUX1, BBB_QMUX2 }) {
        assert(registrations[c] == count && releases[c] == count);
    }
}

/* A reset before first publication must not suppress Sync on a subsequent, live reset. */
static void check_live_reset(const client &nas) {
    got_t got[128];
    const uint64_t next_generation = mpss_generation + 1;
    request(nas, 8);
    annibale_bb_poll();
    assert(sends == 2 && sent[1].port == sent[0].port);
    uint16_t old_txn = bbq_rd16(sent[1].data + 1);
    const unsigned old_opens = opens;
    request(nas, 9);  /* queued but not yet dispatched when the old node disappears */
    mpss_generation = 0;
    annibale_bb_modem_reset();
    annibale_bb_poll();
    assert(!sent[1].port->open && sends == 2 && drain(got) == 0);
    assert(opens == old_opens && opens == closes);

    mpss_generation = next_generation;
    missing_service = BBQ_SERVICE_NAS;
    annibale_bb_poll();
    assert(drain(got) == 0);
    missing_service = 0;
    annibale_bb_poll();
    assert(drain(got) == 2);
    for (unsigned q = 0; q < 2; q++) {
        assert(got[q].channel == q && got[q].service == 0 && got[q].type == BBQ_CTL_INDICATION);
        assert(got[q].message == BBQ_CTL_SYNC && got[q].txn == 0);
    }
    annibale_bb_poll();
    check_qmux_published(1);
    assert(drain(got) == 0 && sends == 2 && !annibale_bb_pending());

    /* Reuse the host transaction on the other channel, never the old wire transaction. */
    client next = open_client(1, BBQ_SERVICE_NAS);
    request(next, 8);
    annibale_bb_poll();
    assert(sends == 3 && sent[2].port != sent[1].port && sent[2].port->open);
    uint16_t new_txn = bbq_rd16(sent[2].data + 1);
    assert(new_txn != old_txn);
    deliver(sent[2].port, 41, BBQ_RESPONSE, old_txn);
    assert(drain(got) == 0);
    deliver(sent[2].port, 41, BBQ_RESPONSE, new_txn);
    assert(drain(got) == 1 && got[0].channel == 1 && got[0].cid == next.cid && got[0].txn == 8);
    assert(got[0].type == BBQ_RESPONSE && got[0].service == BBQ_SERVICE_NAS && got[0].err == 0);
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
    check_qmux_published(0);
    if (!early) {
        /* #83: CommCenter is ready while the node 0 service table is still incomplete. */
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
    if (reset) check_live_reset(nas);
    printf("bb startup %s: PASS\n", scenario);
    return 0;
}
