    /* A bridge restart must not infer the previous radio choice from the request alone. */
    auto reset_radio = [&]() {
        annibale_bb_modem_reset();
        ++mpss_generation;
        annibale_bb_poll();
        assert(drain(got) == 2);
    };
    auto set_mode = [&](client c, unsigned txn, uint8_t mode) {
        uint8_t f[32];
        unsigned len = qmi_request(f, c.service, c.cid, txn, 0x2e);
        f[13] = 1;
        f[16] = mode;
        unsigned was = sends;
        host(c.channel, f, len);
        annibale_bb_poll();
        assert(sends == was + 1 && sent[was].to == 46);
        return sent[was].port;
    };
    auto reply = [&](annibale_qrtr_port *p, unsigned txn, bool ok) {
        uint8_t s[24];
        unsigned len = modem_sdu(s, BBQ_RESPONSE, txn, 0x2e);
        if (!ok) {
            s[10] = 1;
            s[12] = 3;
        }
        p->receive(p->context, 0, 46, s, len);
        assert(drain(got) == 1);
    };
    auto report = [&](annibale_qrtr_port *p, uint8_t mode) {
        uint8_t msg[] = { BBQ_INDICATION, 0, 0, 1, 0, 4, 0, 0x14, 1, 0, mode };
        p->receive(p->context, 0, 46, msg, sizeof(msg));
        assert(drain(got) == 1);
    };
    reset_radio();
    auto dms = open_client(0, BBQ_SERVICE_DMS);
    auto *dms_port = set_mode(dms, 81, 0);
    reply(dms_port, 81, true);
    assert(status().find("dms_ack=0 dms_seen=-1 dms_prev=-1") != std::string::npos);
    reset_radio();
    assert(status().find("dms_ack=-1 dms_seen=-1 dms_prev=-1") != std::string::npos);

    dms = open_client(0, BBQ_SERVICE_DMS);
    dms_port = set_mode(dms, 82, 0);
    report(dms_port, 0);
    reply(dms_port, 82, true);
    assert(status().find("dms_ack=0 dms_seen=0 dms_prev=-1") != std::string::npos);
    unsigned saved_sends = sends;
    reset_radio();
    assert(sends == saved_sends && status().find("dms_ack=-1 dms_seen=-1 dms_prev=0") != std::string::npos);

    dms = open_client(0, BBQ_SERVICE_DMS);
    dms_port = set_mode(dms, 83, 0);
    set_mode(dms, 84, 1);
    reply(dms_port, 83, true);
    report(dms_port, 0);
    assert(status().find("dms_ack=-1 dms_seen=0 dms_prev=-1") != std::string::npos);
    reply(dms_port, 84, true);
    report(dms_port, 1);
    reset_radio();
    assert(status().find("dms_prev=1") != std::string::npos);

    dms = open_client(0, BBQ_SERVICE_DMS);
    dms_port = set_mode(dms, 85, 0);
    reply(dms_port, 85, false);
    report(dms_port, 0);
    reset_radio();
    assert(status().find("dms_prev=-1") != std::string::npos);

    dms = open_client(0, BBQ_SERVICE_DMS);
    dms_port = set_mode(dms, 86, 0);
    reply(dms_port, 86, true);
    uint8_t get[32];
    qmi_request(get, dms.service, dms.cid, 87, 0x2d);
    bbq_wr16(get + 1, 12); bbq_wr16(get + 11, 0);
    host(dms.channel, get, 13);
    annibale_bb_poll();
    uint8_t resp[] = { BBQ_RESPONSE, 87, 0, 0x2d, 0, 11, 0, 2, 4, 0, 0, 0, 0, 0, 1, 1, 0, 0 };
    dms_port->receive(dms_port->context, 0, 46, resp, sizeof(resp));
    assert(drain(got) == 1 && status().find("dms_ack=0 dms_seen=0") != std::string::npos);
    report(dms_port, 5);
    reset_radio();
    assert(status().find("dms_prev=-1") != std::string::npos);

    /* Post-SSR DMS operating mode restore: helpers and full state-machine coverage. */
    auto event_report = [&](client c, unsigned txn, uint8_t enable) {
        uint8_t f[32];
        unsigned len = qmi_request(f, c.service, c.cid, txn, 0x01);
        f[13] = 0x14;
        f[16] = enable;
        unsigned was = sends;
        host(c.channel, f, len);
        annibale_bb_poll();
        assert(sends == was + 1 && sent[was].to == 46);
        return sent[was].port;
    };
    auto confirm_mode = [&](unsigned txn, uint8_t mode) {
        auto c = open_client(0, BBQ_SERVICE_DMS);
        auto *p = set_mode(c, txn, mode);
        reply(p, txn, true);
        report(p, mode);
        return c;
    };

    /* 1. Unconfirmed dms_prev=-1 must never arm or send a restore. */
    dms = open_client(0, BBQ_SERVICE_DMS);
    dms_port = event_report(dms, 90, 1);
    now_abs += 2ULL * kSecondScale;
    saved_sends = sends;
    annibale_bb_poll();
    assert(sends == saved_sends && bb_dms_port == NULL && annibale_bb_pending() == 0);

    /* 2. Confirmed ONLINE (0) -> SSR #1 -> TLV 0x14=0 ignored, TLV 0x14=1 restores after 1 s grace (no spin),
     * indication-before-reply converges to dms_ack=0 dms_seen=0, then consecutive SSR #2 tests reply-before-indication. */
    confirm_mode(91, 0);
    unsigned sets_before = bb_dms_sets;
    reset_radio();
    assert(status().find("dms_prev=0") != std::string::npos && bb_dms_port == NULL && annibale_bb_pending() == 0);
    dms = open_client(0, BBQ_SERVICE_DMS);
    dms_port = event_report(dms, 92, 0);
    now_abs += 2ULL * kSecondScale;
    saved_sends = sends;
    annibale_bb_poll();
    assert(sends == saved_sends && bb_dms_port == NULL);

    event_report(dms, 93, 1);
    assert(annibale_bb_pending() == 0);
    saved_sends = sends;
    annibale_bb_poll();
    assert(sends == saved_sends && bb_dms_port == NULL);
    now_abs += kSecondScale;
    annibale_bb_poll();
    assert(sends == saved_sends + 1 && sent[saved_sends].port != dms_port && sent[saved_sends].port == bb_dms_port);
    assert(sent[saved_sends].to == 46 && sent[saved_sends].len == 11 && sent[saved_sends].data[3] == 0x2e &&
           sent[saved_sends].data[7] == 0x01 && sent[saved_sends].data[10] == 0);
    annibale_qrtr_port *restore_port = sent[saved_sends].port;
    uint16_t restore_txn = (uint16_t)bbq_rd16(sent[saved_sends].data + 1);
    report(dms_port, 0);
    assert(status().find("dms_ack=-1 dms_seen=0 dms_prev=0") != std::string::npos);
    {
        uint8_t ok_sdu[24];
        unsigned slen = modem_sdu(ok_sdu, BBQ_RESPONSE, restore_txn, 0x2e);
        restore_port->receive(restore_port->context, 0, 46, ok_sdu, slen);
    }
    assert(bb_dms_sets == sets_before && status().find("dms_ack=0 dms_seen=0 dms_prev=0") != std::string::npos);
    assert(annibale_bb_pending() != 0);
    annibale_bb_poll();
    assert(!restore_port->open && bb_dms_port == NULL && annibale_bb_pending() == 0);
    assert(logged.find("post-SSR DMS operating_mode=0 restore answer: result=0 error=0") != std::string::npos);

    /* Consecutive SSR #2 preserves dms_prev=0; reply arrives before indication. */
    reset_radio();
    assert(status().find("dms_prev=0") != std::string::npos);
    dms = open_client(0, BBQ_SERVICE_DMS);
    dms_port = event_report(dms, 94, 1);
    now_abs += kSecondScale;
    saved_sends = sends;
    annibale_bb_poll();
    assert(sends == saved_sends + 1 && sent[saved_sends].data[10] == 0);
    restore_port = sent[saved_sends].port;
    restore_txn = (uint16_t)bbq_rd16(sent[saved_sends].data + 1);
    {
        uint8_t ok_sdu[24];
        unsigned slen = modem_sdu(ok_sdu, BBQ_RESPONSE, restore_txn, 0x2e);
        restore_port->receive(restore_port->context, 0, 46, ok_sdu, slen);
    }
    assert(status().find("dms_ack=0 dms_seen=-1 dms_prev=0") != std::string::npos);
    annibale_bb_poll();
    assert(!restore_port->open && bb_dms_port == NULL);
    report(dms_port, 0);
    assert(status().find("dms_ack=0 dms_seen=0 dms_prev=0") != std::string::npos);

    /* 3. Airplane Mode (LOW_POWER=1) restores mode=1, never ONLINE=0. */
    confirm_mode(95, 1);
    reset_radio();
    assert(status().find("dms_prev=1") != std::string::npos);
    dms = open_client(0, BBQ_SERVICE_DMS);
    dms_port = event_report(dms, 96, 1);
    now_abs += kSecondScale;
    saved_sends = sends;
    annibale_bb_poll();
    assert(sends == saved_sends + 1 && sent[saved_sends].data[10] == 1);
    restore_port = sent[saved_sends].port;
    restore_txn = (uint16_t)bbq_rd16(sent[saved_sends].data + 1);
    {
        uint8_t ok_sdu[24];
        unsigned slen = modem_sdu(ok_sdu, BBQ_RESPONSE, restore_txn, 0x2e);
        restore_port->receive(restore_port->context, 0, 46, ok_sdu, slen);
    }
    annibale_bb_poll();
    report(dms_port, 1);
    assert(!restore_port->open && status().find("dms_ack=1 dms_seen=1 dms_prev=1") != std::string::npos);

    /* 4. CommCenter DMS 0x2e during grace window cancels bridge restore. */
    reset_radio();
    assert(status().find("dms_prev=1") != std::string::npos);
    dms = open_client(0, BBQ_SERVICE_DMS);
    dms_port = event_report(dms, 97, 1);
    set_mode(dms, 98, 0);
    now_abs += 2ULL * kSecondScale;
    saved_sends = sends;
    annibale_bb_poll();
    assert(sends == saved_sends && bb_dms_port == NULL);
    reply(dms_port, 98, true);
    report(dms_port, 0);

    /* 5. Target mode already observed during grace window cancels bridge restore. */
    reset_radio();
    assert(status().find("dms_prev=0") != std::string::npos);
    dms = open_client(0, BBQ_SERVICE_DMS);
    dms_port = event_report(dms, 99, 1);
    report(dms_port, 0);
    now_abs += 2ULL * kSecondScale;
    saved_sends = sends;
    annibale_bb_poll();
    assert(sends == saved_sends && bb_dms_port == NULL);

    /* 6. Error response fails closed, closes port, and clears dms_prev on subsequent SSR. */
    confirm_mode(100, 0);
    reset_radio();
    dms = open_client(0, BBQ_SERVICE_DMS);
    dms_port = event_report(dms, 101, 1);
    now_abs += kSecondScale;
    saved_sends = sends;
    annibale_bb_poll();
    assert(sends == saved_sends + 1);
    restore_port = sent[saved_sends].port;
    restore_txn = (uint16_t)bbq_rd16(sent[saved_sends].data + 1);
    {
        uint8_t err_sdu[24];
        unsigned slen = modem_sdu(err_sdu, BBQ_RESPONSE, restore_txn, 0x2e);
        err_sdu[10] = 1;
        err_sdu[12] = 3;
        restore_port->receive(restore_port->context, 0, 46, err_sdu, slen);
    }
    annibale_bb_poll();
    assert(!restore_port->open && bb_dms_port == NULL && status().find("dms_ack=-1") != std::string::npos);
    reset_radio();
    assert(status().find("dms_prev=-1") != std::string::npos);

    /* 7. EAGAIN retries up to bound, recovers when link clears, and times out cleanly if silent. */
    confirm_mode(102, 0);
    reset_radio();
    dms = open_client(0, BBQ_SERVICE_DMS);
    dms_port = event_report(dms, 103, 1);
    now_abs += kSecondScale;
    saved_sends = sends;
    send_error = EAGAIN;
    annibale_bb_poll();
    annibale_bb_poll();
    assert(sends == saved_sends && bb_dms_port != NULL && bb_dms_port->open);
    send_error = 0;
    annibale_bb_poll();
    assert(sends == saved_sends + 1 && sent[saved_sends].port == bb_dms_port);
    restore_port = sent[saved_sends].port;
    now_abs += 10ULL * kSecondScale;
    annibale_bb_poll();
    assert(!restore_port->open && bb_dms_port == NULL && status().find("dms_ack=-1") != std::string::npos);
    assert(logged.find("post-SSR DMS operating_mode=0 restore timed out") != std::string::npos);

    /* 8. Stale restore response arriving after CommCenter sends 0x2e mid-flight is ignored and port closes. */
    confirm_mode(104, 0);
    reset_radio();
    dms = open_client(0, BBQ_SERVICE_DMS);
    dms_port = event_report(dms, 105, 1);
    now_abs += kSecondScale;
    saved_sends = sends;
    annibale_bb_poll();
    assert(sends == saved_sends + 1);
    restore_port = sent[saved_sends].port;
    restore_txn = (uint16_t)bbq_rd16(sent[saved_sends].data + 1);
    set_mode(dms, 106, 1);
    {
        uint8_t ok_sdu[24];
        unsigned slen = modem_sdu(ok_sdu, BBQ_RESPONSE, restore_txn, 0x2e);
        restore_port->receive(restore_port->context, 0, 46, ok_sdu, slen);
    }
    assert(status().find("dms_ack=-1 dms_seen=-1 dms_prev=-1") != std::string::npos);
    annibale_bb_poll();
    assert(!restore_port->open && bb_dms_port == NULL);
