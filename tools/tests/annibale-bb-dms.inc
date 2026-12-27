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
