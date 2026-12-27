    /* the MPSS restarts: Sync on both channels, nothing in flight; a client that registers again gets a new port */
    mpss_generation = 0;
    annibale_bb_modem_reset();
    /* the messages before the stop, oldest first, the last request sent (UIM's 14, 30 s ago) among them */
    assert(lines("annibale-bb: before the stop: -") == 80 && lines("before the stop: -30000 ms t svc 0xb cid 1 type 0 msg 0x4d txn 14 ") == 1);
    assert(drain(got) == 0 && bb_qmux.mux[0].waiting == 0 && bb_qmux.mux[0].reopen == 1);
    annibale_bb_poll();
    assert(drain(got) == 0 && !second->open && !sent[19].port->open && !sent[20].port->open);
    assert(!ports[4].open && closes == 5);
    mpss_generation = 2;
    for (unsigned absent : { 0x02u, 0x03u, 0x0bu }) {
        missing_service = absent;
        annibale_bb_poll();
        assert(drain(got) == 0);
    }
    /* Voice, WMS and LOC are absent in this router. Core modem clients can reopen. */
    missing_service = 0;
    annibale_bb_poll();
    n = drain(got);
    assert(n == 2 && got[0].message == BBQ_CTL_SYNC && got[1].message == BBQ_CTL_SYNC && got[0].channel != got[1].channel);
    annibale_bb_poll();
    assert(drain(got) == 0);
    client after = open_client(0, 0x03);
    request(after, 12);
    annibale_bb_poll();
    assert(opens == 6 && sends == 29 && sent[28].port != second && sent[28].port->open && bb_qmux.mux[0].reopen == 0);
    assert(bbq_rd16(sent[28].data + 1) != before_restart);
    deliver(sent[28].port, 41, BBQ_RESPONSE, before_restart);
    assert(drain(got) == 0 && bb_qmux.mux[0].dropped == 2);
    deliver(sent[28].port, 41, BBQ_RESPONSE, bbq_rd16(sent[28].data + 1));
    n = drain(got);
    assert(n == 1 && got[0].cid == after.cid && got[0].channel == 0 && got[0].txn == 12);
