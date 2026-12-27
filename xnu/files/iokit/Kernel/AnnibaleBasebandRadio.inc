/* Radio diagnostics under bb_lock. Inspect only selected fields; other TLVs may contain subscriber data. */

/* The response acknowledges the request. Only the separate mode indication or a
 * matching GET from the same MPSS service reports what the radio actually did. */
static struct bb_dms_observation {
	uint64_t server;
	int ack, seen, previous;
} bb_dms = { 0, -1, -1, -1 };

#define BB_DMS_RESTORE_GRACE_SECONDS    1u
#define BB_DMS_RESTORE_TIMEOUT_SECONDS  10u
#define BB_DMS_RESTORE_TRIES            8u

/*
 * Post-SSR operating mode restoration. After MPSS restarts, CommCenter rebuilds its QMUX clients and
 * re-subscribes to DMS operating mode events (0x01 TLV 0x14=1), but does not re-issue DMS 0x2e on CTL Sync,
 * leaving MPSS in SHUTTING_DOWN (5). When pre-SSR state was confirmed (dms_ack == dms_seen in {0, 1}),
 * wait 1 s for CommCenter to act first, then send one DMS 0x2e on a dedicated QRTR port.
 */
static struct {
	bool armed, in_flight, done, close, port_open;
	uint8_t mode;
	uint16_t txn;
	uint32_t node, port, tries, dms_epoch;
	uint64_t server, ready_at, timeout_at;
} bb_dms_restore;
static struct annibale_qrtr_port *bb_dms_port; /* worker thread only */

static void
bb_dms_cancel_locked(bool mark_done)
{
	bb_dms_restore.armed = false;
	bb_dms_restore.in_flight = false;
	bb_dms_restore.tries = 0;
	if (mark_done) {
		bb_dms_restore.done = true;
	}
	if (bb_dms_restore.port_open) {
		bb_dms_restore.close = true;
	}
}

static bool
bb_dms_pending(void)
{
	return bb_dms_restore.close;
}

static int
bb_dms_mode_tlv(const uint8_t *sdu, uint32_t n, uint8_t type)
{
	int mode = -1;
	for (uint32_t i = BBQ_SDU_HDR; i < n;) {
		if (n - i < 3u) {
			return -1;
		}
		uint32_t len = bbq_rd16(sdu + i + 1);
		if (len > n - i - 3u) {
			return -1;
		}
		if (sdu[i] == type) {
			if (mode != -1 || len != 1u) {
				return -1;
			}
			mode = sdu[i + 3];
		}
		i += 3u + len;
	}
	return mode;
}

static void
bb_dms_request(const uint8_t *data, uint32_t len)
{
	if (len < BBQ_HDR + BBQ_SDU_HDR || data[4] != BBQ_SERVICE_DMS ||
	    data[BBQ_HDR] != BBQ_REQUEST || bbq_rd16(data + BBQ_HDR + 3) != 0x2eu) {
		return;
	}
	/* An attempted change supersedes the previous confirmation and any post-SSR restore. */
	bb_dms = { 0, -1, -1, -1 };
	bb_dms_cancel_locked(true);
	uint32_t size = 0;
	const uint8_t *v = bbq_tlv(data + BBQ_HDR + BBQ_SDU_HDR, len - BBQ_HDR - BBQ_SDU_HDR, 0x01u, &size);
	if (v != NULL && size >= 1u) {
		bb_dms_mode = v[0];
		bb_dms_sets++;
	}
}

static void
bb_dms_observe(uint64_t server, int mode)
{
	if (bb_dms.server != server) {
		bb_dms.ack = -1;
	}
	bb_dms.seen = mode;
	if (bb_dms_restore.armed && bb_dms_restore.server == server && mode == (int)bb_dms_restore.mode) {
		bb_dms_cancel_locked(true);
	}
}

static void
bb_dms_event_report(const struct bbq_result &r, const uint8_t *sdu, uint32_t n)
{
	if (r.service != BBQ_SERVICE_DMS || r.message != 0x0001u || n < BBQ_SDU_HDR ||
	    BBQ_SDU_HDR + bbq_rd16(sdu + 5) != n || sdu[0] != BBQ_REQUEST ||
	    (bb_dms.previous != 0 && bb_dms.previous != 1) ||
	    bb_dms_restore.armed || bb_dms_restore.in_flight || bb_dms_restore.done) {
		return;
	}
	if (bb_dms_mode_tlv(sdu, n, 0x14u) != 1) {
		return;
	}
	uint64_t server = bb_qmux.client[r.slot].server_generation;
	if (server == 0 || bb_dms.seen == bb_dms.previous) {
		return;
	}
	bb_dms_restore.armed = true;
	bb_dms_restore.mode = (uint8_t)bb_dms.previous;
	bb_dms_restore.node = r.node;
	bb_dms_restore.port = r.port;
	bb_dms_restore.server = server;
	bb_dms_restore.dms_epoch = bb_dms_sets;
	bb_dms_restore.tries = 0;
	clock_interval_to_deadline(BB_DMS_RESTORE_GRACE_SECONDS, kSecondScale, &bb_dms_restore.ready_at);
}

static void
bb_dms_reply(unsigned slot, const uint8_t *sdu, uint32_t n)
{
	uint32_t result, error;
	if (!bbq_wds_result(sdu, n, &result, &error) || result != 0 || error != 0) {
		return;
	}
	uint64_t server = bb_qmux.client[slot].server_generation;
	if (bbq_rd16(sdu + 3) == 0x2eu && server && server == bb_dms.server) {
		bb_dms.ack = bb_dms_mode;
	} else if (bbq_rd16(sdu + 3) == 0x2du) {
		bb_dms_observe(server, bb_dms_mode_tlv(sdu, n, 0x01u));
	}
}

static void
bb_dms_report(const struct bbq_result &r, const uint8_t *sdu, uint32_t n)
{
	if (r.service != BBQ_SERVICE_DMS || r.message != 1u || sdu[0] != BBQ_INDICATION) {
		return;
	}
	int mode = bb_dms_mode_tlv(sdu, n, 0x14u);
	if (mode >= 0) {
		bb_dms_observe(bb_qmux.client[r.slot].server_generation, mode);
	}
}

static void
bb_dms_reset(void)
{
	bool confirmed = (bb_dms.ack == 0 || bb_dms.ack == 1) && bb_dms.ack == bb_dms.seen;
	bb_dms = { 0, -1, -1, confirmed ? bb_dms.ack : -1 };
	bb_dms_cancel_locked(false);
	bb_dms_restore.done = false;
}

static void
bb_qrtr_dms_receive(void *, uint32_t node, uint32_t port, const void *data, size_t length)
{
	const uint8_t *sdu = static_cast<const uint8_t *>(data);
	uint32_t result = 0, error = 0;

	if (bb_lock == NULL || length < BBQ_SDU_HDR || length > BB_FRAME_MAX || sdu[0] != BBQ_RESPONSE ||
	    bbq_rd16(sdu + 3) != 0x2eu || !bbq_wds_result(sdu, (uint32_t)length, &result, &error)) {
		return;
	}
	bool matched = false;
	uint8_t mode = 0;
	IOLockLock(bb_lock);
	if (bb_dms_restore.in_flight && bb_dms_restore.node == node && bb_dms_restore.port == port &&
	    bbq_rd16(sdu + 1) == bb_dms_restore.txn && bb_dms_restore.dms_epoch == bb_dms_sets) {
		matched = true;
		mode = bb_dms_restore.mode;
		bb_dms_restore.in_flight = false;
		bb_dms_restore.done = true;
		if (bb_dms_restore.port_open) {
			bb_dms_restore.close = true;
		}
		if (result == 0 && error == 0 && bb_dms.server == bb_dms_restore.server) {
			bb_dms.ack = mode;
		}
	}
	IOLockUnlock(bb_lock);
	if (matched) {
		IOLog("annibale-bb: post-SSR DMS operating_mode=%u restore answer: result=%u error=%u\n",
		    mode, result, error);
		annibale_modem_kick();
	}
}

/* The worker thread, bb_lock not held: post-SSR DMS operating mode restore on a dedicated QRTR port. */
static void
bb_dms_poll(void)
{
	bool close = false, send = false, timed_out = false;
	uint8_t mode = 0;
	uint16_t txn = 0;
	uint32_t node = 0, to = 0, dms_epoch = 0;
	uint64_t server = 0, now = mach_absolute_time();

	IOLockLock(bb_lock);
	close = bb_dms_restore.close;
	bb_dms_restore.close = false;
	if (bb_dms_restore.in_flight && now >= bb_dms_restore.timeout_at) {
		timed_out = true;
		mode = bb_dms_restore.mode;
		bb_dms_restore.in_flight = false;
		bb_dms_restore.done = true;
		if (bb_dms_restore.port_open) {
			close = true;
		}
	} else if (bb_dms_restore.armed && !bb_dms_restore.in_flight && now >= bb_dms_restore.ready_at) {
		send = true;
		mode = bb_dms_restore.mode;
		node = bb_dms_restore.node;
		to = bb_dms_restore.port;
		server = bb_dms_restore.server;
		dms_epoch = bb_dms_restore.dms_epoch;
	}
	IOLockUnlock(bb_lock);

	if (timed_out) {
		IOLog("annibale-bb: post-SSR DMS operating_mode=%u restore timed out\n", mode);
	}
	if (close && bb_dms_port != NULL) {
		annibale_qrtr.close(bb_dms_port);
		bb_dms_port = NULL;
		IOLockLock(bb_lock);
		bb_dms_restore.port_open = false;
		IOLockUnlock(bb_lock);
	}
	if (!send) {
		return;
	}
	uint32_t cur_node = 0, cur_port = 0;
	if (annibale_qrtr_mpss_server_find(BBQ_SERVICE_DMS, &cur_node, &cur_port) != server ||
	    cur_node != node || cur_port != to) {
		IOLockLock(bb_lock);
		if (bb_dms_restore.armed && bb_dms_restore.server == server && bb_dms_restore.dms_epoch == dms_epoch) {
			bb_dms_cancel_locked(true);
		}
		IOLockUnlock(bb_lock);
		return;
	}
	if (bb_dms_port == NULL) {
		bb_dms_port = annibale_qrtr.open(bb_qrtr_dms_receive, NULL, NULL);
		if (bb_dms_port == NULL) {
			IOLockLock(bb_lock);
			if (bb_dms_restore.armed && bb_dms_restore.server == server && bb_dms_restore.dms_epoch == dms_epoch) {
				bb_dms_cancel_locked(true);
			}
			IOLockUnlock(bb_lock);
			IOLog("annibale-bb: post-SSR DMS operating_mode=%u restore failed: no QRTR port\n", mode);
			return;
		}
		IOLockLock(bb_lock);
		bb_dms_restore.port_open = true;
		IOLockUnlock(bb_lock);
	}
	bool proceed = false;
	IOLockLock(bb_lock);
	if (bb_dms_restore.armed && !bb_dms_restore.in_flight && !bb_dms_restore.close &&
	    bb_dms_restore.server == server && bb_dms_restore.dms_epoch == dms_epoch) {
		txn = ++bb_dms_restore.txn;
		if (txn == 0) {
			txn = ++bb_dms_restore.txn;
		}
		bb_dms_restore.armed = false;
		bb_dms_restore.in_flight = true;
		clock_interval_to_deadline(BB_DMS_RESTORE_TIMEOUT_SECONDS, kSecondScale, &bb_dms_restore.timeout_at);
		bb_dms.server = server;
		bb_dms.ack = -1;
		bb_dms.seen = -1;
		proceed = true;
	}
	IOLockUnlock(bb_lock);
	if (!proceed) {
		return;
	}
	uint8_t req[] = {
		BBQ_REQUEST, (uint8_t)(txn & 0xffu), (uint8_t)(txn >> 8), 0x2e, 0x00, 4, 0,
		0x01, 1, 0, mode,
	};
	int error = annibale_qrtr.send(bb_dms_port, node, to, req, sizeof(req));
	if (error == 0) {
		IOLog("annibale-bb: post-SSR DMS operating_mode=%u restore sent to %u:%u (txn %u)\n", mode, node, to, txn);
		return;
	}
	bool retry = false;
	IOLockLock(bb_lock);
	if (bb_dms_restore.in_flight && bb_dms_restore.server == server && bb_dms_restore.dms_epoch == dms_epoch) {
		bb_dms_restore.in_flight = false;
		if (error == EAGAIN && ++bb_dms_restore.tries < BB_DMS_RESTORE_TRIES) {
			bb_dms_restore.armed = true;
			retry = true;
		} else {
			bb_dms_restore.done = true;
			bb_dms_restore.close = true;
			bb_dms.server = 0;
		}
	}
	IOLockUnlock(bb_lock);
	if (!retry) {
		IOLog("annibale-bb: post-SSR DMS operating_mode=%u restore send failed: error %d\n", mode, error);
	}
}

static void
bb_radio_diag(uint32_t channel, uint32_t service, uint32_t cid, const uint8_t *sdu, uint32_t n)
{
	static unsigned signal_reports, call_reports;
	uint32_t len = n - BBQ_SDU_HDR, message = bbq_rd16(sdu + 3), txn = bbq_rd16(sdu + 1);
	const uint8_t *tlvs = sdu + BBQ_SDU_HDR;
	bool signal = service == 0x03u && sdu[0] == BBQ_RESPONSE && message == 0x4fu && signal_reports < 32u;
	bool voice = service == 0x09u && sdu[0] == BBQ_INDICATION && message == 0x2eu && call_reports < 64u;
	if ((!signal && !voice) || bbq_rd16(sdu + 5) != len) {
		return;
	}
	for (uint32_t off = 0; off < len;) {
		if (len - off < 3u || bbq_rd16(tlvs + off + 1) > len - off - 3u) {
			return;
		}
		off += 3u + bbq_rd16(tlvs + off + 1);
	}
	uint32_t vlen = 0;
	if (signal) {
		const uint8_t *result = bbq_tlv(tlvs, len, 0x02u, &vlen);
		if (result == NULL || vlen != 4u || bbq_rd16(result) != 0u || bbq_rd16(result + 2) != 0u) {
			return;
		}
		const uint8_t *lte = bbq_tlv(tlvs, len, 0x14u, &vlen);
		bool has_lte = lte != NULL && vlen == 6u;
		const uint8_t *nr = bbq_tlv(tlvs, len, 0x17u, &vlen);
		bool has_nr = nr != NULL && vlen == 4u;
		signal_reports++;
		IOLog("annibale-bb: NAS signal ch=%u cid=%u txn=%u lte=%d lte_rsrp=%d nr=%d nr_rsrp=%d\n",
		    channel, cid, txn, has_lte, has_lte ? (int16_t)bbq_rd16(lte + 2) : 0,
		    has_nr, has_nr ? (int16_t)bbq_rd16(nr) : 0);
	} else {
		const uint8_t *calls = bbq_tlv(tlvs, len, 0x01u, &vlen);
		if (calls == NULL || vlen == 0 || vlen != 1u + calls[0] * 7u) {
			return;
		}
		if (calls[0] == 0) {
			call_reports++;
			IOLog("annibale-bb: VOICE status ch=%u cid=%u txn=%u calls=0\n", channel, cid, txn);
		}
		for (unsigned i = 0; i < calls[0] && call_reports < 64u; i++, call_reports++) {
			const uint8_t *call = calls + 1u + i * 7u;
			IOLog("annibale-bb: VOICE status ch=%u cid=%u txn=%u call=%u state=%u type=%u direction=%u mode=%u\n",
			    channel, cid, txn, call[0], call[1], call[2], call[3], call[4]);
		}
	}
}
