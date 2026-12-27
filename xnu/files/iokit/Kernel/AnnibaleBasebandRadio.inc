/* Radio diagnostics under bb_lock. Inspect only selected fields; other TLVs may contain subscriber data. */

/* The response acknowledges the request. Only the separate mode indication or a
 * matching GET from the same MPSS service reports what the radio actually did. */
static struct bb_dms_observation {
	uint64_t server;
	int ack, seen, previous;
} bb_dms = { 0, -1, -1, -1 };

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
	/* An attempted change supersedes the previous confirmation even if no client is available. */
	bb_dms = { 0, -1, -1, -1 };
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
