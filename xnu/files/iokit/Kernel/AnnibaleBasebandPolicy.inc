/*
 * What the baseband bridge decides on its own, included by AnnibaleBaseband.cpp before the host side: BSP activation and
 * carrier-file replies, dual-slot SIM ICCID/IMSI snooping, local policy answers (PDC configuration, Apple's COEX extensions,
 * NAS subscriptions on the per-subscription shared ports), requests the modem leaves unanswered, and the NAS usage preference
 * after each registration. bb_lock is held except in the *_poll functions. tools/tests/test-annibale-bb-mux.py runs them against
 * a fake QRTR router.
 */

/*
 * BSP (0xe2) requests that make CommCenter reset the baseband when refused, answered the way the Coachz bridge does
 * (Trogdor-ipadOS, BSD-2-Clause, baseband/coachz_bb_data.h), with 23G90's dual-slot activation layout (annibale_bb_activation.h):
 * ChipInfo 0xb001 gives the chip id and serial the BHI registers report; ActivationRegister 0xb00c is acknowledged and followed
 * by an activation indication, sent again when CommCenter's own reads of slot one or slot two's ICCID and IMSI come back or a
 * slot is reported absent; SetConfig 0xe00d is taken; SendFile 0xa000 segments are acknowledged with the next segment number
 * (TLV 0x40), and FileTransferStatus 0xa001 follows the last one. The carrier files are Apple's; this modem keeps its own
 * configuration, so they are dropped.
 */
static uint32_t
bb_tlv(uint8_t *out, uint8_t type, const uint8_t *value, uint32_t len)
{
	out[0] = type;
	bbq_wr16(out + 1, len);
	memcpy(out + 3, value, len);
	return 3u + len;
}

/* The client that registered for the activation indication, and each slot's ICCID and IMSI as the cards gave them (bb_lock held). */
static struct {
	bool extended;                          /* bb_sim_activation=1: the 23G90 additions (annibale_bb_activation.h) */
	bool registered;
	uint8_t channel, cid;
	struct {
		bool iccid_known, imsi_known;
		uint8_t iccid[BBA_ICCID_BYTES], imsi[BBA_IMSI_BYTES];
	} slot[BBA_SLOTS];
	uint32_t sent;
} bb_act;

/* CommCenter's EF_ICCID and EF_IMSI reads in flight: the asking client, transaction and logical slot, so answers stay separate. */
static struct {
	uint8_t used, qmux, cid, sim_slot;
	uint16_t txn, file;
} bb_sim_reads[16];
static uint32_t bb_sim_next;

static void
bb_activation_indicate(void)
{
	uint8_t status[BBA_ACTIVATION_MAX];
	uint32_t st, n;

	if (!bb_act.registered) {
		return;
	}
	st = bba_activation(status, sizeof(status), bb_act.extended,
	    bb_act.slot[0].iccid_known ? bb_act.slot[0].iccid : BBQ_NULL,
	    bb_act.slot[0].imsi_known ? bb_act.slot[0].imsi : BBQ_NULL,
	    bb_act.slot[1].iccid_known ? bb_act.slot[1].iccid : BBQ_NULL,
	    bb_act.slot[1].imsi_known ? bb_act.slot[1].imsi : BBQ_NULL);
	n = bbq_service_message(BBQ_INDICATION, 0, BBA_ACTIVATION_REGISTER, BBA_SVC_BSP, bb_act.cid, 0, status, st, bb_out,
	    sizeof(bb_out));
	if (st != 0 && n != 0) {
		bb_push(bb_act.channel, bb_out, n);
		if (bb_act.sent++ < 16u) {
			IOLog("annibale-bb: activation indication sent: activated%s, slot1 ICCID=%u IMSI=%u, slot2 ICCID=%u IMSI=%u\n",
			    bb_act.extended ? " with 23G90" : "", bb_act.slot[0].iccid_known, bb_act.slot[0].imsi_known,
			    bb_act.slot[1].iccid_known, bb_act.slot[1].imsi_known);
		}
	}
}

/* A request the bridge forwards: an EF_ICCID or EF_IMSI read is remembered together with its logical SIM slot. */
static void
bb_sim_request(uint32_t qmux, const struct bbq_result &r, const uint8_t *sdu)
{
	if (!bb_act.extended || r.service != BBA_SVC_UIM) {
		return;
	}
	uint32_t file = bba_uim_read_file(sdu, r.len);
	int sim_slot = file == BBA_EF_ICCID || file == BBA_EF_IMSI ? bba_uim_read_slot(sdu, r.len) : -1;

	if (sim_slot >= 0 && sim_slot < (int)BBA_SLOTS) {
		bb_sim_reads[bb_sim_next++ % 16u] = {
			1, (uint8_t)qmux, (uint8_t)r.cid, (uint8_t)sim_slot, (uint16_t)bbq_rd16(sdu + 1), (uint16_t)file,
		};
	} else if (file == BBA_EF_ICCID || file == BBA_EF_IMSI) {
		static uint32_t logged_unknown;
		uint32_t slen = 0;
		const uint8_t *sess = bbq_tlv(sdu + BBQ_SDU_HDR, bbq_rd16(sdu + 5), 0x01, &slen);
		if (logged_unknown++ < 8u) {
			IOLog("annibale-bb: UIM read file 0x%x ignored: unknown session_type=%d\n", file,
			    sess != BBQ_NULL && slen >= 1u ? (int)sess[0] : -1);
		}
	}
}

/* An answer or status indication from UIM: update the slot's cached ICCID/IMSI (or clear on card removal) and re-indicate on change. */
static void
bb_sim_answer(const struct bbq_result &r, const uint8_t *sdu, uint32_t n)
{
	if (r.service != BBA_SVC_UIM || n < BBQ_SDU_HDR) {
		return;
	}
	if (sdu[0] == BBQ_INDICATION ||
	    (sdu[0] == BBQ_RESPONSE && bbq_rd16(sdu + 3) == BBA_UIM_GET_CARD_STATUS)) {
		uint32_t absent = bb_act.extended ? bba_uim_absent_slots(sdu, n) : 0u;
		if (!absent) {
			return;
		}
		for (auto &pending : bb_sim_reads) {
			if (pending.used && (absent & (1u << pending.sim_slot))) {
				pending.used = 0;
			}
		}
		bool changed = false;
		for (uint32_t s = 0; s < BBA_SLOTS; s++) {
			if ((absent & (1u << s)) != 0 && (bb_act.slot[s].iccid_known || bb_act.slot[s].imsi_known)) {
				bb_act.slot[s].iccid_known = false;
				bb_act.slot[s].imsi_known = false;
				memset(bb_act.slot[s].iccid, 0, sizeof(bb_act.slot[s].iccid));
				memset(bb_act.slot[s].imsi, 0, sizeof(bb_act.slot[s].imsi));
				changed = true;
			}
		}
		if (changed) {
			bb_activation_indicate();
		}
		return;
	}
	if (sdu[0] != BBQ_RESPONSE || bbq_rd16(sdu + 3) != BBA_UIM_READ_TRANSPARENT) {
		return;
	}
	for (auto &q : bb_sim_reads) {
		uint8_t ef[16], value[BBA_ICCID_BYTES];
		bool iccid = q.file == BBA_EF_ICCID;

		if (!q.used || q.qmux != r.channel || q.cid != r.cid || q.txn != bbq_rd16(sdu + 1)) {
			continue;
		}
		q.used = 0;
		if (q.sim_slot >= BBA_SLOTS) {
			return;
		}
		uint32_t len = bba_uim_read_content(sdu, n, ef, sizeof(ef));
		if (iccid ? !bba_iccid_from_ef(ef, len, value) : !bba_imsi_from_ef(ef, len, value)) {
			return;
		}
		uint8_t *have = iccid ? bb_act.slot[q.sim_slot].iccid : bb_act.slot[q.sim_slot].imsi;
		bool *known = iccid ? &bb_act.slot[q.sim_slot].iccid_known : &bb_act.slot[q.sim_slot].imsi_known;
		uint32_t size = iccid ? BBA_ICCID_BYTES : BBA_IMSI_BYTES;
		if (*known && memcmp(value, have, size) == 0) {
			return;
		}
		if (iccid && *known) {
			/* SIM hot-swap without an intervening ABSENT: drop the old card's IMSI and any in-flight IMSI read. */
			bb_act.slot[q.sim_slot].imsi_known = false;
			memset(bb_act.slot[q.sim_slot].imsi, 0, sizeof(bb_act.slot[q.sim_slot].imsi));
			for (auto &pending : bb_sim_reads) {
				if (pending.used && pending.sim_slot == q.sim_slot && pending.file == BBA_EF_IMSI) {
					pending.used = 0;
				}
			}
		}
		memcpy(have, value, size);
		*known = true;
		bb_activation_indicate();
		return;
	}
}

static bool
bb_bsp(uint32_t channel, const struct bbq_result &r, const uint8_t *sdu)
{
	uint8_t tlvs[32], status[32];
	uint32_t t = 0, st = 0, indication = 0, n;
	const uint8_t *v = BBQ_NULL;

	if (r.service != BBA_SVC_BSP || r.len < BBQ_SDU_HDR) {
		return false;
	}
	switch (r.message) {
	case BBA_CHIP_INFO:
		t = bba_chip_info(tlvs, sizeof(tlvs), bb_act.extended, BBB_MAV25_CHIP_ID, BBB_SERIAL);
		break;
	case BBA_ACTIVATION_REGISTER:
		/* Answered below with no TLV; the indication goes after the answer. */
		break;
	case 0xe00du:
		break;
	case 0xa000u: {
		uint32_t len = bbq_rd16(sdu + 5), off = BBQ_SDU_HDR;
		uint8_t subscription = 1;
		while (off + 3u <= BBQ_SDU_HDR + len && off + 3u <= r.len) {
			uint32_t size = bbq_rd16(sdu + off + 1);
			if (sdu[off] == 0x01 && size >= 6u && off + 3u + size <= r.len) {
				v = sdu + off + 3u;
			} else if (sdu[off] == 0x10 && size == 1u && off + 3u + size <= r.len) {
				subscription = sdu[off + 3u];
			}
			off += 3u + size;
		}
		if (v == BBQ_NULL || bbq_rd16(v + 4) == 0 || bbq_rd16(v + 2) >= bbq_rd16(v + 4)) {
			return false;
		}
		const uint8_t next[2] = { (uint8_t)(bbq_rd16(v + 2) + 1u), (uint8_t)((bbq_rd16(v + 2) + 1u) >> 8) };
		t = bb_tlv(tlvs, 0x40, next, 2);
		if (bbq_rd16(v + 2) + 1u == bbq_rd16(v + 4)) {
			const uint8_t done[2] = { v[0], 0 };
			st = bb_tlv(status, 0x01, done, 2);
			st += bb_tlv(status + st, 0x10, &subscription, 1);
			indication = 0xa001u;
		}
		break;
	}
	default:
		return false;
	}
	n = bbq_service_message(BBQ_RESPONSE, bbq_rd16(sdu + 1), r.message, r.service, r.cid, 0, tlvs, t, bb_out, sizeof(bb_out));
	if (n != 0) {
		bb_push(channel, bb_out, n);
	}
	if (indication != 0) {
		n = bbq_service_message(BBQ_INDICATION, 0, indication, r.service, r.cid, 0, status, st, bb_out, sizeof(bb_out));
		if (n != 0) {
			bb_push(channel, bb_out, n);
		}
	}
	if (r.message == BBA_ACTIVATION_REGISTER) {
		bb_act.registered = true;
		bb_act.channel = (uint8_t)channel;
		bb_act.cid = (uint8_t)r.cid;
		bb_activation_indicate();
	}
	bb_bsp_answers++;
	bb_bsp_last = r.message;
	IOLog("annibale-bb: BSP message 0x%x answered\n", r.message);
	return true;
}

/*
 * PDC (0x24) requests that change the modem's active configuration: Set Selected Config 0x23, Delete Config 0x25 and Activate
 * Config 0x27. Once the carrier bundle is set up CommCenter sends Activate Config; on this modem it restarts the subscription,
 * the GW session is lost (UIM answers NOT_PROVISIONED) and the modem leaves the network. Apple's carrier configuration does not
 * apply to this modem (P13: its built-in configuration stays), so these are answered here: success, and the indication of the
 * same id with result 0 (TLV 0x02) and the request's token (TLV 0x10), as libqmi's qmi-service-pdc defines them.
 */
static bool
bb_pdc_local(uint32_t channel, const struct bbq_result &r, const uint8_t *sdu)
{
	static uint32_t logged;
	uint8_t status[3 + 2 + 3 + 4];
	uint32_t vlen = 0, st, n, message = r.len >= BBQ_SDU_HDR ? bbq_rd16(sdu + 3) : 0;
	const uint8_t *token;
	const uint8_t ok[2] = { 0, 0 };

	if (r.service != 0x24u || r.len < BBQ_SDU_HDR || sdu[0] != BBQ_REQUEST || BBQ_SDU_HDR + bbq_rd16(sdu + 5) > r.len ||
	    (message != 0x23u && message != 0x25u && message != 0x27u)) {
		return false;
	}
	n = bbq_service_message(BBQ_RESPONSE, bbq_rd16(sdu + 1), message, r.service, r.cid, 0, NULL, 0, bb_out, sizeof(bb_out));
	if (n != 0) {
		bb_push(channel, bb_out, n);
	}
	st = bb_tlv(status, 0x02, ok, 2);
	token = bbq_tlv(sdu + BBQ_SDU_HDR, bbq_rd16(sdu + 5), 0x10, &vlen);
	if (token != NULL && vlen == 4u) {
		st += bb_tlv(status + st, 0x10, token, 4);
	}
	n = bbq_service_message(BBQ_INDICATION, 0, message, r.service, r.cid, 0, status, st, bb_out, sizeof(bb_out));
	if (n != 0) {
		bb_push(channel, bb_out, n);
	}
	if (logged++ < 16u) {
		IOLog("annibale-bb: PDC message 0x%x from cid %u answered here, not sent to the modem\n", message, r.cid);
	}
	return true;
}

/*
 * Apple's coexistence extensions of COEX (0x22): Set Tx Antenna Map 0x4b, Set CC1 0x4d, Set CC2 0x4e, the transparent message 0x55
 * and Set Client Antenna Blocking Extended 0x58. They configure the coexistence of Apple's modem with Apple's Wi-Fi and Bluetooth
 * chips; this MPSS answers them NOT_SUPPORTED (0x55 now and then not at all). CommCenter's coex module then fails its push and
 * resets the baseband with DMS Set Operating Mode 4, which this modem does not come back from without a restart (P13 9.22.5), so
 * they are answered here: success, no TLV beyond the result.
 */
static bool
bb_coex_local(uint32_t channel, const struct bbq_result &r, const uint8_t *sdu)
{
	static uint32_t logged;
	uint32_t n, message = r.len >= BBQ_SDU_HDR ? bbq_rd16(sdu + 3) : 0;

	if (r.service != 0x22u || r.len < BBQ_SDU_HDR || sdu[0] != BBQ_REQUEST ||
	    (message != 0x4bu && message != 0x4du && message != 0x4eu && message != 0x55u && message != 0x58u)) {
		return false;
	}
	n = bbq_service_message(BBQ_RESPONSE, bbq_rd16(sdu + 1), message, r.service, r.cid, 0, NULL, 0, bb_out, sizeof(bb_out));
	if (n != 0) {
		bb_push(channel, bb_out, n);
	}
	if (logged++ < 16u) {
		IOLog("annibale-bb: COEX message 0x%x from cid %u answered here, not sent to the modem\n", message, r.cid);
	}
	return true;
}

/*
 * NAS subscriptions on the per-subscription shared ports. Each of CommCenter's NAS clients binds itself to a subscription
 * (Bind Subscription 0x45, TLV 0x01: 0 primary, 1 secondary) and sets that subscription's preferences (0x33). Subscriptions 0
 * and 1 each get their own shared QRTR port (bb_mux_port[0] / bb_mux_port[1]), so both SIM slots bind, register and receive
 * indications independently without exceeding MPSS's 10-client NAS limit. Any subscription >= BBQ_NAS_SUBS is answered locally.
 *
 * Preferences (0x33) that carry only Apple's TLVs (0xa0 and up) are taken here on both subscriptions. This modem does not know
 * them and ignores them, so such a request changes nothing; still it waits on the modem's call manager. In round k35 the first
 * of them (TLVs 0xa5, 0xa4, 0xa6) was never answered and no NAS request on the shared port was answered after it.
 */

/*
 * Apple's 5G switch (GH #7). Settings > Cellular > Voice & Data sends NAS 0x0033 with Apple TLVs
 * 0xa5 (EnableNr: 0 = 4G, 1 = 5G), 0xa4 (EnableNrUpdateReason), 0xa6 (NrRoamingConfig), which SM8750
 * MPSS ignores. Forward per-subscription via standard Qualcomm NAS 0x0033 carrying TLV 0x11
 * (mode_pref without/with NR5G bit 6, anchored on the modem's observed 0x34 mask and defaulting to
 * K90 MPSS's 0x005c GSM/UMTS/LTE/NR5G) and TLV 0x17 = 0 (power cycle, no persistent NV write).
 * Standard Qualcomm nas_nr5g_disable_mode_type_v01 defines only {0=NONE, 1=SA, 2=NSA}; matching
 * 23G90 QMINetworkRegistrationDriver::setSystemSelectionPreference (0x23e36713c..0x23e367210), omit
 * TLV 0x2e when disabling 5G (bit 6 clear) and send TLV 0x2e = 0 (NONE) when re-enabling 5G.
 * While off, clear bit 6 of any forwarded CommCenter 0x0033 TLV 0x11 and re-apply once after each
 * registration transition (reg == 1) in case subscription activation reloads MPSS defaults.
 * Protected by bb_lock.
 */
#define BB_MODE_DEFAULT                 0x005cu /* K90 MPSS 0x34 baseline: GSM | UMTS | LTE | NR5G */
#define BB_MODE_NR5G_BIT                0x0040u
#define BB_NR_DISABLE_NONE              0u
#define BB_USAGE_TXN_USAGE              1u
#define BB_USAGE_TXN_BIND               2u
#define BB_USAGE_TXN_RAT                3u
static struct {
	bool known, usage_sent;
	uint8_t reg, cs, ps, rat;
} bb_serving[BBQ_NAS_SUBS];
static struct {
	bool want, off, reg_applied;
	uint16_t base_mode;                     /* non-zero: last successful 0x34 mode_pref observed from MPSS */
	uint32_t node, port;
} bb_rat[BBQ_NAS_SUBS];

/* Record MPSS's own mode_pref (TLV 0x11) from successful NAS 0x34 responses so 4G/5G toggles preserve supported RAT bits. */
static void
bb_nas_observe_pref(unsigned sub, const uint8_t *sdu, uint32_t n)
{
	uint32_t vlen = 0;
	const uint8_t *v;

	if (sub >= BBQ_NAS_SUBS || n < BBQ_SDU_HDR || sdu[0] != BBQ_RESPONSE || bbq_rd16(sdu + 3) != 0x34u ||
	    BBQ_SDU_HDR + bbq_rd16(sdu + 5) != n) {
		return;
	}
	v = bbq_tlv(sdu + BBQ_SDU_HDR, bbq_rd16(sdu + 5), 0x02, &vlen);
	if (v == NULL || vlen != 4u || bbq_rd16(v) != 0u || bbq_rd16(v + 2) != 0u) {
		return;
	}
	v = bbq_tlv(sdu + BBQ_SDU_HDR, bbq_rd16(sdu + 5), 0x11, &vlen);
	if (v != NULL && vlen == 2u) {
		uint16_t mode = (uint16_t)bbq_rd16(v);
		if ((mode & ~BB_MODE_NR5G_BIT) != 0u) {
			bb_rat[sub].base_mode = mode;
		}
	}
}

/* Clear NR5G bit 6 (0x40) in TLV 0x11 of a NAS 0x0033 SDU when 5G is off for this subscription. */
static bool
bb_nas_mask_nr5g_mode_pref(uint8_t *sdu, uint32_t n)
{
	if (n < BBQ_SDU_HDR) {
		return false;
	}
	uint32_t tlen = bbq_rd16(sdu + 5);
	if (BBQ_SDU_HDR + tlen != n) {
		return false;
	}
	uint8_t *tlvs = sdu + BBQ_SDU_HDR;
	uint32_t off = 0;
	bool changed = false;
	while (tlen - off >= 3u) {
		uint32_t len = bbq_rd16(tlvs + off + 1);
		if (len > tlen - off - 3u) {
			return false;
		}
		if (tlvs[off] == 0x11u && len >= 2u) {
			uint32_t mode = bbq_rd16(tlvs + off + 3);
			if ((mode & BB_MODE_NR5G_BIT) != 0u) {
				bbq_wr16(tlvs + off + 3, mode & ~BB_MODE_NR5G_BIT);
				changed = true;
			}
		}
		off += 3u + len;
	}
	return changed;
}

/* Whether a request has TLVs and all of them are Apple's. */
static bool
bb_apple_tlvs_only(const uint8_t *tlvs, uint32_t n)
{
	uint32_t i = 0;

	while (n - i >= 3u) {
		uint32_t len = (uint32_t)tlvs[i + 1] | (uint32_t)tlvs[i + 2] << 8;
		if (tlvs[i] < 0xa0u || len > n - i - 3u) {
			return false;
		}
		i += 3u + len;
	}
	return n != 0 && i == n;
}

/*
 * Copy a NAS 0x33 SDU into `out` without Apple's extension TLVs (0xa0 and up).
 * In round daily-k36b a mixed 0x33 (standard TLV 0x31 + Apple TLV 0xa0) stalled the shared NAS port.
 * Returns the rewritten SDU length when at least one Apple TLV was removed and at least one standard
 * TLV remains; returns 0 otherwise (nothing to strip, Apple-only, malformed, or out of room).
 */
static uint32_t
bb_nas_strip_apple_tlvs(const uint8_t *sdu, uint32_t n, uint8_t *out, uint32_t room, uint32_t *stripped_out)
{
	if (n < BBQ_SDU_HDR || room < BBQ_SDU_HDR) {
		return 0;
	}
	uint32_t tlen = bbq_rd16(sdu + 5);
	if (BBQ_SDU_HDR + tlen != n) {
		return 0;
	}
	const uint8_t *tlvs = sdu + BBQ_SDU_HDR;
	uint32_t off = 0, kept = 0, stripped = 0;
	while (tlen - off >= 3u) {
		uint32_t len = bbq_rd16(tlvs + off + 1);
		if (len > tlen - off - 3u) {
			return 0;
		}
		if (tlvs[off] >= 0xa0u) {
			stripped++;
		} else {
			kept += 3u + len;
		}
		off += 3u + len;
	}
	if (off != tlen || stripped == 0 || kept == 0 || BBQ_SDU_HDR + kept > room) {
		return 0;
	}
	memcpy(out, sdu, BBQ_SDU_HDR);
	uint32_t w = BBQ_SDU_HDR;
	for (off = 0; off < tlen;) {
		uint32_t len = bbq_rd16(tlvs + off + 1);
		if (tlvs[off] < 0xa0u) {
			memcpy(out + w, tlvs + off, 3u + len);
			w += 3u + len;
		}
		off += 3u + len;
	}
	bbq_wr16(out + 5, kept);
	if (stripped_out != NULL) {
		*stripped_out = stripped;
	}
	return w;
}

static bool
bb_nas_sub_local(uint32_t channel, struct bbq_result &r, const uint8_t *sdu)
{
	static uint32_t logged, logged_apple, logged_strip;
	uint32_t n, vlen = 0, message = r.len >= BBQ_SDU_HDR ? bbq_rd16(sdu + 3) : 0;
	const uint8_t *v;
	bool apple = false;

	if (r.service != BBQ_SERVICE_NAS || r.slot < 0 || bbq_mux_index(r.service) < 0 || r.len < BBQ_SDU_HDR || sdu[0] != BBQ_REQUEST ||
	    BBQ_SDU_HDR + bbq_rd16(sdu + 5) > r.len) {
		return false;
	}
	struct bbq_client *c = &bb_qmux.client[r.slot];
	uint32_t err = 0;
	if (message == 0x45u && (v = bbq_tlv(sdu + BBQ_SDU_HDR, bbq_rd16(sdu + 5), 0x01, &vlen)) != NULL && vlen >= 1u) {
		c->nas_sub = v[0];
		if (v[0] < BBQ_NAS_SUBS) {
			return false;
		}
	} else if (c->nas_sub >= BBQ_NAS_SUBS) {
		/* Keep unsupported subscriptions (>= BBQ_NAS_SUBS) off SIM 1's shared port. */
		if (message != 0x33u && message != 0x03u) {
			err = BBQ_ERR_NOT_SUPPORTED;
		}
	} else if (message != 0x33u) {
		return false;
	} else {
		unsigned sub = c->nas_sub;
		if ((v = bbq_tlv(sdu + BBQ_SDU_HDR, bbq_rd16(sdu + 5), 0xa5, &vlen)) != NULL && vlen >= 1u &&
		    (v[0] == 0) != bb_rat[sub].off) {
			bb_rat[sub].off = v[0] == 0;
			bb_rat[sub].want = true;
			bb_rat[sub].reg_applied = bb_rat[sub].off && bb_serving[sub].known && bb_serving[sub].reg == 1u;
			bb_rat[sub].node = c->node;
			bb_rat[sub].port = c->port;
			annibale_modem_kick();
		}
		apple = bb_apple_tlvs_only(sdu + BBQ_SDU_HDR, bbq_rd16(sdu + 5));
		if (!apple) {
			uint32_t stripped = 0;
			uint32_t new_len = bb_nas_strip_apple_tlvs(sdu, r.len, bb_out + BBQ_HDR,
			    (uint32_t)(sizeof(bb_out) - BBQ_HDR), &stripped);
			if (new_len != 0) {
				r.len = new_len;
				r.rewritten = 1;
				if (logged_strip++ < 16u) {
					IOLog("annibale-bb: NAS preferences of cid %u (sub %u): stripped %u Apple TLV(s)\n", r.cid, c->nas_sub,
					    stripped);
				}
			}
			if (bb_rat[sub].off) {
				uint8_t *dst = bb_out + BBQ_HDR;
				if (!r.rewritten && r.len <= sizeof(bb_out) - BBQ_HDR) {
					memcpy(dst, sdu, r.len);
				}
				if (r.len <= sizeof(bb_out) - BBQ_HDR && bb_nas_mask_nr5g_mode_pref(dst, r.len)) {
					r.rewritten = 1;
				}
			}
			return false;
		}
	}
	n = bbq_service_message(BBQ_RESPONSE, bbq_rd16(sdu + 1), message, r.service, r.cid, err, NULL, 0, bb_out, sizeof(bb_out));
	if (n != 0) {
		bb_push(channel, bb_out, n);
	}
	if (apple) {
		if (logged_apple++ < 16u) {
			IOLog("annibale-bb: NAS preferences of cid %u (sub %u) with Apple's TLVs only (first 0x%x) answered here\n", r.cid,
			    c->nas_sub, sdu[BBQ_SDU_HDR]);
		}
	} else if (logged++ < 16u) {
		IOLog("annibale-bb: NAS message 0x%x of cid %u (subscription %u) answered here, not sent to the shared port\n", message,
		    r.cid, c->nas_sub);
	}
	return true;
}

/*
 * Requests the modem has not answered. CommCenter gives a QMI request 25 seconds and then resets the baseband ("Reset requested
 * ...: ATCS_TIMEOUT on message for svc=34 client=1 (txid=9 msgid=0x55)"). The MPSS answers most of COEX's Apple message 0x55
 * NOT_SUPPORTED but leaves some unanswered, and on 2026-12-08 that reset the baseband about every 20 seconds (P13 9.22.4). A
 * request still unanswered after BB_ANSWER_SECONDS is answered here NOT_SUPPORTED; its answer, if it comes later, is dropped.
 * Indications and the requests answered here (CTL, Apple's private services, PDC) are not tracked. Under bb_lock.
 */
#define BB_PENDING              128u
#define BB_ANSWER_SECONDS       20u
#define BB_LATE_SECONDS         120u    /* how long an answered-here entry waits for the late answer it drops */

static struct bb_pending {
	uint64_t generation;                    /* the client's when the request left; 0: the entry is free */
	uint64_t due;                           /* answer it here (or, once answered here, forget it) at this time */
	uint32_t slot, dms_epoch;
	uint16_t txn, message;
	uint8_t service, cid;
	bool answered;
} bb_pending[BB_PENDING];
static uint32_t bb_answered_here;

/*
 * A request is about to leave for the modem: tracked until answered, from before the send so that an answer cannot overtake it.
 * With every entry in use, the one due first is given up. NULL for what is not a request.
 */
static struct bb_pending *
bb_pending_add(const bb_tx &tx)
{
	struct bb_pending *e = &bb_pending[0];

	if (tx.len < BBQ_SDU_HDR || tx.data[0] != BBQ_REQUEST) {
		return NULL;
	}
	for (unsigned i = 0; i < BB_PENDING; i++) {
		if (bb_pending[i].generation == 0) {
			e = &bb_pending[i];
			break;
		}
		if (bb_pending[i].due < e->due) {
			e = &bb_pending[i];
		}
	}
	clock_interval_to_deadline(BB_ANSWER_SECONDS, kSecondScale, &e->due);
	e->generation = tx.generation;
	e->slot = tx.slot;
	e->txn = (uint16_t)bbq_rd16(tx.data + 1);
	e->message = (uint16_t)bbq_rd16(tx.data + 3);
	e->service = tx.service;
	e->dms_epoch = tx.dms_epoch;
	if (e->service == BBQ_SERVICE_DMS && e->message == 0x2eu && e->dms_epoch == bb_dms_sets &&
	    bb_dms_mode_tlv(tx.data, tx.len, 0x01u) == bb_dms_mode) {
		bb_dms.server = bb_qmux.client[e->slot].server_generation;
		bb_dms.seen = -1;
	}
	e->cid = tx.cid;
	e->answered = false;
	return e;
}

/* The modem answered client `slot`'s transaction `txn`: true if that request was answered here already, so this answer goes. */
static bool
bb_pending_answered(int slot, const uint8_t *sdu, uint32_t n)
{
	uint32_t txn = bbq_rd16(sdu + 1);
	for (unsigned i = 0; slot >= 0 && i < BB_PENDING; i++) {
		struct bb_pending *e = &bb_pending[i];
		if (e->generation != 0 && e->slot == (uint32_t)slot && e->txn == txn &&
		    e->generation == bb_qmux.client[slot].generation) {
			bool late = e->answered;
			if (!late && e->service == BBQ_SERVICE_DMS && e->dms_epoch == bb_dms_sets &&
			    e->message == bbq_rd16(sdu + 3) && mach_absolute_time() < e->due) {
				bb_dms_reply(e->slot, sdu, n);
			}
			e->generation = 0;
			return late;
		}
	}
	return false;
}

static void
bb_pending_expire(void)
{
	uint64_t now = mach_absolute_time();

	for (unsigned i = 0; i < BB_PENDING; i++) {
		struct bb_pending *e = &bb_pending[i];
		uint32_t n;

		if (e->generation == 0 || now < e->due) {
			continue;
		}
		if (e->answered || !bbq_queued_client_current(&bb_qmux, e->slot, e->generation)) {
			e->generation = 0;
			continue;
		}
		n = bbq_service_message(BBQ_RESPONSE, e->txn, e->message, e->service, e->cid, BBQ_ERR_NOT_SUPPORTED, NULL, 0, bb_out,
		    sizeof(bb_out));
		if (n != 0) {
			bb_push(bb_qmux_channel(bb_qmux.client[e->slot].channel), bb_out, n, (int)e->slot);
		}
		if (bb_answered_here++ < 32u) {
			IOLog("annibale-bb: svc 0x%x msg 0x%x txn %u of cid %u unanswered by the modem for %u s; answered not supported\n",
			    e->service, e->message, e->txn, e->cid, BB_ANSWER_SECONDS);
		}
		e->answered = true;
		clock_interval_to_deadline(BB_LATE_SECONDS, kSecondScale, &e->due);
	}
}

/*
 * NAS serving system (indication 0x24, TLV 0x01: registration state, CS and PS attach, selected network, radio interfaces), logged
 * when it changes. With modem_nas_usage=2 each registration is followed by NAS Set System Selection Preference: usage preference 2
 * (data centric) until the modem power cycles, as the standalone driver does (P13 开机自动激活). A voice-centric modem without IMS
 * voice leaves 5G about 90 seconds after registering; with CommCenter attached that move ends in the MPSS assert of P13 9.22.4.
 * Activating the subscription loads the voice-centric setting again, hence after every registration; the same applies to a 4G-only
 * mode preference requested before registration completes.
 *
 * The request leaves on a QRTR port of its own, a NAS client the modem sees apart from CommCenter's shared one, like the standalone
 * driver's: sent on the shared port, the modem stopped answering CommCenter's NAS requests after it (round k24, P13 9.22.5).
 */
static uint32_t bb_usage_arg, bb_serving_changes, bb_usage_requests, bb_wds_selftest_arg;
static struct {
	bool want, close;                       /* bb_lock: a request to send, the port to close (the MPSS stopped) */
	uint32_t node, port;                    /* the NAS server */
} bb_usage[BBQ_NAS_SUBS];
static struct annibale_qrtr_port *bb_usage_port[BBQ_NAS_SUBS];    /* the worker thread's only */
static bool bb_usage_bound[BBQ_NAS_SUBS];                         /* worker thread: secondary port bound via 0x45 */

/* Whether policy work (usage preference, 4G/5G mode preference, or reset close) needs the worker now (bb_lock held). */
static bool
bb_policy_pending(void)
{
	for (unsigned sub = 0; sub < BBQ_NAS_SUBS; sub++) {
		if (bb_usage[sub].want || bb_usage[sub].close || bb_rat[sub].want) {
			return true;
		}
	}
	return bb_dms_pending();
}

static void
bb_nas_serving(unsigned sub, int slot, const uint8_t *sdu, uint32_t n)
{
	uint32_t vlen = 0;
	const uint8_t *v;
	bool kick = false;

	if (sub >= BBQ_NAS_SUBS || slot < 0 || n < BBQ_SDU_HDR || sdu[0] != BBQ_INDICATION || bbq_rd16(sdu + 3) != 0x24u ||
	    BBQ_SDU_HDR + bbq_rd16(sdu + 5) > n || (v = bbq_tlv(sdu + BBQ_SDU_HDR, bbq_rd16(sdu + 5), 0x01, &vlen)) == NULL || vlen < 5u) {
		return;
	}
	uint8_t rat = vlen > 5u && v[4] != 0 ? v[5] : 0;
	auto &sv = bb_serving[sub];
	if (!sv.known || v[0] != sv.reg || v[1] != sv.cs || v[2] != sv.ps || rat != sv.rat) {
		IOLog("annibale-bb: NAS serving system sub %u: registration %u, CS %u, PS %u, radio %u\n", sub, v[0], v[1], v[2], rat);
		bb_serving_changes++;
		sv.known = true;
		sv.reg = v[0];
		sv.cs = v[1];
		sv.ps = v[2];
		sv.rat = rat;
	}
	if (v[0] != 1u) {
		sv.usage_sent = false;
		bb_rat[sub].reg_applied = false;
		return;
	}
	if (bb_usage_arg == 2u && !sv.usage_sent) {
		sv.usage_sent = true;
		bb_usage[sub].want = true;
		bb_usage[sub].node = bb_qmux.client[slot].node;
		bb_usage[sub].port = bb_qmux.client[slot].port;
		kick = true;
	}
	if (bb_rat[sub].off && !bb_rat[sub].reg_applied) {
		bb_rat[sub].reg_applied = true;
		bb_rat[sub].want = true;
		bb_rat[sub].node = bb_qmux.client[slot].node;
		bb_rat[sub].port = bb_qmux.client[slot].port;
		kick = true;
	}
	if (kick) {
		annibale_modem_kick();
	}
}

static void
bb_qrtr_usage_receive(void *context, uint32_t, uint32_t, const void *data, size_t length)
{
	unsigned sub = (unsigned)(uintptr_t)context;
	const uint8_t *sdu = static_cast<const uint8_t *>(data);
	uint32_t vlen = 0;
	const uint8_t *v;

	if (length < BBQ_SDU_HDR || sdu[0] != BBQ_RESPONSE || BBQ_SDU_HDR + bbq_rd16(sdu + 5) > length) {
		return;
	}
	uint16_t msg = (uint16_t)bbq_rd16(sdu + 3);
	if (msg != 0x33u && msg != 0x45u) {
		return;
	}
	v = bbq_tlv(sdu + BBQ_SDU_HDR, bbq_rd16(sdu + 5), 0x02, &vlen);
	uint32_t err = v != NULL && vlen == 4u ? bbq_rd16(v + 2) : 0xffffu;
	if (msg == 0x45u) {
		if (err != 0) {
			if (sub < BBQ_NAS_SUBS) {
				bb_usage_bound[sub] = false;
			}
			IOLog("annibale-bb: NAS usage bind sub %u answer: error %u\n", sub, err);
		}
		return;
	}
	IOLog("annibale-bb: NAS %s preference sub %u answer: error %u\n",
	    bbq_rd16(sdu + 1) == BB_USAGE_TXN_RAT ? "mode" : "usage", sub, err);
}

/* The worker thread, bb_lock not held: per-subscription usage and 5G/4G mode preference requests on dedicated ports. */
static void
bb_usage_poll(void)
{
	/* Change Duration 0 (until power cycle), Usage Preference 2 */
	static const uint8_t req[] = { BBQ_REQUEST, BB_USAGE_TXN_USAGE, 0, 0x33, 0, 11, 0, 0x17, 1, 0, 0, 0x21, 4, 0, 2, 0, 0, 0 };
	/* Mode Preference (TLV 0x11, 2B) + Change Duration 0 (TLV 0x17, 1B) [+ NRDisableMode=0 (TLV 0x2e, 4B) for 5G] */
	uint8_t mode[] = {
		BBQ_REQUEST, BB_USAGE_TXN_RAT, 0, 0x33, 0, 16, 0,
		0x11, 2, 0, 0, 0,
		0x17, 1, 0, 0,
		0x2e, 4, 0, 0, 0, 0, 0,
	};

	for (unsigned sub = 0; sub < BBQ_NAS_SUBS; sub++) {
		bool want, close, rat, rat_off;
		uint16_t rat_base;
		uint32_t node, to, rat_node, rat_to;
		int error;

		IOLockLock(bb_lock);
		want = bb_usage[sub].want;
		close = bb_usage[sub].close;
		node = bb_usage[sub].node;
		to = bb_usage[sub].port;
		rat = bb_rat[sub].want;
		rat_off = bb_rat[sub].off;
		rat_base = bb_rat[sub].base_mode;
		rat_node = bb_rat[sub].node;
		rat_to = bb_rat[sub].port;
		bb_usage[sub].want = bb_usage[sub].close = bb_rat[sub].want = false;
		IOLockUnlock(bb_lock);
		if (close && bb_usage_port[sub] != NULL) {
			annibale_qrtr.close(bb_usage_port[sub]);
			bb_usage_port[sub] = NULL;
			bb_usage_bound[sub] = false;
		}
		if (!want && !rat) {
			continue;
		}
		if (bb_usage_port[sub] == NULL) {
			bb_usage_port[sub] = annibale_qrtr.open(bb_qrtr_usage_receive, NULL, (void *)(uintptr_t)sub);
			bb_usage_bound[sub] = false;
		}
		uint32_t bind_node = want ? node : rat_node;
		uint32_t bind_to = want ? to : rat_to;
		if (bb_usage_port[sub] == NULL) {
			error = ENOSPC;
		} else {
			error = 0;
			if (sub != 0 && !bb_usage_bound[sub]) {
				uint8_t bind[] = { BBQ_REQUEST, BB_USAGE_TXN_BIND, 0, 0x45, 0, 4, 0, 0x01, 1, 0, (uint8_t)sub };
				error = annibale_qrtr.send(bb_usage_port[sub], bind_node, bind_to, bind, sizeof(bind));
				if (error == 0) {
					bb_usage_bound[sub] = true;
				}
			}
		}
		if (want) {
			int uerr = error == 0 ? annibale_qrtr.send(bb_usage_port[sub], node, to, req, sizeof(req)) : error;
			if (uerr == EAGAIN) {
				IOLockLock(bb_lock);
				bb_usage[sub].want = true;
				IOLockUnlock(bb_lock);
			} else {
				bb_usage_requests += uerr == 0;
				IOLog("annibale-bb: NAS usage preference sub %u data centric until the modem power cycles: sent to %u:%u, error %d\n",
				    sub, node, to, uerr);
			}
		}
		if (rat) {
			uint16_t base = rat_base != 0u ? rat_base : BB_MODE_DEFAULT;
			uint16_t mode_val = rat_off ? (uint16_t)(base & ~BB_MODE_NR5G_BIT) : (uint16_t)(base | BB_MODE_NR5G_BIT);
			if (mode_val == 0u) {
				mode_val = (uint16_t)(BB_MODE_DEFAULT & ~BB_MODE_NR5G_BIT);
			}
			uint32_t mlen = rat_off ? (BBQ_SDU_HDR + 9u) : (BBQ_SDU_HDR + 16u);
			bbq_wr16(mode + 5, mlen - BBQ_SDU_HDR);
			bbq_wr16(mode + 10, mode_val);
			bbq_wr32(mode + 19, BB_NR_DISABLE_NONE);
			int rerr = error == 0 ? annibale_qrtr.send(bb_usage_port[sub], rat_node, rat_to, mode, mlen) : error;
			if (rerr == EAGAIN) {
				IOLockLock(bb_lock);
				bb_rat[sub].want = true;
				IOLockUnlock(bb_lock);
			} else {
				IOLog("annibale-bb: NAS mode preference sub %u %s 5G (0x%04x%s): sent to %u:%u, error %d\n",
				    sub, rat_off ? "without" : "with", mode_val, rat_off ? "" : " +0x2e=0", rat_node, rat_to, rerr);
			}
		}
	}
}
