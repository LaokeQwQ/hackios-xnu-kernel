/* ---- the station: block ack -------------------------------------------------------------------------- */

/*
 * The access point's requests to send us frames in aggregates (A-MPDU) for a traffic class, and to
 * stop doing so, as mac80211 handles them (net/mac80211/agg-rx.c): the driver told (its
 * ampdu_action, which sets up the firmware's reorder queue for the class), then the answer, ADDBA
 * response, with the window size the driver can take. Without this every frame goes on its own
 * and the link carries about a third of what it could. On the driver's work queue: the driver's
 * call sends WMI commands, which the thread that brought the request must be free to see answered.
 */
static void
ba_handle(struct work_struct *work)
{
	struct lx_radio *radio = __containerof(work, struct lx_radio, ba_work);
	struct ieee80211_hw *hw = &radio->hw;

	for (unsigned tid = 0; tid < 8; tid++) {
		struct ieee80211_ampdu_params params = { .sta = radio->sta, .tid = (uint8_t)tid };
		struct sk_buff *skb;
		uint8_t *frame;
		bool asked, start;
		uint8_t token;
		uint16_t size;
		int ret = 0;

		lx_os_lock();
		asked = (radio->ba_asked & 1u << tid) != 0;
		radio->ba_asked &= (uint8_t)~(1u << tid);
		start = radio->ba[tid].start;
		token = radio->ba[tid].token;
		size = radio->ba[tid].size;
		params.ssn = radio->ba[tid].ssn;
		params.timeout = radio->ba[tid].timeout;
		params.amsdu = radio->ba[tid].amsdu;
		params.buf_size = size == 0 || size > hw->max_rx_aggregation_subframes ? hw->max_rx_aggregation_subframes : size;
		lx_os_unlock();
		if (!asked || radio->sta == NULL || radio->reached < IEEE80211_STA_ASSOC) {
			continue;
		}
		mutex_lock(&hw->wiphy->mtx);
		if (radio->ba[tid].active) {			/* a new request for a class that has one: the old one goes first */
			params.action = IEEE80211_AMPDU_RX_STOP;
			radio->ops->ampdu_action(hw, radio->vif, &params);
			radio->ba[tid].active = false;
		}
		if (start) {
			params.action = IEEE80211_AMPDU_RX_START;
			ret = radio->ops->ampdu_action(hw, radio->vif, &params);
			radio->ba[tid].active = ret == 0;
		}
		mutex_unlock(&hw->wiphy->mtx);
		if (!start) {
			continue;
		}
		radio->ba_sessions += ret == 0;
		radio->ba_refused += ret != 0;
		lx_tell("lx: BLOCK ACK for traffic class %u: the access point asks to send aggregates of up to %u frames; the driver "
		    "takes %u: %d\n", tid, size, params.buf_size, ret);
		if ((skb = lx_frame_new(radio, 24 + 9, &frame)) == NULL) {
			continue;
		}
		frame = lx_management(radio, frame, 0xd0);
		frame[0] = 3;				/* block ack */
		frame[1] = 1;				/* ADDBA response */
		frame[2] = token;
		frame[3] = ret == 0 ? 0 : 37;		/* success, or "the request has been declined" */
		frame[4] = 0;
		{
			unsigned answer = (params.amsdu ? 1u : 0u) | 2u | tid << 2 | (unsigned)params.buf_size << 6;

			frame[5] = (uint8_t)answer;
			frame[6] = (uint8_t)(answer >> 8);
		}
		frame[7] = (uint8_t)params.timeout;
		frame[8] = (uint8_t)(params.timeout >> 8);
		lx_frame_send(radio, skb);
	}
}
