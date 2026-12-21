/* ---- Skywalk kernel-pipe nexus (com.apple.uart.sk.bluetooth) -------------------------------- */

static uuid_t btsk_dom_uuid, btsk_prov_uuid, btsk_nx_uuid;
static nexus_controller_t btsk_ncd;
static kern_pbufpool_t btsk_rx_pp;
static kern_channel_t btsk_active_ch;
static kern_channel_t btsk_pending_ch;
static kern_pbufpool_t btsk_pending_pp;
/* Protected by bt_ring_lock. Only the pump issues notifications. */
static kern_channel_t btsk_notifying_ch;
static uint32_t btsk_tx_inflight;
static errno_t btsk_tx_retry; /* A pre-send stall belongs only to the active channel. */
static uint64_t btsk_tx_deadline;
static uint32_t btsk_tx_delay_ms;
static uint64_t btsk_session;
static kern_channel_ring_t btsk_txring, btsk_rxring;
static kern_channel_ring_t btsk_pending_tx, btsk_pending_rx;
static uint64_t btsk_bufsz;
static bool btsk_up;
static uint32_t btsk_said;

#define BTSK_SAY(...) do { if (btsk_said++ < 40) bt_say("btsk: " __VA_ARGS__); } while (0)

static errno_t bt_ios_put(const uint8_t *p, uint32_t n);
static uint32_t bt_ring_peek(uint8_t *p, uint32_t most);

static errno_t
btsk_dom_init(kern_nexus_domain_provider_t domprov __unused)
{
	return 0;
}

static void
btsk_dom_fini(kern_nexus_domain_provider_t domprov __unused)
{
}

static errno_t
btsk_pre_connect(kern_nexus_provider_t nxprov __unused, proc_t p __unused, kern_nexus_t nexus,
    nexus_port_t port, kern_channel_t channel, void **ch_ctx)
{
	if (!__atomic_load_n(&bt_serving, __ATOMIC_ACQUIRE)) {
		*ch_ctx = NULL;
		return ENXIO;
	}
	kern_pbufpool_t tx_pp = NULL, rx_pp = NULL;
	errno_t error = kern_nexus_get_pbufpool(nexus, &tx_pp, &rx_pp);

	if (error == 0) {
		lck_mtx_lock(bt_ring_lock);
		if (btsk_pending_ch != NULL && btsk_pending_ch != channel) {
			error = EBUSY;
		} else if (channel != btsk_active_ch || !btsk_up) {
			btsk_pending_ch = channel;
			btsk_pending_pp = rx_pp;
		}
		lck_mtx_unlock(bt_ring_lock);
	}
	*ch_ctx = NULL;
	BTSK_SAY("bluetoothd opens a channel (port %u): pools %d\n", port, error);
	return error;
}

static errno_t
btsk_connected(kern_nexus_provider_t nxprov __unused, kern_nexus_t nexus __unused, kern_channel_t channel)
{
	lck_mtx_lock(bt_ring_lock);
	if (btsk_up && channel == btsk_active_ch) {
		lck_mtx_unlock(bt_ring_lock);
		return 0;
	}
	if (channel != btsk_pending_ch || btsk_pending_pp == NULL || !btsk_pending_tx || !btsk_pending_rx) {
		lck_mtx_unlock(bt_ring_lock);
		return ENXIO;
	}
	/* A different channel can be in bt_ios_put() without the ring lock.
	 * Close admission first; finish that slot before changing sessions.
	 * msleep drops the mutex while the writer completes. */
	btsk_up = false;
	while (btsk_tx_inflight != 0) {
		(void)msleep(&btsk_tx_inflight, bt_ring_lock, 0, "btsktx", NULL);
	}
	if (btsk_session != 0) {
		/* A prior sync can end mid-event. Never give its tail to a new H4 parser.
		 * Keep the UART parser state until the staged frame is fully drained. */
		bt_ring_out = bt_ring_in;
		bt_discard_partial = bt_ring_staged != bt_ring_in;
	}
	btsk_tx_retry = 0;
	btsk_tx_deadline = 0;
	btsk_tx_delay_ms = 0;
	btsk_session++;
	btsk_active_ch = channel;
	btsk_rx_pp = btsk_pending_pp;
	btsk_txring = btsk_pending_tx;
	btsk_rxring = btsk_pending_rx;
	btsk_pending_tx = btsk_pending_rx = NULL;
	btsk_pending_ch = NULL;
	btsk_pending_pp = NULL;
	btsk_up = true;
	lck_mtx_unlock(bt_ring_lock);
	BTSK_SAY("channel is connected: the H4 stream runs through it\n");
	return 0;
}

static void
btsk_pre_disconnect(kern_nexus_provider_t nxprov __unused, kern_nexus_t nexus __unused, kern_channel_t channel)
{
	lck_mtx_lock(bt_ring_lock);
	if (channel == btsk_active_ch) {
		btsk_up = false;
		btsk_tx_retry = 0;
	}
	/* Skywalk serializes sync and teardown on this channel, but the
	 * pump runs separately. The active channel may already be its
	 * successor: drain only the notification owned by this channel. */
	while (btsk_notifying_ch == channel) {
		(void)msleep(&btsk_notifying_ch, bt_ring_lock, 0, "btskkick", NULL);
	}
	lck_mtx_unlock(bt_ring_lock);
}

static void
btsk_disconnected(kern_nexus_provider_t nxprov __unused, kern_nexus_t nexus __unused, kern_channel_t channel)
{
	lck_mtx_lock(bt_ring_lock);
	if (channel == btsk_pending_ch) {
		btsk_pending_ch = NULL;
		btsk_pending_pp = NULL;
		btsk_pending_tx = btsk_pending_rx = NULL;
	}
	if (channel == btsk_active_ch) {
		btsk_up = false;
		btsk_rx_pp = NULL;
		btsk_active_ch = NULL;
		btsk_txring = btsk_rxring = NULL;
	}
	lck_mtx_unlock(bt_ring_lock);
	BTSK_SAY("channel is closed\n");
}

static errno_t
btsk_ring_init(kern_nexus_provider_t nxprov __unused, kern_nexus_t nexus __unused, kern_channel_t channel,
    kern_channel_ring_t ring, boolean_t is_tx_ring, void **ring_ctx)
{
	*ring_ctx = NULL;
	lck_mtx_lock(bt_ring_lock);
	if (channel != btsk_pending_ch) {
		lck_mtx_unlock(bt_ring_lock);
		return ENXIO;
	}
	if (is_tx_ring) {
		btsk_pending_tx = ring;
	} else {
		btsk_pending_rx = ring;
	}
	lck_mtx_unlock(bt_ring_lock);
	return 0;
}

static void
btsk_ring_fini(kern_nexus_provider_t nxprov __unused, kern_nexus_t nexus __unused, kern_channel_ring_t ring)
{
	lck_mtx_lock(bt_ring_lock);
	if (ring == btsk_txring) {
		btsk_tx_retry = 0;
		btsk_txring = NULL;
	} else if (ring == btsk_rxring) {
		btsk_rxring = NULL;
	} else if (ring == btsk_pending_tx) {
		btsk_pending_tx = NULL;
	} else if (ring == btsk_pending_rx) {
		btsk_pending_rx = NULL;
	}
	lck_mtx_unlock(bt_ring_lock);
}

static errno_t
btsk_slot_init(kern_nexus_provider_t nxprov __unused, kern_nexus_t nexus __unused, kern_channel_ring_t ring __unused,
    channel_slot_t slot __unused, uint32_t slot_id __unused, struct kern_slot_prop **slot_prop_addr, void **pslot_ctx)
{
	*slot_prop_addr = NULL;
	*pslot_ctx = NULL;
	return 0;
}

static void
btsk_slot_fini(kern_nexus_provider_t nxprov __unused, kern_nexus_t nexus __unused, kern_channel_ring_t ring __unused,
    channel_slot_t slot __unused, uint32_t slot_id __unused)
{
}

/* bt_ring_lock held. Both direct sync and pump notification must
 * honor the same predicate. A deadline is checked on the existing pump
 * cadence, without a second timer. Clock and space stalls are event-driven. */
static bool
btsk_retry_ready(void)
{
	switch (btsk_tx_retry) {
	case EAGAIN:
		return mach_absolute_time() >= btsk_tx_deadline;
	case EBUSY:
		return bt_baud_owner == BAUD_IDLE;
	case ENOBUFS:
		/* The largest local reply is 16 bytes. */
		return BT_RING - (bt_ring_staged - bt_ring_out) >= 16;
	default:
		return true;
	}
}

static errno_t
btsk_sync_tx(kern_nexus_provider_t nxprov __unused, kern_nexus_t nexus __unused, kern_channel_ring_t ring,
    uint32_t flags __unused)
{
	kern_channel_slot_t ts, last = NULL;
	errno_t error = 0;

	lck_mtx_lock(bt_ring_lock);
	bool active = btsk_up && ring == btsk_txring;
	if (active) {
		if (btsk_tx_retry && !btsk_retry_ready()) {
			lck_mtx_unlock(bt_ring_lock);
			return 0;
		}
		btsk_tx_retry = 0;
	}
	uint64_t session = btsk_session;
	lck_mtx_unlock(bt_ring_lock);
	if (!active) {
		return ENXIO;
	}
	for (ts = kern_channel_get_next_slot(ring, NULL, NULL); ts != NULL; ts = kern_channel_get_next_slot(ring, ts, NULL)) {
		lck_mtx_lock(bt_ring_lock);
		if (!btsk_up || session != btsk_session || ring != btsk_txring) {
			lck_mtx_unlock(bt_ring_lock);
			/* Finalize an accepted prefix; never send a stale suffix. */
			error = last != NULL ? 0 : ENXIO;
			break;
		}
		btsk_tx_inflight++;
		lck_mtx_unlock(bt_ring_lock);

		kern_packet_t ph = kern_channel_slot_get_packet(ring, ts);
		kern_buflet_t buf = ph != 0 ? kern_packet_get_next_buflet(ph, NULL) : NULL;

		if (buf != NULL) {
			uint8_t *base = kern_buflet_get_data_address(buf);
			uint32_t len = kern_buflet_get_data_length(buf), off = kern_buflet_get_data_offset(buf);

			if (base != NULL && len != 0) {
				error = bt_ios_put(base + off, len);
			}
		}
		lck_mtx_lock(bt_ring_lock);
		/* No bytes from this slot were accepted. A nonzero sync return
		 * would report a channel error and lose the accepted prefix.
		 * The pump, never this callback, notifies TX after backpressure. */
		bool retry = error == EAGAIN || error == EBUSY || error == ENOBUFS;
		if (btsk_up && session == btsk_session && ring == btsk_txring) {
			btsk_tx_retry = retry ? error : 0;
			if (error == EAGAIN) {
				/* A failed pre-send wake must not immediately retry on
				 * every coalesced interrupt or client poll. */
				uint32_t next = btsk_tx_delay_ms ? 2 * btsk_tx_delay_ms : 20;
				btsk_tx_delay_ms = MIN(next, 160u);
				clock_interval_to_deadline(btsk_tx_delay_ms, NSEC_PER_MSEC, &btsk_tx_deadline);
			} else {
				btsk_tx_delay_ms = 0;
				btsk_tx_deadline = 0;
			}
		}
		if (--btsk_tx_inflight == 0 && !btsk_up) {
			wakeup(&btsk_tx_inflight);
		}
		lck_mtx_unlock(bt_ring_lock);
		if (retry) {
			error = 0;
			break;
		}
		if (error) {
			/* A timed-out UART transfer may already have sent a prefix. */
			if (error == EIO || error == ETIMEDOUT || error == EINVAL) {
				last = ts;
			}
			break;
		}
		last = ts;
	}
	if (last != NULL) {
		kern_channel_advance_slot(ring, last);
	}
	return error;
}

static errno_t
btsk_sync_rx(kern_nexus_provider_t nxprov __unused, kern_nexus_t nexus __unused, kern_channel_ring_t ring,
    uint32_t flags __unused)
{
	kern_channel_slot_t rs, last = NULL;

	lck_mtx_lock(bt_ring_lock);
	uint64_t session = btsk_session;
	kern_pbufpool_t pool = btsk_up && ring == btsk_rxring ? btsk_rx_pp : NULL;
	bool readable = bt_ring_in != bt_ring_out;
	lck_mtx_unlock(bt_ring_lock);
	if (pool == NULL) {
		return 0;
	}
	(void)kern_channel_reclaim(ring);
	/* Return consumed slots even on an empty sync. Stop allocating once
	 * the last published byte has been attached. An IRQ or local reply
	 * that races this snapshot schedules a fresh pump notification. */
	for (rs = readable ? kern_channel_get_next_slot(ring, NULL, NULL) : NULL;
	    rs != NULL; rs = kern_channel_get_next_slot(ring, rs, NULL)) {
		kern_packet_t ph = 0;
		kern_buflet_t buf;
		uint8_t *base;
		uint32_t n, room;

		if (kern_pbufpool_alloc_nosleep(pool, 1, &ph) != 0 || ph == 0) {
			break;
		}
		buf = kern_packet_get_next_buflet(ph, NULL);
		base = buf != NULL ? kern_buflet_get_data_address(buf) : NULL;
		room = (uint32_t)MIN(btsk_bufsz, 1024ull);
		lck_mtx_lock(bt_ring_lock);
		bool active = btsk_up && session == btsk_session && ring == btsk_rxring;
		n = base != NULL && active ? bt_ring_peek(base, room) : 0;
		if (n == 0 || kern_buflet_set_data_offset(buf, 0) != 0 ||
		    kern_buflet_set_data_length(buf, (uint16_t)n) != 0 ||
		    kern_packet_finalize(ph) != 0 || kern_channel_slot_attach_packet(ring, rs, ph) != 0) {
			lck_mtx_unlock(bt_ring_lock);
			kern_pbufpool_free(pool, ph);
			break;
		}
		bt_ring_out += n;
		readable = bt_ring_in != bt_ring_out;
		lck_mtx_unlock(bt_ring_lock);
		last = rs;
		if (!readable) {
			break;
		}
	}
	if (last != NULL) {
		kern_channel_advance_slot(ring, last);
	}
	return 0;
}

static void
btsk_notify(bool tx)
{
	lck_mtx_lock(bt_ring_lock);
	kern_channel_ring_t ring = tx ? btsk_txring : btsk_rxring;
	if (!btsk_up || ring == NULL || btsk_active_ch == NULL || btsk_notifying_ch != NULL) {
		lck_mtx_unlock(bt_ring_lock);
		return;
	}
	if (tx) {
		if (!btsk_tx_retry || btsk_tx_inflight || !btsk_retry_ready()) {
			lck_mtx_unlock(bt_ring_lock);
			return;
		}
		btsk_tx_retry = 0;
	}
	btsk_notifying_ch = btsk_active_ch;
	lck_mtx_unlock(bt_ring_lock);

	kern_channel_notify(ring, 0);

	lck_mtx_lock(bt_ring_lock);
	bool closing = !btsk_up || btsk_notifying_ch != btsk_active_ch;
	btsk_notifying_ch = NULL;
	if (closing) {
		wakeup(&btsk_notifying_ch);
	}
	lck_mtx_unlock(bt_ring_lock);
}

static void
btsk_kick(void)
{
	btsk_notify(false);
}

static void
btsk_kick_tx(void)
{
	btsk_notify(true);
}

static bool
btsk_uuid(uint8_t uuid[16])
{
	if (uuid_is_null(btsk_nx_uuid)) {
		return false;
	}
	memcpy(uuid, btsk_nx_uuid, 16);
	return true;
}

static void
btsk_start(void)
{
	nexus_attr_t nxa = NULL;
	errno_t error;
	uuid_string_t text;

	struct kern_nexus_domain_provider_init dom_init = {
		.nxdpi_version = KERN_NEXUS_DOMAIN_PROVIDER_CURRENT_VERSION,
		.nxdpi_flags = 0,
		.nxdpi_init = btsk_dom_init,
		.nxdpi_fini = btsk_dom_fini,
	};
	struct kern_nexus_provider_init prov_init = {
		.nxpi_version = KERN_NEXUS_DOMAIN_PROVIDER_CURRENT_VERSION,
		.nxpi_flags = NXPIF_VIRTUAL_DEVICE,
		.nxpi_pre_connect = btsk_pre_connect,
		.nxpi_connected = btsk_connected,
		.nxpi_pre_disconnect = btsk_pre_disconnect,
		.nxpi_disconnected = btsk_disconnected,
		.nxpi_ring_init = btsk_ring_init,
		.nxpi_ring_fini = btsk_ring_fini,
		.nxpi_slot_init = btsk_slot_init,
		.nxpi_slot_fini = btsk_slot_fini,
		.nxpi_sync_tx = btsk_sync_tx,
		.nxpi_sync_rx = btsk_sync_rx,
		.nxpi_tx_doorbell = NULL,
	};
	struct kern_nexus_init nx_init = {
		.nxi_version = KERN_NEXUS_CURRENT_VERSION,
		.nxi_flags = 0,
		.nxi_tx_pbufpool = NULL,
		.nxi_rx_pbufpool = NULL,
	};

	if (!uuid_is_null(btsk_nx_uuid)) {
		return;
	}
	error = kern_nexus_register_domain_provider(NEXUS_TYPE_KERNEL_PIPE, (const uint8_t *)"com.apple.uart.sk.bluetooth",
	    &dom_init, sizeof(dom_init), &btsk_dom_uuid);
	if (error == 0) {
		error = kern_nexus_controller_create(&btsk_ncd);
	}
	if (error == 0) {
		error = kern_nexus_attr_create(&nxa);
	}
	if (error == 0) {
		error = kern_nexus_attr_set(nxa, NEXUS_ATTR_ANONYMOUS, 1);
	}
	if (error == 0) {
		error = kern_nexus_controller_register_provider(btsk_ncd, btsk_dom_uuid,
		    (const uint8_t *)"com.apple.nexus.uart.sk.bluetooth", &prov_init, sizeof(prov_init), nxa, &btsk_prov_uuid);
	}
	if (error == 0) {
		(void)kern_nexus_controller_read_provider_attr(btsk_ncd, btsk_prov_uuid, nxa);
		(void)kern_nexus_attr_get(nxa, NEXUS_ATTR_SLOT_BUF_SIZE, &btsk_bufsz);
		error = kern_nexus_controller_alloc_provider_instance(btsk_ncd, btsk_prov_uuid, NULL, NULL, &btsk_nx_uuid,
		    &nx_init);
	}
	if (nxa != NULL) {
		kern_nexus_attr_destroy(nxa);
	}
	uuid_unparse_upper(btsk_nx_uuid, text);
	bt_say("btsk: the Bluetooth UART's nexus: %s (error %d), buffers of %llu bytes\n", error == 0 ? text : "NONE", error,
	    btsk_bufsz);
}
