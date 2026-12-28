#include "annibale_bt_session_handoff.h"

static kern_channel_t btsk_pending_ch;
static kern_pbufpool_t btsk_pending_pp;
static uint64_t btsk_tx_slots, btsk_rx_slots;
static uint32_t btsk_session, btsk_busy;
static bool btsk_closing;
static struct bt_handoff_state bt_handoff;
static uint32_t bt_spec_requested[3];

struct bt_termios64 {
	uint64_t iflag, oflag, cflag, lflag;
	uint8_t cc[20];
	uint32_t pad;
	uint64_t ispeed, ospeed;
};

#define BT_SKY_UUID_GET        0x40105412u
#define BT_SKY_ACTUAL_GET      0x400c5413u
#define BT_SKY_CHANNEL_SPEC    0x800c5414u
#define BT_TERMIOS_GET         0x40487413u
#define BT_TERMIOS_SET         0x80487414u
#define BT_TERMIOS_CFLAGS      0x38b00u
#define BT_TERMIOS_COMPAT_BAUD 2400000u

static bool bt_sk_enter(kern_channel_ring_t ring, bool tx);
static void bt_sk_leave(void);
static void bt_sk_kick(void);
static bool btsk_uuid(uint8_t uuid[16]);

static bool
bt_sk_enter(kern_channel_ring_t ring, bool tx)
{
	bool entered = false;

	lck_mtx_lock(bt_ring_lock);
	if (ring != NULL && btsk_up && !btsk_closing && btsk_active_ch != NULL &&
	    ring == (tx ? btsk_txring : btsk_rxring)) {
		btsk_busy++;
		entered = true;
	}
	lck_mtx_unlock(bt_ring_lock);
	return entered;
}

static void
bt_sk_leave(void)
{
	lck_mtx_lock(bt_ring_lock);
	if (btsk_busy != 0) {
		btsk_busy--;
	}
	if (btsk_busy == 0) {
		wakeup(&btsk_busy);
	}
	lck_mtx_unlock(bt_ring_lock);
}

static void
bt_sk_kick(void)
{
	kern_channel_ring_t ring = NULL;

	lck_mtx_lock(bt_ring_lock);
	if (btsk_up && !btsk_closing && btsk_rxring != NULL) {
		ring = btsk_rxring;
		btsk_busy++;
	}
	lck_mtx_unlock(bt_ring_lock);
	if (ring == NULL) {
		return;
	}
	(void)kern_channel_notify(ring, 0);
	lck_mtx_lock(bt_ring_lock);
	btsk_busy--;
	if (btsk_busy == 0) {
		wakeup(&btsk_busy);
	}
	lck_mtx_unlock(bt_ring_lock);
}

/* Same lifetime guarantee as RX. Do not notify from a Skywalk TX callback. */
static void
btsk_kick_tx(void)
{
	kern_channel_ring_t ring = NULL;
	uint64_t next = 0;

	lck_mtx_lock(bt_ring_lock);
	if (!btsk_closing && btsk_tx_due_locked(&next)) {
		ring = btsk_txring;
		btsk_tx_retry = 0;
		btsk_busy++;
	}
	lck_mtx_unlock(bt_ring_lock);
	if (ring != NULL) {
		(void)kern_channel_notify(ring, 0);
		bt_sk_leave();
	}
}

static errno_t
bt_sk_pre_connect(kern_nexus_t nexus, nexus_port_t port, kern_channel_t channel, void **ch_ctx)
{
	kern_pbufpool_t tx_pp = NULL, rx_pp = NULL;
	uint64_t deadline = 0;
	errno_t error = 0;

	*ch_ctx = NULL;
	if (!__atomic_load_n(&bt_serving, __ATOMIC_ACQUIRE)) {
		return ENXIO;
	}
	error = kern_nexus_get_pbufpool(nexus, &tx_pp, &rx_pp);
	if (error != 0) {
		BTSK_SAY("bluetoothd opens a channel (port %u): pbufpool %d\n", port, error);
		return error;
	}
	if (channel == NULL || rx_pp == NULL) {
		return ENXIO;
	}
	clock_interval_to_deadline(BT_SK_TEARDOWN_WAIT_MS, NSEC_PER_MSEC, &deadline);
	lck_mtx_lock(bt_ring_lock);
	for (;;) {
		enum bt_handoff_action act = bt_handoff_pre_connect_decide(&bt_handoff,
		    __atomic_load_n(&bt_serving, __ATOMIC_ACQUIRE) != 0);

		if (act == BT_HANDOFF_ENXIO) {
			error = ENXIO;
			break;
		}
		if (act == BT_HANDOFF_EBUSY) {
			error = EBUSY;
			break;
		}
		if (act == BT_HANDOFF_ADMIT) {
			btsk_pending_ch = channel;
			btsk_pending_pp = rx_pp;
			bt_handoff_mark_pending(&bt_handoff);
			error = 0;
			break;
		}
		if (mach_absolute_time() >= deadline) {
			error = EBUSY;
			break;
		}
		struct timespec ts = { 0, BT_SK_TEARDOWN_POLL_STEP_MS * NSEC_PER_MSEC };
		int werr = msleep(&btsk_active_ch, bt_ring_lock, PZERO | PCATCH, "btskhandoff", &ts);
		if (werr == EINTR || werr == ERESTART) {
			error = EINTR;
			break;
		}
	}
	lck_mtx_unlock(bt_ring_lock);
	BTSK_SAY("bluetoothd opens a channel (port %u): pending %d\n", port, error);
	return error;
}

static errno_t
bt_sk_connected(kern_channel_t channel)
{
	errno_t error = 0;

	lck_mtx_lock(bt_ring_lock);
	if (channel == NULL || btsk_pending_ch != channel || btsk_pending_pp == NULL) {
		error = ENXIO;
	} else {
		bt_ring_drop_session_locked();
		btsk_tx_reset_locked();
		btsk_active_ch = channel;
		btsk_rx_pp = btsk_pending_pp;
		btsk_pending_ch = NULL;
		btsk_pending_pp = NULL;
		btsk_closing = false;
		btsk_up = 1;
		btsk_session++;
		bt_handoff_mark_connected(&bt_handoff);
	}
	lck_mtx_unlock(bt_ring_lock);
	if (error == 0) {
		bt_sk_kick();
		BTSK_SAY("channel is connected: session %u carries the H4 stream\n", btsk_session);
	}
	return error;
}

static void
bt_sk_pre_disconnect(kern_channel_t channel)
{
	bool was_pending = false, active = false;

	lck_mtx_lock(bt_ring_lock);
	if (channel != NULL && btsk_pending_ch == channel) {
		btsk_pending_ch = NULL;
		btsk_pending_pp = NULL;
		btsk_txring = btsk_rxring = NULL;
		was_pending = true;
	}
	if (channel != NULL && btsk_active_ch == channel) {
		active = true;
		btsk_closing = true;
		btsk_up = 0;
		btsk_tx_reset_locked();
	}
	bt_handoff_mark_closing(&bt_handoff, was_pending, active);
	if (was_pending) {
		wakeup(&btsk_active_ch);
	}
	while (active && btsk_busy != 0) {
		(void)msleep(&btsk_busy, bt_ring_lock, PZERO, "btskclose", NULL);
	}
	if (active && btsk_active_ch == channel) {
		bt_ring_drop_session_locked();
	}
	lck_mtx_unlock(bt_ring_lock);
}

static void
bt_sk_disconnected(kern_channel_t channel)
{
	bool was_pending = false, was_active = false;

	lck_mtx_lock(bt_ring_lock);
	if (channel != NULL && btsk_pending_ch == channel) {
		btsk_pending_ch = NULL;
		btsk_pending_pp = NULL;
		btsk_txring = btsk_rxring = NULL;
		was_pending = true;
	}
	if (channel != NULL && btsk_active_ch == channel) {
		was_active = true;
		btsk_closing = true;
		btsk_up = 0;
		btsk_tx_reset_locked();
		bt_handoff_mark_closing(&bt_handoff, false, true);
		while (btsk_busy != 0) {
			(void)msleep(&btsk_busy, bt_ring_lock, PZERO, "btskdrop", NULL);
		}
		if (channel != NULL && btsk_active_ch == channel) {
			bt_ring_drop_session_locked();
		} else {
			lck_mtx_unlock(bt_ring_lock);
			return;
		}
		btsk_active_ch = NULL;
		btsk_rx_pp = NULL;
		btsk_txring = NULL;
		btsk_rxring = NULL;
		btsk_closing = false;
		btsk_up = 0;
	}
	if (bt_handoff_mark_disconnected(&bt_handoff, was_pending, was_active)) {
		wakeup(&btsk_active_ch);
	}
	lck_mtx_unlock(bt_ring_lock);
	BTSK_SAY("channel is closed\n");
}

static errno_t
bt_sk_ring_init(kern_channel_t channel, kern_channel_ring_t ring, boolean_t is_tx_ring)
{
	lck_mtx_lock(bt_ring_lock);
	if (ring == NULL) {
		if (channel != NULL && btsk_pending_ch == channel) {
			btsk_pending_ch = NULL;
			btsk_pending_pp = NULL;
			btsk_txring = btsk_rxring = NULL;
			if (bt_handoff_mark_disconnected(&bt_handoff, true, false)) {
				wakeup(&btsk_active_ch);
			}
		}
		lck_mtx_unlock(bt_ring_lock);
		return EINVAL;
	}
	if (!channel || btsk_closing || (channel != btsk_pending_ch && channel != btsk_active_ch)) {
		lck_mtx_unlock(bt_ring_lock);
		return ENOTCONN;
	}
	if (is_tx_ring) {
		if (ring != btsk_txring) {
			btsk_tx_reset_locked();
		}
		btsk_txring = ring;
	} else {
		btsk_rxring = ring;
	}
	lck_mtx_unlock(bt_ring_lock);
	if (!is_tx_ring) {
		bt_sk_kick();
	}
	return 0;
}

static void
bt_sk_ring_fini(kern_channel_ring_t ring)
{
	lck_mtx_lock(bt_ring_lock);
	if (ring == btsk_txring) {
		btsk_tx_reset_locked();
		btsk_txring = NULL;
	}
	if (ring == btsk_rxring) {
		btsk_rxring = NULL;
	}
	lck_mtx_unlock(bt_ring_lock);
}

static errno_t
bt_sk_sync_tx(kern_channel_ring_t ring)
{
	kern_channel_slot_t slot, last = NULL;
	errno_t error = 0;
	bool retry = false;

	if (!bt_sk_enter(ring, true)) {
		return ENOTCONN;
	}
	lck_mtx_lock(bt_ring_lock);
	bool ready = btsk_retry_ready();
	if (ready) {
		btsk_tx_retry = 0;
	}
	lck_mtx_unlock(bt_ring_lock);
	if (!ready) {
		bt_sk_leave();
		return 0;
	}
	for (slot = kern_channel_get_next_slot(ring, NULL, NULL); slot != NULL;
	    slot = kern_channel_get_next_slot(ring, slot, NULL)) {
		lck_mtx_lock(bt_ring_lock);
		bool active = btsk_up && !btsk_closing && btsk_txring == ring;
		lck_mtx_unlock(bt_ring_lock);
		if (!active) {
			break;
		}
		kern_packet_t packet = kern_channel_slot_get_packet(ring, slot);
		kern_buflet_t buflet = packet != 0 ? kern_packet_get_next_buflet(packet, NULL) : NULL;
		uint32_t total = packet != 0 ? kern_packet_get_data_length(packet) : 0;

		if (buflet != NULL && total != 0) {
			uint8_t *base = kern_buflet_get_data_address(buflet);
			uint32_t offset = kern_buflet_get_data_offset(buflet);
			uint32_t limit = kern_buflet_get_data_limit(buflet);
			uint32_t length = kern_buflet_get_data_length(buflet);

			if (base == NULL || total != length || total > btsk_bufsz ||
			    offset > limit || total > limit - offset) {
				error = EPROTO;
				bt_stat_tx_bad_packets++;
				break;
			}
			error = bt_ios_put(base + offset, total);
			lck_mtx_lock(bt_ring_lock);
			retry = btsk_backpressure_locked(ring, error);
			lck_mtx_unlock(bt_ring_lock);
			if (retry) {
				error = 0; /* Advance only the accepted prefix. */
				break;
			}
			if (error != 0) {
				if (error == EIO || error == ETIMEDOUT || error == EINVAL) {
					last = slot;
				}
				break;
			}
		}
		last = slot;
	}
	if (last != NULL) {
		kern_channel_advance_slot(ring, last);
	}
	bt_sk_leave();
	if (retry) {
		bt_pump_signal();
	}
	return error;
}

static errno_t
bt_sk_sync_rx(kern_channel_ring_t ring)
{
	kern_channel_slot_t slot, last = NULL;
	kern_pbufpool_t pool;

	bool signal = false;
	if (!bt_sk_enter(ring, false)) {
		return ENOTCONN;
	}
	(void)kern_channel_reclaim(ring);
	lck_mtx_lock(bt_ring_lock);
	pool = btsk_rx_pp;
	lck_mtx_unlock(bt_ring_lock);
	if (pool == NULL) {
		bt_sk_leave();
		return 0;
	}
	for (slot = kern_channel_get_next_slot(ring, NULL, NULL); slot != NULL;
	    slot = kern_channel_get_next_slot(ring, slot, NULL)) {
		kern_packet_t packet = 0;
		kern_buflet_t buflet;
		uint8_t *base;
		uint32_t n, room;

		lck_mtx_lock(bt_ring_lock);
		bool empty = bt_ring_in == bt_ring_out || !btsk_up || ring != btsk_rxring;
		lck_mtx_unlock(bt_ring_lock);
		if (empty || kern_pbufpool_alloc_nosleep(pool, 1, &packet) != 0 || packet == 0) {
			break;
		}
		buflet = kern_packet_get_next_buflet(packet, NULL);
		base = buflet != NULL ? kern_buflet_get_data_address(buflet) : NULL;
		room = (uint32_t)MIN(btsk_bufsz, 1024ull);
		if (buflet != NULL) {
			room = MIN(room, kern_buflet_get_data_limit(buflet));
		}
		lck_mtx_lock(bt_ring_lock);
		n = base != NULL && btsk_up && ring == btsk_rxring ? bt_ring_peek(base, room) : 0;
		if (n == 0) {
			lck_mtx_unlock(bt_ring_lock);
			kern_pbufpool_free(pool, packet);
			break;
		}
		if (kern_buflet_set_data_offset(buflet, 0) != 0 ||
		    kern_buflet_set_data_length(buflet, (uint16_t)n) != 0 ||
		    kern_packet_finalize(packet) != 0 || kern_channel_slot_attach_packet(ring, slot, packet) != 0) {
			lck_mtx_unlock(bt_ring_lock);
			kern_pbufpool_free(pool, packet);
			bt_stat_rx_attach_fail++;
			break;
		}
		bool full = bt_ring_staged - bt_ring_out == BT_RING;
		bt_ring_out += n;
		signal |= full || (btsk_tx_retry == ENOBUFS && btsk_retry_ready());
		lck_mtx_unlock(bt_ring_lock);
		last = slot;
	}
	if (last != NULL) {
		kern_channel_advance_slot(ring, last);
	}
	bt_sk_leave();
	if (signal) {
		bt_pump_signal();
	}
	return 0;
}

static errno_t
bt_kctl_setopt_impl(int opt, void *data, size_t len)
{
	uint32_t values[3];

	if ((uint32_t)opt == BT_SKY_CHANNEL_SPEC) {
		if (data == NULL || len != sizeof(values)) {
			return EINVAL;
		}
		memcpy(values, data, sizeof(values));
		if (values[0] == 0 || values[1] == 0 || values[2] == 0 ||
		    values[0] > btsk_bufsz || values[1] > btsk_tx_slots || values[2] > btsk_rx_slots) {
			bt_say("bt: refused channel spec %u/%u/%u, actual %llu/%llu/%llu\n", values[0], values[1],
			    values[2], btsk_bufsz, btsk_tx_slots, btsk_rx_slots);
			return EINVAL;
		}
		memcpy(bt_spec_requested, values, sizeof(values));
		bt_say("bt: bluetoothd requests %u-byte slots, %u TX and %u RX\n", values[0], values[1], values[2]);
		return 0;
	}
	if ((uint32_t)opt == BT_TERMIOS_SET) {
		struct bt_termios64 termios;

		if (data == NULL || len != sizeof(termios)) {
			return EINVAL;
		}
		memcpy(&termios, data, sizeof(termios));
		if (termios.cflag != BT_TERMIOS_CFLAGS || termios.ispeed != termios.ospeed ||
		    (termios.ospeed != annibale_bt_uart_get_baud() && termios.ospeed != BT_TERMIOS_COMPAT_BAUD)) {
			bt_say("bt: refused termios cflag %#llx speed %llu/%llu, hardware %u\n",
			    (unsigned long long)termios.cflag, (unsigned long long)termios.ispeed,
			    (unsigned long long)termios.ospeed, annibale_bt_uart_get_baud());
			return EINVAL;
		}
		bt_say("bt: bluetoothd requests termios at %llu baud; hardware remains %u\n",
		    (unsigned long long)termios.ospeed, annibale_bt_uart_get_baud());
		return 0;
	}
	return ENOPROTOOPT;
}

static errno_t
bt_kctl_getopt_impl(int opt, void *data, size_t *len)
{
	uint32_t actual[3];

	if (data == NULL || len == NULL) {
		return EINVAL;
	}
	if ((uint32_t)opt == BT_SKY_UUID_GET) {
		if (*len < 16) {
			return EINVAL;
		}
		if (!btsk_uuid(data)) {
			return ENXIO;
		}
		*len = 16;
		return 0;
	}
	if ((uint32_t)opt == BT_SKY_ACTUAL_GET) {
		if (*len < sizeof(actual)) {
			return EINVAL;
		}
		actual[0] = (uint32_t)btsk_bufsz;
		actual[1] = (uint32_t)btsk_tx_slots;
		actual[2] = (uint32_t)btsk_rx_slots;
		memcpy(data, actual, sizeof(actual));
		*len = sizeof(actual);
		return 0;
	}
	if ((uint32_t)opt == BT_TERMIOS_GET) {
		struct bt_termios64 termios;
		uint32_t baud = annibale_bt_uart_get_baud();

		if (*len < sizeof(termios)) {
			return EINVAL;
		}
		bzero(&termios, sizeof(termios));
		termios.cflag = BT_TERMIOS_CFLAGS;
		termios.ispeed = baud;
		termios.ospeed = baud;
		memcpy(data, &termios, sizeof(termios));
		*len = sizeof(termios);
		return 0;
	}
	return ENOPROTOOPT;
}
