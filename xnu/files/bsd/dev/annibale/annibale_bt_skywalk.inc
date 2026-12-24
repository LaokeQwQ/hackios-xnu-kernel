/*
 * TX backpressure for the current kernel-pipe channel. All state is protected
 * by bt_ring_lock. Never resubmit a slot whose write may have hit the wire.
 */
static errno_t btsk_tx_retry;
static uint64_t btsk_tx_deadline;
static uint32_t btsk_tx_delay_ms;

static void
btsk_tx_reset_locked(void)
{
	btsk_tx_retry = 0;
	btsk_tx_deadline = 0;
	btsk_tx_delay_ms = 0;
}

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

/* Keep the original wake deadline if it precedes the retry. */
static bool
btsk_tx_due_locked(uint64_t *next)
{
	if (!btsk_up || btsk_tx_retry == 0 || btsk_txring == NULL) {
		return false;
	}
	if (btsk_retry_ready()) {
		return true;
	}
	if (btsk_tx_retry == EAGAIN && (*next == 0 || btsk_tx_deadline < *next)) {
		*next = btsk_tx_deadline;
	}
	return false;
}

/* Admission is serialized by the TX ring. Track retries across sync calls,
 * but not across ring replacement or disconnect. A local reply cannot need
 * more than 16 bytes. The pump is signalled once after the callback unlocks. */
static bool
btsk_backpressure_locked(kern_channel_ring_t ring, errno_t error)
{
	if (!btsk_up || ring != btsk_txring) {
		return false;
	}
	if (error == EAGAIN) {
		uint32_t delay = btsk_tx_delay_ms ? btsk_tx_delay_ms * 2 : 20;
		btsk_tx_delay_ms = MIN(delay, 160u);
		clock_interval_to_deadline(btsk_tx_delay_ms, NSEC_PER_MSEC, &btsk_tx_deadline);
	} else {
		btsk_tx_reset_locked();
		if (error != EBUSY && error != ENOBUFS) {
			return false;
		}
	}
	btsk_tx_retry = error;
	return true;
}
