/*
 * Qualcomm's in-band sleep (part of annibale_bt_ios.c), after Linux drivers/bluetooth/hci_qca.c.
 *
 * Each side says when it has nothing more to send (IBS_SLEEP_IND). Before it sends again it asks the other one to
 * listen (IBS_WAKE_IND) and waits for the answer (IBS_WAKE_ACK). The chip sleeps deeply once both have said so. The
 * UART's receiver stops then, and the phone may sleep as a whole. The WAKE_IND that pulls the RX pin down in that state
 * is lost, so the pin's interrupt, which also wakes the phone, stands in for it.
 *
 * All but ibs_pin_fell() runs under bt_ring_lock.
 */

#define IBS_HOST_SILENT_MS      200     /* the chip's own measure (IBS_BTSOC_TX_IDLE_TIMEOUT_MS) */
/*
 * Having slept between its firmware's start and bluetoothd's first HCI Reset, the chip refuses the legacy advertising
 * and scan commands that follow within some 120 ms (0x2007: status 0x0c), and bluetoothd starts over: 4 of 9 boots.
 * Without that sleep: none of 12. Later sessions do not mind.
 */
#define IBS_FIRST_MS            60000   /* bluetoothd comes by then */
#define IBS_SETTLE_MS           5000    /* and has set the chip up when it was silent for this long */
#define IBS_ANSWER_MS           100     /* IBS_WAKE_RETRANS_TIMEOUT_MS */
#define IBS_ANSWER_TRIES        10
#define IBS_LOOK_MS             500     /* the receiver runs and no interrupt comes: look at the FIFO all the same */

bool annibale_bt_chip_sends;            /* between the chip's WAKE_IND and its SLEEP_IND */
static enum { IBS_ASLEEP, IBS_WAKING, IBS_AWAKE } ibs_host = IBS_AWAKE;
static uint64_t ibs_host_until;         /* silent until then, the host says SLEEP_IND */
static bool ibs_settled;                /* the host has said it once */
static uint64_t ibs_called_until;       /* the pin fell, but was it the chip? Its bytes follow by then */
static uint32_t ibs_called;             /* the pin fell */
static bool ibs_resting;                /* the receiver is stopped, the pin armed */
static struct {
	uint32_t chip_wakes, chip_sleeps, host_wakes, host_sleeps, calls, false_calls, unanswered, slowest_us;
} ibs_said;

static void ibs_pin_fell(void);
/* the UART's RX; qcom,pdc-ranges <51 527 47> */
static struct annibale_wake_pin ibs_pin = { .gpio = 27, .pdc = 84, .intid = 32 + 527 + 84 - 51, .fell = ibs_pin_fell };

static uint64_t
ibs_in(uint32_t ms)
{
	uint64_t deadline;

	clock_interval_to_deadline(ms, NSEC_PER_MSEC, &deadline);
	return deadline;
}

/* The states have changed: the receiver runs unless both sides sleep. */
static void
ibs_note(void)
{
	bool resting = __atomic_load_n(&ibs_resting, __ATOMIC_ACQUIRE);
	bool rest = !annibale_bt_chip_sends && ibs_host == IBS_ASLEEP && ibs_pin.pin != 0;

	if (resting && !rest) {
		annibale_busy(ANNIBALE_BUSY_BLUETOOTH, true);
		__atomic_store_n(&ibs_resting, false, __ATOMIC_RELEASE);
		annibale_wake_pin_disarm(&ibs_pin);
		annibale_bt_uart_resume();
	} else if (!resting && rest && annibale_bt_uart_rest(&ibs_pin)) {
		__atomic_store_n(&ibs_resting, true, __ATOMIC_RELEASE);
		annibale_busy(ANNIBALE_BUSY_BLUETOOTH, false);
	}
}

/* The chip asks to be listened to. It asks again when it has not seen the answer, which is then given again. */
static void
ibs_answer(void)
{
	const uint8_t ack = IBS_WAKE_ACK;

	annibale_bt_chip_sends = true;
	ibs_note();
	(void)annibale_bt_uart_write(&ack, 1);
}

static void
ibs_handle_pin_call_locked(void)
{
	if (__atomic_exchange_n(&ibs_called, 0, __ATOMIC_ACQ_REL) != 0 && !annibale_bt_chip_sends) {
		ibs_said.calls++;
		ibs_called_until = ibs_in(IBS_ANSWER_MS);
		ibs_answer();
	}
}

/* A byte between two packets: true if it was one of these three. *asked: answer once the buffer is read. */
static bool
ibs_byte(uint8_t b, bool *asked)
{
	switch (b) {
	case IBS_WAKE_IND:
		ibs_said.chip_wakes++;
		__atomic_store_n(&ibs_called, 0, __ATOMIC_RELEASE);
		annibale_bt_chip_sends = *asked = true;
		break;
	case IBS_SLEEP_IND:
		ibs_said.chip_sleeps++;
		__atomic_store_n(&ibs_called, 0, __ATOMIC_RELEASE);
		annibale_bt_chip_sends = *asked = false;
		break;
	case IBS_WAKE_ACK:
		if (ibs_host == IBS_WAKING) {
			ibs_host = IBS_AWAKE;
		}
		break;
	default:
		return false;
	}
	return true;
}

/* Sleep until the UART's interrupt number `seen` is no longer the last, or the deadline (0: none). */
static void
ibs_wait(uint32_t seen, uint64_t deadline, bool arm_uart)
{
	assert_wait_deadline((event_t)&bt_irq_event, THREAD_UNINT, deadline);
	if (arm_uart && !__atomic_load_n(&ibs_resting, __ATOMIC_ACQUIRE)) {
		annibale_bt_uart_unmask_irq();
	}
	if (__atomic_load_n(&bt_irq_event, __ATOMIC_ACQUIRE) != seen) {
		clear_wait(current_thread(), THREAD_AWAKENED);
	} else {
		thread_block(THREAD_CONTINUE_NULL);
	}
}

static void
ibs_look_again(void)
{
	os_atomic_inc(&bt_irq_event, release);
	thread_wakeup((event_t)&bt_irq_event);
}

static void bt_ring_fill(void);

/* The chip listens when this returns, or gives no answer; its silence is no reason to keep the packet back. */
static void
bt_wake_locked(void)
{
	const uint8_t wake = IBS_WAKE_IND;
	uint64_t began = mach_absolute_time(), us;

	ibs_handle_pin_call_locked();
	if (ibs_host == IBS_ASLEEP) {
		ibs_host = IBS_WAKING;
		ibs_note();
		ibs_said.host_wakes++;
		for (unsigned i = 0; i < IBS_ANSWER_TRIES && ibs_host == IBS_WAKING; i++) {
			uint64_t until = ibs_in(IBS_ANSWER_MS);

			(void)annibale_bt_uart_write(&wake, 1);
			while (ibs_host == IBS_WAKING && mach_absolute_time() < until) {
				uint32_t seen = __atomic_load_n(&bt_irq_event, __ATOMIC_ACQUIRE);

				bt_ring_fill();
				if (ibs_host == IBS_WAKING) {
					ibs_wait(seen, until, true);
				}
			}
		}
		absolutetime_to_nanoseconds(mach_absolute_time() - began, &us);
		us /= NSEC_PER_USEC;
		if (ibs_host == IBS_WAKING) {
			ibs_host = IBS_AWAKE;
			if (ibs_said.unanswered++ < 8) {
				bt_say("bt: the chip does not answer IBS wake within %llu us\n", us);
			}
		} else {
			ibs_said.slowest_us = MAX(ibs_said.slowest_us, (uint32_t)us);
		}
	}
	if (ibs_host_until == 0 || !ibs_settled) {
		ibs_look_again();               /* the pump has a deadline to keep, or an earlier one */
	}
	ibs_host_until = ibs_in(ibs_settled ? IBS_HOST_SILENT_MS : IBS_SETTLE_MS);
}

/* The pump, after it has read what there was: what is due, and when to look again (0: on an interrupt). */
static uint64_t
ibs_tend(void)
{
	const uint8_t sleep = IBS_SLEEP_IND;
	uint64_t now = mach_absolute_time(), next = 0;

	ibs_handle_pin_call_locked();
	if (ibs_called_until != 0 && now >= ibs_called_until) {
		ibs_said.false_calls++;
		ibs_called_until = 0;
		annibale_bt_chip_sends = false;
	}
	if (ibs_host == IBS_AWAKE && now >= ibs_host_until) {
		if (bt_baud_owner != BAUD_WAITING && annibale_bt_uart_write(&sleep, 1)) {
			ibs_host = IBS_ASLEEP;
			ibs_settled = true;
			ibs_said.host_sleeps++;
		}
		ibs_host_until = ibs_host == IBS_ASLEEP ? 0 : ibs_in(IBS_HOST_SILENT_MS);
	}
	ibs_note();
	if (ibs_host != IBS_ASLEEP) {
		next = ibs_host_until;
	}
	if (ibs_called_until != 0) {
		next = next == 0 ? ibs_called_until : MIN(next, ibs_called_until);
	} else if (!__atomic_load_n(&ibs_resting, __ATOMIC_ACQUIRE)) {
		uint64_t look = ibs_in(IBS_LOOK_MS);

		next = next == 0 ? look : MIN(next, look);
	}
	return next;
}

static void
ibs_pin_fell(void)
{
	os_atomic_store(&ibs_called, 1, release);
	ibs_look_again();
}

static void
ibs_start(void)
{
	ibs_host_until = ibs_in(IBS_FIRST_MS);
	ibs_note();
	(void)annibale_wake_pin_setup(&ibs_pin);
}
