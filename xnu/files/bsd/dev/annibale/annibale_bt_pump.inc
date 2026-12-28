/* Keep the local pump handoff: IRQs only wake this thread, and only this
 * thread drains RX and notifies Skywalk. This avoids re-entering channel
 * callbacks from the UART interrupt or a synchronous TX path. */
static void
bt_pump_signal(void)
{
	os_atomic_inc(&bt_irq_event, release);
	thread_wakeup((event_t)&bt_irq_event);
}

void
annibale_bt_uart_isr(void *ctx __unused, uint32_t intid)
{
	extern void gic_v3_spi_mask(uint32_t intid);
	gic_v3_spi_mask(intid);
	/* Only the pump clears RX status. A late IRQ must not restart a sleeping SE14. */
	__atomic_add_fetch(&bt_stat_irq_events, 1, __ATOMIC_RELAXED);
	bt_pump_signal();
}

static void
bt_pump_thread(void *arg __unused, wait_result_t w __unused)
{
	/* Do not drain or unmask SE14 until bring-up has handed ownership to iOS. */
	while (!__atomic_load_n(&bt_serving, __ATOMIC_ACQUIRE)) {
		assert_wait((event_t)&bt_irq_event, THREAD_UNINT);
		if (__atomic_load_n(&bt_ended, __ATOMIC_ACQUIRE)) {
			clear_wait(current_thread(), THREAD_AWAKENED);
			thread_terminate(current_thread());
			return;
		}
		if (__atomic_load_n(&bt_serving, __ATOMIC_ACQUIRE)) {
			clear_wait(current_thread(), THREAD_AWAKENED);
			break;
		}
		thread_block(THREAD_CONTINUE_NULL);
	}

	for (;;) {
		uint32_t before = os_atomic_load(&bt_irq_event, acquire);
		bool readable, notify, retry, arm_uart;
		uint64_t next;

		__atomic_add_fetch(&bt_stat_pumps, 1, __ATOMIC_RELAXED);
		lck_mtx_lock(bt_ring_lock);
		bt_ring_fill();
		next = ibs_tend();
		retry = btsk_tx_due_locked(&next);
		/* Only the pump can park SE14. A concurrent TX may resume it
		 * after unlock; its event will cancel this wait. */
		arm_uart = !__atomic_load_n(&ibs_resting, __ATOMIC_ACQUIRE);
		if (!annibale_bt_uart_irq_ready() && arm_uart) {
			uint64_t poll = ibs_in(20);
			next = next == 0 ? poll : MIN(next, poll);
		}
		readable = bt_ring_used() != 0;
		notify = readable && btsk_up;
		if (readable) {
			wakeup(&bt_ring_in);
		}
		lck_mtx_unlock(bt_ring_lock);
		if (notify) {
			btsk_kick();
		}
		if (retry) {
			btsk_kick_tx();
		}
		if (readable) {
			selwakeup(&bt_sel);
		}

		ibs_wait(before, next, arm_uart);
	}
}
