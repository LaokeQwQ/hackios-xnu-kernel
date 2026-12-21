/* Included by annibale_bt_ios.c. An IRQ, a local reply and RX drained by a
 * writer all use the same wakeup. Only this thread notifies Skywalk. */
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
	annibale_bt_uart_irq_clear();
	bt_pump_signal();
}

static void
bt_pump_thread(void *arg __unused, wait_result_t w __unused)
{
	extern void gic_v3_spi_unmask(uint32_t intid);

	/* Attachment can unmask the SPI before returning. Do not service the
	 * UART, or unmask a different owner's SPI, until handoff succeeds. */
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
		lck_mtx_lock(bt_ring_lock);
		bt_ring_fill();
		bool readable = bt_ring_used() != 0;
		bool notify = readable && btsk_up;
		bool retry_tx = btsk_up && btsk_tx_retry != 0;
		if (readable) {
			wakeup(&bt_ring_in);
		}
		lck_mtx_unlock(bt_ring_lock);
		if (notify) {
			btsk_kick();
		}
		if (retry_tx) {
			btsk_kick_tx();
		}
		if (readable) {
			selwakeup(&bt_sel);
		}
		gic_v3_spi_unmask(BT_SE14_INTID);

		/* A level IRQ between unmask and assert_wait would be masked for
		 * the full 20 ms fallback interval without this sequence check. */
		assert_wait_timeout((event_t)&bt_irq_event, THREAD_INTERRUPTIBLE, 20, NSEC_PER_MSEC);
		if (os_atomic_load(&bt_irq_event, acquire) != before) {
			clear_wait(current_thread(), THREAD_AWAKENED);
			continue;
		}
		thread_block(THREAD_CONTINUE_NULL);
	}
}
