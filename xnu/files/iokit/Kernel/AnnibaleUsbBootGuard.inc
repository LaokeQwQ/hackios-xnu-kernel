/* The loader has relinquished Fastboot. Recover only the host connection present at handoff. */
enum usb_boot_state : uint32_t {
	USB_BOOT_OFF, USB_BOOT_WAITING, USB_BOOT_CONFIGURED, USB_BOOT_CANCELLED,
	USB_BOOT_RECOVERING, USB_BOOT_FAILED,
};
static uint32_t gUsbBootState;
static const uint32_t USB_BOOT_TIMEOUT_SECONDS = 120;

static uint32_t
usb_boot_guard_state(void)
{
	return __atomic_load_n(&gUsbBootState, __ATOMIC_ACQUIRE);
}

static bool
usb_boot_guard_finish(usb_boot_state result)
{
	if (usb_boot_guard_state() != USB_BOOT_WAITING) {
		return false;
	}
	uint32_t waiting = USB_BOOT_WAITING;
	if (!__atomic_compare_exchange_n(&gUsbBootState, &waiting, (uint32_t)result, false,
	    __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
		return false;
	}
	thread_wakeup((event_t)&gUsbBootState);
	return true;
}

/* A verified mux session proves configuration even if the link is already suspended. */
extern "C" void annibale_usb_mux_configured(void);
extern "C" void
annibale_usb_mux_configured(void)
{
	usb_boot_guard_finish(USB_BOOT_CONFIGURED);
}

/* The UCSI monitor already runs while XDCI owns the controller. Address assignment
 * alone leaves EP0 usable. The mux configuration also enables non-control OUT
 * and IN endpoints (even and odd physical endpoint numbers, respectively). */
static void
usb_boot_guard_observe(void)
{
	if (usb_boot_guard_state() != USB_BOOT_WAITING) {
		return;
	}
	if (MiniAppleKeyStoreHasPasscode()) {
		usb_boot_guard_finish(USB_BOOT_CANCELLED);
		return;
	}
	lck_mtx_t *lock = __atomic_load_n(&gUsbRt.state_lock, __ATOMIC_ACQUIRE);
	if (lock == NULL) {
		return;
	}
	lck_mtx_lock(lock);
	if (!gUsbRt.quiesced && gUsbRt.xdci_svc != NULL && gUsbRt.ucsi_allow_dev &&
	    gUsbRt.cable_published && gUsbRt.wrapper_va != 0) {
		uint32_t dcfg = usb_mmio_rd32(gUsbRt.wrapper_va, DWC3_REG_DCFG);
		uint32_t eps = usb_mmio_rd32(gUsbRt.wrapper_va, DWC3_REG_DALEPENA);
		if (dcfg != 0xffffffffU && eps != 0xffffffffU && (dcfg & DWC3_DCFG_DEVADDR_MASK) != 0 &&
		    (eps & 0x55555554U) != 0 && (eps & 0xaaaaaaa8U) != 0) {
			usb_boot_guard_finish(USB_BOOT_CONFIGURED);
		}
	}
	lck_mtx_unlock(lock);
}

static void
usb_boot_guard_partner(bool valid, bool connected)
{
	if (valid && !connected) {
		usb_boot_guard_finish(USB_BOOT_CANCELLED);
	}
}

static void
usb_boot_guard_timeout(void)
{
	usb_boot_guard_observe();
	if (usb_boot_guard_state() != USB_BOOT_WAITING) {
		return;
	}
	bool partner = __atomic_load_n(&gUsbRt.ucsi_allow_dev, __ATOMIC_ACQUIRE);
	if (get_system_inshutdown() || MiniAppleKeyStoreHasPasscode() ||
	    !annibale_battery_external() || (!partner && !annibale_charger_data_port())) {
		usb_boot_guard_finish(USB_BOOT_CANCELLED);
		return;
	}
	if (!usb_boot_guard_finish(USB_BOOT_RECOVERING)) {
		return;
	}
	/* UFS flush and orderly BSD shutdown can sleep. No USB or PMIC lock is held here. */
	IOLog("annibale_usb: no native configuration after %u s, requesting one-shot Fastboot\n", USB_BOOT_TIMEOUT_SECONDS);
	int error = annibale_fastboot_next_set(true);
	if (error == 0) {
		error = reboot_kernel(RB_AUTOBOOT, NULL);
	}
	__atomic_store_n(&gUsbBootState, USB_BOOT_FAILED, __ATOMIC_RELEASE);
	IOLog("annibale_usb: one-shot recovery failed (%d)\n", error);
}

static void
usb_boot_guard_thread(void *, wait_result_t)
{
	thread_set_thread_name(current_thread(), "annibale-usb-boot");
	uint64_t deadline;
	clock_interval_to_deadline(USB_BOOT_TIMEOUT_SECONDS, kSecondScale, &deadline);
	if (assert_wait_deadline((event_t)&gUsbBootState, THREAD_UNINT, deadline) == THREAD_WAITING) {
		if (usb_boot_guard_state() != USB_BOOT_WAITING) {
			thread_wakeup((event_t)&gUsbBootState);
		}
		if (thread_block(THREAD_CONTINUE_NULL) == THREAD_TIMED_OUT) {
			usb_boot_guard_timeout();
		}
	}
	thread_terminate(current_thread());
}

static void
usb_boot_guard_start(const struct annibale_usb_handoff_dt *dt)
{
	const uint32_t need = ANNIBALE_USB_HANDOFF_FLAG_FW_CONNECTED | ANNIBALE_USB_HANDOFF_FLAG_DEV_BUILD;
	if (!annibale_usb_handoff_is_persistent(dt) || (dt->flags & need) != need) {
		return;
	}
	uint32_t off = USB_BOOT_OFF;
	if (!__atomic_compare_exchange_n(&gUsbBootState, &off, USB_BOOT_WAITING, false,
	    __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
		return;
	}
	thread_t thread = THREAD_NULL;
	if (kernel_thread_start(usb_boot_guard_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	} else {
		usb_boot_guard_finish(USB_BOOT_FAILED);
		IOLog("annibale_usb: could not start boot guard\n");
	}
}
