/* ------------------------------------------------------------------------ */
/* One-way USB controller handoff latch (S8 K0)                             */

/*
 * Native USB and Fastboot share the single DWC3 controller. Normal payloads stay in
 * FW_ACTIVE Fastboot mode; only an explicit USB-downloaded diagnostic payload carrying
 * "usb_handoff" ("stop-test" or "device-hs") may request a handoff.
 *
 * Unlike "oem usb-rest N", which re-enters firmware USB polling after N seconds or on
 * kernel return, this latch is strictly one-way for the remainder of the boot:
 *   1. All preconditions and Fastboot DRAIN state are verified before touching ANNFAST1.
 *   2. The Fastboot OKAY IN completion and ANNFAST1 readback must both succeed.
 *   3. Once latched, loader CPU 0 never touches firmware USB again (no poll, no
 *      submit, no UsbDeviceProtocol->Stop(), no fault USB window, no IRQ unmask,
 *      no menu re-entry).
 *   4. A fixed non-extendable hard deadline (budget_s + USB_HANDOFF_RETURN_MARGIN)
 *      bounds all watchdog petting and SET_TIME calls; expiry, firmware fault, or
 *      kernel return always terminates in psci_reset_attempt() (and masked halt).
 */

/* UH-BEGIN -- extracted verbatim by tools/tests/test-loader-usb-handoff.py */
static uint32_t usb_handoff_mode;
static uint32_t usb_handoff_flags;
static uint64_t usb_handoff_instance;
static int usb_run_reply_ok;
static int usb_out_lost;
static int usb_in_lost;
static int usb_out_owned;
static int usb_in_owned;
static int usb_rx_queued;
static int64_t usb_command_bytes;
static int usb_run_requested;

static int
usb_handoff_expired(void)
{
	return usb_handed_off && (usb_handoff_deadline == 0 || READ_SYSREG(CNTVCT_EL0) >= usb_handoff_deadline);
}

static void
usb_handoff_finish_reset(void)
{
	int64_t status = psci_reset_attempt();

	print("usb-handoff: PSCI SYSTEM_RESET returned %d; halting core masked\n", (uint64_t)status);
	__asm__ volatile ("msr daifset, #0xf");
	for (;;) {
		__asm__ volatile ("wfi");
	}
}

/*
 * Ensure lc_after_return() never unmasks UEFI IRQs (including UsbConfigDxe's 100 ms
 * timer) when a handed-off kernel returns cleanly and flushes its log before reset.
 */
static void
usb_handoff_keep_irqs_masked(void)
{
	held_daif |= (0xfULL << 6);
	held_group1 = 0;
}

/*
 * Check all preconditions and DRAIN state; if satisfied, write+verify ANNFAST1 and
 * engage the one-way latch. Returns 1 on authorized latch, 0 on refusal (unlatched).
 */
static int
usb_handoff_begin(const struct payload_info *pi, uint64_t checkpoint, uint64_t kernel_mpidr,
    uint64_t this_mpidr, uint64_t budget_s)
{
	uint64_t freq = READ_SYSREG(CNTFRQ_EL0), now = READ_SYSREG(CNTVCT_EL0);
	uint64_t hard_s, span, inst;

	if (pi == NULL || (pi->usb_handoff != USB_HANDOFF_STOP_TEST && pi->usb_handoff != USB_HANDOFF_DEVICE_HS)) {
		print("usb-handoff: rejected (invalid mode)\n");
		return 0;
	}
	if (PLAT != &platform_annibale || !usb_run_requested || payload_bytes == 0 ||
	    checkpoint == CHECKPOINT_SELFTEST || pi->usb_mode != 0) {
		print("usb-handoff: rejected (requires explicit USB diagnostic run on annibale)\n");
		return 0;
	}
	if (usb_handed_off || usb_resting || kernel_resources_held || firmware_fault || usb_out_lost || usb_in_lost) {
		print("usb-handoff: rejected (loader state not clean)\n");
		return 0;
	}
	if (!usb_run_reply_ok || usb_out_owned || usb_in_owned || usb_rx_queued || usb_command_bytes > 0) {
		print("usb-handoff: rejected (Fastboot DRAIN incomplete)\n");
		return 0;
	}
	if (!wdt_armed || !block_enabled || !hc_list_is_uefis() || kernel_mpidr == this_mpidr ||
	    freq == 0 || budget_s == 0 || budget_s > USB_HANDOFF_MAX_BUDGET - USB_HANDOFF_RETURN_MARGIN) {
		print("usb-handoff: rejected (missing WDT, UFS, dual-core watch, or bounded budget)\n");
		return 0;
	}
	hard_s = budget_s + USB_HANDOFF_RETURN_MARGIN;
	if (hard_s > (~0ULL - now) / freq) {
		print("usb-handoff: rejected (deadline overflow)\n");
		return 0;
	}
	if (!nvram_fastboot_set_verified()) {
		print("usb-handoff: rejected (ANNFAST1 marker write/readback failed)\n");
		return 0;
	}
	span = hard_s * freq;
	inst = (now ^ (uint64_t)(uintptr_t)&__ImageBase) | 1ULL;
	usb_handoff_mode = pi->usb_handoff;
	usb_handoff_flags = USB_HANDOFF_FLAG_FASTBOOT_MARKER | USB_HANDOFF_FLAG_WDT_ARMED | USB_HANDOFF_FLAG_UFS_BLOCK;
	usb_handoff_instance = inst;
	usb_handoff_deadline = now + span;
	usb_resting = 1;
	usb_handed_off = 1;
	print("usb-handoff: latched mode=%d inst=%x hard=%d s (one-way)\n",
	    (uint64_t)usb_handoff_mode, usb_handoff_instance, hard_s);
	return 1;
}

static void
usb_handoff_fill_dt(struct annibale_usb_handoff_dt *out)
{
	memset(out, 0, sizeof(*out));
	out->magic = USB_HANDOFF_DT_MAGIC;
	out->version = USB_HANDOFF_DT_VERSION;
	out->size = sizeof(*out);
	out->mode = usb_handoff_mode;
	out->flags = usb_handoff_flags;
	out->instance = usb_handoff_instance;
	out->deadline_ticks = usb_handoff_deadline;
	out->cntfrq = READ_SYSREG(CNTFRQ_EL0);
}

/*
 * Gate at the top of usb_poll_command(): once latched, firmware USB is never polled.
 * If a firmware fault occurred or the hard deadline has expired, force reset now.
 */
static int
usb_handoff_poll_gate(void)
{
	if (!usb_handed_off) {
		return 0;
	}
	if (running_live != NULL && running_live->magic7 == KERNEL_LIVE_MAGIC7) {
		((struct kernel_live *)(uintptr_t)running_live)->usb_rests = 1;
	}
	if (firmware_fault || usb_handoff_expired()) {
		print("usb-handoff: %s; resetting without firmware USB\n",
		    firmware_fault ? "firmware fault" : "hard deadline expired");
		usb_handoff_finish_reset();
	}
	return 1;
}
/* UH-END */
