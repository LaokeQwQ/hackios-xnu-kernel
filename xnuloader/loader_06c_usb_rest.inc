/* ------------------------------------------------------------------------ */
/* The USB controller at rest while a kernel runs: "oem usb-rest SECONDS"    */

/*
 * A controller that a host could address at any moment keeps its clocks, and with them the chip's
 * main rail: with it at work the chip as a whole never sleeps, whatever the processors do. Here this
 * core leaves its registers alone, so that the kernel may take the clocks away meanwhile. That needs
 * no goodbye: a pulled cable is no event for the controller either (it sees a suspended bus), and a
 * host that asks nothing of the phone sends only start-of-frame packets, which nobody answers.
 *
 * The phone is out of reach for that time. If no command gets through within USB_REST_RETURN_SECONDS
 * afterwards, the controller has not survived it, and the phone is started anew.
 */
#define USB_REST_MOST_SECONDS   900
#define USB_REST_SETTLE_MS      200             /* the reply to the command */
#define USB_REST_RETURN_SECONDS 25

static struct {
	enum { USB_AWAKE, USB_REPLYING, USB_RESTS, USB_RETURNING } state;
	uint64_t seconds, since;
} usb_rest;

/* UR-BEGIN -- extracted verbatim by tools/tests/test-loader-usb-rest.py */
static void
usb_rest_enter(int state)
{
	usb_rest.state = state;
	usb_resting = state == USB_RESTS;
	if (running_live != NULL && running_live->magic7 == KERNEL_LIVE_MAGIC7) {
		((struct kernel_live *)(uintptr_t)running_live)->usb_rests = usb_resting;
	}
	usb_rest.since = READ_SYSREG(CNTVCT_EL0);
}

static int
usb_rest_for(uint64_t milliseconds)
{
	return READ_SYSREG(CNTVCT_EL0) - usb_rest.since >= READ_SYSREG(CNTFRQ_EL0) * milliseconds / 1000;
}

static void
usb_rest_command(const char *word)
{
	uint64_t seconds = parse_number(word, 10);

	if (running_live == NULL || PLAT != &platform_annibale || seconds == 0 || seconds > USB_REST_MOST_SECONDS) {
		fb_reply("FAIL", "for a running kernel: oem usb-rest 1 to 900 (seconds)");
		return;
	}
	fb_reply("OKAY", "");
	usb_rest.seconds = seconds;
	usb_rest_enter(USB_REPLYING);
}

/* A command got through: the bus is back. */
static void
usb_rest_heard(void)
{
	if (usb_rest.state == USB_RETURNING) {
		usb_rest_enter(USB_AWAKE);
		print("usb: back from its rest\n");
	}
}

/* Before each look at the controller. Nonzero: there is none to look at. */
static int
usb_rest_round(void)
{
	switch (usb_rest.state) {
	case USB_AWAKE:
		return 0;
	case USB_REPLYING:
		if (!usb_rest_for(USB_REST_SETTLE_MS)) {
			return 0;
		}
		print("usb: rests for %d s\n", usb_rest.seconds);
		usb_rest_enter(USB_RESTS);
		return 1;
	case USB_RESTS:
		if (!usb_rest_for(usb_rest.seconds * 1000)) {
			return 1;
		}
		usb_rest_enter(USB_RETURNING);
		return 0;
	case USB_RETURNING:
		if (usb_rest_for(USB_REST_RETURN_SECONDS * 1000)) {
			print("usb: no command since its rest: a new start\n");
			usb_rest_enter(USB_AWAKE);
			(void)psci_reset_attempt();
		}
		return 0;
	}
	return 0;
}

/* The kernel has ended: the host is listened to again at once, and its silence is nobody's concern. */
static void
usb_rest_run_over(void)
{
	if (usb_rest.state != USB_AWAKE) {
		usb_rest_enter(USB_AWAKE);
	}
}
/* UR-END */

/* Send a Fastboot reply and return 1 only when the IN transfer completes cleanly. */
static int
fb_reply_status(const char *code, const char *text)
{
	char msg[64];
	uint32_t n = 0;

	for (; *code && n < sizeof(msg) - 1; code++) {
		msg[n++] = (uint8_t)*code;
	}
	for (; *text && n < sizeof(msg) - 1; text++) {
		msg[n++] = (uint8_t)*text;
	}
	return usb_tx((const uint8_t *)msg, n) >= 0;
}
