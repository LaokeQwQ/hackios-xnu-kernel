/*
 * The panel's sleep while the screen is off. A black picture leaves its driver chip scanning at 120 Hz, which
 * takes 0.40 W on this phone; asleep it takes next to nothing. The packets are the end of the off and on
 * sequences of the panel's node in the phone's device tree (qcom,mdss-dsi-off-command, -on-command), with their
 * waits: Display Off 28, 30 ms, Sleep In 10, 120 ms; Sleep Out 11, 120 ms, Display On 29. The phone's Android
 * also drops the panel's rails and so has to send all of the on sequence; here the rails stay on, the chip keeps
 * its registers, and these four are enough.
 *
 * Sleep begins where the refresh has just been paused (flip_probe_autorefresh()), and ends where it is resumed
 * (flip_resume_probe_locked()): frames may go out as soon as the chip is awake, Display On follows when its
 * supplies are up. Everything here is called with dcs.lock held. Boot-arg fb_panel_sleep=0 leaves it out.
 *
 * Included by MiniFramebufferFlip.inc, after MiniFramebufferDCS.inc.
 */

#define PANEL_OFF_MS            30u
#define PANEL_SETTLE_MS         120u
#define PANEL_AWAKE_US          5000u           /* from Sleep Out to the next packet (MIPI DCS) */

/* 0 leaves the panel lit, 1 lets it sleep, 2 also the link behind it (MiniFramebufferLinkSleep.inc) */
static TUNABLE(uint32_t, gPanelSleep, "fb_panel_sleep", 2);

static struct {
	thread_call_t   light;          /* Display On, PANEL_SETTLE_MS after Sleep Out */
	uint64_t        slept;          /* when Sleep In was sent */
	bool            asleep;
	bool            dark;           /* awake, Display On still to come */
} panel;

static const char *
panel_send(uint8_t cmd)
{
	uint32_t word = 0x80050000u | cmd;              /* last packet; 0x05, a short write without a parameter */
	const char * why = dcs_send(&word, 1, 4);

	if (why != NULL) {
		IOLog("MiniIOMobileFramebuffer: panel: %02x: %s\n", cmd, why);
	}
	return why;
}

static void
panel_light(thread_call_param_t, thread_call_param_t)
{
	IOLockLock(dcs.lock);
	if (panel.dark) {
		panel.dark = false;
		panel_send(0x29);
		annibale_tl("fb power: panel on at=%llu us\n", micros(mach_absolute_time()));
	}
	IOLockUnlock(dcs.lock);
}

static void
link_sleep_due(thread_call_param_t, thread_call_param_t)
{
	IOLockLock(dcs.lock);
	if (panel.asleep && !linkSleep.asleep) {
		link_sleep();
	}
	IOLockUnlock(dcs.lock);
}

static void
panel_sleep(void)
{
	if (gPanelSleep == 0 || dcs.state != DCS_READY || panel.asleep || panel.dark) {
		return;
	}
	if (panel.light == NULL && (panel.light = thread_call_allocate(panel_light, NULL)) == NULL) {
		return;
	}
	if (panel_send(0x28) != NULL) {
		return;
	}
	IOSleep(PANEL_OFF_MS);
	panel_send(0x10);               /* (not taken: the screen is off all the same, and Sleep Out does no harm) */
	panel.asleep = true;
	panel.slept = mach_absolute_time();
	if (gPanelSleep > 1 && linkSleep.ready) {
		uint64_t due;

		clock_interval_to_deadline(PANEL_SETTLE_MS, NSEC_PER_MSEC, &due);
		thread_call_enter_delayed(linkSleep.call, due);
	}
	annibale_tl("fb power: panel asleep at=%llu us\n", micros(panel.slept));
}

/* AT_ONCE: nothing may run later (the machine goes back to the loader, or off): the panel is on on return. */
static void
panel_wake(bool at_once)
{
	uint64_t due;

	if (panel.asleep) {
		clock_interval_to_absolutetime_interval(PANEL_SETTLE_MS, NSEC_PER_MSEC, &due);
		due += panel.slept;
		while (mach_absolute_time() < due) {    /* (woken within 120 ms of falling asleep) */
			delay(1000);
		}
		if (linkSleep.call != NULL) {
			thread_call_cancel(linkSleep.call);
		}
		link_wake();
		panel.asleep = false;
		panel.dark = true;
		panel_send(0x11);
		delay(PANEL_AWAKE_US);
		clock_interval_to_deadline(PANEL_SETTLE_MS, NSEC_PER_MSEC, &due);
		annibale_tl("fb power: panel awake at=%llu us\n", micros(mach_absolute_time()));
		if (!at_once) {
			thread_call_enter_delayed(panel.light, due);
		}
	}
	if (panel.dark && at_once) {
		delay(PANEL_SETTLE_MS * 1000);
		panel.dark = false;
		panel_send(0x29);
	}
}
