/*
 * The keys' interrupt: part of annibale_buttons.c.
 *
 * A PMIC peripheral latches an edge of its input and says so over the bus; the arbiter keeps that per
 * channel and raises one line for all channels of a system (periph_irq). The line goes through the
 * always-on power domain controller, pin 1 of which is SPI 746 (qcom,pdc-ranges <0 0x2e9 0x33>), so that
 * it also reaches a processor complex that is switched off. The peripheral says nothing more until its
 * latch is cleared, which is a transfer on the bus and is left to the thread.
 *
 * Registers: Linux drivers/spmi/spmi-pmic-arb.c (version 7) and drivers/irqchip/qcom-pdc.c.
 */
#define KEY_INTID               (32u + 745u + 1u)
#define PDC_PHYS                0x0b220000UL
#define PDC_PIN                 1u
#define PDC_ENABLE              0x0010u
#define PDC_CONFIG(pin)         (0x0110u + 4u * (pin))
#define PDC_CONFIG_TYPE         7u
#define PDC_TYPE_LEVEL_HIGH     4u
#define PDC_CONFIG_ENABLE       (1u << 3)       /* from version 3.2 on; before it, a bit per pin at PDC_ENABLE */
#define PDC_VERSION             0x1000u
#define PDC_VERSION_3_2         0x30200u

#define CH_WDATA0               0x10
#define CH_WDATA1               0x14
#define CH_ACC_ENABLE           0x100
#define CH_IRQ_STATUS           0x104
#define CH_IRQ_CLEAR            0x108
#define OPC_EXT_WRITEL          0
#define REG_INT_LATCHED_CLR     0x14
#define KEY_REST_MS             1000u           /* a look in case an edge was missed */
#define KEY_MASKED_DARK_MS      250u            /* common-beat poll while shared IRQ is in stray cooldown */
#define KEY_UNMASK_MIN_MS       200u            /* initial cooldown before re-arming shared SPMI0 IRQ */
#define KEY_UNMASK_MAX_MS       5000u           /* ceiling for backoff while another EE0 peripheral holds line */
#define KEY_SYNTH_GUARD_MS      100u            /* ignore trailing release edge after a tracked release */
#define KEY_STRAYS              64u

extern kern_return_t gic_v3_spi_attach(uint32_t intid, bool edge, void (*handler)(void *context, uint32_t intid), void *context);
extern void gic_v3_spi_mask(uint32_t intid);
extern void gic_v3_spi_unmask(uint32_t intid);

enum { KEY_CHANNEL_PON, KEY_CHANNEL_PIN, KEY_CHANNELS };
struct key_latched {
	uint8_t pon;
	uint8_t pin;
};
static vm_offset_t key_channel[KEY_CHANNELS];   /* the write channels of `pon' and `pin' */
static uint32_t key_rung;               /* interrupts of ours so far; the event the thread waits for */
static uint32_t key_probe_rung;         /* key_rung after boot self-test probe */
static uint32_t key_strays;             /* interrupts in a row that were of neither channel */
static bool key_trusted;                /* one has arrived: the line works */
static bool key_irq_masked;             /* temporarily masked after KEY_STRAYS consecutive foreign IRQs */
static uint64_t key_unmask_at;          /* thread-owned deadline to unmask KEY_INTID after cooldown */
static uint32_t key_unmask_ms = KEY_UNMASK_MIN_MS;
static uint32_t key_irq_ours, key_irq_strays_total, key_irq_masks, key_irq_rearms, key_latched_taps;

/* Interrupt context. The arbiter's latch is cleared here, which lowers the line; the peripheral's by the thread. */
static void
key_interrupt(__unused void *context, uint32_t intid)
{
	bool ours = false;

	for (unsigned i = 0; i < KEY_CHANNELS; i++) {
		uint32_t status = key_channel[i] != 0 ? rd(key_channel[i] + CH_IRQ_STATUS) : 0;

		if (status != 0) {
			wr(key_channel[i] + CH_IRQ_CLEAR, status);
			ours = true;
		}
	}
	__builtin_arm_dsb(0xf);
	if (ours) {
		key_strays = 0;
		os_atomic_inc(&key_irq_ours, relaxed);
		os_atomic_inc(&key_rung, release);
		thread_wakeup((event_t)&key_rung);
	} else {
		os_atomic_inc(&key_irq_strays_total, relaxed);
		if (++key_strays >= KEY_STRAYS) {
			gic_v3_spi_mask(intid);
			os_atomic_inc(&key_irq_masks, relaxed);
			os_atomic_store(&key_irq_masked, true, release);
			thread_wakeup((event_t)&key_rung);
		}
	}
}

/* Write 1 to 4 registers of a peripheral through its own channel. NULL, or what went wrong. */
static const char *
spmi_write(vm_offset_t channel, uint8_t reg, uint32_t bytes, uint32_t count)
{
	uint64_t start, interval;
	uint32_t status;

	nanoseconds_to_absolutetime(READ_TIMEOUT_US * (uint64_t)NSEC_PER_USEC, &interval);
	annibale_spmi_lock();
	wr(channel + CH_WDATA0, bytes);
	wr(channel + CH_CMD, CMD_OPC(OPC_EXT_WRITEL) | CMD_REG(reg) | (count - 1));
	start = mach_absolute_time();
	do {
		status = rd(channel + CH_STATUS);
	} while (!(status & STATUS_DONE) && mach_absolute_time() - start < interval);
	annibale_spmi_unlock();
	return status == STATUS_DONE ? NULL : (status & STATUS_DONE) ? "refused" : "no answer from the arbiter";
}

/* Both edges of the inputs in `mask' from now on. The other inputs of the peripheral keep their setup. */
static bool
key_input_on(unsigned which, const struct peripheral *p, uint8_t mask)
{
	uint8_t setup[3], enabled = 0;
	const char *problem;
	vm_offset_t channel;

	if (!p->found || !p->exact || p->owner != ARB_SYSTEM) {
		return false;
	}
	channel = ml_io_map(ARB_CHNLS_PHYS + 0x1000UL * p->channel, 0x1000);
	if (channel == 0) {
		return false;
	}
	problem = spmi_read(p, REG_INT_SET_TYPE, setup, sizeof(setup));
	if (problem == NULL) {
		problem = spmi_write(channel, REG_INT_SET_TYPE,
		    (uint32_t)(setup[0] | mask) | (uint32_t)(setup[1] | mask) << 8 | (uint32_t)(setup[2] | mask) << 16, 3);
	}
	if (problem == NULL) {
		wr(channel + CH_IRQ_CLEAR, mask);
		wr(channel + CH_ACC_ENABLE, 1);
		key_channel[which] = channel;
		problem = spmi_write(channel, REG_INT_LATCHED_CLR, (uint32_t)mask | (uint32_t)mask << 8, 2);    /* and "enable set" */
	}
	if (problem == NULL) {
		problem = spmi_read(p, REG_INT_ENABLED, &enabled, 1);
	}
	printf("buttons: %s: interrupts enabled %#x%s%s\n", p->name, enabled, problem != NULL ? ": " : "", problem != NULL ? problem : "");
	if (problem != NULL || (enabled & mask) != mask) {
		key_channel[which] = 0;
		return false;
	}
	return true;
}

/* The power domain controller lets the line through. */
static bool
key_line_on(void)
{
	vm_offset_t pdc = ml_io_map(PDC_PHYS, 0x2000);
	uint32_t version, config;

	if (pdc == 0) {
		return false;
	}
	version = rd(pdc + PDC_VERSION);
	config = rd(pdc + PDC_CONFIG(PDC_PIN));
	wr(pdc + PDC_CONFIG(PDC_PIN), (config & ~PDC_CONFIG_TYPE) | PDC_TYPE_LEVEL_HIGH |
	    (version >= PDC_VERSION_3_2 ? PDC_CONFIG_ENABLE : 0));
	if (version < PDC_VERSION_3_2) {
		wr(pdc + PDC_ENABLE, rd(pdc + PDC_ENABLE) | 1u << PDC_PIN);
	}
	__builtin_arm_dsb(0xf);
	printf("buttons: power domain controller %#x, pin %u: %#x, now %#x\n", version, PDC_PIN, config, rd(pdc + PDC_CONFIG(PDC_PIN)));
	return true;
}

/* Lets the peripheral interrupt again. It does not if the write is lost, which happens (annibale_haptic.c). */
static void
key_latch_clear(unsigned channel, uint32_t bits)
{
	for (unsigned tries = 0; key_channel[channel] != 0 && tries < 4 &&
	    spmi_write(key_channel[channel], REG_INT_LATCHED_CLR, bits, 1) != NULL; tries++) {
	}
}

/*
 * Does the line work? The pad of the volume key is high at rest: made to count as a level for a moment, it
 * interrupts without anybody pressing a key.
 */
static void
key_line_prove(void)
{
	uint8_t type;

	if (key_channel[KEY_CHANNEL_PIN] == 0 || spmi_read(&pin, REG_INT_SET_TYPE, &type, 1) != NULL) {
		return;
	}
	(void)spmi_write(key_channel[KEY_CHANNEL_PIN], REG_INT_SET_TYPE, (uint32_t)(type & ~GPIO_LEVEL), 1);
	for (unsigned i = 0; i < 50 && os_atomic_load(&key_rung, acquire) == 0; i++) {
		delay(100);
	}
	(void)spmi_write(key_channel[KEY_CHANNEL_PIN], REG_INT_SET_TYPE, type, 1);
	key_latch_clear(KEY_CHANNEL_PIN, GPIO_LEVEL);
	key_probe_rung = os_atomic_load(&key_rung, acquire);
	if (key_probe_rung != 0) {
		os_atomic_store(&key_trusted, true, release);
	}
}

static void
key_interrupts_on(void)
{
	uint8_t keys = (power.usable ? PON_KPDPWR : 0) | (volume_down.usable ? PON_RESIN : 0);
	bool any = keys != 0 && key_input_on(KEY_CHANNEL_PON, &pon, keys);

	any |= volume_up.usable && key_input_on(KEY_CHANNEL_PIN, &pin, GPIO_LEVEL);
	if (any && key_line_on() && gic_v3_spi_attach(KEY_INTID, false, key_interrupt, NULL) == KERN_SUCCESS) {
		key_line_prove();
		printf("buttons: a key interrupts (%s); until the first has, they are looked at every %u ms\n",
		    os_atomic_load(&key_rung, acquire) != 0 ? "tried" : "not seen yet", POLL_MS);
	} else {
		printf("buttons: no interrupt: they are looked at every %u ms\n", POLL_MS);
	}
}

/* Sleep for KEY_REST_MS only when every usable key peripheral has its IRQ armed. */
static bool
key_all_usable_armed(void)
{
	if ((power.usable || volume_down.usable) && key_channel[KEY_CHANNEL_PON] == 0) {
		return false;
	}
	if (volume_up.usable && key_channel[KEY_CHANNEL_PIN] == 0) {
		return false;
	}
	return true;
}

/* Before a look: recover from stray cooldown if due, capture peripheral latches, and re-arm them. */
static void
key_interrupts_rearm(uint32_t *answered, struct key_latched *latched)
{
	uint32_t rung;

	latched->pon = 0;
	latched->pin = 0;
	if (os_atomic_load(&key_irq_masked, acquire)) {
		uint64_t now = mach_absolute_time();

		if (key_unmask_at == 0) {
			uint64_t interval = 0;

			nanoseconds_to_absolutetime((uint64_t)key_unmask_ms * NSEC_PER_MSEC, &interval);
			key_unmask_at = now + interval;
			key_unmask_ms = key_unmask_ms < KEY_UNMASK_MAX_MS / 2u ? key_unmask_ms * 2u : KEY_UNMASK_MAX_MS;
		} else if (now >= key_unmask_at) {
			/* Drop stale latches accumulated while masked; held keys still read via RT_STATUS. */
			if (key_channel[KEY_CHANNEL_PON] != 0) {
				key_latch_clear(KEY_CHANNEL_PON, PON_KPDPWR | PON_RESIN);
			}
			if (key_channel[KEY_CHANNEL_PIN] != 0) {
				key_latch_clear(KEY_CHANNEL_PIN, GPIO_LEVEL);
			}
			key_strays = 0;
			key_unmask_at = 0;
			os_atomic_store(&key_irq_masked, false, release);
			gic_v3_spi_unmask(KEY_INTID);
			key_irq_rearms++;
		}
	}
	rung = os_atomic_load(&key_rung, acquire);
	if (rung == *answered) {
		return;
	}
	*answered = rung;
	key_unmask_ms = KEY_UNMASK_MIN_MS;
	os_atomic_store(&key_trusted, true, release);
	if (key_channel[KEY_CHANNEL_PON] != 0) {
		(void)spmi_read(&pon, REG_INT_LATCHED, &latched->pon, 1);
		key_latch_clear(KEY_CHANNEL_PON, PON_KPDPWR | PON_RESIN);
	}
	if (key_channel[KEY_CHANNEL_PIN] != 0) {
		(void)spmi_read(&pin, REG_INT_LATCHED, &latched->pin, 1);
		key_latch_clear(KEY_CHANNEL_PIN, GPIO_LEVEL);
	}
}

/* Until the next look. At rest that is an interrupt's to end; a key that moves or is held is watched. */
static void
key_wait(uint32_t answered, bool resting)
{
	bool masked = os_atomic_load(&key_irq_masked, acquire);
	uint64_t deadline = 0;

	if (resting) {
		if (masked) {
			deadline = annibale_rest_deadline(POLL_MS, KEY_MASKED_DARK_MS);
			if (key_unmask_at != 0 && (deadline == 0 || key_unmask_at < deadline)) {
				deadline = key_unmask_at;
			}
		} else if (os_atomic_load(&key_trusted, acquire) && key_all_usable_armed()) {
			deadline = annibale_rest_deadline(KEY_REST_MS, KEY_REST_MS);
		}
	}
	if (deadline == 0) {
		delay_for_interval(POLL_MS, NSEC_PER_MSEC);
		return;
	}
	assert_wait_deadline((event_t)&key_rung, THREAD_UNINT, deadline);
	if (os_atomic_load(&key_rung, acquire) != answered ||
	    (!masked && os_atomic_load(&key_irq_masked, acquire))) {
		clear_wait(current_thread(), THREAD_AWAKENED);
	} else {
		thread_block(THREAD_CONTINUE_NULL);
	}
}
