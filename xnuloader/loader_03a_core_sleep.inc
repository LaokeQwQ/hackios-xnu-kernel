/* ------------------------------------------------------------------------ */
/* The loader's own core asleep between two looks at the running kernel      */

/*
 * While a kernel runs, this core only looks: at the kernel's heartbeat, the watchdog, the
 * storage mailbox and USB. In WFE it stays a running core for the firmware, and a cluster (and
 * with it the memory and the rails behind it) can only be switched down when every core of it
 * has asked for sleep. So once the start is over and the host is quiet, the core asks the
 * firmware for the states the vendor's own system uses (annibale.dts: medium-cluster0-c4 and above)
 * and is woken by its own timer. The last core to sleep speaks for its cluster (PSCI's OS-initiated
 * mode, which the kernel has chosen), and after each of its looks at the kernel that is this one. It
 * speaks for the whole chip too, when the kernel says that its devices allow it: system_sleeps.
 *
 * The state keeps the core's registers: the call returns like a WFI. What ends it is an
 * interrupt that reaches the core's interface, so the group has to be open for as long as the
 * core sleeps. DAIF stays masked, the interrupt is never taken: reprogramming the timer ends it.
 * Only this core's timer is let through, by this core's own redistributor frame. The shared
 * distributor belongs to the kernel and is not touched.
 */
#define CORE_SLEEP_PSCI_SUSPEND   0xC4000001u
#define CORE_SLEEP_DENIED         (-3)          /* another core of that level is awake */
#define CORE_SLEEP_STATE          0x00000004u   /* annibale.dts: medium-cluster0-c4 */
#define CORE_SLEEP_CLUSTER        0x01000054u   /* medium-cluster-cl5 */
#define CORE_SLEEP_SYSTEM         0x0200c354u   /* cluster-ss3 */
#define CORE_SLEEP_TIMER_INTID    27u           /* the virtual timer's private interrupt */
#define CORE_SLEEP_START_SECONDS  60            /* the kernel's start and its GIC setup are left alone */
#define CORE_SLEEP_USB_QUIET_MS   2000u         /* a host that just spoke is answered at once */
#define CORE_SLEEP_LINKED_MS      250u          /* longest wait for a host's command */
#define CORE_SLEEP_UNLINKED_MS    1000u         /* no host: only the kernel's return waits */
#define CORE_SLEEP_GIVE_UP        32u           /* sleeps in a row that did not last */

#define CORE_SLEEP_GICR_WAKER     0x0014u
#define CORE_SLEEP_WAKER_SLEEP    2u            /* ProcessorSleep: asked for */
#define CORE_SLEEP_WAKER_ASLEEP   4u            /* ChildrenAsleep: so it is */
#define CORE_SLEEP_GICR_TYPER     0x0008u
#define CORE_SLEEP_GICR_IGROUPR0  0x10080u
#define CORE_SLEEP_GICR_ISENABLER 0x10100u
#define CORE_SLEEP_GICR_ICENABLER 0x10180u
#define CORE_SLEEP_GICR_PRIORITY  0x10400u

static struct {
	uint64_t frame;                 /* this core's redistributor, 0: not set up */
	int refused;                    /* this run keeps to WFE */
	int off;                        /* "oem core-sleep off" */
	uint32_t depth;                 /* the deepest of core_sleep_states[] to ask for, whatever the kernel allows */
	uint32_t waker;                 /* as found: the firmware polls and may never have woken it */
	uint32_t enabled;               /* what the firmware had enabled in it */
	uint32_t group;
	uint8_t priority;
	uint64_t mask, timer_control, timer_compare;
	uint64_t naps, ticks;           /* slept to the timer, and for how long */
	uint64_t deep;                  /* those of them that took more than the core along */
	uint64_t cut_short, denied;     /* woken before it, and refused by the firmware */
	uint32_t in_a_row;
	int64_t last_status;
	uint64_t last_pending;
} core_sleep = { .depth = 2 };

static const uint32_t core_sleep_states[] = { CORE_SLEEP_STATE, CORE_SLEEP_CLUSTER, CORE_SLEEP_SYSTEM };

static int usb_connected;
static void fb_reply(const char *code, const char *text);

/* The redistributor's registers, each by its width. */
static uint64_t core_sleep_read64(uint64_t at) { return *(volatile uint64_t *)at; }
static uint32_t core_sleep_read32(uint64_t at) { return *(volatile uint32_t *)at; }
static uint8_t core_sleep_read8(uint64_t at) { return *(volatile uint8_t *)at; }
static void core_sleep_write32(uint64_t at, uint32_t v) { *(volatile uint32_t *)at = v; }
static void core_sleep_write8(uint64_t at, uint8_t v) { *(volatile uint8_t *)at = v; }

/* The interface's priority mask (ICC_PMR_EL1): sets it, answers what it was. */
static uint64_t
core_sleep_priority_mask(uint64_t mask)
{
	uint64_t was = READ_SYSREG(S3_0_C4_C6_0);

	__asm__ volatile ("msr S3_0_C4_C6_0, %0\nisb" : : "r" (mask));
	return was;
}

/* The interrupt group at this core's interface (ICC_IGRPEN1_EL1): open only while it sleeps. */
static void
core_sleep_interface(uint64_t open)
{
	__asm__ volatile ("dsb sy\nmsr S3_0_C12_C12_7, %0\nisb" : : "r" (open));
}

/* The interrupt that waits at the interface, without taking it (ICC_HPPIR1_EL1). */
static uint64_t
core_sleep_pending(void)
{
	return READ_SYSREG(S3_0_C12_C12_2);
}

static void
core_sleep_timer_save(void)
{
	core_sleep.timer_control = READ_SYSREG(CNTV_CTL_EL0);
	core_sleep.timer_compare = READ_SYSREG(CNTV_CVAL_EL0);
	__asm__ volatile ("msr cntv_ctl_el0, xzr\nisb");
}

static void
core_sleep_timer_restore(void)
{
	__asm__ volatile ("msr cntv_cval_el0, %0\nmsr cntv_ctl_el0, %1\nisb" : :
	    "r" (core_sleep.timer_compare), "r" (core_sleep.timer_control & 3));
}

static void
core_sleep_timer_set(uint64_t when)
{
	__asm__ volatile ("msr cntv_cval_el0, %0\nmsr cntv_ctl_el0, %1\nisb" : : "r" (when), "r" ((uint64_t)1));
}

static void
core_sleep_timer_clear(void)
{
	__asm__ volatile ("msr cntv_ctl_el0, xzr\nisb");
}

/* LC-SLEEP-BEGIN -- extracted verbatim by tools/tests/test-loader-core-sleep.py */
static uint64_t usb_last_activity_ticks;        /* the last event of the USB controller */
static int usb_resting;                         /* nobody looks at it (loader_06c_usb_rest.inc) */

static int
usb_active_within(uint64_t milliseconds)
{
	uint64_t freq = READ_SYSREG(CNTFRQ_EL0);

	return usb_last_activity_ticks != 0 && freq != 0 &&
	       READ_SYSREG(CNTVCT_EL0) - usb_last_activity_ticks < freq * milliseconds / 1000;
}

static uint64_t
core_sleep_frame(void)
{
	uint64_t mpidr = READ_SYSREG(MPIDR_EL1);
	uint32_t affinity = (uint32_t)((mpidr & 0xffffffu) | ((mpidr >> 8) & 0xff000000u));
	uint64_t stride = PLAT->gic_redist_stride != 0 ? PLAT->gic_redist_stride : 0x20000;
	uint64_t size = PLAT->gic_redist_size != 0 ? PLAT->gic_redist_size : 0x100000;

	for (uint64_t at = 0; at + stride <= size; at += stride) {
		uint64_t typer = core_sleep_read64(PLAT->gic_redist + at + CORE_SLEEP_GICR_TYPER);

		if ((uint32_t)(typer >> 32) == affinity) {
			return PLAT->gic_redist + at;
		}
		if ((typer & 0x10) != 0) {
			break;          /* the last frame */
		}
	}
	return 0;
}

/* Let this core's timer interrupt through, and nothing else. */
static int
core_sleep_arm(void)
{
	uint64_t frame = core_sleep_frame(), began = READ_SYSREG(CNTVCT_EL0);

	core_sleep.refused = 1;
	if (frame == 0) {
		return 0;
	}
	core_sleep.waker = core_sleep_read32(frame + CORE_SLEEP_GICR_WAKER);
	if ((core_sleep.waker & CORE_SLEEP_WAKER_ASLEEP) != 0) {
		core_sleep_write32(frame + CORE_SLEEP_GICR_WAKER, core_sleep.waker & ~CORE_SLEEP_WAKER_SLEEP);
		while ((core_sleep_read32(frame + CORE_SLEEP_GICR_WAKER) & CORE_SLEEP_WAKER_ASLEEP) != 0) {
			if (READ_SYSREG(CNTVCT_EL0) - began > READ_SYSREG(CNTFRQ_EL0) / 1000) {
				core_sleep_write32(frame + CORE_SLEEP_GICR_WAKER, core_sleep.waker);
				return 0;
			}
		}
	}
	core_sleep.enabled = core_sleep_read32(frame + CORE_SLEEP_GICR_ISENABLER);
	core_sleep.group = core_sleep_read32(frame + CORE_SLEEP_GICR_IGROUPR0);
	core_sleep.priority = core_sleep_read8(frame + CORE_SLEEP_GICR_PRIORITY + CORE_SLEEP_TIMER_INTID);
	core_sleep.mask = core_sleep_priority_mask(0xff);
	core_sleep_timer_save();
	core_sleep_write32(frame + CORE_SLEEP_GICR_ICENABLER, 0xffffffffu);
	core_sleep_write32(frame + CORE_SLEEP_GICR_IGROUPR0, core_sleep.group | 1u << CORE_SLEEP_TIMER_INTID);
	core_sleep_write8(frame + CORE_SLEEP_GICR_PRIORITY + CORE_SLEEP_TIMER_INTID, 0x80);
	core_sleep_write32(frame + CORE_SLEEP_GICR_ISENABLER, 1u << CORE_SLEEP_TIMER_INTID);
	core_sleep.frame = frame;
	core_sleep.refused = 0;
	return 1;
}

/* The firmware finds its interrupts and its timer as it left them. */
static void
core_sleep_disarm(void)
{
	uint64_t frame = core_sleep.frame;

	if (frame == 0) {
		return;
	}
	core_sleep_write32(frame + CORE_SLEEP_GICR_ICENABLER, 0xffffffffu);
	core_sleep_timer_restore();
	core_sleep_write8(frame + CORE_SLEEP_GICR_PRIORITY + CORE_SLEEP_TIMER_INTID, core_sleep.priority);
	core_sleep_write32(frame + CORE_SLEEP_GICR_IGROUPR0, core_sleep.group);
	core_sleep_write32(frame + CORE_SLEEP_GICR_ISENABLER, core_sleep.enabled);
	(void)core_sleep_priority_mask(core_sleep.mask);
	if ((core_sleep.waker & CORE_SLEEP_WAKER_ASLEEP) != 0) {
		core_sleep_write32(frame + CORE_SLEEP_GICR_WAKER, core_sleep.waker);
	}
	core_sleep.frame = 0;
}

static void
core_sleep_run_over(void)
{
	core_sleep_disarm();
	core_sleep.refused = 0;
	core_sleep.in_a_row = 0;
}

/* One sleep of at most the given time. 0: it was none, the caller waits its own way. */
static int
core_sleep_nap(uint64_t milliseconds, uint32_t depth)
{
	uint64_t freq = READ_SYSREG(CNTFRQ_EL0), began, slept;
	int64_t status;

	if (core_sleep.refused || core_sleep.off || freq == 0 || !held_irq_masked) {
		return 0;
	}
	if (core_sleep.frame == 0 && !core_sleep_arm()) {
		return 0;
	}
	began = READ_SYSREG(CNTVCT_EL0);
	core_sleep_timer_set(began + freq * milliseconds / 1000);
	core_sleep_interface(1);
	do {
		status = (int32_t)psci_call(CORE_SLEEP_PSCI_SUSPEND, core_sleep_states[depth], 0, 0);
	} while (status == CORE_SLEEP_DENIED && depth-- != 0);
	core_sleep.last_pending = core_sleep_pending();
	core_sleep_interface(0);
	core_sleep_timer_clear();
	slept = READ_SYSREG(CNTVCT_EL0) - began;
	core_sleep.last_status = status;
	if (status == 0 && slept >= freq / 1000) {
		core_sleep.naps++;
		core_sleep.deep += depth != 0;
		core_sleep.ticks += slept;
		core_sleep.in_a_row = 0;
		return 1;
	}
	if (status == 0) {
		core_sleep.cut_short++;
	} else {
		core_sleep.denied++;
	}
	if (++core_sleep.in_a_row >= CORE_SLEEP_GIVE_UP) {
		core_sleep_disarm();
		core_sleep.refused = 1;
	}
	return 0;
}

/* Between two rounds of the watch: asleep if the kernel is past its start and the host is quiet. */
static int
core_sleep_between_rounds(const struct kernel_live *live, uint64_t started, int arrived)
{
	int system = live != NULL && live->magic7 == KERNEL_LIVE_MAGIC7 && live->system_sleeps;
	uint32_t depth = system ? 2 : 1;

	if (!arrived || PLAT != &platform_annibale || seconds_since(started) < CORE_SLEEP_START_SECONDS ||
	    usb_active_within(CORE_SLEEP_USB_QUIET_MS)) {
		return 0;
	}
	/* (the kernel does not allow it with a cable in) */
	return core_sleep_nap(usb_connected && !usb_resting && !system ? CORE_SLEEP_LINKED_MS : CORE_SLEEP_UNLINKED_MS,
	    depth < core_sleep.depth ? depth : core_sleep.depth);
}
/* LC-SLEEP-END */

/* "oem core-sleep off|core|cluster|system", for comparisons within one start; "getvar core-sleep" says how it goes. */
static void
core_sleep_command(const char *word)
{
	core_sleep.off = str_eq(word, "off");
	core_sleep.depth = str_eq(word, "system") ? 2 : str_eq(word, "cluster") ? 1 : 0;
	fb_reply("OKAY", core_sleep.off ? "off" : core_sleep.refused ? "refused" : word);
}

static void
core_sleep_report(void)
{
	uint32_t mark = log_len;
	uint64_t per_ms = READ_SYSREG(CNTFRQ_EL0) / 1000;

	/* the reply holds 59 characters */
	print("%s%d n=%d deep=%d ms=%d short=%d denied=%d r=%x",
	    core_sleep.off ? "off" : core_sleep.refused ? "refused" : "on", (uint64_t)core_sleep.depth, core_sleep.naps,
	    core_sleep.deep, per_ms != 0 ? core_sleep.ticks / per_ms : 0, core_sleep.cut_short, core_sleep.denied,
	    (uint64_t)(uint32_t)core_sleep.last_status);
	log_buf[log_len] = 0;
	fb_reply("OKAY", log_buf + mark);
	log_len = mark;
}
