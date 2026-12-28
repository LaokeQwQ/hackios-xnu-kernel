/*
 * P25: Controlled first-attach USB hotplug polling for xnuloader (annibale / SM8750).
 *
 * Background (docs/analysis/2026-12-11-usb-hotplug-after-boot.md,
 * docs/plan/2026-12-21-power-sleep-usb-design.md §7):
 *   Qualcomm's UsbConfigDxe detects cable insertion via a 100 ms periodic UEFI timer event
 *   (callback RVA 0x4740, handle stored at image_base + 0x147c0). While XNU runs or after
 *   a resource-held return, loader core 0 masks DAIF and clears ICC_IGRPEN1_EL1, stopping
 *   the timer interrupt so late-plugged cables never enumerate.
 *
 * Safety contract:
 *   - Strictly disabled unless explicitly armed on annibale, with USB started, zero faults,
 *     zero holds, zero endpoint isolation, zero in-flight requests, and zero native-USB
 *     handoff (usb_handed_off == 0) / usb_resting == 0.
 *   - Prefers a bounded Mu-side PollPortOnce protocol (no raw event/callback pointers).
 *   - Diagnostic fallback validates QCOM_USB_CONFIG_PROTOCOL revision (0x20001), interface
 *     offset (+0x14408 or +0x142e0), PE/COFF header (MZ, PE, AArch64, SizeOfImage), live
 *     event handle slot (+0x147c0 re-read every pass, never cached), and Mu AArch64 IEVENT
 *     invariants (signature "evnt", EVT_TIMER|EVT_NOTIFY_SIGNAL, SignalCount==0,
 *     TPL_CALLBACK, NotifyFunction == base+0x4740, NotifyContext == NULL).
 *   - Captures DAIF and ICC_IGRPEN1_EL1 before and after dispatch: if firmware unmasks IRQs
 *     while loader holds them masked, immediately re-masks and permanently latches
 *     USB_HP_ERR_IRQ_UNMASKED_BY_CALLBACK for the rest of this boot.
 *   - Handles first connection only (USB_HP_CONNECTED_ONCE latches permanently until cold
 *     boot). Charger-only ports (DCP/floating/unknown) never force device mode.
 *   - Wired into loader.c, loader_03_ufs_block_watch.inc, and loader_06_usb_entry.inc.
 *     Defaults to Mu PollPortOnce only; diagnostic QCOM_USB_CONFIG_PROTOCOL fallback
 *     requires explicit "oem usb-hotplug diag" before kernel launch.
 */

static uint64_t
usb_hp_now_tick(void)
{
	return READ_SYSREG(CNTVCT_EL0);
}

static void
usb_hp_irq_snapshot(uint64_t *daif, uint64_t *grp1)
{
	*daif = READ_SYSREG(DAIF);
	*grp1 = READ_SYSREG(S3_0_C12_C12_7);
}

static void
usb_hp_irq_remask(void)
{
	__asm__ volatile ("msr daifset, #0xf\nmsr S3_0_C12_C12_7, %0\nisb" : : "r" ((uint64_t)0));
}

/* HP-BEGIN -- extracted verbatim by tools/tests/test-loader-usb-hotplug.py. */

#define QCOM_USB_CONFIG_PROTOCOL_GUID \
	{ 0xe722b03fU, 0xb250U, 0x42ceU, { 0x8e, 0xbd, 0x5b, 0xd5, 0x18, 0x12, 0xd0, 0x37 } }

#define ANNIBALE_USB_HOTPLUG_POLL_GUID \
	{ 0x6f31c9a2U, 0x4b18U, 0x4d7eU, { 0x91, 0x2c, 0x8a, 0x54, 0xe3, 0x0b, 0x72, 0x19 } }

#define USB_CONFIG_EXPECTED_REV          0x00020001ULL
#define USB_CONFIG_FN_OFFSET             0x30U
#define USB_CONFIG_FN_RVA                0x159cU
#define USB_CONFIG_IFACE_RVA_PRI         0x14408U
#define USB_CONFIG_IFACE_RVA_ALT         0x142e0U
#define USB_CONFIG_EVENT_SLOT_RVA        0x147c0U
#define USB_CONFIG_CALLBACK_RVA          0x4740U

#define USB_HP_IEVENT_SIGNATURE          0x746e7665U   /* "evnt" little-endian */
#define USB_HP_IEVENT_TYPE_TIMER_SIGNAL  0x80000200U   /* EVT_TIMER | EVT_NOTIFY_SIGNAL */
#define USB_HP_TPL_CALLBACK              8ULL
#define USB_HP_PE_MACHINE_ARM64          0xAA64U
#define USB_HP_MIN_INTERVAL_MS           100ULL
#define USB_HP_MIN_BUDGET_US             50000ULL      /* require >= 50 ms remaining budget */
#define USB_HP_MAX_DISPATCH_US           250000ULL     /* latch error if a single dispatch exceeds 250 ms */
#define USB_HP_MU_PROTO_VERSION          1U

#define EFI_NOT_READY_STATUS             (EFI_ERROR_BIT | 6ULL)
#define EFI_UNSUPPORTED_STATUS           (EFI_ERROR_BIT | 3ULL)

enum usb_hp_state {
	USB_HP_DISABLED       = 0,
	USB_HP_ARMED          = 1,
	USB_HP_DISPATCHING    = 2,
	USB_HP_AWAIT_DEVICE   = 3,
	USB_HP_CONNECTED_ONCE = 4,
};

enum usb_hp_ctx {
	USB_HP_CTX_NONE          = 0,
	USB_HP_CTX_WATCH_IDLE    = 1,   /* lc_watch_round after exit/budget/pet/block checks */
	USB_HP_CTX_CMD_LOOP_IDLE = 2,   /* outermost idle command-loop wait (not usb_rx/tx/menu) */
};

enum usb_hp_port_role {
	USB_HP_ROLE_UNKNOWN      = 0,
	USB_HP_ROLE_DETACHED     = 1,
	USB_HP_ROLE_DEVICE_HOST  = 2,   /* SDP/CDP data host attached */
	USB_HP_ROLE_CHARGER_ONLY = 3,   /* DCP / floating / non-data charger */
	USB_HP_ROLE_HOST_PARTNER = 4,   /* UFP / accessory (not device mode) */
};

enum usb_hp_err {
	USB_HP_ERR_NONE                     = 0,
	USB_HP_ERR_NOT_ANNIBALE             = 1,
	USB_HP_ERR_NO_USB                   = 2,
	USB_HP_ERR_HANDED_OFF               = 3,
	USB_HP_ERR_USB_RESTING              = 4,
	USB_HP_ERR_HELD                     = 5,
	USB_HP_ERR_FAULT                    = 6,
	USB_HP_ERR_ENDPOINT_LOST            = 7,
	USB_HP_ERR_IN_FLIGHT                = 8,
	USB_HP_ERR_BAD_CTX                  = 9,
	USB_HP_ERR_BAD_FIRMWARE             = 10,
	USB_HP_ERR_BAD_EVENT                = 11,
	USB_HP_ERR_IRQ_UNMASKED_BY_CALLBACK = 12,
	USB_HP_ERR_BUDGET_INSUFFICIENT      = 13,
	USB_HP_ERR_DISPATCH_OVERRUN         = 14,
	USB_HP_ERR_CALLBACK_ERROR           = 15,
	USB_HP_ERR_GEN_MISMATCH             = 16,
	USB_HP_ERR_REENTRANT                = 17,
	USB_HP_ERR_CHARGER_ONLY             = 18,
};

/* Mu AArch64 IEVENT prefix (MdeModulePkg/Core/Dxe/Event/Event.h:37). */
struct usb_hp_ievent {
	uint32_t signature;        /* +0x00: "evnt" */
	uint32_t pad04;            /* +0x04 */
	uint32_t type;             /* +0x08: 0x80000200 */
	uint32_t signal_count;     /* +0x0c: 0 when idle */
	void    *signal_link_f;    /* +0x10 */
	void    *signal_link_b;    /* +0x18 */
	uint64_t notify_tpl;       /* +0x20: 8 (TPL_CALLBACK) */
	void    *notify_function;  /* +0x28: image_base + 0x4740 */
	void    *notify_context;   /* +0x30: NULL */
};

_Static_assert(offsetof(struct usb_hp_ievent, type) == 0x08U, "IEVENT.Type offset");
_Static_assert(offsetof(struct usb_hp_ievent, signal_count) == 0x0cU, "IEVENT.SignalCount offset");
_Static_assert(offsetof(struct usb_hp_ievent, notify_tpl) == 0x20U, "IEVENT.NotifyTpl offset");
_Static_assert(offsetof(struct usb_hp_ievent, notify_function) == 0x28U, "IEVENT.NotifyFunction offset");
_Static_assert(offsetof(struct usb_hp_ievent, notify_context) == 0x30U, "IEVENT.NotifyContext offset");

struct usb_hp_mu_result {
	efi_status fw_status;
	uint32_t   dispatched;
	uint32_t   port_changed;
	uint32_t   port_role;      /* enum usb_hp_port_role */
	uint32_t   current_gen;
	uint32_t   elapsed_us;
};

struct usb_hp_mu_protocol {
	uint32_t version;
	uint32_t reserved;
	efi_status (EFIAPI *poll_port_once)(struct usb_hp_mu_protocol *self, uint32_t controller,
	    uint32_t expected_gen, uint64_t budget_us, struct usb_hp_mu_result *out);
};

struct usb_hp_runtime {
	int      state;
	int      backend;              /* 0=none, 1=mu_poll_once, 2=diag_signal_event */
	int      latched_err;
	int      last_skip_reason;
	int      port_role;
	int      charger_latched;
	uint32_t expected_gen;
	uint32_t dispatch_count;
	uint32_t not_ready_count;
	uint64_t image_base;
	uint64_t image_size;
	uint64_t last_end_tick;
	uint64_t total_dispatch_ticks;
	uint64_t max_dispatch_ticks;
	uint64_t last_dispatch_ticks;
	struct usb_hp_mu_protocol *mu_proto;
};

static struct usb_hp_runtime usb_hp;

static uint16_t
usb_hp_rd16(uintptr_t addr)
{
	uint16_t v;
	__builtin_memcpy(&v, (const void *)addr, sizeof(v));
	return v;
}

static uint32_t
usb_hp_rd32(uintptr_t addr)
{
	uint32_t v;
	__builtin_memcpy(&v, (const void *)addr, sizeof(v));
	return v;
}

static uint64_t
usb_hp_rd64(uintptr_t addr)
{
	uint64_t v;
	__builtin_memcpy(&v, (const void *)addr, sizeof(v));
	return v;
}

static int
usb_hp_validate_pe_image(uintptr_t base, uint64_t min_cover, uint64_t *size_out)
{
	if (base == 0 || (base & 0xfffULL) != 0) {
		return 0;
	}
	if (usb_hp_rd16(base) != 0x5A4DU) {   /* "MZ" */
		return 0;
	}
	uint32_t pe_off = usb_hp_rd32(base + 0x3cU);
	if (pe_off < 0x40U || pe_off > 0x1000U || (pe_off & 3U) != 0) {
		return 0;
	}
	if (usb_hp_rd32(base + pe_off) != 0x00004550U) {   /* "PE\0\0" */
		return 0;
	}
	uint16_t machine = usb_hp_rd16(base + pe_off + 4U);
	uint16_t opt_size = usb_hp_rd16(base + pe_off + 20U);
	if (machine != USB_HP_PE_MACHINE_ARM64 || opt_size < 0x40U) {
		return 0;
	}
	uint16_t opt_magic = usb_hp_rd16(base + pe_off + 24U);
	if (opt_magic != 0x020bU) {   /* PE32+ */
		return 0;
	}
	uint32_t size_of_image = usb_hp_rd32(base + pe_off + 24U + 56U);
	if ((uint64_t)size_of_image < min_cover || size_of_image > (16U << 20)) {
		return 0;
	}
	*size_out = (uint64_t)size_of_image;
	return 1;
}

static int
usb_hp_validate_usbconfig_iface(const void *iface, uint64_t *base_out, uint64_t *size_out)
{
	if (iface == NULL) {
		return 0;
	}
	uintptr_t if_addr = (uintptr_t)iface;
	if ((if_addr & 7U) != 0) {
		return 0;
	}
	uint64_t rev = usb_hp_rd64(if_addr);
	if (rev != USB_CONFIG_EXPECTED_REV) {
		return 0;
	}
	uint64_t fn = usb_hp_rd64(if_addr + USB_CONFIG_FN_OFFSET);
	if (fn < USB_CONFIG_FN_RVA || (fn & 3ULL) != 0) {
		return 0;
	}
	uint64_t base = fn - USB_CONFIG_FN_RVA;
	if (base == 0 || (base & 0xfffULL) != 0) {
		return 0;
	}
	if (if_addr < base) {
		return 0;
	}
	uint64_t if_rva = (uint64_t)if_addr - base;
	if (if_rva != USB_CONFIG_IFACE_RVA_PRI && if_rva != USB_CONFIG_IFACE_RVA_ALT) {
		return 0;
	}
	uint64_t min_cover = USB_CONFIG_EVENT_SLOT_RVA + sizeof(void *);
	if (if_rva + 0x38ULL > min_cover) {
		min_cover = if_rva + 0x38ULL;
	}
	uint64_t img_sz = 0;
	if (!usb_hp_validate_pe_image((uintptr_t)base, min_cover, &img_sz)) {
		return 0;
	}
	*base_out = base;
	*size_out = img_sz;
	return 1;
}

static void *
usb_hp_validate_live_event(uint64_t base)
{
	if (base == 0) {
		return NULL;
	}
	uint64_t raw_ev = usb_hp_rd64((uintptr_t)(base + USB_CONFIG_EVENT_SLOT_RVA));
	if (raw_ev == 0 || (raw_ev & 7ULL) != 0) {
		return NULL;
	}
	const struct usb_hp_ievent *ev = (const struct usb_hp_ievent *)(uintptr_t)raw_ev;
	if (ev->signature != USB_HP_IEVENT_SIGNATURE) {
		return NULL;
	}
	if (ev->type != USB_HP_IEVENT_TYPE_TIMER_SIGNAL) {
		return NULL;
	}
	if (ev->signal_count != 0U) {
		return NULL;
	}
	if (ev->notify_tpl != USB_HP_TPL_CALLBACK) {
		return NULL;
	}
	if ((uint64_t)(uintptr_t)ev->notify_function != base + USB_CONFIG_CALLBACK_RVA) {
		return NULL;
	}
	if (ev->notify_context != NULL) {
		return NULL;
	}
	return (void *)(uintptr_t)raw_ev;
}

static void
usb_hp_latch_disable(int err)
{
	if (usb_hp.latched_err == USB_HP_ERR_NONE) {
		usb_hp.latched_err = err;
	}
	usb_hp.state = USB_HP_DISABLED;
}

/*
 * Prepare hotplug state once before kernel handoff (after usb_start() succeeds).
 * Tries Mu's bounded PollPortOnce protocol first, then falls back to diagnostic
 * QCOM_USB_CONFIG_PROTOCOL identity verification when allow_diag_fallback is nonzero.
 */
static int
usb_hp_init(int is_annibale, int allow_diag_fallback)
{
	static const efi_guid mu_guid = ANNIBALE_USB_HOTPLUG_POLL_GUID;
	static const efi_guid cfg_guid = QCOM_USB_CONFIG_PROTOCOL_GUID;

	__builtin_memset(&usb_hp, 0, sizeof(usb_hp));
	if (!is_annibale) {
		usb_hp_latch_disable(USB_HP_ERR_NOT_ANNIBALE);
		return 0;
	}
	if (usb_handed_off) {
		usb_hp_latch_disable(USB_HP_ERR_HANDED_OFF);
		return 0;
	}
	if (USB == NULL) {
		usb_hp_latch_disable(USB_HP_ERR_NO_USB);
		return 0;
	}
	if (usb_connected) {
		usb_hp.state = USB_HP_CONNECTED_ONCE;
		return 1;
	}

	void *iface = NULL;
	if (BS != NULL && BS->locate_protocol != NULL &&
	    !EFI_ERROR(BS->locate_protocol(&mu_guid, NULL, &iface)) && iface != NULL) {
		struct usb_hp_mu_protocol *mp = (struct usb_hp_mu_protocol *)iface;
		if (mp->version == USB_HP_MU_PROTO_VERSION && mp->poll_port_once != NULL) {
			usb_hp.mu_proto = mp;
			usb_hp.backend = 1;
			usb_hp.state = USB_HP_ARMED;
			return 1;
		}
	}

	if (!allow_diag_fallback || BS == NULL || BS->locate_protocol == NULL || BS->signal_event == NULL) {
		usb_hp_latch_disable(USB_HP_ERR_BAD_FIRMWARE);
		return 0;
	}
	iface = NULL;
	if (EFI_ERROR(BS->locate_protocol(&cfg_guid, NULL, &iface)) || iface == NULL) {
		usb_hp_latch_disable(USB_HP_ERR_BAD_FIRMWARE);
		return 0;
	}
	uint64_t base = 0, img_sz = 0;
	if (!usb_hp_validate_usbconfig_iface(iface, &base, &img_sz)) {
		usb_hp_latch_disable(USB_HP_ERR_BAD_FIRMWARE);
		return 0;
	}
	if (usb_hp_validate_live_event(base) == NULL) {
		usb_hp_latch_disable(USB_HP_ERR_BAD_EVENT);
		return 0;
	}
	usb_hp.image_base = base;
	usb_hp.image_size = img_sz;
	usb_hp.backend = 2;
	usb_hp.state = USB_HP_ARMED;
	return 1;
}

static void
usb_hp_note_connected(void)
{
	usb_hp.state = USB_HP_CONNECTED_ONCE;
}

/*
 * Check whether a single hotplug poll is permitted right now, and if so execute at most
 * one bounded dispatch. Returns 1 if a dispatch ran, 0 if skipped/disabled.
 *
 * Callers pass current counter tick, counter frequency, remaining safe budget in us,
 * current IRQ-mask state (irq_must_stay_masked), and hooks for reading/reasserting
 * DAIF + ICC_IGRPEN1_EL1 via usb_hp_irq_snapshot / usb_hp_irq_remask.
 */
static int
usb_hp_poll_once(int ctx, uint64_t now_tick, uint64_t freq, uint64_t remain_budget_us,
    int irq_must_stay_masked, int active_recent)
{
	if (usb_hp.state == USB_HP_DISABLED || usb_hp.state == USB_HP_CONNECTED_ONCE) {
		return 0;
	}
	if (usb_hp.state == USB_HP_DISPATCHING) {
		usb_hp_latch_disable(USB_HP_ERR_REENTRANT);
		return 0;
	}
	if (usb_handed_off) {
		usb_hp_latch_disable(USB_HP_ERR_HANDED_OFF);
		return 0;
	}
	if (firmware_fault) {
		usb_hp_latch_disable(USB_HP_ERR_FAULT);
		return 0;
	}
	if (usb_out_lost || usb_in_lost) {
		usb_hp_latch_disable(USB_HP_ERR_ENDPOINT_LOST);
		return 0;
	}
	if (usb_connected) {
		usb_hp.state = USB_HP_CONNECTED_ONCE;
		return 0;
	}
	if (ctx != USB_HP_CTX_WATCH_IDLE && ctx != USB_HP_CTX_CMD_LOOP_IDLE) {
		usb_hp.last_skip_reason = USB_HP_ERR_BAD_CTX;
		return 0;
	}
	if (USB == NULL) {
		usb_hp.last_skip_reason = USB_HP_ERR_NO_USB;
		return 0;
	}
	if (usb_resting) {
		usb_hp.last_skip_reason = USB_HP_ERR_USB_RESTING;
		return 0;
	}
	if (ctx == USB_HP_CTX_WATCH_IDLE) {
		if (!active_watch) {
			usb_hp.last_skip_reason = USB_HP_ERR_HELD;
			return 0;
		}
	} else if (kernel_resources_held) {
		usb_hp.last_skip_reason = USB_HP_ERR_HELD;
		return 0;
	}
	if (usb_out_owned || usb_in_owned || usb_rx_queued || usb_command_bytes > 0 || active_recent) {
		usb_hp.last_skip_reason = USB_HP_ERR_IN_FLIGHT;
		return 0;
	}
	if (freq == 0 || remain_budget_us < USB_HP_MIN_BUDGET_US) {
		usb_hp.last_skip_reason = USB_HP_ERR_BUDGET_INSUFFICIENT;
		return 0;
	}
	uint64_t min_interval_ticks = (freq * USB_HP_MIN_INTERVAL_MS) / 1000ULL;
	if (usb_hp.last_end_tick != 0 && now_tick >= usb_hp.last_end_tick &&
	    (now_tick - usb_hp.last_end_tick) < min_interval_ticks) {
		return 0;
	}

	int prev_state = usb_hp.state;
	usb_hp.state = USB_HP_DISPATCHING;
	uint64_t daif_before = 0, grp1_before = 0, daif_after = 0, grp1_after = 0;
	usb_hp_irq_snapshot(&daif_before, &grp1_before);
	uint64_t start_tick = usb_hp_now_tick();

	if (usb_hp.backend == 1 && usb_hp.mu_proto != NULL) {
		struct usb_hp_mu_result res;
		__builtin_memset(&res, 0, sizeof(res));
		efi_status st = usb_hp.mu_proto->poll_port_once(usb_hp.mu_proto, 0U,
		    usb_hp.expected_gen, remain_budget_us, &res);
		uint64_t end_tick = usb_hp_now_tick();
		usb_hp_irq_snapshot(&daif_after, &grp1_after);
		uint64_t elapsed_ticks = end_tick >= start_tick ? (end_tick - start_tick) : 0ULL;
		usb_hp.last_end_tick = end_tick;
		usb_hp.last_dispatch_ticks = elapsed_ticks;
		usb_hp.total_dispatch_ticks += elapsed_ticks;
		if (elapsed_ticks > usb_hp.max_dispatch_ticks) {
			usb_hp.max_dispatch_ticks = elapsed_ticks;
		}
		if (irq_must_stay_masked && ((daif_after & (0xfULL << 6)) != (0xfULL << 6) || grp1_after != 0ULL)) {
			usb_hp_irq_remask();
			usb_hp_latch_disable(USB_HP_ERR_IRQ_UNMASKED_BY_CALLBACK);
			return 1;
		}
		uint64_t max_ticks = (freq * USB_HP_MAX_DISPATCH_US) / 1000000ULL;
		if (elapsed_ticks > max_ticks || (uint64_t)res.elapsed_us > USB_HP_MAX_DISPATCH_US) {
			usb_hp_latch_disable(USB_HP_ERR_DISPATCH_OVERRUN);
			return 1;
		}
		if (st == EFI_NOT_READY_STATUS) {
			usb_hp.not_ready_count++;
			usb_hp.state = prev_state;
			return 1;
		}
		if (st == EFI_UNSUPPORTED_STATUS) {
			usb_hp_latch_disable(USB_HP_ERR_BAD_FIRMWARE);
			return 1;
		}
		if (EFI_ERROR(st)) {
			usb_hp_latch_disable(USB_HP_ERR_CALLBACK_ERROR);
			return 1;
		}
		if (usb_hp.expected_gen != 0U && res.current_gen != usb_hp.expected_gen) {
			usb_hp_latch_disable(USB_HP_ERR_GEN_MISMATCH);
			return 1;
		}
		if (res.current_gen != 0U) {
			usb_hp.expected_gen = res.current_gen;
		}
		usb_hp.dispatch_count++;
		usb_hp.port_role = (int)res.port_role;
		if (res.port_role == USB_HP_ROLE_CHARGER_ONLY || res.port_role == USB_HP_ROLE_HOST_PARTNER) {
			usb_hp.charger_latched = 1;
			usb_hp.state = USB_HP_ARMED;
		} else if (res.port_role == USB_HP_ROLE_DETACHED) {
			usb_hp.charger_latched = 0;
			usb_hp.state = USB_HP_ARMED;
		} else if (res.port_role == USB_HP_ROLE_DEVICE_HOST && !usb_hp.charger_latched) {
			usb_hp.state = USB_HP_AWAIT_DEVICE;
		} else {
			usb_hp.state = prev_state;
		}
		return 1;
	}

	if (usb_hp.backend == 2) {
		void *ev = usb_hp_validate_live_event(usb_hp.image_base);
		if (ev == NULL) {
			usb_hp_latch_disable(USB_HP_ERR_BAD_EVENT);
			return 0;
		}
		efi_status st = BS->signal_event(ev);
		uint64_t end_tick = usb_hp_now_tick();
		usb_hp_irq_snapshot(&daif_after, &grp1_after);
		uint64_t elapsed_ticks = end_tick >= start_tick ? (end_tick - start_tick) : 0ULL;
		usb_hp.last_end_tick = end_tick;
		usb_hp.last_dispatch_ticks = elapsed_ticks;
		usb_hp.total_dispatch_ticks += elapsed_ticks;
		if (elapsed_ticks > usb_hp.max_dispatch_ticks) {
			usb_hp.max_dispatch_ticks = elapsed_ticks;
		}
		if (irq_must_stay_masked && ((daif_after & (0xfULL << 6)) != (0xfULL << 6) || grp1_after != 0ULL)) {
			usb_hp_irq_remask();
			usb_hp_latch_disable(USB_HP_ERR_IRQ_UNMASKED_BY_CALLBACK);
			return 1;
		}
		uint64_t max_ticks = (freq * USB_HP_MAX_DISPATCH_US) / 1000000ULL;
		if (elapsed_ticks > max_ticks) {
			usb_hp_latch_disable(USB_HP_ERR_DISPATCH_OVERRUN);
			return 1;
		}
		if (EFI_ERROR(st)) {
			usb_hp_latch_disable(USB_HP_ERR_CALLBACK_ERROR);
			return 1;
		}
		usb_hp.dispatch_count++;
		usb_hp.state = prev_state;
		return 1;
	}

	usb_hp_latch_disable(USB_HP_ERR_BAD_FIRMWARE);
	return 0;
}

/* HP-END */

static int usb_hp_diag_opt_in;
static int usb_hp_initialized;

static void
usb_hp_on_usb_started(void)
{
	if (USB == NULL || usb_handed_off) {
		return;
	}
	(void)usb_hp_init(PLAT == &platform_annibale, usb_hp_diag_opt_in);
	usb_hp_initialized = 1;
	print("usb-hotplug: state=%d backend=%d err=%d\n", (uint64_t)usb_hp.state,
	    (uint64_t)usb_hp.backend, (uint64_t)usb_hp.latched_err);
}

/*
 * Watch-loop idle hook (run_on_other_cpu, strictly after lc_watch_round returns 0).
 * Only dispatches while loader holds IRQs masked (preventing double-trigger with
 * UEFI's own 100 ms timer) and while run/watchdog budgets stay safely above 50 ms.
 */
static void
usb_hp_watch_idle(uint64_t started, uint64_t budget, uint64_t last_pet)
{
	if (usb_connected) {
		usb_hp_note_connected();
		return;
	}
	if (!held_irq_masked || usb_hp.state == USB_HP_DISABLED || usb_hp.state == USB_HP_CONNECTED_ONCE) {
		return;
	}
	/* Diagnostic fallback (UsbConfigDxe) must not run while XNU owns UFS. */
	if (usb_hp.backend == 2 && !hc_is_uefis_while_running()) {
		usb_hp.last_skip_reason = USB_HP_ERR_HELD;
		return;
	}
	uint64_t freq = READ_SYSREG(CNTFRQ_EL0);
	uint64_t now = READ_SYSREG(CNTVCT_EL0);
	uint64_t remain_us = 1000000ULL;
	if (budget != 0) {
		uint64_t elapsed = seconds_since(started);
		uint64_t total_s = budget + 60ULL;
		remain_us = (elapsed + 1ULL >= total_s) ? 0ULL : (total_s - elapsed) * 1000000ULL;
	}
	if (wdt_armed && seconds_since(last_pet) >= 4ULL) {
		remain_us = 0ULL;
	}
	(void)usb_hp_poll_once(USB_HP_CTX_WATCH_IDLE, now, freq, remain_us,
	    held_irq_masked, usb_active_within(100));
}

/*
 * Outermost idle command-loop hook (usb_command_loop when !usb_connected).
 * Inactive while firmware IRQs are unmasked so stock UEFI timer owns hotplug.
 */
static void
usb_hp_cmd_loop_idle(void)
{
	if (!usb_hp_initialized && USB != NULL && !usb_handed_off) {
		usb_hp_on_usb_started();
	}
	if (usb_connected) {
		usb_hp_note_connected();
		return;
	}
	if (!held_irq_masked || usb_hp.state == USB_HP_DISABLED || usb_hp.state == USB_HP_CONNECTED_ONCE) {
		return;
	}
	uint64_t freq = READ_SYSREG(CNTFRQ_EL0);
	uint64_t now = READ_SYSREG(CNTVCT_EL0);
	(void)usb_hp_poll_once(USB_HP_CTX_CMD_LOOP_IDLE, now, freq, 500000ULL,
	    held_irq_masked, usb_active_within(100));
}

static void
usb_hp_command(const char *word)
{
	if (str_eq(word, "off")) {
		usb_hp_diag_opt_in = 0;
		usb_hp_latch_disable(USB_HP_ERR_NONE);
		fb_reply("OKAY", "off");
		return;
	}
	if (str_eq(word, "diag")) {
		if (PLAT != &platform_annibale || running_live != NULL || kernel_resources_held ||
		    firmware_fault || usb_handed_off || usb_resting || USB == NULL) {
			fb_reply("FAIL", "usb-hotplug diag requires idle annibale fastboot");
			return;
		}
		usb_hp_diag_opt_in = 1;
		int ok = usb_hp_init(1, 1);
		usb_hp_initialized = 1;
		fb_reply(ok ? "OKAY" : "FAIL", ok ? "diag" : "hotplug init rejected");
		return;
	}
	fb_reply("FAIL", "expected: oem usb-hotplug diag|off");
}

static void
usb_hp_append_str(char *buf, uint32_t cap, uint32_t *pos, const char *s)
{
	while (*s != '\0' && *pos + 1U < cap) {
		buf[(*pos)++] = *s++;
	}
}

static void
usb_hp_append_u64(char *buf, uint32_t cap, uint32_t *pos, uint64_t val)
{
	char rev[24];
	uint32_t n = 0;

	do {
		rev[n++] = (char)('0' + (val % 10ULL));
		val /= 10ULL;
	} while (val != 0ULL && n < sizeof(rev));
	while (n > 0U && *pos + 1U < cap) {
		buf[(*pos)++] = rev[--n];
	}
}

static void
usb_hp_report(void)
{
	char buf[60];
	uint32_t pos = 0;
	uint64_t freq = READ_SYSREG(CNTFRQ_EL0);
	uint64_t max_us = freq != 0 ? (usb_hp.max_dispatch_ticks * 1000000ULL) / freq : 0ULL;

	usb_hp_append_str(buf, sizeof(buf), &pos, "s=");
	usb_hp_append_u64(buf, sizeof(buf), &pos, (uint64_t)usb_hp.state);
	usb_hp_append_str(buf, sizeof(buf), &pos, " b=");
	usb_hp_append_u64(buf, sizeof(buf), &pos, (uint64_t)usb_hp.backend);
	usb_hp_append_str(buf, sizeof(buf), &pos, " e=");
	usb_hp_append_u64(buf, sizeof(buf), &pos, (uint64_t)usb_hp.latched_err);
	usb_hp_append_str(buf, sizeof(buf), &pos, " sk=");
	usb_hp_append_u64(buf, sizeof(buf), &pos, (uint64_t)usb_hp.last_skip_reason);
	usb_hp_append_str(buf, sizeof(buf), &pos, " n=");
	usb_hp_append_u64(buf, sizeof(buf), &pos, usb_hp.dispatch_count);
	usb_hp_append_str(buf, sizeof(buf), &pos, " nr=");
	usb_hp_append_u64(buf, sizeof(buf), &pos, usb_hp.not_ready_count);
	usb_hp_append_str(buf, sizeof(buf), &pos, " max=");
	usb_hp_append_u64(buf, sizeof(buf), &pos, max_us);
	buf[pos] = '\0';
	fb_reply("OKAY", buf);
}
