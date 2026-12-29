#ifndef XNULOADER_POWEROFF_PRIVATE_H
#define XNULOADER_POWEROFF_PRIVATE_H

/*
 * Clean LOADER_INTENT_POWEROFF handling for xnuloader (P20 / GH #40-8).
 *
 * Uses annibale_pon_poweroff.h as the single source of truth for PMK8550
 * pon_hlos@1300 PS_HOLD configuration and USB vs. unplugged policy:
 *   - USB host connected: stay in Fastboot fallback so host tooling stays attached.
 *   - Unplugged (or wall charger, usb_connected == 0): configure PMK8550 pon_hlos
 *     PS_HOLD to SHUTDOWN (4) + enabled (0x80) when EE 0 ownership and identity
 *     match, then execute PSCI_SYSTEM_OFF or TZ_POWER_SPMI_DISABLE_BUS_SMC64;
 *     if power-off still returns, halt without converting power-off into reboot().
 */
#include "../xnu/files/bsd/dev/annibale/annibale_pon_poweroff.h"

struct loader_spmi_pon_ctx {
	int channel;
};

static bool
loader_spmi_pon_read(void *opaque, uint16_t ppid, uint8_t reg, uint8_t *buf, uint8_t len)
{
	const struct loader_spmi_pon_ctx *ctx = (const struct loader_spmi_pon_ctx *)opaque;

	if (ctx == NULL || ctx->channel < 0 || ppid != ANNIBALE_PON_HLOS_PPID ||
	    buf == NULL || len == 0 || len > 8u) {
		return false;
	}
	return spmi_obsrv_read(ctx->channel, reg, buf, len) != 0;
}

static bool
loader_spmi_pon_write(void *opaque, uint16_t ppid, uint8_t reg, const uint8_t *buf, uint8_t len)
{
	const struct loader_spmi_pon_ctx *ctx = (const struct loader_spmi_pon_ctx *)opaque;
	uint32_t wdata = 0, status = 0;

	if (ctx == NULL || ctx->channel < 0 || ppid != ANNIBALE_PON_HLOS_PPID ||
	    buf == NULL || len == 0 || len > 4u) {
		return false;
	}
	for (uint8_t i = 0; i < len; i++) {
		wdata |= (uint32_t)buf[i] << (8u * i);
	}
	uintptr_t wbase = (uintptr_t)0x0c500000ULL + (uintptr_t)0x1000ULL * (uint32_t)ctx->channel;
	*(volatile uint32_t *)(wbase + 0x10u) = wdata;
	*(volatile uint32_t *)(wbase + 0x00u) = ((uint32_t)reg << 4) | (uint32_t)(len - 1u);
	for (int i = 0; i < 4000; i++) {
		status = *(volatile uint32_t *)(wbase + 0x08u);
		if (status & 0x1u) {
			break;
		}
	}
	return (status & 0x1u) != 0 && (status & 0xeu) == 0;
}

static void
loader_spmi_pon_delay_us(void *opaque, uint32_t us)
{
	(void)opaque;
	uint64_t freq = READ_SYSREG(CNTFRQ_EL0);
	uint64_t wait_ticks = (freq * (uint64_t)us + 999999ULL) / 1000000ULL;
	uint64_t start = READ_SYSREG(CNTVCT_EL0);

	if (wait_ticks == 0) {
		wait_ticks = 1;
	}
	while (READ_SYSREG(CNTVCT_EL0) - start < wait_ticks) {
		/* wait at least 3 sleep-clock cycles after disabling PS_HOLD_RST_CTL2 */
	}
}

static int
loader_spmi_find_pon_hlos(uint8_t *owner_out)
{
	if (*(volatile uint32_t *)(SPMI_ARB_CORE + 0x000u) < 0x70000000u) {
		return -1;
	}
	uint32_t channels = *(volatile uint32_t *)(SPMI_ARB_CORE + 0x004u) & 0x7ffu;
	if (channels == 0 || channels > 1024u) {
		channels = 1024u;
	}
	int found = -1;
	uint8_t found_owner = 0xffu;
	for (uint32_t n = 0; n < channels; n++) {
		uint32_t map = *(volatile uint32_t *)(SPMI_ARB_CORE + (uintptr_t)0x2000ULL + (uintptr_t)(4u * n));
		if (((map >> 8) & 0xfffu) != ANNIBALE_PON_HLOS_PPID) {
			continue;
		}
		uint8_t owner = (uint8_t)(*(volatile uint32_t *)(SPMI_ARB_CORE + (uintptr_t)0x2d000ULL +
		    (uintptr_t)(4u * n)) & 0x7u);
		if (found < 0 || (owner == ANNIBALE_PON_HLOS_EE_APPS && found_owner != ANNIBALE_PON_HLOS_EE_APPS)) {
			found = (int)n;
			found_owner = owner;
		}
	}
	if (found >= 0 && owner_out != NULL) {
		*owner_out = found_owner;
	}
	return found;
}

/*
 * Execute the LOADER_INTENT_POWEROFF plan.
 * Returns 1 when a USB host is connected and the caller should enter Fastboot fallback;
 * returns 0 when unplugged power-off failed and the caller must halt without reboot().
 */
static int
loader_poweroff_execute(bool usb_host, const struct annibale_pon_ops *pon_ops, uint8_t pon_owner)
{
	int64_t feat = psci_call(ANNIBALE_PSCI_FEATURES, PSCI_SYSTEM_OFF, 0, 0);
	bool psci_off_ok = feat >= 0;

	if (usb_host) {
		print("poweroff: USB host connected (psci_sys_off=%d); staying in Fastboot\n", (uint64_t)feat);
		set_result("poweroff-usb", (uint64_t)feat, 0);
		return 1;
	}

	bool pon_ok = false;
	struct annibale_pon_ps_hold_result pon_res = { 0 };
	enum annibale_pon_err pon_err = ANNIBALE_PON_ERR_ARGS;
	if (pon_ops != NULL) {
		pon_err = annibale_pon_configure_ps_hold(pon_ops, pon_owner, ANNIBALE_PON_RST_SHUTDOWN, &pon_res);
		pon_ok = (pon_err == ANNIBALE_PON_OK);
	}
	print("poweroff: psci_sys_off=%d pon_err=%d ctl=%x->%x ctl2=%x->%x\n",
	    (uint64_t)feat, (uint64_t)pon_err, (uint64_t)pon_res.orig_ctl, (uint64_t)pon_res.final_ctl,
	    (uint64_t)pon_res.orig_ctl2, (uint64_t)pon_res.final_ctl2);
	flush_log();

	enum annibale_poweroff_action act = annibale_poweroff_plan(false, psci_off_ok, pon_ok);
	int64_t status = feat;
	if (act == ANNIBALE_POWEROFF_PSCI_SYSTEM_OFF) {
		status = psci_call(PSCI_SYSTEM_OFF, 0, 0, 0);
		print("PSCI SYSTEM_OFF returned %d\n", (uint64_t)status);
		if (pon_ok) {
			act = ANNIBALE_POWEROFF_TZ_SPMI_PS_HOLD;
		}
	}
	if (act == ANNIBALE_POWEROFF_TZ_SPMI_PS_HOLD) {
		status = (int64_t)smc_call(ANNIBALE_TZ_POWER_SPMI_DISABLE_BUS_SMC64,
		    ANNIBALE_TZ_POWER_SPMI_DISABLE_BUS_PARAM_ID, 0, NULL, NULL);
		print("TZ SPMI_DISABLE_BUS returned %d\n", (uint64_t)status);
	}
	print("poweroff: failed (%d); halting without reboot\n", (uint64_t)status);
	set_result("poweroff-failed", (uint64_t)status, 0);
	flush_log();
	return 0;
}

static int
loader_handle_poweroff(void)
{
	if (usb_connected && !usb_handed_off) {
		return loader_poweroff_execute(true, NULL, 0xffu);
	}
	struct loader_spmi_pon_ctx pon_ctx = { .channel = -1 };
	uint8_t pon_owner = 0xffu;
	const struct annibale_pon_ops *ops_ptr = NULL;
	struct annibale_pon_ops ops = {
		.ctx = &pon_ctx,
		.spmi_read = loader_spmi_pon_read,
		.spmi_write = loader_spmi_pon_write,
		.delay_us = loader_spmi_pon_delay_us,
	};
	if (SCREEN.base == platform_annibale.fb_base) {
		pon_ctx.channel = loader_spmi_find_pon_hlos(&pon_owner);
		if (pon_ctx.channel >= 0) {
			ops_ptr = &ops;
		}
	}
	return loader_poweroff_execute(false, ops_ptr, pon_owner);
}

static void
loader_prepare_cold_reset(void)
{
	if (SCREEN.base != platform_annibale.fb_base) {
		return;
	}
	struct loader_spmi_pon_ctx pon_ctx = { .channel = -1 };
	uint8_t pon_owner = 0xffu;
	pon_ctx.channel = loader_spmi_find_pon_hlos(&pon_owner);
	if (pon_ctx.channel < 0) {
		return;
	}
	struct annibale_pon_ops ops = {
		.ctx = &pon_ctx,
		.spmi_read = loader_spmi_pon_read,
		.spmi_write = loader_spmi_pon_write,
		.delay_us = loader_spmi_pon_delay_us,
	};
	struct annibale_pon_ps_hold_result pon_res = { 0 };
	enum annibale_pon_err pon_err = annibale_pon_configure_ps_hold(
	    &ops, pon_owner, ANNIBALE_PON_RST_HARD, &pon_res);
	print("cold-reset: pon_err=%d ctl=%x->%x ctl2=%x->%x\n",
	    (uint64_t)pon_err, (uint64_t)pon_res.orig_ctl, (uint64_t)pon_res.final_ctl,
	    (uint64_t)pon_res.orig_ctl2, (uint64_t)pon_res.final_ctl2);
}

static void
loader_poweroff_halt(void)
{
	for (;;) {
#if defined(__aarch64__)
		__asm__ volatile("wfe");
#endif
	}
}

#endif /* XNULOADER_POWEROFF_PRIVATE_H */
