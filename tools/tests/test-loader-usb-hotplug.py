#!/usr/bin/env python3
"""Host ASan+UBSan and AArch64 freestanding compile tests for P25 USB hotplug (loader_06d_usb_hotplug.inc)."""
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
LOADER = ROOT / "xnuloader"
HOTPLUG_INC = LOADER / "loader_06d_usb_hotplug.inc"

PRELUDE = r"""
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "efi.h"

static efi_boot_services *BS;
static usb_device_protocol *USB;
static int usb_connected, usb_handed_off, usb_resting;
static int firmware_fault, kernel_resources_held, active_watch;
static int usb_out_lost, usb_in_lost, usb_out_owned, usb_in_owned, usb_rx_queued;
static int64_t usb_command_bytes = -1;

static uint64_t fake_tick;
static uint64_t fake_daif = (0xfULL << 6);
static uint64_t fake_grp1 = 0ULL;
static int remask_calls;

static uint64_t usb_hp_now_tick(void) { return fake_tick; }
static void usb_hp_irq_snapshot(uint64_t *daif, uint64_t *grp1) { *daif = fake_daif; *grp1 = fake_grp1; }
static void usb_hp_irq_remask(void) { fake_daif |= (0xfULL << 6); fake_grp1 = 0ULL; remask_calls++; }
"""

HARNESS = r"""
#define CHECK(expr) do { \
	if (!(expr)) { \
		fprintf(stderr, "FAIL %s:%d: %s\n", __func__, __LINE__, #expr); \
		return 1; \
	} \
} while (0)

static usb_device_protocol g_usb_proto;
static int g_mu_present;
static int g_cfg_present;
static struct usb_hp_mu_protocol g_mu_proto;
static uint64_t g_mu_calls;
static efi_status g_mu_ret;
static struct usb_hp_mu_result g_mu_res;
static uint64_t g_mu_tick_advance;
static int g_mu_unmask_daif;
static int g_mu_unmask_grp1;
static int g_mu_reenter;

static uint8_t *g_pe_image;
static struct usb_hp_ievent g_ievent;
static uint64_t g_sig_calls;
static efi_status g_sig_ret;
static uint64_t g_sig_tick_advance;
static int g_sig_unmask_daif;
static int g_sig_unmask_grp1;
static int g_use_alt_iface;

static int guid_eq(const efi_guid *a, const efi_guid *b)
{
	return memcmp(a, b, sizeof(*a)) == 0;
}

static efi_status EFIAPI fake_locate(const efi_guid *guid, void *reg, void **iface)
{
	(void)reg;
	static const efi_guid mu_g = ANNIBALE_USB_HOTPLUG_POLL_GUID;
	static const efi_guid cfg_g = QCOM_USB_CONFIG_PROTOCOL_GUID;
	if (guid_eq(guid, &mu_g)) {
		if (!g_mu_present) return EFI_ERROR_BIT | 14ULL;
		*iface = &g_mu_proto;
		return 0;
	}
	if (guid_eq(guid, &cfg_g)) {
		if (!g_cfg_present) return EFI_ERROR_BIT | 14ULL;
		size_t rva = g_use_alt_iface ? USB_CONFIG_IFACE_RVA_ALT : USB_CONFIG_IFACE_RVA_PRI;
		*iface = g_pe_image + rva;
		return 0;
	}
	return EFI_ERROR_BIT | 14ULL;
}

static efi_status EFIAPI fake_poll_port_once(struct usb_hp_mu_protocol *self, uint32_t controller,
    uint32_t expected_gen, uint64_t budget_us, struct usb_hp_mu_result *out)
{
	(void)self; (void)controller; (void)expected_gen; (void)budget_us;
	g_mu_calls++;
	if (g_mu_reenter) {
		(void)usb_hp_poll_once(USB_HP_CTX_WATCH_IDLE, fake_tick, 19200000ULL, 1000000ULL, 1, 0);
	}
	fake_tick += g_mu_tick_advance;
	if (g_mu_unmask_daif) fake_daif &= ~(1ULL << 7);
	if (g_mu_unmask_grp1) fake_grp1 = 1ULL;
	*out = g_mu_res;
	return g_mu_ret;
}

static efi_status EFIAPI fake_signal_event(void *ev)
{
	(void)ev;
	g_sig_calls++;
	fake_tick += g_sig_tick_advance;
	if (g_sig_unmask_daif) fake_daif &= ~(1ULL << 7);
	if (g_sig_unmask_grp1) fake_grp1 = 1ULL;
	return g_sig_ret;
}

static void setup_valid_pe_image(void)
{
	memset(g_pe_image, 0, 0x20000U);
	uint16_t mz = 0x5A4DU;
	uint32_t pe_off = 0x80U;
	uint32_t pe_sig = 0x00004550U;
	uint16_t mach = USB_HP_PE_MACHINE_ARM64;
	uint16_t opt_sz = 0xf0U;
	uint16_t opt_magic = 0x020bU;
	uint32_t img_sz = 0x20000U;
	memcpy(g_pe_image + 0x00U, &mz, sizeof(mz));
	memcpy(g_pe_image + 0x3cU, &pe_off, sizeof(pe_off));
	memcpy(g_pe_image + pe_off + 0U, &pe_sig, sizeof(pe_sig));
	memcpy(g_pe_image + pe_off + 4U, &mach, sizeof(mach));
	memcpy(g_pe_image + pe_off + 20U, &opt_sz, sizeof(opt_sz));
	memcpy(g_pe_image + pe_off + 24U, &opt_magic, sizeof(opt_magic));
	memcpy(g_pe_image + pe_off + 24U + 56U, &img_sz, sizeof(img_sz));

	uint64_t rev = USB_CONFIG_EXPECTED_REV;
	uint64_t fn = (uint64_t)(uintptr_t)(g_pe_image + USB_CONFIG_FN_RVA);
	size_t rvas[2] = { USB_CONFIG_IFACE_RVA_PRI, USB_CONFIG_IFACE_RVA_ALT };
	for (int i = 0; i < 2; i++) {
		memcpy(g_pe_image + rvas[i], &rev, sizeof(rev));
		memcpy(g_pe_image + rvas[i] + USB_CONFIG_FN_OFFSET, &fn, sizeof(fn));
	}

	memset(&g_ievent, 0, sizeof(g_ievent));
	g_ievent.signature = USB_HP_IEVENT_SIGNATURE;
	g_ievent.type = USB_HP_IEVENT_TYPE_TIMER_SIGNAL;
	g_ievent.signal_count = 0U;
	g_ievent.notify_tpl = USB_HP_TPL_CALLBACK;
	g_ievent.notify_function = (void *)(g_pe_image + USB_CONFIG_CALLBACK_RVA);
	g_ievent.notify_context = NULL;
	uint64_t ev_ptr = (uint64_t)(uintptr_t)&g_ievent;
	memcpy(g_pe_image + USB_CONFIG_EVENT_SLOT_RVA, &ev_ptr, sizeof(ev_ptr));
}

static efi_boot_services g_bs;

static void reset_env(void)
{
	memset(&g_bs, 0, sizeof(g_bs));
	g_bs.locate_protocol = fake_locate;
	g_bs.signal_event = fake_signal_event;
	BS = &g_bs;
	USB = &g_usb_proto;
	usb_connected = 0;
	usb_handed_off = 0;
	usb_resting = 0;
	firmware_fault = 0;
	kernel_resources_held = 0;
	active_watch = 1;
	usb_out_lost = 0;
	usb_in_lost = 0;
	usb_out_owned = 0;
	usb_in_owned = 0;
	usb_rx_queued = 0;
	usb_command_bytes = -1;
	fake_tick = 1000000ULL;
	fake_daif = (0xfULL << 6);
	fake_grp1 = 0ULL;
	remask_calls = 0;
	g_mu_present = 1;
	g_cfg_present = 1;
	g_mu_proto.version = USB_HP_MU_PROTO_VERSION;
	g_mu_proto.poll_port_once = fake_poll_port_once;
	g_mu_calls = 0;
	g_mu_ret = 0;
	memset(&g_mu_res, 0, sizeof(g_mu_res));
	g_mu_res.current_gen = 1U;
	g_mu_res.port_role = USB_HP_ROLE_DETACHED;
	g_mu_tick_advance = 19200ULL; /* 1 ms at 19.2 MHz */
	g_mu_unmask_daif = 0;
	g_mu_unmask_grp1 = 0;
	g_mu_reenter = 0;
	g_sig_calls = 0;
	g_sig_ret = 0;
	g_sig_tick_advance = 19200ULL;
	g_sig_unmask_daif = 0;
	g_sig_unmask_grp1 = 0;
	g_use_alt_iface = 0;
	setup_valid_pe_image();
}

static int test_mu_happy_and_rate_limit(void)
{
	const uint64_t freq = 19200000ULL;
	reset_env();
	CHECK(usb_hp_init(1, 0) == 1);
	CHECK(usb_hp.backend == 1 && usb_hp.state == USB_HP_ARMED);

	/* First poll runs immediately */
	CHECK(usb_hp_poll_once(USB_HP_CTX_WATCH_IDLE, fake_tick, freq, 500000ULL, 1, 0) == 1);
	CHECK(g_mu_calls == 1 && usb_hp.dispatch_count == 1 && usb_hp.state == USB_HP_ARMED);

	/* Within 100 ms interval: rate-limited */
	fake_tick += 1000000ULL; /* ~52 ms */
	CHECK(usb_hp_poll_once(USB_HP_CTX_WATCH_IDLE, fake_tick, freq, 500000ULL, 1, 0) == 0);
	CHECK(g_mu_calls == 1);

	/* After 100 ms: host attach transitions to AWAIT_DEVICE */
	fake_tick += 1000000ULL; /* total > 100 ms */
	g_mu_res.port_role = USB_HP_ROLE_DEVICE_HOST;
	g_mu_res.port_changed = 1U;
	CHECK(usb_hp_poll_once(USB_HP_CTX_WATCH_IDLE, fake_tick, freq, 500000ULL, 1, 0) == 1);
	CHECK(usb_hp.state == USB_HP_AWAIT_DEVICE && g_mu_calls == 2);

	/* ConnectedOnce latches permanently */
	usb_hp_note_connected();
	CHECK(usb_hp.state == USB_HP_CONNECTED_ONCE);
	fake_tick += 5000000ULL;
	CHECK(usb_hp_poll_once(USB_HP_CTX_WATCH_IDLE, fake_tick, freq, 500000ULL, 1, 0) == 0);
	CHECK(g_mu_calls == 2);
	return 0;
}

static int test_charger_and_gating_counterexamples(void)
{
	const uint64_t freq = 19200000ULL;
	reset_env();
	CHECK(usb_hp_init(1, 0) == 1);

	/* Charger-only (DCP) stays out of AWAIT_DEVICE until detach */
	g_mu_res.port_role = USB_HP_ROLE_CHARGER_ONLY;
	CHECK(usb_hp_poll_once(USB_HP_CTX_WATCH_IDLE, fake_tick, freq, 500000ULL, 1, 0) == 1);
	CHECK(usb_hp.state == USB_HP_ARMED && usb_hp.charger_latched == 1);
	fake_tick += 3000000ULL;
	g_mu_res.port_role = USB_HP_ROLE_DEVICE_HOST; /* cannot bypass detach */
	CHECK(usb_hp_poll_once(USB_HP_CTX_WATCH_IDLE, fake_tick, freq, 500000ULL, 1, 0) == 1);
	CHECK(usb_hp.state == USB_HP_ARMED);
	fake_tick += 3000000ULL;
	g_mu_res.port_role = USB_HP_ROLE_DETACHED;
	CHECK(usb_hp_poll_once(USB_HP_CTX_WATCH_IDLE, fake_tick, freq, 500000ULL, 1, 0) == 1);
	CHECK(usb_hp.charger_latched == 0);

	/* Transient host -> charger reclassification resets AWAIT_DEVICE back to ARMED */
	fake_tick += 3000000ULL;
	g_mu_res.port_role = USB_HP_ROLE_DEVICE_HOST;
	CHECK(usb_hp_poll_once(USB_HP_CTX_WATCH_IDLE, fake_tick, freq, 500000ULL, 1, 0) == 1);
	CHECK(usb_hp.state == USB_HP_AWAIT_DEVICE);
	fake_tick += 3000000ULL;
	g_mu_res.port_role = USB_HP_ROLE_CHARGER_ONLY;
	CHECK(usb_hp_poll_once(USB_HP_CTX_WATCH_IDLE, fake_tick, freq, 500000ULL, 1, 0) == 1);
	CHECK(usb_hp.state == USB_HP_ARMED && usb_hp.charger_latched == 1);
	fake_tick += 3000000ULL;
	g_mu_res.port_role = USB_HP_ROLE_DETACHED;
	CHECK(usb_hp_poll_once(USB_HP_CTX_WATCH_IDLE, fake_tick, freq, 500000ULL, 1, 0) == 1);
	CHECK(usb_hp.charger_latched == 0);

	/* Forbidden contexts, in-flight, resting, held, budget */
	fake_tick += 3000000ULL;
	CHECK(usb_hp_poll_once(USB_HP_CTX_NONE, fake_tick, freq, 500000ULL, 1, 0) == 0);
	CHECK(usb_hp.last_skip_reason == USB_HP_ERR_BAD_CTX);

	usb_out_owned = 1;
	CHECK(usb_hp_poll_once(USB_HP_CTX_WATCH_IDLE, fake_tick, freq, 500000ULL, 1, 0) == 0);
	CHECK(usb_hp.last_skip_reason == USB_HP_ERR_IN_FLIGHT);
	usb_out_owned = 0;

	usb_rx_queued = 1;
	CHECK(usb_hp_poll_once(USB_HP_CTX_WATCH_IDLE, fake_tick, freq, 500000ULL, 1, 0) == 0);
	CHECK(usb_hp.last_skip_reason == USB_HP_ERR_IN_FLIGHT);
	usb_rx_queued = 0;

	CHECK(usb_hp_poll_once(USB_HP_CTX_WATCH_IDLE, fake_tick, freq, 500000ULL, 1, 1) == 0);
	CHECK(usb_hp.last_skip_reason == USB_HP_ERR_IN_FLIGHT);

	usb_resting = 1;
	CHECK(usb_hp_poll_once(USB_HP_CTX_WATCH_IDLE, fake_tick, freq, 500000ULL, 1, 0) == 0);
	CHECK(usb_hp.last_skip_reason == USB_HP_ERR_USB_RESTING);
	usb_resting = 0;

	/* Watch idle requires active_watch=1; returned-held blocks cmd_loop_idle */
	active_watch = 0;
	CHECK(usb_hp_poll_once(USB_HP_CTX_WATCH_IDLE, fake_tick, freq, 500000ULL, 1, 0) == 0);
	CHECK(usb_hp.last_skip_reason == USB_HP_ERR_HELD);
	kernel_resources_held = 1;
	CHECK(usb_hp_poll_once(USB_HP_CTX_CMD_LOOP_IDLE, fake_tick, freq, 500000ULL, 1, 0) == 0);
	CHECK(usb_hp.last_skip_reason == USB_HP_ERR_HELD);
	active_watch = 1;
	/* Active watch permits WATCH_IDLE even though kernel_resources_held=1 (lc_cpu_on_issue) */
	CHECK(usb_hp_poll_once(USB_HP_CTX_WATCH_IDLE, fake_tick, freq, 500000ULL, 1, 0) == 1);
	fake_tick += 3000000ULL;
	kernel_resources_held = 0;

	CHECK(usb_hp_poll_once(USB_HP_CTX_WATCH_IDLE, fake_tick, freq, 10000ULL, 1, 0) == 0);
	CHECK(usb_hp.last_skip_reason == USB_HP_ERR_BUDGET_INSUFFICIENT);

	/* EFI_NOT_READY keeps ARMED and retries later */
	g_mu_ret = EFI_NOT_READY_STATUS;
	CHECK(usb_hp_poll_once(USB_HP_CTX_WATCH_IDLE, fake_tick, freq, 500000ULL, 1, 0) == 1);
	CHECK(usb_hp.state == USB_HP_ARMED && usb_hp.not_ready_count == 1);
	g_mu_ret = 0;

	/* K0 usb_handed_off permanently disables hotplug */
	fake_tick += 3000000ULL;
	usb_handed_off = 1;
	CHECK(usb_hp_poll_once(USB_HP_CTX_WATCH_IDLE, fake_tick, freq, 500000ULL, 1, 0) == 0);
	CHECK(usb_hp.state == USB_HP_DISABLED && usb_hp.latched_err == USB_HP_ERR_HANDED_OFF);
	return 0;
}

static int test_irq_unmask_overrun_gen_and_reentrancy(void)
{
	const uint64_t freq = 19200000ULL;

	/* Callback unmasks DAIF -> remasked & permanently disabled */
	reset_env();
	CHECK(usb_hp_init(1, 0) == 1);
	g_mu_unmask_daif = 1;
	CHECK(usb_hp_poll_once(USB_HP_CTX_WATCH_IDLE, fake_tick, freq, 500000ULL, 1, 0) == 1);
	CHECK(remask_calls == 1 && (fake_daif & (0xfULL << 6)) == (0xfULL << 6));
	CHECK(usb_hp.state == USB_HP_DISABLED && usb_hp.latched_err == USB_HP_ERR_IRQ_UNMASKED_BY_CALLBACK);

	/* Callback unmasks Group 1 -> remasked & permanently disabled */
	reset_env();
	CHECK(usb_hp_init(1, 0) == 1);
	g_mu_unmask_grp1 = 1;
	CHECK(usb_hp_poll_once(USB_HP_CTX_WATCH_IDLE, fake_tick, freq, 500000ULL, 1, 0) == 1);
	CHECK(remask_calls == 1 && fake_grp1 == 0ULL);
	CHECK(usb_hp.state == USB_HP_DISABLED && usb_hp.latched_err == USB_HP_ERR_IRQ_UNMASKED_BY_CALLBACK);

	/* Dispatch overrun > 250 ms -> permanently disabled */
	reset_env();
	CHECK(usb_hp_init(1, 0) == 1);
	g_mu_tick_advance = 6000000ULL; /* 312.5 ms */
	CHECK(usb_hp_poll_once(USB_HP_CTX_WATCH_IDLE, fake_tick, freq, 500000ULL, 1, 0) == 1);
	CHECK(usb_hp.state == USB_HP_DISABLED && usb_hp.latched_err == USB_HP_ERR_DISPATCH_OVERRUN);

	/* Generation mismatch -> permanently disabled */
	reset_env();
	CHECK(usb_hp_init(1, 0) == 1);
	CHECK(usb_hp_poll_once(USB_HP_CTX_WATCH_IDLE, fake_tick, freq, 500000ULL, 1, 0) == 1);
	fake_tick += 3000000ULL;
	g_mu_res.current_gen = 2U;
	CHECK(usb_hp_poll_once(USB_HP_CTX_WATCH_IDLE, fake_tick, freq, 500000ULL, 1, 0) == 1);
	CHECK(usb_hp.state == USB_HP_DISABLED && usb_hp.latched_err == USB_HP_ERR_GEN_MISMATCH);

	/* Re-entrancy blocked */
	reset_env();
	CHECK(usb_hp_init(1, 0) == 1);
	g_mu_reenter = 1;
	(void)usb_hp_poll_once(USB_HP_CTX_WATCH_IDLE, fake_tick, freq, 500000ULL, 1, 0);
	CHECK(usb_hp.latched_err == USB_HP_ERR_REENTRANT);
	return 0;
}

static int test_diag_pe_and_ievent_validation(void)
{
	const uint64_t freq = 19200000ULL;

	/* Primary & alternate interface RVAs both pass when PE + IEVENT valid */
	for (int alt = 0; alt < 2; alt++) {
		reset_env();
		g_mu_present = 0;
		g_use_alt_iface = alt;
		CHECK(usb_hp_init(1, 1) == 1);
		CHECK(usb_hp.backend == 2 && usb_hp.state == USB_HP_ARMED);
		CHECK(usb_hp_poll_once(USB_HP_CTX_CMD_LOOP_IDLE, fake_tick, freq, 500000ULL, 1, 0) == 1);
		CHECK(g_sig_calls == 1 && usb_hp.dispatch_count == 1);
	}

	/* Event handle closed (slot cleared to NULL) mid-run -> disables before signal_event */
	reset_env();
	g_mu_present = 0;
	CHECK(usb_hp_init(1, 1) == 1);
	uint64_t zero = 0ULL;
	memcpy(g_pe_image + USB_CONFIG_EVENT_SLOT_RVA, &zero, sizeof(zero));
	CHECK(usb_hp_poll_once(USB_HP_CTX_WATCH_IDLE, fake_tick, freq, 500000ULL, 1, 0) == 0);
	CHECK(g_sig_calls == 0 && usb_hp.state == USB_HP_DISABLED && usb_hp.latched_err == USB_HP_ERR_BAD_EVENT);

	/* Bad PE machine -> rejected at init */
	reset_env();
	g_mu_present = 0;
	uint16_t bad_mach = 0x8664U;
	memcpy(g_pe_image + 0x80U + 4U, &bad_mach, sizeof(bad_mach));
	CHECK(usb_hp_init(1, 1) == 0 && usb_hp.latched_err == USB_HP_ERR_BAD_FIRMWARE);

	/* Truncated PE SizeOfImage -> rejected at init */
	reset_env();
	g_mu_present = 0;
	uint32_t small_sz = 0x10000U;
	memcpy(g_pe_image + 0x80U + 24U + 56U, &small_sz, sizeof(small_sz));
	CHECK(usb_hp_init(1, 1) == 0 && usb_hp.latched_err == USB_HP_ERR_BAD_FIRMWARE);

	/* Bad UsbConfig revision -> rejected */
	reset_env();
	g_mu_present = 0;
	uint64_t bad_rev = 0x00010000ULL;
	memcpy(g_pe_image + USB_CONFIG_IFACE_RVA_PRI, &bad_rev, sizeof(bad_rev));
	CHECK(usb_hp_init(1, 1) == 0 && usb_hp.latched_err == USB_HP_ERR_BAD_FIRMWARE);

	/* Bad IEVENT fields: signature, type, signal_count!=0, tpl!=8, callback!=0x4740, ctx!=NULL */
	reset_env(); g_mu_present = 0; g_ievent.signature = 0x11223344U;
	CHECK(usb_hp_init(1, 1) == 0 && usb_hp.latched_err == USB_HP_ERR_BAD_EVENT);

	reset_env(); g_mu_present = 0; g_ievent.type = 0x200U;
	CHECK(usb_hp_init(1, 1) == 0 && usb_hp.latched_err == USB_HP_ERR_BAD_EVENT);

	reset_env(); g_mu_present = 0; g_ievent.signal_count = 1U;
	CHECK(usb_hp_init(1, 1) == 0 && usb_hp.latched_err == USB_HP_ERR_BAD_EVENT);

	reset_env(); g_mu_present = 0; g_ievent.notify_tpl = 16ULL;
	CHECK(usb_hp_init(1, 1) == 0 && usb_hp.latched_err == USB_HP_ERR_BAD_EVENT);

	reset_env(); g_mu_present = 0; g_ievent.notify_function = (void *)(g_pe_image + 0x4744U);
	CHECK(usb_hp_init(1, 1) == 0 && usb_hp.latched_err == USB_HP_ERR_BAD_EVENT);

	reset_env(); g_mu_present = 0; g_ievent.notify_context = (void *)0x1234ULL;
	CHECK(usb_hp_init(1, 1) == 0 && usb_hp.latched_err == USB_HP_ERR_BAD_EVENT);

	/* Diag fallback callback unmasking IRQs -> remasked & permanently disabled */
	reset_env();
	g_mu_present = 0;
	CHECK(usb_hp_init(1, 1) == 1);
	g_sig_unmask_daif = 1;
	CHECK(usb_hp_poll_once(USB_HP_CTX_WATCH_IDLE, fake_tick, freq, 500000ULL, 1, 0) == 1);
	CHECK(remask_calls == 1 && usb_hp.state == USB_HP_DISABLED &&
	      usb_hp.latched_err == USB_HP_ERR_IRQ_UNMASKED_BY_CALLBACK);

	/* Non-annibale platform -> disabled */
	reset_env();
	CHECK(usb_hp_init(0, 1) == 0 && usb_hp.latched_err == USB_HP_ERR_NOT_ANNIBALE);

	/* Already connected at boot -> CONNECTED_ONCE immediately */
	reset_env();
	usb_connected = 1;
	CHECK(usb_hp_init(1, 1) == 1 && usb_hp.state == USB_HP_CONNECTED_ONCE);
	return 0;
}

int main(void)
{
	if (posix_memalign((void **)&g_pe_image, 0x1000U, 0x20000U) != 0) {
		return 1;
	}
	int rc = 0;
	rc |= test_mu_happy_and_rate_limit();
	rc |= test_charger_and_gating_counterexamples();
	rc |= test_irq_unmask_overrun_gen_and_reentrancy();
	rc |= test_diag_pe_and_ievent_validation();
	free(g_pe_image);
	if (rc == 0) {
		printf("test-loader-usb-hotplug: all checks passed\n");
	}
	return rc;
}
"""


def main():
    src = HOTPLUG_INC.read_text()
    begin = src.index("/* HP-BEGIN")
    end = src.index("/* HP-END */") + len("/* HP-END */")
    block = src[begin:end] + "\n"

    with tempfile.TemporaryDirectory(prefix="loader-usb-hotplug-") as td:
        c_file = Path(td) / "test.c"
        bin_file = Path(td) / "test"
        c_file.write_text(PRELUDE + block + HARNESS)
        subprocess.run([
            "cc", "-std=c11", "-Wall", "-Wextra", "-Werror",
            "-fsanitize=address,undefined",
            "-I", str(LOADER), str(c_file), "-o", str(bin_file),
        ], check=True)
        subprocess.run([str(bin_file)], check=True, timeout=10)

        # Verify production glue wrappers (post HP-END) under ASan+UBSan.
        glue = src[end:]
        glue_c = Path(td) / "glue_test.c"
        glue_bin = Path(td) / "glue_test"
        glue_c.write_text(
            PRELUDE
            + 'struct platform { int id; };\n'
            + 'static const struct platform platform_annibale = { 1 }, platform_qemu = { 2 };\n'
            + 'static const struct platform *PLAT = &platform_annibale;\n'
            + 'static const void *running_live = NULL;\n'
            + 'static int held_irq_masked = 1, wdt_armed = 1, uefis_while_running = 1, usb_recent = 0;\n'
            + 'static uint64_t fake_freq = 19200000ULL;\n'
            + 'static uint64_t reg_CNTVCT_EL0(void) { return fake_tick; }\n'
            + 'static uint64_t reg_CNTFRQ_EL0(void) { return fake_freq; }\n'
            + '#define READ_SYSREG(r) reg_##r()\n'
            + 'static uint64_t seconds_since(uint64_t then) { return (fake_tick - then) / fake_freq; }\n'
            + 'static int hc_is_uefis_while_running(void) { return uefis_while_running; }\n'
            + 'static int usb_active_within(uint64_t ms) { (void)ms; return usb_recent; }\n'
            + 'static int str_eq(const char *a, const char *b) { return strcmp(a, b) == 0; }\n'
            + 'static char log_buf[256], last_code[8], last_msg[80];\n'
            + 'static uint32_t log_len;\n'
            + '#include <stdarg.h>\n'
            + 'static void print(const char *fmt, ...) {\n'
            + '    va_list ap; va_start(ap, fmt);\n'
            + '    char buf[128]; size_t o = 0;\n'
            + '    for (const char *p = fmt; *p && o + 24 < sizeof(buf); p++) {\n'
            + '        if (p[0] == \'%\' && p[1] == \'d\') { o += (size_t)snprintf(buf + o, sizeof(buf) - o, "%llu", (unsigned long long)va_arg(ap, uint64_t)); p++; }\n'
            + '        else { buf[o++] = *p; }\n'
            + '    }\n'
            + '    buf[o] = 0; va_end(ap);\n'
            + '    if (log_len + o < sizeof(log_buf)) { memcpy(log_buf + log_len, buf, o); log_len += (uint32_t)o; }\n'
            + '}\n'
            + 'static void fb_reply(const char *code, const char *text) {\n'
            + '    snprintf(last_code, sizeof(last_code), "%s", code);\n'
            + '    snprintf(last_msg, sizeof(last_msg), "%s", text);\n'
            + '}\n'
            + block
            + glue
            + HARNESS[:HARNESS.index("int main(void)")]
            + r"""
int main(void)
{
	if (posix_memalign((void **)&g_pe_image, 0x1000U, 0x20000U) != 0) return 1;
	reset_env();
	/* 0. Non-annibale platform is rejected cleanly on startup and diag command. */
	PLAT = &platform_qemu;
	usb_hp_on_usb_started();
	CHECK(usb_hp.state == USB_HP_DISABLED && usb_hp.latched_err == USB_HP_ERR_NOT_ANNIBALE);
	usb_hp_command("diag");
	CHECK(strcmp(last_code, "FAIL") == 0);
	PLAT = &platform_annibale;

	/* 1. Default init uses Mu-only (allow_diag_fallback=0): disabled when Mu absent. */
	g_mu_present = 0;
	usb_hp_diag_opt_in = 0;
	usb_hp_initialized = 0;
	usb_hp_on_usb_started();
	CHECK(usb_hp_initialized == 1 && usb_hp.state == USB_HP_DISABLED && usb_hp.latched_err == USB_HP_ERR_BAD_FIRMWARE);

	/* 2. Explicit "oem usb-hotplug diag" enables diagnostic fallback only on idle annibale. */
	running_live = (const void *)1;
	usb_hp_command("diag");
	CHECK(strcmp(last_code, "FAIL") == 0);
	running_live = NULL;
	usb_hp_command("bogus");
	CHECK(strcmp(last_code, "FAIL") == 0);
	usb_hp_command("diag");
	CHECK(strcmp(last_code, "OKAY") == 0 && usb_hp.backend == 2 && usb_hp.state == USB_HP_ARMED);

	/* 3. Diagnostic backend skips while XNU owns UFS (!hc_is_uefis_while_running) or !active_watch. */
	uint64_t started = fake_tick;
	uint64_t last_pet = fake_tick;
	held_irq_masked = 1;
	kernel_resources_held = 1;
	active_watch = 1;
	uefis_while_running = 0;
	usb_hp_watch_idle(started, 60ULL, last_pet);
	CHECK(g_sig_calls == 0 && usb_hp.last_skip_reason == USB_HP_ERR_HELD);
	uefis_while_running = 1;
	active_watch = 0;
	usb_hp_watch_idle(started, 60ULL, last_pet);
	CHECK(g_sig_calls == 0 && usb_hp.last_skip_reason == USB_HP_ERR_HELD);
	/* returned-held (kernel_resources_held=1, active_watch=0) stays isolated in cmd_loop_idle. */
	usb_hp_cmd_loop_idle();
	CHECK(g_sig_calls == 0 && usb_hp.last_skip_reason == USB_HP_ERR_HELD);
	active_watch = 1;

	/* 4. Skips when watchdog pet is imminent (>= 4 s since last_pet) or IRQ unmasked. */
	held_irq_masked = 0;
	usb_hp_watch_idle(started, 60ULL, last_pet);
	usb_hp_cmd_loop_idle();
	CHECK(g_sig_calls == 0);
	held_irq_masked = 1;
	fake_tick = last_pet + 4ULL * fake_freq;
	usb_hp_watch_idle(started, 60ULL, last_pet);
	CHECK(g_sig_calls == 0 && usb_hp.last_skip_reason == USB_HP_ERR_BUDGET_INSUFFICIENT);

	/* 5. Active watch dispatches cleanly even with kernel_resources_held=1; report fits 59B stack buf. */
	last_pet = fake_tick;
	usb_hp_watch_idle(started, 60ULL, last_pet);
	CHECK(g_sig_calls == 1 && usb_hp.dispatch_count == 1);
	uint32_t saved_log_len = log_len;
	usb_hp_report();
	CHECK(log_len == saved_log_len && strcmp(last_code, "OKAY") == 0 && strlen(last_msg) <= 59 && strstr(last_msg, "b=2") != NULL);

	/* 6. "oem usb-hotplug off" disables and clears diag opt-in. */
	usb_hp_command("off");
	CHECK(strcmp(last_code, "OKAY") == 0 && usb_hp.state == USB_HP_DISABLED && usb_hp_diag_opt_in == 0);
	free(g_pe_image);
	printf("test-loader-usb-hotplug glue: all checks passed\n");
	return 0;
}
"""
        )
        subprocess.run([
            "cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
            "-fsanitize=address,undefined",
            "-I", str(LOADER), str(glue_c), "-o", str(glue_bin),
        ], check=True)
        subprocess.run([str(glue_bin)], check=True, timeout=10)

        # Verify production call-site wiring across loader fragments.
        loader_c = (LOADER / "loader.c").read_text()
        watch_inc = (LOADER / "loader_03_ufs_block_watch.inc").read_text()
        entry_inc = (LOADER / "loader_06_usb_entry.inc").read_text()
        assert '#include "loader_06d_usb_hotplug.inc"' in loader_c
        watch_loop = watch_inc.split("while (status == 0) {", 1)[1]
        assert watch_loop.index("lc_watch_round(") < watch_loop.index("usb_hp_watch_idle(")
        assert watch_loop.index("break;") < watch_loop.index("usb_hp_watch_idle(")
        assert entry_inc.index("(void)usb_start();") < entry_inc.index("usb_hp_on_usb_started();")
        poll_fn = entry_inc.split("usb_poll_command(void)\n{", 1)[1]
        assert poll_fn.index("usb_hp_note_connected();") < poll_fn.index("/* LC-POLL-BEGIN")
        loop_fn = entry_inc.split("usb_command_loop(void)\n{", 1)[1]
        assert loop_fn.index("usb_hp_cmd_loop_idle();") < loop_fn.index("usb_wait(0xff, 0);")
        assert loop_fn.index("usb_wait(0xff, 0);") < loop_fn.index("usb_hp_note_connected();")

        # Verify full freestanding AArch64 UEFI compilation of loader.c (generic & phone) with -Werror.
        # Under -DDIRECT_PHONE_PLAT, pre-existing loader_ramfb.inc leaves ramfb_phone_screen() unused.
        clang = shutil.which("clang")
        if clang:
            for variant, extra in (
                ("generic", []),
                ("phone", ["-DDIRECT_PHONE_PLAT", "-Wno-unused-function"]),
            ):
                obj = Path(td) / f"loader-{variant}.obj"
                subprocess.run([
                    clang, "--target=aarch64-unknown-windows", "-ffreestanding",
                    "-fno-builtin", "-fno-stack-protector", "-fshort-wchar",
                    "-mgeneral-regs-only", "-O1", "-Wall", "-Wextra",
                    "-Wno-unused-parameter", "-Werror", *extra,
                    "-I", str(LOADER), "-c", str(LOADER / "loader.c"), "-o", str(obj),
                ], check=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
