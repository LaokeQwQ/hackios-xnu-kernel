/*
 * AnnibaleUsbInit: runtime registration and S8 D0 / R1 / D1 native USB integration
 * for locally injected 23G90 Apple USB Device kexts on REDMI K90 (annibale / SM8750).
 *
 * Design invariants (docs/plan/2026-12-20-native-usb-design.md §4.1 & §5):
 *   1. ZERO file-scope C++ dynamic static constructors (emits zero __mod_init_func
 *      entries) so an uninjected kernel or an everyday boot executes zero code.
 *   2. Default annibale_usb=0 with no /chosen/annibale-usb-handoff keeps Fastboot
 *      completely untouched.
 *   3. D0 (annibale_usb=1, no handoff): registers the 4 injected kexts + 6 personalities
 *      and runs a strictly read-only DWC3 + Apps SMMU SID 0x40 survey.
 *   4. R1 (/chosen/annibale-usb-handoff mode=stop-test): halts firmware DWC3, isolates
 *      SID 0x40 via XNU-DRAM-only Stage-1 identity map, logs s8-usb-stop-report.py JSON,
 *      and awaits bounded one-way loader reset without starting AppleUSBXDCI.
 *   5. D1 (/chosen/annibale-usb-handoff mode=device-hs + annibale_usb=1): completes R1,
 *      executes CSFTRST, starts UCSI partner authorization, instantiates AnnibaleUsbNub
 *      and runtime-cloned 280-slot AnnibaleDwc3Xdci, and schedules pre-deadline quiesce.
 */
extern "C" {
#include <kern/thread_call.h>
#include <mach/kmod.h>
#ifndef ANNIBALE_USB_INIT_HOST_TEST
#include <pexpert/device_tree.h>
#endif
#include <pexpert/pexpert.h>
extern kmod_info_t g_kernel_kmod_info;
}

#include <IOKit/IOCatalogue.h>
#include <IOKit/IOLib.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSString.h>
#include <libkern/c++/OSSymbol.h>
#include <libkern/c++/OSUnserialize.h>

#include "AnnibaleUsbStamp.h"

extern "C" {
extern const uint8_t annibale_usb_ro_start[];
extern const uint8_t annibale_usb_ro_end[];
extern const uint8_t annibale_usb_text_start[];
extern const uint8_t annibale_usb_text_end[];
extern const uint8_t annibale_usb_const_start[];
extern const uint8_t annibale_usb_const_end[];
extern uint8_t       annibale_usb_data_start[];
extern uint8_t       annibale_usb_data_end[];

void AnnibaleUsbScheduleInit(void);
}

#ifndef ANNIBALE_USB_INIT_HOST_TEST
#include "AnnibaleUsbRuntime.inc"
#endif

typedef void (*annibale_usb_ctor_t)(void);

/* Plain POD globals only: must emit zero __mod_init_func entries. */
static uint32_t      gAnnibaleUsbScheduled;
static uint32_t      gAnnibaleUsbRegistered;
static thread_call_t gAnnibaleUsbInitCall;

static bool
annibale_usb_verify_class(const char *name, uint32_t expected_size)
{
	const OSSymbol *sym = OSSymbol::withCString(name);
	if (sym == NULL) {
		IOLog("annibale_usb: failed to allocate OSSymbol for %s\n", name);
		return false;
	}
	const OSMetaClass *mc = OSMetaClass::getMetaClassWithName(sym);
	sym->release();
	if (mc == NULL) {
		IOLog("annibale_usb: missing registered class %s\n", name);
		return false;
	}
	uint32_t actual = (uint32_t)mc->getClassSize();
	if (expected_size != 0 && actual != expected_size) {
		IOLog("annibale_usb: class %s size mismatch: got 0x%x expected 0x%x\n",
		    name, actual, expected_size);
		return false;
	}
	IOLog("annibale_usb: verified class %s (size=0x%x)\n", name, actual);
	return true;
}

#ifndef ANNIBALE_USB_INIT_HOST_TEST
static int
annibale_usb_read_handoff_dt(struct annibale_usb_handoff_dt *out)
{
	DTEntry chosen = NULL;
	const void *prop = NULL;
	unsigned int prop_len = 0;

	if (SecureDTLookupEntry(NULL, "/chosen", &chosen) != kSuccess ||
	    SecureDTGetProperty(chosen, "annibale-usb-handoff", &prop, &prop_len) != kSuccess) {
		return USB_HO_ABSENT;
	}
	return annibale_usb_validate_handoff_dt(prop, (size_t)prop_len, usb_read_cntvct(), out);
}
#endif

static bool
annibale_usb_register_injected_classes(const struct annibale_usb_stamp **stamp_out)
{
	if (gIOCatalogue == NULL) {
		IOLog("annibale_usb: gIOCatalogue not ready; aborting native USB registration\n");
		return false;
	}

	uintptr_t ro_span    = (uintptr_t)(annibale_usb_ro_end - annibale_usb_ro_start);
	uintptr_t text_span  = (uintptr_t)(annibale_usb_text_end - annibale_usb_text_start);
	uintptr_t const_span = (uintptr_t)(annibale_usb_const_end - annibale_usb_const_start);
	uintptr_t data_span  = (uintptr_t)(annibale_usb_data_end - annibale_usb_data_start);
	if (ro_span != ANNIBALE_USB_RO_CAP || text_span != ANNIBALE_USB_TEXT_CAP ||
	    const_span != ANNIBALE_USB_CONST_CAP || data_span != ANNIBALE_USB_DATA_CAP) {
		IOLog("annibale_usb: reserved section sizes unexpected (%lu/%lu/%lu/%lu)\n",
		    (unsigned long)ro_span, (unsigned long)text_span,
		    (unsigned long)const_span, (unsigned long)data_span);
		return false;
	}

	const struct annibale_usb_stamp *st =
	    (const struct annibale_usb_stamp *)(const void *)annibale_usb_ro_start;
	const char *err = NULL;
	if (!annibale_usb_validate_stamp(st,
	    (uint64_t)(uintptr_t)annibale_usb_ro_start,
	    (uint64_t)(uintptr_t)annibale_usb_text_start,
	    (uint64_t)(uintptr_t)annibale_usb_const_start,
	    (uint64_t)(uintptr_t)annibale_usb_data_start,
	    annibale_usb_ro_start,
	    annibale_usb_const_start,
	    &err)) {
		IOLog("annibale_usb: skipping native USB init (%s)\n", err != NULL ? err : "invalid stamp");
		return false;
	}

	IOLog("annibale_usb: valid stamp ios=%s ctors=%u kt=%u kv=%u xml=%u B\n",
	    st->ios_build, st->mod_init_count, st->kalloc_type_count,
	    st->kalloc_var_count, st->xml_len);

	void *load_handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
	if (load_handle == NULL) {
		IOLog("annibale_usb: OSMetaClass::preModLoad failed\n");
		return false;
	}

	bool ctors_ok = true;
	uint32_t ran = 0;
	for (uint32_t k = 0; k < ANNIBALE_USB_KEXT_COUNT && ctors_ok; k++) {
		for (uint32_t i = 0; i < st->mod_init_cnt[k]; i++) {
			uint64_t fn_va = annibale_usb_rd64(
			    annibale_usb_const_start + st->mod_init_off[k] + (size_t)i * 8u);
			annibale_usb_ctor_t fn = (annibale_usb_ctor_t)(uintptr_t)fn_va;
			fn();
			ran++;
			if (!OSMetaClass::checkModLoad(load_handle)) {
				IOLog("annibale_usb: checkModLoad failed at kext %u ctor %u\n", k, i);
				ctors_ok = false;
				break;
			}
		}
	}

	OSReturn post_ret = OSMetaClass::postModLoad(load_handle);
	if (!ctors_ok || post_ret != kOSReturnSuccess) {
		IOLog("annibale_usb: class registration failed (ran=%u postModLoad=0x%x)\n",
		    ran, (unsigned)post_ret);
		return false;
	}

	bool classes_ok = true;
	classes_ok &= annibale_usb_verify_class("IOUSBDeviceController", st->expected_controller_sz);
	classes_ok &= annibale_usb_verify_class("AppleUSBXDCI", st->expected_xdci_sz);
	classes_ok &= annibale_usb_verify_class("AppleUSBDeviceMux", 0);
	classes_ok &= annibale_usb_verify_class("IOUSBDeviceConfigurator", 0);
	classes_ok &= annibale_usb_verify_class("IOUSBDeviceInterface", 0);
	classes_ok &= annibale_usb_verify_class("IOUSBDeviceInterfaceReserved", 0);
	if (!classes_ok) {
		IOLog("annibale_usb: class verification failed; skipping personality registration\n");
		return false;
	}

	const char *xml = (const char *)(annibale_usb_ro_start + st->xml_off);
	OSString *parse_err = NULL;
	/* XNU OSUnserializeXML requires bufferSize to include the trailing NUL byte. */
	OSObject *parsed = OSUnserializeXML(xml, (size_t)st->xml_len + 1u, &parse_err);
	if (parsed == NULL) {
		IOLog("annibale_usb: OSUnserializeXML failed: %s\n",
		    parse_err != NULL ? parse_err->getCStringNoCopy() : "unknown");
		OSSafeReleaseNULL(parse_err);
		return false;
	}
	OSSafeReleaseNULL(parse_err);

	OSArray *drivers = OSDynamicCast(OSArray, parsed);
	if (drivers == NULL || drivers->getCount() != st->expected_personalities) {
		IOLog("annibale_usb: personality array invalid (count=%u expected=%u)\n",
		    drivers != NULL ? (unsigned)drivers->getCount() : 0u,
		    st->expected_personalities);
		parsed->release();
		return false;
	}

	bool added = gIOCatalogue->addDrivers(drivers, true);
	unsigned int n_added = (unsigned int)drivers->getCount();
	parsed->release();
	if (!added) {
		IOLog("annibale_usb: gIOCatalogue->addDrivers failed\n");
		return false;
	}

#ifndef ANNIBALE_USB_INIT_HOST_TEST
	gUsbRt.classes_ready = true;
#endif
	if (stamp_out != NULL) {
		*stamp_out = st;
	}
	IOLog("annibale_usb: registration complete (ctors=%u personalities=%u controller=0x%x xdci=0x%x)\n",
	    ran, n_added, st->expected_controller_sz, st->expected_xdci_sz);
	return true;
}

static void
annibale_usb_init_worker(thread_call_param_t param0, thread_call_param_t param1)
{
	(void)param0;
	(void)param1;

	uint32_t expected = 0;
	if (!__atomic_compare_exchange_n(&gAnnibaleUsbRegistered, &expected, 1u, false,
	    __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
		return;
	}

	uint32_t enable = 0;
	bool usb_arg = PE_parse_boot_argn("annibale_usb", &enable, sizeof(enable)) && enable != 0;
#ifdef ANNIBALE_USB_INIT_HOST_TEST
	if (!usb_arg) {
		return;
	}
	(void)annibale_usb_register_injected_classes(NULL);
#else
	bool is_annibale = annibale_platform_is_annibale();

	struct annibale_usb_handoff_dt dt;
	bzero(&dt, sizeof(dt));
	int ho_err = annibale_usb_read_handoff_dt(&dt);
	enum annibale_usb_stage stage = annibale_usb_stage_decide(usb_arg, is_annibale, ho_err, &dt);

	gUsbRt.stage = (uint32_t)stage;
	gUsbRt.handoff_err = (uint32_t)ho_err;
	if (ho_err == USB_HO_OK) {
		gUsbRt.handoff = dt;
	}
	annibale_usbc_set_s8_status_fn(annibale_usb_format_s8_status);

	if (stage == USB_STAGE_OFF) {
		return;
	}
	if (stage == USB_STAGE_REJECTED) {
		IOLog("annibale_usb: handoff rejected (ho_err=%d mode=%u annibale_usb=%u is_annibale=%u)\n",
		    ho_err, dt.mode, usb_arg ? 1U : 0U, is_annibale ? 1U : 0U);
		return;
	}
	if (stage == USB_STAGE_R1_STOP_TEST) {
		annibale_usb_run_r1_stop_test(&dt);
		return;
	}

	if (stage == USB_STAGE_D1_DEVICE_HS) {
		usb_boot_guard_start(&dt);
	}
	const struct annibale_usb_stamp *st = NULL;
	if (!annibale_usb_register_injected_classes(&st)) {
		return;
	}
	if (stage == USB_STAGE_D0_SURVEY) {
		annibale_usb_run_d0_survey();
		return;
	}
	if (stage == USB_STAGE_D1_DEVICE_HS) {
		annibale_usb_run_d1_device_hs(st, &dt);
	}
#endif
}

extern "C" void
AnnibaleUsbScheduleInit(void)
{
	uint32_t enable = 0;
	bool usb_arg = PE_parse_boot_argn("annibale_usb", &enable, sizeof(enable)) && enable != 0;
#ifdef ANNIBALE_USB_INIT_HOST_TEST
	bool has_handoff = false;
#else
	DTEntry chosen = NULL;
	const void *prop = NULL;
	unsigned int prop_len = 0;
	bool has_handoff = (SecureDTLookupEntry(NULL, "/chosen", &chosen) == kSuccess &&
	    SecureDTGetProperty(chosen, "annibale-usb-handoff", &prop, &prop_len) == kSuccess &&
	    prop_len > 0U);
#endif

	if (!usb_arg && !has_handoff) {
		return;
	}
	uint32_t expected = 0;
	if (!__atomic_compare_exchange_n(&gAnnibaleUsbScheduled, &expected, 1u, false,
	    __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
		return;
	}
	gAnnibaleUsbInitCall = thread_call_allocate(annibale_usb_init_worker, NULL);
	if (gAnnibaleUsbInitCall == NULL) {
		IOLog("annibale_usb: thread_call_allocate failed\n");
		return;
	}
	thread_call_enter(gAnnibaleUsbInitCall);
}
