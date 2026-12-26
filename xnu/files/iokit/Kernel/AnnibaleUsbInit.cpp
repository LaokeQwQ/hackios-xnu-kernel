/*
 * AnnibaleUsbInit: runtime registration skeleton for locally injected native USB classes
 * and matching dictionaries (S8 K1/K2/D0).
 *
 * Design invariants (docs/plan/2026-12-20-native-usb-design.md §4.1):
 *   1. ZERO file-scope C++ dynamic static constructors (emits zero __mod_init_func
 *      entries) so an uninjected kernel or a run with annibale_usb=0 executes zero code.
 *   2. Gated by explicit boot-arg annibale_usb=1 (default 0 until D3 acceptance).
 *   3. Validates stamp CRC, runtime VAs, bounds, matching XML, mod_init targets, and all
 *      66 kalloc_type + 13 kalloc_var untouched views before invoking any injected ctor.
 *   4. Registers classes via OSMetaClass::preModLoad / 22 ctors / postModLoad, verifies
 *      IOUSBDeviceController (0x430), AppleUSBXDCI (0x2638), and AppleUSBDeviceMux, then
 *      publishes the 6 stripped personalities via gIOCatalogue->addDrivers().
 *   5. Does NOT touch DWC3 registers or create any controller nub (K2/D0 stops here).
 */
extern "C" {
#include <kern/thread_call.h>
#include <mach/kmod.h>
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

	if (gIOCatalogue == NULL) {
		IOLog("annibale_usb: gIOCatalogue not ready; aborting native USB registration\n");
		return;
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
		return;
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
		return;
	}

	IOLog("annibale_usb: valid stamp ios=%s ctors=%u kt=%u kv=%u xml=%u B\n",
	    st->ios_build, st->mod_init_count, st->kalloc_type_count,
	    st->kalloc_var_count, st->xml_len);

	void *load_handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
	if (load_handle == NULL) {
		IOLog("annibale_usb: OSMetaClass::preModLoad failed\n");
		return;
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
		return;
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
		return;
	}

	const char *xml = (const char *)(annibale_usb_ro_start + st->xml_off);
	OSString *parse_err = NULL;
	/* XNU OSUnserializeXML requires bufferSize to include the trailing NUL byte. */
	OSObject *parsed = OSUnserializeXML(xml, (size_t)st->xml_len + 1u, &parse_err);
	if (parsed == NULL) {
		IOLog("annibale_usb: OSUnserializeXML failed: %s\n",
		    parse_err != NULL ? parse_err->getCStringNoCopy() : "unknown");
		OSSafeReleaseNULL(parse_err);
		return;
	}
	OSSafeReleaseNULL(parse_err);

	OSArray *drivers = OSDynamicCast(OSArray, parsed);
	if (drivers == NULL || drivers->getCount() != st->expected_personalities) {
		IOLog("annibale_usb: personality array invalid (count=%u expected=%u)\n",
		    drivers != NULL ? (unsigned)drivers->getCount() : 0u,
		    st->expected_personalities);
		parsed->release();
		return;
	}

	bool added = gIOCatalogue->addDrivers(drivers, true);
	unsigned int n_added = (unsigned int)drivers->getCount();
	parsed->release();
	if (!added) {
		IOLog("annibale_usb: gIOCatalogue->addDrivers failed\n");
		return;
	}

	IOLog("annibale_usb: registration complete (ctors=%u personalities=%u controller=0x%x xdci=0x%x)\n",
	    ran, n_added, st->expected_controller_sz, st->expected_xdci_sz);
}

extern "C" void
AnnibaleUsbScheduleInit(void)
{
	uint32_t enable = 0;

	if (!PE_parse_boot_argn("annibale_usb", &enable, sizeof(enable)) || enable == 0) {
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
