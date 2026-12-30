/*
 * AnnibaleBattery: the phone's battery as iOS looks for it, an IOPMPowerSource.
 *
 * powerd finds every service of the class IOPMPowerSource (it calls the first "InternalBattery-0"),
 * listens for its kIOPMMessageBatteryStatusHasChanged and then reads its properties: whether a
 * battery is installed, CurrentCapacity and MaxCapacity (without both it gives up on the battery),
 * whether a charger is connected and charging, voltage, current, cycles, the charger's details.
 * From them it makes the power sources list (IOPSCopyPowerSourcesInfo) and posts its notifications,
 * and everything else follows from that: the status bar's battery, the lock screen's "Charging",
 * the Batteries widget, Settings > Battery.
 *
 * The values come from bsd/dev/annibale/annibale_battery.c (the BQ27Z561 fuel gauge, and whether a
 * supply is attached from the VBUS that the audio DSP's charger measures) by way of
 * bsd/dev/annibale/annibale_battery_state.c, which calls AnnibaleBatteryReport() with every reading.
 * Nothing here asks the charger anything or tells it anything.
 *
 * The service itself is made at boot by AnnibaleBatteryStart() (from annibale_battery_init, next
 * to the AppleSMC stub), publishing skeleton BatteryData/ChargerData dictionaries before any real
 * reading exists. batteryintelligenced's first XPC activity can run before the DSP's first reading
 * arrives; when it found no power source at all, the absent properties turned into a nil member
 * and an NSInvalidArgumentException while it built @{ smcData: ..., systemState: ... }. An early
 * service with the empty dictionaries closes that window (its once-per-boot abort, then stable on
 * relaunch).
 *
 * As on Apple's newer batteries, CurrentCapacity is the percentage that the phone shows (and
 * MaxCapacity 100); the charges in mAh are AppleRawCurrentCapacity (the gauge's RemainingCapacity),
 * AppleRawMaxCapacity (what the gauge has learnt a full charge to be), NominalChargeCapacity and
 * DesignCapacity.
 */

#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/pwr_mgt/IOPM.h>
#include <IOKit/pwr_mgt/IOPMPowerSource.h>
#include <kern/clock.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <libkern/c++/OSSymbol.h>

/* The same as struct annibale_battery_state in bsd/sys/annibale_input.h, which is not seen from here. */
struct annibale_battery_state {
	uint32_t size;
	int32_t percent_hundredths;
	int32_t voltage_uv;
	int32_t current_ua;             /* more than 0 while the battery takes charge */
	int32_t temperature_hundredths;
	int32_t present, external, status;
	int32_t charge_uah, full_uah, design_uah, cycles;  /* -1 for unavailable charge_uah or cycles */
	int32_t usb_type;
	int32_t usb_voltage_uv, usb_current_ua;
};

extern "C" void AnnibaleBatteryReport(const void * state, unsigned size);
extern "C" bool AnnibaleBatteryStart(void);
extern "C" bool annibale_battery_bypass_active(void);
extern "C" int annibale_battery_soh(void);

class AnnibaleBattery : public IOPMPowerSource
{
	OSDeclareDefaultStructors(AnnibaleBattery);
	typedef IOPMPowerSource super;

public:
	void report(const struct annibale_battery_state * b);
	void placeholders(void);

private:
	void number(const char * key, long long value);
	void number64(const char * key, long long value);
	void flag(const char * key, bool value);
	void string(const char * key, const char * value);
	void object(const char * key, OSObject * value);
	void dicts(const struct annibale_battery_state * b, int percent, long long nominal_mah, bool bypass, bool boot);
};

OSDefineMetaClassAndStructors(AnnibaleBattery, IOPMPowerSource);

static AnnibaleBattery * battery;

void
AnnibaleBattery::number(const char * key, long long value)
{
	const OSSymbol * symbol = OSSymbol::withCString(key);
	OSNumber * n = OSNumber::withNumber((unsigned long long) value, 32);

	if (symbol != NULL && n != NULL) {
		setPSProperty(symbol, n);
	}
	OSSafeReleaseNULL(n);
	OSSafeReleaseNULL(symbol);
}

void
AnnibaleBattery::number64(const char * key, long long value)
{
	const OSSymbol * symbol = OSSymbol::withCString(key);
	OSNumber * n = OSNumber::withNumber((unsigned long long) value, 64);

	if (symbol != NULL && n != NULL) {
		setPSProperty(symbol, n);
	}
	OSSafeReleaseNULL(n);
	OSSafeReleaseNULL(symbol);
}

void
AnnibaleBattery::flag(const char * key, bool value)
{
	const OSSymbol * symbol = OSSymbol::withCString(key);

	if (symbol != NULL) {
		setPSProperty(symbol, value ? kOSBooleanTrue : kOSBooleanFalse);
	}
	OSSafeReleaseNULL(symbol);
}

void
AnnibaleBattery::string(const char * key, const char * value)
{
	const OSSymbol * symbol = OSSymbol::withCString(key);
	OSString * s = value != NULL ? OSString::withCString(value) : NULL;

	if (symbol != NULL && s != NULL) {
		setPSProperty(symbol, s);
	}
	OSSafeReleaseNULL(s);
	OSSafeReleaseNULL(symbol);
}

void
AnnibaleBattery::object(const char * key, OSObject * value)
{
	const OSSymbol * symbol = OSSymbol::withCString(key);

	if (symbol != NULL && value != NULL) {
		setPSProperty(symbol, value);
	}
	OSSafeReleaseNULL(symbol);
}

/*
 * What iOS calls the charger by (IOPSKeysPrivate.h's kIOPSFamilyCode*, iokit_family_err(sub_iokit_usb, n)),
 * from Linux's POWER_SUPPLY_USB_TYPE_*, as the DSP gives it.
 */
static unsigned
family_code(int usb_type)
{
	switch (usb_type) {
	case 1: return 0xe0004000;      /* SDP, a computer's port: kIOPSFamilyCodeUSBHost */
	case 2: return 0xe0004004;      /* DCP, a charger: kIOPSFamilyCodeUSBChargingPortDedicated */
	case 3: return 0xe0004005;      /* CDP, a computer's charging port: kIOPSFamilyCodeUSBChargingPortDownstream */
	case 5: return 0xe0004009;      /* USB-C: kIOPSFamilyCodeUSBCTypeC */
	case 6: case 7: case 8: return 0xe000400a;      /* USB Power Delivery: kIOPSFamilyCodeUSBCPD */
	default: return 0xe0004007;     /* kIOPSFamilyCodeUSBUnknown */
	}
}

static void
set_u32(OSDictionary * dict, const char * key, uint32_t value)
{
	OSNumber * n = OSNumber::withNumber((unsigned long long) value, 32);

	if (n != NULL) {
		dict->setObject(key, n);
		n->release();
	}
}

static void
set_data(OSDictionary * dict, const char * key, const void * bytes, unsigned len)
{
	OSData * d = OSData::withBytes(bytes, len);

	if (d != NULL) {
		dict->setObject(key, d);
		d->release();
	}
}

static void
set_str(OSDictionary * dict, const char * key, const char * text)
{
	OSString * s = text != NULL ? OSString::withCString(text) : NULL;

	if (s != NULL) {
		dict->setObject(key, s);
		s->release();
	}
}

/*
 * batteryintelligenced pulls BatteryData/ChargerData out of the registry
 * properties (IORegistryEntryCreateCFProperties on the first IOPMPowerSource
 * match): BatteryAlgorithmsInit requires non-empty BatteryData, ChargerData, and
 * BatteryData["LifetimeData"], and OnDeviceACAM (BatteryAlgorithms.framework)
 * expects TimeAtHighSoc as NSData of 4-byte integer bins
 * (CommonSerialization::convertTeqIntoScalar(NSData *) weighs each bin) and
 * VacVoltageLimit in [4335, 4505] mV; powerd's battery data collection also
 * takes TimeAtHighSoc only as NSData.
 */
void
AnnibaleBattery::dicts(const struct annibale_battery_state * b, int percent, long long nominal_mah, bool bypass, bool boot)
{
	OSDictionary * battData = OSDictionary::withCapacity(8);
	OSDictionary * lifetime = OSDictionary::withCapacity(3);
	OSDictionary * chargerData = OSDictionary::withCapacity(4);
	if (battData != NULL && lifetime != NULL && chargerData != NULL) {
		int32_t cycles = b != NULL ? b->cycles : -1;
		uint32_t cycleCount = cycles > 0 ? (uint32_t) cycles : 0u;
		uint32_t teqZero = 0u;
		uint64_t up_ns = 0;
		absolutetime_to_nanoseconds(mach_absolute_time(), &up_ns);
		uint32_t op_mins = (uint32_t)(up_ns / (60ULL * NSEC_PER_SEC));
		if (cycles >= 0) {
			set_u32(battData, "CycleCount", cycleCount);
		}
		if (!boot && b != NULL) {
			if (b->design_uah > 0) {
				set_u32(battData, "DesignCapacity", (uint32_t)(b->design_uah / 1000));
			}
			if (b->voltage_uv > 0) {
				set_u32(battData, "Voltage", (uint32_t)(b->voltage_uv / 1000));
			}
			if (b->present != 0) {
				set_u32(battData, "StateOfCharge", (uint32_t) percent);
			}
			if (nominal_mah > 0) {
				OSArray * qmax = OSArray::withCapacity(1);
				OSNumber * qn = OSNumber::withNumber((unsigned long long) nominal_mah, 32);
				if (qmax != NULL && qn != NULL) {
					qmax->setObject(qn);
					battData->setObject("Qmax", qmax);
				}
				OSSafeReleaseNULL(qn);
				OSSafeReleaseNULL(qmax);
			}
		}
		set_str(battData, "Serial", "ANNIBALE0001");
		set_u32(lifetime, "TotalOperatingTime", op_mins);
		set_u32(lifetime, "CycleCountLastQmax", cycleCount);
		set_data(lifetime, "TimeAtHighSoc", &teqZero, sizeof(teqZero));
		set_u32(chargerData, "VacVoltageLimit", 4400u);
		set_u32(chargerData, "ChargingVoltage",
		    (!boot && b != NULL && b->external && b->usb_voltage_uv > 0) ? (uint32_t)(b->usb_voltage_uv / 1000) : 0u);
		set_u32(chargerData, "ChargingCurrent",
		    (!boot && b != NULL && b->external && b->usb_current_ua > 0) ? (uint32_t)(b->usb_current_ua / 1000) : 0u);
		chargerData->setObject("BypassCharging", bypass ? kOSBooleanTrue : kOSBooleanFalse);
		battData->setObject("LifetimeData", lifetime);
		if (boot || cycles >= 0) {
			object("BatteryData", battData);
		}
		object("ChargerData", chargerData);
	}
	OSSafeReleaseNULL(battData);
	OSSafeReleaseNULL(lifetime);
	OSSafeReleaseNULL(chargerData);
}

/* The empty BatteryData/ChargerData skeletons for the service made at boot, before the first reading. */
void
AnnibaleBattery::placeholders(void)
{
	dicts(NULL, 0, 0LL, false, true);
	/* setPSProperty stages the dictionaries; publish them before clients match. */
	updateStatus();
}

void
AnnibaleBattery::report(const struct annibale_battery_state * b)
{
	int percent = (b->percent_hundredths + 50) / 100;

	percent = percent < 0 ? 0 : percent > 100 ? 100 : percent;
	bool bypass_active = b->external != 0 && b->status != 1 && annibale_battery_bypass_active();
	setBatteryInstalled(b->present != 0);
	setExternalConnected(b->external != 0);
	setExternalChargeCapable(b->external != 0);
	/*
	 * IsCharging while the charger charges, as AppleSmartBattery sets it from the charger's status with
	 * a supply connected (kMStateCmd in PowerManagement's AppleSmartBattery.cpp); FullyCharged once the
	 * charger has stopped at the shown 100%. annibale_battery.c makes status from the charger's state.
	 * The bolt does not depend on IsCharging: powerd publishes AppleRawExternalConnected as "Show
	 * Charging UI", and BatteryCenter's device is charging with "Is Charging" or "Show Charging UI".
	 * powerd sets "Is Finishing Charge" with IsCharging from 99%, and "Is Charged" on a supply without
	 * IsCharging with FullyCharged or at 100%.
	 */
	setIsCharging(b->external != 0 && b->status == 1); /* POWER_SUPPLY_STATUS_CHARGING */
	flag("FullyCharged", b->status == 4); /* POWER_SUPPLY_STATUS_FULL */
	flag("BypassCharging", bypass_active);
	flag("AppleRawExternalConnected", b->external != 0);
	flag("AtCriticalLevel", b->present != 0 && percent <= 5);
	number("PermanentFailureStatus", 0);
	string("Serial", "ANNIBALE0001");
	if (b->present != 0) {
		setCurrentCapacity((unsigned) percent);
		setMaxCapacity(100);
	}
	setVoltage((unsigned) (b->voltage_uv / 1000));
	number("AppleRawBatteryVoltage", b->voltage_uv / 1000);
	/* Use 64-bit OSNumber for Amperage so signed discharge currents (-mA) never wrap to 2^32 - |mA|. */
	long long current_ma = (long long)(b->current_ua / 1000);
	number64(kIOPMPSAmperageKey, current_ma);
	number64("InstantAmperage", current_ma);
	number64("Temperature", (long long)b->temperature_hundredths);
	if (b->external == 0 && b->current_ua < 0 && b->charge_uah >= 0) {
		uint64_t drain_ua = (uint64_t)(-(int64_t)b->current_ua);
		uint64_t mins = ((uint64_t)b->charge_uah * 60ULL) / drain_ua;
		if (mins < 1ULL) {
			mins = 1ULL;
		} else if (mins > 65534ULL) {
			mins = 65534ULL;
		}
		number("AvgTimeToEmpty", (long long)mins);
		number("TimeRemaining", (long long)mins);
	} else {
		number("AvgTimeToEmpty", 65535);
		number("TimeRemaining", 65535);
	}
	{
		clock_sec_t secs = 0;
		clock_usec_t usecs = 0;
		clock_get_calendar_microtime(&secs, &usecs);
		if (secs > 0) {
			number("UpdateTime", (long long)secs);
		}
	}
	int soh = annibale_battery_soh();
	long long full_mah = b->full_uah > 0 ? (long long)(b->full_uah / 1000) : 0LL;
	long long design_mah = b->design_uah > 0 ? (long long)(b->design_uah / 1000) : 0LL;
	long long nominal_mah = full_mah;
	if (design_mah > 0 && soh > 0 && soh <= 100) {
		long long soh_mah = (design_mah * (long long)soh + 50LL) / 100LL;
		if (soh_mah > nominal_mah) {
			nominal_mah = soh_mah;
		}
	}
	if (b->charge_uah >= 0) {
		number("AppleRawCurrentCapacity", b->charge_uah / 1000);
	}
	if (b->full_uah > 0) {
		number("AppleRawMaxCapacity", full_mah);
		number("NominalChargeCapacity", nominal_mah > 0 ? nominal_mah : full_mah);
	}
	if (b->design_uah > 0) {
		number("DesignCapacity", design_mah);
		if (soh > 0 && soh <= 100) {
			number("MaximumCapacityPercent", soh);
		} else if (b->full_uah > 0) {
			long long max_pct = ((long long)b->full_uah * 100LL + (long long)b->design_uah / 2LL) /
			    (long long)b->design_uah;
			/* An implausible near-zero ratio is missing data, not 1% health. */
			if (max_pct > 0) {
				number("MaximumCapacityPercent", max_pct > 100 ? 100 : max_pct);
			}
		}
	}
	if (b->cycles >= 0) {
		setCycleCount((unsigned) b->cycles);
	}
	/* Update ChargerData even on a partial read; retain the last valid cycle history. */
	dicts(b, percent, nominal_mah, bypass_active, false);

	if (b->external) {
		OSDictionary * adapter = OSDictionary::withCapacity(6);
		int64_t mv = b->usb_voltage_uv > 0 ? (int64_t)(b->usb_voltage_uv / 1000) : 0;
		int64_t ma = b->usb_current_ua > 0 ? (int64_t)(b->usb_current_ua / 1000) : 0;
		OSNumber * n;

		if (adapter != NULL) {
			/* Publish voltage, current and watts only when the contract is confirmed (§4.2). */
			if (mv > 0 && ma > 0) {
				uint64_t watts = ((uint64_t)mv * (uint64_t)ma + 500000ULL) / 1000000ULL;
				if ((n = OSNumber::withNumber(watts, 32)) != NULL) {
					adapter->setObject(kIOPMPSAdapterDetailsWattsKey, n);
					n->release();
				}
				if ((n = OSNumber::withNumber((uint64_t)ma, 32)) != NULL) {
					adapter->setObject(kIOPMPSAdapterDetailsAmperageKey, n);
					n->release();
				}
				if ((n = OSNumber::withNumber((uint64_t)mv, 32)) != NULL) {
					adapter->setObject(kIOPMPSAdapterDetailsVoltage, n);
					n->release();
				}
			}
			if ((n = OSNumber::withNumber((unsigned long long) family_code(b->usb_type), 32)) != NULL) {
				adapter->setObject(kIOPMPSAdapterDetailsFamilyKey, n);
				n->release();
			}
			adapter->setObject("IsWireless", kOSBooleanFalse);
			object(kIOPMPSAdapterDetailsKey, adapter);
			adapter->release();
		}
	} else {
		OSDictionary * none = OSDictionary::withCapacity(1);
		OSNumber * n = OSNumber::withNumber(0ULL, 32);    /* kIOPSFamilyCodeDisconnected */

		if (none != NULL && n != NULL) {
			none->setObject(kIOPMPSAdapterDetailsFamilyKey, n);
			object(kIOPMPSAdapterDetailsKey, none);
		}
		OSSafeReleaseNULL(n);
		OSSafeReleaseNULL(none);
	}
	updateStatus();
}

static AnnibaleBattery *
make_service(void)
{
	AnnibaleBattery * made = OSTypeAlloc(AnnibaleBattery);
	IOService * platform = IOService::getPlatform();

	if (platform == NULL || made == NULL || !made->init()) {
		OSSafeReleaseNULL(made);
		return NULL;
	}
	if (!made->attach(platform)) {
		made->release();
		return NULL;
	}
	made->setName("AnnibaleBattery");
	if (!made->start(platform)) {
		made->detach(platform);
		made->release();
		return NULL;
	}
	made->placeholders();
	made->registerService();
	return made;
}

/* At boot (annibale_battery_init), so the power source exists before daemons ask for it; readings fill in later. */
bool
AnnibaleBatteryStart(void)
{
	if (battery == NULL) {
		battery = make_service();
	}
	return battery != NULL;
}

/* With every reading of the battery (bsd/dev/annibale/annibale_battery_state.c). One caller at a time. */
void
AnnibaleBatteryReport(const void * state, unsigned size)
{
	const struct annibale_battery_state * b = (const struct annibale_battery_state *) state;

	if (size != sizeof(struct annibale_battery_state) || b->size != sizeof(struct annibale_battery_state)) {
		static bool said;

		if (!said) {
			said = true;
			IOLog("AnnibaleBattery: the battery's state is %u bytes, not %lu: bsd/sys/annibale_input.h and this file disagree\n",
			    size, sizeof(struct annibale_battery_state));
		}
		return;
	}
	if (battery == NULL && !AnnibaleBatteryStart()) {
		return;
	}
	battery->report(b);
	static bool announced;
	if (!announced) {
		announced = true;
		IOLog("AnnibaleBattery: the battery's power source is up: %d%%, %s\n", (b->percent_hundredths + 50) / 100,
		    b->external ? (b->status == 1 ? "charging" : "on a charger, not charging") : "not on a charger");
	}
	/* each change of charger or charging state, to tell a charger that drops out from one that stops charging */
	static int32_t external = -1, status = -1;
	if (b->external != external || b->status != status) {
		external = b->external;
		status = b->status;
		IOLog("AnnibaleBattery: %d%%, %s, status %d, %d mA; USB type %d, %d mV, %d mA\n", (b->percent_hundredths + 50) / 100,
		    b->external ? "on a charger" : "not on a charger", b->status, b->current_ua / 1000, b->usb_type,
		    b->usb_voltage_uv / 1000, b->usb_current_ua / 1000);
	}
}
