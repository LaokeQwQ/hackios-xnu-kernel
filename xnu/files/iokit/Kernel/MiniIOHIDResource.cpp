/*
 * MiniIOHIDResource: clean-room XNU 12377 stand-in for Apple's IOHIDResource
 * and IOHIDResourceDeviceUserClient (verified against 23G90 IOKit.framework).
 *
 * Bridges stock iOS bluetoothd (HOGP / Classic HID via IOHIDUserDeviceCreateWithOptions)
 * and root userland verification tools directly into /dev/annibale-ext-hid
 * (annibale_ext_hid_dev_*), unlocking native Bluetooth keyboards, mice, game
 * controllers, and styluses without modifying bluetoothd.
 *
 * Concurrency & lifetime invariants:
 *   - No global C++ objects with constructors (zero __mod_init_func).
 *   - gHidResLock protects only the 22-slot client ownership table.
 *   - fLock protects per-client parser state and IODataQueue enqueue.
 *   - annibale_ext_hid_dev_*() and sendAsyncResult64() are ALWAYS invoked
 *     strictly outside both gHidResLock and fLock (acyclic lock hierarchy).
 */

#include <IOKit/IOSharedDataQueue.h>
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <libkern/OSSerializeBinary.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <libkern/c++/OSUnserialize.h>
#include <sys/proc.h>
#include <sys/systm.h>
#include <string.h>

#include "../../bsd/dev/annibale/annibale_hid_parser.h"
#include "MiniDrivers.h"

#define kIOHIDResourceMaxPropBytes   16384u
#define kIOHIDResourceQueueCapacity  4096u
#define kIOHIDResourceMaxBatchKeys   32u

class IOHIDResource : public IOService
{
	OSDeclareDefaultStructors(IOHIDResource);

public:
	virtual bool start(IOService * provider) APPLE_KEXT_OVERRIDE;
};

class IOHIDResourceDeviceUserClient : public IOUserClient
{
	OSDeclareDefaultStructors(IOHIDResourceDeviceUserClient);

private:
	IOLock * fLock;
	IOSharedDataQueue * fQueue;
	IOMemoryDescriptor * fQueueMemory;
	bool fCreated;
	bool fStarted;
	bool fAttaching;
	bool fDeferredStart;
	int fFlatSlot;
	uint64_t fGeneration;
	uint64_t fNextToken;
	struct annibale_ext_hid_device_desc fDesc;
	struct annibale_hid_parsed fParsed;
	struct annibale_hid_decode_state fDecodeState;

	static IOReturn readStructBytes(IOExternalMethodArguments * args,
	    uint8_t * dst, size_t cap, size_t * outLen);
	static uint32_t readDictU32(OSDictionary * dict, const char * key, uint32_t fallback);
	static void readDictString(OSDictionary * dict, const char * key, char * dst, size_t cap);
	static uint8_t parseTransport(OSDictionary * dict);

	IOReturn handleCreate(IOExternalMethodArguments * args);
	IOReturn handleStart(void);
	IOReturn handleTerminate(void);
	IOReturn handleReport(IOExternalMethodArguments * args);
	IOReturn handlePostResult(IOExternalMethodArguments * args);

public:
	virtual bool initWithTask(task_t owningTask, void * securityToken, UInt32 type,
	    OSDictionary * properties) APPLE_KEXT_OVERRIDE;
	virtual bool start(IOService * provider) APPLE_KEXT_OVERRIDE;
	virtual IOService * getService(void) APPLE_KEXT_OVERRIDE;
	virtual IOReturn clientClose(void) APPLE_KEXT_OVERRIDE;
	virtual void free(void) APPLE_KEXT_OVERRIDE;
	virtual IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments * args,
	    IOExternalMethodDispatch * dispatch, OSObject * target, void * reference) APPLE_KEXT_OVERRIDE;
	virtual IOReturn registerNotificationPort(mach_port_t port, UInt32 type,
	    io_user_reference_t refCon) APPLE_KEXT_OVERRIDE;
	virtual IOReturn clientMemoryForType(UInt32 type, IOOptionBits * options,
	    IOMemoryDescriptor ** memory) APPLE_KEXT_OVERRIDE;
	virtual IOReturn setProperties(OSObject * properties) APPLE_KEXT_OVERRIDE;

	void deliverExtHidOutput(const struct annibale_ext_hid_output * cmd);
};

OSDefineMetaClassAndStructors(IOHIDResource, IOService);
OSDefineMetaClassAndStructors(IOHIDResourceDeviceUserClient, IOUserClient);

static IOLock * gHidResLock;
static IOHIDResourceDeviceUserClient * gHidResClients[ANNIBALE_EXT_HID_TOTAL_SLOTS];
static uint32_t gHidResLoggedSelectors;

/* ---- Slot table helpers (guarded by gHidResLock) ------------------------- */

static int
hidResAllocSlot(uint8_t kind, IOHIDResourceDeviceUserClient * client, uint8_t * outKindSlot)
{
	uint8_t limit = 0u;
	switch (kind) {
	case ANNIBALE_EXT_HID_KIND_KEYBOARD: limit = ANNIBALE_EXT_HID_MAX_KEYBOARDS; break;
	case ANNIBALE_EXT_HID_KIND_POINTER:  limit = ANNIBALE_EXT_HID_MAX_POINTERS;  break;
	case ANNIBALE_EXT_HID_KIND_GAMEPAD:  limit = ANNIBALE_EXT_HID_MAX_GAMEPADS;  break;
	case ANNIBALE_EXT_HID_KIND_STYLUS:   limit = ANNIBALE_EXT_HID_MAX_STYLUSES;  break;
	default: return -1;
	}
	if (gHidResLock == NULL) {
		return -1;
	}
	int chosen = -1;
	IOLockLock(gHidResLock);
	for (uint8_t s = 0u; s < limit; s++) {
		int idx = annibale_ext_hid_flat_index(kind, s);
		if (idx >= 0 && (uint32_t)idx < ANNIBALE_EXT_HID_TOTAL_SLOTS && gHidResClients[idx] == NULL) {
			gHidResClients[idx] = client;
			chosen = idx;
			if (outKindSlot != NULL) {
				*outKindSlot = s;
			}
			break;
		}
	}
	IOLockUnlock(gHidResLock);
	return chosen;
}

static void
hidResReleaseSlot(int flatSlot, IOHIDResourceDeviceUserClient * client)
{
	if (gHidResLock == NULL || flatSlot < 0 || (uint32_t)flatSlot >= ANNIBALE_EXT_HID_TOTAL_SLOTS) {
		return;
	}
	IOLockLock(gHidResLock);
	if (gHidResClients[flatSlot] == client) {
		gHidResClients[flatSlot] = NULL;
	}
	IOLockUnlock(gHidResLock);
}

static void
hidResOutputCallback(void * ctx __unused, const struct annibale_ext_hid_output * cmd)
{
	if (cmd == NULL || gHidResLock == NULL) {
		return;
	}
	int idx = annibale_ext_hid_flat_index((uint8_t)cmd->kind, (uint8_t)cmd->slot);
	if (idx < 0 || (uint32_t)idx >= ANNIBALE_EXT_HID_TOTAL_SLOTS) {
		return;
	}
	IOHIDResourceDeviceUserClient * client = NULL;
	IOLockLock(gHidResLock);
	client = gHidResClients[idx];
	if (client != NULL) {
		client->retain();
	}
	IOLockUnlock(gHidResLock);

	if (client != NULL) {
		client->deliverExtHidOutput(cmd);
		client->release();
	}
}

/* ---- Decoded event staging (keeps annibale_ext_hid_dev_* outside fLock) -- */

struct hidResReportBatch {
	uint8_t kind;
	uint8_t slot;
	uint32_t key_count;
	struct {
		uint16_t page;
		uint16_t usage;
		bool down;
	} keys[kIOHIDResourceMaxBatchKeys];
	bool has_pointer;
	uint32_t ptr_buttons;
	int32_t ptr_dx;
	int32_t ptr_dy;
	int32_t ptr_sx;
	int32_t ptr_sy;
	bool has_gamepad;
	uint32_t pad_buttons;
	int32_t pad_axes[ANNIBALE_EXT_HID_MAX_GAMEPAD_AXES];
	bool has_stylus;
	struct annibale_ext_hid_stylus_data stylus;
};

static void
hidResBatchKey(void * ctx, uint16_t page, uint16_t usage, bool down)
{
	struct hidResReportBatch * b = (struct hidResReportBatch *)ctx;
	if (b->key_count < kIOHIDResourceMaxBatchKeys) {
		b->keys[b->key_count].page = page;
		b->keys[b->key_count].usage = usage;
		b->keys[b->key_count].down = down;
		b->key_count++;
	}
}

static void
hidResBatchPointer(void * ctx, uint32_t buttons, int32_t dx_q16, int32_t dy_q16,
    int32_t scroll_x_q16, int32_t scroll_y_q16)
{
	struct hidResReportBatch * b = (struct hidResReportBatch *)ctx;
	b->has_pointer = true;
	b->ptr_buttons = buttons;
	b->ptr_dx = dx_q16;
	b->ptr_dy = dy_q16;
	b->ptr_sx = scroll_x_q16;
	b->ptr_sy = scroll_y_q16;
}

static void
hidResBatchGamepad(void * ctx, uint32_t buttons_mask,
    const int32_t axes_q16[ANNIBALE_EXT_HID_MAX_GAMEPAD_AXES])
{
	struct hidResReportBatch * b = (struct hidResReportBatch *)ctx;
	b->has_gamepad = true;
	b->pad_buttons = buttons_mask;
	memcpy(b->pad_axes, axes_q16, sizeof(b->pad_axes));
}

static void
hidResBatchStylus(void * ctx, const struct annibale_ext_hid_stylus_data * sample)
{
	struct hidResReportBatch * b = (struct hidResReportBatch *)ctx;
	b->has_stylus = true;
	b->stylus = *sample;
}

static const struct annibale_hid_emit_ops kHidResEmitOps = {
	.on_key = hidResBatchKey,
	.on_pointer = hidResBatchPointer,
	.on_gamepad = hidResBatchGamepad,
	.on_stylus = hidResBatchStylus,
};

/* ---- IOHIDResource IOService --------------------------------------------- */

bool
IOHIDResource::start(IOService * provider)
{
	if (!IOService::start(provider)) {
		return false;
	}
	setName("IOHIDResource");
	setProperty(kIOUserClientClassKey, "IOHIDResourceDeviceUserClient");
	registerService();
	return true;
}

/* ---- IOHIDResourceDeviceUserClient --------------------------------------- */

static bool
hidResTaskAuthorized(task_t owningTask)
{
	if (IOUserClient::clientHasPrivilege(owningTask, kIOClientPrivilegeAdministrator) == kIOReturnSuccess) {
		return true;
	}
	static const char * const kAllowedEnts[] = {
		"com.apple.hid.manager.user-access-device",
		"com.apple.developer.hid.virtual.device",
	};
	for (size_t i = 0; i < sizeof(kAllowedEnts) / sizeof(kAllowedEnts[0]); i++) {
		OSObject * ent = IOUserClient::copyClientEntitlement(owningTask, kAllowedEnts[i]);
		bool ok = (ent == kOSBooleanTrue);
		OSSafeReleaseNULL(ent);
		if (ok) {
			return true;
		}
	}
	return false;
}

bool
IOHIDResourceDeviceUserClient::initWithTask(task_t owningTask, void * securityToken,
    UInt32 type, OSDictionary * properties)
{
	if (type != 0u || !hidResTaskAuthorized(owningTask)) {
		return false;
	}
	if (!IOUserClient::initWithTask(owningTask, securityToken, type, properties)) {
		return false;
	}
	fLock = IOLockAlloc();
	if (fLock == NULL) {
		return false;
	}
	fQueue = IOSharedDataQueue::withCapacity(kIOHIDResourceQueueCapacity);
	if (fQueue == NULL) {
		IOLockFree(fLock);
		fLock = NULL;
		return false;
	}
	fQueueMemory = fQueue->getMemoryDescriptor();
	fCreated = false;
	fStarted = false;
	fAttaching = false;
	fDeferredStart = false;
	fFlatSlot = -1;
	fGeneration = 0u;
	fNextToken = 1u;
	memset(&fDesc, 0, sizeof(fDesc));
	memset(&fParsed, 0, sizeof(fParsed));
	memset(&fDecodeState, 0, sizeof(fDecodeState));
	return true;
}

bool
IOHIDResourceDeviceUserClient::start(IOService * provider)
{
	return IOUserClient::start(provider);
}

IOService *
IOHIDResourceDeviceUserClient::getService(void)
{
	/*
	 * 23G90 IOHIDUserDeviceCreateWithOptions (0x197f4b380) calls
	 * IOConnectGetService() immediately after selector 0 (Create) and
	 * returns NULL if getService() returns NULL. Returning this gives each
	 * user device its own IORegistryEntry ID and property table.
	 */
	return this;
}

IOReturn
IOHIDResourceDeviceUserClient::clientClose(void)
{
	(void)handleTerminate();
	if (!isInactive()) {
		terminate();
	}
	return kIOReturnSuccess;
}

void
IOHIDResourceDeviceUserClient::free(void)
{
	(void)handleTerminate();
	OSSafeReleaseNULL(fQueueMemory);
	OSSafeReleaseNULL(fQueue);
	if (fLock != NULL) {
		IOLockFree(fLock);
		fLock = NULL;
	}
	IOUserClient::free();
}

IOReturn
IOHIDResourceDeviceUserClient::registerNotificationPort(mach_port_t port, UInt32 type,
    io_user_reference_t refCon __unused)
{
	if (type != 0u || fLock == NULL) {
		return kIOReturnUnsupported;
	}
	IOLockLock(fLock);
	if (fQueue != NULL) {
		fQueue->setNotificationPort(port);
	}
	IOLockUnlock(fLock);
	return kIOReturnSuccess;
}

IOReturn
IOHIDResourceDeviceUserClient::clientMemoryForType(UInt32 type, IOOptionBits * options,
    IOMemoryDescriptor ** memory)
{
	if (type != 0u || memory == NULL || fLock == NULL) {
		return kIOReturnUnsupported;
	}
	IOReturn ret = kIOReturnNoMemory;
	IOLockLock(fLock);
	if (fQueueMemory != NULL) {
		fQueueMemory->retain();
		*memory = fQueueMemory;
		if (options != NULL) {
			*options = 0u;
		}
		ret = kIOReturnSuccess;
	}
	IOLockUnlock(fLock);
	return ret;
}

IOReturn
IOHIDResourceDeviceUserClient::setProperties(OSObject * properties)
{
	OSDictionary * dict = OSDynamicCast(OSDictionary, properties);
	if (dict == NULL || fLock == NULL) {
		return kIOReturnBadArgument;
	}
	struct annibale_ext_hid_device_desc updated = {};
	bool pushUpdate = false;
	bool hasBatt = false;
	uint8_t battPct = ANNIBALE_EXT_HID_BATTERY_UNKNOWN;

	IOLockLock(fLock);
	if (fCreated) {
		OSNumber * batt = OSDynamicCast(OSNumber, dict->getObject("BatteryPercent"));
		if (batt != NULL) {
			uint32_t pct = batt->unsigned32BitValue();
			uint8_t nextPct = (pct <= 100u) ? (uint8_t)pct : ANNIBALE_EXT_HID_BATTERY_UNKNOWN;
			hasBatt = true;
			battPct = nextPct;
			if (nextPct != fDesc.battery_pct) {
				fDesc.battery_pct = nextPct;
				if (fStarted) {
					updated = fDesc;
					pushUpdate = true;
				}
			}
		}
	}
	IOLockUnlock(fLock);

	if (hasBatt && battPct <= 100u) {
		setProperty("BatteryPercent", (unsigned long long)battPct, 32);
	}
	if (pushUpdate) {
		(void)annibale_ext_hid_dev_set_device(&updated);
	}
	return kIOReturnSuccess;
}

IOReturn
IOHIDResourceDeviceUserClient::readStructBytes(IOExternalMethodArguments * args,
    uint8_t * dst, size_t cap, size_t * outLen)
{
	*outLen = 0u;
	if (args->structureInputDescriptor != NULL) {
		IOMemoryDescriptor * desc = args->structureInputDescriptor;
		size_t len = (size_t)desc->getLength();
		if (len == 0u || len > cap) {
			return kIOReturnBadArgument;
		}
		IOReturn ret = desc->prepare();
		if (ret != kIOReturnSuccess) {
			return ret;
		}
		IOByteCount got = desc->readBytes(0, dst, len);
		desc->complete();
		if (got != len) {
			return kIOReturnIOError;
		}
		*outLen = len;
		return kIOReturnSuccess;
	}
	if (args->structureInput == NULL || args->structureInputSize == 0u ||
	    args->structureInputSize > cap) {
		return kIOReturnBadArgument;
	}
	memcpy(dst, args->structureInput, args->structureInputSize);
	*outLen = args->structureInputSize;
	return kIOReturnSuccess;
}

uint32_t
IOHIDResourceDeviceUserClient::readDictU32(OSDictionary * dict, const char * key, uint32_t fallback)
{
	OSNumber * n = OSDynamicCast(OSNumber, dict->getObject(key));
	return (n != NULL) ? n->unsigned32BitValue() : fallback;
}

void
IOHIDResourceDeviceUserClient::readDictString(OSDictionary * dict, const char * key,
    char * dst, size_t cap)
{
	if (cap == 0u) {
		return;
	}
	dst[0] = '\0';
	OSString * s = OSDynamicCast(OSString, dict->getObject(key));
	if (s != NULL && s->getCStringNoCopy() != NULL) {
		strlcpy(dst, s->getCStringNoCopy(), cap);
	}
}

uint8_t
IOHIDResourceDeviceUserClient::parseTransport(OSDictionary * dict)
{
	OSString * s = OSDynamicCast(OSString, dict->getObject("Transport"));
	if (s == NULL || s->getCStringNoCopy() == NULL) {
		return ANNIBALE_EXT_HID_TRANSPORT_BLUETOOTH;
	}
	const char * t = s->getCStringNoCopy();
	if (strncmp(t, "USB", 3) == 0 || strncmp(t, "usb", 3) == 0) {
		return ANNIBALE_EXT_HID_TRANSPORT_USB;
	}
	if (strncmp(t, "Virtual", 7) == 0 || strncmp(t, "virtual", 7) == 0) {
		return ANNIBALE_EXT_HID_TRANSPORT_VIRTUAL;
	}
	return ANNIBALE_EXT_HID_TRANSPORT_BLUETOOTH;
}

IOReturn
IOHIDResourceDeviceUserClient::handleCreate(IOExternalMethodArguments * args)
{
	if (fLock == NULL) {
		return kIOReturnNotReady;
	}
	uint32_t options = (args->scalarInputCount >= 1u && args->scalarInput != NULL)
	    ? (uint32_t)args->scalarInput[0] : 0u;

	uint8_t * raw = (uint8_t *)IOMallocData(kIOHIDResourceMaxPropBytes + 1u);
	if (raw == NULL) {
		return kIOReturnNoMemory;
	}
	size_t rawLen = 0u;
	IOReturn ret = readStructBytes(args, raw, kIOHIDResourceMaxPropBytes, &rawLen);
	if (ret != kIOReturnSuccess) {
		IOFreeData(raw, kIOHIDResourceMaxPropBytes + 1u);
		return ret;
	}
	raw[rawLen] = '\0';

	OSObject * obj = NULL;
	if (rawLen >= 4u && raw[0] == 0xd3u && raw[1] == 0x00u && raw[2] == 0x00u && raw[3] == 0x00u) {
		obj = OSUnserializeBinary((const char *)raw, rawLen, NULL);
	}
	if (obj == NULL) {
		obj = OSUnserializeXML((const char *)raw, rawLen + 1u, NULL);
	}
	if (obj == NULL) {
		obj = OSUnserializeBinary((const char *)raw, rawLen, NULL);
	}
	IOFreeData(raw, kIOHIDResourceMaxPropBytes + 1u);

	OSDictionary * dict = OSDynamicCast(OSDictionary, obj);
	if (dict == NULL) {
		OSSafeReleaseNULL(obj);
		return kIOReturnBadArgument;
	}

	OSData * descData = OSDynamicCast(OSData, dict->getObject("ReportDescriptor"));
	if (descData == NULL || descData->getLength() == 0u ||
	    descData->getLength() > ANNIBALE_HID_MAX_DESC_BYTES) {
		dict->release();
		return kIOReturnBadArgument;
	}

	uint16_t hintPage  = (uint16_t)readDictU32(dict, "PrimaryUsagePage", 0u);
	uint16_t hintUsage = (uint16_t)readDictU32(dict, "PrimaryUsage", 0u);

	struct annibale_hid_parsed * parsed =
	    (struct annibale_hid_parsed *)IOMallocData(sizeof(*parsed));
	if (parsed == NULL) {
		dict->release();
		return kIOReturnNoMemory;
	}
	if (!annibale_hid_parse_descriptor((const uint8_t *)descData->getBytesNoCopy(),
	    (size_t)descData->getLength(), hintPage, hintUsage, parsed)) {
		IOFreeData(parsed, sizeof(*parsed));
		dict->release();
		return kIOReturnUnsupported;
	}

	uint16_t vid = (uint16_t)readDictU32(dict, "VendorID", 0u);
	uint16_t pid = (uint16_t)readDictU32(dict, "ProductID", 0u);
	uint8_t transport = parseTransport(dict);
	uint32_t batt = readDictU32(dict, "BatteryPercent", ANNIBALE_EXT_HID_BATTERY_UNKNOWN);

	struct annibale_ext_hid_device_desc desc = {};
	desc.abi_version = ANNIBALE_EXT_HID_ABI_VERSION;
	desc.caps = parsed->caps;
	desc.vendor_id = vid;
	desc.product_id = pid;
	desc.kind = parsed->kind;
	desc.transport = transport;
	desc.present = 1u;
	desc.button_count = parsed->button_count;
	desc.scroll_axes = parsed->scroll_axes;
	if (parsed->kind == ANNIBALE_EXT_HID_KIND_GAMEPAD) {
		desc.gamepad_profile = annibale_ext_hid_classify_gamepad(vid, pid);
	}
	desc.battery_pct = (batt <= 100u) ? (uint8_t)batt : ANNIBALE_EXT_HID_BATTERY_UNKNOWN;
	readDictString(dict, "Product", desc.product_name, sizeof(desc.product_name));
	if (desc.product_name[0] == '\0') {
		strlcpy(desc.product_name, "External HID Device", sizeof(desc.product_name));
	}
	readDictString(dict, "PhysicalDeviceUniqueID", desc.unique_id, sizeof(desc.unique_id));
	if (desc.unique_id[0] == '\0') {
		readDictString(dict, "SerialNumber", desc.unique_id, sizeof(desc.unique_id));
	}
	static const char * const kMirrorKeys[] = {
		"VendorID", "ProductID", "Transport", "Product",
		"PhysicalDeviceUniqueID", "SerialNumber",
		"PrimaryUsagePage", "PrimaryUsage", "BatteryPercent", "ReportDescriptor",
	};
	for (size_t i = 0; i < sizeof(kMirrorKeys) / sizeof(kMirrorKeys[0]); i++) {
		OSObject * val = dict->getObject(kMirrorKeys[i]);
		if (val != NULL) {
			setProperty(kMirrorKeys[i], val);
		}
	}
	dict->release();

	IOLockLock(fLock);
	if (fCreated || fAttaching) {
		IOLockUnlock(fLock);
		IOFreeData(parsed, sizeof(*parsed));
		return kIOReturnExclusiveAccess;
	}
	IOLockUnlock(fLock);

	uint8_t kindSlot = 0u;
	int flatSlot = hidResAllocSlot(parsed->kind, this, &kindSlot);
	if (flatSlot < 0) {
		IOFreeData(parsed, sizeof(*parsed));
		return kIOReturnNoResources;
	}
	desc.slot = kindSlot;
	if (desc.unique_id[0] == '\0') {
		snprintf(desc.unique_id, sizeof(desc.unique_id), "iohidres-%u-%u",
		    (unsigned)desc.kind, (unsigned)kindSlot);
	}
	if (!annibale_ext_hid_desc_valid(&desc)) {
		IOFreeData(parsed, sizeof(*parsed));
		hidResReleaseSlot(flatSlot, this);
		return kIOReturnBadArgument;
	}

	bool deferred = (options & ANNIBALE_IOHID_RESOURCE_OPT_START_SCHEDULED) != 0u;
	IOLockLock(fLock);
	if (fCreated || fAttaching) {
		IOLockUnlock(fLock);
		IOFreeData(parsed, sizeof(*parsed));
		hidResReleaseSlot(flatSlot, this);
		return kIOReturnExclusiveAccess;
	}
	fCreated = true;
	fDeferredStart = deferred;
	fStarted = false;
	fAttaching = !deferred;
	fFlatSlot = flatSlot;
	fDesc = desc;
	fParsed = *parsed;
	memset(&fDecodeState, 0, sizeof(fDecodeState));
	IOLockUnlock(fLock);
	IOFreeData(parsed, sizeof(*parsed));

	if (!deferred) {
		uint64_t gen = annibale_ext_hid_dev_set_device(&desc);
		bool aborted = false;
		bool failed = false;
		IOLockLock(fLock);
		fAttaching = false;
		if (!fCreated || fFlatSlot != flatSlot) {
			aborted = true;
		} else if (gen == 0u) {
			fCreated = false;
			fStarted = false;
			fDeferredStart = false;
			fFlatSlot = -1;
			fGeneration = 0u;
			memset(&fDecodeState, 0, sizeof(fDecodeState));
			failed = true;
		} else {
			fStarted = true;
			fGeneration = gen;
		}
		IOLockUnlock(fLock);

		if (aborted) {
			if (gen != 0u) {
				desc.present = 0u;
				(void)annibale_ext_hid_dev_set_device(&desc);
			}
			hidResReleaseSlot(flatSlot, this);
			return kIOReturnAborted;
		}
		if (failed) {
			hidResReleaseSlot(flatSlot, this);
			return kIOReturnInternalError;
		}
	}

	IOLog("MiniIOHIDResource: created kind=%u slot=%u transport=%u vid=0x%04x pid=0x%04x deferred=%u\n",
	    (unsigned)desc.kind, (unsigned)desc.slot, (unsigned)desc.transport,
	    (unsigned)desc.vendor_id, (unsigned)desc.product_id, deferred ? 1u : 0u);
	return kIOReturnSuccess;
}

IOReturn
IOHIDResourceDeviceUserClient::handleStart(void)
{
	if (fLock == NULL) {
		return kIOReturnNotReady;
	}
	struct annibale_ext_hid_device_desc desc = {};
	int flatSlot = -1;
	bool needAttach = false;

	IOLockLock(fLock);
	if (!fCreated) {
		IOLockUnlock(fLock);
		return kIOReturnNotReady;
	}
	if (!fStarted && !fAttaching) {
		desc = fDesc;
		flatSlot = fFlatSlot;
		fAttaching = true;
		needAttach = true;
	}
	IOLockUnlock(fLock);

	if (needAttach) {
		uint64_t gen = annibale_ext_hid_dev_set_device(&desc);
		bool aborted = false;
		IOLockLock(fLock);
		fAttaching = false;
		if (!fCreated || fFlatSlot != flatSlot) {
			aborted = true;
		} else if (gen != 0u) {
			fStarted = true;
			fGeneration = gen;
		}
		IOLockUnlock(fLock);

		if (aborted) {
			if (gen != 0u) {
				desc.present = 0u;
				(void)annibale_ext_hid_dev_set_device(&desc);
			}
			hidResReleaseSlot(flatSlot, this);
			return kIOReturnAborted;
		}
		if (gen == 0u) {
			return kIOReturnInternalError;
		}
	}
	return kIOReturnSuccess;
}

IOReturn
IOHIDResourceDeviceUserClient::handleTerminate(void)
{
	if (fLock == NULL) {
		return kIOReturnSuccess;
	}
	struct annibale_ext_hid_device_desc detachDesc = {};
	int flatSlot = -1;
	bool wasStarted = false;
	bool wasAttaching = false;

	IOLockLock(fLock);
	if (fCreated) {
		flatSlot = fFlatSlot;
		wasStarted = fStarted;
		wasAttaching = fAttaching;
		detachDesc = fDesc;
		detachDesc.present = 0u;
		fCreated = false;
		fStarted = false;
		fDeferredStart = false;
		fFlatSlot = -1;
		fGeneration = 0u;
		memset(&fDecodeState, 0, sizeof(fDecodeState));
	}
	IOLockUnlock(fLock);

	if (wasStarted) {
		(void)annibale_ext_hid_dev_set_device(&detachDesc);
	}
	if (flatSlot >= 0 && !wasAttaching) {
		hidResReleaseSlot(flatSlot, this);
	}
	return kIOReturnSuccess;
}

IOReturn
IOHIDResourceDeviceUserClient::handleReport(IOExternalMethodArguments * args)
{
	if (fLock == NULL) {
		return kIOReturnNotReady;
	}
	uint8_t report[ANNIBALE_HID_MAX_REPORT_BYTES];
	size_t reportLen = 0u;
	IOReturn ret = readStructBytes(args, report, sizeof(report), &reportLen);
	if (ret != kIOReturnSuccess) {
		return ret;
	}

	struct hidResReportBatch batch = {};
	bool parsedOk = false;

	IOLockLock(fLock);
	if (!fCreated || !fStarted) {
		IOLockUnlock(fLock);
		return kIOReturnNotReady;
	}
	batch.kind = fDesc.kind;
	batch.slot = fDesc.slot;
	parsedOk = annibale_hid_parse_report(&fParsed, &fDecodeState, fDesc.gamepad_profile,
	    report, reportLen, &kHidResEmitOps, &batch);
	IOLockUnlock(fLock);

	if (!parsedOk) {
		return kIOReturnSuccess;
	}

	/* Submit all decoded events strictly outside fLock. */
	for (uint32_t i = 0u; i < batch.key_count; i++) {
		(void)annibale_ext_hid_dev_submit_key(batch.slot,
		    batch.keys[i].page, batch.keys[i].usage, batch.keys[i].down);
	}
	if (batch.has_pointer) {
		(void)annibale_ext_hid_dev_submit_pointer(batch.slot,
		    batch.ptr_buttons, batch.ptr_dx, batch.ptr_dy, batch.ptr_sx, batch.ptr_sy);
	}
	if (batch.has_gamepad) {
		(void)annibale_ext_hid_dev_submit_gamepad(batch.slot,
		    batch.pad_buttons, batch.pad_axes);
	}
	if (batch.has_stylus) {
		(void)annibale_ext_hid_dev_submit_stylus(batch.slot, &batch.stylus);
	}

	if (args->asyncReferenceCount > 0u) {
		(void)sendAsyncResult64(args->asyncReference, kIOReturnSuccess, NULL, 0u);
	}
	return kIOReturnSuccess;
}

IOReturn
IOHIDResourceDeviceUserClient::handlePostResult(IOExternalMethodArguments * args)
{
	if (args->scalarInputCount < 2u || args->scalarInput == NULL) {
		return kIOReturnBadArgument;
	}
	return kIOReturnSuccess;
}

void
IOHIDResourceDeviceUserClient::deliverExtHidOutput(const struct annibale_ext_hid_output * cmd)
{
	if (cmd == NULL || fLock == NULL) {
		return;
	}
	IOLockLock(fLock);
	if (!fCreated || !fStarted || fQueue == NULL ||
	    (cmd->generation != 0u && cmd->generation != fGeneration)) {
		IOLockUnlock(fLock);
		return;
	}
	if (cmd->op == ANNIBALE_EXT_HID_OUT_KBD_LED) {
		uint8_t reportId = 0u;
		uint8_t payload[8] = {};
		size_t nbytes = annibale_hid_encode_kbd_led_report(&fParsed, cmd->value, &reportId, payload);
		if (nbytes > 0u) {
			uint8_t packet[sizeof(struct annibale_iohid_resource_queue_hdr) + 8u];
			struct annibale_iohid_resource_queue_hdr hdr = {};
			hdr.direction = ANNIBALE_IOHID_RESOURCE_DIR_OUT;
			hdr.type = ANNIBALE_IOHID_REPORT_TYPE_OUTPUT;
			hdr.report_id_flags = ((uint32_t)reportId) << 8u;
			hdr.length = (uint32_t)nbytes;
			hdr.token = fNextToken++;
			memcpy(packet, &hdr, sizeof(hdr));
			memcpy(packet + sizeof(hdr), payload, nbytes);
			(void)(fQueue->enqueue)(packet, (UInt32)(sizeof(hdr) + nbytes));
		}
	}
	IOLockUnlock(fLock);
}

IOReturn
IOHIDResourceDeviceUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments * args,
    IOExternalMethodDispatch * dispatch __unused, OSObject * target __unused, void * reference __unused)
{
	if (args == NULL) {
		return kIOReturnBadArgument;
	}
	switch (selector) {
	case ANNIBALE_IOHID_RESOURCE_SEL_CREATE:
		return handleCreate(args);
	case ANNIBALE_IOHID_RESOURCE_SEL_TERMINATE:
		return handleTerminate();
	case ANNIBALE_IOHID_RESOURCE_SEL_HANDLE_REPORT:
		return handleReport(args);
	case ANNIBALE_IOHID_RESOURCE_SEL_POST_RESULT:
		return handlePostResult(args);
	case ANNIBALE_IOHID_RESOURCE_SEL_START:
		return handleStart();
	case ANNIBALE_IOHID_RESOURCE_SEL_RELEASE_OOB:
		return kIOReturnSuccess;
	default:
		if (selector < 32u && (gHidResLoggedSelectors & (1u << selector)) == 0u) {
			char procname[32] = "?";
			gHidResLoggedSelectors |= (1u << selector);
			proc_selfname(procname, sizeof(procname));
			IOLog("MiniIOHIDResource: %s[%d] selector %u unsupported\n",
			    procname, proc_selfpid(), selector);
		}
		return kIOReturnUnsupported;
	}
}

void
MiniIOHIDResourceStart(IOService * provider)
{
	if (gHidResLock == NULL) {
		gHidResLock = IOLockAlloc();
	}
	if (gHidResLock == NULL) {
		IOLog("MiniIOHIDResource: cannot allocate lock\n");
		return;
	}
	annibale_ext_hid_dev_register_output_cb(ANNIBALE_EXT_HID_TRANSPORT_BLUETOOTH,
	    hidResOutputCallback, NULL);
	annibale_ext_hid_dev_register_output_cb(ANNIBALE_EXT_HID_TRANSPORT_VIRTUAL,
	    hidResOutputCallback, NULL);

	IOHIDResource * svc = OSTypeAlloc(IOHIDResource);
	if (svc == NULL || !svc->init() || !svc->attach(provider)) {
		OSSafeReleaseNULL(svc);
		IOLog("MiniIOHIDResource: cannot create IOHIDResource\n");
		return;
	}
	if (!svc->start(provider)) {
		svc->detach(provider);
		svc->release();
		IOLog("MiniIOHIDResource: cannot start IOHIDResource\n");
		return;
	}
	svc->release();
	IOLog("MiniIOHIDResource: IOHIDResource registered (/dev/annibale-ext-hid bridge)\n");
}
