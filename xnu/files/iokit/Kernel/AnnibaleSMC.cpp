/* A minimal "AppleSMC" service for a platform with no System Management Controller.
 *
 * iOS daemons take the AppleSMC service for granted: batteryintelligenced reads its
 * key table through the user client and crashes building a dictionary when the
 * lookup misses (IOServiceGetMatchingService(IOServiceMatching("AppleSMC")) returns
 * 0, its smcKeys property stays nil, and @{@"smcData": nil} is an
 * NSInvalidArgumentException -- 37 useraborts in one boot of
 * kernel-12377-say16-ubo15). IOServiceMatching is a class match, so the service
 * class below is named AppleSMC. Its user client presents an empty enumeration
 * table ('#KEY' reports 0 keys, kSMCGetKeyFromIndex returns kSMCKeyIndexRangeError
 * 0xB8 so libSMC's SMCGetKeyFromIndex returns -4 and terminates key enumeration
 * for PowerlogLiteOperators), while directly answering the 'CHLS' (0x43484C53)
 * charge-SOC-limit key used by 23G90 powerd (0x100017ca4 probe, 0x100033bc4 write).
 *
 * Selector 2 (kSMCHandleYPCEvent) accepts both AppleSMC struct sizes:
 *   - 0x50 bytes (SMCKeyData_t, bytes[32], used by powerd 0x1000627c4)
 *   - 0xA8 bytes (SMCParamStruct, bytes[120], used by libSMC.dylib / powerd 0x100062a5c)
 * Header offsets 0x00..0x2F are identical in both layouts:
 *   0x00: uint32_t key (four-char code, e.g. '#KEY' = 0x234B4559, 'CHLS' = 0x43484C53)
 *   0x1C: uint32_t keyInfo.dataSize
 *   0x20: uint32_t keyInfo.dataType (e.g. 'ui32' = 0x75693332, 'hex_' = 0x6865785F)
 *   0x24: uint8_t  keyInfo.dataAttributes (0x80 read, 0x40 write)
 *   0x28: uint8_t  result (0x00 ok, 0x82 bad cmd, 0x84 not found, 0x85 not writable,
 *                          0x86 bad param, 0x87 size mismatch, 0xB8 index range err)
 *   0x2A: uint8_t  data8 (5 = kSMCReadKey, 6 = kSMCWriteKey, 8 = kSMCGetKeyFromIndex,
 *                         9 = kSMCGetKeyInfo)
 *   0x30: uint8_t  bytes[32 or 120]
 * Method selectors follow AppleSMCFamily's user client: 0 open, 1 close, 2 struct call.
 */

#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOPlatformExpert.h>
#include <libkern/OSByteOrder.h>

#include "../../bsd/dev/annibale/annibale_smc.h"

#define ANN_SMC_STRUCT_SIZE_50  0x50u
#define ANN_SMC_STRUCT_SIZE     0xA8u
#define ANN_SMC_KEY_OFF         0x00u
#define ANN_SMC_DATASIZE_OFF    0x1Cu
#define ANN_SMC_DATATYPE_OFF    0x20u
#define ANN_SMC_DATAATTR_OFF    0x24u
#define ANN_SMC_STATUS_OFF      0x28u
#define ANN_SMC_CMD_OFF         0x2Au
#define ANN_SMC_BYTES_OFF       0x30u

#define ANN_SMC_CMD_READ_KEY    5u
#define ANN_SMC_CMD_WRITE_KEY   6u
#define ANN_SMC_CMD_KEY_INDEX   8u
#define ANN_SMC_CMD_KEY_INFO    9u

#define ANN_SMC_OK              0x00u
#define ANN_SMC_BAD_CMD         0x82u
#define ANN_SMC_KEY_NOTFOUND    0x84u
#define ANN_SMC_NOT_WRITABLE    0x85u
#define ANN_SMC_BAD_PARAM       0x86u
#define ANN_SMC_KEY_SIZE_ERR    0x87u
#define ANN_SMC_INDEX_RANGE_ERR 0xB8u

#define ANN_SMC_KEY_COUNT       0x234B4559u /* '#KEY' */
#define ANN_SMC_KEY_CHLS        0x43484C53u /* 'CHLS' */
#define ANN_SMC_TYPE_UI32       0x75693332u /* 'ui32' */
#define ANN_SMC_TYPE_HEX        0x6865785Fu /* 'hex_' */
#define ANN_SMC_ATTR_READ       0x80u
#define ANN_SMC_ATTR_WRITE      0x40u
#define ANN_SMC_ATTR_RW         (ANN_SMC_ATTR_READ | ANN_SMC_ATTR_WRITE)
#define ANN_SMC_CHLS_SIZE       2u

/*
 * Packed 64-bit state for lock-free 'CHLS' reads:
 *   bits  0..7 : soc (0 = disabled, 1..100 = target SOC %)
 *   bits  8..15: flags (bit 0 = drain, bit 1 = noChargeToFull)
 *   bits 16..23: written (0 before first write, 1 afterward)
 *   bits 24..55: monotonic write generation (32-bit, wraps 0xffffffff -> 1)
 */
static uint64_t gSmcChlsPacked = 0;
static IOLock * gSmcChlsLock = NULL;
static annibale_smc_chls_cb_t gSmcChlsCallback = NULL;

static inline uint64_t
smc_chls_pack(uint8_t soc, uint8_t flags, uint8_t written, uint32_t gen)
{
	return ((uint64_t)gen << 24) | ((uint64_t)written << 16) |
	       ((uint64_t)flags << 8) | (uint64_t)soc;
}

static inline void
smc_chls_unpack(uint64_t packed, struct annibale_smc_charge_limit * out)
{
	out->soc = (uint8_t)(packed & 0xFFu);
	out->flags = (uint8_t)((packed >> 8) & 0xFFu);
	out->written = (uint8_t)((packed >> 16) & 0xFFu);
	out->reserved = 0;
	out->gen = (uint32_t)((packed >> 24) & 0xFFFFFFFFu);
}

static uint8_t
smc_chls_write(uint8_t soc, uint8_t flags, bool can_write, uint32_t * out_gen,
    annibale_smc_chls_cb_t * out_cb)
{
	if (!can_write) {
		return ANN_SMC_NOT_WRITABLE;
	}
	if (soc > 100u || (flags & ~ANNIBALE_SMC_CHLS_FLAG_VALID_MASK) != 0u) {
		return ANN_SMC_BAD_PARAM;
	}
	if (soc == 0u && flags != 0u) {
		return ANN_SMC_BAD_PARAM;
	}

	if (gSmcChlsLock != NULL) {
		IOLockLock(gSmcChlsLock);
	}
	uint64_t prev = __atomic_load_n(&gSmcChlsPacked, __ATOMIC_RELAXED);
	uint32_t gen = (uint32_t)((prev >> 24) & 0xFFFFFFFFu) + 1u;
	if (gen == 0u) {
		gen = 1u;
	}
	uint64_t next = smc_chls_pack(soc, flags, 1u, gen);
	__atomic_store_n(&gSmcChlsPacked, next, __ATOMIC_RELEASE);
	annibale_smc_chls_cb_t cb = __atomic_load_n(&gSmcChlsCallback, __ATOMIC_ACQUIRE);
	if (gSmcChlsLock != NULL) {
		IOLockUnlock(gSmcChlsLock);
	}

	if (out_gen != NULL) {
		*out_gen = gen;
	}
	if (out_cb != NULL) {
		*out_cb = cb;
	}
	return ANN_SMC_OK;
}

extern "C" void
annibale_smc_get_charge_limit(struct annibale_smc_charge_limit * out)
{
	if (out == NULL) {
		return;
	}
	uint64_t packed = __atomic_load_n(&gSmcChlsPacked, __ATOMIC_ACQUIRE);
	smc_chls_unpack(packed, out);
}

extern "C" void
annibale_smc_set_chls_callback(annibale_smc_chls_cb_t cb)
{
	__atomic_store_n(&gSmcChlsCallback, cb, __ATOMIC_RELEASE);
}

class AppleSMCUserClient : public IOUserClient
{
	OSDeclareDefaultStructors(AppleSMCUserClient);
private:
	bool fAdmin;
public:
	virtual bool initWithTask(task_t owningTask, void * securityID, UInt32 type,
	    OSDictionary * properties) APPLE_KEXT_OVERRIDE;
	virtual IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments * args,
	    IOExternalMethodDispatch * dispatch, OSObject * target, void * reference) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(AppleSMCUserClient, IOUserClient);

bool
AppleSMCUserClient::initWithTask(task_t owningTask, void * securityID, UInt32 type,
    OSDictionary * properties)
{
	if (!IOUserClient::initWithTask(owningTask, securityID, type, properties)) {
		return false;
	}
	fAdmin = (securityID != NULL &&
	    IOUserClient::clientHasPrivilege(securityID,
	    kIOClientPrivilegeAdministrator) == kIOReturnSuccess);
	return true;
}

IOReturn
AppleSMCUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments * args,
    IOExternalMethodDispatch * dispatch, OSObject * target, void * reference)
{
	(void)dispatch; (void)target; (void)reference;
	switch (selector) {
	case 0: /* kSMCUserClientOpen */
	case 1: /* kSMCUserClientClose */
		return kIOReturnSuccess;
	case 2: { /* kSMCHandleYPCEvent: 0x50-byte SMCKeyData_t or 0xA8-byte SMCParamStruct */
		if (args->structureInput == NULL || args->structureOutput == NULL) {
			return kIOReturnBadArgument;
		}
		uint32_t structSize = args->structureInputSize;
		if ((structSize != ANN_SMC_STRUCT_SIZE_50 && structSize != ANN_SMC_STRUCT_SIZE) ||
		    args->structureOutputSize < structSize) {
			return kIOReturnBadArgument;
		}
		const uint8_t * in = (const uint8_t *)args->structureInput;
		uint8_t * out = (uint8_t *)args->structureOutput;
		uint32_t key = 0;
		uint32_t reqSize = 0;
		memcpy(&key, in + ANN_SMC_KEY_OFF, sizeof(key));
		memcpy(&reqSize, in + ANN_SMC_DATASIZE_OFF, sizeof(reqSize));
		uint8_t cmd = in[ANN_SMC_CMD_OFF];

		memcpy(out, in, structSize);
		if (cmd == ANN_SMC_CMD_KEY_INDEX) {
			out[ANN_SMC_STATUS_OFF] = ANN_SMC_INDEX_RANGE_ERR;
		} else if (key == ANN_SMC_KEY_COUNT) {
			if (cmd == ANN_SMC_CMD_KEY_INFO) {
				uint32_t sz = 4u;
				uint32_t ty = ANN_SMC_TYPE_UI32;
				memcpy(out + ANN_SMC_DATASIZE_OFF, &sz, sizeof(sz));
				memcpy(out + ANN_SMC_DATATYPE_OFF, &ty, sizeof(ty));
				out[ANN_SMC_DATAATTR_OFF] = ANN_SMC_ATTR_READ;
				out[ANN_SMC_STATUS_OFF] = ANN_SMC_OK;
			} else if (cmd == ANN_SMC_CMD_READ_KEY) {
				if (reqSize != 0u && reqSize != 4u) {
					out[ANN_SMC_STATUS_OFF] = ANN_SMC_KEY_SIZE_ERR;
				} else {
					uint32_t sz = 4u;
					memcpy(out + ANN_SMC_DATASIZE_OFF, &sz, sizeof(sz));
					memset(out + ANN_SMC_BYTES_OFF, 0, structSize - ANN_SMC_BYTES_OFF);
					out[ANN_SMC_STATUS_OFF] = ANN_SMC_OK;
				}
			} else if (cmd == ANN_SMC_CMD_WRITE_KEY) {
				out[ANN_SMC_STATUS_OFF] = ANN_SMC_NOT_WRITABLE;
			} else {
				out[ANN_SMC_STATUS_OFF] = ANN_SMC_BAD_CMD;
			}
		} else if (key == ANN_SMC_KEY_CHLS) {
			if (cmd == ANN_SMC_CMD_KEY_INFO) {
				uint32_t sz = ANN_SMC_CHLS_SIZE;
				uint32_t ty = ANN_SMC_TYPE_HEX;
				memcpy(out + ANN_SMC_DATASIZE_OFF, &sz, sizeof(sz));
				memcpy(out + ANN_SMC_DATATYPE_OFF, &ty, sizeof(ty));
				out[ANN_SMC_DATAATTR_OFF] = ANN_SMC_ATTR_RW;
				out[ANN_SMC_STATUS_OFF] = ANN_SMC_OK;
			} else if (cmd == ANN_SMC_CMD_READ_KEY) {
				if (reqSize != 0u && reqSize != ANN_SMC_CHLS_SIZE) {
					out[ANN_SMC_STATUS_OFF] = ANN_SMC_KEY_SIZE_ERR;
				} else {
					struct annibale_smc_charge_limit lim;
					uint32_t sz = ANN_SMC_CHLS_SIZE;
					annibale_smc_get_charge_limit(&lim);
					memcpy(out + ANN_SMC_DATASIZE_OFF, &sz, sizeof(sz));
					memset(out + ANN_SMC_BYTES_OFF, 0, structSize - ANN_SMC_BYTES_OFF);
					out[ANN_SMC_BYTES_OFF] = lim.soc;
					out[ANN_SMC_BYTES_OFF + 1u] = lim.flags;
					out[ANN_SMC_STATUS_OFF] = ANN_SMC_OK;
				}
			} else if (cmd == ANN_SMC_CMD_WRITE_KEY) {
				if (reqSize != ANN_SMC_CHLS_SIZE) {
					out[ANN_SMC_STATUS_OFF] = ANN_SMC_KEY_SIZE_ERR;
				} else {
					uint8_t soc = in[ANN_SMC_BYTES_OFF];
					uint8_t flags = in[ANN_SMC_BYTES_OFF + 1u];
					uint32_t gen = 0;
					annibale_smc_chls_cb_t cb = NULL;
					uint8_t st = smc_chls_write(soc, flags, fAdmin, &gen, &cb);
					out[ANN_SMC_STATUS_OFF] = st;
					if (st == ANN_SMC_OK) {
						IOLog("AppleSMC: CHLS write soc=%u flags=0x%02x gen=%u\n",
						    (unsigned)soc, (unsigned)flags, (unsigned)gen);
						if (cb != NULL) {
							cb(soc, flags, gen);
						}
					}
				}
			} else {
				out[ANN_SMC_STATUS_OFF] = ANN_SMC_BAD_CMD;
			}
		} else if (cmd == ANN_SMC_CMD_KEY_INFO || cmd == ANN_SMC_CMD_READ_KEY ||
		    cmd == ANN_SMC_CMD_WRITE_KEY) {
			out[ANN_SMC_STATUS_OFF] = ANN_SMC_KEY_NOTFOUND;
		} else {
			out[ANN_SMC_STATUS_OFF] = ANN_SMC_BAD_CMD;
		}
		args->structureOutputSize = structSize;
		return kIOReturnSuccess;
	}
	default:
		return kIOReturnUnsupported;
	}
}

class AppleSMC : public IOService
{
	OSDeclareDefaultStructors(AppleSMC);
public:
	virtual bool start(IOService * provider) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(AppleSMC, IOService);

bool
AppleSMC::start(IOService * provider)
{
	if (!IOService::start(provider)) {
		return false;
	}
	if (!setProperty(kIOUserClientClassKey, "AppleSMCUserClient")) {
		return false;
	}
	setName("AppleSMC");
	registerService(kIOServiceSynchronous);
	return true;
}

bool
AnnibaleSMCStart(void)
{
	if (gSmcChlsLock == NULL) {
		gSmcChlsLock = IOLockAlloc();
		if (gSmcChlsLock == NULL) {
			return false;
		}
	}
	IOPlatformExpert * provider = IOService::getPlatform();
	if (provider == NULL) {
		return false;
	}
	AppleSMC * smc = new AppleSMC;
	if (smc == NULL || !smc->init() || !smc->attach(provider) || !smc->start(provider)) {
		if (smc != NULL) {
			smc->release();
		}
		return false;
	}
	return true;
}
