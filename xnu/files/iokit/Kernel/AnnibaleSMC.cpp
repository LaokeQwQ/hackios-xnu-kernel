/* A minimal "AppleSMC" service for a platform without an SMC.
 *
 * IOServiceMatching("AppleSMC") matches the class name. Expose an empty
 * key table to iOS clients: named keys are absent, but even index zero is
 * out of range. Enumerators waiting for the latter result can otherwise
 * keep requesting indices indefinitely (cf. VirtualSMC 03ff310).
 *
 * Selector 2 uses the 0xA8-byte SMCParamStruct. Its data8 command follows
 * the result and status bytes; it is distinct from the IOKit selector.
 */

#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOPlatformExpert.h>
#include <libkern/OSByteOrder.h>

#define ANN_SMC_STRUCT_SIZE   0xA8
#define ANN_SMC_RESULT_OFF    0x28
#define ANN_SMC_COMMAND_OFF   0x2A
#define ANN_SMC_GET_BY_INDEX  8
#define ANN_SMC_KEY_NOTFOUND  0x84
#define ANN_SMC_INDEX_RANGE   0xB8

class AppleSMCUserClient : public IOUserClient
{
	OSDeclareDefaultStructors(AppleSMCUserClient);
public:
	virtual IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments * args,
	    IOExternalMethodDispatch * dispatch, OSObject * target, void * reference) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(AppleSMCUserClient, IOUserClient);

IOReturn
AppleSMCUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments * args,
    IOExternalMethodDispatch * dispatch, OSObject * target, void * reference)
{
	(void)dispatch; (void)target; (void)reference;
	switch (selector) {
	case 0: /* kSMCUserClientOpen */
	case 1: /* kSMCUserClientClose */
		return kIOReturnSuccess;
	case 2: { /* kSMCHandleYPCEvent */
		if (args->structureInput == NULL || args->structureOutput == NULL ||
		    args->structureInputSize != ANN_SMC_STRUCT_SIZE ||
		    args->structureOutputSize < ANN_SMC_STRUCT_SIZE) {
			return kIOReturnBadArgument;
		}
		uint8_t *reply = static_cast<uint8_t *>(args->structureOutput);
		memcpy(reply, args->structureInput, ANN_SMC_STRUCT_SIZE);
		reply[ANN_SMC_RESULT_OFF] = reply[ANN_SMC_COMMAND_OFF] == ANN_SMC_GET_BY_INDEX ?
		    ANN_SMC_INDEX_RANGE : ANN_SMC_KEY_NOTFOUND;
		args->structureOutputSize = ANN_SMC_STRUCT_SIZE;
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

extern "C" bool AnnibaleSMCStart(void);

bool
AnnibaleSMCStart(void)
{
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
