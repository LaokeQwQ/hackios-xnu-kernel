/*
 * MiniAppleJPEG: stand-in for AppleJPEGDriver (Live Photo M10 / #121).
 *
 * Controlled via boot-arg apple_jpeg=0|1 (default 1 on normal boot; disabled
 * when apple_jpeg=0 or boot_defaults=0 is set, publishing no service).
 * Performs zero codec work and zero untrusted JPEG parsing in kernel space;
 * validates the 23G90 CMPhoto/JPEGH1 external-method struct, holds both
 * MiniIOSurface references across the call (draining prior GPU work on src and
 * bumping dst->shared()->seed on success), and dispatches to the root userland
 * daemon via /dev/annibale-jpeg.
 */

#include <IOKit/IOLib.h>
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSNumber.h>
#include <sys/proc.h>
#include <sys/systm.h>
#include <string.h>

#include "../../bsd/sys/annibale_jpeg.h"
#include "MiniDrivers.h"
#include "MiniIOSurface.h"

class AppleJPEGDriver : public IOService
{
	OSDeclareDefaultStructors(AppleJPEGDriver);

public:
	virtual bool start(IOService * provider) APPLE_KEXT_OVERRIDE;
};

class AppleJPEGDriverUserClient : public IOUserClient
{
	OSDeclareDefaultStructors(AppleJPEGDriverUserClient);

private:
	task_t fTask;

public:
	virtual bool initWithTask(task_t owningTask, void * securityToken, UInt32 type,
	    OSDictionary * properties) APPLE_KEXT_OVERRIDE;
	virtual bool start(IOService * provider) APPLE_KEXT_OVERRIDE;
	virtual IOReturn clientClose(void) APPLE_KEXT_OVERRIDE;
	virtual IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments * args,
	    IOExternalMethodDispatch * dispatch, OSObject * target, void * reference) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(AppleJPEGDriver, IOService);
OSDefineMetaClassAndStructors(AppleJPEGDriverUserClient, IOUserClient);

static uint64_t gAppleJPEGLoggedSelectors;

bool
AppleJPEGDriver::start(IOService * provider)
{
	if (!IOService::start(provider)) {
		return false;
	}
	setName("AppleJPEGDriver");
	setProperty(kIOUserClientClassKey, "AppleJPEGDriverUserClient");
	OSNumber * cores = OSNumber::withNumber((unsigned long long)1u, 32);
	if (cores != NULL) {
		setProperty("AppleJPEGNumCores", cores);
		cores->release();
	}
	/* Keep proprietary interchange / multi-tile / 12-bit paths disabled per 23G90 CMPhoto 0x1a73679d4. */
	setProperty("AppleJPEGSupportsAppleInterchangeFormats", kOSBooleanFalse);
	setProperty("AppleJPEGSupportsMissingEOI", kOSBooleanFalse);
	setProperty("AppleJPEGSupportsRSTLogging", kOSBooleanFalse);
	setProperty("AppleJPEGSupports12BitsFormat", kOSBooleanFalse);
	registerService();
	return true;
}

bool
AppleJPEGDriverUserClient::initWithTask(task_t owningTask, void * securityToken, UInt32 type,
    OSDictionary * properties)
{
	if (!IOUserClient::initWithTask(owningTask, securityToken, type, properties)) {
		return false;
	}
	fTask = owningTask;
	return true;
}

bool
AppleJPEGDriverUserClient::start(IOService * provider)
{
	return IOUserClient::start(provider);
}

IOReturn
AppleJPEGDriverUserClient::clientClose(void)
{
	if (!isInactive()) {
		terminate();
	}
	return kIOReturnSuccess;
}

IOReturn
AppleJPEGDriverUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments * args,
    IOExternalMethodDispatch * dispatch __unused, OSObject * target __unused, void * reference __unused)
{
	if (args == NULL) {
		return kIOReturnBadArgument;
	}

	uint32_t expectedSize = 0u;
	if (selector == APPLEJPEG_SEL_DECODE || selector == APPLEJPEG_SEL_ENCODE) {
		expectedSize = APPLEJPEG_PARAMS_SIZE;
	} else if (selector == APPLEJPEG_SEL_ENCODE_EXT) {
		expectedSize = APPLEJPEG_ENCODE_EXT_SIZE;
	} else if (selector == APPLEJPEG_SEL_ENCODE_V2 || selector == APPLEJPEG_SEL_DECODE_V2) {
		expectedSize = APPLEJPEG_V2_SIZE;
	} else {
		if (selector < 64u && (gAppleJPEGLoggedSelectors & (1ULL << selector)) == 0u) {
			char procname[32] = "?";
			gAppleJPEGLoggedSelectors |= (1ULL << selector);
			proc_selfname(procname, sizeof(procname));
			IOLog("MiniAppleJPEG: %s[%d] selector %u unsupported (in %u/%u out %u/%u)\n",
			    procname, proc_selfpid(), selector,
			    args->scalarInputCount, args->structureInputSize,
			    args->scalarOutputCount, args->structureOutputSize);
		}
		return kIOReturnUnsupported;
	}

	if (args->structureInput == NULL || args->structureInputSize != expectedSize ||
	    args->structureOutput == NULL || args->structureOutputSize != expectedSize) {
		return kIOReturnBadArgument;
	}

	struct applejpeg_encode_ext * req =
	    (struct applejpeg_encode_ext *)IOMallocData(sizeof(struct applejpeg_encode_ext));
	if (req == NULL) {
		return kIOReturnNoMemory;
	}
	memset(req, 0, sizeof(*req));
	memcpy(req, args->structureInput, expectedSize);

	uint32_t vret = (selector == APPLEJPEG_SEL_DECODE || selector == APPLEJPEG_SEL_DECODE_V2)
	    ? applejpeg_validate_decode_req(selector, &req->base, expectedSize)
	    : applejpeg_validate_encode_req(selector, req, expectedSize);
	if (vret != APPLEJPEG_IORET_SUCCESS) {
		IOFreeData(req, sizeof(struct applejpeg_encode_ext));
		return (IOReturn)vret;
	}

	/* Pin both IOSurfaces across the userland job so neither can be recycled mid-flight. */
	MiniIOSurface * src = MiniIOSurfaceCopy(req->base.src_surface_id);
	MiniIOSurface * dst = MiniIOSurfaceCopy(req->base.dst_surface_id);
	if (src == NULL || dst == NULL) {
		if (src != NULL) MiniIOSurfaceDrop(src);
		if (dst != NULL) MiniIOSurfaceDrop(dst);
		IOFreeData(req, sizeof(struct applejpeg_encode_ext));
		return kIOReturnBadArgument;
	}

	(void)MiniIOSurfaceDrawn(src, 250);

	uint32_t jret = annibale_jpeg_submit_job(selector, req, expectedSize,
	    ANNIBALE_JPEG_DEFAULT_TIMEOUT_MS);
	if (jret == APPLEJPEG_IORET_SUCCESS) {
		__atomic_add_fetch(&dst->shared()->seed, 1u, __ATOMIC_RELEASE);
		memcpy(args->structureOutput, req, expectedSize);
		args->structureOutputSize = expectedSize;
	}

	MiniIOSurfaceDrop(src);
	MiniIOSurfaceDrop(dst);
	IOFreeData(req, sizeof(struct applejpeg_encode_ext));
	return (IOReturn)jret;
}

void
MiniAppleJPEGStart(IOService * provider)
{
	if (!annibale_jpeg_is_enabled()) {
		return;
	}
	AppleJPEGDriver * svc = OSTypeAlloc(AppleJPEGDriver);
	if (svc == NULL || !svc->init() || !svc->attach(provider)) {
		OSSafeReleaseNULL(svc);
		IOLog("MiniAppleJPEG: cannot create AppleJPEGDriver\n");
		return;
	}
	if (!svc->start(provider)) {
		svc->detach(provider);
		svc->release();
		IOLog("MiniAppleJPEG: cannot start AppleJPEGDriver\n");
		return;
	}
	svc->release();
	IOLog("MiniAppleJPEG: AppleJPEGDriver registered (apple_jpeg=1, /dev/annibale-jpeg bridge)\n");
}
