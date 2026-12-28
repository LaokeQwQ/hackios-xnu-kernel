OSDefineMetaClassAndStructors(IOMobileFramebufferUserClient, IOUserClient);

bool
IOMobileFramebufferUserClient::initWithTask(task_t owningTask, void * securityID, UInt32 type, OSDictionary * properties)
{
	if (!IOUserClient::initWithTask(owningTask, securityID, type, properties)) {
		return false;
	}
	fTask = owningTask;
	return true;
}

bool
IOMobileFramebufferUserClient::start(IOService * provider)
{
	fOwner = OSDynamicCast(IOMobileFramebuffer, provider);
	if (fOwner == NULL || !IOUserClient::start(provider)) {
		return false;
	}
	fLock = IOLockAlloc();
	fVSyncCall = thread_call_allocate(&IOMobileFramebufferUserClient::vsyncFired, this);
	return fLock != NULL && fVSyncCall != NULL;
}

IOReturn
IOMobileFramebufferUserClient::clientClose(void)
{
	if (fLock != NULL) {
		IOLockLock(fLock);
		fClosed = true;
		IOLockUnlock(fLock);
	}
	fOwner->frameInfoClient(this, false);
	fOwner->relbufInfoClient(this, false);
	if (fVSyncCall != NULL) {
		thread_call_cancel_wait(fVSyncCall);
	}
	if (!isInactive()) {
		terminate();
	}
	return kIOReturnSuccess;
}

void
IOMobileFramebufferUserClient::free(void)
{
	fLayers.reset();
	if (fVSyncCall != NULL) {
		thread_call_cancel_wait(fVSyncCall);
		thread_call_free(fVSyncCall);
		fVSyncCall = NULL;
	}
	for (unsigned i = 0; i < kFBNotifyTypes; i++) {
		if (fPorts[i] != NULL) {
			releaseNotificationPort(fPorts[i]);
			fPorts[i] = NULL;
		}
	}
	if (fLock != NULL) {
		IOLockFree(fLock);
		fLock = NULL;
	}
	IOUserClient::free();
}

IOReturn
IOMobileFramebufferUserClient::registerNotificationPort(mach_port_t port, UInt32 type, io_user_reference_t refCon)
{
	mach_port_t old;

	IOLog("MiniIOMobileFramebuffer: notification port for type %u\n", (unsigned) type);
	if (type >= kFBNotifyTypes) {
		return kIOReturnBadArgument;
	}
	IOLockLock(fLock);
	old = fPorts[type];
	fPorts[type] = port;
	IOLockUnlock(fLock);
	if (old != NULL) {
		releaseNotificationPort(old);
	}
	return kIOReturnSuccess;
}

void
IOMobileFramebufferUserClient::vsyncFired(thread_call_param_t self, thread_call_param_t unused)
{
	__atomic_fetch_add(&gFBVSyncTicks, 1, __ATOMIC_RELAXED);
	((IOMobileFramebufferUserClient *) self)->vsync();
}

/* With the lock held. */
void
IOMobileFramebufferUserClient::armVSync(void)
{
	uint64_t period, now = mach_absolute_time();

	/* one refresh after the last, not after whenever we got round to this: the rate does not drift */
	nanoseconds_to_absolutetime(NSEC_PER_SEC / refreshHz(), &period);
	fVSyncTime += period;
	if (fVSyncTime <= now || fVSyncTime > now + 2 * period) {
		fVSyncTime = now + period;
	}
	thread_call_enter_delayed(fVSyncCall, fVSyncTime);
}

/*
 * One refresh: tell the client, which gets three 64-bit numbers as six 32-bit halves --
 * the time of this refresh, the same again (the time it was presented), and a counter.
 */
void
IOMobileFramebufferUserClient::vsync(void)
{
	OSAsyncReference64 ref;
	io_user_reference_t args[6];
	uint64_t now;
	bool send = false;

	IOLockLock(fLock);
	now = fVSyncTime;
	if (fClosed || fCallbacks[kFBNotifyVSync] == 0 || fPorts[kFBNotifyVSync] == NULL) {
		fVSyncRunning = false;
	} else {
		fVSyncCount++;
		setAsyncReference64(ref, fPorts[kFBNotifyVSync], fCallbacks[kFBNotifyVSync], fRefcons[kFBNotifyVSync], fTask);
		args[0] = (uint32_t) now;
		args[1] = now >> 32;
		args[2] = (uint32_t) now;
		args[3] = now >> 32;
		args[4] = (uint32_t) fVSyncCount;
		args[5] = fVSyncCount >> 32;
		send = true;
		armVSync();
	}
	IOLockUnlock(fLock);
	if (send && sendAsyncResult64WithOptions(ref, kIOReturnSuccess, args, 6, kIOUserNotifyOptionCanDrop) == kIOReturnSuccess) {
		__atomic_fetch_add(&gFBVSyncNotifications, 1, __ATOMIC_RELAXED);
	}
}

IOReturn
IOMobileFramebufferUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments * args,
    IOExternalMethodDispatch * dispatch, OSObject * target, void * reference)
{
	const uint64_t * in = args->scalarInput;
	uint64_t * out = args->scalarOutput;
	MiniIOSurface * s;

	if (selector < 128 && gFBCalls[selector] < gFBTrace) {
		char procname[32] = "?";

		gFBCalls[selector]++;
		proc_selfname(procname, sizeof(procname));
		IOLog("MiniIOMobileFramebuffer: %s[%d] selector %u (scalars %u in [0x%llx 0x%llx 0x%llx 0x%llx], %u out; "
		    "structure %u in, %u out)\n", procname, proc_selfpid(), selector, args->scalarInputCount,
		    args->scalarInputCount > 0 ? in[0] : 0, args->scalarInputCount > 1 ? in[1] : 0,
		    args->scalarInputCount > 2 ? in[2] : 0, args->scalarInputCount > 3 ? in[3] : 0, args->scalarOutputCount,
		    args->structureInputSize, args->structureOutputSize);
	}

	switch (selector) {
	case kFBMethodGetDisplaySize:                   /* out: width, height */
		if (args->scalarOutputCount < 2) {
			return kIOReturnBadArgument;
		}
		out[0] = fOwner->fWidth;
		out[1] = fOwner->fHeight;
		args->scalarOutputCount = 2;
		return kIOReturnSuccess;

	case kFBMethodGetID:
		if (args->scalarOutputCount < 1) {
			return kIOReturnBadArgument;
		}
		out[0] = 1;
		args->scalarOutputCount = 1;
		return kIOReturnSuccess;

	case kFBMethodIsMainDisplay:                    /* out: 1 (primary built-in panel) */
		if (args->scalarOutputCount < 1) {
			return kIOReturnBadArgument;
		}
		out[0] = 1;
		args->scalarOutputCount = 1;
		return kIOReturnSuccess;

	case kFBMethodSetDisplayType:                   /* in: display type from OpenByName */
		if (args->scalarInputCount < 1) {
			return kIOReturnBadArgument;
		}
		IOLockLock(fLock);
		fDisplayType = (uint32_t) in[0];
		IOLockUnlock(fLock);
		return kIOReturnSuccess;

	case kFBMethodSetBlock:                         /* in: blockType, chunkOffset, extra... + <=4096B struct */
		if (args->scalarInputCount < 2) {
			return kIOReturnBadArgument;
		}
		return kIOReturnSuccess;

	case kFBMethodGetDotPitch:                      /* out: pixels per inch */
		if (args->scalarOutputCount < 1) {
			return kIOReturnBadArgument;
		}
		out[0] = gFBPitch ? gFBPitch : kFBDotsPerInch * fOwner->fWidth / kFBDefaultWidth;
		args->scalarOutputCount = 1;
		return kIOReturnSuccess;

	case kFBMethodGetLayerDefaultSurface:           /* in: size wanted (or 0, 0); out: a send right for the surface */
		if (args->scalarOutputCount < 1) {
			return kIOReturnBadArgument;
		}
		s = fOwner->defaultSurface();
		if (s == NULL) {
			return kIOReturnNoMemory;
		}
		out[0] = MiniIOSurfaceMakeSendRight(fTask, s);
		args->scalarOutputCount = 1;
		return out[0] != 0 ? kIOReturnSuccess : kIOReturnNoMemory;

	case kFBMethodSwapBegin: {                      /* out: the number of the new swap */
		if (args->scalarOutputCount < 1) {
			return kIOReturnBadArgument;
		}
		uint32_t sid = (uint32_t) (OSIncrementAtomic(&fOwner->fSwapID) + 1);
		out[0] = sid;
		args->scalarOutputCount = 1;
		bool overlay_on = __atomic_load_n(&fOwner->fOverlay.measure_swaps, __ATOMIC_ACQUIRE);
		if (overlay_on || gTouchLat) {
			uint64_t begin_at = mach_absolute_time();
			if (overlay_on) {
				fOwner->overlayNoteSwapBegin(sid, begin_at);
			}
			if (gTouchLat) {
				char who[24] = "?";

				proc_selfname(who, sizeof(who));
				annibale_tl("tl: b %u %d %llu %s at %llu\n", (unsigned) sid,
				    proc_pid(current_proc()), (unsigned long long) thread_tid(current_thread()), who,
				    micros(begin_at));
			}
		}
		return kIOReturnSuccess;
	}

	case kFBMethodSwapEnd: {
		const uint8_t * swap = miniFramebufferSwapPayload(args->structureInput, args->structureInputSize);
		if (swap == NULL) {
			IOLog("MiniIOMobileFramebuffer: unsupported swap request of %u bytes\n", args->structureInputSize);
			return kIOReturnBadArgument;
		}
		/* (the 23G90 request begins with its timestamps, the requested presentation first) */
		uint64_t requested = 0;
		if (swap != (const uint8_t *) args->structureInput) {
			memcpy(&requested, args->structureInput, sizeof(requested));
		}
		fOwner->frameInfoRequested(swapWord(swap, SWAP_ID), requested);
		fOwner->present(swap, fLayers);
		return kIOReturnSuccess;
	}

	case kFBMethodSwapWait: {                       /* in: which swap, what to wait for, how long */
		IOReturn waited = args->scalarInputCount >= 2 ? fOwner->swapWait((uint32_t) in[0], (uint32_t) in[1]) :
		    kIOReturnSuccess;

		if (gTouchLat) {
			annibale_tl("tl: w %llu %#llx %s at %llu\n", args->scalarInputCount > 0 ? in[0] : 0,
			    args->scalarInputCount > 1 ? in[1] : 0, waited == kIOReturnSuccess ? "yes" : "no",
			    micros(mach_absolute_time()));
		}
		return waited;
	}

	case kFBMethodSwapSignal:
	case kFBMethodSwapCancel:
	case kFBMethodSwapCancelAll:
		return kIOReturnSuccess;

	case kFBMethodGetMatrix: {                      /* in: matrixType; out: 72 B row-major S31.32 int64[3][3] */
		if (args->scalarInputCount != 1 || in == NULL || in[0] >= FB_MATRIX_SLOTS ||
		    args->structureOutput == NULL || args->structureOutputSize < FB_MATRIX_BYTES) {
			return kIOReturnBadArgument;
		}
		int64_t matrix[FB_MATRIX_ELEMENTS];
		IOLockLock(fOwner->fLock);
		bool ok = fb_pcc_get_matrix_locked((uint32_t)in[0], matrix);
		IOLockUnlock(fOwner->fLock);
		if (!ok) {
			return kIOReturnBadArgument;
		}
		memcpy(args->structureOutput, matrix, FB_MATRIX_BYTES);
		args->structureOutputSize = FB_MATRIX_BYTES;
		return kIOReturnSuccess;
	}

	case kFBMethodSetMatrix: {                      /* in: matrixType + 72 B row-major S31.32 int64[3][3] */
		if (args->scalarInputCount != 1 || in == NULL || in[0] >= FB_MATRIX_SLOTS ||
		    args->structureInput == NULL || args->structureInputSize != FB_MATRIX_BYTES) {
			return kIOReturnBadArgument;
		}
		int64_t matrix[FB_MATRIX_ELEMENTS];
		memcpy(matrix, args->structureInput, FB_MATRIX_BYTES);
		IOLockLock(fOwner->fLock);
		bool wake_swap = false;
		bool ok = fb_pcc_set_matrix_locked(fOwner->fPowerOffRequested, (uint32_t)in[0], matrix, &wake_swap);
		if (wake_swap && fOwner->fSwapLock != NULL) {
			IOLockLock(fOwner->fSwapLock);
			IOLockWakeup(fOwner->fSwapLock, fOwner->fSwap, false);
			IOLockUnlock(fOwner->fSwapLock);
		}
		IOLockUnlock(fOwner->fLock);
		return ok ? kIOReturnSuccess : kIOReturnBadArgument;
	}

	case kFBMethodChangeFrameInfo:                  /* in: notification type 3, the fields wanted from now on */
		if (args->scalarInputCount >= 2 && in[0] == kFBNotifyFrameInfo) {
			IOLockLock(fLock);
			fFrameInfoMask = (uint32_t) in[1] & ((1u << kFBFrameInfoTags) - 1);
			IOLockUnlock(fLock);
		}
		return kIOReturnSuccess;

	case kFBMethodRequestPowerChange:
		if (args->scalarInputCount == 1 && in[0] <= 1) {
			const bool on = in[0] == 1;
			/* Goodix uses the shared panel state. Serialize it with accounting
			 * even when automatic refresh management is disabled. */
			IOLockLock(fOwner->fLock);
			annibale_panel_power(on);
			if (gFBIdleProbe == 0) {
				annibale_display_request(on);
				IOLockUnlock(fOwner->fLock);
				return kIOReturnSuccess;
			}
			fOwner->fPowerOffRequested = !on;
			annibale_tl("fb power: request=%llu last_frame=%u last_at=%llu at=%llu us\n",
			    in[0], fOwner->fLastFrameRefresh, micros(fOwner->fLastFrame), micros(mach_absolute_time()));
			if (on) {
				fOwner->fScreenOffDeadline = 0;
				if (fOwner->fScreenOffCall != NULL) {
					thread_call_cancel(fOwner->fScreenOffCall);
				}
				if (!flip_resume_probe("selector12")) {
					annibale_display_request(-1);
					IOLockUnlock(fOwner->fLock);
					return kIOReturnIOError;
				}
			} else if (fOwner->fScreenOffCall != NULL) {
				/* Let the final swap latch and the delayed DCS brightness readback finish. */
				fOwner->fScreenOffTries = 0;
				clock_interval_to_deadline(500, kMillisecondScale, &fOwner->fScreenOffDeadline);
				thread_call_enter_delayed(fOwner->fScreenOffCall, fOwner->fScreenOffDeadline);
			}
			annibale_display_request(on);
			fOwner->fTraceNextPowerLatch = true;
			IOLockUnlock(fOwner->fLock);
		}
		return kIOReturnSuccess;

	case kFBMethodNotifications:                    /* in: callback (0 = off), its argument, type, 0 */
		if (args->scalarInputCount < 3 || in[2] >= kFBNotifyTypes) {
			return kIOReturnBadArgument;
		}
		IOLockLock(fLock);
		fCallbacks[in[2]] = in[0];
		fRefcons[in[2]] = in[1];
		if (in[2] == kFBNotifyVSync && in[0] != 0 && !fVSyncRunning && !fClosed) {
			fVSyncRunning = true;
			armVSync();
		}
		IOLockUnlock(fLock);
		if (in[2] == kFBNotifyFrameInfo) {
			return fOwner->frameInfoClient(this, in[0] != 0);
		}
		if (in[2] == kFBNotifyRelbufInfo) {
			return fOwner->relbufInfoClient(this, in[0] != 0);
		}
		return kIOReturnSuccess;

	case kFBMethodSupportedFrameInfo: {             /* in: index; out: how many fields, the index; its name */
		uint32_t fields = fOwner->fFrameInfoOffered ? kFBFrameInfoTags : 0;
		uint32_t index = args->scalarInputCount >= 1 && in[0] < fields ? (uint32_t) in[0] : 0;

		if (args->scalarOutputCount >= 1) {
			/* iOS 26 reads both scalars; keep shorter caller buffers within their capacity. */
			args->scalarOutputCount = args->scalarOutputCount >= 2 ? 2 : 1;
			out[0] = fields;
			if (args->scalarOutputCount >= 2) {
				out[1] = index;
			}
		}
		if (args->structureOutput != NULL) {
			bzero(args->structureOutput, args->structureOutputSize);
			if (index < fields && args->structureOutputSize != 0) {
				strlcpy((char *) args->structureOutput, gFrameInfoNames[index], args->structureOutputSize);
			}
		}
		return kIOReturnSuccess;
	}

	case kFBMethodGetBlock:                         /* in: which block; out: its bytes */
		if (args->structureOutput == NULL) {
			return kIOReturnBadArgument;
		}
		bzero(args->structureOutput, args->structureOutputSize);
		if (args->scalarInputCount >= 1 && in[0] == 0x40 && args->structureOutputSize >= 12) {
			/* the current mode: its colour and timing identifiers */
			uint32_t ids[2] = { kFBColorID, kFBTimingID };

			memcpy((uint8_t *) args->structureOutput + 4, ids, sizeof(ids));
		}
		return kIOReturnSuccess;

	case kFBMethodGetCurrentAbsoluteTime:
		if (args->scalarOutputCount < 1) {
			return kIOReturnBadArgument;
		}
		out[0] = mach_absolute_time();
		args->scalarOutputCount = 1;
		return kIOReturnSuccess;

	default:
		break;
	}

	if (selector < 128 && !(gFBLogged[selector / 64] & (1ULL << (selector % 64)))) {
		gFBLogged[selector / 64] |= 1ULL << (selector % 64);
		IOLog("MiniIOMobileFramebuffer: selector %u not implemented (scalars %u in [0x%llx 0x%llx 0x%llx], %u out; "
		    "structure %u in, %u out)\n", selector, args->scalarInputCount, args->scalarInputCount > 0 ? in[0] : 0,
		    args->scalarInputCount > 1 ? in[1] : 0, args->scalarInputCount > 2 ? in[2] : 0, args->scalarOutputCount,
		    args->structureInputSize, args->structureOutputSize);
	}
	/* a request that only sets something is accepted; one that wants an answer gets zeros */
	if (args->scalarOutputCount != 0) {
		bzero(out, args->scalarOutputCount * sizeof(out[0]));
	}
	if (args->structureOutput != NULL && args->structureOutputSize != 0) {
		bzero(args->structureOutput, args->structureOutputSize);
	}
	return kIOReturnSuccess;
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

/*
 * IOMobileFramebuffer.framework counts the displays it should wait for by looking for
 * children of /arm-io in the device tree whose device_type is "display-subsystem".
 */
static void
publishDisplayNode(void)
{
	IORegistryEntry * armio = IORegistryEntry::fromPath("/arm-io", gIODTPlane);
	IORegistryEntry * node;
	OSDictionary * props;
	OSData * data;

	if (armio == NULL) {
		IOLog("MiniIOMobileFramebuffer: no /arm-io in the device tree\n");
		return;
	}
	node = OSTypeAlloc(IORegistryEntry);
	props = OSDictionary::withCapacity(4);
	if (node != NULL && props != NULL) {
		data = OSData::withBytes("display-subsystem", sizeof("display-subsystem"));
		props->setObject("device_type", data);
		OSSafeReleaseNULL(data);
		data = OSData::withBytes("annibale,framebuffer", sizeof("annibale,framebuffer"));
		props->setObject("compatible", data);
		OSSafeReleaseNULL(data);
		data = OSData::withBytes("disp0", sizeof("disp0"));
		props->setObject("name", data);
		OSSafeReleaseNULL(data);
		if (node->init(props)) {
			node->setName("disp0");
			node->attachToParent(armio, gIODTPlane);
		}
	}
	OSSafeReleaseNULL(props);
	OSSafeReleaseNULL(node);
	armio->release();
}

/*
 * The graphics accelerator. There is none, but CoreAnimation waits half a minute for a
 * service of this class to appear before it looks for a GPU at all (once per process). An
 * accelerator without the properties that name its Metal and OpenGL ES drivers is passed
 * over by both, which leaves CoreAnimation with its software renderer, as before.
 *
 * With boot-arg metal=1 a user process may put those two properties here, which is the whole
 * of what keeps Metal from finding our driver; see setProperties below, and docs/metal.md 10.31
 * (10.14 for the measurement that made it a boot-arg).
 */

/* Metal's step 2 reads exactly these two, in this order, off this service (docs/metal.md 1). */
#define kAcceleratorPluginNameKey      "MetalPluginName"
#define kAcceleratorPluginClassNameKey "MetalPluginClassName"
/* OpenGLES composes /System/Library/Extensions/<name>.bundle/<name> from this one. */
#define kAcceleratorGLESMetalBundleNameKey "IOGLESMetalBundleName"

static bool gAcceleratorTakesProperties;        /* boot-arg metal=1 */

class IOAcceleratorES : public IOService
{
	OSDeclareDefaultStructors(IOAcceleratorES);

public:
	virtual IOReturn setProperties(OSObject * properties) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(IOAcceleratorES, IOService);

/*
 * Switch Metal's own device discovery on, from user space: IORegistryEntrySetCFProperties() with
 * MetalPluginName and MetalPluginClassName. Metal reads the first (getMetalPluginClassForService,
 * 0x181a39ba4), builds "/System/Library/Extensions/" + it + ".bundle", opens that with NSBundle
 * and takes the class the second names; with the first missing it returns nil before it even
 * reads the second, and that single `cbz` is where the chain breaks on this port today.
 *
 * This method is the only thing that was in the way. IORegistryEntry::setProperties is
 * "return kIOReturnUnsupported" (IORegistryEntry.cpp) and IOService does not override it; the
 * MAC check in front of the call has no policy to ask, because this kernel registers no iokit
 * hook (bsd/kern/kern_minimac.c); and this service carries no property whitelist.
 *
 * Why it is gated on a boot-arg, which is a measured risk and not caution in general
 * (docs/metal.md 10.14): the conditions Metal puts on a device object are asserts, not soft
 * refusals (10.2-10.3). A process that asks Metal and is handed a half-made device does not
 * degrade to another renderer -- it aborts ("Assertion failed: ([self
 * conformsToProtocol:@protocol(MTLDeviceSPI)])", "failed assertion _limits.maxColorAttachments
 * > 0"), and an aborting daemon is restarted by launchd, which is a loop. Published instead at
 * registerService() time, the properties would exist before launchd, backboardd and SpringBoard
 * are born, so each of the three would take the Metal road on its first call, with nobody left
 * to read the log. Behind a boot-arg, a machine that has them is a machine booted on purpose to
 * have them, and the first such boot is meant to be RC=rc.ios, where launchd is never born.
 *
 * An empty string removes a property rather than setting it. That is the way out of the loop
 * above without a reboot: the properties live only in the registry, so processes started after
 * they are gone go back to the software road.
 *
 * Everything else is refused, and refused whole, before anything is set: every process on the
 * machine can reach this method and the only thing it exists for is this one switch.
 */
IOReturn
IOAcceleratorES::setProperties(OSObject * properties)
{
	OSDictionary * dict = OSDynamicCast(OSDictionary, properties);
	OSCollectionIterator * keys;
	OSObject * next;
	char who[32] = "?";

	if (!gAcceleratorTakesProperties) {
		static unsigned said;

		if (said++ < 4) {
			proc_selfname(who, sizeof(who));
			IOLog("IOAcceleratorES: %s asks to set properties on it; boot-arg metal=1 was not given\n", who);
		}
		return kIOReturnUnsupported;
	}
	if (dict == NULL || dict->getCount() == 0) {
		return kIOReturnBadArgument;
	}
	keys = OSCollectionIterator::withCollection(dict);
	if (keys == NULL) {
		return kIOReturnNoMemory;
	}
	proc_selfname(who, sizeof(who));
	while ((next = keys->getNextObject()) != NULL) {
		const OSSymbol * key = OSDynamicCast(OSSymbol, next);

		if (key == NULL || (!key->isEqualTo(kAcceleratorPluginNameKey) &&
		    !key->isEqualTo(kAcceleratorPluginClassNameKey))) {
			IOLog("IOAcceleratorES: refusing what %s sent: only " kAcceleratorPluginNameKey " and "
			    kAcceleratorPluginClassNameKey " are taken here\n", who);
			keys->release();
			return kIOReturnUnsupported;
		}
		if (OSDynamicCast(OSString, dict->getObject(key)) == NULL) {
			IOLog("IOAcceleratorES: refusing \"%s\" from %s: Metal reads it as a CFString\n",
			    key->getCStringNoCopy(), who);
			keys->release();
			return kIOReturnBadArgument;
		}
	}
	keys->reset();
	while ((next = keys->getNextObject()) != NULL) {
		const OSSymbol * key = OSDynamicCast(OSSymbol, next);
		OSString * value = OSDynamicCast(OSString, dict->getObject(key));

		if (value->getLength() == 0) {
			removeProperty(key);
			IOLog("IOAcceleratorES: %s removed by %s\n", key->getCStringNoCopy(), who);
		} else if (setProperty(key, value)) {
			IOLog("IOAcceleratorES: %s = %s, set by %s\n", key->getCStringNoCopy(),
			    value->getCStringNoCopy(), who);
		} else {
			IOLog("IOAcceleratorES: %s could not be set\n", key->getCStringNoCopy());
			keys->release();
			return kIOReturnNoMemory;
		}
	}
	keys->release();
	return kIOReturnSuccess;
}

static void
publishAccelerator(IOService * provider)
{
	IOAcceleratorES * accelerator = OSTypeAlloc(IOAcceleratorES);
	uint32_t metal = 0, metal_native = 1;

	gAcceleratorTakesProperties = PE_parse_boot_argn("metal", &metal, sizeof(metal)) && metal != 0;
	PE_parse_boot_argn("metal_native", &metal_native, sizeof(metal_native));
	if (accelerator != NULL && accelerator->init() && accelerator->attach(provider)) {
		accelerator->setName("sgx");
		if (gAcceleratorTakesProperties && metal_native != 0) {
			accelerator->setProperty(kAcceleratorPluginNameKey, "AnnibaleMetal");
			accelerator->setProperty(kAcceleratorPluginClassNameKey, "AnnibaleMetalDevice");
			accelerator->setProperty(kAcceleratorGLESMetalBundleNameKey, "AppleMetalGLRenderer");
		}
		accelerator->registerService();
		if (gAcceleratorTakesProperties) {
			IOLog("IOAcceleratorES: metal=%u metal_native=%u: service published\n",
			    metal, metal_native);
		}
	}
	OSSafeReleaseNULL(accelerator);
}

void
MiniIOMobileFramebufferStart(IOService * provider)
{
	IOMobileFramebuffer * fb = OSTypeAlloc(IOMobileFramebuffer);

	if (fb == NULL || !fb->init() || !fb->attach(provider)) {
		OSSafeReleaseNULL(fb);
		return;
	}
	if (fb->start(provider)) {
		publishDisplayNode();
		publishAccelerator(provider);
	} else {
		fb->detach(provider);
	}
	fb->release();
}

/* The panel's refresh stops half a second after the display was asked to power off. */
void
IOMobileFramebuffer::screenOff(thread_call_param_t self, thread_call_param_t)
{
	auto *owner = static_cast<IOMobileFramebuffer *>(self);
	IOLockLock(owner->fLock);
	if (owner->fPowerOffRequested && owner->fScreenOffDeadline != 0 &&
	    mach_absolute_time() >= owner->fScreenOffDeadline) {
		owner->fScreenOffDeadline = 0;
		if (owner->fLayersShown == 0 && dcs.lock != NULL) {
			IOLockLock(dcs.lock);
			int error = flip_probe_autorefresh(0, true);
			if (error == EBUSY && owner->fScreenOffTries++ < 50) {
				/* (the last swap or brightness is still on its way) */
				clock_interval_to_deadline(100, kMillisecondScale, &owner->fScreenOffDeadline);
				thread_call_enter_delayed(owner->fScreenOffCall, owner->fScreenOffDeadline);
			} else if (error != 0) {
				annibale_tl("fb power: screen-off pause skipped error=%d\n", error);
			}
			IOLockUnlock(dcs.lock);
		}
	}
	IOLockUnlock(owner->fLock);
}
