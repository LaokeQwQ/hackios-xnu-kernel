/*
 * AnnibaleUsbNub.inc — included by AnnibaleUsbRuntime.inc (S8 §4.2).
 *
 * Implements AnnibaleUsbNub (IOService provider with 0x0a60c000+0x1000 device memory,
 * 4-property contract, GICv3 level-high SPI 165 lifecycle with EOI storm guard) and
 * zero-static-init OSMetaClass subclasses for AnnibaleUsbNub and AnnibaleDwc3Xdci.
 */
#ifndef _IOKIT_ANNIBALE_USB_NUB_INC
#define _IOKIT_ANNIBALE_USB_NUB_INC

static OSMetaClass *gUsbNubMetaPtr;
static OSMetaClass *gXdciMetaPtr;

class AnnibaleUsbNub : public IOService {
public:
	IOSimpleLock *fIrqLock;
	bool          fGicAttached;
	struct annibale_usb_nub_state fState;

	AnnibaleUsbNub() : IOService(gUsbNubMetaPtr), fIrqLock(NULL),
	    fGicAttached(false)
	{
		annibale_usb_nub_init_default(&fState);
	}

	static void *operator new(size_t, void *p) noexcept { return p; }
	static void *allocRaw(size_t sz) { return OSObject::operator new(sz); }
	static void  freeRaw(void *p, size_t sz) { OSObject::operator delete(p, sz); }

	const OSMetaClass *getMetaClass() const override;

	bool configureBoardNub(void)
	{
		if (!annibale_usb_nub_validate(&fState)) {
			return false;
		}
		fIrqLock = IOSimpleLockAlloc();
		if (fIrqLock == NULL) {
			return false;
		}
		IODeviceMemory *mem0 = IODeviceMemory::withRange(
		    ANNIBALE_USB_NUB_MEM_INDEX0_BASE, ANNIBALE_USB_NUB_MEM_INDEX0_SIZE);
		if (mem0 == NULL) {
			return false;
		}
		OSArray *memArr = OSArray::withObjects((const OSObject **)&mem0, 1);
		mem0->release();
		if (memArr == NULL) {
			return false;
		}
		setDeviceMemory(memArr);
		memArr->release();

		OSData *busNum = OSData::withBytes(fState.props.bus_number, fState.props.bus_number_len);
		OSData *cfgStr = OSData::withBytes(fState.props.configuration_string,
		    fState.props.configuration_string_len);
		if (busNum == NULL || cfgStr == NULL) {
			OSSafeReleaseNULL(busNum);
			OSSafeReleaseNULL(cfgStr);
			return false;
		}
		setProperty("bus-number", busNum);
		setProperty("configuration-string", cfgStr);
		setProperty("u1-init-disable", kOSBooleanTrue);
		setProperty("u2-init-disable", kOSBooleanTrue);
		busNum->release();
		cfgStr->release();
		setName("usb-drd");
		return true;
	}

	static void gicSpiIsr(void *ctx, uint32_t intid)
	{
		(void)intid;
		AnnibaleUsbNub *self = (AnnibaleUsbNub *)ctx;
		if (self == NULL || self->fIrqLock == NULL) {
			gic_v3_spi_mask(ANNIBALE_USB_DWC3_INTID);
			return;
		}
		IOInterruptState st = IOSimpleLockLockDisableInterrupt(self->fIrqLock);
		bool en = self->fState.irq_registered && self->fState.irq_enabled;
		annibale_usb_irq_action_t act = self->fState.irq_action;
		void *tgt = self->fState.irq_target;
		void *ref = self->fState.irq_refcon;
		if (en && act != NULL) {
			self->fState.irq_dispatched++;
			gUsbRt.irq_count = self->fState.irq_dispatched;
		} else {
			/* Quiet disabled level-high SPI at GIC distributor before EOI. */
			gic_v3_spi_mask(ANNIBALE_USB_DWC3_INTID);
		}
		IOSimpleLockUnlockEnableInterrupt(self->fIrqLock, st);

		if (!en || act == NULL) {
			return;
		}
		/*
		 * Invoke IOFilterInterruptEventSource::disableInterruptOccurred without holding
		 * fIrqLock; it calls disableInterrupt(0) -> gic_v3_spi_mask(165) before EOI,
		 * and IOInterruptEventSource::checkForWork() calls enableInterrupt(0) ->
		 * gic_v3_spi_unmask(165) once AppleUSBXDCI drains the event ring.
		 */
		act(tgt, ref, self, 0);
	}

	IOReturn getInterruptType(int source, int *interruptType) override
	{
		uint32_t t = 0;
		int rc = annibale_usb_nub_get_irq_type(source, &t);
		if (rc != ANNIBALE_USB_RET_SUCCESS || interruptType == NULL) {
			return kIOReturnBadArgument;
		}
		*interruptType = (int)t;
		return kIOReturnSuccess;
	}

	IOReturn registerInterrupt(int source, OSObject *target,
	    IOInterruptAction handler, void *refCon) override
	{
		if (fIrqLock == NULL || source != 0 || handler == NULL) {
			return kIOReturnBadArgument;
		}
		IOInterruptState st = IOSimpleLockLockDisableInterrupt(fIrqLock);
		int rc = annibale_usb_nub_register_irq(&fState, source, target,
		    (annibale_usb_irq_action_t)(void *)handler, refCon);
		IOSimpleLockUnlockEnableInterrupt(fIrqLock, st);
		if (rc != ANNIBALE_USB_RET_SUCCESS) {
			return (IOReturn)rc;
		}
		if (gic_v3_spi_attach(ANNIBALE_USB_DWC3_INTID, false, gicSpiIsr, this) != KERN_SUCCESS) {
			st = IOSimpleLockLockDisableInterrupt(fIrqLock);
			(void)annibale_usb_nub_unregister_irq(&fState, source);
			IOSimpleLockUnlockEnableInterrupt(fIrqLock, st);
			return kIOReturnError;
		}
		/* Keep SPI 165 masked at GIC distributor until AppleUSBXDCIEventRing calls enableInterrupt(0). */
		st = IOSimpleLockLockDisableInterrupt(fIrqLock);
		fGicAttached = true;
		if (!fState.irq_enabled) {
			gic_v3_spi_mask(ANNIBALE_USB_DWC3_INTID);
		}
		IOSimpleLockUnlockEnableInterrupt(fIrqLock, st);
		return kIOReturnSuccess;
	}

	IOReturn enableInterrupt(int source) override
	{
		if (fIrqLock == NULL) {
			return kIOReturnNotReady;
		}
		IOInterruptState st = IOSimpleLockLockDisableInterrupt(fIrqLock);
		int rc = annibale_usb_nub_enable_irq(&fState, source);
		if (rc == ANNIBALE_USB_RET_SUCCESS && fGicAttached) {
			gic_v3_spi_unmask(ANNIBALE_USB_DWC3_INTID);
		}
		IOSimpleLockUnlockEnableInterrupt(fIrqLock, st);
		return (IOReturn)rc;
	}

	IOReturn disableInterrupt(int source) override
	{
		if (fIrqLock == NULL) {
			return kIOReturnNotReady;
		}
		IOInterruptState st = IOSimpleLockLockDisableInterrupt(fIrqLock);
		int rc = annibale_usb_nub_disable_irq(&fState, source);
		if (rc == ANNIBALE_USB_RET_SUCCESS && fGicAttached) {
			gic_v3_spi_mask(ANNIBALE_USB_DWC3_INTID);
		}
		IOSimpleLockUnlockEnableInterrupt(fIrqLock, st);
		return (IOReturn)rc;
	}

	IOReturn unregisterInterrupt(int source) override
	{
		if (fIrqLock == NULL || source != 0) {
			return kIOReturnBadArgument;
		}
		IOInterruptState st = IOSimpleLockLockDisableInterrupt(fIrqLock);
		fState.irq_enabled = false;
		bool was_attached = fGicAttached;
		fGicAttached = false;
		if (was_attached) {
			gic_v3_spi_mask(ANNIBALE_USB_DWC3_INTID);
		}
		IOSimpleLockUnlockEnableInterrupt(fIrqLock, st);

		if (was_attached) {
			gic_v3_spi_detach(ANNIBALE_USB_DWC3_INTID);
		}
		st = IOSimpleLockLockDisableInterrupt(fIrqLock);
		int rc = annibale_usb_nub_unregister_irq(&fState, source);
		IOSimpleLockUnlockEnableInterrupt(fIrqLock, st);
		return (IOReturn)rc;
	}

	void free() override
	{
		if (fGicAttached) {
			(void)unregisterInterrupt(0);
		}
		if (fIrqLock != NULL) {
			IOSimpleLockFree(fIrqLock);
			fIrqLock = NULL;
		}
		IOService::free();
	}
};

const OSMetaClass *
AnnibaleUsbNub::getMetaClass() const
{
	return gUsbNubMetaPtr;
}

class AnnibaleUsbNubMetaClass : public OSMetaClass {
public:
	static void *operator new(size_t, void *p) noexcept { return p; }
	AnnibaleUsbNubMetaClass()
	    : OSMetaClass("AnnibaleUsbNub", &IOService::gMetaClass, sizeof(AnnibaleUsbNub)) {}
	OSObject *alloc() const override;
};

OSObject *
AnnibaleUsbNubMetaClass::alloc() const
{
	void *mem = AnnibaleUsbNub::allocRaw(sizeof(AnnibaleUsbNub));
	if (mem == NULL) {
		return NULL;
	}
	return new (mem) AnnibaleUsbNub();
}

class AnnibaleDwc3XdciMetaClass : public OSMetaClass {
public:
	static void *operator new(size_t, void *p) noexcept { return p; }
	AnnibaleDwc3XdciMetaClass(const OSMetaClass *xdciSuper)
	    : OSMetaClass("AnnibaleDwc3Xdci", xdciSuper,
	        ANNIBALE_XDCI_INSTANCE_SIZE + sizeof(struct annibale_xdci_platform_state)) {}
	OSObject *alloc() const override;
};

OSObject *
AnnibaleDwc3XdciMetaClass::alloc() const
{
	return NULL; /* explicit instantiation only (§4.1 #7) */
}

alignas(AnnibaleUsbNubMetaClass) static uint8_t gUsbNubMetaBuf[sizeof(AnnibaleUsbNubMetaClass)];
alignas(AnnibaleDwc3XdciMetaClass) static uint8_t gXdciMetaBuf[sizeof(AnnibaleDwc3XdciMetaClass)];

#endif /* _IOKIT_ANNIBALE_USB_NUB_INC */
