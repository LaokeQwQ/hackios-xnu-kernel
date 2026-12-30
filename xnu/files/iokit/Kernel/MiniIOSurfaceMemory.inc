/* The memory of surfaces: made, kept for the next one, cleared. Included by MiniIOSurface.cpp. */

/*
 * The memory of the big surfaces is kept when they go, a few pieces of it, and given to the
 * next surface of the same size. CoreAnimation makes a surface of the whole display for every
 * frame and frees one: 14 MB got, cleared, entered into the kernel's map and taken out of it
 * again, sixty times a second -- 2.8 ms to make and 2 ms to free each, a quarter of the time
 * there is for a frame, on the thread that draws it. A piece that is kept is cleared again
 * before it is given out: a new surface is all zeroes, whoever makes it. The clearing is done
 * by the display's driver between two frames (MiniIOSurfaceClearKept(): while it copies a
 * frame to the panel the memory is busy enough, and the copy took half as long again when
 * this ran beside it), or a moment later by a thread of this file's if no frames are going
 * out, or by whoever asks for the memory if that comes first.
 */
#define SURFACE_KEEP_FROM       (1u << 20)      /* bytes: keep 1080p YUV (~3 MB) and medium UI backing stores */
#define SURFACE_KEPT            12
#define SURFACE_KEPT_MAX_BYTES  (128u << 20)    /* bounded total pool bytes across all kept surfaces */
#define SURFACE_PRESENT_MAX     (16u << 20)     /* one 1206x2622 BGRA allocation, not oversized images */
#define SURFACE_PRESENT_STEP    (1u << 20)      /* recheck the swap queue after at most this many bytes */
#define SURFACE_CLEAR_MS        40              /* kept memory is cleared this long after, if the display's driver has not done it */

static struct {
	IOBufferMemoryDescriptor *      memory;
	bool                            clear;          /* cleared since it was last a surface's */
	bool                            busy;           /* being cleared right now */
	bool                            deferred;       /* interrupted: leave this piece to the delayed call */
	uint64_t                        since;          /* when it was kept */
} gSurfaceKept[SURFACE_KEPT];
static size_t           gSurfaceKeptBytes;      /* total capacity currently held in gSurfaceKept */
static uint32_t         gSurfacesNotKept[2];    /* memory not kept: somebody else had it too; it put out a piece kept longer */
static IOLock *         gSurfaceKeptLock;
static thread_call_t    gSurfaceClearing;
static bool             gSurfaceClearQueued;    /* protected by gSurfaceKeptLock */
static uint32_t         gSurfacesGivenAgain;    /* for MiniIOSurfaceCost() */
#define SURFACE_CONTINUOUS_ALIGN        (2u << 20)      /* the display's page table maps these in 2 MB blocks */
/* boot-arg surf_clear=0: kept memory is given out as it is (to see what the clearing costs; a surface is then not all zeroes) */
static TUNABLE(uint32_t, gSurfaceClear, "surf_clear", 1);
extern "C" void FlushPoC_DcacheRegion(vm_offset_t va, size_t length);

/* Coalesce returns without pushing the oldest dirty entry's deadline out
 * on every frame. Held-pool lock is held, including when a clear is interrupted. */
static void
surfaceClearLaterLocked(void)
{
	if (gSurfaceClear && gSurfaceClearing != NULL && !gSurfaceClearQueued) {
		AbsoluteTime deadline;
		gSurfaceClearQueued = true;
		clock_interval_to_deadline(SURFACE_CLEAR_MS, kMillisecondScale, &deadline);
		thread_call_enter_delayed(gSurfaceClearing, deadline);
	}
}

static bool
surfacePresenterBusy(const unsigned * waiting, uint64_t latch_due)
{
	return __atomic_load_n(waiting, __ATOMIC_RELAXED) ||
	       (latch_due != 0 && mach_absolute_time() >= latch_due);
}

/* The presenter has a frame to latch and may already have another queued.
 * Never drain the pool on that thread. Only the delayed call (waiting == NULL)
 * clears unconditionally. An interrupted entry stays dirty: both the allocator
 * and the delayed call still clear and flush the entire allocation before use. */
void
MiniIOSurfaceClearKept(const unsigned * waiting, uint64_t latch_due)
{
	if (gSurfaceKeptLock == NULL || !gSurfaceClear) {
		return;
	}
	if (waiting == NULL) {
		IOLockLock(gSurfaceKeptLock);
		gSurfaceClearQueued = false;
	} else if (surfacePresenterBusy(waiting, latch_due) || !IOLockTryLock(gSurfaceKeptLock)) {
		return;
	}
	for (unsigned i = 0; i < SURFACE_KEPT; i++) {
		IOBufferMemoryDescriptor * memory = gSurfaceKept[i].memory;

		if (memory == NULL || gSurfaceKept[i].clear || gSurfaceKept[i].busy) {
			continue;
		}
		size_t bytes = memory->getCapacity();
		if (waiting != NULL && (gSurfaceKept[i].deferred || bytes > SURFACE_PRESENT_MAX)) {
			continue;
		}
		gSurfaceKept[i].busy = true;
		IOLockUnlock(gSurfaceKeptLock);
		uint8_t *base = (uint8_t *)memory->getBytesNoCopy();
		size_t done = 0;
		while (done < bytes) {
			size_t count = bytes - done;
			if (waiting != NULL) {
				if (surfacePresenterBusy(waiting, latch_due)) {
					break;
				}
				if (count > SURFACE_PRESENT_STEP) {
					count = SURFACE_PRESENT_STEP;
				}
			}
			bzero(base + done, count);
			FlushPoC_DcacheRegion((vm_offset_t)(base + done), count);
			done += count;
		}
		IOLockLock(gSurfaceKeptLock);
		gSurfaceKept[i].busy = false;
		gSurfaceKept[i].clear = done == bytes;
		if (done != bytes) {
			gSurfaceKept[i].deferred = true; /* Do not restart each frame. */
			surfaceClearLaterLocked();       /* A racing delayed call may have skipped this busy entry. */
		}
		if (waiting != NULL) {
			break;
		}
	}
	IOLockUnlock(gSurfaceKeptLock);
}

uint64_t
MiniIOSurfaceDrainKept(bool try_lock)
{
	IOBufferMemoryDescriptor * releaseList[SURFACE_KEPT] = { NULL };
	uint32_t releaseCount = 0;
	uint64_t freed = 0;

	IOLock * poolLock = __atomic_load_n(&gSurfaceKeptLock, __ATOMIC_ACQUIRE);
	if (poolLock == NULL) {
		return 0;
	}
	if (try_lock) {
		if (!IOLockTryLock(poolLock)) {
			return 0;
		}
	} else {
		IOLockLock(poolLock);
	}
	for (unsigned i = 0; i < SURFACE_KEPT; i++) {
		if (gSurfaceKept[i].memory != NULL && !gSurfaceKept[i].busy) {
			size_t cap = gSurfaceKept[i].memory->getCapacity();
			freed += cap;
			gSurfaceKeptBytes = gSurfaceKeptBytes >= cap ? gSurfaceKeptBytes - cap : 0;
			releaseList[releaseCount++] = gSurfaceKept[i].memory;
			gSurfaceKept[i].memory = NULL;
			gSurfaceKept[i].clear = false;
			gSurfaceKept[i].deferred = false;
		}
	}
	IOLockUnlock(poolLock);
	for (uint32_t i = 0; i < releaseCount; i++) {
		releaseList[i]->release();
	}
	return freed;
}

static void
surfaceMemoryClear(thread_call_param_t unused0 __unused, thread_call_param_t unused1 __unused)
{
	MiniIOSurfaceClearKept(NULL, 0);
}

/* A piece of memory whose physical pages are one run of `bytes` from its first (fb_direct). */
static bool
surfaceContinuous(IOBufferMemoryDescriptor * memory, vm_size_t bytes)
{
	IOByteCount length = 0;

	return memory->getPhysicalSegment(0, &length) != 0 && length >= bytes;
}

/*
 * Memory for a surface: the state page and `bytes` after it, all zeroes. CONTINUOUS asks for one run
 * of physical pages, which only the display's own frames need (MiniIOMobileFramebufferWantsContinuous);
 * a piece kept from an earlier surface is taken only when it is one too, and a request that cannot be
 * met falls back to ordinary pages.
 */
static IOBufferMemoryDescriptor *
surfaceMemory(vm_size_t bytes, bool continuous = false)
{
	IOBufferMemoryDescriptor * memory = NULL;
	bool clear = false;

	if (bytes >= SURFACE_KEEP_FROM && gSurfaceKeptLock != NULL) {
		IOLockLock(gSurfaceKeptLock);
		for (int pass = 0; pass < 2 && memory == NULL; pass++) {
			/* one that is clear already, if there is one */
			for (unsigned i = 0; i < SURFACE_KEPT && memory == NULL; i++) {
				if (gSurfaceKept[i].memory != NULL && !gSurfaceKept[i].busy && (pass == 1 || gSurfaceKept[i].clear) &&
				    gSurfaceKept[i].memory->getCapacity() == bytes &&
				    (!continuous || surfaceContinuous(gSurfaceKept[i].memory, bytes))) {
					memory = gSurfaceKept[i].memory;
					clear = gSurfaceKept[i].clear;
					gSurfaceKept[i].memory = NULL;
					gSurfaceKeptBytes = gSurfaceKeptBytes >= bytes ? gSurfaceKeptBytes - bytes : 0;
				}
			}
		}
		gSurfacesGivenAgain += memory != NULL;
		IOLockUnlock(gSurfaceKeptLock);
		if (memory != NULL && !clear) {
			bzero(memory->getBytesNoCopy(), gSurfaceClear ? bytes : PAGE_SIZE);
			FlushPoC_DcacheRegion((vm_offset_t) memory->getBytesNoCopy(), gSurfaceClear ? bytes : PAGE_SIZE);
		}
	}
	if (memory == NULL && continuous) {
		memory = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task,
		    kIODirectionInOut | kIOMemoryKernelUserShared | kIOMemoryPhysicallyContiguous, bytes,
		    SURFACE_CONTINUOUS_ALIGN);
		if (memory != NULL && !surfaceContinuous(memory, bytes)) {
			memory->release();
			memory = NULL;
		}
		if (memory == NULL) {
			IOLog("MiniIOSurface: no continuous memory for a display surface of %llu bytes\n", (uint64_t) bytes);
		}
		if (memory != NULL) {
			FlushPoC_DcacheRegion((vm_offset_t) memory->getBytesNoCopy(), bytes);
		}
	}
	if (memory == NULL) {
		memory = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, kIODirectionInOut | kIOMemoryKernelUserShared, bytes,
		    PAGE_SIZE);
		if (memory != NULL) {
			FlushPoC_DcacheRegion((vm_offset_t) memory->getBytesNoCopy(), bytes);
		}
	}
	return memory;
}

/*
 * A surface is gone: its memory is kept for the next, if it is big and nobody else has it. When
 * all the places are taken, it takes the place of the piece kept longest: pieces of a size nobody
 * asks for again (a big picture made once) once stayed there for good, and then no frame's memory
 * was kept any more -- each made afresh and freed (2 to 4 ms, and 1 to 2) instead of 0.3 and 0.05.
 */
static void
surfaceMemoryBack(IOBufferMemoryDescriptor * memory)
{
	IOBufferMemoryDescriptor * evicted[SURFACE_KEPT] = { NULL };
	unsigned evictedCount = 0;
	size_t cap = memory->getCapacity();

	if (cap >= SURFACE_KEEP_FROM && memory->getRetainCount() != 1) {
		OSIncrementAtomic(&gSurfacesNotKept[0]);
	}
	if (cap >= SURFACE_KEEP_FROM && cap <= SURFACE_KEPT_MAX_BYTES &&
	    memory->getRetainCount() == 1 && gSurfaceKeptLock != NULL) {
		IOLockLock(gSurfaceKeptLock);
		/* Evict oldest idle entries until both the total byte budget and a slot are available. */
		for (;;) {
			int empty = -1, oldest = -1;
			for (unsigned i = 0; i < SURFACE_KEPT; i++) {
				if (gSurfaceKept[i].memory == NULL) {
					if (empty < 0) {
						empty = (int) i;
					}
				} else if (!gSurfaceKept[i].busy &&
				    (oldest < 0 || gSurfaceKept[i].since < gSurfaceKept[oldest].since)) {
					oldest = (int) i;
				}
			}
			if (empty >= 0 && gSurfaceKeptBytes + cap <= SURFACE_KEPT_MAX_BYTES) {
				gSurfaceKept[empty].memory = memory;
				gSurfaceKept[empty].clear = gSurfaceKept[empty].busy = gSurfaceKept[empty].deferred = false;
				gSurfaceKept[empty].since = mach_absolute_time();
				gSurfaceKeptBytes += cap;
				memory = NULL;
				break;
			}
			if (oldest < 0 || evictedCount >= SURFACE_KEPT) {
				break;
			}
			size_t ecap = gSurfaceKept[oldest].memory->getCapacity();
			evicted[evictedCount++] = gSurfaceKept[oldest].memory;
			gSurfaceKept[oldest].memory = NULL;
			gSurfaceKept[oldest].clear = gSurfaceKept[oldest].deferred = false;
			gSurfaceKeptBytes = gSurfaceKeptBytes >= ecap ? gSurfaceKeptBytes - ecap : 0;
			gSurfacesNotKept[1]++;
		}
		if (memory == NULL) {
			surfaceClearLaterLocked();
		}
		IOLockUnlock(gSurfaceKeptLock);
		for (unsigned i = 0; i < evictedCount; i++) {
			evicted[i]->release();
		}
		if (memory == NULL) {
			return;
		}
	}
	memory->release();
}

/* The window server's frames for the display name the memory they are to come from. */
static bool
surfaceForDisplay(OSDictionary * props)
{
	OSString * region = OSDynamicCast(OSString, props->getObject("IOSurfaceMemoryRegion"));

	return region != NULL && region->isEqualTo("PurpleGfxMem");
}
