/*
 * How fast frames are asked for and how they reach the panel: the refresh rate CoreAnimation is told
 * (fb_ca_hz), the priority of the threads that put frames on the panel (fb_pri), and the presenter
 * loop with its second, filtered drawing of a frame that stands still (fb_filter=2). Included by
 * MiniIOMobileFramebuffer.cpp after setNumber(). Boot arguments override the defaults below.
 */

/*
 * Boot-arg fb_ca_hz=N (24 to 480): publish IOMFBDisplayRefresh, the refresh interval the window server
 * clocks its frames by (QuartzCore's displayMinRefreshInterval; 23G90's QuartzCore has the same keys).
 * Without it CoreAnimation takes the built-in panel for a fixed 60 Hz one whatever TimingElements say.
 * The three intervals are in 2^-32 s (32.32 fixed point), and only displayRefreshStepMachTime is in
 * mach_absolute_time ticks: given ticks, CoreAnimation on 16.5 took a 120 Hz panel for a 26844 Hz one
 * (oosexgang/hakios-xnu-kernel 0dedaec). The refreshes this driver paces itself by still come at fb_hz.
 *
 * MobileGestalt's adaptive refresh (GdXjx1ixZYvN9Gg8iSf68A, "supports-apt" of the disp0 node) stays
 * unanswered: CoreAnimation would then scroll at 80 Hz, which this panel can only show as one refresh and
 * two in turn (docs/analysis/2026-12-22-display-clock-and-scroll-power.md, section 17).
 */
static TUNABLE(uint32_t, gCARefreshHz, "fb_ca_hz", 0);

static void
publish_refresh(IOService * fb)
{
	uint32_t told = gCARefreshHz;
	uint64_t interval, ticks;
	OSDictionary * refresh;

	if (told < 24 || told > 480) {
		return;
	}
	refresh = OSDictionary::withCapacity(4);
	if (refresh == NULL) {
		return;
	}
	interval = (1ULL << 32) / told;                 /* below 2^32 for every allowed rate: setNumber() is 32-bit */
	nanoseconds_to_absolutetime(NSEC_PER_SEC / told, &ticks);
	setNumber(refresh, "displayMinRefreshInterval", interval);
	setNumber(refresh, "displayMaxRefreshInterval", interval);
	setNumber(refresh, "displayRefreshStep", interval);
	setNumber(refresh, "displayRefreshStepMachTime", ticks);
	fb->setProperty("IOMFBDisplayRefresh", refresh);
	refresh->release();
	IOLog("MiniIOMobileFramebuffer: IOMFBDisplayRefresh: %u Hz (frames paced at %u: fb_hz), an interval of %llu "
	    "(2^-32 s), %llu ticks\n", told, refreshHz(), interval, ticks);
}

/*
 * Boot-arg fb_pri=N (1 to 95): scheduling priority of the presenter and helpers. The default is
 * 92; zero selects the kernel default. On the SM7325 phone at kernel default these threads lost the
 * processors to the window server's real-time threads under load, and one frame in ten took 10.9 ms to
 * put on the panel against 3.6 as a rule (oosexgang/hakios-xnu-kernel cd8fdbb, which uses 92,
 * BASEPRI_PREEMPT).
 */
static TUNABLE(uint32_t, gThreadPriority, "fb_pri", 92);
extern "C" kern_return_t kernel_thread_start_priority(thread_continue_t continuation, void * parameter, integer_t priority,
    thread_t * new_thread);

static kern_return_t
panel_thread_start(thread_continue_t continuation, void * parameter, thread_t * thread)
{
	if (gThreadPriority >= 1 && gThreadPriority <= 95) {
		return kernel_thread_start_priority(continuation, parameter, (integer_t) gThreadPriority, thread);
	}
	return kernel_thread_start(continuation, parameter, thread);
}

/*
 * Until the GPU is done with a surface, using the remainder of the swap's SWAP_GPU_MS.
 * Check the earlier frame's latch too; the window server may be waiting on that surface.
 */
bool
IOMobileFramebuffer::waitDrawn(MiniIOSurface * surface, uint64_t began)
{
	uint64_t limit;
	nanoseconds_to_absolutetime(SWAP_GPU_MS * NSEC_PER_MSEC, &limit);

	/* The latch watchdog and the final fence wait share one budget. Neither
	 * a delayed flip nor a transition to !pending starts a new timeout. */
	for (;;) {
		bool pending = flip.pending;
		uint64_t look = pending ? flip_look_again() : 0;
		uint64_t now = mach_absolute_time(), elapsed = now - began;
		if (elapsed >= limit) {
			return MiniIOSurfaceDrawn(surface, 0); /* poll once, no more waiting */
		}
		uint64_t slice = limit - elapsed;
		if (pending && (look <= now || look - now < slice)) {
			slice = look <= now ? 1 : look - now;
		}
		uint64_t ns;
		absolutetime_to_nanoseconds(slice, &ns);
		uint64_t ms = (ns + NSEC_PER_MSEC - 1) / NSEC_PER_MSEC;
		if (MiniIOSurfaceDrawn(surface, ms ? ms : 1)) {
			return true;
		}
		if (!pending || MiniIOSurfaceGPUStopped()) {
			return false;
		}
		flipWatchdog();
	}
}

/* fb_direct: the panel reads the swap's surface where it lies, and no processor touches a pixel of it. */
bool
IOMobileFramebuffer::showDirect(const uint8_t * swap, MiniIOSurface ** surfaces,
    uint64_t began, uint64_t ready, uint64_t copy_began)
{
	int32_t src[4], dst[4];

	if (gFbDirect == 0 || surfaces[0] == NULL || fDiff) {
		return false;
	}
	unsigned main = fSingleLayer ? 0 : 1;
	if (!fSingleLayer && (gFbPlanes != 1 || gFbDirect != 1 || !surfaces[1] ||
	    swapWord(swap, SWAP_SURFACE(2)) || swapWord(swap, SWAP_SURFACE(3)) ||
	    !swapWord(swap, SWAP_ENABLED(0)) || !swapWord(swap, SWAP_ENABLED(1)))) {
		return false;
	}
	memcpy(src, swap + SWAP_SOURCE(main), sizeof(src));
	memcpy(dst, swap + SWAP_DEST(main), sizeof(dst));
	if (!fbd_eligible(surfaces[main], src, dst, fWidth, fHeight, NULL, NULL)) {
		return false;
	}
	if (fOverlay.enabled) {
		if (!fOverlay.prepared || fbd.hudFailed ||
		    !fbd_ensure_ready(fWidth, fHeight, fPanelWidth, fPanelHeight) ||
		    !overlaySyncDirect(false)) {
			return false;
		}
	} else if (fbd.hud) {
		fbd_hud_unstage_guarded();
	}
	uint32_t swap_id = swapWord(swap, SWAP_ID);

	frameInfoHold(swap_id);
	if (!fSingleLayer) {
		memcpy(src, swap + SWAP_SOURCE(0), sizeof(src));
		memcpy(dst, swap + SWAP_DEST(0), sizeof(dst));
		if (!fbd_ensure_ready(fWidth, fHeight, fPanelWidth, fPanelHeight) ||
		    !fbd_planes_show(surfaces[0], surfaces[1], src, dst, swap_id, swapWord(swap, SWAP_LAYERS_SET))) {
			return false;
		}
	} else if (!fbd_show(surfaces[0], src, dst, fWidth, fHeight, fPanelWidth, fPanelHeight, swap_id)) {
		return false;
	}
	if (fOverlay.enabled) {
		overlayRecordDirect(swap_id, began, ready, copy_began);
	}
	if (!fGraphics) {
		fGraphics = true;
		PE_initialize_console(NULL, kPEGraphicsMode);
	}
	islandMask(&fIsland, fPanelWidth, fPanelHeight);
	fRowHashRows = 0;                       /* the splash buffers are behind: a frame drawn there is drawn whole */
	fAllChangedSeq = ++fRowSeq;
	return true;
}

/*
 * SWAP is on the panel (SHOWN: it is what the panel has now, and every swap before it is past) or
 * never will be. Whoever waits for one looks again.
 */
void
IOMobileFramebuffer::swapEnded(uint32_t swap, bool shown)
{
	IOLockLock(fSwapLock);
	for (unsigned i = 0; i < fInFlightCount; i++) {
		if (fInFlight[i] == swap) {
			unsigned first = shown ? 0 : i;

			fInFlightCount -= i + 1 - first;
			memmove(&fInFlight[first], &fInFlight[i + 1], (fInFlightCount - first) * sizeof(fInFlight[0]));
			break;
		}
	}
	if (shown) {
		fOnGlass = swap;
		fOnGlassUI = fbd.under.uiSwap;
	}
	IOLockWakeup(fSwapLock, &fInFlightCount, false);
	IOLockUnlock(fSwapLock);
}

/*
 * SwapWait. CoreAnimation has three surfaces for the display and asks here which of them it may draw
 * into (23G90 QuartzCore 0x183f747d8, 0x183f5631c). SWAP and FLAGS say what to wait for:
 *   SWAP_WAIT_SHOWN   SWAP is on the panel: the surface of the swap before it is free
 *   neither bit       SWAP has been on the panel and gone again: its own surface is free
 *   SWAP_WAIT_ALL     no swap is on its way any more (SWAP is 0)
 * With SWAP_WAIT_POLL it answers at once, kIOReturnBusy while the answer is no; without, a swap that the
 * panel never takes ends the wait after SWAP_HELD_MS. One nobody handed over is not waited for.
 */
IOReturn
IOMobileFramebuffer::swapWait(uint32_t swap, uint32_t flags)
{
	AbsoluteTime deadline;
	IOReturn result = kIOReturnSuccess;

	clock_interval_to_deadline(SWAP_HELD_MS, kMillisecondScale, &deadline);
	IOLockLock(fSwapLock);
	for (;;) {
		/* SwapWait governs the window server's UI buffers. A video-only update
		 * keeps the old UI busy. Reusing a detached video must not pin its old UI. */
		bool busy = (flags & SWAP_WAIT_ALL) ? fInFlightCount != 0 : !(flags & SWAP_WAIT_SHOWN) &&
		    (swap == fOnGlass || (swap && swap == fOnGlassUI));

		for (unsigned i = 0; i < fInFlightCount && !busy; i++) {
			busy = fInFlight[i] == swap;
		}
		if (!busy) {
			break;
		}
		if (flags & SWAP_WAIT_POLL) {
			result = kIOReturnBusy;
			break;
		}
		if (IOLockSleepDeadline(fSwapLock, &fInFlightCount, deadline, THREAD_UNINT) == THREAD_TIMED_OUT) {
			result = kIOReturnTimeout;
			break;
		}
	}
	IOLockUnlock(fSwapLock);
	return result;
}

/*
 * fb_filter=2: nearest neighbour while frames come, and the frame on the panel drawn again bilinear once
 * no other has come for SETTLE_MS, so what stands still on the screen is the filtered picture. During a
 * page swipe every row changes and fb_rows saves nothing: scaling took 5.4 ms a frame bilinear
 * (kernel-12377-cmd38-bo14). The frame's surfaces stay held until it is settled or replaced; the settle
 * is skipped when a swap is already waiting, but one that arrives while it draws can find the surface
 * being drawn into by CoreAnimation again, for the length of that one drawing.
 */
#define SETTLE_MS       40
#define FAST_FRAMES     2

static unsigned fFastFrames = 0;
static bool fFilterFrame = false;
static uint32_t fStatSettleReused = 0;
static uint32_t shownDrawn[SWAP_LAYERS] = { 0 };
static uint64_t lastFrame = 0;

void
IOMobileFramebuffer::presenterMain(void * self, wait_result_t result __unused)
{
	((IOMobileFramebuffer *) self)->presenter();
}

static void
drop_surfaces(MiniIOSurface ** surfaces)
{
	for (unsigned layer = 0; layer < SWAP_LAYERS; layer++) {
		if (surfaces[layer] != NULL) {
			MiniIOSurfaceDrop(surfaces[layer]);
			surfaces[layer] = NULL;
		}
	}
}

void
IOMobileFramebuffer::presenter(void)
{
	static uint8_t swap[SWAP_SIZE];         /* (one thread) */
	MiniIOSurface * surfaces[SWAP_LAYERS] = { NULL };
	bool unsettled = false;                 /* the panel shows rows drawn nearest neighbour; `surfaces` are the last frame's */
	AbsoluteTime deadline = 0;
	uint64_t settleTicks;

	nanoseconds_to_absolutetime(SETTLE_MS * NSEC_PER_MSEC, &settleTicks);

	for (;;) {
		IOLockLock(fSwapLock);
		while (fSwapsWaiting == 0) {
			if (!unsettled) {
				uint64_t mirror = flip.pending ? 0 : fbd_mirror_due();
				uint64_t still = flip.pending ? 0 : still_due(lastFrame);
				uint64_t due = mirror == 0 || (still != 0 && still < mirror) ? still : mirror;

				if (due != 0) {
					if (IOLockSleepDeadline(fSwapLock, fSwap, due, THREAD_UNINT) == THREAD_TIMED_OUT &&
					    fSwapsWaiting == 0) {
						IOLockUnlock(fSwapLock);
						IOLockLock(fLock);
						if (due == still) {
							still_step();
						} else {
							fbd_mirror(&fSwapsWaiting);
						}
						IOLockUnlock(fLock);
						IOLockLock(fSwapLock);
					}
				} else if (!flip.pending) {
					IOLockSleep(fSwapLock, fSwap, THREAD_UNINT);
				} else {
					/* A flip out and nothing queued: the latch would otherwise go unlooked at
					 * until a swap came -- which is what everything else may be waiting for.
					 * (This thread alone writes flip.pending, so no lock for the condition.) */
					if (IOLockSleepDeadline(fSwapLock, fSwap, flip_look_again(), THREAD_UNINT) == THREAD_TIMED_OUT &&
					    fSwapsWaiting == 0) {
						IOLockUnlock(fSwapLock);
						flipWatchdog();
						IOLockLock(fSwapLock);
					}
				}
			} else if (IOLockSleepDeadline(fSwapLock, fSwap, deadline, THREAD_UNINT) == THREAD_TIMED_OUT &&
			    fSwapsWaiting == 0) {
				IOLockUnlock(fSwapLock);
				bool reused = false;
				for (unsigned layer = 0; layer < SWAP_LAYERS; layer++) {
					reused = reused || (surfaces[layer] != NULL && surfaces[layer]->drawn != shownDrawn[layer]);
				}
				if (reused) {
					fStatSettleReused++;
				} else {
					settle(swap, surfaces);
				}
				drop_surfaces(surfaces);
				unsettled = false;
				IOLockLock(fSwapLock);
			}
		}
		drop_surfaces(surfaces);                /* the frame before, settled or not, is done with */
		memcpy(swap, fSwap[fSwapFirst], SWAP_SIZE);
		memcpy(surfaces, fSwapSurfaces[fSwapFirst], sizeof(surfaces));
		IOLockUnlock(fSwapLock);
		{
			uint64_t now = mach_absolute_time();

			fFastFrames = (lastFrame != 0 && now - lastFrame <= settleTicks) ? fFastFrames + 1 : 0;
			fFilterFrame = fFastFrames < FAST_FRAMES;
			for (unsigned layer = 0; layer < SWAP_LAYERS; layer++) {
				shownDrawn[layer] = surfaces[layer] != NULL ? surfaces[layer]->drawn : 0;
			}
			fDrewNearest = false;
			still_frame(lastFrame);
			still_note_flip_fast();
			if (show(swap, surfaces)) {
				lastFrame = mach_absolute_time();
				/* An unchanged frame may still have nearest-neighbour rows. */
				unsettled = gFilter == 2 && !fFilterFrame && !fbd_active() && (unsettled || fDrewNearest);
			} else {
				/* The previous references are gone. Never redraw a dropped swap at idle. */
				unsettled = false;
			}
		}
		if (unsettled) {
			clock_interval_to_deadline(SETTLE_MS, kMillisecondScale, &deadline);
		} else {
			drop_surfaces(surfaces);
		}
		/* Idle pool work yields both to a new swap and to this frame's latch. */
		MiniIOSurfaceClearKept(&fSwapsWaiting, flip.pending ? flip.due : 0);
	}
}


/*
 * The frame on the panel once more, filtered: the same layers from the same surfaces, every row (the row
 * hashes would find nothing changed), nothing waited for or counted as a frame.
 */
void
IOMobileFramebuffer::settle(const uint8_t * swap, MiniIOSurface ** surfaces)
{
	uint64_t began = mach_absolute_time(), bandRows = fStatBandRows;
	int32_t rowsFrom = fStatRowsFrom, rowsTo = fStatRowsTo;

	if (!fGraphics) {
		return;
	}
	IOLockLock(fLock);
	uint8_t * target = flip_target(fBase);
	if (target == NULL) {
		IOLockUnlock(fLock);
		return;
	}
	fBase = target;
	fSettling = true;
	fRowHashRows = 0;
	fIslandFresh = false;
	for (unsigned layer = 0; layer < SWAP_LAYERS; layer++) {
		MiniIOSurface * s = surfaces[layer];
		int32_t src[4], dst[4];

		if (s == NULL || s->info.bytesPerElement != 4 || s->info.planeCount != 0) {
			continue;
		}
		memcpy(src, swap + SWAP_SOURCE(layer), sizeof(src));
		memcpy(dst, swap + SWAP_DEST(layer), sizeof(dst));
		drawLayer(s, src, dst);
	}
	if (fIslandFresh) {
		islandPanel();
	}
	flip_present(0);                    /* the same swap filtered again: no new frame in the timeline */
	fSettling = false;
	fStatBandRows = bandRows;
	fStatRowsFrom = rowsFrom;
	fStatRowsTo = rowsTo;
	fStatSettled++;
	fStatSettleTime += mach_absolute_time() - began;
	IOLockUnlock(fLock);
}
