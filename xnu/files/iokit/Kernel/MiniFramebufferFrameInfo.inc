/*
 * Frame information for the window server: when each swap reached the panel. iOS 26's QuartzCore
 * (23G90) asks which fields the display reports (selector 74), subscribes to notification type 3
 * (selector 72) and turns fields on (selector 73). Its frame_info_callback puts Presentation_time
 * into the display's shared timing page, and the window server's heartbeat and every process's
 * CADisplayLink take their phase and period from that page. With no fields offered the page stays
 * empty and the heartbeat runs on its own at the mode's 120.0 Hz while the panel refreshes at about
 * 120.56 Hz, so its phase against the panel moves through a whole refresh every two seconds.
 *
 * The time of a refresh comes from INTF's tear-check counter: the panel's TE pulse loads it with
 * TEAR_VSYNC_INIT, it then counts 19.2 MHz / (TEAR_VSYNC count) and the DPU starts a frame, taking
 * a pending CTL_FLUSH, when it passes TEAR_START_POS. Both divide the timebase, so one read gives
 * the pulse to one count (3 us) and does not depend on when the flush was seen to be taken.
 *
 * Times on this interface are continuous time; the framework converts to absolute time.
 * Included by MiniIOMobileFramebuffer.cpp after both of its classes.
 */
#include "MiniFramebufferFramePhase.h"

#define FLIP_INTF_TEAR_INIT     0x294
#define FLIP_INTF_TEAR_THRESH   0x29c
#define FLIP_INTF_TEAR_START    0x2a0
#define FLIP_TEAR_VSYNC_COUNT   0x7ffffu        /* TEAR_VSYNC: timebase ticks a count */
#define FRAME_INFO_LEAD_MAX_US  8000
#define FRAME_INFO_HELD_MAX     3               /* refreshes a swap is held back for at most */
#define FRAME_INFO_NEAR_US      2000            /* about what 832 MHz saves of a frame drawn at 525 */
#define FRAME_INFO_NEAR_MOST    3               /* ... and so many near misses of the last 32 frames are too many */
#define FRAME_INFO_DUE_MARGIN_US 500            /* DPU flush/latch margin before TEAR_START_POS for B4 governor */

/* The names the framework hands on as dictionary keys; a field's index is its bit in selector 73's mask. */
static const char * const gFrameInfoNames[kFBFrameInfoTags] = {
	"Presentation_time", "Requested_presentation", "Last_Fence_or_Event_Time",
};

/*
 * fb_frameinfo=0 offers no fields; at run time kern.annibale.fb_frameinfo=0 only stops the
 * notifications. fb_frameinfo_lead_us: how long before the panel takes a frame the heartbeat falls.
 * A frame that needs longer than a refresh from heartbeat to flush then still makes its refresh.
 * fb_relbuf=1 (default 1, opt-out via fb_relbuf=0 or safe-graphics boot) publishes SupportRelbufInfoCb so
 * 23G90 QuartzCore subscribes to notification type 7 (5 scalars: swap_id, t1 lo/hi, t2 lo/hi).
 */
static uint32_t gFrameInfo = 1, gFrameInfoLeadUs = 5000, gFrameInfoHold = 1;
static uint32_t gFramePhase = 1;
static uint32_t gFBRelbuf = 1, gRelbufPhase = 0;
static uint64_t gFrameInfoSent, gFrameInfoUnsent;
static uint64_t gRelbufSent, gRelbufDropped;
static struct fb_frame_phase fbFramePhase;
static uint64_t fbFrameHoldFirstNext[FRAME_INFO_SWAPS];
static uint64_t fbFrameHoldEntryAt[FRAME_INFO_SWAPS];

/* Active heartbeat lead in Mach absolute ticks; fFrameInfoLock held. */
static uint64_t
frame_info_lead_locked(uint64_t * out_ceiling)
{
	uint32_t lead_us = __atomic_load_n(&gFrameInfoLeadUs, __ATOMIC_RELAXED);
	uint64_t ceiling;

	nanoseconds_to_absolutetime((uint64_t) lead_us * NSEC_PER_USEC, &ceiling);
	if (out_ceiling != NULL) {
		*out_ceiling = ceiling;
	}
	if (__atomic_load_n(&gFramePhase, __ATOMIC_RELAXED) == 0) {
		return ceiling;
	}
	return fb_frame_phase_lead(&fbFramePhase, ceiling);
}

static inline bool
fb_port_valid(mach_port_t port)
{
	return port != MACH_PORT_NULL && port != (mach_port_t) ~(uintptr_t) 0;
}

/* The panel's clock: its last TE pulse and mean period, in timebase ticks; under fFrameInfoLock. */
static struct {
	uint64_t        edge, period;
	uint32_t        start;          /* ticks from the pulse to TEAR_START_POS */
} fbPanel;

/* The last TE pulse before *AT, the time of the reading. False while the counter tells nothing. */
static bool
panel_pulse(uint64_t * at, uint64_t * edge, uint32_t * start)
{
	uint32_t base = FLIP_INTF(flip.intf);
	uint32_t ticks = flip_rd(base + FLIP_INTF_TEAR_VSYNC) & FLIP_TEAR_VSYNC_COUNT;
	uint32_t init = flip_rd(base + FLIP_INTF_TEAR_INIT) & 0xffff;
	uint32_t line = flip_rd(base + FLIP_INTF_TEAR_START) & 0xffff;
	boolean_t enabled = ml_set_interrupts_enabled(FALSE);
	uint32_t count = flip_rd(base + FLIP_INTF_TEAR_COUNT) & 0xffff;

	*at = mach_absolute_time();
	ml_set_interrupts_enabled(enabled);
	if (ticks == 0 || count < init) {
		return false;
	}
	*edge = *at - (uint64_t) (count - init) * ticks;
	*start = line > init ? (line - init) * ticks : 0;
	return true;
}

/*
 * The next moment after now at which the panel takes a flush (0: unknown); keeps the clock. Pulses
 * at most eight refreshes apart correct the period, each by a sixteenth of the difference.
 */
static uint64_t
panel_next_start(void)
{
	uint64_t at, edge, nominal, next;
	uint32_t start;

	if (!panel_pulse(&at, &edge, &start)) {
		return 0;
	}
	nanoseconds_to_absolutetime(NSEC_PER_SEC / refreshHz(), &nominal);
	if (fbPanel.period == 0) {
		fbPanel.period = nominal;
	}
	if (fbPanel.edge != 0 && edge > fbPanel.edge) {
		uint64_t refreshes = (edge - fbPanel.edge + nominal / 2) / nominal;
		int64_t off = refreshes >= 1 && refreshes <= 8 ?
		    (int64_t) ((edge - fbPanel.edge) / refreshes) - (int64_t) fbPanel.period : INT64_MAX;

		if (off < (int64_t) (nominal / 16) && off > -(int64_t) (nominal / 16)) {
			fbPanel.period = (uint64_t) ((int64_t) fbPanel.period + off / 16);
		}
	}
	fbPanel.edge = edge;
	fbPanel.start = start;
	for (next = edge + start; next <= at; next += fbPanel.period) {
	}
	return next;
}

void
IOMobileFramebuffer::frameInfoStart(void)
{
	fFrameInfoLock = IOLockAlloc();
	fb_frame_phase_init(&fbFramePhase);
	memset(fbFrameHoldFirstNext, 0, sizeof(fbFrameHoldFirstNext));
	memset(fbFrameHoldEntryAt, 0, sizeof(fbFrameHoldEntryAt));
	PE_parse_boot_argn("fb_frameinfo", &gFrameInfo, sizeof(gFrameInfo));
	PE_parse_boot_argn("fb_frameinfo_lead_us", &gFrameInfoLeadUs, sizeof(gFrameInfoLeadUs));
	PE_parse_boot_argn("fb_framephase", &gFramePhase, sizeof(gFramePhase));
	PE_parse_boot_argn("fb_relbuf", &gFBRelbuf, sizeof(gFBRelbuf));
	PE_parse_boot_argn("fb_relbuf_phase", &gRelbufPhase, sizeof(gRelbufPhase));
	gFrameInfoLeadUs = MIN(gFrameInfoLeadUs, FRAME_INFO_LEAD_MAX_US);
	gFramePhase = gFramePhase != 0 && !annibale_safe_graphics_boot() ? 1u : 0u;
	gFBRelbuf = gFBRelbuf != 0 && !annibale_safe_graphics_boot() ? 1u : 0u;
	fFrameInfoOffered = gFrameInfo != 0 && flip.ready && fFrameInfoLock != NULL;
	fRelbufOffered = gFBRelbuf != 0 && flip.ready && fFrameInfoLock != NULL;
	if (fFrameInfoOffered) {
		uint32_t base = FLIP_INTF(flip.intf);

		IOLog("MiniIOMobileFramebuffer: frame info: lead %u us; tear check: vsync %08x init %u start %u threshold %08x\n",
		    gFrameInfoLeadUs, flip_rd(base + FLIP_INTF_TEAR_VSYNC), flip_rd(base + FLIP_INTF_TEAR_INIT),
		    flip_rd(base + FLIP_INTF_TEAR_START), flip_rd(base + FLIP_INTF_TEAR_THRESH));
	}
	if (fRelbufOffered) {
		setProperty("SupportRelbufInfoCb", 1, 32);
		IOLog("MiniIOMobileFramebuffer: relbuf info: offered (phase %u)\n", gRelbufPhase);
	}
}

/* A client wants the notifications (or, WANTED false, is going away: none is sent to it after this returns). */
IOReturn
IOMobileFramebuffer::frameInfoClient(IOMobileFramebufferUserClient * client, bool wanted)
{
	IOReturn result = wanted ? kIOReturnNoResources : kIOReturnSuccess;

	if (!fFrameInfoOffered) {
		return kIOReturnSuccess;
	}
	IOLockLock(fFrameInfoLock);
	for (unsigned i = 0; i < FRAME_INFO_CLIENTS; i++) {
		if (fFrameInfoClients[i] == client) {
			fFrameInfoClients[i] = NULL;
		}
		if (wanted && result != kIOReturnSuccess && fFrameInfoClients[i] == NULL) {
			fFrameInfoClients[i] = client;
			result = kIOReturnSuccess;
		}
	}
	IOLockUnlock(fFrameInfoLock);
	return result;
}

IOReturn
IOMobileFramebuffer::relbufInfoClient(IOMobileFramebufferUserClient * client, bool wanted)
{
	IOReturn result = wanted ? kIOReturnNoResources : kIOReturnSuccess;

	if (!fRelbufOffered) {
		return kIOReturnSuccess;
	}
	IOLockLock(fFrameInfoLock);
	for (unsigned i = 0; i < FRAME_INFO_CLIENTS; i++) {
		if (fRelbufClients[i] == client) {
			fRelbufClients[i] = NULL;
		}
		if (wanted && result != kIOReturnSuccess && fRelbufClients[i] == NULL) {
			fRelbufClients[i] = client;
			result = kIOReturnSuccess;
		}
	}
	IOLockUnlock(fFrameInfoLock);
	return result;
}

/* SwapEnd: when the client meant SWAP to be seen (IOMobileFramebufferSwapSetTimestamp type 1; 0: it did not say). */
void
IOMobileFramebuffer::frameInfoRequested(uint32_t swap, uint64_t requested)
{
	if (!fFrameInfoOffered && !fRelbufOffered) {
		return;
	}
	struct FrameInfo * info = &fFrameInfo[swap % FRAME_INFO_SWAPS];

	IOLockLock(fFrameInfoLock);
	info->swap = swap;
	info->requested = requested;
	info->ready = info->taken = 0;
	fbFrameHoldFirstNext[swap % FRAME_INFO_SWAPS] = 0;
	fbFrameHoldEntryAt[swap % FRAME_INFO_SWAPS] = 0;
	IOLockUnlock(fFrameInfoLock);
}

/*
 * SWAP is ready for the panel. With surfaces to spare the window server draws two refreshes ahead and
 * says when it means the swap to be seen; one that is done early waits here for its turn. Shown at once
 * it would be a refresh ahead of its place, and the next one, no quicker than usual, would leave a
 * refresh without a new frame. The times asked for are on the clock frameInfoDone() reports, the
 * panel's less the lead; and because of the lead a frame is due one refresh before the time asked for.
 */
void
IOMobileFramebuffer::frameInfoHold(uint32_t swap)
{
	struct FrameInfo * info = &fFrameInfo[swap % FRAME_INFO_SWAPS];
	uint64_t entry_at, next, first_next, wanted, lead, latch, until = 0;

	if (!fFrameInfoOffered || gFrameInfo == 0 || gFrameInfoHold == 0) {
		return;
	}
	entry_at = mach_absolute_time();
	IOLockLock(fFrameInfoLock);
	lead = frame_info_lead_locked(NULL);
	next = first_next = panel_next_start();
	if (next != 0 && info->swap == swap && info->requested != 0) {
		wanted = continuoustime_to_absolutetime(info->requested) + lead;
		for (unsigned i = 0; i < FRAME_INFO_HELD_MAX && next + fbPanel.period * 3 / 2 < wanted; i++) {
			until = next;
			next += fbPanel.period;
		}
		if (until != 0) {
			fbFrameHoldFirstNext[swap % FRAME_INFO_SWAPS] = first_next;
			fbFrameHoldEntryAt[swap % FRAME_INFO_SWAPS] = entry_at;
		}
	}
	IOLockUnlock(fFrameInfoLock);
	if (until != 0) {
		nanoseconds_to_absolutetime(FLIP_LATCH_US * NSEC_PER_USEC, &latch);
		clock_delay_until(until + latch);
	}
}

extern "C" void adreno8_speed_hurry(void);
extern "C" void adreno8_speed_frame(uint64_t since, uint64_t done, uint64_t due, uint64_t period);

/*
 * A frame whose GPU work ended at READY is taken by the refresh at TAKEN. In a run of frames, one that leaves
 * refreshes without a new picture and was ready less than FRAME_INFO_NEAR_US after the one it missed would have
 * made it on a faster GPU. One that was drawn late by its program would not, and neither a pause nor a frame
 * that was meant for this refresh (WANTED, as in frameInfoHold(); 0: not said) is a miss. fFrameInfoLock is held.
 */
static void
frame_near_miss(uint64_t ready, uint64_t taken, uint64_t wanted)
{
	static uint64_t last;
	static uint32_t history;
	uint64_t apart = taken - last, near, missed = taken - fbPanel.period;

	if (taken == 0 || fbPanel.period == 0 || taken == last) {
		return;
	}
	last = taken;
	if (apart > fbPanel.period * 9 / 2) {
		history = 0;
		return;
	}
	nanoseconds_to_absolutetime(FRAME_INFO_NEAR_US * NSEC_PER_USEC, &near);
	history = history << 1 | (apart > fbPanel.period * 3 / 2 && (wanted == 0 || taken + fbPanel.period / 2 > wanted) &&
	    ready != 0 && ready + near / 2 > missed && ready < missed + near);
	if (__builtin_popcount(history) >= FRAME_INFO_NEAR_MOST) {
		history = 0;
		adreno8_speed_hurry();
	}
}

/* SWAP's flush has just been written, its GPU work having ended at READY: the refresh that will take it. */
void
IOMobileFramebuffer::frameInfoFlushed(uint32_t swap, uint64_t ready, uint64_t since)
{
	struct FrameInfo * info = &fFrameInfo[swap % FRAME_INFO_SWAPS];
	uint64_t lead, frame_due = 0, frame_period = 0;

	if (!fFrameInfoOffered) {
		return;
	}
	IOLockLock(fFrameInfoLock);
	if (info->swap == swap) {
		uint64_t ceiling_lead = 0;
		info->ready = ready;
		flip.due = info->taken = panel_next_start();
		lead = frame_info_lead_locked(&ceiling_lead);
		uint64_t wanted = info->requested != 0 ? continuoustime_to_absolutetime(info->requested) + lead : 0;
		frame_near_miss(ready, info->taken, wanted);
		uint64_t raw_due = wanted != 0 ? wanted : info->taken;
		uint64_t margin;
		nanoseconds_to_absolutetime((uint64_t) FRAME_INFO_DUE_MARGIN_US * NSEC_PER_USEC, &margin);
		frame_due = raw_due > margin ? raw_due - margin : raw_due;
		frame_period = fbPanel.period;
		if (__atomic_load_n(&gFramePhase, __ATOMIC_RELAXED) != 0 &&
		    info->taken != 0 && fbPanel.period != 0 && ceiling_lead != 0) {
			unsigned slot = swap % FRAME_INFO_SWAPS;
			uint64_t hold_first = fbFrameHoldFirstNext[slot];
			uint64_t hold_entry = fbFrameHoldEntryAt[slot];
			uint64_t flush_at = mach_absolute_time();
			uint64_t finish_t = (hold_first != 0 && hold_entry != 0) ?
			    (ready > hold_entry ? ready : hold_entry) :
			    (ready > flush_at ? ready : flush_at);
			uint64_t latch_due = info->taken;
			if (wanted != 0 && wanted + fbPanel.period / 2 < info->taken) {
				latch_due = wanted;
			} else if (hold_first != 0 && hold_first < info->taken) {
				latch_due = hold_first;
			}
			uint64_t phase_due = latch_due > margin ? latch_due - margin : latch_due;
			bool phase_valid = ready != 0;
			int64_t slack = 0;
			if (phase_valid) {
				if (phase_due >= finish_t) {
					uint64_t diff = phase_due - finish_t;
					slack = diff <= (uint64_t) INT64_MAX ? (int64_t) diff : INT64_MAX;
				} else {
					uint64_t diff = finish_t - phase_due;
					slack = diff <= (uint64_t) INT64_MAX ? -(int64_t) diff : INT64_MIN;
				}
			}
			fb_frame_phase_observe(&fbFramePhase, info->taken, fbPanel.period, ceiling_lead, slack, phase_valid);
		}
	}
	IOLockUnlock(fFrameInfoLock);
	if (since != 0 && ready > since && frame_due != 0 && frame_period != 0) {
		adreno8_speed_frame(since, ready, frame_due, frame_period);
	}
}

/*
 * SWAP has been taken by the panel, or never will be: it changed nothing or was given up. The window
 * server keeps a record of every swap until it hears of it, so one that is not shown is reported as
 * well, at the refresh that is on the panel now. Type 7 (RelbufInfo) shares the same swap completion
 * boundary so each swap fires at most once across both notification types.
 */
void
IOMobileFramebuffer::frameInfoDone(uint32_t swap, uint64_t ready, uint64_t latched)
{
	struct FrameInfo * info = &fFrameInfo[swap % FRAME_INFO_SWAPS];
	IOMobileFramebufferUserClient * fi_clients[FRAME_INFO_CLIENTS];
	IOMobileFramebufferUserClient * rb_clients[FRAME_INFO_CLIENTS];
	unsigned fi_count = 0, rb_count = 0;
	uint64_t now, lead, shown = 0, values[kFBFrameInfoTags];
	uint64_t t1_cont = 0, t2_cont = 0;

	if (!fFrameInfoOffered && !fRelbufOffered) {
		return;
	}
	IOLockLock(fFrameInfoLock);
	if (info->swap != swap) {
		IOLockUnlock(fFrameInfoLock);
		return;
	}
	bool want_fi = fFrameInfoOffered && __atomic_load_n(&gFrameInfo, __ATOMIC_RELAXED) != 0;
	bool want_rb = fRelbufOffered && __atomic_load_n(&gFBRelbuf, __ATOMIC_RELAXED) != 0;
	uint32_t rb_phase = __atomic_load_n(&gRelbufPhase, __ATOMIC_RELAXED);
	if (!want_fi && !want_rb) {
		info->swap = 0;
		IOLockUnlock(fFrameInfoLock);
		return;
	}
	now = mach_absolute_time();
	if (want_fi || (want_rb && rb_phase != 0)) {
		if (info->taken == 0) {
			info->ready = ready;
			info->taken = panel_next_start();
		}
		lead = frame_info_lead_locked(NULL);
		/* (without the panel's clock there is only the time at which the flush was seen to be taken) */
		shown = info->taken != 0 ? (info->taken > lead ? info->taken - lead : 0) : now;
		if (fbPanel.period != 0) {
			while (shown > now) {
				if (shown <= fbPanel.period) {
					shown = 0;
					break;
				}
				shown -= fbPanel.period;
			}
		} else if (shown > now) {
			shown = now;
		}
	}
	if (want_fi) {
		values[kFBFrameInfoPresented] = absolutetime_to_continuoustime(shown);
		values[kFBFrameInfoRequested] = info->requested != 0 ? info->requested : values[kFBFrameInfoPresented];
		values[kFBFrameInfoFence] = info->ready != 0 ? absolutetime_to_continuoustime(info->ready) : values[kFBFrameInfoPresented];
		for (unsigned i = 0; i < FRAME_INFO_CLIENTS; i++) {
			if (fFrameInfoClients[i] != NULL) {
				fFrameInfoClients[i]->retain();
				fi_clients[fi_count++] = fFrameInfoClients[i];
			}
		}
		if (gTouchLat) {
			annibale_tl("tl: fi %u taken %llu shown %llu requested %llu pulse %llu period %llu at %llu\n", swap,
			    micros(info->taken), micros(shown), micros(info->requested), micros(fbPanel.edge),
			    micros(fbPanel.period * 1000), micros(now));
		}
	}
	if (want_rb) {
		uint64_t t2_abs = now;
		uint64_t t1_abs = (rb_phase != 0 && shown != 0) ? shown : (latched != 0 ? latched : t2_abs);
		if (t1_abs > t2_abs) {
			t1_abs = t2_abs;
		}
		t1_cont = absolutetime_to_continuoustime(t1_abs);
		t2_cont = absolutetime_to_continuoustime(t2_abs);
		for (unsigned i = 0; i < FRAME_INFO_CLIENTS; i++) {
			if (fRelbufClients[i] != NULL) {
				fRelbufClients[i]->retain();
				rb_clients[rb_count++] = fRelbufClients[i];
			}
		}
	}
	info->swap = 0;
	IOLockUnlock(fFrameInfoLock);

	/* Deliver outside fFrameInfoLock so IPC sends never nest fFrameInfoLock -> fLock or stall SwapEnd. */
	for (unsigned i = 0; i < fi_count; i++) {
		fi_clients[i]->frameInfo(swap, values);
		fi_clients[i]->release();
	}
	for (unsigned i = 0; i < rb_count; i++) {
		rb_clients[i]->relbufInfo(swap, t1_cont, t2_cont);
		rb_clients[i]->release();
	}
}

/* Delivered outside fFrameInfoLock with a retained client and a copied mqueue send right. */
void
IOMobileFramebufferUserClient::frameInfo(uint32_t swap, const uint64_t values[kFBFrameInfoTags])
{
	OSAsyncReference64 ref;
	io_user_reference_t args[2 + 2 * kFBFrameInfoTags];
	mach_port_t port = MACH_PORT_NULL;
	uint32_t mask = 0, count = 2;

	IOLockLock(fLock);
	if (!fClosed && fCallbacks[kFBNotifyFrameInfo] != 0 && fb_port_valid(fPorts[kFBNotifyFrameInfo]) && fFrameInfoMask != 0) {
		port = ipc_port_copy_send_mqueue(fPorts[kFBNotifyFrameInfo]);
		if (fb_port_valid(port)) {
			mask = fFrameInfoMask;
			setAsyncReference64(ref, port, fCallbacks[kFBNotifyFrameInfo],
			    fRefcons[kFBNotifyFrameInfo], fTask);
		}
	}
	IOLockUnlock(fLock);
	if (!fb_port_valid(port)) {
		return;
	}
	args[0] = mask | kFBFrameInfoSplit;
	args[1] = swap;
	for (unsigned tag = 0; tag < kFBFrameInfoTags; tag++) {
		if (mask & (1u << tag)) {
			args[count++] = (uint32_t) values[tag];
			args[count++] = values[tag] >> 32;
		}
	}
	bool sent = sendAsyncResult64WithOptions(ref, kIOReturnSuccess, args, count,
	    kIOUserNotifyOptionCanDrop) == kIOReturnSuccess;
	ipc_port_release_send(port);
	__atomic_fetch_add(sent ? &gFrameInfoSent : &gFrameInfoUnsent, 1, __ATOMIC_RELAXED);
}

/*
 * Notification type 7 (_IOMobileFramebufferRelbufInfo, 23G90 0x229494aec): strictly 5 scalars,
 * with upper 32 bits of args[1..4] cleared because the user-space trampoline merges halves via
 * `orr x21, x8, x9, lsl #32` and `orr x22, x10, x8, lsl #32`. Holds a copied mqueue send right
 * across the unlocked send so a concurrent registerNotificationPort() cannot free the port.
 */
void
IOMobileFramebufferUserClient::relbufInfo(uint32_t swap, uint64_t t1, uint64_t t2)
{
	OSAsyncReference64 ref;
	io_user_reference_t args[5];
	mach_port_t port = MACH_PORT_NULL;

	IOLockLock(fLock);
	if (!fClosed && fCallbacks[kFBNotifyRelbufInfo] != 0 && fb_port_valid(fPorts[kFBNotifyRelbufInfo])) {
		port = ipc_port_copy_send_mqueue(fPorts[kFBNotifyRelbufInfo]);
		if (fb_port_valid(port)) {
			setAsyncReference64(ref, port, fCallbacks[kFBNotifyRelbufInfo],
			    fRefcons[kFBNotifyRelbufInfo], fTask);
		}
	}
	IOLockUnlock(fLock);
	if (!fb_port_valid(port)) {
		return;
	}
	args[0] = (uint32_t) swap;
	args[1] = (uint32_t) t1;
	args[2] = (uint32_t) (t1 >> 32);
	args[3] = (uint32_t) t2;
	args[4] = (uint32_t) (t2 >> 32);
	bool sent = sendAsyncResult64WithOptions(ref, kIOReturnSuccess, args, 5,
	    kIOUserNotifyOptionCanDrop) == kIOReturnSuccess;
	ipc_port_release_send(port);
	__atomic_fetch_add(sent ? &gRelbufSent : &gRelbufDropped, 1, __ATOMIC_RELAXED);
}

#ifdef SYSCTL_PROC
SYSCTL_DECL(_kern_annibale);

static int
fb_framephase_control SYSCTL_HANDLER_ARGS
{
	int value = (int) __atomic_load_n(&gFramePhase, __ATOMIC_RELAXED);
	int changed = 0;
	int error = sysctl_io_number(req, value, sizeof(value), &value, &changed);

	if (error != 0 || !changed) {
		return error;
	}
	if (gFBInstance == NULL || !gFBInstance->fFrameInfoOffered || gFBInstance->fFrameInfoLock == NULL) {
		return ENOTSUP;
	}
	if (value < 0 || value > 1) {
		return EINVAL;
	}
	IOLockLock(gFBInstance->fFrameInfoLock);
	__atomic_store_n(&gFramePhase, (uint32_t) value, __ATOMIC_RELAXED);
	fb_frame_phase_reset(&fbFramePhase);
	IOLockUnlock(gFBInstance->fFrameInfoLock);
	return 0;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, fb_framephase, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, fb_framephase_control, "I", "Opt-in adaptive FramePhase heartbeat lead (0=static, 1=adaptive)");

static int
fb_framephase_state SYSCTL_HANDLER_ARGS
{
	IOMobileFramebuffer * owner = gFBInstance;
	char text[192];
	uint64_t eff_ticks = 0, ceil_ticks = 0, period_ticks = 0;
	uint32_t active = 0, adj = 0, resets = 0, enabled = __atomic_load_n(&gFramePhase, __ATOMIC_RELAXED);

	if (owner != NULL && owner->fFrameInfoOffered && owner->fFrameInfoLock != NULL) {
		IOLockLock(owner->fFrameInfoLock);
		eff_ticks = frame_info_lead_locked(&ceil_ticks);
		period_ticks = fbPanel.period;
		active = fbFramePhase.active ? 1u : 0u;
		adj = fbFramePhase.adjustments;
		resets = fbFramePhase.resets;
		IOLockUnlock(owner->fFrameInfoLock);
	}
	int n = snprintf(text, sizeof(text),
	    "enabled=%u active=%u eff_lead_us=%llu ceil_us=%llu period_us=%llu adj=%u resets=%u",
	    enabled, active, (unsigned long long) micros(eff_ticks),
	    (unsigned long long) micros(ceil_ticks), (unsigned long long) micros(period_ticks),
	    adj, resets);
	return n < 0 || (size_t) n >= sizeof(text) ? EOVERFLOW : SYSCTL_OUT(req, text, (size_t) n + 1);
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, fb_framephase_state, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, fb_framephase_state, "A", "Adaptive FramePhase lead state and adjustment counters");
#endif /* SYSCTL_PROC */
