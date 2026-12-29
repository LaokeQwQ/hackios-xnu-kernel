/*
 * Exclusive xHCI 1.x controller, one directly attached full-speed UAC1 DAC.
 * See annibale_usb_xhci.h for the board handoff and DMA lifetime contract.
 * No polling before a board owner grants this worker an exclusive lease.
 * MMIO and all callbacks including completion delivery run on this worker.
 */
#include "annibale_usb_xhci.h"
#include "annibale_usb_host.h"
#include "annibale_usb_route.h"
#include "annibale_dwc3_recover.h"
#include "annibale_usb_xhci_regs.inc"
#include "annibale_usb_xhci_control.inc"

static bool
x_start(void *ctx)
{
	(void)ctx;
	return x_run();
}

static void
x_stop(void *ctx)
{
	(void)ctx;
	/* x_shutdown() resets the controller before closing the host. */
}

static uint32_t
x_speed(void *ctx)
{
	(void)ctx;
	return x.running && !x.fault && x_port_live() ? 12000000u : 0;
}

/* Fixed offsets into the USB-private mapping. The host allocates all
 * playback buffers before reserve and returns them in reverse order. */
static bool
x_alloc(void *ctx, size_t bytes, size_t alignment, void **va, uint64_t *dma)
{
	(void)ctx;
	if (x.allocated >= ANNIBALE_UAC1_DEPTH || bytes != X_DMA_STRIDE ||
	    !alignment || X_DMA_STRIDE % alignment) {
		return false;
	}
	uint32_t off = X_PCM + X_DMA_STRIDE * x.allocated++;
	*va = x_ptr(off);
	*dma = x_bus(off);
	return true;
}

static void
x_free(void *ctx, void *va, uint64_t dma, size_t bytes)
{
	(void)ctx;
	uint32_t off = X_PCM + X_DMA_STRIDE * (x.allocated - 1u);
	if (!x.allocated || x.out.count || bytes != X_DMA_STRIDE ||
	    dma != x_bus(off) || va != x_ptr(off)) {
		x.fault = true;
		return;
	}
	--x.allocated;
}

/* One packet per full-speed service interval, one TD per packet. The
 * fixed DMA stride prevents crossing a 64 KiB boundary. Stream-relative
 * slot ordering is enforced by the mixer; SIA leaves bus-frame selection
 * to xHCI. A missed service interval is a discontinuity, never replayed. */
static void
x_post(struct x_stream *s, struct annibale_uac1_ticket ticket, uint32_t addr, uint16_t bytes)
{
	unsigned tail = (s->head + s->count) % ANNIBALE_UAC1_DEPTH;
	uint32_t off = x_put(&s->ring, addr, 0, bytes,
	    X_TYPE(5) | X_SIA | X_IOC | (s == &x.in ? X_ISP : 0u), false);
	s->pending[tail] = (struct x_pending){ ticket, x_bus(off), bytes };
	++s->count;
	x_doorbell(1, s->dci);
}

static bool
x_submit(void *ctx, uint8_t endpoint, uint64_t addr, uint16_t bytes,
    struct annibale_uac1_ticket ticket)
{
	(void)ctx;
	if (!x.running || x.fault || x.cancelling || !x.reserved ||
	    endpoint != x.plan.endpoint || ticket.epoch != x.epoch ||
	    ticket.index >= x.allocated || ticket.slot != x.submitted ||
	    x.out.count >= ANNIBALE_UAC1_DEPTH || !bytes || bytes > x.plan.max_packet ||
	    bytes > X_DMA_STRIDE || addr != x_bus(X_PCM + X_DMA_STRIDE * ticket.index) ||
	    !x_port_live()) {
		return false;
	}
	x_post(&x.out, ticket, (uint32_t)addr, bytes);
	++x.submitted;
	return true;
}

static void
x_cancel(void *ctx, uint8_t ep, struct annibale_uac1_ticket ticket)
{
	(void)ctx;
	(void)ep;
	(void)ticket;
	/* No completion here. A full halt + reset fences both directions
	 * before x_shutdown returns tickets to the host on the next pass. */
	x.cancelling = true;
}

static bool
x_release(void *ctx, uint64_t epoch, bool detached)
{
	(void)ctx;
	if (!x.reserved || x.epoch != epoch || x.in.count || x.out.count ||
	    (x.armed && (detached || x.submitted))) {
		return false;
	}
	x.reserved = false;
	return true;
}

static bool
x_complete(const struct x_event *e)
{
	uint32_t dci = (e->flags >> 16) & 31u;
	uint32_t cc = e->result >> 24;
	uint32_t left = e->result & 0xffffffu;
	if (!dci || e->flags >> 24 != 1 || (e->flags & 4u) || e->high ||
	    (dci != x.out.dci && dci != x.in.dci)) {
		return false;
	}
	struct x_stream *s = dci == x.out.dci ? &x.out : &x.in;
	const struct x_pending *p = &s->pending[s->head];
	if (!s->count || e->address != p->address || p->ticket.epoch != x.epoch ||
	    (cc != X_SUCCESS && !(s == &x.in && cc == X_SHORT && left == p->bytes)) ||
	    (cc == X_SUCCESS && left)) {
		return false;
	}
	if (s == &x.out) {
		if (p->ticket.slot != x.completed ||
		    !annibale_usb_host_audio_complete(p->ticket, true, p->bytes)) {
			return false;
		}
		++x.completed;
		x.last_out_us = x_now();
	} else if (!left) {
		/* bInterval=1 permits empty packets between feedback updates.
		 * Index by completed audio intervals, not wall-clock dispatch. */
		if (annibale_usb_host_audio_feedback(x.epoch, x.completed, x.plan.feedback_ep,
		    x_ptr(X_REPORT + X_DMA_STRIDE * p->ticket.index), p->bytes)) {
			x.feedback_ok = true;
			x.last_feedback_us = x_now();
		}
	}
	s->head = (s->head + 1u) % ANNIBALE_UAC1_DEPTH;
	--s->count;
	return true;
}

static bool
x_pump(void)
{
	struct x_event event;
	for (unsigned n = 0; n < X_EVENT_COUNT && x_take(&event); ++n) {
		uint32_t type = (event.flags >> 10) & 63u;
		if (type == X_PORT_EVENT && event.result >> 24 == X_SUCCESS) {
			continue;
		}
		if (type != X_XFER_EVENT || !x_complete(&event)) {
			return false;
		}
	}
	if (x.fault || x.cancelling || !x_port_live() ||
	    annibale_usb_host_stream_epoch() != x.epoch) {
		return false;
	}
	unsigned ahead = ANNIBALE_UAC1_DEPTH;
	if (x.in.dci) {
		uint64_t timeout = 3000u * x.plan.refresh_ms;
		if (x_now() - x.last_feedback_us >= timeout) {
			return false;
		}
		while (x.in.count < X_FEEDBACK_DEPTH) {
			/* Reuse only after a completion, in endpoint order. */
			unsigned i = (x.in.head + x.in.count) % ANNIBALE_UAC1_DEPTH;
			struct annibale_uac1_ticket ticket = { x.epoch, 0, i };
			x_post(&x.in, ticket, x_bus(X_REPORT + X_DMA_STRIDE * i), 3);
		}
		if (!x.feedback_ok) {
			x.last_out_us = x_now();
			return true;
		}
		ahead = 4; /* Must fit the shortest three-refresh window. */
	}
	if (x_now() - x.last_out_us >= 20000u) {
		return false;
	}
	for (unsigned i = x.out.count; i < ahead; ++i) {
		if (!annibale_usb_route_submit()) {
			break; /* Feedback or source backpressure; retry until deadline. */
		}
	}
	return !x.fault && x_port_live();
}

static bool
x_shutdown(void)
{
	if (x.routed) {
		annibale_usb_route_detach();
		x.routed = false;
	}
	/* Disable all requests, including SET_INTERFACE(0), before the
	 * hardware disappears. A controller reset invalidates the slot. */
	x.fault = true;
	if (x.host) {
		annibale_usb_host_port_event(false, 0);
	}
	if (x.armed && (!x_available() || !x_halt_reset())) {
		return false;
	}
	x.in.count = 0;
	while (x.out.count) {
		const struct x_pending *p = &x.out.pending[x.out.head];
		if (!annibale_usb_host_audio_complete(p->ticket, false, 0)) {
			return false;
		}
		x.out.head = (x.out.head + 1) % ANNIBALE_UAC1_DEPTH;
		--x.out.count;
	}
	if (x.host && (!annibale_usb_host_shutdown() || !annibale_usb_host_set_controller(NULL))) {
		return false;
	}
	x.host = false;
	return !x.allocated && !x.reserved;
}

bool
annibale_usb_xhci_stop(void)
{
	if (x.state == ANNIBALE_USB_XHCI_OFF) {
		return true;
	}
	if (!x_shutdown()) {
		x.state = ANNIBALE_USB_XHCI_HELD;
		return false;
	}
	__builtin_memset(&x, 0, sizeof(x));
	return true;
}

static bool
x_bind(void)
{
	const struct annibale_usb_host_controller ops = {
		.start = x_start, .stop = x_stop, .control = x_control, .bus_bps = x_speed,
		.reserve = x_reserve, .release = x_release,
		.dma_alloc = x_alloc, .dma_free = x_free, .iso_submit = x_submit, .iso_cancel = x_cancel
	};
	x.host = annibale_usb_host_set_controller(&ops);
	return x.host && annibale_usb_host_init();
}

enum annibale_usb_xhci_state
annibale_usb_xhci_start(const struct annibale_usb_xhci_lease *lease)
{
	if (x.state != ANNIBALE_USB_XHCI_OFF || !x_check_lease(lease)) {
		return x.state;
	}
	x.io = *lease;
	if (!x_available() || !x_probe()) {
		__builtin_memset(&x.io, 0, sizeof(x.io));
		return ANNIBALE_USB_XHCI_OFF;
	}
	x.state = ANNIBALE_USB_XHCI_IDLE;
	if (!x_bind()) {
		(void)annibale_usb_xhci_stop();
	}
	return x.state;
}

/* This controller and its DMA allocation are exclusive to one port.
 * A reset on disconnect also fences stale events from a prior attachment.
 * Do not spin on a rejected configuration: require unplug or a fresh CSC. */
static enum annibale_usb_xhci_state
x_recover(bool connected)
{
	struct annibale_usb_xhci_lease io = x.io;
	if (!annibale_usb_xhci_stop()) {
		return x.state;
	}
	if (annibale_usb_xhci_start(&io) == ANNIBALE_USB_XHCI_IDLE && connected) {
		uint32_t ps = x_rd(x.port);
		if (ps != UINT32_MAX && (ps & X_CCS)) {
			x_wr(x.port, X_PP | (ps & X_CHANGES));
			x.state = ANNIBALE_USB_XHCI_UNSUPPORTED;
		}
	}
	return x.state;
}

enum annibale_usb_xhci_state
annibale_usb_xhci_poll(void)
{
	if (x.state == ANNIBALE_USB_XHCI_OFF || x.state == ANNIBALE_USB_XHCI_HELD) {
		return x.state;
	}
	if (!x_available() || (x_rd(x.op + 4) & (X_HALTED | X_CNR | X_FAULT))) {
		(void)annibale_usb_xhci_stop();
		return x.state;
	}
	uint32_t ps = x_rd(x.port);
	if (!(ps & X_PP) || (ps & X_OVER_CURRENT)) {
		(void)annibale_usb_xhci_stop();
		return x.state;
	}
	g_annibale_dwc3_recover.cable_online = (ps & X_CCS) != 0;
#ifdef KERNEL
	if (annibale_dwc3_consume_recover_req()) {
		g_annibale_dwc3_recover.manual_recoveries++;
		g_annibale_dwc3_recover.recoveries++;
		g_annibale_dwc3_recover.configured = false;
		return x_recover((ps & X_CCS) != 0);
	}
#endif
	if (x.state == ANNIBALE_USB_XHCI_STREAM) {
		/* A fresh connection bit invalidates ALL prior transfers, even
		 * if a quick disconnect and reconnect were coalesced into one IRQ. */
		if (!(ps & X_CCS) || (ps & X_CSC)) {
			g_annibale_dwc3_recover.configured = false;
			return x_recover(false);
		}
		if (!x_pump()) {
			g_annibale_dwc3_recover.iofail_recoveries++;
			g_annibale_dwc3_recover.recoveries++;
			g_annibale_dwc3_recover.configured = false;
			return x_recover(true);
		}
		return x.state;
	}
	struct x_event event;
	for (unsigned n = 0; n < X_EVENT_COUNT && x_take(&event); ++n) {
		if (((event.flags >> 10) & 63u) != X_PORT_EVENT ||
		    event.result >> 24 != X_SUCCESS) {
			return x_recover(true);
		}
	}
	if (ps & X_CHANGES) {
		x_wr(x.port, X_PP | (ps & X_CHANGES));
	}
	if (!(ps & X_CCS)) {
		g_annibale_dwc3_recover.configured = false;
		g_annibale_dwc3_recover.enum_start_us = 0ULL;
		x.state = ANNIBALE_USB_XHCI_IDLE;
	} else if (x.state == ANNIBALE_USB_XHCI_IDLE || (ps & X_CSC)) {
		x.edge_us = x_now();
		g_annibale_dwc3_recover.enum_start_us = x.edge_us;
		x.state = ANNIBALE_USB_XHCI_DEBOUNCE;
	} else if (x.state == ANNIBALE_USB_XHCI_DEBOUNCE && x_now() - x.edge_us >= 100000u) {
		if (!x_address() || !x_configure()) {
			if (annibale_dwc3_enum_watchdog_due(&g_annibale_dwc3_recover,
			    true, false, x_now())) {
				g_annibale_dwc3_recover.stall_recoveries++;
				g_annibale_dwc3_recover.recoveries++;
			}
			return x_recover(true);
		}
		g_annibale_dwc3_recover.configured = true;
		g_annibale_dwc3_recover.enum_start_us = 0ULL;
		annibale_usb_host_port_event(true, 0);
		x.routed = annibale_usb_route_attach();
		if (!x.routed) {
			return x_recover(true);
		}
		x.last_out_us = x.last_feedback_us = x_now();
		x.state = ANNIBALE_USB_XHCI_STREAM;
		if (!x_pump()) {
			return x_recover(true);
		}
	}
	return x.state;
}
