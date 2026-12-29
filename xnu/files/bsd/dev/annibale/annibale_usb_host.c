/*
 * UAC1 host worker for a single port. The controller provider is responsible
 * for physical role, addressing, endpoint programming and DMA coherency.
 * All events, including ISO completions, are serialized by that worker.
 */
#include "annibale_usb_host.h"
#include "annibale_dwc3_recover.h"

#ifdef KERNEL
ANNIBALE_DWC3_SYSCTLS_DEFINE();
#else
struct annibale_dwc3_recover_state g_annibale_dwc3_recover;
#endif

#define HOST_DMA_ALIGN 64u
#define HOST_DMA_BYTES ((ANNIBALE_UAC1_MAX_BYTES + HOST_DMA_ALIGN - 1u) & ~(HOST_DMA_ALIGN - 1u))
#define HOST_DEBOUNCE_MS 100u
#define HOST_CONFIG_MAX 4096u

static struct {
	struct annibale_usb_host_controller ops;
	struct annibale_uac1_queue q;
	struct annibale_uac1_buffer buffers[ANNIBALE_UAC1_DEPTH];
	uint64_t dma[ANNIBALE_UAC1_DEPTH];
	unsigned allocated;
	uint64_t port_epoch, stream_epoch;
	uint64_t edge_ms;
	uint32_t edge_link;
	bool running, attached, debounce, edge_connected, reattach;
	bool reserved, stopping, shutdown, cancelling;
	bool failed;
} host;

bool
annibale_usb_host_set_controller(const struct annibale_usb_host_controller *ops)
{
	if (host.running || host.allocated || host.stopping) {
		return false;
	}
	host.ops = ops ? *ops : (struct annibale_usb_host_controller){ 0 };
	host.failed = false;
	return true;
}

bool
annibale_usb_host_init(void)
{
	if (host.running) {
		return !host.shutdown;
	}
	if (!host.ops.start || !host.ops.stop || !host.ops.start(host.ops.ctx)) {
		host.failed = true;
		return false;
	}
	host.failed = false;
	host.running = true;
	++host.port_epoch;
	return true;
}

static int
host_control(void *ctx, const uint8_t setup[8], uint8_t *data)
{
	size_t length = uac1_le16(setup + 6), actual = 0;
	if (!host.attached || !host.ops.control || (length && !data) ||
	    host.ops.control(ctx, setup, data, length, &actual) != 0 || actual != length) {
		return -1;
	}
	return (int)actual;
}

static void
host_free_dma(void)
{
	while (host.allocated) {
		unsigned i = --host.allocated;
		host.ops.dma_free(host.ops.ctx, host.buffers[i].data, host.dma[i], HOST_DMA_BYTES);
		host.buffers[i] = (struct annibale_uac1_buffer){ 0 };
		host.dma[i] = 0;
	}
}

static bool
host_alloc_dma(void)
{
	for (unsigned i = 0; i < ANNIBALE_UAC1_DEPTH; ++i) {
		void *va = NULL;
		uint64_t addr = 0;
		if (!host.ops.dma_alloc(host.ops.ctx, HOST_DMA_BYTES, HOST_DMA_ALIGN, &va, &addr)) {
			goto fail;
		}
		host.buffers[i] = (struct annibale_uac1_buffer){ va, HOST_DMA_BYTES };
		host.dma[i] = addr;
		++host.allocated;
		uintptr_t p = (uintptr_t)va;
		if (!p || p % HOST_DMA_ALIGN || addr % HOST_DMA_ALIGN ||
		    p > UINTPTR_MAX - HOST_DMA_BYTES || addr > UINT64_MAX - HOST_DMA_BYTES) {
			goto fail;
		}
		for (unsigned j = 0; j < i; ++j) {
			uintptr_t other = (uintptr_t)host.buffers[j].data;
			if ((p < other + HOST_DMA_BYTES && other < p + HOST_DMA_BYTES) ||
			    (addr < host.dma[j] + HOST_DMA_BYTES && host.dma[j] < addr + HOST_DMA_BYTES)) {
				goto fail;
			}
		}
	}
	return true;
fail:
	host_free_dma();
	return false;
}

/* Cancel is a request only. Never manufacture completions on disconnect.
 * Hold both the mapping and the provider through the last returned ticket.
 * Stop feedback before deselecting the alternate. A failed reset is retried
 * by the worker, unless a physical disconnect makes control requests unsafe.
 */
static bool
host_drain(void)
{
	if (host.q.pending) {
		return false;
	}
	if (host.reserved) {
		if (!host.ops.release(host.ops.ctx, host.stream_epoch, !host.attached)) {
			return false;
		}
		host.reserved = false;
	}
	if (!annibale_uac1_queue_close(&host.q, host_control, host.ops.ctx)) {
		host.failed = true;
		return false;
	}
	host_free_dma();
	host.stopping = false;
	host.cancelling = false;
	host.failed = false;
	if (host.shutdown) {
		host.ops.stop(host.ops.ctx);
		host.running = false;
		host.attached = false;
		host.debounce = false;
		host.shutdown = false;
		host.reattach = false;
		++host.port_epoch;
	} else if (host.reattach) {
		host.reattach = false;
		host.attached = true;
		++host.port_epoch;
	}
	return true;
}

bool
annibale_usb_host_stop_audio(void)
{
	if (!host.running) {
		return true;
	}
	host.stopping = true;
	annibale_uac1_queue_abort(&host.q, !host.attached);
	if (!host.cancelling) {
		host.cancelling = true;
		for (unsigned i = 0; i < host.q.depth; ++i) {
			const struct annibale_uac1_entry *e = &host.q.entries[i];
			if (e->bytes) {
				struct annibale_uac1_ticket ticket = { host.q.epoch, e->slot, i };
				host.ops.iso_cancel(host.ops.ctx, host.q.mixer.stream.plan.endpoint, ticket);
			}
		}
	}
	return host_drain();
}

bool
annibale_usb_host_shutdown(void)
{
	if (!host.running) {
		host.failed = false;
		return true;
	}
	host.shutdown = true;
	return annibale_usb_host_stop_audio();
}

void
annibale_usb_host_signal(bool connected, uint32_t link_state)
{
	if (!host.running || !host.ops.now_ms || (host.shutdown && connected)) {
		return;
	}
	if (connected && host.reattach) {
		return;
	}
	if (!connected) {
		host.reattach = false;
	}
	if (connected == host.attached) {
		host.debounce = false;
		return;
	}
	if (!host.debounce || host.edge_connected != connected ||
	    (connected && host.edge_link != link_state)) {
		host.edge_connected = connected;
		host.edge_link = link_state;
		host.edge_ms = host.ops.now_ms(host.ops.ctx);
		host.debounce = true;
	}
}

void
annibale_usb_host_port_event(bool connected, uint32_t link_state)
{
	(void)link_state;
	if (!host.running || (host.shutdown && connected)) {
		return;
	}
	host.debounce = false;
	host.reattach = false;
	if (connected == host.attached) {
		return;
	}
	if (connected && host.stopping) {
		/* Only commit a replacement sink once prior ownership ends. */
		host.reattach = true;
		return;
	}
	host.attached = connected;
	++host.port_epoch;
	g_annibale_dwc3_recover.cable_online = connected;
	if (!connected) {
		g_annibale_dwc3_recover.configured = false;
		(void)annibale_usb_host_stop_audio();
	}
}

void
annibale_usb_host_poll(void)
{
	if (!host.running) {
		return;
	}
	if (host.ops.port_status && host.ops.now_ms) {
		bool connected;
		uint32_t link;
		if (!host.ops.port_status(host.ops.ctx, &connected, &link)) {
			host.debounce = false;
		} else {
			annibale_usb_host_signal(connected, link);
		}
	}
	if (host.debounce && host.ops.now_ms(host.ops.ctx) - host.edge_ms >= HOST_DEBOUNCE_MS) {
		annibale_usb_host_port_event(host.edge_connected, host.edge_link);
		return;
	}
	if (host.stopping && (!host.attached || !host.debounce)) {
		(void)host_drain();
	}
}

bool
annibale_usb_host_device_attached(void)
{
	return host.attached;
}

uint64_t
annibale_usb_host_epoch(void)
{
	return host.port_epoch;
}

uint64_t
annibale_usb_host_stream_epoch(void)
{
	return host.running && !host.stopping && host.q.state == UAC1_PLAYING ?
	       host.q.epoch : 0;
}

enum annibale_usb_host_state
annibale_usb_host_get_state(void)
{
	if (host.failed || (host.q.state == UAC1_FAILED && !host.stopping)) {
		return ANNIBALE_USB_HOST_FAILED;
	}
	if (!host.running) {
		return ANNIBALE_USB_HOST_OFF;
	}
	if (host.stopping) {
		return ANNIBALE_USB_HOST_DETACHING;
	}
	if (host.debounce) {
		return ANNIBALE_USB_HOST_DEBOUNCE;
	}
	if (host.q.state == UAC1_PLAYING) {
		return ANNIBALE_USB_HOST_AUDIO;
	}
	return host.attached ? ANNIBALE_USB_HOST_ATTACHED : ANNIBALE_USB_HOST_IDLE;
}

static bool
host_active_config(uint8_t number)
{
	const uint8_t setup[8] = { 0x80, 8, 0, 0, 0, 0, 1, 0 };
	uint8_t active = 0;
	return number != 0 && host_control(host.ops.ctx, setup, &active) == 1 && active == number;
}

bool
annibale_usb_host_enumerate(uint8_t *config, size_t capacity, size_t *length, uint32_t *bus_bps)
{
	const uint8_t get_device[8] = { 0x80, 6, 0, 1, 0, 0, 18, 0 };
	uint8_t get_config[8] = { 0x80, 6, 0, 2, 0, 0, 9, 0 };
	uint8_t device[18], header[9];
	if (!length || !bus_bps) {
		return false;
	}
	*length = 0;
	*bus_bps = 0;
	if (annibale_usb_host_get_state() != ANNIBALE_USB_HOST_ATTACHED ||
	    !config || capacity < sizeof(header) || !host.ops.bus_bps) {
		return false;
	}
	uint32_t speed = host.ops.bus_bps(host.ops.ctx);
	if (speed != 12000000 || host_control(host.ops.ctx, get_device, device) != 18 ||
	    device[0] != 18 || device[1] != 1 || device[17] != 1 ||
	    host_control(host.ops.ctx, get_config, header) != 9 ||
	    header[0] != 9 || header[1] != 2) {
		return false;
	}
	uint16_t total = uac1_le16(header + 2);
	if (total < sizeof(header) || total > capacity || total > HOST_CONFIG_MAX) {
		return false;
	}
	get_config[6] = header[2];
	get_config[7] = header[3];
	if (host_control(host.ops.ctx, get_config, config) != total) {
		return false;
	}
	for (unsigned i = 0; i < sizeof(header); ++i) {
		if (config[i] != header[i]) {
			return false;
		}
	}
	if (!uac1_check_config(config, total) || !host_active_config(header[5])) {
		return false;
	}
	*length = total;
	*bus_bps = speed;
	return true;
}

bool
annibale_usb_host_start_audio(const uint8_t *config, size_t length,
    uint32_t bus_bps, uint32_t source_hz)
{
	struct annibale_uac1_playback plan;
	if (annibale_usb_host_get_state() != ANNIBALE_USB_HOST_ATTACHED ||
	    host.stream_epoch == UINT64_MAX || source_hz != 48000 || length > HOST_CONFIG_MAX ||
	    !host.ops.bus_bps || bus_bps != host.ops.bus_bps(host.ops.ctx) ||
	    !host.ops.dma_alloc || !host.ops.dma_free || !host.ops.iso_submit || !host.ops.iso_cancel ||
	    !host.ops.reserve || !host.ops.release ||
	    !annibale_uac1_match_mixer(config, length, bus_bps, &plan) ||
	    !host_active_config(plan.configuration) || !host_alloc_dma()) {
		return false;
	}
	/* Burn an epoch even when SET_INTERFACE or feedback activation fails. */
	host.q.epoch = host.stream_epoch++;
	if (!host.ops.reserve(host.ops.ctx, &plan, host.stream_epoch)) {
		host_free_dma();
		return false;
	}
	host.reserved = true;
	if (!annibale_uac1_queue_open(&host.q, host.buffers, ANNIBALE_UAC1_DEPTH,
	    config, length, bus_bps, host_control, host.ops.ctx)) {
		(void)annibale_usb_host_stop_audio();
		return false;
	}
	/* The local mixer is paced by the system, not the DAC crystal. */
	host.q.mixer.follow_feedback = plan.feedback_ep != 0;
	return true;
}

static bool
host_enqueue(void *ctx, struct annibale_uac1_ticket ticket, uint8_t endpoint,
    uint8_t *data, uint16_t bytes)
{
	if (ticket.index >= host.allocated || data != host.buffers[ticket.index].data ||
	    bytes > HOST_DMA_BYTES || ticket.epoch != host.stream_epoch) {
		return false;
	}
	/* The converter still owns this buffer. The callback may not touch
	 * it after handing it to the controller, even on immediate cancel. */
	uint32_t gain = *(const uint32_t *)ctx;
	if (gain != ANNIBALE_USB_UNITY) {
		for (uint16_t i = 0; i < bytes; i += 2) {
			int16_t sample = (int16_t)uac1_le16(data + i);
			int64_t scaled = (int64_t)sample * gain;
			scaled += sample < 0 ? -(1ll << 29) : (1ll << 29);
			uint16_t raw = (uint16_t)(scaled / (1ll << 30));
			data[i] = (uint8_t)raw;
			data[i + 1] = (uint8_t)(raw >> 8);
		}
	}
	return host.ops.iso_submit(host.ops.ctx, endpoint, host.dma[ticket.index], bytes, ticket);
}

bool
annibale_usb_host_audio_submit(uint64_t slot, const int16_t *pcm,
    uint32_t available, uint32_t *consumed)
{
	return annibale_usb_host_audio_submit_level(slot, pcm, available, ANNIBALE_USB_UNITY, consumed);
}

void
annibale_usb_host_audio_discard_history(void)
{
	if (annibale_usb_host_stream_epoch()) {
		unsigned phase = host.q.mixer.src.phase;
		host.q.mixer.src = (struct annibale_uac1_src){ .phase = phase };
		host.q.tail_frames = 0;
	}
}

bool
annibale_usb_host_audio_submit_level(uint64_t slot, const int16_t *pcm,
    uint32_t available, uint32_t gain_q30, uint32_t *consumed)
{
	if (annibale_usb_host_get_state() != ANNIBALE_USB_HOST_AUDIO ||
	    gain_q30 > ANNIBALE_USB_UNITY) {
		if (consumed) {
			*consumed = 0;
		}
		return false;
	}
	return annibale_uac1_queue_submit(&host.q, slot, pcm, available, host_enqueue,
	    &gain_q30, consumed);
}

bool
annibale_usb_host_audio_feedback(uint64_t epoch, uint64_t received_slot,
    uint8_t endpoint, const uint8_t *data, size_t length)
{
	return annibale_uac1_queue_feedback(&host.q, epoch, received_slot, endpoint, data, length);
}

bool
annibale_usb_host_audio_complete(struct annibale_uac1_ticket ticket, bool success, size_t actual)
{
	return annibale_uac1_queue_complete(&host.q, ticket, success, actual);
}
