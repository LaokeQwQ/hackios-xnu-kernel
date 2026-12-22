#ifndef _ANNIBALE_USB_HOST_H_
#define _ANNIBALE_USB_HOST_H_

#include "annibale_usb_queue.h"

/*
 * One serialized host worker owns this port, including all completion
 * delivery. The provider handles role, power, reset, addressing, bandwidth
 * and controller programming. Never call a host entry point from a callback.
 * The provider and context must remain valid until shutdown returns true.
 */
struct annibale_usb_host_controller {
	void *ctx;
	bool (*start)(void *ctx);
	void (*stop)(void *ctx);
	uint64_t (*now_ms)(void *ctx);
	bool (*port_status)(void *ctx, bool *connected, uint32_t *link_state);

	/* Speed is negotiated, independent of the USB revision in the device
	 * descriptor. control is synchronous, returning zero and actual bytes. */
	uint32_t (*bus_bps)(void *ctx);
	int (*control)(void *ctx, const uint8_t setup[8], uint8_t *data,
	    size_t capacity, size_t *actual);

	/* Each allocation returns a private coherent or provider-synchronized
	 * mapping. Before accepting a ticket, make the payload device-visible.
	 * Return false if no ownership was taken. For each accepted ticket post
	 * exactly one deferred completion after DMA stops, even after cancel. */
	bool (*dma_alloc)(void *ctx, size_t bytes, size_t alignment,
	    void **virtual_address, uint64_t *dma_address);
	void (*dma_free)(void *ctx, void *virtual_address, uint64_t dma_address,
	    size_t bytes);
	bool (*iso_submit)(void *ctx, uint8_t endpoint, uint64_t dma_address,
	    uint16_t bytes, struct annibale_uac1_ticket ticket);
	void (*iso_cancel)(void *ctx, uint8_t endpoint, struct annibale_uac1_ticket ticket);

	/* Configure the selected endpoints and reserve the stream. On failure
	 * the provider has already unwound the reservation. On release, drain
	 * feedback IN before returning true. Do not reopen before it succeeds. */
	bool (*reserve)(void *ctx, const struct annibale_uac1_playback *plan, uint64_t epoch);
	bool (*release)(void *ctx, uint64_t epoch, bool detached);
};

enum annibale_usb_host_state {
	ANNIBALE_USB_HOST_OFF = 0,
	ANNIBALE_USB_HOST_IDLE,
	ANNIBALE_USB_HOST_DEBOUNCE,
	ANNIBALE_USB_HOST_ATTACHED,
	ANNIBALE_USB_HOST_AUDIO,
	ANNIBALE_USB_HOST_DETACHING,
	ANNIBALE_USB_HOST_FAILED
};

bool annibale_usb_host_set_controller(const struct annibale_usb_host_controller *controller);
bool annibale_usb_host_init(void);
bool annibale_usb_host_shutdown(void);

/* signal and poll use 100 ms debounce. Already debounced providers can use
 * port_event directly. poll must continue during pending teardown. */
void annibale_usb_host_signal(bool connected, uint32_t link_state);
void annibale_usb_host_poll(void);
void annibale_usb_host_port_event(bool connected, uint32_t link_state);
bool annibale_usb_host_device_attached(void);
uint64_t annibale_usb_host_epoch(void);
/* Nonzero across transient debounce, zero while closing or not playing.
 * Distinguishes successive stream opens even on the same attached port. */
uint64_t annibale_usb_host_stream_epoch(void);
enum annibale_usb_host_state annibale_usb_host_get_state(void);

/* Read a single already active configuration. Never change other functions
 * on a composite DAC. Only the 48 kHz stereo S16 mixer is accepted here. */
bool annibale_usb_host_enumerate(uint8_t *configuration, size_t capacity,
    size_t *length, uint32_t *bus_bps);
bool annibale_usb_host_start_audio(const uint8_t *configuration, size_t length,
    uint32_t bus_bps, uint32_t source_hz);
bool annibale_usb_host_audio_submit(uint64_t slot, const int16_t *pcm,
    uint32_t available, uint32_t *consumed);
/* A Q30 attenuation is applied after conversion and before giving a
 * packet to DMA. No amplification. On mute discard the converter history,
 * retaining its fractional phase and the device clock. */
#define ANNIBALE_USB_UNITY (1u << 30)
bool annibale_usb_host_audio_submit_level(uint64_t slot, const int16_t *pcm,
    uint32_t available, uint32_t gain_q30, uint32_t *consumed);
void annibale_usb_host_audio_discard_history(void);
bool annibale_usb_host_audio_feedback(uint64_t epoch, uint64_t received_slot,
    uint8_t endpoint, const uint8_t *data, size_t length);
bool annibale_usb_host_audio_complete(struct annibale_uac1_ticket ticket,
    bool success, size_t actual);
/* False means still draining or failed endpoint reset. Retry from the
 * worker after completions. A caller must never free DMA on timeout. */
bool annibale_usb_host_stop_audio(void);

#endif
