/*
 * UAC1 playback for the existing 48 kHz stereo HAL device. This switch
 * is downstream of CoreAudio's own choice of local, Bluetooth or other
 * output. Never overwrite the registered local sink on hotplug.
 *
 * audio_lock already serializes writers, volume changes and local sink
 * registration. It also protects this FIFO. The sole USB worker copies
 * one packet out under that lock, drops it before conversion and DMA,
 * and commits only on controller acceptance. The FIFO never references
 * a DMA buffer. USB workers must not be called from interrupt context.
 */
#include "annibale_usb_host.h"
#include "annibale_usb_route.h"

#define USB_PCM_FRAMES  4096u
#define USB_PCM_MASK    (USB_PCM_FRAMES - 1u)
/* 49 48-kHz input frames cover even 45 * 160/147 with carry. */
#define USB_PCM_PACKET  49u

_Static_assert(ANNIBALE_AUDIO_RATE == 48000 && ANNIBALE_AUDIO_FRAME == 4 &&
    ANNIBALE_AUDIO_CHANNELS == 2, "USB audio expects the stereo S16 mixer");
_Static_assert((USB_PCM_FRAMES & USB_PCM_MASK) == 0, "power of two PCM ring");

static struct {
	int16_t pcm[2 * USB_PCM_FRAMES];
	uint32_t head, tail;
	uint32_t gain;
	uint64_t epoch, slot, flush;
	uint64_t accepted, dropped, discarded, retries, submitted;
	bool reset_history;
} usb_pcm;

/* Bounded integer implementation of 10^(-below / 160). Each entry is
 * round(2^30 * 10^(-2^i / 160)), for eighths of a dB, not a power ratio. */
static uint32_t
usb_pcm_gain(uint32_t below)
{
	static const uint32_t factors[10] = {
		1058400094, 1043277569, 1013677647, 956973408, 852903448,
		677485290, 427464319, 170176611, 26971175, 677485
	};
	if (below >= 1024) {
		return 0;
	}
	uint64_t level = ANNIBALE_USB_UNITY;
	for (unsigned i = 0; below; below >>= 1, ++i) {
		if (below & 1u) {
			level = (level * factors[i] + (1u << 29)) >> 30;
		}
	}
	return (uint32_t)level;
}

/* With audio_lock held. A mute/unmute pair between two worker calls must
 * not replay old FIFO or FIR contents. In-flight DMA is never modified. */
static void
usb_pcm_flush(void)
{
	usb_pcm.discarded += usb_pcm.head - usb_pcm.tail;
	usb_pcm.tail = usb_pcm.head;
	++usb_pcm.flush;
	usb_pcm.reset_history = true;
}

static void
usb_pcm_volume(uint32_t below, bool muted)
{
	usb_pcm.gain = muted ? 0 : usb_pcm_gain(below);
	if (!usb_pcm.gain && usb_pcm.epoch) {
		usb_pcm_flush();
	}
}

/* With audio_lock held. A full queue drops just the unaccepted suffix;
 * never redirect overflow to the loudspeaker. Start silent until the
 * HAL has set volume. Discard PCM produced while muted at ingress. */
static uint32_t
usb_pcm_write(const int16_t *frames, uint32_t count)
{
	if (!usb_pcm.gain) {
		usb_pcm.discarded += count;
		return count;
	}
	uint32_t room = USB_PCM_FRAMES - (usb_pcm.head - usb_pcm.tail);
	uint32_t taken = count < room ? count : room;
	uint32_t at = usb_pcm.head & USB_PCM_MASK;
	uint32_t first = USB_PCM_FRAMES - at;
	if (first > taken) {
		first = taken;
	}
	memcpy(usb_pcm.pcm + 2 * at, frames, first * ANNIBALE_AUDIO_FRAME);
	if (taken > first) {
		memcpy(usb_pcm.pcm, frames + 2 * first, (taken - first) * ANNIBALE_AUDIO_FRAME);
	}
	usb_pcm.head += taken;
	usb_pcm.accepted += taken;
	usb_pcm.dropped += count - taken;
	return taken;
}

void
annibale_usb_route_detach(void)
{
	lck_mtx_lock(&audio_lock);
	if (usb_pcm.epoch) {
		usb_pcm_flush();
		usb_pcm.epoch = 0;
		usb_pcm.slot = 0;
	}
	lck_mtx_unlock(&audio_lock);
}

bool
annibale_usb_route_attach(void)
{
	/* One host worker. Keep large descriptors off the kernel stack. */
	static uint8_t config[4096];
	size_t length;
	uint32_t speed;
	uint64_t epoch = annibale_usb_host_stream_epoch();
	if (epoch) {
		/* Never take over a stream opened by another host client.
		 * A missed stop notification cannot leave our old FIFO live. */
		if (epoch != usb_pcm.epoch) {
			annibale_usb_route_detach();
			return false;
		}
		return true;
	}
	annibale_usb_route_detach();
	if (!annibale_usb_host_enumerate(config, sizeof(config), &length, &speed) ||
	    !annibale_usb_host_start_audio(config, length, speed, ANNIBALE_AUDIO_RATE)) {
		return false;
	}
	epoch = annibale_usb_host_stream_epoch();
	if (!epoch) {
		(void)annibale_usb_host_stop_audio();
		return false;
	}
	lck_mtx_lock(&audio_lock);
	usb_pcm.epoch = epoch;
	usb_pcm.slot = 0;
	usb_pcm.reset_history = false;
	lck_mtx_unlock(&audio_lock);
	return true;
}

bool
annibale_usb_route_submit(void)
{
	int16_t packet[USB_PCM_PACKET * 2];
	uint64_t epoch = annibale_usb_host_stream_epoch();
	if (!epoch || epoch != usb_pcm.epoch) {
		annibale_usb_route_detach();
		return false;
	}
	/* During a transient disconnect the stream and FIFO survive, but
	 * do not transfer into a port the host has stopped scheduling. */
	if (annibale_usb_host_get_state() != ANNIBALE_USB_HOST_AUDIO) {
		return false;
	}

	lck_mtx_lock(&audio_lock);
	uint32_t available = usb_pcm.head - usb_pcm.tail;
	if (available > USB_PCM_PACKET) {
		available = USB_PCM_PACKET;
	}
	for (uint32_t i = 0; i < available; ++i) {
		uint32_t at = (usb_pcm.tail + i) & USB_PCM_MASK;
		packet[2 * i] = usb_pcm.pcm[2 * at];
		packet[2 * i + 1] = usb_pcm.pcm[2 * at + 1];
	}
	uint64_t slot = usb_pcm.slot, flush = usb_pcm.flush;
	uint32_t gain = usb_pcm.gain;
	bool reset = usb_pcm.reset_history;
	usb_pcm.reset_history = false;
	lck_mtx_unlock(&audio_lock);

	if (reset) {
		annibale_usb_host_audio_discard_history();
	}
	uint32_t consumed = 0;
	bool accepted = annibale_usb_host_audio_submit_level(slot, packet, available, gain, &consumed);
	lck_mtx_lock(&audio_lock);
	if (accepted) {
		++usb_pcm.slot;
		usb_pcm.submitted += consumed;
		/* A concurrent mute already released this FIFO range. New PCM
		 * after unmute must not be advanced by this in-flight packet. */
		if (flush == usb_pcm.flush) {
			usb_pcm.tail += consumed;
		}
	} else {
		++usb_pcm.retries;
	}
	lck_mtx_unlock(&audio_lock);
	return accepted;
}
