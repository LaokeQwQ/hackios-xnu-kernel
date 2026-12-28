#ifndef _ANNIBALE_USB_AUDIO_H_
#define _ANNIBALE_USB_AUDIO_H_

/*
 * USB-IF Audio Devices 1.0, sections 4.3, 4.5, 4.6 and 5.2.3; Audio Data
 * Formats 1.0, section 2.2. Full-speed stereo sink, one active alternate.
 * A USB host must provide enumeration, bandwidth, DMA and transfer methods.
 * No controller, audio route or USB role change is registered here.
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

struct annibale_uac1_playback {
	uint32_t rate_hz;
	uint16_t max_packet, lock_delay, refresh_ms;
	uint8_t configuration, control_interface, stream_interface, alternate;
	uint8_t terminal, endpoint, feedback_ep, delay_frames, lock_units;
	bool adaptive, set_frequency;
};

static inline uint16_t
uac1_le16(const uint8_t *p)
{
	return (uint16_t)(p[0] | p[1] << 8);
}

static inline uint32_t
uac1_le24(const uint8_t *p)
{
	return uac1_le16(p) | (uint32_t)p[2] << 16;
}

struct uac1_ids {
	uint32_t bits[8];
};

static inline bool
uac1_has(const struct uac1_ids *ids, uint8_t id)
{
	return (ids->bits[id >> 5] & (1u << (id & 31))) != 0;
}

static inline bool
uac1_add(struct uac1_ids *ids, uint8_t id)
{
	if (uac1_has(ids, id)) {
		return false;
	}
	ids->bits[id >> 5] |= 1u << (id & 31);
	return true;
}

/* Bound every descriptor before following any type-specific fields. This
 * subset accepts one AudioControl function and grouped alternate settings
 * starting at zero. Other interfaces (e.g. HID buttons) need not be audio. */
static inline const uint8_t *
uac1_check_config(const uint8_t *config, size_t length)
{
	struct uac1_ids interfaces = { 0 }, alternates = { 0 };
	const uint8_t *control = NULL;
	int current = -1;
	unsigned count = 0;

	if (config == NULL || length < 9 || config[0] != 9 || config[1] != 2 ||
	    uac1_le16(config + 2) != length || config[4] == 0 || config[5] == 0) {
		return NULL;
	}
	const uint8_t *end = config + length;
	for (const uint8_t *p = config + 9; p < end; p += p[0]) {
		if (end - p < 2 || p[0] < 2 || p[0] > end - p || p[1] == 2) {
			return NULL;
		}
		if (p[1] != 4) {
			continue;
		}
		if (p[0] != 9 || p[2] >= config[4]) {
			return NULL;
		}
		if (current != p[2]) {
			if (p[3] != 0 || !uac1_add(&interfaces, p[2])) {
				return NULL;
			}
			current = p[2];
			count++;
			alternates = (struct uac1_ids){ 0 };
		}
		if (!uac1_add(&alternates, p[3])) {
			return NULL;
		}
		if (p[5] == 1 && p[6] == 1) {
			if (control != NULL || p[3] != 0 || p[7] != 0) {
				return NULL;
			}
			control = p;
		}
	}
	return count == config[4] ? control : NULL;
}

/* All lengths have already been checked. Do not let an alternate borrow an
 * endpoint or format from the next interface or interface association. */
static inline const uint8_t *
uac1_interface_end(const uint8_t *iface, const uint8_t *end)
{
	const uint8_t *p = iface + 9;
	while (p < end && p[1] != 4 && p[1] != 11) {
		p += p[0];
	}
	return p;
}

/* A host OUT stream feeds a USB Streaming *Input* Terminal on the device.
 * Match explicit left/right channels, not a capture terminal or an unknown
 * two-channel layout. This is not a mixer/feature-unit graph traversal. */
static inline bool
uac1_control_ids(const uint8_t *control, const uint8_t *end, uint8_t num_interfaces,
    struct uac1_ids *streams, struct uac1_ids *terminals)
{
	const uint8_t *h = control + 9;
	struct uac1_ids entities = { 0 };

	if (h == end || h[0] < 9 || h[1] != 0x24 || h[2] != 1 || uac1_le16(h + 3) != 0x0100 ||
	    h[0] != 8 + h[7]) {
		return false;
	}
	for (unsigned i = 8; i < h[0]; i++) {
		if (h[i] == control[2] || h[i] >= num_interfaces || !uac1_add(streams, h[i])) {
			return false;
		}
	}
	const uint8_t *p = h + h[0];
	while (p < end && p[1] == 0x24) {
		if (p[0] < 4 || p[2] < 2 || p[3] == 0 || !uac1_add(&entities, p[3])) {
			return false;
		}
		if (p[2] == 2 && p[0] == 12 && uac1_le16(p + 4) == 0x0101 &&
		    p[7] == 2 && uac1_le16(p + 8) == 3) {
			(void)uac1_add(terminals, p[3]);
		}
		p += p[0];
	}
	return p - h == uac1_le16(h + 5);
}

static inline bool
uac1_pcm16_rate(const uint8_t *f, uint32_t rate_hz, bool programmable)
{
	if (f[0] < 11 || f[1] != 0x24 || f[2] != 2 || f[3] != 1 ||
	    f[4] != 2 || f[5] != 2 || f[6] != 16) {
		return false;
	}
	if (f[7] == 0) {
		return f[0] == 14 && programmable &&
		       uac1_le24(f + 8) <= rate_hz && rate_hz <= uac1_le24(f + 11);
	}
	if (f[0] != 8 + 3 * f[7] || (!programmable && f[7] != 1)) {
		return false;
	}
	for (unsigned i = 8; i < f[0]; i += 3) {
		if (uac1_le24(f + i) == rate_hz) {
			return true;
		}
	}
	return false;
}

/* UAC1 3.7.2.2, table 4-22. A three-byte explicit IN feedback pipe
 * belongs to this same alternate setting. Do not guess its address, use
 * another interface's capture pipe, or treat a missing clock as nominal. */
static inline bool
uac1_explicit_feedback(const uint8_t *p, uint8_t address)
{
	return p[0] == 9 && p[1] == 5 && p[2] == address && address >= 0x81 && address <= 0x8f &&
	       (p[3] == 1 || p[3] == 0x11) && uac1_le16(p + 4) == 3 && p[6] == 1 &&
	       p[7] >= 1 && p[7] <= 9 && p[8] == 0;
}

static inline bool
uac1_playback_alt(const uint8_t *iface, const uint8_t *end, const struct uac1_ids *terminals,
    uint32_t rate_hz, struct annibale_uac1_playback *out)
{
	const uint8_t *as = iface + 9;

	if (as == end || as[0] != 7 || as[1] != 0x24 || as[2] != 1 ||
	    !uac1_has(terminals, as[3]) || uac1_le16(as + 5) != 1) {
		return false;
	}
	const uint8_t *fmt = as + 7;
	if (fmt == end) {
		return false;
	}
	const uint8_t *ep = fmt + fmt[0];
	/* One adaptive, synchronous or explicitly clocked asynchronous OUT. */
	if (ep == end || ep[0] != 9 || ep[1] != 5 || ep[2] == 0 || ep[2] > 15 ||
	    (ep[3] != 0x09 && ep[3] != 0x0d && ep[3] != 0x05) || ep[6] != 1 || ep[7] != 0) {
		return false;
	}
	bool feedback = ep[3] == 0x05;
	uint16_t max_packet = uac1_le16(ep + 4);
	const uint8_t *cs = ep + 9;
	/* Allow up to 1% positive clock error for an asynchronous sink.
	 * No pitch control or MaxPacketsOnly padding. */
	uint32_t peak_hz = feedback ? rate_hz + rate_hz / 100 : rate_hz;
	if (max_packet > 1023 || max_packet < 4 * ((peak_hz + 999) / 1000) ||
	    end - cs != (feedback ? 16 : 7) || cs[0] != 7 || cs[1] != 0x25 || cs[2] != 1 ||
	    cs[3] > 1 || cs[4] > 2 || (!cs[4] && uac1_le16(cs + 5)) ||
	    !uac1_pcm16_rate(fmt, rate_hz, cs[3] == 1)) {
		return false;
	}
	if (feedback) {
		const uint8_t *sync = cs + 7;
		if (iface[4] != 2 || !uac1_explicit_feedback(sync, ep[8]) ||
		    cs[4] != 0 || uac1_le16(cs + 5) != 0) {
			return false;
		}
		out->feedback_ep = ep[8];
		out->refresh_ms = (uint16_t)(1u << sync[7]);
	} else if (iface[4] != 1 || ep[8] != 0) {
		return false;
	}
	out->stream_interface = iface[2];
	out->alternate = iface[3];
	out->terminal = as[3];
	out->delay_frames = as[4];
	out->endpoint = ep[2];
	out->adaptive = ep[3] == 0x09;
	out->max_packet = max_packet;
	out->set_frequency = cs[3] == 1;
	out->lock_units = cs[4];
	out->lock_delay = uac1_le16(cs + 5);
	return true;
}

/*
 * Supply exactly one complete configuration and the negotiated bus speed
 * (not bcdUSB). A match does not mean that SET_INTERFACE, optional endpoint
 * SET_CUR(SAMPLING_FREQ), lock delay or bandwidth reservation has succeeded.
 * The caller must supply interleaved S16LE stereo at exactly rate_hz.
 */
static inline bool
annibale_uac1_match(const uint8_t *config, size_t length, uint32_t bus_bps, uint32_t rate_hz,
    struct annibale_uac1_playback *out)
{
	struct uac1_ids streams = { 0 }, terminals = { 0 };
	bool idle = false;

	if (out == NULL) {
		return false;
	}
	*out = (struct annibale_uac1_playback){ 0 };
	if (bus_bps != 12000000 || (rate_hz != 44100 && rate_hz != 48000)) {
		return false;
	}
	const uint8_t *control = uac1_check_config(config, length);
	if (control == NULL) {
		return false;
	}
	const uint8_t *end = config + length;
	if (!uac1_control_ids(control, uac1_interface_end(control, end), config[4], &streams, &terminals)) {
		return false;
	}
	for (const uint8_t *p = config + 9; p < end; p += p[0]) {
		if (p[1] != 4) {
			continue;
		}
		bool streaming = p[5] == 1 && p[6] == 2 && p[7] == 0 && uac1_has(&streams, p[2]);
		if (p[3] == 0) {
			idle = streaming && p[4] == 0 && uac1_interface_end(p, end) == p + 9;
		} else if (idle && streaming && uac1_playback_alt(p, uac1_interface_end(p, end), &terminals, rate_hz, out)) {
			out->configuration = config[5];
			out->control_interface = control[2];
			out->rate_hz = rate_hz;
			return true;
		}
	}
	return false;
}

/* Zero-based elapsed 1 ms slots from stream start, not the wrapping SOF
 * number. Difference of exact cumulative frame counts: 44.1 kHz alternates
 * nine 176-byte packets with one 180-byte packet. No floating point, drift
 * or mutable phase to lose on a skipped slot. Zero means no usable plan. */
static inline uint16_t
annibale_uac1_packet_bytes(const struct annibale_uac1_playback *plan, uint64_t slot)
{
	if (plan == NULL || plan->feedback_ep || (plan->rate_hz != 44100 && plan->rate_hz != 48000)) {
		return 0;
	}
	uint32_t n = (uint32_t)(slot % 1000);
	uint32_t bytes = 4 * (((n + 1) * plan->rate_hz) / 1000 - (n * plan->rate_hz) / 1000);
	return bytes <= plan->max_packet ? (uint16_t)bytes : 0;
}

/*
 * One cursor per alternate-setting activation. The host owns and serializes
 * it; initialize to zero on open or after a bus reset. Slots are monotonic,
 * relative to the start, not the controller's wrapping frame number.
 * Feedback describes samples per 1 ms frame in unsigned Q10.14. Pass the
 * relative slot of the IN transaction, not the time the completion ran.
 * The queue owner must restart the stream after a scheduling discontinuity.
 */
struct annibale_uac1_clock {
	uint64_t slot, received;
	uint32_t step, fraction;
};

static inline bool
annibale_uac1_feedback(const struct annibale_uac1_playback *plan, struct annibale_uac1_clock *clock,
    uint64_t received_slot, uint8_t endpoint, const uint8_t *data, size_t length)
{
	if (!plan || !clock || !data || !endpoint || endpoint != plan->feedback_ep || length != 3 ||
	    !plan->refresh_ms || (plan->rate_hz != 48000 && plan->rate_hz != 44100) ||
	    received_slot > clock->slot || (clock->step && received_slot <= clock->received) ||
	    clock->slot - received_slot >= 3u * plan->refresh_ms) {
		return false;
	}
	uint32_t rate = uac1_le24(data);
	uint32_t nominal = plan->rate_hz * 16384 / 1000;
	if (rate < nominal - nominal / 100 || rate > nominal + nominal / 100 ||
	    4 * ((rate + 16383) >> 14) > plan->max_packet) {
		return false;
	}
	clock->step = rate;
	clock->received = received_slot;
	return true;
}

/* Consume one scheduled slot, only after the caller has reserved a transfer.
 * Keep phase across feedback updates. Stop on a missing or stale clock rather
 * than feeding a free-running DAC indefinitely at an assumed rate. */
static inline uint16_t
annibale_uac1_next(const struct annibale_uac1_playback *plan, struct annibale_uac1_clock *clock)
{
	if (plan == NULL || clock == NULL || clock->slot == UINT64_MAX) {
		return 0;
	}
	uint16_t bytes;
	if (plan->feedback_ep) {
		if (!clock->step || clock->slot - clock->received >= 3u * plan->refresh_ms) {
			return 0;
		}
		uint32_t next = clock->fraction + clock->step;
		uint32_t wanted = (next >> 14) * 4;
		if (!wanted || wanted > plan->max_packet) {
			return 0;
		}
		bytes = (uint16_t)wanted;
		clock->fraction = next & 16383u;
	} else {
		bytes = annibale_uac1_packet_bytes(plan, clock->slot);
		if (!bytes) {
			return 0;
		}
	}
	clock->slot++;
	return bytes;
}

static inline uint32_t
uac1_lock_frames(const struct annibale_uac1_playback *plan, const struct annibale_uac1_clock *clock,
    uint32_t packet_frames)
{
	/* Prime clock recovery with silence, preserving the first real PCM
	 * frame even when a sample-count lock ends partway through a packet. */
	uint32_t silent = 0;
	if (clock->slot < plan->lock_delay) {
		if (plan->lock_units == 1) {
			silent = packet_frames;
		} else if (plan->lock_units == 2) {
			uint32_t sent = (uint32_t)(clock->slot * plan->rate_hz / 1000);
			if (sent < plan->lock_delay) {
				silent = plan->lock_delay - sent;
				if (silent > packet_frames) {
					silent = packet_frames;
				}
			}
		}
	}
	return silent;
}

/* Pack interleaved S16 frames for a reserved ISO OUT. The built-in mixer
 * supplies 48000 Hz. For 44100-only devices see annibale_usb_mixer.h.
 * The caller commits both cursor and source offset after successful submit.
 * No allocation or waiting on the mixer thread; underruns are explicit. */
static inline uint16_t
annibale_uac1_fill(const struct annibale_uac1_playback *plan, struct annibale_uac1_clock *clock,
    uint32_t source_hz, const int16_t *frames, uint32_t available, uint8_t *out, size_t capacity,
    uint32_t *consumed)
{
	if (consumed == NULL) {
		return 0;
	}
	*consumed = 0;
	if (!plan || !clock || source_hz != plan->rate_hz || (!frames && available) || !out) {
		return 0;
	}
	struct annibale_uac1_clock next = *clock;
	uint16_t bytes = annibale_uac1_next(plan, &next);
	if (!bytes || bytes > capacity) {
		return 0;
	}
	uint32_t silent = uac1_lock_frames(plan, clock, bytes / 4u);
	uint32_t room = bytes / 4u - silent;
	uint32_t count = available < room ? available : room;
	for (unsigned i = 0; i < bytes / 2u; ++i) {
		uint16_t sample = 0;
		if (i >= 2 * silent && i < 2 * (silent + count)) {
			sample = (uint16_t)frames[i - 2 * silent];
		}
		out[2 * i] = (uint8_t)sample;
		out[2 * i + 1] = (uint8_t)(sample >> 8);
	}
	*consumed = count;
	*clock = next;
	return bytes;
}

/* Control transfers run on the serialized host worker, never the mixer.
 * Return the actual data byte count (0 for SET_INTERFACE), negative on
 * error. setup[8] and data are valid only until control() returns. */
typedef int (*annibale_uac1_control_fn)(void *ctx, const uint8_t setup[8], uint8_t *data);

struct annibale_uac1_stream {
	struct annibale_uac1_playback plan;
	struct annibale_uac1_clock clock;
	bool selected, ready;
};

static inline bool
uac1_set_interface(annibale_uac1_control_fn control, void *ctx, uint8_t iface, uint8_t alternate)
{
	const uint8_t setup[8] = { 0x01, 11, alternate, 0, iface, 0, 0, 0 };
	return control(ctx, setup, NULL) == 0;
}

/* Cancel and drain all in-flight transfers before calling close. A failed
 * alternate reset leaves the stream disarmed but still owned: retry close
 * or release the whole object after physical disconnect and host teardown. */
static inline bool
annibale_uac1_close(struct annibale_uac1_stream *stream, annibale_uac1_control_fn control, void *ctx)
{
	if (!stream) {
		return false;
	}
	stream->ready = false;
	if (stream->selected && (!control || !uac1_set_interface(control, ctx, stream->plan.stream_interface, 0))) {
		return false;
	}
	*stream = (struct annibale_uac1_stream){ 0 };
	return true;
}

/* Start with a zeroed stream and the complete active configuration. The
 * caller owns the interface exclusively and has reserved its bandwidth.
 * Do not change the configuration of other functions on a composite DAC. */
static inline bool
annibale_uac1_open(struct annibale_uac1_stream *stream, const uint8_t *config, size_t length,
    uint32_t bus_bps, uint32_t source_hz, annibale_uac1_control_fn control, void *ctx)
{
	if (!stream || !control || stream->selected ||
	    !annibale_uac1_match(config, length, bus_bps, source_hz, &stream->plan)) {
		return false;
	}
	struct annibale_uac1_playback *plan = &stream->plan;
	stream->selected = true; /* even a timed-out SET_INTERFACE may have taken effect */
	if (!uac1_set_interface(control, ctx, plan->stream_interface, plan->alternate)) {
		goto fail;
	}
	if (plan->set_frequency) {
		const uint8_t set[8] = { 0x22, 0x01, 0, 1, plan->endpoint, 0, 3, 0 };
		const uint8_t get[8] = { 0xa2, 0x81, 0, 1, plan->endpoint, 0, 3, 0 };
		uint8_t hz[3] = { (uint8_t)source_hz, (uint8_t)(source_hz >> 8), (uint8_t)(source_hz >> 16) };
		uint8_t actual[3] = { 0 };
		/* A DAC may round even a successful SET_CUR to a different rate. */
		if (control(ctx, set, hz) != 3 || control(ctx, get, actual) != 3 ||
		    uac1_le24(actual) != source_hz) {
			goto fail;
		}
	}
	stream->clock = (struct annibale_uac1_clock){ 0 };
	stream->ready = true;
	return true;

fail:
	(void)annibale_uac1_close(stream, control, ctx);
	return false;
}

/* Nonblocking acceptance of one caller-owned DMA buffer. No reentry. A
 * rejection must leave ownership with the caller; an accepted buffer is
 * unavailable until the host signals completion. The queue is serialized
 * with feedback and stop. A slot gap needs a new epoch, not stale feedback. */
typedef bool (*annibale_uac1_iso_fn)(void *ctx, uint8_t endpoint, uint64_t slot, uint8_t *buf, uint16_t len);

static inline bool
annibale_uac1_submit(struct annibale_uac1_stream *stream, uint64_t slot, uint32_t source_hz,
    const int16_t *frames, uint32_t available, uint8_t *buf, size_t capacity,
    annibale_uac1_iso_fn submit_iso, void *ctx, uint32_t *consumed)
{
	if (!consumed) {
		return false;
	}
	*consumed = 0;
	if (!stream || !stream->ready || !submit_iso || stream->clock.slot != slot) {
		return false;
	}
	struct annibale_uac1_clock next = stream->clock;
	uint32_t count;
	uint16_t n = annibale_uac1_fill(&stream->plan, &next, source_hz, frames, available, buf, capacity, &count);
	if (!n || !submit_iso(ctx, stream->plan.endpoint, slot, buf, n)) {
		return false;
	}
	stream->clock = next;
	*consumed = count;
	return true;
}

#endif /* _ANNIBALE_USB_AUDIO_H_ */
