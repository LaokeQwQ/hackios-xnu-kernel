#ifndef _ANNIBALE_USB_MIXER_H_
#define _ANNIBALE_USB_MIXER_H_

/*
 * Bridge the 48 kHz S16 stereo mixer (sys/annibale_audio.h) to a UAC1
 * playback stream. The host worker owns one zero-initialized bridge per
 * stream and serializes submit, feedback, drain and close. USB feedback
 * still drives the packet length. This fixed ratio converter does not
 * regulate the source FIFO against drift of a separate hardware clock.
 */
#include "annibale_usb_audio.h"
#include "annibale_usb_fir.inc"

struct annibale_uac1_src {
	int16_t samples[128][2];
	unsigned next, phase;
};

struct annibale_uac1_mixer {
	struct annibale_uac1_stream stream;
	struct annibale_uac1_src src;
};

/* Let the host reserve the correct endpoint before issuing SET_INTERFACE.
 * Always prefer exact-rate playback, even if a 44.1 kHz alt comes first. */
static inline bool
annibale_uac1_match_mixer(const uint8_t *config, size_t length, uint32_t bus_bps,
    struct annibale_uac1_playback *plan)
{
	return annibale_uac1_match(config, length, bus_bps, 48000, plan) ||
	       annibale_uac1_match(config, length, bus_bps, 44100, plan);
}

static inline bool
annibale_uac1_open_mixer(struct annibale_uac1_mixer *m, const uint8_t *config, size_t length,
    uint32_t bus_bps, annibale_uac1_control_fn control, void *ctx)
{
	struct annibale_uac1_playback plan;

	if (!m || !annibale_uac1_match_mixer(config, length, bus_bps, &plan) ||
	    !annibale_uac1_open(&m->stream, config, length, bus_bps, plan.rate_hz, control, ctx)) {
		return false; /* never retry another rate after a failed control request */
	}
	m->src = (struct annibale_uac1_src){ 0 };
	return true;
}

/* To play out the FIR tail, keep submitting with available == 0 for 128
 * source frames before draining the USB queue. Close discards any tail. */
static inline bool
annibale_uac1_close_mixer(struct annibale_uac1_mixer *m, annibale_uac1_control_fn control, void *ctx)
{
	if (!m) {
		return false;
	}
	m->src = (struct annibale_uac1_src){ 0 };
	return annibale_uac1_close(&m->stream, control, ctx);
}

static inline int16_t
uac1_sample_q15(int64_t sum)
{
	/* C division truncates toward zero. Round the magnitude first so a
	 * negative half-step and its positive counterpart remain symmetric. */
	bool negative = sum < 0;
	uint64_t magnitude = negative ? (uint64_t)(-(sum + 1)) + 1u : (uint64_t)sum;
	uint64_t rounded = (magnitude + 16384u) / 32768u;
	int64_t sample = negative ? -(int64_t)rounded : (int64_t)rounded;
	return (int16_t)(sample < -32768 ? -32768 : sample > 32767 ? 32767 : sample);
}

/*
 * Per output frame consume floor((n+1)*160/147) - floor(n*160/147)
 * input frames. The 128-tap kernel is centred 64 - phase/147 input
 * frames behind the newest sample, about 1.33 ms. The fractional delay
 * advances with the output stream across all packet boundaries. The
 * second half of the phase bank reverses the corresponding first half.
 * Each Q15 row sums to 32768. 128 products per channel require int64_t.
 */
static inline uint32_t
uac1_convert_44100(struct annibale_uac1_src *src, const int16_t *pcm, uint32_t available,
    int16_t *out, uint32_t frames)
{
	uint32_t used = 0;
	for (uint32_t n = 0; n < frames; ++n) {
		src->phase += 160;
		while (src->phase >= 147) {
			src->phase -= 147;
			int16_t *pair = src->samples[src->next];
			if (used < available) {
				pair[0] = pcm[2 * used];
				pair[1] = pcm[2 * used + 1];
				++used;
			} else {
				/* Advance through missing data as silence, retaining the FIR tail. */
				pair[0] = pair[1] = 0;
			}
			src->next = (src->next + 1) & 127;
		}
		bool reverse = src->phase > 73;
		const int16_t *row = uac1_fir[reverse ? 147 - src->phase : src->phase];
		unsigned at = reverse ? src->next : (src->next - 1) & 127;
		unsigned step = reverse ? 1 : 127;
		int64_t left = 0, right = 0;
		for (unsigned k = 0; k < 128; ++k) {
			left += (int32_t)row[k] * src->samples[at][0];
			right += (int32_t)row[k] * src->samples[at][1];
			at = (at + step) & 127;
		}
		out[2 * n] = uac1_sample_q15(left);
		out[2 * n + 1] = uac1_sample_q15(right);
	}
	return used;
}

/* A zero source demand is valid during clock lock. A false return means
 * the next slot cannot be scheduled yet. Keep the worker serialized
 * between querying this preview and submitting the corresponding packet. */
struct annibale_uac1_demand {
	uint16_t bytes;
	uint16_t output_frames; /* excludes clock-lock silence */
	uint16_t source_frames; /* includes frames that underrun would zero-fill */
};

static inline bool
annibale_uac1_mixer_demand(const struct annibale_uac1_mixer *m, uint64_t slot,
    struct annibale_uac1_demand *demand)
{
	if (!demand) {
		return false;
	}
	*demand = (struct annibale_uac1_demand){ 0 };
	if (!m || !m->stream.ready || m->stream.clock.slot != slot) {
		return false;
	}
	const struct annibale_uac1_stream *s = &m->stream;
	struct annibale_uac1_clock clock = s->clock;
	uint16_t bytes = annibale_uac1_next(&s->plan, &clock);
	if (!bytes) {
		return false;
	}
	uint32_t output = bytes / 4u - uac1_lock_frames(&s->plan, &s->clock, bytes / 4u);
	uint32_t input = output;
	if (s->plan.rate_hz == 44100) {
		/* At +1% feedback, ceil(44.541) = 45 stereo frames per slot. */
		if (bytes > 45 * 4) {
			return false;
		}
		input = (m->src.phase + output * 160) / 147;
	} else if (s->plan.rate_hz != 48000 || bytes > 49 * 4) {
		return false;
	}
	demand->bytes = bytes;
	demand->output_frames = (uint16_t)output;
	demand->source_frames = (uint16_t)input;
	return true;
}

/* The mixer supplies interleaved S16 stereo at 48 kHz. consumed counts
 * actual source frames, excluding underrun padding and device lock time.
 * The caller retains any unused frames for the next packet. */
static inline bool
annibale_uac1_submit_mixer(struct annibale_uac1_mixer *m, uint64_t slot,
    const int16_t *pcm, uint32_t available, uint8_t *buf, size_t capacity,
    annibale_uac1_iso_fn enqueue, void *ctx, uint32_t *consumed)
{
	if (!consumed) {
		return false;
	}
	*consumed = 0;
	if (!m || !m->stream.ready || !enqueue || !buf || (!pcm && available) || m->stream.clock.slot != slot) {
		return false;
	}
	struct annibale_uac1_stream *s = &m->stream;
	if (s->plan.rate_hz == 48000) {
		return annibale_uac1_submit(s, slot, 48000, pcm, available, buf, capacity, enqueue, ctx, consumed);
	}
	struct annibale_uac1_demand demand;
	if (!annibale_uac1_mixer_demand(m, slot, &demand) || demand.bytes > capacity) {
		return false;
	}
	/* Convert only the part of this packet that can play. The common
	 * submit function adds its clock-lock prefix when packing the PCM. */
	uint32_t count = demand.output_frames;
	int16_t converted[2 * 45];
	struct annibale_uac1_src next = m->src;
	uint32_t used = uac1_convert_44100(&next, pcm, available, converted, count);
	uint32_t queued;
	if (!annibale_uac1_submit(s, slot, 44100, converted, count, buf, capacity, enqueue, ctx, &queued)) {
		return false;
	}
	/* Only the accepted submission owns these source frames. */
	m->src = next;
	*consumed = used;
	return true;
}

#endif /* _ANNIBALE_USB_MIXER_H_ */
