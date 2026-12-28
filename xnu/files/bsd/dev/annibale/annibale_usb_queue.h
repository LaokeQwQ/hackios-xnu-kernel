#ifndef _ANNIBALE_USB_QUEUE_H_
#define _ANNIBALE_USB_QUEUE_H_

/*
 * Bounded UAC1 ISO OUT queue. One serialized USB worker owns a zeroed
 * queue across opens. The host supplies an exclusive pool of independent
 * DMA buffers, pins them through close and dispatches completions to that
 * worker. No sleeping, locking, allocation or MMIO in the packet path.
 *
 * Each accepted transfer needs exactly one completion (including cancel).
 * A timeout alone cannot return a DMA buffer. Do not clear/free the queue
 * until the host has stopped all callbacks, including feedback IN.
 */
#include "annibale_usb_mixer.h"

#define ANNIBALE_UAC1_DEPTH 8u
#define ANNIBALE_UAC1_MAX_BYTES (49u * 4u)

struct annibale_uac1_ticket {
	uint64_t epoch, slot;
	unsigned index;
};

struct annibale_uac1_buffer {
	uint8_t *data;
	size_t capacity;
};

struct annibale_uac1_entry {
	struct annibale_uac1_buffer buffer;
	uint64_t slot;
	uint16_t bytes;  /* zero means not owned by the controller */
};

enum annibale_uac1_state {
	UAC1_CLOSED, UAC1_PLAYING, UAC1_FLUSHING, UAC1_DRAINING, UAC1_FAILED, UAC1_DETACHED
};

struct annibale_uac1_queue {
	struct annibale_uac1_mixer mixer;
	struct annibale_uac1_entry entries[ANNIBALE_UAC1_DEPTH];
	uint64_t epoch;
	unsigned depth, pending, tail_frames;
	enum annibale_uac1_state state;
};

/* Copy the ticket by value. On false the controller took no ownership and
 * must not post a completion. On true complete asynchronously, never inline. */
typedef bool (*annibale_uac1_out_fn)(void *ctx, struct annibale_uac1_ticket ticket,
    uint8_t endpoint, uint8_t *data, uint16_t bytes);

static inline bool
annibale_uac1_queue_open(struct annibale_uac1_queue *q,
    const struct annibale_uac1_buffer *pool, unsigned depth,
    const uint8_t *config, size_t length, uint32_t bus_bps,
    annibale_uac1_control_fn control, void *ctx)
{
	if (!q || !pool || !depth || depth > ANNIBALE_UAC1_DEPTH ||
	    q->state != UAC1_CLOSED || q->pending || q->epoch == UINT64_MAX) {
		return false;
	}
	for (unsigned i = 0; i < depth; ++i) {
		uintptr_t start = (uintptr_t)pool[i].data;
		if (!start || pool[i].capacity < ANNIBALE_UAC1_MAX_BYTES ||
		    pool[i].capacity > UINTPTR_MAX - start) {
			return false;
		}
		for (unsigned j = 0; j < i; ++j) {
			uintptr_t other = (uintptr_t)pool[j].data;
			if (start < other + pool[j].capacity && other < start + pool[i].capacity) {
				return false;
			}
		}
	}
	if (!annibale_uac1_open_mixer(&q->mixer, config, length, bus_bps, control, ctx)) {
		/* Failed alternate rollback retains ownership until close succeeds. */
		if (q->mixer.stream.selected) {
			q->state = UAC1_FAILED;
		}
		return false;
	}
	++q->epoch;
	q->depth = depth;
	for (unsigned i = 0; i < depth; ++i) {
		q->entries[i].buffer = pool[i];
	}
	q->state = UAC1_PLAYING;
	return true;
}

static inline bool
annibale_uac1_queue_feedback(struct annibale_uac1_queue *q, uint64_t epoch,
    uint64_t received_slot, uint8_t endpoint, const uint8_t *data, size_t length)
{
	return q && q->epoch == epoch && (q->state == UAC1_PLAYING || q->state == UAC1_FLUSHING) &&
	       annibale_uac1_feedback(&q->mixer.stream.plan, &q->mixer.stream.clock,
	       received_slot, endpoint, data, length);
}

struct uac1_queue_offer {
	struct annibale_uac1_ticket ticket;
	annibale_uac1_out_fn submit_iso;
	void *ctx;
};

static inline bool
uac1_queue_enqueue(void *opaque, uint8_t ep, uint64_t slot, uint8_t *data, uint16_t bytes)
{
	struct uac1_queue_offer *o = (struct uac1_queue_offer *)opaque;
	return slot == o->ticket.slot && o->submit_iso(o->ctx, o->ticket, ep, data, bytes);
}

/* Supply consecutive stream-relative millisecond slots. Backpressure,
 * absent feedback and an enqueue refusal never advance the clock or FIR.
 * During FLUSHING call with no source until the state becomes DRAINING. */
static inline bool
annibale_uac1_queue_submit(struct annibale_uac1_queue *q, uint64_t slot,
    const int16_t *pcm, uint32_t available, annibale_uac1_out_fn submit_iso, void *ctx, uint32_t *consumed)
{
	if (!consumed) {
		return false;
	}
	*consumed = 0;
	if (!q || !submit_iso || q->pending >= q->depth ||
	    (q->state != UAC1_PLAYING && q->state != UAC1_FLUSHING) ||
	    (q->state == UAC1_FLUSHING && available)) {
		return false;
	}
	struct annibale_uac1_demand demand;
	if (!annibale_uac1_mixer_demand(&q->mixer, slot, &demand)) {
		return false;
	}
	unsigned index = 0;
	while (index < q->depth && q->entries[index].bytes) {
		++index;
	}
	if (index == q->depth) {
		return false;
	}
	struct annibale_uac1_entry *entry = &q->entries[index];
	struct uac1_queue_offer offer = { { q->epoch, slot, index }, submit_iso, ctx };
	if (!annibale_uac1_submit_mixer(&q->mixer, slot, pcm, available, entry->buffer.data,
	    entry->buffer.capacity, uac1_queue_enqueue, &offer, consumed)) {
		return false;
	}
	entry->slot = slot;
	entry->bytes = demand.bytes;
	++q->pending;
	if (q->mixer.stream.plan.rate_hz == 44100 || q->mixer.follow_feedback) {
		if (*consumed) {
			q->tail_frames = 128;
		}
		/* The mixer consumes real input before underrun padding. Lock
		 * silence is excluded from demand, so it cannot drain history. */
		unsigned zeros = demand.source_frames - *consumed;
		q->tail_frames = q->tail_frames > zeros ? q->tail_frames - zeros : 0;
		if (!q->tail_frames && q->state == UAC1_FLUSHING) {
			q->state = UAC1_DRAINING;
		}
	}
	return true;
}

/* Returns true iff a still-owned buffer was returned. Check state for a
 * transport error. Epoch AND slot distinguish reopen and same-index reuse. */
static inline bool
annibale_uac1_queue_complete(struct annibale_uac1_queue *q, struct annibale_uac1_ticket ticket,
    bool success, size_t actual)
{
	if (!q || !q->pending || ticket.epoch != q->epoch || ticket.index >= q->depth) {
		return false;
	}
	struct annibale_uac1_entry *entry = &q->entries[ticket.index];
	if (!entry->bytes || entry->slot != ticket.slot) {
		return false;
	}
	if ((!success || actual != entry->bytes) && q->state != UAC1_DETACHED) {
		q->state = UAC1_FAILED;
	}
	entry->bytes = 0;
	--q->pending;
	return true;
}

static inline void
annibale_uac1_queue_finish(struct annibale_uac1_queue *q)
{
	if (q && q->state == UAC1_PLAYING) {
		q->state = q->tail_frames ? UAC1_FLUSHING : UAC1_DRAINING;
	}
}

/* The host cancels remaining transfers and returns their tickets. Stop
 * without flushing on a stream error, or on a real physical disconnect.
 * A disconnect permanently forbids control requests in this epoch. */
static inline void
annibale_uac1_queue_abort(struct annibale_uac1_queue *q, bool detached)
{
	if (q && q->state != UAC1_CLOSED && q->state != UAC1_DETACHED) {
		q->state = detached ? UAC1_DETACHED : UAC1_FAILED;
	}
}

/* Stop and drain feedback IN on the host before calling. Repeated close
 * can retry a failed SET_INTERFACE(0) but cannot discard pending OUTs. */
static inline bool
annibale_uac1_queue_close(struct annibale_uac1_queue *q, annibale_uac1_control_fn control, void *ctx)
{
	if (!q || q->pending || q->state == UAC1_PLAYING || q->state == UAC1_FLUSHING) {
		return false;
	}
	if (q->state == UAC1_CLOSED) {
		return true;
	}
	if (q->state != UAC1_DETACHED && !annibale_uac1_close_mixer(&q->mixer, control, ctx)) {
		q->state = UAC1_FAILED;
		return false;
	}
	uint64_t epoch = q->epoch;
	*q = (struct annibale_uac1_queue){ 0 };
	q->epoch = epoch;
	return true;
}

#endif /* _ANNIBALE_USB_QUEUE_H_ */
