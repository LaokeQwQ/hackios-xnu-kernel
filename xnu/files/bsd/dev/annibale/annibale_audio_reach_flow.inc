/* Local PCM handoff, prefill and bounded transport recovery.
 * Included after the graph and DMA helpers in annibale_audio_reach.c. */

static uint32_t reach_audio_sink(const int16_t *frames, uint32_t count);

/* audio_lock excludes writers. Marking a slot starts under the same spin
 * lock as pulling PCM, before processing it or posting the DMA request.
 * Only real input counts: silence for warm-up and amp idle must not hold
 * off the next route for the entire quiet period. Never release a DSP slot
 * here; it belongs to the feeder until a rejection or completion. */
bool
annibale_audio_reach_end_route(annibale_audio_sink_t sink)
{
	if (sink != reach_audio_sink) {
		return true;
	}
	lck_spin_lock(audio_spin_lock);
	ring_tail = ring_head;
	bool ready = reach_program_mask == 0;
	lck_spin_unlock(audio_spin_lock);
	return ready;
}

/* Use one decision for consumption and the post-assert_wait recheck.
 * A very short sound must still play if no more frames arrive: wait at
 * most one period to assemble it, then permit draining the tail. */
static bool
reach_pcm_ready(uint32_t backlog, uint32_t inflight, uint32_t prefill, uint64_t *until)
{
	if (!prefill || (!backlog && !inflight)) {
		*until = 0;
		reach_lowlat_primed = false;
	} else if (!reach_lowlat_primed && backlog) {
		if (*until == 0) {
			clock_interval_to_deadline(20, NSEC_PER_MSEC, until);
		}
		uint64_t now;
		clock_get_uptime(&now);
		if (backlog < prefill && now < *until) {
			return false;
		}
		reach_lowlat_primed = true;
	}
	return backlog >= PERIOD_FRAMES || (backlog != 0 && inflight == 0);
}

/* A short cue followed by a parked graph may produce no further PCM
 * for minutes. Count elapsed uptime, not periods, and never wake just
 * to retry: the next non-silent block checks this deadline. */
static bool
reach_start_amplifier(uint64_t *retry_after, uint32_t *quiet)
{
	bool powered = annibale_audio_amp_power(true);
	if (powered) {
		*quiet = 0;
	} else {
		clock_interval_to_deadline(AMP_RETRY_MS, NSEC_PER_MSEC, retry_after);
	}
	say("damp: smart amplifier %s\n", powered ? "powered on" : "did not start; continuing");
	return powered;
}

/* Never recycle DMA memory after ambiguous completion, synchronous
 * timeout or failed STOP. A refused asynchronous submission owns no slot;
 * an explicit error completion returns only its own identified slot. */
static bool
reach_park_failed_stream(bool permit_restart)
{
	__atomic_store_n(&reach_stream_active, false, __ATOMIC_RELAXED);
	bool off = annibale_audio_amp_power(false);
	bool stopped = run_graphs(false);
	lck_spin_lock(audio_spin_lock);
	bool safe = permit_restart && off && stopped && !reach_sync_mode &&
	    !in_flight_mask && !__atomic_load_n(&reach_bad_completion, __ATOMIC_ACQUIRE);
	if (safe) {
		ring_tail = ring_head; /* discard rather than replay stale call/media data */
		__atomic_store_n(&reach_write_failed, false, __ATOMIC_RELEASE);
	}
	lck_spin_unlock(audio_spin_lock);
	if (!safe) {
		say("PCM transport failure; playback stopped\n");
		thread_terminate(current_thread());
		return false;
	}
	say("PCM transport parked; waiting for fresh audio\n");
	return true;
}
