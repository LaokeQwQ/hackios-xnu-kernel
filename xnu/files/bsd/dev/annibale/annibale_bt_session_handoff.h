/*
 * annibale_bt_session_handoff.h: Skywalk / kernel-control teardown handoff
 * policy for annibale_bt_ios.c + annibale_bt_skywalk_state.inc.
 *
 * Root cause (GH #40-5a toggle-off / rapid reopen race):
 *   23G90 bluetoothd closes com.apple.uart.sk.bluetooth (D+19382c, invoking
 *   bt_kctl_disconnect) BEFORE joining its RX thread and calling
 *   os_channel_destroy (D+193860, invoking bt_sk_pre_disconnect and
 *   bt_sk_disconnected). During that teardown window, a rapid toggle OFF->ON
 *   or on-demand respawn passes bt_kctl_connect() and enters
 *   bt_sk_pre_connect() while the prior channel is still draining. Returning
 *   EBUSY immediately makes bluetoothd fail os_channel_create with fatal
 *   transport error 1201 (0x4b1).
 *
 * Policy:
 *   - Never block inside bt_kctl_disconnect (per bluetooth-design.md §4.2).
 *   - Track kctl ownership (kctl_up, kctl_unit) and channel owner unit
 *     (active_unit, pending_unit) under bt_ring_lock.
 *   - If the SAME live control unit opens a second concurrent channel while
 *     the channel is not closing, return EBUSY immediately (strict single-owner
 *     exclusivity).
 *   - If the existing channel is already closing OR belongs to a PREVIOUS
 *     control unit (kctl already disconnected and/or re-claimed by a newer
 *     session), wait in a bounded interruptible window (up to
 *     BT_SK_TEARDOWN_WAIT_MS = 2000 ms) woken immediately by
 *     bt_sk_disconnected() before admitting the new channel.
 */
#ifndef _ANNIBALE_BT_SESSION_HANDOFF_H_
#define _ANNIBALE_BT_SESSION_HANDOFF_H_

#ifdef KERNEL
#include <sys/errno.h>
#else
#include <errno.h>
#endif
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BT_SK_TEARDOWN_WAIT_MS      2000u
#define BT_SK_TEARDOWN_POLL_STEP_MS 50u

struct bt_handoff_state {
	bool     kctl_up;
	uint32_t kctl_unit;
	uint32_t kctl_epoch;
	bool     has_pending;
	uint32_t pending_epoch;
	bool     has_active;
	uint32_t active_epoch;
	bool     closing;
};

enum bt_handoff_action {
	BT_HANDOFF_ADMIT = 0,
	BT_HANDOFF_WAIT  = 1,
	BT_HANDOFF_EBUSY = 2,
	BT_HANDOFF_ENXIO = 3,
};

/* Called under bt_ring_lock by bt_kctl_connect(). */
static inline int
bt_handoff_kctl_claim(struct bt_handoff_state * st, uint32_t unit)
{
	if (st->kctl_up) {
		return EBUSY;
	}
	st->kctl_up = true;
	st->kctl_unit = unit;
	st->kctl_epoch++;
	if (st->kctl_epoch == 0u) {
		st->kctl_epoch = 1u;
	}
	return 0;
}

/* Called under bt_ring_lock by bt_kctl_disconnect(). Never blocks. */
static inline bool
bt_handoff_kctl_release(struct bt_handoff_state * st, uint32_t unit)
{
	if (st->kctl_up && st->kctl_unit == unit) {
		st->kctl_up = false;
		return true;
	}
	return false;
}

/*
 * Decide whether bt_sk_pre_connect() should admit, wait for prior teardown,
 * fail with EBUSY, or fail with ENXIO. Called under bt_ring_lock.
 */
static inline enum bt_handoff_action
bt_handoff_pre_connect_decide(const struct bt_handoff_state * st, bool serving)
{
	if (!serving) {
		return BT_HANDOFF_ENXIO;
	}
	if (!st->has_pending && !st->has_active && !st->closing) {
		return BT_HANDOFF_ADMIT;
	}
	if (st->closing) {
		return BT_HANDOFF_WAIT;
	}
	/*
	 * If a previous channel is still attached from an earlier kctl epoch
	 * (or after kctl disconnected), it is inside bluetoothd's
	 * close(kctl_fd) -> os_channel_destroy() window: wait for teardown.
	 */
	bool stale_active = st->has_active && (!st->kctl_up || st->active_epoch != st->kctl_epoch);
	bool stale_pending = st->has_pending && (!st->kctl_up || st->pending_epoch != st->kctl_epoch);
	if (stale_active || stale_pending) {
		return BT_HANDOFF_WAIT;
	}
	/* Same live kctl session trying to open a second concurrent channel. */
	return BT_HANDOFF_EBUSY;
}

static inline void
bt_handoff_mark_pending(struct bt_handoff_state * st)
{
	st->has_pending = true;
	st->pending_epoch = st->kctl_epoch;
}

static inline void
bt_handoff_mark_connected(struct bt_handoff_state * st)
{
	st->has_active = true;
	st->active_epoch = st->pending_epoch;
	st->has_pending = false;
	st->pending_epoch = 0u;
	st->closing = false;
}

static inline void
bt_handoff_mark_closing(struct bt_handoff_state * st, bool was_pending, bool was_active)
{
	if (was_pending) {
		st->has_pending = false;
		st->pending_epoch = 0u;
	}
	if (was_active) {
		st->closing = true;
	}
}

static inline bool
bt_handoff_mark_disconnected(struct bt_handoff_state * st, bool was_pending, bool was_active)
{
	bool changed = false;
	if (was_pending && st->has_pending) {
		st->has_pending = false;
		st->pending_epoch = 0u;
		changed = true;
	}
	if (was_active && (st->has_active || st->closing)) {
		st->has_active = false;
		st->active_epoch = 0u;
		st->closing = false;
		changed = true;
	}
	return changed;
}

#ifdef __cplusplus
}
#endif

#endif /* _ANNIBALE_BT_SESSION_HANDOFF_H_ */
