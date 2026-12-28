/*
 * /dev/annibale-ext-hid: Phase 1 external HID peripheral character device and
 * kernel transport bridge (included by bsd/dev/annibale/annibale_input.c).
 *
 * Design invariants (docs/plan/2026-12-27-external-hid-peripherals-design.md §5):
 *   1. Zero timers, zero polling, zero MMIO when idle: read() blocks on msleep()
 *      until a transport attaches/updates/detaches a device or posts an event.
 *   2. Single leaf mutex (ext_hid_lock): uiomove() and transport output callbacks
 *      always execute strictly outside ext_hid_lock.
 *   3. Root-only access (0600, suser() check). Userland ioctls SET_DEVICE and
 *      INJECT_EVENT are strictly confined to ANNIBALE_EXT_HID_TRANSPORT_VIRTUAL
 *      and cannot spoof or disturb USB or Bluetooth hardware slots.
 */

#ifndef _ANNIBALE_EXT_HID_DEV_INC_
#define _ANNIBALE_EXT_HID_DEV_INC_

#ifndef ANNIBALE_EXT_HID_HOST_TEST
#include <sys/fcntl.h>
#include <sys/ioccom.h>
#include <sys/vnode.h>
#endif
#include <sys/annibale_ext_hid.h>
#include "annibale_ext_hid_state.h"

static LCK_GRP_DECLARE(ext_hid_lck_grp, "annibale-ext-hid");
static LCK_MTX_DECLARE(ext_hid_lock, &ext_hid_lck_grp);

static struct annibale_ext_hid_table ext_hid_tbl;
static bool ext_hid_ready;
static int ext_hid_wait;
static uint64_t ext_hid_events_in;
static uint64_t ext_hid_events_out;
static uint64_t ext_hid_out_accepted;
static uint64_t ext_hid_out_rejected;

#define ANNIBALE_EXT_HID_TRANSPORT_SLOTS 4u
static annibale_ext_hid_output_fn_t ext_hid_out_cb[ANNIBALE_EXT_HID_TRANSPORT_SLOTS];
static void *ext_hid_out_ctx[ANNIBALE_EXT_HID_TRANSPORT_SLOTS];

static void
ext_hid_ensure_init_locked(void)
{
	if (!ext_hid_ready) {
		annibale_ext_hid_table_init(&ext_hid_tbl);
		ext_hid_ready = true;
	}
}

static uint32_t
ext_hid_total_queued_locked(void)
{
	uint32_t n = 0u;
	for (uint32_t i = 0u; i < ANNIBALE_EXT_HID_TOTAL_SLOTS; i++) {
		n += ext_hid_tbl.slots[i].ring.count;
	}
	return n;
}

/* ---- Kernel transport producer API (for S8 USB Host & P5 Bluetooth HID) -- */

void
annibale_ext_hid_dev_register_output_cb(uint8_t transport,
    annibale_ext_hid_output_fn_t cb, void *ctx)
{
	if (transport >= ANNIBALE_EXT_HID_TRANSPORT_SLOTS) {
		return;
	}
	lck_mtx_lock(&ext_hid_lock);
	ext_hid_ensure_init_locked();
	ext_hid_out_cb[transport] = cb;
	ext_hid_out_ctx[transport] = ctx;
	lck_mtx_unlock(&ext_hid_lock);
}

uint64_t
annibale_ext_hid_dev_set_device(const struct annibale_ext_hid_device_desc *desc)
{
	uint64_t now = mach_absolute_time();
	lck_mtx_lock(&ext_hid_lock);
	ext_hid_ensure_init_locked();
	uint32_t before = ext_hid_total_queued_locked();
	uint64_t gen = annibale_ext_hid_set_device(&ext_hid_tbl, desc, now);
	uint32_t after = ext_hid_total_queued_locked();
	bool woke = after > before;
	if (woke) {
		ext_hid_events_in += (uint64_t)(after - before);
	}
	lck_mtx_unlock(&ext_hid_lock);
	if (woke) {
		wakeup(&ext_hid_wait);
	}
	return gen;
}

uint32_t
annibale_ext_hid_dev_detach_transport(uint8_t transport)
{
	uint64_t now = mach_absolute_time();
	lck_mtx_lock(&ext_hid_lock);
	ext_hid_ensure_init_locked();
	uint32_t before = ext_hid_total_queued_locked();
	uint32_t detached = annibale_ext_hid_table_detach_transport(&ext_hid_tbl, transport, now);
	uint32_t after = ext_hid_total_queued_locked();
	bool woke = after > before;
	if (woke) {
		ext_hid_events_in += (uint64_t)(after - before);
	}
	lck_mtx_unlock(&ext_hid_lock);
	if (woke) {
		wakeup(&ext_hid_wait);
	}
	return detached;
}

bool
annibale_ext_hid_dev_submit_key(uint8_t slot, uint16_t page, uint16_t usage, bool down)
{
	uint64_t now = mach_absolute_time();
	lck_mtx_lock(&ext_hid_lock);
	ext_hid_ensure_init_locked();
	bool ok = annibale_ext_hid_submit_key(&ext_hid_tbl, slot, now, page, usage, down);
	if (ok) {
		ext_hid_events_in++;
	}
	lck_mtx_unlock(&ext_hid_lock);
	if (ok) {
		wakeup(&ext_hid_wait);
	}
	return ok;
}

bool
annibale_ext_hid_dev_submit_pointer(uint8_t slot, uint32_t buttons,
    int32_t dx_q16, int32_t dy_q16, int32_t scroll_x_q16, int32_t scroll_y_q16)
{
	uint64_t now = mach_absolute_time();
	lck_mtx_lock(&ext_hid_lock);
	ext_hid_ensure_init_locked();
	bool ok = annibale_ext_hid_submit_pointer(&ext_hid_tbl, slot, now, buttons,
	    dx_q16, dy_q16, scroll_x_q16, scroll_y_q16);
	if (ok) {
		ext_hid_events_in++;
	}
	lck_mtx_unlock(&ext_hid_lock);
	if (ok) {
		wakeup(&ext_hid_wait);
	}
	return ok;
}

bool
annibale_ext_hid_dev_submit_gamepad(uint8_t slot, uint32_t buttons_mask,
    const int32_t axes_q16[ANNIBALE_EXT_HID_MAX_GAMEPAD_AXES])
{
	uint64_t now = mach_absolute_time();
	lck_mtx_lock(&ext_hid_lock);
	ext_hid_ensure_init_locked();
	bool ok = annibale_ext_hid_submit_gamepad(&ext_hid_tbl, slot, now, buttons_mask, axes_q16);
	if (ok) {
		ext_hid_events_in++;
	}
	lck_mtx_unlock(&ext_hid_lock);
	if (ok) {
		wakeup(&ext_hid_wait);
	}
	return ok;
}

bool
annibale_ext_hid_dev_submit_gamepad_imu(uint8_t slot, bool is_gyro,
    const int32_t xyz_q16[3], uint32_t seq)
{
	uint64_t now = mach_absolute_time();
	lck_mtx_lock(&ext_hid_lock);
	ext_hid_ensure_init_locked();
	bool ok = annibale_ext_hid_submit_gamepad_imu(&ext_hid_tbl, slot, now, is_gyro, xyz_q16, seq);
	if (ok) {
		ext_hid_events_in++;
	}
	lck_mtx_unlock(&ext_hid_lock);
	if (ok) {
		wakeup(&ext_hid_wait);
	}
	return ok;
}

bool
annibale_ext_hid_dev_submit_stylus(uint8_t slot,
    const struct annibale_ext_hid_stylus_data *sample)
{
	uint64_t now = mach_absolute_time();
	lck_mtx_lock(&ext_hid_lock);
	ext_hid_ensure_init_locked();
	bool ok = annibale_ext_hid_submit_stylus(&ext_hid_tbl, slot, now, sample);
	if (ok) {
		ext_hid_events_in++;
	}
	lck_mtx_unlock(&ext_hid_lock);
	if (ok) {
		wakeup(&ext_hid_wait);
	}
	return ok;
}

/* ---- Reverse output dispatch (validates under lock, invokes unlocked) ---- */

static int
ext_hid_dispatch_output(const struct annibale_ext_hid_output *cmd)
{
	annibale_ext_hid_output_fn_t cb = NULL;
	void *cb_ctx = NULL;
	int err = 0;

	lck_mtx_lock(&ext_hid_lock);
	ext_hid_ensure_init_locked();
	int idx = annibale_ext_hid_flat_index((uint8_t)cmd->kind, (uint8_t)cmd->slot);
	if (idx < 0) {
		ext_hid_out_rejected++;
		lck_mtx_unlock(&ext_hid_lock);
		return EINVAL;
	}
	struct annibale_ext_hid_slot *s = &ext_hid_tbl.slots[idx];
	if (!s->attached) {
		ext_hid_out_rejected++;
		lck_mtx_unlock(&ext_hid_lock);
		return ENODEV;
	}
	if (s->generation != cmd->generation) {
		ext_hid_out_rejected++;
		lck_mtx_unlock(&ext_hid_lock);
		return ESTALE;
	}
	if (!annibale_ext_hid_apply_output(&ext_hid_tbl, cmd)) {
		ext_hid_out_rejected++;
		lck_mtx_unlock(&ext_hid_lock);
		return EALREADY;
	}
	ext_hid_out_accepted++;
	uint8_t tr = s->desc.transport;
	if (tr < ANNIBALE_EXT_HID_TRANSPORT_SLOTS) {
		cb = ext_hid_out_cb[tr];
		cb_ctx = ext_hid_out_ctx[tr];
	}
	lck_mtx_unlock(&ext_hid_lock);

	if (cb != NULL) {
		cb(cb_ctx, cmd);
	}
	return err;
}

/* ---- Character device callbacks (/dev/annibale-ext-hid) ------------------ */

static int
ext_hid_open(__unused dev_t dev, __unused int flags, __unused int devtype, __unused struct proc *p)
{
	if (suser(kauth_cred_get(), NULL) != 0) {
		return EPERM;
	}
	lck_mtx_lock(&ext_hid_lock);
	ext_hid_ensure_init_locked();
	lck_mtx_unlock(&ext_hid_lock);
	return 0;
}

/* Last close: clear opened_by_event_system so a restarted input26 resyncs cleanly. */
static int
ext_hid_close(__unused dev_t dev, __unused int flags, __unused int devtype, __unused struct proc *p)
{
	lck_mtx_lock(&ext_hid_lock);
	if (ext_hid_ready) {
		for (uint32_t i = 0u; i < ANNIBALE_EXT_HID_TOTAL_SLOTS; i++) {
			ext_hid_tbl.slots[i].opened_by_event_system = false;
		}
	}
	lck_mtx_unlock(&ext_hid_lock);
	return 0;
}

static int
ext_hid_read(__unused dev_t dev, struct uio *uio, int ioflag)
{
	struct annibale_ext_hid_event ev;
	int error = 0;
	int moved = 0;

	if (uio_resid(uio) < (user_ssize_t)sizeof(ev)) {
		return EINVAL;
	}
	lck_mtx_lock(&ext_hid_lock);
	ext_hid_ensure_init_locked();
	while (!annibale_ext_hid_table_pop_oldest(&ext_hid_tbl, &ev)) {
		if ((ioflag & IO_NDELAY) != 0) {
			lck_mtx_unlock(&ext_hid_lock);
			return EAGAIN;
		}
		error = msleep(&ext_hid_wait, &ext_hid_lock, PZERO | PCATCH, "annibale-ext-hid", NULL);
		if (error != 0) {
			lck_mtx_unlock(&ext_hid_lock);
			return error;
		}
	}

	for (;;) {
		ext_hid_events_out++;
		lck_mtx_unlock(&ext_hid_lock);
		error = uiomove((caddr_t)&ev, (int)sizeof(ev), uio);
		lck_mtx_lock(&ext_hid_lock);
		if (error != 0) {
			break;
		}
		moved++;
		if (uio_resid(uio) < (user_ssize_t)sizeof(ev)) {
			break;
		}
		if (!annibale_ext_hid_table_pop_oldest(&ext_hid_tbl, &ev)) {
			break;
		}
	}
	lck_mtx_unlock(&ext_hid_lock);
	return moved > 0 ? 0 : error;
}

static int
ext_hid_write(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	if (suser(kauth_cred_get(), NULL) != 0) {
		return EPERM;
	}
	if (uio_resid(uio) < (user_ssize_t)sizeof(struct annibale_ext_hid_output)) {
		return EINVAL;
	}
	int moved = 0;
	while (uio_resid(uio) >= (user_ssize_t)sizeof(struct annibale_ext_hid_output)) {
		struct annibale_ext_hid_output cmd;
		int error = uiomove((caddr_t)&cmd, (int)sizeof(cmd), uio);
		if (error != 0) {
			return moved > 0 ? 0 : error;
		}
		int rc = ext_hid_dispatch_output(&cmd);
		if (rc != 0 && rc != EALREADY) {
			return moved > 0 ? 0 : rc;
		}
		moved++;
	}
	return 0;
}

static int
ext_hid_ioctl_inject_virtual(const struct annibale_ext_hid_event *ev)
{
	uint64_t now = mach_absolute_time();
	lck_mtx_lock(&ext_hid_lock);
	ext_hid_ensure_init_locked();
	int idx = annibale_ext_hid_flat_index((uint8_t)ev->kind, (uint8_t)ev->slot);
	if (idx < 0) {
		lck_mtx_unlock(&ext_hid_lock);
		return EINVAL;
	}
	struct annibale_ext_hid_slot *s = &ext_hid_tbl.slots[idx];
	if (!s->attached) {
		lck_mtx_unlock(&ext_hid_lock);
		return ENODEV;
	}
	if (s->desc.transport != ANNIBALE_EXT_HID_TRANSPORT_VIRTUAL) {
		lck_mtx_unlock(&ext_hid_lock);
		return EPERM;
	}
	if (ev->generation != 0u && s->generation != ev->generation) {
		lck_mtx_unlock(&ext_hid_lock);
		return ESTALE;
	}

	uint32_t before = ext_hid_total_queued_locked();
	bool ok = false;
	switch (ev->op) {
	case ANNIBALE_EXT_HID_OP_KEY:
		if (ev->kind != ANNIBALE_EXT_HID_KIND_KEYBOARD) {
			lck_mtx_unlock(&ext_hid_lock);
			return EINVAL;
		}
		ok = annibale_ext_hid_submit_key(&ext_hid_tbl, (uint8_t)ev->slot, now,
		    ev->u.key.usage_page, ev->u.key.usage, ev->u.key.down != 0u);
		break;
	case ANNIBALE_EXT_HID_OP_POINTER_REL:
		if (ev->kind != ANNIBALE_EXT_HID_KIND_POINTER) {
			lck_mtx_unlock(&ext_hid_lock);
			return EINVAL;
		}
		ok = annibale_ext_hid_submit_pointer(&ext_hid_tbl, (uint8_t)ev->slot, now,
		    ev->u.pointer.button_mask, ev->u.pointer.dx_q16, ev->u.pointer.dy_q16, 0, 0);
		break;
	case ANNIBALE_EXT_HID_OP_POINTER_SCROLL:
		if (ev->kind != ANNIBALE_EXT_HID_KIND_POINTER) {
			lck_mtx_unlock(&ext_hid_lock);
			return EINVAL;
		}
		ok = annibale_ext_hid_submit_pointer(&ext_hid_tbl, (uint8_t)ev->slot, now,
		    s->ptr_buttons, 0, 0, ev->u.pointer.scroll_x_q16, ev->u.pointer.scroll_y_q16);
		break;
	case ANNIBALE_EXT_HID_OP_GAMEPAD_STATE:
		if (ev->kind != ANNIBALE_EXT_HID_KIND_GAMEPAD) {
			lck_mtx_unlock(&ext_hid_lock);
			return EINVAL;
		}
		ok = annibale_ext_hid_submit_gamepad(&ext_hid_tbl, (uint8_t)ev->slot, now,
		    ev->u.gamepad.buttons_mask, ev->u.gamepad.axes_q16);
		break;
	case ANNIBALE_EXT_HID_OP_GAMEPAD_IMU:
		if (ev->kind != ANNIBALE_EXT_HID_KIND_GAMEPAD) {
			lck_mtx_unlock(&ext_hid_lock);
			return EINVAL;
		}
		ok = annibale_ext_hid_submit_gamepad_imu(&ext_hid_tbl, (uint8_t)ev->slot, now,
		    (ev->flags & ANNIBALE_EXT_HID_EV_GYRO_SAMPLE) != 0u,
		    ev->u.imu.xyz_q16, ev->u.imu.sequence);
		break;
	case ANNIBALE_EXT_HID_OP_STYLUS_SAMPLE:
		if (ev->kind != ANNIBALE_EXT_HID_KIND_STYLUS) {
			lck_mtx_unlock(&ext_hid_lock);
			return EINVAL;
		}
		ok = annibale_ext_hid_submit_stylus(&ext_hid_tbl, (uint8_t)ev->slot, now,
		    &ev->u.stylus);
		break;
	default:
		lck_mtx_unlock(&ext_hid_lock);
		return EINVAL;
	}
	uint32_t after = ext_hid_total_queued_locked();
	bool woke = ok || (after > before);
	if (after > before) {
		ext_hid_events_in += (uint64_t)(after - before);
	}
	lck_mtx_unlock(&ext_hid_lock);
	if (woke) {
		wakeup(&ext_hid_wait);
	}
	return 0;
}

static int
ext_hid_ioctl(__unused dev_t dev, u_long command, caddr_t data, __unused int flags, __unused struct proc *p)
{
	if (suser(kauth_cred_get(), NULL) != 0) {
		return EPERM;
	}
	switch (command) {
	case ANNIBALE_EXT_HID_IOC_GET_SLOT: {
		struct annibale_ext_hid_slot_query *q =
		    (struct annibale_ext_hid_slot_query *)(void *)data;
		int idx = annibale_ext_hid_flat_index(q->kind, q->slot);
		if (idx < 0) {
			return EINVAL;
		}
		lck_mtx_lock(&ext_hid_lock);
		ext_hid_ensure_init_locked();
		const struct annibale_ext_hid_slot *s = &ext_hid_tbl.slots[idx];
		q->generation = s->generation;
		q->attached = s->attached ? 1u : 0u;
		q->opened = s->opened_by_event_system ? 1u : 0u;
		q->desc = s->desc;
		lck_mtx_unlock(&ext_hid_lock);
		return 0;
	}
	case ANNIBALE_EXT_HID_IOC_MARK_OPENED: {
		const struct annibale_ext_hid_mark_opened *req =
		    (const struct annibale_ext_hid_mark_opened *)(const void *)data;
		if (annibale_ext_hid_flat_index(req->kind, req->slot) < 0) {
			return EINVAL;
		}
		lck_mtx_lock(&ext_hid_lock);
		ext_hid_ensure_init_locked();
		bool ok = annibale_ext_hid_mark_opened(&ext_hid_tbl, req->kind, req->slot, req->generation);
		lck_mtx_unlock(&ext_hid_lock);
		return ok ? 0 : ESTALE;
	}
	case ANNIBALE_EXT_HID_IOC_SEND_OUTPUT: {
		const struct annibale_ext_hid_output *cmd =
		    (const struct annibale_ext_hid_output *)(const void *)data;
		return ext_hid_dispatch_output(cmd);
	}
	case ANNIBALE_EXT_HID_IOC_GET_STATS: {
		struct annibale_ext_hid_stats *st =
		    (struct annibale_ext_hid_stats *)(void *)data;
		lck_mtx_lock(&ext_hid_lock);
		ext_hid_ensure_init_locked();
		st->attached_mask = annibale_ext_hid_table_attached_mask(&ext_hid_tbl);
		st->events_in = ext_hid_events_in;
		st->events_out = ext_hid_events_out;
		annibale_ext_hid_table_ring_totals(&ext_hid_tbl, &st->coalesced, &st->dropped);
		st->output_accepted = ext_hid_out_accepted;
		st->output_rejected = ext_hid_out_rejected;
		lck_mtx_unlock(&ext_hid_lock);
		return 0;
	}
	case ANNIBALE_EXT_HID_IOC_SET_DEVICE: {
		struct annibale_ext_hid_set_device_req *req =
		    (struct annibale_ext_hid_set_device_req *)(void *)data;
		if (!annibale_ext_hid_desc_valid(&req->desc)) {
			return EINVAL;
		}
		if (req->desc.present != 0u &&
		    req->desc.transport != ANNIBALE_EXT_HID_TRANSPORT_VIRTUAL) {
			return EPERM;
		}
		int idx = annibale_ext_hid_flat_index(req->desc.kind, req->desc.slot);
		if (idx < 0) {
			return EINVAL;
		}
		uint64_t now = mach_absolute_time();
		lck_mtx_lock(&ext_hid_lock);
		ext_hid_ensure_init_locked();
		const struct annibale_ext_hid_slot *s = &ext_hid_tbl.slots[idx];
		if (s->attached && s->desc.transport != ANNIBALE_EXT_HID_TRANSPORT_VIRTUAL) {
			lck_mtx_unlock(&ext_hid_lock);
			return EPERM;
		}
		uint32_t before = ext_hid_total_queued_locked();
		req->generation = annibale_ext_hid_set_device(&ext_hid_tbl, &req->desc, now);
		req->reserved = 0u;
		uint32_t after = ext_hid_total_queued_locked();
		bool woke = after > before;
		if (woke) {
			ext_hid_events_in += (uint64_t)(after - before);
		}
		lck_mtx_unlock(&ext_hid_lock);
		if (woke) {
			wakeup(&ext_hid_wait);
		}
		return 0;
	}
	case ANNIBALE_EXT_HID_IOC_INJECT_EVENT:
		return ext_hid_ioctl_inject_virtual(
		    (const struct annibale_ext_hid_event *)(const void *)data);
	default:
		return ENOTTY;
	}
}

static const struct cdevsw ext_hid_cdevsw = {
	.d_open = ext_hid_open, .d_close = ext_hid_close, .d_read = ext_hid_read,
	.d_write = ext_hid_write, .d_ioctl = ext_hid_ioctl, .d_stop = eno_stop,
	.d_reset = eno_reset, .d_select = eno_select, .d_mmap = eno_mmap,
	.d_strategy = eno_strat, .d_type = 0
};

static void
annibale_ext_hid_init(void)
{
	lck_mtx_lock(&ext_hid_lock);
	ext_hid_ensure_init_locked();
	lck_mtx_unlock(&ext_hid_lock);

	int major = cdevsw_add(-1, &ext_hid_cdevsw);
	if (major < 0 ||
	    devfs_make_node(makedev(major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL,
	        0600, "annibale-ext-hid") == NULL) {
		printf("annibale-ext-hid: cannot create the device\n");
	}
}

#endif /* _ANNIBALE_EXT_HID_DEV_INC_ */
