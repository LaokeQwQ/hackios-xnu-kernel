/* SPDX-License-Identifier: MIT */
/*
 * annibale_usb_mtp.c -- XNU /dev/annibale-mtp character device & read-only telemetry
 * for SM8750 / annibale USB Still Image / MTP 1.1 (ported from ref-nx789j).
 */
#include "annibale_usb_mtp.h"

#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <miscfs/devfs/devfs.h>
#include <sys/conf.h>
#include <sys/errno.h>
#include <sys/fcntl.h>
#include <sys/proc.h>
#include <sys/sysctl.h>
#include <sys/systm.h>
#include <sys/uio.h>
#include <sys/vnode.h>

/*
 * Registered USB gadget MTP transport operations (NULL until a DWC3 MTP gadget
 * transport calls annibale_mtp_register_transport()). Using a runtime ops pointer
 * avoids undefined weak extern symbols in static Mach-O kernel links.
 */
static const struct annibale_mtp_transport_ops *annmtp_ops;

static inline const struct annibale_mtp_transport_ops *
mtp_tr(void)
{
	return __atomic_load_n(&annmtp_ops, __ATOMIC_ACQUIRE);
}

static inline int mtp_tr_enabled(void) {
	const struct annibale_mtp_transport_ops *o = mtp_tr();
	return (o && o->enabled) ? o->enabled() : 0;
}
static inline int mtp_tr_active(void) {
	const struct annibale_mtp_transport_ops *o = mtp_tr();
	return (o && o->active) ? o->active() : 0;
}
static inline uint32_t mtp_tr_mps(void) {
	const struct annibale_mtp_transport_ops *o = mtp_tr();
	return (o && o->max_packet) ? o->max_packet() : 512u;
}
static inline uint32_t mtp_tr_gen(void) {
	const struct annibale_mtp_transport_ops *o = mtp_tr();
	return (o && o->generation) ? o->generation() : 0u;
}
static inline uint32_t mtp_tr_cancel_seq(void) {
	const struct annibale_mtp_transport_ops *o = mtp_tr();
	return (o && o->cancel_seq) ? o->cancel_seq() : 0u;
}
static inline uint32_t mtp_tr_cancel_txid(void) {
	const struct annibale_mtp_transport_ops *o = mtp_tr();
	return (o && o->cancel_txid) ? o->cancel_txid() : 0u;
}
static inline size_t mtp_tr_rx_pending(void) {
	const struct annibale_mtp_transport_ops *o = mtp_tr();
	return (o && o->rx_pending) ? o->rx_pending() : 0u;
}
static inline size_t mtp_tr_tx_free(void) {
	const struct annibale_mtp_transport_ops *o = mtp_tr();
	return (o && o->tx_free) ? o->tx_free() : 0u;
}
static inline size_t mtp_tr_tx_pending(void) {
	const struct annibale_mtp_transport_ops *o = mtp_tr();
	return (o && o->tx_pending) ? o->tx_pending() : 0u;
}
static inline int mtp_tr_tx_idle(void) {
	const struct annibale_mtp_transport_ops *o = mtp_tr();
	return (o && o->tx_idle) ? o->tx_idle() : 1;
}
static inline size_t mtp_tr_read(uint8_t *d, size_t n) {
	const struct annibale_mtp_transport_ops *o = mtp_tr();
	return (o && o->read) ? o->read(d, n) : 0u;
}
static inline size_t mtp_tr_write(const uint8_t *s, size_t n) {
	const struct annibale_mtp_transport_ops *o = mtp_tr();
	return (o && o->write) ? o->write(s, n) : 0u;
}
static inline void mtp_tr_flush(void) {
	const struct annibale_mtp_transport_ops *o = mtp_tr();
	if (o && o->flush) o->flush();
}
static inline void mtp_tr_request_zlp(void) {
	const struct annibale_mtp_transport_ops *o = mtp_tr();
	if (o && o->request_zlp) o->request_zlp();
}
static inline int mtp_tr_send_event(const uint8_t *b, size_t n) {
	const struct annibale_mtp_transport_ops *o = mtp_tr();
	return (o && o->send_event) ? o->send_event(b, n) : 0;
}
static inline void mtp_tr_wake(void) {
	const struct annibale_mtp_transport_ops *o = mtp_tr();
	if (o && o->wake_worker) o->wake_worker();
}
static inline void mtp_tr_set_cb(void (*on_io)(void)) {
	const struct annibale_mtp_transport_ops *o = mtp_tr();
	if (o && o->set_callbacks) o->set_callbacks(on_io, o->wake_worker);
}

static LCK_GRP_DECLARE(annmtp_lck_grp, "annibale-mtp");
static LCK_MTX_DECLARE(annmtp_lock, &annmtp_lck_grp);
static LCK_MTX_DECLARE(annmtp_rx_lock, &annmtp_lck_grp);
static LCK_MTX_DECLARE(annmtp_tx_lock, &annmtp_lck_grp);

static volatile int annmtp_open_count;
static uint8_t *annmtp_rx_bounce;
static uint8_t *annmtp_tx_bounce;
static int annmtp_wait_chan;
static volatile uint32_t annmtp_io_seq;
static volatile uint32_t annmtp_seen_gen;
static volatile uint32_t annmtp_seen_cancel;

static void
annmtp_on_io_wakeup(void)
{
	__atomic_add_fetch(&annmtp_io_seq, 1u, __ATOMIC_RELEASE);
	thread_wakeup((event_t)&annmtp_wait_chan);
}

void
annibale_mtp_register_transport(const struct annibale_mtp_transport_ops *ops)
{
	lck_mtx_lock(&annmtp_lock);
	__atomic_store_n(&annmtp_ops, ops, __ATOMIC_RELEASE);
	if (ops != NULL && __atomic_load_n(&annmtp_open_count, __ATOMIC_ACQUIRE) > 0) {
		mtp_tr_set_cb(annmtp_on_io_wakeup);
	}
	lck_mtx_unlock(&annmtp_lock);
	annmtp_on_io_wakeup();
}

static int
annmtp_open(__unused dev_t dev, int flags, __unused int devtype, __unused struct proc *p)
{
	if (!annmtp_flags_need_exclusive(flags, FREAD | FWRITE)) {
		return 0;
	}
	lck_mtx_lock(&annmtp_lock);
	if (annmtp_open_count > 0) {
		lck_mtx_unlock(&annmtp_lock);
		return EBUSY;
	}
	uint8_t *rx_buf = (uint8_t *)kalloc_data(ANNMTP_BOUNCE_BYTES, Z_WAITOK);
	uint8_t *tx_buf = (uint8_t *)kalloc_data(ANNMTP_BOUNCE_BYTES, Z_WAITOK);
	if (rx_buf == NULL || tx_buf == NULL) {
		if (rx_buf != NULL) kfree_data(rx_buf, ANNMTP_BOUNCE_BYTES);
		if (tx_buf != NULL) kfree_data(tx_buf, ANNMTP_BOUNCE_BYTES);
		lck_mtx_unlock(&annmtp_lock);
		return ENOMEM;
	}
	lck_mtx_lock(&annmtp_rx_lock);
	annmtp_rx_bounce = rx_buf;
	lck_mtx_unlock(&annmtp_rx_lock);
	lck_mtx_lock(&annmtp_tx_lock);
	annmtp_tx_bounce = tx_buf;
	lck_mtx_unlock(&annmtp_tx_lock);

	__atomic_store_n(&annmtp_seen_gen, mtp_tr_gen(), __ATOMIC_RELEASE);
	__atomic_store_n(&annmtp_seen_cancel, mtp_tr_cancel_seq(), __ATOMIC_RELEASE);
	__atomic_store_n(&annmtp_open_count, 1, __ATOMIC_RELEASE);
	mtp_tr_set_cb(annmtp_on_io_wakeup);
	lck_mtx_unlock(&annmtp_lock);
	mtp_tr_wake();
	return 0;
}

static int
annmtp_close(__unused dev_t dev, __unused int flags, __unused int devtype, __unused struct proc *p)
{
	/*
	 * XNU invokes cdevsw.d_close only on the last close of the device vnode
	 * across all open descriptors (including O_EVTONLY watchers). Always clear
	 * exclusive state here so an earlier O_RDWR close cannot leak EBUSY.
	 */
	uint8_t *rx_buf = NULL;
	uint8_t *tx_buf = NULL;

	lck_mtx_lock(&annmtp_lock);
	int was_open = __atomic_exchange_n(&annmtp_open_count, 0, __ATOMIC_ACQ_REL);
	mtp_tr_set_cb(NULL);
	lck_mtx_unlock(&annmtp_lock);

	annmtp_on_io_wakeup();

	lck_mtx_lock(&annmtp_rx_lock);
	if (was_open > 0) {
		mtp_tr_flush();
	}
	rx_buf = annmtp_rx_bounce;
	annmtp_rx_bounce = NULL;
	lck_mtx_unlock(&annmtp_rx_lock);

	lck_mtx_lock(&annmtp_tx_lock);
	tx_buf = annmtp_tx_bounce;
	annmtp_tx_bounce = NULL;
	lck_mtx_unlock(&annmtp_tx_lock);

	if (rx_buf != NULL) kfree_data(rx_buf, ANNMTP_BOUNCE_BYTES);
	if (tx_buf != NULL) kfree_data(tx_buf, ANNMTP_BOUNCE_BYTES);
	return 0;
}

static int
annmtp_read(__unused dev_t dev, struct uio *uio, int ioflag)
{
	int error = 0;
	size_t moved = 0;

	lck_mtx_lock(&annmtp_rx_lock);
	while (uio_resid(uio) > 0) {
		uint32_t seq_before = __atomic_load_n(&annmtp_io_seq, __ATOMIC_ACQUIRE);
		uint32_t gen_now = mtp_tr_gen();
		uint32_t gen_seen = __atomic_load_n(&annmtp_seen_gen, __ATOMIC_ACQUIRE);
		uint32_t cancel_now = mtp_tr_cancel_seq();
		uint32_t cancel_seen = __atomic_load_n(&annmtp_seen_cancel, __ATOMIC_ACQUIRE);

		if (gen_now != gen_seen || cancel_now != cancel_seen) {
			__atomic_store_n(&annmtp_seen_gen, gen_now, __ATOMIC_RELEASE);
			__atomic_store_n(&annmtp_seen_cancel, cancel_now, __ATOMIC_RELEASE);
			if (moved == 0) {
				error = ECONNRESET;
			}
			break;
		}

		if (annmtp_rx_bounce == NULL) {
			error = EBADF;
			break;
		}
		size_t want = (size_t)uio_resid(uio);
		if (want > ANNMTP_BOUNCE_BYTES) {
			want = ANNMTP_BOUNCE_BYTES;
		}
		size_t got = mtp_tr_read(annmtp_rx_bounce, want);
		if (got > 0) {
			error = uiomove((caddr_t)annmtp_rx_bounce, (int)got, uio);
			if (error) {
				break;
			}
			moved += got;
			if (mtp_tr_rx_pending() == 0) {
				break;
			}
			continue;
		}
		if (moved > 0 || __atomic_load_n(&annmtp_open_count, __ATOMIC_ACQUIRE) == 0) {
			break;
		}
		if (ioflag & IO_NDELAY) {
			error = EAGAIN;
			break;
		}
		wait_result_t wr = assert_wait((event_t)&annmtp_wait_chan, THREAD_ABORTSAFE);
		if (wr == THREAD_WAITING) {
			if (annmtp_read_should_skip_wait(
			    __atomic_load_n(&annmtp_io_seq, __ATOMIC_ACQUIRE),
			    seq_before, mtp_tr_rx_pending(),
			    __atomic_load_n(&annmtp_open_count, __ATOMIC_ACQUIRE),
			    mtp_tr_gen(), gen_seen,
			    mtp_tr_cancel_seq(), cancel_seen)) {
				clear_wait(current_thread(), THREAD_AWAKENED);
				continue;
			}
			lck_mtx_unlock(&annmtp_rx_lock);
			wr = thread_block(THREAD_CONTINUE_NULL);
			lck_mtx_lock(&annmtp_rx_lock);
		}
		if (wr == THREAD_INTERRUPTED) {
			error = EINTR;
			break;
		}
	}
	lck_mtx_unlock(&annmtp_rx_lock);
	return moved > 0 ? 0 : error;
}

static int
annmtp_write_wait_room(uint32_t seq_before, uint32_t gen_seen, uint32_t cancel_seen)
{
	uint64_t deadline;
	wait_result_t wr;

	clock_interval_to_deadline(ANNMTP_WRITE_BACKPRESSURE_MS, NSEC_PER_MSEC, &deadline);
	wr = assert_wait_deadline((event_t)&annmtp_wait_chan, THREAD_ABORTSAFE, deadline);
	if (wr == THREAD_WAITING) {
		if (annmtp_write_should_skip_wait(
		    __atomic_load_n(&annmtp_io_seq, __ATOMIC_ACQUIRE),
		    seq_before, mtp_tr_tx_free(), mtp_tr_active(),
		    __atomic_load_n(&annmtp_open_count, __ATOMIC_ACQUIRE),
		    mtp_tr_gen(), gen_seen,
		    mtp_tr_cancel_seq(), cancel_seen)) {
			clear_wait(current_thread(), THREAD_AWAKENED);
			return 0;
		}
		lck_mtx_unlock(&annmtp_tx_lock);
		wr = thread_block(THREAD_CONTINUE_NULL);
		lck_mtx_lock(&annmtp_tx_lock);
	}
	return (wr == THREAD_INTERRUPTED) ? EINTR : 0;
}

static int
annmtp_write(__unused dev_t dev, struct uio *uio, int ioflag)
{
	int error = 0;
	size_t moved = 0;

	lck_mtx_lock(&annmtp_tx_lock);
	while (uio_resid(uio) > 0) {
		uint32_t gen_now = mtp_tr_gen();
		uint32_t gen_seen = __atomic_load_n(&annmtp_seen_gen, __ATOMIC_ACQUIRE);
		uint32_t cancel_now = mtp_tr_cancel_seq();
		uint32_t cancel_seen = __atomic_load_n(&annmtp_seen_cancel, __ATOMIC_ACQUIRE);

		if (__atomic_load_n(&annmtp_open_count, __ATOMIC_ACQUIRE) == 0 ||
		    !mtp_tr_active()) {
			error = EPIPE;
			break;
		}
		if (gen_now != gen_seen || cancel_now != cancel_seen) {
			error = ECONNRESET;
			break;
		}

		uint32_t seq_before = __atomic_load_n(&annmtp_io_seq, __ATOMIC_ACQUIRE);
		size_t room = mtp_tr_tx_free();
		if (room == 0) {
			mtp_tr_wake();
			if (ioflag & IO_NDELAY) {
				error = moved > 0 ? 0 : EAGAIN;
				break;
			}
			error = annmtp_write_wait_room(seq_before, gen_seen, cancel_seen);
			if (error) {
				break;
			}
			continue;
		}
		if (annmtp_tx_bounce == NULL) {
			error = EBADF;
			break;
		}
		size_t want = (size_t)uio_resid(uio);
		if (want > room) {
			want = room;
		}
		if (want > ANNMTP_BOUNCE_BYTES) {
			want = ANNMTP_BOUNCE_BYTES;
		}
		error = uiomove((caddr_t)annmtp_tx_bounce, (int)want, uio);
		if (error) {
			break;
		}
		size_t off = 0;
		while (off < want) {
			uint32_t wseq = __atomic_load_n(&annmtp_io_seq, __ATOMIC_ACQUIRE);
			size_t put = mtp_tr_write(annmtp_tx_bounce + off, want - off);
			if (put > 0) {
				off += put;
				moved += put;
			} else {
				mtp_tr_wake();
				error = annmtp_write_wait_room(wseq, gen_seen, cancel_seen);
				if (error) {
					break;
				}
				if (!mtp_tr_active() ||
				    __atomic_load_n(&annmtp_open_count, __ATOMIC_ACQUIRE) == 0) {
					error = EPIPE;
					break;
				}
				if (mtp_tr_gen() != gen_seen ||
				    mtp_tr_cancel_seq() != cancel_seen) {
					error = ECONNRESET;
					break;
				}
			}
		}
		if (error) {
			break;
		}
	}
	lck_mtx_unlock(&annmtp_tx_lock);
	return moved > 0 && error == 0 ? 0 : error;
}

static int
annmtp_tx_sync_locked(uint32_t send_zlp, uint32_t timeout_ms)
{
	uint32_t clamped_ms = annmtp_clamp_sync_timeout_ms(timeout_ms);
	uint32_t gen_seen = __atomic_load_n(&annmtp_seen_gen, __ATOMIC_ACQUIRE);
	uint32_t cancel_seen = __atomic_load_n(&annmtp_seen_cancel, __ATOMIC_ACQUIRE);
	uint64_t end_deadline;

	if (!mtp_tr_active() || __atomic_load_n(&annmtp_open_count, __ATOMIC_ACQUIRE) == 0) {
		return EPIPE;
	}
	if (send_zlp) {
		mtp_tr_request_zlp();
	} else {
		mtp_tr_wake();
	}

	clock_interval_to_deadline(clamped_ms, NSEC_PER_MSEC, &end_deadline);
	for (;;) {
		uint32_t seq_before = __atomic_load_n(&annmtp_io_seq, __ATOMIC_ACQUIRE);
		if (mtp_tr_gen() != gen_seen || mtp_tr_cancel_seq() != cancel_seen) {
			return ECONNRESET;
		}
		if (!mtp_tr_active() || __atomic_load_n(&annmtp_open_count, __ATOMIC_ACQUIRE) == 0) {
			return EPIPE;
		}
		if (mtp_tr_tx_idle()) {
			return 0;
		}
		mtp_tr_wake();
		wait_result_t wr = assert_wait_deadline((event_t)&annmtp_wait_chan,
		                                        THREAD_ABORTSAFE, end_deadline);
		if (wr == THREAD_WAITING) {
			if (annmtp_tx_sync_should_skip_wait(
			    __atomic_load_n(&annmtp_io_seq, __ATOMIC_ACQUIRE),
			    seq_before, mtp_tr_tx_idle(), mtp_tr_active(),
			    __atomic_load_n(&annmtp_open_count, __ATOMIC_ACQUIRE),
			    mtp_tr_gen(), gen_seen,
			    mtp_tr_cancel_seq(), cancel_seen)) {
				clear_wait(current_thread(), THREAD_AWAKENED);
				continue;
			}
			lck_mtx_unlock(&annmtp_tx_lock);
			wr = thread_block(THREAD_CONTINUE_NULL);
			lck_mtx_lock(&annmtp_tx_lock);
		}
		if (wr == THREAD_INTERRUPTED) {
			return EINTR;
		}
		if (wr == THREAD_TIMED_OUT) {
			return mtp_tr_tx_idle() ? 0 : ETIMEDOUT;
		}
	}
}

static int
annmtp_ioctl(__unused dev_t dev, u_long cmd, caddr_t data, int fflag, __unused struct proc *p)
{
	switch (cmd) {
	case ANNMTP_IOC_STATUS: {
		struct annibale_mtp_status *st = (struct annibale_mtp_status *)(void *)data;
		st->enabled = (uint32_t)mtp_tr_enabled();
		st->active = (uint32_t)mtp_tr_active();
		st->max_packet = mtp_tr_mps();
		st->generation = mtp_tr_gen();
		st->cancel_seq = mtp_tr_cancel_seq();
		st->cancel_txid = mtp_tr_cancel_txid();
		st->rx_pending = (uint32_t)mtp_tr_rx_pending();
		st->tx_free = (uint32_t)mtp_tr_tx_free();
		st->tx_pending = (uint32_t)mtp_tr_tx_pending();
		st->tx_idle = (uint32_t)mtp_tr_tx_idle();
		return 0;
	}
	case ANNMTP_IOC_FLUSH:
		if ((fflag & FWRITE) == 0) {
			return EACCES;
		}
		lck_mtx_lock(&annmtp_rx_lock);
		mtp_tr_flush();
		__atomic_store_n(&annmtp_seen_gen, mtp_tr_gen(), __ATOMIC_RELEASE);
		__atomic_store_n(&annmtp_seen_cancel, mtp_tr_cancel_seq(), __ATOMIC_RELEASE);
		lck_mtx_unlock(&annmtp_rx_lock);
		return 0;
	case ANNMTP_IOC_SEND_ZLP:
		if ((fflag & FWRITE) == 0) {
			return EACCES;
		}
		if (!mtp_tr_active()) {
			return EPIPE;
		}
		mtp_tr_request_zlp();
		return 0;
	case ANNMTP_IOC_TX_SYNC: {
		if ((fflag & FWRITE) == 0) {
			return EACCES;
		}
		const struct annibale_mtp_tx_sync_req *req =
		    (const struct annibale_mtp_tx_sync_req *)(const void *)data;
		int err;
		lck_mtx_lock(&annmtp_tx_lock);
		err = annmtp_tx_sync_locked(req->send_zlp, req->timeout_ms);
		lck_mtx_unlock(&annmtp_tx_lock);
		return err;
	}
	case ANNMTP_IOC_SEND_EVENT: {
		if ((fflag & FWRITE) == 0) {
			return EACCES;
		}
		const struct annibale_mtp_event_req *ev =
		    (const struct annibale_mtp_event_req *)(const void *)data;
		if (ev->len == 0u || ev->len > sizeof(ev->data)) {
			return EINVAL;
		}
		return mtp_tr_send_event(ev->data, ev->len) ? 0 : EAGAIN;
	}
	default:
		return ENOTTY;
	}
}

SYSCTL_DECL(_kern_annibale);

static int
sysctl_annibale_usb_mtp_stats SYSCTL_HANDLER_ARGS
{
	struct annibale_mtp_transport_stats st;
	const struct annibale_mtp_transport_ops *o = mtp_tr();
	char buf[224];
	int n;

	(void)oidp;
	(void)arg1;
	(void)arg2;
	memset(&st, 0, sizeof(st));
	if (o && o->get_stats) {
		o->get_stats(&st);
	}
	n = snprintf(buf, sizeof(buf),
	    "en=%u open=%u active=%u mps=%u gen=%u cancel=%u fifo=%u "
	    "rx_bytes=%llu tx_bytes=%llu resets=%llu drops=%llu",
	    st.enabled,
	    (unsigned int)(__atomic_load_n(&annmtp_open_count, __ATOMIC_ACQUIRE) > 0 ? 1u : 0u),
	    st.active,
	    st.max_packet,
	    st.generation,
	    st.cancel_seq,
	    st.txfifo_depth_words,
	    (unsigned long long)st.rx_bytes,
	    (unsigned long long)st.tx_bytes,
	    (unsigned long long)st.resets,
	    (unsigned long long)st.drops);
	if (n < 0) {
		n = 0;
	} else if ((size_t)n >= sizeof(buf)) {
		n = (int)(sizeof(buf) - 1u);
	}
	return SYSCTL_OUT(req, buf, (size_t)n + 1u);
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, usb_mtp_stats,
    CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    0, 0, sysctl_annibale_usb_mtp_stats, "A",
    "SM8750 USB MTP 1.1 (/dev/annibale-mtp) telemetry (read-only)");

static const struct cdevsw annmtp_cdevsw = {
	.d_open = annmtp_open,
	.d_close = annmtp_close,
	.d_read = annmtp_read,
	.d_write = annmtp_write,
	.d_ioctl = annmtp_ioctl,
	.d_stop = eno_stop,
	.d_reset = eno_reset,
	.d_select = eno_select,
	.d_mmap = eno_mmap,
	.d_strategy = eno_strat,
	.d_type = 0
};

void
annibale_usb_mtp_init(void)
{
	int major = cdevsw_add(-1, &annmtp_cdevsw);
	if (major < 0 ||
	    devfs_make_node(makedev(major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL,
	                    0600, "annibale-mtp") == NULL) {
		printf("annibale-mtp: cannot create /dev/annibale-mtp\n");
		return;
	}
	mtp_tr_set_cb(NULL);
	printf("annibale-mtp: /dev/annibale-mtp ready (MTP 1.1, 0 Hz idle)\n");
}
