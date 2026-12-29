/* SPDX-License-Identifier: MIT */
/*
 * annibale_usb_mtp.h -- XNU /dev/annibale-mtp character device & read-only telemetry
 * for SM8750 / annibale USB Still Image / MTP 1.1 (ported from ref-nx789j).
 *
 * Design:
 *   - Shared UAPI ioctl ABI (included by both kernel annibale_usb_mtp.c and
 *     userspace services/annibale_mtpd.c via ANNMTP_USERSPACE=1).
 *   - Split RX/TX mutexes + 128 KiB bounce buffers + race-free atomic sequence waits.
 *   - Strictly 0 Hz idle wakeups: annmtp_read() blocks indefinitely on annmtp_wait_chan
 *     until USB Bulk OUT data, USB Reset, Still Image Cancel (0x64), disconnect, or close.
 *   - Exact MTP container framing via ANNMTP_IOC_TX_SYNC.
 *   - Strictly read-only sysctl kern.annibale.usb_mtp_stats (CTLFLAG_RD | CTLFLAG_LOCKED).
 *   - Zero floating-point arithmetic (FP_ARITH=0), zero MMIO unmap calls.
 */
#ifndef _ANNIBALE_USB_MTP_H_
#define _ANNIBALE_USB_MTP_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#if defined(ANNMTP_USERSPACE)
#include <sys/ioctl.h>
#elif !defined(ANNMTP_HOST_TEST)
#include <sys/ioccom.h>
#endif

struct annibale_mtp_status {
	uint32_t enabled;
	uint32_t active;
	uint32_t max_packet;
	uint32_t generation;
	uint32_t cancel_seq;
	uint32_t cancel_txid;
	uint32_t rx_pending;
	uint32_t tx_free;
	uint32_t tx_pending;
	uint32_t tx_idle;
};

struct annibale_mtp_event_req {
	uint32_t len;
	uint8_t  data[28];
};

struct annibale_mtp_tx_sync_req {
	uint32_t send_zlp;
	uint32_t timeout_ms;
};

#if defined(ANNMTP_USERSPACE) || !defined(ANNMTP_HOST_TEST)
#define ANNMTP_IOC_STATUS     _IOR('M', 1, struct annibale_mtp_status)
#define ANNMTP_IOC_FLUSH      _IO('M', 2)
#define ANNMTP_IOC_SEND_ZLP   _IO('M', 3)
#define ANNMTP_IOC_TX_SYNC    _IOW('M', 4, struct annibale_mtp_tx_sync_req)
#define ANNMTP_IOC_SEND_EVENT _IOW('M', 5, struct annibale_mtp_event_req)
#endif

#define ANNMTP_BOUNCE_BYTES          131072u
#define ANNMTP_WRITE_BACKPRESSURE_MS 10u
#define ANNMTP_TX_SYNC_DEFAULT_MS    2000u
#define ANNMTP_TX_SYNC_MAX_MS        10000u

/* ---- Pure /dev/annibale-mtp wait & telemetry helpers (host-testable, FP_ARITH=0) ---- */
static inline bool
annmtp_read_should_skip_wait(uint32_t seq_now, uint32_t seq_before, size_t rx_pending,
                             int open_count, uint32_t gen_now, uint32_t gen_seen,
                             uint32_t cancel_now, uint32_t cancel_seen)
{
	return (seq_now != seq_before) || (rx_pending > 0u) || (open_count == 0) ||
	       (gen_now != gen_seen) || (cancel_now != cancel_seen);
}

static inline bool
annmtp_write_should_skip_wait(uint32_t seq_now, uint32_t seq_before, size_t tx_free,
                              int active, int open_count, uint32_t gen_now, uint32_t gen_seen,
                              uint32_t cancel_now, uint32_t cancel_seen)
{
	return (seq_now != seq_before) || (tx_free > 0u) || (active == 0) || (open_count == 0) ||
	       (gen_now != gen_seen) || (cancel_now != cancel_seen);
}

static inline bool
annmtp_tx_sync_should_skip_wait(uint32_t seq_now, uint32_t seq_before, int tx_idle,
                                int active, int open_count, uint32_t gen_now, uint32_t gen_seen,
                                uint32_t cancel_now, uint32_t cancel_seen)
{
	return (seq_now != seq_before) || (tx_idle != 0) || (active == 0) || (open_count == 0) ||
	       (gen_now != gen_seen) || (cancel_now != cancel_seen);
}

static inline uint32_t
annmtp_clamp_sync_timeout_ms(uint32_t req_ms)
{
	if (req_ms == 0u) {
		return ANNMTP_TX_SYNC_DEFAULT_MS;
	}
	if (req_ms > ANNMTP_TX_SYNC_MAX_MS) {
		return ANNMTP_TX_SYNC_MAX_MS;
	}
	return req_ms;
}

/* Non-I/O metadata/event opens (e.g. launchd PathState O_EVTONLY) must never claim
 * the exclusive MTP responder slot or trigger EBUSY crash-loops on annibale_mtpd. */
static inline bool
annmtp_flags_need_exclusive(int flags, int rw_mask)
{
	return (flags & rw_mask) != 0;
}

#if !defined(ANNMTP_HOST_TEST) && !defined(ANNMTP_USERSPACE)
struct annibale_mtp_transport_stats {
	uint32_t enabled;
	uint32_t active;
	uint32_t max_packet;
	uint32_t generation;
	uint32_t cancel_seq;
	uint32_t cancel_txid;
	uint32_t txfifo_depth_words;
	uint64_t rx_bytes;
	uint64_t tx_bytes;
	uint64_t resets;
	uint64_t drops;
};

struct annibale_mtp_transport_ops {
	int      (*enabled)(void);
	int      (*active)(void);
	uint32_t (*max_packet)(void);
	uint32_t (*generation)(void);
	uint32_t (*cancel_seq)(void);
	uint32_t (*cancel_txid)(void);
	size_t   (*rx_pending)(void);
	size_t   (*tx_free)(void);
	size_t   (*tx_pending)(void);
	int      (*tx_idle)(void);
	size_t   (*read)(uint8_t *dst, size_t max_len);
	size_t   (*write)(const uint8_t *src, size_t len);
	void     (*flush)(void);
	void     (*request_zlp)(void);
	int      (*send_event)(const uint8_t *buf, size_t len);
	void     (*set_callbacks)(void (*on_io)(void), void (*wake)(void));
	void     (*get_stats)(struct annibale_mtp_transport_stats *out);
	void     (*wake_worker)(void);
};

void annibale_mtp_register_transport(const struct annibale_mtp_transport_ops *ops);
void annibale_usb_mtp_init(void);
#endif

#endif /* _ANNIBALE_USB_MTP_H_ */
