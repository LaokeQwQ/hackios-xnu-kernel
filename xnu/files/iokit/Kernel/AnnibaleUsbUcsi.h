/*
 * AnnibaleUsbUcsi: SM8750 PMIC GLINK owner-32779 UCSI PPM & connector state machine
 * (S8 §6.1 and GH #31 Type-C wired headset partner classification).
 *
 * Pure C11 / C++17 header-only module with zero kernel globals or __mod_init_func
 * entries. Built directly on the wire decoders in AnnibaleUsbDwc3Hw.h:
 *   - Owner 32779 (0x800b), type 1: READ 0x11 (12 B / 64 B), WRITE 0x12 (64 B / 16 B),
 *     NOTIFY 0x13 (24 B).
 *   - RX path never invokes TX (lock-safe handoff from annibale_pmic_glink_rx).
 *   - Separately latches WRITE ACK (0x12) and CCI NOTIFY (0x13) because ADSP may
 *     deliver NOTIFY before the WRITE reply.
 *   - Enforces single in-flight command per glink_gen, bounded 5000 ms UCSI_WAIT_TIME_MS
 *     per transaction, overall deadline, and post-timeout stale reply isolation.
 *   - Never emits SET_UOR (0x09) or SET_PDR (0x0b), leaving PD charging untouched.
 *   - Authorizes Device mode strictly for connected USB DFP partners, and classifies
 *     UFP (digital UAC / Host) vs AudioAccessory (passive analog headset via fsa4480).
 */
#ifndef _ANNIBALE_USB_UCSI_H_
#define _ANNIBALE_USB_UCSI_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "AnnibaleUsbDwc3Hw.h"

#ifdef __cplusplus
extern "C" {
#endif

/* UCSI command opcodes placed in CONTROL[7:0] (UCSI 1.2 / 2.0 specification). */
#define ANNIBALE_UCSI_CMD_PPM_RESET                 0x01ULL
#define ANNIBALE_UCSI_CMD_CANCEL                    0x02ULL
#define ANNIBALE_UCSI_CMD_CONNECTOR_RESET           0x03ULL
#define ANNIBALE_UCSI_CMD_ACK_CC_CI                 0x04ULL
#define ANNIBALE_UCSI_CMD_SET_NOTIFICATION_ENABLE   0x05ULL
#define ANNIBALE_UCSI_CMD_GET_CAPABILITY            0x06ULL
#define ANNIBALE_UCSI_CMD_GET_CONNECTOR_CAPABILITY  0x07ULL
#define ANNIBALE_UCSI_CMD_SET_UOM                   0x08ULL
#define ANNIBALE_UCSI_CMD_SET_UOR                   0x09ULL  /* FORBIDDEN in S8 v1 */
#define ANNIBALE_UCSI_CMD_SET_PDM                   0x0aULL
#define ANNIBALE_UCSI_CMD_SET_PDR                   0x0bULL  /* FORBIDDEN in S8 v1 */
#define ANNIBALE_UCSI_CMD_GET_CONNECTOR_STATUS      0x12ULL

/* ACK_CC_CI bits in CONTROL (design doc §6.1 #3). */
#define ANNIBALE_UCSI_ACK_CONN_CHANGE               (1ULL << 16)
#define ANNIBALE_UCSI_ACK_CMD_COMPLETE              (1ULL << 17)

/* SET_NOTIFICATION_ENABLE notification bits placed in CONTROL[31:16]. */
#define ANNIBALE_UCSI_NTFY_CMD_COMPLETE             (1ULL << 0)
#define ANNIBALE_UCSI_NTFY_PARTNER_CHANGE           (1ULL << 11)
#define ANNIBALE_UCSI_NTFY_CONNECT_CHANGE           (1ULL << 14)
#define ANNIBALE_UCSI_NTFY_ERROR                    (1ULL << 15)

/* GET_CONNECTOR_STATUS change bits (message_in[0..1]). */
#define ANNIBALE_UCSI_CONN_CHG_PARTNER              (1U << 11)
#define ANNIBALE_UCSI_CONN_CHG_CONNECT              (1U << 14)

/* Per-transaction upper bound (Qualcomm UCSI_WAIT_TIME_MS, design doc §6.1 #1). */
#define ANNIBALE_UCSI_READ_REQ_SIZE                 UCSI_GLINK_HDR_SIZE /* 12 B */
#define ANNIBALE_UCSI_WAIT_TIME_MS                  5000ULL
#define ANNIBALE_UCSI_RESET_CLEAR_MS                1000ULL
#define ANNIBALE_UCSI_RESET_POLL_MS                 20ULL
#define ANNIBALE_UCSI_BUSY_POLL_MS                  20ULL
#define ANNIBALE_UCSI_NOTIFY_POLL_GRACE_MS          250ULL
#define ANNIBALE_UCSI_NOTIFY_POLL_STEP_MS           100ULL
#define ANNIBALE_UCSI_MAX_CONNECTORS                4U
#define ANNIBALE_UCSI_MAX_BUSY_POLLS                64U

enum annibale_ucsi_headset_kind {
	UCSI_HEADSET_NONE               = 0,
	UCSI_HEADSET_DIGITAL_UFP        = 1, /* UFP / powered cable UFP -> USB Host / UAC */
	UCSI_HEADSET_ANALOG_ACCESSORY   = 2, /* AudioAccessory (Ra/Ra) -> fsa4480@42 */
};

enum annibale_ucsi_sm_status {
	UCSI_SM_OK                      = 0,
	UCSI_SM_ERR_ARG                 = 1,
	UCSI_SM_ERR_LINK_DOWN           = 2,
	UCSI_SM_ERR_FORBIDDEN_CMD       = 3,
	UCSI_SM_ERR_BUSY_IN_FLIGHT      = 4,
	UCSI_SM_ERR_TX_FAILED           = 5,
	UCSI_SM_ERR_TIMEOUT             = 6,
	UCSI_SM_ERR_LINK_RESET          = 7,
	UCSI_SM_ERR_REMOTE_STATUS       = 8,
	UCSI_SM_ERR_CCI_ERROR           = 9,
	UCSI_SM_ERR_NOT_SUPPORTED       = 10,
	UCSI_SM_ERR_BAD_CAPABILITY      = 11,
	UCSI_SM_ERR_BAD_CONNECTOR       = 12,
	UCSI_SM_ERR_STALE_ISOLATED      = 13,
	UCSI_SM_ERR_PARSE               = 14,
};

struct annibale_ucsi_stats {
	uint32_t tx_reads;
	uint32_t tx_writes;
	uint32_t rx_reads;
	uint32_t rx_writes;
	uint32_t rx_notifies;
	uint32_t rx_errors;
	uint32_t early_notifies;        /* 0x13 arrived before 0x12 write reply */
	uint32_t busy_retries;
	uint32_t timeouts;
	uint32_t stale_dropped;
	uint32_t forbidden_blocked;
};

struct annibale_ucsi_ctx {
	bool     link_up;
	bool     ppm_ready;
	bool     faulted;
	bool     stale_isolated;        /* set on timeout until link resync */
	bool     in_flight;
	uint32_t glink_gen;
	uint32_t cable_gen;
	uint16_t ucsi_version;
	uint8_t  num_connectors;
	uint8_t  active_connector;

	/* Separately latched per-transaction completion state (written under RX lock). */
	uint32_t txn_gen;
	uint32_t txn_opcode;            /* UCSI_GLINK_OP_READ or UCSI_GLINK_OP_WRITE */
	bool     expect_write_ack;
	bool     write_acked;
	uint32_t write_ret_code;
	bool     expect_read_rsp;
	bool     read_done;
	struct annibale_ucsi_packet read_pkt;

	/* Independent notification state (survives early arrival before 0x12 ACK). */
	bool     notify_seen;
	uint32_t notify_cci;
	bool     conn_change_pending;
	uint8_t  pending_connector;

	struct annibale_ucsi_conn_status conn;
	bool     conn_valid;
	enum annibale_ucsi_headset_kind  headset_kind;
	struct annibale_ucsi_stats       stats;
};

/*
 * Injectable transport & wait hooks.
 *   tx:        sends one PMIC GLINK frame without holding RX or battery lock; returns 0 on success.
 *   wait_step: sleeps/polls until one RX event arrives or now >= wait_deadline_ms;
 *              returns updated monotonic timestamp in ms.
 *   now_ms:    returns current monotonic timestamp in ms.
 */
struct annibale_ucsi_ops {
	int      (*tx)(void *opaque, const uint8_t *buf, size_t len);
	uint64_t (*wait_step)(void *opaque, uint64_t wait_deadline_ms);
	uint64_t (*now_ms)(void *opaque);
	void     *opaque;
};

static inline void
annibale_ucsi_put_le32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)(v & 0xffU);
	p[1] = (uint8_t)((v >> 8) & 0xffU);
	p[2] = (uint8_t)((v >> 16) & 0xffU);
	p[3] = (uint8_t)((v >> 24) & 0xffU);
}

static inline void
annibale_ucsi_put_le64(uint8_t *p, uint64_t v)
{
	annibale_ucsi_put_le32(p, (uint32_t)(v & 0xffffffffULL));
	annibale_ucsi_put_le32(p + 4U, (uint32_t)(v >> 32));
}

/* Fast lockless owner check for demuxing PMIC GLINK owner 32778 (MCA) vs 32779 (UCSI). */
static inline bool
annibale_pmic_glink_is_ucsi_msg(const uint8_t *raw, size_t len)
{
	if (raw == NULL || len < UCSI_GLINK_HDR_SIZE) {
		return false;
	}
	return annibale_usb_le32(raw) == PMIC_GLINK_OWNER_UCSI;
}

/* Encode a 12-byte PMIC GLINK UCSI READ (0x11) request (design doc §6.1). */
static inline bool
annibale_ucsi_encode_read_req(uint8_t out[ANNIBALE_UCSI_READ_REQ_SIZE])
{
	if (out == NULL) {
		return false;
	}
	annibale_ucsi_put_le32(out + 0U, PMIC_GLINK_OWNER_UCSI);
	annibale_ucsi_put_le32(out + 4U, PMIC_GLINK_TYPE_REQ_RESP);
	annibale_ucsi_put_le32(out + 8U, UCSI_GLINK_OP_READ);
	return true;
}

/*
 * Encode a 64-byte PMIC GLINK UCSI WRITE (0x12) request (design doc §6.1).
 * Explicitly rejects SET_UOR (0x09) and SET_PDR (0x0b) so v1 never alters PD role/charging.
 */
static inline bool
annibale_ucsi_encode_write_req(uint64_t control, uint8_t out[UCSI_GLINK_WRITE_REQ_SIZE])
{
	if (out == NULL) {
		return false;
	}
	uint64_t cmd = control & 0xffULL;
	if (cmd == ANNIBALE_UCSI_CMD_SET_UOR || cmd == ANNIBALE_UCSI_CMD_SET_PDR) {
		return false;
	}
	memset(out, 0, UCSI_GLINK_WRITE_REQ_SIZE);
	annibale_ucsi_put_le32(out + 0U, PMIC_GLINK_OWNER_UCSI);
	annibale_ucsi_put_le32(out + 4U, PMIC_GLINK_TYPE_REQ_RESP);
	annibale_ucsi_put_le32(out + 8U, UCSI_GLINK_OP_WRITE);
	/* 48-byte UCSI buffer starts at +12; CONTROL sits at +8 inside the buffer (= +20). */
	annibale_ucsi_put_le64(out + UCSI_GLINK_HDR_SIZE + 8U, control);
	/* Trailing 4-byte reserved field at +60 remains zero. */
	return true;
}

static inline void
annibale_ucsi_init(struct annibale_ucsi_ctx *ctx)
{
	if (ctx == NULL) {
		return;
	}
	memset(ctx, 0, sizeof(*ctx));
}

static inline void
annibale_ucsi_revoke_partner(struct annibale_ucsi_ctx *ctx)
{
	bool was_connected = ctx->conn_valid && ctx->conn.connected;
	memset(&ctx->conn, 0, sizeof(ctx->conn));
	ctx->conn_valid = false;
	ctx->headset_kind = UCSI_HEADSET_NONE;
	if (was_connected) {
		ctx->cable_gen++;
	}
}

/* Notify state machine of PMIC GLINK channel connect / disconnect / reconnect. */
static inline void
annibale_ucsi_on_link_change(struct annibale_ucsi_ctx *ctx, bool up)
{
	if (ctx == NULL) {
		return;
	}
	ctx->glink_gen++;
	ctx->link_up = up;
	ctx->ppm_ready = false;
	ctx->faulted = false;
	ctx->stale_isolated = false;
	ctx->in_flight = false;
	ctx->expect_write_ack = false;
	ctx->write_acked = false;
	ctx->expect_read_rsp = false;
	ctx->read_done = false;
	ctx->notify_seen = false;
	ctx->notify_cci = 0U;
	ctx->conn_change_pending = false;
	ctx->pending_connector = 0U;
	ctx->num_connectors = 0U;
	ctx->active_connector = 0U;
	annibale_ucsi_revoke_partner(ctx);
}

/*
 * Lock-safe RX handler (must NEVER invoke ops->tx!).
 * Safely handles NOTIFY (0x13) arriving before WRITE ACK (0x12) and isolates
 * stale replies after a timeout until link resync.
 */
static inline int
annibale_ucsi_on_rx(struct annibale_ucsi_ctx *ctx, const uint8_t *raw, size_t len)
{
	if (ctx == NULL || raw == NULL) {
		return UCSI_ERR_NULL;
	}
	struct annibale_ucsi_packet pkt;
	int rc = annibale_ucsi_glink_decode(raw, len, &pkt);
	if (rc != UCSI_OK && rc != UCSI_ERR_REMOTE_STATUS) {
		ctx->stats.rx_errors++;
		return rc;
	}
	if (!ctx->link_up) {
		ctx->stats.stale_dropped++;
		return UCSI_OK;
	}

	if (pkt.opcode == UCSI_GLINK_OP_NOTIFY) {
		ctx->stats.rx_notifies++;
		ctx->notify_seen = true;
		ctx->notify_cci = pkt.notification;
		if (ctx->expect_write_ack && !ctx->write_acked) {
			ctx->stats.early_notifies++;
		}
		uint32_t conn_idx = UCSI_CCI_CONNECTOR(pkt.notification);
		if (conn_idx != 0U && conn_idx <= ANNIBALE_UCSI_MAX_CONNECTORS) {
			ctx->conn_change_pending = true;
			ctx->pending_connector = (uint8_t)conn_idx;
		}
		return UCSI_OK;
	}

	if (ctx->stale_isolated) {
		ctx->stats.stale_dropped++;
		return UCSI_OK;
	}

	if (pkt.opcode == UCSI_GLINK_OP_WRITE) {
		if (!ctx->expect_write_ack || ctx->txn_gen != ctx->glink_gen) {
			ctx->stats.stale_dropped++;
			return UCSI_OK;
		}
		ctx->stats.rx_writes++;
		ctx->write_acked = true;
		ctx->write_ret_code = pkt.ret_code;
		return rc;
	}

	if (pkt.opcode == UCSI_GLINK_OP_READ) {
		if (!ctx->expect_read_rsp || ctx->txn_gen != ctx->glink_gen) {
			ctx->stats.stale_dropped++;
			return UCSI_OK;
		}
		ctx->stats.rx_reads++;
		ctx->read_pkt = pkt;
		ctx->read_done = true;
		return rc;
	}

	ctx->stats.rx_errors++;
	return UCSI_ERR_BAD_OPCODE;
}

static inline uint64_t
annibale_ucsi_txn_deadline(uint64_t now_ms, uint64_t overall_deadline_ms)
{
	uint64_t per_txn = (now_ms <= UINT64_MAX - ANNIBALE_UCSI_WAIT_TIME_MS)
	    ? (now_ms + ANNIBALE_UCSI_WAIT_TIME_MS)
	    : UINT64_MAX;
	return per_txn < overall_deadline_ms ? per_txn : overall_deadline_ms;
}

static inline enum annibale_ucsi_sm_status
annibale_ucsi_do_read(struct annibale_ucsi_ctx *ctx, const struct annibale_ucsi_ops *ops,
    uint64_t overall_deadline_ms, struct annibale_ucsi_packet *out_pkt)
{
	if (ctx == NULL || ops == NULL || ops->tx == NULL || ops->wait_step == NULL ||
	    ops->now_ms == NULL || out_pkt == NULL) {
		return UCSI_SM_ERR_ARG;
	}
	if (!ctx->link_up) {
		return UCSI_SM_ERR_LINK_DOWN;
	}
	if (ctx->stale_isolated) {
		return UCSI_SM_ERR_STALE_ISOLATED;
	}
	if (ctx->in_flight) {
		return UCSI_SM_ERR_BUSY_IN_FLIGHT;
	}

	uint8_t req[ANNIBALE_UCSI_READ_REQ_SIZE];
	(void)annibale_ucsi_encode_read_req(req);

	uint32_t gen = ctx->glink_gen;
	uint64_t now = ops->now_ms(ops->opaque);
	uint64_t dl = annibale_ucsi_txn_deadline(now, overall_deadline_ms);

	ctx->in_flight = true;
	ctx->txn_gen = gen;
	ctx->txn_opcode = UCSI_GLINK_OP_READ;
	ctx->expect_read_rsp = true;
	ctx->read_done = false;
	ctx->stats.tx_reads++;

	if (ops->tx(ops->opaque, req, sizeof(req)) != 0) {
		ctx->expect_read_rsp = false;
		ctx->in_flight = false;
		return UCSI_SM_ERR_TX_FAILED;
	}

	while (!ctx->read_done) {
		if (!ctx->link_up || ctx->glink_gen != gen) {
			ctx->expect_read_rsp = false;
			ctx->in_flight = false;
			return UCSI_SM_ERR_LINK_RESET;
		}
		if (now >= dl) {
			ctx->expect_read_rsp = false;
			ctx->in_flight = false;
			ctx->stale_isolated = true;
			ctx->faulted = true;
			ctx->stats.timeouts++;
			annibale_ucsi_revoke_partner(ctx);
			return UCSI_SM_ERR_TIMEOUT;
		}
		now = ops->wait_step(ops->opaque, dl);
	}

	ctx->expect_read_rsp = false;
	ctx->in_flight = false;
	if (!ctx->link_up || ctx->glink_gen != gen) {
		return UCSI_SM_ERR_LINK_RESET;
	}
	if (ctx->read_pkt.ret_code != 0U || !ctx->read_pkt.has_buf) {
		return UCSI_SM_ERR_REMOTE_STATUS;
	}
	*out_pkt = ctx->read_pkt;
	return UCSI_SM_OK;
}

/*
 * Send one asynchronous UCSI CONTROL write (0x12) and wait ONLY for the GLINK WRITE
 * reply (0x12), mirroring Qualcomm ucsi_qti_async_write(). Leaves any early 0x13
 * NOTIFY latched in ctx->notify_seen for synchronous callers.
 */
static inline enum annibale_ucsi_sm_status
annibale_ucsi_do_write(struct annibale_ucsi_ctx *ctx, const struct annibale_ucsi_ops *ops,
    uint64_t control, uint64_t overall_deadline_ms)
{
	if (ctx == NULL || ops == NULL || ops->tx == NULL || ops->wait_step == NULL ||
	    ops->now_ms == NULL) {
		return UCSI_SM_ERR_ARG;
	}
	if (!ctx->link_up) {
		return UCSI_SM_ERR_LINK_DOWN;
	}
	if (ctx->stale_isolated) {
		return UCSI_SM_ERR_STALE_ISOLATED;
	}
	if (ctx->in_flight) {
		return UCSI_SM_ERR_BUSY_IN_FLIGHT;
	}

	uint8_t req[UCSI_GLINK_WRITE_REQ_SIZE];
	if (!annibale_ucsi_encode_write_req(control, req)) {
		ctx->stats.forbidden_blocked++;
		return UCSI_SM_ERR_FORBIDDEN_CMD;
	}

	uint32_t gen = ctx->glink_gen;
	uint64_t now = ops->now_ms(ops->opaque);
	uint64_t dl = annibale_ucsi_txn_deadline(now, overall_deadline_ms);

	ctx->in_flight = true;
	ctx->txn_gen = gen;
	ctx->txn_opcode = UCSI_GLINK_OP_WRITE;
	ctx->expect_write_ack = true;
	ctx->write_acked = false;
	ctx->write_ret_code = 0U;
	ctx->notify_seen = false;
	ctx->notify_cci = 0U;
	ctx->stats.tx_writes++;

	if (ops->tx(ops->opaque, req, sizeof(req)) != 0) {
		ctx->expect_write_ack = false;
		ctx->in_flight = false;
		return UCSI_SM_ERR_TX_FAILED;
	}

	while (!ctx->write_acked) {
		if (!ctx->link_up || ctx->glink_gen != gen) {
			ctx->expect_write_ack = false;
			ctx->in_flight = false;
			return UCSI_SM_ERR_LINK_RESET;
		}
		if (now >= dl) {
			ctx->expect_write_ack = false;
			ctx->in_flight = false;
			ctx->stale_isolated = true;
			ctx->faulted = true;
			ctx->stats.timeouts++;
			annibale_ucsi_revoke_partner(ctx);
			return UCSI_SM_ERR_TIMEOUT;
		}
		now = ops->wait_step(ops->opaque, dl);
	}

	ctx->expect_write_ack = false;
	ctx->in_flight = false;
	if (!ctx->link_up || ctx->glink_gen != gen) {
		return UCSI_SM_ERR_LINK_RESET;
	}
	if (ctx->write_ret_code != 0U) {
		return UCSI_SM_ERR_REMOTE_STATUS;
	}
	return UCSI_SM_OK;
}

/*
 * Reset the PPM using async WRITE (0x12) + CCI polling (0x11), matching Xiaomi
 * SM8750 ucsi.c::ucsi_reset_ppm(). PPM_RESET clears notification enable bits and
 * does NOT emit a 0x13 NOTIFY packet on Qualcomm ADSP firmware.
 */
static inline enum annibale_ucsi_sm_status
annibale_ucsi_reset_ppm(struct annibale_ucsi_ctx *ctx, const struct annibale_ucsi_ops *ops,
    uint32_t initial_cci, uint64_t overall_deadline_ms)
{
	if (ctx == NULL || ops == NULL || ops->now_ms == NULL || ops->wait_step == NULL) {
		return UCSI_SM_ERR_ARG;
	}
	uint32_t gen = ctx->glink_gen;
	struct annibale_ucsi_packet pkt;
	enum annibale_ucsi_sm_status rc;

	/*
	 * If UCSI_CCI_RESET_COMPLETE is already latched from boot, clear it first
	 * via async SET_NOTIFICATION_ENABLE(0) + bounded CCI poll (ignore clear timeout
	 * and proceed to PPM_RESET, matching ucsi.c::ucsi_reset_ppm()).
	 */
	if ((initial_cci & UCSI_CCI_RESET_COMPLETE) != 0U) {
		rc = annibale_ucsi_do_write(ctx, ops, ANNIBALE_UCSI_CMD_SET_NOTIFICATION_ENABLE,
		    overall_deadline_ms);
		if (rc != UCSI_SM_OK) {
			return rc;
		}
		uint64_t now = ops->now_ms(ops->opaque);
		uint64_t clear_dl = (now <= UINT64_MAX - ANNIBALE_UCSI_RESET_CLEAR_MS)
		    ? (now + ANNIBALE_UCSI_RESET_CLEAR_MS) : UINT64_MAX;
		if (clear_dl > overall_deadline_ms) {
			clear_dl = overall_deadline_ms;
		}
		for (;;) {
			rc = annibale_ucsi_do_read(ctx, ops, overall_deadline_ms, &pkt);
			if (rc != UCSI_SM_OK) {
				return rc;
			}
			if ((pkt.cci & UCSI_CCI_CMD_COMPLETE) != 0U) {
				break;
			}
			now = ops->now_ms(ops->opaque);
			if (now >= clear_dl) {
				break;
			}
			uint64_t step_dl = (clear_dl > now && (clear_dl - now) > ANNIBALE_UCSI_RESET_POLL_MS)
			    ? (now + ANNIBALE_UCSI_RESET_POLL_MS) : clear_dl;
			(void)ops->wait_step(ops->opaque, step_dl);
			if (!ctx->link_up || ctx->glink_gen != gen) {
				return UCSI_SM_ERR_LINK_RESET;
			}
		}
	}

	rc = annibale_ucsi_do_write(ctx, ops, ANNIBALE_UCSI_CMD_PPM_RESET, overall_deadline_ms);
	if (rc != UCSI_SM_OK) {
		return rc;
	}

	uint64_t now = ops->now_ms(ops->opaque);
	uint64_t dl = annibale_ucsi_txn_deadline(now, overall_deadline_ms);
	for (;;) {
		rc = annibale_ucsi_do_read(ctx, ops, overall_deadline_ms, &pkt);
		if (rc != UCSI_SM_OK) {
			return rc;
		}
		if ((pkt.cci & UCSI_CCI_RESET_COMPLETE) != 0U) {
			return UCSI_SM_OK;
		}
		if ((pkt.cci & ~UCSI_CCI_RESET_COMPLETE) != 0U) {
			rc = annibale_ucsi_do_write(ctx, ops, ANNIBALE_UCSI_CMD_PPM_RESET,
			    overall_deadline_ms);
			if (rc != UCSI_SM_OK) {
				return rc;
			}
		}
		now = ops->now_ms(ops->opaque);
		if (now >= dl) {
			ctx->stale_isolated = true;
			ctx->faulted = true;
			ctx->stats.timeouts++;
			annibale_ucsi_revoke_partner(ctx);
			return UCSI_SM_ERR_TIMEOUT;
		}
		uint64_t step_dl = (dl > now && (dl - now) > ANNIBALE_UCSI_RESET_POLL_MS)
		    ? (now + ANNIBALE_UCSI_RESET_POLL_MS) : dl;
		(void)ops->wait_step(ops->opaque, step_dl);
		if (!ctx->link_up || ctx->glink_gen != gen) {
			return UCSI_SM_ERR_LINK_RESET;
		}
	}
}

/*
 * Send one synchronous UCSI CONTROL write (0x12), wait for WRITE ACK (0x12) plus
 * CCI completion via 0x13 NOTIFY (with bounded CCI READ polling fallback if firmware
 * completes a command without emitting 0x13, e.g. initial SET_NOTIFICATION_ENABLE),
 * then return the authoritative UCSI response buffer (0x11).
 */
static inline enum annibale_ucsi_sm_status
annibale_ucsi_exec_cmd(struct annibale_ucsi_ctx *ctx, const struct annibale_ucsi_ops *ops,
    uint64_t control, uint32_t wait_cci_mask, uint64_t overall_deadline_ms,
    struct annibale_ucsi_packet *out_pkt)
{
	if (ctx == NULL || ops == NULL || ops->tx == NULL || ops->wait_step == NULL ||
	    ops->now_ms == NULL || out_pkt == NULL) {
		return UCSI_SM_ERR_ARG;
	}

	uint32_t gen = ctx->glink_gen;
	uint64_t start_ms = ops->now_ms(ops->opaque);
	uint64_t dl = annibale_ucsi_txn_deadline(start_ms, overall_deadline_ms);

	enum annibale_ucsi_sm_status wrc = annibale_ucsi_do_write(ctx, ops, control, dl);
	if (wrc != UCSI_SM_OK) {
		return wrc;
	}

	/* Fast path: wait up to NOTIFY_POLL_GRACE_MS for 0x13 NOTIFY before polling 0x11. */
	uint64_t now = ops->now_ms(ops->opaque);
	uint64_t grace_dl = (dl > now && (dl - now) > ANNIBALE_UCSI_NOTIFY_POLL_GRACE_MS)
	    ? (now + ANNIBALE_UCSI_NOTIFY_POLL_GRACE_MS) : dl;
	while (!ctx->notify_seen && now < grace_dl) {
		if (!ctx->link_up || ctx->glink_gen != gen) {
			return UCSI_SM_ERR_LINK_RESET;
		}
		now = ops->wait_step(ops->opaque, grace_dl);
	}
	if (!ctx->link_up || ctx->glink_gen != gen) {
		return UCSI_SM_ERR_LINK_RESET;
	}

	/* Read authoritative UCSI buffer (0x11), handling BUSY, merged notify, or poll fallback. */
	for (uint32_t polls = 0U; polls < ANNIBALE_UCSI_MAX_BUSY_POLLS; polls++) {
		/* Clear notify_seen BEFORE reading 0x11 so any 0x13 arriving mid-read is preserved. */
		ctx->notify_seen = false;
		enum annibale_ucsi_sm_status rrc = annibale_ucsi_do_read(ctx, ops, dl, out_pkt);
		if (rrc != UCSI_SM_OK) {
			return rrc;
		}
		uint32_t cci = out_pkt->cci;
		if ((cci & UCSI_CCI_NOT_SUPPORTED) != 0U) {
			annibale_ucsi_revoke_partner(ctx);
			return UCSI_SM_ERR_NOT_SUPPORTED;
		}
		if ((cci & UCSI_CCI_ERROR) != 0U) {
			annibale_ucsi_revoke_partner(ctx);
			return UCSI_SM_ERR_CCI_ERROR;
		}
		if ((cci & wait_cci_mask) != 0U) {
			return UCSI_SM_OK;
		}
		if ((cci & UCSI_CCI_BUSY) != 0U) {
			ctx->stats.busy_retries++;
			now = ops->now_ms(ops->opaque);
			if (now >= dl) {
				ctx->stale_isolated = true;
				ctx->faulted = true;
				ctx->stats.timeouts++;
				annibale_ucsi_revoke_partner(ctx);
				return UCSI_SM_ERR_TIMEOUT;
			}
			if (!ctx->notify_seen) {
				uint64_t step_dl = (dl > now && (dl - now) > ANNIBALE_UCSI_BUSY_POLL_MS)
				    ? (now + ANNIBALE_UCSI_BUSY_POLL_MS) : dl;
				(void)ops->wait_step(ops->opaque, step_dl);
				if (!ctx->link_up || ctx->glink_gen != gen) {
					return UCSI_SM_ERR_LINK_RESET;
				}
			}
			continue;
		}
		/* Merged notify or poll-fallback wait: sleep one bounded step unless 0x13 arrived. */
		if (!ctx->notify_seen) {
			now = ops->now_ms(ops->opaque);
			if (now >= dl) {
				ctx->stale_isolated = true;
				ctx->faulted = true;
				ctx->stats.timeouts++;
				annibale_ucsi_revoke_partner(ctx);
				return UCSI_SM_ERR_TIMEOUT;
			}
			uint64_t step_dl = (dl > now && (dl - now) > ANNIBALE_UCSI_NOTIFY_POLL_STEP_MS)
			    ? (now + ANNIBALE_UCSI_NOTIFY_POLL_STEP_MS) : dl;
			(void)ops->wait_step(ops->opaque, step_dl);
			if (!ctx->link_up || ctx->glink_gen != gen) {
				return UCSI_SM_ERR_LINK_RESET;
			}
		}
	}

	ctx->stale_isolated = true;
	ctx->faulted = true;
	ctx->stats.timeouts++;
	annibale_ucsi_revoke_partner(ctx);
	return UCSI_SM_ERR_TIMEOUT;
}

static inline enum annibale_ucsi_sm_status
annibale_ucsi_ack(struct annibale_ucsi_ctx *ctx, const struct annibale_ucsi_ops *ops,
    bool ack_cmd, bool ack_conn_change, uint64_t overall_deadline_ms)
{
	uint64_t ctrl = ANNIBALE_UCSI_CMD_ACK_CC_CI;
	if (ack_cmd) {
		ctrl |= ANNIBALE_UCSI_ACK_CMD_COMPLETE;
	}
	if (ack_conn_change) {
		ctrl |= ANNIBALE_UCSI_ACK_CONN_CHANGE;
	}
	struct annibale_ucsi_packet ack_pkt;
	enum annibale_ucsi_sm_status rc = annibale_ucsi_exec_cmd(ctx, ops, ctrl,
	    UCSI_CCI_ACK_COMPLETE, overall_deadline_ms, &ack_pkt);
	if (rc == UCSI_SM_OK) {
		uint32_t next_conn = UCSI_CCI_CONNECTOR(ack_pkt.cci);
		if (next_conn != 0U && next_conn <= ctx->num_connectors) {
			ctx->conn_change_pending = true;
			ctx->pending_connector = (uint8_t)next_conn;
		}
	}
	return rc;
}

/*
 * Query GET_CONNECTOR_STATUS for one confirmed connector (1..num_connectors), update
 * Device-mode authorization and #31 headset classification, bump cable_gen on change,
 * and issue ACK_CC_CI (command + connector change ONLY after the status read succeeded).
 */
static inline enum annibale_ucsi_sm_status
annibale_ucsi_poll_connector(struct annibale_ucsi_ctx *ctx, const struct annibale_ucsi_ops *ops,
    uint8_t connector, bool had_conn_change, uint64_t overall_deadline_ms)
{
	if (ctx == NULL || ops == NULL) {
		return UCSI_SM_ERR_ARG;
	}
	if (!ctx->ppm_ready) {
		return UCSI_SM_ERR_LINK_DOWN;
	}
	if (connector == 0U || connector > ctx->num_connectors) {
		return UCSI_SM_ERR_BAD_CONNECTOR;
	}

	struct annibale_ucsi_packet rsp;
	uint64_t cmd = ANNIBALE_UCSI_CMD_GET_CONNECTOR_STATUS | ((uint64_t)connector << 16);
	enum annibale_ucsi_sm_status rc = annibale_ucsi_exec_cmd(ctx, ops, cmd,
	    UCSI_CCI_CMD_COMPLETE, overall_deadline_ms, &rsp);
	if (rc != UCSI_SM_OK) {
		return rc;
	}

	struct annibale_ucsi_conn_status parsed;
	if (annibale_ucsi_parse_connector_status(&rsp, &parsed) != UCSI_OK) {
		annibale_ucsi_revoke_partner(ctx);
		/* Acknowledge only command completion; connector change was NOT parsed. */
		(void)annibale_ucsi_ack(ctx, ops, true, false, overall_deadline_ms);
		return UCSI_SM_ERR_PARSE;
	}

	bool changed = !ctx->conn_valid ||
	    ((parsed.change & ANNIBALE_UCSI_CONN_CHG_CONNECT) != 0U) ||
	    (ctx->conn.connected != parsed.connected) ||
	    (ctx->conn.partner_type != parsed.partner_type) ||
	    (ctx->conn.allow_device_mode != parsed.allow_device_mode);

	ctx->conn = parsed;
	ctx->conn_valid = true;
	ctx->active_connector = connector;
	if (parsed.is_analog_audio_accessory) {
		ctx->headset_kind = UCSI_HEADSET_ANALOG_ACCESSORY;
	} else if (parsed.is_digital_host_candidate) {
		ctx->headset_kind = UCSI_HEADSET_DIGITAL_UFP;
	} else {
		ctx->headset_kind = UCSI_HEADSET_NONE;
	}
	if (changed) {
		ctx->cable_gen++;
	}

	bool ack_ci = had_conn_change || (parsed.change != 0U) ||
	    (UCSI_CCI_CONNECTOR(rsp.cci) == (uint32_t)connector);
	ctx->conn_change_pending = false;
	ctx->pending_connector = 0U;

	rc = annibale_ucsi_ack(ctx, ops, true, ack_ci, overall_deadline_ms);
	if (rc != UCSI_SM_OK) {
		return rc;
	}

	/* Re-read CCI once to catch any merged connector change that arrived during ACK. */
	struct annibale_ucsi_packet post_ack;
	enum annibale_ucsi_sm_status post_rc = annibale_ucsi_do_read(ctx, ops, overall_deadline_ms, &post_ack);
	if (post_rc != UCSI_SM_OK) {
		return post_rc;
	}
	uint32_t next_conn = UCSI_CCI_CONNECTOR(post_ack.cci);
	if (next_conn != 0U && next_conn <= ctx->num_connectors) {
		ctx->conn_change_pending = true;
		ctx->pending_connector = (uint8_t)next_conn;
	}
	return UCSI_SM_OK;
}

/*
 * Full §6.1 #1 PPM initialization sequence:
 *   1. Initial READ (0x11) -> version & initial CCI
 *   2. PPM_RESET (0x01) -> wait CCI_RESET_COMPLETE (bit 27)
 *   3. SET_NOTIFICATION_ENABLE (CMD_COMPLETE) -> ACK_CC_CI (cmd)
 *   4. GET_CAPABILITY (0x06) -> confirm num_connectors in [1..4] -> ACK_CC_CI (cmd)
 *   5. SET_NOTIFICATION_ENABLE (CMD_COMPLETE | PARTNER_CHANGE | CONNECT_CHANGE) -> ACK_CC_CI (cmd)
 *   6. Initial GET_CONNECTOR_STATUS on connector 1
 */
static inline enum annibale_ucsi_sm_status
annibale_ucsi_ppm_init(struct annibale_ucsi_ctx *ctx, const struct annibale_ucsi_ops *ops,
    uint64_t overall_deadline_ms)
{
	if (ctx == NULL || ops == NULL) {
		return UCSI_SM_ERR_ARG;
	}
	if (!ctx->link_up) {
		return UCSI_SM_ERR_LINK_DOWN;
	}

	struct annibale_ucsi_packet pkt;
	enum annibale_ucsi_sm_status rc = annibale_ucsi_do_read(ctx, ops, overall_deadline_ms, &pkt);
	if (rc != UCSI_SM_OK) {
		return rc;
	}
	if (pkt.ucsi_version == 0U) {
		return UCSI_SM_ERR_BAD_CAPABILITY;
	}
	ctx->ucsi_version = pkt.ucsi_version;

	rc = annibale_ucsi_reset_ppm(ctx, ops, pkt.cci, overall_deadline_ms);
	if (rc != UCSI_SM_OK) {
		return rc;
	}

	uint64_t ntfy_cmd = ANNIBALE_UCSI_CMD_SET_NOTIFICATION_ENABLE |
	    ((ANNIBALE_UCSI_NTFY_CMD_COMPLETE | ANNIBALE_UCSI_NTFY_ERROR) << 16);
	rc = annibale_ucsi_exec_cmd(ctx, ops, ntfy_cmd, UCSI_CCI_CMD_COMPLETE,
	    overall_deadline_ms, &pkt);
	if (rc != UCSI_SM_OK) {
		return rc;
	}
	rc = annibale_ucsi_ack(ctx, ops, true, false, overall_deadline_ms);
	if (rc != UCSI_SM_OK) {
		return rc;
	}

	rc = annibale_ucsi_exec_cmd(ctx, ops, ANNIBALE_UCSI_CMD_GET_CAPABILITY,
	    UCSI_CCI_CMD_COMPLETE, overall_deadline_ms, &pkt);
	if (rc != UCSI_SM_OK) {
		return rc;
	}
	uint32_t cap_len = UCSI_CCI_LENGTH(pkt.cci);
	uint8_t nconn = (uint8_t)(pkt.message_in[4] & 0x7fU);
	rc = annibale_ucsi_ack(ctx, ops, true, false, overall_deadline_ms);
	if (rc != UCSI_SM_OK) {
		return rc;
	}
	if (cap_len < 5U || nconn == 0U || nconn > ANNIBALE_UCSI_MAX_CONNECTORS) {
		return UCSI_SM_ERR_BAD_CAPABILITY;
	}
	ctx->num_connectors = nconn;

	uint64_t ntfy_all = ANNIBALE_UCSI_CMD_SET_NOTIFICATION_ENABLE |
	    ((ANNIBALE_UCSI_NTFY_CMD_COMPLETE | ANNIBALE_UCSI_NTFY_PARTNER_CHANGE |
	      ANNIBALE_UCSI_NTFY_CONNECT_CHANGE | ANNIBALE_UCSI_NTFY_ERROR) << 16);
	rc = annibale_ucsi_exec_cmd(ctx, ops, ntfy_all, UCSI_CCI_CMD_COMPLETE,
	    overall_deadline_ms, &pkt);
	if (rc != UCSI_SM_OK) {
		return rc;
	}
	rc = annibale_ucsi_ack(ctx, ops, true, false, overall_deadline_ms);
	if (rc != UCSI_SM_OK) {
		return rc;
	}

	ctx->ppm_ready = true;
	return annibale_ucsi_poll_connector(ctx, ops, 1U, false, overall_deadline_ms);
}

/*
 * Service an asynchronous idle UCSI 0x13 NOTIFY or pending connector change.
 * Handles both Qualcomm firmware variants:
 *   1. NOTIFY payload directly encodes CCI connector index (conn_change_pending == true);
 *   2. NOTIFY is a bare wakeup signal with UCSI_CCI_CONNECTOR(notification) == 0, requiring
 *      a READ (0x11) to retrieve the authoritative CCI connector index (or polling connector 1
 *      on single-port boards when CCI was already cleared).
 * Emits zero GLINK traffic when neither conn_change_pending nor notify_seen is set.
 */
static inline enum annibale_ucsi_sm_status
annibale_ucsi_service_idle_notify(struct annibale_ucsi_ctx *ctx, const struct annibale_ucsi_ops *ops,
    uint64_t overall_deadline_ms, bool *polled_out, uint8_t *connector_out)
{
	if (polled_out != NULL) {
		*polled_out = false;
	}
	if (connector_out != NULL) {
		*connector_out = 0U;
	}
	if (ctx == NULL || ops == NULL) {
		return UCSI_SM_ERR_ARG;
	}
	if (!ctx->link_up || !ctx->ppm_ready) {
		return UCSI_SM_ERR_LINK_DOWN;
	}
	if (ctx->in_flight) {
		return UCSI_SM_ERR_BUSY_IN_FLIGHT;
	}

	uint8_t cidx = 0U;
	bool had_ci = false;
	if (ctx->conn_change_pending) {
		cidx = ctx->pending_connector;
		had_ci = true;
	} else if (ctx->notify_seen) {
		ctx->notify_seen = false;
		struct annibale_ucsi_packet pkt;
		enum annibale_ucsi_sm_status rrc = annibale_ucsi_do_read(ctx, ops, overall_deadline_ms, &pkt);
		if (rrc != UCSI_SM_OK) {
			return rrc;
		}
		uint32_t cci_conn = UCSI_CCI_CONNECTOR(pkt.cci);
		if (cci_conn != 0U && cci_conn <= ctx->num_connectors) {
			cidx = (uint8_t)cci_conn;
			had_ci = true;
		} else if (ctx->num_connectors == 1U) {
			cidx = 1U;
			had_ci = false;
		}
	}

	if (cidx == 0U || cidx > ctx->num_connectors) {
		ctx->conn_change_pending = false;
		ctx->pending_connector = 0U;
		return UCSI_SM_OK;
	}

	if (polled_out != NULL) {
		*polled_out = true;
	}
	if (connector_out != NULL) {
		*connector_out = cidx;
	}
	return annibale_ucsi_poll_connector(ctx, ops, cidx, had_ci, overall_deadline_ms);
}

static inline bool
annibale_ucsi_device_mode_ready(const struct annibale_ucsi_ctx *ctx)
{
	return ctx != NULL && ctx->link_up && ctx->ppm_ready && !ctx->faulted &&
	    !ctx->stale_isolated && ctx->conn_valid && ctx->conn.allow_device_mode;
}

static inline enum annibale_ucsi_headset_kind
annibale_ucsi_headset_status(const struct annibale_ucsi_ctx *ctx)
{
	if (ctx == NULL || !ctx->link_up || !ctx->ppm_ready || ctx->faulted || !ctx->conn_valid) {
		return UCSI_HEADSET_NONE;
	}
	return ctx->headset_kind;
}

#ifdef __cplusplus
}
#endif

#endif /* _ANNIBALE_USB_UCSI_H_ */
