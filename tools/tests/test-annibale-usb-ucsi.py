#!/usr/bin/env python3
"""Host ASan+UBSan tests (C11 & C++17) for S8 §6.1 / GH #31 AnnibaleUsbUcsi.h.

Exercises a simulated SM8750 ADSP PMIC GLINK owner-32779 peer covering:
  - Wire encoders (READ 12 B, WRITE 64 B CONTROL at +20, reserved zero) & owner demux
  - Hard refusal of SET_UOR (0x09) and SET_PDR (0x0b)
  - Full PPM init sequence (READ -> PPM_RESET -> NTFY -> GET_CAPABILITY -> NTFY -> STATUS)
  - Early NOTIFY (0x13) arriving before WRITE ACK (0x12)
  - Transient CCI_BUSY waiting within deadline without duplicate writes
  - DFP / Charger / Digital UFP (#31) / Analog AudioAccessory (#31) / Disconnect transitions
  - Merged post-ACK connector change detection & monotonic cable_gen
  - CCI_ERROR / NOT_SUPPORTED / 5000 ms timeout stale-reply isolation & link resync recovery
"""
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
IOKIT = ROOT / "xnu/files/iokit/Kernel"

TEST_SRC = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "AnnibaleUsbUcsi.h"

struct sim_peer {
    struct annibale_ucsi_ctx *ucsi;
    uint64_t now_ms;
    uint16_t version;
    uint8_t  num_connectors;
    uint32_t cur_cci;
    uint8_t  cur_msg_in[32];

    /* Scripted connector status returned on GET_CONNECTOR_STATUS. */
    uint16_t conn_change;
    uint16_t conn_flags;
    uint32_t conn_cci_extra; /* e.g. connector index or merged change */

    /* Fault / race injection knobs. */
    bool     early_notify;        /* deliver 0x13 BEFORE 0x12 write reply */
    bool     suppress_reset_notify; /* SM8750 real behavior: no 0x13 on PPM_RESET or NTFY(0) */
    bool     suppress_all_notify; /* test CCI polling fallback when 0x13 is absent */
    bool     hang_cci_zero;       /* keep CCI=0 after WRITE_RSP to test sync timeout */
    uint32_t reset_delay_reads;   /* return CCI=0 for N reads after PPM_RESET before RESET_COMPLETE */
    bool     reset_delay_active;
    uint32_t busy_count;          /* number of CCI_BUSY reads before completion */
    bool     drop_next_write_rsp; /* trigger timeout */
    bool     inject_cci_error;
    bool     inject_not_supported;
    bool     inject_merged_post_ack;
    uint32_t ack_reads_left;
    bool     drop_link_on_next_wait;
    bool     inject_mid_read_notify;
    bool     drop_post_ack_read;
    uint32_t write_ret_code;

    /* Queued async frames delivered on wait_step(). */
    uint8_t  q_buf[8][64];
    size_t   q_len[8];
    uint32_t q_head;
    uint32_t q_tail;

    /* Command history audit. */
    uint64_t cmd_log[64];
    uint32_t cmd_log_cnt;
};

static void
put_le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xffU);
    p[1] = (uint8_t)((v >> 8) & 0xffU);
}

static void
put_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xffU);
    p[1] = (uint8_t)((v >> 8) & 0xffU);
    p[2] = (uint8_t)((v >> 16) & 0xffU);
    p[3] = (uint8_t)((v >> 24) & 0xffU);
}

static uint64_t
get_le64(const uint8_t *p)
{
    uint64_t lo = (uint64_t)annibale_usb_le32(p);
    uint64_t hi = (uint64_t)annibale_usb_le32(p + 4U);
    return lo | (hi << 32);
}

static void
sim_push(struct sim_peer *s, const uint8_t *buf, size_t len)
{
    assert(s->q_tail - s->q_head < 8U);
    uint32_t idx = s->q_tail & 7U;
    memcpy(s->q_buf[idx], buf, len);
    s->q_len[idx] = len;
    s->q_tail++;
}

static void
sim_queue_read_rsp(struct sim_peer *s, uint32_t cci, const uint8_t msg[32], uint32_t ret_code)
{
    uint8_t rsp[UCSI_GLINK_READ_RSP_SIZE];
    memset(rsp, 0, sizeof(rsp));
    put_le32(rsp + 0U, PMIC_GLINK_OWNER_UCSI);
    put_le32(rsp + 4U, PMIC_GLINK_TYPE_REQ_RESP);
    put_le32(rsp + 8U, UCSI_GLINK_OP_READ);
    put_le16(rsp + 12U, s->version);
    put_le32(rsp + 16U, cci);
    if (msg != NULL) {
        memcpy(rsp + 28U, msg, 32U);
    }
    put_le32(rsp + 60U, ret_code);
    sim_push(s, rsp, sizeof(rsp));
}

static void
sim_queue_write_rsp(struct sim_peer *s, uint32_t ret_code)
{
    uint8_t rsp[UCSI_GLINK_WRITE_RSP_SIZE];
    memset(rsp, 0, sizeof(rsp));
    put_le32(rsp + 0U, PMIC_GLINK_OWNER_UCSI);
    put_le32(rsp + 4U, PMIC_GLINK_TYPE_REQ_RESP);
    put_le32(rsp + 8U, UCSI_GLINK_OP_WRITE);
    put_le32(rsp + 12U, ret_code);
    sim_push(s, rsp, sizeof(rsp));
}

static void
sim_queue_notify(struct sim_peer *s, uint32_t notification)
{
    uint8_t ntfy[UCSI_GLINK_NOTIFY_SIZE];
    memset(ntfy, 0, sizeof(ntfy));
    put_le32(ntfy + 0U, PMIC_GLINK_OWNER_UCSI);
    put_le32(ntfy + 4U, 2U);
    put_le32(ntfy + 8U, UCSI_GLINK_OP_NOTIFY);
    put_le32(ntfy + 12U, notification);
    sim_push(s, ntfy, sizeof(ntfy));
}

static uint64_t
sim_now(void *opaque)
{
    return ((struct sim_peer *)opaque)->now_ms;
}

static uint64_t
sim_wait(void *opaque, uint64_t wait_deadline_ms)
{
    struct sim_peer *s = (struct sim_peer *)opaque;
    if (s->drop_link_on_next_wait) {
        s->drop_link_on_next_wait = false;
        s->now_ms += 10ULL;
        annibale_ucsi_on_link_change(s->ucsi, false);
        return s->now_ms;
    }
    if (s->q_head < s->q_tail) {
        uint32_t idx = s->q_head & 7U;
        s->q_head++;
        s->now_ms += 5ULL;
        (void)annibale_ucsi_on_rx(s->ucsi, s->q_buf[idx], s->q_len[idx]);
        return s->now_ms;
    }
    /* No queued packet: advance clock to deadline to simulate timeout. */
    s->now_ms = wait_deadline_ms;
    return s->now_ms;
}

static int
sim_tx(void *opaque, const uint8_t *buf, size_t len)
{
    struct sim_peer *s = (struct sim_peer *)opaque;
    assert(annibale_pmic_glink_is_ucsi_msg(buf, len));
    uint32_t op = annibale_usb_le32(buf + 8U);
    if (op == UCSI_GLINK_OP_READ) {
        assert(len == ANNIBALE_UCSI_READ_REQ_SIZE);
        if (s->drop_post_ack_read && (s->cur_cci & UCSI_CCI_ACK_COMPLETE) != 0U) {
            if (s->ack_reads_left > 0U) {
                s->ack_reads_left--;
            } else {
                s->drop_post_ack_read = false;
                return 0; /* drop post-ACK read response to trigger timeout */
            }
        }
        uint32_t cci = s->cur_cci;
        if (s->inject_mid_read_notify) {
            /* First 0x11 read returns stale connector-change CCI while real CMD_COMPLETE 0x13 arrives mid-read. */
            s->inject_mid_read_notify = false;
            sim_queue_notify(s, s->cur_cci);
            sim_queue_read_rsp(s, (1U << 1), s->cur_msg_in, 0U);
            return 0;
        }
        if (s->hang_cci_zero) {
            cci = 0U;
        } else if (s->reset_delay_active && s->reset_delay_reads > 0U &&
            (s->cur_cci & UCSI_CCI_RESET_COMPLETE) != 0U) {
            s->reset_delay_reads--;
            cci = 0U;
        } else if (s->busy_count > 0U) {
            s->busy_count--;
            cci = UCSI_CCI_BUSY;
        } else if (s->inject_merged_post_ack && (s->cur_cci & UCSI_CCI_ACK_COMPLETE) != 0U) {
            if (s->ack_reads_left > 0U) {
                s->ack_reads_left--;
            } else {
                s->inject_merged_post_ack = false;
                cci = (1U << 1); /* merged connector 1 change arrived right after ACK */
            }
        }
        sim_queue_read_rsp(s, cci, s->cur_msg_in, 0U);
        return 0;
    }
    if (op == UCSI_GLINK_OP_WRITE) {
        assert(len == UCSI_GLINK_WRITE_REQ_SIZE);
        /* Verify reserved tail bytes are zero. */
        assert(annibale_usb_le32(buf + 60U) == 0U);
        uint64_t ctrl = get_le64(buf + 20U);
        uint8_t cmd = (uint8_t)(ctrl & 0xffULL);
        assert(cmd != ANNIBALE_UCSI_CMD_SET_UOR && cmd != ANNIBALE_UCSI_CMD_SET_PDR);
        if (s->cmd_log_cnt < 64U) {
            s->cmd_log[s->cmd_log_cnt++] = ctrl;
        }
        if (s->drop_next_write_rsp) {
            s->drop_next_write_rsp = false;
            return 0;
        }

        memset(s->cur_msg_in, 0, sizeof(s->cur_msg_in));
        uint32_t next_cci = UCSI_CCI_CMD_COMPLETE;
        if (s->inject_not_supported) {
            s->inject_not_supported = false;
            next_cci = UCSI_CCI_CMD_COMPLETE | UCSI_CCI_NOT_SUPPORTED;
        } else if (s->inject_cci_error) {
            s->inject_cci_error = false;
            next_cci = UCSI_CCI_CMD_COMPLETE | UCSI_CCI_ERROR;
        } else if (cmd == ANNIBALE_UCSI_CMD_PPM_RESET) {
            next_cci = UCSI_CCI_RESET_COMPLETE;
            if (s->reset_delay_reads > 0U) {
                s->reset_delay_active = true;
            }
        } else if (cmd == ANNIBALE_UCSI_CMD_ACK_CC_CI) {
            next_cci = UCSI_CCI_ACK_COMPLETE;
        } else if (cmd == ANNIBALE_UCSI_CMD_GET_CAPABILITY) {
            s->cur_msg_in[4] = s->num_connectors;
            next_cci = UCSI_CCI_CMD_COMPLETE | (16U << 8);
        } else if (cmd == ANNIBALE_UCSI_CMD_GET_CONNECTOR_STATUS) {
            put_le16(s->cur_msg_in + 0U, s->conn_change);
            put_le16(s->cur_msg_in + 2U, s->conn_flags);
            next_cci = UCSI_CCI_CMD_COMPLETE | (9U << 8) | s->conn_cci_extra;
        }
        s->cur_cci = next_cci;

        if (s->write_ret_code != 0U) {
            uint32_t rc = s->write_ret_code;
            s->write_ret_code = 0U;
            sim_queue_write_rsp(s, rc);
            return 0;
        }
        bool is_async_reset_cmd = (cmd == ANNIBALE_UCSI_CMD_PPM_RESET) ||
            (cmd == ANNIBALE_UCSI_CMD_SET_NOTIFICATION_ENABLE && (ctrl >> 16) == 0ULL);
        bool send_notify = !s->suppress_all_notify && !s->hang_cci_zero &&
            !(s->suppress_reset_notify && is_async_reset_cmd);
        if (s->early_notify && send_notify) {
            sim_queue_notify(s, next_cci);
            sim_queue_write_rsp(s, 0U);
        } else {
            sim_queue_write_rsp(s, 0U);
            if (send_notify) {
                sim_queue_notify(s, next_cci);
            }
        }
        return 0;
    }
    return -1;
}

static uint16_t
make_conn_flags(bool connected, bool pwr_src, bool usb_partner, uint8_t ptype)
{
    uint16_t f = 0U;
    if (connected) {
        f |= (uint16_t)UCSI_CONN_FLAGS_CONNECTED;
    }
    if (pwr_src) {
        f |= (uint16_t)UCSI_CONN_FLAGS_PWR_DIR_SRC;
    }
    if (usb_partner) {
        f |= (uint16_t)UCSI_CONN_FLAGS_PARTNER_USB;
    }
    f |= (uint16_t)(((uint32_t)ptype & UCSI_CONN_PARTNER_TYPE_MASK) << UCSI_CONN_PARTNER_TYPE_SHIFT);
    return f;
}

static void
test_wire_and_demux(void)
{
    uint8_t mca[12];
    put_le32(mca + 0U, 32778U);
    put_le32(mca + 4U, 1U);
    put_le32(mca + 8U, 1U);
    assert(!annibale_pmic_glink_is_ucsi_msg(mca, sizeof(mca)));
    assert(!annibale_pmic_glink_is_ucsi_msg(mca, 8U));
    assert(!annibale_pmic_glink_is_ucsi_msg(NULL, 12U));

    uint8_t rd[ANNIBALE_UCSI_READ_REQ_SIZE];
    assert(annibale_ucsi_encode_read_req(rd));
    assert(annibale_pmic_glink_is_ucsi_msg(rd, sizeof(rd)));
    assert(annibale_usb_le32(rd + 4U) == 1U);
    assert(annibale_usb_le32(rd + 8U) == UCSI_GLINK_OP_READ);

    uint8_t wr[UCSI_GLINK_WRITE_REQ_SIZE];
    assert(!annibale_ucsi_encode_write_req(ANNIBALE_UCSI_CMD_SET_UOR, wr));
    assert(!annibale_ucsi_encode_write_req(ANNIBALE_UCSI_CMD_SET_PDR, wr));
    assert(annibale_ucsi_encode_write_req(ANNIBALE_UCSI_CMD_PPM_RESET, wr));
    assert(get_le64(wr + 20U) == ANNIBALE_UCSI_CMD_PPM_RESET);
    assert(annibale_usb_le32(wr + 60U) == 0U);
}

static void
test_full_ppm_and_partner_transitions(void)
{
    struct annibale_ucsi_ctx ctx;
    struct sim_peer sim;
    memset(&sim, 0, sizeof(sim));
    sim.ucsi = &ctx;
    sim.now_ms = 1000ULL;
    sim.version = 0x0120U; /* UCSI 1.2 */
    sim.num_connectors = 1U;
    sim.early_notify = true; /* exercise 0x13-before-0x12 on every init command */
    sim.conn_change = 0U;
    sim.conn_flags = 0U; /* initially disconnected */

    struct annibale_ucsi_ops ops = { sim_tx, sim_wait, sim_now, &sim };
    annibale_ucsi_init(&ctx);
    assert(annibale_ucsi_ppm_init(&ctx, &ops, 20000ULL) == UCSI_SM_ERR_LINK_DOWN);

    annibale_ucsi_on_link_change(&ctx, true);
    assert(annibale_ucsi_ppm_init(&ctx, &ops, 20000ULL) == UCSI_SM_OK);
    assert(ctx.ppm_ready);
    assert(ctx.ucsi_version == 0x0120U);
    assert(ctx.num_connectors == 1U);
    assert(ctx.stats.early_notifies > 0U);
    assert(!annibale_ucsi_device_mode_ready(&ctx));
    assert(annibale_ucsi_headset_status(&ctx) == UCSI_HEADSET_NONE);
    uint32_t gen0 = ctx.cable_gen;
    assert(gen0 == 1U);

    /* Reject forbidden SET_UOR / SET_PDR via exec_cmd. */
    struct annibale_ucsi_packet dummy;
    assert(annibale_ucsi_exec_cmd(&ctx, &ops, ANNIBALE_UCSI_CMD_SET_UOR,
        UCSI_CCI_CMD_COMPLETE, 20000ULL, &dummy) == UCSI_SM_ERR_FORBIDDEN_CMD);
    assert(ctx.stats.forbidden_blocked == 1U);

    /* Reject invalid connector indices. */
    assert(annibale_ucsi_poll_connector(&ctx, &ops, 0U, false, 20000ULL) == UCSI_SM_ERR_BAD_CONNECTOR);
    assert(annibale_ucsi_poll_connector(&ctx, &ops, 2U, false, 20000ULL) == UCSI_SM_ERR_BAD_CONNECTOR);

    /* 1. Plug into USB host (DFP + USB partner) with transient BUSY + merged post-ACK notify. */
    sim.early_notify = false;
    sim.busy_count = 2U;
    sim.conn_change = (uint16_t)ANNIBALE_UCSI_CONN_CHG_CONNECT;
    sim.conn_flags = make_conn_flags(true, false, true, UCSI_PARTNER_DFP);
    sim.inject_merged_post_ack = true;
    sim.ack_reads_left = 1U;
    uint32_t prev_log = sim.cmd_log_cnt;
    assert(annibale_ucsi_poll_connector(&ctx, &ops, 1U, true, 30000ULL) == UCSI_SM_OK);
    assert(ctx.stats.busy_retries == 2U);
    assert(annibale_ucsi_device_mode_ready(&ctx));
    assert(annibale_ucsi_headset_status(&ctx) == UCSI_HEADSET_NONE);
    assert(ctx.cable_gen == gen0 + 1U);
    /* Verify ACK_CC_CI carried BOTH ACK_CMD and ACK_CONN_CHANGE AFTER GET_CONNECTOR_STATUS. */
    assert(sim.cmd_log_cnt >= prev_log + 2U);
    assert((sim.cmd_log[prev_log] & 0xffULL) == ANNIBALE_UCSI_CMD_GET_CONNECTOR_STATUS);
    assert(sim.cmd_log[prev_log + 1U] ==
        (ANNIBALE_UCSI_CMD_ACK_CC_CI | ANNIBALE_UCSI_ACK_CMD_COMPLETE | ANNIBALE_UCSI_ACK_CONN_CHANGE));
    /* Merged post-ACK connector change was captured cleanly. */
    assert(ctx.conn_change_pending && ctx.pending_connector == 1U);

    /* 2. Switch to wall charger (connected=1, usb_partner=0) -> Device mode MUST be denied. */
    sim.conn_change = (uint16_t)ANNIBALE_UCSI_CONN_CHG_CONNECT;
    sim.conn_flags = make_conn_flags(true, false, false, UCSI_PARTNER_NONE);
    assert(annibale_ucsi_poll_connector(&ctx, &ops, 1U, true, 40000ULL) == UCSI_SM_OK);
    assert(!annibale_ucsi_device_mode_ready(&ctx));
    assert(annibale_ucsi_headset_status(&ctx) == UCSI_HEADSET_NONE);
    assert(ctx.cable_gen == gen0 + 2U);

    /* 3. Digital UAC Type-C headset (UFP, partner_type=2) -> Device denied, #31 DIGITAL_UFP. */
    sim.conn_change = (uint16_t)ANNIBALE_UCSI_CONN_CHG_CONNECT;
    sim.conn_flags = make_conn_flags(true, true, true, UCSI_PARTNER_UFP);
    assert(annibale_ucsi_poll_connector(&ctx, &ops, 1U, true, 50000ULL) == UCSI_SM_OK);
    assert(!annibale_ucsi_device_mode_ready(&ctx));
    assert(annibale_ucsi_headset_status(&ctx) == UCSI_HEADSET_DIGITAL_UFP);
    assert(ctx.cable_gen == gen0 + 3U);

    /* 4. Passive analog Type-C headset (AudioAccessory, partner_type=6) -> #31 ANALOG_ACCESSORY. */
    sim.conn_change = (uint16_t)ANNIBALE_UCSI_CONN_CHG_CONNECT;
    sim.conn_flags = make_conn_flags(true, false, false, UCSI_PARTNER_AUDIO_ACCESSORY);
    assert(annibale_ucsi_poll_connector(&ctx, &ops, 1U, true, 60000ULL) == UCSI_SM_OK);
    assert(!annibale_ucsi_device_mode_ready(&ctx));
    assert(annibale_ucsi_headset_status(&ctx) == UCSI_HEADSET_ANALOG_ACCESSORY);
    assert(ctx.cable_gen == gen0 + 4U);
}

static void
test_errors_timeout_and_resync(void)
{
    struct annibale_ucsi_ctx ctx;
    struct sim_peer sim;
    memset(&sim, 0, sizeof(sim));
    sim.ucsi = &ctx;
    sim.now_ms = 100ULL;
    sim.version = 0x0120U;
    sim.num_connectors = 1U;
    sim.conn_flags = make_conn_flags(true, false, true, UCSI_PARTNER_DFP);

    struct annibale_ucsi_ops ops = { sim_tx, sim_wait, sim_now, &sim };
    annibale_ucsi_init(&ctx);
    annibale_ucsi_on_link_change(&ctx, true);
    assert(annibale_ucsi_ppm_init(&ctx, &ops, 20000ULL) == UCSI_SM_OK);
    assert(annibale_ucsi_device_mode_ready(&ctx));

    /* CCI_ERROR revokes Device mode. */
    sim.inject_cci_error = true;
    assert(annibale_ucsi_poll_connector(&ctx, &ops, 1U, false, 30000ULL) == UCSI_SM_ERR_CCI_ERROR);
    assert(!annibale_ucsi_device_mode_ready(&ctx));

    /* Re-establish DFP, then test NOT_SUPPORTED revokes it. */
    assert(annibale_ucsi_poll_connector(&ctx, &ops, 1U, false, 40000ULL) == UCSI_SM_OK);
    assert(annibale_ucsi_device_mode_ready(&ctx));
    sim.inject_not_supported = true;
    assert(annibale_ucsi_poll_connector(&ctx, &ops, 1U, false, 50000ULL) == UCSI_SM_ERR_NOT_SUPPORTED);
    assert(!annibale_ucsi_device_mode_ready(&ctx));

    /* Timeout isolates stale replies and enforces UCSI_WAIT_TIME_MS (5000 ms) cap. */
    assert(annibale_ucsi_poll_connector(&ctx, &ops, 1U, false, 60000ULL) == UCSI_SM_OK);
    assert(annibale_ucsi_device_mode_ready(&ctx));
    uint64_t t_before = sim.now_ms;
    sim.drop_next_write_rsp = true;
    assert(annibale_ucsi_poll_connector(&ctx, &ops, 1U, false, t_before + 999999ULL) == UCSI_SM_ERR_TIMEOUT);
    assert(sim.now_ms == t_before + ANNIBALE_UCSI_WAIT_TIME_MS);
    assert(ctx.stale_isolated && ctx.faulted && !annibale_ucsi_device_mode_ready(&ctx));

    /* Late stale WRITE reply after timeout is dropped cleanly; new commands refused until resync. */
    uint8_t late_wr[UCSI_GLINK_WRITE_RSP_SIZE];
    memset(late_wr, 0, sizeof(late_wr));
    put_le32(late_wr + 0U, PMIC_GLINK_OWNER_UCSI);
    put_le32(late_wr + 4U, PMIC_GLINK_TYPE_REQ_RESP);
    put_le32(late_wr + 8U, UCSI_GLINK_OP_WRITE);
    assert(annibale_ucsi_on_rx(&ctx, late_wr, sizeof(late_wr)) == UCSI_OK);
    assert(ctx.stats.stale_dropped == 1U);
    assert(annibale_ucsi_poll_connector(&ctx, &ops, 1U, false, sim.now_ms + 10000ULL) ==
        UCSI_SM_ERR_STALE_ISOLATED);

    /* Link down + link up clears stale isolation and cleanly re-initializes PPM. */
    annibale_ucsi_on_link_change(&ctx, false);
    annibale_ucsi_on_link_change(&ctx, true);
    assert(annibale_ucsi_ppm_init(&ctx, &ops, sim.now_ms + 20000ULL) == UCSI_SM_OK);
    assert(annibale_ucsi_device_mode_ready(&ctx));

    /* Mid-command link drop returns LINK_RESET and revokes partner. */
    sim.drop_link_on_next_wait = true;
    assert(annibale_ucsi_poll_connector(&ctx, &ops, 1U, false, sim.now_ms + 20000ULL) ==
        UCSI_SM_ERR_LINK_RESET);
    assert(!annibale_ucsi_device_mode_ready(&ctx));

    /* Reconnect and verify #247 fixes: mid-read notify lost-wakeup prevention, PARTNER_CHANGE ack,
     * out-of-range connector notify rejection, and post-ACK read timeout propagation. */
    annibale_ucsi_on_link_change(&ctx, true);
    assert(annibale_ucsi_ppm_init(&ctx, &ops, sim.now_ms + 20000ULL) == UCSI_SM_OK);
    assert(annibale_ucsi_device_mode_ready(&ctx));

    /* Out-of-range connector index (9 > 4) in 0x13 must NOT set conn_change_pending. */
    ctx.conn_change_pending = false;
    ctx.pending_connector = 0U;
    uint8_t bad_ntfy[UCSI_GLINK_NOTIFY_SIZE];
    memset(bad_ntfy, 0, sizeof(bad_ntfy));
    put_le32(bad_ntfy + 0U, PMIC_GLINK_OWNER_UCSI);
    put_le32(bad_ntfy + 4U, 2U);
    put_le32(bad_ntfy + 8U, UCSI_GLINK_OP_NOTIFY);
    put_le32(bad_ntfy + 12U, (9U << 1));
    assert(annibale_ucsi_on_rx(&ctx, bad_ntfy, sizeof(bad_ntfy)) == UCSI_OK);
    assert(!ctx.conn_change_pending && ctx.pending_connector == 0U);

    /* Mid-read CMD_COMPLETE 0x13 arrival must wake immediately (no 5000 ms timeout) + PARTNER_CHANGE sets ACK_CI. */
    sim.conn_change = (uint16_t)ANNIBALE_UCSI_CONN_CHG_PARTNER;
    sim.conn_flags = make_conn_flags(true, false, true, UCSI_PARTNER_DFP);
    sim.inject_mid_read_notify = true;
    uint64_t t_mid = sim.now_ms;
    sim.cmd_log_cnt = 0U;
    uint32_t log_before = sim.cmd_log_cnt;
    assert(annibale_ucsi_poll_connector(&ctx, &ops, 1U, false, t_mid + 20000ULL) == UCSI_SM_OK);
    assert(sim.now_ms < t_mid + 1000ULL);
    assert(sim.cmd_log_cnt >= log_before + 2U);
    assert(sim.cmd_log[log_before + 1U] ==
        (ANNIBALE_UCSI_CMD_ACK_CC_CI | ANNIBALE_UCSI_ACK_CMD_COMPLETE | ANNIBALE_UCSI_ACK_CONN_CHANGE));

    /* Post-ACK read timeout must propagate UCSI_SM_ERR_TIMEOUT (never swallowed as UCSI_SM_OK). */
    sim.drop_post_ack_read = true;
    sim.ack_reads_left = 1U;
    assert(annibale_ucsi_poll_connector(&ctx, &ops, 1U, false, sim.now_ms + 20000ULL) ==
        UCSI_SM_ERR_TIMEOUT);
    assert(ctx.stale_isolated && ctx.faulted && !annibale_ucsi_device_mode_ready(&ctx));
}

static void
test_sm8750_k90_reset_and_poll_fallback(void)
{
    /* 1. Exact Wave 15 K90 silicon scenario: ver=0x0110, initial CCI=RESET_COMPLETE (0x08000000),
     *    ZERO 0x13 NOTIFY on pre-reset SET_NOTIFICATION_ENABLE(0) and PPM_RESET, delayed
     *    RESET_COMPLETE across 2 READ polls, connected Mac USB DFP partner. */
    struct annibale_ucsi_ctx ctx;
    struct sim_peer sim;
    memset(&sim, 0, sizeof(sim));
    sim.ucsi = &ctx;
    sim.now_ms = 5000ULL;
    sim.version = 0x0110U;
    sim.cur_cci = UCSI_CCI_RESET_COMPLETE;
    sim.num_connectors = 1U;
    sim.suppress_reset_notify = true;
    sim.reset_delay_reads = 2U;
    sim.conn_change = 0U;
    sim.conn_flags = make_conn_flags(true, false, true, UCSI_PARTNER_DFP);

    struct annibale_ucsi_ops ops = { sim_tx, sim_wait, sim_now, &sim };
    annibale_ucsi_init(&ctx);
    annibale_ucsi_on_link_change(&ctx, true);
    assert(annibale_ucsi_ppm_init(&ctx, &ops, sim.now_ms + 10000ULL) == UCSI_SM_OK);
    assert(ctx.ppm_ready);
    assert(ctx.ucsi_version == 0x0110U);
    assert(ctx.num_connectors == 1U);
    assert(annibale_ucsi_device_mode_ready(&ctx));
    /* First two writes must be SET_NOTIFICATION_ENABLE(0) clear then PPM_RESET. */
    assert(sim.cmd_log_cnt >= 4U);
    assert(sim.cmd_log[0] == ANNIBALE_UCSI_CMD_SET_NOTIFICATION_ENABLE);
    assert(sim.cmd_log[1] == ANNIBALE_UCSI_CMD_PPM_RESET);
    assert((sim.cmd_log[2] & 0xffULL) == ANNIBALE_UCSI_CMD_SET_NOTIFICATION_ENABLE);
    assert((sim.cmd_log[2] >> 16) == (ANNIBALE_UCSI_NTFY_CMD_COMPLETE | ANNIBALE_UCSI_NTFY_ERROR));

    /* 2. Full polling fallback when firmware omits 0x13 NOTIFY on EVERY command (incl. sync writes). */
    memset(&sim, 0, sizeof(sim));
    sim.ucsi = &ctx;
    sim.now_ms = 100ULL;
    sim.version = 0x0110U;
    sim.cur_cci = UCSI_CCI_RESET_COMPLETE;
    sim.num_connectors = 1U;
    sim.suppress_all_notify = true;
    sim.conn_flags = make_conn_flags(true, false, true, UCSI_PARTNER_DFP);
    annibale_ucsi_init(&ctx);
    annibale_ucsi_on_link_change(&ctx, true);
    assert(annibale_ucsi_ppm_init(&ctx, &ops, sim.now_ms + 10000ULL) == UCSI_SM_OK);
    assert(ctx.stats.rx_notifies == 0U);
    assert(ctx.ppm_ready && annibale_ucsi_device_mode_ready(&ctx));

    /* 3. Hung PPM after WRITE_RSP (no 0x13 NOTIFY and CCI stays 0) must still time out cleanly. */
    uint64_t t_before = sim.now_ms;
    sim.hang_cci_zero = true;
    assert(annibale_ucsi_poll_connector(&ctx, &ops, 1U, false, t_before + 999999ULL) ==
        UCSI_SM_ERR_TIMEOUT);
    assert(sim.now_ms >= t_before + ANNIBALE_UCSI_WAIT_TIME_MS);
    assert(ctx.stale_isolated && ctx.faulted && !annibale_ucsi_device_mode_ready(&ctx));
}

static void
test_idle_notify_unplug_replug(void)
{
    struct annibale_ucsi_ctx ctx;
    struct sim_peer sim;
    memset(&sim, 0, sizeof(sim));
    sim.ucsi = &ctx;
    sim.now_ms = 1000ULL;
    sim.version = 0x0110U;
    sim.cur_cci = UCSI_CCI_RESET_COMPLETE;
    sim.num_connectors = 1U;
    sim.suppress_reset_notify = true;
    sim.conn_flags = make_conn_flags(true, false, true, UCSI_PARTNER_DFP);

    struct annibale_ucsi_ops ops = { sim_tx, sim_wait, sim_now, &sim };
    annibale_ucsi_init(&ctx);
    annibale_ucsi_on_link_change(&ctx, true);
    assert(annibale_ucsi_ppm_init(&ctx, &ops, sim.now_ms + 10000ULL) == UCSI_SM_OK);
    assert(annibale_ucsi_device_mode_ready(&ctx));
    uint32_t gen0 = ctx.cable_gen;

    /* 1. Idle with no notification emits zero GLINK traffic. */
    uint32_t tx_r0 = ctx.stats.tx_reads;
    uint32_t tx_w0 = ctx.stats.tx_writes;
    bool polled = true;
    uint8_t cidx = 99U;
    assert(annibale_ucsi_service_idle_notify(&ctx, &ops, sim.now_ms + 5000ULL, &polled, &cidx) == UCSI_SM_OK);
    assert(!polled && cidx == 0U && ctx.stats.tx_reads == tx_r0 && ctx.stats.tx_writes == tx_w0);

    /* 2. Unsolicited 0x13 NOTIFY with notification=0x1 (UCSI_CCI_CONNECTOR == 0) on cable unplug:
     *    service_idle_notify must READ CCI (0x11), see connector 1, and revoke Device mode! */
    sim.conn_change = ANNIBALE_UCSI_CONN_CHG_CONNECT;
    sim.conn_flags = make_conn_flags(false, false, false, UCSI_PARTNER_NONE);
    sim.cur_cci = (1U << 1); /* connector 1 in READ CCI */
    uint8_t bare_ntfy[UCSI_GLINK_NOTIFY_SIZE];
    memset(bare_ntfy, 0, sizeof(bare_ntfy));
    put_le32(bare_ntfy + 0U, PMIC_GLINK_OWNER_UCSI);
    put_le32(bare_ntfy + 4U, 2U);
    put_le32(bare_ntfy + 8U, UCSI_GLINK_OP_NOTIFY);
    put_le32(bare_ntfy + 12U, 0x1U); /* connector bits [7:1] == 0 */
    assert(annibale_ucsi_on_rx(&ctx, bare_ntfy, sizeof(bare_ntfy)) == UCSI_OK);
    assert(!ctx.conn_change_pending && ctx.notify_seen);
    assert(annibale_ucsi_service_idle_notify(&ctx, &ops, sim.now_ms + 5000ULL, &polled, &cidx) == UCSI_SM_OK);
    assert(polled && cidx == 1U && !annibale_ucsi_device_mode_ready(&ctx) && ctx.cable_gen == gen0 + 1U);

    /* 3. Replug with direct connector-indexed 0x13 NOTIFY (connector 1 in notification) restores DFP. */
    sim.conn_change = ANNIBALE_UCSI_CONN_CHG_CONNECT | ANNIBALE_UCSI_CONN_CHG_PARTNER;
    sim.conn_flags = make_conn_flags(true, false, true, UCSI_PARTNER_DFP);
    put_le32(bare_ntfy + 12U, (1U << 1));
    assert(annibale_ucsi_on_rx(&ctx, bare_ntfy, sizeof(bare_ntfy)) == UCSI_OK);
    assert(ctx.conn_change_pending && ctx.pending_connector == 1U);
    assert(annibale_ucsi_service_idle_notify(&ctx, &ops, sim.now_ms + 5000ULL, &polled, &cidx) == UCSI_SM_OK);
    assert(polled && cidx == 1U && annibale_ucsi_device_mode_ready(&ctx) && ctx.cable_gen == gen0 + 2U);
}

int
main(void)
{
    test_wire_and_demux();
    test_full_ppm_and_partner_transitions();
    test_errors_timeout_and_resync();
    test_sm8750_k90_reset_and_poll_fallback();
    test_idle_notify_unplug_replug();
    puts("AnnibaleUsbUcsi.h C11/C++17 ASan+UBSan checks: passed");
    return 0;
}
"""


def run_build(lang: str, ext: str, std_flag: str) -> None:
    with tempfile.TemporaryDirectory(prefix=f"usb-ucsi-{lang}-") as td:
        src = Path(td) / f"test.{ext}"
        exe = Path(td) / "test"
        src.write_text(TEST_SRC)
        compiler = "cc" if lang == "c11" else "c++"
        subprocess.run(
            [compiler, std_flag, "-Wall", "-Wextra", "-Werror",
             "-Wshorten-64-to-32", "-Wimplicit-int-conversion", "-Wshadow",
             "-fsanitize=address,undefined", "-I", str(IOKIT),
             str(src), "-o", str(exe)],
            check=True,
        )
        subprocess.run([str(exe)], check=True)


def main() -> None:
    run_build("c11", "c", "-std=c11")
    run_build("cpp17", "cpp", "-std=c++17")


if __name__ == "__main__":
    main()
