/*
 * ADSP SMEM GLINK "fastrpcglink-apps-dsp" Stage 2 transport, session bringup & apps_std listeners.
 *
 * Matches sm8750-xiaomi-annibale.dts (qcom,fastrpc -> adsp):
 *   label = "adsp";
 *   qcom,glink-channels = "fastrpcglink-apps-dsp";
 *   qcom,intents = <0x181 0x40>;
 *   memory-region = <&adsp_mem_heap>; (0xc00000 12 MiB)
 *   compute-cb@2: pd-type = <3>, reg = <4>, iommus = <0x1004/0x80, 0x1044/0x20>
 *
 * Each session walks INIT_ATTACH, remotectl_open(listener1 URI), register, adsp_listener_init2 and
 * then loops on adsp_listener_next2, serving the reverse requests of its PD.  The root session
 * starts once the channel has a remote intent.  The sensors session starts like sscrpcd does on
 * Android, after the sensors PD is up and the files it serves are mounted: Android's adsprpc
 * driver refuses INIT_ATTACH_SNS until the sensor_pd PDR state is up, and the sensors PD only
 * publishes SNS_CLIENT (QMI service 400) once it runs, which is what this side watches.  The
 * attach is retried while the PD is still coming up.
 *
 * Threads: the GLINK receive path (glink_poll_rx(), also run inside annibale_adsp_gpr_send() and the
 * PMIC sender) only reassembles messages into the RX ring and wakes the service thread.  Like
 * adsprpcd's and sscrpcd's listener threads on Android, the service thread "annibale-fastrpc" does
 * everything that may block or go deep into the stack: reverse requests with their VFS calls, the
 * sensors PD watch and buffer setup, and the next2 replies.  Each session has at most one invoke
 * outstanding, so the ring holds at most one message per session while the thread is busy.
 *
 * Included by annibale_adsp.c after annibale_adsp_ipcrtr.inc and before glink_poll_rx().
 */

#include "annibale_adsp_fastrpc_smmu.inc"
#include "annibale_adsp_fastrpc_rpc.inc"

#define ADSP_FASTRPC_CHAN         "fastrpcglink-apps-dsp"
#define ADSP_FASTRPC_OUR_CID      5u
#define ADSP_FASTRPC_INTENT_SIZE  0x0400u
#define ADSP_FASTRPC_INTENT_COUNT 8u
#define ADSP_FASTRPC_REASM_MAX    4096u
#define ADSP_FASTRPC_RX_RING_SZ   4u
#define ADSP_FASTRPC_LOG_MAX      16u
#define ADSP_FASTRPC_INTENT_LOG_MAX 8u
#define ADSP_FASTRPC_INIT_RETRIES 3u
#define ADSP_FASTRPC_CTX_TIMEOUT_US 2000000ULL
#define ADSP_FASTRPC_REMOTE_INTENT_MIN 512u
#define ADSP_FASTRPC_INTENT_REQ_INTERVAL_US 500000ULL
#define ADSP_FASTRPC_INTENT_REQ_RETRIES 10u
#define ADSP_FASTRPC_SNS_CLIENT_SVC 400u          /* QMI SNS_CLIENT, served by the sensors PD */
#define ADSP_FASTRPC_SNS_ATTACH_TRIES 10u
#define ADSP_FASTRPC_SNS_RETRY_US   2000000ULL
#define ADSP_FASTRPC_SNS_POLL_US    1000000ULL

struct adsp_fastrpc_reasm {
	uint16_t cid;
	uint32_t total_len;
	uint32_t raw_total;
	uint32_t assembled_len;
	bool     in_progress;
	bool     oversize;
	uint8_t  buf[ADSP_FASTRPC_REASM_MAX];
};

struct adsp_fastrpc_rx_slot {
	bool     used;
	uint32_t len;
	uint8_t  buf[ADSP_FASTRPC_REASM_MAX];
};

static uint16_t adsp_fastrpc_our_cid, adsp_fastrpc_their_cid;
static bool adsp_fastrpc_our_ack, adsp_fastrpc_ready;
static uint32_t adsp_fastrpc_rx_count, adsp_fastrpc_intent_logs;
static struct glink_intent_pool adsp_fastrpc_intents;

static struct adsp_fastrpc_reasm adsp_fastrpc_rx;
static struct adsp_fastrpc_rx_slot adsp_fastrpc_rx_ring[ADSP_FASTRPC_RX_RING_SZ];
static uint32_t adsp_fastrpc_rx_head, adsp_fastrpc_rx_tail;
static uint32_t adsp_fastrpc_ctx_seq;
static uint64_t adsp_fastrpc_intent_req_us;
static uint32_t adsp_fastrpc_intent_reqs;
static volatile bool adsp_fastrpc_sns_pd_up;
static bool adsp_fastrpc_sns_wait_logged;
static volatile uint32_t adsp_fastrpc_kick_gen;

#ifdef ADSP_FASTRPC_HOST_TEST
static uint64_t (*adsp_fastrpc_test_now_us)(void);
static uint32_t adsp_fastrpc_test_kicks;
static uint64_t adsp_fastrpc_now_us(void) { return adsp_fastrpc_test_now_us ? adsp_fastrpc_test_now_us() : 0ULL; }
static void adsp_fastrpc_svc_lock(void) {}
static void adsp_fastrpc_svc_unlock(void) {}
static void adsp_fastrpc_kick(void)
{
	__atomic_add_fetch(&adsp_fastrpc_kick_gen, 1u, __ATOMIC_RELEASE);
	adsp_fastrpc_test_kicks++;
}
#else
#include <kern/sched_prim.h>

static LCK_MTX_DECLARE(adsp_fastrpc_svc_mtx, &annibale_ipc_lock_group);
static int adsp_fastrpc_wake;           /* wait event of the service thread */
static bool adsp_fastrpc_thread_tried;
static uint64_t adsp_fastrpc_now_us(void) { return now_us(); }
static void adsp_fastrpc_svc_lock(void) { lck_mtx_lock(&adsp_fastrpc_svc_mtx); }
static void adsp_fastrpc_svc_unlock(void) { lck_mtx_unlock(&adsp_fastrpc_svc_mtx); }
/* From the receive path: never blocks. */
static void adsp_fastrpc_kick(void)
{
	__atomic_add_fetch(&adsp_fastrpc_kick_gen, 1u, __ATOMIC_RELEASE);
	thread_wakeup((event_t)&adsp_fastrpc_wake);
}
#endif

static void
adsp_fastrpc_note_sns_pd(bool up, uint32_t srv_node, uint32_t srv_port)
{
	bool was_up = adsp_fastrpc_sns_pd_up;
	if (up != was_up) {
		say("fastrpc: sensors PD %s (SNS_CLIENT at node %u port %u)\n", up ? "up" : "gone", srv_node, srv_port);
	}
	adsp_fastrpc_sns_pd_up = up;
	if (up && !was_up) {
		adsp_fastrpc_kick();
	}
}

#ifndef ADSP_FASTRPC_HOST_TEST
static struct annibale_qrtr_port *adsp_fastrpc_qrtr_port;
static uint64_t adsp_fastrpc_qrtr_fresh_us;

static void
adsp_fastrpc_qrtr_server(void *context __unused, bool arrived, uint32_t service, uint32_t svc_version __unused,
    uint32_t instance __unused, uint32_t srv_node, uint32_t srv_port)
{
	if (service == ADSP_FASTRPC_SNS_CLIENT_SVC) {
		adsp_fastrpc_note_sns_pd(arrived, srv_node, srv_port);
	}
}

/* Ask the router about SNS_CLIENT; servers that exist already are told on the next fresh pass. */
static void
adsp_fastrpc_watch_sns_pd(uint64_t now)
{
	if (adsp_fastrpc_qrtr_port == NULL) {
		adsp_fastrpc_qrtr_port = annibale_qrtr.open(NULL, adsp_fastrpc_qrtr_server, NULL);
		if (adsp_fastrpc_qrtr_port == NULL ||
		    annibale_qrtr.lookup(adsp_fastrpc_qrtr_port, ADSP_FASTRPC_SNS_CLIENT_SVC, 1u, 0u) != 0) {
			return;
		}
	}
	if (!adsp_fastrpc_sns_pd_up && now - adsp_fastrpc_qrtr_fresh_us >= ADSP_FASTRPC_SNS_POLL_US) {
		adsp_fastrpc_qrtr_fresh_us = now;
		annibale_qrtr_fresh();
	}
}
#else
static void adsp_fastrpc_watch_sns_pd(uint64_t now) { (void)now; }
#endif

static void
adsp_fastrpc_stop(struct adsp_fastrpc_sess *s, const char *why)
{
	static const char *const stage_names[] = {
		"idle", "INIT_ATTACH", "remotectl_open", "listener_register",
		"listener_init2", "listener_next2", "failed",
	};
	uint32_t st = (uint32_t)s->stage;

	say("fastrpc: %s bringup stopped at %s: %s\n", s->name,
	    st < sizeof(stage_names) / sizeof(stage_names[0]) ? stage_names[st] : "?", why);
	s->stage = FASTRPC_STAGE_FAILED;
}

static void
adsp_fastrpc_queue_intents(uint16_t cid)
{
	for (uint32_t i = 0; i < ADSP_FASTRPC_INTENT_COUNT; i++) {
		uint32_t pkt[4] = {
			GLINK_INTENT | ((uint32_t)cid << 16),
			1u,
			ADSP_FASTRPC_INTENT_SIZE,
			i + 1u,
		};
		glink_q_write(glink_our_q, glink_our_q_size, &glink_tx_write_pos, pkt, sizeof(pkt));
	}
}

static void
adsp_fastrpc_reset_intents(void)
{
	lck_mtx_lock(&glink_intent_lock);
	struct glink_remote_intent *cur = adsp_fastrpc_intents.head;
	adsp_fastrpc_intents.head = NULL;
	lck_mtx_unlock(&glink_intent_lock);
	while (cur != NULL) {
		struct glink_remote_intent *next = cur->next;
		kfree_type(struct glink_remote_intent, cur);
		cur = next;
	}
}

static void
adsp_fastrpc_sess_reset(struct adsp_fastrpc_sess *s)
{
	s->stage = FASTRPC_STAGE_IDLE;
	s->pending_tx = FASTRPC_TX_NONE;
	s->pending_tx_since_us = 0;
	s->inflight_ctx = 0;
	s->inflight_sent_us = 0;
	s->init_attempts = 0;
	s->next_attempt_us = 0;
	s->next2_out0_off = 0;
	s->next2_out1_off = 0;
	s->next2_out1_cap = 0;
	s->open_out_off = 0;
	s->open_err_off = 0;
	s->mod_handle = 0;
	s->prev_rev_ctx = 0;
	s->prev_rev_rc = 0;
	s->prev_outbufs_len = 0;
}

static void
adsp_fastrpc_reset(void)
{
	adsp_fastrpc_svc_lock();
	adsp_fastrpc_our_cid = 0;
	adsp_fastrpc_their_cid = 0;
	adsp_fastrpc_our_ack = false;
	adsp_fastrpc_ready = false;
	adsp_fastrpc_rx_count = 0;
	adsp_fastrpc_intent_logs = 0;
	adsp_fastrpc_ctx_seq = 0;
	adsp_fastrpc_intent_req_us = 0;
	adsp_fastrpc_intent_reqs = 0;
	adsp_fastrpc_sns_wait_logged = false;
	adsp_fastrpc_sess_reset(&adsp_fastrpc_root);
	adsp_fastrpc_sess_reset(&adsp_fastrpc_sns);
	adsp_fastrpc_missing_logs = 0;
	adsp_fastrpc_open_logs = 0;
	adsp_fastrpc_open_count = 0;
	bzero(&adsp_fastrpc_rx, sizeof(adsp_fastrpc_rx));
	bzero(adsp_fastrpc_rx_ring, sizeof(adsp_fastrpc_rx_ring));
	adsp_fastrpc_rx_head = 0;
	adsp_fastrpc_rx_tail = 0;
	adsp_fastrpc_reset_intents();
	adsp_fastrpc_close_all_fds();
	adsp_fastrpc_free_buf();
	adsp_fastrpc_smmu_teardown();
	adsp_fastrpc_svc_unlock();
	adsp_fastrpc_kick();
}


static void
adsp_fastrpc_request_open(void)
{
	if (adsp_fastrpc_our_cid == 0) {
		adsp_fastrpc_our_cid = ADSP_FASTRPC_OUR_CID;
		glink_send_open(adsp_fastrpc_our_cid, ADSP_FASTRPC_CHAN);
	}
}

static void
adsp_fastrpc_note_ready(void)
{
	if (adsp_fastrpc_our_ack && adsp_fastrpc_their_cid != 0 && !adsp_fastrpc_ready) {
		adsp_fastrpc_ready = true;
		adsp_fastrpc_queue_intents(adsp_fastrpc_our_cid);
		say("fastrpc: channel %s up (lcid=%u rcid=%u, intents=%ux%uB)\n",
		    ADSP_FASTRPC_CHAN, adsp_fastrpc_our_cid, adsp_fastrpc_their_cid,
		    ADSP_FASTRPC_INTENT_COUNT, ADSP_FASTRPC_INTENT_SIZE);
		adsp_fastrpc_kick();
	}
}

static void
adsp_fastrpc_on_open(const char *name, uint16_t their_cid)
{
	if (strcmp(name, ADSP_FASTRPC_CHAN) == 0) {
		adsp_fastrpc_their_cid = their_cid;
		adsp_fastrpc_request_open();
		adsp_fastrpc_note_ready();
	}
}

static void
adsp_fastrpc_on_open_ack(uint16_t cid)
{
	if (cid != 0 && cid == adsp_fastrpc_our_cid) {
		adsp_fastrpc_our_ack = true;
		adsp_fastrpc_note_ready();
	}
}

static void
adsp_fastrpc_on_intent_req(uint16_t their_cid)
{
	if (their_cid != 0 && their_cid == adsp_fastrpc_their_cid && adsp_fastrpc_our_cid != 0) {
		adsp_fastrpc_queue_intents(adsp_fastrpc_our_cid);
	}
}

static void
adsp_fastrpc_on_intent(uint16_t their_cid, uint32_t iid, uint32_t sz)
{
	if (their_cid != 0 && their_cid == adsp_fastrpc_their_cid) {
		glink_add_their_intent(&adsp_fastrpc_intents, iid, sz);
		if (adsp_fastrpc_intent_logs < ADSP_FASTRPC_INTENT_LOG_MAX) {
			adsp_fastrpc_intent_logs++;
			say("fastrpc: remote intent #%u id=%u size=%u\n", adsp_fastrpc_intent_logs, iid, sz);
		}
		adsp_fastrpc_kick();
	}
}

static void
adsp_fastrpc_on_tx_done(uint32_t iid, bool reuse)
{
	glink_complete_their_intent(&adsp_fastrpc_intents, iid, reuse);
}

static bool
adsp_fastrpc_tx_send(const void *data, uint32_t length)
{
	if (!adsp_fastrpc_ready || glink_our_q == 0 || adsp_fastrpc_our_cid == 0 ||
	    adsp_fastrpc_their_cid == 0 || data == NULL || length == 0) {
		return false;
	}
	uint32_t iid = 0;
	if (!glink_try_take_their_intent(&adsp_fastrpc_intents, adsp_fastrpc_our_cid, length, &iid)) {
		return false;
	}
	uint32_t max_chunk = (glink_our_q_size > 128u) ? (glink_our_q_size - 64u) : length;
	if (max_chunk > 512u) {
		max_chunk = 512u;
	}
	uint32_t sent_off = 0;
	while (sent_off < length) {
		uint32_t chunk = length - sent_off;
		if (chunk > max_chunk) {
			chunk = max_chunk;
		}
		uint32_t left = length - (sent_off + chunk);
		uint16_t cmd = (sent_off == 0) ? GLINK_TX_DATA : GLINK_TX_DATA_CONT;
		uint32_t w0 = (uint32_t)cmd | ((uint32_t)adsp_fastrpc_our_cid << 16);
		uint8_t pkt[16 + 512];
		memcpy(pkt + 0, &w0, 4u);
		memcpy(pkt + 4, &iid, 4u);
		memcpy(pkt + 8, &chunk, 4u);
		memcpy(pkt + 12, &left, 4u);
		memcpy(pkt + 16, (const uint8_t *)data + sent_off, chunk);
		if (!glink_q_write(glink_our_q, glink_our_q_size, &glink_tx_write_pos, pkt, 16u + chunk)) {
			if (sent_off == 0) {
				glink_complete_their_intent(&adsp_fastrpc_intents, iid, true);
			}
			return false;
		}
		sent_off += chunk;
	}
	return true;
}

/*
 * Every invoke carries the metadata page built by adsp_fastrpc_build_invoke(), also with zero
 * scalars: Linux fastrpc_internal_invoke() always runs fastrpc_get_args(), so msg.addr is never 0.
 * The root PD relies on it for the listener handles: with addr 0 it takes the no-argument path
 * (adsp.b09 0xf0261134) and, for handle 3 or 7 (0xf02612e4), calls
 * fastrpc_invalidate_input_buffers() with a NULL argument array, which returns
 * 0x8000040e (AEE_EBADPARM, 0xf0260e44 -> 0xf0260ecc) before mod_table_invoke is reached.
 */
static bool
adsp_fastrpc_send_invoke(struct adsp_fastrpc_sess *s, uint32_t handle, uint32_t sc, uint32_t pkt_size,
    bool kernel_msg)
{
	struct fastrpc_wire_msg msg;
	uint64_t seq = ++adsp_fastrpc_ctx_seq;
	uint64_t ctx = (seq << 16) | 0x0100ULL | (uint64_t)(s->pd & 0xffu);
	uint64_t sid_hi = ADSP_FASTRPC_SID_HI;

	memset(&msg, 0, sizeof(msg));
	msg.client_id = kernel_msg ? 0 : s->client_id;
	msg.tid = 1;
	msg.ctx = ctx;
	msg.handle = handle;
	msg.sc = sc;
	msg.addr = sid_hi | s->buf_pa;
	msg.size = adsp_fastrpc_align_up(pkt_size, ADSP_FASTRPC_PAGE_SIZE);

	if (!adsp_fastrpc_tx_send(&msg, sizeof(msg))) {
		return false;
	}
	s->inflight_ctx = ctx;
	s->inflight_sent_us = adsp_fastrpc_now_us();
	return true;
}

static void
adsp_fastrpc_log_msg(const uint8_t *buf, uint32_t len, bool oversize, uint32_t raw_total)
{
	adsp_fastrpc_rx_count++;
	if (adsp_fastrpc_rx_count > ADSP_FASTRPC_LOG_MAX) {
		return;
	}
	if (oversize) {
		say("fastrpc: rx #%u oversize total=%u\n", adsp_fastrpc_rx_count, raw_total);
		return;
	}
	uint32_t w[4] = { 0, 0, 0, 0 };
	uint32_t copy_len = len < sizeof(w) ? len : (uint32_t)sizeof(w);
	if (copy_len > 0) {
		memcpy(w, buf, copy_len);
	}
	say("fastrpc: rx #%u len=%u hdr=%#x %#x %#x %#x\n",
	    adsp_fastrpc_rx_count, len, w[0], w[1], w[2], w[3]);
}

static bool
adsp_fastrpc_rx_chunk(uint16_t cmd, uint16_t param, uint32_t q_off, uint32_t q_sz, uint32_t r,
    uint32_t chunk, uint32_t left)
{
	if (param == 0 || param != adsp_fastrpc_their_cid) {
		return false;
	}
	if (cmd == GLINK_TX_DATA) {
		uint64_t total_sz = (uint64_t)chunk + (uint64_t)left;
		adsp_fastrpc_rx.in_progress = true;
		adsp_fastrpc_rx.cid = param;
		adsp_fastrpc_rx.raw_total = total_sz > UINT32_MAX ? UINT32_MAX : (uint32_t)total_sz;
		if (total_sz > ADSP_FASTRPC_REASM_MAX || total_sz == 0) {
			adsp_fastrpc_rx.oversize = true;
			adsp_fastrpc_rx.total_len = 0;
			adsp_fastrpc_rx.assembled_len = 0;
		} else {
			adsp_fastrpc_rx.oversize = false;
			adsp_fastrpc_rx.total_len = (uint32_t)total_sz;
			for (uint32_t i = 0; i < chunk; i++) {
				smem_peek(q_off + (((uint64_t)r + 16ULL + i) % q_sz),
				    &adsp_fastrpc_rx.buf[i], 1);
			}
			adsp_fastrpc_rx.assembled_len = chunk;
		}
	} else {
		if (!adsp_fastrpc_rx.in_progress || adsp_fastrpc_rx.cid != param) {
			return true;
		}
		if (!adsp_fastrpc_rx.oversize) {
			if ((uint64_t)adsp_fastrpc_rx.assembled_len + (uint64_t)chunk > (uint64_t)adsp_fastrpc_rx.total_len ||
			    (uint64_t)adsp_fastrpc_rx.assembled_len + (uint64_t)chunk > ADSP_FASTRPC_REASM_MAX) {
				adsp_fastrpc_rx.oversize = true;
			} else {
				for (uint32_t i = 0; i < chunk; i++) {
					smem_peek(q_off + (((uint64_t)r + 16ULL + i) % q_sz),
					    &adsp_fastrpc_rx.buf[adsp_fastrpc_rx.assembled_len + i], 1);
				}
				adsp_fastrpc_rx.assembled_len += chunk;
			}
		}
	}

	if (left == 0) {
		if (adsp_fastrpc_rx.oversize) {
			adsp_fastrpc_log_msg(NULL, 0, true, adsp_fastrpc_rx.raw_total);
		} else if (adsp_fastrpc_rx.assembled_len == adsp_fastrpc_rx.total_len &&
		    adsp_fastrpc_rx.total_len > 0) {
			adsp_fastrpc_log_msg(adsp_fastrpc_rx.buf, adsp_fastrpc_rx.total_len, false,
			    adsp_fastrpc_rx.total_len);
			struct adsp_fastrpc_rx_slot *slot = &adsp_fastrpc_rx_ring[adsp_fastrpc_rx_tail];
			if (!__atomic_load_n(&slot->used, __ATOMIC_ACQUIRE)) {
				memcpy(slot->buf, adsp_fastrpc_rx.buf, adsp_fastrpc_rx.total_len);
				slot->len = adsp_fastrpc_rx.total_len;
				__atomic_store_n(&slot->used, true, __ATOMIC_RELEASE);
				adsp_fastrpc_rx_tail = (adsp_fastrpc_rx_tail + 1u) % ADSP_FASTRPC_RX_RING_SZ;
			} else {
				say("fastrpc: rx ring full, message of %u B dropped\n", adsp_fastrpc_rx.total_len);
			}
			adsp_fastrpc_kick();
		}
		adsp_fastrpc_rx.in_progress = false;
		adsp_fastrpc_rx.oversize = false;
	}
	return true;
}

static bool
adsp_fastrpc_has_pending(void)
{
	return __atomic_load_n(&adsp_fastrpc_rx_ring[adsp_fastrpc_rx_head].used, __ATOMIC_ACQUIRE);
}

static bool
adsp_fastrpc_rx_has_space(void)
{
	return !__atomic_load_n(&adsp_fastrpc_rx_ring[adsp_fastrpc_rx_tail].used, __ATOMIC_ACQUIRE);
}

/*
 * Matches Linux drivers/misc/fastrpc.c fastrpc_init_attach(): the PD (0 root, 2 sensors) invokes
 * RMID_INIT_ATTACH (0) with SCALARS(0, 1, 0) and 4-byte pidA (RMID 10 is INIT_MEM_MAP, not attach).
 * The root attach keeps the client id in msg.pid as validated on s2d; the sensors attach is sent as
 * the kernel message Linux sends (pid 0).
 */
static bool
adsp_fastrpc_send_attach(struct adsp_fastrpc_sess *s)
{
	int32_t pid_a = s->client_id;
	struct adsp_fastrpc_host_arg arg = { &pid_a, NULL, sizeof(pid_a) };
	uint32_t sc = ADSP_FASTRPC_SCALARS(ADSP_FASTRPC_RMID_INIT_ATTACH, 1, 0);
	uint32_t pkt_sz = 0;

	if (!adsp_fastrpc_build_invoke(s, sc, &arg, NULL, &pkt_sz)) {
		return false;
	}
	if (!adsp_fastrpc_send_invoke(s, ADSP_FASTRPC_INIT_HANDLE, sc, pkt_sz, s->pd != ADSP_FASTRPC_ROOT_PD)) {
		return false;
	}
	s->init_attempts++;
	s->stage = FASTRPC_STAGE_WAIT_INIT_ROOT;
	return true;
}

/*
 * remotectl_open(name, &handle, dlerr, dlerrlen, &dlerr_code): in[0] = {namelen, dlerrlen},
 * in[1] = name, out[0] = {handle, dlerr_code}, out[1] = dlerror text (quic/fastrpc
 * remotectl_stub.c; adsp.b09 remotectl skel 0xf0288484 checks exactly 2 in / 2 out and those
 * lengths, and writes out[0] only when mod_table_open returns 0).  The sensors PD registers the
 * same listener1 URI (adsp.b25 0xb24d35d8).
 */
static bool
adsp_fastrpc_send_remotectl_open(struct adsp_fastrpc_sess *s)
{
	static const char mod_name[] = ADSP_FASTRPC_LISTENER_MOD;
	uint32_t prim_in[2] = { (uint32_t)sizeof(mod_name), ADSP_FASTRPC_DLERR_MAX };
	struct adsp_fastrpc_host_arg args[4] = {
		{ prim_in, NULL, sizeof(prim_in) },
		{ mod_name, NULL, sizeof(mod_name) },
		{ NULL, NULL, 8u },
		{ NULL, NULL, ADSP_FASTRPC_DLERR_MAX },
	};
	uint32_t offs[4] = { 0, 0, 0, 0 };
	uint32_t sc = ADSP_FASTRPC_SCALARS(ADSP_FASTRPC_REMOTECTL_OPEN, 2, 2);
	uint32_t pkt_sz = 0;

	if (!adsp_fastrpc_build_invoke(s, sc, args, offs, &pkt_sz)) {
		return false;
	}
	s->open_out_off = offs[2];
	s->open_err_off = offs[3];
	if (!adsp_fastrpc_send_invoke(s, ADSP_FASTRPC_REMOTECTL_HANDLE, sc, pkt_sz, false)) {
		return false;
	}
	s->stage = FASTRPC_STAGE_WAIT_REMOTECTL_OPEN;
	return true;
}

static bool
adsp_fastrpc_send_listener_register(struct adsp_fastrpc_sess *s)
{
	uint32_t sc = ADSP_FASTRPC_SCALARS(ADSP_FASTRPC_LISTENER_REGISTER, 0, 0);
	uint32_t pkt_sz = 0;

	if (s->mod_handle == 0 || !adsp_fastrpc_build_invoke(s, sc, NULL, NULL, &pkt_sz)) {
		return false;
	}
	if (!adsp_fastrpc_send_invoke(s, s->mod_handle, sc, pkt_sz, false)) {
		return false;
	}
	s->stage = FASTRPC_STAGE_WAIT_LISTENER_REGISTER;
	return true;
}

static bool
adsp_fastrpc_send_listener_init2(struct adsp_fastrpc_sess *s)
{
	uint32_t sc = ADSP_FASTRPC_SCALARS(ADSP_FASTRPC_LISTENER_INIT2, 0, 0);
	uint32_t pkt_sz = 0;

	if (!adsp_fastrpc_build_invoke(s, sc, NULL, NULL, &pkt_sz) ||
	    !adsp_fastrpc_send_invoke(s, ADSP_FASTRPC_LISTENER_HANDLE, sc, pkt_sz, false)) {
		return false;
	}
	s->stage = FASTRPC_STAGE_WAIT_LISTENER_INIT2;
	return true;
}

static bool
adsp_fastrpc_send_listener_next2(struct adsp_fastrpc_sess *s)
{
	uint32_t cap = ADSP_FASTRPC_IO_MAX_BYTES;
	uint32_t prim_in[4] = {
		s->prev_rev_ctx,
		(uint32_t)s->prev_rev_rc,
		s->prev_outbufs_len,
		cap,
	};
	struct adsp_fastrpc_host_arg args[4] = {
		{ prim_in, NULL, sizeof(prim_in) },
		{ s->prev_outbufs, NULL, s->prev_outbufs_len },
		{ NULL, NULL, 16u },
		{ NULL, NULL, cap },
	};
	uint32_t offs[4] = { 0, 0, 0, 0 };
	uint32_t sc = ADSP_FASTRPC_SCALARS(ADSP_FASTRPC_LISTENER_NEXT2, 2, 2);
	uint32_t pkt_sz = 0;

	if (!adsp_fastrpc_build_invoke(s, sc, args, offs, &pkt_sz)) {
		return false;
	}
	s->next2_out0_off = offs[2];
	s->next2_out1_off = offs[3];
	s->next2_out1_cap = cap;
	if (!adsp_fastrpc_send_invoke(s, ADSP_FASTRPC_LISTENER_HANDLE, sc, pkt_sz, false)) {
		return false;
	}
	s->stage = FASTRPC_STAGE_WAIT_LISTENER_NEXT2;
	return true;
}

static void
adsp_fastrpc_flush_pending_tx(struct adsp_fastrpc_sess *s)
{
	bool ok = false;

	switch (s->pending_tx) {
	case FASTRPC_TX_ATTACH_ROOT:
		ok = adsp_fastrpc_send_attach(s);
		break;
	case FASTRPC_TX_REMOTECTL_OPEN:
		ok = adsp_fastrpc_send_remotectl_open(s);
		break;
	case FASTRPC_TX_LISTENER_REGISTER:
		ok = adsp_fastrpc_send_listener_register(s);
		break;
	case FASTRPC_TX_LISTENER_INIT2:
		ok = adsp_fastrpc_send_listener_init2(s);
		break;
	case FASTRPC_TX_LISTENER_NEXT2:
		ok = adsp_fastrpc_send_listener_next2(s);
		break;
	default:
		return;
	}
	if (ok) {
		s->pending_tx = FASTRPC_TX_NONE;
		s->pending_tx_since_us = 0;
	}
}

static void
adsp_fastrpc_queue_tx(struct adsp_fastrpc_sess *s, enum adsp_fastrpc_tx_pending op)
{
	s->pending_tx = op;
	s->pending_tx_since_us = adsp_fastrpc_now_us();
	adsp_fastrpc_flush_pending_tx(s);
}

/* The sensors PD may still be starting: try the attach again a few times before giving up. */
static void
adsp_fastrpc_sns_attach_failed(struct adsp_fastrpc_sess *s, const char *why)
{
	if (s->init_attempts < ADSP_FASTRPC_SNS_ATTACH_TRIES) {
		say("fastrpc: sensors INIT_ATTACH attempt %u/%u: %s, retrying\n", s->init_attempts,
		    ADSP_FASTRPC_SNS_ATTACH_TRIES, why);
		s->stage = FASTRPC_STAGE_IDLE;
		s->next_attempt_us = adsp_fastrpc_now_us() + ADSP_FASTRPC_SNS_RETRY_US;
	} else {
		adsp_fastrpc_stop(s, why);
	}
}

static void
adsp_fastrpc_handle_rsp(const struct fastrpc_wire_rsp *rsp)
{
	struct adsp_fastrpc_sess *s = NULL;

	if (rsp->ctx == 0xabcdabcdULL || rsp->ctx == 0) {
		return;
	}
	if (rsp->ctx == adsp_fastrpc_root.inflight_ctx) {
		s = &adsp_fastrpc_root;
	} else if (rsp->ctx == adsp_fastrpc_sns.inflight_ctx) {
		s = &adsp_fastrpc_sns;
	} else {
		return;
	}
	s->inflight_ctx = 0;
	if (s->stage == FASTRPC_STAGE_WAIT_INIT_ROOT) {
		say("fastrpc: INIT_ATTACH(%s) -> retval=%d (%#x)\n", s->name, rsp->retval, (uint32_t)rsp->retval);
		if (rsp->retval == 0) {
			adsp_fastrpc_queue_tx(s, FASTRPC_TX_REMOTECTL_OPEN);
		} else if (s->pd == ADSP_FASTRPC_SENSORS_PD) {
			adsp_fastrpc_sns_attach_failed(s, "attach refused");
		} else {
			s->stage = FASTRPC_STAGE_FAILED;
		}
	} else if (s->stage == FASTRPC_STAGE_WAIT_REMOTECTL_OPEN) {
		uint8_t *base = (uint8_t *)(uintptr_t)s->buf_va;
		uint32_t out0[2] = { 0, 0 };

		adsp_fastrpc_cache_clean(s->buf_va, ADSP_FASTRPC_INVOKE_BUF_SZ);
		memcpy(out0, base + s->open_out_off, sizeof(out0));
		base[s->open_err_off + ADSP_FASTRPC_DLERR_MAX - 1u] = '\0';
		say("fastrpc: %s remotectl_open(%s) -> retval=%d (%#x) handle=%#x dlerr=%d (%#x) '%.96s'\n",
		    s->name, ADSP_FASTRPC_LISTENER_MOD, rsp->retval, (uint32_t)rsp->retval, out0[0],
		    (int32_t)out0[1], out0[1], (const char *)(base + s->open_err_off));
		if (rsp->retval == 0 && out0[1] == 0 && out0[0] != 0) {
			s->mod_handle = out0[0];
			adsp_fastrpc_queue_tx(s, FASTRPC_TX_LISTENER_REGISTER);
		} else {
			/* Handle 0 is remotectl itself; register (mid 2) there would hit remotectl_grow_heap. */
			adsp_fastrpc_stop(s, "no module handle, listener register not sent");
		}
	} else if (s->stage == FASTRPC_STAGE_WAIT_LISTENER_REGISTER) {
		say("fastrpc: %s adsp_default_listener_register (handle %#x) -> retval=%d (%#x)\n",
		    s->name, s->mod_handle, rsp->retval, (uint32_t)rsp->retval);
		if (rsp->retval == 0) {
			adsp_fastrpc_queue_tx(s, FASTRPC_TX_LISTENER_INIT2);
		} else {
			s->stage = FASTRPC_STAGE_FAILED;
		}
	} else if (s->stage == FASTRPC_STAGE_WAIT_LISTENER_INIT2) {
		say("fastrpc: %s adsp_listener_init2 -> retval=%d (%#x)\n", s->name, rsp->retval,
		    (uint32_t)rsp->retval);
		if (rsp->retval == 0) {
			s->prev_rev_ctx = 0;
			s->prev_rev_rc = 0;
			s->prev_outbufs_len = 0;
			adsp_fastrpc_queue_tx(s, FASTRPC_TX_LISTENER_NEXT2);
		} else {
			s->stage = FASTRPC_STAGE_FAILED;
		}
	} else if (s->stage == FASTRPC_STAGE_WAIT_LISTENER_NEXT2) {
		if (rsp->retval != 0) {
			say("fastrpc: %s adsp_listener_next2 -> retval=%d (%#x)\n", s->name,
			    rsp->retval, (uint32_t)rsp->retval);
			s->stage = FASTRPC_STAGE_FAILED;
			return;
		}
		adsp_fastrpc_cache_clean(s->buf_va, ADSP_FASTRPC_INVOKE_BUF_SZ);
		const uint8_t *base = (const uint8_t *)(uintptr_t)s->buf_va;
		uint32_t out0[4] = { 0, 0, 0, 0 };
		memcpy(out0, base + s->next2_out0_off, 16u);
		uint32_t rev_ctx = out0[0];
		uint32_t rev_handle = out0[1];
		uint32_t rev_sc = out0[2];
		uint32_t rev_req = out0[3];
		uint32_t out_used = 0;
		int32_t rc = ENOMEM;
		if (rev_req <= s->next2_out1_cap) {
			rc = adsp_fastrpc_dispatch_rev(rev_handle, rev_sc,
			    base + s->next2_out1_off, rev_req,
			    s->prev_outbufs, sizeof(s->prev_outbufs), &out_used);
		} else {
			say("fastrpc: %s listener_next2 req=%u exceeds cap=%u\n", s->name,
			    rev_req, s->next2_out1_cap);
		}
		s->prev_rev_ctx = rev_ctx;
		s->prev_rev_rc = rc;
		s->prev_outbufs_len = rc == 0 ? out_used : 0u;
		adsp_fastrpc_queue_tx(s, FASTRPC_TX_LISTENER_NEXT2);
	}
}

/* Replies are read from their leading 16 bytes only (struct fastrpc_wire_rsp). */
static bool
adsp_fastrpc_pop_rx(struct fastrpc_wire_rsp *rsp, uint32_t *len_out)
{
	bool got = false;
#ifndef ADSP_FASTRPC_HOST_TEST
	lck_mtx_lock(&glink_rx_lock);
#endif
	struct adsp_fastrpc_rx_slot *slot = &adsp_fastrpc_rx_ring[adsp_fastrpc_rx_head];
	if (__atomic_load_n(&slot->used, __ATOMIC_ACQUIRE)) {
		memset(rsp, 0, sizeof(*rsp));
		memcpy(rsp, slot->buf, slot->len < sizeof(*rsp) ? slot->len : sizeof(*rsp));
		*len_out = slot->len;
		__atomic_store_n(&slot->used, false, __ATOMIC_RELEASE);
		adsp_fastrpc_rx_head = (adsp_fastrpc_rx_head + 1u) % ADSP_FASTRPC_RX_RING_SZ;
		got = true;
	}
#ifndef ADSP_FASTRPC_HOST_TEST
	lck_mtx_unlock(&glink_rx_lock);
#endif
	return got;
}

/*
 * Deferred TX (no free remote intent) and response timeouts of one session.  Returns true while
 * a deferred TX is still waiting, so that nothing else is started for the session.
 */
static bool
adsp_fastrpc_sess_tick(struct adsp_fastrpc_sess *s, uint64_t now)
{
	if (s->pending_tx != FASTRPC_TX_NONE && s->inflight_ctx == 0) {
		adsp_fastrpc_flush_pending_tx(s);
		if (s->pending_tx != FASTRPC_TX_NONE &&
		    now - s->pending_tx_since_us >= ADSP_FASTRPC_CTX_TIMEOUT_US) {
			say("fastrpc: %s pending tx %u intent timeout\n", s->name, (unsigned)s->pending_tx);
			s->pending_tx = FASTRPC_TX_NONE;
			s->pending_tx_since_us = 0;
			s->stage = FASTRPC_STAGE_FAILED;
		}
		return s->pending_tx != FASTRPC_TX_NONE;
	}
	if (s->inflight_ctx != 0 && s->stage != FASTRPC_STAGE_WAIT_LISTENER_NEXT2 &&
	    now - s->inflight_sent_us >= ADSP_FASTRPC_CTX_TIMEOUT_US) {
		/* adsp_listener_next2 legitimately blocks in the DSP until a reverse request arrives. */
		s->inflight_ctx = 0;
		if (s->stage == FASTRPC_STAGE_WAIT_INIT_ROOT && s->pd == ADSP_FASTRPC_SENSORS_PD) {
			adsp_fastrpc_sns_attach_failed(s, "no response from DSP");
		} else if (s->stage == FASTRPC_STAGE_WAIT_INIT_ROOT &&
		    s->init_attempts < ADSP_FASTRPC_INIT_RETRIES) {
			say("fastrpc: init timeout, retrying (%u/%u)\n",
			    s->init_attempts, ADSP_FASTRPC_INIT_RETRIES);
			adsp_fastrpc_queue_tx(s, FASTRPC_TX_ATTACH_ROOT);
		} else {
			adsp_fastrpc_stop(s, "no response from DSP");
		}
	}
	return false;
}

/* Root session start: a remote intent to send with, the compute bank and the heap. */
static void
adsp_fastrpc_root_start(uint64_t now)
{
	bool has_intent = false;

	lck_mtx_lock(&glink_intent_lock);
	has_intent = (adsp_fastrpc_intents.head != NULL);
	lck_mtx_unlock(&glink_intent_lock);
	if (!has_intent) {
		/* ADSP fastrpcglink-apps-dsp queues TX intents only after GLINK_RX_INTENT_REQ. */
		if (adsp_fastrpc_intent_reqs == 0 ||
		    now - adsp_fastrpc_intent_req_us >= ADSP_FASTRPC_INTENT_REQ_INTERVAL_US) {
			if (adsp_fastrpc_intent_reqs < ADSP_FASTRPC_INTENT_REQ_RETRIES) {
				if (adsp_fastrpc_intent_reqs == 0) {
					say("fastrpc: requesting remote intent (%uB)\n",
					    ADSP_FASTRPC_REMOTE_INTENT_MIN);
				}
				adsp_fastrpc_intent_reqs++;
				adsp_fastrpc_intent_req_us = now;
				glink_send_cmd2(GLINK_RX_INTENT_REQ, adsp_fastrpc_our_cid,
				    ADSP_FASTRPC_REMOTE_INTENT_MIN);
			} else {
				say("fastrpc: no remote intent after %u requests\n",
				    adsp_fastrpc_intent_reqs);
				adsp_fastrpc_root.stage = FASTRPC_STAGE_FAILED;
			}
		}
		return;
	}
	if (!adsp_fastrpc_smmu_configure() || !adsp_fastrpc_ensure_mem()) {
		adsp_fastrpc_root.stage = FASTRPC_STAGE_FAILED;
		return;
	}
	adsp_fastrpc_queue_tx(&adsp_fastrpc_root, FASTRPC_TX_ATTACH_ROOT);
}

/* Sensors session start: the sensors PD is up and the data volume with its files is mounted. */
static void
adsp_fastrpc_sns_start(uint64_t now)
{
	struct adsp_fastrpc_sess *s = &adsp_fastrpc_sns;

	adsp_fastrpc_watch_sns_pd(now);
	if (!adsp_fastrpc_smmu_ready || !adsp_fastrpc_heap_ready || !adsp_fastrpc_sns_pd_up ||
	    now < s->next_attempt_us) {
		return;
	}
	if (!adsp_apps_std_store_ready()) {
		if (!adsp_fastrpc_sns_wait_logged) {
			adsp_fastrpc_sns_wait_logged = true;
			say("fastrpc: sensors session waits for /private/var/annibale on the data volume\n");
		}
		s->next_attempt_us = now + ADSP_FASTRPC_SNS_POLL_US;
		return;
	}
	if (!adsp_fastrpc_ensure_sns_buf()) {
		adsp_fastrpc_stop(s, "no invoke buffer");
		return;
	}
	adsp_fastrpc_queue_tx(s, FASTRPC_TX_ATTACH_ROOT);
}

/* Is either session within a step that has a time limit or is tried again? At rest both wait for the DSP's next call. */
static bool
adsp_fastrpc_timed(void)
{
	const struct adsp_fastrpc_sess *sessions[] = { &adsp_fastrpc_root, &adsp_fastrpc_sns };

	for (unsigned i = 0; i < 2; i++) {
		if (sessions[i]->pending_tx != FASTRPC_TX_NONE ||
		    (sessions[i]->stage != FASTRPC_STAGE_WAIT_LISTENER_NEXT2 && sessions[i]->stage != FASTRPC_STAGE_FAILED)) {
			return true;
		}
	}
	return false;
}

/* The service thread's work: replies in arrival order, then timeouts and session starts. Returns whether a retry/timeout timer is needed. */
static bool
adsp_fastrpc_service_step(void)
{
	struct fastrpc_wire_rsp rsp;
	uint32_t rsp_len = 0;
	uint64_t now;
	bool timed;

	adsp_fastrpc_svc_lock();
	while (adsp_fastrpc_pop_rx(&rsp, &rsp_len)) {
		if (rsp_len >= 12u) {
			adsp_fastrpc_handle_rsp(&rsp);
		}
	}

	if (!adsp_fastrpc_ready) {
		timed = adsp_fastrpc_timed();
		adsp_fastrpc_svc_unlock();
		return timed;
	}
	now = adsp_fastrpc_now_us();
	if (!adsp_fastrpc_sess_tick(&adsp_fastrpc_root, now) && adsp_fastrpc_root.stage == FASTRPC_STAGE_IDLE) {
		adsp_fastrpc_root_start(now);
	}
	if (!adsp_fastrpc_sess_tick(&adsp_fastrpc_sns, now) && adsp_fastrpc_sns.stage == FASTRPC_STAGE_IDLE &&
	    adsp_fastrpc_sns.pending_tx == FASTRPC_TX_NONE) {
		adsp_fastrpc_sns_start(now);
	}
	timed = adsp_fastrpc_timed();
	adsp_fastrpc_svc_unlock();
	return timed;
}

#ifdef ADSP_FASTRPC_HOST_TEST
static void
adsp_fastrpc_service(void)
{
	(void)adsp_fastrpc_service_step();
}
#else
__dead2 static void
adsp_fastrpc_thread_main(void *param __unused, wait_result_t wr __unused)
{
	for (;;) {
		uint32_t gen = __atomic_load_n(&adsp_fastrpc_kick_gen, __ATOMIC_ACQUIRE);
		bool timed = adsp_fastrpc_service_step();

		/* At rest both sessions block on DSP reverse calls; sleep event-driven with zero periodic wakeups. */
		if (timed) {
			assert_wait_timeout((event_t)&adsp_fastrpc_wake, THREAD_UNINT, 10, NSEC_PER_MSEC);
		} else {
			assert_wait((event_t)&adsp_fastrpc_wake, THREAD_UNINT);
		}
		if (__atomic_load_n(&adsp_fastrpc_kick_gen, __ATOMIC_ACQUIRE) != gen || adsp_fastrpc_has_pending()) {
			clear_wait(current_thread(), THREAD_AWAKENED);
		} else {
			thread_block(THREAD_CONTINUE_NULL);
		}
	}
}

/* Called by the ADSP boot thread each loop; starts the service thread once. */
static void
adsp_fastrpc_thread_start(void)
{
	thread_t th;

	if (adsp_fastrpc_thread_tried) {
		return;
	}
	adsp_fastrpc_thread_tried = true;
	if (kernel_thread_start(adsp_fastrpc_thread_main, NULL, &th) != KERN_SUCCESS) {
		say("fastrpc: service thread could not be started\n");
		return;
	}
	thread_set_thread_name(th, "annibale-fastrpc");
	thread_deallocate(th);
}
#endif

static uint16_t
adsp_glink_our_cid_for(uint16_t their_cid)
{
	if (their_cid == 0) return 0;
	if (their_cid == adsp_ipcrtr_their_cid) return adsp_ipcrtr_our_cid;
	if (their_cid == adsp_fastrpc_their_cid) return adsp_fastrpc_our_cid;
	if (their_cid == glink_pmic_their_cid) return glink_pmic_our_cid;
	if (their_cid == glink_gpr_their_cid) return glink_gpr_our_cid;
	return 0;
}
