/*
 * Included by annibale_battery.c.
 * SM8750 PMIC_RTR_ADSP_APPS (pmic_glink owner 0x800a) Xiaomi MCA transport:
 * - Strict 280-byte response validation (matching mca_adsp_glink.ko:0xd08)
 * - Sequence + connection-generation matching against the single in-flight transaction
 * - Fault notification latching immune to trailing 16 B short notifications
 * - Ordered Buck write transactions that commit applied limits only after confirmed ACK
 * - Unplug / reconnect session invalidation without resetting monotonic seq or thermal latches
 * - Read-only kern.annibale.charger_state diagnostic snapshot
 */
#ifndef _ANNIBALE_CHARGER_MCA_INC_
#define _ANNIBALE_CHARGER_MCA_INC_

#include "annibale_usbc_diag.h"

#define BATTMGR_OWNER           32778u          /* 0x800a */
#define BATTMGR_TYPE_REQ        1u
#define BATTMGR_TYPE_NOTIFY     2u
#define BATTMGR_OP_BAT_INFO     0x0001u         /* MCA read (276 B req / 280 B resp) */
#define BATTMGR_OP_CHG_CTRL     0x0002u         /* MCA write (276 B req / 280 B resp) */

#define MCA_PROP_CHG_STATUS     0x2001u         /* R4: enum chgr_state */
#define MCA_PROP_CHG_TYPE       0x2002u         /* R4: diagnostic DSP raw value */
#define MCA_PROP_CHG_ENABLE     0x2003u         /* W1: 1=enable, 0=disable */
#define MCA_PROP_ICHG           0x2005u         /* W4: fast charge current limit in mA */
#define MCA_PROP_ITERM          0x2006u         /* W4: termination current in mA */
#define MCA_PROP_VTERM          0x2007u         /* W4: float voltage in mV */
#define MCA_PROP_INPUT_CURR     0x2008u         /* W4: USB input current limit (ICL) in mA */
#define MCA_PROP_OTG_BOOST_EN   0x200du         /* R4: OTG 5 V boost enable status (subpmic_proxy:0x18d8) */
#define MCA_PROP_OTG_GATE_EN    0x200eu         /* R4: OTG VBUS gate enable status (subpmic_proxy:0x1888) */
#define MCA_PROP_QC_VOLT        0x2011u         /* W4: QC target voltage (Stage 3) */
#define MCA_PROP_AICL_CONT_THD  0x2015u         /* R4: USB AICL continuous threshold in mV */
#define MCA_PROP_INPUT_SUSPEND  0x2019u         /* W1: 0=unsuspend, 1=suspend */
#define MCA_PROP_CP_STATE       0x201cu         /* W1: charge-pump presence only */
#define MCA_PROP_PACK_VBAT      0x2026u         /* R4: mV */
#define MCA_PROP_PACK_IBAT      0x2027u         /* R4: mA */
#define MCA_PROP_AICL_STATUS    0x2029u         /* R4 */
#define MCA_PROP_PACK_TBAT      0x202au         /* R4 */
#define MCA_PROP_USB_ONLINE     0x20001u        /* R4: diagnostic */
#define MCA_PROP_VBUS_UV        0x20002u        /* R4: uV */
#define MCA_PROP_IBUS_UA        0x20004u        /* R4: uA */
#define MCA_PROP_USB_REAL_TYPE  0x2000cu        /* R4: enum xm_charger_type */
#define MCA_PROP_PDOS           0x21011u        /* R84: 7 x 12 B (min mV, max mV, max mA) */
#define MCA_PROP_SELECT_PPS_PDO 0x21017u        /* W4: PPS request encoding (Stage 3) */
#define MCA_PROP_FIXED_PD_VOLT  0x21018u        /* W4: Fixed PD target mV (Stage 3) */

/* Notification IDs from mca_qcom_subpmic_proxy.c:93. */
#define MCA_NOTIFY_USB_TYPE             0u
#define MCA_NOTIFY_CHARGE_TYPE          2u
#define MCA_NOTIFY_ENABLE_BOOST         3u
#define MCA_NOTIFY_LPD_STATUS           4u
#define MCA_NOTIFY_PLATE_SHOCK          5u
#define MCA_NOTIFY_CC_SHORT_VBUS        6u
#define MCA_NOTIFY_PPS_PTF              7u
#define MCA_NOTIFY_SINK_PWR_SUSPEND     8u
#define MCA_NOTIFY_CP_REVERT            9u
#define MCA_NOTIFY_OTG_CP_CONFIG        10u
#define MCA_NOTIFY_SBU_LPD              11u

/*
 * Wave 2 K90 empirical telemetry (12377-w2a): 250 ms hit 4 late-reply timeouts
 * paired 1:1 with bad_seq (e.g. 0x20004 IBUS); 500 ms stays bounded < 1 s while
 * eliminating spurious late-reply drops.
 */
#define MCA_TXN_TIMEOUT_NS      (500ULL * NSEC_PER_MSEC)
#define MCA_RECENT_NS           (12ULL * NSEC_PER_SEC)

struct pmic_mca_request {
	uint32_t owner;
	uint32_t type;
	uint32_t opcode;
	uint32_t property;
	uint32_t seq;
	uint8_t  data[256];
};

struct pmic_mca_response {
	uint32_t owner;
	uint32_t type;
	uint32_t opcode;
	uint32_t property;
	uint32_t result;
	uint32_t seq;
	uint8_t  value[256];
};

enum {
	MCA_VBUS, MCA_CHG_STATUS, MCA_USB_REAL_TYPE, MCA_PDOS, MCA_IBUS, MCA_CHG_TYPE, MCA_CHG_ENABLE,
	MCA_INPUT_SUSPEND, MCA_INPUT_CURR, MCA_ICHG, MCA_ITERM, MCA_VTERM, MCA_AICL_CONT_THD, MCA_AICL_STATUS,
	MCA_PACK_VBAT, MCA_PACK_IBAT, MCA_PACK_TBAT, MCA_USB_ONLINE, MCA_OTG_BOOST_EN, MCA_OTG_GATE_EN, MCA_KEPT
};
#define MCA_POLLED              4
static const uint32_t mca_kept[MCA_KEPT] = {
	MCA_PROP_VBUS_UV, MCA_PROP_CHG_STATUS, MCA_PROP_USB_REAL_TYPE, MCA_PROP_PDOS, MCA_PROP_IBUS_UA,
	MCA_PROP_CHG_TYPE, MCA_PROP_CHG_ENABLE, MCA_PROP_INPUT_SUSPEND, MCA_PROP_INPUT_CURR, MCA_PROP_ICHG,
	MCA_PROP_ITERM, MCA_PROP_VTERM, MCA_PROP_AICL_CONT_THD, MCA_PROP_AICL_STATUS, MCA_PROP_PACK_VBAT,
	MCA_PROP_PACK_IBAT, MCA_PROP_PACK_TBAT, MCA_PROP_USB_ONLINE, MCA_PROP_OTG_BOOST_EN, MCA_PROP_OTG_GATE_EN
};

enum mca_txn_status {
	MCA_TXN_OK = 0,
	MCA_TXN_NO_TX,
	MCA_TXN_TX_REFUSED,
	MCA_TXN_TIMEOUT,
	MCA_TXN_DSP_ERR,
	MCA_TXN_STALE_SESSION,
};

struct mca_answer {
	int32_t  value;         /* last read that succeeded */
	uint32_t result;        /* last read result, 0 for success */
	uint64_t at;            /* mach_absolute_time() of last successful read, 0 before first */
	uint32_t sent;          /* value of last write */
	uint32_t written;       /* result of last confirmed write */
	uint64_t written_at;
	uint32_t gen;           /* glink_gen when this entry was populated */
	bool     valid;         /* true only when read succeeded in current session */
};

struct mca_pending {
	bool     active;
	bool     done;
	uint32_t gen;
	uint32_t opcode;
	uint32_t property;
	uint32_t seq;
	uint32_t result;
	uint64_t answered_at;
};

struct mca_stats {
	uint32_t ok;
	uint32_t tx_refused;
	uint32_t timeouts;
	uint32_t dsp_err;
	uint32_t short_resp;
	uint32_t bad_seq;
	uint32_t dup_resp;
	uint32_t unmatched;
	uint32_t short_notices;
};

static struct {
	bool     applied_set;   /* applied was confirmed by the DSP in applied_gen */
	struct charge_limits applied;
	struct charge_limits target;
	bool     target_valid;
	uint32_t applied_gen;
	uint32_t glink_gen;     /* bumped on channel connect/reconnect/disconnect */
	uint32_t supply_gen;    /* bumped on supply detach */
	uint32_t seq;           /* monotonic across reconnects */
	bool     stop_unconfirmed;
	uint32_t fault_mask;    /* CHG_FAULT_* latches */
	uint32_t fault_hw_active; /* explicit full-payload DSP active fault bits */
	uint32_t notice_mask;   /* notification IDs observed */
	int32_t  plate_shock_val;
	struct mca_pending pending;
	uint32_t last_completed_seq;
	uint32_t last_completed_prop;
	uint32_t last_fail_prop;
	uint32_t last_fail_seq;
	uint32_t last_fail_reason;
	struct mca_stats stats;
	struct mca_answer mca[MCA_KEPT];
	struct mca_pdo_table pdos;
	int      (*tx_fn)(const void *data, uint32_t len);
	bool     notified;      /* a notification came since the battery thread last looked */
	bool     policy_changed; /* W62 setting changed; consume even if wake raced the sample */
	bool     bypass_confirmed; /* last observed, acknowledged stop (not a request) */
	bool     chls_changed;  /* AppleSMC 'CHLS' updated; wake battery_wait immediately */
	uint32_t notices;
	uint32_t notice_op, notice_id;
	int32_t  notice_value;
	/* Read-only diagnostic snapshot for kern.annibale.charger_state (§9.2). */
	enum charger_fsm_state diag_fsm;
	struct charger_contract diag_contract;
	struct cp_hw_status diag_cp;
	bool     diag_temp_valid;
	/* Stage 4 native iOS 'CHLS' charge-limit snapshot. */
	uint8_t  diag_chls_written;
	uint8_t  diag_chls_soc;
	uint8_t  diag_chls_flags;
	bool     diag_chls_hold;
	uint32_t diag_chls_gen;
	/* Stage 2 one-shot read-only BQ27Z561 MAC & CP probe snapshot. */
	bool     diag_stage2_probed;
	uint8_t  diag_cell_vendor;
	char     diag_cell_name[12];
	char     diag_dev_name[9];
	uint8_t  diag_cp_probe_status;
	bool     diag_cp_nlpm_high;
	bool     diag_cp_int_high;
	uint8_t  diag_cp_errorhl;
	uint8_t  diag_cp_int_reg;
	/* Stage 2 observe-only SPMI ADC5 charging NTC & shadow antiburn snapshot. */
	bool     diag_adc5_active;
	int8_t   diag_adc5_err;
	uint8_t  diag_adc5_valid_mask;
	int32_t  diag_adc5_mc[5];
	uint16_t diag_adc5_raw[2];
	bool     diag_ab_active;
	bool     diag_ab_hv_allowed;
	bool     diag_ab_hot_valid;
	bool     diag_ab_rate_valid;
	uint8_t  diag_ab_reason;
	uint8_t  diag_ab_hot_ch;
	int32_t  diag_ab_hot_c;
	int32_t  diag_ab_rate_cs;
	/* GH #31: OTG 5 V VBUS boost guard and passive UCSI/Altmode PMIC GLINK observer. */
	struct annibale_otg_source_state otg_state;
	struct annibale_usbc_glink_obs usbc_obs;
	bool     otg_write_skip_logged;
	/* Stage 3A opt-in fixed 9 V PD (14.4 W Buck) state and counters. */
	struct charger_hv_state hv;
	uint32_t hv_req_ok, hv_req_err, hv_rev_ok, hv_rev_err;
} pmic_glink_state;

static LCK_GRP_DECLARE(pmic_glink_lck_grp, "pmic-glink");
static LCK_MTX_DECLARE(pmic_glink_lock, &pmic_glink_lck_grp);

static void
mca_record_fail_locked(uint32_t prop, uint32_t seq, enum mca_txn_status reason)
{
	pmic_glink_state.last_fail_prop = prop;
	pmic_glink_state.last_fail_seq = seq;
	pmic_glink_state.last_fail_reason = (uint32_t)reason;
}

void
annibale_pmic_glink_set_tx(int (*tx_fn)(const void *data, uint32_t len))
{
	lck_mtx_lock(&pmic_glink_lock);
	pmic_glink_state.glink_gen++;
	pmic_glink_state.bypass_confirmed = false;
	pmic_glink_state.tx_fn = tx_fn;
	pmic_glink_state.applied_set = false;
	pmic_glink_state.pending.active = false;
	pmic_glink_state.pending.done = false;
	bzero(pmic_glink_state.mca, sizeof(pmic_glink_state.mca));
	bzero(&pmic_glink_state.pdos, sizeof(pmic_glink_state.pdos));
	bzero(&pmic_glink_state.diag_contract, sizeof(pmic_glink_state.diag_contract));
	bzero(&pmic_glink_state.otg_state, sizeof(pmic_glink_state.otg_state));
	bzero(&pmic_glink_state.hv, sizeof(pmic_glink_state.hv));
	pmic_glink_state.otg_write_skip_logged = false;
	thread_wakeup((event_t)&pmic_glink_state.pending);
	lck_mtx_unlock(&pmic_glink_lock);
}

/*
 * Invalidate supply-scoped state on cable detach: old charger type, PDOs,
 * contract and applied limits cannot leak into the next plug-in, while
 * monotonic seq and independent thermal/hardware fault latches stay intact.
 */
static void
mca_clear_recovered_faults_locked(bool vbus_safe)
{
	if (vbus_safe) {
		uint32_t dsp_iso = CHG_FAULT_LPD | CHG_FAULT_CC_SHORT_VBUS | CHG_FAULT_SBU_LPD;
		uint32_t cleared = dsp_iso & ~pmic_glink_state.fault_hw_active;

		pmic_glink_state.fault_mask &= ~cleared;
	}
}

static void
mca_invalidate_supply(bool vbus_safe)
{
	lck_mtx_lock(&pmic_glink_lock);
	pmic_glink_state.supply_gen++;
	pmic_glink_state.bypass_confirmed = false;
	pmic_glink_state.applied_set = false;
	pmic_glink_state.mca[MCA_USB_REAL_TYPE].valid = false;
	pmic_glink_state.mca[MCA_USB_REAL_TYPE].at = 0;
	pmic_glink_state.mca[MCA_PDOS].valid = false;
	pmic_glink_state.mca[MCA_PDOS].at = 0;
	pmic_glink_state.mca[MCA_IBUS].valid = false;
	pmic_glink_state.mca[MCA_IBUS].at = 0;
	bzero(&pmic_glink_state.pdos, sizeof(pmic_glink_state.pdos));
	bzero(&pmic_glink_state.diag_contract, sizeof(pmic_glink_state.diag_contract));
	bzero(&pmic_glink_state.hv, sizeof(pmic_glink_state.hv));
	mca_clear_recovered_faults_locked(vbus_safe);
	lck_mtx_unlock(&pmic_glink_lock);
}

static void
mca_note_detached_vbus_safe(void)
{
	lck_mtx_lock(&pmic_glink_lock);
	mca_clear_recovered_faults_locked(true);
	lck_mtx_unlock(&pmic_glink_lock);
}

static uint32_t
mca_fault_mask_snapshot(void)
{
	uint32_t mask;

	lck_mtx_lock(&pmic_glink_lock);
	mask = pmic_glink_state.fault_mask;
	if (pmic_glink_state.stop_unconfirmed) {
		mask |= CHG_FAULT_STOP_UNCONF;
	}
	lck_mtx_unlock(&pmic_glink_lock);
	return mask;
}

static void
mca_apply_notify_fault_locked(uint32_t notify_id, bool has_value, int32_t val, uint64_t now)
{
	if (notify_id < 32u) {
		pmic_glink_state.notice_mask |= (1u << notify_id);
	}
	annibale_otg_on_notify(&pmic_glink_state.otg_state, notify_id, has_value, val, now);
	/* Short 16 B notifications carry no value and must never clear fault latches. */
	if (!has_value) {
		pmic_glink_state.stats.short_notices++;
		return;
	}
	uint32_t bit = 0;
	switch (notify_id) {
	case MCA_NOTIFY_LPD_STATUS:       bit = CHG_FAULT_LPD; break;
	case MCA_NOTIFY_CC_SHORT_VBUS:    bit = CHG_FAULT_CC_SHORT_VBUS; break;
	case MCA_NOTIFY_PPS_PTF:          bit = CHG_FAULT_PPS_PTF; break;
	case MCA_NOTIFY_SINK_PWR_SUSPEND: bit = CHG_FAULT_SINK_SUSPEND; break;
	case MCA_NOTIFY_CP_REVERT:        bit = CHG_FAULT_CP_REVERT; break;
	case MCA_NOTIFY_SBU_LPD:          bit = CHG_FAULT_SBU_LPD; break;
	case MCA_NOTIFY_PLATE_SHOCK:
		pmic_glink_state.plate_shock_val = val;
		return;
	default:
		return;
	}
	if (val != 0) {
		pmic_glink_state.fault_hw_active |= bit;
		pmic_glink_state.fault_mask |= bit;
	} else {
		pmic_glink_state.fault_hw_active &= ~bit;
		/* Explicit 0 clears non-isolated hints; hardware-isolated faults stay latched
		 * until safe detach + VBUS drop in mca_invalidate_supply(). */
		if ((bit & CHG_FAULT_ISOLATE_MASK) == 0) {
			pmic_glink_state.fault_mask &= ~bit;
		}
	}
}

/*
 * From the ADSP's receive path (annibale_adsp.c glink_poll_rx()), under its
 * receive lock: matches in-flight MCA transactions strictly by owner, type,
 * exact 280-byte length, opcode, property, generation and seq; preserves fault
 * notifications across trailing short notifications.
 */
void
annibale_pmic_glink_rx(const void *data, uint32_t len)
{
	uint32_t hdr[6] = { 0 };

	if (data == NULL || len < 12u) {
		return;
	}
	memcpy(hdr, data, len < sizeof(hdr) ? len : sizeof(hdr));
	if (hdr[0] != BATTMGR_OWNER) {
		lck_mtx_lock(&pmic_glink_lock);
		annibale_usbc_glink_observe(&pmic_glink_state.usbc_obs, data, len);
		lck_mtx_unlock(&pmic_glink_lock);
		return;
	}
	if (len < 16u) {
		return;
	}

	lck_mtx_lock(&pmic_glink_lock);
	uint64_t now = mach_absolute_time();

	if (hdr[1] == BATTMGR_TYPE_NOTIFY) {
		bool has_value = len >= 20u;
		int32_t val = has_value ? (int32_t)hdr[4] : 0;

		pmic_glink_state.notices++;
		pmic_glink_state.notice_op = hdr[2];
		pmic_glink_state.notice_id = hdr[3];
		pmic_glink_state.notice_value = val;
		mca_apply_notify_fault_locked(hdr[3], has_value, val, now);
		pmic_glink_state.notified = true;
		thread_wakeup((event_t)&pmic_glink_state.notified);
		lck_mtx_unlock(&pmic_glink_lock);
		return;
	}
	if (hdr[1] != BATTMGR_TYPE_REQ) {
		lck_mtx_unlock(&pmic_glink_lock);
		return;
	}
	if (len != sizeof(struct pmic_mca_response)) {
		pmic_glink_state.stats.short_resp++;
		lck_mtx_unlock(&pmic_glink_lock);
		return;
	}
	const struct pmic_mca_response *resp = (const struct pmic_mca_response *)data;
	uint32_t op = resp->opcode;
	uint32_t prop = resp->property;
	uint32_t result = resp->result;
	uint32_t seq = resp->seq;

	if (op != BATTMGR_OP_BAT_INFO && op != BATTMGR_OP_CHG_CTRL) {
		pmic_glink_state.stats.unmatched++;
		lck_mtx_unlock(&pmic_glink_lock);
		return;
	}
	struct mca_pending *p = &pmic_glink_state.pending;
	if (!p->active || p->done || p->gen != pmic_glink_state.glink_gen ||
	    p->opcode != op || p->property != prop || p->seq != seq) {
		if (seq == pmic_glink_state.last_completed_seq && prop == pmic_glink_state.last_completed_prop &&
		    seq != 0) {
			pmic_glink_state.stats.dup_resp++;
		} else if (p->active && seq != p->seq) {
			pmic_glink_state.stats.bad_seq++;
		} else {
			pmic_glink_state.stats.unmatched++;
		}
		lck_mtx_unlock(&pmic_glink_lock);
		return;
	}

	p->result = result;
	p->done = true;
	p->answered_at = now;
	pmic_glink_state.last_completed_seq = seq;
	pmic_glink_state.last_completed_prop = prop;
	if (result == 0) {
		pmic_glink_state.stats.ok++;
	} else {
		pmic_glink_state.stats.dsp_err++;
		mca_record_fail_locked(prop, seq, MCA_TXN_DSP_ERR);
	}

	for (unsigned i = 0; i < MCA_KEPT; i++) {
		if (mca_kept[i] != prop) {
			continue;
		}
		struct mca_answer *answer = &pmic_glink_state.mca[i];
		if (op == BATTMGR_OP_CHG_CTRL) {
			answer->written = result;
			answer->written_at = now;
		} else {
			answer->result = result;
			if (result == 0) {
				answer->at = now;
				answer->gen = pmic_glink_state.glink_gen;
				answer->valid = true;
				if (prop == MCA_PROP_PDOS) {
					mca_parse_pdos(resp->value, sizeof(resp->value), &pmic_glink_state.pdos);
					answer->value = pmic_glink_state.pdos.slots[0].valid ?
					    (int32_t)pmic_glink_state.pdos.slots[0].max_ma : 0;
				} else {
					answer->value = (int32_t)charger_read_le32(resp->value);
				}
			} else {
				/* Non-zero result invalidates reads without refreshing the old timestamp. */
				answer->valid = false;
			}
		}
		break;
	}
	thread_wakeup((event_t)&pmic_glink_state.pending);
	lck_mtx_unlock(&pmic_glink_lock);
}

/* WHICH's value when the DSP answered it with success at mach_absolute_time() SINCE or later. */
static bool
mca_since(unsigned which, uint64_t since, int32_t *value)
{
	bool answered;

	lck_mtx_lock(&pmic_glink_lock);
	const struct mca_answer *answer = &pmic_glink_state.mca[which];
	answered = answer->valid && answer->gen == pmic_glink_state.glink_gen &&
	    answer->at != 0 && answer->result == 0 && answer->at >= since;
	*value = answer->value;
	lck_mtx_unlock(&pmic_glink_lock);
	return answered;
}

/* WHICH's value when the DSP answered it with success within MCA_RECENT_NS. */
static bool
mca_recent(unsigned which, int32_t *value)
{
	uint64_t window = 0, now = mach_absolute_time();

	nanoseconds_to_absolutetime(MCA_RECENT_NS, &window);
	return mca_since(which, now > window ? now - window : 0, value);
}

static void
mca_copy_pdos(struct mca_pdo_table *out)
{
	lck_mtx_lock(&pmic_glink_lock);
	if (pmic_glink_state.mca[MCA_PDOS].valid &&
	    pmic_glink_state.mca[MCA_PDOS].gen == pmic_glink_state.glink_gen) {
		*out = pmic_glink_state.pdos;
	} else {
		bzero(out, sizeof(*out));
	}
	lck_mtx_unlock(&pmic_glink_lock);
}

static bool
mca_otg_sourcing_locked(uint64_t now)
{
	uint64_t window = 0;

	nanoseconds_to_absolutetime(MCA_RECENT_NS, &window);
	uint64_t min_at = now > window ? now - window : 0ULL;
	uint32_t gen = pmic_glink_state.glink_gen;
	const struct mca_answer *b = &pmic_glink_state.mca[MCA_OTG_BOOST_EN];
	const struct mca_answer *g = &pmic_glink_state.mca[MCA_OTG_GATE_EN];
	bool b_ok = b->valid && b->gen == gen && b->at != 0 && b->result == 0 && b->at >= min_at;
	bool g_ok = g->valid && g->gen == gen && g->at != 0 && g->result == 0 && g->at >= min_at;
	return annibale_otg_is_sourcing(&pmic_glink_state.otg_state,
	    b_ok, b->at, b->value, g_ok, g->at, g->value);
}

static bool
mca_otg_sourcing(void)
{
	uint64_t now = mach_absolute_time();

	lck_mtx_lock(&pmic_glink_lock);
	bool sourcing = mca_otg_sourcing_locked(now);
	lck_mtx_unlock(&pmic_glink_lock);
	return sourcing;
}

static bool
mca_otg_want_poll_locked(uint64_t now, uint32_t gen)
{
	uint64_t window = 0;

	nanoseconds_to_absolutetime(MCA_RECENT_NS, &window);
	uint64_t min_at = now > window ? now - window : 0ULL;
	const struct mca_answer *vb = &pmic_glink_state.mca[MCA_VBUS];
	const struct mca_answer *rt = &pmic_glink_state.mca[MCA_USB_REAL_TYPE];
	const struct mca_answer *cg = &pmic_glink_state.mca[MCA_CHG_STATUS];
	bool vb_pres = vb->valid && vb->gen == gen && vb->at != 0 && vb->result == 0 &&
	    vb->at >= min_at && vb->value > 4000000;
	bool rt_ok = rt->valid && rt->gen == gen && rt->at != 0 && rt->result == 0 && rt->at >= min_at;
	bool cg_ok = cg->valid && cg->gen == gen && cg->at != 0 && cg->result == 0 && cg->at >= min_at;
	return annibale_otg_should_poll(&pmic_glink_state.otg_state, vb_pres, rt_ok,
	    rt_ok ? rt->value : 0, cg_ok, cg_ok ? cg->value : -1);
}

/*
 * Send one MCA request and wait for its seq- and generation-matched response.
 * Registers pending BEFORE unlocking for tx_fn(), because adsp_pmic_glink_tx()
 * polls glink_poll_rx() synchronously before returning.
 */
static enum mca_txn_status
pmic_glink_mca_txn(uint32_t opcode, uint32_t property, const void *buf, uint32_t buf_len)
{
	struct pmic_mca_request req;
	int (*tx_fn)(const void *data, uint32_t len) = NULL;
	uint32_t gen, seq;

	lck_mtx_lock(&pmic_glink_lock);
	tx_fn = pmic_glink_state.tx_fn;
	if (tx_fn == NULL) {
		lck_mtx_unlock(&pmic_glink_lock);
		return MCA_TXN_NO_TX;
	}
	bzero(&req, sizeof(req));
	req.owner = BATTMGR_OWNER;
	req.type = BATTMGR_TYPE_REQ;
	req.opcode = opcode;
	req.property = property;
	seq = ++pmic_glink_state.seq;
	req.seq = seq;
	gen = pmic_glink_state.glink_gen;

	if (opcode == BATTMGR_OP_CHG_CTRL && buf != NULL && buf_len > 0 && buf_len <= sizeof(req.data)) {
		memcpy(req.data, buf, buf_len);
		for (unsigned i = 0; i < MCA_KEPT; i++) {
			if (mca_kept[i] == property) {
				pmic_glink_state.mca[i].sent = 0;
				memcpy(&pmic_glink_state.mca[i].sent, buf, buf_len < 4u ? buf_len : 4u);
			}
		}
	}
	struct mca_pending next_p = {
		.active = true,
		.done = false,
		.gen = gen,
		.opcode = opcode,
		.property = property,
		.seq = seq,
	};
	pmic_glink_state.pending = next_p;
	lck_mtx_unlock(&pmic_glink_lock);

	int rc = tx_fn(&req, sizeof(req));

	uint64_t timeout = 0, deadline;
	nanoseconds_to_absolutetime(MCA_TXN_TIMEOUT_NS, &timeout);
	deadline = mach_absolute_time() + timeout;

	lck_mtx_lock(&pmic_glink_lock);
	if (rc != 0) {
		trace_refused++;
		pmic_glink_state.stats.tx_refused++;
		if (pmic_glink_state.pending.active && pmic_glink_state.pending.seq == seq) {
			pmic_glink_state.pending.active = false;
		}
		mca_record_fail_locked(property, seq, MCA_TXN_TX_REFUSED);
		lck_mtx_unlock(&pmic_glink_lock);
		return MCA_TXN_TX_REFUSED;
	}
	while (pmic_glink_state.pending.active && !pmic_glink_state.pending.done &&
	    pmic_glink_state.glink_gen == gen && pmic_glink_state.tx_fn != NULL &&
	    mach_absolute_time() < deadline) {
		(void)lck_mtx_sleep_deadline(&pmic_glink_lock, LCK_SLEEP_DEFAULT,
		    (event_t)&pmic_glink_state.pending, THREAD_UNINT, deadline);
	}
	enum mca_txn_status status;
	if (pmic_glink_state.glink_gen != gen) {
		status = MCA_TXN_STALE_SESSION;
	} else if (!pmic_glink_state.pending.done) {
		pmic_glink_state.stats.timeouts++;
		mca_record_fail_locked(property, seq, MCA_TXN_TIMEOUT);
		status = MCA_TXN_TIMEOUT;
	} else if (pmic_glink_state.pending.result != 0) {
		status = MCA_TXN_DSP_ERR;
	} else {
		status = MCA_TXN_OK;
	}
	if (pmic_glink_state.pending.active && pmic_glink_state.pending.seq == seq) {
		pmic_glink_state.pending.active = false;
	}
	lck_mtx_unlock(&pmic_glink_lock);
	return status;
}

static enum mca_txn_status
pmic_glink_mca_write_u8(uint32_t property, uint8_t value)
{
	return pmic_glink_mca_txn(BATTMGR_OP_CHG_CTRL, property, &value, 1u);
}

static enum mca_txn_status
pmic_glink_mca_write_u32(uint32_t property, uint32_t value)
{
	return pmic_glink_mca_txn(BATTMGR_OP_CHG_CTRL, property, &value, sizeof(value));
}

static enum mca_txn_status
pmic_glink_mca_read(uint32_t property)
{
	uint32_t zero = 0;

	return pmic_glink_mca_txn(BATTMGR_OP_BAT_INFO, property, &zero, sizeof(zero));
}

/*
 * Ordered Buck write transaction (§6):
 * - Stopping/suspending writes CHG_ENABLE=0 first (and latches stop_unconfirmed
 *   on failure so charging cannot be re-enabled blindly).
 * - Enabling pauses when !applied_set or FV/ITERM change, writes VTERM and ITERM,
 *   tightens decreasing current caps before raising increasing ones, re-checks
 *   protection/session state before releasing INPUT_SUSPEND=0 and enabling
 *   CHG_ENABLE=1 last, and commits applied ONLY after the final confirmed ACK.
 */
static bool
pmic_glink_write_limits(const struct charge_limits *limits, bool pause, bool had_applied,
    const struct charge_limits *was, uint32_t expected_glink_gen, uint32_t expected_supply_gen)
{
	if (!limits->enable) {
		if (pmic_glink_mca_write_u8(MCA_PROP_CHG_ENABLE, 0u) != MCA_TXN_OK) {
			lck_mtx_lock(&pmic_glink_lock);
			pmic_glink_state.stop_unconfirmed = true;
			pmic_glink_state.applied_set = false;
			lck_mtx_unlock(&pmic_glink_lock);
			return false;
		}
		if (limits->input_suspend) {
			if (pmic_glink_mca_write_u8(MCA_PROP_INPUT_SUSPEND, 1u) != MCA_TXN_OK) {
				lck_mtx_lock(&pmic_glink_lock);
				pmic_glink_state.applied_set = false;
				lck_mtx_unlock(&pmic_glink_lock);
				return false;
			}
		}
		if (pmic_glink_mca_write_u32(MCA_PROP_VTERM, limits->fv_mv) != MCA_TXN_OK ||
		    pmic_glink_mca_write_u32(MCA_PROP_ITERM, limits->iterm_ma) != MCA_TXN_OK ||
		    pmic_glink_mca_write_u32(MCA_PROP_INPUT_CURR, limits->icl_ma) != MCA_TXN_OK) {
			return false;
		}
		if (!limits->input_suspend) {
			/* Re-check isolate faults before leaving input unsuspended. */
			if ((mca_fault_mask_snapshot() & CHG_FAULT_ISOLATE_MASK) != 0) {
				(void)pmic_glink_mca_write_u8(MCA_PROP_INPUT_SUSPEND, 1u);
				return false;
			}
			if (pmic_glink_mca_write_u8(MCA_PROP_INPUT_SUSPEND, 0u) != MCA_TXN_OK) {
				return false;
			}
		}
		if (pmic_glink_mca_write_u8(MCA_PROP_CHG_ENABLE, 0u) != MCA_TXN_OK) {
			lck_mtx_lock(&pmic_glink_lock);
			pmic_glink_state.stop_unconfirmed = true;
			pmic_glink_state.applied_set = false;
			lck_mtx_unlock(&pmic_glink_lock);
			return false;
		}
		lck_mtx_lock(&pmic_glink_lock);
		pmic_glink_state.stop_unconfirmed = false;
		if (pmic_glink_state.glink_gen == expected_glink_gen &&
		    pmic_glink_state.supply_gen == expected_supply_gen) {
			pmic_glink_state.applied = *limits;
			pmic_glink_state.applied_gen = expected_glink_gen;
			pmic_glink_state.applied_set = true;
		}
		lck_mtx_unlock(&pmic_glink_lock);
		return true;
	}

	/* Enable path: never proceed if a prior stop was unconfirmed. */
	if (pause && pmic_glink_mca_write_u8(MCA_PROP_CHG_ENABLE, 0u) != MCA_TXN_OK) {
		return false;
	}
	if (limits->input_suspend && pmic_glink_mca_write_u8(MCA_PROP_INPUT_SUSPEND, 1u) != MCA_TXN_OK) {
		return false;
	}
	if (pmic_glink_mca_write_u32(MCA_PROP_VTERM, limits->fv_mv) != MCA_TXN_OK ||
	    pmic_glink_mca_write_u32(MCA_PROP_ITERM, limits->iterm_ma) != MCA_TXN_OK) {
		return false;
	}
	/* Lowering current caps takes priority over relaxing them (§6 step 2). */
	bool ichg_first = had_applied && limits->ichg_ma < was->ichg_ma && limits->icl_ma >= was->icl_ma;
	if (ichg_first) {
		if (pmic_glink_mca_write_u32(MCA_PROP_ICHG, limits->ichg_ma) != MCA_TXN_OK ||
		    pmic_glink_mca_write_u32(MCA_PROP_INPUT_CURR, limits->icl_ma) != MCA_TXN_OK) {
			return false;
		}
	} else {
		if (pmic_glink_mca_write_u32(MCA_PROP_INPUT_CURR, limits->icl_ma) != MCA_TXN_OK ||
		    pmic_glink_mca_write_u32(MCA_PROP_ICHG, limits->ichg_ma) != MCA_TXN_OK) {
			return false;
		}
	}

	/* Re-check session generation and fault latches before unsuspend/enable (§6 step 3). */
	lck_mtx_lock(&pmic_glink_lock);
	uint32_t cur_faults = pmic_glink_state.fault_mask;
	bool aborted = pmic_glink_state.glink_gen != expected_glink_gen ||
	    pmic_glink_state.supply_gen != expected_supply_gen ||
	    pmic_glink_state.stop_unconfirmed ||
	    (cur_faults & CHG_FAULT_STOP_MASK) != 0;
	lck_mtx_unlock(&pmic_glink_lock);
	if (aborted) {
		if (pmic_glink_mca_write_u8(MCA_PROP_CHG_ENABLE, 0u) != MCA_TXN_OK) {
			lck_mtx_lock(&pmic_glink_lock);
			pmic_glink_state.stop_unconfirmed = true;
			pmic_glink_state.applied_set = false;
			lck_mtx_unlock(&pmic_glink_lock);
		}
		if ((cur_faults & CHG_FAULT_ISOLATE_MASK) != 0) {
			(void)pmic_glink_mca_write_u8(MCA_PROP_INPUT_SUSPEND, 1u);
		}
		return false;
	}
	if (!limits->input_suspend && pmic_glink_mca_write_u8(MCA_PROP_INPUT_SUSPEND, 0u) != MCA_TXN_OK) {
		return false;
	}
	if (pmic_glink_mca_write_u8(MCA_PROP_CHG_ENABLE, 1u) != MCA_TXN_OK) {
		return false;
	}
	lck_mtx_lock(&pmic_glink_lock);
	if (pmic_glink_state.glink_gen == expected_glink_gen &&
	    pmic_glink_state.supply_gen == expected_supply_gen &&
	    !pmic_glink_state.stop_unconfirmed &&
	    (pmic_glink_state.fault_mask & CHG_FAULT_STOP_MASK) == 0) {
		pmic_glink_state.applied = *limits;
		pmic_glink_state.applied_gen = expected_glink_gen;
		pmic_glink_state.applied_set = true;
	}
	lck_mtx_unlock(&pmic_glink_lock);
	return true;
}

/*
 * LIMITS on every valid sample with temperature/voltage; NULL on any gauge
 * failure or missing temperature (drives safe CHG_ENABLE=0 stop protection
 * rather than leaving charging enabled blindly at stale limits).
 */
static void
pmic_glink_poll_and_control(const struct charge_limits *limits)
{
	static uint32_t poll_tick = 0;
	bool voltage = false, changed = false, had_applied = false, stop_unconf = false;
	bool otg_active = false, want_otg_poll = false, skip_otg_log = false;
	struct charge_limits was = { 0 };
	uint32_t glink_gen = 0, supply_gen = 0;
	uint64_t poll_now = mach_absolute_time();

	lck_mtx_lock(&pmic_glink_lock);
	if (pmic_glink_state.tx_fn == NULL) {
		lck_mtx_unlock(&pmic_glink_lock);
		return;
	}
	poll_tick++;
	glink_gen = pmic_glink_state.glink_gen;
	supply_gen = pmic_glink_state.supply_gen;
	had_applied = pmic_glink_state.applied_set && pmic_glink_state.applied_gen == glink_gen;
	was = pmic_glink_state.applied;
	stop_unconf = pmic_glink_state.stop_unconfirmed;
	otg_active = mca_otg_sourcing_locked(poll_now);
	want_otg_poll = otg_active || mca_otg_want_poll_locked(poll_now, glink_gen);
	if (otg_active && limits != NULL &&
	    (pmic_glink_state.fault_mask & CHG_FAULT_ISOLATE_MASK) == 0 && battery_only == 0) {
		pmic_glink_state.applied_set = false;
		if (!pmic_glink_state.otg_write_skip_logged) {
			pmic_glink_state.otg_write_skip_logged = true;
			skip_otg_log = true;
		}
	} else {
		pmic_glink_state.otg_write_skip_logged = false;
	}
	if (limits != NULL) {
		pmic_glink_state.target = *limits;
		pmic_glink_state.target_valid = true;
		voltage = !had_applied || limits->fv_mv != was.fv_mv || limits->iterm_ma != was.iterm_ma;
		changed = voltage || limits->enable != was.enable || limits->input_suspend != was.input_suspend ||
		    limits->icl_ma != was.icl_ma || limits->ichg_ma != was.ichg_ma;
	}
	lck_mtx_unlock(&pmic_glink_lock);

	if (stop_unconf || limits == NULL) {
		/*
		 * Fail-closed protection: missing temperature/voltage or an earlier
		 * unconfirmed stop forces CHG_ENABLE=0 and, whenever an isolated
		 * fault or battery_only is active, enforces INPUT_SUSPEND=1.
		 */
		bool need_suspend = (mca_fault_mask_snapshot() & CHG_FAULT_ISOLATE_MASK) != 0 ||
		    battery_only != 0 || (limits != NULL && limits->input_suspend);
		bool need_action = stop_unconf || !had_applied || was.enable ||
		    (need_suspend && !was.input_suspend) || (poll_tick % 3) == 1;
		if (need_action) {
			bool stop_ok = pmic_glink_mca_write_u8(MCA_PROP_CHG_ENABLE, 0u) == MCA_TXN_OK;
			bool susp_ok = !need_suspend ||
			    pmic_glink_mca_write_u8(MCA_PROP_INPUT_SUSPEND, 1u) == MCA_TXN_OK;
			lck_mtx_lock(&pmic_glink_lock);
			if (stop_ok) {
				pmic_glink_state.stop_unconfirmed = false;
			} else {
				pmic_glink_state.stop_unconfirmed = true;
			}
			if (stop_ok && susp_ok && pmic_glink_state.glink_gen == glink_gen) {
				pmic_glink_state.applied.enable = false;
				if (need_suspend) {
					pmic_glink_state.applied.input_suspend = true;
				}
				pmic_glink_state.applied_gen = glink_gen;
				pmic_glink_state.applied_set = !stop_unconf && had_applied;
			} else {
				pmic_glink_state.applied_set = false;
			}
			lck_mtx_unlock(&pmic_glink_lock);
			if (stop_ok && limits == NULL && (!had_applied || was.enable)) {
				printf("battery: MCA charging stopped (missing valid temperature/gauge sample)\n");
			}
		}
	} else if (otg_active && (mca_fault_mask_snapshot() & CHG_FAULT_ISOLATE_MASK) == 0 &&
	    battery_only == 0) {
		/* ADSP is sourcing 5 V OTG boost (e.g. USB-C headset): never send Buck CHG_ENABLE=1 writes. */
		if (skip_otg_log) {
			printf("battery: OTG 5 V boost active; skipping Buck charger writes\n");
		}
	} else if (changed || (poll_tick % 3) == 1) {
		bool ok = pmic_glink_write_limits(limits, voltage, had_applied, &was, glink_gen, supply_gen);
		if (changed && ok) {
			printf("battery: MCA charging %s: FV %u mV, ITERM %u mA, ICHG %u mA, ICL %u mA%s\n",
			    limits->enable ? "on" : "stopped", limits->fv_mv, limits->iterm_ma, limits->ichg_ma,
			    limits->icl_ma, limits->input_suspend ? " (input suspended)" : "");
		} else if (!ok) {
			uint32_t fp, fs, fr;

			lck_mtx_lock(&pmic_glink_lock);
			fp = pmic_glink_state.last_fail_prop;
			fs = pmic_glink_state.last_fail_seq;
			fr = pmic_glink_state.last_fail_reason;
			lck_mtx_unlock(&pmic_glink_lock);
			if (changed) {
				printf("battery: MCA write unconfirmed (prop %#x seq %u reason %u); will retry\n",
				    fp, fs, fr);
			}
		}
	}
	/*
	 * VBUS last and CHGR before it: sample() reads them right after this returns.
	 * Also poll IBUS when power capture is active or an external supply is present.
	 */
	bool want_ibus = os_atomic_load(&battery_power_capture, relaxed) != 0 || annibale_battery_external() != 0;
	unsigned queries = want_ibus ? MCA_IBUS + 1 : MCA_POLLED;
	if (!battery_trace && want_otg_poll) {
		(void)pmic_glink_mca_read(MCA_PROP_OTG_GATE_EN);
		(void)pmic_glink_mca_read(MCA_PROP_OTG_BOOST_EN);
	}
	for (unsigned i = battery_trace ? MCA_KEPT : queries; i-- > 0;) {
		(void)pmic_glink_mca_read(mca_kept[i]);
	}
	if (!battery_trace && !want_otg_poll) {
		uint64_t after_now = mach_absolute_time();
		lck_mtx_lock(&pmic_glink_lock);
		bool post_otg = mca_otg_want_poll_locked(after_now, pmic_glink_state.glink_gen);
		lck_mtx_unlock(&pmic_glink_lock);
		if (post_otg) {
			(void)pmic_glink_mca_read(MCA_PROP_OTG_GATE_EN);
			(void)pmic_glink_mca_read(MCA_PROP_OTG_BOOST_EN);
		}
	}
}

/* Read-only charger state diagnostic sysctl (§9.2): no register writes, no private data. */
#ifdef KERNEL
#define CHARGER_STATE_REPORT_SIZE 2048

static int
charger_state_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2,
    struct sysctl_req *req)
{
	char *text = kalloc_data(CHARGER_STATE_REPORT_SIZE, Z_WAITOK);
	size_t used = 0;

	if (text == NULL) {
		return ENOMEM;
	}
	lck_mtx_lock(&pmic_glink_lock);
	struct mca_answer vbus = pmic_glink_state.mca[MCA_VBUS];
	struct mca_answer ibus = pmic_glink_state.mca[MCA_IBUS];
	struct mca_answer chgr = pmic_glink_state.mca[MCA_CHG_STATUS];
	struct mca_answer rtype = pmic_glink_state.mca[MCA_USB_REAL_TYPE];
	struct mca_pdo_table pdos = pmic_glink_state.pdos;
	struct charge_limits tgt = pmic_glink_state.target;
	struct charge_limits app = pmic_glink_state.applied;
	struct mca_stats st = pmic_glink_state.stats;
	struct charger_contract ctr = pmic_glink_state.diag_contract;
	struct cp_hw_status cp = pmic_glink_state.diag_cp;
	enum charger_fsm_state fsm = pmic_glink_state.diag_fsm;
	uint32_t glink_gen = pmic_glink_state.glink_gen;
	uint32_t supply_gen = pmic_glink_state.supply_gen;
	uint32_t fault_mask = pmic_glink_state.fault_mask;
	uint32_t notice_mask = pmic_glink_state.notice_mask;
	uint32_t notices = pmic_glink_state.notices;
	uint32_t fail_prop = pmic_glink_state.last_fail_prop;
	uint32_t fail_seq = pmic_glink_state.last_fail_seq;
	uint32_t fail_reason = pmic_glink_state.last_fail_reason;
	bool tx_ready = pmic_glink_state.tx_fn != NULL;
	bool applied_set = pmic_glink_state.applied_set;
	bool target_valid = pmic_glink_state.target_valid;
	bool stop_unconf = pmic_glink_state.stop_unconfirmed;
	bool temp_valid = pmic_glink_state.diag_temp_valid;
	uint8_t chls_w = pmic_glink_state.diag_chls_written;
	uint8_t chls_soc = pmic_glink_state.diag_chls_soc;
	uint8_t chls_flags = pmic_glink_state.diag_chls_flags;
	bool chls_hold = pmic_glink_state.diag_chls_hold;
	uint32_t chls_gen = pmic_glink_state.diag_chls_gen;
	bool stage2_probed = pmic_glink_state.diag_stage2_probed;
	uint8_t cell_vendor = pmic_glink_state.diag_cell_vendor;
	char cell_name[12];
	char dev_name[9];
	memcpy(cell_name, pmic_glink_state.diag_cell_name, sizeof(cell_name));
	memcpy(dev_name, pmic_glink_state.diag_dev_name, sizeof(dev_name));
	cell_name[sizeof(cell_name) - 1] = '\0';
	dev_name[sizeof(dev_name) - 1] = '\0';
	uint8_t cp_probe_st = pmic_glink_state.diag_cp_probe_status;
	bool cp_nlpm = pmic_glink_state.diag_cp_nlpm_high;
	bool cp_int = pmic_glink_state.diag_cp_int_high;
	uint8_t cp_errhl = pmic_glink_state.diag_cp_errorhl;
	uint8_t cp_irq = pmic_glink_state.diag_cp_int_reg;
	bool adc5_active = pmic_glink_state.diag_adc5_active;
	int8_t adc5_err = pmic_glink_state.diag_adc5_err;
	uint8_t adc5_mask = pmic_glink_state.diag_adc5_valid_mask;
	int32_t adc5_mc[5];
	uint16_t adc5_raw[2];
	memcpy(adc5_mc, pmic_glink_state.diag_adc5_mc, sizeof(adc5_mc));
	memcpy(adc5_raw, pmic_glink_state.diag_adc5_raw, sizeof(adc5_raw));
	bool ab_active = pmic_glink_state.diag_ab_active;
	bool ab_hv = pmic_glink_state.diag_ab_hv_allowed;
	bool ab_hot_v = pmic_glink_state.diag_ab_hot_valid;
	bool ab_rate_v = pmic_glink_state.diag_ab_rate_valid;
	uint8_t ab_reason = pmic_glink_state.diag_ab_reason;
	uint8_t ab_hot_ch = pmic_glink_state.diag_ab_hot_ch;
	int32_t ab_hot_c = pmic_glink_state.diag_ab_hot_c;
	int32_t ab_rate_cs = pmic_glink_state.diag_ab_rate_cs;
	struct mca_answer otg_b = pmic_glink_state.mca[MCA_OTG_BOOST_EN];
	struct mca_answer otg_g = pmic_glink_state.mca[MCA_OTG_GATE_EN];
	struct annibale_otg_source_state otg_st = pmic_glink_state.otg_state;
	bool otg_src = mca_otg_sourcing_locked(mach_absolute_time());
	struct charger_hv_state hv = pmic_glink_state.hv;
	uint32_t hv_req_ok = pmic_glink_state.hv_req_ok, hv_req_err = pmic_glink_state.hv_req_err;
	uint32_t hv_rev_ok = pmic_glink_state.hv_rev_ok, hv_rev_err = pmic_glink_state.hv_rev_err;
	lck_mtx_unlock(&pmic_glink_lock);

	used += scnprintf(text + used, CHARGER_STATE_REPORT_SIZE - used,
	    "fsm=%s glink_gen=%u supply_gen=%u tx=%u stop_unconf=%u temp_valid=%u\n"
	    "xm_type=%d type_valid=%u chgr=%d vbus_mv=%d ibus_ma=%d\n"
	    "contract=%u src=%u mv=%u ma=%u\n"
	    "target=%u en=%u susp=%u icl=%u ichg=%u fv=%u iterm=%u\n"
	    "applied=%u en=%u susp=%u icl=%u ichg=%u fv=%u iterm=%u\n"
	    "chls=%u soc=%u flags=%#x gen=%u hold=%u\n"
	    "faults=%#x notice_mask=%#x notices=%u short_notices=%u\n"
	    "stats ok=%u refused=%u timeout=%u dsp_err=%u short=%u bad_seq=%u dup=%u unmatch=%u last_fail=%#x/%u/%u\n"
	    "stage2 probed=%u cell=%u(%s) dev=%s\n"
	    "cp present=%u en=%u id=%#x mode=%d shut_ok=%u probe_st=%u nlpm=%u int=%u errhl=%u irq=%#x\n"
	    "pdos=%u mal=%u",
	    charger_fsm_name(fsm), glink_gen, supply_gen, tx_ready ? 1u : 0u,
	    stop_unconf ? 1u : 0u, temp_valid ? 1u : 0u,
	    rtype.valid ? rtype.value : -1, rtype.valid ? 1u : 0u,
	    chgr.valid ? chgr.value : -1,
	    vbus.valid ? vbus.value / 1000 : 0, ibus.valid ? ibus.value / 1000 : 0,
	    ctr.confirmed ? 1u : 0u, ctr.source, ctr.voltage_mv, ctr.current_ma,
	    target_valid ? 1u : 0u, tgt.enable ? 1u : 0u, tgt.input_suspend ? 1u : 0u,
	    tgt.icl_ma, tgt.ichg_ma, tgt.fv_mv, tgt.iterm_ma,
	    applied_set ? 1u : 0u, app.enable ? 1u : 0u, app.input_suspend ? 1u : 0u,
	    app.icl_ma, app.ichg_ma, app.fv_mv, app.iterm_ma,
	    chls_w, chls_soc, chls_flags, chls_gen, chls_hold ? 1u : 0u,
	    fault_mask, notice_mask, notices, st.short_notices,
	    st.ok, st.tx_refused, st.timeouts, st.dsp_err, st.short_resp, st.bad_seq, st.dup_resp, st.unmatched,
	    fail_prop, fail_seq, fail_reason,
	    stage2_probed ? 1u : 0u, cell_vendor, cell_name[0] ? cell_name : "unknown", dev_name[0] ? dev_name : "-",
	    cp.present ? 1u : 0u, cp.enabled ? 1u : 0u, cp.chip_id, cp.mode, cp.shutdown_confirmed ? 1u : 0u,
	    cp_probe_st, cp_nlpm ? 1u : 0u, cp_int ? 1u : 0u, cp_errhl, cp_irq,
	    pdos.valid_count, pdos.malformed_count);

	for (unsigned i = 0; i < MCA_PDO_MAX; i++) {
		if (pdos.slots[i].valid) {
			used += scnprintf(text + used, CHARGER_STATE_REPORT_SIZE - used, " [%u:%s:%u-%umV/%umA]",
			    i, pdos.slots[i].is_pps ? "pps" : "fix",
			    pdos.slots[i].min_mv, pdos.slots[i].max_mv, pdos.slots[i].max_ma);
		}
	}
	used += scnprintf(text + used, CHARGER_STATE_REPORT_SIZE - used, "\n");
	if (adc5_active) {
		used += scnprintf(text + used, CHARGER_STATE_REPORT_SIZE - used,
		    "adc5 active=1 err=%d mask=%#x usb=%d(%#x) conn2=%d(%#x) quiet=%d chg0=%d pmih=%d "
		    "ab=%u reason=%u hv=%u hot=%d(%u:%u) rate=%d(%u)\n",
		    (int)adc5_err, adc5_mask, adc5_mc[0], adc5_raw[0], adc5_mc[1], adc5_raw[1],
		    adc5_mc[2], adc5_mc[3], adc5_mc[4],
		    ab_active ? 1u : 0u, ab_reason, ab_hv ? 1u : 0u,
		    ab_hot_c, ab_hot_v ? 1u : 0u, ab_hot_ch, ab_rate_cs, ab_rate_v ? 1u : 0u);
	} else {
		used += scnprintf(text + used, CHARGER_STATE_REPORT_SIZE - used,
		    "adc5 active=0 err=%d\n", (int)adc5_err);
	}
	used += scnprintf(text + used, CHARGER_STATE_REPORT_SIZE - used,
	    "otg src=%u notify=%u cp_cfg=%u boost=%d gate=%d n_cnt=%u/%u\n"
	    "hv en=%u req=%u conf=%u rev=%u blk=%u reason=%u pdo=%u icl=%u ok=%u/%u err=%u/%u\n",
	    otg_src ? 1u : 0u, otg_st.notify_enable_boost ? 1u : 0u,
	    otg_st.notify_otg_cp_cfg ? 1u : 0u,
	    otg_b.valid ? otg_b.value : -1, otg_g.valid ? otg_g.value : -1,
	    otg_st.notify_boost_count, otg_st.notify_cp_count,
	    chg_hv_enabled ? 1u : 0u, hv.requested_mv, hv.confirmed_mv,
	    hv.revert_pending ? 1u : 0u, hv.session_blocked ? 1u : 0u,
	    hv.last_reason, hv.pdo_slot, hv.target_icl_ma,
	    hv_req_ok, hv_rev_ok, hv_req_err, hv_rev_err);
	int error = SYSCTL_OUT(req, text, used + 1);
	kfree_data(text, CHARGER_STATE_REPORT_SIZE);
	return error;
}

SYSCTL_DECL(_kern_annibale);
SYSCTL_PROC(_kern_annibale, OID_AUTO, charger_state, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, charger_state_sysctl, "A", "Read-only charging state machine, MCA stats, contract and parsed PDOs");
#endif /* KERNEL */

/*
 * Lock-free seqlock power snapshot for MiniFramebufferOverlay (display presenter
 * thread under fLock; zero mutexes, I2C, or ADSP calls allowed in reader).
 */
#define POWER_HUD_FLAG_VALID            (1u << 0)
#define POWER_HUD_FLAG_PHYS_EXTERNAL    (1u << 1)
#define POWER_HUD_FLAG_SUSP_REQ         (1u << 2)
#define POWER_HUD_FLAG_SUSP_SETTLED     (1u << 3)
#define POWER_HUD_FLAG_CHG_ENABLED      (1u << 4)
#define POWER_HUD_FLAG_VBUS_VALID       (1u << 5)
#define POWER_HUD_FLAG_IBUS_VALID       (1u << 6)
#define POWER_HUD_FLAG_FAULT            (1u << 7)

struct annibale_power_hud {
	uint32_t size, seq;             /* 0, 4: size==64, monotonic seq (0 before first sample) */
	uint64_t sample_at, bus_at;     /* 8, 16: mach_absolute_time() of last valid BQ sample; min(vbus.at,ibus.at) or vbus.at */
	uint32_t supply_gen;            /* 24 */
	int32_t  soc_pct, vbat_mv, ibat_ma, temp_c; /* 28, 32, 36, 40 */
	int32_t  vbus_mv, ibus_ma;      /* 44, 48 (ibus_ma=-1 if invalid) */
	uint32_t flags;                 /* 52: POWER_HUD_FLAG_* */
	uint8_t  status, fsm;           /* 56, 57: POWER_SUPPLY_STATUS_*, enum charger_fsm_state */
	int8_t   xm_type;               /* 58: enum xm_charger_type or -1 */
	uint8_t  reserved[5];           /* 59..63: zero */
};

#if defined(__cplusplus)
static_assert(sizeof(struct annibale_power_hud) == 64, "annibale_power_hud must be 64 bytes");
static_assert(offsetof(struct annibale_power_hud, sample_at) == 8, "sample_at offset");
static_assert(offsetof(struct annibale_power_hud, supply_gen) == 24, "supply_gen offset");
static_assert(offsetof(struct annibale_power_hud, vbus_mv) == 44, "vbus_mv offset");
static_assert(offsetof(struct annibale_power_hud, flags) == 52, "flags offset");
static_assert(offsetof(struct annibale_power_hud, status) == 56, "status offset");
static_assert(offsetof(struct annibale_power_hud, xm_type) == 58, "xm_type offset");
#else
_Static_assert(sizeof(struct annibale_power_hud) == 64, "annibale_power_hud must be 64 bytes");
_Static_assert(offsetof(struct annibale_power_hud, sample_at) == 8, "sample_at offset");
_Static_assert(offsetof(struct annibale_power_hud, supply_gen) == 24, "supply_gen offset");
_Static_assert(offsetof(struct annibale_power_hud, vbus_mv) == 44, "vbus_mv offset");
_Static_assert(offsetof(struct annibale_power_hud, flags) == 52, "flags offset");
_Static_assert(offsetof(struct annibale_power_hud, status) == 56, "status offset");
_Static_assert(offsetof(struct annibale_power_hud, xm_type) == 58, "xm_type offset");
#endif

static uint32_t power_hud_seqlock;
static struct annibale_power_hud power_hud_snap;

/* Single-writer (battery thread) seqlock publish. */
static void
power_hud_publish(const struct annibale_power_hud *src)
{
	uint32_t gen = __atomic_load_n(&power_hud_seqlock, __ATOMIC_RELAXED);
	struct annibale_power_hud next = *src;

	next.size = sizeof(next);
	next.seq = (gen / 2u) + 1u;
	memset(next.reserved, 0, sizeof(next.reserved));

	__atomic_store_n(&power_hud_seqlock, gen + 1u, __ATOMIC_RELAXED);
	__atomic_thread_fence(__ATOMIC_RELEASE);
	power_hud_snap = next;
	__atomic_store_n(&power_hud_seqlock, gen + 2u, __ATOMIC_RELEASE);
}

bool annibale_battery_power_hud(void *out, uint32_t out_size);

bool
annibale_battery_power_hud(void *out, uint32_t out_size)
{
	if (out == NULL || out_size != sizeof(struct annibale_power_hud)) {
		return false;
	}
	for (unsigned tries = 0; tries < 4u; tries++) {
		uint32_t s1 = __atomic_load_n(&power_hud_seqlock, __ATOMIC_ACQUIRE);

		if ((s1 & 1u) != 0u) {
			continue;
		}
		if (s1 == 0u) {
			struct annibale_power_hud empty;

			memset(&empty, 0, sizeof(empty));
			empty.size = sizeof(empty);
			empty.ibus_ma = -1;
			empty.xm_type = -1;
			if (os_atomic_load(&battery_only, relaxed) != 0) {
				empty.flags |= POWER_HUD_FLAG_SUSP_REQ;
			}
			memcpy(out, &empty, sizeof(empty));
			return true;
		}
		struct annibale_power_hud snap = power_hud_snap;
		__atomic_thread_fence(__ATOMIC_ACQUIRE);
		uint32_t s2 = __atomic_load_n(&power_hud_seqlock, __ATOMIC_RELAXED);
		if (s1 == s2) {
			if (os_atomic_load(&battery_only, relaxed) != 0) {
				snap.flags |= POWER_HUD_FLAG_SUSP_REQ;
			}
			memcpy(out, &snap, sizeof(snap));
			return true;
		}
	}
	return false;
}

#endif /* _ANNIBALE_CHARGER_MCA_INC_ */
