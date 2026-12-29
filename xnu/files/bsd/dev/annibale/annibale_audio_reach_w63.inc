/*
 * Wave-63 Audio Stock Parity & Adaptive Low-Latency Game Audio for REDMI K90 (annibale).
 * Included by annibale_audio_reach.c; pure fixed-point helpers are host-testable under
 * ANNIBALE_REACH_W63_HOST_TEST.
 */

#define REACH_LOWLAT_MODE_OFF           0u
#define REACH_LOWLAT_MODE_FORCE         1u
#define REACH_LOWLAT_MODE_AUTO          2u

#define REACH_LOWLAT_REASON_OFF         0u
#define REACH_LOWLAT_REASON_MANUAL      1u
#define REACH_LOWLAT_REASON_GPU_ACTIVE  2u

#define REACH_LOWLAT_IN_FLIGHT          2u      /* 40 ms max / 20 ms steady DSP queue */
#define REACH_LOWLAT_RING_PREFILL       960u    /* 20 ms (1 full 20 ms period) */
#define REACH_LOWLAT_RING_BACKOFF       1440u   /* 30 ms adaptive jitter cushion on underrun burst */
#define REACH_LOWLAT_GPU_BUSY_ENTER     25u     /* >= 25% GPU busy triggers auto low-latency */
#define REACH_LOWLAT_GPU_HOLD_PERIODS   250u    /* 5 s hold-off hysteresis before leaving auto lowlat */
#define REACH_LOWLAT_UNDERRUN_WIN       250u    /* 5 s sliding window for >= 2 underruns -> backoff */
#define REACH_LOWLAT_BACKOFF_HOLD       750u    /* 15 s clean periods before relaxing 1440 -> 960 */

#define REACH_LOUDNESS_LEGACY           0u      /* atten = vol_below + 24 (3 dB offset), gain=0, hpf=200 Hz */
#define REACH_LOUDNESS_STOCK_PARITY     1u      /* atten = vol_below, gain=48 (+6 dB), hpf=120 Hz */
#define REACH_W63_GAIN_PARITY           48u     /* +6.000 dB pre-guard iOS speaker mix makeup */
#define REACH_W63_HPF_PARITY_HZ         120u
#define REACH_W63_HPF_LEGACY_HZ         200u

struct annibale_reach_lowlat_state {
	bool     active;
	bool     backoff_active;
	uint32_t reason;
	uint32_t gpu_hold_rem;
	uint32_t underrun_win_rem;
	uint32_t underrun_win_cnt;
	uint32_t backoff_hold_rem;
	uint32_t backoff_count;
	uint32_t entries;
	uint32_t exits;
};

static inline const char *
annibale_reach_lowlat_reason_str(uint32_t reason)
{
	switch (reason) {
	case REACH_LOWLAT_REASON_MANUAL:
		return "manual";
	case REACH_LOWLAT_REASON_GPU_ACTIVE:
		return "gpu_active";
	default:
		return "off";
	}
}

static inline void
annibale_reach_lowlat_reset(struct annibale_reach_lowlat_state *st)
{
	if (st != NULL) {
		memset(st, 0, sizeof(*st));
	}
}

static inline bool
annibale_reach_lowlat_eval(struct annibale_reach_lowlat_state *st, uint32_t mode,
    uint32_t gpu_busy_pct, bool period_underrun)
{
	bool want = false;
	uint32_t reason = REACH_LOWLAT_REASON_OFF;

	if (st == NULL) {
		return false;
	}
	if (mode == REACH_LOWLAT_MODE_FORCE) {
		want = true;
		reason = REACH_LOWLAT_REASON_MANUAL;
		st->gpu_hold_rem = 0u;
	} else if (mode == REACH_LOWLAT_MODE_AUTO) {
		if (gpu_busy_pct >= REACH_LOWLAT_GPU_BUSY_ENTER) {
			st->gpu_hold_rem = REACH_LOWLAT_GPU_HOLD_PERIODS;
		} else if (st->gpu_hold_rem > 0u) {
			st->gpu_hold_rem--;
		}
		if (st->gpu_hold_rem > 0u) {
			want = true;
			reason = REACH_LOWLAT_REASON_GPU_ACTIVE;
		}
	} else {
		st->gpu_hold_rem = 0u;
	}

	if (want && !st->active) {
		st->active = true;
		st->entries++;
		st->underrun_win_rem = 0u;
		st->underrun_win_cnt = 0u;
	} else if (!want && st->active) {
		st->active = false;
		st->exits++;
		st->underrun_win_rem = 0u;
		st->underrun_win_cnt = 0u;
		st->backoff_active = false;
		st->backoff_hold_rem = 0u;
	}
	st->reason = reason;

	if (st->active) {
		if (period_underrun) {
			if (st->underrun_win_rem == 0u) {
				st->underrun_win_rem = REACH_LOWLAT_UNDERRUN_WIN;
				st->underrun_win_cnt = 1u;
			} else {
				st->underrun_win_cnt++;
			}
			if (st->backoff_active) {
				st->backoff_hold_rem = REACH_LOWLAT_BACKOFF_HOLD;
			} else if (st->underrun_win_cnt >= 2u) {
				st->backoff_active = true;
				st->backoff_hold_rem = REACH_LOWLAT_BACKOFF_HOLD;
				st->backoff_count++;
				st->underrun_win_cnt = 0u;
				st->underrun_win_rem = 0u;
			}
		} else {
			if (st->underrun_win_rem > 0u) {
				st->underrun_win_rem--;
				if (st->underrun_win_rem == 0u) {
					st->underrun_win_cnt = 0u;
				}
			}
			if (st->backoff_active) {
				if (st->backoff_hold_rem > 0u) {
					st->backoff_hold_rem--;
				}
				if (st->backoff_hold_rem == 0u) {
					st->backoff_active = false;
				}
			}
		}
	}
	return st->active;
}

static inline void
annibale_reach_apply_stereo_spin(int16_t *pcm, uint32_t frames, uint32_t spin)
{
	if (pcm == NULL || frames == 0u || spin == 0u) {
		return;
	}
	for (uint32_t i = 0u; i < frames; i++) {
		int16_t tmp = pcm[2u * i];

		pcm[2u * i] = pcm[2u * i + 1u];
		pcm[2u * i + 1u] = tmp;
	}
}

static inline void
annibale_reach_guard_profile(uint32_t loudness_mode, uint32_t vol_below,
    uint32_t *guard_atten_out, uint32_t *gain_out, uint32_t *hpf_hz_out)
{
	uint32_t atten, gain, hpf_hz;

	if (loudness_mode == REACH_LOUDNESS_STOCK_PARITY) {
		atten = vol_below;
		gain = REACH_W63_GAIN_PARITY;
		hpf_hz = REACH_W63_HPF_PARITY_HZ;
	} else {
		/* Legacy: 3 dB under what iOS sets, 0 dB pre-gain, 200 Hz HPF. */
		atten = vol_below + 3u * 8u;
		gain = 0u;
		hpf_hz = REACH_W63_HPF_LEGACY_HZ;
	}
	if (guard_atten_out != NULL) {
		*guard_atten_out = atten;
	}
	if (gain_out != NULL) {
		*gain_out = gain;
	}
	if (hpf_hz_out != NULL) {
		*hpf_hz_out = hpf_hz;
	}
}

#ifndef ANNIBALE_REACH_W63_HOST_TEST

#include <sys/sysctl.h>

extern void annibale_gpu_busy_total(uint64_t *microseconds);

static volatile uint32_t reach_audio_spin;
static volatile uint32_t reach_loudness_mode;
static volatile uint32_t reach_lowlat_mode;
static volatile uint32_t reach_hpf_override;
static volatile uint32_t reach_lowlat_active_atomic;
static volatile uint32_t reach_lowlat_backoff_atomic;
static volatile uint32_t reach_lowlat_reason_atomic;
static volatile uint32_t reach_lowlat_backoff_cnt_atomic;
static volatile uint32_t reach_lowlat_entries_atomic;
static volatile uint32_t reach_lowlat_exits_atomic;
static volatile uint32_t reach_underruns_atomic;

static struct annibale_reach_lowlat_state reach_lowlat_state;
static bool reach_lowlat_primed;
static uint64_t reach_gpu_prev_us, reach_gpu_prev_ns;
static uint64_t reach_lowlat_next_eval;
static uint32_t reach_lowlat_sampled_mode;

static uint32_t
reach_sample_gpu_busy_pct(void)
{
	uint64_t cur_us = 0, cur_ns = 0, now;

	clock_get_uptime(&now);
	absolutetime_to_nanoseconds(now, &cur_ns);
	annibale_gpu_busy_total(&cur_us);
	if (reach_gpu_prev_ns == 0 || cur_ns <= reach_gpu_prev_ns || cur_us < reach_gpu_prev_us) {
		reach_gpu_prev_ns = cur_ns;
		reach_gpu_prev_us = cur_us;
		return 0u;
	}
	uint64_t dt_us = (cur_ns - reach_gpu_prev_ns) / 1000ull;
	uint64_t du = cur_us - reach_gpu_prev_us;
	reach_gpu_prev_ns = cur_ns;
	reach_gpu_prev_us = cur_us;
	if (dt_us == 0) {
		return 0u;
	}
	uint64_t pct = (du * 100ull) / dt_us;
	return pct > 100ull ? 100u : (uint32_t)pct;
}

static void
reach_w63_sync_controls(uint32_t vol_below, bool vol_muted, uint32_t loudness_mode)
{
	uint32_t guard_atten = 0, gain = 0, hpf_hz = REACH_W63_HPF_LEGACY_HZ;
	uint32_t override_hz = __atomic_load_n(&reach_hpf_override, __ATOMIC_ACQUIRE);

	annibale_reach_guard_profile(loudness_mode, vol_below, &guard_atten, &gain, &hpf_hz);
	if (override_hz == 120u || override_hz == 200u) {
		hpf_hz = override_hz;
	}
	annibale_guard_set_hpf_hz(hpf_hz);
	annibale_guard_set_gain(gain);
	annibale_guard_attenuation(vol_muted ? ANNIBALE_GUARD_SILENT : guard_atten);
}

static uint32_t
reach_w63_feeder_eval(bool amp_powered, bool active, uint32_t backlog, uint32_t inflight, uint32_t *prefill_out)
{
	uint32_t mode = __atomic_load_n(&reach_lowlat_mode, __ATOMIC_ACQUIRE);
	/* Graph transitions, control changes and partial writes all wake this
	 * loop. They are not 20 ms audio periods: age the hysteresis once at
	 * most per period and sample a changed mode immediately. */
	uint64_t now;
	clock_get_uptime(&now);
	bool ll_act = reach_lowlat_state.active;
	if (now >= reach_lowlat_next_eval || mode != reach_lowlat_sampled_mode) {
		reach_lowlat_sampled_mode = mode;
		clock_interval_to_deadline(20, NSEC_PER_MSEC, &reach_lowlat_next_eval);
		uint32_t gpu_pct = (mode == REACH_LOWLAT_MODE_AUTO) ? reach_sample_gpu_busy_pct() : 0u;
		bool underrun = amp_powered && active && backlog == 0u && inflight == 0u;
		if (underrun) {
			__atomic_add_fetch(&reach_underruns_atomic, 1u, __ATOMIC_RELAXED);
		}
		ll_act = annibale_reach_lowlat_eval(&reach_lowlat_state, mode, gpu_pct, underrun);
	}
	__atomic_store_n(&reach_lowlat_active_atomic, ll_act ? 1u : 0u, __ATOMIC_RELEASE);
	__atomic_store_n(&reach_lowlat_backoff_atomic, reach_lowlat_state.backoff_active ? 1u : 0u, __ATOMIC_RELEASE);
	__atomic_store_n(&reach_lowlat_reason_atomic, reach_lowlat_state.reason, __ATOMIC_RELEASE);
	__atomic_store_n(&reach_lowlat_backoff_cnt_atomic, reach_lowlat_state.backoff_count, __ATOMIC_RELAXED);
	__atomic_store_n(&reach_lowlat_entries_atomic, reach_lowlat_state.entries, __ATOMIC_RELAXED);
	__atomic_store_n(&reach_lowlat_exits_atomic, reach_lowlat_state.exits, __ATOMIC_RELAXED);
	if (!ll_act) {
		reach_lowlat_primed = false;
		if (prefill_out != NULL) {
			*prefill_out = 0u;
		}
		return IN_FLIGHT;
	}
	uint32_t prefill = reach_lowlat_state.backoff_active ? REACH_LOWLAT_RING_BACKOFF : REACH_LOWLAT_RING_PREFILL;
	if (prefill_out != NULL) {
		*prefill_out = prefill;
	}
	return REACH_LOWLAT_IN_FLIGHT;
}

SYSCTL_DECL(_kern_annibale);

static int
sysctl_annibale_audio_hpf_hz(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2,
    struct sysctl_req *req)
{
	uint32_t val = annibale_guard_get_hpf_hz();
	int error = sysctl_io_number(req, val, sizeof(val), &val, NULL);

	if (error == 0 && req->newptr != USER_ADDR_NULL) {
		if (val != 120u && val != 200u) {
			return EINVAL;
		}
		__atomic_store_n(&reach_hpf_override, val, __ATOMIC_RELEASE);
		annibale_guard_set_hpf_hz(val);
	}
	return error;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, audio_hpf_hz,
    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, sysctl_annibale_audio_hpf_hz, "IU", "Speaker guard Butterworth HPF cutoff in Hz (120 or 200)");

static int
sysctl_annibale_audio_spin(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2,
    struct sysctl_req *req)
{
	uint32_t val = __atomic_load_n(&reach_audio_spin, __ATOMIC_ACQUIRE);
	int error = sysctl_io_number(req, val, sizeof(val), &val, NULL);

	if (error == 0 && req->newptr != USER_ADDR_NULL) {
		if (val > 1u) {
			return EINVAL;
		}
		__atomic_store_n(&reach_audio_spin, val, __ATOMIC_RELEASE);
	}
	return error;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, audio_spin,
    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, sysctl_annibale_audio_spin, "IU", "Stereo speaker channel swap (0=normal, 1=swap_lr)");

static int
sysctl_annibale_audio_loudness(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2,
    struct sysctl_req *req)
{
	uint32_t val = __atomic_load_n(&reach_loudness_mode, __ATOMIC_ACQUIRE);
	int error = sysctl_io_number(req, val, sizeof(val), &val, NULL);

	if (error == 0 && req->newptr != USER_ADDR_NULL) {
		if (val > REACH_LOUDNESS_STOCK_PARITY) {
			return EINVAL;
		}
		__atomic_store_n(&reach_hpf_override, 0u, __ATOMIC_RELEASE);
		__atomic_store_n(&reach_loudness_mode, val, __ATOMIC_RELEASE);
		annibale_audio_reach_wake();
	}
	return error;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, audio_loudness,
    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, sysctl_annibale_audio_loudness, "IU", "Speaker loudness/bass parity (0=legacy, 1=stock_parity)");

static int
sysctl_annibale_audio_lowlat(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2,
    struct sysctl_req *req)
{
	uint32_t val = __atomic_load_n(&reach_lowlat_mode, __ATOMIC_ACQUIRE);
	int error = sysctl_io_number(req, val, sizeof(val), &val, NULL);

	if (error == 0 && req->newptr != USER_ADDR_NULL) {
		if (val > REACH_LOWLAT_MODE_AUTO) {
			return EINVAL;
		}
		__atomic_store_n(&reach_lowlat_mode, val, __ATOMIC_RELEASE);
		annibale_audio_reach_wake();
	}
	return error;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, audio_lowlat,
    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, sysctl_annibale_audio_lowlat, "IU", "Adaptive low-latency game audio (0=off, 1=force, 2=auto)");

static int
sysctl_annibale_audio_w63_stats(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2,
    struct sysctl_req *req)
{
	char buf[384];
	struct annibale_guard_report gr;
	uint32_t ll_mode = __atomic_load_n(&reach_lowlat_mode, __ATOMIC_ACQUIRE);
	bool ll_act = __atomic_load_n(&reach_lowlat_active_atomic, __ATOMIC_ACQUIRE) != 0u;
	bool ll_bo = __atomic_load_n(&reach_lowlat_backoff_atomic, __ATOMIC_ACQUIRE) != 0u;
	uint32_t ll_rsn = __atomic_load_n(&reach_lowlat_reason_atomic, __ATOMIC_ACQUIRE);
	uint32_t prefill = ll_act ? (ll_bo ? REACH_LOWLAT_RING_BACKOFF : REACH_LOWLAT_RING_PREFILL) : 0u;
	int n;

	annibale_guard_peek_report(&gr);
	n = snprintf(buf, sizeof(buf),
	    "ll_mode=%u ll_act=%u ll_rsn=%s inflight=%u prefill=%u backoff=%u bo_cnt=%u "
	    "ll_ent=%u ll_ext=%u underruns=%u spin=%u loud=%u hpf_hz=%u pre_gain=%u "
	    "g_blk=%u g_pin=%u g_pout=%u g_lim=%u g_rms_db10=%d g_fast_db10=%d g_slow_db10=%d g_min_db10=%d",
	    ll_mode, ll_act ? 1u : 0u, annibale_reach_lowlat_reason_str(ll_rsn),
	    ll_act ? REACH_LOWLAT_IN_FLIGHT : IN_FLIGHT, prefill, ll_bo ? 1u : 0u,
	    __atomic_load_n(&reach_lowlat_backoff_cnt_atomic, __ATOMIC_RELAXED),
	    __atomic_load_n(&reach_lowlat_entries_atomic, __ATOMIC_RELAXED),
	    __atomic_load_n(&reach_lowlat_exits_atomic, __ATOMIC_RELAXED),
	    __atomic_load_n(&reach_underruns_atomic, __ATOMIC_RELAXED),
	    __atomic_load_n(&reach_audio_spin, __ATOMIC_ACQUIRE),
	    __atomic_load_n(&reach_loudness_mode, __ATOMIC_ACQUIRE),
	    annibale_guard_get_hpf_hz(), annibale_guard_get_gain_eighths(),
	    gr.blocks, gr.peak_in, gr.peak_out, gr.limited_frames,
	    annibale_guard_decibels(gr.rms), annibale_guard_decibels(gr.fast),
	    annibale_guard_decibels(gr.slow), annibale_guard_decibels(gr.least_gain));
	if (n < 0 || (size_t)n >= sizeof(buf)) {
		return EOVERFLOW;
	}
	return SYSCTL_OUT(req, buf, (size_t)n + 1);
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, audio_w63_stats,
    CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, sysctl_annibale_audio_w63_stats, "A", "Wave-63 audio stock-parity and low-latency stats");

#endif /* !ANNIBALE_REACH_W63_HOST_TEST */
