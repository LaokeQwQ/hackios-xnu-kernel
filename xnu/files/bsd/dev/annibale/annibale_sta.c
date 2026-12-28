/*
 * Darwin-on-annibale: what stands between the two sides of the station boundary
 * (sys/annibale_sta.h).
 *
 * Whoever wants a network asks from wherever it happens to be: an ioctl of wifid's, the thread
 * that brings the radio up. The station side wants to be called by one thread, one call at a
 * time, and a scan or a join takes seconds. So what is asked for is noted here and done by a
 * thread of this file's; the asker returns at once and hears the outcome as an event. A join
 * or a power change can wait alone, a second one replacing the first; scans wait in a small
 * queue, because each asker's scan is to run -- wifid learns which of its clients' scans came
 * to an end from their order, so none may be dropped.
 *
 * What the last scan heard is kept here, so that it can be read without entering the station
 * side, and so is the list of channels.
 *
 * The network the kernel was given in a file is a standing request: joined at the start, and
 * again whenever the radio is turned back on (Settings' switch), until somebody asks for
 * another network -- as iOS itself rejoins the networks it knows. If that other network cannot
 * be joined (a wrong passphrase), the standing one is joined again.
 */
#include <kern/kalloc.h>
#include <pexpert/pexpert.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <sys/errno.h>
#include <sys/fcntl.h>
#include <sys/kauth.h>
#include <sys/annibale_input.h>
#include <sys/annibale_lx.h>
#include <sys/annibale_net.h>
#include <sys/annibale_sta.h>
#include <sys/sysctl.h>
#include <sys/systm.h>
#include <sys/vnode.h>
#include <sys/vnode_internal.h>

extern void thread_set_thread_name(thread_t thread, const char *name);

#define HEARD_MOST      128
#define STANDING_PATH   "/private/var/db/wifi.standing"

static LCK_GRP_DECLARE(sta_lock_group, "annibale-sta");
static LCK_MTX_DECLARE(sta_lock, &sta_lock_group);

static const struct annibale_sta_ops *sta_ops;   /* the station side, while there is one */
static bool sta_thread_made;
static bool sta_calls;                          /* the thread is in a call of the station side's */
static unsigned sta_reads;                      /* ... and so many others are in its state(), channels() or powersave() */
static bool sta_on;                             /* the radio's power, as last asked for */

/* what has been asked for and not begun */
static bool asked_power, asked_power_on, asked_join, asked_leave;
static int pending_loss;
static unsigned asked_awdl;

/* Coalesce a burst of IPv6 output into one request. Scans, a join and
 * power changes still take priority over this use of the scan engine.
 * awdl_start() calls this for every packet queued on awdl0. With no
 * service registered AWDL is off here (the nodes are cleared and the
 * scheduled dwells stop), and lx_awdl_listen() ends after one round: a
 * wake would cost a 56 ms off-channel dwell. Those packets stay queued;
 * the next lx_os_awdl_dequeue() drops the ones older than 2 s. */
void
annibale_sta_awdl_wake(void)
{
	/* net_tx_lock is taken and released before sta_lock; the two never nest. */
	if (!AnnibaleAWDLRequested()) {
		return;
	}
	lck_mtx_lock(&sta_lock);
	if (sta_on && sta_ops && sta_ops->awdl_listen && !asked_awdl &&
	    !pending_loss && !asked_power && !asked_join && !asked_leave) {
		asked_awdl = 2437;
		thread_wakeup((event_t)&sta_ops);
	}
	lck_mtx_unlock(&sta_lock);
}

#define ASKED_SCANS_MOST 8
static struct annibale_sta_scan asked_scans[ASKED_SCANS_MOST];
static unsigned asked_scans_head, asked_scans_count;
static unsigned cancelled_scans;                /* accepted scans aborted by power-off; still owe SCAN_DONE */
static unsigned cancelled_joins;                /* queued user joins aborted before dequeue; still owe JOIN_DONE */
static bool asked_join_user;                    /* true when asked_join came from annibale_sta_ask_join*() */
static bool scan_current;                       /* only dequeuing a new scan can undo an intervening power-off */
static volatile bool scan_aborted;              /* lockless mirror for lx_os_scan_cancelled() under lx_lock */
static bool join_current;                       /* revoked by power-off, leave or a newer join until the next dequeue */
static struct annibale_sta_join asked_join_what;
static bool power_report_pending;                /* the "radio on" event, held until the join it asked for is done */
static struct annibale_sta_join standing;        /* the network joined whenever the radio comes on (ssid_length 0: none) */
static struct annibale_sta_join fallback;        /* ... as it was before a join that has not come through yet */

static struct annibale_sta_bss *heard;           /* by the last scan that came to an end */
static unsigned heard_count;

bool
lx_os_awdl_yield(void)
{
	lck_mtx_lock(&sta_lock);
	bool yield = !sta_ops || !sta_on || cancelled_scans || cancelled_joins || pending_loss || asked_power ||
	    asked_leave || asked_join || asked_scans_count;
	lck_mtx_unlock(&sta_lock);
	return yield || !AnnibaleAWDLRequested();
}

bool
lx_os_scan_cancelled(void)
{
	return __atomic_load_n(&scan_aborted, __ATOMIC_ACQUIRE);
}

/* A diagnostic dwell uses the same firmware scan engine as a Wi-Fi scan.
 * Queue it behind normal station requests and never evict a pending scan. */
static int
awdl_listen_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2,
    struct sysctl_req *req)
{
	int frequency = 0, changed = 0;
	int error = sysctl_io_number(req, 0, sizeof(frequency), &frequency, &changed);

	if (error || !changed) {
		return error;
	}
	if (frequency != 2437 && frequency != 5220 && frequency != 5745) {
		return EINVAL;
	}
	lck_mtx_lock(&sta_lock);
	if (!sta_on || sta_ops == NULL || sta_ops->awdl_listen == NULL) {
		error = ENXIO;
	} else if (asked_awdl || sta_calls || cancelled_scans || cancelled_joins || pending_loss || asked_power ||
	    asked_join || asked_leave || asked_scans_count) {
		error = EBUSY;
	} else {
		asked_awdl = (unsigned)frequency;
	}
	lck_mtx_unlock(&sta_lock);
	if (!error) {
		thread_wakeup((event_t)&sta_ops);
	}
	return error;
}

SYSCTL_DECL(_kern_annibale);
SYSCTL_PROC(_kern_annibale, OID_AUTO, wifi_awdl_listen, CTLTYPE_INT | CTLFLAG_WR | CTLFLAG_LOCKED,
    NULL, 0, awdl_listen_sysctl, "I", "Listen once for AWDL sync frames on a social frequency (MHz)");

static void
heard_one(const struct annibale_sta_bss *bss, __unused void *context)
{
	lck_mtx_lock(&sta_lock);
	if (scan_current && heard_count < HEARD_MOST) {
		heard[heard_count++] = *bss;
	}
	lck_mtx_unlock(&sta_lock);
}

static void
sta_save_standing(const struct annibale_sta_join *what)
{
	if (!annibale_sta_reconnectable(what)) {
		return;
	}
	vfs_context_t ctx = vfs_context_kernel();
	vnode_t vp = NULLVP;
	if (vnode_open(STANDING_PATH, FWRITE | O_CREAT | O_TRUNC, 0600, 0, &vp, ctx) != 0) {
		return;
	}
	int resid = 0;
	(void)vn_rdwr(UIO_WRITE, vp, (caddr_t)(uintptr_t)what, (int)sizeof(*what), 0,
	    UIO_SYSSPACE, IO_SYNC, vfs_context_ucred(ctx), &resid, vfs_context_proc(ctx));
	(void)vnode_close(vp, FWASWRITTEN, ctx);
}

/* PROBE (A7): boot-arg wifi_rejoin=0 leaves every join to wifid, at the start and after power-on */
static int
sta_rejoin(void)
{
	static int rejoin = -1;
	if (rejoin < 0 && !PE_parse_boot_argn("wifi_rejoin", &rejoin, sizeof(rejoin)))
		rejoin = 1;
	return rejoin;
}

static bool
sta_load_standing(struct annibale_sta_join *out)
{
	vfs_context_t ctx = vfs_context_kernel();
	vnode_t vp = NULLVP;
	if (vnode_open(STANDING_PATH, FREAD, 0, 0, &vp, ctx) != 0) {
		return false;
	}
	int resid = 0;
	int err = vn_rdwr(UIO_READ, vp, (caddr_t)out, (int)sizeof(*out), 0,
	    UIO_SYSSPACE, 0, vfs_context_ucred(ctx), &resid, vfs_context_proc(ctx));
	(void)vnode_close(vp, 0, ctx);
	return err == 0 && resid == 0 && annibale_sta_reconnectable(out);
}

/* Cancelling a queued join leaves the previous network available for the next power-on. */
static void
sta_cancel_join_locked(bool notify_user)
{
	if (notify_user && asked_join && asked_join_user) {
		cancelled_joins++;
	}
	join_current = false;
	asked_join = false;
	asked_join_user = false;
	bzero(&asked_join_what, sizeof(asked_join_what));
	if (standing.ssid_length == 0 && fallback.ssid_length != 0) {
		standing = fallback;
	}
	bzero(&fallback, sizeof(fallback));
}

/* Commit only the current successful choice. A guest selection also
 * supersedes any pending disk restore, but does not become a default. */
static bool
sta_accept_standing_locked(const struct annibale_sta_join *join, bool *checked)
{
	if (asked_join || asked_leave || asked_power) {
		return false;
	}
	*checked = true;
	if (!annibale_sta_reconnectable(join)) {
		bzero(&standing, sizeof(standing));
		return false;
	}
	standing = *join;
	return true;
}

static bool
sta_wait_for_join_retry(const struct annibale_sta_ops *ops)
{
	uint64_t deadline;
	clock_interval_to_deadline(350, NSEC_PER_MSEC, &deadline);
	lck_mtx_lock(&sta_lock);
	bool retry = false;
	while (sta_ops == ops && join_current && !asked_leave && !asked_power) {
		if (mach_absolute_time() >= deadline) {
			retry = true;
			break;
		}
		(void)lck_mtx_sleep_deadline(&sta_lock, LCK_SLEEP_DEFAULT, (event_t)&sta_ops, THREAD_UNINT, deadline);
	}
	lck_mtx_unlock(&sta_lock);
	return retry;
}

static void
sta_runs(__unused void *parameter, __unused wait_result_t result)
{
	static struct annibale_sta_scan scan;
	static struct annibale_sta_join join;
	bool standing_checked = false;
	unsigned standing_tries = 0;
	uint64_t next_dwell = 0;
	unsigned social = 2437;

	for (;;) {
		const struct annibale_sta_ops *ops;
		bool power = false, power_on = false, leave = false, do_join = false, do_scan = false;
		unsigned drop_scans = 0, drop_joins = 0;
		int loss = 0;
		unsigned awdl = 0;
		bool scheduled = false;
		int error = 0;

		lck_mtx_lock(&sta_lock);
		while (sta_ops == NULL || !(cancelled_scans || cancelled_joins || pending_loss || asked_power || asked_leave ||
		    asked_join || asked_scans_count || asked_awdl)) {
			if (sta_ops != NULL && !standing_checked && standing.ssid_length == 0 && !asked_join) {
				lck_mtx_unlock(&sta_lock);
				vfs_context_t ctx = vfs_context_kernel();
				vnode_t dvp = NULLVP;
				if (vnode_lookup("/private/var/db", 0, &dvp, ctx) == 0) {
					vnode_put(dvp);
					standing_checked = true;
					struct annibale_sta_join saved;
					bzero(&saved, sizeof(saved));
					if (sta_load_standing(&saved)) {
						lck_mtx_lock(&sta_lock);
						if (standing.ssid_length == 0) {
							standing = saved;
							if (sta_ops && sta_on && !asked_power && !asked_leave && !asked_join && sta_rejoin()) {
								asked_join_what = standing;
								asked_join = true;
								asked_join_user = false;
							}
						}
						lck_mtx_unlock(&sta_lock);
						annibale_wifi_tell("wifi: loaded standing network (%u bytes)\n", saved.ssid_length);
					}
				} else if (++standing_tries < 30) {
					delay_for_interval(500, NSEC_PER_MSEC);
				} else {
					standing_checked = true;
				}
				lck_mtx_lock(&sta_lock);
				continue;
			}
			if (next_dwell && sta_on && sta_ops && sta_ops->awdl_listen) {
				if (mach_absolute_time() >= next_dwell) {
					asked_awdl = social;
					scheduled = true;
					break;
				}
				lck_mtx_sleep_deadline(&sta_lock, LCK_SLEEP_DEFAULT, (event_t)&sta_ops,
				    THREAD_UNINT, next_dwell);
			} else {
				lck_mtx_sleep(&sta_lock, LCK_SLEEP_DEFAULT, (event_t)&sta_ops, THREAD_UNINT);
			}
		}
		ops = sta_ops;
		/* one thing at a time, in the order that makes sense when several wait */
		if (cancelled_scans || cancelled_joins || pending_loss || asked_power || asked_leave || asked_join) {
			asked_awdl = 0;
			next_dwell = 0;
		}
		if (cancelled_scans || cancelled_joins) {
			drop_scans = cancelled_scans;
			cancelled_scans = 0;
			drop_joins = cancelled_joins;
			cancelled_joins = 0;
			if (drop_scans != 0 && !sta_on) {
				heard_count = 0;
			}
		} else if (pending_loss) {
			loss = pending_loss;
			pending_loss = 0;
		} else if (asked_power) {
			power = true;
			power_on = asked_power_on;
			asked_power = false;
		} else if (asked_leave) {
			leave = true;
			asked_leave = false;
		} else if (asked_join) {
			do_join = true;
			join_current = true;
			join = asked_join_what;
			bzero(&asked_join_what, sizeof(asked_join_what));
			asked_join = false;
			asked_join_user = false;
		} else if (asked_scans_count) {
			do_scan = true;
			scan_current = true;
			__atomic_store_n(&scan_aborted, false, __ATOMIC_RELEASE);
			scan = asked_scans[asked_scans_head];
			asked_scans_head = (asked_scans_head + 1) % ASKED_SCANS_MOST;
			asked_scans_count--;
		} else {
			awdl = asked_awdl;
			asked_awdl = 0;
		}
		sta_calls = true;
		lck_mtx_unlock(&sta_lock);

		if (drop_scans != 0 || drop_joins != 0) {
			/* IO80211 clears scan_in_progress / pending assoc only on completion events. */
			for (unsigned i = 0; i < drop_scans; i++) {
				annibale_apple80211_event(ANNIBALE_STA_SCAN_DONE, ECANCELED);
			}
			for (unsigned i = 0; i < drop_joins; i++) {
				annibale_apple80211_event(ANNIBALE_STA_JOIN_DONE, ECANCELED);
			}
		} else if (loss) {
			if (ops->finish_loss == NULL || ops->finish_loss()) {
				annibale_apple80211_event(ANNIBALE_STA_LINK, loss);
			}
		} else if (power) {
			struct annibale_sta_state *state = kalloc_data(sizeof(*state), Z_WAITOK | Z_ZERO);
			bool was_joined = false, failed_join = false;

			if (state != NULL) {
				ops->state(state);
				was_joined = state->phase == ANNIBALE_STA_JOINED;
				kfree_data(state, sizeof(*state));
			}
			if (!power_on && was_joined) {          /* PROBE A7: the link goes before the radio */
				annibale_apple80211_event(ANNIBALE_STA_LINK, 0);
			}
			error = ops->power(power_on);
			lck_mtx_lock(&sta_lock);
			/* A newer power request owns the next notification and any automatic join. */
			bool current = sta_ops == ops && !asked_power;
			if (error != 0 && current) {
				sta_on = !power_on;
				if (!sta_on) {
					failed_join = asked_join;
					sta_cancel_join_locked(false);
					power_report_pending = false;
					cancelled_scans += asked_scans_count;
					asked_scans_count = 0;
					heard_count = 0;
				}
			}
			bool defer = current && error == 0 && power_on && !was_joined &&
			    standing.ssid_length != 0 && !asked_join && !asked_leave && sta_rejoin();
			if (defer) {
				/* wifid enumerates the device the moment "power on" arrives: hold it until the
				 * standing join it triggers is done, so the enumeration finds the network (the
				 * same way a wifid that starts after the join marks itself associated) */
				asked_join_what = standing;
				asked_join = true;
				asked_join_user = false;
				power_report_pending = true;
			}
			lck_mtx_unlock(&sta_lock);
			if (current && !defer) {
				annibale_apple80211_event(ANNIBALE_STA_POWER, error == 0 ? power_on : !power_on);
			}
			if (failed_join) {
				annibale_apple80211_event(ANNIBALE_STA_JOIN_DONE, error);
			}
			if (current && error == 0 && power_on && was_joined) {
				annibale_apple80211_event(ANNIBALE_STA_LINK, 1);
			}
		} else if (leave) {
			ops->leave();
			annibale_apple80211_event(ANNIBALE_STA_LINK, 0);
		} else if (do_join) {
			error = ops->join(&join);
			/* Terminal auth, unsupported-security, and invalid-argument errors will not clear on retry. */
			for (unsigned r = 0; r < 2 && error != 0 && error != EAUTH && error != ENOTSUP && error != EINVAL &&
			    sta_wait_for_join_retry(ops); r++) {
				error = ops->join(&join);
			}
			/* Commit before notifying IO80211. A replacement inherits both the
			 * fallback and any power-on notification waiting for association. */
			lck_mtx_lock(&sta_lock);
			bool report_power = false, undo_join = false, remember = false;
			if (!join_current) {
				/* OFF followed by ON can coalesce before power(false) runs.
				 * The next power(true) must not publish this cancelled link. */
				undo_join = error == 0 && sta_ops == ops && asked_power && asked_power_on && !asked_leave;
				error = ECANCELED;
			} else {
				report_power = power_report_pending && sta_on && !asked_power;
				power_report_pending = false;
				if (error == 0) {
					remember = sta_accept_standing_locked(&join, &standing_checked);
				} else if (fallback.ssid_length != 0) {
					standing = asked_join_what = fallback;
					asked_join = true;
					asked_join_user = false;
				}
				bzero(&fallback, sizeof(fallback));
			}
			join_current = false;
			lck_mtx_unlock(&sta_lock);
			if (undo_join) {
				ops->leave();
			}
			if (report_power) {
				annibale_apple80211_event(ANNIBALE_STA_POWER, 1);
			}
			annibale_apple80211_event(ANNIBALE_STA_JOIN_DONE, error);
			if (error == 0) {
				annibale_apple80211_event(ANNIBALE_STA_LINK, 1);
				if (remember) {
					sta_save_standing(&join);
				}
			}
			bzero(&join, sizeof(join));
		} else if (do_scan) {
			/*
			 * Only the scan's end is told, not the link: wifid starts a network session and asks for
			 * the next scan on every link-up, so a link event after each scan kept the radio scanning
			 * back to back (kernel-12377-lens-hv1: 815 scans in 1,278 s). A wifid that starts later
			 * learns the link from its event filter (ioctl 564).
			 */
			error = ops->scan(&scan);
			lck_mtx_lock(&sta_lock);
			heard_count = 0;
			if (scan_current) {
				lck_mtx_unlock(&sta_lock);
				ops->heard(heard_one, NULL);
				lck_mtx_lock(&sta_lock);
			}
			if (!scan_current) {
				error = ECANCELED;
			}
			scan_current = false;
			lck_mtx_unlock(&sta_lock);
			annibale_apple80211_event(ANNIBALE_STA_SCAN_DONE, error);
		} else if (awdl) {
			next_dwell = 0;
			if (!scheduled || AnnibaleAWDLRequested()) {
				error = ops->awdl_listen(awdl);
				if (error && !(scheduled && error == EBUSY)) {
					annibale_wifi_tell("wifi: AWDL listen %u MHz failed: %d\n", awdl, error);
				}
				/* A service registration outlives the initial mDNS burst.
				 * Return to en0 between discovery windows, even without TX. */
				if ((!error || error == EBUSY) && AnnibaleAWDLRequested()) {
					social = awdl == 2437 ? 5745 : 2437;
					clock_interval_to_deadline(192, NSEC_PER_MSEC, &next_dwell);
				}
			}
		}

		lck_mtx_lock(&sta_lock);
		sta_calls = false;
		lck_mtx_unlock(&sta_lock);
		thread_wakeup((event_t)&sta_calls);
	}
}

/* ---- the station side ---------------------------------------------------------------------------------- */

void
annibale_sta_attach(const struct annibale_sta_ops *ops)
{
	thread_t thread;

	if (ops == NULL) {
		lck_mtx_lock(&sta_lock);
		sta_ops = NULL;
		pending_loss = 0;
		asked_awdl = 0;
		sta_cancel_join_locked(false);
		asked_power = asked_leave = power_report_pending = false;
		asked_scans_count = 0;
		cancelled_scans = 0;
		cancelled_joins = 0;
		scan_current = false;
		__atomic_store_n(&scan_aborted, true, __ATOMIC_RELEASE);
		thread_wakeup((event_t)&sta_ops);
		while (sta_calls || sta_reads != 0) {
			lck_mtx_sleep(&sta_lock, LCK_SLEEP_DEFAULT, (event_t)&sta_calls, THREAD_UNINT);
		}
		heard_count = 0;
		lck_mtx_unlock(&sta_lock);
		return;
	}
	if (heard == NULL) {
		heard = kalloc_data(HEARD_MOST * sizeof(*heard), Z_WAITOK | Z_ZERO);
	}
	if (heard == NULL) {
		annibale_wifi_tell("wifi: no memory for what a scan hears: nobody can ask the radio for a network\n");
		return;
	}
	if (!sta_thread_made) {
		if (kernel_thread_start(sta_runs, NULL, &thread) != KERN_SUCCESS) {
			annibale_wifi_tell("wifi: no thread for the station: nobody can ask the radio for a network\n");
			return;
		}
		thread_set_thread_name(thread, "wifi-station");
		thread_deallocate(thread);
		sta_thread_made = true;
	}
	lck_mtx_lock(&sta_lock);
	sta_ops = ops;
	sta_on = true;
	/* a driver that comes back attaches again: the standing network is joined then too, as on power-on */
	annibale_wifi_tell("wifi: attach: rejoin %d, standing %u, asked_join %d\n", sta_rejoin(), standing.ssid_length, asked_join);
	if (sta_rejoin() && standing.ssid_length != 0 && !asked_join) {
		asked_join_what = standing;
		asked_join = true;
		asked_join_user = false;
	}
	lck_mtx_unlock(&sta_lock);
	thread_wakeup((event_t)&sta_ops);
	annibale_apple80211_event(ANNIBALE_STA_POWER, 1);
}

void
annibale_sta_lost(int error)
{
	lck_mtx_lock(&sta_lock);
	if (sta_ops != NULL) {
		pending_loss = error != 0 ? error : ECONNRESET;
		thread_wakeup((event_t)&sta_ops);
	}
	lck_mtx_unlock(&sta_lock);
}

/* ---- who wants a network ------------------------------------------------------------------------------- */

bool
annibale_sta_present(void)
{
	return sta_ops != NULL;
}

bool
annibale_sta_powered(void)
{
	return sta_ops != NULL && sta_on;
}

bool
annibale_sta_busy(void)
{
	bool busy;

	lck_mtx_lock(&sta_lock);
	busy = sta_ops != NULL && (sta_calls || cancelled_scans || cancelled_joins || pending_loss || asked_power ||
	    asked_leave || asked_join || asked_scans_count || asked_awdl);
	lck_mtx_unlock(&sta_lock);
	return busy;
}

int
annibale_sta_ask_power(bool on)
{
	lck_mtx_lock(&sta_lock);
	if (sta_ops == NULL) {
		lck_mtx_unlock(&sta_lock);
		return ENXIO;
	}
	sta_on = on;
	asked_power = true;
	asked_power_on = on;
	if (!on) {
		sta_cancel_join_locked(true);
		asked_leave = false;
		scan_current = false;
		__atomic_store_n(&scan_aborted, true, __ATOMIC_RELEASE);
		/* Keep a SCAN_DONE completion for every accepted scan so IO80211 does not wedge scan_in_progress. */
		cancelled_scans += asked_scans_count;
		asked_scans_count = 0;
		heard_count = 0;
		power_report_pending = false;              /* the join never runs; "power off" is said on its own */
	}
	lck_mtx_unlock(&sta_lock);
	thread_wakeup((event_t)&sta_ops);
	return 0;
}

int
annibale_sta_ask_scan(const struct annibale_sta_scan *what)
{
	lck_mtx_lock(&sta_lock);
	if (sta_ops == NULL || !sta_on) {
		lck_mtx_unlock(&sta_lock);
		return sta_ops == NULL ? ENXIO : ENETDOWN;
	}
	/* a scan asked for while a join waits still stands: it is run when the join has had its turn */
	if (asked_scans_count == ASKED_SCANS_MOST) {
		lck_mtx_unlock(&sta_lock);
		return EBUSY;
	}
	asked_scans[(asked_scans_head + asked_scans_count) % ASKED_SCANS_MOST] = *what;
	asked_scans_count++;
	lck_mtx_unlock(&sta_lock);
	thread_wakeup((event_t)&sta_ops);
	return 0;
}

static int
sta_request_join(const struct annibale_sta_join *what, bool make_standing)
{
	lck_mtx_lock(&sta_lock);
	if (sta_ops == NULL || !sta_on) {
		lck_mtx_unlock(&sta_lock);
		return sta_ops == NULL ? ENXIO : ENETDOWN;
	}
	if (standing.ssid_length != 0) {
		fallback = standing;
	}
	if (make_standing) {
		standing = *what;
	} else {
		bzero(&standing, sizeof(standing));
	}
	if (asked_join && asked_join_user) {
		cancelled_joins++;
	}
	join_current = false;
	asked_join_what = *what;
	/* sta_runs gives the join priority; wifid still expects each accepted scan to complete. */
	asked_join = true;
	asked_join_user = true;
	asked_leave = false;
	lck_mtx_unlock(&sta_lock);
	thread_wakeup((event_t)&sta_ops);
	return 0;
}

int
annibale_sta_ask_join_standing(const struct annibale_sta_join *what)
{
	if (!annibale_sta_reconnectable(what)) {
		return EINVAL;
	}
	return sta_request_join(what, true);
}

int
annibale_sta_ask_join(const struct annibale_sta_join *what)
{
	return sta_request_join(what, false);
}

int
annibale_sta_ask_leave(void)
{
	lck_mtx_lock(&sta_lock);
	if (sta_ops == NULL) {
		lck_mtx_unlock(&sta_lock);
		return ENXIO;
	}
	asked_leave = true;
	sta_cancel_join_locked(true);
	bool flush_power = power_report_pending;
	power_report_pending = false;
	lck_mtx_unlock(&sta_lock);
	if (flush_power) {
		annibale_apple80211_event(ANNIBALE_STA_POWER, 1);    /* the radio stays on; "power on" can no longer wait for a join */
	}
	thread_wakeup((event_t)&sta_ops);
	return 0;
}

static bool sta_powersave_enabled = true;               /* as the driver starts (lx_join.c) */

int
annibale_sta_ask_powersave(bool on)
{
	const struct annibale_sta_ops *ops;
	int error = 0;

	lck_mtx_lock(&sta_lock);
	sta_powersave_enabled = on;
	if ((ops = sta_ops) != NULL && ops->powersave != NULL) {
		sta_reads++;
		lck_mtx_unlock(&sta_lock);
		error = ops->powersave(on);
		lck_mtx_lock(&sta_lock);
		sta_reads--;
		lck_mtx_unlock(&sta_lock);
		thread_wakeup((event_t)&sta_calls);
		return error;
	}
	lck_mtx_unlock(&sta_lock);
	return error;
}

bool
annibale_sta_is_powersave(void)
{
	return sta_powersave_enabled;
}

static int
powersave_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	int on = annibale_sta_is_powersave(), changed = 0;
	int error = sysctl_io_number(req, on, sizeof(on), &on, &changed);

	return error == 0 && changed ? annibale_sta_ask_powersave(on != 0) : error;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, wifi_powersave, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, powersave_sysctl, "I", "The Wi-Fi station sleeps between the access point's beacons");

bool
annibale_sta_heard(unsigned index, struct annibale_sta_bss *bss)
{
	bool there;

	lck_mtx_lock(&sta_lock);
	if ((there = index < heard_count)) {
		*bss = heard[index];
	}
	lck_mtx_unlock(&sta_lock);
	return there;
}

void
annibale_sta_clear_heard(void)
{
	lck_mtx_lock(&sta_lock);
	heard_count = 0;
	lck_mtx_unlock(&sta_lock);
}

void
annibale_sta_state(struct annibale_sta_state *state)
{
	const struct annibale_sta_ops *ops;

	bzero(state, sizeof(*state));
	lck_mtx_lock(&sta_lock);
	if ((ops = sta_ops) != NULL) {
		sta_reads++;
	}
	lck_mtx_unlock(&sta_lock);
	if (ops != NULL) {
		ops->state(state);
		lck_mtx_lock(&sta_lock);
		sta_reads--;
		lck_mtx_unlock(&sta_lock);
		thread_wakeup((event_t)&sta_calls);
	}
}

/* (asked anew each time: they change with the country) */
unsigned
annibale_sta_channels(struct annibale_sta_channel *out, unsigned most)
{
	const struct annibale_sta_ops *ops;
	unsigned count;

	/* Pin the station exactly as for state(). No STA lock while entering LX.
	 * Detach clears sta_ops first and waits for the last reader to retire. */
	lck_mtx_lock(&sta_lock);
	ops = sta_ops;
	if (ops == NULL || ops->channels == NULL || most == 0 || out == NULL) {
		lck_mtx_unlock(&sta_lock);
		return 0;
	}
	sta_reads++;
	lck_mtx_unlock(&sta_lock);
	count = ops->channels(out, most);
	lck_mtx_lock(&sta_lock);
	if (sta_ops != ops) {
		count = 0;
	}
	sta_reads--;
	lck_mtx_unlock(&sta_lock);
	thread_wakeup((event_t)&sta_calls);
	return count > most ? ANNIBALE_STA_CHANNELS_UPDATING : count;
}

bool
annibale_sta_address(uint8_t *address)
{
	const struct annibale_sta_ops *ops = sta_ops;

	if (ops != NULL) {
		memcpy(address, ops->address, 6);
	}
	return ops != NULL;
}
