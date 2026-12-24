/*
 * Registers and power votes from the outside, for measurements. Only with boot-arg mmio=1, and only for root.
 *
 *   kern.annibale.mmio_at       a physical address
 *   kern.annibale.mmio          reads: the 64 words from there on, in hexadecimal; mmio_word: that one alone,
 *                               which can also be written (next to it may be registers that nobody may read)
 *   kern.annibale.rpmh_at       the address of a resource (the phone's CMD_DB)
 *   kern.annibale.rpmh_vote     reads and writes the processors' vote for it; 7fffffff: this kernel has sent none
 *   kern.annibale.aop_monitor   1 to 3: the AOP writes down who keeps CX, the memory, the crystal awake, into the
 *                               log at 0x0c320000 (the vendor's sys_pm_vx.c; the memory's type is
 *                               called ddrpc in this phone's AOP); 0 ends that. A line has a byte per voter: how many of
 *                               the seconds it covers found the vote above retention.
 *                               4: once, every voter's level for CX, a byte each, and the total in the last word, at 0x0c3f01f0
 */
#include <kern/locks.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/annibale_rpmh.h>
#include <sys/errno.h>
#include <sys/kauth.h>
#include <sys/param.h>
#include <sys/proc.h>
#include <sys/sysctl.h>
#include <sys/systm.h>

extern bool annibale_aoss_send_msg(const char *msg);              /* annibale_adsp.c */
extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);

SYSCTL_DECL(_kern_annibale);

#define WORDS           64u
#define MAPS            64u
#define MAP_BYTES       0x4000u

static LCK_GRP_DECLARE(mmio_lck_grp, "annibale-mmio");
static LCK_MTX_DECLARE(mmio_lock, &mmio_lck_grp);
static TUNABLE(uint32_t, mmio_allowed, "mmio", 0);
static uint32_t mmio_at;                /* below 4 GB: annsh writes 32 bits, with a sign */
static uint32_t rpmh_at, aop_monitor;
static struct {
	uint64_t phys;
	vm_offset_t va;
} maps[MAPS];

/* Under mmio_lock. NULL: no more mappings. */
static volatile uint32_t *
mmio_word_at(uint64_t phys)
{
	uint64_t page = phys & ~(uint64_t)(MAP_BYTES - 1u);

	for (unsigned i = 0; i < MAPS; i++) {
		if (maps[i].va == 0) {
			maps[i].phys = page;
			maps[i].va = ml_io_map(page, MAP_BYTES);
		}
		if (maps[i].va != 0 && maps[i].phys == page) {
			return (volatile uint32_t *)(maps[i].va + (phys - page));
		}
	}
	return NULL;
}

static int
mmio_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	char text[WORDS * 9 + 1];
	size_t length = 0;

	if (mmio_allowed == 0 || suser(kauth_cred_get(), NULL) != 0) {
		return EPERM;
	}
	lck_mtx_lock(&mmio_lock);
	for (unsigned i = 0; i < WORDS; i++) {
		volatile uint32_t *word = mmio_word_at(mmio_at + 4u * i);

		if (word == NULL) {
			break;
		}
		length += (size_t)scnprintf(text + length, sizeof(text) - length, "%x ", *word);
	}
	lck_mtx_unlock(&mmio_lock);
	return SYSCTL_OUT(req, text, length + 1);
}

enum { MMIO_WORD, RPMH_VOTE, AOP_MONITOR };

static int
mmio_int_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, int what, struct sysctl_req *req)
{
	static const char *const monitors[] = {
		"{class: lpm_mon, type: cxpc, dur: 1000, flush: 1, log_once: 1}",
		"{class: lpm_mon, type: cxpc, dur: 1000, flush: 5, ts_adj: 1}",
		"{class: lpm_mon, type: ddrpc, dur: 1000, flush: 5, ts_adj: 1}",
		"{class: lpm_mon, type: rbsc, dur: 1000, flush: 5, ts_adj: 1}",
		"{class: misc_debug, res: cx_vote}",
	};
	volatile uint32_t *word = NULL;
	uint32_t value = aop_monitor;
	int changed = 0, error;
	bool ok = false;

	if (mmio_allowed == 0 || suser(kauth_cred_get(), NULL) != 0) {
		return EPERM;
	}
	if (what == RPMH_VOTE && !annibale_rpmh_last(rpmh_at, &value)) {
		value = INT32_MAX;
	} else if (what == MMIO_WORD) {
		lck_mtx_lock(&mmio_lock);
		word = mmio_word_at(mmio_at);
		lck_mtx_unlock(&mmio_lock);
		if (word == NULL) {
			return ENOMEM;
		}
		value = req->newptr == USER_ADDR_NULL ? *word : 0;      /* (a read may have an effect) */
	}
	/* signed: larger numbers do not fit the type for sysctl_io_number() */
	if ((error = sysctl_io_number(req, (int32_t)value, sizeof(value), &value, &changed)) != 0 || !changed) {
		return error;
	}
	switch (what) {
	case MMIO_WORD:
		*word = value;
		__builtin_arm_dsb(0xf);
		ok = true;
		break;
	case RPMH_VOTE:
		ok = annibale_rpmh_tcs_send(&rpmh_at, &value, 1);
		break;
	case AOP_MONITOR:
		ok = value < sizeof(monitors) / sizeof(monitors[0]) && annibale_aoss_send_msg(monitors[value]);
		aop_monitor = ok ? value : aop_monitor;
		break;
	}
	return ok ? 0 : EIO;
}

SYSCTL_UINT(_kern_annibale, OID_AUTO, mmio_at, CTLFLAG_RW | CTLFLAG_LOCKED, &mmio_at, 0, "physical address for mmio");
SYSCTL_PROC(_kern_annibale, OID_AUTO, mmio, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, mmio_sysctl, "A", "64 words");
SYSCTL_PROC(_kern_annibale, OID_AUTO, mmio_word, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, MMIO_WORD, mmio_int_sysctl, "IU", "the word there");
SYSCTL_UINT(_kern_annibale, OID_AUTO, rpmh_at, CTLFLAG_RW | CTLFLAG_LOCKED, &rpmh_at, 0, "RPMh resource address");
SYSCTL_PROC(_kern_annibale, OID_AUTO, rpmh_vote, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, RPMH_VOTE, mmio_int_sysctl, "IU", "the vote there");
SYSCTL_PROC(_kern_annibale, OID_AUTO, aop_monitor, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, AOP_MONITOR, mmio_int_sysctl, "IU", "who keeps the chip awake: 1 CX, 2 memory, 3 crystal");
