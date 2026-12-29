/*
 * The card's sleep (part of mhi_pcie_fw.c), after Linux drivers/bus/mhi/host/pm.c and the vendor's pci-msm.c.
 *
 * With nobody voting for it to be awake (the doorbell of channel 127, MHI_DEV_WAKE_DB) and the link in L1.2, the
 * card asks to sleep by a state change to M1; it is given M2, turns its clocks and most of its supplies down, and
 * still receives. In M2 only its registers below 0xfe0 (MHI's own and the shadows of the rings' pointers) can be
 * reached; whoever wants another one votes, and waits until the card says M0.
 *
 * The driver holds a vote from the firmware's start on and gives it up once it is up (mhi_pcie_may_sleep()).
 * wifi_card_sleep=0, or kern.annibale.wifi_card_sleep in a run, keeps the card awake as before.
 * A card that does not wake in WAKE_LIMIT_US is not let to sleep again.
 *
 * While the link is in L1.2 the chip may sleep as a whole, with the root complex's clocks and the crystal. Both ends
 * let go of CLKREQ then. The card pulls it down when it has something to say, which the root complex does not see
 * without a clock; the always-on power domain controller (PDC) does, and wakes the processors, and the exit from L1.2
 * goes on from there.
 */

#define MHI_CONTROL             0x38
#define MHI_STATUS              0x48
#define MHI_STATE(v)            (((v) >> 8) & 0xff)
#define MHI_M0                  2u
#define MHI_M1                  3u
#define MHI_M2                  4u
#define WAKE_CHANNEL            127
#define WAKE_LIMIT_US           500000u

#define CAP_EXPRESS             0x10u               /* ... and in the extended list: */
#define CAP_L1SS                0x1eu
#define EXP_LNKCAP              0x0c
#define EXP_LNKCTL              0x10
#define EXP_DEVCTL2             0x28
#define DEVCTL2_LTR             (1u << 10)
#define ASPM_L0S_L1             3u                  /* LNKCTL [1:0]; LNKCAP has them at [11:10] */
#define L1SS_CAP                0x4
#define L1SS_CTL1               0x8
#define L1SS_ALL                0xfu                /* L1.2 and L1.1, by PCI-PM and by ASPM */
#define L1SS_THRESHOLD          (2u << 29 | 0x96u << 16)        /* qcom,l1-2-th-scale and -value: 153.6 us */

static LCK_GRP_DECLARE(sleep_lock_group, "mhi-sleep");
static LCK_SPIN_DECLARE(sleep_lock, &sleep_lock_group);
static uint32_t wake_doorbell;                  /* 0 before the first firmware runs: the card is awake */
static struct {
	unsigned votes;
	bool wanted, off;                       /* the driver is up; the option says no */
	bool link;                              /* ASPM and the substates are on */
	bool given;                             /* M2 was given, and M0 not seen since */
	bool failed;
	bool clkref_gated;                      /* opt-in TCSR_PCIE_0_CLKREF_EN gated during L1.2 chip sleep */
	uint32_t sleeps, wakes, late, slowest_us, clkref_gates;
} card_sleep;

/* the offset of capability ID in the config space at BASE, 0: none */
static uint32_t
capability(vm_offset_t base, uint32_t id, bool extended)
{
	uint32_t at = extended ? 0x100 : rd(base + 0x34) & 0xfc;

	for (unsigned guard = 0; at >= 0x40 && guard < 48; guard++) {
		uint32_t w = rd(base + at);

		if (w == 0 || w == UINT32_MAX) {
			break;
		}
		if ((w & (extended ? 0xffffu : 0xffu)) == id) {
			return at;
		}
		at = extended ? (w >> 20) & 0xffc : (w >> 8) & 0xfc;
	}
	return 0;
}

/* L0s, L1 and its substates on both ends of the link, the root port first when on and last when off */
static bool
link_sleep(bool on)
{
	const vm_offset_t ends[2] = { on ? root_port : conf, on ? conf : root_port };
	uint32_t express[2], l1ss[2];

	for (unsigned i = 0; i < 2; i++) {
		if (ends[i] == 0 || (express[i] = capability(ends[i], CAP_EXPRESS, false)) == 0 ||
		    (l1ss[i] = capability(ends[i], CAP_L1SS, true)) == 0 ||
		    ((rd(ends[i] + express[i] + EXP_LNKCAP) >> 10) & ASPM_L0S_L1) != ASPM_L0S_L1 ||
		    (rd(ends[i] + l1ss[i] + L1SS_CAP) & L1SS_ALL) != L1SS_ALL) {
			return false;
		}
	}
	for (unsigned i = 0; i < 2; i++) {      /* (the status half of the register is write-one-to-clear) */
		vm_offset_t control = ends[i] + express[i] + EXP_LNKCTL;

		wr(control, rd(control) & 0xffffu & ~ASPM_L0S_L1);
	}
	for (unsigned i = 0; i < 2; i++) {
		vm_offset_t ltr = ends[i] + express[i] + EXP_DEVCTL2, control = ends[i] + l1ss[i] + L1SS_CTL1;
		uint32_t kept = rd(control) & ~(0xe3ff0000u | L1SS_ALL);

		wr(ltr, on ? (rd(ltr) & 0xffffu) | DEVCTL2_LTR : rd(ltr) & 0xffffu & ~DEVCTL2_LTR);
		wr(control, on ? kept | L1SS_THRESHOLD : kept);
		if (on) {
			wr(control, kept | L1SS_THRESHOLD | L1SS_ALL);
		}
	}
	for (unsigned i = 0; on && i < 2; i++) {
		vm_offset_t control = ends[i] + express[i] + EXP_LNKCTL;

		wr(control, (rd(control) & 0xffffu) | ASPM_L0S_L1);
	}
	return true;
}

/* A vote for the card to be awake, without waiting until it is: a doorbell of MHI's reaches it in M2 as well. */
static bool
card_vote(void)
{
	bool asleep;

	lck_spin_lock(&sleep_lock);
	if (card_sleep.votes++ == 0 && wake_doorbell != 0) {
		doorbell(wake_doorbell, 1);
	}
	asleep = card_sleep.given;
	lck_spin_unlock(&sleep_lock);
	return asleep;
}

static void
card_unvote(void)
{
	lck_spin_lock(&sleep_lock);
	if (card_sleep.votes != 0 && --card_sleep.votes == 0 && wake_doorbell != 0) {
		doorbell(wake_doorbell, 0);
	}
	lck_spin_unlock(&sleep_lock);
}

/* A vote, and the card awake when this returns: its registers can be reached until mhi_pcie_rest(). */
void
mhi_pcie_awake(void)
{
	uint64_t began = mach_absolute_time(), us = 0;
	uint32_t state = MHI_M0;

	if (!card_vote()) {
		return;
	}
	while ((state = MHI_STATE(rd(bar + MHI_STATUS))) != MHI_M0 && us < WAKE_LIMIT_US) {
		absolutetime_to_nanoseconds(mach_absolute_time() - began, &us);
		us /= NSEC_PER_USEC;
	}
	lck_spin_lock(&sleep_lock);
	if (state == MHI_M0) {
		card_sleep.wakes += card_sleep.given;
		card_sleep.given = false;
		card_sleep.slowest_us = MAX(card_sleep.slowest_us, (uint32_t)us);
	} else if (!card_sleep.failed) {
		card_sleep.failed = true;
		card_sleep.votes++;             /* (never taken back) */
	} else {
		state = MHI_M0;                 /* (said once) */
	}
	lck_spin_unlock(&sleep_lock);
	if (state != MHI_M0) {
		printf("pcie: the card does not wake (MHI state %u after %llu us): it is kept awake from here on\n", state, us);
	}
}

void
mhi_pcie_rest(void)
{
	card_unvote();
}

/* The card changed its state by itself; from step 8's thread, up to IPCR_QUIET_MS after it did. */
static void
card_state(uint32_t state)
{
	lck_spin_lock(&sleep_lock);
	if (state == MHI_M1 && card_sleep.votes == 0 && MHI_STATE(rd(bar + MHI_STATUS)) == MHI_M1) {
		card_sleep.given = true;
		card_sleep.sleeps++;
		wr(bar + MHI_CONTROL, (rd(bar + MHI_CONTROL) & ~0xff00u) | MHI_M2 << 8);
	} else if (state == MHI_M1) {
		card_sleep.late++;              /* (awake again meanwhile, or about to be: it will ask anew) */
	} else if (state == MHI_M0 && MHI_STATE(rd(bar + MHI_STATUS)) == MHI_M0) {
		card_sleep.given = false;
	}
	lck_spin_unlock(&sleep_lock);
}

static LCK_MTX_DECLARE(sleep_change, &sleep_lock_group);

/* qcom,pdc-ranges <130 717 12>. It only has to wake the processors: the card's own interrupt follows. */
static struct annibale_wake_pin clkreq = { .gpio = 103, .pdc = 131, .intid = 32 + 717 + 1 };

/* The firmware has just started: awake, whatever was the case with the one before it. */
void
mhi_pcie_wake(void)
{
	bool was_linked;
	uint32_t wake_reg = 0;
	bool has_wake = mhi_chdb_reg(WAKE_CHANNEL, &wake_reg);

	lck_spin_lock(&sleep_lock);
	was_linked = card_sleep.link;
	card_sleep.votes = 1;
	card_sleep.given = card_sleep.failed = card_sleep.link = false;
	wake_doorbell = has_wake ? wake_reg : 0;
	if (wake_doorbell != 0) {
		doorbell(wake_doorbell, 1);
	}
	lck_spin_unlock(&sleep_lock);
	if (was_linked) {
		annibale_wake_pin_disarm(&clkreq);
		annibale_busy(ANNIBALE_BUSY_PCIE, true);
	}
	printf("pcie: the card is asked to stay awake (%s)\n",
	    wake_doorbell != 0 ? "the wake doorbell" : "wake doorbell unavailable");
}

/* The last processor to sleep, interrupts off: whether the link can do without its clocks. The pin is a source of wakeups then. */
bool
mhi_pcie_link_may_sleep(void)
{
	if (clkreq.pin == 0 || !card_sleep.link) {
		return clkreq.pin == 0;         /* no link, or one that annibale_busy() speaks for */
	}
	annibale_wake_pin_arm(&clkreq);
	if (!annibale_wake_pin_high(&clkreq)) {
		annibale_wake_pin_disarm(&clkreq);
		return false;
	}
	if ((annibale_rpmh_sleep_mode() & ANNIBALE_DDR_SLEEP_CLKREF_GATE) != 0 && mhi_pcie_clkref_set(false)) {
		if (!annibale_wake_pin_high(&clkreq)) {
			(void)mhi_pcie_clkref_set(true);
			annibale_wake_pin_disarm(&clkreq);
			return false;
		}
		card_sleep.clkref_gated = true;
		card_sleep.clkref_gates++;
	}
	return true;
}

/* ... and the first one back, or nobody slept after all. */
void
mhi_pcie_link_woken(void)
{
	if (card_sleep.clkref_gated) {
		card_sleep.clkref_gated = false;
		(void)mhi_pcie_clkref_set(true);
	}
	annibale_wake_pin_disarm(&clkreq);
}

/* The driver's own vote, given up (the card sleeps when it has nothing to do) or taken again. */
static void
sleep_apply(void)
{
	bool yes = card_sleep.wanted && !card_sleep.off;

	if (yes && !card_sleep.link && wake_doorbell != 0) {
		if (link_sleep(true)) {
			card_sleep.link = true;
			bool wakes = annibale_wake_pin_setup(&clkreq);
			annibale_busy(ANNIBALE_BUSY_PCIE, !wakes);
			printf("pcie: the link's L1.2 is on, and the card may sleep%s\n", wakes ? ", the chip too" : "");
			mhi_pcie_rest();
		} else {
			printf("pcie: the link has no L1.2: the card is kept awake\n");
		}
	} else if (!yes && card_sleep.link) {
		annibale_busy(ANNIBALE_BUSY_PCIE, true);
		mhi_pcie_awake();
		(void)link_sleep(false);
		card_sleep.link = false;
	}
}

void
mhi_pcie_may_sleep(bool yes)
{
	uint32_t option = 1;

	(void)PE_parse_boot_argn("wifi_card_sleep", &option, sizeof(option));
	lck_mtx_lock(&sleep_change);
	card_sleep.off = option == 0;
	card_sleep.wanted = yes;
	sleep_apply();
	lck_mtx_unlock(&sleep_change);
}

/* The run ends, on the last processor (no lock may be waited for): the next one finds the card awake and its link plain. */
void
mhi_pcie_sleep_end(void)
{
	uint64_t began = mach_absolute_time(), ns = 0;

	if (card_sleep.clkref_gated) {
		card_sleep.clkref_gated = false;
		(void)mhi_pcie_clkref_set(true);
	}
	annibale_wake_pin_disarm(&clkreq);
	if (!card_sleep.link) {
		return;
	}
	if (wake_doorbell != 0 && bar != 0) {
		doorbell(wake_doorbell, 1);
		while (card_sleep.given && MHI_STATE(rd(bar + MHI_STATUS)) != MHI_M0 && ns < 50 * NSEC_PER_MSEC) {
			absolutetime_to_nanoseconds(mach_absolute_time() - began, &ns);
		}
		card_sleep.given = false;
	}
	(void)link_sleep(false);
	card_sleep.link = false;
}

static int
card_sleep_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	char text[192];
	int length = scnprintf(text, sizeof(text),
	    "link=%u asleep=%u votes=%u sleeps=%u wakes=%u late=%u slowest_us=%u failed=%u clkref_gates=%u",
	    card_sleep.link, card_sleep.given, card_sleep.votes, card_sleep.sleeps, card_sleep.wakes, card_sleep.late,
	    card_sleep.slowest_us, card_sleep.failed, card_sleep.clkref_gates);

	return SYSCTL_OUT(req, text, (size_t)length + 1);
}

static int
card_may_sleep_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	int on = !card_sleep.off, changed = 0, error = sysctl_io_number(req, on, sizeof(on), &on, &changed);

	if (error == 0 && changed) {
		lck_mtx_lock(&sleep_change);
		card_sleep.off = on == 0;
		sleep_apply();
		lck_mtx_unlock(&sleep_change);
	}
	return error;
}

SYSCTL_DECL(_kern_annibale);
SYSCTL_PROC(_kern_annibale, OID_AUTO, wifi_card_sleep, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, card_may_sleep_sysctl,
    "I", "The Wi-Fi card and its link sleep while they have nothing to do");
SYSCTL_PROC(_kern_annibale, OID_AUTO, wifi_card, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, card_sleep_sysctl, "A",
    "The Wi-Fi card's sleep: how often it slept and was woken, and who wants it awake");
