/*
 * The votes that go with the processors' sleep: part of annibale_rpmh.c.
 *
 * The RSC of the processors holds two sets of commands that nobody triggers: it sends SLEEP itself when the
 * whole complex is switched down (SS3), and WAKE when it comes back (Linux drivers/soc/qcom/rpmh-rsc.c). A vote
 * that is not in them stays as it is, and with it the memory and the rails. Slots of this DRV: 0 to 2 active,
 * 3 and 4 sleep, 5 and 6 wake.
 */
#define RSC_SLEEP_SLOT          3u
#define RSC_WAKE_SLOT           5u
#define RSC_SLEEP_SLOTS         2u              /* of each kind */
#define RSC_SLOT_COMMANDS       16u
#define RSC_SLEEP_COMMANDS      (RSC_SLEEP_SLOTS * RSC_SLOT_COMMANDS)
#define RPMH_LATE_POLLS         1000u           /* of 10 us */
#define MSGID_WRITE             (8u | (1u << 16))

/* Under annibale_rpmh_lock. The registers of this phone's RSC, version 3. */
static bool
rpmh_rsc_ready(void)
{
	if (rsc_va == 0) {
		rsc_va = ml_io_map(RSC_PHYS, RSC_SIZE);
	}
	return rsc_va != 0 && ((rpmh_rd(rsc_va) >> 16) & 0xffu) == 3u;
}

static const struct rpmh_tcs_layout rpmh_layout_v3 = { 0x20u, 0x24u, 0x28u, 0x2cu, 0x34u, 24u };

/* This kernel's last vote for ADDRESS. False: it has sent none, the firmware's holds. */
bool
annibale_rpmh_last(uint32_t address, uint32_t *value)
{
	bool found = false;

	lck_mtx_lock(&annibale_rpmh_lock);
	for (unsigned i = 0; i < RPMH_SENT && rpmh_sent[i].address != 0 && !found; i++) {
		if (rpmh_sent[i].address == address) {
			*value = rpmh_sent[i].value;
			found = true;
		}
	}
	lck_mtx_unlock(&annibale_rpmh_lock);
	return found;
}

static struct rpmh_sleep_vote {
	uint32_t address, asleep, awake;
	bool     wake_waited;
} rpmh_lasting[RSC_SLEEP_COMMANDS];
static unsigned rpmh_lasting_base_count;
static unsigned rpmh_lasting_count;
static uint32_t rpmh_lasting_at;                /* rpmh_sent_changes they were written at, + 1; 0: not yet */
static uint32_t rpmh_sleep_mode;                /* opt-in DDR sleep diagnostic bitmask (0 = safe default) */
static uint32_t rpmh_phy_ldo_addr[2];           /* optional VRM base addresses for ldof1, ldog3 */

#define RPMH_VRM_ENABLE_OFF     4u
#define RPMH_VRM_MODE_OFF       8u
#define RPMH_VRM_SLAVE_ID       4u

static bool
rpmh_sleep_write(const struct rpmh_sleep_vote *votes, unsigned count)
{
	static const unsigned slots[2] = { RSC_SLEEP_SLOT, RSC_WAKE_SLOT };
	const struct rpmh_tcs_layout *layout = &rpmh_layout_v3;
	bool ok = true;

	rpmh_lasting_at = 0;
	for (unsigned s = 0; s < 2; s++) {
		for (unsigned n = 0; n < RSC_SLEEP_SLOTS; n++) {
			rpmh_wr(rsc_va + RSC_TCS(slots[s] + n) + layout->enable, 0);
			rpmh_wr(rsc_va + RSC_TCS(slots[s] + n) + layout->wait, 0);
		}
		for (unsigned i = 0; i < count; i++) {
			uint32_t command = RSC_TCS(slots[s] + i / RSC_SLOT_COMMANDS) + layout->command +
			    i % RSC_SLOT_COMMANDS * layout->stride;
			uint32_t msgid = (s == 0 || !votes[i].wake_waited) ? MSGID_WRITE : MSGID_WRITE_WAITED;

			rpmh_wr(rsc_va + command, msgid);
			rpmh_wr(rsc_va + command + 4u, votes[i].address);
			rpmh_wr(rsc_va + command + 8u, s == 0 ? votes[i].asleep : votes[i].awake);
			ok = ok && rpmh_rd(rsc_va + command + 4u) == votes[i].address;
		}
	}
	for (unsigned s = 0; s < 2 && ok; s++) {
		for (unsigned n = 0; n * RSC_SLOT_COMMANDS < count; n++) {
			rpmh_wr(rsc_va + RSC_TCS(slots[s] + n) + layout->enable,
			    (1u << MIN(count - n * RSC_SLOT_COMMANDS, RSC_SLOT_COMMANDS)) - 1u);
		}
	}
	return ok;
}

/*
 * What the processors' unit asks for while the chip sleeps, and when it is back: this kernel's last vote then, or for a
 * resource it leaves to the boot firmware the one here. The rails rest at retention (the USB controller's registers
 * do not outlive less, and the vendor's phone does the same with a cable in); MXC feeds nothing that remembers. The
 * order is the vendor's. BCM words: commit, valid, [27:14] average, [13:0] peak.
 *
 * The memory stays awake (MC0, SH0), and the crystal with it. The vendor lets both go, and so did this kernel; but
 * with the Wi-Fi card's link up, the memory's way into low power hangs now and then, and the AOP resets the phone.
 * The cause is not known (docs/analysis/2026-12-23-soc-sleep-standby.md, section 10.14).
 */
#define BCM_GONE                0x40000000u
#define BCM_ON                  0x60000001u
#define BCM_LEAST               0x60004001u
static const struct {
	const char *name;
	uint32_t asleep, awake;
} rpmh_lasting_names[] = {
	{ "cx.lvl", 1, 3 }, { "mx.lvl", 1, 3 }, { "mmcx.lvl", 1, 5 }, { "mxc.lvl", 0, 5 },
	{ "MC0", BCM_LEAST, BCM_LEAST }, { "SH0", BCM_LEAST, BCM_LEAST }, { "SH1", BCM_GONE, BCM_ON },
	{ "SN0", BCM_GONE, 0x60004001 }, { "CN0", BCM_GONE, BCM_ON }, { "MC4", 0x60000000, BCM_ON }, { "SH5", 0x60000000, BCM_ON },
	{ "QUP0", BCM_GONE, BCM_ON }, { "QUP1", BCM_GONE, BCM_ON }, { "QUP2", BCM_GONE, BCM_ON }, { "CN1", BCM_GONE, BCM_ON },
	{ "SN4", BCM_GONE, 0x60004001 },        /* (the PCIe devices' way to the memory) */
	{ "IP0", BCM_GONE, BCM_GONE },          /* (a clock; the modem has a vote of its own) */
};
static unsigned rpmh_mc0_idx = RSC_SLEEP_COMMANDS;
static unsigned rpmh_sh0_idx = RSC_SLEEP_COMMANDS;
static unsigned rpmh_sn4_idx = RSC_SLEEP_COMMANDS;
_Static_assert(sizeof(rpmh_lasting_names) / sizeof(rpmh_lasting_names[0]) + 4u <= RSC_SLEEP_COMMANDS,
    "the slots hold base votes plus optional PHY LDO votes");

/* Also ends votes of the boot firmware that nothing needs: Linux drops them once its drivers are there (sync_state). */
bool
annibale_rpmh_sleep_start(void)
{
	static const char *const leftovers[] = {
		"CE0", "LP0", "UBW0", "ALC", "CO0", "SH2", "SH3", "SH4", "MC1", "MC2", "MC3", "MM1", "SN1", "SN3", "SN5",
	};
	static const char *const phy_ldos[2] = { "ldof1", "ldog3" };
	unsigned count = sizeof(rpmh_lasting_names) / sizeof(rpmh_lasting_names[0]);

	rpmh_mc0_idx = rpmh_sh0_idx = rpmh_sn4_idx = RSC_SLEEP_COMMANDS;
	for (unsigned i = 0; i < count; i++) {
		rpmh_lasting[i].address = annibale_cmd_db_lookup(rpmh_lasting_names[i].name, NULL, NULL);
		rpmh_lasting[i].asleep = rpmh_lasting_names[i].asleep;
		rpmh_lasting[i].wake_waited = true;
		if (strcmp(rpmh_lasting_names[i].name, "MC0") == 0) {
			rpmh_mc0_idx = i;
		} else if (strcmp(rpmh_lasting_names[i].name, "SH0") == 0) {
			rpmh_sh0_idx = i;
		} else if (strcmp(rpmh_lasting_names[i].name, "SN4") == 0) {
			rpmh_sn4_idx = i;
		}
		if (rpmh_lasting[i].address == 0) {
			printf("rpmh: no resource %s: the chip does not sleep as a whole\n", rpmh_lasting_names[i].name);
			return false;
		}
	}
	for (unsigned i = 0; i < 2; i++) {
		uint32_t addr = annibale_cmd_db_lookup(phy_ldos[i], NULL, NULL);
		rpmh_phy_ldo_addr[i] = ((addr >> 16) & 0xfu) == RPMH_VRM_SLAVE_ID ? addr : 0u;
	}
	for (unsigned i = 0; i < sizeof(leftovers) / sizeof(leftovers[0]); i++) {
		(void)annibale_rpmh_bcm_vote(leftovers[i], 0, 0);
	}
	(void)annibale_rpmh_arc_vote("xo.lvl", 0);
	rpmh_lasting_base_count = count;
	rpmh_lasting_count = count;
	return true;
}

uint32_t
annibale_rpmh_sleep_mode(void)
{
	return __atomic_load_n(&rpmh_sleep_mode, __ATOMIC_RELAXED);
}

bool
annibale_rpmh_set_sleep_mode(uint32_t mode)
{
	if ((mode & ~ANNIBALE_DDR_SLEEP_MASK) != 0) {
		return false;
	}
	lck_mtx_lock(&annibale_rpmh_lock);
	if ((mode & ANNIBALE_DDR_SLEEP_PHY_LDO) != 0 &&
	    (rpmh_phy_ldo_addr[0] == 0 || rpmh_phy_ldo_addr[1] == 0)) {
		lck_mtx_unlock(&annibale_rpmh_lock);
		return false;
	}
	__atomic_store_n(&rpmh_sleep_mode, mode, __ATOMIC_RELEASE);
	rpmh_sent_changes++;
	lck_mtx_unlock(&annibale_rpmh_lock);
	return true;
}

/* Under interrupts-off sleep preparation: find the kernel's last active vote, or return fallback. */
static uint32_t
rpmh_sleep_last_or(uint32_t address, uint32_t fallback)
{
	for (unsigned j = 0; j < RPMH_SENT && rpmh_sent[j].address != 0; j++) {
		if (rpmh_sent[j].address == address) {
			return rpmh_sent[j].value;
		}
	}
	return fallback;
}

/* The last processor to sleep, interrupts off. No other runs, so nothing here needs a lock; a request may be on its way. */
bool
annibale_rpmh_sleep_ready(void)
{
	if (rsc_va == 0 || rpmh_lasting_base_count == 0) {
		return false;
	}
	for (unsigned slot = 0; slot < RSC_ACTIVE_SLOTS; slot++) {
		if (rpmh_inflight[slot].count != 0) {
			return false;
		}
	}
	if (rpmh_lasting_at == rpmh_sent_changes + 1u) {
		return true;
	}
	uint32_t mode = __atomic_load_n(&rpmh_sleep_mode, __ATOMIC_ACQUIRE);
	unsigned count = rpmh_lasting_base_count;
	for (unsigned i = 0; i < rpmh_lasting_base_count; i++) {
		rpmh_lasting[i].asleep = rpmh_lasting_names[i].asleep;
		rpmh_lasting[i].awake = rpmh_sleep_last_or(rpmh_lasting[i].address, rpmh_lasting_names[i].awake);
		rpmh_lasting[i].wake_waited = true;
	}
	if ((mode & ANNIBALE_DDR_SLEEP_MC_SH_DROP) != 0) {
		if (rpmh_mc0_idx < rpmh_lasting_base_count) {
			rpmh_lasting[rpmh_mc0_idx].asleep = BCM_GONE;
		}
		if (rpmh_sh0_idx < rpmh_lasting_base_count) {
			rpmh_lasting[rpmh_sh0_idx].asleep = 0u;
			rpmh_lasting[rpmh_sh0_idx].wake_waited = false;
		}
	}
	if ((mode & ANNIBALE_DDR_SLEEP_KEEP_SN4) != 0 && rpmh_sn4_idx < rpmh_lasting_base_count) {
		rpmh_lasting[rpmh_sn4_idx].asleep = rpmh_lasting[rpmh_sn4_idx].awake;
	}
	if ((mode & ANNIBALE_DDR_SLEEP_PHY_LDO) != 0) {
		/* Match stock APPS SLEEP/WAKE TCS order (2026-12-23 §3.3): VRM MODE (+8) before ENABLE (+4). */
		for (unsigned i = 0; i < 2 && count + 2u <= RSC_SLEEP_COMMANDS; i++) {
			uint32_t base = rpmh_phy_ldo_addr[i];
			if (base == 0) {
				continue;
			}
			rpmh_lasting[count++] = (struct rpmh_sleep_vote){
				.address = base + RPMH_VRM_MODE_OFF,
				.asleep = ANNIBALE_RPMH_MODE_LPM,
				.awake = rpmh_sleep_last_or(base + RPMH_VRM_MODE_OFF, ANNIBALE_RPMH_MODE_HPM),
				.wake_waited = true,
			};
			rpmh_lasting[count++] = (struct rpmh_sleep_vote){
				.address = base + RPMH_VRM_ENABLE_OFF,
				.asleep = 0u,
				.awake = rpmh_sleep_last_or(base + RPMH_VRM_ENABLE_OFF, 1u),
				.wake_waited = true,
			};
		}
	}
	rpmh_lasting_count = count;
	if (!rpmh_sleep_write(rpmh_lasting, rpmh_lasting_count)) {
		return false;
	}
	rpmh_lasting_at = rpmh_sent_changes + 1u;
	return true;
}

/*
 * COUNT commands with every other processor stopped, at the kernel's end or in a panic: no locks (a stopped one may
 * hold them) and no sleeping. An active slot that is in nobody's hands is found by its registers.
 */
bool
annibale_rpmh_send_late(const uint32_t *addresses, const uint32_t *values, unsigned count)
{
	const struct rpmh_tcs_layout *layout = &rpmh_layout_v3;

	if (count == 0 || count > RSC_MAX_COMMANDS || !rpmh_rsc_ready()) {
		return false;
	}
	for (unsigned slot = 0; slot < RSC_ACTIVE_SLOTS; slot++) {
		uint32_t base = RSC_TCS(slot), bit = 1u << slot;
		uint32_t control = rpmh_rd(rsc_va + base + layout->control) & ~(TCS_TRIGGER | TCS_ACTIVE_MODE);

		if (rpmh_rd(rsc_va + base + layout->status) != 1 || rpmh_rd(rsc_va + base + layout->enable) != 0) {
			continue;
		}
		rpmh_wr(rsc_va + RSC_IRQ_CLEAR, bit);
		rpmh_wr(rsc_va + base + layout->control, control);
		for (unsigned i = 0; i < count; i++) {
			uint32_t command = base + layout->command + i * layout->stride;

			rpmh_wr(rsc_va + command, MSGID_WRITE_WAITED);
			rpmh_wr(rsc_va + command + 4u, addresses[i]);
			rpmh_wr(rsc_va + command + 8u, values[i]);
		}
		rpmh_wr(rsc_va + base + layout->wait, (1u << count) - 1u);
		rpmh_wr(rsc_va + base + layout->enable, (1u << count) - 1u);
		rpmh_wr(rsc_va + RSC_IRQ_ENABLE, rpmh_rd(rsc_va + RSC_IRQ_ENABLE) | bit);
		rpmh_wr(rsc_va + base + layout->control, control | TCS_ACTIVE_MODE);
		rpmh_wr(rsc_va + base + layout->control, control | TCS_ACTIVE_MODE | TCS_TRIGGER);
		for (unsigned poll = 0; poll < RPMH_LATE_POLLS; poll++) {
			if ((rpmh_rd(rsc_va + RSC_IRQ_STATUS) & bit) != 0) {
				rpmh_wr(rsc_va + base + layout->control, control);
				rpmh_wr(rsc_va + base + layout->enable, 0);
				rpmh_wr(rsc_va + RSC_IRQ_CLEAR, bit);
				return true;
			}
			delay(10);
		}
		return false;
	}
	return false;
}
