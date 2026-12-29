/*
 * The Apps processors' share in the clock of the SM8750's memory (annibale). DDR and the system cache
 * (LLCC) run at the highest rate any requester asks RPMh for: the GPU's GMU asks for its own work, the
 * modem for its, the UFS host for its. The processors ask through the kernel -- on the phone's Android
 * qcom,memlat and qcom,bwmon4 in front of qcom,dcvs -- and nobody did that here, so whenever the others
 * let go, the processors were left with the slowest memory.
 *
 * Rates are the phone's own device tree's: ddr-freq-table, and qcom,llcc-ddr-vote's secondary map for
 * the LLCC rate that goes with each. A DDR request is MASTER_LLCC -> SLAVE_EBI1 (BCM MC0, 4 bytes a
 * clock), an LLCC request MASTER_APPSS_PROC -> SLAVE_LLCC (BCM SH0, 16 bytes a clock).
 *
 * What the memory did run at: the AOP keeps, per clock plan, how often it was entered and for how long
 * in its message RAM (Linux drivers/soc/qcom/qcom_stats.c, "ddr_stats"); the durations are written out
 * when it is told to ({class: ddr, action: freqsync}).
 */
#include <kern/locks.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>
#include <sys/annibale_ddr.h>
#include <sys/annibale_rpmh.h>
#include <sys/param.h>
#include <sys/sysctl.h>
#include <sys/systm.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern bool annibale_aoss_send_msg(const char *msg);

SYSCTL_DECL(_kern_annibale);

#define DDR_BUS_BYTES           4u
#define LLCC_BUS_BYTES          16u
/* SM8750 sun.c bcm_acv.perf_mode_mask (0x2, HLOS DCVS_DDRQOS in dcvs_icc.c), carried in vote_y by bcm-voter.c. */
#define DDR_ACV_HLOS_MASK       0x2u

static const struct {
	uint32_t ddr_khz, llcc_khz;
} ddr_rates[] = {
	{ 547000, 350000 }, { 1353000, 350000 }, { 1555000, 533000 }, { 1708000, 533000 }, { 2092000, 600000 },
	{ 2736000, 600000 }, { 3187000, 806000 }, { 3686000, 933000 }, { 4224000, 1066000 }, { 4761000, 1211000 },
};
#define DDR_RATES               (sizeof(ddr_rates) / sizeof(ddr_rates[0]))

static LCK_GRP_DECLARE(ddr_lck_grp, "annibale-ddr");
static LCK_MTX_DECLARE(ddr_lock, &ddr_lck_grp);
static uint32_t ddr_asked_mhz;          /* the rate RPMh has of us; 0: none */
static uint32_t ddr_requests, ddr_refused;
static int ddr_acv_mode = -1;           /* opt-in boot-arg ddr_acv=1; default 0 leaves ACV untouched */
static uint32_t ddr_acv_voted, ddr_acv_requests, ddr_acv_refused;

/* Caller holds ddr_lock. */
static bool
ddr_acv_enabled_locked(void)
{
	if (ddr_acv_mode < 0) {
		uint32_t wanted = 0;

		ddr_acv_mode = (PE_parse_boot_argn("ddr_acv", &wanted, sizeof(wanted)) && wanted == 1u) ? 1 : 0;
	}
	return ddr_acv_mode != 0;
}

/* The processors want DDR at MHZ or faster from now on (0: no wish). Sleeps for the RPMh's answer. */
bool
annibale_ddr_request(uint32_t mhz)
{
	uint32_t ddr = 0, llcc = 0, want_mhz, want_acv;
	bool ok = true;

	for (unsigned i = 0; mhz != 0 && i < DDR_RATES; i++) {
		ddr = ddr_rates[i].ddr_khz;
		llcc = ddr_rates[i].llcc_khz;
		if (ddr >= mhz * 1000u) {
			break;
		}
	}
	want_mhz = ddr / 1000u;
	lck_mtx_lock(&ddr_lock);
	want_acv = (ddr_acv_enabled_locked() && want_mhz != 0u) ? DDR_ACV_HLOS_MASK : 0u;
	if (want_mhz != ddr_asked_mhz) {
		uint32_t mc0 = annibale_rpmh_bcm_kbps("MC0", (uint64_t) ddr * DDR_BUS_BYTES, DDR_BUS_BYTES);
		uint32_t sh0 = annibale_rpmh_bcm_kbps("SH0", (uint64_t) llcc * LLCC_BUS_BYTES, LLCC_BUS_BYTES);

		ok = annibale_rpmh_bcm_request(ANNIBALE_RPMH_CLIENT_APPS, "SH0", 0, sh0, true) &&
		    annibale_rpmh_bcm_request(ANNIBALE_RPMH_CLIENT_APPS, "MC0", 0, mc0, true);
		if (ok) {
			ddr_asked_mhz = want_mhz;
			ddr_requests++;
		} else {
			ddr_refused++;
		}
	}
	/* Withdraw ACV even if SH0/MC0 withdraw failed so idle/sleep never retains an ACV vote;
	 * acquire ACV only when SH0/MC0 are active. */
	if (want_acv != ddr_acv_voted && (want_acv == 0u || (ok && ddr_asked_mhz != 0u))) {
		if (annibale_rpmh_bcm_request(ANNIBALE_RPMH_CLIENT_APPS, "ACV", 0u, want_acv, false)) {
			ddr_acv_voted = want_acv;
			ddr_acv_requests++;
		} else {
			ddr_acv_refused++;
			ok = false;
		}
	}
	lck_mtx_unlock(&ddr_lock);
	return ok;
}

/* The AOP's statistics: qcom,rpmh-stats-v4 at 0xc3f0000; "ddr stats" start at the magic word. */
#define RPMH_STATS_PHYS         0x0c3f0000UL
#define RPMH_STATS_SIZE         0x400u
#define DDR_STATS_MAGIC         0xa1157a75u
#define DDR_STATS_MODES         20u
#define DDR_STATS_ENTRY_WORDS   4u              /* name, count, duration (two words) */

static vm_offset_t rpmh_stats;

static uint32_t
stats_word(uint32_t offset)
{
	return *(volatile uint32_t *) (rpmh_stats + offset);
}

/*
 * kern.annibale.soc_sleep: how often and how long the chip as a whole slept since boot, by the AOP: "aosd" with its
 * crystal off, "cxsd" with the CX rail down, "ddr" with the memory in self-refresh (Linux qcom_stats.c, rpmh_data).
 */
#define SOC_SLEEP_AT            0x48u
#define SOC_SLEEP_RECORDS       3u
#define SOC_SLEEP_RECORD        32u     /* name, count, entered, left, total (the last three two words each) */

/* AOP crystal-off ("aosd") residency and entry count since boot. */
void
annibale_soc_sleep_aosd(uint64_t *ms_out, uint32_t *entries_out)
{
	uint64_t ticks = 0;
	uint32_t count = 0;

	lck_mtx_lock(&ddr_lock);
	if (rpmh_stats == 0) {
		rpmh_stats = ml_io_map(RPMH_STATS_PHYS, RPMH_STATS_SIZE);
	}
	if (rpmh_stats != 0) {
		count = stats_word(SOC_SLEEP_AT + 4u);
		ticks = stats_word(SOC_SLEEP_AT + 24u) | (uint64_t) stats_word(SOC_SLEEP_AT + 28u) << 32;
	}
	lck_mtx_unlock(&ddr_lock);
	if (ms_out != NULL) {
		*ms_out = ticks / 19200u;
	}
	if (entries_out != NULL) {
		*entries_out = count;
	}
}

/* How long the chip has slept with its crystal off since boot. */
uint64_t
annibale_soc_slept_ms(void)
{
	uint64_t ms = 0;

	annibale_soc_sleep_aosd(&ms, NULL);
	return ms;
}

static int
soc_sleep_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	char text[160] = "";
	size_t length = 0;

	lck_mtx_lock(&ddr_lock);
	if (rpmh_stats == 0) {
		rpmh_stats = ml_io_map(RPMH_STATS_PHYS, RPMH_STATS_SIZE);
	}
	for (unsigned i = 0; rpmh_stats != 0 && i < SOC_SLEEP_RECORDS; i++) {
		uint32_t at = SOC_SLEEP_AT + i * SOC_SLEEP_RECORD, name = stats_word(at);
		uint64_t sleep_ticks = stats_word(at + 24u) | (uint64_t) stats_word(at + 28u) << 32;

		length += (size_t) scnprintf(text + length, sizeof(text) - length, "%s%c%c%c%c=%u/%llums", i != 0 ? " " : "",
		    name & 0x7fu, name >> 8 & 0x7fu, name >> 16 & 0x7fu, name >> 24 & 0x7fu, stats_word(at + 4u), sleep_ticks / 19200u);
	}
	lck_mtx_unlock(&ddr_lock);
	return SYSCTL_OUT(req, text, length + 1);
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, soc_sleep, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, soc_sleep_sysctl, "A",
    "Times and time the chip slept since boot, from the AOP");

static int
ddr_stats_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	char text[1024];
	size_t length;
	uint32_t at, modes;
	bool synced = annibale_aoss_send_msg("{class: ddr, action: freqsync}");

	lck_mtx_lock(&ddr_lock);
	if (rpmh_stats == 0) {
		rpmh_stats = ml_io_map(RPMH_STATS_PHYS, RPMH_STATS_SIZE);
	}
	for (at = 0; rpmh_stats != 0 && at + 8u <= RPMH_STATS_SIZE && stats_word(at) != DDR_STATS_MAGIC; at += 4u) {
	}
	if (rpmh_stats == 0 || at + 8u > RPMH_STATS_SIZE) {
		lck_mtx_unlock(&ddr_lock);
		return ENOENT;
	}
	modes = MIN(MIN(stats_word(at + 4u), DDR_STATS_MODES), (RPMH_STATS_SIZE - at - 8u) / (4u * DDR_STATS_ENTRY_WORDS));
	length = (size_t) scnprintf(text, sizeof(text), "asked=%u requests=%u refused=%u synced=%u", ddr_asked_mhz,
	    ddr_requests, ddr_refused, synced);
	if (ddr_acv_enabled_locked()) {
		length += (size_t) scnprintf(text + length, sizeof(text) - length, " acv=%#x/%u/%u",
		    ddr_acv_voted, ddr_acv_requests, ddr_acv_refused);
	}
	for (unsigned i = 0; i < modes; i++) {
		uint32_t entry = at + 8u + i * 4u * DDR_STATS_ENTRY_WORDS;
		uint32_t name = stats_word(entry), count = stats_word(entry + 4u);
		uint64_t ticks = stats_word(entry + 8u) | (uint64_t) stats_word(entry + 12u) << 32;
		bool rate = ((name >> 8) & 0xffu) == 1u;

		if (count != 0) {
			length += (size_t) scnprintf(text + length, sizeof(text) - length, rate ? " %uMHz=%u/%llums" : " lpm%x=%u/%llums",
			    rate ? name >> 16 : name & 0xffu, count, ticks / 19200u);
		}
	}
	lck_mtx_unlock(&ddr_lock);
	return SYSCTL_OUT(req, text, length + 1);
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, ddr_stats, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
    ddr_stats_sysctl, "A", "Times entered and time spent at each memory clock since boot, from the AOP");

/*
 * Read-only snapshot of APPS RSC DRV2 (0x16520000) SLEEP (TCS 3..4) and WAKE (TCS 5..6)
 * command slots for diagnosing chip sleep and DDR low-power BCM/ARC votes.
 */
#define DDR_RSC_DRV2_PHYS       0x16520000UL
#define DDR_RSC_DRV2_SIZE       0x00010000UL
#define DDR_RSC_TCS_BASE        0x0d00u
#define DDR_RSC_TCS(n)          (DDR_RSC_TCS_BASE + 0x2a0u * (n))
#define DDR_RSC_TCS_ENABLE      0x2cu
#define DDR_RSC_TCS_CMD_BASE    0x34u
#define DDR_RSC_TCS_CMD_STRIDE  24u
#define DDR_RSC_SLEEP_TCS_FIRST 3u
#define DDR_RSC_WAKE_TCS_LAST   6u
#define DDR_RSC_SLOT_CMDS       16u

static vm_offset_t ddr_rsc_va;

static const char *const ddr_rpmh_known_names[] = {
	"cx.lvl", "mx.lvl", "mmcx.lvl", "mxc.lvl", "xo.lvl",
	"MC0", "MC4", "SH0", "SH1", "SH5", "SN0", "SN2", "SN4",
	"CN0", "CN1", "QUP0", "QUP1", "QUP2", "IP0", "ACV", "MM0", "MM1",
	"ldof1", "ldog3",
};
static uint32_t ddr_rpmh_known_addrs[sizeof(ddr_rpmh_known_names) / sizeof(ddr_rpmh_known_names[0])];
static bool ddr_rpmh_names_resolved;

/* Caller holds ddr_lock. Resolves known CMD_DB addresses once before TCS readback. */
static void
ddr_rpmh_resolve_names_locked(void)
{
	if (ddr_rpmh_names_resolved) {
		return;
	}
	for (unsigned i = 0; i < sizeof(ddr_rpmh_known_names) / sizeof(ddr_rpmh_known_names[0]); i++) {
		ddr_rpmh_known_addrs[i] = annibale_cmd_db_lookup(ddr_rpmh_known_names[i], NULL, NULL);
	}
	ddr_rpmh_names_resolved = true;
}

static const char *
ddr_rpmh_resource_name(uint32_t addr, char fallback[16])
{
	for (unsigned i = 0; i < sizeof(ddr_rpmh_known_names) / sizeof(ddr_rpmh_known_names[0]); i++) {
		uint32_t base = ddr_rpmh_known_addrs[i];
		if (base == 0) {
			continue;
		}
		if (base == addr) {
			return ddr_rpmh_known_names[i];
		}
		if (((base >> 16) & 0xfu) == 4u && (addr & ~0xfu) == base) {
			uint32_t off = addr - base;
			const char *suffix = off == 4u ? "en" : (off == 8u ? "mode" : NULL);
			if (suffix != NULL) {
				snprintf(fallback, 16, "%s.%s", ddr_rpmh_known_names[i], suffix);
			} else {
				snprintf(fallback, 16, "%s+%#x", ddr_rpmh_known_names[i], off);
			}
			return fallback;
		}
	}
	snprintf(fallback, 16, "%#x", addr);
	return fallback;
}

static int
rpmh_sleep_tcs_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2,
    struct sysctl_req *req)
{
	char text[1536];
	size_t length = 0;

	lck_mtx_lock(&ddr_lock);
	if (ddr_rsc_va == 0) {
		ddr_rsc_va = ml_io_map(DDR_RSC_DRV2_PHYS, DDR_RSC_DRV2_SIZE);
	}
	vm_offset_t rsc = ddr_rsc_va;
	if (rsc != 0) {
		ddr_rpmh_resolve_names_locked();
	}
	lck_mtx_unlock(&ddr_lock);
	if (rsc == 0) {
		return ENXIO;
	}

	uint32_t enabled[4] = { 0 };
	uint32_t cmd_addr[4][DDR_RSC_SLOT_CMDS];
	uint32_t cmd_val[4][DDR_RSC_SLOT_CMDS];

	annibale_rpmh_tcs_lock();
	for (unsigned s = DDR_RSC_SLEEP_TCS_FIRST; s <= DDR_RSC_WAKE_TCS_LAST; s++) {
		unsigned idx = s - DDR_RSC_SLEEP_TCS_FIRST;
		uint32_t base = DDR_RSC_TCS(s);
		enabled[idx] = *(volatile uint32_t *)(rsc + base + DDR_RSC_TCS_ENABLE);
		for (unsigned c = 0; c < DDR_RSC_SLOT_CMDS; c++) {
			if ((enabled[idx] & (1u << c)) == 0) {
				continue;
			}
			uint32_t off = base + DDR_RSC_TCS_CMD_BASE + c * DDR_RSC_TCS_CMD_STRIDE;
			cmd_addr[idx][c] = *(volatile uint32_t *)(rsc + off + 4u);
			cmd_val[idx][c] = *(volatile uint32_t *)(rsc + off + 8u);
		}
	}
	annibale_rpmh_tcs_unlock();

	for (unsigned idx = 0; idx < 4; idx++) {
		unsigned s = DDR_RSC_SLEEP_TCS_FIRST + idx;
		const char *kind = s < 5u ? "sleep" : "wake";
		length += (size_t)scnprintf(text + length, sizeof(text) - length, "%s%s[%u]=%#x",
		    idx != 0 ? "\n" : "", kind, s, enabled[idx]);
		for (unsigned c = 0; c < DDR_RSC_SLOT_CMDS; c++) {
			if ((enabled[idx] & (1u << c)) == 0) {
				continue;
			}
			char fallback[16];
			const char *name = ddr_rpmh_resource_name(cmd_addr[idx][c], fallback);
			length += (size_t)scnprintf(text + length, sizeof(text) - length, " %s:%#x",
			    name, cmd_val[idx][c]);
		}
	}
	return SYSCTL_OUT(req, text, length + 1);
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, rpmh_sleep_tcs, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
    rpmh_sleep_tcs_sysctl, "A", "Read-only APPS DRV2 SLEEP and WAKE TCS commands for chip sleep diagnostics");

static int
ddr_sleep_mode_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2,
    struct sysctl_req *req)
{
	uint32_t mode = annibale_rpmh_sleep_mode();
	int changed = 0;
	int error = sysctl_io_number(req, mode, sizeof(mode), &mode, &changed);

	if (error != 0 || !changed) {
		return error;
	}
	return annibale_rpmh_set_sleep_mode(mode) ? 0 : EINVAL;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, ddr_sleep_mode, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
    ddr_sleep_mode_sysctl, "IU",
    "Opt-in DDR sleep diagnostic bitmask: 0 safe, 1 MC0/SH0 drop, 2 ldof1/ldog3 LPM, 4 keep SN4, 8 gate PCIe clkref");
