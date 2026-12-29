/*
 * The vibration motor of the REDMI K90 (annibale, SM8750 "sun"): a linear resonant actuator driven by
 * the haptics block of the PMIC -- TI/Qualcomm's "hv-haptics" (HAP), not a chip on I2C. It is reached over SPMI through the version 7 register layout of the
 * arbiter, which Linux reads in drivers/spmi/spmi-pmic-arb.c and which nothing here had spoken to yet.
 *
 * Everything belonging to this phone is from its own device tree (the merged DT of docs/analysis,
 * node qcom,hv-haptics@f000) and from the vendor driver, qcom-hv-haptics.c (mainline never took it):
 * first that of a phone of this same platform, kernel_oneplus_sm8750 branch "sixteen", then
 * Xiaomi's own for this phone, MiCode Xiaomi_Kernel_OpenSource branch annibale-w-oss. The block
 * answers there as HAP530_HV (revision 5). Only the sequences these uses need are distilled here --
 * open-loop: no closed-loop calibration, no interrupts (polled):
 *
 *   SPMI       the arbiter of the first bus, spmi@c42d000: core@c400000 (its version, and which
 *              peripheral each channel is, from 0x2000), cnfg@c42d000 (who owns each channel),
 *              chnls@c500000 (write channels, 0x1000 each), obsrvr@c440000 (read channels: ours, the
 *              application processor's, system 0, at 0x8000 + 0x20 per channel). The haptics block
 *              answers as three SPMI peripherals of the PMIH010X at slave 7: 0x7f0 the driver
 *              (HAP), 0x7f1 its pattern engine, 0x7f2 its boost regulator -- the device tree's
 *              qcom,hv-haptics@f000, under qcom,pmih010x@7, with reg <0xf000 0xf100 0xf200>.
 *   the motor  5714 us as the device tree says (lra-period-us 0x1652: its period, open-loop written
 *              to the driver in steps of 5 us); 1300 mV (vmax-mv) in steps of 50 mV; the brake
 *              pattern ff 3f 1f over eight steps (qcom,brake-pattern), closed-loop brake mode 1,
 *              sine-shaped brake and drive waveforms (both sig-shape 1), sine gain 0.
 *   the motor for iOS (hv_haptic=4)  what iOS plays on its "Actuator" device -- the drive waveform
 *              of an iPhone's Taptic Engine, rendered by the 'vzzz' device's actuator_general chain --
 *              is written by the HAL plug-in (userland/src/services/audio_plugin_actuator.inc) to
 *              /dev/annibale-haptic as 48 kHz samples of one channel. One strength a period of the
 *              motor -- the waveform's steepest step, which weighs its carrier against the motor's
 *              f0 -- is played on the driver's own sine at the motor's period as a DIRECT_PLAY
 *              amplitude, the way the vendor plays its effects and constant vibration
 *              (annibale_haptic_stream.inc says why and how), with the device tree's brake after
 *              each burst. A burst past six periods whose carrier is under 160 Hz is driven at
 *              that carrier for the rest of it, at most 1.5 times the motor's period, and the
 *              motor's period comes back after its brake. VMAX is haptic_vmax_mv (the device
 *              tree's wf-vmax-mv, 3600 mV, by default; at most its custom_vmax_mv, 8300 mV), a
 *              strength of 1: full scale for a burst's first six periods, then held to vmax-mv on
 *              the resonance and to wf-vmax-mv at a carrier.
 *
 * hv_haptic=N picks how far it goes, 4 when no boot-arg says (the POCO X5 Pro motor's `haptic=1..5' is its own):
 *
 *   hv_haptic=1  a look, reading only: the arbiter's table, the three SPMI peripherals' revisions,
 *                the driver's fault and status registers as Android's driver leaves them.
 *   hv_haptic=2  ... the driver module enabled and configured (faults cleared, VMAX and its
 *                headroom, the motor's period, brake, waveforms, auto resonance off), every write
 *                read back; nothing played.
 *   hv_haptic=3  ... and one short direct drive for 30 ms at haptic_amp=N of 255 (0x60 by default):
 *                a blind test run says through the fault register whether the motor moved.
 *   hv_haptic=4  ... and the motor for iOS until the run ends: /dev/annibale-haptic, iOS's waveform's
 *                strength at haptic_vmax_mv=N (1300..8300 mV, 3600 by default).
 *
 * Limits, whatever asks: a fault the driver reports that clearing does not clear (short circuit,
 * auto resonance error, the high-power rail not ready), a write that does not read back, a channel
 * nobody owns for us, and the driver module is disabled and nothing more is done for the rest of the
 * run; no vibration longer than HAPTIC_MAX_MS, after which the motor rests for as long; VMAX never
 * above the device tree's custom_vmax_mv, and no drive above its vmax-mv beyond TRANSIENT_US of a
 * burst on the resonance (above wf-vmax-mv at a carrier). FAULT_CLR, a command register, is the
 * write that cannot be read back. At the run's end (and on a panic's way out) the driver module is
 * disabled. Nothing is written to the PMIC but this block's registers.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <miscfs/devfs/devfs.h>
#include <sys/conf.h>
#include <sys/annibale_audio.h>
#include <sys/annibale_input.h>
#include <sys/annibale_rest.h>
#include <sys/sysctl.h>
#include <sys/systm.h>
#include <sys/uio.h>

/* the constants: this phone's device tree and the vendor driver, distilled; data only */
#include "annibale_haptic_data.h"

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern kern_return_t thread_terminate(thread_t thread);
extern void loader_log_putc(char c);
extern void loader_log_line(const char *line);
extern bool disable_serial_output;
extern bool disable_kprintf_output;

static vm_offset_t arb_core, arb_cnfg, arb_obsrvr;
static int level;
static uint32_t amplitude = 0x60;                       /* level 3's DIRECT_PLAY, of 255 at vmax-mv */
static uint32_t vmax_ios_mv = WF_VMAX_MV;              /* level 4's VMAX: DIRECT_PLAY's 255 */
static bool configured, playing, broken, leaving;
static bool written;                            /* something was written: the way out disables the module, configured or not */
static uint32_t haptic_boost_en = 1u;           /* Wave-64: 1=boost crisp/transient taps, 0=bypass */
static uint32_t haptic_sharpness_mode = 1u;     /* Wave-64: 1=sharpness-aware, 0=legacy */
static uint32_t haptic_gain_scale_pct = 100u;   /* Wave-64: 50..100% intensity scale */
static uint32_t haptic_last_sharp_hz, haptic_last_shape;

/* every line to the loader's log as well (and to the console when that may be written) */
static int say(const char *format, ...) __printflike(1, 2);

static int
say(const char *format, ...)
{
	char line[300];
	va_list list;
	int length;

	va_start(list, format);
	length = vsnprintf(line, sizeof(line), format, list);
	va_end(list);
	if (leaving || !ml_get_interrupts_enabled() ||
	    disable_serial_output || disable_kprintf_output) {
		loader_log_line(line);
	} else {
		printf("%s", line);
	}
	return length;
}

static inline uint32_t
rd(vm_offset_t address)
{
	return *(volatile uint32_t *)address;
}

static inline void
wr(vm_offset_t address, uint32_t value)
{
	*(volatile uint32_t *)address = value;
}

static void
spin_us(uint32_t us)
{
	uint64_t until;

	nanoseconds_to_absolutetime((uint64_t)us * NSEC_PER_USEC, &until);
	until += mach_absolute_time();
	while (mach_absolute_time() < until) {
	}
}

static void
wait_ms(uint32_t ms)
{
	if (leaving) {
		spin_us(ms * 1000);
	} else {
		delay_for_interval(ms, NSEC_PER_MSEC);
	}
}

static struct {
	uint16_t        ppid;                             /* slave << 8 | function: 0x7f0, 0x7f1, 0x7f2 -- slave 7 (PMIH010X #7), function 0xf0..0xf2 */
	uint16_t        apid;                             /* the channel it is reached through */
	bool            found, ours;                      /* and whether the system that may write is ours */
	vm_offset_t     channel;                          /* its write channel, mapped once known (648 to 650 on this phone) */
} pbuf[3] = { { HAP_DRIVER }, { HAP_PATTERN }, { HAP_BOOST } };

static bool
found_ppid(uint16_t ppid)
{
	for (unsigned i = 0; i < sizeof(pbuf) / sizeof(pbuf[0]); i++) {
		if (pbuf[i].ppid == ppid) {
			return pbuf[i].found;
		}
	}
	return false;
}

/*
 * One transfer at a time through the arbiter (Linux holds one lock for the bus as well): a read goes
 * through the read window and is answered in it, a write through the write window, the address being
 * the 16 bits of the PMIC's and the channel that peripheral's. Returns NULL, or what went wrong.
 */
static const char *
spmi_read16_once(uint16_t ppid, uint16_t addr, uint8_t *bytes, uint32_t count)
{
	vm_offset_t channel;
	uint64_t start, now, interval;
	uint32_t status = 0, data[2] = { 0, 0 };
	const char *problem = NULL;
	int apid = -1;

	for (unsigned i = 0; i < sizeof(pbuf) / sizeof(pbuf[0]); i++) {
		if (pbuf[i].found && pbuf[i].ppid == ppid) {
			apid = pbuf[i].apid;
		}
	}
	if (apid < 0) {
		return "no channel is that peripheral";
	}
	nanoseconds_to_absolutetime(TRANSACT_TIMEOUT_US * (uint64_t)NSEC_PER_USEC, &interval);
	channel = arb_obsrvr + 0x8000UL * ARB_SYSTEM + 0x20UL * (uint32_t)apid;

	annibale_spmi_lock();
	start = mach_absolute_time();
	while ((rd(channel + CH_STATUS) & (STATUS_DONE | STATUS_DROPPED | STATUS_FAILURE | STATUS_DENIED)) == 0 &&
	       rd(channel + CH_STATUS) != 0 && mach_absolute_time() - start < interval) {
		spin_us(1);
	}
	wr(channel + CH_CMD, CMD_OPC(count > 4 ? OPC_EXT_READL : OPC_EXT_READ) | CMD_REG(addr & 0xff) | (count - 1));
	start = mach_absolute_time();
	do {
		status = rd(channel + CH_STATUS);
		now = mach_absolute_time();
	} while (!(status & STATUS_DONE) && now - start < interval);
	if (status & STATUS_DONE) {
		data[0] = rd(channel + CH_RDATA0);
		data[1] = count > 4 ? rd(channel + CH_RDATA1) : 0;
	}
	annibale_spmi_unlock();

	if (!(status & STATUS_DONE)) {
		problem = "no answer from the arbiter";
	} else if (status & STATUS_DENIED) {
		problem = "the arbiter refuses";
	} else if (status & STATUS_FAILURE) {
		problem = "the transfer failed (nobody at that address?)";
	} else if (status & STATUS_DROPPED) {
		problem = "the transfer was dropped";
	} else {
		for (uint32_t i = 0; i < count; i++) {
			bytes[i] = (uint8_t)(data[i / 4] >> (8 * (i % 4)));
		}
	}
	return problem;
}

static const char *
spmi_read16(uint16_t ppid, uint16_t addr, uint8_t *bytes, uint32_t count)
{
	const char *problem = NULL;

	for (int tries = 0; tries < 15; tries++) {
		problem = spmi_read16_once(ppid, addr, bytes, count);
		if (problem == NULL || (strcmp(problem, "the transfer was dropped") != 0 &&
		    strcmp(problem, "no answer from the arbiter") != 0)) {
			break;
		}
		spin_us(100);
	}
	return problem;
}

static const char *
spmi_write16_once(uint16_t ppid, uint16_t addr, const uint8_t *bytes, uint32_t count)
{
	vm_offset_t channel;
	uint64_t start, now, interval;
	uint32_t status = 0;
	const char *problem = NULL;
	int apid = -1;

	channel = 0;
	for (unsigned i = 0; i < sizeof(pbuf) / sizeof(pbuf[0]); i++) {
		if (pbuf[i].found && pbuf[i].ppid == ppid) {
			apid = pbuf[i].apid;
			channel = pbuf[i].channel;
			if (!pbuf[i].ours) {
				problem = "the arbiter lets another system write that peripheral";
			}
		}
	}
	if (apid < 0 && problem == NULL) {
		return "no channel is that peripheral";
	}
	if (problem != NULL) {
		return problem;
	}
	if (channel == 0) {
		return "the peripheral's write channel is not mapped";
	}
	nanoseconds_to_absolutetime(TRANSACT_TIMEOUT_US * (uint64_t)NSEC_PER_USEC, &interval);
	uint32_t w0 = 0, w1 = 0;

	for (uint32_t i = 0; i < count && i < 8; i++) {
		if (i < 4) {
			w0 |= (uint32_t)bytes[i] << (8 * i);
		} else {
			w1 |= (uint32_t)bytes[i] << (8 * (i - 4));
		}
	}

	annibale_spmi_lock();
	start = mach_absolute_time();
	while ((rd(channel + CH_STATUS) & (STATUS_DONE | STATUS_DROPPED | STATUS_FAILURE | STATUS_DENIED)) == 0 &&
	       rd(channel + CH_STATUS) != 0 && mach_absolute_time() - start < interval) {
		spin_us(1);
	}
	wr(channel + CH_WDATA0, w0);
	if (count > 4) {
		wr(channel + CH_WDATA1, w1);
	}
	/* Extended Register Write Long for every write: the short form left annibale_torch.c's register unchanged */
	wr(channel + CH_CMD, CMD_OPC(OPC_EXT_WRITEL) | CMD_REG(addr & 0xff) | (count - 1));
	start = mach_absolute_time();
	do {
		status = rd(channel + CH_STATUS);
		now = mach_absolute_time();
	} while (!(status & STATUS_DONE) && now - start < interval);
	annibale_spmi_unlock();

	if (!(status & STATUS_DONE)) {
		problem = "no answer from the arbiter";
	} else if (status & STATUS_DENIED) {
		problem = "the arbiter refuses";
	} else if (status & STATUS_FAILURE) {
		problem = "the transfer failed";
	} else if (status & STATUS_DROPPED) {
		problem = "the transfer was dropped";
	}
	return problem;
}

static const char *
spmi_write16(uint16_t ppid, uint16_t addr, const uint8_t *bytes, uint32_t count)
{
	const char *problem = NULL;

	for (int tries = 0; tries < 15; tries++) {
		problem = spmi_write16_once(ppid, addr, bytes, count);
		if (problem == NULL || (strcmp(problem, "the transfer was dropped") != 0 &&
		    strcmp(problem, "no answer from the arbiter") != 0)) {
			break;
		}
		spin_us(100);
	}
	return problem;
}

/* one register, with the write read back and compared (the house rule) */
static bool
hap_read(uint16_t ppid, uint16_t reg, uint8_t *bytes, uint32_t count)
{
	const char *problem = spmi_read16(ppid, reg, bytes, count);

	if (problem != NULL) {
		say("haptic: reading %#06x gave: %s\n", reg, problem);
		broken = true;
		return false;
	}
	return true;
}

static bool
hap_put(uint16_t ppid, uint16_t reg, uint8_t value, bool quiet)
{
	uint8_t back = 0;

	if (spmi_write16(ppid, reg, &value, 1) != NULL || !hap_read(ppid, reg, &back, 1)) {
		say("haptic: writing %#06x = %#04x did not go through\n", reg, value);
		broken = true;
		return false;
	}
	if (back != value) {
		say("haptic: %#06x = %#04x read back %#04x\n", reg, value, back);
		broken = true;
		return false;
	}
	if (!quiet) {
		say("haptic: %#06x = %#04x\n", reg, value);
	}
	return true;
}

/*
 * The open-loop drive period, what the driver's sine runs at with auto resonance off: both bytes in
 * one write, read back. The vendor writes it with the play off (haptics_config_openloop_lra_period
 * before an off-resonance play, again after its stop and brake); annibale_haptic.c also writes it
 * once while a long burst plays, which nothing of the vendor's does.
 */
static bool
set_period(uint32_t period_us)
{
	uint32_t steps = period_us / TLRA_STEP_US;
	uint8_t two[2] = { (uint8_t)((steps >> 8) & TLRA_MSB_MASK), (uint8_t)steps }, back[2] = { 0, 0 };

	if (spmi_write16(HAP_DRIVER, HAP_CFG_TLRA_HIGH, two, 2) != NULL || !hap_read(HAP_DRIVER, HAP_CFG_TLRA_HIGH, back, 2) ||
	    (back[0] & TLRA_MSB_MASK) != two[0] || back[1] != two[1]) {
		say("haptic: the drive period %u us did not go through (read back %#04x %#04x)\n", period_us, back[0], back[1]);
		broken = true;
		return false;
	}
	return true;
}

/* Which channel is each of the three peripherals, and who may write it (all of them, for all anyone
 * here asks, answer through one apid or a couple: Linux keeps the first whose system may write). */
static bool
find_peripherals(void)
{
	uint32_t version = rd(arb_core + ARB_VERSION), channels = rd(arb_core + ARB_FEATURES) & 0x7ff;

	say("haptic: the arbiter is version %#010x with %u channels\n", version, channels);
	if (version < ARB_VERSION_7) {
		say("haptic: this layout (v7) was not expected: nothing more is done\n");
		return false;
	}
	if (channels > APID_MAX) {
		channels = APID_MAX;
	}
	for (uint32_t n = 0; n < channels; n++) {
		uint32_t map = rd(arb_core + APID_MAP(n)), ppid;
		unsigned owner;

		if (map == 0) {
			continue;
		}
		ppid = (map >> 8) & 0xfff;
		for (unsigned i = 0; i < sizeof(pbuf) / sizeof(pbuf[0]); i++) {
			if ((uint16_t)ppid != pbuf[i].ppid) {
				continue;
			}
			owner = rd(arb_cnfg + APID_OWNER(n)) & 7;
			say("haptic: channel %u is haptics function %#x, written by system %u%s\n", n, ppid & 0xff, owner,
			    (map & (1u << 24)) ? ", which also gets its interrupts" : "");
			if (!pbuf[i].found || owner == ARB_SYSTEM) {
				pbuf[i].found = true;
				pbuf[i].apid = (uint16_t)n;
				pbuf[i].ours = owner == ARB_SYSTEM;
			}
		}
	}
	for (unsigned i = 0; i < sizeof(pbuf) / sizeof(pbuf[0]); i++) {
		if (!pbuf[i].found) {
			say("haptic: no channel of the arbiter is haptics function %#x\n", pbuf[i].ppid & 0xff);
		} else if (pbuf[i].ours) {
			/* (the whole 4 MB of write channels cannot be mapped this early in the boot: kmem_alloc fails) */
			pbuf[i].channel = ml_io_map(ARB_CHNLS_PHYS + ARB_CHANNEL_SIZE * pbuf[i].apid, ARB_CHANNEL_SIZE);
		}
	}
	if (!pbuf[0].found || !pbuf[1].found || !pbuf[2].found) {
		say("haptic: missing peripherals: driver=%d pattern=%d boost=%d\n",
		    pbuf[0].found, pbuf[1].found, pbuf[2].found);
		return false;
	}
	if (!pbuf[0].ours || !pbuf[1].ours || !pbuf[2].ours) {
		say("haptic: peripherals not owned by APPS: driver=%d pattern=%d boost=%d\n",
		    pbuf[0].ours, pbuf[1].ours, pbuf[2].ours);
		return false;
	}
	if (pbuf[0].channel == 0 || pbuf[1].channel == 0 || pbuf[2].channel == 0) {
		say("haptic: failed to map write channels for haptics peripherals\n");
		return false;
	}
	return true;
}

static void
show_state(const char *why)
{
	uint8_t rev[2], fault = 0, rt = 0, hpwr = 0, imp[2] = { 0, 0 }, ready = 0;

	say("haptic: %s:\n", why);
	if (hap_read(HAP_DRIVER, HAP_CFG_REVISION, rev, 2)) {
		say("haptic:   the driver's revision %#02x.%#02x\n", rev[1], rev[0]);
	}
	if (hap_read(HAP_PATTERN, HAP_PTN_REVISION, rev, 2)) {
		say("haptic:   the pattern engine's revision %#02x.%#02x\n", rev[1], rev[0]);
	}
	if (found_ppid(HAP_BOOST)) {
		uint8_t bstatus = 0;

		if (hap_read(HAP_BOOST, 0, rev, 2)) {
			say("haptic:   the boost's revision %#02x.%#02x\n", rev[1], rev[0]);
		}
		if (hap_read(HAP_BOOST, HAP_BOOST_STATUS, &bstatus, 1)) {
			say("haptic:   boost status %#02x\n", bstatus);
		}
	}
	hap_read(HAP_DRIVER, HAP_CFG_FAULT_STATUS, &fault, 1);
	hap_read(HAP_DRIVER, HAP_CFG_INT_RT_STS, &rt, 1);
	hap_read(HAP_DRIVER, HAP_CFG_HPWR_INTF, &hpwr, 1);
	hap_read(HAP_DRIVER, HAP_CFG_RT_LRA_IMPED, imp, 2);
	hap_read(HAP_PATTERN, HAP_PTN_FIFO_READY, &ready, 1);
	say("haptic:   fault %#02x, real-time status %#02x, hpwr %#02x, impedance %u mohm, fifo ready %#02x\n", fault, rt, hpwr,
	    (unsigned)imp[0] | (unsigned)imp[1] << 8, ready);
	if (fault != 0) {
		say("haptic:   (a fault is set: under-voltage, over-current, over-temperature, or the boost's -- see the vendor's bits at 0x0c)\n");
	}
}

static bool
boost_enable(bool enable)
{
	uint8_t value = enable ? HAP_BOOST_EN : 0;

	if (!pbuf[2].found || !pbuf[2].ours) {
		say("haptic: boost converter peripheral not accessible\n");
		return false;
	}
	if (!hap_put(HAP_BOOST, HAP_BOOST_EN_CTL, value, false)) {
		say("haptic: failed to %s boost converter\n", enable ? "enable" : "disable");
		return false;
	}
	if (enable) {
		uint8_t bstatus = 0, hw_ctrl = 0x01;

		(void)spmi_write16(HAP_BOOST, HAP_BOOST_HW_CTRL, &hw_ctrl, 1);
		for (int i = 0; i < 25; i++) {
			wait_ms(1);
			if (hap_read(HAP_BOOST, HAP_BOOST_STATUS, &bstatus, 1) && (bstatus & HAP_BOOST_VREG_OK)) {
				break;
			}
		}
		say("haptic: boost converter ready, status %#02x\n", bstatus);
	}
	return true;
}

static bool
module_enable(bool enable)
{
	uint8_t value = 0;

	if (!hap_read(HAP_DRIVER, HAP_CFG_EN_CTL, &value, 1)) {
		return false;
	}
	value = enable ? HAP_EN : 0;
	if (enable) {
		spin_us(100);                 /* (the vendor's: a moment before enabling, or the hardware's debounce blocks it) */
	}
	return hap_put(HAP_DRIVER, HAP_CFG_EN_CTL, (uint8_t)value, true);
}

static bool
clear_faults(uint8_t *fault_out)
{
	uint8_t clear = HAP_FAULT_CLR_ALL, fault = 0, b_en = HAP_BOOST_EN;

	(void)spmi_write16(HAP_BOOST, HAP_BOOST_EN_CTL, &b_en, 1);
	if (spmi_write16(HAP_DRIVER, HAP_CFG_FAULT_CLR, &clear, 1) != NULL ||
	    !hap_read(HAP_DRIVER, HAP_CFG_FAULT_STATUS, &fault, 1)) {
		return false;
	}
	for (int retry = 0; retry < 6 && fault != 0; retry++) {
		wait_ms(2);
		(void)spmi_write16(HAP_BOOST, HAP_BOOST_EN_CTL, &b_en, 1);
		(void)spmi_write16(HAP_DRIVER, HAP_CFG_FAULT_CLR, &clear, 1);
		(void)hap_read(HAP_DRIVER, HAP_CFG_FAULT_STATUS, &fault, 1);
	}
	/* the zero-cross timeout alone: a missed sensing of the motor's back-EMF, not a power fault */
	if (fault == HAP_FAULT_ZX_TIMEOUT) {
		static unsigned told;

		if (told++ < TOLD_EVENTS) {
			say("haptic: zero-cross timeout (fault 0x10) left after clearing: not a power fault, playing on\n");
		}
		fault = 0;
	}
	if (fault_out != NULL) {
		*fault_out = fault;
	}
	return fault == 0;
}

/*
 * With the panel off and nothing to play, the driver module and its boost converter rest (the vendor's kernel has
 * them on only while an effect plays); the settings stay. Resting ends with the panel's return, or with a play.
 */
static bool resting;

static bool
rest_block(bool rest)
{
	if (rest == resting) {
		return true;
	}
	if (rest ? !module_enable(false) || !boost_enable(false) : !boost_enable(true) || !module_enable(true)) {
		return false;
	}
	resting = rest;
	return true;
}

/*
 * The block configured for `level': VMAX vmax-mv for level 3's drive or vmax_ios_mv for iOS's
 * (level 4), and the boost's headroom over it by the vendor's rule for a motor under 15 ohm
 * (haptics_set_vmax_mv: 500 mV, 1000 mV over 3500 mV, 1500 mV over 7000 mV); auto resonance off,
 * as the vendor plays DIRECT_PLAY (haptics_load_constant_effect).
 */
static bool
configure(void)
{
	uint32_t period_us = LRA_PERIOD_US;
	uint32_t vmax_mv = level == 4 ? vmax_ios_mv : VMAX_MV;
	uint32_t headroom_mv = vmax_mv > 7000 ? 1500 : vmax_mv > 3500 ? 1000 : 500;
	uint8_t eight[8], fault = 0, no_autosd = 0, value = 0;

	written = true;
	if (!boost_enable(true)) {
		return false;
	}
	if (!module_enable(true)) {
		return false;
	}
	wait_ms(2);
	/* Keep boost active instead of entering auto-shutdown between taps */
	(void)spmi_write16(HAP_DRIVER, HAP_CFG_AUTO_SHUTDOWN, &no_autosd, 1);
	if (!clear_faults(&fault)) {
		say("haptic: the fault status is %#04x after clearing\n", fault);
		broken = true;
		return false;
	}
	_Static_assert(VIB_CAL_Z_MOHM < 15000, "the headroom rule below is the vendor's for motors under 15 ohm");
	if (!hap_put(HAP_DRIVER, HAP_CFG_VMAX, (uint8_t)(vmax_mv / VMAX_STEP_MV), false) ||
	    !hap_read(HAP_DRIVER, HAP_CFG_VMAX_HDRM, &value, 1) ||
	    !hap_put(HAP_DRIVER, HAP_CFG_VMAX_HDRM, (uint8_t)((value & 0x80) | headroom_mv / VMAX_HDRM_STEP_MV), false) ||
	    !hap_read(HAP_DRIVER, HAP_CFG_AUTORES_CFG, &value, 1) ||
	    !hap_put(HAP_DRIVER, HAP_CFG_AUTORES_CFG, (uint8_t)(value & ~HAP_AUTORES_EN), false)) {
		return false;
	}
	if (!set_period(period_us)) {
		return false;
	}
	if (!hap_put(HAP_DRIVER, HAP_CFG_BRAKE_MODE, (1u << 6) | 0x01, false)) {  /* closed-loop brake, sine-shaped, gain 0 */
		return false;
	}
	memcpy(eight, brake_samples, sizeof(eight));
	if (spmi_write16(HAP_PATTERN, HAP_PTN_BRAKE_SAMPLES & 0xff, eight, 8) != NULL) {
		say("haptic: writing the brake pattern gave a problem\n");
		broken = true;
		return false;
	}
	if (!hap_put(HAP_DRIVER, HAP_CFG_DRV_WF_SEL, 0x10 | 0x01, false)) {       /* two's complement, sine drive */
		return false;
	}
	configured = true;
	say("haptic: the driver and boost converter are configured: %u mV (headroom %u mV), %u us period (cal f0 %u.%u Hz), "
	    "brake ff 3f 1f, sine waveforms, auto resonance off, module enabled\n",
	    vmax_mv, headroom_mv, period_us, VIB_CAL_F0_DECIDHZ / 10, VIB_CAL_F0_DECIDHZ % 10);
	return true;
}

/* one direct drive of `ms' at `amp': what level 3 plays */
static bool
drive(uint8_t amp, uint32_t ms)
{
	uint8_t fault = 0;

	(void)clear_faults(NULL);
	if (!hap_put(HAP_PATTERN, HAP_PTN_DIRECT_PLAY, amp, true) ||
	    !hap_put(HAP_DRIVER, HAP_CFG_SPMI_PLAY, HAP_PLAY | HAP_BRAKE_EN | HAP_SRC_DIRECT, true)) {
		return false;
	}
	playing = true;
	wait_ms(ms);
	if (!hap_put(HAP_DRIVER, HAP_CFG_SPMI_PLAY, HAP_SRC_DIRECT, true)) {
		return false;
	}
	playing = false;
	wait_ms(10);                                      /* (the brake does its work over some periods) */
	if (!hap_read(HAP_DRIVER, HAP_CFG_FAULT_STATUS, &fault, 1)) {
		return false;
	}
	if (fault != 0 && !clear_faults(&fault)) {
		say("haptic: the fault register reads %#02x after driving at %#02x: giving up on the motor\n", fault, amp);
		broken = true;
		return false;
	}
	return true;
}

/* ---- hv_haptic=4: iOS's waveform as one amplitude a motor period (annibale_haptic_stream.inc) ---------- */

#include "annibale_haptic_stream.inc"

static LCK_GRP_DECLARE(haptic_lck_grp, "annibale-haptic");
static LCK_SPIN_DECLARE(stream_lock, &haptic_lck_grp);
static struct haptic_stream stream;                     /* everything below it under stream_lock too */
static uint64_t written_frames, wrote_us, rest_until_us;
static bool stop_asked;
static unsigned streams, capped, lates;

static uint64_t
now_us(void)
{
	uint64_t ns;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / NSEC_PER_USEC;
}

/* a word from the shell rather than samples: printable, a newline at most */
static bool
shell_word(const char *word, user_ssize_t length)
{
	for (user_ssize_t i = 0; i < length; i++) {
		if ((word[i] < ' ' || word[i] > '~') && word[i] != '\n') {
			return false;
		}
	}
	return length > 0;
}

/*
 * From the audio server's I/O thread (48 kHz mono samples) or the shell ("0"/"off" stops, "1".."9"
 * plays a click of that many ninths, "t", "c" or "o" one of six): never waits, queues for serve().
 */
static int
haptic_write(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	int16_t samples[256];
	int error = 0;

	if (uio_resid(uio) > 0 && uio_resid(uio) <= 12) {
		char word[16] = { 0 };
		user_ssize_t length = uio_resid(uio);

		if ((error = uiomove(word, (int)length, uio)) != 0) {
			return error;
		}
		lck_spin_lock(&stream_lock);
		wrote_us = now_us();
		if (!shell_word(word, length)) {
			memcpy(samples, word, (size_t)(length & ~(user_ssize_t)1));
			if (wrote_us >= rest_until_us) {
				stream_push_pcm(&stream, samples, (uint32_t)(length / 2));
			}
			written_frames += (uint64_t)length / 2;
		} else if (word[0] == '0' || (word[0] == 'o' && word[1] == 'f')) {
			stop_asked = true;
			stream_flush(&stream);
		} else if (((word[0] >= '1' && word[0] <= '9') || word[0] == 't' || word[0] == 'c' || word[0] == 'o') &&
		    wrote_us >= rest_until_us) {
			stream_push_click(&stream, word[0] >= '1' && word[0] <= '9' ? (uint32_t)(word[0] - '0') : 6);
		}
		lck_spin_unlock(&stream_lock);
		thread_wakeup((event_t)&stream);
		return 0;
	}
	while (uio_resid(uio) >= 2) {
		user_ssize_t bytes = uio_resid(uio);

		if (bytes > (user_ssize_t)sizeof(samples)) {
			bytes = sizeof(samples);
		}
		bytes &= ~(user_ssize_t)1;
		if ((error = uiomove((caddr_t)samples, (int)bytes, uio)) != 0) {
			break;
		}
		lck_spin_lock(&stream_lock);
		wrote_us = now_us();
		if (wrote_us >= rest_until_us) {
			stream_push_pcm(&stream, samples, (uint32_t)(bytes / 2));
		}
		written_frames += (uint64_t)bytes / 2;
		lck_spin_unlock(&stream_lock);
	}
	if (uio_resid(uio) == 1) {
		char c = 0;
		(void)uiomove(&c, 1, uio);
	}
	thread_wakeup((event_t)&stream);
	return error;
}

static int
haptic_open(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	return 0;
}

static const struct cdevsw haptic_cdevsw = {
	.d_open = haptic_open, .d_close = haptic_open, .d_read = eno_rdwrt, .d_write = haptic_write,
	.d_ioctl = eno_ioctl, .d_stop = eno_stop, .d_reset = eno_reset, .d_select = eno_select,
	.d_mmap = eno_mmap, .d_strategy = eno_strat, .d_type = 0
};

/* A burst begins, as the vendor's constant effect: faults cleared, the amplitude, then the play. */
static bool
direct_start(uint8_t amp)
{
	if (!clear_faults(NULL)) {
		say("haptic: a fault stays set before a burst: giving up on the motor\n");
		broken = true;
		return false;
	}
	if (!hap_put(HAP_PATTERN, HAP_PTN_DIRECT_PLAY, amp, true) ||
	    !hap_put(HAP_DRIVER, HAP_CFG_SPMI_PLAY, HAP_PLAY | HAP_SRC_DIRECT, true)) {
		return false;
	}
	playing = true;
	return true;
}

/*
 * A burst ends: the play off, as the vendor's haptics_enable_play(false) writes it, and the brake
 * the device tree gives the motor (closed loop, ff 3f 1f, configured once) its three half periods
 * and one more period (haptics_wait_brake_complete's margin), at the drive period `period_us' the
 * burst ended on, before anything plays again. A burst driven off the resonance gets the motor's
 * period back only then, as the vendor's off-resonance play does (haptics_measure_realtime_lra_impedance).
 */
static bool
direct_stop(uint32_t period_us)
{
	if (!hap_put(HAP_DRIVER, HAP_CFG_SPMI_PLAY, HAP_SRC_DIRECT, true)) {
		return false;
	}
	playing = false;
	wait_ms(4 * period_us / 1000 + 1);
	return period_us == LRA_PERIOD_US || set_period(LRA_PERIOD_US);
}

/* no fault, or one that clearing clears; otherwise the motor is given up on */
static bool
fault_free(const char *when)
{
	uint8_t fault = 0;

	if (!hap_read(HAP_DRIVER, HAP_CFG_FAULT_STATUS, &fault, 1)) {
		return false;
	}
	if (fault == 0 || clear_faults(&fault)) {
		return true;
	}
	say("haptic: the fault register reads %#04x %s: giving up on the motor\n", fault, when);
	broken = true;
	return false;
}

/* what a stream was, for the first TOLD_EVENTS of them (and every cut) */
static void
tell(uint64_t lasted_us, unsigned late, bool writer_stopped, bool cut)
{
	struct haptic_told told;
	char drive[24];

	lck_spin_lock(&stream_lock);
	told = stream.told;
	memset(&stream.told, 0, sizeof(stream.told));
	lck_spin_unlock(&stream_lock);
	if (streams <= TOLD_EVENTS || cut) {
		if (told.drive_us > LRA_PERIOD_US) {
			snprintf(drive, sizeof(drive), "%u then %u", 1000000 / LRA_PERIOD_US, 1000000 / told.drive_us);
		} else {
			snprintf(drive, sizeof(drive), "%u", 1000000 / LRA_PERIOD_US);
		}
		say("haptic: stream %u: %llu ms%s%s, %u periods (%u late), %u bursts; iOS %u/32768 at ~%u Hz, strength "
		    "%u/32768 -> %u/255 (%u mV) driven at %s Hz, %u held down, %u dropped\n",
		    streams, lasted_us / 1000, cut ? " CUT" : "", writer_stopped ? " (iOS stopped writing)" : "", told.periods,
		    late, told.bursts, told.peak_in,
		    told.voiced ? (told.crossings + told.bursts) * ANNIBALE_AUDIO_RATE / (2 * told.voiced) : 0, told.strength,
		    told.peak_out, told.peak_out * vmax_ios_mv / HAP_AMP_FULL, drive, told.limited, told.dropped);
	}
}

/*
 * The thread's part: a burst plays from its first amplitude on, one amplitude a period of the
 * motor; an amplitude not there yet when its period comes (iOS writes every STREAM_CYCLE_US) leaves
 * the last one playing until it is (a late period). The play stops when the queue is empty and the
 * burst is over -- its silent period came, or STREAM_IDLE_US went by without a write (stream_end).
 * HAPTIC_MAX_MS of one stream and it is cut, input dropped for as long.
 */
static void
serve(void)
{
	enum { QUIET, PLAYING, RESTING } state = QUIET;
	uint64_t started = 0, next = 0, looked = 0;
	uint32_t driving_us = LRA_PERIOD_US;            /* the drive period the driver holds */
	uint8_t driving = 0;
	unsigned late = 0;
	bool waiting = false, writer_stopped = false;
	int major = cdevsw_add(-1, &haptic_cdevsw);

	if (major < 0 || devfs_make_node(makedev(major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "annibale-haptic") == NULL) {
		say("haptic: /dev/annibale-haptic cannot be made\n");
		return;
	}
	{
		extern void MiniAHSFirmwareReadyNotifierStart(void);
		MiniAHSFirmwareReadyNotifierStart();
	}
	stream_init(&stream, vmax_ios_mv);
	say("haptic: THE MOTOR PLAYS WHAT IOS PLAYS ON ITS ACTUATOR (/dev/annibale-haptic) from here on, until the run ends: "
	    "its steepest step a %u us period, weighed against f0 %u.%u Hz, on the driver's sine, linear to %u mV for %u "
	    "periods, then held to %u mV, or at the carrier when under %u Hz (down to %u us) to %u mV; the brake after "
	    "each burst\n", LRA_PERIOD_US, VIB_CAL_F0_DECIDHZ / 10, VIB_CAL_F0_DECIDHZ % 10, vmax_ios_mv, STREAM_TRANSIENT,
	    VMAX_MV, LRA_F0_MIN_HZ, DRIVE_MAX_US - DRIVE_MAX_US % TLRA_STEP_US, vmax_ios_mv < WF_VMAX_MV ? vmax_ios_mv : WF_VMAX_MV);
	while (!broken) {
		uint64_t now = now_us();
		uint32_t queued;
		uint16_t period_us = LRA_PERIOD_US;
		uint16_t sharp_hz = 0;
		uint8_t amp = 0, shape = HAPTIC_SHAPE_WARM_HOLD;
		bool burst, stop;

		lck_spin_lock(&stream_lock);
		if (stream.burst && now - wrote_us >= STREAM_IDLE_US) {
			stream_end(&stream);
			writer_stopped = true;
		}
		queued = stream_queued(&stream);
		burst = stream.burst;
		stop = stop_asked;
		stop_asked = false;
		if (queued > 0 && (state == QUIET || (state == PLAYING && now >= next))) {
			queued -= stream_take_sharp(&stream, &amp, &period_us, &sharp_hz, &shape, 1);
		}
		lck_spin_unlock(&stream_lock);

		if (amp != 0) {
			uint32_t sharp_mode = __atomic_load_n(&haptic_sharpness_mode, __ATOMIC_RELAXED);
			uint32_t boost_en = __atomic_load_n(&haptic_boost_en, __ATOMIC_RELAXED);
			uint32_t gain_pct = __atomic_load_n(&haptic_gain_scale_pct, __ATOMIC_RELAXED);
			if (sharp_mode == 0u && shape != HAPTIC_SHAPE_LONG_LOOP) {
				shape = stream_select_waveform_sharp((uint32_t)amp << 7, sharp_hz, 0u, 0u);
			}
			amp = stream_scale_amp_wave64(amp, shape, boost_en, gain_pct);
			__atomic_store_n(&haptic_last_sharp_hz, sharp_hz, __ATOMIC_RELAXED);
			__atomic_store_n(&haptic_last_shape, shape, __ATOMIC_RELAXED);
		}

		/* a long burst's held part at its carrier: the period changes with the play on, before its amplitude */
		if (amp != 0 && period_us != driving_us) {
			if (!set_period(period_us)) {
				break;
			}
			driving_us = period_us;
		}

		switch (state) {
		case QUIET:
			if (amp != 0) {
				if (!rest_block(false) || !direct_start(amp)) {
					break;
				}
				streams++;
				state = PLAYING;
				started = looked = now;
				next = now + LRA_PERIOD_US;
				driving = amp;
				late = 0;
				waiting = false;
			} else if (!burst) {
				writer_stopped = false;
			}
			break;
		case PLAYING: {
			bool cut = now - started > HAPTIC_MAX_MS * 1000ull;

			if (amp != 0) {
				if (amp != driving && !hap_put(HAP_PATTERN, HAP_PTN_DIRECT_PLAY, amp, true)) {
					break;
				}
				driving = amp;
				next = (waiting ? now : next) + LRA_PERIOD_US;
				waiting = false;
			} else if (now >= next && burst && !waiting) {
				waiting = true;
				late++;
				lates++;
			}
			if (stop || cut || (now >= next && queued == 0 && !burst)) {
				if (!direct_stop(driving_us) || !fault_free("after a burst")) {
					break;
				}
				driving_us = LRA_PERIOD_US;
				if (cut) {
					capped++;
					lck_spin_lock(&stream_lock);
					stream_flush(&stream);
					rest_until_us = now + HAPTIC_MAX_MS * 1000ull;
					lck_spin_unlock(&stream_lock);
				}
				tell(now - started, late, writer_stopped, cut);
				writer_stopped = false;
				state = cut ? RESTING : QUIET;
			} else if (now - looked >= 250000) {
				looked = now;
				(void)fault_free("while playing");
			}
			break;
		}
		case RESTING:
			if (now >= rest_until_us) {
				state = QUIET;
			}
			break;
		}
		if (broken) {
			break;
		}
		/* asleep until haptic_write() wakes it, the next period comes, or (late, a burst coming in) a moment */
		now = now_us();
		if (state == QUIET && queued == 0 && !burst) {
			if (!rest_block(annibale_panel_is_off())) {
				broken = true;
				break;
			}
			assert_wait((event_t)&stream, THREAD_INTERRUPTIBLE);
		} else {
			uint64_t until = state == RESTING ? rest_until_us : state == PLAYING && !waiting ? next : now + 1000;

			assert_wait_timeout((event_t)&stream, THREAD_INTERRUPTIBLE, until > now ? (uint32_t)(until - now) : 1,
			    NSEC_PER_USEC);
		}
		lck_spin_lock(&stream_lock);
		stop = stop_asked || (state == QUIET && queued == 0 && !burst &&
		    (stream.burst || resting != annibale_panel_is_off()));
		lck_spin_unlock(&stream_lock);
		if (stop) {
			clear_wait(current_thread(), THREAD_AWAKENED);
		} else {
			thread_block(THREAD_CONTINUE_NULL);
		}
	}
	if (playing) {
		static const uint8_t stop_play = HAP_SRC_DIRECT;
		(void)spmi_write16(HAP_DRIVER, HAP_CFG_SPMI_PLAY, &stop_play, 1);
		playing = false;
	}
	say("haptic: the motor is given up on (%u streams played, %u cut at %u ms)\n", streams, capped, HAPTIC_MAX_MS);
}

static void
haptic_thread(__unused void *parameter, __unused wait_result_t result)
{
	arb_core = ml_io_map(ARB_CORE_PHYS, ARB_CORE_SIZE);
	arb_cnfg = ml_io_map(ARB_CNFG_PHYS, ARB_CNFG_SIZE);
	arb_obsrvr = ml_io_map(ARB_OBSRV_PHYS, ARB_OBSRV_SIZE);
	if (arb_core == 0 || arb_cnfg == 0 || arb_obsrvr == 0) {
		say("haptic: the arbiter's windows cannot be mapped: nothing is done\n");
		goto done;
	}
	say("haptic: level %u: %s\n", level, level == 1 ? "a look, reading only" : level == 2 ? "the driver configured, nothing played" :
	    level == 3 ? "one direct drive of 30 ms" : "the motor for iOS, its waveform's strength on the driver's sine");
	if (!find_peripherals()) {
		goto done;
	}
	show_state("as found");
	if (level >= 2) {
		if (!configure()) {
			goto done;
		}
		show_state("after configuring");
	}
	if (level == 3 && !broken) {
		if (drive((uint8_t)amplitude, 30)) {
			say("haptic: drove the motor at %#04x for 30 ms with no fault reported\n", amplitude);
		}
		show_state("after driving");
	} else if (level == 4 && !broken) {
		serve();
	}
done:
	if (written) {
		static const uint8_t stop_play = HAP_SRC_DIRECT, module_off = 0, boost_off = 0;

		(void)spmi_write16(HAP_DRIVER, HAP_CFG_SPMI_PLAY, &stop_play, 1);
		(void)spmi_write16(HAP_DRIVER, HAP_CFG_EN_CTL, &module_off, 1);
		(void)spmi_write16(HAP_BOOST, HAP_BOOST_EN_CTL, &boost_off, 1);
	}
	say("haptic: done\n");
	thread_terminate(current_thread());
}

void
annibale_haptic_init(void)
{
	thread_t thread;
	int haptic_arg = -1;

	if (!annibale_platform_is_annibale()) {
		return;
	}
	if (PE_parse_boot_argn("hv_haptic", &level, sizeof(level))) {
		if (level <= 0) {
			return;
		}
	} else if (PE_parse_boot_argn("haptic", &haptic_arg, sizeof(haptic_arg))) {
		if (haptic_arg <= 0) {
			return;
		}
		level = haptic_arg >= 4 ? 4 : haptic_arg;
	} else {
		level = 4;
	}
	if (level > 4) {
		level = 4;
	}
	PE_parse_boot_argn("haptic_amp", &amplitude, sizeof(amplitude));
	if (amplitude > 0xff) {
		amplitude = 0x60;
	}
	/* level 4's full scale, between the device tree's vmax-mv and custom_vmax_mv, in VMAX's steps */
	PE_parse_boot_argn("haptic_vmax_mv", &vmax_ios_mv, sizeof(vmax_ios_mv));
	vmax_ios_mv = vmax_ios_mv < VMAX_MV ? VMAX_MV : vmax_ios_mv > CUSTOM_VMAX_MV ? CUSTOM_VMAX_MV : vmax_ios_mv;
	vmax_ios_mv -= vmax_ios_mv % VMAX_STEP_MV;
	if (kernel_thread_start(haptic_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_set_thread_name(thread, "haptic");
		thread_deallocate(thread);
	}
}

/* The panel went on or off (annibale_rest.c). */
void
annibale_haptic_panel(void)
{
	thread_wakeup((event_t)&stream);
}

/* At the run's end and on a panic's way out: the driver module disabled, the motor silent. */
void
annibale_haptic_quiesce(void)
{
	if (written) {
		static const uint8_t stop_play = HAP_SRC_DIRECT, module_off = 0, boost_off = 0;

		leaving = true;
		(void)spmi_write16(HAP_DRIVER, HAP_CFG_SPMI_PLAY, &stop_play, 1);
		(void)spmi_write16(HAP_DRIVER, HAP_CFG_EN_CTL, &module_off, 1);
		(void)spmi_write16(HAP_BOOST, HAP_BOOST_EN_CTL, &boost_off, 1);
		if (level == 4) {
			say("haptic: at the run's end: %u streams played (%u cut at %u ms, %u periods late), from %llu frames iOS "
			    "wrote; the driver module and boost converter are disabled\n", streams, capped, HAPTIC_MAX_MS, lates,
			    written_frames);
		}
	}
}

SYSCTL_DECL(_kern_annibale);

static int
sysctl_annibale_haptic_boost(__unused struct sysctl_oid *oidp, __unused void *arg1,
    __unused int arg2, struct sysctl_req *req)
{
	int val = (int)haptic_boost_en;
	int err = sysctl_handle_int(oidp, &val, 0, req);
	if (err == 0 && req->newptr != USER_ADDR_NULL) {
		haptic_boost_en = val != 0 ? 1u : 0u;
	}
	return err;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, haptic_boost, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    0, 0, sysctl_annibale_haptic_boost, "I", "PMIH010X short-tap boost mode (0=bypass, 1=boost)");

static int
sysctl_annibale_haptic_sharpness(__unused struct sysctl_oid *oidp, __unused void *arg1,
    __unused int arg2, struct sysctl_req *req)
{
	int val = (int)haptic_sharpness_mode;
	int err = sysctl_handle_int(oidp, &val, 0, req);
	if (err == 0 && req->newptr != USER_ADDR_NULL) {
		haptic_sharpness_mode = val != 0 ? 1u : 0u;
	}
	return err;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, haptic_sharpness, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    0, 0, sysctl_annibale_haptic_sharpness, "I", "CoreHaptics sharpness waveform map (0=legacy, 1=sharpness-aware)");

static int
sysctl_annibale_haptic_gain_scale(__unused struct sysctl_oid *oidp, __unused void *arg1,
    __unused int arg2, struct sysctl_req *req)
{
	int val = (int)haptic_gain_scale_pct;
	int err = sysctl_handle_int(oidp, &val, 0, req);
	if (err == 0 && req->newptr != USER_ADDR_NULL) {
		if (val < 50) val = 50;
		if (val > 100) val = 100;
		haptic_gain_scale_pct = (uint32_t)val;
	}
	return err;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, haptic_gain_scale, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    0, 0, sysctl_annibale_haptic_gain_scale, "I", "PMIH010X haptic intensity scale percent (50..100)");

static int
sysctl_annibale_haptic_stats(__unused struct sysctl_oid *oidp, __unused void *arg1,
    __unused int arg2, struct sysctl_req *req)
{
	char buf[192];
	int len = snprintf(buf, sizeof(buf),
	    "boost=%u sharp_mode=%u gain_pct=%u last_sharp_hz=%u last_shape=%u streams=%u capped=%u",
	    haptic_boost_en, haptic_sharpness_mode, haptic_gain_scale_pct,
	    haptic_last_sharp_hz, haptic_last_shape, streams, capped);
	if (len < 0) return EINVAL;
	if ((size_t)len >= sizeof(buf)) len = (int)sizeof(buf) - 1;
	return SYSCTL_OUT(req, buf, (size_t)len + 1u);
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, haptic_stats, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    0, 0, sysctl_annibale_haptic_stats, "A", "PMIH010X Wave-64 sharpness & stream telemetry");
