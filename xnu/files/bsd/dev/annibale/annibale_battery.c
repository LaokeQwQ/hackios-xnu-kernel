/*
 * annibale: TI BQ27Z561 at 0x55 on QUP1 SE5, SDA=GPIO52, SCL=GPIO53.
 * Read standard commands with open-drain GPIO and restore both pins after each
 * sample. The gauge's configuration remains firmware-owned; the DSP's charger gets its
 * limits by battery temperature and charger type from Xiaomi's tables
 * (annibale_charger_policy.inc) over ADSP pmic_glink (annibale_charger_mca.inc).
 * Sources: live Android DT/driver, OS3.0.303.0 vendor_dlkm, and TI SLUUBO7 ch. 10 & 13.
 * The battery trace (kern.annibale.battery_trace) is in annibale_battery_trace.inc.
 */
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <pexpert/device_tree.h>
#include <mach/mach_time.h>
#include <os/atomic_private.h>
#include <sys/annibale_audio.h>
#include <sys/annibale_ddr.h>
#include <sys/annibale_input.h>
#include <sys/annibale_rest.h>
#include <sys/annibale_spmi_adc5.h>
#include <sys/fcntl.h>
#include <sys/kauth.h>
#include <sys/sysctl.h>
#include <sys/systm.h>
#include <sys/vnode.h>
#include <vm/memory_types.h>

extern vm_offset_t ml_io_map(vm_offset_t, vm_size_t);
extern kern_return_t thread_terminate(thread_t);
extern void annibale_spmi_lock(void);
extern void annibale_spmi_unlock(void);
extern void annibale_ipa_init(void);
extern void annibale_modem_init(void);
/* iokit/Kernel/AnnibaleSMC.cpp: the AppleSMC-class stub iOS services match on */
extern bool AnnibaleSMCStart(void);                            /* iokit/Kernel/AnnibaleSMC.cpp */
extern bool AnnibaleSPUStart(void);                            /* iokit/Kernel/AnnibaleSPU.cpp */
extern bool AnnibaleBatteryStart(void);                        /* iokit/Kernel/AnnibaleBattery.cpp */

#include "annibale_spmi_regs.h"

/* An SPMI peripheral, read through the APPS observer channel of its APID. */
struct spmi_peripheral {
	uint16_t ppid;
	uint16_t apid;
	uint8_t owner;
	bool found;
	vm_offset_t chnl_rd;
};

/* The PMIC's own fuel gauge (QBG, slave 2), read when the BQ27Z561 does not answer. */
#define QBG_PPID                0x24cu
static struct spmi_peripheral qbg_mod;
/*
 * The CHGR block of PMIH010X (slave 7, the DSP's), read through its observer channel: bits 2:0 of
 * BATTERY_CHARGER_STATUS_1 are the charger state that the DSP answers as MCA 0x2001.
 */
#define CHGR_PPID               0x726u
#define CHGR_STATUS_1           0x06
#define CHGR_STATE_MASK         0x07u
static struct spmi_peripheral chgr_mod;
static vm_offset_t arb_core, arb_cnfg, arb_obsrvr;

#define SDA 0
#define SCL 1
#define OUTPUT (1u << 9)
#define GAUGE_ADDRESS 0x55
#define CHARGE_FLOW_UA 50000        /* 50 mA */
/* A device sees 4.40 V or more on VBUS from a USB 2.0 port; pulled out, VBUS falls towards 0. */
#define VBUS_PRESENT_UV 4000000
/* TLMM GPIO_CFG: FUNC_SEL in bits 5:2 is 0, GPIO, while a sample drives the pins. */
#define TLMM_FUNC_MASK          0x3cu
static vm_offset_t pins, dwc3_dev;
static uint32_t saved_cfg[2], saved_io[2], input_cfg[2];
static bool bus_ok;
/* For the battery trace: words read as 0xffff, and line changes that found a pin's function changed. */
static uint32_t gauge_ffff, pins_taken;

static uint32_t
rd(unsigned pin, unsigned offset)
{
	return *(volatile uint32_t *)(pins + pin * 0x1000 + offset);
}

static void
wr(unsigned pin, unsigned offset, uint32_t value)
{
	*(volatile uint32_t *)(pins + pin * 0x1000 + offset) = value;
	__asm__ volatile("dsb sy" ::: "memory");
}

static void
pause_bus(void)
{
	delay_for_interval(5, NSEC_PER_USEC);
}

/*
 * A high bit releases the line; the driver only drives low. A pin found with another function was
 * switched by another owner of these pins (they are QUP1 SE5's) during the transfer; the write takes it
 * back.
 */
static void
line(unsigned pin, bool high)
{
	if ((rd(pin, 0) & TLMM_FUNC_MASK) != 0) {
		pins_taken++;
	}
	wr(pin, 0, input_cfg[pin] | (high ? 0 : OUTPUT));
	pause_bus();
}

static bool
clock_high(void)
{
	line(SCL, true);
	/* The gauge may stretch SCL for 40.08 ms during its own flash update. */
	for (unsigned i = 0; i < 10000; i++) {
		if (rd(SCL, 4) & 1) { return true; }
		pause_bus();
	}
	bus_ok = false;
	return false;
}

static bool
start(void)
{
	line(SDA, true);
	if (!clock_high() || !(rd(SDA, 4) & 1)) { bus_ok = false; return false; }
	line(SDA, false);
	line(SCL, false);
	return true;
}

static void
stop(void)
{
	line(SCL, false);
	line(SDA, false);
	clock_high();
	line(SDA, true);
}

static bool
send_byte(uint8_t value)
{
	for (unsigned bit = 0; bit < 8; bit++) {
		line(SDA, (value & 0x80) != 0);
		if (!clock_high()) { return false; }
		line(SCL, false);
		value <<= 1;
	}
	line(SDA, true);
	if (!clock_high()) { return false; }
	bool acknowledged = !(rd(SDA, 4) & 1);
	line(SCL, false);
	return acknowledged;
}

static uint8_t
read_byte(bool acknowledge)
{
	uint8_t value = 0;
	line(SDA, true);
	for (unsigned bit = 0; bit < 8; bit++) {
		if (!clock_high()) { return 0; }
		value = (value << 1) | (rd(SDA, 4) & 1);
		line(SCL, false);
	}
	line(SDA, !acknowledge);
	clock_high();
	line(SCL, false);
	line(SDA, true);
	return value;
}

static bool
read_word(uint8_t reg, uint16_t *value)
{
	uint8_t low = 0, high = 0;
	bus_ok = true;
	bool acknowledged = start() && send_byte(GAUGE_ADDRESS << 1) && send_byte(reg) &&
	    start() && send_byte((GAUGE_ADDRESS << 1) | 1);
	if (acknowledged) {
		low = read_byte(true);
		high = read_byte(false);
	}
	stop();
	*value = low | ((uint16_t)high << 8);
	return acknowledged && bus_ok;
}

static uint32_t
spmi_wait(vm_offset_t channel)
{
	uint32_t status = 0;
	for (unsigned i = 0; i < 2000; i++) {
		status = *(volatile uint32_t *)(channel + CH_STATUS);
		if (status & (STATUS_DONE | STATUS_DENIED | STATUS_FAILURE | STATUS_DROPPED)) {
			break;
		}
		delay_for_interval(1, NSEC_PER_USEC);
	}
	return status;
}

static bool
spmi_read_reg(struct spmi_peripheral *mod, uint8_t reg, uint8_t *val)
{
	if (!mod->found || mod->chnl_rd == 0) {
		return false;
	}
	annibale_spmi_lock();
	*(volatile uint32_t *)(mod->chnl_rd + CH_CMD) = CMD_OPC(OPC_EXT_READ) | CMD_REG(reg) | 0;
	uint32_t status = spmi_wait(mod->chnl_rd);
	uint32_t data = *(volatile uint32_t *)(mod->chnl_rd + CH_RDATA0);
	annibale_spmi_unlock();

	if ((status & STATUS_DONE) && !(status & (STATUS_DENIED | STATUS_FAILURE | STATUS_DROPPED))) {
		*val = (uint8_t)(data & 0xff);
		return true;
	}
	return false;
}

#include "annibale_charger_policy.inc"
#include "annibale_smc.h"
#include "annibale_charger_probe.h"

/* Forward declarations needed by annibale_charger_mca.inc before trace/power includes. */
static int battery_trace;
static uint32_t trace_refused;
static int battery_power_capture;
static int battery_only;
static bool chg_hv_enabled;
static uint64_t adc5_abs_to_ms(uint64_t abs_time);

#include "annibale_charger_mca.inc"
#include "annibale_charger_hv.inc"
#include "annibale_battery_trace.inc"
#include "annibale_battery_power.inc"
#include "annibale_charger_w62.inc"

/* UCSI may itself have failed during takeover. Only use fresh USB data-port readings. */
bool annibale_charger_data_port(void);
bool
annibale_charger_data_port(void)
{
	int32_t type, vbus;
	return mca_recent(MCA_USB_REAL_TYPE, &type) && (type == XM_SDP || type == XM_CDP) &&
	       mca_recent(MCA_VBUS, &vbus) && vbus > VBUS_PRESENT_UV;
}

/* Maps the SPMI arbiter's windows for the observer reads and finds the QBG and CHGR (the last channel of each). */
static void
spmi_probe(void)
{
	if (arb_core == 0) {
		arb_core = ml_io_map(ARB_CORE_PHYS, ARB_CORE_SIZE);
		arb_cnfg = ml_io_map(ARB_CNFG_PHYS, ARB_CNFG_SIZE);
		arb_obsrvr = ml_io_map(ARB_OBSRV_PHYS, ARB_OBSRV_SIZE);
	}
	if (arb_core == 0 || arb_cnfg == 0 || arb_obsrvr == 0) {
		printf("battery: failed to map SPMI arbiter windows\n");
		return;
	}
	uint32_t arb_version = *(volatile uint32_t *)(arb_core + 0);
	if (arb_version < ARB_VERSION_7) {
		printf("battery: SPMI arbiter version %#x not supported\n", arb_version);
		return;
	}
	uint32_t channels = *(volatile uint32_t *)(arb_core + 4) & 0x7ff;
	if (channels > APID_MAX) {
		channels = APID_MAX;
	}

	for (uint32_t n = 0; n < channels; n++) {
		uint32_t map = *(volatile uint32_t *)(arb_core + APID_MAP(n));
		uint16_t ppid = (map >> 8) & 0xfff;

		if (map == 0 || (ppid != QBG_PPID && ppid != CHGR_PPID)) {
			continue;
		}
		struct spmi_peripheral *mod = ppid == QBG_PPID ? &qbg_mod : &chgr_mod;
		mod->apid = (uint16_t)n;
		mod->ppid = ppid;
		mod->owner = *(volatile uint32_t *)(arb_cnfg + APID_OWNER(n)) & 7;
		mod->found = true;
		mod->chnl_rd = arb_obsrvr + 0x8000UL * ARB_SYSTEM + 0x20UL * n;
		printf("battery: found %s at channel %u (ppid %#05x, owner %u)\n", ppid == QBG_PPID ? "QBG" : "CHGR", n,
		    ppid, mod->owner);
	}
}

/* Fallback SPMI slave 2 qbg@4c00 read if BQ27Z561 I2C sample fails. */
static bool
qbg_read_fallback(uint16_t *soc_pct, uint16_t *vbat_mv, int16_t *ibat_ma)
{
	uint8_t v_lo = 0, v_hi = 0, i_lo = 0, i_hi = 0, soc_raw = 0;

	if (!qbg_mod.found) {
		return false;
	}
	if (!spmi_read_reg(&qbg_mod, 0xa0, &v_lo) || !spmi_read_reg(&qbg_mod, 0xa1, &v_hi) ||
	    !spmi_read_reg(&qbg_mod, 0xa4, &i_lo) || !spmi_read_reg(&qbg_mod, 0xa5, &i_hi) ||
	    !spmi_read_reg(&qbg_mod, 0xb0, &soc_raw)) {
		return false;
	}
	uint16_t v_raw = (uint16_t)v_lo | ((uint16_t)v_hi << 8);
	int16_t  i_raw = (int16_t)((uint16_t)i_lo | ((uint16_t)i_hi << 8));
	uint32_t mv = (uint32_t)(((uint64_t)v_raw * 1953125ULL) / 10000000ULL);
	if (mv < 2800 || mv > 4600) {
		return false;
	}
	*vbat_mv = (uint16_t)mv;
	*ibat_ma = (int16_t)(((int64_t)i_raw * 61035LL) / 1000000LL);
	*soc_pct = soc_raw;
	return true;
}

/*
 * The percentage this phone's own system shows (strategy_fg: report-full-rsoc=9700,
 * soc-proportion=97).
 */
#define SHOWN_FULL_RAW          9700    /* hundredths of a percent */
#define SHOWN_PROPORTION        97

static int
shown_percent(uint32_t remaining_mah, uint32_t full_mah, uint32_t rsoc)
{
	uint32_t raw = full_mah != 0 ? remaining_mah * 10000u / full_mah : rsoc * 100u;
	uint32_t shown = (raw + SHOWN_PROPORTION - 1) / SHOWN_PROPORTION;

	if (raw >= SHOWN_FULL_RAW) {
		return 100;
	}
	return shown > 99 ? 99 : (int)shown;
}

/*
 * The loader's firmware USB drives the DWC3 controller. DCTL.RUN_STOP (bit 31) set with DSTS.USBLNKST
 * (bits 21:18) 0 is a link in ON (L0, high speed) or U0 (SuperSpeed).
 */
static bool
usb_host_link(uint32_t dctl, uint32_t dsts)
{
	return (dctl & (1u << 31)) != 0 && ((dsts >> 18) & 0x0fu) == 0;
}

extern bool annibale_usb_native_link_state(bool *attached_out, uint32_t *link_out);
bool annibale_usb_host_attached(uint32_t *link);

bool
annibale_usb_host_attached(uint32_t *link)
{
	bool native_attached = false;
	if (annibale_usb_native_link_state(&native_attached, link)) {
		return native_attached;
	}
	if (dwc3_dev == 0) {
		*link = 0xff;
		return true;
	}
	uint32_t dctl = *(volatile uint32_t *)(dwc3_dev + 0x704);
	uint32_t dsts = *(volatile uint32_t *)(dwc3_dev + 0x70c);

	*link = (dsts >> 18) & 0x0fu;
	return usb_host_link(dctl, dsts);
}

static bool
external_power(bool vbus_now, bool vbus_known, int32_t vbus_uv, bool gone, int32_t current_ua, bool host_link)
{
	bool vbus = vbus_uv > VBUS_PRESENT_UV;

	if (gone && !(vbus_now && vbus)) {
		return false;
	}
	if (current_ua >= CHARGE_FLOW_UA) {
		return true;
	}
	if (vbus_now || vbus_known) {
		return vbus;
	}
	return host_link;
}

static int32_t
charge_status(bool external, int32_t chgr, int32_t current_ua, int percent)
{
	bool charging;

	if (!external) {
		return 2;       /* DISCHARGING */
	}
	if (chgr >= CHGR_INHIBIT && chgr <= CHGR_DISABLE) {
		charging = chgr >= CHGR_TRICKLE && chgr <= CHGR_TAPER;
	} else {
		charging = current_ua >= CHARGE_FLOW_UA;
	}
	if (charging) {
		return 1;       /* CHARGING */
	}
	return percent >= 100 ? 4 : 3;  /* FULL, NOT_CHARGING */
}

#include "annibale_battery_gauge.inc"

#define SAMPLE_MS               5000
#define SAMPLE_REST_MS          30000
#define SAMPLE_SOON_MS          1000
#define SAMPLE_GAP_MS           250
#define CHGR_POLL_MS            500
static bool battery_soon;

/* Do not send the first reading into the 5 s / resting 30 s wait after
 * a transient boot failure. Bound the extra attempts even on a dead bus. */
#define SAMPLE_BOOT_RETRIES     3
static uint32_t
sample_interval(bool sampled, bool soon, unsigned *boot_retries)
{
	if (sampled) {
		*boot_retries = 0;
		return soon ? SAMPLE_SOON_MS : SAMPLE_MS;
	}
	if (*boot_retries > 0) {
		(*boot_retries)--;
		return SAMPLE_SOON_MS;
	}
	return SAMPLE_MS;
}

static void
sample_note_invalid(void)
{
	lck_mtx_lock(&pmic_glink_lock);
	pmic_glink_state.diag_temp_valid = false;
	pmic_glink_state.bypass_confirmed = false;
	pmic_glink_state.diag_fsm = (pmic_glink_state.fault_mask & CHG_FAULT_ISOLATE_MASK) != 0 ||
	    pmic_glink_state.stop_unconfirmed ? CHG_STATE_FAULT : CHG_STATE_HOLD;
	lck_mtx_unlock(&pmic_glink_lock);
	pmic_glink_poll_and_control(NULL);
	pmic_glink_hv_fallback_if_active();

	lck_mtx_lock(&pmic_glink_lock);
	uint32_t faults = pmic_glink_state.fault_mask |
	    (pmic_glink_state.stop_unconfirmed ? CHG_FAULT_STOP_UNCONF : 0u);
	enum charger_fsm_state fsm = (faults & (CHG_FAULT_ISOLATE_MASK | CHG_FAULT_STOP_UNCONF | CHG_FAULT_CP_SHUTDOWN)) != 0 ?
	    CHG_STATE_FAULT : CHG_STATE_HOLD;
	pmic_glink_state.diag_fsm = fsm;
	bool chg_en = pmic_glink_state.applied_set &&
	    pmic_glink_state.applied_gen == pmic_glink_state.glink_gen &&
	    pmic_glink_state.applied.enable;
	uint32_t supply_gen = pmic_glink_state.supply_gen;
	lck_mtx_unlock(&pmic_glink_lock);

	struct annibale_power_hud hud = power_hud_snap;
	if (hud.size == 0) {
		hud.ibus_ma = -1;
		hud.xm_type = -1;
	}
	hud.supply_gen = supply_gen;
	hud.fsm = (uint8_t)fsm;
	hud.flags &= ~(POWER_HUD_FLAG_VALID | POWER_HUD_FLAG_SUSP_SETTLED |
	    POWER_HUD_FLAG_CHG_ENABLED | POWER_HUD_FLAG_FAULT | POWER_HUD_FLAG_SUSP_REQ);
	if (chg_en) {
		hud.flags |= POWER_HUD_FLAG_CHG_ENABLED;
	}
	if ((faults & CHG_FAULT_STOP_MASK) != 0 || fsm == CHG_STATE_FAULT) {
		hud.flags |= POWER_HUD_FLAG_FAULT;
	}
	if (os_atomic_load(&battery_only, relaxed) != 0 || (faults & CHG_FAULT_ISOLATE_MASK) != 0) {
		hud.flags |= POWER_HUD_FLAG_SUSP_REQ;
	}
	power_hud_publish(&hud);
}

static uint64_t
adc5_abs_to_ms(uint64_t abs_time)
{
	if (abs_time == 0ULL) {
		return 0ULL;
	}
	uint64_t ns = 0;
	absolutetime_to_nanoseconds(abs_time, &ns);
	uint64_t ms = ns / NSEC_PER_MSEC;
	return ms != 0ULL ? ms : 1ULL;
}

/*
 * Stage 2 observe-only SPMI ADC5 charging thermistor telemetry and shadow
 * dual-NTC connector antiburn evaluation.
 *
 * Must be called strictly outside pmic_glink_lock because annibale_adc5_read()
 * acquires sleepable adc5_sdam_mtx. When pmic_adc5=0/1 (inactive), the first
 * call returns immediately with zero MMIO and clears shadow antiburn baselines.
 * Never latches CHG_FAULT_ANTIBURN or writes GPIO9 before K90 scaling audit.
 */
static void
stage2_adc5_observe_unlocked(bool usb_online)
{
	static const enum annibale_adc5_chan_id chans[5] = {
		ANN_ADC5_USB_THERM,      /* 0x747 pmih010x_usb_therm (conn_therm) */
		ANN_ADC5_CONN_THERM2,    /* 0x14b pm8550_conn_therm2 (conn_therm2) */
		ANN_ADC5_QUIET_THERM,    /* 0x74a pmih010x_quiet_therm */
		ANN_ADC5_CHARGER_THERM0, /* 0x046 pmk8550_charger_therm0 */
		ANN_ADC5_CHG_TEMP,       /* 0x710 pmih010x_chg_temp */
	};
	static struct charger_antiburn_state ab_state;
	uint8_t valid_mask = 0;
	int32_t mc[5] = { 0, 0, 0, 0, 0 };
	uint16_t raw_ntc[2] = { 0, 0 };
	uint64_t ntc_ms[2] = { 0, 0 };
	enum annibale_adc5_err last_err = ANN_ADC5_OK;
	bool inactive = false;

	for (unsigned i = 0; i < 5u; i++) {
		struct annibale_adc5_reading r;
		enum annibale_adc5_err err = annibale_adc5_read(chans[i], &r);

		if (err == ANN_ADC5_ERR_INVAL || err == ANN_ADC5_ERR_NOT_OWNER ||
		    err == ANN_ADC5_ERR_QUARANTINED) {
			inactive = true;
			last_err = err;
			break;
		}
		if (err == ANN_ADC5_OK && r.valid) {
			valid_mask |= (uint8_t)(1u << i);
			mc[i] = r.temp_mc;
			if (i < 2u) {
				raw_ntc[i] = r.raw_code;
				ntc_ms[i] = adc5_abs_to_ms(r.completed_at);
			}
		} else if (err != ANN_ADC5_OK) {
			last_err = err;
		}
	}

	if (inactive) {
		charger_antiburn_init(&ab_state);
		lck_mtx_lock(&pmic_glink_lock);
		pmic_glink_state.diag_adc5_active = false;
		pmic_glink_state.diag_adc5_err = (int8_t)last_err;
		pmic_glink_state.diag_adc5_valid_mask = 0;
		bzero(pmic_glink_state.diag_adc5_mc, sizeof(pmic_glink_state.diag_adc5_mc));
		bzero(pmic_glink_state.diag_adc5_raw, sizeof(pmic_glink_state.diag_adc5_raw));
		pmic_glink_state.diag_ab_active = false;
		pmic_glink_state.diag_ab_hv_allowed = false;
		pmic_glink_state.diag_ab_hot_valid = false;
		pmic_glink_state.diag_ab_rate_valid = false;
		pmic_glink_state.diag_ab_reason = 0;
		pmic_glink_state.diag_ab_hot_ch = 0;
		pmic_glink_state.diag_ab_hot_c = 0;
		pmic_glink_state.diag_ab_rate_cs = 0;
		lck_mtx_unlock(&pmic_glink_lock);
		return;
	}

	struct charger_antiburn_input ab_in;
	struct charger_antiburn_decision ab_dec;
	bzero(&ab_in, sizeof(ab_in));
	ab_in.ntc_valid[0] = (valid_mask & (1u << 0)) != 0u;
	ab_in.ntc_mc[0] = mc[0];
	ab_in.ntc_ms[0] = ntc_ms[0];
	ab_in.ntc_valid[1] = (valid_mask & (1u << 1)) != 0u;
	ab_in.ntc_mc[1] = mc[1];
	ab_in.ntc_ms[1] = ntc_ms[1];
	if ((valid_mask & (1u << 2)) != 0u) {
		ab_in.board_valid = true;
		ab_in.board_mc = mc[2];
	} else if ((valid_mask & (1u << 3)) != 0u) {
		ab_in.board_valid = true;
		ab_in.board_mc = mc[3];
	}
	ab_in.usb_online = usb_online;
	charger_antiburn_step(&ab_state, &ab_in, &ab_dec);

	lck_mtx_lock(&pmic_glink_lock);
	pmic_glink_state.diag_adc5_active = true;
	pmic_glink_state.diag_adc5_err = (int8_t)last_err;
	pmic_glink_state.diag_adc5_valid_mask = valid_mask;
	memcpy(pmic_glink_state.diag_adc5_mc, mc, sizeof(mc));
	memcpy(pmic_glink_state.diag_adc5_raw, raw_ntc, sizeof(raw_ntc));
	pmic_glink_state.diag_ab_active = ab_dec.active;
	pmic_glink_state.diag_ab_hv_allowed = ab_dec.hv_allowed;
	pmic_glink_state.diag_ab_hot_valid = ab_dec.hot_valid;
	pmic_glink_state.diag_ab_rate_valid = ab_dec.rate_valid;
	pmic_glink_state.diag_ab_reason = (uint8_t)ab_dec.trigger_reason;
	pmic_glink_state.diag_ab_hot_ch = ab_dec.hot_channel;
	pmic_glink_state.diag_ab_hot_c = ab_dec.hot_temp_c;
	pmic_glink_state.diag_ab_rate_cs = ab_dec.hot_rate_cs;
	lck_mtx_unlock(&pmic_glink_lock);
}

static bool
sample(void)
{
	static const uint8_t registers[] = {0x2c, 0x08, 0x0c, 0x06, 0x10, 0x12, 0x3c, 0x2a};
	uint16_t values[sizeof(registers)] = {0};
	uint16_t traced[TRACE_REGISTERS] = {0};
	bool traced_ok = false;
	bool susp_before = false;
	unsigned count = 0;

	lck_mtx_lock(&pmic_glink_lock);
	susp_before = pmic_glink_state.applied_set &&
	    pmic_glink_state.applied_gen == pmic_glink_state.glink_gen &&
	    pmic_glink_state.applied.input_suspend;
	lck_mtx_unlock(&pmic_glink_lock);
	for (unsigned pin = 0; pin < 2; pin++) {
		saved_cfg[pin] = rd(pin, 0);
		saved_io[pin] = rd(pin, 4) & 2;
		input_cfg[pin] = (saved_cfg[pin] & ~(0x3fu | OUTPUT)) | 3;
		wr(pin, 0, input_cfg[pin]);
		wr(pin, 4, 0);
	}
	/* Only take an idle bus; the charge pump at 0x6e shares these pins. */
	if ((rd(SDA, 4) & 1) && (rd(SCL, 4) & 1)) {
		for (; count < sizeof(registers); count++) {
			if (!gauge_word(registers[count], &values[count])) {
				values[count] = 0;
				break;
			}
		}
		if (count == sizeof(registers) && battery_trace) {
			traced_ok = true;
			for (unsigned i = 0; i < TRACE_REGISTERS && traced_ok; i++) {
				traced_ok = gauge_word(trace_registers[i], &traced[i]);
			}
		}
	}
	gauge_health(values, count == sizeof(registers) && (!battery_trace || traced_ok));
	line(SDA, true);
	line(SCL, true);
	for (unsigned pin = 0; pin < 2; pin++) {
		wr(pin, 4, saved_io[pin]);
		wr(pin, 0, saved_cfg[pin]);
	}
	uint16_t fb_soc = 0, fb_mv = 0;
	if (count != sizeof(registers)) {
		int16_t fb_ma = 0;
		/* Keep the secondary gauge check on partial reads, but never mix
		 * its SOC, voltage or current into an already complete BQ quartet.
		 * Without the fourth BQ word no source can supply temperature. */
		if (count < 4 || !qbg_read_fallback(&fb_soc, &fb_mv, &fb_ma) || fb_soc > 100) {
			printf("battery: BQ27Z561 read failed at command %#x (%u completed)\n", registers[count], count);
			sample_note_invalid();
			return false;
		}
	}
	/* Without an RM/FCC pair the BQ RSOC alone drives the display.
	 * Opposite endpoints on the two gauges warrant a fresh read. */
	bool split_endpoints = values[5] == 0 && count != sizeof(registers) &&
	    ((values[0] == 0 && fb_soc * 100u >= SHOWN_FULL_RAW) ||
	    (values[0] * 100u >= SHOWN_FULL_RAW && fb_soc == 0));
	if (split_endpoints || !gauge_values_valid(values)) {
		printf("battery: BQ27Z561 invalid sample: SOC=%u voltage=%u temperature=%u RM=%u FCC=%u DC=%u\n",
		    values[0], values[1], values[3], values[4], values[5], values[6]);
		sample_note_invalid();
		return false;
	}
	struct annibale_battery_state state = {0};
	state.size = sizeof(state);
	int percent = shown_percent(values[4], values[5], values[0]);
	state.percent_hundredths = percent * 100;
	state.voltage_uv = values[1] * 1000;
	state.current_ua = (int16_t)values[2] * 1000;
	/* BQ Temperature() is in 0.1 K; the published value is in 0.01 degrees C. */
	state.temperature_hundredths = values[3] * 10 - 27315;
	state.present = 1;
	static struct charge_latch latch = { .band = -1 };
	struct charge_limits limits;
	int32_t type = XM_UNKNOWN, pdo_ma = 0, prev_vbus_uv = 0;
	lck_mtx_lock(&pmic_glink_lock);
	uint32_t session = pmic_glink_state.glink_gen, supply = pmic_glink_state.supply_gen;
	lck_mtx_unlock(&pmic_glink_lock);
	bool prev_type_valid = mca_recent(MCA_USB_REAL_TYPE, &type);
	if (!prev_type_valid) {
		type = XM_UNKNOWN;
	}
	bool prev_pdo_valid = mca_recent(MCA_PDOS, &pdo_ma);
	if (!prev_pdo_valid) {
		pdo_ma = 0;
	}
	bool prev_vbus_valid = mca_recent(MCA_VBUS, &prev_vbus_uv);
	struct mca_pdo_table prev_pdos;
	mca_copy_pdos(&prev_pdos);
	bool prev_vbus_5v = prev_vbus_valid && prev_vbus_uv > VBUS_PRESENT_UV &&
	    prev_vbus_uv <= CHARGE_PD_5V_MAX_UV;
	bool pdo0_is_5v = pdo_ma > 0 && prev_pdos.slots[0].valid && !prev_pdos.slots[0].is_pps &&
	    prev_pdos.slots[0].min_mv >= 4500u && prev_pdos.slots[0].max_mv <= 5500u;
	uint32_t faults = mca_fault_mask_snapshot();
	struct annibale_smc_charge_limit chls = { 0 };
	annibale_smc_get_charge_limit(&chls);
	struct charger_chls_eval chls_eval;
	/* Preserve the stricter limit on a partial read: QBG must not lift
	 * a charge hold or mask an overvoltage reported by either gauge. */
	int limit_percent = values[5] == 0 && fb_soc > values[0] ? shown_percent(0, 0, fb_soc) : percent;
	int32_t limit_mv = fb_mv > values[1] ? fb_mv : values[1];
	charger_chls_evaluate(chls.written != 0u, chls.soc, chls.flags, limit_percent, true, battery_only != 0,
	    &chls_eval);
	uint32_t hv_icl_cap_ma = 0u;
	bool hv_hold_9v_cap = pmic_glink_hv_precheck_icl_cap(state.temperature_hundredths, type, &prev_pdos,
	    faults, chls_eval.reason == CHARGER_HOLD_CHLS_LIMIT, battery_only != 0,
	    prev_vbus_valid, prev_vbus_uv, &hv_icl_cap_ma);
	bool prev_ext = prev_vbus_valid ? (prev_vbus_uv > VBUS_PRESENT_UV) : (annibale_battery_external() != 0);
	struct charger_contract prev_contract;
	charger_select_contract(prev_ext && !mca_otg_sourcing(), prev_vbus_valid, prev_vbus_uv,
	    prev_type_valid, type, prev_pdo_valid ? &prev_pdos : NULL, &prev_contract);
	struct charge_policy_constraints policy_c = {
		.confirmed_volt_mv = (!hv_hold_9v_cap && prev_vbus_5v && pdo0_is_5v) ? CHARGE_PD_5V_MV : 0u,
		.port_icl_cap_ma = hv_hold_9v_cap ? hv_icl_cap_ma : 0u,
		.fault_mask = faults,
		.battery_only = battery_only != 0,
		.force_stop = chls_eval.reason == CHARGER_HOLD_CHLS_LIMIT,
	};
	charge_limits_for_ex(state.temperature_hundredths, limit_mv, type, pdo_ma, &policy_c,
	    &latch, &limits);
	bool bypass_requested = w62_evaluate_step(state.temperature_hundredths, limit_percent,
	    prev_ext, &prev_contract, &limits);
	uint64_t asked = mach_absolute_time();
	pmic_glink_poll_and_control(&limits);
	uint32_t dctl = 0, dsts = 0;
	if (dwc3_dev != 0) {
		dctl = *(volatile uint32_t *)(dwc3_dev + 0x704);
		dsts = *(volatile uint32_t *)(dwc3_dev + 0x70c);
	}
	bool host_link = usb_host_link(dctl, dsts);
	int32_t vbus_uv = 0, chgr = 0, type_now = XM_UNKNOWN, pdo_now = 0;
	bool vbus_now = mca_since(MCA_VBUS, asked, &vbus_uv);
	bool vbus_known = mca_recent(MCA_VBUS, &vbus_uv);
	bool chgr_now = mca_since(MCA_CHG_STATUS, asked, &chgr);
	if (!chgr_now && !mca_recent(MCA_CHG_STATUS, &chgr)) {
		chgr = -1;
	}
	bool type_answered = mca_since(MCA_USB_REAL_TYPE, asked, &type_now);
	bool otg_sourcing = mca_otg_sourcing();
	bool gone = (type_answered && type_now == XM_UNKNOWN && chgr_now && chgr == CHGR_DISABLE) ||
	    otg_sourcing;
	state.external = (otg_sourcing && state.current_ua < CHARGE_FLOW_UA) ? 0 :
	    external_power(vbus_now, vbus_known, vbus_uv, gone, state.current_ua, host_link);
	state.status = charge_status(state.external, chgr, state.current_ua, percent);

	static int32_t was_external = -1, was_status = -1;
	bool vbus_safe = (vbus_now || vbus_known) && vbus_uv <= VBUS_PRESENT_UV;
	if (!state.external && was_external != 0) {
		mca_invalidate_supply(vbus_safe);
	} else if (!state.external && vbus_safe) {
		mca_note_detached_vbus_safe();
	}
	bool pdo_answered = mca_since(MCA_PDOS, asked, &pdo_now);
	bool retry_write = false;
	lck_mtx_lock(&pmic_glink_lock);
	retry_write = pmic_glink_state.tx_fn != NULL &&
	    (pmic_glink_state.stop_unconfirmed ||
	    ((state.external != 0 || (pmic_glink_state.fault_mask & CHG_FAULT_ISOLATE_MASK) != 0) &&
	    !pmic_glink_state.applied_set));
	lck_mtx_unlock(&pmic_glink_lock);
	bool now_vbus_5v = vbus_now && vbus_uv > VBUS_PRESENT_UV && vbus_uv <= CHARGE_PD_5V_MAX_UV;
	battery_soon = state.external != was_external || state.status != was_status ||
	    (type_answered && type_now != type) || (pdo_answered && pdo_now != pdo_ma) ||
	    (vbus_now && now_vbus_5v != prev_vbus_5v) || retry_write;
	was_external = state.external;
	was_status = state.status;

	int32_t cur_type = type_now;
	bool cur_type_valid = type_answered;
	if (!cur_type_valid && state.external) {
		cur_type_valid = mca_recent(MCA_USB_REAL_TYPE, &cur_type);
	}
	struct mca_pdo_table pdos;
	mca_copy_pdos(&pdos);
	struct charger_contract contract;
	charger_select_contract(state.external != 0, vbus_now || vbus_known, vbus_uv, cur_type_valid, cur_type,
	    &pdos, &contract);

	if (state.external) {
		state.usb_type = charger_xm_to_usb_type(cur_type_valid, cur_type, host_link);
		if (contract.confirmed) {
			state.usb_voltage_uv = (int32_t)(contract.voltage_mv * 1000u);
			state.usb_current_ua = (int32_t)(contract.current_ma * 1000u);
		} else {
			state.usb_voltage_uv = 0;
			state.usb_current_ua = 0;
		}
	}
	stage2_adc5_observe_unlocked(state.external != 0);
	faults = mca_fault_mask_snapshot();
	if (pmic_glink_hv_step(state.external != 0, otg_sourcing, state.temperature_hundredths,
	    cur_type_valid, cur_type, &pdos, vbus_now || vbus_known, vbus_uv, limits.enable,
	    chls_eval.reason == CHARGER_HOLD_CHLS_LIMIT, faults)) {
		battery_soon = true;
	}
	uint64_t recent_win = 0, hud_now = mach_absolute_time(), recent_min;
	nanoseconds_to_absolutetime(MCA_RECENT_NS, &recent_win);
	recent_min = hud_now > recent_win ? hud_now - recent_win : 0;

	lck_mtx_lock(&pmic_glink_lock);
	pmic_glink_state.diag_temp_valid = true;
	pmic_glink_state.diag_contract = contract;
	pmic_glink_state.diag_chls_written = chls.written;
	pmic_glink_state.diag_chls_soc = chls.soc;
	pmic_glink_state.diag_chls_flags = chls.flags;
	pmic_glink_state.diag_chls_gen = chls.gen;
	pmic_glink_state.diag_chls_hold = chls_eval.reason == CHARGER_HOLD_CHLS_LIMIT;
	enum charger_fsm_state fsm = charger_fsm_evaluate(state.external != 0, true, cur_type_valid, cur_type,
	    limits.enable, faults, &pmic_glink_state.diag_cp);
	pmic_glink_state.diag_fsm = fsm;
	uint32_t cur_gen = pmic_glink_state.glink_gen;
	uint32_t hud_supply_gen = pmic_glink_state.supply_gen;
	bool app_ok = pmic_glink_state.applied_set && pmic_glink_state.applied_gen == cur_gen;
	bool susp_after = app_ok && pmic_glink_state.applied.input_suspend;
	bool chg_en = app_ok && pmic_glink_state.applied.enable;
	/* A stop request is not a bypass acknowledgement. Require a matching
	 * session, applied stop and fresh charger readings before reporting it. */
	bool budget_ok = w62_policy.bypass_reason == ANN_CHG_BYPASS_RSN_MANUAL ||
	    (type_answered && type_now == type && contract.confirmed && prev_contract.confirmed &&
	    (type < XM_PD || type > XM_PPS || pdo_answered) &&
	    contract.voltage_mv == prev_contract.voltage_mv && contract.current_ma == prev_contract.current_ma);
	pmic_glink_state.bypass_confirmed = bypass_requested && budget_ok &&
	    session == cur_gen && supply == hud_supply_gen && app_ok && !chg_en && !susp_after &&
	    !pmic_glink_state.stop_unconfirmed && (pmic_glink_state.fault_mask & CHG_FAULT_STOP_MASK) == 0 &&
	    state.external && !otg_sourcing && vbus_now && vbus_uv > VBUS_PRESENT_UV &&
	    chgr_now && chgr >= CHGR_INHIBIT && chgr <= CHGR_DISABLE &&
	    state.status != 1 && state.current_ua < CHARGE_FLOW_UA;
	struct mca_answer vbus_ans = pmic_glink_state.mca[MCA_VBUS];
	struct mca_answer ibus_ans = pmic_glink_state.mca[MCA_IBUS];
	lck_mtx_unlock(&pmic_glink_lock);

	bool hud_vbus_ok = vbus_ans.valid && vbus_ans.gen == cur_gen && vbus_ans.at != 0 &&
	    vbus_ans.result == 0 && vbus_ans.at >= recent_min;
	bool hud_ibus_ok = ibus_ans.valid && ibus_ans.gen == cur_gen && ibus_ans.at != 0 &&
	    ibus_ans.result == 0 && ibus_ans.at >= recent_min && ibus_ans.value >= 0;
	uint64_t bus_at = (hud_vbus_ok && hud_ibus_ok) ?
	    (vbus_ans.at < ibus_ans.at ? vbus_ans.at : ibus_ans.at) : (hud_vbus_ok ? vbus_ans.at : 0ULL);
	uint32_t hud_flags = POWER_HUD_FLAG_VALID;
	if (state.external != 0) {
		hud_flags |= POWER_HUD_FLAG_PHYS_EXTERNAL;
	}
	if (limits.input_suspend || os_atomic_load(&battery_only, relaxed) != 0) {
		hud_flags |= POWER_HUD_FLAG_SUSP_REQ;
	}
	if (susp_before && susp_after) {
		hud_flags |= POWER_HUD_FLAG_SUSP_SETTLED;
	}
	if (chg_en) {
		hud_flags |= POWER_HUD_FLAG_CHG_ENABLED;
	}
	if (hud_vbus_ok) {
		hud_flags |= POWER_HUD_FLAG_VBUS_VALID;
	}
	if (hud_ibus_ok) {
		hud_flags |= POWER_HUD_FLAG_IBUS_VALID;
	}
	if ((faults & CHG_FAULT_STOP_MASK) != 0 || fsm == CHG_STATE_FAULT) {
		hud_flags |= POWER_HUD_FLAG_FAULT;
	}
	struct annibale_power_hud hud = {
		.sample_at = asked,
		.bus_at = bus_at,
		.supply_gen = hud_supply_gen,
		.soc_pct = percent < 0 ? 0 : (percent > 100 ? 100 : percent),
		.vbat_mv = (int32_t)values[1],
		.ibat_ma = (int32_t)(int16_t)values[2],
		.temp_c = (state.temperature_hundredths + (state.temperature_hundredths < 0 ? -50 : 50)) / 100,
		.vbus_mv = hud_vbus_ok ? (vbus_ans.value / 1000) : 0,
		.ibus_ma = hud_ibus_ok ? (ibus_ans.value / 1000) : -1,
		.flags = hud_flags,
		.status = (uint8_t)state.status,
		.fsm = (uint8_t)fsm,
		.xm_type = (cur_type_valid && cur_type >= 0 && cur_type < XM_TYPES) ? (int8_t)cur_type : (int8_t)-1,
	};
	power_hud_publish(&hud);

	state.charge_uah = count > 4 ? values[4] * 1000 : -1;
	state.full_uah = values[5] * 1000;
	state.design_uah = values[6] * 1000;
	state.cycles = count > 7 ? values[7] : -1;
	battery_usage_sample(count == sizeof(registers) ? &state : NULL);
	annibale_battery_report(&state);
	if (os_atomic_load(&battery_power_capture, relaxed)) {
		battery_power_sample(asked, values[0], &state);
	}
	battery_trace_sample(values, traced_ok ? traced : NULL, &state, vbus_now ? 2 : vbus_known, dctl, dsts);
	int magnitude = state.temperature_hundredths < 0 ? -state.temperature_hundredths : state.temperature_hundredths;
	printf("battery: BQ27Z561 SOC=%u%% V=%u mV I=%d mA T=%s%d.%02d C\n", values[0], values[1],
	    (int16_t)values[2], state.temperature_hundredths < 0 ? "-" : "", magnitude / 100, magnitude % 100);
	return true;
}

static void
bus_reinit(void)
{
	for (unsigned pin = 0; pin < 2; pin++) {
		saved_cfg[pin] = rd(pin, 0);
		saved_io[pin] = rd(pin, 4) & 2;
		input_cfg[pin] = (saved_cfg[pin] & ~(0x3fu | OUTPUT)) | 3;
		wr(pin, 0, input_cfg[pin]);
		wr(pin, 4, 0);
	}
	line(SDA, true);
	for (unsigned i = 0; i < 9; i++) {
		line(SCL, false);
		pause_bus();
		line(SCL, true);
		pause_bus();
		if (rd(SDA, 4) & 1) break;
	}
	stop();
	for (unsigned pin = 0; pin < 2; pin++) {
		wr(pin, 4, saved_io[pin]);
		wr(pin, 0, saved_cfg[pin]);
	}
	delay_for_interval(100, NSEC_PER_MSEC);
}

/*
 * Stage 2 read-only I2C helpers on QUP1 SE5 (GPIO52/53) and TLMM GPIO68/110.
 * Strictly zero writes to Charge Pump registers, GPIO68/110, or BQ Data Flash.
 */
#define TLMM_BASE_PHYS          0x0f100000UL
#define TLMM_PIN_PHYS(n)        (TLMM_BASE_PHYS + 0x1000UL * (unsigned long)(n))

static bool
i2c_read_reg_byte(uint8_t addr7, uint8_t reg, uint8_t *val)
{
	uint8_t b = 0;

	bus_ok = true;
	bool acknowledged = start() && send_byte((uint8_t)(addr7 << 1)) && send_byte(reg) &&
	    start() && send_byte((uint8_t)((addr7 << 1) | 1u));
	if (acknowledged) {
		b = read_byte(false);
	}
	stop();
	if (val != NULL) {
		*val = b;
	}
	return acknowledged && bus_ok;
}

static bool
se5_bus_acquire(void)
{
	for (unsigned pin = 0; pin < 2; pin++) {
		saved_cfg[pin] = rd(pin, 0);
		saved_io[pin] = rd(pin, 4) & 2;
		input_cfg[pin] = (saved_cfg[pin] & ~(0x3fu | OUTPUT)) | 3;
		wr(pin, 0, input_cfg[pin]);
		wr(pin, 4, 0);
	}
	return (rd(SDA, 4) & 1) != 0 && (rd(SCL, 4) & 1) != 0;
}

static void
se5_bus_release(void)
{
	line(SDA, true);
	line(SCL, true);
	for (unsigned pin = 0; pin < 2; pin++) {
		wr(pin, 4, saved_io[pin]);
		wr(pin, 0, saved_cfg[pin]);
	}
}

/* Standard BQ27Z561 AltManufacturerAccess (0x3e) read-only block query (SLUUBO7). */
static bool
bq_mac_read_block(uint16_t subcmd, uint8_t raw[BQ27Z561_MAC_RAW_LEN])
{
	bool ok = false;

	if (se5_bus_acquire()) {
		bus_ok = true;
		ok = start() && send_byte((uint8_t)(GAUGE_ADDRESS << 1)) &&
		    send_byte(BQ27Z561_REG_ALT_MAC) &&
		    send_byte((uint8_t)(subcmd & 0xffu)) &&
		    send_byte((uint8_t)((subcmd >> 8) & 0xffu));
		stop();
		ok = ok && bus_ok;
	}
	se5_bus_release();
	if (!ok) {
		return false;
	}
	/* Release SE5 pins during the 4 ms gauge MAC preparation window. */
	delay_for_interval(4, NSEC_PER_MSEC);

	ok = false;
	if (se5_bus_acquire()) {
		bus_ok = true;
		ok = start() && send_byte((uint8_t)(GAUGE_ADDRESS << 1)) &&
		    send_byte(BQ27Z561_REG_ALT_MAC) &&
		    start() && send_byte((uint8_t)((GAUGE_ADDRESS << 1) | 1u));
		if (ok) {
			for (unsigned i = 0; i < BQ27Z561_MAC_RAW_LEN; i++) {
				raw[i] = read_byte(i + 1u < BQ27Z561_MAC_RAW_LEN);
			}
		}
		stop();
		ok = ok && bus_ok;
	}
	se5_bus_release();
	return ok;
}

/*
 * One-shot Stage 2 read-only hardware probe run once in battery_thread after
 * the first valid BQ27Z561 sample: identifies cell vendor (ATL vs LWN) and
 * reads Charge Pump 0x6e status without any CP or GPIO110/68 writes.
 */
static void
stage2_probe_once(void)
{
	uint8_t raw[BQ27Z561_MAC_RAW_LEN];
	struct bq_mac_block blk;
	enum bq_cell_vendor vendor = BQ_CELL_UNKNOWN;
	char dev_name[9];

	memset(dev_name, 0, sizeof(dev_name));
	if (bq_mac_read_block(BQ27Z561_MAC_CMD_CELL_VENDOR, raw) &&
	    bq27z561_mac_validate(BQ27Z561_MAC_CMD_CELL_VENDOR, raw, &blk)) {
		vendor = bq27z561_decode_cell_vendor(&blk);
	}
	if (bq_mac_read_block(BQ27Z561_MAC_CMD_DEVICE_NAME, raw) &&
	    bq27z561_mac_validate(BQ27Z561_MAC_CMD_DEVICE_NAME, raw, &blk)) {
		(void)bq27z561_decode_device_name(&blk, dev_name);
	}

	struct cp_readonly_raw cp_raw;
	struct cp_probe_result cp_res;
	uint8_t errhl_reg = 0, int_reg = 0;
	enum cp_errorhl_stat errhl = CP_ERRORHL_NONE;

	memset(&cp_raw, 0, sizeof(cp_raw));
	cp_raw.i2c_addr = CP_I2C_ADDR_DEFAULT;

	vm_offset_t gpio_nlpm = ml_io_map(TLMM_PIN_PHYS(CP_TLMM_GPIO_NLPM), 0x1000);
	vm_offset_t gpio_int = ml_io_map(TLMM_PIN_PHYS(CP_TLMM_GPIO_INT), 0x1000);
	if (gpio_nlpm != 0) {
		cp_raw.nlpm_gpio110_known = true;
		cp_raw.nlpm_gpio110_high = ((*(volatile uint32_t *)(gpio_nlpm + 4)) & 1u) != 0u;
	}
	if (gpio_int != 0) {
		cp_raw.int_gpio68_known = true;
		cp_raw.int_gpio68_high = ((*(volatile uint32_t *)(gpio_int + 4)) & 1u) != 0u;
	}

	if (se5_bus_acquire()) {
		if (i2c_read_reg_byte(cp_raw.i2c_addr, CP_REG_DEVICE_ID, &cp_raw.reg_6e_id)) {
			cp_raw.id_acked = true;
			enum cp_chip_kind kind = cp_probe_classify_id(cp_raw.reg_6e_id);
			if (kind != CP_CHIP_UNKNOWN) {
				cp_raw.enable_reg_ok = i2c_read_reg_byte(cp_raw.i2c_addr,
				    cp_enable_read_reg_for(kind), &cp_raw.enable_reg_val);
				cp_raw.mode_reg_ok = i2c_read_reg_byte(cp_raw.i2c_addr,
				    CP_REG_WORK_MODE, &cp_raw.mode_reg_val);
				if (i2c_read_reg_byte(cp_raw.i2c_addr, CP_REG_ERRORHL_STAT, &errhl_reg)) {
					errhl = cp_decode_errorhl_stat(errhl_reg);
				}
				(void)i2c_read_reg_byte(cp_raw.i2c_addr, CP_REG_INT_STAT, &int_reg);
			}
		}
	}
	se5_bus_release();
	cp_probe_decode_readonly(&cp_raw, &cp_res);

	const char *vname = bq27z561_cell_vendor_name(vendor);
	lck_mtx_lock(&pmic_glink_lock);
	pmic_glink_state.diag_stage2_probed = true;
	pmic_glink_state.diag_cell_vendor = (uint8_t)vendor;
	strlcpy(pmic_glink_state.diag_cell_name, vname, sizeof(pmic_glink_state.diag_cell_name));
	strlcpy(pmic_glink_state.diag_dev_name, dev_name, sizeof(pmic_glink_state.diag_dev_name));
	pmic_glink_state.diag_cp_probe_status = (uint8_t)cp_res.status;
	pmic_glink_state.diag_cp_nlpm_high = cp_res.nlpm_high;
	pmic_glink_state.diag_cp_int_high = cp_res.int_high;
	pmic_glink_state.diag_cp_errorhl = (uint8_t)errhl;
	pmic_glink_state.diag_cp_int_reg = int_reg;
	pmic_glink_state.diag_cp.present = (cp_res.status == CP_PROBE_READY_IDENTIFIED);
	pmic_glink_state.diag_cp.enabled = cp_res.chg_enabled;
	pmic_glink_state.diag_cp.chip_id = cp_res.chip_id;
	pmic_glink_state.diag_cp.mode_valid = cp_res.work_mode_valid;
	pmic_glink_state.diag_cp.mode = cp_res.work_mode_valid ? (int8_t)cp_res.work_mode : (int8_t)CP_MODE_UNKNOWN;
	lck_mtx_unlock(&pmic_glink_lock);

	printf("battery: stage2 probe cell=%s dev=%s cp=%s(id=%#x st=%u en=%u mode=%u nlpm=%u int=%u errhl=%u irq=%#x)\n",
	    vname, dev_name[0] ? dev_name : "-", cp_chip_name(cp_res.chip), cp_res.chip_id,
	    (unsigned)cp_res.status, cp_res.chg_enabled ? 1u : 0u, (unsigned)cp_res.work_mode,
	    cp_res.nlpm_high ? 1u : 0u, cp_res.int_high ? 1u : 0u, (unsigned)errhl, (unsigned)int_reg);
}

/* Invoked by AnnibaleSMC.cpp strictly outside its own fLock on 'CHLS' write. */
static void
battery_on_chls_write(__unused uint8_t soc, __unused uint8_t flags, __unused uint32_t gen)
{
	lck_mtx_lock(&pmic_glink_lock);
	pmic_glink_state.chls_changed = true;
	thread_wakeup((event_t)&pmic_glink_state.notified);
	lck_mtx_unlock(&pmic_glink_lock);
}

#include "annibale_battery_wait.inc"
#include "annibale_usbc_switch_sysctl.inc"

static void
battery_thread(__unused void *parameter, __unused wait_result_t result)
{
	thread_set_thread_name(current_thread(), "battery");
	printf("battery: BQ27Z561 on GPIO52/53, address %#x; reading standard commands\n", GAUGE_ADDRESS);
	pins = ml_io_map(0x0f134000UL, 0x2000);
	dwc3_dev = ml_io_map(0x0a60c000UL, 0x1000);
	spmi_probe();
	if (pins) {
		bool woken = false;
		bool stage2_done = false;
		unsigned boot_retries = SAMPLE_BOOT_RETRIES;

		for (;;) {
			bool sampled = sample();

			if (!sampled) {
				battery_usage_sample(NULL);
				bus_reinit();
				sampled = sample();
			}
			if (sampled && !stage2_done) {
				stage2_done = true;
				stage2_probe_once();
			}
			uint32_t interval = sample_interval(sampled, battery_soon || woken, &boot_retries);
			woken = battery_wait(battery_power_interval(interval));
		}
	}
	printf("battery: failed to map pins\n");
	thread_terminate(current_thread());
}

void
annibale_battery_init(void)
{
	uint32_t enabled = 0;
	thread_t thread;
	DTEntry entry;
	const void *property;
	unsigned size;
	if (pe_arm_get_soc_base_phys() != 0x400000 ||
	    SecureDTLookupEntry(NULL, "/arm-io/gic", &entry) != kSuccess ||
	    SecureDTGetProperty(entry, "reg", &property, &size) != kSuccess || size != 4 * sizeof(uint64_t)) { return; }
	const uint64_t *reg = property;
	if (reg[0] != 0x15c00000 || reg[2] != 0x15c80000 || reg[3] != 0x200000) { return; }
	annibale_ipa_init();
	annibale_modem_init();
	/* batteryintelligenced aborts without an AppleSMC service to enumerate keys from, and again
	 * when its first XPC activity finds no IOPMPowerSource (readings start seconds later) */
	if (!AnnibaleSMCStart()) { printf("battery: the AppleSMC stub failed to register\n"); }
	annibale_smc_set_chls_callback(battery_on_chls_write);
	if (!AnnibaleSPUStart()) { printf("battery: the AppleSPUHIDDevice provider failed to register\n"); }
	if (!AnnibaleBatteryStart()) { printf("battery: the power source service failed to register\n"); }
	if (!PE_parse_boot_argn("battery", &enabled, sizeof(enabled)) || !enabled) { return; }
	uint32_t hv_arg = 0;
	chg_hv_enabled = PE_parse_boot_argn("chg_hv", &hv_arg, sizeof(hv_arg)) && hv_arg == 1u;
	battery_trace_boot();
	if (kernel_thread_start(battery_thread, NULL, &thread) == KERN_SUCCESS) { thread_deallocate(thread); }
}
