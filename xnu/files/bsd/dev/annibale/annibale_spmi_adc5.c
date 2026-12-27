/*
 * Shared REDMI K90 (annibale, SM8750) SPMI v7 PMIC LITE / GPIO9 read-only probe
 * and ADC5 Gen3/Gen4 SDAM0 immediate-conversion runtime driver (P12 T3).
 *
 * Boot-arg gating (default 0 = disabled, zero MMIO):
 *   pmic_adc5=1  Strictly read-only observer probe (zero write channels mapped):
 *                PMIC LITE (0x70c), ADC5 SDAM0/SDAM1 (0x090/0x091), PM8550 GPIO9 (0x190).
 *   pmic_adc5=2  Runs read-only probe first, then enables sleepable SDAM0 immediate
 *                conversions ONLY if APID_OWNER(sdam0) == 0 (APPS EE0).
 *
 * Locking discipline:
 *   - adc5_sdam_mtx (sleepable mutex) serializes multi-step SDAM0 conversions across
 *     thermal, charging, and display callers.
 *   - annibale_spmi_lock() (global SPMI v7 bus spinlock in annibale_buttons.c) is held
 *     strictly around each single 1..7-byte arbiter transfer and NEVER across sleeps.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <libkern/libkern.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <sys/annibale_spmi_adc5.h>
#include <sys/sysctl.h>
#include <sys/systm.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void annibale_spmi_lock(void);
extern void annibale_spmi_unlock(void);
extern void loader_log_line(const char *line);
extern bool disable_serial_output;
extern bool disable_kprintf_output;

#define ARB_CORE_PHYS           0x0c400000UL
#define ARB_CORE_SIZE           0x003000UL
#define ARB_CNFG_PHYS           0x0c42d000UL
#define ARB_CNFG_SIZE           0x004000UL
#define ARB_CHNLS_PHYS          0x0c500000UL
#define ARB_CHANNEL_SIZE        0x1000UL
#define ARB_OBSRV_PHYS          0x0c440000UL
#define ARB_OBSRV_SIZE          0x0080000UL

#define ARB_VERSION             0x000u
#define ARB_VERSION_7           0x70000000u
#define ARB_FEATURES            0x004u
#define ARB_SYSTEM              0u
#define APID_MAX                ((ARB_CORE_SIZE - 0x2000UL) / 4UL)
#define APID_MAP(n)             (0x2000UL + 4UL * (n))
#define APID_OWNER(n)           (4UL * (n))

#define CH_CMD                  0x00u
#define CH_STATUS               0x08u
#define CH_WDATA0               0x10u
#define CH_WDATA1               0x14u
#define CH_RDATA0               0x18u
#define CH_RDATA1               0x1cu
#define STATUS_DONE             0x1u
#define STATUS_FAILURE          0x2u
#define STATUS_DENIED           0x4u
#define STATUS_DROPPED          0x8u
#define STATUS_TERM_MASK        (STATUS_DONE | STATUS_FAILURE | STATUS_DENIED | STATUS_DROPPED)
#define CMD_OPC(opc)            ((uint32_t)(opc) << 27)
#define CMD_REG(reg)            (((uint32_t)(reg) & 0xffu) << 4)
#define OPC_EXT_WRITEL          0u
#define OPC_EXT_READL           1u
#define OPC_EXT_READ            13u
#define TRANSACT_TIMEOUT_US     2000u
#define SPMI_DROPPED_RETRIES    8u
#define SPMI_DROPPED_DELAY_US   100u

static LCK_GRP_DECLARE(adc5_lck_grp, "annibale-spmi-adc5");
static LCK_MTX_DECLARE(adc5_sdam_mtx, &adc5_lck_grp);

static vm_offset_t adc5_arb_core, adc5_arb_cnfg, adc5_arb_obsrvr, adc5_sdam0_wr;
static struct annibale_pmic_adc5_probe_snapshot adc5_probe_snap;
static struct annibale_adc5_slot adc5_sdam0_slot;
static bool adc5_active_ready;
static uint32_t adc5_spmi_drops, adc5_spmi_retries;

static void
adc5_log(const char *fmt, ...) __printflike(1, 2);

static void
adc5_log(const char *fmt, ...)
{
	char line[320];
	va_list ap;

	va_start(ap, fmt);
	vsnprintf(line, sizeof(line), fmt, ap);
	va_end(ap);
	if (disable_serial_output || disable_kprintf_output) {
		loader_log_line(line);
	} else {
		printf("%s", line);
	}
}

static inline uint32_t
adc5_rd32(vm_offset_t addr)
{
	return *(volatile uint32_t *)addr;
}

static inline void
adc5_wr32(vm_offset_t addr, uint32_t val)
{
	*(volatile uint32_t *)addr = val;
}

static bool
adc5_spmi_find_ppid(uint16_t ppid, uint32_t channels, struct annibale_spmi_probe_entry *entry)
{
	bzero(entry, sizeof(*entry));
	entry->ppid = ppid;
	for (uint32_t n = 0; n < channels && n < APID_MAX; n++) {
		uint32_t map = adc5_rd32(adc5_arb_core + APID_MAP(n));
		uint16_t mapped_ppid = (uint16_t)((map >> 8) & 0xfffu);

		if (map == 0u || mapped_ppid != ppid) {
			continue;
		}
		uint8_t owner = (uint8_t)(adc5_rd32(adc5_arb_cnfg + APID_OWNER(n)) & 7u);
		if (!entry->found || (owner == ARB_SYSTEM && entry->owner != ARB_SYSTEM)) {
			entry->found = true;
			entry->apid = (uint16_t)n;
			entry->owner = owner;
		}
	}
	return entry->found;
}

/* Single observer read (1..8 bytes) holding annibale_spmi_lock() strictly for the bus transfer.
 * Retries transient SPMI v7 STATUS_DROPPED outside the spinlock; never retries DENIED/FAILURE. */
static int
adc5_spmi_obsrv_read_once(vm_offset_t chnl, uint8_t reg, uint8_t *buf, uint32_t len, uint32_t *status_out)
{
	uint64_t start, now, timeout;
	uint32_t status = 0, data[2] = { 0, 0 };

	nanoseconds_to_absolutetime((uint64_t)TRANSACT_TIMEOUT_US * NSEC_PER_USEC, &timeout);

	annibale_spmi_lock();
	start = mach_absolute_time();
	while ((adc5_rd32(chnl + CH_STATUS) & STATUS_TERM_MASK) == 0u &&
	    adc5_rd32(chnl + CH_STATUS) != 0u && mach_absolute_time() - start < timeout) {
	}
	adc5_wr32(chnl + CH_CMD, CMD_OPC(len > 4u ? OPC_EXT_READL : OPC_EXT_READ) | CMD_REG(reg) | (len - 1u));
	start = mach_absolute_time();
	do {
		status = adc5_rd32(chnl + CH_STATUS);
		now = mach_absolute_time();
	} while ((status & STATUS_TERM_MASK) == 0u && now - start < timeout);
	if ((status & STATUS_DONE) != 0u && (status & (STATUS_FAILURE | STATUS_DENIED | STATUS_DROPPED)) == 0u) {
		data[0] = adc5_rd32(chnl + CH_RDATA0);
		data[1] = len > 4u ? adc5_rd32(chnl + CH_RDATA1) : 0u;
	}
	annibale_spmi_unlock();

	if (status_out != NULL) {
		*status_out = status;
	}
	if ((status & STATUS_DONE) == 0u || (status & (STATUS_FAILURE | STATUS_DENIED | STATUS_DROPPED)) != 0u) {
		return -1;
	}
	for (uint32_t i = 0; i < len; i++) {
		buf[i] = (uint8_t)(data[i / 4u] >> (8u * (i % 4u)));
	}
	return 0;
}

static int
adc5_spmi_obsrv_read(uint16_t apid, uint8_t reg, uint8_t *buf, uint32_t len)
{
	vm_offset_t chnl;

	if (adc5_arb_obsrvr == 0 || buf == NULL || len == 0u || len > 8u) {
		return -1;
	}
	chnl = adc5_arb_obsrvr + 0x8000UL * ARB_SYSTEM + 0x20UL * apid;
	for (uint32_t attempt = 0; attempt <= SPMI_DROPPED_RETRIES; attempt++) {
		uint32_t status = 0;

		if (adc5_spmi_obsrv_read_once(chnl, reg, buf, len, &status) == 0) {
			return 0;
		}
		if ((status & STATUS_DROPPED) == 0u || (status & (STATUS_FAILURE | STATUS_DENIED)) != 0u) {
			return -1;
		}
		__atomic_fetch_add(&adc5_spmi_drops, 1u, __ATOMIC_RELAXED);
		if (attempt == SPMI_DROPPED_RETRIES) {
			return -1;
		}
		__atomic_fetch_add(&adc5_spmi_retries, 1u, __ATOMIC_RELAXED);
		delay_for_interval(SPMI_DROPPED_DELAY_US, NSEC_PER_USEC);
	}
	return -1;
}

/* Single owner-checked write (1..8 bytes) holding annibale_spmi_lock() strictly for the transfer.
 * Retries transient SPMI v7 STATUS_DROPPED outside the spinlock; never retries DENIED/FAILURE. */
static int
adc5_spmi_sdam0_write_once(uint8_t reg, const uint8_t *buf, uint32_t len, uint32_t *status_out)
{
	uint64_t start, now, timeout;
	uint32_t status = 0, data[2] = { 0, 0 };

	for (uint32_t i = 0; i < len; i++) {
		data[i / 4u] |= (uint32_t)buf[i] << (8u * (i % 4u));
	}
	nanoseconds_to_absolutetime((uint64_t)TRANSACT_TIMEOUT_US * NSEC_PER_USEC, &timeout);

	annibale_spmi_lock();
	start = mach_absolute_time();
	while ((adc5_rd32(adc5_sdam0_wr + CH_STATUS) & STATUS_TERM_MASK) == 0u &&
	    adc5_rd32(adc5_sdam0_wr + CH_STATUS) != 0u && mach_absolute_time() - start < timeout) {
	}
	adc5_wr32(adc5_sdam0_wr + CH_WDATA0, data[0]);
	if (len > 4u) {
		adc5_wr32(adc5_sdam0_wr + CH_WDATA1, data[1]);
	}
	adc5_wr32(adc5_sdam0_wr + CH_CMD, CMD_OPC(OPC_EXT_WRITEL) | CMD_REG(reg) | (len - 1u));
	start = mach_absolute_time();
	do {
		status = adc5_rd32(adc5_sdam0_wr + CH_STATUS);
		now = mach_absolute_time();
	} while ((status & STATUS_TERM_MASK) == 0u && now - start < timeout);
	annibale_spmi_unlock();

	if (status_out != NULL) {
		*status_out = status;
	}
	if ((status & STATUS_DONE) == 0u || (status & (STATUS_FAILURE | STATUS_DENIED | STATUS_DROPPED)) != 0u) {
		return -1;
	}
	return 0;
}

static int
adc5_spmi_sdam0_write(uint8_t reg, const uint8_t *buf, uint32_t len)
{
	if (adc5_sdam0_wr == 0 || adc5_sdam0_slot.sdam_owner != ARB_SYSTEM ||
	    buf == NULL || len == 0u || len > 8u) {
		return -1;
	}
	for (uint32_t attempt = 0; attempt <= SPMI_DROPPED_RETRIES; attempt++) {
		uint32_t status = 0;

		if (adc5_spmi_sdam0_write_once(reg, buf, len, &status) == 0) {
			return 0;
		}
		if ((status & STATUS_DROPPED) == 0u || (status & (STATUS_FAILURE | STATUS_DENIED)) != 0u) {
			return -1;
		}
		__atomic_fetch_add(&adc5_spmi_drops, 1u, __ATOMIC_RELAXED);
		if (attempt == SPMI_DROPPED_RETRIES) {
			return -1;
		}
		__atomic_fetch_add(&adc5_spmi_retries, 1u, __ATOMIC_RELAXED);
		delay_for_interval(SPMI_DROPPED_DELAY_US, NSEC_PER_USEC);
	}
	return -1;
}

static int
adc5_ops_read(void *ctx __unused, uint8_t reg, uint8_t *buf, uint32_t len)
{
	if (!adc5_probe_snap.sdam0_spmi.found) {
		return -1;
	}
	return adc5_spmi_obsrv_read(adc5_probe_snap.sdam0_spmi.apid, reg, buf, len);
}

static int
adc5_ops_write(void *ctx __unused, uint8_t reg, const uint8_t *buf, uint32_t len)
{
	return adc5_spmi_sdam0_write(reg, buf, len);
}

static void
adc5_ops_sleep(void *ctx __unused, uint32_t us)
{
	delay_for_interval(us, NSEC_PER_USEC);
}

static const struct annibale_adc5_ops adc5_hw_ops = {
	.read_reg = adc5_ops_read,
	.write_reg = adc5_ops_write,
	.sleep_us = adc5_ops_sleep,
};

static void
adc5_probe_sdam(struct annibale_spmi_probe_entry *spmi, uint8_t *id, uint8_t *hs,
    uint8_t *st1, uint8_t *eoc, uint8_t *req)
{
	if (!spmi->found) {
		return;
	}
	if (adc5_spmi_obsrv_read(spmi->apid, ANN_ADC5_REG_REGMAP_ID, id, 1) == 0 &&
	    adc5_spmi_obsrv_read(spmi->apid, ANN_ADC5_REG_HS, hs, 1) == 0 &&
	    adc5_spmi_obsrv_read(spmi->apid, ANN_ADC5_REG_STATUS1, st1, 1) == 0 &&
	    adc5_spmi_obsrv_read(spmi->apid, ANN_ADC5_REG_EOC_STS, eoc, 1) == 0 &&
	    adc5_spmi_obsrv_read(spmi->apid, ANN_ADC5_REG_CONV_REQ, req, 1) == 0) {
		spmi->read_ok = true;
	}
}

void
annibale_spmi_adc5_init(void)
{
	uint32_t mode = 0, ver, channels;
	struct annibale_pmic_adc5_probe_snapshot snap;

	bzero(&snap, sizeof(snap));
	(void)PE_parse_boot_argn("pmic_adc5", &mode, sizeof(mode));
	snap.mode = mode;
	if (mode == 0u) {
		lck_mtx_lock(&adc5_sdam_mtx);
		adc5_probe_snap = snap;
		adc5_active_ready = false;
		__atomic_store_n(&adc5_spmi_drops, 0u, __ATOMIC_RELAXED);
		__atomic_store_n(&adc5_spmi_retries, 0u, __ATOMIC_RELAXED);
		lck_mtx_unlock(&adc5_sdam_mtx);
		return;
	}

	adc5_arb_core = ml_io_map(ARB_CORE_PHYS, ARB_CORE_SIZE);
	adc5_arb_cnfg = ml_io_map(ARB_CNFG_PHYS, ARB_CNFG_SIZE);
	adc5_arb_obsrvr = ml_io_map(ARB_OBSRV_PHYS, ARB_OBSRV_SIZE);
	if (adc5_arb_core == 0 || adc5_arb_cnfg == 0 || adc5_arb_obsrvr == 0) {
		adc5_log("pmic_adc5: failed to map SPMI arbiter\n");
		return;
	}
	ver = adc5_rd32(adc5_arb_core + ARB_VERSION);
	if (ver < ARB_VERSION_7) {
		adc5_log("pmic_adc5: unexpected SPMI arbiter version %#x\n", ver);
		return;
	}
	channels = adc5_rd32(adc5_arb_core + ARB_FEATURES) & 0x7ffu;

	/* 1. Read-only PMIC TEMP_ALARM_LITE (0x70c). */
	if (adc5_spmi_find_ppid(ANN_PMIC_LITE_PPID, channels, &snap.lite_spmi)) {
		struct annibale_pmic_lite_regs r;
		bzero(&r, sizeof(r));
		if (adc5_spmi_obsrv_read(snap.lite_spmi.apid, ANN_PMIC_LITE_REG_TYPE, &r.type, 1) == 0 &&
		    adc5_spmi_obsrv_read(snap.lite_spmi.apid, ANN_PMIC_LITE_REG_SUBTYPE, &r.subtype, 1) == 0 &&
		    adc5_spmi_obsrv_read(snap.lite_spmi.apid, ANN_PMIC_LITE_REG_IRQ_STATUS, &r.irq_status, 1) == 0 &&
		    adc5_spmi_obsrv_read(snap.lite_spmi.apid, ANN_PMIC_LITE_REG_ALARM_CTRL, &r.alarm_ctrl, 1) == 0 &&
		    adc5_spmi_obsrv_read(snap.lite_spmi.apid, ANN_PMIC_LITE_REG_CFG1, &r.temp_cfg1, 1) == 0 &&
		    adc5_spmi_obsrv_read(snap.lite_spmi.apid, ANN_PMIC_LITE_REG_CFG2, &r.temp_cfg2, 1) == 0) {
			snap.lite_spmi.read_ok = true;
			(void)annibale_pmic_lite_decode(&r, &snap.lite);
		}
	}

	/* 2. Read-only ADC5 SDAM0 (0x090) & SDAM1 (0x091) ownership and idle state. */
	if (adc5_spmi_find_ppid(ANN_ADC5_SDAM0_PPID, channels, &snap.sdam0_spmi)) {
		adc5_probe_sdam(&snap.sdam0_spmi, &snap.sdam0_id, &snap.sdam0_hs,
		    &snap.sdam0_status1, &snap.sdam0_eoc, &snap.sdam0_conv_req);
	}
	if (adc5_spmi_find_ppid(ANN_ADC5_SDAM1_PPID, channels, &snap.sdam1_spmi)) {
		adc5_probe_sdam(&snap.sdam1_spmi, &snap.sdam1_id, &snap.sdam1_hs,
		    &snap.sdam1_status1, &snap.sdam1_eoc, &snap.sdam1_conv_req);
	}

	/* 3. Read-only PM8550 GPIO9 (0x190, mos-ctrl-gpio) status/mode/en probe. */
	if (adc5_spmi_find_ppid(ANN_PM8550_GPIO9_PPID, channels, &snap.gpio9_spmi)) {
		if (adc5_spmi_obsrv_read(snap.gpio9_spmi.apid, ANN_PMIC_GPIO_REG_STATUS1, &snap.gpio9_status1, 1) == 0 &&
		    adc5_spmi_obsrv_read(snap.gpio9_spmi.apid, ANN_PMIC_GPIO_REG_MODE_CTL, &snap.gpio9_mode_ctl, 1) == 0 &&
		    adc5_spmi_obsrv_read(snap.gpio9_spmi.apid, ANN_PMIC_GPIO_REG_EN_CTL, &snap.gpio9_en_ctl, 1) == 0) {
			snap.gpio9_spmi.read_ok = true;
		}
	}

	snap.probed = true;
	lck_mtx_lock(&adc5_sdam_mtx);
	adc5_probe_snap = snap;
	bzero(&adc5_sdam0_slot, sizeof(adc5_sdam0_slot));
	adc5_sdam0_slot.sdam_owner = snap.sdam0_spmi.found ? snap.sdam0_spmi.owner : 0xffu;
	adc5_active_ready = false;
	__atomic_store_n(&adc5_spmi_drops, 0u, __ATOMIC_RELAXED);
	__atomic_store_n(&adc5_spmi_retries, 0u, __ATOMIC_RELAXED);
	if (mode >= 2u && snap.sdam0_spmi.found && snap.sdam0_spmi.owner == ARB_SYSTEM) {
		adc5_sdam0_wr = ml_io_map(ARB_CHNLS_PHYS + ARB_CHANNEL_SIZE * snap.sdam0_spmi.apid, ARB_CHANNEL_SIZE);
		adc5_active_ready = (adc5_sdam0_wr != 0);
	}
	lck_mtx_unlock(&adc5_sdam_mtx);

	adc5_log("pmic_adc5: mode=%u lite(f=%u apid=%u own=%u ok=%u v=%u warn=%d shut=%d) "
	    "sdam0(f=%u apid=%u own=%u hs=%#x st=%#x eoc=%#x req=%#x active=%u) "
	    "gpio9(f=%u apid=%u own=%u st=%#x mode=%#x en=%#x)\n",
	    mode,
	    snap.lite_spmi.found, snap.lite_spmi.apid, snap.lite_spmi.owner, snap.lite_spmi.read_ok,
	    snap.lite.valid, snap.lite.warn_mc / 1000, snap.lite.shutdown_mc / 1000,
	    snap.sdam0_spmi.found, snap.sdam0_spmi.apid, snap.sdam0_spmi.owner,
	    snap.sdam0_hs, snap.sdam0_status1, snap.sdam0_eoc, snap.sdam0_conv_req, adc5_active_ready,
	    snap.gpio9_spmi.found, snap.gpio9_spmi.apid, snap.gpio9_spmi.owner,
	    snap.gpio9_status1, snap.gpio9_mode_ctl, snap.gpio9_en_ctl);
}

const struct annibale_adc5_channel *
annibale_adc5_lookup_vchan(uint16_t vchan)
{
	for (uint32_t i = 0; i < ANN_ADC5_CHAN_COUNT; i++) {
		if (annibale_adc5_k90_channels[i].vchan == vchan) {
			return &annibale_adc5_k90_channels[i];
		}
	}
	return NULL;
}

enum annibale_adc5_err
annibale_adc5_read(enum annibale_adc5_chan_id id, struct annibale_adc5_reading *out)
{
	enum annibale_adc5_err err;

	if (out == NULL || (uint32_t)id >= ANN_ADC5_CHAN_COUNT) {
		return ANN_ADC5_ERR_INVAL;
	}
	bzero(out, sizeof(*out));
	out->id = id;
	out->vchan = annibale_adc5_k90_channels[id].vchan;

	lck_mtx_lock(&adc5_sdam_mtx);
	if (!adc5_active_ready) {
		err = adc5_probe_snap.sdam0_spmi.found && adc5_probe_snap.sdam0_spmi.owner != ARB_SYSTEM
		    ? ANN_ADC5_ERR_NOT_OWNER : ANN_ADC5_ERR_INVAL;
		out->err = err;
		lck_mtx_unlock(&adc5_sdam_mtx);
		return err;
	}
	err = annibale_adc5_convert_once(&adc5_hw_ops, NULL, &adc5_sdam0_slot,
	    &annibale_adc5_k90_channels[id], out);
	if (err == ANN_ADC5_OK && out->valid) {
		out->completed_at = mach_absolute_time();
	} else {
		out->completed_at = 0;
		out->valid = false;
	}
	lck_mtx_unlock(&adc5_sdam_mtx);
	return err;
}

bool
annibale_spmi_adc5_probe_snapshot(struct annibale_pmic_adc5_probe_snapshot *out)
{
	if (out == NULL) {
		return false;
	}
	lck_mtx_lock(&adc5_sdam_mtx);
	*out = adc5_probe_snap;
	lck_mtx_unlock(&adc5_sdam_mtx);
	return out->probed;
}

bool
annibale_spmi_pmic_lite_read(struct annibale_pmic_lite_state *out)
{
	struct annibale_pmic_lite_regs r;
	bool found = false;
	uint16_t apid = 0;

	if (out == NULL) {
		return false;
	}
	bzero(out, sizeof(*out));
	bzero(&r, sizeof(r));

	lck_mtx_lock(&adc5_sdam_mtx);
	found = adc5_probe_snap.probed && adc5_probe_snap.lite_spmi.found;
	apid = adc5_probe_snap.lite_spmi.apid;
	lck_mtx_unlock(&adc5_sdam_mtx);
	if (!found) {
		return false;
	}
	if (adc5_spmi_obsrv_read(apid, ANN_PMIC_LITE_REG_TYPE, &r.type, 1) != 0 ||
	    adc5_spmi_obsrv_read(apid, ANN_PMIC_LITE_REG_SUBTYPE, &r.subtype, 1) != 0 ||
	    adc5_spmi_obsrv_read(apid, ANN_PMIC_LITE_REG_IRQ_STATUS, &r.irq_status, 1) != 0 ||
	    adc5_spmi_obsrv_read(apid, ANN_PMIC_LITE_REG_ALARM_CTRL, &r.alarm_ctrl, 1) != 0 ||
	    adc5_spmi_obsrv_read(apid, ANN_PMIC_LITE_REG_CFG1, &r.temp_cfg1, 1) != 0 ||
	    adc5_spmi_obsrv_read(apid, ANN_PMIC_LITE_REG_CFG2, &r.temp_cfg2, 1) != 0) {
		return false;
	}
	return annibale_pmic_lite_decode(&r, out);
}

static int
pmic_adc5_probe_sysctl SYSCTL_HANDLER_ARGS
{
	struct annibale_pmic_adc5_probe_snapshot s;
	struct annibale_pmic_lite_state live_lite;
	struct annibale_adc5_slot slot;
	bool active;
	uint32_t drops, retries;
	char text[512];
	int n;

	lck_mtx_lock(&adc5_sdam_mtx);
	s = adc5_probe_snap;
	slot = adc5_sdam0_slot;
	active = adc5_active_ready;
	lck_mtx_unlock(&adc5_sdam_mtx);

	if (!s.probed) {
		return SYSCTL_OUT(req, "disabled", sizeof("disabled"));
	}
	if (annibale_spmi_pmic_lite_read(&live_lite)) {
		s.lite = live_lite;
	}
	drops = __atomic_load_n(&adc5_spmi_drops, __ATOMIC_RELAXED);
	retries = __atomic_load_n(&adc5_spmi_retries, __ATOMIC_RELAXED);
	n = snprintf(text, sizeof(text),
	    "mode=%u active=%u quar=%u conv=%u flt=%u to=%u drop=%u retry=%u "
	    "lite(apid=%u own=%u v=%u irq=%u fe=%u warn=%dC shut=%dC) "
	    "sdam0(apid=%u own=%u id=%#x hs=%#x st=%#x eoc=%#x req=%#x) "
	    "sdam1(apid=%u own=%u id=%#x hs=%#x st=%#x eoc=%#x req=%#x) "
	    "gpio9(apid=%u own=%u st=%#x mode=%#x en=%#x)",
	    s.mode, active, slot.quarantined, slot.conversions, slot.faults, slot.timeouts, drops, retries,
	    s.lite_spmi.apid, s.lite_spmi.owner, s.lite.valid, s.lite.irq_active, s.lite.force_enable,
	    s.lite.warn_mc / 1000, s.lite.shutdown_mc / 1000,
	    s.sdam0_spmi.apid, s.sdam0_spmi.owner, s.sdam0_id, s.sdam0_hs, s.sdam0_status1, s.sdam0_eoc, s.sdam0_conv_req,
	    s.sdam1_spmi.apid, s.sdam1_spmi.owner, s.sdam1_id, s.sdam1_hs, s.sdam1_status1, s.sdam1_eoc, s.sdam1_conv_req,
	    s.gpio9_spmi.apid, s.gpio9_spmi.owner, s.gpio9_status1, s.gpio9_mode_ctl, s.gpio9_en_ctl);
	if (n < 0) {
		n = 0;
	}
	if ((size_t)n >= sizeof(text)) {
		n = (int)sizeof(text) - 1;
	}
	return SYSCTL_OUT(req, text, (size_t)n + 1u);
}

SYSCTL_DECL(_kern_annibale);
SYSCTL_PROC(_kern_annibale, OID_AUTO, pmic_adc5_probe, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, pmic_adc5_probe_sysctl, "A", "Cached read-only PMIC LITE, ADC5 SDAM0/1, and PM8550 GPIO9 probe snapshot");
