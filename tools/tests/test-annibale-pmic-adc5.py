#!/usr/bin/env python3
"""Host ASan+UBSan regression suite for P12 T3 PMIC TEMP_ALARM_LITE and SPMI ADC5 Gen3/Gen4."""

import pathlib
import subprocess
import tempfile

KERNEL_ROOT = pathlib.Path(__file__).resolve().parents[2]
HEADER = KERNEL_ROOT / "xnu/files/bsd/dev/annibale/annibale_pmic_adc5.h"

TEST_C = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "annibale_pmic_adc5.h"

struct mock_sdam {
	uint8_t  regs[256];
	uint16_t next_code;
	uint32_t eoc_delay_polls;
	uint32_t hs_busy_polls;
	uint32_t poll_count;
	uint32_t write_count;
	uint32_t sleep_calls;
	uint32_t cleanup_hs_fail;
	bool     inject_fault;
	bool     inject_timeout;
	bool     in_cleanup;
	uint8_t  last_cfg[7];
};

static int
mock_read(void *ctx, uint8_t reg, uint8_t *buf, uint32_t len)
{
	struct mock_sdam *m = (struct mock_sdam *)ctx;
	for (uint32_t i = 0; i < len; i++) {
		uint8_t r = (uint8_t)(reg + i);
		if (r == ANN_ADC5_REG_HS) {
			if (m->in_cleanup && m->cleanup_hs_fail) {
				buf[i] = ANN_ADC5_HS_BUSY;
			} else if (m->hs_busy_polls > 0) {
				m->hs_busy_polls--;
				buf[i] = ANN_ADC5_HS_BUSY;
			} else {
				buf[i] = ANN_ADC5_HS_READY;
			}
			continue;
		}
		if (r == ANN_ADC5_REG_EOC_STS && m->regs[ANN_ADC5_REG_CONV_REQ] == 0 && !m->in_cleanup) {
			if (m->inject_timeout) {
				buf[i] = 0;
				continue;
			}
			if (m->poll_count < m->eoc_delay_polls) {
				m->poll_count++;
				buf[i] = 0;
				continue;
			}
		}
		buf[i] = m->regs[r];
	}
	return 0;
}

static int
mock_write(void *ctx, uint8_t reg, const uint8_t *buf, uint32_t len)
{
	struct mock_sdam *m = (struct mock_sdam *)ctx;
	m->write_count++;
	for (uint32_t i = 0; i < len; i++) {
		m->regs[(uint8_t)(reg + i)] = buf[i];
	}
	if (reg == ANN_ADC5_REG_SID && len == 7) {
		memcpy(m->last_cfg, buf, 7);
	}
	if (reg == ANN_ADC5_REG_CONV_REQ && len == 1 && buf[0] == ANN_ADC5_CONV_REQ_BIT) {
		m->regs[ANN_ADC5_REG_CONV_REQ] = 0;
		if ((m->regs[ANN_ADC5_REG_PERPH_CH] & ANN_ADC5_CHAN_CONV_REQ) != 0) {
			/* Immediate conversion submitted. */
			m->in_cleanup = false;
			m->poll_count = 0;
			if (m->inject_fault) {
				m->regs[ANN_ADC5_REG_STATUS1] |= ANN_ADC5_STATUS1_CONV_FAULT;
			} else if (!m->inject_timeout) {
				m->regs[ANN_ADC5_REG_CH0_DATA0] = (uint8_t)(m->next_code & 0xffu);
				m->regs[ANN_ADC5_REG_CH0_DATA1] = (uint8_t)(m->next_code >> 8);
				m->regs[ANN_ADC5_REG_EOC_STS] |= ANN_ADC5_EOC_CHAN_0;
			}
		} else {
			/* Cleanup commit (EOC_CLR=1, PERPH_CH=0, CONV_REQ=1). */
			m->in_cleanup = true;
			if ((m->regs[ANN_ADC5_REG_EOC_CLR] & ANN_ADC5_EOC_CHAN_0) != 0) {
				m->regs[ANN_ADC5_REG_EOC_STS] &= (uint8_t)~ANN_ADC5_EOC_CHAN_0;
				m->regs[ANN_ADC5_REG_EOC_CLR] = 0;
			}
		}
	}
	return 0;
}

static void
mock_sleep(void *ctx, uint32_t us)
{
	struct mock_sdam *m = (struct mock_sdam *)ctx;
	(void)us;
	m->sleep_calls++;
}

static const struct annibale_adc5_ops mock_ops = {
	.read_reg = mock_read,
	.write_reg = mock_write,
	.sleep_us = mock_sleep,
};

static void
test_pmic_lite_decode(void)
{
	const int32_t want_warn[4] = { 115000, 125000, 135000, 145000 };
	const int32_t want_shut[4] = { 135000, 145000, 160000, 175000 };
	struct annibale_pmic_lite_state st;

	/* All 4x4 threshold encodings + IRQ/FORCE_ENABLE flags. */
	for (uint8_t w = 0; w < 4; w++) {
		for (uint8_t s = 0; s < 4; s++) {
			struct annibale_pmic_lite_regs r = {
				.type = ANN_PMIC_LITE_TYPE,
				.subtype = ANN_PMIC_LITE_SUBTYPE,
				.irq_status = (w & 1u) ? 0x01u : 0x00u,
				.alarm_ctrl = (s & 1u) ? 0x80u : 0x00u,
				.temp_cfg1 = (uint8_t)(0xf3u & ~(0x0cu)) | (uint8_t)(w << 2),
				.temp_cfg2 = (uint8_t)(0xf3u & ~(0x0cu)) | (uint8_t)(s << 2),
			};
			assert(annibale_pmic_lite_decode(&r, &st));
			assert(st.valid);
			assert(st.warn_index == w && st.warn_mc == want_warn[w]);
			assert(st.shutdown_index == s && st.shutdown_mc == want_shut[s]);
			assert(st.irq_active == ((w & 1u) != 0));
			assert(st.force_enable == ((s & 1u) != 0));
		}
	}

	/* Wrong subtype (Gen2 0x09 instead of LITE 0xc0) or wrong type must be rejected. */
	struct annibale_pmic_lite_regs bad_sub = {
		.type = ANN_PMIC_LITE_TYPE, .subtype = 0x09u, .temp_cfg1 = 0x04u, .temp_cfg2 = 0x04u
	};
	assert(!annibale_pmic_lite_decode(&bad_sub, &st) && !st.valid);
	struct annibale_pmic_lite_regs bad_type = {
		.type = 0x08u, .subtype = ANN_PMIC_LITE_SUBTYPE
	};
	assert(!annibale_pmic_lite_decode(&bad_type, &st) && !st.valid);
}

static void
test_scaling_math(void)
{
	int64_t ohm = 0;
	int32_t raw_val = 0, approx_mc = 0, uv = 0, mc = 0;

	/* Exact §5.2 Gen3 example: 0x2000 -> 100000 Ohm -> raw table 25600 (~25.0 C). */
	assert(annibale_adc5_scale_ntc_100k(ANN_ADC5_GEN3, 0x2000u, &ohm, &raw_val, &approx_mc) == ANN_ADC5_OK);
	assert(ohm == 100000 && raw_val == 25600 && approx_mc == 25000);

	/* Same raw code 0x2000 on Gen4 (full scale 0xffff) yields much lower resistance (~14286 Ohm -> ~73 C). */
	assert(annibale_adc5_scale_ntc_100k(ANN_ADC5_GEN4, 0x2000u, &ohm, &raw_val, &approx_mc) == ANN_ADC5_OK);
	assert(ohm == 14285 && raw_val > 72704 && raw_val < 73728);

	/* Gen3 rejects 0x8000 (ADC5_USR_DATA_CHECK), whereas Gen4 accepts 0x8000 (mid-scale ~100 kOhm). */
	assert(annibale_adc5_scale_ntc_100k(ANN_ADC5_GEN3, 0x8000u, NULL, &raw_val, NULL) == ANN_ADC5_ERR_BAD_CODE);
	assert(annibale_adc5_scale_ntc_100k(ANN_ADC5_GEN4, 0x8000u, &ohm, &raw_val, &approx_mc) == ANN_ADC5_OK);
	assert(ohm >= 99998 && ohm <= 100005 && raw_val >= 25595 && raw_val <= 25605);

	/* Zero, full-scale (zero denominator), and open/short saturation beyond table bounds rejected. */
	assert(annibale_adc5_scale_ntc_100k(ANN_ADC5_GEN3, 0x0000u, NULL, &raw_val, NULL) == ANN_ADC5_ERR_BAD_CODE);
	assert(annibale_adc5_scale_ntc_100k(ANN_ADC5_GEN3, 0x4000u, NULL, &raw_val, NULL) == ANN_ADC5_ERR_BAD_CODE);
	assert(annibale_adc5_scale_ntc_100k(ANN_ADC5_GEN4, 0xffffu, NULL, &raw_val, NULL) == ANN_ADC5_ERR_BAD_CODE);
	assert(annibale_adc5_scale_ntc_100k(ANN_ADC5_GEN3, 0x0001u, NULL, &raw_val, NULL) == ANN_ADC5_ERR_OUT_OF_RANGE);
	assert(annibale_adc5_scale_ntc_100k(ANN_ADC5_GEN3, 0x3fffu, NULL, &raw_val, NULL) == ANN_ADC5_ERR_OUT_OF_RANGE);

	/* Negative NTC temperature interpolation (-20 C at R=1135290 Ohm -> Gen3 code ~15058). */
	assert(annibale_adc5_scale_ntc_100k(ANN_ADC5_GEN3, 15058u, &ohm, &raw_val, &approx_mc) == ANN_ADC5_OK);
	assert(raw_val < -19000 && raw_val > -21500 && approx_mc < -18000);

	/* Die temp exact table point: 629300 uV -> 40000 mC; negative -40 C at 473100 uV; > 0x7fff rejected. */
	assert(annibale_vadc_interp_desc(annibale_adcmap7_die_temp,
	    sizeof(annibale_adcmap7_die_temp) / sizeof(annibale_adcmap7_die_temp[0]),
	    629300, &mc) == ANN_ADC5_OK && mc == 40000);
	assert(annibale_vadc_interp_desc(annibale_adcmap7_die_temp,
	    sizeof(annibale_adcmap7_die_temp) / sizeof(annibale_adcmap7_die_temp[0]),
	    473100, &mc) == ANN_ADC5_OK && mc == -40000);
	assert(annibale_adc5_scale_die_temp(9700u, 1u, 1u, &uv, &mc) == ANN_ADC5_OK);
	assert(uv >= 629200 && uv <= 629400 && mc >= 39950 && mc <= 40050);
	assert(annibale_adc5_scale_die_temp(0x8000u, 1u, 1u, &uv, &mc) == ANN_ADC5_ERR_BAD_CODE);
	assert(annibale_adc5_scale_die_temp(0x0001u, 1u, 1u, &uv, &mc) == ANN_ADC5_ERR_OUT_OF_RANGE);
	assert(annibale_adc5_scale_die_temp(9700u, 0u, 1u, &uv, &mc) == ANN_ADC5_ERR_BAD_CODE);

	/* Charger temp (0x710, T = Vadc/0.0033 - 277.12): 1.000 V (code 15413) -> ~25.9 C; out-of-range rejected. */
	assert(annibale_adc5_scale_chg_temp(15413u, 1u, 1u, &uv, &mc) == ANN_ADC5_OK);
	assert(uv >= 999900 && uv <= 1000100 && mc >= 25800 && mc <= 26000);
	assert(annibale_adc5_scale_chg_temp(0x8000u, 1u, 1u, &uv, &mc) == ANN_ADC5_ERR_BAD_CODE);
	assert(annibale_adc5_scale_chg_temp(100u, 1u, 1u, &uv, &mc) == ANN_ADC5_ERR_OUT_OF_RANGE);
}

static void
test_sdam_state_machine(void)
{
	struct mock_sdam m;
	struct annibale_adc5_slot slot;
	struct annibale_adc5_reading rd;

	/* 1. Non-AP owner must fail with zero SPMI writes. */
	memset(&m, 0, sizeof(m));
	memset(&slot, 0, sizeof(slot));
	slot.sdam_owner = 2; /* ADSP/modem owns SDAM0 */
	assert(annibale_adc5_convert_once(&mock_ops, &m, &slot,
	    &annibale_adc5_k90_channels[ANN_ADC5_DISPLAY_THERM], &rd) == ANN_ADC5_ERR_NOT_OWNER);
	assert(!rd.valid && m.write_count == 0);

	/* 2. Normal Gen3 display_therm (0x149) conversion preserves unrelated RMW bits & cleans EOC. */
	memset(&m, 0, sizeof(m));
	memset(&slot, 0, sizeof(slot));
	m.regs[ANN_ADC5_REG_DIG_PARAM] = 0xc3u; /* reserved bits 7:6 and 1:0 must survive */
	m.regs[ANN_ADC5_REG_FAST_AVG] = 0x78u;  /* reserved bits 6:3 must survive */
	m.regs[ANN_ADC5_REG_DELAY_CTL] = 0xa0u; /* reserved bits 7:4 must survive */
	m.next_code = 0x2000u;                  /* 25.0 C */
	m.hs_busy_polls = 2;
	m.eoc_delay_polls = 2;
	assert(annibale_adc5_convert_once(&mock_ops, &m, &slot,
	    &annibale_adc5_k90_channels[ANN_ADC5_DISPLAY_THERM], &rd) == ANN_ADC5_OK);
	assert(rd.valid && rd.vchan == 0x149u && rd.raw_code == 0x2000u);
	assert(rd.raw_table_val == 25600 && rd.temp_mc == 25000 && rd.generation == 1);
	assert(!slot.quarantined && (m.regs[ANN_ADC5_REG_EOC_STS] & ANN_ADC5_EOC_CHAN_0) == 0);
	/* Verify exact 7-byte RMW payload for 0x149 (SID=1, ch=0x49, Gen3 ratiometric cal=1 dec=2, settle=0). */
	assert(m.last_cfg[0] == 0x01u);
	assert(m.last_cfg[1] == 0x80u);
	assert(m.last_cfg[2] == 0x01u);
	assert(m.last_cfg[3] == (uint8_t)(0xc3u | (1u << 4) | (2u << 2)));
	assert(m.last_cfg[4] == (uint8_t)(0x78u | 0x80u));
	assert(m.last_cfg[5] == 0x49u);
	assert(m.last_cfg[6] == 0xa0u);

	/* 3. Gen4 usb_therm (0x747) sets SID=7, cal=1, dec=1, settle=2 (200us), full_scale=0xffff. */
	m.next_code = 0x8000u;
	assert(annibale_adc5_convert_once(&mock_ops, &m, &slot,
	    &annibale_adc5_k90_channels[ANN_ADC5_USB_THERM], &rd) == ANN_ADC5_OK);
	assert(rd.valid && rd.vchan == 0x747u && rd.generation == 2);
	assert(m.last_cfg[0] == 0x07u && m.last_cfg[5] == 0x47u && (m.last_cfg[6] & 0x0fu) == 2u);
	assert(((m.last_cfg[3] >> 2) & 3u) == ANN_ADC5_GEN4_DEC_DEFAULT);

	/* 4. Gen4 lite_die_temp (0x718) and chg_temp (0x710) use ABSOLUTE calibration (2). */
	m.next_code = 9700u;
	assert(annibale_adc5_convert_once(&mock_ops, &m, &slot,
	    &annibale_adc5_k90_channels[ANN_ADC5_LITE_DIE_TEMP], &rd) == ANN_ADC5_OK);
	assert(rd.valid && rd.vchan == 0x718u && rd.temp_mc >= 39950 && rd.temp_mc <= 40050);
	assert(((m.last_cfg[3] >> 4) & 3u) == ANN_ADC5_CAL_ABSOLUTE);
	m.next_code = 15413u;
	assert(annibale_adc5_convert_once(&mock_ops, &m, &slot,
	    &annibale_adc5_k90_channels[ANN_ADC5_CHG_TEMP], &rd) == ANN_ADC5_OK);
	assert(rd.valid && rd.vchan == 0x710u && rd.temp_mc >= 25800 && rd.temp_mc <= 26000);

	/* 5. Foreign stale EOC already set -> refuse without writing and quarantine slot. */
	memset(&m, 0, sizeof(m));
	memset(&slot, 0, sizeof(slot));
	m.regs[ANN_ADC5_REG_EOC_STS] = ANN_ADC5_EOC_CHAN_0;
	assert(annibale_adc5_convert_once(&mock_ops, &m, &slot,
	    &annibale_adc5_k90_channels[ANN_ADC5_CONN_THERM2], &rd) == ANN_ADC5_ERR_FOREIGN_PENDING);
	assert(!rd.valid && m.write_count == 0 && slot.quarantined);
	assert((m.regs[ANN_ADC5_REG_EOC_STS] & ANN_ADC5_EOC_CHAN_0) != 0); /* foreign EOC untouched */
	/* Subsequent calls stay quarantined with zero writes. */
	assert(annibale_adc5_convert_once(&mock_ops, &m, &slot,
	    &annibale_adc5_k90_channels[ANN_ADC5_CONN_THERM2], &rd) == ANN_ADC5_ERR_QUARANTINED);
	assert(m.write_count == 0);

	/* 6. Conversion fault quarantines slot and does not publish stale result. */
	memset(&m, 0, sizeof(m));
	memset(&slot, 0, sizeof(slot));
	m.inject_fault = true;
	assert(annibale_adc5_convert_once(&mock_ops, &m, &slot,
	    &annibale_adc5_k90_channels[ANN_ADC5_XO_THERM], &rd) == ANN_ADC5_ERR_CONV_FAULT);
	assert(!rd.valid && slot.quarantined && slot.faults == 1);

	/* 7. EOC timeout quarantines slot. */
	memset(&m, 0, sizeof(m));
	memset(&slot, 0, sizeof(slot));
	m.inject_timeout = true;
	assert(annibale_adc5_convert_once(&mock_ops, &m, &slot,
	    &annibale_adc5_k90_channels[ANN_ADC5_XO_THERM], &rd) == ANN_ADC5_ERR_EOC_TIMEOUT);
	assert(!rd.valid && slot.quarantined && slot.timeouts == 1);

	/* 8. Cleanup HS failure quarantines slot even if conversion code was read. */
	memset(&m, 0, sizeof(m));
	memset(&slot, 0, sizeof(slot));
	m.next_code = 0x2000u;
	m.cleanup_hs_fail = 1;
	assert(annibale_adc5_convert_once(&mock_ops, &m, &slot,
	    &annibale_adc5_k90_channels[ANN_ADC5_DISPLAY_THERM], &rd) == ANN_ADC5_ERR_CLEANUP);
	assert(!rd.valid && slot.quarantined);
}

int
main(void)
{
	/* Verify all 13 K90 DTS channels are populated in table order. */
	for (uint32_t i = 0; i < ANN_ADC5_CHAN_COUNT; i++) {
		assert(annibale_adc5_k90_channels[i].id == (enum annibale_adc5_chan_id)i);
		assert(annibale_adc5_k90_channels[i].label != NULL);
		assert(annibale_adc5_k90_channels[i].vchan != 0u);
	}
	test_pmic_lite_decode();
	test_scaling_math();
	test_sdam_state_machine();
	puts("PASS: P12 T3 PMIC TEMP_ALARM_LITE decoder and SPMI ADC5 Gen3/Gen4 engine (ASan+UBSan)");
	return 0;
}
'''

RUNTIME_TEST_C = r'''
#include <assert.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>

#define KERNEL 1
#ifndef __unused
#define __unused __attribute__((unused))
#endif
#ifndef __printflike
#define __printflike(a, b) __attribute__((format(printf, a, b)))
#endif
#define NSEC_PER_USEC 1000ULL
#define OID_AUTO 0
#define CTLTYPE_STRING 0
#define CTLFLAG_RD 0
#define CTLFLAG_LOCKED 0
#define SYSCTL_DECL(...)
#define SYSCTL_PROC(...)
#define LCK_GRP_DECLARE(n, s) int n __unused
#define LCK_MTX_DECLARE(n, g) int n __unused
typedef uintptr_t vm_offset_t;
typedef size_t vm_size_t;

struct sysctl_req {
	char out[512];
	size_t len;
};
#define SYSCTL_HANDLER_ARGS (void *oidp __unused, void *arg1 __unused, int arg2 __unused, struct sysctl_req *req)
static int SYSCTL_OUT(struct sysctl_req *req, const void *p, size_t n)
{
	size_t copy = n < sizeof(req->out) ? n : sizeof(req->out) - 1;
	memcpy(req->out, p, copy);
	req->out[copy] = '\0';
	req->len = copy;
	return 0;
}

static int mtx_depth, spin_depth;
static void lck_mtx_lock(int *m) { (void)m; assert(mtx_depth == 0); mtx_depth++; }
static void lck_mtx_unlock(int *m) { (void)m; assert(mtx_depth == 1); mtx_depth--; }
void annibale_spmi_lock(void) { assert(spin_depth == 0); spin_depth++; }
void annibale_spmi_unlock(void) { assert(spin_depth == 1); spin_depth--; }

static uint64_t now_ticks = 1000000ULL;
static uint32_t sleep_calls;
static uint64_t mach_absolute_time(void) { return now_ticks += 1000ULL; }
static void nanoseconds_to_absolutetime(uint64_t ns, uint64_t *abs_out) { *abs_out = ns; }
static void delay_for_interval(uint32_t interval, uint64_t scale)
{
	/* Critical invariant: global SPMI spinlock MUST NEVER be held across sleep! */
	assert(spin_depth == 0);
	sleep_calls++;
	now_ticks += (uint64_t)interval * scale;
}

bool disable_serial_output = true;
bool disable_kprintf_output = true;
static char last_log[320];
void loader_log_line(const char *line) { snprintf(last_log, sizeof(last_log), "%s", line); }

static uint32_t cfg_pmic_adc5;
static bool PE_parse_boot_argn(const char *name, void *val, int sz)
{
	(void)sz;
	if (strcmp(name, "pmic_adc5") == 0) {
		*(uint32_t *)val = cfg_pmic_adc5;
		return true;
	}
	return false;
}

/* Mock SPMI v7 arbiter MMIO windows (core, cnfg, obsrvr, chnls) */
static uint32_t mock_core[0x3000 / 4];
static uint32_t mock_cnfg[0x4000 / 4];
static uint32_t mock_obsrvr[0x80000 / 4];
static uint32_t mock_chnl_wr[0x1000 / 4];
static uint32_t wr_map_count;
static uint8_t periph_regs[8][256]; /* indexed by APID 0..7 */
static uint16_t sdam0_next_code = 0x2000u;
static uint32_t inject_obsrv_drops, inject_wr_drops;
static uint32_t inject_obsrv_status, inject_wr_status;
static uint32_t obsrv_cmd_count, wr_cmd_count;

vm_offset_t ml_io_map(vm_offset_t phys, vm_size_t size)
{
	(void)size;
	if (phys == 0x0c400000UL) return (vm_offset_t)mock_core;
	if (phys == 0x0c42d000UL) return (vm_offset_t)mock_cnfg;
	if (phys == 0x0c440000UL) return (vm_offset_t)mock_obsrvr;
	if (phys >= 0x0c500000UL && phys < 0x0c900000UL) {
		wr_map_count++;
		return (vm_offset_t)mock_chnl_wr;
	}
	return 0;
}

/* Intercept arbiter register accesses inside annibale_spmi_adc5.c */
static uint32_t mock_rd32(vm_offset_t addr);
static void mock_wr32(vm_offset_t addr, uint32_t val);
#define adc5_rd32 mock_rd32
#define adc5_wr32 mock_wr32

static uint32_t mock_rd32(vm_offset_t addr) { return *(volatile uint32_t *)addr; }
static void mock_wr32(vm_offset_t addr, uint32_t val)
{
	*(volatile uint32_t *)addr = val;
	uintptr_t obs_base = (uintptr_t)mock_obsrvr;
	uintptr_t wr_base = (uintptr_t)mock_chnl_wr;
	if (addr >= obs_base && addr < obs_base + sizeof(mock_obsrvr)) {
		size_t rel = addr - obs_base;
		uint32_t apid = (uint32_t)(rel / 0x20u);
		if ((rel % 0x20u) == 0x00u && apid < 8u) {
			obsrv_cmd_count++;
			if (inject_obsrv_status != 0u) {
				mock_obsrvr[(rel + 0x08u) / 4u] = inject_obsrv_status;
				return;
			}
			if (inject_obsrv_drops > 0u) {
				inject_obsrv_drops--;
				mock_obsrvr[(rel + 0x08u) / 4u] = 0x8u; /* STATUS_DROPPED without DONE */
				return;
			}
			uint8_t reg = (uint8_t)((val >> 4) & 0xffu);
			uint32_t len = (val & 7u) + 1u;
			uint32_t d[2] = { 0, 0 };
			for (uint32_t i = 0; i < len; i++) {
				d[i / 4u] |= (uint32_t)periph_regs[apid][(uint8_t)(reg + i)] << (8u * (i % 4u));
			}
			mock_obsrvr[(rel + 0x18u) / 4u] = d[0];
			mock_obsrvr[(rel + 0x1cu) / 4u] = d[1];
			mock_obsrvr[(rel + 0x08u) / 4u] = 0x1u; /* STATUS_DONE */
		}
	} else if (addr >= wr_base && addr < wr_base + sizeof(mock_chnl_wr)) {
		size_t rel = addr - wr_base;
		if (rel == 0x00u) {
			wr_cmd_count++;
			if (inject_wr_status != 0u) {
				mock_chnl_wr[0x08u / 4u] = inject_wr_status;
				return;
			}
			if (inject_wr_drops > 0u) {
				inject_wr_drops--;
				mock_chnl_wr[0x08u / 4u] = 0x8u; /* STATUS_DROPPED without DONE */
				return;
			}
			uint8_t reg = (uint8_t)((val >> 4) & 0xffu);
			uint32_t len = (val & 7u) + 1u;
			uint32_t d[2] = { mock_chnl_wr[0x10u / 4u], mock_chnl_wr[0x14u / 4u] };
			for (uint32_t i = 0; i < len; i++) {
				periph_regs[2][(uint8_t)(reg + i)] = (uint8_t)(d[i / 4u] >> (8u * (i % 4u)));
			}
			if (reg == 0xe5u && len == 1u && (d[0] & 1u) != 0u) {
				periph_regs[2][0xe5u] = 0u;
				if ((periph_regs[2][0x50u] & 0x80u) != 0u) {
					periph_regs[2][0x5cu] = (uint8_t)(sdam0_next_code & 0xffu);
					periph_regs[2][0x5du] = (uint8_t)(sdam0_next_code >> 8);
					periph_regs[2][0x4au] |= 0x01u;
				} else if ((periph_regs[2][0x4bu] & 0x01u) != 0u) {
					periph_regs[2][0x4au] &= (uint8_t)~0x01u;
					periph_regs[2][0x4bu] = 0u;
				}
			}
			mock_chnl_wr[0x08u / 4u] = 0x1u; /* STATUS_DONE */
		}
	}
}

#include "annibale_spmi_adc5.c"

static void
setup_arbiter(uint8_t sdam0_owner)
{
	memset(mock_core, 0, sizeof(mock_core));
	memset(mock_cnfg, 0, sizeof(mock_cnfg));
	memset(mock_obsrvr, 0, sizeof(mock_obsrvr));
	memset(mock_chnl_wr, 0, sizeof(mock_chnl_wr));
	memset(periph_regs, 0, sizeof(periph_regs));
	wr_map_count = 0;
	sleep_calls = 0;
	inject_obsrv_drops = inject_wr_drops = 0;
	inject_obsrv_status = inject_wr_status = 0;
	obsrv_cmd_count = wr_cmd_count = 0;
	adc5_sdam0_wr = 0;
	adc5_active_ready = false;

	mock_core[0] = 0x70000000u; /* ARB_VERSION_7 */
	mock_core[1] = 8u;          /* 8 channels */
	/* APID 1: PMIC LITE 0x70c, owner 0 */
	mock_core[(0x2000u + 4u * 1u) / 4u] = (0x70cu << 8);
	mock_cnfg[1] = 0u;
	periph_regs[1][0x04] = 0x09u; periph_regs[1][0x05] = 0xc0u;
	periph_regs[1][0x10] = 0x00u; periph_regs[1][0x46] = 0x80u;
	periph_regs[1][0x50] = 0x04u; /* idx 1 = 125 C */
	periph_regs[1][0x51] = 0x04u; /* idx 1 = 145 C */

	/* APID 2: SDAM0 0x090 */
	mock_core[(0x2000u + 4u * 2u) / 4u] = (0x090u << 8);
	mock_cnfg[2] = sdam0_owner;
	periph_regs[2][0x40] = 0x22u; periph_regs[2][0x45] = 0x01u;

	/* APID 3: SDAM1 0x091, owner 2 */
	mock_core[(0x2000u + 4u * 3u) / 4u] = (0x091u << 8);
	mock_cnfg[3] = 2u;
	periph_regs[3][0x40] = 0x23u; periph_regs[3][0x45] = 0x01u;

	/* APID 4: PM8550 GPIO9 0x190, owner 2 */
	mock_core[(0x2000u + 4u * 4u) / 4u] = (0x190u << 8);
	mock_cnfg[4] = 2u;
	periph_regs[4][0x08] = 0x81u; periph_regs[4][0x40] = 0x01u; periph_regs[4][0x46] = 0x80u;
}

int
main(void)
{
	struct annibale_pmic_adc5_probe_snapshot snap;
	struct annibale_adc5_reading rd;
	struct sysctl_req req;

	/* 1. Default pmic_adc5=0: disabled, zero MMIO, read fails with completed_at=0. */
	setup_arbiter(0);
	cfg_pmic_adc5 = 0;
	annibale_spmi_adc5_init();
	assert(!annibale_spmi_adc5_probe_snapshot(&snap) && wr_map_count == 0);
	assert(annibale_adc5_read(ANN_ADC5_DISPLAY_THERM, &rd) == ANN_ADC5_ERR_INVAL);
	assert(!rd.valid && rd.completed_at == 0);
	assert(pmic_adc5_probe_sysctl(NULL, NULL, 0, &req) == 0 && strcmp(req.out, "disabled") == 0);

	/* 2. pmic_adc5=1: strictly read-only probe, zero write channel mapped, reports LITE/SDAM/GPIO9. */
	setup_arbiter(0);
	cfg_pmic_adc5 = 1;
	annibale_spmi_adc5_init();
	assert(annibale_spmi_adc5_probe_snapshot(&snap) && wr_map_count == 0);
	assert(snap.lite.valid && snap.lite.warn_mc == 125000 && snap.lite.shutdown_mc == 145000);
	assert(snap.sdam0_spmi.found && snap.sdam0_spmi.apid == 2 && snap.sdam0_spmi.owner == 0 && snap.sdam0_hs == 1);
	assert(snap.sdam1_spmi.found && snap.sdam1_spmi.apid == 3 && snap.sdam1_spmi.owner == 2);
	assert(snap.gpio9_spmi.found && snap.gpio9_spmi.apid == 4 && snap.gpio9_spmi.owner == 2);
	assert(snap.gpio9_status1 == 0x81u && snap.gpio9_mode_ctl == 0x01u && snap.gpio9_en_ctl == 0x80u);
	assert(pmic_adc5_probe_sysctl(NULL, NULL, 0, &req) == 0);
	assert(strstr(req.out, "warn=125C shut=145C") != NULL);
	assert(strstr(req.out, "gpio9(apid=4 own=2 st=0x81 mode=0x1 en=0x80)") != NULL);

	/* 3. pmic_adc5=2 with non-AP owner (owner=2): refuses mapping write window, returns NOT_OWNER. */
	setup_arbiter(2);
	cfg_pmic_adc5 = 2;
	annibale_spmi_adc5_init();
	assert(wr_map_count == 0 && !adc5_active_ready);
	assert(annibale_adc5_read(ANN_ADC5_USB_THERM, &rd) == ANN_ADC5_ERR_NOT_OWNER);
	assert(!rd.valid && rd.completed_at == 0);

	/* 4. pmic_adc5=2 with owner=0: active read returns completed_at > 0 and exact display/usb readings. */
	setup_arbiter(0);
	cfg_pmic_adc5 = 2;
	sdam0_next_code = 0x2000u;
	annibale_spmi_adc5_init();
	assert(wr_map_count == 1 && adc5_active_ready);
	assert(annibale_adc5_lookup_vchan(0x149u) == &annibale_adc5_k90_channels[ANN_ADC5_DISPLAY_THERM]);
	assert(annibale_adc5_lookup_vchan(0x747u) == &annibale_adc5_k90_channels[ANN_ADC5_USB_THERM]);
	assert(annibale_adc5_lookup_vchan(0x999u) == NULL);
	assert(annibale_adc5_read(ANN_ADC5_DISPLAY_THERM, &rd) == ANN_ADC5_OK);
	assert(rd.valid && rd.raw_table_val == 25600 && rd.temp_mc == 25000 && rd.completed_at > 0);
	uint64_t t1 = rd.completed_at;
	sdam0_next_code = 0x8000u;
	assert(annibale_adc5_read(ANN_ADC5_USB_THERM, &rd) == ANN_ADC5_OK);
	assert(rd.valid && rd.completed_at > t1);
	/* Bad code (Gen3 0x8000) clears completed_at to 0 (never reuses stale timestamp). */
	assert(annibale_adc5_read(ANN_ADC5_DISPLAY_THERM, &rd) == ANN_ADC5_ERR_BAD_CODE);
	assert(!rd.valid && rd.completed_at == 0);
	assert(spin_depth == 0 && mtx_depth == 0);

	/* 5. Transient SPMI v7 STATUS_DROPPED on both observer read and SDAM0 write retries outside
	 *    annibale_spmi_lock() (verified by spin_depth == 0 in delay_for_interval) without quarantining. */
	sdam0_next_code = 0x2000u;
	inject_obsrv_drops = 2u;
	inject_wr_drops = 3u;
	uint32_t sleeps_before = sleep_calls;
	assert(annibale_adc5_read(ANN_ADC5_DISPLAY_THERM, &rd) == ANN_ADC5_OK);
	assert(rd.valid && rd.temp_mc == 25000 && !adc5_sdam0_slot.quarantined);
	assert(sleep_calls >= sleeps_before + 5u);
	assert(adc5_spmi_drops == 5u && adc5_spmi_retries == 5u);

	/* 6. Live PMIC TEMP_ALARM_LITE (0x70c) read-only refresh detects runtime IRQ assertion
	 *    in pmic_adc5=2 and pmic_adc5=1 (with zero write channels mapped in mode=1). */
	struct annibale_pmic_lite_state live_lite;
	periph_regs[1][0x10] = 0x01u; /* runtime over-temp IRQ asserted */
	assert(annibale_spmi_pmic_lite_read(&live_lite) && live_lite.valid && live_lite.irq_active);
	assert(pmic_adc5_probe_sysctl(NULL, NULL, 0, &req) == 0);
	assert(strstr(req.out, "drop=5 retry=5") != NULL);
	assert(strstr(req.out, "irq=1 fe=1 warn=125C shut=145C") != NULL);

	setup_arbiter(0);
	cfg_pmic_adc5 = 1;
	annibale_spmi_adc5_init();
	assert(wr_map_count == 0);
	periph_regs[1][0x10] = 0x01u;
	assert(annibale_spmi_pmic_lite_read(&live_lite) && live_lite.valid && live_lite.irq_active);
	assert(wr_map_count == 0);

	/* 7. STATUS_DENIED must NEVER retry (exits immediately and quarantines on write fault). */
	setup_arbiter(0);
	cfg_pmic_adc5 = 2;
	annibale_spmi_adc5_init();
	inject_wr_status = 0x4u; /* STATUS_DENIED without DONE */
	wr_cmd_count = 0;
	sleeps_before = sleep_calls;
	assert(annibale_adc5_read(ANN_ADC5_DISPLAY_THERM, &rd) == ANN_ADC5_ERR_BUS);
	assert(wr_cmd_count == 1u && adc5_spmi_retries == 0u && sleep_calls == sleeps_before);
	assert(adc5_sdam0_slot.quarantined);

	/* 8. Exhausted STATUS_DROPPED bounds retries to SPMI_DROPPED_RETRIES and fails closed. */
	setup_arbiter(0);
	cfg_pmic_adc5 = 2;
	annibale_spmi_adc5_init();
	inject_wr_drops = 100u;
	wr_cmd_count = 0;
	assert(annibale_adc5_read(ANN_ADC5_DISPLAY_THERM, &rd) == ANN_ADC5_ERR_BUS);
	assert(wr_cmd_count == SPMI_DROPPED_RETRIES + 1u);
	assert(adc5_spmi_drops == SPMI_DROPPED_RETRIES + 1u && adc5_spmi_retries == SPMI_DROPPED_RETRIES);
	assert(adc5_sdam0_slot.quarantined);
	assert(spin_depth == 0 && mtx_depth == 0);

	puts("PASS: annibale_spmi_adc5.c runtime SPMI v7 probe, retry, live LITE, GPIO9 & completed_at (ASan+UBSan)");
	return 0;
}
'''


def main() -> None:
    assert HEADER.is_file(), f"missing {HEADER}"
    spmi_src = KERNEL_ROOT / "xnu/files/bsd/dev/annibale/annibale_spmi_adc5.c"
    spmi_hdr = KERNEL_ROOT / "xnu/files/bsd/sys/annibale_spmi_adc5.h"
    assert spmi_src.is_file() and spmi_hdr.is_file()

    with tempfile.TemporaryDirectory() as td:
        td_path = pathlib.Path(td)
        # 1. Pure C11 header + state machine ASan+UBSan test
        src = td_path / "test_pmic_adc5.c"
        exe = td_path / "test_pmic_adc5"
        src.write_text(TEST_C)
        subprocess.run([
            "cc", "-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
            "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
            f"-I{HEADER.parent}", str(src), "-o", str(exe),
        ], check=True)
        subprocess.run([str(exe)], check=True)

        # 2. Runtime annibale_spmi_adc5.c SPMI v7 arbiter mock ASan+UBSan test
        rsrc = td_path / "test_spmi_adc5_rt.c"
        rexe = td_path / "test_spmi_adc5_rt"
        # Strip real XNU kernel includes from annibale_spmi_adc5.c in temp copy
        rt_code = spmi_src.read_text()
        filtered = "\n".join(
            l for l in rt_code.splitlines()
            if not l.startswith("#include <kern/")
            and not l.startswith("#include <libkern/")
            and not l.startswith("#include <mach/")
            and not l.startswith("#include <pexpert/")
            and not l.startswith("#include <sys/sysctl.h>")
            and not l.startswith("#include <sys/systm.h>")
        )
        # Avoid redefinition of static inline adc5_rd32/adc5_wr32 when macro-redirected
        filtered = filtered.replace("static inline uint32_t\nadc5_rd32(", "static inline uint32_t\norig_adc5_rd32(")
        filtered = filtered.replace("static inline void\nadc5_wr32(", "static inline void\norig_adc5_wr32(")
        (td_path / "annibale_spmi_adc5.c").write_text(filtered)
        rsrc.write_text(RUNTIME_TEST_C)
        subprocess.run([
            "cc", "-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
            "-Wno-unused-function", "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
            f"-I{td_path}", f"-I{KERNEL_ROOT / 'xnu/files/bsd'}", f"-I{HEADER.parent}",
            str(rsrc), "-o", str(rexe),
        ], check=True)
        subprocess.run([str(rexe)], check=True)

        # 3. C++17 strict compilation check on sys/annibale_spmi_adc5.h (for IOKit C++ callers)
        cpp = td_path / "test_cpp17.cpp"
        cpp.write_text(
            "#define KERNEL 1\n"
            "#include <sys/annibale_spmi_adc5.h>\n"
            "int cpp_probe() { return (int)annibale_adc5_k90_channels[ANN_ADC5_DISPLAY_THERM].vchan; }\n"
        )
        subprocess.run([
            "c++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic", "-fsyntax-only",
            f"-I{KERNEL_ROOT / 'xnu/files/bsd'}", str(cpp),
        ], check=True)
        print("PASS: sys/annibale_spmi_adc5.h C++17 -Wall -Wextra -Werror -pedantic clean")


if __name__ == "__main__":
    main()
