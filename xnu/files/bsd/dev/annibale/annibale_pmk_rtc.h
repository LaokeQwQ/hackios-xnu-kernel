/*
 * Standalone Wave 3 helper for PMK8550 RTC & Alarm wake programming (P9 Stage 2).
 *
 * Register layout verified from REDMI K90 (annibale) device tree
 * (rtc@6100 compatible = "qcom,pmk8350-rtc"; reg = <0x6100 0x6200>;
 * interrupts = <0x00 0x62 0x01 0x01>), annibale_ufs_rw.inc (ppid 0x061 reg 0x48),
 * annibale_pon_log.inc ({0x0621, "RTC_ALARM"}), and Linux drivers/rtc/rtc-pm8xxx.c
 * (pmk8350_regs).
 *
 * Safety invariants:
 * - Never writes the RTC wall-clock peripheral (ppid 0x061).
 * - Refuses every alarm write with zero bus transfers unless alarm_owner == EE 0.
 * - Verifies RTC hardware enable and 32-bit target readback before arming alarm.
 */
#ifndef _ANNIBALE_PMK_RTC_H_
#define _ANNIBALE_PMK_RTC_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ANNIBALE_PMK_RTC_PPID                   0x061u  /* SID 0, PID 0x61: rtc@6100 */
#define ANNIBALE_PMK_ALARM_PPID                 0x062u  /* SID 0, PID 0x62: alarm@6200 */
#define ANNIBALE_PMK_RTC_PERPH_TYPE             0x06u   /* QPNP RTC peripheral class */
#define ANNIBALE_PMK_RTC_EE_APPS                0u      /* SPMI v7 EE 0 (HLOS/Apps) */

/* RTC peripheral (ppid 0x061) registers */
#define ANNIBALE_PMK_RTC_REG_TYPE               0x04u
#define ANNIBALE_PMK_RTC_REG_SUBTYPE            0x05u
#define ANNIBALE_PMK_RTC_REG_WRITE_DATA         0x40u   /* never written here */
#define ANNIBALE_PMK_RTC_REG_CTRL               0x46u
#define ANNIBALE_PMK_RTC_REG_READ_DATA          0x48u   /* 4-byte LE seconds */
#define ANNIBALE_PMK_RTC_CTRL_ENABLE            0x80u

/* Alarm peripheral (ppid 0x062) registers */
#define ANNIBALE_PMK_ALARM_REG_TYPE             0x04u
#define ANNIBALE_PMK_ALARM_REG_SUBTYPE          0x05u
#define ANNIBALE_PMK_ALARM_REG_INT_RT           0x10u
#define ANNIBALE_PMK_ALARM_REG_INT_LATCH_CLR    0x14u
#define ANNIBALE_PMK_ALARM_REG_INT_EN_SET       0x15u
#define ANNIBALE_PMK_ALARM_REG_INT_EN_CLR       0x16u
#define ANNIBALE_PMK_ALARM_REG_DATA             0x40u   /* 4-byte LE match seconds */
#define ANNIBALE_PMK_ALARM_REG_CTRL             0x46u
#define ANNIBALE_PMK_ALARM_REG_CTRL2            0x48u
#define ANNIBALE_PMK_ALARM_IRQ_BIT              (1u << 1) /* DTS <0x00 0x62 0x01 0x01> */
#define ANNIBALE_PMK_ALARM_CTRL_ENABLE          0x80u
#define ANNIBALE_PMK_ALARM_CTRL2_CLEAR          0x01u

/* Bounded wake horizon: 1 second to 30 days */
#define ANNIBALE_PMK_RTC_MIN_DELTA_SECS         1u
#define ANNIBALE_PMK_RTC_MAX_DELTA_SECS         (30u * 86400u)

enum annibale_pmk_rtc_err {
	ANNIBALE_PMK_RTC_OK = 0,
	ANNIBALE_PMK_RTC_ERR_ARGS,
	ANNIBALE_PMK_RTC_ERR_OWNER,
	ANNIBALE_PMK_RTC_ERR_RANGE,
	ANNIBALE_PMK_RTC_ERR_IDENTITY,
	ANNIBALE_PMK_RTC_ERR_BUS,
	ANNIBALE_PMK_RTC_ERR_UNSTABLE,
	ANNIBALE_PMK_RTC_ERR_RTC_DISABLED,
	ANNIBALE_PMK_RTC_ERR_OVERFLOW,
	ANNIBALE_PMK_RTC_ERR_READBACK
};

struct annibale_pmk_rtc_ops {
	void *ctx;
	bool (*spmi_read)(void *ctx, uint16_t ppid, uint8_t reg, uint8_t *buf, uint8_t len);
	bool (*spmi_write)(void *ctx, uint16_t ppid, uint8_t reg, const uint8_t *buf, uint8_t len);
};

struct annibale_pmk_rtc_info {
	uint8_t  rtc_type;
	uint8_t  rtc_subtype;
	uint8_t  rtc_ctrl;
	uint8_t  rtc_owner;
	uint8_t  alarm_type;
	uint8_t  alarm_subtype;
	uint8_t  alarm_ctrl;
	uint8_t  alarm_ctrl2;
	uint8_t  alarm_int_rt;
	uint8_t  alarm_owner;
	bool     rtc_enabled;
	bool     alarm_enabled;
	bool     alarm_writable;
	uint32_t rtc_secs;
	uint32_t alarm_secs;
};

static inline uint32_t
annibale_pmk_get_le32(const uint8_t b[4])
{
	return (uint32_t)b[0] |
	    ((uint32_t)b[1] << 8) |
	    ((uint32_t)b[2] << 16) |
	    ((uint32_t)b[3] << 24);
}

static inline void
annibale_pmk_put_le32(uint8_t b[4], uint32_t v)
{
	b[0] = (uint8_t)(v & 0xffu);
	b[1] = (uint8_t)((v >> 8) & 0xffu);
	b[2] = (uint8_t)((v >> 16) & 0xffu);
	b[3] = (uint8_t)((v >> 24) & 0xffu);
}

/*
 * Rollover-safe read of the 32-bit RTC seconds counter (ppid 0x061 reg 0x48).
 * Reads consecutively until two adjacent samples match (up to 3 reads, tolerating
 * one real 1-second boundary rollover). Zero SPMI writes.
 */
static inline enum annibale_pmk_rtc_err
annibale_pmk_rtc_read_secs(const struct annibale_pmk_rtc_ops *ops, uint32_t *secs_out)
{
	if (ops == NULL || ops->spmi_read == NULL || secs_out == NULL) {
		return ANNIBALE_PMK_RTC_ERR_ARGS;
	}
	uint8_t raw[4];
	if (!ops->spmi_read(ops->ctx, ANNIBALE_PMK_RTC_PPID, ANNIBALE_PMK_RTC_REG_READ_DATA, raw, 4u)) {
		return ANNIBALE_PMK_RTC_ERR_BUS;
	}
	uint32_t prev = annibale_pmk_get_le32(raw);

	for (unsigned attempt = 0u; attempt < 2u; attempt++) {
		if (!ops->spmi_read(ops->ctx, ANNIBALE_PMK_RTC_PPID, ANNIBALE_PMK_RTC_REG_READ_DATA, raw, 4u)) {
			return ANNIBALE_PMK_RTC_ERR_BUS;
		}
		uint32_t cur = annibale_pmk_get_le32(raw);
		if (cur == prev) {
			*secs_out = cur;
			return ANNIBALE_PMK_RTC_OK;
		}
		prev = cur;
	}
	return ANNIBALE_PMK_RTC_ERR_UNSTABLE;
}

/*
 * Strictly read-only diagnostic snapshot of PMK8550 rtc@6100 and alarm@6200.
 * Zero SPMI writes; verifies QPNP RTC peripheral class (type == 0x06).
 */
static inline enum annibale_pmk_rtc_err
annibale_pmk_rtc_probe_readonly(const struct annibale_pmk_rtc_ops *ops,
    uint8_t rtc_owner, uint8_t alarm_owner, struct annibale_pmk_rtc_info *info)
{
	if (ops == NULL || ops->spmi_read == NULL || info == NULL) {
		return ANNIBALE_PMK_RTC_ERR_ARGS;
	}
	info->rtc_type = 0u;
	info->rtc_subtype = 0u;
	info->rtc_ctrl = 0u;
	info->rtc_owner = rtc_owner;
	info->alarm_type = 0u;
	info->alarm_subtype = 0u;
	info->alarm_ctrl = 0u;
	info->alarm_ctrl2 = 0u;
	info->alarm_int_rt = 0u;
	info->alarm_owner = alarm_owner;
	info->rtc_enabled = false;
	info->alarm_enabled = false;
	info->alarm_writable = (alarm_owner == ANNIBALE_PMK_RTC_EE_APPS);
	info->rtc_secs = 0u;
	info->alarm_secs = 0u;

	uint8_t id[2];
	if (!ops->spmi_read(ops->ctx, ANNIBALE_PMK_RTC_PPID, ANNIBALE_PMK_RTC_REG_TYPE, id, 2u)) {
		return ANNIBALE_PMK_RTC_ERR_BUS;
	}
	info->rtc_type = id[0];
	info->rtc_subtype = id[1];

	if (!ops->spmi_read(ops->ctx, ANNIBALE_PMK_ALARM_PPID, ANNIBALE_PMK_ALARM_REG_TYPE, id, 2u)) {
		return ANNIBALE_PMK_RTC_ERR_BUS;
	}
	info->alarm_type = id[0];
	info->alarm_subtype = id[1];

	if (info->rtc_type != ANNIBALE_PMK_RTC_PERPH_TYPE ||
	    info->alarm_type != ANNIBALE_PMK_RTC_PERPH_TYPE) {
		return ANNIBALE_PMK_RTC_ERR_IDENTITY;
	}

	uint8_t byte = 0u;
	if (!ops->spmi_read(ops->ctx, ANNIBALE_PMK_RTC_PPID, ANNIBALE_PMK_RTC_REG_CTRL, &byte, 1u)) {
		return ANNIBALE_PMK_RTC_ERR_BUS;
	}
	info->rtc_ctrl = byte;
	info->rtc_enabled = (byte & ANNIBALE_PMK_RTC_CTRL_ENABLE) != 0u;

	enum annibale_pmk_rtc_err r = annibale_pmk_rtc_read_secs(ops, &info->rtc_secs);
	if (r != ANNIBALE_PMK_RTC_OK) {
		return r;
	}

	uint8_t alarm_raw[4];
	if (!ops->spmi_read(ops->ctx, ANNIBALE_PMK_ALARM_PPID, ANNIBALE_PMK_ALARM_REG_DATA, alarm_raw, 4u) ||
	    !ops->spmi_read(ops->ctx, ANNIBALE_PMK_ALARM_PPID, ANNIBALE_PMK_ALARM_REG_CTRL, &info->alarm_ctrl, 1u) ||
	    !ops->spmi_read(ops->ctx, ANNIBALE_PMK_ALARM_PPID, ANNIBALE_PMK_ALARM_REG_CTRL2, &info->alarm_ctrl2, 1u) ||
	    !ops->spmi_read(ops->ctx, ANNIBALE_PMK_ALARM_PPID, ANNIBALE_PMK_ALARM_REG_INT_RT, &info->alarm_int_rt, 1u)) {
		return ANNIBALE_PMK_RTC_ERR_BUS;
	}
	info->alarm_secs = annibale_pmk_get_le32(alarm_raw);
	info->alarm_enabled = (info->alarm_ctrl & ANNIBALE_PMK_ALARM_CTRL_ENABLE) != 0u;
	return ANNIBALE_PMK_RTC_OK;
}

/*
 * Program PMK8550 alarm@6200 to fire delta_secs from the live RTC counter.
 * Sequence mirrors Linux rtc-pm8xxx.c: verify owner == EE 0, verify identity and
 * RTC enable, disable alarm, clear pending status/latch, write 4-byte LE match
 * value, readback-verify match value, unmask alarm IRQ, enable alarm, readback.
 */
static inline enum annibale_pmk_rtc_err
annibale_pmk_rtc_arm_alarm(const struct annibale_pmk_rtc_ops *ops,
    uint8_t alarm_owner, uint32_t delta_secs, uint32_t *target_secs_out)
{
	if (ops == NULL || ops->spmi_read == NULL || ops->spmi_write == NULL) {
		return ANNIBALE_PMK_RTC_ERR_ARGS;
	}
	if (alarm_owner != ANNIBALE_PMK_RTC_EE_APPS) {
		return ANNIBALE_PMK_RTC_ERR_OWNER;
	}
	if (delta_secs < ANNIBALE_PMK_RTC_MIN_DELTA_SECS ||
	    delta_secs > ANNIBALE_PMK_RTC_MAX_DELTA_SECS) {
		return ANNIBALE_PMK_RTC_ERR_RANGE;
	}

	uint8_t rtc_id[2], alarm_id[2], rtc_ctrl = 0u;
	if (!ops->spmi_read(ops->ctx, ANNIBALE_PMK_RTC_PPID, ANNIBALE_PMK_RTC_REG_TYPE, rtc_id, 2u) ||
	    !ops->spmi_read(ops->ctx, ANNIBALE_PMK_ALARM_PPID, ANNIBALE_PMK_ALARM_REG_TYPE, alarm_id, 2u)) {
		return ANNIBALE_PMK_RTC_ERR_BUS;
	}
	if (rtc_id[0] != ANNIBALE_PMK_RTC_PERPH_TYPE ||
	    alarm_id[0] != ANNIBALE_PMK_RTC_PERPH_TYPE) {
		return ANNIBALE_PMK_RTC_ERR_IDENTITY;
	}
	if (!ops->spmi_read(ops->ctx, ANNIBALE_PMK_RTC_PPID, ANNIBALE_PMK_RTC_REG_CTRL, &rtc_ctrl, 1u)) {
		return ANNIBALE_PMK_RTC_ERR_BUS;
	}
	if ((rtc_ctrl & ANNIBALE_PMK_RTC_CTRL_ENABLE) == 0u) {
		return ANNIBALE_PMK_RTC_ERR_RTC_DISABLED;
	}

	uint32_t now_secs = 0u;
	enum annibale_pmk_rtc_err r = annibale_pmk_rtc_read_secs(ops, &now_secs);
	if (r != ANNIBALE_PMK_RTC_OK) {
		return r;
	}
	if (delta_secs > UINT32_MAX - now_secs) {
		return ANNIBALE_PMK_RTC_ERR_OVERFLOW;
	}
	uint32_t target = now_secs + delta_secs;

	uint8_t ctrl = 0u, ctrl2 = 0u;
	if (!ops->spmi_read(ops->ctx, ANNIBALE_PMK_ALARM_PPID, ANNIBALE_PMK_ALARM_REG_CTRL, &ctrl, 1u) ||
	    !ops->spmi_read(ops->ctx, ANNIBALE_PMK_ALARM_PPID, ANNIBALE_PMK_ALARM_REG_CTRL2, &ctrl2, 1u)) {
		return ANNIBALE_PMK_RTC_ERR_BUS;
	}

	uint8_t dis = (uint8_t)(ctrl & (uint8_t)(~ANNIBALE_PMK_ALARM_CTRL_ENABLE));
	uint8_t clr2 = (uint8_t)(ctrl2 & (uint8_t)(~ANNIBALE_PMK_ALARM_CTRL2_CLEAR));
	uint8_t irq_bit = (uint8_t)ANNIBALE_PMK_ALARM_IRQ_BIT;
	uint8_t raw[4], rb_raw[4];
	annibale_pmk_put_le32(raw, target);

	if (!ops->spmi_write(ops->ctx, ANNIBALE_PMK_ALARM_PPID, ANNIBALE_PMK_ALARM_REG_CTRL, &dis, 1u) ||
	    !ops->spmi_write(ops->ctx, ANNIBALE_PMK_ALARM_PPID, ANNIBALE_PMK_ALARM_REG_CTRL2, &clr2, 1u) ||
	    !ops->spmi_write(ops->ctx, ANNIBALE_PMK_ALARM_PPID, ANNIBALE_PMK_ALARM_REG_INT_LATCH_CLR, &irq_bit, 1u) ||
	    !ops->spmi_write(ops->ctx, ANNIBALE_PMK_ALARM_PPID, ANNIBALE_PMK_ALARM_REG_DATA, raw, 4u)) {
		return ANNIBALE_PMK_RTC_ERR_BUS;
	}

	if (!ops->spmi_read(ops->ctx, ANNIBALE_PMK_ALARM_PPID, ANNIBALE_PMK_ALARM_REG_DATA, rb_raw, 4u)) {
		return ANNIBALE_PMK_RTC_ERR_BUS;
	}
	if (annibale_pmk_get_le32(rb_raw) != target) {
		return ANNIBALE_PMK_RTC_ERR_READBACK;
	}

	uint8_t en = (uint8_t)(dis | ANNIBALE_PMK_ALARM_CTRL_ENABLE);
	if (!ops->spmi_write(ops->ctx, ANNIBALE_PMK_ALARM_PPID, ANNIBALE_PMK_ALARM_REG_INT_EN_SET, &irq_bit, 1u) ||
	    !ops->spmi_write(ops->ctx, ANNIBALE_PMK_ALARM_PPID, ANNIBALE_PMK_ALARM_REG_CTRL, &en, 1u)) {
		(void)ops->spmi_write(ops->ctx, ANNIBALE_PMK_ALARM_PPID, ANNIBALE_PMK_ALARM_REG_INT_EN_CLR, &irq_bit, 1u);
		(void)ops->spmi_write(ops->ctx, ANNIBALE_PMK_ALARM_PPID, ANNIBALE_PMK_ALARM_REG_CTRL, &dis, 1u);
		return ANNIBALE_PMK_RTC_ERR_BUS;
	}

	uint8_t rb_ctrl = 0u;
	if (!ops->spmi_read(ops->ctx, ANNIBALE_PMK_ALARM_PPID, ANNIBALE_PMK_ALARM_REG_CTRL, &rb_ctrl, 1u)) {
		(void)ops->spmi_write(ops->ctx, ANNIBALE_PMK_ALARM_PPID, ANNIBALE_PMK_ALARM_REG_INT_EN_CLR, &irq_bit, 1u);
		(void)ops->spmi_write(ops->ctx, ANNIBALE_PMK_ALARM_PPID, ANNIBALE_PMK_ALARM_REG_CTRL, &dis, 1u);
		return ANNIBALE_PMK_RTC_ERR_BUS;
	}
	if ((rb_ctrl & ANNIBALE_PMK_ALARM_CTRL_ENABLE) == 0u) {
		(void)ops->spmi_write(ops->ctx, ANNIBALE_PMK_ALARM_PPID, ANNIBALE_PMK_ALARM_REG_INT_EN_CLR, &irq_bit, 1u);
		(void)ops->spmi_write(ops->ctx, ANNIBALE_PMK_ALARM_PPID, ANNIBALE_PMK_ALARM_REG_CTRL, &dis, 1u);
		return ANNIBALE_PMK_RTC_ERR_READBACK;
	}

	if (target_secs_out != NULL) {
		*target_secs_out = target;
	}
	return ANNIBALE_PMK_RTC_OK;
}

/*
 * Disarm alarm@6200, mask and clear its IRQ, and verify ALARM_ENABLE reads 0.
 * Preserves alarm data register 0x6240 untouched.
 */
static inline enum annibale_pmk_rtc_err
annibale_pmk_rtc_disarm_alarm(const struct annibale_pmk_rtc_ops *ops, uint8_t alarm_owner)
{
	if (ops == NULL || ops->spmi_read == NULL || ops->spmi_write == NULL) {
		return ANNIBALE_PMK_RTC_ERR_ARGS;
	}
	if (alarm_owner != ANNIBALE_PMK_RTC_EE_APPS) {
		return ANNIBALE_PMK_RTC_ERR_OWNER;
	}
	uint8_t alarm_id[2], ctrl = 0u, ctrl2 = 0u;
	if (!ops->spmi_read(ops->ctx, ANNIBALE_PMK_ALARM_PPID, ANNIBALE_PMK_ALARM_REG_TYPE, alarm_id, 2u)) {
		return ANNIBALE_PMK_RTC_ERR_BUS;
	}
	if (alarm_id[0] != ANNIBALE_PMK_RTC_PERPH_TYPE) {
		return ANNIBALE_PMK_RTC_ERR_IDENTITY;
	}
	if (!ops->spmi_read(ops->ctx, ANNIBALE_PMK_ALARM_PPID, ANNIBALE_PMK_ALARM_REG_CTRL, &ctrl, 1u) ||
	    !ops->spmi_read(ops->ctx, ANNIBALE_PMK_ALARM_PPID, ANNIBALE_PMK_ALARM_REG_CTRL2, &ctrl2, 1u)) {
		return ANNIBALE_PMK_RTC_ERR_BUS;
	}

	uint8_t dis = (uint8_t)(ctrl & (uint8_t)(~ANNIBALE_PMK_ALARM_CTRL_ENABLE));
	uint8_t clr2 = (uint8_t)(ctrl2 & (uint8_t)(~ANNIBALE_PMK_ALARM_CTRL2_CLEAR));
	uint8_t irq_bit = (uint8_t)ANNIBALE_PMK_ALARM_IRQ_BIT;
	if (!ops->spmi_write(ops->ctx, ANNIBALE_PMK_ALARM_PPID, ANNIBALE_PMK_ALARM_REG_CTRL, &dis, 1u) ||
	    !ops->spmi_write(ops->ctx, ANNIBALE_PMK_ALARM_PPID, ANNIBALE_PMK_ALARM_REG_INT_EN_CLR, &irq_bit, 1u) ||
	    !ops->spmi_write(ops->ctx, ANNIBALE_PMK_ALARM_PPID, ANNIBALE_PMK_ALARM_REG_CTRL2, &clr2, 1u) ||
	    !ops->spmi_write(ops->ctx, ANNIBALE_PMK_ALARM_PPID, ANNIBALE_PMK_ALARM_REG_INT_LATCH_CLR, &irq_bit, 1u)) {
		return ANNIBALE_PMK_RTC_ERR_BUS;
	}

	uint8_t rb_ctrl = 0u;
	if (!ops->spmi_read(ops->ctx, ANNIBALE_PMK_ALARM_PPID, ANNIBALE_PMK_ALARM_REG_CTRL, &rb_ctrl, 1u)) {
		return ANNIBALE_PMK_RTC_ERR_BUS;
	}
	if ((rb_ctrl & ANNIBALE_PMK_ALARM_CTRL_ENABLE) != 0u) {
		return ANNIBALE_PMK_RTC_ERR_READBACK;
	}
	return ANNIBALE_PMK_RTC_OK;
}

#ifdef __cplusplus
}
#endif

#endif /* _ANNIBALE_PMK_RTC_H_ */
