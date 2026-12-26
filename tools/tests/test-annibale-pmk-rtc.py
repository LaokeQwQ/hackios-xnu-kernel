#!/usr/bin/env python3
"""Host ASan+UBSan C11 & C++17 tests for annibale_pmk_rtc.h (P9 Stage 2 PMK8550 RTC alarm wake)."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
HDR_DIR = ROOT / "xnu/files/bsd/dev/annibale"

TEST_SRC = r"""
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "annibale_pmk_rtc.h"

#define CHECK(expr) do { \
	if (!(expr)) { \
		fprintf(stderr, "FAIL %s:%d: %s\n", __func__, __LINE__, #expr); \
		return 1; \
	} \
} while (0)

struct write_rec {
	uint16_t ppid;
	uint8_t  reg;
	uint8_t  len;
	uint8_t  data[4];
};

struct fake_pmk {
	uint8_t          rtc_regs[256];
	uint8_t          alarm_regs[256];
	uint32_t         rtc_seq[4];
	int              rtc_seq_len;
	int              rtc_reads;
	int              write_count;
	int              rtc_write_count;
	struct write_rec writes[32];
	bool             corrupt_alarm_data_rb;
	bool             corrupt_alarm_en_rb;
	bool             stick_alarm_en_on_disarm;
	int              fail_read_at;
	int              read_count;
};

static void pmk_set_le32(uint8_t *dst, uint32_t v)
{
	dst[0] = (uint8_t)(v & 0xffu);
	dst[1] = (uint8_t)((v >> 8) & 0xffu);
	dst[2] = (uint8_t)((v >> 16) & 0xffu);
	dst[3] = (uint8_t)((v >> 24) & 0xffu);
}

static void pmk_init(struct fake_pmk *p, uint32_t now_secs)
{
	memset(p, 0, sizeof(*p));
	p->rtc_regs[ANNIBALE_PMK_RTC_REG_TYPE] = ANNIBALE_PMK_RTC_PERPH_TYPE;
	p->rtc_regs[ANNIBALE_PMK_RTC_REG_SUBTYPE] = 0x01u;
	p->rtc_regs[ANNIBALE_PMK_RTC_REG_CTRL] = ANNIBALE_PMK_RTC_CTRL_ENABLE;
	pmk_set_le32(&p->rtc_regs[ANNIBALE_PMK_RTC_REG_READ_DATA], now_secs);

	p->alarm_regs[ANNIBALE_PMK_ALARM_REG_TYPE] = ANNIBALE_PMK_RTC_PERPH_TYPE;
	p->alarm_regs[ANNIBALE_PMK_ALARM_REG_SUBTYPE] = 0x03u;
	p->alarm_regs[ANNIBALE_PMK_ALARM_REG_CTRL] = 0x00u;
	p->alarm_regs[ANNIBALE_PMK_ALARM_REG_CTRL2] = ANNIBALE_PMK_ALARM_CTRL2_CLEAR;
	p->alarm_regs[ANNIBALE_PMK_ALARM_REG_INT_RT] = 0x00u;
}

static bool fake_read(void *ctx, uint16_t ppid, uint8_t reg, uint8_t *buf, uint8_t len)
{
	struct fake_pmk *p = (struct fake_pmk *)ctx;
	p->read_count++;
	if (p->fail_read_at != 0 && p->read_count == p->fail_read_at) {
		return false;
	}
	if ((uint32_t)reg + (uint32_t)len > 256u) {
		return false;
	}
	if (ppid == ANNIBALE_PMK_RTC_PPID) {
		if (reg == ANNIBALE_PMK_RTC_REG_READ_DATA && len == 4u && p->rtc_seq_len > 0) {
			int idx = p->rtc_reads < p->rtc_seq_len ? p->rtc_reads : (p->rtc_seq_len - 1);
			p->rtc_reads++;
			pmk_set_le32(buf, p->rtc_seq[idx]);
			return true;
		}
		memcpy(buf, &p->rtc_regs[reg], len);
		return true;
	}
	if (ppid == ANNIBALE_PMK_ALARM_PPID) {
		memcpy(buf, &p->alarm_regs[reg], len);
		if (reg == ANNIBALE_PMK_ALARM_REG_DATA && len == 4u && p->corrupt_alarm_data_rb) {
			buf[0] ^= 0xffu;
		}
		if (reg == ANNIBALE_PMK_ALARM_REG_CTRL && len == 1u && p->corrupt_alarm_en_rb) {
			buf[0] &= (uint8_t)(~ANNIBALE_PMK_ALARM_CTRL_ENABLE);
		}
		return true;
	}
	return false;
}

static bool fake_write(void *ctx, uint16_t ppid, uint8_t reg, const uint8_t *buf, uint8_t len)
{
	struct fake_pmk *p = (struct fake_pmk *)ctx;
	if ((uint32_t)reg + (uint32_t)len > 256u || len > 4u) {
		return false;
	}
	if (p->write_count < 32) {
		struct write_rec *w = &p->writes[p->write_count];
		w->ppid = ppid;
		w->reg = reg;
		w->len = len;
		memset(w->data, 0, sizeof(w->data));
		memcpy(w->data, buf, len);
	}
	p->write_count++;
	if (ppid == ANNIBALE_PMK_RTC_PPID) {
		p->rtc_write_count++;
		memcpy(&p->rtc_regs[reg], buf, len);
		return true;
	}
	if (ppid == ANNIBALE_PMK_ALARM_PPID) {
		if (reg == ANNIBALE_PMK_ALARM_REG_CTRL && len == 1u && p->stick_alarm_en_on_disarm) {
			p->alarm_regs[reg] = ANNIBALE_PMK_ALARM_CTRL_ENABLE;
			return true;
		}
		memcpy(&p->alarm_regs[reg], buf, len);
		return true;
	}
	return false;
}

static int test_probe_and_rollover_read(void)
{
	struct fake_pmk p;
	pmk_init(&p, 0x12345678u);
	pmk_set_le32(&p.alarm_regs[ANNIBALE_PMK_ALARM_REG_DATA], 0x12345700u);
	p.alarm_regs[ANNIBALE_PMK_ALARM_REG_CTRL] = ANNIBALE_PMK_ALARM_CTRL_ENABLE;
	p.alarm_regs[ANNIBALE_PMK_ALARM_REG_INT_RT] = ANNIBALE_PMK_ALARM_IRQ_BIT;

	struct annibale_pmk_rtc_ops ops;
	ops.ctx = &p;
	ops.spmi_read = fake_read;
	ops.spmi_write = fake_write;

	struct annibale_pmk_rtc_info info;
	CHECK(annibale_pmk_rtc_probe_readonly(&ops, 2u, 0u, &info) == ANNIBALE_PMK_RTC_OK);
	CHECK(p.write_count == 0);
	CHECK(info.rtc_type == 0x06u && info.alarm_type == 0x06u);
	CHECK(info.rtc_enabled && info.alarm_enabled && info.alarm_writable);
	CHECK(info.rtc_secs == 0x12345678u && info.alarm_secs == 0x12345700u);

	/* Non-EE0 alarm owner sets alarm_writable=false with zero writes. */
	CHECK(annibale_pmk_rtc_probe_readonly(&ops, 2u, 4u, &info) == ANNIBALE_PMK_RTC_OK);
	CHECK(!info.alarm_writable && p.write_count == 0);

	/* Wrong peripheral type fails closed with ERR_IDENTITY. */
	p.alarm_regs[ANNIBALE_PMK_ALARM_REG_TYPE] = 0x55u;
	CHECK(annibale_pmk_rtc_probe_readonly(&ops, 0u, 0u, &info) == ANNIBALE_PMK_RTC_ERR_IDENTITY);
	CHECK(p.write_count == 0);

	/* Single-second boundary rollover succeeds on 3rd read. */
	pmk_init(&p, 100u);
	p.rtc_seq[0] = 999u;
	p.rtc_seq[1] = 1000u;
	p.rtc_seq[2] = 1000u;
	p.rtc_seq_len = 3;
	uint32_t secs = 0u;
	CHECK(annibale_pmk_rtc_read_secs(&ops, &secs) == ANNIBALE_PMK_RTC_OK);
	CHECK(secs == 1000u && p.rtc_reads == 3 && p.write_count == 0);

	/* Continuously unstable ticks fail ERR_UNSTABLE. */
	p.rtc_reads = 0;
	p.rtc_seq[0] = 100u;
	p.rtc_seq[1] = 101u;
	p.rtc_seq[2] = 102u;
	p.rtc_seq_len = 3;
	CHECK(annibale_pmk_rtc_read_secs(&ops, &secs) == ANNIBALE_PMK_RTC_ERR_UNSTABLE);
	return 0;
}

static int test_arm_gates_and_ordering(void)
{
	struct fake_pmk p;
	pmk_init(&p, 1000000u);
	struct annibale_pmk_rtc_ops ops;
	ops.ctx = &p;
	ops.spmi_read = fake_read;
	ops.spmi_write = fake_write;

	uint32_t target = 0u;

	/* Zero-write owner gate: non-EE0 owner refused with 0 writes. */
	CHECK(annibale_pmk_rtc_arm_alarm(&ops, 1u, 60u, &target) == ANNIBALE_PMK_RTC_ERR_OWNER);
	CHECK(p.write_count == 0);

	/* Range bounds refused with 0 writes. */
	CHECK(annibale_pmk_rtc_arm_alarm(&ops, 0u, 0u, &target) == ANNIBALE_PMK_RTC_ERR_RANGE);
	CHECK(annibale_pmk_rtc_arm_alarm(&ops, 0u, ANNIBALE_PMK_RTC_MAX_DELTA_SECS + 1u, &target) == ANNIBALE_PMK_RTC_ERR_RANGE);
	CHECK(p.write_count == 0);

	/* RTC disabled refused with 0 writes. */
	p.rtc_regs[ANNIBALE_PMK_RTC_REG_CTRL] = 0x00u;
	CHECK(annibale_pmk_rtc_arm_alarm(&ops, 0u, 60u, &target) == ANNIBALE_PMK_RTC_ERR_RTC_DISABLED);
	CHECK(p.write_count == 0);
	p.rtc_regs[ANNIBALE_PMK_RTC_REG_CTRL] = ANNIBALE_PMK_RTC_CTRL_ENABLE;

	/* Overflow refused with 0 writes. */
	pmk_set_le32(&p.rtc_regs[ANNIBALE_PMK_RTC_REG_READ_DATA], UINT32_MAX - 5u);
	CHECK(annibale_pmk_rtc_arm_alarm(&ops, 0u, 10u, &target) == ANNIBALE_PMK_RTC_ERR_OVERFLOW);
	CHECK(p.write_count == 0);

	/* Normal arm verifies exact 6-write hardware sequence and zero writes to 0x061. */
	pmk_init(&p, 1700000000u);
	p.alarm_regs[ANNIBALE_PMK_ALARM_REG_CTRL] = 0x85u; /* previously enabled + reserved bits */
	p.alarm_regs[ANNIBALE_PMK_ALARM_REG_CTRL2] = 0x05u; /* CLEAR bit 0 set + bit 2 */
	CHECK(annibale_pmk_rtc_arm_alarm(&ops, 0u, 120u, &target) == ANNIBALE_PMK_RTC_OK);
	CHECK(target == 1700000120u);
	CHECK(p.rtc_write_count == 0);
	CHECK(p.write_count == 6);
	/* 0: disable alarm preserving lower bits */
	CHECK(p.writes[0].ppid == 0x062u && p.writes[0].reg == 0x46u && p.writes[0].data[0] == 0x05u);
	/* 1: clear alarm status bit in CTRL2 preserving bit 2 */
	CHECK(p.writes[1].ppid == 0x062u && p.writes[1].reg == 0x48u && p.writes[1].data[0] == 0x04u);
	/* 2: clear latched IRQ 1 */
	CHECK(p.writes[2].ppid == 0x062u && p.writes[2].reg == 0x14u && p.writes[2].data[0] == 0x02u);
	/* 3: write 4-byte LE match seconds */
	CHECK(p.writes[3].ppid == 0x062u && p.writes[3].reg == 0x40u && p.writes[3].len == 4u);
	CHECK(annibale_pmk_get_le32(p.writes[3].data) == 1700000120u);
	/* 4: unmask IRQ 1 */
	CHECK(p.writes[4].ppid == 0x062u && p.writes[4].reg == 0x15u && p.writes[4].data[0] == 0x02u);
	/* 5: enable alarm preserving lower bits */
	CHECK(p.writes[5].ppid == 0x062u && p.writes[5].reg == 0x46u && p.writes[5].data[0] == 0x85u);
	return 0;
}

static int test_readback_failures_and_disarm(void)
{
	struct fake_pmk p;
	struct annibale_pmk_rtc_ops ops;
	ops.ctx = &p;
	ops.spmi_read = fake_read;
	ops.spmi_write = fake_write;

	/* Data readback mismatch leaves alarm disabled and never unmasks IRQ. */
	pmk_init(&p, 5000u);
	p.corrupt_alarm_data_rb = true;
	CHECK(annibale_pmk_rtc_arm_alarm(&ops, 0u, 30u, NULL) == ANNIBALE_PMK_RTC_ERR_READBACK);
	CHECK(p.write_count == 4);
	CHECK((p.alarm_regs[ANNIBALE_PMK_ALARM_REG_CTRL] & ANNIBALE_PMK_ALARM_CTRL_ENABLE) == 0u);

	/* Enable readback mismatch rolls back IRQ enable and alarm enable. */
	pmk_init(&p, 5000u);
	p.corrupt_alarm_en_rb = true;
	CHECK(annibale_pmk_rtc_arm_alarm(&ops, 0u, 30u, NULL) == ANNIBALE_PMK_RTC_ERR_READBACK);
	CHECK(p.write_count == 8);
	CHECK(p.writes[6].reg == ANNIBALE_PMK_ALARM_REG_INT_EN_CLR);
	CHECK(p.writes[7].reg == ANNIBALE_PMK_ALARM_REG_CTRL &&
	    (p.writes[7].data[0] & ANNIBALE_PMK_ALARM_CTRL_ENABLE) == 0u);

	/* Disarm owner gate + clean disarm preserving 0x6240 data register. */
	pmk_init(&p, 5000u);
	pmk_set_le32(&p.alarm_regs[ANNIBALE_PMK_ALARM_REG_DATA], 0xdeadbeefu);
	p.alarm_regs[ANNIBALE_PMK_ALARM_REG_CTRL] = ANNIBALE_PMK_ALARM_CTRL_ENABLE;
	CHECK(annibale_pmk_rtc_disarm_alarm(&ops, 3u) == ANNIBALE_PMK_RTC_ERR_OWNER);
	CHECK(p.write_count == 0);
	CHECK(annibale_pmk_rtc_disarm_alarm(&ops, 0u) == ANNIBALE_PMK_RTC_OK);
	CHECK((p.alarm_regs[ANNIBALE_PMK_ALARM_REG_CTRL] & ANNIBALE_PMK_ALARM_CTRL_ENABLE) == 0u);
	CHECK(annibale_pmk_get_le32(&p.alarm_regs[ANNIBALE_PMK_ALARM_REG_DATA]) == 0xdeadbeefu);
	CHECK(p.rtc_write_count == 0);

	/* Disarm readback mismatch reported cleanly. */
	pmk_init(&p, 5000u);
	p.stick_alarm_en_on_disarm = true;
	CHECK(annibale_pmk_rtc_disarm_alarm(&ops, 0u) == ANNIBALE_PMK_RTC_ERR_READBACK);
	return 0;
}

int main(void)
{
	if (test_probe_and_rollover_read() != 0) return 1;
	if (test_arm_gates_and_ordering() != 0) return 1;
	if (test_readback_failures_and_disarm() != 0) return 1;
	printf("test-annibale-pmk-rtc: PASS\n");
	return 0;
}
"""


def run_variant(tmp: Path, compiler: str, std_flag: str, suffix: str) -> None:
    src = tmp / f"test_pmk_rtc{suffix}"
    exe = tmp / f"test_pmk_rtc_{std_flag.replace('=', '_')}"
    src.write_text(TEST_SRC)
    cmd = [
        compiler,
        std_flag,
        "-O1",
        "-g",
        "-Wall",
        "-Wextra",
        "-Werror",
        "-Wshadow",
        "-Wconversion",
        "-Wpedantic",
        "-fsanitize=address,undefined",
        "-fno-sanitize-recover=all",
        f"-I{HDR_DIR}",
        str(src),
        "-o",
        str(exe),
    ]
    subprocess.run(cmd, check=True)
    subprocess.run([str(exe)], check=True)


def main() -> None:
    with tempfile.TemporaryDirectory(prefix="pmk-rtc-") as d:
        tmp = Path(d)
        run_variant(tmp, "cc", "-std=c11", ".c")
        run_variant(tmp, "c++", "-std=c++17", ".cpp")


if __name__ == "__main__":
    main()
