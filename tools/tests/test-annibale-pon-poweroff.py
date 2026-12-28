#!/usr/bin/env python3
"""Host ASan+UBSan C11 & C++17 tests for annibale_pon_poweroff.h (#40-8 P20 shutdown + #120 boot-next codec)."""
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
#include "annibale_pon_poweroff.h"

#define CHECK(expr) do { \
	if (!(expr)) { \
		fprintf(stderr, "FAIL %s:%d: %s\n", __func__, __LINE__, #expr); \
		return 1; \
	} \
} while (0)

enum ev_kind { EV_WRITE = 1, EV_DELAY = 2 };

struct pon_event {
	enum ev_kind kind;
	uint8_t      reg;
	uint8_t      val;
	uint32_t     us;
};

struct fake_pon {
	uint8_t          regs[256];
	int              write_count;
	int              ev_count;
	struct pon_event evs[16];
	bool             corrupt_ctl_rb;
	bool             corrupt_ctl2_rb;
};

static void pon_init(struct fake_pon *p)
{
	memset(p, 0, sizeof(*p));
	p->regs[ANNIBALE_PON_HLOS_REG_TYPE] = ANNIBALE_PON_HLOS_EXPECTED_TYPE;
	p->regs[ANNIBALE_PON_HLOS_REG_SUBTYPE] = ANNIBALE_PON_HLOS_EXPECTED_SUBTYPE;
	p->regs[ANNIBALE_PON_HLOS_REG_PS_HOLD_CTL] = 0xa7u;  /* upper nibble 0xa0 + HARD_RESET */
	p->regs[ANNIBALE_PON_HLOS_REG_PS_HOLD_CTL2] = 0x85u; /* enabled + lower bits 0x05 */
}

static bool fake_pon_read(void *ctx, uint16_t ppid, uint8_t reg, uint8_t *buf, uint8_t len)
{
	struct fake_pon *p = (struct fake_pon *)ctx;
	if (ppid != ANNIBALE_PON_HLOS_PPID || (uint32_t)reg + (uint32_t)len > 256u) {
		return false;
	}
	memcpy(buf, &p->regs[reg], len);
	if (reg == ANNIBALE_PON_HLOS_REG_PS_HOLD_CTL && len == 1u && p->corrupt_ctl_rb && p->write_count >= 3) {
		buf[0] ^= 0x01u;
	}
	if (reg == ANNIBALE_PON_HLOS_REG_PS_HOLD_CTL2 && len == 1u && p->corrupt_ctl2_rb && p->write_count >= 3) {
		buf[0] &= (uint8_t)(~ANNIBALE_PON_HLOS_ENABLE_BIT);
	}
	return true;
}

static bool fake_pon_write(void *ctx, uint16_t ppid, uint8_t reg, const uint8_t *buf, uint8_t len)
{
	struct fake_pon *p = (struct fake_pon *)ctx;
	if (ppid != ANNIBALE_PON_HLOS_PPID || len != 1u) {
		return false;
	}
	p->regs[reg] = buf[0];
	p->write_count++;
	if (p->ev_count < 16) {
		p->evs[p->ev_count].kind = EV_WRITE;
		p->evs[p->ev_count].reg = reg;
		p->evs[p->ev_count].val = buf[0];
		p->evs[p->ev_count].us = 0u;
		p->ev_count++;
	}
	return true;
}

static void fake_pon_delay(void *ctx, uint32_t us)
{
	struct fake_pon *p = (struct fake_pon *)ctx;
	if (p->ev_count < 16) {
		p->evs[p->ev_count].kind = EV_DELAY;
		p->evs[p->ev_count].reg = 0u;
		p->evs[p->ev_count].val = 0u;
		p->evs[p->ev_count].us = us;
		p->ev_count++;
	}
}

static int test_pon_ps_hold_sequence(void)
{
	struct fake_pon p;
	struct annibale_pon_ops ops;
	ops.ctx = &p;
	ops.spmi_read = fake_pon_read;
	ops.spmi_write = fake_pon_write;
	ops.delay_us = fake_pon_delay;

	struct annibale_pon_ps_hold_result res;
	memset(&res, 0, sizeof(res));

	/* Zero-write gates: bad reset type, non-EE0 owner, wrong subtype (PON_PBS 0x08). */
	pon_init(&p);
	CHECK(annibale_pon_configure_ps_hold(&ops, 0u, 0u, &res) == ANNIBALE_PON_ERR_RESET_TYPE);
	CHECK(annibale_pon_configure_ps_hold(&ops, 0u, 3u, &res) == ANNIBALE_PON_ERR_RESET_TYPE);
	CHECK(annibale_pon_configure_ps_hold(&ops, 0u, 8u, &res) == ANNIBALE_PON_ERR_RESET_TYPE);
	CHECK(annibale_pon_configure_ps_hold(&ops, 2u, ANNIBALE_PON_RST_SHUTDOWN, &res) == ANNIBALE_PON_ERR_OWNER);
	p.regs[ANNIBALE_PON_HLOS_REG_SUBTYPE] = 0x08u;
	CHECK(annibale_pon_configure_ps_hold(&ops, 0u, ANNIBALE_PON_RST_SHUTDOWN, &res) == ANNIBALE_PON_ERR_IDENTITY);
	CHECK(p.write_count == 0 && p.ev_count == 0);

	/* Valid Gen3 SHUTDOWN sequence: CTL2=disable -> 100us -> CTL RMW -> CTL2=enable -> readback. */
	pon_init(&p);
	CHECK(annibale_pon_configure_ps_hold(&ops, 0u, ANNIBALE_PON_RST_SHUTDOWN, &res) == ANNIBALE_PON_OK);
	CHECK(p.write_count == 3 && p.ev_count == 4);
	CHECK(p.evs[0].kind == EV_WRITE && p.evs[0].reg == 0x53u && p.evs[0].val == 0x05u);
	CHECK(p.evs[1].kind == EV_DELAY && p.evs[1].us == 100u);
	CHECK(p.evs[2].kind == EV_WRITE && p.evs[2].reg == 0x52u && p.evs[2].val == 0xa4u);
	CHECK(p.evs[3].kind == EV_WRITE && p.evs[3].reg == 0x53u && p.evs[3].val == 0x85u);
	CHECK(res.type == 0x01u && res.subtype == 0x09u);
	CHECK(res.orig_ctl == 0xa7u && res.orig_ctl2 == 0x85u);
	CHECK(res.final_ctl == 0xa4u && res.final_ctl2 == 0x85u);

	/* Readback mismatch detection on CTL and CTL2. */
	pon_init(&p);
	p.corrupt_ctl_rb = true;
	CHECK(annibale_pon_configure_ps_hold(&ops, 0u, ANNIBALE_PON_RST_WARM, &res) == ANNIBALE_PON_ERR_READBACK);
	pon_init(&p);
	p.corrupt_ctl2_rb = true;
	CHECK(annibale_pon_configure_ps_hold(&ops, 0u, ANNIBALE_PON_RST_HARD, &res) == ANNIBALE_PON_ERR_READBACK);
	return 0;
}

static int test_poweroff_policy_truth_table(void)
{
	/* Verify Qualcomm SMCCC Fast+SMC64 ID & param_id from scm_sip_interface.h:2079-2093. */
	CHECK(ANNIBALE_TZ_POWER_SPMI_DISABLE_BUS == 0x02000902u);
	CHECK(ANNIBALE_TZ_POWER_SPMI_DISABLE_BUS_SMC64 == 0xC2000902u);
	CHECK(ANNIBALE_TZ_POWER_SPMI_DISABLE_BUS_PARAM_ID == 0x00000001u);

	/* USB connected ALWAYS stays in Fastboot regardless of PSCI / PON capabilities. */
	CHECK(annibale_poweroff_plan(true, true, true) == ANNIBALE_POWEROFF_STAY_FASTBOOT);
	CHECK(annibale_poweroff_plan(true, true, false) == ANNIBALE_POWEROFF_STAY_FASTBOOT);
	CHECK(annibale_poweroff_plan(true, false, true) == ANNIBALE_POWEROFF_STAY_FASTBOOT);
	CHECK(annibale_poweroff_plan(true, false, false) == ANNIBALE_POWEROFF_STAY_FASTBOOT);

	/* Unplugged: PSCI_SYSTEM_OFF preferred, then verified PON + TZ SPMI, else HALT_NO_REBOOT. */
	CHECK(annibale_poweroff_plan(false, true, true) == ANNIBALE_POWEROFF_PSCI_SYSTEM_OFF);
	CHECK(annibale_poweroff_plan(false, true, false) == ANNIBALE_POWEROFF_PSCI_SYSTEM_OFF);
	CHECK(annibale_poweroff_plan(false, false, true) == ANNIBALE_POWEROFF_TZ_SPMI_PS_HOLD);
	CHECK(annibale_poweroff_plan(false, false, false) == ANNIBALE_POWEROFF_HALT_NO_REBOOT);
	return 0;
}

static int test_boot_next_nvram_codec(void)
{
	CHECK(ANNIBALE_BOOT_NEXT_AT == 0x5000u);
	CHECK(sizeof(struct annibale_boot_next_record) == 64u);

	/* Verify IEEE 802.3 CRC32 against standard check value ("123456789" -> 0xcbf43926). */
	const uint8_t check_vec[9] = { '1', '2', '3', '4', '5', '6', '7', '8', '9' };
	CHECK(annibale_boot_next_crc32(check_vec, sizeof(check_vec)) == 0xcbf43926u);

	uint8_t blk[4096];
	memset(blk, 0xcc, sizeof(blk));
	struct annibale_boot_next_record rec;
	memset(&rec, 0, sizeof(rec));

	/* Invalid encode arguments rejected. */
	CHECK(!annibale_boot_next_encode(NULL, sizeof(blk), ANNIBALE_BOOT_NEXT_ANDROID, 1u));
	CHECK(!annibale_boot_next_encode(blk, 512u, ANNIBALE_BOOT_NEXT_ANDROID, 1u));
	CHECK(!annibale_boot_next_encode(blk, sizeof(blk), ANNIBALE_BOOT_NEXT_NONE, 1u));
	CHECK(!annibale_boot_next_encode(blk, sizeof(blk), 99u, 1u));

	/* Round-trip ANDROID, FASTBOOT, IOS and confirm tail bytes are zeroed. */
	uint32_t targets[3] = {
		ANNIBALE_BOOT_NEXT_ANDROID,
		ANNIBALE_BOOT_NEXT_FASTBOOT,
		ANNIBALE_BOOT_NEXT_IOS
	};
	for (unsigned i = 0u; i < 3u; i++) {
		memset(blk, 0xaa, sizeof(blk));
		CHECK(annibale_boot_next_encode(blk, sizeof(blk), targets[i], 100u + i));
		for (size_t off = 64u; off < sizeof(blk); off++) {
			CHECK(blk[off] == 0u);
		}
		CHECK(annibale_boot_next_decode(blk, sizeof(blk), &rec));
		CHECK(rec.magic == ANNIBALE_BOOT_NEXT_MAGIC);
		CHECK(rec.version == ANNIBALE_BOOT_NEXT_VERSION);
		CHECK(rec.target == targets[i]);
		CHECK(rec.flags == ANNIBALE_BOOT_NEXT_FLAG_ONE_SHOT);
		CHECK(rec.seq == 100u + i);
	}

	/* Single-bit corruption anywhere in header [0..63] is rejected. */
	CHECK(annibale_boot_next_encode(blk, sizeof(blk), ANNIBALE_BOOT_NEXT_ANDROID, 7u));
	for (size_t pos = 0u; pos < 64u; pos++) {
		blk[pos] ^= 0x01u;
		CHECK(!annibale_boot_next_decode(blk, sizeof(blk), &rec));
		blk[pos] ^= 0x01u;
	}
	CHECK(annibale_boot_next_decode(blk, sizeof(blk), &rec));

	/* Non-zero reserved byte rejected even with recomputed CRC. */
	blk[30] = 0x42u;
	annibale_bnxt_put_le32(blk + 60u, annibale_boot_next_crc32(blk, 60u));
	CHECK(!annibale_boot_next_decode(blk, sizeof(blk), &rec));

	/* Unknown flag bit rejected even with recomputed CRC. */
	CHECK(annibale_boot_next_encode(blk, sizeof(blk), ANNIBALE_BOOT_NEXT_ANDROID, 7u));
	annibale_bnxt_put_le32(blk + 16u, ANNIBALE_BOOT_NEXT_FLAG_ONE_SHOT | (1u << 1));
	annibale_bnxt_put_le32(blk + 60u, annibale_boot_next_crc32(blk, 60u));
	CHECK(!annibale_boot_next_decode(blk, sizeof(blk), &rec));

	/* Clear invalidates record cleanly. */
	CHECK(annibale_boot_next_encode(blk, sizeof(blk), ANNIBALE_BOOT_NEXT_ANDROID, 8u));
	annibale_boot_next_clear(blk, sizeof(blk));
	CHECK(!annibale_boot_next_decode(blk, sizeof(blk), &rec));
	CHECK(!annibale_boot_next_decode(blk, 32u, &rec));
	return 0;
}

int main(void)
{
	if (test_pon_ps_hold_sequence() != 0) return 1;
	if (test_poweroff_policy_truth_table() != 0) return 1;
	if (test_boot_next_nvram_codec() != 0) return 1;
	printf("test-annibale-pon-poweroff: PASS\n");
	return 0;
}
"""


def run_variant(tmp: Path, compiler: str, std_flag: str, suffix: str) -> None:
    src = tmp / f"test_pon_poweroff{suffix}"
    exe = tmp / f"test_pon_poweroff_{std_flag.replace('=', '_')}"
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
    with tempfile.TemporaryDirectory(prefix="pon-poweroff-") as d:
        tmp = Path(d)
        run_variant(tmp, "cc", "-std=c11", ".c")
        run_variant(tmp, "c++", "-std=c++17", ".cpp")


if __name__ == "__main__":
    main()
