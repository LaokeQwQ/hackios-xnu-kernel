#!/usr/bin/env python3
"""Host ASan+UBSan tests for GH #31 read-only Type-C switch probe (annibale_usbc_switch.h)."""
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
#include "annibale_usbc_switch.h"

#define CHECK(expr) do { \
	if (!(expr)) { \
		fprintf(stderr, "FAIL %s:%d: %s\n", __func__, __LINE__, #expr); \
		return 1; \
	} \
} while (0)

struct fake_bus {
	uint32_t tlmm_cfg[220];
	uint8_t  regs[256];
	int      nack_at_read;  /* 1-based read index to fail, 0=never */
	int      reads;
	int      writes_forbidden;
	int      tlmm_writes;
};

static uint32_t fake_tlmm_rd(void *ctx, uint32_t gpio)
{
	struct fake_bus *b = (struct fake_bus *)ctx;
	assert(gpio == ANNIBALE_USBC_SW_SDA_GPIO || gpio == ANNIBALE_USBC_SW_SCL_GPIO);
	return b->tlmm_cfg[gpio];
}

static void fake_tlmm_wr(void *ctx, uint32_t gpio, uint32_t val)
{
	struct fake_bus *b = (struct fake_bus *)ctx;
	assert(gpio == ANNIBALE_USBC_SW_SDA_GPIO || gpio == ANNIBALE_USBC_SW_SCL_GPIO);
	b->tlmm_cfg[gpio] = val;
	b->tlmm_writes++;
}

static bool fake_i2c_rd(void *ctx, uint32_t sda, uint32_t scl, uint8_t addr7, uint8_t reg, uint8_t *out)
{
	struct fake_bus *b = (struct fake_bus *)ctx;
	assert(sda == 44U && scl == 45U && addr7 == 0x42U);
	/* Simulate open-drain bitbang temporarily changing GPIO44/45 CFG to func=0 */
	b->tlmm_cfg[sda] = 0x000000c3U;
	b->tlmm_cfg[scl] = 0x000000c3U;
	b->reads++;
	if (b->nack_at_read != 0 && b->reads == b->nack_at_read) {
		return false;
	}
	*out = b->regs[reg];
	return true;
}

static int test_readonly_probe_and_restore(void)
{
	struct fake_bus bus;
	memset(&bus, 0, sizeof(bus));
	/* Original SE3 qup1_se3_l0/l1 pinmux values */
	const uint32_t orig_sda = 0x00000047U;
	const uint32_t orig_scl = 0x00000047U;
	bus.tlmm_cfg[44] = orig_sda;
	bus.tlmm_cfg[45] = orig_scl;
	bus.regs[FSA4480_REG_DEVICE_ID] = FSA4480_ID_DIO4485;
	bus.regs[FSA4480_REG_SWITCH_ENABLE] = FSA4480_ENABLE_USB_DEFAULT;
	bus.regs[FSA4480_REG_SWITCH_SELECT] = FSA4480_SELECT_USB_DEFAULT;
	bus.regs[FSA4480_REG_SWITCH_STATUS0] = 0x05U; /* DN=01(USB), DP=01(USB) */
	bus.regs[FSA4480_REG_SWITCH_STATUS1] = 0x00U;

	struct annibale_usbc_probe_ops ops = {
		.ctx = &bus,
		.tlmm_read_cfg = fake_tlmm_rd,
		.tlmm_write_cfg = fake_tlmm_wr,
		.i2c_read_reg8 = fake_i2c_rd,
	};
	struct annibale_usbc_sw_snapshot snap;
	memset(&snap, 0, sizeof(snap));

	/* Busy gates block probe with zero bus touches */
	CHECK(annibale_usbc_sw_probe_readonly(&ops, true, false, &snap) == USBC_PROBE_ERR_SE3_BUSY);
	CHECK(bus.reads == 0 && bus.tlmm_writes == 0);
	CHECK(annibale_usbc_sw_probe_readonly(&ops, false, true, &snap) == USBC_PROBE_ERR_USB_BUSY);
	CHECK(bus.reads == 0 && bus.tlmm_writes == 0);

	/* Clean read-only probe identifies DIO4485 in USB mode and restores GPIO44/45 bit-for-bit */
	CHECK(annibale_usbc_sw_probe_readonly(&ops, false, false, &snap) == USBC_PROBE_OK);
	CHECK(snap.probed && bus.reads == 5 && bus.tlmm_writes == 2);
	CHECK(bus.tlmm_cfg[44] == orig_sda && bus.tlmm_cfg[45] == orig_scl);
	CHECK(snap.chip == USBC_SW_CHIP_DIO4485 && snap.mode == USBC_SW_MODE_USB && !snap.dp_aux_active);

	/* DP AUX status1 (0x1c / 0x23) does not misclassify USB2 mode as analog */
	bus.regs[FSA4480_REG_SWITCH_STATUS1] = FSA4480_STATUS1_DP_AUX_NORM;
	CHECK(annibale_usbc_sw_probe_readonly(&ops, false, false, &snap) == USBC_PROBE_OK);
	CHECK(snap.mode == USBC_SW_MODE_USB && snap.dp_aux_active);

	/* Analog audio routing status0 = 0x0a (DN=10, DP=10) + FSA4480 ID 0x09 */
	bus.regs[FSA4480_REG_DEVICE_ID] = FSA4480_ID_FSA4480;
	bus.regs[FSA4480_REG_SWITCH_STATUS0] = 0x0aU;
	bus.regs[FSA4480_REG_SWITCH_STATUS1] = 0x00U;
	CHECK(annibale_usbc_sw_probe_readonly(&ops, false, false, &snap) == USBC_PROBE_OK);
	CHECK(snap.chip == USBC_SW_CHIP_FSA4480 && snap.mode == USBC_SW_MODE_ANALOG);

	/* Unknown silicon ID stays USBC_SW_CHIP_UNKNOWN */
	bus.regs[FSA4480_REG_DEVICE_ID] = 0x77U;
	CHECK(annibale_usbc_sw_probe_readonly(&ops, false, false, &snap) == USBC_PROBE_OK);
	CHECK(snap.chip == USBC_SW_CHIP_UNKNOWN);

	/* NACK on read 3 still restores GPIO44/45 TLMM CFG and reports NACK */
	bus.reads = 0;
	bus.nack_at_read = 3;
	CHECK(annibale_usbc_sw_probe_readonly(&ops, false, false, &snap) == USBC_PROBE_ERR_I2C_NACK);
	CHECK(!snap.probed && bus.tlmm_cfg[44] == orig_sda && bus.tlmm_cfg[45] == orig_scl);
	return 0;
}

static int test_headset_classification(void)
{
	CHECK(annibale_usbc_classify_headset(false, 2U) == USBC_HEADSET_NONE);
	CHECK(annibale_usbc_classify_headset(true, 2U) == USBC_HEADSET_DIGITAL_UAC);
	CHECK(annibale_usbc_classify_headset(true, 4U) == USBC_HEADSET_DIGITAL_UAC);
	CHECK(annibale_usbc_classify_headset(true, 6U) == USBC_HEADSET_ANALOG_ACCESSORY);
	CHECK(annibale_usbc_classify_headset(true, 1U) == USBC_HEADSET_HOST_OR_CHARGER);
	CHECK(annibale_usbc_classify_headset(true, 5U) == USBC_HEADSET_HOST_OR_CHARGER);
	CHECK(annibale_usbc_classify_headset(true, 7U) == USBC_HEADSET_UNKNOWN);
	return 0;
}

int main(void)
{
	int rc = 0;
	rc |= test_readonly_probe_and_restore();
	rc |= test_headset_classification();
	if (rc == 0) {
		printf("test-annibale-usbc-switch: all checks passed\n");
	}
	return rc;
}
"""


def main():
    with tempfile.TemporaryDirectory(prefix="annibale-usbc-switch-") as td:
        c_file = Path(td) / "test.c"
        bin_file = Path(td) / "test"
        c_file.write_text(TEST_SRC)
        subprocess.run([
            "cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wshadow",
            "-fsanitize=address,undefined", "-I", str(HDR_DIR), str(c_file), "-o", str(bin_file),
        ], check=True)
        subprocess.run([str(bin_file)], check=True, timeout=10)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
