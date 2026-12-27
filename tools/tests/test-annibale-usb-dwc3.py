#!/usr/bin/env python3
"""Host C11/C++17 ASan+UBSan tests for S8 Stage D0/R0/R1 read-only DWC3, SMMU SID 0x40, and UCSI decoders."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
HDR_DIR = ROOT / "xnu/files/iokit/Kernel"
STOP_REPORT = ROOT / "tools/s8-usb-stop-report.py"

TEST_SRC = r"""
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "AnnibaleUsbDwc3Hw.h"

#define CHECK(expr) do { \
	if (!(expr)) { \
		fprintf(stderr, "FAIL %s:%d: %s\n", __func__, __LINE__, #expr); \
		return 1; \
	} \
} while (0)

static struct annibale_dwc3_raw make_dwc3_running(uint64_t tick)
{
	struct annibale_dwc3_raw r;
	memset(&r, 0, sizeof(r));
	r.tick = tick;
	r.tcsr_dyn = ANNIBALE_USB_TCSR_DYN_EXPECTED;
	r.qscratch_hsphy_ctrl = ANNIBALE_USB_UTMI_OTG_VBUS_VALID;
	r.eud_enable = 0U;
	r.eud_detect = 0U;
	r.gsnpsid = 0x5533330aU;
	r.gctl = (DWC3_GCTL_PRTCAP_DEVICE << DWC3_GCTL_PRTCAP_SHIFT) | (13U << DWC3_GCTL_PWRDNSCALE_SHIFT);
	/* width=128 bits (0x80), depth=1024 -> 16384 B -> (16384-40)/1024 = 15 NUMP */
	r.ghwparams[0] = (128U << 8);
	r.ghwparams[1] = (4U << 15);
	r.ghwparams[3] = (16U << 12);
	r.ghwparams[7] = (1024U << 16);
	r.gusb2phycfg0 = 0U;
	r.dcfg = DWC3_DCFG_SPEED_HS;
	r.dctl = DWC3_DCTL_RUN_STOP;
	r.devten = 0x17U;
	r.dsts = (0U << DWC3_DSTS_USBLNKST_SHIFT);
	r.dalepena = 0xfU;
	r.ring_count = 1U;
	r.rings[0].adr_lo = 0x90004000U;
	r.rings[0].adr_hi = 0x00000000U;
	r.rings[0].siz = 0x1000U;
	r.rings[0].count = 0U;
	return r;
}

static int test_dwc3_decode_and_stop_pair(const char *json_out_path)
{
	struct annibale_dwc3_raw base = make_dwc3_running(1000ULL);
	struct annibale_dwc3_decoded dec;
	CHECK(annibale_dwc3_decode_snapshot(&base, &dec, true) == DWC3_OK);
	CHECK(dec.ip_prefix == 0x5533U && dec.ip_rev == 0x330aU);
	CHECK(dec.prtcap == DWC3_GCTL_PRTCAP_DEVICE && dec.pwrdn_scale == 13U);
	CHECK(dec.num_intrs == 4U && dec.num_eps == 16U);
	CHECK(dec.ram_width_bits == 128U && dec.rxfifo_depth == 1024U);
	CHECK(dec.rxfifo_bytes == 16384ULL && dec.rx_nump == 15U);
	CHECK(dec.run_stop && !dec.devctrlhlt && dec.vbus_valid && !dec.eud_active);

	/* DWC32 merges GHWPARAMS6[9:8] into width and caps NUMP at 16 */
	struct annibale_dwc3_raw d32 = base;
	d32.gsnpsid = 0x3332200aU;
	d32.ghwparams[0] = (0U << 8);
	d32.ghwparams[6] = 0x100U; /* width=256 */
	d32.ghwparams[7] = (1024U << 16); /* 32768 B -> 31 -> capped to 16 */
	CHECK(annibale_dwc3_decode_snapshot(&d32, &dec, true) == DWC3_OK);
	CHECK(dec.ram_width_bits == 256U && dec.rxfifo_bytes == 32768ULL && dec.rx_nump == 16U);

	/* Reject TCSR disabled, bad GSNPSID, 0xffffffff MMIO, tiny RXFIFO (<40B and 0 NUMP) */
	struct annibale_dwc3_raw bad = base;
	bad.tcsr_dyn = 0U;
	CHECK(annibale_dwc3_decode_snapshot(&bad, &dec, true) == DWC3_ERR_TCSR_DISABLED);

	bad = base; bad.gsnpsid = 0xffffffffU;
	CHECK(annibale_dwc3_decode_snapshot(&bad, &dec, false) == DWC3_ERR_BAD_GSNPSID);
	bad.gsnpsid = 0x12345678U;
	CHECK(annibale_dwc3_decode_snapshot(&bad, &dec, false) == DWC3_ERR_BAD_GSNPSID);

	bad = base; bad.dctl = 0xffffffffU;
	CHECK(annibale_dwc3_decode_snapshot(&bad, &dec, false) == DWC3_ERR_UNREADABLE_REG);

	bad = base; bad.ghwparams[0] = (8U << 8); bad.ghwparams[7] = (16U << 16); /* 16 B < 40 */
	CHECK(annibale_dwc3_decode_snapshot(&bad, &dec, false) == DWC3_ERR_BAD_RXFIFO_CALC);

	bad = base; bad.ghwparams[0] = (64U << 8); bad.ghwparams[7] = (64U << 16); /* 512 B -> NUMP=0 */
	CHECK(annibale_dwc3_decode_snapshot(&bad, &dec, false) == DWC3_ERR_BAD_RXFIFO_CALC);

	/* Valid R1 stop-test pair */
	struct annibale_dwc3_raw a0 = make_dwc3_running(2000ULL);
	struct annibale_dwc3_raw a1 = make_dwc3_running(3000ULL);
	a0.dctl = 0U; a0.dsts = DWC3_DSTS_DEVCTRLHLT | (DWC3_DSTS_USBLNKST_RX_DET << DWC3_DSTS_USBLNKST_SHIFT);
	a0.rings[0].siz |= DWC3_GEVNTSIZ_INTMASK;
	a1 = a0; a1.tick = 3000ULL;
	CHECK(annibale_dwc3_validate_stop_pair(&base, &a0, &a1) == DWC3_OK);

	/* Emit JSON matching tools/s8-usb-stop-report.py for cross-validation */
	FILE *fp = fopen(json_out_path, "w");
	CHECK(fp != NULL);
	fprintf(fp,
	    "{\"board\":\"annibale\",\"stop_status\":0,"
	    "\"before\":{\"tick\":%llu,\"gsnpsid\":%u,\"dctl\":%u,\"dsts\":%u,"
	    "\"gevntadrlo0\":%u,\"gevntadrhi0\":%u,\"gevntsiz0\":%u,\"gevntcount0\":%u},"
	    "\"after\":["
	    "{\"tick\":%llu,\"gsnpsid\":%u,\"dctl\":%u,\"dsts\":%u,"
	    "\"gevntadrlo0\":%u,\"gevntadrhi0\":%u,\"gevntsiz0\":%u,\"gevntcount0\":%u},"
	    "{\"tick\":%llu,\"gsnpsid\":%u,\"dctl\":%u,\"dsts\":%u,"
	    "\"gevntadrlo0\":%u,\"gevntadrhi0\":%u,\"gevntsiz0\":%u,\"gevntcount0\":%u}]}\n",
	    (unsigned long long)base.tick, base.gsnpsid, base.dctl, base.dsts,
	    base.rings[0].adr_lo, base.rings[0].adr_hi, base.rings[0].siz, base.rings[0].count,
	    (unsigned long long)a0.tick, a0.gsnpsid, a0.dctl, a0.dsts,
	    a0.rings[0].adr_lo, a0.rings[0].adr_hi, a0.rings[0].siz, a0.rings[0].count,
	    (unsigned long long)a1.tick, a1.gsnpsid, a1.dctl, a1.dsts,
	    a1.rings[0].adr_lo, a1.rings[0].adr_hi, a1.rings[0].siz, a1.rings[0].count);
	fclose(fp);

	/* Negative stop-pair checks */
	struct annibale_dwc3_raw bad_a1 = a1;
	bad_a1.tick = a0.tick;
	CHECK(annibale_dwc3_validate_stop_pair(&base, &a0, &bad_a1) == DWC3_ERR_NON_MONOTONIC);

	bad_a1 = a1; bad_a1.gsnpsid = 0x5533330bU;
	CHECK(annibale_dwc3_validate_stop_pair(&base, &a0, &bad_a1) == DWC3_ERR_GSNPSID_CHANGED);

	bad_a1 = a1; bad_a1.rings[0].siz &= ~DWC3_GEVNTSIZ_INTMASK;
	CHECK(annibale_dwc3_validate_stop_pair(&base, &a0, &bad_a1) == DWC3_ERR_RING_UNMASKED);

	bad_a1 = a1; bad_a1.rings[0].count = 4U;
	CHECK(annibale_dwc3_validate_stop_pair(&base, &a0, &bad_a1) == DWC3_ERR_RING_UNSTABLE);

	bad_a1 = a1; bad_a1.dsts &= ~DWC3_DSTS_DEVCTRLHLT;
	CHECK(annibale_dwc3_validate_stop_pair(&base, &a0, &bad_a1) == DWC3_ERR_NOT_HALTED);

	/* Repeater device override table matches annibale.dts.gz:12492 */
	const struct annibale_usb_rptr_override *ov = NULL;
	CHECK(annibale_usb_rptr_device_overrides(&ov) == 12U && ov != NULL);
	CHECK(ov[0].reg == 0x50U && ov[0].val == 0x00U);
	CHECK(ov[1].reg == 0x51U && ov[1].val == 0x0bU);
	CHECK(ov[11].reg == 0x5bU && ov[11].val == 0x02U);
	return 0;
}

static int test_smmu_sid40_audit(void)
{
	struct annibale_smmu_snapshot snap;
	struct annibale_smmu_audit out;
	memset(&snap, 0, sizeof(snap));
	snap.idr0 = 8U;                 /* 8 SMR slots */
	snap.idr1 = 6U | (1U << 31);    /* 6 banks, 64K pages */
	/* Slot 0: invalid SMR, but S2CR TYPE_TRANS points to bank 0 -> bank 0 MUST be excluded */
	snap.smr[0] = 0U;
	snap.s2cr[0] = ANNIBALE_SMMU_S2CR_TYPE_TRANS | 0U;
	/* Slot 1: active non-USB stream on bank 1 */
	snap.smr[1] = ANNIBALE_SMMU_SMR_VALID | 0x1c00U;
	snap.s2cr[1] = ANNIBALE_SMMU_S2CR_TYPE_TRANS | 1U;
	/* Slots 2..7: unused fault S2CRs */
	for (uint32_t i = 2; i < 8; i++) {
		snap.s2cr[i] = (2U << 16);
	}
	/* Bank 2 reserved (camera), bank 3 non-zero CBAR, bank 5 auto-reserved (LPASS top bank) -> only bank 4 free */
	snap.bank_reserved[2] = true;
	snap.cbar[3] = 0x10000U;

	CHECK(annibale_dwc3_smmu_audit_sid40(&snap, ANNIBALE_USB_SMMU_SID, &out) == SMMU_AUDIT_OK);
	CHECK(!out.existing_route && out.first_free_slot == 0U && out.first_free_bank == 4U);
	CHECK(out.free_bank_count == 1U && out.page_size == 0x10000U);

	/* Existing exact SID 0x40 route */
	snap.smr[2] = ANNIBALE_SMMU_SMR_VALID | ANNIBALE_USB_SMMU_SID;
	snap.s2cr[2] = ANNIBALE_SMMU_S2CR_TYPE_TRANS | 3U;
	CHECK(annibale_dwc3_smmu_audit_sid40(&snap, ANNIBALE_USB_SMMU_SID, &out) == SMMU_AUDIT_OK);
	CHECK(out.existing_route && out.matched_slot == 2U && out.first_free_bank == 4U);

	/* Gunyah placeholder S2CR (TYPE_TRANS, cb=0x18 >= banks=6) on INVALID slot 5 MUST pass. */
	snap.smr[5] = 0U;
	snap.s2cr[5] = 0x03000018U;
	CHECK(annibale_dwc3_smmu_audit_sid40(&snap, ANNIBALE_USB_SMMU_SID, &out) == SMMU_AUDIT_OK);
	CHECK(out.existing_route && out.matched_slot == 2U && out.first_free_bank == 4U);

	/* Same out-of-range cb=0x18 on a VALID slot MUST still fail closed with BAD_GEOMETRY. */
	snap.smr[5] = ANNIBALE_SMMU_SMR_VALID | 0x1a00U;
	CHECK(annibale_dwc3_smmu_audit_sid40(&snap, ANNIBALE_USB_SMMU_SID, &out) == SMMU_AUDIT_ERR_BAD_GEOMETRY);
	snap.smr[5] = 0U;
	snap.s2cr[5] = (2U << 16);

	/* Stage-2-only banks (< first_s1 in IDR1[23:16]) MUST be excluded from free Stage-1 banks. */
	snap.idr1 = 6U | (5U << 16) | (1U << 31); /* banks=6, first_s1=5 (only bank 5 >= first_s1, reserved for LPASS) */
	CHECK(annibale_dwc3_smmu_audit_sid40(&snap, ANNIBALE_USB_SMMU_SID, &out) == SMMU_AUDIT_ERR_NO_FREE_BANK);
	snap.idr1 = 6U | (4U << 16) | (1U << 31); /* first_s1=4 -> bank 4 is valid Stage-1 */
	CHECK(annibale_dwc3_smmu_audit_sid40(&snap, ANNIBALE_USB_SMMU_SID, &out) == SMMU_AUDIT_OK);
	CHECK(out.first_free_bank == 4U && out.free_bank_count == 1U);
	snap.idr1 = 6U | (1U << 31);

	/* Multi-hit rejected */
	snap.smr[3] = ANNIBALE_SMMU_SMR_VALID | ANNIBALE_USB_SMMU_SID;
	CHECK(annibale_dwc3_smmu_audit_sid40(&snap, ANNIBALE_USB_SMMU_SID, &out) == SMMU_AUDIT_ERR_MULTI_HIT);
	snap.smr[3] = 0U;

	/* Wide mask covering SID 0x40 rejected */
	snap.smr[2] = ANNIBALE_SMMU_SMR_VALID | (0x00ffU << 16) | 0x0000U;
	CHECK(annibale_dwc3_smmu_audit_sid40(&snap, ANNIBALE_USB_SMMU_SID, &out) == SMMU_AUDIT_ERR_WIDE_MASK);

	/* Bus fault 0xffffffff rejected */
	snap.smr[2] = 0xffffffffU;
	CHECK(annibale_dwc3_smmu_audit_sid40(&snap, ANNIBALE_USB_SMMU_SID, &out) == SMMU_AUDIT_ERR_BUS_FAULT);
	return 0;
}

static void put_le32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)(v & 0xffU);
	p[1] = (uint8_t)((v >> 8) & 0xffU);
	p[2] = (uint8_t)((v >> 16) & 0xffU);
	p[3] = (uint8_t)((v >> 24) & 0xffU);
}

static int test_ucsi_glink_decode(void)
{
	uint8_t buf[64];
	struct annibale_ucsi_packet pkt;
	struct annibale_ucsi_conn_status cs;

	/* Wrong owner (BATTMGR 32778) rejected */
	memset(buf, 0, sizeof(buf));
	put_le32(buf + 0, PMIC_GLINK_OWNER_BATTMGR);
	put_le32(buf + 4, PMIC_GLINK_TYPE_REQ_RESP);
	put_le32(buf + 8, UCSI_GLINK_OP_READ);
	CHECK(annibale_ucsi_glink_decode(buf, 64U, &pkt) == UCSI_ERR_WRONG_OWNER);

	/* Valid UCSI READ response: DFP USB host attached -> allow_device_mode = true */
	memset(buf, 0, sizeof(buf));
	put_le32(buf + 0, PMIC_GLINK_OWNER_UCSI);
	put_le32(buf + 4, PMIC_GLINK_TYPE_REQ_RESP);
	put_le32(buf + 8, UCSI_GLINK_OP_READ);
	buf[12] = 0x20U; buf[13] = 0x01U; /* UCSI v1.20 */
	uint32_t cci = UCSI_CCI_CMD_COMPLETE | (9U << 8) | (1U << 1);
	put_le32(buf + 16, cci);
	uint16_t flags_dfp = UCSI_CONN_FLAGS_CONNECTED | UCSI_CONN_FLAGS_PARTNER_USB |
	    (UCSI_PARTNER_DFP << UCSI_CONN_PARTNER_TYPE_SHIFT);
	buf[28] = 0x00U; buf[29] = 0x40U; /* change bit 14 */
	buf[30] = (uint8_t)(flags_dfp & 0xffU);
	buf[31] = (uint8_t)(flags_dfp >> 8);
	CHECK(annibale_ucsi_glink_decode(buf, 64U, &pkt) == UCSI_OK);
	CHECK(pkt.ucsi_version == 0x0120U && UCSI_CCI_CONNECTOR(pkt.cci) == 1U);
	CHECK(annibale_ucsi_parse_connector_status(&pkt, &cs) == UCSI_OK);
	CHECK(cs.connected && cs.usb_partner && cs.partner_type == UCSI_PARTNER_DFP);
	CHECK(cs.allow_device_mode && !cs.is_digital_host_candidate && !cs.is_analog_audio_accessory);

	/* UFP (digital UAC dongle) -> Device strictly denied, host candidate true */
	uint16_t flags_ufp = UCSI_CONN_FLAGS_CONNECTED | UCSI_CONN_FLAGS_PWR_DIR_SRC |
	    UCSI_CONN_FLAGS_PARTNER_USB | (UCSI_PARTNER_UFP << UCSI_CONN_PARTNER_TYPE_SHIFT);
	buf[30] = (uint8_t)(flags_ufp & 0xffU);
	buf[31] = (uint8_t)(flags_ufp >> 8);
	CHECK(annibale_ucsi_glink_decode(buf, 64U, &pkt) == UCSI_OK);
	CHECK(annibale_ucsi_parse_connector_status(&pkt, &cs) == UCSI_OK);
	CHECK(!cs.allow_device_mode && cs.is_digital_host_candidate && !cs.is_analog_audio_accessory);

	/* AudioAccessory (passive analog Type-C headset) -> Device strictly denied, analog flag true */
	uint16_t flags_audio = UCSI_CONN_FLAGS_CONNECTED |
	    (UCSI_PARTNER_AUDIO_ACCESSORY << UCSI_CONN_PARTNER_TYPE_SHIFT);
	buf[30] = (uint8_t)(flags_audio & 0xffU);
	buf[31] = (uint8_t)(flags_audio >> 8);
	CHECK(annibale_ucsi_glink_decode(buf, 64U, &pkt) == UCSI_OK);
	CHECK(annibale_ucsi_parse_connector_status(&pkt, &cs) == UCSI_OK);
	CHECK(!cs.allow_device_mode && !cs.is_digital_host_candidate && cs.is_analog_audio_accessory);

	/* Non-zero remote ret_code rejected */
	put_le32(buf + 60, 1U);
	CHECK(annibale_ucsi_glink_decode(buf, 64U, &pkt) == UCSI_ERR_REMOTE_STATUS);

	/* UCSI NOTIFY 24B */
	memset(buf, 0, sizeof(buf));
	put_le32(buf + 0, PMIC_GLINK_OWNER_UCSI);
	put_le32(buf + 4, PMIC_GLINK_TYPE_NOTIFY);
	put_le32(buf + 8, UCSI_GLINK_OP_NOTIFY);
	put_le32(buf + 12, UCSI_CCI_CMD_COMPLETE);
	put_le32(buf + 16, 1U);
	CHECK(annibale_ucsi_glink_decode(buf, 24U, &pkt) == UCSI_OK);
	CHECK(pkt.notification == UCSI_CCI_CMD_COMPLETE && pkt.receiver == 1U);
	CHECK(annibale_ucsi_glink_decode(buf, 20U, &pkt) == UCSI_ERR_BAD_LENGTH);
	return 0;
}

int main(int argc, char **argv)
{
	assert(argc == 2);
	int rc = 0;
	rc |= test_dwc3_decode_and_stop_pair(argv[1]);
	rc |= test_smmu_sid40_audit();
	rc |= test_ucsi_glink_decode();
	if (rc == 0) {
		printf("test-annibale-usb-dwc3: all checks passed\n");
	}
	return rc;
}
"""


def main():
    with tempfile.TemporaryDirectory(prefix="annibale-usb-dwc3-") as td:
        c_file = Path(td) / "test.c"
        cpp_file = Path(td) / "test.cpp"
        bin_c = Path(td) / "test_c"
        bin_cpp = Path(td) / "test_cpp"
        json_file = Path(td) / "stop_capture.json"
        c_file.write_text(TEST_SRC)
        cpp_file.write_text(TEST_SRC)

        subprocess.run([
            "cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wshadow",
            "-fsanitize=address,undefined", "-I", str(HDR_DIR), str(c_file), "-o", str(bin_c),
        ], check=True)
        subprocess.run([
            "c++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-Wshadow",
            "-fsanitize=address,undefined", "-I", str(HDR_DIR), str(cpp_file), "-o", str(bin_cpp),
        ], check=True)

        subprocess.run([str(bin_c), str(json_file)], check=True, timeout=10)
        subprocess.run([str(bin_cpp), str(json_file)], check=True, timeout=10)

        # Cross-validate emitted stop capture with real tools/s8-usb-stop-report.py
        rep_out = subprocess.check_output([sys.executable, str(STOP_REPORT), str(json_file)], text=True)
        rep = json.loads(rep_out)
        assert "halted-observed" in rep["observations"], rep
        assert "event-ring0-interrupt-not-masked" not in rep["observations"], rep
        assert "event-ring0-changed-between-samples" not in rep["observations"], rep
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
