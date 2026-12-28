#!/usr/bin/env python3
"""Comprehensive C11/C++17 ASan+UBSan simulation tests for AnnibaleUsbDwc3Core.h and AnnibaleUsbDwc3Platform.h."""
import json
from pathlib import Path
import struct
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
HDR_DIR = ROOT / "xnu/files/iokit/Kernel"
BIND_PATH = ROOT / "tools/usb-bind-23G90.json"
KC_MACHO = ROOT / "out/ipsw/v57/26/kernelcache.release.v57.macho"


def load_280_slots():
    pure_va = 0xfffffe000aeede48
    if KC_MACHO.is_file() and BIND_PATH.is_file():
        bind = json.loads(BIND_PATH.read_text())
        data = KC_MACHO.read_bytes()
        xdci_vt_va = int(bind["abi"]["xdci_vtable_va"], 16)
        kc_base = 0xfffffe0007004000
        ncmds = struct.unpack_from("<I", data, 16)[0]
        off = 32
        segs = []
        for _ in range(ncmds):
            cmd, cmdsize = struct.unpack_from("<II", data, off)
            if cmd == 0x19:
                vmaddr, _, fileoff, filesize = struct.unpack_from("<QQQQ", data, off + 24)
                segs.append((vmaddr, fileoff, filesize))
            off += cmdsize
        vt_off = next(fo + (xdci_vt_va - vma) for vma, fo, fs in segs if vma <= xdci_vt_va < vma + fs)
        slots = [kc_base + (struct.unpack_from("<Q", data, vt_off + i * 8)[0] & 0x3fffffff) for i in range(280)]
        return True, pure_va, slots
    pure_set = {179, 267, 268, 269, 270, 277, 278}
    slots = [pure_va if i in pure_set else (0xfffffe000a100000 + i * 0x10) for i in range(280)]
    return False, pure_va, slots


TEST_TEMPLATE = r"""
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "AnnibaleUsbDwc3Core.h"
#include "AnnibaleUsbDwc3Platform.h"

#define CHECK(expr) do { \
	if (!(expr)) { \
		fprintf(stderr, "FAIL %s:%d: %s\n", __func__, __LINE__, #expr); \
		return 1; \
	} \
} while (0)

/* ------------------------------------------------------------------------ */
/* Part 1: Hardware Simulator for DWC3 Core (TRB ring, GEVNT*, DEPCMD, EP0) */
/* ------------------------------------------------------------------------ */

struct sim_dwc3 {
	uint32_t gctl;
	uint32_t gsnpsid;
	uint32_t ghwparams[9];
	uint32_t gusb2phycfg0;
	uint32_t gusb3pipectl0;
	uint32_t dcfg;
	uint32_t dctl;
	uint32_t devten;
	uint32_t dsts;
	uint32_t dalepena;
	uint32_t qscratch_hsphy;
	uint32_t tcsr_dyn;
	uint32_t gevnt_lo;
	uint32_t gevnt_hi;
	uint32_t gevnt_siz;
	uint32_t gevnt_count;
	uint32_t depcmd_par[4][3];
	uint32_t depcmd_last[4];
	uint32_t depcmd_count;
	uint32_t start_xfer_ep[32];
	uint32_t start_xfer_trbctl[32];
	uint32_t start_xfer_len[32];
	uint32_t start_xfer_n;
	bool     ep_active[4];
	uint32_t double_start_errors;
	uint32_t end_xfer_calls;
	bool     force_cmd_timeout;
	bool     force_cmd_status_err;
	bool     force_halt_fail;
	bool     force_csftrst_fail;
	bool     force_mmio_ff;
	bool     smmu_ok;
	bool     smmu_active;
	bool     smmu_blocked;
	bool     irq_enabled;
	bool     bus_on;
	uint32_t bus_gen;
	uint32_t pm_notify_calls;
	bool     pm_last_allow;
	uint32_t pm_last_gen;
	uint64_t tick;

	uint32_t *evt_buf;
	uint32_t  evt_size;
	uint32_t  evt_wpos;
	struct dwc3_trb *ep0_trb;

	/* EP0 test callbacks */
	uint32_t out_data_calls;
	uint8_t  out_data_copy[64];
	uint32_t out_data_len;
	bool     reject_out_data;
	uint32_t bulk_ep_events;
	uint32_t last_bulk_ep;
	uint32_t last_bulk_ev_type;
};

static void sim_push_evt(struct sim_dwc3 *s, uint32_t ev)
{
	assert(s->gevnt_count + 4U <= s->evt_size);
	if (!DWC3_EVT_IS_DEVSPEC(ev) && DWC3_EVT_EP_TYPE(ev) == DWC3_DEPEVT_XFERCOMPLETE) {
		uint32_t ep = DWC3_EVT_EP_NUM(ev);
		if (ep < 4U) {
			s->ep_active[ep] = false;
		}
	}
	s->evt_buf[s->evt_wpos / 4U] = ev;
	s->evt_wpos = (s->evt_wpos + 4U) & (s->evt_size - 1U);
	s->gevnt_count += 4U;
}

static uint32_t make_dev_evt(uint32_t type)
{
	return 1U | ((type & 0xfU) << 8);
}

static uint32_t make_ep_evt(uint32_t ep, uint32_t type, uint32_t status, uint32_t param)
{
	return ((ep & 0x1fU) << 1) | ((type & 0xfU) << 6) | ((status & 0xfU) << 12) | ((param & 0xffffU) << 16);
}

static uint32_t sim_rd(void *ctx, uint32_t off)
{
	struct sim_dwc3 *s = (struct sim_dwc3 *)ctx;
	if (s->force_mmio_ff) return 0xffffffffU;
	if (off == DWC3_REG_GCTL) return s->gctl;
	if (off == DWC3_REG_GSNPSID) return s->gsnpsid;
	if (off >= DWC3_REG_GHWPARAMS0 && off <= DWC3_REG_GHWPARAMS7) return s->ghwparams[(off - DWC3_REG_GHWPARAMS0) / 4U];
	if (off == DWC3_REG_GHWPARAMS8) return s->ghwparams[8];
	if (off == DWC3_REG_GUSB2PHYCFG0) return s->gusb2phycfg0;
	if (off == DWC3_REG_GUSB3PIPECTL0) return s->gusb3pipectl0;
	if (off == DWC3_REG_GEVNTADRLO(0U)) return s->gevnt_lo;
	if (off == DWC3_REG_GEVNTADRHI(0U)) return s->gevnt_hi;
	if (off == DWC3_REG_GEVNTSIZ(0U)) return s->gevnt_siz;
	if (off == DWC3_REG_GEVNTCOUNT(0U)) return s->gevnt_count;
	if (off == DWC3_REG_DCFG) return s->dcfg;
	if (off == DWC3_REG_DCTL) return s->dctl;
	if (off == DWC3_REG_DEVTEN) return s->devten;
	if (off == DWC3_REG_DSTS) return s->dsts;
	if (off == DWC3_REG_DALEPENA) return s->dalepena;
	if (off >= 0xc800U && off < 0xc840U) {
		uint32_t ep = (off - 0xc800U) / 0x10U;
		uint32_t sub = (off - 0xc800U) % 0x10U;
		if (sub == 0x0cU) return s->depcmd_last[ep];
	}
	return 0U;
}

static void sim_wr(void *ctx, uint32_t off, uint32_t val)
{
	struct sim_dwc3 *s = (struct sim_dwc3 *)ctx;
	if (off == DWC3_REG_GCTL) { s->gctl = val; return; }
	if (off == DWC3_REG_GUSB2PHYCFG0) { s->gusb2phycfg0 = val; return; }
	if (off == DWC3_REG_GUSB3PIPECTL0) { s->gusb3pipectl0 = val; return; }
	if (off == DWC3_REG_GEVNTADRLO(0U)) { s->gevnt_lo = val; return; }
	if (off == DWC3_REG_GEVNTADRHI(0U)) { s->gevnt_hi = val; return; }
	if (off == DWC3_REG_GEVNTSIZ(0U)) { s->gevnt_siz = val; return; }
	if (off == DWC3_REG_GEVNTCOUNT(0U)) {
		uint32_t ack = val & DWC3_GEVNTCOUNT_MASK;
		assert(ack <= s->gevnt_count);
		s->gevnt_count -= ack;
		return;
	}
	if (off == DWC3_REG_DCFG) { s->dcfg = val; return; }
	if (off == DWC3_REG_DCTL) {
		s->dctl = val;
		if ((val & DWC3_DCTL_RUN_STOP) == 0U && !s->force_halt_fail) {
			s->dsts |= DWC3_DSTS_DEVCTRLHLT;
		}
		if ((val & DWC3_DCTL_CSFTRST) != 0U && !s->force_csftrst_fail) {
			s->dctl &= ~DWC3_DCTL_CSFTRST;
		}
		return;
	}
	if (off == DWC3_REG_DEVTEN) { s->devten = val; return; }
	if (off == DWC3_REG_DALEPENA) { s->dalepena = val; return; }
	if (off >= 0xc800U && off < 0xc840U) {
		uint32_t ep = (off - 0xc800U) / 0x10U;
		uint32_t sub = (off - 0xc800U) % 0x10U;
		if (sub == 0x00U) { s->depcmd_par[ep][2] = val; return; }
		if (sub == 0x04U) { s->depcmd_par[ep][1] = val; return; }
		if (sub == 0x08U) { s->depcmd_par[ep][0] = val; return; }
		if (sub == 0x0cU) {
			s->depcmd_count++;
			uint32_t cmd = val & 0xffU;
			if (cmd == DWC3_DEPCMD_ENDTRANSFER && ep < 4U) {
				s->end_xfer_calls++;
				s->ep_active[ep] = false;
			}
			if (cmd == DWC3_DEPCMD_STARTTRANSFER && ep < 4U) {
				if (s->ep_active[ep]) {
					/* Real DWC3 returns CMDSTATUS=1 (No Resource) on double STARTTRANSFER. */
					s->double_start_errors++;
					s->depcmd_last[ep] = (val & ~DWC3_DEPCMD_CMDACT) | (1U << DWC3_DEPCMD_STATUS_SHIFT);
					return;
				}
				s->ep_active[ep] = true;
				if (s->start_xfer_n < 32U) {
					s->start_xfer_ep[s->start_xfer_n] = ep;
					s->start_xfer_trbctl[s->start_xfer_n] =
					    (s->ep0_trb->ctrl >> DWC3_TRB_CTRL_TRBCTL_SHIFT) & DWC3_TRB_CTRL_TRBCTL_MASK;
					s->start_xfer_len[s->start_xfer_n] = s->ep0_trb->size & DWC3_TRB_LEN_MASK;
					s->start_xfer_n++;
				}
			}
			if (s->force_cmd_timeout) {
				s->depcmd_last[ep] = val | DWC3_DEPCMD_CMDACT;
			} else if (s->force_cmd_status_err) {
				s->depcmd_last[ep] = (val & ~DWC3_DEPCMD_CMDACT) | (2U << DWC3_DEPCMD_STATUS_SHIFT);
			} else {
				uint32_t rsc = (cmd == DWC3_DEPCMD_STARTTRANSFER) ? ((ep + 1U) << DWC3_DEPCMD_PARAM_SHIFT) : 0U;
				s->depcmd_last[ep] = (val & ~DWC3_DEPCMD_CMDACT) | rsc;
			}
		}
	}
}

static void sim_delay(void *ctx, uint32_t us)
{
	struct sim_dwc3 *s = (struct sim_dwc3 *)ctx;
	s->tick += us;
}

static uint64_t sim_now_tick(void *ctx)
{
	struct sim_dwc3 *s = (struct sim_dwc3 *)ctx;
	s->tick += 10ULL;
	return s->tick;
}

static int sim_on_setup(void *ctx, const struct dwc3_usb_setup *setup,
    uint8_t *data_buf, uint32_t data_cap, uint32_t *data_len_out)
{
	(void)ctx;
	if ((setup->bmRequestType & USB_REQ_TYPE_MASK) == USB_REQ_TYPE_STANDARD &&
	    setup->bRequest == USB_REQ_GET_DESCRIPTOR) {
		uint8_t desc_type = (uint8_t)(setup->wValue >> 8);
		if (desc_type == 1U && data_cap >= 18U) { /* Device descriptor */
			memset(data_buf, 0, 18U);
			data_buf[0] = 18U; data_buf[1] = 1U; data_buf[7] = 64U;
			*data_len_out = 18U;
			return DWC3_EP0_ACT_OK;
		}
		if (desc_type == 2U && data_cap >= 32U) { /* Config descriptor */
			memset(data_buf, 0, 32U);
			data_buf[0] = 9U; data_buf[1] = 2U; data_buf[2] = 32U;
			*data_len_out = 32U;
			return DWC3_EP0_ACT_OK;
		}
	}
	/* Vendor 3-stage OUT request: bRequest = 0x55 */
	if (setup->bmRequestType == 0x40U && setup->bRequest == 0x55U && setup->wLength <= data_cap) {
		*data_len_out = setup->wLength;
		return DWC3_EP0_ACT_OK;
	}
	return DWC3_EP0_ACT_STALL;
}

static int sim_on_ep0_out_data(void *ctx, const struct dwc3_usb_setup *setup,
    const uint8_t *data_buf, uint32_t data_len)
{
	struct sim_dwc3 *s = (struct sim_dwc3 *)ctx;
	(void)setup;
	s->out_data_calls++;
	if (s->reject_out_data) {
		return DWC3_EP0_ACT_STALL;
	}
	s->out_data_len = data_len < sizeof(s->out_data_copy) ? data_len : (uint32_t)sizeof(s->out_data_copy);
	memcpy(s->out_data_copy, data_buf, s->out_data_len);
	return DWC3_EP0_ACT_OK;
}

static void sim_on_ep_event(void *ctx, uint32_t phy_ep, uint32_t ev_type,
    uint32_t ev_status, uint32_t ev_param)
{
	struct sim_dwc3 *s = (struct sim_dwc3 *)ctx;
	(void)ev_status; (void)ev_param;
	s->bulk_ep_events++;
	s->last_bulk_ep = phy_ep;
	s->last_bulk_ev_type = ev_type;
}

static int test_trb_ring_wrap_and_short_packet(void)
{
	struct dwc3_trb storage[4]; /* 3 usable + 1 trailing LINK_TRB */
	struct dwc3_trb_ring ring;
	CHECK(dwc3_trb_ring_init(&ring, storage, 0x90001000ULL, 4U) == DWC3_CORE_OK);
	CHECK(ring.usable == 3U && ring.in_flight == 0U);
	/* Verify trailing LINK_TRB wraps to dma_base with HWO */
	CHECK(storage[3].bpl == 0x90001000U && storage[3].bph == 0U);
	CHECK(((storage[3].ctrl >> DWC3_TRB_CTRL_TRBCTL_SHIFT) & 0x3fU) == DWC3_TRBCTL_LINK_TRB);
	CHECK((storage[3].ctrl & DWC3_TRB_CTRL_HWO) != 0U);

	/* Fill all 3 usable slots, 4th rejects RING_FULL */
	uint64_t dma0 = 0, dma1 = 0, dma2 = 0;
	CHECK(dwc3_trb_ring_enqueue(&ring, 0x90010000ULL, 512U, DWC3_TRBCTL_NORMAL, false, true, &dma0) == DWC3_CORE_OK);
	CHECK(dwc3_trb_ring_enqueue(&ring, 0x90011000ULL, 512U, DWC3_TRBCTL_NORMAL, false, true, &dma1) == DWC3_CORE_OK);
	CHECK(dwc3_trb_ring_enqueue(&ring, 0x90012000ULL, 256U, DWC3_TRBCTL_NORMAL, true, true, &dma2) == DWC3_CORE_OK);
	CHECK(dma0 == 0x90001000ULL && dma1 == 0x90001010ULL && dma2 == 0x90001020ULL);
	CHECK(dwc3_trb_ring_enqueue(&ring, 0x90013000ULL, 64U, DWC3_TRBCTL_NORMAL, true, true, NULL) == DWC3_CORE_ERR_RING_FULL);

	/* Reclaim fails while HWO still set */
	uint32_t got = 0, st = 0;
	CHECK(dwc3_trb_ring_reclaim(&ring, 512U, &got, &st) == DWC3_CORE_ERR_STILL_OWNED);

	/* Complete slot 0 (full 512B), slot 1 (short packet 100B, 412B remaining), slot 2 (256B) */
	storage[0].ctrl &= ~DWC3_TRB_CTRL_HWO; storage[0].size = 0U;
	CHECK(dwc3_trb_ring_reclaim(&ring, 512U, &got, &st) == DWC3_CORE_OK && got == 512U && st == 0U);

	storage[1].ctrl &= ~DWC3_TRB_CTRL_HWO; storage[1].size = 412U | (1U << DWC3_TRB_STATUS_SHIFT);
	CHECK(dwc3_trb_ring_reclaim(&ring, 512U, &got, &st) == DWC3_CORE_OK && got == 100U && st == 1U);

	/* Wrap-around enqueue uses slot 0 again while slot 2 still in flight */
	uint64_t dma3 = 0;
	CHECK(dwc3_trb_ring_enqueue(&ring, 0x90014000ULL, 128U, DWC3_TRBCTL_NORMAL, true, true, &dma3) == DWC3_CORE_OK);
	CHECK(dma3 == 0x90001000ULL && ring.in_flight == 2U);

	storage[2].ctrl &= ~DWC3_TRB_CTRL_HWO; storage[2].size = 0U;
	CHECK(dwc3_trb_ring_reclaim(&ring, 256U, &got, &st) == DWC3_CORE_OK && got == 256U);
	storage[0].ctrl &= ~DWC3_TRB_CTRL_HWO; storage[0].size = 0U;
	CHECK(dwc3_trb_ring_reclaim(&ring, 128U, &got, &st) == DWC3_CORE_OK && got == 128U);
	CHECK(ring.in_flight == 0U && dwc3_trb_ring_reclaim(&ring, 64U, &got, &st) == DWC3_CORE_ERR_RING_EMPTY);

	/* Reject unaligned dma_base / tiny capacity */
	CHECK(dwc3_trb_ring_init(&ring, storage, 0x90001004ULL, 4U) == DWC3_CORE_ERR_BAD_RING);
	CHECK(dwc3_trb_ring_init(&ring, storage, 0x90001000ULL, 1U) == DWC3_CORE_ERR_BAD_RING);
	return 0;
}

static int test_ep0_full_hs_enumeration_and_wrap(void)
{
	uint32_t evt_buf[16]; /* 64B event ring -> forces wrap-around! */
	struct dwc3_trb ep0_trb;
	struct dwc3_usb_setup setup_buf;
	uint8_t ctrl_buf[128];
	struct sim_dwc3 sim;
	memset(&sim, 0, sizeof(sim));
	sim.evt_buf = evt_buf;
	sim.evt_size = sizeof(evt_buf);
	sim.ep0_trb = &ep0_trb;
	sim.dsts = 0U; /* HS speed = 0 */

	struct dwc3_core_ops ops = {
		.ctx = &sim,
		.reg_rd = sim_rd,
		.reg_wr = sim_wr,
		.delay_us = sim_delay,
		.on_setup = sim_on_setup,
		.on_ep0_out_data = sim_on_ep0_out_data,
		.on_ep_event = sim_on_ep_event,
	};
	struct dwc3_core_dev dev;
	CHECK(dwc3_core_init(&dev, &ops, evt_buf, 0x90002000ULL, sizeof(evt_buf),
	    &ep0_trb, 0x90003000ULL, &setup_buf, 0x90003100ULL, ctrl_buf, 0x90003200ULL, sizeof(ctrl_buf)) == DWC3_CORE_OK);
	CHECK(dev.ep0_state == DWC3_EP0_SETUP_PHASE && dev.ep0_mps == 64U);
	CHECK(sim.dalepena == 0x3U && sim.devten == DWC3_DEVTEN_DEFAULT_MASK);

	/* 1. USBRST + CONNECTDONE (HS): SETUP already armed -> must NOT double-STARTTRANSFER! */
	uint32_t starts_before_rst = sim.start_xfer_n;
	sim_push_evt(&sim, make_dev_evt(DWC3_DEVT_USBRST));
	sim_push_evt(&sim, make_dev_evt(DWC3_DEVT_CONNECTDONE));
	CHECK(dwc3_core_process_events(&dev, 8U) == 2U);
	CHECK(dev.reset_count == 1U && dev.connect_count == 1U && dev.ep0_mps == 64U && sim.gevnt_count == 0U);
	CHECK(sim.double_start_errors == 0U && sim.start_xfer_n == starts_before_rst && dev.ep0_active[0]);

	/* 2. 3-stage IN: GET_DESCRIPTOR(Device, 18B) */
	setup_buf.bmRequestType = 0x80U; setup_buf.bRequest = USB_REQ_GET_DESCRIPTOR;
	setup_buf.wValue = 0x0100U; setup_buf.wIndex = 0U; setup_buf.wLength = 64U;
	sim.start_xfer_n = 0U;
	sim_push_evt(&sim, make_ep_evt(0U, DWC3_DEPEVT_XFERCOMPLETE, 0U, 0U));
	CHECK(dwc3_core_process_events(&dev, 4U) == 1U);
	CHECK(dev.ep0_state == DWC3_EP0_DATA_PHASE && dev.three_stage && dev.data_dir_in);
	CHECK(sim.start_xfer_n == 1U && sim.start_xfer_ep[0] == 1U &&
	      sim.start_xfer_trbctl[0] == DWC3_TRBCTL_CONTROL_DATA && sim.start_xfer_len[0] == 18U);
	CHECK(ctrl_buf[0] == 18U && ctrl_buf[1] == 1U);

	/* DATA IN complete -> XferNotReady(STATUS) on EP0 OUT -> STATUS3 submitted */
	sim_push_evt(&sim, make_ep_evt(1U, DWC3_DEPEVT_XFERCOMPLETE, 0U, 0U));
	sim_push_evt(&sim, make_ep_evt(0U, DWC3_DEPEVT_XFERNOTREADY, DWC3_DEPEVT_STATUS_CONTROL_STATUS, 0U));
	CHECK(dwc3_core_process_events(&dev, 8U) == 2U);
	CHECK(dev.ep0_state == DWC3_EP0_STATUS_RUN && dev.ep0_active[0] && sim.ep_active[0]);
	/* Hardware completes STATUS3 -> re-arms SETUP */
	sim_push_evt(&sim, make_ep_evt(0U, DWC3_DEPEVT_XFERCOMPLETE, 0U, 0U));
	CHECK(dwc3_core_process_events(&dev, 4U) == 1U);
	CHECK(dev.ep0_state == DWC3_EP0_SETUP_PHASE && dev.ep0_active[0] && sim.ep_active[0]);
	CHECK(sim.start_xfer_ep[1] == 0U && sim.start_xfer_trbctl[1] == DWC3_TRBCTL_CONTROL_STATUS3);
	CHECK(sim.start_xfer_ep[2] == 0U && sim.start_xfer_trbctl[2] == DWC3_TRBCTL_CONTROL_SETUP);

	/* 3. 2-stage: SET_ADDRESS(7) */
	setup_buf.bmRequestType = 0x00U; setup_buf.bRequest = USB_REQ_SET_ADDRESS;
	setup_buf.wValue = 7U; setup_buf.wIndex = 0U; setup_buf.wLength = 0U;
	sim.start_xfer_n = 0U;
	sim_push_evt(&sim, make_ep_evt(0U, DWC3_DEPEVT_XFERCOMPLETE, 0U, 0U));
	sim_push_evt(&sim, make_ep_evt(1U, DWC3_DEPEVT_XFERNOTREADY, DWC3_DEPEVT_STATUS_CONTROL_STATUS, 0U));
	CHECK(dwc3_core_process_events(&dev, 8U) == 2U);
	CHECK(dev.ep0_state == DWC3_EP0_STATUS_RUN && dev.ep0_active[1] && sim.ep_active[1]);
	sim_push_evt(&sim, make_ep_evt(1U, DWC3_DEPEVT_XFERCOMPLETE, 0U, 0U));
	CHECK(dwc3_core_process_events(&dev, 4U) == 1U);
	CHECK(dev.dev_addr == 7U && ((sim.dcfg & DWC3_DCFG_DEVADDR_MASK) >> DWC3_DCFG_DEVADDR_SHIFT) == 7U);
	CHECK(sim.start_xfer_ep[0] == 1U && sim.start_xfer_trbctl[0] == DWC3_TRBCTL_CONTROL_STATUS2);
	CHECK(dev.ep0_state == DWC3_EP0_SETUP_PHASE && dev.ep0_active[0] && !dev.ep0_active[1]);

	/* 4. 2-stage: SET_CONFIGURATION(1) */
	setup_buf.bmRequestType = 0x00U; setup_buf.bRequest = USB_REQ_SET_CONFIGURATION;
	setup_buf.wValue = 1U; setup_buf.wIndex = 0U; setup_buf.wLength = 0U;
	sim_push_evt(&sim, make_ep_evt(0U, DWC3_DEPEVT_XFERCOMPLETE, 0U, 0U));
	sim_push_evt(&sim, make_ep_evt(1U, DWC3_DEPEVT_XFERNOTREADY, DWC3_DEPEVT_STATUS_CONTROL_STATUS, 0U));
	CHECK(dwc3_core_process_events(&dev, 8U) == 2U);
	sim_push_evt(&sim, make_ep_evt(1U, DWC3_DEPEVT_XFERCOMPLETE, 0U, 0U));
	CHECK(dwc3_core_process_events(&dev, 4U) == 1U);
	CHECK(dev.config_val == 1U && dev.ep0_state == DWC3_EP0_SETUP_PHASE);

	/* 5. 3-stage OUT vendor request (4B payload) -> delivers data -> STATUS3 on EP1 IN */
	setup_buf.bmRequestType = 0x40U; setup_buf.bRequest = 0x55U;
	setup_buf.wValue = 0U; setup_buf.wIndex = 0U; setup_buf.wLength = 4U;
	ctrl_buf[0] = 0xdeU; ctrl_buf[1] = 0xadU; ctrl_buf[2] = 0xbeU; ctrl_buf[3] = 0xefU;
	sim.start_xfer_n = 0U;
	sim_push_evt(&sim, make_ep_evt(0U, DWC3_DEPEVT_XFERCOMPLETE, 0U, 0U));
	CHECK(dwc3_core_process_events(&dev, 4U) == 1U);
	CHECK(dev.ep0_state == DWC3_EP0_DATA_PHASE && !dev.data_dir_in);
	ep0_trb.size = 0U; /* all 4 bytes received */
	sim_push_evt(&sim, make_ep_evt(0U, DWC3_DEPEVT_XFERCOMPLETE, 0U, 0U));
	sim_push_evt(&sim, make_ep_evt(1U, DWC3_DEPEVT_XFERNOTREADY, DWC3_DEPEVT_STATUS_CONTROL_STATUS, 0U));
	CHECK(dwc3_core_process_events(&dev, 8U) == 2U);
	sim_push_evt(&sim, make_ep_evt(1U, DWC3_DEPEVT_XFERCOMPLETE, 0U, 0U));
	CHECK(dwc3_core_process_events(&dev, 4U) == 1U);
	CHECK(sim.out_data_calls == 1U && sim.out_data_len == 4U && sim.out_data_copy[0] == 0xdeU && sim.out_data_copy[3] == 0xefU);
	CHECK(sim.start_xfer_ep[1] == 1U && sim.start_xfer_trbctl[1] == DWC3_TRBCTL_CONTROL_STATUS3);
	CHECK(dev.ep0_state == DWC3_EP0_SETUP_PHASE);

	/* 6. Mid-DATA_PHASE USBRST recovery: must ENDTRANSFER EP1 IN then re-arm SETUP cleanly */
	setup_buf.bmRequestType = 0x80U; setup_buf.bRequest = USB_REQ_GET_DESCRIPTOR;
	setup_buf.wValue = 0x0100U; setup_buf.wIndex = 0U; setup_buf.wLength = 18U;
	sim.start_xfer_n = 0U;
	uint32_t end_before = sim.end_xfer_calls;
	sim_push_evt(&sim, make_ep_evt(0U, DWC3_DEPEVT_XFERCOMPLETE, 0U, 0U));
	CHECK(dwc3_core_process_events(&dev, 4U) == 1U);
	CHECK(dev.ep0_state == DWC3_EP0_DATA_PHASE && dev.ep0_active[1] && sim.ep_active[1]);
	sim_push_evt(&sim, make_dev_evt(DWC3_DEVT_USBRST));
	CHECK(dwc3_core_process_events(&dev, 4U) == 1U);
	CHECK(sim.end_xfer_calls == end_before + 1U && !dev.ep0_active[1] && !sim.ep_active[1]);
	CHECK(dev.ep0_state == DWC3_EP0_SETUP_PHASE && dev.ep0_active[0] && sim.ep_active[0]);
	CHECK(sim.double_start_errors == 0U);

	/* 7. Unsupported request -> STALL + re-arm SETUP; also bulk EP forward, DISCONN ENDTRANSFER, & post-DISCONN reconnect */
	setup_buf.bmRequestType = 0x80U; setup_buf.bRequest = 0xfeU;
	setup_buf.wValue = 0U; setup_buf.wIndex = 0U; setup_buf.wLength = 8U;
	end_before = sim.end_xfer_calls;
	sim_push_evt(&sim, make_ep_evt(0U, DWC3_DEPEVT_XFERCOMPLETE, 0U, 0U));
	sim_push_evt(&sim, make_ep_evt(2U, DWC3_DEPEVT_XFERCOMPLETE, 0U, 0x1234U));
	sim_push_evt(&sim, make_dev_evt(DWC3_DEVT_DISCONN));
	CHECK(dwc3_core_process_events(&dev, 8U) == 3U);
	CHECK(dev.stall_count == 1U && sim.bulk_ep_events == 1U && sim.last_bulk_ep == 2U);
	CHECK(dev.disconnect_count == 1U && dev.dev_addr == 0U && dev.config_val == 0U && dev.ep0_state == DWC3_EP0_UNCONNECTED);
	CHECK(!dev.ep0_active[0] && !sim.ep_active[0] && sim.end_xfer_calls == end_before + 1U);
	/* Re-attach USBRST after DISCONN cleanly re-arms SETUP */
	sim_push_evt(&sim, make_dev_evt(DWC3_DEVT_USBRST));
	CHECK(dwc3_core_process_events(&dev, 4U) == 1U);
	CHECK(dev.ep0_state == DWC3_EP0_SETUP_PHASE && dev.ep0_active[0] && sim.ep_active[0]);
	CHECK(sim.double_start_errors == 0U);
	/* Confirm > 16 total events consumed across the 64B (16-word) event ring wrap boundary! */
	CHECK(dev.evt.total_consumed >= 20U && sim.gevnt_count == 0U);
	CHECK((sim.gevnt_siz & DWC3_GEVNTSIZ_INTMASK) == 0U);

	/* 8. DEPCMD timeout & status error handling */
	sim.force_cmd_timeout = true;
	CHECK(dwc3_core_depcmd(&dev, 0U, DWC3_DEPCMD_GETEPSTATE, 0U, 0U, 0U, NULL) == DWC3_CORE_ERR_CMD_TIMEOUT);
	CHECK(dev.cmd_timeouts == 1U);
	sim.force_cmd_timeout = false;
	sim.force_cmd_status_err = true;
	CHECK(dwc3_core_depcmd(&dev, 0U, DWC3_DEPCMD_GETEPSTATE, 0U, 0U, 0U, NULL) == DWC3_CORE_ERR_CMD_STATUS);
	return 0;
}

/* ------------------------------------------------------------------------ */
/* Part 2: AppleUSBXDCI 15-Override Glue & Single-Owner State Machine Test  */
/* ------------------------------------------------------------------------ */

static const uintptr_t k_pure_va = __PURE_VA__ULL;
static uintptr_t k_src_slots[ANNIBALE_XDCI_VTABLE_SLOTS] = {
__SLOTS_INIT__
};

static int g_parent_free_calls;
static int g_parent_start_calls;
static int g_parent_stop_calls;
static int g_parent_def_pwr_calls;
static int g_parent_reset_calls;
static int g_dtor_seq[8];
static int g_dtor_seq_n;
static bool g_parent_start_ret = true;
static int g_parent_reset_ret = ANNIBALE_IORETURN_SUCCESS;
static uint32_t g_dummy_map_obj = 0x1234U;
static int g_reg_map_releases;

static void fake_parent_d2(void *self) {
	(void)self;
	assert(g_dtor_seq_n < 8);
	g_dtor_seq[g_dtor_seq_n++] = 2; /* D2 */
}
static void fake_delete_self(void *self) {
	(void)self;
	assert(g_dtor_seq_n < 8);
	g_dtor_seq[g_dtor_seq_n++] = 9; /* operator delete */
}

static void fake_parent_free(void *self) {
	g_parent_free_calls++;
	/* Real AppleUSBXDCI::free() releases & zeroes +0x430/+0x438. */
	uintptr_t zero = 0U;
	memcpy((uint8_t *)self + ANNIBALE_XDCI_OFF_REG_MAP, &zero, sizeof(zero));
	memcpy((uint8_t *)self + ANNIBALE_XDCI_OFF_REG_VA, &zero, sizeof(zero));
	g_reg_map_releases++;
}
static bool fake_parent_start(void *self, void *prov) {
	(void)prov;
	g_parent_start_calls++;
	/* Verify platform stored map & VA at +0x430/+0x438 BEFORE entering parent start! */
	uintptr_t m = 0U, va = 0U;
	memcpy(&m, (uint8_t *)self + ANNIBALE_XDCI_OFF_REG_MAP, sizeof(m));
	memcpy(&va, (uint8_t *)self + ANNIBALE_XDCI_OFF_REG_VA, sizeof(va));
	assert(m == (uintptr_t)&g_dummy_map_obj && va == 0xfffffff00a60c000ULL);
	return g_parent_start_ret;
}
static void fake_parent_stop(void *self, void *prov) { (void)self; (void)prov; g_parent_stop_calls++; }
static uint32_t fake_parent_def_pwr(void *self) { (void)self; g_parent_def_pwr_calls++; return 2U; }
static int fake_parent_reset(void *self) { (void)self; g_parent_reset_calls++; return g_parent_reset_ret; }

static uint32_t plat_qscratch_rd(void *ctx, uint32_t off) {
	struct sim_dwc3 *s = (struct sim_dwc3 *)ctx;
	assert(off == ANNIBALE_USB_QSCRATCH_HSPHY_CTRL);
	return s->force_mmio_ff ? 0xffffffffU : s->qscratch_hsphy;
}
static void plat_qscratch_wr(void *ctx, uint32_t off, uint32_t val) {
	struct sim_dwc3 *s = (struct sim_dwc3 *)ctx;
	assert(off == ANNIBALE_USB_QSCRATCH_HSPHY_CTRL);
	s->qscratch_hsphy = val;
}
static uint32_t plat_tcsr_rd(void *ctx) { return ((struct sim_dwc3 *)ctx)->tcsr_dyn; }
static void *plat_map_reg(void *ctx, uintptr_t *va_out) {
	(void)ctx;
	*va_out = 0xfffffff00a60c000ULL;
	return &g_dummy_map_obj;
}
static bool plat_smmu_activate(void *ctx) {
	struct sim_dwc3 *s = (struct sim_dwc3 *)ctx;
	if (!s->smmu_ok) return false;
	s->smmu_active = true;
	return true;
}
static void plat_smmu_block(void *ctx) { ((struct sim_dwc3 *)ctx)->smmu_blocked = true; }
static void plat_irq_en(void *ctx, bool en) { ((struct sim_dwc3 *)ctx)->irq_enabled = en; }
static void plat_note_bus(void *ctx, bool on, uint32_t gen) {
	struct sim_dwc3 *s = (struct sim_dwc3 *)ctx;
	s->bus_on = on;
	s->bus_gen = gen;
}
static void plat_notify_cable(void *ctx, bool allow, uint32_t gen) {
	struct sim_dwc3 *s = (struct sim_dwc3 *)ctx;
	s->pm_notify_calls++;
	s->pm_last_allow = allow;
	s->pm_last_gen = gen;
}

static int test_xdci_platform_15_overrides_and_halt(void)
{
	/* Prepare fake __DATA_CONST,__usb_const with real 23G90 280-slot vtable, replacing 5 parent
	 * chain targets with callable host mocks so we can dispatch THROUGH the built vtable! */
	uint8_t fake_const[0x6f0 + ANNIBALE_XDCI_VTABLE_SLOTS * sizeof(uintptr_t) + 64];
	memset(fake_const, 0, sizeof(fake_const));
	uintptr_t src_copy[ANNIBALE_XDCI_VTABLE_SLOTS];
	memcpy(src_copy, k_src_slots, sizeof(src_copy));
	src_copy[14] = (uintptr_t)fake_parent_free;
	src_copy[86] = (uintptr_t)fake_parent_start;
	src_copy[87] = (uintptr_t)fake_parent_stop;
	src_copy[ANNIBALE_XDCI_SLOT_DEF_POWER] = (uintptr_t)fake_parent_def_pwr;
	src_copy[ANNIBALE_XDCI_SLOT_CTRL_RESET] = (uintptr_t)fake_parent_reset;
	memcpy(fake_const + 0x6f0, src_copy, sizeof(src_copy));

	uintptr_t vt[ANNIBALE_XDCI_VTABLE_TOTAL_WORDS];
	struct annibale_xdci_overrides ov;
	annibale_xdci_fill_platform_overrides(&ov);

	/* Allocate full AnnibaleDwc3Xdci object: 0x2638 AppleUSBXDCI base + platform tail */
	uint8_t obj_mem[ANNIBALE_XDCI_INSTANCE_SIZE + sizeof(struct annibale_xdci_platform_state)];
	memset(obj_mem, 0, sizeof(obj_mem));
	struct annibale_xdci_platform_state *ps = annibale_xdci_plat_of(obj_mem);

	const uint32_t const_used = 0x6f0U + ANNIBALE_XDCI_VTABLE_SLOTS * (uint32_t)sizeof(uintptr_t);
	CHECK(annibale_xdci_build_vtable((uintptr_t)fake_const, const_used, 0x6f0U,
	    k_pure_va, &ov, vt, &ps->parents) == XDCI_VT_OK);

	/* Stamp vptr at obj_mem + 0 pointing to &vt[2] */
	uintptr_t vptr = (uintptr_t)&vt[ANNIBALE_XDCI_VTABLE_HDR_WORDS];
	memcpy(obj_mem, &vptr, sizeof(vptr));

	struct sim_dwc3 sim;
	memset(&sim, 0, sizeof(sim));
	sim.tcsr_dyn = ANNIBALE_USB_TCSR_DYN_EXPECTED;
	sim.gsnpsid = 0x5533330aU;
	sim.gctl = (DWC3_GCTL_PRTCAP_OTG << DWC3_GCTL_PRTCAP_SHIFT) | (13U << DWC3_GCTL_PWRDNSCALE_SHIFT);
	sim.ghwparams[0] = (128U << 8);
	sim.ghwparams[7] = (1024U << 16); /* 16384B -> rx_nump = 15 */
	sim.gusb2phycfg0 = DWC3_GUSB2PHYCFG_SUSPHY | DWC3_GUSB2PHYCFG_ENBLSLPM;
	sim.gusb3pipectl0 = DWC3_GUSB3PIPECTL_SUSPHY;
	sim.dcfg = 4U | DWC3_DCFG_LPMCAP; /* SS + LPMCAP before reset */
	sim.dctl = DWC3_DCTL_RUN_STOP;
	sim.devten = 0x17U;
	sim.dsts = 0U; /* running, not halted */
	sim.gevnt_lo = 0x90004000U;
	sim.gevnt_siz = 0x1000U;
	sim.smmu_ok = true;

	int dummy_meta = 0x42, dummy_prov = 0x99;
	ps->magic = ANNIBALE_XDCI_PLAT_MAGIC;
	ps->owner_state = USB_OWN_RELEASED;
	ps->ring_count = 1U;
	ps->meta_class = &dummy_meta;
	ps->ops.ctx = &sim;
	ps->ops.core_rd = sim_rd;
	ps->ops.core_wr = sim_wr;
	ps->ops.qscratch_rd = plat_qscratch_rd;
	ps->ops.qscratch_wr = plat_qscratch_wr;
	ps->ops.tcsr_rd = plat_tcsr_rd;
	ps->ops.now_tick = sim_now_tick;
	ps->ops.delay_us = sim_delay;
	ps->ops.map_reg_window = plat_map_reg;
	ps->ops.smmu_activate_identity = plat_smmu_activate;
	ps->ops.smmu_block_sid40 = plat_smmu_block;
	ps->ops.irq_set_enabled = plat_irq_en;
	ps->ops.note_bus_state = plat_note_bus;
	ps->ops.notify_cable_change = plat_notify_cable;
	ps->ops.parent_d2 = fake_parent_d2;
	ps->ops.delete_self = fake_delete_self;

	/* 1. R1/D1 Kernel halt + SMMU identity + CSFTRST -> DEVICE_IDLE */
	CHECK(annibale_xdci_kernel_halt_and_prepare(ps, true) == DWC3_OK);
	CHECK(ps->owner_state == USB_OWN_DEVICE_IDLE && ps->board_ready && sim.smmu_active);
	CHECK(ps->pwrdn_scale == 13U && ps->rx_nump == 15U);
	CHECK((sim.gevnt_siz & DWC3_GEVNTSIZ_INTMASK) != 0U);

	/* Dispatch EVERY overridden slot through the cloned vtable! */
	uintptr_t *slots = (uintptr_t *)vptr;
	typedef void *(*get_meta_t)(void *);
	typedef bool (*bool_fn_t)(void *);
	typedef int (*int_fn_t)(void *);
	typedef void (*void_fn_t)(void *);
	typedef void (*pm_fn_t)(void *, uint32_t);
	typedef uint32_t (*u32_fn_t)(void *);

	CHECK(((get_meta_t)slots[7])(obj_mem) == &dummy_meta);
	CHECK(((bool_fn_t)slots[179])(obj_mem) == false);
	CHECK(((xdci_start_fn_t)slots[86])(obj_mem, &dummy_prov) == true && g_parent_start_calls == 1);

	/* Before UCSI DFP attach: connectedToUSBHost=false, defaultPowerState=0, powerOn rejected */
	CHECK(((bool_fn_t)slots[267])(obj_mem) == false);
	CHECK(((u32_fn_t)slots[227])(obj_mem) == 0U && g_parent_def_pwr_calls == 0);
	CHECK(((int_fn_t)slots[268])(obj_mem) == ANNIBALE_IORETURN_NOT_READY);

	/* UCSI AudioAccessory / UFP do NOT authorize Device mode */
	struct annibale_ucsi_conn_status cs;
	memset(&cs, 0, sizeof(cs));
	cs.connected = true; cs.partner_type = UCSI_PARTNER_AUDIO_ACCESSORY; cs.allow_device_mode = false;
	annibale_xdci_update_ucsi_role(ps, &cs);
	CHECK(((bool_fn_t)slots[267])(obj_mem) == false);

	/* UCSI DFP attach authorizes Device mode and triggers PM notify_cable_change(true) */
	cs.usb_partner = true; cs.partner_type = UCSI_PARTNER_DFP; cs.allow_device_mode = true;
	annibale_xdci_update_ucsi_role(ps, &cs);
	CHECK(((bool_fn_t)slots[267])(obj_mem) == true);
	CHECK(((u32_fn_t)slots[227])(obj_mem) == 2U && g_parent_def_pwr_calls == 1);
	CHECK(sim.pm_notify_calls == 1U && sim.pm_last_allow == true && sim.pm_last_gen == ps->conn_gen);

	/* initializePlatformSettings (270) writes [1, 13, 15, HS(2)] at +0x2610 */
	((void_fn_t)slots[270])(obj_mem);
	uint32_t p[4];
	memcpy(p, obj_mem + ANNIBALE_XDCI_OFF_PARAMS, sizeof(p));
	CHECK(p[0] == 1U && p[1] == 13U && p[2] == 15U && p[3] == ANNIBALE_XDCI_MAX_SPEED_HS);

	/* controllerReset (275) chains parent, sets GCTL Device+DSBLCLKGTNG, clears SUSPHY/ENBLSLPM/PIPE_SUSPHY, forces HS+!LPMCAP+NUMP=15 */
	CHECK(((int_fn_t)slots[275])(obj_mem) == ANNIBALE_IORETURN_SUCCESS && g_parent_reset_calls == 1);
	CHECK(((sim.gctl >> DWC3_GCTL_PRTCAP_SHIFT) & 3U) == DWC3_GCTL_PRTCAP_DEVICE);
	CHECK((sim.gctl & DWC3_GCTL_DSBLCLKGTNG) != 0U);
	CHECK((sim.gusb2phycfg0 & (DWC3_GUSB2PHYCFG_SUSPHY | DWC3_GUSB2PHYCFG_ENBLSLPM)) == 0U);
	CHECK((sim.gusb3pipectl0 & DWC3_GUSB3PIPECTL_SUSPHY) == 0U);
	CHECK((sim.dcfg & (DWC3_DCFG_SPEED_MASK | DWC3_DCFG_LPMCAP)) == DWC3_DCFG_SPEED_HS);
	CHECK(((sim.dcfg >> DWC3_DCFG_NUMP_SHIFT) & DWC3_DCFG_NUMP_MASK) == 15U);
	memcpy(p, obj_mem + ANNIBALE_XDCI_OFF_PARAMS, sizeof(p));
	CHECK(p[3] == ANNIBALE_XDCI_MAX_SPEED_HS);

	/* powerOn (268) asserts QSCRATCH UTMI_OTG_VBUS_VALID | SW_SESSVLD_SEL, enters ON_BUS,
	 * and MUST NOT unmask SPI 165 prematurely (EventRing owns enableInterrupt after controllerReset). */
	sim.irq_enabled = false;
	CHECK(((int_fn_t)slots[268])(obj_mem) == ANNIBALE_IORETURN_SUCCESS);
	CHECK((sim.qscratch_hsphy & ANNIBALE_USB_HSPHY_VBUS_BITS) == ANNIBALE_USB_HSPHY_VBUS_BITS);
	CHECK(!sim.irq_enabled && sim.bus_on && ps->owner_state == USB_OWN_ON_BUS && ps->power_on_count == 1U);

	/* Simulate EventRing::enable() after controllerReset -> SPI 165 enabled. */
	sim.irq_enabled = true;

	/* Hot-unplug (conn=1 -> 0): delegates to PM notify_cable_change(false) without ripping QSCRATCH
	 * behind AppleUSBXDCI's back; then PM runs powerOff (269) cleanly. */
	uint32_t gen_before_unplug = ps->conn_gen;
	cs.connected = false; cs.usb_partner = false; cs.partner_type = UCSI_PARTNER_NONE; cs.allow_device_mode = false;
	annibale_xdci_update_ucsi_role(ps, &cs);
	CHECK(ps->conn_gen == gen_before_unplug + 1U);
	CHECK(sim.pm_notify_calls == 2U && sim.pm_last_allow == false && sim.pm_last_gen == ps->conn_gen);
	/* QSCRATCH stays intact until AppleUSBXDCI::setPowerState(0) invokes powerOff(). */
	CHECK((sim.qscratch_hsphy & ANNIBALE_USB_HSPHY_VBUS_BITS) == ANNIBALE_USB_HSPHY_VBUS_BITS);
	CHECK(((int_fn_t)slots[269])(obj_mem) == ANNIBALE_IORETURN_SUCCESS);
	CHECK((sim.qscratch_hsphy & ANNIBALE_USB_HSPHY_VBUS_BITS) == 0U);
	CHECK(!sim.irq_enabled && !sim.bus_on && ps->owner_state == USB_OWN_DEVICE_IDLE && ps->power_off_count == 1U);
	CHECK(((int_fn_t)slots[268])(obj_mem) == ANNIBALE_IORETURN_NOT_READY);

	/* Hot-replug (conn=0 -> 1): delegates to PM notify_cable_change(true); PM invokes powerOn (268)
	 * -> controllerReset (275) without premature SPI 165 unmask! */
	cs.connected = true; cs.usb_partner = true; cs.partner_type = UCSI_PARTNER_DFP; cs.allow_device_mode = true;
	annibale_xdci_update_ucsi_role(ps, &cs);
	CHECK(ps->conn_gen == gen_before_unplug + 2U);
	CHECK(sim.pm_notify_calls == 3U && sim.pm_last_allow == true && sim.pm_last_gen == ps->conn_gen);
	CHECK(((int_fn_t)slots[268])(obj_mem) == ANNIBALE_IORETURN_SUCCESS);
	CHECK(!sim.irq_enabled && sim.bus_on && ps->owner_state == USB_OWN_ON_BUS && ps->power_on_count == 2U);
	CHECK((sim.qscratch_hsphy & ANNIBALE_USB_HSPHY_VBUS_BITS) == ANNIBALE_USB_HSPHY_VBUS_BITS);
	CHECK(((int_fn_t)slots[275])(obj_mem) == ANNIBALE_IORETURN_SUCCESS && g_parent_reset_calls == 2);
	sim.irq_enabled = true;

	/* Periodic bandwidth: 0 ok, non-zero rejects & powers off */
	CHECK(((u32_fn_t)slots[277])(obj_mem) == 0U);
	((pm_fn_t)slots[278])(obj_mem, 0U);
	CHECK(!ps->periodic_rejected && ps->owner_state == USB_OWN_ON_BUS);

	uint32_t pcnt = 2U;
	memcpy(obj_mem + ANNIBALE_XDCI_OFF_PERIODIC_CNT, &pcnt, sizeof(pcnt));
	CHECK(((u32_fn_t)slots[277])(obj_mem) == 2U);
	((pm_fn_t)slots[278])(obj_mem, 2U);
	CHECK(ps->periodic_rejected && !sim.irq_enabled && !sim.bus_on && ps->owner_state == USB_OWN_DEVICE_IDLE);
	CHECK(ps->power_off_count == 2U);
	CHECK((sim.qscratch_hsphy & ANNIBALE_USB_HSPHY_VBUS_BITS) == 0U);
	CHECK(((bool_fn_t)slots[267])(obj_mem) == false);

	/* stop (87) is idempotent; free (14) blocks SMMU SID 0x40 and releases reg map once via parent free */
	((xdci_stop_fn_t)slots[87])(obj_mem, &dummy_prov);
	((xdci_stop_fn_t)slots[87])(obj_mem, &dummy_prov);
	CHECK(g_parent_stop_calls == 1 && ps->owner_state == USB_OWN_RESET_REQUIRED);

	((void_fn_t)slots[14])(obj_mem);
	CHECK(sim.smmu_blocked && g_parent_free_calls == 1 && g_reg_map_releases == 1);

	/* Verify Itanium ABI D1 (slot 0 -> D2 only) and D0 (slot 1 -> D2 then delete_self) */
	g_dtor_seq_n = 0;
	((void_fn_t)slots[0])(obj_mem);
	CHECK(g_dtor_seq_n == 1 && g_dtor_seq[0] == 2);
	g_dtor_seq_n = 0;
	((void_fn_t)slots[1])(obj_mem);
	CHECK(g_dtor_seq_n == 2 && g_dtor_seq[0] == 2 && g_dtor_seq[1] == 9);
	return 0;
}

int main(void)
{
	int rc = 0;
	rc |= test_trb_ring_wrap_and_short_packet();
	rc |= test_ep0_full_hs_enumeration_and_wrap();
	rc |= test_xdci_platform_15_overrides_and_halt();
	if (rc == 0) {
		printf("test-annibale-usb-dwc3-core: all checks passed (real_23G90_kc=%d)\n", __REAL_KC__);
	}
	return rc;
}
"""


def main():
    real_kc, pure_va, slots = load_280_slots()
    slots_str = ",\n".join(f"\t0x{v:016x}ULL" for v in slots)
    src = (
        TEST_TEMPLATE
        .replace("__PURE_VA__", f"0x{pure_va:016x}")
        .replace("__SLOTS_INIT__", slots_str)
        .replace("__REAL_KC__", "1" if real_kc else "0")
    )
    with tempfile.TemporaryDirectory(prefix="annibale-dwc3-core-") as td:
        c_file = Path(td) / "test.c"
        cpp_file = Path(td) / "test.cpp"
        bin_c = Path(td) / "test_c"
        bin_cpp = Path(td) / "test_cpp"
        c_file.write_text(src)
        cpp_file.write_text(src)

        subprocess.run([
            "cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wshadow",
            "-fsanitize=address,undefined", "-I", str(HDR_DIR), str(c_file), "-o", str(bin_c),
        ], check=True)
        subprocess.run([
            "c++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-Wshadow",
            "-fsanitize=address,undefined", "-I", str(HDR_DIR), str(cpp_file), "-o", str(bin_cpp),
        ], check=True)
        subprocess.run([str(bin_c)], check=True, timeout=10)
        subprocess.run([str(bin_cpp)], check=True, timeout=10)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
