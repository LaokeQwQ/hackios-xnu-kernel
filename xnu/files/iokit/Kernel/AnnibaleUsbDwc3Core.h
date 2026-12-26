/*
 * S8 DWC3 core hardware engine: 16-byte TRB ring, GEVNT* event buffer consumer,
 * DEPCMD sequencer, and EP0 2/3-stage USB 2.0 control-transfer state machine.
 *
 * Shared C11/C++17 header (zero Wave 2 dependencies, zero global constructors).
 * Uses injected MMIO/delay/callback ops so the exact same code runs inside XNU
 * and under host ASan+UBSan simulation (tools/tests/test-annibale-usb-dwc3-core.py).
 *
 * Architectural role (docs/plan/2026-12-20-native-usb-design.md §1, §6.2 #7):
 *   - In the primary AppleUSBXDCI path, AppleUSBXDCI exclusively owns GEVNTn, TRBs,
 *     and EP0 after AnnibaleUsbDwc3Platform hands off the halted/reset controller.
 *   - This core module provides the standalone DWC3 device-mode engine (clean fallback
 *     stack per §1 and deterministic host simulation / hardware bringup verifier).
 */
#ifndef _ANNIBALE_USB_DWC3_CORE_H_
#define _ANNIBALE_USB_DWC3_CORE_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "AnnibaleUsbDwc3Hw.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------------ */
/* Synopsys DWC3 16-byte TRB format                                         */
/* ------------------------------------------------------------------------ */

struct dwc3_trb {
	uint32_t bpl;
	uint32_t bph;
	uint32_t size;
	uint32_t ctrl;
};

#ifdef __cplusplus
static_assert(sizeof(struct dwc3_trb) == 16U, "dwc3_trb must be 16 bytes");
#else
_Static_assert(sizeof(struct dwc3_trb) == 16U, "dwc3_trb must be 16 bytes");
#endif

#define DWC3_TRB_LEN_MASK               0x00ffffffU
#define DWC3_TRB_STATUS_SHIFT           28U
#define DWC3_TRB_STATUS_MASK            0x0fU

#define DWC3_TRB_CTRL_HWO               (1U << 0)
#define DWC3_TRB_CTRL_LST               (1U << 1)
#define DWC3_TRB_CTRL_CHN               (1U << 2)
#define DWC3_TRB_CTRL_CSP               (1U << 3)
#define DWC3_TRB_CTRL_TRBCTL_SHIFT      4U
#define DWC3_TRB_CTRL_TRBCTL_MASK       0x3fU
#define DWC3_TRB_CTRL_ISP_IMI           (1U << 10)
#define DWC3_TRB_CTRL_IOC               (1U << 11)

#define DWC3_TRBCTL_NORMAL              1U
#define DWC3_TRBCTL_CONTROL_SETUP       2U
#define DWC3_TRBCTL_CONTROL_STATUS2     3U
#define DWC3_TRBCTL_CONTROL_STATUS3     4U
#define DWC3_TRBCTL_CONTROL_DATA        5U
#define DWC3_TRBCTL_ISOCHRONOUS_FIRST   6U
#define DWC3_TRBCTL_ISOCHRONOUS         7U
#define DWC3_TRBCTL_LINK_TRB            8U

/* ------------------------------------------------------------------------ */
/* DEPCMD register coordinates and command codes                            */
/* ------------------------------------------------------------------------ */

#define DWC3_REG_DEPCMDPAR2(n)          (0xc800U + 0x10U * (n))
#define DWC3_REG_DEPCMDPAR1(n)          (0xc804U + 0x10U * (n))
#define DWC3_REG_DEPCMDPAR0(n)          (0xc808U + 0x10U * (n))
/* DWC3_REG_DEPCMD(n) = 0xc80c + 0x10 * n from AnnibaleUsbDwc3Hw.h */

#define DWC3_DEPCMD_SETEPCONF           0x01U
#define DWC3_DEPCMD_SETTRANSFRESOURCE   0x02U
#define DWC3_DEPCMD_GETEPSTATE          0x03U
#define DWC3_DEPCMD_SETSTALL            0x04U
#define DWC3_DEPCMD_CLEARSTALL          0x05U
#define DWC3_DEPCMD_STARTTRANSFER       0x06U
#define DWC3_DEPCMD_UPDATETRANSFER      0x07U
#define DWC3_DEPCMD_ENDTRANSFER         0x08U
#define DWC3_DEPCMD_STARTNEWCONFIG      0x09U

#define DWC3_DEPCMD_CMDIOC              (1U << 8)
#define DWC3_DEPCMD_CMDACT              (1U << 10)
#define DWC3_DEPCMD_HIPRI_FORCERM       (1U << 11)
#define DWC3_DEPCMD_STATUS_SHIFT        12U
#define DWC3_DEPCMD_STATUS_MASK         0x0fU
#define DWC3_DEPCMD_PARAM_SHIFT         16U
#define DWC3_DEPCMD_RSC_IDX_MASK        0x7fU

/* DEPCFG parameter 0/1 encodings */
#define DWC3_DEPCFG_EP_TYPE_SHIFT       1U
#define DWC3_DEPCFG_MAX_PKT_SHIFT       3U
#define DWC3_DEPCFG_ACTION_INIT         (0U << 30)
#define DWC3_DEPCFG_ACTION_MODIFY       (2U << 30)
#define DWC3_DEPCFG_XFER_COMPLETE_EN    (1U << 8)
#define DWC3_DEPCFG_XFER_NOT_READY_EN   (1U << 10)
#define DWC3_DEPCFG_EP_NUMBER_SHIFT     25U

#define DWC3_DCFG_DEVADDR_SHIFT         3U
#define DWC3_DCFG_DEVADDR_MASK          (0x7fU << 3)

#define DWC3_DEVTEN_DISCONNEVTEN        (1U << 0)
#define DWC3_DEVTEN_USBRSTEN            (1U << 1)
#define DWC3_DEVTEN_CONNECTDONEEN       (1U << 2)
#define DWC3_DEVTEN_ULSTCNGEN           (1U << 3)
#define DWC3_DEVTEN_WKUPEVTEN           (1U << 4)
#define DWC3_DEVTEN_DEFAULT_MASK        (DWC3_DEVTEN_DISCONNEVTEN | DWC3_DEVTEN_USBRSTEN | \
                                         DWC3_DEVTEN_CONNECTDONEEN | DWC3_DEVTEN_ULSTCNGEN)

/* ------------------------------------------------------------------------ */
/* Event buffer (GEVNT*) bitfields                                          */
/* ------------------------------------------------------------------------ */

#define DWC3_EVT_IS_DEVSPEC(ev)         (((ev) & 1U) != 0U)
#define DWC3_EVT_DEVSPEC_TYPE(ev)       (((ev) >> 8) & 0x0fU)
#define DWC3_EVT_DEVSPEC_INFO(ev)       (((ev) >> 16) & 0x0fU)

#define DWC3_DEVT_DISCONN               0U
#define DWC3_DEVT_USBRST                1U
#define DWC3_DEVT_CONNECTDONE           2U
#define DWC3_DEVT_ULSTCHNG              3U
#define DWC3_DEVT_WAKEUP                4U
#define DWC3_DEVT_EOPF                  6U
#define DWC3_DEVT_SOF                   7U
#define DWC3_DEVT_ERRTICERR             9U
#define DWC3_DEVT_CMDCMPL               10U
#define DWC3_DEVT_OVERFLOW              11U

#define DWC3_EVT_EP_NUM(ev)             (((ev) >> 1) & 0x1fU)
#define DWC3_EVT_EP_TYPE(ev)            (((ev) >> 6) & 0x0fU)
#define DWC3_EVT_EP_STATUS(ev)          (((ev) >> 12) & 0x0fU)
#define DWC3_EVT_EP_PARAM(ev)           (((ev) >> 16) & 0xffffU)

#define DWC3_DEPEVT_XFERCOMPLETE        1U
#define DWC3_DEPEVT_XFERINPROGRESS      2U
#define DWC3_DEPEVT_XFERNOTREADY        3U
#define DWC3_DEPEVT_RXTXFIFOEVT         4U
#define DWC3_DEPEVT_STREAMEVT           6U
#define DWC3_DEPEVT_EPCMDCMPL           7U

/* XferNotReady status bits [13:12] for EP0 */
#define DWC3_DEPEVT_STATUS_CONTROL_DATA   1U
#define DWC3_DEPEVT_STATUS_CONTROL_STATUS 2U

/* USB 2.0 8-byte SETUP packet and standard request codes */
struct dwc3_usb_setup {
	uint8_t  bmRequestType;
	uint8_t  bRequest;
	uint16_t wValue;
	uint16_t wIndex;
	uint16_t wLength;
};

#ifdef __cplusplus
static_assert(sizeof(struct dwc3_usb_setup) == 8U, "usb_setup must be 8 bytes");
#else
_Static_assert(sizeof(struct dwc3_usb_setup) == 8U, "usb_setup must be 8 bytes");
#endif

#define USB_REQ_DIR_IN                  0x80U
#define USB_REQ_TYPE_MASK               0x60U
#define USB_REQ_TYPE_STANDARD           0x00U
#define USB_REQ_GET_STATUS              0x00U
#define USB_REQ_CLEAR_FEATURE           0x01U
#define USB_REQ_SET_FEATURE             0x03U
#define USB_REQ_SET_ADDRESS             0x05U
#define USB_REQ_GET_DESCRIPTOR          0x06U
#define USB_REQ_GET_CONFIGURATION       0x08U
#define USB_REQ_SET_CONFIGURATION       0x09U

/* ------------------------------------------------------------------------ */
/* TRB Ring (usable for bulk/interrupt endpoints; trailing LINK_TRB wrap)   */
/* ------------------------------------------------------------------------ */

enum dwc3_core_err {
	DWC3_CORE_OK               = 0,
	DWC3_CORE_ERR_NULL         = 1,
	DWC3_CORE_ERR_BAD_RING     = 2,
	DWC3_CORE_ERR_RING_FULL    = 3,
	DWC3_CORE_ERR_RING_EMPTY   = 4,
	DWC3_CORE_ERR_STILL_OWNED  = 5,
	DWC3_CORE_ERR_BAD_LEN      = 6,
	DWC3_CORE_ERR_CMD_TIMEOUT  = 7,
	DWC3_CORE_ERR_CMD_STATUS   = 8,
	DWC3_CORE_ERR_BAD_STATE    = 9,
	DWC3_CORE_ERR_UNALIGNED    = 10,
};

struct dwc3_trb_ring {
	struct dwc3_trb *trbs;
	uint64_t         dma_base;
	uint32_t         capacity;    /* total slots including trailing LINK_TRB (>= 2) */
	uint32_t         usable;      /* capacity - 1 data slots */
	uint32_t         enqueue;     /* 0 .. usable - 1 */
	uint32_t         dequeue;     /* 0 .. usable - 1 */
	uint32_t         in_flight;   /* 0 .. usable */
};

static inline int
dwc3_trb_ring_init(struct dwc3_trb_ring *ring, struct dwc3_trb *trbs,
    uint64_t dma_base, uint32_t capacity)
{
	if (ring == NULL || trbs == NULL) {
		return DWC3_CORE_ERR_NULL;
	}
	if (capacity < 2U || (dma_base & 0x0fULL) != 0ULL) {
		return DWC3_CORE_ERR_BAD_RING;
	}
	for (uint32_t i = 0; i < capacity; i++) {
		trbs[i].bpl = 0U;
		trbs[i].bph = 0U;
		trbs[i].size = 0U;
		trbs[i].ctrl = 0U;
	}
	uint32_t link_idx = capacity - 1U;
	trbs[link_idx].bpl = (uint32_t)(dma_base & 0xffffffffULL);
	trbs[link_idx].bph = (uint32_t)(dma_base >> 32);
	trbs[link_idx].size = 0U;
	trbs[link_idx].ctrl = (DWC3_TRBCTL_LINK_TRB << DWC3_TRB_CTRL_TRBCTL_SHIFT) | DWC3_TRB_CTRL_HWO;

	ring->trbs = trbs;
	ring->dma_base = dma_base;
	ring->capacity = capacity;
	ring->usable = link_idx;
	ring->enqueue = 0U;
	ring->dequeue = 0U;
	ring->in_flight = 0U;
	return DWC3_CORE_OK;
}

static inline uint64_t
dwc3_trb_ring_slot_dma(const struct dwc3_trb_ring *ring, uint32_t idx)
{
	return ring->dma_base + ((uint64_t)idx * (uint64_t)sizeof(struct dwc3_trb));
}

static inline int
dwc3_trb_ring_enqueue(struct dwc3_trb_ring *ring, uint64_t buf_dma, uint32_t len,
    uint32_t trbctl, bool last, bool ioc, uint64_t *trb_dma_out)
{
	if (ring == NULL || ring->trbs == NULL) {
		return DWC3_CORE_ERR_NULL;
	}
	if (len > DWC3_TRB_LEN_MASK) {
		return DWC3_CORE_ERR_BAD_LEN;
	}
	if (ring->in_flight >= ring->usable) {
		return DWC3_CORE_ERR_RING_FULL;
	}
	uint32_t idx = ring->enqueue;
	struct dwc3_trb *t = &ring->trbs[idx];
	t->bpl = (uint32_t)(buf_dma & 0xffffffffULL);
	t->bph = (uint32_t)(buf_dma >> 32);
	t->size = len & DWC3_TRB_LEN_MASK;
	uint32_t ctrl = ((trbctl & DWC3_TRB_CTRL_TRBCTL_MASK) << DWC3_TRB_CTRL_TRBCTL_SHIFT) |
	    DWC3_TRB_CTRL_HWO;
	if (last) {
		ctrl |= DWC3_TRB_CTRL_LST;
	}
	if (ioc) {
		ctrl |= DWC3_TRB_CTRL_IOC | DWC3_TRB_CTRL_ISP_IMI;
	}
	/* Publish payload words before setting HWO in ctrl. */
	__atomic_thread_fence(__ATOMIC_RELEASE);
	t->ctrl = ctrl;

	if (trb_dma_out != NULL) {
		*trb_dma_out = dwc3_trb_ring_slot_dma(ring, idx);
	}
	ring->enqueue = (idx + 1U) % ring->usable;
	ring->in_flight++;
	return DWC3_CORE_OK;
}

static inline int
dwc3_trb_ring_reclaim(struct dwc3_trb_ring *ring, uint32_t submitted_len,
    uint32_t *completed_bytes_out, uint32_t *trb_status_out)
{
	if (ring == NULL || ring->trbs == NULL) {
		return DWC3_CORE_ERR_NULL;
	}
	if (ring->in_flight == 0U) {
		return DWC3_CORE_ERR_RING_EMPTY;
	}
	uint32_t idx = ring->dequeue;
	const struct dwc3_trb *t = &ring->trbs[idx];
	uint32_t ctrl = t->ctrl;
	__atomic_thread_fence(__ATOMIC_ACQUIRE);
	if ((ctrl & DWC3_TRB_CTRL_HWO) != 0U) {
		return DWC3_CORE_ERR_STILL_OWNED;
	}
	uint32_t size_word = t->size;
	uint32_t remain = size_word & DWC3_TRB_LEN_MASK;
	uint32_t status = (size_word >> DWC3_TRB_STATUS_SHIFT) & DWC3_TRB_STATUS_MASK;
	if (completed_bytes_out != NULL) {
		*completed_bytes_out = remain <= submitted_len ? (submitted_len - remain) : 0U;
	}
	if (trb_status_out != NULL) {
		*trb_status_out = status;
	}
	ring->dequeue = (idx + 1U) % ring->usable;
	ring->in_flight--;
	return DWC3_CORE_OK;
}

/* ------------------------------------------------------------------------ */
/* Event buffer (GEVNT*) consumer                                           */
/* ------------------------------------------------------------------------ */

struct dwc3_evt_ring {
	uint32_t *buf;
	uint64_t  dma_base;
	uint32_t  size_bytes;     /* power-of-2 bytes, >= 64, <= 0xfffc */
	uint32_t  lpos_bytes;     /* current consumer byte offset */
	uint32_t  total_consumed;
	uint32_t  overflow_events;
};

static inline int
dwc3_evt_ring_init(struct dwc3_evt_ring *er, uint32_t *buf, uint64_t dma_base, uint32_t size_bytes)
{
	if (er == NULL || buf == NULL) {
		return DWC3_CORE_ERR_NULL;
	}
	if (size_bytes < 64U || size_bytes > 0x8000U || (size_bytes & (size_bytes - 1U)) != 0U) {
		return DWC3_CORE_ERR_BAD_RING;
	}
	if ((dma_base & ((uint64_t)size_bytes - 1ULL)) != 0ULL) {
		return DWC3_CORE_ERR_UNALIGNED;
	}
	uint32_t words = size_bytes / 4U;
	for (uint32_t i = 0; i < words; i++) {
		buf[i] = 0U;
	}
	er->buf = buf;
	er->dma_base = dma_base;
	er->size_bytes = size_bytes;
	er->lpos_bytes = 0U;
	er->total_consumed = 0U;
	er->overflow_events = 0U;
	return DWC3_CORE_OK;
}

/* ------------------------------------------------------------------------ */
/* MMIO & Control-Transfer callbacks + EP0 3-Stage State Machine            */
/* ------------------------------------------------------------------------ */

enum dwc3_ep0_state {
	DWC3_EP0_UNCONNECTED = 0,
	DWC3_EP0_SETUP_PHASE = 1,
	DWC3_EP0_DATA_PHASE  = 2,
	DWC3_EP0_STATUS_WAIT = 3,  /* waiting for XferNotReady(STATUS) */
	DWC3_EP0_STATUS_RUN  = 4,  /* STATUS TRB submitted, waiting XferComplete */
};

enum dwc3_ep0_req_action {
	DWC3_EP0_ACT_STALL   = 0,  /* unsupported/invalid -> SETSTALL on EP0 OUT */
	DWC3_EP0_ACT_OK      = 1,  /* handled (data_len bytes ready for IN, or accept OUT) */
};

struct dwc3_core_ops {
	void     *ctx;
	uint32_t (*reg_rd)(void *ctx, uint32_t core_off);
	void     (*reg_wr)(void *ctx, uint32_t core_off, uint32_t val);
	void     (*delay_us)(void *ctx, uint32_t us);
	/* Called on non-standard or descriptor SETUP packets; for IN, fills data_buf & *data_len_out. */
	int      (*on_setup)(void *ctx, const struct dwc3_usb_setup *setup,
	              uint8_t *data_buf, uint32_t data_cap, uint32_t *data_len_out);
	/* Called after 3-stage OUT data completes (before STATUS IN). Return ACT_OK or ACT_STALL. */
	int      (*on_ep0_out_data)(void *ctx, const struct dwc3_usb_setup *setup,
	              const uint8_t *data_buf, uint32_t data_len);
	/* Called on non-EP0 endpoint events (phy_ep >= 2). */
	void     (*on_ep_event)(void *ctx, uint32_t phy_ep, uint32_t ev_type,
	              uint32_t ev_status, uint32_t ev_param);
};

struct dwc3_core_dev {
	struct dwc3_core_ops ops;
	struct dwc3_evt_ring evt;
	struct dwc3_trb     *ep0_trb;      /* single 16B TRB for EP0 (aligned 16) */
	uint64_t             ep0_trb_dma;
	struct dwc3_usb_setup *setup_buf;  /* 8B DMA setup buffer */
	uint64_t             setup_dma;
	uint8_t             *ctrl_buf;     /* EP0 data stage DMA buffer */
	uint64_t             ctrl_dma;
	uint32_t             ctrl_cap;

	uint8_t              ep0_state;
	uint8_t              dev_addr;
	uint8_t              config_val;
	uint8_t              speed;
	uint16_t             ep0_mps;
	bool                 three_stage;
	bool                 data_dir_in;
	uint32_t             pending_data_len;
	bool                 ep0_active[2];  /* true while EP0 OUT/IN has an active STARTTRANSFER */
	uint8_t              ep0_rsc_idx[2]; /* active transfer resource index for EP0 OUT/IN */
	struct dwc3_usb_setup cur_setup;

	/* Telemetry */
	uint32_t             reset_count;
	uint32_t             connect_count;
	uint32_t             disconnect_count;
	uint32_t             setup_count;
	uint32_t             stall_count;
	uint32_t             ep0_end_count;
	uint32_t             cmd_timeouts;
};

static inline int
dwc3_core_depcmd(struct dwc3_core_dev *dev, uint32_t phy_ep, uint32_t cmd,
    uint32_t par0, uint32_t par1, uint32_t par2, uint32_t *rsc_idx_out)
{
	if (dev == NULL || dev->ops.reg_rd == NULL || dev->ops.reg_wr == NULL) {
		return DWC3_CORE_ERR_NULL;
	}
	dev->ops.reg_wr(dev->ops.ctx, DWC3_REG_DEPCMDPAR2(phy_ep), par2);
	dev->ops.reg_wr(dev->ops.ctx, DWC3_REG_DEPCMDPAR1(phy_ep), par1);
	dev->ops.reg_wr(dev->ops.ctx, DWC3_REG_DEPCMDPAR0(phy_ep), par0);
	dev->ops.reg_wr(dev->ops.ctx, DWC3_REG_DEPCMD(phy_ep), cmd | DWC3_DEPCMD_CMDACT);

	for (uint32_t i = 0; i < 1000U; i++) {
		uint32_t v = dev->ops.reg_rd(dev->ops.ctx, DWC3_REG_DEPCMD(phy_ep));
		if (v == 0xffffffffU) {
			dev->cmd_timeouts++;
			return DWC3_CORE_ERR_CMD_TIMEOUT;
		}
		if ((v & DWC3_DEPCMD_CMDACT) == 0U) {
			uint32_t status = (v >> DWC3_DEPCMD_STATUS_SHIFT) & DWC3_DEPCMD_STATUS_MASK;
			if (status != 0U) {
				return DWC3_CORE_ERR_CMD_STATUS;
			}
			if (rsc_idx_out != NULL) {
				*rsc_idx_out = (v >> DWC3_DEPCMD_PARAM_SHIFT) & DWC3_DEPCMD_RSC_IDX_MASK;
			}
			return DWC3_CORE_OK;
		}
		if (dev->ops.delay_us != NULL) {
			dev->ops.delay_us(dev->ops.ctx, 1U);
		}
	}
	dev->cmd_timeouts++;
	return DWC3_CORE_ERR_CMD_TIMEOUT;
}

static inline int
dwc3_core_ep0_end_transfer(struct dwc3_core_dev *dev, uint32_t phy_ep)
{
	if (phy_ep >= 2U || !dev->ep0_active[phy_ep]) {
		return DWC3_CORE_OK;
	}
	uint32_t cmd = DWC3_DEPCMD_ENDTRANSFER | DWC3_DEPCMD_HIPRI_FORCERM |
	    ((uint32_t)dev->ep0_rsc_idx[phy_ep] << DWC3_DEPCMD_PARAM_SHIFT);
	int rc = dwc3_core_depcmd(dev, phy_ep, cmd, 0U, 0U, 0U, NULL);
	dev->ep0_active[phy_ep] = false;
	dev->ep0_rsc_idx[phy_ep] = 0U;
	dev->ep0_end_count++;
	return rc;
}

static inline int
dwc3_core_ep0_start_trb(struct dwc3_core_dev *dev, uint32_t phy_ep,
    uint64_t buf_dma, uint32_t len, uint32_t trbctl)
{
	if (phy_ep < 2U && dev->ep0_active[phy_ep]) {
		return DWC3_CORE_ERR_BAD_STATE;
	}
	struct dwc3_trb *t = dev->ep0_trb;
	t->bpl = (uint32_t)(buf_dma & 0xffffffffULL);
	t->bph = (uint32_t)(buf_dma >> 32);
	t->size = len & DWC3_TRB_LEN_MASK;
	__atomic_thread_fence(__ATOMIC_RELEASE);
	t->ctrl = ((trbctl & DWC3_TRB_CTRL_TRBCTL_MASK) << DWC3_TRB_CTRL_TRBCTL_SHIFT) |
	    DWC3_TRB_CTRL_HWO | DWC3_TRB_CTRL_LST | DWC3_TRB_CTRL_IOC | DWC3_TRB_CTRL_ISP_IMI;

	uint32_t rsc = 0U;
	int rc = dwc3_core_depcmd(dev, phy_ep, DWC3_DEPCMD_STARTTRANSFER,
	    (uint32_t)(dev->ep0_trb_dma >> 32), (uint32_t)(dev->ep0_trb_dma & 0xffffffffULL), 0U, &rsc);
	if (rc == DWC3_CORE_OK && phy_ep < 2U) {
		dev->ep0_active[phy_ep] = true;
		dev->ep0_rsc_idx[phy_ep] = (uint8_t)rsc;
	}
	return rc;
}

static inline int
dwc3_core_ep0_arm_setup(struct dwc3_core_dev *dev)
{
	dev->ep0_state = DWC3_EP0_SETUP_PHASE;
	dev->three_stage = false;
	dev->data_dir_in = false;
	dev->pending_data_len = 0U;
	return dwc3_core_ep0_start_trb(dev, 0U, dev->setup_dma, 8U, DWC3_TRBCTL_CONTROL_SETUP);
}

static inline int
dwc3_core_ep0_stall_and_rearm(struct dwc3_core_dev *dev)
{
	dev->stall_count++;
	(void)dwc3_core_ep0_end_transfer(dev, 1U);
	(void)dwc3_core_ep0_end_transfer(dev, 0U);
	(void)dwc3_core_depcmd(dev, 0U, DWC3_DEPCMD_SETSTALL, 0U, 0U, 0U, NULL);
	return dwc3_core_ep0_arm_setup(dev);
}

static inline int
dwc3_core_configure_ep0(struct dwc3_core_dev *dev, uint16_t mps, bool modify)
{
	uint32_t action = modify ? DWC3_DEPCFG_ACTION_MODIFY : DWC3_DEPCFG_ACTION_INIT;
	int rc;
	if (!modify) {
		rc = dwc3_core_depcmd(dev, 0U, DWC3_DEPCMD_STARTNEWCONFIG, 0U, 0U, 0U, NULL);
		if (rc != DWC3_CORE_OK) {
			return rc;
		}
	}
	for (uint32_t ep = 0U; ep < 2U; ep++) {
		uint32_t par0 = action | ((uint32_t)mps << DWC3_DEPCFG_MAX_PKT_SHIFT);
		uint32_t par1 = DWC3_DEPCFG_XFER_COMPLETE_EN | DWC3_DEPCFG_XFER_NOT_READY_EN |
		    (ep << DWC3_DEPCFG_EP_NUMBER_SHIFT);
		rc = dwc3_core_depcmd(dev, ep, DWC3_DEPCMD_SETEPCONF, par0, par1, 0U, NULL);
		if (rc != DWC3_CORE_OK) {
			return rc;
		}
		if (!modify) {
			rc = dwc3_core_depcmd(dev, ep, DWC3_DEPCMD_SETTRANSFRESOURCE, 1U, 0U, 0U, NULL);
			if (rc != DWC3_CORE_OK) {
				return rc;
			}
		}
	}
	dev->ep0_mps = mps;
	return DWC3_CORE_OK;
}

static inline int
dwc3_core_init(struct dwc3_core_dev *dev, const struct dwc3_core_ops *ops,
    uint32_t *evt_buf, uint64_t evt_dma, uint32_t evt_size,
    struct dwc3_trb *ep0_trb, uint64_t ep0_trb_dma,
    struct dwc3_usb_setup *setup_buf, uint64_t setup_dma,
    uint8_t *ctrl_buf, uint64_t ctrl_dma, uint32_t ctrl_cap)
{
	if (dev == NULL || ops == NULL || ops->reg_rd == NULL || ops->reg_wr == NULL ||
	    ep0_trb == NULL || setup_buf == NULL || ctrl_buf == NULL || ctrl_cap == 0U) {
		return DWC3_CORE_ERR_NULL;
	}
	if ((ep0_trb_dma & 0x0fULL) != 0ULL) {
		return DWC3_CORE_ERR_UNALIGNED;
	}
	__builtin_memset(dev, 0, sizeof(*dev));
	dev->ops = *ops;
	int rc = dwc3_evt_ring_init(&dev->evt, evt_buf, evt_dma, evt_size);
	if (rc != DWC3_CORE_OK) {
		return rc;
	}
	dev->ep0_trb = ep0_trb;
	dev->ep0_trb_dma = ep0_trb_dma;
	dev->setup_buf = setup_buf;
	dev->setup_dma = setup_dma;
	dev->ctrl_buf = ctrl_buf;
	dev->ctrl_dma = ctrl_dma;
	dev->ctrl_cap = ctrl_cap;
	dev->ep0_state = DWC3_EP0_UNCONNECTED;

	/* Program GEVNT0 (unmasked) and configure EP0 with 64B HS default MPS. */
	dev->ops.reg_wr(dev->ops.ctx, DWC3_REG_GEVNTADRLO(0U), (uint32_t)(evt_dma & 0xffffffffULL));
	dev->ops.reg_wr(dev->ops.ctx, DWC3_REG_GEVNTADRHI(0U), (uint32_t)(evt_dma >> 32));
	dev->ops.reg_wr(dev->ops.ctx, DWC3_REG_GEVNTSIZ(0U), evt_size & 0xffffU);
	dev->ops.reg_wr(dev->ops.ctx, DWC3_REG_GEVNTCOUNT(0U), 0U);

	rc = dwc3_core_configure_ep0(dev, 64U, false);
	if (rc != DWC3_CORE_OK) {
		return rc;
	}
	dev->ops.reg_wr(dev->ops.ctx, DWC3_REG_DALEPENA, 0x3U); /* EP0 OUT + EP0 IN */
	dev->ops.reg_wr(dev->ops.ctx, DWC3_REG_DEVTEN, DWC3_DEVTEN_DEFAULT_MASK);
	return dwc3_core_ep0_arm_setup(dev);
}

static inline void
dwc3_core_handle_setup(struct dwc3_core_dev *dev)
{
	struct dwc3_usb_setup s = *dev->setup_buf;
	dev->cur_setup = s;
	dev->setup_count++;

	bool is_std = (s.bmRequestType & USB_REQ_TYPE_MASK) == USB_REQ_TYPE_STANDARD;
	if (is_std && s.bRequest == USB_REQ_SET_ADDRESS) {
		if (s.wLength != 0U || s.wValue > 127U || s.wIndex != 0U) {
			(void)dwc3_core_ep0_stall_and_rearm(dev);
			return;
		}
		uint32_t dcfg = dev->ops.reg_rd(dev->ops.ctx, DWC3_REG_DCFG);
		dcfg = (dcfg & ~DWC3_DCFG_DEVADDR_MASK) | (((uint32_t)s.wValue << DWC3_DCFG_DEVADDR_SHIFT) & DWC3_DCFG_DEVADDR_MASK);
		dev->ops.reg_wr(dev->ops.ctx, DWC3_REG_DCFG, dcfg);
		dev->dev_addr = (uint8_t)s.wValue;
		dev->three_stage = false;
		dev->ep0_state = DWC3_EP0_STATUS_WAIT;
		return;
	}
	if (is_std && s.bRequest == USB_REQ_SET_CONFIGURATION) {
		if (s.wLength != 0U || s.wIndex != 0U || s.wValue > 1U) {
			(void)dwc3_core_ep0_stall_and_rearm(dev);
			return;
		}
		dev->config_val = (uint8_t)s.wValue;
		dev->three_stage = false;
		dev->ep0_state = DWC3_EP0_STATUS_WAIT;
		return;
	}

	uint32_t reply_len = 0U;
	int action = DWC3_EP0_ACT_STALL;
	if (dev->ops.on_setup != NULL) {
		action = dev->ops.on_setup(dev->ops.ctx, &s, dev->ctrl_buf, dev->ctrl_cap, &reply_len);
	}
	if (action != DWC3_EP0_ACT_OK) {
		(void)dwc3_core_ep0_stall_and_rearm(dev);
		return;
	}

	if (s.wLength == 0U) {
		dev->three_stage = false;
		dev->ep0_state = DWC3_EP0_STATUS_WAIT;
		return;
	}

	dev->three_stage = true;
	dev->data_dir_in = (s.bmRequestType & USB_REQ_DIR_IN) != 0U;
	if (dev->data_dir_in) {
		uint32_t xfer_len = reply_len < s.wLength ? reply_len : (uint32_t)s.wLength;
		if (xfer_len > dev->ctrl_cap) {
			(void)dwc3_core_ep0_stall_and_rearm(dev);
			return;
		}
		dev->pending_data_len = xfer_len;
		dev->ep0_state = DWC3_EP0_DATA_PHASE;
		(void)dwc3_core_ep0_start_trb(dev, 1U, dev->ctrl_dma, xfer_len, DWC3_TRBCTL_CONTROL_DATA);
	} else {
		uint32_t xfer_len = (uint32_t)s.wLength;
		if (xfer_len > dev->ctrl_cap) {
			(void)dwc3_core_ep0_stall_and_rearm(dev);
			return;
		}
		dev->pending_data_len = xfer_len;
		dev->ep0_state = DWC3_EP0_DATA_PHASE;
		(void)dwc3_core_ep0_start_trb(dev, 0U, dev->ctrl_dma, xfer_len, DWC3_TRBCTL_CONTROL_DATA);
	}
}

static inline void
dwc3_core_handle_ep0_event(struct dwc3_core_dev *dev, uint32_t phy_ep, uint32_t ev_type, uint32_t ev_status)
{
	if (ev_type == DWC3_DEPEVT_XFERCOMPLETE) {
		if (phy_ep < 2U) {
			dev->ep0_active[phy_ep] = false;
		}
		if (dev->ep0_state == DWC3_EP0_SETUP_PHASE && phy_ep == 0U) {
			dwc3_core_handle_setup(dev);
			return;
		}
		if (dev->ep0_state == DWC3_EP0_DATA_PHASE) {
			if (!dev->data_dir_in && phy_ep == 0U && dev->ops.on_ep0_out_data != NULL) {
				uint32_t remain = dev->ep0_trb->size & DWC3_TRB_LEN_MASK;
				uint32_t got = remain <= dev->pending_data_len ? (dev->pending_data_len - remain) : 0U;
				if (dev->ops.on_ep0_out_data(dev->ops.ctx, &dev->cur_setup,
				    dev->ctrl_buf, got) != DWC3_EP0_ACT_OK) {
					(void)dwc3_core_ep0_stall_and_rearm(dev);
					return;
				}
			}
			dev->ep0_state = DWC3_EP0_STATUS_WAIT;
			return;
		}
		if (dev->ep0_state == DWC3_EP0_STATUS_RUN) {
			(void)dwc3_core_ep0_arm_setup(dev);
			return;
		}
		return;
	}

	if (ev_type == DWC3_DEPEVT_XFERNOTREADY) {
		if (dev->ep0_state == DWC3_EP0_STATUS_WAIT &&
		    (ev_status & 0x3U) == DWC3_DEPEVT_STATUS_CONTROL_STATUS) {
			/* Status direction is opposite to data phase (or IN for 2-stage no-data). */
			uint32_t status_ep = (dev->three_stage && dev->data_dir_in) ? 0U : 1U;
			if (phy_ep != status_ep) {
				return;
			}
			uint32_t trbctl = dev->three_stage ? DWC3_TRBCTL_CONTROL_STATUS3 : DWC3_TRBCTL_CONTROL_STATUS2;
			dev->ep0_state = DWC3_EP0_STATUS_RUN;
			(void)dwc3_core_ep0_start_trb(dev, status_ep, dev->setup_dma, 0U, trbctl);
		}
	}
}

static inline void
dwc3_core_handle_dev_event(struct dwc3_core_dev *dev, uint32_t ev_type)
{
	if (ev_type == DWC3_DEVT_USBRST) {
		dev->reset_count++;
		dev->dev_addr = 0U;
		dev->config_val = 0U;
		uint32_t dcfg = dev->ops.reg_rd(dev->ops.ctx, DWC3_REG_DCFG);
		dev->ops.reg_wr(dev->ops.ctx, DWC3_REG_DCFG, dcfg & ~DWC3_DCFG_DEVADDR_MASK);
		dev->ops.reg_wr(dev->ops.ctx, DWC3_REG_DALEPENA, 0x3U);
		/* Keep an already-armed SETUP TRB intact; end any in-flight DATA/STATUS first. */
		if (dev->ep0_state == DWC3_EP0_SETUP_PHASE && dev->ep0_active[0] && !dev->ep0_active[1]) {
			dev->three_stage = false;
			dev->data_dir_in = false;
			dev->pending_data_len = 0U;
			return;
		}
		(void)dwc3_core_ep0_end_transfer(dev, 1U);
		(void)dwc3_core_ep0_end_transfer(dev, 0U);
		(void)dwc3_core_ep0_arm_setup(dev);
		return;
	}
	if (ev_type == DWC3_DEVT_CONNECTDONE) {
		dev->connect_count++;
		uint32_t dsts = dev->ops.reg_rd(dev->ops.ctx, DWC3_REG_DSTS);
		uint32_t spd = dsts & DWC3_DSTS_CONNECTSPD_MASK;
		dev->speed = (uint8_t)spd;
		uint16_t mps = (spd == 4U || spd == 5U) ? 512U : 64U;
		(void)dwc3_core_configure_ep0(dev, mps, true);
		return;
	}
	if (ev_type == DWC3_DEVT_DISCONN) {
		dev->disconnect_count++;
		dev->dev_addr = 0U;
		dev->config_val = 0U;
		(void)dwc3_core_ep0_end_transfer(dev, 1U);
		(void)dwc3_core_ep0_end_transfer(dev, 0U);
		dev->ep0_state = DWC3_EP0_UNCONNECTED;
		dev->ops.reg_wr(dev->ops.ctx, DWC3_REG_DALEPENA, 0x3U);
		return;
	}
	if (ev_type == DWC3_DEVT_OVERFLOW) {
		dev->evt.overflow_events++;
	}
}

/*
 * Drain up to max_events 4-byte entries from GEVNT0, masking the ring interrupt
 * while draining and acknowledging only actually consumed bytes to GEVNTCOUNT0.
 * Returns number of events consumed.
 */
static inline uint32_t
dwc3_core_process_events(struct dwc3_core_dev *dev, uint32_t max_events)
{
	if (dev == NULL || dev->evt.buf == NULL || max_events == 0U) {
		return 0U;
	}
	uint32_t siz = dev->ops.reg_rd(dev->ops.ctx, DWC3_REG_GEVNTSIZ(0U));
	dev->ops.reg_wr(dev->ops.ctx, DWC3_REG_GEVNTSIZ(0U), siz | DWC3_GEVNTSIZ_INTMASK);

	uint32_t pending_bytes = dev->ops.reg_rd(dev->ops.ctx, DWC3_REG_GEVNTCOUNT(0U)) & DWC3_GEVNTCOUNT_MASK;
	uint32_t consumed_events = 0U;
	uint32_t consumed_bytes = 0U;
	__atomic_thread_fence(__ATOMIC_ACQUIRE);

	while (consumed_bytes + 4U <= pending_bytes && consumed_events < max_events) {
		uint32_t word_idx = dev->evt.lpos_bytes / 4U;
		uint32_t ev = dev->evt.buf[word_idx];
		dev->evt.lpos_bytes = (dev->evt.lpos_bytes + 4U) & (dev->evt.size_bytes - 1U);
		consumed_bytes += 4U;
		consumed_events++;
		dev->evt.total_consumed++;

		if (DWC3_EVT_IS_DEVSPEC(ev)) {
			dwc3_core_handle_dev_event(dev, DWC3_EVT_DEVSPEC_TYPE(ev));
		} else {
			uint32_t ep = DWC3_EVT_EP_NUM(ev);
			uint32_t et = DWC3_EVT_EP_TYPE(ev);
			uint32_t st = DWC3_EVT_EP_STATUS(ev);
			if (ep < 2U) {
				dwc3_core_handle_ep0_event(dev, ep, et, st);
			} else if (dev->ops.on_ep_event != NULL) {
				dev->ops.on_ep_event(dev->ops.ctx, ep, et, st, DWC3_EVT_EP_PARAM(ev));
			}
		}
	}

	if (consumed_bytes > 0U) {
		dev->ops.reg_wr(dev->ops.ctx, DWC3_REG_GEVNTCOUNT(0U), consumed_bytes);
	}
	dev->ops.reg_wr(dev->ops.ctx, DWC3_REG_GEVNTSIZ(0U), siz & ~DWC3_GEVNTSIZ_INTMASK);
	return consumed_events;
}

#ifdef __cplusplus
}
#endif

#endif /* _ANNIBALE_USB_DWC3_CORE_H_ */
