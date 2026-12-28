/*
 * S8 Stage D0/R0/R1 read-only hardware contract, register decoders, Apps SMMU SID 0x40
 * audit, and PMIC GLINK UCSI (owner 32779) parser for REDMI K90 (annibale / SM8750).
 *
 * Shared between XNU C++17 (iokit/Kernel) and host C11/C++17 ASan+UBSan tests.
 * Zero MMIO writes exist in this header: all routines operate on caller-supplied
 * read-only register/packet snapshots so Stage D0/R0 can validate board resources,
 * stop-test captures, SMMU routes, and Type-C connector roles without mutating state.
 *
 * Hardware coordinates match docs/analysis/data/annibale.dts.gz (lines 12487, 13773,
 * 25925..26013) and docs/analysis/2026-12-01-rca-s8-native-usb.md §5 & §7.
 */
#ifndef _ANNIBALE_USB_DWC3_HW_H_
#define _ANNIBALE_USB_DWC3_HW_H_

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------------ */
/* K90 SM8750 USB board coordinates (annibale.dts.gz)                       */
/* ------------------------------------------------------------------------ */

#define ANNIBALE_USB_WRAPPER_PHYS        0x0a600000ULL
#define ANNIBALE_USB_WRAPPER_SIZE        0x00100000ULL
#define ANNIBALE_USB_TCSR_DYN_PHYS       0x01fc6000ULL
#define ANNIBALE_USB_TCSR_DYN_EXPECTED   0x0000000fU

#define ANNIBALE_USB_QSCRATCH_OFF        0x000f8800U
#define ANNIBALE_USB_QSCRATCH_HSPHY_CTRL 0x00000010U
#define ANNIBALE_USB_UTMI_OTG_VBUS_VALID (1U << 20)
#define ANNIBALE_USB_SW_SESSVLD_SEL      (1U << 28)
#define ANNIBALE_USB_HSPHY_VBUS_BITS     (ANNIBALE_USB_UTMI_OTG_VBUS_VALID | ANNIBALE_USB_SW_SESSVLD_SEL)

#define ANNIBALE_USB_DWC3_CORE_PHYS      0x0a600000ULL
#define ANNIBALE_USB_DWC3_CORE_SIZE      0x0000d93cU
#define ANNIBALE_USB_DWC3_GLOBAL_PHYS    0x0a60c000ULL   /* nub memory index 0 for AppleUSBXDCI */
#define ANNIBALE_USB_DWC3_GLOBAL_SIZE    0x00001000U
#define ANNIBALE_USB_DWC3_SPI_IRQ        133U
#define ANNIBALE_USB_DWC3_INTID          165U            /* SPI 133 + 32, level-high */
#define ANNIBALE_USB_SMMU_SID            0x0040U

#define ANNIBALE_USB_M31_PHY_PHYS        0x088e3000ULL
#define ANNIBALE_USB_M31_PHY_SIZE        0x0000029cU
#define ANNIBALE_USB_EUD_ENABLE_PHYS     0x088e2000ULL
#define ANNIBALE_USB_EUD_DETECT_PHYS     0x0c278000ULL
#define ANNIBALE_USB_REPEATER_SID        7U              /* PMIH010X SID 7 */
#define ANNIBALE_USB_REPEATER_BASE       0xfd00U

/* GCC USB clock/reset offsets (gcc-sun.c:1561). */
#define ANNIBALE_GCC_USB30_PRIM_BCR      0x00039000U
#define ANNIBALE_GCC_USB30_MASTER_CBCR   0x00039018U
#define ANNIBALE_GCC_USB30_SLEEP_CBCR    0x00039028U
#define ANNIBALE_GCC_USB30_UTMI_CBCR     0x0003902cU
#define ANNIBALE_GCC_USB30_MASTER_RCGR   0x00039030U
#define ANNIBALE_GCC_USB_CFG_NOC_CBCR    0x0003908cU
#define ANNIBALE_GCC_USB_AGGRE_AXI_CBCR  0x00039090U
#define ANNIBALE_GCC_QUSB2PHY_PRIM_BCR   0x00012000U

/* DWC3 core register offsets (relative to 0x0a600000; subtract 0xc000 for global window). */
#define DWC3_REG_GCTL                    0xc110U
#define DWC3_REG_GSNPSID                 0xc120U
#define DWC3_REG_GHWPARAMS0              0xc140U
#define DWC3_REG_GHWPARAMS1              0xc144U
#define DWC3_REG_GHWPARAMS2              0xc148U
#define DWC3_REG_GHWPARAMS3              0xc14cU
#define DWC3_REG_GHWPARAMS4              0xc150U
#define DWC3_REG_GHWPARAMS5              0xc154U
#define DWC3_REG_GHWPARAMS6              0xc158U
#define DWC3_REG_GHWPARAMS7              0xc15cU
#define DWC3_REG_GUSB2PHYCFG0            0xc200U
#define DWC3_REG_GUSB3PIPECTL0           0xc2c0U
#define DWC3_REG_GEVNTADRLO(n)           (0xc400U + 0x10U * (n))
#define DWC3_REG_GEVNTADRHI(n)           (0xc404U + 0x10U * (n))
#define DWC3_REG_GEVNTSIZ(n)             (0xc408U + 0x10U * (n))
#define DWC3_REG_GEVNTCOUNT(n)           (0xc40cU + 0x10U * (n))
#define DWC3_REG_GHWPARAMS8              0xc600U
#define DWC3_REG_DCFG                    0xc700U
#define DWC3_REG_DCTL                    0xc704U
#define DWC3_REG_DEVTEN                  0xc708U
#define DWC3_REG_DSTS                    0xc70cU
#define DWC3_REG_DALEPENA                0xc720U
#define DWC3_DCFG_DEVADDR_SHIFT          3U
#define DWC3_DCFG_DEVADDR_MASK           (0x7fU << DWC3_DCFG_DEVADDR_SHIFT)
#define DWC3_REG_DEPCMD(n)               (0xc80cU + 0x10U * (n))

#define DWC3_GSNPSID_DWC3_PREFIX         0x5533U
#define DWC3_GSNPSID_DWC31_PREFIX        0x3331U
#define DWC3_GSNPSID_DWC32_PREFIX        0x3332U

#define DWC3_GCTL_DSBLCLKGTNG            (1U << 0)
#define DWC3_GCTL_PRTCAP_SHIFT           12U
#define DWC3_GCTL_PRTCAP_MASK            0x3U
#define DWC3_GCTL_PRTCAP_HOST            1U
#define DWC3_GCTL_PRTCAP_DEVICE          2U
#define DWC3_GCTL_PRTCAP_OTG             3U
#define DWC3_GCTL_PWRDNSCALE_SHIFT       19U
#define DWC3_GCTL_PWRDNSCALE_MASK        0x1fffU

#define DWC3_GUSB2PHYCFG_SUSPHY          (1U << 6)
#define DWC3_GUSB2PHYCFG_ENBLSLPM        (1U << 8)
#define DWC3_GUSB3PIPECTL_SUSPHY         (1U << 17)
#define DWC3_GEVNTSIZ_INTMASK            (1U << 31)
#define DWC3_GEVNTCOUNT_MASK             0xfffcU

#define DWC3_DCFG_SPEED_MASK             0x7U
#define DWC3_DCFG_SPEED_HS               0U
#define DWC3_DCFG_NUMP_SHIFT             17U
#define DWC3_DCFG_NUMP_MASK              0x1fU
#define DWC3_DCFG_LPMCAP                 (1U << 22)

#define ANNIBALE_XDCI_MAX_SPEED_HS       2U /* IOUSBDeviceSpeed: 1=FS, 2=HS, 3=SS, 4=SSP */

#define DWC3_DCTL_CSFTRST                (1U << 30)
#define DWC3_DCTL_RUN_STOP               (1U << 31)
#define DWC3_DSTS_CONNECTSPD_MASK        0x7U
#define DWC3_DSTS_USBLNKST_SHIFT         18U
#define DWC3_DSTS_USBLNKST_MASK          0xfU
#define DWC3_DSTS_USBLNKST_RX_DET        4U
#define DWC3_DSTS_DEVCTRLHLT             (1U << 22)

#define DWC3_MAX_EVENT_RINGS             4U

/* 23G90 AppleUSBXDCI ABI coordinates (docs/analysis/2026-12-01-rca-s8-native-usb.md §5). */
#define ANNIBALE_XDCI_CONTROLLER_SIZE    0x430U
#define ANNIBALE_XDCI_INSTANCE_SIZE      0x2638U
#define ANNIBALE_XDCI_VTABLE_SLOTS       280U
#define ANNIBALE_XDCI_OFF_REG_MAP        0x430U
#define ANNIBALE_XDCI_OFF_REG_VA         0x438U
#define ANNIBALE_XDCI_OFF_PERIODIC_CNT   0x574U
#define ANNIBALE_XDCI_OFF_U2PHY_SUSPEND  0x25ddU
#define ANNIBALE_XDCI_OFF_PARAMS         0x2610U
#define ANNIBALE_XDCI_SLOT_ACCESSORY     179U
#define ANNIBALE_XDCI_SLOT_DEF_POWER     227U
#define ANNIBALE_XDCI_SLOT_CONNECTED     267U
#define ANNIBALE_XDCI_SLOT_POWER_ON      268U
#define ANNIBALE_XDCI_SLOT_POWER_OFF     269U
#define ANNIBALE_XDCI_SLOT_INIT_PARAMS   270U
#define ANNIBALE_XDCI_SLOT_CTRL_RESET    275U
#define ANNIBALE_XDCI_SLOT_PERIODIC_ACT  276U
#define ANNIBALE_XDCI_SLOT_PERIODIC_BW   277U
#define ANNIBALE_XDCI_SLOT_SYS_PM        278U

/* K90 device-mode eUSB2 repeater parameter override table (annibale.dts.gz:12492). */
struct annibale_usb_rptr_override {
	uint8_t val;
	uint8_t reg;
};

static inline size_t
annibale_usb_rptr_device_overrides(const struct annibale_usb_rptr_override **out)
{
	static const struct annibale_usb_rptr_override k_overrides[12] = {
		{ 0x00U, 0x50U }, { 0x0bU, 0x51U }, { 0x07U, 0x52U }, { 0x07U, 0x53U },
		{ 0x00U, 0x54U }, { 0x03U, 0x55U }, { 0x03U, 0x56U }, { 0x03U, 0x57U },
		{ 0x02U, 0x58U }, { 0x03U, 0x59U }, { 0x01U, 0x5aU }, { 0x02U, 0x5bU },
	};
	if (out != NULL) {
		*out = k_overrides;
	}
	return 12U;
}

/* ------------------------------------------------------------------------ */
/* Read-only DWC3 hardware snapshot & R1 stop-pair validator                */
/* ------------------------------------------------------------------------ */

struct annibale_dwc3_ring_raw {
	uint32_t adr_lo;
	uint32_t adr_hi;
	uint32_t siz;
	uint32_t count;
};

struct annibale_dwc3_raw {
	uint64_t tick;
	uint32_t tcsr_dyn;
	uint32_t qscratch_hsphy_ctrl;
	uint32_t eud_enable;
	uint32_t eud_detect;
	uint32_t gsnpsid;
	uint32_t gctl;
	uint32_t ghwparams[9];    /* 0..8 */
	uint32_t gusb2phycfg0;
	uint32_t dcfg;
	uint32_t dctl;
	uint32_t devten;
	uint32_t dsts;
	uint32_t dalepena;
	uint32_t ring_count;      /* 1..DWC3_MAX_EVENT_RINGS */
	struct annibale_dwc3_ring_raw rings[DWC3_MAX_EVENT_RINGS];
};

enum annibale_dwc3_err {
	DWC3_OK                  = 0,
	DWC3_ERR_NULL            = 1,
	DWC3_ERR_TCSR_DISABLED   = 2,
	DWC3_ERR_BAD_GSNPSID     = 3,
	DWC3_ERR_UNREADABLE_REG  = 4,
	DWC3_ERR_BAD_RING_COUNT  = 5,
	DWC3_ERR_BAD_RXFIFO_CALC = 6,
	DWC3_ERR_NON_MONOTONIC   = 7,
	DWC3_ERR_GSNPSID_CHANGED = 8,
	DWC3_ERR_NOT_RUNNING     = 9,
	DWC3_ERR_NOT_HALTED      = 10,
	DWC3_ERR_RING_UNMASKED   = 11,
	DWC3_ERR_RING_UNSTABLE   = 12,
};

struct annibale_dwc3_decoded {
	uint16_t ip_prefix;       /* 0x5533, 0x3331, or 0x3332 */
	uint16_t ip_rev;
	uint32_t prtcap;          /* GCTL[13:12] */
	uint32_t pwrdn_scale;     /* GCTL[31:19] -> XDCI param[1] */
	uint32_t num_intrs;       /* GHWPARAMS1[20:15] */
	uint32_t num_eps;         /* GHWPARAMS3[17:12] */
	uint32_t ram_width_bits;  /* GHWPARAMS0[15:8] (+ DWC32 GHWPARAMS6[9:8]) */
	uint32_t rxfifo_depth;    /* GHWPARAMS7[31:16] */
	uint64_t rxfifo_bytes;    /* depth * width / 8 */
	uint32_t rx_nump;         /* min(16, (rxfifo_bytes - 40) / 1024) -> XDCI param[2] */
	uint32_t dcfg_speed;
	uint32_t dsts_speed;
	uint32_t link_state;
	bool     run_stop;
	bool     csftrst;
	bool     devctrlhlt;
	bool     u2_susphy;
	bool     vbus_valid;
	bool     eud_active;
	uint64_t ring0_addr;
	uint32_t ring0_size;
	bool     ring0_masked;
	uint32_t ring0_pending;
};

static inline bool
annibale_dwc3_gsnpsid_valid(uint32_t gsnpsid)
{
	if (gsnpsid == 0U || gsnpsid == 0xffffffffU) {
		return false;
	}
	uint16_t prefix = (uint16_t)(gsnpsid >> 16);
	return prefix == DWC3_GSNPSID_DWC3_PREFIX ||
	       prefix == DWC3_GSNPSID_DWC31_PREFIX ||
	       prefix == DWC3_GSNPSID_DWC32_PREFIX;
}

/*
 * Decode and validate a read-only DWC3 snapshot.
 * Computes Xiaomi gadget.c:2832 RX FIFO byte budget and NUMP (param[2]) with
 * 64-bit arithmetic, rejecting < 40 bytes or zero NUMP (design doc §6.2 #6).
 */
static inline int
annibale_dwc3_decode_snapshot(const struct annibale_dwc3_raw *raw,
    struct annibale_dwc3_decoded *out, bool require_tcsr)
{
	if (raw == NULL || out == NULL) {
		return DWC3_ERR_NULL;
	}
	if (require_tcsr && raw->tcsr_dyn != ANNIBALE_USB_TCSR_DYN_EXPECTED) {
		return DWC3_ERR_TCSR_DISABLED;
	}
	if (!annibale_dwc3_gsnpsid_valid(raw->gsnpsid)) {
		return DWC3_ERR_BAD_GSNPSID;
	}
	if (raw->gctl == 0xffffffffU || raw->dcfg == 0xffffffffU ||
	    raw->dctl == 0xffffffffU || raw->dsts == 0xffffffffU ||
	    raw->gusb2phycfg0 == 0xffffffffU) {
		return DWC3_ERR_UNREADABLE_REG;
	}
	if (raw->ring_count == 0U || raw->ring_count > DWC3_MAX_EVENT_RINGS) {
		return DWC3_ERR_BAD_RING_COUNT;
	}
	for (uint32_t i = 0; i < raw->ring_count; i++) {
		if (raw->rings[i].adr_lo == 0xffffffffU || raw->rings[i].adr_hi == 0xffffffffU ||
		    raw->rings[i].siz == 0xffffffffU || raw->rings[i].count == 0xffffffffU) {
			return DWC3_ERR_UNREADABLE_REG;
		}
	}

	uint16_t prefix = (uint16_t)(raw->gsnpsid >> 16);
	uint32_t width = (raw->ghwparams[0] >> 8) & 0xffU;
	if (prefix == DWC3_GSNPSID_DWC32_PREFIX) {
		width |= (raw->ghwparams[6] & 0x300U);
	}
	uint32_t depth = (raw->ghwparams[7] >> 16) & 0xffffU;
	uint64_t fifo_bytes = ((uint64_t)depth * (uint64_t)width) / 8ULL;
	uint32_t nump = 0U;
	if (width != 0U && depth != 0U) {
		if (fifo_bytes < 40ULL) {
			return DWC3_ERR_BAD_RXFIFO_CALC;
		}
		uint64_t calc = (fifo_bytes - 40ULL) / 1024ULL;
		if (calc == 0ULL) {
			return DWC3_ERR_BAD_RXFIFO_CALC;
		}
		nump = calc > 16ULL ? 16U : (uint32_t)calc;
	}

	out->ip_prefix = prefix;
	out->ip_rev = (uint16_t)(raw->gsnpsid & 0xffffU);
	out->prtcap = (raw->gctl >> DWC3_GCTL_PRTCAP_SHIFT) & DWC3_GCTL_PRTCAP_MASK;
	out->pwrdn_scale = (raw->gctl >> DWC3_GCTL_PWRDNSCALE_SHIFT) & DWC3_GCTL_PWRDNSCALE_MASK;
	out->num_intrs = (raw->ghwparams[1] >> 15) & 0x3fU;
	out->num_eps = (raw->ghwparams[3] >> 12) & 0x3fU;
	out->ram_width_bits = width;
	out->rxfifo_depth = depth;
	out->rxfifo_bytes = fifo_bytes;
	out->rx_nump = nump;
	out->dcfg_speed = raw->dcfg & DWC3_DCFG_SPEED_MASK;
	out->dsts_speed = raw->dsts & DWC3_DSTS_CONNECTSPD_MASK;
	out->link_state = (raw->dsts >> DWC3_DSTS_USBLNKST_SHIFT) & DWC3_DSTS_USBLNKST_MASK;
	out->run_stop = (raw->dctl & DWC3_DCTL_RUN_STOP) != 0U;
	out->csftrst = (raw->dctl & DWC3_DCTL_CSFTRST) != 0U;
	out->devctrlhlt = (raw->dsts & DWC3_DSTS_DEVCTRLHLT) != 0U;
	out->u2_susphy = (raw->gusb2phycfg0 & DWC3_GUSB2PHYCFG_SUSPHY) != 0U;
	out->vbus_valid = (raw->qscratch_hsphy_ctrl & ANNIBALE_USB_UTMI_OTG_VBUS_VALID) != 0U;
	out->eud_active = (raw->eud_enable & 1U) != 0U && (raw->eud_detect & 1U) != 0U;
	out->ring0_addr = ((uint64_t)raw->rings[0].adr_hi << 32) | (uint64_t)raw->rings[0].adr_lo;
	out->ring0_size = raw->rings[0].siz & 0xffffU;
	out->ring0_masked = (raw->rings[0].siz & DWC3_GEVNTSIZ_INTMASK) != 0U;
	out->ring0_pending = raw->rings[0].count & DWC3_GEVNTCOUNT_MASK;
	return DWC3_OK;
}

/*
 * Validate an R1 stop-test capture (1 baseline + 2 post-halt samples) against the
 * exact criteria of design doc §5.4 and tools/s8-usb-stop-report.py.
 */
static inline int
annibale_dwc3_validate_stop_pair(const struct annibale_dwc3_raw *before,
    const struct annibale_dwc3_raw *after0, const struct annibale_dwc3_raw *after1)
{
	struct annibale_dwc3_decoded b, a0, a1;
	int rc;

	if (before == NULL || after0 == NULL || after1 == NULL) {
		return DWC3_ERR_NULL;
	}
	if ((rc = annibale_dwc3_decode_snapshot(before, &b, false)) != DWC3_OK) {
		return rc;
	}
	if ((rc = annibale_dwc3_decode_snapshot(after0, &a0, false)) != DWC3_OK) {
		return rc;
	}
	if ((rc = annibale_dwc3_decode_snapshot(after1, &a1, false)) != DWC3_OK) {
		return rc;
	}
	if (!(before->tick < after0->tick && after0->tick < after1->tick)) {
		return DWC3_ERR_NON_MONOTONIC;
	}
	if (after0->gsnpsid != before->gsnpsid || after1->gsnpsid != before->gsnpsid) {
		return DWC3_ERR_GSNPSID_CHANGED;
	}
	if (!b.run_stop || b.devctrlhlt) {
		return DWC3_ERR_NOT_RUNNING;
	}
	if (a0.run_stop || !a0.devctrlhlt || a1.run_stop || !a1.devctrlhlt) {
		return DWC3_ERR_NOT_HALTED;
	}
	uint32_t rings = after0->ring_count;
	if (after1->ring_count != rings) {
		return DWC3_ERR_RING_UNSTABLE;
	}
	for (uint32_t i = 0; i < rings; i++) {
		bool active_ring = (i == 0U) ||
		    (after0->rings[i].siz & 0xffffU) != 0U ||
		    (after1->rings[i].siz & 0xffffU) != 0U;
		if (!active_ring) {
			continue;
		}
		if ((after0->rings[i].siz & DWC3_GEVNTSIZ_INTMASK) == 0U ||
		    (after1->rings[i].siz & DWC3_GEVNTSIZ_INTMASK) == 0U) {
			return DWC3_ERR_RING_UNMASKED;
		}
		if (after0->rings[i].adr_lo != after1->rings[i].adr_lo ||
		    after0->rings[i].adr_hi != after1->rings[i].adr_hi ||
		    after0->rings[i].siz != after1->rings[i].siz ||
		    (after0->rings[i].count & DWC3_GEVNTCOUNT_MASK) !=
		    (after1->rings[i].count & DWC3_GEVNTCOUNT_MASK)) {
			return DWC3_ERR_RING_UNSTABLE;
		}
	}
	return DWC3_OK;
}

/* ------------------------------------------------------------------------ */
/* Read-only Apps SMMU SID 0x40 audit (design doc §6.3)                     */
/* ------------------------------------------------------------------------ */

#define ANNIBALE_SMMU_MAX_SLOTS          128U
#define ANNIBALE_SMMU_MAX_BANKS          128U
#define ANNIBALE_SMMU_SMR_VALID          (1U << 31)
#define ANNIBALE_SMMU_S2CR_TYPE_MASK     (3U << 16)
#define ANNIBALE_SMMU_S2CR_TYPE_TRANS    (0U << 16)

enum annibale_smmu_audit_err {
	SMMU_AUDIT_OK               = 0,
	SMMU_AUDIT_ERR_NULL         = 1,
	SMMU_AUDIT_ERR_BUS_FAULT    = 2,
	SMMU_AUDIT_ERR_BAD_GEOMETRY = 3,
	SMMU_AUDIT_ERR_MULTI_HIT    = 4,
	SMMU_AUDIT_ERR_WIDE_MASK    = 5,
	SMMU_AUDIT_ERR_NO_FREE_SLOT = 6,
	SMMU_AUDIT_ERR_NO_FREE_BANK = 7,
};

struct annibale_smmu_snapshot {
	uint32_t idr0;
	uint32_t idr1;
	uint32_t smr[ANNIBALE_SMMU_MAX_SLOTS];
	uint32_t s2cr[ANNIBALE_SMMU_MAX_SLOTS];
	uint32_t cbar[ANNIBALE_SMMU_MAX_BANKS];
	uint32_t cba2r[ANNIBALE_SMMU_MAX_BANKS];
	bool     bank_reserved[ANNIBALE_SMMU_MAX_BANKS]; /* camera retained, LPASS shared, etc. */
};

struct annibale_smmu_audit {
	uint32_t slot_count;
	uint32_t bank_count;
	uint32_t page_size;
	uint32_t matched_slot;     /* UINT32_MAX if no existing SID 0x40 route */
	uint32_t matched_smr;
	uint32_t matched_s2cr;
	uint32_t first_free_slot;  /* UINT32_MAX if none */
	uint32_t first_free_bank;  /* UINT32_MAX if none */
	uint32_t free_bank_count;
	bool     existing_route;
};

/*
 * Audit Apps SMMU tables for USB SID 0x40 without modifying any register.
 * Enforces every rule of design doc §6.3:
 *  - rejects 0xffffffff bus faults in IDR/SMR/S2CR/CBAR/CBA2R;
 *  - marks every TYPE_TRANS S2CR bank occupied even when its SMR is invalid;
 *  - rejects multiple matching SMRs or a wide mask covering SID 0x40;
 *  - excludes reserved banks (camera retained, LPASS bypass bank, non-zero CBAR/CBA2R).
 */
static inline int
annibale_dwc3_smmu_audit_sid40(const struct annibale_smmu_snapshot *snap,
    uint16_t target_sid, struct annibale_smmu_audit *out)
{
	if (snap == NULL || out == NULL) {
		return SMMU_AUDIT_ERR_NULL;
	}
	if (snap->idr0 == 0xffffffffU || snap->idr1 == 0xffffffffU) {
		return SMMU_AUDIT_ERR_BUS_FAULT;
	}
	uint32_t slots = snap->idr0 & 0xffU;
	uint32_t banks = snap->idr1 & 0xffU;
	uint32_t first_s1 = (snap->idr1 >> 16) & 0xffU;
	if (slots == 0U || slots > ANNIBALE_SMMU_MAX_SLOTS ||
	    banks == 0U || banks > ANNIBALE_SMMU_MAX_BANKS ||
	    first_s1 >= banks) {
		return SMMU_AUDIT_ERR_BAD_GEOMETRY;
	}

	bool bank_busy[ANNIBALE_SMMU_MAX_BANKS];
	for (uint32_t b = 0; b < banks; b++) {
		bank_busy[b] = snap->bank_reserved[b];
	}

	out->slot_count = slots;
	out->bank_count = banks;
	out->page_size = (snap->idr1 & (1U << 31)) != 0U ? 0x10000U : 0x1000U;
	out->matched_slot = UINT32_MAX;
	out->matched_smr = 0U;
	out->matched_s2cr = 0U;
	out->first_free_slot = UINT32_MAX;
	out->first_free_bank = UINT32_MAX;
	out->free_bank_count = 0U;
	out->existing_route = false;

	uint32_t hits = 0U;
	for (uint32_t i = 0; i < slots; i++) {
		uint32_t smr = snap->smr[i];
		uint32_t s2cr = snap->s2cr[i];
		if (smr == 0xffffffffU || s2cr == 0xffffffffU) {
			return SMMU_AUDIT_ERR_BUS_FAULT;
		}
		if ((smr & ANNIBALE_SMMU_SMR_VALID) == 0U) {
			if (out->first_free_slot == UINT32_MAX) {
				out->first_free_slot = i;
			}
			/*
			 * On SM8750 Gunyah SMMUs, unused (SMR_VALID == 0) slots can hold a
			 * placeholder TYPE_TRANS S2CR with cb >= banks (e.g. 0x03000018).
			 * Conservatively mark in-range banks busy, and ignore out-of-range
			 * Gunyah placeholders on invalid slots.
			 */
			if ((s2cr & ANNIBALE_SMMU_S2CR_TYPE_MASK) == ANNIBALE_SMMU_S2CR_TYPE_TRANS) {
				uint32_t cb = s2cr & 0xffU;
				if (cb < banks) {
					bank_busy[cb] = true;
				}
			}
			continue;
		}
		if ((s2cr & ANNIBALE_SMMU_S2CR_TYPE_MASK) == ANNIBALE_SMMU_S2CR_TYPE_TRANS) {
			uint32_t cb = s2cr & 0xffU;
			if (cb >= banks) {
				return SMMU_AUDIT_ERR_BAD_GEOMETRY;
			}
			bank_busy[cb] = true;
		}
		uint32_t mask = (smr >> 16) & 0x7fffU;
		if ((((smr ^ (uint32_t)target_sid) & 0xffffU) & ~mask) == 0U) {
			if (mask != 0U) {
				return SMMU_AUDIT_ERR_WIDE_MASK;
			}
			hits++;
			if (hits > 1U) {
				return SMMU_AUDIT_ERR_MULTI_HIT;
			}
			out->existing_route = true;
			out->matched_slot = i;
			out->matched_smr = smr;
			out->matched_s2cr = s2cr;
		}
	}

	/* Reserve highest bank (LPASS shared bypass convention in annibale_audio_smmu.inc). */
	bank_busy[banks - 1U] = true;

	for (uint32_t b = first_s1; b < banks; b++) {
		if (snap->cbar[b] == 0xffffffffU || snap->cba2r[b] == 0xffffffffU) {
			return SMMU_AUDIT_ERR_BUS_FAULT;
		}
		if (bank_busy[b] || snap->cbar[b] != 0U || snap->cba2r[b] != 0U) {
			continue;
		}
		if (out->first_free_bank == UINT32_MAX) {
			out->first_free_bank = b;
		}
		out->free_bank_count++;
	}

	if (!out->existing_route && out->first_free_slot == UINT32_MAX) {
		return SMMU_AUDIT_ERR_NO_FREE_SLOT;
	}
	if (out->first_free_bank == UINT32_MAX) {
		return SMMU_AUDIT_ERR_NO_FREE_BANK;
	}
	return SMMU_AUDIT_OK;
}

/* ------------------------------------------------------------------------ */
/* PMIC GLINK UCSI (owner 32779) wire decoder (design doc §6.1)             */
/* ------------------------------------------------------------------------ */

#define PMIC_GLINK_OWNER_BATTMGR         32778U
#define PMIC_GLINK_OWNER_UCSI            32779U
#define PMIC_GLINK_TYPE_REQ_RESP         1U
#define PMIC_GLINK_TYPE_NOTIFY           2U

#define UCSI_GLINK_OP_READ               0x11U
#define UCSI_GLINK_OP_WRITE              0x12U
#define UCSI_GLINK_OP_NOTIFY             0x13U

#define UCSI_GLINK_HDR_SIZE              12U
#define UCSI_GLINK_BUF_SIZE              48U
#define UCSI_GLINK_READ_RSP_SIZE         64U   /* 12 hdr + 48 buf + 4 ret_code */
#define UCSI_GLINK_WRITE_REQ_SIZE        64U   /* 12 hdr + 48 buf + 4 reserved */
#define UCSI_GLINK_WRITE_RSP_SIZE        16U   /* 12 hdr + 4 ret_code */
#define UCSI_GLINK_NOTIFY_SIZE           24U   /* 12 hdr + 4 notif + 4 receiver + 4 reserved */

#define UCSI_CCI_CONNECTOR(cci)          (((cci) >> 1) & 0x7fU)
#define UCSI_CCI_LENGTH(cci)             (((cci) >> 8) & 0xffU)
#define UCSI_CCI_NOT_SUPPORTED           (1U << 25)
#define UCSI_CCI_CANCEL_COMPLETE         (1U << 26)
#define UCSI_CCI_RESET_COMPLETE          (1U << 27)
#define UCSI_CCI_BUSY                    (1U << 28)
#define UCSI_CCI_ACK_COMPLETE            (1U << 29)
#define UCSI_CCI_ERROR                   (1U << 30)
#define UCSI_CCI_CMD_COMPLETE            (1U << 31)

#define UCSI_CMD_PPM_RESET               0x01ULL
#define UCSI_CMD_ACK_CC_CI               0x04ULL
#define UCSI_CMD_SET_NOTIF_ENABLE        0x05ULL
#define UCSI_CMD_GET_CAPABILITY          0x06ULL
#define UCSI_CMD_GET_CONNECTOR_STATUS    0x12ULL

#define UCSI_CONN_CHANGE_CONNECT         (1U << 14)
#define UCSI_CONN_FLAGS_CONNECTED        (1U << 3)
#define UCSI_CONN_FLAGS_PWR_DIR_SRC      (1U << 4)
#define UCSI_CONN_FLAGS_PARTNER_USB      (1U << 5)
#define UCSI_CONN_PARTNER_TYPE_SHIFT     13U
#define UCSI_CONN_PARTNER_TYPE_MASK      0x7U

enum annibale_ucsi_partner_type {
	UCSI_PARTNER_NONE               = 0,
	UCSI_PARTNER_DFP                = 1,   /* upstream USB host -> Device mode allowed */
	UCSI_PARTNER_UFP                = 2,   /* downstream peripheral / digital UAC dongle */
	UCSI_PARTNER_POWERED_CABLE_NO   = 3,
	UCSI_PARTNER_POWERED_CABLE_UFP  = 4,
	UCSI_PARTNER_DEBUG_ACCESSORY    = 5,
	UCSI_PARTNER_AUDIO_ACCESSORY    = 6,   /* passive analog Type-C headset (Ra/Ra) */
};

enum annibale_ucsi_err {
	UCSI_OK                 = 0,
	UCSI_ERR_NULL           = 1,
	UCSI_ERR_WRONG_OWNER    = 2,
	UCSI_ERR_BAD_OPCODE     = 3,
	UCSI_ERR_BAD_LENGTH     = 4,
	UCSI_ERR_REMOTE_STATUS  = 5,
	UCSI_ERR_SHORT_MESSAGE  = 6,
};

struct annibale_ucsi_packet {
	uint32_t owner;
	uint32_t type;
	uint32_t opcode;
	uint32_t ret_code;        /* READ_RSP / WRITE_RSP */
	uint32_t notification;    /* NOTIFY */
	uint32_t receiver;        /* NOTIFY */
	uint16_t ucsi_version;    /* READ_RSP buf[0..1] */
	uint32_t cci;             /* READ_RSP buf[4..7] */
	uint8_t  message_in[32];  /* READ_RSP buf[16..47] */
	bool     has_buf;
};

struct annibale_ucsi_conn_status {
	uint16_t change;
	uint16_t flags;
	bool     connected;
	bool     power_source;
	bool     usb_partner;
	uint8_t  partner_type;    /* enum annibale_ucsi_partner_type */
	bool     allow_device_mode;
	bool     is_digital_host_candidate;
	bool     is_analog_audio_accessory;
};

static inline uint16_t
annibale_usb_le16(const uint8_t *p)
{
	return (uint16_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8));
}

static inline uint32_t
annibale_usb_le32(const uint8_t *p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
	       ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline int
annibale_ucsi_glink_decode(const uint8_t *raw, size_t len, struct annibale_ucsi_packet *out)
{
	if (raw == NULL || out == NULL) {
		return UCSI_ERR_NULL;
	}
	if (len < UCSI_GLINK_HDR_SIZE) {
		return UCSI_ERR_BAD_LENGTH;
	}
	uint32_t owner = annibale_usb_le32(raw + 0U);
	uint32_t type = annibale_usb_le32(raw + 4U);
	uint32_t opcode = annibale_usb_le32(raw + 8U);
	if (owner != PMIC_GLINK_OWNER_UCSI) {
		return UCSI_ERR_WRONG_OWNER;
	}
	out->owner = owner;
	out->type = type;
	out->opcode = opcode;
	out->ret_code = 0U;
	out->notification = 0U;
	out->receiver = 0U;
	out->ucsi_version = 0U;
	out->cci = 0U;
	out->has_buf = false;

	if (opcode == UCSI_GLINK_OP_READ) {
		if (len != UCSI_GLINK_READ_RSP_SIZE) {
			return UCSI_ERR_BAD_LENGTH;
		}
		out->ret_code = annibale_usb_le32(raw + UCSI_GLINK_HDR_SIZE + UCSI_GLINK_BUF_SIZE);
		if (out->ret_code != 0U) {
			return UCSI_ERR_REMOTE_STATUS;
		}
		const uint8_t *buf = raw + UCSI_GLINK_HDR_SIZE;
		out->ucsi_version = annibale_usb_le16(buf + 0U);
		out->cci = annibale_usb_le32(buf + 4U);
		for (size_t i = 0; i < sizeof(out->message_in); i++) {
			out->message_in[i] = buf[16U + i];
		}
		out->has_buf = true;
		return UCSI_OK;
	}
	if (opcode == UCSI_GLINK_OP_WRITE) {
		if (len != UCSI_GLINK_WRITE_RSP_SIZE) {
			return UCSI_ERR_BAD_LENGTH;
		}
		out->ret_code = annibale_usb_le32(raw + UCSI_GLINK_HDR_SIZE);
		return out->ret_code == 0U ? UCSI_OK : UCSI_ERR_REMOTE_STATUS;
	}
	if (opcode == UCSI_GLINK_OP_NOTIFY) {
		if (len != UCSI_GLINK_NOTIFY_SIZE) {
			return UCSI_ERR_BAD_LENGTH;
		}
		out->notification = annibale_usb_le32(raw + 12U);
		out->receiver = annibale_usb_le32(raw + 16U);
		return UCSI_OK;
	}
	return UCSI_ERR_BAD_OPCODE;
}

/*
 * Parse GET_CONNECTOR_STATUS payload from a decoded UCSI READ response (design doc §6.1 #2).
 * Only a connected USB DFP partner (partner_type == 1 && usb_partner) authorizes Device mode.
 */
static inline int
annibale_ucsi_parse_connector_status(const struct annibale_ucsi_packet *pkt,
    struct annibale_ucsi_conn_status *out)
{
	if (pkt == NULL || out == NULL) {
		return UCSI_ERR_NULL;
	}
	if (!pkt->has_buf) {
		return UCSI_ERR_SHORT_MESSAGE;
	}
	uint32_t data_len = UCSI_CCI_LENGTH(pkt->cci);
	if (data_len < 4U || data_len > sizeof(pkt->message_in)) {
		return UCSI_ERR_SHORT_MESSAGE;
	}
	uint16_t change = annibale_usb_le16(pkt->message_in + 0U);
	uint16_t flags = annibale_usb_le16(pkt->message_in + 2U);
	bool connected = (flags & UCSI_CONN_FLAGS_CONNECTED) != 0U;
	bool pwr_src = (flags & UCSI_CONN_FLAGS_PWR_DIR_SRC) != 0U;
	bool usb_partner = (flags & UCSI_CONN_FLAGS_PARTNER_USB) != 0U;
	uint8_t ptype = (uint8_t)((flags >> UCSI_CONN_PARTNER_TYPE_SHIFT) & UCSI_CONN_PARTNER_TYPE_MASK);

	out->change = change;
	out->flags = flags;
	out->connected = connected;
	out->power_source = pwr_src;
	out->usb_partner = usb_partner;
	out->partner_type = ptype;
	out->allow_device_mode = connected && usb_partner && (ptype == UCSI_PARTNER_DFP);
	out->is_digital_host_candidate = connected &&
	    (ptype == UCSI_PARTNER_UFP || ptype == UCSI_PARTNER_POWERED_CABLE_UFP);
	out->is_analog_audio_accessory = connected && (ptype == UCSI_PARTNER_AUDIO_ACCESSORY);
	return UCSI_OK;
}

#ifdef __cplusplus
}
#endif

#endif /* _ANNIBALE_USB_DWC3_HW_H_ */
