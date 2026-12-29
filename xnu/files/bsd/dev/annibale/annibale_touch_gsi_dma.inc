/*
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * QUPv3 wrap 1 SE2 (qup1_se2, spi@a88000, SEID=2) 20 MHz single-burst full-duplex
 * GSI/GPI DMA engine, /dev/annibale-thp 20-slot ring, 125 Hz stationary keepalive,
 * and Wave-70 lock-transition / dark-palm edge guard for REDMI K90 (annibale, SM8750).
 *
 * Ported from ref-nx789j hakios_nx789j_touch.c onto K90's exact SE2/TLMM/SMMU layout.
 */
#ifndef _ANNIBALE_TOUCH_GSI_DMA_INC_
#define _ANNIBALE_TOUCH_GSI_DMA_INC_

#include <stdbool.h>
#include <stdint.h>
#ifdef HOST_TOUCH_TEST
#include <string.h>
#endif

/* ---- Pure Stage-C SE2 GSI DMA, THP ring, and Wave-70 lock-guard helpers (host-testable, FP_ARITH=0) ---- */
#define ANNIBALE_THP_RING_SLOTS         20u
#define ANNIBALE_THP_SLOT_BYTES         0x2800u
#define ANNIBALE_THP_SLOT_HDR_BYTES     12u
#define ANNIBALE_THP_SLOT_MAX_PAYLOAD   (ANNIBALE_THP_SLOT_BYTES - ANNIBALE_THP_SLOT_HDR_BYTES)
#define ANNIBALE_THP_SPI_MIN_HZ         100000u
#define ANNIBALE_THP_SPI_MAX_HZ         20000000u
#define ANNIBALE_THP_KEEPALIVE_US       8000u   /* 125 Hz stationary-hold HID keepalive */
#define ANNIBALE_THP_MAX_SPI_LEN        0x2000u
#define ANNIBALE_THP_TYPE_FRAME         1u
#define ANNIBALE_THP_TYPE_EVENT         2u

#define ANNIBALE_GSI_TRE_BYTES          16u
#define ANNIBALE_GSI_CH_ELEMS           64u
#define ANNIBALE_GSI_EV_ELEMS           128u
#define ANNIBALE_GSI_EV_BYTES           (ANNIBALE_GSI_EV_ELEMS * ANNIBALE_GSI_TRE_BYTES) /* 2048 B */
#define ANNIBALE_GSI_TX_BYTES           (ANNIBALE_GSI_CH_ELEMS * ANNIBALE_GSI_TRE_BYTES) /* 1024 B */
#define ANNIBALE_GSI_RX_BYTES           (ANNIBALE_GSI_CH_ELEMS * ANNIBALE_GSI_TRE_BYTES) /* 1024 B */
#define ANNIBALE_GSI_TRE_TYPE_DMA       0x10u
#define ANNIBALE_GSI_TRE_TYPE_GO        0x20u
#define ANNIBALE_GSI_TRE_TYPE_CONFIG0   0x22u
#define ANNIBALE_GSI_TRE_CHAIN          (1u << 0)
#define ANNIBALE_GSI_TRE_IEOB           (1u << 8)
#define ANNIBALE_GSI_TRE_IEOT           (1u << 9)
#define ANNIBALE_GSI_TRE_LINK           (1u << 11)
#define ANNIBALE_GSI_TRE_TYPE_SHIFT     16u
#define ANNIBALE_GSI_SPI_CMD_DUPLEX     3u

/* Wave-70 constants (FP_ARITH=0, normalized 0..65535 coordinates) */
#define ANNIBALE_WAVE70_FADE_US         650000ULL /* 650 ms fade suppression after power-lock */
#define ANNIBALE_WAVE70_DARK_PALM_US    300000ULL /* 300 ms cap on dark palm sleep deferral */
#define ANNIBALE_WAVE70_EDGE_LOW        3277u     /* < 5% of 65535 */
#define ANNIBALE_WAVE70_EDGE_HIGH       62258u    /* > 95% of 65535 */

static inline bool
annibale_spi_pick_clock(const uint32_t dfs_hz[8], const uint8_t dfs_parent[8], bool dfs_en,
    bool gpll0_locked, uint32_t req_hz, uint32_t *out_sel, uint32_t *out_div,
    uint32_t *out_actual_hz)
{
	uint32_t best_sel = 0u, best_div = 1u, best_actual = 0u, best_src = 0xffffffffu;
	uint32_t limit = dfs_en ? 8u : 1u;

	if (req_hz < ANNIBALE_THP_SPI_MIN_HZ) {
		req_hz = ANNIBALE_THP_SPI_MIN_HZ;
	} else if (req_hz > ANNIBALE_THP_SPI_MAX_HZ) {
		req_hz = ANNIBALE_THP_SPI_MAX_HZ;
	}
	for (uint32_t l = 0u; l < limit; l++) {
		uint32_t src = dfs_hz[l];
		uint32_t div, actual;

		if (src < ANNIBALE_THP_SPI_MIN_HZ) {
			continue;
		}
		if (dfs_parent[l] != 0u && !gpll0_locked) {
			continue;
		}
		div = (src + req_hz - 1u) / req_hz;
		if (div == 0u) {
			div = 1u;
		}
		if (div > 4095u) {
			continue;
		}
		actual = src / div;
		if (actual > best_actual || (actual == best_actual && src < best_src)) {
			best_actual = actual;
			best_sel = l;
			best_div = div;
			best_src = src;
		}
	}
	if (best_actual == 0u) {
		return false;
	}
	if (out_sel != NULL) {
		*out_sel = best_sel;
	}
	if (out_div != NULL) {
		*out_div = best_div;
	}
	if (out_actual_hz != NULL) {
		*out_actual_hz = best_actual;
	}
	return true;
}

static inline void
annibale_gsi_build_spi_tres(uint32_t tx_tre[3][4], uint32_t rx_tre[4],
    uint32_t word_len, uint32_t clk_div, uint32_t clk_src, uint32_t cs,
    uint64_t tx_phys, uint64_t rx_phys, uint32_t len)
{
	/* CONFIG0: 8-bit word_len=(8-4), mode 0 (CPHA=0, CPOL=0), TX_PACK|RX_PACK, clk_div/src */
	tx_tre[0][0] = (word_len & 0x1fu) | (1u << 24) | (1u << 25);
	tx_tre[0][1] = 0u;
	tx_tre[0][2] = (clk_div & 0xfffu) | ((clk_src & 0xfu) << 16);
	tx_tre[0][3] = (ANNIBALE_GSI_TRE_TYPE_CONFIG0 << ANNIBALE_GSI_TRE_TYPE_SHIFT) | ANNIBALE_GSI_TRE_CHAIN;

	/* GO: full-duplex SPI, CHAIN -> TX DMA, LINK -> paired RX channel */
	tx_tre[1][0] = ((cs & 0x7u) << 8) | ANNIBALE_GSI_SPI_CMD_DUPLEX;
	tx_tre[1][1] = 0u;
	tx_tre[1][2] = 0u;
	tx_tre[1][3] = (ANNIBALE_GSI_TRE_TYPE_GO << ANNIBALE_GSI_TRE_TYPE_SHIFT) |
	    ANNIBALE_GSI_TRE_CHAIN | ANNIBALE_GSI_TRE_LINK;

	/* TX DMA: MEM_TO_DEV with IEOT completion event on ch0 */
	tx_tre[2][0] = (uint32_t)tx_phys;
	tx_tre[2][1] = (uint32_t)(tx_phys >> 32);
	tx_tre[2][2] = len & 0xffffffu;
	tx_tre[2][3] = (ANNIBALE_GSI_TRE_TYPE_DMA << ANNIBALE_GSI_TRE_TYPE_SHIFT) | ANNIBALE_GSI_TRE_IEOT;

	/* RX DMA: DEV_TO_MEM (no IEOT; hardware retires ch1 RING_RP on completion) */
	rx_tre[0] = (uint32_t)rx_phys;
	rx_tre[1] = (uint32_t)(rx_phys >> 32);
	rx_tre[2] = len & 0xffffffu;
	rx_tre[3] = (ANNIBALE_GSI_TRE_TYPE_DMA << ANNIBALE_GSI_TRE_TYPE_SHIFT);
}

static inline uint32_t
annibale_gsi_ev_hw_idx(uint32_t hw_rp_lsb, uint64_t ev_phys, uint32_t cur_ev_rp)
{
	uint32_t off = hw_rp_lsb - (uint32_t)ev_phys;

	if (off < ANNIBALE_GSI_EV_BYTES && (off & (ANNIBALE_GSI_TRE_BYTES - 1u)) == 0u) {
		return off / ANNIBALE_GSI_TRE_BYTES;
	}
	return cur_ev_rp;
}

static inline bool
annibale_thp_validate_frame_hdr(const uint8_t hdr[14], uint32_t *out_total_len)
{
	uint32_t sum = 0u;
	uint16_t expect, frame_bytes;

	for (uint32_t i = 0u; i < 12u; i++) {
		sum += hdr[i];
	}
	expect = (uint16_t)((uint16_t)hdr[12] | ((uint16_t)hdr[13] << 8));
	if ((uint16_t)sum != expect) {
		return false;
	}
	frame_bytes = (uint16_t)((uint16_t)hdr[6] | ((uint16_t)hdr[7] << 8));
	if (frame_bytes <= 14u || frame_bytes > ANNIBALE_THP_SLOT_MAX_PAYLOAD) {
		return false;
	}
	if (out_total_len != NULL) {
		*out_total_len = (uint32_t)frame_bytes;
	}
	return true;
}

struct annibale_thp_ring_state {
	uint32_t ridx;
	uint32_t widx;
	uint32_t seq;
	uint32_t frames;
	uint32_t drops;
	uint32_t slot_copy_len[ANNIBALE_THP_RING_SLOTS];
	uint64_t slot_ts_us[ANNIBALE_THP_RING_SLOTS];
};

static inline uint32_t
annibale_thp_ring_count(const struct annibale_thp_ring_state *st)
{
	return (st->widx + ANNIBALE_THP_RING_SLOTS - st->ridx) % ANNIBALE_THP_RING_SLOTS;
}

static inline bool
annibale_thp_ring_put(struct annibale_thp_ring_state *st, uint8_t *ring_buf, uint32_t type,
    const uint8_t *payload, uint32_t payload_len, uint64_t ts_us)
{
	uint32_t next_w, off, hdr_len, seq_val;
	uint8_t *slot;

	if (st == NULL || ring_buf == NULL || payload_len > ANNIBALE_THP_SLOT_MAX_PAYLOAD) {
		return false;
	}
	next_w = (st->widx + 1u) % ANNIBALE_THP_RING_SLOTS;
	if (next_w == st->ridx) {
		st->ridx = (st->ridx + 1u) % ANNIBALE_THP_RING_SLOTS;
		st->drops++;
	}
	off = st->widx * ANNIBALE_THP_SLOT_BYTES;
	slot = ring_buf + off;
	hdr_len = payload_len + 8u;
	seq_val = st->seq++;
	slot[0] = (uint8_t)(hdr_len & 0xffu);
	slot[1] = (uint8_t)((hdr_len >> 8) & 0xffu);
	slot[2] = (uint8_t)((hdr_len >> 16) & 0xffu);
	slot[3] = (uint8_t)((hdr_len >> 24) & 0xffu);
	slot[4] = (uint8_t)(seq_val & 0xffu);
	slot[5] = (uint8_t)((seq_val >> 8) & 0xffu);
	slot[6] = (uint8_t)((seq_val >> 16) & 0xffu);
	slot[7] = (uint8_t)((seq_val >> 24) & 0xffu);
	slot[8] = (uint8_t)(type & 0xffu);
	slot[9] = (uint8_t)((type >> 8) & 0xffu);
	slot[10] = (uint8_t)((type >> 16) & 0xffu);
	slot[11] = (uint8_t)((type >> 24) & 0xffu);
	if (payload_len > 0u && payload != NULL) {
		memcpy(slot + ANNIBALE_THP_SLOT_HDR_BYTES, payload, payload_len);
	}
	st->slot_copy_len[st->widx] = ANNIBALE_THP_SLOT_HDR_BYTES + payload_len;
	st->slot_ts_us[st->widx] = ts_us;
	st->widx = next_w;
	st->frames++;
	return true;
}

static inline void
annibale_thp_ring_advance(struct annibale_thp_ring_state *st)
{
	if (st != NULL && st->ridx != st->widx) {
		st->ridx = (st->ridx + 1u) % ANNIBALE_THP_RING_SLOTS;
	}
}

static inline bool
annibale_thp_keepalive_due(bool down, uint64_t now_us, uint64_t last_post_us, uint32_t interval_us)
{
	if (!down || interval_us == 0u) {
		return false;
	}
	return now_us >= last_post_us && (now_us - last_post_us) >= (uint64_t)interval_us;
}

/* Wave-70: lock-transition guard + 650 ms fade suppression + <5% / >95% dark palm edge rejection */
struct annibale_touch_lock_guard {
	bool     locked;
	uint64_t fade_until_us;
	uint64_t dark_contact_since_us;
	uint32_t lock_releases;
	uint32_t fade_suppressed;
	uint32_t edge_rejected;
};

static inline void
annibale_touch_lock_guard_init(struct annibale_touch_lock_guard *g)
{
	if (g != NULL) {
		memset(g, 0, sizeof(*g));
	}
}

/* Returns true when the caller must release all active contacts (false -> true lock edge). */
static inline bool
annibale_touch_lock_on_state(struct annibale_touch_lock_guard *g, bool locked, uint64_t now_us)
{
	if (g == NULL) {
		return false;
	}
	bool became_locked = locked && !g->locked;
	g->locked = locked;
	if (became_locked) {
		g->fade_until_us = now_us + ANNIBALE_WAVE70_FADE_US;
		g->lock_releases++;
		return true;
	}
	if (!locked) {
		/* A quick wake must not lose the first fresh coordinate frame. */
		g->fade_until_us = 0ULL;
		g->dark_contact_since_us = 0ULL;
	}
	return false;
}

static inline bool
annibale_touch_lock_suppress_fade(struct annibale_touch_lock_guard *g, uint64_t now_us)
{
	if (g != NULL && g->fade_until_us != 0ULL && now_us < g->fade_until_us) {
		g->fade_suppressed++;
		return true;
	}
	return false;
}

static inline bool
annibale_touch_dark_palm_edge_reject(struct annibale_touch_lock_guard *g, bool panel_dark, uint32_t norm_x)
{
	if (!panel_dark) {
		return false;
	}
	if (norm_x < ANNIBALE_WAVE70_EDGE_LOW || norm_x > ANNIBALE_WAVE70_EDGE_HIGH) {
		if (g != NULL) {
			g->edge_rejected++;
		}
		return true;
	}
	return false;
}

static inline bool
annibale_touch_dark_contact_timed_out(struct annibale_touch_lock_guard *g, bool panel_dark,
    bool any_down, uint64_t now_us)
{
	if (g == NULL || !panel_dark || !any_down) {
		if (g != NULL) {
			g->dark_contact_since_us = 0ULL;
		}
		return false;
	}
	if (g->dark_contact_since_us == 0ULL) {
		g->dark_contact_since_us = now_us;
		return false;
	}
	return now_us >= g->dark_contact_since_us &&
	    (now_us - g->dark_contact_since_us) >= ANNIBALE_WAVE70_DARK_PALM_US;
}
/* ---- End pure Stage-C SE2 GSI DMA, THP ring, and Wave-70 helpers ---- */

#if !defined(HOST_TOUCH_TEST) && ANNIBALE_TOUCH_GSI_READY

#include <sys/conf.h>
#include <sys/fcntl.h>
#include <sys/sysctl.h>
#include <sys/uio.h>
#include <miscfs/devfs/devfs.h>

extern kern_return_t kmem_alloc_contig(vm_map_t map, vm_offset_t *addrp, vm_size_t size,
    vm_offset_t mask, pmap_paddr_t low, pmap_paddr_t high, int flags, vm_tag_t tag);

/* SM8750 QUPv3 wrap 1 SE2 (qup1_se2, spi@a88000, SEID=2) GSI/GPI DMA (gpi_dma1@a00000) */
#define GPI_DMA1_PHYS                   0x00a00000UL
#define GPI_DMA1_SIZE                   0x00040000UL
#define GSI_EE_OFF                      0x10000u
#define GSI_SEID_SE2                    2u              /* K90 spi@a88000 = qup1_se2 */
#define GSI_SID_GPI                     0xb6u           /* gpi_dma1: apps_smmu stream 0xb6 */
#define GSI_SID_QUP                     0xa3u           /* qupv3_1:  apps_smmu stream 0xa3 */

#define GSI_CH_CNTXT(n, k)              (0x20000u + 0x4000u * (n) + 0x80u * (k))
#define GSI_CH_QOS(n, k)                (0x2005Cu + 0x4000u * (n) + 0x80u * (k))
#define GSI_CH_SCRATCH(n, k)            (0x20060u + 0x4000u * (n) + 0x80u * (k))
#define GSI_CH_DB(n, k)                 (0x22000u + 0x4000u * (n) + 0x8u * (k))
#define GSI_EV_CNTXT(n)                 (0x21000u + 0x4000u * (n))
#define GSI_EV_DB(n)                    (0x22100u + 0x4000u * (n))
#define GSI_EE_STATUS(n)                (0x23000u + 0x4000u * (n))
#define GSI_CH_CMD(n)                   (0x23008u + 0x4000u * (n))
#define GSI_EV_CMD(n)                   (0x23010u + 0x4000u * (n))
#define GSI_EE_SW_VERSION(n)            (0x23044u + 0x4000u * (n))
#define GSI_TYPE_IRQ_MSK(n)             (0x23088u + 0x4000u * (n))
#define GSI_SRC_CH_IRQ_MSK(n)           (0x23098u + 0x4000u * (n))
#define GSI_SRC_EV_CH_IRQ_MSK(n)        (0x2309Cu + 0x4000u * (n))
#define GSI_SRC_CH_IRQ_CLR(n)           (0x230A0u + 0x4000u * (n))
#define GSI_SRC_EV_CH_IRQ_CLR(n)        (0x230A4u + 0x4000u * (n))
#define GSI_SRC_IEOB_IRQ_MSK(n)         (0x230B8u + 0x4000u * (n))
#define GSI_SRC_IEOB_IRQ_CLR(n)         (0x230C0u + 0x4000u * (n))
#define GSI_GLOB_IRQ_STTS(n)            (0x23100u + 0x4000u * (n))
#define GSI_GLOB_IRQ_EN(n)              (0x23108u + 0x4000u * (n))
#define GSI_GPII_IRQ_EN(n)              (0x23120u + 0x4000u * (n))
#define GSI_INTSET(n)                   (0x23180u + 0x4000u * (n))
#define GSI_MSI_BASE_LSB(n)             (0x23188u + 0x4000u * (n))
#define GSI_MSI_BASE_MSB(n)             (0x2318Cu + 0x4000u * (n))
#define GSI_ERRL(n)                     (0x23200u + 0x4000u * (n))
#define GSI_GPII_SCRATCH_0(n)           (0x23400u + 0x4000u * (n))
#define GSI_GPII_SCRATCH_1(n)           (0x23404u + 0x4000u * (n))

#define GSI_C_CONFIG                    0x00u
#define GSI_C_R_LENGTH                  0x04u
#define GSI_C_RING_BASE_LSB             0x08u
#define GSI_C_RING_BASE_MSB             0x0Cu
#define GSI_C_RING_RP_LSB               0x10u
#define GSI_C_RING_RP_MSB               0x14u
#define GSI_C_RING_INT_MOD              0x20u
#define GSI_C_RING_MSI_LSB              0x28u
#define GSI_C_RING_MSI_MSB              0x2Cu
#define GSI_C_RING_RP_UPDATE_LSB        0x30u
#define GSI_C_RING_RP_UPDATE_MSB        0x34u

#define GSI_C0_EL_SIZE(sz)              ((uint32_t)(sz) << 24)
#define GSI_C0_CHSTATE(v)               (((v) >> 20) & 0xfu)
#define GSI_C0_CHSTATE_MASK             0x00f00000u
#define GSI_C0_DIR_OUT                  0x8u
#define GSI_C0_PROTO_GPI                0x2u
#define GSI_SE_PROTO_SPI                0x1u
#define GSI_EV_C0_INTTYPE_IRQ           (1u << 16)
#define GSI_EV_C0_CHTYPE_GPI_EV         0x2u

#define GSI_ST_ALLOCATED                0x1u
#define GSI_ST_STARTED                  0x2u
#define GSI_ST_ERROR                    0xFu
#define GSI_CMD_ALLOCATE                0u
#define GSI_CMD_START                   1u
#define GSI_EV_XFER_COMPLETE            0x22u
#define GSI_TCE_UNEXP_ERR               16u

#define GSI_DMA_EV_OFF                  0x00000u
#define GSI_DMA_TX_RING_OFF             0x01000u
#define GSI_DMA_RX_RING_OFF             0x02000u
#define GSI_DMA_TX_BUF_OFF              0x04000u
#define GSI_DMA_RX_BUF_OFF              0x24000u
#define GSI_DMA_POOL_BYTES              0x44000u

static vm_offset_t gpi_regs;
static uint32_t gsi_cur_spi_hz, gsi_cur_div;

static struct {
	bool enabled;
	bool ready;
	uint32_t gpii;
	uint32_t ee_stat;
	uint32_t ee_swver;
	uint32_t errl;
	uint32_t tr_all;
	vm_offset_t pool_va;
	uint64_t pool_pa;
	uint8_t *ev_va;
	uint8_t *tx_ring_va;
	uint8_t *rx_ring_va;
	uint8_t *tx_buf_va;
	uint8_t *rx_buf_va;
	uint64_t ev_pa;
	uint64_t tx_ring_pa;
	uint64_t rx_ring_pa;
	uint64_t tx_buf_pa;
	uint64_t rx_buf_pa;
	uint32_t tx_wp;
	uint32_t rx_wp;
	uint32_t ev_rp;
	uint32_t ev_wp;
	uint32_t xfers;
	uint32_t errs;
	uint32_t last_us;
	uint64_t total_us;
} g_gsi;

static struct annibale_thp_ring_state g_thp_ring;
static uint8_t *g_thp_ring_buf;
static uint32_t g_thp_open, g_thp_keepalives;
static bool g_thp_dev_registered;
static LCK_GRP_DECLARE(g_thp_lck_grp, "annibale-thp");
static LCK_MTX_DECLARE(g_thp_ring_mtx, &g_thp_lck_grp);

static inline void
gsi_dcache_clean(const void *ptr, size_t len)
{
	vm_offset_t start = (vm_offset_t)ptr & ~(vm_offset_t)63u;
	vm_offset_t end = (vm_offset_t)ptr + len;

	for (vm_offset_t p = start; p < end; p += 64u) {
		__asm__ volatile ("dc cvac, %0" : : "r" (p) : "memory");
	}
	__asm__ volatile ("dsb sy" : : : "memory");
}

static inline void
gsi_dcache_civac(const void *ptr, size_t len)
{
	vm_offset_t start = (vm_offset_t)ptr & ~(vm_offset_t)63u;
	vm_offset_t end = (vm_offset_t)ptr + len;

	for (vm_offset_t p = start; p < end; p += 64u) {
		__asm__ volatile ("dc civac, %0" : : "r" (p) : "memory");
	}
	__asm__ volatile ("dsb sy" : : : "memory");
}

static inline uint32_t
gsi_rd(uint32_t gpii_off)
{
	return *(volatile uint32_t *)(gpi_regs + (gpii_off - GSI_EE_OFF));
}

static inline void
gsi_wr(uint32_t gpii_off, uint32_t v)
{
	*(volatile uint32_t *)(gpi_regs + (gpii_off - GSI_EE_OFF)) = v;
	__asm__ volatile ("dsb sy" : : : "memory");
}

static void
gsi_se_gpi_mode(void)
{
	/* Never touch SE+0x2004 or SE+0x2008 (external abort on SM8750 PROG_RAM). */
	wr(SE_GSI_EVENT_EN, 0);
	wr(GENI_M_IRQ_CLEAR, 0xffffffffu);
	wr(GENI_S_IRQ_CLEAR, 0xffffffffu);
	wr(SE_DMA_TX_IRQ_CLR, 0xffffffffu);
	wr(SE_DMA_RX_IRQ_CLR, 0xffffffffu);
	wr(GENI_CGC_CTRL, rd(GENI_CGC_CTRL) | 0x7fu);
	wr(SE_DMA_GENERAL_CFG, rd(SE_DMA_GENERAL_CFG) | 0xfu);
	wr(GENI_OUTPUT_CTRL, 0x7fu);
	wr(GENI_FORCE_DEFAULT, 1u);
	wr(SE_IRQ_EN, 0);
	wr(GENI_M_IRQ_EN, rd(GENI_M_IRQ_EN) & ~((1u << 0) | (1u << 26) | (1u << 27) | (1u << 30)));
	wr(se + 0x644u, rd(se + 0x644u) & ~1u);
	wr(GENI_DMA_MODE_EN, rd(GENI_DMA_MODE_EN) | 1u);
	wr(SE_GSI_EVENT_EN, rd(SE_GSI_EVENT_EN) | 0xfu);
	__asm__ volatile ("dsb sy" : : : "memory");
}

static int
gsi_wait_state(uint32_t cntxt, uint32_t want)
{
	for (uint32_t i = 0; i < 1000u; i++) {
		uint32_t st = GSI_C0_CHSTATE(gsi_rd(cntxt + GSI_C_CONFIG));
		if (st == want) {
			return 0;
		}
		if (st == GSI_ST_ERROR) {
			return -5;
		}
		sleep_us(100);
	}
	return -110;
}

static void
gsi_program_chan(uint32_t n, uint32_t ch, uint64_t phys, uint32_t len)
{
	uint32_t base = GSI_CH_CNTXT(n, ch);
	uint32_t keep = gsi_rd(base + GSI_C_CONFIG) & GSI_C0_CHSTATE_MASK;

	gsi_wr(base + GSI_C_CONFIG,
	    keep | GSI_C0_EL_SIZE(ANNIBALE_GSI_TRE_BYTES) | (ch == 0u ? GSI_C0_DIR_OUT : 0u) | GSI_C0_PROTO_GPI);
	gsi_wr(base + GSI_C_R_LENGTH, len);
	gsi_wr(base + GSI_C_RING_BASE_LSB, (uint32_t)phys);
	gsi_wr(base + GSI_C_RING_BASE_MSB, (uint32_t)(phys >> 32));
	gsi_wr(GSI_CH_DB(n, ch) + (GSI_C_RING_RP_MSB - GSI_C_RING_RP_LSB), (uint32_t)(phys >> 32));
	gsi_wr(GSI_CH_SCRATCH(n, ch),
	    ((uint32_t)(ch ? 0u : 1u) << 16) | (GSI_SE_PROTO_SPI << 4) | (GSI_SEID_SE2 & 0x7u));
	gsi_wr(GSI_CH_SCRATCH(n, ch) + 0x4u, 0u);
	gsi_wr(GSI_CH_SCRATCH(n, ch) + 0x8u, 0u);
	gsi_wr(GSI_CH_SCRATCH(n, ch) + 0xCu, 0u);
	gsi_wr(GSI_CH_QOS(n, ch), 1u);
}

static void
gsi_program_ev(uint32_t n)
{
	uint32_t base = GSI_EV_CNTXT(n);
	uint64_t phys = g_gsi.ev_pa;

	gsi_wr(base + GSI_C_CONFIG,
	    GSI_C0_EL_SIZE(ANNIBALE_GSI_TRE_BYTES) | GSI_EV_C0_INTTYPE_IRQ | GSI_EV_C0_CHTYPE_GPI_EV);
	gsi_wr(base + GSI_C_R_LENGTH, ANNIBALE_GSI_EV_BYTES);
	gsi_wr(base + GSI_C_RING_BASE_LSB, (uint32_t)phys);
	gsi_wr(base + GSI_C_RING_BASE_MSB, (uint32_t)(phys >> 32));
	gsi_wr(GSI_EV_DB(n) + (GSI_C_RING_RP_MSB - GSI_C_RING_RP_LSB), (uint32_t)(phys >> 32));
	gsi_wr(base + GSI_C_RING_INT_MOD, 0u);
	gsi_wr(base + GSI_C_RING_MSI_LSB, 0u);
	gsi_wr(base + GSI_C_RING_MSI_MSB, 0u);
	gsi_wr(base + GSI_C_RING_RP_UPDATE_LSB, 0u);
	gsi_wr(base + GSI_C_RING_RP_UPDATE_MSB, 0u);
}

static bool
gsi_try_gpii(uint32_t n, uint32_t *trace_out)
{
	uint32_t trace = 0u;
	uint32_t errl_alloc;

	gsi_wr(GSI_TYPE_IRQ_MSK(n), 0x4fu);
	gsi_wr(GSI_SRC_IEOB_IRQ_MSK(n), 0x1u);
	gsi_wr(GSI_SRC_CH_IRQ_MSK(n), 0x3u);
	gsi_wr(GSI_SRC_EV_CH_IRQ_MSK(n), 0x1u);
	gsi_wr(GSI_GLOB_IRQ_EN(n), 1u);
	gsi_wr(GSI_GPII_IRQ_EN(n), 0xfu);
	gsi_wr(GSI_MSI_BASE_LSB(n), 0u);
	gsi_wr(GSI_MSI_BASE_MSB(n), 0u);
	gsi_wr(GSI_GPII_SCRATCH_0(n), 0u);
	gsi_wr(GSI_GPII_SCRATCH_1(n), 0u);
	gsi_wr(GSI_INTSET(n), 1u);
	gsi_wr(GSI_ERRL(n), 0u);
	gsi_wr(GSI_SRC_CH_IRQ_CLR(n), 0x3u);
	gsi_wr(GSI_SRC_IEOB_IRQ_CLR(n), 0x1u);
	gsi_wr(GSI_SRC_EV_CH_IRQ_CLR(n), 0x1u);

	gsi_wr(GSI_EV_CMD(n), (GSI_CMD_ALLOCATE << 24) | 0u);
	(void)gsi_wait_state(GSI_EV_CNTXT(n), GSI_ST_ALLOCATED);
	gsi_program_ev(n);
	g_gsi.ev_rp = 0u;
	g_gsi.ev_wp = ANNIBALE_GSI_EV_ELEMS - 1u;
	gsi_wr(GSI_EV_DB(n), (uint32_t)(g_gsi.ev_pa + (uint64_t)g_gsi.ev_wp * ANNIBALE_GSI_TRE_BYTES));

	for (uint32_t ch = 0u; ch < 2u; ch++) {
		gsi_wr(GSI_SRC_CH_IRQ_CLR(n), 1u << ch);
		gsi_wr(GSI_CH_CMD(n), (GSI_CMD_ALLOCATE << 24) | ch);
		int rc = gsi_wait_state(GSI_CH_CNTXT(n, ch), GSI_ST_ALLOCATED);
		uint32_t code = (rc == 0) ? 0u : ((rc == -110) ? 1u : 2u);
		trace |= code << (2u * ch);
		if (rc != 0) {
			*trace_out = trace;
			return false;
		}
		gsi_program_chan(n, ch, ch == 0u ? g_gsi.tx_ring_pa : g_gsi.rx_ring_pa,
		    ch == 0u ? ANNIBALE_GSI_TX_BYTES : ANNIBALE_GSI_RX_BYTES);
	}
	errl_alloc = gsi_rd(GSI_ERRL(n));

	for (uint32_t ch = 0u; ch < 2u; ch++) {
		gsi_wr(GSI_SRC_CH_IRQ_CLR(n), 1u << ch);
		gsi_wr(GSI_CH_CMD(n), (GSI_CMD_START << 24) | ch);
		int rc = gsi_wait_state(GSI_CH_CNTXT(n, ch), GSI_ST_STARTED);
		uint32_t code = (rc == 0) ? 0u : ((rc == -110) ? 1u : 2u);
		trace |= code << (4u + 2u * ch);
	}
	*trace_out = trace;
	g_gsi.errl = gsi_rd(GSI_ERRL(n));
	if ((trace & 0xf0u) != 0u) {
		return false;
	}
	if (g_gsi.errl != 0u && errl_alloc != 0u) {
		return false;
	}
	gsi_wr(GSI_SRC_CH_IRQ_CLR(n), 0x3u);
	gsi_wr(GSI_SRC_EV_CH_IRQ_CLR(n), 0x1u);
	gsi_wr(GSI_SRC_IEOB_IRQ_CLR(n), 0x1u);
	g_gsi.tx_wp = 0u;
	g_gsi.rx_wp = 0u;
	return true;
}

static bool
gsi_spi_init(uint32_t hz)
{
	if (((rd(GENI_FW_REVISION_RO) >> 8) & 0xffu) != 1u) {
		return false;
	}
	if (hz < ANNIBALE_THP_SPI_MIN_HZ) {
		hz = ANNIBALE_THP_SPI_MIN_HZ;
	} else if (hz > ANNIBALE_THP_SPI_MAX_HZ) {
		hz = ANNIBALE_THP_SPI_MAX_HZ;
	}
	if (se_source_hz == 0u) {
		return false;
	}
	gsi_cur_div = (se_source_hz + hz - 1u) / hz;
	if (gsi_cur_div == 0u) {
		gsi_cur_div = 1u;
	}
	gsi_cur_spi_hz = se_source_hz / gsi_cur_div;

	if (gpi_regs == 0) {
		gpi_regs = ml_io_map(GPI_DMA1_PHYS, GPI_DMA1_SIZE);
		if (gpi_regs == 0) {
			return false;
		}
	}
	if (g_gsi.pool_va == 0) {
		vm_offset_t va = 0;
		if (kmem_alloc_contig(kernel_map, &va, GSI_DMA_POOL_BYTES, PAGE_MASK, 0, 0,
		    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS || va == 0) {
			return false;
		}
		uint64_t pa = kvtophys(va);
		if (pa == 0 || (pa >> 40) != 0 || (pa & 0xfffULL) != 0) {
			kmem_free(kernel_map, va, GSI_DMA_POOL_BYTES);
			return false;
		}
		g_gsi.pool_va = va;
		g_gsi.pool_pa = pa;
		g_gsi.ev_va = (uint8_t *)(va + GSI_DMA_EV_OFF);
		g_gsi.tx_ring_va = (uint8_t *)(va + GSI_DMA_TX_RING_OFF);
		g_gsi.rx_ring_va = (uint8_t *)(va + GSI_DMA_RX_RING_OFF);
		g_gsi.tx_buf_va = (uint8_t *)(va + GSI_DMA_TX_BUF_OFF);
		g_gsi.rx_buf_va = (uint8_t *)(va + GSI_DMA_RX_BUF_OFF);
		g_gsi.ev_pa = pa + GSI_DMA_EV_OFF;
		g_gsi.tx_ring_pa = pa + GSI_DMA_TX_RING_OFF;
		g_gsi.rx_ring_pa = pa + GSI_DMA_RX_RING_OFF;
		g_gsi.tx_buf_pa = pa + GSI_DMA_TX_BUF_OFF;
		g_gsi.rx_buf_pa = pa + GSI_DMA_RX_BUF_OFF;
		gsi_dcache_civac((void *)va, GSI_DMA_POOL_BYTES);
	}
	if (!annibale_apps_smmu_bypass(GSI_SID_GPI) || !annibale_apps_smmu_bypass(GSI_SID_QUP)) {
		printf("goodix: gsi SMMU bypass failed\n");
		return false;
	}
	gsi_se_gpi_mode();
	g_gsi.ee_stat = gsi_rd(GSI_EE_STATUS(1));
	g_gsi.ee_swver = gsi_rd(GSI_EE_SW_VERSION(1));
	g_gsi.tr_all = 0u;

	for (uint32_t n = 1u; n <= 4u; n++) {
		uint32_t trace = 0u;
		bool ok = gsi_try_gpii(n, &trace);
		g_gsi.tr_all |= (trace & 0xffu) << (8u * (n - 1u));
		if (ok) {
			g_gsi.gpii = n;
			g_gsi.enabled = true;
			g_gsi.ready = true;
			g_spi_backend_name = "gsi-dma";
			printf("goodix: gsi ready se2 gpii=%u ee_st=%#x swver=%#x hz=%u (div=%u)\n",
			    n, g_gsi.ee_stat, g_gsi.ee_swver, gsi_cur_spi_hz, gsi_cur_div);
			return true;
		}
	}
	printf("goodix: gsi initialization failed (ee_st=%#x swver=%#x tr_all=%#x errl=%#x)\n",
	    g_gsi.ee_stat, g_gsi.ee_swver, g_gsi.tr_all, g_gsi.errl);
	return false;
}

static bool
gsi_transfer(const uint8_t *tx, uint8_t *rx, uint32_t length)
{
	uint32_t tx_tre[3][4], rx_tre[4];
	uint32_t n = g_gsi.gpii;
	uint32_t tx0, tx1, tx2, rx0;
	uint32_t rx_db_lsb;
	uint64_t t0_us, deadline;
	bool done = false, failed = false;

	if (!g_gsi.ready || length == 0u || length > ANNIBALE_THP_MAX_SPI_LEN) {
		return false;
	}
	t0_us = micros_now();
	if (tx != NULL) {
		memcpy(g_gsi.tx_buf_va, tx, length);
	} else {
		memset(g_gsi.tx_buf_va, 0, length);
	}
	annibale_gsi_build_spi_tres(tx_tre, rx_tre, 8u - 4u, gsi_cur_div, se_clock_select, 0u,
	    g_gsi.tx_buf_pa, g_gsi.rx_buf_pa, length);

	tx0 = g_gsi.tx_wp;
	tx1 = (tx0 + 1u) % ANNIBALE_GSI_CH_ELEMS;
	tx2 = (tx0 + 2u) % ANNIBALE_GSI_CH_ELEMS;
	rx0 = g_gsi.rx_wp;

	for (uint32_t w = 0u; w < 4u; w++) {
		((volatile uint32_t *)g_gsi.tx_ring_va)[tx0 * 4u + w] = tx_tre[0][w];
		((volatile uint32_t *)g_gsi.tx_ring_va)[tx1 * 4u + w] = tx_tre[1][w];
		((volatile uint32_t *)g_gsi.tx_ring_va)[tx2 * 4u + w] = tx_tre[2][w];
		((volatile uint32_t *)g_gsi.rx_ring_va)[rx0 * 4u + w] = rx_tre[w];
	}
	g_gsi.tx_wp = (tx0 + 3u) % ANNIBALE_GSI_CH_ELEMS;
	g_gsi.rx_wp = (rx0 + 1u) % ANNIBALE_GSI_CH_ELEMS;

	gsi_dcache_clean(g_gsi.tx_buf_va, length);
	gsi_dcache_civac(g_gsi.rx_buf_va, length);
	gsi_dcache_clean(g_gsi.tx_ring_va, ANNIBALE_GSI_TX_BYTES);
	gsi_dcache_clean(g_gsi.rx_ring_va, ANNIBALE_GSI_RX_BYTES);

	rx_db_lsb = (uint32_t)(g_gsi.rx_ring_pa + (uint64_t)g_gsi.rx_wp * ANNIBALE_GSI_TRE_BYTES);
	gsi_wr(GSI_CH_DB(n, 1), rx_db_lsb);
	gsi_wr(GSI_CH_DB(n, 0), (uint32_t)(g_gsi.tx_ring_pa + (uint64_t)g_gsi.tx_wp * ANNIBALE_GSI_TRE_BYTES));

	clock_interval_to_deadline(400u, NSEC_PER_MSEC, &deadline);
	for (uint32_t iter = 0u; mach_absolute_time() < deadline && !done; iter++) {
		uint32_t hw_rp = gsi_rd(GSI_EV_CNTXT(n) + GSI_C_RING_RP_LSB);
		uint32_t hw_idx = annibale_gsi_ev_hw_idx(hw_rp, g_gsi.ev_pa, g_gsi.ev_rp);
		bool progressed = false;

		while (g_gsi.ev_rp != hw_idx) {
			uint8_t *ev_slot = g_gsi.ev_va + (size_t)g_gsi.ev_rp * ANNIBALE_GSI_TRE_BYTES;
			gsi_dcache_civac(ev_slot, ANNIBALE_GSI_TRE_BYTES);
			uint32_t d2 = ((volatile uint32_t *)ev_slot)[2];
			uint32_t d3 = ((volatile uint32_t *)ev_slot)[3];
			uint32_t ev_type = (d3 >> 16) & 0xffu;
			uint32_t chid = (d3 >> 24) & 0xffu;
			uint32_t code = (d2 >> 24) & 0xffu;

			g_gsi.ev_rp = (g_gsi.ev_rp + 1u) % ANNIBALE_GSI_EV_ELEMS;
			g_gsi.ev_wp = (g_gsi.ev_wp + 1u) % ANNIBALE_GSI_EV_ELEMS;
			progressed = true;
			if (ev_type == GSI_EV_XFER_COMPLETE) {
				if (code == GSI_TCE_UNEXP_ERR) {
					failed = true;
					done = true;
					break;
				}
				if (chid == 0u) {
					done = true;
					break;
				}
			}
		}
		if (progressed) {
			gsi_wr(GSI_EV_DB(n),
			    (uint32_t)(g_gsi.ev_pa + (uint64_t)g_gsi.ev_wp * ANNIBALE_GSI_TRE_BYTES));
		}
		if (!done && iter >= 3000u) {
			sleep_us(100);
		}
	}

	if (done && !failed) {
		for (uint32_t w = 0u; w < 500u; w++) {
			if (gsi_rd(GSI_CH_CNTXT(n, 1) + GSI_C_RING_RP_LSB) == rx_db_lsb) {
				break;
			}
			sleep_us(1);
		}
		gsi_wr(GSI_SRC_IEOB_IRQ_CLR(n), 0x1u);
		gsi_wr(GSI_SRC_CH_IRQ_CLR(n), 0x3u);
		if (rx != NULL) {
			gsi_dcache_civac(g_gsi.rx_buf_va, length);
			memcpy(rx, g_gsi.rx_buf_va, length);
		}
		uint32_t dt = (uint32_t)(micros_now() - t0_us);
		g_gsi.last_us = dt;
		g_gsi.total_us += dt;
		g_gsi.xfers++;
		return true;
	}
	g_gsi.errs++;
	g_gsi.errl = gsi_rd(GSI_ERRL(n));
	return false;
}

static int
thp_open(__unused dev_t dev, __unused int flags, __unused int devtype, __unused struct proc *p)
{
	lck_mtx_lock(&g_thp_ring_mtx);
	if (g_thp_ring_buf == NULL) {
		g_thp_ring_buf = (uint8_t *)kalloc_data(ANNIBALE_THP_RING_SLOTS * ANNIBALE_THP_SLOT_BYTES,
		    Z_WAITOK | Z_ZERO);
	}
	if (g_thp_ring_buf == NULL) {
		lck_mtx_unlock(&g_thp_ring_mtx);
		return ENOMEM;
	}
	__atomic_add_fetch(&g_thp_open, 1u, __ATOMIC_ACQ_REL);
	lck_mtx_unlock(&g_thp_ring_mtx);
	return 0;
}

static int
thp_close(__unused dev_t dev, __unused int flags, __unused int devtype, __unused struct proc *p)
{
	/* XNU cdevsw.d_close is invoked only on the last close of the device vnode. */
	__atomic_store_n(&g_thp_open, 0u, __ATOMIC_RELEASE);
	return 0;
}

static int
thp_read(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	int err = 0;

	lck_mtx_lock(&g_thp_ring_mtx);
	if (g_thp_ring_buf == NULL || annibale_thp_ring_count(&g_thp_ring) == 0u) {
		lck_mtx_unlock(&g_thp_ring_mtx);
		return EWOULDBLOCK;
	}
	uint32_t idx = g_thp_ring.ridx;
	uint32_t len = g_thp_ring.slot_copy_len[idx];
	if (len > ANNIBALE_THP_SLOT_BYTES) {
		len = ANNIBALE_THP_SLOT_BYTES;
	}
	uint32_t resid = (uint32_t)uio_resid(uio);
	uint32_t copy_len = len < resid ? len : resid;
	err = uiomove((caddr_t)(g_thp_ring_buf + idx * ANNIBALE_THP_SLOT_BYTES), (int)copy_len, uio);
	if (err == 0) {
		annibale_thp_ring_advance(&g_thp_ring);
	}
	lck_mtx_unlock(&g_thp_ring_mtx);
	return err;
}

static int
thp_select(__unused dev_t dev, int which, void *wql, __unused struct proc *p)
{
	(void)wql;
	if (which != FREAD) {
		return 0;
	}
	lck_mtx_lock(&g_thp_ring_mtx);
	int ready = annibale_thp_ring_count(&g_thp_ring) != 0u ? 1 : 0;
	lck_mtx_unlock(&g_thp_ring_mtx);
	return ready;
}

static struct cdevsw annibale_thp_cdevsw = {
	.d_open = thp_open,
	.d_close = thp_close,
	.d_read = thp_read,
	.d_write = eno_rdwrt,
	.d_ioctl = eno_ioctl,
	.d_stop = eno_stop,
	.d_reset = eno_reset,
	.d_select = thp_select,
	.d_mmap = eno_mmap,
	.d_strategy = eno_strat,
	.d_type = 0
};

static void
annibale_thp_register_dev(void)
{
	if (g_thp_dev_registered) {
		return;
	}
	int major = cdevsw_add(-1, &annibale_thp_cdevsw);
	if (major < 0 || devfs_make_node(makedev(major, 0), DEVFS_CHAR,
	    UID_ROOT, GID_WHEEL, 0660, "annibale-thp") == NULL) {
		printf("goodix: failed to create /dev/annibale-thp\n");
		return;
	}
	g_thp_dev_registered = true;
}

static int
sysctl_annibale_touch_gsi(__unused struct sysctl_oid *oidp, __unused void *arg1,
    __unused int arg2, struct sysctl_req *req)
{
	char buf[256];
	uint32_t xfers = g_gsi.xfers;
	uint32_t avg_us = xfers != 0u ? (uint32_t)(g_gsi.total_us / xfers) : 0u;
	int len = snprintf(buf, sizeof(buf),
	    "backend=%s gsi_en=%u ready=%u gpii=%u hz=%u div=%u xfers=%u errs=%u avg_us=%u last_us=%u "
	    "thp_open=%u frames=%u drops=%u keepalives=%u",
	    g_spi_backend_name, g_gsi.enabled ? 1u : 0u, g_gsi.ready ? 1u : 0u, g_gsi.gpii,
	    gsi_cur_spi_hz, gsi_cur_div, xfers, g_gsi.errs, avg_us, g_gsi.last_us,
	    __atomic_load_n(&g_thp_open, __ATOMIC_ACQUIRE),
	    g_thp_ring.frames, g_thp_ring.drops,
	    __atomic_load_n(&g_thp_keepalives, __ATOMIC_RELAXED));
	if (len < 0) {
		return EINVAL;
	}
	if ((size_t)len >= sizeof(buf)) {
		len = (int)sizeof(buf) - 1;
	}
	return SYSCTL_OUT(req, buf, (size_t)len + 1u);
}

SYSCTL_PROC(_hw, OID_AUTO, annibale_touch_gsi, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    0, 0, sysctl_annibale_touch_gsi, "A", "REDMI K90 SE2 GSI DMA & THP telemetry");

#endif /* !HOST_TOUCH_TEST && ANNIBALE_TOUCH_GSI_READY */
#endif /* _ANNIBALE_TOUCH_GSI_DMA_INC_ */
