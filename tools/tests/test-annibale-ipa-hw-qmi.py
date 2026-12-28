#!/usr/bin/env python3
"""Exercise IPA 5.5 0x03f40000 SRAM/core/imm-cmd layout, QMI 0x31 FSM, and unified GSI teardown."""
from pathlib import Path
import subprocess
import tempfile

source_dir = Path(__file__).resolve().parents[2] / "xnu/files/bsd/dev/annibale"


def extract(src: str, sig: str) -> str:
    i = src.index(sig)
    assert src[i - 1] == "\n", sig
    rt = src.rfind("\n", 0, i - 1) + 1
    j = src.index("{", i)
    depth = 0
    k = j
    while k < len(src):
        if src[k] == "{":
            depth += 1
        elif src[k] == "}":
            depth -= 1
            if depth == 0:
                return src[rt:k + 1]
        k += 1
    raise AssertionError("unbalanced " + sig)


HARNESS = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
#define IPA_GSI_HOST_TEST 1
typedef uintptr_t vm_offset_t;
typedef uint32_t vm_size_t;
#include "annibale_ipa_gsi.inc"
#include "annibale_ipa_rx_poll.inc"
#include "annibale_ipa_tx.inc"
#include "annibale_ipa_ep.inc"
#include "annibale_ipa_hw.inc"
#include "annibale_ipa_qmi.inc"

static uint32_t gsi_regs[0x30000 / 4];
static bool gsi_stop_ok = true;
static bool auto_complete_cmd = false;
static uint8_t *sim_ring_va;
static uint64_t sim_ring_pa;
static uint64_t sim_cmd_rp;
static uint64_t sim_ev_rp;
static uint16_t seen_cmd_opcodes[8];
static unsigned seen_cmd_n, cmd_db0_writes;
static bool ssr_test;
static void ssr_write(uint32_t off, uint32_t v);
static void set_gsi_state(uint32_t off, uint32_t st)
{
    uint32_t *r = &gsi_regs[off / 4];
    *r = (*r & ~(GSI_CHSTATE_MASK << GSI_CHSTATE_SHIFT)) | (st << GSI_CHSTATE_SHIFT);
}
uint32_t ipa_gsi_host_rd(uint32_t off)
{
    assert(off >= GSI_EE0_MIN_OFF && (off & 3u) == 0 && off < sizeof(gsi_regs));
    return gsi_regs[off / 4];
}
void ipa_gsi_host_wr(uint32_t off, uint32_t v)
{
    assert(off >= GSI_EE0_MIN_OFF && (off & 3u) == 0 && off < sizeof(gsi_regs));
    if (off >= 0x14000u && off < 0x14000u + 0x80u * 36u && (off - 0x14000u) % 0x80u == 0)
        v = (v & ~(GSI_CHSTATE_MASK << GSI_CHSTATE_SHIFT)) |
            (gsi_regs[off / 4] & (GSI_CHSTATE_MASK << GSI_CHSTATE_SHIFT));
    if (off >= 0x1c000u && off < 0x1c000u + 0x80u * 31u && (off - 0x1c000u) % 0x80u == 0)
        v = (v & ~(GSI_CHSTATE_MASK << GSI_CHSTATE_SHIFT)) |
            (gsi_regs[off / 4] & (GSI_CHSTATE_MASK << GSI_CHSTATE_SHIFT));
    gsi_regs[off / 4] = v;
    if (ssr_test) ssr_write(off, v);
    if (off == GSI_REG_CH_DOORBELL_0(IPA_GSI_CMD_TX_CH)) {
        cmd_db0_writes++;
        if (auto_complete_cmd) {
            uint64_t wp = ((uint64_t)gsi_regs[GSI_REG_CH_DOORBELL_1(IPA_GSI_CMD_TX_CH) / 4] << 32) | v;
            /* Empty-ring wrap check: DOORBELL_0 must never be written with wp == rp. */
            assert(wp != sim_cmd_rp);
            uint8_t *tre = sim_ring_va + (sim_cmd_rp - sim_ring_pa);
            uint16_t op, flags;
            memcpy(&op, tre + 8, 2u); memcpy(&flags, tre + 12, 2u);
            assert(tre[14] == IPA_GSI_RE_IMMD_CMD && flags == IPA_GSI_TRE_FLAGS_IMM);
            assert(seen_cmd_n < 8u);
            seen_cmd_opcodes[seen_cmd_n++] = op;
            uint8_t *ev = sim_ring_va + (sim_ev_rp - sim_ring_pa);
            memset(ev, 0, 16u);
            memcpy(ev + 0, &sim_cmd_rp, 8u);
            ev[11] = IPA_GSI_EVT_EOT; ev[14] = 0x2u; ev[15] = IPA_GSI_CMD_TX_CH;
            sim_cmd_rp = wp;
            sim_ev_rp += 16u;
            gsi_regs[GSI_REG_EV_CNTXT_4(0) / 4] = (uint32_t)sim_ev_rp;
            gsi_regs[GSI_REG_EV_CNTXT_5(0) / 4] = (uint32_t)(sim_ev_rp >> 32);
        }
    }
    if (off == GSI_REG_CH_CMD) {
        uint8_t op = (uint8_t)(v >> 24), ch = (uint8_t)(v & 0xff);
        if (op == GSI_CMD_ALLOCATE) set_gsi_state(GSI_REG_CH_CNTXT_0(ch), GSI_STATE_ALLOCATED);
        else if (op == GSI_CMD_START) set_gsi_state(GSI_REG_CH_CNTXT_0(ch), GSI_STATE_STARTED);
        else if (op == GSI_CMD_STOP && gsi_stop_ok) set_gsi_state(GSI_REG_CH_CNTXT_0(ch), GSI_STATE_STOPPED);
        else if (op == GSI_CMD_RESET && gsi_stop_ok) set_gsi_state(GSI_REG_CH_CNTXT_0(ch), GSI_STATE_ALLOCATED);
        else if (op == GSI_CMD_DE_ALLOC && gsi_stop_ok) set_gsi_state(GSI_REG_CH_CNTXT_0(ch), GSI_STATE_NOT_ALLOCATED);
    } else if (off == GSI_REG_EV_CH_CMD) {
        uint8_t op = (uint8_t)(v >> 24), ev = (uint8_t)(v & 0xff);
        if (op == GSI_CMD_ALLOCATE) set_gsi_state(GSI_REG_EV_CNTXT_0(ev), GSI_STATE_ALLOCATED);
        else if (op == GSI_CMD_RESET && gsi_stop_ok) set_gsi_state(GSI_REG_EV_CNTXT_0(ev), GSI_STATE_ALLOCATED);
        else if (op == GSI_CMD_DE_ALLOC && gsi_stop_ok) set_gsi_state(GSI_REG_EV_CNTXT_0(ev), GSI_STATE_NOT_ALLOCATED);
    }
}

static uint32_t ipa_regs[IPA_REG_SIZE / 4];
static uint32_t hw_rd(uint32_t off)
{
    assert((off & 3u) == 0 && off + 4u <= IPA_REG_SIZE);
    return ipa_regs[off / 4];
}
static void hw_wr(uint32_t off, uint32_t val)
{
    assert((off & 3u) == 0 && off + 4u <= IPA_REG_SIZE);
    ipa_regs[off / 4] = val;
}
static const struct ipa_ep_ops ipa_device_ep_ops = { hw_rd, hw_wr };

/* Stubs for production ipa_data_gsi_teardown(), Stage 15/18 cmd pipe, and annibale_ipa_return_safe(). */
#define IPA_GSI_RING_MEM_SIZE 0x00020000u
#define IPA_GSI_WAN_EVT_RING  0u
#define IPA_GSI_CMD_RING_OFF  0xd400u
#define IPA_GSI_CMD_RING_LEN  0x0100u
#define IPA_GSI_CMD_PYLD_OFF  0xd500u
#define IPA_GSI_CMD_PYLD_CAP  0x0100u
#define IPA_GSI_CMD_IMG_OFF   0xd600u
#define IPA_GSI_CMD_IMG_CAP   0x2800u
#define NSEC_PER_USEC         1000u
#define NSEC_PER_MSEC         1000000u
static bool ipa_power_started, ipa_gsi_dma_active, ipa_data_is_ready, ipa_gsi_ring_from_lowdma;
static vm_offset_t ipa_gsi_vbase, ipa_reg_vbase, ipa_gsi_ring_va;
static uint64_t ipa_gsi_ring_pa;
static struct ipa_sram_info ipa_sram_cfg;
struct ipa_smmu_ops { int dummy; };
static const struct ipa_smmu_ops *ipa_smmu_ops;
static unsigned ipa_smmu_last_bank;
static inline void ipa_smmu_read_faults(const struct ipa_smmu_ops *o, unsigned b, uint32_t f[4])
{ (void)o; (void)b; memset(f, 0, 16u); }
static uint32_t ipa_reg_rd(uint32_t off) { return hw_rd(off); }
static inline void ipa_gsi_cache_flush_inv(uintptr_t s, size_t l) { (void)s; (void)l; }
static struct ipa_rx_ring ipa_rx_ring;
static struct ipa_tx_ring ipa_tx_ring;
struct ipa_wan_rx { int dummy; };
static struct ipa_wan_rx ipa_wan_rx;
static int ipa_wan_rx_finish(struct ipa_wan_rx *rx) { (void)rx; return 0; }
static unsigned tx_handler_clears, kmem_free_calls, ml_unmap_calls;
static void ipa_irq_stop(void) { }
static void annibale_ipa_set_tx_handler(int (*fn)(const uint8_t *, size_t), uint8_t mux)
{ assert(fn == NULL && mux == 0); tx_handler_clears++; }
static void delay_for_interval(uint32_t n, uint32_t unit) { (void)n; (void)unit; }
static int kernel_map;
static void kmem_free(int map, vm_offset_t va, vm_size_t sz)
{ (void)map; assert(va != 0 && sz == IPA_GSI_RING_MEM_SIZE); kmem_free_calls++; }
static void ml_io_unmap(vm_offset_t va, vm_size_t sz)
{ assert(va != 0 && sz == IPA_GSI_RING_MEM_SIZE); ml_unmap_calls++; }
static void host_tx_complete(void *ctx, uint64_t ptr, uint8_t code) { (void)ctx; (void)code; ipa_tx_complete(&ipa_tx_ring, ptr); }
static const struct ipa_evt_dispatch ipa_data_dispatch = { IPA_GSI_WAN_TX_CH, host_tx_complete, NULL };

__RETURN_SAFE__
__CMD_PIPE__
#define IPA_GSI_EVT_RING_LEN 0x1000u
#define IPA_GSI_TX_POOL_OFF 0x10000u
#define IPA_TX_BUF_COUNT 16u
#define IPA_TX_BUF_STRIDE 0x840u
#define IPA_Q6_HOST_TEST 1
static uint32_t ipa_gsi_hw_info = (27u << 16) | 28u;
static bool ipa_lan_owned;
static int ipa_bringup_lock;
static void lck_mtx_lock(int *m) { assert(!*m); *m = 1; }
static void lck_mtx_unlock(int *m) { assert(*m); *m = 0; }
static void ipa_q6_sleep_ms(uint32_t ms) { (void)ms; }
#define IPA_BRINGUP_FAILED 12
static struct { int stage; bool imm_ready; } ipa_bringup_state;
#include "annibale_ipa_lan.inc"
#include "annibale_ipa_q6.inc"
#include "annibale_ipa_q6_tables.inc"
__TEARDOWN__

static void test_sram_validation_and_init(void)
{
    struct ipa_sram_info info;
    memset(ipa_regs, 0, sizeof(ipa_regs));
    assert(ipa_hw_validate_sram(NULL, &info) == EINVAL);
    assert(ipa_hw_validate_sram(&ipa_device_ep_ops, &info) == EIO);

    ipa_regs[IPA_HW_REG_VERSION / 4] = 0x05050000u;
    ipa_regs[IPA_HW_REG_SHARED_MEM_SIZE / 4] = (0x1100u / 8u) << 16 | (0x4000u / 8u);
    assert(ipa_hw_validate_sram(&ipa_device_ep_ops, &info) == ENOSPC);

    ipa_regs[IPA_HW_REG_SHARED_MEM_SIZE / 4] = (0x70000u / 8u) << 16 | (0x6000u / 8u);
    assert(ipa_hw_validate_sram(&ipa_device_ep_ops, &info) == ENOSPC);

    ipa_regs[IPA_HW_REG_SHARED_MEM_SIZE / 4] = (0x1100u / 8u) << 16 | (0x5000u / 8u);
    assert(ipa_hw_validate_sram(&ipa_device_ep_ops, &info) == 0);
    assert(info.ipa_version == 0x05050000u);
    assert(info.smem_restr_bytes == 0x1100u && info.smem_sz == 0x5000u);

    memset(&ipa_regs[IPA_HW_REG_SRAM_BASE / 4], 0xa5, 0x8000u);
    ipa_regs[IPA_HW_REG_COMP_CFG / 4] = 0x00020001u; /* bit 0 already owned/set by PAS 15 */
    ipa_regs[IPA_HW_REG_QSB_MAX_READS / 4] = 0x42123456u;
    ipa_regs[IPA_HW_REG_TIMERS_XO_CLK_DIV_CFG / 4] = IPA_TIMERS_XO_CLK_DIV_EN_BIT | 0x005fu;
    ipa_regs[0x82c4u / 4] = 0x11223344u;
    ipa_regs[0x82ccu / 4] = 0x55667788u;
    ipa_regs[IPA_HW_REG_FILTER_CACHE_CFG(IPA_EP_WAN_TX) / 4] = 0xdeadbeffu;
    ipa_regs[IPA_HW_REG_ROUTER_CACHE_CFG(11u) / 4] = 0xa5a5a5ffu;
    assert(ipa_hw_init_core_and_sram(&ipa_device_ep_ops, &info) == 0);
    assert(ipa_regs[IPA_HW_REG_QSB_MAX_WRITES / 4] == IPA_QSB_MAX_WRITES_V55);
    assert(ipa_regs[IPA_HW_REG_QSB_MAX_READS / 4] == 0x42000000u);
    assert(ipa_regs[IPA_HW_REG_QTIME_TIMESTAMP_CFG / 4] == IPA_QTIME_TIMESTAMP_CFG_V55);
    assert(ipa_regs[IPA_HW_REG_TIMERS_PULSE_GRAN_CFG / 4] == IPA_TIMERS_PULSE_GRAN_CFG_V55);
    assert(ipa_regs[IPA_HW_REG_TIMERS_XO_CLK_DIV_CFG / 4] == (IPA_TIMERS_XO_CLK_DIV_EN_BIT | 0x005fu));
    assert(ipa_regs[IPA_HW_REG_IDLE_INDICATION_CFG / 4] == IPA_IDLE_INDICATION_CFG_V55);
    assert(ipa_regs[IPA_HW_REG_SRC_RSRC_GRP_01(0) / 4] == 0x0a040903u);
    assert(ipa_regs[IPA_HW_REG_SRC_RSRC_GRP_45(3) / 4] == 0x3f003f01u);
    assert(ipa_regs[IPA_HW_REG_DST_RSRC_GRP_01(0) / 4] == 0x05050606u);
    assert(ipa_regs[IPA_HW_REG_DST_RSRC_GRP_67(0) / 4] == 0x00002727u);
    assert(ipa_regs[IPA_HW_REG_DST_RSRC_GRP_01(2) / 4] == 0x3f003f00u);
    /* TZ PAS 15 sequencer registers 0x82c4/0x82cc must remain untouched on real silicon. */
    assert(ipa_regs[0x82c4u / 4] == 0x11223344u && ipa_regs[0x82ccu / 4] == 0x55667788u);
    /* Cache tuple masks clear bits 6:0 while preserving bits 31:7 (ULSO_CFG shares 0x1070+0x80*n). */
    assert(ipa_regs[IPA_HW_REG_FILTER_CACHE_CFG(IPA_EP_WAN_TX) / 4] == 0xdeadbe80u);
    assert(ipa_regs[IPA_HW_REG_ROUTER_CACHE_CFG(11u) / 4] == 0xa5a5a580u);
    assert(ipa_regs[IPA_HW_REG_COMP_CFG / 4] ==
        (0x00020001u |
         IPA_COMP_CFG_GSI_MULTI_INORDER_RD_DIS | IPA_COMP_CFG_GSI_MULTI_INORDER_WR_DIS));
    assert(ipa_regs[IPA_HW_REG_ROUTE / 4] ==
        ((IPA_EP_WAN_RX << IPA_ROUTE_DEF_PIPE_SHFT) |
         (IPA_EP_WAN_RX << IPA_ROUTE_FRAG_DEF_PIPE_SHFT) |
         (IPA_ROUTE_DEF_RETAIN_HDR_BIT)));
    assert(ipa_regs[IPA_HW_REG_LOCAL_PKT_PROC_CNTXT_BASE / 4] ==
        0x1100u + IPA_MEM55_MODEM_PROC_CTX_OFST);
    assert(ipa_regs[(IPA_HW_REG_SRAM_BASE + IPA_MEM55_EMPTY_RULE_OFST) / 4] == 0u);
    assert(ipa_regs[(IPA_HW_REG_SRAM_BASE + 0x1100u + IPA_MEM55_V4_FLT_HASH_OFST - 4u) / 4] ==
        IPA_MEM55_SRAM_CANARY);
    assert(ipa_regs[(IPA_HW_REG_SRAM_BASE + 0x1100u + IPA_MEM55_MODEM_MEM_OFST) / 4] == 0u);

    struct ipa_ep_cfg cmd_ep = {
        .ep = IPA_EP_CMD_TX, .mode = IPA_EP_MODE_DMA, .dst_pipe = IPA_EP_LAN_RX,
        .rsrc_grp = 0u, .rsrc_grp_valid = true,
        .status_valid = true, .status_en = false, .enable = true,
    };
    assert(ipa_ep_apply(&ipa_device_ep_ops, &cmd_ep) == 0);
    assert(ipa_regs[IPA_EP_MODE(IPA_EP_CMD_TX) / 4] == 0x113u);
    assert(ipa_regs[IPA_EP_RSRC_GRP(IPA_EP_CMD_TX) / 4] == 0u);
    assert(ipa_regs[IPA_EP_CTRL(IPA_EP_CMD_TX) / 4] == 0u);
}

static void test_table_images_and_imm_cmds(void)
{
    uint8_t rt[256], flt[128], pyld[24], tre[16], stats[IPA_PER_STATS_SMEM_SIZE];
    assert(IPA_MEM55_EMPTY_LCL_TBL_ADDR == 0x10001ULL);

    uint32_t rt_sz = ipa_hw_build_empty_rt_img(rt, sizeof(rt));
    assert(rt_sz == 19u * 8u && rt_sz == IPA_MEM55_V4_RT_HASH_SIZE);
    for (unsigned i = 0; i < 19u; i++) {
        uint64_t w;
        memcpy(&w, rt + i * 8u, 8u);
        assert(w == 0x10001ULL);
    }

    uint32_t flt_sz = ipa_hw_build_empty_flt_img(flt, sizeof(flt));
    assert(flt_sz == 9u * 8u && flt_sz <= IPA_MEM55_V4_FLT_HASH_SIZE);
    uint64_t bmap;
    memcpy(&bmap, flt, 8u);
    assert(bmap == 0x94e6ULL);
    for (unsigned i = 1; i <= 8u; i++) {
        uint64_t w;
        memcpy(&w, flt + i * 8u, 8u);
        assert(w == 0x10001ULL);
    }

    assert(ipa_hw_pack_imm_hdr_init_local(pyld, 0x2000d600ULL, 0x1000u, 0x2808u) == 0);
    assert(ipa_hw_pack_imm_hdr_init_local(pyld, 0x2000d600ULL, 0x420u, 0x2808u) == 16u);
    uint64_t p0, p1, p2;
    memcpy(&p0, pyld + 0, 8u); memcpy(&p1, pyld + 8, 8u);
    assert(p0 == 0x2000d600ULL && (p1 & 0xfffULL) == 0x420u && (p1 >> 12) == 0x2808u);

    assert(ipa_hw_pack_imm_dma_shared_mem(pyld, 0x2000d600ULL, 0xd20u, 0x2c40u) == 16u);
    memcpy(&p0, pyld + 0, 8u); memcpy(&p1, pyld + 8, 8u);
    assert(((p0 >> 16) & 0xffffu) == 0xd20u && (p0 >> 32) == 0x2c40u && p1 == 0x2000d600ULL);

    assert(ipa_hw_pack_imm_fltrt_init(pyld, 0x2000d600ULL, 0x98u, 0x2588u,
        0x2000d600ULL, 0x98u, 0x2628u) == 24u);
    memcpy(&p0, pyld + 0, 8u); memcpy(&p1, pyld + 8, 8u); memcpy(&p2, pyld + 16, 8u);
    assert(p0 == 0x2000d600ULL && p2 == 0x2000d600ULL);
    assert((p1 & 0xfffULL) == 0x98u && ((p1 >> 12) & 0xffffULL) == 0x2588u);
    assert(((p1 >> 28) & 0xfffULL) == 0x98u && (p1 >> 40) == 0x2628u);

    ipa_hw_encode_imm_tre(tre, 0x2000d500ULL, IPA_IMM_OP_IP_V4_ROUTING_INIT);
    uint16_t op, flags;
    memcpy(&p0, tre + 0, 8u); memcpy(&op, tre + 8, 2u); memcpy(&flags, tre + 12, 2u);
    assert(p0 == 0x2000d500ULL && op == 7u && flags == 0x200u && tre[14] == 0x3u);

    assert(ipa_hw_init_msm_peripheral_stats(stats, sizeof(stats)) == 0);
    uint16_t cnt; uint32_t ver, first_tlv;
    memcpy(&cnt, stats + 4, 2u); memcpy(&ver, stats + 8, 4u); memcpy(&first_tlv, stats + 16, 4u);
    assert(cnt == 12u && ver == 0x00040000u && first_tlv == (1u | (4u << 16)));
}

static void test_unified_teardown_dma_retention(void)
{
    static uint8_t ring_storage[IPA_GSI_RING_MEM_SIZE];
    static uint16_t rx_slots[256], tx_slots[256];
    static bool rx_busy[8], tx_busy[16];

    memset(gsi_regs, 0, sizeof(gsi_regs));
    memset(ipa_regs, 0, sizeof(ipa_regs));
    memset(ring_storage, 0, sizeof(ring_storage));
    ipa_gsi_vbase = 1;
    ipa_reg_vbase = 1;
    ipa_gsi_ring_va = (vm_offset_t)ring_storage;
    ipa_gsi_ring_pa = 0x20000000ULL;
    ipa_power_started = false;
    ipa_gsi_dma_active = true;
    ipa_data_is_ready = true;
    tx_handler_clears = 0;
    kmem_free_calls = 0;

    assert(annibale_gsi_evt_ring_alloc(0, ipa_gsi_ring_pa + 0x8000u, 0x1000u) == 0);
    assert(annibale_gsi_channel_alloc(IPA_GSI_WAN_TX_CH, true, 0, ipa_gsi_ring_pa + 0x4000u, 0x4000u) == 0);
    assert(annibale_gsi_channel_alloc(IPA_GSI_WAN_RX_CH, false, 0, ipa_gsi_ring_pa, 0x4000u) == 0);
    assert(annibale_gsi_channel_start(IPA_GSI_WAN_TX_CH, ipa_gsi_ring_pa + 0x4000u) == 0);
    assert(annibale_gsi_channel_start(IPA_GSI_WAN_RX_CH, ipa_gsi_ring_pa) == 0);

    ipa_rx_ring = (struct ipa_rx_ring){
        .evt_va = ring_storage + 0x8000u, .evt_pa = ipa_gsi_ring_pa + 0x8000u, .evt_len = 0x1000u, .evt_id = 0,
        .xfer_va = ring_storage, .xfer_pa = ipa_gsi_ring_pa, .xfer_len = 0x1000u, .ch_id = IPA_GSI_WAN_RX_CH,
        .pool_va = ring_storage + 0x9000u, .pool_pa = ipa_gsi_ring_pa + 0x9000u,
        .buf_stride = 256u, .buf_cap = 256u, .buf_count = 8u,
        .slot_buf = rx_slots, .buf_busy = rx_busy,
    };
    ipa_tx_ring = (struct ipa_tx_ring){
        .xfer_va = ring_storage + 0x4000u, .xfer_pa = ipa_gsi_ring_pa + 0x4000u, .xfer_len = 0x1000u, .ch_id = IPA_GSI_WAN_TX_CH,
        .pool_va = ring_storage + 0x10000u, .pool_pa = ipa_gsi_ring_pa + 0x10000u,
        .buf_stride = 256u, .buf_cap = 256u, .buf_count = 16u,
        .slot_buf = tx_slots, .buf_busy = tx_busy,
    };
    assert(ipa_rx_ring_reset(&ipa_rx_ring) == 0 && ipa_tx_ring_reset(&ipa_tx_ring) == 0);
    assert(ipa_rx_post_initial(&ipa_rx_ring) == 8u);
    assert(ipa_gsi_evt_poll(&ipa_rx_ring, NULL, &ipa_data_dispatch) == 0);
    uint8_t pkt[16] = {1, 2, 3};
    assert(ipa_tx_submit(&ipa_tx_ring, pkt, sizeof(pkt)) == 0);
    /* Post TX completion event so drain recycles the in-flight TX without replenishing RX. */
    uint8_t *ev = ring_storage + 0x8000u;
    uint64_t tx_tre_pa = ipa_gsi_ring_pa + 0x4000u;
    uint16_t ev_len = 16u;
    memcpy(ev + 0, &tx_tre_pa, 8u); memcpy(ev + 8, &ev_len, 2u);
    ev[11] = IPA_GSI_EVT_EOB; ev[14] = 0x2u; ev[15] = IPA_GSI_WAN_TX_CH;
    uint64_t ev_rp = ipa_gsi_ring_pa + 0x8010u;
    gsi_regs[GSI_REG_EV_CNTXT_4(0) / 4] = (uint32_t)ev_rp;
    gsi_regs[GSI_REG_EV_CNTXT_5(0) / 4] = (uint32_t)(ev_rp >> 32);

    /* Case 1: hardware channel stop fails -> DMA memory MUST be retained and return_safe stays false. */
    gsi_stop_ok = false;
    ipa_data_gsi_teardown(true, false);
    assert(!ipa_data_is_ready && tx_handler_clears == 1);
    assert(ipa_tx_ring.inflight == 0);
    assert(ipa_regs[IPA_EP_CTRL(IPA_EP_WAN_TX) / 4] == IPA_EP_CTRL_DELAY_BMSK);
    assert(ipa_regs[IPA_EP_CTRL(IPA_EP_WAN_RX) / 4] == IPA_EP_CTRL_DELAY_BMSK);
    assert(ipa_regs[IPA_EP_CTRL(IPA_EP_CMD_TX) / 4] == IPA_EP_CTRL_DELAY_BMSK);
    assert(ipa_gsi_dma_active && !annibale_ipa_return_safe());
    assert(kmem_free_calls == 0 && ipa_gsi_ring_va != 0);
    /* Shared event ring 0 must remain allocated while any channel failed to stop. */
    assert(annibale_gsi_chstate(GSI_REG_EV_CNTXT_0(0)) == GSI_STATE_ALLOCATED);

    /* Case 2: hardware confirms channel + event-ring stop -> DMA cleared and ring freed when requested. */
    gsi_stop_ok = true;
    ipa_data_gsi_teardown(true, false);
    assert(!ipa_gsi_dma_active && annibale_ipa_return_safe());
    assert(kmem_free_calls == 1 && ml_unmap_calls == 0 && ipa_gsi_ring_va == 0);
    assert(annibale_gsi_chstate(GSI_REG_EV_CNTXT_0(0)) == GSI_STATE_NOT_ALLOCATED);

    /* Case 3: lowdma-backed ring unmaps via ml_io_unmap once hardware stop is confirmed. */
    ipa_gsi_ring_va = (vm_offset_t)ring_storage;
    ipa_gsi_ring_pa = 0xcf6c0000ULL;
    ipa_gsi_ring_from_lowdma = true;
    ipa_gsi_dma_active = true;
    ipa_data_gsi_teardown(true, false);
    assert(!ipa_gsi_dma_active && !ipa_gsi_ring_from_lowdma && ml_unmap_calls == 1 && kmem_free_calls == 1);
}

static const uint8_t *find_tlv(const uint8_t *pkt, size_t len, uint8_t target, uint16_t *tlen_out)
{
    assert(len >= 7u && 7u + ipa_qmi_get16(pkt + 5u) == len);
    size_t off = 7u;
    while (off < len) {
        assert(len - off >= 3u);
        uint8_t t = pkt[off];
        uint16_t tl = ipa_qmi_get16(pkt + off + 1u);
        off += 3u;
        assert(tl <= len - off);
        if (t == target) {
            *tlen_out = tl;
            return pkt + off;
        }
        off += tl;
    }
    return NULL;
}

static void test_qmi_init_modem_encoding(void)
{
    uint8_t buf[QMI_IPA_TX_BUF_MAX];
    struct ipa_qmi_init_params p = {
        .smem_restr_bytes = 0x1100u,
        .wan_cons_ep = IPA_EP_WAN_RX,
        .q6_smem_size = IPA_Q6_SMEM_SIZE,
        .per_stats_smem_pa = 0x81d40000u,
        .per_stats_smem_size = IPA_PER_STATS_SMEM_SIZE,
        .is_ssr_bootup = false,
    };
    size_t n = ipa_qmi_encode_init_modem_req(3u, &p, buf, sizeof(buf));
    assert(n > 7u && buf[0] == 0x00u);
    assert(ipa_qmi_get16(buf + 1u) == 3u && ipa_qmi_get16(buf + 3u) == QMI_IPA_INIT_MODEM_DRIVER_V01);

    uint16_t tl = 0;
    const uint8_t *v;
    v = find_tlv(buf, n, 0x10u, &tl); assert(v && tl == 4u && ipa_qmi_get32(v) == 2u);
    v = find_tlv(buf, n, 0x11u, &tl);
    assert(v && tl == 8u && ipa_qmi_get32(v) == 0x1100u + 0x1708u &&
        ipa_qmi_get32(v + 4u) == 0x1100u + 0x1708u + 0x240u - 1u);
    v = find_tlv(buf, n, 0x12u, &tl);
    assert(v && tl == 8u && ipa_qmi_get32(v) == 0x1100u + 0x1528u && ipa_qmi_get32(v + 4u) == 10u);
    v = find_tlv(buf, n, 0x16u, &tl);
    assert(v && tl == 8u && ipa_qmi_get32(v) == 0x1100u + 0x3938u && ipa_qmi_get32(v + 4u) == 0x0d48u);
    v = find_tlv(buf, n, 0x17u, &tl); assert(v && tl == 4u && ipa_qmi_get32(v) == 24u);
    assert(find_tlv(buf, n, 0x18u, &tl) == NULL);
    v = find_tlv(buf, n, 0x23u, &tl);
    assert(v && tl == 10u && ipa_qmi_get32(v) == 0x2cd0u &&
        ipa_qmi_get32(v + 4u) == 68u * 16u && v[8] == 128u && v[9] == 195u);
    v = find_tlv(buf, n, 0x24u, &tl);
    assert(v && tl == 8u && ipa_qmi_get32(v) == 0u && ipa_qmi_get32(v + 4u) == 0xd800u);
    v = find_tlv(buf, n, 0x25u, &tl);
    assert(v && tl == 8u && ipa_qmi_get32(v) == 0x81d40000u && ipa_qmi_get32(v + 4u) == 2048u);

    p.is_ssr_bootup = true;
    p.per_stats_smem_pa = 0u;
    n = ipa_qmi_encode_init_modem_req(4u, &p, buf, sizeof(buf));
    v = find_tlv(buf, n, 0x18u, &tl); assert(v && tl == 1u && v[0] == 1u);
    assert(find_tlv(buf, n, 0x25u, &tl) == NULL);
}

static void test_qmi_state_machine_and_filter_echo(void)
{
    struct ipa_qmi_state s;
    struct ipa_qmi_out_msg out;
    struct ipa_qmi_init_params p = {
        .smem_restr_bytes = 0x1100u, .wan_cons_ep = 24u, .q6_smem_size = 0xd800u,
    };

    ipa_qmi_reset(&s);
    s.master_ready = true;
    ipa_qmi_modem_server_cb(&s, true, QMI_SVC_IPA, 2u, 7u, 55u);
    assert(!s.modem_srv_present);
    ipa_qmi_modem_server_cb(&s, true, QMI_SVC_IPA, 1u, 0u, 55u);
    assert(!s.modem_srv_present);
    ipa_qmi_modem_server_cb(&s, true, QMI_SVC_IPA, 2u, 0u, 55u);
    assert(s.modem_srv_present && s.modem_srv_port == 55u);

    assert(ipa_qmi_queue_init_modem(&s, &p));
    assert(ipa_qmi_pop_out(&s, &out) && !out.via_server && out.port == 55u);
    assert(ipa_qmi_get16(out.buf + 3u) == QMI_IPA_INIT_MODEM_DRIVER_V01);
    uint16_t init_txn = ipa_qmi_get16(out.buf + 1u);

    uint8_t ind_reg[] = { 0x00, 9, 0, 0x20, 0, 4, 0, 0x10, 1, 0, 1 };
    ipa_qmi_server_rx(&s, 0u, 77u, ind_reg, sizeof(ind_reg));
    assert(ipa_qmi_pop_out(&s, &out) && out.via_server && out.port == 77u);
    assert(out.buf[0] == 0x02u && ipa_qmi_get16(out.buf + 1u) == 9u);
    assert(!ipa_qmi_pop_out(&s, &out) && !s.master_ind_sent && !ipa_qmi_handshake_ready(&s));

    uint8_t init_resp[] = {
        0x02, (uint8_t)(init_txn + 1u), 0, 0x21, 0, 11, 0,
        0x02, 4, 0, 0, 0, 0, 0,
        0x12, 1, 0, 1,
    };
    ipa_qmi_client_rx(&s, 0u, 55u, init_resp, sizeof(init_resp));
    assert(!s.init_resp_ok);
    init_resp[1] = (uint8_t)init_txn;
    ipa_qmi_client_rx(&s, 0u, 55u, init_resp, sizeof(init_resp));
    assert(s.init_resp_ok && s.modem_init_pending && s.master_ind_sent);
    assert(ipa_qmi_pop_out(&s, &out) && out.via_server && out.port == 77u);
    assert(out.buf[0] == 0x04u && ipa_qmi_get16(out.buf + 3u) == QMI_IPA_MASTER_DRIVER_INIT_COMPLETE_V01);
    assert(!ipa_qmi_handshake_ready(&s));

    uint8_t cmplt_req[] = { 0x00, 12, 0, 0x35, 0, 4, 0, 0x01, 1, 0, 1 };
    ipa_qmi_server_rx(&s, 0u, 77u, cmplt_req, sizeof(cmplt_req));
    assert(ipa_qmi_pop_out(&s, &out) && out.buf[0] == 0x02u && ipa_qmi_get16(out.buf + 3u) == 0x0035u);
    assert(ipa_qmi_handshake_ready(&s));

    uint8_t flt_req[7 + 3 + 1 + 2 * 24];
    memset(flt_req, 0, sizeof(flt_req));
    flt_req[0] = 0x00; flt_req[1] = 21; flt_req[3] = 0x23;
    ipa_qmi_put16(flt_req + 5, 3 + 1 + 2 * 24);
    flt_req[7] = 0x15; ipa_qmi_put16(flt_req + 8, 1 + 2 * 24);
    flt_req[10] = 2;
    ipa_qmi_put32(flt_req + 11 + 24 - 5, 0x11223344u);
    ipa_qmi_put32(flt_req + 11 + 48 - 5, 0x55667788u);
    ipa_qmi_server_rx(&s, 0u, 77u, flt_req, sizeof(flt_req));
    assert(ipa_qmi_pop_out(&s, &out) && out.via_server);
    uint16_t rl = 0;
    const uint8_t *rids = find_tlv(out.buf, out.len, 0x11u, &rl);
    assert(rids && rl == 9u && rids[0] == 2u);
    assert(ipa_qmi_get32(rids + 1u) == 0x11223344u && ipa_qmi_get32(rids + 5u) == 0x55667788u);

    uint8_t notif_req[] = { 0x00, 22, 0, 0x24, 0, 0, 0 };
    ipa_qmi_server_rx(&s, 0u, 77u, notif_req, sizeof(notif_req));
    assert(ipa_qmi_pop_out(&s, &out) && ipa_qmi_get16(out.buf + 3u) == 0x0024u &&
        ipa_qmi_get16(out.buf + 10u) == 0u);
    uint8_t cfg_req[] = { 0x00, 23, 0, 0x27, 0, 0, 0 };
    ipa_qmi_server_rx(&s, 0u, 77u, cfg_req, sizeof(cfg_req));
    assert(ipa_qmi_pop_out(&s, &out) && ipa_qmi_get16(out.buf + 3u) == 0x0027u &&
        ipa_qmi_get16(out.buf + 10u) == 0u);
    uint8_t unk_req[] = { 0x00, 24, 0, 0x99, 0, 0, 0 };
    ipa_qmi_server_rx(&s, 0u, 77u, unk_req, sizeof(unk_req));
    assert(ipa_qmi_pop_out(&s, &out) && ipa_qmi_get16(out.buf + 10u) == 1u &&
        ipa_qmi_get16(out.buf + 12u) == QMI_IPA_ERR_NOT_SUPPORTED_V01);

    ipa_qmi_reset(&s);
    s.master_ready = true;
    ipa_qmi_modem_server_cb(&s, true, QMI_SVC_IPA, 2u, 0u, 60u);
    assert(ipa_qmi_queue_init_modem(&s, &p) && ipa_qmi_pop_out(&s, &out));
    uint8_t fast_resp[] = { 0x02, 1, 0, 0x21, 0, 7, 0, 0x02, 4, 0, 0, 0, 0, 0 };
    ipa_qmi_client_rx(&s, 0u, 60u, fast_resp, sizeof(fast_resp));
    assert(s.init_resp_ok && !s.master_ind_sent && ipa_qmi_handshake_ready(&s));
    ipa_qmi_server_rx(&s, 0u, 88u, ind_reg, sizeof(ind_reg));
    assert(ipa_qmi_pop_out(&s, &out) && out.buf[0] == 0x02u);
    assert(ipa_qmi_pop_out(&s, &out) && out.buf[0] == 0x04u && s.master_ind_sent);
    assert(ipa_qmi_handshake_ready(&s));
}

static void test_split_stage15_prep_and_stage18_imm_cmds(void)
{
    static uint8_t ring_storage[IPA_GSI_RING_MEM_SIZE];
    static uint16_t rx_slots[256];
    static bool rx_busy[8];
    static const uint16_t expected_ops[6] = {
        IPA_IMM_OP_HDR_INIT_LOCAL, IPA_IMM_OP_DMA_SHARED_MEM,
        IPA_IMM_OP_IP_V4_ROUTING_INIT, IPA_IMM_OP_IP_V6_ROUTING_INIT,
        IPA_IMM_OP_IP_V4_FILTER_INIT, IPA_IMM_OP_IP_V6_FILTER_INIT,
    };

    memset(gsi_regs, 0, sizeof(gsi_regs));
    memset(ipa_regs, 0, sizeof(ipa_regs));
    memset(ring_storage, 0, sizeof(ring_storage));
    ipa_regs[IPA_HW_REG_COMP_CFG / 4] = 1u;
    ipa_sram_cfg = (struct ipa_sram_info){ .ipa_version = 0x525b02u, .smem_sz = 0x5000u, .smem_restr_bytes = 0u };
    ipa_gsi_vbase = 1;
    ipa_reg_vbase = 1;
    ipa_gsi_ring_va = (vm_offset_t)ring_storage;
    ipa_gsi_ring_pa = 0xcf6c0000ULL;
    sim_ring_va = ring_storage;
    sim_ring_pa = ipa_gsi_ring_pa;
    sim_cmd_rp = ipa_gsi_ring_pa + IPA_GSI_CMD_RING_OFF;
    sim_ev_rp = ipa_gsi_ring_pa + 0x8000u;
    seen_cmd_n = 0;
    cmd_db0_writes = 0;
    auto_complete_cmd = true;

    assert(annibale_gsi_evt_ring_alloc(0, sim_ev_rp, 0x1000u) == 0);
    ipa_rx_ring = (struct ipa_rx_ring){
        .evt_va = ring_storage + 0x8000u, .evt_pa = sim_ev_rp, .evt_len = 0x1000u, .evt_id = 0,
        .xfer_va = ring_storage, .xfer_pa = ipa_gsi_ring_pa, .xfer_len = 0x1000u, .ch_id = IPA_GSI_WAN_RX_CH,
        .pool_va = ring_storage + 0x9000u, .pool_pa = ipa_gsi_ring_pa + 0x9000u,
        .buf_stride = 256u, .buf_cap = 256u, .buf_count = 8u,
        .slot_buf = rx_slots, .buf_busy = rx_busy,
    };
    assert(ipa_rx_ring_reset(&ipa_rx_ring) == 0);

    /* Sub-stage 15: core/SRAM init + CMD endpoint apply + ch 12 ALLOCATED only, zero doorbells. */
    assert(ipa_data_prep_hw_and_cmd_pipe(IPA_GSI_WAN_EVT_RING) == 0);
    assert(annibale_gsi_chstate(GSI_REG_CH_CNTXT_0(IPA_GSI_CMD_TX_CH)) == GSI_STATE_ALLOCATED);
    assert(cmd_db0_writes == 0 && seen_cmd_n == 0);
    assert(ipa_regs[IPA_EP_MODE(IPA_EP_CMD_TX) / 4] == 0x113u);

    /* Sub-stage 18: ch 12 START (no empty-ring DOORBELL_0) + 6 immediate commands + teardown. */
    assert(ipa_data_run_imm_cmds() == 0);
    assert(cmd_db0_writes == 6u && seen_cmd_n == 6u);
    for (unsigned i = 0; i < 6u; i++) {
        assert(seen_cmd_opcodes[i] == expected_ops[i]);
    }
    assert(annibale_gsi_chstate(GSI_REG_CH_CNTXT_0(IPA_GSI_CMD_TX_CH)) == GSI_STATE_NOT_ALLOCATED);
    assert(ipa_regs[IPA_EP_CTRL(IPA_EP_CMD_TX) / 4] == IPA_EP_CTRL_DELAY_BMSK);
    auto_complete_cmd = false;
}


enum ssr_case { SSR_OK, SSR_STALE_TAG, SSR_BAD_TX, SSR_BLOCKED };
static enum ssr_case ssr_case;
static unsigned ee_count, cmd_slot, cmd_chains, ev_slot, num_tables, close_count, status_mask;
static bool cache_flushed, full_clear, packet_init, tag_status;

static void post_ssr_event(unsigned channel, uint64_t ptr, uint16_t len, uint8_t code)
{
    uint8_t *e = ipa_lan_ring.evt_va + ev_slot * 16u;
    memcpy(e, &ptr, 8);
    memcpy(e + 8, &len, 2);
    e[11] = code;
    e[14] = 2;
    e[15] = (uint8_t)channel;
    uint64_t rp = ipa_lan_ring.evt_pa + (++ev_slot * 16u);
    gsi_regs[GSI_REG_EV_CNTXT_4(1) / 4] = (uint32_t)rp;
    gsi_regs[GSI_REG_EV_CNTXT_5(1) / 4] = (uint32_t)(rp >> 32);
}

static void fill_status(uint8_t *buf, uint64_t payload)
{
    memset(buf, 0, 40u);
    buf[0] = 1u; buf[2] = 0x10u; buf[4] = 8u; buf[6] = 14u; buf[30] = 17u;
    uint64_t tag = 0x57831603ULL << 16;
    memcpy(buf + 16, &tag, 8);
    memcpy(buf + 32, &payload, 8);
}

static void ssr_desc(uint16_t op, uint64_t lo, uint64_t hi)
{
    if (op == 12) {
        unsigned reg = (lo >> 16) & 0xffffu, value = lo >> 32;
        if (reg == 0x6b0) {
            assert(value == (1u << 23) && hi == 0xffffffffu);
            close_count++;
        } else if (reg == 0x404) {
            assert(value == 0x11 && hi == 0x11 && num_tables == 32);
            cache_flushed = true;
        } else {
            assert(cache_flushed && value == 0 && hi == 0xffffffffu);
            assert(reg >= 0x1040 && reg <= 0x17c0 && (reg - 0x1040) % 0x80 == 0);
            status_mask |= 1u << ((reg - 0x1040) / 0x80);
        }
    } else if (op == 19) {
        static const unsigned bases[] = { 0x1288, 0x1388, 0x1308, 0x1408, 0x1488, 0x15c8, 0x1528, 0x1668 };
        static const unsigned flt_slots[] = { 1, 3, 4, 5, 6, 7, 8 };
        assert(cmd_chains < 8 && hi == ipa_gsi_ring_pa + 0xd600u);
        unsigned addr = bases[cmd_chains] + (cmd_chains < 4 ? 8u * flt_slots[num_tables % 7] : 0u);
        unsigned len = cmd_chains < 4 ? 8u : 88u;
        assert(lo == (((uint64_t)addr << 32) | ((uint64_t)len << 16)));
        for (unsigned i = 0; i < len; i += 8) {
            uint64_t entry;
            memcpy(&entry, (void *)(ipa_gsi_ring_va + 0xd600u + i), 8);
            assert(entry == 0x10001u);
        }
        num_tables++;
    } else if (op == 0x40c) {
        assert(cache_flushed && !lo && !hi && status_mask == 0xb024u && close_count == 11);
        full_clear = true;
    } else if (op == 16) {
        assert(full_clear && lo == 17u);
        packet_init = true;
    } else {
        assert(packet_init && op == 20 && lo == (0x57831603ULL << 16));
        tag_status = true;
    }
}

static void ssr_write(uint32_t off, uint32_t v)
{
    assert(off < 0x26000u);
    if (off == GSI_REG_EE_GENERIC_CMD) {
        static const unsigned ch[] = { 0, 1, 2, 8 };
        unsigned op = ee_count < 4 ? 3 : ee_count < 8 ? 4 : 1;
        unsigned channel = ee_count < 8 ? ch[ee_count % 4] : ee_count - 8;
        assert(ee_count < 17 && v == (0x2000u | (channel << 5) | op));
        if (op == 3) assert(cmd_chains == 0);
        if (op == 4) assert(cmd_chains == (ssr_case == SSR_BAD_TX ? 1u : 10u));
        assert(annibale_gsi_chstate(GSI_REG_CH_CNTXT_0(14)) == GSI_STATE_STARTED);
        gsi_regs[GSI_REG_CNTXT_SCRATCH_0 / 4] = 1u << 5;
        ee_count++;
    } else if (off == GSI_REG_CH_CMD && v >> 24 == GSI_CMD_STOP) {
        assert(ee_count == 17);
    } else if (off == GSI_REG_CH_DOORBELL_0(12)) {
        assert(ee_count == 4);
        for (unsigned i = 0; i < 15; i++) {
            uint8_t *tre = (uint8_t *)ipa_gsi_ring_va + 0xd400u + cmd_slot * 16u;
            uint64_t ptr, lo, hi;
            uint16_t op, flags;
            memcpy(&ptr, tre, 8); memcpy(&op, tre + 8, 2); memcpy(&flags, tre + 12, 2);
            assert(ptr == ipa_gsi_ring_pa + 0xd500u + cmd_slot * 16u);
            uint8_t *pyld = (uint8_t *)ipa_gsi_ring_va + (ptr - ipa_gsi_ring_pa);
            memcpy(&lo, pyld, 8); memcpy(&hi, pyld + 8, 8);
            if (tre[14] == 3) {
                ssr_desc(op, lo, hi);
            } else {
                assert(tre[14] == 2 && flags == 0x200 && tag_status && op == 8 && lo != 0);
                fill_status(ipa_lan_ring.pool_va, ssr_case == SSR_STALE_TAG ? lo - 1 : lo);
                post_ssr_event(14, ipa_lan_ring.xfer_pa, 40, IPA_GSI_EVT_EOT);
            }
            uint64_t done = ipa_gsi_ring_pa + 0xd400u + cmd_slot * 16u;
            cmd_slot = (cmd_slot + 1) % 16u;
            if (flags == 0x200) {
                assert(v == ipa_gsi_ring_pa + 0xd400u + cmd_slot * 16u);
                post_ssr_event(12, done, 0, ssr_case == SSR_BAD_TX ? 0x10 : IPA_GSI_EVT_EOT);
                cmd_chains++;
                return;
            }
            assert(flags == 1);
        }
        assert(0);
    }
}

static void test_lan_ssr(enum ssr_case which)
{
    static uint8_t arena[IPA_GSI_RING_MEM_SIZE];
    memset(arena, 0, sizeof(arena));
    memset(gsi_regs, 0, sizeof(gsi_regs));
    ipa_sram_cfg = (struct ipa_sram_info){ .smem_sz = 0x5000u };
    ipa_gsi_ring_va = (uintptr_t)arena;
    ipa_gsi_ring_pa = 0xcf6a0000u;
    ipa_q6_halt_arg = 1;
    ipa_gsi_vbase = ipa_reg_vbase = 1;
    ipa_bringup_state.imm_ready = true;
    ipa_power_started = ipa_gsi_dma_active = true;
    assert(ipa_lan_start() == 0 && ipa_lan_owned && ipa_lan_ring.posted == 3);
    assert(gsi_regs[GSI_REG_CH_CNTXT_1(14) / 4] == 0x01000400u);
    assert(gsi_regs[GSI_REG_CH_CNTXT_1(12) / 4] == 0x01000100u);
    assert(ipa_regs[IPA_EP_STATUS(17) / 4] == 1 && ipa_regs[IPA_EP_CTRL(17) / 4] == 0);
    ssr_case = which;
    gsi_stop_ok = which != SSR_BLOCKED;
    ee_count = cmd_slot = cmd_chains = ev_slot = num_tables = close_count = status_mask = 0;
    cache_flushed = full_clear = packet_init = tag_status = false;
    ssr_test = true;
    int rc = ipa_data_gsi_teardown(false, true);
    ssr_test = false;
    assert(ee_count == 17u && ipa_lan_rx.expected == 0);
    if (which == SSR_BLOCKED) {
        assert(rc == -EBUSY && ipa_gsi_dma_active && ipa_lan_owned);
        assert(annibale_gsi_chstate(GSI_REG_EV_CNTXT_0(1)) == GSI_STATE_ALLOCATED);
        gsi_stop_ok = true;
        assert(ipa_data_gsi_teardown(false, false) == 0);
    } else {
        assert(rc == (which == SSR_OK ? 0 : which == SSR_STALE_TAG ? -ETIMEDOUT : -EIO));
    }
    assert(!ipa_gsi_dma_active && !ipa_lan_owned);
    assert(annibale_gsi_chstate(GSI_REG_EV_CNTXT_0(1)) == GSI_STATE_NOT_ALLOCATED);
    assert(annibale_gsi_chstate(GSI_REG_CH_CNTXT_0(14)) == GSI_STATE_NOT_ALLOCATED);
    assert(annibale_gsi_chstate(GSI_REG_CH_CNTXT_0(12)) == GSI_STATE_NOT_ALLOCATED);
}

static void test_lan_framing(void)
{
    uint8_t data[108] = { 0 };
    data[0] = 1; data[4] = 5; data[30] = 24; /* status only */
    data[32] = 1; data[36] = 3; data[62] = 17; /* three bytes + padding */
    fill_status(data + 68, 23);
    ipa_lan_rx.expected = 23;
    ipa_lan_rx.matched = false;
    ipa_lan_feed(data, 48);
    ipa_lan_feed(data + 48, 56);
    assert(!ipa_lan_rx.matched);
    ipa_lan_feed(data + 104, 4);
    assert(ipa_lan_rx.matched);
}

int main(void)
{
    test_sram_validation_and_init();
    test_table_images_and_imm_cmds();
    test_split_stage15_prep_and_stage18_imm_cmds();
    test_unified_teardown_dma_retention();
    test_qmi_init_modem_encoding();
    test_qmi_state_machine_and_filter_echo();
    test_lan_ssr(SSR_OK);
    test_lan_ssr(SSR_STALE_TAG);
    test_lan_ssr(SSR_BAD_TX);
    test_lan_ssr(SSR_BLOCKED);
    test_lan_framing();
    printf("PASS: IPA 5.5 0x03f40000 SRAM/core/imm-cmd layout, unified GSI teardown DMA retention, and QMI 0x31 FSM\n");
    return 0;
}
'''

with tempfile.TemporaryDirectory() as tmp:
    source = Path(tmp) / "test.c"
    exe = source.with_suffix("")
    data_src = (source_dir / "annibale_ipa_data.inc").read_text()
    smem_src = (source_dir / "annibale_ipa_smem_cmd.inc").read_text()
    cmd_pipe = smem_src[smem_src.index("struct ipa_cmd_wait_ctx {"):smem_src.index("static int\nipa_data_gsi_prep(void)")]
    code = (HARNESS
            .replace("__RETURN_SAFE__", extract(data_src, "annibale_ipa_return_safe(void)"))
            .replace("__TEARDOWN__", extract(data_src, "ipa_data_gsi_teardown(bool free_ring_if_stopped, bool q6)"))
            .replace("__CMD_PIPE__", cmd_pipe))
    source.write_text(code)
    subprocess.run(["clang", "-std=c17", "-Wall", "-Wextra", "-Werror",
                    "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                    "-I", str(source_dir), str(source), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
