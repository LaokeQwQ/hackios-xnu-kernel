#!/usr/bin/env python3
"""Exercise the GSI 5.5 AP-EE register transport against a simulated register file."""
from pathlib import Path
import subprocess
import tempfile

source_dir = Path(__file__).resolve().parents[2] / "xnu/files/bsd/dev/annibale"
HARNESS = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define IPA_GSI_HOST_TEST 1
typedef uintptr_t vm_offset_t;
#include "annibale_ipa_gsi.inc"
/*__RING_LAYOUT__*/
/*__LOWDMA_PICK__*/

static uint32_t regs[0x30000 / 4];
static bool alloc_complete = true;
static bool teardown_complete = true;
static unsigned stop_in_proc_polls;
static uint32_t wr_off[256]; static uint32_t wr_val[256]; static unsigned wr_n;
static void set_state(uint32_t off, uint32_t st)
{
    uint32_t *r = &regs[off / 4];
    *r = (*r & ~(GSI_CHSTATE_MASK << GSI_CHSTATE_SHIFT)) | (st << GSI_CHSTATE_SHIFT);
}
uint32_t ipa_gsi_host_rd(uint32_t off)
{
    assert(off >= GSI_EE0_MIN_OFF && off % 4 == 0 && off < sizeof(regs));
    uint32_t v = regs[off / 4];
    if (stop_in_proc_polls > 0 &&
        off >= 0x14000 && off < 0x14000 + 0x80 * 36 && (off - 0x14000) % 0x80 == 0 &&
        ((v >> GSI_CHSTATE_SHIFT) & GSI_CHSTATE_MASK) == GSI_STATE_STOP_IN_PROC) {
        if (--stop_in_proc_polls == 0) {
            set_state(off, GSI_STATE_STOPPED);
        }
    }
    return v;
}
void ipa_gsi_host_wr(uint32_t off, uint32_t v)
{
    assert(off >= GSI_EE0_MIN_OFF && off % 4 == 0 && off < sizeof(regs));
    assert(wr_n < 256); wr_off[wr_n] = off; wr_val[wr_n] = v; wr_n++;
    /* chstate is a read-only hardware status field: context writes do not clear it. */
    if (off >= 0x14000 && off < 0x14000 + 0x80 * 36 && (off - 0x14000) % 0x80 == 0)
        v = (v & ~(GSI_CHSTATE_MASK << GSI_CHSTATE_SHIFT)) |
            (regs[off / 4] & (GSI_CHSTATE_MASK << GSI_CHSTATE_SHIFT));
    if (off >= 0x1c000 && off < 0x1c000 + 0x80 * 31 && (off - 0x1c000) % 0x80 == 0)
        v = (v & ~(GSI_CHSTATE_MASK << GSI_CHSTATE_SHIFT)) |
            (regs[off / 4] & (GSI_CHSTATE_MASK << GSI_CHSTATE_SHIFT));
    regs[off / 4] = v;
    if (off == GSI_REG_CH_CMD) {
        uint8_t op = (uint8_t)(v >> 24), ch = (uint8_t)(v & 0xff);
        if (op == GSI_CMD_ALLOCATE && alloc_complete)
            set_state(GSI_REG_CH_CNTXT_0(ch), GSI_STATE_ALLOCATED);
        else if (op == GSI_CMD_START && alloc_complete)
            set_state(GSI_REG_CH_CNTXT_0(ch), GSI_STATE_STARTED);
        else if (op == GSI_CMD_STOP && teardown_complete)
            set_state(GSI_REG_CH_CNTXT_0(ch),
                stop_in_proc_polls > 0 ? GSI_STATE_STOP_IN_PROC : GSI_STATE_STOPPED);
        else if (op == GSI_CMD_RESET && teardown_complete)
            set_state(GSI_REG_CH_CNTXT_0(ch), GSI_STATE_ALLOCATED);
        else if (op == GSI_CMD_DE_ALLOC && teardown_complete)
            set_state(GSI_REG_CH_CNTXT_0(ch), GSI_STATE_NOT_ALLOCATED);
    }
    if (off == GSI_REG_EV_CH_CMD) {
        uint8_t op = (uint8_t)(v >> 24), ev = (uint8_t)(v & 0xff);
        if (op == GSI_CMD_ALLOCATE && alloc_complete)
            set_state(GSI_REG_EV_CNTXT_0(ev), GSI_STATE_ALLOCATED);
        else if (op == GSI_CMD_RESET && teardown_complete)
            set_state(GSI_REG_EV_CNTXT_0(ev), GSI_STATE_ALLOCATED);
        else if (op == GSI_CMD_DE_ALLOC && teardown_complete)
            set_state(GSI_REG_EV_CNTXT_0(ev), GSI_STATE_NOT_ALLOCATED);
    }
}
static int find_wr(uint32_t off)
{ for (unsigned i = 0; i < wr_n; i++) if (wr_off[i] == off) return (int)i; return -1; }

static void test_wan_layout(void)
{
    uint64_t base = 0x20000000ULL, picked = 0;
    assert((base + IPA_GSI_RX_RING_OFF) % IPA_GSI_XFER_RING_LEN == 0);
    assert((base + IPA_GSI_TX_RING_OFF) % IPA_GSI_XFER_RING_LEN == 0);
    assert((base + IPA_GSI_EVT_RING_OFF) % IPA_GSI_EVT_RING_LEN == 0);
    /* Real K90 lowdma=0xc7722000 lowdma_mb=128 -> [0xcf6c0000, 0xcf6e0000): non-overlapping & 128 KiB-aligned. */
    assert(ipa_gsi_lowdma_pick(0xc7722000ULL, 128ULL, &picked) && picked == 0xcf6c0000ULL);
    assert(ipa_gsi_ring_valid(picked + IPA_GSI_RX_RING_OFF, IPA_GSI_XFER_RING_LEN));
    assert(ipa_gsi_ring_valid(picked + IPA_GSI_TX_RING_OFF, IPA_GSI_XFER_RING_LEN));
    assert(ipa_gsi_ring_valid(picked + IPA_GSI_EVT_RING_OFF, IPA_GSI_EVT_RING_LEN));
    assert(ipa_gsi_ring_valid(picked + IPA_GSI_CMD_RING_OFF, 0x100u));
    assert(picked >= 0xcf500000ULL && picked >= 0xcf67f000ULL && picked + IPA_GSI_RING_MEM_SIZE <= 0xcf6f2000ULL);
    assert(!ipa_gsi_lowdma_pick(0ULL, 128ULL, &picked));
    assert(!ipa_gsi_lowdma_pick(0xc7722000ULL, 32ULL, &picked));
    assert(!ipa_gsi_lowdma_pick(0xf8000000ULL, 256ULL, &picked));
    wr_n = 0;
    assert(annibale_gsi_channel_alloc(1, false, 0, base + 0x1000, 0x4000) == EINVAL);
    assert(annibale_gsi_channel_alloc(11, true, 0, base + 0x5000, 0x4000) == EINVAL);
    assert(annibale_gsi_evt_ring_alloc(0, base + 0x800, 0x1000) == EINVAL);
    assert(annibale_gsi_evt_ring_alloc(0, base + 0x100, 0x110) == EINVAL);
    assert(annibale_gsi_channel_alloc(1, false, 0, base, 0x100000) == EINVAL);
    assert(wr_n == 0);
}

static void test_gsi55_ee0_offsets(void)
{
    /* Exact K90 gsim.ko gsihal_reg_objs row 12 (GSI_VER_5_5) EE 0 offsets; < 0x14000 is TZ-owned. */
    assert(GSI_REG_STATUS == 0x25000u);
    assert(GSI_REG_CH_CMD == 0x25008u && GSI_REG_EV_CH_CMD == 0x25010u);
    assert(GSI_REG_HW_PARAM_2 == 0x25040u && GSI_REG_HW_PARAM_4 == 0x25050u);
    assert(GSI_REG_SW_VERSION == 0x25044u);
    assert(GSI_REG_CNTXT_TYPE_IRQ == 0x25080u);
    assert(GSI_REG_SRC_GSI_CH_IRQ == 0x25090u && GSI_REG_SRC_GSI_CH_IRQ_CLR == 0x25098u);
    assert(GSI_REG_SRC_EV_CH_IRQ == 0x2509cu && GSI_REG_SRC_EV_CH_IRQ_CLR == 0x250a4u);
    assert(GSI_REG_CNTXT_INTSET == 0x25220u);
    assert(GSI_REG_CNTXT_MSI_BASE_LSB == 0x25230u && GSI_REG_CNTXT_MSI_BASE_MSB == 0x25234u);
    assert(GSI_REG_ERROR_LOG == 0x25240u && GSI_REG_CNTXT_SCRATCH_0 == 0x25400u);
}

static void test_evt_ring(void)
{
    uint64_t base = 0x12345000ULL;
    for (unsigned w = 8; w <= 13; w++)
        regs[GSI_REG_EV_CNTXT(3, w) / 4] = 0xdeadbeefu;
    wr_n = 0;
    assert(annibale_gsi_evt_ring_alloc(31, base, 256) == EINVAL);
    assert(annibale_gsi_evt_ring_alloc(3, base, 250) == EINVAL);
    assert(annibale_gsi_evt_ring_alloc(3, base, 256) == 0);
    assert(regs[GSI_REG_EV_CH_CMD / 4] == GSI_CMD(GSI_CMD_ALLOCATE, 3));
    uint32_t c0 = regs[GSI_REG_EV_CNTXT_0(3) / 4];
    assert((c0 & 0x7f) == GSI_EV0_CHTYPE_GPI_EV && (c0 & GSI_EV0_INTYPE_IRQ));
    assert((c0 >> 24) == 16);
    assert(regs[GSI_REG_EV_CNTXT_1(3) / 4] == 256);
    assert(regs[GSI_REG_EV_CNTXT_2(3) / 4] == (uint32_t)base);
    assert(regs[GSI_REG_EV_CNTXT_3(3) / 4] == 0);
    for (unsigned w = 8; w <= 13; w++)
        assert(regs[GSI_REG_EV_CNTXT(3, w) / 4] == 0);
    /* Prime doorbell: MSB written before LSB, pointer at the last element. */
    int msb = find_wr(GSI_REG_EV_DOORBELL_1(3)), lsb = find_wr(GSI_REG_EV_DOORBELL_0(3));
    assert(msb >= 0 && lsb >= 0 && msb < lsb);
    assert(wr_val[lsb] == (uint32_t)(base + 256 - 16));
}

static void test_channel(void)
{
    uint64_t base = 0x20000000ULL;
    for (unsigned w = 0; w < 4; w++)
        regs[GSI_REG_CH_SCRATCH(11, w) / 4] = 0xa5a5a5a5u;
    wr_n = 0;
    assert(annibale_gsi_channel_alloc(36, true, 3, base, 256) == EINVAL);
    assert(annibale_gsi_channel_alloc(11, true, 31, base, 256) == EINVAL);
    assert(annibale_gsi_channel_alloc(IPA_GSI_WAN_TX_CH, true, 3, base, 512) == 0);
    uint32_t c0 = regs[GSI_REG_CH_CNTXT_0(11) / 4];
    assert((c0 & 0x7f) == GSI_CH0_PROT_GPI && (c0 & GSI_CH0_DIR_TO_GSI));
    assert(((c0 >> 8) & 0xfff) == 0 && (c0 >> 24) == 16);
    uint32_t c1 = regs[GSI_REG_CH_CNTXT_1(11) / 4];
    assert((c1 & 0xffffff) == 512 && (c1 >> GSI_CH1_ERINDEX_SHIFT) == 3);
    assert(regs[GSI_REG_CH_QOS(11) / 4] == GSI_QOS_WAN_DEFAULT);
    for (unsigned w = 0; w < 4; w++)
        assert(regs[GSI_REG_CH_SCRATCH(11, w) / 4] == 0);
    /* AP receive channel: FROM_GSI direction, bound to the same event ring. */
    assert(annibale_gsi_channel_alloc(IPA_GSI_WAN_RX_CH, false, 3, base + 0x1000, 512) == 0);
    assert(!(regs[GSI_REG_CH_CNTXT_0(1) / 4] & GSI_CH0_DIR_TO_GSI));
    assert(regs[GSI_REG_CH_QOS(1) / 4] == GSI_QOS_WAN_DEFAULT);
    /* APPS_CMD_PROD channel 12 uses WRR weight 15 and escape-buffer-only prefetch. */
    assert(annibale_gsi_channel_alloc(IPA_GSI_CMD_TX_CH, true, 3, base + 0x2000, 256) == 0);
    assert(regs[GSI_REG_CH_QOS(IPA_GSI_CMD_TX_CH) / 4] == GSI_QOS_CMD_DEFAULT);
}

static void test_doorbell_and_timeout(void)
{
    wr_n = 0;
    annibale_gsi_ch_doorbell(11, 0x100000020ULL);
    assert(wr_n == 2 && wr_off[0] == GSI_REG_CH_DOORBELL_1(11) && wr_val[0] == 1);
    assert(wr_off[1] == GSI_REG_CH_DOORBELL_0(11) && wr_val[1] == 0x20);
    wr_n = 0;
    annibale_gsi_ev_doorbell(3, 0x300000040ULL);
    assert(wr_n == 2 && wr_off[0] == GSI_REG_EV_DOORBELL_1(3) && wr_val[0] == 3);
    assert(wr_off[1] == GSI_REG_EV_DOORBELL_0(3) && wr_val[1] == 0x40);
    /* Without a hardware completion the allocation times out, leaving no context programmed. */
    alloc_complete = false;
    memset(regs, 0, sizeof(regs));
    assert(annibale_gsi_evt_ring_alloc(5, 0x40000000ULL, 256) == EBUSY);
    assert(annibale_gsi_channel_alloc(12, true, 5, 0x40000000ULL, 256) == EBUSY);
    alloc_complete = true;
}

static void test_channel_start(void)
{
    uint64_t base = 0x120000000ULL;
    assert(annibale_gsi_channel_start(36, base) == EINVAL);
    assert(annibale_gsi_channel_alloc(IPA_GSI_WAN_TX_CH, true, 0, base, 512) == 0);
    wr_n = 0;
    assert(annibale_gsi_channel_start(IPA_GSI_WAN_TX_CH, base) == 0);
    assert(regs[GSI_REG_CH_CMD / 4] == GSI_CMD(GSI_CMD_START, IPA_GSI_WAN_TX_CH));
    assert(((regs[GSI_REG_CH_CNTXT_0(IPA_GSI_WAN_TX_CH) / 4] >> GSI_CHSTATE_SHIFT)
        & GSI_CHSTATE_MASK) == GSI_STATE_STARTED);
    /* gsi_start_channel() latches DOORBELL_1 (MSB) only; DOORBELL_0 waits until TREs exist. */
    int msb = find_wr(GSI_REG_CH_DOORBELL_1(IPA_GSI_WAN_TX_CH));
    int lsb = find_wr(GSI_REG_CH_DOORBELL_0(IPA_GSI_WAN_TX_CH));
    assert(msb >= 0 && lsb == -1 && wr_val[msb] == 1u);
    /* Without a hardware state change the start times out. */
    alloc_complete = false;
    memset(regs, 0, sizeof(regs));
    assert(annibale_gsi_channel_start(IPA_GSI_WAN_RX_CH, base) == EBUSY);
    alloc_complete = true;
}

static void test_ee0_preflight_and_teardown(void)
{
    uint64_t base = 0x20000000ULL;
    uint32_t ver = 0;

    memset(regs, 0, sizeof(regs));
    wr_n = 0;
    /* MHI-reserved event rings 9..11 are rejected on both alloc and teardown. */
    for (unsigned r = 9; r <= 11; r++) {
        assert(annibale_gsi_evt_ring_alloc(r, base, 256) == EINVAL);
        assert(annibale_gsi_evt_ring_teardown(r) == EINVAL);
    }
    assert(annibale_gsi_ee0_preflight(&ver) == EIO);
    regs[GSI_REG_STATUS / 4] = GSI_STATUS_ENABLED;
    /* Real silicon reads GSI_REG_SW_VERSION == 0; capacities come from HW_PARAM_2 and HW_PARAM_4. */
    regs[GSI_REG_SW_VERSION / 4] = 0u;
    assert(annibale_gsi_ee0_preflight(&ver) == EIO);
    regs[GSI_REG_HW_PARAM_2 / 4] = 12u; /* max_ch <= CMD_TX_CH (12) -> reject */
    regs[GSI_REG_HW_PARAM_4 / 4] = 20u;
    assert(annibale_gsi_ee0_preflight(&ver) == EIO);
    regs[GSI_REG_HW_PARAM_2 / 4] = 23u;
    regs[GSI_REG_HW_PARAM_4 / 4] = 11u; /* max_ev <= MHI_EV_END (11) -> reject */
    assert(annibale_gsi_ee0_preflight(&ver) == EIO);
    regs[GSI_REG_HW_PARAM_4 / 4] = (4u << 8) | 20u;
    regs[GSI_REG_CNTXT_MSI_BASE_LSB / 4] = 0x12340000u;
    regs[GSI_REG_CNTXT_MSI_BASE_MSB / 4] = 0x56u;
    regs[GSI_REG_ERROR_LOG / 4] = 0xbad00001u;
    assert(annibale_gsi_ee0_preflight(&ver) == 0 && ver == ((20u << 16) | 23u));
    assert(regs[GSI_REG_CNTXT_INTSET / 4] == GSI_INTR_IRQ);
    assert(regs[GSI_REG_CNTXT_MSI_BASE_LSB / 4] == 0u && regs[GSI_REG_CNTXT_MSI_BASE_MSB / 4] == 0u);
    assert(regs[GSI_REG_ERROR_LOG / 4] == 0u);

    assert(ipa_gsi_lan_preflight(ver) == 0);
    assert(ipa_gsi_lan_preflight((27u << 16) | 14u) == EIO);
    set_state(GSI_REG_EV_CNTXT_0(1), GSI_STATE_ALLOCATED);
    assert(ipa_gsi_lan_preflight(ver) == EBUSY);
    set_state(GSI_REG_EV_CNTXT_0(1), GSI_STATE_NOT_ALLOCATED);
    set_state(GSI_REG_CH_CNTXT_0(14), GSI_STATE_STARTED);
    assert(ipa_gsi_lan_preflight(ver) == EBUSY);
    set_state(GSI_REG_CH_CNTXT_0(14), GSI_STATE_NOT_ALLOCATED);

    /* A pre-occupied WAN/CMD channel causes EE0 preflight to fail with EBUSY. */
    set_state(GSI_REG_CH_CNTXT_0(IPA_GSI_CMD_TX_CH), GSI_STATE_ALLOCATED);
    assert(annibale_gsi_ee0_preflight(NULL) == EBUSY);
    set_state(GSI_REG_CH_CNTXT_0(IPA_GSI_CMD_TX_CH), GSI_STATE_NOT_ALLOCATED);

    /* Allocate + start evt ring 0 and WAN TX ch 11, then stop/reset/dealloc cleanly via STOP_IN_PROC. */
    wr_n = 0;
    assert(annibale_gsi_evt_ring_alloc(0, base + IPA_GSI_EVT_RING_OFF, IPA_GSI_EVT_RING_LEN) == 0);
    assert(annibale_gsi_channel_alloc(IPA_GSI_WAN_TX_CH, true, 0,
        base + IPA_GSI_TX_RING_OFF, IPA_GSI_XFER_RING_LEN) == 0);
    assert(annibale_gsi_channel_start(IPA_GSI_WAN_TX_CH, base + IPA_GSI_TX_RING_OFF) == 0);
    stop_in_proc_polls = 4;
    wr_n = 0;
    assert(annibale_gsi_channel_teardown(IPA_GSI_WAN_TX_CH) == 0);
    assert(annibale_gsi_chstate(GSI_REG_CH_CNTXT_0(IPA_GSI_WAN_TX_CH)) == GSI_STATE_NOT_ALLOCATED);
    assert(annibale_gsi_evt_ring_teardown(0) == 0);
    assert(annibale_gsi_chstate(GSI_REG_EV_CNTXT_0(0)) == GSI_STATE_NOT_ALLOCATED);
    /* EE0 preflight passes again once all channels and event ring 0 return to NOT_ALLOCATED. */
    assert(annibale_gsi_ee0_preflight(NULL) == 0);

    /* Stuck DMA: hardware refuses to stop -> teardown returns EBUSY so caller retains DMA memory. */
    wr_n = 0;
    assert(annibale_gsi_channel_alloc(IPA_GSI_WAN_RX_CH, false, 0,
        base + IPA_GSI_RX_RING_OFF, IPA_GSI_XFER_RING_LEN) == 0);
    assert(annibale_gsi_channel_start(IPA_GSI_WAN_RX_CH, base + IPA_GSI_RX_RING_OFF) == 0);
    teardown_complete = false;
    wr_n = 0;
    assert(annibale_gsi_channel_teardown(IPA_GSI_WAN_RX_CH) == EBUSY);
    teardown_complete = true;
}

int main(void)
{
    test_wan_layout();
    test_gsi55_ee0_offsets();
    test_evt_ring();
    test_channel();
    test_doorbell_and_timeout();
    test_channel_start();
    test_ee0_preflight_and_teardown();
    printf("PASS: GSI 5.5 AP-EE preflight, MHI guard, ring/channel alloc/start/teardown and doorbell ordering\n");
    return 0;
}
'''
with tempfile.TemporaryDirectory() as tmp:
    source = Path(tmp) / "test.c"
    exe = source.with_suffix("")
    data = (source_dir / 'annibale_ipa_data.inc').read_text()
    smem = (source_dir / 'annibale_ipa_smem_cmd.inc').read_text()
    layout = (data[data.index('#define IPA_GSI_RING_MEM_SIZE'):data.index('#define IPA_RX_BUF_COUNT')] +
              data[data.index('#define IPA_GSI_CMD_RING_OFF'):data.index('#define IPA_SMEM_PHYS_PRIMARY')])
    pick = smem[smem.index('#ifndef IPA_TZ_HDR_SLOTS'):smem.index('static inline void\nipa_gsi_cache_flush_inv')]
    source.write_text(HARNESS.replace('/*__RING_LAYOUT__*/', layout).replace('/*__LOWDMA_PICK__*/', pick))
    subprocess.run(["clang", "-std=c17", "-Wall", "-Wextra", "-Werror",
                    "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                    "-I", str(source_dir), str(source), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
