#!/usr/bin/env python3
"""Exercise the GSI WAN receive transport: buffer posting, event-ring poll and parser hand-off."""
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
#include "annibale_ipa_rx_poll.inc"

static uint32_t regs[0x30000 / 4];
static uint32_t wr_off[128]; static uint32_t wr_val[128]; static unsigned wr_n;
uint32_t ipa_gsi_host_rd(uint32_t off) { assert(off % 4 == 0 && off < sizeof(regs)); return regs[off / 4]; }
void ipa_gsi_host_wr(uint32_t off, uint32_t v)
{
    assert(off % 4 == 0 && off < sizeof(regs));
    assert(wr_n < 128); wr_off[wr_n] = off; wr_val[wr_n] = v; wr_n++;
    regs[off / 4] = v;
    if (off == GSI_REG_CH_CMD && (v >> 24) == GSI_CMD_ALLOCATE)
        regs[GSI_REG_CH_CNTXT_0(v & 0xff) / 4] |= GSI_STATE_ALLOCATED << GSI_CHSTATE_SHIFT;
    if (off == GSI_REG_EV_CH_CMD && (v >> 24) == GSI_CMD_ALLOCATE)
        regs[GSI_REG_EV_CNTXT_0(v & 0xff) / 4] |= GSI_STATE_ALLOCATED << GSI_CHSTATE_SHIFT;
    if (off == GSI_REG_CH_CMD && (v >> 24) == GSI_CMD_START) {
        uint32_t *r = &regs[GSI_REG_CH_CNTXT_0(v & 0xff) / 4];
        *r = (*r & ~(GSI_CHSTATE_MASK << GSI_CHSTATE_SHIFT)) |
            (GSI_STATE_STARTED << GSI_CHSTATE_SHIFT);
    }
}
static int find_wr(uint32_t off)
{ for (unsigned i = 0; i < wr_n; i++) if (wr_off[i] == off) return (int)i; return -1; }

#define EVT_PA 0x10000000ULL
#define XFER_PA 0x20000000ULL
#define POOL_PA 0x30000000ULL
#define EVT_LEN 0x1000u
#define XFER_LEN 0x4000u
#define BUF_CAP 2080u
#define BUF_STRIDE 0x840u
#define BUF_COUNT 8u
static uint8_t evt_mem[EVT_LEN];
static uint8_t xfer_mem[XFER_LEN];
static uint8_t pool_mem[BUF_COUNT * BUF_STRIDE];
static uint16_t slot_buf[XFER_LEN / IPA_RX_ELEM];
static bool buf_busy[BUF_COUNT];
static struct ipa_rx_ring ring;

static unsigned fed; static size_t fed_len; static uint8_t fed_buf[BUF_CAP];
static int feed(const uint8_t *d, size_t n)
{ fed++; fed_len = n; assert(n <= BUF_CAP); memcpy(fed_buf, d, n); return 0; }

static void reset_ring(void)
{
    memset(evt_mem, 0, sizeof(evt_mem));
    memset(xfer_mem, 0, sizeof(xfer_mem));
    memset(pool_mem, 0, sizeof(pool_mem));
    ring = (struct ipa_rx_ring){
        .evt_va = evt_mem, .evt_pa = EVT_PA, .evt_len = EVT_LEN, .evt_id = 0,
        .xfer_va = xfer_mem, .xfer_pa = XFER_PA, .xfer_len = XFER_LEN, .ch_id = IPA_GSI_WAN_RX_CH,
        .pool_va = pool_mem, .pool_pa = POOL_PA, .buf_stride = BUF_STRIDE, .buf_cap = BUF_CAP,
        .buf_count = BUF_COUNT, .slot_buf = slot_buf, .buf_busy = buf_busy,
    };
    assert(ipa_rx_ring_reset(&ring) == 0);
    fed = 0; fed_len = 0; wr_n = 0;
}

/* Write a 16-byte GPI completion event at an event-ring offset. */
static void put_evt(uint32_t off, uint64_t xfer_ptr, uint16_t len, uint8_t code,
    uint8_t type, uint8_t chid)
{
    uint8_t *e = evt_mem + off;
    memcpy(e + 0, &xfer_ptr, 8);
    memcpy(e + 8, &len, 2);
    e[11] = code; e[14] = type; e[15] = chid;
}
static void set_boundary(uint64_t rp)
{
    regs[GSI_REG_EV_CNTXT_4(0) / 4] = (uint32_t)rp;
    regs[GSI_REG_EV_CNTXT_5(0) / 4] = (uint32_t)(rp >> 32);
}

static void test_gsi_setup(void)
{
    /* Bring the rings up through the EE0 register transport; global <0x14000 stays untouched. */
    memset(regs, 0, sizeof(regs));
    assert(annibale_gsi_evt_ring_alloc(0, EVT_PA, EVT_LEN) == 0);
    assert(annibale_gsi_channel_alloc(IPA_GSI_WAN_TX_CH, true, 0, XFER_PA + 0x10000, XFER_LEN) == 0);
    assert(annibale_gsi_channel_alloc(IPA_GSI_WAN_RX_CH, false, 0, XFER_PA, XFER_LEN) == 0);
    assert(annibale_gsi_channel_start(IPA_GSI_WAN_RX_CH, XFER_PA) == 0);
}

static void test_reset_invalid(void)
{
    struct ipa_rx_ring bad = ring;
    bad.evt_va = NULL;
    assert(ipa_rx_ring_reset(&bad) == EINVAL);
    bad = ring; bad.buf_stride = BUF_CAP - 1;
    assert(ipa_rx_ring_reset(&bad) == EINVAL);
    bad = ring; bad.xfer_len = 0x4001;
    assert(ipa_rx_ring_reset(&bad) == EINVAL);
}

static void test_post_initial(void)
{
    reset_ring();
    assert(ipa_rx_post_initial(&ring) == BUF_COUNT);
    assert(ring.posted == BUF_COUNT);
    assert(ring.xfer_wp == XFER_PA + BUF_COUNT * IPA_RX_ELEM);
    for (unsigned i = 0; i < BUF_COUNT; i++) {
        uint8_t *tre = xfer_mem + i * IPA_RX_ELEM;
        uint64_t ptr; uint16_t cap, flags;
        memcpy(&ptr, tre + 0, 8); memcpy(&cap, tre + 8, 2); memcpy(&flags, tre + 12, 2);
        assert(ptr == POOL_PA + (uint64_t)i * BUF_STRIDE);
        assert(cap == BUF_CAP && flags == IPA_GSI_TRE_FLAGS_RX);
        assert(tre[14] == IPA_GSI_RE_XFER && tre[15] == 0);
        assert(slot_buf[i] == i && buf_busy[i]);
    }
    /* Channel doorbell rung once with the new write pointer, MSB before LSB. */
    int msb = find_wr(GSI_REG_CH_DOORBELL_1(IPA_GSI_WAN_RX_CH));
    int lsb = find_wr(GSI_REG_CH_DOORBELL_0(IPA_GSI_WAN_RX_CH));
    assert(msb >= 0 && lsb >= 0 && msb < lsb);
    assert(wr_val[lsb] == (uint32_t)ring.xfer_wp);
    /* A busy buffer and a full pool both refuse another post. */
    assert(ipa_rx_post(&ring, 0) == EBUSY);
    assert(ipa_rx_post(&ring, BUF_COUNT) == EBUSY);
}

static void test_poll_empty(void)
{
    reset_ring();
    ipa_rx_post_initial(&ring);
    wr_n = 0;
    set_boundary(EVT_PA);                 /* hardware has produced nothing */
    assert(ipa_gsi_evt_poll(&ring, feed, NULL) == 0);
    assert(fed == 0 && wr_n == 0);
    /* An out-of-range or misaligned boundary is rejected without consuming. */
    set_boundary(EVT_PA + EVT_LEN);
    assert(ipa_gsi_evt_poll(&ring, feed, NULL) == 0);
    set_boundary(EVT_PA + 3);
    assert(ipa_gsi_evt_poll(&ring, feed, NULL) == 0);
}

static void test_poll_one(void)
{
    reset_ring();
    ipa_rx_post_initial(&ring);
    /* Hardware DMA'd a 64-byte status+QMAP frame into buffer 0 and completed TRE slot 0. */
    for (unsigned i = 0; i < 64; i++) pool_mem[i] = (uint8_t)(0xa0 + i);
    put_evt(0, XFER_PA, 64, IPA_GSI_EVT_EOT, 0x2, IPA_GSI_WAN_RX_CH);
    set_boundary(EVT_PA + IPA_RX_ELEM);
    wr_n = 0;
    assert(ipa_gsi_evt_poll(&ring, feed, NULL) == 1);
    assert(fed == 1 && fed_len == 64 && !memcmp(fed_buf, pool_mem, 64));
    assert(ring.evt_rp == EVT_PA + IPA_RX_ELEM);
    assert(ring.posted == BUF_COUNT);     /* buffer 0 re-posted */
    assert(buf_busy[0]);
    assert(ring.xfer_wp == XFER_PA + (BUF_COUNT + 1) * IPA_RX_ELEM);
    assert(slot_buf[BUF_COUNT] == 0);
    /* Both the event recycle and the replenish doorbell are rung. */
    assert(find_wr(GSI_REG_EV_DOORBELL_0(0)) >= 0);
    assert(find_wr(GSI_REG_CH_DOORBELL_0(IPA_GSI_WAN_RX_CH)) >= 0);
    /* A second poll with no new production delivers nothing. */
    assert(ipa_gsi_evt_poll(&ring, feed, NULL) == 0 && fed == 1);
    put_evt(16, XFER_PA, 64, IPA_GSI_EVT_EOT, 0x2, IPA_GSI_WAN_RX_CH);
    put_evt(32, XFER_PA + (BUF_COUNT + 1) * IPA_RX_ELEM, 64, IPA_GSI_EVT_EOT, 0x2, IPA_GSI_WAN_RX_CH);
    set_boundary(EVT_PA + 3 * IPA_RX_ELEM);
    assert(ipa_gsi_evt_poll(&ring, feed, NULL) == 0 && fed == 1);
    assert(ring.posted == BUF_COUNT && slot_buf[BUF_COUNT] == 0);
}

static void test_poll_multi_and_wrap(void)
{
    reset_ring();
    ipa_rx_post_initial(&ring);
    for (unsigned i = 0; i < 3; i++) {
        memset(pool_mem + (size_t)i * BUF_STRIDE, (int)(0x10 + i), 48);
        put_evt(i * IPA_RX_ELEM, XFER_PA + i * IPA_RX_ELEM, 48, IPA_GSI_EVT_EOB,
            0x2, IPA_GSI_WAN_RX_CH);
    }
    set_boundary(EVT_PA + 3 * IPA_RX_ELEM);
    assert(ipa_gsi_evt_poll(&ring, feed, NULL) == 3);
    assert(fed == 3 && fed_len == 48);
    assert(ring.evt_rp == EVT_PA + 3 * IPA_RX_ELEM);
    assert(ring.posted == BUF_COUNT);
    /* Event-ring read/recycle pointers wrap at the ring end. */
    ring.evt_rp = EVT_PA + EVT_LEN - IPA_RX_ELEM;
    ring.evt_wp = EVT_PA + EVT_LEN - IPA_RX_ELEM;
    put_evt(EVT_LEN - IPA_RX_ELEM, XFER_PA + BUF_COUNT * IPA_RX_ELEM, 32, IPA_GSI_EVT_SUCCESS, 0x2, IPA_GSI_WAN_RX_CH);
    set_boundary(EVT_PA);                 /* boundary wrapped past the end to the base */
    assert(ipa_gsi_evt_poll(&ring, feed, NULL) == 1);
    assert(ring.evt_rp == EVT_PA && ring.evt_wp == EVT_PA);
}

static unsigned rx_err_calls; static uint8_t last_err_code; static uint16_t last_err_len;
static void rx_err_cb(void *ctx, uint8_t code, uint16_t len)
{
    assert(ctx == (void *)&ring);
    rx_err_calls++;
    last_err_code = code;
    last_err_len = len;
}

static void test_poll_rejects(void)
{
    reset_ring();
    rx_err_calls = 0; last_err_code = 0; last_err_len = 0;
    ring.on_rx_error = rx_err_cb;
    ring.on_rx_error_ctx = &ring;
    ipa_rx_post_initial(&ring);
    buf_busy[1] = false;                  /* slot 1 no longer owns a buffer */
    uint64_t wp_before = ring.xfer_wp;
    struct { uint64_t ptr; uint16_t len; uint8_t code, type, chid; } non_rx_cases[] = {
        { XFER_PA, 64, IPA_GSI_EVT_EOT, IPA_GSI_COMPL_TYPE_GCI, IPA_GSI_WAN_RX_CH }, /* GCI */
        { XFER_PA, 64, IPA_GSI_EVT_EOT, 0x2, IPA_GSI_WAN_TX_CH },                    /* other ch */
        { XFER_PA + XFER_LEN, 64, IPA_GSI_EVT_EOT, 0x2, IPA_GSI_WAN_RX_CH },         /* ptr OOB */
        { XFER_PA + 3, 64, IPA_GSI_EVT_EOT, 0x2, IPA_GSI_WAN_RX_CH },                /* misaligned */
        { XFER_PA + IPA_RX_ELEM, 64, IPA_GSI_EVT_EOT, 0x2, IPA_GSI_WAN_RX_CH },      /* stale slot */
    };
    for (unsigned i = 0; i < sizeof(non_rx_cases) / sizeof(non_rx_cases[0]); i++)
        put_evt(i * IPA_RX_ELEM, non_rx_cases[i].ptr, non_rx_cases[i].len, non_rx_cases[i].code,
            non_rx_cases[i].type, non_rx_cases[i].chid);
    set_boundary(EVT_PA + (sizeof(non_rx_cases) / sizeof(non_rx_cases[0])) * IPA_RX_ELEM);
    wr_n = 0;
    assert(ipa_gsi_evt_poll(&ring, feed, NULL) == 0);
    assert(fed == 0 && rx_err_calls == 0 && ring.err_reclaimed == 0);
    assert(ring.xfer_wp == wp_before);
    assert(find_wr(GSI_REG_EV_DOORBELL_0(0)) >= 0);
    assert(find_wr(GSI_REG_CH_DOORBELL_0(IPA_GSI_WAN_RX_CH)) == -1);

    /* Valid busy RX TREs that complete with OVERFLOW, zero-len, or over-cap must be reclaimed & reposted. */
    struct { uint64_t ptr; uint16_t len; uint8_t code; } err_cases[] = {
        { XFER_PA + 0 * IPA_RX_ELEM, 64, 0x3 },                    /* overflow on slot 0 (buf 0) */
        { XFER_PA + 0 * IPA_RX_ELEM, 64, 0x3 },                    /* duplicate stale slot 0 -> ignored */
        { XFER_PA + 2 * IPA_RX_ELEM, 0, IPA_GSI_EVT_EOT },         /* zero len on slot 2 (buf 2) */
        { XFER_PA + 3 * IPA_RX_ELEM, BUF_CAP + 1, IPA_GSI_EVT_EOT }, /* over cap on slot 3 (buf 3) */
    };
    uint32_t base_off = (uint32_t)(ring.evt_rp - EVT_PA);
    for (unsigned i = 0; i < sizeof(err_cases) / sizeof(err_cases[0]); i++)
        put_evt(base_off + i * IPA_RX_ELEM, err_cases[i].ptr, err_cases[i].len, err_cases[i].code,
            0x2, IPA_GSI_WAN_RX_CH);
    set_boundary(ring.evt_rp + (sizeof(err_cases) / sizeof(err_cases[0])) * IPA_RX_ELEM);
    wr_n = 0;
    assert(ipa_gsi_evt_poll(&ring, feed, NULL) == 0);
    assert(fed == 0 && rx_err_calls == 3 && ring.err_reclaimed == 3);
    assert(last_err_code == IPA_GSI_EVT_EOT && last_err_len == BUF_CAP + 1);
    assert(ring.posted == BUF_COUNT);
    assert(slot_buf[0] == UINT16_MAX && slot_buf[2] == UINT16_MAX && slot_buf[3] == UINT16_MAX);
    assert(slot_buf[BUF_COUNT] == 0 && slot_buf[BUF_COUNT + 1] == 2 && slot_buf[BUF_COUNT + 2] == 3);
    assert(ring.xfer_wp == wp_before + 3 * IPA_RX_ELEM);
    assert(find_wr(GSI_REG_CH_DOORBELL_0(IPA_GSI_WAN_RX_CH)) >= 0);
    assert(find_wr(GSI_REG_EV_DOORBELL_0(0)) >= 0);
}

static void test_poll_error_sustained_no_starve(void)
{
    reset_ring();
    rx_err_calls = 0;
    ring.on_rx_error = rx_err_cb;
    ring.on_rx_error_ctx = &ring;
    ipa_rx_post_initial(&ring);
    /* Inject 2*BUF_COUNT consecutive error completions (overflow/zero-len/over-cap) across all slots. */
    for (unsigned i = 0; i < 2u * BUF_COUNT; i++) {
        uint64_t slot_pa = XFER_PA + (uint64_t)i * IPA_RX_ELEM;
        uint8_t code = (i % 3u == 0u) ? 0x3u : IPA_GSI_EVT_EOT;
        uint16_t len = (i % 3u == 0u) ? 2080u : ((i % 3u == 1u) ? 0u : (uint16_t)(BUF_CAP + 8u));
        put_evt(i * IPA_RX_ELEM, slot_pa, len, code, 0x2, IPA_GSI_WAN_RX_CH);
        set_boundary(EVT_PA + (uint64_t)(i + 1u) * IPA_RX_ELEM);
        wr_n = 0;
        assert(ipa_gsi_evt_poll(&ring, feed, NULL) == 0);
        assert(ring.posted == BUF_COUNT);
        assert(find_wr(GSI_REG_CH_DOORBELL_0(IPA_GSI_WAN_RX_CH)) >= 0);
    }
    assert(fed == 0 && rx_err_calls == 2u * BUF_COUNT && ring.err_reclaimed == 2u * BUF_COUNT);
    /* A normal packet arriving on the recycled buffer immediately after 16 errors delivers cleanly. */
    unsigned next_slot = 2u * BUF_COUNT;
    unsigned expected_buf = slot_buf[next_slot];
    assert(expected_buf < BUF_COUNT && buf_busy[expected_buf]);
    for (unsigned b = 0; b < 48; b++)
        pool_mem[(size_t)expected_buf * BUF_STRIDE + b] = (uint8_t)(0x40 + b);
    put_evt(next_slot * IPA_RX_ELEM, XFER_PA + (uint64_t)next_slot * IPA_RX_ELEM,
        48, IPA_GSI_EVT_EOT, 0x2, IPA_GSI_WAN_RX_CH);
    set_boundary(EVT_PA + (uint64_t)(next_slot + 1u) * IPA_RX_ELEM);
    assert(ipa_gsi_evt_poll(&ring, feed, NULL) == 1);
    assert(fed == 1 && fed_len == 48 &&
        !memcmp(fed_buf, pool_mem + (size_t)expected_buf * BUF_STRIDE, 48));
    assert(ring.posted == BUF_COUNT);
}

static unsigned tx_drained; static uint64_t last_tx_ptr;
static void drain_tx_cb(void *ctx, uint64_t ptr, uint8_t code)
{ (void)ctx; (void)code; tx_drained++; last_tx_ptr = ptr; }

static void test_drain_no_rx_replenish(void)
{
    reset_ring();
    rx_err_calls = 0;
    ring.on_rx_error = rx_err_cb;
    ring.on_rx_error_ctx = &ring;
    assert(ipa_rx_post_initial(&ring) == BUF_COUNT);
    uint64_t wp_before = ring.xfer_wp;
    tx_drained = 0; last_tx_ptr = 0;

    /* 1 TX completion on WAN_TX_CH + 1 normal RX + 1 OVERFLOW RX arrive during stop drain. */
    put_evt(0, 0x90000000ULL, 64, IPA_GSI_EVT_EOB, 0x2, IPA_GSI_WAN_TX_CH);
    put_evt(16, XFER_PA, 64, IPA_GSI_EVT_EOT, 0x2, IPA_GSI_WAN_RX_CH);
    put_evt(32, XFER_PA + IPA_RX_ELEM, 64, 0x3, 0x2, IPA_GSI_WAN_RX_CH);
    set_boundary(EVT_PA + 3 * IPA_RX_ELEM);
    wr_n = 0;

    const struct ipa_evt_dispatch disp = { IPA_GSI_WAN_TX_CH, drain_tx_cb, NULL };
    assert(ipa_gsi_evt_drain(&ring, &disp) == 3);
    assert(tx_drained == 1 && last_tx_ptr == 0x90000000ULL);
    assert(fed == 0 && rx_err_calls == 0 && ring.err_reclaimed == 1); /* stop drain does not invoke callbacks */
    assert(ring.posted == BUF_COUNT - 2); /* completed RX buffers retired, never reposted */
    assert(!buf_busy[0] && !buf_busy[1]);
    assert(slot_buf[0] == UINT16_MAX && slot_buf[1] == UINT16_MAX);
    assert(ring.xfer_wp == wp_before);    /* RX transfer ring write pointer untouched */
    assert(find_wr(GSI_REG_CH_DOORBELL_0(IPA_GSI_WAN_RX_CH)) == -1);
    assert(find_wr(GSI_REG_CH_DOORBELL_1(IPA_GSI_WAN_RX_CH)) == -1);
    assert(find_wr(GSI_REG_EV_DOORBELL_0(0)) >= 0); /* event ring elements recycled */

    /* Confirm NULL on_rx_error during normal poll reclaims safely without crashing. */
    reset_ring();
    ipa_rx_post_initial(&ring);
    put_evt(0, XFER_PA, 64, 0x3, 0x2, IPA_GSI_WAN_RX_CH);
    set_boundary(EVT_PA + IPA_RX_ELEM);
    assert(ipa_gsi_evt_poll(&ring, feed, NULL) == 0);
    assert(fed == 0 && ring.err_reclaimed == 1 && ring.posted == BUF_COUNT);
}

static void test_dma_helpers(void)
{
    ipa_rx_dma_rmb();
    ipa_rx_invalidate((uintptr_t)pool_mem, 64);
}

int main(void)
{
    test_gsi_setup();
    reset_ring();
    test_reset_invalid();
    test_post_initial();
    test_poll_empty();
    test_poll_one();
    test_poll_multi_and_wrap();
    test_poll_rejects();
    test_poll_error_sustained_no_starve();
    test_drain_no_rx_replenish();
    test_dma_helpers();
    printf("PASS: GSI WAN receive buffer posting, event-ring poll, error reclaim/replenish, teardown drain and parser hand-off\n");
    return 0;
}
'''
with tempfile.TemporaryDirectory() as tmp:
    source = Path(tmp) / "test.c"
    exe = source.with_suffix("")
    source.write_text(HARNESS)
    subprocess.run(["clang", "-std=c17", "-Wall", "-Wextra", "-Werror",
                    "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                    "-I", str(source_dir), str(source), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
