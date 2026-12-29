#!/usr/bin/env python3
"""Host ASan+UBSan test for K90 QUPv3 SE2 GSI/GPI DMA, THP ring, 125 Hz keepalive, and Wave-70 lock guard."""
import pathlib
import subprocess
import tempfile

ROOT = pathlib.Path(__file__).resolve().parents[2]
ANN_DIR = ROOT / "xnu" / "files" / "bsd" / "dev" / "annibale"

TEST_C = r"""
#define HOST_TOUCH_TEST 1
#include <assert.h>
#include <stdio.h>
#include "annibale_touch_gsi_dma.inc"

int main(void) {
    /* 1. 20 MHz SPI clock picker */
    const uint32_t dfs_hz[8] = { 19200000u, 100000000u, 150000000u, 200000000u, 0, 0, 0, 0 };
    const uint8_t dfs_parent[8] = { 0, 1, 1, 1, 0, 0, 0, 0 };
    uint32_t sel = 99, div = 0, actual = 0;
    assert(annibale_spi_pick_clock(dfs_hz, dfs_parent, true, true, 20000000u, &sel, &div, &actual));
    assert(actual == 20000000u && div == 5u && sel == 1u);
    assert(annibale_spi_pick_clock(dfs_hz, dfs_parent, true, false, 20000000u, &sel, &div, &actual));
    assert(sel == 0u && actual == 19200000u);

    /* 2. GSI/GPI 3-TRE TX + 1-TRE RX full-duplex SPI descriptors */
    uint32_t tx_tre[3][4], rx_tre[4];
    annibale_gsi_build_spi_tres(tx_tre, rx_tre, 4u, 5u, 1u, 0u, 0x123456789ULL, 0x987654321ULL, 512u);
    assert((tx_tre[0][3] >> 16) == ANNIBALE_GSI_TRE_TYPE_CONFIG0);
    assert((tx_tre[0][3] & ANNIBALE_GSI_TRE_CHAIN) != 0u);
    assert((tx_tre[1][3] >> 16) == ANNIBALE_GSI_TRE_TYPE_GO);
    assert((tx_tre[1][3] & (ANNIBALE_GSI_TRE_CHAIN | ANNIBALE_GSI_TRE_LINK)) ==
           (ANNIBALE_GSI_TRE_CHAIN | ANNIBALE_GSI_TRE_LINK));
    assert((tx_tre[2][3] >> 16) == ANNIBALE_GSI_TRE_TYPE_DMA);
    assert((tx_tre[2][3] & ANNIBALE_GSI_TRE_IEOT) != 0u);
    assert(rx_tre[2] == 512u && (rx_tre[3] >> 16) == ANNIBALE_GSI_TRE_TYPE_DMA);

    /* 3. Event ring index mapping */
    assert(annibale_gsi_ev_hw_idx(0x1000u + 5u * 16u, 0x800001000ULL, 0u) == 5u);
    assert(annibale_gsi_ev_hw_idx(0x1003u, 0x800001000ULL, 7u) == 7u);

    /* 4. THP frame header validation & 20-slot ring overflow */
    uint8_t hdr[14] = { 0 };
    hdr[6] = 64u; hdr[7] = 0u;
    uint32_t sum = 0;
    for (int i = 0; i < 12; i++) sum += hdr[i];
    hdr[12] = (uint8_t)(sum & 0xffu); hdr[13] = (uint8_t)(sum >> 8);
    uint32_t total = 0;
    assert(annibale_thp_validate_frame_hdr(hdr, &total) && total == 64u);
    hdr[12] ^= 1u;
    assert(!annibale_thp_validate_frame_hdr(hdr, &total));

    static uint8_t ring_buf[ANNIBALE_THP_RING_SLOTS * ANNIBALE_THP_SLOT_BYTES];
    struct annibale_thp_ring_state ring = { 0 };
    uint8_t payload[16] = { 0xaa, 0x55 };
    for (uint32_t i = 0; i < ANNIBALE_THP_RING_SLOTS + 3u; i++) {
        assert(annibale_thp_ring_put(&ring, ring_buf, ANNIBALE_THP_TYPE_FRAME, payload, sizeof(payload), 1000u + i));
    }
    assert(ring.frames == ANNIBALE_THP_RING_SLOTS + 3u);
    assert(ring.drops == 4u);
    assert(annibale_thp_ring_count(&ring) == ANNIBALE_THP_RING_SLOTS - 1u);
    annibale_thp_ring_advance(&ring);
    assert(annibale_thp_ring_count(&ring) == ANNIBALE_THP_RING_SLOTS - 2u);

    /* 5. 125 Hz stationary keepalive */
    assert(!annibale_thp_keepalive_due(false, 20000u, 0u, ANNIBALE_THP_KEEPALIVE_US));
    assert(!annibale_thp_keepalive_due(true, 17999u, 10000u, ANNIBALE_THP_KEEPALIVE_US));
    assert(annibale_thp_keepalive_due(true, 18000u, 10000u, ANNIBALE_THP_KEEPALIVE_US));

    /* 6. Wave-70 lock guard: release on lock, 650 ms fade suppression, <5% / >95% dark palm rejection */
    struct annibale_touch_lock_guard lg;
    annibale_touch_lock_guard_init(&lg);
    assert(!annibale_touch_lock_on_state(&lg, false, 1000ULL));
    assert(annibale_touch_lock_on_state(&lg, true, 10000ULL));
    assert(!annibale_touch_lock_on_state(&lg, true, 11000ULL));
    assert(annibale_touch_lock_suppress_fade(&lg, 659999ULL));
    assert(!annibale_touch_lock_suppress_fade(&lg, 660000ULL));
    assert(annibale_touch_dark_palm_edge_reject(&lg, true, 3276u));
    assert(annibale_touch_dark_palm_edge_reject(&lg, true, 62259u));
    assert(!annibale_touch_dark_palm_edge_reject(&lg, true, 32768u));
    assert(!annibale_touch_dark_palm_edge_reject(&lg, false, 100u));
    assert(!annibale_touch_dark_contact_timed_out(&lg, true, true, 1000ULL));
    assert(annibale_touch_dark_contact_timed_out(&lg, true, true, 301000ULL));
    assert(!annibale_touch_lock_on_state(&lg, false, 302000ULL));
    assert(!annibale_touch_lock_suppress_fade(&lg, 302001ULL));
    assert(!annibale_touch_dark_contact_timed_out(&lg, true, true, 302002ULL));

    printf("test-annibale-touch-gsi-dma: PASS\n");
    return 0;
}
"""

# Compile the actual boot policy without any DMA symbols. A request for the
# unfinished backend must never reach it, including on a failed FIFO probe.
BOOT_C = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

__READY__
#if ANNIBALE_TOUCH_GSI_READY
#error "GSI needs a new ownership / hand-off test before enabling"
#endif
static unsigned touch_steps = 5, se_source_hz, se_clock_select;
static unsigned bitbang_in, bitbang_out, fifo_hz, requested_hz, requested_gsi;
static const char *g_spi_backend_name = "geni-fifo";
static bool fifo_error;
enum { PIN_MISO = 1, PIN_MOSI = 2, geni_transfer = 3, bitbang_transfer = 4 };
static int spi_transfer;
#define rd(reg) 0u
static void show_state(const char *name) { (void)name; }
static void power_on(void) {}
static bool clocks_on(void) { return true; }
static void use_engine_pins(void) {}
static void bitbang_init(void) {}
static const char *chip_name(void) { return "mock"; }
static bool chip_probe(bool verbose) { return verbose; }
static const char *geni_spi_init(uint32_t hz)
{
    fifo_hz = hz;
    return fifo_error ? "mock FIFO error" : NULL;
}
static bool PE_parse_boot_argn(const char *name, uint32_t *value, size_t size)
{
    assert(size == sizeof(*value));
    assert(!strcmp(name, "touch_gsi") || !strcmp(name, "touch_spi_hz"));
    uint32_t arg = !strcmp(name, "touch_gsi") ? requested_gsi : requested_hz;
    if (arg == UINT32_MAX) return false;
    *value = arg;
    return true;
}

__BRING_UP__

int main(void)
{
    const uint32_t cases[][3] = {
        {UINT32_MAX, UINT32_MAX, 1000000u}, {0, 99999u, 1000000u},
        {0, 100000u, 100000u}, {1, 5000000u, 5000000u},
        {1, 10000000u, 10000000u}, {1, 20000000u, 1000000u},
        {2, UINT32_MAX, 1000000u},
    };
    for (unsigned i = 0; i < sizeof(cases) / sizeof(*cases); ++i) {
        requested_gsi = cases[i][0];
        requested_hz = cases[i][1];
        fifo_hz = 0;
        assert(bring_up() && spi_transfer == geni_transfer && fifo_hz == cases[i][2]);
    }
    fifo_error = true;
    requested_gsi = 1u;
    assert(bring_up() && spi_transfer == bitbang_transfer);
    assert(!strcmp(g_spi_backend_name, "bitbang"));
    puts("test-annibale-touch FIFO boot policy: PASS");
}
"""


def boot_fixture():
    source = (ANN_DIR / "annibale_goodix.c").read_text()
    ready = next(line for line in source.splitlines() if line.startswith("#define ANNIBALE_TOUCH_GSI_READY "))
    start = source.index("static bool\nbring_up(void)")
    end = source.index("static uint64_t\nmicros_now(void)", start)
    return BOOT_C.replace("__READY__", ready).replace("__BRING_UP__", source[start:end])


def main():
    with tempfile.TemporaryDirectory() as tmp:
        for name, code in [("helpers", TEST_C), ("boot", boot_fixture())]:
            src = pathlib.Path(tmp) / f"{name}.c"
            src.write_text(code)
            for cc in ["clang", "gcc"]:
                bin_path = pathlib.Path(tmp) / f"{name}_{cc}"
                subprocess.run([cc, "-std=gnu11", "-Wall", "-Wextra", "-Werror",
                                "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                                "-I", str(ANN_DIR), str(src), "-o", str(bin_path)], check=True)
                subprocess.run([str(bin_path)], check=True)

if __name__ == "__main__":
    main()
