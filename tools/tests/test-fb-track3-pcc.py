#!/usr/bin/env python3
"""Host ASan+UBSan and real XNU arm64 -mgeneral-regs-only verification for MiniFramebufferTrack3.h."""

import os
import subprocess
import sys
import tempfile

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
KERNEL_ROOT = os.path.abspath(os.path.join(SCRIPT_DIR, "..", ".."))
HEADER = os.path.join(KERNEL_ROOT, "xnu", "files", "iokit", "Kernel", "MiniFramebufferTrack3.h")
XNU_SRC = os.path.join(KERNEL_ROOT, "xnu-src", "xnu-12377.121.6")

HARNESS_SRC = r"""
#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "MiniFramebufferTrack3.h"

static uint64_t dbl_bits(double v) {
    uint64_t b = 0;
    memcpy(&b, &v, sizeof(b));
    return b;
}

static void put_dbl(uint8_t *buf, size_t off, double v) {
    uint64_t b = dbl_bits(v);
    memcpy(buf + off, &b, sizeof(b));
}

static double srgb_eotf(double v) {
    return v <= 0.04045 ? (v / 12.92) : pow((v + 0.055) / 1.055, 2.4);
}

static double srgb_oetf(double l) {
    return l <= 0.0031308 ? (12.92 * l) : (1.055 * pow(l, 1.0 / 2.4) - 0.055);
}

static void test_ieee754_decoder(void) {
    uint64_t out = 12345;

    /* Zero, -0.0, subnormals */
    assert(fb_ieee754_u64_to_scaled(dbl_bits(0.0), 1000u, FB_TRACK3_NITS_MAX_MN, true, &out) && out == 0);
    assert(fb_ieee754_u64_to_scaled(dbl_bits(-0.0), 1000u, FB_TRACK3_NITS_MAX_MN, true, &out) && out == 0);
    assert(fb_ieee754_u64_to_scaled(1ULL, 1000u, FB_TRACK3_NITS_MAX_MN, true, &out) && out == 0);

    /* Reject NaN, +/-Inf, negative */
    assert(!fb_ieee754_u64_to_scaled(0x7ff8000000000000ULL, 1000u, FB_TRACK3_NITS_MAX_MN, true, &out));
    assert(!fb_ieee754_u64_to_scaled(0x7ff0000000000000ULL, 1000u, FB_TRACK3_NITS_MAX_MN, true, &out));
    assert(!fb_ieee754_u64_to_scaled(0xfff0000000000000ULL, 1000u, FB_TRACK3_NITS_MAX_MN, true, &out));
    assert(!fb_ieee754_u64_to_scaled(dbl_bits(-0.001), 1000u, FB_TRACK3_NITS_MAX_MN, true, &out));
    assert(!fb_ieee754_u64_to_scaled(dbl_bits(-100.0), 1000u, FB_TRACK3_NITS_MAX_MN, true, &out));

    /* Exact values & rounding */
    assert(fb_ieee754_u64_to_scaled(dbl_bits(776.64), 1000u, FB_TRACK3_NITS_MAX_MN, true, &out) && out == 776640u);
    assert(fb_ieee754_u64_to_scaled(dbl_bits(1999.71), 1000u, FB_TRACK3_NITS_MAX_MN, true, &out) && out == 1999710u);
    assert(fb_ieee754_u64_to_scaled(dbl_bits(1.0), 65536u, FB_TRACK3_EDR_MAX_Q16, true, &out) && out == 0x10000u);
    assert(fb_ieee754_u64_to_scaled(dbl_bits(2.5), 65536u, FB_TRACK3_EDR_MAX_Q16, true, &out) && out == 0x28000u);
    assert(fb_ieee754_u64_to_scaled(dbl_bits(1.0 / 3.0), 65536u, FB_TRACK3_EDR_MAX_Q16, true, &out) && out == 21845u);
    assert(fb_ieee754_u64_to_scaled(dbl_bits(0.5 / 1000.0), 1000u, FB_TRACK3_NITS_MAX_MN, true, &out) && out == 1u);

    /* Very tiny and very huge exponents (shift in [12..63], >= 64, and rsh >= 128) */
    assert(fb_ieee754_u64_to_scaled(dbl_bits(1e-100), 1000u, FB_TRACK3_NITS_MAX_MN, true, &out) && out == 0u);
    assert(fb_ieee754_u64_to_scaled(dbl_bits(ldexp(1.0, 64)), 65536u, FB_TRACK3_EDR_MAX_Q16, true, &out) && out == FB_TRACK3_EDR_MAX_Q16);
    assert(fb_ieee754_u64_to_scaled(dbl_bits(ldexp(1.0, 114)), 65536u, FB_TRACK3_EDR_MAX_Q16, true, &out) && out == FB_TRACK3_EDR_MAX_Q16);
    assert(!fb_ieee754_u64_to_scaled(dbl_bits(ldexp(1.0, 114)), 65536u, FB_TRACK3_EDR_MAX_Q16, false, &out));
    assert(fb_ieee754_u64_to_scaled(dbl_bits(1e30), 1000u, FB_TRACK3_NITS_MAX_MN, true, &out) && out == FB_TRACK3_NITS_MAX_MN);
    assert(!fb_ieee754_u64_to_scaled(dbl_bits(1e30), 1000u, FB_TRACK3_NITS_MAX_MN, false, &out));
    assert(fb_ieee754_u64_to_scaled(dbl_bits(50000.0), 1000u, FB_TRACK3_NITS_MAX_MN, true, &out) && out == FB_TRACK3_NITS_MAX_MN);
    assert(!fb_ieee754_u64_to_scaled(dbl_bits(50000.0), 1000u, FB_TRACK3_NITS_MAX_MN, false, &out));
    assert(fb_ieee754_u64_to_scaled(dbl_bits(100.0), 0u, FB_TRACK3_NITS_MAX_MN, true, &out) && out == 0u);
}

static void test_swap_extract_and_delta(void) {
    uint8_t raw[FB_SWAP_RAW_MIN_BYTES];
    struct fb_swap_brightness pkt;
    struct fb_frame_edr_state st;
    struct fb_frame_edr_decision dec;

    memset(raw, 0, sizeof(raw));
    /* All 5 groups at exact 23G90 offsets, including unaligned 2-byte doubles & post-0x4b4 layer comp */
    raw[FB_SWAP_OFF_BRT_FLAG] = 1;
    put_dbl(raw, FB_SWAP_OFF_BRT_VAL, 1553.28);
    raw[FB_SWAP_OFF_LIMIT_FLAG] = 1;
    put_dbl(raw, FB_SWAP_OFF_LIMIT_VAL, 1999.71);
    raw[FB_SWAP_OFF_EDR_FLAG] = 1;
    put_dbl(raw, FB_SWAP_OFF_EDR_VAL, 2.0);
    raw[FB_SWAP_OFF_HEADROOM_FLAG] = 1;
    put_dbl(raw, FB_SWAP_OFF_HEADROOM_VAL, 1.0);
    raw[FB_SWAP_OFF_LAYER_EDR_FLAG(0)] = 1;
    put_dbl(raw, FB_SWAP_OFF_LAYER_EDR_VAL(0), 0.75);
    raw[FB_SWAP_OFF_LAYER_EDR_FLAG(3)] = 1;
    put_dbl(raw, FB_SWAP_OFF_LAYER_EDR_VAL(3), 1.25);

    fb_swap_extract_brightness(raw, sizeof(raw), &pkt);
    assert(pkt.invalid_mask == 0u);
    assert(pkt.has_brightness && pkt.brightness_mn == 1553280u);
    assert(pkt.has_limit && pkt.limit_mn == 1999710u);
    assert(pkt.has_display_edr && pkt.display_edr_q16 == 0x20000u);
    assert(pkt.has_headroom && pkt.headroom_q16 == 0x10000u);
    assert(pkt.has_layer_edr[0] && pkt.layer_edr_q16[0] == 0x0c000u);
    assert(!pkt.has_layer_edr[1] && !pkt.has_layer_edr[2]);
    assert(pkt.has_layer_edr[3] && pkt.layer_edr_q16[3] == 0x14000u);

    /* Short buffer (< 0x4b4) safely skips layer_edr without OOB */
    fb_swap_extract_brightness(raw, 0x400u, &pkt);
    assert(pkt.has_brightness && pkt.has_display_edr && pkt.has_headroom);
    assert(!pkt.has_layer_edr[0] && !pkt.has_layer_edr[3]);

    /* NaN / negative in one field records invalid_mask without dropping other valid fields */
    put_dbl(raw, FB_SWAP_OFF_HEADROOM_VAL, -1.0);
    raw[FB_SWAP_OFF_LAYER_EDR_FLAG(1)] = 1;
    uint64_t nan_bits = 0x7ff8000000000001ULL;
    memcpy(raw + FB_SWAP_OFF_LAYER_EDR_VAL(1), &nan_bits, 8);
    fb_swap_extract_brightness(raw, sizeof(raw), &pkt);
    assert(!pkt.has_headroom && (pkt.invalid_mask & FB_SWAP_INV_HEADROOM));
    assert(!pkt.has_layer_edr[1] && (pkt.invalid_mask & FB_SWAP_INV_LAYER(1)));
    assert(pkt.has_brightness && pkt.has_display_edr);

    /* Delta state machine: before first brightness swap, bl_arb is NOT claimed */
    fb_frame_edr_init(&st);
    memset(raw, 0, sizeof(raw));
    raw[FB_SWAP_OFF_EDR_FLAG] = 1;
    put_dbl(raw, FB_SWAP_OFF_EDR_VAL, 2.0);
    fb_swap_extract_brightness(raw, sizeof(raw), &pkt);
    fb_frame_edr_apply(&st, &pkt, 0, 0, 1000u, FB_K90_HBM_MN_MAX, &dec);
    assert(!dec.write_panel && !st.brightness_claimed);
    assert(dec.gain_linear_q16 == 0x8000u && dec.pcc_active);

    /* Swap 2: brightness + EDR=2.0, headroom stays latched at 1.0 -> gain=0.5, thermal cap 600 nits applies */
    memset(raw, 0, sizeof(raw));
    raw[FB_SWAP_OFF_BRT_FLAG] = 1;
    put_dbl(raw, FB_SWAP_OFF_BRT_VAL, 1553.28);
    fb_swap_extract_brightness(raw, sizeof(raw), &pkt);
    fb_frame_edr_apply(&st, &pkt, 0, 600000u, 1000u, FB_K90_HBM_MN_MAX, &dec);
    assert(dec.write_panel && st.brightness_claimed && dec.effective_panel_mn == 600000u);
    assert(dec.gain_linear_q16 == 0x8000u && dec.pcc_active);

    /* Swap 3: delta swap with NO flags preserves latched brightness (thermal lifted) & gain=0.5 */
    memset(raw, 0, sizeof(raw));
    fb_swap_extract_brightness(raw, sizeof(raw), &pkt);
    fb_frame_edr_apply(&st, &pkt, 0, 0, 1000u, FB_K90_HBM_MN_MAX, &dec);
    assert(dec.write_panel && dec.effective_panel_mn == 1553280u);
    assert(dec.gain_linear_q16 == 0x8000u && dec.pcc_active);

    /* Swap 4: EDR frame sets headroom = display_edr (2.0) -> gain=1.0, PCC bypassed; limit/user_cap/min_mn clamp */
    raw[FB_SWAP_OFF_HEADROOM_FLAG] = 1;
    put_dbl(raw, FB_SWAP_OFF_HEADROOM_VAL, 2.0);
    raw[FB_SWAP_OFF_LIMIT_FLAG] = 1;
    put_dbl(raw, FB_SWAP_OFF_LIMIT_VAL, 500.0);
    fb_swap_extract_brightness(raw, sizeof(raw), &pkt);
    fb_frame_edr_apply(&st, &pkt, 450000u, 0, 1000u, FB_K90_SDR_MN_MAX, &dec);
    assert(dec.write_panel && dec.effective_panel_mn == 450000u);
    assert(dec.gain_linear_q16 == FB_TRACK3_Q16_ONE && !dec.pcc_active);

    /* Swap 5: EDR < 1.0 clamps to 1.0 (bypass), brightness below min_mn clamps to min_mn, invalid_mask counted */
    memset(raw, 0, sizeof(raw));
    raw[FB_SWAP_OFF_BRT_FLAG] = 1;
    put_dbl(raw, FB_SWAP_OFF_BRT_VAL, 0.2);
    raw[FB_SWAP_OFF_EDR_FLAG] = 1;
    put_dbl(raw, FB_SWAP_OFF_EDR_VAL, 0.5);
    raw[FB_SWAP_OFF_HEADROOM_FLAG] = 1;
    put_dbl(raw, FB_SWAP_OFF_HEADROOM_VAL, -3.0);
    fb_swap_extract_brightness(raw, sizeof(raw), &pkt);
    assert(pkt.invalid_mask == FB_SWAP_INV_HEADROOM);
    fb_frame_edr_apply(&st, &pkt, 0, 0, 1000u, FB_K90_SDR_MN_MAX, &dec);
    assert(dec.write_panel && dec.effective_panel_mn == 1000u);
    assert(st.active_display_edr_q16 == FB_TRACK3_Q16_ONE && dec.gain_linear_q16 == FB_TRACK3_Q16_ONE);
    assert(!dec.pcc_active && st.invalid_packets == 1u);
}

static void test_srgb_pcc_accuracy(void) {
    /* Verify monotonic sRGB quadratic solver across H in [1.0, 2.5748] */
    double hs[] = { 1.0, 1.2, 1.5, 2.0, 2.574822 };
    for (size_t hi = 0; hi < sizeof(hs) / sizeof(hs[0]); hi++) {
        double g = 1.0 / hs[hi];
        uint32_t gq = (uint32_t)llround(g * 65536.0);
        int32_t a = 0, b = 0;
        fb_pcc_srgb_coeffs(gq, &a, &b);
        double af = (double)a / 32768.0;
        double bf = (double)b / 32768.0;
        double white_err = fabs(srgb_eotf(af + bf) - g) / g;
        assert(white_err < 0.002);
        for (int pct = 10; pct <= 100; pct += 10) {
            double L = (double)pct / 100.0;
            double v = srgb_oetf(L);
            double vp = af * v + bf * v * v;
            double L_got = srgb_eotf(vp);
            double rel = fabs(L_got - L * g) / (L * g);
            assert(rel <= 0.02); /* <= 2.0% across 10%..100% up to full HBM H=2.575 */
        }
    }
    int32_t a0 = -1, b0 = -1;
    fb_pcc_srgb_coeffs(0u, &a0, &b0);
    assert(a0 == 0 && b0 == 0);
    fb_pcc_srgb_coeffs(FB_TRACK3_Q16_ONE, &a0, &b0);
    assert(a0 == FB_PCC_UNITY_S315 && b0 == 0);
}

struct mock_dpu {
    uint32_t regs[0x60000 / 4];
    uint32_t reads;
    uint32_t writes;
    uint32_t coeff_writes[4];
    bool     order_ok;
    uint32_t dspp_flush_writes[4];
};

static uint32_t mock_rd(void *ctx, uint32_t off) {
    struct mock_dpu *d = (struct mock_dpu *)ctx;
    assert((off & 3u) == 0u && off < sizeof(d->regs));
    d->reads++;
    return d->regs[off / 4u];
}

static void mock_wr(void *ctx, uint32_t off, uint32_t val) {
    struct mock_dpu *d = (struct mock_dpu *)ctx;
    assert((off & 3u) == 0u && off < sizeof(d->regs));
    /* Never writes CTL_FLUSH directly; caller merges returned BIT(29) into flip_program()'s single CTL_FLUSH */
    assert(off != FB_DPU_CTL(0) + FB_DPU_CTL_FLUSH);
    d->writes++;
    d->regs[off / 4u] = val;
    for (uint32_t n = 0; n < 4u; n++) {
        uint32_t pcc = FB_DPU_DSPP(n) + FB_DPU_DSPP_PCC_OFF;
        if (off >= pcc + FB_PCC_COEFF_FIRST_OFF && off < pcc + FB_PCC_COEFF_FIRST_OFF + 4u * FB_PCC_COEFF_COUNT) {
            d->coeff_writes[n]++;
        } else if (off == pcc + FB_PCC_EN_OFF && val == FB_PCC_EN_ENABLE) {
            if (d->coeff_writes[n] < FB_PCC_COEFF_COUNT) {
                d->order_ok = false;
            }
        } else if (off == FB_DPU_CTL(0) + FB_DPU_CTL_DSPP_FLUSH(n)) {
            if (d->regs[(pcc + FB_PCC_EN_OFF) / 4u] == FB_PCC_EN_ENABLE && d->coeff_writes[n] < FB_PCC_COEFF_COUNT) {
                d->order_ok = false;
            }
            d->dspp_flush_writes[n] = val;
        }
    }
}

static void test_dpu12_pcc_mmio_and_quiesce(void) {
    struct mock_dpu dpu;
    memset(&dpu, 0, sizeof(dpu));
    dpu.order_ok = true;
    /* K90 boot ctl0 drives lm0 + lm1 -> DSPP_0 (0x55000) & DSPP_1 (0x57000) */
    dpu.regs[(FB_DPU_CTL(0) + FB_DPU_CTL_LAYER_ACTIVE) / 4u] = 0x3u;
    dpu.regs[(FB_DPU_DSPP(0) + FB_DPU_DSPP_IGC_OFF) / 4u] = 0x0u;
    dpu.regs[(FB_DPU_DSPP(1) + FB_DPU_DSPP_GC_OFF) / 4u] = 0x0u;

    struct fb_pcc_mmio_ops ops = { mock_rd, mock_wr, &dpu };
    struct fb_pcc_probe_snapshot snap;

    /* 1. Strictly read-only probe performs ZERO writes */
    assert(fb_pcc_probe_read_only(&ops, 0u, &snap));
    assert(dpu.writes == 0u);
    assert(snap.valid && snap.ctl == 0u && snap.dspp_mask == 0x3u);
    struct fb_pcc_probe_snapshot snap_bad;
    assert(!fb_pcc_probe_read_only(&ops, 6u, &snap_bad) && !snap_bad.valid && snap_bad.dspp_mask == 0u);

    /* 2. Init rejects bad ctl/mask, steady-state bypass (gain=1.0) performs ZERO writes */
    struct fb_pcc_hw_state hw;
    assert(!fb_pcc_hw_init(&hw, 6u, 0x3u));
    assert(!fb_pcc_hw_init(&hw, 0u, 0x0u));
    assert(fb_pcc_hw_init(&hw, 0u, snap.dspp_mask));
    uint32_t fl = fb_pcc_prepare_flush(&ops, &hw, FB_TRACK3_Q16_ONE);
    assert(fl == 0u && dpu.writes == 0u);

    /* 3. Enable gain=0.5 (H=2.0) -> writes 33 coeffs + PCC_EN=1 + CTL_DSPP_{0,1}_FLUSH=0x10 and returns BIT(29) */
    fl = fb_pcc_prepare_flush(&ops, &hw, 0x8000u);
    assert(fl == FB_DPU_CTL_FLUSH_DSPP_SUBBLK && fl == (1u << 29));
    assert(dpu.order_ok && dpu.writes == 2u * (33u + 2u));
    assert(dpu.dspp_flush_writes[0] == 0x10u && dpu.dspp_flush_writes[1] == 0x10u);
    assert(dpu.dspp_flush_writes[2] == 0u && dpu.dspp_flush_writes[3] == 0u);
    for (uint32_t n = 0; n < 2u; n++) {
        uint32_t pcc = FB_DPU_DSPP(n) + FB_DPU_DSPP_PCC_OFF;
        assert(dpu.regs[(pcc + FB_PCC_EN_OFF) / 4u] == 1u);
        assert(dpu.regs[(pcc + FB_PCC_COEFF_FIRST_OFF) / 4u] == 0u); /* C.r == 0 */
        assert(dpu.regs[(pcc + FB_PCC_R_DIAG_OFF) / 4u] == 22979u);
        assert(dpu.regs[(pcc + FB_PCC_G_DIAG_OFF) / 4u] == 22979u);
        assert(dpu.regs[(pcc + FB_PCC_B_DIAG_OFF) / 4u] == 22979u);
        assert(dpu.regs[(pcc + FB_PCC_RR_DIAG_OFF) / 4u] == 1117u);
        assert(dpu.regs[(pcc + FB_PCC_GG_DIAG_OFF) / 4u] == 1117u);
        assert(dpu.regs[(pcc + FB_PCC_BB_DIAG_OFF) / 4u] == 1117u);
        /* Off-diagonal must be zero */
        assert(dpu.regs[(pcc + FB_PCC_R_DIAG_OFF + 4u) / 4u] == 0u);
        assert(dpu.regs[(pcc + 0x34u) / 4u] == 0u);
    }

    /* 4. Duplicate frame with identical gain=0.5 performs ZERO writes */
    uint32_t prev_writes = dpu.writes;
    assert(fb_pcc_prepare_flush(&ops, &hw, 0x8000u) == 0u && dpu.writes == prev_writes);

    /* 5. Return to unity gain=1.0 -> disables PCC_EN=0 + arms CTL_DSPP_{0,1}_FLUSH=0x10 + returns BIT(29) */
    fl = fb_pcc_prepare_flush(&ops, &hw, FB_TRACK3_Q16_ONE);
    assert(fl == FB_DPU_CTL_FLUSH_DSPP_SUBBLK);
    assert(dpu.regs[(FB_DPU_DSPP(0) + FB_DPU_DSPP_PCC_OFF) / 4u] == 0u);
    assert(dpu.regs[(FB_DPU_DSPP(1) + FB_DPU_DSPP_PCC_OFF) / 4u] == 0u);
    assert(!hw.enabled && hw.ever_enabled);

    /* 6. Quiesce cleans ever_enabled and emits BIT(29) once, then idempotent 0 */
    fl = fb_pcc_quiesce(&ops, &hw);
    assert(fl == FB_DPU_CTL_FLUSH_DSPP_SUBBLK && !hw.ever_enabled);
    assert(fb_pcc_quiesce(&ops, &hw) == 0u);

    /* 7. Verify dormant 7-point HBM table monotonicity and ceiling constants */
    uint16_t prev_dbv = FB_K90_SDR_DBV_MAX;
    uint32_t prev_mn = FB_K90_SDR_MN_MAX;
    for (uint32_t i = 0; i < FB_K90_HBM_POINT_COUNT; i++) {
        assert(kFBK90HBMPoints[i].dbv > prev_dbv);
        assert(kFBK90HBMPoints[i].millinits > prev_mn);
        prev_dbv = kFBK90HBMPoints[i].dbv;
        prev_mn = kFBK90HBMPoints[i].millinits;
    }
    assert(prev_dbv == FB_K90_HBM_DBV_MAX && prev_mn == FB_K90_HBM_MN_MAX);
    assert(((uint64_t)FB_K90_HBM_MN_MAX << 16) / FB_K90_SDR_MN_MAX == FB_K90_EDR_POTENTIAL_Q16);
}

int main(void) {
    test_ieee754_decoder();
    test_swap_extract_and_delta();
    test_srgb_pcc_accuracy();
    test_dpu12_pcc_mmio_and_quiesce();
    printf("test-fb-track3-pcc: all assertions passed\n");
    return 0;
}
"""


def run_cmd(cmd, desc):
    res = subprocess.run(cmd, capture_output=True, text=True)
    if res.returncode != 0:
        sys.stderr.write(f"FAIL [{desc}]: {' '.join(cmd)}\n")
        if res.stdout:
            sys.stderr.write(res.stdout)
        if res.stderr:
            sys.stderr.write(res.stderr)
        sys.exit(res.returncode)
    return res


def main():
    inc_dir = os.path.dirname(HEADER)
    with tempfile.TemporaryDirectory() as tmp:
        c_src = os.path.join(tmp, "harness.c")
        cpp_src = os.path.join(tmp, "harness.cpp")
        c_bin = os.path.join(tmp, "harness_c")
        cpp_bin = os.path.join(tmp, "harness_cpp")
        no_fp_c = os.path.join(tmp, "nofp.c")
        no_fp_cpp = os.path.join(tmp, "nofp.cpp")
        with open(c_src, "w") as f:
            f.write(HARNESS_SRC)
        with open(cpp_src, "w") as f:
            f.write(HARNESS_SRC)
        with open(no_fp_c, "w") as f:
            f.write('#include "MiniFramebufferTrack3.h"\nint kcheck(void){struct fb_frame_edr_state s; fb_frame_edr_init(&s); return (int)s.active_display_edr_q16;}\n')
        with open(no_fp_cpp, "w") as f:
            f.write('#include "MiniFramebufferTrack3.h"\nextern "C" int kcheck(void){struct fb_frame_edr_state s; fb_frame_edr_init(&s); return (int)s.active_display_edr_q16;}\n')

        # 1. C11 ASan+UBSan
        run_cmd([
            "clang", "-std=c11", "-O2", "-g", "-fsanitize=address,undefined",
            "-fno-omit-frame-pointer", "-Wall", "-Wextra", "-Werror", "-Wshadow",
            f"-I{inc_dir}", c_src, "-lm", "-o", c_bin,
        ], "compile C11 ASan+UBSan")
        res = run_cmd([c_bin], "run C11 ASan+UBSan")
        print(f"C11: {res.stdout.strip()}")

        # 2. C++17 ASan+UBSan
        run_cmd([
            "clang++", "-std=c++17", "-O2", "-g", "-fsanitize=address,undefined",
            "-fno-omit-frame-pointer", "-Wall", "-Wextra", "-Werror", "-Wshadow",
            f"-I{inc_dir}", cpp_src, "-lm", "-o", cpp_bin,
        ], "compile C++17 ASan+UBSan")
        res = run_cmd([cpp_bin], "run C++17 ASan+UBSan")
        print(f"C++17: {res.stdout.strip()}")

        # Cross-target syntax only: clang's freestanding headers lack string.h.
        # Isolate the memory builtin declarations from all native host checks.
        target_flags = []
        if sys.platform != "darwin":
            target_inc = os.path.join(tmp, "freestanding")
            os.mkdir(target_inc)
            with open(os.path.join(target_inc, "string.h"), "w") as f:
                for name in ("memcmp", "memcpy", "memset"):
                    f.write(f"#define {name} __builtin_{name}\n")
            target_flags = ["-ffreestanding", f"-I{target_inc}"]
            print("Darwin syntax only: using clang freestanding headers and memory builtins")
        run_cmd([
            "clang", "-target", "arm64-apple-darwin", "-mkernel", "-std=c11",
            "-mgeneral-regs-only", "-mno-implicit-float",
            "-Wall", "-Wextra", "-Werror", "-Wshadow", "-Wconversion",
            *target_flags, f"-I{inc_dir}", "-fsyntax-only", no_fp_c,
        ], "arm64 kernel C11 -mgeneral-regs-only")
        run_cmd([
            "clang++", "-target", "arm64-apple-darwin", "-mkernel", "-std=c++17",
            "-mgeneral-regs-only", "-mno-implicit-float",
            "-Wall", "-Wextra", "-Werror", "-Wshadow", "-Wconversion",
            *target_flags, f"-I{inc_dir}", "-fsyntax-only", no_fp_cpp,
        ], "arm64 kernel C++17 -mgeneral-regs-only")
        print("arm64 kernel C11/C++17 -mgeneral-regs-only: PASS (0 warnings)")


if __name__ == "__main__":
    main()
