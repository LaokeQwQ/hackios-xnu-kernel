#!/usr/bin/env python3
"""Host ASan+UBSan, mutation, and arm64 -mgeneral-regs-only verification for MiniFramebufferColorMatrix.h."""

import math
import os
import re
import subprocess
import sys
import tempfile

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
KERNEL_ROOT = os.path.abspath(os.path.join(SCRIPT_DIR, "..", ".."))
IOKIT_DIR = os.path.join(KERNEL_ROOT, "xnu", "files", "iokit", "Kernel")
HEADER = os.path.join(IOKIT_DIR, "MiniFramebufferColorMatrix.h")
PCC_INC = os.path.join(IOKIT_DIR, "MiniFramebufferPCC.inc")
SYSCTLS_INC = os.path.join(IOKIT_DIR, "MiniFramebufferSysctls.inc")

HARNESS_SRC = r"""
#include <assert.h>
#include <limits.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "MiniFramebufferColorMatrix.h"

static double srgb_eotf(double v) {
    return v <= 0.04045 ? (v / 12.92) : pow((v + 0.055) / 1.055, 2.4);
}

static double srgb_oetf(double l) {
    return l <= 0.0031308 ? (12.92 * l) : (1.055 * pow(l, 1.0 / 2.4) - 0.055);
}

static int32_t s315_unpack(uint32_t raw) {
    assert((raw & ~FB_PCC_S315_MASK) == 0u);
    if (raw & (1u << 17)) {
        return (int32_t)(raw | ~FB_PCC_S315_MASK);
    }
    return (int32_t)raw;
}

static int64_t dbl_to_s3132(double v) {
    return (int64_t)llround(v * 4294967296.0);
}

struct mock_dpu {
    uint32_t regs[0x60000 / 4];
    uint32_t reads;
    uint32_t writes;
    uint32_t coeff_writes[4];
    uint32_t dspp_flush_writes[4];
    uint32_t dspp_flush_count[4];
    bool     order_ok;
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
    /* Never writes CTL_FLUSH directly; caller merges returned BIT(29) into CTL_FLUSH. */
    assert(off != FB_DPU_CTL(0) + FB_DPU_CTL_FLUSH);
    d->writes++;
    d->regs[off / 4u] = val;
    for (uint32_t n = 0; n < 4u; n++) {
        uint32_t pcc = FB_DPU_DSPP(n) + FB_DPU_DSPP_PCC_OFF;
        if (off >= pcc + FB_PCC_COEFF_FIRST_OFF &&
            off < pcc + FB_PCC_COEFF_FIRST_OFF + 4u * FB_PCC_COEFF_COUNT) {
            d->coeff_writes[n]++;
        } else if (off == pcc + FB_PCC_EN_OFF && val == FB_PCC_EN_ENABLE) {
            if (d->coeff_writes[n] < FB_PCC_COEFF_COUNT) {
                d->order_ok = false;
            }
        } else if (off == FB_DPU_CTL(0) + FB_DPU_CTL_DSPP_FLUSH(n)) {
            d->dspp_flush_writes[n] = val;
            d->dspp_flush_count[n]++;
        }
    }
}

static void setup_k90_dpu(struct mock_dpu *dpu, uint32_t igc, uint32_t gc) {
    memset(dpu, 0, sizeof(*dpu));
    dpu->order_ok = true;
    /* K90 boot ctl0 drives LM0 + LM1 -> DSPP_0 (0x55000) & DSPP_1 (0x57000). */
    dpu->regs[(FB_DPU_CTL(0) + FB_DPU_CTL_LAYER_ACTIVE) / 4u] = 0x3u;
    for (uint32_t n = 0; n < 2u; n++) {
        dpu->regs[(FB_DPU_DSPP(n) + FB_DPU_DSPP_IGC_OFF) / 4u] = igc;
        dpu->regs[(FB_DPU_DSPP(n) + FB_DPU_DSPP_GC_OFF) / 4u] = gc;
    }
}

static void test_identity_and_clamping(void) {
    int64_t id[FB_MATRIX_ELEMENTS];
    fb_matrix_fill_identity(id);
    assert(fb_matrix_is_identity(id));

    /* Tolerance +/- 1 LSB of s3.15 (< 2^16 in S31.32) stays identity; 2^17 breaks identity. */
    id[0] = FB_MATRIX_S3132_ONE - FB_MATRIX_IDENTITY_TOL;
    id[1] = FB_MATRIX_IDENTITY_TOL;
    assert(fb_matrix_is_identity(id));
    id[1] = FB_MATRIX_IDENTITY_TOL + 1;
    assert(!fb_matrix_is_identity(id));

    /* Safe extreme clamping with zero UBSan signed overflow. */
    assert(fb_s3132_to_s315(0) == 0);
    assert(fb_s3132_to_s315(FB_MATRIX_S3132_ONE) == FB_PCC_S315_ONE);
    assert(fb_s3132_to_s315(-FB_MATRIX_S3132_ONE) == -FB_PCC_S315_ONE);
    assert(fb_s3132_to_s315(INT64_MAX) == FB_PCC_S315_MAX);
    assert(fb_s3132_to_s315(INT64_MIN) == FB_PCC_S315_MIN);
    assert(fb_s3132_to_s315(100LL * FB_MATRIX_S3132_ONE) == FB_PCC_S315_MAX);
    assert(fb_s3132_to_s315(-100LL * FB_MATRIX_S3132_ONE) == FB_PCC_S315_MIN);

    /* 18-bit two's-complement packing masks upper 14 bits cleanly. */
    uint32_t neg_one = fb_s315_pack(-FB_PCC_S315_ONE);
    assert((neg_one & ~FB_PCC_S315_MASK) == 0u);
    assert(neg_one == 0x38000u);
    assert(s315_unpack(neg_one) == -FB_PCC_S315_ONE);
    uint32_t neg_min = fb_s315_pack(FB_PCC_S315_MIN);
    assert(neg_min == 0x20000u && s315_unpack(neg_min) == FB_PCC_S315_MIN);
    uint32_t pos_max = fb_s315_pack(FB_PCC_S315_MAX);
    assert(pos_max == 0x1ffffu && s315_unpack(pos_max) == FB_PCC_S315_MAX);

    /* Extreme matrix passes through encoder without UB. */
    int64_t crazy[FB_MATRIX_ELEMENTS] = {
        INT64_MAX, INT64_MIN, 0,
        INT64_MIN, INT64_MAX, -100LL * FB_MATRIX_S3132_ONE,
        0, 0, FB_MATRIX_S3132_ONE,
    };
    struct fb_pcc_regs regs;
    fb_pcc_encode_matrix(crazy, true, &regs);
    assert(!regs.bypass);
    assert(s315_unpack(regs.lin[0][0]) == FB_PCC_S315_MAX);
    assert(s315_unpack(regs.lin[0][1]) == FB_PCC_S315_MIN);
    fb_pcc_encode_matrix(crazy, false, &regs);
    assert(!regs.bypass);
    assert(s315_unpack(regs.lin[0][0]) == FB_PCC_S315_MAX);
}

static void test_night_shift_srgb_diagonal(void) {
    struct mock_dpu dpu;
    setup_k90_dpu(&dpu, 0u, 0u); /* UEFI IGC=0, GC=0 -> auto-detects sRGB domain */

    struct fb_pcc_mmio_ops ops = { mock_rd, mock_wr, &dpu };
    struct fb_color_pcc_state st;
    fb_color_pcc_init(&st);
    assert(fb_color_pcc_attach_hw(&st, &ops, 0u));
    assert(st.hw_ready && st.ctl == 0u && st.dspp_mask == 0x3u && !st.hw_linear_detected);
    assert(dpu.writes == 0u); /* attach is strictly read-only */

    /* Night Shift warm tint: diag(1.0, 0.72, 0.42). */
    const double gains[3] = { 1.0, 0.72, 0.42 };
    int64_t ns[FB_MATRIX_ELEMENTS] = {
        dbl_to_s3132(gains[0]), 0, 0,
        0, dbl_to_s3132(gains[1]), 0,
        0, 0, dbl_to_s3132(gains[2]),
    };

    /* Tiny float-rounding overshoot (+4096 <= FB_MATRIX_IDENTITY_TOL) stays on 2nd-order sRGB quadratic curve. */
    int64_t ns_overshoot[FB_MATRIX_ELEMENTS] = {
        FB_MATRIX_S3132_ONE + 4096, 0, 0,
        0, dbl_to_s3132(0.72), 0,
        0, 0, dbl_to_s3132(0.42),
    };
    struct fb_pcc_regs ov_regs;
    fb_pcc_encode_matrix(ns_overshoot, false, &ov_regs);
    assert(!ov_regs.bypass && ov_regs.quad[1] > 0u && ov_regs.quad[2] > 0u);
    assert(s315_unpack(ov_regs.lin[0][0]) == FB_PCC_S315_ONE && ov_regs.quad[0] == 0u);

    /* Policy=0 (safe default): stores matrix, zero MMIO flush needed, zero writes. */
    assert(fb_color_pcc_set_matrix(&st, FB_MATRIX_TYPE_COLOR, ns));
    assert(!fb_color_pcc_needs_hw_flush(&st));
    assert(fb_color_pcc_prepare_flush(&st, &ops) == 0u);
    assert(dpu.writes == 0u && !st.hw_active);

    /* Enable policy=1 (auto -> sRGB): needs flush, writes 33 coeffs before PCC_EN=1 on DSPP_0 & DSPP_1. */
    fb_color_pcc_set_policy(&st, true, FB_PCC_SPACE_AUTO);
    assert(fb_color_pcc_needs_hw_flush(&st));
    uint32_t fl = fb_color_pcc_prepare_flush(&st, &ops);
    assert(fl == FB_DPU_CTL_FLUSH_DSPP_SUBBLK);
    assert(dpu.order_ok && st.hw_active && st.hw_writes == 1u);
    assert(dpu.writes == 2u * (FB_PCC_COEFF_COUNT + 2u));
    assert(dpu.dspp_flush_writes[0] == FB_DPU_CTL_DSPP_PCC_BIT);
    assert(dpu.dspp_flush_writes[1] == FB_DPU_CTL_DSPP_PCC_BIT);
    assert(dpu.dspp_flush_count[2] == 0u && dpu.dspp_flush_count[3] == 0u);

    for (uint32_t n = 0; n < 2u; n++) {
        uint32_t pcc = FB_DPU_DSPP(n) + FB_DPU_DSPP_PCC_OFF;
        assert(dpu.regs[(pcc + FB_PCC_EN_OFF) / 4u] == FB_PCC_EN_ENABLE);
        for (uint32_t ch = 0; ch < 3u; ch++) {
            int32_t want_a = 0, want_b = 0;
            fb_pcc_srgb_coeffs(fb_s3132_unit_to_q16(ns[ch * 3u + ch]), &want_a, &want_b);
            uint32_t lin_reg = dpu.regs[(pcc + FB_PCC_LIN_OFF(ch, ch)) / 4u];
            uint32_t quad_off = (ch == 0u) ? FB_PCC_RR_DIAG_OFF :
                                (ch == 1u) ? FB_PCC_GG_DIAG_OFF : FB_PCC_BB_DIAG_OFF;
            uint32_t quad_reg = dpu.regs[(pcc + quad_off) / 4u];
            assert(s315_unpack(lin_reg) == want_a);
            assert(s315_unpack(quad_reg) == want_b);
            /* Verify sRGB white-point accuracy against OETF(gain). */
            double v_out = ((double)want_a + (double)want_b) / 32768.0;
            double lin_out = srgb_eotf(v_out);
            assert(fabs(lin_out - gains[ch]) / gains[ch] < 0.005);
            for (uint32_t c = 0; c < 3u; c++) {
                if (c != ch) {
                    assert(dpu.regs[(pcc + FB_PCC_LIN_OFF(ch, c)) / 4u] == 0u);
                }
            }
        }
    }

    /* Duplicate identical matrix: idempotent, 0 writes. */
    uint32_t prev_w = dpu.writes;
    assert(fb_color_pcc_set_matrix(&st, FB_MATRIX_TYPE_COLOR, ns));
    assert(!fb_color_pcc_needs_hw_flush(&st));
    assert(fb_color_pcc_prepare_flush(&st, &ops) == 0u);
    assert(dpu.writes == prev_w);

    /* Non-color slot 4 write does NOT dirty PCC. */
    int64_t slot4[FB_MATRIX_ELEMENTS] = { 1, 2, 3, 4, 5, 6, 7, 8, 9 };
    assert(fb_color_pcc_set_matrix(&st, 4u, slot4));
    assert(!fb_color_pcc_needs_hw_flush(&st));
    assert(fb_color_pcc_prepare_flush(&st, &ops) == 0u);
    int64_t rb[FB_MATRIX_ELEMENTS];
    assert(fb_color_pcc_get_matrix(&st, 4u, rb) && memcmp(rb, slot4, FB_MATRIX_BYTES) == 0);
    assert(fb_color_pcc_get_matrix(&st, FB_MATRIX_TYPE_COLOR, rb) && memcmp(rb, ns, FB_MATRIX_BYTES) == 0);

    /* Return to identity -> disables PCC_EN=0 + arms DSPP flush + returns BIT(29). */
    int64_t id[FB_MATRIX_ELEMENTS];
    fb_matrix_fill_identity(id);
    assert(fb_color_pcc_set_matrix(&st, FB_MATRIX_TYPE_COLOR, id));
    assert(fb_color_pcc_needs_hw_flush(&st));
    fl = fb_color_pcc_prepare_flush(&st, &ops);
    assert(fl == FB_DPU_CTL_FLUSH_DSPP_SUBBLK);
    assert(!st.hw_active && st.hw_bypasses == 1u);
    assert(dpu.regs[(FB_DPU_DSPP(0) + FB_DPU_DSPP_PCC_OFF + FB_PCC_EN_OFF) / 4u] == FB_PCC_EN_DISABLE);
    assert(dpu.regs[(FB_DPU_DSPP(1) + FB_DPU_DSPP_PCC_OFF + FB_PCC_EN_OFF) / 4u] == FB_PCC_EN_DISABLE);
    assert(!fb_color_pcc_needs_hw_flush(&st));
    assert(fb_color_pcc_prepare_flush(&st, &ops) == 0u);
}

static void test_true_tone_asymmetric_3x3_and_linear_domain(void) {
    /* Asymmetric True Tone chromatic adaptation matrix with positive AND negative off-diagonals. */
    const double tt_d[3][3] = {
        {  0.96,  0.03, -0.02 }, /* row_sum = 0.97 */
        { -0.04,  0.88,  0.02 }, /* row_sum = 0.86 */
        {  0.01, -0.05,  0.64 }, /* row_sum = 0.60 */
    };
    int64_t tt[FB_MATRIX_ELEMENTS];
    for (uint32_t r = 0; r < 3u; r++) {
        for (uint32_t c = 0; c < 3u; c++) {
            tt[r * 3u + c] = dbl_to_s3132(tt_d[r][c]);
        }
    }

    /* Part A: sRGB domain (IGC=0, GC=0) verifies exact non-transposed row-major layout, negative 18-bit pack,
     * and white-point chromaticity preservation (row sum == srgb_oetf(linear_row_sum)). */
    struct mock_dpu dpu;
    setup_k90_dpu(&dpu, 0u, 0u);
    struct fb_pcc_mmio_ops ops = { mock_rd, mock_wr, &dpu };
    struct fb_color_pcc_state st;
    fb_color_pcc_init(&st);
    assert(fb_color_pcc_attach_hw(&st, &ops, 0u));
    fb_color_pcc_set_policy(&st, true, FB_PCC_SPACE_AUTO);
    assert(fb_color_pcc_set_matrix(&st, FB_MATRIX_TYPE_COLOR, tt));
    assert(fb_color_pcc_prepare_flush(&st, &ops) == FB_DPU_CTL_FLUSH_DSPP_SUBBLK);
    assert(dpu.order_ok);

    uint32_t pcc0 = FB_DPU_DSPP(0) + FB_DPU_DSPP_PCC_OFF;
    /* Verify Qualcomm 4259ff7ae5 non-transposed offsets: 0x14 is M[0][1] (+0.03 > 0), 0x1c is M[1][0] (-0.04 < 0). */
    int32_t m01 = s315_unpack(dpu.regs[(pcc0 + 0x14u) / 4u]);
    int32_t m10 = s315_unpack(dpu.regs[(pcc0 + 0x1cu) / 4u]);
    int32_t m02 = s315_unpack(dpu.regs[(pcc0 + 0x18u) / 4u]);
    int32_t m20 = s315_unpack(dpu.regs[(pcc0 + 0x28u) / 4u]);
    int32_t m12 = s315_unpack(dpu.regs[(pcc0 + 0x24u) / 4u]);
    int32_t m21 = s315_unpack(dpu.regs[(pcc0 + 0x2cu) / 4u]);
    assert(m01 > 0 && m10 < 0);
    assert(m02 < 0 && m20 > 0);
    assert(m12 > 0 && m21 < 0);
    /* Verify upper 14 bits are masked cleanly on all negative registers. */
    assert((dpu.regs[(pcc0 + 0x1cu) / 4u] & ~FB_PCC_S315_MASK) == 0u);
    assert((dpu.regs[(pcc0 + 0x18u) / 4u] & ~FB_PCC_S315_MASK) == 0u);
    assert((dpu.regs[(pcc0 + 0x2cu) / 4u] & ~FB_PCC_S315_MASK) == 0u);
    /* Verify quadratic terms are 0 for general 3x3 and white-point row sums match srgb_oetf(row_sum). */
    assert(dpu.regs[(pcc0 + FB_PCC_RR_DIAG_OFF) / 4u] == 0u);
    assert(dpu.regs[(pcc0 + FB_PCC_GG_DIAG_OFF) / 4u] == 0u);
    assert(dpu.regs[(pcc0 + FB_PCC_BB_DIAG_OFF) / 4u] == 0u);
    for (uint32_t r = 0; r < 3u; r++) {
        double lin_sum = tt_d[r][0] + tt_d[r][1] + tt_d[r][2];
        double got_sum = 0.0;
        for (uint32_t c = 0; c < 3u; c++) {
            got_sum += (double)s315_unpack(dpu.regs[(pcc0 + FB_PCC_LIN_OFF(r, c)) / 4u]) / 32768.0;
        }
        double want_oetf = srgb_oetf(lin_sum);
        assert(fabs(got_sum - want_oetf) < 0.003);
    }

    /* Part B: Linear domain auto-detection (IGC=1, GC=1 on both DSPPs) programs exact s3.15 coefficients. */
    setup_k90_dpu(&dpu, 1u, 1u);
    fb_color_pcc_init(&st);
    assert(fb_color_pcc_attach_hw(&st, &ops, 0u));
    assert(st.hw_linear_detected && fb_color_pcc_effective_linear(&st));
    fb_color_pcc_set_policy(&st, true, FB_PCC_SPACE_AUTO);
    assert(fb_color_pcc_set_matrix(&st, FB_MATRIX_TYPE_COLOR, tt));
    assert(fb_color_pcc_prepare_flush(&st, &ops) == FB_DPU_CTL_FLUSH_DSPP_SUBBLK);
    for (uint32_t r = 0; r < 3u; r++) {
        for (uint32_t c = 0; c < 3u; c++) {
            int32_t got = s315_unpack(dpu.regs[(pcc0 + FB_PCC_LIN_OFF(r, c)) / 4u]);
            int32_t want = (int32_t)llround(tt_d[r][c] * 32768.0);
            assert(abs(got - want) <= 1);
        }
    }

    /* Mixed IGC=1 / GC=0 must fall back to sRGB unless overridden by FB_PCC_SPACE_LINEAR. */
    setup_k90_dpu(&dpu, 1u, 0u);
    fb_color_pcc_init(&st);
    assert(fb_color_pcc_attach_hw(&st, &ops, 0u));
    assert(!st.hw_linear_detected && !fb_color_pcc_effective_linear(&st));
    fb_color_pcc_set_policy(&st, true, FB_PCC_SPACE_LINEAR);
    assert(fb_color_pcc_effective_linear(&st));
    fb_color_pcc_set_policy(&st, true, FB_PCC_SPACE_SRGB);
    assert(!fb_color_pcc_effective_linear(&st));
}

static void test_policy_toggle_and_terminal_quiesce(void) {
    struct mock_dpu dpu;
    setup_k90_dpu(&dpu, 0u, 0u);
    struct fb_pcc_mmio_ops ops = { mock_rd, mock_wr, &dpu };
    struct fb_color_pcc_state st;

    /* Quiesce when PCC was never enabled: zero MMIO writes, returns 0. */
    fb_color_pcc_init(&st);
    assert(fb_color_pcc_attach_hw(&st, &ops, 0u));
    assert(fb_color_pcc_quiesce(&st, &ops) == 0u && dpu.writes == 0u);

    /* Activate PCC, disable via policy=0 (disables cleanly), re-enable via policy=1, then terminal quiesce. */
    fb_color_pcc_init(&st);
    assert(fb_color_pcc_attach_hw(&st, &ops, 0u));
    int64_t tint[FB_MATRIX_ELEMENTS] = {
        FB_MATRIX_S3132_ONE, 0, 0,
        0, dbl_to_s3132(0.8), 0,
        0, 0, dbl_to_s3132(0.5),
    };
    fb_color_pcc_set_policy(&st, true, FB_PCC_SPACE_AUTO);
    assert(fb_color_pcc_set_matrix(&st, FB_MATRIX_TYPE_COLOR, tint));
    assert(fb_color_pcc_prepare_flush(&st, &ops) == FB_DPU_CTL_FLUSH_DSPP_SUBBLK);
    assert(st.hw_active);

    /* Policy off -> bypass flush */
    fb_color_pcc_set_policy(&st, false, FB_PCC_SPACE_AUTO);
    assert(fb_color_pcc_needs_hw_flush(&st));
    assert(fb_color_pcc_prepare_flush(&st, &ops) == FB_DPU_CTL_FLUSH_DSPP_SUBBLK);
    assert(!st.hw_active && st.hw_ever_active);

    /* Policy on again -> restores tint */
    fb_color_pcc_set_policy(&st, true, FB_PCC_SPACE_AUTO);
    assert(fb_color_pcc_needs_hw_flush(&st));
    assert(fb_color_pcc_prepare_flush(&st, &ops) == FB_DPU_CTL_FLUSH_DSPP_SUBBLK);
    assert(st.hw_active);

    /* Terminal quiesce disables PCC and prevents any later flip_program(0) from re-enabling it. */
    uint32_t fl = fb_color_pcc_quiesce(&st, &ops);
    assert(fl == FB_DPU_CTL_FLUSH_DSPP_SUBBLK);
    assert(!st.hw_active && !st.hw_ever_active && !st.enabled_policy && st.hw_quiesces == 1u);
    assert(dpu.regs[(FB_DPU_DSPP(0) + FB_DPU_DSPP_PCC_OFF + FB_PCC_EN_OFF) / 4u] == FB_PCC_EN_DISABLE);
    assert(dpu.regs[(FB_DPU_DSPP(1) + FB_DPU_DSPP_PCC_OFF + FB_PCC_EN_OFF) / 4u] == FB_PCC_EN_DISABLE);
    uint32_t w_after_quiesce = dpu.writes;
    assert(!fb_color_pcc_needs_hw_flush(&st));
    assert(fb_color_pcc_prepare_flush(&st, &ops) == 0u && dpu.writes == w_after_quiesce);
    assert(fb_color_pcc_quiesce(&st, &ops) == 0u && dpu.writes == w_after_quiesce);
}

int main(void) {
    test_identity_and_clamping();
    test_night_shift_srgb_diagonal();
    test_true_tone_asymmetric_3x3_and_linear_domain();
    test_policy_toggle_and_terminal_quiesce();
    printf("test-fb-color-matrix: all assertions passed\n");
    return 0;
}
"""

MUTATIONS = [
    (
        "transpose-offdiag",
        "val = st->desired.lin[idx / 3u][idx % 3u];",
        "val = st->desired.lin[idx % 3u][idx / 3u];",
    ),
    (
        "drop-18bit-mask",
        "return ((uint32_t)v) & FB_PCC_S315_MASK;",
        "return (uint32_t)v;",
    ),
    (
        "drop-dspp-subblk-flush",
        "ops->wr(ops->ctx, FB_DPU_CTL(st->ctl) + FB_DPU_CTL_DSPP_FLUSH(n),\n\t\t    FB_DPU_CTL_DSPP_PCC_BIT);",
        "(void)pcc;",
    ),
    (
        "drop-ctl-flush-bit29",
        "return FB_DPU_CTL_FLUSH_DSPP_SUBBLK;",
        "return 0u;",
    ),
    (
        "pcc-en-before-coeffs",
        "ops->wr(ops->ctx, pcc + FB_PCC_EN_OFF, FB_PCC_EN_ENABLE);",
        "",
    ),
    (
        "quiesce-keeps-policy",
        "st->enabled_policy = false;",
        "/* mutated: keep policy enabled */",
    ),
]


SYSCTL_HARNESS = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Enforce XNU __DATA_CONST read-only semantics on TUNABLE at compile time! */
#ifdef TEST_BOOT_FB_PCC
#define TUNABLE(type, name, arg, def) const type name = (TEST_BOOT_FB_PCC)
#else
#define TUNABLE(type, name, arg, def) const type name = (def)
#endif

typedef uintptr_t vm_offset_t;
typedef struct { int locked; } IOLock;
static void IOLockLock(IOLock *l) { assert(l->locked == 0); l->locked = 1; }
static void IOLockUnlock(IOLock *l) { assert(l->locked == 1); l->locked = 0; }
static void IOLog(const char *fmt, ...) { (void)fmt; }
static void delay(uint32_t us) { (void)us; }
static uint64_t mach_absolute_time(void) { return 1000000ULL; }

#define FLIP_MDP                0x1000u
#define FLIP_CTL(n)             (FLIP_MDP + 0x15000u + 0x1000u * (n))
#define FLIP_CTL_FLUSH          0x018u
#define FLIP_CTL_START          0x01cu
#define FLIP_CTL_FLUSH_CTL      (1u << 17)
#define FLIP_DISP_GDSCR         0x0u
#define FLIP_DISP_AHB_CBCR      0x4u
#define FLIP_DISP_MDP_CBCR      0x8u

static uint32_t gDispCC[4] = { 0x80000000u, 0u, 0u, 0u };
static uint32_t gMdss[0x60000u / 4u];
static uint32_t gLastCtlFlush;
static uint32_t flip_rd(uint32_t off) { return gMdss[off / 4u]; }
static void flip_wr(uint32_t off, uint32_t val) {
    gMdss[off / 4u] = val;
    if (off == FLIP_CTL(0) + FLIP_CTL_FLUSH) {
        gLastCtlFlush = val;
        gMdss[off / 4u] = 0;
    }
}
static struct {
    vm_offset_t mdss, dispcc;
    uint32_t ctl;
    bool ready, needStart, pending;
    uint32_t probe_auto;
    uint64_t probe_deadline;
} flip;
static struct { IOLock *lock; } dcs;
static struct { bool asleep, dark; } panel;
static struct { bool asleep; } linkSleep;
static struct { bool paused; uint64_t busy; } still;
static void panel_rate(bool slow) { (void)slow; }
static bool flip_restore_autorefresh(void) { still.paused = false; flip.probe_auto = 0; return true; }

static bool PE_parse_boot_argn(const char *name, void *out, int bytes) {
    assert(bytes == sizeof(uint32_t));
    if (strcmp(name, "annibale_safemode") == 0 || strcmp(name, "annibale_safe_gfx") == 0) {
        *(uint32_t *)out = TEST_SAFE_GRAPHICS;
        return true;
    }
#ifdef TEST_BOOT_DEFAULTS
    if (strcmp(name, "boot_defaults") == 0) {
        *(uint32_t *)out = TEST_BOOT_DEFAULTS;
        return true;
    }
#endif
#ifdef TEST_EXPLICIT_FB_PCC
    if (strcmp(name, "fb_pcc") == 0) {
        *(uint32_t *)out = TEST_EXPLICIT_FB_PCC;
        return true;
    }
#endif
    return false;
}
#include "../../bsd/sys/annibale_graphics_boot.h"
#include "MiniFramebufferPCC.inc"

struct IOMobileFramebuffer {
    IOLock *fLock;
    IOLock *fSwapLock;
    uint8_t fSwap[8];
    bool fPowerOffRequested;
};
static IOMobileFramebuffer *gFBInstance;
static unsigned gSwapWakeups;
static void IOLockWakeup(IOLock *l, void *ev, bool one) {
    (void)ev;
    (void)one;
    assert(l->locked == 1);
    gSwapWakeups++;
}

struct sysctl_req {
    bool is_write;
    int new_val;
    int old_val;
    char out_str[256];
};
#define SYSCTL_HANDLER_ARGS (void *oidp, void *arg1, int arg2, struct sysctl_req *req)
static int sysctl_io_number(struct sysctl_req *req, int val, size_t sz, int *out, int *changed) {
    (void)sz;
    req->old_val = val;
    if (req->is_write) {
        *out = req->new_val;
        *changed = 1;
    } else {
        *changed = 0;
    }
    return 0;
}
static int SYSCTL_OUT(struct sysctl_req *req, const void *ptr, size_t len) {
    assert(len <= sizeof(req->out_str));
    memcpy(req->out_str, ptr, len);
    return 0;
}

__SYSCTL_FUNCS__

int main(void) {
    IOLock fLock = { 0 }, dcsLock = { 0 }, swapLock = { 0 };
    IOMobileFramebuffer owner = { &fLock, &swapLock, { 0 }, false };
    gFBInstance = &owner;
    gSwapWakeups = 0;
    dcs.lock = &dcsLock;
    flip.mdss = 1;
    flip.dispcc = (vm_offset_t)gDispCC;
    flip.ctl = 0;
    flip.ready = true;
    gMdss[(FB_DPU_CTL(0) + FB_DPU_CTL_LAYER_ACTIVE) / 4u] = 0x3u;

    int expected = TEST_EXPECTED_FB_PCC;
    assert((int)fb_pcc_mode_get() == expected);
    fb_pcc_attach(0u);

    /* Read initial boot default without writing read-only TUNABLE. */
    struct sysctl_req req;
    memset(&req, 0, sizeof(req));
    assert(fb_pcc_control(NULL, NULL, 0, &req) == 0);
    assert(req.old_val == expected);

    /* Set a non-identity Night Shift matrix, then toggle sysctl fb_pcc=1, 2, 3, 0 live. */
    int64_t warm[FB_MATRIX_ELEMENTS] = {
        FB_MATRIX_S3132_ONE, 0, 0,
        0, (FB_MATRIX_S3132_ONE * 3) / 4, 0,
        0, 0, FB_MATRIX_S3132_ONE / 2,
    };
    assert(fb_pcc_set_matrix_locked(false, FB_MATRIX_TYPE_COLOR, warm));

    for (int mode = 1; mode <= 3; mode++) {
        memset(&req, 0, sizeof(req));
        req.is_write = true;
        req.new_val = mode;
        assert(fb_pcc_control(NULL, NULL, 0, &req) == 0);
        memset(&req, 0, sizeof(req));
        assert(fb_pcc_control(NULL, NULL, 0, &req) == 0);
        assert(req.old_val == mode);
        assert(gColorPCC.hw_active);
        assert((gLastCtlFlush & FB_DPU_CTL_FLUSH_DSPP_SUBBLK) != 0u);
        assert(fb_color_matrix_state(NULL, NULL, 0, &req) == 0);
        char want_prefix[16];
        snprintf(want_prefix, sizeof(want_prefix), "mode=%d ", mode);
        assert(strncmp(req.out_str, want_prefix, strlen(want_prefix)) == 0);
    }

    /* Out-of-range writes return EINVAL and preserve current mode (3). */
    memset(&req, 0, sizeof(req));
    req.is_write = true;
    req.new_val = 4;
    assert(fb_pcc_control(NULL, NULL, 0, &req) == EINVAL);
    req.new_val = -1;
    assert(fb_pcc_control(NULL, NULL, 0, &req) == EINVAL);
    memset(&req, 0, sizeof(req));
    assert(fb_pcc_control(NULL, NULL, 0, &req) == 0 && req.old_val == 3);

    /* Write 0 disables hardware PCC cleanly. */
    memset(&req, 0, sizeof(req));
    req.is_write = true;
    req.new_val = 0;
    assert(fb_pcc_control(NULL, NULL, 0, &req) == 0);
    assert(!gColorPCC.hw_active && fb_pcc_mode_get() == 0u);

    /* Static-screen autorefresh restore (still.paused == true) wakes fSwapLock so still_due() re-pauses. */
    still.paused = true;
    flip.probe_auto = 0x80000001u;
    gSwapWakeups = 0;
    memset(&req, 0, sizeof(req));
    req.is_write = true;
    req.new_val = 1;
    assert(fb_pcc_control(NULL, NULL, 0, &req) == 0);
    assert(!still.paused && flip.probe_auto == 0u && gSwapWakeups == 1u && gColorPCC.hw_active);

    /* Pending flip defers immediate flush; latching (flip.pending=false) flushes via fb_pcc_apply_now_locked(). */
    int64_t cooler[FB_MATRIX_ELEMENTS] = {
        FB_MATRIX_S3132_ONE, 0, 0,
        0, (FB_MATRIX_S3132_ONE * 7) / 8, 0,
        0, 0, (FB_MATRIX_S3132_ONE * 3) / 4,
    };
    flip.pending = true;
    gLastCtlFlush = 0;
    bool woke = false;
    assert(fb_pcc_set_matrix_locked(false, FB_MATRIX_TYPE_COLOR, cooler, &woke));
    assert(!woke && gLastCtlFlush == 0u && gColorPCC.dirty);
    flip.pending = false;
    assert(!fb_pcc_apply_now_locked(false));
    assert(!gColorPCC.dirty && (gLastCtlFlush & FB_DPU_CTL_FLUSH_DSPP_SUBBLK) != 0u);
    assert(fLock.locked == 0 && dcsLock.locked == 0 && swapLock.locked == 0);
    return 0;
}
"""


def extract_func(text, marker):
    start = text.index(marker)
    brace = text.index("{", start)
    depth = 0
    for i in range(brace, len(text)):
        if text[i] == "{":
            depth += 1
        elif text[i] == "}":
            depth -= 1
            if depth == 0:
                return text[start : i + 1]
    raise ValueError(f"unterminated function {marker}")


def check_readonly_tunables():
    """Verify no read-only TUNABLE() in iokit/Kernel is ever mutated or passed by address."""
    tunables = {}
    files = sorted(
        p for p in os.listdir(IOKIT_DIR)
        if p.endswith((".c", ".cpp", ".h", ".inc"))
    )
    for name in files:
        txt = open(os.path.join(IOKIT_DIR, name), encoding="utf-8", errors="replace").read()
        for m in re.finditer(r"\bTUNABLE\s*\(\s*[^,]+,\s*([A-Za-z_][A-Za-z0-9_]*)\s*,", txt):
            tunables[m.group(1)] = name
    assert "gFBPccBoot" in tunables, "expected gFBPccBoot TUNABLE in MiniFramebufferPCC.inc"
    violations = []
    for name in files:
        path = os.path.join(IOKIT_DIR, name)
        for lineno, line in enumerate(open(path, encoding="utf-8", errors="replace"), 1):
            for var in tunables:
                if var not in line:
                    continue
                if re.search(rf"\b{re.escape(var)}\s*(?:[+\-*/%&|^]?=(?!=)|\+\+|--)", line):
                    violations.append(f"{name}:{lineno}: write to read-only TUNABLE {var}: {line.strip()}")
                if re.search(rf"(?<!&)&\s*{re.escape(var)}\b", line):
                    violations.append(f"{name}:{lineno}: address taken of read-only TUNABLE {var}: {line.strip()}")
    if violations:
        sys.stderr.write("FAIL [read-only TUNABLE audit]:\n  " + "\n  ".join(violations) + "\n")
        sys.exit(1)
    print(f"TUNABLE read-only audit: {len(tunables)} vars across {len(files)} files clean")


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
    header_src = open(HEADER, "r", encoding="utf-8").read()
    with tempfile.TemporaryDirectory(prefix="fb-color-matrix-") as tmp:
        c_src = os.path.join(tmp, "harness.c")
        cpp_src = os.path.join(tmp, "harness.cpp")
        c_bin = os.path.join(tmp, "harness_c")
        cpp_bin = os.path.join(tmp, "harness_cpp")
        no_fp_c = os.path.join(tmp, "nofp.c")
        no_fp_cpp = os.path.join(tmp, "nofp.cpp")
        with open(c_src, "w", encoding="utf-8") as f:
            f.write(HARNESS_SRC)
        with open(cpp_src, "w", encoding="utf-8") as f:
            f.write(HARNESS_SRC)
        with open(no_fp_c, "w", encoding="utf-8") as f:
            f.write('#include "MiniFramebufferColorMatrix.h"\n'
                    'int kcheck(void){struct fb_color_pcc_state s; fb_color_pcc_init(&s); '
                    'return (int)fb_color_pcc_needs_hw_flush(&s);}\n')
        with open(no_fp_cpp, "w", encoding="utf-8") as f:
            f.write('#include "MiniFramebufferColorMatrix.h"\n'
                    'extern "C" int kcheck(void){struct fb_color_pcc_state s; fb_color_pcc_init(&s); '
                    'return (int)fb_color_pcc_needs_hw_flush(&s);}\n')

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

        # 4. Mutation verification: every injected defect MUST fail
        for name, old, new in MUTATIONS:
            mut_dir = os.path.join(tmp, f"mut_{name}")
            os.makedirs(mut_dir, exist_ok=True)
            if old not in header_src:
                sys.stderr.write(f"FAIL [mutation {name}]: target not found\n")
                sys.exit(1)
            mutated = header_src.replace(old, new, 1)
            if name == "pcc-en-before-coeffs":
                anchor = "for (uint32_t i = 0; i < FB_PCC_COEFF_COUNT; i++) {"
                assert anchor in mutated
                mutated = mutated.replace(
                    anchor,
                    "ops->wr(ops->ctx, pcc + FB_PCC_EN_OFF, FB_PCC_EN_ENABLE);\n\t\t" + anchor,
                    1,
                )
            with open(os.path.join(mut_dir, "MiniFramebufferColorMatrix.h"), "w", encoding="utf-8") as f:
                f.write(mutated)
            mut_bin = os.path.join(mut_dir, "mut_bin")
            comp = subprocess.run([
                "clang", "-std=c11", "-O1", "-fsanitize=address,undefined",
                "-Wall", "-Wextra", f"-I{mut_dir}", f"-I{inc_dir}", c_src, "-lm", "-o", mut_bin,
            ], capture_output=True, text=True)
            if comp.returncode != 0:
                sys.stderr.write(f"FAIL [mutation {name} did not compile]: {comp.stderr}\n")
                sys.exit(1)
            run = subprocess.run([mut_bin], capture_output=True, text=True)
            if run.returncode == 0:
                sys.stderr.write(f"FAIL [mutation {name} survived!]\n")
                sys.exit(1)
        print(f"mutations: {len(MUTATIONS)}/{len(MUTATIONS)} killed")

        # 5. Whole-iokit/Kernel read-only TUNABLE audit + real const-TUNABLE fb_pcc_control test
        check_readonly_tunables()
        sysctls_txt = open(SYSCTLS_INC, encoding="utf-8").read()
        sysctl_funcs = "\n\n".join([
            extract_func(sysctls_txt, "static int\nfb_pcc_control SYSCTL_HANDLER_ARGS"),
            extract_func(sysctls_txt, "static int32_t\nfb_s3132_to_permille("),
            extract_func(sysctls_txt, "static int\nfb_color_matrix_state SYSCTL_HANDLER_ARGS"),
        ])
        sysctl_src = os.path.join(tmp, "test_pcc_sysctl.cpp")
        with open(sysctl_src, "w", encoding="utf-8") as f:
            f.write(SYSCTL_HARNESS.replace("__SYSCTL_FUNCS__", sysctl_funcs))
        # (label, extra_defines, expected_mode)
        boot_cases = [
            ("default_on", ["-DTEST_SAFE_GRAPHICS=0"], 1),
            ("minimal_off", ["-DTEST_SAFE_GRAPHICS=0", "-DTEST_BOOT_DEFAULTS=0u"], 0),
            ("explicit_off", ["-DTEST_SAFE_GRAPHICS=0", "-DTEST_BOOT_FB_PCC=0u", "-DTEST_EXPLICIT_FB_PCC=0u"], 0),
            ("minimal_explicit_1", ["-DTEST_SAFE_GRAPHICS=0", "-DTEST_BOOT_DEFAULTS=0u", "-DTEST_BOOT_FB_PCC=1u", "-DTEST_EXPLICIT_FB_PCC=1u"], 1),
            ("minimal_explicit_2", ["-DTEST_SAFE_GRAPHICS=0", "-DTEST_BOOT_DEFAULTS=0u", "-DTEST_BOOT_FB_PCC=2u", "-DTEST_EXPLICIT_FB_PCC=2u"], 2),
            ("explicit_2", ["-DTEST_SAFE_GRAPHICS=0", "-DTEST_BOOT_FB_PCC=2u", "-DTEST_EXPLICIT_FB_PCC=2u"], 2),
            ("safe_default", ["-DTEST_SAFE_GRAPHICS=1"], 0),
            ("safe_explicit_2", ["-DTEST_SAFE_GRAPHICS=1", "-DTEST_BOOT_FB_PCC=2u", "-DTEST_EXPLICIT_FB_PCC=2u"], 0),
        ]
        for label, defs, expected in boot_cases:
            bin_path = os.path.join(tmp, f"test_pcc_sysctl_{label}")
            run_cmd([
                "clang++", "-std=c++17", "-O2", "-fsanitize=address,undefined",
                "-Wall", "-Wextra", "-Werror", "-Wno-unused-function", "-Wno-unused-parameter",
                *defs, f"-DTEST_EXPECTED_FB_PCC={expected}", f"-I{inc_dir}", sysctl_src, "-o", bin_path,
            ], f"compile const-TUNABLE fb_pcc_control ({label})")
            run_cmd([bin_path], f"run const-TUNABLE fb_pcc_control ({label})")
        # Negative compile mutation: writing to read-only TUNABLE gFBPccBoot must fail to compile!
        bad_src = os.path.join(tmp, "test_pcc_sysctl_mut.cpp")
        bad_funcs = sysctl_funcs.replace(
            "__atomic_store_n(&gFBPccMode, (uint32_t)value, __ATOMIC_RELEASE);",
            "gFBPccBoot = (uint32_t)value;",
            1,
        )
        assert bad_funcs != sysctl_funcs
        with open(bad_src, "w", encoding="utf-8") as f:
            f.write(SYSCTL_HARNESS.replace("__SYSCTL_FUNCS__", bad_funcs))
        mut_res = subprocess.run([
            "clang++", "-std=c++17", "-DTEST_SAFE_GRAPHICS=0", "-DTEST_EXPECTED_FB_PCC=1",
            "-fsyntax-only", f"-I{inc_dir}", bad_src,
        ], capture_output=True, text=True)
        if mut_res.returncode == 0:
            sys.stderr.write("FAIL [const-TUNABLE mutation compiled instead of failing!]\n")
            sys.exit(1)
        print(f"const-TUNABLE fb_pcc_control ({len(boot_cases)} boot cases + write-mutation rejected): PASS")


if __name__ == "__main__":
    main()
