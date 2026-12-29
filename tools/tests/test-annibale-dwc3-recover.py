#!/usr/bin/env python3
"""Host ASan+UBSan test for DWC3 Wave-74b DEVCTRLHLT GEVNTCOUNT drain & two-phase recovery."""
import pathlib
import subprocess
import tempfile

ROOT = pathlib.Path(__file__).resolve().parents[2]
ANN_DIR = ROOT / "xnu" / "files" / "bsd" / "dev" / "annibale"

TEST_C = r"""
#include <assert.h>
#include <stdio.h>
#include "annibale_dwc3_recover.h"

struct sim_dwc3 {
    uint32_t gusb2phycfg;
    uint32_t gusb3pipectl;
    uint32_t dctl;
    uint32_t dsts;
    uint32_t devten;
    uint32_t dalepena;
    uint32_t gevntsiz;
    uint32_t gevntcount;
    bool     csftrst_auto_clear;
};

static uint32_t sim_rd(void *ctx, uint32_t reg) {
    struct sim_dwc3 *s = (struct sim_dwc3 *)ctx;
    if (reg == ANNIBALE_DWC3_GUSB2PHYCFG(0)) return s->gusb2phycfg;
    if (reg == ANNIBALE_DWC3_GUSB3PIPECTL(0)) return s->gusb3pipectl;
    if (reg == ANNIBALE_DWC3_DCTL) return s->dctl;
    if (reg == ANNIBALE_DWC3_DSTS) {
        /* Wave-74b hardware model: DEVCTRLHLT only asserts when RUN_STOP==0 AND GEVNTCOUNT==0. */
        if ((s->dctl & ANNIBALE_DWC3_DCTL_RUN_STOP) == 0u && s->gevntcount == 0u) {
            return s->dsts | ANNIBALE_DWC3_DSTS_DEVCTRLHLT;
        }
        return s->dsts & ~ANNIBALE_DWC3_DSTS_DEVCTRLHLT;
    }
    if (reg == ANNIBALE_DWC3_DEVTEN) return s->devten;
    if (reg == ANNIBALE_DWC3_DALEPENA) return s->dalepena;
    if (reg == ANNIBALE_DWC3_GEVNTSIZ(0)) return s->gevntsiz;
    if (reg == ANNIBALE_DWC3_GEVNTCOUNT(0)) return s->gevntcount;
    return 0u;
}

static void sim_wr(void *ctx, uint32_t reg, uint32_t val) {
    struct sim_dwc3 *s = (struct sim_dwc3 *)ctx;
    if (reg == ANNIBALE_DWC3_GUSB2PHYCFG(0)) s->gusb2phycfg = val;
    else if (reg == ANNIBALE_DWC3_GUSB3PIPECTL(0)) s->gusb3pipectl = val;
    else if (reg == ANNIBALE_DWC3_DCTL) {
        s->dctl = val;
        if ((val & ANNIBALE_DWC3_DCTL_CSFTRST) && s->csftrst_auto_clear) {
            s->dctl &= ~ANNIBALE_DWC3_DCTL_CSFTRST;
        }
    } else if (reg == ANNIBALE_DWC3_DEVTEN) s->devten = val;
    else if (reg == ANNIBALE_DWC3_DALEPENA) s->dalepena = val;
    else if (reg == ANNIBALE_DWC3_GEVNTSIZ(0)) s->gevntsiz = val;
    else if (reg == ANNIBALE_DWC3_GEVNTCOUNT(0)) {
        uint32_t ack = val & ANNIBALE_DWC3_GEVNTCOUNT_MASK;
        s->gevntcount = ack >= s->gevntcount ? 0u : (s->gevntcount - ack);
    }
}

static void sim_delay(void *ctx, uint32_t us) { (void)ctx; (void)us; }

int main(void) {
    struct sim_dwc3 hw = {
        .gusb2phycfg = ANNIBALE_DWC3_GUSB2_SUSPHY | ANNIBALE_DWC3_GUSB2_ENBLSLPM,
        .gusb3pipectl = ANNIBALE_DWC3_GUSB3_SUSPHY,
        .dctl = ANNIBALE_DWC3_DCTL_RUN_STOP | (0x5u << 5), /* stale ULSTCHNGREQ */
        .devten = 0x1fffu,
        .dalepena = 0xffu,
        .gevntsiz = 0x1000u,
        .gevntcount = 64u,
        .csftrst_auto_clear = true,
    };
    struct annibale_dwc3_mmio io = { &hw, sim_rd, sim_wr, sim_delay };
    struct annibale_dwc3_recover_state st;
    annibale_dwc3_recover_init(&st);

    /* 1. Phase 1: begin recovery, drain events, wake PHYs, mask ULSTCHNGREQ, assert DEVCTRLHLT */
    assert(annibale_dwc3_recover_begin(&io, &st, ANNIBALE_DWC3_REASON_STALL, 1000ULL));
    assert(st.phase == ANNIBALE_DWC3_QUIET_HOLD);
    assert(st.events_drained == 64u);
    assert(st.halt_timeouts == 0u);
    assert((hw.gusb2phycfg & (ANNIBALE_DWC3_GUSB2_SUSPHY | ANNIBALE_DWC3_GUSB2_ENBLSLPM)) == 0u);
    assert((hw.gusb3pipectl & ANNIBALE_DWC3_GUSB3_SUSPHY) == 0u);
    assert((hw.dctl & (ANNIBALE_DWC3_DCTL_RUN_STOP | ANNIBALE_DWC3_DCTL_ULST_MASK)) == 0u);
    assert((hw.gevntsiz & ANNIBALE_DWC3_GEVNTSIZ_INTMASK) != 0u);

    /* 2. Phase 2: must wait >= 120 ms before CSFTRST */
    assert(!annibale_dwc3_recover_finish(&io, &st, 1000ULL + 119999ULL));
    assert(st.phase == ANNIBALE_DWC3_QUIET_HOLD);
    assert(annibale_dwc3_recover_finish(&io, &st, 1000ULL + 120000ULL));
    assert(st.phase == ANNIBALE_DWC3_IDLE);
    assert(st.recover_ok == 1u && st.stall_recoveries == 1u);

    /* 3. 4s enumeration stall watchdog */
    assert(!annibale_dwc3_enum_watchdog_due(&st, true, false, 200000ULL));
    assert(!annibale_dwc3_enum_watchdog_due(&st, true, false, 4120999ULL));
    assert(annibale_dwc3_enum_watchdog_due(&st, true, false, 4121000ULL));
    assert(st.stall_watchdogs == 1u);

    printf("test-annibale-dwc3-recover: PASS\n");
    return 0;
}
"""

def main():
    with tempfile.TemporaryDirectory() as tmp:
        src = pathlib.Path(tmp) / "test.c"
        src.write_text(TEST_C)
        for cc in ["clang", "gcc"]:
            bin_path = pathlib.Path(tmp) / f"test_{cc}"
            subprocess.run([cc, "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
                            "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                            "-I", str(ANN_DIR), str(src), "-o", str(bin_path)], check=True)
            subprocess.run([str(bin_path)], check=True)

if __name__ == "__main__":
    main()
