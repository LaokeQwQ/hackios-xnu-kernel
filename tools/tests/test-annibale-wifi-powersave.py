#!/usr/bin/env python3
"""Check that station power-save changes reach the ath12k link callback."""
from pathlib import Path
import subprocess
import tempfile


source = (Path(__file__).resolve().parents[2] / "wifi/lx/src/lx_join.c").read_text()
dispatch = source[source.index("static void\nbss_changed("):source.index("/* Everything a join has made")]
power = source[source.index("static int\nboundary_powersave("):source.index("static struct annibale_sta_ops boundary")]

model = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef uint64_t u64;
enum { BSS_CHANGED_ASSOC = 1, BSS_CHANGED_IDLE = 2, BSS_CHANGED_PS = 4,
       BSS_CHANGED_ARP_FILTER = 8, BSS_CHANGED_SSID = 16, BSS_CHANGED_QOS = 32 };
struct vif { struct { bool ps; } cfg; int bss_conf; };
struct ops {
    void (*bss_info_changed)(int *, struct vif *, int *, u64);
    void (*vif_cfg_changed)(int *, struct vif *, u64);
    void (*link_info_changed)(int *, struct vif *, int *, u64);
};
struct lx_radio {
    int hw;
    struct { int mtx; } *wiphy;
    struct vif *vif;
    struct ops *ops;
    volatile bool joined;
};
static struct lx_radio *the_radio;
static void mutex_lock(int *m) { assert(!*m); *m = 1; }
static void mutex_unlock(int *m) { assert(*m); *m = 0; }

static unsigned transitions, associations;
static bool saving;
static void interface_changed(int *hw, struct vif *vif, u64 mask)
{
    if (mask & BSS_CHANGED_ASSOC)
        associations++;
}

static void link_changed(int *hw, struct vif *vif, int *info, u64 mask)
{
    assert(the_radio->wiphy->mtx && info == &vif->bss_conf);
    assert(!(mask & BSS_CHANGED_ASSOC));
    if (mask & BSS_CHANGED_PS) {
        saving = vif->cfg.ps;
        transitions++;
    }
}
"""

cases = r"""
int main(void)
{
    struct ops ops = { .vif_cfg_changed = interface_changed, .link_info_changed = link_changed };
    struct vif vif = {0};
    struct lx_radio radio = { .ops = &ops, .vif = &vif };
    typeof(*radio.wiphy) wiphy = {0};
    radio.wiphy = &wiphy;
    the_radio = &radio;
    /* on from the start, but told to the driver only once a network is joined */
    assert(power_save && boundary_powersave(true) == 0 && transitions == 0);
    radio.joined = true;
    station_power_save(&radio, power_save);
    assert(saving && transitions == 1);
    assert(boundary_powersave(true) == 0 && transitions == 1);
    assert(boundary_powersave(false) == 0);
    assert(!saving && transitions == 2);
    bss_changed(&radio, BSS_CHANGED_ASSOC | BSS_CHANGED_QOS);
    assert(associations == 1 && transitions == 2 && !wiphy.mtx);
}
"""

with tempfile.TemporaryDirectory() as td:
    binary = Path(td) / "powersave"
    subprocess.run(["cc", "-std=gnu17", "-Wall", "-Werror", "-x", "c", "-", "-o", binary],
                   input=model + dispatch + power + cases, text=True, check=True)
    subprocess.run([binary], check=True)
    print("Wi-Fi power save: on by default once joined; both transitions reached the link; association stayed on the interface")
