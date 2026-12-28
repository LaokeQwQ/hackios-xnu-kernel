#!/usr/bin/env python3
"""Who may keep the chip awake (annibale_rest.c), the pins that wake it (annibale_wake_pin.c), the votes that go with its sleep."""
from pathlib import Path
import re
import subprocess
import tempfile

BSD = Path(__file__).resolve().parents[2] / "xnu/files/bsd"
DRIVERS = BSD / "dev/annibale"
HEADERS = ("kern/clock.h", "kern/sched_prim.h", "os/atomic_private.h", "sys/systm.h")

COMMON = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <mach/mach_types.h>
#define os_atomic_load(p, order) (*(p))
#define os_atomic_store(p, v, order) (*(p) = (v))
#define os_atomic_or(p, v, order) (*(p) |= (v))
#define os_atomic_andnot(p, v, order) (*(p) &= ~(v))
"""

DECISION = COMMON + r"""
#define scnprintf snprintf
#define NSEC_PER_MSEC 1000000ull
#define THREAD_UNINT 0
#define THREAD_AWAKENED 0
#define THREAD_CONTINUE_NULL NULL
#define CTLTYPE_STRING 0
#define CTLFLAG_RD 0
#define CTLFLAG_LOCKED 0
#define OID_AUTO 0
#ifndef __unused
#define __unused __attribute__((unused))
#endif
#define SYSCTL_DECL(x) extern int x
#define SYSCTL_PROC(tree, n, name, kind, a, b, handler, c, d) int (*const name##_node)(struct sysctl_oid *, void *, int, struct sysctl_req *) = handler
#define SYSCTL_OUT(r, p, n) (memcpy((r)->text, p, n), 0)
typedef const volatile void *event_t;
struct sysctl_oid;
struct sysctl_req { char text[600]; };
static uint64_t now = 1000000007;
static uint64_t mach_absolute_time(void) { return now; }
static void nanoseconds_to_absolutetime(uint64_t ns, uint64_t *t) { *t = ns; }
static void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) { *ns = t; }
static uint64_t fake_aosd_ms;
static uint32_t fake_aosd_entries;
void annibale_soc_sleep_aosd(uint64_t *ms_out, uint32_t *entries_out)
{ if (ms_out) *ms_out = fake_aosd_ms; if (entries_out) *entries_out = fake_aosd_entries; }
static unsigned waits, clears, blocks, wakeups;
static uint64_t deadline;
static bool on_meanwhile;
static void assert_wait_deadline(event_t e, int how, uint64_t d);
#define thread_wakeup(e) ((void)(e), wakeups++)
#define clear_wait(t, r) (clears++)
#define thread_block(c) (blocks++)
#define KERNEL 1
#include "annibale_rest.c"
static void assert_wait_deadline(event_t e, int how, uint64_t d)
{ (void)how; assert(e == &panel_off); waits++; deadline = d; if (on_meanwhile) panel_off = false; }

static bool ufs_rests = true, link_rests = true, votes_ready = true, starts = true, loader_rests, native_usb_active;
static int external;
static unsigned pin_armed;
static bool (*ask)(bool *), soon;
static bool may(void) { soon = false; return ask(&soon); }
static void (*woken)(void);
void annibale_haptic_panel(void) {}
static unsigned nfc_panel_calls, fp_panel_calls;
static bool nfc_panel_last, fp_panel_last;
void annibale_nfc_panel(bool on) { nfc_panel_calls++; nfc_panel_last = on; }
void annibale_fp_panel(bool on) { fp_panel_calls++; fp_panel_last = on; }
bool annibale_ufs_at_rest(void) { return ufs_rests; }
int annibale_battery_external(void) { return external; }
bool loader_live_usb_rests(void) { return loader_rests; }
bool annibale_usb_native_active(void) { return native_usb_active; }
void psci_smp_let_system_sleep(bool (*m)(bool *), void (*w)(void)) { ask = m; woken = w; }
bool mhi_pcie_link_may_sleep(void) { pin_armed += link_rests; return link_rests; }
void mhi_pcie_link_woken(void) { assert(pin_armed); pin_armed--; }
size_t psci_smp_wakers(char *text, size_t size) { return (size_t)snprintf(text, size, " 27:3"); }
bool annibale_rpmh_sleep_start(void) { return starts; }
bool annibale_rpmh_sleep_ready(void) { return votes_ready; }

int main(void)
{
    struct sysctl_req req;

    starts = false; annibale_rest_start(); assert(!ask); starts = true; annibale_rest_start(); assert(ask && woken);
    /* the display, the GPU and the SoCCP have to say that they rest; each of the others that it works */
    assert(!may()); annibale_display_busy(false); assert(!may()); annibale_busy(ANNIBALE_BUSY_GPU, false);
    assert(!may()); annibale_busy(ANNIBALE_BUSY_SOCCP, false);  /* the bus would never come back */
    assert(may() && pin_armed == 1); woken(); assert(!pin_armed);
    for (unsigned who = 0; who < ANNIBALE_BUSY_STORAGE; who++) {
        annibale_busy(who, true); annibale_busy(who, true); assert(!may() && !soon && !pin_armed);
        annibale_busy(who, false); assert(may()); woken();
    }
    ufs_rests = false; assert(!may() && !soon); ufs_rests = true;
    external = 1; assert(!may() && annibale_usb_in_use()); loader_rests = true; assert(may() && !annibale_usb_in_use()); woken();
    /* Native USB active host keeps chip awake even while firmware USB rests; unplugged/DCP sleeps cleanly. */
    native_usb_active = true; assert(!may() && annibale_usb_in_use());
    native_usb_active = false; assert(may() && !annibale_usb_in_use()); woken();
    /* the link is asked last, and let go if the votes are not ready after it; nobody says when either changes */
    link_rests = false; assert(!may() && soon && !pin_armed); link_rests = true;
    votes_ready = false; assert(!may() && soon && !pin_armed); votes_ready = true;
    annibale_busy(ANNIBALE_BUSY_SPEAKER, true); assert(!may());
    chip_sleep_sysctl(NULL, NULL, 0, &req);
    assert(!strcmp(req.text, "slept 16; kept awake display 2 gpu 3 camera 1 video 1 pcie 2 speaker* 2 microphone 1 ipa 1 bluetooth 1 soccp 4 modem 1 infrared 1 nfc 1 storage 1 cable 2 votes 1; woken by 27:3"));

    /* the loops: their own time with the panel on; with it off hierarchical phase-locked grid, and panel ends wait */
    annibale_panel_power(true); assert(annibale_rest_deadline(20, 1000) == now + 20 * NSEC_PER_MSEC);
    assert(nfc_panel_calls == 1 && nfc_panel_last == true && fp_panel_calls == 1 && fp_panel_last == true);
    annibale_panel_power(false); uint64_t d = annibale_rest_deadline(20, 1000);
    assert(nfc_panel_calls == 2 && nfc_panel_last == false && fp_panel_calls == 2 && fp_panel_last == false);
    assert(d == 2000 * NSEC_PER_MSEC);
    assert(annibale_rest_deadline(20, 500) == 1500 * NSEC_PER_MSEC);
    assert(annibale_rest_deadline(20, 100) == 1250 * NSEC_PER_MSEC);
    annibale_rest(20, 1000); assert(waits == 1 && blocks == 1 && deadline == d);
    on_meanwhile = true; annibale_rest(20, 1000); assert(clears == 1 && blocks == 1);
    assert(wakeups == 1); annibale_panel_power(true); assert(wakeups == 2);

    /* HUD lock-free sleep snapshot: < 3 s flicker ignored, SS3 fallback when aosd == 0, AOSD preferred when > 0. */
    struct annibale_sleep_hud hud = { .size = sizeof(hud) };
    assert(annibale_soc_sleep_hud(&hud) && hud.flags == ANNIBALE_SLEEP_HUD_SUPPORTED && hud.sessions == 0);
    annibale_busy(ANNIBALE_BUSY_SPEAKER, false);
    now = 10000 * NSEC_PER_MSEC; annibale_panel_power(false);
    now = 12000 * NSEC_PER_MSEC; assert(may());
    now = 17000 * NSEC_PER_MSEC; woken();
    now = 20000 * NSEC_PER_MSEC; annibale_panel_power(true);
    hud.size = sizeof(hud);
    assert(annibale_soc_sleep_hud(&hud) && hud.sessions == 1 && hud.last_dark_ms == 10000 && hud.last_slept_ms == 5000);
    assert(hud.flags == (ANNIBALE_SLEEP_HUD_SUPPORTED | ANNIBALE_SLEEP_HUD_LAST_VALID | ANNIBALE_SLEEP_HUD_SRC_SS3));
    now = 30000 * NSEC_PER_MSEC; annibale_panel_power(false);
    fake_aosd_ms = 7200; fake_aosd_entries = 14;
    now = 40000 * NSEC_PER_MSEC; annibale_panel_power(true);
    hud.size = sizeof(hud);
    assert(annibale_soc_sleep_hud(&hud) && hud.sessions == 2 && hud.last_slept_ms == 7200 && hud.last_aosd_entries == 14);
    assert(hud.flags == (ANNIBALE_SLEEP_HUD_SUPPORTED | ANNIBALE_SLEEP_HUD_LAST_VALID | ANNIBALE_SLEEP_HUD_SRC_AOSD));
    assert(hud.total_slept_ms == 12200);
    return 0;
}
"""

PIN = COMMON + r"""
#define PIN_PAGE 0xf167000ul            /* GPIO 103 */
#define PDC_PAGE 0xb220000ul
static uint32_t pin_page[0x400], pdc_page[0x400];
typedef void (*fell_t)(void *, uint32_t);
static fell_t handler; static void *handler_context;
static bool masked, pending, attach_ok = true;
static unsigned falls;
vm_offset_t ml_io_map(vm_offset_t at, vm_size_t size)
{ assert(size == 0x1000 && (at == PIN_PAGE || at == PDC_PAGE)); return (vm_offset_t)(at == PIN_PAGE ? pin_page : pdc_page); }
kern_return_t gic_v3_spi_attach(uint32_t id, bool edge, void (*h)(void *, uint32_t), void *c)
{ assert(id == 750 && edge); handler = h; handler_context = c; masked = false; return attach_ok ? KERN_SUCCESS : 5; }
void gic_v3_spi_mask(uint32_t id) { assert(id == 750); masked = true; }
/* nothing old may be left when the interrupt is let through, and the PDC has to watch already */
#define WORD pdc_page[(0x110 + 4 * 131) / 4]
void gic_v3_spi_unmask(uint32_t id) { assert(id == 750 && masked && !pending && WORD == 0xa); masked = false; }
void gic_v3_spi_forget(uint32_t id) { assert(id == 750 && WORD == 0xa); pending = false; }
bool gic_v3_spi_state(uint32_t id, unsigned *e, unsigned *p) { assert(id == 750); *e = !masked; *p = pending; return true; }
#include "annibale_wake_pin.c"
static void fell(void) { falls++; }
static void deliver(void) { if (pending && !masked) { pending = false; handler(handler_context, 750); } }

int main(void)
{
    struct annibale_wake_pin p = { .gpio = 103, .pdc = 131, .intid = 750, .fell = fell };

    assert(!annibale_wake_pin_setup(&p) && !p.pin);     /* a pin without the bit that says it can */
    pin_page[2] = 1u << 6; assert(annibale_wake_pin_setup(&p) && p.pin && masked && pin_page[2] == 0xc0 && WORD == 2);
    assert(annibale_wake_pin_setup(&p));
    pin_page[1] = 1; assert(annibale_wake_pin_high(&p)); pin_page[1] = 2; assert(!annibale_wake_pin_high(&p));
    /* the PDC hands falls on while the pin is not armed; none of them counts */
    pending = true; deliver(); assert(!falls);
    annibale_wake_pin_arm(&p); assert(WORD == 0xa && !masked); deliver(); assert(!falls);
    pending = true; deliver(); assert(falls == 1 && masked);
    pending = true; deliver(); assert(falls == 1);      /* once for each time */
    pending = false; annibale_wake_pin_disarm(&p); assert(WORD == 2 && masked);
    /* it fell just before it is disarmed: the handler comes, and masks it */
    annibale_wake_pin_arm(&p); pending = true; annibale_wake_pin_disarm(&p); assert(!masked); deliver(); assert(falls == 2 && masked);
    annibale_wake_pin_disarm(&p); annibale_wake_pin_arm(&p); annibale_wake_pin_arm(&p); assert(!masked);
    return 0;
}
"""

VOTES = COMMON + r"""
#define KERNEL 1
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#include <sys/annibale_rpmh.h>
#define RSC_PHYS            0x16520000UL
#define RSC_SIZE            0x00010000UL
#define RSC_TCS_BASE        0x0d00u
#define RSC_IRQ_ENABLE      (RSC_TCS_BASE + 0x00u)
#define RSC_IRQ_STATUS      (RSC_TCS_BASE + 0x04u)
#define RSC_IRQ_CLEAR       (RSC_TCS_BASE + 0x08u)
#define RSC_TCS(n)          (RSC_TCS_BASE + 0x2a0u * (n))
#define TCS_ACTIVE_MODE     (1u << 16)
#define TCS_TRIGGER         (1u << 24)
#define RSC_ACTIVE_SLOTS    3u
#define RSC_MAX_COMMANDS    8u
#define MSGID_WRITE_WAITED  (8u | (1u << 8) | (1u << 16))
#define RPMH_SENT           160u

static uint8_t fake_rsc[0x4000];
static vm_offset_t rsc_va = (vm_offset_t)fake_rsc;
static int annibale_rpmh_lock;
static void lck_mtx_lock(int *l) { (*l)++; }
static void lck_mtx_unlock(int *l) { (*l)--; }
static void delay(unsigned us) { (void)us; }
static vm_offset_t ml_io_map(vm_offset_t a, vm_size_t s) { (void)a; (void)s; return (vm_offset_t)fake_rsc; }
static inline uint32_t rpmh_rd(vm_offset_t a) { return *(volatile uint32_t *)a; }
static inline void rpmh_wr(vm_offset_t a, uint32_t v) { *(volatile uint32_t *)a = v; }

struct rpmh_tcs_layout { uint32_t wait, control, status, enable, command, stride; };
static struct { uint32_t addresses[RSC_MAX_COMMANDS]; unsigned count; } rpmh_inflight[RSC_ACTIVE_SLOTS];
static struct { uint32_t address, value; } rpmh_sent[RPMH_SENT];
static uint32_t rpmh_sent_changes;
static bool have_phy_ldos = true;

uint32_t annibale_cmd_db_lookup(const char *name, const uint8_t **data_out, uint32_t *len_out)
{
    (void)data_out; (void)len_out;
    if (strcmp(name, "ldof1") == 0) return have_phy_ldos ? 0x41000u : 0u;
    if (strcmp(name, "ldog3") == 0) return have_phy_ldos ? 0x42000u : 0u;
    uint32_t h = 0x50000u;
    for (const char *p = name; *p; p++) h = h * 33u + (uint8_t)*p;
    return 0x50000u | (h & 0xfffcu);
}
bool annibale_rpmh_bcm_vote(const char *name, uint64_t bw, uint32_t raw) { (void)name; (void)bw; (void)raw; return true; }
bool annibale_rpmh_arc_vote(const char *name, uint32_t level) { (void)name; (void)level; return true; }

#include "annibale_rpmh_sleep.inc"

static uint32_t tcs_word(unsigned slot, unsigned idx, unsigned off)
{
    return rpmh_rd(rsc_va + RSC_TCS(slot) + rpmh_layout_v3.command + idx * rpmh_layout_v3.stride + off);
}

int main(void)
{
    uint32_t mc0_addr = annibale_cmd_db_lookup("MC0", NULL, NULL);
    uint32_t sh0_addr = annibale_cmd_db_lookup("SH0", NULL, NULL);
    uint32_t sn4_addr = annibale_cmd_db_lookup("SN4", NULL, NULL);

    assert(annibale_rpmh_sleep_start());
    /* Mode 0 (safe default): 17 commands, MC0/SH0 stay BCM_LEAST, SN4 drops to BCM_GONE, all WAKE waited. */
    assert(annibale_rpmh_sleep_mode() == 0 && annibale_rpmh_sleep_ready());
    assert(rpmh_rd(rsc_va + RSC_TCS(3) + rpmh_layout_v3.enable) == 0xffffu);
    assert(rpmh_rd(rsc_va + RSC_TCS(4) + rpmh_layout_v3.enable) == 0x1u);
    assert(tcs_word(3, 4, 4) == mc0_addr && tcs_word(3, 4, 8) == BCM_LEAST);
    assert(tcs_word(3, 5, 4) == sh0_addr && tcs_word(3, 5, 8) == BCM_LEAST);
    assert(tcs_word(3, 15, 4) == sn4_addr && tcs_word(3, 15, 8) == BCM_GONE && tcs_word(5, 15, 8) == 0x60004001u);
    assert(tcs_word(5, 5, 0) == MSGID_WRITE_WAITED);

    /* Invalid mode bits (> 0xf) rejected without changing state. */
    assert(!annibale_rpmh_set_sleep_mode(0x10u) && annibale_rpmh_sleep_mode() == 0);

    /* Mode 1: stock MC0=BCM_GONE, SH0=0, SH0 WAKE unwaited (MSGID_WRITE). */
    assert(annibale_rpmh_set_sleep_mode(ANNIBALE_DDR_SLEEP_MC_SH_DROP));
    assert(annibale_rpmh_sleep_ready());
    assert(tcs_word(3, 4, 8) == BCM_GONE && tcs_word(3, 5, 8) == 0u);
    assert(tcs_word(3, 15, 8) == BCM_GONE);
    assert(tcs_word(5, 4, 0) == MSGID_WRITE_WAITED && tcs_word(5, 5, 0) == MSGID_WRITE);

    /* Mode 5 (MC_SH_DROP | KEEP_SN4): keeps SN4 at active vote (0x60004001) in SLEEP TCS. */
    assert(annibale_rpmh_set_sleep_mode(ANNIBALE_DDR_SLEEP_MC_SH_DROP | ANNIBALE_DDR_SLEEP_KEEP_SN4));
    assert(annibale_rpmh_sleep_ready());
    assert(tcs_word(3, 4, 8) == BCM_GONE && tcs_word(3, 5, 8) == 0u);
    assert(tcs_word(3, 15, 8) == 0x60004001u && tcs_word(5, 15, 8) == 0x60004001u);

    /* Mode 0xf (all bits): adds stock ldof1/ldog3 in stock MODE (+8) then ENABLE (+4) order (21 entries total). */
    rpmh_sent[0].address = 0x41004u; rpmh_sent[0].value = 1u;
    rpmh_sent[1].address = 0x42008u; rpmh_sent[1].value = ANNIBALE_RPMH_MODE_AUTO;
    assert(annibale_rpmh_set_sleep_mode(ANNIBALE_DDR_SLEEP_MASK));
    assert(annibale_rpmh_sleep_ready());
    assert(rpmh_rd(rsc_va + RSC_TCS(4) + rpmh_layout_v3.enable) == 0x1fu);
    assert(rpmh_rd(rsc_va + RSC_TCS(6) + rpmh_layout_v3.enable) == 0x1fu);
    assert(tcs_word(3, 15, 8) == 0x60004001u);
    assert(tcs_word(4, 1, 4) == 0x41008u && tcs_word(4, 1, 8) == ANNIBALE_RPMH_MODE_LPM && tcs_word(6, 1, 8) == ANNIBALE_RPMH_MODE_HPM);
    assert(tcs_word(4, 2, 4) == 0x41004u && tcs_word(4, 2, 8) == 0u && tcs_word(6, 2, 8) == 1u);
    assert(tcs_word(4, 3, 4) == 0x42008u && tcs_word(4, 3, 8) == ANNIBALE_RPMH_MODE_LPM && tcs_word(6, 3, 8) == ANNIBALE_RPMH_MODE_AUTO);
    assert(tcs_word(4, 4, 4) == 0x42004u && tcs_word(4, 4, 8) == 0u && tcs_word(6, 4, 8) == 1u);

    /* Mode 8 (CLKREF_GATE alone): keeps base 17 TCS commands untouched (clkref handled in mhi_pcie_sleep.inc). */
    assert(annibale_rpmh_set_sleep_mode(ANNIBALE_DDR_SLEEP_CLKREF_GATE) && annibale_rpmh_sleep_ready());
    assert(rpmh_rd(rsc_va + RSC_TCS(4) + rpmh_layout_v3.enable) == 0x1u);
    assert(tcs_word(3, 4, 8) == BCM_LEAST && tcs_word(3, 5, 8) == BCM_LEAST && tcs_word(3, 15, 8) == BCM_GONE);

    /* Reverting to mode 0 restores exact 17-entry safe table and clears extra TCS4/6 enable bits. */
    assert(annibale_rpmh_set_sleep_mode(0u) && annibale_rpmh_sleep_ready());
    assert(rpmh_rd(rsc_va + RSC_TCS(4) + rpmh_layout_v3.enable) == 0x1u);
    assert(tcs_word(3, 4, 8) == BCM_LEAST && tcs_word(3, 5, 8) == BCM_LEAST && tcs_word(3, 15, 8) == BCM_GONE);
    assert(tcs_word(5, 5, 0) == MSGID_WRITE_WAITED);

    /* Missing PHY LDOs in CMD_DB rejects mode 2 cleanly, while KEEP_SN4 and CLKREF_GATE still work. */
    have_phy_ldos = false;
    assert(annibale_rpmh_sleep_start());
    assert(!annibale_rpmh_set_sleep_mode(ANNIBALE_DDR_SLEEP_PHY_LDO));
    assert(annibale_rpmh_set_sleep_mode(ANNIBALE_DDR_SLEEP_KEEP_SN4 | ANNIBALE_DDR_SLEEP_CLKREF_GATE));
    return 0;
}
"""


def main():
    with tempfile.TemporaryDirectory(prefix="chip-sleep-") as directory:
        directory = Path(directory)
        for name in HEADERS:
            (directory / name).parent.mkdir(exist_ok=True)
            (directory / name).write_text("")
        (directory / "sys/sysctl.h").write_text("")
        for name, text in (("decision", DECISION), ("pin", PIN), ("votes", VOTES)):
            source, binary = directory / (name + ".c"), directory / name
            source.write_text(text)
            subprocess.run(["clang", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined", "-I", str(directory),
                            "-I", str(DRIVERS), "-I", str(BSD), str(source), "-o", str(binary)], check=True)
            subprocess.run([str(binary)], check=True, timeout=30)
    print("the chip's sleep: who keeps it awake, the order of the questions, the common beat, wake pins, sleep TCS votes: PASS")


if __name__ == "__main__":
    main()
