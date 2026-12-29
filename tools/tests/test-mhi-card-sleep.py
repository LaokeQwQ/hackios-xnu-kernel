#!/usr/bin/env python3
"""Run the Wi-Fi card's sleep (mhi_pcie_sleep.inc) against a model of the card, its link and its wake doorbell."""
from pathlib import Path
import subprocess
import tempfile

BSD = Path(__file__).resolve().parents[2] / "xnu/files/bsd"
SOURCE = BSD / "dev/mhi"
FIXTURE = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#ifndef __unused
#define __unused __attribute__((unused))
#endif
#define LCK_GRP_DECLARE(name, text) int name
#define LCK_SPIN_DECLARE(name, group) int name
#define LCK_MTX_DECLARE(name, group) int name
#define NSEC_PER_USEC 1000ull
#define NSEC_PER_MSEC 1000000ull
#define MAX(a, b) ((a) > (b) ? (a) : (b))
#define SYSCTL_DECL(x) extern int x
#define SYSCTL_PROC(tree, n, name, kind, a, b, handler, c, d) int (*const name##_node)(struct sysctl_oid *, void *, int, struct sysctl_req *) = handler
#define SYSCTL_OUT(r, p, n) (memcpy((r)->text, p, n), 0)
#define scnprintf snprintf
typedef uintptr_t vm_offset_t;
struct sysctl_oid;
struct sysctl_req { int write, value; char text[200]; };
static int sysctl_io_number(struct sysctl_req *r, int v, size_t n, int *out, int *changed)
{ (void)v; (void)n; *changed = r->write; if (r->write) *out = r->value; return 0; }

/* ---- the card, and the config space of both ends */
#define BAR 0x100000u
#define ROOT 0x200000u
#define CARD 0x300000u
static uint32_t root[0x400], card[0x400], option = 1, state = 2;
static unsigned locked, bells, said, m2_given;
static uint64_t now, wakes_after = 200000;      /* ns */
static bool bell, dead;
static uint64_t bell_at;
static vm_offset_t bar = BAR, conf = CARD, root_port = ROOT;

static bool l1(const uint32_t *c) { return (c[0x80 / 4] & 3) == 3; }
static void card_runs(void)
{
    if (bell && state != 2 && !dead && now - bell_at >= wakes_after) state = 2;
}
static uint32_t rd(vm_offset_t at)
{
    now += 1000;
    card_runs();
    if (at >= CARD) return card[(at - CARD) / 4];
    if (at >= ROOT) return root[(at - ROOT) / 4];
    if (at == BAR + 0x48) return state << 8 | 1;
    if (at == BAR + 0x38) return 0x200;
    assert(!"register");
    return 0;
}
static void wr(vm_offset_t at, uint32_t v)
{
    if (at >= ROOT) {
        uint32_t *c = at >= CARD ? card : root, off = (at & 0xfffff) / 4;
        if (off == 0x80 / 4) assert(v >> 16 == 0);              /* no status bit is cleared */
        /* a substate is only changed with ASPM off on both ends, and its threshold comes first */
        if (off == 0x188 / 4) {
            assert(!l1(root) && !l1(card));
            if ((v & 0xf) != 0) assert((c[off] & 0xe3ff0000u) == 0x40960000u);
        }
        if (off == 0x80 / 4 && (v & 3) != 0) assert((c[0x188 / 4] & 0xf) == 0xf && (c == root || l1(root)));
        c[off] = v;
        return;
    }
    assert(at == BAR + 0x38 && v == 0x400);
    assert(state == 3 && !bell && locked == 1);     /* M2 is given to a card that asks for it and that nobody wants */
    state = 4;
    m2_given++;
}
static void doorbell(uint32_t reg, uint64_t v)
{
    assert(reg == 0x6f8);
    bells++;
    if (v && !bell) bell_at = now;
    bell = v != 0;
}
static uint32_t chdb_base = 0x300u;
static bool mhi_chdb_reg(uint32_t ch, uint32_t *out)
{
    if (chdb_base == UINT32_MAX || ch >= 128u) { *out = 0u; return false; }
    *out = chdb_base + 8u * ch;
    return true;
}
static void lck_spin_lock(int *l) { (void)l; assert(!locked); locked = 1; }
static void lck_spin_unlock(int *l) { (void)l; assert(locked); locked = 0; }
static void lck_mtx_lock(int *l) { (void)l; }
static void lck_mtx_unlock(int *l) { (void)l; }
static uint64_t mach_absolute_time(void) { return now; }
static void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) { *ns = t; }
static bool PE_parse_boot_argn(const char *n, void *v, int s) { assert(!strcmp(n, "wifi_card_sleep") && s == 4); *(uint32_t *)v = option; return true; }
#define KERNEL 1
#include <sys/annibale_rest.h>
#include <sys/annibale_rpmh.h>
#include <sys/annibale_wake_pin.h>
/* ---- the CLKREQ pin, opt-in clkref gate, and what the link says to the chip's sleep */
static bool pin_wakes = true, pin_high = true, busy_pcie, pin_drop_on_clkref_off;
static bool clkref_on = true, clkref_avail = true;
static uint32_t sleep_mode_bits;
static unsigned armed, disarmed, clkref_off_calls, clkref_on_calls;
void annibale_busy(enum annibale_busy who, bool busy) { assert(who == ANNIBALE_BUSY_PCIE); busy_pcie = busy; }
uint32_t annibale_rpmh_sleep_mode(void) { return sleep_mode_bits; }
bool mhi_pcie_clkref_set(bool on) {
    if (!clkref_avail) return false;
    clkref_on = on;
    if (on) {
        clkref_on_calls++;
    } else {
        clkref_off_calls++;
        if (pin_drop_on_clkref_off) pin_high = false;
    }
    return true;
}
bool annibale_wake_pin_setup(struct annibale_wake_pin *p) { assert(p->gpio == 103 && p->pdc == 131 && p->intid == 750); if (pin_wakes) p->pin = 1; return pin_wakes; }
void annibale_wake_pin_arm(struct annibale_wake_pin *p) { assert(p->pin); if (!p->armed) armed++; p->armed = true; }
void annibale_wake_pin_disarm(struct annibale_wake_pin *p) { if (p->armed) disarmed++; p->armed = false; }
/* a fall after the look must be seen by the interrupt: it is armed first */
bool annibale_wake_pin_high(const struct annibale_wake_pin *p) { assert(p->armed); return pin_high; }
#define printf(...) (said++)
#include "mhi_pcie_sleep.inc"
#undef printf

static void space(uint32_t *c, uint32_t express_next)
{
    memset(c, 0, 0x1000);
    c[0x34 / 4] = 0x50;
    c[0x50 / 4] = 0x00007005;                       /* MSI, then express */
    c[0x70 / 4] = 0x10 | express_next << 8;
    c[0x7c / 4] = 0x00424c23;
    c[0x80 / 4] = 0xb0110040;                       /* status half, common clock */
    c[0x100 / 4] = 0x18010001;                      /* AER, then L1SS at 0x180 */
    c[0x180 / 4] = 0x0001001e;
    c[0x184 / 4] = 0x0000461f;
    c[0x188 / 4] = 0x00004600;
}
static void fresh(void)
{
    space(root, 0); space(card, 0);
    memset(&card_sleep, 0, sizeof(card_sleep));
    state = 2; bell = dead = false; said = bells = m2_given = 0; option = 1;
    clkreq.pin = 0; clkreq.armed = false; pin_wakes = pin_high = true; armed = disarmed = 0; busy_pcie = true;
    sleep_mode_bits = 0; clkref_on = true; clkref_avail = true; pin_drop_on_clkref_off = false;
    clkref_off_calls = clkref_on_calls = 0;
    mhi_pcie_wake();
    assert(bell && card_sleep.votes == 1);
}
int main(void)
{
    struct sysctl_req req = { 0 };

    /* the driver reads the chip's version before the firmware is started, and before BAR0 is mapped here */
    bar = 0; mhi_pcie_awake(); mhi_pcie_rest(); mhi_pcie_may_sleep(true); assert(!bells && !said && !card_sleep.link); bar = BAR;

    /* up: the link's substates go on, the vote is given up, M1 is answered with M2 */
    fresh();
    card_state(3); assert(!m2_given);
    mhi_pcie_may_sleep(true);
    assert(l1(root) && l1(card) && (root[0x98 / 4] & card[0x98 / 4] & 0x400) && (card[0x188 / 4] & 0xff00) == 0x4600);
    assert(!bell && card_sleep.votes == 0);
    state = 3; card_state(3);
    assert(m2_given == 1 && state == 4 && card_sleep.given);
    /* a register: the card is awake first, and may sleep again after */
    mhi_pcie_awake(); assert(state == 2 && bell && !card_sleep.given && card_sleep.slowest_us >= 190);
    mhi_pcie_awake(); mhi_pcie_rest(); assert(bell);
    mhi_pcie_rest(); assert(!bell && card_sleep.wakes == 1);
    /* a request that is seen late: somebody votes, or the card is awake again */
    state = 3; card_vote(); card_state(3); assert(m2_given == 1); card_unvote();
    state = 2; card_state(3); assert(m2_given == 1 && card_sleep.late == 3);
    /* a card that wakes by itself */
    state = 3; card_state(3); assert(state == 4); state = 2; card_state(2); assert(!card_sleep.given);
    /* switched off and on in a run; the driver goes down */
    req.write = 1; req.value = 0; assert(card_may_sleep_sysctl(NULL, NULL, 0, &req) == 0);
    assert(bell && !l1(root) && !l1(card) && (root[0x188 / 4] & 0xf) == 0 && !(card[0x98 / 4] & 0x400));
    req.value = 1; assert(card_may_sleep_sysctl(NULL, NULL, 0, &req) == 0); assert(!bell && l1(card));
    state = 3; card_state(3); assert(state == 4);
    mhi_pcie_may_sleep(false); assert(bell && state == 2 && !l1(card) && card_sleep.votes == 1);
    req.write = 0; assert(card_sleep_sysctl(NULL, NULL, 0, &req) == 0 && strstr(req.text, "failed=0"));

    /* the chip's sleep: not before the link's, only with CLKREQ let go, and the pin wakes for as long as it lasts */
    fresh(); assert(mhi_pcie_link_may_sleep() && !armed);           /* annibale_busy() speaks for it */
    mhi_pcie_may_sleep(true); assert(!busy_pcie);
    assert(mhi_pcie_link_may_sleep() && armed == 1 && disarmed == 0 && clkref_on && clkref_off_calls == 0);
    mhi_pcie_link_woken(); assert(disarmed == 1 && !clkreq.armed && clkref_on && clkref_on_calls == 0);
    pin_high = false; assert(!mhi_pcie_link_may_sleep() && !clkreq.armed); pin_high = true;

    /* opt-in ANNIBALE_DDR_SLEEP_CLKREF_GATE: gates TCSR clkref on L1.2 sleep, restores on wake or CLKREQ drop race */
    sleep_mode_bits = ANNIBALE_DDR_SLEEP_CLKREF_GATE;
    assert(mhi_pcie_link_may_sleep() && !clkref_on && clkref_off_calls == 1 && card_sleep.clkref_gated && card_sleep.clkref_gates == 1);
    mhi_pcie_link_woken();
    assert(clkref_on && clkref_on_calls == 1 && !card_sleep.clkref_gated && !clkreq.armed);
    /* CLKREQ falls right after gating clkref: must immediately restore clkref, disarm pin, and refuse sleep */
    pin_drop_on_clkref_off = true;
    assert(!mhi_pcie_link_may_sleep() && clkref_on && !card_sleep.clkref_gated && !clkreq.armed && clkref_off_calls == 2 && clkref_on_calls == 2);
    pin_drop_on_clkref_off = false; pin_high = true;
    /* sleep_end() restores clkref, disarms clkreq, and clears card_sleep.given */
    state = 3; card_state(3); assert(card_sleep.given);
    assert(mhi_pcie_link_may_sleep() && !clkref_on && card_sleep.clkref_gated && clkreq.armed);
    mhi_pcie_sleep_end();
    assert(clkref_on && !card_sleep.clkref_gated && !clkreq.armed && !card_sleep.given);
    sleep_mode_bits = 0;

    /* mhi_pcie_wake() during firmware restart while linked disarms clkreq and restores busy_pcie */
    fresh(); mhi_pcie_may_sleep(true); assert(!busy_pcie && card_sleep.link);
    assert(mhi_pcie_link_may_sleep() && clkreq.armed);
    mhi_pcie_wake();
    assert(!card_sleep.link && !clkreq.armed && busy_pcie && card_sleep.votes == 1);

    fresh(); mhi_pcie_may_sleep(true);
    mhi_pcie_may_sleep(false); assert(busy_pcie && !mhi_pcie_link_may_sleep());
    fresh(); pin_wakes = false; mhi_pcie_may_sleep(true); assert(l1(root) && busy_pcie);    /* a pin that cannot wake */

    /* the end of a run, from sleep, with the lock held by a processor that was stopped */
    fresh(); mhi_pcie_may_sleep(true); state = 3; card_state(3); locked = 1;
    mhi_pcie_sleep_end(); assert(state == 2 && !card_sleep.given && !l1(root) && !l1(card)); locked = 0;

    /* a card that does not wake is waited for once, and never let to sleep again */
    fresh(); mhi_pcie_may_sleep(true); state = 3; card_state(3); dead = true; said = 0;
    uint64_t t = now; mhi_pcie_awake(); assert(card_sleep.failed && said == 1 && now - t >= 500000000ull);
    mhi_pcie_rest(); assert(bell);
    dead = false; mhi_pcie_awake(); mhi_pcie_rest(); assert(bell && state == 2);
    state = 3; card_state(3); assert(state == 3);

    /* wifi_card_sleep=0, and a link without L1.2: nothing is touched */
    fresh(); option = 0; mhi_pcie_may_sleep(true); assert(bell && !l1(root) && root[0x80 / 4] == 0xb0110040);
    fresh(); card[0x184 / 4] = 0; mhi_pcie_may_sleep(true); assert(bell && !l1(root) && root[0x188 / 4] == 0x4600 && said == 2);

    /* link-down 0xffffffff CHDBOFF during wake leaves wake_doorbell=0 and never rings a misaligned doorbell */
    chdb_base = UINT32_MAX; bells = 0; bell = false;
    mhi_pcie_wake();
    assert(wake_doorbell == 0u && bells == 0u && !bell);
    chdb_base = 0x300u;
    return 0;
}
"""


def main():
    with tempfile.TemporaryDirectory(prefix="mhi-card-sleep-") as directory:
        source, binary = Path(directory) / "sleep.c", Path(directory) / "sleep"
        source.write_text(FIXTURE)
        subprocess.run(["clang", "-std=c11", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined", "-I", str(SOURCE), "-I", str(BSD),
                        str(source), "-o", str(binary)], check=True)
        subprocess.run([str(binary)], check=True)
    print("the card's sleep: link set-up, M1/M2/M0, votes, late requests, the chip's sleep, a card that does not wake: PASS")


if __name__ == "__main__":
    main()
