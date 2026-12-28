#!/usr/bin/env python3
"""Host ASan+UBSan regression tests for zero-work dark-standby idle wakeup fixes (UFS watchdog & ADSP FastRPC)."""
from pathlib import Path
import subprocess
import tempfile

ANNIBALE = Path(__file__).resolve().parents[2] / "xnu/files/bsd/dev/annibale"


def extract_function(source: str, sig: str) -> str:
    start = source.index(sig)
    end = source.index("\n}", start) + 2
    return source[start:end]


UFS_HARNESS = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <setjmp.h>

#ifndef __unused
#define __unused __attribute__((unused))
#endif
#define SLOTS 8
#define UFSHC_IE 0x24u
#define UFSHC_UTRIACR 0x4cu
#define UFSHC_UTRLDBR 0x58u
#define UFSHC_UTMRLDBR 0x78u
#define UFSHC_UTRLCNR 0x6cu
#define UFSHC_IS 0x20u
#define UFSHC_HCS 0x30u
#define UFSHC_AHIT 0x18u
#define AHIT_5_MS 0x0c05u
#define IS_FATAL 0x10000u
#define UTRIACR_IAPWEN (1u << 24)
#define UTRIACR_CTR (1u << 16)
#define UFSHC_SPI_INTID 297u
#define TIMEOUT_MS 10000u
#define THREAD_UNINT 0
#define THREAD_AWAKENED 0
#define THREAD_CONTINUE_NULL NULL
#define FALSE 0

typedef const volatile void *event_t;
typedef int wait_result_t;
typedef int boolean_t;
typedef int lck_mtx_t;

struct hc_slot {
    uint32_t number;
    bool is_async;
    uint64_t start_time;
};

static struct hc_slot hc_slots[SLOTS];
static uint32_t hc_nslots = 4u;
static volatile uint32_t hc_active_slots;
static volatile uint32_t hc_pending_slots;
static uint32_t hc_watchdog_event;
static uint32_t hc_completion_event;
static uint32_t hc_sync_event;
static volatile uint32_t hc_watchdog_parked;
static volatile bool hc_in = true, hc_closed = false, hc_dead = false, hc_link_held = false;
static lck_mtx_t hc_lock;
static uint32_t fake_dbr, fake_cnr, fake_is, fake_hcs;
static uint64_t fake_now_us = 1000000ULL;
static unsigned g_wake_watchdog, g_wake_completion, g_wake_sync, g_hc_off_calls;
static unsigned g_timed_waits, g_indef_waits, g_clear_waits, g_blocks;
static bool g_last_wait_indef;
static void (*g_on_assert_wait)(bool indef);
static void (*g_on_park_store)(uint32_t v);
static void (*g_on_block)(bool indef);

#define os_atomic_load(p, order) __atomic_load_n((p), __ATOMIC_ACQUIRE)
#define os_atomic_store(p, v, order) do { \
    __atomic_store_n((p), (v), __ATOMIC_RELEASE); \
    if ((p) == &hc_watchdog_parked && g_on_park_store) g_on_park_store((v)); \
} while (0)
#define os_atomic_or(p, v, order) ((void)__atomic_or_fetch((p), (v), __ATOMIC_RELEASE))
#define os_atomic_cmpxchg(p, oldv, newv, order) ({ \
    uint32_t _exp = (oldv); \
    __atomic_compare_exchange_n((p), &_exp, (newv), false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE); \
})

static void lck_mtx_lock(lck_mtx_t *l) { (void)l; }
static void lck_mtx_unlock(lck_mtx_t *l) { (void)l; }
static boolean_t ml_set_interrupts_enabled(boolean_t en) { return en; }
static void gic_v3_spi_mask(uint32_t id) { (void)id; }
static uint64_t mach_absolute_time(void) { return fake_now_us; }
static uint64_t hc_us_since(uint64_t start) { return fake_now_us - start; }
static bool hc_owns_list(void) { return hc_in && !hc_closed && !hc_dead; }
static bool hc_can_ring(uint32_t bit) { return !hc_link_held && hc_owns_list() && (fake_dbr & bit) == 0; }
static uint32_t hc_read(uint32_t reg) {
    if (reg == UFSHC_UTRLDBR) return fake_dbr;
    if (reg == UFSHC_UTRLCNR) return fake_cnr;
    if (reg == UFSHC_IS) return fake_is;
    if (reg == UFSHC_HCS) return fake_hcs;
    if (reg == UFSHC_AHIT) return AHIT_5_MS;
    return 0;
}
static void hc_write(uint32_t reg, uint32_t val) {
    if (reg == UFSHC_UTRLDBR) fake_dbr |= val;
}
static uint64_t annibale_rest_deadline(uint32_t a, uint32_t b) { return (uint64_t)a + b; }
static void hc_say(const char *fmt, ...) { (void)fmt; }
static void hc_off(void) { hc_dead = true; g_hc_off_calls++; }
static void *current_thread(void) { return NULL; }
static void thread_wakeup(event_t ev) {
    if (ev == &hc_watchdog_event) g_wake_watchdog++;
    else if (ev == &hc_completion_event) g_wake_completion++;
    else if (ev == &hc_sync_event) g_wake_sync++;
}
static void assert_wait(event_t ev, int how) {
    assert(ev == &hc_watchdog_event);
    (void)how;
    g_indef_waits++;
    g_last_wait_indef = true;
    if (g_on_assert_wait) g_on_assert_wait(true);
}
static void assert_wait_deadline(event_t ev, int how, uint64_t dl) {
    assert(ev == &hc_watchdog_event);
    (void)how; (void)dl;
    g_timed_waits++;
    g_last_wait_indef = false;
    if (g_on_assert_wait) g_on_assert_wait(false);
}
static void clear_wait(void *t, int r) { (void)t; (void)r; g_clear_waits++; }
static void thread_block(void *c) {
    (void)c;
    g_blocks++;
    if (g_on_block) g_on_block(g_last_wait_indef);
}

@UFS_CODE@

static int g_step;
static void on_block_idle_park_and_wake(bool indef) {
    g_step++;
    if (g_step == 1) {
        /* 1st timed wait: slot 1 still active on wake -> watchdog inspects and stays timed (prev_idle=false). */
        assert(!indef && hc_watchdog_parked == 0);
        fake_cnr = 0;
        hc_slots[1].start_time = fake_now_us;
    } else if (g_step == 2) {
        /* 2nd timed wait: slot 1 completed -> active == 0 on wake -> sets prev_idle = true. */
        assert(!indef && hc_watchdog_parked == 0);
        fake_dbr = 0; fake_cnr = 0; hc_active_slots = 0;
    } else if (g_step == 3) {
        /* Now parked indefinitely! Zero periodic timer while idle. Submit new async slot. */
        assert(indef && hc_watchdog_parked == 1);
        struct hc_slot s = { .number = 2, .is_async = true };
        assert(hc_ring_for_link_state(&s, false) == 0);
        assert(hc_watchdog_parked == 0 && g_wake_watchdog == 1);
        /* Submitting a second concurrent slot while unparked triggers zero extra wakeups. */
        struct hc_slot s3 = { .number = 3, .is_async = true };
        assert(hc_ring_for_link_state(&s3, false) == 0);
        assert(g_wake_watchdog == 1);
    } else if (g_step == 4) {
        /* Back on timed cadence watching active slots 2 & 3; age slot 2 past TIMEOUT_MS. */
        assert(!indef && hc_watchdog_parked == 0);
        hc_slots[2].start_time = fake_now_us;
        fake_now_us += (TIMEOUT_MS + 500ULL) * 1000ULL;
    } else {
        assert(!"unexpected step");
    }
}

static bool g_race_injected;
static void on_assert_wait_race(bool indef) {
    if (indef && !g_race_injected) {
        g_race_injected = true;
        /* assert_wait() runs BEFORE hc_watchdog_parked = 1; submitter races here. */
        assert(hc_watchdog_parked == 0);
        struct hc_slot s = { .number = 1, .is_async = true };
        assert(hc_ring_for_link_state(&s, false) == 0);
        assert(g_wake_watchdog == 0);
    }
}
static void on_block_race(bool indef) {
    if (!indef && g_race_injected) {
        /* Watchdog avoided indefinite block, fell through to timed wait; now quiesce. */
        hc_closed = true;
        ufshc_intr_quiesce();
    } else if (indef) {
        assert(!"watchdog blocked indefinitely despite racing submit");
    }
}

static bool g_fast_complete_raced;
static void on_park_store_fast_complete(uint32_t v) {
    if (v == 1u && !g_fast_complete_raced) {
        g_fast_complete_raced = true;
        /* Exact #335 interleaving: right after hc_watchdog_parked = 1, async submit #1
         * sets hc_active_slots, consumes hc_watchdog_parked (1 -> 0) and fires wakeup,
         * then fast ISR completion clears hc_active_slots back to 0 before watchdog checks. */
        struct hc_slot s = { .number = 1, .is_async = true };
        assert(hc_ring_for_link_state(&s, false) == 0);
        assert(hc_watchdog_parked == 0 && g_wake_watchdog == 1);
        fake_dbr = 0;
        hc_active_slots = 0;
    }
}
static void on_block_fast_complete(bool indef) {
    if (indef) {
        assert(!"watchdog entered indefinite thread_block with hc_watchdog_parked == 0");
    }
    if (g_fast_complete_raced) {
        hc_closed = true;
        ufshc_intr_quiesce();
    }
}

int main(void) {
    /* Test 1: active -> 1-tick idle hysteresis -> indefinite park -> submit wakes once -> hung slot triggers hc_off. */
    hc_active_slots = (1u << 1);
    fake_dbr = (1u << 1);
    g_on_block = on_block_idle_park_and_wake;
    hc_watchdog(NULL, 0);
    assert(g_step == 4 && g_indef_waits == 1 && g_timed_waits == 3 && g_wake_watchdog == 1 && g_hc_off_calls == 1);

    /* Test 2: assert_wait() runs before hc_watchdog_parked=1; racing submit caught via active_slots check. */
    hc_dead = false; hc_closed = false; hc_active_slots = 0; fake_dbr = 0; fake_cnr = 0;
    hc_watchdog_parked = 0; g_timed_waits = g_indef_waits = g_clear_waits = g_blocks = 0;
    g_wake_watchdog = g_wake_completion = g_wake_sync = 0;
    g_race_injected = false;
    g_on_assert_wait = on_assert_wait_race;
    g_on_park_store = NULL;
    g_on_block = on_block_race;
    hc_watchdog(NULL, 0);
    assert(g_race_injected && g_indef_waits == 1 && g_clear_waits == 1 && g_timed_waits == 2);
    assert(g_wake_watchdog == 1 && g_wake_completion == 1 && g_wake_sync == 1);

    /* Test 3 (#335): submit + fast ISR completion back to active==0 after parked=1 aborts park cleanly. */
    hc_dead = false; hc_closed = false; hc_active_slots = 0; fake_dbr = 0; fake_cnr = 0;
    hc_watchdog_parked = 0; g_timed_waits = g_indef_waits = g_clear_waits = g_blocks = 0;
    g_wake_watchdog = g_wake_completion = g_wake_sync = 0;
    g_fast_complete_raced = false;
    g_on_assert_wait = NULL;
    g_on_park_store = on_park_store_fast_complete;
    g_on_block = on_block_fast_complete;
    hc_watchdog(NULL, 0);
    assert(g_fast_complete_raced && g_indef_waits == 1 && g_clear_waits == 1 && g_timed_waits == 2);
    assert(hc_watchdog_parked == 0 && g_wake_watchdog == 2 && g_wake_completion == 1 && g_wake_sync == 1);
    return 0;
}
"""

FASTRPC_HARNESS = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <setjmp.h>

#ifndef __unused
#define __unused __attribute__((unused))
#endif
#ifndef __dead2
#define __dead2
#endif
#define THREAD_UNINT 0
#define THREAD_AWAKENED 0
#define THREAD_CONTINUE_NULL NULL
#define NSEC_PER_MSEC 1000000u

typedef const volatile void *event_t;
typedef int wait_result_t;

enum adsp_fastrpc_stage {
    FASTRPC_STAGE_IDLE = 0,
    FASTRPC_STAGE_WAIT_INIT_ROOT,
    FASTRPC_STAGE_WAIT_LISTENER_NEXT2,
    FASTRPC_STAGE_FAILED,
};
enum adsp_fastrpc_tx_pending { FASTRPC_TX_NONE = 0, FASTRPC_TX_ATTACH_ROOT = 1 };
struct adsp_fastrpc_sess {
    enum adsp_fastrpc_stage stage;
    enum adsp_fastrpc_tx_pending pending_tx;
};
static struct adsp_fastrpc_sess adsp_fastrpc_root = { FASTRPC_STAGE_IDLE, FASTRPC_TX_NONE };
static struct adsp_fastrpc_sess adsp_fastrpc_sns = { FASTRPC_STAGE_IDLE, FASTRPC_TX_NONE };
static int adsp_fastrpc_wake;
static volatile uint32_t adsp_fastrpc_kick_gen;
static bool g_pending_rx;
static unsigned g_timed_waits, g_indef_waits, g_clear_waits, g_blocks, g_wakeups;
static uint32_t g_last_timeout_ms;
static bool g_last_indef;
static jmp_buf g_done;
static int g_phase;

static bool adsp_fastrpc_has_pending(void) { return g_pending_rx; }
static void *current_thread(void) { return NULL; }
static void thread_wakeup(event_t ev) { assert(ev == &adsp_fastrpc_wake); g_wakeups++; }
static void adsp_fastrpc_kick(void) {
    __atomic_add_fetch(&adsp_fastrpc_kick_gen, 1u, __ATOMIC_RELEASE);
    thread_wakeup((event_t)&adsp_fastrpc_wake);
}

@FASTRPC_TIMED@

static bool adsp_fastrpc_service_step(void) {
    g_phase++;
    if (g_phase == 1) {
        /* Boot bringup: both sessions IDLE -> timed == true (10 ms). */
        return adsp_fastrpc_timed();
    } else if (g_phase == 2) {
        /* Both sessions at rest (root NEXT2, sns FAILED) -> timed == false (indefinite event-driven wait). */
        adsp_fastrpc_root.stage = FASTRPC_STAGE_WAIT_LISTENER_NEXT2;
        adsp_fastrpc_sns.stage = FASTRPC_STAGE_FAILED;
        return adsp_fastrpc_timed();
    } else if (g_phase == 3) {
        /* Both sessions NEXT2; race kick arrives right before assert_wait -> clear_wait without blocking. */
        adsp_fastrpc_sns.stage = FASTRPC_STAGE_WAIT_LISTENER_NEXT2;
        bool t = adsp_fastrpc_timed();
        adsp_fastrpc_kick();
        return t;
    } else if (g_phase == 4) {
        /* ADSP SSR resets root back to IDLE -> returns to 10 ms timed bringup. */
        adsp_fastrpc_root.stage = FASTRPC_STAGE_IDLE;
        return adsp_fastrpc_timed();
    }
    longjmp(g_done, 1);
    return false;
}

static void assert_wait_timeout(event_t ev, int how, uint32_t val, uint32_t scale) {
    assert(ev == &adsp_fastrpc_wake && scale == NSEC_PER_MSEC);
    (void)how;
    g_timed_waits++;
    g_last_indef = false;
    g_last_timeout_ms = val;
}
static void assert_wait(event_t ev, int how) {
    assert(ev == &adsp_fastrpc_wake);
    (void)how;
    g_indef_waits++;
    g_last_indef = true;
}
static void clear_wait(void *t, int r) { (void)t; (void)r; g_clear_waits++; }
static void thread_block(void *c) {
    (void)c;
    g_blocks++;
    if (g_phase == 1) {
        assert(!g_last_indef && g_last_timeout_ms == 10u);
    } else if (g_phase == 2) {
        /* At rest: zero periodic timer (indefinite assert_wait). */
        assert(g_last_indef);
    } else if (g_phase == 3) {
        assert(!"phase 3 raced kick must clear_wait and not block");
    } else if (g_phase == 4) {
        assert(!g_last_indef && g_last_timeout_ms == 10u);
    }
}

@FASTRPC_MAIN@

int main(void) {
    if (setjmp(g_done) == 0) {
        adsp_fastrpc_thread_main(NULL, 0);
    }
    assert(g_phase == 5);
    assert(g_timed_waits == 2u && g_indef_waits == 2u && g_clear_waits == 1u && g_blocks == 3u);
    return 0;
}
"""


def main() -> None:
    intr_src = (ANNIBALE / "annibale_ufshc_intr.inc").read_text()
    rw_src = (ANNIBALE / "annibale_ufshc_rw.inc").read_text()
    fastrpc_src = (ANNIBALE / "annibale_adsp_fastrpc.inc").read_text()

    ufs_code = "\n\n".join([
        extract_function(rw_src, "static int\nhc_ring_for_link_state("),
        extract_function(intr_src, "static void\nufshc_intr_quiesce("),
        extract_function(intr_src, "static void\nhc_watchdog("),
    ])
    fastrpc_timed = extract_function(fastrpc_src, "static bool\nadsp_fastrpc_timed(")
    fastrpc_main = extract_function(fastrpc_src, "__dead2 static void\nadsp_fastrpc_thread_main(")

    with tempfile.TemporaryDirectory(prefix="idle-wakeups-") as d:
        d = Path(d)
        for name, src in (
            ("ufs_watchdog", UFS_HARNESS.replace("@UFS_CODE@", ufs_code)),
            ("fastrpc_wait", FASTRPC_HARNESS.replace("@FASTRPC_TIMED@", fastrpc_timed).replace("@FASTRPC_MAIN@", fastrpc_main)),
        ):
            c_path, bin_path = d / f"{name}.c", d / name
            c_path.write_text(src)
            subprocess.run(
                ["clang", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wshadow",
                 "-fsanitize=address,undefined", str(c_path), "-o", str(bin_path)],
                check=True,
            )
            subprocess.run([str(bin_path)], check=True, timeout=30)
    print("PASS: annibale idle wakeups (UFS watchdog event-driven parking & ADSP FastRPC event-driven rest)")


if __name__ == "__main__":
    main()
