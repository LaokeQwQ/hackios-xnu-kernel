#!/usr/bin/env python3
"""Run the touch controller's rest (goodix_rest() of annibale_goodix.c) against a model of the chip and its pin."""
from pathlib import Path
import subprocess
import tempfile

BSD = Path(__file__).resolve().parents[2] / "xnu/files/bsd"
TEXT = (BSD / "dev/annibale/annibale_goodix.c").read_text()
INPUT = (BSD / "dev/annibale/annibale_input.c").read_text()
HEADER = (BSD / "sys/annibale_input.h").read_text()
FP = (BSD / "dev/annibale/annibale_fp.c").read_text()


def part(start, end):
    begin = TEXT.index(start)
    return TEXT[begin:TEXT.index(end, begin)]


FIXTURE = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/annibale_input.h>
#include <sys/annibale_fp.h>
#include <sys/annibale_wake_pin.h>
#define HOST_TOUCH_TEST 1
#define ANNIBALE_TOUCH_GSI_READY 0
#include "dev/annibale/annibale_touch_gsi_dma.inc"
static bool panel_dark;
static bool annibale_panel_is_off(void) { return panel_dark; }
#define GOODIX_MAX_TOUCHES 10
#define GOODIX_STATUS_TOUCH 0x80
#define GOODIX_STATUS_REQUEST 0x40
#define GOODIX_STATUS_GESTURE 0x20
#define PIN_INT 162u
#define THREAD_UNINT 0
#define THREAD_AWAKENED 0
#define THREAD_CONTINUE_NULL NULL
typedef const void *event_t;
static volatile uint32_t int_rung;
static uint32_t max_x = 1156, max_y = 2510;
static const uint32_t touch_address = 0x10308;
static bool twice_the_rate, bad_sum;
static const char *report_rate;

/* ---- the chip: what it was told since its last reset, and the report that waits */
static uint8_t head[18];
static bool fp_initialized = true, reject_fod, combined;
static char told[256];          /* R reset, C coordinates, G look for a tap, S sleep, D/U a finger down and up, W wait */
static struct annibale_wake_pin *armed;
static void tell(char c) { size_t n = strlen(told); assert(n + 1 < sizeof(told)); told[n] = c; told[n + 1] = 0; }
static void touch_reset(void) { tell('R'); memset(head, 0, sizeof(head)); }
static bool goodix_command(uint8_t command, uint16_t data, unsigned bytes)
{
    switch (command) {
    case 0x90: assert(data == 2 && bytes == 2); return true;
    case 0x91: assert(data == 1 && bytes == 1); tell('C'); return true;
    case 0xa6:
        assert((data == 0xefff || data == 0xcfff) && bytes == 2);
        combined = data == 0xcfff;
        tell(combined ? 'F' : 'G');
        return !(combined && reject_fod);
    case 0x84: assert(bytes == 0); tell('S'); return true;
    case 0xd2: assert((data == 4 || data == 5) && bytes == 1); return true;
    }
    assert(command == 0xc0); return true;
}
static bool goodix_read(uint32_t at, uint8_t *data, uint32_t n) { assert(at == touch_address && n == (combined ? 18 : 8)); memcpy(data, head, n); return true; }
static bool goodix_write(uint32_t at, const uint8_t *data, uint32_t n) { assert(at == touch_address && n == 1); head[0] = *data; return true; }
static bool goodix_checksum_ok(const uint8_t *data, uint32_t n) { assert(data[0] != 0 && n == 8); return !bad_sum; }
#define TOUCH_QUEUE 128
static struct annibale_touch touch_queue[TOUCH_QUEUE];
static unsigned touch_head, touch_tail, sensor_events, physical_events;
static uint64_t screen_touched, now_ms = 100;
static uint32_t fp_panel_state = 1;
static uint64_t micros_now(void) { return now_ms * 1000; }
#define fp_now_ms() now_ms
#define os_atomic_load(p, order) (*(p))
#define mach_absolute_time() now_ms
#define lck_mtx_lock(p) ((void)0)
#define lck_mtx_unlock(p) ((void)0)
#define latency_lines() false
#define absolutetime_to_nanoseconds(t, n) (*(n) = (t))
#define annibale_tl(...) ((void)0)
#define touch_feel_add(...) ((void)0)
#define count_fingers(...) (physical_events++)
#define annibale_cpufreq_touch() ((void)0)
#define MiniIOMobileFramebufferTouched() ((void)0)
#define annibale_touch_stacks() ((void)0)
#define annibale_fp_notify_touch(...) (sensor_events++)
static void wakeup(void *queue) {
    const struct annibale_touch *t = &touch_queue[touch_tail-1];
    if (t->type == ANNIBALE_TOUCH_FOD_WAKE) { tell('P'); return; }
    tell(t->type == ANNIBALE_TOUCH_DOWN ? 'D' : t->type == ANNIBALE_TOUCH_UP ? 'U' : 'M');
}

/* ---- the pin that wakes the phone, and the thread's wait, during which the next thing happens */
bool annibale_wake_pin_setup(struct annibale_wake_pin *p) { assert(p->gpio == 162 && p->pdc == 109 && p->intid == 652); return true; }
void annibale_wake_pin_arm(struct annibale_wake_pin *p) { assert(!p->armed); p->armed = true; armed = p; }
void annibale_wake_pin_disarm(struct annibale_wake_pin *p) { assert(p->armed); p->armed = false; armed = NULL; }
static const char *script;      /* t tap, f a touch report, r wants a reset, b garbled, x nothing to read, or a mode: T N O */
static bool woken;
static void thread_wakeup(event_t e) { assert(e == (event_t)&int_rung); woken = true; }
static void assert_wait_deadline(event_t e, int how, uint64_t deadline)
{
    (void)how;
    assert(e == (event_t)&int_rung && deadline == 0);
    woken = false;
}
static void clear_wait(int thread, int result) { (void)thread; (void)result; woken = true; }
static int current_thread(void) { return 0; }
static void happen(void);
static void thread_block(void *c) { (void)c; tell('W'); while (!woken) { happen(); } }
"""

MAIN = r"""
static void happen(void)
{
    char c = *script++;

    assert(c != 0);
    bad_sum = false;
    switch (c) {
    case 'T': annibale_goodix_mode(ANNIBALE_TOUCH_MODE_TAP); return;
    case 'N': annibale_goodix_mode(ANNIBALE_TOUCH_MODE_NONE); return;
    case 'O': annibale_goodix_mode(ANNIBALE_TOUCH_MODE_ON); return;
    case 't': head[0] = 0x20; head[4] = 0x4c; break;
    case 'd': head[0] = 0x20; head[4] = 0x46; break;
    case 'u': head[0] = 0x20; head[4] = 0x55; break;
    case 'e': head[0] = 0x20; head[4] = 0x46; bad_sum = true; break;
    case 'f': head[0] = 0x80; break;
    case 'r': head[0] = 0x40; break;
    case 'b': head[0] = 0x20; bad_sum = true; break;
    }
    assert(armed != NULL && armed->fell != NULL);
    armed->fell();
}

static void run(const char *what, const char *expected)
{
    told[0] = 0;
    script = what;
    happen();
    goodix_rest();
    if (strcmp(told, expected) != 0 || *script != 0 || armed != NULL) {
        fprintf(stderr, "%s: %s instead of %s\n", what, told, expected);
        assert(0);
    }
}

static void lift(void) { goodix_report(NULL, 0); goodix_report(NULL, 0); }

static void test_contact_edges(void)
{
    uint8_t finger[8] = { 0, 0, 70, 0, 80, 0 };
    told[0] = 0;
    goodix_report(finger, 1);
    annibale_goodix_mode(0);
    annibale_goodix_mode(2);
    assert(mode_wanted() == ANNIBALE_TOUCH_MODE_ON && !goodix_mode_pending());
    annibale_goodix_mode(ANNIBALE_TOUCH_MODE_TAP);
    annibale_goodix_mode(ANNIBALE_TOUCH_MODE_ON);
    finger[2]++;
    goodix_report(finger, 1);             /* delayed frame from before the mode change */
    assert(strcmp(told, "D") == 0);
    goodix_rest();                         /* release once; no sleep, no reset */
    goodix_report(finger, 1);             /* do not drop the first fresh frame */
    lift();
    assert(strcmp(told, "DUDU") == 0);

    panel_dark = true;
    told[0] = 0;
    goodix_report(finger, 1);
    assert(!annibale_touch_dark_contact_timed_out(&g_lock_guard, true, contact[0].down, micros_now()));
    now_ms += 300;
    assert(annibale_touch_dark_contact_timed_out(&g_lock_guard, true, contact[0].down, micros_now()));
    goodix_release_all_contacts(true);
    goodix_report(finger, 1);
    goodix_report(finger, 1);
    assert(strcmp(told, "DU") == 0);
    lift();
    goodix_report(finger, 1);
    lift();
    assert(strcmp(told, "DUDU") == 0);
    panel_dark = false;
}

static void test_routing(void)
{
    uint8_t both[] = {0,0,0x42,2,0x74,7,0,0, 0x10,0,42,0,42,0,0,0};
    fp_unlock_waiting = 1;
    fp_target_until_ms = now_ms + 5000;
    touch_tail = physical_events = sensor_events = 0;
    goodix_report(both, 2);
    assert(fod_attn_high && physical_events == 2 && sensor_events == 1);
    assert(touch_tail == 1 && touch_queue[0].finger == 1);
    /* Crossing the box in either direction keeps the original destination. */
    both[5] = 4;
    memcpy(both + 10, both + 2, 4);
    both[13] = 7;
    goodix_report(both, 2);
    assert(!fod_attn_high && sensor_events == 2 && touch_tail == 2);
    assert(touch_queue[1].type == ANNIBALE_TOUCH_MOVE && touch_queue[1].finger == 1);
    fp_unlock_waiting = 0;
    lift();
    assert(physical_events == 6 && sensor_events == 3 && touch_tail == 3);
    assert(touch_queue[2].type == ANNIBALE_TOUCH_UP && touch_queue[2].finger == 1);
    both[5] = 7;
    goodix_report(both, 1); lift(); /* enrollment or non-unlock match */
    assert(touch_tail == 5 && sensor_events == 5);
    fp_unlock_waiting = 1;
    now_ms = fp_target_until_ms;
    goodix_report(both, 1); lift(); /* keypad or expired presentation */
    assert(touch_tail == 7 && sensor_events == 7);
    fp_target_until_ms = now_ms + 5000;
    goodix_report(both, 1);
    run("TO", "GWRC"); /* sleep must deliver the lift to the sensor only */
    assert(touch_tail == 7 && sensor_events == 9 && !fod_attn_high);
}

static void test_fod_wake(void)
{
    uint8_t down[] = {0,0,0x42,2,0x74,7,0,0};
    fp_unlock_waiting = 0;
    run("TdO", "GWGWRC"); /* no templates */
    fp_published_count = 1;
    run("NO", "SWRC");
    run("TtO", "FWFDUWRC");
    run("TeO", "FWFWRC"); /* invalid FOD header */
    run("TuO", "FWWRC"); /* release never wakes */
    run("TduO", "FWPWWRC");
    assert(!fod_resume_until);
    unsigned before = sensor_events;
    run("TddO", "FWPWWRC");
    assert(fod_resume_until && sensor_events == before && !fod_attn_high);
    unsigned queued = touch_tail;
    goodix_report(down, 1);
    assert(fod_attn_high && touch_tail == queued && sensor_events == before + 1);
    lift();
    assert(!fod_attn_high && touch_tail == queued && sensor_events == before + 2);
    run("TdO", "FWPWRC");
    now_ms += 300;
    goodix_report(down, 1); lift();
    assert(touch_tail == queued + 3); /* wake + fresh ordinary down/up */
    reject_fod = true;
    run("TtO", "FGWGDUWRC");
}

int main(void)
{
    run("TO", "GWRC");
    run("NO", "SWRC");                      /* (the pin is not armed: nothing can come) */
    run("TtO", "GWGDUWRC");                 /* a tap wakes the phone, once */
    run("TxO", "GWWRC");                    /* the pin's two interrupts for one report */
    run("TfO", "GWGWRC");                   /* a finger that was there before is no tap */
    run("TbO", "GWGWRC");
    run("TrtO", "GWRGWGDUWRC");
    run("TNTO", "GWRSWRGWRC");              /* only a reset ends a rest */
    contact[0].down = true; contact[0].x = contact[0].y = 32768;
    run("TO", "UGWRC");
    assert(!contact[0].down);
    test_contact_edges();
    test_routing();
    test_fod_wake();
}
"""

with tempfile.TemporaryDirectory(prefix="goodix-rest-") as directory:
    source, binary = Path(directory) / "check.c", Path(directory) / "check"
    source.write_text(FIXTURE + "\n".join([
        HEADER[HEADER.index("enum annibale_contact_route {"):HEADER.index("bool annibale_fp_lock_target")],
        FP[FP.index("static uint32_t fp_unlock_waiting;"):FP.index("static int\nfp_target_sysctl")],
        INPUT[INPUT.index("static void\ntouch_post("):INPUT.index("/* Samples posted")],
        part("static uint16_t\nle16(", "static uint32_t\nle32("),
        part("#define GOODIX_CMD_SLEEP", "static bool\ngoodix_command("),
        part("static void\ngoodix_sync_fod_attn(", "/* Read the report if there is one"),
        part("static void\nint_rang(void)", "static void\nint_arrived("),
        part("static uint32_t mode_asked", "#define GOODIX_ACTIVE_POLL_US"),
        part("static bool\ngoodix_arm_gestures(", "/*\n * Idle look interval"),
    ]) + MAIN)
    subprocess.run(["cc", "-std=gnu11", "-Wall", "-Wno-unused-function", "-fsanitize=address,undefined",
                    "-I", str(BSD), str(source), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True, timeout=15)
print("PASS: the touch controller rests as iOS asks, a tap is told once, a reset brings it back")
