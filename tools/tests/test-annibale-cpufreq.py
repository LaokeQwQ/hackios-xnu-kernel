#!/usr/bin/env python3
"""Run annibale's SCMI governor, TSENS cache/snapshot, and thermal safety suite on the host."""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
ANNIBALE = ROOT / "xnu/files/bsd/dev/annibale"
SENSORS_H = (ROOT / "xnu/files/bsd/sys/annibale_sensors.h").read_text()

# Extract production thermal snapshot ABI directly from annibale_sensors.h.
thermal_abi_match = re.search(
    r"#define ANNIBALE_THERMAL_SNAPSHOT_VERSION.*?struct annibale_thermal_snapshot_v1 \{.*?\};",
    SENSORS_H,
    flags=re.S,
)
assert thermal_abi_match is not None, "missing struct annibale_thermal_snapshot_v1 in annibale_sensors.h"
thermal_abi = thermal_abi_match.group()

text = (ANNIBALE / "annibale_cpufreq.c").read_text()
for part in (
    "annibale_cpufreq_tsens.inc",
    "annibale_cpufreq_scmi.inc",
    "annibale_cpufreq_report.inc",
    "annibale_cpufreq_launch.inc",
    "annibale_cpufreq_park.inc",
    "annibale_cpufreq_frames.inc",
):
    inc = f'#include "{part}"\n'
    assert inc in text, f"missing include {part}"
    text = text.replace(inc, (ANNIBALE / part).read_text())
text = text.replace('#include "annibale_launch_boost.h"\n', (ANNIBALE / "annibale_launch_boost.h").read_text())

block = """struct sysctl_req { int value; char out[512]; size_t out_len; };
#define SYSCTL_DECL(parent)
#define SYSCTL_INT(...)
#define SYSCTL_PROC(...)
#define SYSCTL_HANDLER_ARGS (void *oidp __unused, void *arg1 __unused, int arg2 __unused, struct sysctl_req *req)
static int SYSCTL_OUT(struct sysctl_req *r, const void *buf, size_t len)
{ size_t n = len < sizeof(r->out) ? len : sizeof(r->out) - 1; memcpy(r->out, buf, n); r->out[n] = 0; r->out_len = len; return 0; }
#define EINVAL 22
#define ENOTTY 25
#define EAGAIN 35
#define LCK_GRP_DECLARE(name, desc) int name __unused
#define LCK_MTX_DECLARE(name, grp) int name
static void lck_mtx_lock(int *l) { (void)l; }
static void lck_mtx_unlock(int *l) { (void)l; }
static int sysctl_io_number(struct sysctl_req *r, int was, size_t n, int *out, int *changed)
{ (void)n; *changed = r->value != was; *out = r->value; return 0; }
""" + thermal_abi + "\n" + text[text.index("static uint32_t overrun_levels = 2;"):]

head = r'''
#include <assert.h>
#include <setjmp.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uintptr_t vm_offset_t;
typedef unsigned long vm_size_t;
typedef int boolean_t, wait_result_t, kern_return_t;
typedef void *thread_t, *task_t, *event_t;
typedef void (*thread_continue_t)(void *, wait_result_t);
static int mock_lb_refs, mock_lb_placed_cpu = -1, mock_lb_unplaced, mock_lb_stopped;
static uint64_t thread_tid(thread_t t) { return (uint64_t)(uintptr_t)t; }
static void thread_reference(thread_t t) { (void)t; mock_lb_refs++; }
static bool annibale_thread_launch_is_stopped(thread_t t) { (void)t; return mock_lb_stopped != 0; }
static bool annibale_thread_launch_place(thread_t t, int target_cpu, int expected_cpu, bool bind) {
    (void)t;
    if (bind) { mock_lb_placed_cpu = target_cpu; return true; }
    if (mock_lb_placed_cpu == expected_cpu) { mock_lb_placed_cpu = -1; mock_lb_unplaced++; return true; }
    return false;
}
typedef struct { uint32_t phys_id; } ml_topology_cpu_t;
typedef struct { unsigned int num_cpus; ml_topology_cpu_t cpus[8]; } ml_topology_info_t;
#define FALSE 0
#define KERN_SUCCESS 0
#define THREAD_UNINT 0
#define THREAD_CONTINUE_NULL NULL
#define NSEC_PER_USEC 1000ULL
#define NSEC_PER_MSEC 1000000ULL
#define NSEC_PER_SEC 1000000000ULL
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define MAX(a, b) ((a) > (b) ? (a) : (b))
#ifndef __unused
#define __unused __attribute__((unused))
#endif
#ifndef __printflike
#define __printflike(a, b) __attribute__((format(printf, a, b)))
#endif
#define __builtin_arm_rsr64(name) 0x10100ULL
#define __builtin_arm_dsb(kind) ((void)0)
#define os_atomic_load(p, order) (*(p))
#define os_atomic_store(p, v, order) (*(p) = (v))
#define os_atomic_xchg(p, v, order) ({ __typeof__(*(p)) _old = *(p); *(p) = (v); _old; })
#define os_atomic_cmpxchg(p, e, v, order) (*(p) == (e) ? (*(p) = (v), true) : false)
#define os_atomic_inc(p, order) (++*(p))
#define WORK_INTERVAL_TYPE_MASK 0xf0000000u
#define WORK_INTERVAL_TYPE_COREAUDIO 0x10000000u
#define WORK_INTERVAL_TYPE_CA_RENDER_SERVER 0x20000000u
#define WORK_INTERVAL_TYPE_CA_CLIENT 0x30000000u
#define WORK_INTERVAL_TYPE_HID_DELIVERY 0x50000000u
#define WORK_INTERVAL_TYPE_FRAME_COMPOSITOR 0x80000000u
#define QUANTUM_EXPIRY 4
#define PERFCONTROL_CLASS_IDLE 1
#define PERFCONTROL_CLASS_REALTIME 3
#define PERFCONTROL_CLASS_BACKGROUND 4
#define PERFCONTROL_CLASS_UTILITY 5
#define PERFCONTROL_CLASS_NONUI 6
#define PERFCONTROL_CLASS_UI 7
#define PERFCONTROL_CLASS_ABOVEUI 8
#define PERFCONTROL_CLASS_USER_INITIATED 9
#define PERFCONTROL_CLASS_MAX 10
#define SCHED_PERFCONTROL_CALLBACKS_VERSION_7 7
typedef struct perfcontrol_state *perfcontrol_state_t;
typedef struct perfcontrol_work_interval { uint32_t create_flags; uint64_t start, finish, deadline; } *perfcontrol_work_interval_t;
typedef int perfcontrol_event;
struct perfcontrol_thread_data { int perfctl_class; uint64_t scheduling_latency_at_same_basepri; };
struct perfcontrol_cpu_counters { uint64_t instructions, cycles; };
struct sched_perfcontrol_callbacks {
    unsigned long version;
    void (*work_interval_notify)(perfcontrol_state_t, perfcontrol_work_interval_t);
    void (*csw)(perfcontrol_event, uint32_t, uint64_t, uint32_t, struct perfcontrol_thread_data *, struct perfcontrol_thread_data *, struct perfcontrol_cpu_counters *, uint64_t *);
    void (*state_update)(perfcontrol_event, uint32_t, uint64_t, uint32_t, struct perfcontrol_thread_data *, uint64_t *);
};
static struct sched_perfcontrol_callbacks *perfcontrol_registered;
static void sched_perfcontrol_register_callbacks(struct sched_perfcontrol_callbacks *callbacks, unsigned long size) {
    (void)size; perfcontrol_registered = callbacks;
}

static const uint32_t device_khz[16] = { 1017600, 1209600, 1401600, 1689600, 1958400, 2246400, 2438400, 2649600,
    2841600, 3072000, 3283200, 3513600, 3801600, 4089600, 4204800, 4320000 };
static uint32_t shmem[0x80], doorbell[0xc0], tsens[3][0x80];
static uint32_t version, indexing, batch, sustained_khz, descending, level_key[2];
static uint32_t get_words[2], level_gets[2];
static int32_t get_status[2];
static uint32_t sets, set_domain[256], set_key[256], deny_set, never_free;
static int32_t set_inject_status;        /* non-zero: next SET returns this firmware status once */
static uint32_t set_inject_timeout;      /* >0: next SET times out without freeing shmem */
static uint32_t set_inject_wrong_hdr;    /* >0: next SET replies with corrupted header */
static uint32_t set_inject_bad_len;      /* >0: next SET replies with invalid SHMEM_LENGTH */
static uint32_t set_inject_chan_err;     /* >0: next SET sets SHMEM_STATUS error bit */
static uint32_t cfg_mode, cap_mhz, cap_given, threads, wakeups;
static uint64_t now_ns, idle_ns[8], tick_step_ns = 50000000ULL;
static uint32_t busy_now;
static uint32_t busy_of[8];
static bool busy_each;
typedef struct { unsigned tick; uint32_t cores, busy; } busy_step;
static busy_step busy_script;
static int32_t temp_now;
static unsigned ticks, stop_after, run_length;
static jmp_buf out_of_thread;
static thread_continue_t thread_fn;
static ml_topology_info_t topology = { 2, { { 0x10100 }, { 0x10000 } } };
static unsigned gpu_idle_calls, set_order_gpu_idle_after_set, adc5_inits;
static void annibale_spmi_adc5_init(void) { adc5_inits++; }

#define LINES 64
static char lines[LINES][512];
static unsigned nlines;
#define last_line lines[(nlines - 1) % LINES]

static bool disable_serial_output, disable_kprintf_output;
static void annibale_tl(const char *format, ...) { (void)format; }
static void loader_log_line(const char *line)
{
    snprintf(lines[nlines++ % LINES], sizeof(lines[0]), "%s", line);
}
static int printf_stub(const char *format, ...)
{
    va_list list;
    va_start(list, format);
    vsnprintf(lines[nlines++ % LINES], sizeof(lines[0]), format, list);
    va_end(list);
    return 0;
}
#define printf printf_stub
static const ml_topology_info_t *ml_get_topology_info(void) { return &topology; }
static boolean_t ml_set_interrupts_enabled(boolean_t on) { (void)on; return 1; }
static uint64_t mach_absolute_time(void) { return now_ns++; }
static void absolutetime_to_nanoseconds(uint64_t a, uint64_t *n) { *n = a; }
static void nanoseconds_to_absolutetime(uint64_t n, uint64_t *a) { *a = n; }
static void thread_deallocate(thread_t t) { if (t != NULL && mock_lb_refs > 0) mock_lb_refs--; }
static kern_return_t kernel_thread_start(thread_continue_t f, void *arg, thread_t *t) { (void)arg; thread_fn = f; *t = 0; threads++; return 0; }
static void thread_wakeup(event_t e) { (void)e; wakeups++; }
static uint32_t off_tick, last_tick_ms;
static uint64_t annibale_rest_deadline(uint32_t ms, uint32_t off_ms) {
    assert(ms >= 4 && ms <= 50 && (off_ms == ms || off_ms == 1000));
    last_tick_ms = ms;
    off_tick = off_ms;
    return now_ns + ms * 1000000ULL;
}
static wait_result_t assert_wait_deadline(event_t e, int i, uint64_t deadline) { (void)e; (void)i; assert(deadline > now_ns); return 0; }
static bool ml_cpu_idle_time(int cpu, uint64_t *idle) { *idle = idle_ns[cpu]; return true; }
typedef void *thread_call_t, *thread_call_param_t;
typedef void (*thread_call_func_t)(thread_call_param_t, thread_call_param_t);
#define THREAD_CALL_PRIORITY_KERNEL_HIGH 0
static thread_call_t thread_call_allocate_with_priority(thread_call_func_t f, thread_call_param_t p, int priority) { (void)p; (void)priority; return (thread_call_t)f; }
static bool thread_call_enter_delayed(thread_call_t call, uint64_t deadline) { (void)call; (void)deadline; return false; }
static bool thread_call_cancel(thread_call_t call) { (void)call; return false; }
static void thread_set_thread_name(thread_t t, const char *name) { (void)t; (void)name; }
static uint32_t ddr_asked_khz, recommended, recommends;
static void annibale_ddr_request(uint32_t khz) { ddr_asked_khz = khz; }
static void sched_perfcontrol_update_recommended_cores(uint32_t cores) { recommended = cores; recommends++; }
static int batt_temp_c = 25;
static int annibale_battery_temperature(void) { return batt_temp_c; }
static uint64_t annibale_touch_last(void) { return 0; }
static void annibale_freeze_check(uint64_t touched) { (void)touched; }
static void AnnibaleGPUIdleSpeed(void) {
    gpu_idle_calls++;
    if (sets > 0) {
        set_order_gpu_idle_after_set++;
    }
}
static bool PE_parse_boot_argn(const char *name, void *value, int size)
{
    (void)size;
    if (!strcmp(name, "cpufreq") && cfg_mode) { *(uint32_t *)value = cfg_mode; return true; }
    if (!strcmp(name, "cpufreq_boost")) { *(uint32_t *)value = 2500; return true; }
    if (!strcmp(name, "cpufreq_mhz") && cap_given) { *(uint32_t *)value = cap_mhz; return true; }
    return false;
}
static vm_offset_t ml_io_map(vm_offset_t phys, vm_size_t size)
{
    (void)size;
    switch (phys) {
    case 0x17b4e000: return (vm_offset_t)shmem;
    case 0x17830000: return (vm_offset_t)doorbell;
    case 0x0c228000: return (vm_offset_t)tsens[0];
    case 0x0c229000: return (vm_offset_t)tsens[1];
    case 0x0c22a000: return (vm_offset_t)tsens[2];
    }
    assert(0);
    return 0;
}

#define OWN_NONE 0x7fffffff
static int32_t own[3][0x18];
static uint32_t blank[3];

typedef struct { unsigned tick; int32_t tenths; uint32_t blank; } temp_step;
static temp_step script[16];
static unsigned nscript;

static void put_reading(unsigned group, unsigned sensor, int32_t tenths)
{
    tsens[group][(0xa0 + 4 * sensor) / 4] = tenths < -1000 ? 0 : (1u << 21) | ((uint32_t)tenths & 0xfff);
}
static void set_temperature(unsigned group, int32_t tenths)
{
    for (unsigned s = 0; s < 0x18; s++)
        put_reading(group, s, blank[group] >> s & 1 ? -2000 : own[group][s] == OWN_NONE ? tenths : own[group][s]);
}
static void thread_block(void *continuation)
{
    (void)continuation;
    if (++ticks > stop_after)
        longjmp(out_of_thread, 1);
    now_ns += tick_step_ns;
    if (busy_script.tick != 0 && ticks == stop_after - run_length + busy_script.tick)
        for (int i = 0; i < 8; i++) busy_of[i] = busy_script.cores >> i & 1 ? busy_script.busy : 50;
    for (int i = 0; i < 8; i++)
        idle_ns[i] += tick_step_ns * (1000 - (busy_each ? busy_of[i] : busy_now)) / 1000;
    for (unsigned i = 0; i < nscript; i++)
        if (script[i].tick == ticks) {
            temp_now = script[i].tenths;
            blank[1] = script[i].blank;
        }
    set_temperature(1, temp_now);
}

/* The platform: answers whatever is in the channel once the doorbell rang. */
static void firmware(void)
{
    uint32_t message = shmem[6] & 0xff, *in = &shmem[7], *out = &shmem[8], words = 0;
    int32_t status = 0;

    if (never_free || (shmem[1] & 1) || doorbell[0x41] == 0)
        return;
    if (message == 0x7 && set_inject_timeout > 0) {
        set_inject_timeout--;
        /* Leave channel busy (status=0) so scmi_wait_free(50) times out. */
        now_ns += 55000000ULL;
        doorbell[0x41] = 0;
        return;
    }
    doorbell[0x41] = 0;
    assert(((shmem[6] >> 10) & 0xff) == 0x13 && shmem[4] == 0);
    switch (message) {
    case 0x0: out[0] = version; words = 1; break;
    case 0x1: out[0] = 2; words = 4; break;
    case 0x3:
        out[0] = 0x6a000000 & (indexing ? ~0u : ~(1u << 25)); out[1] = 0; out[2] = sustained_khz; out[3] = 15;
        memcpy(&out[4], in[0] ? "NCC1\0\0\0\0\0\0\0\0\0\0\0\0" : "NCC0\0\0\0\0\0\0\0\0\0\0\0\0", 16);
        words = 8; break;
    case 0x4: {
        uint32_t entry = version >= 0x40000 ? 5 : 3, first = in[1], n = MIN(batch, 16 - first);
        out[0] = n | (16 - first - n) << 16;
        for (uint32_t i = 0; i < n; i++) {
            uint32_t k = descending ? 15 - (first + i) : first + i;
            out[1 + i * entry] = indexing ? k * 1000 : device_khz[k];
            out[2 + i * entry] = 7;
            if (entry == 5) { out[4 + i * entry] = device_khz[k]; out[5 + i * entry] = k; }
        }
        words = 1 + n * entry; break;
    }
    case 0x7: {
        if (set_inject_chan_err > 0) {
            set_inject_chan_err--;
            shmem[1] = 3; /* free + error bit */
            return;
        }
        if (set_inject_wrong_hdr > 0) {
            set_inject_wrong_hdr--;
            shmem[6] ^= 1u << 18;
            shmem[5] = 8;
            shmem[7] = 0;
            shmem[1] = 1;
            return;
        }
        if (set_inject_bad_len > 0) {
            set_inject_bad_len--;
            shmem[5] = 4; /* too short: missing status */
            shmem[7] = 0;
            shmem[1] = 1;
            return;
        }
        if (set_inject_status != 0) {
            status = set_inject_status;
            set_inject_status = 0;
            break;
        }
        uint32_t ok = 0;
        for (uint32_t k = 0; k < 16; k++) ok |= in[1] == (indexing ? k : device_khz[k]);
        if (deny_set || !ok) { status = deny_set ? -3 : -2; break; }
        set_domain[sets % 256] = in[0]; set_key[sets % 256] = in[1]; sets++;
        level_key[in[0]] = in[1]; break;
    }
    case 0x8: {
        uint32_t d = in[0];
        level_gets[d]++;
        out[0] = level_key[d];
        words = get_words[d];
        status = get_status[d];
        break;
    }
    default: status = -1;
    }
    shmem[7] = (uint32_t)status;
    shmem[5] = 8 + 4 * words;
    shmem[1] = 1;
}
static void delay_for_interval(uint32_t interval, uint64_t scale) {
    (void)interval; (void)scale;
    now_ns += 10000ULL;
    firmware();
}
'''

tail = r'''
static const char *last_of(const char *prefix)
{
    for (unsigned k = 0; k < LINES && k < nlines; k++) {
        char *line = lines[(nlines - 1 - k) % LINES];
        if (!strncmp(line, prefix, strlen(prefix)))
            return line;
    }
    return "";
}

static void reset(uint32_t m)
{
    memset(shmem, 0, sizeof(shmem));
    shmem[1] = 1;
    version = 0x40000; indexing = 1; batch = 8; sustained_khz = 4089600; descending = 0;
    level_key[0] = 8; level_key[1] = 0;
    get_words[0] = get_words[1] = 1;
    get_status[0] = get_status[1] = 0;
    level_gets[0] = level_gets[1] = 0;
    sets = deny_set = never_free = threads = wakeups = ticks = nlines = 0;
    set_inject_status = 0;
    set_inject_timeout = set_inject_wrong_hdr = set_inject_bad_len = set_inject_chan_err = 0;
    tick_step_ns = 50000000ULL;
    gpu_idle_calls = set_order_gpu_idle_after_set = adc5_inits = 0;
    busy_now = 50; temp_now = 400; touch_at = 0; governing = false;
    wi_boost_until = wi_overrun_until = wi_rush_until = fp_work_until = 0;
    overrun_levels = 2;
    get_interval_ms = 500;
    scmi_channel_dirty = false;
    cfg_mode = m;
    nscript = 0; reports = 0;
    memset(perf_domain, 0, sizeof(perf_domain));
    memset(&park, 0, sizeof(park));
    launch_boost_ready = 0; launch_boost_active_cnt = 0;
    park_enabled = 1; recommended = recommends = 0; busy_each = false;
    memset(tsens_seen, 0, sizeof(tsens_seen));
    memset(blank, 0, sizeof(blank));
    memset(tsens_base, 0, sizeof(tsens_base));
    memset(tsens_diag_cache, 0, sizeof(tsens_diag_cache));
    memset(&thermal_sources_cache, 0, sizeof(thermal_sources_cache));
    tsens_diag_seq = 0;
    memset(sched_cpu_stats, 0, sizeof(sched_cpu_stats));
    thermal_snapshot_reset(false);
    batt_thermal_state = 0;
    batt_temp_c = 25;
    for (unsigned g = 0; g < 3; g++)
        for (unsigned s = 0; s < 0x18; s++)
            own[g][s] = OWN_NONE;
    for (unsigned g = 0; g < 3; g++) set_temperature(g, 400);
}

static void run(unsigned n)
{
    stop_after = ticks + n;
    run_length = n;
    if (!setjmp(out_of_thread))
        thread_fn(NULL, 0);
}

static unsigned now_mhz(void) { return perf_domain[1].khz[perf_domain[1].now] / 1000; }

int main(void)
{
    /* Snapshot returns ENOTTY when cpufreq is disabled (mode 0), while adc5 init still runs. */
    reset(0);
    annibale_cpufreq_init();
    assert(adc5_inits == 1);
    struct annibale_thermal_snapshot_v1 snap;
    assert(annibale_cpufreq_thermal_snapshot(&snap) == ENOTTY);

    /* idle: stays where the boot loader left it; only our cluster is governed */
    reset(1);
    annibale_cpufreq_init();
    assert(annibale_cpufreq_thermal_snapshot(&snap) == EAGAIN); /* enabled, not yet published */
    assert(threads == 1 && perf_domain[1].ours && !perf_domain[0].ours);
    assert(perf_domain[1].boot == 0 && perf_domain[1].ceiling == 15 && perf_domain[1].boost == 6);
    run(40);
    assert(sets == 0 && now_mhz() == 1017);
    assert(off_tick == 1000);
    /* Snapshot is published with exact 88-byte ABI and read does not increment sequence. */
    assert(annibale_cpufreq_thermal_snapshot(&snap) == 0);
    assert(snap.version == 1 && snap.size == 88 && snap.sequence == 40);
    assert(snap.valid_groups == 0x7 && snap.peak_deci_c[0] == 400 && snap.peak_deci_c[1] == 400 && snap.peak_deci_c[2] == 400);
    assert((snap.raw_mask[1] & 0x7e) == 0x7e && snap.cached_mask[1] == 0);
    struct annibale_thermal_snapshot_v1 snap2;
    assert(annibale_cpufreq_thermal_snapshot(&snap2) == 0 && snap2.sequence == snap.sequence);

    /* busy: a quarter more than it used each tick, up to the full SCMI ceiling (4320 MHz) */
    busy_now = 1000;
    run(1); assert(sets == 1 && set_domain[0] == 1 && set_key[0] == 2);
    assert(set_order_gpu_idle_after_set > 0);
    run(1); assert(set_key[1] == 4);
    run(1); assert(set_key[2] == 7);
    run(1); assert(set_key[3] == 11);
    run(1); assert(set_key[4] == 15);
    run(5); assert(sets == 5 && now_mhz() == 4320);
    assert(off_tick == 50);

    /* idle again: only after 200 ms of wanting less, then straight down */
    busy_now = 50;
    run(4); assert(sets == 5);
    run(1); assert(sets == 6 && set_key[5] == 0);
    run(20); assert(sets == 6);

    /* a touch: woken at once, at least 2438 MHz until 300 ms after it; a second touch within that wakes nothing */
    annibale_cpufreq_touch();
    assert(wakeups == 1);
    run(1); assert(sets == 7 && set_key[6] == 6);
    now_ns += 1000000; annibale_cpufreq_touch();
    assert(wakeups == 1);
    run(9); assert(sets == 7);
    run(2); assert(sets == 8 && set_key[7] == 0);

    /* 90 C: a level down each tick, busy or not; 95 C: slowest at once; 82 C: held; under 82 C: 200 ms per level up */
    busy_now = 1000;
    run(8); assert(now_mhz() == 4320);
    temp_now = 900;
    run(1); assert(now_mhz() == 4204 && perf_domain[1].hot && perf_domain[1].hot_entries == 1);
    run(1); assert(now_mhz() == 4089);
    temp_now = 950;
    run(1); assert(now_mhz() == 1017 && perf_domain[1].hot && perf_domain[1].hot_entries == 1);
    temp_now = 820;
    run(5); assert(now_mhz() == 1017 && !perf_domain[1].hot);
    temp_now = 819;
    run(3); assert(now_mhz() == 1017);
    run(1); assert(now_mhz() == 1209);
    run(56); assert(now_mhz() == 4320);

    /* BUG-1 REGRESSION: 4 ms rush ticks must NOT recover thermal limit in 16 ms; requires 200 ms monotonic time. */
    reset(1);
    annibale_cpufreq_init();
    busy_now = 1000;
    run(8); assert(now_mhz() == 4320);
    temp_now = 950;
    run(1); assert(now_mhz() == 1017 && perf_domain[1].limit == 0);
    temp_now = 800;
    wi_rush_until = now_ns + 5000000000ULL;
    tick_step_ns = 4000000ULL; /* 4 ms rush ticks */
    run(4);  assert(perf_domain[1].limit == 0 && now_mhz() == 1017); /* 16 ms: must stay at 0! */
    run(45); assert(perf_domain[1].limit == 0 && now_mhz() == 1017); /* 196 ms: still 0! */
    run(1);  assert(perf_domain[1].limit == 1 && now_mhz() == 1209); /* 200 ms: rises 1 level! */
    tick_step_ns = 50000000ULL;
    wi_rush_until = 0;

    /* BUG-2 REGRESSION: running at 4089 MHz (level 13) with limit==15, first 90 C hot tick drops immediately to 3801 MHz (12). */
    reset(1);
    annibale_cpufreq_init();
    busy_now = 1000;
    run(8); assert(now_mhz() == 4320);
    /* Put domain 1 at level 13 (4089 MHz) while limit stays at ceiling 15. */
    perf_domain[1].now = 13;
    level_key[1] = 13;
    perf_domain[1].limit = 15;
    temp_now = 900;
    run(1);
    assert(perf_domain[1].limit == 12 && perf_domain[1].now == 12 && now_mhz() == 3801);

    /* battery temperature guardrail: >= 42 C caps to boost (2438 MHz) until < 40 C; >= 45 C caps to level 0 until < 43 C */
    reset(1);
    annibale_cpufreq_init();
    busy_now = 1000;
    run(8); assert(now_mhz() == 4320);
    batt_temp_c = 42;
    run(1); assert(now_mhz() == 2438 && (perf_domain[1].cap_mask & CAP_SRC_BATT_WARM));
    batt_temp_c = 40;
    run(2); assert(now_mhz() == 2438);
    batt_temp_c = 45;
    run(1); assert(now_mhz() == 1017 && (perf_domain[1].cap_mask & CAP_SRC_BATT_HOT));
    batt_temp_c = 43;
    run(2); assert(now_mhz() == 1017);
    batt_temp_c = 42;
    run(6); assert(now_mhz() == 2438);
    batt_temp_c = 39;
    run(6); assert(now_mhz() == 4320);
    batt_temp_c = -273;
    run(2); assert(now_mhz() == 4320);
    batt_temp_c = 25;

    /* no reading of its own: the last one stands in for TSENS_STALE_MS, then the domain goes to its slowest */
    temp_now = -2000;
    run(1); assert(now_mhz() == 4320 && !perf_domain[1].hot);
    run(2); assert(now_mhz() == 4320 && !perf_domain[1].hot);
    run(3); assert(now_mhz() == 1017 && perf_domain[1].hot && perf_domain[1].hot_by_no_reading == 1);

    /* the 30 s report */
    temp_now = 450; busy_now = 300;
    run(700);
    assert(strstr(last_line, "cluster 1 45.0 C") != NULL);

    /* Accumulate only adjacent valid ticks, including the first pair after expiry. */
    reset(1);
    annibale_cpufreq_init();
    temp_now = 450;
    script[0] = (temp_step){ 4, -2000, 0 };
    script[1] = (temp_step){ 14, 690, 0 };
    script[2] = (temp_step){ 15, 750, 0 };
    nscript = 3;
    run(16);
    assert(perf_domain[1].hot_by_no_reading == 1);
    assert(perf_domain[1].step_max == 60 && perf_domain[1].steps == 1);

    /* 30 s window test */
    reset(1);
    annibale_cpufreq_init();
    temp_now = 450; busy_now = 1000;
    script[0] = (temp_step){ 100, 920, 0 };
    script[1] = (temp_step){ 110, 450, 0 };
    script[2] = (temp_step){ 300, -2000, 0 };
    script[3] = (temp_step){ 320, 450, 0 };
    nscript = 4;
    run(700);
    assert(strstr(last_of("cpufreq: domain 1 in 30 s:"), "hottest 92.0 C") != NULL);
    assert(strstr(last_of("cpufreq: domain 1 window"),
        "window 1: coolest 45.0 C; 1 by temperature, 1 without a reading; "
        "600 ticks, sensor sets changed 2; largest step 47.0 C, 2 ticks stepped 5.0 C or more, "
        "6 of 6 sensors spread 10.0 C or more") != NULL);
    assert(strstr(last_of("cpufreq: domain 1 hot ticks"),
        "hot ticks 10 of 600, 500 ms of 30000 ms: ") != NULL);
    assert(strstr(last_of("cpufreq: domain 1 sensors"), " 1 45.0-92.0 C") != NULL);
    assert(strstr(last_of("cpufreq: domain 1 sensors"), " 6 45.0-92.0 C") != NULL);
    assert(strstr(last_of("cpufreq: thermal-domain 1 win 1:"), "gap_max=") != NULL);
    for (unsigned k = 0; k < LINES && k < nlines; k++)
        assert(strlen(lines[(nlines - 1 - k) % LINES]) < 255);

    /* REPORT_LINE=256 suffix preservation when all 16 gears have >= 1% residency. */
    reset(1);
    annibale_cpufreq_init();
    for (uint32_t i = 0; i < 16; i++) {
        perf_domain[1].at[i] = 1800000000ULL; /* 6% each of 30s -> all 16 gears qualify */
    }
    perf_domain[1].changes = 184;
    perf_domain[1].hot_entries = 13;
    perf_domain[1].hottest = 1024;
    perf_domain[1].coolest = 403;
    report(30000000000ULL, now_ns);
    const char *summary = last_of("cpufreq: domain 1 in 30 s:");
    assert(strstr(summary, "184 changes") != NULL);
    assert(strstr(summary, "13 times at the limit") != NULL);
    assert(strstr(summary, "hottest 102.4 C") != NULL);
    assert(strlen(summary) < 255);

    /* ramp test */
    reset(1);
    annibale_cpufreq_init();
    temp_now = 450; busy_now = 1000;
    for (unsigned k = 0; k < 10; k++)
        script[k] = (temp_step){ 100 + 10 * k, 495 + 45 * k, 0 };
    nscript = 10;
    run(700);
    assert(strstr(last_of("cpufreq: domain 1 window"),
        "window 1: coolest 45.0 C; 1 by temperature, 0 without a reading; "
        "600 ticks, sensor sets changed 0; largest step 4.5 C, 0 ticks stepped 5.0 C or more, "
        "6 of 6 sensors spread 10.0 C or more") != NULL);
    assert(strstr(last_of("cpufreq: domain 1 hot ticks"), "hot ticks 411 of 600") != NULL);

    /* hot sensor valid bit drops out: cached for 200 ms, expires at 250 ms, then 4 ticks (200 ms) to rise 1 level */
    reset(1);
    annibale_cpufreq_init();
    temp_now = 450; busy_now = 1000; own[1][1] = own[1][2] = 950;
    run(1); assert(now_mhz() == 1017 && perf_domain[1].hot && perf_domain[1].hot_by_temp == 1);
    blank[1] = 1u << 1 | 1u << 2;
    run(1); assert(now_mhz() == 1017 && perf_domain[1].hot && perf_domain[1].hottest == 950);
    /* Verify cached snapshot preserves original peak_at instead of faking current captured_at. */
    assert(annibale_cpufreq_thermal_snapshot(&snap) == 0);
    assert(snap.peak_deci_c[1] == 950 && snap.peak_at[1] < snap.captured_at && (snap.cached_mask[1] & 0x6) == 0x6);
    run(2); assert(now_mhz() == 1017 && perf_domain[1].hot && perf_domain[1].hot_entries == 1);
    run(4); assert(!perf_domain[1].hot && now_mhz() == 1017);
    run(1); assert(now_mhz() == 1209);

    /* flapping valid bit */
    reset(1);
    annibale_cpufreq_init();
    temp_now = 450; busy_now = 300;
    run(1);
    blank[1] = 1u << 1; run(1);
    blank[1] = 0; run(1);
    blank[1] = 1u << 1; run(1);
    assert(sets == 0 && !perf_domain[1].hot && perf_domain[1].hot_ticks == 0);
    assert(perf_domain[1].ticks == 4 && perf_domain[1].mask_changes == 3);

    /* TSENS exact 199/200/201 ms boundary, negative temp (0xff6 = -1.0 C), tie-breaking & CAS monotonicity. */
    reset(1);
    annibale_cpufreq_init();
    uint64_t t_base = ((now_ns / NSEC_PER_MSEC) + 1000ULL) * NSEC_PER_MSEC;
    now_ns = t_base;
    /* Negative temperature: -10 tenths (-1.0 C) = 0xff6 in 12-bit two's complement. */
    for (unsigned s = 1; s <= 6; s++) own[1][s] = -10;
    set_temperature(1, -10);
    struct tsens_sample_out so;
    assert(tsens_scan_group(1, t_base, &so, NULL) && so.peak_deci_c == -10 && so.peak_is_raw);
    /* Blank all sensors: 199 ms -> valid cached, 200 ms -> valid cached, 201 ms -> expired. */
    blank[1] = 0x7e;
    set_temperature(1, -10);
    assert(tsens_scan_group(1, t_base + 199ULL * NSEC_PER_MSEC, &so, NULL) && so.peak_deci_c == -10 && !so.peak_is_raw);
    assert(tsens_scan_group(1, t_base + 200ULL * NSEC_PER_MSEC, &so, NULL) && so.peak_deci_c == -10 && !so.peak_is_raw);
    assert(!tsens_scan_group(1, t_base + 201ULL * NSEC_PER_MSEC, &so, NULL) && !so.valid);
    /* Tie-breaking: raw beats cached at same temp. */
    blank[1] = 0;
    own[1][1] = 600; own[1][2] = 600; own[1][3] = 400; own[1][4] = 400; own[1][5] = 400; own[1][6] = 400;
    set_temperature(1, 400);
    assert(tsens_scan_group(1, t_base + 300ULL * NSEC_PER_MSEC, &so, NULL) && so.peak_deci_c == 600);
    blank[1] = 1u << 1; /* sensor 1 cached at +300ms, sensor 2 raw at +350ms -> raw sensor 2 wins */
    set_temperature(1, 400);
    assert(tsens_scan_group(1, t_base + 350ULL * NSEC_PER_MSEC, &so, NULL) && so.peak_deci_c == 600 && so.peak_is_raw && so.peak_at == t_base + 350ULL * NSEC_PER_MSEC);
    /* CAS monotonicity: storing older stamp cannot overwrite newer cached value. */
    tsens_cache_store_monotonic(1, 2, 100ULL, 111);
    assert((int16_t)(uint16_t)tsens_seen[1][2] == 600);

    /* One missing sensor for 3 or 7 ticks */
    char previous_window[512];
    for (unsigned gap = 3; gap <= 7; gap += 4) {
        reset(1);
        annibale_cpufreq_init();
        temp_now = 450;
        script[0] = (temp_step){ 100, 450, 1u << 1 };
        script[1] = (temp_step){ 100 + gap, 450, 0 };
        nscript = 2;
        run(600);
        const char *window = last_of("cpufreq: domain 1 window");
        assert(strstr(window, "600 ticks, sensor sets changed 2"));
        if (gap == 3) {
            snprintf(previous_window, sizeof(previous_window), "%s", window);
        } else {
            assert(strcmp(window, previous_window) == 0);
        }
        const char *sources = last_of("cpufreq: domain 1 TSENS window");
        const char *expected = gap == 3 ? "raw 3597 cached 3 expired 0 unseen 0" :
            "raw 3593 cached 4 expired 3 unseen 0";
        assert(strstr(sources, expected));
        assert(strstr(sources, "cached-only peak 0, no peak 0 of 600"));
        puts(sources);
    }

    /* Missing-sensor streak carries across 30 s window boundary. */
    reset(1);
    annibale_cpufreq_init();
    temp_now = 450;
    script[0] = (temp_step){ 595, 450, 1u << 1 };
    script[1] = (temp_step){ 615, 450, 0 };
    nscript = 2;
    run(1200);
    assert(strstr(last_of("cpufreq: thermal-domain 1 win 2:"), "gap_max=1000ms") != NULL);

    /* All six start without history */
    reset(1);
    set_temperature(1, -2000);
    annibale_cpufreq_init();
    temp_now = -2000;
    script[0] = (temp_step){ 590, 450, 0 };
    script[1] = (temp_step){ 591, -2000, 0 };
    nscript = 2;
    run(1200);
    const char *sources = last_of("cpufreq: domain 1 TSENS window 1:");
    assert(strstr(sources, "raw 6 cached 24 expired 36 unseen 3534"));
    assert(strstr(sources, "cached-only peak 4, no peak 595 of 600"));
    sources = last_of("cpufreq: domain 1 TSENS window 2:");
    assert(strstr(sources, "raw 0 cached 0 expired 3600 unseen 0"));
    assert(strstr(sources, "cached-only peak 0, no peak 600 of 600"));

    /* cpufreq=2: reports only */
    reset(2);
    annibale_cpufreq_init();
    busy_now = 1000;
    annibale_cpufreq_touch();
    annibale_cpufreq_fingerprint(true);
    run(50);
    assert(sets == 0 && wakeups == 0);

    /* fingerprint boost */
    reset(1);
    annibale_cpufreq_init();
    run(6);
    annibale_cpufreq_fingerprint(true);
    run(1);
    assert(now_mhz() == 2438 && touch_at == 0 && !wi_rush_until);
    annibale_cpufreq_fingerprint(false);
    run(1);
    assert(now_mhz() == 1017);
    annibale_cpufreq_fingerprint(true);
    run(41);
    assert(now_mhz() == 1017);
    annibale_cpufreq_fingerprint(true);
    temp_now = 950;
    run(1);
    assert(now_mhz() == 1017);
    annibale_cpufreq_fingerprint(false);

    /* late frames, cpufreq_overrun=0 */
    reset(1);
    annibale_cpufreq_init();
    overrun_levels = 0; wi_overrun_until = now_ns + 60000000;
    run(1); assert(now_mhz() == 4320);
    run(4); assert(now_mhz() == 4320);
    run(1); assert(now_mhz() == 1017);

    /* cpufreq_overrun=2 */
    reset(1);
    annibale_cpufreq_init();
    overrun_levels = 2; wi_overrun_until = now_ns + 170000000;
    run(1); assert(perf_domain[1].now == 8);
    run(1); assert(perf_domain[1].now == 10);
    run(1); assert(perf_domain[1].now == 12);
    wi_overrun_until = now_ns + 70000000; perf_domain[1].pushed_at = now_ns + 20000000;
    run(1); assert(perf_domain[1].now == 12 && perf_domain[1].push == 12);
    run(5); assert(perf_domain[1].push == 10);
    run(12); assert(perf_domain[1].push == 0 || perf_domain[1].push < 10);
    run(20); assert(perf_domain[1].push == 0 && now_mhz() == 1017);
    wi_overrun_until = now_ns + 2000000000;
    run(8); assert(perf_domain[1].push == 15 && now_mhz() == 4320);
    temp_now = 950; run(1); assert(now_mhz() == 1017);
    temp_now = 400; wi_overrun_until = 0; overrun_levels = 0;

    /* kern.annibale.cpufreq_boost */
    reset(1);
    annibale_cpufreq_init();
    struct sysctl_req to = { .value = 2000 }, back = { .value = 2500 }, bad = { .value = 200 };
    assert(cpufreq_boost_sysctl(NULL, NULL, 0, &bad) == EINVAL && perf_domain[1].boost == 6);
    assert(cpufreq_boost_sysctl(NULL, NULL, 0, &to) == 0 && perf_domain[1].boost == 4);
    annibale_cpufreq_touch();
    run(1); assert(now_mhz() == 1958);
    assert(cpufreq_boost_sysctl(NULL, NULL, 0, &back) == 0 && perf_domain[1].boost == 6);

    /* cpufreq=3: ceiling at once, under same thermal limit */
    reset(3);
    annibale_cpufreq_init();
    run(1); assert(sets == 1 && now_mhz() == 4320);
    temp_now = 920;
    run(1); assert(now_mhz() == 4204);

    /* cpufreq_mhz=2000 and overflow guard */
    reset(1);
    cap_given = 1; cap_mhz = 2000;
    annibale_cpufreq_init();
    assert(perf_domain[1].ceiling == 4 && perf_domain[1].boost == 4);
    reset(1);
    cap_mhz = 5000000; /* overflows uint32 kHz -> ignored cleanly */
    annibale_cpufreq_init();
    assert(perf_domain[1].ceiling == 15);
    reset(1);
    cap_mhz = 0;
    annibale_cpufreq_init();
    assert(perf_domain[1].ceiling == 15 && perf_domain[1].boost == 6);
    cap_given = 0;

    /* K90 4 medium + 2 fast cores: parking + BUG-3 REGRESSION (battery thermal cap bounds park_level & blocks hot unpark) */
    const ml_topology_info_t two_fast = topology;
    const uint32_t fast = 0x0a, medium = 0x35;
    topology = (ml_topology_info_t){ 6, { { 0x500 }, { 0x10000 }, { 0x400 }, { 0x10100 }, { 0x300 }, { 0x200 } } };
    reset(1);
    annibale_cpufreq_init();
    assert(perf_domain[0].ours && perf_domain[1].ours && recommends == 0);
    busy_each = true;
    for (unsigned i = 0; i < 6; i++) busy_of[i] = 50;
    run(40);
    assert(recommended == medium && park.outs == 0 && park_parked(1) && !park_parked(0));
    annibale_cpufreq_touch();
    run(2); assert(perf_domain[0].now == 6 && perf_domain[1].now == 0);
    unsigned woken = wakeups;
    wi_overrun_until = now_ns + 60000000;
    run(1); assert(perf_domain[1].now == 0);
    perfctl_maybe_wake(now_ns, false);
    assert(wakeups == woken);
    run(20);

    /* BUG-3a: while battery >= 45 C, saturating medium cores must NOT unpark fast cores. */
    batt_temp_c = 45;
    busy_of[0] = busy_of[4] = 1000;
    run(12);
    assert(park_parked(1) && park.outs == 0 && perf_domain[1].now == 0);

    /* BUG-3b: while battery == 42 C (warm cap = boost = level 6 = 2438 MHz), unparking fast cores must NOT exceed boost
     * and must preserve the SPI/LPI anchor core CPU 0 (fast | 0x21 = {0,1,3,5}). */
    batt_temp_c = 42;
    unsigned before_warm = sets;
    run(12);
    assert(recommended == (fast | 0x21) && park.outs == 1);
    for (unsigned i = before_warm; i < sets; i++) {
        if (set_domain[i % 256] == 1) {
            assert(set_key[i % 256] <= perf_domain[1].boost);
        }
    }
    batt_temp_c = 25;
    for (unsigned i = 0; i < 6; i++) busy_of[i] = 50;
    run(30); assert(park_parked(1));

    /* two medium cores at their limit: fast ones take over at >= 3000 MHz when cool, preserving SPI/LPI CPU 0 */
    busy_of[0] = busy_of[4] = 1000;
    unsigned before = sets, highest = 0;
    run(12); assert(recommended == (fast | 0x21) && park.outs == 2);
    for (unsigned i = before; i < sets; i++) highest = set_domain[i % 256] == 1 && set_key[i % 256] > highest ? set_key[i % 256] : highest;
    assert(device_khz[highest] >= 3000000);

    /* fast ones keep work while it lasts, then re-park after 1 s light */
    park_enabled = 0; run(1); park_enabled = 1;
    busy_of[0] = busy_of[4] = 1000; busy_script = (busy_step){ 30, 0x0a, 1000 };
    run(60); assert(recommended == (fast | 0x21) && park.outs == 3);
    busy_of[0] = busy_of[4] = 1000; busy_of[1] = busy_of[3] = 50; busy_script = (busy_step){ 30, 0, 0 };
    run(48); assert(recommended == (fast | 0x21) && park.outs == 4);
    busy_of[0] = busy_of[4] = 1000; busy_script = (busy_step){ 30, 0, 0 };
    run(80); assert(recommended == medium && park.outs == 5 && perf_domain[1].now == 0);
    busy_script.tick = 0;

    /* every medium core busy */
    busy_of[0] = busy_of[2] = busy_of[4] = busy_of[5] = 750;
    run(8); assert(park.outs == 6 && __builtin_popcount(recommended) == 4 && (recommended & fast) == fast);

    /* switch off and on */
    for (unsigned i = 0; i < 6; i++) busy_of[i] = 50;
    park_enabled = 0; run(2); assert(park.now == (fast | medium));
    park_enabled = 1; run(2); assert(recommended == medium);
    topology = two_fast;

    /* BUG-4 REGRESSION: transient SCMI errors (BUSY/TIMEOUT/WRONG_ANSWER/BAD_LENGTH/FW_BUSY) never permanently disable throttling! */
    reset(1);
    annibale_cpufreq_init();
    busy_now = 1000;
    run(8); assert(now_mhz() == 4320);
    /* Inject firmware -6 (SCMI_FW_BUSY) on a thermal step-down: must NOT set refused, retries and succeeds! */
    set_inject_status = -6;
    temp_now = 900;
    run(1); assert(!perf_domain[1].refused && perf_domain[1].set_fail == 1 && perf_domain[1].pending_protective);
    run(2); assert(now_mhz() < 4320 && !perf_domain[1].pending_protective && perf_domain[1].set_retries >= 1);

    /* Inject SCMI_TIMEOUT on upscale -> accepted_valid=false, scmi_channel_dirty=true, blocks further upscale, then 95 C cut still works once channel clears! */
    reset(1);
    annibale_cpufreq_init();
    busy_now = 1000;
    set_inject_timeout = 1;
    run(1);
    assert(!perf_domain[1].refused && !perf_domain[1].accepted_valid && scmi_channel_dirty);
    /* While channel stays busy (shmem[1]==0), governor does not clobber channel and does not upscale. */
    run(1);
    assert(!perf_domain[1].accepted_valid && sets == 0);
    /* Channel finally clears, and 95 C hits -> protective cut fires EVEN THOUGH pd->now == 0 (force_set on !accepted_valid)! */
    shmem[1] = 1;
    level_key[1] = 15; /* simulate hardware actually stuck at max before cut */
    temp_now = 950;
    run(1);
    assert(level_key[1] == 0 && perf_domain[1].now == 0 && perf_domain[1].accepted_valid);

    /* Inject SCMI_WRONG_ANSWER and SCMI_BAD_LENGTH: neither sets refused, both clear accepted_valid, GET verifies and recovers! */
    reset(1);
    annibale_cpufreq_init();
    busy_now = 1000;
    set_inject_wrong_hdr = 1;
    run(1);
    assert(!perf_domain[1].refused && !perf_domain[1].accepted_valid && perf_domain[1].last_err == SCMI_WRONG_ANSWER);
    run(1); /* channel is free (shmem[1]==1), post-fault verification GET runs and restores accepted_valid */
    assert(perf_domain[1].accepted_valid && perf_domain[1].get_ok >= 1);
    set_inject_bad_len = 1;
    run(1);
    assert(!perf_domain[1].refused && !perf_domain[1].accepted_valid && perf_domain[1].last_err == SCMI_BAD_LENGTH);
    run(1);
    assert(perf_domain[1].accepted_valid);
    set_inject_chan_err = 1;
    run(1);
    assert(!perf_domain[1].refused && !perf_domain[1].accepted_valid && perf_domain[1].last_err == SCMI_CHANNEL_ERROR);
    run(1);
    assert(perf_domain[1].accepted_valid);

    /* Observation GET: firmware lowered level silently -> get_mismatch_low, does not chase up;
     * firmware above active cap -> get_mismatch_high, immediately sends corrective SET! */
    reset(1);
    annibale_cpufreq_init();
    busy_now = 1000;
    run(8); assert(now_mhz() == 4320);
    level_key[1] = 4; /* simulate LMh/firmware clamp below accepted 15 */
    unsigned sets_before_lmh = sets;
    run(12); /* >= 500 ms -> triggers observation GET */
    assert(perf_domain[1].get_mismatch_low >= 1 && sets == sets_before_lmh);
    /* Now cap at 6 (battery 42 C), hardware secretly jumps to 15 -> observation GET catches it and enforces 6! */
    batt_temp_c = 42;
    run(1); assert(perf_domain[1].now == 6 && level_key[1] == 6);
    level_key[1] = 15;
    run(12);
    assert(perf_domain[1].get_mismatch_high >= 1 && level_key[1] == 6);
    /* Unknown GET key clears accepted_valid, blocks upscaling, paces retries (no tick hammering),
     * yet 95 C cut still enforces level 0! */
    batt_temp_c = 25;
    busy_now = 50;
    run(10); assert(perf_domain[1].now == 0);
    level_key[1] = 99;
    run(12);
    assert(!perf_domain[1].accepted_valid && perf_domain[1].get_fail >= 1);
    unsigned gets_after_unknown = level_gets[1];
    busy_now = 1000;
    unsigned sets_while_unknown = sets;
    run(2);
    assert(sets == sets_while_unknown); /* upscaling blocked while unknown! */
    assert(level_gets[1] == gets_after_unknown); /* GET retries paced by next_get_at, no tick hammering */
    temp_now = 950;
    run(1);
    assert(level_key[1] == 0 && perf_domain[1].now == 0 && perf_domain[1].accepted_valid);

    /* Protective SET timeout where hardware actually DID reach cap: verification GET restores
     * accepted_valid and clears pending_protective WITHOUT falsely incrementing get_mismatch_high. */
    reset(1);
    annibale_cpufreq_init();
    busy_now = 1000;
    run(8); assert(now_mhz() == 4320);
    set_inject_timeout = 1;
    temp_now = 950;
    run(1);
    assert(!perf_domain[1].accepted_valid && perf_domain[1].pending_protective && scmi_channel_dirty);
    /* Hardware actually completed the cut to 0 before channel freed, and temp cooled back to 85 C (cap=0 held). */
    shmem[1] = 1;
    level_key[1] = 0;
    temp_now = 850;
    /* Keep backoff active so Pass 1 defers SET and Pass 3 verification GET runs on the freed channel. */
    perf_domain[1].retry_after = now_ns + 500000000ULL;
    run(1);
    assert(perf_domain[1].accepted_valid && !perf_domain[1].pending_protective);
    assert(perf_domain[1].get_mismatch_high == 0 && perf_domain[1].now == 0);

    /* a permanent firmware refusal (-3 DENIED): sets refused */
    reset(1);
    annibale_cpufreq_init();
    deny_set = 1; busy_now = 1000;
    run(10);
    assert(sets == 0 && perf_domain[1].refused);

    /* SCMI 3.x levels by value, slowest last, one per answer */
    reset(1);
    version = 0x30000; indexing = 0; batch = 1; descending = 1; level_key[1] = device_khz[0];
    annibale_cpufreq_init();
    assert(perf_domain[1].count == 16 && perf_domain[1].khz[0] == 1017600 && perf_domain[1].ceiling == 15);
    busy_now = 1000;
    run(1);
    assert(sets == 1 && set_key[0] == device_khz[2]);

    /* Unrecognized key, status-only reply, firmware error at boot all leave domain 1 un-governed while domain 0 runs. */
    for (unsigned failure = 0; failure < 3; failure++) {
        reset(1);
        topology.cpus[0].phys_id = 0;
        if (failure == 0) {
            level_key[1] = 99;
        } else if (failure == 1) {
            get_words[1] = 0;
        } else {
            get_status[1] = -3;
        }
        annibale_cpufreq_init();
        assert(perf_domain[0].known && !perf_domain[1].known);
        busy_now = 1000;
        run(620);
        assert(sets > 0 && level_gets[0] >= 1 && level_gets[1] == 1);
        for (unsigned i = 0; i < sets; i++) {
            assert(set_domain[i % 256] == 0);
        }
        topology.cpus[0].phys_id = 0x10100;
    }

    /* Firmware can change levels independently while cpufreq=2 only reports. */
    reset(2);
    annibale_cpufreq_init();
    level_key[1] = 4;
    run(610);
    assert(sets == 0 && level_gets[0] == 1 && level_gets[1] == 2);
    bool sampled = false;
    for (unsigned i = 0; i < nlines && i < LINES; i++) {
        if (strstr(lines[i], "domain 1: firmware level 4 (1958400 kHz)")) {
            sampled = true;
        }
        assert(!strstr(lines[i], "1017 MHz 100%"));
    }
    assert(sampled);
    level_key[1] = 99;
    unsigned last_report = nlines;
    run(610);
    assert(sets == 0 && level_gets[1] == 3);
    bool unknown = false;
    for (unsigned i = last_report; i < nlines; i++) {
        const char *message = lines[i % LINES];
        assert(!strstr(message, "domain 1: firmware level 4"));
        if (strstr(message, "domain 1: unknown firmware level key 99")) {
            unknown = true;
        }
    }
    assert(unknown);

    /* a channel that never comes free: nothing set, no thread */
    reset(1);
    shmem[1] = 0; never_free = 1;
    annibale_cpufreq_init();
    assert(sets == 0 && threads == 0 && !perf_domain[1].known);

    /* P12 read-only TSENS diagnostic snapshot (incl. wdog/cc/wlog/hit) & D0 per-CPU csw/QoS residency */
    reset(1);
    tsens[1][TSENS_TM_TRDY / 4] = 1;
    tsens[1][TSENS_TM_INT_EN / 4] = 7;
    tsens[1][TSENS_TM_CRIT_STATUS / 4] = (1u << 31) | (1u << 30) | 0x4u;
    tsens[1][TSENS_TM_CRIT_MASK / 4] = 0x3e;
    tsens[1][TSENS_TM_WDOG_LOG / 4] = 0x2au;
    tsens[1][TSENS_TM_CRIT_THRESH(1) / 4] = 1150; /* 115.0 C */
    tsens[1][TSENS_TM_CRIT_THRESH(2) / 4] = 1250; /* 125.0 C */
    tsens[1][TSENS_STATUS(1) / 4] |= (5u << TSENS_STATUS_HIT_SHIFT); /* lower + crit hit */
    annibale_cpufreq_init();
    struct sysctl_req dreq = { .value = 0 };
    assert(tsens_diag_sysctl(NULL, NULL, 0, &dreq) == 0);
    assert(strstr(dreq.out, "seq=1") != NULL);
    assert(strstr(dreq.out, "g1(trdy=0x1 en=0x7 cs=0x4 cm=0x3e") != NULL);
    assert(strstr(dreq.out, "wdog=1 cc=1 wlog=0x2a hit=0x5 crit=115.0..125.0C/2)") != NULL);

    /* P22 interactive request-source attribution (kern.annibale.thermal_sources) */
    struct sysctl_req treq = { .value = 0 };
    assert(thermal_sources_sysctl(NULL, NULL, 0, &treq) == 0 && strcmp(treq.out, "pending") == 0);
    busy_now = 50;
    temp_now = 910; /* >= 90 C hot tick while touch elevates clock above load */
    annibale_cpufreq_touch();
    run(4);
    assert(perf_domain[1].src_touch_abs > 0 && perf_domain[1].hot_touch_abs > 0);
    temp_now = 450;
    run(605);
    assert(thermal_sources_sysctl(NULL, NULL, 0, &treq) == 0);
    assert(strstr(treq.out, "win=1") != NULL && strstr(treq.out, "d1(load=") != NULL);
    assert(strstr(treq.out, "hot=0/0/0/0ms") == NULL); /* hot_touch_ms > 0 recorded */

    struct perfcontrol_thread_data t_ui = { .perfctl_class = PERFCONTROL_CLASS_UI, .scheduling_latency_at_same_basepri = 1234 };
    struct perfcontrol_thread_data t_bg = { .perfctl_class = PERFCONTROL_CLASS_BACKGROUND, .scheduling_latency_at_same_basepri = 5678 };
    struct perfcontrol_thread_data t_idle = { .perfctl_class = PERFCONTROL_CLASS_IDLE };
    perfctl_csw(0, 0, 100000000ULL, 0, NULL, &t_ui, NULL, NULL);
    perfctl_csw(0, 0, 125000000ULL, 0, &t_ui, &t_bg, NULL, NULL);
    perfctl_csw(0, 0, 135000000ULL, 0, &t_bg, &t_idle, NULL, NULL);
    assert(sched_cpu_stats[0].csw_count == 3 && sched_cpu_stats[0].idle_entries == 1);
    assert(sched_cpu_stats[0].class_ticks[PERFCONTROL_CLASS_UI] == 25000000ULL);
    assert(sched_cpu_stats[0].class_ticks[PERFCONTROL_CLASS_BACKGROUND] == 10000000ULL);
    assert(sched_cpu_stats[0].same_pri_lat_max[PERFCONTROL_CLASS_UI] == 1234);
    assert(sched_cpu_stats[0].same_pri_lat_max[PERFCONTROL_CLASS_BACKGROUND] == 5678);
    struct sysctl_req sreq = { .value = 0 };
    assert(sched_stats_sysctl(NULL, NULL, 0, &sreq) == 0);
    assert(strstr(sreq.out, "c1(csw=3 ui=25ms bg=10ms)") != NULL);

    /* Lock-free HUD getter (annibale_cpufreq_hud_state) reports cap_mask and fast_parked cleanly. */
    uint32_t hud_cap = 0xdeadbeefu;
    bool hud_parked = true;
    annibale_cpufreq_hud_state(&hud_cap, &hud_parked);
    assert(hud_cap == 0 && !hud_parked);
    temp_now = 950;
    run(1);
    annibale_cpufreq_hud_state(&hud_cap, &hud_parked);
    assert((hud_cap & CAP_SRC_THERMAL_CUT) != 0 && !hud_parked);
    annibale_cpufreq_hud_state(NULL, NULL);

    /* Parked domain 1 skips routine PERF_LEVEL_GET (K90 CPUCP returns -2 when cluster 1 is collapsed),
     * while domain 0 still polls normally and uncertain !accepted_valid still triggers verification GET. */
    topology = (ml_topology_info_t){ 4, { { 0x00000 }, { 0x00100 }, { 0x10000 }, { 0x10100 } } };
    reset(1);
    annibale_cpufreq_init();
    assert(adc5_inits == 1 && perf_domain[0].known && perf_domain[1].known);
    /* Run one tick so park_measure parks cluster 1 (matching post-boot K90 idle state). */
    busy_now = 100;
    run(2);
    assert(park_parked(1));
    get_status[1] = SCMI_FW_INVALID_PARAM;
    level_gets[0] = level_gets[1] = 0;
    perf_domain[0].get_ok = perf_domain[0].get_fail = 0;
    perf_domain[1].get_ok = perf_domain[1].get_fail = 0;
    perf_domain[1].last_err = 0;
    run(25);
    assert(park_parked(1));
    assert(level_gets[0] >= 2 && perf_domain[0].get_ok >= 2);
    assert(level_gets[1] == 0 && perf_domain[1].get_fail == 0 && perf_domain[1].last_err == 0);
    /* Uncertain state (!accepted_valid) still forces a verification GET even while parked. */
    perf_domain[1].accepted_valid = false;
    perf_domain[1].next_get_at = now_ns;
    get_status[1] = 0;
    level_key[1] = 0;
    run(2);
    assert(park_parked(1) && level_gets[1] == 1 && perf_domain[1].accepted_valid);
    /* Once unparked (park_enabled=0), routine PERF_LEVEL_GET resumes on domain 1. */
    park_enabled = 0;
    level_gets[1] = 0;
    run(20);
    assert(!park_parked(1) && level_gets[1] >= 1);

    /* Bounded foreground .app launch_boost coordinates cleanly with cpufreq_park=1 and thermal ceilings. */
    reset(1);
    annibale_cpufreq_init();
    busy_now = 100;
    run(2);
    assert(park_parked(1));
    struct sysctl_req lreq = { .value = 1 };
    assert(launch_boost_enable_sysctl(NULL, NULL, 0, &lreq) == 0);
    mock_lb_refs = 0; mock_lb_placed_cpu = -1; mock_lb_unplaced = 0; mock_lb_stopped = 0;
    thread_t fake_main = (thread_t)(uintptr_t)0x5100;
    task_t fake_task = (task_t)(uintptr_t)0x6100;
    annibale_launch_boost_exec("/Applications/Preferences.app/Preferences", 0x100u, false, fake_main, fake_task);
    assert(mock_lb_refs == 1 && wakeups >= 1);
    run(1);
    assert(!park_parked(1) && (mock_lb_placed_cpu == 2 || mock_lb_placed_cpu == 3));
    /* Thermal emergency (95 C) immediately unplaces thread, re-parks cluster 1, and restores thermal ceiling priority. */
    temp_now = 950;
    run(2);
    assert(mock_lb_placed_cpu == -1 && mock_lb_unplaced == 1 && mock_lb_refs == 0 && park_parked(1));
    assert(perf_domain[1].cap == 0);
    topology = (ml_topology_info_t){ 2, { { 0x10100 }, { 0x10000 } } };

    /* P-PERF rush hold: no 4 ms sawtooth, no drop during active overrun, non-rush >= rush not poisoned, 95 C immediate. */
    reset(1);
    annibale_cpufreq_init();
    run(6);
    assert(now_mhz() == 1017);
    tick_step_ns = 4000000ULL;
    wi_rush_until = now_ns + 5000000ULL;
    run(1); assert(now_mhz() == 2438 && perf_domain[1].rushed);
    wi_rush_until = 0;
    run(4); assert(now_mhz() == 2438 && last_tick_ms <= 20);      /* held across 16 ms (< RUSH_HOLD_MS = 20 ms) */
    run(1); assert(now_mhz() == 1017 && !perf_domain[1].rushed); /* drops cleanly at 20 ms (<< 200 ms DOWN_MS) */
    run(1); assert(last_tick_ms == 50);                          /* returns to TICK_MS = 50 ms once rush drops */
    wi_rush_until = now_ns + 5000000ULL;
    run(1); assert(now_mhz() == 2438 && perf_domain[1].rushed);
    wi_rush_until = 0; wi_overrun_until = now_ns + 40000000ULL; perf_domain[1].boost = 4; overrun_levels = 1;
    run(6); assert(now_mhz() == 2438 && perf_domain[1].rushed);  /* !overrun_boost blocks rush drop to push=5 (2246) */
    wi_overrun_until = 0;
    run(1); assert(now_mhz() == 2246 && !perf_domain[1].rushed); /* drops once overrun clears (elapsed >= 20 ms) */
    wi_rush_until = now_ns + 20000000ULL; wi_overrun_until = now_ns + 40000000ULL; overrun_levels = 0;
    run(1); assert(now_mhz() > 2438 && !perf_domain[1].rushed);  /* overrun >= rush never poisons pd->rushed */
    temp_now = 950;
    run(1); assert(now_mhz() == 1017 && !perf_domain[1].rushed); /* 95 C thermal cut overrides immediately */
    temp_now = 400; wi_overrun_until = 0; overrun_levels = 0; tick_step_ns = 50000000ULL;

    puts("annibale cpufreq: ok");
    return 0;
}
'''

with tempfile.TemporaryDirectory() as tmp:
    c = Path(tmp) / "t.c"
    exe = Path(tmp) / "t"
    c.write_text(head + block + tail)
    subprocess.run([
        "cc", "-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
        "-Wno-unused-function", "-fsanitize=address,undefined",
        "-fno-sanitize-recover=all", "-o", str(exe), str(c),
    ], check=True)
    subprocess.run([str(exe)], check=True)
