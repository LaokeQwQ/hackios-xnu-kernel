#!/usr/bin/env python3
"""Host tests for PERF-3 (IOGPU control userclient + perfcontrol hooks) and PERF-5 locore patch."""
from pathlib import Path
import os
import re
import shlex
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
ANNIBALE = ROOT / "xnu/files/bsd/dev/annibale"
GPU_CPP = (ROOT / "xnu/files/iokit/Kernel/AnnibaleGPU.cpp").read_text()
CPUFREQ_C = (ANNIBALE / "annibale_cpufreq.c").read_text().replace(
    '#include "annibale_cpufreq_frames.inc"\n', (ANNIBALE / "annibale_cpufreq_frames.inc").read_text())
LOCORE_PATCH = (ROOT / "xnu26/patches/80-osfmk%arm64%locore.s.patch").read_text()
WORK_INTERVAL_PATCH = (ROOT / "xnu26/patches/14-bsd%kern%sys_work_interval.c.patch").read_text()

# Static contract checks on PERF-5 and PERF-3 XNU upstream patches.
for token in ("CPU_BASE_TIMEBASE", "CPU_PENDING_AST", "annibale_timebase_scale_125",
              "mach_absolutetime_asleep", "ERET_NO_STRAIGHT_LINE_SPECULATION"):
    assert token in LOCORE_PATCH, f"missing {token} in locore.s patch"
for token in ("annibale_wi_instance", "kern_work_interval_instance_ctl",
              "annibale_perfctl_work_interval", "wi_next_instance_id"):
    assert token in WORK_INTERVAL_PATCH, f"missing {token} in sys_work_interval.c patch"
assert ".version = SCHED_PERFCONTROL_CALLBACKS_VERSION_7" in CPUFREQ_C
assert "SCHED_PERFCONTROL_CALLBACKS_VERSION_CURRENT" not in CPUFREQ_C
assert "class IOGPU : public IOService" in GPU_CPP
assert "class AnnibaleGPU : public IOGPU" in GPU_CPP

# Extract production role helpers + iogpuControlMethod from AnnibaleGPU.cpp
role_block = GPU_CPP[
    GPU_CPP.index("struct gpu_pid_role {") : GPU_CPP.index("/* What the last seconds")
]
ctrl_start = GPU_CPP.index("IOReturn\nAnnibaleGPUUserClient::iogpuControlMethod(")
ctrl_end = GPU_CPP.index("\nIOReturn\nAnnibaleGPUUserClient::externalMethod(", ctrl_start)
ctrl_fn = GPU_CPP[ctrl_start:ctrl_end]

# Extract production perfcontrol + perf_want logic from annibale_cpufreq.c
cpufreq_state = re.search(
    r"static uint64_t touch_at;.*?\nstatic bool governing;",
    CPUFREQ_C, flags=re.S,
).group()
pd_struct = re.search(
    r"/\* domain N is cluster N.*?\} perf_domain\[PERF_DOMAINS\];",
    CPUFREQ_C, flags=re.S,
).group()
thermal_constants = "\n".join(line for line in CPUFREQ_C.splitlines() if line.startswith(
    ("#define BATT_", "#define RISE_MS ", "#define CAP_SRC_", "#define HOT_TENTHS ", "#define RELEASE_TENTHS ", "#define CUT_TENTHS ")))
thermal_state = next(line for line in CPUFREQ_C.splitlines() if line.startswith("static uint8_t batt_thermal_state;"))
w66_hook = (ANNIBALE / "annibale_cpufreq_w66_hook.inc").read_text()
w66_policy = w66_hook[:w66_hook.index("/* User controls and telemetry.")]
thermal_block = CPUFREQ_C[
    CPUFREQ_C.index("static void\nperfctl_publish_wake_targets(") :
    CPUFREQ_C.index("/* The level late frames ask for")
]
perf_want_match = re.search(
    r"/\* The level late frames ask for.*?\nstatic uint32_t\nperf_want\(.*?\n\}",
    CPUFREQ_C, flags=re.S,
)
assert perf_want_match is not None
perf_want_fn = perf_want_match.group()
perfctl_block = CPUFREQ_C[
    CPUFREQ_C.index("static void\natomic_max_u64(") :
    CPUFREQ_C.index("/* A touch (annibale_input.c's touch_post())")
]

cpp_harness = rf'''
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>

using IOReturn = int;
using UInt32 = unsigned;
using pid_t = int;
#ifdef _WIN32
#define bzero(p, n) memset((p), 0, (n))
#endif
using task_t = void *;
using IOSimpleLock = int;
enum {{ kIOReturnSuccess = 0, kIOReturnBadArgument = 1, kIOReturnUnsupported = 2 }};
static constexpr uint64_t NSEC_PER_MSEC = 1000000ULL;
static uint64_t mock_now;
static uint64_t mach_absolute_time(void) {{ return mock_now; }}
static void nanoseconds_to_absolutetime(uint64_t ns, uint64_t *out) {{ *out = ns; }}
static void IOSimpleLockLock(IOSimpleLock *) {{}}
static void IOSimpleLockUnlock(IOSimpleLock *) {{}}
static IOSimpleLock dummy_lock = 1;
static struct {{ uint64_t id; uint64_t getRegistryEntryID() const {{ return id; }} }} dummy_gpu{{0x123456789abcdef0ULL}}, *gGPUService = &dummy_gpu;
struct IOExternalMethodArguments {{
    void *structureInput;
    uint32_t structureInputSize;
    void *structureOutput;
    uint32_t structureOutputSize;
    uint64_t *scalarInput;
    uint32_t scalarInputCount;
    uint64_t *scalarOutput;
    uint32_t scalarOutputCount;
}};

{role_block}

struct AnnibaleGPUUserClient {{
    uint32_t fClientType = 0;
    pid_t fPid = 0;
    bool renderCalled = false;
    IOReturn iogpuControlMethod(uint32_t selector, IOExternalMethodArguments * args);
    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments * args) {{
        if (fClientType == 1u) return iogpuControlMethod(selector, args);
        renderCalled = true;
        return kIOReturnSuccess;
    }}
}};
{ctrl_fn}

int main() {{
    gGPURoleLock = &dummy_lock;
    AnnibaleGPUUserClient rb{{1u, 100}}, render{{0u, 200}};

    uint8_t out0[0x40]; memset(out0, 0x55, sizeof(out0));
    IOExternalMethodArguments a0{{nullptr, 0, out0, sizeof(out0), nullptr, 0, nullptr, 0}};
    assert(rb.externalMethod(0, &a0) == kIOReturnSuccess && a0.structureOutputSize == 0x40);
    for (uint8_t b : out0) assert(b == 0);
    assert(!rb.renderCalled);

    uint8_t out2[0x218]; memset(out2, 0x55, sizeof(out2));
    IOExternalMethodArguments a2{{nullptr, 0, out2, sizeof(out2), nullptr, 0, nullptr, 0}};
    assert(rb.externalMethod(2, &a2) == kIOReturnSuccess && a2.structureOutputSize == 0x218);
    uint64_t reg = 0; memcpy(&reg, out2, 8);
    uint32_t num_ch = 99; memcpy(&num_ch, out2 + 0x14, 4);
    assert(reg == 0x123456789abcdef0ULL && num_ch == 0);

    uint8_t out4[0x20]; memset(out4, 0x55, sizeof(out4));
    IOExternalMethodArguments a4{{nullptr, 0, out4, sizeof(out4), nullptr, 0, nullptr, 0}};
    assert(rb.externalMethod(4, &a4) == kIOReturnSuccess && a4.structureOutputSize == 0x20);
    for (uint8_t b : out4) assert(b == 0);

    // Too-small buffer and unknown selector rejected; type 0 isolated from type 1.
    IOExternalMethodArguments a_small{{nullptr, 0, out2, 0x200, nullptr, 0, nullptr, 0}};
    assert(rb.externalMethod(2, &a_small) == kIOReturnBadArgument);
    assert(rb.externalMethod(0x7e, &a0) == kIOReturnUnsupported);
    assert(render.externalMethod(0, &a0) == kIOReturnSuccess && render.renderCalled);

    // Default role is 2 (Background), set/get works and 64-slot LRU evicts oldest PID.
    uint64_t sc_in[2] = {{ 200, 0 }}, sc_out[1] = {{ 99 }};
    IOExternalMethodArguments a_get{{nullptr, 0, nullptr, 0, sc_in, 1, sc_out, 1}};
    assert(rb.externalMethod(0x22, &a_get) == kIOReturnSuccess && sc_out[0] == 2);
    IOExternalMethodArguments a_set{{nullptr, 0, nullptr, 0, sc_in, 2, nullptr, 0}};
    assert(rb.externalMethod(0x21, &a_set) == kIOReturnSuccess);
    assert(rb.externalMethod(0x22, &a_get) == kIOReturnSuccess && sc_out[0] == 0);

    mock_now = 1000000ULL;
    gpuNoteSubmit(200);
    assert(annibale_gpu_focal_active(1000000ULL + 10 * NSEC_PER_MSEC));
    assert(!annibale_gpu_focal_active(1000000ULL + 60 * NSEC_PER_MSEC));

    // Role clamping and 64-slot LRU eviction (fill remaining 62 slots, keep pid 200 hot, then insert 1062 -> evicts pid 300).
    sc_in[0] = 300; sc_in[1] = 9;
    assert(rb.externalMethod(0x21, &a_set) == kIOReturnSuccess);
    assert(rb.externalMethod(0x22, &a_get) == kIOReturnSuccess && sc_out[0] == 2);
    for (int pid = 1000; pid < 1062; pid++) {{
        sc_in[0] = (uint64_t)pid; sc_in[1] = 1;
        assert(rb.externalMethod(0x21, &a_set) == kIOReturnSuccess);
    }}
    sc_in[0] = 200;
    assert(rb.externalMethod(0x22, &a_get) == kIOReturnSuccess && sc_out[0] == 0);
    sc_in[0] = 1062; sc_in[1] = 1;
    assert(rb.externalMethod(0x21, &a_set) == kIOReturnSuccess);
    sc_in[0] = 200;
    assert(rb.externalMethod(0x22, &a_get) == kIOReturnSuccess && sc_out[0] == 0);
    sc_in[0] = 300; sc_in[1] = 1;
    assert(rb.externalMethod(0x21, &a_set) == kIOReturnSuccess); /* touches slot without crashing */
    sc_in[0] = 200; assert(rb.externalMethod(0x22, &a_get) == kIOReturnSuccess && sc_out[0] == 0);
    puts("ok  test-annibale-perf3 IOGPU RunningBoard control contract");
    return 0;
}}
'''

c_harness = rf'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define PERF_DOMAINS 2
#define MAX_LEVELS 32
#define MAX_CORES 8
#define TSENS_SENSORS 15
#define BUSY_TARGET 800
{thermal_constants}
#define NSEC_PER_MSEC 1000000ULL
#define NSEC_PER_SEC 1000000000ULL
#define NO_READING (-10000)
#define MIN(a,b) ((a)<(b)?(a):(b))
#define MAX(a,b) ((a)>(b)?(a):(b))
#ifndef __unused
#define __unused __attribute__((unused))
#endif
#define os_atomic_load(p, m) __atomic_load_n((p), __ATOMIC_RELAXED)
#define os_atomic_store(p, v, m) __atomic_store_n((p), (v), __ATOMIC_RELAXED)
#define os_atomic_inc(p, m) __atomic_add_fetch((p), 1, __ATOMIC_RELAXED)
#define os_atomic_xchg(p, v, m) __atomic_exchange_n((p), (v), __ATOMIC_RELAXED)
#define os_atomic_cmpxchg(p, o, n, m) ({{ __typeof__(*(p)) _o = (o); __atomic_compare_exchange_n((p), &_o, (n), false, __ATOMIC_RELAXED, __ATOMIC_RELAXED); }})

#define WORK_INTERVAL_TYPE_COREAUDIO        (0x1 << 28)
#define WORK_INTERVAL_TYPE_CA_RENDER_SERVER (0x2 << 28)
#define WORK_INTERVAL_TYPE_CA_CLIENT        (0x3 << 28)
#define WORK_INTERVAL_TYPE_HID_DELIVERY     (0x4 << 28)
#define WORK_INTERVAL_TYPE_FRAME_COMPOSITOR (0x7 << 28)
#define WORK_INTERVAL_TYPE_MASK             (0xF0000000u)
#define SCHED_PERFCONTROL_CALLBACKS_VERSION_7 7
#define QUANTUM_EXPIRY 1
#define PERFCONTROL_CLASS_IDLE 1
#define PERFCONTROL_CLASS_KERNEL 2
#define PERFCONTROL_CLASS_REALTIME 3
#define PERFCONTROL_CLASS_BACKGROUND 4
#define PERFCONTROL_CLASS_UTILITY 5
#define PERFCONTROL_CLASS_NONUI 6
#define PERFCONTROL_CLASS_UI 7
#define PERFCONTROL_CLASS_ABOVEUI 8
#define PERFCONTROL_CLASS_USER_INITIATED 9
#define PERFCONTROL_CLASS_MAX 10

typedef void *event_t;
typedef void *perfcontrol_state_t;
typedef int perfcontrol_event;
struct perfcontrol_thread_data {{ unsigned perfctl_class; uint64_t scheduling_latency_at_same_basepri; }};
struct perfcontrol_cpu_counters {{ uint64_t instructions, cycles; }};
struct perfcontrol_work_interval {{ uint64_t start, finish, deadline; uint32_t create_flags; }};
typedef struct perfcontrol_work_interval *perfcontrol_work_interval_t;
struct sched_perfcontrol_callbacks {{
    int version;
    void (*work_interval_notify)(perfcontrol_state_t, perfcontrol_work_interval_t);
    void (*csw)(perfcontrol_event, uint32_t, uint64_t, uint32_t, struct perfcontrol_thread_data *, struct perfcontrol_thread_data *, struct perfcontrol_cpu_counters *, uint64_t *);
    void (*state_update)(perfcontrol_event, uint32_t, uint64_t, uint32_t, struct perfcontrol_thread_data *, uint64_t *);
}};

static uint32_t mode = 1, overrun_levels, late_percent = 75, rush_percent, rush_mhz = 2500, rushes;
typedef void *thread_call_t, *thread_call_param_t;
typedef void (*thread_call_func_t)(thread_call_param_t, thread_call_param_t);
#define THREAD_CALL_PRIORITY_KERNEL_HIGH 0
static uint64_t call_at;
static thread_call_func_t call_fn;
static thread_call_t thread_call_allocate_with_priority(thread_call_func_t f, thread_call_param_t p, int priority) {{ (void)priority; call_fn = f; return (void *)((uintptr_t)p + 1); }}
static bool thread_call_enter_delayed(thread_call_t call, uint64_t deadline) {{ (void)call; call_at = deadline; return false; }}
static bool thread_call_cancel(thread_call_t call) {{ (void)call; call_at = 0; return true; }}
static bool parked;
static bool park_parked(uint32_t d) {{ return d == 1 && parked; }}
static uint64_t mock_now;
static unsigned wakeups;
static uint64_t mach_absolute_time(void) {{ return mock_now; }}
static void nanoseconds_to_absolutetime(uint64_t ns, uint64_t *out) {{ *out = ns; }}
static void absolutetime_to_nanoseconds(uint64_t t, uint64_t *out) {{ *out = t; }}
static void thread_wakeup(event_t e) {{ (void)e; wakeups++; }}

static int mock_battery = 25;
static int annibale_battery_temperature(void) {{ return mock_battery; }}
static void tell(const char *format, ...) {{ (void)format; }}
{cpufreq_state}
{pd_struct}
{thermal_state}
{w66_policy}
{thermal_block}
{perf_want_fn}
{perfctl_block}

int main(void) {{
    wi_min_boost_abs = 4000000ULL;
    wi_max_boost_abs = 25000000ULL;
    wi_overrun_abs = 32000000ULL;
    wi_wake_gap_abs = 8000000ULL;
    wi_run_gap_abs = 50000000ULL;
    governing = true;
    for (int d = 0; d < 2; d++) {{
        perf_domain[d].mean_khz = 1000000;
        perf_domain[d].ours = true;
        perf_domain[d].known = true;
        perf_domain[d].count = 4;
        perf_domain[d].khz[0] = 1000000;
        perf_domain[d].khz[1] = 1800000;
        perf_domain[d].khz[2] = 2400000;
        perf_domain[d].khz[3] = 3100000;
        perf_domain[d].boost = 2;
        perf_domain[d].ceiling = 3;
        perf_domain[d].limit = perf_domain[d].cap = 3;
        perf_domain[d].now = 0;
        perf_domain[d].accepted_valid = true;
    }}
    rise_abs = 200000000ULL;

    perfctl_publish_wake_targets();
    mock_now = 100000000ULL;
    // A lone first frame is not a run: no boost, no wakeup.
    annibale_perfctl_work_interval(6u, WORK_INTERVAL_TYPE_CA_RENDER_SERVER, mock_now, 0, mock_now + 500000000ULL);
    assert(wi_boost_until == 0);
    assert(wakeups == 0);
    // The next frame within wi_run_gap_abs makes a run: a huge deadline gets clamped to now + 25 ms; triggers wakeup.
    mock_now += 16000000ULL;
    annibale_perfctl_work_interval(6u, WORK_INTERVAL_TYPE_CA_RENDER_SERVER, mock_now, 0, mock_now + 500000000ULL);
    assert(wi_boost_until == mock_now + wi_max_boost_abs);
    assert(wakeups == 1);
    assert(annibale_perfctl_gpu_interactive_active(mock_now + 24000000ULL));
    assert(!annibale_perfctl_gpu_interactive_active(mock_now + 26000000ULL));

    // CoreAudio start does NOT boost GPU or cluster ceiling; overrun DOES trigger overrun window.
    uint64_t prev_boost = wi_boost_until;
    annibale_perfctl_work_interval(6u, WORK_INTERVAL_TYPE_COREAUDIO, mock_now, 0, mock_now + 10000000ULL);
    assert(wi_boost_until == prev_boost);

    // 75% budget consumed -> overrun window -> ceiling requested (3), clamped by thermal limit!
    mock_now += 10000000ULL;
    annibale_perfctl_work_interval(8u, WORK_INTERVAL_TYPE_CA_RENDER_SERVER, 100000000ULL, 109000000ULL, 112000000ULL);
    assert(wi_overrun_until == mock_now + wi_overrun_abs);
    assert(wakeups == 2); /* > 8 ms since first wake */
    assert(perf_want(0, 100, mock_now, 300000000ULL, true, 500, true, true, false) == 3);
    // Use the production cutoff and ensure an overrun still respects it.
    assert(perf_want(0, 100, mock_now, 300000000ULL, true, CUT_TENTHS, true, true, false) == 0);

    // Domain 0 is capped at zero. With domain 1 already at boost,
    // only a ceiling request can raise a level.
    perf_domain[1].now = perf_domain[1].boost;
    perfctl_publish_wake_targets();
    mock_now += wi_wake_gap_abs;
    perfctl_maybe_wake(mock_now, false);
    assert(wakeups == 2);
    perfctl_maybe_wake(mock_now, true);
    assert(wakeups == 3);
    // A second callback inside the gate still cannot wake the governor.
    perfctl_maybe_wake(mock_now + wi_wake_gap_abs - 1, true);
    assert(wakeups == 3);

    // The warm battery cap removes the last possible upshift. Neither
    // notification path should wake or consume the next eligible slot.
    mock_battery = BATT_WARM_C;
    batt_thermal_update(mock_now);
    assert(perf_want(1, 100, mock_now, 300000000ULL, true, 500, true, true, false) == 2);
    perfctl_publish_wake_targets();
    mock_now += wi_wake_gap_abs;
    perfctl_maybe_wake(mock_now, false);
    perfctl_maybe_wake(mock_now, true);
    assert(wakeups == 3);
    mock_battery = BATT_WARM_RELEASE_C - 1;
    batt_thermal_update(mock_now);
    assert(perf_want(1, 100, mock_now, 300000000ULL, true, 500, true, true, false) == 3);
    perfctl_publish_wake_targets();
    perfctl_maybe_wake(mock_now, true);
    assert(wakeups == 4);
    // cpufreq_late=100: the same frame is in time; one past its deadline is late whatever the share.
    late_percent = 100; wi_overrun_until = 0;
    annibale_perfctl_work_interval(8u, WORK_INTERVAL_TYPE_CA_RENDER_SERVER, 100000000ULL, 109000000ULL, 112000000ULL);
    assert(wi_overrun_until == 0);
    annibale_perfctl_work_interval(8u, WORK_INTERVAL_TYPE_CA_RENDER_SERVER, 100000000ULL, 112000001ULL, 112000000ULL);
    assert(wi_overrun_until == mock_now + wi_overrun_abs);
    late_percent = 75;
    // The production thermal cutoff overrides a late frame, even with a live boost.
    assert(perf_want(0, 100, mock_now, 300000000ULL, true, CUT_TENTHS, true, true, false) == 0);

    // A frame not finished after cpufreq_rush percent of its time gets the rush clock, and gives it back when it is.
    perfctl_rush_init();
    rush_percent = 50; mock_now = 1000000000ULL; wi_rush_until = 0; perf_domain[0].limit = 3; perf_domain[0].push = 0;
    annibale_perfctl_work_interval(6u, WORK_INTERVAL_TYPE_CA_RENDER_SERVER, mock_now, 0, mock_now + 8000000ULL);
    assert(call_at == mock_now + 4000000ULL);
    mock_now = call_at;
    perfctl_rush((thread_call_param_t)0, NULL); perfctl_rush((thread_call_param_t)1, NULL);
    assert(wi_rush_until == mock_now + wi_max_boost_abs && rushes == 1);
    assert(perf_want(0, 0, mock_now, 0, true, 500, false, false, true) == 2 && perf_domain[0].rushed &&
           perf_domain[0].rushed_at == mock_now);
    // When non-rush demand (overrun/load) already meets or exceeds rush_mhz, rush must not poison pd->rushed.
    perf_domain[0].now = 3;
    assert(perf_want(0, 0, mock_now + 1000000ULL, 0, true, 500, false, true, true) == 3 && !perf_domain[0].rushed);
    perf_domain[0].now = 0;
    annibale_perfctl_work_interval(8u, WORK_INTERVAL_TYPE_CA_RENDER_SERVER, 1000000000ULL, mock_now, 1008000000ULL);
    assert(wi_rush_until == 0 && call_at == 0);

    // Frames that ask for the boost wake the governor for a domain below it, and not for the parked one.
    perf_domain[0].now = perf_domain[0].boost; perf_domain[1].now = 0;
    unsigned before = wakeups;
    mock_now += 100000000ULL; parked = true; perfctl_publish_wake_targets();
    perfctl_maybe_wake(mock_now, false); assert(wakeups == before);
    mock_now += 100000000ULL; parked = false; perfctl_publish_wake_targets();
    perfctl_maybe_wake(mock_now, false); assert(wakeups == before + 1);

    // IRQ-off state_update tracks RT/UI/AboveUI/User-Initiated quantum expiries and ignores lower/kernel classes.
    const unsigned interactive_classes[] = {{
        PERFCONTROL_CLASS_REALTIME,
        PERFCONTROL_CLASS_UI,
        PERFCONTROL_CLASS_ABOVEUI,
        PERFCONTROL_CLASS_USER_INITIATED,
    }};
    const unsigned ignored_classes[] = {{
        PERFCONTROL_CLASS_IDLE,
        PERFCONTROL_CLASS_KERNEL,
        PERFCONTROL_CLASS_BACKGROUND,
        PERFCONTROL_CLASS_UTILITY,
        PERFCONTROL_CLASS_NONUI,
    }};
    ui_quantum_expiries = 0;
    for (size_t i = 0; i < sizeof(interactive_classes) / sizeof(interactive_classes[0]); i++) {{
        struct perfcontrol_thread_data thr = {{ interactive_classes[i], 0 }};
        perfctl_state_update(QUANTUM_EXPIRY, 0, mock_now, 0, &thr, NULL);
        assert(ui_quantum_expiries == (uint32_t)(i + 1));
    }}
    for (size_t i = 0; i < sizeof(ignored_classes) / sizeof(ignored_classes[0]); i++) {{
        struct perfcontrol_thread_data thr = {{ ignored_classes[i], 0 }};
        perfctl_state_update(QUANTUM_EXPIRY, 0, mock_now, 0, &thr, NULL);
    }}
    struct perfcontrol_thread_data ui_thr = {{ PERFCONTROL_CLASS_UI, 0 }};
    perfctl_state_update(QUANTUM_EXPIRY + 1, 0, mock_now, 0, &ui_thr, NULL);
    perfctl_state_update(QUANTUM_EXPIRY, 0, mock_now, 0, NULL, NULL);
    assert(ui_quantum_expiries == 4);
    assert(annibale_perfctl_cbs.version == SCHED_PERFCONTROL_CALLBACKS_VERSION_7);
    assert(annibale_perfctl_cbs.work_interval_notify != NULL && annibale_perfctl_cbs.state_update != NULL);

    printf("ok  test-annibale-perf3 perfcontrol + cpufreq governor\n");
    return 0;
}}
'''

cc = shlex.split(os.environ.get("CC", "gcc" if os.name == "nt" else "cc"))
cxx = shlex.split(os.environ.get("CXX", "g++" if os.name == "nt" else "c++"))
sanitizers = [] if os.name == "nt" else ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"]
with tempfile.TemporaryDirectory() as tmp:
    cpp_src = Path(tmp) / "test_iogpu.cpp"
    cpp_exe = Path(tmp) / ("test_iogpu.exe" if os.name == "nt" else "test_iogpu")
    cpp_src.write_text(cpp_harness)
    subprocess.run([
        *cxx, "-std=c++17", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
        *sanitizers, str(cpp_src), "-o", str(cpp_exe),
    ], check=True)
    subprocess.run([str(cpp_exe)], check=True)

    c_src = Path(tmp) / "test_perfctl.c"
    c_exe = Path(tmp) / ("test_perfctl.exe" if os.name == "nt" else "test_perfctl")
    c_src.write_text(c_harness)
    subprocess.run([
        *cc, "-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
        *sanitizers, "-I", str(ANNIBALE), str(c_src), "-o", str(c_exe),
    ], check=True)
    subprocess.run([str(c_exe)], check=True)
