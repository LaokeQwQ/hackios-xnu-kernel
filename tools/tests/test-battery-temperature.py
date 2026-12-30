#!/usr/bin/env python3
"""Compile battery sampling/publication and check temperature, failures, recovery, the charger state and limits."""
import argparse
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
BATTERY = "xnu/files/bsd/dev/annibale/annibale_battery.c"
POLICY = "xnu/files/bsd/dev/annibale/annibale_charger_policy.inc"
MCA = "xnu/files/bsd/dev/annibale/annibale_charger_mca.inc"
HV = "xnu/files/bsd/dev/annibale/annibale_charger_hv.inc"
SMC_HDR = "xnu/files/bsd/dev/annibale/annibale_smc.h"
PROBE_HDR = "xnu/files/bsd/dev/annibale/annibale_charger_probe.h"
USBC_DIAG_HDR = "xnu/files/bsd/dev/annibale/annibale_usbc_diag.h"
ADC5_SYS_HDR = "xnu/files/bsd/sys/annibale_spmi_adc5.h"
ADC5_PMIC_HDR = "xnu/files/bsd/dev/annibale/annibale_pmic_adc5.h"
STATE = "xnu/files/bsd/dev/annibale/annibale_battery_state.c"
IOKIT = "xnu/files/iokit/Kernel/AnnibaleBattery.cpp"
CASES = 65


def function(source, name):
    match = re.search(r"^" + re.escape(name) + r"\(", source, re.M)
    start = match.start()
    opening = source.index("{", start)
    depth, end = 1, opening + 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[start:end]


def source(path, revision):
    if revision:
        return subprocess.check_output(["git", "-C", str(ROOT), "show", f"{revision}:{path}"], text=True)
    return (ROOT / path).read_text()


def poll_as_cpp(text):
    # Match C's promotion of the enum to the unsigned query count in the C++ host harness.
    return text.replace("? MCA_KEPT : queries", "? (unsigned)MCA_KEPT : queries")


def build(revision, work_dir):
    battery = source(BATTERY, revision)
    state = source(STATE, revision)
    iokit = source(IOKIT, revision)
    header = (ROOT / "xnu/files/bsd/sys/annibale_input.h").read_text()
    split_mode = '#include "annibale_charger_policy.inc"' in battery
    has_w62 = '#include "annibale_charger_w62.inc"' in battery
    has_chls = '#include "annibale_smc.h"' in battery
    has_adc5 = '#include <sys/annibale_spmi_adc5.h>' in battery
    has_hv = '#include "annibale_charger_hv.inc"' in battery
    mca_src = source(MCA, revision) if split_mode else ""
    has_usbc_diag = split_mode and '#include "annibale_usbc_diag.h"' in mca_src
    struct = re.search(r"struct annibale_battery_state \{.*?\n\};", header, re.S).group()
    globals_ = re.findall(r"^static (?:int|uint64_t) battery_.*?;", state, re.M)
    defines = re.findall(r"^#define (?:MCA_PROP_|BATTMGR_|MCA_RECENT_NS|MCA_POLLED|VBUS_PRESENT_UV|SHOWN_|CHARGE_|"
                         r"SAMPLE_|GAUGE_MAH_MAX|CHGR_)\w*.*$", battery, re.M)
    if has_w62:
        for name in ("annibale_charger_w62.inc", "annibale_battery_wait.inc"):
            (work_dir / name).write_text(source(Path(BATTERY).with_name(name).as_posix(), revision))
    if split_mode:
        (work_dir / "annibale_charger_policy.inc").write_text(source(POLICY, revision))
        (work_dir / "annibale_charger_mca.inc").write_text(poll_as_cpp(mca_src))
        if has_hv:
            (work_dir / "annibale_charger_hv.inc").write_text(source(HV, revision))
        if has_usbc_diag:
            (work_dir / "annibale_usbc_diag.h").write_text(source(USBC_DIAG_HDR, revision))
        if has_chls:
            (work_dir / "annibale_smc.h").write_text(source(SMC_HDR, revision))
            (work_dir / "annibale_charger_probe.h").write_text(source(PROBE_HDR, revision))
        if has_adc5:
            (work_dir / "sys").mkdir(exist_ok=True)
            (work_dir / "dev" / "annibale").mkdir(parents=True, exist_ok=True)
            (work_dir / "sys" / "annibale_spmi_adc5.h").write_text(source(ADC5_SYS_HDR, revision))
            (work_dir / "dev" / "annibale" / "annibale_pmic_adc5.h").write_text(source(ADC5_PMIC_HDR, revision))
    else:
        mca = [re.search(pattern, battery, re.S | re.M).group() for pattern in (
            r"^struct pmic_mca_request \{.*?\};", r"^enum \{\n\tMCA_VBUS.*?\};",
            r"^static const uint32_t mca_kept\[MCA_KEPT\] = \{.*?\};", r"^enum chgr_state \{.*?\};",
            r"^struct mca_answer \{.*?\};", r"^struct charge_limits \{.*?\};",
            r"^static struct \{\n\tbool     applied_set;.*?\} pmic_glink_state;",
            r"^struct charge_band \{.*?\};", r"^static const struct charge_band charge_bands\[\] = \{.*?\};",
            r"^enum xm_charger_type \{.*?\};", r"^struct charge_input \{.*?\};",
            r"^static const struct charge_input charge_inputs\[XM_TYPES\] = \{.*?\n\};", r"^struct charge_latch \{.*?\};")]
    code = r'''
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#ifndef _WIN32
#include <strings.h>
#endif
#include <string>
#include <map>
#include <vector>
#ifdef __APPLE__
#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOKitLib.h>
#include <IOKit/IOCFUnserialize.h>
#else
#define bzero(p, n) memset((p), 0, (n))
#endif
''' + struct + r'''
static std::map<std::string, uint32_t> properties;
static std::map<std::string, int64_t> properties64;
static std::map<std::string, std::string> string_properties;
static std::map<std::string, bool> flags;
struct OSObject { virtual ~OSObject() {} void release() const { delete this; } };
struct OSSymbol : OSObject { std::string value; static OSSymbol *withCString(const char *s) { auto p = new OSSymbol; p->value = s; return p; } };
struct OSString : OSObject { std::string value; static OSString *withCString(const char *s) { auto p = new OSString; p->value = s ? s : ""; return p; } };
struct OSNumber : OSObject {
    uint32_t value; int64_t value64; unsigned width;
    static OSNumber *withNumber(unsigned long long n, unsigned bits) {
        assert(bits == 32 || bits == 64); auto p = new OSNumber; p->value = (uint32_t)n; p->value64 = (int64_t)n; p->width = bits; return p;
    }
};
struct OSArray : OSObject {
    std::vector<uint32_t> numbers;
    static OSArray *withCapacity(unsigned) { return new OSArray; }
    void setObject(OSObject *v) { if (auto *n = dynamic_cast<OSNumber *>(v)) numbers.push_back(n->value); }
};
struct OSData : OSObject {
    std::vector<uint8_t> bytes;
    static OSData *withBytes(const void *b, unsigned len) {
        auto p = new OSData; if (b && len) p->bytes.assign((const uint8_t *)b, (const uint8_t *)b + len); return p;
    }
};
static OSObject false_object, true_object;
struct OSDictionary : OSObject {
    std::map<std::string, uint32_t> numbers; std::map<std::string, std::string> strings;
    std::map<std::string, std::vector<uint32_t>> arrays; std::map<std::string, std::vector<uint8_t>> datas;
    std::map<std::string, OSDictionary> children;
    static OSDictionary *withCapacity(unsigned) { return new OSDictionary; }
    void setObject(const char *k, OSObject *v) {
        if (v == &false_object || v == &true_object) numbers[k] = v == &true_object;
        else if (auto *n = dynamic_cast<OSNumber *>(v)) numbers[k] = n->value;
        else if (auto *s = dynamic_cast<OSString *>(v)) strings[k] = s->value;
        else if (auto *a = dynamic_cast<OSArray *>(v)) arrays[k] = a->numbers;
        else if (auto *data = dynamic_cast<OSData *>(v)) datas[k] = data->bytes;
        else if (auto *d = dynamic_cast<OSDictionary *>(v)) children[k] = *d;
    }
    size_t count() const { return numbers.size() + strings.size() + arrays.size() + datas.size() + children.size(); }
};
static std::map<std::string, OSDictionary> dict_properties;
static bool published_dictionaries;
#define kOSBooleanFalse (&false_object)
#define kOSBooleanTrue (&true_object)
#define OSSafeReleaseNULL(p) do { if (p) { (p)->release(); (p) = nullptr; } } while (0)
#define kIOPMPSAmperageKey "Amperage"
#define kIOPMPSAdapterDetailsWattsKey "Watts"
#define kIOPMPSAdapterDetailsAmperageKey "Current"
#define kIOPMPSAdapterDetailsVoltage "AdapterVoltage"
#define kIOPMPSAdapterDetailsFamilyKey "FamilyCode"
#define kIOPMPSAdapterDetailsKey "AdapterDetails"
#ifndef NSEC_PER_SEC
#define NSEC_PER_SEC 1000000000ULL
#endif
static uint64_t mach_absolute_time();
static void absolutetime_to_nanoseconds(uint64_t abs, uint64_t *ns);
class AnnibaleBattery {
public:
    void number(const char *, long long); void number64(const char *, long long); void string(const char *, const char *);
    void dicts(int32_t); void dicts(int32_t, bool, bool);
    void dicts(const annibale_battery_state *, int, long long, bool, bool);
    void placeholders(void); void report(const annibale_battery_state *);
    void flag(const char *key, bool value) { flags[key] = value; }
    void object(const char *key, OSObject *v) { if (auto *d = dynamic_cast<OSDictionary *>(v)) dict_properties[key] = *d; }
    void setPSProperty(const OSSymbol *key, OSObject *v) {
        if (auto *n = dynamic_cast<OSNumber *>(v)) { properties[key->value] = n->value; if (n->width == 64) properties64[key->value] = n->value64; }
        else if (auto *s = dynamic_cast<OSString *>(v)) string_properties[key->value] = s->value;
    }
    void setBatteryInstalled(bool v) { flags["BatteryInstalled"] = v; }
    void setExternalConnected(bool v) { flags["ExternalConnected"] = v; }
    void setExternalChargeCapable(bool) {} void setIsCharging(bool v) { flags["IsCharging"] = v; }
    void setCurrentCapacity(unsigned v) { properties["CurrentCapacity"] = v; }
    void setMaxCapacity(unsigned v) { properties["MaxCapacity"] = v; }
    void setVoltage(unsigned) {} void setAmperage(int) {} void setCycleCount(unsigned v) { properties["CycleCount"] = v; }
    void updateStatus() { published_dictionaries = dict_properties.count("BatteryData") && dict_properties.count("ChargerData"); }
};
typedef uint32_t clock_sec_t; typedef uint32_t clock_usec_t;
static void clock_get_calendar_microtime(clock_sec_t *s, clock_usec_t *u) { *s = 1700000000u; *u = 0u; }
bool annibale_battery_bypass_active(void); int annibale_battery_soh(void);
''' + "\nvoid\n" + function(iokit, "AnnibaleBattery::number")
    if "AnnibaleBattery::number64(" in iokit:
        code += "\nvoid\n" + function(iokit, "AnnibaleBattery::number64")
    if "AnnibaleBattery::string(" in iokit:
        code += "\nvoid\n" + function(iokit, "AnnibaleBattery::string")
    code += "\nstatic unsigned\n" + function(iokit, "family_code")
    if "set_u32(" in iokit:
        code += "\nstatic void\n" + function(iokit, "set_u32")
    if "set_data(" in iokit:
        code += "\nstatic void\n" + function(iokit, "set_data")
    if "set_str(" in iokit:
        code += "\nstatic void\n" + function(iokit, "set_str")
    if "AnnibaleBattery::dicts(" in iokit:
        code += "\nvoid\n" + function(iokit, "AnnibaleBattery::dicts")
        code += "\nvoid\n" + function(iokit, "AnnibaleBattery::placeholders")
    code += "\nvoid\n" + function(iokit, "AnnibaleBattery::report")
    code += r'''
static annibale_battery_state published;
static unsigned reports;
static void AnnibaleBatteryReport(const void *p, unsigned size) {
    assert(size == sizeof(published));
    published = *(const annibale_battery_state *)p;
    assert(published.size == size);
    AnnibaleBattery battery; battery.report(&published); reports++;
}
''' + "\n".join(globals_)
    code += "\nint\n" + function(state, "annibale_battery_temperature")
    if "annibale_battery_external(" in state:
        code += "\nint\n" + function(state, "annibale_battery_external")
    else:
        code += "\nint annibale_battery_external(void) { return battery_charger_present; }\n"
    code += "\nvoid\n" + function(state, "annibale_battery_report")
    if '#include "annibale_battery_power.inc"' in battery:
        code += "\n#define HAS_POWER_CAPTURE 1\n"
    if split_mode:
        code += "\n#define SPLIT_CHARGER_STAGE1 1\n"
    if has_w62:
        code += "\n#define HAS_W62 1\n"
    if has_chls:
        code += "\n#define HAS_CHLS_STAGE4 1\n"
    if has_adc5:
        code += "\n#define HAS_ADC5_STAGE2 1\n"
    if has_hv:
        code += "\n#define HAS_HV_STAGE3A 1\n"
    if has_usbc_diag:
        code += "\n#define HAS_OTG_USBC_GUARD 1\n"
    code += r'''
#define SDA 0
#define SCL 1
#define OUTPUT (1u << 9)
#define TRACE_REGISTERS 4
#define os_atomic_load(p, o) (*(p))
#define LCK_GRP_DECLARE(g, n) int g __attribute__((unused))
#define LCK_MTX_DECLARE(m, g) int m
#define LCK_SLEEP_DEFAULT 0
#define THREAD_UNINT 0
#ifndef NSEC_PER_MSEC
#define NSEC_PER_MSEC 1000000ULL
#endif
#ifndef NSEC_PER_SEC
#define NSEC_PER_SEC 1000000000ULL
#endif
static uint64_t fake_now = 1;      /* one tick a nanosecond */
static uint64_t mach_absolute_time() { return fake_now; }
static void nanoseconds_to_absolutetime(uint64_t ns, uint64_t *abs) { *abs = ns; }
[[maybe_unused]] static void absolutetime_to_nanoseconds(uint64_t abs, uint64_t *ns) { *ns = abs; }
static int glink_lock_depth;
static void lck_mtx_lock(int *m) { if (m) (*m)++; glink_lock_depth++; }
static void lck_mtx_unlock(int *m) {
    assert(glink_lock_depth > 0);
    glink_lock_depth--;
    if (m) { assert(*m > 0); (*m)--; }
}
typedef void *event_t;
static unsigned wakeups, pending_wakeups;
static void thread_wakeup(event_t ev);
[[maybe_unused]] static int lck_mtx_sleep_deadline(int *, int, event_t, int, uint64_t deadline) {
    if (fake_now < deadline) fake_now = deadline;
    return 0;
}
static int battery_only;
[[maybe_unused]] static bool chg_hv_enabled;
static bool battery_soon;
static int battery_trace;
#ifdef HAS_POWER_CAPTURE
static int battery_power_capture;
static void battery_power_sample(uint64_t, unsigned, const annibale_battery_state *) {}
static unsigned usage_complete, usage_gaps;
[[maybe_unused]] static void battery_usage_sample(const annibale_battery_state *s) {
    if (s) usage_complete++; else usage_gaps++;
}
#endif
static uint32_t trace_refused;
static const uint8_t trace_registers[TRACE_REGISTERS] = {0x0a, 0x14, 0x30, 0x32};
static void battery_trace_sample(const uint16_t *, const uint16_t *, const annibale_battery_state *, int,
    uint32_t, uint32_t) {}
''' + "\n".join(defines)
    if split_mode:
        code += '\n#include "annibale_charger_policy.inc"\n'
        if has_chls:
            code += '#include "annibale_smc.h"\n#include "annibale_charger_probe.h"\n'
            code += 'static struct annibale_smc_charge_limit fake_chls;\n'
            code += 'extern "C" void annibale_smc_get_charge_limit(struct annibale_smc_charge_limit *out) { if (out) *out = fake_chls; }\n'
        if has_adc5:
            code += '#include "sys/annibale_spmi_adc5.h"\n'
            code += r'''
struct fake_adc5_slot {
    enum annibale_adc5_err err = ANN_ADC5_ERR_INVAL;
    int32_t temp_mc = 0;
    uint16_t raw_code = 0;
    bool valid = false;
};
static fake_adc5_slot fake_adc5[ANN_ADC5_CHAN_COUNT];
static unsigned fake_adc5_calls;
extern "C" enum annibale_adc5_err annibale_adc5_read(enum annibale_adc5_chan_id id, struct annibale_adc5_reading *out) {
    assert(glink_lock_depth == 0);
    fake_adc5_calls++;
    assert(out != nullptr && (unsigned)id < ANN_ADC5_CHAN_COUNT);
    bzero(out, sizeof(*out));
    out->id = id;
    out->vchan = annibale_adc5_k90_channels[id].vchan;
    out->err = fake_adc5[id].err;
    if (fake_adc5[id].err == ANN_ADC5_OK && fake_adc5[id].valid) {
        out->valid = true;
        out->temp_mc = fake_adc5[id].temp_mc;
        out->raw_code = fake_adc5[id].raw_code;
        out->completed_at = fake_now;
    }
    return fake_adc5[id].err;
}
'''
        code += '#include "annibale_charger_mca.inc"\n'
        if has_hv:
            code += 'static uint64_t adc5_abs_to_ms(uint64_t abs_time);\n'
            code += '#include "annibale_charger_hv.inc"\n'
    else:
        code += "\nstatic int pmic_glink_lock;\n" + "\n".join(mca) + "\n"
    code += r'''
static void thread_wakeup(event_t ev) {
    if (ev == (event_t)&pmic_glink_state.notified) wakeups++;
    else pending_wakeups++;
}
#include "annibale-battery-gauge-fixture.inc"
struct sent { uint32_t opcode, property, value; };
static std::vector<sent> sent_log;
static int record_tx(const void *data, uint32_t len) {
    assert(len == sizeof(pmic_mca_request));
    const pmic_mca_request *request = (const pmic_mca_request *)data;
    uint32_t value = 0;
    memcpy(&value, request->data, sizeof(value));
    sent_log.push_back({request->opcode, request->property, value});
#ifdef SPLIT_CHARGER_STAGE1
    uint32_t reply[70] = {32778u, 1, request->opcode, request->property, 0, request->seq, 0};
    annibale_pmic_glink_rx(reply, sizeof(reply));
#endif
    return 0;
}
'''
    if not split_mode:
        code += "\nvoid\n" + function(battery, "annibale_pmic_glink_set_tx")
        code += "\nstatic void\n" + function(battery, "pmic_glink_mca_send_buf")
        code += "\nstatic void\n" + function(battery, "pmic_glink_mca_send")
        code += "\nstatic unsigned\n" + function(battery, "charge_band_for")
        code += "\nstatic void\n" + function(battery, "charge_limits_for")
        code += "\nstatic void\n" + function(battery, "pmic_glink_write_limits")
        code += "\nstatic void\n" + poll_as_cpp(function(battery, "pmic_glink_poll_and_control"))
        code += "\nvoid\n" + function(battery, "annibale_pmic_glink_rx")
        code += "\nstatic bool\n" + function(battery, "mca_since")
        code += "\nstatic bool\n" + function(battery, "mca_recent")
    code += "\nstatic bool\n" + function(battery, "qbg_read_fallback")
    code += "\nstatic int\n" + function(battery, "shown_percent")
    code += "\nstatic bool\n" + function(battery, "usb_host_link")
    code += "\nstatic bool\n" + function(battery, "external_power")
    code += "\nstatic int32_t\n" + function(battery, "charge_status")
    if '#include "annibale_battery_gauge.inc"' in battery:
        code += "\n#undef SYSCTL_INT\n#define SYSCTL_INT(...)\n"
        code += source("xnu/files/bsd/dev/annibale/annibale_battery_gauge.inc", revision)
    else:
        code += "\nstatic int battery_soh_percent = -1;\nint annibale_battery_soh(void) { return battery_soh_percent; }\nstatic bool\n" + function(battery, "gauge_word")
    if split_mode:
        code += "\nstatic void\n" + function(battery, "sample_note_invalid").replace(
            "pmic_glink_poll_and_control(", "stub_poll_and_control(")
    if "sample_interval(" in battery:
        code += "\nstatic uint32_t\n" + function(battery, "sample_interval")
    if has_w62:
        code += '\n#include "annibale-battery-w62-fixture.inc"\n'
    if has_adc5:
        code += "\nstatic uint64_t\n" + function(battery, "adc5_abs_to_ms")
        code += "\nstatic void\n" + function(battery, "stage2_adc5_observe_unlocked")
    code += "\nstatic bool\n" + function(battery, "sample").replace("pmic_glink_poll_and_control(",
                                                                    "stub_poll_and_control(")
    torch = (ROOT / "xnu/files/bsd/dev/annibale/annibale_torch.c").read_text()
    code += r'''
#define FLASH_INT_RT_STS 0
#define FLASH_STATUS1 1
static bool lit = true;
static const char *spmi_read16(unsigned, uint8_t *, unsigned) { return nullptr; }
static void say(const char *, ...) {}
static void dark_locked() { lit = false; }
'''
    code += "\nstatic bool\n" + function(torch, "battery_too_hot")
    code += "\nstatic bool\n" + function(torch, "watch_locked")
    code += r'''
static int32_t iokit_temperature() {
    assert(properties.count("Temperature") == 1);
    #ifdef __APPLE__
    char xml[100];
    snprintf(xml, sizeof(xml), "<integer size=\"32\">0x%x</integer>", properties["Temperature"]);
    CFStringRef error = nullptr;
    CFTypeRef number = IOCFUnserialize(xml, kCFAllocatorDefault, 0, &error);
    assert(number && !error && CFGetTypeID(number) == CFNumberGetTypeID());
    int result = 0;
    assert(CFNumberGetValue((CFNumberRef)number, kCFNumberIntType, &result));
    CFRelease(number); return result;
    #else
    return (int32_t)properties.at("Temperature");
    #endif
}
static void check_sample(int32_t expected, int degrees) {
    reads = restores = 0;
    const unsigned before = reports;
    const unsigned previous_charging_calls = charging_calls;
    assert(sample());
    assert(reports == before + 1 && restores == 8);
    assert(charging_calls == previous_charging_calls + 1);
    assert(published.temperature_hundredths == expected);
    assert(iokit_temperature() == expected);
    assert(annibale_battery_temperature() == degrees);
    lit = true;
    assert(watch_locked() == (degrees <= 45));
    assert(lit == (degrees <= 45));
}
static void check_failure(unsigned expected_charging_calls = 0) {
#ifdef SPLIT_CHARGER_STAGE1
    expected_charging_calls = 1;    /* every failure exit triggers fail-closed protection (§7.7, §8.2) */
#endif
    reads = restores = 0;
    const unsigned before = reports;
    const unsigned previous_charging_calls = charging_calls;
    const int temperature = annibale_battery_temperature();
    assert(!sample());
    assert(reports == before && restores == 8);
    assert(charging_calls == previous_charging_calls + expected_charging_calls);
#ifdef SPLIT_CHARGER_STAGE1
    assert(!last_limits_given);
#endif
    assert(annibale_battery_temperature() == temperature);
}
static void answer(uint32_t op, uint32_t property, uint32_t result, int32_t value, uint32_t owner = 32778u) {
    deliver_reply(op, property, result, value, owner);
}
static void answer_pdo(int32_t ma) {
    deliver_reply(1, 0x21011, 0, ma);
}
static void usb_link(bool up) {
    dwc3[0x704 / 4] = up ? 0x80000000u : 0;
    dwc3[0x70c / 4] = up ? 0 : 3u << 18;
}
static void gauge(uint16_t rsoc, int16_t ma, uint16_t remaining, uint16_t full) {
    readings[0] = rsoc; readings[2] = (uint16_t)ma; readings[4] = remaining; readings[5] = full;
}
static void check_charger(int external, int status, int percent, bool full, uint32_t icl = 100, uint32_t ichg = 100) {
    readings[3] = 2981; check_sample(2495, 25);
    assert(published.external == external && published.status == status);
    assert(published.percent_hundredths == percent * 100);
    assert(flags["ExternalConnected"] == (external != 0) && flags["AppleRawExternalConnected"] == (external != 0));
    assert(flags["IsCharging"] == (status == 1));
    assert(flags["FullyCharged"] == full);
    assert(properties["AppleRawCurrentCapacity"] == readings[4] && properties["AppleRawMaxCapacity"] == readings[5]);
    assert(last_limits_given && last_limits.enable && last_limits.fv_mv == 4480 && last_limits.iterm_ma == 374);
    assert(last_limits.icl_ma == icl && last_limits.ichg_ma == ichg);
}
static void check_sent(std::vector<sent> expected) {
    assert(sent_log.size() == expected.size());
    for (size_t i = 0; i < expected.size(); i++) {
        assert(sent_log[i].opcode == expected[i].opcode && sent_log[i].property == expected[i].property);
        assert(sent_log[i].value == expected[i].value);
    }
    sent_log.clear();
}
#include "annibale-battery-gauge-cases.inc"
int main(int argc, char **argv) {
    assert(argc == 2);
    const int which = atoi(argv[1]);
    const uint16_t raw[] = {2981, 3081, 3082, 3182, 3187, 2681, 2730, 2331, 3582};
    const int expected[] = {2495, 3495, 3505, 4505, 4555, -505, -15, -4005, 8505};
    const int degrees[] = {25, 35, 35, 45, 46, -5, 0, -40, 85};
    assert(annibale_battery_temperature() == -273 && reports == 0);
    assert(watch_locked());
    {
        AnnibaleBattery boot;
        boot.placeholders();
        if (which == 43) {
            assert(published_dictionaries);
            assert(!properties.count("CycleCount") && !dict_properties.at("BatteryData").numbers.count("CycleCount"));
            assert(!properties.count("CurrentCapacity") && !properties.count("MaxCapacity"));
            assert(!flags.count("BatteryInstalled") && !properties.count("DesignCapacity"));
            assert(!battery_present && battery_soc_percent == -1);
            return 0;
        }
        assert(dict_properties.count("BatteryData") == 1 && dict_properties["BatteryData"].count() > 0);
        assert(dict_properties.count("ChargerData") == 1 && dict_properties["ChargerData"].count() > 0);
        auto &lt_boot = dict_properties["BatteryData"].children["LifetimeData"];
        assert(lt_boot.count() > 0);
        assert(lt_boot.numbers.count("TimeAtHighSoc") == 0);
        assert(lt_boot.datas.count("TimeAtHighSoc") == 1 && lt_boot.datas["TimeAtHighSoc"].size() >= 4);
        assert(dict_properties["ChargerData"].numbers["VacVoltageLimit"] >= 4335 &&
               dict_properties["ChargerData"].numbers["VacVoltageLimit"] <= 4505);
        dict_properties.clear();
        annibale_battery_state rep = {};
        rep.size = sizeof(rep);
        rep.present = 1;
        rep.percent_hundredths = 8000;
        rep.voltage_uv = 4100000;
        rep.cycles = 15;
        boot.report(&rep);
        assert(dict_properties["BatteryData"].numbers["CycleCount"] == 15);
        auto &lt_rep = dict_properties["BatteryData"].children["LifetimeData"];
        assert(lt_rep.count() > 0 && lt_rep.datas["TimeAtHighSoc"].size() >= 4);
        assert(dict_properties["ChargerData"].numbers["VacVoltageLimit"] >= 4335 &&
               dict_properties["ChargerData"].numbers["VacVoltageLimit"] <= 4505);
        properties.clear();
        flags.clear();
        dict_properties.clear();
    }
    if (which >= 44) {
        check_gauge_case(which);
    } else if (which < 9) {
        readings[3] = raw[which]; check_sample(expected[which], degrees[which]);
    } else if (which < 13) {
        const uint16_t invalid[] = {2330, 3583, 0, UINT16_MAX};
        readings[3] = invalid[which - 9]; check_failure();
        readings[3] = 3187; check_sample(4555, 46);
    } else if (which == 13 || which == 14) {
        completed = which == 13 ? 4 : 6; qbg_ok = true;
        readings[3] = 2681; check_sample(-505, -5);
        assert(published.percent_hundredths == 6200 && published.current_ua == -200000);
        assert(published.voltage_uv == 3900000 && published.cycles == -1 && published.design_uah == 0);
        assert(published.full_uah == (which == 13 ? 0 : 6000000));
        assert(published.charge_uah == (which == 13 ? -1 : 3600000));
        completed = 8; check_sample(-505, -5);
        assert(dict_properties["BatteryData"].numbers["CycleCount"] == 10);
        completed = 4; check_sample(-505, -5);
        assert(properties["DesignCapacity"] == readings[6]);
        assert(dict_properties["BatteryData"].numbers["CycleCount"] == 10);
    } else if (which == 15) {
        completed = 4; readings[3] = 3187; check_failure();
        assert(properties.count("Temperature") == 0);
    } else if (which == 16 || which == 17) {
        completed = which == 16 ? 0 : 3; qbg_ok = true;
        check_failure(1); assert(properties.count("Temperature") == 0);
#ifdef SPLIT_CHARGER_STAGE1
        {
            annibale_power_hud hud = {};
            assert(annibale_battery_power_hud(&hud, sizeof(hud)));
            assert(hud.size == 64 && hud.seq >= 1 && (hud.flags & POWER_HUD_FLAG_VALID) == 0);
        }
#endif
        completed = 8; readings[3] = 3187; check_sample(4555, 46);
#ifdef SPLIT_CHARGER_STAGE1
        {
            annibale_power_hud hud = {};
            assert(annibale_battery_power_hud(&hud, sizeof(hud)));
            assert((hud.flags & POWER_HUD_FLAG_VALID) != 0 && hud.temp_c == 46 && hud.vbat_mv == 3900);
        }
#endif
        completed = 0; check_failure(1); assert(iokit_temperature() == 4555);
#ifdef SPLIT_CHARGER_STAGE1
        {
            annibale_power_hud hud = {};
            assert(annibale_battery_power_hud(&hud, sizeof(hud)));
            assert((hud.flags & POWER_HUD_FLAG_VALID) == 0 && (hud.flags & POWER_HUD_FLAG_SUSP_SETTLED) == 0);
        }
#endif
        completed = 8; readings[3] = 2981; check_sample(2495, 25);
    } else if (which == 18) {
        completed = 4; check_failure();
        qbg_ok = true; readings[3] = 3583; check_failure();
    } else if (which == 19) {
        readings[0] = 101; check_failure();
        readings[0] = 60; readings[1] = 2499; check_failure();
        readings[1] = 5001; check_failure();
    } else if (which == 20) {
        const int hundredths[] = {-49, -50, -149, -150, 49, 50, 149, 150};
        const int rounded[] = {0, -1, -1, -2, 0, 1, 1, 2};
        for (unsigned i = 0; i < 8; i++) {
            annibale_battery_state b = {}; b.size = sizeof(b);
            b.temperature_hundredths = hundredths[i]; annibale_battery_report(&b);
            assert(annibale_battery_temperature() == rounded[i]);
            assert(iokit_temperature() == hundredths[i]);
        }
    } else if (which == 21) {
        completed = 0; qbg_ok = true; qbg_soc = 101; check_failure();
        qbg_soc = 65; qbg_mv = 5001; check_failure();
        qbg_ok = false; check_failure();
        assert(properties.count("Temperature") == 0);
    } else if (which == 22) {
        completed = 3; check_failure();
        completed = 4; readings[3] = 3583; check_failure();
        assert(properties.count("Temperature") == 0);
        completed = 8; readings[3] = 3187; check_sample(4555, 46);
    } else if (which == 23) {
        assert(shown_percent(6149, 6397, 96) == 99);
        assert(shown_percent(9699, 10000, 97) == 99 && shown_percent(9700, 10000, 97) == 100);
        assert(shown_percent(6397, 6397, 100) == 100 && shown_percent(7000, 6397, 100) == 100);
        assert(shown_percent(0, 6397, 0) == 0 && shown_percent(1, 10000, 0) == 1);
        assert(shown_percent(3600, 6000, 60) == 62 && shown_percent(50, 0, 55) == 57);
    } else if (which == 24) {
        int32_t v = 0;
        assert(!mca_recent(MCA_VBUS, &v));
        fake_now = 1000; answer(1, 0x20002, 0, 5144000);
        assert(mca_recent(MCA_VBUS, &v) && v == 5144000);
        fake_now += MCA_RECENT_NS; assert(mca_recent(MCA_VBUS, &v));
        fake_now += 1; assert(!mca_recent(MCA_VBUS, &v) && v == 5144000);
        uint64_t before_err __attribute__((unused)) = pmic_glink_state.mca[MCA_VBUS].at;
        answer(1, 0x20002, 3, 0);
        assert(!mca_recent(MCA_VBUS, &v) && v == 5144000);
#ifdef SPLIT_CHARGER_STAGE1
        assert(pmic_glink_state.mca[MCA_VBUS].at == before_err); /* error must not refresh old timestamp */
#endif
        answer(1, 0x20002, 0, 120000); assert(mca_recent(MCA_VBUS, &v) && v == 120000);
        answer(2, 0x2008, 0, 0);
        assert(pmic_glink_state.mca[MCA_INPUT_CURR].written_at == fake_now && pmic_glink_state.mca[MCA_INPUT_CURR].at == 0);
        answer(1, 0x2001, 0, 5); assert(mca_recent(MCA_CHG_STATUS, &v) && v == 5);
        answer(1, 0x20002, 0, 4500000, 32777u);
#ifdef SPLIT_CHARGER_STAGE1
        uint32_t short_message[9] = {32778u, 1, 1, 0x20002, 0, 9, 5000000, 0, 0};
#else
        uint32_t short_message[6] = {32778u, 1, 1, 0x20002, 0, 9};
#endif
        annibale_pmic_glink_rx(short_message, sizeof(short_message));
        answer(1, 0x9999, 0, 1);
        assert(mca_recent(MCA_VBUS, &v) && v == 120000);
    } else if (which == 25) {
        for (bool now : {true, false}) {
            assert(external_power(now, true, 5144000, false, -139000, false));
            assert(!external_power(now, true, 0, false, -400000, true));
            assert(!external_power(now, true, 120000, false, -30000, false));
            assert(external_power(now, true, 0, false, 80000, false));
        }
        assert(external_power(false, false, 0, false, -300000, true) && !external_power(false, false, 0, false, -300000, false));
        assert(external_power(false, false, 0, false, 60000, false) && !external_power(false, false, 0, false, 49000, false));
        assert(!external_power(true, true, 6000, true, 548000, false));
        assert(!external_power(false, true, 5100000, true, -100000, true));
        assert(!external_power(false, false, 0, true, 80000, true));
        assert(external_power(true, true, 5000000, true, -100000, false));
        assert(charge_status(false, -1, 200000, 100) == 2 && charge_status(true, -1, 200000, 95) == 1);
        assert(charge_status(true, -1, -139000, 99) == 3 && charge_status(true, -1, -5000, 100) == 4);
        assert(charge_status(true, -1, 49000, 100) == 4 && charge_status(true, -1, 50000, 100) == 1);
        assert(charge_status(true, 8, 200000, 95) == 1 && charge_status(true, 8, 0, 95) == 3);
        for (int32_t st = 1; st <= 4; st++) {
            assert(charge_status(true, st, -719000, 96) == 1 && charge_status(true, st, 0, 100) == 1);
        }
        const int32_t stopped[] = {0, 5, 6, 7};
        for (int32_t st : stopped) {
            assert(charge_status(true, st, 200000, 99) == 3 && charge_status(true, st, 0, 100) == 4);
            assert(charge_status(false, st, 0, 100) == 2);
        }
        assert(usb_host_link(0x80000000u, 0) && usb_host_link(0x80000004u, 4));
        assert(!usb_host_link(0, 0) && !usb_host_link(0x80000000u, 3u << 18) && !usb_host_link(0x80000000u, 4u << 18));
    } else if (which == 26) {
        usb_link(true); fake_now = 1000; answer(1, 0x20002, 0, 5144000);
        gauge(96, -139, 6149, 6397); check_charger(1, 3, 99, false);
        assert(dict_properties["AdapterDetails"].numbers["FamilyCode"] == 0xe0004000);
#ifdef SPLIT_CHARGER_STAGE1
        /* Unconfirmed contract (no XM type yet) omits unverified Voltage/Current/Watts (§4.2). */
        assert(dict_properties["AdapterDetails"].numbers.count("Watts") == 0);
#endif
        fake_now += 5 * NSEC_PER_SEC; usb_link(false); answer(1, 0x20002, 0, 300000);
        gauge(96, -400, 6140, 6397); check_charger(0, 2, 99, false);
        assert(dict_properties["AdapterDetails"].numbers["FamilyCode"] == 0);
        fake_now += 5 * NSEC_PER_SEC; usb_link(true); answer(1, 0x20002, 0, 5100000);
        gauge(96, 200, 6150, 6397); check_charger(1, 1, 99, false);
    } else if (which == 27) {
        /* the DSP goes quiet with the cable: its last VBUS counts for MCA_RECENT_NS, then nothing does */
        usb_link(true); fake_now = 1000; answer(1, 0x20002, 0, 5144000);
        gauge(96, -139, 6149, 6397); check_charger(1, 3, 99, false);
#ifdef SPLIT_CHARGER_STAGE1
        /* Unknown VBUS after detach must NOT clear an isolated fault latch even after explicit 0 notify. */
        uint32_t f_set[68] = {32778u, 2, 18, MCA_NOTIFY_LPD_STATUS, 1};
        uint32_t f_clr[68] = {32778u, 2, 18, MCA_NOTIFY_LPD_STATUS, 0};
        annibale_pmic_glink_rx(f_set, sizeof(f_set));
        annibale_pmic_glink_rx(f_clr, sizeof(f_clr));
        assert((pmic_glink_state.fault_mask & CHG_FAULT_LPD) != 0);
#endif
        usb_link(false); gauge(96, -400, 6140, 6397);
        fake_now += MCA_RECENT_NS;
#ifdef SPLIT_CHARGER_STAGE1
        readings[3] = 2981; check_sample(2495, 25);
        assert(published.external == 1 && !last_limits.enable && last_limits.input_suspend);
        fake_now += 1;
        readings[3] = 2981; check_sample(2495, 25);
        /* Detached with expired/unknown VBUS: LPD latch MUST remain set! */
        assert(published.external == 0 && (pmic_glink_state.fault_mask & CHG_FAULT_LPD) != 0);
        /* Confirmed low VBUS (<= 4 V) while detached clears the already-resolved LPD latch. */
        answer(1, 0x20002, 0, 100000);
        readings[3] = 2981; check_sample(2495, 25);
        assert(published.external == 0 && (pmic_glink_state.fault_mask & CHG_FAULT_LPD) == 0);
#else
        check_charger(1, 3, 99, false);
        fake_now += 1; check_charger(0, 2, 99, false);
#endif
    } else if (which == 28) {
        usb_link(false); gauge(95, 76, 6080, 6397); check_charger(1, 1, 98, false);
        assert(dict_properties["AdapterDetails"].numbers["FamilyCode"] == 0xe0004004);
        gauge(95, -50, 6080, 6397); usb_link(true); check_charger(1, 3, 98, false);
        usb_link(false); check_charger(0, 2, 98, false);
    } else if (which == 30) {
        const unsigned bands[] = {7, 6, 9, 10, 3, 0, 1, 1};
        const int32_t at[] = {3645, 2500, 4900, 5600, 1000, -1000, 0, -900};
        for (unsigned i = 0; i < 8; i++) {
            assert(charge_band_for(at[i], -1) == bands[i]);
        }
        assert(charge_band_for(4700, 9) == 9 && charge_band_for(4599, 9) == 8);
        assert(charge_band_for(5400, 10) == 10 && charge_band_for(5299, 10) == 9);
        assert(charge_band_for(5500, 9) == 10 && charge_band_for(3500, 6) == 7);
        assert(charge_band_for(3400, 7) == 7 && charge_band_for(3299, 7) == 6);
        assert(charge_band_for(350, 1) == 1 && charge_band_for(500, 1) == 2 && charge_band_for(-50, 2) == 1);
    } else if (which == 31) {
        const charge_limits cool = {true, 1500, 2000, 4480, 374};
        const charge_limits warm = {true, 1500, 2000, 4470, 374};
        const charge_limits hot = {false, 1500, 2000, 4070, 374};
        const charge_limits sdp = {true, 500, 500, 4470, 374};
        const sent pdo = {1, 0x21011, 0}, type = {1, 0x2000c, 0}, chgr = {1, 0x2001, 0}, vbus = {1, 0x20002, 0};
        pmic_glink_poll_and_control(&cool); assert(sent_log.empty());
        annibale_pmic_glink_set_tx(record_tx);
        pmic_glink_poll_and_control(&cool);
#ifdef SPLIT_CHARGER_STAGE1
        /* Stage 1 order (§6): pause -> VTERM -> ITERM -> ICL -> ICHG -> INPUT_SUSPEND=0 -> CHG_ENABLE=1 */
        check_sent({{2, 0x2003, 0}, {2, 0x2007, 4480}, {2, 0x2006, 374}, {2, 0x2008, 1500},
                    {2, 0x2005, 2000}, {2, 0x2019, 0}, {2, 0x2003, 1}, pdo, type, chgr, vbus});
#else
        check_sent({{2, 0x2003, 0}, {2, 0x2007, 4480}, {2, 0x2006, 374}, {2, 0x2019, 0},
                    {2, 0x2008, 1500}, {2, 0x2005, 2000}, {2, 0x2003, 1}, pdo, type, chgr, vbus});
#endif
#ifdef HAS_POWER_CAPTURE
        battery_power_capture = 1;
        pmic_glink_poll_and_control(&cool); check_sent({{1, 0x20004, 0}, pdo, type, chgr, vbus});
        battery_power_capture = 0;
#else
        pmic_glink_poll_and_control(&cool); check_sent({pdo, type, chgr, vbus});
#endif
        pmic_glink_poll_and_control(&cool); check_sent({pdo, type, chgr, vbus});
        pmic_glink_poll_and_control(&cool);
#ifdef SPLIT_CHARGER_STAGE1
        check_sent({{2, 0x2007, 4480}, {2, 0x2006, 374}, {2, 0x2008, 1500}, {2, 0x2005, 2000},
                    {2, 0x2019, 0}, {2, 0x2003, 1}, pdo, type, chgr, vbus});
        pmic_glink_poll_and_control(&warm);
        check_sent({{2, 0x2003, 0}, {2, 0x2007, 4470}, {2, 0x2006, 374}, {2, 0x2008, 1500},
                    {2, 0x2005, 2000}, {2, 0x2019, 0}, {2, 0x2003, 1}, pdo, type, chgr, vbus});
        pmic_glink_poll_and_control(&sdp);
        check_sent({{2, 0x2007, 4470}, {2, 0x2006, 374}, {2, 0x2008, 500}, {2, 0x2005, 500},
                    {2, 0x2019, 0}, {2, 0x2003, 1}, pdo, type, chgr, vbus});
        assert(pmic_glink_state.mca[MCA_INPUT_CURR].sent == 500 && pmic_glink_state.mca[MCA_ICHG].sent == 500);
        assert(pmic_glink_state.mca[MCA_CHG_ENABLE].sent == 1 && pmic_glink_state.mca[MCA_VTERM].sent == 4470);
        /* Missing temperature (NULL): actively stops charging (CHG_ENABLE=0) instead of keeping old limits */
        pmic_glink_poll_and_control(nullptr);
        check_sent({{2, 0x2003, 0}, pdo, type, chgr, vbus});
        pmic_glink_poll_and_control(&hot);
        check_sent({{2, 0x2003, 0}, {2, 0x2007, 4070}, {2, 0x2006, 374}, {2, 0x2008, 1500},
                    {2, 0x2019, 0}, {2, 0x2003, 0}, pdo, type, chgr, vbus});
        assert(pmic_glink_state.mca[MCA_CHG_ENABLE].sent == 0 && pmic_glink_state.mca[MCA_ICHG].sent == 500);
        battery_trace = 1; pmic_glink_poll_and_control(&hot);
        assert(sent_log.size() == MCA_KEPT && sent_log.back().property == 0x20002);
        for (const sent &request : sent_log) assert(request.opcode == 1);
        sent_log.clear(); battery_trace = 0;
        annibale_pmic_glink_set_tx(record_tx);
        pmic_glink_poll_and_control(&warm);
        check_sent({{2, 0x2003, 0}, {2, 0x2007, 4470}, {2, 0x2006, 374}, {2, 0x2008, 1500},
                    {2, 0x2005, 2000}, {2, 0x2019, 0}, {2, 0x2003, 1}, pdo, type, chgr, vbus});
#else
        check_sent({{2, 0x2007, 4480}, {2, 0x2006, 374}, {2, 0x2019, 0}, {2, 0x2008, 1500}, {2, 0x2005, 2000},
                    {2, 0x2003, 1}, pdo, type, chgr, vbus});
        pmic_glink_poll_and_control(&warm);
        check_sent({{2, 0x2003, 0}, {2, 0x2007, 4470}, {2, 0x2006, 374}, {2, 0x2019, 0}, {2, 0x2008, 1500},
                    {2, 0x2005, 2000}, {2, 0x2003, 1}, pdo, type, chgr, vbus});
        pmic_glink_poll_and_control(&sdp);
        check_sent({{2, 0x2007, 4470}, {2, 0x2006, 374}, {2, 0x2019, 0}, {2, 0x2008, 500}, {2, 0x2005, 500},
                    {2, 0x2003, 1}, pdo, type, chgr, vbus});
        pmic_glink_poll_and_control(nullptr); check_sent({pdo, type, chgr, vbus});
        pmic_glink_poll_and_control(&hot);
        check_sent({{2, 0x2003, 0}, {2, 0x2007, 4070}, {2, 0x2006, 374}, {2, 0x2019, 0}, {2, 0x2008, 1500},
                    {2, 0x2003, 0}, pdo, type, chgr, vbus});
        battery_trace = 1; pmic_glink_poll_and_control(&hot);
        assert(sent_log.size() == MCA_KEPT && sent_log.back().property == 0x20002);
        for (const sent &request : sent_log) assert(request.opcode == 1);
        sent_log.clear(); battery_trace = 0;
        annibale_pmic_glink_set_tx(record_tx);
        pmic_glink_poll_and_control(&warm);
        check_sent({{2, 0x2003, 0}, {2, 0x2007, 4470}, {2, 0x2006, 374}, {2, 0x2019, 0},
                    {2, 0x2008, 1500}, {2, 0x2005, 2000}, {2, 0x2003, 1}, pdo, type, chgr, vbus});
#endif
    } else if (which == 29) {
        fake_now = 1000; answer(1, 0x20002, 0, 5050000);
        gauge(98, -5, 6300, 6397); check_charger(1, 4, 100, true);
        gauge(98, 60, 6300, 6397); check_charger(1, 1, 100, false);
        answer(1, 0x20002, 0, 0); gauge(98, -300, 6300, 6397); check_charger(0, 2, 100, false);
    } else if (which == 32) {
        usb_link(true); fake_now = 1000;
        answer(1, 0x20002, 0, 5119000); answer(1, 0x2001, 0, 3);
        gauge(96, -719, 6114, 6397); check_charger(1, 1, 99, false);
        answer(1, 0x2001, 0, 4); gauge(96, 204, 6114, 6397); check_charger(1, 1, 99, false);
        answer(1, 0x2001, 0, 5); gauge(96, 0, 6092, 6397); check_charger(1, 3, 99, false);
        gauge(96, 30, 6206, 6397); check_charger(1, 4, 100, true);
        answer(1, 0x2001, 0, 4); check_charger(1, 1, 100, false);
        answer(1, 0x2001, 0, 6); gauge(96, 0, 6092, 6397); check_charger(1, 3, 99, false);
        answer(1, 0x2001, 0, 5);
        fake_now += 5 * NSEC_PER_SEC; usb_link(false); answer(1, 0x20002, 0, 300000);
        gauge(96, -400, 6090, 6397); check_charger(0, 2, 99, false);
        fake_now += 5 * NSEC_PER_SEC; usb_link(true); answer(1, 0x20002, 0, 5100000);
        gauge(96, 150, 6090, 6397); check_charger(1, 3, 99, false);
        fake_now += MCA_RECENT_NS; answer(1, 0x20002, 0, 5100000);
        check_charger(1, 1, 99, false);
    } else if (which == 33) {
        fake_now = 1000; answer(1, 0x20002, 0, 5070000);
        glitch[4] = 1; word_reads = 0; gauge(96, 0, 6092, 6397); check_charger(1, 3, 99, false);
        assert(word_reads == 9 && gauge_ffff == 1 && properties["AppleRawCurrentCapacity"] == 6092);
        glitch[5] = 1; check_charger(1, 3, 99, false);
        assert(gauge_ffff == 2 && properties["AppleRawMaxCapacity"] == 6397);
        glitch[2] = 1; gauge(96, 150, 6092, 6397); check_charger(1, 1, 99, false);
        assert(published.current_ua == 150000 && gauge_ffff == 3);
        const unsigned capacity[] = {4, 5, 6};
        for (unsigned word : capacity) {
            glitch[word] = 2; check_failure();
            assert(properties["AppleRawCurrentCapacity"] == 6092 && properties["AppleRawMaxCapacity"] == 6397);
        }
        readings[4] = 32768; check_failure(); readings[4] = 6092;
        glitch[7] = 2; readings[3] = 2981; check_sample(2495, 25);
        assert(published.cycles == 0xffff);
        glitch[2] = 2; check_sample(2495, 25); assert(published.current_ua == -1000);
    } else if (which == 35) {
        const int32_t types[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 13, 14, 15, 16, -1};
        const uint32_t icl[] = {100, 2500, 900, 1500, 1000, 1500, 1500, 1500, 1500, 1500, 500, 500, 1000, 500, 500};
        const uint32_t ichg[] = {100, 3000, 900, 2000, 1000, 2000, 2000, 2000, 2000, 2000, 500, 500, 1000, 500, 500};
        for (unsigned i = 0; i < sizeof(types) / sizeof(types[0]); i++) {
            charge_latch latch = {-1, false, false, false};
            charge_limits l = {};
            charge_limits_for(2500, 3900, types[i], 3000, &latch, &l);
            assert(l.enable && l.icl_ma == icl[i] && l.ichg_ma == ichg[i] && l.fv_mv == 4480 && l.iterm_ma == 374);
        }
        const int32_t pdo[] = {3000, 1500, 0};
        const uint32_t pd_icl[] = {1600, 1500, 500};
        for (int32_t type = 10; type <= 12; type++) {
            for (unsigned i = 0; i < 3; i++) {
                charge_latch latch = {-1, false, false, false};
                charge_limits l = {};
                charge_limits_for(2500, 3900, type, pdo[i], &latch, &l);
                assert(l.enable && l.icl_ma == pd_icl[i] && l.ichg_ma == 3000);
            }
        }
        int32_t v = 0;
        fake_now = 1000; answer(1, 0x20002, 0, 5100000); usb_link(false);
        gauge(60, 500, 3600, 6000); check_charger(1, 1, 62, false);
        answer(1, 0x2000c, 0, 1); check_charger(1, 1, 62, false, 2500, 3000);
        answer(1, 0x2000c, 0, 2); check_charger(1, 1, 62, false, 900, 900);
        answer(1, 0x2000c, 0, 3); check_charger(1, 1, 62, false, 1500, 2000);
        answer(1, 0x2000c, 0, 10); check_charger(1, 1, 62, false, 500, 3000);
        answer_pdo(3000); assert(mca_recent(MCA_PDOS, &v) && v == 3000);
#ifdef CHARGE_PD_5V_ICL_MA
        check_charger(1, 1, 62, false, CHARGE_PD_5V_ICL_MA, 3000);
#else
        check_charger(1, 1, 62, false, 1600, 3000);
#endif
        answer(1, 0x2000c, 3, 1); check_charger(1, 1, 62, false);
        answer(1, 0x2000c, 0, 3); check_charger(1, 1, 62, false, 1500, 2000);
        fake_now += MCA_RECENT_NS + 1; answer(1, 0x20002, 0, 5100000);
        check_charger(1, 1, 62, false);
    } else if (which == 36) {
        const int32_t at[] = {-1000, -900, 0, 300, 800, 1300, 1800, 2300, 3500, 4000};
        const uint32_t fv[] = {4500, 4500, 4500, 4500, 4500, 4500, 4480, 4480, 4470, 4460};
        const uint32_t first[] = {0, 688, 688, 1376, 2000, 2000, 2000, 2000, 2000, 2000};
        const uint32_t second[] = {0, 535, 535, 1032, 1376, 2000, 2000, 2000, 2000, 2000};
        for (unsigned i = 0; i < 10; i++) {
            charge_latch latch = {-1, false, false, false};
            charge_limits l = {};
            charge_limits_for(at[i], 3900, 3, 0, &latch, &l);
            assert(l.enable == (first[i] != 0) && l.fv_mv == fv[i] && l.iterm_ma == 374);
            assert(!l.enable || l.ichg_ma == first[i]);
            latch = {-1, false, false, false};
            charge_limits_for(at[i], 4300, 3, 0, &latch, &l);
            assert(l.enable == (second[i] != 0) && l.fv_mv == fv[i] && (!l.enable || l.ichg_ma == second[i]));
        }
        charge_latch latch = {-1, false, false, false};
        charge_limits l = {};
        charge_limits_for(4800, 3900, 3, 0, &latch, &l); assert(l.enable && l.ichg_ma == 2000 && l.fv_mv == 4070);
        latch = {-1, false, false, false};
        charge_limits_for(5500, 3900, 3, 0, &latch, &l); assert(!l.enable && l.fv_mv == 4070 && l.iterm_ma == 374);
        latch = {-1, false, false, false};
        const int32_t mv[] = {4100, 4200, 4201, 4151, 4150, 4149, 4200, 4250};
        const uint32_t ma[] = {1376, 1376, 1032, 1032, 1032, 1376, 1376, 1032};
        for (unsigned i = 0; i < 8; i++) {
            charge_limits_for(500, mv[i], 3, 0, &latch, &l);
            assert(l.enable && l.ichg_ma == ma[i] && latch.band == 2);
        }
        charge_limits_for(999, 4180, 3, 0, &latch, &l); assert(latch.band == 2 && l.ichg_ma == 1032);
        charge_limits_for(1000, 4180, 3, 0, &latch, &l); assert(latch.band == 3 && l.ichg_ma == 2000);
    } else if (which == 37) {
        charge_latch latch = {-1, false, false, false};
        charge_limits l = {};
        const int32_t mv[] = {4049, 4050, 3920, 3919, 4049, 4060};
        const bool on[] = {true, false, false, true, true, false};
        for (unsigned i = 0; i < 6; i++) {
            charge_limits_for(5000, mv[i], 3, 0, &latch, &l);
            assert(l.enable == on[i] && l.fv_mv == 4070 && l.ichg_ma == 2000);
        }
        charge_limits_for(4600, 4060, 3, 0, &latch, &l); assert(!l.enable && latch.band == 9);
        charge_limits_for(4599, 4060, 3, 0, &latch, &l); assert(l.enable && latch.band == 8 && l.fv_mv == 4460);
        latch = {-1, false, false, false};
        const int32_t ovp_mv[] = {4545, 4546, 4481, 4480, 4530};
        const bool ovp_on[] = {true, false, false, true, true};
        for (unsigned i = 0; i < 5; i++) {
            charge_limits_for(2500, ovp_mv[i], 3, 0, &latch, &l);
            assert(l.enable == ovp_on[i] && l.ichg_ma == 2000);
        }
    } else if (which == 38) {
        uint32_t xiaomi[68] = {32778u, 2, 0, 0, 1};
        annibale_pmic_glink_rx(xiaomi, sizeof(xiaomi));
        assert(pmic_glink_state.notified && pmic_glink_state.notices == 1 && wakeups == 1);
        assert(pmic_glink_state.notice_op == 0 && pmic_glink_state.notice_id == 0 && pmic_glink_state.notice_value == 1);
        pmic_glink_state.notified = false;
        uint32_t qualcomm[4] = {32778u, 2, 7, 0x32};
        annibale_pmic_glink_rx(qualcomm, sizeof(qualcomm));
        assert(pmic_glink_state.notified && pmic_glink_state.notices == 2 && wakeups == 2);
        assert(pmic_glink_state.notice_op == 7 && pmic_glink_state.notice_id == 0x32 && pmic_glink_state.notice_value == 0);
        uint32_t other[68] = {32777u, 2, 0, 0, 1}, short_notice[3] = {32778u, 2, 7};
        annibale_pmic_glink_rx(other, sizeof(other));
        annibale_pmic_glink_rx(short_notice, sizeof(short_notice));
        assert(pmic_glink_state.notices == 2 && wakeups == 2);
        for (const mca_answer &kept : pmic_glink_state.mca) assert(kept.at == 0 && kept.written_at == 0);
        int32_t v = 0;
        fake_now = 1000; answer(1, 0x20002, 0, 5144000);
        assert(mca_recent(MCA_VBUS, &v) && v == 5144000 && pmic_glink_state.notices == 2 && wakeups == 2);
    } else if (which == 39) {
        const std::vector<std::pair<uint32_t, int32_t>> none = {{0x20002, 6000}, {0x2001, 7}, {0x2000c, 0}, {0x21011, 0}};
        const std::vector<std::pair<uint32_t, int32_t>> pd = {{0x20002, 4940000}, {0x2001, 3}, {0x2000c, 11}, {0x21011, 3000}};
        fake_now = 1000; usb_link(false); replies = none;
        gauge(60, -102, 3600, 6000); check_charger(0, 2, 62, false); assert(battery_soon);
        fake_now += 5 * NSEC_PER_SEC; check_charger(0, 2, 62, false); assert(!battery_soon);
        fake_now += 5 * NSEC_PER_SEC; replies = pd;
        gauge(60, -541, 3600, 6000); check_charger(1, 1, 62, false); assert(battery_soon);
#ifdef SPLIT_CHARGER_STAGE1
        assert(dict_properties["AdapterDetails"].numbers["FamilyCode"] == 0xe000400a);
        assert(dict_properties["AdapterDetails"].numbers["AdapterVoltage"] == 5000);
        assert(dict_properties["AdapterDetails"].numbers["Current"] == 3000);
        assert(dict_properties["AdapterDetails"].numbers["Watts"] == 15);
#endif
        fake_now += NSEC_PER_SEC; gauge(60, 548, 3600, 6000);
#ifdef CHARGE_PD_5V_ICL_MA
        const uint32_t pd_5v_icl = CHARGE_PD_5V_ICL_MA;
#else
        const uint32_t pd_5v_icl = 1600;
#endif
        check_charger(1, 1, 62, false, pd_5v_icl, 3000); assert(!battery_soon);
#ifdef SPLIT_CHARGER_STAGE1
        /* Verify SUSP_SETTLED requires applied.input_suspend BOTH before and after sample() */
        {
            annibale_power_hud hud = {};
            battery_only = 1;
            assert(annibale_battery_power_hud(&hud, sizeof(hud)));
            assert((hud.flags & POWER_HUD_FLAG_SUSP_REQ) != 0 && (hud.flags & POWER_HUD_FLAG_SUSP_SETTLED) == 0);
            pmic_glink_state.applied_set = true;
            pmic_glink_state.applied_gen = pmic_glink_state.glink_gen;
            pmic_glink_state.applied.input_suspend = false;
            readings[3] = 2981; check_sample(2495, 25);
            assert(annibale_battery_power_hud(&hud, sizeof(hud)));
            assert((hud.flags & POWER_HUD_FLAG_SUSP_REQ) != 0 && (hud.flags & POWER_HUD_FLAG_SUSP_SETTLED) == 0);
            pmic_glink_state.applied.input_suspend = true;
            readings[3] = 2981; check_sample(2495, 25);
            assert(annibale_battery_power_hud(&hud, sizeof(hud)));
            assert((hud.flags & POWER_HUD_FLAG_SUSP_REQ) != 0 && (hud.flags & POWER_HUD_FLAG_SUSP_SETTLED) != 0);
            battery_only = 0;
            pmic_glink_state.applied.input_suspend = false;
        }
#endif
        fake_now += 5 * NSEC_PER_SEC; replies = {{0x20002, 4940000}, {0x2001, 3}, {0x2000c, 11}, {0x21011, 1500}};
        check_charger(1, 1, 62, false, pd_5v_icl, 3000); assert(battery_soon);
        fake_now += NSEC_PER_SEC; check_charger(1, 1, 62, false, 1500, 3000); assert(!battery_soon);
#ifdef CHARGE_PD_5V_ICL_MA
        /* VBUS rising above 6 V (e.g. autonomous 9 V) wakes soon and clamps ICL back to 1600 mA. */
        fake_now += 5 * NSEC_PER_SEC; replies = {{0x20002, 9000000}, {0x2001, 3}, {0x2000c, 11}, {0x21011, 3000}};
        check_charger(1, 1, 62, false, 1500, 3000); assert(battery_soon);
        fake_now += NSEC_PER_SEC; check_charger(1, 1, 62, false, CHARGE_PD_9V_ICL_MA, 3000); assert(!battery_soon);
        fake_now += 5 * NSEC_PER_SEC; replies = {{0x20002, 4940000}, {0x2001, 3}, {0x2000c, 11}, {0x21011, 1500}};
        check_charger(1, 1, 62, false, CHARGE_PD_9V_ICL_MA, 3000); assert(battery_soon);
        fake_now += NSEC_PER_SEC; check_charger(1, 1, 62, false, 1500, 3000); assert(!battery_soon);
#endif
        fake_now += 5 * NSEC_PER_SEC; replies = {{0x20002, 4940000}, {0x2001, 3}, {0x2000c, 10}, {0x21011, 1500}};
        check_charger(1, 1, 62, false, 1500, 3000); assert(battery_soon);
        fake_now += 5 * NSEC_PER_SEC; replies = none;
        check_charger(0, 2, 62, false, 1500, 3000); assert(battery_soon);
        fake_now += NSEC_PER_SEC; check_charger(0, 2, 62, false); assert(!battery_soon);
        fake_now += 5 * NSEC_PER_SEC; replies = {{0x20002, 5000000}, {0x2001, 3}, {0x2000c, 1}, {0x21011, 0}};
        gauge(60, 200, 3600, 6000); check_charger(1, 1, 62, false);
        fake_now += NSEC_PER_SEC; replies = {{0x20002, 5000000}, {0x2001, 7}, {0x2000c, 0}, {0x21011, 0}};
        check_charger(1, 3, 62, false, 2500, 3000); assert(battery_soon);
        fake_now += NSEC_PER_SEC; replies = {{0x20002, 5100000}, {0x2001, 7}, {0x2000c, 1}, {0x21011, 0}};
        gauge(60, -100, 3600, 6000); check_charger(1, 3, 62, false);
        fake_now += NSEC_PER_SEC; replies = {{0x2001, 7}, {0x2000c, 0}};
        check_charger(0, 2, 62, false, 2500, 3000);
        fake_now += NSEC_PER_SEC; replies = {};
        check_charger(1, 3, 62, false);
    } else if (which == 40) {
        /* End-to-end Stage 4 AppleSMC 'CHLS' charge limit wiring through sample(). */
#ifdef HAS_CHLS_STAGE4
        const std::vector<std::pair<uint32_t, int32_t>> pd_chg = {{0x20002, 5000000}, {0x2001, 3}, {0x2000c, 11}, {0x21011, 3000}};
        const std::vector<std::pair<uint32_t, int32_t>> pd_hold = {{0x20002, 5000000}, {0x2001, 0}, {0x2000c, 11}, {0x21011, 3000}};
        fake_now = 1000; usb_link(false); replies = pd_chg;
        fake_chls = {80u, ANNIBALE_SMC_CHLS_FLAG_NO_CHARGE_TO_FULL, 1u, 0u, 1u};
        /* Shown 79% < 80% limit: charging allowed, not held. */
        gauge(76, 1200, 4560, 6000); /* 4560*10000/6000=7600 -> ceil(7600/97)=79% */
        check_charger(1, 1, 79, false);
        assert(last_limits_given && last_limits.enable && !last_limits.input_suspend);
        assert(pmic_glink_state.diag_fsm == CHG_STATE_BUCK && !pmic_glink_state.diag_chls_hold);
        assert(pmic_glink_state.diag_chls_written == 1u && pmic_glink_state.diag_chls_soc == 80u);

        /* Shown 80% >= 80% limit: CHG_ENABLE=0 with INPUT_SUSPEND=0 (AC passthrough), FSM=HOLD. */
        fake_now += NSEC_PER_SEC; replies = pd_hold;
        gauge(78, 0, 4656, 6000); /* 4656*10000/6000=7760 -> ceil(7760/97)=80% */
        readings[3] = 2981; check_sample(2495, 25);
        assert(published.external == 1 && published.status == 3 && published.percent_hundredths == 8000);
        assert(last_limits_given && !last_limits.enable && !last_limits.input_suspend);
        assert(pmic_glink_state.diag_fsm == CHG_STATE_HOLD && pmic_glink_state.diag_chls_hold);
        assert(flags["ExternalConnected"] && !flags["IsCharging"] && !flags["FullyCharged"]);

        /* Clearing CHLS ({0, 0}) resumes normal charging immediately. */
        fake_now += NSEC_PER_SEC; replies = pd_chg;
        fake_chls = {0u, 0u, 1u, 0u, 2u};
        gauge(78, 800, 4656, 6000);
#ifdef CHARGE_PD_5V_ICL_MA
        check_charger(1, 1, 80, false, CHARGE_PD_5V_ICL_MA, 3000);
#else
        check_charger(1, 1, 80, false, 1600, 3000);
#endif
        assert(last_limits_given && last_limits.enable && !last_limits.input_suspend);
        assert(pmic_glink_state.diag_fsm == CHG_STATE_BUCK && !pmic_glink_state.diag_chls_hold);

        /* Clearing CHLS must never override VBAT OVP (>4545 mV stays disabled). */
        fake_now += NSEC_PER_SEC; replies = pd_hold;
        readings[1] = 4560;
        gauge(78, 0, 4656, 6000);
        readings[3] = 2981; check_sample(2495, 25);
        assert(published.external == 1 && published.status == 3);
        assert(last_limits_given && !last_limits.enable && !pmic_glink_state.diag_chls_hold);
#endif
    } else if (which == 41) {
        /* End-to-end Stage 2 observe-only SPMI ADC5 telemetry & shadow antiburn through sample(). */
#ifdef HAS_ADC5_STAGE2
        const std::vector<std::pair<uint32_t, int32_t>> pd_chg = {{0x20002, 5000000}, {0x2001, 3}, {0x2000c, 11}, {0x21011, 3000}};
        fake_now = 1000ULL * NSEC_PER_MSEC; usb_link(false); replies = pd_chg;
        gauge(60, 1000, 3600, 6000);

        /* 1. Disabled (pmic_adc5=0/1): single probe short-circuit, zero lock nesting, normal charging intact. */
        fake_adc5_calls = 0;
        fake_adc5[ANN_ADC5_USB_THERM] = {ANN_ADC5_ERR_INVAL, 0, 0, false};
        check_charger(1, 1, 62, false);
        assert(fake_adc5_calls == 1u && !pmic_glink_state.diag_adc5_active);
        assert(pmic_glink_state.diag_adc5_err == ANN_ADC5_ERR_INVAL && !pmic_glink_state.diag_ab_active);
        assert(!pmic_glink_state.diag_ab_hv_allowed);

        /* 2. Active (pmic_adc5=2): two 1 s samples establish rate baseline and allow HV in shadow state. */
        auto set_all = [](int32_t usb, int32_t conn2, int32_t quiet, int32_t chg0, int32_t pmih) {
            fake_adc5[ANN_ADC5_USB_THERM] = {ANN_ADC5_OK, usb, 0x4123u, true};
            fake_adc5[ANN_ADC5_CONN_THERM2] = {ANN_ADC5_OK, conn2, 0x2234u, true};
            fake_adc5[ANN_ADC5_QUIET_THERM] = {ANN_ADC5_OK, quiet, 0x4300u, true};
            fake_adc5[ANN_ADC5_CHARGER_THERM0] = {ANN_ADC5_OK, chg0, 0x2400u, true};
            fake_adc5[ANN_ADC5_CHG_TEMP] = {ANN_ADC5_OK, pmih, 0x3500u, true};
        };
#ifdef CHARGE_PD_5V_ICL_MA
        const uint32_t adc5_pd_icl = CHARGE_PD_5V_ICL_MA;
#else
        const uint32_t adc5_pd_icl = 1600;
#endif
        fake_adc5_calls = 0;
        fake_now += NSEC_PER_SEC;
        set_all(30000, 29500, 31000, 32000, 34000);
        check_charger(1, 1, 62, false, adc5_pd_icl, 3000);
        assert(fake_adc5_calls == 5u && pmic_glink_state.diag_adc5_active && pmic_glink_state.diag_adc5_valid_mask == 0x1fu);
        assert(pmic_glink_state.diag_adc5_mc[0] == 30000 && pmic_glink_state.diag_adc5_raw[0] == 0x4123u);
        assert(!pmic_glink_state.diag_ab_active && !pmic_glink_state.diag_ab_hv_allowed); /* first sample lacks rate */

        fake_now += NSEC_PER_SEC;
        set_all(31000, 30000, 31500, 32500, 34500);
        check_charger(1, 1, 62, false, adc5_pd_icl, 3000);
        assert(pmic_glink_state.diag_adc5_active && !pmic_glink_state.diag_ab_active && pmic_glink_state.diag_ab_hv_allowed);
        assert(pmic_glink_state.diag_ab_hot_c == 31 && pmic_glink_state.diag_ab_rate_cs == 1);

        /* 3. Shadow overheat (>= 65 C): latches shadow antiburn ONLY, never sets CHG_FAULT_ANTIBURN or suspends input. */
        fake_now += NSEC_PER_SEC;
        set_all(66000, 32000, 32000, 33000, 35000);
        check_charger(1, 1, 62, false, adc5_pd_icl, 3000);
        assert(pmic_glink_state.diag_ab_active && pmic_glink_state.diag_ab_reason == CHARGER_ANTIBURN_TEMP_HIGH);
        assert(!pmic_glink_state.diag_ab_hv_allowed && (pmic_glink_state.fault_mask & CHG_FAULT_ANTIBURN) == 0u);
        assert(!last_limits.input_suspend && last_limits.enable);

        /* 4. Mid-cycle quarantine stops further channel reads and resets shadow antiburn state. */
        fake_adc5_calls = 0;
        fake_now += NSEC_PER_SEC;
        fake_adc5[ANN_ADC5_CONN_THERM2] = {ANN_ADC5_ERR_QUARANTINED, 0, 0, false};
        check_charger(1, 1, 62, false, adc5_pd_icl, 3000);
        assert(fake_adc5_calls == 2u && !pmic_glink_state.diag_adc5_active);
        assert(pmic_glink_state.diag_adc5_err == ANN_ADC5_ERR_QUARANTINED);
        assert(!pmic_glink_state.diag_ab_active && !pmic_glink_state.diag_ab_hv_allowed);
#endif
    } else if (which == 42) {
        /* GH #31: Type-C UFP headset 5 V OTG boost must not publish ExternalConnected=true. */
#ifdef HAS_OTG_USBC_GUARD
        fake_now = 5000ULL * NSEC_PER_MSEC; usb_link(false);
        uint32_t otg_on[68] = {32778u, 2, 18, MCA_NOTIFY_ENABLE_BOOST, 1};
        annibale_pmic_glink_rx(otg_on, sizeof(otg_on));
        /* Trailing 16 B short notice must not clear active OTG boost. */
        uint32_t otg_short[4] = {32778u, 2, 7, MCA_NOTIFY_ENABLE_BOOST};
        annibale_pmic_glink_rx(otg_short, sizeof(otg_short));
        replies = {{0x20002, 5040000}, {0x2001, 7}, {0x2000c, 0}, {0x200d, 1}, {0x200e, 1}};
        gauge(60, -320, 3600, 6000);
        check_charger(0, 2, 62, false);
        assert(!flags["ExternalConnected"] && !flags["IsCharging"]);
        assert(dict_properties["AdapterDetails"].numbers["FamilyCode"] == 0u);

        /* Detach headset: OTG boost off + VBUS drops; then real PD charger attaches cleanly. */
        fake_now += NSEC_PER_SEC;
        uint32_t otg_off[68] = {32778u, 2, 18, MCA_NOTIFY_ENABLE_BOOST, 0};
        annibale_pmic_glink_rx(otg_off, sizeof(otg_off));
        replies = {{0x20002, 10000}, {0x2001, 7}, {0x2000c, 0}, {0x200d, 0}, {0x200e, 0}};
        check_charger(0, 2, 62, false);

        fake_now += NSEC_PER_SEC;
        replies = {{0x20002, 5000000}, {0x2001, 3}, {0x2000c, 11}, {0x21011, 3000}, {0x200d, 0}, {0x200e, 0}};
        gauge(60, 1200, 3600, 6000);
        check_charger(1, 1, 62, false);
        assert(flags["ExternalConnected"] && flags["IsCharging"]);
#endif
    } else {
        assert(which == 34);
        assert(shown_percent(6092, 6397, 96) == 99 && shown_percent(6205, 6397, 97) == 99);
        assert(shown_percent(6206, 6397, 97) == 100 && shown_percent(6397, 6397, 100) == 100);
        assert(shown_percent(9216, 10000, 92) == 96 && shown_percent(9215, 10000, 92) == 95);
        fake_now = 1000; answer(1, 0x20002, 0, 5070000); answer(1, 0x2001, 0, 5);
        gauge(96, 0, 6205, 6397); check_charger(1, 3, 99, false);
        gauge(97, 0, 6206, 6397); check_charger(1, 4, 100, true);
        assert(properties["NominalChargeCapacity"] == 6397 && properties["DesignCapacity"] == 6000);
    }
}
'''
    return code


def compile_host(cpp, exe, *extra):
    frameworks = ["-framework", "CoreFoundation", "-framework", "IOKit"] if sys.platform == "darwin" else []
    if not frameworks:
        print("Non-Darwin: checking signed temperature bits only, not IOCFUnserialize.")
    cxx = shlex.split(os.environ.get("CXX", "c++"))
    subprocess.run([*cxx, "-std=c++20", "-Wall", "-Wextra", "-Werror", "-Wno-missing-field-initializers",
                    *extra, "-I", str(cpp.parent), "-I", str(Path(__file__).parent),
                    str(cpp), *frameworks, "-o", str(exe)], check=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--revision", help="compile sampling and publication from this Git revision")
    args = parser.parse_args()
    failures = []
    with tempfile.TemporaryDirectory(prefix="battery-temperature-") as directory:
        path = Path(directory)
        cpp, exe = path / "check.cpp", path / ("check.exe" if os.name == "nt" else "check")
        cpp.write_text(build(args.revision, path))
        compile_host(cpp, exe)
        for case in range(CASES):
            result = subprocess.run([str(exe), str(case)], capture_output=True, text=True)
            if result.returncode:
                failures.append(case)
                print(f"case {case}: FAIL: {result.stderr.strip()}")
            elif case == 6 and "T=-0.15 C" not in result.stdout:
                failures.append(case)
                print("case 6: FAIL: negative sub-degree temperature missing from log")
    print(f"battery temperature and charger: {CASES - len(failures)}/{CASES} cases passed; failed={failures}")
    raise SystemExit(bool(failures))


if __name__ == "__main__":
    main()
