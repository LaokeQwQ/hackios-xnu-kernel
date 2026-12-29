/* Exercise the actual W62 glue and battery wait against host-only sensors and clocks. */
#include <cerrno>
#ifndef __unused
#define __unused __attribute__((unused))
#endif
#define os_atomic_store(p, v, order) (*(p) = (v))
struct sysctl_oid {};
struct sysctl_req { int value; std::string out; };
static int sysctl_io_number(sysctl_req *req, int current, size_t, int *out, int *changed) {
    *out = req->value;
    *changed = *out != current;
    return 0;
}
#define SYSCTL_PROC(p, o, n, flags, a1, a2, f, fmt, desc) [[maybe_unused]] static auto registered_##n = &f
#define SYSCTL_OUT(req, buf, size) ((req)->out.assign((buf), (size) - 1), 0)
#define scnprintf std::snprintf
static uint64_t gpu_busy_us;
bool annibale_panel_is_off(void) { return false; }
bool annibale_gpu_temperature(int32_t *tenths) { *tenths = 450; return true; }
void annibale_gpu_busy_total(uint64_t *us) { *us = gpu_busy_us; }
#include "annibale_charger_w62.inc"
#undef scnprintf
#undef SYSCTL_PROC
#undef SYSCTL_OUT

static QbgModule chgr_mod = {false};
static uint64_t annibale_rest_deadline(unsigned ms, unsigned) {
    return fake_now + ms * NSEC_PER_MSEC;
}
static void delay_for_interval(unsigned ms, uint64_t tick) { fake_now += ms * tick; }
#include "annibale_battery_wait.inc"
