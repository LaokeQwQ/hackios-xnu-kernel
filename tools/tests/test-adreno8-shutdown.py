#!/usr/bin/env python3
"""Exercise P16 clean GPU shutdown, HFI DCVS zero + slumber, OOB force release,
GMU/GX/RSCC power-off, clean restart (without gpu_recover=1), SMMU CB0+LPAC
quiesce, IOKit Stop/Restart locking, fail-closed fallbacks, and mutations."""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DEV = ROOT / "xnu/files/bsd/dev/adreno8"
ANN = ROOT / "xnu/files/bsd/dev/annibale"
IOKIT = ROOT / "xnu/files/iokit/Kernel"

SYS_STUBS = {
    "kern/clock.h": "",
    "kern/sched_prim.h": (
        "typedef void *event_t; enum { THREAD_UNINT = 0, THREAD_AWAKENED = 0 };\n"
        "#define THREAD_CONTINUE_NULL 0\n"
        "extern unsigned g_thread_wakeups;\n"
        "static inline void thread_wakeup(event_t e) { (void)e; g_thread_wakeups++; }\n"
        "static inline void assert_wait_timeout(event_t e, int i, uint32_t m, uint64_t u) { (void)e;(void)i;(void)m;(void)u; }\n"
        "static inline void clear_wait(void *t, int r) { (void)t;(void)r; }\n"
        "static inline void *current_thread(void) { return 0; }\n"
        "static inline void thread_block(int c) { (void)c; }\n"
    ),
    "libkern/libkern.h": "",
    "mach/mach_types.h": (
        "#include <stdbool.h>\n#include <stdint.h>\n#include <stddef.h>\n"
        "typedef int boolean_t;\ntypedef uintptr_t vm_offset_t;\ntypedef size_t vm_size_t;\n"
        "typedef int kern_return_t;\n#define KERN_SUCCESS 0\n"
    ),
    "mach/vm_param.h": "#ifndef PAGE_SIZE\n#define PAGE_SIZE 16384u\n#endif\n#define PAGE_MASK (PAGE_SIZE - 1u)\n",
    "pexpert/pexpert.h": "",
    "sys/annibale_rest.h": (ROOT / "xnu/files/bsd/sys/annibale_rest.h").read_text(),
    "sys/annibale_rpmh.h": (
        "#ifndef _SYS_ANNIBALE_RPMH_H\n#define _SYS_ANNIBALE_RPMH_H\n"
        "#include <stdbool.h>\n#include <stdint.h>\n"
        "#define ANNIBALE_RPMH_CLIENT_GPU 0u\n"
        "bool annibale_rpmh_arc_request(uint32_t client, const char *name, uint32_t level);\n"
        "#endif\n"
    ),
    "sys/annibale_llcc.h": (ROOT / "xnu/files/bsd/sys/annibale_llcc.h").read_text(),
    "sys/stat.h": "",
    "sys/systm.h": "",
    "sys/sysctl.h": "",
    "sys/proc.h": (
        "static inline int proc_selfpid(void) { return 42; }\n"
        "static inline void proc_name(int pid, char *buf, int size) { snprintf(buf, (size_t)size, \"%s\", pid == 10 ? \"backboardd\" : \"app\"); }\n"
        "static inline void proc_selfname(char *buf, int sz) { snprintf(buf, (size_t)sz, \"backboardd\"); }\n"
    ),
    "sys/annibale_input.h": "bool annibale_platform_is_annibale(void);\n",
    "vm/vm_kern.h": "#define KMA_KOBJECT 1\n#define KMA_ZERO 2\n#define KMA_DATA 4\n#define VM_KERN_MEMORY_IOKIT 0\n",
}

HARNESS = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>
#include <kern/sched_prim.h>
#include "adreno8_private.h"
#include "adreno8_wire_private.h"
#include "adreno8_memory_private.h"
#include "adreno8_hwsched_private.h"
#include "adreno8_context_private.h"
#include "adreno8_bo_private.h"
#include "adreno8_gpu_private.h"
#include "adreno8_zap_private.h"
#include "adreno8_secure_private.h"
#include "adreno8_smmu_private.h"
#include "adreno8_clock_private.h"
#include <sys/annibale_rpmh.h>

#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define MAX(a, b) ((a) > (b) ? (a) : (b))
#define NSEC_PER_USEC 1000ull
#define NSEC_PER_MSEC 1000000ull
#define NSEC_PER_SEC  1000000000ull
unsigned g_thread_wakeups;
static inline int proc_selfpid(void) { return 42; }
static void proc_name(int pid, char *buf, int size) { snprintf(buf, (size_t)size, "%s", pid == 10 ? "backboardd" : "app"); }
static inline void proc_selfname(char *buf, int sz) { snprintf(buf, (size_t)sz, "backboardd"); }
unsigned int ml_phys_read_word(vm_offset_t p) { (void)p; return 0; }
bool adreno8_gpu_coherent;
bool adreno8_secure_preflight(void) { return false; }
bool adreno8_secure_translation_3a(struct adreno8_gpu_space *s) { (void)s; return true; }
bool adreno8_secure_translation_3b(struct adreno8_gpu_space *s) { (void)s; return true; }
bool adreno8_space_prepare_page(struct adreno8_gpu_space *s, uint64_t a) { (void)s;(void)a; return true; }
bool adreno8_space_publish_range(struct adreno8_gpu_space *s, uint64_t a, uint64_t sz) { (void)s;(void)a;(void)sz; return true; }
bool adreno8_translation_walk(struct adreno8_gpu_space *s, uint32_t i, vm_offset_t m, uint32_t sz, uint32_t p) {
    (void)s;(void)i;(void)m;(void)sz;(void)p; return true;
}

static uint64_t g_clock_ns;
static uint64_t mach_absolute_time(void) { return g_clock_ns; }
static void absolutetime_to_nanoseconds(uint64_t dt, uint64_t *out) { *out = dt; }
static void delay_for_interval(uint32_t n, uint64_t u) { g_clock_ns += (uint64_t)n * u; }
static int kernel_map;
static kern_return_t kmem_alloc(int m, vm_offset_t *va, vm_size_t sz, int f, int t) {
    (void)m; (void)f; (void)t;
    void *p = aligned_alloc(PAGE_SIZE, (sz + PAGE_MASK) & ~(size_t)PAGE_MASK);
    assert(p); memset(p, 0, sz); *va = (vm_offset_t)p; return KERN_SUCCESS;
}
static void kmem_free(int m, vm_offset_t va, vm_size_t sz) { (void)m; (void)sz; free((void *)va); }
uint64_t kvtophys(vm_offset_t va) { return (uint64_t)va; }
vm_offset_t ml_io_map_wcomb(vm_offset_t pa, vm_size_t sz) { (void)sz; return pa; }
static bool PE_parse_boot_argn(const char *k, void *v, unsigned s) { (void)k; (void)v; (void)s; return false; }

static uint32_t g_gmu_regs[0x68000 / 4];
static uint32_t g_gpu_regs[0x40000 / 4];
static uint32_t g_rscc_regs[0x10000 / 4];
static uint32_t g_smmu_regs[0x40000 / 4];
struct adreno8_block adreno8_gmu = {"gmu", 0, 0x68000, 0};
struct adreno8_block adreno8_gpu = {"gpu", 0, 0x40000, 0};
struct adreno8_block adreno8_rscc = {"rscc", 0, 0x10000, 0};
struct adreno8_block adreno8_smmu = {"smmu", 0, 0x40000, 0};
bool adreno8_rsc_asleep_at_first;
static bool adreno8_unit_asleep;
struct adreno8_gpu_space adreno8_gpu_space = {.name = "gpu", .context = 0, .is_on = true};
struct adreno8_gpu_space adreno8_gmu_space = {.name = "gmu", .context = 2, .is_on = true};
struct adreno8_gpu_space adreno8_secure_space = {.name = "secure", .context = 3, .is_on = true};

bool adreno8_gpu8_keep = true, adreno8_gpu8_ifpc, adreno8_gpu8_preempt = true, adreno8_gpu8_return;
bool adreno8_gpu_recover_enabled, adreno8_direct_ring, adreno8_reset_required;
bool adreno8_fw_loaded = true, adreno8_gmu_runs = true, adreno8_gmu_talks = true;
bool adreno8_hfi_tables_sent = true;
uint32_t adreno8_gpu8_secure_mode = SECURE_MODE_TRANSLATION_B;
uint32_t adreno8_step = 23, adreno8_newest_step = 23, adreno8_inflight = 4;
uint32_t adreno8_gx_hz[17] = {0, 160000000, 222000000, 342000000};
unsigned adreno8_gx_count = 4;
uint32_t adreno8_smmu_page = 0x1000, adreno8_smmu_pages = 32;
struct adreno8_gpu_block adreno8_gmu_hfi = {.address = 0x60006000, .size = ADRENO8_HFI_ALLOC_BYTES};
vm_offset_t adreno8_hfi_view_table;
static uint8_t g_hfi_backing[ADRENO8_HFI_ALLOC_BYTES] __attribute__((aligned(4096)));
static struct adreno8_memory g_vrb_buf = {.name = "vrb", .size = 4096};
static const struct adreno8_memory *adreno8_gmu_vrb = &g_vrb_buf;
static uint8_t g_vrb_backing[4096] __attribute__((aligned(4096)));
static unsigned adreno8_hfi_seq;
static uint32_t adreno8_speed_now = 3;
static bool adreno8_bus_resting;
static uint32_t adreno8_bw_vote_word(uint32_t bus_idx, bool rest) { return rest ? 0u : bus_idx; }
static uint32_t hfi_irqs;
static bool hfi_irq_on = true;
static uint32_t hfi_irq_in_window;

enum trace_ev {
    EV_WAIT_IDLE = 1, EV_HFI_129, EV_HFI_30_ZERO, EV_OOB_CLEAR, EV_HFI_33_SLUMBER,
    EV_IRQ_QUIESCE, EV_CM3_RESET, EV_RBBM_HALT, EV_GBIF_CLIENT, EV_GBIF_ARB,
    EV_GX_COLLAPSE, EV_RSCC_SLEEP_REQ, EV_BUSY_OFF, EV_GBIF_CLEAR,
    EV_LPAC_FAULT, EV_GPU_SPACE_OFF, EV_OOB_IFPC_RELEASE,
};
static enum trace_ev g_trace[256];
static unsigned g_trace_len;
static void trace_push(enum trace_ev ev) { if (g_trace_len < 256) g_trace[g_trace_len++] = ev; }
static int trace_pos(enum trace_ev ev) {
    for (unsigned i = 0; i < g_trace_len; i++) if (g_trace[i] == ev) return (int)i;
    return -1;
}

static bool g_cx_ready = true, g_sec_lost = false, g_zap_ok = true;
static bool g_fw_ok = true, g_gmu_start_ok = true, g_queues_ok = true, g_tables_ok = true;
static bool g_gx_ok = true, g_cp_ok = true, g_sec_exit_ok = true, g_scratch_ok = true;
static bool g_gpu_idle_ok = true, g_slumber_ack = true, g_slumber_collapses_gx = true;
static bool g_dcvs_zero_ack = true, g_stall_gx_gdsc = false, g_stall_rscc_sleep = false;
static bool g_hfi_fail_129 = false, g_gpu_cmds_ok = true;
static uint32_t g_sec_state = SECURE_XFER_READY;
static unsigned g_sec_aborts, g_fw_calls, g_gmu_start_calls, g_cp_calls, g_scratch_calls;
static unsigned g_irq_resumes, g_oob_ifpc_releases, g_hfi30_zero_calls, g_hfi33_calls;
static unsigned g_busy_on, g_busy_off, g_rpmh_calls;
static int g_rpmh_gfx_held, g_rpmh_gmxc_held;
static uint32_t g_last_quiesce_id, g_last_quiesce_req[8];
static unsigned g_last_quiesce_words;

bool annibale_platform_is_annibale(void) { return true; }
int adreno8_say(const char *fmt, ...) { (void)fmt; return 0; }
void adreno8_sleep_us(uint32_t us) { g_clock_ns += (uint64_t)us * 1000ull; }
static void delay(unsigned us) { g_clock_ns += (uint64_t)us * 1000ull; }
void adreno8_settle(void) {}
uint64_t adreno8_retired_total;
void annibale_busy(enum annibale_busy who, bool busy) {
    assert(who == ANNIBALE_BUSY_GPU);
    if (busy) g_busy_on++;
    else { g_busy_off++; trace_push(EV_BUSY_OFF); }
}
bool adreno8_unit_wake(void) { adreno8_unit_asleep = false; return true; }
bool annibale_rpmh_arc_request(uint32_t client, const char *name, uint32_t level) {
    assert(client == ANNIBALE_RPMH_CLIENT_GPU);
    g_rpmh_calls++;
    if (!strcmp(name, "gfx.lvl")) { g_rpmh_gfx_held += level ? 1 : -1; return true; }
    if (!strcmp(name, "gmxc.lvl")) { g_rpmh_gmxc_held += level ? 1 : -1; return true; }
    assert(false);
    return false;
}
void adreno8_to_memory(vm_offset_t a, vm_size_t s) { (void)a; (void)s; }
uint32_t adreno8_rd(vm_offset_t a) { return *(volatile uint32_t *)a; }
void adreno8_wr(vm_offset_t a, uint32_t v) {
    *(volatile uint32_t *)a = v;
    if (a >= adreno8_gmu.base && a < adreno8_gmu.base + adreno8_gmu.size) {
        uint32_t off = (uint32_t)(a - adreno8_gmu.base);
        if (off == GMU_HOST2GMU_SET && v == (1u << 31)) {
            trace_push(EV_OOB_CLEAR);
        } else if (off == GMU_CM3_SYSRESET && v == 1u) {
            trace_push(EV_CM3_RESET);
        } else if (off == GMU_GX_GDSCR && (v & GDSC_SW_COLLAPSE)) {
            trace_push(EV_GX_COLLAPSE);
            if (!g_stall_gx_gdsc) {
                g_gmu_regs[GMU_GX_CFG_GDSCR / 4] |= GDSC_CFG_POWER_DOWN;
                g_gmu_regs[GMU_PWR_CLK_STATUS / 4] |= 3u;
            }
        } else if (off == GMU_RSCC_CONTROL_REQ && v == 1u) {
            trace_push(EV_RSCC_SLEEP_REQ);
            if (!g_stall_rscc_sleep) g_rscc_regs[RSCC_RSC_STATUS / 4] |= RSCC_ASLEEP;
        }
    } else if (a >= adreno8_gpu.base && a < adreno8_gpu.base + adreno8_gpu.size) {
        uint32_t off = (uint32_t)(a - adreno8_gpu.base);
        if (off == GPU_RBBM_GBIF_HALT && v == GPU_RBBM_GBIF_HALT_GX) {
            trace_push(EV_RBBM_HALT);
            g_gpu_regs[GPU_RBBM_GBIF_HALT_ACK / 4] |= GPU_RBBM_GBIF_HALT_GX;
        } else if (off == GPU_GBIF_HALT) {
            if (v == GPU_GBIF_CLIENT_HALT) {
                trace_push(EV_GBIF_CLIENT);
                g_gpu_regs[GPU_GBIF_HALT_ACK / 4] |= GPU_GBIF_CLIENT_HALT;
            } else if (v == GPU_GBIF_ARB_HALT) {
                trace_push(EV_GBIF_ARB);
                g_gpu_regs[GPU_GBIF_HALT_ACK / 4] |= GPU_GBIF_ARB_HALT;
            } else if (v == 0u) {
                trace_push(EV_GBIF_CLEAR);
            }
        }
    } else if (a >= adreno8_smmu.base && a < adreno8_smmu.base + adreno8_smmu.size) {
        uint32_t off = (uint32_t)(a - adreno8_smmu.base);
        if (off == SMMU_S2CR(3u) && (v & 0x30000u) == SMMU_S2CR_FAULT) {
            trace_push(EV_LPAC_FAULT);
        }
    }
}
void adreno8_put(struct adreno8_block *b, const char *n, uint32_t o, uint32_t v) {
    (void)n; adreno8_wr(b->base + o, v);
}

bool adreno8_cx_ready(void) { return g_cx_ready; }
bool adreno8_secure_lost(void) { return g_sec_lost; }
uint32_t adreno8_secure_xfer_state(void) { return g_sec_state; }
void adreno8_secure_xfer_abort(void) { g_sec_aborts++; g_sec_state = SECURE_XFER_TERMINAL; }
void adreno8_secure_xfer_set(uint32_t s) { g_sec_state = s; }
bool adreno8_secure_xfer(struct adreno8_gpu_space *sp, const struct adreno8_memory *b) { (void)sp;(void)b; return false; }
bool adreno8_secure_xfer_ready(void) { return g_sec_state == SECURE_XFER_READY; }
bool adreno8_zap_ready(void) { return g_zap_ok; }
bool adreno8_space_check(struct adreno8_gpu_space *sp, uint32_t s, uint32_t m) { (void)s;(void)m; return sp->is_on; }
bool adreno8_space_route_check(struct adreno8_gpu_space *sp, uint32_t s, uint32_t m) { (void)sp;(void)s;(void)m; return true; }
bool adreno8_space_on(struct adreno8_gpu_space *sp, uint32_t s, uint32_t m) { (void)s;(void)m; sp->is_on = true; return true; }
bool adreno8_space_route(struct adreno8_gpu_space *sp, uint32_t s, uint32_t m) { (void)sp;(void)s;(void)m; return true; }
void adreno8_space_off(struct adreno8_gpu_space *sp, uint32_t m) {
    if (sp == &adreno8_gpu_space && m == 0u) trace_push(EV_GPU_SPACE_OFF);
    sp->is_on = false;
}
bool adreno8_scm_gpu_aperture(void) { return true; }
bool adreno8_space_find_range(struct adreno8_gpu_space *sp, uint64_t st, uint64_t en, uint64_t sz, uint64_t al, uint64_t *out) {
    (void)sp;(void)st;(void)en;(void)sz;(void)al; static uint64_t next = 0x10000000u; *out = next; next += 0x100000u; return true;
}
bool adreno8_space_map_region(struct adreno8_gpu_space *sp, uint32_t a, vm_offset_t m, uint32_t sz, uint32_t pr) {
    (void)sp;(void)a;(void)m;(void)sz;(void)pr; return true;
}
bool adreno8_space_faulted(struct adreno8_gpu_space *sp) {
    uint32_t cb = (adreno8_smmu_pages + sp->context) * adreno8_smmu_page;
    return (g_smmu_regs[(cb + SMMU_CB_FSR) / 4] & FSR_ALL) != 0;
}
bool adreno8_space_clear_fault(struct adreno8_gpu_space *sp) {
    uint32_t cb = (adreno8_smmu_pages + sp->context) * adreno8_smmu_page;
    g_smmu_regs[(cb + SMMU_CB_FSR) / 4] = 0; return true;
}
bool adreno8_space_sync(struct adreno8_gpu_space *sp) { (void)sp; return true; }
vm_offset_t adreno8_space_new_table(struct adreno8_gpu_space *sp, unsigned l, uint32_t idx) { (void)sp;(void)l;(void)idx; return 1; }
uint64_t *adreno8_space_entry(struct adreno8_gpu_space *sp, uint64_t va) { (void)sp;(void)va; static uint64_t pte; return &pte; }
bool adreno8_smmu_tlb_invalidate_range(struct adreno8_gpu_space *sp, uint64_t va, uint64_t sz) { (void)sp;(void)va;(void)sz; return true; }
bool adreno8_clock_started(void) { return true; }
uint32_t adreno8_speed_prepare(uint32_t f) { (void)f; return 0; }
void adreno8_speed_tick(void) {}
void adreno8_speed_idle_tick(void) {}
void adreno8_speed_state(uint32_t *m, uint32_t *c) { *m = 160; *c = 0; }
bool adreno8_hfi_poll(void) { return true; }
void adreno8_hfi_worked(uint64_t *u, uint32_t *s, uint32_t b[7]) { *u = *s = 0; memset(b, 0, 28); }
void adreno8_hfi_irq_attach(void) {}
uint32_t adreno8_hfi_irq_count(void) { return hfi_irqs; }
void adreno8_hfi_irq_pause(uint32_t s, uint32_t p, uint32_t l) { (void)s;(void)p;(void)l; }
void adreno8_hfi_reset_for_recovery(void) {
    adreno8_gmu_talks = false;
    adreno8_hfi_tables_sent = false;
    adreno8_hfi_seq = 0;
    adreno8_speed_now = 1u;
    adreno8_bus_resting = false;
}

static bool adreno8_queue_write(const uint32_t *msg, uint32_t dwords) {
    g_last_quiesce_id = msg[0] & 0xffu;
    g_last_quiesce_words = dwords;
    for (unsigned i = 0; i < dwords && i < 8; i++) g_last_quiesce_req[i] = msg[i];
    if (g_last_quiesce_id == 30u && dwords == 4u && msg[1] == 1u && msg[2] == 1u && msg[3] == 0u) {
        g_hfi30_zero_calls++;
        trace_push(EV_HFI_30_ZERO);
    } else if (g_last_quiesce_id == 33u && dwords == 3u && msg[1] == 0u && msg[2] == 0u) {
        g_hfi33_calls++;
        trace_push(EV_HFI_33_SLUMBER);
    }
    return true;
}

static bool adreno8_hfi_pump(uint32_t request, bool *ack, uint32_t *ack_val, uint32_t *ack_err, unsigned *notices) {
    (void)ack_val; (void)ack_err;
    (void)notices;
    uint32_t id = request & 0xffu;
    if (id == 30u) {
        if (!g_dcvs_zero_ack) return false;
        *ack = true;
        return true;
    }
    if (id == 33u) {
        if (!g_slumber_ack) return false;
        if (g_slumber_collapses_gx) {
            g_gmu_regs[GMU_PWR_CLK_STATUS / 4] |= 3u;
            g_gmu_regs[GMU_GX_CFG_GDSCR / 4] |= GDSC_CFG_POWER_DOWN;
        }
        *ack = true;
        return true;
    }
    *ack = true;
    return true;
}

bool adreno8_hfi_send(uint32_t id, const uint32_t *p, uint32_t c, const char *w) {
    (void)p;(void)c;(void)w;
    if (id == 129u) {
        trace_push(EV_HFI_129);
        if (g_hfi_fail_129) return false;
    }
    return true;
}

bool adreno8_step_firmware(void) { g_fw_calls++; if (!g_fw_ok) return false; adreno8_fw_loaded = true; return true; }
bool adreno8_step_gmu_start(void) {
    g_gmu_start_calls++;
    if (!g_gmu_start_ok) return false;
    g_gmu_regs[GMU_CM3_SYSRESET / 4] = 0u;
    g_gmu_regs[GMU_PWR_CLK_STATUS / 4] = 0u;
    g_gmu_regs[GMU_GX_CFG_GDSCR / 4] = 0u;
    g_rscc_regs[RSCC_RSC_STATUS / 4] = 0u;
    adreno8_rsc_asleep_at_first = false;
    adreno8_gmu_runs = true;
    annibale_busy(ANNIBALE_BUSY_GPU, true);
    return true;
}
bool adreno8_step_queues(void) { if (!g_queues_ok) return false; adreno8_gmu_talks = true; return true; }
bool adreno8_step_tables(void) { if (!g_tables_ok) return false; adreno8_hfi_tables_sent = true; return true; }
bool adreno8_step_gx_power(void) { return g_gx_ok; }

bool adreno8_gpu_commands_ready(void) { return g_gpu_cmds_ok; }
bool adreno8_gpu_wait_idle(const char *w) {
    if (!strcmp(w, "GPU shutdown")) trace_push(EV_WAIT_IDLE);
    return g_gpu_idle_ok;
}
static inline void gpu_gmu_write(uint32_t off, uint32_t val) { adreno8_wr(adreno8_gmu.base + off, val); }
static bool oob_held, gpu_quiesced;
static enum { GPU_COLD, GPU_PREPARED, GPU_CP_READY, GPU_UNSECURE, GPU_TESTED, GPU_FAILED } gpu_state = GPU_TESTED;
void adreno8_gpu_oob_release(void) {
    if (!adreno8_gpu8_ifpc || !oob_held || gpu_state != GPU_TESTED) return;
    gpu_gmu_write(GMU_HOST2GMU_SET, 1u << 31);
    adreno8_settle();
    oob_held = false;
    g_oob_ifpc_releases++;
    trace_push(EV_OOB_IFPC_RELEASE);
}
bool adreno8_gpu_oob_acquire(void) { oob_held = true; return true; }
void adreno8_gpu_hang_dump(void) {}
bool adreno8_gpu_cp_init(void) { g_cp_calls++; if (!g_cp_ok) return false; oob_held = true; gpu_state = GPU_CP_READY; return true; }
bool adreno8_gpu_secure_exit(void) { if (!g_sec_exit_ok) return false; gpu_state = GPU_UNSECURE; return true; }
bool adreno8_gpu_scratch_test(void) { g_scratch_calls++; if (!g_scratch_ok) return false; gpu_state = GPU_TESTED; return true; }
bool adreno8_gpu_cp_progress(uint64_t *sig) { (void)sig; return false; }
void adreno8_gpu_reset_for_recovery(void) { oob_held = false; gpu_state = GPU_PREPARED; g_gpu_cmds_ok = true; }
bool AnnibaleGPUStart(void) { return true; }
'''

CASES = r'''
static void setup_world(bool ifpc) {
    memset(g_gmu_regs, 0, sizeof(g_gmu_regs));
    memset(g_gpu_regs, 0, sizeof(g_gpu_regs));
    memset(g_rscc_regs, 0, sizeof(g_rscc_regs));
    memset(g_smmu_regs, 0, sizeof(g_smmu_regs));
    memset(g_hfi_backing, 0, sizeof(g_hfi_backing));
    memset(g_vrb_backing, 0, sizeof(g_vrb_backing));
    adreno8_gmu.base = (vm_offset_t)g_gmu_regs;
    adreno8_gpu.base = (vm_offset_t)g_gpu_regs;
    adreno8_rscc.base = (vm_offset_t)g_rscc_regs;
    adreno8_smmu.base = (vm_offset_t)g_smmu_regs;
    for (unsigned t = 0; t < RSCC_TCS_COUNT; t++) g_rscc_regs[RSCC_TCS_STATUS(t) / 4] = RSCC_TCS_IDLE;
    adreno8_rsc_asleep_at_first = false;
    adreno8_unit_asleep = false;
    adreno8_gpu8_ifpc = ifpc;
    adreno8_gpu_recover_enabled = false; /* P16 clean stop/restart must work with gpu_recover=0 */
    g_clock_ns = 0; g_trace_len = 0; g_thread_wakeups = 0;
    adreno8_hfi_view_table = (vm_offset_t)g_hfi_backing;
    g_vrb_buf.memory = (vm_offset_t)g_vrb_backing;
    adreno8_gpu_space.tables[0].phys = 0x40000000ULL; adreno8_gpu_space.table_count = 1; adreno8_gpu_space.is_on = true;
    adreno8_gmu_space.tables[0].phys = 0x50000000ULL; adreno8_gmu_space.table_count = 1; adreno8_gmu_space.is_on = true;
    adreno8_secure_space.is_on = true;
    adreno8_fw_loaded = adreno8_gmu_runs = adreno8_gmu_talks = adreno8_hfi_tables_sent = true;
    adreno8_hwsched_attempted = adreno8_hwsched_started = true;
    adreno8_memory_failed = false; adreno8_memory_bytes = 0; adreno8_memory_count = 1;
    adreno8_memory_entries[0] = (struct adreno8_memory_entry){
        .buffer = {.name = "hwsched-secure", .memory = 0x1000, .size = 0x138000, .gpu_address = 0xf0000000u},
        .request = {.flags = 0x1007u, .kind = 5, .handle = 11, .size = 0x138000, .align = 0xc10},
        .from_hfi = true, .complete = true, .secure = true,
    };
    g_cx_ready = g_zap_ok = g_fw_ok = g_gmu_start_ok = g_queues_ok = g_tables_ok = true;
    g_gx_ok = g_cp_ok = g_sec_exit_ok = g_scratch_ok = g_gpu_idle_ok = g_gpu_cmds_ok = true;
    g_slumber_ack = g_slumber_collapses_gx = g_dcvs_zero_ack = true;
    g_sec_lost = g_stall_gx_gdsc = g_stall_rscc_sleep = g_hfi_fail_129 = false;
    g_sec_state = SECURE_XFER_READY;
    g_sec_aborts = g_fw_calls = g_gmu_start_calls = g_cp_calls = g_scratch_calls = 0;
    g_irq_resumes = g_oob_ifpc_releases = g_hfi30_zero_calls = g_hfi33_calls = 0;
    g_busy_on = g_busy_off = g_rpmh_calls = 0;
    g_rpmh_gfx_held = g_rpmh_gmxc_held = 0;
    adreno8_speed_now = 3u; adreno8_bus_resting = false;
    hfi_irq_on = true; g_gmu_regs[GMU_GMU2HOST_MASK / 4] = ~1u;
    oob_held = true; gpu_state = GPU_TESTED;
    bo_guard = (vm_offset_t)g_vrb_backing; bo_state = BO_ENABLED;
    context_tested = true; context_failed = false;
    for (uint32_t i = 0; i < ADRENO8_CONTEXT_SLOTS; i++) {
        struct adreno8_context_slot *s = &context_slots[i];
        s->state = CONTEXT_PREPARED;
        if (!s->queue) {
            s->queue = adreno8_gmu_alloc("q", CONTEXT_BYTES, CONTEXT_BYTES, 11);
            s->timestamps = adreno8_gpu_alloc("ts", CONTEXT_BYTES, CONTEXT_BYTES, 11);
            s->queue_view = s->queue->memory;
            s->timestamp_view = s->timestamps->memory;
            adreno8_wr(s->queue_view + 4, s->queue->gmu_address + CONTEXT_HEADER_WORDS * 4);
            adreno8_wr(s->queue_view + 8, CONTEXT_QUEUE_WORDS);
        }
        adreno8_wr(s->queue_view + 20, 0); adreno8_wr(s->queue_view + 24, 0);
        adreno8_wr(s->timestamp_view + CONTEXT_SOP, 0); adreno8_wr(s->timestamp_view + CONTEXT_EOP, 0);
        s->last = 0; s->checked = 0;
    }
    assert(adreno8_step_service());
    g_trace_len = 0;
    g_oob_ifpc_releases = 0;
}

static void retire_all(void) {
    for (uint32_t i = 0; i < ADRENO8_CONTEXT_SLOTS; i++) {
        struct adreno8_context_slot *s = &context_slots[i];
        if (s->timestamp_view && s->last) {
            adreno8_wr(s->timestamp_view + CONTEXT_SOP, s->last);
            adreno8_wr(s->timestamp_view + CONTEXT_EOP, s->last);
        }
    }
}

static void run_in_child(void (*fn)(void)) {
    pid_t pid = fork();
    assert(pid >= 0);
    if (pid == 0) { fn(); _exit(0); }
    int st = 0;
    assert(waitpid(pid, &st, 0) == pid && WIFEXITED(st) && WEXITSTATUS(st) == 0);
}

static void case_clean_stop_and_restart_cycles(void) {
    /* Cycle 1: ifpc=0 (OOB_GPU held), gpu_recover=0, slumber collapses GX cleanly. */
    setup_world(false);
    uint64_t addr = 0x10000000u; uint32_t words = 4;
    uint32_t f0 = annibale_gpu_submit(&addr, &words, 1);
    uint32_t f1 = adreno8_context_submit_slot(ADRENO8_CONTEXT_SLOT_NORMAL, &addr, &words, 1);
    assert(f0 != 0 && f1 != 0);
    retire_all();
    assert(oob_held);

    annibale_gpu_stop();

    /* Strict P16 clean shutdown order: drain -> HFI 129 -> HFI 30 zero -> OOB release -> HFI 33 slumber -> CM3 reset -> GBIF halt -> RSCC sleep -> busy off -> GBIF clear. */
    static const enum trace_ev order[] = {
        EV_WAIT_IDLE, EV_HFI_129, EV_HFI_30_ZERO, EV_OOB_CLEAR, EV_HFI_33_SLUMBER,
        EV_CM3_RESET, EV_GBIF_CLIENT, EV_GBIF_ARB, EV_RSCC_SLEEP_REQ, EV_BUSY_OFF, EV_GBIF_CLEAR,
    };
    int prev = -1;
    for (unsigned i = 0; i < sizeof(order) / sizeof(order[0]); i++) {
        int pos = trace_pos(order[i]);
        assert(pos > prev);
        prev = pos;
    }
    assert(bo_state == BO_STOPPED && !annibale_gpu_ready() && !annibale_gpu_accepting());
    assert(!oob_held && !adreno8_gmu_runs && !adreno8_fw_loaded && adreno8_rsc_asleep_at_first);
    assert(g_sec_state == SECURE_XFER_READY && g_sec_aborts == 0);
    assert(g_gmu_regs[GMU_GMU2HOST_MASK / 4] == ~0u && g_thread_wakeups >= 1);
    assert(g_busy_off == 1);

    /* Idempotent second stop does nothing. */
    unsigned hfi30_before = g_hfi30_zero_calls;
    annibale_gpu_stop();
    assert(g_hfi30_zero_calls == hfi30_before && bo_state == BO_STOPPED);

    /* Clean restart succeeds WITHOUT gpu_recover=1 and preserves monotonic fences & secure state. */
    assert(annibale_gpu_restart());
    assert(bo_state == BO_ENABLED && annibale_gpu_ready() && annibale_gpu_accepting());
    assert(g_sec_state == SECURE_XFER_READY && g_sec_aborts == 0);
    assert(g_fw_calls == 1 && g_gmu_start_calls == 1 && g_cp_calls == 1 && g_scratch_calls == 1);
    assert(g_gmu_regs[GMU_GMU2HOST_MASK / 4] == ~1u);
    assert(annibale_gpu_done(f0) && annibale_gpu_done(f1));
    uint32_t f0_next = annibale_gpu_submit(&addr, &words, 1);
    assert(f0_next == f0 + 1u);
    retire_all();

    /* Cycle 2: enable IFPC and verify clean restart releases OOB_GPU to restore IFPC. */
    adreno8_gpu8_ifpc = true;
    g_trace_len = 0; g_oob_ifpc_releases = 0;
    annibale_gpu_stop();
    assert(bo_state == BO_STOPPED && g_sec_state == SECURE_XFER_READY);
    assert(annibale_gpu_restart());
    assert(bo_state == BO_ENABLED && !oob_held && g_oob_ifpc_releases == 1);
    assert(trace_pos(EV_OOB_IFPC_RELEASE) >= 0);
    uint32_t f0_third = annibale_gpu_submit(&addr, &words, 1);
    assert(f0_third == f0_next + 1u);
    puts("P16 clean shutdown/restart (ifpc=0/1, 2 cycles, gpu_recover=0, monotonic fences): PASS");
}

static void case_slumber_nack_falls_back_to_force_off(void) {
    /* GMU NACKs HFI 33 PREPARE_SLUMBER while GX is up: force-off collapses GX GDSC + sleeps RSCC,
     * preserves SECURE_XFER_READY, and clean restart still succeeds. */
    setup_world(false);
    g_slumber_ack = false;
    g_slumber_collapses_gx = false;
    annibale_gpu_stop();
    assert(g_hfi30_zero_calls == 1 && g_hfi33_calls == 1);
    assert(trace_pos(EV_OOB_CLEAR) > trace_pos(EV_HFI_30_ZERO));
    assert(trace_pos(EV_HFI_33_SLUMBER) > trace_pos(EV_OOB_CLEAR));
    assert(trace_pos(EV_RBBM_HALT) > trace_pos(EV_CM3_RESET));
    assert(trace_pos(EV_GX_COLLAPSE) > trace_pos(EV_GBIF_ARB));
    assert(trace_pos(EV_RSCC_SLEEP_REQ) > trace_pos(EV_GX_COLLAPSE));
    assert(g_rpmh_calls == 4 && g_rpmh_gfx_held == 0 && g_rpmh_gmxc_held == 0);
    assert(bo_state == BO_STOPPED && g_sec_state == SECURE_XFER_READY && g_sec_aborts == 0);
    assert(annibale_gpu_restart() && bo_state == BO_ENABLED);
    puts("P16 HFI 33 NACK fallback to GX GDSC collapse + clean restart: PASS");
}

static void case_fail_closed_drain_failure(void) {
    setup_world(false);
    g_gpu_idle_ok = false;
    annibale_gpu_stop();
    /* Hardware still forced off + OOB released, but BO moves to BO_FAILED and restart is refused. */
    assert(!oob_held && !adreno8_gmu_runs && bo_state == BO_FAILED);
    assert(!annibale_gpu_restart());
}

static void case_fail_closed_gx_collapse_timeout(void) {
    setup_world(false);
    g_slumber_collapses_gx = false;
    g_stall_gx_gdsc = true;
    annibale_gpu_stop();
    assert(g_rpmh_calls == 4 && g_rpmh_gfx_held == 0 && g_rpmh_gmxc_held == 0);
    assert(bo_state == BO_FAILED && !annibale_gpu_restart());
}

static void case_fail_closed_rscc_sleep_timeout(void) {
    setup_world(false);
    g_stall_rscc_sleep = true;
    annibale_gpu_stop();
    assert(!adreno8_rsc_asleep_at_first && bo_state == BO_FAILED && !annibale_gpu_restart());
}

static void case_fail_closed_dcvs_zero_nack(void) {
    setup_world(false);
    g_dcvs_zero_ack = false;
    annibale_gpu_stop();
    assert(!oob_held && !adreno8_gmu_runs && bo_state == BO_FAILED && !annibale_gpu_restart());
}

static void case_fail_closed_smmu_fault_before_restart(void) {
    setup_world(false);
    annibale_gpu_stop();
    assert(bo_state == BO_STOPPED);
    g_smmu_regs[(adreno8_smmu_pages * adreno8_smmu_page + SMMU_CB_FSR) / 4] = 0x408u;
    assert(!annibale_gpu_restart());
    assert(bo_state == BO_FAILED && g_sec_state == SECURE_XFER_TERMINAL);
}

static void case_gpu_memory_quiesce(void) {
    setup_world(false);
    g_trace_len = 0;
    adreno8_gpu_memory_quiesce();
    assert(trace_pos(EV_LPAC_FAULT) >= 0);
    assert(trace_pos(EV_GPU_SPACE_OFF) > trace_pos(EV_LPAC_FAULT));
    assert(!adreno8_gpu_space.is_on);
    puts("P16 return-path CB0 + LPAC SMMU quiesce: PASS");
}

int main(void) {
    run_in_child(case_clean_stop_and_restart_cycles);
    run_in_child(case_slumber_nack_falls_back_to_force_off);
    run_in_child(case_fail_closed_drain_failure);
    run_in_child(case_fail_closed_gx_collapse_timeout);
    run_in_child(case_fail_closed_rscc_sleep_timeout);
    run_in_child(case_fail_closed_dcvs_zero_nack);
    run_in_child(case_fail_closed_smmu_fault_before_restart);
    run_in_child(case_gpu_memory_quiesce);
    puts("P16 fail-closed shutdown & SMMU cases: PASS");
    return 0;
}
'''

IOKIT_TEST = r'''
#include <cassert>
#include <cstdint>
#include <cstdio>
struct IOLock { unsigned depth = 0; };
static IOLock gLockObj;
static IOLock *gGPULock = &gLockObj;
static bool gGPUReported;
using thread_call_param_t = void *;
using thread_call_t = int *;
static int gIdleDummy;
static thread_call_t gGPUIdleCall = &gIdleDummy;
static unsigned gStopCalls, gRestartCalls, gCancelCalls;
static bool gRestartOk = true;
static void IOLockLock(IOLock *l) { assert(l && l->depth++ == 0); }
static void IOLockUnlock(IOLock *l) { assert(l && l->depth-- == 1); }
static void thread_call_cancel_wait(thread_call_t c) { assert(c == &gIdleDummy && gLockObj.depth == 0); gCancelCalls++; }
static void annibale_gpu_stop(void) {
    /* gGPUReported must already be true under gGPULock so waking gpuWait() cannot falsely recover. */
    assert(gLockObj.depth == 1 && __atomic_load_n(&gGPUReported, __ATOMIC_ACQUIRE));
    gStopCalls++;
}
static bool annibale_gpu_restart(void) {
    assert(gLockObj.depth == 1 && __atomic_load_n(&gGPUReported, __ATOMIC_ACQUIRE));
    gRestartCalls++;
    return gRestartOk;
}
__STOP_AND_RESTART__
int main() {
    AnnibaleGPUStop();
    assert(gStopCalls == 1 && gCancelCalls == 1 && gGPUReported && gLockObj.depth == 0);
    gRestartOk = false;
    assert(!AnnibaleGPURestart() && gRestartCalls == 1 && gGPUReported && gLockObj.depth == 0);
    gRestartOk = true;
    assert(AnnibaleGPURestart() && gRestartCalls == 2 && !gGPUReported && gLockObj.depth == 0);
    puts("P16 IOKit AnnibaleGPUStop/AnnibaleGPURestart lock & gGPUReported barrier: PASS");
    return 0;
}
'''


def fn(text, name):
    m = re.search(rf"^(?:static )?(?:void|bool)\n{name}\(", text, re.M)
    assert m, f"missing {name}"
    start = m.start()
    end = text.index("\n}\n", start) + 3
    return text[start:end]


def run_c(tdir, body, check_pass=True):
    src = tdir / "p16_test.c"
    exe = tdir / "p16_test"
    src.write_text(body)
    subprocess.run([
        "clang", "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
        "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
        f"-I{tdir}", str(src), "-o", str(exe),
    ], check=True)
    res = subprocess.run([str(exe)], capture_output=True, text=True)
    if check_pass:
        assert res.returncode == 0, res.stdout + res.stderr
        print(res.stdout, end="")
    else:
        assert res.returncode != 0, "mutation unexpectedly passed"


def main():
    gmu = (DEV / "adreno8_gmu.c").read_text()
    gpu = (DEV / "adreno8_gpu.c").read_text()
    hfi = (DEV / "adreno8_hfi.c").read_text()
    mem = (DEV / "adreno8_memory.c").read_text()
    hw = (DEV / "adreno8_hwsched.c").read_text()
    ctx = (DEV / "adreno8_context.c").read_text()
    bo = (DEV / "adreno8_bo.c").read_text()
    disp = (ANN / "annibale_gpu_dispatch.c").read_text()

    gmu_code = "\n".join(fn(gmu, n) for n in (
        "adreno8_force_off_wait_us", "adreno8_poll_reg_mask", "adreno8_gmu_force_off",
        "adreno8_gmu_quiesce_for_return", "adreno8_gmu_clean_stop",
        "adreno8_gmu_prepare_for_restart", "adreno8_gmu_reset_for_recovery",
    ))
    hfi_code = "\n".join(fn(hfi, n) for n in (
        "adreno8_hfi_send_quiesce", "adreno8_hfi_quiesce",
        "adreno8_hfi_irq_quiesce", "adreno8_hfi_irq_resume",
    ))
    gpu_oob_force = fn(gpu, "adreno8_gpu_oob_force_release")
    mem_code = mem[mem.index("#define MEMORY_GRANULE"):]
    hw_code = hw[hw.index("static bool adreno8_hwsched_attempted"):]
    ctx_code = ctx[ctx.index("#define CONTEXT_BYTES"):]
    bo_code = bo[bo.index("static enum { BO_COLD"):]
    disp_code = disp[disp.index("uint32_t gpu_va;"):]

    def compose(hfi_s=hfi_code, mem_s=mem_code, disp_s=disp_code, oob_s=gpu_oob_force):
        return "\n".join([
            HARNESS, oob_s, mem_s, hw_code, hfi_s, gmu_code, ctx_code, bo_code, disp_s, CASES,
        ])

    mutations = [
        ("drop-wait-idle", "disp", 'bool drained = adreno8_context_wait_idle("GPU shutdown");', "bool drained = true;"),
        ("drop-dcvs-zero", "hfi", 'bool dcvs_ok = adreno8_hfi_send_quiesce(30u, dcvs_zero, 3u, "GPU shutdown DCVS zero", 250000000ULL);', "bool dcvs_ok = ((void)dcvs_zero, true);"),
        ("drop-oob-force", "oob", "gpu_gmu_write(GMU_HOST2GMU_SET, 1u << 31);", ""),
        ("swap-oob-after-slumber", "hfi",
         "\tadreno8_gpu_oob_force_release();\n\tif (dcvs_ok) {\n\t\tif (adreno8_hfi_send_quiesce(33u, slumber, 2u, \"GPU prepare slumber\", 100000000ULL)) {",
         "\tif (dcvs_ok) {\n\t\tif (adreno8_hfi_send_quiesce(33u, slumber, 2u, \"GPU prepare slumber\", 100000000ULL)) {\n\t\t\tadreno8_gpu_oob_force_release();"),
        ("drop-slumber", "hfi", 'if (adreno8_hfi_send_quiesce(33u, slumber, 2u, "GPU prepare slumber", 100000000ULL)) {', "if (((void)slumber, false)) {"),
        ("drop-ifpc-oob-restart", "disp",
         "\tif (adreno8_gpu8_ifpc) {\n\t\tadreno8_gpu_oob_release();\n\t}\n\tgpu_clean_stopped = false;",
         "\tgpu_clean_stopped = false;"),
        ("drop-lpac-fault", "mem",
         '\tadreno8_put(&adreno8_smmu, "lpac s2cr fault", SMMU_S2CR(LPAC_MATCH),\n\t\t    SMMU_S2CR_FAULT | SMMU_S2CR_SHCFG_NSH);',
         ""),
    ]

    with tempfile.TemporaryDirectory(prefix="adreno8-shutdown-") as td:
        tdir = Path(td)
        for rel, content in SYS_STUBS.items():
            p = tdir / rel
            p.parent.mkdir(parents=True, exist_ok=True)
            p.write_text(content)
        for hdr in DEV.glob("*.h"):
            (tdir / hdr.name).write_text(hdr.read_text())
        run_c(tdir, compose(), check_pass=True)

        for label, target, before, after in mutations:
            kw = {"hfi_s": hfi_code, "mem_s": mem_code, "disp_s": disp_code, "oob_s": gpu_oob_force}
            key = f"{target}_s"
            assert before in kw[key], f"missing mutation anchor {label}"
            kw[key] = kw[key].replace(before, after, 1)
            run_c(tdir, compose(**kw), check_pass=False)
        print(f"P16 shutdown/restart mutations rejected: {len(mutations)} variants")

        # Also compile real AnnibaleGPUStop + AnnibaleGPURestart from AnnibaleGPU.cpp + AnnibaleGPUWait.inc.
        gpu_cpp = (IOKIT / "AnnibaleGPU.cpp").read_text()
        wait_inc = (IOKIT / "AnnibaleGPUWait.inc").read_text()
        stop_fn = fn(gpu_cpp, "AnnibaleGPUStop")
        restart_fn = fn(wait_inc, "AnnibaleGPURestart")
        cpp_src = tdir / "iokit_stop_restart.cpp"
        cpp_exe = tdir / "iokit_stop_restart"
        cpp_src.write_text(IOKIT_TEST.replace("__STOP_AND_RESTART__", stop_fn + "\n" + restart_fn))
        subprocess.run([
            "clang++", "-std=c++17", "-Wall", "-Wextra", "-Werror",
            "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
            str(cpp_src), "-o", str(cpp_exe),
        ], check=True)
        res = subprocess.run([str(cpp_exe)], capture_output=True, text=True, check=True)
        print(res.stdout, end="")


if __name__ == "__main__":
    main()
