#!/usr/bin/env python3
"""Host ASan+UBSan unit tests for P9 native XNU system sleep (psci_smp_sleep.inc, psci_smp_start_cpu, GICv3 sleep/resume)."""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
PSCI_C = ROOT / "xnu/files/osfmk/arm64/psci_smp.c"
PSCI_SLEEP_INC = ROOT / "xnu/files/osfmk/arm64/psci_smp_sleep.inc"
GIC_C = ROOT / "xnu/files/osfmk/arm64/gic_v3_irq.c"

HARNESS = r'''
#include <assert.h>
#include <setjmp.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef __unused
#define __unused __attribute__((unused))
#endif
#ifndef __dead2
#define __dead2 __attribute__((noreturn))
#endif

#define MAX_CPUS 8
#define NSEC_PER_MSEC 1000000ULL
#define NSEC_PER_SEC  1000000000ULL
#define KERN_SUCCESS 0
#define KERN_FAILURE 5
#define KERN_NOT_SUPPORTED 46
#define ARM_CPU_ON_SLEEP_PATH 0x50535553U
#define DAIFSC_ALL 0xf
#define CNTV_CTL_EL0_IMASKED 0x2ULL
#define DSB_SY 0
#define ISB_SY 0
#define kSuccess 0

#define relaxed __ATOMIC_RELAXED
#define acquire __ATOMIC_ACQUIRE
#define release __ATOMIC_RELEASE
#define acq_rel __ATOMIC_ACQ_REL

#define os_atomic_load(p, mo)       __atomic_load_n((p), (mo))
#define os_atomic_store(p, v, mo)   __atomic_store_n((p), (v), (mo))
#define os_atomic_or(p, v, mo)      __atomic_fetch_or((p), (v), (mo))
#define os_atomic_andnot(p, v, mo)  __atomic_fetch_and((p), ~(v), (mo))
#define os_atomic_inc(p, mo)        (__atomic_fetch_add((p), 1, (mo)) + 1)
#define os_atomic_xchg(p, v, mo)    __atomic_exchange_n((p), (v), (mo))

typedef int kern_return_t;
typedef uintptr_t vm_offset_t;
typedef size_t vm_size_t;
typedef void *DTEntry;

#define PSCI_SMP_CPU_ASKED      1
#define PSCI_SMP_CPU_IN_KERNEL  2
#define PSCI_SMP_CPU_RUNNING    3
#define PSCI_SMP_CPU_OFF        4

#define PSCI_VERSION            0x84000000u
#define PSCI_CPU_OFF            0x84000002u
#define PSCI_CPU_ON             0xC4000003u
#define PSCI_AFFINITY_INFO      0xC4000004u
#define PSCI_FEATURES           0x8400000Au
#define PSCI_SYSTEM_SUSPEND     0xC400000Eu
#define PSCI_AFFINITY_OFF       1
#define PSCI_RET_NOT_SUPPORTED  (-1)
#define PSCI_SMP_START_SECONDS  5
#define PSCI_SMP_STOP_SECONDS   3

typedef struct {
    uint32_t cpu_phys_id;
    uint32_t cpu_sleep_token;
} cpu_data_t;

static cpu_data_t g_cpus[MAX_CPUS];
static int g_cur_cpu = 0;
static int master_cpu = 0;
static int g_cpu_count = 4;
static int g_max_cpu = 3;
static uint64_t g_now = 1000000ULL;
static uint64_t g_tick_step = 0;
static uint64_t g_timebase = 987654321ULL;
static uint64_t wake_abstime = 0;
static uint64_t g_reset_time_set = 0;
static unsigned g_serial_sleep_calls = 0;
static unsigned g_clean_calls = 0;
static unsigned g_flush_calls = 0;
static unsigned g_stuck_dumps = 0;
static uint32_t g_stuck_mask = 0;
static unsigned g_arm_init_cpu_calls = 0;
static cpu_data_t *g_arm_init_cdp = NULL;
static char g_log[4096];

static uint64_t g_daif_writes = 0;
static uint64_t g_cntv_ctl = 0;
static uint64_t g_icc_sre = 0;
static uint64_t g_icc_eoir = 0;
static unsigned g_icc_eoir_writes = 0;
static uint64_t g_icc_ap1r0 = 99;
static uint64_t g_icc_pmr = 0;
static uint64_t g_icc_bpr1 = 99;
static uint64_t g_icc_igrpen1 = 1;
static unsigned g_install_irq_calls = 0;
static unsigned g_its_lpis_calls = 0;

static jmp_buf g_cpu_off_jmp;
static jmp_buf g_master_resume_jmp;
static bool g_catch_cpu_off = false;
static bool g_catch_master_resume = false;
static bool g_cpu_off_refuse = false;
static int64_t g_cpu_off_ret = -3;
static int64_t g_cpu_on_ret = 0;
static int64_t g_affinity_ret[MAX_CPUS];
static unsigned g_cpu_off_calls = 0;
static unsigned g_cpu_on_calls = 0;
static unsigned g_wfi_calls = 0;
static void (*g_on_cpu_on)(int cpu);

static uint32_t psci_smp_cpu_stage[MAX_CPUS];
static uint32_t psci_smp_started;
static int32_t psci_sys_suspend_feat = PSCI_RET_NOT_SUPPORTED;
static int32_t psci_sys_off_feat = PSCI_RET_NOT_SUPPORTED;
static bool g_cpu_init_completed = true;
static bool sched_is_cpu_init_completed(void) { return g_cpu_init_completed; }
static unsigned long gVirtBase = 0xfffffe0000000000UL, gPhysBase = 0x80000000UL;
static int LowResetVectorBase;

struct psci_smp_start_fault {
    uint64_t valid, mpidr, esr, elr, far, lr, sp, unused;
} psci_smp_start_fault __attribute__((aligned(64)));

/* Minimal GICv3 MMIO backing for sleep/resume tests. */
#define GICD_CTLR               0x0000
#define GICD_CTLR_ENABLE_G1NS   (1u << 1)
#define GICD_CTLR_ARE_NS        (1u << 4)
#define GICD_CTLR_RWP           (1u << 31)
#define GICD_ISENABLER(n)       (0x0100 + 4 * (n))
#define GICD_ICENABLER(n)       (0x0180 + 4 * (n))
#define GICR_FRAME_SIZE         0x20000
#define GICR_CTLR               0x0000
#define GICR_CTLR_ENABLE_LPIS   (1u << 0)
#define GICR_WAKER              0x0014
#define GICR_WAKER_PROCSLEEP    (1u << 1)
#define GICR_WAKER_CHILDASLEEP  (1u << 2)
#define GICR_SGI_BASE           0x10000
#define GICR_IGROUPR0           (GICR_SGI_BASE + 0x0080)
#define GICR_ISENABLER0         (GICR_SGI_BASE + 0x0100)
#define GICR_ICENABLER0         (GICR_SGI_BASE + 0x0180)
#define GICR_ICPENDR0           (GICR_SGI_BASE + 0x0280)
#define GICR_ICACTIVER0         (GICR_SGI_BASE + 0x0380)
#define GICR_IPRIORITYR(n)      (GICR_SGI_BASE + 0x0400 + (n))
#define GICR_IGRPMODR0          (GICR_SGI_BASE + 0x0d00)
#define GIC_SGI_SIGNAL          0
#define GIC_SGI_STOP            1
#define GIC_INTID_VTIMER        27
#define GIC_PRIORITY_DEFAULT    0xa0
#define GIC_SPI_MOST            48
#define GIC_IAR_TAKEN           (1ULL << 63)

enum { GIC_ITS_OFF, GIC_ITS_ON, GIC_ITS_FAILED, GIC_ITS_CLOSED };
static struct { unsigned state; uint32_t lpi_cpus; } gic_its;

static uint8_t g_gicd_mem[0x1000];
static uint8_t g_gicr_mem[MAX_CPUS][GICR_FRAME_SIZE];
static vm_offset_t gicd_base = (vm_offset_t)g_gicd_mem;
static vm_offset_t gicr_base = (vm_offset_t)g_gicr_mem;
static vm_offset_t gicd_phys = 0;
static vm_size_t gicr_size = sizeof(g_gicr_mem);
static uint64_t gicr_stride = GICR_FRAME_SIZE;
static vm_offset_t gicr_cpu_base[MAX_CPUS];
static bool gicr_cpu_slept[MAX_CPUS];
static uint64_t gic_active_iar[MAX_CPUS];
static int gic_spi_lock;

struct gic_spi {
    uint32_t intid;
    void (*handler)(void *, uint32_t);
    void *context;
    uint32_t busy;
    uint64_t count;
    uint64_t requested_route;
    int last_cpu;
    uint64_t window;
    uint32_t in_window, window_most, storms;
};
static struct gic_spi gic_spi[GIC_SPI_MOST];

static uint32_t gic_read32(vm_offset_t addr) {
    /* Clear CHILDASLEEP once PROCSLEEP is cleared on GICR_WAKER. */
    uint32_t val = *(volatile uint32_t *)addr;
    return val;
}
static void gic_write32(vm_offset_t addr, uint32_t value) {
    for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
        if (addr == (vm_offset_t)(g_gicr_mem[cpu] + GICR_WAKER)) {
            if ((value & GICR_WAKER_PROCSLEEP) == 0) {
                value &= ~GICR_WAKER_CHILDASLEEP;
            }
        }
    }
    *(volatile uint32_t *)addr = value;
}

static int cpu_number(void) { return g_cur_cpu; }
static cpu_data_t *getCpuDatap(void) { return &g_cpus[g_cur_cpu]; }
static cpu_data_t *cpu_datap(int cpu) { return (cpu >= 0 && cpu <= g_max_cpu) ? &g_cpus[cpu] : NULL; }
static int ml_get_max_cpu_number(void) { return g_max_cpu; }
static int ml_get_cpu_count(void) { return g_cpu_count; }
static uint64_t mach_absolute_time(void) { return g_now += g_tick_step; }
static void nanoseconds_to_absolutetime(uint64_t ns, uint64_t *out) { *out = ns; }
static void clock_interval_to_deadline(uint32_t interval, uint32_t scale, uint64_t *deadline) {
    *deadline = g_now + (uint64_t)interval * (uint64_t)scale;
}
static void delay_for_interval(uint32_t interval, uint32_t scale) { g_now += (uint64_t)interval * (uint64_t)scale; }
static uint64_t ml_get_timebase(void) { return g_timebase; }
static void ml_set_reset_time(uint64_t t) { g_reset_time_set = t; }
static uint64_t ml_static_vtop(vm_offset_t va) { return (uint64_t)va; }
static void CleanPoC_DcacheRegion(vm_offset_t addr, vm_size_t len) { (void)addr; (void)len; g_clean_calls++; }
static void FlushPoC_DcacheRegion(vm_offset_t addr, vm_size_t len) { (void)addr; (void)len; g_flush_calls++; }
static void serial_go_to_sleep(void) { g_serial_sleep_calls++; }
static void loader_log_line(const char *s) { strlcat(g_log, s, sizeof(g_log)); }
static void annibale_stuck_cpu_dump(const char *who, uint32_t mask, bool poke) {
    (void)who; assert(!poke); g_stuck_dumps++; g_stuck_mask |= mask;
}
static void psci_smp_clean_segment(const char *name) { (void)name; g_clean_calls++; }
static const char *psci_error(int64_t s) { (void)s; return "err"; }
static void gic_its_cpu_lpis(void *param) {
    (void)param;
    g_its_lpis_calls++;
    *(volatile uint32_t *)(gicr_cpu_base[g_cur_cpu] + GICR_CTLR) |= GICR_CTLR_ENABLE_LPIS;
}
static void gic_irq_handler(void) {}
static void ml_install_interrupt_handler(void *a, int b, void *c, void (*h)(void), void *d) {
    (void)a; (void)b; (void)c; (void)h; (void)d; g_install_irq_calls++;
}
static void simple_lock_init(int *l, int v) { *l = v; }
static int SecureDTLookupEntry(void *a, const char *b, DTEntry *c) { (void)a; (void)b; (void)c; return 1; }
static int SecureDTGetProperty(DTEntry a, const char *b, void const **c, unsigned int *d) {
    (void)a; (void)b; (void)c; (void)d; return 1;
}
static vm_offset_t pe_arm_get_soc_base_phys(void) { return 0; }
static vm_offset_t ml_io_map(vm_offset_t a, vm_size_t b) { (void)a; (void)b; return 0; }
static vm_offset_t gic_find_redistributor(void) { return (vm_offset_t)g_gicr_mem[g_cur_cpu]; }
#define kprintf(...) ((void)0)
#define panic(...) do { assert(!"unexpected panic"); abort(); } while (0)

static void arm_init_cpu(cpu_data_t *cdp, uint64_t hib) {
    assert(hib == 0);
    g_arm_init_cpu_calls++;
    g_arm_init_cdp = cdp;
    if (g_catch_master_resume) {
        longjmp(g_master_resume_jmp, 1);
    }
    abort();
}

static void wsr_reg(const char *reg, uint64_t val) {
    if (strcmp(reg, "DAIFSet") == 0) g_daif_writes = val;
    else if (strcmp(reg, "CNTV_CTL_EL0") == 0) g_cntv_ctl = val;
    else if (strcmp(reg, "ICC_SRE_EL1") == 0) g_icc_sre = val;
    else if (strcmp(reg, "ICC_EOIR1_EL1") == 0) { g_icc_eoir = val; g_icc_eoir_writes++; }
    else if (strcmp(reg, "ICC_AP1R0_EL1") == 0) g_icc_ap1r0 = val;
    else if (strcmp(reg, "ICC_PMR_EL1") == 0) g_icc_pmr = val;
    else if (strcmp(reg, "ICC_BPR1_EL1") == 0) g_icc_bpr1 = val;
    else if (strcmp(reg, "ICC_IGRPEN1_EL1") == 0) g_icc_igrpen1 = val;
    else assert(!"unknown sysreg write");
}
static uint64_t rsr_reg(const char *reg) {
    if (strcmp(reg, "ICC_SRE_EL1") == 0) return g_icc_sre;
    assert(!"unknown sysreg read");
    return 0;
}
#define __builtin_arm_wsr(reg, val) wsr_reg(reg, (uint64_t)(val))
#define __builtin_arm_wsr64(reg, val) wsr_reg(reg, (uint64_t)(val))
#define __builtin_arm_rsr64(reg) rsr_reg(reg)
#define __builtin_arm_dsb(x) ((void)(x))
#define __builtin_arm_isb(x) ((void)(x))
#define __builtin_arm_wfi() do { g_wfi_calls++; if (g_catch_cpu_off) longjmp(g_cpu_off_jmp, 2); } while (0)

static int64_t psci_call(uint64_t fn, uint64_t a1, uint64_t a2, uint64_t a3) {
    (void)a2; (void)a3;
    if (fn == PSCI_CPU_OFF) {
        g_cpu_off_calls++;
        if (g_cpu_off_refuse) return g_cpu_off_ret;
        if (g_catch_cpu_off) longjmp(g_cpu_off_jmp, 1);
        return 0;
    }
    if (fn == PSCI_CPU_ON) {
        g_cpu_on_calls++;
        if (g_cpu_on_ret != 0) return g_cpu_on_ret;
        for (int cpu = 0; cpu <= g_max_cpu; cpu++) {
            if (g_cpus[cpu].cpu_phys_id == a1 && g_on_cpu_on) {
                g_on_cpu_on(cpu);
                break;
            }
        }
        return 0;
    }
    if (fn == PSCI_AFFINITY_INFO) {
        for (int cpu = 0; cpu <= g_max_cpu; cpu++) {
            if (g_cpus[cpu].cpu_phys_id == a1) return g_affinity_ret[cpu];
        }
        return -2;
    }
    return -1;
}

__GIC_FUNCS__
__PSCI_START_FUNC__
__PSCI_SLEEP_INC__

static int g_start_cpu_target = -1;
static uint32_t g_start_cpu_next_stage = PSCI_SMP_CPU_RUNNING;
static void on_cpu_on_set_stage(int cpu) {
    assert(cpu == g_start_cpu_target);
    os_atomic_store(&psci_smp_cpu_stage[cpu], g_start_cpu_next_stage, release);
}

static void reset_all(void) {
    memset(g_cpus, 0, sizeof(g_cpus));
    memset(g_gicd_mem, 0, sizeof(g_gicd_mem));
    memset(g_gicr_mem, 0, sizeof(g_gicr_mem));
    memset(gicr_cpu_base, 0, sizeof(gicr_cpu_base));
    memset(gicr_cpu_slept, 0, sizeof(gicr_cpu_slept));
    memset(gic_active_iar, 0, sizeof(gic_active_iar));
    memset(gic_spi, 0, sizeof(gic_spi));
    memset(psci_smp_cpu_stage, 0, sizeof(psci_smp_cpu_stage));
    memset(&psci_syssleep, 0, sizeof(psci_syssleep));
    memset(g_affinity_ret, 0, sizeof(g_affinity_ret));
    memset(g_log, 0, sizeof(g_log));
    gic_its.state = GIC_ITS_OFF;
    gic_its.lpi_cpus = 0;
    g_cur_cpu = master_cpu = 0;
    g_cpu_count = 4;
    g_max_cpu = 3;
    psci_smp_started = 0x0eu; /* cpus 1, 2, 3 started */
    psci_sys_suspend_feat = -1;
    psci_sys_off_feat = -1;
    g_cpu_init_completed = true;
    g_now = 1000000ULL;
    g_tick_step = 0;
    wake_abstime = 0;
    g_reset_time_set = 0;
    g_serial_sleep_calls = g_clean_calls = g_flush_calls = g_stuck_dumps = 0;
    g_stuck_mask = 0;
    g_arm_init_cpu_calls = g_cpu_off_calls = g_cpu_on_calls = g_wfi_calls = 0;
    g_icc_eoir_writes = g_install_irq_calls = g_its_lpis_calls = 0;
    g_daif_writes = g_cntv_ctl = g_icc_sre = g_icc_eoir = g_icc_pmr = 0;
    g_icc_ap1r0 = g_icc_bpr1 = 99;
    g_icc_igrpen1 = 1;
    g_cpu_off_refuse = false;
    g_cpu_on_ret = 0;
    g_on_cpu_on = NULL;
    g_cpus[0].cpu_phys_id = 0x00500u;
    g_cpus[1].cpu_phys_id = 0x00100u;
    g_cpus[2].cpu_phys_id = 0x10000u;
    g_cpus[3].cpu_phys_id = 0x10100u;
    for (int i = 0; i < 4; i++) {
        gicr_cpu_base[i] = (vm_offset_t)g_gicr_mem[i];
        psci_smp_cpu_stage[i] = PSCI_SMP_CPU_RUNNING;
        g_affinity_ret[i] = PSCI_AFFINITY_OFF;
    }
    /* Pretend two shared SPIs are enabled in GICD (INTID 40 on master, INTID 778 on master). */
    *(volatile uint32_t *)(gicd_base + GICD_ISENABLER(40 / 32)) = 1u << (40 % 32);
    *(volatile uint32_t *)(gicd_base + GICD_ICENABLER(40 / 32)) = 0;
    gic_spi[0].intid = 40;  gic_spi[0].requested_route = 0x00500u;
    gic_spi[1].intid = 778; gic_spi[1].requested_route = 0x00500u;
}

int main(void) {
    char report[2048];

    /* 1. Default and invalid syssleep boot-args keep system sleep disabled. */
    reset_all();
    assert(!psci_smp_syssleep_init(false, 0) && !psci_smp_syssleep_allowed());
    assert(!psci_smp_syssleep_init(true, 0) && !psci_smp_syssleep_allowed());
    assert(!psci_smp_syssleep_init(true, 2) && psci_syssleep.invalid_arg && !psci_smp_syssleep_allowed());
    assert(psci_smp_syssleep_arm(true) == KERN_NOT_SUPPORTED);

    /* 2. Single-core refuses syssleep even when syssleep=1 was passed. */
    reset_all();
    g_cpu_count = 1;
    assert(psci_smp_syssleep_init(true, 1));
    assert(!psci_smp_syssleep_allowed());
    assert(psci_smp_syssleep_arm(true) == KERN_NOT_SUPPORTED);

    /* 3. SMP + syssleep=1 arms a single-shot permit, gated on sched_is_cpu_init_completed(). */
    reset_all();
    assert(psci_smp_syssleep_init(true, 1));
    g_cpu_init_completed = false;
    assert(!psci_smp_syssleep_allowed());
    g_cpu_init_completed = true;
    assert(psci_smp_syssleep_allowed());
    assert(gic_v3_irq_non_master_spis(0x00500u) == 0);
    gic_spi[1].requested_route = 0x10000u;
    assert(gic_v3_irq_non_master_spis(0x00500u) == 1);
    gic_spi[1].requested_route = 0x00500u;

    /* 4. Secondary psci_smp_cpu_sleep_off(): preserves GICD SPIs, sets sleep token + OFF stage, calls PSCI_CPU_OFF. */
    g_cur_cpu = 1;
    gic_active_iar[1] = 27ULL | GIC_IAR_TAKEN;
    g_catch_cpu_off = true;
    int rc = setjmp(g_cpu_off_jmp);
    if (rc == 0) {
        psci_smp_cpu_sleep_off();
    }
    g_catch_cpu_off = false;
    assert(rc == 1 && g_cpu_off_calls == 1);
    assert(g_daif_writes == DAIFSC_ALL && g_cntv_ctl == CNTV_CTL_EL0_IMASKED);
    assert(g_icc_eoir_writes == 1 && g_icc_eoir == 27ULL && gic_active_iar[1] == 0);
    assert(g_icc_igrpen1 == 0 && gicr_cpu_slept[1]);
    assert(*(volatile uint32_t *)(gicr_cpu_base[1] + GICR_ICENABLER0) == 0xffffffffu);
    assert(*(volatile uint32_t *)(gicd_base + GICD_ICENABLER(40 / 32)) == 0); /* shared SPI NOT masked! */
    assert(g_cpus[1].cpu_sleep_token == ARM_CPU_ON_SLEEP_PATH);
    assert(psci_smp_cpu_stage[1] == PSCI_SMP_CPU_OFF);
    assert(psci_syssleep.secondary_off_count[1] == 1 && (psci_syssleep.slept_secondary_mask & (1u << 1)));

    /* 5. PSCI_CPU_OFF refusal on CPU 2 records error and parks in WFI. */
    g_cur_cpu = 2;
    g_cpu_off_refuse = true;
    g_cpu_off_ret = -3;
    g_catch_cpu_off = true;
    rc = setjmp(g_cpu_off_jmp);
    if (rc == 0) {
        psci_smp_cpu_sleep_off();
    }
    g_catch_cpu_off = false;
    g_cpu_off_refuse = false;
    assert(rc == 2 && g_wfi_calls == 1 && psci_syssleep.cpu_off_refusals == 1 && psci_syssleep.last_cpu_off_err[2] == -3);
    assert(g_cpus[2].cpu_sleep_token == ARM_CPU_ON_SLEEP_PATH && psci_smp_cpu_stage[2] == PSCI_SMP_CPU_OFF);

    /* Put CPU 3 offline cleanly too. */
    g_cur_cpu = 3;
    g_catch_cpu_off = true;
    if (setjmp(g_cpu_off_jmp) == 0) {
        psci_smp_cpu_sleep_off();
    }
    g_catch_cpu_off = false;

    /* 6. Master sleep consumes permit, confirms all 3 secondaries off, sleeps GIC, and jumps to arm_init_cpu(). */
    g_cur_cpu = 0;
    g_icc_igrpen1 = 1;
    g_catch_master_resume = true;
    rc = setjmp(g_master_resume_jmp);
    if (rc == 0) {
        psci_smp_master_sleep();
    }
    g_catch_master_resume = false;
    assert(rc == 1 && g_arm_init_cpu_calls == 1 && g_arm_init_cdp == &g_cpus[0]);
    assert(wake_abstime == g_timebase && g_reset_time_set == UINT64_MAX);
    assert(g_serial_sleep_calls == 1 && gicr_cpu_slept[0] && g_icc_igrpen1 == 0);
    assert(psci_syssleep.cycles_entered == 1 && psci_syssleep.cycles_resumed == 1);
    assert(psci_syssleep.secondary_timeouts == 0 && psci_syssleep.last_slept_secondary_mask == 0x0eu);
    assert(!psci_smp_syssleep_allowed()); /* single-shot permit consumed: no powerd loop */

    /* 7. GICv3 resume re-initializes GICR_WAKER, PPI 27 + SGI 0/1, ICC_*, and ITS EnableLPIs when slept. */
    gic_its.state = GIC_ITS_ON;
    gic_its.lpi_cpus = 0x0fu;
    *(volatile uint32_t *)(gicr_cpu_base[0] + GICR_WAKER) = GICR_WAKER_PROCSLEEP | GICR_WAKER_CHILDASLEEP;
    *(volatile uint32_t *)(gicr_cpu_base[0] + GICR_ISENABLER0) = 0;
    *(volatile uint32_t *)(gicr_cpu_base[0] + GICR_CTLR) = 0;
    g_icc_sre = 0; g_icc_pmr = 0; g_icc_igrpen1 = 0; g_icc_ap1r0 = 7; g_icc_bpr1 = 7;
    gic_v3_irq_cpu_init();
    assert(!gicr_cpu_slept[0]);
    assert((g_icc_sre & 1) == 1 && g_icc_pmr == 0xff && g_icc_ap1r0 == 0 && g_icc_bpr1 == 0 && g_icc_igrpen1 == 1);
    assert((*(volatile uint32_t *)(gicr_cpu_base[0] + GICR_WAKER) & (GICR_WAKER_PROCSLEEP | GICR_WAKER_CHILDASLEEP)) == 0);
    assert((*(volatile uint32_t *)(gicr_cpu_base[0] + GICR_ISENABLER0) & ((1u << 27) | (1u << 0) | (1u << 1))) ==
           ((1u << 27) | (1u << 0) | (1u << 1)));
    assert(g_its_lpis_calls == 1 && (*(volatile uint32_t *)(gicr_cpu_base[0] + GICR_CTLR) & GICR_CTLR_ENABLE_LPIS));
    assert(g_install_irq_calls == 0); /* resume path skips redundant handler reinstall */
    /* Second call while not slept is a clean no-op. */
    g_icc_pmr = 0x42;
    gic_v3_irq_cpu_init();
    assert(g_icc_pmr == 0x42);

    /* 8. psci_smp_start_cpu() regression: PSCI_SMP_CPU_OFF (4) must NOT falsely satisfy RUNNING (3). */
    g_cur_cpu = 0;
    g_start_cpu_target = 1;
    g_start_cpu_next_stage = PSCI_SMP_CPU_OFF; /* stays OFF -> must time out and return KERN_FAILURE */
    g_on_cpu_on = on_cpu_on_set_stage;
    assert(psci_smp_start_cpu(1) == KERN_FAILURE);
    psci_smp_note_start_result(1, KERN_FAILURE);
    assert(psci_syssleep.wake_failures == 1 && (psci_syssleep.failed_secondary_mask & (1u << 1)));
    assert(psci_smp_syssleep_arm(true) == KERN_FAILURE); /* refuses re-arm while a secondary failed */

    /* Now CPU 1 transitions to PSCI_SMP_CPU_RUNNING -> succeeds and clears failure bit. */
    g_start_cpu_next_stage = PSCI_SMP_CPU_RUNNING;
    assert(psci_smp_start_cpu(1) == KERN_SUCCESS);
    psci_smp_note_start_result(1, KERN_SUCCESS);
    assert((psci_syssleep.resumed_secondary_mask & (1u << 1)) && psci_syssleep.failed_secondary_mask == 0);
    assert(psci_smp_syssleep_arm(true) == KERN_SUCCESS && psci_smp_syssleep_allowed());

    /* 9. Master sleep bounded secondary timeout logs + dumps ONLY stuck CPU 2 (CPU 1 and CPU 3 are offline,
     * and CPU 3 must still confirm offline even after CPU 2 exhausts the shared deadline). */
    psci_smp_cpu_stage[1] = PSCI_SMP_CPU_OFF;
    g_cpus[1].cpu_sleep_token = ARM_CPU_ON_SLEEP_PATH;
    g_cpus[2].cpu_sleep_token = 0; /* stuck secondary */
    g_cpus[3].cpu_sleep_token = ARM_CPU_ON_SLEEP_PATH;
    psci_smp_cpu_stage[3] = PSCI_SMP_CPU_OFF;
    g_tick_step = 500000000ULL;    /* advance 500 ms per check */
    g_catch_master_resume = true;
    if (setjmp(g_master_resume_jmp) == 0) {
        psci_smp_master_sleep();
    }
    g_catch_master_resume = false;
    assert(psci_syssleep.secondary_timeouts == 1 && g_stuck_dumps == 1 && g_stuck_mask == (1u << 2));
    assert(strstr(g_log, "cpu 2 did not confirm offline") != NULL);

    /* 10. Report string contains expected keys. */
    psci_sys_suspend_feat = 0;
    psci_sys_off_feat = 0;
    int n = psci_smp_syssleep_report(report, sizeof(report));
    assert(n > 0);
    assert(strstr(report, "mode=1 enabled=1 invalid_arg=0 permits=0 allowed=0 sys_suspend_feat=0 sys_off_feat=0 cpu_init=1") != NULL);
    assert(strstr(report, "cycles=2/2 secondary_timeouts=1 cpu_off_refusals=1 wake_failures=1") != NULL);
    puts("P9 PSCI system sleep + GICv3 sleep/resume: PASS");
    return 0;
}
'''


def extract_func(src: str, signature: str) -> str:
    return src[src.index(signature):].split("\n}\n", 1)[0] + "\n}\n"


def main() -> None:
    gic_src = GIC_C.read_text()
    psci_src = PSCI_C.read_text()
    sleep_inc = PSCI_SLEEP_INC.read_text()

    gic_funcs = (
        extract_func(gic_src, "void\ngic_v3_irq_cpu_sleep(")
        + "\n"
        + extract_func(gic_src, "uint32_t\ngic_v3_irq_non_master_spis(")
        + "\n"
        + extract_func(gic_src, "void\ngic_v3_irq_cpu_init(")
    )
    psci_start = extract_func(psci_src, "kern_return_t\npsci_smp_start_cpu(")
    # Remove duplicate extern declarations since harness defines them static.
    sleep_inc_test = re.sub(r"^extern uint64_t wake_abstime;\n", "", sleep_inc, flags=re.M)
    sleep_inc_test = re.sub(r"^extern bool sched_is_cpu_init_completed\(void\);\n", "", sleep_inc_test, flags=re.M)

    code = (
        HARNESS
        .replace("__GIC_FUNCS__", gic_funcs)
        .replace("__PSCI_START_FUNC__", psci_start)
        .replace("__PSCI_SLEEP_INC__", sleep_inc_test)
    )

    with tempfile.TemporaryDirectory(prefix="psci-syssleep-") as td:
        src = Path(td) / "test.c"
        exe = Path(td) / "test"
        src.write_text(code)
        subprocess.run([
            "clang", "-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
            "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
            str(src), "-o", str(exe),
        ], check=True)
        subprocess.run([str(exe)], check=True, timeout=30)


if __name__ == "__main__":
    main()
