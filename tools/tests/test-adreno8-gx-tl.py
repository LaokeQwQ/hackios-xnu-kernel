#!/usr/bin/env python3
"""Host ASan+UBSan tests for gpu_tl=1 SM8750 GX clock-cycle and CX GBIF/GMU counter capture."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DEV = ROOT / "xnu/files/bsd/dev/adreno8"
GPU_SRC = (DEV / "adreno8_gpu.c").read_text()
HFI_SRC = (DEV / "adreno8_hfi.c").read_text()
HFI_SLICE = HFI_SRC[HFI_SRC.index("static unsigned adreno8_hfi_seq;"):HFI_SRC.index("/* ---- step 12:")]


def build_gpu_test_source():
    body = GPU_SRC[GPU_SRC.index("enum gpu_state"):]
    return r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <stdarg.h>

typedef uintptr_t vm_offset_t;
#define ADRENO8_MEM_READ 1u
#define ADRENO8_MEM_WRITE 2u
#define ADRENO8_MEM_EXEC 4u
#define ADRENO8_MEM_PRIV 8u
#define ADRENO8_SECURE_IOVA_START 0x60000000u
#define ANNIBALE_LLCC_GPU 1u
#define ANNIBALE_LLCC_GPUHTW 2u
#define GMU(n) (4u * (n) - 0x37000u)
#define GMU_PWR_CLK_STATUS GMU(0x1f7e8)
#define GMU_GMU2HOST_INFO GMU(0x1f992)
#define GMU_GMU2HOST_CLR GMU(0x1f991)
#define GMU_HOST2GMU_SET GMU(0x1f994)
#define GMU_AHB_FENCE_STATUS GMU(0x23b13)
#define GMU_PWR_GX_UP(v) (((v) & 3u) == 0u)
#define SMMU_SGFSR 0x48u
#define A8_COUNT(a) (sizeof(a) / sizeof((a)[0]))
#define printf mock_printf

struct adreno8_block { const char *name; uint32_t phys, size; vm_offset_t base; };
struct adreno8_memory { const char *name; uint32_t gpu_address, size; vm_offset_t memory; };

static uint32_t g_gpu_mmio[0x10000];
static uint32_t g_gmu_mmio[0x1a000];
static struct adreno8_block adreno8_gpu = { "gpu", 0x03d00000, sizeof(g_gpu_mmio), (vm_offset_t)g_gpu_mmio };
static struct adreno8_block adreno8_gmu = { "gmu", 0x03d37000, sizeof(g_gmu_mmio), (vm_offset_t)g_gmu_mmio };
static struct adreno8_block adreno8_smmu = { "smmu", 0, 0, 0 };

static bool adreno8_direct_ring = false;
static bool adreno8_gpu8_ifpc = true;
static bool adreno8_gpu8_preempt = false;
static bool adreno8_gpu8_keep = true;
static bool adreno8_gpu8_return = false;
static bool adreno8_reset_required = false;
static unsigned adreno8_step = 18;
static unsigned adreno8_newest_step = 18;
static unsigned adreno8_skip_steps = 0;
static unsigned adreno8_pause_ms = 0;
static struct { bool is_on; } adreno8_gpu_space = { false };
static uint32_t g_gpu_tl_arg = 0;
static unsigned g_printf_calls = 0;
static unsigned g_gx_accesses = 0;
static unsigned g_oob_set_writes = 0;
static unsigned g_oob_clr_writes = 0;
static unsigned g_flush_polls = 0;
static unsigned g_flush_ready_at = 1;
static bool g_cp0_rollover = false;
static unsigned g_cp0_hi_reads = 0;
static bool g_hwsched_ok = true;
static bool g_mem_ok = true;
static bool g_faulted = false;

static int mock_printf(const char *fmt, ...) { (void)fmt; g_printf_calls++; return 0; }
static void loader_log_line(const char *line) { (void)line; }
static void adreno8_settle(void) {}
static void adreno8_sleep_us(uint32_t us) { (void)us; }
static void adreno8_hold(bool hard) { (void)hard; }
static bool adreno8_unit_wake(void) { return true; }
static bool adreno8_hwsched_ready(void) { return g_hwsched_ok; }
static bool adreno8_ordinary_ready(void) { return false; }
static bool adreno8_gpu_memory_ready(void) { return g_mem_ok; }
static bool adreno8_gpu_faulted(void) { return g_faulted; }
static bool adreno8_hfi_poll(void) { return true; }
static bool adreno8_hwsched_raw(const uint32_t *w, uint32_t c, const char *s) { (void)w; (void)c; (void)s; return true; }
static bool annibale_llcc_activate(uint32_t id) { (void)id; return false; }
static const uint8_t *annibale_image_file(const char *d, const char *n, uint64_t *s, int *k) { (void)d; (void)n; (void)s; (void)k; return NULL; }
static struct adreno8_memory *adreno8_gpu_alloc(const char *n, uint32_t sz, uint32_t al, uint32_t fl) { (void)n; (void)sz; (void)al; (void)fl; return NULL; }
static bool adreno8_memory_publish(struct adreno8_memory *m, uint32_t o, uint32_t s) { (void)m; (void)o; (void)s; return true; }
static bool adreno8_memory_acquire(struct adreno8_memory *m, uint32_t o, uint32_t s) { (void)m; (void)o; (void)s; return true; }
static uint32_t adreno8_get(struct adreno8_block *b, const char *n, uint32_t o) { (void)b; (void)n; (void)o; return 0; }
static void adreno8_put(struct adreno8_block *b, const char *n, uint32_t o, uint32_t v) { (void)b; (void)n; (void)o; (void)v; }
static void adreno8_hfi_hang_dump(void) {}
static void adreno8_bo_dump_tree(uint64_t a, uint32_t w) { (void)a; (void)w; }
static void adreno8_bo_describe_owner(const char *l, uint64_t a) { (void)l; (void)a; }
static void adreno8_bo_dump_words(const char *w, uint64_t a, uint32_t n) { (void)w; (void)a; (void)n; }
static bool adreno8_space_faulted(const void *s) { (void)s; return false; }
static bool adreno8_gpu_memory_verify(void) { return true; }
static void adreno8_context_describe_inflight(void) {}
static bool adreno8_translation_walk(const void *s, uint32_t a, uint32_t l, uint32_t f, uint32_t m) { (void)s; (void)a; (void)l; (void)f; (void)m; return true; }
static bool PE_parse_boot_argn(const char *name, void *out, int size) {
    if (strcmp(name, "gpu_tl") == 0 && size == (int)sizeof(uint32_t)) {
        *(uint32_t *)out = g_gpu_tl_arg;
        return true;
    }
    return false;
}

#include "adreno8_gpu_private.h"

static uint32_t adreno8_rd(vm_offset_t addr) {
    if (addr >= adreno8_gpu.base && addr < adreno8_gpu.base + adreno8_gpu.size) {
        uint32_t reg = (uint32_t)((addr - adreno8_gpu.base) / 4u);
        if (reg < 0x3c00u)
            g_gx_accesses++;
        if (reg == GEN8_RBBM_PERFCTR_FLUSH_HOST_STATUS) {
            g_flush_polls++;
            return (g_flush_ready_at != 0 && g_flush_polls >= g_flush_ready_at) ? 1u : 0u;
        }
        if (reg == GEN8_RBBM_PERFCTR_CP_0_HI && g_cp0_rollover) {
            g_cp0_hi_reads++;
            if (g_cp0_hi_reads == 1u) {
                g_gpu_mmio[GEN8_RBBM_PERFCTR_CP_0_LO] = 0xffffffffu;
                return 0x0u;
            }
            g_gpu_mmio[GEN8_RBBM_PERFCTR_CP_0_LO] = 0x00000042u;
            return 0x1u;
        }
        return g_gpu_mmio[reg];
    }
    if (addr >= adreno8_gmu.base && addr < adreno8_gmu.base + adreno8_gmu.size) {
        uint32_t off = (uint32_t)(addr - adreno8_gmu.base);
        return g_gmu_mmio[off / 4u];
    }
    assert(false);
    return 0;
}

static void adreno8_wr(vm_offset_t addr, uint32_t val) {
    if (addr >= adreno8_gpu.base && addr < adreno8_gpu.base + adreno8_gpu.size) {
        uint32_t reg = (uint32_t)((addr - adreno8_gpu.base) / 4u);
        if (reg < 0x3c00u)
            g_gx_accesses++;
        g_gpu_mmio[reg] = val;
        return;
    }
    if (addr >= adreno8_gmu.base && addr < adreno8_gmu.base + adreno8_gmu.size) {
        uint32_t off = (uint32_t)(addr - adreno8_gmu.base);
        if (off == GMU_HOST2GMU_SET) {
            if (val & (1u << 30)) {
                g_oob_set_writes++;
                g_gmu_mmio[GMU_GMU2HOST_INFO / 4u] |= (1u << 31);
            }
            if (val & (1u << 31))
                g_oob_clr_writes++;
        } else if (off == GMU_GMU2HOST_CLR) {
            g_gmu_mmio[GMU_GMU2HOST_INFO / 4u] &= ~val;
        }
        g_gmu_mmio[off / 4u] = val;
        return;
    }
    assert(false);
}

''' + body + r'''
#undef printf

int main(void) {
    uint32_t pwrup_buf[1024];
    struct adreno8_memory pwrup_mem = { "powerup", 0x10000000u, sizeof(pwrup_buf), (vm_offset_t)pwrup_buf };
    powerup = &pwrup_mem;

    /* 1. gpu_tl=0: zero perf counter writes, zero dynamic powerup entries added. */
    memset(g_gpu_mmio, 0, sizeof(g_gpu_mmio));
    memset(g_gmu_mmio, 0, sizeof(g_gmu_mmio));
    g_gpu_tl_arg = 0;
    gpu_tl_perf_mode = -1;
    oob_acked = true;
    oob_held = true;
    gpu_state = GPU_PREPARED;
    g_gmu_mmio[GMU_PWR_CLK_STATUS / 4u] = 0u;
    g_gmu_mmio[GMU(GEN8_GMUCX_POWER_COUNTER_SELECT_XOCLK_0) / 4u] = 0x20u;
    gpu_tl_config_counters();
    assert(g_gmu_mmio[GMU(GEN8_GMUCX_POWER_COUNTER_SELECT_XOCLK_0) / 4u] == 0x20u);
    assert(g_gpu_mmio[GEN8_GBIF_PERF_PWR_CNT_EN] == 0u);
    assert(g_gpu_mmio[GEN8_CP_PERFCTR_CP_SEL_0] == 0u);
    assert(g_gpu_mmio[GEN8_RBBM_PERFCTR_CNTL] == 0u);
    assert(g_gpu_mmio[GEN8_RBBM_SLICE_PERFCTR_CNTL] == 0u);
    assert(gpu_tl_powerup_dynamic_count() == 0u);
    assert(gpu_powerup_list());
    uint32_t dyn0 = pwrup_buf[3] >> 16;

    /* 2. gpu_tl=1: exact SM8750 register programming + 3 IFPC dynamic entries (SLICE last). */
    g_gpu_tl_arg = 1;
    gpu_tl_perf_mode = -1;
    gpu_tl_config_counters();
    assert((g_gmu_mmio[GMU(GEN8_GMUCX_POWER_COUNTER_SELECT_XOCLK_0) / 4u] & 0xffffu) == ((0x0fu << 8) | 0x20u));
    assert(g_gpu_mmio[GEN8_GBIF_PWR_CNT_SEL] == 0x0100u);
    assert(g_gpu_mmio[GEN8_GBIF_PERF_CNT_SEL_0] == ((173u << 24) | (70u << 16) | (68u << 8) | 152u));
    assert(g_gpu_mmio[GEN8_GBIF_PERF_CNT_SEL_1] == ((174u << 16) | (172u << 8) | 175u));
    assert(g_gpu_mmio[GEN8_GBIF_PERF_PWR_CNT_EN] == (0x7fu | (0x3u << 16)));
    assert(g_gpu_mmio[GEN8_CP_PERFCTR_CP_SEL_0] == 1u);
    assert(g_gpu_mmio[GEN8_RBBM_PERFCTR_CNTL] == 1u);
    assert(g_gpu_mmio[GEN8_RBBM_SLICE_PERFCTR_CNTL] == 1u);
    assert(gpu_tl_powerup_dynamic_count() == 3u);
    assert(gpu_powerup_list());
    uint32_t dyn1 = pwrup_buf[3] >> 16;
    assert(dyn1 == dyn0 + 3u);
    uint32_t total_words = 4u + 2u * ((pwrup_buf[3] & 0xffu) + ((pwrup_buf[3] >> 8) & 0xffu)) + 3u * dyn1;
    assert(pwrup_buf[total_words - 9] == 0u && pwrup_buf[total_words - 8] == GEN8_CP_PERFCTR_CP_SEL_0 && pwrup_buf[total_words - 7] == 1u);
    assert(pwrup_buf[total_words - 6] == 0u && pwrup_buf[total_words - 5] == GEN8_RBBM_PERFCTR_CNTL && pwrup_buf[total_words - 4] == 1u);
    assert(pwrup_buf[total_words - 3] == 0u && pwrup_buf[total_words - 2] == GEN8_RBBM_SLICE_PERFCTR_CNTL && pwrup_buf[total_words - 1] == 1u);

    /* 3. GX collapsed (!GMU_PWR_GX_UP): ZERO GX MMIO accesses, ZERO OOB writes, valid CX counters. */
    gpu_state = GPU_TESTED;
    oob_held = false;
    adreno8_gpu8_ifpc = true;
    g_gmu_mmio[GMU_PWR_CLK_STATUS / 4u] = 3u;
    g_gmu_mmio[GMU(GEN8_GMUCX_POWER_COUNTER_XOCLK_L_0) / 4u] = 192000u;
    g_gmu_mmio[GMU(GEN8_GMUCX_POWER_COUNTER_XOCLK_L_1) / 4u] = 9600u;
    g_gmu_mmio[GMU(GEN8_GMUCX_POWER_COUNTER_XOCLK_L_4) / 4u] = 12u;
    g_gpu_mmio[GEN8_GBIF_PWR_CNT_LO_0] = 50000u;
    g_gpu_mmio[GEN8_GBIF_PWR_CNT_LO_1] = 60000u;
    g_gpu_mmio[GEN8_GBIF_PERF_CNT_LO_0] = 10000u;
    g_gpu_mmio[GEN8_GBIF_PERF_CNT_LO_1] = 41000u;
    g_gpu_mmio[GEN8_GBIF_PERF_CNT_LO_2] = 9000u;
    g_gpu_mmio[GEN8_GBIF_PERF_CNT_LO_3] = 240000u;
    g_gpu_mmio[GEN8_GBIF_PERF_CNT_LO_4] = 960000u;
    g_gpu_mmio[GEN8_GBIF_PERF_CNT_LO_5] = 400u;
    g_gpu_mmio[GEN8_GBIF_PERF_CNT_LO_6] = 800u;
    g_gx_accesses = 0; g_oob_set_writes = 0; g_oob_clr_writes = 0; g_printf_calls = 0;
    uint64_t sample[14];
    bool gx_valid = true;
    assert(adreno8_gpu_tl_sample(sample, &gx_valid));
    assert(!gx_valid && sample[6] == 0u);
    assert(g_gx_accesses == 0u && g_oob_set_writes == 0u && g_oob_clr_writes == 0u);
    assert(sample[0] == 192000u && sample[1] == 9600u && sample[2] == 12u);
    assert(sample[3] == 50000u && sample[4] == 60000u && sample[5] == 10000u);
    assert(sample[8] == 41000u && sample[9] == 9000u && sample[10] == 240000u);
    assert(sample[11] == 960000u && sample[12] == 400u && sample[13] == 800u);

    /* 4. GX up + IFPC active: quiet temporary OOB, RBBM flush, 64-bit hi/lo/hi rollover retry. */
    g_gmu_mmio[GMU_PWR_CLK_STATUS / 4u] = 0u;
    g_flush_polls = 0; g_flush_ready_at = 2;
    g_cp0_rollover = true; g_cp0_hi_reads = 0;
    g_oob_set_writes = 0; g_oob_clr_writes = 0; g_printf_calls = 0;
    assert(adreno8_gpu_tl_sample(sample, &gx_valid));
    assert(gx_valid && sample[6] == 0x100000042ULL);
    assert(g_oob_set_writes == 1u && g_oob_clr_writes == 1u && !oob_held && g_printf_calls == 0u);

    /* 5. Flush timeout: gx_valid=false, OOB quietly released, gpu_state stays GPU_TESTED. */
    g_cp0_rollover = false;
    g_flush_polls = 0; g_flush_ready_at = 0;
    g_oob_set_writes = 0; g_oob_clr_writes = 0; g_printf_calls = 0;
    assert(adreno8_gpu_tl_sample(sample, &gx_valid));
    assert(!gx_valid && sample[6] == 0u && gpu_state == GPU_TESTED);
    assert(g_oob_set_writes == 1u && g_oob_clr_writes == 1u && !oob_held && g_printf_calls == 0u);

    /* 6. Shutdown quiesce blocks sampling; recovery clears quiesce and bumps generation. */
    adreno8_gpu_oob_force_release();
    g_gx_accesses = 0; g_oob_set_writes = 0;
    assert(!adreno8_gpu_tl_sample(sample, &gx_valid));
    assert(g_gx_accesses == 0u && g_oob_set_writes == 0u);
    adreno8_gpu_reset_for_recovery();
    gpu_state = GPU_TESTED;
    g_flush_polls = 0; g_flush_ready_at = 1;
    g_gpu_mmio[GEN8_RBBM_PERFCTR_CP_0_HI] = 0u;
    g_gpu_mmio[GEN8_RBBM_PERFCTR_CP_0_LO] = 777u;
    assert(adreno8_gpu_tl_sample(sample, &gx_valid));
    assert(gx_valid && sample[6] == 777u && sample[7] == 1u);

    puts("adreno8_gpu.c gpu_tl=1 counter tests: PASS");
    return 0;
}
'''


def build_hfi_test_source():
    return r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
#include "adreno8_wire_private.h"

#define scnprintf snprintf
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define SYSCTL_DECL(x) extern int x
#define SYSCTL_STRING(tree, n, name, ...) extern int name##_unused
#define SYSCTL_UINT(tree, n, name, ...) extern int name##_unused
#define NSEC_PER_USEC 1000ull
#define NSEC_PER_MSEC 1000000ull
#define KERN_SUCCESS 0
#define THREAD_UNINT 0
#define THREAD_AWAKENED 0
#define THREAD_CONTINUE_NULL 0
#define SECURE_MODE_TRANSLATION_B 4u
#define GMU_HOST2GMU_SET 0u
#define GMU_GMU2HOST_INFO 4u
#define GMU_GMU2HOST_CLR 8u
#define GMU_FW_INIT_RESULT 12u
#define GMU_ALWAYS_ON_LO 16u
#define GMU_ALWAYS_ON_HI 20u
#define GMU_GMU2HOST_MASK 24u
#define GMU_FW_FAILED 0xe00u

typedef uintptr_t vm_offset_t;
typedef int kern_return_t;
typedef void *event_t;
struct block { vm_offset_t base; };

static uint32_t g_regs[8];
static struct block adreno8_gmu = { (vm_offset_t)g_regs };
static vm_offset_t adreno8_hfi_view_table, adreno8_hfi_view_cmd, adreno8_hfi_view_resp, adreno8_hfi_view_debug;
static unsigned adreno8_step;
static uint32_t adreno8_gpu8_secure_mode;
static bool adreno8_direct_ring;

static uint32_t g_gpu_tl_arg = 0;
static uint32_t g_mock_mhz = 525;
static uint64_t g_mock_sample[14];
static bool g_mock_gx_valid = true;
static bool g_mock_sample_ok = true;
static unsigned g_sample_calls = 0;
static char g_tl_lines[32][256];
static unsigned g_tl_count = 0;

static void annibale_tl(const char *fmt, ...) __printflike(1, 2);
static void annibale_tl(const char *fmt, ...) {
    assert(g_tl_count < 32u);
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(g_tl_lines[g_tl_count], sizeof(g_tl_lines[0]), fmt, ap);
    va_end(ap);
    /* Verify every emitted line fits comfortably inside annibale_tl()'s 191-char ring slot. */
    assert(n > 0 && n < 191);
    g_tl_count++;
}
static int adreno8_say(const char *fmt, ...) { (void)fmt; return 0; }
static void adreno8_announce(const char *fmt, ...) { (void)fmt; }
static bool adreno8_unit_wake(void) { return true; }
static uint32_t adreno8_rd(vm_offset_t a) { return *(const uint32_t *)a; }
static void adreno8_wr(vm_offset_t a, uint32_t v) { *(uint32_t *)a = v; }
static void adreno8_settle(void) {}
static void adreno8_sleep_us(uint32_t us) { (void)us; }
static uint64_t mach_absolute_time(void) { return 1000000000ull; }
static void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) { *ns = t; }
static bool adreno8_gpu_faulted(void) { return false; }
static void adreno8_hwsched_memory_failed(void) {}
static void adreno8_gmu_post_mortem(void) {}
static bool adreno8_hwsched_request(const uint32_t *r, uint32_t w, uint32_t *o, uint32_t *ow) { (void)r; (void)w; (void)o; (void)ow; return false; }
static void adreno8_gpu_hang_dump(void) {}
static bool adreno8_context_record_fault(uint32_t c, uint32_t t, uint32_t e) { (void)c; (void)t; (void)e; return false; }
static kern_return_t gic_v3_spi_attach(uint32_t i, bool e, void (*h)(void *, uint32_t), void *c) { (void)i; (void)e; (void)h; (void)c; return 1; }
static void gic_v3_spi_mask(uint32_t i) { (void)i; }
static void thread_wakeup(event_t e) { (void)e; }
static void delay_for_interval(uint32_t c, uint64_t u) { (void)c; (void)u; }
static void assert_wait_timeout(event_t e, int i, uint32_t c, uint64_t u) { (void)e; (void)i; (void)c; (void)u; }
static void *current_thread(void) { return NULL; }
static void clear_wait(void *t, int r) { (void)t; (void)r; }
static void thread_block(int c) { (void)c; }
static bool PE_parse_boot_argn(const char *name, void *out, int size) {
    if (strcmp(name, "gpu_tl") == 0 && size == (int)sizeof(uint32_t)) {
        *(uint32_t *)out = g_gpu_tl_arg;
        return true;
    }
    return false;
}
static bool adreno8_gpu_tl_sample(uint64_t out[14], bool *gx_valid) {
    g_sample_calls++;
    if (!g_mock_sample_ok)
        return false;
    memcpy(out, g_mock_sample, sizeof(g_mock_sample));
    *gx_valid = g_mock_gx_valid;
    return true;
}
static void adreno8_speed_state(uint32_t *mhz, uint32_t *changes) {
    *mhz = g_mock_mhz;
    *changes = 0;
}
#define printf adreno8_say
''' + HFI_SLICE + r'''
#undef printf

static void send_retire(uint32_t ts, uint64_t sop_us, uint64_t dur_us) {
    uint64_t sop = (sop_us * 192ull) / 10ull;
    uint64_t eop = ((sop_us + dur_us) * 192ull) / 10ull;
    uint32_t msg[15] = { 0 };
    msg[1] = 1u;
    msg[2] = ts;
    msg[4] = (uint32_t)sop; msg[5] = (uint32_t)(sop >> 32);
    msg[6] = (uint32_t)sop; msg[7] = (uint32_t)(sop >> 32);
    msg[8] = (uint32_t)eop; msg[9] = (uint32_t)(eop >> 32);
    adreno8_retire_note(msg);
}

int main(void) {
    /* 1. gpu_tl=0: zero sampling, zero tl: lines even for 16 ms batch. */
    g_gpu_tl_arg = 0;
    retire_lines = -1;
    send_retire(1, 100000, 16000);
    assert(g_sample_calls == 0u && g_tl_count == 0u);

    /* 2. gpu_tl=1: < 8 ms baseline batch emits tl: R (and clock once), zero tl: Rs. */
    g_gpu_tl_arg = 1;
    retire_lines = -1;
    adreno8_speed_now = 6;
    g_mock_mhz = 525;
    uint64_t base[14] = { 100000, 0, 5, 1000, 2000, 5000, 10000000, 0, 100, 200, 300, 400, 10, 20 };
    memcpy(g_mock_sample, base, sizeof(base));
    g_mock_gx_valid = true;
    send_retire(10, 200000, 2000);  /* eop=202000 us, dur=2000 us < 8000 */
    assert(g_sample_calls == 1u && g_tl_count == 2u);
    assert(strncmp(g_tl_lines[0], "tl: R clock ", 12) == 0);
    assert(strncmp(g_tl_lines[1], "tl: R 10 ctx 1 ", 15) == 0);

    /* 3. >= 8 ms GX clock droop: voted 525 MHz, actual gx_cyc = 2.56M over 16000 us -> eff 160, thr 12000 us. */
    uint64_t droop[14] = {
        100000 + (16000ull * 192ull) / 10ull,
        (12000ull * 192ull) / 10ull,
        5, 1000, 2000, 5000,
        10000000 + 2560000, 0,
        100, 200, 300, 400, 10, 20
    };
    memcpy(g_mock_sample, droop, sizeof(droop));
    g_tl_count = 0;
    send_retire(11, 202000, 16000); /* eop=218000 us, span=16000 us */
    assert(g_tl_count == 2u);
    assert(strstr(g_tl_lines[1], "tl: Rs 11 dur 16000 span 16000 spd 6 mhz 525 rest 0 gx d:2560000 eff 160 xo 16000 thr 12000 ifpc 0 ram 0/0 beats 0 ho 0/0 sr 0/0\n") != NULL);

    /* 4. >= 8 ms Memory/NoC stall: splits CH0 RD/WR hold-off and SMMU vs RBUF mean read latency. */
    uint64_t stall[14] = {
        droop[0] + (16000ull * 192ull) / 10ull,
        droop[1],
        5, 1000 + 4000000, 2000 + 3800000, 5000 + 120000,
        droop[6] + 8400000, 0,
        droop[8] + 3900000, droop[9] + 50000,
        droop[10] + 120000, droop[11] + 9600000,
        droop[12] + 1000, droop[13] + 1000
    };
    memcpy(g_mock_sample, stall, sizeof(stall));
    g_tl_count = 0;
    send_retire(12, 218000, 16000); /* eop=234000 us, span=16000 us */
    assert(g_tl_count == 2u);
    assert(strstr(g_tl_lines[1], "tl: Rs 12 dur 16000 span 16000 spd 6 mhz 525 rest 0 gx d:8400000 eff 525 xo 16000 thr 0 ifpc 0 ram 4000000/3800000 beats 120000 ho 3900000/50000 sr 120/9600\n") != NULL);

    /* 5. Post-IFPC wake (ifpc_d=562 XO switch cycles, cumulative CP0 preserved on A8XX) + zero-sample raw fallback. */
    uint64_t wake[14] = {
        stall[0] + (10000ull * 192ull) / 10ull,
        stall[1],
        stall[2] + 562, stall[3] + 100, stall[4] + 200, stall[5] + 300,
        stall[6] + 5250000, 0,
        stall[8] + 40, stall[9] + 50,
        stall[10] + 77, stall[11] + 88,
        stall[12], stall[13]
    };
    memcpy(g_mock_sample, wake, sizeof(wake));
    g_tl_count = 0;
    send_retire(13, 250000, 10000); /* eop=260000 us, span=26000 us, xo=10000 us */
    assert(g_tl_count == 2u);
    assert(strstr(g_tl_lines[1], "tl: Rs 13 dur 10000 span 26000 spd 6 mhz 525 rest 0 gx w:5250000 eff 525 xo 10000 thr 0 ifpc 562 ram 100/200 beats 300 ho 40/50 sr 77/88\n") != NULL);

    /* 5b. Genuine counter backwards wrap/reset across IFPC: emits gx r:0 eff 0 (no underflow or raw cumulative leak). */
    uint64_t wrapped[14] = {
        wake[0] + (10000ull * 192ull) / 10ull,
        wake[1],
        wake[2] + 562, wake[3] + 10, wake[4] + 20, wake[5] + 30,
        123456, 0,
        wake[8] + 1, wake[9] + 2, wake[10] + 30, wake[11] + 40, wake[12] + 3, wake[13] + 4
    };
    memcpy(g_mock_sample, wrapped, sizeof(wrapped));
    g_tl_count = 0;
    send_retire(130, 260000, 10000);
    assert(g_tl_count == 2u);
    assert(strstr(g_tl_lines[1], "tl: Rs 130 dur 10000 span 10000 spd 6 mhz 525 rest 0 gx r:0 eff 0 xo 10000 thr 0 ifpc 562 ram 10/20 beats 30 ho 1/2 sr 10/10\n") != NULL);

    /* 6. GX already collapsed at retire + worst-case 8-digit fields fit strictly < 191 chars. */
    uint64_t gxoff[14] = {
        wrapped[0] + (19000ull * 192ull) / 10ull,
        wrapped[1] + (12000ull * 192ull) / 10ull,
        wrapped[2] + 562, wrapped[3] + 25000000, wrapped[4] + 25000000, wrapped[5] + 9999999,
        0, 0,
        wrapped[8] + 25000000, wrapped[9] + 25000000,
        wrapped[10] + 500000000ull, wrapped[11] + 1200000000ull,
        wrapped[12] + 1000, wrapped[13] + 1000
    };
    memcpy(g_mock_sample, gxoff, sizeof(gxoff));
    g_mock_gx_valid = false;
    g_tl_count = 0;
    send_retire(99999, 270000, 19000);
    assert(g_tl_count == 2u);
    assert(strstr(g_tl_lines[1], "tl: Rs 99999 dur 19000 span 19000 spd 6 mhz 525 rest 0 gx x:0 eff 0 xo 19000 thr 12000 ifpc 562 ram 25000000/25000000 beats 9999999 ho 25000000/25000000 sr 500000/1200000\n") != NULL);

    /* 7. Recovery generation bump (or missing prev gx_valid): gx r:0 eff 0, zero stale delta or cumulative leak. */
    uint64_t rec[14] = { 100, 0, 1, 10, 20, 30, 4200000, 1, 1, 2, 3, 4, 5, 6 };
    memcpy(g_mock_sample, rec, sizeof(rec));
    g_mock_gx_valid = true;
    g_tl_count = 0;
    send_retire(15, 280000, 8000);
    assert(g_tl_count == 2u);
    assert(strstr(g_tl_lines[1], "tl: Rs 15 dur 8000 span 0 spd 6 mhz 525 rest 0 gx r:0 eff 0 xo 0 thr 0 ifpc 0 ram 0/0 beats 0 ho 0/0 sr 0/0\n") != NULL);

    puts("adreno8_hfi.c gpu_tl=1 discriminator tests: PASS");
    return 0;
}
'''


def compile_and_run(name, source):
    with tempfile.TemporaryDirectory(prefix=f"adreno8-gx-tl-{name}-") as td:
        tdir = Path(td)
        src = tdir / f"{name}.c"
        exe = tdir / name
        src.write_text(source)
        subprocess.run([
            "clang", "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wshadow",
            "-Wno-unused-function", "-Wno-unused-const-variable", "-Wno-unused-variable",
            "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
            f"-I{DEV}", str(src), "-o", str(exe),
        ], check=True)
        subprocess.run([str(exe)], check=True)


def main():
    compile_and_run("gpu", build_gpu_test_source())
    compile_and_run("hfi", build_hfi_test_source())


if __name__ == "__main__":
    main()
