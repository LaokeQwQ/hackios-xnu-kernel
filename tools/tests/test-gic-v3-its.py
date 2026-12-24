#!/usr/bin/env python3
"""Run the K90's ITS driver (gic_v3_its.inc) against a model of the hypervisor's virtual ITS.

The model decodes registers, tables and commands the way the phone's hyp image does (the DTE, ITTE and CTE
layouts, MAPC only for an empty collection, MAPD V=0 refused for a device with no physical one, a failed
command stalling the queue) and aborts on a register access the hypervisor would answer with a fault.
"""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
IRQ = ROOT / "xnu/files/osfmk/arm64/gic_v3_irq.c"
ITS = ROOT / "xnu/files/osfmk/arm64/gic_v3_its.inc"

KERNEL = r"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uintptr_t vm_offset_t;
typedef size_t vm_size_t;
typedef int kern_return_t;
enum { KERN_SUCCESS, KERN_INVALID_ARGUMENT, KERN_FAILURE, KERN_RESOURCE_SHORTAGE, KERN_NOT_SUPPORTED, KERN_NAME_EXISTS };
#define MAX_CPUS 8
#define TRUE true
#ifndef __unused
#define __unused __attribute__((unused))
#endif
#define NSEC_PER_MSEC 1000000u
#define DSB_SY 0
#define __builtin_arm_dsb(kind) ((void)0)
static void kprintf(const char *format, ...) { (void)format; }
#define kernel_map 0
#define KMA_KOBJECT 1
#define KMA_ZERO 2
#define KMA_DATA 4
#define VM_KERN_MEMORY_IOKIT 1
#define LCK_GRP_DECLARE(name, text) int name __attribute__((unused))
#define LCK_MTX_DECLARE(name, group) int name
#define os_atomic_inc(p, order) (++*(p))
#define os_atomic_dec(p, order) (--*(p))
#define os_atomic_load(p, order) (*(p))
#define os_atomic_store(p, v, order) (*(p) = (v))
#define os_atomic_or(p, v, order) (*(p) |= (v))
#define os_atomic_xchg(p, v, order) ({ __typeof__(*(p)) old_ = *(p); *(p) = (v); old_; })

#define ITS_VA   0x1000000000ull
#define GICR_VA  0x2000000000ull
#define GICR_GAP 0x40000ull
#define CPUS 4
#define PAGE_SHIFT 14

static vm_offset_t gicr_cpu_base[MAX_CPUS];
static const uint32_t processor_number[CPUS] = { 9, 8, 5, 4 };  /* as the K90's four redistributors read */
static int current_cpu;
static bool has_its = true;
static unsigned lock_depth, delays, allocations;
static void *test_memory;

static int cpu_number(void) { return current_cpu; }
static unsigned ml_get_cpu_count(void) { return CPUS; }
static bool gic_v3_annibale_has_its(void) { return has_its; }
static void lck_mtx_lock(int *lock) { (void)lock; assert(lock_depth++ == 0); }
static void lck_mtx_unlock(int *lock) { (void)lock; assert(--lock_depth == 0); }
static void delay(int us) { (void)us; delays++; }
static void delay_for_interval(uint32_t count, uint32_t scale) { assert(count == 1 && scale == NSEC_PER_MSEC); delays++; }
static vm_offset_t ml_io_map(vm_offset_t pa, vm_size_t size) { assert(pa == 0x16040000 && size == 0x10000); return ITS_VA; }
/* An aligned virtual mapping can start one physical page into a 64 KiB block. */
static uint64_t pa_offset;
static uint64_t ml_vtophys(vm_offset_t va) { return va + pa_offset; }
static kern_return_t kmem_alloc_contig(int map, vm_offset_t *va, vm_size_t size, vm_offset_t mask, int max_pnum,
    int pnum_mask, int flags, int tag)
{
    void *memory = NULL;
    (void)map; (void)max_pnum; (void)tag;
    assert(pnum_mask == 0 || pnum_mask == 3);
    pa_offset = pnum_mask ? 0 : 1u << PAGE_SHIFT;
    assert(mask == 0xffff && flags == (KMA_KOBJECT | KMA_ZERO | KMA_DATA) && size == 0x30000 + CPUS * 0x10000);
    assert(posix_memalign(&memory, 0x10000, size) == 0);
    memset(memory, 0, size);
    assert(!test_memory);
    test_memory = memory;
    allocations++;
    *va = (vm_offset_t)memory;
    return KERN_SUCCESS;
}
static void cpu_broadcast_xcall_simple(bool self, void (*function)(void *), void *parameter)
{
    int before = current_cpu;
    assert(self);
    for (current_cpu = 0; current_cpu < CPUS; current_cpu++) {
        function(parameter);
    }
    current_cpu = before;
}
"""

MODEL = r"""
/* ---- the hypervisor's side ---- */
static bool gic_lpi_handle(uint32_t intid, int cpu);

enum { OK, ERR };
static struct {
    uint32_t enabled, quiescent;
    uint64_t cbaser, cwriter, creadr, baser[2];
    uint8_t cte[64];                    /* bit 0 valid, bit 1 known empty, bits 7:2 the redistributor */
    uint64_t propbaser, pendbaser[CPUS];
    bool lpis[CPUS], config_valid;
    uint8_t config[8192];               /* the hypervisor's copy of the LPI configuration table */
    uint32_t physical_mapped[3];        /* devices 0x1400..0x1402: 32 events each */
    uint32_t dummy_lpi;
    unsigned writes, commands, fail_command, dropped, delivered, lost_on_cpu;
    uint8_t seen[16];                   /* how many of each command */
} hyp = { .quiescent = 1, .lost_on_cpu = ~0u };

static uint32_t *physical(uint32_t device)
{
    return device >= 0x1400 && device <= 0x1402 ? &hyp.physical_mapped[device - 0x1400] : NULL;
}
static uint8_t *guest(uint64_t pa) { assert(pa != 0); return (uint8_t *)(uintptr_t)pa; }
static int vcpu(uint32_t rd)
{
    for (int cpu = 0; cpu < CPUS; cpu++) {
        if (processor_number[cpu] == rd) {
            return cpu;
        }
    }
    return -1;
}
static uint64_t *dte_slot(uint32_t device)
{
    uint64_t baser = hyp.baser[0], size = 4096 * ((baser & 0xff) + 1), base = baser & 0xfffffffff000ull;
    if (!(baser >> 63)) {
        return NULL;
    }
    if (baser >> 62 & 1) {
        uint64_t first = 8ull * (device / 512), entry;
        if (first > size - 8) {
            return NULL;
        }
        memcpy(&entry, guest(base + first), 8);
        return entry >> 63 ? (uint64_t *)guest((entry & 0xffffffffff000ull) + 8 * (device % 512)) : NULL;
    }
    return 8ull * device < size ? (uint64_t *)guest(base + 8ull * device) : NULL;
}
static uint32_t *itte_slot(uint64_t dte, uint32_t event)
{
    unsigned bits = (dte >> 1 & 0x1f) + 1;
    return bits <= 8 && event < 1u << bits ? (uint32_t *)guest((dte & 0xfffffffffff00ull) + 4 * event) : NULL;
}
static void read_config(uint32_t lpi)
{
    unsigned idbits = (hyp.propbaser & 0x1f) + 1 < 14 ? (hyp.propbaser & 0x1f) + 1 : 14;
    if (lpi >= 8192 && lpi < 1u << idbits) {
        hyp.config[lpi - 8192] = *guest((hyp.propbaser & 0xffffffffff000ull) + lpi - 8192);
    }
}
static void deliver(uint32_t lpi, int cpu)
{
    assert(hyp.lpis[cpu]);
    if (lpi < 8192 || lpi >= 16384 || !(hyp.config[lpi - 8192] & 1) || (unsigned)cpu == hyp.lost_on_cpu) {
        hyp.dropped++;
        return;
    }
    int before = current_cpu;
    current_cpu = cpu;
    hyp.delivered++;
    (void)gic_lpi_handle(lpi, cpu);
    current_cpu = before;
}
/* DTE, ITTE and collection of an event, as every command but MAPD and MAPC wants them valid */
static int lookup(uint32_t device, uint32_t event, uint32_t **itte, int *cpu)
{
    uint64_t *dte = dte_slot(device);
    if (dte == NULL || !(*dte & 1) || (*itte = itte_slot(*dte, event)) == NULL || !(**itte & 1)) {
        return ERR;
    }
    uint8_t cte = hyp.cte[**itte >> 17 & 0x3f];
    if (!(cte & 1)) {
        return ERR;
    }
    *cpu = vcpu(cte >> 2);
    return OK;
}
static int command(const uint64_t *w)
{
    uint32_t device = (uint32_t)(w[0] >> 32), event = (uint32_t)w[1], icid = w[2] & 0xffff, rd = w[2] >> 16 & 0xffff;
    uint32_t *itte, *mapped = physical(device);
    int cpu;

    hyp.commands++;
    hyp.seen[w[0] & 0xf]++;
    assert((w[0] & 0xffffff00ull) == 0 && w[3] == 0);
    if (hyp.commands == hyp.fail_command) {
        return ERR;
    }
    switch (w[0] & 0xff) {
    case 0x05:  /* SYNC */
        assert(w[1] == 0 && (w[2] & ~0xffff0000ull) == 0);
        return vcpu(rd) < 0 ? ERR : OK;
    case 0x08: { /* MAPD */
        uint64_t *dte = dte_slot(device);
        assert((w[1] & ~0x1full) == 0 && (w[2] & ~(1ull << 63 | 0xfffffffffff00ull)) == 0);
        if (!(w[2] >> 63)) {
            return ERR;                 /* (for a device with no physical one: not implemented) */
        }
        if ((w[1] & 0x1f) > 7 || dte == NULL) {
            return ERR;
        }
        *dte = (w[2] & 0xfffffffffff00ull) | (w[1] & 0x1f) << 1 | 1;
        return OK;
    }
    case 0x09:  /* MAPC */
        assert(w[1] == 0 && (w[2] & ~(1ull << 63 | 0xffffffffull)) == 0);
        if (icid > 63) {
            return ERR;
        }
        if (w[2] >> 63) {
            if ((hyp.cte[icid] & 1) && hyp.cte[icid] >> 2 == rd) {
                return OK;
            }
            if (!(hyp.cte[icid] & 2)) {
                return ERR;             /* events were mapped to it: not implemented */
            }
            hyp.cte[icid] = (uint8_t)(rd << 2 | 3);
            return OK;
        }
        return ERR;                     /* the driver has no use for MAPC V=0 */
    case 0x0a: { /* MAPTI */
        uint32_t lpi = (uint32_t)(w[1] >> 32);
        uint64_t *dte = dte_slot(device);
        assert((w[2] & ~0xffffull) == 0);
        if (icid > 63 || lpi > 0xffff || dte == NULL || !(*dte & 1) || (itte = itte_slot(*dte, event)) == NULL) {
            return ERR;
        }
        *itte = icid << 17 | lpi << 1 | 1;
        hyp.cte[icid] &= ~2;
        if (!(hyp.cte[icid] & 1) || (cpu = vcpu(hyp.cte[icid] >> 2)) < 0) {
            return OK;
        }
        read_config(lpi);
        if (mapped != NULL) {
            assert(event < 32 && hyp.lpis[cpu]);    /* the physical ITS has 32 events and a mapped vPE */
            *mapped |= 1u << event;
        }
        return OK;
    }
    case 0x0c:  /* INV */
        assert(w[2] == 0);
        if (lookup(device, event, &itte, &cpu) != OK) {
            return ERR;
        }
        if (cpu >= 0 && hyp.config_valid) {
            read_config(*itte >> 1 & 0xffff);
        }
        return OK;
    case 0x0d:  /* INVALL */
        assert(w[1] == 0 && (w[2] & ~0xffffull) == 0);
        if (icid > 63 || !(hyp.cte[icid] & 1) || vcpu(hyp.cte[icid] >> 2) < 0) {
            return ERR;
        }
        if (hyp.config_valid) {
            memcpy(hyp.config, guest(hyp.propbaser & 0xffffffffff000ull), sizeof(hyp.config));
        }
        return OK;
    case 0x03:  /* INT */
        assert(w[2] == 0);
        if (lookup(device, event, &itte, &cpu) != OK || cpu < 0) {
            return ERR;
        }
        if (mapped != NULL && !(*mapped & 1u << event)) {
            return ERR;
        }
        if (mapped == NULL) {
            hyp.dummy_lpi = *itte >> 1 & 0xffff;
        }
        deliver(*itte >> 1 & 0xffff, cpu);
        return OK;
    case 0x0f:  /* DISCARD */
        assert(w[2] == 0);
        if (lookup(device, event, &itte, &cpu) != OK) {
            return ERR;
        }
        *itte = 0;
        if (mapped != NULL) {
            *mapped &= ~(1u << event);
        } else {
            hyp.dummy_lpi = 0;
        }
        return OK;
    default:
        return ERR;
    }
}
static void run_queue(void)
{
    while (hyp.enabled && !hyp.quiescent && hyp.cbaser >> 63 && !(hyp.creadr & 1)) {
        uint64_t entries = 4096 * ((hyp.cbaser & 0xff) + 1) / 32, read = hyp.creadr >> 5, w[4];
        if ((hyp.cwriter >> 5) == read) {
            return;
        }
        assert((hyp.cwriter >> 5) < entries);
        memcpy(w, guest((hyp.cbaser & 0xfffffffff0000ull) + 32 * read), 32);
        if (command(w) == OK) {
            hyp.creadr = ((read + 1) % entries) << 5;
        } else {
            hyp.creadr |= 1;
        }
    }
}
static void control(uint32_t value)
{
    if ((value & 1) && hyp.quiescent && !hyp.enabled) {
        hyp.enabled = 1;
        memset(hyp.cte, 0, sizeof(hyp.cte));
        if (hyp.baser[1] >> 63) {
            memcpy(hyp.cte, guest(hyp.baser[1] & 0xfffffffff000ull), sizeof(hyp.cte));
        }
        for (unsigned i = 0; i < sizeof(hyp.cte); i++) {
            hyp.cte[i] |= 2;
        }
        hyp.quiescent = 0;
        run_queue();
    } else if (!(value & 1) && hyp.enabled) {
        hyp.enabled = 0;
        if (hyp.baser[1] >> 63) {
            memcpy(guest(hyp.baser[1] & 0xfffffffff000ull), hyp.cte, sizeof(hyp.cte));
        }
        for (uint32_t device = 0x1400; device <= 0x1402; device++) {
            uint64_t *dte = dte_slot(device);
            if (dte != NULL && (*dte & 1)) {
                *physical(device) = 0;
            }
        }
        hyp.quiescent = 1;
    }
}
/* the card on PCIe 0 writes an event number to GITS_TRANSLATER */
static void card_writes(uint32_t event)
{
    uint64_t *dte = dte_slot(0x1401);
    uint32_t *itte;
    if (!(hyp.physical_mapped[1] & 1u << event) || dte == NULL || !(*dte & 1) || (itte = itte_slot(*dte, event)) == NULL) {
        hyp.dropped++;
        return;
    }
    deliver(*itte >> 1 & 0xffff, vcpu(hyp.cte[*itte >> 17 & 0x3f] >> 2));
}

static uint64_t its_read(uint64_t offset, unsigned width)
{
    switch (offset) {
    case 0x0000: assert(width == 4); return hyp.enabled | hyp.quiescent << 31;
    case 0x0004: assert(width == 4); return 0x47000070;
    case 0x0008: assert(width == 8); return 0x150003e731ull;
    case 0x0080: return hyp.cbaser;
    case 0x0088: return hyp.cwriter;
    case 0x0090: return hyp.creadr;
    case 0x0100: return hyp.baser[0];
    case 0x0108: return hyp.baser[1];
    default: abort();                   /* the hypervisor answers anything else with a fault */
    }
}
static void its_write(uint64_t offset, uint64_t value, unsigned width)
{
    hyp.writes++;
    switch (offset) {
    case 0x0000: assert(width == 4); control((uint32_t)value); break;
    case 0x0080:
        assert(width == 8 && !hyp.enabled);
        hyp.cbaser = (value & (1ull << 63 | 0xfffffffff0000ull | 0xff)) | 7ull << 59 | 1 << 10;
        hyp.creadr = 0;
        break;
    case 0x0088:
        assert(width == 8 && (value & 0x1e) == 0);
        if (value & 1) {
            hyp.creadr &= ~1ull;
        }
        hyp.cwriter = value & ~1ull;
        run_queue();
        break;
    case 0x0100:
        assert(width == 8 && !hyp.enabled);
        hyp.baser[0] = (value & (3ull << 62 | 0xfffffffff000ull | 0xff)) | 7ull << 59 | 1ull << 56 | 7ull << 48 | 1 << 10;
        break;
    case 0x0108:
        assert(width == 8 && !hyp.enabled);
        hyp.baser[1] = (value & (1ull << 63 | 0xfffffffff000ull | 0xff)) | 7ull << 59 | 4ull << 56 | 1 << 10;
        break;
    default: abort();
    }
}
static uint64_t gicr_read(int cpu, uint64_t offset, unsigned width)
{
    switch (offset) {
    case 0x0000: assert(width == 4); return hyp.lpis[cpu];
    case 0x0008: assert(width == 8); return (uint64_t)cpu << 32 | processor_number[cpu] << 8 | 1;
    default: abort();
    }
}
static void gicr_write(int cpu, uint64_t offset, uint64_t value, unsigned width)
{
    switch (offset) {
    case 0x0000:
        assert(width == 4);
        if ((value & 1) && !hyp.lpis[cpu]) {
            if (!hyp.config_valid) {
                memcpy(hyp.config, guest(hyp.propbaser & 0xffffffffff000ull), sizeof(hyp.config));
                hyp.config_valid = true;
            }
            assert(hyp.pendbaser[cpu] >> 62 & 1);       /* PTZ: the pending table is not read */
            hyp.lpis[cpu] = true;
        }
        break;
    case 0x0070: assert(width == 8); hyp.propbaser = value & (0xffffffffff000ull | 0x1f); break;
    case 0x0078:
        assert(width == 8 && !hyp.lpis[cpu] && (value & 0xffff) == 0);
        hyp.pendbaser[cpu] = value;
        break;
    default: abort();
    }
}
static uint64_t mmio_read(vm_offset_t address, unsigned width)
{
    if (address >= GICR_VA) {
        return gicr_read((int)((address - GICR_VA) / GICR_GAP), (address - GICR_VA) % GICR_GAP, width);
    }
    return its_read(address - ITS_VA, width);
}
static void mmio_write(vm_offset_t address, uint64_t value, unsigned width)
{
    if (address >= GICR_VA) {
        gicr_write((int)((address - GICR_VA) / GICR_GAP), (address - GICR_VA) % GICR_GAP, value, width);
    } else {
        its_write(address - ITS_VA, value, width);
    }
}
static uint32_t gic_read32(vm_offset_t address) { return (uint32_t)mmio_read(address, 4); }
static uint64_t gic_read64(vm_offset_t address) { return mmio_read(address, 8); }
static void gic_write32(vm_offset_t address, uint32_t value) { mmio_write(address, value, 4); }
static void gic_write64(vm_offset_t address, uint64_t value) { mmio_write(address, value, 8); }
"""

CASES = r"""
static unsigned calls, last_intid, last_cpu;
static void card_fired(void *context, uint32_t intid)
{
    assert(context == &calls);
    calls++;
    last_intid = intid;
    last_cpu = (unsigned)current_cpu;
}
static void reset(void)
{
    free(test_memory);
    test_memory = NULL;
    memset(&hyp, 0, sizeof(hyp));
    hyp.quiescent = 1;
    hyp.lost_on_cpu = ~0u;
    memset(&gic_its, 0, sizeof(gic_its));
    memset(gic_lpi, 0, sizeof(gic_lpi));
    calls = delays = 0;
    has_its = true;
}
static const uint64_t *queued(unsigned index) { return (const uint64_t *)(gic_its.memory + 32 * index); }
static bool clean(void)
{
    return hyp.quiescent && !hyp.enabled && !((hyp.cbaser | hyp.baser[0] | hyp.baser[1]) >> 63) && hyp.propbaser == 0;
}

int main(void)
{
    for (int cpu = 0; cpu < CPUS; cpu++) {
        gicr_cpu_base[cpu] = GICR_VA + (uint64_t)cpu * GICR_GAP;
    }

    /* A machine without the virtual ITS, and one whose ITS somebody left enabled: neither is written to. */
    has_its = false;
    assert(gic_v3_its_start() == KERN_FAILURE && hyp.writes == 0 && gic_its.state == GIC_ITS_FAILED);
    assert(gic_v3_its_return_quiesce() && hyp.writes == 0);
    reset();
    hyp.cbaser = 1ull << 63 | 0x10000;
    assert(gic_v3_its_start() == KERN_FAILURE && hyp.writes == 0 && allocations == 0);
    assert(strcmp(gic_its.step, "the ITS is in use already") == 0 && gic_v3_its_doorbell() == 0);
    assert(gic_v3_its_return_quiesce() && hyp.writes == 0);

    /* The start: tables, a collection for each processor, and the self-test's LPI on each of them. */
    reset();
    assert(gic_v3_its_start() == KERN_SUCCESS && gic_v3_its_start() == KERN_SUCCESS && allocations == 1);
    uint64_t pa = gic_its.memory_pa;
    assert((pa & 0xffff) == 0 && hyp.enabled && !hyp.quiescent && !(hyp.creadr & 1));
    assert((hyp.cbaser & 0xfffffffff00ffull) == (pa | 15) && (hyp.baser[0] & (3ull << 62)) == 1ull << 63);
    assert((hyp.baser[0] & 0xfffffffff0ffull) == ((pa + 0x10000) | 15));
    assert((hyp.baser[1] & 0xfffffffff0ffull) == (pa + 0x20000));
    assert(hyp.propbaser == ((pa + 0x21000) | 13));
    for (unsigned cpu = 0; cpu < CPUS; cpu++) {
        assert(hyp.lpis[cpu] && hyp.pendbaser[cpu] == ((pa + 0x30000 + cpu * 0x10000) | 1ull << 62));
        assert(hyp.cte[cpu] == (processor_number[cpu] << 2 | 1) && gic_its.rdbase[cpu] == processor_number[cpu]);
        assert(gic_its.test_cpu[cpu] == (int)cpu && gic_lpi[cpu].handler == NULL);
    }
    assert(gic_its.lpi_cpus == 0xf && gic_its.usable == 0xf && hyp.delivered == 4 && hyp.dropped == 0);
    assert(queued(0)[0] == 0x09 && queued(0)[1] == 0 && queued(0)[2] == (1ull << 63 | 9ull << 16 | 0));
    assert(queued(1)[0] == 0x0d && queued(1)[2] == 0 && queued(2)[0] == 0x05 && queued(2)[2] == 9ull << 16);
    assert(queued(12)[0] == (0x1403ull << 32 | 0x08) && queued(12)[1] == 4);
    assert(queued(12)[2] == (1ull << 63 | (pa + 0x23000)));
    assert(queued(13)[0] == (0x1403ull << 32 | 0x0a) && queued(13)[1] == (8192ull << 32 | 0) && queued(13)[2] == 0);
    assert(queued(14)[0] == (0x1403ull << 32 | 0x0c) && queued(16)[0] == (0x1403ull << 32 | 0x03));
    assert(queued(17)[0] == (0x1403ull << 32 | 0x0c) && queued(18)[0] == (0x1403ull << 32 | 0x0f));
    assert(hyp.seen[9] == 4 && hyp.seen[8] == 1 && hyp.dummy_lpi == 0);
    assert(*dte_slot(0x1403) == ((pa + 0x23000) | 4 << 1 | 1) && gic_v3_its_doorbell() == 0x16050040);
    for (unsigned lpi = 0; lpi < 8192; lpi++) {
        assert(*gic_its_prop(8192 + lpi) == 0 && hyp.config[lpi] == 0);
    }

    /* The card's copy engine and data path vectors as LPIs on processor 1. */
    assert(gic_v3_its_device_map(0x1401, 0, 8224, 1, card_fired, &calls) == KERN_INVALID_ARGUMENT);
    assert(gic_v3_its_device_map(0x1401, 0xfff8, 8225, 1, card_fired, &calls) == KERN_INVALID_ARGUMENT);
    assert(gic_v3_its_device_map(0x1401, 0xfff8, 8224, 4, card_fired, &calls) == KERN_NOT_SUPPORTED);
    assert(gic_v3_its_device_map(0x1401, 0xfff8, 8224, 1, card_fired, &calls) == KERN_SUCCESS);
    assert(gic_v3_its_device_map(0x1401, 0xfff8, 8224, 1, card_fired, &calls) == KERN_NAME_EXISTS);
    assert(hyp.physical_mapped[1] == 0xfff8 && *dte_slot(0x1401) == ((pa + 0x23100) | 4 << 1 | 1));
    for (uint32_t event = 0; event < 32; event++) {
        uint32_t itte = *itte_slot(*dte_slot(0x1401), event);
        assert(itte == (event >= 3 && event <= 15 ? 1u << 17 | (8224 + event) << 1 | 1 : 0));
        assert(*gic_its_prop(8224 + event) == (itte ? 0xa3 : 0) && hyp.config[32 + event] == (itte ? 0xa3 : 0));
    }
    card_writes(8);
    assert(calls == 1 && last_intid == 8232 && last_cpu == 1 && gic_lpi[40].count == 1 && gic_lpi[40].last_cpu == 1);
    card_writes(1);                     /* an MHI vector: no LPI is mapped for it */
    assert(calls == 1 && hyp.dropped == 1);
    assert(gic_v3_its_raise(0x1401, 3) == KERN_SUCCESS && calls == 2 && last_intid == 8227);
    assert(gic_v3_its_raise(0x1401, 2) == KERN_INVALID_ARGUMENT && gic_v3_its_raise(0x1400, 3) == KERN_INVALID_ARGUMENT);

    char text[1024];
    size_t length = gic_its_report(text, sizeof(text));
    assert(length < sizeof(text) && strstr(text, "vits state=on") && strstr(text, "usable=0xf"));
    assert(strstr(text, "\nvits cpu 0 rdbase=9 test_cpu=0") && strstr(text, "\nlpi 8232 count=1 cpu=1"));
    assert(strstr(text, "\nlpi 8227 count=1 cpu=1") && !strstr(text, "\nlpi 8192 "));

    /* Taken back: nothing of the card's arrives; and mapped again without naming the table a second time. */
    gic_v3_its_device_unmap(0x1401);
    assert(hyp.physical_mapped[1] == 0 && gic_lpi[40].handler == NULL && *gic_its_prop(8232) == 0);
    card_writes(8);
    assert(calls == 2 && hyp.seen[8] == 2 && !(hyp.creadr & 1));
    assert(gic_v3_its_device_map(0x1401, 0x0100, 8224, 0, card_fired, &calls) == KERN_SUCCESS && hyp.seen[8] == 2);
    card_writes(8);
    assert(calls == 3 && last_cpu == 0);

    /* The queue wraps: 2048 commands and more. */
    for (unsigned round = 0; round < 600; round++) {
        gic_v3_its_device_unmap(0x1401);
        assert(gic_v3_its_device_map(0x1401, 0x0100, 8224, 0, card_fired, &calls) == KERN_SUCCESS);
    }
    assert(gic_its.commands > 4096 && gic_its.commands == hyp.commands && gic_its.write < 2048);
    card_writes(8);
    assert(calls == 4);

    /*
     * Back to the boot loader with the card's vector still mapped, and a command under way on a processor that
     * was stopped before it noted the queue's new end: the vector is taken back by commands that do run, then
     * the ITS is disabled, the collections written back first, and no base register stays valid.
     */
    uint64_t *under_way = (uint64_t *)(gic_its.memory + 32 * gic_its.write);
    unsigned invs = hyp.seen[0xc], discards = hyp.seen[0xf], syncs = hyp.seen[5];
    under_way[0] = 0x05;
    under_way[1] = under_way[3] = 0;
    under_way[2] = 9ull << 16;
    gic_write64(gic_its.regs + GITS_CWRITER, 32 * ((gic_its.write + 1) % 2048));
    assert(hyp.seen[5] == syncs + 1 && hyp.config[40] == 0xa3 && hyp.physical_mapped[1] == 0x100);
    assert(gic_v3_its_return_quiesce());
    assert(hyp.seen[0xc] == invs + 1 && hyp.seen[0xf] == discards + 1 && hyp.config[40] == 0);
    assert(gic_lpi[40].handler == NULL && *gic_its_prop(8232) == 0 && gic_its.device[1].mapped == 0);
    assert(clean() && gic_v3_its_return_quiesce());
    assert(*guest(pa + 0x20000) == (9 << 2 | 1) && hyp.physical_mapped[1] == 0);
    card_writes(8);
    assert(calls == 4);
    assert(gic_v3_its_start() == KERN_FAILURE && gic_v3_its_doorbell() == 0 && allocations == 1);
    assert(gic_v3_its_device_map(0x1401, 0x0100, 8224, 0, card_fired, &calls) == KERN_FAILURE);

    /* The next kernel in the same machine: EnableLPIs still set, the hypervisor's copy of the old table stale. */
    bool lpis[CPUS];
    memcpy(lpis, hyp.lpis, sizeof(lpis));
    reset();
    memcpy(hyp.lpis, lpis, sizeof(lpis));
    hyp.config_valid = true;
    hyp.config[40] = 0xa3;
    assert(gic_v3_its_start() == KERN_SUCCESS && gic_its.usable == 0xf && hyp.config[40] == 0);
    assert(hyp.pendbaser[0] == 0 && hyp.propbaser == ((gic_its.memory_pa + 0x21000) | 13));

    /* A command the hypervisor refuses stalls the queue: the ITS is shut and stays so. */
    hyp.fail_command = hyp.commands + 3;
    assert(gic_v3_its_device_map(0x1401, 0xfff8, 8224, 0, card_fired, &calls) == KERN_FAILURE);
    assert(gic_its.state == GIC_ITS_FAILED && gic_its.stalled && clean() && (gic_its.failed[3] & 1) != 0);
    assert((gic_its.failed[0] & 0xff) == 0x0c && strcmp(gic_its.step, "map a device's event") == 0);
    for (unsigned i = 0; i < GIC_LPI_MOST; i++) {
        assert(gic_lpi[i].handler == NULL);
    }
    assert(gic_v3_its_start() == KERN_FAILURE && gic_v3_its_raise(0x1401, 3) == KERN_INVALID_ARGUMENT);
    gic_v3_its_device_unmap(0x1401);
    assert(gic_v3_its_return_quiesce() && clean());

    /* A processor the self-test's LPI does not reach gets no device's events; the others do. */
    reset();
    hyp.lost_on_cpu = 2;
    assert(gic_v3_its_start() == KERN_SUCCESS && gic_its.usable == 0xb && gic_its.test_cpu[2] == -1 && delays >= 100);
    assert(gic_v3_its_device_map(0x1401, 0xfff8, 8224, 2, card_fired, &calls) == KERN_NOT_SUPPORTED);
    assert(gic_v3_its_device_map(0x1401, 0xfff8, 8224, 3, card_fired, &calls) == KERN_SUCCESS);
    reset();
    hyp.lost_on_cpu = 0;
    hyp.fail_command = 0;
    for (unsigned cpu = 1; cpu < CPUS; cpu++) {
        hyp.lpis[cpu] = false;
    }
    gicr_cpu_base[1] = gicr_cpu_base[2] = gicr_cpu_base[3] = 0;
    assert(gic_v3_its_start() == KERN_FAILURE && clean());
    assert(strcmp(gic_its.step, "no processor took the self-test's LPI") == 0);
    free(test_memory);
    return 0;
}
"""

irq = IRQ.read_text()
macros = "\n".join(re.findall(
    r"^#define (?:GIC_(?:INTID_\w+|PRIORITY_\w+)|GICR_(?:CTLR\w*|TYPER\w*)|GITS_\w+(?:\(n\))?|ANNIBALE_GITS_PHYS|"
    r"GUNYAH_GICD_IIDR)\s+[^\n]+", irq, re.M))

with tempfile.TemporaryDirectory() as directory:
    fixture = Path(directory) / "its.c"
    binary = fixture.with_suffix("")
    fixture.write_text(KERNEL + macros + "\n" + MODEL + f'#include "{ITS}"\n' + CASES)
    subprocess.run(["cc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function", "-fsanitize=undefined,address",
                    str(fixture), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
print("virtual ITS: start, self-test, device mapping, queue wrap, quiesce and four failure paths passed")
