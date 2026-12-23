/*
 * The SM8750's inter-processor doorbells towards us (device tree qcom,ipcc@406000, "qcom,ipcc"): the ADSP
 * and the modem ring one when they have written to a shared queue. Registers and handling: Linux
 * drivers/mailbox/qcom-ipcc.c. The other direction, IPCC_SEND, stays with each driver.
 *
 * A driver names the client and signal it expects and an event: the doorbell counts up *rung and wakes the
 * event's waiters, which read their queue in a thread of their own.
 */
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <sys/annibale_ipcc.h>
#include <sys/param.h>
#include <sys/systm.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern kern_return_t gic_v3_spi_attach(uint32_t intid, bool edge, void (*handler)(void *context, uint32_t intid), void *context);

#define IPCC_PHYS               0x00406000UL
#define IPCC_SIZE               0x1000UL
#define IPCC_INTID              (32u + 229u)    /* <0 0xe5 4>: level, high */
#define IPCC_RECV_ID            0x10u
#define IPCC_RECV_ENABLE        0x14u
#define IPCC_RECV_CLEAR         0x1cu
#define IPCC_NOTHING            0xffffffffu
#define IPCC_ID(client, signal) ((client) << 16 | (signal))
#define IPCC_LISTENERS          8u

static LCK_GRP_DECLARE(ipcc_lck_grp, "annibale-ipcc");
static LCK_MTX_DECLARE(ipcc_lock, &ipcc_lck_grp);
static vm_offset_t ipcc_base;
static bool ipcc_attached;
static unsigned ipcc_listeners;         /* those below it are complete: the handler reads it before them */
static struct {
	uint32_t           id;
	volatile uint32_t *rung;
} ipcc_listener[IPCC_LISTENERS];

/* Interrupt context. Every doorbell pending is cleared before its waiter runs, so one rung during its read rings again. */
static void
ipcc_interrupt(__unused void *context, __unused uint32_t intid)
{
	uint32_t id;

	while ((id = *(volatile uint32_t *)(ipcc_base + IPCC_RECV_ID)) != IPCC_NOTHING) {
		*(volatile uint32_t *)(ipcc_base + IPCC_RECV_CLEAR) = id;
		__builtin_arm_dsb(0xf);
		for (unsigned i = 0; i < __atomic_load_n(&ipcc_listeners, __ATOMIC_ACQUIRE); i++) {
			if (ipcc_listener[i].id == id) {
				__atomic_add_fetch(ipcc_listener[i].rung, 1, __ATOMIC_RELEASE);
				thread_wakeup((event_t)(uintptr_t)ipcc_listener[i].rung);
			}
		}
	}
}

bool
annibale_ipcc_listen(uint32_t client, uint32_t signal, volatile uint32_t *rung)
{
	bool listening = false;

	lck_mtx_lock(&ipcc_lock);
	if (ipcc_base == 0) {
		ipcc_base = ml_io_map(IPCC_PHYS, IPCC_SIZE);
	}
	if (ipcc_base != 0 && ipcc_listeners < IPCC_LISTENERS) {
		ipcc_listener[ipcc_listeners].id = IPCC_ID(client, signal);
		ipcc_listener[ipcc_listeners].rung = rung;
		__atomic_store_n(&ipcc_listeners, ipcc_listeners + 1, __ATOMIC_RELEASE);
		if (!ipcc_attached) {
			ipcc_attached = gic_v3_spi_attach(IPCC_INTID, false, ipcc_interrupt, NULL) == KERN_SUCCESS;
		}
		listening = ipcc_attached;
	}
	if (listening) {
		*(volatile uint32_t *)(ipcc_base + IPCC_RECV_ENABLE) = IPCC_ID(client, signal);
		__builtin_arm_dsb(0xf);
	}
	lck_mtx_unlock(&ipcc_lock);
	printf("ipcc: doorbell %u of client %u %s\n", signal, client, listening ? "wakes its driver" : "cannot be taken");
	return listening;
}

/* Waits until *rung is no longer `seen`, or until the deadline (mach_absolute_time()). */
void
annibale_ipcc_wait(volatile uint32_t *rung, uint32_t seen, uint64_t deadline)
{
	assert_wait_deadline((event_t)(uintptr_t)rung, THREAD_UNINT, deadline);
	if (__atomic_load_n(rung, __ATOMIC_ACQUIRE) != seen) {
		clear_wait(current_thread(), THREAD_AWAKENED);
	} else {
		thread_block(THREAD_CONTINUE_NULL);
	}
}
