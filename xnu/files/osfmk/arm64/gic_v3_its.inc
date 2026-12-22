/*
 * LPIs on the K90, through the hypervisor's virtual ITS. Part of gic_v3_irq.c.
 *
 * A device raises a message-signalled interrupt by writing an event number to GITS_TRANSLATER.
 * The ITS knows the device by its stream (the Wi-Fi card on PCIe 0 is device 0x1401, the device
 * tree's msi-map), looks the event up in that device's translation table and raises the LPI mapped
 * there on the processor of the event's collection. Gunyah puts a virtual ITS (GITS_IIDR
 * 0x47000070) at 0x16040000 in front of the SoC's own and injects what a device raises as a
 * virtual LPI, so the guest programs it like a GICv3 ITS: tables in its own memory, commands in a
 * queue, and the LPIs' configuration and pending tables at each redistributor.
 *
 * What this virtual ITS takes is narrower than the architecture. From quic/gunyah-hypervisor
 * (hyp/vm/vgic_its_base, hyp/vm/vgic_its_v4, hyp/vm/vgic) and the same code in this phone's hyp
 * image:
 *   - GITS_BASER0 is the device table (8-byte entries, 4 KiB pages, flat or two-level) and
 *     GITS_BASER1 the collection table (1-byte entries, read at enable, written back at disable).
 *     The other six read as zero. GITS_CBASER takes a queue aligned to 64 KiB.
 *   - Commands run inside the write of GITS_CWRITER. One that fails sets GITS_CREADR.Stalled and
 *     nothing after it runs.
 *   - MAPC is taken only for a collection no event was ever mapped to: once, right after the
 *     enable. MAPD with V=0 fails for a device that has no physical one behind it. Neither is
 *     sent here: events are taken back with DISCARD and the rest goes when the ITS is disabled.
 *   - GICR_CTLR.EnableLPIs stays set once written. GICR_PROPBASER is one register for all
 *     processors and its table is read again at MAPTI, INV and INVALL. With PTZ set the table of
 *     GICR_PENDBASER is not read.
 *   - A device with no physical one behind it takes MAPD, MAPTI and INT, which is how the
 *     self-test raises an LPI on each processor.
 *
 * The tables are one wired allocation that stays until the kernel ends. On the way back to the
 * boot loader the ITS is disabled and its base registers and GICR_PROPBASER are cleared, after
 * which the hypervisor holds no address of this kernel's memory (gic_v3_its_return_quiesce()).
 */

#define GITS_CWRITER_OFFSET(n)  ((uint64_t)(n) * GITS_CMD_BYTES)
#define GITS_BASER_ADDR_MASK    0x0000fffffffff000ULL
#define GITS_BASER_FIELDS       (GITS_BASER_VALID | (1ULL << 62) | GITS_BASER_ADDR_MASK | 0xffu)
#define GITS_TRANSLATER         0x10040
#define GITS_FRAME_SIZE         0x10000
#define GITS_CMD_INT            0x03
#define GITS_CMD_MAPD           0x08
#define GITS_CMD_MAPC           0x09
#define GITS_CMD_MAPTI          0x0a
#define GITS_CMD_INV            0x0c
#define GITS_CMD_INVALL         0x0d
#define GITS_CMD_DISCARD        0x0f
#define GITS_CMD_VALID          (1ULL << 63)

#define GICR_PROPBASER          0x0070
#define GICR_PENDBASER          0x0078
#define GICR_PENDBASER_PTZ      (1ULL << 62)

#define GIC_LPI_IDBITS          14              /* this phone's GICD_TYPER.IDbits + 1: INTIDs up to 16383 */
#define GIC_LPI_MOST            64              /* with a handler: INTIDs 8192..8255 */
#define GIC_LPI_ENABLED         ((GIC_PRIORITY_DEFAULT & 0xfc) | 3)     /* priority, RES1, enable */
#define GIC_LPI_TEST_MS         100

/* One allocation, aligned to 64 KiB, at these offsets. */
#define GIC_ITS_QUEUE_BYTES     0x10000u        /* 2048 commands */
#define GIC_ITS_QUEUE_COMMANDS  (GIC_ITS_QUEUE_BYTES / GITS_CMD_BYTES)
#define GIC_ITS_DEVICES_OFF     0x10000u        /* flat device table: devices below 0x2000 */
#define GIC_ITS_DEVICES_BYTES   0x10000u
#define GIC_ITS_COLLECTIONS_OFF 0x20000u        /* one page */
#define GIC_ITS_PROP_OFF        0x21000u        /* a byte for each LPI 8192..16383 */
#define GIC_ITS_PROP_BYTES      ((1u << GIC_LPI_IDBITS) - GIC_INTID_LPI_MIN)
#define GIC_ITS_ITT_OFF         0x23000u        /* a device's translation table: 32 events of 4 bytes */
#define GIC_ITS_ITT_BYTES       0x100u
#define GIC_ITS_PEND_OFF        0x30000u        /* then 64 KiB a processor: its pending table */
#define GIC_ITS_PEND_BYTES      0x10000u

#define GIC_ITS_DEVICE_MOST     4
#define GIC_ITS_EVENT_BITS      5               /* 32 events a device, what the hypervisor gives a physical one */
#define GIC_ITS_TEST_DEVICE     0x1403          /* next to PCIe 0's 0x1400..0x1402; no physical device has it */

enum { GIC_ITS_OFF, GIC_ITS_ON, GIC_ITS_FAILED, GIC_ITS_CLOSED };

struct gic_lpi {
	void   (*handler)(void *context, uint32_t intid);      /* NULL: nobody's */
	void    *context;
	uint32_t busy;                  /* handlers of it running now */
	uint64_t count;
	int      last_cpu;
};

struct gic_its_device {
	uint32_t id;
	uint32_t first_lpi;
	uint32_t mapped;                /* the events that have an LPI */
	bool     used;
};

static struct gic_lpi gic_lpi[GIC_LPI_MOST];
static struct {
	unsigned    state;
	vm_offset_t regs;               /* the ITS's control frame */
	vm_offset_t memory;             /* the allocation above */
	uint64_t    memory_pa;
	bool        owned;              /* the ITS's registers hold this kernel's tables */
	bool        stalled;            /* a command failed: the queue takes no more */
	uint32_t    write;              /* the queue's next command */
	uint32_t    commands;
	uint32_t    lpi_cpus;           /* processors whose redistributor has EnableLPIs set */
	uint32_t    usable;             /* ... and that took the self-test's LPI */
	uint32_t    rdbase[MAX_CPUS];   /* GICR_TYPER.Processor_Number, what the commands call a redistributor */
	int         test_cpu[MAX_CPUS]; /* where the self-test's LPI for that processor arrived; -1: nowhere */
	struct gic_its_device device[GIC_ITS_DEVICE_MOST];
	const char *step;               /* what failed */
	uint64_t    failed[4];          /* the command that stalled the queue, and GITS_CREADR after it */
} gic_its;
static LCK_GRP_DECLARE(gic_its_lock_group, "gic-its");
static LCK_MTX_DECLARE(gic_its_lock, &gic_its_lock_group);

kern_return_t gic_v3_its_start(void);
kern_return_t gic_v3_its_device_map(uint32_t device, uint32_t events, uint32_t first_lpi, int cpu,
    void (*handler)(void *context, uint32_t intid), void *context);
void gic_v3_its_device_unmap(uint32_t device);
kern_return_t gic_v3_its_raise(uint32_t device, uint32_t event);
uint64_t gic_v3_its_doorbell(void);
bool gic_v3_its_return_quiesce(void);

/* In interrupt context: an LPI that has a handler, handled. false: nobody has it. */
static bool
gic_lpi_handle(uint32_t intid, int cpu)
{
	uint32_t index = intid - GIC_INTID_LPI_MIN;
	bool handled = false;

	if (index >= GIC_LPI_MOST) {
		return false;
	}
	struct gic_lpi *lpi = &gic_lpi[index];
	/* (this store before this load, and gic_lpi_detach()'s the other way round: one of the two sees the other) */
	os_atomic_inc(&lpi->busy, seq_cst);
	void (*handler)(void *, uint32_t) = os_atomic_load(&lpi->handler, seq_cst);
	if (handler != NULL) {
		os_atomic_store(&lpi->last_cpu, cpu, relaxed);
		os_atomic_inc(&lpi->count, relaxed);
		handler(lpi->context, intid);
		handled = true;
	}
	os_atomic_dec(&lpi->busy, release);
	return handled;
}

static void
gic_lpi_attach(uint32_t intid, void (*handler)(void *context, uint32_t intid), void *context)
{
	struct gic_lpi *lpi = &gic_lpi[intid - GIC_INTID_LPI_MIN];

	lpi->context = context;
	os_atomic_store(&lpi->count, 0, relaxed);
	os_atomic_store(&lpi->last_cpu, -1, relaxed);
	os_atomic_store(&lpi->handler, handler, release);
}

/* Returns when no handler of it runs any more. */
static void
gic_lpi_detach(uint32_t intid)
{
	struct gic_lpi *lpi = &gic_lpi[intid - GIC_INTID_LPI_MIN];

	os_atomic_store(&lpi->handler, NULL, seq_cst);
	while (os_atomic_load(&lpi->busy, seq_cst) != 0) {
		/* a handler of it on another processor is finishing */
	}
}

static uint8_t *
gic_its_prop(uint32_t intid)
{
	return (uint8_t *)(gic_its.memory + GIC_ITS_PROP_OFF + (intid - GIC_INTID_LPI_MIN));
}

/* The enable bit written, and the hypervisor's work for it over. */
static bool
gic_its_control(uint32_t enable)
{
	uint32_t settled = enable != 0 ? GITS_CTLR_ENABLE : GITS_CTLR_QUIESCENT;

	gic_write32(gic_its.regs + GITS_CTLR, enable);
	for (unsigned i = 0; i < 1000; i++) {
		if ((gic_read32(gic_its.regs + GITS_CTLR) & (GITS_CTLR_ENABLE | GITS_CTLR_QUIESCENT)) == settled) {
			return true;
		}
		delay(10);
	}
	return false;
}

/*
 * The ITS disabled, and nothing of this kernel's memory left in its registers. Without the
 * lock: also the boot loader's way out, with the other processors stopped. An ITS this kernel
 * never wrote to is left as it was found.
 */
static bool
gic_its_shut(void)
{
	vm_offset_t its = gic_its.regs;

	if (!gic_its.owned) {
		return true;
	}
	if (!gic_its_control(0)) {
		return false;
	}
	/* (the collection table was written back by the disable: only now do the tables go) */
	gic_write64(its + GITS_BASER(0), 0);
	gic_write64(its + GITS_BASER(1), 0);
	gic_write64(its + GITS_CBASER, 0);
	gic_write64(its + GITS_CWRITER, 0);
	if (gicr_cpu_base[cpu_number()] != 0) {
		/* no ID bits: the configuration table is not read whatever is asked for */
		gic_write64(gicr_cpu_base[cpu_number()] + GICR_PROPBASER, 0);
	}
	__builtin_arm_dsb(DSB_SY);
	return ((gic_read64(its + GITS_BASER(0)) | gic_read64(its + GITS_BASER(1)) |
	       gic_read64(its + GITS_CBASER)) & GITS_BASER_VALID) == 0;
}

/* A step of the start, or a command, did not go: no handler stays, the ITS is shut for good. */
static kern_return_t
gic_its_fail(const char *step)
{
	gic_its.step = step;
	gic_its.state = GIC_ITS_FAILED;
	for (uint32_t intid = GIC_INTID_LPI_MIN; intid < GIC_INTID_LPI_MIN + GIC_LPI_MOST; intid++) {
		gic_lpi_detach(intid);
	}
	bool shut = gic_its_shut();
	kprintf("gic: vits failed at \"%s\" (command %#llx %#llx %#llx, GITS_CREADR %#llx); %s\n", step,
	    (unsigned long long)gic_its.failed[0], (unsigned long long)gic_its.failed[1],
	    (unsigned long long)gic_its.failed[2], (unsigned long long)gic_its.failed[3],
	    shut ? "disabled again" : "IT DOES NOT QUIESCE");
	return KERN_FAILURE;
}

/* One command, run by the hypervisor inside the write of GITS_CWRITER. */
static bool
gic_its_command(uint64_t w0, uint64_t w1, uint64_t w2)
{
	uint64_t *command = (uint64_t *)(gic_its.memory + GITS_CWRITER_OFFSET(gic_its.write));
	uint32_t next = (gic_its.write + 1) % GIC_ITS_QUEUE_COMMANDS;
	uint64_t creadr = 0;

	command[0] = w0;
	command[1] = w1;
	command[2] = w2;
	command[3] = 0;
	__builtin_arm_dsb(DSB_SY);
	gic_write64(gic_its.regs + GITS_CWRITER, GITS_CWRITER_OFFSET(next));
	for (unsigned i = 0; i < 1000; i++) {
		creadr = gic_read64(gic_its.regs + GITS_CREADR);
		if (creadr == GITS_CWRITER_OFFSET(next) || (creadr & GITS_CREADR_STALLED) != 0) {
			break;
		}
		delay(10);
	}
	gic_its.commands++;
	if (creadr != GITS_CWRITER_OFFSET(next)) {
		gic_its.stalled = true;
		gic_its.failed[0] = w0;
		gic_its.failed[1] = w1;
		gic_its.failed[2] = w2;
		gic_its.failed[3] = creadr;
		return false;
	}
	gic_its.write = next;
	return true;
}

static bool
gic_its_sync(int cpu)
{
	return gic_its_command(GITS_CMD_SYNC, 0, (uint64_t)gic_its.rdbase[cpu] << 16);
}

/* The LPI enabled in the configuration table, the event mapped to it, and the redistributor told to read the table. */
static bool
gic_its_event_map(struct gic_its_device *device, uint32_t event, uint32_t intid, int cpu)
{
	uint64_t id = (uint64_t)device->id << 32;

	*gic_its_prop(intid) = GIC_LPI_ENABLED;
	if (!gic_its_command(GITS_CMD_MAPTI | id, event | (uint64_t)intid << 32, (uint64_t)cpu) ||
	    !gic_its_command(GITS_CMD_INV | id, event, 0) || !gic_its_sync(cpu)) {
		return false;
	}
	device->mapped |= 1u << event;
	return true;
}

/* The LPI disabled where the redistributor reads it, then the event taken back. */
static bool
gic_its_event_unmap(struct gic_its_device *device, uint32_t event, uint32_t intid)
{
	uint64_t id = (uint64_t)device->id << 32;

	device->mapped &= ~(1u << event);
	*gic_its_prop(intid) = 0;
	return gic_its_command(GITS_CMD_INV | id, event, 0) && gic_its_command(GITS_CMD_DISCARD | id, event, 0);
}

/* The device's slot, with its translation table named to the ITS when the slot is new. */
static struct gic_its_device *
gic_its_device(uint32_t id)
{
	for (unsigned i = 0; i < GIC_ITS_DEVICE_MOST; i++) {
		struct gic_its_device *device = &gic_its.device[i];

		if (device->used && device->id == id) {
			return device;
		}
		if (!device->used) {
			uint64_t itt = gic_its.memory_pa + GIC_ITS_ITT_OFF + i * GIC_ITS_ITT_BYTES;

			if (!gic_its_command(GITS_CMD_MAPD | (uint64_t)id << 32, GIC_ITS_EVENT_BITS - 1,
			    itt | GITS_CMD_VALID)) {
				return NULL;
			}
			device->used = true;
			device->id = id;
			return device;
		}
	}
	return NULL;
}

/* On each processor, for itself: the tables of its redistributor, and LPIs on. */
static void
gic_its_cpu_lpis(__unused void *parameter)
{
	int cpu = cpu_number();
	vm_offset_t gicr = gicr_cpu_base[cpu];

	if (gicr == 0 || (gic_read64(gicr + GICR_TYPER) & GICR_TYPER_PLPIS) == 0) {
		return;
	}
	gic_its.rdbase[cpu] = (uint32_t)(gic_read64(gicr + GICR_TYPER) >> 8) & 0xffff;
	gic_write64(gicr + GICR_PROPBASER, (gic_its.memory_pa + GIC_ITS_PROP_OFF) | (GIC_LPI_IDBITS - 1));
	if ((gic_read32(gicr + GICR_CTLR) & GICR_CTLR_ENABLE_LPIS) == 0) {
		gic_write64(gicr + GICR_PENDBASER,
		    (gic_its.memory_pa + GIC_ITS_PEND_OFF + (uint64_t)cpu * GIC_ITS_PEND_BYTES) | GICR_PENDBASER_PTZ);
		gic_write32(gicr + GICR_CTLR, gic_read32(gicr + GICR_CTLR) | GICR_CTLR_ENABLE_LPIS);
	}
	/* (the hypervisor takes the bit back when it cannot map the processor into its ITS) */
	if ((gic_read32(gicr + GICR_CTLR) & GICR_CTLR_ENABLE_LPIS) != 0) {
		os_atomic_or(&gic_its.lpi_cpus, 1u << cpu, relaxed);
	}
}

static void
gic_its_test_arrived(__unused void *context, __unused uint32_t intid)
{
}

/*
 * An LPI raised by command on each processor that has them on, through a device of its own.
 * The processors it arrives on are the ones a device's events may be sent to.
 */
static bool
gic_its_self_test(void)
{
	struct gic_its_device *device = gic_its_device(GIC_ITS_TEST_DEVICE);

	if (device == NULL) {
		return false;
	}
	for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
		uint32_t intid = GIC_INTID_LPI_MIN + (uint32_t)cpu;
		struct gic_lpi *lpi = &gic_lpi[cpu];

		gic_its.test_cpu[cpu] = -1;
		if ((gic_its.lpi_cpus & 1u << cpu) == 0) {
			continue;
		}
		gic_lpi_attach(intid, gic_its_test_arrived, NULL);
		if (!gic_its_event_map(device, (uint32_t)cpu, intid, cpu) ||
		    !gic_its_command(GITS_CMD_INT | (uint64_t)device->id << 32, (uint32_t)cpu, 0)) {
			return false;
		}
		for (unsigned ms = 0; ms < GIC_LPI_TEST_MS && os_atomic_load(&lpi->count, relaxed) == 0; ms++) {
			delay_for_interval(1, NSEC_PER_MSEC);
		}
		if (os_atomic_load(&lpi->count, relaxed) != 0) {
			gic_its.test_cpu[cpu] = os_atomic_load(&lpi->last_cpu, relaxed);
		}
		if (gic_its.test_cpu[cpu] == cpu) {
			gic_its.usable |= 1u << cpu;
		}
		if (!gic_its_event_unmap(device, (uint32_t)cpu, intid) || !gic_its_sync(cpu)) {
			return false;
		}
		gic_lpi_detach(intid);
	}
	return true;
}

static const char *
gic_its_bring_up(void)
{
	vm_size_t bytes = GIC_ITS_PEND_OFF + (vm_size_t)ml_get_cpu_count() * GIC_ITS_PEND_BYTES;
	vm_offset_t its, memory = 0;

	if (!gic_v3_annibale_has_its()) {
		return "no virtual ITS on this machine";
	}
	if (gic_its.regs == 0 && (gic_its.regs = ml_io_map(ANNIBALE_GITS_PHYS, GITS_FRAME_SIZE)) == 0) {
		return "map the registers";
	}
	its = gic_its.regs;
	if (gic_read32(its + GITS_IIDR) != GUNYAH_GICD_IIDR || (gic_read64(its + GITS_TYPER) & GITS_TYPER_PTA) != 0) {
		return "an ITS this was not written for";
	}
	/* Whoever had it before left it as gic_its_shut() does, or its tables may be memory that is now somebody else's. */
	if (gic_read32(its + GITS_CTLR) != GITS_CTLR_QUIESCENT ||
	    ((gic_read64(its + GITS_BASER(0)) | gic_read64(its + GITS_BASER(1)) | gic_read64(its + GITS_CBASER)) &
	    GITS_BASER_VALID) != 0) {
		return "the ITS is in use already";
	}
	/* CBASER needs a 64 KiB physical base. The first mask only aligns the virtual mapping. */
	if (kmem_alloc_contig(kernel_map, &memory, bytes, GIC_ITS_QUEUE_BYTES - 1, 0,
	    (GIC_ITS_QUEUE_BYTES - 1) >> PAGE_SHIFT,
	    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		return "memory for the tables";
	}
	gic_its.memory = memory;
	gic_its.memory_pa = ml_vtophys(memory);
	if (gic_its.memory_pa == 0 || (gic_its.memory_pa & (GIC_ITS_QUEUE_BYTES - 1)) != 0 ||
	    ((gic_its.memory_pa + bytes) >> 48) != 0) {
		return "where the tables' memory is";
	}

	uint64_t devices = (gic_its.memory_pa + GIC_ITS_DEVICES_OFF) | (GIC_ITS_DEVICES_BYTES / 4096 - 1) | GITS_BASER_VALID;
	uint64_t collections = (gic_its.memory_pa + GIC_ITS_COLLECTIONS_OFF) | GITS_BASER_VALID;
	uint64_t queue = gic_its.memory_pa | (GIC_ITS_QUEUE_BYTES / 4096 - 1) | GITS_BASER_VALID;

	gic_its.owned = true;
	gic_write64(its + GITS_BASER(0), devices);
	gic_write64(its + GITS_BASER(1), collections);
	gic_write64(its + GITS_CBASER, queue);
	gic_write64(its + GITS_CWRITER, 0);
	gic_its.write = 0;
	/* (the cache, shareability, type and entry size fields are the hypervisor's own) */
	if ((gic_read64(its + GITS_BASER(0)) & GITS_BASER_FIELDS) != devices ||
	    (gic_read64(its + GITS_BASER(1)) & GITS_BASER_FIELDS) != collections ||
	    (gic_read64(its + GITS_CBASER) & GITS_CBASER_QUEUE_MASK) != queue) {
		return "the base registers do not take the tables";
	}
	if (!gic_its_control(GITS_CTLR_ENABLE)) {
		return "enable the ITS";
	}

	cpu_broadcast_xcall_simple(TRUE, gic_its_cpu_lpis, NULL);
	if (gic_its.lpi_cpus == 0) {
		return "no processor takes EnableLPIs";
	}
	for (int cpu = 0; cpu < MAX_CPUS; cpu++) {
		if ((gic_its.lpi_cpus & 1u << cpu) != 0 &&
		    (!gic_its_command(GITS_CMD_MAPC, 0, (uint64_t)cpu | (uint64_t)gic_its.rdbase[cpu] << 16 | GITS_CMD_VALID) ||
		    !gic_its_command(GITS_CMD_INVALL, 0, (uint64_t)cpu) || !gic_its_sync(cpu))) {
			return "a collection for each processor";
		}
	}
	if (!gic_its_self_test()) {
		return "the self-test's commands";
	}
	return gic_its.usable != 0 ? NULL : "no processor took the self-test's LPI";
}

/* The ITS up, once: KERN_SUCCESS when a device's events can be mapped. Thread context. */
kern_return_t
gic_v3_its_start(void)
{
	kern_return_t ret = KERN_FAILURE;

	lck_mtx_lock(&gic_its_lock);
	if (gic_its.state == GIC_ITS_OFF) {
		const char *step = gic_its_bring_up();

		if (step == NULL) {
			gic_its.state = GIC_ITS_ON;
			kprintf("gic: vits on: %u commands, LPIs on processors %#x, the self-test's arrived on %#x\n",
			    gic_its.commands, gic_its.lpi_cpus, gic_its.usable);
		} else {
			(void)gic_its_fail(step);
		}
	}
	if (gic_its.state == GIC_ITS_ON) {
		ret = KERN_SUCCESS;
	}
	lck_mtx_unlock(&gic_its_lock);
	return ret;
}

/*
 * Each event of the device that has its bit in EVENTS (0..31) becomes LPI first_lpi + event on that
 * processor, and the handler is called for it in interrupt context. Thread context.
 */
kern_return_t
gic_v3_its_device_map(uint32_t id, uint32_t events, uint32_t first_lpi, int cpu,
    void (*handler)(void *context, uint32_t intid), void *context)
{
	kern_return_t ret = KERN_SUCCESS;

	if (events == 0 || handler == NULL || first_lpi < GIC_INTID_LPI_MIN ||
	    first_lpi + 32 > GIC_INTID_LPI_MIN + GIC_LPI_MOST || cpu < 0 || cpu >= MAX_CPUS) {
		return KERN_INVALID_ARGUMENT;
	}
	lck_mtx_lock(&gic_its_lock);
	struct gic_its_device *device = NULL;
	if (gic_its.state != GIC_ITS_ON) {
		ret = KERN_FAILURE;
	} else if ((gic_its.usable & 1u << cpu) == 0) {
		ret = KERN_NOT_SUPPORTED;
	} else if ((device = gic_its_device(id)) == NULL) {
		ret = gic_its.stalled ? gic_its_fail("name a device's table") : KERN_RESOURCE_SHORTAGE;
	} else if (device->mapped != 0) {
		ret = KERN_NAME_EXISTS;
	}
	for (uint32_t event = 0; ret == KERN_SUCCESS && event < 32; event++) {
		if ((events & 1u << event) != 0) {
			gic_lpi_attach(first_lpi + event, handler, context);
			if (!gic_its_event_map(device, event, first_lpi + event, cpu)) {
				ret = gic_its_fail("map a device's event");
			}
		}
	}
	if (ret == KERN_SUCCESS) {
		device->first_lpi = first_lpi;
	}
	lck_mtx_unlock(&gic_its_lock);
	return ret;
}

/* Its events are taken back; returns when no handler of them runs. Thread context. */
void
gic_v3_its_device_unmap(uint32_t id)
{
	lck_mtx_lock(&gic_its_lock);
	for (unsigned i = 0; gic_its.state == GIC_ITS_ON && i < GIC_ITS_DEVICE_MOST; i++) {
		struct gic_its_device *device = &gic_its.device[i];

		if (!device->used || device->id != id) {
			continue;
		}
		for (uint32_t event = 0; event < 32; event++) {
			if ((device->mapped & 1u << event) == 0) {
				continue;
			}
			if (!gic_its_event_unmap(device, event, device->first_lpi + event)) {
				(void)gic_its_fail("take a device's event back");
				break;
			}
			gic_lpi_detach(device->first_lpi + event);
		}
		for (int cpu = 0; gic_its.state == GIC_ITS_ON && cpu < MAX_CPUS; cpu++) {
			if ((gic_its.lpi_cpus & 1u << cpu) != 0 && !gic_its_sync(cpu)) {
				(void)gic_its_fail("take a device's event back");
			}
		}
	}
	lck_mtx_unlock(&gic_its_lock);
}

/* A mapped event raised by command, as if the device had written it. Thread context. */
kern_return_t
gic_v3_its_raise(uint32_t id, uint32_t event)
{
	kern_return_t ret = KERN_INVALID_ARGUMENT;

	lck_mtx_lock(&gic_its_lock);
	for (unsigned i = 0; gic_its.state == GIC_ITS_ON && event < 32 && i < GIC_ITS_DEVICE_MOST; i++) {
		struct gic_its_device *device = &gic_its.device[i];

		if (device->used && device->id == id && (device->mapped & 1u << event) != 0) {
			ret = gic_its_command(GITS_CMD_INT | (uint64_t)id << 32, event, 0) ? KERN_SUCCESS :
			    gic_its_fail("raise a device's event");
		}
	}
	lck_mtx_unlock(&gic_its_lock);
	return ret;
}

/* Where a device writes its event number (GITS_TRANSLATER); 0 while the ITS is not up. */
uint64_t
gic_v3_its_doorbell(void)
{
	return os_atomic_load(&gic_its.state, relaxed) == GIC_ITS_ON ? ANNIBALE_GITS_PHYS + GITS_TRANSLATER : 0;
}

/*
 * On the way back to the boot loader, the other processors stopped: true when the hypervisor is
 * left with no address of this kernel's memory. A device may go on writing after that (the Wi-Fi
 * card stays powered), so its events are taken back first: what it writes then is nobody's
 * interrupt. Without the lock, and with no wait for handlers: whoever held it, or ran one, is
 * stopped. The queue's next command is read back, since a command may have been under way.
 */
bool
gic_v3_its_return_quiesce(void)
{
	unsigned state = os_atomic_xchg(&gic_its.state, GIC_ITS_CLOSED, acq_rel);

	if (state == GIC_ITS_CLOSED) {
		return true;
	}
	if (state == GIC_ITS_ON && !gic_its.stalled) {
		gic_its.write = (uint32_t)(gic_read64(gic_its.regs + GITS_CWRITER) / GITS_CMD_BYTES) % GIC_ITS_QUEUE_COMMANDS;
	}
	for (unsigned i = 0; state == GIC_ITS_ON && i < GIC_ITS_DEVICE_MOST; i++) {
		struct gic_its_device *device = &gic_its.device[i];

		for (uint32_t event = 0; device->used && event < 32 && !gic_its.stalled; event++) {
			if ((device->mapped & 1u << event) != 0) {
				os_atomic_store(&gic_lpi[device->first_lpi + event - GIC_INTID_LPI_MIN].handler, NULL, seq_cst);
				(void)gic_its_event_unmap(device, event, device->first_lpi + event);
			}
		}
	}
	/* (a start that was under way has written the registers too) */
	return gic_its_shut();
}

static size_t
gic_its_report(char *text, size_t size)
{
	static const char *const states[] = { "off", "on", "failed", "closed" };
	unsigned state = os_atomic_load(&gic_its.state, relaxed);
	size_t n = 0;

	if (state == GIC_ITS_OFF) {
		return 0;
	}
	n += (size_t)snprintf(text, size, "\nvits state=%s commands=%u lpi_cpus=%#x usable=%#x", states[state],
	    gic_its.commands, gic_its.lpi_cpus, gic_its.usable);
	if (gic_its.step != NULL && n < size) {
		n += (size_t)snprintf(text + n, size - n, " failed=\"%s\" command=%#llx,%#llx,%#llx creadr=%#llx",
		    gic_its.step, (unsigned long long)gic_its.failed[0], (unsigned long long)gic_its.failed[1],
		    (unsigned long long)gic_its.failed[2], (unsigned long long)gic_its.failed[3]);
	}
	for (int cpu = 0; cpu < MAX_CPUS && n < size; cpu++) {
		if ((gic_its.lpi_cpus & 1u << cpu) != 0) {
			n += (size_t)snprintf(text + n, size - n, "\nvits cpu %d rdbase=%u test_cpu=%d", cpu,
			    gic_its.rdbase[cpu], gic_its.test_cpu[cpu]);
		}
	}
	for (unsigned i = 0; i < GIC_LPI_MOST && n < size; i++) {
		if (os_atomic_load(&gic_lpi[i].handler, relaxed) != NULL) {
			n += (size_t)snprintf(text + n, size - n, "\nlpi %u count=%llu cpu=%d", GIC_INTID_LPI_MIN + i,
			    (unsigned long long)os_atomic_load(&gic_lpi[i].count, relaxed),
			    os_atomic_load(&gic_lpi[i].last_cpu, relaxed));
		}
	}
	return n;
}
