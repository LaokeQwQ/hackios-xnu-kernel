/*
 * XNU system sleep (S2R) support for generic PSCI SMP boards: part of psci_smp.c.
 *
 * Keeps system sleep disabled by default (syssleep=0). When booted with syssleep=1 on SMP,
 * arms a single-shot permit so one IOCPUSleepKernel() cycle runs cleanly without a powerd
 * sleep/wake loop: secondary CPUs write ARM_CPU_ON_SLEEP_PATH, quiesce only their own GIC
 * redistributor, and call PSCI_CPU_OFF; the boot processor verifies secondaries are off within
 * a bounded window, quiesces its own GIC interface, and dry-resumes through arm_init_cpu().
 * Additional cycles can be armed explicitly via kern.annibale.sys_sleep_arm=1.
 */

extern uint64_t wake_abstime;
extern bool sched_is_cpu_init_completed(void);

#define PSCI_SYSSLEEP_MODE_OFF          0u
#define PSCI_SYSSLEEP_MODE_DRY_RESUME   1u

enum {
	PSCI_SYSSLEEP_STAGE_NONE = 0,
	PSCI_SYSSLEEP_STAGE_WAIT_SECONDARIES = 1,
	PSCI_SYSSLEEP_STAGE_SERIAL_SLEEP = 2,
	PSCI_SYSSLEEP_STAGE_GIC_SLEEP = 3,
	PSCI_SYSSLEEP_STAGE_ARM_INIT_CPU = 4,
};

static struct {
	uint32_t mode;
	bool     enabled;
	bool     invalid_arg;
	uint32_t permits;
	uint32_t cycles_entered;
	uint32_t cycles_resumed;
	uint32_t secondary_timeouts;
	uint32_t cpu_off_refusals;
	uint32_t wake_failures;
	uint32_t last_stage;
	uint32_t expected_secondary_mask;
	uint32_t slept_secondary_mask;
	uint32_t last_slept_secondary_mask;
	uint32_t resumed_secondary_mask;
	uint32_t failed_secondary_mask;
	uint32_t secondary_off_count[MAX_CPUS];
	uint32_t start_fail_count[MAX_CPUS];
	int32_t  last_cpu_off_err[MAX_CPUS];
} psci_syssleep;

bool
psci_smp_syssleep_init(bool present, uint32_t mode)
{
	psci_syssleep.mode = PSCI_SYSSLEEP_MODE_OFF;
	psci_syssleep.enabled = false;
	psci_syssleep.invalid_arg = false;
	os_atomic_store(&psci_syssleep.permits, 0u, release);

	if (!present || mode == PSCI_SYSSLEEP_MODE_OFF) {
		return false;
	}
	if (mode == PSCI_SYSSLEEP_MODE_DRY_RESUME) {
		psci_syssleep.mode = mode;
		psci_syssleep.enabled = true;
		os_atomic_store(&psci_syssleep.permits, 1u, release);
		printf("psci: syssleep=1 enabled (single-shot S2R dry-resume, sys_suspend_feat=%d)\n",
		    psci_sys_suspend_feat);
		return true;
	}
	psci_syssleep.invalid_arg = true;
	printf("psci: syssleep=%u unsupported; keeping system sleep disabled\n", mode);
	return false;
}

bool
psci_smp_syssleep_allowed(void)
{
	if (!psci_syssleep.enabled || ml_get_cpu_count() <= 1 || !sched_is_cpu_init_completed()) {
		return false;
	}
	if (os_atomic_load(&psci_syssleep.failed_secondary_mask, acquire) != 0) {
		return false;
	}
	return os_atomic_load(&psci_syssleep.permits, acquire) > 0;
}

kern_return_t
psci_smp_syssleep_arm(bool arm)
{
	if (!psci_syssleep.enabled || ml_get_cpu_count() <= 1) {
		return KERN_NOT_SUPPORTED;
	}
	if (arm && os_atomic_load(&psci_syssleep.failed_secondary_mask, acquire) != 0) {
		return KERN_FAILURE;
	}
	os_atomic_store(&psci_syssleep.permits, arm ? 1u : 0u, release);
	return KERN_SUCCESS;
}

void
psci_smp_note_start_result(int cpu, kern_return_t kr)
{
	if (cpu < 0 || cpu >= MAX_CPUS || cpu == master_cpu) {
		return;
	}
	if (kr == KERN_SUCCESS) {
		if (psci_syssleep.cycles_entered > 0) {
			os_atomic_or(&psci_syssleep.resumed_secondary_mask, 1u << cpu, release);
		}
		os_atomic_andnot(&psci_syssleep.failed_secondary_mask, 1u << cpu, release);
		return;
	}
	psci_syssleep.start_fail_count[cpu]++;
	os_atomic_inc(&psci_syssleep.wake_failures, relaxed);
	os_atomic_or(&psci_syssleep.failed_secondary_mask, 1u << cpu, release);
	char line[128];
	snprintf(line, sizeof(line), "psci: syssleep: cpu %d failed to start/resume (kr=%d)\n", cpu, kr);
	loader_log_line(line);
}

/*
 * Secondary CPU S2R power-off path (called from GenericARMCPU::quiesceCPU() while ml_is_quiescing()).
 * Preserves shared GICD SPIs, publishes ARM_CPU_ON_SLEEP_PATH so cpu_exit_wait() completes, and
 * powers off the core via PSCI_CPU_OFF so IOCPUSleepKernel() can restart it with PSCI_CPU_ON.
 */
void
psci_smp_cpu_sleep_off(void)
{
	cpu_data_t *cdp = getCpuDatap();
	int cpu = cpu_number();

	__builtin_arm_wsr("DAIFSet", DAIFSC_ALL);
	__builtin_arm_wsr64("CNTV_CTL_EL0", CNTV_CTL_EL0_IMASKED);
	gic_v3_irq_cpu_sleep();

	cdp->cpu_sleep_token = ARM_CPU_ON_SLEEP_PATH;
	CleanPoC_DcacheRegion((vm_offset_t)cdp, sizeof(*cdp));
	if (cpu >= 0 && cpu < MAX_CPUS) {
		psci_syssleep.secondary_off_count[cpu]++;
		os_atomic_or(&psci_syssleep.slept_secondary_mask, 1u << cpu, release);
		os_atomic_store(&psci_smp_cpu_stage[cpu], PSCI_SMP_CPU_OFF, release);
	}
	__builtin_arm_dsb(DSB_SY);

	int64_t status = psci_call(PSCI_CPU_OFF, 0, 0, 0);
	if (cpu >= 0 && cpu < MAX_CPUS) {
		psci_syssleep.last_cpu_off_err[cpu] = (int32_t)status;
	}
	os_atomic_inc(&psci_syssleep.cpu_off_refusals, relaxed);
	for (;;) {
		__builtin_arm_wfi();
	}
}

/* Bounded confirmation that every started secondary CPU reached sleep token + PSCI_AFFINITY_OFF. */
static void
psci_smp_wait_secondaries_off(void)
{
	uint32_t expected = os_atomic_load(&psci_smp_started, acquire) & ~(1u << master_cpu);
	int max_cpu = ml_get_max_cpu_number();
	uint64_t now = mach_absolute_time(), deadline;

	psci_syssleep.expected_secondary_mask = expected;
	nanoseconds_to_absolutetime(PSCI_SMP_STOP_SECONDS * NSEC_PER_SEC, &deadline);
	deadline += now;

	for (int cpu = 0; cpu <= max_cpu && cpu < MAX_CPUS; cpu++) {
		cpu_data_t *target = cpu_datap(cpu);

		if (cpu == master_cpu || target == NULL || (expected & (1u << cpu)) == 0) {
			continue;
		}
		bool confirmed = false;
		do {
			bool token_ok = os_atomic_load(&target->cpu_sleep_token, acquire) == ARM_CPU_ON_SLEEP_PATH;
			bool stage_ok = os_atomic_load(&psci_smp_cpu_stage[cpu], acquire) == PSCI_SMP_CPU_OFF;
			if (token_ok && stage_ok) {
				int64_t state = psci_call(PSCI_AFFINITY_INFO, target->cpu_phys_id, 0, 0);
				if (state == PSCI_AFFINITY_OFF || state < 0) {
					confirmed = true;
					break;
				}
			}
			now = mach_absolute_time();
		} while (now < deadline);
		if (!confirmed) {
			psci_syssleep.secondary_timeouts++;
			char line[128];
			snprintf(line, sizeof(line),
			    "psci: syssleep: cpu %d did not confirm offline within %ds (stage=%u token=%#x)\n",
			    cpu, PSCI_SMP_STOP_SECONDS, os_atomic_load(&psci_smp_cpu_stage[cpu], acquire),
			    os_atomic_load(&target->cpu_sleep_token, acquire));
			loader_log_line(line);
			annibale_stuck_cpu_dump("syssleep_wait", 1u << cpu, false);
		}
	}
}

/*
 * Boot processor S2R sleep entry (called from ml_arm_sleep() on BootCpuData).
 * Consumes the single-shot permit, confirms secondaries are off within a bounded timeout,
 * quiesces the boot processor's own GIC interface, and dry-resumes through arm_init_cpu().
 */
void
psci_smp_master_sleep(void)
{
	cpu_data_t *cdp = getCpuDatap();

	uint32_t prev = os_atomic_load(&psci_syssleep.permits, acquire);
	if (prev > 0) {
		os_atomic_store(&psci_syssleep.permits, prev - 1u, release);
	}
	psci_syssleep.cycles_entered++;
	psci_syssleep.last_slept_secondary_mask = os_atomic_xchg(&psci_syssleep.slept_secondary_mask, 0u, acq_rel);
	os_atomic_store(&psci_syssleep.resumed_secondary_mask, 0u, release);
	os_atomic_store(&psci_syssleep.failed_secondary_mask, 0u, release);

	psci_syssleep.last_stage = PSCI_SYSSLEEP_STAGE_WAIT_SECONDARIES;
	psci_smp_wait_secondaries_off();

	wake_abstime = ml_get_timebase();
	ml_set_reset_time(UINT64_MAX);
	cdp->cpu_sleep_token = ARM_CPU_ON_SLEEP_PATH;

	psci_syssleep.last_stage = PSCI_SYSSLEEP_STAGE_SERIAL_SLEEP;
	serial_go_to_sleep();
#if CONFIG_CPU_COUNTERS
	mt_sleep();
#endif

	psci_syssleep.last_stage = PSCI_SYSSLEEP_STAGE_GIC_SLEEP;
	gic_v3_irq_cpu_sleep();

	psci_syssleep.last_stage = PSCI_SYSSLEEP_STAGE_ARM_INIT_CPU;
	psci_syssleep.cycles_resumed++;
	arm_init_cpu(cdp, 0);
	panic("psci: arm_init_cpu returned during syssleep resume");
}

int
psci_smp_syssleep_report(char *buf, size_t size)
{
	cpu_data_t *master = cpu_datap(master_cpu);
	uint32_t non_master_spis = master != NULL ? gic_v3_irq_non_master_spis(master->cpu_phys_id) : 0;
	size_t n = (size_t)snprintf(buf, size,
	    "mode=%u enabled=%u invalid_arg=%u permits=%u allowed=%u sys_suspend_feat=%d sys_off_feat=%d cpu_init=%u "
	    "cycles=%u/%u secondary_timeouts=%u cpu_off_refusals=%u wake_failures=%u "
	    "non_master_spis=%u last_stage=%u expected=%#x slept=%#x resumed=%#x failed=%#x\n",
	    psci_syssleep.mode, psci_syssleep.enabled, psci_syssleep.invalid_arg,
	    os_atomic_load(&psci_syssleep.permits, relaxed), psci_smp_syssleep_allowed(),
	    psci_sys_suspend_feat, psci_sys_off_feat, sched_is_cpu_init_completed() ? 1u : 0u,
	    psci_syssleep.cycles_entered, psci_syssleep.cycles_resumed,
	    psci_syssleep.secondary_timeouts, os_atomic_load(&psci_syssleep.cpu_off_refusals, relaxed),
	    os_atomic_load(&psci_syssleep.wake_failures, relaxed), non_master_spis,
	    psci_syssleep.last_stage, psci_syssleep.expected_secondary_mask,
	    psci_syssleep.last_slept_secondary_mask,
	    os_atomic_load(&psci_syssleep.resumed_secondary_mask, relaxed),
	    os_atomic_load(&psci_syssleep.failed_secondary_mask, relaxed));

	int max_cpu = ml_get_max_cpu_number();
	for (int cpu = 0; cpu <= max_cpu && cpu < MAX_CPUS && n < size; cpu++) {
		if (cpu_datap(cpu) == NULL) {
			continue;
		}
		n += (size_t)snprintf(buf + n, size - n,
		    "cpu %d stage=%u sleep_offs=%u start_fails=%u last_off_err=%d\n",
		    cpu, os_atomic_load(&psci_smp_cpu_stage[cpu], relaxed),
		    psci_syssleep.secondary_off_count[cpu], psci_syssleep.start_fail_count[cpu],
		    psci_syssleep.last_cpu_off_err[cpu]);
	}
	return (int)(n < size ? n : size);
}
