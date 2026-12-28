/*
 * Opt-in gpu_tl=1 SM8750 GX clock-cycle and CX-domain GBIF/GMU counter capture.
 *
 * Included by adreno8_gpu.c. Keeps zero register writes, zero powerup-list entries,
 * and zero runtime MMIO reads when gpu_tl=0. All register offsets and A8XX countable
 * IDs match OnePlus SM8750 graphics-kernel (d50b305f7da9), Linux a8xx_gpu.c, and
 * Mesa a8xx_perfcntrs.xml.
 */

#ifndef ADRENO8_GPU_TL_SAMPLES
#define ADRENO8_GPU_TL_SAMPLES 14u
#endif

static bool
gpu_tl_perf_enabled(void)
{
	if (gpu_tl_perf_mode < 0) {
		uint32_t on = 0;
		gpu_tl_perf_mode = PE_parse_boot_argn("gpu_tl", &on, sizeof(on)) && on != 0;
	}
	return gpu_tl_perf_mode != 0;
}

static uint64_t
gpu_tl_read64(vm_offset_t base, uint32_t hi_off, uint32_t lo_off)
{
	uint32_t hi = adreno8_rd(base + hi_off), lo = adreno8_rd(base + lo_off);
	for (unsigned retry = 0; retry < 3u; retry++) {
		uint32_t again = adreno8_rd(base + hi_off);
		if (again == hi)
			break;
		hi = again;
		lo = adreno8_rd(base + lo_off);
	}
	return ((uint64_t)hi << 32) | lo;
}

static uint32_t
gpu_tl_powerup_dynamic_count(void)
{
	return gpu_tl_perf_enabled() ? 3u : 0u;
}

/* Append CP0 select and RBBM perfctr enables to the IFPC dynamic restore list (SLICE last per adreno_gen8.c:2665). */
static void
gpu_tl_powerup_append(uint32_t *words, uint32_t *at, uint32_t *dynamic)
{
	static const struct a8_reg_pair regs[] = {
		{ GEN8_CP_PERFCTR_CP_SEL_0, A8_PERF_CP_ALWAYS_COUNT },
		{ GEN8_RBBM_PERFCTR_CNTL, 1u },
		{ GEN8_RBBM_SLICE_PERFCTR_CNTL, 1u },
	};
	if (!gpu_tl_perf_enabled())
		return;
	for (unsigned i = 0; i < A8_COUNT(regs); i++) {
		words[(*at)++] = 0u;
		words[(*at)++] = regs[i].reg;
		words[(*at)++] = regs[i].value;
		(*dynamic)++;
	}
}

static void
gpu_tl_config_counters(void)
{
	if (adreno8_direct_ring || !gpu_tl_perf_enabled())
		return;
	/* GMUCX XOCLK_0 byte 0 keeps GPU busy (0x20); byte 1 counts total throttled XO ticks (0x0f). */
	uint32_t xoclk0 = gpu_gmu_read(GMU(GEN8_GMUCX_POWER_COUNTER_SELECT_XOCLK_0));
	gpu_gmu_write(GMU(GEN8_GMUCX_POWER_COUNTER_SELECT_XOCLK_0),
	    (xoclk0 & ~0xffffu) | A8_XOCLK_GPU_BUSY | (A8_XOCLK_TOTAL_THROTTLED << 8));
	/* GBIF CX-domain counters: PWR_CNT 0..1 (M0/M1 DDR stall) + PERF_CNT 0..6 (all-ch beats,
	 * CH0 RD/WR hold-off, SMMU/RBUF CH0 read cycles & sample counts; Mesa a8xx_perfcntrs.xml). */
	const uint32_t mask = 0x7fu | (0x3u << 16);
	uint32_t en = gpu_read(GEN8_GBIF_PERF_PWR_CNT_EN);
	uint32_t clr = gpu_read(GEN8_GBIF_PERF_PWR_CNT_CLR);
	gpu_write(GEN8_GBIF_PERF_PWR_CNT_CLR, clr | mask);
	gpu_write(GEN8_GBIF_PERF_PWR_CNT_CLR, clr & ~mask);
	gpu_write(GEN8_GBIF_PWR_CNT_SEL, A8_GBIF_PWR_M0_STALL | (A8_GBIF_PWR_M1_STALL << 8));
	gpu_write(GEN8_GBIF_PERF_CNT_SEL_0,
	    A8_GBIF_RW_BEATS_ALL | (A8_GBIF_CH0_HELD_OFF_RD << 8) |
	    (A8_GBIF_CH0_HELD_OFF_WR << 16) | (A8_GBIF_SMMU_RD_CYC_CH0 << 24));
	gpu_write(GEN8_GBIF_PERF_CNT_SEL_1,
	    A8_GBIF_RBUF_RD_CYC_CH0 | (A8_GBIF_SMMU_RD_SMP_CH0 << 8) |
	    (A8_GBIF_RBUF_RD_SMP_CH0 << 16));
	gpu_write(GEN8_GBIF_PERF_PWR_CNT_EN, en | mask);
	/* GX-domain CP0 cycle counter (A8XX_PERF_CP_ALWAYS_COUNT = 1). */
	gpu_write(GEN8_CP_PERFCTR_CP_SEL_0, A8_PERF_CP_ALWAYS_COUNT);
	gpu_write(GEN8_RBBM_PERFCTR_CNTL, 1u);
	gpu_write(GEN8_RBBM_SLICE_PERFCTR_CNTL, 1u);
}

static bool
gpu_tl_flush_rbbm_perfcntrs(void)
{
	adreno8_wr(adreno8_gpu.base + 4u * GEN8_RBBM_PERFCTR_FLUSH_HOST_CMD, 1u);
	adreno8_wr(adreno8_gpu.base + 4u * GEN8_RBBM_SLICE_PERFCTR_FLUSH_HOST_CMD, 1u);
	adreno8_settle();
	for (unsigned i = 0; i < 10u; i++) {
		if (adreno8_rd(adreno8_gpu.base + 4u * GEN8_RBBM_PERFCTR_FLUSH_HOST_STATUS) & 1u)
			return true;
		adreno8_sleep_us(10);
	}
	return (adreno8_rd(adreno8_gpu.base + 4u * GEN8_RBBM_PERFCTR_FLUSH_HOST_STATUS) & 1u) != 0;
}

/*
 * Sample CX-domain GMU/GBIF counters and, when GX is already powered and clocked,
 * flush and read GX-domain RBBM_PERFCTR_CP_0. Never wakes a collapsed GX rail and
 * never calls gpu_fail().
 */
bool
adreno8_gpu_tl_sample(uint64_t out[ADRENO8_GPU_TL_SAMPLES], bool *gx_valid)
{
	bool temp_oob = false;
	if (out == NULL || gx_valid == NULL)
		return false;
	memset(out, 0, sizeof(uint64_t) * ADRENO8_GPU_TL_SAMPLES);
	*gx_valid = false;
	if (gpu_quiesced || gpu_state != GPU_TESTED || adreno8_direct_ring ||
	    !adreno8_gpu.base || !adreno8_gmu.base ||
	    !adreno8_hwsched_ready() || !adreno8_gpu_memory_ready() || adreno8_gpu_faulted())
		return false;
	out[7] = gpu_tl_gen;
	if (GMU(GEN8_GMUCX_POWER_COUNTER_XOCLK_H_4) + 4u <= adreno8_gmu.size) {
		out[0] = gpu_tl_read64(adreno8_gmu.base, GMU(GEN8_GMUCX_POWER_COUNTER_XOCLK_H_0), GMU(GEN8_GMUCX_POWER_COUNTER_XOCLK_L_0));
		out[1] = gpu_tl_read64(adreno8_gmu.base, GMU(GEN8_GMUCX_POWER_COUNTER_XOCLK_H_1), GMU(GEN8_GMUCX_POWER_COUNTER_XOCLK_L_1));
		out[2] = gpu_tl_read64(adreno8_gmu.base, GMU(GEN8_GMUCX_POWER_COUNTER_XOCLK_H_4), GMU(GEN8_GMUCX_POWER_COUNTER_XOCLK_L_4));
	}
	if (4u * (GEN8_GBIF_PWR_CNT_HI_1 + 1u) <= adreno8_gpu.size) {
		out[3] = gpu_tl_read64(adreno8_gpu.base, 4u * GEN8_GBIF_PWR_CNT_HI_0, 4u * GEN8_GBIF_PWR_CNT_LO_0);
		out[4] = gpu_tl_read64(adreno8_gpu.base, 4u * GEN8_GBIF_PWR_CNT_HI_1, 4u * GEN8_GBIF_PWR_CNT_LO_1);
		out[5] = gpu_tl_read64(adreno8_gpu.base, 4u * GEN8_GBIF_PERF_CNT_HI_0, 4u * GEN8_GBIF_PERF_CNT_LO_0);
		out[8] = gpu_tl_read64(adreno8_gpu.base, 4u * GEN8_GBIF_PERF_CNT_HI_1, 4u * GEN8_GBIF_PERF_CNT_LO_1);
		out[9] = gpu_tl_read64(adreno8_gpu.base, 4u * GEN8_GBIF_PERF_CNT_HI_2, 4u * GEN8_GBIF_PERF_CNT_LO_2);
		out[10] = gpu_tl_read64(adreno8_gpu.base, 4u * GEN8_GBIF_PERF_CNT_HI_3, 4u * GEN8_GBIF_PERF_CNT_LO_3);
		out[11] = gpu_tl_read64(adreno8_gpu.base, 4u * GEN8_GBIF_PERF_CNT_HI_4, 4u * GEN8_GBIF_PERF_CNT_LO_4);
		out[12] = gpu_tl_read64(adreno8_gpu.base, 4u * GEN8_GBIF_PERF_CNT_HI_5, 4u * GEN8_GBIF_PERF_CNT_LO_5);
		out[13] = gpu_tl_read64(adreno8_gpu.base, 4u * GEN8_GBIF_PERF_CNT_HI_6, 4u * GEN8_GBIF_PERF_CNT_LO_6);
	}
	if (4u * (GEN8_RBBM_SLICE_PERFCTR_FLUSH_HOST_CMD + 1u) > adreno8_gpu.size ||
	    !GMU_PWR_GX_UP(gpu_gmu_read(GMU_PWR_CLK_STATUS)))
		return true;
	if (!oob_held && adreno8_gpu8_ifpc) {
		if (!adreno8_gpu_oob_acquire())
			return true;
		temp_oob = true;
	}
	if (GMU_PWR_GX_UP(gpu_gmu_read(GMU_PWR_CLK_STATUS)) && gpu_tl_flush_rbbm_perfcntrs()) {
		out[6] = gpu_tl_read64(adreno8_gpu.base, 4u * GEN8_RBBM_PERFCTR_CP_0_HI, 4u * GEN8_RBBM_PERFCTR_CP_0_LO);
		*gx_valid = true;
	}
	if (temp_oob && adreno8_gpu8_ifpc && oob_held && gpu_state == GPU_TESTED) {
		gpu_gmu_write(GMU_HOST2GMU_SET, 1u << 31);
		adreno8_settle();
		oob_held = false;
	}
	return true;
}
