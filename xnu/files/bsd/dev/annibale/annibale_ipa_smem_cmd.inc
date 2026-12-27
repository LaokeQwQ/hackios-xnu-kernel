#ifndef _ANNIBALE_IPA_SMEM_CMD_INC_
#define _ANNIBALE_IPA_SMEM_CMD_INC_

#ifndef IPA_TZ_HDR_SLOTS
#define IPA_TZ_HDR_SLOTS        3u
#define IPA_TZ_HDR_SLOT_SZ      0x10000u
#endif

/*
 * Carve the 128 KiB GSI ring + buffer pool arena (<4 GiB, 128 KiB-aligned) from the top gap of
 * lowdma above modem_svc (arena_top) and audio (0xcf66f000..0xcf67f000), and below ipa_tz_hdr
 * (low_end - 0x30000..low_end). IPA 5.5 in SMMU S1 bypass uses a 32-bit DMA mask while XNU general
 * VM pages sit above 4 GiB.
 */
static inline bool
ipa_gsi_lowdma_pick(uint64_t low, uint64_t mb, uint64_t *pa_out)
{
	if (pa_out == NULL || low < 0x80000000ULL || mb < 64ULL || mb > 1024ULL) {
		return false;
	}
	uint64_t low_end = low + (mb << 20);
	if (low_end > 0x100000000ULL || low_end < low + 0x0752c000ULL) {
		return false;
	}
	uint64_t arena_top = (low_end - 0x0012c000ULL) & ~0xfffffULL;
	uint64_t tz_hdr_base = low_end - (uint64_t)IPA_TZ_HDR_SLOTS * IPA_TZ_HDR_SLOT_SZ;
	if (tz_hdr_base < arena_top + IPA_GSI_RING_MEM_SIZE) {
		return false;
	}
	uint64_t pa = (tz_hdr_base - IPA_GSI_RING_MEM_SIZE) & ~(uint64_t)(IPA_GSI_RING_MEM_SIZE - 1u);
	uint64_t end = pa + IPA_GSI_RING_MEM_SIZE;
	uint64_t aud_alt = low + ((mb - 1ULL) << 20);
	if (pa < arena_top || end > tz_hdr_base ||
	    (pa < 0xcf67f000ULL && end > 0xcf66f000ULL) ||
	    (pa < aud_alt + 0x10000ULL && end > aud_alt)) {
		return false;
	}
	*pa_out = pa;
	return true;
}

static inline void
ipa_gsi_cache_flush_inv(uintptr_t start, size_t len)
{
#ifndef IPA_GSI_HOST_TEST
	__builtin_arm_dsb(0xf);
	for (uintptr_t line = start & ~(uintptr_t)63u; line < start + len; line += 64u) {
		__asm__ volatile("dc civac, %0" :: "r"(line) : "memory");
	}
	__builtin_arm_dsb(0xf);
#else
	(void)start; (void)len;
#endif
}

/*
 * Device-side Q6 SMEM_IPA_FILTER_TABLE (item 497, 0xd800 bytes) allocation under the shared
 * annibale_smem_alloc_lock + TCSR mutex 3 hardware spinlock, and APPS_CMD_PROD (endpoint 14, GSI
 * channel 12) immediate command execution to initialize IPA 5.5 SRAM header, proc-ctx, routing,
 * and filter tables before MPSS QMI 0x31 INIT_MODEM_DRIVER runs.
 */

static uint32_t
ipa_smem_rd32(uint32_t off)
{
	return *(volatile uint32_t *)(ipa_smem_vbase + off);
}

static void
ipa_smem_wr32(uint32_t off, uint32_t val)
{
	*(volatile uint32_t *)(ipa_smem_vbase + off) = val;
	__builtin_arm_dsb(0xf);
}

static bool
ipa_tcsr_hwlock_acquire(void)
{
	if (ipa_tcsr_mutex3_vbase == 0) {
		ipa_tcsr_mutex3_vbase = ml_io_map((vm_offset_t)IPA_TCSR_MUTEX3_PHYS, 0x1000u);
		if (ipa_tcsr_mutex3_vbase == 0) {
			return false;
		}
	}
	volatile uint32_t *reg = (volatile uint32_t *)ipa_tcsr_mutex3_vbase;
	for (unsigned i = 0; i < 10000u; i++) {
		*reg = IPA_SMEM_HWLOCK_APPS;
		__builtin_arm_dsb(0xf);
		if (*reg == IPA_SMEM_HWLOCK_APPS) {
			return true;
		}
		delay_for_interval(10, NSEC_PER_USEC);
	}
	return false;
}

static void
ipa_tcsr_hwlock_release(void)
{
	if (ipa_tcsr_mutex3_vbase != 0) {
		__builtin_arm_dsb(0xf);
		*(volatile uint32_t *)ipa_tcsr_mutex3_vbase = 0u;
		__builtin_arm_dsb(0xf);
	}
}

static uint32_t
ipa_smem_find_mpss_part(uint32_t *part_sz_out, uint32_t *cacheline_out)
{
	uint32_t toc = IPA_SMEM_SIZE - 0x1000u;
	if (ipa_smem_rd32(toc) != 0x434f5424u) {
		toc = 0u;
		if (ipa_smem_rd32(toc) != 0x434f5424u) {
			return 0u;
		}
	}
	uint32_t count = ipa_smem_rd32(toc + 8u);
	for (uint32_t i = 0; i < count && i < 64u; i++) {
		uint32_t e = toc + 32u + i * 48u;
		if (e + 48u > IPA_SMEM_SIZE) {
			break;
		}
		uint32_t off = ipa_smem_rd32(e + 0u);
		uint32_t sz = ipa_smem_rd32(e + 4u);
		uint32_t hosts = ipa_smem_rd32(e + 12u);
		uint32_t cl = ipa_smem_rd32(e + 16u);
		uint16_t h0 = (uint16_t)(hosts & 0xffffu);
		uint16_t h1 = (uint16_t)(hosts >> 16);
		if (((h0 == IPA_SMEM_HOST_APPS && h1 == IPA_SMEM_HOST_MPSS) ||
		     (h0 == IPA_SMEM_HOST_MPSS && h1 == IPA_SMEM_HOST_APPS)) &&
		    off != 0u && sz >= 64u && (uint64_t)off + sz <= IPA_SMEM_SIZE &&
		    ipa_smem_rd32(off) == 0x54525024u) {
			if (part_sz_out != NULL) {
				*part_sz_out = sz;
			}
			if (cacheline_out != NULL) {
				*cacheline_out = cl;
			}
			return off;
		}
	}
	return 0u;
}

static uint32_t
ipa_data_init_q6_smem(void)
{
	uint8_t stats_buf[IPA_PER_STATS_SMEM_SIZE];
	uint32_t part_sz = 0, cacheline = 0, data_off = 0;

	if (ipa_smem_vbase == 0) {
		ipa_smem_vbase = ml_io_map_unmappable((vm_offset_t)IPA_SMEM_PHYS_PRIMARY,
		    (vm_size_t)IPA_SMEM_SIZE, VM_WIMG_WCOMB);
		if (ipa_smem_vbase == 0) {
			return 0u;
		}
	}
	if (ipa_hw_init_msm_peripheral_stats(stats_buf, sizeof(stats_buf)) != 0) {
		return 0u;
	}

	lck_mtx_lock(&annibale_smem_alloc_lock);
	bool hwlocked = ipa_tcsr_hwlock_acquire();
	uint32_t part = hwlocked ? ipa_smem_find_mpss_part(&part_sz, &cacheline) : 0u;
	if (part != 0u) {
		uint32_t uncached_end = ipa_smem_rd32(part + 12u);
		uint32_t cached_start = ipa_smem_rd32(part + 16u);
		if (uncached_end >= 32u && uncached_end <= cached_start && cached_start <= part_sz) {
			for (uint32_t at = 32u; at + 16u <= uncached_end; ) {
				uint32_t hdr = ipa_smem_rd32(part + at);
				uint32_t sz = ipa_smem_rd32(part + at + 4u);
				uint32_t pad = ipa_smem_rd32(part + at + 8u);
				uint32_t pad_data = pad & 0xffffu;
				uint32_t pad_hdr = pad >> 16;
				if ((hdr & 0xffffu) != IPA_SMEM_CANARY || pad_data > sz ||
				    (uint64_t)at + 16u + pad_hdr + sz > uncached_end) {
					break;
				}
				if ((hdr >> 16) == IPA_Q6_SMEM_ITEM_FILTER_TABLE) {
					if (sz - pad_data >= IPA_Q6_SMEM_SIZE) {
						data_off = part + at + 16u + pad_hdr;
					}
					break;
				}
				at += 16u + pad_hdr + sz;
			}
			if (data_off == 0u && cacheline != 0u && cacheline <= part_sz) {
				for (uint32_t at = part_sz - cacheline; at >= cached_start && at < part_sz; ) {
					uint32_t hdr = ipa_smem_rd32(part + at);
					uint32_t sz = ipa_smem_rd32(part + at + 4u);
					uint32_t pad = ipa_smem_rd32(part + at + 8u);
					uint32_t pad_data = pad & 0xffffu;
					uint32_t pad_hdr = pad >> 16;
					uint64_t sub_off = (uint64_t)pad_hdr + sz;
					uint64_t decr = sub_off + cacheline;
					if ((hdr & 0xffffu) != IPA_SMEM_CANARY || pad_data > sz ||
					    sz > at - cached_start || at < sub_off ||
					    at - (uint32_t)sub_off < cached_start) {
						break;
					}
					if ((hdr >> 16) == IPA_Q6_SMEM_ITEM_FILTER_TABLE) {
						if (sz - pad_data >= IPA_Q6_SMEM_SIZE) {
							data_off = part + at - (uint32_t)sub_off;
						}
						break;
					}
					if (at < decr) {
						break;
					}
					at -= (uint32_t)decr;
				}
			}
			if (data_off == 0u && uncached_end + 16u + IPA_Q6_SMEM_SIZE <= cached_start) {
				uint32_t off = part + uncached_end + 16u;
				for (uint32_t i = 0; i < IPA_Q6_SMEM_SIZE; i += 4u) {
					ipa_smem_wr32(off + i, 0u);
				}
				ipa_smem_wr32(part + uncached_end + 0u,
				    IPA_SMEM_CANARY | (IPA_Q6_SMEM_ITEM_FILTER_TABLE << 16));
				ipa_smem_wr32(part + uncached_end + 4u, IPA_Q6_SMEM_SIZE);
				ipa_smem_wr32(part + uncached_end + 8u, 0u);
				ipa_smem_wr32(part + uncached_end + 12u, 0u);
				ipa_smem_wr32(part + 12u, uncached_end + 16u + IPA_Q6_SMEM_SIZE);
				data_off = off;
			}
			if (data_off != 0u) {
				for (uint32_t i = 0; i < IPA_PER_STATS_SMEM_SIZE; i += 4u) {
					uint32_t w;
					memcpy(&w, stats_buf + i, 4u);
					ipa_smem_wr32(data_off + i, w);
				}
			}
		}
	}
	if (hwlocked) {
		ipa_tcsr_hwlock_release();
	}
	lck_mtx_unlock(&annibale_smem_alloc_lock);
	return data_off != 0u ? (uint32_t)(IPA_SMEM_PHYS_PRIMARY + data_off) : 0u;
}

struct ipa_cmd_wait_ctx {
	uint64_t expected_tre_pa;
	bool done, failed;
};

static void
ipa_cmd_tx_complete(void *ctx, uint64_t xfer_ptr, uint8_t code)
{
	struct ipa_cmd_wait_ctx *w = (struct ipa_cmd_wait_ctx *)ctx;
	if (code != IPA_GSI_EVT_EOT && code != IPA_GSI_EVT_SUCCESS) {
		w->failed = true;
	} else if (xfer_ptr == w->expected_tre_pa) {
		w->done = true;
	}
}

static int
ipa_data_exec_imm_cmd(uint32_t *slot_io, uint16_t opcode, const uint8_t *pyld, size_t pyld_len,
    uintptr_t img_va, size_t img_len)
{
	uint32_t slot = *slot_io;
	uint8_t *ring_va = (uint8_t *)ipa_gsi_ring_va + IPA_GSI_CMD_RING_OFF;
	uint64_t ring_pa = ipa_gsi_ring_pa + IPA_GSI_CMD_RING_OFF;
	uint8_t *pyld_va = (uint8_t *)ipa_gsi_ring_va + IPA_GSI_CMD_PYLD_OFF;
	uint64_t pyld_pa = ipa_gsi_ring_pa + IPA_GSI_CMD_PYLD_OFF;

	if (pyld_len == 0 || pyld_len > IPA_GSI_CMD_PYLD_CAP) {
		return EINVAL;
	}
	if (img_va != 0 && img_len != 0) {
		ipa_gsi_cache_flush_inv(img_va, img_len);
	}
	memcpy(pyld_va, pyld, pyld_len);
	ipa_gsi_cache_flush_inv((uintptr_t)pyld_va, pyld_len);

	uint8_t *tre_va = ring_va + slot * 16u;
	uint64_t tre_pa = ring_pa + (uint64_t)slot * 16u;
	ipa_hw_encode_imm_tre(tre_va, pyld_pa, opcode);
	ipa_gsi_cache_flush_inv((uintptr_t)tre_va, 16u);

	slot = (slot + 1u) % (IPA_GSI_CMD_RING_LEN / 16u);
	*slot_io = slot;
	annibale_gsi_ch_doorbell(IPA_GSI_CMD_TX_CH, ring_pa + (uint64_t)slot * 16u);

	struct ipa_cmd_wait_ctx wait_ctx = { .expected_tre_pa = tre_pa, .done = false };
	const struct ipa_evt_dispatch cmd_disp = {
		.tx_chid = IPA_GSI_CMD_TX_CH,
		.tx_complete = ipa_cmd_tx_complete,
		.tx_ctx = &wait_ctx,
	};
	for (unsigned i = 0; i < 2000u; i++) {
		(void)ipa_gsi_evt_drain(&ipa_rx_ring, &cmd_disp);
		if (wait_ctx.failed) {
			return EIO;
		}
		if (wait_ctx.done) {
			return 0;
		}
		delay_for_interval(100, NSEC_PER_USEC);
	}
	uint32_t smmu_flt[4] = { 0 };
	ipa_smmu_read_faults(ipa_smmu_ops, ipa_smmu_last_bank, smmu_flt);
	printf("annibale-ipa: APPS_CMD_PROD imm opcode=%u timed out state=%#x ftch=%#x aos=%#x smmu=%#x/%#x/%#x/%#x\n",
	    opcode, ipa_reg_rd(IPA_HW_REG_STATE), ipa_reg_rd(IPA_HW_REG_STATE_FETCHER),
	    ipa_reg_rd(IPA_HW_REG_STATE_GSI_AOS), smmu_flt[0], smmu_flt[1], smmu_flt[2], smmu_flt[3]);
	annibale_gsi_dump_diag(IPA_GSI_CMD_TX_CH, IPA_GSI_WAN_EVT_RING);
	return ETIMEDOUT;
}

/*
 * Sub-stage 15 (IPA_BRINGUP_GSI): initialize IPA 5.5 core registers and local SRAM, configure
 * APPS_CMD_PROD (endpoint 14), and allocate GSI Channel 12 without starting it or ringing any
 * transfer-ring doorbell.
 */
static bool ipa_core_inited;

static int
ipa_data_prep_hw_and_cmd_pipe(unsigned event_ring)
{
	if (!ipa_core_inited) {
		int rc = ipa_hw_init_core_and_sram(&ipa_device_ep_ops, &ipa_sram_cfg);
		if (rc != 0) {
			return rc;
		}
		ipa_core_inited = true;
	}
	ipa_device_ep_ops.wr(IPA_EP_RSRC_GRP(IPA_EP_LAN_RX), 0u);
	struct ipa_ep_cfg cmd_ep = {
		.ep = IPA_EP_CMD_TX,
		.mode = IPA_EP_MODE_DMA,
		.dst_pipe = IPA_EP_LAN_RX,
		.rsrc_grp = 0u,
		.rsrc_grp_valid = true,
		.status_valid = true,
		.status_en = false,
		.enable = true,
	};
	if (ipa_ep_apply(&ipa_device_ep_ops, &cmd_ep) != 0) {
		return EIO;
	}
	if (annibale_gsi_channel_alloc(IPA_GSI_CMD_TX_CH, true, event_ring,
	    ipa_gsi_ring_pa + IPA_GSI_CMD_RING_OFF, IPA_GSI_CMD_RING_LEN) != 0) {
		ipa_ep_hold(&ipa_device_ep_ops, IPA_EP_CMD_TX);
		return EIO;
	}
	return 0;
}

/*
 * Sub-stage 18 (IPA_BRINGUP_IMM): start GSI Channel 12, run the 6 APPS_CMD_PROD immediate
 * commands to populate SRAM header/proc-ctx/routing/filter tables, and tear Channel 12 down.
 */
static int
ipa_data_run_imm_cmds(void)
{
	uint8_t pyld[32];
	uint32_t cmd_slot = 0;
	uint8_t *img_va = (uint8_t *)ipa_gsi_ring_va + IPA_GSI_CMD_IMG_OFF;
	uint64_t img_pa = ipa_gsi_ring_pa + IPA_GSI_CMD_IMG_OFF;
	uint32_t r = ipa_sram_cfg.smem_restr_bytes;

	if (annibale_gsi_channel_start(IPA_GSI_CMD_TX_CH,
	    ipa_gsi_ring_pa + IPA_GSI_CMD_RING_OFF) != 0) {
		return EIO;
	}

	uint16_t hdr_sz = (uint16_t)(IPA_MEM55_MODEM_HDR_SIZE + IPA_MEM55_APPS_HDR_SIZE);
	bzero(img_va, hdr_sz);
	size_t n = ipa_hw_pack_imm_hdr_init_local(pyld, img_pa, hdr_sz,
	    (uint16_t)(r + IPA_MEM55_MODEM_HDR_OFST));
	int rc = ipa_data_exec_imm_cmd(&cmd_slot, IPA_IMM_OP_HDR_INIT_LOCAL,
	    pyld, n, (uintptr_t)img_va, hdr_sz);

	uint16_t pctx_sz = (uint16_t)(IPA_MEM55_MODEM_PROC_CTX_SIZE + IPA_MEM55_APPS_PROC_CTX_SIZE);
	if (rc == 0) {
		bzero(img_va, pctx_sz);
		n = ipa_hw_pack_imm_dma_shared_mem(pyld, img_pa, pctx_sz,
		    (uint16_t)(r + IPA_MEM55_MODEM_PROC_CTX_OFST));
		rc = ipa_data_exec_imm_cmd(&cmd_slot, IPA_IMM_OP_DMA_SHARED_MEM,
		    pyld, n, (uintptr_t)img_va, pctx_sz);
	}
	if (rc == 0) {
		uint32_t rt_sz = ipa_hw_build_empty_rt_img(img_va, IPA_GSI_CMD_IMG_CAP);
		n = ipa_hw_pack_imm_fltrt_init(pyld, img_pa, (uint16_t)rt_sz,
		    (uint16_t)(r + IPA_MEM55_V4_RT_HASH_OFST),
		    img_pa, (uint16_t)rt_sz, (uint16_t)(r + IPA_MEM55_V4_RT_NHASH_OFST));
		rc = ipa_data_exec_imm_cmd(&cmd_slot, IPA_IMM_OP_IP_V4_ROUTING_INIT,
		    pyld, n, (uintptr_t)img_va, rt_sz);
	}
	if (rc == 0) {
		uint32_t rt_sz = ipa_hw_build_empty_rt_img(img_va, IPA_GSI_CMD_IMG_CAP);
		n = ipa_hw_pack_imm_fltrt_init(pyld, img_pa, (uint16_t)rt_sz,
		    (uint16_t)(r + IPA_MEM55_V6_RT_HASH_OFST),
		    img_pa, (uint16_t)rt_sz, (uint16_t)(r + IPA_MEM55_V6_RT_NHASH_OFST));
		rc = ipa_data_exec_imm_cmd(&cmd_slot, IPA_IMM_OP_IP_V6_ROUTING_INIT,
		    pyld, n, (uintptr_t)img_va, rt_sz);
	}
	if (rc == 0) {
		uint32_t flt_sz = ipa_hw_build_empty_flt_img(img_va, IPA_GSI_CMD_IMG_CAP);
		n = ipa_hw_pack_imm_fltrt_init(pyld, img_pa, (uint16_t)flt_sz,
		    (uint16_t)(r + IPA_MEM55_V4_FLT_HASH_OFST),
		    img_pa, (uint16_t)flt_sz, (uint16_t)(r + IPA_MEM55_V4_FLT_NHASH_OFST));
		rc = ipa_data_exec_imm_cmd(&cmd_slot, IPA_IMM_OP_IP_V4_FILTER_INIT,
		    pyld, n, (uintptr_t)img_va, flt_sz);
	}
	if (rc == 0) {
		uint32_t flt_sz = ipa_hw_build_empty_flt_img(img_va, IPA_GSI_CMD_IMG_CAP);
		n = ipa_hw_pack_imm_fltrt_init(pyld, img_pa, (uint16_t)flt_sz,
		    (uint16_t)(r + IPA_MEM55_V6_FLT_HASH_OFST),
		    img_pa, (uint16_t)flt_sz, (uint16_t)(r + IPA_MEM55_V6_FLT_NHASH_OFST));
		rc = ipa_data_exec_imm_cmd(&cmd_slot, IPA_IMM_OP_IP_V6_FILTER_INIT,
		    pyld, n, (uintptr_t)img_va, flt_sz);
	}

	int td_rc = annibale_gsi_channel_teardown(IPA_GSI_CMD_TX_CH);
	ipa_ep_hold(&ipa_device_ep_ops, IPA_EP_CMD_TX);
	if (rc == 0 && td_rc != 0) {
		rc = td_rc;
	}
	return rc;
}

static int
ipa_data_gsi_prep(void)
{
	ppnum_t max_pnum_4g = (ppnum_t)(0xffffffffULL >> PAGE_SHIFT);
	vm_offset_t va = 0;
	uint64_t pa = 0, low = 0, mb = 0;
	bool from_lowdma = false;

	printf("annibale-ipa: step GSI prep starting\n");
	if (ipa_gsi_vbase == 0) {
		ipa_gsi_vbase = ml_io_map_unmappable((vm_offset_t)IPA_GSI_PHYS,
		    (vm_size_t)IPA_GSI_REG_SIZE, VM_WIMG_IO);
		if (ipa_gsi_vbase == 0) {
			return EIO;
		}
	}
	if (ipa_gsi_ring_va == 0) {
		if (PE_parse_boot_argn("lowdma", &low, sizeof(low)) &&
		    PE_parse_boot_argn("lowdma_mb", &mb, sizeof(mb)) &&
		    ipa_gsi_lowdma_pick(low, mb, &pa)) {
			/* Keep Write-Back Cacheable (VM_WIMG_DEFAULT) so bzero/dc zva does not Alignment-Fault. */
			va = ml_io_map_unmappable((vm_offset_t)pa, IPA_GSI_RING_MEM_SIZE, VM_WIMG_DEFAULT);
			from_lowdma = va != 0;
		}
		if (va == 0) {
			if (kmem_alloc_contig(kernel_map, &va, IPA_GSI_RING_MEM_SIZE, PAGE_MASK, max_pnum_4g,
			    0, KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
				return EIO;
			}
			pa = kvtophys(va);
		}
		if (pa == 0 || !ipa_gsi_ring_valid(pa, IPA_GSI_XFER_RING_LEN)) {
			if (from_lowdma) {
				ml_io_unmap(va, IPA_GSI_RING_MEM_SIZE);
			} else {
				kmem_free(kernel_map, va, IPA_GSI_RING_MEM_SIZE);
			}
			return EIO;
		}
		ipa_gsi_ring_va = va;
		ipa_gsi_ring_pa = pa;
		ipa_gsi_ring_from_lowdma = from_lowdma;
	}
	bzero((void *)ipa_gsi_ring_va, IPA_GSI_RING_MEM_SIZE);
	ipa_gsi_cache_flush_inv((uintptr_t)ipa_gsi_ring_va, IPA_GSI_RING_MEM_SIZE);

	__atomic_store_n(&ipa_gsi_dma_active, true, __ATOMIC_RELEASE);
	if (annibale_gsi_evt_ring_alloc(IPA_GSI_WAN_EVT_RING,
	    ipa_gsi_ring_pa + IPA_GSI_EVT_RING_OFF, IPA_GSI_EVT_RING_LEN) != 0) {
		goto fail;
	}
	if (ipa_wan_rx_init(&ipa_wan_rx, IPA_WAN_RX_STATUS_55_QMAP, ipa_wan_rx_frame,
	    sizeof(ipa_wan_rx_frame), IPA_DPM_WAN_RX_EP, 36u) != 0) {
		goto fail;
	}
	ipa_rx_ring = (struct ipa_rx_ring){
		.evt_va = (uint8_t *)ipa_gsi_ring_va + IPA_GSI_EVT_RING_OFF,
		.evt_pa = ipa_gsi_ring_pa + IPA_GSI_EVT_RING_OFF,
		.evt_len = IPA_GSI_EVT_RING_LEN, .evt_id = IPA_GSI_WAN_EVT_RING,
		.xfer_va = (uint8_t *)ipa_gsi_ring_va + IPA_GSI_RX_RING_OFF,
		.xfer_pa = ipa_gsi_ring_pa + IPA_GSI_RX_RING_OFF,
		.xfer_len = IPA_GSI_XFER_RING_LEN, .ch_id = IPA_GSI_WAN_RX_CH,
		.pool_va = (uint8_t *)ipa_gsi_ring_va + IPA_GSI_RX_POOL_OFF,
		.pool_pa = ipa_gsi_ring_pa + IPA_GSI_RX_POOL_OFF,
		.buf_stride = IPA_RX_BUF_STRIDE, .buf_cap = IPA_RX_BUF_CAP,
		.buf_count = IPA_RX_BUF_COUNT,
		.slot_buf = ipa_rx_slot_buf, .buf_busy = ipa_rx_buf_busy,
		.on_rx_error = ipa_data_rx_err,
	};
	if (ipa_rx_ring_reset(&ipa_rx_ring) != 0) {
		goto fail;
	}
	if (ipa_reg_vbase != 0) {
		int hw_rc = ipa_data_prep_hw_and_cmd_pipe(IPA_GSI_WAN_EVT_RING);
		if (hw_rc != 0) {
			printf("annibale-ipa: IPA 5.5 core/cmd prep failed rc=%d\n", hw_rc);
			goto fail;
		}
	}
	printf("annibale-ipa: step GSI prep ok (%s ring_pa=%#llx)\n",
	    ipa_gsi_ring_from_lowdma ? "lowdma" : "kmem", (unsigned long long)ipa_gsi_ring_pa);
	return 0;

fail:
	(void)ipa_data_gsi_teardown(false, false);
	return EIO;
}

static int
ipa_data_gsi_imm_setup(void)
{
	printf("annibale-ipa: step GSI imm+wan starting\n");
	if (ipa_reg_vbase != 0) {
		int hw_rc = ipa_data_run_imm_cmds();
		if (hw_rc != 0) {
			printf("annibale-ipa: IPA 5.5 table imm init failed rc=%d\n", hw_rc);
			goto fail;
		}
		ipa_per_stats_smem_pa = ipa_data_init_q6_smem();
		printf("annibale-ipa: IPA 5.5 SRAM tables initialized, Q6 SMEM stats_pa=%#x\n",
		    ipa_per_stats_smem_pa);
	}
	if (annibale_ipa_q6_halt_enabled() && ipa_lan_start() != 0) {
		printf("annibale-ipa: LAN/CMD setup failed\n");
		goto fail;
	}
	if (annibale_gsi_channel_alloc(IPA_GSI_WAN_TX_CH, true, IPA_GSI_WAN_EVT_RING,
	    ipa_gsi_ring_pa + IPA_GSI_TX_RING_OFF, IPA_GSI_XFER_RING_LEN) != 0 ||
	    annibale_gsi_channel_alloc(IPA_GSI_WAN_RX_CH, false, IPA_GSI_WAN_EVT_RING,
	    ipa_gsi_ring_pa + IPA_GSI_RX_RING_OFF, IPA_GSI_XFER_RING_LEN) != 0 ||
	    annibale_gsi_channel_start(IPA_GSI_WAN_TX_CH,
	    ipa_gsi_ring_pa + IPA_GSI_TX_RING_OFF) != 0 ||
	    annibale_gsi_channel_start(IPA_GSI_WAN_RX_CH,
	    ipa_gsi_ring_pa + IPA_GSI_RX_RING_OFF) != 0) {
		goto fail;
	}
	(void)ipa_rx_post_initial(&ipa_rx_ring);
	ipa_tx_ring = (struct ipa_tx_ring){
		.xfer_va = (uint8_t *)ipa_gsi_ring_va + IPA_GSI_TX_RING_OFF,
		.xfer_pa = ipa_gsi_ring_pa + IPA_GSI_TX_RING_OFF,
		.xfer_len = IPA_GSI_XFER_RING_LEN, .ch_id = IPA_GSI_WAN_TX_CH,
		.pool_va = (uint8_t *)ipa_gsi_ring_va + IPA_GSI_TX_POOL_OFF,
		.pool_pa = ipa_gsi_ring_pa + IPA_GSI_TX_POOL_OFF,
		.buf_stride = IPA_TX_BUF_STRIDE, .buf_cap = IPA_TX_BUF_CAP,
		.buf_count = IPA_TX_BUF_COUNT,
		.slot_buf = ipa_tx_slot_buf, .buf_busy = ipa_tx_buf_busy,
	};
	if (ipa_tx_ring_reset(&ipa_tx_ring) != 0) {
		goto fail;
	}
	printf("annibale-ipa: step GSI imm+wan ok (stats_pa=%#x)\n", ipa_per_stats_smem_pa);
	return 0;

fail:
	(void)ipa_data_gsi_teardown(false, false);
	return EIO;
}

static void
ipa_service_observe(void *context, bool arrived, uint32_t service, uint32_t svc_version,
    uint32_t instance, uint32_t node, uint32_t port)
{
	(void)context;
	if (node == 0) {
		printf("annibale-ipa: MPSS service=%#x version=%u instance=%u port=%u %s\n",
		    service, svc_version, instance, port, arrived ? "online" : "offline");
	}
}

/* Local QRTR lookups replay existing announcements without sending a request to MPSS. */
static void
ipa_observe_services(void)
{
	static const uint32_t services[] = { 0x31, QMI_SVC_DPM, 0x1a, 0x01 };

	ipa_diag_opened = true;
	ipa_diag_port = annibale_qrtr.open(NULL, ipa_service_observe, NULL);
	for (unsigned i = 0; i < sizeof(services) / sizeof(services[0]); i++) {
		if (!ipa_diag_port || annibale_qrtr.lookup(ipa_diag_port, services[i], 0, 0) != 0) {
			printf("annibale-ipa: service observation incomplete at %#x\n", services[i]);
			return;
		}
	}
	annibale_qrtr_fresh();
}

#endif /* _ANNIBALE_IPA_SMEM_CMD_INC_ */
