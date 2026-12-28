/* K90 ipam.ko ipa3_q6_pre_shutdown_cleanup (0x4960). The CMD pipe is exclusive
 * to the worker. Each batch uses one EOT and retires before its slots are reused. */
#define IPA_Q6_OP_REG_WRITE           12u
#define IPA_Q6_OP_PACKET_INIT         16u
#define IPA_Q6_OP_TAG_STATUS          20u
#define IPA_Q6_OP_FULL_CLEAR          (2u << 9)
#define IPA_Q6_CACHE_FLUSH            0x404u
#define IPA_Q6_AGGR_FORCE_CLOSE       0x6b0u    /* word 0 covers pipes 0..31 */
#define IPA_Q6_CMD_SLOTS              (IPA_GSI_CMD_RING_LEN / 16u)
#define IPA_Q6_TAG_TIMEOUT_MS         4000u     /* CLEANUP_TAG_PROCESS_TIMEOUT = 1000 jiffies, HZ=250 */

_Static_assert(IPA_Q6_CMD_SLOTS * 16u <= IPA_GSI_CMD_PYLD_CAP, "one 16-byte payload per command");
_Static_assert(IPA_Q6_CMD_SLOTS > 1u + IPA_MEM55_EP_FLT_NUM, "filter commands must fit before wrap");
_Static_assert(IPA_Q6_CMD_SLOTS > 11u, "exception-path batch must fit before wrap");

/* ipa3_ep_mapping[22], IPA_CLIENT_IS_Q6_PROD in client order. */
#define IPA_Q6_PROD_COUNT               4u
static const struct { uint8_t ep, channel; } ipa_q6_prod[IPA_Q6_PROD_COUNT] = {
	{ 12u, 0u }, { 13u, 1u }, { 15u, 2u }, { 5u, 8u },
};

struct ipa_q6_batch {
	unsigned next;
	uint64_t last_pa;
};

/* All but the last element have CHAIN, and the single final EOT carries the completion. */
static void
ipa_q6_append(struct ipa_q6_batch *batch, uint16_t op, uint64_t lo, uint64_t hi)
{
	unsigned off = batch->next * 16u;
	uint8_t *payload = (uint8_t *)ipa_gsi_ring_va + IPA_GSI_CMD_PYLD_OFF + off;
	uint8_t *tre = (uint8_t *)ipa_gsi_ring_va + IPA_GSI_CMD_RING_OFF + off;
	memcpy(payload, &lo, 8u);
	memcpy(payload + 8, &hi, 8u);
	ipa_hw_encode_imm_tre(tre, ipa_gsi_ring_pa + IPA_GSI_CMD_PYLD_OFF + off, op);
	tre[12] = 1u;
	tre[13] = 0u;
	batch->last_pa = ipa_gsi_ring_pa + IPA_GSI_CMD_RING_OFF + off;
	batch->next = (batch->next + 1u) % IPA_Q6_CMD_SLOTS;
}

static void
ipa_q6_reg_write(struct ipa_q6_batch *batch, uint16_t reg, uint32_t value, uint32_t mask)
{
	ipa_q6_append(batch, IPA_Q6_OP_REG_WRITE, ((uint64_t)value << 32) | ((uint64_t)reg << 16), mask);
}

static void
ipa_q6_close_coal(struct ipa_q6_batch *batch)
{
	ipa_q6_reg_write(batch, IPA_Q6_AGGR_FORCE_CLOSE, 1u << IPA_EP_WAN_COAL_RX, UINT32_MAX);
}

static int
ipa_q6_submit(struct ipa_q6_batch *batch, uint64_t tag)
{
	uint8_t *last = (uint8_t *)ipa_gsi_ring_va + (batch->last_pa - ipa_gsi_ring_pa);
	uint16_t flags = IPA_GSI_TRE_FLAGS_IMM;
	memcpy(last + 12, &flags, sizeof(flags));
	if (tag != 0) {
		last[14] = IPA_GSI_RE_XFER;
	}
	ipa_gsi_cache_flush_inv(ipa_gsi_ring_va + IPA_GSI_CMD_PYLD_OFF, IPA_GSI_CMD_PYLD_CAP);
	ipa_gsi_cache_flush_inv(ipa_gsi_ring_va + IPA_GSI_CMD_RING_OFF, IPA_GSI_CMD_RING_LEN);
	struct ipa_cmd_wait_ctx wait = { .expected_tre_pa = batch->last_pa };
	const struct ipa_evt_dispatch dispatch = { IPA_GSI_CMD_TX_CH, ipa_cmd_tx_complete, &wait };
	ipa_lan_rx.expected = tag;
	ipa_lan_rx.matched = false;
	uint64_t errors = ipa_lan_ring.err_reclaimed;
	annibale_gsi_ch_doorbell(IPA_GSI_CMD_TX_CH, ipa_gsi_ring_pa + IPA_GSI_CMD_RING_OFF + batch->next * 16u);
	int rc = -ETIMEDOUT;
	for (unsigned ms = 0; ms < IPA_Q6_TAG_TIMEOUT_MS; ms++) {
		(void)ipa_gsi_evt_poll(&ipa_lan_ring, ipa_lan_feed, &dispatch);
		if (wait.failed || errors != ipa_lan_ring.err_reclaimed) {
			rc = -EIO;
			break;
		}
		if (wait.done && (tag == 0 || ipa_lan_rx.matched)) {
			rc = 0;
			break;
		}
		ipa_q6_sleep_ms(1u);
	}
	ipa_lan_rx.expected = 0;
	if (rc != 0) {
		printf("annibale-ipa: Q6 CMD failed rc=%d slot=%u tx=%d tag=%d/%d\n",
		    rc, batch->next, wait.done, ipa_lan_rx.matched, tag != 0);
	}
	return rc;
}

static void
ipa_q6_empty_table(struct ipa_q6_batch *batch, unsigned offset, unsigned entries)
{
	uint64_t local = ipa_sram_cfg.smem_restr_bytes + offset;
	ipa_q6_append(batch, IPA_IMM_OP_DMA_SHARED_MEM, (local << 32) | ((uint64_t)entries * 8u << 16),
	    ipa_gsi_ring_pa + IPA_GSI_CMD_IMG_OFF);
}

static int
ipa_q6_clean_tables(void)
{
	static const uint16_t flt[] = { IPA_MEM55_V4_FLT_HASH_OFST, IPA_MEM55_V6_FLT_HASH_OFST,
		IPA_MEM55_V4_FLT_NHASH_OFST, IPA_MEM55_V6_FLT_NHASH_OFST };
	static const uint16_t rt[] = { IPA_MEM55_V4_RT_HASH_OFST, IPA_MEM55_V6_RT_HASH_OFST,
		IPA_MEM55_V4_RT_NHASH_OFST, IPA_MEM55_V6_RT_NHASH_OFST };
	struct ipa_q6_batch batch = { 0 };
	uint8_t *img = (uint8_t *)ipa_gsi_ring_va + IPA_GSI_CMD_IMG_OFF;
	if (ipa_sram_cfg.smem_restr_bytes > 0x10000u - IPA_MEM55_END_OFST ||
	    ipa_sram_cfg.smem_sz < IPA_MEM55_END_OFST) {
		return -EINVAL;
	}
	uint32_t bytes = ipa_hw_build_empty_rt_img(img, IPA_GSI_CMD_IMG_CAP);
	if (bytes == 0) {
		return -ENOSPC;
	}
	ipa_gsi_cache_flush_inv((uintptr_t)img, bytes);
	for (unsigned i = 0; i < sizeof(flt) / sizeof(flt[0]); i++) {
		ipa_q6_close_coal(&batch);
		/* Filter headers are packed by endpoint rank after the bitmap. Preserve
		 * the AP-configured WAN pipe, as ipa3_q6_clean_q6_flt_tbls does. */
		unsigned at = flt[i] + 8u;
		for (unsigned ep = 0; ep < IPA_EP_CONS_MIN; ep++) {
			if ((IPA_MEM55_EP_FLT_BITMAP & (1u << ep)) == 0) {
				continue;
			}
			if (ep != IPA_EP_WAN_TX) {
				ipa_q6_empty_table(&batch, at, 1u);
			}
			at += 8u;
		}
		int rc = ipa_q6_submit(&batch, 0);
		if (rc != 0) {
			return rc;
		}
	}
	for (unsigned i = 0; i < sizeof(rt) / sizeof(rt[0]); i++) {
		ipa_q6_close_coal(&batch);
		ipa_q6_empty_table(&batch, rt[i], IPA_MEM55_MODEM_RT_INDEX_HI + 1u);
		int rc = ipa_q6_submit(&batch, 0);
		if (rc != 0) {
			return rc;
		}
	}
	ipa_q6_close_coal(&batch);
	ipa_q6_reg_write(&batch, IPA_Q6_CACHE_FLUSH, 0x11u, 0x11u);
	int rc = ipa_q6_submit(&batch, 0);
	if (rc != 0) {
		return rc;
	}

	/* ipa3_q6_set_ex_path_to_apps: stop routing statuses to MPSS, including those
	 * of the embedded WAN producer. ipa_data_ep_setup restores WAN after QMI. */
	ipa_q6_close_coal(&batch);
	ipa_q6_reg_write(&batch, IPA_EP_STATUS(IPA_EP_WAN_TX), 0u, UINT32_MAX);
	for (unsigned i = 0; i < IPA_Q6_PROD_COUNT; i++) {
		ipa_q6_reg_write(&batch, IPA_EP_STATUS(ipa_q6_prod[i].ep), 0u, UINT32_MAX);
	}
	/* ipa3_tag_process: close coalescing, full pipeline clear, packet init, tag, payload. */
	ipa_q6_close_coal(&batch);
	ipa_q6_append(&batch, IPA_Q6_OP_REG_WRITE | IPA_Q6_OP_FULL_CLEAR, 0u, 0u);
	ipa_q6_append(&batch, IPA_Q6_OP_PACKET_INIT, IPA_EP_LAN_RX, 0u);
	ipa_q6_append(&batch, IPA_Q6_OP_TAG_STATUS, IPA_LAN_COOKIE << 16, 0u);
	uint64_t token = ++ipa_tag_sequence;
	ipa_q6_append(&batch, sizeof(token), token, 0u);
	rc = ipa_q6_submit(&batch, token);
	if (rc == 0) {
		ipa_q6_sleep_ms(1u); /* IPA_TAG_SLEEP_MIN_USEC after RX completion */
		printf("annibale-ipa: Q6 tables and exceptions cleared, LAN TAG confirmed\n");
	}
	return rc;
}

/* Called with ipa_bringup_lock held after AP TX drains and before tearing down
 * either event ring. A timed-out GP_INT1 has no sequence number: a late reply
 * must never be accepted for another command. */
static int
ipa_q6_shutdown_locked(void)
{
	if (!ipa_lan_owned || !ipa_bringup_state.imm_ready || !ipa_lan_ring.posted ||
	    !__atomic_load_n(&ipa_gsi_dma_active, __ATOMIC_ACQUIRE) || ipa_reg_vbase == 0 || ipa_gsi_vbase == 0) {
		return -ENODEV;
	}
	unsigned enabled = 0;
	int rc = 0;
	for (unsigned i = 0; i < IPA_Q6_PROD_COUNT; i++) {
		uint32_t status;
		rc = ipa_q6_command(ipa_q6_prod[i].channel, IPA_Q6_CMD_ENABLE_FLOW, &status, NULL, NULL);
		if (rc != 0) {
			printf("annibale-ipa: Q6 enable flow ch=%u status=%u rc=%d\n", ipa_q6_prod[i].channel, status, rc);
			if (status == 0) {
				return rc;
			}
			break;
		}
		enabled++;
	}
	ipa_q6_write_holb_locked();
	if (rc == 0) {
		rc = ipa_q6_clean_tables();
	}
	for (unsigned i = 0; i < enabled; i++) {
		uint32_t status;
		int off = ipa_q6_command(ipa_q6_prod[i].channel, IPA_Q6_CMD_DISABLE_FLOW, &status, NULL, NULL);
		if (off != 0) {
			printf("annibale-ipa: Q6 disable flow ch=%u status=%u rc=%d\n", ipa_q6_prod[i].channel, status, off);
			if (status == 0) {
				return off;
			}
			rc = off;
		}
	}
	printf("annibale-ipa: Q6 primary flow ch0/1/2/8 enabled=%u cleanup rc=%d\n", enabled, rc);
	int halt = ipa_q6_halt_all_locked();
	return rc != 0 ? rc : halt;
}
