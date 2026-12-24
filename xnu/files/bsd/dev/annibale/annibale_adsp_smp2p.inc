/*
 * The SMP2P entries shared with the ADSP and the SoCCP: "master-kernel" ours, "slave-kernel" theirs. Included by
 * annibale_adsp.c.
 */

static void smp2p_open(uint16_t host, uint32_t item, uint32_t client)
{
	lck_mtx_lock(&annibale_smem_alloc_lock);
	uint32_t at = smem_alloc_item_of(host, item, sizeof(struct smp2p_item));
	lck_mtx_unlock(&annibale_smem_alloc_lock);
	if (at == 0) return;
	struct smp2p_item ours;
	if (!smem_peek(at, &ours, sizeof(ours)) || ours.magic != SMP2P_MAGIC) {
		smem_poke(at + 0, SMP2P_MAGIC);
		smem_poke(at + 4, SMP2P_VERSION);
		smem_poke(at + 8, (uint32_t)SMEM_US | ((uint32_t)host << 16));
		smem_poke(at + 12, 16u | (1u << 16));
		smem_poke(at + 16, SMP2P_SSR_ACK);
		char name[16] = "master-kernel";
		for (unsigned w = 0; w < 4; w++) {
			uint32_t nw = 0;
			memcpy(&nw, name + 4 * w, 4);
			smem_poke(at + 20 + 4 * w, nw);
		}
		smem_poke(at + 36, 0);
		__builtin_arm_dmb(0xf);
		ipcc_ring(client, IPCC_SIGNAL_SMP2P);
	}
}

static void smp2p_init_ours(void)
{
	smp2p_our_val = 0;
	smp2p_open(SMEM_ADSP, ITEM_SMP2P_OURS, IPCC_CLIENT_LPASS);
}

/* Has the ADSP raised this bit of its "slave-kernel" entry? A restart is acknowledged on the way. */
static bool smp2p_adsp_has(uint32_t bit)
{
	uint32_t sz = 0, at = smem_item(ITEM_SMP2P_THEIRS, &sz);
	struct smp2p_item item;
	if (at == 0 || sz < sizeof(item) || !smem_peek(at, &item, sizeof(item)) || item.magic != SMP2P_MAGIC) {
		return false;
	}
	for (unsigned i = 0; i < item.valid && i < 16; i++) {
		if (strncmp(item.entry[i].name, "slave-kernel", 16) == 0) {
			uint32_t val = item.entry[i].value;
			if (((val ^ smp2p_our_val) & SSR_ACK) != 0) {
				smp2p_our_val ^= SSR_ACK;
				uint32_t our_sz = 0, our_at = smem_item(ITEM_SMP2P_OURS, &our_sz);
				if (our_at != 0) {
					smem_poke(our_at + 36, smp2p_our_val);
					__builtin_arm_dmb(0xf);
					ipcc_ring(IPCC_CLIENT_LPASS, IPCC_SIGNAL_SMP2P);
				}
			}
			return (val & bit) != 0;
		}
	}
	return false;
}
