/* IPA 5.5 APPS_LAN_CONS (EP 17) and APPS_CMD_PROD share EE0 event ring 1.
 * The modem worker owns both cursors under ipa_bringup_lock. The IRQ only wakes it.
 * This tail of the 128 KiB arena is disjoint from the WAN rings, pools and command images. */
#define IPA_LAN_RING_OFF       0x18400u
#define IPA_LAN_RING_LEN       0x00400u
#define IPA_LAN_EVENT_OFF      0x19000u
#define IPA_LAN_POOL_OFF       0x1a000u
#define IPA_LAN_BUF_SIZE       8192u    /* IPA_GENERIC_RX_BUFF_BASE_SZ */
#define IPA_LAN_BUF_COUNT      3u
#define IPA_LAN_STATUS_SIZE    32u      /* ipa_gen_pkt_status_hw_v5_5 */
#define IPA_LAN_TAG_VALID      (1u << 4)
#define IPA_LAN_COOKIE         0x57831603ULL    /* ipa_i.h IPA_COOKIE */

_Static_assert(IPA_GSI_TX_POOL_OFF + IPA_TX_BUF_COUNT * IPA_TX_BUF_STRIDE <= IPA_LAN_RING_OFF, "TX overlaps LAN");
_Static_assert(IPA_LAN_RING_OFF + IPA_LAN_RING_LEN <= IPA_LAN_EVENT_OFF, "LAN overlaps event ring");
_Static_assert(IPA_LAN_EVENT_OFF + IPA_GSI_EVT_RING_LEN <= IPA_LAN_POOL_OFF, "event ring overlaps LAN pool");
_Static_assert(IPA_LAN_POOL_OFF + IPA_LAN_BUF_COUNT * IPA_LAN_BUF_SIZE <= IPA_GSI_RING_MEM_SIZE, "LAN exceeds arena");
_Static_assert(IPA_GSI_LAN_EVT_RING != IPA_GSI_WAN_EVT_RING && IPA_GSI_LAN_EVT_RING < IPA_GSI_MHI_EV_START,
    "LAN needs a separate AP event ring");

static struct ipa_rx_ring ipa_lan_ring;
static uint16_t ipa_lan_slots[IPA_LAN_RING_LEN / IPA_RX_ELEM];
static bool ipa_lan_busy[IPA_LAN_BUF_COUNT];
static uint64_t ipa_tag_sequence;
static struct {
	uint8_t header[IPA_LAN_STATUS_SIZE];
	unsigned header_bytes, remaining;
	uint64_t expected, payload;
	bool reading_tag, matched;
} ipa_lan_rx;

/* A status or its padded packet may span buffers. The dummy packet echoes a sequence
 * chosen by this driver. No data received from IPA is ever used as an address. */
static int
ipa_lan_feed(const uint8_t *data, size_t len)
{
	while (len != 0) {
		if (ipa_lan_rx.remaining != 0) {
			size_t n = len < ipa_lan_rx.remaining ? len : ipa_lan_rx.remaining;
			if (ipa_lan_rx.reading_tag) {
				memcpy((uint8_t *)&ipa_lan_rx.payload + sizeof(uint64_t) - ipa_lan_rx.remaining, data, n);
			}
			ipa_lan_rx.remaining -= (unsigned)n;
			data += n;
			len -= n;
			if (ipa_lan_rx.remaining == 0 && ipa_lan_rx.reading_tag && ipa_lan_rx.expected != 0 &&
			    ipa_lan_rx.payload == ipa_lan_rx.expected) {
				ipa_lan_rx.matched = true;
			}
			continue;
		}
		size_t n = IPA_LAN_STATUS_SIZE - ipa_lan_rx.header_bytes;
		if (n > len) {
			n = len;
		}
		uint8_t *h = ipa_lan_rx.header;
		memcpy(h + ipa_lan_rx.header_bytes, data, n);
		ipa_lan_rx.header_bytes += (unsigned)n;
		data += n;
		len -= n;
		if (ipa_lan_rx.header_bytes != IPA_LAN_STATUS_SIZE) {
			continue;
		}
		ipa_lan_rx.header_bytes = 0;
		if ((h[0] != 1u && h[0] != 4u && h[0] != 8u && h[0] != 0x40u) || h[30] != IPA_EP_LAN_RX) {
			continue;
		}
		unsigned bytes = (unsigned)h[4] | ((unsigned)h[5] << 8);
		uint64_t word2;
		memcpy(&word2, h + 16, sizeof(word2));
		ipa_lan_rx.reading_tag = ipa_lan_rx.expected != 0 && h[0] == 1u && h[1] == 0 &&
		    (h[2] & IPA_LAN_TAG_VALID) != 0 && h[6] == IPA_EP_CMD_TX && bytes == sizeof(uint64_t) &&
		    ((word2 >> 16) & 0xfffffffffULL) == IPA_LAN_COOKIE;
		ipa_lan_rx.remaining = (bytes + 3u) & ~3u;
	}
	return 0;
}

static void
ipa_lan_error(void *ctx, uint8_t code, uint16_t len)
{
	(void)ctx; (void)code; (void)len;
	ipa_lan_rx.header_bytes = ipa_lan_rx.remaining = 0;
	ipa_lan_rx.reading_tag = false;
}

static int
ipa_lan_start(void)
{
	int rc = ipa_gsi_lan_preflight(ipa_gsi_hw_info);
	if (rc != 0) {
		printf("annibale-ipa: LAN EE0 preflight ch14/event1 rc=%d\n", rc);
		return rc;
	}
	/* All EE0 allocations run under ipa_bringup_lock. From this point a failed
	 * setup follows the same stop path as an active channel. */
	ipa_lan_owned = true;
	bzero(&ipa_lan_rx, sizeof(ipa_lan_rx));
	ipa_lan_ring = (struct ipa_rx_ring){
		.evt_va = (uint8_t *)ipa_gsi_ring_va + IPA_LAN_EVENT_OFF,
		.evt_pa = ipa_gsi_ring_pa + IPA_LAN_EVENT_OFF,
		.evt_len = IPA_GSI_EVT_RING_LEN, .evt_id = IPA_GSI_LAN_EVT_RING,
		.xfer_va = (uint8_t *)ipa_gsi_ring_va + IPA_LAN_RING_OFF,
		.xfer_pa = ipa_gsi_ring_pa + IPA_LAN_RING_OFF,
		.xfer_len = IPA_LAN_RING_LEN, .ch_id = IPA_GSI_LAN_RX_CH,
		.pool_va = (uint8_t *)ipa_gsi_ring_va + IPA_LAN_POOL_OFF,
		.pool_pa = ipa_gsi_ring_pa + IPA_LAN_POOL_OFF,
		.buf_stride = IPA_LAN_BUF_SIZE, .buf_cap = IPA_LAN_BUF_SIZE, .buf_count = IPA_LAN_BUF_COUNT,
		.slot_buf = ipa_lan_slots, .buf_busy = ipa_lan_busy, .on_rx_error = ipa_lan_error,
	};
	/* ipa_setup_sys_pipe() + ipa3_assign_policy(): 6 KiB, 500 us at 100 us per pulse. */
	const struct ipa_ep_cfg lan = {
		.ep = IPA_EP_LAN_RX, .hdr = { .hdr_len = 2u },
		.hdr_ext = { .len_or_pad_valid = true, .pad_to_alignment = 2u },
		.aggr = { .aggr_en = IPA_EP_AGGR_ENABLE, .aggr_type = IPA_EP_AGGR_TYPE_GENERIC,
		          .byte_limit = 6u, .time_limit = 5u },
		.cfg_valid = true, .rsrc_grp_valid = true, .rsrc_grp = 0u,
		.holb_valid = true, .status_valid = true, .status_en = true,
	};
	/* The boot commands retired on ring 0. Rebind ch12 to ring 1 while EP17 is held. */
	if (ipa_rx_ring_reset(&ipa_lan_ring) != 0 ||
	    annibale_gsi_evt_ring_alloc(IPA_GSI_LAN_EVT_RING, ipa_lan_ring.evt_pa, ipa_lan_ring.evt_len) != 0 ||
	    ipa_ep_apply(&ipa_device_ep_ops, &lan) != 0 ||
	    ipa_data_prep_hw_and_cmd_pipe(IPA_GSI_LAN_EVT_RING) != 0 ||
	    annibale_gsi_channel_alloc(IPA_GSI_LAN_RX_CH, false, IPA_GSI_LAN_EVT_RING,
	    ipa_lan_ring.xfer_pa, ipa_lan_ring.xfer_len) != 0 ||
	    annibale_gsi_channel_start(IPA_GSI_LAN_RX_CH, ipa_lan_ring.xfer_pa) != 0 ||
	    ipa_rx_post_initial(&ipa_lan_ring) != IPA_LAN_BUF_COUNT) {
		return EIO;
	}
	ipa_device_ep_ops.wr(IPA_EP_CTRL(IPA_EP_LAN_RX), 0u);
	if (annibale_gsi_channel_start(IPA_GSI_CMD_TX_CH, ipa_gsi_ring_pa + IPA_GSI_CMD_RING_OFF) != 0) {
		return EIO;
	}
	printf("annibale-ipa: LAN EP17 ch14 + CMD ch12 ready on EE0 event 1\n");
	return 0;
}

/* The command channel also owns event 1 until teardown confirms that it stopped. */
static int
ipa_lan_stop(int cmd_rc)
{
	if (!ipa_lan_owned) {
		return 0;
	}
	ipa_ep_holb_drop(&ipa_device_ep_ops, IPA_EP_LAN_RX);
	ipa_ep_hold(&ipa_device_ep_ops, IPA_EP_LAN_RX);
	int rc = annibale_gsi_channel_teardown(IPA_GSI_LAN_RX_CH);
	if (rc != 0 || cmd_rc != 0 || annibale_gsi_evt_ring_teardown(IPA_GSI_LAN_EVT_RING) != 0) {
		return EBUSY;
	}
	ipa_lan_owned = false;
	ipa_lan_ring = (struct ipa_rx_ring){ 0 };
	return 0;
}
