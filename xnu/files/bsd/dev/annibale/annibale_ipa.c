/*
 * SM8750 (annibale) IPA v5.5 cellular data path and iOS pdp_ip0..3 network interfaces.
 *
 * Registers pdp_ip0..3 (IFT_CELLULAR), frames QMAP packets per mux_id and provides local L2 resolution.
 * The shared PAS staging code uses the active IPA node's ipa_gsi_region for ipa_fws.
 */
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <net/bpf.h>
#include <net/ethernet.h>
#include <net/if.h>
#include <net/if_ether.h>
#include <net/if_media.h>
#include <net/if_types.h>
#include <net/kpi_interface.h>
#include <net/kpi_protocol.h>
#include <netinet/in.h>
#include <netinet/in_var.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/kern_event.h>
#include <sys/kpi_mbuf.h>
#include <sys/proc.h>
#include <sys/annibale_input.h>
#include <sys/annibale_qrtr.h>
#include <sys/annibale_rest.h>
#include <sys/annibale_rpmh.h>
#include <sys/sockio.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <sys/systm.h>
#include <sys/uio.h>
#include <sys/vnode.h>
#include <sys/vnode_internal.h>
#include <vm/memory_types.h>
#include <vm/vm_kern.h>

extern vm_offset_t ml_io_map_unmappable(vm_offset_t phys_addr, vm_size_t size, unsigned int flags);
extern void ml_io_unmap(vm_offset_t addr, vm_size_t sz);
extern uint64_t kvtophys(vm_offset_t va);
extern const uint8_t *annibale_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);

#ifndef IFT_CELLULAR
#define IFT_CELLULAR            0xff
#endif
/* SM8750 IPA v5.5 hardware & reserved memory regions from annibale.dtb */
#define IPA_WRAPPER_PHYS        0x03e00000ULL
#define IPA_WRAPPER_SIZE        0x00100000ULL
#define IPA_GSI_PHYS            0x03e04000ULL
/* qcom,ipa@3e00000 binds ipa_fws and PAS 15 to ipa_gsi_region. */
#define IPA_GSI_MEM_PHYS        0x9b090000ULL
#define IPA_GSI_MEM_SIZE        0x0000a000ULL
#define IPA_PAS_ID              15u

#define IPA_DEFAULT_MTU         1500u
#define IPA_FRAME_MAX           2048u
#define QMAP_HDR_LEN            4u
#define QMAP_V5_CSUM_LEN        4u
#define QMAP_V5_CSUM_TYPE       2u
#define QMAP_NEXT_HEADER        0x40u
#define QMAP_CONTROL            0x80u
#define QMAP_DEFAULT_MUX_ID     1u

struct qmap_hdr {
	uint8_t pad_cd;         /* control bit 7, next-header bit 6, padding in bits 5..0 */
	uint8_t mux_id;         /* PDN mux identifier (default 1) */
	uint16_t pkt_len_be;    /* payload length including padding, big-endian */
} __attribute__((packed));

static LCK_GRP_DECLARE(ipa_lck_grp, "annibale-ipa");
static LCK_MTX_DECLARE(ipa_lock, &ipa_lck_grp);

static ifnet_t ipa_ifp;
static bool ipa_inited;
static bool ipa_link_up;
static uint8_t ipa_mux_id = QMAP_DEFAULT_MUX_ID;

static struct {
	uint64_t tx_pkts, tx_bytes, rx_pkts, rx_bytes, tx_drops, rx_drops;
	uint32_t ipv4_addr, ipv4_gw, ipv4_mask, ipv4_dns1, ipv4_dns2, mtu;
} ipa_state = { .mtu = IPA_DEFAULT_MTU };

#define IPA_PDP_COUNT 4u

struct ipa_pdp_ctx {
	uint8_t mux_id;
	ifnet_t ifp;
	uint32_t mtu;
	uint32_t ipv4_addr, ipv4_gw, ipv4_mask, dns1, dns2;
	bool v4_up, v6_up, link_up, publishing;
};

/*
 * pdp[0] keeps the legacy globals: ipa_ifp, ipa_state and the sysctls describe it, and its mux_id follows
 * annibale_ipa_set_tx_handler() for single-mux callers. Blocked PDPs are dropped in RX/TX through
 * annibale_bb_pdp_is_blocked(), declared at the inject path below.
 */
static struct ipa_pdp_ctx ipa_pdp[IPA_PDP_COUNT];

static int (*ipa_modem_tx_fn)(const uint8_t *qmap_frame, size_t len);
static unsigned ipa_tx_inflight;
static bool ipa_tx_changing;

static bool
ipa_link_ready(void)
{
	return (ipa_state.ipv4_addr != 0 || ipa_pdp[0].v6_up) && ipa_modem_tx_fn != NULL;
}

static struct ipa_pdp_ctx *
ipa_pdp_from_ifp(ifnet_t ifp)
{
	unsigned i;

	if (ifp == NULL) {
		return NULL;
	}
	for (i = 0; i < IPA_PDP_COUNT; i++) {
		if (ipa_pdp[i].ifp == ifp) {
			return &ipa_pdp[i];
		}
	}
	return NULL;
}

static struct ipa_pdp_ctx *
ipa_pdp_from_mux(uint8_t mux_id)
{
	unsigned i;

	for (i = 0; i < IPA_PDP_COUNT; i++) {
		if (ipa_pdp[i].ifp != NULL && ipa_pdp[i].mux_id == mux_id) {
			return &ipa_pdp[i];
		}
	}
	return NULL;
}

static bool
ipa_pdp_ready(const struct ipa_pdp_ctx *ctx)
{
	if (ctx == &ipa_pdp[0]) {
		return ipa_link_ready();
	}
	return (ctx->v4_up || ctx->v6_up) && ipa_modem_tx_fn != NULL;
}

SYSCTL_DECL(_kern_annibale);
static char sysctl_cellular_ipv4[32] = "0.0.0.0";
static char sysctl_cellular_gw[32] = "0.0.0.0";
static char sysctl_cellular_dns[64] = "0.0.0.0";
SYSCTL_STRING(_kern_annibale, OID_AUTO, cellular_ipv4, CTLFLAG_RD | CTLFLAG_LOCKED,
    sysctl_cellular_ipv4, sizeof(sysctl_cellular_ipv4), "Cellular pdp_ip0 IPv4 address");
SYSCTL_STRING(_kern_annibale, OID_AUTO, cellular_gw, CTLFLAG_RD | CTLFLAG_LOCKED,
    sysctl_cellular_gw, sizeof(sysctl_cellular_gw), "Cellular pdp_ip0 IPv4 gateway");
SYSCTL_STRING(_kern_annibale, OID_AUTO, cellular_dns, CTLFLAG_RD | CTLFLAG_LOCKED,
    sysctl_cellular_dns, sizeof(sysctl_cellular_dns), "Cellular pdp_ip0 IPv4 DNS servers");

/* Defined in annibale_ipa_data.inc, included after the PAS staging at the end of this file. */
void annibale_ipa_modem_step(void);
bool annibale_ipa_modem_polls(void);
void annibale_ipa_modem_stop(void);
int annibale_ipa_modem_ssr_stop(void);
bool annibale_ipa_return_safe(void);
bool annibale_ipa_data_ready(void);
int annibale_ipa_set_wan_format(uint8_t ul_hdr_len, uint8_t dl_hdr_len,
    bool ul_deaggr, uint8_t dl_agg_byte_kb, uint8_t dl_agg_pkt_limit);

static void
ipa_format_ip(uint32_t ip, char *buf, size_t cap)
{
	snprintf(buf, cap, "%u.%u.%u.%u",
	    (ip >> 24) & 0xff, (ip >> 16) & 0xff, (ip >> 8) & 0xff, ip & 0xff);
}

static void
ipa_link_event(ifnet_t ifp, uint32_t code)
{
	_Alignas(struct kern_event_msg) char msg[sizeof(struct kern_event_msg) + sizeof(struct net_event_data)] = { 0 };
	struct kern_event_msg *hdr = (struct kern_event_msg *)msg;
	struct net_event_data *ev = (struct net_event_data *)(hdr + 1);

	if (ifp == NULL) {
		return;
	}
	hdr->total_size = sizeof(msg);
	hdr->vendor_code = KEV_VENDOR_APPLE;
	hdr->kev_class = KEV_NETWORK_CLASS;
	hdr->kev_subclass = KEV_DL_SUBCLASS;
	hdr->event_code = code;
	ev->if_family = ifnet_family(ifp);
	ev->if_unit = ifnet_unit(ifp);
	strlcpy(ev->if_name, ifnet_name(ifp), IFNAMSIZ);
	ifnet_event(ifp, hdr);
}

/* Inject an Ethernet-framed packet into the given PDP's BSD receive path. */
extern bool annibale_bb_pdp_is_blocked(uint32_t pdp_idx);
extern void annibale_bb_notify_ipv6_dad(uint8_t mux_id, const uint8_t ipv6[16], uint8_t prefix_len) __attribute__((weak));

static bool
ipa_pdp_is_blocked(const struct ipa_pdp_ctx *ctx)
{
	return ctx != NULL && annibale_bb_pdp_is_blocked((uint32_t)(ctx - ipa_pdp));
}

/* Native IFNET_FAMILY_CELLULAR raw-IP protocol plumbing (PF_INET / PF_INET6, 0-byte L2 header). */
static errno_t
ipa_demux(ifnet_t ifp, mbuf_t data, char *frame_header, protocol_family_t *protocol)
{
	(void)ifp;
	(void)frame_header;
	while (data != NULL && mbuf_len(data) < 1) {
		data = mbuf_next(data);
	}
	if (data == NULL) {
		return ENOENT;
	}
	uint8_t ver = (*(const uint8_t *)mbuf_data(data)) >> 4;
	if (ver == 4u) {
		*protocol = PF_INET;
		return 0;
	}
	if (ver == 6u) {
		*protocol = PF_INET6;
		return 0;
	}
	return EJUSTRETURN;
}

static errno_t
ipa_framer(ifnet_t ifp, mbuf_t *packet, const struct sockaddr *dest,
    IFNET_LLADDR_T dst_laddr, IFNET_FRAME_TYPE_T frame_type,
    u_int32_t *prepend_len, u_int32_t *postpend_len)
{
	(void)ifp;
	(void)packet;
	(void)dest;
	(void)dst_laddr;
	(void)frame_type;
	if (prepend_len != NULL) {
		*prepend_len = 0;
	}
	if (postpend_len != NULL) {
		*postpend_len = 0;
	}
	return 0;
}

static errno_t
ipa_add_proto(ifnet_t ifp, protocol_family_t protocol,
    const struct ifnet_demux_desc *demux_array, u_int32_t demux_count)
{
	(void)ifp;
	(void)demux_array;
	(void)demux_count;
	return (protocol == PF_INET || protocol == PF_INET6) ? 0 : ENOPROTOOPT;
}

static errno_t
ipa_del_proto(ifnet_t ifp, protocol_family_t protocol)
{
	(void)ifp;
	(void)protocol;
	return 0;
}

static errno_t
ipa_proto_input(ifnet_t ifp, protocol_family_t protocol, mbuf_t m, char *frame_header)
{
	(void)ifp;
	(void)frame_header;
	if (proto_input(protocol, m) != 0) {
		mbuf_freem(m);
	}
	return 0;
}

static errno_t
ipa_proto_pre_output(ifnet_t ifp, protocol_family_t protocol, mbuf_t *packet,
    const struct sockaddr *dest, void *route, char *frame_type, char *link_layer_dest)
{
	(void)ifp;
	(void)packet;
	(void)dest;
	(void)route;
	(void)link_layer_dest;
	*(protocol_family_t *)(void *)frame_type = protocol;
	return 0;
}

static errno_t
ipa_attach_proto(ifnet_t ifp, protocol_family_t protocol)
{
	struct ifnet_attach_proto_param proto;

	bzero(&proto, sizeof(proto));
	proto.input = ipa_proto_input;
	proto.pre_output = ipa_proto_pre_output;
	errno_t err = ifnet_attach_protocol(ifp, protocol, &proto);
	return err == EEXIST ? 0 : err;
}

/* Receive a raw IPv4/IPv6 packet from MPSS/IPA and deliver it to the given PDP. */
static void
ipa_rx_ip_to(struct ipa_pdp_ctx *ctx, const uint8_t *ip_pkt, size_t ip_len)
{
	struct ifnet_stat_increment_param stats = { .packets_in = 1, .bytes_in = (uint32_t)ip_len };
	unsigned int chunks = 1;
	mbuf_t packet = NULL;
	uint8_t ver;

	if (ctx == NULL || ctx->ifp == NULL || ip_pkt == NULL || ip_len < 20 || ip_len > IPA_FRAME_MAX) {
		ipa_state.rx_drops++;
		return;
	}
	ver = ip_pkt[0] >> 4;
	if (ver != 4 && ver != 6) {
		ipa_state.rx_drops++;
		return;
	}
	if (mbuf_allocpacket(MBUF_DONTWAIT, ip_len, &chunks, &packet) != 0) {
		ipa_state.rx_drops++;
		return;
	}
	if (mbuf_copyback(packet, 0, ip_len, ip_pkt, MBUF_DONTWAIT) != 0) {
		mbuf_freem(packet);
		ipa_state.rx_drops++;
		return;
	}
	mbuf_pkthdr_setrcvif(packet, ctx->ifp);
	mbuf_pkthdr_setheader(packet, mbuf_data(packet));
	bpf_tap_in(ctx->ifp, DLT_RAW, packet, NULL, 0);
	ipa_state.rx_pkts++;
	ipa_state.rx_bytes += ip_len;
	ifnet_input(ctx->ifp, packet, &stats);
}

void
annibale_ipa_rx_ip(const uint8_t *ip_pkt, size_t ip_len)
{
	ipa_rx_ip_to(&ipa_pdp[0], ip_pkt, ip_len);
}

/* Decapsulate one or more aggregated QMAP frames from MPSS/IPA and pass each IP packet to its PDP by mux_id. */
void
annibale_ipa_rx_qmap(const uint8_t *data, size_t len)
{
	/* Snapshot the mux routing for this batch: a concurrent set_tx_handler must not reroute its tail. */
	struct {
		uint8_t mux_id;
		struct ipa_pdp_ctx *ctx;
	} route[IPA_PDP_COUNT];
	size_t off = 0;
	unsigned i;

	for (i = 0; i < IPA_PDP_COUNT; i++) {
		route[i].mux_id = ipa_pdp[i].mux_id;
		route[i].ctx = ipa_pdp[i].ifp != NULL ? &ipa_pdp[i] : NULL;
	}
	while (len - off >= QMAP_HDR_LEN) {
		const struct qmap_hdr *qh = (const struct qmap_hdr *)(data + off);
		uint16_t pkt_len = (uint16_t)(qh->pkt_len_be >> 8 | qh->pkt_len_be << 8);
		uint8_t pad = qh->pad_cd & 0x3f;
		bool control = (qh->pad_cd & QMAP_CONTROL) != 0;

		off += QMAP_HDR_LEN;
		if ((qh->pad_cd & QMAP_NEXT_HEADER) != 0) {
			/* pkt_len excludes the extension. An unsupported header has no known boundary here. */
			if (control || len - off < QMAP_V5_CSUM_LEN || pkt_len <= pad ||
			    data[off] != (QMAP_V5_CSUM_TYPE << 1)) {
				break;
			}
			off += QMAP_V5_CSUM_LEN; /* Leave checksum verification to BSD. */
		}
		if (pkt_len == 0 || pkt_len > len - off) {
			break;
		}
		if (!control && pkt_len > pad) {
			struct ipa_pdp_ctx *ctx = NULL;

			for (i = 0; i < IPA_PDP_COUNT; i++) {
				if (route[i].ctx != NULL && route[i].mux_id == qh->mux_id) {
					ctx = route[i].ctx;
					break;
				}
			}
			if (ctx != NULL && !ipa_pdp_is_blocked(ctx)) {
				ipa_rx_ip_to(ctx, data + off, pkt_len - pad);
			} else {
				ipa_state.rx_drops++;
			}
		}
		off += pkt_len;
	}
}

/* Encapsulate an outgoing raw IPv4/IPv6 packet into QMAP and transmit via MPSS/IPA. */
static void
ipa_send_mbuf(ifnet_t ifp, mbuf_t packet)
{
	size_t ip_len = mbuf_pkthdr_len(packet);
	uint8_t *buf = NULL;
	uint8_t *ip_ptr;
	size_t pad, qmap_total;
	int (*tx_fn)(const uint8_t *, size_t);
	bool sent = false;
	struct ipa_pdp_ctx *ctx = ipa_pdp_from_ifp(ifp);

	if (ctx == NULL || ip_len < 20u || ip_len > IPA_FRAME_MAX || ipa_pdp_is_blocked(ctx)) {
		ipa_state.tx_drops++;
		ifnet_stat_increment_out(ifp, 0, 0, 1);
		mbuf_freem(packet);
		return;
	}
	bpf_tap_out(ifp, DLT_RAW, packet, NULL, 0);
	buf = kalloc_data(QMAP_HDR_LEN + ip_len + 4, Z_WAITOK);
	if (buf == NULL) {
		ipa_state.tx_drops++;
		mbuf_freem(packet);
		return;
	}
	ip_ptr = buf + QMAP_HDR_LEN;
	if (mbuf_copydata(packet, 0, ip_len, ip_ptr) != 0) {
		kfree_data(buf, QMAP_HDR_LEN + ip_len + 4);
		ipa_state.tx_drops++;
		mbuf_freem(packet);
		return;
	}
	mbuf_freem(packet);

	pad = (4 - (ip_len & 3)) & 3;
	if (pad > 0) {
		bzero(ip_ptr + ip_len, pad);
	}
	qmap_total = QMAP_HDR_LEN + ip_len + pad;
	{
		uint8_t *qmap_pkt = buf;
		uint16_t plen = (uint16_t)(ip_len + pad);
		uint8_t mux = 0;

		qmap_pkt[0] = (uint8_t)(pad & 0x3f);
		qmap_pkt[2] = (uint8_t)(plen >> 8);
		qmap_pkt[3] = (uint8_t)(plen & 0xff);

		lck_mtx_lock(&ipa_lock);
		mux = ctx->mux_id;
		qmap_pkt[1] = mux;
		tx_fn = ipa_pdp_ready(ctx) && (ctx != &ipa_pdp[0] || ipa_link_up) ? ipa_modem_tx_fn : NULL;
		if (tx_fn != NULL) {
			ipa_tx_inflight++;
		}
		lck_mtx_unlock(&ipa_lock);
		if (tx_fn != NULL) {
			sent = tx_fn(qmap_pkt, qmap_total) == 0;
			lck_mtx_lock(&ipa_lock);
			if (--ipa_tx_inflight == 0 && ipa_tx_changing) {
				thread_wakeup((event_t)&ipa_tx_inflight);
			}
			lck_mtx_unlock(&ipa_lock);
			if (sent && annibale_bb_notify_ipv6_dad != NULL && ip_len >= 64u &&
			    (ip_ptr[0] >> 4) == 6u && ip_ptr[6] == 58u && ip_ptr[40] == 135u &&
			    ip_ptr[48] != 0x00u && ip_ptr[48] != 0xffu &&
			    !(ip_ptr[48] == 0xfeu && (ip_ptr[49] & 0xc0u) == 0x80u)) {
				uint8_t src_or = 0;
				for (unsigned i = 8u; i < 24u; i++) {
					src_or |= ip_ptr[i];
				}
				if (src_or == 0) {
					annibale_bb_notify_ipv6_dad(mux, ip_ptr + 48, 64u);
				}
			}
		}
	}
	kfree_data(buf, QMAP_HDR_LEN + ip_len + 4);
	if (sent) {
		ipa_state.tx_pkts++;
		ipa_state.tx_bytes += ip_len;
		ifnet_stat_increment_out(ifp, 1, (uint32_t)ip_len, 0);
	} else {
		ipa_state.tx_drops++;
		ifnet_stat_increment_out(ifp, 0, 0, 1);
	}
}

static void
ipa_start(ifnet_t ifp)
{
	mbuf_t packet = NULL;

	while (ifnet_dequeue(ifp, &packet) == 0 && packet != NULL) {
		ipa_send_mbuf(ifp, packet);
	}
}

/* Caller holds ipa_lock. Complete each notification before publishing another. */
static void
ipa_pdp_publish(struct ipa_pdp_ctx *ctx)
{
	ifnet_t ifp;

	if (ctx == NULL || (ifp = ctx->ifp) == NULL || ctx->publishing) {
		return;
	}
	ctx->publishing = true;
	for (;;) {
		bool ready = ipa_pdp_ready(ctx);
		uint16_t flags = ifnet_flags(ifp);
		uint16_t running = ready && (flags & IFF_UP) != 0 ? IFF_RUNNING : 0;
		if ((flags & IFF_RUNNING) != running) {
			lck_mtx_unlock(&ipa_lock);
			ifnet_set_flags(ifp, running, IFF_RUNNING);
			lck_mtx_lock(&ipa_lock);
			continue;
		}
		if (ctx->link_up == ready) {
			break;
		}
		ctx->link_up = ready;
		if (ctx == &ipa_pdp[0]) {
			ipa_link_up = ready;
		}
		lck_mtx_unlock(&ipa_lock);
		ipa_link_event(ifp, ready ? KEV_DL_LINK_ON : KEV_DL_LINK_OFF);
		lck_mtx_lock(&ipa_lock);
	}
	ctx->publishing = false;
}

static void
ipa_publish_link(void)
{
	ipa_pdp_publish(&ipa_pdp[0]);
}

static errno_t
ipa_ioctl(ifnet_t ifp, u_long command, void *data)
{
	struct ifreq *ifr = data;
	struct ifmediareq *ifmr = data;
	const int media[] = { IFM_ETHER | IFM_AUTO };
	struct ipa_pdp_ctx *ctx = ipa_pdp_from_ifp(ifp);
	user_addr_t list;
	errno_t error = 0;

	switch (command) {
	case SIOCSIFADDR:
	case SIOCSIFFLAGS: {
		if (command == SIOCSIFADDR) {
			ifnet_set_flags(ifp, IFF_UP, IFF_UP);
		}
		lck_mtx_lock(&ipa_lock);
		if (ctx != NULL && ctx != &ipa_pdp[0]) {
			ipa_pdp_publish(ctx);
		} else {
			ipa_publish_link();
		}
		lck_mtx_unlock(&ipa_lock);
		break;
	}
	case SIOCGIFMEDIA32:
	case SIOCGIFMEDIA64:
		list = command == SIOCGIFMEDIA64 ? ((struct ifmediareq64 *)ifmr)->ifmu_ulist :
		    CAST_USER_ADDR_T(((struct ifmediareq32 *)ifmr)->ifmu_ulist);
		ifmr->ifm_active = ifmr->ifm_current = media[0];
		ifmr->ifm_mask = 0;
		lck_mtx_lock(&ipa_lock);
		ifmr->ifm_status = IFM_AVALID | ((ctx != NULL ? ctx->link_up : ipa_link_up) ? IFM_ACTIVE : 0);
		lck_mtx_unlock(&ipa_lock);
		if (list != USER_ADDR_NULL && ifmr->ifm_count > 0) {
			error = copyout(media, list, sizeof(media));
		}
		ifmr->ifm_count = 1;
		break;
	case SIOCGIFDEVMTU:
		ifr->ifr_devmtu.ifdm_current = ifnet_mtu(ifp);
		ifr->ifr_devmtu.ifdm_max = IPA_DEFAULT_MTU;
		ifr->ifr_devmtu.ifdm_min = IF_MINMTU;
		break;
	case SIOCSIFMTU:
		error = (ifr->ifr_mtu > (int)IPA_DEFAULT_MTU || ifr->ifr_mtu < IF_MINMTU) ?
		    EINVAL : ifnet_set_mtu(ifp, ifr->ifr_mtu);
		break;
	case SIOCADDMULTI:
	case SIOCDELMULTI:
	case SIOCSIFCONGESTEDLINK:
		break;
	default:
		error = EOPNOTSUPP;
		break;
	}
	return error;
}

/*
 * Run outside the TX callback from a context that can sleep. The callback borrows the frame only
 * until it returns; an async GSI transport must copy it into DMA storage before returning. Drain
 * in-flight calls before swapping so the old callback never runs against a freed transport.
 */
void
annibale_ipa_set_tx_handler(int (*tx_fn)(const uint8_t *qmap_frame, size_t len), uint8_t mux_id)
{
	lck_mtx_lock(&ipa_lock);
	while (ipa_tx_changing) {
		lck_mtx_sleep(&ipa_lock, LCK_SLEEP_DEFAULT, (event_t)&ipa_tx_changing, THREAD_UNINT);
	}
	ipa_tx_changing = true;
	ipa_modem_tx_fn = NULL;
	while (ipa_tx_inflight != 0) {
		lck_mtx_sleep(&ipa_lock, LCK_SLEEP_DEFAULT, (event_t)&ipa_tx_inflight, THREAD_UNINT);
	}
	if (mux_id != 0) {
		ipa_mux_id = mux_id;
		ipa_pdp[0].mux_id = mux_id;
	}
	ipa_modem_tx_fn = tx_fn;
	ipa_tx_changing = false;
	thread_wakeup((event_t)&ipa_tx_changing);
	for (unsigned i = 0; i < IPA_PDP_COUNT; i++) {
		ipa_pdp_publish(&ipa_pdp[i]);
	}
	lck_mtx_unlock(&ipa_lock);
}

void
annibale_ipa_configure_v4(uint32_t ipv4_addr, uint32_t ipv4_gw, uint32_t ipv4_mask,
    uint32_t dns1, uint32_t dns2, uint32_t mtu)
{
	char dns1_str[24], dns2_str[24];
	uint32_t log_mtu;
	bool log_link_up;
	bool update_mtu = mtu >= IF_MINMTU && mtu <= IPA_DEFAULT_MTU;

	/* QRTR serializes WDS runtime updates. Set MTU and administrative UP before publishing carrier. */
	ifnet_t ifp = ipa_ifp;
	if (ifp != NULL) {
		if (update_mtu) {
			ifnet_set_mtu(ifp, mtu);
		}
		if (ipv4_addr != 0 && (ifnet_flags(ifp) & IFF_UP) == 0) {
			ifnet_set_flags(ifp, IFF_UP, IFF_UP);
		}
	}
	lck_mtx_lock(&ipa_lock);
	ipa_state.ipv4_addr = ipv4_addr;
	ipa_state.ipv4_gw = ipv4_gw;
	ipa_state.ipv4_mask = ipv4_mask ? ipv4_mask : 0xfffffffcU;
	ipa_state.ipv4_dns1 = dns1;
	ipa_state.ipv4_dns2 = dns2;
	ipa_pdp[0].ipv4_addr = ipa_state.ipv4_addr;
	ipa_pdp[0].ipv4_gw = ipa_state.ipv4_gw;
	ipa_pdp[0].ipv4_mask = ipa_state.ipv4_mask;
	ipa_pdp[0].dns1 = dns1;
	ipa_pdp[0].dns2 = dns2;
	ipa_pdp[0].v4_up = ipv4_addr != 0;
	if (update_mtu) {
		ipa_state.mtu = mtu;
		ipa_pdp[0].mtu = mtu;
	}
	ipa_format_ip(ipv4_addr, sysctl_cellular_ipv4, sizeof(sysctl_cellular_ipv4));
	ipa_format_ip(ipv4_gw, sysctl_cellular_gw, sizeof(sysctl_cellular_gw));
	ipa_format_ip(dns1, dns1_str, sizeof(dns1_str));
	ipa_format_ip(dns2, dns2_str, sizeof(dns2_str));
	if (dns2 != 0) {
		snprintf(sysctl_cellular_dns, sizeof(sysctl_cellular_dns), "%s,%s", dns1_str, dns2_str);
	} else {
		strlcpy(sysctl_cellular_dns, dns1_str, sizeof(sysctl_cellular_dns));
	}
	ipa_publish_link();
	log_mtu = ipa_state.mtu;
	log_link_up = ipa_link_up;
	lck_mtx_unlock(&ipa_lock);
	printf("annibale-ipa: pdp_ip0 runtime configured=%s mtu=%u link=%s\n",
	    ipv4_addr != 0 ? "yes" : "no", log_mtu, log_link_up ? "up" : "down");
}

void
annibale_ipa_set_pdp_family_up(uint8_t mux_id, uint8_t ip_ver, bool up, uint32_t mtu)
{
	struct ipa_pdp_ctx *ctx = ipa_pdp_from_mux(mux_id);
	uint32_t eff_mtu = 0;
	bool eff_up;

	if (ctx == NULL || (ip_ver != 4 && ip_ver != 6)) {
		return;
	}
	lck_mtx_lock(&ipa_lock);
	if (ip_ver == 4) {
		ctx->v4_up = up;
	} else {
		ctx->v6_up = up;
	}
	if (mtu != 0 && mtu >= IF_MINMTU && mtu <= IPA_DEFAULT_MTU) {
		ctx->mtu = mtu;
		eff_mtu = mtu;
	}
	eff_up = ctx->v4_up || ctx->v6_up;
	lck_mtx_unlock(&ipa_lock);
	if (ctx->ifp != NULL) {
		if (eff_mtu != 0) {
			(void)ifnet_set_mtu(ctx->ifp, eff_mtu);
		}
		ifnet_set_flags(ctx->ifp, eff_up ? IFF_UP : 0, IFF_UP);
	}
	lck_mtx_lock(&ipa_lock);
	ipa_pdp_publish(ctx);
	lck_mtx_unlock(&ipa_lock);
}

void
annibale_ipa_configure_pdp(uint8_t mux_id, uint32_t ipv4_addr, uint32_t ipv4_gw, uint32_t ipv4_mask,
    uint32_t dns1, uint32_t dns2, uint32_t mtu)
{
	struct ipa_pdp_ctx *ctx;
	bool update_mtu = mtu >= IF_MINMTU && mtu <= IPA_DEFAULT_MTU;
	uint32_t eff_mtu = 0;

	if (mux_id == ipa_pdp[0].mux_id) {
		annibale_ipa_configure_v4(ipv4_addr, ipv4_gw, ipv4_mask, dns1, dns2, mtu);
		return;
	}
	ctx = ipa_pdp_from_mux(mux_id);
	if (ctx == NULL) {
		return;
	}
	lck_mtx_lock(&ipa_lock);
	ctx->ipv4_addr = ipv4_addr;
	ctx->ipv4_gw = ipv4_gw;
	ctx->ipv4_mask = ipv4_mask ? ipv4_mask : 0xfffffffcU;
	ctx->dns1 = dns1;
	ctx->dns2 = dns2;
	ctx->v4_up = ipv4_addr != 0;
	if (update_mtu) {
		ctx->mtu = mtu;
		eff_mtu = mtu;
	} else {
		eff_mtu = ctx->mtu;
	}
	lck_mtx_unlock(&ipa_lock);
	if (ctx->ifp != NULL) {
		bool log_up;

		if (update_mtu) {
			(void)ifnet_set_mtu(ctx->ifp, eff_mtu);
		}
		if (ipv4_addr != 0) {
			ifnet_set_flags(ctx->ifp, IFF_UP, IFF_UP);
		}
		lck_mtx_lock(&ipa_lock);
		ipa_pdp_publish(ctx);
		log_up = ctx->link_up;
		lck_mtx_unlock(&ipa_lock);
		printf("annibale-ipa: pdp_ip%u runtime configured=%s mtu=%u link=%s\n",
		    (unsigned)(ctx - ipa_pdp), ipv4_addr != 0 ? "yes" : "no", eff_mtu, log_up ? "up" : "down");
	}
}

void
annibale_ipa_init(void);

#include "annibale_ipa_route.inc"
/* ---- Shared SM8750 TrustZone PAS .mdt + .bNN firmware loader (for IPA & MPSS) ---------------------- */

#define SCM_64                  (1ULL << 30)
#define SCM_SIP                 (2ULL << 24)
#define SCM_CALL(svc, cmd)      ((uint64_t)(svc) << 8 | (cmd))
#define SCM_PAS_INIT_IMAGE      SCM_CALL(2, 1)
#define SCM_PAS_MEM_SETUP       SCM_CALL(2, 2)
#define SCM_PAS_AUTH_AND_RESET  SCM_CALL(2, 5)
#define SCM_PAS_SHUTDOWN        SCM_CALL(2, 6)
#define SCM_MP_ASSIGN           SCM_CALL(0xc, 0x16)
#define SCM_MP_ASSIGN_ARGINFO   0x1117ULL
#define QCOM_VMID_HLOS          3u
#define QCOM_PERM_RW            6u
#define QCOM_PERM_RWX           7u

struct ipa_elf32_phdr {
	uint32_t type, offset, vaddr, paddr, filesz, memsz, flags, align;
};

#include "annibale_scm_waitq.inc"

static int64_t
annibale_tz_smc(uint64_t fn, uint64_t arginfo, uint64_t a0, uint64_t a1, uint64_t a2, uint64_t a3,
    uint64_t *res1_out, bool *terminal)
{
	uint64_t x0 = fn | SCM_SIP | SCM_64;
	uint64_t x1 = arginfo, x2 = a0, x3 = a1, x4 = a2, x5 = a3, x6 = 0;
	unsigned ebusy_tries = 0;

	for (unsigned tries = 0; tries < 2000; tries++) {
		register uint64_t rx0 __asm__("x0") = x0;
		register uint64_t rx1 __asm__("x1") = x1;
		register uint64_t rx2 __asm__("x2") = x2;
		register uint64_t rx3 __asm__("x3") = x3;
		register uint64_t rx4 __asm__("x4") = x4;
		register uint64_t rx5 __asm__("x5") = x5;
		register uint64_t rx6 __asm__("x6") = x6;
		register uint64_t rx7 __asm__("x7") = 0;

		__asm__ volatile("smc #0"
		    : "+r"(rx0), "+r"(rx1), "+r"(rx2), "+r"(rx3), "+r"(rx4), "+r"(rx5), "+r"(rx6), "+r"(rx7)
		    :
		    : "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
		if (rx0 == 1) {                 /* interrupted: the same arguments again */
			x0 = 1ULL;
			x6 = rx6;
			delay_for_interval(1, NSEC_PER_MSEC);
			continue;
		}
		/* SM8750 TZ returns 32-bit signed SCM error codes zero-extended in x0 (e.g. 0xffcfffb8). */
		int64_t sr0 = (rx0 >> 32) == 0 ? (int64_t)(int32_t)rx0 : (int64_t)rx0;
		if (annibale_scm_waitq(sr0, rx1, &x0)) {
			x1 = 1u;
			x2 = rx2;
			x3 = x4 = x5 = x6 = 0;
			continue;
		}
		/* A tracked PAS call keeps what it owns after an answer that does not end it. */
		bool retry_legacy = terminal == NULL &&
		    (sr0 == 2 || sr0 == 6 || sr0 == -6 || sr0 == -13);
		bool retry_busy = sr0 == -12 && ebusy_tries < 120u;
		/* SM8750 PAS_SHUTDOWN replies -3145800 (0xffcfffb8, -0x300048) while the TZ wait queue
		 * sleeps. The call has not settled and still owns the PAS transaction, so re-issue it until
		 * firmware wakes and returns a terminal result; crash recovery then completes AOSS load_state
		 * off, drops the proxy votes and frees the MPSS SMEM lock. This applies to tracked calls
		 * (terminal != NULL) as well, bounded by the outer loop. MiCode SM8750 qcom_scm WAITQ sleep/wake. */
		bool retry_waitq = sr0 == -3145800;
		if (retry_legacy || retry_busy || retry_waitq) {
			if (retry_busy) {
				ebusy_tries++;
			}
			x0 = fn | SCM_SIP | SCM_64;
			x1 = arginfo;
			x2 = a0;
			x3 = a1;
			x4 = a2;
			x5 = a3;
			x6 = 0;
			delay_for_interval(retry_busy ? 30 : 1, NSEC_PER_MSEC);
			continue;
		}
		if (res1_out != NULL) {
			*res1_out = rx1;
		}
		if (terminal != NULL) {
			/* Qualcomm SCM success and its documented terminal errors (-1 through -5). */
			*terminal = sr0 <= 0 && sr0 >= -5;
		}
		return sr0;
	}
	if (res1_out != NULL) {
		*res1_out = 0;
	}
	if (terminal != NULL) {
		*terminal = false;
	}
	return -1;
}

extern bool annibale_ufs_fat16_fw_read(const char *name, uint64_t *size_out, volatile void *dst_buf, uint64_t dst_cap);
extern bool annibale_ufs_fat16_fw_stream(const char *name, uint64_t *size_out, uint64_t dst_cap,
    bool (*sink)(void *ctx, uint64_t offset, const uint8_t *data, uint32_t len), void *ctx);

int64_t
annibale_tz_pas_is_supported(uint32_t pas_id, uint64_t *res1_out)
{
	return annibale_tz_smc(SCM_CALL(2, 7), 1u, pas_id, 0, 0, 0, res1_out, NULL);
}

int64_t
annibale_tz_pas_auth_reset_detail(uint32_t pas_id, uint64_t *res1_out, bool *terminal)
{
	return annibale_tz_smc(SCM_PAS_AUTH_AND_RESET, 1u, pas_id, 0, 0, 0, res1_out, terminal);
}

int64_t
annibale_tz_pas_shutdown(uint32_t pas_id, uint64_t *res1_out, bool *terminal)
{
	return annibale_tz_smc(SCM_PAS_SHUTDOWN, 1u, pas_id, 0, 0, 0, res1_out, terminal);
}

static uint8_t *
annibale_read_fw_override(const char *name, uint64_t *size_out, bool *needs_free_out)
{
	static const char *const fw_dirs[] = { "/fw", "/annibale/fw", "/System/Volumes/iOS/fw" };
	const uint8_t *img_data;
	vfs_context_t ctx;

	*size_out = 0;
	*needs_free_out = false;
	img_data = annibale_image_file("fw", name, size_out, NULL);
	if (img_data != NULL && *size_out > 0) {
		return __DECONST(uint8_t *, img_data);
	}
	if (rootvnode != NULLVP) {
		ctx = vfs_context_kernel();
		for (unsigned d = 0; d < sizeof(fw_dirs) / sizeof(fw_dirs[0]); d++) {
			char path[96];
			vnode_t vp = NULLVP;
			struct vnode_attr va;
			uint8_t *buf;
			int resid = 0, err;

			snprintf(path, sizeof(path), "%s/%s", fw_dirs[d], name);
			if (vnode_lookup(path, 0, &vp, ctx) != 0) {
				continue;
			}
			VATTR_INIT(&va);
			VATTR_WANTED(&va, va_data_size);
			if (vnode_getattr(vp, &va, ctx) != 0 || va.va_data_size == 0 || va.va_data_size > 0x0f600000ULL) {
				vnode_put(vp);
				continue;
			}
			buf = kalloc_data(va.va_data_size, Z_WAITOK);
			if (buf == NULL) {
				vnode_put(vp);
				return NULL;
			}
			err = vn_rdwr(UIO_READ, vp, (caddr_t)buf, (int)va.va_data_size, 0, UIO_SYSSPACE, 0,
			    vfs_context_ucred(ctx), &resid, vfs_context_proc(ctx));
			vnode_put(vp);
			if (err == 0 && resid == 0) {
				*size_out = va.va_data_size;
				*needs_free_out = true;
				return buf;
			}
			kfree_data(buf, va.va_data_size);
		}
	}
	return NULL;
}

static uint8_t *
annibale_read_fw_file(const char *name, uint64_t *size_out, uint64_t *alloc_sz_out)
{
	bool needs_free;
	uint8_t *buf = annibale_read_fw_override(name, size_out, &needs_free);
	uint64_t capacity = 0;

	*alloc_sz_out = needs_free ? *size_out : 0;
	if (buf != NULL) {
		return buf;
	}
	if (annibale_ufs_fat16_fw_read(name, &capacity, NULL, 0) && capacity > 0 && capacity <= 0x400000ULL) {
		buf = kalloc_data(capacity, Z_WAITOK);
		if (buf != NULL) {
			/* The FAT read can fall back to another partition and report a different size. */
			if (annibale_ufs_fat16_fw_read(name, size_out, buf, capacity)) {
				*alloc_sz_out = capacity;
				return buf;
			}
			kfree_data(buf, capacity);
		}
	}
	return NULL;
}

#define IPA_CARVEOUT_MAP_CHUNK  ANNIBALE_CARVEOUT_MAP_CHUNK
#include "annibale_carveout.h"

static int64_t
pas_init_try(uint32_t pas, uint64_t hdr_pa, uint64_t *res1, bool *terminal)
{
	return annibale_tz_smc(SCM_PAS_INIT_IMAGE, 2u | (2u << 6), pas, hdr_pa, 0, 0, res1, terminal);
}

bool
annibale_fw_exists(const char *name)
{
	uint64_t sz = 0;
	bool need_free = false;
	uint8_t *buf;

	if (annibale_ufs_fat16_fw_read(name, &sz, NULL, 0) && sz > 0) {
		return true;
	}
	buf = annibale_read_fw_override(name, &sz, &need_free);
	if (buf == NULL) {
		return false;
	}
	if (need_free) {
		kfree_data(buf, sz);
	}
	return true;
}

#define IPA_TZ_HDR_SLOTS        3u
#define IPA_TZ_HDR_SLOT_SZ      0x10000u

static vm_offset_t ipa_tz_hdr_va[IPA_TZ_HDR_SLOTS];
static uint64_t ipa_tz_hdr_pa[IPA_TZ_HDR_SLOTS];

static bool
ipa_ensure_tz_hdr_pages(void)
{
	vm_offset_t va[IPA_TZ_HDR_SLOTS] = { 0 };
	uint64_t pa[IPA_TZ_HDR_SLOTS] = { 0 };
	bool from_lowdma = false;
	uint64_t low = 0, mb = 0;

	lck_mtx_lock(&ipa_lock);
	if (ipa_tz_hdr_va[0] != 0 && ipa_tz_hdr_va[1] != 0 && ipa_tz_hdr_va[2] != 0) {
		lck_mtx_unlock(&ipa_lock);
		return true;
	}
	lck_mtx_unlock(&ipa_lock);

	/* SM8750 TZ PAS rejects metadata headers >= 4 GiB and pins f120=1 SHM bridges until AUTH_AND_RESET. */
	if (PE_parse_boot_argn("lowdma", &low, sizeof(low)) &&
	    PE_parse_boot_argn("lowdma_mb", &mb, sizeof(mb)) &&
	    low >= 0x80000000ULL && mb >= 32 && mb <= 1024) {
		uint64_t pool_sz = IPA_TZ_HDR_SLOTS * (uint64_t)IPA_TZ_HDR_SLOT_SZ;
		uint64_t low_end = low + (mb << 20);
		uint64_t base_pa = low_end - pool_sz;

		if (low_end <= 0x100000000ULL && base_pa >= low + 0x02000000ULL) {
			vm_offset_t mapped = ml_io_map_unmappable((vm_offset_t)base_pa,
			    (vm_size_t)pool_sz, VM_WIMG_DEFAULT);
			if (mapped != 0) {
				for (unsigned s = 0; s < IPA_TZ_HDR_SLOTS; s++) {
					va[s] = mapped + s * IPA_TZ_HDR_SLOT_SZ;
					pa[s] = base_pa + s * IPA_TZ_HDR_SLOT_SZ;
				}
				from_lowdma = true;
			}
		}
	}

	if (!from_lowdma) {
		ppnum_t max_pnum_4g = (ppnum_t)(0xffffffffULL >> PAGE_SHIFT);

		for (unsigned s = 0; s < IPA_TZ_HDR_SLOTS; s++) {
			vm_offset_t sva = 0;
			uint64_t p0 = 0;
			bool contig = true;

			if (kmem_alloc_contig(kernel_map, &sva, IPA_TZ_HDR_SLOT_SZ, PAGE_MASK, max_pnum_4g, 0,
			    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS &&
			    kmem_alloc_contig(kernel_map, &sva, IPA_TZ_HDR_SLOT_SZ, PAGE_MASK, 0, 0,
			    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
				for (unsigned k = 0; k < s; k++) {
					kmem_free(kernel_map, va[k], IPA_TZ_HDR_SLOT_SZ);
				}
				return false;
			}
			p0 = kvtophys(sva);
			if (p0 == 0 || (p0 & 0xfffULL) != 0) {
				contig = false;
			}
			for (uint32_t p = 0; contig && p < IPA_TZ_HDR_SLOT_SZ; p += 4096u) {
				if (kvtophys(sva + p) != p0 + p) {
					contig = false;
				}
			}
			if (!contig) {
				kmem_free(kernel_map, sva, IPA_TZ_HDR_SLOT_SZ);
				for (unsigned k = 0; k < s; k++) {
					kmem_free(kernel_map, va[k], IPA_TZ_HDR_SLOT_SZ);
				}
				return false;
			}
			va[s] = sva;
			pa[s] = p0;
		}
	}

	lck_mtx_lock(&ipa_lock);
	if (ipa_tz_hdr_va[0] == 0) {
		for (unsigned s = 0; s < IPA_TZ_HDR_SLOTS; s++) {
			ipa_tz_hdr_va[s] = va[s];
			ipa_tz_hdr_pa[s] = pa[s];
			va[s] = 0;
		}
		printf("annibale-ipa: tz hdr %s slots pa0=%#llx pa1=%#llx pa2=%#llx sz=%#x\n",
		    from_lowdma ? "lowdma" : "kmem",
		    ipa_tz_hdr_pa[0], ipa_tz_hdr_pa[1], ipa_tz_hdr_pa[2], IPA_TZ_HDR_SLOT_SZ);
	}
	lck_mtx_unlock(&ipa_lock);
	if (va[0] != 0) {
		if (from_lowdma) {
			ml_io_unmap(va[0], IPA_TZ_HDR_SLOTS * IPA_TZ_HDR_SLOT_SZ);
		} else {
			for (unsigned s = 0; s < IPA_TZ_HDR_SLOTS; s++) {
				if (va[s] != 0) {
					kmem_free(kernel_map, va[s], IPA_TZ_HDR_SLOT_SZ);
				}
			}
		}
	}
	return true;
}

struct tz_assign_mem {
	uint64_t addr;
	uint64_t size;
};

struct tz_assign_perm {
	uint32_t vmid;
	uint32_t perm;
	uint64_t ctx;
	uint32_t ctx_size;
	uint32_t pad;
};

int64_t
annibale_tz_assign_mem_from(uint64_t region_pa, uint64_t region_sz, uint32_t src_vmid,
    const uint32_t *dst_vmids, const uint32_t *dst_perms, uint32_t dst_cnt, uint64_t *res1_out)
{
	if (res1_out != NULL) {
		*res1_out = 0;
	}
	if (region_sz == 0 || dst_vmids == NULL || dst_perms == NULL ||
	    dst_cnt == 0u || dst_cnt > 4u || !ipa_ensure_tz_hdr_pages()) {
		return -1;
	}

	lck_mtx_lock(&ipa_lock);
	vm_offset_t va = ipa_tz_hdr_va[2];
	uint64_t pa = ipa_tz_hdr_pa[2];
	uint64_t src_pa = pa + 0x000ULL, mem_pa = pa + 0x040ULL;
	uint64_t dst_pa = pa + 0x080ULL, ext_pa = pa + 0x100ULL;
	struct tz_assign_mem mem = { .addr = region_pa, .size = region_sz };
	struct tz_assign_perm dst[4] = { 0 };
	uint64_t dst_sz = (uint64_t)dst_cnt * sizeof(struct tz_assign_perm);
	for (uint32_t i = 0; i < dst_cnt; i++) {
		dst[i].vmid = dst_vmids[i];
		dst[i].perm = dst_perms[i];
	}
	uint64_t ext[7] = { 4ULL, dst_pa, dst_sz, 0ULL, 0ULL, 0ULL, 0ULL };

	bzero((void *)va, 0x200u);
	memcpy((void *)(va + 0x000u), &src_vmid, sizeof(src_vmid));
	memcpy((void *)(va + 0x040u), &mem, sizeof(mem));
	memcpy((void *)(va + 0x080u), dst, (size_t)dst_sz);
	memcpy((void *)(va + 0x100u), ext, sizeof(ext));
	for (uint32_t off = 0; off < 0x200u; off += 64u) {
		uintptr_t line = (uintptr_t)va + off;
		__asm__ volatile("dc civac, %0" :: "r"(line) : "memory");
	}
	__builtin_arm_dsb(0xf);

	int64_t rc = annibale_tz_smc(SCM_MP_ASSIGN, SCM_MP_ASSIGN_ARGINFO, mem_pa, 16ULL, src_pa, ext_pa, res1_out, NULL);
	lck_mtx_unlock(&ipa_lock);
	return rc;
}

int64_t
annibale_tz_assign_mem_perms(uint64_t region_pa, uint64_t region_sz,
    const uint32_t *dst_vmids, const uint32_t *dst_perms, uint32_t dst_cnt, uint64_t *res1_out)
{
	return annibale_tz_assign_mem_from(region_pa, region_sz, QCOM_VMID_HLOS, dst_vmids, dst_perms, dst_cnt, res1_out);
}

int64_t
annibale_tz_unassign_mem(uint64_t region_pa, uint64_t region_sz, uint32_t src_vmid, uint64_t *res1_out)
{
	uint32_t vmid = QCOM_VMID_HLOS, perm = QCOM_PERM_RW;
	return annibale_tz_assign_mem_from(region_pa, region_sz, src_vmid, &vmid, &perm, 1u, res1_out);
}

int64_t
annibale_tz_assign_mem(uint64_t region_pa, uint64_t region_sz, uint32_t peer_vmid, bool shared, uint64_t *res1_out)
{
	/* Match qcom_q6v5_pas.ko sun_mpss_resource (region_assign_shared=0): exclusive peer or HLOS+peer. */
	uint32_t vmids[2] = { shared ? QCOM_VMID_HLOS : peer_vmid, peer_vmid };
	uint32_t perms[2] = { QCOM_PERM_RW, QCOM_PERM_RW };
	return annibale_tz_assign_mem_perms(region_pa, region_sz, vmids, perms, shared ? 2u : 1u, res1_out);
}

#include "annibale_ipa_mdt.inc"
#include "annibale_ipa_rx_status.inc"
#include "annibale_ipa_gsi.inc"
#include "annibale_ipa_ep.inc"
#include "annibale_ipa_hw.inc"
#include "annibale_ipa_tx.inc"
#include "annibale_ipa_dpm.inc"
#include "annibale_ipa_qmi.inc"
#include "annibale_ipa_rx_poll.inc"
#include "annibale_ipa_smmu.inc"
#include "annibale_ipa_bringup.inc"
#include "annibale_ipa_data.inc"
