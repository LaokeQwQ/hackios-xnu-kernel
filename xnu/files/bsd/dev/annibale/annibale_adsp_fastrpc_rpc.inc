#ifndef _ANNIBALE_ADSP_FASTRPC_RPC_INC_
#define _ANNIBALE_ADSP_FASTRPC_RPC_INC_

#include "annibale_lowdma.h"

/*
 * FastRPC wire ABI, sessions, adsp_mem_heap (12 MiB <4 GiB) and the reverse-RPC dispatcher.
 *
 * Matches Linux drivers/misc/fastrpc.c and Qualcomm adsp_listener.idl / remotectl.idl:
 *   - struct fastrpc_msg (40 bytes) & struct fastrpc_invoke_rsp (16 bytes)
 *   - FASTRPC_INIT_HANDLE (1), remotectl handle (0), _const_adsp_listener_handle (3)
 *   - FASTRPC_RMID_INIT_ATTACH (0)
 *   - remotectl_open (mid 0, 2 in / 2 out) and adsp_default_listener1 register (mid 2, no args)
 *   - adsp_listener_init2 (mid 3), adsp_listener_next2 (mid 4), adsp_listener_get_in_bufs2 (mid 5)
 *
 * Two HLOS sessions share the "fastrpcglink-apps-dsp" channel, told apart by the PD number in the
 * low nibble of fastrpc_msg.ctx (Linux fastrpc_invoke_send(): ctx | fl->pd):
 *   - root PD (0), the adsprpcd role: INIT_ATTACH, then the default listener.
 *   - sensors PD (2, Linux FASTRPC_SENSORS_PD / INIT_ATTACH_SNS), the sscrpcd role.  This ADSP
 *     image (LPAIDSP.HT.1.1-01119-PAKALA-1) runs the sensors PD as the user PD qsh_process, which
 *     carries its own fastrpc process group, remotectl, listener1 URI and apps_std stub
 *     (adsp.b25).  Its registry thread reads no file before "SSCRPCD UP": the daemon-state
 *     callback frpcd_cb (0xb235b610) fires when adsp_default_listener_register (0xb232c8c8) sets
 *     the FTQ default PID (0xb233318c).  INIT_CREATE_STATIC("sensorspd") finds no such PD here:
 *     the static PD table holds only "audiopd" and "oispd" (adsp.b09 0xf0279e10).
 */

#define ADSP_FASTRPC_ALIGN          128u
#define ADSP_FASTRPC_PAGE_SIZE      4096u
#define ADSP_FASTRPC_PAGE_MASK      4095ULL
#define ADSP_FASTRPC_FDLIST_MAX     16u
#define ADSP_FASTRPC_CRCLIST_MAX    64u

#define ADSP_FASTRPC_REMOTECTL_HANDLE 0u
#define ADSP_FASTRPC_INIT_HANDLE    1u
#define ADSP_FASTRPC_LISTENER_HANDLE 3u
#define ADSP_FASTRPC_REV_REMOTECTL  0u
#define ADSP_FASTRPC_REV_APPS_STD   0x10u
#define ADSP_FASTRPC_REV_ADSPMSGD   0x11u

#define ADSP_FASTRPC_RMID_INIT_ATTACH        0u
#define ADSP_FASTRPC_REMOTECTL_OPEN          0u
#define ADSP_FASTRPC_LISTENER_REGISTER       2u
#define ADSP_FASTRPC_LISTENER_INIT2          3u
#define ADSP_FASTRPC_LISTENER_NEXT2          4u
#define ADSP_FASTRPC_LISTENER_GET_IN_BUFS2   5u

/*
 * The root PD registers the adsp_default_listener1 skel (handle_invoke, 0xf0274540) in its static
 * module table under this exact URI only (adsp.b09 0xf02728b0 -> mod_table_register_static1
 * 0xf027e488). remotectl_open -> mod_table_open (0xf027e664) tries the static overrides, then
 * dlopen (URI file part, or "lib<name>_skel.so" for a bare name), then the static table; the
 * static lookup matches the string verbatim or, failing that, the canonical form of a parsed URI,
 * and parse_uri (0xf0282310) rejects names without "file://". A bare module name therefore never
 * resolves while no HLOS listener can serve dlopen: the DSP returns retval 0 with handle 0 and the
 * dlopen error code in out[0][1]. Upstream adsprpcd opens the same adsp_default_listener1_URI
 * (quic/fastrpc src/adsp_default_listener.c).
 * Method 2 of the opened handle runs adsp_default_listener_register() (fastrpc_kprocess.c:881,
 * 0xf0271524), which spawns the DSP listener thread; only that thread registers static handle 3
 * ("adsp_listener", 0xf027c040) and marks the listener live.
 */
#define ADSP_FASTRPC_LISTENER_MOD \
	"file:///libadsp_default_listener1_skel.so?adsp_default_listener1_skel_handle_invoke&_modver=1.0"
#define ADSP_FASTRPC_DLERR_MAX      128u

/*
 * fastrpc_msg.ctx carries the target PD in its low nibble (Linux fastrpc_invoke_send()).  INIT_ATTACH
 * of the sensors PD goes out as a kernel message with pid 0 (Linux fastrpc_init_attach() invokes
 * with kernel = true); pidA in its argument names the HLOS process the sessions belong to.
 */
#define ADSP_FASTRPC_CLIENT_ID      1
#define ADSP_FASTRPC_SNS_CLIENT_ID  2
#define ADSP_FASTRPC_ROOT_PD        0u
#define ADSP_FASTRPC_SENSORS_PD     2u

#define ADSP_FASTRPC_HEAP_SIZE      0x00c00000u /* 12 MiB, annibale.dts adsp_mem_heap */
#define ADSP_FASTRPC_INVOKE_BUF_SZ  0x00010000u /* 64 KiB invoke + reverse-RPC staging per session */
#define ADSP_FASTRPC_STAGING_SZ     (2u * ADSP_FASTRPC_INVOKE_BUF_SZ) /* root, then sensors */
#define ADSP_FASTRPC_IO_MAX_BYTES   (ADSP_FASTRPC_INVOKE_BUF_SZ / 2u)
#define ADSP_FASTRPC_VMID_LPASS     0x16u
#define ADSP_FASTRPC_VMID_ADSP_HEAP 0x25u
#define ADSP_FASTRPC_PERM_RW        6u
#define ADSP_FASTRPC_PERM_RWX       7u

#define ADSP_FASTRPC_SCALARS(method, in, out) \
	((((uint32_t)(method) & 0x1fu) << 24) | (((uint32_t)(in) & 0xffu) << 16) | (((uint32_t)(out) & 0xffu) << 8))
#define ADSP_SC_METHOD(sc)          (((sc) >> 24) & 0x1fu)
#define ADSP_SC_INBUFS(sc)          (((sc) >> 16) & 0xffu)
#define ADSP_SC_OUTBUFS(sc)         (((sc) >> 8) & 0xffu)
#define ADSP_SC_INHANDLES(sc)       (((sc) >> 4) & 0x0fu)
#define ADSP_SC_OUTHANDLES(sc)      ((sc) & 0x0fu)
#define ADSP_FASTRPC_MAX_ARGS       16u


struct fastrpc_wire_msg {
	int32_t  client_id;
	int32_t  tid;
	uint64_t ctx;
	uint32_t handle;
	uint32_t sc;
	uint64_t addr;
	uint64_t size;
};

/*
 * Leading 16 bytes of the reply. The root PD sends the 24-byte msm smq_invoke_rspv2
 * (ctx, retval, flags, early_wake_time, version); output arguments stay in the shared invoke
 * buffer and never travel inline (Linux fastrpc_put_args() copies them from rpra[i].buf.pv).
 */
struct fastrpc_wire_rsp {
	uint64_t ctx;
	int32_t  retval;
	uint32_t pad;
};

struct fastrpc_remote_buf {
	uint64_t pv;
	uint64_t len;
};

struct fastrpc_invoke_buf {
	uint32_t num;
	uint32_t pgidx;
};

struct fastrpc_phy_page {
	uint64_t addr;
	uint64_t size;
};

struct apps_std_stat_wire {
	uint64_t tsz;
	uint64_t dev;
	uint64_t ino;
	uint32_t mode;
	uint32_t nlink;
	uint64_t rdev;
	uint64_t size;
	int64_t  atime;
	int64_t  atimensec;
	int64_t  mtime;
	int64_t  mtimensec;
	int64_t  ctime;
	int64_t  ctimensec;
};

_Static_assert(sizeof(struct fastrpc_wire_msg) == 40, "fastrpc_wire_msg size");
_Static_assert(sizeof(struct fastrpc_wire_rsp) == 16, "fastrpc_wire_rsp size");
_Static_assert(sizeof(struct apps_std_stat_wire) == 96, "apps_std_stat_wire size");

struct adsp_fastrpc_host_arg {
	const void *in_data;
	void       *out_ptr;
	uint32_t    len;
};

struct adsp_fastrpc_rev_arg {
	uint8_t *pv;
	uint32_t len;
};

enum adsp_fastrpc_stage {
	FASTRPC_STAGE_IDLE = 0,
	FASTRPC_STAGE_WAIT_INIT_ROOT,
	FASTRPC_STAGE_WAIT_REMOTECTL_OPEN,
	FASTRPC_STAGE_WAIT_LISTENER_REGISTER,
	FASTRPC_STAGE_WAIT_LISTENER_INIT2,
	FASTRPC_STAGE_WAIT_LISTENER_NEXT2,
	FASTRPC_STAGE_FAILED,
};

enum adsp_fastrpc_tx_pending {
	FASTRPC_TX_NONE = 0,
	FASTRPC_TX_ATTACH_ROOT,
	FASTRPC_TX_REMOTECTL_OPEN,
	FASTRPC_TX_LISTENER_REGISTER,
	FASTRPC_TX_LISTENER_INIT2,
	FASTRPC_TX_LISTENER_NEXT2,
};

/* One HLOS process attached to one PD: its invoke buffer, bring-up stage and listener state. */
struct adsp_fastrpc_sess {
	const char *name;
	uint32_t pd;
	int32_t  client_id;
	enum adsp_fastrpc_stage stage;
	enum adsp_fastrpc_tx_pending pending_tx;
	uint64_t pending_tx_since_us;
	uint64_t inflight_ctx;
	uint64_t inflight_sent_us;
	uint32_t init_attempts;
	uint64_t next_attempt_us;
	uint64_t buf_va;
	uint64_t buf_pa;
	bool     buf_ready;
	bool     buf_from_lowdma;
	uint32_t next2_out0_off;
	uint32_t next2_out1_off;
	uint32_t next2_out1_cap;
	uint32_t open_out_off;
	uint32_t open_err_off;
	uint32_t mod_handle;
	uint32_t prev_rev_ctx;
	int32_t  prev_rev_rc;
	uint32_t prev_outbufs_len;
	uint8_t  prev_outbufs[ADSP_FASTRPC_IO_MAX_BYTES];
};

static struct adsp_fastrpc_sess adsp_fastrpc_root = {
	.name = "root", .pd = ADSP_FASTRPC_ROOT_PD, .client_id = ADSP_FASTRPC_CLIENT_ID,
};
static struct adsp_fastrpc_sess adsp_fastrpc_sns = {
	.name = "sensors", .pd = ADSP_FASTRPC_SENSORS_PD, .client_id = ADSP_FASTRPC_SNS_CLIENT_ID,
};

static uint64_t adsp_fastrpc_heap_va;
static uint64_t adsp_fastrpc_heap_pa;
static bool adsp_fastrpc_heap_ready;

/*
 * Carve adsp_mem_heap (12 MiB, 4 MiB-aligned) and the invoke staging area (one 64 KiB slot per
 * session) from the <4 GiB loader lowdma window, strictly above ath12k/MHI (80 MiB lx +
 * firmware/rings) and strictly below modem_svc (rmtfs + memshare), audio, and IPA.
 */
static bool
adsp_fastrpc_lowdma_pick(uint64_t low, uint64_t mb,
    uint64_t *heap_pa_out, uint64_t *buf_pa_out)
{
	if (annibale_wifi_dma_bytes(low, mb) != ANNIBALE_WIFI_DMA_BYTES) {
		return false;
	}
	uint64_t low_end = low + (mb << 20);
	if (low_end > 0x100000000ULL || low_end < low + 0x06d00000ULL) {
		return false;
	}
	uint64_t wifi_ceiling = (low + ANNIBALE_WIFI_DMA_BYTES + 0xfffffULL) & ~0xfffffULL;
	uint64_t top_limit = (low_end - 0x0012c000ULL) & ~0xfffffULL;
	uint64_t modem_safe = (low + 0x070c0000ULL + 0xfffffULL) & ~0xfffffULL;
	uint64_t modem_min = top_limit > 0x00e00000ULL ? (top_limit - 0x00e00000ULL) : 0ULL;

	if (modem_safe < modem_min) {
		modem_safe = modem_min;
	}
	if (modem_safe < top_limit) {
		top_limit = modem_safe;
	}
	if (top_limit < ADSP_FASTRPC_HEAP_SIZE + ADSP_FASTRPC_STAGING_SZ) {
		return false;
	}
	uint64_t heap_pa = (top_limit - ADSP_FASTRPC_HEAP_SIZE) & ~0x3fffffULL;
	uint64_t buf_pa = (heap_pa + ADSP_FASTRPC_HEAP_SIZE + ADSP_FASTRPC_STAGING_SZ <= top_limit)
	    ? (heap_pa + ADSP_FASTRPC_HEAP_SIZE)
	    : (heap_pa - ADSP_FASTRPC_STAGING_SZ);
	uint64_t region_min = buf_pa < heap_pa ? buf_pa : heap_pa;

	if (heap_pa < wifi_ceiling || region_min < wifi_ceiling ||
	    heap_pa + ADSP_FASTRPC_HEAP_SIZE > top_limit ||
	    buf_pa + ADSP_FASTRPC_STAGING_SZ > top_limit) {
		return false;
	}
	*heap_pa_out = heap_pa;
	*buf_pa_out = buf_pa;
	return true;
}

#ifndef ADSP_FASTRPC_HOST_TEST
extern int64_t annibale_tz_assign_mem_perms(uint64_t region_pa, uint64_t region_sz,
    const uint32_t *dst_vmids, const uint32_t *dst_perms, uint32_t dst_cnt, uint64_t *res1_out);

static void
adsp_fastrpc_cache_clean(uint64_t va, uint32_t size)
{
	uint64_t end = va + size;
	for (uint64_t p = va & ~63ULL; p < end; p += 64ULL) {
		__asm__ volatile("dc civac, %0" :: "r"(p) : "memory");
	}
	__builtin_arm_dsb(0xf);
}
#endif

/* Fallback when the loader passed no lowdma window; fails without freeing when nothing was allocated. */
static bool
adsp_fastrpc_alloc_contig_low4g(uint32_t size, uint32_t align_mask, uint64_t *va_out, uint64_t *pa_out)
{
	vm_offset_t kva = 0;
	ppnum_t max_pnum = (ppnum_t)(0xffffffffULL >> PAGE_SHIFT);
	kern_return_t kr = kmem_alloc_contig(kernel_map, &kva, size, align_mask, max_pnum, 0,
	    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT);

	if (kr != KERN_SUCCESS && align_mask != PAGE_MASK) {
		kva = 0;
		kr = kmem_alloc_contig(kernel_map, &kva, size, PAGE_MASK, max_pnum, 0,
		    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT);
	}
	if (kr != KERN_SUCCESS || kva == 0) {
		say("fastrpc: %u B contiguous below 4 GiB not available (kr=%d)\n", size, kr);
		return false;
	}
	uint64_t base_pa = kvtophys(kva);
	bool contig = base_pa != 0 && base_pa + size <= 0x100000000ULL;
	for (uint32_t off = PAGE_SIZE; contig && off < size; off += PAGE_SIZE) {
		contig = kvtophys(kva + off) == base_pa + off;
	}
	if (!contig) {
		say("fastrpc: %u B at pa %#llx is not contiguous below 4 GiB\n", size, base_pa);
		kmem_free(kernel_map, kva, size);
		return false;
	}
	adsp_fastrpc_cache_clean((uint64_t)kva, size);
	*va_out = (uint64_t)kva;
	*pa_out = base_pa;
	return true;
}

static bool adsp_fastrpc_assign_heap(uint64_t pa);

/* Our part of the loader's window below 4 GiB (boot-args lowdma=, lowdma_mb=). */
static bool
adsp_fastrpc_lowdma(uint64_t *heap_pa, uint64_t *staging_pa)
{
	uint64_t low = 0, mb = 0;

	return PE_parse_boot_argn("lowdma", &low, sizeof(low)) &&
	       PE_parse_boot_argn("lowdma_mb", &mb, sizeof(mb)) &&
	       adsp_fastrpc_lowdma_pick(low, mb, heap_pa, staging_pa);
}

/* Map one session's 64 KiB slot of the lowdma staging area as its invoke buffer. */
static bool
adsp_fastrpc_map_slot(struct adsp_fastrpc_sess *s, uint64_t pa)
{
	vm_offset_t kva = ml_io_map_unmappable((vm_offset_t)pa, ADSP_FASTRPC_INVOKE_BUF_SZ, VM_WIMG_DEFAULT);

	if (kva == 0) {
		say("fastrpc: %s invoke buffer at pa %#llx could not be mapped\n", s->name, pa);
		return false;
	}
	bzero((void *)kva, ADSP_FASTRPC_INVOKE_BUF_SZ);
	adsp_fastrpc_cache_clean((uint64_t)kva, ADSP_FASTRPC_INVOKE_BUF_SZ);
	s->buf_va = (uint64_t)kva;
	s->buf_pa = pa;
	s->buf_from_lowdma = true;
	s->buf_ready = true;
	return true;
}

static bool
adsp_fastrpc_ensure_mem(void)
{
	uint64_t low_heap_pa = 0, staging_pa = 0;
	struct adsp_fastrpc_sess *s = &adsp_fastrpc_root;
	bool has_lowdma = adsp_fastrpc_lowdma(&low_heap_pa, &staging_pa);

	if (!adsp_fastrpc_heap_ready) {
		uint64_t va = 0, pa = 0;
		if (has_lowdma) {
			vm_offset_t kva = ml_io_map_unmappable((vm_offset_t)low_heap_pa,
			    ADSP_FASTRPC_HEAP_SIZE, VM_WIMG_DEFAULT);
			if (kva != 0) {
				bzero((void *)kva, ADSP_FASTRPC_HEAP_SIZE);
				adsp_fastrpc_cache_clean((uint64_t)kva, ADSP_FASTRPC_HEAP_SIZE);
				ml_io_unmap(kva, ADSP_FASTRPC_HEAP_SIZE);
				pa = low_heap_pa;
			}
		}
		if (pa == 0 &&
		    !adsp_fastrpc_alloc_contig_low4g(ADSP_FASTRPC_HEAP_SIZE, 0x3fffffU, &va, &pa)) {
			say("fastrpc: adsp_mem_heap 12 MiB <4G allocation failed\n");
			return false;
		}
		(void)adsp_fastrpc_assign_heap(pa);
		adsp_fastrpc_heap_va = va;
		adsp_fastrpc_heap_pa = pa;
		adsp_fastrpc_heap_ready = true;
	}
	if (!s->buf_ready && !(has_lowdma && adsp_fastrpc_map_slot(s, staging_pa))) {
		uint64_t va = 0, pa = 0;
		if (!adsp_fastrpc_alloc_contig_low4g(ADSP_FASTRPC_INVOKE_BUF_SZ, PAGE_MASK, &va, &pa)) {
			say("fastrpc: invoke buffer %u B allocation failed\n", ADSP_FASTRPC_INVOKE_BUF_SZ);
			return false;
		}
		s->buf_va = va;
		s->buf_pa = pa;
		s->buf_from_lowdma = false;
		s->buf_ready = true;
	}
	return true;
}

/*
 * The sensors session's invoke buffer is the second slot of the staging area: contiguous, below
 * 4 GiB, HLOS-owned and reached through compute-cb SID 0x1004 like the root one.  Once iOS runs the
 * VM has next to no free pages below 4 GiB (kmem_alloc_contig there finds none), so there is no
 * kmem fallback for it.
 */
static bool
adsp_fastrpc_ensure_sns_buf(void)
{
	uint64_t heap_pa = 0, staging_pa = 0;

	if (adsp_fastrpc_sns.buf_ready) {
		return true;
	}
	if (!adsp_fastrpc_lowdma(&heap_pa, &staging_pa)) {
		say("fastrpc: sensors invoke buffer needs the loader's lowdma window\n");
		return false;
	}
	return adsp_fastrpc_map_slot(&adsp_fastrpc_sns, staging_pa + ADSP_FASTRPC_INVOKE_BUF_SZ);
}

static void
adsp_fastrpc_free_buf(void)
{
	struct adsp_fastrpc_sess *sess[2] = { &adsp_fastrpc_root, &adsp_fastrpc_sns };

	for (uint32_t i = 0; i < 2u; i++) {
		struct adsp_fastrpc_sess *s = sess[i];
		if (s->buf_ready && s->buf_va != 0) {
			if (s->buf_from_lowdma) {
				ml_io_unmap((vm_offset_t)s->buf_va, ADSP_FASTRPC_INVOKE_BUF_SZ);
			} else {
				kmem_free(kernel_map, (vm_offset_t)s->buf_va, ADSP_FASTRPC_INVOKE_BUF_SZ);
			}
		}
		s->buf_va = 0;
		s->buf_pa = 0;
		s->buf_from_lowdma = false;
		s->buf_ready = false;
	}
}

static bool
adsp_fastrpc_assign_heap(uint64_t pa)
{
	/* Match annibale DTS adsp_heap_region (qcom,vmids = <0x16 0x25>) and upstream Linux fastrpc (RWX=7). */
	static const struct {
		uint32_t vmids[2];
		uint32_t perms[2];
		uint32_t cnt;
	} candidates[] = {
		{ { ADSP_FASTRPC_VMID_LPASS, ADSP_FASTRPC_VMID_ADSP_HEAP }, { ADSP_FASTRPC_PERM_RWX, ADSP_FASTRPC_PERM_RWX }, 2u },
		{ { ADSP_FASTRPC_VMID_LPASS, ADSP_FASTRPC_VMID_ADSP_HEAP }, { ADSP_FASTRPC_PERM_RW, ADSP_FASTRPC_PERM_RW }, 2u },
		{ { ADSP_FASTRPC_VMID_ADSP_HEAP, 0u }, { ADSP_FASTRPC_PERM_RWX, 0u }, 1u },
		{ { ADSP_FASTRPC_VMID_LPASS, 0u }, { ADSP_FASTRPC_PERM_RWX, 0u }, 1u },
	};
	for (size_t i = 0; i < sizeof(candidates) / sizeof(candidates[0]); i++) {
		uint64_t res1 = 0;
		int64_t rc = annibale_tz_assign_mem_perms(pa, ADSP_FASTRPC_HEAP_SIZE,
		    candidates[i].vmids, candidates[i].perms, candidates[i].cnt, &res1);
		say("fastrpc: adsp_mem_heap pa=%#llx sz=%#x cnt=%u vmids=%#x,%#x perm=%u hyp_assign=(%lld,%#llx)\n",
		    pa, ADSP_FASTRPC_HEAP_SIZE, candidates[i].cnt, candidates[i].vmids[0],
		    candidates[i].vmids[1], candidates[i].perms[0], rc, res1);
		if (rc == 0 && res1 == 0) {
			return true;
		}
	}
	return false;
}

static uint32_t
adsp_fastrpc_align_up(uint32_t v, uint32_t align)
{
	return (v + align - 1u) & ~(align - 1u);
}

static bool
adsp_fastrpc_build_invoke(struct adsp_fastrpc_sess *s, uint32_t sc, const struct adsp_fastrpc_host_arg *args,
    uint32_t *out_offsets, uint32_t *pkt_size_out)
{
	uint32_t nscalars = ADSP_SC_INBUFS(sc) + ADSP_SC_OUTBUFS(sc) +
	    ADSP_SC_INHANDLES(sc) + ADSP_SC_OUTHANDLES(sc);
	uint32_t nbufs = ADSP_SC_INBUFS(sc) + ADSP_SC_OUTBUFS(sc);
	if (!s->buf_ready || nscalars > ADSP_FASTRPC_MAX_ARGS || nbufs > nscalars) {
		return false;
	}

	uint32_t metalen = nscalars * (uint32_t)(sizeof(struct fastrpc_remote_buf) +
	    sizeof(struct fastrpc_invoke_buf) + sizeof(struct fastrpc_phy_page)) +
	    ADSP_FASTRPC_FDLIST_MAX * 8u + ADSP_FASTRPC_CRCLIST_MAX * 4u + 4u;
	uint32_t cursor = adsp_fastrpc_align_up(metalen, ADSP_FASTRPC_ALIGN);
	uint32_t total_sz = cursor;
	for (uint32_t i = 0; i < nbufs; i++) {
		if (args[i].len > ADSP_FASTRPC_INVOKE_BUF_SZ) {
			return false;
		}
		if (args[i].len > 0) {
			total_sz = adsp_fastrpc_align_up(total_sz, ADSP_FASTRPC_ALIGN);
			if (total_sz + args[i].len > ADSP_FASTRPC_INVOKE_BUF_SZ) {
				return false;
			}
			total_sz += args[i].len;
		}
	}
	uint32_t aligned_pkt = adsp_fastrpc_align_up(total_sz, ADSP_FASTRPC_PAGE_SIZE);
	if (aligned_pkt > ADSP_FASTRPC_INVOKE_BUF_SZ) {
		return false;
	}

	uint8_t *base = (uint8_t *)(uintptr_t)s->buf_va;
	memset(base, 0, aligned_pkt);

	struct fastrpc_remote_buf *rpra = (struct fastrpc_remote_buf *)(uintptr_t)s->buf_va;
	struct fastrpc_invoke_buf *list = (struct fastrpc_invoke_buf *)(void *)(rpra + nscalars);
	struct fastrpc_phy_page *pages = (struct fastrpc_phy_page *)(void *)(list + nscalars);
	uint64_t sid_hi = ADSP_FASTRPC_SID_HI;

	for (uint32_t i = 0; i < nbufs; i++) {
		uint32_t len = args[i].len;
		rpra[i].len = len;
		list[i].num = len > 0 ? 1u : 0u;
		list[i].pgidx = i;
		if (out_offsets != NULL) {
			out_offsets[i] = 0;
		}
		if (len == 0) {
			continue;
		}
		cursor = adsp_fastrpc_align_up(cursor, ADSP_FASTRPC_ALIGN);
		uint64_t dma = sid_hi | (s->buf_pa + cursor);
		rpra[i].pv = dma;
		pages[i].addr = dma & ~ADSP_FASTRPC_PAGE_MASK;
		pages[i].size = (((dma & ADSP_FASTRPC_PAGE_MASK) + len + ADSP_FASTRPC_PAGE_MASK) &
		    ~ADSP_FASTRPC_PAGE_MASK);
		if (i < ADSP_SC_INBUFS(sc) && args[i].in_data != NULL) {
			memcpy(base + cursor, args[i].in_data, len);
		}
		if (out_offsets != NULL) {
			out_offsets[i] = cursor;
		}
		cursor += len;
	}

	adsp_fastrpc_cache_clean(s->buf_va, aligned_pkt);
	*pkt_size_out = total_sz;
	return true;
}

#include "annibale_adsp_apps_std.inc"

static bool
adsp_sbuf_unpack(const uint8_t *inbufs, uint32_t in_len, uint32_t sc, struct adsp_fastrpc_rev_arg *pra,
    uint32_t *out_req_sz)
{
	uint32_t nin = ADSP_SC_INBUFS(sc);
	uint32_t nout = ADSP_SC_OUTBUFS(sc);
	if (nin + nout > ADSP_FASTRPC_MAX_ARGS || ADSP_SC_INHANDLES(sc) != 0 || ADSP_SC_OUTHANDLES(sc) != 0) {
		return false;
	}
	uint32_t pos = 0;
	for (uint32_t i = 0; i < nin; i++) {
		if (pos + 4u > in_len) {
			return false;
		}
		uint32_t len = 0;
		memcpy(&len, inbufs + pos, 4u);
		pos += 4u;
		pra[i].len = len;
		pra[i].pv = NULL;
		if (len > 0) {
			pos = (pos + 7u) & ~7u;
			if (pos > in_len || len > in_len - pos) {
				return false;
			}
			pra[i].pv = (uint8_t *)(uintptr_t)(inbufs + pos);
			pos += len;
		}
	}
	uint32_t out_total = 0;
	for (uint32_t i = 0; i < nout; i++) {
		if (pos + 4u > in_len) {
			return false;
		}
		uint32_t len = 0;
		memcpy(&len, inbufs + pos, 4u);
		pos += 4u;
		if (len > ADSP_FASTRPC_IO_MAX_BYTES) {
			return false;
		}
		pra[nin + i].len = len;
		pra[nin + i].pv = NULL;
		out_total += 4u;
		if (len > 0) {
			out_total = ((out_total + 7u) & ~7u) + len;
			if (out_total > ADSP_FASTRPC_IO_MAX_BYTES) {
				return false;
			}
		}
	}
	*out_req_sz = out_total;
	return true;
}

static bool
adsp_sbuf_bind_outputs(uint8_t *outbufs, uint32_t out_cap, uint32_t nin, uint32_t nout,
    struct adsp_fastrpc_rev_arg *pra, uint32_t *out_len_used)
{
	uint32_t pos = 0;
	for (uint32_t i = 0; i < nout; i++) {
		uint32_t len = pra[nin + i].len;
		if (pos + 4u > out_cap) {
			return false;
		}
		memcpy(outbufs + pos, &len, 4u);
		pos += 4u;
		pra[nin + i].pv = NULL;
		if (len > 0) {
			pos = (pos + 7u) & ~7u;
			if (pos > out_cap || len > out_cap - pos) {
				return false;
			}
			pra[nin + i].pv = outbufs + pos;
			memset(pra[nin + i].pv, 0, len);
			pos += len;
		}
	}
	*out_len_used = pos;
	return true;
}

static int32_t
adsp_fastrpc_handle_remotectl(uint32_t sc, struct adsp_fastrpc_rev_arg *pra)
{
	uint32_t op = ADSP_SC_METHOD(sc);
	uint32_t nin = ADSP_SC_INBUFS(sc);
	uint32_t nout = ADSP_SC_OUTBUFS(sc);

	if (op == 0u && nin == 2u && nout == 2u && pra[0].len >= 8u && pra[nin].len >= 8u) {
		uint32_t slen = 0;
		memcpy(&slen, pra[0].pv, 4u);
		if (!adsp_sbuf_str_ok(&pra[1], slen)) {
			return EINVAL;
		}
		const char *uri = (const char *)pra[1].pv;
		size_t uri_len = strlen(uri);
		int32_t h = 0, err = 0;
		if (strnstr(uri, "apps_std", uri_len) != NULL) {
			h = (int32_t)ADSP_FASTRPC_REV_APPS_STD;
		} else if (strnstr(uri, "adspmsgd_apps", uri_len) != NULL) {
			h = (int32_t)ADSP_FASTRPC_REV_ADSPMSGD;
		} else {
			err = ENOENT;
			adsp_fastrpc_log_missing("remotectl_open", uri, ENOENT);
		}
		memcpy(pra[nin].pv, &h, 4u);
		memcpy(pra[nin].pv + 4u, &err, 4u);
		return 0;
	}
	if (op == 1u && nin == 1u && nout == 2u && pra[nin].len >= 4u) {
		int32_t err = 0;
		memcpy(pra[nin].pv, &err, 4u);
		return 0;
	}
	return ENOSYS;
}

static int32_t
adsp_fastrpc_dispatch_rev(uint32_t handle, uint32_t sc, const uint8_t *inbufs, uint32_t in_len,
    uint8_t *outbufs, uint32_t out_cap, uint32_t *out_len_used)
{
	struct adsp_fastrpc_rev_arg pra[ADSP_FASTRPC_MAX_ARGS];
	uint32_t out_req = 0;
	*out_len_used = 0;
	memset(pra, 0, sizeof(pra));

	if (!adsp_sbuf_unpack(inbufs, in_len, sc, pra, &out_req)) {
		return EINVAL;
	}
	if (out_req > 0 && !adsp_sbuf_bind_outputs(outbufs, out_cap, ADSP_SC_INBUFS(sc),
	    ADSP_SC_OUTBUFS(sc), pra, out_len_used)) {
		return ENOMEM;
	}
	if (handle == ADSP_FASTRPC_REV_REMOTECTL) {
		return adsp_fastrpc_handle_remotectl(sc, pra);
	}
	if (handle == ADSP_FASTRPC_REV_APPS_STD) {
		return adsp_fastrpc_handle_apps_std(handle, sc, pra);
	}
	if (handle == ADSP_FASTRPC_REV_ADSPMSGD) {
		return 0;
	}
	say("fastrpc: reverse handle %#x method %u not served -> ENOENT\n", handle, ADSP_SC_METHOD(sc));
	return ENOENT;
}

#endif /* _ANNIBALE_ADSP_FASTRPC_RPC_INC_ */
