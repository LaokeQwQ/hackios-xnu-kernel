/*
 * The SoCCP: part of annibale_adsp.c, whose loader and shared memory it uses.
 *
 * A small RISC-V processor on the system's bus (aggregator 2), there for power delivery and the display's writeback.
 * Nothing here needs it, but the chip cannot sleep without it: the boot firmware leaves it off without ever having
 * started it, and in that state it does not let go of the bus. Once the last vote for the bus is gone the
 * always-on processor waits for that for good, and no vote is answered again, not even the one that brings the
 * processors back. The vendor's kernel starts it (drivers/remoteproc/qcom_q6v5_pas.c, sun_soccp_resource); with nobody
 * asking for it, its firmware puts itself to sleep (D3), and then the bus can go.
 *
 * Until it has been seen asleep the chip does not sleep as a whole. Boot-arg soccp=0 leaves it off.
 */
#define SOCCP_MEMORY            0x9ec00000u     /* soccp_region of the device tree */
#define SOCCP_MEMORY_SIZE       0x00180000u
#define SOCCP_PAS               51u
#define SOCCP_STATE_PHYS        0x01fda000UL    /* soccp-tcsr */
#define SOCCP_D0                (1u << 1)
#define SOCCP_D1                (1u << 2)
#define SOCCP_D3                (1u << 3)
#define SOCCP_HOST              19u             /* of the shared memory */
#define SOCCP_SMP2P_OURS        616u
#define SOCCP_SMP2P_THEIRS      617u
#define IPCC_CLIENT_SOCCP       46u
#define SOCCP_START_MS          5000u
#define SOCCP_RAILS             64u             /* cx-uV-uA, mx-uV-uA: low SVS */

static char soccp_text[96] = "not started";

/* A firmware of one file: its headers and its hashes, as TrustZone wants them, and its segments. */
static bool
fw_load_mbn(const char *name, uint32_t region_base, uint32_t region_size, struct fw_image *fw, uint8_t **file, uint64_t *size)
{
	uint8_t *data;
	uint32_t count, highest = 0, headers = 0, hashes = 0, hashes_at = 0;
	struct elf_segment seg;

	bzero(fw, sizeof(*fw));
	*file = NULL;
	if (!annibale_ufs_fat16_fw_read(name, size, NULL, 0) || *size < 52 + 32 || *size > region_size ||
	    (data = kalloc_data(*size, Z_WAITOK)) == NULL) {
		return false;
	}
	*file = data;
	if (!annibale_ufs_fat16_fw_read(name, size, data, *size) || memcmp(data, "\177ELF\1", 5) != 0) {
		return false;
	}
	count = (uint32_t)(data[44] | data[45] << 8);
	if (count > MAX_SEGMENTS || 52 + 32 * (uint64_t)count > *size) {
		return false;
	}
	for (uint32_t i = 0; i < count; i++) {
		memcpy(&seg, data + 52 + 32 * i, sizeof(seg));
		if ((uint64_t)seg.offset + seg.file_size > *size) {
			return false;
		}
		if (i == 0) {
			headers = seg.file_size;
		} else if (MDT_HASH(seg.flags)) {
			hashes = seg.file_size;
			hashes_at = seg.offset;
		} else if (seg.type == 1 && seg.memory_size != 0) {
			if (seg.paddr < region_base || seg.file_size > seg.memory_size || MDT_RELOCATABLE(seg.flags) ||
			    (uint64_t)(seg.paddr - region_base) + seg.memory_size > region_size) {
				return false;
			}
			fw->segment[fw->segments].at = seg.paddr - region_base;
			fw->segment[fw->segments].file_size = seg.file_size;
			fw->segment[fw->segments].memory_size = seg.memory_size;
			fw->segment[fw->segments].seg_idx = i;
			fw->segment[fw->segments++].file = data + seg.offset;
			highest = MAX(highest, seg.paddr - region_base + seg.memory_size);
		}
	}
	if (headers == 0 || hashes == 0 || headers + (uint64_t)hashes > PAGE_SIZE * 4 || fw->segments == 0) {
		return false;
	}
	uint8_t *header = kalloc_data(headers + hashes, Z_WAITOK);
	if (header == NULL) {
		return false;
	}
	memcpy(header, data, headers);
	memcpy(header + headers, data + hashes_at, hashes);
	fw->header = header;
	fw->header_size = headers + hashes;
	fw->from_root = true;
	fw->fixed = true;
	fw->size = (highest + 0xfffu) & ~0xfffu;
	return true;
}

static bool
soccp_votes(bool on)
{
	bool cx = annibale_rpmh_arc_request(ANNIBALE_RPMH_CLIENT_SOCCP, "cx.lvl", on ? SOCCP_RAILS : 0);
	bool mx = annibale_rpmh_arc_request(ANNIBALE_RPMH_CLIENT_SOCCP, "mx.lvl", on ? SOCCP_RAILS : 0);
	bool bus = annibale_rpmh_bcm_request(ANNIBALE_RPMH_CLIENT_SOCCP, "SN3", 0, on ? 1u : 0, false);

	return cx && mx && bus;
}

static void
soccp_thread(__unused void *arg, __unused wait_result_t w)
{
	vm_offset_t state = ml_io_map(SOCCP_STATE_PHYS, 4);
	struct fw_image fw = {0};
	uint8_t *file = NULL;
	uint64_t size = 0, answer = 0;
	uint32_t before = state != 0 ? mmio_rd(state) : 0, now = before, sz = 0, at;
	const char *problem = NULL;
	unsigned ms = 0;
	int rc = 0;

	for (unsigned wait = 0; wait < 300 && !adsp_hw_up; wait++) {
		sleep_ms(100);                  /* one image at a time for TrustZone */
	}
	if (state == 0) {
		problem = "its state cannot be read";
	} else if (before & SOCCP_D3) {
		problem = "asleep already";
	} else if (!fw_load_mbn("soccp.mbn", SOCCP_MEMORY, SOCCP_MEMORY_SIZE, &fw, &file, &size)) {
		problem = "no firmware";
	} else {
		smp2p_open(SOCCP_HOST, SOCCP_SMP2P_OURS, IPCC_CLIENT_SOCCP);
		if (!soccp_votes(true)) {
			problem = "votes refused";
		} else if (!pas_stage_and_setup("soccp", SOCCP_PAS, SOCCP_MEMORY, SOCCP_MEMORY_SIZE, &fw)) {
			problem = "firmware refused";
		} else if ((rc = scm_pas_call(SCM_PAS_AUTH_AND_RESET, 1u, SOCCP_PAS, 0, 0, &answer)) != 0 || answer != 0) {
			problem = "start refused";
		} else {
			for (; ms < SOCCP_START_MS && !((now = mmio_rd(state)) & SOCCP_D3); ms++) {
				sleep_ms(1);
			}
			problem = (now & SOCCP_D3) ? "asleep" : "awake";
		}
		(void)soccp_votes(false);
	}
	if (now & SOCCP_D3) {
		annibale_busy(ANNIBALE_BUSY_SOCCP, false);
	}
	at = smem_item_of(SOCCP_HOST, SOCCP_SMP2P_THEIRS, &sz);
	snprintf(soccp_text, sizeof(soccp_text), "%s: state %#x after %u ms, was %#x (%d/%llu, %llu bytes, item %#x/%u)", problem,
	    now, ms, before, rc, answer, size, at, sz);
	say("SoCCP %s\n", soccp_text);
	fw_release(&fw);
	if (file != NULL) {
		kfree_data(file, size);
	}
	thread_terminate(current_thread());
}

static void
soccp_start(void)
{
	uint32_t wanted = 1;
	thread_t th;

	(void)PE_parse_boot_argn("soccp", &wanted, sizeof(wanted));
	if (wanted != 0 && kernel_thread_start(soccp_thread, NULL, &th) == KERN_SUCCESS) {
		thread_set_thread_name(th, "annibale-soccp");
		thread_deallocate(th);
	}
}

SYSCTL_DECL(_kern_annibale);
SYSCTL_STRING(_kern_annibale, OID_AUTO, soccp, CTLFLAG_RD | CTLFLAG_LOCKED, soccp_text, sizeof(soccp_text), "the SoCCP's start");
