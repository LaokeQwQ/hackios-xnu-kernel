/*
 * SM8750 (annibale) gem_noc SH1 QoS inspection and opt-in boot programming
 * for annibale_cpufreq.c (which includes this under #ifdef KERNEL).
 *
 * Register provenance:
 *   - docs/analysis/data/annibale.dts.gz: gem_noc: interconnect@24100000
 *     (reg = <0x24100000 0x14b080>, no qcom,skip-qos, no extra clocks).
 *   - MiCode/Xiaomi_Kernel_OpenSource@f66f8c8bcbe3:
 *       drivers/interconnect/qcom/sun.c (sun_gem_noc, gem_noc_nodes, bcm_sh1)
 *       drivers/interconnect/qcom/qnoc-qos.c (QOSGEN_OFF_MAINCTL_LO = 0x8,
 *       QOS_SLV_URG_MSG_EN_SHFT = 3, QOS_DFLT_PRIO_SHFT = 4 / MASK = 0x7,
 *       QOS_DISABLE_SHIFT = 24)
 *       drivers/interconnect/qcom/icc-rpmh.c (enable_qos_deps / disable_qos_deps)
 *
 * Safety guarantees:
 *   - Default boot (gemnoc_qos omitted or != 1) performs zero MMIO maps, reads,
 *     writes, or RPMh calls.
 *   - Opt-in boot-arg gemnoc_qos=1 (annibale only) updates only GEMNOC_QOS_CTRL_MASK
 *     (0x01000078) on whitelisted bcm_sh1 MAINCTL_LO ports whose live value differs
 *     from qnoc-sun, preserving all other hardware bits (such as reset bit 17) and
 *     verifying every written port by read-back.
 *   - Sysctl kern.annibale.gemnoc_qos is strictly on-demand, root-only, and
 *     read-only (write32 = NULL, const volatile uint32_t *).
 *   - Covers only the 9 bcm_sh1 QoS nodes (13 ports). Excludes qnm_ubwc_p
 *     (bcm_ubw0, withdrawn in annibale_rpmh_sleep.inc) and qnm_lpass_gemnoc
 *     (outside bcm_sh1) so no unclocked/power-gated domain is touched.
 *   - Acquires SH1 via ANNIBALE_RPMH_CLIENT_APPS (keepalive = false) before any
 *     MMIO access and unconditionally releases it after a full DSB.
 */
#ifndef ANNIBALE_CPUFREQ_GEMNOC_INC
#define ANNIBALE_CPUFREQ_GEMNOC_INC

#define GEMNOC_PHYS             0x24100000UL
#define GEMNOC_SIZE             0x0014b080UL
#define GEMNOC_PAGE_BYTES       0x4000UL
#define GEMNOC_MAX_PAGES        8u

#define GEMNOC_QOS_MAINCTL_LO   0x08u
#define GEMNOC_QOS_URG_SHIFT    3u
#define GEMNOC_QOS_URG_MASK     0x1u
#define GEMNOC_QOS_PRIO_SHIFT   4u
#define GEMNOC_QOS_PRIO_MASK    0x7u
#define GEMNOC_QOS_DIS_SHIFT    24u
#define GEMNOC_QOS_DIS_MASK     0x1u
#define GEMNOC_QOS_CTRL_MASK    \
	((GEMNOC_QOS_DIS_MASK << GEMNOC_QOS_DIS_SHIFT) | \
	 (GEMNOC_QOS_PRIO_MASK << GEMNOC_QOS_PRIO_SHIFT) | \
	 (GEMNOC_QOS_URG_MASK << GEMNOC_QOS_URG_SHIFT))

_Static_assert(GEMNOC_QOS_CTRL_MASK == 0x01000078u, "QNoC v4 MAINCTL_LO QoS mask");

struct gemnoc_qos_port {
	const char *name;
	uint32_t    offset;
	uint8_t     exp_prio;
	uint8_t     exp_urg;
	uint8_t     exp_dis;
	bool        is_gpu;
};

/* All 9 bcm_sh1 QoS nodes (13 ports) from MiCode sun.c; GPU ports listed first. */
static const struct gemnoc_qos_port gemnoc_qos_ports[] = {
	{ "qnm_gpu0",     0x031000u, 0u, 1u, 1u, true  },
	{ "qnm_gpu1",     0x0b1000u, 0u, 1u, 1u, true  },
	{ "alm_gpu_tcu",  0x13d000u, 1u, 0u, 1u, true  },
	{ "alm_sys_tcu",  0x13f000u, 6u, 0u, 1u, false },
	{ "qnm_mnoc_hf0", 0x033000u, 0u, 1u, 0u, false },
	{ "qnm_mnoc_hf1", 0x0b3000u, 0u, 1u, 0u, false },
	{ "qnm_mnoc_sf0", 0x035000u, 0u, 1u, 0u, false },
	{ "qnm_mnoc_sf1", 0x0b5000u, 0u, 1u, 0u, false },
	{ "qnm_nsp0",     0x037000u, 0u, 1u, 1u, false },
	{ "qnm_nsp1",     0x0b7000u, 0u, 1u, 1u, false },
	{ "qnm_pcie",     0x143000u, 2u, 1u, 0u, false },
	{ "xm_gic",       0x145000u, 4u, 0u, 1u, false },
	{ "qnm_snoc_sf",  0x147000u, 0u, 1u, 0u, false },
};

#define GEMNOC_QOS_PORTS        (sizeof(gemnoc_qos_ports) / sizeof(gemnoc_qos_ports[0]))
_Static_assert(GEMNOC_QOS_PORTS == 13u, "bcm_sh1 gem_noc QoS port count");

struct gemnoc_qos_snapshot {
	uint32_t raw[GEMNOC_QOS_PORTS];
	uint32_t matched;
	uint32_t diff;
	uint32_t gpu_matched;
	uint32_t gpu_total;
	bool     sh1_released;
};

struct gemnoc_qos_apply_result {
	uint32_t written;
	uint32_t already;
	uint32_t verified;
	uint32_t mismatch;
	bool     sh1_released;
};

struct gemnoc_qos_ops {
	void *ctx;
	bool (*sh1_set)(void *ctx, bool on);
	bool (*read32)(void *ctx, uint64_t phys, uint32_t *out);
	bool (*write32)(void *ctx, uint64_t phys, uint32_t val); /* NULL on read-only paths */
};

static inline uint32_t
gemnoc_qos_expected_bits(const struct gemnoc_qos_port *p)
{
	return (((uint32_t)(p->exp_dis & GEMNOC_QOS_DIS_MASK)) << GEMNOC_QOS_DIS_SHIFT) |
	    (((uint32_t)(p->exp_prio & GEMNOC_QOS_PRIO_MASK)) << GEMNOC_QOS_PRIO_SHIFT) |
	    (((uint32_t)(p->exp_urg & GEMNOC_QOS_URG_MASK)) << GEMNOC_QOS_URG_SHIFT);
}

static inline void
gemnoc_qos_decode(uint32_t raw, uint32_t *prio, uint32_t *urg, uint32_t *dis)
{
	if (prio != NULL) {
		*prio = (raw >> GEMNOC_QOS_PRIO_SHIFT) & GEMNOC_QOS_PRIO_MASK;
	}
	if (urg != NULL) {
		*urg = (raw >> GEMNOC_QOS_URG_SHIFT) & GEMNOC_QOS_URG_MASK;
	}
	if (dis != NULL) {
		*dis = (raw >> GEMNOC_QOS_DIS_SHIFT) & GEMNOC_QOS_DIS_MASK;
	}
}

static inline bool
gemnoc_qos_matches(const struct gemnoc_qos_port *p, uint32_t raw)
{
	return (raw & GEMNOC_QOS_CTRL_MASK) == gemnoc_qos_expected_bits(p);
}

static inline bool
gemnoc_qos_phys_is_allowed(uint64_t phys)
{
	for (size_t i = 0; i < GEMNOC_QOS_PORTS; i++) {
		uint64_t allowed = GEMNOC_PHYS + (uint64_t)gemnoc_qos_ports[i].offset + GEMNOC_QOS_MAINCTL_LO;
		if (phys == allowed) {
			return true;
		}
	}
	return false;
}

static int
gemnoc_qos_capture(const struct gemnoc_qos_ops *ops, struct gemnoc_qos_snapshot *snap)
{
	int err = 0;

	if (ops == NULL || ops->sh1_set == NULL || ops->read32 == NULL || snap == NULL) {
		return EINVAL;
	}
	memset(snap, 0, sizeof(*snap));
	if (!ops->sh1_set(ops->ctx, true)) {
		return EIO;
	}
	for (size_t i = 0; i < GEMNOC_QOS_PORTS; i++) {
		const struct gemnoc_qos_port *p = &gemnoc_qos_ports[i];
		uint64_t reg_off = (uint64_t)p->offset + GEMNOC_QOS_MAINCTL_LO;
		uint32_t val = 0;

		if (reg_off + 4u > GEMNOC_SIZE) {
			err = EINVAL;
			break;
		}
		if (!ops->read32(ops->ctx, GEMNOC_PHYS + reg_off, &val)) {
			err = ENOMEM;
			break;
		}
		snap->raw[i] = val;
		if (p->is_gpu) {
			snap->gpu_total++;
		}
		if (gemnoc_qos_matches(p, val)) {
			snap->matched++;
			if (p->is_gpu) {
				snap->gpu_matched++;
			}
		} else {
			snap->diff++;
		}
	}
#if defined(__aarch64__) && defined(KERNEL)
	__builtin_arm_dsb(0xf);
#endif
	snap->sh1_released = ops->sh1_set(ops->ctx, false);
	return err;
}

static int
gemnoc_qos_apply(const struct gemnoc_qos_ops *ops, struct gemnoc_qos_apply_result *res)
{
	int err = 0;

	if (ops == NULL || ops->sh1_set == NULL || ops->read32 == NULL || ops->write32 == NULL || res == NULL) {
		return EINVAL;
	}
	memset(res, 0, sizeof(*res));
	if (!ops->sh1_set(ops->ctx, true)) {
		return EIO;
	}
	for (size_t i = 0; i < GEMNOC_QOS_PORTS; i++) {
		const struct gemnoc_qos_port *p = &gemnoc_qos_ports[i];
		uint64_t reg_off = (uint64_t)p->offset + GEMNOC_QOS_MAINCTL_LO;
		uint64_t phys = GEMNOC_PHYS + reg_off;
		uint32_t before = 0, desired = 0, after = 0;

		if (reg_off + 4u > GEMNOC_SIZE) {
			err = EINVAL;
			break;
		}
		if (!ops->read32(ops->ctx, phys, &before)) {
			err = ENOMEM;
			break;
		}
		desired = (before & ~GEMNOC_QOS_CTRL_MASK) | gemnoc_qos_expected_bits(p);
		if (desired == before) {
			res->already++;
			continue;
		}
		if (!ops->write32(ops->ctx, phys, desired)) {
			err = ENOMEM;
			break;
		}
		res->written++;
		if (!ops->read32(ops->ctx, phys, &after)) {
			err = ENOMEM;
			break;
		}
		if (gemnoc_qos_matches(p, after)) {
			res->verified++;
		} else {
			res->mismatch++;
		}
	}
#if defined(__aarch64__) && defined(KERNEL)
	__builtin_arm_dsb(0xf);
#endif
	res->sh1_released = ops->sh1_set(ops->ctx, false);
	return err;
}

static size_t
gemnoc_qos_appendf(char *buf, size_t at, size_t cap, const char *fmt, ...) __printflike(4, 5);

static size_t
gemnoc_qos_appendf(char *buf, size_t at, size_t cap, const char *fmt, ...)
{
	va_list ap;
	int wanted;

	if (cap == 0 || at >= cap - 1u) {
		return cap == 0 ? 0u : cap - 1u;
	}
	va_start(ap, fmt);
	wanted = vsnprintf(buf + at, cap - at, fmt, ap);
	va_end(ap);
	if (wanted <= 0) {
		return at;
	}
	return (size_t)wanted >= cap - 1u - at ? cap - 1u : at + (size_t)wanted;
}

static size_t
gemnoc_qos_format(const struct gemnoc_qos_snapshot *snap, char *buf, size_t cap)
{
	size_t at = 0;

	if (buf == NULL || cap == 0) {
		return 0;
	}
	buf[0] = '\0';
	if (snap == NULL) {
		return 0;
	}
	at = gemnoc_qos_appendf(buf, at, cap,
	    "gem_noc base=0x%08lx mask=0x%08x ports=%zu match=%02u diff=%02u gpu=%u/%u sh1_rel=%u\n",
	    (unsigned long)GEMNOC_PHYS, GEMNOC_QOS_CTRL_MASK, (size_t)GEMNOC_QOS_PORTS,
	    snap->matched, snap->diff, snap->gpu_matched, snap->gpu_total,
	    snap->sh1_released ? 1u : 0u);
	for (size_t i = 0; i < GEMNOC_QOS_PORTS; i++) {
		const struct gemnoc_qos_port *p = &gemnoc_qos_ports[i];
		uint32_t raw = snap->raw[i];
		uint32_t prio = 0, urg = 0, dis = 0;
		uint64_t phys = GEMNOC_PHYS + (uint64_t)p->offset + GEMNOC_QOS_MAINCTL_LO;

		gemnoc_qos_decode(raw, &prio, &urg, &dis);
		at = gemnoc_qos_appendf(buf, at, cap,
		    "%s 0x%08llx raw=0x%08x p=%u u=%u d=%u exp=%u/%u/%u ok=%u\n",
		    p->name, (unsigned long long)phys, raw, prio, urg, dis,
		    (unsigned)p->exp_prio, (unsigned)p->exp_urg, (unsigned)p->exp_dis,
		    gemnoc_qos_matches(p, raw) ? 1u : 0u);
	}
	return at;
}

#ifdef KERNEL

static LCK_GRP_DECLARE(gemnoc_qos_lck_grp, "annibale-gemnoc-qos");
static LCK_MTX_DECLARE(gemnoc_qos_lock, &gemnoc_qos_lck_grp);
static struct {
	uint64_t    phys;
	vm_offset_t va;
} gemnoc_qos_pages[GEMNOC_MAX_PAGES];

/* Caller holds gemnoc_qos_lock. Maps only distinct 16 KiB pages lazily and permanently. */
static vm_offset_t
gemnoc_qos_map_reg_locked(uint64_t phys)
{
	uint64_t page;

	if (phys < GEMNOC_PHYS || phys + 4u > GEMNOC_PHYS + GEMNOC_SIZE || (phys & 3u) != 0) {
		return 0;
	}
	page = phys & ~(uint64_t)(GEMNOC_PAGE_BYTES - 1u);
	for (unsigned i = 0; i < GEMNOC_MAX_PAGES; i++) {
		if (gemnoc_qos_pages[i].va == 0) {
			vm_offset_t va = ml_io_map((vm_offset_t)page, GEMNOC_PAGE_BYTES);
			if (va == 0) {
				return 0;
			}
			gemnoc_qos_pages[i].phys = page;
			gemnoc_qos_pages[i].va = va;
		}
		if (gemnoc_qos_pages[i].phys == page) {
			return gemnoc_qos_pages[i].va + (vm_offset_t)(phys - page);
		}
	}
	return 0;
}

static bool
gemnoc_qos_mmio_read32(__unused void *ctx, uint64_t phys, uint32_t *out)
{
	vm_offset_t va;

	if (out == NULL) {
		return false;
	}
	va = gemnoc_qos_map_reg_locked(phys);
	if (va == 0) {
		return false;
	}
	*out = *(const volatile uint32_t *)va;
	return true;
}

static bool
gemnoc_qos_mmio_write32(__unused void *ctx, uint64_t phys, uint32_t val)
{
	vm_offset_t va;

	if (!gemnoc_qos_phys_is_allowed(phys)) {
		return false;
	}
	va = gemnoc_qos_map_reg_locked(phys);
	if (va == 0) {
		return false;
	}
	*(volatile uint32_t *)va = val;
	__builtin_arm_dsb(0xf);
	return true;
}

static bool
gemnoc_qos_sh1_set(__unused void *ctx, bool on)
{
	return annibale_rpmh_bcm_request(ANNIBALE_RPMH_CLIENT_APPS, "SH1", 0u, on ? 1u : 0u, false);
}

static void
gemnoc_qos_apply_boot(void)
{
	uint32_t wanted = 0;
	struct gemnoc_qos_ops ops = {
		.ctx = NULL,
		.sh1_set = gemnoc_qos_sh1_set,
		.read32 = gemnoc_qos_mmio_read32,
		.write32 = gemnoc_qos_mmio_write32,
	};
	struct gemnoc_qos_apply_result res;
	int err;

	if (!annibale_platform_is_annibale() ||
	    !PE_parse_boot_argn("gemnoc_qos", &wanted, sizeof(wanted)) || wanted != 1u) {
		return;
	}
	lck_mtx_lock(&gemnoc_qos_lock);
	err = gemnoc_qos_apply(&ops, &res);
	lck_mtx_unlock(&gemnoc_qos_lock);
	tell("gemnoc_qos: applied=%u already=%u verified=%u mismatch=%u sh1_rel=%u err=%d\n",
	    res.written, res.already, res.verified, res.mismatch, res.sh1_released ? 1u : 0u, err);
}

static int
gemnoc_qos_sysctl SYSCTL_HANDLER_ARGS
{
	struct gemnoc_qos_ops ops = {
		.ctx = NULL,
		.sh1_set = gemnoc_qos_sh1_set,
		.read32 = gemnoc_qos_mmio_read32,
		.write32 = NULL,
	};
	struct gemnoc_qos_snapshot snap;
	char text[1280];
	size_t used;
	int err;

	if (suser(kauth_cred_get(), NULL) != 0 || req->newptr != USER_ADDR_NULL) {
		return EPERM;
	}
	if (!annibale_platform_is_annibale()) {
		return ENODEV;
	}
	lck_mtx_lock(&gemnoc_qos_lock);
	err = gemnoc_qos_capture(&ops, &snap);
	lck_mtx_unlock(&gemnoc_qos_lock);
	if (err != 0) {
		return err;
	}
	used = gemnoc_qos_format(&snap, text, sizeof(text));
	return SYSCTL_OUT(req, text, used + 1u);
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, gemnoc_qos, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, gemnoc_qos_sysctl, "A",
    "On-demand root-only read-only SM8750 gem_noc SH1 QoS MAINCTL_LO snapshot");

#endif /* KERNEL */

#endif /* ANNIBALE_CPUFREQ_GEMNOC_INC */
