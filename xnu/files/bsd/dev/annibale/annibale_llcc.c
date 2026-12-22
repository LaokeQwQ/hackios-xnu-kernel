/*
 * The SM8750's last level cache controller (LLCC): 8 MB in front of the memory, shared by the processors,
 * the GPU, the modem, the display and the rest. Which of them may keep how much of it, and whose lines go
 * first, is a table the operating system writes (device tree qcom,sun-llcc; Linux drivers/soc/qcom/
 * llcc-qcom.c; the table is the phone's own kernel's, MiCode sun_data), one entry a slice (SCID). Slices a client turns on itself -- the modem's, the
 * GPU's -- take these attributes from then on, so the table has to be there before they start.
 *
 * Boot-arg llcc=2 writes it and turns the processors' slices on, 1 only writes it, 0 leaves what the bootloader left. kern.annibale.llcc shows the slices in use.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>
#include <sys/annibale_llcc.h>
#include <sys/param.h>
#include <sys/sysctl.h>
#include <sys/systm.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void annibale_tl(const char *format, ...) __printflike(1, 2);

SYSCTL_DECL(_kern_annibale);

/* Device tree cache-controller@24800000: bank 0 for reading, all banks for writing, and the banks' AND for waiting */
#define LLCC_BANK0_PHYS         0x24800000UL
#define LLCC_ALL_PHYS           0x26800000UL
#define LLCC_AND_PHYS           0x26c00000UL
#define LLCC_SIZE               0x00065000UL

/* Per slice, a page each */
#define TRP_ACT_CTRL(n)         ((n) * 0x1000u)
#define TRP_STATUS(n)           ((n) * 0x1000u + 4u)
#define TRP_ACT_CLEAR(n)        ((n) * 0x1000u + 8u)
#define ACT_TRIGGER             0x1u
#define ACT_ACTIVATE            0x2u
#define STATUS_INACTIVE         0x2u            /* (Linux: DEACTIVATE, clear once the activation took) */
#define STATUS_COMPLETE         0x10u

/* llcc_v6_reg_offset */
#define TRP_RESERVED_WAYS(n)    (0x41000u + 64u * (n))
#define TRP_BONUS_WAYS(n)       (0x41008u + 64u * (n))
#define TRP_ATTRIBUTES(n)       (0x41010u + 64u * (n))
#define TRP_CAPACITY(n)         (0x41014u + 64u * (n))  /* in 64-byte lines of one bank */
#define ATTR_FIXED_SIZE         (1u << 8)
#define ATTR_PRIORITY(n)        ((n) << 12)
#define ATTR_PARENT(n)          ((n) << 16 | 1u << 24)
#define COMMON_VERSION          0x64000u
#define COMMON_STATUS0          0x6400cu        /* [31:28]: banks */
#define LLCC_VERSION_6          0x06000000u
#define LLCC_SLICES             36u

/* One bit a slice, two words each */
static const uint32_t llcc_flag_registers[] = {
	0x42008,        /* LLCC_STALE */
	0x42028,        /* LLCC_ONE_WAY */
	0x42030,        /* LLCC_OVERCAP */
	0x42080,        /* LLCC_WRITES */
	0x42088,        /* LLCC_WRITES_CACHEABLE */
	0x42010, 0x42018, 0x42020, 0x42038, 0x42040,     /* (used by no slice of this chip) */
};
#define LLCC_STALE              0x01u
#define LLCC_ONE_WAY            0x02u
#define LLCC_OVERCAP   0x04u
#define LLCC_WRITES             0x08u
#define LLCC_WRITES_CACHEABLE   0x10u
#define LLCC_FLAGS              5u
#define LLCC_AT_BOOT            0x80u           /* on from here; the others are for their users to turn on */

#define LLCC_ISLAND1            12u

static const struct llcc_slice {
	const char *name;
	uint8_t     slice, priority, mode, flags, parent;
	bool        fixed;
	uint16_t    kb;
	uint32_t    ways;           /* that it may take; ISLAND1's are its own alone */
} llcc_slices[] = {
	{ "CPUSS", 1, 1, 0, LLCC_AT_BOOT | LLCC_WRITES, 0, false, 5120, ~0u },
	{ "MDMHPFX", 24, 5, 0, 0, 0, true, 1024, ~0u },
	{ "VIDSC0", 2, 4, 0, 0, 0, true, 512, ~0u },
	{ "AUDIO", 35, 1, 0, 0, 0, true, 512, ~0u },
	{ "MDMHPGRW", 25, 5, 0, 0, 0, false, 1024, ~0u },
	{ "MODHW", 26, 1, 0, 0, 0, true, 1024, ~0u },
	{ "CMPT", 34, 1, 0, 0, 0, true, 4096, ~0u },
	{ "GPUHTW", 11, 1, 0, 0, 0, true, 512, ~0u },
	{ "GPU", 9, 1, 0, LLCC_WRITES | LLCC_WRITES_CACHEABLE, 0, true, 5632, ~0u },
	{ "MMUHWT", 18, 1, 0, LLCC_AT_BOOT, 0, true, 768, ~0u },
	{ "DISP", 16, 1, 2, LLCC_STALE, 0, true, 7168, ~0u },
	{ "VIDFW", 17, 4, 0, 0, 0, true, 0, ~0u },
	{ "CAMFW", 20, 4, 0, 0, 0, true, 0, ~0u },
	{ "MDMPNG", 27, 5, 0, 0, 0, true, 256, 0xf0000000u },
	{ "AUDHW", 22, 1, 0, 0, 0, true, 512, ~0u },
	{ "CVP", 8, 5, 0, LLCC_OVERCAP, 33, true, 800, ~0u },
	{ "MODPE", 29, 1, 0, LLCC_ONE_WAY, 0, true, 256, 0xf0000000u },
	{ "WRCACHE", 31, 1, 0, LLCC_AT_BOOT, 0, true, 512, ~0u },
	{ "CVPFW", 19, 4, 0, 0, 0, true, 64, ~0u },
	{ "CMPTHCP", 15, 4, 0, 0, 0, true, 256, ~0u },
	{ "LCPDARE", 30, 5, 0, LLCC_AT_BOOT | LLCC_ONE_WAY, 0, true, 128, ~0u },
	{ "AENPU", 3, 1, 2, 0, 0, true, 3072, ~0u },
	{ "ISLAND1", LLCC_ISLAND1, 7, 0, 0, 0, true, 7936, 0x7fffffffu },
	{ "DISP_WB", 23, 4, 0, 0, 0, true, 512, ~0u },
	{ "VIDVSP", 4, 4, 0, 0, 0, true, 256, ~0u },
	{ "VIDDEC", 5, 4, 2, LLCC_OVERCAP, 33, true, 6144, ~0u },
	{ "CAMOFE", 33, 4, 0, LLCC_STALE | LLCC_OVERCAP, 33, true, 6144, ~0u },
	{ "CAMRTIP", 13, 4, 0, LLCC_STALE | LLCC_OVERCAP, 33, true, 1024, ~0u },
	{ "CAMSRTIP", 14, 4, 0, LLCC_STALE | LLCC_OVERCAP, 33, true, 6144, ~0u },
	{ "CAMRTRF", 7, 3, 0, LLCC_STALE | LLCC_OVERCAP, 33, true, 3584, ~0u },
	{ "CAMSRTRF", 21, 1, 0, LLCC_STALE | LLCC_OVERCAP, 33, true, 6144, ~0u },
	{ "CPUSSMPAM", 6, 1, 0, LLCC_AT_BOOT | LLCC_WRITES, 0, true, 2048, ~0u },
};
#define LLCC_TABLE              (sizeof(llcc_slices) / sizeof(llcc_slices[0]))

static LCK_GRP_DECLARE(llcc_lck_grp, "annibale-llcc");
static LCK_MTX_DECLARE(llcc_lock, &llcc_lck_grp);
static vm_offset_t llcc_bank0, llcc_all, llcc_and;
static bool llcc_written;
static uint64_t llcc_on;                /* the slices turned on from here */
static uint32_t llcc_wanted = 2;

static uint32_t
llcc_rd(vm_offset_t base, uint32_t offset)
{
	return *(volatile uint32_t *) (base + offset);
}

static void
llcc_wr(uint32_t offset, uint32_t value)
{
	*(volatile uint32_t *) (llcc_all + offset) = value;
	__builtin_arm_dsb(0xf);
}

static bool
llcc_map(void)
{
	if (llcc_bank0 == 0) {
		llcc_bank0 = ml_io_map(LLCC_BANK0_PHYS, round_page(LLCC_SIZE));
		llcc_all = ml_io_map(LLCC_ALL_PHYS, round_page(LLCC_SIZE));
		llcc_and = ml_io_map(LLCC_AND_PHYS, round_page(LLCC_SIZE));
	}
	return llcc_bank0 != 0 && llcc_all != 0 && llcc_and != 0 && llcc_rd(llcc_bank0, COMMON_VERSION) >= LLCC_VERSION_6;
}


/* llcc_update_act_ctrl(): the slice's trigger, then all banks' answer. The lock is held. */
static bool
llcc_activate_locked(uint32_t slice)
{
	bool done = false;

	llcc_wr(TRP_ACT_CTRL(slice), ACT_ACTIVATE | ACT_TRIGGER);
	llcc_wr(TRP_ACT_CTRL(slice), ACT_ACTIVATE);
	for (unsigned i = 0; i < 100 && !done; i++) {
		done = (llcc_rd(llcc_and, TRP_STATUS(slice)) & STATUS_COMPLETE) != 0 &&
		    (llcc_rd(llcc_all, TRP_STATUS(slice)) & STATUS_INACTIVE) == 0;
		if (!done) {
			delay_for_interval(1, NSEC_PER_USEC);
		}
	}
	if (done) {
		llcc_wr(TRP_ACT_CLEAR(slice), 1);
		llcc_on |= 1ull << slice;
	}
	return done;
}

bool
annibale_llcc_activate(uint32_t slice)
{
	bool done;

	lck_mtx_lock(&llcc_lock);
	done = llcc_written && llcc_wanted >= 2 && slice < LLCC_SLICES && llcc_activate_locked(slice);
	lck_mtx_unlock(&llcc_lock);
	return done;
}

static void
llcc_configure_locked(void)
{
	uint32_t banks = llcc_rd(llcc_bank0, COMMON_STATUS0) >> 28;
	unsigned off = 0;

	if (banks == 0) {
		return;
	}
	for (unsigned i = 0; i < LLCC_TABLE; i++) {
		const struct llcc_slice *s = &llcc_slices[i];
		uint32_t attributes = s->mode | (s->fixed ? ATTR_FIXED_SIZE : 0) | ATTR_PRIORITY((uint32_t) s->priority) |
		    (s->parent != 0 ? ATTR_PARENT((uint32_t) s->parent) : 0);
		uint32_t lines = (uint32_t) s->kb * 1024u / banks / 64u;

		llcc_wr(TRP_RESERVED_WAYS(s->slice), s->slice == LLCC_ISLAND1 ? s->ways : 0);
		llcc_wr(TRP_BONUS_WAYS(s->slice), s->slice == LLCC_ISLAND1 ? 0 : s->ways);
		llcc_wr(TRP_ATTRIBUTES(s->slice), attributes);
		llcc_wr(TRP_CAPACITY(s->slice), lines);
		for (unsigned f = 0; f < sizeof(llcc_flag_registers) / sizeof(llcc_flag_registers[0]); f++) {
			uint32_t at = llcc_flag_registers[f] + s->slice / 32u * 4u, bit = 1u << s->slice % 32u;
			uint32_t was = llcc_rd(llcc_bank0, at);

			llcc_wr(at, f < LLCC_FLAGS && (s->flags & (1u << f)) != 0 ? was | bit : was & ~bit);
		}
		if (llcc_wanted >= 2 && (s->flags & LLCC_AT_BOOT) != 0) {
			off += !llcc_activate_locked(s->slice);
		}
	}
	llcc_written = true;
	printf("llcc: %u slices configured over %u banks; on: %#llx, %u did not turn on\n", (unsigned) LLCC_TABLE, banks, llcc_on, off);
}

/*
 * What can be read back: the flag words, and which slices were turned on from here. The attributes and the status
 * pages of a single bank answer the processors with an external abort, so nothing here reads them.
 */
static size_t
llcc_describe(char *text, size_t size)
{
	size_t used = 0;

	used += scnprintf(text, size, "version %#x status %#x configured %d", llcc_rd(llcc_bank0, COMMON_VERSION),
	    llcc_rd(llcc_bank0, COMMON_STATUS0), llcc_written);
	for (unsigned f = 0; f < sizeof(llcc_flag_registers) / sizeof(llcc_flag_registers[0]); f++) {
		used += scnprintf(text + used, size - used, "%s%x=%x:%x", f == 0 ? "\n" : " ", llcc_flag_registers[f],
		    llcc_rd(llcc_bank0, llcc_flag_registers[f]), llcc_rd(llcc_bank0, llcc_flag_registers[f] + 4));
	}
	for (unsigned i = 0; i < LLCC_TABLE; i++) {
		if ((llcc_on & 1ull << llcc_slices[i].slice) != 0) {
			used += scnprintf(text + used, size - used, "\n%s: %u KB", llcc_slices[i].name, llcc_slices[i].kb);
		}
	}
	return used;
}

#define LLCC_TEXT               5120u

static int
llcc_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	char *text = kalloc_data(LLCC_TEXT, Z_WAITOK | Z_ZERO);
	size_t used = 0;
	int error;

	if (text == NULL) {
		return ENOMEM;
	}
	lck_mtx_lock(&llcc_lock);
	used = llcc_map() ? llcc_describe(text, LLCC_TEXT) : 0;
	lck_mtx_unlock(&llcc_lock);
	error = used != 0 ? SYSCTL_OUT(req, text, used + 1) : ENXIO;
	kfree_data(text, LLCC_TEXT);
	return error;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, llcc, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, llcc_sysctl, "A",
    "The system cache's slices");

void
annibale_llcc_init(void)
{
	char *text;

	PE_parse_boot_argn("llcc", &llcc_wanted, sizeof(llcc_wanted));
	lck_mtx_lock(&llcc_lock);
	if (!llcc_map()) {
		printf("llcc: no controller of version 6 or later at %#lx\n", (unsigned long) LLCC_BANK0_PHYS);
	} else if (llcc_wanted != 0) {
		text = kalloc_data(LLCC_TEXT, Z_WAITOK | Z_ZERO);
		if (text != NULL) {
			(void) llcc_describe(text, LLCC_TEXT);
			for (char *line = text, *next; line != NULL; line = next) {
				next = strnstr(line, "\n", LLCC_TEXT);
				if (next != NULL) {
					*next++ = 0;
				}
				printf("llcc: before: %s\n", line);
			}
			kfree_data(text, LLCC_TEXT);
		}
		llcc_configure_locked();
	}
	lck_mtx_unlock(&llcc_lock);
}
