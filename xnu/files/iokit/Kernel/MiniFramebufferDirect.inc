/*
 * Boot-arg fb_direct=1: the display controller scans the window server's surface where it lies. No
 * pixel of a frame is read or written by a processor: the surface's pages are given to the display
 * through a page table of its own (MiniFramebufferDisplaySmmu.inc), the two source pipes are pointed
 * at it and scale it to the panel in hardware (MiniFramebufferDpuScale.inc's QSEED3LITE programming,
 * 1206x2622 -> 1156x2510), and the resting island is a third and fourth pipe blended over the picture
 * in the layer mixers instead of black pixels written into the frame.
 *
 * fb_direct=2 is the same without the island overlay (the island region then shows what the
 * application drew there), for telling a wrong overlay from a wrong scanout on the first device run.
 *
 * What a frame costs here: two register writes an SSPP plus one flush, and the wait for the display to
 * take it. The copy path it replaces read the surface twice (row hashes, then scaling) and wrote the
 * splash region once -- 2.9 to 4.4 GB/s at 120 Hz, and 35 ms of one processor a frame in the state
 * docs/analysis/2026-12-08-rca-g37-honor-of-kings-rendering.md section 5 measured.
 *
 * The window server draws into a surface again only once the swap after it is on the panel: that is
 * what it asks SwapWait (swapWait(), MiniFramebufferPacing.inc) before it takes one of its three.
 * Direct scanout also takes a detached BGRA pair under fb_planes=1. Unsupported swaps go to the
 * copy path for that frame. It rewrites the whole off-screen buffer because direct frames left it
 * behind (dirtyBand's fAllChangedSeq).
 *
 * Included by MiniFramebufferFlip.inc after MiniFramebufferDpuScale.inc.
 */
#include "MiniFramebufferOverlay.h"

#define FBD_IOVA_BASE           0x80000000u     /* the display's addresses for surfaces: 1 GB from here */
#define FBD_IOVA_SLOT           0x1000000u      /* 16 MB, a frame of 1206x2622 BGRA and its state page */
#define FBD_IOVA_SLOTS          64u
#define FBD_IOVA_ISLAND         0x7fe00000u     /* ... and the island overlay's own bitmap below them */
#define FBD_IOVA_ISLAND_LIMIT   0x200000u       /* 2 MiB window below FBD_IOVA_BASE */
#define FBD_MAPS                4u
#define FBD_PAIR_MAPS           6u              /* two sets of three rotating surfaces */
#define FBD_MAP_IDLE_NS         (1000ull * NSEC_PER_MSEC)       /* one unused this long is unmapped */
#define FBD_ADDR_ALIGN          0x100u          /* what an SSPP source address is required to be here */
#define FBD_MIRROR_AFTER_MS     40u             /* a frame this old is worth a copy for the loader's screenshots */
#define FBD_MIRROR_APART_MS     1000u
#define FBD_MIRROR_ROWS         64u
#ifndef FB_DIRECT_HOST_TEST
static TUNABLE(uint32_t, gFbPlanes, "fb_planes", 0);
#endif
#define FBD_SEL_DMA(n)          (0x00u | (n))
#define FBD_CTL_DMA_FETCH_BIT(n) (1u << (n))
#define FBD_SSPP_MULTIRECT_OP   0x170u
#define FBD_ISLAND_PIPES        2u              /* unscaled halves on VIG2/3 or DMA1/2 */
#define FBD_ISLAND_STAGE_MAX    10u

/* Layer mixer stage registers are MiniFramebufferDim.inc's (DPU 12.0, dpu_hw_lm.c). */
#define FBD_BLEND_PREMUL        0x600u          /* FG alpha from the stage's constant, BG scaled by 1 - FG pixel alpha */
#define FBD_BLEND_ALPHA_FULL    0xffff0000u     /* FG constant alpha 0x3ff, BG 0 */
#define FBD_STAGE_NO_PIPE       0xc0c0u         /* both selector bytes "none", the reset value */
#define FBD_SEL_VIG(n)          (0x40u | (n))   /* rectangle 0 of pipe n, as the loader's stage reads 0x4140 */
#define FBD_CTL_FETCH_BIT(pipe) (1u << (16u + (pipe)))  /* CTL_FETCH_ACTIVE and CTL_PIPE_ACTIVE, dpu_hw_ctl.c's fetch table */
#define FBD_CTL_PIPE_ACTIVE     0x12cu

/* dpu_hw_sspp.c: SSPP_DANGER_LUT, SAFE_LUT, CREQ_LUT, QOS_CTRL, CREQ_LUT_0, CREQ_LUT_1, CDP_CNTL */
static const uint32_t fbdFetchRegs[] = { 0x60, 0x64, 0x68, 0x6c, 0x74, 0x78, 0x134 };

struct fbd_map {
	MiniIOSurface * surface;        /* held while mapped */
	uint32_t        sid;
	uint32_t        iova;
	uint32_t        slot, slots;
	uint32_t        bytes;
	uint64_t        used;           /* when a frame last came from it */
};

static struct {
	bool            ready;          /* the domain is up, the streams are ours, frames may go direct */
	bool            island;         /* the island is an overlay in the mixers, not pixels in the frame */
	bool            failed;
	uint32_t        displayW, displayH, panelW, panelH;
	uint64_t        slotsTaken;     /* bit per FBD_IOVA_SLOT in use */
	struct fbd_map  maps[FBD_PAIR_MAPS];
	MiniIOSurface * current;        /* the surface the last flip named; its map is never evicted */
	MiniIOSurface * previous;       /* ... and the one before, until that flip has latched */
	uint64_t        liveBase;       /* what flip_program writes into the pipes, 0 = the splash buffers */
	uint64_t        shown, mirrored;        /* frames put on the panel so; which of them the loader's screenshots show */
	uint64_t        mirroredAt, staleSince; /* the last copy; the first frame after it, or the last attempt, 0: none */
	uint64_t        frames, fallbacks, copied, skipped, maps_made, evictions;
	/* Detached video in slot 0 under the window server's slot 1. */
	struct {
		MiniIOSurface * surface, * previous;
		uint32_t        uiSwap;
		uint32_t        stage[2], savedOp[2], savedAlpha[2];
		uint32_t        fetchBits, flush;
		int32_t         src[4], dst[4];
		uint32_t        stride;
		uint64_t        frames, reused;
	} under;
	/* the island overlay */
	IOBufferMemoryDescriptor * islandMemory;
	uint8_t *       islandBits;
	uint32_t        islandBytes, islandStride;
	int32_t         islandX0, islandY0, islandW, islandH;
	uint32_t        islandFlush, islandFirst;
	uint32_t        islandStage[DIM_LMS], islandMixers;
	uint32_t        islandSavedSel[DIM_LMS], islandSavedOp[DIM_LMS], islandSavedAlpha[DIM_LMS];
	bool            ctlBaseSaved;
	uint32_t        baseFetchActive, basePipeActive;
	uint32_t        islandFetchBits, hudFetchBits;
	uint32_t        islandGen;
	/* the DMA0 performance overlay */
	bool            hud, hudFailed, hudMapped;
	IOBufferMemoryDescriptor * hudMemory;
	uint8_t *       hudBits;
	uint32_t        hudSlot, hudStride, hudFlush, hudPendingFlush;
	struct fb_overlay_layout hudLayout;
	uint32_t        hudStage[DIM_LMS], hudMixers;
	uint32_t        hudSavedSel[DIM_LMS], hudSavedOp[DIM_LMS], hudSavedAlpha[DIM_LMS];
	uint32_t        hudRenderedGen, hudRenderedMode;
} fbd;

#ifndef FB_ISLAND_CFG_DEFINED
#define FB_ISLAND_CFG_DEFINED 1
static struct fb_island_config gFBIslandCfg = FB_ISLAND_CONFIG_INIT;
#endif

static bool
fbd_active(void)
{
	return fbd.liveBase != 0;
}

/*
 * The display as user space sees it, from the framebuffer's start(): what a full-screen surface looks
 * like is known from here on, before the first swap arrives.
 */
static void
fbd_display_size(uint32_t width, uint32_t height)
{
	fbd.displayW = width;
	fbd.displayH = height;
}

/* True once the island is an overlay in the mixers: the frames themselves then carry no mask. */
static bool
fbd_island_masked(void)
{
	return fbd.island;
}

/* What flip_program() and flip_point() use instead of a splash buffer while a surface is on screen. */
static uint64_t
fbd_scanout_base(uint64_t splash)
{
	return fbd.liveBase != 0 ? fbd.liveBase : splash;
}

#ifndef FB_DIRECT_HOST_TEST
extern "C" int annibale_battery_external(void); /* bsd/dev/annibale/annibale_battery_state.c */
#endif

/* * * * the display's addresses * * * */

static uint32_t
fbd_iova_take(uint32_t slots)
{
	if (slots == 0 || slots > FBD_IOVA_SLOTS) {
		return 0;
	}
	for (uint32_t first = 0; first + slots <= FBD_IOVA_SLOTS; first++) {
		uint64_t mask = slots == 64 ? ~0ULL : (((1ULL << slots) - 1) << first);

		if ((fbd.slotsTaken & mask) == 0) {
			fbd.slotsTaken |= mask;
			return FBD_IOVA_BASE + first * FBD_IOVA_SLOT;
		}
	}
	return 0;
}

static void
fbd_iova_give(uint32_t iova, uint32_t slots)
{
	uint32_t first = (iova - FBD_IOVA_BASE) / FBD_IOVA_SLOT;

	if (iova < FBD_IOVA_BASE || first + slots > FBD_IOVA_SLOTS) {
		return;
	}
	fbd.slotsTaken &= ~(slots == 64 ? ~0ULL : (((1ULL << slots) - 1) << first));
}

static void
fbd_unmap_entry(struct fbd_map * m)
{
	if (m->surface == NULL) {
		return;
	}
	fbs_unmap(m->iova, m->bytes);
	fbs_tlb();
	fbd_iova_give(m->iova, m->slots);
	MiniIOSurfaceDrop(m->surface);
	bzero(m, sizeof(*m));
}

static bool
fbd_protected(const MiniIOSurface * s)
{
	return s == fbd.current || s == fbd.previous || s == fbd.under.surface || s == fbd.under.previous;
}

/*
 * A surface's pages where the display can read them, kept until the surface has not been shown for
 * FBD_MAP_IDLE_NS or another surface needs the place. Only a surface whose pixels are the kernel's own
 * wired memory is taken: one made around a client's pages (IOSurfaceAddress) or sharing a parent's
 * goes the copy way.
 */
static uint32_t
fbd_surface_iova(MiniIOSurface * s, uint64_t now, MiniIOSurface * reserved = NULL)
{
	struct fbd_map * free_entry = NULL, * oldest = NULL;

	if (s == NULL || s->memory == NULL || s->client != NULL || s->backing != NULL || s->kbase == NULL) {
		return 0;
	}
	for (unsigned i = 0; i < (gFbPlanes == 1 ? FBD_PAIR_MAPS : FBD_MAPS); i++) {
		struct fbd_map * m = &fbd.maps[i];

		if (m->surface == s) {
			m->used = now;
			return m->iova;
		}
		if (m->surface == NULL) {
			free_entry = free_entry != NULL ? free_entry : m;
		} else if (!fbd_protected(m->surface) && m->surface != reserved &&
		    (oldest == NULL || m->used < oldest->used)) {
			oldest = m;
		}
	}
	if (free_entry == NULL) {
		if (oldest == NULL) {
			return 0;
		}
		fbd_unmap_entry(oldest);
		fbd.evictions++;
		free_entry = oldest;
	}

	uint64_t bytes = s->memory->getCapacity();
	uint32_t slots = (uint32_t) ((bytes + FBD_IOVA_SLOT - 1) / FBD_IOVA_SLOT);
	uint32_t iova;
	MiniIOSurface * held;

	if (bytes == 0 || slots == 0 || (iova = fbd_iova_take(slots)) == 0) {
		return 0;
	}
	held = MiniIOSurfaceCopy(s->sid);
	if (held != s) {
		if (held != NULL) {
			MiniIOSurfaceDrop(held);
		}
		fbd_iova_give(iova, slots);
		return 0;
	}
	uint64_t at = 0;
	bool mapped = true;

	while (at < bytes && mapped) {
		IOByteCount length = 0;
		addr64_t pa = s->memory->getPhysicalSegment(at, &length);

		if (pa == 0 || length == 0) {
			mapped = false;
			break;
		}
		if (at + length > bytes) {
			length = (IOByteCount) (bytes - at);
		}
		mapped = fbs_map((uint32_t) (iova + at), pa, length, true);
		at += length;
	}
	if (!mapped || !fbs_tlb()) {
		fbs_unmap(iova, bytes);
		fbs_tlb();
		fbd_iova_give(iova, slots);
		MiniIOSurfaceDrop(s);
		return 0;
	}
	free_entry->surface = s;
	free_entry->sid = s->sid;
	free_entry->iova = iova;
	free_entry->slot = (iova - FBD_IOVA_BASE) / FBD_IOVA_SLOT;
	free_entry->slots = slots;
	free_entry->bytes = (uint32_t) bytes;
	free_entry->used = now;
	fbd.maps_made++;
	return iova;
}

/* Surfaces that have not been shown for a while let go of their addresses. */
static void
fbd_trim(uint64_t now)
{
	uint64_t idle;

	nanoseconds_to_absolutetime(FBD_MAP_IDLE_NS, &idle);
	for (unsigned i = 0; i < FBD_PAIR_MAPS; i++) {
		struct fbd_map * m = &fbd.maps[i];

		if (m->surface != NULL && !fbd_protected(m->surface) &&
		    now > m->used + idle) {
			fbd_unmap_entry(m);
		}
	}
}

/* * * * the resting island as an overlay * * * */

/*
 * The mask MiniFramebufferIsland.h makes for the panel, as premultiplied black pixels: colour zero and
 * alpha where the island covers, so a mixer stage blending it over the picture leaves the picture
 * times one minus that coverage -- what fb_island_dim() computes a pixel at a time today.
 */
static bool
fbd_island_bitmap(void)
{
	struct fb_island_shape shape;
	struct fb_island_mask mask;
	int32_t x0, y0, w, h;
	uint64_t * store;

	bzero(&mask, sizeof(mask));
	if (!fb_island_shape_for_config(fbd.displayW, fbd.displayH, &gFBIslandCfg, &shape) ||
	    !fb_island_box(&shape, fbd.displayW, fbd.displayH, fbd.panelW, fbd.panelH, &x0, &y0, &w, &h) ||
	    w <= 0 || h <= 0 || (uint64_t) w * 4u * (uint64_t) h > FBD_IOVA_ISLAND_LIMIT) {
		return false;
	}
	store = IONew(uint64_t, (fb_island_bytes(w, h) + 7) / 8);
	if (store == NULL) {
		return false;
	}
	fb_island_build(&mask, &shape, fbd.displayW, fbd.displayH, fbd.panelW, fbd.panelH, x0, y0, w, h,
	    (uint8_t *) (void *) store);
	fbd.islandStride = (uint32_t) w * 4u;
	fbd.islandBytes = fbd.islandStride * (uint32_t) h;
	fbd.islandMemory = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task,
	    kIODirectionInOut | kIOMemoryPhysicallyContiguous, fbd.islandBytes, PAGE_SIZE);
	if (fbd.islandMemory != NULL) {
		fbd.islandBits = (uint8_t *) fbd.islandMemory->getBytesNoCopy();
	}
	if (fbd.islandBits != NULL) {
		for (int32_t y = 0; y < h; y++) {
			uint32_t * row = (uint32_t *) (void *) (fbd.islandBits + (size_t) y * fbd.islandStride);
			const uint8_t * cover = mask.cover + (size_t) y * (size_t) w;

			for (int32_t x = 0; x < w; x++) {
				row[x] = (uint32_t) cover[x] << 24;     /* black, alpha = coverage */
			}
		}
		fbs_clean(fbd.islandBits, fbd.islandBytes);
		fbd.islandX0 = x0;
		fbd.islandY0 = y0;
		fbd.islandW = w;
		fbd.islandH = h;
	}
	IODelete(store, uint64_t, (fb_island_bytes(w, h) + 7) / 8);
	return fbd.islandBits != NULL;
}

/*
 * One overlay pipe: a part of the bitmap, unscaled, where it belongs on the panel. The loader set the
 * fetch priorities up for the pipes it used only; an overlay pipe takes vig0's.
 */
static void
fbd_island_pipe(unsigned pipe, uint32_t src_x, uint32_t width, uint32_t dst_x, uint64_t iova,
    uint32_t boot_format, uint32_t boot_unpack, uint32_t boot_op)
{
	uint32_t b = FLIP_MDP + flipPipe[pipe].base;
	uint32_t q = b + FLIP_QSEED3_OFFSET;
	uint32_t size = ((uint32_t) fbd.islandH << 16) | width;

	for (unsigned i = 0; i < sizeof(fbdFetchRegs) / sizeof(fbdFetchRegs[0]); i++) {
		flip_wr(b + fbdFetchRegs[i], flip_rd(FLIP_MDP + flipPipe[0].base + fbdFetchRegs[i]));
	}
	flip_wr(b + FLIP_SSPP_SRC_SIZE, size);
	flip_wr(b + FLIP_SSPP_SRC_XY, src_x);
	flip_wr(b + FLIP_SSPP_OUT_SIZE, size);
	flip_wr(b + FLIP_SSPP_OUT_XY, ((uint32_t) fbd.islandY0 << 16) | dst_x);
	flip_wr(b + FLIP_SSPP_YSTRIDE0, fbd.islandStride);
	flip_wr(b + FLIP_SSPP_SRC_FORMAT, boot_format);
	flip_wr(b + FLIP_SSPP_SRC_UNPACK_PATTERN, boot_unpack);
	flip_wr(b + FLIP_SSPP_OP_MODE, boot_op);
	flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C0_LR, 0);
	flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C0_TB, 0);
	flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C0_REQ, size);
	flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C1C2_LR, 0);
	flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C1C2_TB, 0);
	flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C1C2_REQ, size);
	flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C3_LR, 0);
	flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C3_TB, 0);
	flip_wr(b + FLIP_SSPP_SW_PIX_EXT_C3_REQ, size);
	if (pipe < 4) {
		flip_wr(q + FLIP_QSEED3_OP_MODE, 0);
	} else {
		flip_wr(b + FBD_SSPP_MULTIRECT_OP, 0);
	}
	flip_wr(b + FLIP_SSPP_SRC0_ADDR, (uint32_t) iova);
}

static void
fbd_island_free(void)
{
	if (fbd.islandBits != NULL) {
		fbs_unmap(FBD_IOVA_ISLAND, fbd.islandBytes);
		fbs_tlb();
	}
	OSSafeReleaseNULL(fbd.islandMemory);
	fbd.islandBits = NULL;
	fbd.islandBytes = 0;
	fbd.islandW = fbd.islandH = 0;
}

static void
fbd_ctl_save_base(void)
{
	if (!fbd.ctlBaseSaved) {
		fbd.baseFetchActive = flip_rd(FLIP_CTL(flip.ctl) + FLIP_CTL_FETCH_ACTIVE);
		fbd.basePipeActive = flip_rd(FLIP_CTL(flip.ctl) + FBD_CTL_PIPE_ACTIVE);
		fbd.ctlBaseSaved = true;
	}
}

static void
fbd_ctl_apply_active_pipes(void)
{
	uint32_t bits = fbd.islandFetchBits | fbd.hudFetchBits | fbd.under.fetchBits;

	flip_wr(FLIP_CTL(flip.ctl) + FLIP_CTL_FETCH_ACTIVE, fbd.baseFetchActive | bits);
	/* (0 where the loader's DPU does not use it: the fetch bits alone then say which pipes run) */
	if (fbd.basePipeActive != 0) {
		flip_wr(FLIP_CTL(flip.ctl) + FBD_CTL_PIPE_ACTIVE, fbd.basePipeActive | bits);
	}
}

static bool
fbd_is_overlay_stage(uint32_t stage_addr)
{
	for (unsigned i = 0; i < fbd.islandMixers; i++) {
		if (fbd.island && fbd.islandStage[i] == stage_addr) {
			return true;
		}
	}
	for (unsigned i = 0; i < fbd.hudMixers; i++) {
		if (fbd.hud && fbd.hudStage[i] == stage_addr) {
			return true;
		}
	}
	return false;
}

static void
fbd_island_unstage(void)
{
	for (unsigned i = 0; i < fbd.islandMixers; i++) {
		flip_wr(fbd.islandStage[i] + DIM_STAGE_SRC_SEL, fbd.islandSavedSel[i]);
		flip_wr(fbd.islandStage[i] + DIM_STAGE_OP, fbd.islandSavedOp[i]);
		flip_wr(fbd.islandStage[i] + DIM_STAGE_CONST_ALPHA, fbd.islandSavedAlpha[i]);
	}
	for (unsigned p = 0; p < FBD_ISLAND_PIPES; p++) {
		uint32_t b = FLIP_MDP + flipPipe[fbd.islandFirst + p].base;

		flip_wr(b + FLIP_SSPP_SRC0_ADDR, 0);
		flip_wr(b + FLIP_SSPP_SRC_SIZE, 0);
		flip_wr(b + FLIP_SSPP_OUT_SIZE, 0);
	}
	fbd.islandFetchBits = 0;
	if (fbd.ctlBaseSaved) {
		fbd_ctl_apply_active_pipes();
	}
	flip_wr(FLIP_CTL(flip.ctl) + FLIP_CTL_FLUSH, fbd.islandFlush |
	    flipPipe[fbd.islandFirst].flush | flipPipe[fbd.islandFirst + 1].flush);
	flip_taken(40000, false);
	fbd.island = false;
	fbd.islandMixers = 0;
}

static bool
fbd_pipes_free(unsigned first, uint32_t mask)
{
	if (first + 1 >= FLIP_PIPES || ((flip_rd(FLIP_CTL(flip.ctl) + FLIP_CTL_FETCH_ACTIVE) |
	    flip_rd(FLIP_CTL(flip.ctl) + FBD_CTL_PIPE_ACTIVE)) & mask) != 0) {
		return false;
	}
	for (unsigned p = first; p <= first + 1; p++) {
		uint32_t b = FLIP_MDP + flipPipe[p].base;
		if (flip_rd(b + FLIP_SSPP_SRC_SIZE) != 0 || flip_rd(b + FLIP_SSPP_SRC0_ADDR) != 0) {
			return false;
		}
	}
	return true;
}

static bool fbd_planes_available(void);

/*
 * The island's overlay pipe(s) blended over the picture in every mixer the panel's CTL drives, one stage
 * above the stage the loader left the picture in. Supports dual-pipe straddling the seam as well as
 * single-pipe left-only or right-only geometries. Taken back whole if anything does not read back.
 */
static bool
fbd_island_stage(void)
{
	uint32_t active = flip_rd(FLIP_CTL(flip.ctl) + DIM_CTL_LAYER_ACTIVE) & 0xffu;
	uint32_t boot_format = dpuScale.boot[0].src_format;
	uint32_t boot_unpack = dpuScale.boot[0].unpack_pattern;
	uint32_t boot_op = dpuScale.boot[0].op_mode;
	uint32_t seam = dpuScale.dst_w[0], left, right;

	/* DMA1/2 take the unscaled island, leaving VIG2/3 and their scalers for detached video. */
	bool dma = gFbPlanes == 1 && (fbd.under.surface || fbd_planes_available()) &&
	    fbd_pipes_free(5, FBD_CTL_DMA_FETCH_BIT(1) | FBD_CTL_DMA_FETCH_BIT(2));
	if (!dma && !fbd_pipes_free(2, FBD_CTL_FETCH_BIT(2) | FBD_CTL_FETCH_BIT(3))) {
		return false;
	}
	unsigned first = dma ? 5 : 2;
	fbd.islandFirst = first;
	fbd.islandMixers = 0;
	fbd.islandFlush = FLIP_CTL_FLUSH_CTL;
	for (unsigned n = 0; n < DIM_LMS && fbd.islandMixers < DIM_LMS; n++) {
		uint32_t m = FLIP_LM(n), picture = DIM_LM_STAGES;

		if (!(active & (1u << n))) {
			continue;
		}
		for (unsigned s = 0; s < DIM_LM_STAGES; s++) {
			uint32_t addr = m + DIM_LM_STAGE(s);

			if (!fbd_is_overlay_stage(addr) && dim_has_pipe(flip_rd(addr + DIM_STAGE_SRC_SEL))) {
				picture = s;
			}
		}
		if (picture >= FBD_ISLAND_STAGE_MAX) {
			return false;           /* no stage of its own above the picture */
		}
		fbd.islandStage[fbd.islandMixers] = m + DIM_LM_STAGE(picture + 1);
		fbd.islandSavedSel[fbd.islandMixers] = flip_rd(fbd.islandStage[fbd.islandMixers] + DIM_STAGE_SRC_SEL);
		fbd.islandSavedOp[fbd.islandMixers] = flip_rd(fbd.islandStage[fbd.islandMixers] + DIM_STAGE_OP);
		fbd.islandSavedAlpha[fbd.islandMixers] = flip_rd(fbd.islandStage[fbd.islandMixers] + DIM_STAGE_CONST_ALPHA);
		if (dim_has_pipe(fbd.islandSavedSel[fbd.islandMixers])) {
			return false;
		}
		fbd.islandFlush |= dimFlush[n];
		fbd.islandMixers++;
	}
	if (fbd.islandMixers == 0 || !fbd_island_bitmap()) {
		return false;
	}
	left = (uint32_t) fbd.islandX0;
	right = (uint32_t) (fbd.islandX0 + fbd.islandW);
	bool use_left = left < seam;
	bool use_right = right > seam;
	if ((!use_left && !use_right) ||
	    !fbs_map(FBD_IOVA_ISLAND, fbd.islandMemory->getPhysicalSegment(0, NULL), fbd.islandBytes, true) ||
	    !fbs_tlb()) {
		fbd_island_free();
		return false;
	}
	uint32_t sel = dma ? FBD_SEL_DMA(1) : FBD_SEL_VIG(2);
	uint32_t bit = dma ? FBD_CTL_DMA_FETCH_BIT(1) : FBD_CTL_FETCH_BIT(2);
	uint32_t selector = ((use_right ? sel + 1 : 0xc0u) << 8) | (use_left ? sel : 0xc0u);
	uint32_t fetch_bits = (use_left ? bit : 0u) | (use_right ? bit << 1 : 0u);
	fbd.islandFlush |= (use_left ? flipPipe[first].flush : 0u) | (use_right ? flipPipe[first + 1].flush : 0u);
	fbd_ctl_save_base();
	uint32_t left_op = boot_op & ~FLIP_SSPP_OP_SPLIT_ORDER;
	uint32_t right_op = use_left ? (boot_op | FLIP_SSPP_OP_SPLIT_ORDER) : left_op;
	if (use_left) {
		uint32_t lw = (right < seam ? right : seam) - left;
		fbd_island_pipe(first, 0, lw, left, FBD_IOVA_ISLAND, boot_format, boot_unpack, left_op);
	}
	if (use_right) {
		uint32_t rx = left > seam ? left : seam;
		fbd_island_pipe(first + 1, rx - left, right - rx, rx, FBD_IOVA_ISLAND, boot_format, boot_unpack, right_op);
	}
	for (unsigned i = 0; i < fbd.islandMixers; i++) {
		flip_wr(fbd.islandStage[i] + DIM_STAGE_CONST_ALPHA, FBD_BLEND_ALPHA_FULL);
		flip_wr(fbd.islandStage[i] + DIM_STAGE_OP, FBD_BLEND_PREMUL);
		flip_wr(fbd.islandStage[i] + DIM_STAGE_SRC_SEL, selector);
	}
	fbd.islandFetchBits = fetch_bits;
	fbd_ctl_apply_active_pipes();
	flip_wr(FLIP_CTL(flip.ctl) + FLIP_CTL_FLUSH, fbd.islandFlush);
	bool ok = flip_taken(50000, true);

	for (unsigned i = 0; i < fbd.islandMixers && ok; i++) {
		ok = flip_rd(fbd.islandStage[i] + DIM_STAGE_SRC_SEL) == selector &&
		    flip_rd(fbd.islandStage[i] + DIM_STAGE_OP) == FBD_BLEND_PREMUL;
	}
	if (use_left && ok) {
		uint32_t b = FLIP_MDP + flipPipe[first].base;
		ok = flip_rd(b + FLIP_SSPP_SRC_SIZE) != 0 && flip_rd(b + FLIP_SSPP_SRC0_ADDR) != 0;
	}
	if (use_right && ok) {
		uint32_t b = FLIP_MDP + flipPipe[first + 1].base;
		ok = flip_rd(b + FLIP_SSPP_SRC_SIZE) != 0 && flip_rd(b + FLIP_SSPP_SRC0_ADDR) != 0;
	}
	fbd.island = ok;
	if (!ok) {
		fbd_island_unstage();
		fbd_island_free();
		return false;
	}
	IOLog("MiniIOMobileFramebuffer: direct: the island is an overlay now: %dx%d at %d,%d, %s in "
	    "%u mixers, flush %#x\n", fbd.islandW, fbd.islandH, fbd.islandX0, fbd.islandY0,
	    dma ? "DMA" : "VIG",
	    fbd.islandMixers, fbd.islandFlush);
	return true;
}

/*
 * Re-stage or unstage the hardware island overlay after runtime config change.
 * Caller holds owner->fLock AND (when dcs.lock != NULL) dcs.lock with panel awake.
 */
static bool
fbd_island_reconfigure(void)
{
	uint32_t gen = gFBIslandCfg.gen;

	if (!fbd.ready || gFbDirect != 1) {
		return true;
	}
	if (flip.pending) {
		(void)flip_taken(40000, true);
	}
	if (fbd.island) {
		fbd_island_unstage();
		fbd_island_free();
	}
	if (!gFBIslandCfg.enabled) {
		fbd.islandGen = gen;
		return true;
	}
	bool ok = fbd_island_stage();
	fbd.islandGen = gen;
	return ok;
}

/* Lock-safe wrapper for fbd_show() reconciling config changes made while asleep. */
static bool
fbd_island_reconfigure_guarded(void)
{
#ifdef FB_DIRECT_HOST_TEST
	return fbd_island_reconfigure();
#else
	if (dcs.lock == NULL) {
		return fbd_island_reconfigure();
	}
	IOLockLock(dcs.lock);
	if (panel.asleep || panel.dark || linkSleep.asleep) {
		IOLockUnlock(dcs.lock);
		return false;
	}
	bool ok = fbd_island_reconfigure();
	IOLockUnlock(dcs.lock);
	return ok;
#endif
}

#include "MiniFramebufferDirectHud.inc"

/* * * * bringing it up and putting frames on the panel * * * */

/*
 * Called once from the first swap that could go direct, with the display already running from the
 * splash buffers: the domain, the stream matches and the island overlay, each verified before the next
 * is attempted. The picture does not change here -- the identity map keeps the buffer on screen
 * readable at the same address -- so a failure anywhere leaves the copy path running.
 */
static bool
fbd_start(uint32_t displayW, uint32_t displayH, uint32_t panelW, uint32_t panelH)
{
	uint32_t frames_before, frames_after, intf;
	uint64_t fault_at = 0;
	uint32_t fsr;

	if (fbd.ready || fbd.failed) {
		return fbd.ready;
	}
	if (gFbDirect == 0 || !flip.ready || !dpuScale.capable || flip.pipes != 0x3u ||
	    flip.intf < 1 || flip.intf > 2) {
		fbd.failed = true;
		return false;
	}
	fbd_display_size(displayW, displayH);
	fbd.panelW = panelW;
	fbd.panelH = panelH;
	if (!fbs_start(FLIP_SPLASH_PHYS, FLIP_SPLASH_SIZE) || !fbs_route()) {
		fbd.failed = true;
		return false;
	}
	/* the panel must still be taking frames through our tables before a surface is given to it */
	intf = FLIP_INTF(flip.intf);
	frames_before = flip_rd(intf + FLIP_INTF_FRAME_COUNT);
	IOSleep(30);
	frames_after = flip_rd(intf + FLIP_INTF_FRAME_COUNT);
	fsr = fbs_fault(&fault_at);
	if (fsr != 0 || frames_after == frames_before) {
		IOLog("MiniIOMobileFramebuffer: direct: the display stopped at our tables (frames %u -> %u, FSR %#x "
		    "at %#llx): the bootloader's bank back\n", frames_before, frames_after, fsr,
		    (unsigned long long) fault_at);
		fbs_unroute(false);
		fbd.failed = true;
		return false;
	}
	uint32_t island_gen = gFBIslandCfg.gen;
	if (gFbDirect == 1 && gFBIslandCfg.enabled && !fbd_island_stage()) {
		IOLog("MiniIOMobileFramebuffer: direct: no island overlay: the copy path keeps the frames\n");
		fbs_unroute(false);
		fbd.failed = true;
		return false;
	}
	fbd.islandGen = island_gen;
	fbd.ready = true;
	IOLog("MiniIOMobileFramebuffer: direct: surfaces go to the panel as they are (fb_direct=%u, island %s, "
	    "frames %u in 30 ms)\n", gFbDirect, fbd.island ? "an overlay" : "not masked",
	    frames_after - frames_before);
	return true;
}

static uint32_t
fbd_source(MiniIOSurface * s, uint64_t now, MiniIOSurface * reserved = NULL)
{
	uint32_t iova = fbd_surface_iova(s, now, reserved);
	if (iova == 0) {
		return 0;
	}
	uint64_t base = (uint64_t) iova + PAGE_SIZE + s->info.offset;
	uint64_t end = s->info.offset + (uint64_t) s->info.bytesPerRow * s->info.height;
	if ((base & (FBD_ADDR_ALIGN - 1)) || PAGE_SIZE + end > s->memory->getCapacity()) {
		return 0;
	}
	return (uint32_t) base;
}

static void
fbd_submit(MiniIOSurface * s, uint32_t base, uint32_t swap_id)
{
	fbd.liveBase = base;
	flip_program(flip.shown);
	flip.pending = true;
	flip.pending_swap = swap_id;
	flip.due = 0;
	flip.stale0 = 0;                /* the splash buffers are behind now: a frame drawn there is drawn whole */
	flip.stale1 = (int32_t) flip.rows;
	/* the surface the flip before named is in use until this flip latches: its map stays */
	if (fbd.current != s) {
		fbd.previous = fbd.current;
	}
	fbd.current = s;
	fbd.shown++;
	fbd.frames++;
}

#include "MiniFramebufferPlanes.inc"

static bool
fbd_flip(MiniIOSurface * s, int32_t sw, int32_t sh, uint32_t swap_id, uint64_t now)
{
	uint32_t base = fbd_source(s, now);
	if (!base || !flip_config_scale((uint32_t) sw, (uint32_t) sh, s->info.bytesPerRow, s->info.pixelFormat)) {
		return false;
	}
	fbd_planes_disable();
	fbd_submit(s, base, swap_id);
	return true;
}

/* Only a submitted copy replaces the direct surface. Keep its mapping until that flip latches. */
static void
fbd_leave(void)
{
	if (fbd.liveBase == 0) {
		return;
	}
	fbd_planes_disable();
	fbd.liveBase = 0;
	fbd.previous = fbd.current;
	fbd.current = NULL;
	fbd.fallbacks++;
}

static bool
fbd_eligible(MiniIOSurface * s, const int32_t * src, const int32_t * dst, uint32_t displayW, uint32_t displayH,
    int32_t * out_sw, int32_t * out_sh)
{
	int32_t sx = src[0], sy = src[1], sw = src[2], sh = src[3];
	int32_t dx = dst[0], dy = dst[1], dw = dst[2], dh = dst[3];

	if (gFbDirect == 0 || fbd.failed || s == NULL || s->info.bytesPerElement != 4 ||
	    s->info.planeCount != 0 || s->info.width == 0 || s->info.height == 0 ||
	    (s->info.pixelFormat != FLIP_FOURCC_BGRA && s->info.pixelFormat != FLIP_FOURCC_L10R)) {
		return false;
	}
	if (sw <= 0 || sh <= 0) {
		sx = sy = 0;
		sw = (int32_t) s->info.width;
		sh = (int32_t) s->info.height;
	}
	if (dw <= 0 || dh <= 0) {
		dx = dy = 0;
		dw = (int32_t) displayW;
		dh = (int32_t) displayH;
	}
	/* the whole of one surface over the whole display: a part of either goes the copy way */
	if (sx != 0 || sy != 0 || (uint32_t) sw != s->info.width || (uint32_t) sh != s->info.height ||
	    dx != 0 || dy != 0 || dw != (int32_t) displayW || dh != (int32_t) displayH) {
		return false;
	}
	if (out_sw != NULL) *out_sw = sw;
	if (out_sh != NULL) *out_sh = sh;
	return true;
}

static bool
fbd_ensure_ready(uint32_t displayW, uint32_t displayH, uint32_t panelW, uint32_t panelH)
{
	if (!fbd.ready && !fbd_start(displayW, displayH, panelW, panelH)) {
		return false;
	}
	if (gFbDirect == 1 && fbd.islandGen != gFBIslandCfg.gen) {
		(void)fbd_island_reconfigure_guarded();
	}
	if (gFbDirect == 1 && gFBIslandCfg.enabled && !fbd.island) {
		return false;
	}
	return true;
}

/*
 * One swap straight to the panel, if this is a swap the pipes can take: one surface of 32-bit pixels
 * the pipes fetch, all of it, over the whole display. Anything else returns false and the caller draws
 * the frame as before. The domain is brought up on the first such swap, with the panel already running
 * from the splash buffers. The caller holds fLock and has waited for the GPU and for the flip before
 * this one.
 */
static bool
fbd_show(MiniIOSurface * s, const int32_t * src, const int32_t * dst, uint32_t displayW, uint32_t displayH,
    uint32_t panelW, uint32_t panelH, uint32_t swap_id)
{
	int32_t sw = 0, sh = 0;
	uint64_t now;
	bool done;

	if (!fbd_eligible(s, src, dst, displayW, displayH, &sw, &sh)) {
		return false;
	}
	if (!fbd_ensure_ready(displayW, displayH, panelW, panelH)) {
		return false;
	}
	now = mach_absolute_time();
	done = fbd_flip(s, sw, sh, swap_id, now);
	fbd_trim(now);
	return done;
}

/*
 * The loader's screenshots read the splash region and nothing else, and direct frames never get there.
 * While something is on the USB port a picture that stands still for FBD_MIRROR_AFTER_MS is copied into
 * the splash buffer last shown, once a second at most. One that never stands still that long (a camera's
 * preview, a game) is copied between two frames when the copy is FBD_MIRROR_APART_MS old, or that is tried
 * again as much later. When the next copy is due; 0: not until another frame.
 */
static uint64_t
fbd_mirror_due(void)
{
	uint64_t now = mach_absolute_time(), after, apart;

	if (fbd.liveBase == 0 || fbd.mirrored == fbd.shown || !annibale_battery_external()) {
		return 0;
	}
	nanoseconds_to_absolutetime(FBD_MIRROR_AFTER_MS * NSEC_PER_MSEC, &after);
	nanoseconds_to_absolutetime(FBD_MIRROR_APART_MS * NSEC_PER_MSEC, &apart);
	if (fbd.staleSince == 0) {
		fbd.staleSince = now;
	}
	after = fbd.mirroredAt != 0 && fbd.mirroredAt + apart > now + after ? fbd.mirroredAt + apart : now + after;
	return fbd.staleSince + apart < after ? fbd.staleSince + apart : after;
}

/* The copy itself, given up as soon as a swap is WAITING. The caller holds fLock. */
static void
fbd_mirror(const unsigned * waiting)
{
	MiniIOSurface * s = fbd.current;
	uint8_t * to = flip.va[flip.shown];
	uint32_t rows = dpuScale.src_h, stride = dpuScale.stride;

	fbd.staleSince = mach_absolute_time();          /* first: the presenter comes back at once for a time gone by */
	if (fbd.liveBase == 0 || s == NULL || !dpuScale.active || (uint64_t) rows * stride > flip.slot_bytes) {
		return;
	}
	for (uint32_t y = 0; y < rows; y += FBD_MIRROR_ROWS) {
		uint32_t n = rows - y < FBD_MIRROR_ROWS ? rows - y : FBD_MIRROR_ROWS;

		if (__atomic_load_n(waiting, __ATOMIC_RELAXED) != 0) {
			return;
		}
		fbd_copy_rows(to, y, n);
	}
	if (fbd.hud) {
		fbd_hud_mirror_blend(to, dpuScale.src_w, dpuScale.src_h, stride, dpuScale.fmt);
	}
	__builtin_arm_dsb(0xf);
	dpu_scale_report_scanout(flip.pa[flip.shown]);
	fbd.mirrored = fbd.shown;
	fbd.mirroredAt = mach_absolute_time();
	fbd.staleSince = 0;
}

/*
 * Before the kernel gives the machine back to the loader or turns the panel off: the frame on screen
 * copied into the boot framebuffer with the processor (the loader reads that buffer, and a surface's
 * pages are neither linear nor its own), the island overlay taken out of the mixers, the pipes pointed
 * back at the boot framebuffer and the bootloader's own context bank given back to the display's
 * streams. Nothing here sleeps: the other processors are already stopped. With POWEROFF the pixels are
 * not copied -- the caller blanks the buffers -- and only the hardware is handed back.
 */
static bool
fbd_quiesce(bool poweroff)
{
	MiniIOSurface * s = fbd.current;
	uint8_t * boot_base = flip.va[0];
	uint32_t boot_stride = dpuScale.boot[0].ystride0;
	bool drawn = poweroff;

	if (!fbd.ready && !fbs.routed) {
		return true;
	}
	if (!flip_taken(40000, false)) {
		return false;
	}
	if (!poweroff && s != NULL && boot_base != NULL && boot_stride >= fbd.panelW * 4u &&
	    (uint64_t) fbd.panelH * boot_stride <= flip.bytes && s->kbase != NULL &&
	    dpuScale.src_w != 0 && dpuScale.src_h != 0 && dpuScale.stride != 0) {
		const uint8_t * pixels = s->pixels();
		bool l10r = dpuScale.fmt == FLIP_FOURCC_L10R;

		for (uint32_t y = 0; y < fbd.panelH; y++) {
			uint32_t sy = (uint32_t) ((uint64_t) y * dpuScale.src_h / fbd.panelH);
			const uint32_t * from = (const uint32_t *) (const void *) (pixels + (size_t) sy * dpuScale.stride);
			uint32_t * to = (uint32_t *) (void *) (boot_base + (size_t) y * boot_stride);

			for (uint32_t x = 0; x < fbd.panelW; x++) {
				uint32_t sx = (uint32_t) ((uint64_t) x * dpuScale.src_w / fbd.panelW);

				to[x] = fbd.under.surface ? fbd_pair_pixel(sx, sy, from[sx]) :
				    (l10r ? dpu_scale_l10r_to_bgra(from[sx]) : from[sx]);
			}
		}
		drawn = true;
	}
	if (fbd.hud) {
		fbd_hud_unstage(false);
	}
	if (fbd.island) {
		fbd_island_unstage();
	}
	fbd_planes_disable();
	fbd.liveBase = 0;
	flip_restore_boot_scale();
	flip_program(0);
	if (!flip_taken(40000, false)) {
		annibale_tl("fb return: display still using scanout mappings\n");
		return false;
	}
	fbd_planes_retire();
	fbd.ready = false;
	fbd.current = NULL;
	fbd.previous = NULL;
	bool unrouted = fbs_unroute(true);

	if (!drawn || !unrouted) {
		annibale_tl("fb return: direct scanout handed back drawn=%u taken=1 unrouted=%u\n",
		    drawn ? 1u : 0u, unrouted ? 1u : 0u);
	}
	return unrouted;
}

/*
 * MiniIOSurface.cpp asks before it allocates the pixels of a surface meant for the display
 * (IOSurfaceMemoryRegion PurpleGfxMem). In one run of physical memory the display's table maps it in
 * 2 MB blocks, a handful of table walks a frame instead of three thousand; scattered pages do as well.
 */
bool
MiniIOMobileFramebufferWantsContinuous(uint32_t width, uint32_t height)
{
	return gFbDirect != 0 && !fbd.failed && fbd.displayW != 0 && width == fbd.displayW && height == fbd.displayH;
}

/* Count copy submissions separately from direct-to-copy transitions. */
static void
fbd_copy_result(bool drew)
{
	if (gFbPlanes == 1 && flip.ready) {
		fbd.copied += drew;
		fbd.skipped += !drew;
	}
}

static void
fbd_report(void)
{
	uint64_t at = 0;
	uint32_t fsr = fbd.ready ? fbs_fault(&at) : 0;

	if (fsr != 0) {
		IOLog("MiniIOMobileFramebuffer: direct: the display read an address its tables do not have: FSR %#x at %#llx\n",
		    fsr, (unsigned long long) at);
	}
	if (gFbPlanes == 1 && flip.ready) {
		IOLog("MiniIOMobileFramebuffer: planes: single=%llu paired=%llu copied=%llu skipped=%llu retained_video=%llu\n",
		    fbd.frames - fbd.under.frames, fbd.under.frames, fbd.copied, fbd.skipped, fbd.under.reused);
		fbd.under.frames = fbd.under.reused = fbd.copied = fbd.skipped = 0;
		if (fbd.ready) {
			fbd_trim(mach_absolute_time());
		}
	}
	if (fbd.frames == 0) {
		return;
	}
	IOLog("MiniIOMobileFramebuffer: direct: %llu frames straight from their surfaces, %llu times back to the copy "
	    "path; %llu surfaces mapped, %llu unmapped for want of room\n", fbd.frames, fbd.fallbacks, fbd.maps_made,
	    fbd.evictions);
	fbd.frames = 0;
	fbd.fallbacks = 0;
}
