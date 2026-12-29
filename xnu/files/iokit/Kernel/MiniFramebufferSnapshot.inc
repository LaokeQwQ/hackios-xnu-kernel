/*
 * MiniFramebufferSnapshot.inc: root-only zero-idle-overhead live scanout
 * framebuffer snapshot sysctl (kern.annibale.fb_snapshot) for Native USB
 * K90Remote / k90auto screenshots.
 *
 * Included by MiniFramebufferSysctls.inc (inside MiniIOMobileFramebuffer.cpp).
 * Safety invariants:
 *   - Root-only (proc_suser(current_proc()) == 0).
 *   - Zero persistent RAM allocation when idle; transient buffer freed unconditionally.
 *   - Never calls SYSCTL_OUT / copyout while holding owner->fLock.
 *   - Never touches MDSS hardware registers; safe when panel is dimmed/asleep.
 *   - Strictly bounds-checks active scanout backing store before memcpy.
 */

#define FB_SNAPSHOT_MAGIC       0x4630394bu /* 'K90F' LE */
#define FB_SNAPSHOT_MAX_BYTES   (32u * 1024u * 1024u)

struct fb_snapshot_hdr {
	uint32_t magic;
	uint32_t width;
	uint32_t height;
	uint32_t stride;
	uint32_t format;      /* FLIP_FOURCC_BGRA ('BGRA') or FLIP_FOURCC_L10R ('l10r') */
	uint32_t byte_count;
};

struct fb_snapshot_source {
	const uint8_t *pixels;
	uint32_t       width;
	uint32_t       height;
	uint32_t       stride;
	uint32_t       format;
	uint32_t       byte_count;
	bool           wc_row_copy;
};

static bool
fb_snapshot_resolve_locked(IOMobileFramebuffer *owner, struct fb_snapshot_source *out)
{
	memset(out, 0, sizeof(*out));
	if (owner == NULL) {
		return false;
	}

	const uint8_t *base = NULL;
	uint32_t w = 0, h = 0, stride = 0, fmt = FLIP_FOURCC_BGRA;
	uint64_t avail = 0;
	bool wc = false;

	if (fbd_active() && fbd.current != NULL && fbd.current->kbase != NULL &&
	    dpuScale.src_w > 0 && dpuScale.src_h > 0 && dpuScale.stride > 0) {
		MiniIOSurface *s = fbd.current;
		w = dpuScale.src_w;
		h = dpuScale.src_h;
		stride = dpuScale.stride;
		fmt = (dpuScale.fmt == FLIP_FOURCC_L10R) ? FLIP_FOURCC_L10R : FLIP_FOURCC_BGRA;
		if (s->info.allocSize > (uint64_t)s->info.offset) {
			avail = s->info.allocSize - (uint64_t)s->info.offset;
			base = s->pixels();
		}
	} else if (fbd.under.surface) {
		return false; /* The pair must have a valid direct source before its rows are read. */
	} else if (flip.ready && dpuScale.active && flip.va[flip.shown] != NULL &&
	    dpuScale.src_w > 0 && dpuScale.src_h > 0 && dpuScale.stride > 0) {
		w = dpuScale.src_w;
		h = dpuScale.src_h;
		stride = dpuScale.stride;
		fmt = (dpuScale.fmt == FLIP_FOURCC_L10R) ? FLIP_FOURCC_L10R : FLIP_FOURCC_BGRA;
		avail = flip.bytes;
		base = flip.va[flip.shown];
		wc = true;
	} else if (flip.ready && flip.va[flip.shown] != NULL &&
	    owner->fPanelWidth > 0 && owner->fPanelHeight > 0 && owner->fRowBytes > 0) {
		w = owner->fPanelWidth;
		h = owner->fPanelHeight;
		stride = owner->fRowBytes;
		fmt = FLIP_FOURCC_BGRA;
		avail = flip.bytes;
		base = flip.va[flip.shown];
		wc = true;
	} else if (vinfo.v_baseaddr != 0 &&
	    owner->fPanelWidth > 0 && owner->fPanelHeight > 0 && owner->fRowBytes > 0) {
		w = owner->fPanelWidth;
		h = owner->fPanelHeight;
		stride = owner->fRowBytes;
		fmt = FLIP_FOURCC_BGRA;
		avail = (uint64_t)owner->fRowBytes * (uint64_t)owner->fPanelHeight;
		base = (const uint8_t *)(uintptr_t)vinfo.v_baseaddr;
		wc = true;
	}

	if (base == NULL || w == 0 || h == 0 || stride < w * 4u) {
		return false;
	}
	uint64_t total = (uint64_t)stride * (uint64_t)h;
	if (total == 0 || total > avail || total > FB_SNAPSHOT_MAX_BYTES) {
		return false;
	}
	out->pixels = base;
	out->width = w;
	out->height = h;
	out->stride = stride;
	out->format = fmt;
	out->byte_count = (uint32_t)total;
	out->wc_row_copy = wc;
	return true;
}

static int
fb_snapshot_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	if (proc_suser(current_proc()) != 0) {
		return EPERM;
	}
	IOMobileFramebuffer *owner = gFBInstance;
	if (owner == NULL) {
		return ENODEV;
	}

	struct fb_snapshot_source src;
	IOLockLock(owner->fLock);
	bool ok = fb_snapshot_resolve_locked(owner, &src);
	IOLockUnlock(owner->fLock);
	if (!ok) {
		return EAGAIN;
	}

	struct fb_snapshot_hdr hdr = {
		.magic = FB_SNAPSHOT_MAGIC,
		.width = src.width,
		.height = src.height,
		.stride = src.stride,
		.format = src.format,
		.byte_count = src.byte_count,
	};
	size_t full_bytes = sizeof(hdr) + (size_t)hdr.byte_count;
	if (req->oldptr == USER_ADDR_NULL) {
		return SYSCTL_OUT(req, NULL, full_bytes);
	}
	if (req->oldlen == sizeof(hdr)) {
		return SYSCTL_OUT(req, &hdr, sizeof(hdr));
	}
	if (req->oldlen < full_bytes) {
		return ENOMEM;
	}

	size_t buf_cap = (size_t)hdr.byte_count;
	uint8_t *copy = (uint8_t *)IOMallocData(buf_cap);
	if (copy == NULL) {
		return ENOMEM;
	}

	IOLockLock(owner->fLock);
	ok = fb_snapshot_resolve_locked(owner, &src) && src.byte_count <= buf_cap;
	if (ok) {
		hdr.width = src.width;
		hdr.height = src.height;
		hdr.stride = src.stride;
		hdr.format = src.format;
		hdr.byte_count = src.byte_count;
		if (fbd.under.surface) {
			fbd_copy_rows(copy, 0, src.height);
		} else if (src.wc_row_copy) {
			for (uint32_t y = 0; y < src.height; y++) {
				size_t off = (size_t)y * (size_t)src.stride;
				memcpy(copy + off, src.pixels + off, (size_t)src.stride);
			}
		} else {
			memcpy(copy, src.pixels, (size_t)src.byte_count);
		}
	}
	IOLockUnlock(owner->fLock);

	int error = ok ? SYSCTL_OUT(req, &hdr, sizeof(hdr)) : EAGAIN;
	if (error == 0) {
		error = SYSCTL_OUT(req, copy, (size_t)hdr.byte_count);
	}
	IOFreeData(copy, buf_cap);
	return error;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, fb_snapshot, CTLTYPE_OPAQUE | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, fb_snapshot_sysctl, "",
    "Root-only transient snapshot of active scanout framebuffer (24 B K90F header + raw pixels)");
