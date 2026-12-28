/* LK can run this loader from RAM while Android is active. Only identified images
 * can name a writable loader slot. Never infer it from the active GPT bit. */
#ifndef SLOT_CHOICE_H
#define SLOT_CHOICE_H

#define SLOT_HEAD_BYTES 8192u
#define SLOT_LOADER_MARKER "hackios.loader=xnuloader"

enum slot_kind { SLOT_UNKNOWN, SLOT_LOADER, SLOT_ANDROID };

static uint32_t
slot_u32(const uint8_t *p)
{
	uint32_t v;
	memcpy(&v, p, sizeof(v));
	return v;
}

/* len is the available prefix. capacity is the partition or staged file size. */
static enum slot_kind
boot_image_kind(const uint8_t *head, uint64_t len, uint64_t capacity, int require_os)
{
	if (len < 48 || memcmp(head, "ANDROID!", 8) != 0) return SLOT_UNKNOWN;
	uint32_t version = slot_u32(head + 40);
	uint32_t page = slot_u32(head + 36);
	uint64_t kernel = slot_u32(head + 8);
	uint64_t ramdisk = slot_u32(head + 16);
	uint32_t os = slot_u32(head + 44);
	uint64_t signature = 0;
	if (version == 1) {
		if (page != 2048 && page != 4096) return SLOT_UNKNOWN;
	} else if (version == 3 || version == 4) {
		uint32_t size = version == 3 ? 1580 : 1584;
		if (len < size || slot_u32(head + 20) != size || slot_u32(head + 24) ||
		    slot_u32(head + 28) || slot_u32(head + 32) || page) return SLOT_UNKNOWN;
		page = 4096;
		ramdisk = slot_u32(head + 12);
		os = slot_u32(head + 16);
		if (version == 4) signature = slot_u32(head + 1580);
	} else {
		return SLOT_UNKNOWN;
	}
	uint64_t rd = page + (kernel + page - 1) / page * page;
	if (kernel < 3 || page + 3 > len || page + kernel > capacity ||
	    (ramdisk && rd + ramdisk > capacity) ||
	    (signature && rd + (ramdisk + page - 1) / page * page + signature > capacity)) return SLOT_UNKNOWN;
	int gzip = head[page] == 0x1f && head[page + 1] == 0x8b;
	if (version == 1) return gzip && (!require_os || os) ? SLOT_LOADER : SLOT_UNKNOWN;

	/* The marker is the complete cmdline including its terminator. Unmarked
	 * gzip may be a hand-repacked loader or an Android kernel. */
	int marked = memcmp(head + 44, SLOT_LOADER_MARKER, sizeof(SLOT_LOADER_MARKER)) == 0;
	if (marked) return gzip && head[page + 2] == 8 && os ? SLOT_LOADER : SLOT_UNKNOWN;
	if (version == 4 && !gzip && kernel >= 60 && len >= page + 60 &&
	    memcmp(head + page + 56, "ARMd", 4) == 0) return SLOT_ANDROID;
	return SLOT_UNKNOWN;
}

static void
slot_choose(enum slot_kind a, enum slot_kind b, char *loader, char *android)
{
	if (a == SLOT_LOADER && b == SLOT_ANDROID) {
		*loader = 'a';
		*android = 'b';
	} else if (b == SLOT_LOADER && a == SLOT_ANDROID) {
		*loader = 'b';
		*android = 'a';
	} else {
		*loader = 0;
		*android = 0;
	}
}

#endif
