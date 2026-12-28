/*
 * Shared ABI between tools/usb_inject.py (host injector) and AnnibaleUsbInit.cpp (XNU kernel)
 * for the 544 KiB reserved native-USB sections (S8 K1).
 *
 * Pure C11/C++ compatible so host tests compile and verify the exact production validator
 * under AddressSanitizer and UndefinedBehaviorSanitizer.
 */
#ifndef _IOKIT_ANNIBALE_USB_STAMP_H
#define _IOKIT_ANNIBALE_USB_STAMP_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Fixed 16 KiB-aligned capacities matching osfmk/arm64/annibale_usb_reserve.s. */
#define ANNIBALE_USB_RO_CAP            0x18000u  /*  96 KiB: __TEXT,__usb_ro */
#define ANNIBALE_USB_TEXT_CAP          0x58000u  /* 352 KiB: __TEXT_EXEC,__usb_text */
#define ANNIBALE_USB_CONST_CAP         0x10000u  /*  64 KiB: __DATA_CONST,__usb_const */
#define ANNIBALE_USB_DATA_CAP          0x08000u  /*  32 KiB: __DATA,__usb_data */

#define ANNIBALE_USB_STAMP_MAGIC       0x31425355424e4e41ULL /* "ANNBUSB1" */
#define ANNIBALE_USB_STAMP_VERSION     1u
#define ANNIBALE_USB_STAMP_PAGE        0x1000u
#define ANNIBALE_USB_KEXT_COUNT        4u
#define ANNIBALE_USB_MAX_MOD_INITS     64u

/* Fixed kalloc view layouts for XNU 12377 arm64 (osfmk/kern/kalloc.h, zalloc.h). */
#define ANNIBALE_USB_KT_VIEW_SIZE      64u       /* sizeof(struct kalloc_type_view) */
#define ANNIBALE_USB_KV_VIEW_SIZE      80u       /* sizeof(struct kalloc_type_var_view) */
#define ANNIBALE_USB_KT_PROCESSED_BIT  0x8000u   /* KT_PROCESSED */
#define ANNIBALE_USB_KV_VERSION_1      1u        /* KT_V1 */

struct annibale_usb_stamp {
	uint64_t magic;
	uint32_t version;
	uint32_t stamp_size;
	char     ios_build[16];
	uint8_t  bind_sha256[32];
	uint8_t  kc_sha256[32];
	uint64_t ro_base_va;
	uint64_t text_base_va;
	uint64_t const_base_va;
	uint64_t data_base_va;
	uint32_t ro_used;
	uint32_t text_used;
	uint32_t const_used;
	uint32_t data_used;
	uint32_t xml_off;
	uint32_t xml_len;
	uint32_t mod_init_count;
	uint32_t kalloc_type_count;
	uint32_t kalloc_var_count;
	uint32_t kext_count;
	uint32_t mod_init_off[ANNIBALE_USB_KEXT_COUNT];
	uint32_t mod_init_cnt[ANNIBALE_USB_KEXT_COUNT];
	uint32_t kalloc_type_off[ANNIBALE_USB_KEXT_COUNT];
	uint32_t kalloc_type_cnt[ANNIBALE_USB_KEXT_COUNT];
	uint32_t kalloc_var_off[ANNIBALE_USB_KEXT_COUNT];
	uint32_t kalloc_var_cnt[ANNIBALE_USB_KEXT_COUNT];
	uint32_t xdci_vtable_off;
	uint32_t expected_controller_sz;
	uint32_t expected_xdci_sz;
	uint32_t expected_personalities;
	uint32_t header_crc32;
	uint8_t  reserved[228];
};

#ifdef __cplusplus
static_assert(sizeof(struct annibale_usb_stamp) == 512, "annibale_usb_stamp must be 512 bytes");
#else
_Static_assert(sizeof(struct annibale_usb_stamp) == 512, "annibale_usb_stamp must be 512 bytes");
#endif

static inline uint32_t
annibale_usb_crc32(const void *buf, size_t len)
{
	const uint8_t *p = (const uint8_t *)buf;
	uint32_t crc = 0xffffffffu;

	for (size_t i = 0; i < len; i++) {
		crc ^= p[i];
		for (int b = 0; b < 8; b++) {
			crc = (crc >> 1) ^ (0xedb88320u & (uint32_t)(-(int32_t)(crc & 1u)));
		}
	}
	return ~crc;
}

static inline uint16_t
annibale_usb_rd16(const uint8_t *p)
{
	uint16_t v = 0;
	memcpy(&v, p, sizeof(v));
	return v;
}

static inline uint32_t
annibale_usb_rd32(const uint8_t *p)
{
	uint32_t v = 0;
	memcpy(&v, p, sizeof(v));
	return v;
}

static inline uint64_t
annibale_usb_rd64(const uint8_t *p)
{
	uint64_t v = 0;
	memcpy(&v, p, sizeof(v));
	return v;
}

static inline int
annibale_usb_mem_contains(const uint8_t *hay, size_t hay_len, const char *needle)
{
	size_t nlen = strlen(needle);
	if (nlen == 0 || nlen > hay_len) {
		return 0;
	}
	for (size_t i = 0; i <= hay_len - nlen; i++) {
		if (memcmp(hay + i, needle, nlen) == 0) {
			return 1;
		}
	}
	return 0;
}

/*
 * Verify that an injected kalloc_type_view (64 B) has untouched static initial values:
 * zv_zone == NULL, zv_stats == NULL, zv_next == NULL, KT_PROCESSED == 0,
 * kt_zearly == NULL, kt_zsig == NULL.
 */
static inline int
annibale_usb_kalloc_type_untouched(const uint8_t *entry)
{
	uint64_t zv_zone  = annibale_usb_rd64(entry + 0x00);
	uint64_t zv_stats = annibale_usb_rd64(entry + 0x08);
	uint64_t zv_next  = annibale_usb_rd64(entry + 0x18);
	uint32_t kt_flags = annibale_usb_rd32(entry + 0x28);
	uint64_t zearly   = annibale_usb_rd64(entry + 0x30);
	uint64_t zsig     = annibale_usb_rd64(entry + 0x38);

	return zv_zone == 0 && zv_stats == 0 && zv_next == 0 &&
	    (kt_flags & ANNIBALE_USB_KT_PROCESSED_BIT) == 0 &&
	    zearly == 0 && zsig == 0;
}

/*
 * Verify that an injected kalloc_type_var_view (80 B) has untouched static initial values:
 * kt_version == KT_V1, kt_stats == NULL, kt_next == NULL, kt_heap_start == 0,
 * kt_zones[0..21] == 0, KT_PROCESSED == 0.
 */
static inline int
annibale_usb_kalloc_var_untouched(const uint8_t *entry)
{
	uint16_t ver      = annibale_usb_rd16(entry + 0x00);
	uint64_t kt_stats = annibale_usb_rd64(entry + 0x08);
	uint64_t kt_next  = annibale_usb_rd64(entry + 0x18);
	uint32_t kt_flags = annibale_usb_rd32(entry + 0x48);

	if (ver != ANNIBALE_USB_KV_VERSION_1 || kt_stats != 0 || kt_next != 0 ||
	    (kt_flags & ANNIBALE_USB_KT_PROCESSED_BIT) != 0) {
		return 0;
	}
	/* +0x20..+0x37: uint16_t kt_heap_start + uint8_t kt_zones[22] (24 bytes total). */
	for (size_t i = 0x20; i < 0x38; i++) {
		if (entry[i] != 0) {
			return 0;
		}
	}
	return 1;
}

static inline int
annibale_usb_range_ok(uint32_t off, uint32_t count, uint32_t elem_sz, uint32_t limit)
{
	uint64_t span = (uint64_t)count * (uint64_t)elem_sz;
	if (count == 0) {
		return 1;
	}
	if ((off & 7u) != 0 || span > (uint64_t)limit || (uint64_t)off > (uint64_t)limit - span) {
		return 0;
	}
	return 1;
}

/*
 * Validate the stamp header, runtime virtual addresses, section bounds, matching XML
 * (including absence of kext-loading bundle-id keys), mod_init_func targets, and all
 * kalloc_type / kalloc_var static views before executing any injected code.
 * Returns 1 on success, 0 on failure (writing a short static reason into *err_out).
 */
static inline int
annibale_usb_validate_stamp(const struct annibale_usb_stamp *st,
    uint64_t ro_va, uint64_t text_va, uint64_t const_va, uint64_t data_va,
    const uint8_t *ro_bytes, const uint8_t *const_bytes, const char **err_out)
{
	const char *err = NULL;
	uint32_t sum_mi = 0, sum_kt = 0, sum_kv = 0;

	if (st == NULL || ro_bytes == NULL || const_bytes == NULL) {
		err = "null input";
		goto fail;
	}
	if (st->magic != ANNIBALE_USB_STAMP_MAGIC) {
		err = "stamp magic absent (kernel not injected)";
		goto fail;
	}
	if (st->version != ANNIBALE_USB_STAMP_VERSION || st->stamp_size != sizeof(*st)) {
		err = "unsupported stamp version or size";
		goto fail;
	}
	if (annibale_usb_crc32(st, offsetof(struct annibale_usb_stamp, header_crc32)) != st->header_crc32) {
		err = "stamp header CRC mismatch";
		goto fail;
	}
	if (st->ios_build[0] == '\0' || st->ios_build[sizeof(st->ios_build) - 1] != '\0') {
		err = "invalid ios_build string";
		goto fail;
	}
	if (st->ro_base_va != ro_va || st->text_base_va != text_va ||
	    st->const_base_va != const_va || st->data_base_va != data_va) {
		err = "reserved section runtime VA mismatch";
		goto fail;
	}
	if (st->ro_used < ANNIBALE_USB_STAMP_PAGE || st->ro_used > ANNIBALE_USB_RO_CAP ||
	    st->text_used == 0 || st->text_used > ANNIBALE_USB_TEXT_CAP ||
	    st->const_used == 0 || st->const_used > ANNIBALE_USB_CONST_CAP ||
	    st->data_used == 0 || st->data_used > ANNIBALE_USB_DATA_CAP) {
		err = "section used span out of reserved capacity";
		goto fail;
	}
	if (st->xml_len == 0 || st->xml_off < ANNIBALE_USB_STAMP_PAGE ||
	    (uint64_t)st->xml_off + (uint64_t)st->xml_len >= (uint64_t)st->ro_used) {
		err = "matching XML range out of bounds";
		goto fail;
	}
	if (ro_bytes[st->xml_off + st->xml_len] != '\0') {
		err = "matching XML missing NUL terminator";
		goto fail;
	}
	if (annibale_usb_mem_contains(ro_bytes + st->xml_off, st->xml_len, "CFBundleIdentifier") ||
	    annibale_usb_mem_contains(ro_bytes + st->xml_off, st->xml_len, "IOPersonalityPublisher")) {
		err = "matching XML still carries forbidden kext publisher key";
		goto fail;
	}
	if (st->kext_count != ANNIBALE_USB_KEXT_COUNT ||
	    st->mod_init_count == 0 || st->mod_init_count > ANNIBALE_USB_MAX_MOD_INITS ||
	    st->expected_personalities == 0 ||
	    st->expected_controller_sz == 0 || st->expected_xdci_sz == 0) {
		err = "invalid kext or metadata counts";
		goto fail;
	}
	if ((st->xdci_vtable_off & 7u) != 0 || st->xdci_vtable_off >= st->const_used) {
		err = "xdci vtable offset out of range";
		goto fail;
	}

	for (uint32_t k = 0; k < ANNIBALE_USB_KEXT_COUNT; k++) {
		if (!annibale_usb_range_ok(st->mod_init_off[k], st->mod_init_cnt[k], 8u, st->const_used) ||
		    !annibale_usb_range_ok(st->kalloc_type_off[k], st->kalloc_type_cnt[k], ANNIBALE_USB_KT_VIEW_SIZE, st->const_used) ||
		    !annibale_usb_range_ok(st->kalloc_var_off[k], st->kalloc_var_cnt[k], ANNIBALE_USB_KV_VIEW_SIZE, st->const_used)) {
			err = "kext metadata array out of __usb_const bounds";
			goto fail;
		}
		sum_mi += st->mod_init_cnt[k];
		sum_kt += st->kalloc_type_cnt[k];
		sum_kv += st->kalloc_var_cnt[k];

		for (uint32_t i = 0; i < st->mod_init_cnt[k]; i++) {
			uint64_t fn = annibale_usb_rd64(const_bytes + st->mod_init_off[k] + (size_t)i * 8u);
			if (fn < text_va || fn >= text_va + st->text_used || (fn & 3u) != 0) {
				err = "mod_init_func target outside __usb_text";
				goto fail;
			}
		}
		for (uint32_t i = 0; i < st->kalloc_type_cnt[k]; i++) {
			if (!annibale_usb_kalloc_type_untouched(
			    const_bytes + st->kalloc_type_off[k] + (size_t)i * ANNIBALE_USB_KT_VIEW_SIZE)) {
				err = "kalloc_type_view not in untouched initial state";
				goto fail;
			}
		}
		for (uint32_t i = 0; i < st->kalloc_var_cnt[k]; i++) {
			if (!annibale_usb_kalloc_var_untouched(
			    const_bytes + st->kalloc_var_off[k] + (size_t)i * ANNIBALE_USB_KV_VIEW_SIZE)) {
				err = "kalloc_type_var_view not in untouched initial state";
				goto fail;
			}
		}
	}
	if (sum_mi != st->mod_init_count || sum_kt != st->kalloc_type_count || sum_kv != st->kalloc_var_count) {
		err = "metadata total count mismatch";
		goto fail;
	}
	if (err_out != NULL) {
		*err_out = NULL;
	}
	return 1;

fail:
	if (err_out != NULL) {
		*err_out = err;
	}
	return 0;
}

#ifdef __cplusplus
}
#endif

#endif /* _IOKIT_ANNIBALE_USB_STAMP_H */
