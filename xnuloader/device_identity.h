/*
 * device_identity.h: per-device irreversible deterministic iOS identity derivation
 * for xnuloader (freestanding C11, integer-only, zero external dependencies).
 *
 * Reads the read-only Qualcomm SMEM SMEM_HW_SW_BUILD_ID (item 137, struct socinfo)
 * hardware serial number and QFPROM chip ID on SM8750 (annibale), then derives
 * domain-separated SHA-256 outputs for:
 *   - /serial-number (10-char unambiguous uppercase alphanumeric, iPhone 17 format)
 *   - /mlb-serial-number (17-char unambiguous uppercase alphanumeric)
 *   - /chosen/unique-chip-id (positive 53-bit non-zero ECID, clean 7-byte DER INTEGER)
 *   - /chosen/mac-address-wifi0 & /chosen/mac-address-bluetooth0 (distinct LAA unicast MACs)
 *
 * When no hardware seed is available (QEMU, unmapped SMEM, or zero serial_num),
 * falls back cleanly to the historical fixed placeholders without faulting.
 * Raw hardware seed bytes must never be printed to loader or kernel logs.
 */
#ifndef XNULOADER_DEVICE_IDENTITY_H
#define XNULOADER_DEVICE_IDENTITY_H

#include <stddef.h>
#include <stdint.h>

#define XNULOADER_SMEM_PHYS             0x81D00000ULL
#define XNULOADER_SMEM_SIZE             0x00200000u
#define XNULOADER_SMEM_GLOBAL_HOST      0xfffeu
#define XNULOADER_SMEM_CANARY           0xa5a5u
#define XNULOADER_SMEM_ITEM_SOCINFO     137u

#define XNULOADER_ID_SEED_BYTES         16u
#define XNULOADER_SERIAL_LEN            10u
#define XNULOADER_MLB_LEN               17u

#define XNULOADER_FALLBACK_SERIAL       "ANN00K900001"
#define XNULOADER_FALLBACK_MLB          "ANN00K900001MLB00"
#define XNULOADER_FALLBACK_ECID         0x0000414e4e30001ULL

struct xnuloader_device_identity {
	char     serial_number[32];
	char     mlb_serial_number[32];
	uint64_t unique_chip_id;
	uint8_t  wifi_mac[6];
	uint8_t  bt_mac[6];
	int      derived;
};

/* ---- Freestanding FIPS 180-4 SHA-256 ------------------------------------ */

static inline uint32_t
xnuloader_rotr32(uint32_t x, unsigned n)
{
	return (x >> n) | (x << (32u - n));
}

static void
xnuloader_sha256_transform(uint32_t state[8], const uint8_t block[64])
{
	static const uint32_t k[64] = {
		0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u,
		0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
		0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u,
		0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
		0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu,
		0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
		0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u,
		0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
		0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u,
		0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
		0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u,
		0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
		0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u,
		0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
		0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u,
		0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u,
	};
	uint32_t w[64];

	for (unsigned i = 0; i < 16u; i++) {
		w[i] = ((uint32_t)block[i * 4u] << 24) |
		    ((uint32_t)block[i * 4u + 1u] << 16) |
		    ((uint32_t)block[i * 4u + 2u] << 8) |
		    (uint32_t)block[i * 4u + 3u];
	}
	for (unsigned i = 16u; i < 64u; i++) {
		uint32_t s0 = xnuloader_rotr32(w[i - 15u], 7u) ^
		    xnuloader_rotr32(w[i - 15u], 18u) ^ (w[i - 15u] >> 3);
		uint32_t s1 = xnuloader_rotr32(w[i - 2u], 17u) ^
		    xnuloader_rotr32(w[i - 2u], 19u) ^ (w[i - 2u] >> 10);
		w[i] = w[i - 16u] + s0 + w[i - 7u] + s1;
	}

	uint32_t a = state[0], b = state[1], c = state[2], d = state[3];
	uint32_t e = state[4], f = state[5], g = state[6], h = state[7];

	for (unsigned i = 0; i < 64u; i++) {
		uint32_t S1 = xnuloader_rotr32(e, 6u) ^ xnuloader_rotr32(e, 11u) ^ xnuloader_rotr32(e, 25u);
		uint32_t ch = (e & f) ^ ((~e) & g);
		uint32_t t1 = h + S1 + ch + k[i] + w[i];
		uint32_t S0 = xnuloader_rotr32(a, 2u) ^ xnuloader_rotr32(a, 13u) ^ xnuloader_rotr32(a, 22u);
		uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
		uint32_t t2 = S0 + maj;

		h = g; g = f; f = e; e = d + t1;
		d = c; c = b; b = a; a = t1 + t2;
	}
	state[0] += a; state[1] += b; state[2] += c; state[3] += d;
	state[4] += e; state[5] += f; state[6] += g; state[7] += h;
}

static void
xnuloader_sha256(const uint8_t *msg, size_t len, uint8_t digest[32])
{
	uint32_t state[8] = {
		0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
		0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u,
	};
	uint8_t tail[64];
	size_t off = 0;

	while (off + 64u <= len) {
		xnuloader_sha256_transform(state, msg + off);
		off += 64u;
	}
	size_t rem = len - off;
	for (size_t i = 0; i < 64u; i++) {
		tail[i] = (i < rem) ? msg[off + i] : 0u;
	}
	tail[rem] = 0x80u;
	if (rem >= 56u) {
		xnuloader_sha256_transform(state, tail);
		for (size_t i = 0; i < 64u; i++) {
			tail[i] = 0u;
		}
	}
	uint64_t bits = (uint64_t)len * 8ULL;
	for (unsigned i = 0; i < 8u; i++) {
		tail[56u + i] = (uint8_t)(bits >> (56u - i * 8u));
	}
	xnuloader_sha256_transform(state, tail);

	for (unsigned i = 0; i < 8u; i++) {
		digest[i * 4u]      = (uint8_t)(state[i] >> 24);
		digest[i * 4u + 1u] = (uint8_t)(state[i] >> 16);
		digest[i * 4u + 2u] = (uint8_t)(state[i] >> 8);
		digest[i * 4u + 3u] = (uint8_t)state[i];
	}
}

/* ---- Read-only Qualcomm SMEM SMEM_HW_SW_BUILD_ID (137) parser ----------- */

static inline int
xnuloader_smem_peek(const volatile uint8_t *base, uint32_t smem_size, uint32_t off, uint8_t *dst, uint32_t n)
{
	if (base == NULL || (uint64_t)off + (uint64_t)n > (uint64_t)smem_size) {
		return 0;
	}
	for (uint32_t i = 0; i < n; i++) {
		dst[i] = base[off + i];
	}
	return 1;
}

static void
xnuloader_zero_bytes(void *p, size_t n)
{
	volatile uint8_t *vp = (volatile uint8_t *)p;

	for (size_t i = 0; i < n; i++) {
		vp[i] = 0u;
	}
}

static inline uint16_t
xnuloader_le16(const uint8_t *p)
{
	return (uint16_t)((uint16_t)p[0] | (uint16_t)((uint16_t)p[1] << 8));
}

static inline uint32_t
xnuloader_le32(const uint8_t *p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline void
xnuloader_put_le32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
	p[2] = (uint8_t)(v >> 16);
	p[3] = (uint8_t)(v >> 24);
}

static uint32_t
xnuloader_smem_find_partitioned_item(const volatile uint8_t *base, uint32_t smem_size,
    uint32_t wanted, uint32_t *size_out)
{
	uint8_t hdr[32], ent[48], prt[32], item[16];
	uint32_t toc_off = smem_size >= 0x1000u ? (smem_size - 0x1000u) : 0u;

	if (!xnuloader_smem_peek(base, smem_size, toc_off, hdr, sizeof(hdr)) ||
	    hdr[0] != '$' || hdr[1] != 'T' || hdr[2] != 'O' || hdr[3] != 'C') {
		toc_off = 0u;
		if (!xnuloader_smem_peek(base, smem_size, toc_off, hdr, sizeof(hdr)) ||
		    hdr[0] != '$' || hdr[1] != 'T' || hdr[2] != 'O' || hdr[3] != 'C') {
			return 0u;
		}
	}
	uint32_t count = xnuloader_le32(hdr + 8u);
	if (count > 64u) {
		count = 64u;
	}
	uint32_t part_off = 0u, part_size = 0u, cacheline = 0u;
	for (uint32_t i = 0; i < count; i++) {
		if (!xnuloader_smem_peek(base, smem_size, toc_off + 32u + i * 48u, ent, sizeof(ent))) {
			return 0u;
		}
		uint32_t off = xnuloader_le32(ent + 0u);
		uint32_t sz = xnuloader_le32(ent + 4u);
		uint16_t h0 = xnuloader_le16(ent + 12u);
		uint16_t h1 = xnuloader_le16(ent + 14u);
		uint32_t cl = xnuloader_le32(ent + 16u);
		if (off == 0u || sz == 0u || (uint64_t)off + (uint64_t)sz > (uint64_t)smem_size) {
			continue;
		}
		if (h0 != XNULOADER_SMEM_GLOBAL_HOST || h1 != XNULOADER_SMEM_GLOBAL_HOST) {
			continue;
		}
		if (!xnuloader_smem_peek(base, smem_size, off, prt, sizeof(prt)) ||
		    prt[0] != '$' || prt[1] != 'P' || prt[2] != 'R' || prt[3] != 'T') {
			return 0u;
		}
		part_off = off;
		part_size = xnuloader_le32(prt + 8u);
		if (part_size > sz) {
			return 0u;
		}
		cacheline = cl;
		break;
	}
	if (part_off == 0u) {
		return 0u;
	}
	uint32_t free_uncached = xnuloader_le32(prt + 12u);
	uint32_t free_cached = xnuloader_le32(prt + 16u);
	if (part_size < 32u || free_uncached > part_size || free_cached > part_size ||
	    free_uncached > free_cached || (uint64_t)part_off + (uint64_t)part_size > (uint64_t)smem_size) {
		return 0u;
	}

	/* Scan uncached entries forward from offset 32. */
	for (uint32_t at = 32u; (uint64_t)at + 16ULL <= (uint64_t)free_uncached; ) {
		if (!xnuloader_smem_peek(base, smem_size, part_off + at, item, sizeof(item))) {
			break;
		}
		uint16_t canary = xnuloader_le16(item + 0u);
		uint16_t id = xnuloader_le16(item + 2u);
		uint32_t sz = xnuloader_le32(item + 4u);
		uint16_t pad_data = xnuloader_le16(item + 8u);
		uint16_t pad_hdr = xnuloader_le16(item + 10u);
		if (canary != XNULOADER_SMEM_CANARY || pad_data > sz || sz > part_size) {
			break;
		}
		uint64_t data = (uint64_t)part_off + (uint64_t)at + 16ULL + (uint64_t)pad_hdr;
		if (data + (uint64_t)sz > (uint64_t)part_off + (uint64_t)free_uncached ||
		    data + (uint64_t)sz > (uint64_t)smem_size) {
			break;
		}
		if (id == wanted) {
			*size_out = sz - pad_data;
			return (uint32_t)data;
		}
		uint64_t step = 16ULL + (uint64_t)pad_hdr + (uint64_t)sz;
		if ((uint64_t)at + step > (uint64_t)free_uncached) {
			break;
		}
		at = (uint32_t)((uint64_t)at + step);
	}

	/* Scan cached entries backward from part_size - cacheline. */
	if (cacheline >= 16u && cacheline <= part_size) {
		for (uint32_t at = part_size - cacheline;
		    (uint64_t)at >= (uint64_t)free_cached && at < part_size; ) {
			if (!xnuloader_smem_peek(base, smem_size, part_off + at, item, sizeof(item))) {
				break;
			}
			uint16_t canary = xnuloader_le16(item + 0u);
			uint16_t id = xnuloader_le16(item + 2u);
			uint32_t sz = xnuloader_le32(item + 4u);
			uint16_t pad_data = xnuloader_le16(item + 8u);
			uint16_t pad_hdr = xnuloader_le16(item + 10u);
			if (canary != XNULOADER_SMEM_CANARY || pad_data > sz ||
			    (uint64_t)sz > (uint64_t)at - (uint64_t)free_cached) {
				break;
			}
			uint64_t sub = (uint64_t)pad_hdr + (uint64_t)sz;
			if ((uint64_t)at < sub) {
				break;
			}
			uint64_t data = (uint64_t)part_off + ((uint64_t)at - sub);
			if (data < (uint64_t)part_off + (uint64_t)free_cached ||
			    data + (uint64_t)sz > (uint64_t)part_off + (uint64_t)part_size ||
			    data + (uint64_t)sz > (uint64_t)smem_size) {
				break;
			}
			if (id == wanted) {
				*size_out = sz - pad_data;
				return (uint32_t)data;
			}
			uint64_t decr = sub + (uint64_t)cacheline;
			if ((uint64_t)at < decr) {
				break;
			}
			at = (uint32_t)((uint64_t)at - decr);
		}
	}
	return 0u;
}

static uint32_t
xnuloader_smem_find_legacy_item(const volatile uint8_t *base, uint32_t smem_size,
    uint32_t wanted, uint32_t *size_out)
{
	uint8_t init_raw[4], ent[16];

	if (wanted >= 512u || smem_size < 0x1000u) {
		return 0u;
	}
	if (!xnuloader_smem_peek(base, smem_size, 0xc0u, init_raw, sizeof(init_raw)) ||
	    xnuloader_le32(init_raw) == 0u) {
		return 0u;
	}
	if (!xnuloader_smem_peek(base, smem_size, 0xd0u + wanted * 16u, ent, sizeof(ent))) {
		return 0u;
	}
	uint32_t allocated = xnuloader_le32(ent + 0u);
	uint32_t offset = xnuloader_le32(ent + 4u);
	uint32_t size = xnuloader_le32(ent + 8u);
	uint32_t aux_base = xnuloader_le32(ent + 12u);
	if (allocated == 0u || aux_base != 0u || offset < 0x1000u || size == 0u ||
	    (uint64_t)offset + (uint64_t)size > (uint64_t)smem_size) {
		return 0u;
	}
	*size_out = size;
	return offset;
}

/*
 * Extract a 16-byte persistent silicon seed from SMEM_HW_SW_BUILD_ID (137).
 * Field offsets verified against SM8750 ChipInfoDxe.efi (0x5bac..0x5c2c, 0x35f8, 0x3628):
 *   +0x00 fmt (major==0, minor>=10), +0x04 id, +0x5c foundry_id,
 *   +0x60 serial_num (non-zero per-die QFPROM fuse), +0x78 qfprom_chip_id (fmt>=12).
 */
static int
xnuloader_read_smem_socinfo_seed(const volatile uint8_t *smem_base, uint32_t smem_size,
    uint8_t seed_out[XNULOADER_ID_SEED_BYTES])
{
	uint32_t size = 0u;
	uint32_t off = xnuloader_smem_find_partitioned_item(smem_base, smem_size,
	    XNULOADER_SMEM_ITEM_SOCINFO, &size);
	if (off == 0u) {
		off = xnuloader_smem_find_legacy_item(smem_base, smem_size,
		    XNULOADER_SMEM_ITEM_SOCINFO, &size);
	}
	if (off == 0u || size < 0x64u) {
		return 0;
	}
	uint8_t soc[0x7cu];
	uint32_t want = size >= sizeof(soc) ? (uint32_t)sizeof(soc) : 0x64u;
	if (!xnuloader_smem_peek(smem_base, smem_size, off, soc, want)) {
		return 0;
	}
	uint32_t fmt = xnuloader_le32(soc + 0x00u);
	uint32_t soc_id = xnuloader_le32(soc + 0x04u);
	uint32_t foundry_id = xnuloader_le32(soc + 0x5cu);
	uint32_t serial_num = xnuloader_le32(soc + 0x60u);
	uint32_t qfprom_chip_id = (want >= 0x7cu && (fmt & 0xffffu) >= 12u) ? xnuloader_le32(soc + 0x78u) : 0u;

	if ((fmt >> 16) != 0u || (fmt & 0xffffu) < 10u || soc_id == 0u || serial_num == 0u) {
		return 0;
	}
	xnuloader_put_le32(seed_out + 0u, soc_id);
	xnuloader_put_le32(seed_out + 4u, foundry_id);
	xnuloader_put_le32(seed_out + 8u, serial_num);
	xnuloader_put_le32(seed_out + 12u, qfprom_chip_id);
	return 1;
}

/* ---- Domain-separated irreversible derivation --------------------------- */

static void
xnuloader_derive_domain_hash(const char *domain, const uint8_t *seed, size_t seed_len, uint8_t out[32])
{
	static const char prefix[] = "hackios-annibale-id-v1:";
	uint8_t buf[96];
	size_t n = 0;

	for (size_t i = 0; prefix[i] != '\0' && n < sizeof(buf); i++) {
		buf[n++] = (uint8_t)prefix[i];
	}
	for (size_t i = 0; domain[i] != '\0' && n < sizeof(buf); i++) {
		buf[n++] = (uint8_t)domain[i];
	}
	if (n < sizeof(buf)) {
		buf[n++] = 0u;
	}
	for (size_t i = 0; i < seed_len && n < sizeof(buf); i++) {
		buf[n++] = seed[i];
	}
	xnuloader_sha256(buf, n, out);
	xnuloader_zero_bytes(buf, sizeof(buf));
}

/* Extract COUNT unbiased 5-bit symbols from a 256-bit digest into 32-char Apple-safe alphabet. */
static void
xnuloader_encode_base32(const uint8_t digest[32], char *out, unsigned count)
{
	/* 32-char unambiguous uppercase alphabet (excludes I, O, U, Z). */
	static const char alpha[33] = "0123456789ABCDEFGHJKLMNPQRSTVWXY";

	for (unsigned i = 0; i < count; i++) {
		unsigned bit_pos = i * 5u;
		unsigned byte_idx = bit_pos / 8u;
		unsigned bit_off = bit_pos % 8u;
		unsigned pair = ((unsigned)digest[byte_idx] << 8) | (unsigned)digest[byte_idx + 1u];
		unsigned idx = (pair >> (11u - bit_off)) & 0x1fu;
		out[i] = alpha[idx];
	}
	out[count] = '\0';
}

static void
xnuloader_derive_device_identity(const uint8_t *seed, size_t seed_len,
    struct xnuloader_device_identity *out)
{
	static const char fb_serial[] = XNULOADER_FALLBACK_SERIAL;
	static const char fb_mlb[] = XNULOADER_FALLBACK_MLB;
	static const uint8_t fb_wifi[6] = { 0x02, 0x41, 0x4e, 0x4e, 0x00, 0x01 };
	static const uint8_t fb_bt[6]   = { 0x02, 0x41, 0x4e, 0x4e, 0x00, 0x02 };

	for (size_t i = 0; i < sizeof(out->serial_number); i++) {
		out->serial_number[i] = 0;
	}
	for (size_t i = 0; i < sizeof(out->mlb_serial_number); i++) {
		out->mlb_serial_number[i] = 0;
	}

	int nonzero = 0;
	if (seed != NULL && seed_len > 0u) {
		for (size_t i = 0; i < seed_len; i++) {
			if (seed[i] != 0u) {
				nonzero = 1;
				break;
			}
		}
	}
	if (!nonzero) {
		for (size_t i = 0; i < sizeof(fb_serial); i++) {
			out->serial_number[i] = fb_serial[i];
		}
		for (size_t i = 0; i < sizeof(fb_mlb); i++) {
			out->mlb_serial_number[i] = fb_mlb[i];
		}
		out->unique_chip_id = XNULOADER_FALLBACK_ECID;
		for (unsigned i = 0; i < 6u; i++) {
			out->wifi_mac[i] = fb_wifi[i];
			out->bt_mac[i] = fb_bt[i];
		}
		out->derived = 0;
		return;
	}

	uint8_t d[32];

	xnuloader_derive_domain_hash("serial", seed, seed_len, d);
	xnuloader_encode_base32(d, out->serial_number, XNULOADER_SERIAL_LEN);

	xnuloader_derive_domain_hash("mlb", seed, seed_len, d);
	xnuloader_encode_base32(d, out->mlb_serial_number, XNULOADER_MLB_LEN);

	xnuloader_derive_domain_hash("mac-wifi0", seed, seed_len, d);
	for (unsigned i = 0; i < 6u; i++) {
		out->wifi_mac[i] = d[i];
	}
	out->wifi_mac[0] = (uint8_t)((out->wifi_mac[0] & 0xfcu) | 0x02u);

	xnuloader_derive_domain_hash("mac-bt0", seed, seed_len, d);
	for (unsigned i = 0; i < 6u; i++) {
		out->bt_mac[i] = d[i];
	}
	out->bt_mac[0] = (uint8_t)((out->bt_mac[0] & 0xfcu) | 0x02u);
	int same_mac = 1;
	for (unsigned i = 0; i < 6u; i++) {
		if (out->bt_mac[i] != out->wifi_mac[i]) {
			same_mac = 0;
			break;
		}
	}
	if (same_mac) {
		out->bt_mac[5] ^= 0x01u;
	}

	xnuloader_derive_domain_hash("ecid", seed, seed_len, d);
	uint64_t raw_ecid = ((uint64_t)d[0] << 56) | ((uint64_t)d[1] << 48) |
	    ((uint64_t)d[2] << 40) | ((uint64_t)d[3] << 32) |
	    ((uint64_t)d[4] << 24) | ((uint64_t)d[5] << 16) |
	    ((uint64_t)d[6] << 8)  | (uint64_t)d[7];
	/* Positive 53-bit Apple ECID range (0x0001_0000_0000_0000..0x001f_ffff_ffff_ffff):
	 * always non-zero, 52 bits of entropy, clean 7-byte ASN.1 DER INTEGER encoding. */
	out->unique_chip_id = (raw_ecid & 0x001fffffffffffffULL) | 0x0001000000000000ULL;
	out->derived = 1;
	xnuloader_zero_bytes(d, sizeof(d));
}

#ifdef XNULOADER_EFI_H
static int
xnuloader_memmap_covers(efi_boot_services *bs, uint64_t addr, uint64_t size)
{
	static uint8_t map_buf[65536];
	uint64_t map_size = sizeof(map_buf), map_key = 0, desc_size = 0;
	uint32_t desc_ver = 0;

	if (size == 0u || addr > UINT64_MAX - size) {
		return 0;
	}
	if (bs == NULL || bs->get_memory_map == NULL ||
	    EFI_ERROR(bs->get_memory_map(&map_size, map_buf, &map_key, &desc_size, &desc_ver)) ||
	    desc_size < sizeof(efi_memory_descriptor) || map_size > sizeof(map_buf)) {
		return 0;
	}
	uint64_t end = addr + size;
	for (uint64_t off = 0; off + desc_size <= map_size; off += desc_size) {
		efi_memory_descriptor *d = (efi_memory_descriptor *)(map_buf + off);
		if (d->type == 8u || d->pages == 0u || d->pages > ((UINT64_MAX - d->phys_start) >> 12)) {
			continue;
		}
		uint64_t lo = d->phys_start;
		uint64_t hi = lo + (d->pages << 12);
		if (lo <= addr && hi >= end) {
			return 1;
		}
	}
	return 0;
}

static void
xnuloader_resolve_device_identity_from(int is_annibale, efi_boot_services *bs,
    uint64_t smem_phys, const volatile uint8_t *smem_ptr, uint32_t smem_size,
    struct xnuloader_device_identity *out)
{
	uint8_t hw_seed[XNULOADER_ID_SEED_BYTES];
	int ok = 0;

	if (is_annibale && smem_ptr != NULL && xnuloader_memmap_covers(bs, smem_phys, smem_size)) {
		ok = xnuloader_read_smem_socinfo_seed(smem_ptr, smem_size, hw_seed);
	}
	xnuloader_derive_device_identity(ok ? hw_seed : NULL, ok ? sizeof(hw_seed) : 0u, out);
	xnuloader_zero_bytes(hw_seed, sizeof(hw_seed));
}

static void
xnuloader_resolve_device_identity(int is_annibale, efi_boot_services *bs,
    struct xnuloader_device_identity *out)
{
	xnuloader_resolve_device_identity_from(is_annibale, bs, XNULOADER_SMEM_PHYS,
	    (const volatile uint8_t *)(uintptr_t)XNULOADER_SMEM_PHYS, XNULOADER_SMEM_SIZE, out);
}
#endif /* XNULOADER_EFI_H */

#endif /* XNULOADER_DEVICE_IDENTITY_H */
