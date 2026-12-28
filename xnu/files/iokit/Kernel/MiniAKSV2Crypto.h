/*
 * MiniAKSV2Crypto.h: standalone S23 Phase 1/2 cryptographic primitives and
 * keybag v2 ('HKSB' v2, 616 B) / wrapped-key v2 ('HKw2') wire codecs.
 *
 * Implements the algorithms and exact wire layouts specified in
 * docs/plan/2026-12-25-keychain-class-key-design.md (§5.2 - §5.6):
 *   - HKDF-SHA256 (RFC 5869) extract + expand
 *   - AES-256 Key Wrap / Unwrap (RFC 3394) over an injected single-block AES-256
 *     callback (ARM CE mc_ce_aes_{encrypt,decrypt}_block in XNU; CommonCrypto in host tests)
 *   - S23 key hierarchy (S_hw -> K_dev -> K_mac / KEK_D, passcode -> KEK_P, class 10 -> RefKEK)
 *   - 'HKw2' item-key wire format with class+0x20 normalization and non-destructive error codes
 *   - 'HKSB' v2 616-byte keybag serializer / verifier separating storage corruption (BadSha256)
 *     from device-key mismatch / tamper (BadHmac) strictly before PBKDF2 runs.
 *
 * Strictly standalone: does not mutate live keybags or alter existing v1 ('HKSB' v1 / 'HKwr')
 * behavior until Stage 3 migration is explicitly enabled.
 */
#ifndef _IOKIT_MINIAKSV2CRYPTO_H
#define _IOKIT_MINIAKSV2CRYPTO_H

#include "MiniAppleKeyStoreCore.h"

enum {
	kMiniAKSV2BagVersion        = 2u,
	kMiniAKSV2BagBlobSize       = 616u,
	kMiniAKSV2KdfPbkdf2Sha256   = 1u,
	kMiniAKSV2DevKeyHwkmV2      = 1u,
	kMiniAKSV2DevKeyBlobCap     = 128u,
	kMiniAKSV2MinIterations     = 200000u,
	kMiniAKSV2MaxIterations     = 10000000u,

	kMiniAKSV2FlagHasPasscode   = 1u << 0,
	kMiniAKSV2FlagHasAkpu       = 1u << 1,
	kMiniAKSV2FlagHasRefRoot    = 1u << 2,
	kMiniAKSV2FlagMask          = 0x7u,

	kMiniAKSV2ClassMin          = 6u,
	kMiniAKSV2ClassMax          = 12u,
	kMiniAKSV2ClassCount        = 7u,  /* classes 6..12: ak, ck, dk, aku, cku, dku, akpu */
	kMiniAKSV2ClassIdxCku       = 4u,  /* class 10 (cku): protects reference-key root */
	kMiniAKSV2ClassIdxAkpu      = 6u,  /* class 12 (akpu): passcode-only class */

	kMiniAKSV2WrapHeaderSize    = 8u,
	kMiniAKSV2WrapAlgAes256Kw   = 1u,
	kMiniAKSV2MinPlainKeyLen    = 16u,
	kMiniAKSV2MaxPlainKeyLen    = 64u,
	kMiniAKSV2Wrapped32KeyLen   = 40u, /* 32 B key + 8 B RFC 3394 integrity prefix */
};

enum MiniAKSV2ParseStatus {
	kMiniAKSV2ParseOk           = 0,
	kMiniAKSV2ParseBadFormat    = 1,
	kMiniAKSV2ParseBadSha256    = 2, /* storage corruption -> try another copy */
	kMiniAKSV2ParseBadHmac      = 3, /* SHA-256 valid, HMAC failed -> device key mismatch / tamper */
};

struct MiniAKSAes256BlockOps {
	void *ctx;
	bool (*encrypt_block)(void *ctx, const uint8_t key[32], const uint8_t in[16], uint8_t out[16]);
	bool (*decrypt_block)(void *ctx, const uint8_t key[32], const uint8_t in[16], uint8_t out[16]);
};

struct MiniAKSV2BagBlob {
	uint32_t flags;
	uint64_t generation;
	uint8_t  uuid[16];
	uint32_t kdf_alg;
	uint32_t iterations;
	uint8_t  salt[32];
	uint32_t dev_key_type;
	uint32_t dev_key_blob_len;
	uint8_t  dev_key_blob[kMiniAKSV2DevKeyBlobCap];
	uint8_t  wrapped_class_keys[kMiniAKSV2ClassCount][kMiniAKSV2Wrapped32KeyLen];
	uint8_t  wrapped_ref_root[kMiniAKSV2Wrapped32KeyLen];
	uint32_t max_unlock_attempts;
	uint32_t grace_period;
	uint32_t backoff_delay;
};

static inline uint64_t
mini_aks_v2_rd64le(const uint8_t *p)
{
	uint64_t v = 0;
	memcpy(&v, p, sizeof(v));
	return v;
}

static inline void
mini_aks_v2_wr64le(uint8_t *p, uint64_t v)
{
	memcpy(p, &v, sizeof(v));
}

static inline bool
mini_aks_v2_is_all_zero(const uint8_t *buf, size_t len)
{
	uint8_t acc = 0;
	for (size_t i = 0; i < len; i++) {
		acc |= buf[i];
	}
	return acc == 0;
}

static inline bool
mini_aks_v2_iters_valid(uint32_t iters)
{
	return iters >= kMiniAKSV2MinIterations && iters <= kMiniAKSV2MaxIterations;
}

/* Normalize class number (low 5 bits per §4.5 metadata +0x20 retry) and validate [6..12]. */
static inline bool
mini_aks_v2_norm_class(uint32_t raw_class, uint8_t *class_out)
{
	uint8_t cls = (uint8_t)(raw_class & 0x1fu);
	if (cls < kMiniAKSV2ClassMin || cls > kMiniAKSV2ClassMax) {
		return false;
	}
	if (class_out != NULL) {
		*class_out = cls;
	}
	return true;
}

static inline size_t
mini_aks_v2_class_index(uint8_t cls)
{
	return (size_t)(cls - kMiniAKSV2ClassMin);
}

static inline bool
mini_aks_v2_class_is_device_only(uint8_t cls)
{
	return cls == 8u || cls == 11u; /* dk, dku */
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * *
 * HKDF-SHA256 (RFC 5869)
 * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

static inline void
mini_aks_hmac_sha256_3(const uint8_t *key, size_t key_len,
    const uint8_t *m1, size_t m1_len,
    const uint8_t *m2, size_t m2_len,
    const uint8_t *m3, size_t m3_len,
    uint8_t out[32])
{
	uint8_t kbuf[64];
	memset(kbuf, 0, sizeof(kbuf));
	if (key_len > sizeof(kbuf)) {
		mini_aks_sha256(key, key_len, kbuf);
	} else if (key_len > 0 && key != NULL) {
		memcpy(kbuf, key, key_len);
	}

	uint8_t pad[64];
	for (size_t i = 0; i < sizeof(pad); i++) {
		pad[i] = (uint8_t)(kbuf[i] ^ 0x36u);
	}
	MiniAKSSha256Ctx ictx;
	mini_aks_sha256_init(&ictx);
	mini_aks_sha256_update(&ictx, pad, sizeof(pad));
	if (m1_len > 0 && m1 != NULL) {
		mini_aks_sha256_update(&ictx, m1, m1_len);
	}
	if (m2_len > 0 && m2 != NULL) {
		mini_aks_sha256_update(&ictx, m2, m2_len);
	}
	if (m3_len > 0 && m3 != NULL) {
		mini_aks_sha256_update(&ictx, m3, m3_len);
	}
	uint8_t inner[32];
	mini_aks_sha256_final(&ictx, inner);

	for (size_t i = 0; i < sizeof(pad); i++) {
		pad[i] = (uint8_t)(kbuf[i] ^ 0x5cu);
	}
	MiniAKSSha256Ctx octx;
	mini_aks_sha256_init(&octx);
	mini_aks_sha256_update(&octx, pad, sizeof(pad));
	mini_aks_sha256_update(&octx, inner, sizeof(inner));
	mini_aks_sha256_final(&octx, out);

	mini_aks_zero(kbuf, sizeof(kbuf));
	mini_aks_zero(pad, sizeof(pad));
	mini_aks_zero(inner, sizeof(inner));
	mini_aks_zero(&ictx, sizeof(ictx));
	mini_aks_zero(&octx, sizeof(octx));
}

static inline void
mini_aks_hkdf_extract(const uint8_t *salt, size_t salt_len,
    const uint8_t *ikm, size_t ikm_len, uint8_t prk[32])
{
	static const uint8_t zero_salt[32] = { 0 };
	if (salt == NULL || salt_len == 0) {
		mini_aks_hmac_sha256(zero_salt, sizeof(zero_salt), ikm, ikm_len, NULL, 0, prk);
	} else {
		mini_aks_hmac_sha256(salt, salt_len, ikm, ikm_len, NULL, 0, prk);
	}
}

static inline bool
mini_aks_hkdf_expand(const uint8_t prk[32], const uint8_t *info, size_t info_len,
    uint8_t *okm, size_t okm_len)
{
	if (okm_len > 255u * 32u) {
		return false;
	}
	if (okm_len == 0) {
		return true;
	}
	if (okm == NULL || (info_len > 0 && info == NULL)) {
		return false;
	}

	uint8_t t[32];
	size_t t_len = 0;
	size_t pos = 0;
	uint8_t counter = 1u;

	while (pos < okm_len) {
		mini_aks_hmac_sha256_3(prk, 32u, t, t_len, info, info_len, &counter, 1u, t);
		t_len = sizeof(t);
		size_t take = okm_len - pos;
		if (take > sizeof(t)) {
			take = sizeof(t);
		}
		memcpy(okm + pos, t, take);
		pos += take;
		counter++;
	}
	mini_aks_zero(t, sizeof(t));
	return true;
}

static inline bool
mini_aks_hkdf_sha256(const uint8_t *salt, size_t salt_len,
    const uint8_t *ikm, size_t ikm_len,
    const uint8_t *info, size_t info_len,
    uint8_t *okm, size_t okm_len)
{
	uint8_t prk[32];
	mini_aks_hkdf_extract(salt, salt_len, ikm, ikm_len, prk);
	bool ok = mini_aks_hkdf_expand(prk, info, info_len, okm, okm_len);
	mini_aks_zero(prk, sizeof(prk));
	return ok;
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * *
 * AES-256 Key Wrap / Unwrap (RFC 3394)
 * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

static inline bool
mini_aks_aes256_kw_wrap(const MiniAKSAes256BlockOps *aes, const uint8_t kek[32],
    const uint8_t *plain, size_t plain_len,
    uint8_t *out, size_t out_cap, size_t *out_len)
{
	if (out_len != NULL) {
		*out_len = 0;
	}
	if (aes == NULL || aes->encrypt_block == NULL || kek == NULL ||
	    plain == NULL || out == NULL ||
	    plain_len < kMiniAKSV2MinPlainKeyLen || plain_len > kMiniAKSV2MaxPlainKeyLen ||
	    (plain_len & 7u) != 0 || out_cap < plain_len + 8u) {
		return false;
	}

	const size_t n = plain_len / 8u;
	uint8_t a[8];
	uint8_t r[kMiniAKSV2MaxPlainKeyLen];
	uint8_t blk_in[16];
	uint8_t blk_out[16];
	bool ok = true;

	memset(a, 0xa6, sizeof(a));
	memcpy(r, plain, plain_len);

	for (uint64_t j = 0; j < 6u && ok; j++) {
		for (size_t i = 1u; i <= n; i++) {
			memcpy(blk_in, a, 8u);
			memcpy(blk_in + 8u, r + (i - 1u) * 8u, 8u);
			if (!aes->encrypt_block(aes->ctx, kek, blk_in, blk_out)) {
				ok = false;
				break;
			}
			uint64_t t = (n * j) + (uint64_t)i;
			memcpy(a, blk_out, 8u);
			for (int k = 7; k >= 0; k--) {
				a[k] ^= (uint8_t)(t & 0xffu);
				t >>= 8;
			}
			memcpy(r + (i - 1u) * 8u, blk_out + 8u, 8u);
		}
	}

	if (ok) {
		memcpy(out, a, 8u);
		memcpy(out + 8u, r, plain_len);
		if (out_len != NULL) {
			*out_len = plain_len + 8u;
		}
	} else {
		mini_aks_zero(out, plain_len + 8u);
	}

	mini_aks_zero(a, sizeof(a));
	mini_aks_zero(r, sizeof(r));
	mini_aks_zero(blk_in, sizeof(blk_in));
	mini_aks_zero(blk_out, sizeof(blk_out));
	return ok;
}

static inline bool
mini_aks_aes256_kw_unwrap(const MiniAKSAes256BlockOps *aes, const uint8_t kek[32],
    const uint8_t *wrapped, size_t wrapped_len,
    uint8_t *out, size_t out_cap, size_t *out_len)
{
	static const uint8_t default_iv[8] = {
		0xa6, 0xa6, 0xa6, 0xa6, 0xa6, 0xa6, 0xa6, 0xa6
	};
	if (out_len != NULL) {
		*out_len = 0;
	}
	if (aes == NULL || aes->decrypt_block == NULL || kek == NULL ||
	    wrapped == NULL || out == NULL ||
	    wrapped_len < kMiniAKSV2MinPlainKeyLen + 8u ||
	    wrapped_len > kMiniAKSV2MaxPlainKeyLen + 8u ||
	    (wrapped_len & 7u) != 0 || out_cap < wrapped_len - 8u) {
		return false;
	}

	const size_t plain_len = wrapped_len - 8u;
	const size_t n = plain_len / 8u;
	uint8_t a[8];
	uint8_t r[kMiniAKSV2MaxPlainKeyLen];
	uint8_t blk_in[16];
	uint8_t blk_out[16];
	bool ok = true;

	memcpy(a, wrapped, 8u);
	memcpy(r, wrapped + 8u, plain_len);

	for (int j = 5; j >= 0 && ok; j--) {
		for (size_t i = n; i >= 1u; i--) {
			uint64_t t = (n * (uint64_t)j) + (uint64_t)i;
			memcpy(blk_in, a, 8u);
			for (int k = 7; k >= 0; k--) {
				blk_in[k] ^= (uint8_t)(t & 0xffu);
				t >>= 8;
			}
			memcpy(blk_in + 8u, r + (i - 1u) * 8u, 8u);
			if (!aes->decrypt_block(aes->ctx, kek, blk_in, blk_out)) {
				ok = false;
				break;
			}
			memcpy(a, blk_out, 8u);
			memcpy(r + (i - 1u) * 8u, blk_out + 8u, 8u);
		}
	}

	if (ok && mini_aks_ct_eq(a, default_iv, sizeof(default_iv))) {
		memcpy(out, r, plain_len);
		if (out_len != NULL) {
			*out_len = plain_len;
		}
	} else {
		ok = false;
		mini_aks_zero(out, plain_len);
	}

	mini_aks_zero(a, sizeof(a));
	mini_aks_zero(r, sizeof(r));
	mini_aks_zero(blk_in, sizeof(blk_in));
	mini_aks_zero(blk_out, sizeof(blk_out));
	return ok;
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * *
 * S23 Key Hierarchy Derivation (§5.2)
 * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

static inline bool
mini_aks_v2_derive_device_keys(const uint8_t s_hw[32], const uint8_t bag_uuid[16],
    uint8_t k_dev_out[32], uint8_t k_mac_out[32], uint8_t kek_d_out[32])
{
	static const uint8_t info_dev[] = "hackios aks v2 device";
	static const uint8_t info_mac[] = "hackios aks v2 bag mac";
	static const uint8_t info_kd[]  = "hackios aks v2 kek device";
	uint8_t k_dev[32];

	if (s_hw == NULL || bag_uuid == NULL) {
		return false;
	}
	bool ok = mini_aks_hkdf_sha256(bag_uuid, 16u, s_hw, 32u,
	    info_dev, sizeof(info_dev) - 1u, k_dev, sizeof(k_dev));
	if (ok && k_mac_out != NULL) {
		ok = mini_aks_hkdf_expand(k_dev, info_mac, sizeof(info_mac) - 1u, k_mac_out, 32u);
	}
	if (ok && kek_d_out != NULL) {
		ok = mini_aks_hkdf_expand(k_dev, info_kd, sizeof(info_kd) - 1u, kek_d_out, 32u);
	}
	if (ok && k_dev_out != NULL) {
		memcpy(k_dev_out, k_dev, sizeof(k_dev));
	}
	mini_aks_zero(k_dev, sizeof(k_dev));
	return ok;
}

static inline bool
mini_aks_v2_derive_passcode_kek(const uint8_t *passcode, size_t passcode_len,
    const uint8_t salt[32], uint32_t iterations, const uint8_t k_dev[32],
    uint8_t kek_p_out[32])
{
	static const uint8_t info_kp[] = "hackios aks v2 kek passcode";
	uint8_t p_key[32];

	if (salt == NULL || k_dev == NULL || kek_p_out == NULL || iterations == 0 ||
	    (passcode_len > 0 && passcode == NULL)) {
		return false;
	}
	mini_aks_pbkdf2_sha256(passcode, passcode_len, salt, 32u, iterations, p_key);
	bool ok = mini_aks_hkdf_sha256(k_dev, 32u, p_key, sizeof(p_key),
	    info_kp, sizeof(info_kp) - 1u, kek_p_out, 32u);
	mini_aks_zero(p_key, sizeof(p_key));
	return ok;
}

static inline bool
mini_aks_v2_derive_ref_root_kek(const uint8_t class_key_10[32], uint8_t ref_kek_out[32])
{
	static const uint8_t info_ref[] = "hackios aks v2 ref root";

	if (class_key_10 == NULL || ref_kek_out == NULL) {
		return false;
	}
	return mini_aks_hkdf_expand(class_key_10, info_ref, sizeof(info_ref) - 1u, ref_kek_out, 32u);
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * *
 * 'HKw2' Wrapped Item Key Wire Format (§5.3, §5.6)
 * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

static inline int32_t
mini_aks_v2_wrap_item_key(const MiniAKSAes256BlockOps *aes, const uint8_t class_key[32],
    uint32_t raw_class, const uint8_t *plain, size_t plain_len,
    uint8_t *out, size_t out_cap, size_t *out_len)
{
	static const uint8_t mark[4] = { 'H', 'K', 'w', '2' };
	uint8_t cls = 0;

	if (out_len != NULL) {
		*out_len = 0;
	}
	if (!mini_aks_v2_norm_class(raw_class, &cls) ||
	    plain == NULL || out == NULL ||
	    plain_len < kMiniAKSV2MinPlainKeyLen || plain_len > kMiniAKSV2MaxPlainKeyLen ||
	    (plain_len & 7u) != 0) {
		return kMiniAKSReturnBadArgument;
	}
	if (out_cap < kMiniAKSV2WrapHeaderSize + plain_len + 8u) {
		return kMiniAKSReturnNoSpace;
	}
	if (aes == NULL || class_key == NULL) {
		return kMiniAKSReturnNotFound;
	}

	size_t kw_len = 0;
	if (!mini_aks_aes256_kw_wrap(aes, class_key, plain, plain_len,
	    out + kMiniAKSV2WrapHeaderSize, out_cap - kMiniAKSV2WrapHeaderSize, &kw_len)) {
		mini_aks_zero(out, kMiniAKSV2WrapHeaderSize + plain_len + 8u);
		return kMiniAKSReturnNotFound;
	}
	memcpy(out, mark, sizeof(mark));
	out[4] = cls;
	out[5] = kMiniAKSV2WrapAlgAes256Kw;
	out[6] = 0;
	out[7] = 0;
	if (out_len != NULL) {
		*out_len = kMiniAKSV2WrapHeaderSize + kw_len;
	}
	return kMiniAKSReturnSuccess;
}

static inline int32_t
mini_aks_v2_unwrap_item_key(const MiniAKSAes256BlockOps *aes, const uint8_t class_key[32],
    uint32_t expected_raw_class, const uint8_t *blob, size_t blob_len,
    uint8_t *out, size_t out_cap, size_t *out_len)
{
	static const uint8_t mark[4] = { 'H', 'K', 'w', '2' };

	if (out_len != NULL) {
		*out_len = 0;
	}
	if (blob == NULL || out == NULL ||
	    blob_len < kMiniAKSV2WrapHeaderSize + kMiniAKSV2MinPlainKeyLen + 8u ||
	    blob_len > kMiniAKSV2WrapHeaderSize + kMiniAKSV2MaxPlainKeyLen + 8u ||
	    ((blob_len - kMiniAKSV2WrapHeaderSize) & 7u) != 0) {
		return kMiniAKSReturnBadArgument;
	}
	if (memcmp(blob, mark, sizeof(mark)) != 0 ||
	    blob[5] != kMiniAKSV2WrapAlgAes256Kw ||
	    blob[6] != 0 || blob[7] != 0) {
		return kMiniAKSReturnNotFound;
	}
	uint8_t hdr_cls = blob[4];
	if (hdr_cls < kMiniAKSV2ClassMin || hdr_cls > kMiniAKSV2ClassMax) {
		return kMiniAKSReturnBadArgument;
	}
	if (expected_raw_class != 0) {
		uint8_t exp_cls = 0;
		if (!mini_aks_v2_norm_class(expected_raw_class, &exp_cls)) {
			return kMiniAKSReturnBadArgument;
		}
		if (exp_cls != hdr_cls) {
			return kMiniAKSReturnNotFound;
		}
	}
	const size_t plain_len = blob_len - kMiniAKSV2WrapHeaderSize - 8u;
	if (out_cap < plain_len) {
		return kMiniAKSReturnNoSpace;
	}
	if (aes == NULL || class_key == NULL) {
		return kMiniAKSReturnNotFound;
	}
	size_t dec_len = 0;
	if (!mini_aks_aes256_kw_unwrap(aes, class_key,
	    blob + kMiniAKSV2WrapHeaderSize, blob_len - kMiniAKSV2WrapHeaderSize,
	    out, out_cap, &dec_len)) {
		mini_aks_zero(out, plain_len);
		return kMiniAKSReturnNotFound;
	}
	if (out_len != NULL) {
		*out_len = dec_len;
	}
	return kMiniAKSReturnSuccess;
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * *
 * 'HKSB' v2 616-Byte Keybag Codec & Class-Key Wrapping (§5.4)
 * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

static inline bool
mini_aks_v2_encode_bag(const MiniAKSV2BagBlob *bag, const uint8_t k_mac[32],
    uint8_t out[kMiniAKSV2BagBlobSize])
{
	if (bag == NULL || k_mac == NULL || out == NULL ||
	    (bag->flags & ~kMiniAKSV2FlagMask) != 0 ||
	    bag->kdf_alg != kMiniAKSV2KdfPbkdf2Sha256 ||
	    bag->dev_key_type != kMiniAKSV2DevKeyHwkmV2 ||
	    bag->dev_key_blob_len == 0 || bag->dev_key_blob_len > kMiniAKSV2DevKeyBlobCap) {
		return false;
	}
	if ((bag->flags & kMiniAKSV2FlagHasPasscode) == 0 &&
	    (bag->flags & kMiniAKSV2FlagHasAkpu) != 0) {
		return false;
	}
	if (bag->dev_key_blob_len < kMiniAKSV2DevKeyBlobCap &&
	    !mini_aks_v2_is_all_zero(bag->dev_key_blob + bag->dev_key_blob_len,
	        kMiniAKSV2DevKeyBlobCap - bag->dev_key_blob_len)) {
		return false;
	}

	memset(out, 0, kMiniAKSV2BagBlobSize);
	mini_aks_wr32le(out + 0, kMiniAKSBagMagic);
	mini_aks_wr32le(out + 4, kMiniAKSV2BagVersion);
	mini_aks_wr32le(out + 8, kMiniAKSV2BagBlobSize);
	mini_aks_wr32le(out + 12, bag->flags);
	mini_aks_v2_wr64le(out + 16, bag->generation);
	memcpy(out + 24, bag->uuid, 16u);
	mini_aks_wr32le(out + 40, bag->kdf_alg);
	mini_aks_wr32le(out + 44, bag->iterations);
	memcpy(out + 48, bag->salt, 32u);
	mini_aks_wr32le(out + 80, bag->dev_key_type);
	mini_aks_wr32le(out + 84, bag->dev_key_blob_len);
	memcpy(out + 88, bag->dev_key_blob, bag->dev_key_blob_len);
	for (size_t i = 0; i < kMiniAKSV2ClassCount; i++) {
		memcpy(out + 216u + i * kMiniAKSV2Wrapped32KeyLen,
		    bag->wrapped_class_keys[i], kMiniAKSV2Wrapped32KeyLen);
	}
	memcpy(out + 496u, bag->wrapped_ref_root, kMiniAKSV2Wrapped32KeyLen);
	mini_aks_wr32le(out + 536, bag->max_unlock_attempts);
	mini_aks_wr32le(out + 540, bag->grace_period);
	mini_aks_wr32le(out + 544, bag->backoff_delay);
	mini_aks_wr32le(out + 548, 0u);

	mini_aks_hmac_sha256(k_mac, 32u, out, 552u, NULL, 0, out + 552u);
	mini_aks_sha256(out, 584u, out + 584u);
	return true;
}

static inline MiniAKSV2ParseStatus
mini_aks_v2_decode_bag(const uint8_t *in, size_t in_len,
    const uint8_t k_mac[32], MiniAKSV2BagBlob *out)
{
	if (in == NULL || out == NULL || in_len != kMiniAKSV2BagBlobSize) {
		return kMiniAKSV2ParseBadFormat;
	}
	if (mini_aks_rd32le(in + 0) != kMiniAKSBagMagic ||
	    mini_aks_rd32le(in + 4) != kMiniAKSV2BagVersion ||
	    mini_aks_rd32le(in + 8) != kMiniAKSV2BagBlobSize) {
		return kMiniAKSV2ParseBadFormat;
	}

	uint8_t digest[32];
	mini_aks_sha256(in, 584u, digest);
	bool sha_ok = mini_aks_ct_eq(digest, in + 584u, sizeof(digest));
	mini_aks_zero(digest, sizeof(digest));
	if (!sha_ok) {
		return kMiniAKSV2ParseBadSha256;
	}

	if (k_mac == NULL) {
		return kMiniAKSV2ParseBadHmac;
	}
	mini_aks_hmac_sha256(k_mac, 32u, in, 552u, NULL, 0, digest);
	bool mac_ok = mini_aks_ct_eq(digest, in + 552u, sizeof(digest));
	mini_aks_zero(digest, sizeof(digest));
	if (!mac_ok) {
		return kMiniAKSV2ParseBadHmac;
	}

	uint32_t flags = mini_aks_rd32le(in + 12);
	uint32_t kdf_alg = mini_aks_rd32le(in + 40);
	uint32_t dev_type = mini_aks_rd32le(in + 80);
	uint32_t dev_len = mini_aks_rd32le(in + 84);
	uint32_t reserved = mini_aks_rd32le(in + 548);
	if ((flags & ~kMiniAKSV2FlagMask) != 0 ||
	    ((flags & kMiniAKSV2FlagHasPasscode) == 0 && (flags & kMiniAKSV2FlagHasAkpu) != 0) ||
	    kdf_alg != kMiniAKSV2KdfPbkdf2Sha256 ||
	    dev_type != kMiniAKSV2DevKeyHwkmV2 ||
	    dev_len == 0 || dev_len > kMiniAKSV2DevKeyBlobCap ||
	    reserved != 0) {
		return kMiniAKSV2ParseBadFormat;
	}
	if (dev_len < kMiniAKSV2DevKeyBlobCap &&
	    !mini_aks_v2_is_all_zero(in + 88u + dev_len, kMiniAKSV2DevKeyBlobCap - dev_len)) {
		return kMiniAKSV2ParseBadFormat;
	}

	memset(out, 0, sizeof(*out));
	out->flags = flags;
	out->generation = mini_aks_v2_rd64le(in + 16);
	memcpy(out->uuid, in + 24, 16u);
	out->kdf_alg = kdf_alg;
	out->iterations = mini_aks_rd32le(in + 44);
	memcpy(out->salt, in + 48, 32u);
	out->dev_key_type = dev_type;
	out->dev_key_blob_len = dev_len;
	memcpy(out->dev_key_blob, in + 88, dev_len);
	for (size_t i = 0; i < kMiniAKSV2ClassCount; i++) {
		memcpy(out->wrapped_class_keys[i],
		    in + 216u + i * kMiniAKSV2Wrapped32KeyLen, kMiniAKSV2Wrapped32KeyLen);
	}
	memcpy(out->wrapped_ref_root, in + 496u, kMiniAKSV2Wrapped32KeyLen);
	out->max_unlock_attempts = mini_aks_rd32le(in + 536);
	out->grace_period = mini_aks_rd32le(in + 540);
	out->backoff_delay = mini_aks_rd32le(in + 544);
	return kMiniAKSV2ParseOk;
}

static inline bool
mini_aks_v2_wrap_bag_keys(const MiniAKSAes256BlockOps *aes, MiniAKSV2BagBlob *bag,
    const uint8_t kek_d[32], const uint8_t *kek_p,
    const uint8_t plain_class_keys[kMiniAKSV2ClassCount][32],
    bool has_ref_root, const uint8_t *plain_ref_root)
{
	if (aes == NULL || bag == NULL || kek_d == NULL || plain_class_keys == NULL) {
		return false;
	}
	bool has_pass = (bag->flags & kMiniAKSV2FlagHasPasscode) != 0;
	if (has_pass && kek_p == NULL) {
		return false;
	}
	if (has_ref_root && plain_ref_root == NULL) {
		return false;
	}

	memset(bag->wrapped_class_keys, 0, sizeof(bag->wrapped_class_keys));
	memset(bag->wrapped_ref_root, 0, sizeof(bag->wrapped_ref_root));

	for (uint8_t cls = kMiniAKSV2ClassMin; cls <= kMiniAKSV2ClassMax; cls++) {
		size_t idx = mini_aks_v2_class_index(cls);
		if (cls == 12u && !has_pass) {
			bag->flags &= ~kMiniAKSV2FlagHasAkpu;
			continue;
		}
		const uint8_t *kek = (mini_aks_v2_class_is_device_only(cls) || !has_pass) ? kek_d : kek_p;
		size_t wlen = 0;
		if (!mini_aks_aes256_kw_wrap(aes, kek, plain_class_keys[idx], 32u,
		    bag->wrapped_class_keys[idx], kMiniAKSV2Wrapped32KeyLen, &wlen) ||
		    wlen != kMiniAKSV2Wrapped32KeyLen) {
			memset(bag->wrapped_class_keys, 0, sizeof(bag->wrapped_class_keys));
			return false;
		}
		if (cls == 12u) {
			bag->flags |= kMiniAKSV2FlagHasAkpu;
		}
	}

	if (has_ref_root) {
		uint8_t ref_kek[32];
		size_t wlen = 0;
		bool ok = mini_aks_v2_derive_ref_root_kek(plain_class_keys[kMiniAKSV2ClassIdxCku], ref_kek) &&
		    mini_aks_aes256_kw_wrap(aes, ref_kek, plain_ref_root, 32u,
		        bag->wrapped_ref_root, kMiniAKSV2Wrapped32KeyLen, &wlen) &&
		    wlen == kMiniAKSV2Wrapped32KeyLen;
		mini_aks_zero(ref_kek, sizeof(ref_kek));
		if (!ok) {
			memset(bag->wrapped_class_keys, 0, sizeof(bag->wrapped_class_keys));
			memset(bag->wrapped_ref_root, 0, sizeof(bag->wrapped_ref_root));
			return false;
		}
		bag->flags |= kMiniAKSV2FlagHasRefRoot;
	} else {
		bag->flags &= ~kMiniAKSV2FlagHasRefRoot;
	}
	return true;
}

static inline bool
mini_aks_v2_unwrap_device_classes(const MiniAKSAes256BlockOps *aes, const MiniAKSV2BagBlob *bag,
    const uint8_t kek_d[32], uint8_t out_class_keys[kMiniAKSV2ClassCount][32],
    uint32_t *out_loaded_mask, uint8_t *out_ref_root, bool *out_has_ref_root)
{
	if (out_loaded_mask != NULL) {
		*out_loaded_mask = 0;
	}
	if (out_has_ref_root != NULL) {
		*out_has_ref_root = false;
	}
	if (aes == NULL || bag == NULL || kek_d == NULL || out_class_keys == NULL) {
		return false;
	}
	bool has_pass = (bag->flags & kMiniAKSV2FlagHasPasscode) != 0;
	uint32_t mask = 0;

	for (uint8_t cls = kMiniAKSV2ClassMin; cls <= kMiniAKSV2ClassMax; cls++) {
		if (cls == 12u) {
			continue;
		}
		if (has_pass && !mini_aks_v2_class_is_device_only(cls)) {
			continue;
		}
		size_t idx = mini_aks_v2_class_index(cls);
		size_t plen = 0;
		if (!mini_aks_aes256_kw_unwrap(aes, kek_d, bag->wrapped_class_keys[idx],
		    kMiniAKSV2Wrapped32KeyLen, out_class_keys[idx], 32u, &plen) || plen != 32u) {
			mini_aks_zero(out_class_keys, kMiniAKSV2ClassCount * 32u);
			return false;
		}
		mask |= (1u << cls);
	}

	if (!has_pass && (bag->flags & kMiniAKSV2FlagHasRefRoot) != 0 && out_ref_root != NULL) {
		uint8_t ref_kek[32];
		size_t plen = 0;
		bool ok = mini_aks_v2_derive_ref_root_kek(out_class_keys[kMiniAKSV2ClassIdxCku], ref_kek) &&
		    mini_aks_aes256_kw_unwrap(aes, ref_kek, bag->wrapped_ref_root,
		        kMiniAKSV2Wrapped32KeyLen, out_ref_root, 32u, &plen) && plen == 32u;
		mini_aks_zero(ref_kek, sizeof(ref_kek));
		if (!ok) {
			mini_aks_zero(out_class_keys, kMiniAKSV2ClassCount * 32u);
			mini_aks_zero(out_ref_root, 32u);
			return false;
		}
		if (out_has_ref_root != NULL) {
			*out_has_ref_root = true;
		}
	}
	if (out_loaded_mask != NULL) {
		*out_loaded_mask = mask;
	}
	return true;
}

static inline bool
mini_aks_v2_unwrap_passcode_classes(const MiniAKSAes256BlockOps *aes, const MiniAKSV2BagBlob *bag,
    const uint8_t kek_p[32], uint8_t out_class_keys[kMiniAKSV2ClassCount][32],
    uint32_t *out_loaded_mask, uint8_t *out_ref_root, bool *out_has_ref_root)
{
	if (out_loaded_mask != NULL) {
		*out_loaded_mask = 0;
	}
	if (out_has_ref_root != NULL) {
		*out_has_ref_root = false;
	}
	if (aes == NULL || bag == NULL || kek_p == NULL || out_class_keys == NULL ||
	    (bag->flags & kMiniAKSV2FlagHasPasscode) == 0) {
		return false;
	}

	uint8_t tmp_keys[kMiniAKSV2ClassCount][32];
	uint8_t tmp_ref[32];
	memset(tmp_keys, 0, sizeof(tmp_keys));
	memset(tmp_ref, 0, sizeof(tmp_ref));
	uint32_t mask = 0;
	bool ref_loaded = false;
	bool ok = true;

	for (uint8_t cls = kMiniAKSV2ClassMin; cls <= kMiniAKSV2ClassMax && ok; cls++) {
		if (mini_aks_v2_class_is_device_only(cls)) {
			continue;
		}
		if (cls == 12u && (bag->flags & kMiniAKSV2FlagHasAkpu) == 0) {
			continue;
		}
		size_t idx = mini_aks_v2_class_index(cls);
		size_t plen = 0;
		if (!mini_aks_aes256_kw_unwrap(aes, kek_p, bag->wrapped_class_keys[idx],
		    kMiniAKSV2Wrapped32KeyLen, tmp_keys[idx], 32u, &plen) || plen != 32u) {
			ok = false;
			break;
		}
		mask |= (1u << cls);
	}

	if (ok && (bag->flags & kMiniAKSV2FlagHasRefRoot) != 0 && out_ref_root != NULL) {
		uint8_t ref_kek[32];
		size_t plen = 0;
		ok = mini_aks_v2_derive_ref_root_kek(tmp_keys[kMiniAKSV2ClassIdxCku], ref_kek) &&
		    mini_aks_aes256_kw_unwrap(aes, ref_kek, bag->wrapped_ref_root,
		        kMiniAKSV2Wrapped32KeyLen, tmp_ref, 32u, &plen) && plen == 32u;
		mini_aks_zero(ref_kek, sizeof(ref_kek));
		ref_loaded = ok;
	}

	if (ok) {
		for (uint8_t cls = kMiniAKSV2ClassMin; cls <= kMiniAKSV2ClassMax; cls++) {
			if ((mask & (1u << cls)) != 0) {
				size_t idx = mini_aks_v2_class_index(cls);
				memcpy(out_class_keys[idx], tmp_keys[idx], 32u);
			}
		}
		if (ref_loaded && out_ref_root != NULL) {
			memcpy(out_ref_root, tmp_ref, 32u);
		}
		if (out_loaded_mask != NULL) {
			*out_loaded_mask = mask;
		}
		if (out_has_ref_root != NULL) {
			*out_has_ref_root = ref_loaded;
		}
	}
	mini_aks_zero(tmp_keys, sizeof(tmp_keys));
	mini_aks_zero(tmp_ref, sizeof(tmp_ref));
	return ok;
}

#endif /* _IOKIT_MINIAKSV2CRYPTO_H */
