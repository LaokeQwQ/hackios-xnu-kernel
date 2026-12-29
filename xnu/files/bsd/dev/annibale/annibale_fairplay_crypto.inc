/* SPDX-License-Identifier: MIT */
/*
 * annibale_fairplay_crypto.inc -- Pure-integer (FP_ARITH=0, zero heap alloc)
 * cryptographic primitives & SUPF v3/v5 parser for the FairPlay 4 KB pager.
 *
 * Included by annibale_fairplay_core.h. Adapted from
 * GIT-LINCC/nx789j-hakios-ios26 HakiosFairPlayCore.h.
 */

/* ============================================================================
 * Clean-Room Pure-Integer FIPS-197 AES-128 (ECB + CBC, Zero Heap, FP_ARITH=0)
 * ============================================================================ */

static const uint8_t k_hakios_fp_aes_sbox[256] HAKIOS_FP_UNUSED = {
	0x63,0x7c,0x77,0x7b,0xf2,0x6b,0x6f,0xc5,0x30,0x01,0x67,0x2b,0xfe,0xd7,0xab,0x76,
	0xca,0x82,0xc9,0x7d,0xfa,0x59,0x47,0xf0,0xad,0xd4,0xa2,0xaf,0x9c,0xa4,0x72,0xc0,
	0xb7,0xfd,0x93,0x26,0x36,0x3f,0xf7,0xcc,0x34,0xa5,0xe5,0xf1,0x71,0xd8,0x31,0x15,
	0x04,0xc7,0x23,0xc3,0x18,0x96,0x05,0x9a,0x07,0x12,0x80,0xe2,0xeb,0x27,0xb2,0x75,
	0x09,0x83,0x2c,0x1a,0x1b,0x6e,0x5a,0xa0,0x52,0x3b,0xd6,0xb3,0x29,0xe3,0x2f,0x84,
	0x53,0xd1,0x00,0xed,0x20,0xfc,0xb1,0x5b,0x6a,0xcb,0xbe,0x39,0x4a,0x4c,0x58,0xcf,
	0xd0,0xef,0xaa,0xfb,0x43,0x4d,0x33,0x85,0x45,0xf9,0x02,0x7f,0x50,0x3c,0x9f,0xa8,
	0x51,0xa3,0x40,0x8f,0x92,0x9d,0x38,0xf5,0xbc,0xb6,0xda,0x21,0x10,0xff,0xf3,0xd2,
	0xcd,0x0c,0x13,0xec,0x5f,0x97,0x44,0x17,0xc4,0xa7,0x7e,0x3d,0x64,0x5d,0x19,0x73,
	0x60,0x81,0x4f,0xdc,0x22,0x2a,0x90,0x88,0x46,0xee,0xb8,0x14,0xde,0x5e,0x0b,0xdb,
	0xe0,0x32,0x3a,0x0a,0x49,0x06,0x24,0x5c,0xc2,0xd3,0xac,0x62,0x91,0x95,0xe4,0x79,
	0xe7,0xc8,0x37,0x6d,0x8d,0xd5,0x4e,0xa9,0x6c,0x56,0xf4,0xea,0x65,0x7a,0xae,0x08,
	0xba,0x78,0x25,0x2e,0x1c,0xa6,0xb4,0xc6,0xe8,0xdd,0x74,0x1f,0x4b,0xbd,0x8b,0x8a,
	0x70,0x3e,0xb5,0x66,0x48,0x03,0xf6,0x0e,0x61,0x35,0x57,0xb9,0x86,0xc1,0x1d,0x9e,
	0xe1,0xf8,0x98,0x11,0x69,0xd9,0x8e,0x94,0x9b,0x1e,0x87,0xe9,0xce,0x55,0x28,0xdf,
	0x8c,0xa1,0x89,0x0d,0xbf,0xe6,0x42,0x68,0x41,0x99,0x2d,0x0f,0xb0,0x54,0xbb,0x16
};

static const uint8_t k_hakios_fp_aes_rsbox[256] HAKIOS_FP_UNUSED = {
	0x52,0x09,0x6a,0xd5,0x30,0x36,0xa5,0x38,0xbf,0x40,0xa3,0x9e,0x81,0xf3,0xd7,0xfb,
	0x7c,0xe3,0x39,0x82,0x9b,0x2f,0xff,0x87,0x34,0x8e,0x43,0x44,0xc4,0xde,0xe9,0xcb,
	0x54,0x7b,0x94,0x32,0xa6,0xc2,0x23,0x3d,0xee,0x4c,0x95,0x0b,0x42,0xfa,0xc3,0x4e,
	0x08,0x2e,0xa1,0x66,0x28,0xd9,0x24,0xb2,0x76,0x5b,0xa2,0x49,0x6d,0x8b,0xd1,0x25,
	0x72,0xf8,0xf6,0x64,0x86,0x68,0x98,0x16,0xd4,0xa4,0x5c,0xcc,0x5d,0x65,0xb6,0x92,
	0x6c,0x70,0x48,0x50,0xfd,0xed,0xb9,0xda,0x5e,0x15,0x46,0x57,0xa7,0x8d,0x9d,0x84,
	0x90,0xd8,0xab,0x00,0x8c,0xbc,0xd3,0x0a,0xf7,0xe4,0x58,0x05,0xb8,0xb3,0x45,0x06,
	0xd0,0x2c,0x1e,0x8f,0xca,0x3f,0x0f,0x02,0xc1,0xaf,0xbd,0x03,0x01,0x13,0x8a,0x6b,
	0x3a,0x91,0x11,0x41,0x4f,0x67,0xdc,0xea,0x97,0xf2,0xcf,0xce,0xf0,0xb4,0xe6,0x73,
	0x96,0xac,0x74,0x22,0xe7,0xad,0x35,0x85,0xe2,0xf9,0x37,0xe8,0x1c,0x75,0xdf,0x6e,
	0x47,0xf1,0x1a,0x71,0x1d,0x29,0xc5,0x89,0x6f,0xb7,0x62,0x0e,0xaa,0x18,0xbe,0x1b,
	0xfc,0x56,0x3e,0x4b,0xc6,0xd2,0x79,0x20,0x9a,0xdb,0xc0,0xfe,0x78,0xcd,0x5a,0xf4,
	0x1f,0xdd,0xa8,0x33,0x88,0x07,0xc7,0x31,0xb1,0x12,0x10,0x59,0x27,0x80,0xec,0x5f,
	0x60,0x51,0x7f,0xa9,0x19,0xb5,0x4a,0x0d,0x2d,0xe5,0x7a,0x9f,0x93,0xc9,0x9c,0xef,
	0xa0,0xe0,0x3b,0x4d,0xae,0x2a,0xf5,0xb0,0xc8,0xeb,0xbb,0x3c,0x83,0x53,0x99,0x61,
	0x17,0x2b,0x04,0x7e,0xba,0x77,0xd6,0x26,0xe1,0x69,0x14,0x63,0x55,0x21,0x0c,0x7d
};

static const uint8_t k_hakios_fp_aes_rcon[11] HAKIOS_FP_UNUSED = {
	0x00, 0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80, 0x1b, 0x36
};

static inline uint8_t
hakios_fp_aes_xtime(uint8_t x)
{
	return (uint8_t)((((uint32_t)x << 1) ^ (((uint32_t)(x >> 7) & 1u) * 0x1bu)) & 0xffu);
}

static inline void
hakios_fp_aes128_expand_key(const uint8_t key[HAKIOS_FP_KEY_BYTES],
    uint8_t rk[HAKIOS_FP_AES128_RK_BYTES])
{
	memcpy(rk, key, HAKIOS_FP_KEY_BYTES);
	for (unsigned i = 4u; i < 44u; i++) {
		uint8_t t[4];
		memcpy(t, rk + (i - 1u) * 4u, 4u);
		if ((i & 3u) == 0u) {
			uint8_t tmp = t[0];
			t[0] = (uint8_t)(k_hakios_fp_aes_sbox[t[1]] ^ k_hakios_fp_aes_rcon[i >> 2]);
			t[1] = k_hakios_fp_aes_sbox[t[2]];
			t[2] = k_hakios_fp_aes_sbox[t[3]];
			t[3] = k_hakios_fp_aes_sbox[tmp];
		}
		for (unsigned j = 0u; j < 4u; j++) {
			rk[i * 4u + j] = (uint8_t)(rk[(i - 4u) * 4u + j] ^ t[j]);
		}
	}
}

static inline void
hakios_fp_aes128_encrypt_block_rk(const uint8_t rk[HAKIOS_FP_AES128_RK_BYTES],
    const uint8_t in[16], uint8_t out[16])
{
	uint8_t s[16];
	uint8_t t[16];
	for (unsigned i = 0u; i < 16u; i++) {
		s[i] = (uint8_t)(in[i] ^ rk[i]);
	}
	for (unsigned r = 1u; r <= 10u; r++) {
		t[0]  = k_hakios_fp_aes_sbox[s[0]];  t[4]  = k_hakios_fp_aes_sbox[s[4]];
		t[8]  = k_hakios_fp_aes_sbox[s[8]];  t[12] = k_hakios_fp_aes_sbox[s[12]];
		t[1]  = k_hakios_fp_aes_sbox[s[5]];  t[5]  = k_hakios_fp_aes_sbox[s[9]];
		t[9]  = k_hakios_fp_aes_sbox[s[13]]; t[13] = k_hakios_fp_aes_sbox[s[1]];
		t[2]  = k_hakios_fp_aes_sbox[s[10]]; t[6]  = k_hakios_fp_aes_sbox[s[14]];
		t[10] = k_hakios_fp_aes_sbox[s[2]];  t[14] = k_hakios_fp_aes_sbox[s[6]];
		t[3]  = k_hakios_fp_aes_sbox[s[15]]; t[7]  = k_hakios_fp_aes_sbox[s[3]];
		t[11] = k_hakios_fp_aes_sbox[s[7]];  t[15] = k_hakios_fp_aes_sbox[s[11]];
		if (r < 10u) {
			for (unsigned c = 0u; c < 4u; c++) {
				uint8_t *col = t + c * 4u;
				uint8_t a0 = col[0], a1 = col[1], a2 = col[2], a3 = col[3];
				uint8_t xr = (uint8_t)(a0 ^ a1 ^ a2 ^ a3);
				col[0] = (uint8_t)(a0 ^ xr ^ hakios_fp_aes_xtime((uint8_t)(a0 ^ a1)));
				col[1] = (uint8_t)(a1 ^ xr ^ hakios_fp_aes_xtime((uint8_t)(a1 ^ a2)));
				col[2] = (uint8_t)(a2 ^ xr ^ hakios_fp_aes_xtime((uint8_t)(a2 ^ a3)));
				col[3] = (uint8_t)(a3 ^ xr ^ hakios_fp_aes_xtime((uint8_t)(a3 ^ a0)));
			}
		}
		const uint8_t *rrk = rk + r * 16u;
		for (unsigned i = 0u; i < 16u; i++) {
			s[i] = (uint8_t)(t[i] ^ rrk[i]);
		}
	}
	memcpy(out, s, 16u);
	hakios_fp_secure_zero(s, sizeof(s));
	hakios_fp_secure_zero(t, sizeof(t));
}

static inline void
hakios_fp_aes128_decrypt_block_rk(const uint8_t rk[HAKIOS_FP_AES128_RK_BYTES],
    const uint8_t in[16], uint8_t out[16])
{
	uint8_t s[16];
	uint8_t t[16];
	for (unsigned i = 0u; i < 16u; i++) {
		s[i] = (uint8_t)(in[i] ^ rk[160u + i]);
	}
	for (unsigned r = 9u; ; r--) {
		t[0]  = k_hakios_fp_aes_rsbox[s[0]];  t[4]  = k_hakios_fp_aes_rsbox[s[4]];
		t[8]  = k_hakios_fp_aes_rsbox[s[8]];  t[12] = k_hakios_fp_aes_rsbox[s[12]];
		t[1]  = k_hakios_fp_aes_rsbox[s[13]]; t[5]  = k_hakios_fp_aes_rsbox[s[1]];
		t[9]  = k_hakios_fp_aes_rsbox[s[5]];  t[13] = k_hakios_fp_aes_rsbox[s[9]];
		t[2]  = k_hakios_fp_aes_rsbox[s[10]]; t[6]  = k_hakios_fp_aes_rsbox[s[14]];
		t[10] = k_hakios_fp_aes_rsbox[s[2]];  t[14] = k_hakios_fp_aes_rsbox[s[6]];
		t[3]  = k_hakios_fp_aes_rsbox[s[7]];  t[7]  = k_hakios_fp_aes_rsbox[s[11]];
		t[11] = k_hakios_fp_aes_rsbox[s[15]]; t[15] = k_hakios_fp_aes_rsbox[s[3]];
		const uint8_t *rrk = rk + r * 16u;
		for (unsigned i = 0u; i < 16u; i++) {
			t[i] ^= rrk[i];
		}
		if (r == 0u) {
			memcpy(out, t, 16u);
			hakios_fp_secure_zero(s, sizeof(s));
			hakios_fp_secure_zero(t, sizeof(t));
			return;
		}
		for (unsigned c = 0u; c < 4u; c++) {
			uint8_t *col = t + c * 4u;
			uint8_t a0 = col[0], a1 = col[1], a2 = col[2], a3 = col[3];
			uint8_t u = hakios_fp_aes_xtime(hakios_fp_aes_xtime((uint8_t)(a0 ^ a2)));
			uint8_t v = hakios_fp_aes_xtime(hakios_fp_aes_xtime((uint8_t)(a1 ^ a3)));
			a0 ^= u;
			a1 ^= v;
			a2 ^= u;
			a3 ^= v;
			uint8_t xr = (uint8_t)(a0 ^ a1 ^ a2 ^ a3);
			s[c * 4u + 0u] = (uint8_t)(a0 ^ xr ^ hakios_fp_aes_xtime((uint8_t)(a0 ^ a1)));
			s[c * 4u + 1u] = (uint8_t)(a1 ^ xr ^ hakios_fp_aes_xtime((uint8_t)(a1 ^ a2)));
			s[c * 4u + 2u] = (uint8_t)(a2 ^ xr ^ hakios_fp_aes_xtime((uint8_t)(a2 ^ a3)));
			s[c * 4u + 3u] = (uint8_t)(a3 ^ xr ^ hakios_fp_aes_xtime((uint8_t)(a3 ^ a0)));
		}
	}
}

static inline int32_t
hakios_fp_aes128_ecb_encrypt(const uint8_t key[HAKIOS_FP_KEY_BYTES],
    const uint8_t in[16], uint8_t out[16])
{
	if (key == NULL || in == NULL || out == NULL) {
		return HAKIOS_FP_ERR_INVAL;
	}
	uint8_t rk[HAKIOS_FP_AES128_RK_BYTES];
	hakios_fp_aes128_expand_key(key, rk);
	hakios_fp_aes128_encrypt_block_rk(rk, in, out);
	hakios_fp_secure_zero(rk, sizeof(rk));
	return HAKIOS_FP_OK;
}

static inline int32_t
hakios_fp_aes128_cbc_decrypt_rk(const uint8_t rk[HAKIOS_FP_AES128_RK_BYTES],
    const uint8_t *iv, const uint8_t *in, uint8_t *out, size_t len)
{
	if (rk == NULL || in == NULL || out == NULL || len == 0u || (len & 15u) != 0u) {
		return HAKIOS_FP_ERR_INVAL;
	}
	uint8_t chain[16];
	uint8_t next_chain[16];
	uint8_t dec[16];
	if (iv != NULL) {
		memcpy(chain, iv, 16u);
	} else {
		memset(chain, 0, sizeof(chain));
	}
	for (size_t off = 0u; off < len; off += 16u) {
		memcpy(next_chain, in + off, 16u);
		hakios_fp_aes128_decrypt_block_rk(rk, next_chain, dec);
		for (unsigned i = 0u; i < 16u; i++) {
			out[off + i] = (uint8_t)(dec[i] ^ chain[i]);
		}
		memcpy(chain, next_chain, 16u);
	}
	hakios_fp_secure_zero(chain, sizeof(chain));
	hakios_fp_secure_zero(next_chain, sizeof(next_chain));
	hakios_fp_secure_zero(dec, sizeof(dec));
	return HAKIOS_FP_OK;
}

static inline int32_t
hakios_fp_aes128_cbc_decrypt(const uint8_t key[HAKIOS_FP_KEY_BYTES],
    const uint8_t *iv, const uint8_t *in, uint8_t *out, size_t len)
{
	if (key == NULL || in == NULL || out == NULL || len == 0u || (len & 15u) != 0u) {
		return HAKIOS_FP_ERR_INVAL;
	}
	uint8_t rk[HAKIOS_FP_AES128_RK_BYTES];
	hakios_fp_aes128_expand_key(key, rk);
	int32_t rc = hakios_fp_aes128_cbc_decrypt_rk(rk, iv, in, out, len);
	hakios_fp_secure_zero(rk, sizeof(rk));
	return rc;
}

/* ============================================================================
 * Clean-Room Pure-Integer RFC 1321 MD5, RFC 3174 SHA-1 & FIPS 180-4 SHA-256
 * ============================================================================ */

static inline void
hakios_fp_md5_transform(uint32_t st[4], const uint8_t blk[64])
{
	static const uint32_t k_t[64] = {
		0xd76aa478u,0xe8c7b756u,0x242070dbu,0xc1bdceeeu,0xf57c0fafu,0x4787c62au,0xa8304613u,0xfd469501u,
		0x698098d8u,0x8b44f7afu,0xffff5bb1u,0x895cd7beu,0x6b901122u,0xfd987193u,0xa679438eu,0x49b40821u,
		0xf61e2562u,0xc040b340u,0x265e5a51u,0xe9b6c7aau,0xd62f105du,0x02441453u,0xd8a1e681u,0xe7d3fbc8u,
		0x21e1cde6u,0xc33707d6u,0xf4d50d87u,0x455a14edu,0xa9e3e905u,0xfcefa3f8u,0x676f02d9u,0x8d2a4c8au,
		0xfffa3942u,0x8771f681u,0x6d9d6122u,0xfde5380cu,0xa4beea44u,0x4bdecfa9u,0xf6bb4b60u,0xbebfbc70u,
		0x289b7ec6u,0xeaa127fau,0xd4ef3085u,0x04881d05u,0xd9d4d039u,0xe6db99e5u,0x1fa27cf8u,0xc4ac5665u,
		0xf4292244u,0x432aff97u,0xab9423a7u,0xfc93a039u,0x655b59c3u,0x8f0ccc92u,0xffeff47du,0x85845dd1u,
		0x6fa87e4fu,0xfe2ce6e0u,0xa3014314u,0x4e0811a1u,0xf7537e82u,0xbd3af235u,0x2ad7d2bbu,0xeb86d391u
	};
	static const uint8_t k_s[64] = {
		7,12,17,22,7,12,17,22,7,12,17,22,7,12,17,22,
		5,9,14,20,5,9,14,20,5,9,14,20,5,9,14,20,
		4,11,16,23,4,11,16,23,4,11,16,23,4,11,16,23,
		6,10,15,21,6,10,15,21,6,10,15,21,6,10,15,21
	};
	uint32_t m[16];
	for (unsigned i = 0u; i < 16u; i++) {
		m[i] = hakios_fp_rd_le32(blk + i * 4u);
	}
	uint32_t a = st[0], b = st[1], c = st[2], d = st[3];
	for (unsigned i = 0u; i < 64u; i++) {
		uint32_t f, g;
		if (i < 16u) {
			f = (b & c) | ((~b) & d);
			g = i;
		} else if (i < 32u) {
			f = (d & b) | ((~d) & c);
			g = (5u * i + 1u) & 15u;
		} else if (i < 48u) {
			f = b ^ c ^ d;
			g = (3u * i + 5u) & 15u;
		} else {
			f = c ^ (b | (~d));
			g = (7u * i) & 15u;
		}
		uint32_t tmp = d;
		d = c;
		c = b;
		b = b + hakios_fp_rotl32(a + f + k_t[i] + m[g], k_s[i]);
		a = tmp;
	}
	st[0] += a;
	st[1] += b;
	st[2] += c;
	st[3] += d;
	hakios_fp_secure_zero(m, sizeof(m));
}

static inline void
hakios_fp_md5(const uint8_t *in, size_t len, uint8_t out[16])
{
	if (out == NULL || (in == NULL && len > 0u)) {
		return;
	}
	uint32_t st[4] = { 0x67452301u, 0xefcdab89u, 0x98badcfeu, 0x10325476u };
	size_t off = 0u;
	while (len - off >= 64u) {
		hakios_fp_md5_transform(st, in + off);
		off += 64u;
	}
	uint8_t blk[64];
	memset(blk, 0, sizeof(blk));
	size_t rem = len - off;
	if (rem > 0u && in != NULL) {
		memcpy(blk, in + off, rem);
	}
	blk[rem] = 0x80u;
	if (rem >= 56u) {
		hakios_fp_md5_transform(st, blk);
		memset(blk, 0, sizeof(blk));
	}
	uint64_t bits = (uint64_t)len << 3;
	hakios_fp_wr_le32(blk + 56u, (uint32_t)(bits & 0xffffffffULL));
	hakios_fp_wr_le32(blk + 60u, (uint32_t)(bits >> 32));
	hakios_fp_md5_transform(st, blk);
	for (unsigned i = 0u; i < 4u; i++) {
		hakios_fp_wr_le32(out + i * 4u, st[i]);
	}
	hakios_fp_secure_zero(blk, sizeof(blk));
	hakios_fp_secure_zero(st, sizeof(st));
}

static inline void
hakios_fp_sha1_transform(uint32_t st[5], const uint8_t blk[64])
{
	uint32_t w[80];
	for (unsigned i = 0u; i < 16u; i++) {
		w[i] = hakios_fp_rd_be32(blk + i * 4u);
	}
	for (unsigned i = 16u; i < 80u; i++) {
		w[i] = hakios_fp_rotl32(w[i - 3u] ^ w[i - 8u] ^ w[i - 14u] ^ w[i - 16u], 1u);
	}
	uint32_t a = st[0], b = st[1], c = st[2], d = st[3], e = st[4];
	for (unsigned i = 0u; i < 80u; i++) {
		uint32_t f, k;
		if (i < 20u) {
			f = (b & c) | ((~b) & d);
			k = 0x5a827999u;
		} else if (i < 40u) {
			f = b ^ c ^ d;
			k = 0x6ed9eba1u;
		} else if (i < 60u) {
			f = (b & c) | (b & d) | (c & d);
			k = 0x8f1bbcdcu;
		} else {
			f = b ^ c ^ d;
			k = 0xca62c1d6u;
		}
		uint32_t tmp = hakios_fp_rotl32(a, 5u) + f + e + k + w[i];
		e = d;
		d = c;
		c = hakios_fp_rotl32(b, 30u);
		b = a;
		a = tmp;
	}
	st[0] += a;
	st[1] += b;
	st[2] += c;
	st[3] += d;
	st[4] += e;
	hakios_fp_secure_zero(w, sizeof(w));
}

static inline void
hakios_fp_sha1(const uint8_t *in, size_t len, uint8_t out[20])
{
	if (out == NULL || (in == NULL && len > 0u)) {
		return;
	}
	uint32_t st[5] = { 0x67452301u, 0xefcdab89u, 0x98badcfeu, 0x10325476u, 0xc3d2e1f0u };
	size_t off = 0u;
	while (len - off >= 64u) {
		hakios_fp_sha1_transform(st, in + off);
		off += 64u;
	}
	uint8_t blk[64];
	memset(blk, 0, sizeof(blk));
	size_t rem = len - off;
	if (rem > 0u && in != NULL) {
		memcpy(blk, in + off, rem);
	}
	blk[rem] = 0x80u;
	if (rem >= 56u) {
		hakios_fp_sha1_transform(st, blk);
		memset(blk, 0, sizeof(blk));
	}
	hakios_fp_wr_be64(blk + 56u, (uint64_t)len << 3);
	hakios_fp_sha1_transform(st, blk);
	for (unsigned i = 0u; i < 5u; i++) {
		hakios_fp_wr_be32(out + i * 4u, st[i]);
	}
	hakios_fp_secure_zero(blk, sizeof(blk));
	hakios_fp_secure_zero(st, sizeof(st));
}

static inline void
hakios_fp_sha256_transform(uint32_t st[8], const uint8_t blk[64])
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
	for (unsigned i = 0u; i < 16u; i++) {
		w[i] = hakios_fp_rd_be32(blk + i * 4u);
	}
	for (unsigned i = 16u; i < 64u; i++) {
		uint32_t s0 = hakios_fp_rotr32(w[i - 15u], 7u) ^
		    hakios_fp_rotr32(w[i - 15u], 18u) ^ (w[i - 15u] >> 3);
		uint32_t s1 = hakios_fp_rotr32(w[i - 2u], 17u) ^
		    hakios_fp_rotr32(w[i - 2u], 19u) ^ (w[i - 2u] >> 10);
		w[i] = w[i - 16u] + s0 + w[i - 7u] + s1;
	}
	uint32_t a = st[0], b = st[1], c = st[2], d = st[3];
	uint32_t e = st[4], f = st[5], g = st[6], h = st[7];
	for (unsigned i = 0u; i < 64u; i++) {
		uint32_t S1 = hakios_fp_rotr32(e, 6u) ^
		    hakios_fp_rotr32(e, 11u) ^ hakios_fp_rotr32(e, 25u);
		uint32_t ch = (e & f) ^ ((~e) & g);
		uint32_t t1 = h + S1 + ch + k[i] + w[i];
		uint32_t S0 = hakios_fp_rotr32(a, 2u) ^
		    hakios_fp_rotr32(a, 13u) ^ hakios_fp_rotr32(a, 22u);
		uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
		uint32_t t2 = S0 + maj;
		h = g; g = f; f = e; e = d + t1;
		d = c; c = b; b = a; a = t1 + t2;
	}
	st[0] += a; st[1] += b; st[2] += c; st[3] += d;
	st[4] += e; st[5] += f; st[6] += g; st[7] += h;
	hakios_fp_secure_zero(w, sizeof(w));
}

static inline void
hakios_fp_sha256(const uint8_t *in, size_t len, uint8_t out[32])
{
	if (out == NULL || (in == NULL && len > 0u)) {
		return;
	}
	uint32_t st[8] = {
		0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
		0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u,
	};
	size_t off = 0u;
	while (len - off >= 64u) {
		hakios_fp_sha256_transform(st, in + off);
		off += 64u;
	}
	uint8_t blk[64];
	memset(blk, 0, sizeof(blk));
	size_t rem = len - off;
	if (rem > 0u && in != NULL) {
		memcpy(blk, in + off, rem);
	}
	blk[rem] = 0x80u;
	if (rem >= 56u) {
		hakios_fp_sha256_transform(st, blk);
		memset(blk, 0, sizeof(blk));
	}
	hakios_fp_wr_be64(blk + 56u, (uint64_t)len << 3);
	hakios_fp_sha256_transform(st, blk);
	for (unsigned i = 0u; i < 8u; i++) {
		hakios_fp_wr_be32(out + i * 4u, st[i]);
	}
	hakios_fp_secure_zero(blk, sizeof(blk));
	hakios_fp_secure_zero(st, sizeof(st));
}

/* ============================================================================
 * FairPlay Per-Page Key Derivation (Squaring Fold + 3-Block AES-128-ECB)
 * ============================================================================ */

static inline void
hakios_fp_page_fold(const uint8_t in[16], uint8_t out[16])
{
	if (in == NULL || out == NULL) {
		return;
	}
	static const uint8_t k_perm[4][8] = {
		{ 0, 1, 2, 3, 4, 5, 6, 7 },
		{ 2, 1, 0, 3, 4, 7, 6, 5 },
		{ 2, 0, 4, 1, 6, 3, 7, 5 },
		{ 1, 2, 4, 0, 7, 3, 5, 6 },
	};
	static const uint32_t k_rconst[4] = {
		0x68547c2eu, 0x7e05e1deu, 0xd495038bu, 0x0ab24addu
	};
	static const uint8_t k_fquad[4][4] = {
		{ 0, 1, 2, 3 },
		{ 0, 2, 4, 6 },
		{ 0, 3, 5, 7 },
		{ 4, 5, 6, 7 },
	};
	static const uint32_t k_fconst[4] = {
		0x5b7198c7u, 0xeb5de22cu, 0x0f8aa8fau, 0xf6e1bb3fu
	};

	uint16_t init[8];
	uint16_t st[8];
	uint16_t nxt[8];
	for (unsigned i = 0u; i < 8u; i++) {
		init[i] = hakios_fp_rd_be16(in + i * 2u);
		st[i] = init[i];
	}

	for (unsigned r = 0u; r < 4u; r++) {
		for (unsigned p = 0u; p < 4u; p++) {
			uint32_t sum = (uint32_t)st[k_perm[r][p * 2u]] +
			    (uint32_t)st[k_perm[r][p * 2u + 1u]];
			uint32_t sq32 = (uint32_t)((uint64_t)sum * (uint64_t)sum);
			uint32_t x = sq32 ^ (sum >> 16) ^ k_rconst[p];
			nxt[p * 2u] = (uint16_t)(x & 0xffffu);
			nxt[p * 2u + 1u] = (uint16_t)(x >> 16);
		}
		memcpy(st, nxt, sizeof(st));
	}

	for (unsigned p = 0u; p < 4u; p++) {
		uint32_t a = ((uint32_t)st[k_fquad[p][1]] << 16) | (uint32_t)st[k_fquad[p][0]];
		uint32_t b = ((uint32_t)st[k_fquad[p][3]] << 16) | (uint32_t)st[k_fquad[p][2]];
		uint32_t mixed = (uint32_t)((uint64_t)a + (uint64_t)b);
		uint64_t sq64 = (uint64_t)mixed * (uint64_t)mixed;
		uint32_t x = (uint32_t)(sq64 & 0xffffffffULL) ^
		    (uint32_t)(sq64 >> 32) ^ k_fconst[p];
		hakios_fp_wr_be16(out + p * 4u,
		    (uint16_t)(init[p * 2u] ^ (uint16_t)(x & 0xffffu)));
		hakios_fp_wr_be16(out + p * 4u + 2u,
		    (uint16_t)(init[p * 2u + 1u] ^ (uint16_t)(x >> 16)));
	}
	hakios_fp_secure_zero(init, sizeof(init));
	hakios_fp_secure_zero(st, sizeof(st));
	hakios_fp_secure_zero(nxt, sizeof(nxt));
}

static inline int32_t
hakios_fp_derive_page_key_rk(const uint8_t wrapped16[HAKIOS_FP_KEY_BYTES],
    uint64_t page_file_offset, const uint8_t work_rk[HAKIOS_FP_AES128_RK_BYTES],
    uint8_t page_key_out[HAKIOS_FP_KEY_BYTES])
{
	if (wrapped16 == NULL || work_rk == NULL || page_key_out == NULL) {
		return HAKIOS_FP_ERR_INVAL;
	}
	uint8_t src[3][16];
	uint8_t enc[3][16];
	uint8_t off_be[8];
	uint8_t s[16];

	hakios_fp_wr_be64(off_be, page_file_offset);
	memcpy(src[0], wrapped16 + 8u, 8u);
	memcpy(src[0] + 8u, off_be, 8u);
	memcpy(src[1], wrapped16, 16u);
	memcpy(src[2], off_be, 8u);
	memcpy(src[2] + 8u, wrapped16, 8u);

	for (unsigned i = 0u; i < 3u; i++) {
		hakios_fp_aes128_encrypt_block_rk(work_rk, src[i], enc[i]);
	}

	hakios_fp_page_fold(enc[0], s);
	for (unsigned i = 0u; i < 16u; i++) {
		s[i] ^= enc[1][i];
	}
	hakios_fp_page_fold(s, s);
	for (unsigned i = 0u; i < 16u; i++) {
		s[i] ^= enc[2][i];
	}
	hakios_fp_page_fold(s, page_key_out);

	hakios_fp_secure_zero(src, sizeof(src));
	hakios_fp_secure_zero(enc, sizeof(enc));
	hakios_fp_secure_zero(off_be, sizeof(off_be));
	hakios_fp_secure_zero(s, sizeof(s));
	return HAKIOS_FP_OK;
}

static inline int32_t
hakios_fp_derive_page_key(const uint8_t wrapped16[HAKIOS_FP_KEY_BYTES],
    uint64_t page_file_offset, const uint8_t work16[HAKIOS_FP_KEY_BYTES],
    uint8_t page_key_out[HAKIOS_FP_KEY_BYTES])
{
	if (wrapped16 == NULL || work16 == NULL || page_key_out == NULL) {
		return HAKIOS_FP_ERR_INVAL;
	}
	uint8_t work_rk[HAKIOS_FP_AES128_RK_BYTES];
	hakios_fp_aes128_expand_key(work16, work_rk);
	int32_t rc = hakios_fp_derive_page_key_rk(wrapped16, page_file_offset,
	    work_rk, page_key_out);
	hakios_fp_secure_zero(work_rk, sizeof(work_rk));
	return rc;
}

/* ============================================================================
 * Pure-Integer, Zero-Allocation SUPF v3 / v5 Parser
 * ============================================================================ */

static inline int32_t
hakios_fp_parse_supf(const uint8_t *buf, size_t len, HakiosFpSupf *out)
{
	if (buf == NULL || out == NULL || len < 12u || len > HAKIOS_FP_MAX_SUPF_BYTES) {
		return HAKIOS_FP_ERR_INVAL;
	}
	memset(out, 0, sizeof(*out));
	uint8_t variant = buf[0];
	if (variant != 3u && variant != 5u) {
		return HAKIOS_FP_ERR_FORMAT;
	}
	uint32_t outer_payload = hakios_fp_rd_be32(buf + 4u);
	if (outer_payload < 4u || (uint64_t)outer_payload > (uint64_t)len - 8ULL) {
		return HAKIOS_FP_ERR_BOUNDS;
	}
	size_t outer_end = 8u + (size_t)outer_payload;
	uint32_t arch_count = hakios_fp_rd_be32(buf + 8u);
	if (arch_count == 0u || arch_count > HAKIOS_FP_MAX_SUPF_ARCHS) {
		return HAKIOS_FP_ERR_FORMAT;
	}

	out->variant = variant;
	size_t cur = 12u;
	for (uint32_t i = 0u; i < arch_count; i++) {
		if (outer_end - cur < 4u) {
			return HAKIOS_FP_ERR_BOUNDS;
		}
		uint32_t arch_len = hakios_fp_rd_be32(buf + cur);
		size_t start = cur + 4u;
		if ((size_t)arch_len > outer_end - start || arch_len < 12u) {
			return HAKIOS_FP_ERR_BOUNDS;
		}
		size_t end = start + (size_t)arch_len;
		uint32_t cpu = hakios_fp_rd_be32(buf + start);
		uint32_t sub = hakios_fp_rd_be32(buf + start + 4u);
		for (size_t j = 0u; j < out->arch_count; j++) {
			if (out->archs[j].cpu_type == cpu && out->archs[j].cpu_subtype == sub) {
				return HAKIOS_FP_ERR_FORMAT;
			}
		}
		size_t payload = start + 8u;
		HakiosFpSupfArch *a = &out->archs[out->arch_count];
		a->cpu_type = cpu;
		a->cpu_subtype = sub;
		if (variant == 3u) {
			if (end - payload < 24u) {
				return HAKIOS_FP_ERR_BOUNDS;
			}
			memcpy(a->sig_sha1, buf + payload, 20u);
			a->has_sig_sha1 = true;
			payload += 20u;
		}
		if (end - payload < 4u) {
			return HAKIOS_FP_ERR_BOUNDS;
		}
		uint32_t pages = hakios_fp_rd_be32(buf + payload);
		size_t keys_off = payload + 4u;
		if (pages > (HAKIOS_FP_MAX_SUPF_BYTES >> 5) ||
		    ((uint64_t)pages << 5) != (uint64_t)(end - keys_off)) {
			return HAKIOS_FP_ERR_BOUNDS;
		}
		a->page_count = pages;
		a->records_offset = keys_off;
		out->arch_count++;
		cur = end;
	}
	if (cur != outer_end) {
		return HAKIOS_FP_ERR_FORMAT;
	}
	return HAKIOS_FP_OK;
}

static inline const HakiosFpSupfArch *
hakios_fp_supf_find_arch(const HakiosFpSupf *supf, uint32_t cpu_type, uint32_t cpu_subtype)
{
	if (supf == NULL) {
		return NULL;
	}
	for (size_t i = 0u; i < supf->arch_count; i++) {
		if (supf->archs[i].cpu_type == cpu_type &&
		    supf->archs[i].cpu_subtype == cpu_subtype) {
			return &supf->archs[i];
		}
	}
	return NULL;
}
