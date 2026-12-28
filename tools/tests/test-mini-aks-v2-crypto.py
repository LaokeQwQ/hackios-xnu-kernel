#!/usr/bin/env python3
"""Host ASan+UBSan tests for MiniAKSV2Crypto.h (S23 Phase 1/2 RFC 3394 / RFC 5869 / HKSB v2 / HKw2)."""
import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
INC_DIR = ROOT / "xnu/files/iokit/Kernel"

HARNESS = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <CommonCrypto/CommonCryptor.h>
#include <CommonCrypto/CommonKeyDerivation.h>
#include <CommonCrypto/CommonSymmetricKeywrap.h>

#include "MiniAKSV2Crypto.h"

static bool
cc_aes256_enc(void *ctx, const uint8_t key[32], const uint8_t in[16], uint8_t out[16])
{
    (void)ctx;
    size_t moved = 0;
    CCCryptorStatus st = CCCrypt(kCCEncrypt, kCCAlgorithmAES, kCCOptionECBMode,
        key, 32, NULL, in, 16, out, 16, &moved);
    return st == kCCSuccess && moved == 16;
}

static bool
cc_aes256_dec(void *ctx, const uint8_t key[32], const uint8_t in[16], uint8_t out[16])
{
    (void)ctx;
    size_t moved = 0;
    CCCryptorStatus st = CCCrypt(kCCDecrypt, kCCAlgorithmAES, kCCOptionECBMode,
        key, 32, NULL, in, 16, out, 16, &moved);
    return st == kCCSuccess && moved == 16;
}

static const MiniAKSAes256BlockOps kAesOps = {
    .ctx = NULL,
    .encrypt_block = cc_aes256_enc,
    .decrypt_block = cc_aes256_dec,
};

static size_t
from_hex(const char *hex, uint8_t *out, size_t cap)
{
    size_t n = strlen(hex);
    assert((n & 1u) == 0 && n / 2u <= cap);
    for (size_t i = 0; i < n / 2u; i++) {
        unsigned int v = 0;
        assert(sscanf(hex + i * 2u, "%2x", &v) == 1);
        out[i] = (uint8_t)v;
    }
    return n / 2u;
}

static void
assert_hex(const uint8_t *buf, size_t len, const char *expected_hex)
{
    uint8_t exp[128];
    size_t elen = from_hex(expected_hex, exp, sizeof(exp));
    assert(elen == len && memcmp(buf, exp, len) == 0);
}

static void
test_rfc5869_hkdf(void)
{
    uint8_t ikm[80], salt[80], info[80], prk[32], okm[82];

    /* RFC 5869 Appendix A.1 */
    size_t ikm_len = from_hex("0b0b0b0b0b0b0b0b0b0b0b0b0b0b0b0b0b0b0b0b0b0b", ikm, sizeof(ikm));
    size_t salt_len = from_hex("000102030405060708090a0b0c", salt, sizeof(salt));
    size_t info_len = from_hex("f0f1f2f3f4f5f6f7f8f9", info, sizeof(info));
    mini_aks_hkdf_extract(salt, salt_len, ikm, ikm_len, prk);
    assert_hex(prk, 32, "077709362c2e32df0ddc3f0dc47bba6390b6c73bb50f9c3122ec844ad7c2b3e5");
    assert(mini_aks_hkdf_expand(prk, info, info_len, okm, 42));
    assert_hex(okm, 42,
        "3cb25f25faacd57a90434f64d0362f2a2d2d0a90cf1a5a4c5db02d56ecc4c5bf34007208d5b887185865");

    /* RFC 5869 Appendix A.2 (long 80-byte salt/ikm/info, 82-byte okm) */
    for (size_t i = 0; i < 80; i++) {
        ikm[i] = (uint8_t)i;
        salt[i] = (uint8_t)(0x60u + i);
        info[i] = (uint8_t)(0xb0u + i);
    }
    assert(mini_aks_hkdf_sha256(salt, 80, ikm, 80, info, 80, okm, 82));
    assert_hex(okm, 82,
        "b11e398dc80327a1c8e7f78c596a49344f012eda2d4efad8a050cc4c19afa97c"
        "59045a99cac7827271cb41c65e590e09da3275600c2f09b8367793a9aca3db71"
        "cc30c58179ec3e87c14c01d5c1f3434f1d87");

    /* RFC 5869 Appendix A.3 (empty salt & empty info) */
    ikm_len = from_hex("0b0b0b0b0b0b0b0b0b0b0b0b0b0b0b0b0b0b0b0b0b0b", ikm, sizeof(ikm));
    assert(mini_aks_hkdf_sha256(NULL, 0, ikm, ikm_len, NULL, 0, okm, 42));
    assert_hex(okm, 42,
        "8da4e775a563c18f715f802a063c5a31b8a11f5c5ee1879ec3454e5f3c738d2d9d201395faa4b61a96c8");

    /* Reject okm_len > 255 * 32 */
    assert(!mini_aks_hkdf_expand(prk, NULL, 0, okm, 255u * 32u + 1u));
}

static void
test_rfc3394_and_commoncrypto_aes256_kw(void)
{
    uint8_t kek[32], plain[64], wrapped[72], unwrapped[64], cc_wrap[72];
    size_t wlen = 0, ulen = 0;

    /* RFC 3394 §4.3: 256-bit KEK, 128-bit Key Data */
    from_hex("000102030405060708090a0b0c0d0e0f101112131415161718191a1b1c1d1e1f", kek, 32);
    from_hex("00112233445566778899aabbccddeeff", plain, 16);
    assert(mini_aks_aes256_kw_wrap(&kAesOps, kek, plain, 16, wrapped, sizeof(wrapped), &wlen));
    assert(wlen == 24);
    assert_hex(wrapped, 24, "64e8c3f9ce0f5ba263e9777905818a2a93c8191e7d6e8ae7");
    assert(mini_aks_aes256_kw_unwrap(&kAesOps, kek, wrapped, 24, unwrapped, sizeof(unwrapped), &ulen));
    assert(ulen == 16 && memcmp(unwrapped, plain, 16) == 0);

    /* RFC 3394 §4.5: 256-bit KEK, 192-bit Key Data */
    from_hex("00112233445566778899aabbccddeeff0001020304050607", plain, 24);
    assert(mini_aks_aes256_kw_wrap(&kAesOps, kek, plain, 24, wrapped, sizeof(wrapped), &wlen));
    assert(wlen == 32);
    assert_hex(wrapped, 32, "a8f9bc1612c68b3ff6e6f4fbe30e71e4769c8b80a32cb8958cd5d17d6b254da1");
    assert(mini_aks_aes256_kw_unwrap(&kAesOps, kek, wrapped, 32, unwrapped, sizeof(unwrapped), &ulen));
    assert(ulen == 24 && memcmp(unwrapped, plain, 24) == 0);

    /* RFC 3394 §4.6: 256-bit KEK, 256-bit Key Data */
    from_hex("00112233445566778899aabbccddeeff000102030405060708090a0b0c0d0e0f", plain, 32);
    assert(mini_aks_aes256_kw_wrap(&kAesOps, kek, plain, 32, wrapped, sizeof(wrapped), &wlen));
    assert(wlen == 40);
    assert_hex(wrapped, 40, "28c9f404c4b810f4cbccb35cfb87f8263f5786e2d80ed326cbc7f0e71a99f43bfb988b9b7a02dd21");
    assert(mini_aks_aes256_kw_unwrap(&kAesOps, kek, wrapped, 40, unwrapped, sizeof(unwrapped), &ulen));
    assert(ulen == 32 && memcmp(unwrapped, plain, 32) == 0);

    /* Randomized cross-check against macOS CommonCrypto CCSymmetricKeyWrap across 16..64 B */
    static const size_t lens[] = { 16, 24, 32, 48, 64 };
    for (size_t li = 0; li < sizeof(lens) / sizeof(lens[0]); li++) {
        size_t n = lens[li];
        for (size_t i = 0; i < 32; i++) kek[i] = (uint8_t)(0x21u * (li + 1u) + i * 7u);
        for (size_t i = 0; i < n; i++) plain[i] = (uint8_t)(0x90u ^ (i * 13u + li));
        assert(mini_aks_aes256_kw_wrap(&kAesOps, kek, plain, n, wrapped, sizeof(wrapped), &wlen));
        assert(wlen == n + 8u);

        size_t cc_len = sizeof(cc_wrap);
        assert(CCSymmetricKeyWrap(kCCWRAPAES, CCrfc3394_iv, CCrfc3394_ivLen,
            kek, 32, plain, n, cc_wrap, &cc_len) == kCCSuccess);
        assert(cc_len == wlen && memcmp(wrapped, cc_wrap, wlen) == 0);

        assert(mini_aks_aes256_kw_unwrap(&kAesOps, kek, cc_wrap, cc_len, unwrapped, sizeof(unwrapped), &ulen));
        assert(ulen == n && memcmp(unwrapped, plain, n) == 0);

        /* Flip each byte in wrapped key -> unwrap fails and zeroes output buffer */
        for (size_t b = 0; b < wlen; b++) {
            wrapped[b] ^= 0x80u;
            memset(unwrapped, 0x55, n);
            assert(!mini_aks_aes256_kw_unwrap(&kAesOps, kek, wrapped, wlen, unwrapped, sizeof(unwrapped), &ulen));
            assert(ulen == 0 && mini_aks_v2_is_all_zero(unwrapped, n));
            wrapped[b] ^= 0x80u;
        }
    }

    /* Reject bad lengths */
    assert(!mini_aks_aes256_kw_wrap(&kAesOps, kek, plain, 8, wrapped, sizeof(wrapped), &wlen));
    assert(!mini_aks_aes256_kw_wrap(&kAesOps, kek, plain, 20, wrapped, sizeof(wrapped), &wlen));
    assert(!mini_aks_aes256_kw_wrap(&kAesOps, kek, plain, 72, wrapped, sizeof(wrapped), &wlen));
}

static void
test_pbkdf2_commoncrypto_parity(void)
{
    uint8_t dk1[32], dk2[32], salt[32];
    const uint8_t pwd[] = "k90-passcode-test";
    for (size_t i = 0; i < sizeof(salt); i++) salt[i] = (uint8_t)(0x40u + i * 3u);
    mini_aks_pbkdf2_sha256(pwd, sizeof(pwd) - 1u, salt, sizeof(salt), 1024u, dk1);
    assert(CCKeyDerivationPBKDF(kCCPBKDF2, (const char *)pwd, sizeof(pwd) - 1u,
        salt, sizeof(salt), kCCPRFHmacAlgSHA256, 1024u, dk2, sizeof(dk2)) == kCCSuccess);
    assert(memcmp(dk1, dk2, sizeof(dk1)) == 0);
}

static void
assert_not_delete_error(int32_t rc)
{
    /* §5.6 invariant: wrap/unwrap MUST NEVER return 0xE00002BC or 0xE007C013. */
    assert(rc != (int32_t)0xE00002BC);
    assert(rc != (int32_t)0xE007C013);
}

static void
test_hkw2_item_wire_format(void)
{
    uint8_t ck[32], plain[32], blob[80], out[64];
    for (size_t i = 0; i < 32; i++) {
        ck[i] = (uint8_t)(0x10u + i);
        plain[i] = (uint8_t)(0x80u + i);
    }
    size_t blen = 0, olen = 0;
    int32_t rc = mini_aks_v2_wrap_item_key(&kAesOps, ck, 6u, plain, 32u, blob, sizeof(blob), &blen);
    assert(rc == kMiniAKSReturnSuccess && blen == 48u);
    assert(memcmp(blob, "HKw2", 4) == 0 && blob[4] == 6u && blob[5] == 1u && blob[6] == 0 && blob[7] == 0);

    /* Unwrap with exact class (6) and metadata retry class (6 + 0x20 = 38) both succeed */
    rc = mini_aks_v2_unwrap_item_key(&kAesOps, ck, 6u, blob, blen, out, sizeof(out), &olen);
    assert(rc == kMiniAKSReturnSuccess && olen == 32u && memcmp(out, plain, 32u) == 0);
    memset(out, 0, sizeof(out));
    rc = mini_aks_v2_unwrap_item_key(&kAesOps, ck, 0x26u, blob, blen, out, sizeof(out), &olen);
    assert(rc == kMiniAKSReturnSuccess && olen == 32u && memcmp(out, plain, 32u) == 0);

    /* Wrong expected class fails with NotFound (0xE00002F0), never a delete code */
    rc = mini_aks_v2_unwrap_item_key(&kAesOps, ck, 7u, blob, blen, out, sizeof(out), &olen);
    assert(rc == kMiniAKSReturnNotFound);
    assert_not_delete_error(rc);

    /* Flip every bit across all 48 bytes -> always fails safely and never returns delete error */
    for (size_t i = 0; i < blen; i++) {
        blob[i] ^= 0x01u;
        memset(out, 0xaa, 32u);
        rc = mini_aks_v2_unwrap_item_key(&kAesOps, ck, 6u, blob, blen, out, sizeof(out), &olen);
        assert(rc != kMiniAKSReturnSuccess);
        assert_not_delete_error(rc);
        blob[i] ^= 0x01u;
    }

    /* Invalid class / length / NULL class key never return delete error */
    rc = mini_aks_v2_wrap_item_key(&kAesOps, ck, 5u, plain, 32u, blob, sizeof(blob), &blen);
    assert(rc == kMiniAKSReturnBadArgument);
    assert_not_delete_error(rc);
    rc = mini_aks_v2_wrap_item_key(&kAesOps, NULL, 6u, plain, 32u, blob, sizeof(blob), &blen);
    assert(rc == kMiniAKSReturnNotFound);
    assert_not_delete_error(rc);
}

static void
test_hksb_v2_bag_and_lifecycle(void)
{
    uint8_t s_hw[32], uuid[16], k_dev[32], k_mac[32], kek_d[32], kek_p1[32], kek_p2[32];
    uint8_t class_keys[kMiniAKSV2ClassCount][32];
    uint8_t ref_root[32];

    for (size_t i = 0; i < 32; i++) {
        s_hw[i] = (uint8_t)(0x51u + i);
        ref_root[i] = (uint8_t)(0x99u ^ i);
    }
    for (size_t i = 0; i < 16; i++) uuid[i] = (uint8_t)(0x11u + i);
    for (size_t c = 0; c < kMiniAKSV2ClassCount; c++) {
        for (size_t i = 0; i < 32; i++) class_keys[c][i] = (uint8_t)((c + 1u) * 31u + i);
    }
    assert(mini_aks_v2_derive_device_keys(s_hw, uuid, k_dev, k_mac, kek_d));

    /* 1. No-passcode v2 keybag: 6 classes wrapped under KEK_D, akpu absent, ref_root under class 10 */
    MiniAKSV2BagBlob bag;
    memset(&bag, 0, sizeof(bag));
    bag.flags = 0;
    bag.generation = 1u;
    memcpy(bag.uuid, uuid, 16u);
    bag.kdf_alg = kMiniAKSV2KdfPbkdf2Sha256;
    bag.iterations = kMiniAKSV2MinIterations;
    for (size_t i = 0; i < 32; i++) bag.salt[i] = (uint8_t)(0x70u + i);
    bag.dev_key_type = kMiniAKSV2DevKeyHwkmV2;
    bag.dev_key_blob_len = 100u;
    for (size_t i = 0; i < 100; i++) bag.dev_key_blob[i] = (uint8_t)(0x33u + i);
    bag.max_unlock_attempts = 10u;

    assert(mini_aks_v2_wrap_bag_keys(&kAesOps, &bag, kek_d, NULL, class_keys, true, ref_root));
    assert((bag.flags & kMiniAKSV2FlagHasAkpu) == 0);
    assert((bag.flags & kMiniAKSV2FlagHasRefRoot) != 0);
    assert(mini_aks_v2_is_all_zero(bag.wrapped_class_keys[kMiniAKSV2ClassIdxAkpu], 40u));

    uint8_t wire[kMiniAKSV2BagBlobSize];
    assert(mini_aks_v2_encode_bag(&bag, k_mac, wire));

    MiniAKSV2BagBlob parsed;
    assert(mini_aks_v2_decode_bag(wire, sizeof(wire), k_mac, &parsed) == kMiniAKSV2ParseOk);
    assert(parsed.generation == 1u && parsed.dev_key_blob_len == 100u);

    uint8_t dec_keys[kMiniAKSV2ClassCount][32], dec_ref[32];
    uint32_t loaded_mask = 0;
    bool has_ref = false;
    memset(dec_keys, 0, sizeof(dec_keys));
    assert(mini_aks_v2_unwrap_device_classes(&kAesOps, &parsed, kek_d, dec_keys, &loaded_mask, dec_ref, &has_ref));
    assert(loaded_mask == 0x0fc0u && has_ref && memcmp(dec_ref, ref_root, 32u) == 0);
    for (size_t c = 0; c < 6; c++) {
        assert(memcmp(dec_keys[c], class_keys[c], 32u) == 0);
    }

    /* 2. Flip EVERY byte of the 616-byte wire blob -> always rejected as BadSha256 or BadFormat */
    for (size_t i = 0; i < sizeof(wire); i++) {
        wire[i] ^= 0x01u;
        MiniAKSV2ParseStatus ps = mini_aks_v2_decode_bag(wire, sizeof(wire), k_mac, &parsed);
        assert(ps == kMiniAKSV2ParseBadSha256 || ps == kMiniAKSV2ParseBadFormat);
        wire[i] ^= 0x01u;
    }

    /* 3. Tamper iteration count and recompute SHA-256 -> caught as BadHmac BEFORE PBKDF2 runs! */
    uint8_t tampered[kMiniAKSV2BagBlobSize];
    memcpy(tampered, wire, sizeof(wire));
    mini_aks_wr32le(tampered + 44, 999999999u);
    mini_aks_sha256(tampered, 584u, tampered + 584u);
    assert(mini_aks_v2_decode_bag(tampered, sizeof(tampered), k_mac, &parsed) == kMiniAKSV2ParseBadHmac);

    /* Wrong device key K_mac on unmodified blob -> BadHmac (§2.6) */
    uint8_t bad_mac[32];
    memcpy(bad_mac, k_mac, 32u);
    bad_mac[0] ^= 0x01u;
    assert(mini_aks_v2_decode_bag(wire, sizeof(wire), bad_mac, &parsed) == kMiniAKSV2ParseBadHmac);

    /* Partial truncations fail cleanly with BadFormat */
    static const size_t bad_lens[] = { 0, 1, 136, 512, 615 };
    for (size_t i = 0; i < sizeof(bad_lens) / sizeof(bad_lens[0]); i++) {
        assert(mini_aks_v2_decode_bag(wire, bad_lens[i], k_mac, &parsed) == kMiniAKSV2ParseBadFormat);
    }

    /* 4. Passcode-enabled v2 keybag: dk/dku under KEK_D, ak/ck/aku/cku/akpu under KEK_P */
    assert(mini_aks_v2_derive_passcode_kek((const uint8_t *)"123456", 6, bag.salt, 256u, k_dev, kek_p1));
    bag.flags = kMiniAKSV2FlagHasPasscode;
    bag.generation = 2u;
    bag.iterations = 256u; /* fast host iteration count for lifecycle test */
    assert(mini_aks_v2_wrap_bag_keys(&kAesOps, &bag, kek_d, kek_p1, class_keys, true, ref_root));
    assert((bag.flags & kMiniAKSV2FlagHasAkpu) != 0);
    assert(mini_aks_v2_encode_bag(&bag, k_mac, wire));
    assert(mini_aks_v2_decode_bag(wire, sizeof(wire), k_mac, &parsed) == kMiniAKSV2ParseOk);

    /* Device-only unlock loads ONLY dk (8) and dku (11), NOT ak/ck/akpu or ref_root */
    memset(dec_keys, 0, sizeof(dec_keys));
    memset(dec_ref, 0, sizeof(dec_ref));
    assert(mini_aks_v2_unwrap_device_classes(&kAesOps, &parsed, kek_d, dec_keys, &loaded_mask, dec_ref, &has_ref));
    assert(loaded_mask == ((1u << 8u) | (1u << 11u)) && !has_ref);
    assert(memcmp(dec_keys[2], class_keys[2], 32u) == 0);
    assert(memcmp(dec_keys[5], class_keys[5], 32u) == 0);

    /* Wrong passcode fails RFC 3394 integrity check and leaves ak/ck/akpu/ref_root zeroed */
    assert(mini_aks_v2_derive_passcode_kek((const uint8_t *)"000000", 6, bag.salt, 256u, k_dev, kek_p2));
    assert(!mini_aks_v2_unwrap_passcode_classes(&kAesOps, &parsed, kek_p2, dec_keys, &loaded_mask, dec_ref, &has_ref));
    assert(loaded_mask == 0 && !has_ref && mini_aks_v2_is_all_zero(dec_keys[0], 32u) && mini_aks_v2_is_all_zero(dec_ref, 32u));

    /* Correct passcode unlocks all 5 passcode classes (6,7,9,10,12) + ref_root */
    assert(mini_aks_v2_unwrap_passcode_classes(&kAesOps, &parsed, kek_p1, dec_keys, &loaded_mask, dec_ref, &has_ref));
    assert(loaded_mask == ((1u << 6u) | (1u << 7u) | (1u << 9u) | (1u << 10u) | (1u << 12u)));
    assert(has_ref && memcmp(dec_ref, ref_root, 32u) == 0);
    for (size_t c = 0; c < kMiniAKSV2ClassCount; c++) {
        assert(memcmp(dec_keys[c], class_keys[c], 32u) == 0);
    }

    /* 5. Passcode change preserves all 7 class keys, old passcode no longer opens bag */
    bag.generation = 3u;
    assert(mini_aks_v2_wrap_bag_keys(&kAesOps, &bag, kek_d, kek_p2, class_keys, true, ref_root));
    assert(mini_aks_v2_encode_bag(&bag, k_mac, wire));
    assert(mini_aks_v2_decode_bag(wire, sizeof(wire), k_mac, &parsed) == kMiniAKSV2ParseOk);
    assert(!mini_aks_v2_unwrap_passcode_classes(&kAesOps, &parsed, kek_p1, dec_keys, &loaded_mask, dec_ref, &has_ref));
    assert(mini_aks_v2_unwrap_passcode_classes(&kAesOps, &parsed, kek_p2, dec_keys, &loaded_mask, dec_ref, &has_ref));
    assert(memcmp(dec_keys[6], class_keys[6], 32u) == 0);

    /* Sanity check iteration bounds helper */
    assert(!mini_aks_v2_iters_valid(199999u));
    assert(mini_aks_v2_iters_valid(200000u));
    assert(mini_aks_v2_iters_valid(10000000u));
    assert(!mini_aks_v2_iters_valid(10000001u));
}

int
main(void)
{
    static_assert(kMiniAKSV2BagBlobSize == 616u, "HKSB v2 blob must be 616 bytes");
    test_rfc5869_hkdf();
    test_rfc3394_and_commoncrypto_aes256_kw();
    test_pbkdf2_commoncrypto_parity();
    test_hkw2_item_wire_format();
    test_hksb_v2_bag_and_lifecycle();
    puts("S23 Phase 1/2 MiniAKSV2Crypto RFC3394/RFC5869/HKSB-v2/HKw2 ASan+UBSan checks passed");
    return 0;
}
"""


def main() -> None:
    with tempfile.TemporaryDirectory() as tmp:
        src = Path(tmp) / "test_aks_v2_crypto.cpp"
        exe = Path(tmp) / "test_aks_v2_crypto"
        src.write_text(HARNESS)
        subprocess.run([
            os.environ.get("CXX", "c++"),
            "-std=c++17", "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
            "-Wall", "-Wextra", "-Werror",
            f"-I{INC_DIR}", str(src), "-o", str(exe),
        ], check=True)
        subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    main()
