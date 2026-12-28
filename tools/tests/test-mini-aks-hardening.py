#!/usr/bin/env python3
"""Host ASan+UBSan tests for S23 Stage 1 & Stage 2 hardening (MiniAKSHardening.h + MiniAKSRefAcl.h)."""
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

#include "MiniAKSHardening.h"
#include "MiniAKSRefKey.h"

static uint8_t gRngSeed = 7;
static void
test_rng(void *ctx, uint8_t *buf, size_t len)
{
    (void)ctx;
    for (size_t i = 0; i < len; i++) {
        buf[i] = gRngSeed++;
    }
}
static const MiniAKSCallbacks kCB = { .fill_random = test_rng };

static bool
cc_aes256_enc(void *ctx, const uint8_t key[32], const uint8_t in[16], uint8_t out[16])
{
    (void)ctx;
    size_t moved = 0;
    return CCCrypt(kCCEncrypt, kCCAlgorithmAES, kCCOptionECBMode,
        key, 32, NULL, in, 16, out, 16, &moved) == kCCSuccess && moved == 16;
}

static bool
cc_aes256_dec(void *ctx, const uint8_t key[32], const uint8_t in[16], uint8_t out[16])
{
    (void)ctx;
    size_t moved = 0;
    return CCCrypt(kCCDecrypt, kCCAlgorithmAES, kCCOptionECBMode,
        key, 32, NULL, in, 16, out, 16, &moved) == kCCSuccess && moved == 16;
}

static const MiniAKSAes256BlockOps kAesOps = {
    .ctx = NULL,
    .encrypt_block = cc_aes256_enc,
    .decrypt_block = cc_aes256_dec,
};

static int gLockDepth;
static void lock_aks(void) { assert(gLockDepth == 0); gLockDepth++; }
static void unlock_aks(void) { assert(gLockDepth == 1); gLockDepth--; }

static void
assert_not_delete_error(int32_t rc)
{
    assert(rc != (int32_t)0xE00002BC);
    assert(rc != (int32_t)0xE007C013);
}

static int32_t
run_offlock_verify(MiniAKSState *st, int32_t handle, const uint8_t *secret, size_t len,
    uint64_t now, bool do_unlock, bool *changed_out)
{
    MiniAKSPbkdf2Work work;
    bool done = false;
    int32_t rc = kMiniAKSReturnNotFound;
    lock_aks();
    mini_aks_begin_verify_locked(st, handle, now, do_unlock, len, &work, &done, &rc, changed_out);
    unlock_aks();
    if (!done) {
        assert(gLockDepth == 0);
        bool matched = mini_aks_run_verify_unlocked(&work, secret, len);
        lock_aks();
        rc = mini_aks_finish_verify_locked(st, handle, now, &work, matched, do_unlock, changed_out);
        unlock_aks();
    }
    mini_aks_pbkdf2_work_clear(&work);
    assert(gLockDepth == 0);
    return rc;
}

static void
test_offlock_pbkdf2_and_acm_backoff(void)
{
    MiniAKSState st;
    mini_aks_init(&st);
    int32_t handle = -1;
    assert(mini_aks_get_system(&st, true, &handle) == kMiniAKSReturnNotFound);
    assert(mini_aks_get_system(&st, true, &handle) == kMiniAKSReturnSuccess && handle == 0);

    /* 1. Off-lock create_bag precomputation */
    MiniAKSPrecomputedSecret pre;
    assert(gLockDepth == 0);
    mini_aks_precompute_secret_unlocked((const uint8_t *)"secret", 6, 0u, &kCB, NULL, &pre);
    int32_t tmp = -1;
    lock_aks();
    assert(mini_aks_create_bag_precomputed_locked(&st, &pre, &kCB, NULL, &tmp) == kMiniAKSReturnSuccess);
    unlock_aks();
    mini_aks_precomputed_clear(&pre);
    assert(tmp >= 1 && st.bags[tmp].has_passcode);
    assert(mini_aks_unload_bag(&st, tmp) == kMiniAKSReturnSuccess);

    /* 2. Off-lock change_secret ("") -> ("123456") + off-lock set_system */
    MiniAKSPbkdf2Work oldWork;
    uint32_t nextGen = 0;
    lock_aks();
    assert(mini_aks_begin_change_secret_locked(&st, 0, 100, &oldWork, &nextGen) == kMiniAKSReturnSuccess);
    unlock_aks();
    assert(gLockDepth == 0);
    bool oldOk = mini_aks_run_verify_unlocked(&oldWork, NULL, 0);
    assert(oldOk);
    mini_aks_precompute_secret_unlocked((const uint8_t *)"123456", 6, nextGen, &kCB, NULL, &pre);
    lock_aks();
    assert(mini_aks_commit_change_secret_locked(&st, 0, 100, &oldWork, oldOk, &pre, &tmp) == kMiniAKSReturnSuccess);
    unlock_aks();
    mini_aks_pbkdf2_work_clear(&oldWork);
    mini_aks_precomputed_clear(&pre);

    MiniAKSPbkdf2Work sysWork;
    bool needVerify = false;
    bool changed = false;
    lock_aks();
    assert(mini_aks_begin_set_system_locked(&st, tmp, 0, 6, &sysWork, &needVerify) == kMiniAKSReturnSuccess);
    unlock_aks();
    assert(!needVerify);
    lock_aks();
    assert(mini_aks_commit_set_system_locked(&st, tmp, 0, false, &changed) == kMiniAKSReturnSuccess && changed);
    unlock_aks();
    assert(mini_aks_unload_bag(&st, tmp) == kMiniAKSReturnSuccess);

    /* 3. ACM verify path (§4.7 #5): counts failures and triggers 60s backoff at 5 attempts */
    for (int i = 1; i <= 4; i++) {
        assert(run_offlock_verify(&st, 0, (const uint8_t *)"000000", 6, 110, false, NULL) == kMiniAKSReturnBadPassword);
        assert(st.bags[0].failed_attempts == (uint32_t)i);
        assert(mini_aks_backoff_remaining(&st.bags[0], 110) == 0);
    }
    assert(run_offlock_verify(&st, 0, (const uint8_t *)"000000", 6, 110, false, NULL) == kMiniAKSReturnBadPassword);
    assert(st.bags[0].failed_attempts == 5u && mini_aks_backoff_remaining(&st.bags[0], 110) == 60u);
    /* Correct password refused with Busy during backoff */
    assert(run_offlock_verify(&st, 0, (const uint8_t *)"123456", 6, 130, false, NULL) == kMiniAKSReturnBusy);
    /* After backoff expires (170), correct password succeeds and clears attempts */
    assert(run_offlock_verify(&st, 0, (const uint8_t *)"123456", 6, 170, false, NULL) == kMiniAKSReturnSuccess);
    assert(st.bags[0].failed_attempts == 0u);

    /* 4. Concurrent generation mutation mid-PBKDF2 returns Busy without corrupting state */
    bool done = false;
    int32_t rc = 0;
    lock_aks();
    mini_aks_begin_verify_locked(&st, 0, 180, true, 6, &oldWork, &done, &rc, &changed);
    unlock_aks();
    assert(!done);
    bool matched = mini_aks_run_verify_unlocked(&oldWork, (const uint8_t *)"000000", 6);
    assert(!matched);
    st.bags[0].generation++; /* simulate concurrent passcode change while unlocked */
    lock_aks();
    rc = mini_aks_finish_verify_locked(&st, 0, 180, &oldWork, matched, true, &changed);
    unlock_aks();
    assert(rc == kMiniAKSReturnBusy && st.bags[0].failed_attempts == 0u);
    mini_aks_pbkdf2_work_clear(&oldWork);
}

static void
test_v2_readonly_load_and_hkw2_unwrap(void)
{
    uint8_t s_hw[32], uuid[16], k_dev[32], k_mac[32], kek_d[32], kek_p[32];
    uint8_t class_keys[kMiniAKSV2ClassCount][32], ref_root[32];
    for (size_t i = 0; i < 32; i++) {
        s_hw[i] = (uint8_t)(0x20u + i);
        ref_root[i] = (uint8_t)(0x77u ^ i);
    }
    for (size_t i = 0; i < 16; i++) uuid[i] = (uint8_t)(0x40u + i);
    for (size_t c = 0; c < kMiniAKSV2ClassCount; c++) {
        for (size_t i = 0; i < 32; i++) class_keys[c][i] = (uint8_t)((c + 2u) * 19u + i);
    }
    assert(mini_aks_v2_derive_device_keys(s_hw, uuid, k_dev, k_mac, kek_d));

    /* Build a passcode-enabled 616-byte HKSB v2 keybag */
    MiniAKSV2BagBlob bag;
    memset(&bag, 0, sizeof(bag));
    bag.flags = kMiniAKSV2FlagHasPasscode;
    bag.generation = 7u;
    memcpy(bag.uuid, uuid, 16u);
    bag.kdf_alg = kMiniAKSV2KdfPbkdf2Sha256;
    bag.iterations = 256u;
    for (size_t i = 0; i < 32; i++) bag.salt[i] = (uint8_t)(0x90u + i);
    bag.dev_key_type = kMiniAKSV2DevKeyHwkmV2;
    bag.dev_key_blob_len = 100u;
    for (size_t i = 0; i < 100; i++) bag.dev_key_blob[i] = (uint8_t)(0x11u + i);
    assert(mini_aks_v2_derive_passcode_kek((const uint8_t *)"654321", 6, bag.salt, 256u, k_dev, kek_p));
    assert(mini_aks_v2_wrap_bag_keys(&kAesOps, &bag, kek_d, kek_p, class_keys, true, ref_root));
    uint8_t wire[kMiniAKSV2BagBlobSize];
    assert(mini_aks_v2_encode_bag(&bag, k_mac, wire));
    assert(mini_aks_v2_is_bag_blob(wire, sizeof(wire)));

    /* 1. Stage 1/2 default (no device key wired yet): blocks no-passcode fallback (§2.6 / §4.7 #8) */
    MiniAKSState st;
    MiniAKSV2ReadState v2;
    mini_aks_init(&st);
    mini_aks_v2_read_state_clear(&v2);
    int32_t handle = -1;
    assert(mini_aks_get_system(&st, true, &handle) == kMiniAKSReturnNotFound);
    int32_t rc = mini_aks_v2_try_load_readonly_locked(&st, &v2, wire, sizeof(wire), NULL, NULL, &kAesOps, &handle);
    assert(rc == kMiniAKSReturnNotFound && st.sys_load_failed && !v2.active);
    assert(mini_aks_get_system(&st, true, &handle) == kMiniAKSReturnNotFound);

    /* 2. Read-only v2 load with device keys succeeds and unlocks dk/dku only (BFU locked) */
    mini_aks_init(&st);
    mini_aks_v2_read_state_clear(&v2);
    rc = mini_aks_v2_try_load_readonly_locked(&st, &v2, wire, sizeof(wire), k_mac, kek_d, &kAesOps, &handle);
    assert(rc == kMiniAKSReturnSuccess && handle >= 1 && v2.active);
    assert(v2.loaded_class_mask == ((1u << 8u) | (1u << 11u)));
    assert(st.bags[handle].has_passcode && st.bags[handle].locked && !st.bags[handle].unlocked_since_boot);

    /* 3. Wrap test item keys for dk (8) and ak (6) and exercise mini_aks_v2_unwrap_key_readonly */
    uint8_t item_dk[32], item_ak[32], blob_dk[48], blob_ak[48], out[64];
    for (size_t i = 0; i < 32; i++) {
        item_dk[i] = (uint8_t)(0xa0u + i);
        item_ak[i] = (uint8_t)(0xb0u + i);
    }
    size_t blen = 0, olen = 0;
    assert(mini_aks_v2_wrap_item_key(&kAesOps, class_keys[2], 8u, item_dk, 32u, blob_dk, sizeof(blob_dk), &blen) == 0 && blen == 48u);
    assert(mini_aks_v2_wrap_item_key(&kAesOps, class_keys[0], 6u, item_ak, 32u, blob_ak, sizeof(blob_ak), &blen) == 0 && blen == 48u);

    /* dk (8) succeeds even while locked BFU, including metadata class+0x20 retry (0x28) */
    rc = mini_aks_v2_unwrap_key_readonly(&v2, true, false, true, &kAesOps, 8u, blob_dk, 48u, out, sizeof(out), &olen);
    assert(rc == kMiniAKSReturnSuccess && olen == 32u && memcmp(out, item_dk, 32u) == 0);
    memset(out, 0, sizeof(out));
    rc = mini_aks_v2_unwrap_key_readonly(&v2, true, false, true, &kAesOps, 0x28u, blob_dk, 48u, out, sizeof(out), &olen);
    assert(rc == kMiniAKSReturnSuccess && olen == 32u && memcmp(out, item_dk, 32u) == 0);

    /* ak (6) while locked returns 0xE00002E2 (NoPermission -> -25308) */
    rc = mini_aks_v2_unwrap_key_readonly(&v2, true, true, true, &kAesOps, 6u, blob_ak, 48u, out, sizeof(out), &olen);
    assert(rc == kMiniAKSReturnNoPermission);
    assert_not_delete_error(rc);

    /* ak (6) when unlocked without class 6 loaded returns 0xE00002F0 (NotFound -> -25291, preserve item) */
    rc = mini_aks_v2_unwrap_key_readonly(&v2, false, true, true, &kAesOps, 6u, blob_ak, 48u, out, sizeof(out), &olen);
    assert(rc == kMiniAKSReturnNotFound);
    assert_not_delete_error(rc);

    /* Tampered HKw2 blob never returns 0xE00002BC or 0xE007C013 */
    blob_dk[20] ^= 0xffu;
    rc = mini_aks_v2_unwrap_key_readonly(&v2, false, true, true, &kAesOps, 8u, blob_dk, 48u, out, sizeof(out), &olen);
    assert(rc == kMiniAKSReturnNotFound);
    assert_not_delete_error(rc);

    mini_aks_v2_read_state_clear(&v2);
}

static bool
failing_ctr(const uint8_t *k, const uint8_t *iv, MiniAKSRef::Bytes in, uint8_t *out)
{
    (void)k; (void)iv; (void)in; (void)out;
    return false;
}

static void
test_ref_key_never_returns_delete_errors(void)
{
    /* Verify MiniAKSRefAcl::process failing crypt returns 0xE00002F0, never 0xE00002BC / 0xE007C013. */
    assert(MiniAKSRefAcl::kReturnDecodeError == kMiniAKSReturnNotFound);
    assert_not_delete_error(MiniAKSRefAcl::kReturnDecodeError);

    uint8_t root[32], out[MiniAKSRef::kMaxReplyBytes];
    test_rng(NULL, root, sizeof(root));
    MiniAKSRef::BagAvailability bag = { true, true, false, true };
    MiniAKSRef::Request req = {};
    static const uint8_t dacl_true[] = { 0x01, 0x01, 0x01 };
    static const uint8_t plain[16] = { 1, 2, 3, 4 };
    req.key_class = 10u;
    req.create = true;
    req.encrypt = true;
    req.external = { dacl_true, sizeof(dacl_true) };
    req.constraint = { dacl_true, sizeof(dacl_true) };
    req.input = { plain, sizeof(plain) };
    MiniAKSRef::Writer reply = { out, sizeof(out), 0 };
    int32_t rc = MiniAKSRef::process(req, bag, root, kCB, failing_ctr, NULL, NULL, reply);
    assert(rc == kMiniAKSReturnNotFound);
    assert_not_delete_error(rc);
}

int
main(void)
{
    test_offlock_pbkdf2_and_acm_backoff();
    test_v2_readonly_load_and_hkw2_unwrap();
    test_ref_key_never_returns_delete_errors();
    puts("S23 Stage 1/2 MiniAKSHardening ASan+UBSan checks passed");
    return 0;
}
"""


def main() -> None:
    with tempfile.TemporaryDirectory() as tmp:
        src = Path(tmp) / "test_aks_hardening.cpp"
        exe = Path(tmp) / "test_aks_hardening"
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
