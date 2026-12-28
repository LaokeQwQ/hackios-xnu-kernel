#!/usr/bin/env python3
"""Host ASan+UBSan tests for MiniAKSV2Mirrors.h (S23 Stage 3A §5.5/§6.2/§6.3/§7/§9 checklist)."""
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
#include <map>
#include <string>
#include <vector>

#include "MiniAKSV2Mirrors.h"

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

struct MockFs {
    std::map<std::string, std::vector<uint8_t>> files;
    int io_step = 0;
    int fail_at_step = 0; /* 1-based step to simulate power loss; 0 = never fail */

    bool maybe_fail() {
        io_step++;
        return (fail_at_step > 0 && io_step == fail_at_step);
    }
};

static bool
fs_write_tmp(void *ctx, const char *tmp_path, const uint8_t *data, size_t len)
{
    MockFs *fs = (MockFs *)ctx;
    if (fs->maybe_fail()) return false;
    fs->files[tmp_path] = std::vector<uint8_t>(data, data + len);
    return true;
}

static bool
fs_rename(void *ctx, const char *tmp_path, const char *dst_path)
{
    MockFs *fs = (MockFs *)ctx;
    if (fs->maybe_fail()) return false;
    auto it = fs->files.find(tmp_path);
    if (it == fs->files.end()) return false;
    fs->files[dst_path] = it->second;
    fs->files.erase(it);
    return true;
}

static bool
fs_read(void *ctx, const char *path, uint8_t *buf, size_t cap, size_t *out_len)
{
    MockFs *fs = (MockFs *)ctx;
    auto it = fs->files.find(path);
    if (it == fs->files.end() || it->second.size() > cap) return false;
    memcpy(buf, it->second.data(), it->second.size());
    *out_len = it->second.size();
    return true;
}

static bool
fs_exists(void *ctx, const char *path)
{
    MockFs *fs = (MockFs *)ctx;
    return fs->files.find(path) != fs->files.end();
}

static MiniAKSV2StorageOps
make_fs_ops(MockFs *fs)
{
    return MiniAKSV2StorageOps{ fs, fs_write_tmp, fs_rename, fs_read, fs_exists };
}

struct MockHwkm {
    uint8_t lt[100];
    uint8_t sw[32];
    bool fail_gen = false;
    bool fail_derive = false;
    bool mismatch_second_derive = false;
    int derive_calls = 0;
};

static bool
hwkm_gen(void *ctx, uint8_t lt_out[100], size_t *len_out)
{
    MockHwkm *h = (MockHwkm *)ctx;
    if (h->fail_gen) return false;
    memcpy(lt_out, h->lt, 100u);
    *len_out = 100u;
    return true;
}

static bool
hwkm_derive(void *ctx, const uint8_t *lt, size_t lt_len, uint8_t sw_out[32])
{
    MockHwkm *h = (MockHwkm *)ctx;
    h->derive_calls++;
    if (h->fail_derive || lt_len != 100u || memcmp(lt, h->lt, 100u) != 0) return false;
    memcpy(sw_out, h->sw, 32u);
    if (h->mismatch_second_derive && h->derive_calls == 2) {
        sw_out[0] ^= 0x01u;
    }
    return true;
}

static uint8_t gRng = 0x11;
static bool gRngZero = false;
static void
mock_rng(void *ctx, uint8_t *buf, size_t len)
{
    (void)ctx;
    if (gRngZero) {
        memset(buf, 0, len);
        return;
    }
    for (size_t i = 0; i < len; i++) buf[i] = gRng++;
}
static const MiniAKSCallbacks kRng = { .fill_random = mock_rng };

static void
load_selection_from_fs(MockFs *fs, const uint8_t *k_mac, MiniAKSV2Selection *sel)
{
    MiniAKSV2ReplicaInputs in;
    memset(&in, 0, sizeof(in));
    auto ia = fs->files.find("mirror.a");
    auto ib = fs->files.find("mirror.b");
    auto is = fs->files.find("systembag.kb");
    if (ia != fs->files.end()) { in.mirror_a = ia->second.data(); in.mirror_a_len = ia->second.size(); }
    if (ib != fs->files.end()) { in.mirror_b = ib->second.data(); in.mirror_b_len = ib->second.size(); }
    if (is != fs->files.end()) { in.sysbag = is->second.data(); in.sysbag_len = is->second.size(); }
    in.active_marker_present = fs_exists(fs, "active");
    mini_aks_v2_select_replica(&in, k_mac, sel);
}

static void
test_mirror_codec_and_arbiter(void)
{
    uint8_t s_hw[32], uuid[16], k_dev[32], k_mac[32], kek_d[32];
    uint8_t ckeys[kMiniAKSV2ClassCount][32], ref_root[32];
    for (size_t i = 0; i < 32; i++) { s_hw[i] = (uint8_t)(0x30u + i); ref_root[i] = (uint8_t)(0x88u ^ i); }
    for (size_t i = 0; i < 16; i++) uuid[i] = (uint8_t)(0x10u + i);
    for (size_t c = 0; c < kMiniAKSV2ClassCount; c++)
        for (size_t i = 0; i < 32; i++) ckeys[c][i] = (uint8_t)((c + 1u) * 29u + i);
    assert(mini_aks_v2_derive_device_keys(s_hw, uuid, k_dev, k_mac, kek_d));

    MiniAKSV2BagBlob bag;
    memset(&bag, 0, sizeof(bag));
    bag.generation = 5u;
    memcpy(bag.uuid, uuid, 16u);
    bag.kdf_alg = kMiniAKSV2KdfPbkdf2Sha256;
    bag.iterations = 256u;
    for (size_t i = 0; i < 32; i++) bag.salt[i] = (uint8_t)(0x55u + i);
    bag.dev_key_type = kMiniAKSV2DevKeyHwkmV2;
    bag.dev_key_blob_len = 100u;
    for (size_t i = 0; i < 100; i++) bag.dev_key_blob[i] = (uint8_t)(0x22u + i);
    assert(mini_aks_v2_wrap_bag_keys(&kAesOps, &bag, kek_d, NULL, ckeys, true, ref_root));

    uint8_t wire5[kMiniAKSV2BagBlobSize], wire6[kMiniAKSV2BagBlobSize];
    assert(mini_aks_v2_encode_bag(&bag, k_mac, wire5));
    bag.generation = 6u;
    assert(mini_aks_v2_encode_bag(&bag, k_mac, wire6));

    uint8_t rec_a[kMiniAKSV2MirrorSize], rec_b[kMiniAKSV2MirrorSize];
    assert(mini_aks_v2_mirror_encode(10u, 2u, wire5, k_mac, rec_a));
    assert(mini_aks_v2_mirror_encode(11u, 3u, wire5, k_mac, rec_b));

    /* Bit-flip every byte of 704-byte mirror -> rejected as BadSha256 or BadFormat */
    MiniAKSV2MirrorRecord decoded;
    for (size_t i = 0; i < sizeof(rec_a); i++) {
        rec_a[i] ^= 0x01u;
        MiniAKSV2ParseStatus ps = mini_aks_v2_mirror_decode(rec_a, sizeof(rec_a), k_mac, &decoded);
        assert(ps == kMiniAKSV2ParseBadSha256 || ps == kMiniAKSV2ParseBadFormat);
        rec_a[i] ^= 0x01u;
    }
    /* Tamper failed_attempts and recompute outer SHA-256 -> caught as BadHmac */
    uint8_t tampered[kMiniAKSV2MirrorSize];
    memcpy(tampered, rec_a, sizeof(rec_a));
    mini_aks_wr32le(tampered + 16, 0u);
    mini_aks_sha256(tampered, kMiniAKSV2MirrorShaOff, tampered + kMiniAKSV2MirrorShaOff);
    assert(mini_aks_v2_mirror_decode(tampered, sizeof(tampered), k_mac, &decoded) == kMiniAKSV2ParseBadHmac);

    /* Arbiter: equal generation -> higher seq wins (failed_attempts=3) even if v1 sysbag overwrote disk (§6.6) */
    uint8_t v1_blob[kMiniAKSBagBlobSize];
    memset(v1_blob, 0, sizeof(v1_blob));
    mini_aks_wr32le(v1_blob + 0, kMiniAKSBagMagic);
    mini_aks_wr32le(v1_blob + 4, kMiniAKSBagVersion);
    mini_aks_sha256(v1_blob, 104u, v1_blob + 104u);

    MiniAKSV2ReplicaInputs in = { rec_a, sizeof(rec_a), rec_b, sizeof(rec_b), v1_blob, sizeof(v1_blob), true };
    MiniAKSV2Selection sel;
    mini_aks_v2_select_replica(&in, k_mac, &sel);
    assert(sel.action == kMiniAKSV2SelectUseV2 && sel.chosen_slot == kMiniAKSV2SlotMirrorB);
    assert(sel.bag.generation == 5u && sel.highest_seq == 11u && sel.failed_attempts == 3u && sel.needs_sysbag_save);

    /* Higher-generation systembag.kb (power loss after renamex_np in §6.3) beats older mirrors */
    in.sysbag = wire6;
    in.sysbag_len = sizeof(wire6);
    mini_aks_v2_select_replica(&in, k_mac, &sel);
    assert(sel.action == kMiniAKSV2SelectUseV2 && sel.chosen_slot == kMiniAKSV2SlotSystemBagV2);
    assert(sel.bag.generation == 6u && sel.needs_mirror_a_repair && sel.needs_mirror_b_repair);

    /* Corrupt mirror B -> falls back cleanly to mirror A */
    rec_b[100] ^= 0xffu;
    in.sysbag = v1_blob;
    in.sysbag_len = sizeof(v1_blob);
    mini_aks_v2_select_replica(&in, k_mac, &sel);
    assert(sel.action == kMiniAKSV2SelectUseV2 && sel.chosen_slot == kMiniAKSV2SlotMirrorA);
    assert(!sel.needs_mirror_a_repair && sel.needs_mirror_b_repair);

    /* All copies corrupt + active_marker present -> DeviceKeyUnavailable (Invariant 3: NEVER regenerate) */
    rec_a[100] ^= 0xffu;
    mini_aks_v2_select_replica(&in, k_mac, &sel);
    assert(sel.action == kMiniAKSV2SelectDeviceKeyUnavailable);

    /* All copies corrupt + active_marker absent + v1 sysbag -> UseV1OrMigrate (§6.2 steps 4..6 exception) */
    in.active_marker_present = false;
    mini_aks_v2_select_replica(&in, k_mac, &sel);
    assert(sel.action == kMiniAKSV2SelectUseV1OrMigrate);

    /* Wrong K_mac on intact mirror A (even without marker) -> DeviceKeyUnavailable (§2.6) */
    rec_a[100] ^= 0xffu;
    uint8_t wrong_mac[32];
    memcpy(wrong_mac, k_mac, 32u);
    wrong_mac[0] ^= 0x01u;
    mini_aks_v2_select_replica(&in, wrong_mac, &sel);
    assert(sel.action == kMiniAKSV2SelectDeviceKeyUnavailable);
}

static void
test_power_loss_migration_passcode_and_attempts(void)
{
    uint8_t uuid[16], ref_root[32], k_dev[32], k_mac[32], kek_d[32], kek_p1[32], kek_p2[32];
    for (size_t i = 0; i < 16; i++) uuid[i] = (uint8_t)(0x70u + i);
    for (size_t i = 0; i < 32; i++) ref_root[i] = (uint8_t)(0x44u + i);

    MockHwkm hwkm;
    for (size_t i = 0; i < 100; i++) hwkm.lt[i] = (uint8_t)(0x11u + i);
    for (size_t i = 0; i < 32; i++) hwkm.sw[i] = (uint8_t)(0x99u + i);
    MiniAKSV2HwkmOps hwkm_ops = { &hwkm, hwkm_gen, hwkm_derive };
    assert(mini_aks_v2_derive_device_keys(hwkm.sw, uuid, k_dev, k_mac, kek_d));

    /* 1. Power-loss injection at every I/O step (1..6) of §6.2 first migration */
    for (int crash_step = 1; crash_step <= 6; crash_step++) {
        MockFs fs;
        fs.fail_at_step = crash_step;
        MiniAKSV2StorageOps io = make_fs_ops(&fs);
        MiniAKSV2BagBlob bag;
        uint64_t seq = 0;
        hwkm.derive_calls = 0;
        bool ok = mini_aks_v2_migrate_first(&io, &hwkm_ops, &kAesOps, &kRng, NULL,
            uuid, true, (const uint8_t *)"123456", 6, 128u, true, ref_root,
            "mirror.a", "mirror.b", "active", "tmp", &bag, &seq);
        assert(!ok);

        MiniAKSV2Selection sel;
        load_selection_from_fs(&fs, k_mac, &sel);
        if (crash_step <= 2) {
            /* Before mirror A rename completed -> clean v1 retry allowed */
            assert(sel.action == kMiniAKSV2SelectUseV1OrMigrate);
        } else {
            /* Mirror A (and possibly B) durable -> reboot adopts v2 and repairs missing mirror/marker */
            assert(sel.action == kMiniAKSV2SelectUseV2 && sel.bag.generation == 1u);
            assert(sel.needs_marker_write);
            if (crash_step <= 4) {
                assert(sel.chosen_slot == kMiniAKSV2SlotMirrorA && sel.needs_mirror_b_repair);
            } else {
                assert(sel.chosen_slot == kMiniAKSV2SlotMirrorB && !sel.needs_mirror_b_repair);
            }
        }
    }

    /* 2. HWKM double-derive mismatch & all-zero RNG abort migration cleanly with zero disk writes */
    {
        MockFs fs;
        MiniAKSV2StorageOps io = make_fs_ops(&fs);
        MiniAKSV2BagBlob bag;
        uint64_t seq = 0;
        hwkm.mismatch_second_derive = true;
        hwkm.derive_calls = 0;
        assert(!mini_aks_v2_migrate_first(&io, &hwkm_ops, &kAesOps, &kRng, NULL,
            uuid, true, (const uint8_t *)"123456", 6, 128u, true, ref_root,
            "mirror.a", "mirror.b", "active", "tmp", &bag, &seq));
        assert(fs.files.empty());
        hwkm.mismatch_second_derive = false;

        gRngZero = true;
        hwkm.derive_calls = 0;
        assert(!mini_aks_v2_migrate_first(&io, &hwkm_ops, &kAesOps, &kRng, NULL,
            uuid, true, (const uint8_t *)"123456", 6, 128u, true, ref_root,
            "mirror.a", "mirror.b", "active", "tmp", &bag, &seq));
        assert(fs.files.empty());
        gRngZero = false;
    }

    /* 3. Successful migration -> pre-verify failed-attempt persistence -> passcode change crash recovery */
    MockFs fs;
    MiniAKSV2StorageOps io = make_fs_ops(&fs);
    MiniAKSV2BagBlob bag;
    uint64_t seq = 0;
    hwkm.derive_calls = 0;
    assert(mini_aks_v2_migrate_first(&io, &hwkm_ops, &kAesOps, &kRng, NULL,
        uuid, true, (const uint8_t *)"123456", 6, 128u, true, ref_root,
        "mirror.a", "mirror.b", "active", "tmp", &bag, &seq));
    assert(seq == 2u && fs_exists(&fs, "active"));

    /* Pre-verify attempt persistence writes to older mirror (A, seq=3) before verifying */
    assert(mini_aks_v2_persist_attempt_to_older_mirror(&io, "mirror.a", "mirror.b", "tmp", &seq, 1u, &bag, k_mac));
    assert(seq == 3u);
    MiniAKSV2Selection sel;
    load_selection_from_fs(&fs, k_mac, &sel);
    assert(sel.action == kMiniAKSV2SelectUseV2 && sel.chosen_slot == kMiniAKSV2SlotMirrorA && sel.failed_attempts == 1u);

    /* Crash during next attempt write (seq=4 -> B): fails closed and count stays >= 1 */
    fs.io_step = 0;
    fs.fail_at_step = 1;
    assert(!mini_aks_v2_persist_attempt_to_older_mirror(&io, "mirror.a", "mirror.b", "tmp", &seq, 2u, &bag, k_mac));
    assert(seq == 3u);
    fs.fail_at_step = 0;
    load_selection_from_fs(&fs, k_mac, &sel);
    assert(sel.failed_attempts == 1u);

    /* Passcode change ("123456" -> "654321"): unwrap original class keys, re-wrap with new KEK_P */
    uint8_t orig_keys[kMiniAKSV2ClassCount][32], dec_ref[32];
    uint32_t mask = 0;
    bool href = false;
    assert(mini_aks_v2_derive_passcode_kek((const uint8_t *)"123456", 6, bag.salt, 128u, k_dev, kek_p1));
    assert(mini_aks_v2_derive_passcode_kek((const uint8_t *)"654321", 6, bag.salt, 128u, k_dev, kek_p2));
    assert(mini_aks_v2_unwrap_device_classes(&kAesOps, &bag, kek_d, orig_keys, &mask, dec_ref, &href));
    assert(mini_aks_v2_unwrap_passcode_classes(&kAesOps, &bag, kek_p1, orig_keys, &mask, dec_ref, &href));

    MiniAKSV2BagBlob bag2 = bag;
    bag2.generation = 2u;
    assert(mini_aks_v2_wrap_bag_keys(&kAesOps, &bag2, kek_d, kek_p2, orig_keys, true, dec_ref));

    /* Crash after updating mirror A only -> reboot selects generation 2 (new password) with identical class keys */
    fs.io_step = 0;
    fs.fail_at_step = 3; /* mirror A succeeds (steps 1-2), mirror B fails at write (step 3) */
    assert(!mini_aks_v2_commit_passcode_change_mirrors(&io, "mirror.a", "mirror.b", "tmp", &seq, &bag2, k_mac));
    fs.fail_at_step = 0;
    load_selection_from_fs(&fs, k_mac, &sel);
    assert(sel.action == kMiniAKSV2SelectUseV2 && sel.bag.generation == 2u && sel.needs_mirror_b_repair);

    /* Complete passcode change -> both mirrors updated; old password fails on both */
    assert(mini_aks_v2_commit_passcode_change_mirrors(&io, "mirror.a", "mirror.b", "tmp", &seq, &bag2, k_mac));
    load_selection_from_fs(&fs, k_mac, &sel);
    assert(sel.action == kMiniAKSV2SelectUseV2 && !sel.needs_mirror_a_repair && !sel.needs_mirror_b_repair);
    uint8_t check_keys[kMiniAKSV2ClassCount][32];
    assert(!mini_aks_v2_unwrap_passcode_classes(&kAesOps, &sel.bag, kek_p1, check_keys, &mask, dec_ref, &href));
    assert(mini_aks_v2_unwrap_passcode_classes(&kAesOps, &sel.bag, kek_p2, check_keys, &mask, dec_ref, &href));
    assert(memcmp(check_keys[0], orig_keys[0], 32u) == 0 && memcmp(check_keys[6], orig_keys[6], 32u) == 0);
}

static void
test_touchid_vault_state_table(void)
{
    uint8_t ckeys[kMiniAKSV2ClassCount][32], ref_root[32];
    for (size_t c = 0; c < kMiniAKSV2ClassCount; c++)
        for (size_t i = 0; i < 32; i++) ckeys[c][i] = (uint8_t)(0x40u + c * 17u + i);
    for (size_t i = 0; i < 32; i++) ref_root[i] = (uint8_t)(0xc0u + i);

    MiniAKSV2ClassVault v;
    const uint8_t *kp = NULL;

    /* 1. Boot BFU: dk/dku available; ck/cku/ak/aku/akpu -> 0xE00002E2; Touch ID cannot do first unlock */
    mini_aks_v2_vault_init_boot(&v, true, true, ckeys[2], ckeys[5]);
    assert(mini_aks_v2_vault_get_class_key(&v, 8u, &kp) == 0 && memcmp(kp, ckeys[2], 32u) == 0);
    assert(mini_aks_v2_vault_get_class_key(&v, 11u, &kp) == 0 && memcmp(kp, ckeys[5], 32u) == 0);
    assert(mini_aks_v2_vault_get_class_key(&v, 7u, &kp) == kMiniAKSReturnNoPermission);
    assert(mini_aks_v2_vault_get_class_key(&v, 6u, &kp) == kMiniAKSReturnNoPermission);
    assert(!mini_aks_v2_vault_on_bio_match(&v, 100, 30));

    /* 2. First passcode unlock -> all 7 classes available */
    mini_aks_v2_vault_on_passcode_unlock(&v, ckeys, true, true, ref_root);
    for (uint32_t cls = 6; cls <= 12; cls++) {
        assert(mini_aks_v2_vault_get_class_key(&v, cls, &kp) == 0);
        assert(memcmp(kp, ckeys[cls - 6], 32u) == 0);
    }

    /* 3. Lock WITH Touch ID enrolled -> ak/aku/akpu Retained (refused 0xE00002E2), ck/cku remain available */
    mini_aks_v2_vault_on_lock(&v, true);
    assert(v.ak_state == kMiniAKSV2KeysRetained);
    mini_aks_v2_vault_on_lock(&v, true);
    assert(v.ak_state == kMiniAKSV2KeysRetained);
    assert(mini_aks_v2_vault_get_class_key(&v, 6u, &kp) == kMiniAKSReturnNoPermission);
    assert(mini_aks_v2_vault_get_class_key(&v, 9u, &kp) == kMiniAKSReturnNoPermission);
    assert(mini_aks_v2_vault_get_class_key(&v, 12u, &kp) == kMiniAKSReturnNoPermission);
    assert(mini_aks_v2_vault_get_class_key(&v, 7u, &kp) == 0);
    assert(mini_aks_v2_vault_get_class_key(&v, 10u, &kp) == 0);

    /* 4. Bio match arms sls=7 -> ak/aku/akpu STILL refused until nil-passcode 0x09 consumes it */
    assert(mini_aks_v2_vault_on_bio_match(&v, 200, 30));
    assert(v.bio_armed && v.ak_state == kMiniAKSV2KeysRetained);
    assert(mini_aks_v2_vault_get_class_key(&v, 6u, &kp) == kMiniAKSReturnNoPermission);

    /* 5. sls=7 TTL expiry returns to plain locked while keeping Retained keys */
    assert(!mini_aks_v2_vault_consume_bio_unlock(&v, 230));
    assert(!v.bio_armed && v.ak_state == kMiniAKSV2KeysRetained);

    /* 6. Fresh bio match + one-shot consume -> Available; replay fails */
    assert(mini_aks_v2_vault_on_bio_match(&v, 240, 30));
    assert(mini_aks_v2_vault_consume_bio_unlock(&v, 250));
    assert(!v.bio_armed && v.ak_state == kMiniAKSV2KeysAvailable);
    assert(mini_aks_v2_vault_get_class_key(&v, 6u, &kp) == 0 && memcmp(kp, ckeys[0], 32u) == 0);
    assert(!mini_aks_v2_vault_consume_bio_unlock(&v, 251));

    /* 7. Biometry revocation while locked -> ak/aku/akpu immediately Cleared & zeroized in memory */
    mini_aks_v2_vault_on_lock(&v, true);
    assert(v.ak_state == kMiniAKSV2KeysRetained);
    mini_aks_v2_vault_revoke_biometry(&v);
    assert(v.ak_state == kMiniAKSV2KeysCleared);
    assert(mini_aks_v2_is_all_zero(v.class_keys[0], 32u));
    assert(mini_aks_v2_is_all_zero(v.class_keys[3], 32u));
    assert(mini_aks_v2_is_all_zero(v.class_keys[6], 32u));
    assert(!mini_aks_v2_vault_on_bio_match(&v, 300, 30));

    /* Repeating a lock must recheck policy and cannot restore revoked keys. */
    mini_aks_v2_vault_on_lock(&v, true);
    assert(v.ak_state == kMiniAKSV2KeysCleared);
    mini_aks_v2_vault_on_passcode_unlock(&v, ckeys, true, true, ref_root);
    mini_aks_v2_vault_on_lock(&v, true);
    assert(mini_aks_v2_vault_on_bio_match(&v, 310, 30));
    mini_aks_v2_vault_on_lock(&v, false);
    assert(v.ak_state == kMiniAKSV2KeysCleared && !v.bio_armed && v.bio_deadline == 0);
    assert(mini_aks_v2_is_all_zero(v.class_keys[0], 32u));

    /* Losing enrollment on a repeated lock also clears the retained keys. */
    mini_aks_v2_vault_on_passcode_unlock(&v, ckeys, true, true, ref_root);
    mini_aks_v2_vault_on_lock(&v, true);
    assert(v.ak_state == kMiniAKSV2KeysRetained);
    v.bio_enrolled = false;
    mini_aks_v2_vault_on_lock(&v, true);
    assert(v.ak_state == kMiniAKSV2KeysCleared && mini_aks_v2_is_all_zero(v.class_keys[0], 32u));

    mini_aks_v2_vault_on_passcode_unlock(&v, ckeys, true, true, ref_root);
    mini_aks_v2_vault_on_lock(&v, true);
    assert(v.ak_state == kMiniAKSV2KeysCleared && mini_aks_v2_is_all_zero(v.class_keys[0], 32u));

    mini_aks_v2_vault_zero_all(&v);
}

int
main(void)
{
    static_assert(kMiniAKSV2MirrorSize == 704u, "HKM2 mirror record must be 704 bytes");
    test_mirror_codec_and_arbiter();
    test_power_loss_migration_passcode_and_attempts();
    test_touchid_vault_state_table();
    puts("S23 Stage 3A MiniAKSV2Mirrors (§5.5/§6.2/§6.3/§7/§9) ASan+UBSan checks passed");
    return 0;
}
"""


def main() -> None:
    with tempfile.TemporaryDirectory() as tmp:
        src = Path(tmp) / "test_aks_v2_mirrors.cpp"
        exe = Path(tmp) / "test_aks_v2_mirrors"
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
