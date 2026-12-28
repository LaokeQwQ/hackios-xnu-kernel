#!/usr/bin/env python3
"""Host ASan+UBSan verification for S23 Stage 3 live v2 keybag runtime (MiniAKSV2Runtime.h).

Covers D1-D7 & §9 scenarios:
  1. Fresh no-passcode first migration, 250 ms (>= 200k) PBKDF2 calibration, HKw2 round-trip,
     class+0x20 normalization, and cross-reboot recovery.
  2. v1-with-passcode deferred migration, set/change/remove passcode (preserving classes 6..11 +
     ref_root, creating/keeping/destroying akpu), and keybagd-only temp kAKSSaveBag gating.
  3. All 7 protection classes across boot/unlock/lock/grace-timer/no-passcode + legacy HKwr lock
     enforcement + RAM zeroing verification.
  4. Touch ID (P15 sls=7) through repeated locks, grace, timeout, consumption and revocation.
  5. Pre-verify durable failed_attempts persistence, cross-reboot counter retention, backoff, and
     fail-closed refusal when mirror write fails.
  6. D6 fail-closed dev_key_unavailable (HWKM mismatch / double corruption with marker) + explicit
     aks_v2_reset=1 rename-only recovery.
  7. Power-loss injection across migration & passcode change + non-secret status sysctl check.
"""
import os
import subprocess
import tempfile
from pathlib import Path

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

#include "MiniAKSV2Runtime.h"

/* ---- CommonCrypto AES-256 single-block adapter ---- */
static bool
cc_aes256_block(bool enc, const uint8_t key[32], const uint8_t in[16], uint8_t out[16])
{
    size_t moved = 0;
    CCCryptorStatus st = CCCrypt(enc ? kCCEncrypt : kCCDecrypt, kCCAlgorithmAES,
        kCCOptionECBMode, key, 32u, NULL, in, 16u, out, 16u, &moved);
    return st == kCCSuccess && moved == 16u;
}
static bool cc_enc(void *ctx, const uint8_t k[32], const uint8_t i[16], uint8_t o[16]) {
    (void)ctx; return cc_aes256_block(true, k, i, o);
}
static bool cc_dec(void *ctx, const uint8_t k[32], const uint8_t i[16], uint8_t o[16]) {
    (void)ctx; return cc_aes256_block(false, k, i, o);
}

/* ---- Deterministic PRNG ---- */
static uint64_t g_rng_state = 0x9e3779b97f4a7c15ULL;
static void
mock_fill_random(void *ctx, uint8_t *buf, size_t len)
{
    (void)ctx;
    for (size_t i = 0; i < len; i++) {
        uint64_t x = g_rng_state;
        x ^= x << 13; x ^= x >> 7; x ^= x << 17;
        g_rng_state = x;
        buf[i] = (uint8_t)(x & 0xffu);
    }
}

/* ---- In-memory durable FS with power-loss / write-fail injection ---- */
#define MAX_FILES 24
struct MockFile {
    bool used;
    char path[128];
    uint8_t data[1024];
    size_t len;
};

struct MockPlat {
    struct MockFile files[MAX_FILES];
    bool fail_writes;
    int  fail_write_after; /* >0: fail after N write/rename ops */
    int  write_ops;
    bool hwkm_fail;
    uint8_t hwkm_epoch; /* bump to simulate different device key */
    bool bio_enrolled;
    bool reset_boot_arg;
    uint64_t fake_us;
    uint64_t calib_step_us; /* elapsed us returned for 10k calib loop */
    bool has_legacy_ref;
    uint8_t legacy_ref[32];
};

static struct MockFile *
fs_find(struct MockPlat *p, const char *path)
{
    for (int i = 0; i < MAX_FILES; i++) {
        if (p->files[i].used && strcmp(p->files[i].path, path) == 0) {
            return &p->files[i];
        }
    }
    return NULL;
}

static struct MockFile *
fs_alloc(struct MockPlat *p, const char *path)
{
    struct MockFile *f = fs_find(p, path);
    if (f != NULL) return f;
    for (int i = 0; i < MAX_FILES; i++) {
        if (!p->files[i].used) {
            p->files[i].used = true;
            snprintf(p->files[i].path, sizeof(p->files[i].path), "%s", path);
            p->files[i].len = 0;
            return &p->files[i];
        }
    }
    return NULL;
}

static void
fs_put(struct MockPlat *p, const char *path, const uint8_t *data, size_t len)
{
    struct MockFile *f = fs_alloc(p, path);
    assert(f != NULL && len <= sizeof(f->data));
    memcpy(f->data, data, len);
    f->len = len;
}

static bool
fs_write_tmp(void *ctx, const char *tmp_path, const uint8_t *data, size_t len)
{
    struct MockPlat *p = (struct MockPlat *)ctx;
    if (p->fail_writes) return false;
    if (p->fail_write_after > 0 && p->write_ops >= p->fail_write_after) return false;
    p->write_ops++;
    struct MockFile *f = fs_alloc(p, tmp_path);
    if (f == NULL || len > sizeof(f->data)) return false;
    memcpy(f->data, data, len);
    f->len = len;
    return true;
}

static bool
fs_rename(void *ctx, const char *src_path, const char *dst_path)
{
    struct MockPlat *p = (struct MockPlat *)ctx;
    if (p->fail_writes) return false;
    if (p->fail_write_after > 0 && p->write_ops >= p->fail_write_after) return false;
    p->write_ops++;
    struct MockFile *sf = fs_find(p, src_path);
    if (sf == NULL) return false;
    struct MockFile *df = fs_alloc(p, dst_path);
    if (df == NULL) return false;
    memcpy(df->data, sf->data, sf->len);
    df->len = sf->len;
    sf->used = false;
    return true;
}

static bool
fs_read(void *ctx, const char *path, uint8_t *buf, size_t cap, size_t *out_len)
{
    struct MockPlat *p = (struct MockPlat *)ctx;
    struct MockFile *f = fs_find(p, path);
    if (f == NULL || f->len > cap) return false;
    memcpy(buf, f->data, f->len);
    *out_len = f->len;
    return true;
}

static bool
fs_exists(void *ctx, const char *path)
{
    return fs_find((struct MockPlat *)ctx, path) != NULL;
}

static bool
fs_rename_if_exists(void *ctx, const char *src_path, const char *dst_path)
{
    struct MockPlat *p = (struct MockPlat *)ctx;
    if (fs_find(p, src_path) == NULL) return false;
    return fs_rename(ctx, src_path, dst_path);
}

static bool
hwkm_gen(void *ctx, uint8_t lt_out[100], size_t *len_out)
{
    struct MockPlat *p = (struct MockPlat *)ctx;
    if (p->hwkm_fail) return false;
    mock_fill_random(NULL, lt_out, 100u);
    lt_out[0] = (uint8_t)(0x42u ^ p->hwkm_epoch);
    *len_out = 100u;
    return true;
}

static bool
hwkm_derive(void *ctx, const uint8_t *lt, size_t lt_len, uint8_t sw_out[32])
{
    struct MockPlat *p = (struct MockPlat *)ctx;
    if (p->hwkm_fail || lt == NULL || lt_len != 100u) return false;
    uint8_t key[4] = { 'H', 'W', 'K', p->hwkm_epoch };
    mini_aks_hmac_sha256(key, sizeof(key), lt, lt_len, NULL, 0, sw_out);
    return true;
}

static uint64_t
plat_now_us(void *ctx)
{
    struct MockPlat *p = (struct MockPlat *)ctx;
    p->fake_us += (p->calib_step_us ? p->calib_step_us : 11200ULL);
    return p->fake_us;
}

static bool plat_bio(void *ctx) { return ((struct MockPlat *)ctx)->bio_enrolled; }
static bool plat_reset(void *ctx) { return ((struct MockPlat *)ctx)->reset_boot_arg; }
static bool plat_ref(void *ctx, uint8_t out[32]) {
    struct MockPlat *p = (struct MockPlat *)ctx;
    if (!p->has_legacy_ref) return false;
    memcpy(out, p->legacy_ref, 32u);
    return true;
}

static MiniAKSV2RuntimeOps
make_ops(struct MockPlat *p)
{
    MiniAKSV2RuntimeOps ops;
    memset(&ops, 0, sizeof(ops));
    ops.storage.ctx = p;
    ops.storage.write_tmp_sync = fs_write_tmp;
    ops.storage.rename_dir_sync = fs_rename;
    ops.storage.read_file = fs_read;
    ops.storage.file_exists = fs_exists;
    ops.hwkm.ctx = p;
    ops.hwkm.generate_lt = hwkm_gen;
    ops.hwkm.prepare_and_derive = hwkm_derive;
    ops.aes.encrypt_block = cc_enc;
    ops.aes.decrypt_block = cc_dec;
    ops.rng.fill_random = mock_fill_random;
    ops.plat_ctx = p;
    ops.now_us = plat_now_us;
    ops.bio_enrolled = plat_bio;
    ops.reset_boot_arg = plat_reset;
    ops.rename_if_exists = fs_rename_if_exists;
    ops.read_ref_key = plat_ref;
    return ops;
}

/* Helper: full v2 wrap/unwrap through runtime vault */
static int32_t
rt_wrap(MiniAKSState *st, MiniAKSV2Runtime *rt, const MiniAKSV2RuntimeOps *ops,
    uint64_t now, uint32_t raw_cls, const uint8_t plain[32], uint8_t out[48], size_t *out_len)
{
    uint8_t ck[32];
    int32_t rc = mini_aks_v2_get_key_for_op_locked(st, rt, now, raw_cls, ck);
    if (rc != kMiniAKSReturnSuccess) {
        mini_aks_zero(ck, sizeof(ck));
        return rc;
    }
    rc = mini_aks_v2_wrap_item_key(&ops->aes, ck, raw_cls, plain, 32u, out, 48u, out_len);
    mini_aks_zero(ck, sizeof(ck));
    return rc;
}

static int32_t
rt_unwrap(MiniAKSState *st, MiniAKSV2Runtime *rt, const MiniAKSV2RuntimeOps *ops,
    uint64_t now, uint32_t raw_cls, const uint8_t *wrapped, size_t wlen, uint8_t out[32])
{
    uint8_t ck[32];
    uint8_t hdr_cls = wrapped[4];
    int32_t rc = mini_aks_v2_get_key_for_op_locked(st, rt, now, hdr_cls, ck);
    if (rc != kMiniAKSReturnSuccess) {
        mini_aks_zero(ck, sizeof(ck));
        return rc;
    }
    size_t plen = 0;
    rc = mini_aks_v2_unwrap_item_key(&ops->aes, ck, raw_cls, wrapped, wlen, out, 32u, &plen);
    mini_aks_zero(ck, sizeof(ck));
    assert(rc != kMiniAKSReturnSuccess || plen == 32u);
    return rc;
}

static int32_t
rt_change_and_commit(MiniAKSState *st, MiniAKSV2Runtime *rt, const MiniAKSV2RuntimeOps *ops,
    uint64_t now, const char *old_pin, const char *new_pin, int32_t *out_temp)
{
    int32_t rc = mini_aks_v2_begin_change_locked(st, rt, now, &rt->change_work);
    if (rc != kMiniAKSReturnSuccess) return rc;
    mini_aks_v2_run_change_offlock(rt, ops, &rt->change_work,
        (const uint8_t *)old_pin, strlen(old_pin),
        (const uint8_t *)new_pin, strlen(new_pin));
    int32_t tmp = -1;
    rc = mini_aks_v2_stage_change_locked(st, rt, now, &rt->change_work, &tmp);
    mini_aks_v2_change_work_zero(&rt->change_work);
    if (out_temp != NULL) *out_temp = tmp;
    if (rc != kMiniAKSReturnSuccess) return rc;

    /* Check keybagd-only kAKSSaveBag gate (§6.3). */
    uint8_t saved[kMiniAKSV2BagBlobSize];
    size_t slen = sizeof(saved);
    assert(mini_aks_v2_save_bag_locked(rt, tmp, false, NULL, saved, &slen) == kMiniAKSReturnNoPermission);
    slen = sizeof(saved);
    assert(mini_aks_v2_save_bag_locked(rt, tmp, true, &rt->temp_slots[tmp], saved, &slen) == kMiniAKSReturnSuccess);
    assert(slen == kMiniAKSV2BagBlobSize);

    /* Commit mirrors & install into active runtime. */
    uint64_t seq = rt->mirror_seq;
    assert(mini_aks_v2_commit_passcode_change_mirrors(&ops->storage,
        kMiniAKSV2MirrorAPath, kMiniAKSV2MirrorBPath, kMiniAKSV2TmpPath,
        &seq, &rt->temp_slots[tmp].bag, rt->k_mac));
    MiniAKSV2TempSlot *ts = &rt->temp_slots[tmp];
    bool has_pass = (ts->bag.flags & kMiniAKSV2FlagHasPasscode) != 0;
    rt->bag = ts->bag;
    rt->mirror_seq = seq;
    mini_aks_v2_vault_init_boot(&rt->vault, has_pass, ops->bio_enrolled(ops->plat_ctx),
        ts->class_keys[mini_aks_v2_class_index(8u)],
        ts->class_keys[mini_aks_v2_class_index(11u)]);
    mini_aks_v2_vault_on_passcode_unlock(&rt->vault, ts->class_keys, ts->has_akpu,
        ts->has_ref_root, ts->has_ref_root ? ts->ref_root : NULL);
    mini_aks_v2_populate_bag_from_blob(&st->bags[0], &ts->bag, 0u, false);
    st->bags[0].locked = false;
    st->bags[0].unlocked_since_boot = true;
    mini_aks_v2_temp_slot_zero(ts);
    mini_aks_unload_bag(st, tmp);
    return kMiniAKSReturnSuccess;
}

static int32_t
rt_verify_or_unlock(MiniAKSState *st, MiniAKSV2Runtime *rt, const MiniAKSV2RuntimeOps *ops,
    uint64_t now, const char *pin, bool do_unlock, bool *changed)
{
    bool done = false;
    int32_t rc = kMiniAKSReturnNotFound;
    mini_aks_v2_begin_verify_locked(st, rt, now, do_unlock, strlen(pin),
        &rt->verify_work, &done, &rc, changed);
    if (!done) {
        mini_aks_v2_run_verify_offlock(ops, &rt->verify_work, (const uint8_t *)pin, strlen(pin));
        rc = mini_aks_v2_finish_verify_locked(st, rt, now, &rt->verify_work, do_unlock, changed);
    }
    mini_aks_v2_verify_work_zero(&rt->verify_work);
    return rc;
}

static void
simulate_reboot(struct MockPlat *p, MiniAKSState *st, MiniAKSV2Runtime *rt,
    const MiniAKSV2RuntimeOps *ops, const uint8_t *sysbag, size_t sysbag_len)
{
    mini_aks_init(st);
    mini_aks_v2_runtime_init(rt);
    mini_aks_v2_boot_discover_offlock(rt, ops, sysbag, sysbag_len, &rt->boot_work);
    if (rt->boot_work.action == kMiniAKSV2SelectUseV2) {
        mini_aks_v2_populate_bag_from_blob(&st->bags[0], &rt->boot_work.bag,
            rt->boot_work.failed_attempts, true);
        st->sys_loaded = true;
        mini_aks_v2_install_boot_result_locked(rt, &rt->boot_work, p->bio_enrolled);
    } else if (rt->boot_work.action == kMiniAKSV2SelectDeviceKeyUnavailable) {
        mini_aks_v2_apply_unavailable_locked(st, rt);
    }
    mini_aks_v2_boot_result_zero(&rt->boot_work);
}

/* ---- Test 1: Fresh no-passcode migration, calibration, HKw2, class+0x20, reboot ---- */
static void
test_fresh_no_passcode_migration_and_reboot(void)
{
    struct MockPlat plat;
    memset(&plat, 0, sizeof(plat));
    plat.calib_step_us = 11200ULL; /* ~223k iterations for 250 ms, matches K90 */
    MiniAKSV2RuntimeOps ops = make_ops(&plat);

    MiniAKSState st;
    MiniAKSV2Runtime rt;
    mini_aks_init(&st);
    mini_aks_v2_runtime_init(&rt);

    mini_aks_v2_boot_discover_offlock(&rt, &ops, NULL, 0, &rt.boot_work);
    assert(rt.boot_work.action == kMiniAKSV2SelectUseV1OrMigrate);

    assert(mini_aks_v2_run_first_migration_offlock(&rt, &ops, st.bags[0].uuid,
        false, NULL, 0, 10u, 0u, 0u, &rt.boot_work));
    mini_aks_v2_install_migration_result_locked(&rt, &st.bags[0], &rt.boot_work, false);
    mini_aks_v2_boot_result_zero(&rt.boot_work);

    assert(rt.active && !rt.dev_key_unavailable);
    assert(rt.bag.iterations >= kMiniAKSV2MinIterations && rt.bag.iterations == 230000u);
    assert(rt.vault.has_ref_root && !rt.vault.has_akpu);
    assert(fs_exists(&plat, kMiniAKSV2MirrorAPath));
    assert(fs_exists(&plat, kMiniAKSV2MirrorBPath));
    assert(fs_exists(&plat, kMiniAKSV2ActiveMarkerPath));

    /* Wrap & unwrap classes 6..11, including +0x20 retry bit; class 12 unavailable without passcode. */
    uint8_t plain[32], wrapped[7][48], unwrapped[32];
    size_t wlen = 0;
    for (uint32_t cls = 6; cls <= 11; cls++) {
        memset(plain, (int)(0x30u + cls), sizeof(plain));
        assert(rt_wrap(&st, &rt, &ops, 100, cls, plain, wrapped[cls - 6], &wlen) == kMiniAKSReturnSuccess);
        assert(wlen == 48u && memcmp(wrapped[cls - 6], "HKw2", 4u) == 0);
        assert(rt_unwrap(&st, &rt, &ops, 100, cls + 0x20u, wrapped[cls - 6], wlen, unwrapped) == kMiniAKSReturnSuccess);
        assert(memcmp(plain, unwrapped, 32u) == 0);
        /* Wrong class mismatch -> non-destructive 0xE00002F0. */
        uint32_t other = (cls == 6u) ? 7u : 6u;
        assert(rt_unwrap(&st, &rt, &ops, 100, other, wrapped[cls - 6], wlen, unwrapped) == kMiniAKSReturnNotFound);
    }
    assert(rt_wrap(&st, &rt, &ops, 100, 12u, plain, wrapped[6], &wlen) == kMiniAKSReturnNotFound);

    /* Reboot and verify all 6 HKw2 blobs + ref_root survive byte-for-byte. */
    uint8_t ref_before[32];
    memcpy(ref_before, rt.vault.ref_root, 32u);
    simulate_reboot(&plat, &st, &rt, &ops, NULL, 0);
    assert(rt.active && rt.vault.has_ref_root && memcmp(rt.vault.ref_root, ref_before, 32u) == 0);
    for (uint32_t cls = 6; cls <= 11; cls++) {
        memset(plain, (int)(0x30u + cls), sizeof(plain));
        assert(rt_unwrap(&st, &rt, &ops, 200, cls, wrapped[cls - 6], 48u, unwrapped) == kMiniAKSReturnSuccess);
        assert(memcmp(plain, unwrapped, 32u) == 0);
    }
}

/* ---- Test 2: v1 passcode migration + set/change/remove passcode + akpu D3 ---- */
static void
test_passcode_lifecycle_and_akpu_d3(void)
{
    struct MockPlat plat;
    memset(&plat, 0, sizeof(plat));
    plat.calib_step_us = 25000ULL; /* slower CPU -> clamped at 200,000 floor */
    plat.has_legacy_ref = true;
    memset(plat.legacy_ref, 0x77, 32u);
    MiniAKSV2RuntimeOps ops = make_ops(&plat);

    MiniAKSState st;
    MiniAKSV2Runtime rt;
    mini_aks_init(&st);
    mini_aks_v2_runtime_init(&rt);

    /* Migrate from no-passcode preserving legacy .mini-aks-ref-v1. */
    assert(mini_aks_v2_run_first_migration_offlock(&rt, &ops, st.bags[0].uuid,
        false, NULL, 0, 10u, 0u, 0u, &rt.boot_work));
    mini_aks_v2_install_migration_result_locked(&rt, &st.bags[0], &rt.boot_work, false);
    mini_aks_v2_boot_result_zero(&rt.boot_work);
    assert(rt.bag.iterations == kMiniAKSV2MinIterations);
    assert(rt.vault.has_ref_root && memcmp(rt.vault.ref_root, plat.legacy_ref, 32u) == 0);

    /* Wrap class 6 (ak) item before passcode is ever set. */
    uint8_t p6[32], w6[48], out[32];
    size_t wlen = 0;
    memset(p6, 0xa1, sizeof(p6));
    assert(rt_wrap(&st, &rt, &ops, 100, 6u, p6, w6, &wlen) == kMiniAKSReturnSuccess);

    /* Set passcode "111111": classes 6..11 + ref_root preserved, akpu created! */
    assert(rt_change_and_commit(&st, &rt, &ops, 110, "", "111111", NULL) == kMiniAKSReturnSuccess);
    assert(rt.bag.generation == 2u && rt.vault.has_passcode && rt.vault.has_akpu);
    assert(memcmp(rt.vault.ref_root, plat.legacy_ref, 32u) == 0);
    assert(rt_unwrap(&st, &rt, &ops, 115, 6u, w6, 48u, out) == kMiniAKSReturnSuccess);
    assert(memcmp(out, p6, 32u) == 0);

    uint8_t p12[32], w12[48];
    memset(p12, 0xc2, sizeof(p12));
    assert(rt_wrap(&st, &rt, &ops, 120, 12u, p12, w12, &wlen) == kMiniAKSReturnSuccess);

    /* Change passcode "111111" -> "222222": wrong old rejected, right old preserves all 7 classes. */
    assert(rt_change_and_commit(&st, &rt, &ops, 130, "000000", "222222", NULL) == kMiniAKSReturnBadPassword);
    assert(rt_change_and_commit(&st, &rt, &ops, 135, "111111", "222222", NULL) == kMiniAKSReturnSuccess);
    assert(rt.bag.generation == 3u);

    /* Reboot: old passcode fails, new passcode unlocks all 7 classes including akpu. */
    simulate_reboot(&plat, &st, &rt, &ops, NULL, 0);
    assert(rt.active && st.bags[0].locked && !st.bags[0].unlocked_since_boot);
    bool chg = false;
    assert(rt_verify_or_unlock(&st, &rt, &ops, 200, "111111", true, &chg) == kMiniAKSReturnBadPassword);
    assert(rt_verify_or_unlock(&st, &rt, &ops, 205, "222222", true, &chg) == kMiniAKSReturnSuccess && chg);
    assert(rt_unwrap(&st, &rt, &ops, 210, 6u, w6, 48u, out) == kMiniAKSReturnSuccess && memcmp(out, p6, 32u) == 0);
    assert(rt_unwrap(&st, &rt, &ops, 210, 12u, w12, 48u, out) == kMiniAKSReturnSuccess && memcmp(out, p12, 32u) == 0);

    /* Remove passcode ("222222" -> ""): D3 destroys akpu permanently while preserving 6..11. */
    assert(rt_change_and_commit(&st, &rt, &ops, 220, "222222", "", NULL) == kMiniAKSReturnSuccess);
    assert(!rt.vault.has_passcode && !rt.vault.has_akpu);
    assert(rt_unwrap(&st, &rt, &ops, 225, 6u, w6, 48u, out) == kMiniAKSReturnSuccess && memcmp(out, p6, 32u) == 0);
    assert(rt_unwrap(&st, &rt, &ops, 225, 12u, w12, 48u, out) == kMiniAKSReturnNotFound);

    /* Re-enable passcode: brand-new akpu cannot open old w12 (D3 verified). */
    assert(rt_change_and_commit(&st, &rt, &ops, 230, "", "333333", NULL) == kMiniAKSReturnSuccess);
    assert(rt.vault.has_akpu);
    assert(rt_unwrap(&st, &rt, &ops, 235, 12u, w12, 48u, out) == kMiniAKSReturnNotFound);
    assert(rt_unwrap(&st, &rt, &ops, 235, 6u, w6, 48u, out) == kMiniAKSReturnSuccess && memcmp(out, p6, 32u) == 0);
}

/* ---- Test 3: Lock matrix, grace timer, RAM zeroing, Touch ID sls=7 vault ---- */
static void
test_lock_matrix_zeroing_and_touchid(void)
{
    struct MockPlat plat;
    memset(&plat, 0, sizeof(plat));
    plat.calib_step_us = 25000ULL;
    plat.bio_enrolled = false;
    MiniAKSV2RuntimeOps ops = make_ops(&plat);

    MiniAKSState st;
    MiniAKSV2Runtime rt;
    mini_aks_init(&st);
    mini_aks_v2_runtime_init(&rt);

    /* Direct v1-with-passcode migration path. */
    assert(mini_aks_v2_run_first_migration_offlock(&rt, &ops, st.bags[0].uuid,
        true, (const uint8_t *)"654321", 6u, 10u, 30u, 0u, &rt.boot_work));
    mini_aks_v2_install_migration_result_locked(&rt, &st.bags[0], &rt.boot_work, false);
    mini_aks_v2_boot_result_zero(&rt.boot_work);

    /* Reboot into BFU (locked, before first unlock). */
    simulate_reboot(&plat, &st, &rt, &ops, NULL, 0);
    assert(!mini_aks_v2_arm_bio_unlock_locked(&st, &rt, 99, 10, true));
    uint8_t p[32] = { 1, 2, 3 }, w[48];
    size_t wlen = 0;
    /* dk(8), dku(11) accessible before first unlock; all others return 0xE00002E2. */
    assert(rt_wrap(&st, &rt, &ops, 100, 8u, p, w, &wlen) == kMiniAKSReturnSuccess);
    assert(rt_wrap(&st, &rt, &ops, 100, 11u, p, w, &wlen) == kMiniAKSReturnSuccess);
    for (uint32_t c : (uint32_t[]){ 6u, 7u, 9u, 10u, 12u }) {
        assert(rt_wrap(&st, &rt, &ops, 100, c, p, w, &wlen) == kMiniAKSReturnNoPermission);
    }

    /* Unlock with passcode -> all 7 classes accessible. */
    bool chg = false;
    assert(rt_verify_or_unlock(&st, &rt, &ops, 110, "654321", true, &chg) == kMiniAKSReturnSuccess);
    for (uint32_t c = 6u; c <= 12u; c++) {
        assert(rt_wrap(&st, &rt, &ops, 115, c, p, w, &wlen) == kMiniAKSReturnSuccess);
    }

    /* Lock with grace_period=30 (non-immediate), then expire grace timer -> ak/aku/akpu ZEROED! */
    assert(mini_aks_v2_lock_device_locked(&st, &rt, 0, false, 120, plat.bio_enrolled, &chg) == kMiniAKSReturnSuccess);
    assert(!st.bags[0].locked && st.bags[0].locking_pending);
    assert(rt_wrap(&st, &rt, &ops, 140, 6u, p, w, &wlen) == kMiniAKSReturnSuccess);
    /* At t=155 (>= 120+30), grace timer expires: bio_enrolled=false -> Cleared & zeroed in RAM! */
    assert(rt_wrap(&st, &rt, &ops, 155, 6u, p, w, &wlen) == kMiniAKSReturnNoPermission);
    assert(rt.vault.ak_state == kMiniAKSV2KeysCleared);
    assert(mini_aks_v2_is_all_zero(rt.vault.class_keys[mini_aks_v2_class_index(6u)], 32u));
    assert(mini_aks_v2_is_all_zero(rt.vault.class_keys[mini_aks_v2_class_index(9u)], 32u));
    assert(mini_aks_v2_is_all_zero(rt.vault.class_keys[mini_aks_v2_class_index(12u)], 32u));
    /* ck/cku/dk/dku remain available after lock. */
    assert(rt_wrap(&st, &rt, &ops, 155, 7u, p, w, &wlen) == kMiniAKSReturnSuccess);
    assert(rt_wrap(&st, &rt, &ops, 155, 10u, p, w, &wlen) == kMiniAKSReturnSuccess);
    /* Cannot arm Touch ID when ak_state == Cleared. */
    assert(!mini_aks_v2_vault_on_bio_match(&rt.vault, 160, 15));

    /* Two 0x08 requests with immediate passcode policy report changed=1 then changed=0. */
    plat.bio_enrolled = true;
    assert(rt_verify_or_unlock(&st, &rt, &ops, 170, "654321", true, &chg) == kMiniAKSReturnSuccess);
    MiniAKSBag *bag = &st.bags[0];
    bag->grace_period = 0;
    assert(mini_aks_v2_lock_device_locked(&st, &rt, 0, false, 180, plat.bio_enrolled, &chg) == 0 && chg);
    assert(mini_aks_v2_lock_device_locked(&st, &rt, 0, false, 181, plat.bio_enrolled, &chg) == 0 && !chg);
    assert(rt.vault.ak_state == kMiniAKSV2KeysRetained);
    assert(rt_wrap(&st, &rt, &ops, 185, 6u, p, w, &wlen) == kMiniAKSReturnNoPermission);

    /* The match alone does not make protected classes available. */
    assert(mini_aks_v2_arm_bio_unlock_locked(&st, &rt, 190, 10, plat.bio_enrolled));
    assert(rt.vault.bio_armed && rt.vault.ak_state == kMiniAKSV2KeysRetained);
    assert(mini_aks_compute_lock_state(bag, 190) == kMiniAKSLockBioUnlocked);
    assert(bag->bio_unlock_deadline == 200 && rt.vault.bio_deadline == 200);
    assert(rt_wrap(&st, &rt, &ops, 195, 6u, p, w, &wlen) == kMiniAKSReturnNoPermission);

    /* Timeout at t=205: bio_armed clears, keys remain Retained, re-arm works. */
    assert(rt_verify_or_unlock(&st, &rt, &ops, 205, "", true, &chg) == kMiniAKSReturnBadPassword);
    assert(!rt.vault.bio_armed && rt.vault.ak_state == kMiniAKSV2KeysRetained);

    /* A fresh match can be consumed once. */
    assert(mini_aks_v2_arm_bio_unlock_locked(&st, &rt, 210, 10, plat.bio_enrolled));
    assert(rt_verify_or_unlock(&st, &rt, &ops, 212, "", true, &chg) == kMiniAKSReturnSuccess && chg);
    assert(rt.vault.ak_state == kMiniAKSV2KeysAvailable && !rt.vault.bio_armed);
    assert(rt_wrap(&st, &rt, &ops, 215, 12u, p, w, &wlen) == kMiniAKSReturnSuccess);

    /* The first match can finish a pending lock, or arrive right at its deadline. */
    bag->grace_period = 30;
    uint64_t start = 220;
    for (uint64_t delay : (uint64_t[]){ 5, 30 }) {
        uint64_t match = start + delay;
        assert(mini_aks_v2_lock_device_locked(&st, &rt, 0, false, start, plat.bio_enrolled, &chg) == 0 && chg);
        assert(bag->locking_pending && !bag->locked && !rt.vault.locked);
        assert(rt.vault.ak_state == kMiniAKSV2KeysAvailable);
        assert(mini_aks_v2_arm_bio_unlock_locked(&st, &rt, match, 10, plat.bio_enrolled));
        assert(bag->locked && !bag->locking_pending && !bag->lock_deadline && rt.vault.locked);
        assert(bag->bio_unlocked && rt.vault.bio_armed && rt.vault.ak_state == kMiniAKSV2KeysRetained);
        assert(bag->bio_unlock_deadline == match + 10 && rt.vault.bio_deadline == match + 10);
        assert(rt_wrap(&st, &rt, &ops, match, 6u, p, w, &wlen) == kMiniAKSReturnNoPermission);
        assert(rt_verify_or_unlock(&st, &rt, &ops, match + 1, "", true, &chg) == 0 && chg);
        assert(!bag->locked && !bag->bio_unlocked && !rt.vault.locked && !rt.vault.bio_armed);
        assert(rt.vault.ak_state == kMiniAKSV2KeysAvailable);
        start += 40;
    }

    /* An explicit re-lock cancels an unused grant even if the vault is already locked. */
    assert(mini_aks_v2_lock_device_locked(&st, &rt, 0, true, 300, plat.bio_enrolled, &chg) == 0 && chg);
    assert(mini_aks_v2_arm_bio_unlock_locked(&st, &rt, 301, 10, plat.bio_enrolled));
    assert(mini_aks_v2_lock_device_locked(&st, &rt, 0, true, 302, plat.bio_enrolled, &chg) == 0 && chg);
    assert(!bag->bio_unlocked && !rt.vault.bio_armed && !bag->bio_unlock_deadline && !rt.vault.bio_deadline);
    assert(rt.vault.ak_state == kMiniAKSV2KeysRetained);
    assert(rt_verify_or_unlock(&st, &rt, &ops, 303, "", true, &chg) == kMiniAKSReturnBadPassword);

    mini_aks_v2_vault_revoke_biometry(&rt.vault);
    assert(rt.vault.ak_state == kMiniAKSV2KeysCleared);
    assert(mini_aks_v2_is_all_zero(rt.vault.class_keys[mini_aks_v2_class_index(6u)], 32u));
    assert(!mini_aks_v2_arm_bio_unlock_locked(&st, &rt, 304, 10, plat.bio_enrolled));
    assert(!bag->bio_unlocked && !rt.vault.bio_armed);

    /* A fresh enrollment check can also withdraw an outstanding match. */
    assert(rt_verify_or_unlock(&st, &rt, &ops, 310, "654321", true, &chg) == 0 && chg);
    assert(mini_aks_v2_lock_device_locked(&st, &rt, 0, true, 311, plat.bio_enrolled, &chg) == 0 && chg);
    assert(mini_aks_v2_arm_bio_unlock_locked(&st, &rt, 312, 10, plat.bio_enrolled));
    plat.bio_enrolled = false;
    assert(!mini_aks_v2_arm_bio_unlock_locked(&st, &rt, 313, 10, plat.bio_enrolled));
    assert(!bag->bio_unlocked && !rt.vault.bio_armed && rt.vault.ak_state == kMiniAKSV2KeysCleared);
    assert(rt_verify_or_unlock(&st, &rt, &ops, 314, "", true, &chg) == kMiniAKSReturnBadPassword);
}

/* ---- Test 4: Pre-verify attempt persistence, fail-closed write error, backoff ---- */
static void
test_preverify_attempts_and_fail_closed(void)
{
    struct MockPlat plat;
    memset(&plat, 0, sizeof(plat));
    plat.calib_step_us = 25000ULL;
    MiniAKSV2RuntimeOps ops = make_ops(&plat);

    MiniAKSState st;
    MiniAKSV2Runtime rt;
    mini_aks_init(&st);
    mini_aks_v2_runtime_init(&rt);

    assert(mini_aks_v2_run_first_migration_offlock(&rt, &ops, st.bags[0].uuid,
        true, (const uint8_t *)"9999", 4u, 10u, 0u, 0u, &rt.boot_work));
    mini_aks_v2_install_migration_result_locked(&rt, &st.bags[0], &rt.boot_work, false);
    mini_aks_v2_boot_result_zero(&rt.boot_work);

    simulate_reboot(&plat, &st, &rt, &ops, NULL, 0);
    bool chg = false;
    for (uint32_t i = 1; i <= 3; i++) {
        assert(rt_verify_or_unlock(&st, &rt, &ops, 100 + i, "0000", true, &chg) == kMiniAKSReturnBadPassword);
        assert(st.bags[0].failed_attempts == i);
    }

    /* Reboot preserves failed_attempts == 3! */
    simulate_reboot(&plat, &st, &rt, &ops, NULL, 0);
    assert(rt.active && st.bags[0].failed_attempts == 3u);

    /* Mirror write failure MUST fail closed even for the CORRECT passcode! */
    plat.fail_writes = true;
    assert(rt_verify_or_unlock(&st, &rt, &ops, 200, "9999", true, &chg) == kMiniAKSReturnBusy);
    assert(st.bags[0].locked);
    plat.fail_writes = false;

    /* 2 more wrong attempts -> 5 total -> 60s backoff blocks even correct passcode! */
    assert(rt_verify_or_unlock(&st, &rt, &ops, 210, "0000", true, &chg) == kMiniAKSReturnBadPassword);
    assert(rt_verify_or_unlock(&st, &rt, &ops, 211, "0000", true, &chg) == kMiniAKSReturnBadPassword);
    assert(st.bags[0].failed_attempts == 5u);
    assert(rt_verify_or_unlock(&st, &rt, &ops, 220, "9999", true, &chg) == kMiniAKSReturnBusy);

    /* After backoff expires (t=280), correct passcode unlocks and resets persisted counter to 0! */
    assert(rt_verify_or_unlock(&st, &rt, &ops, 280, "9999", true, &chg) == kMiniAKSReturnSuccess);
    assert(st.bags[0].failed_attempts == 0u);
    simulate_reboot(&plat, &st, &rt, &ops, NULL, 0);
    assert(rt.active && st.bags[0].failed_attempts == 0u);
}

/* ---- Test 5: D6 fail-closed dev_key_unavailable + explicit aks_v2_reset=1 ---- */
static void
test_d6_unavailable_and_explicit_reset(void)
{
    struct MockPlat plat;
    memset(&plat, 0, sizeof(plat));
    plat.calib_step_us = 25000ULL;
    MiniAKSV2RuntimeOps ops = make_ops(&plat);

    MiniAKSState st;
    MiniAKSV2Runtime rt;
    mini_aks_init(&st);
    mini_aks_v2_runtime_init(&rt);

    assert(mini_aks_v2_run_first_migration_offlock(&rt, &ops, st.bags[0].uuid,
        true, (const uint8_t *)"4242", 4u, 10u, 0u, 0u, &rt.boot_work));
    mini_aks_v2_install_migration_result_locked(&rt, &st.bags[0], &rt.boot_work, false);
    mini_aks_v2_boot_result_zero(&rt.boot_work);

    /* Save mirror A bytes to verify D6 NEVER overwrites mirrors. */
    struct MockFile *ma_orig = fs_find(&plat, kMiniAKSV2MirrorAPath);
    assert(ma_orig != NULL);
    uint8_t ma_snap[kMiniAKSV2MirrorSize];
    memcpy(ma_snap, ma_orig->data, kMiniAKSV2MirrorSize);
    uint8_t dummy_sys[16] = { 1, 2, 3, 4 };
    fs_put(&plat, kMiniAKSV2SysBagPath, dummy_sys, sizeof(dummy_sys));

    /* Change HWKM epoch -> device key mismatch -> D6 fail-closed! */
    plat.hwkm_epoch = 1u;
    simulate_reboot(&plat, &st, &rt, &ops, NULL, 0);
    assert(!rt.active && rt.dev_key_unavailable && st.sys_load_failed);
    assert(st.bags[0].has_passcode && st.bags[0].locked && !st.bags[0].unlocked_since_boot);
    uint8_t p[32] = { 9 }, w[48];
    size_t wlen = 0;
    assert(rt_wrap(&st, &rt, &ops, 300, 8u, p, w, &wlen) == kMiniAKSReturnNotFound);
    assert(memcmp(fs_find(&plat, kMiniAKSV2MirrorAPath)->data, ma_snap, kMiniAKSV2MirrorSize) == 0);

    /* Verify status string format contains zero secrets. */
    char status[256];
    size_t slen = mini_aks_v2_format_status(&rt, &st, status, sizeof(status));
    assert(slen > 0 && strstr(status, "active=0 unavail=1") != NULL);
    assert(strstr(status, "4242") == NULL);

    /* Now boot with explicit aks_v2_reset=1 -> renames to *.reset (preserves backups!). */
    plat.reset_boot_arg = true;
    simulate_reboot(&plat, &st, &rt, &ops, NULL, 0);
    assert(rt.reset_performed && !rt.dev_key_unavailable && !rt.active);
    assert(!fs_exists(&plat, kMiniAKSV2MirrorAPath));
    assert(!fs_exists(&plat, kMiniAKSV2MirrorBPath));
    assert(!fs_exists(&plat, kMiniAKSV2ActiveMarkerPath));
    assert(fs_exists(&plat, "/private/var/.mini-aks-bag-v2.a.reset"));
    assert(fs_exists(&plat, "/private/var/.mini-aks-bag-v2.b.reset"));
    assert(fs_exists(&plat, "/private/var/.mini-aks-v2-active.reset"));
    assert(fs_exists(&plat, "/private/var/keybags/systembag.kb.reset"));
    /* Fresh migration now succeeds cleanly on the new HWKM epoch! */
    assert(mini_aks_v2_run_first_migration_offlock(&rt, &ops, st.bags[0].uuid,
        false, NULL, 0, 10u, 0u, 0u, &rt.boot_work));
    mini_aks_v2_install_migration_result_locked(&rt, &st.bags[0], &rt.boot_work, false);
    mini_aks_v2_boot_result_zero(&rt.boot_work);
    assert(rt.active && !rt.dev_key_unavailable);
}

/* ---- Test 6: Power-loss injection across migration & higher-gen sysbag recovery ---- */
static void
test_power_loss_recovery(void)
{
    /* Sweep power-loss points 1..5 during first migration (2 ops per mirror + 2 ops for marker = 6 ops). */
    for (int cut = 1; cut <= 5; cut++) {
        struct MockPlat plat;
        memset(&plat, 0, sizeof(plat));
        plat.calib_step_us = 25000ULL;
        plat.fail_write_after = cut;
        MiniAKSV2RuntimeOps ops = make_ops(&plat);

        MiniAKSState st;
        MiniAKSV2Runtime rt;
        mini_aks_init(&st);
        mini_aks_v2_runtime_init(&rt);

        assert(!mini_aks_v2_run_first_migration_offlock(&rt, &ops, st.bags[0].uuid,
            false, NULL, 0, 10u, 0u, 0u, &rt.boot_work));

        /* Power restored: reboot must either recover valid mirror A (and self-repair B+marker) or retry cleanly. */
        plat.fail_write_after = 0;
        simulate_reboot(&plat, &st, &rt, &ops, NULL, 0);
        if (cut < 2) {
            /* Before mirror A rename finished: allowed to restart migration cleanly. */
            assert(!rt.active && !rt.dev_key_unavailable);
        } else {
            /* Mirror A is durable: boot recovers v2 and self-repairs mirror B & active marker! */
            assert(rt.active && !rt.dev_key_unavailable);
            assert(fs_exists(&plat, kMiniAKSV2MirrorAPath));
            assert(fs_exists(&plat, kMiniAKSV2MirrorBPath));
            assert(fs_exists(&plat, kMiniAKSV2ActiveMarkerPath));
        }
    }

    /* §6.3: systembag.kb written at gen=2 before mirrors (still gen=1) updated -> next boot wins gen=2! */
    struct MockPlat plat;
    memset(&plat, 0, sizeof(plat));
    plat.calib_step_us = 25000ULL;
    MiniAKSV2RuntimeOps ops = make_ops(&plat);
    MiniAKSState st;
    MiniAKSV2Runtime rt;
    mini_aks_init(&st);
    mini_aks_v2_runtime_init(&rt);

    assert(mini_aks_v2_run_first_migration_offlock(&rt, &ops, st.bags[0].uuid,
        false, NULL, 0, 10u, 0u, 0u, &rt.boot_work));
    mini_aks_v2_install_migration_result_locked(&rt, &st.bags[0], &rt.boot_work, false);
    mini_aks_v2_boot_result_zero(&rt.boot_work);

    /* Stage passcode change "8888", save v2 sysbag (gen=2), crash BEFORE mirror commit! */
    assert(mini_aks_v2_begin_change_locked(&st, &rt, 100, &rt.change_work) == kMiniAKSReturnSuccess);
    mini_aks_v2_run_change_offlock(&rt, &ops, &rt.change_work,
        (const uint8_t *)"", 0, (const uint8_t *)"8888", 4u);
    int32_t tmp = -1;
    assert(mini_aks_v2_stage_change_locked(&st, &rt, 100, &rt.change_work, &tmp) == kMiniAKSReturnSuccess);
    uint8_t sysbag_v2[kMiniAKSV2BagBlobSize];
    size_t slen = sizeof(sysbag_v2);
    assert(mini_aks_v2_save_bag_locked(&rt, tmp, true, &rt.temp_slots[tmp], sysbag_v2, &slen) == kMiniAKSReturnSuccess);
    mini_aks_v2_change_work_zero(&rt.change_work);

    /* Reboot passing sysbag_v2: selects gen=2, repairs mirrors to gen=2, "8888" unlocks! */
    simulate_reboot(&plat, &st, &rt, &ops, sysbag_v2, slen);
    assert(rt.active && rt.bag.generation == 2u && st.bags[0].has_passcode && st.bags[0].locked);
    bool chg = false;
    assert(rt_verify_or_unlock(&st, &rt, &ops, 200, "8888", true, &chg) == kMiniAKSReturnSuccess && chg);
    /* Second reboot without sysbag still has gen=2 because mirrors were repaired! */
    simulate_reboot(&plat, &st, &rt, &ops, NULL, 0);
    assert(rt.active && rt.bag.generation == 2u);
}

int
main(void)
{
    test_fresh_no_passcode_migration_and_reboot();
    test_passcode_lifecycle_and_akpu_d3();
    test_lock_matrix_zeroing_and_touchid();
    test_preverify_attempts_and_fail_closed();
    test_d6_unavailable_and_explicit_reset();
    test_power_loss_recovery();
    puts("S23 Stage 3 MiniAKSV2Runtime ASan+UBSan checks passed (6/6 suites)");
    return 0;
}
"""


def main() -> None:
    with tempfile.TemporaryDirectory() as tmp:
        src = Path(tmp) / "test_mini_aks_v2_runtime.cpp"
        exe = src.with_suffix("")
        src.write_text(HARNESS)
        subprocess.run([
            os.environ.get("CXX", "c++"),
            "-std=c++17", "-O1", "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
            "-Wall", "-Wextra", "-Werror", "-Wshadow",
            f"-I{INC_DIR}",
            str(src), "-o", str(exe),
        ], check=True)
        subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    main()
