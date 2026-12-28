/*
 * MiniAKSV2Runtime.h: S23 Stage 3 live v2 keybag runtime, HWKM device-key
 * binding, PBKDF2 250 ms calibration (>= 200k floor), dual-mirror recovery and
 * pre-verify attempt persistence, passcode change, Touch ID (P15 sls=7) vault
 * synchronization, HKw2 wrap/unwrap, legacy HKwr lock-state enforcement, and
 * D6 fail-closed + explicit aks_v2_reset=1 recovery.
 *
 * Pure C/C++ header with zero IOKit lock calls: compiles identically under
 * XNU 12377 arm64 and host ASan+UBSan tests.
 *
 * Locking discipline (enforced by callers in MiniAppleKeyStore.cpp):
 *   - All *_offlock() helpers perform VFS I/O, HWKM SMC calls, or PBKDF2 and
 *     MUST run strictly outside gAKSLock (serialized by gAKSV2IoLock).
 *   - All *_locked() helpers touch only in-RAM state under gAKSLock and never
 *     perform VFS I/O, HWKM SMCs, or PBKDF2.
 */
#ifndef _IOKIT_MINIAKSV2RUNTIME_H
#define _IOKIT_MINIAKSV2RUNTIME_H

#include "MiniAKSV2Mirrors.h"
#include "MiniAKSHardening.h"

static const char kMiniAKSV2MirrorAPath[]      = "/private/var/.mini-aks-bag-v2.a";
static const char kMiniAKSV2MirrorBPath[]      = "/private/var/.mini-aks-bag-v2.b";
static const char kMiniAKSV2ActiveMarkerPath[] = "/private/var/.mini-aks-v2-active";
static const char kMiniAKSV2TmpPath[]          = "/private/var/.mini-aks-bag-v2.tmp";
static const char kMiniAKSV2SysBagPath[]       = "/private/var/keybags/systembag.kb";

enum {
	kMiniAKSV2CalibSampleIters = 10000u,
	kMiniAKSV2TargetPbkdf2Us   = 250000u,
	kMiniAKSV2MigrErrNone      = 0,
	kMiniAKSV2MigrErrNoDataVol = 1,
	kMiniAKSV2MigrErrHwkm      = 2,
	kMiniAKSV2MigrErrStorage   = 3,
	kMiniAKSV2MigrErrCrypto    = 4,
};

struct MiniAKSV2RuntimeOps {
	MiniAKSV2StorageOps    storage;
	MiniAKSV2HwkmOps       hwkm;
	MiniAKSAes256BlockOps  aes;
	MiniAKSCallbacks       rng;
	void                  *rng_ctx;
	void                  *plat_ctx;
	uint64_t (*now_us)(void *ctx);
	bool     (*bio_enrolled)(void *ctx);
	bool     (*reset_boot_arg)(void *ctx);
	bool     (*rename_if_exists)(void *ctx, const char *src_path, const char *dst_path);
	bool     (*read_ref_key)(void *ctx, uint8_t out_key[32]);
};

struct MiniAKSV2TempSlot {
	bool             valid;
	bool             saved_by_keybagd;
	bool             has_akpu;
	bool             has_ref_root;
	MiniAKSV2BagBlob bag;
	uint8_t          class_keys[kMiniAKSV2ClassCount][32];
	uint8_t          ref_root[32];
};

struct MiniAKSV2BootResult {
	MiniAKSV2SelectAction action;
	MiniAKSV2BagBlob      bag;
	uint64_t              mirror_seq;
	uint32_t              failed_attempts;
	uint8_t               k_dev[32];
	uint8_t               k_mac[32];
	uint8_t               kek_d[32];
	uint8_t               class_keys[kMiniAKSV2ClassCount][32];
	uint32_t              loaded_mask;
	bool                  has_ref_root;
	uint8_t               ref_root[32];
};

struct MiniAKSV2VerifyWork {
	MiniAKSV2BagBlob bag;
	uint8_t          k_dev[32];
	uint8_t          k_mac[32];
	uint64_t         mirror_seq;
	uint32_t         next_failed;
	uint64_t         expected_generation;
	bool             matched;
	bool             persist_ok;
	bool             has_akpu;
	bool             has_ref_root;
	uint8_t          class_keys[kMiniAKSV2ClassCount][32];
	uint8_t          ref_root[32];
};

struct MiniAKSV2ChangeWork {
	MiniAKSV2BagBlob cur_bag;
	MiniAKSV2BagBlob new_bag;
	uint8_t          k_dev[32];
	uint8_t          k_mac[32];
	uint8_t          kek_d[32];
	uint64_t         mirror_seq;
	uint32_t         next_failed;
	uint64_t         expected_generation;
	bool             had_passcode;
	bool             persist_ok;
	bool             old_matched;
	bool             new_ok;
	bool             new_has_akpu;
	bool             has_ref_root;
	uint8_t          class_keys[kMiniAKSV2ClassCount][32];
	uint8_t          ref_root[32];
};

struct MiniAKSV2Runtime {
	bool                 boot_checked;
	bool                 reset_checked;
	bool                 reset_performed;
	bool                 active;
	bool                 dev_key_unavailable;
	bool                 pending_v1_migration;
	int32_t              migr_err;
	uint32_t             calibrated_iters;
	uint64_t             mirror_seq;
	MiniAKSV2BagBlob     bag;
	uint8_t              k_dev[32];
	uint8_t              k_mac[32];
	uint8_t              kek_d[32];
	MiniAKSV2ClassVault  vault;
	MiniAKSV2TempSlot    temp_slots[kMiniAKSMaxBags];
	MiniAKSV2IoScratch   io_scratch;
	MiniAKSV2BootResult  boot_work;
	MiniAKSV2VerifyWork  verify_work;
	MiniAKSV2ChangeWork  change_work;
};

static inline void
mini_aks_v2_temp_slot_zero(MiniAKSV2TempSlot *ts)
{
	if (ts != NULL) {
		mini_aks_zero(ts, sizeof(*ts));
	}
}

static inline void
mini_aks_v2_runtime_init(MiniAKSV2Runtime *rt)
{
	if (rt != NULL) {
		mini_aks_zero(rt, sizeof(*rt));
	}
}

static inline void
mini_aks_v2_runtime_zero_secrets(MiniAKSV2Runtime *rt)
{
	if (rt == NULL) {
		return;
	}
	mini_aks_zero(rt->k_dev, sizeof(rt->k_dev));
	mini_aks_zero(rt->k_mac, sizeof(rt->k_mac));
	mini_aks_zero(rt->kek_d, sizeof(rt->kek_d));
	mini_aks_v2_vault_zero_all(&rt->vault);
	for (int32_t i = 0; i < kMiniAKSMaxBags; i++) {
		mini_aks_v2_temp_slot_zero(&rt->temp_slots[i]);
	}
	mini_aks_v2_scratch_zero(&rt->io_scratch);
	mini_aks_zero(&rt->boot_work, sizeof(rt->boot_work));
	mini_aks_zero(&rt->verify_work, sizeof(rt->verify_work));
	mini_aks_zero(&rt->change_work, sizeof(rt->change_work));
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * *
 * D2 PBKDF2 Iteration Calibration (250 ms target, >= 200,000 floor)
 * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

static inline uint32_t
mini_aks_v2_calibrate_iterations_offlock(MiniAKSV2Runtime *rt, const MiniAKSV2RuntimeOps *ops)
{
	if (rt != NULL && mini_aks_v2_iters_valid(rt->calibrated_iters)) {
		return rt->calibrated_iters;
	}
	uint32_t iters = kMiniAKSV2MinIterations;
	if (ops != NULL && ops->now_us != NULL) {
		static const uint8_t sample_pass[] = "annibale-s23-calib";
		static const uint8_t sample_salt[32] = { 0x53, 0x32, 0x33, 0x43 };
		uint8_t dk[32];
		uint64_t t0 = ops->now_us(ops->plat_ctx);
		mini_aks_pbkdf2_sha256(sample_pass, sizeof(sample_pass) - 1u,
		    sample_salt, sizeof(sample_salt), kMiniAKSV2CalibSampleIters, dk);
		uint64_t t1 = ops->now_us(ops->plat_ctx);
		mini_aks_zero(dk, sizeof(dk));
		if (t1 > t0) {
			uint64_t us = t1 - t0;
			uint64_t scaled = ((uint64_t)kMiniAKSV2CalibSampleIters * kMiniAKSV2TargetPbkdf2Us) / us;
			/* Round up to 10,000-iteration granularity and clamp to [200k, 10M]. */
			scaled = ((scaled + 9999ULL) / 10000ULL) * 10000ULL;
			if (scaled < kMiniAKSV2MinIterations) {
				iters = kMiniAKSV2MinIterations;
			} else if (scaled > kMiniAKSV2MaxIterations) {
				iters = kMiniAKSV2MaxIterations;
			} else {
				iters = (uint32_t)scaled;
			}
		}
	}
	if (rt != NULL) {
		rt->calibrated_iters = iters;
	}
	return iters;
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * *
 * Helper: Mirror v2 metadata into MiniAKSBag & Sync Timers/Lock State
 * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

static inline void
mini_aks_v2_populate_bag_from_blob(MiniAKSBag *dst, const MiniAKSV2BagBlob *src,
    uint32_t failed_attempts, bool from_load)
{
	if (dst == NULL || src == NULL) {
		return;
	}
	mini_aks_fill_bag_default(dst);
	dst->from_load = from_load;
	dst->has_passcode = (src->flags & kMiniAKSV2FlagHasPasscode) != 0;
	dst->generation = (uint32_t)src->generation;
	memcpy(dst->uuid, src->uuid, sizeof(dst->uuid));
	dst->iterations = src->iterations;
	dst->failed_attempts = failed_attempts;
	dst->max_unlock_attempts = src->max_unlock_attempts ? src->max_unlock_attempts : 10u;
	dst->grace_period = src->grace_period;
	dst->backoff_delay = src->backoff_delay;
	dst->locked = dst->has_passcode;
	dst->unlocked_since_boot = !dst->has_passcode;
	dst->bio_unlocked = false;
	dst->bio_unlock_deadline = 0;
}

static inline void
mini_aks_v2_apply_unavailable_locked(MiniAKSState *st, MiniAKSV2Runtime *rt)
{
	if (rt != NULL) {
		mini_aks_v2_runtime_zero_secrets(rt);
		rt->active = false;
		rt->dev_key_unavailable = true;
		rt->pending_v1_migration = false;
		rt->boot_checked = true;
	}
	if (st != NULL) {
		st->sys_load_failed = true;
		st->bags[0].has_passcode = true;
		st->bags[0].locked = true;
		st->bags[0].locking_pending = false;
		st->bags[0].unlocked_since_boot = false;
		st->bags[0].bio_unlocked = false;
		st->bags[0].bio_unlock_deadline = 0;
	}
}

static inline void
mini_aks_v2_sync_timers_locked(MiniAKSV2Runtime *rt, MiniAKSBag *sys_bag,
    uint64_t now_sec, bool bio_allowed)
{
	if (sys_bag == NULL) {
		return;
	}
	mini_aks_refresh_timers(sys_bag, now_sec);
	if (rt == NULL || !rt->active) {
		return;
	}
	mini_aks_v2_vault_refresh_bio(&rt->vault, now_sec);
	if (sys_bag->has_passcode && sys_bag->locked && !rt->vault.locked) {
		/* Grace-period timer expired: transition ak/aku/akpu to Retained or Cleared. */
		mini_aks_v2_vault_on_lock(&rt->vault, bio_allowed);
	}
	sys_bag->bio_unlocked = rt->vault.bio_armed;
	sys_bag->bio_unlock_deadline = rt->vault.bio_deadline;
}

static inline int32_t
mini_aks_v2_lock_device_locked(MiniAKSState *st, MiniAKSV2Runtime *rt, int32_t handle,
    bool immediate, uint64_t now_sec, bool bio_enrolled, bool *out_changed)
{
	int32_t rc = mini_aks_lock_device(st, handle, immediate, now_sec, out_changed);
	if (rc == kMiniAKSReturnSuccess && handle == 0 && rt != NULL && rt->active) {
		rt->vault.bio_enrolled = bio_enrolled;
		if (st->bags[0].locked) {
			mini_aks_v2_vault_on_lock(&rt->vault, mini_aks_can_use_biometry(st, now_sec));
		}
	}
	return rc;
}

static inline bool
mini_aks_v2_arm_bio_unlock_locked(MiniAKSState *st, MiniAKSV2Runtime *rt,
    uint64_t now_sec, uint32_t ttl_sec, bool bio_enrolled)
{
	if (rt == NULL || !rt->active) {
		return mini_aks_arm_bio_unlock(st, now_sec, ttl_sec, NULL);
	}
	MiniAKSBag *bag = &st->bags[0];
	bool allowed = mini_aks_can_use_biometry(st, now_sec);
	rt->vault.bio_enrolled = bio_enrolled;
	if (!bio_enrolled || !allowed) {
		mini_aks_v2_vault_revoke_biometry(&rt->vault);
	}
	mini_aks_v2_sync_timers_locked(rt, bag, now_sec, allowed);
	if (!bio_enrolled || !mini_aks_arm_bio_unlock(st, now_sec, ttl_sec, NULL)) {
		return false;
	}
	/* A match during grace completes the bag lock after the timer check. */
	if (!rt->vault.locked) {
		mini_aks_v2_vault_on_lock(&rt->vault, allowed);
	}
	if (mini_aks_v2_vault_on_bio_match(&rt->vault, now_sec, ttl_sec)) {
		return true;
	}
	bag->bio_unlocked = false;
	bag->bio_unlock_deadline = 0;
	return false;
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * *
 * D6 Explicit Reset (aks_v2_reset=1): Rename v2 Artifacts to *.reset Only
 * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

static inline void
mini_aks_v2_maybe_explicit_reset_offlock(MiniAKSV2Runtime *rt, const MiniAKSV2RuntimeOps *ops)
{
	if (rt == NULL || ops == NULL || rt->reset_checked) {
		return;
	}
	rt->reset_checked = true;
	if (ops->reset_boot_arg == NULL || !ops->reset_boot_arg(ops->plat_ctx)) {
		return;
	}
	if (ops->rename_if_exists == NULL) {
		return;
	}
	bool any = false;
	any |= ops->rename_if_exists(ops->plat_ctx, kMiniAKSV2MirrorAPath,
	    "/private/var/.mini-aks-bag-v2.a.reset");
	any |= ops->rename_if_exists(ops->plat_ctx, kMiniAKSV2MirrorBPath,
	    "/private/var/.mini-aks-bag-v2.b.reset");
	any |= ops->rename_if_exists(ops->plat_ctx, kMiniAKSV2ActiveMarkerPath,
	    "/private/var/.mini-aks-v2-active.reset");
	any |= ops->rename_if_exists(ops->plat_ctx, kMiniAKSV2SysBagPath,
	    "/private/var/keybags/systembag.kb.reset");
	rt->reset_performed = any;
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * *
 * Boot Replica Discovery & Unwrap (§5.5, §6.2, §6.6)
 * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

static inline void
mini_aks_v2_boot_result_zero(MiniAKSV2BootResult *res)
{
	if (res != NULL) {
		mini_aks_zero(res, sizeof(*res));
	}
}

static inline bool
mini_aks_v2_extract_hwkm_candidate(const uint8_t *blob, size_t len, bool is_mirror,
    uint8_t out_uuid[16], uint8_t out_lt[100], size_t *out_lt_len)
{
	if (blob == NULL || out_uuid == NULL || out_lt == NULL || out_lt_len == NULL) {
		return false;
	}
	const uint8_t *bag_wire = blob;
	if (is_mirror) {
		if (len != kMiniAKSV2MirrorSize ||
		    mini_aks_rd32le(blob + 0) != kMiniAKSV2MirrorMagic ||
		    mini_aks_rd32le(blob + 4) != kMiniAKSV2MirrorVersion) {
			return false;
		}
		uint8_t sha[32];
		mini_aks_sha256(blob, kMiniAKSV2MirrorShaOff, sha);
		bool ok = mini_aks_ct_eq(sha, blob + kMiniAKSV2MirrorShaOff, sizeof(sha));
		mini_aks_zero(sha, sizeof(sha));
		if (!ok) {
			return false;
		}
		bag_wire = blob + kMiniAKSV2MirrorHeaderSize;
	} else {
		if (len != kMiniAKSV2BagBlobSize ||
		    mini_aks_rd32le(blob + 0) != kMiniAKSBagMagic ||
		    mini_aks_rd32le(blob + 4) != kMiniAKSV2BagVersion ||
		    mini_aks_rd32le(blob + 8) != kMiniAKSV2BagBlobSize) {
			return false;
		}
		uint8_t sha[32];
		mini_aks_sha256(blob, 584u, sha);
		bool ok = mini_aks_ct_eq(sha, blob + 584u, sizeof(sha));
		mini_aks_zero(sha, sizeof(sha));
		if (!ok) {
			return false;
		}
	}
	uint32_t dev_type = mini_aks_rd32le(bag_wire + 80);
	uint32_t dev_len = mini_aks_rd32le(bag_wire + 84);
	if (dev_type != kMiniAKSV2DevKeyHwkmV2 || dev_len == 0 || dev_len > 100u) {
		return false;
	}
	memcpy(out_uuid, bag_wire + 24, 16u);
	memcpy(out_lt, bag_wire + 88, dev_len);
	*out_lt_len = dev_len;
	return true;
}

static inline void
mini_aks_v2_boot_discover_offlock(MiniAKSV2Runtime *rt, const MiniAKSV2RuntimeOps *ops,
    const uint8_t *sysbag, size_t sysbag_len, MiniAKSV2BootResult *res)
{
	mini_aks_v2_boot_result_zero(res);
	if (rt == NULL || ops == NULL || ops->storage.read_file == NULL ||
	    ops->storage.file_exists == NULL) {
		res->action = kMiniAKSV2SelectUseV1OrMigrate;
		return;
	}

	mini_aks_v2_maybe_explicit_reset_offlock(rt, ops);

	MiniAKSV2IoScratch *sc = &rt->io_scratch;
	mini_aks_v2_scratch_zero(sc);

	size_t len_a = 0, len_b = 0;
	bool has_a = ops->storage.read_file(ops->storage.ctx, kMiniAKSV2MirrorAPath,
	    sc->buf_a, sizeof(sc->buf_a), &len_a);
	bool has_b = ops->storage.read_file(ops->storage.ctx, kMiniAKSV2MirrorBPath,
	    sc->buf_b, sizeof(sc->buf_b), &len_b);
	bool marker_present = ops->storage.file_exists(ops->storage.ctx, kMiniAKSV2ActiveMarkerPath);

	MiniAKSV2ReplicaInputs in = {
		.mirror_a = has_a ? sc->buf_a : NULL,
		.mirror_a_len = has_a ? len_a : 0u,
		.mirror_b = has_b ? sc->buf_b : NULL,
		.mirror_b_len = has_b ? len_b : 0u,
		.sysbag = sysbag,
		.sysbag_len = sysbag_len,
		.active_marker_present = marker_present,
	};

	/* Try deriving device keys from any SHA-256-intact v2 candidate (prefer highest seq/gen). */
	const uint8_t *cands[3] = { in.mirror_a, in.mirror_b, in.sysbag };
	size_t cand_lens[3] = { in.mirror_a_len, in.mirror_b_len, in.sysbag_len };
	bool cand_mirror[3] = { true, true, false };

	bool found_v2 = false;
	for (int i = 0; i < 3 && ops->hwkm.prepare_and_derive != NULL; i++) {
		uint8_t cand_uuid[16];
		size_t lt_len = 0;
		if (!mini_aks_v2_extract_hwkm_candidate(cands[i], cand_lens[i], cand_mirror[i],
		    cand_uuid, sc->lt_blob, &lt_len)) {
			continue;
		}
		if (!ops->hwkm.prepare_and_derive(ops->hwkm.ctx, sc->lt_blob, lt_len, sc->sw1) ||
		    mini_aks_v2_is_all_zero(sc->sw1, sizeof(sc->sw1))) {
			continue;
		}
		bool dk_ok = mini_aks_v2_derive_device_keys(sc->sw1, cand_uuid,
		    sc->k_dev, sc->k_mac, sc->kek_d);
		mini_aks_zero(sc->sw1, sizeof(sc->sw1));
		if (!dk_ok) {
			continue;
		}
		mini_aks_v2_select_replica_with_scratch(&in, sc->k_mac, &sc->sel,
		    &sc->rec_a, &sc->rec_b, &sc->bag_tmp);
		if (sc->sel.action == kMiniAKSV2SelectUseV2) {
			found_v2 = true;
			break;
		}
	}

	if (!found_v2) {
		mini_aks_v2_select_replica_with_scratch(&in, NULL, &sc->sel,
		    &sc->rec_a, &sc->rec_b, &sc->bag_tmp);
		res->action = sc->sel.action;
		mini_aks_v2_scratch_zero(sc);
		return;
	}

	/* Verify device-accessible class keys unwrap cleanly under KEK_D. */
	uint32_t dmask = 0;
	bool href = false;
	if (!mini_aks_v2_unwrap_device_classes(&ops->aes, &sc->sel.bag, sc->kek_d,
	    sc->class_keys, &dmask, sc->ver_ref, &href)) {
		res->action = kMiniAKSV2SelectDeviceKeyUnavailable;
		mini_aks_v2_scratch_zero(sc);
		return;
	}

	/* Self-repair missing/stale mirror(s) and active marker off-lock (§5.5, §6.2). */
	uint64_t seq = sc->sel.highest_seq;
	if ((sc->sel.needs_mirror_a_repair || sc->sel.needs_mirror_b_repair) &&
	    mini_aks_v2_encode_bag(&sc->sel.bag, sc->k_mac, sc->v2_wire)) {
		if (sc->sel.needs_mirror_a_repair) {
			if (mini_aks_v2_write_mirror_atomic(&ops->storage, kMiniAKSV2TmpPath,
			    kMiniAKSV2MirrorAPath, seq + 1u, sc->sel.failed_attempts,
			    sc->v2_wire, sc->k_mac)) {
				seq++;
			}
		}
		if (sc->sel.needs_mirror_b_repair) {
			if (mini_aks_v2_write_mirror_atomic(&ops->storage, kMiniAKSV2TmpPath,
			    kMiniAKSV2MirrorBPath, seq + 1u, sc->sel.failed_attempts,
			    sc->v2_wire, sc->k_mac)) {
				seq++;
			}
		}
	}
	if (sc->sel.needs_marker_write && ops->storage.write_tmp_sync != NULL &&
	    ops->storage.rename_dir_sync != NULL) {
		static const uint8_t marker_body[4] = { 'A', 'K', 'S', '2' };
		if (ops->storage.write_tmp_sync(ops->storage.ctx, kMiniAKSV2TmpPath,
		    marker_body, sizeof(marker_body))) {
			(void)ops->storage.rename_dir_sync(ops->storage.ctx, kMiniAKSV2TmpPath,
			    kMiniAKSV2ActiveMarkerPath);
		}
	}

	res->action = kMiniAKSV2SelectUseV2;
	res->bag = sc->sel.bag;
	res->mirror_seq = seq;
	res->failed_attempts = sc->sel.failed_attempts;
	memcpy(res->k_dev, sc->k_dev, 32u);
	memcpy(res->k_mac, sc->k_mac, 32u);
	memcpy(res->kek_d, sc->kek_d, 32u);
	memcpy(res->class_keys, sc->class_keys, sizeof(res->class_keys));
	res->loaded_mask = dmask;
	res->has_ref_root = href;
	if (href) {
		memcpy(res->ref_root, sc->ver_ref, 32u);
	}
	mini_aks_v2_scratch_zero(sc);
}

static inline void
mini_aks_v2_install_boot_result_locked(MiniAKSV2Runtime *rt, const MiniAKSV2BootResult *res,
    bool bio_enrolled)
{
	if (rt == NULL || res == NULL || res->action != kMiniAKSV2SelectUseV2) {
		return;
	}
	bool has_passcode = (res->bag.flags & kMiniAKSV2FlagHasPasscode) != 0;
	rt->boot_checked = true;
	rt->active = true;
	rt->dev_key_unavailable = false;
	rt->pending_v1_migration = false;
	rt->migr_err = kMiniAKSV2MigrErrNone;
	rt->bag = res->bag;
	rt->mirror_seq = res->mirror_seq;
	memcpy(rt->k_dev, res->k_dev, 32u);
	memcpy(rt->k_mac, res->k_mac, 32u);
	memcpy(rt->kek_d, res->kek_d, 32u);

	mini_aks_v2_vault_init_boot(&rt->vault, has_passcode, bio_enrolled,
	    res->class_keys[mini_aks_v2_class_index(8u)],
	    res->class_keys[mini_aks_v2_class_index(11u)]);
	rt->vault.has_akpu = (res->bag.flags & kMiniAKSV2FlagHasAkpu) != 0;
	if (!has_passcode) {
		/* No-passcode v2: all 6 device-wrapped classes (6..11) are immediately available. */
		mini_aks_v2_vault_on_passcode_unlock(&rt->vault, res->class_keys, false,
		    res->has_ref_root, res->has_ref_root ? res->ref_root : NULL);
	}
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * *
 * First Migration Off-Lock (§6.2: no-passcode at load/set_system; passcode at first unlock)
 * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

static inline bool
mini_aks_v2_run_first_migration_offlock(MiniAKSV2Runtime *rt, const MiniAKSV2RuntimeOps *ops,
    const uint8_t bag_uuid[16], bool has_passcode,
    const uint8_t *passcode, size_t passcode_len,
    uint32_t max_unlock_attempts, uint32_t grace_period, uint32_t backoff_delay,
    MiniAKSV2BootResult *res)
{
	mini_aks_v2_boot_result_zero(res);
	if (rt == NULL || ops == NULL || bag_uuid == NULL) {
		return false;
	}
	uint32_t iters = mini_aks_v2_calibrate_iterations_offlock(rt, ops);

	/* Preserve existing /private/var/.mini-aks-ref-v1 if present; else mint fresh ref_root. */
	uint8_t ref_root[32];
	memset(ref_root, 0, sizeof(ref_root));
	bool has_ref = false;
	if (ops->read_ref_key != NULL && ops->read_ref_key(ops->plat_ctx, ref_root) &&
	    !mini_aks_v2_is_all_zero(ref_root, sizeof(ref_root))) {
		has_ref = true;
	} else if (ops->rng.fill_random != NULL) {
		ops->rng.fill_random(ops->rng_ctx, ref_root, sizeof(ref_root));
		has_ref = !mini_aks_v2_is_all_zero(ref_root, sizeof(ref_root));
	}

	uint64_t seq = 0;
	bool ok = mini_aks_v2_migrate_first_with_scratch(&rt->io_scratch,
	    &ops->storage, &ops->hwkm, &ops->aes, &ops->rng, ops->rng_ctx,
	    bag_uuid, has_passcode, passcode, passcode_len, iters,
	    has_ref, has_ref ? ref_root : NULL,
	    max_unlock_attempts ? max_unlock_attempts : 10u, grace_period, backoff_delay,
	    kMiniAKSV2MirrorAPath, kMiniAKSV2MirrorBPath, kMiniAKSV2ActiveMarkerPath,
	    kMiniAKSV2TmpPath,
	    &res->bag, &seq, res->k_dev, res->k_mac, res->kek_d, res->class_keys);

	if (ok) {
		res->action = kMiniAKSV2SelectUseV2;
		res->mirror_seq = seq;
		res->failed_attempts = 0u;
		res->has_ref_root = has_ref;
		if (has_ref) {
			memcpy(res->ref_root, ref_root, 32u);
		}
	} else {
		mini_aks_v2_boot_result_zero(res);
	}
	mini_aks_zero(ref_root, sizeof(ref_root));
	return ok;
}

static inline void
mini_aks_v2_install_migration_result_locked(MiniAKSV2Runtime *rt, MiniAKSBag *target_bag,
    const MiniAKSV2BootResult *res, bool bio_enrolled)
{
	if (rt == NULL || res == NULL || res->action != kMiniAKSV2SelectUseV2) {
		return;
	}
	bool has_passcode = (res->bag.flags & kMiniAKSV2FlagHasPasscode) != 0;
	bool has_akpu = (res->bag.flags & kMiniAKSV2FlagHasAkpu) != 0;
	rt->boot_checked = true;
	rt->active = true;
	rt->dev_key_unavailable = false;
	rt->pending_v1_migration = false;
	rt->migr_err = kMiniAKSV2MigrErrNone;
	rt->bag = res->bag;
	rt->mirror_seq = res->mirror_seq;
	memcpy(rt->k_dev, res->k_dev, 32u);
	memcpy(rt->k_mac, res->k_mac, 32u);
	memcpy(rt->kek_d, res->kek_d, 32u);

	mini_aks_v2_vault_init_boot(&rt->vault, has_passcode, bio_enrolled,
	    res->class_keys[mini_aks_v2_class_index(8u)],
	    res->class_keys[mini_aks_v2_class_index(11u)]);
	/* Both no-passcode and just-unlocked passcode migration end in unlocked state. */
	mini_aks_v2_vault_on_passcode_unlock(&rt->vault, res->class_keys, has_akpu,
	    res->has_ref_root, res->has_ref_root ? res->ref_root : NULL);

	if (target_bag != NULL) {
		target_bag->has_passcode = has_passcode;
		target_bag->generation = (uint32_t)res->bag.generation;
		target_bag->iterations = res->bag.iterations;
		target_bag->locked = false;
		target_bag->locking_pending = false;
		target_bag->unlocked_since_boot = true;
		target_bag->failed_attempts = 0;
		target_bag->backoff_until = 0;
	}
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * *
 * Passcode Verify & Unlock (§2.2, §5.5 Pre-Verify Counter, §7 Touch ID)
 * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

static inline void
mini_aks_v2_verify_work_zero(MiniAKSV2VerifyWork *w)
{
	if (w != NULL) {
		mini_aks_zero(w, sizeof(*w));
	}
}

/*
 * Fast-path under gAKSLock: handles dev_key_unavailable, no-passcode, backoff,
 * and Touch ID sls=7 nil-passcode consumption without VFS or PBKDF2.
 * Sets *out_done = true if finished; otherwise snapshots work for off-lock run.
 */
static inline void
mini_aks_v2_begin_verify_locked(MiniAKSState *st, MiniAKSV2Runtime *rt,
    uint64_t now_sec, bool do_unlock, size_t secret_len,
    MiniAKSV2VerifyWork *work, bool *out_done, int32_t *out_rc, bool *out_changed)
{
	mini_aks_v2_verify_work_zero(work);
	*out_done = true;
	*out_rc = kMiniAKSReturnNotFound;
	if (out_changed != NULL) {
		*out_changed = false;
	}
	if (st == NULL || rt == NULL || rt->dev_key_unavailable || !rt->active) {
		return;
	}
	MiniAKSBag *bag = &st->bags[0];
	mini_aks_v2_sync_timers_locked(rt, bag, now_sec, mini_aks_can_use_biometry(st, now_sec));

	if (!bag->has_passcode) {
		if (do_unlock) {
			bag->bio_unlocked = false;
			bag->bio_unlock_deadline = 0;
			bag->locked = false;
			bag->locking_pending = false;
			bag->unlocked_since_boot = true;
			*out_rc = kMiniAKSReturnSuccess;
		} else {
			*out_rc = (secret_len == 0) ? kMiniAKSReturnSuccess : kMiniAKSReturnBadPassword;
		}
		return;
	}
	if (mini_aks_backoff_remaining(bag, now_sec) > 0) {
		*out_rc = kMiniAKSReturnBusy;
		return;
	}
	if (do_unlock && secret_len == 0 && mini_aks_v2_vault_consume_bio_unlock(&rt->vault, now_sec)) {
		bag->bio_unlocked = false;
		bag->bio_unlock_deadline = 0;
		bag->locked = false;
		bag->locking_pending = false;
		bag->lock_deadline = 0;
		bag->unlocked_since_boot = true;
		bag->failed_attempts = 0;
		bag->backoff_until = 0;
		if (out_changed != NULL) {
			*out_changed = true;
		}
		*out_rc = kMiniAKSReturnSuccess;
		return;
	}
	if (secret_len == 0 || secret_len > kMiniAKSMaxSecretLen) {
		/* Empty/oversize secret on passcode-protected bag still counts as failed attempt?
		 * Per existing MiniAKS: empty secret without bio_armed fails immediately if > max,
		 * or goes through verify for empty secret to preserve attempt counting. */
		if (secret_len > kMiniAKSMaxSecretLen) {
			*out_rc = kMiniAKSReturnBadArgument;
			return;
		}
	}

	work->bag = rt->bag;
	memcpy(work->k_dev, rt->k_dev, 32u);
	memcpy(work->k_mac, rt->k_mac, 32u);
	work->mirror_seq = rt->mirror_seq;
	work->next_failed = bag->failed_attempts + 1u;
	work->expected_generation = rt->bag.generation;
	*out_done = false;
	*out_rc = kMiniAKSReturnSuccess;
}

/*
 * Off-lock (under gAKSV2IoLock):
 * 1. Persist (failed_attempts + 1) to the older-seq mirror BEFORE PBKDF2 (§5.5).
 *    Fails closed if mirror write fails!
 * 2. Run PBKDF2-HMAC-SHA256 + HKDF(K_dev) -> KEK_P, attempt RFC 3394 unwrap.
 * 3. On match, persist failed_attempts = 0 to the older-seq mirror.
 */
static inline void
mini_aks_v2_run_verify_offlock(const MiniAKSV2RuntimeOps *ops, MiniAKSV2VerifyWork *work,
    const uint8_t *secret, size_t secret_len)
{
	if (ops == NULL || work == NULL) {
		return;
	}
	/* Step 1: Pre-verify durable failed_attempts + 1 write (§5.5). */
	work->persist_ok = mini_aks_v2_persist_attempt_to_older_mirror(
	    &ops->storage, kMiniAKSV2MirrorAPath, kMiniAKSV2MirrorBPath, kMiniAKSV2TmpPath,
	    &work->mirror_seq, work->next_failed, &work->bag, work->k_mac);
	if (!work->persist_ok) {
		work->matched = false;
		return;
	}
	if (secret == NULL || secret_len == 0 || !mini_aks_v2_iters_valid(work->bag.iterations)) {
		work->matched = false;
		return;
	}

	/* Step 2: Off-lock PBKDF2 + RFC 3394 unwrap (zero stored verifier). */
	uint8_t kek_p[32];
	uint32_t pmask = 0;
	bool ok = mini_aks_v2_derive_passcode_kek(secret, secret_len, work->bag.salt,
	    work->bag.iterations, work->k_dev, kek_p) &&
	    mini_aks_v2_unwrap_passcode_classes(&ops->aes, &work->bag, kek_p,
	        work->class_keys, &pmask, work->ref_root, &work->has_ref_root);
	mini_aks_zero(kek_p, sizeof(kek_p));

	if (ok) {
		work->matched = true;
		work->has_akpu = (work->bag.flags & kMiniAKSV2FlagHasAkpu) != 0;
		/* Step 3: Reset persisted failed_attempts to 0 on match. */
		(void)mini_aks_v2_persist_attempt_to_older_mirror(
		    &ops->storage, kMiniAKSV2MirrorAPath, kMiniAKSV2MirrorBPath, kMiniAKSV2TmpPath,
		    &work->mirror_seq, 0u, &work->bag, work->k_mac);
	} else {
		work->matched = false;
		mini_aks_zero(work->class_keys, sizeof(work->class_keys));
		mini_aks_zero(work->ref_root, sizeof(work->ref_root));
	}
}

static inline int32_t
mini_aks_v2_finish_verify_locked(MiniAKSState *st, MiniAKSV2Runtime *rt,
    uint64_t now_sec, const MiniAKSV2VerifyWork *work, bool do_unlock, bool *out_changed)
{
	if (out_changed != NULL) {
		*out_changed = false;
	}
	if (st == NULL || rt == NULL || work == NULL || !rt->active || rt->dev_key_unavailable) {
		return kMiniAKSReturnNotFound;
	}
	if (!work->persist_ok) {
		/* §5.5 fail-closed: mirror write failed before verify -> refuse attempt. */
		return kMiniAKSReturnBusy;
	}
	MiniAKSBag *bag = &st->bags[0];
	mini_aks_v2_sync_timers_locked(rt, bag, now_sec, mini_aks_can_use_biometry(st, now_sec));
	if (work->mirror_seq > rt->mirror_seq) {
		rt->mirror_seq = work->mirror_seq;
	}
	if (rt->bag.generation != work->expected_generation) {
		return kMiniAKSReturnBusy;
	}
	if (work->matched) {
		bool was_locked = bag->locked || bag->locking_pending || !bag->unlocked_since_boot || bag->bio_unlocked;
		bag->failed_attempts = 0;
		bag->backoff_until = 0;
		if (do_unlock) {
			uint8_t full_keys[kMiniAKSV2ClassCount][32];
			memcpy(full_keys, work->class_keys, sizeof(full_keys));
			/* Preserve device-only dk (8) & dku (11) from vault. */
			memcpy(full_keys[mini_aks_v2_class_index(8u)],
			    rt->vault.class_keys[mini_aks_v2_class_index(8u)], 32u);
			memcpy(full_keys[mini_aks_v2_class_index(11u)],
			    rt->vault.class_keys[mini_aks_v2_class_index(11u)], 32u);
			mini_aks_v2_vault_on_passcode_unlock(&rt->vault, full_keys,
			    work->has_akpu, work->has_ref_root,
			    work->has_ref_root ? work->ref_root : NULL);
			mini_aks_zero(full_keys, sizeof(full_keys));

			bag->bio_unlocked = false;
			bag->bio_unlock_deadline = 0;
			bag->locked = false;
			bag->locking_pending = false;
			bag->lock_deadline = 0;
			bag->unlocked_since_boot = true;
			if (out_changed != NULL) {
				*out_changed = was_locked;
			}
		}
		return kMiniAKSReturnSuccess;
	}

	bag->bio_unlocked = false;
	bag->bio_unlock_deadline = 0;
	bag->failed_attempts = work->next_failed;
	uint32_t wait_sec = mini_aks_backoff_for_attempts(bag, bag->failed_attempts);
	if (wait_sec > 0) {
		bag->backoff_until = now_sec + wait_sec;
	}
	if (bag->locked && !mini_aks_can_use_biometry(st, now_sec)) {
		mini_aks_v2_vault_revoke_biometry(&rt->vault);
	}
	return kMiniAKSReturnBadPassword;
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * *
 * Passcode Change: Preserve 6 Classes, Create/Keep/Destroy akpu (§6.1, §6.3)
 * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

static inline void
mini_aks_v2_change_work_zero(MiniAKSV2ChangeWork *w)
{
	if (w != NULL) {
		mini_aks_zero(w, sizeof(*w));
	}
}

static inline int32_t
mini_aks_v2_begin_change_locked(MiniAKSState *st, MiniAKSV2Runtime *rt,
    uint64_t now_sec, MiniAKSV2ChangeWork *work)
{
	mini_aks_v2_change_work_zero(work);
	if (st == NULL || rt == NULL || !rt->active || rt->dev_key_unavailable) {
		return kMiniAKSReturnNotFound;
	}
	MiniAKSBag *bag = &st->bags[0];
	mini_aks_v2_sync_timers_locked(rt, bag, now_sec, mini_aks_can_use_biometry(st, now_sec));
	if (bag->has_passcode && mini_aks_backoff_remaining(bag, now_sec) > 0) {
		return kMiniAKSReturnBusy;
	}
	work->cur_bag = rt->bag;
	memcpy(work->k_dev, rt->k_dev, 32u);
	memcpy(work->k_mac, rt->k_mac, 32u);
	memcpy(work->kek_d, rt->kek_d, 32u);
	work->mirror_seq = rt->mirror_seq;
	work->next_failed = bag->failed_attempts + 1u;
	work->expected_generation = rt->bag.generation;
	work->had_passcode = bag->has_passcode;
	/* Always snapshot device-only keys (dk, dku); for no-passcode also all 6 keys + ref_root. */
	memcpy(work->class_keys, rt->vault.class_keys, sizeof(work->class_keys));
	work->has_ref_root = rt->vault.has_ref_root;
	if (rt->vault.has_ref_root) {
		memcpy(work->ref_root, rt->vault.ref_root, 32u);
	}
	return kMiniAKSReturnSuccess;
}

static inline void
mini_aks_v2_run_change_offlock(MiniAKSV2Runtime *rt, const MiniAKSV2RuntimeOps *ops,
    MiniAKSV2ChangeWork *work,
    const uint8_t *old_secret, size_t old_len,
    const uint8_t *new_secret, size_t new_len)
{
	if (rt == NULL || ops == NULL || work == NULL) {
		return;
	}

	/* 1. Verify old secret (with pre-verify durable failed_attempts if passcode set). */
	if (work->had_passcode) {
		work->persist_ok = mini_aks_v2_persist_attempt_to_older_mirror(
		    &ops->storage, kMiniAKSV2MirrorAPath, kMiniAKSV2MirrorBPath, kMiniAKSV2TmpPath,
		    &work->mirror_seq, work->next_failed, &work->cur_bag, work->k_mac);
		if (!work->persist_ok) {
			return;
		}
		if (old_secret == NULL || old_len == 0 || !mini_aks_v2_iters_valid(work->cur_bag.iterations)) {
			work->old_matched = false;
			return;
		}
		uint8_t old_kek_p[32];
		uint32_t pmask = 0;
		bool has_ref = false;
		bool ok = mini_aks_v2_derive_passcode_kek(old_secret, old_len, work->cur_bag.salt,
		    work->cur_bag.iterations, work->k_dev, old_kek_p) &&
		    mini_aks_v2_unwrap_passcode_classes(&ops->aes, &work->cur_bag, old_kek_p,
		        work->class_keys, &pmask, work->ref_root, &has_ref);
		mini_aks_zero(old_kek_p, sizeof(old_kek_p));
		if (!ok) {
			work->old_matched = false;
			return;
		}
		work->old_matched = true;
		work->has_ref_root = has_ref;
		(void)mini_aks_v2_persist_attempt_to_older_mirror(
		    &ops->storage, kMiniAKSV2MirrorAPath, kMiniAKSV2MirrorBPath, kMiniAKSV2TmpPath,
		    &work->mirror_seq, 0u, &work->cur_bag, work->k_mac);
	} else {
		work->persist_ok = true;
		work->old_matched = (old_len == 0);
		if (!work->old_matched) {
			return;
		}
	}

	/* 2. Compose new v2 bag preserving classes 6..11 + ref_root; handle akpu per D3. */
	bool new_has_pass = (new_secret != NULL && new_len > 0);
	uint32_t iters = mini_aks_v2_calibrate_iterations_offlock(rt, ops);

	work->new_bag = work->cur_bag;
	work->new_bag.generation = work->cur_bag.generation + 1u;
	work->new_bag.iterations = iters;
	work->new_bag.flags = new_has_pass ? kMiniAKSV2FlagHasPasscode : 0u;
	ops->rng.fill_random(ops->rng_ctx, work->new_bag.salt, sizeof(work->new_bag.salt));
	if (mini_aks_v2_is_all_zero(work->new_bag.salt, sizeof(work->new_bag.salt))) {
		work->new_ok = false;
		return;
	}

	if (new_has_pass) {
		if (!work->had_passcode || (work->cur_bag.flags & kMiniAKSV2FlagHasAkpu) == 0) {
			/* Setting passcode from none: mint fresh random class 12 (akpu). */
			ops->rng.fill_random(ops->rng_ctx,
			    work->class_keys[kMiniAKSV2ClassIdxAkpu], 32u);
			if (mini_aks_v2_is_all_zero(work->class_keys[kMiniAKSV2ClassIdxAkpu], 32u)) {
				work->new_ok = false;
				return;
			}
		}
		work->new_has_akpu = true;
		uint8_t new_kek_p[32];
		bool ok = mini_aks_v2_derive_passcode_kek(new_secret, new_len, work->new_bag.salt,
		    iters, work->k_dev, new_kek_p) &&
		    mini_aks_v2_wrap_bag_keys(&ops->aes, &work->new_bag, work->kek_d, new_kek_p,
		        work->class_keys, work->has_ref_root,
		        work->has_ref_root ? work->ref_root : NULL);
		mini_aks_zero(new_kek_p, sizeof(new_kek_p));
		work->new_ok = ok;
	} else {
		/* Removing passcode (D3): destroy akpu permanently, wrap 6..11 under KEK_D. */
		mini_aks_zero(work->class_keys[kMiniAKSV2ClassIdxAkpu], 32u);
		work->new_has_akpu = false;
		work->new_ok = mini_aks_v2_wrap_bag_keys(&ops->aes, &work->new_bag, work->kek_d, NULL,
		    work->class_keys, work->has_ref_root,
		    work->has_ref_root ? work->ref_root : NULL);
	}
}

static inline int32_t
mini_aks_v2_stage_change_locked(MiniAKSState *st, MiniAKSV2Runtime *rt,
    uint64_t now_sec, const MiniAKSV2ChangeWork *work, int32_t *out_temp_handle)
{
	if (st == NULL || rt == NULL || work == NULL || out_temp_handle == NULL || !rt->active) {
		return kMiniAKSReturnNotFound;
	}
	if (!work->persist_ok) {
		return kMiniAKSReturnBusy;
	}
	MiniAKSBag *cur = &st->bags[0];
	mini_aks_v2_sync_timers_locked(rt, cur, now_sec, mini_aks_can_use_biometry(st, now_sec));
	if (work->mirror_seq > rt->mirror_seq) {
		rt->mirror_seq = work->mirror_seq;
	}
	if (rt->bag.generation != work->expected_generation) {
		return kMiniAKSReturnBusy;
	}
	if (!work->old_matched) {
		cur->bio_unlocked = false;
		cur->bio_unlock_deadline = 0;
		if (cur->has_passcode) {
			cur->failed_attempts = work->next_failed;
			uint32_t wait_sec = mini_aks_backoff_for_attempts(cur, cur->failed_attempts);
			if (wait_sec > 0) {
				cur->backoff_until = now_sec + wait_sec;
			}
		}
		return kMiniAKSReturnBadPassword;
	}
	cur->failed_attempts = 0;
	cur->backoff_until = 0;
	if (!work->new_ok) {
		return kMiniAKSReturnError;
	}

	int32_t slot = mini_aks_alloc_slot(st);
	if (slot < 0) {
		return kMiniAKSReturnNoSpace;
	}
	mini_aks_v2_populate_bag_from_blob(&st->bags[slot], &work->new_bag, 0u, false);
	st->bags[slot].locked = false;
	st->bags[slot].unlocked_since_boot = true;

	MiniAKSV2TempSlot *ts = &rt->temp_slots[slot];
	mini_aks_v2_temp_slot_zero(ts);
	ts->valid = true;
	ts->has_akpu = work->new_has_akpu;
	ts->has_ref_root = work->has_ref_root;
	ts->bag = work->new_bag;
	memcpy(ts->class_keys, work->class_keys, sizeof(ts->class_keys));
	if (work->has_ref_root) {
		memcpy(ts->ref_root, work->ref_root, 32u);
	}
	/* §7: passcode change revokes any armed biometry. */
	mini_aks_v2_vault_revoke_biometry(&rt->vault);
	cur->bio_unlocked = false;
	cur->bio_unlock_deadline = 0;

	*out_temp_handle = slot;
	return kMiniAKSReturnSuccess;
}

static inline int32_t
mini_aks_v2_save_bag_locked(const MiniAKSV2Runtime *rt, int32_t handle, bool is_keybagd,
    MiniAKSV2TempSlot *ts_mark, uint8_t out_buf[kMiniAKSV2BagBlobSize], size_t *io_len)
{
	if (rt == NULL || !rt->active || out_buf == NULL || io_len == NULL) {
		return kMiniAKSReturnNotFound;
	}
	if (*io_len < kMiniAKSV2BagBlobSize) {
		return kMiniAKSReturnNoSpace;
	}
	const MiniAKSV2BagBlob *src = NULL;
	if (handle == 0) {
		src = &rt->bag;
	} else if (handle > 0 && handle < kMiniAKSMaxBags && rt->temp_slots[handle].valid) {
		/* §6.3: temporary passcode-change keybag MUST only be retrievable by keybagd. */
		if (!is_keybagd) {
			return kMiniAKSReturnNoPermission;
		}
		src = &rt->temp_slots[handle].bag;
		if (ts_mark != NULL) {
			ts_mark->saved_by_keybagd = true;
		}
	} else {
		return kMiniAKSReturnNotFound;
	}
	if (!mini_aks_v2_encode_bag(src, rt->k_mac, out_buf)) {
		return kMiniAKSReturnBadArgument;
	}
	*io_len = kMiniAKSV2BagBlobSize;
	return kMiniAKSReturnSuccess;
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * *
 * Wrap (0x0a) & Unwrap (0x0b) Helpers (§5.3, §5.6)
 * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

static inline int32_t
mini_aks_v2_get_key_for_op_locked(MiniAKSState *st, MiniAKSV2Runtime *rt,
    uint64_t now_sec, uint32_t raw_class, uint8_t out_key[32])
{
	if (st == NULL || rt == NULL) {
		return kMiniAKSReturnNotFound;
	}
	if (rt->dev_key_unavailable) {
		return kMiniAKSReturnNotFound; /* 0xE00002F0 */
	}
	mini_aks_v2_sync_timers_locked(rt, &st->bags[0], now_sec, mini_aks_can_use_biometry(st, now_sec));
	const uint8_t *kp = NULL;
	int32_t rc = mini_aks_v2_vault_get_class_key(&rt->vault, raw_class, &kp);
	if (rc == kMiniAKSReturnSuccess && out_key != NULL && kp != NULL) {
		memcpy(out_key, kp, 32u);
	}
	return rc;
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * *
 * Non-Secret Status Formatter (kern.annibale.aks_v2_status)
 * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

static inline size_t
mini_aks_v2_format_status(const MiniAKSV2Runtime *rt, const MiniAKSState *st,
    char *buf, size_t cap)
{
	if (buf == NULL || cap == 0) {
		return 0;
	}
	if (rt == NULL) {
		int n = snprintf(buf, cap, "active=0 unavail=0");
		return n > 0 ? ((size_t)n >= cap ? cap - 1u : (size_t)n) : 0u;
	}
	uint32_t fa = (st != NULL) ? st->bags[0].failed_attempts : 0u;
	int n = snprintf(buf, cap,
	    "active=%u unavail=%u pending=%u reset=%u migr_err=%d "
	    "gen=%llu seq=%llu iter=%u has_pin=%u has_akpu=%u has_ref=%u "
	    "ak_st=%u ck=%u dk=%u bio_arm=%u fa=%u",
	    rt->active ? 1u : 0u,
	    rt->dev_key_unavailable ? 1u : 0u,
	    rt->pending_v1_migration ? 1u : 0u,
	    rt->reset_performed ? 1u : 0u,
	    (int)rt->migr_err,
	    (unsigned long long)rt->bag.generation,
	    (unsigned long long)rt->mirror_seq,
	    (unsigned)rt->bag.iterations,
	    rt->vault.has_passcode ? 1u : 0u,
	    rt->vault.has_akpu ? 1u : 0u,
	    rt->vault.has_ref_root ? 1u : 0u,
	    (unsigned)rt->vault.ak_state,
	    rt->vault.ck_loaded ? 1u : 0u,
	    rt->vault.dk_loaded ? 1u : 0u,
	    rt->vault.bio_armed ? 1u : 0u,
	    (unsigned)fa);
	if (n < 0) {
		return 0u;
	}
	return (size_t)n >= cap ? cap - 1u : (size_t)n;
}

#endif /* _IOKIT_MINIAKSV2RUNTIME_H */
