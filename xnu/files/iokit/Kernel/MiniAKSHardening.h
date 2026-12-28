/*
 * MiniAKSHardening.h: S23 Stage 1 & Stage 2 non-destructive MiniAppleKeyStore
 * hardening helpers (off-lock PBKDF2 verification/derivation, ACM attempt
 * accounting, and read-only HKSB v2 / HKw2 decoder path).
 *
 * Pure C++ header free of IOKit locks so host ASan+UBSan tests exercise the
 * exact kernel state machine with lock-depth invariants.
 *
 * Strict Stage 1/2 invariant: ZERO live v2 writes. kAKSWrapKey continues to
 * emit v1 'HKwr' and kAKSSaveBag continues to emit v1 'HKSB' blobs.
 */
#ifndef _IOKIT_MINIAKSHARDENING_H
#define _IOKIT_MINIAKSHARDENING_H

#include "MiniAKSV2Crypto.h"

struct MiniAKSPbkdf2Work {
	bool     valid;
	bool     has_passcode;
	uint32_t generation;
	uint32_t iterations;
	uint8_t  salt[16];
	uint8_t  verifier[32];
};

struct MiniAKSPrecomputedSecret {
	bool     has_passcode;
	uint32_t iterations;
	uint8_t  salt[16];
	uint8_t  verifier[32];
};

struct MiniAKSV2ReadState {
	bool             active;
	MiniAKSV2BagBlob bag;
	uint32_t         loaded_class_mask;
	uint8_t          class_keys[kMiniAKSV2ClassCount][32];
	bool             has_ref_root;
	uint8_t          ref_root[32];
};

static inline void
mini_aks_pbkdf2_work_clear(MiniAKSPbkdf2Work *w)
{
	if (w != NULL) {
		mini_aks_zero(w, sizeof(*w));
	}
}

static inline void
mini_aks_precomputed_clear(MiniAKSPrecomputedSecret *p)
{
	if (p != NULL) {
		mini_aks_zero(p, sizeof(*p));
	}
}

static inline void
mini_aks_v2_read_state_clear(MiniAKSV2ReadState *v2)
{
	if (v2 != NULL) {
		mini_aks_zero(v2, sizeof(*v2));
	}
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * *
 * Off-Lock PBKDF2 Verification & Precomputation (§4.7 #5, #7)
 * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

static inline void
mini_aks_precompute_secret_unlocked(const uint8_t *secret, size_t len, uint32_t salt_gen_hint,
    const MiniAKSCallbacks *cb, void *cb_ctx, MiniAKSPrecomputedSecret *out)
{
	mini_aks_precomputed_clear(out);
	if (secret == NULL || len == 0) {
		return;
	}
	if (cb != NULL && cb->fill_random != NULL) {
		cb->fill_random(cb_ctx, out->salt, sizeof(out->salt));
	} else {
		for (size_t i = 0; i < sizeof(out->salt); i++) {
			out->salt[i] = (uint8_t)(0xA5u ^ (uint8_t)(salt_gen_hint * 17u + i * 13u));
		}
	}
	out->iterations = kMiniAKSPbkdf2Iters;
	mini_aks_pbkdf2_sha256(secret, len, out->salt, sizeof(out->salt), out->iterations, out->verifier);
	out->has_passcode = true;
}

static inline int32_t
mini_aks_create_bag_precomputed_locked(MiniAKSState *st, const MiniAKSPrecomputedSecret *pre,
    const MiniAKSCallbacks *cb, void *cb_ctx, int32_t *out_handle)
{
	if (st == NULL || pre == NULL || out_handle == NULL) {
		return kMiniAKSReturnBadArgument;
	}
	int32_t slot = mini_aks_alloc_slot(st);
	if (slot < 0) {
		return kMiniAKSReturnNoSpace;
	}
	MiniAKSBag *bag = &st->bags[slot];
	mini_aks_fill_bag_default(bag);
	if (cb != NULL && cb->fill_random != NULL) {
		cb->fill_random(cb_ctx, bag->uuid, sizeof(bag->uuid));
	}
	if (pre->has_passcode) {
		memcpy(bag->salt, pre->salt, sizeof(bag->salt));
		bag->iterations = pre->iterations;
		memcpy(bag->verifier, pre->verifier, sizeof(bag->verifier));
		bag->has_passcode = true;
	}
	*out_handle = slot;
	return kMiniAKSReturnSuccess;
}

/*
 * Phase 1 (under gAKSLock): resolve fast paths or snapshot PBKDF2 parameters.
 * When *done_out == false, caller MUST unlock gAKSLock before running
 * mini_aks_run_verify_unlocked(), then re-lock and call mini_aks_finish_verify_locked().
 */
static inline void
mini_aks_begin_verify_locked(MiniAKSState *st, int32_t handle, uint64_t now_sec,
    bool do_unlock, size_t secret_len,
    MiniAKSPbkdf2Work *work_out, bool *done_out, int32_t *rc_out, bool *changed_out)
{
	mini_aks_pbkdf2_work_clear(work_out);
	*done_out = true;
	*rc_out = kMiniAKSReturnNotFound;
	if (changed_out != NULL) {
		*changed_out = false;
	}
	if (st == NULL) {
		return;
	}
	MiniAKSBag *bag = mini_aks_get_bag(st, handle);
	if (bag == NULL) {
		*rc_out = kMiniAKSReturnNotFound;
		return;
	}
	mini_aks_refresh_timers(bag, now_sec);
	if (!bag->has_passcode) {
		if (do_unlock) {
			bag->bio_unlocked = false;
			bag->bio_unlock_deadline = 0;
			bag->locked = false;
			bag->locking_pending = false;
			bag->unlocked_since_boot = true;
			*rc_out = kMiniAKSReturnSuccess;
		} else {
			*rc_out = (secret_len == 0) ? kMiniAKSReturnSuccess : kMiniAKSReturnBadPassword;
		}
		return;
	}
	if (mini_aks_backoff_remaining(bag, now_sec) > 0) {
		*rc_out = kMiniAKSReturnBusy;
		return;
	}
	if (do_unlock && secret_len == 0 && bag->bio_unlocked) {
		bag->bio_unlocked = false;
		bag->bio_unlock_deadline = 0;
		bag->locked = false;
		bag->locking_pending = false;
		bag->lock_deadline = 0;
		bag->unlocked_since_boot = true;
		bag->failed_attempts = 0;
		bag->backoff_until = 0;
		if (changed_out != NULL) {
			*changed_out = true;
		}
		*rc_out = kMiniAKSReturnSuccess;
		return;
	}
	work_out->valid = true;
	work_out->has_passcode = bag->has_passcode;
	work_out->generation = bag->generation;
	work_out->iterations = bag->iterations ? bag->iterations : kMiniAKSPbkdf2Iters;
	memcpy(work_out->salt, bag->salt, sizeof(work_out->salt));
	memcpy(work_out->verifier, bag->verifier, sizeof(work_out->verifier));
	*done_out = false;
}

/* Phase 2 (strictly OUTSIDE gAKSLock): compute PBKDF2-HMAC-SHA256. */
static inline bool
mini_aks_run_verify_unlocked(const MiniAKSPbkdf2Work *work, const uint8_t *secret, size_t len)
{
	if (work == NULL || !work->valid) {
		return false;
	}
	if (!work->has_passcode) {
		return len == 0;
	}
	if (secret == NULL || len == 0 || len > kMiniAKSMaxSecretLen) {
		return false;
	}
	uint8_t derived[32];
	mini_aks_pbkdf2_sha256(secret, len, work->salt, sizeof(work->salt),
	    work->iterations ? work->iterations : kMiniAKSPbkdf2Iters, derived);
	bool match = mini_aks_ct_eq(derived, work->verifier, sizeof(derived));
	mini_aks_zero(derived, sizeof(derived));
	return match;
}

/* Phase 3 (under gAKSLock): re-verify snapshot stability and commit unlock/attempt state. */
static inline int32_t
mini_aks_finish_verify_locked(MiniAKSState *st, int32_t handle, uint64_t now_sec,
    const MiniAKSPbkdf2Work *work, bool matched, bool do_unlock, bool *changed_out)
{
	if (changed_out != NULL) {
		*changed_out = false;
	}
	if (st == NULL || work == NULL || !work->valid) {
		return kMiniAKSReturnNotFound;
	}
	MiniAKSBag *bag = mini_aks_get_bag(st, handle);
	if (bag == NULL) {
		return kMiniAKSReturnNotFound;
	}
	mini_aks_refresh_timers(bag, now_sec);
	if (bag->has_passcode != work->has_passcode ||
	    bag->generation != work->generation ||
	    !mini_aks_ct_eq(bag->salt, work->salt, sizeof(work->salt))) {
		return kMiniAKSReturnBusy;
	}
	if (mini_aks_backoff_remaining(bag, now_sec) > 0) {
		return kMiniAKSReturnBusy;
	}
	if (matched) {
		bool was_locked = bag->locked || bag->locking_pending || !bag->unlocked_since_boot || bag->bio_unlocked;
		if (do_unlock) {
			bag->bio_unlocked = false;
			bag->bio_unlock_deadline = 0;
			bag->locked = false;
			bag->locking_pending = false;
			bag->lock_deadline = 0;
			bag->unlocked_since_boot = true;
			if (changed_out != NULL) {
				*changed_out = was_locked;
			}
		}
		bag->failed_attempts = 0;
		bag->backoff_until = 0;
		return kMiniAKSReturnSuccess;
	}
	if (do_unlock) {
		bag->bio_unlocked = false;
		bag->bio_unlock_deadline = 0;
	}
	bag->failed_attempts++;
	uint32_t wait_sec = mini_aks_backoff_for_attempts(bag, bag->failed_attempts);
	if (wait_sec > 0) {
		bag->backoff_until = now_sec + wait_sec;
	}
	return kMiniAKSReturnBadPassword;
}

static inline int32_t
mini_aks_begin_change_secret_locked(MiniAKSState *st, int32_t handle, uint64_t now_sec,
    MiniAKSPbkdf2Work *old_work_out, uint32_t *next_gen_out)
{
	mini_aks_pbkdf2_work_clear(old_work_out);
	if (next_gen_out != NULL) {
		*next_gen_out = 1u;
	}
	if (st == NULL) {
		return kMiniAKSReturnBadArgument;
	}
	if (handle == 0 && !st->sys_loaded) {
		if (st->sys_load_failed) {
			return kMiniAKSReturnNotFound;
		}
		mini_aks_fill_bag_default(&st->bags[0]);
		st->sys_loaded = true;
	}
	MiniAKSBag *cur = mini_aks_get_bag(st, handle);
	if (cur == NULL) {
		return kMiniAKSReturnNotFound;
	}
	mini_aks_refresh_timers(cur, now_sec);
	cur->bio_unlocked = false;
	cur->bio_unlock_deadline = 0;
	if (cur->has_passcode && mini_aks_backoff_remaining(cur, now_sec) > 0) {
		return kMiniAKSReturnBusy;
	}
	old_work_out->valid = true;
	old_work_out->has_passcode = cur->has_passcode;
	old_work_out->generation = cur->generation;
	old_work_out->iterations = cur->iterations ? cur->iterations : kMiniAKSPbkdf2Iters;
	memcpy(old_work_out->salt, cur->salt, sizeof(old_work_out->salt));
	memcpy(old_work_out->verifier, cur->verifier, sizeof(old_work_out->verifier));
	if (next_gen_out != NULL) {
		*next_gen_out = cur->generation + 1u;
	}
	return kMiniAKSReturnSuccess;
}

static inline int32_t
mini_aks_commit_change_secret_locked(MiniAKSState *st, int32_t handle, uint64_t now_sec,
    const MiniAKSPbkdf2Work *old_work, bool old_matched,
    const MiniAKSPrecomputedSecret *new_pre, int32_t *out_temp_handle)
{
	if (st == NULL || old_work == NULL || !old_work->valid || new_pre == NULL || out_temp_handle == NULL) {
		return kMiniAKSReturnBadArgument;
	}
	MiniAKSBag *cur = mini_aks_get_bag(st, handle);
	if (cur == NULL) {
		return kMiniAKSReturnNotFound;
	}
	mini_aks_refresh_timers(cur, now_sec);
	if (cur->has_passcode != old_work->has_passcode ||
	    cur->generation != old_work->generation ||
	    !mini_aks_ct_eq(cur->salt, old_work->salt, sizeof(old_work->salt))) {
		return kMiniAKSReturnBusy;
	}
	if (cur->has_passcode && mini_aks_backoff_remaining(cur, now_sec) > 0) {
		return kMiniAKSReturnBusy;
	}
	if (!old_matched) {
		if (cur->has_passcode) {
			cur->failed_attempts++;
			uint32_t wait_sec = mini_aks_backoff_for_attempts(cur, cur->failed_attempts);
			if (wait_sec > 0) {
				cur->backoff_until = now_sec + wait_sec;
			}
		}
		return kMiniAKSReturnBadPassword;
	}
	int32_t slot = mini_aks_alloc_slot(st);
	if (slot < 0) {
		return kMiniAKSReturnNoSpace;
	}
	MiniAKSBag *next = &st->bags[slot];
	*next = *cur;
	next->in_use = true;
	next->from_load = false;
	next->generation = cur->generation + 1u;
	next->failed_attempts = 0;
	next->backoff_until = 0;
	next->locked = false;
	next->locking_pending = false;
	next->unlocked_since_boot = true;
	if (new_pre->has_passcode) {
		memcpy(next->salt, new_pre->salt, sizeof(next->salt));
		next->iterations = new_pre->iterations;
		memcpy(next->verifier, new_pre->verifier, sizeof(next->verifier));
		next->has_passcode = true;
	} else {
		next->has_passcode = false;
		next->iterations = 0;
		mini_aks_zero(next->salt, sizeof(next->salt));
		mini_aks_zero(next->verifier, sizeof(next->verifier));
	}
	*out_temp_handle = slot;
	return kMiniAKSReturnSuccess;
}

static inline int32_t
mini_aks_begin_set_system_locked(MiniAKSState *st, int32_t src_handle, int32_t target_uid,
    size_t secret_len, MiniAKSPbkdf2Work *work_out, bool *need_verify_out)
{
	mini_aks_pbkdf2_work_clear(work_out);
	*need_verify_out = false;
	if (st == NULL || target_uid != 0) {
		return kMiniAKSReturnBadArgument;
	}
	MiniAKSBag *src = mini_aks_get_bag(st, src_handle);
	if (src == NULL) {
		return kMiniAKSReturnNotFound;
	}
	if (src_handle != 0 && src->from_load && src->has_passcode && secret_len > 0) {
		work_out->valid = true;
		work_out->has_passcode = true;
		work_out->generation = src->generation;
		work_out->iterations = src->iterations ? src->iterations : kMiniAKSPbkdf2Iters;
		memcpy(work_out->salt, src->salt, sizeof(work_out->salt));
		memcpy(work_out->verifier, src->verifier, sizeof(work_out->verifier));
		*need_verify_out = true;
	}
	return kMiniAKSReturnSuccess;
}

static inline int32_t
mini_aks_commit_set_system_locked(MiniAKSState *st, int32_t src_handle, int32_t target_uid,
    bool secret_matched, bool *out_changed)
{
	if (out_changed != NULL) {
		*out_changed = false;
	}
	if (st == NULL || target_uid != 0) {
		return kMiniAKSReturnBadArgument;
	}
	MiniAKSBag *src = mini_aks_get_bag(st, src_handle);
	if (src == NULL) {
		return kMiniAKSReturnNotFound;
	}
	if (src_handle != 0) {
		MiniAKSBag next = *src;
		next.in_use = true;
		next.bio_unlocked = false;
		next.bio_unlock_deadline = 0;
		if (src->from_load) {
			if (next.has_passcode && secret_matched) {
				next.locked = false;
				next.unlocked_since_boot = true;
			} else {
				next.locked = next.has_passcode;
				next.unlocked_since_boot = !next.has_passcode;
			}
		} else {
			next.locked = false;
			next.locking_pending = false;
			next.unlocked_since_boot = true;
			next.failed_attempts = 0;
			next.backoff_until = 0;
		}
		st->bags[0] = next;
		mini_aks_zero(&next, sizeof(next));
	} else {
		st->bags[0].bio_unlocked = false;
		st->bags[0].bio_unlock_deadline = 0;
	}
	st->sys_loaded = true;
	st->sys_load_failed = false;
	if (out_changed != NULL) {
		*out_changed = true;
	}
	return kMiniAKSReturnSuccess;
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * *
 * Stage 1/2 Read-Only HKSB v2 & HKw2 Decoder Path (§5.4, §6.6, §8.2)
 * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

static inline bool
mini_aks_v2_is_bag_blob(const uint8_t *blob, size_t len)
{
	return blob != NULL && len >= 8u &&
	    mini_aks_rd32le(blob + 0) == kMiniAKSBagMagic &&
	    mini_aks_rd32le(blob + 4) == kMiniAKSV2BagVersion;
}

static inline bool
mini_aks_v2_is_hkw2(const uint8_t *wrapped, size_t len)
{
	static const uint8_t mark[4] = { 'H', 'K', 'w', '2' };
	return wrapped != NULL && len >= 4u && memcmp(wrapped, mark, sizeof(mark)) == 0;
}

/*
 * Read-only Stage 1/2 v2 keybag loader.
 * - Never writes v2 blobs; if k_mac/kek_d/aes are unavailable (default Stage 1/2),
 *   validates outer v2 integrity, sets sys_load_failed on pre-load failure (blocking
 *   no-passcode fallback per §4.7 #8 / §2.6), and returns non-destructive error codes.
 * - When k_mac + kek_d + aes are supplied, decodes the 616-byte v2 blob, unwraps
 *   device-accessible classes, and mirrors metadata into a bag slot.
 */
static inline int32_t
mini_aks_v2_try_load_readonly_locked(MiniAKSState *st, MiniAKSV2ReadState *v2,
    const uint8_t *blob, size_t len,
    const uint8_t *k_mac, const uint8_t *kek_d, const MiniAKSAes256BlockOps *aes,
    int32_t *out_handle)
{
	if (st == NULL || out_handle == NULL || !mini_aks_v2_is_bag_blob(blob, len)) {
		return kMiniAKSReturnBadArgument;
	}
	MiniAKSV2BagBlob decoded;
	memset(&decoded, 0, sizeof(decoded));
	MiniAKSV2ParseStatus ps = mini_aks_v2_decode_bag(blob, len, k_mac, &decoded);
	if (ps == kMiniAKSV2ParseBadFormat || ps == kMiniAKSV2ParseBadSha256) {
		if (!st->sys_loaded) {
			st->sys_load_failed = true;
		}
		return kMiniAKSReturnBadArgument;
	}
	if (ps == kMiniAKSV2ParseBadHmac || v2 == NULL || kek_d == NULL || aes == NULL) {
		if (!st->sys_loaded) {
			st->sys_load_failed = true;
		}
		return kMiniAKSReturnNotFound;
	}

	uint8_t dec_keys[kMiniAKSV2ClassCount][32];
	uint8_t dec_ref[32];
	uint32_t mask = 0;
	bool has_ref = false;
	memset(dec_keys, 0, sizeof(dec_keys));
	memset(dec_ref, 0, sizeof(dec_ref));
	if (!mini_aks_v2_unwrap_device_classes(aes, &decoded, kek_d, dec_keys, &mask, dec_ref, &has_ref)) {
		mini_aks_zero(dec_keys, sizeof(dec_keys));
		mini_aks_zero(dec_ref, sizeof(dec_ref));
		if (!st->sys_loaded) {
			st->sys_load_failed = true;
		}
		return kMiniAKSReturnNotFound;
	}

	int32_t slot = mini_aks_alloc_slot(st);
	if (slot < 0) {
		mini_aks_zero(dec_keys, sizeof(dec_keys));
		mini_aks_zero(dec_ref, sizeof(dec_ref));
		return kMiniAKSReturnNoSpace;
	}

	MiniAKSBag *bag = &st->bags[slot];
	mini_aks_fill_bag_default(bag);
	bag->from_load = true;
	bag->has_passcode = (decoded.flags & kMiniAKSV2FlagHasPasscode) != 0;
	bag->generation = (uint32_t)decoded.generation;
	memcpy(bag->uuid, decoded.uuid, sizeof(bag->uuid));
	bag->iterations = decoded.iterations;
	bag->max_unlock_attempts = decoded.max_unlock_attempts;
	bag->grace_period = decoded.grace_period;
	bag->backoff_delay = decoded.backoff_delay;
	bag->locked = bag->has_passcode;
	bag->unlocked_since_boot = !bag->has_passcode;
	st->bags[0].bio_unlocked = false;
	st->bags[0].bio_unlock_deadline = 0;

	mini_aks_v2_read_state_clear(v2);
	v2->active = true;
	v2->bag = decoded;
	v2->loaded_class_mask = mask;
	memcpy(v2->class_keys, dec_keys, sizeof(v2->class_keys));
	v2->has_ref_root = has_ref;
	if (has_ref) {
		memcpy(v2->ref_root, dec_ref, sizeof(v2->ref_root));
	}
	mini_aks_zero(dec_keys, sizeof(dec_keys));
	mini_aks_zero(dec_ref, sizeof(dec_ref));
	*out_handle = slot;
	return kMiniAKSReturnSuccess;
}

static inline bool
mini_aks_v2_class_unlocked(uint8_t cls, bool locked, bool unlocked_since_boot, bool has_passcode)
{
	switch (cls) {
	case 8u:
	case 11u:
		return true;
	case 7u:
	case 10u:
		return unlocked_since_boot;
	case 6u:
	case 9u:
		return unlocked_since_boot && !locked;
	case 12u:
		return has_passcode && unlocked_since_boot && !locked;
	default:
		return false;
	}
}

/*
 * Read-only Stage 1/2 HKw2 unwrapper (§2.4, §4.5, §5.3, §5.6).
 * Enforces protection-class lock availability (0xE00002E2), low-5-bit class
 * normalization, and strictly non-destructive error codes (never 0xE00002BC/0xE007C013).
 */
static inline int32_t
mini_aks_v2_unwrap_key_readonly(const MiniAKSV2ReadState *v2,
    bool locked, bool unlocked_since_boot, bool has_passcode,
    const MiniAKSAes256BlockOps *aes, uint32_t raw_class,
    const uint8_t *wrapped, size_t wrapped_len,
    uint8_t *out, size_t out_cap, size_t *out_len)
{
	if (out_len != NULL) {
		*out_len = 0;
	}
	if (!mini_aks_v2_is_hkw2(wrapped, wrapped_len) ||
	    wrapped_len < kMiniAKSV2WrapHeaderSize + kMiniAKSV2MinPlainKeyLen + 8u ||
	    wrapped_len > kMiniAKSV2WrapHeaderSize + kMiniAKSV2MaxPlainKeyLen + 8u ||
	    ((wrapped_len - kMiniAKSV2WrapHeaderSize) & 7u) != 0) {
		return kMiniAKSReturnBadArgument;
	}
	uint8_t hdr_cls = wrapped[4];
	if (hdr_cls < kMiniAKSV2ClassMin || hdr_cls > kMiniAKSV2ClassMax) {
		return kMiniAKSReturnBadArgument;
	}
	if (raw_class != 0) {
		uint8_t exp_cls = 0;
		if (!mini_aks_v2_norm_class(raw_class, &exp_cls)) {
			return kMiniAKSReturnBadArgument;
		}
		if (exp_cls != hdr_cls) {
			return kMiniAKSReturnNotFound;
		}
	}
	if (hdr_cls == 12u && !has_passcode) {
		return kMiniAKSReturnNotFound;
	}
	if (!mini_aks_v2_class_unlocked(hdr_cls, locked, unlocked_since_boot, has_passcode)) {
		return kMiniAKSReturnNoPermission; /* 0xE00002E2 -> securityd -25308 */
	}
	if (v2 == NULL || !v2->active || aes == NULL || (v2->loaded_class_mask & (1u << hdr_cls)) == 0) {
		return kMiniAKSReturnNotFound; /* 0xE00002F0 -> securityd -25291 (preserve item) */
	}
	return mini_aks_v2_unwrap_item_key(aes, v2->class_keys[mini_aks_v2_class_index(hdr_cls)],
	    raw_class, wrapped, wrapped_len, out, out_cap, out_len);
}

#endif /* _IOKIT_MINIAKSHARDENING_H */
