/*
 * MiniAKSV2Glue.h: Kernel lock-disciplined orchestration glue between
 * MiniAppleKeyStore.cpp and MiniAKSV2Runtime.h / MiniAKSV2Storage.h.
 *
 * Lock ordering invariant:
 *   gRefLock -> gACMLock -> gAKSLock
 *   gAKSV2IoLock -> gAKSLock
 * Never hold gAKSLock across VFS I/O, HWKM SMC calls, or PBKDF2 loops.
 */
#ifndef _IOKIT_MINIAKSV2GLUE_H
#define _IOKIT_MINIAKSV2GLUE_H

#include "MiniAKSV2Storage.h"

static IOLock *gAKSV2IoLock;
static MiniAKSV2Runtime *gAKSV2Runtime;

static const MiniAKSV2RuntimeOps gAKSV2Ops = {
	.storage = {
		.ctx = NULL,
		.write_tmp_sync = MiniAKSV2Plat::writeTmpSync,
		.rename_dir_sync = MiniAKSV2Plat::renameDirSync,
		.read_file = MiniAKSV2Plat::readFile,
		.file_exists = MiniAKSV2Plat::fileExists,
	},
	.hwkm = {
		.ctx = NULL,
		.generate_lt = MiniAKSV2Plat::hwkmGenerate,
		.prepare_and_derive = MiniAKSV2Plat::hwkmPrepareAndDerive,
	},
	.aes = {
		.ctx = NULL,
		.encrypt_block = aksAes256EncryptBlock,
		.decrypt_block = aksAes256DecryptBlock,
	},
	.rng = {
		.fill_random = aksFillRandom,
	},
	.rng_ctx = NULL,
	.plat_ctx = NULL,
	.now_us = MiniAKSV2Plat::nowUs,
	.bio_enrolled = MiniAKSV2Plat::bioEnrolled,
	.reset_boot_arg = MiniAKSV2Plat::resetBootArg,
	.rename_if_exists = MiniAKSV2Plat::renameIfExists,
	.read_ref_key = MiniAKSV2Plat::readRefKey,
};

static int
aks_v2_status_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char text[256];
	size_t len = 0;

	if (gAKSLock != NULL) {
		IOLockLock(gAKSLock);
		len = mini_aks_v2_format_status(gAKSV2Runtime, gAKSState, text, sizeof(text));
		IOLockUnlock(gAKSLock);
	} else {
		len = mini_aks_v2_format_status(NULL, NULL, text, sizeof(text));
	}
	return SYSCTL_OUT(req, text, len + 1u);
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, aks_v2_status, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, aks_v2_status_sysctl, "A",
    "Read-only S23 Stage 3 MiniAppleKeyStore v2 runtime and vault status");

static __attribute__((noinline)) void
aksV2MaybeMigrateNoPasscode(int32_t targetSlot)
{
	if (gAKSV2IoLock == NULL || gAKSV2Runtime == NULL || gAKSState == NULL) {
		return;
	}
	IOLockLock(gAKSV2IoLock);
	uint8_t uuid[16];
	uint32_t mua = 10u, gp = 0u, bd = 0u;
	bool should_migrate = false;

	IOLockLock(gAKSLock);
	MiniAKSBag *bag = mini_aks_get_bag(gAKSState, targetSlot);
	if (bag != NULL && !bag->has_passcode && !gAKSV2Runtime->active &&
	    !gAKSV2Runtime->dev_key_unavailable) {
		memcpy(uuid, bag->uuid, sizeof(uuid));
		mua = bag->max_unlock_attempts;
		gp = bag->grace_period;
		bd = bag->backoff_delay;
		should_migrate = true;
	}
	IOLockUnlock(gAKSLock);

	if (should_migrate) {
		bool bio_enr = MiniAKSV2Plat::bioEnrolled(NULL);
		bool ok = mini_aks_v2_run_first_migration_offlock(gAKSV2Runtime, &gAKSV2Ops,
		    uuid, false, NULL, 0u, mua, gp, bd, &gAKSV2Runtime->boot_work);
		IOLockLock(gAKSLock);
		if (ok) {
			MiniAKSBag *tb = mini_aks_get_bag(gAKSState, targetSlot);
			mini_aks_v2_install_migration_result_locked(gAKSV2Runtime, tb,
			    &gAKSV2Runtime->boot_work, bio_enr);
			IOLog("MiniAppleKeyStore: migrated no-passcode system keybag to v2 (iter=%u)\n",
			    (unsigned)gAKSV2Runtime->bag.iterations);
		} else {
			gAKSV2Runtime->migr_err = kMiniAKSV2MigrErrHwkm;
			IOLog("MiniAppleKeyStore: v2 no-passcode migration deferred (v1 active)\n");
		}
		IOLockUnlock(gAKSLock);
		mini_aks_v2_boot_result_zero(&gAKSV2Runtime->boot_work);
	}
	IOLockUnlock(gAKSV2IoLock);
}

static __attribute__((noinline)) void
aksV2MaybeMigrateWithPasscode(const uint8_t *secret, size_t secretLen)
{
	if (gAKSV2IoLock == NULL || gAKSV2Runtime == NULL || gAKSState == NULL ||
	    secret == NULL || secretLen == 0) {
		return;
	}
	IOLockLock(gAKSV2IoLock);
	uint8_t uuid[16];
	uint32_t mua = 10u, gp = 0u, bd = 0u;
	bool should_migrate = false;

	IOLockLock(gAKSLock);
	if (!gAKSV2Runtime->active && !gAKSV2Runtime->dev_key_unavailable &&
	    gAKSV2Runtime->pending_v1_migration && gAKSState->bags[0].has_passcode) {
		memcpy(uuid, gAKSState->bags[0].uuid, sizeof(uuid));
		mua = gAKSState->bags[0].max_unlock_attempts;
		gp = gAKSState->bags[0].grace_period;
		bd = gAKSState->bags[0].backoff_delay;
		should_migrate = true;
	}
	IOLockUnlock(gAKSLock);

	if (should_migrate) {
		bool bio_enr = MiniAKSV2Plat::bioEnrolled(NULL);
		bool ok = mini_aks_v2_run_first_migration_offlock(gAKSV2Runtime, &gAKSV2Ops,
		    uuid, true, secret, secretLen, mua, gp, bd, &gAKSV2Runtime->boot_work);
		IOLockLock(gAKSLock);
		if (ok) {
			mini_aks_v2_install_migration_result_locked(gAKSV2Runtime, &gAKSState->bags[0],
			    &gAKSV2Runtime->boot_work, bio_enr);
			IOLog("MiniAppleKeyStore: migrated passcode system keybag to v2 (iter=%u)\n",
			    (unsigned)gAKSV2Runtime->bag.iterations);
		} else {
			gAKSV2Runtime->migr_err = kMiniAKSV2MigrErrHwkm;
			IOLog("MiniAppleKeyStore: v2 passcode migration deferred (v1 active)\n");
		}
		IOLockUnlock(gAKSLock);
		mini_aks_v2_boot_result_zero(&gAKSV2Runtime->boot_work);
	}
	IOLockUnlock(gAKSV2IoLock);
}

static __attribute__((noinline)) int32_t
aksV2LoadBag(const uint8_t *blob, size_t blobLen, int32_t *outHandle)
{
	*outHandle = -1;
	if (gAKSV2IoLock == NULL || gAKSV2Runtime == NULL) {
		IOLockLock(gAKSLock);
		int32_t rc = mini_aks_load_bag(gAKSState, blob, blobLen, outHandle);
		IOLockUnlock(gAKSLock);
		return rc;
	}

	IOLockLock(gAKSV2IoLock);
	bool bio_enr = MiniAKSV2Plat::bioEnrolled(NULL);
	mini_aks_v2_boot_discover_offlock(gAKSV2Runtime, &gAKSV2Ops,
	    blob, blobLen, &gAKSV2Runtime->boot_work);

	int32_t rc = kMiniAKSReturnNotFound;
	bool need_no_pass_migrate = false;

	IOLockLock(gAKSLock);
	if (gAKSV2Runtime->boot_work.action == kMiniAKSV2SelectUseV2) {
		int32_t slot = mini_aks_alloc_slot(gAKSState);
		if (slot < 0) {
			rc = kMiniAKSReturnNoSpace;
		} else {
			mini_aks_v2_populate_bag_from_blob(&gAKSState->bags[slot],
			    &gAKSV2Runtime->boot_work.bag, gAKSV2Runtime->boot_work.failed_attempts, true);
			gAKSState->bags[0].bio_unlocked = false;
			gAKSState->bags[0].bio_unlock_deadline = 0;
			mini_aks_v2_install_boot_result_locked(gAKSV2Runtime, &gAKSV2Runtime->boot_work, bio_enr);
			*outHandle = slot;
			rc = kMiniAKSReturnSuccess;
		}
	} else if (gAKSV2Runtime->boot_work.action == kMiniAKSV2SelectDeviceKeyUnavailable) {
		mini_aks_v2_apply_unavailable_locked(gAKSState, gAKSV2Runtime);
		IOLog("MiniAppleKeyStore: v2 device key unavailable; stopped fail-closed (set aks_v2_reset=1 to reset)\n");
		rc = kMiniAKSReturnNotFound;
	} else {
		gAKSV2Runtime->boot_checked = true;
		rc = mini_aks_load_bag(gAKSState, blob, blobLen, outHandle);
		if (rc == kMiniAKSReturnSuccess && *outHandle > 0) {
			if (gAKSState->bags[*outHandle].has_passcode) {
				gAKSV2Runtime->pending_v1_migration = true;
			} else {
				need_no_pass_migrate = true;
			}
		}
	}
	IOLockUnlock(gAKSLock);
	mini_aks_v2_boot_result_zero(&gAKSV2Runtime->boot_work);
	IOLockUnlock(gAKSV2IoLock);

	if (rc == kMiniAKSReturnSuccess && need_no_pass_migrate) {
		aksV2MaybeMigrateNoPasscode(*outHandle);
	}
	return rc;
}

static __attribute__((noinline)) int32_t
aksV2GetSystem(bool isKeybagd, int32_t *outHandle)
{
	if (gAKSV2IoLock != NULL && gAKSV2Runtime != NULL) {
		IOLockLock(gAKSV2IoLock);
		mini_aks_v2_maybe_explicit_reset_offlock(gAKSV2Runtime, &gAKSV2Ops);
		bool boot_checked = false;
		bool sys_loaded = false;
		IOLockLock(gAKSLock);
		boot_checked = gAKSV2Runtime->boot_checked;
		sys_loaded = gAKSState->sys_loaded;
		IOLockUnlock(gAKSLock);

		if (!boot_checked && !sys_loaded) {
			bool has_sysbag = MiniAKSV2Plat::fileExists(NULL, kMiniAKSV2SysBagPath);
			if (!isKeybagd || !has_sysbag) {
				bool bio_enr = MiniAKSV2Plat::bioEnrolled(NULL);
				mini_aks_v2_boot_discover_offlock(gAKSV2Runtime, &gAKSV2Ops,
				    NULL, 0u, &gAKSV2Runtime->boot_work);
				IOLockLock(gAKSLock);
				if (gAKSV2Runtime->boot_work.action == kMiniAKSV2SelectUseV2) {
					mini_aks_v2_populate_bag_from_blob(&gAKSState->bags[0],
					    &gAKSV2Runtime->boot_work.bag, gAKSV2Runtime->boot_work.failed_attempts, true);
					gAKSState->sys_loaded = true;
					gAKSState->sys_load_failed = false;
					mini_aks_v2_install_boot_result_locked(gAKSV2Runtime,
					    &gAKSV2Runtime->boot_work, bio_enr);
				} else if (gAKSV2Runtime->boot_work.action == kMiniAKSV2SelectDeviceKeyUnavailable) {
					mini_aks_v2_apply_unavailable_locked(gAKSState, gAKSV2Runtime);
					IOLog("MiniAppleKeyStore: v2 device key unavailable; stopped fail-closed (set aks_v2_reset=1 to reset)\n");
				}
				IOLockUnlock(gAKSLock);
				mini_aks_v2_boot_result_zero(&gAKSV2Runtime->boot_work);
			}
		}
		IOLockUnlock(gAKSV2IoLock);
	}

	bool auto_inited = false;
	IOLockLock(gAKSLock);
	bool was_loaded = gAKSState->sys_loaded;
	int32_t rc = mini_aks_get_system(gAKSState, isKeybagd, outHandle);
	auto_inited = (!was_loaded && gAKSState->sys_loaded && !gAKSState->bags[0].has_passcode &&
	    gAKSV2Runtime != NULL && !gAKSV2Runtime->active && !gAKSV2Runtime->dev_key_unavailable);
	IOLockUnlock(gAKSLock);

	if (rc == kMiniAKSReturnSuccess && auto_inited) {
		aksV2MaybeMigrateNoPasscode(0);
	}
	return rc;
}

static __attribute__((noinline)) int32_t
aksV2VerifyOrUnlock(int32_t handle, const uint8_t *secret, size_t secretLen,
    bool doUnlock, bool *outChanged, bool *outFirstUnlock)
{
	if (outChanged != NULL) {
		*outChanged = false;
	}
	if (outFirstUnlock != NULL) {
		*outFirstUnlock = false;
	}
	if (gAKSV2Runtime == NULL || handle != 0) {
		return kIOReturnUnsupported;
	}

	IOLockLock(gAKSLock);
	if (gAKSV2Runtime->dev_key_unavailable) {
		IOLockUnlock(gAKSLock);
		return kMiniAKSReturnNotFound;
	}
	bool is_v2 = gAKSV2Runtime->active;
	IOLockUnlock(gAKSLock);
	if (!is_v2) {
		return kIOReturnUnsupported;
	}

	IOLockLock(gAKSV2IoLock);
	bool done = false;
	int32_t rc = kMiniAKSReturnNotFound;
	uint64_t now = aksNowSec();

	IOLockLock(gAKSLock);
	if (outFirstUnlock != NULL) {
		*outFirstUnlock = !gAKSState->bags[0].unlocked_since_boot;
	}
	mini_aks_v2_begin_verify_locked(gAKSState, gAKSV2Runtime, now, doUnlock, secretLen,
	    &gAKSV2Runtime->verify_work, &done, &rc, outChanged);
	IOLockUnlock(gAKSLock);

	if (!done) {
		mini_aks_v2_run_verify_offlock(&gAKSV2Ops, &gAKSV2Runtime->verify_work, secret, secretLen);
		now = aksNowSec();
		IOLockLock(gAKSLock);
		if (outFirstUnlock != NULL) {
			*outFirstUnlock = !gAKSState->bags[0].unlocked_since_boot;
		}
		rc = mini_aks_v2_finish_verify_locked(gAKSState, gAKSV2Runtime, now,
		    &gAKSV2Runtime->verify_work, doUnlock, outChanged);
		IOLockUnlock(gAKSLock);
	}
	mini_aks_v2_verify_work_zero(&gAKSV2Runtime->verify_work);
	IOLockUnlock(gAKSV2IoLock);
	return rc;
}

static __attribute__((noinline)) int32_t
aksV2ChangeSecret(int32_t handle, const uint8_t *oldSecret, size_t oldLen,
    const uint8_t *newSecret, size_t newLen, int32_t *outTempHandle)
{
	if (gAKSV2Runtime == NULL || handle != 0) {
		return kIOReturnUnsupported;
	}
	IOLockLock(gAKSLock);
	if (gAKSV2Runtime->dev_key_unavailable) {
		IOLockUnlock(gAKSLock);
		return kMiniAKSReturnNotFound;
	}
	bool is_v2 = gAKSV2Runtime->active;
	IOLockUnlock(gAKSLock);
	if (!is_v2) {
		return kIOReturnUnsupported;
	}

	IOLockLock(gAKSV2IoLock);
	uint64_t now = aksNowSec();
	IOLockLock(gAKSLock);
	int32_t rc = mini_aks_v2_begin_change_locked(gAKSState, gAKSV2Runtime, now,
	    &gAKSV2Runtime->change_work);
	IOLockUnlock(gAKSLock);

	if (rc == kMiniAKSReturnSuccess) {
		mini_aks_v2_run_change_offlock(gAKSV2Runtime, &gAKSV2Ops, &gAKSV2Runtime->change_work,
		    oldSecret, oldLen, newSecret, newLen);
		now = aksNowSec();
		IOLockLock(gAKSLock);
		rc = mini_aks_v2_stage_change_locked(gAKSState, gAKSV2Runtime, now,
		    &gAKSV2Runtime->change_work, outTempHandle);
		IOLockUnlock(gAKSLock);
	}
	mini_aks_v2_change_work_zero(&gAKSV2Runtime->change_work);
	IOLockUnlock(gAKSV2IoLock);
	return rc;
}

static __attribute__((noinline)) int32_t
aksV2CommitSetSystem(int32_t srcHandle, int32_t targetUid,
    const uint8_t *secret, size_t secretLen, bool *outChanged)
{
	if (outChanged != NULL) {
		*outChanged = false;
	}
	if (gAKSV2Runtime == NULL || targetUid != 0) {
		return kIOReturnUnsupported;
	}
	IOLockLock(gAKSLock);
	if (gAKSV2Runtime->dev_key_unavailable) {
		IOLockUnlock(gAKSLock);
		return kMiniAKSReturnNotFound;
	}
	bool is_v2 = gAKSV2Runtime->active;
	bool is_temp = is_v2 && srcHandle > 0 && srcHandle < kMiniAKSMaxBags &&
	    gAKSV2Runtime->temp_slots[srcHandle].valid;
	IOLockUnlock(gAKSLock);
	if (!is_v2) {
		return kIOReturnUnsupported;
	}

	if (is_temp) {
		IOLockLock(gAKSV2IoLock);
		uint64_t seq = 0;
		uint8_t k_mac[32];
		bool valid = false;
		IOLockLock(gAKSLock);
		if (gAKSV2Runtime->temp_slots[srcHandle].valid) {
			gAKSV2Runtime->io_scratch.bag_tmp = gAKSV2Runtime->temp_slots[srcHandle].bag;
			seq = gAKSV2Runtime->mirror_seq;
			memcpy(k_mac, gAKSV2Runtime->k_mac, sizeof(k_mac));
			valid = true;
		}
		IOLockUnlock(gAKSLock);

		bool committed = valid && mini_aks_v2_commit_passcode_change_mirrors(&gAKSV2Ops.storage,
		    kMiniAKSV2MirrorAPath, kMiniAKSV2MirrorBPath, kMiniAKSV2TmpPath,
		    &seq, &gAKSV2Runtime->io_scratch.bag_tmp, k_mac);
		mini_aks_zero(k_mac, sizeof(k_mac));
		mini_aks_v2_scratch_zero(&gAKSV2Runtime->io_scratch);

		int32_t rc = kMiniAKSReturnError;
		if (committed) {
			bool bio_enr = MiniAKSV2Plat::bioEnrolled(NULL);
			IOLockLock(gAKSLock);
			MiniAKSV2TempSlot *ts = &gAKSV2Runtime->temp_slots[srcHandle];
			if (ts->valid) {
				bool has_pass = (ts->bag.flags & kMiniAKSV2FlagHasPasscode) != 0;
				gAKSV2Runtime->bag = ts->bag;
				if (seq > gAKSV2Runtime->mirror_seq) {
					gAKSV2Runtime->mirror_seq = seq;
				}
				mini_aks_v2_vault_init_boot(&gAKSV2Runtime->vault, has_pass, bio_enr,
				    ts->class_keys[mini_aks_v2_class_index(8u)],
				    ts->class_keys[mini_aks_v2_class_index(11u)]);
				mini_aks_v2_vault_on_passcode_unlock(&gAKSV2Runtime->vault,
				    ts->class_keys, ts->has_akpu, ts->has_ref_root,
				    ts->has_ref_root ? ts->ref_root : NULL);
				mini_aks_v2_populate_bag_from_blob(&gAKSState->bags[0], &ts->bag, 0u, false);
				gAKSState->bags[0].locked = false;
				gAKSState->bags[0].unlocked_since_boot = true;
				gAKSState->sys_loaded = true;
				gAKSState->sys_load_failed = false;
				mini_aks_v2_temp_slot_zero(ts);
				if (outChanged != NULL) {
					*outChanged = true;
				}
				rc = kMiniAKSReturnSuccess;
			}
			IOLockUnlock(gAKSLock);
		}
		IOLockUnlock(gAKSV2IoLock);
		return rc;
	}

	/* Boot-loaded v2 slot commit: install bags[srcHandle] into bags[0]. */
	IOLockLock(gAKSLock);
	MiniAKSBag *src = mini_aks_get_bag(gAKSState, srcHandle);
	int32_t rc = kMiniAKSReturnNotFound;
	if (src != NULL) {
		if (srcHandle != 0) {
			gAKSState->bags[0] = *src;
			gAKSState->bags[0].in_use = true;
		}
		gAKSState->sys_loaded = true;
		gAKSState->sys_load_failed = false;
		if (outChanged != NULL) {
			*outChanged = true;
		}
		rc = kMiniAKSReturnSuccess;
	}
	IOLockUnlock(gAKSLock);
	if (rc == kMiniAKSReturnSuccess && secret != NULL && secretLen > 0) {
		bool ignored = false;
		(void)aksV2VerifyOrUnlock(0, secret, secretLen, true, &ignored, NULL);
	}
	return rc;
}

static __attribute__((noinline)) void
aksV2OnUnloadBag(int32_t handle)
{
	if (gAKSV2Runtime == NULL || handle <= 0 || handle >= kMiniAKSMaxBags) {
		return;
	}
	bool need_rollback_bump = false;
	IOLockLock(gAKSLock);
	if (gAKSV2Runtime->temp_slots[handle].valid) {
		need_rollback_bump = gAKSV2Runtime->active &&
		    gAKSV2Runtime->temp_slots[handle].saved_by_keybagd;
		mini_aks_v2_temp_slot_zero(&gAKSV2Runtime->temp_slots[handle]);
	}
	IOLockUnlock(gAKSLock);

	if (need_rollback_bump && gAKSV2IoLock != NULL) {
		/* §6.3: uncommitted saved temp bag unloaded -> bump active bag generation. */
		IOLockLock(gAKSV2IoLock);
		uint64_t seq = 0;
		uint8_t k_mac[32];
		bool ok = false;
		IOLockLock(gAKSLock);
		if (gAKSV2Runtime->active) {
			gAKSV2Runtime->bag.generation++;
			gAKSState->bags[0].generation = (uint32_t)gAKSV2Runtime->bag.generation;
			gAKSV2Runtime->io_scratch.bag_tmp = gAKSV2Runtime->bag;
			seq = gAKSV2Runtime->mirror_seq;
			memcpy(k_mac, gAKSV2Runtime->k_mac, sizeof(k_mac));
			ok = true;
		}
		IOLockUnlock(gAKSLock);
		if (ok && mini_aks_v2_commit_passcode_change_mirrors(&gAKSV2Ops.storage,
		    kMiniAKSV2MirrorAPath, kMiniAKSV2MirrorBPath, kMiniAKSV2TmpPath,
		    &seq, &gAKSV2Runtime->io_scratch.bag_tmp, k_mac)) {
			IOLockLock(gAKSLock);
			if (seq > gAKSV2Runtime->mirror_seq) {
				gAKSV2Runtime->mirror_seq = seq;
			}
			IOLockUnlock(gAKSLock);
		}
		mini_aks_zero(k_mac, sizeof(k_mac));
		mini_aks_v2_scratch_zero(&gAKSV2Runtime->io_scratch);
		IOLockUnlock(gAKSV2IoLock);
	}
}

static __attribute__((noinline)) int32_t
aksV2TryWrapKey(int32_t handle, uint32_t rawClass, const uint8_t *plain, size_t plainLen,
    uint8_t *wrappedOut, size_t wrappedCap, size_t *wrappedLenOut)
{
	if (wrappedLenOut != NULL) {
		*wrappedLenOut = 0;
	}
	if (gAKSV2Runtime == NULL || handle != 0) {
		return kIOReturnUnsupported;
	}
	uint8_t cls = 0;
	if (!mini_aks_v2_norm_class(rawClass, &cls)) {
		/* Non-system classes (e.g. class 13) remain on legacy HKwr. */
		return kIOReturnUnsupported;
	}

	uint8_t classKey[32];
	uint64_t now = aksNowSec();
	IOLockLock(gAKSLock);
	bool is_v2 = gAKSV2Runtime->active;
	bool unavail = gAKSV2Runtime->dev_key_unavailable;
	int32_t rc = kIOReturnUnsupported;
	if (unavail) {
		rc = kMiniAKSReturnNotFound;
	} else if (is_v2) {
		rc = mini_aks_v2_get_key_for_op_locked(gAKSState, gAKSV2Runtime, now, cls, classKey);
	}
	IOLockUnlock(gAKSLock);

	if (rc != kMiniAKSReturnSuccess) {
		mini_aks_zero(classKey, sizeof(classKey));
		return rc;
	}
	rc = mini_aks_v2_wrap_item_key(&gAKSAesOps, classKey, rawClass,
	    plain, plainLen, wrappedOut, wrappedCap, wrappedLenOut);
	mini_aks_zero(classKey, sizeof(classKey));
	return rc;
}

static __attribute__((noinline)) int32_t
aksV2TryUnwrapKey(int32_t handle, uint32_t rawClass, const uint8_t *wrapped, size_t wrappedLen,
    uint8_t *plainOut, size_t plainCap, size_t *plainLenOut)
{
	if (plainLenOut != NULL) {
		*plainLenOut = 0;
	}
	if (gAKSV2Runtime == NULL || wrapped == NULL) {
		return kIOReturnUnsupported;
	}

	uint64_t now = aksNowSec();
	if (mini_aks_v2_is_hkw2(wrapped, wrappedLen)) {
		if (wrappedLen < kMiniAKSV2WrapHeaderSize + kMiniAKSV2MinPlainKeyLen + 8u ||
		    wrappedLen > kMiniAKSV2WrapHeaderSize + kMiniAKSV2MaxPlainKeyLen + 8u ||
		    ((wrappedLen - kMiniAKSV2WrapHeaderSize) & 7u) != 0) {
			return kMiniAKSReturnBadArgument;
		}
		uint8_t hdrCls = wrapped[4];
		if (hdrCls < kMiniAKSV2ClassMin || hdrCls > kMiniAKSV2ClassMax) {
			return kMiniAKSReturnBadArgument;
		}
		if (rawClass != 0) {
			uint8_t expCls = 0;
			if (!mini_aks_v2_norm_class(rawClass, &expCls)) {
				return kMiniAKSReturnBadArgument;
			}
			if (expCls != hdrCls) {
				return kMiniAKSReturnNotFound;
			}
		}
		uint8_t classKey[32];
		IOLockLock(gAKSLock);
		int32_t rc = gAKSV2Runtime->active
		    ? mini_aks_v2_get_key_for_op_locked(gAKSState, gAKSV2Runtime, now, hdrCls, classKey)
		    : kMiniAKSReturnNotFound;
		IOLockUnlock(gAKSLock);
		if (rc != kMiniAKSReturnSuccess) {
			mini_aks_zero(classKey, sizeof(classKey));
			return rc;
		}
		rc = mini_aks_v2_unwrap_item_key(&gAKSAesOps, classKey, rawClass,
		    wrapped, wrappedLen, plainOut, plainCap, plainLenOut);
		mini_aks_zero(classKey, sizeof(classKey));
		return rc;
	}

	/* Legacy HKwr: when v2 is active on handle 0, still enforce v2 protection-class lock state (§5.3). */
	if (handle == 0 && wrappedLen > 8u && memcmp(wrapped, "HKwr", 4u) == 0) {
		uint32_t effClass = (rawClass != 0) ? rawClass : (uint32_t)wrapped[4];
		uint8_t cls = 0;
		if (mini_aks_v2_norm_class(effClass, &cls)) {
			IOLockLock(gAKSLock);
			int32_t rc = kIOReturnUnsupported;
			if (gAKSV2Runtime->dev_key_unavailable) {
				rc = kMiniAKSReturnNotFound;
			} else if (gAKSV2Runtime->active) {
				rc = mini_aks_v2_get_key_for_op_locked(gAKSState, gAKSV2Runtime, now, cls, NULL);
				if (rc == kMiniAKSReturnSuccess) {
					rc = kIOReturnUnsupported; /* unlocked: proceed with legacy HKwr decode */
				}
			}
			IOLockUnlock(gAKSLock);
			return rc;
		}
	}
	return kIOReturnUnsupported;
}

#endif /* _IOKIT_MINIAKSV2GLUE_H */
