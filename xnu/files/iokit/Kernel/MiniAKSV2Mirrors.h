/*
 * MiniAKSV2Mirrors.h: standalone S23 Stage 3A dual-mirror keybag persistence,
 * replica selection arbiter, power-loss-safe migration / passcode-change /
 * pre-verify attempt persistence state machines (§5.5, §6.1 - §6.3), and
 * Touch ID sls=7 class-key retention/clearing vault (§7).
 *
 * Strictly standalone and non-destructive: compiles cleanly on host (ASan+UBSan)
 * and under XNU 12377 arm64 without mutating live /private/var/keybags/systembag.kb
 * or keychain-2.db until Stage 3 migration is explicitly approved.
 */
#ifndef _IOKIT_MINIAKSV2MIRRORS_H
#define _IOKIT_MINIAKSV2MIRRORS_H

#include "MiniAKSV2Crypto.h"

enum {
	kMiniAKSV2MirrorMagic       = 0x324d4b48u, /* 'HKM2' */
	kMiniAKSV2MirrorVersion     = 1u,
	kMiniAKSV2MirrorHeaderSize  = 24u,
	kMiniAKSV2MirrorBodySize    = 640u, /* 24 B hdr + 616 B HKSB v2 */
	kMiniAKSV2MirrorHmacOff     = 640u,
	kMiniAKSV2MirrorShaOff      = 672u,
	kMiniAKSV2MirrorSize        = 704u, /* 640 B + 32 B HMAC + 32 B SHA-256 */
};

enum MiniAKSV2ReplicaSlot {
	kMiniAKSV2SlotNone          = 0,
	kMiniAKSV2SlotMirrorA       = 1,
	kMiniAKSV2SlotMirrorB       = 2,
	kMiniAKSV2SlotSystemBagV2   = 3,
};

enum MiniAKSV2SelectAction {
	kMiniAKSV2SelectUseV2                 = 0, /* valid v2 replica chosen */
	kMiniAKSV2SelectUseV1OrMigrate        = 1, /* no active marker and no intact v2 -> v1 / retry migration */
	kMiniAKSV2SelectDeviceKeyUnavailable  = 2, /* §2.6 / Invariant 3: stop at lock screen, never regenerate */
};

enum MiniAKSV2KeyState {
	kMiniAKSV2KeysCleared       = 0,
	kMiniAKSV2KeysRetained      = 1, /* retained in RAM for Touch ID, wrap/unwrap returns 0xE00002E2 */
	kMiniAKSV2KeysAvailable     = 2,
};

struct MiniAKSV2MirrorRecord {
	uint64_t         seq;
	uint32_t         failed_attempts;
	MiniAKSV2BagBlob bag;
};

struct MiniAKSV2ReplicaInputs {
	const uint8_t *mirror_a;
	size_t         mirror_a_len;
	const uint8_t *mirror_b;
	size_t         mirror_b_len;
	const uint8_t *sysbag;
	size_t         sysbag_len;
	bool           active_marker_present;
};

struct MiniAKSV2Selection {
	MiniAKSV2SelectAction action;
	MiniAKSV2ReplicaSlot  chosen_slot;
	uint64_t              highest_seq;
	uint32_t              failed_attempts;
	bool                  needs_mirror_a_repair;
	bool                  needs_mirror_b_repair;
	bool                  needs_marker_write;
	bool                  needs_sysbag_save;
	MiniAKSV2BagBlob      bag;
};

/*
 * Abstract durable file callbacks enabling both kernel VFS wiring and
 * exhaustive host power-loss fault injection (§6.2, §6.3, §9).
 */
struct MiniAKSV2StorageOps {
	void *ctx;
	bool (*write_tmp_sync)(void *ctx, const char *tmp_path, const uint8_t *data, size_t len);
	bool (*rename_dir_sync)(void *ctx, const char *tmp_path, const char *dst_path);
	bool (*read_file)(void *ctx, const char *path, uint8_t *buf, size_t cap, size_t *out_len);
	bool (*file_exists)(void *ctx, const char *path);
};

struct MiniAKSV2HwkmOps {
	void *ctx;
	bool (*generate_lt)(void *ctx, uint8_t lt_out[100], size_t *len_out);
	bool (*prepare_and_derive)(void *ctx, const uint8_t *lt, size_t lt_len, uint8_t sw_out[32]);
};

struct MiniAKSV2ClassVault {
	bool               has_passcode;
	bool               unlocked_since_boot;
	bool               locked;
	bool               bio_enrolled;
	bool               bio_armed;          /* sls = 7 */
	uint64_t           bio_deadline;
	MiniAKSV2KeyState  ak_state;           /* classes 6, 9, 12 */
	bool               ck_loaded;          /* classes 7, 10 */
	bool               dk_loaded;          /* classes 8, 11 */
	bool               has_akpu;
	bool               has_ref_root;
	uint8_t            class_keys[kMiniAKSV2ClassCount][32];
	uint8_t            ref_root[32];
};

static inline void
mini_aks_v2_vault_zero_all(MiniAKSV2ClassVault *v)
{
	if (v != NULL) {
		mini_aks_zero(v, sizeof(*v));
	}
}

static inline void
mini_aks_v2_vault_clear_ak_keys(MiniAKSV2ClassVault *v)
{
	if (v == NULL) {
		return;
	}
	mini_aks_zero(v->class_keys[mini_aks_v2_class_index(6u)], 32u);
	mini_aks_zero(v->class_keys[mini_aks_v2_class_index(9u)], 32u);
	mini_aks_zero(v->class_keys[mini_aks_v2_class_index(12u)], 32u);
	v->ak_state = kMiniAKSV2KeysCleared;
	v->bio_armed = false;
	v->bio_deadline = 0;
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * *
 * Dual-Mirror 704-Byte Envelope Codec (§5.5)
 * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

static inline bool
mini_aks_v2_mirror_encode(uint64_t seq, uint32_t failed_attempts,
    const uint8_t v2_bag_wire[kMiniAKSV2BagBlobSize], const uint8_t k_mac[32],
    uint8_t out[kMiniAKSV2MirrorSize])
{
	if (seq == 0 || v2_bag_wire == NULL || k_mac == NULL || out == NULL) {
		return false;
	}
	memset(out, 0, kMiniAKSV2MirrorSize);
	mini_aks_wr32le(out + 0, kMiniAKSV2MirrorMagic);
	mini_aks_wr32le(out + 4, kMiniAKSV2MirrorVersion);
	mini_aks_v2_wr64le(out + 8, seq);
	mini_aks_wr32le(out + 16, failed_attempts);
	mini_aks_wr32le(out + 20, 0u);
	memcpy(out + kMiniAKSV2MirrorHeaderSize, v2_bag_wire, kMiniAKSV2BagBlobSize);

	mini_aks_hmac_sha256(k_mac, 32u, out, kMiniAKSV2MirrorBodySize, NULL, 0,
	    out + kMiniAKSV2MirrorHmacOff);
	mini_aks_sha256(out, kMiniAKSV2MirrorShaOff, out + kMiniAKSV2MirrorShaOff);
	return true;
}

static inline MiniAKSV2ParseStatus
mini_aks_v2_mirror_decode(const uint8_t *in, size_t in_len,
    const uint8_t k_mac[32], MiniAKSV2MirrorRecord *out)
{
	if (in == NULL || out == NULL || in_len != kMiniAKSV2MirrorSize) {
		return kMiniAKSV2ParseBadFormat;
	}
	if (mini_aks_rd32le(in + 0) != kMiniAKSV2MirrorMagic ||
	    mini_aks_rd32le(in + 4) != kMiniAKSV2MirrorVersion ||
	    mini_aks_rd32le(in + 20) != 0u) {
		return kMiniAKSV2ParseBadFormat;
	}
	uint64_t seq = mini_aks_v2_rd64le(in + 8);
	if (seq == 0) {
		return kMiniAKSV2ParseBadFormat;
	}

	uint8_t digest[32];
	mini_aks_sha256(in, kMiniAKSV2MirrorShaOff, digest);
	bool sha_ok = mini_aks_ct_eq(digest, in + kMiniAKSV2MirrorShaOff, sizeof(digest));
	mini_aks_zero(digest, sizeof(digest));
	if (!sha_ok) {
		return kMiniAKSV2ParseBadSha256;
	}

	if (k_mac == NULL) {
		return kMiniAKSV2ParseBadHmac;
	}
	mini_aks_hmac_sha256(k_mac, 32u, in, kMiniAKSV2MirrorBodySize, NULL, 0, digest);
	bool mac_ok = mini_aks_ct_eq(digest, in + kMiniAKSV2MirrorHmacOff, sizeof(digest));
	mini_aks_zero(digest, sizeof(digest));
	if (!mac_ok) {
		return kMiniAKSV2ParseBadHmac;
	}

	MiniAKSV2BagBlob inner;
	memset(&inner, 0, sizeof(inner));
	MiniAKSV2ParseStatus ips = mini_aks_v2_decode_bag(
	    in + kMiniAKSV2MirrorHeaderSize, kMiniAKSV2BagBlobSize, k_mac, &inner);
	if (ips != kMiniAKSV2ParseOk) {
		return ips;
	}

	memset(out, 0, sizeof(*out));
	out->seq = seq;
	out->failed_attempts = mini_aks_rd32le(in + 16);
	out->bag = inner;
	return kMiniAKSV2ParseOk;
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * *
 * Replica Selection Arbiter (§5.5, §6.1 Invariant 3, §6.2, §6.6)
 * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

static inline bool
mini_aks_v2_sysbag_is_v2_candidate(const uint8_t *buf, size_t len)
{
	return buf != NULL && len >= 8u &&
	    mini_aks_rd32le(buf + 0) == kMiniAKSBagMagic &&
	    mini_aks_rd32le(buf + 4) == kMiniAKSV2BagVersion;
}

static inline void
mini_aks_v2_select_replica(const MiniAKSV2ReplicaInputs *in, const uint8_t *k_mac,
    MiniAKSV2Selection *out)
{
	if (out == NULL) {
		return;
	}
	memset(out, 0, sizeof(*out));
	if (in == NULL) {
		out->action = kMiniAKSV2SelectUseV1OrMigrate;
		return;
	}

	MiniAKSV2MirrorRecord rec_a, rec_b;
	MiniAKSV2BagBlob sys_v2;
	memset(&rec_a, 0, sizeof(rec_a));
	memset(&rec_b, 0, sizeof(rec_b));
	memset(&sys_v2, 0, sizeof(sys_v2));

	MiniAKSV2ParseStatus st_a = (in->mirror_a != NULL && in->mirror_a_len > 0)
	    ? mini_aks_v2_mirror_decode(in->mirror_a, in->mirror_a_len, k_mac, &rec_a)
	    : kMiniAKSV2ParseBadFormat;
	MiniAKSV2ParseStatus st_b = (in->mirror_b != NULL && in->mirror_b_len > 0)
	    ? mini_aks_v2_mirror_decode(in->mirror_b, in->mirror_b_len, k_mac, &rec_b)
	    : kMiniAKSV2ParseBadFormat;
	bool sys_is_v2 = mini_aks_v2_sysbag_is_v2_candidate(in->sysbag, in->sysbag_len);
	MiniAKSV2ParseStatus st_s = sys_is_v2
	    ? mini_aks_v2_decode_bag(in->sysbag, in->sysbag_len, k_mac, &sys_v2)
	    : kMiniAKSV2ParseBadFormat;

	bool a_ok = (st_a == kMiniAKSV2ParseOk);
	bool b_ok = (st_b == kMiniAKSV2ParseOk);
	bool s_ok = (st_s == kMiniAKSV2ParseOk);

	if (a_ok || b_ok || s_ok) {
		out->action = kMiniAKSV2SelectUseV2;
		uint64_t best_gen = 0;
		uint64_t best_seq = 0;
		MiniAKSV2ReplicaSlot best_slot = kMiniAKSV2SlotNone;

		if (a_ok) {
			best_gen = rec_a.bag.generation;
			best_seq = rec_a.seq;
			best_slot = kMiniAKSV2SlotMirrorA;
			out->bag = rec_a.bag;
			out->failed_attempts = rec_a.failed_attempts;
		}
		if (b_ok && (!a_ok || rec_b.bag.generation > best_gen ||
		    (rec_b.bag.generation == best_gen && rec_b.seq > best_seq))) {
			best_gen = rec_b.bag.generation;
			best_seq = rec_b.seq;
			best_slot = kMiniAKSV2SlotMirrorB;
			out->bag = rec_b.bag;
			out->failed_attempts = rec_b.failed_attempts;
		}
		if (s_ok && (best_slot == kMiniAKSV2SlotNone || sys_v2.generation > best_gen)) {
			best_gen = sys_v2.generation;
			best_slot = kMiniAKSV2SlotSystemBagV2;
			out->bag = sys_v2;
			out->failed_attempts = 0;
		}

		out->chosen_slot = best_slot;
		out->highest_seq = (a_ok ? rec_a.seq : 0);
		if (b_ok && rec_b.seq > out->highest_seq) {
			out->highest_seq = rec_b.seq;
		}
		out->needs_mirror_a_repair = (!a_ok || rec_a.bag.generation < best_gen);
		out->needs_mirror_b_repair = (!b_ok || rec_b.bag.generation < best_gen);
		out->needs_marker_write = !in->active_marker_present;
		out->needs_sysbag_save = (!s_ok || sys_v2.generation < best_gen);
		return;
	}

	/* No verified v2 replica. Enforce §6.1 Invariant 3 & §6.2 exception. */
	bool any_sha_intact_v2 = (st_a == kMiniAKSV2ParseBadHmac ||
	    st_b == kMiniAKSV2ParseBadHmac || st_s == kMiniAKSV2ParseBadHmac);
	if (in->active_marker_present || any_sha_intact_v2 || sys_is_v2) {
		out->action = kMiniAKSV2SelectDeviceKeyUnavailable;
		return;
	}
	out->action = kMiniAKSV2SelectUseV1OrMigrate;
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * *
 * Power-Loss-Safe First Migration, Pre-Verify Counter & Passcode Change
 * (§5.5, §6.2, §6.3)
 * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

static inline bool
mini_aks_v2_write_mirror_atomic(const MiniAKSV2StorageOps *io,
    const char *tmp_path, const char *dst_path,
    uint64_t seq, uint32_t failed_attempts,
    const uint8_t v2_wire[kMiniAKSV2BagBlobSize], const uint8_t k_mac[32])
{
	if (io == NULL || io->write_tmp_sync == NULL || io->rename_dir_sync == NULL) {
		return false;
	}
	uint8_t rec[kMiniAKSV2MirrorSize];
	if (!mini_aks_v2_mirror_encode(seq, failed_attempts, v2_wire, k_mac, rec)) {
		return false;
	}
	bool ok = io->write_tmp_sync(io->ctx, tmp_path, rec, sizeof(rec)) &&
	    io->rename_dir_sync(io->ctx, tmp_path, dst_path);
	mini_aks_zero(rec, sizeof(rec));
	return ok;
}

/*
 * §6.2 Steps 2..7: double HWKM derive check, build v2 bag, write mirror A + B,
 * read back and verify full class-key unwrap on both mirrors, write active marker.
 * Returns true only when both mirrors are durable, verified, and marked active.
 */
static inline bool
mini_aks_v2_migrate_first(const MiniAKSV2StorageOps *io, const MiniAKSV2HwkmOps *hwkm,
    const MiniAKSAes256BlockOps *aes, const MiniAKSCallbacks *rng, void *rng_ctx,
    const uint8_t bag_uuid[16], bool has_passcode,
    const uint8_t *passcode, size_t passcode_len, uint32_t iterations,
    bool has_ref_root, const uint8_t *plain_ref_root,
    const char *mirror_a_path, const char *mirror_b_path, const char *marker_path,
    const char *tmp_path,
    MiniAKSV2BagBlob *out_bag, uint64_t *out_seq)
{
	if (io == NULL || hwkm == NULL || aes == NULL || rng == NULL || rng->fill_random == NULL ||
	    hwkm->generate_lt == NULL || hwkm->prepare_and_derive == NULL ||
	    io->read_file == NULL || bag_uuid == NULL ||
	    mirror_a_path == NULL || mirror_b_path == NULL || marker_path == NULL || tmp_path == NULL) {
		return false;
	}

	uint8_t lt_blob[100], sw1[32], sw2[32], k_dev[32], k_mac[32], kek_d[32], kek_p[32];
	uint8_t class_keys[kMiniAKSV2ClassCount][32];
	uint8_t v2_wire[kMiniAKSV2BagBlobSize];
	uint8_t rb_a[kMiniAKSV2MirrorSize], rb_b[kMiniAKSV2MirrorSize];
	uint8_t ver_keys[kMiniAKSV2ClassCount][32], ver_ref[32];
	size_t lt_len = 0, len_a = 0, len_b = 0;
	MiniAKSV2BagBlob bag;
	MiniAKSV2MirrorRecord ma, mb;
	bool ok = false;

	memset(&bag, 0, sizeof(bag));
	memset(&ma, 0, sizeof(ma));
	memset(&mb, 0, sizeof(mb));

	memset(lt_blob, 0, sizeof(lt_blob));
	memset(sw1, 0, sizeof(sw1));
	memset(sw2, 0, sizeof(sw2));
	memset(k_dev, 0, sizeof(k_dev));
	memset(k_mac, 0, sizeof(k_mac));
	memset(kek_d, 0, sizeof(kek_d));
	memset(kek_p, 0, sizeof(kek_p));
	memset(class_keys, 0, sizeof(class_keys));
	memset(v2_wire, 0, sizeof(v2_wire));
	memset(rb_a, 0, sizeof(rb_a));
	memset(rb_b, 0, sizeof(rb_b));
	memset(ver_keys, 0, sizeof(ver_keys));
	memset(ver_ref, 0, sizeof(ver_ref));

	/* Step 2: Generate HWKM blob and verify two independent prepare+derive calls match. */
	if (!hwkm->generate_lt(hwkm->ctx, lt_blob, &lt_len) || lt_len == 0 || lt_len > sizeof(lt_blob) ||
	    mini_aks_v2_is_all_zero(lt_blob, lt_len)) {
		goto out;
	}
	if (!hwkm->prepare_and_derive(hwkm->ctx, lt_blob, lt_len, sw1) ||
	    !hwkm->prepare_and_derive(hwkm->ctx, lt_blob, lt_len, sw2) ||
	    mini_aks_v2_is_all_zero(sw1, sizeof(sw1)) ||
	    !mini_aks_ct_eq(sw1, sw2, sizeof(sw1))) {
		goto out;
	}
	if (!mini_aks_v2_derive_device_keys(sw1, bag_uuid, k_dev, k_mac, kek_d)) {
		goto out;
	}

	/* Step 3: Generate 7 random class keys + 32 B salt and compose v2 bag in RAM. */
	bag.flags = has_passcode ? kMiniAKSV2FlagHasPasscode : 0u;
	bag.generation = 1u;
	memcpy(bag.uuid, bag_uuid, 16u);
	bag.kdf_alg = kMiniAKSV2KdfPbkdf2Sha256;
	bag.iterations = iterations;
	rng->fill_random(rng_ctx, bag.salt, sizeof(bag.salt));
	if (mini_aks_v2_is_all_zero(bag.salt, sizeof(bag.salt))) {
		goto out;
	}
	bag.dev_key_type = kMiniAKSV2DevKeyHwkmV2;
	bag.dev_key_blob_len = (uint32_t)lt_len;
	memcpy(bag.dev_key_blob, lt_blob, lt_len);
	for (size_t c = 0; c < kMiniAKSV2ClassCount; c++) {
		rng->fill_random(rng_ctx, class_keys[c], 32u);
		if (mini_aks_v2_is_all_zero(class_keys[c], 32u)) {
			goto out;
		}
	}
	if (has_passcode) {
		if (!mini_aks_v2_derive_passcode_kek(passcode, passcode_len, bag.salt, iterations, k_dev, kek_p)) {
			goto out;
		}
	}
	if (!mini_aks_v2_wrap_bag_keys(aes, &bag, kek_d, has_passcode ? kek_p : NULL,
	    class_keys, has_ref_root, plain_ref_root)) {
		goto out;
	}
	if (!mini_aks_v2_encode_bag(&bag, k_mac, v2_wire)) {
		goto out;
	}

	/* Steps 4 & 5: Write mirror A (seq=1) and mirror B (seq=2). */
	if (!mini_aks_v2_write_mirror_atomic(io, tmp_path, mirror_a_path, 1u, 0u, v2_wire, k_mac)) {
		goto out;
	}
	if (!mini_aks_v2_write_mirror_atomic(io, tmp_path, mirror_b_path, 2u, 0u, v2_wire, k_mac)) {
		goto out;
	}

	/* Step 6: Read back both mirrors and re-verify full class-key unwrapping. */
	if (!io->read_file(io->ctx, mirror_a_path, rb_a, sizeof(rb_a), &len_a) ||
	    !io->read_file(io->ctx, mirror_b_path, rb_b, sizeof(rb_b), &len_b) ||
	    mini_aks_v2_mirror_decode(rb_a, len_a, k_mac, &ma) != kMiniAKSV2ParseOk ||
	    mini_aks_v2_mirror_decode(rb_b, len_b, k_mac, &mb) != kMiniAKSV2ParseOk) {
		goto out;
	}
	for (int copy = 0; copy < 2; copy++) {
		const MiniAKSV2BagBlob *b = (copy == 0) ? &ma.bag : &mb.bag;
		uint32_t dmask = 0, pmask = 0;
		bool href = false;
		memset(ver_keys, 0, sizeof(ver_keys));
		memset(ver_ref, 0, sizeof(ver_ref));
		if (!mini_aks_v2_unwrap_device_classes(aes, b, kek_d, ver_keys, &dmask, ver_ref, &href)) {
			goto out;
		}
		if (has_passcode) {
			if (!mini_aks_v2_unwrap_passcode_classes(aes, b, kek_p, ver_keys, &pmask, ver_ref, &href)) {
				goto out;
			}
		}
		size_t check_cnt = has_passcode ? kMiniAKSV2ClassCount : (kMiniAKSV2ClassCount - 1u);
		for (size_t c = 0; c < check_cnt; c++) {
			if (!mini_aks_ct_eq(ver_keys[c], class_keys[c], 32u)) {
				goto out;
			}
		}
		if (has_ref_root && (!href || !mini_aks_ct_eq(ver_ref, plain_ref_root, 32u))) {
			goto out;
		}
	}

	/* Step 7: Persist active marker after both mirrors verified. */
	static const uint8_t marker_body[4] = { 'A', 'K', 'S', '2' };
	if (!io->write_tmp_sync(io->ctx, tmp_path, marker_body, sizeof(marker_body)) ||
	    !io->rename_dir_sync(io->ctx, tmp_path, marker_path)) {
		goto out;
	}

	if (out_bag != NULL) {
		*out_bag = bag;
	}
	if (out_seq != NULL) {
		*out_seq = 2u;
	}
	ok = true;

out:
	mini_aks_zero(lt_blob, sizeof(lt_blob));
	mini_aks_zero(sw1, sizeof(sw1));
	mini_aks_zero(sw2, sizeof(sw2));
	mini_aks_zero(k_dev, sizeof(k_dev));
	mini_aks_zero(k_mac, sizeof(k_mac));
	mini_aks_zero(kek_d, sizeof(kek_d));
	mini_aks_zero(kek_p, sizeof(kek_p));
	mini_aks_zero(class_keys, sizeof(class_keys));
	mini_aks_zero(v2_wire, sizeof(v2_wire));
	mini_aks_zero(rb_a, sizeof(rb_a));
	mini_aks_zero(rb_b, sizeof(rb_b));
	mini_aks_zero(ver_keys, sizeof(ver_keys));
	mini_aks_zero(ver_ref, sizeof(ver_ref));
	return ok;
}

/*
 * §5.5 Pre-verify failed-attempt persistence: writes (failed_attempts + 1) to
 * the older-seq mirror BEFORE passcode verification. Fails closed if write fails.
 */
static inline bool
mini_aks_v2_persist_attempt_to_older_mirror(const MiniAKSV2StorageOps *io,
    const char *mirror_a_path, const char *mirror_b_path, const char *tmp_path,
    uint64_t *io_seq, uint32_t new_failed_attempts,
    const MiniAKSV2BagBlob *bag, const uint8_t k_mac[32])
{
	if (io == NULL || io_seq == NULL || bag == NULL || k_mac == NULL) {
		return false;
	}
	uint8_t wire[kMiniAKSV2BagBlobSize];
	if (!mini_aks_v2_encode_bag(bag, k_mac, wire)) {
		return false;
	}
	uint64_t next_seq = (*io_seq) + 1u;
	const char *dst = ((next_seq & 1u) != 0u) ? mirror_a_path : mirror_b_path;
	bool ok = mini_aks_v2_write_mirror_atomic(io, tmp_path, dst, next_seq,
	    new_failed_attempts, wire, k_mac);
	mini_aks_zero(wire, sizeof(wire));
	if (ok) {
		*io_seq = next_seq;
	}
	return ok;
}

/*
 * §6.3 Passcode change: preserves all existing class keys, updates both mirrors
 * (mirror A then mirror B) so old password cannot open either copy once done.
 */
static inline bool
mini_aks_v2_commit_passcode_change_mirrors(const MiniAKSV2StorageOps *io,
    const char *mirror_a_path, const char *mirror_b_path, const char *tmp_path,
    uint64_t *io_seq, const MiniAKSV2BagBlob *new_bag, const uint8_t k_mac[32])
{
	if (io == NULL || io_seq == NULL || new_bag == NULL || k_mac == NULL) {
		return false;
	}
	uint8_t wire[kMiniAKSV2BagBlobSize];
	if (!mini_aks_v2_encode_bag(new_bag, k_mac, wire)) {
		return false;
	}
	uint64_t seq1 = (*io_seq) + 1u;
	bool ok = mini_aks_v2_write_mirror_atomic(io, tmp_path, mirror_a_path, seq1, 0u, wire, k_mac);
	if (ok) {
		*io_seq = seq1;
		uint64_t seq2 = seq1 + 1u;
		ok = mini_aks_v2_write_mirror_atomic(io, tmp_path, mirror_b_path, seq2, 0u, wire, k_mac);
		if (ok) {
			*io_seq = seq2;
		}
	}
	mini_aks_zero(wire, sizeof(wire));
	return ok;
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * *
 * Touch ID (P15 sls=7) Class-Key Retention & Clearing State Machine (§7)
 * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

static inline void
mini_aks_v2_vault_init_boot(MiniAKSV2ClassVault *v, bool has_passcode, bool bio_enrolled,
    const uint8_t dk_key[32], const uint8_t dku_key[32])
{
	mini_aks_v2_vault_zero_all(v);
	v->has_passcode = has_passcode;
	v->locked = has_passcode;
	v->unlocked_since_boot = !has_passcode;
	v->bio_enrolled = bio_enrolled;
	if (dk_key != NULL && dku_key != NULL) {
		memcpy(v->class_keys[mini_aks_v2_class_index(8u)], dk_key, 32u);
		memcpy(v->class_keys[mini_aks_v2_class_index(11u)], dku_key, 32u);
		v->dk_loaded = true;
	}
}

static inline void
mini_aks_v2_vault_on_passcode_unlock(MiniAKSV2ClassVault *v,
    const uint8_t class_keys[kMiniAKSV2ClassCount][32], bool has_akpu,
    bool has_ref_root, const uint8_t *ref_root)
{
	if (v == NULL || class_keys == NULL) {
		return;
	}
	memcpy(v->class_keys, class_keys, sizeof(v->class_keys));
	v->has_akpu = has_akpu;
	v->dk_loaded = true;
	v->ck_loaded = true;
	v->ak_state = kMiniAKSV2KeysAvailable;
	v->locked = false;
	v->unlocked_since_boot = true;
	v->bio_armed = false;
	v->bio_deadline = 0;
	if (has_ref_root && ref_root != NULL) {
		memcpy(v->ref_root, ref_root, 32u);
		v->has_ref_root = true;
	}
}

static inline void
mini_aks_v2_vault_on_lock(MiniAKSV2ClassVault *v, bool bio_allowed)
{
	if (v == NULL || !v->has_passcode) {
		return;
	}
	v->locked = true;
	v->bio_armed = false;
	v->bio_deadline = 0;
	if (v->unlocked_since_boot && v->bio_enrolled && bio_allowed &&
	    v->ak_state == kMiniAKSV2KeysAvailable) {
		/* §7: retain ak/aku/akpu in RAM for Touch ID, refuse wrap/unwrap with 0xE00002E2. */
		v->ak_state = kMiniAKSV2KeysRetained;
	} else {
		/* §7: clear ak/aku/akpu immediately when biometry is not enrolled or disallowed. */
		mini_aks_v2_vault_clear_ak_keys(v);
	}
}

static inline bool
mini_aks_v2_vault_on_bio_match(MiniAKSV2ClassVault *v, uint64_t now_sec, uint32_t ttl_sec)
{
	if (v == NULL || !v->has_passcode || !v->unlocked_since_boot || !v->locked ||
	    !v->bio_enrolled || v->ak_state != kMiniAKSV2KeysRetained || ttl_sec == 0) {
		return false;
	}
	v->bio_armed = true;
	v->bio_deadline = now_sec + ttl_sec;
	/* §7: sls=7 armed still keeps ak_state == Retained until nil-passcode 0x09 consumes it. */
	return true;
}

static inline void
mini_aks_v2_vault_refresh_bio(MiniAKSV2ClassVault *v, uint64_t now_sec)
{
	if (v != NULL && v->bio_armed && now_sec >= v->bio_deadline) {
		/* §7: sls=7 timeout returns to plain locked while preserving Retained keys. */
		v->bio_armed = false;
		v->bio_deadline = 0;
	}
}

static inline bool
mini_aks_v2_vault_consume_bio_unlock(MiniAKSV2ClassVault *v, uint64_t now_sec)
{
	mini_aks_v2_vault_refresh_bio(v, now_sec);
	if (v == NULL || !v->bio_armed || v->ak_state != kMiniAKSV2KeysRetained) {
		return false;
	}
	v->bio_armed = false;
	v->bio_deadline = 0;
	v->locked = false;
	v->ak_state = kMiniAKSV2KeysAvailable;
	return true;
}

/* §7: biometry lockout / enrollment set change / passcode change / max bio age -> clear keys. */
static inline void
mini_aks_v2_vault_revoke_biometry(MiniAKSV2ClassVault *v)
{
	if (v == NULL) {
		return;
	}
	if (v->locked) {
		mini_aks_v2_vault_clear_ak_keys(v);
	} else {
		v->bio_armed = false;
		v->bio_deadline = 0;
	}
}

static inline int32_t
mini_aks_v2_vault_get_class_key(const MiniAKSV2ClassVault *v, uint32_t raw_class,
    const uint8_t **key_out)
{
	uint8_t cls = 0;
	if (key_out != NULL) {
		*key_out = NULL;
	}
	if (v == NULL || !mini_aks_v2_norm_class(raw_class, &cls)) {
		return kMiniAKSReturnBadArgument;
	}
	if (cls == 12u && (!v->has_passcode || !v->has_akpu)) {
		return kMiniAKSReturnNotFound;
	}
	if (cls == 8u || cls == 11u) {
		if (!v->dk_loaded) {
			return kMiniAKSReturnNotFound;
		}
	} else if (cls == 7u || cls == 10u) {
		if (!v->unlocked_since_boot) {
			return kMiniAKSReturnNoPermission;
		}
		if (!v->ck_loaded) {
			return kMiniAKSReturnNotFound;
		}
	} else {
		/* ak (6), aku (9), akpu (12): strictly require Available (Retained & Cleared return 0xE00002E2). */
		if (v->ak_state != kMiniAKSV2KeysAvailable) {
			return kMiniAKSReturnNoPermission;
		}
	}
	if (key_out != NULL) {
		*key_out = v->class_keys[mini_aks_v2_class_index(cls)];
	}
	return kMiniAKSReturnSuccess;
}

#endif /* _IOKIT_MINIAKSV2MIRRORS_H */
