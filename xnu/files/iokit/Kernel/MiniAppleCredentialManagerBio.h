/*
 * MiniAppleCredentialManagerBio.h: biometric credential grant, revocation,
 * policy evaluation, and ACL verification helpers for MiniAppleCredentialManager.
 *
 * Included by MiniAppleCredentialManagerCore.h and kept free of IOKit headers
 * so host unit tests compile and verify every policy path directly.
 */
#ifndef _IOKIT_MINIAPPLECREDENTIALMANAGERBIO_H
#define _IOKIT_MINIAPPLECREDENTIALMANAGERBIO_H

static inline bool
mini_acm_biometry_allowed(const MiniACMCallbacks * cb, void * cb_ctx, bool has_passcode)
{
	if (!has_passcode) {
		return false;
	}
	if (cb != NULL && cb->can_use_biometry != NULL) {
		return cb->can_use_biometry(cb_ctx);
	}
	return true;
}

/*
 * Locate an active ACM context from either a raw 16-byte handle or a wrapped
 * externalized context buffer (<= 256 B) by scanning for a non-zero active handle.
 */
static inline MiniACMContext *
mini_acm_find_ctx_in_ext(MiniACMState * st, const uint8_t * ext_buf, size_t ext_len)
{
	if (st == NULL || ext_buf == NULL || ext_len < kACMHandleSize || ext_len > 256u) {
		return NULL;
	}
	MiniACMContext * ctx = NULL;
	if (!mini_acm_is_zero_handle(ext_buf)) {
		ctx = mini_acm_find_ctx(st, ext_buf);
	}
	if (ctx == NULL && ext_len > kACMHandleSize) {
		for (size_t off = 1u; off + kACMHandleSize <= ext_len; off++) {
			if (!mini_acm_is_zero_handle(ext_buf + off)) {
				ctx = mini_acm_find_ctx(st, ext_buf + off);
				if (ctx != NULL) {
					break;
				}
			}
		}
	}
	return ctx;
}

/*
 * Grant biometric match satisfaction to the active context matching ext_buf.
 */
static inline bool
mini_acm_grant_biometry(MiniACMState * st, const MiniACMCallbacks * cb, void * cb_ctx,
    const uint8_t * ext_buf, size_t ext_len)
{
	if (st == NULL || ext_buf == NULL || ext_len < kACMHandleSize || ext_len > 256u) {
		return false;
	}
	bool has_passcode = (cb != NULL && cb->has_passcode != NULL) ? cb->has_passcode(cb_ctx) : false;
	if (!mini_acm_biometry_allowed(cb, cb_ctx, has_passcode)) {
		return false;
	}
	MiniACMContext * ctx = mini_acm_find_ctx_in_ext(st, ext_buf, ext_len);
	if (ctx == NULL) {
		return false;
	}
	ctx->biometry_matched = true;
	return true;
}

static inline void
mini_acm_clear_all_biometry(MiniACMState * st)
{
	if (st == NULL) {
		return;
	}
	for (size_t i = 0; i < kACMMaxContexts; i++) {
		st->contexts[i].biometry_matched = false;
	}
}

enum {
	kACMBioReqPayloadSize              = 221u, /* 0xdd: +0x14 pbioc(16), +0x34 pbioh(32), +0xac pub(65) */
	kACMPasscodeReqPayloadSize         = 4u,
};

static inline bool
mini_acm_write_passcode_req(uint8_t * dst, size_t cap, size_t * io_off, bool satisfied)
{
	size_t need = 16u + kACMPasscodeReqPayloadSize;
	if (dst == NULL || *io_off > cap || need > cap - *io_off) {
		return false;
	}
	uint8_t * p = dst + *io_off;
	memset(p, 0, need);
	mini_acm_wr32(p + 0, kACMReqPasscodeValidated);
	mini_acm_wr32(p + 4, satisfied ? kACMReqStateSatisfied : kACMReqStateUnsatisfied);
	mini_acm_wr32(p + 8, 1u);
	mini_acm_wr32(p + 12, kACMPasscodeReqPayloadSize);
	*io_off += need;
	return true;
}

static inline bool
mini_acm_write_bio_req(uint8_t * dst, size_t cap, size_t * io_off, bool satisfied,
    const uint8_t * pbioc, size_t pbioc_len, const uint8_t * pbioh, size_t pbioh_len)
{
	size_t need = 16u + kACMBioReqPayloadSize;
	if (dst == NULL || *io_off > cap || need > cap - *io_off) {
		return false;
	}
	uint8_t * p = dst + *io_off;
	memset(p, 0, need);
	mini_acm_wr32(p + 0, kACMReqBiometryMatched);
	mini_acm_wr32(p + 4, satisfied ? kACMReqStateSatisfied : kACMReqStateUnsatisfied);
	mini_acm_wr32(p + 8, 1u);
	mini_acm_wr32(p + 12, kACMBioReqPayloadSize);
	if (pbioc != NULL && pbioc_len == 16u) {
		memcpy(p + 0x14u, pbioc, 16u);
	}
	if (pbioh != NULL && pbioh_len == 32u) {
		memcpy(p + 0x34u, pbioh, 32u);
	}
	*io_off += need;
	return true;
}

/* 23G90 ModuleACM can decode And/Or but only builds compound prompts for KofN.
 * The in-memory payload is 0x58 bytes. Only K and N precede the serialized children. */
static inline bool
mini_acm_write_kofn_header(uint8_t * dst, size_t cap, size_t * io_off, uint32_t required, uint32_t count)
{
	if (dst == NULL || *io_off > cap || 24u > cap - *io_off) {
		return false;
	}
	uint8_t * p = dst + *io_off;
	mini_acm_wr32(p, kACMReqKofN);
	mini_acm_wr32(p + 4, kACMReqStateUnsatisfied);
	mini_acm_wr32(p + 8, 1u);
	mini_acm_wr32(p + 12, 0x58u);
	mini_acm_wr32(p + 16, required);
	mini_acm_wr32(p + 20, count);
	*io_off += 24u;
	return true;
}

static inline bool
mini_acm_write_user_presence_req(uint8_t * dst, size_t cap, size_t * io_off,
    const uint8_t * catacomb_uuid, const uint8_t * db_hash)
{
	return mini_acm_write_kofn_header(dst, cap, io_off, 1u, 2u) &&
	       mini_acm_write_passcode_req(dst, cap, io_off, false) &&
	       mini_acm_write_bio_req(dst, cap, io_off, false, catacomb_uuid, 16u, db_hash, 32u);
}

static inline int32_t
mini_acm_handle_verify_policy(MiniACMState * st, const MiniACMCallbacks * cb, void * cb_ctx,
    const uint8_t * payload, size_t len, uint8_t * out_buf, size_t * io_out_len)
{
	/* SerializeVerifyPolicy: handle[16] + policy\0 (<=129B) + u8 preflight + u32 purpose + params. */
	if (len < kACMHandleSize + 1 + 1 + 4 + 4) {
		return kACMStatusInvalidParam;
	}
	MiniACMContext * ctx = mini_acm_find_ctx(st, payload);
	if (ctx == NULL) {
		return kACMStatusNotFound;
	}

	const char * policy = (const char *)(payload + kACMHandleSize);
	size_t max_pol = len - kACMHandleSize;
	if (max_pol > 129) {
		max_pol = 129;
	}
	size_t pol_len = 0;
	while (pol_len < max_pol && policy[pol_len] != '\0') {
		pol_len++;
	}
	if (pol_len == max_pol) {
		return kACMStatusInvalidParam;
	}
	size_t off = kACMHandleSize + pol_len + 1;
	if (off + 1 + 4 > len) {
		return kACMStatusInvalidParam;
	}
	off += 5;
	if (!mini_acm_skip_params(payload, len, &off)) {
		return kACMStatusInvalidParam;
	}

	bool has_passcode = (cb != NULL && cb->has_passcode != NULL) ? cb->has_passcode(cb_ctx) : false;
	bool bio_allowed = mini_acm_biometry_allowed(cb, cb_ctx, has_passcode);
	bool biometry_only = (strcmp(policy, "DeviceOwnerAuthenticationWithBiometrics") == 0 ||
	    strcmp(policy, "DeviceOwnerAuthenticationWithBiometricsOrCompanion") == 0 ||
	    strcmp(policy, "DeviceOwnerAuthenticationWithBiometricsOrWatch") == 0);
	bool passcode_only = (strcmp(policy, "DeviceOwnerAuthenticationWithPassword") == 0);
	bool is_ratchet_policy = (strcmp(policy, "BiometricRatchetAuthentication") == 0);

	uint32_t satisfied = 0;
	uint32_t req_type = kACMReqPasscodeValidated;

	if (biometry_only) {
		req_type = kACMReqBiometryMatched;
		if (bio_allowed && ctx->biometry_matched) {
			satisfied = 1;
		}
	} else {
		bool has_cred = false;
		bool ok = mini_acm_table_verifies_passcode(ctx->creds, kACMMaxCredsPerCtx, cb, cb_ctx, &has_cred);
		if (!ok) {
			ok = mini_acm_table_verifies_passcode(st->global_creds, kACMMaxGlobalCreds, cb, cb_ctx, &has_cred);
		}
		if (ok) {
			satisfied = 1;
		} else if (!passcode_only && bio_allowed && ctx->biometry_matched) {
			satisfied = 1;
			req_type = kACMReqBiometryMatched;
		} else if (!has_passcode && (is_ratchet_policy || !has_cred)) {
			satisfied = is_ratchet_policy ? 1u : 0u;
		} else if (!passcode_only && !is_ratchet_policy && bio_allowed) {
			req_type = kACMReqKofN;
		}
	}

	size_t req_off = 4u;
	bool written;
	if (req_type == kACMReqPasscodeValidated) {
		written = mini_acm_write_passcode_req(out_buf, *io_out_len, &req_off, satisfied);
	} else {
		uint8_t hash[32] = {};
		const uint8_t * db_hash = (cb != NULL && cb->get_bio_hash != NULL && cb->get_bio_hash(cb_ctx, hash)) ? hash : NULL;
		if (req_type == kACMReqKofN) {
			written = mini_acm_write_user_presence_req(out_buf, *io_out_len, &req_off, NULL, db_hash);
		} else {
			written = mini_acm_write_bio_req(out_buf, *io_out_len, &req_off, satisfied, NULL, 0u, db_hash, sizeof(hash));
		}
	}
	if (!written) {
		return kACMStatusBufferTooSmall;
	}
	mini_acm_wr32(out_buf, satisfied);
	*io_out_len = req_off;
	return kACMStatusSuccess;
}

#endif /* _IOKIT_MINIAPPLECREDENTIALMANAGERBIO_H */
