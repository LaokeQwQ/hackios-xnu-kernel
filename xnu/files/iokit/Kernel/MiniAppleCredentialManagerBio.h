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

static inline void
mini_acm_fill_bio_req_bytes(uint8_t * req_hdr, uint32_t state,
    const MiniACMCallbacks * cb, void * cb_ctx)
{
	memset(req_hdr, 0, 16u + 221u);
	mini_acm_wr32(req_hdr + 0u, kACMReqBiometryMatched);
	mini_acm_wr32(req_hdr + 4u, state);
	mini_acm_wr32(req_hdr + 8u, 1u);
	mini_acm_wr32(req_hdr + 12u, 221u);
	if (cb != NULL && cb->get_bio_hash != NULL) {
		/* ModuleACM ACMRequirementGetPropertyData(req, 301) reads 32B pbioh at req + 0x34. */
		uint8_t bio_hash[32] = {};
		if (cb->get_bio_hash(cb_ctx, bio_hash)) {
			memcpy(req_hdr + 0x34u, bio_hash, sizeof(bio_hash));
		}
	}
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
	uint32_t req_payload_len = 4;
	bool emit_or_bio = false;

	if (biometry_only) {
		req_type = kACMReqBiometryMatched;
		req_payload_len = 221;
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
			req_payload_len = 221;
		} else if (!has_passcode && (is_ratchet_policy || !has_cred)) {
			satisfied = is_ratchet_policy ? 1u : 0u;
		} else if (!passcode_only && !is_ratchet_policy && bio_allowed) {
			emit_or_bio = true;
		}
	}

	if (emit_or_bio) {
		/* Compound Or(PasscodeValidated, BiometryMatched): 4 + 20 + 20 + 237 = 281 B. */
		size_t need = 4u + 20u + 20u + (16u + 221u);
		if (out_buf == NULL || *io_out_len < need) {
			return kACMStatusBufferTooSmall;
		}
		memset(out_buf, 0, need);
		mini_acm_wr32(out_buf + 0u, 0u);
		mini_acm_wr32(out_buf + 4u, kACMReqOr);
		mini_acm_wr32(out_buf + 8u, kACMReqStateUnsatisfied);
		mini_acm_wr32(out_buf + 12u, 1u);
		mini_acm_wr32(out_buf + 16u, 0x54u);
		mini_acm_wr32(out_buf + 20u, 2u);
		/* Child 0: PasscodeValidated (Unsatisfied) */
		uint8_t * c0 = out_buf + 24u;
		mini_acm_wr32(c0 + 0u, kACMReqPasscodeValidated);
		mini_acm_wr32(c0 + 4u, kACMReqStateUnsatisfied);
		mini_acm_wr32(c0 + 8u, 1u);
		mini_acm_wr32(c0 + 12u, 4u);
		/* Child 1: BiometryMatched (Unsatisfied, with pbioh at +0x34) */
		mini_acm_fill_bio_req_bytes(out_buf + 44u, kACMReqStateUnsatisfied, cb, cb_ctx);
		*io_out_len = need;
		return kACMStatusSuccess;
	}

	size_t need = 4u + 16u + (size_t)req_payload_len;
	if (out_buf == NULL || *io_out_len < need) {
		return kACMStatusBufferTooSmall;
	}
	memset(out_buf, 0, need);
	mini_acm_wr32(out_buf + 0, satisfied);
	uint32_t state = satisfied ? kACMReqStateSatisfied : kACMReqStateUnsatisfied;
	if (req_type == kACMReqBiometryMatched) {
		mini_acm_fill_bio_req_bytes(out_buf + 4u, state, cb, cb_ctx);
	} else {
		mini_acm_wr32(out_buf + 4, req_type);
		mini_acm_wr32(out_buf + 8, state);
		mini_acm_wr32(out_buf + 12, 1u);
		mini_acm_wr32(out_buf + 16, req_payload_len);
	}
	*io_out_len = need;
	return kACMStatusSuccess;
}

#endif /* _IOKIT_MINIAPPLECREDENTIALMANAGERBIO_H */
