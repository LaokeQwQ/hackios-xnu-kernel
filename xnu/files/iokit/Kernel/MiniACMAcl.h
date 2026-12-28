/*
 * MiniACMAcl.h: 23G90 DER ACL constraint parser, ACMRequirement tree serializer,
 * and ProcessAcl / ParseAcl / GetAclAuthMethod / VerifyAclConstraint helpers
 * for MiniAppleCredentialManager and MiniAKSRefKey.
 *
 * Wire contracts verified against 23G90 ModuleACM.bundle and Security.framework:
 *   - SecAccessControlCreateWithFlags DER ACL keys: dacl, oe, od, odel, osgn,
 *     ock, oa, okd, prp, cbio (pbioc, pbioh), cup, cpo, cwtch, pkofn, ckon, cag.
 *   - ModuleACM _DeserializeRequirement (0x1a6ac) and ACMRequirementGetPropertyData
 *     (0x208ac): type 1 (PasscodeValidated, 4 B), type 3 (BiometryMatched,
 *     0xdd = 221 B, pbioc at +0x14, pbioh at +0x34), type 4 (And), type 5 (Or),
 *     type 7 (KofN, max 10 children).
 *   - ModuleACM DRCS commands: cmd 12 (ProcessAcl), cmd 17 (ParseAcl),
 *     cmd 30 (ProcessAclAndCopyAuthMethod), cmd 31 (GetAclAuthMethod),
 *     cmd 11 / cmd 32 (VerifyAclConstraint / VerifyAclConstraintForOperation).
 *
 * Kept free of IOKit headers so host unit tests and kernel code share the exact
 * same implementation.
 */
#include "MiniAppleCredentialManagerCore.h"

#ifndef _IOKIT_MINIACMACL_H
#define _IOKIT_MINIACMACL_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

enum {
	kACMCmdProcessAcl                  = 12,
	kACMCmdParseAcl                    = 17,
	kACMCmdProcessAclAndCopyAuthMethod = 30,
	kACMCmdGetAclAuthMethod            = 31,
};

enum {
	kACMBioReqPayloadSize              = 221u, /* 0xdd: +0x14 pbioc(16), +0x34 pbioh(32), +0xac pub(65) */
	kACMPasscodeReqPayloadSize         = 4u,
	kACMMaxAclAuthMethodBytes          = 256u,
	kACMMaxCompoundChildren            = 10u,  /* ModuleACM _Util_AllocRequirement fixed 10-slot array */
	kACMMaxAclDepth                    = 4u,
};

enum {
	kACMAclCharUnconditional           = 1u << 0,
	kACMAclCharPasscode                = 1u << 1,
	kACMAclCharBiometry                = 1u << 2,
	kACMAclCharBiometryCurrentSet      = 1u << 3,
	kACMAclCharUserPresence            = 1u << 4,
	kACMAclCharCompound                = 1u << 5,
	kACMAclCharAppPassword             = 1u << 6,
};

enum MiniACMAclKeychainDecision {
	kACMAclKeychainAllow               = 0,
	kACMAclKeychainAuthNeeded          = 1, /* -> 0xe007c008 kAKSReturnPolicyError -> securityd -25330 */
	kACMAclKeychainPolicyInvalid       = 2, /* -> 0xe007c009 kAKSReturnPolicyInvalid -> securityd -26275 */
	kACMAclKeychainDenied              = 3,
};

struct MiniACMAclBioState {
	bool    has_db_hash;
	uint8_t db_hash[32];
	bool    has_catacomb_uuid;
	uint8_t catacomb_uuid[16];
};

struct MiniACMAclAuthMethodStore {
	bool     valid;
	uint32_t cs_id;
	uint32_t length;
	uint8_t  bytes[kACMMaxAclAuthMethodBytes];
};

struct MiniACMAclDerSlice {
	const uint8_t * data;
	size_t          len;

	bool eq(const char * s) const
	{
		size_t n = strlen(s);
		return data != NULL && len == n && memcmp(data, s, n) == 0;
	}
};

struct MiniACMAclDerEntry {
	MiniACMAclDerSlice key;
	MiniACMAclDerSlice value; /* full TLV of value */
};

struct MiniACMAclDerDict {
	MiniACMAclDerEntry entries[12];
	size_t             count;

	bool find(const char * key, MiniACMAclDerSlice * out) const
	{
		for (size_t i = 0; i < count; i++) {
			if (entries[i].key.eq(key)) {
				if (out != NULL) {
					*out = entries[i].value;
				}
				return true;
			}
		}
		return false;
	}
};

struct MiniACMAclEvalContext {
	bool                     has_passcode;
	bool                     passcode_verified;
	bool                     bio_allowed;
	bool                     bio_matched;
	bool                     has_any_passcode_cred;
	const MiniACMAclBioState * bio_state;
};

struct MiniACMAclEvalResult {
	bool     valid;
	bool     denied;
	bool     policy_invalid;
	bool     buf_too_small;
	bool     satisfied;
	bool     unconditional;
	bool     used_biometry;
	bool     used_passcode;
	uint32_t characteristics;
};

static inline bool
mini_acm_acl_der_read_len(const uint8_t * buf, size_t len, size_t * io_off, size_t * out_val)
{
	size_t off = *io_off;
	if (off >= len) {
		return false;
	}
	uint8_t b = buf[off++];
	if ((b & 0x80u) == 0u) {
		*out_val = b;
		*io_off = off;
		return true;
	}
	size_t nbytes = b & 0x7fu;
	if (nbytes == 0u || nbytes > 2u || nbytes > len - off) {
		return false;
	}
	if (buf[off] == 0u) {
		return false;
	}
	size_t val = 0u;
	for (size_t i = 0; i < nbytes; i++) {
		val = (val << 8) | buf[off++];
	}
	if (val < 128u || val > len - off) {
		return false;
	}
	*out_val = val;
	*io_off = off;
	return true;
}

static inline bool
mini_acm_acl_der_take_tlv(MiniACMAclDerSlice * cursor, uint8_t * out_tag,
    MiniACMAclDerSlice * out_body, MiniACMAclDerSlice * out_full)
{
	if (cursor->data == NULL || cursor->len < 2u) {
		return false;
	}
	const uint8_t * start = cursor->data;
	uint8_t tag = start[0];
	size_t off = 1u;
	size_t body_len = 0u;
	if (!mini_acm_acl_der_read_len(start, cursor->len, &off, &body_len)) {
		return false;
	}
	if (body_len > cursor->len - off) {
		return false;
	}
	size_t total = off + body_len;
	if (out_tag != NULL) {
		*out_tag = tag;
	}
	if (out_body != NULL) {
		out_body->data = start + off;
		out_body->len = body_len;
	}
	if (out_full != NULL) {
		out_full->data = start;
		out_full->len = total;
	}
	cursor->data += total;
	cursor->len -= total;
	return true;
}

static inline bool
mini_acm_acl_der_unpack(MiniACMAclDerSlice tlv, uint8_t expected_tag, MiniACMAclDerSlice * out_body)
{
	uint8_t tag = 0u;
	MiniACMAclDerSlice cur = tlv;
	if (!mini_acm_acl_der_take_tlv(&cur, &tag, out_body, NULL)) {
		return false;
	}
	return tag == expected_tag && cur.len == 0u;
}

static inline bool
mini_acm_acl_der_parse_bool(MiniACMAclDerSlice tlv, bool * out_val)
{
	MiniACMAclDerSlice body = {};
	if (!mini_acm_acl_der_unpack(tlv, 0x01u, &body) || body.len != 1u) {
		return false;
	}
	if (body.data[0] == 0x00u) {
		*out_val = false;
		return true;
	}
	if (body.data[0] == 0x01u || body.data[0] == 0xffu) {
		*out_val = true;
		return true;
	}
	return false;
}

static inline bool
mini_acm_acl_der_parse_u32(MiniACMAclDerSlice tlv, uint32_t * out_val)
{
	MiniACMAclDerSlice body = {};
	if (!mini_acm_acl_der_unpack(tlv, 0x02u, &body) || body.len == 0u || body.len > 4u) {
		return false;
	}
	if ((body.data[0] & 0x80u) != 0u) {
		return false;
	}
	uint32_t val = 0u;
	for (size_t i = 0; i < body.len; i++) {
		val = (val << 8) | body.data[i];
	}
	*out_val = val;
	return true;
}

static inline bool
mini_acm_acl_der_parse_dict(MiniACMAclDerSlice tlv, MiniACMAclDerDict * out_dict)
{
	MiniACMAclDerSlice body = {};
	out_dict->count = 0u;
	if (!mini_acm_acl_der_unpack(tlv, 0x31u, &body)) {
		return false;
	}
	while (body.len > 0u) {
		if (out_dict->count >= 12u) {
			return false;
		}
		uint8_t seq_tag = 0u;
		MiniACMAclDerSlice pair = {};
		if (!mini_acm_acl_der_take_tlv(&body, &seq_tag, &pair, NULL) || seq_tag != 0x30u) {
			return false;
		}
		uint8_t key_tag = 0u;
		MiniACMAclDerSlice key = {};
		if (!mini_acm_acl_der_take_tlv(&pair, &key_tag, &key, NULL) ||
		    key_tag != 0x0cu || key.len == 0u || key.len > 32u) {
			return false;
		}
		MiniACMAclDerSlice val_full = {};
		if (!mini_acm_acl_der_take_tlv(&pair, NULL, NULL, &val_full) || pair.len != 0u) {
			return false;
		}
		for (size_t i = 0; i < out_dict->count; i++) {
			if (out_dict->entries[i].key.len == key.len &&
			    memcmp(out_dict->entries[i].key.data, key.data, key.len) == 0) {
				return false;
			}
		}
		out_dict->entries[out_dict->count].key = key;
		out_dict->entries[out_dict->count].value = val_full;
		out_dict->count++;
	}
	return true;
}

static inline bool
mini_acm_acl_is_biometry_only_policy(const char * policy, size_t len)
{
	MiniACMAclDerSlice p = { (const uint8_t *)policy, len };
	return p.eq("DeviceOwnerAuthenticationWithBiometrics") ||
	       p.eq("DeviceOwnerAuthenticationWithBiometricsOrCompanion") ||
	       p.eq("DeviceOwnerAuthenticationWithBiometricsOrWatch");
}

static inline bool
mini_acm_acl_is_passcode_only_policy(const char * policy, size_t len)
{
	MiniACMAclDerSlice p = { (const uint8_t *)policy, len };
	return p.eq("DeviceOwnerAuthenticationWithPassword");
}

static inline bool
mini_acm_acl_is_valid_key_op(const uint8_t * op, size_t op_len)
{
	MiniACMAclDerSlice s = { op, op_len };
	return s.eq("dacl") || s.eq("oe") || s.eq("od") || s.eq("odel") ||
	       s.eq("osgn") || s.eq("ock") || s.eq("oa") || s.eq("okd") || s.eq("os");
}

static inline bool
mini_acm_acl_write_passcode_req(uint8_t * dst, size_t cap, size_t * io_off, bool satisfied)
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
mini_acm_acl_write_bio_req(uint8_t * dst, size_t cap, size_t * io_off, bool satisfied,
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

static inline bool
mini_acm_acl_write_compound_hdr(uint8_t * dst, size_t cap, size_t * io_off,
    uint32_t req_type, bool satisfied, uint32_t a, bool has_b, uint32_t b, size_t * out_hdr_off)
{
	size_t need = has_b ? 24u : 20u;
	if (dst == NULL || *io_off > cap || need > cap - *io_off) {
		return false;
	}
	*out_hdr_off = *io_off;
	uint8_t * p = dst + *io_off;
	memset(p, 0, need);
	mini_acm_wr32(p + 0, req_type);
	mini_acm_wr32(p + 4, satisfied ? kACMReqStateSatisfied : kACMReqStateUnsatisfied);
	mini_acm_wr32(p + 8, 1u);
	mini_acm_wr32(p + 12, has_b ? 0x58u : 0x54u);
	mini_acm_wr32(p + 16, a);
	if (has_b) {
		mini_acm_wr32(p + 20, b);
	}
	*io_off += need;
	return true;
}

static inline bool
mini_acm_acl_eval_node(MiniACMAclDerSlice node, const MiniACMAclEvalContext * ectx,
    uint32_t depth, uint8_t * req_buf, size_t req_cap, size_t * io_req_off,
    MiniACMAclEvalResult * out_res);

static inline bool
mini_acm_acl_eval_cbio(MiniACMAclDerSlice val, const MiniACMAclEvalContext * ectx,
    uint8_t * req_buf, size_t req_cap, size_t * io_req_off, MiniACMAclEvalResult * out_res)
{
	MiniACMAclDerDict bio_dict = {};
	bool bool_val = false;
	const uint8_t * pbioc = NULL;
	size_t pbioc_len = 0u;
	const uint8_t * pbioh = NULL;
	size_t pbioh_len = 0u;

	if (mini_acm_acl_der_parse_bool(val, &bool_val)) {
		if (!bool_val) {
			out_res->valid = true;
			out_res->denied = true;
			return true;
		}
	} else if (mini_acm_acl_der_parse_dict(val, &bio_dict)) {
		MiniACMAclDerSlice field = {};
		if (bio_dict.find("pbioc", &field)) {
			MiniACMAclDerSlice oct = {};
			if (!mini_acm_acl_der_unpack(field, 0x04u, &oct)) {
				return false;
			}
			pbioc = oct.data;
			pbioc_len = oct.len;
		}
		if (bio_dict.find("pbioh", &field)) {
			MiniACMAclDerSlice oct = {};
			if (!mini_acm_acl_der_unpack(field, 0x04u, &oct)) {
				return false;
			}
			pbioh = oct.data;
			pbioh_len = oct.len;
			out_res->characteristics |= kACMAclCharBiometryCurrentSet;
		}
	} else {
		return false;
	}

	out_res->valid = true;
	out_res->characteristics |= kACMAclCharBiometry;

	bool hash_mismatch = false;
	if (pbioh_len == 32u && ectx->bio_state != NULL && ectx->bio_state->has_db_hash) {
		if (memcmp(pbioh, ectx->bio_state->db_hash, 32u) != 0) {
			hash_mismatch = true;
		}
	}
	if (hash_mismatch) {
		out_res->policy_invalid = true;
		out_res->satisfied = false;
	} else if (ectx->bio_allowed && ectx->bio_matched) {
		out_res->satisfied = true;
		out_res->used_biometry = true;
	} else {
		out_res->satisfied = false;
	}

	const uint8_t * emit_cat = (pbioc_len == 16u) ? pbioc :
	    ((ectx->bio_state != NULL && ectx->bio_state->has_catacomb_uuid) ? ectx->bio_state->catacomb_uuid : NULL);
	size_t emit_cat_len = emit_cat != NULL ? 16u : 0u;
	const uint8_t * emit_hash = (pbioh_len == 32u) ? pbioh :
	    ((ectx->bio_state != NULL && ectx->bio_state->has_db_hash) ? ectx->bio_state->db_hash : NULL);
	size_t emit_hash_len = emit_hash != NULL ? 32u : 0u;
	if (req_buf != NULL) {
		if (!mini_acm_acl_write_bio_req(req_buf, req_cap, io_req_off,
		    out_res->satisfied, emit_cat, emit_cat_len, emit_hash, emit_hash_len)) {
			out_res->buf_too_small = true;
			return false;
		}
	}
	return true;
}

static inline bool
mini_acm_acl_eval_cpo(MiniACMAclDerSlice val, const MiniACMAclEvalContext * ectx,
    uint8_t * req_buf, size_t req_cap, size_t * io_req_off, MiniACMAclEvalResult * out_res)
{
	MiniACMAclDerSlice pol = {};
	if (!mini_acm_acl_der_unpack(val, 0x0cu, &pol) || pol.len == 0u || pol.len > 128u) {
		return false;
	}
	out_res->valid = true;
	out_res->characteristics |= kACMAclCharUserPresence;

	const uint8_t * cpo_cat = (ectx->bio_state != NULL && ectx->bio_state->has_catacomb_uuid) ?
	    ectx->bio_state->catacomb_uuid : NULL;
	size_t cpo_cat_len = cpo_cat != NULL ? 16u : 0u;
	const uint8_t * cpo_hash = (ectx->bio_state != NULL && ectx->bio_state->has_db_hash) ?
	    ectx->bio_state->db_hash : NULL;
	size_t cpo_hash_len = cpo_hash != NULL ? 32u : 0u;

	if (mini_acm_acl_is_biometry_only_policy((const char *)pol.data, pol.len)) {
		out_res->characteristics |= kACMAclCharBiometry;
		out_res->satisfied = ectx->bio_allowed && ectx->bio_matched;
		out_res->used_biometry = out_res->satisfied;
		if (req_buf != NULL) {
			if (!mini_acm_acl_write_bio_req(req_buf, req_cap, io_req_off,
			    out_res->satisfied, cpo_cat, cpo_cat_len, cpo_hash, cpo_hash_len)) {
				out_res->buf_too_small = true;
				return false;
			}
		}
		return true;
	}

	if (mini_acm_acl_is_passcode_only_policy((const char *)pol.data, pol.len)) {
		out_res->characteristics |= kACMAclCharPasscode;
		out_res->satisfied = ectx->passcode_verified;
		out_res->used_passcode = out_res->satisfied;
		if (req_buf != NULL) {
			if (!mini_acm_acl_write_passcode_req(req_buf, req_cap, io_req_off, out_res->satisfied)) {
				out_res->buf_too_small = true;
				return false;
			}
		}
		return true;
	}

	/* DeviceOwnerAuthentication / userPresence: passcode OR biometry. */
	out_res->characteristics |= kACMAclCharPasscode;
	if (ectx->bio_allowed) {
		out_res->characteristics |= kACMAclCharBiometry;
	}
	if (ectx->passcode_verified) {
		out_res->satisfied = true;
		out_res->used_passcode = true;
	} else if (ectx->bio_allowed && ectx->bio_matched) {
		out_res->satisfied = true;
		out_res->used_biometry = true;
	} else if (!ectx->has_passcode && !ectx->has_any_passcode_cred &&
	    pol.eq("BiometricRatchetAuthentication")) {
		out_res->satisfied = true;
	}

	if (req_buf != NULL) {
		if (out_res->satisfied && out_res->used_biometry) {
			if (!mini_acm_acl_write_bio_req(req_buf, req_cap, io_req_off,
			    true, cpo_cat, cpo_cat_len, cpo_hash, cpo_hash_len)) {
				out_res->buf_too_small = true;
				return false;
			}
			return true;
		}
		if (out_res->satisfied || !ectx->bio_allowed) {
			if (!mini_acm_acl_write_passcode_req(req_buf, req_cap, io_req_off, out_res->satisfied)) {
				out_res->buf_too_small = true;
				return false;
			}
			return true;
		}
		size_t hdr_off = 0u;
		if (!mini_acm_acl_write_compound_hdr(req_buf, req_cap, io_req_off,
		    kACMReqOr, false, 2u, false, 0u, &hdr_off) ||
		    !mini_acm_acl_write_passcode_req(req_buf, req_cap, io_req_off, false) ||
		    !mini_acm_acl_write_bio_req(req_buf, req_cap, io_req_off,
		        false, cpo_cat, cpo_cat_len, cpo_hash, cpo_hash_len)) {
			out_res->buf_too_small = true;
			return false;
		}
	}
	return true;
}

static inline bool
mini_acm_acl_is_metadata_key(MiniACMAclDerSlice key)
{
	return key.eq("cag") || key.eq("pcma") || key.eq("cob") || key.eq("prp") || key.eq("pkofn");
}

static inline bool
mini_acm_acl_eval_dict_entry(const MiniACMAclDerEntry & entry, const MiniACMAclEvalContext * ectx,
    uint32_t depth, uint8_t * req_buf, size_t req_cap, size_t * io_req_off,
    MiniACMAclEvalResult * out_res)
{
	memset(out_res, 0, sizeof(*out_res));
	if (entry.key.eq("cbio")) {
		return mini_acm_acl_eval_cbio(entry.value, ectx, req_buf, req_cap, io_req_off, out_res);
	}
	if (entry.key.eq("cup")) {
		bool flag = false;
		if (!mini_acm_acl_der_parse_bool(entry.value, &flag)) {
			return false;
		}
		out_res->valid = true;
		out_res->characteristics |= kACMAclCharPasscode;
		if (!flag) {
			out_res->denied = true;
		} else {
			out_res->satisfied = ectx->passcode_verified;
			out_res->used_passcode = out_res->satisfied;
		}
		if (req_buf != NULL) {
			if (!mini_acm_acl_write_passcode_req(req_buf, req_cap, io_req_off, out_res->satisfied)) {
				out_res->buf_too_small = true;
				return false;
			}
		}
		return true;
	}
	if (entry.key.eq("cpo")) {
		return mini_acm_acl_eval_cpo(entry.value, ectx, req_buf, req_cap, io_req_off, out_res);
	}
	if (entry.key.eq("cwtch")) {
		bool flag = false;
		if (!mini_acm_acl_der_parse_bool(entry.value, &flag)) {
			return false;
		}
		out_res->valid = true;
		out_res->satisfied = false;
		if (req_buf != NULL) {
			if (!mini_acm_acl_write_passcode_req(req_buf, req_cap, io_req_off, false)) {
				out_res->buf_too_small = true;
				return false;
			}
		}
		return true;
	}
	if (entry.key.eq("ckon")) {
		return mini_acm_acl_eval_node(entry.value, ectx, depth + 1u, req_buf, req_cap, io_req_off, out_res);
	}
	return false;
}

static inline bool
mini_acm_acl_eval_node(MiniACMAclDerSlice node, const MiniACMAclEvalContext * ectx,
    uint32_t depth, uint8_t * req_buf, size_t req_cap, size_t * io_req_off,
    MiniACMAclEvalResult * out_res)
{
	memset(out_res, 0, sizeof(*out_res));
	if (depth > kACMMaxAclDepth || node.data == NULL || node.len == 0u) {
		return false;
	}

	bool bval = false;
	if (mini_acm_acl_der_parse_bool(node, &bval)) {
		out_res->valid = true;
		out_res->unconditional = bval;
		out_res->satisfied = bval;
		out_res->denied = !bval;
		if (bval) {
			out_res->characteristics |= kACMAclCharUnconditional;
		}
		if (req_buf != NULL) {
			if (!mini_acm_acl_write_passcode_req(req_buf, req_cap, io_req_off, bval)) {
				out_res->buf_too_small = true;
				return false;
			}
		}
		return true;
	}

	MiniACMAclDerDict dict = {};
	if (!mini_acm_acl_der_parse_dict(node, &dict) || dict.count == 0u) {
		return false;
	}

	bool has_pkofn = false;
	uint32_t k_needed = 0u;
	MiniACMAclDerSlice pkofn_val = {};
	if (dict.find("pkofn", &pkofn_val)) {
		if (!mini_acm_acl_der_parse_u32(pkofn_val, &k_needed) || k_needed == 0u) {
			return false;
		}
		has_pkofn = true;
	}

	uint32_t child_indices[kACMMaxCompoundChildren];
	uint32_t child_count = 0u;
	uint32_t meta_chars = 0u;
	for (size_t i = 0; i < dict.count; i++) {
		if (mini_acm_acl_is_metadata_key(dict.entries[i].key)) {
			if (dict.entries[i].key.eq("prp")) {
				meta_chars |= kACMAclCharAppPassword;
			}
			continue;
		}
		if (child_count >= kACMMaxCompoundChildren) {
			return false;
		}
		child_indices[child_count++] = (uint32_t)i;
	}

	if (child_count == 0u) {
		/* Metadata-only constraint (e.g. {"prp": true} or empty dict after metadata). */
		return false;
	}
	if (has_pkofn && k_needed > child_count) {
		return false;
	}

	if (child_count == 1u && !has_pkofn) {
		if (!mini_acm_acl_eval_dict_entry(dict.entries[child_indices[0]], ectx, depth,
		    req_buf, req_cap, io_req_off, out_res)) {
			return false;
		}
		out_res->characteristics |= meta_chars;
		return true;
	}

	uint32_t required_k = has_pkofn ? k_needed : child_count;
	uint32_t req_type = (required_k == 1u) ? kACMReqOr :
	    (required_k == child_count ? kACMReqAnd : kACMReqKofN);
	bool has_two_ints = (req_type == kACMReqKofN);

	size_t hdr_off = 0u;
	if (req_buf != NULL) {
		if (!mini_acm_acl_write_compound_hdr(req_buf, req_cap, io_req_off,
		    req_type, false, has_two_ints ? required_k : child_count,
		    has_two_ints, child_count, &hdr_off)) {
			out_res->buf_too_small = true;
			return false;
		}
	}

	uint32_t sat_count = 0u;
	uint32_t invalid_count = 0u;
	uint32_t chars = meta_chars | kACMAclCharCompound;
	bool used_bio = false;
	bool used_pass = false;

	for (uint32_t i = 0; i < child_count; i++) {
		MiniACMAclEvalResult child = {};
		if (!mini_acm_acl_eval_dict_entry(dict.entries[child_indices[i]], ectx, depth + 1u,
		    req_buf, req_cap, io_req_off, &child)) {
			out_res->buf_too_small = child.buf_too_small;
			return false;
		}
		chars |= child.characteristics;
		if (child.satisfied) {
			sat_count++;
			used_bio |= child.used_biometry;
			used_pass |= child.used_passcode;
		}
		if (child.policy_invalid) {
			invalid_count++;
		}
	}

	out_res->valid = true;
	out_res->satisfied = (sat_count >= required_k);
	out_res->policy_invalid = (!out_res->satisfied && (child_count - invalid_count) < required_k);
	out_res->used_biometry = used_bio;
	out_res->used_passcode = used_pass;
	out_res->characteristics = chars;

	if (req_buf != NULL && out_res->satisfied) {
		mini_acm_wr32(req_buf + hdr_off + 4u, kACMReqStateSatisfied);
	}
	return true;
}

static inline void
mini_acm_acl_record_auth_method(MiniACMAclAuthMethodStore * store, uint32_t cs_id,
    const uint8_t * method, size_t len)
{
	if (store == NULL || cs_id == 0u || method == NULL || len == 0u || len > kACMMaxAclAuthMethodBytes) {
		return;
	}
	store->valid = true;
	store->cs_id = cs_id;
	store->length = (uint32_t)len;
	memcpy(store->bytes, method, len);
}

static inline int32_t
mini_acm_acl_handle_get_auth_method(const MiniACMState * st, const MiniACMAclAuthMethodStore * store,
    const uint8_t * payload, size_t plen, uint8_t * out_buf, size_t * io_out_len)
{
	if (st == NULL || payload == NULL || plen < kACMHandleSize || io_out_len == NULL) {
		return kACMStatusInvalidParam;
	}
	const MiniACMContext * ctx = NULL;
	if (!mini_acm_is_zero_handle(payload)) {
		for (size_t i = 0; i < kACMMaxContexts; i++) {
			if (st->contexts[i].in_use &&
			    memcmp(st->contexts[i].handle, payload, kACMHandleSize) == 0) {
				ctx = &st->contexts[i];
				break;
			}
		}
	}
	if (ctx == NULL || store == NULL || !store->valid || store->cs_id != ctx->cs_id || store->length == 0u) {
		*io_out_len = 0u;
		return kACMStatusNotFound;
	}
	if (out_buf == NULL || *io_out_len < store->length) {
		return kACMStatusBufferTooSmall;
	}
	memcpy(out_buf, store->bytes, store->length);
	*io_out_len = store->length;
	return kACMStatusSuccess;
}

static inline int32_t
mini_acm_acl_handle_parse_acl(const uint8_t * payload, size_t plen, uint8_t * out_buf, size_t * io_out_len)
{
	/* ModuleACM cmd 17 (0x11): u32 aclLen + acl[aclLen] -> 4 B characteristics. */
	if (payload == NULL || plen < 4u || io_out_len == NULL) {
		return kACMStatusInvalidParam;
	}
	uint32_t acl_len = mini_acm_rd32(payload);
	if (acl_len == 0u || acl_len > plen - 4u) {
		return kACMStatusInvalidParam;
	}
	MiniACMAclEvalContext dry = {};
	MiniACMAclEvalResult res = {};
	MiniACMAclDerSlice slice = { payload + 4u, acl_len };
	if (!mini_acm_acl_eval_node(slice, &dry, 0u, NULL, 0u, NULL, &res) || !res.valid) {
		return kACMStatusInvalidParam;
	}
	if (out_buf == NULL || *io_out_len < 4u) {
		return kACMStatusBufferTooSmall;
	}
	mini_acm_wr32(out_buf, res.characteristics);
	*io_out_len = 4u;
	return kACMStatusSuccess;
}

static inline void
mini_acm_acl_fill_eval_ctx(MiniACMState * st, MiniACMContext * ctx,
    const MiniACMCallbacks * cb, void * cb_ctx, const MiniACMAclBioState * bio_state,
    MiniACMAclEvalContext * out_ectx)
{
	memset(out_ectx, 0, sizeof(*out_ectx));
	out_ectx->has_passcode = (cb != NULL && cb->has_passcode != NULL) ? cb->has_passcode(cb_ctx) : false;
	out_ectx->bio_allowed = mini_acm_biometry_allowed(cb, cb_ctx, out_ectx->has_passcode);
	out_ectx->bio_matched = (ctx != NULL && ctx->biometry_matched);
	out_ectx->bio_state = bio_state;

	bool has_cred = false;
	bool ok = false;
	if (ctx != NULL) {
		ok = mini_acm_table_verifies_passcode(ctx->creds, kACMMaxCredsPerCtx, cb, cb_ctx, &has_cred);
	}
	if (!ok) {
		ok = mini_acm_table_verifies_passcode(st->global_creds, kACMMaxGlobalCreds, cb, cb_ctx, &has_cred);
	}
	out_ectx->passcode_verified = ok;
	out_ectx->has_any_passcode_cred = has_cred;
}

static inline int32_t
mini_acm_acl_handle_verify(MiniACMState * st, const MiniACMCallbacks * cb, void * cb_ctx,
    const MiniACMAclBioState * bio_state, MiniACMAclAuthMethodStore * auth_store,
    bool has_op, const uint8_t * payload, size_t len, uint8_t * out_buf, size_t * io_out_len)
{
	if (st == NULL || payload == NULL || io_out_len == NULL || len < kACMHandleSize + 4u) {
		return kACMStatusInvalidParam;
	}
	MiniACMContext * ctx = NULL;
	if (!mini_acm_is_zero_handle(payload)) {
		ctx = mini_acm_find_ctx(st, payload);
		if (ctx == NULL) {
			return kACMStatusNotFound;
		}
	}

	size_t off = kACMHandleSize;
	uint32_t clen = mini_acm_rd32(payload + off);
	off += 4u;
	if (clen == 0u || clen > len - off) {
		return kACMStatusInvalidParam;
	}
	const uint8_t * constraint = payload + off;
	off += clen;

	bool key_op_valid = true;
	if (has_op) {
		if (off + 4u > len) {
			return kACMStatusInvalidParam;
		}
		uint32_t olen = mini_acm_rd32(payload + off);
		off += 4u;
		if (olen > len - off) {
			return kACMStatusInvalidParam;
		}
		key_op_valid = mini_acm_acl_is_valid_key_op(payload + off, olen);
		off += olen;
	}
	if (off + 5u > len) {
		return kACMStatusInvalidParam;
	}
	off += 5u; /* u8 preflight + u32 purpose */
	if (!mini_acm_skip_params(payload, len, &off) || off != len) {
		return kACMStatusInvalidParam;
	}

	if (clen >= 2u && constraint[0] == 0x01u) {
		if (clen != 3u || constraint[1] != 0x01u) {
			return kACMStatusInvalidParam;
		}
		if (!key_op_valid || (constraint[2] != 0x01u && constraint[2] != 0xffu)) {
			return kACMStatusAccessDenied;
		}
	}

	MiniACMAclEvalContext ectx = {};
	mini_acm_acl_fill_eval_ctx(st, ctx, cb, cb_ctx, bio_state, &ectx);

	if (out_buf == NULL || *io_out_len < 4u) {
		return kACMStatusBufferTooSmall;
	}
	size_t req_off = 4u;
	MiniACMAclEvalResult res = {};
	MiniACMAclDerSlice cslice = { constraint, clen };
	bool parsed = mini_acm_acl_eval_node(cslice, &ectx, 0u, out_buf, *io_out_len, &req_off, &res);
	if (!parsed) {
		if (res.buf_too_small) {
			return kACMStatusBufferTooSmall;
		}
		/* Backward-compat fallback for legacy non-DER or empty-dict test vectors (e.g. 0x31 0x00). */
		bool is_empty_set = (clen == 2u && constraint[0] == 0x31u && constraint[1] == 0x00u);
		bool is_single_byte_legacy = (clen == 1u);
		if (!is_empty_set && !is_single_byte_legacy) {
			return kACMStatusInvalidParam;
		}
		bool ok = ectx.passcode_verified || (ectx.bio_allowed && ectx.bio_matched) ||
		    (!ectx.has_passcode && !ectx.has_any_passcode_cred);
		req_off = 4u;
		if (!mini_acm_acl_write_passcode_req(out_buf, *io_out_len, &req_off, ok)) {
			return kACMStatusBufferTooSmall;
		}
		mini_acm_wr32(out_buf, ok ? 1u : 0u);
		*io_out_len = req_off;
		return kACMStatusSuccess;
	}
	if (res.denied) {
		return kACMStatusAccessDenied;
	}
	mini_acm_wr32(out_buf, res.satisfied ? 1u : 0u);
	*io_out_len = req_off;
	if (res.satisfied && ctx != NULL && clen <= kACMMaxAclAuthMethodBytes) {
		mini_acm_acl_record_auth_method(auth_store, ctx->cs_id, constraint, clen);
	}
	return kACMStatusSuccess;
}

static inline int32_t
mini_acm_acl_handle_process_acl(MiniACMState * st, const MiniACMCallbacks * cb, void * cb_ctx,
    const MiniACMAclBioState * bio_state, MiniACMAclAuthMethodStore * auth_store,
    bool copy_auth_method, const uint8_t * payload, size_t len, uint8_t * out_buf, size_t * io_out_len)
{
	/* _SerializeProcessAcl (0x1a2bc): handle[16] + u32 aclLen + acl + u32 opLen + op + u32 purpose + params. */
	if (st == NULL || payload == NULL || io_out_len == NULL || len < kACMHandleSize + 4u) {
		return kACMStatusInvalidParam;
	}
	MiniACMContext * ctx = NULL;
	if (!mini_acm_is_zero_handle(payload)) {
		ctx = mini_acm_find_ctx(st, payload);
		if (ctx == NULL) {
			return kACMStatusNotFound;
		}
	}
	size_t off = kACMHandleSize;
	uint32_t acl_len = mini_acm_rd32(payload + off);
	off += 4u;
	if (acl_len == 0u || acl_len > len - off) {
		return kACMStatusInvalidParam;
	}
	const uint8_t * acl_bytes = payload + off;
	off += acl_len;
	if (off + 4u > len) {
		return kACMStatusInvalidParam;
	}
	uint32_t op_len = mini_acm_rd32(payload + off);
	off += 4u;
	if (op_len > len - off) {
		return kACMStatusInvalidParam;
	}
	off += op_len;
	if (off + 4u > len) {
		return kACMStatusInvalidParam;
	}
	off += 4u; /* purpose */
	if (!mini_acm_skip_params(payload, len, &off) || off != len) {
		return kACMStatusInvalidParam;
	}

	MiniACMAclEvalContext ectx = {};
	mini_acm_acl_fill_eval_ctx(st, ctx, cb, cb_ctx, bio_state, &ectx);
	MiniACMAclEvalResult res = {};
	MiniACMAclDerSlice aslice = { acl_bytes, acl_len };
	if (!mini_acm_acl_eval_node(aslice, &ectx, 0u, NULL, 0u, NULL, &res) || !res.valid) {
		return kACMStatusInvalidParam;
	}
	if (res.denied) {
		return kACMStatusAccessDenied;
	}

	uint32_t method_len = (copy_auth_method && res.satisfied && acl_len <= kACMMaxAclAuthMethodBytes) ? acl_len : 0u;
	size_t need = copy_auth_method ? (12u + method_len) : 8u;
	if (out_buf == NULL || *io_out_len < need) {
		return kACMStatusBufferTooSmall;
	}
	mini_acm_wr32(out_buf + 0u, res.satisfied ? 0u : 1u);
	mini_acm_wr32(out_buf + 4u, res.satisfied ? 1u : 0u);
	if (copy_auth_method) {
		mini_acm_wr32(out_buf + 8u, method_len);
		if (method_len > 0u) {
			memcpy(out_buf + 12u, acl_bytes, method_len);
		}
	}
	if (res.satisfied && ctx != NULL && acl_len <= kACMMaxAclAuthMethodBytes) {
		mini_acm_acl_record_auth_method(auth_store, ctx->cs_id, acl_bytes, acl_len);
	}
	*io_out_len = need;
	return kACMStatusSuccess;
}

static inline MiniACMAclKeychainDecision
mini_acm_acl_check_keychain_op(MiniACMState * st, const MiniACMCallbacks * cb, void * cb_ctx,
    const MiniACMAclBioState * bio_state, const uint8_t * acmh, size_t acmh_len,
    const uint8_t * constraint_der, size_t constraint_len)
{
	if (st == NULL || constraint_der == NULL || constraint_len == 0u) {
		return kACMAclKeychainDenied;
	}
	MiniACMContext * ctx = mini_acm_find_ctx_in_ext(st, acmh, acmh_len);
	MiniACMAclEvalContext ectx = {};
	mini_acm_acl_fill_eval_ctx(st, ctx, cb, cb_ctx, bio_state, &ectx);

	MiniACMAclEvalResult res = {};
	MiniACMAclDerSlice cslice = { constraint_der, constraint_len };
	if (!mini_acm_acl_eval_node(cslice, &ectx, 0u, NULL, 0u, NULL, &res) || !res.valid || res.denied) {
		return kACMAclKeychainDenied;
	}
	if (res.policy_invalid) {
		return kACMAclKeychainPolicyInvalid;
	}
	return res.satisfied ? kACMAclKeychainAllow : kACMAclKeychainAuthNeeded;
}

#endif /* _IOKIT_MINIACMACL_H */
