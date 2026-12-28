#!/usr/bin/env python3
"""Host ASan+UBSan and real XNU 12377 syntax tests for MiniACMAcl.h + MiniAKSRefAcl.h.

Exercises the end-to-end 23G90 Alipay / WeChat Touch ID payment Keychain + ACM contract:
  - SecAccessControlCreateWithFlags DER ACLs (dacl, oe, od, odel, osgn, ock, cbio/pbioc/pbioh,
    cup, cpo, cwtch, pkofn OR/AND/KofN, prp).
  - ModuleACM ACMRequirement serialization (type 1 Passcode 4B, type 3 Biometry 221B with
    pbioc at +0x14 and pbioh at +0x34, type 7 KofN for all compound requirements).
  - ModuleACM DRCS commands: cmd 12 (ProcessAcl), cmd 17 (ParseAcl),
    cmd 30 (ProcessAclAndCopyAuthMethod), cmd 31 (GetAclAuthMethod),
    cmd 11 / cmd 32 (VerifyAclConstraint / VerifyAclConstraintForOperation).
  - MiniAKSRefAcl key classes bc = 6..12 (ak, ck, dk, aku, cku, dku, akpu),
    23G90 securityd error codes (0xe007c008 PolicyError -> -25330 errSecAuthNeeded,
    0xe007c009 PolicyInvalid -> -26275 errSecDecode, 0xe00002e2 NoPermission -> -25308),
    multi-byte DER length (>127B / >255B), pbioh enrollment-set invalidation,
    and bit-for-bit legacy bc == 10 compatibility with MiniAKSRefKey.h.
"""

from pathlib import Path
import json
import os
import subprocess
import sys
import tempfile

KERNEL_ROOT = Path(__file__).resolve().parents[2]
INC_DIR = KERNEL_ROOT / "xnu/files/iokit/Kernel"

HARNESS = r'''
#include <assert.h>
#include <CommonCrypto/CommonCryptor.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <vector>

#include "MiniAppleKeyStoreCore.h"
#include "MiniAKSRefKey.h"
#include "MiniAppleCredentialManagerCore.h"
#include "MiniACMAcl.h"
#include "MiniAKSRefAcl.h"

using Buffer = std::vector<uint8_t>;

static Buffer der_len(size_t n) {
	if (n < 128) return { (uint8_t)n };
	if (n <= 255) return { 0x81, (uint8_t)n };
	return { 0x82, (uint8_t)(n >> 8), (uint8_t)(n & 0xff) };
}

static Buffer tlv(uint8_t tag, const Buffer & value) {
	Buffer out{tag};
	Buffer l = der_len(value.size());
	out.insert(out.end(), l.begin(), l.end());
	out.insert(out.end(), value.begin(), value.end());
	return out;
}

static Buffer der_str(const char * s) {
	return tlv(0x0c, Buffer(s, s + strlen(s)));
}

static Buffer der_bool(bool v) {
	return { 0x01, 0x01, (uint8_t)(v ? 0x01 : 0x00) };
}

static Buffer der_u8(uint8_t v) {
	return { 0x02, 0x01, v };
}

static Buffer der_dict(std::initializer_list<std::pair<const char *, Buffer>> fields) {
	Buffer body;
	for (const auto & f : fields) {
		Buffer pair = der_str(f.first);
		pair.insert(pair.end(), f.second.begin(), f.second.end());
		Buffer seq = tlv(0x30, pair);
		body.insert(body.end(), seq.begin(), seq.end());
	}
	return tlv(0x31, body);
}

struct Env {
	bool has_passcode;
	const char * passcode;
	uint32_t rng_seq;
	bool bio_allowed;
	MiniACMState * acm;
	MiniACMAclBioState * bio_state;
};

static bool cb_has_passcode(void * ctx) { return ((Env *)ctx)->has_passcode; }
static bool cb_verify_passcode(void * ctx, const uint8_t * s, size_t n) {
	Env * e = (Env *)ctx;
	if (!e->has_passcode) return n == 0;
	return n == strlen(e->passcode) && memcmp(s, e->passcode, n) == 0;
}
static void cb_fill_random(void * ctx, uint8_t * buf, size_t len) {
	static uint32_t fallback_seq = 1;
	uint32_t seq = ctx ? ++((Env *)ctx)->rng_seq : ++fallback_seq;
	for (size_t i = 0; i < len; i++) buf[i] = (uint8_t)((seq * 17u + i) & 0xffu);
}
static void cb_log_unknown(void *, uint8_t, uint32_t, size_t) {}
static bool cb_can_use_biometry(void * ctx) { return ((Env *)ctx)->bio_allowed; }

static const MiniACMCallbacks kACMCB = {
	cb_has_passcode, cb_verify_passcode, cb_fill_random, cb_log_unknown, cb_can_use_biometry
};
static const MiniAKSCallbacks kAKSCB = { cb_fill_random };

static bool host_ctr(const uint8_t * key, const uint8_t * iv, MiniAKSRefAcl::Bytes input, uint8_t * output) {
	CCCryptorRef cipher = nullptr;
	assert(CCCryptorCreateWithMode(kCCEncrypt, kCCModeCTR, kCCAlgorithmAES, ccNoPadding,
	    iv, key, 32, nullptr, 0, 0, kCCModeOptionCTR_BE, &cipher) == kCCSuccess);
	size_t bytes = 0;
	assert(CCCryptorUpdate(cipher, input.data, input.len, output, input.len, &bytes) == kCCSuccess);
	CCCryptorRelease(cipher);
	return bytes == input.len;
}

static MiniACMAclKeychainDecision kc_verify_cb(void * ctx, const uint8_t * acmh, size_t acmh_len,
    const uint8_t * c_der, size_t c_len) {
	Env * e = (Env *)ctx;
	return mini_acm_acl_check_keychain_op(e->acm, &kACMCB, e, e->bio_state, acmh, acmh_len, c_der, c_len);
}

static Buffer build_verify_acl(const uint8_t handle[16], const Buffer & constraint, const char * op) {
	Buffer p(16 + 4 + constraint.size() + (op ? 4 + strlen(op) : 0) + 1 + 4 + 4, 0);
	size_t off = 0;
	memcpy(p.data() + off, handle, 16); off += 16;
	mini_acm_wr32(p.data() + off, (uint32_t)constraint.size()); off += 4;
	memcpy(p.data() + off, constraint.data(), constraint.size()); off += constraint.size();
	if (op) {
		mini_acm_wr32(p.data() + off, (uint32_t)strlen(op)); off += 4;
		memcpy(p.data() + off, op, strlen(op)); off += strlen(op);
	}
	p[off++] = 0; /* preflight */
	mini_acm_wr32(p.data() + off, 0); off += 4; /* purpose */
	mini_acm_wr32(p.data() + off, 0); off += 4; /* 0 params */
	assert(off == p.size());
	return p;
}

static Buffer build_process_acl(const uint8_t handle[16], const Buffer & acl, const char * op) {
	Buffer p(16 + 4 + acl.size() + 4 + strlen(op) + 4 + 4, 0);
	size_t off = 0;
	memcpy(p.data() + off, handle, 16); off += 16;
	mini_acm_wr32(p.data() + off, (uint32_t)acl.size()); off += 4;
	memcpy(p.data() + off, acl.data(), acl.size()); off += acl.size();
	mini_acm_wr32(p.data() + off, (uint32_t)strlen(op)); off += 4;
	memcpy(p.data() + off, op, strlen(op)); off += strlen(op);
	mini_acm_wr32(p.data() + off, 0); off += 4; /* purpose */
	mini_acm_wr32(p.data() + off, 0); off += 4; /* 0 params */
	assert(off == p.size());
	return p;
}

static void test_end_to_end_alipay_wechat_biometry_current_set(void) {
	MiniACMState acm;
	mini_acm_init(&acm);
	MiniACMAclAuthMethodStore auth_store = {};
	MiniACMAclBioState bio_state = {};
	bio_state.has_db_hash = true;
	bio_state.has_catacomb_uuid = true;
	for (size_t i = 0; i < 32; i++) bio_state.db_hash[i] = (uint8_t)(0x40 + i);
	for (size_t i = 0; i < 16; i++) bio_state.catacomb_uuid[i] = (uint8_t)(0x90 + i);

	Env env = { true, "246810", 1, true, &acm, &bio_state };
	MiniACMContext * ctx = mini_acm_alloc_ctx(&acm, &kACMCB, &env);
	assert(ctx != NULL);

	Buffer pbioc(bio_state.catacomb_uuid, bio_state.catacomb_uuid + 16);
	Buffer pbioh(bio_state.db_hash, bio_state.db_hash + 32);
	Buffer cbio_cur = der_dict({{"cbio", der_dict({{"pbioc", tlv(0x04, pbioc)}, {"pbioh", tlv(0x04, pbioh)}})}});
	Buffer external = der_dict({{"acl", der_dict({{"oe", der_bool(true)}, {"od", cbio_cur}, {"odel", der_bool(true)}})}});
	assert(external.size() > 80 && external.size() < MiniAKSRefAcl::kMaxExternalBytes);

	uint8_t root[32];
	for (size_t i = 0; i < 32; i++) root[i] = (uint8_t)(0xa5 ^ i);

	MiniAKSRefAcl::BagAvailability bag = { true, true, false, true };
	uint8_t out[MiniAKSRefAcl::kMaxReplyBytes];
	auto aks_call = [&](const Buffer & wire, Buffer * reply_out) -> int32_t {
		MiniAKSRefAcl::Request req = {};
		int32_t st = req.parse({ wire.data(), wire.size() });
		if (st != 0) return st;
		MiniAKSRefAcl::Writer w = { out, sizeof(out), 0 };
		st = MiniAKSRefAcl::process(req, bag, root, kAKSCB, host_ctr, kc_verify_cb, &env, w);
		if (st == 0 && reply_out != nullptr) reply_out->assign(out, out + w.used);
		return st;
	};

	/* 1. SecItemAdd: bc=12 (akpu = WhenPasscodeSetThisDeviceOnly) + biometryCurrentSet (>127B blob). */
	Buffer create_req = der_dict({
		{"acmh", tlv(0x04, Buffer(ctx->handle, ctx->handle + 16))},
		{"bc", der_u8(MiniAKSRefAcl::kClassAKPU)},
		{"ed", external},
		{"kt", der_u8(0)},
		{"o", der_str("oc")},
	});
	Buffer rk_blob;
	assert(aks_call(create_req, &rk_blob) == 0);
	assert(rk_blob.size() > 160); /* proves multi-byte DER length (0x81) serialization */

	/* Encrypt payment token with oe=true (no bio needed to store/encrypt). */
	Buffer token(32, 0x5c);
	Buffer cipher;
	assert(aks_call(der_dict({{"rk", rk_blob}, {"o", der_str("oe")}, {"d", tlv(0x04, token)}}), &cipher) == 0);

	/* 2. SecItemCopyMatching BEFORE Touch ID match -> MUST return 0xe007c008 (errSecAuthNeeded -25330)! */
	Buffer decrypt_req = der_dict({
		{"acmh", tlv(0x04, Buffer(ctx->handle, ctx->handle + 16))},
		{"rk", rk_blob},
		{"o", der_str("od")},
		{"d", cipher},
	});
	Buffer plain;
	assert(aks_call(decrypt_req, &plain) == MiniAKSRefAcl::kReturnPolicyError);

	/* 3. ModuleACM calls cmd 32 VerifyAclConstraintForOp -> unsatisfied kACMReqBiometryMatched (221B)! */
	Buffer v32 = build_verify_acl(ctx->handle, cbio_cur, "od");
	uint8_t acm_resp[1024];
	size_t acm_olen = sizeof(acm_resp);
	assert(mini_acm_acl_handle_verify(&acm, &kACMCB, &env, &bio_state, &auth_store, true,
	    v32.data(), v32.size(), acm_resp, &acm_olen) == kACMStatusSuccess);
	assert(acm_olen == 4u + 16u + kACMBioReqPayloadSize);
	assert(mini_acm_rd32(acm_resp + 0) == 0u);
	assert(mini_acm_rd32(acm_resp + 4) == kACMReqBiometryMatched);
	assert(mini_acm_rd32(acm_resp + 8) == kACMReqStateUnsatisfied);
	assert(mini_acm_rd32(acm_resp + 16) == kACMBioReqPayloadSize);
	/* Verify exact ModuleACM property offsets: prop 300 (+0x14 pbioc 16B) & prop 301 (+0x34 pbioh 32B). */
	assert(memcmp(acm_resp + 4u + 0x14u, bio_state.catacomb_uuid, 16u) == 0);
	assert(memcmp(acm_resp + 4u + 0x34u, bio_state.db_hash, 32u) == 0);

	/* Buffer-too-small on cmd 32 MUST return kACMStatusBufferTooSmall (-20), not InvalidParam (-3). */
	acm_olen = 32u;
	assert(mini_acm_acl_handle_verify(&acm, &kACMCB, &env, &bio_state, &auth_store, true,
	    v32.data(), v32.size(), acm_resp, &acm_olen) == kACMStatusBufferTooSmall);

	/* cmd 31 GetAclAuthMethod before satisfaction returns -7 (kACMStatusNotFound -> LA -1008, not -3!). */
	acm_olen = sizeof(acm_resp);
	assert(mini_acm_acl_handle_get_auth_method(&acm, &auth_store, ctx->handle, 16u,
	    acm_resp, &acm_olen) == kACMStatusNotFound);

	/* 4. biometrickitd matches finger -> grants biometry to ctx handle -> cmd 32 & cmd 31 succeed! */
	assert(mini_acm_grant_biometry(&acm, &kACMCB, &env, ctx->handle, 16u));
	acm_olen = sizeof(acm_resp);
	assert(mini_acm_acl_handle_verify(&acm, &kACMCB, &env, &bio_state, &auth_store, true,
	    v32.data(), v32.size(), acm_resp, &acm_olen) == kACMStatusSuccess);
	assert(mini_acm_rd32(acm_resp + 0) == 1u);
	assert(mini_acm_rd32(acm_resp + 4) == kACMReqBiometryMatched);
	assert(mini_acm_rd32(acm_resp + 8) == kACMReqStateSatisfied);

	acm_olen = sizeof(acm_resp);
	assert(mini_acm_acl_handle_get_auth_method(&acm, &auth_store, ctx->handle, 16u,
	    acm_resp, &acm_olen) == kACMStatusSuccess);
	assert(acm_olen == cbio_cur.size() && memcmp(acm_resp, cbio_cur.data(), cbio_cur.size()) == 0);

	/* 5. securityd retries aks_ref_key_decrypt with authenticated acmh -> decrypts exact token! */
	assert(aks_call(decrypt_req, &plain) == 0);
	assert(plain == tlv(0x04, token));

	/* 6. New finger added -> bio_state.db_hash changes -> MUST fail 0xe007c009 (kAKSReturnPolicyInvalid)! */
	bio_state.db_hash[0] ^= 0xffu;
	assert(aks_call(decrypt_req, &plain) == MiniAKSRefAcl::kReturnPolicyInvalid);

	/* Meanwhile biometryAny (no pbioh) still succeeds after enrollment change! */
	Buffer cbio_any = der_dict({{"cbio", der_dict({{"pbioc", tlv(0x04, pbioc)}})}});
	Buffer ext_any = der_dict({{"acl", der_dict({{"oe", der_bool(true)}, {"od", cbio_any}})}});
	Buffer rk_any, ciph_any, pl_any;
	assert(aks_call(der_dict({{"bc", der_u8(MiniAKSRefAcl::kClassAKU)}, {"ed", ext_any},
	    {"kt", der_u8(0)}, {"o", der_str("oc")}}), &rk_any) == 0);
	assert(aks_call(der_dict({{"rk", rk_any}, {"o", der_str("oe")}, {"d", tlv(0x04, token)}}), &ciph_any) == 0);
	assert(aks_call(der_dict({{"acmh", tlv(0x04, Buffer(ctx->handle, ctx->handle + 16))},
	    {"rk", rk_any}, {"o", der_str("od")}, {"d", ciph_any}}), &pl_any) == 0);
	assert(pl_any == tlv(0x04, token));
}

static void test_compound_requirements_and_acm_commands(void) {
	MiniACMState acm;
	mini_acm_init(&acm);
	MiniACMAclAuthMethodStore auth_store = {};
	Env env = { true, "123456", 5, true, &acm, nullptr };
	MiniACMContext * ctx = mini_acm_alloc_ctx(&acm, &kACMCB, &env);
	assert(ctx != NULL);

	uint8_t resp[1024];
	size_t olen;

	/* User presence and policy 2 use the same one-of-two prompt. */
	Buffer c_up = der_dict({{"cpo", der_str("DeviceOwnerAuthentication")}});
	Buffer v_up = build_verify_acl(ctx->handle, c_up, "od");
	olen = sizeof(resp);
	assert(mini_acm_acl_handle_verify(&acm, &kACMCB, &env, nullptr, &auth_store, true,
	    v_up.data(), v_up.size(), resp, &olen) == kACMStatusSuccess);
	assert(mini_acm_rd32(resp + 0) == 0u);
	assert(olen == 285 && mini_acm_rd32(resp + 4) == kACMReqKofN);
	assert(mini_acm_rd32(resp + 16) == 0x58 && mini_acm_rd32(resp + 20) == 1u && mini_acm_rd32(resp + 24) == 2u);
	assert(mini_acm_rd32(resp + 28) == kACMReqPasscodeValidated);
	assert(mini_acm_rd32(resp + 48) == kACMReqBiometryMatched);

	/* Command 11 has no operation field. Its implicit AND must retain the nested one-of-two choice. */
	Buffer nested = der_dict({{"ckon", c_up}, {"cup", der_bool(true)}});
	Buffer v11 = build_verify_acl(ctx->handle, nested, nullptr);
	olen = sizeof(resp);
	assert(mini_acm_acl_handle_verify(&acm, &kACMCB, &env, nullptr, &auth_store, false,
	    v11.data(), v11.size(), resp, &olen) == kACMStatusSuccess);
	assert(olen == 4 + 24 + 281 + 20 && mini_acm_rd32(resp) == 0u);
	assert(mini_acm_rd32(resp + 4) == kACMReqKofN && mini_acm_rd32(resp + 20) == 2u && mini_acm_rd32(resp + 24) == 2u);
	assert(mini_acm_rd32(resp + 28) == kACMReqKofN && mini_acm_rd32(resp + 44) == 1u && mini_acm_rd32(resp + 48) == 2u);
	assert(mini_acm_rd32(resp + 28 + 281) == kACMReqPasscodeValidated);

	/* Biometry OR DevicePasscode: {"pkofn": 1, "cbio": {"pbioc": b""}, "cup": true} */
	Buffer c_or = der_dict({{"pkofn", der_u8(1)}, {"cbio", der_dict({{"pbioc", tlv(0x04, {})}})}, {"cup", der_bool(true)}});
	Buffer v_or = build_verify_acl(ctx->handle, c_or, "od");
	olen = sizeof(resp);
	assert(mini_acm_acl_handle_verify(&acm, &kACMCB, &env, nullptr, &auth_store, true,
	    v_or.data(), v_or.size(), resp, &olen) == kACMStatusSuccess);
	assert(mini_acm_rd32(resp) == 0u && mini_acm_rd32(resp + 4) == kACMReqKofN);
	assert(mini_acm_rd32(resp + 20) == 1u && mini_acm_rd32(resp + 24) == 2u);

	/* Biometry AND DevicePasscode: {"pkofn": 2, "cbio": ..., "cup": true} -> requires BOTH! */
	Buffer c_and = der_dict({{"pkofn", der_u8(2)}, {"cbio", der_dict({{"pbioc", tlv(0x04, {})}})}, {"cup", der_bool(true)}});
	assert(mini_acm_grant_biometry(&acm, &kACMCB, &env, ctx->handle, 16u));
	/* Only bio matched -> OR succeeds, AND still unsatisfied! */
	olen = sizeof(resp);
	assert(mini_acm_acl_handle_verify(&acm, &kACMCB, &env, nullptr, &auth_store, true,
	    v_or.data(), v_or.size(), resp, &olen) == kACMStatusSuccess && mini_acm_rd32(resp) == 1u);
	Buffer v_and = build_verify_acl(ctx->handle, c_and, "od");
	olen = sizeof(resp);
	assert(mini_acm_acl_handle_verify(&acm, &kACMCB, &env, nullptr, &auth_store, true,
	    v_and.data(), v_and.size(), resp, &olen) == kACMStatusSuccess);
	assert(mini_acm_rd32(resp) == 0u && mini_acm_rd32(resp + 4) == kACMReqKofN);
	assert(mini_acm_rd32(resp + 20) == 2u && mini_acm_rd32(resp + 24) == 2u);
	assert(mini_acm_rd32(resp + 28) == kACMReqBiometryMatched && mini_acm_rd32(resp + 32) == kACMReqStateSatisfied);
	assert(mini_acm_rd32(resp + 265) == kACMReqPasscodeValidated && mini_acm_rd32(resp + 269) == kACMReqStateUnsatisfied);

	/* Add verified passcode -> AND now succeeds! */
	assert(mini_acm_store_cred(ctx->creds, kACMMaxCredsPerCtx, kACMCredTypePassphrase, 0,
	    kACMScopeContext, (const uint8_t *)"123456", 6) == kACMStatusSuccess);
	olen = sizeof(resp);
	assert(mini_acm_acl_handle_verify(&acm, &kACMCB, &env, nullptr, &auth_store, true,
	    v_and.data(), v_and.size(), resp, &olen) == kACMStatusSuccess && mini_acm_rd32(resp) == 1u);

	/* KofN (2-of-3): emits type 7 with k=2, n=3 */
	Buffer c_kofn = der_dict({
		{"pkofn", der_u8(2)},
		{"cbio", der_dict({{"pbioc", tlv(0x04, {})}})},
		{"cup", der_bool(true)},
		{"cwtch", der_bool(true)},
	});
	Buffer v_kofn = build_verify_acl(ctx->handle, c_kofn, "od");
	olen = sizeof(resp);
	assert(mini_acm_acl_handle_verify(&acm, &kACMCB, &env, nullptr, &auth_store, true,
	    v_kofn.data(), v_kofn.size(), resp, &olen) == kACMStatusSuccess);
	assert(mini_acm_rd32(resp + 0) == 1u);
	assert(mini_acm_rd32(resp + 4) == kACMReqKofN);
	assert(mini_acm_rd32(resp + 20) == 2u && mini_acm_rd32(resp + 24) == 3u);

	/* cmd 17 ParseAcl */
	Buffer p17(4 + c_or.size());
	mini_acm_wr32(p17.data(), (uint32_t)c_or.size());
	memcpy(p17.data() + 4, c_or.data(), c_or.size());
	olen = sizeof(resp);
	assert(mini_acm_acl_handle_parse_acl(p17.data(), p17.size(), resp, &olen) == kACMStatusSuccess);
	assert(olen == 4u);
	uint32_t ch = mini_acm_rd32(resp);
	assert((ch & kACMAclCharBiometry) && (ch & kACMAclCharPasscode) && (ch & kACMAclCharCompound));

	/* cmd 12 ProcessAcl & cmd 30 ProcessAclAndCopyAuthMethod */
	Buffer p12 = build_process_acl(ctx->handle, c_or, "od");
	olen = sizeof(resp);
	assert(mini_acm_acl_handle_process_acl(&acm, &kACMCB, &env, nullptr, &auth_store, false,
	    p12.data(), p12.size(), resp, &olen) == kACMStatusSuccess);
	assert(olen == 8u && mini_acm_rd32(resp + 0) == 0u && mini_acm_rd32(resp + 4) == 1u);

	olen = sizeof(resp);
	assert(mini_acm_acl_handle_process_acl(&acm, &kACMCB, &env, nullptr, &auth_store, true,
	    p12.data(), p12.size(), resp, &olen) == kACMStatusSuccess);
	assert(olen == 12u + c_or.size() && mini_acm_rd32(resp + 8) == c_or.size());
	assert(memcmp(resp + 12, c_or.data(), c_or.size()) == 0);

	/* Biometry-only policies (including iOS 26 OrCompanion) */
	assert(mini_acm_acl_is_biometry_only_policy("DeviceOwnerAuthenticationWithBiometrics", 39));
	assert(mini_acm_acl_is_biometry_only_policy("DeviceOwnerAuthenticationWithBiometricsOrCompanion", 50));
	assert(mini_acm_acl_is_biometry_only_policy("DeviceOwnerAuthenticationWithBiometricsOrWatch", 46));
	assert(!mini_acm_acl_is_biometry_only_policy("DeviceOwnerAuthentication", 25));
}

static void test_key_classes_and_legacy_compatibility(void) {
	/* 1. All 7 key classes (bc = 6..12) obey lock/BFU/passcode gates. */
	MiniAKSRefAcl::BagAvailability bfu = { true, true, true, false };
	MiniAKSRefAcl::BagAvailability locked_afu = { true, true, true, true };
	MiniAKSRefAcl::BagAvailability unlocked_nopass = { true, false, false, true };
	MiniAKSRefAcl::BagAvailability unlocked_pass = { true, true, false, true };

	assert(!MiniAKSRefAcl::classAccessible(MiniAKSRefAcl::kClassAK, bfu));
	assert(!MiniAKSRefAcl::classAccessible(MiniAKSRefAcl::kClassAK, locked_afu));
	assert(MiniAKSRefAcl::classAccessible(MiniAKSRefAcl::kClassAK, unlocked_nopass));
	assert(!MiniAKSRefAcl::classAccessible(MiniAKSRefAcl::kClassCK, bfu));
	assert(MiniAKSRefAcl::classAccessible(MiniAKSRefAcl::kClassCK, locked_afu));
	assert(MiniAKSRefAcl::classAccessible(MiniAKSRefAcl::kClassDK, bfu));
	assert(MiniAKSRefAcl::classAccessible(MiniAKSRefAcl::kClassDKU, bfu));
	assert(!MiniAKSRefAcl::classAccessible(MiniAKSRefAcl::kClassAKPU, unlocked_nopass));
	assert(!MiniAKSRefAcl::classAccessible(MiniAKSRefAcl::kClassAKPU, locked_afu));
	assert(MiniAKSRefAcl::classAccessible(MiniAKSRefAcl::kClassAKPU, unlocked_pass));

	/* 2. Bit-for-bit compatibility: bc=10 domain ("HKRK-v1:bag0:cku:sym") matches pre-Wave-3 layout! */
	uint8_t root[32], leg_out[MiniAKSRefAcl::kMaxReplyBytes], new_out[MiniAKSRefAcl::kMaxReplyBytes];
	for (size_t i = 0; i < 32; i++) root[i] = (uint8_t)(0x33 + i);
	Buffer ext = der_dict({{"acl", der_dict({{"dacl", der_bool(true)}})}});
	Buffer create = der_dict({{"bc", der_u8(10)}, {"ed", ext}, {"kt", der_u8(0)}, {"o", der_str("oc")}});
	MiniAKSRef::Request lreq = {};
	assert(lreq.parse({ create.data(), create.size() }) == 0);
	MiniAKSRef::Writer lw = { leg_out, sizeof(leg_out), 0 };
	assert(MiniAKSRef::process(lreq, locked_afu, root, kAKSCB, host_ctr, nullptr, nullptr, lw) == 0);
	Buffer legacy_blob(leg_out, leg_out + lw.used);

	/* Verify domain tag byte-for-byte for bc=10 matches legacy "HKRK-v1:bag0:cku:sym" (with NUL). */
	uint8_t dom[32] = {};
	static const uint8_t want_dom[] = "HKRK-v1:bag0:cku:sym";
	assert(MiniAKSRefAcl::domainForClass(MiniAKSRefAcl::kClassCKU, dom) == sizeof(want_dom));
	assert(memcmp(dom, want_dom, sizeof(want_dom)) == 0);

	Buffer plain(32, 0x77);
	Buffer enc = der_dict({{"rk", legacy_blob}, {"o", der_str("oe")}, {"d", tlv(0x04, plain)}});
	assert(lreq.parse({ enc.data(), enc.size() }) == 0);
	lw.used = 0;
	assert(MiniAKSRef::process(lreq, locked_afu, root, kAKSCB, host_ctr, nullptr, nullptr, lw) == 0);
	Buffer legacy_cipher(leg_out, leg_out + lw.used);

	/* Decrypt via MiniAKSRefAcl::process! */
	Buffer dec = der_dict({{"rk", legacy_blob}, {"o", der_str("od")}, {"d", legacy_cipher}});
	MiniAKSRefAcl::Request nreq = {};
	assert(nreq.parse({ dec.data(), dec.size() }) == 0);
	MiniAKSRefAcl::Writer nw = { new_out, sizeof(new_out), 0 };
	assert(MiniAKSRefAcl::process(nreq, locked_afu, root, kAKSCB, host_ctr, nullptr, nullptr, nw) == 0);
	assert(Buffer(new_out, new_out + nw.used) == tlv(0x04, plain));

	/* 3. Wrapped externalized acmh (<=256B) matches active context identically to grant_biometry,
	 * and ocwe with compound biometric ACL fits within MiniAKSRef::kMaxReplyBytes (672B). */
	{
		MiniACMState wacm;
		mini_acm_init(&wacm);
		uint8_t whash[32];
		for (size_t i = 0; i < 32; i++) whash[i] = (uint8_t)(0xA0 + i);
		MiniACMAclBioState wbio = {};
		wbio.has_db_hash = true;
		memcpy(wbio.db_hash, whash, 32);
		Env wenv = { true, "123456", 0x55, true, &wacm, &wbio };
		MiniACMContext * wctx = &wacm.contexts[0];
		wctx->in_use = true;
		wctx->cs_id = 11u;
		for (size_t i = 0; i < 16; i++) wctx->handle[i] = (uint8_t)(0x90 + i);
		uint8_t wrapped_acmh[40] = { 0xDE, 0xAD, 0xBE, 0xEF, 0x01, 0x02, 0x03, 0x04 };
		memcpy(wrapped_acmh + 8, wctx->handle, 16);
		assert(mini_acm_grant_biometry(&wacm, &kACMCB, &wenv, wrapped_acmh, sizeof(wrapped_acmh)));

		Buffer cbio_any = der_dict({{"cbio", der_bool(true)}});
		assert(mini_acm_acl_check_keychain_op(&wacm, &kACMCB, &wenv, &wbio,
		    wrapped_acmh, sizeof(wrapped_acmh), cbio_any.data(), cbio_any.size()) == kACMAclKeychainAllow);

		/* Verify BiometryAny (cbio: true without pbioh) populates pbioh (+0x34) from bio_state.db_hash. */
		MiniACMAclAuthMethodStore wauth = {};
		Buffer v32 = build_verify_acl(wctx->handle, cbio_any, "od");
		uint8_t vresp[512] = {};
		size_t volen = sizeof(vresp);
		assert(mini_acm_acl_handle_verify(&wacm, &kACMCB, &wenv, &wbio, &wauth, true,
		    v32.data(), v32.size(), vresp, &volen) == kACMStatusSuccess);
		assert(volen == 4u + 16u + 221u && mini_acm_rd32(vresp) == 1u);
		assert(memcmp(vresp + 4u + 0x34u, whash, 32u) == 0);

		/* Verify ocwe with compound BiometryCurrentSet | DevicePasscode succeeds into kMaxReplyBytes. */
		Buffer pbioc(16, 0x44), pbioh(whash, whash + 32);
		Buffer compound = der_dict({
			{"pkofn", der_u8(1)},
			{"cbio", der_dict({{"pbioc", tlv(0x04, pbioc)}, {"pbioh", tlv(0x04, pbioh)}})},
			{"cup", der_bool(true)},
		});
		Buffer ext_cmp = der_dict({{"acl", der_dict({{"od", compound}, {"oe", der_bool(true)}, {"odel", der_bool(true)}})}});
		Buffer plain64(64, 0x3C);
		Buffer ocwe = der_dict({
			{"o", der_str("ocwe")}, {"bc", der_u8(12)}, {"kt", der_u8(0)},
			{"ed", ext_cmp}, {"d", tlv(0x04, plain64)},
		});
		MiniAKSRef::Request oreq = {};
		assert(oreq.parse({ ocwe.data(), ocwe.size() }) == 0);
		uint8_t ocwe_out[MiniAKSRef::kMaxReplyBytes];
		MiniAKSRef::Writer ow = { ocwe_out, sizeof(ocwe_out), 0 };
		assert(MiniAKSRef::process(oreq, unlocked_pass, root, kAKSCB, host_ctr, nullptr, nullptr, ow) == 0);
		assert(ow.used > 0 && ow.used <= MiniAKSRef::kMaxReplyBytes);
	}

	/* 4. Negative & fuzz checks: invalid pkofn k>n / k==0, deny false, unsupported kt=4, oversize >384B */
	MiniACMAclEvalContext dry = {};
	MiniACMAclEvalResult res = {};
	Buffer bad_k0 = der_dict({{"pkofn", der_u8(0)}, {"cup", der_bool(true)}});
	assert(!mini_acm_acl_eval_node({ bad_k0.data(), bad_k0.size() }, &dry, 0, nullptr, 0, nullptr, &res));
	Buffer bad_kn = der_dict({{"pkofn", der_u8(3)}, {"cup", der_bool(true)}});
	assert(!mini_acm_acl_eval_node({ bad_kn.data(), bad_kn.size() }, &dry, 0, nullptr, 0, nullptr, &res));
	Buffer bad_kt = der_dict({{"bc", der_u8(12)}, {"ed", ext}, {"kt", der_u8(4)}, {"o", der_str("oc")}});
	assert(nreq.parse({ bad_kt.data(), bad_kt.size() }) == MiniAKSRefAcl::kReturnUnsupported);
	Buffer huge_pad(400, 0xaa);
	Buffer huge_ext = der_dict({{"acl", der_dict({{"od", der_dict({{"cbio", der_dict({{"pbioc", tlv(0x04, huge_pad)}})}})}})}});
	Buffer huge_req = der_dict({{"bc", der_u8(12)}, {"ed", huge_ext}, {"kt", der_u8(0)}, {"o", der_str("oc")}});
	assert(nreq.parse({ huge_req.data(), huge_req.size() }) == MiniAKSRefAcl::kReturnUnsupported);
}

int main(void) {
	test_end_to_end_alipay_wechat_biometry_current_set();
	test_compound_requirements_and_acm_commands();
	test_key_classes_and_legacy_compatibility();
	puts("PASS: test-mini-acm-aks-bio-acl (ASan+UBSan, all 23G90 biometric ACL & Keychain contracts)");
	return 0;
}
'''


def test_host_asan() -> None:
    with tempfile.TemporaryDirectory(prefix="mini-bio-acl-") as td:
        src = Path(td) / "test.cpp"
        exe = Path(td) / "test"
        src.write_text(HARNESS, encoding="utf-8")
        subprocess.run(
            [
                "clang++", "-std=c++17", "-O1", "-g",
                "-Wall", "-Wextra", "-Werror", "-Wshadow",
                "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                "-I", str(INC_DIR), str(src), "-o", str(exe),
            ],
            check=True,
        )
        subprocess.run([str(exe)], check=True)


def test_xnu_syntax() -> None:
    build_dir = KERNEL_ROOT / "xnu-src/xnu-12377.121.6/BUILD/obj/DEVELOPMENT_ARM64_BCM2837/iokit/DEVELOPMENT"
    cpo = build_dir / "MiniAppleKeyStore.cpo.json"
    if not cpo.is_file():
        print("SKIP: XNU MiniAppleKeyStore.cpo.json not present locally")
        return
    entry = json.loads(cpo.read_text(encoding="utf-8").strip().rstrip(","))
    if isinstance(entry, list):
        entry = entry[0]
    args = list(entry["arguments"])
    cwd = entry["directory"]
    # Replace input file & -o with our standalone header syntax check TU
    filtered = []
    skip_next = False
    for a in args:
        if skip_next:
            skip_next = False
            continue
        if a in ("-o", "-MF", "-MT", "-MQ", "-MJ"):
            skip_next = True
            continue
        if a in ("-c", "-MMD", "-MD") or a.endswith(".cpp"):
            continue
        filtered.append(a)
    with tempfile.TemporaryDirectory(prefix="xnu-bio-acl-syn-") as td:
        tu = Path(td) / "check_bio_acl.cpp"
        tu.write_text(
            '#include "MiniAppleKeyStoreCore.h"\n'
            '#include "MiniAppleCredentialManagerCore.h"\n'
            '#include "MiniACMAcl.h"\n'
            '#include "MiniAKSRefAcl.h"\n'
            'int mini_bio_acl_syntax_anchor(void);\n'
            'int mini_bio_acl_syntax_anchor(void) { return (int)MiniAKSRefAcl::kClassAKPU; }\n',
            encoding="utf-8",
        )
        cmd = filtered + [
            "-fsyntax-only",
            "-I", str(INC_DIR),
            "-Wall", "-Wextra", "-Werror", "-Wno-missing-include-dirs",
            str(tu),
        ]
        subprocess.run(cmd, cwd=cwd, check=True)
    print("PASS: real XNU 12377 arm64 clang++ -fsyntax-only (MiniACMAcl.h + MiniAKSRefAcl.h)")


def main() -> int:
    test_host_asan()
    test_xnu_syntax()
    return 0


if __name__ == "__main__":
    sys.exit(main())
