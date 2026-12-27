/*
 * MiniAKSRefAcl.h: full Keychain accessibility classes (bc = 6..12) and
 * biometric/passcode/compound DER ACL support for MiniAppleKeyStore ref keys
 * (selector 0x2b, kAKSRefKey).
 *
 * Contracts verified against 23G90 /usr/libexec/securityd (0x10000e38c,
 * 0x1001b34c4..0x1001b3f68) and Security.framework SecAccessControlCreateWithFlags:
 *   - 0xe007c008 (kAKSReturnPolicyError) -> securityd -25330 (errSecAuthNeeded),
 *     triggering LocalAuthentication / Touch ID prompt and retry with acmh.
 *   - 0xe007c009 (kAKSReturnPolicyInvalid) -> securityd -26275 (errSecDecode),
 *     used when biometryCurrentSet pbioh no longer matches the enrolled set.
 *   - 0xe00002e2 (kMiniAKSReturnNoPermission) -> securityd -25308
 *     (errSecInteractionNotAllowed), used when class is locked or akpu has no passcode.
 *   - Existing bc == 10 (cku) boolean-ACL keys preserve the exact domain
 *     "HKRK-v1:bag0:cku:sym" so previously persisted Keychain items stay valid.
 *
 * Scope boundary: handles symmetric Keychain ref-keys (kt == 0) for securityd;
 * Secure Enclave hardware attestation and EC P-256 token keys remain out of scope
 * per docs/analysis/2026-12-25-touchid-feasibility.md.
 */
#ifndef _IOKIT_MINIAKSREFACL_H
#define _IOKIT_MINIAKSREFACL_H

#include "MiniAppleKeyStoreCore.h"
#include "MiniACMAcl.h"

namespace MiniAKSRefAcl {

enum : int32_t {
	kReturnUnsupported   = (int32_t)0xe00002c7,
	kReturnInvalid       = (int32_t)0xe00002c2,
	kReturnPolicyError   = (int32_t)0xe007c008, /* securityd -> -25330 errSecAuthNeeded */
	kReturnPolicyInvalid = (int32_t)0xe007c009, /* securityd -> -26275 errSecDecode */
	kReturnDecodeError   = kMiniAKSReturnNotFound, /* §5.6: 0xe00002f0 -> -25291 (preserve item, never 0xe007c013) */
};

enum : uint8_t {
	kClassAK   = 6u,  /* WhenUnlocked */
	kClassCK   = 7u,  /* AfterFirstUnlock */
	kClassDK   = 8u,  /* Always */
	kClassAKU  = 9u,  /* WhenUnlockedThisDeviceOnly */
	kClassCKU  = 10u, /* AfterFirstUnlockThisDeviceOnly */
	kClassDKU  = 11u, /* AlwaysThisDeviceOnly */
	kClassAKPU = 12u, /* WhenPasscodeSetThisDeviceOnly */
};

enum : size_t {
	kMaxExternalBytes = 384u,
	kMaxBlobBytes     = 512u,
	kMaxReplyBytes    = 672u,
};

struct Bytes {
	const uint8_t * data;
	size_t          len;

	bool equals(const char * text) const
	{
		size_t n = strlen(text);
		return data != NULL && len == n && memcmp(data, text, n) == 0;
	}

	bool take(uint8_t tag, Bytes & part)
	{
		size_t offset = 1u;
		size_t length = 0u;
		if (data == NULL || len < 2u || data[0] != tag ||
		    !mini_aks_der_read_len(data, len, &offset, &length) ||
		    (offset > 2u && (length < 128u || data[2] == 0u))) {
			return false;
		}
		if (length > len - offset) {
			return false;
		}
		part = { data + offset, length };
		data += offset + length;
		len -= offset + length;
		return true;
	}

	bool unpack(uint8_t tag, Bytes & part) const
	{
		Bytes copy = *this;
		return copy.take(tag, part) && copy.len == 0u;
	}

	bool u8(uint8_t * out) const
	{
		Bytes body = {};
		if (!unpack(0x02u, body) || body.len != 1u) {
			return false;
		}
		*out = body.data[0];
		return true;
	}

	bool number(uint8_t expected) const
	{
		uint8_t v = 0u;
		return u8(&v) && v == expected;
	}
};

struct Dict {
	struct Entry {
		Bytes key;
		Bytes value;
	};
	Entry  entries[12];
	size_t count;

	Bytes get(const char * key) const
	{
		for (size_t i = 0; i < count; i++) {
			if (entries[i].key.equals(key)) {
				return entries[i].value;
			}
		}
		return {};
	}

	bool parse(Bytes encoded)
	{
		Bytes body = {};
		count = 0u;
		if (!encoded.unpack(0x31u, body)) {
			return false;
		}
		while (body.len > 0u) {
			Bytes pair = {}, key = {}, value = {};
			if (count == 12u || !body.take(0x30u, pair) || !pair.take(0x0cu, key) ||
			    key.len == 0u || key.len > 16u || pair.len == 0u ||
			    !pair.unpack(pair.data[0], value)) {
				return false;
			}
			for (size_t i = 0; i < count; i++) {
				if (entries[i].key.len == key.len &&
				    memcmp(entries[i].key.data, key.data, key.len) == 0) {
					return false;
				}
			}
			entries[count++] = { key, pair };
		}
		return true;
	}
};

struct Writer {
	uint8_t * data;
	size_t    capacity;
	size_t    used;

	static size_t headerSize(size_t length)
	{
		if (length < 128u) {
			return 2u;
		}
		return (length <= 255u) ? 3u : 4u;
	}

	bool put(Bytes bytes)
	{
		if (bytes.len == 0u || bytes.data == NULL || bytes.len > capacity - used) {
			return false;
		}
		memcpy(data + used, bytes.data, bytes.len);
		used += bytes.len;
		return true;
	}

	bool header(uint8_t tag, size_t length)
	{
		if (length > 65535u) {
			return false;
		}
		size_t hs = headerSize(length);
		if (capacity - used < hs + length) {
			return false;
		}
		data[used++] = tag;
		if (length < 128u) {
			data[used++] = (uint8_t)length;
		} else if (length <= 255u) {
			data[used++] = 0x81u;
			data[used++] = (uint8_t)length;
		} else {
			data[used++] = 0x82u;
			data[used++] = (uint8_t)(length >> 8);
			data[used++] = (uint8_t)(length & 0xffu);
		}
		return true;
	}

	bool octet(Bytes bytes)
	{
		return header(0x04u, bytes.len) && put(bytes);
	}
};

struct BagAvailability {
	bool sys_loaded;
	bool has_passcode;
	bool locked;
	bool unlocked_since_boot;
};

static inline bool
isSupportedClass(uint8_t bc)
{
	return bc >= kClassAK && bc <= kClassAKPU;
}

static inline bool
classAccessible(uint8_t bc, const BagAvailability & bag)
{
	if (!bag.sys_loaded) {
		return false;
	}
	switch (bc) {
	case kClassDK:
	case kClassDKU:
		return true;
	case kClassCK:
	case kClassCKU:
		return bag.unlocked_since_boot;
	case kClassAK:
	case kClassAKU:
		return bag.unlocked_since_boot && !bag.locked;
	case kClassAKPU:
		return bag.has_passcode && bag.unlocked_since_boot && !bag.locked;
	default:
		return false;
	}
}

static inline bool
validateExternalAndResolveOp(Bytes external, const char * op, Bytes * out_constraint)
{
	Dict ed = {}, acl = {};
	if (external.len == 0u || external.len > kMaxExternalBytes ||
	    !ed.parse(external) || ed.count != 1u || !acl.parse(ed.get("acl")) || acl.count == 0u) {
		return false;
	}
	MiniACMAclEvalContext dry = {};
	for (size_t i = 0; i < acl.count; i++) {
		Bytes key = acl.entries[i].key;
		Bytes val = acl.entries[i].value;
		if (key.equals("prp")) {
			bool flag = false;
			if (!mini_acm_acl_der_parse_bool({ val.data, val.len }, &flag)) {
				return false;
			}
			continue;
		}
		if (!mini_acm_acl_is_valid_key_op(key.data, key.len)) {
			return false;
		}
		MiniACMAclEvalResult syntax = {};
		if (!mini_acm_acl_eval_node({ val.data, val.len }, &dry, 0u, NULL, 0u, NULL, &syntax) ||
		    !syntax.valid) {
			return false;
		}
	}
	Bytes matched = acl.get(op);
	if (matched.data == NULL) {
		matched = acl.get("dacl");
	}
	if (matched.data == NULL) {
		return false;
	}
	if (out_constraint != NULL) {
		*out_constraint = matched;
	}
	return true;
}

struct Request {
	Bytes   external;
	Bytes   constraint;
	Bytes   acmh;
	Bytes   input;
	Bytes   identity;
	uint8_t key_class;
	bool    create;
	bool    encrypt;
	bool    remove;

	int32_t parse(Bytes request)
	{
		Dict fields = {};
		Bytes operation = {};
		if (!fields.parse(request) || !fields.get("o").unpack(0x0cu, operation)) {
			return kReturnInvalid;
		}
		create = operation.equals("oc") || operation.equals("ocwe");
		encrypt = operation.equals("oe") || operation.equals("ocwe");
		remove = operation.equals("odel");
		if (!create && !encrypt && !remove && !operation.equals("od")) {
			return kReturnUnsupported;
		}
		if (encrypt || operation.equals("od")) {
			if (!fields.get("d").unpack(0x04u, input) || input.len == 0u ||
			    (encrypt ? input.len > 64u : input.len <= 48u || input.len > 112u)) {
				return kReturnInvalid;
			}
		}
		Bytes acmh_raw = fields.get("acmh");
		if (acmh_raw.data != NULL) {
			if (!acmh_raw.unpack(0x04u, acmh)) {
				return kReturnInvalid;
			}
		}
		if (create) {
			uint8_t bc = 0u;
			if (fields.get("rk").data != NULL || !fields.get("bc").u8(&bc) ||
			    !isSupportedClass(bc) || !fields.get("kt").number(0u)) {
				return kReturnUnsupported;
			}
			key_class = bc;
			external = fields.get("ed");
			if (fields.get("ad").data != NULL) {
				return kReturnInvalid;
			}
		} else {
			Bytes blob = fields.get("rk");
			Dict outer = {}, inner = {};
			uint8_t bc = 0u;
			if (!outer.parse(blob) || outer.count != 2u) {
				return kReturnDecodeError;
			}
			external = outer.get("ed");
			if (!inner.parse(outer.get("rk")) || inner.count != 4u ||
			    !inner.get("bc").u8(&bc) || !isSupportedClass(bc) ||
			    !inner.get("kv").number(1u) || !inner.get("kt").number(0u) ||
			    !inner.get("id").unpack(0x04u, identity) || identity.len != 48u) {
				return kReturnDecodeError;
			}
			key_class = bc;
		}
		const char * op = remove ? "odel" : ((encrypt || create) ? "oe" : "od");
		if (!validateExternalAndResolveOp(external, op, &constraint)) {
			return kReturnUnsupported;
		}
		return 0;
	}
};

struct Material {
	uint8_t encryption[32];
	uint8_t authentication[32];
	~Material() { mini_aks_zero(this, sizeof(*this)); }
};

using Cipher = bool (*)(const uint8_t *, const uint8_t *, Bytes, uint8_t *);
using AclVerifier = MiniACMAclKeychainDecision (*)(void * ctx, const uint8_t * acmh, size_t acmh_len,
    const uint8_t * constraint_der, size_t constraint_len);

static inline size_t
domainForClass(uint8_t bc, uint8_t out[32])
{
	/* Preserve exact byte-for-byte domain for existing bc == 10 (cku) items. */
	if (bc == kClassCKU) {
		static const uint8_t legacy[] = "HKRK-v1:bag0:cku:sym";
		memcpy(out, legacy, sizeof(legacy));
		return sizeof(legacy);
	}
	static const uint8_t prefix[] = "HKRK-v1:bag0:bc";
	size_t pos = sizeof(prefix) - 1u;
	memcpy(out, prefix, pos);
	if (bc >= 10u) {
		out[pos++] = (uint8_t)('0' + (bc / 10u));
	}
	out[pos++] = (uint8_t)('0' + (bc % 10u));
	static const uint8_t suffix[] = ":sym";
	memcpy(out + pos, suffix, sizeof(suffix));
	return pos + sizeof(suffix);
}

static inline bool
makeBlob(Writer & blob, uint8_t key_class, Bytes external, Bytes identity)
{
	static const uint8_t ed[] = { 12, 2, 'e', 'd' };
	static const uint8_t rk[] = { 12, 2, 'r', 'k' };
	static const uint8_t id[] = { 12, 2, 'i', 'd' };
	uint8_t inner[96];
	size_t used = mini_aks_der_put_u64(inner, sizeof(inner), 0u, "bc", key_class);
	used = mini_aks_der_put_u64(inner, sizeof(inner), used, "kt", 0u);
	used = mini_aks_der_put_u64(inner, sizeof(inner), used, "kv", 1u);
	size_t id_elem = 4u + Writer::headerSize(identity.len) + identity.len;
	size_t id_seq = Writer::headerSize(id_elem) + id_elem;
	size_t inner_body = used + id_seq;
	size_t inner_set = Writer::headerSize(inner_body) + inner_body;
	size_t ed_pair = 4u + external.len;
	size_t ed_seq = Writer::headerSize(ed_pair) + ed_pair;
	size_t rk_pair = 4u + inner_set;
	size_t rk_seq = Writer::headerSize(rk_pair) + rk_pair;
	size_t outer_body = ed_seq + rk_seq;

	return blob.header(0x31u, outer_body) &&
	       blob.header(0x30u, ed_pair) && blob.put({ ed, sizeof(ed) }) && blob.put(external) &&
	       blob.header(0x30u, rk_pair) && blob.put({ rk, sizeof(rk) }) &&
	       blob.header(0x31u, inner_body) && blob.put({ inner, used }) &&
	       blob.header(0x30u, id_elem) && blob.put({ id, sizeof(id) }) && blob.octet(identity);
}

static inline int32_t
process(const Request & request, const BagAvailability & bag, const uint8_t root[32],
    const MiniAKSCallbacks & callbacks, Cipher crypt, AclVerifier verify_acl, void * verify_ctx,
    Writer & reply)
{
	if (!classAccessible(request.key_class, bag)) {
		return kMiniAKSReturnNoPermission;
	}

	bool uncond = false;
	if (!mini_acm_acl_der_parse_bool({ request.constraint.data, request.constraint.len }, &uncond)) {
		/* Key creation without inline encrypt (oc) validates ACL syntax above without requiring interactive auth. */
		if (!request.create || request.encrypt) {
			if (verify_acl == NULL) {
				return kReturnPolicyError;
			}
			MiniACMAclKeychainDecision dec = verify_acl(verify_ctx, request.acmh.data, request.acmh.len,
			    request.constraint.data, request.constraint.len);
			if (dec == kACMAclKeychainPolicyInvalid) {
				return kReturnPolicyInvalid;
			}
			if (dec == kACMAclKeychainAuthNeeded) {
				return kReturnPolicyError;
			}
			if (dec != kACMAclKeychainAllow) {
				return kReturnUnsupported;
			}
		}
	} else if (!uncond) {
		return kReturnUnsupported;
	}

	uint8_t identity[48];
	if (request.create) {
		callbacks.fill_random(NULL, identity, 16u);
	} else {
		memcpy(identity, request.identity.data, 16u);
	}
	uint8_t domain[32];
	size_t domain_len = domainForClass(request.key_class, domain);
	Material keys;
	mini_aks_hmac_sha256(root, 32u, domain, domain_len, identity, 16u, keys.authentication);
	mini_aks_hmac_sha256(keys.authentication, 32u, request.external.data, request.external.len,
	    NULL, 0u, identity + 16u);
	if (!request.create && !mini_aks_ct_eq(identity, request.identity.data, sizeof(identity))) {
		return kReturnDecodeError;
	}
	if (request.remove) {
		return 0;
	}

	uint8_t encoded[kMaxBlobBytes];
	Writer blob = { encoded, sizeof(encoded), 0u };
	if (request.create) {
		if (!makeBlob(blob, request.key_class, request.external, { identity, sizeof(identity) })) {
			return kMiniAKSReturnNoSpace;
		}
		if (!request.encrypt) {
			return reply.put({ encoded, blob.used }) ? 0 : kMiniAKSReturnNoSpace;
		}
	}

	static const uint8_t enc[] = "HKRK-CTR";
	static const uint8_t mac[] = "HKRK-MAC";
	mini_aks_hmac_sha256(root, 32u, enc, sizeof(enc), identity, sizeof(identity), keys.encryption);
	mini_aks_hmac_sha256(root, 32u, mac, sizeof(mac), identity, sizeof(identity), keys.authentication);

	Bytes input = request.input;
	uint8_t tag[32];
	if (!request.encrypt) {
		mini_aks_hmac_sha256(keys.authentication, 32u, input.data, input.len - 32u, NULL, 0u, tag);
		if (!mini_aks_ct_eq(tag, input.data + input.len - 32u, 32u)) {
			return kReturnDecodeError;
		}
		if (!reply.header(0x04u, input.len - 48u)) {
			return kMiniAKSReturnNoSpace;
		}
		if (!crypt(keys.encryption, input.data, { input.data + 16u, input.len - 48u },
		    reply.data + reply.used)) {
			return kMiniAKSReturnNotFound;
		}
		reply.used += input.len - 48u;
		return 0;
	}

	uint8_t cipher[116];
	Writer payload = { cipher, sizeof(cipher), 0u };
	if (!payload.header(0x04u, input.len + 48u)) {
		return kMiniAKSReturnNoSpace;
	}
	uint8_t * iv = cipher + payload.used;
	callbacks.fill_random(NULL, iv, 16u);
	if (!crypt(keys.encryption, iv, input, iv + 16u)) {
		return kMiniAKSReturnNotFound;
	}
	mini_aks_hmac_sha256(keys.authentication, 32u, iv, input.len + 16u, NULL, 0u, iv + 16u + input.len);
	payload.used += input.len + 48u;
	if (!request.create) {
		return reply.put({ cipher, payload.used }) ? 0 : kMiniAKSReturnNoSpace;
	}
	size_t total = Writer::headerSize(payload.used) + payload.used +
	    Writer::headerSize(blob.used) + blob.used;
	return reply.header(0x30u, total) && reply.octet({ cipher, payload.used }) &&
	       reply.octet({ encoded, blob.used }) ? 0 : kMiniAKSReturnNoSpace;
}

} /* namespace MiniAKSRefAcl */

#endif /* _IOKIT_MINIAKSREFACL_H */
