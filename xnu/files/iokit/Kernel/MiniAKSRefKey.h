/*
 * MiniAKSRefKey.h: AppleKeyStore selector 0x2b (kAKSRefKey) reference-key
 * facade backed by MiniAKSRefAcl.h (iOS Keychain classes bc = 6..12 and
 * 23G90 biometric/passcode/user-presence ACL evaluation via MiniACM).
 */
#pragma once

#include "MiniAppleKeyStoreCore.h"
#include "MiniAKSRefAcl.h"

namespace MiniAKSRef {

enum : int32_t {
	unsupported   = MiniAKSRefAcl::kReturnUnsupported,
	invalid       = MiniAKSRefAcl::kReturnInvalid,
	decodeError   = MiniAKSRefAcl::kReturnDecodeError,
	policyError   = MiniAKSRefAcl::kReturnPolicyError,
	policyInvalid = MiniAKSRefAcl::kReturnPolicyInvalid,
};

using Bytes           = MiniAKSRefAcl::Bytes;
using Writer          = MiniAKSRefAcl::Writer;
using Request         = MiniAKSRefAcl::Request;
using BagAvailability = MiniAKSRefAcl::BagAvailability;
using Cipher          = MiniAKSRefAcl::Cipher;
using AclVerifier     = MiniAKSRefAcl::AclVerifier;

using MiniAKSRefAcl::kMaxReplyBytes;
using MiniAKSRefAcl::classAccessible;
using MiniAKSRefAcl::process;

} /* namespace MiniAKSRef */
