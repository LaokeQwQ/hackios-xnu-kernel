#!/usr/bin/env python3
"""Verify AnnibaleSMCUserClient::externalMethod and 'CHLS' against 23G90 libSMC and powerd contracts."""
from pathlib import Path
import os
import re
import shlex
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
SMC_SRC = ROOT / "xnu/files/iokit/Kernel/AnnibaleSMC.cpp"
SMC_HDR = ROOT / "xnu/files/bsd/dev/annibale/annibale_smc.h"


def extract_block(src: str, pattern: str) -> str:
    m = re.search(pattern, src, re.M)
    assert m, f"pattern not found: {pattern}"
    start = m.start()
    brace = src.index("{", start)
    depth, end = 1, brace + 1
    while depth:
        depth += (src[end] == "{") - (src[end] == "}")
        end += 1
    return src[start:end]


def main() -> None:
    src = SMC_SRC.read_text()
    defines = "\n".join(re.findall(r"^#define ANN_SMC_\w+.*$", src, re.M))
    helpers = "\n\n".join([
        extract_block(src, r"^static inline uint64_t\nsmc_chls_pack\("),
        extract_block(src, r"^static inline void\nsmc_chls_unpack\("),
        extract_block(src, r"^static uint8_t\nsmc_chls_write\("),
        extract_block(src, r'^extern "C" void\nannibale_smc_get_charge_limit\('),
        extract_block(src, r'^extern "C" void\nannibale_smc_set_chls_callback\('),
    ])
    method = extract_block(src, r"^IOReturn\nAppleSMCUserClient::externalMethod\(")

    harness = f"""
#include <cassert>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <initializer_list>

#include "{SMC_HDR.as_posix()}"

typedef int32_t IOReturn;
#define kIOReturnSuccess     0
#define kIOReturnBadArgument (-536870206)
#define kIOReturnUnsupported (-536870201)

struct IOExternalMethodDispatch {{}};
struct OSObject {{}};
struct IOExternalMethodArguments {{
    const void *structureInput;
    uint32_t structureInputSize;
    void *structureOutput;
    uint32_t structureOutputSize;
}};

struct IOLock {{
    int depth;
    int lock_calls;
    int unlock_calls;
}};

static IOLock gTestLock{{0, 0, 0}};
static int gLogCalls = 0;

static void IOLockLock(IOLock *l) {{
    assert(l != nullptr);
    assert(l->depth == 0);
    l->depth++;
    l->lock_calls++;
}}

static void IOLockUnlock(IOLock *l) {{
    assert(l != nullptr);
    assert(l->depth == 1);
    l->depth--;
    l->unlock_calls++;
}}

static void IOLog(const char *fmt, ...) {{
    (void)fmt;
    gLogCalls++;
}}

{defines}

static uint64_t gSmcChlsPacked = 0;
static IOLock *gSmcChlsLock = &gTestLock;
static annibale_smc_chls_cb_t gSmcChlsCallback = nullptr;

{helpers}

class AppleSMCUserClient {{
public:
    bool fAdmin = true;
    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
        IOExternalMethodDispatch *dispatch, OSObject *target, void *reference);
}};

{method}

static void call_smc_sized(AppleSMCUserClient &uc, uint32_t sz, uint32_t key, uint8_t cmd,
    uint32_t req_size, const uint8_t *payload, size_t payload_len, uint8_t *out) {{
    uint8_t in[ANN_SMC_STRUCT_SIZE];
    assert(sz <= sizeof(in));
    memset(in, 0, sizeof(in));
    memset(out, 0xCC, sz);
    memcpy(in + ANN_SMC_KEY_OFF, &key, sizeof(key));
    memcpy(in + ANN_SMC_DATASIZE_OFF, &req_size, sizeof(req_size));
    in[ANN_SMC_CMD_OFF] = cmd;
    if (payload != nullptr && payload_len > 0) {{
        memcpy(in + ANN_SMC_BYTES_OFF, payload, payload_len);
    }}
    IOExternalMethodArguments args{{in, sz, out, sz}};
    assert(uc.externalMethod(2, &args, nullptr, nullptr, nullptr) == kIOReturnSuccess);
    assert(args.structureOutputSize == sz);
}}

static struct {{
    int calls;
    uint8_t soc;
    uint8_t flags;
    uint32_t gen;
}} gCbState;

static void test_chls_cb(uint8_t soc, uint8_t flags, uint32_t gen) {{
    /* Callback must fire strictly outside gSmcChlsLock so callers can sleep/wake safely. */
    assert(gTestLock.depth == 0);
    gCbState.calls++;
    gCbState.soc = soc;
    gCbState.flags = flags;
    gCbState.gen = gen;
}}

static void test_legacy_a8_contracts(AppleSMCUserClient &uc) {{
    IOExternalMethodArguments empty{{nullptr, 0, nullptr, 0}};
    assert(uc.externalMethod(0, &empty, nullptr, nullptr, nullptr) == kIOReturnSuccess);
    assert(uc.externalMethod(1, &empty, nullptr, nullptr, nullptr) == kIOReturnSuccess);
    assert(uc.externalMethod(2, &empty, nullptr, nullptr, nullptr) == kIOReturnBadArgument);
    assert(uc.externalMethod(3, &empty, nullptr, nullptr, nullptr) == kIOReturnUnsupported);

    uint8_t in[ANN_SMC_STRUCT_SIZE]{{}};
    uint8_t out[ANN_SMC_STRUCT_SIZE]{{}};

    /* Reject malformed struct sizes and undersized output buffers. */
    for (uint32_t bad : {{0u, 0x4Fu, 0x51u, 0xA7u, 0xA9u}}) {{
        IOExternalMethodArguments a{{in, bad, out, (uint32_t)sizeof(out)}};
        assert(uc.externalMethod(2, &a, nullptr, nullptr, nullptr) == kIOReturnBadArgument);
    }}
    {{
        IOExternalMethodArguments a{{in, ANN_SMC_STRUCT_SIZE_50, out, ANN_SMC_STRUCT_SIZE_50 - 1u}};
        assert(uc.externalMethod(2, &a, nullptr, nullptr, nullptr) == kIOReturnBadArgument);
    }}
    {{
        IOExternalMethodArguments a{{in, ANN_SMC_STRUCT_SIZE, out, ANN_SMC_STRUCT_SIZE_50}};
        assert(uc.externalMethod(2, &a, nullptr, nullptr, nullptr) == kIOReturnBadArgument);
    }}

    for (uint32_t s : {{ANN_SMC_STRUCT_SIZE, ANN_SMC_STRUCT_SIZE_50}}) {{
        /* libSMC enumerates until the first range error. Both ABIs must
           terminate at index 0, regardless of an oversized reply buffer. */
        in[ANN_SMC_CMD_OFF] = ANN_SMC_CMD_KEY_INDEX;
        for (uint32_t index : {{0u, 1u, UINT32_MAX}}) {{
            memcpy(in + 0x2c, &index, sizeof(index));
            uint8_t reply[ANN_SMC_STRUCT_SIZE + 1];
            memset(reply, 0xA5, sizeof(reply));
            IOExternalMethodArguments a{{in, s, reply, (uint32_t)sizeof(reply)}};
            assert(uc.externalMethod(2, &a, nullptr, nullptr, nullptr) == kIOReturnSuccess);
            assert(a.structureOutputSize == s && reply[s] == 0xA5);
            assert(reply[ANN_SMC_STATUS_OFF] == ANN_SMC_INDEX_RANGE_ERR);
            assert(in[ANN_SMC_STATUS_OFF] == 0 && reply[ANN_SMC_CMD_OFF] == ANN_SMC_CMD_KEY_INDEX);
        }}

        /* '#KEY' info reports a 4-byte ui32 readable key. */
        call_smc_sized(uc, s, ANN_SMC_KEY_COUNT, ANN_SMC_CMD_KEY_INFO, 0u, nullptr, 0u, out);
        assert(out[ANN_SMC_STATUS_OFF] == ANN_SMC_OK);
        uint32_t sz = 0, ty = 0;
        memcpy(&sz, out + ANN_SMC_DATASIZE_OFF, sizeof(sz));
        memcpy(&ty, out + ANN_SMC_DATATYPE_OFF, sizeof(ty));
        assert(sz == 4u && ty == ANN_SMC_TYPE_UI32 && out[ANN_SMC_DATAATTR_OFF] == ANN_SMC_ATTR_READ);

        call_smc_sized(uc, s, ANN_SMC_KEY_COUNT, ANN_SMC_CMD_READ_KEY, 4u, nullptr, 0u, out);
        assert(out[ANN_SMC_STATUS_OFF] == ANN_SMC_OK);
        uint32_t count = 0xFFFFFFFFu;
        memcpy(&count, out + ANN_SMC_BYTES_OFF, sizeof(count));
        assert(count == 0u);
    }}

    /* '#KEY' write must be rejected as not writable; bad read size returns size mismatch. */
    uint8_t z4[4]{{0, 0, 0, 0}};
    call_smc_sized(uc, ANN_SMC_STRUCT_SIZE, ANN_SMC_KEY_COUNT, ANN_SMC_CMD_WRITE_KEY, 4u, z4, 4u, out);
    assert(out[ANN_SMC_STATUS_OFF] == ANN_SMC_NOT_WRITABLE);
    call_smc_sized(uc, ANN_SMC_STRUCT_SIZE, ANN_SMC_KEY_COUNT, ANN_SMC_CMD_READ_KEY, 2u, nullptr, 0u, out);
    assert(out[ANN_SMC_STATUS_OFF] == ANN_SMC_KEY_SIZE_ERR);

    /* Unknown keys return kSMCKeyNotFound (0x84) for info, read, and write. */
    for (uint8_t cmd : (uint8_t[]){{ANN_SMC_CMD_KEY_INFO, ANN_SMC_CMD_READ_KEY, ANN_SMC_CMD_WRITE_KEY}}) {{
        call_smc_sized(uc, ANN_SMC_STRUCT_SIZE, 0x52506c74u /* 'RPlt' */, cmd, 4u, z4, 4u, out);
        assert(out[ANN_SMC_STATUS_OFF] == ANN_SMC_KEY_NOTFOUND);
        call_smc_sized(uc, ANN_SMC_STRUCT_SIZE_50, 0x4248544Cu /* 'BHTL' */, cmd, 1u, z4, 1u, out);
        assert(out[ANN_SMC_STATUS_OFF] == ANN_SMC_KEY_NOTFOUND);
    }}

    /* Unknown command returns kSMCBadCommand (0x82). */
    call_smc_sized(uc, ANN_SMC_STRUCT_SIZE_50, ANN_SMC_KEY_CHLS, 0x7Fu, 2u, nullptr, 0u, out);
    assert(out[ANN_SMC_STATUS_OFF] == ANN_SMC_BAD_CMD);
}}

static void test_powerd_chls_contract() {{
    AppleSMCUserClient admin_uc;
    admin_uc.fAdmin = true;
    AppleSMCUserClient user_uc;
    user_uc.fAdmin = false;

    uint8_t out[ANN_SMC_STRUCT_SIZE];
    struct annibale_smc_charge_limit lim;

    /* Initial state before first write: disabled, gen=0, written=0. */
    annibale_smc_get_charge_limit(&lim);
    assert(lim.soc == 0 && lim.flags == 0 && lim.written == 0 && lim.gen == 0);

    /* 23G90 powerd 0x100017ca4 startup probe: 0x50-byte cmd=9 then cmd=5 on 'CHLS'. */
    call_smc_sized(admin_uc, ANN_SMC_STRUCT_SIZE_50, ANN_SMC_KEY_CHLS, ANN_SMC_CMD_KEY_INFO, 0u, nullptr, 0u, out);
    assert(out[ANN_SMC_STATUS_OFF] == ANN_SMC_OK);
    uint32_t sz = 0, ty = 0;
    memcpy(&sz, out + ANN_SMC_DATASIZE_OFF, sizeof(sz));
    memcpy(&ty, out + ANN_SMC_DATATYPE_OFF, sizeof(ty));
    assert(sz == 2u && ty == ANN_SMC_TYPE_HEX && out[ANN_SMC_DATAATTR_OFF] == ANN_SMC_ATTR_RW);

    call_smc_sized(admin_uc, ANN_SMC_STRUCT_SIZE_50, ANN_SMC_KEY_CHLS, ANN_SMC_CMD_READ_KEY, sz, nullptr, 0u, out);
    assert(out[ANN_SMC_STATUS_OFF] == ANN_SMC_OK);
    assert(out[ANN_SMC_BYTES_OFF] == 0u && out[ANN_SMC_BYTES_OFF + 1u] == 0u);

    /* Unprivileged client may read 'CHLS' info/value, but CANNOT write 'CHLS'. */
    uint8_t p80[2]{{80u, ANNIBALE_SMC_CHLS_FLAG_NO_CHARGE_TO_FULL}};
    call_smc_sized(user_uc, ANN_SMC_STRUCT_SIZE_50, ANN_SMC_KEY_CHLS, ANN_SMC_CMD_WRITE_KEY, 2u, p80, 2u, out);
    assert(out[ANN_SMC_STATUS_OFF] == ANN_SMC_NOT_WRITABLE);
    annibale_smc_get_charge_limit(&lim);
    assert(lim.written == 0 && lim.gen == 0 && lim.soc == 0);

    /* Register wakeup callback and verify admin writes (0x50-byte powerd 0x100033bc4). */
    annibale_smc_set_chls_callback(test_chls_cb);
    gCbState = {{0, 0, 0, 0}};
    gLogCalls = 0;

    call_smc_sized(admin_uc, ANN_SMC_STRUCT_SIZE_50, ANN_SMC_KEY_CHLS, ANN_SMC_CMD_WRITE_KEY, 2u, p80, 2u, out);
    assert(out[ANN_SMC_STATUS_OFF] == ANN_SMC_OK);
    assert(gCbState.calls == 1 && gCbState.soc == 80u &&
           gCbState.flags == ANNIBALE_SMC_CHLS_FLAG_NO_CHARGE_TO_FULL && gCbState.gen == 1u);
    assert(gLogCalls == 1 && gTestLock.depth == 0);

    annibale_smc_get_charge_limit(&lim);
    assert(lim.soc == 80u && lim.flags == 2u && lim.written == 1u && lim.gen == 1u);

    /* Readback works cleanly through both 0x50 and 0xA8 struct sizes. */
    for (uint32_t s : {{ANN_SMC_STRUCT_SIZE_50, ANN_SMC_STRUCT_SIZE}}) {{
        call_smc_sized(user_uc, s, ANN_SMC_KEY_CHLS, ANN_SMC_CMD_READ_KEY, 2u, nullptr, 0u, out);
        assert(out[ANN_SMC_STATUS_OFF] == ANN_SMC_OK);
        assert(out[ANN_SMC_BYTES_OFF] == 80u && out[ANN_SMC_BYTES_OFF + 1u] == 2u);
    }}

    /* Test drain + noChargeToFull combined (0x03) and 100% cap. */
    uint8_t p85d[2]{{85u, ANNIBALE_SMC_CHLS_FLAG_DRAIN | ANNIBALE_SMC_CHLS_FLAG_NO_CHARGE_TO_FULL}};
    call_smc_sized(admin_uc, ANN_SMC_STRUCT_SIZE_50, ANN_SMC_KEY_CHLS, ANN_SMC_CMD_WRITE_KEY, 2u, p85d, 2u, out);
    assert(out[ANN_SMC_STATUS_OFF] == ANN_SMC_OK);
    annibale_smc_get_charge_limit(&lim);
    assert(lim.soc == 85u && lim.flags == 3u && lim.gen == 2u);

    uint8_t p100[2]{{100u, 0u}};
    call_smc_sized(admin_uc, ANN_SMC_STRUCT_SIZE, ANN_SMC_KEY_CHLS, ANN_SMC_CMD_WRITE_KEY, 2u, p100, 2u, out);
    assert(out[ANN_SMC_STATUS_OFF] == ANN_SMC_OK);
    annibale_smc_get_charge_limit(&lim);
    assert(lim.soc == 100u && lim.flags == 0u && lim.gen == 3u);

    /* Reject malformed 'CHLS' sizes and out-of-range payloads without mutating state. */
    uint8_t bad_soc[2]{{101u, 0u}};
    call_smc_sized(admin_uc, ANN_SMC_STRUCT_SIZE_50, ANN_SMC_KEY_CHLS, ANN_SMC_CMD_WRITE_KEY, 2u, bad_soc, 2u, out);
    assert(out[ANN_SMC_STATUS_OFF] == ANN_SMC_BAD_PARAM);

    uint8_t bad_flags[2]{{80u, 0x04u}};
    call_smc_sized(admin_uc, ANN_SMC_STRUCT_SIZE_50, ANN_SMC_KEY_CHLS, ANN_SMC_CMD_WRITE_KEY, 2u, bad_flags, 2u, out);
    assert(out[ANN_SMC_STATUS_OFF] == ANN_SMC_BAD_PARAM);

    uint8_t bad_zero_flags[2]{{0u, 0x01u}};
    call_smc_sized(admin_uc, ANN_SMC_STRUCT_SIZE_50, ANN_SMC_KEY_CHLS, ANN_SMC_CMD_WRITE_KEY, 2u, bad_zero_flags, 2u, out);
    assert(out[ANN_SMC_STATUS_OFF] == ANN_SMC_BAD_PARAM);

    for (uint32_t bad_sz : {{0u, 1u, 3u, 4u}}) {{
        call_smc_sized(admin_uc, ANN_SMC_STRUCT_SIZE_50, ANN_SMC_KEY_CHLS, ANN_SMC_CMD_WRITE_KEY, bad_sz, p80, 2u, out);
        assert(out[ANN_SMC_STATUS_OFF] == ANN_SMC_KEY_SIZE_ERR);
    }}
    call_smc_sized(admin_uc, ANN_SMC_STRUCT_SIZE_50, ANN_SMC_KEY_CHLS, ANN_SMC_CMD_READ_KEY, 1u, nullptr, 0u, out);
    assert(out[ANN_SMC_STATUS_OFF] == ANN_SMC_KEY_SIZE_ERR);

    annibale_smc_get_charge_limit(&lim);
    assert(lim.soc == 100u && lim.flags == 0u && lim.gen == 3u && gCbState.calls == 3);

    /* Disable limit ({0, 0}), matching powerd mitigation/disable path. */
    uint8_t p0[2]{{0u, 0u}};
    call_smc_sized(admin_uc, ANN_SMC_STRUCT_SIZE_50, ANN_SMC_KEY_CHLS, ANN_SMC_CMD_WRITE_KEY, 2u, p0, 2u, out);
    assert(out[ANN_SMC_STATUS_OFF] == ANN_SMC_OK);
    annibale_smc_get_charge_limit(&lim);
    assert(lim.soc == 0u && lim.flags == 0u && lim.written == 1u && lim.gen == 4u);
    assert(gCbState.calls == 4 && gCbState.soc == 0u && gCbState.flags == 0u && gCbState.gen == 4u);

    /* Generation wrap past 0xFFFFFFFF skips 0 and lands on 1. */
    gSmcChlsPacked = smc_chls_pack(80u, 0u, 1u, 0xFFFFFFFFu);
    call_smc_sized(admin_uc, ANN_SMC_STRUCT_SIZE_50, ANN_SMC_KEY_CHLS, ANN_SMC_CMD_WRITE_KEY, 2u, p80, 2u, out);
    assert(out[ANN_SMC_STATUS_OFF] == ANN_SMC_OK);
    annibale_smc_get_charge_limit(&lim);
    assert(lim.gen == 1u && lim.written == 1u);

    /* Null out-pointer is a safe no-op. */
    annibale_smc_get_charge_limit(nullptr);
    annibale_smc_set_chls_callback(nullptr);
    assert(gTestLock.lock_calls == gTestLock.unlock_calls && gTestLock.depth == 0);
}}

int main() {{
    AppleSMCUserClient uc;
    test_legacy_a8_contracts(uc);
    test_powerd_chls_contract();
    puts("PASS: AnnibaleSMC 0xA8/0x50 and 'CHLS' contract tests passed");
    return 0;
}}
"""
    with tempfile.TemporaryDirectory(prefix="test-annibale-smc-") as td:
        cpp = Path(td) / "test.cpp"
        exe = Path(td) / ("test.exe" if os.name == "nt" else "test")
        cxx = shlex.split(os.environ.get("CXX", "g++" if os.name == "nt" else "clang++"))
        sanitizers = [] if os.name == "nt" else ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"]
        cpp.write_text(harness)
        subprocess.run(
            [
                *cxx,
                "-std=c++17",
                *sanitizers,
                "-fno-omit-frame-pointer",
                "-Wall",
                "-Wextra",
                "-Werror",
                str(cpp),
                "-o",
                str(exe),
            ],
            check=True,
        )
        subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    main()
