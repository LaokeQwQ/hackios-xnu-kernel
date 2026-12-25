#!/usr/bin/env python3
"""Check the empty AppleSMC key table using the driver's actual externalMethod."""
import os
from pathlib import Path
import shlex
import subprocess
import tempfile

DRIVER = Path(__file__).resolve().parents[2] / "xnu/files/iokit/Kernel/AnnibaleSMC.cpp"

HARNESS = r"""
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

using IOReturn = int;
enum { kIOReturnSuccess, kIOReturnBadArgument, kIOReturnUnsupported };
struct IOExternalMethodArguments {
    const void *structureInput;
    uint32_t structureInputSize;
    void *structureOutput;
    uint32_t structureOutputSize;
};
struct IOExternalMethodDispatch {};
struct OSObject {};
struct IOUserClient {};
#define OSDeclareDefaultStructors(...)
#define OSDefineMetaClassAndStructors(...)
#define APPLE_KEXT_OVERRIDE

@CLIENT@

int main()
{
    AppleSMCUserClient client;
    uint8_t in[168] = {}, out[169] = {};
    IOExternalMethodArguments args = {};
    auto call = [&](unsigned selector) {
        return client.externalMethod(selector, &args, nullptr, nullptr, nullptr);
    };
    assert(call(0) == kIOReturnSuccess);
    assert(call(3) == kIOReturnUnsupported);
    args = {in, 167, out, 168};
    assert(call(2) == kIOReturnBadArgument);
    args = {in, 168, out, 167};
    assert(call(2) == kIOReturnBadArgument);

    auto query = [&](uint8_t cmd, uint32_t index) {
        in[0x2a] = cmd;
        memcpy(in + 0x2c, &index, sizeof(index));
        memset(out, 0xa5, sizeof(out));
        args = {in, sizeof(in), out, sizeof(out)};
        assert(call(2) == kIOReturnSuccess);
        assert(args.structureOutputSize == sizeof(in) && out[168] == 0xa5);
        assert(out[0x2a] == cmd && in[0x28] == 0);
        return out[0x28];
    };

    // A client advancing until the range error must finish at index zero.
    // Bound the loop so the pre-fix implementation gives a useful failure.
    unsigned index = 0;
    while (index < 16 && query(8, index) != 0xb8) {
        ++index;
    }
    if (index != 0) {
        fprintf(stderr, "empty SMC: skipped %u indices, last result 0x%02x\n",
                index, static_cast<unsigned>(out[0x28]));
        return 1;
    }
    assert(query(8, 1) == 0xb8 && query(8, UINT32_MAX) == 0xb8);
    // '#KEY' exposes exactly the empty key count, while other names stay absent.
    memcpy(in, "YEK#", 4); // little-endian '#KEY'
    assert(query(9, 0) == 0x00);
    uint32_t size = 0, type = 0;
    memcpy(&size, out + 0x1c, sizeof(size));
    memcpy(&type, out + 0x20, sizeof(type));
    assert(size == 4 && type == 0x75693332 && out[0x24] == 0x80);
    assert(query(5, 0) == 0x00);
    uint32_t count = UINT32_MAX;
    memcpy(&count, out + 0x30, sizeof(count));
    assert(count == 0);
    memset(in, 0, sizeof(in));
    assert(query(5, 8) == 0x84 && query(6, 8) == 0x84);
    assert(query(7, 8) == 0x84 && query(9, 8) == 0x84);
    assert(call(1) == kIOReturnSuccess);
    puts("empty SMC: enumeration stopped at 0, named keys still absent");
}
"""


if __name__ == "__main__":
    driver = DRIVER.read_text(encoding="utf-8")
    client = driver[driver.index("#define ANN_SMC_STRUCT_SIZE"):driver.index("class AppleSMC :")]
    with tempfile.TemporaryDirectory(prefix="smc-test-") as td:
        src = Path(td) / "smc.cpp"
        exe = Path(td) / ("smc.exe" if os.name == "nt" else "smc")
        src.write_text(HARNESS.replace("@CLIENT@", client), encoding="utf-8")
        cxx = shlex.split(os.environ.get("CXX", "c++"))
        subprocess.run([*cxx, "-std=c++17", "-Wall", "-Wextra", "-Werror", str(src), "-o", str(exe)], check=True)
        raise SystemExit(subprocess.run([str(exe)]).returncode)
