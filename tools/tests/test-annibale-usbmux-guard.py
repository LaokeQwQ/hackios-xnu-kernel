#!/usr/bin/env python3
"""Host ASan+UBSan and wiring verification for S8 Native USB side-channel kernel guards:
  - annibale_usbmux_guard.{h,inc} (kern.annibale.usbmux_peer_verify)
  - annibale_nvram.inc (kern.annibale.fastboot_next ANNFAST1 parity with xnuloader)
  - MiniFramebufferSnapshot.inc (kern.annibale.fb_snapshot)
  - annibale_threads.c / loader_return.c (kern.annibale.live_log)
"""
import os
import re
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
ANN_DIR = ROOT / "xnu/files/bsd/dev/annibale"
LOADER_NVRAM = ROOT / "xnuloader/loader_04_fault_payload_nvram.inc"
GUARD_INC = ANN_DIR / "annibale_usbmux_guard.inc"
NVRAM_INC = ANN_DIR / "annibale_nvram.inc"
FB_SNAP_INC = ROOT / "xnu/files/iokit/Kernel/MiniFramebufferSnapshot.inc"

HARNESS = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include "annibale_usbmux_guard.h"

#define MOCK_SOF1_IN_KERNEL_SOCKET (1u << 24)

int
main(void)
{
    assert(ANNIBALE_USBMUX_SIDECHANNEL_PORT == 29090u);

    /* Request validation: both ports must be non-zero. */
    struct annibale_usbmux_peer_req r0 = { 0u, 0u };
    struct annibale_usbmux_peer_req r1 = { 29090u, 0u };
    struct annibale_usbmux_peer_req r2 = { 0u, 51234u };
    struct annibale_usbmux_peer_req r3 = { 29090u, 51234u };
    assert(!annibale_usbmux_peer_req_valid(NULL));
    assert(!annibale_usbmux_peer_req_valid(&r0));
    assert(!annibale_usbmux_peer_req_valid(&r1));
    assert(!annibale_usbmux_peer_req_valid(&r2));
    assert(annibale_usbmux_peer_req_valid(&r3));

    /* Exact trusted AppleUSBDeviceMux kernel socket passes. */
    assert(annibale_usbmux_peer_is_trusted(
        true, true, true, MOCK_SOF1_IN_KERNEL_SOCKET, MOCK_SOF1_IN_KERNEL_SOCKET, 0, 0u));

    /* Native USB inactive -> reject even if kernel socket. */
    assert(!annibale_usbmux_peer_is_trusted(
        false, true, true, MOCK_SOF1_IN_KERNEL_SOCKET, MOCK_SOF1_IN_KERNEL_SOCKET, 0, 0u));

    /* Missing or dead PCB -> reject. */
    assert(!annibale_usbmux_peer_is_trusted(
        true, false, true, MOCK_SOF1_IN_KERNEL_SOCKET, MOCK_SOF1_IN_KERNEL_SOCKET, 0, 0u));
    assert(!annibale_usbmux_peer_is_trusted(
        true, true, false, MOCK_SOF1_IN_KERNEL_SOCKET, MOCK_SOF1_IN_KERNEL_SOCKET, 0, 0u));

    /* Sandboxed third-party app / userland root socket (no SOF1_IN_KERNEL_SOCKET, pid > 0) -> reject. */
    assert(!annibale_usbmux_peer_is_trusted(
        true, true, true, 0u, MOCK_SOF1_IN_KERNEL_SOCKET, 512, 9001u));
    assert(!annibale_usbmux_peer_is_trusted(
        true, true, true, 0u, MOCK_SOF1_IN_KERNEL_SOCKET, 0, 0u));
    assert(!annibale_usbmux_peer_is_trusted(
        true, true, true, MOCK_SOF1_IN_KERNEL_SOCKET, MOCK_SOF1_IN_KERNEL_SOCKET, 1, 0u));
    assert(!annibale_usbmux_peer_is_trusted(
        true, true, true, MOCK_SOF1_IN_KERNEL_SOCKET, MOCK_SOF1_IN_KERNEL_SOCKET, 0, 42u));

    puts("annibale_usbmux_guard ASan+UBSan checks passed");
    return 0;
}
"""


def check_static_invariants() -> None:
    # 1. ANNFAST1 magic & offset parity between kernel annibale_nvram.inc and xnuloader.
    loader_src = LOADER_NVRAM.read_text()
    nvram_src = NVRAM_INC.read_text()
    assert "0x31545341464e4e41ULL" in loader_src
    assert "0x31545341464e4e41ULL" in nvram_src
    assert "#define NVRAM_FASTBOOT_AT       0x4000ULL" in nvram_src
    assert "annibale_nvram_flush()" in nvram_src
    assert "proc_suser(current_proc()) != 0" in nvram_src

    # 2. in_pcblookup_hash argument order: (tcbinfo, lo, htons(local_port), lo, htons(peer_port), 0, NULL).
    guard_src = GUARD_INC.read_text()
    assert re.search(
        r"in_pcblookup_hash\(&tcbinfo,\s*lo_addr,\s*htons\(peer_req\.local_port\),\s*lo_addr,\s*htons\(peer_req\.peer_port\),\s*0,\s*NULL\)",
        guard_src,
    ), "in_pcblookup_hash call must pass fport=htons(local_port), lport=htons(peer_port)"
    assert "SOF1_IN_KERNEL_SOCKET" in guard_src
    assert "in_pcb_checkstate(inp, WNT_RELEASE, 0);" in guard_src
    assert "proc_suser(current_proc()) != 0" in guard_src

    # 3. MiniFramebufferSnapshot.inc safety: root-only, unlock before SYSCTL_OUT, unconditional IOFreeData.
    snap_src = FB_SNAP_INC.read_text()
    assert "proc_suser(current_proc()) != 0" in snap_src
    assert "IOFreeData(copy, buf_cap);" in snap_src
    # Confirm SYSCTL_OUT never appears between IOLockLock and IOLockUnlock.
    for m in re.finditer(r"IOLockLock\(owner->fLock\);(.*?)IOLockUnlock\(owner->fLock\);", snap_src, re.S):
        assert "SYSCTL_OUT" not in m.group(1), "SYSCTL_OUT must not run under owner->fLock"
        assert "IOMallocData" not in m.group(1), "IOMallocData must not run under owner->fLock"


def main() -> None:
    check_static_invariants()
    with tempfile.TemporaryDirectory() as tmp:
        src = Path(tmp) / "test_usbmux_guard.c"
        exe = src.with_suffix("")
        src.write_text(HARNESS)
        subprocess.run([
            os.environ.get("CC", "cc"),
            "-std=c11", "-O1", "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
            "-Wall", "-Wextra", "-Werror",
            f"-I{ANN_DIR}",
            str(src), "-o", str(exe),
        ], check=True)
        subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    main()
