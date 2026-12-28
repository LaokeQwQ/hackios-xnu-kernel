#!/usr/bin/env python3
"""Host ASan+UBSan and UEFI cross-compile tests for xnuloader/device_identity.h.

Verifies:
  1. Freestanding FIPS 180-4 SHA-256 against NIST test vectors (empty, 1-block, 2-block).
  2. Read-only Qualcomm SMEM SMEM_HW_SW_BUILD_ID (item 137) extraction across:
     - partitioned $TOC at end-of-SMEM + global $PRT (0xfffe, 0xfffe) uncached forward entry
     - partitioned $TOC at offset 0 + global $PRT cached backward entry
     - legacy SMEM toc[137] table fallback
     - malformed/truncated/zero-serial_num/bad-fmt/out-of-bounds rejection
  3. Domain-separated irreversible derivation:
     - determinism and distinctness across seeds (varying serial_num, qfprom_chip_id, foundry_id)
     - exact Apple-safe 32-char alphabet [0-9A-HJ-NP-TV-Y] (no I, O, U, Z), 10-char serial, 17-char MLB
     - distinct LAA unicast Wi-Fi & BT MACs ((b0 & 0x03) == 0x02)
     - positive 53-bit non-zero ECID (0x0001000000000000..0x001FFFFFFFFFFFFF)
     - NULL / all-zero seed fallback to historical fixed placeholders
  4. UEFI memory-map guard xnuloader_memmap_covers() + xnuloader_resolve_device_identity_from()
     (covered, partial, absent, EfiUnusableMemory rejected, non-annibale/QEMU guard).
  5. Real freestanding AArch64 UEFI compile (both generic and -DDIRECT_PHONE_PLAT) + lld-link
     into a temporary directory, plus static privacy and line-count invariants.
"""
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
XNULOADER = ROOT / "xnuloader"

HARNESS_C = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "efi.h"
#include "device_identity.h"

static void
hex_digest(const uint8_t d[32], char out[65])
{
	static const char hex[] = "0123456789abcdef";
	for (unsigned i = 0; i < 32u; i++) {
		out[i * 2u] = hex[d[i] >> 4];
		out[i * 2u + 1u] = hex[d[i] & 0xfu];
	}
	out[64] = '\0';
}

static void
test_sha256_nist(void)
{
	uint8_t d[32];
	char hex[65];

	xnuloader_sha256((const uint8_t *)"", 0u, d);
	hex_digest(d, hex);
	assert(strcmp(hex, "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855") == 0);

	const char *abc = "abc";
	xnuloader_sha256((const uint8_t *)abc, 3u, d);
	hex_digest(d, hex);
	assert(strcmp(hex, "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad") == 0);

	const char *two_blk = "abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq";
	xnuloader_sha256((const uint8_t *)two_blk, strlen(two_blk), d);
	hex_digest(d, hex);
	assert(strcmp(hex, "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1") == 0);
	printf("  [PASS] FIPS 180-4 SHA-256 NIST vectors\n");
}

static void
put16(uint8_t *p, uint16_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
}

static void
put32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
	p[2] = (uint8_t)(v >> 16);
	p[3] = (uint8_t)(v >> 24);
}

static void
fill_socinfo(uint8_t *dst, uint32_t fmt, uint32_t soc_id, uint32_t foundry,
    uint32_t serial_num, uint32_t qfprom_chip_id)
{
	memset(dst, 0, 0x80u);
	put32(dst + 0x00u, fmt);
	put32(dst + 0x04u, soc_id);
	put32(dst + 0x5cu, foundry);
	put32(dst + 0x60u, serial_num);
	put32(dst + 0x78u, qfprom_chip_id);
}

static void
test_smem_parsing(void)
{
	const uint32_t smem_sz = 0x20000u;
	uint8_t *smem = (uint8_t *)calloc(1u, smem_sz);
	assert(smem != NULL);
	uint8_t seed[XNULOADER_ID_SEED_BYTES];

	/* 1. Partitioned $TOC at smem_sz - 0x1000, global $PRT uncached forward entry (with preceding dummy item). */
	uint32_t toc = smem_sz - 0x1000u;
	memcpy(smem + toc, "$TOC", 4u);
	put32(smem + toc + 8u, 2u); /* 2 entries */
	/* Entry 0: non-global (host 0, 2) -> skipped */
	put32(smem + toc + 32u + 0u, 0x2000u);
	put32(smem + toc + 32u + 4u, 0x2000u);
	put16(smem + toc + 32u + 12u, 0u);
	put16(smem + toc + 32u + 14u, 2u);
	/* Entry 1: global (0xfffe, 0xfffe) */
	uint32_t part = 0x4000u;
	uint32_t psz = 0x4000u;
	put32(smem + toc + 32u + 48u + 0u, part);
	put32(smem + toc + 32u + 48u + 4u, psz);
	put16(smem + toc + 32u + 48u + 12u, 0xfffeu);
	put16(smem + toc + 32u + 48u + 14u, 0xfffeu);
	put32(smem + toc + 32u + 48u + 16u, 64u);
	memcpy(smem + part, "$PRT", 4u);
	put16(smem + part + 4u, 0xfffeu);
	put16(smem + part + 6u, 0xfffeu);
	put32(smem + part + 8u, psz);
	/* Item A: id=42, size=32 at part + 32 */
	put16(smem + part + 32u + 0u, XNULOADER_SMEM_CANARY);
	put16(smem + part + 32u + 2u, 42u);
	put32(smem + part + 32u + 4u, 32u);
	/* Item B: id=137, size=0x88 (pad_data=8 -> payload 0x80) at part + 32 + 16 + 32 = part + 80 */
	uint32_t e2 = 80u;
	put16(smem + part + e2 + 0u, XNULOADER_SMEM_CANARY);
	put16(smem + part + e2 + 2u, XNULOADER_SMEM_ITEM_SOCINFO);
	put32(smem + part + e2 + 4u, 0x88u);
	put16(smem + part + e2 + 8u, 8u);
	fill_socinfo(smem + part + e2 + 16u, 0x00000013u, 618u, 3u, 0x12345678u, 0x9abcdef0u);
	put32(smem + part + 12u, e2 + 16u + 0x88u); /* free_uncached */
	put32(smem + part + 16u, psz - 64u);        /* free_cached */

	assert(xnuloader_read_smem_socinfo_seed(smem, smem_sz, seed) == 1);
	assert(xnuloader_le32(seed + 0u) == 618u);
	assert(xnuloader_le32(seed + 4u) == 3u);
	assert(xnuloader_le32(seed + 8u) == 0x12345678u);
	assert(xnuloader_le32(seed + 12u) == 0x9abcdef0u);

	/* Zero serial_num must be rejected */
	put32(smem + part + e2 + 16u + 0x60u, 0u);
	assert(xnuloader_read_smem_socinfo_seed(smem, smem_sz, seed) == 0);

	/* Bad major version or fmt < 10 must be rejected */
	put32(smem + part + e2 + 16u + 0x60u, 0x12345678u);
	put32(smem + part + e2 + 16u + 0x00u, 0x00010013u);
	assert(xnuloader_read_smem_socinfo_seed(smem, smem_sz, seed) == 0);
	put32(smem + part + e2 + 16u + 0x00u, 0x00000009u);
	assert(xnuloader_read_smem_socinfo_seed(smem, smem_sz, seed) == 0);

	/* fmt==10 (no qfprom_chip_id) succeeds with qfprom_chip_id == 0 */
	put32(smem + part + e2 + 16u + 0x00u, 0x0000000au);
	assert(xnuloader_read_smem_socinfo_seed(smem, smem_sz, seed) == 1);
	assert(xnuloader_le32(seed + 12u) == 0u);

	/* 2. Partitioned $TOC at offset 0, global $PRT cached backward entry */
	memset(smem, 0, smem_sz);
	memcpy(smem, "$TOC", 4u);
	put32(smem + 8u, 1u);
	put32(smem + 32u + 0u, part);
	put32(smem + 32u + 4u, psz);
	put16(smem + 32u + 12u, 0xfffeu);
	put16(smem + 32u + 14u, 0xfffeu);
	put32(smem + 32u + 16u, 64u);
	memcpy(smem + part, "$PRT", 4u);
	put32(smem + part + 8u, psz);
	put32(smem + part + 12u, 32u); /* no uncached entries */
	uint32_t at = psz - 64u;
	uint32_t data_off = at - 0x80u;
	put32(smem + part + 16u, data_off); /* free_cached */
	put16(smem + part + at + 0u, XNULOADER_SMEM_CANARY);
	put16(smem + part + at + 2u, XNULOADER_SMEM_ITEM_SOCINFO);
	put32(smem + part + at + 4u, 0x80u);
	fill_socinfo(smem + part + data_off, 0x00000010u, 618u, 5u, 0xdeadbeefu, 0x00c0ffeeu);

	assert(xnuloader_read_smem_socinfo_seed(smem, smem_sz, seed) == 1);
	assert(xnuloader_le32(seed + 4u) == 5u);
	assert(xnuloader_le32(seed + 8u) == 0xdeadbeefu);
	assert(xnuloader_le32(seed + 12u) == 0x00c0ffeeu);

	/* 3. Legacy SMEM toc[137] fallback */
	memset(smem, 0, smem_sz);
	put32(smem + 0xc0u, 1u); /* initialized */
	uint32_t leg = 0xd0u + XNULOADER_SMEM_ITEM_SOCINFO * 16u;
	put32(smem + leg + 0u, 1u);
	put32(smem + leg + 4u, 0x3000u);
	put32(smem + leg + 8u, 0x80u);
	put32(smem + leg + 12u, 0u);
	fill_socinfo(smem + 0x3000u, 0x00000012u, 618u, 1u, 0x55aa1122u, 0x33445566u);
	assert(xnuloader_read_smem_socinfo_seed(smem, smem_sz, seed) == 1);
	assert(xnuloader_le32(seed + 8u) == 0x55aa1122u);
	assert(xnuloader_le32(seed + 12u) == 0x33445566u);

	/* Out-of-bounds legacy offset rejected */
	put32(smem + leg + 4u, smem_sz - 0x40u);
	assert(xnuloader_read_smem_socinfo_seed(smem, smem_sz, seed) == 0);

	/* Empty / NULL rejected */
	memset(smem, 0, smem_sz);
	assert(xnuloader_read_smem_socinfo_seed(smem, smem_sz, seed) == 0);
	assert(xnuloader_read_smem_socinfo_seed(NULL, smem_sz, seed) == 0);

	free(smem);
	printf("  [PASS] SMEM item 137 parser (partitioned uncached/cached + legacy + fuzz rejection)\n");
}

static void
assert_apple_charset(const char *s, size_t want_len)
{
	static const char alpha[] = "0123456789ABCDEFGHJKLMNPQRSTVWXY";
	assert(strlen(s) == want_len);
	for (size_t i = 0; i < want_len; i++) {
		assert(strchr(alpha, s[i]) != NULL);
		assert(s[i] != 'I' && s[i] != 'O' && s[i] != 'U' && s[i] != 'Z');
	}
}

static void
test_derivation_properties(void)
{
	struct xnuloader_device_identity fb1, fb2, id_a1, id_a2, id_b, id_c;
	uint8_t zero_seed[16] = { 0 };
	uint8_t seed_a[16] = { 0x6a, 0x02, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00,
	                       0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88 };
	uint8_t seed_b[16] = { 0x6a, 0x02, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00,
	                       0x12, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88 };
	uint8_t seed_c[16] = { 0x6a, 0x02, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00,
	                       0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x89 };

	/* Fallback on NULL and all-zero seed */
	xnuloader_derive_device_identity(NULL, 0u, &fb1);
	xnuloader_derive_device_identity(zero_seed, sizeof(zero_seed), &fb2);
	assert(fb1.derived == 0 && fb2.derived == 0);
	assert(strcmp(fb1.serial_number, XNULOADER_FALLBACK_SERIAL) == 0);
	assert(strcmp(fb1.mlb_serial_number, XNULOADER_FALLBACK_MLB) == 0);
	assert(fb1.unique_chip_id == XNULOADER_FALLBACK_ECID);
	assert(memcmp(&fb1, &fb2, sizeof(fb1)) == 0);

	/* Determinism */
	xnuloader_derive_device_identity(seed_a, sizeof(seed_a), &id_a1);
	xnuloader_derive_device_identity(seed_a, sizeof(seed_a), &id_a2);
	assert(id_a1.derived == 1);
	assert(memcmp(&id_a1, &id_a2, sizeof(id_a1)) == 0);

	/* Format invariants */
	assert_apple_charset(id_a1.serial_number, XNULOADER_SERIAL_LEN);
	assert_apple_charset(id_a1.mlb_serial_number, XNULOADER_MLB_LEN);
	assert(strcmp(id_a1.serial_number, XNULOADER_FALLBACK_SERIAL) != 0);
	assert(strcmp(id_a1.mlb_serial_number, XNULOADER_FALLBACK_MLB) != 0);
	assert((id_a1.wifi_mac[0] & 0x03u) == 0x02u);
	assert((id_a1.bt_mac[0] & 0x03u) == 0x02u);
	assert(memcmp(id_a1.wifi_mac, id_a1.bt_mac, 6u) != 0);
	assert(id_a1.unique_chip_id >= 0x0001000000000000ULL);
	assert(id_a1.unique_chip_id <= 0x001fffffffffffffULL);
	assert(id_a1.unique_chip_id != XNULOADER_FALLBACK_ECID);

	/* Distinctness on 1-bit change in serial_num or qfprom_chip_id */
	xnuloader_derive_device_identity(seed_b, sizeof(seed_b), &id_b);
	xnuloader_derive_device_identity(seed_c, sizeof(seed_c), &id_c);
	assert(strcmp(id_a1.serial_number, id_b.serial_number) != 0);
	assert(strcmp(id_a1.mlb_serial_number, id_b.mlb_serial_number) != 0);
	assert(id_a1.unique_chip_id != id_b.unique_chip_id);
	assert(memcmp(id_a1.wifi_mac, id_b.wifi_mac, 6u) != 0);
	assert(memcmp(id_a1.bt_mac, id_b.bt_mac, 6u) != 0);
	assert(strcmp(id_a1.serial_number, id_c.serial_number) != 0);
	assert(id_a1.unique_chip_id != id_c.unique_chip_id);

	/* Domain separation: serial prefix must not equal mlb prefix */
	assert(strncmp(id_a1.serial_number, id_a1.mlb_serial_number, XNULOADER_SERIAL_LEN) != 0);

	printf("  [PASS] domain-separated derivation invariants & distinctness\n");
}

static efi_memory_descriptor g_mock_descs[4];
static uint32_t g_mock_count = 0;

static efi_status EFIAPI
mock_get_memory_map(uint64_t *size, void *map, uint64_t *key, uint64_t *desc_size, uint32_t *desc_ver)
{
	uint64_t need = (uint64_t)g_mock_count * sizeof(efi_memory_descriptor);
	*desc_size = sizeof(efi_memory_descriptor);
	*desc_ver = 1u;
	*key = 1u;
	if (*size < need) {
		*size = need;
		return EFI_BUFFER_TOO_SMALL;
	}
	memcpy(map, g_mock_descs, (size_t)need);
	*size = need;
	return 0u;
}

static void
test_uefi_memmap_guard(void)
{
	efi_boot_services bs;
	memset(&bs, 0, sizeof(bs));
	bs.get_memory_map = mock_get_memory_map;

	const uint32_t smem_sz = 0x20000u;
	uint8_t *smem = (uint8_t *)calloc(1u, smem_sz);
	assert(smem != NULL);
	put32(smem + 0xc0u, 1u);
	uint32_t leg = 0xd0u + XNULOADER_SMEM_ITEM_SOCINFO * 16u;
	put32(smem + leg + 0u, 1u);
	put32(smem + leg + 4u, 0x2000u);
	put32(smem + leg + 8u, 0x80u);
	fill_socinfo(smem + 0x2000u, 0x00000013u, 618u, 2u, 0xabcdef01u, 0x13572468u);

	struct xnuloader_device_identity out;

	/* Covered by EfiReservedMemoryType (0) + is_annibale == 1 -> derived */
	g_mock_count = 1u;
	g_mock_descs[0].type = 0u;
	g_mock_descs[0].phys_start = XNULOADER_SMEM_PHYS;
	g_mock_descs[0].pages = XNULOADER_SMEM_SIZE >> 12;
	assert(xnuloader_memmap_covers(&bs, XNULOADER_SMEM_PHYS, smem_sz) == 1);
	xnuloader_resolve_device_identity_from(1, &bs, XNULOADER_SMEM_PHYS, smem, smem_sz, &out);
	assert(out.derived == 1);
	assert_apple_charset(out.serial_number, XNULOADER_SERIAL_LEN);

	/* QEMU / non-annibale -> never reads SMEM, falls back cleanly (including production wrapper) */
	xnuloader_resolve_device_identity_from(0, &bs, XNULOADER_SMEM_PHYS, smem, smem_sz, &out);
	assert(out.derived == 0);
	assert(strcmp(out.serial_number, XNULOADER_FALLBACK_SERIAL) == 0);
	xnuloader_resolve_device_identity(0, &bs, &out);
	assert(out.derived == 0);
	assert(strcmp(out.serial_number, XNULOADER_FALLBACK_SERIAL) == 0);

	/* Partial coverage rejected (including production wrapper: must never dereference SMEM_PHYS) */
	g_mock_descs[0].pages = 0x10u; /* only 64 KiB < 128 KiB */
	assert(xnuloader_memmap_covers(&bs, XNULOADER_SMEM_PHYS, smem_sz) == 0);
	xnuloader_resolve_device_identity_from(1, &bs, XNULOADER_SMEM_PHYS, smem, smem_sz, &out);
	assert(out.derived == 0);
	xnuloader_resolve_device_identity(1, &bs, &out);
	assert(out.derived == 0);

	/* EfiUnusableMemory (type 8) rejected */
	g_mock_descs[0].type = 8u;
	g_mock_descs[0].pages = XNULOADER_SMEM_SIZE >> 12;
	assert(xnuloader_memmap_covers(&bs, XNULOADER_SMEM_PHYS, smem_sz) == 0);

	/* Overflow descriptor pages rejected */
	g_mock_descs[0].type = 0u;
	g_mock_descs[0].pages = UINT64_MAX >> 10;
	assert(xnuloader_memmap_covers(&bs, XNULOADER_SMEM_PHYS, smem_sz) == 0);

	free(smem);
	printf("  [PASS] UEFI memory-map guard & QEMU fallback\n");
}

int
main(void)
{
	test_sha256_nist();
	test_smem_parsing();
	test_derivation_properties();
	test_uefi_memmap_guard();
	return 0;
}
'''


def test_static_invariants() -> None:
    loader_05 = (XNULOADER / "loader_05_layout_run_kernel.inc").read_text()
    lines = loader_05.splitlines()
    assert len(lines) <= 1200, f"loader_05_layout_run_kernel.inc has {len(lines)} lines (> 1200)"
    assert "xnuloader_resolve_device_identity(" in loader_05
    # Must never print raw hardware seed or derived ID fields in loader logs.
    for pat in (
        r'print\([^;\n]*(?:hw_seed|serial_num|qfprom_chip_id)',
        r'print\([^;\n]*dev_id\.(?:serial_number|mlb_serial_number|unique_chip_id|wifi_mac|bt_mac)',
    ):
        assert re.search(pat, loader_05) is None, f"forbidden identity/seed log pattern matched: {pat}"
    dev_h = (XNULOADER / "device_identity.h").read_text()
    assert len(dev_h.splitlines()) <= 1200
    assert "0x221c8000" not in dev_h.lower(), "must not touch unmapped QFPROM MMIO directly"
    print(f"  [PASS] static invariants (loader_05={len(lines)}L <= 1200L, zero seed/ID logging)")


def test_uefi_cross_compile(tmpdir: Path) -> None:
    clang = shutil.which("clang")
    lld = shutil.which("lld-link")
    if not clang:
        print("  [SKIP] clang not on PATH")
        return
    common = [
        clang,
        "--target=aarch64-unknown-windows",
        "-ffreestanding", "-fno-builtin", "-fno-stack-protector", "-fshort-wchar",
        "-mgeneral-regs-only", "-O1", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
        '-DLOADER_VERSION="test-host"',
    ]
    linked = 0
    for label, extra in (("generic", []), ("phone", ["-DDIRECT_PHONE_PLAT", "-Wno-unused-function"])):
        obj = tmpdir / f"loader-{label}.obj"
        efi = tmpdir / f"loader-{label}.efi"
        res = subprocess.run(
            common + extra + ["-c", str(XNULOADER / "loader.c"), "-o", str(obj)],
            cwd=XNULOADER,
            capture_output=True, text=True, check=True,
        )
        assert "device_identity.h" not in res.stderr, f"warning in device_identity.h: {res.stderr}"
        assert "loader_05_layout_run_kernel.inc" not in res.stderr, f"warning in loader_05: {res.stderr}"
        if lld:
            subprocess.run(
                [lld, "/subsystem:efi_application", "/entry:efi_main",
                 "/nodefaultlib", "/base:0xA1000000", f"/out:{efi}", str(obj)],
                check=True,
            )
            assert efi.is_file() and efi.stat().st_size > 16384
            linked += 1
    suffix = f", linked {linked}/2 EFI images" if lld else ", compile-only (lld-link not on PATH)"
    print(f"  [PASS] freestanding AArch64 UEFI compile (generic & DIRECT_PHONE_PLAT, -Werror{suffix})")


def main() -> int:
    with tempfile.TemporaryDirectory(prefix="dev-id-t-") as td:
        tmpdir = Path(td)
        harness = tmpdir / "harness.c"
        binary = tmpdir / "harness"
        harness.write_text(HARNESS_C)
        subprocess.run(
            ["clang", "-std=c11", "-O1", "-g", "-Wall", "-Wextra", "-Werror", "-Wconversion",
             "-fsanitize=address,undefined", f"-I{XNULOADER}", str(harness), "-o", str(binary)],
            check=True,
        )
        subprocess.run([str(binary)], check=True)
        test_static_invariants()
        test_uefi_cross_compile(tmpdir)
    print("PASS: all xnuloader device_identity tests passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
