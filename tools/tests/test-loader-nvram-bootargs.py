#!/usr/bin/env python3
"""Host ASan+UBSan and freestanding aarch64-unknown-windows tests for
xnuloader/loader_04b_nvram_bootargs.inc.

Verifies:
  1. CHRP NVRAM bank Adler-32 + header checksum validation (corrupt banks refused).
  2. Extraction of plain `annibale-boot-args=` and GUID-prefixed entries across
     multi-partition CHRP banks (skipping non-common partitions).
  3. Exact 12-key allowlist & integer bounds matching annibale_settings_catalog.inc
     (including cpufreq_mhz zero-or-[1200..4320], pmic_adc5 0..2, torch_max_s 0..3600).
  4. Hard rejection of boot-critical keys (rd, rootdev, ufs_native, usb_handoff,
     boot_defaults, cpus, physbase, memsize, debug, serial, shell metacharacters,
     negative numbers, duplicates, overflow).
  5. Complete bypass when payload cmdline contains `boot_defaults=0` or
     `annibale_nvram_args=0`.
  6. Safe token-aligned boundary capping (never splits a token across cmdline_cap).
  7. Freestanding aarch64-unknown-windows (-ffreestanding -mgeneral-regs-only
     -Wall -Wextra -Werror) compilation check matching xnuloader build flags.
"""
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
LOADER_DIR = ROOT / "xnuloader"
INC_FILE = LOADER_DIR / "loader_04b_nvram_bootargs.inc"

HARNESS_C = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "loader_04b_nvram_bootargs.inc"

#define BANK_SIZE 0x2000u

static void write_chrp_hdr(uint8_t *h, uint8_t sig, uint32_t bytes, const char *name) {
    uint16_t blocks = (uint16_t)(bytes / 16u);
    memset(h, 0, 16u);
    h[0] = sig;
    h[2] = (uint8_t)(blocks & 0xffu);
    h[3] = (uint8_t)(blocks >> 8);
    memcpy(h + 4, name, strlen(name));
    h[1] = nba_chrp_sum(h);
}

static void seal_bank(uint8_t *bank, uint32_t gen) {
    bank[20] = (uint8_t)(gen & 0xffu);
    bank[21] = (uint8_t)((gen >> 8) & 0xffu);
    bank[22] = (uint8_t)((gen >> 16) & 0xffu);
    bank[23] = (uint8_t)((gen >> 24) & 0xffu);
    uint32_t ad = nba_adler32(bank, BANK_SIZE);
    bank[16] = (uint8_t)(ad & 0xffu);
    bank[17] = (uint8_t)((ad >> 8) & 0xffu);
    bank[18] = (uint8_t)((ad >> 16) & 0xffu);
    bank[19] = (uint8_t)((ad >> 24) & 0xffu);
}

static void build_bank(uint8_t *bank, const char *entries[], size_t count, int with_system_part) {
    memset(bank, 0, BANK_SIZE);
    write_chrp_hdr(bank, 0x5au, 0x20u, "nvram");
    size_t common_off = 0x20u;
    if (with_system_part) {
        write_chrp_hdr(bank + 0x20u, 0x70u, 0x100u, "system");
        const char *sys_kv = "annibale-boot-args=rd=md0 syssleep=1";
        memcpy(bank + 0x30u, sys_kv, strlen(sys_kv) + 1u);
        common_off = 0x120u;
    }
    write_chrp_hdr(bank + common_off, 0x70u, (uint32_t)(BANK_SIZE - common_off), "common");
    size_t pos = common_off + 16u;
    for (size_t i = 0; i < count; i++) {
        size_t n = strlen(entries[i]) + 1u;
        assert(pos + n < BANK_SIZE);
        memcpy(bank + pos, entries[i], n);
        pos += n;
    }
    seal_bank(bank, 7u);
}

static void test_chrp_extraction_and_corruption(void) {
    uint8_t bank[BANK_SIZE];
    const char *entries[] = {
        "backlight-level=5972",
        "annibale-boot-args=syssleep=1 nfc=1 torch_max_s=300",
        "StartupMute=1",
    };
    build_bank(bank, entries, 3, 1);

    size_t vlen = 0;
    const char *v = nvram_find_annibale_bootargs(bank, sizeof(bank), &vlen);
    assert(v != NULL);
    assert(vlen == strlen("syssleep=1 nfc=1 torch_max_s=300"));
    assert(memcmp(v, "syssleep=1 nfc=1 torch_max_s=300", vlen) == 0);

    /* Corrupt a single payload byte -> Adler-32 fails -> refused */
    bank[0x150] ^= 0x01u;
    assert(nvram_find_annibale_bootargs(bank, sizeof(bank), &vlen) == NULL);
    bank[0x150] ^= 0x01u;

    /* Corrupt CHRP header checksum -> refused */
    bank[1] ^= 0x01u;
    assert(nvram_find_annibale_bootargs(bank, sizeof(bank), &vlen) == NULL);

    /* GUID-prefixed key also extracted */
    const char *guid_entries[] = {
        "7C436110-AB2A-4BBB-A880-FE41995C9F82:annibale-boot-args=fb_relbuf=1 pmic_adc5=2",
    };
    build_bank(bank, guid_entries, 1, 0);
    v = nvram_find_annibale_bootargs(bank, sizeof(bank), &vlen);
    assert(v != NULL && vlen == strlen("fb_relbuf=1 pmic_adc5=2"));
    puts("  [PASS] CHRP bank integrity, multi-partition skip & GUID key extraction");
}

static void test_allowlist_and_denylist(void) {
    char out[NBA_MAX_OUT_LEN + 1u];
    const char *dirty =
        "rd=md0 rootdev=disk0 ufs=0 ufs_native=0 usb_handoff=stop-test boot_defaults=0 "
        "cpus=1 physbase=0x1000 memsize=0x2000 debug=0x144 serial=3 autounlock=0 "
        "torch_max_s=9999 torch_max_s=-1 torch_max_s=180 "
        "cpufreq_mhz=500 cpufreq_mhz=1199 cpufreq_mhz=2400 "
        "nfc=1 ir=0 mesa=1 gpu_log=1 syssleep=0 syssleep=1 "
        "fb_relbuf=1 ipa_q6_halt=1 fb_dim_dcs=1 annibale_usb=1 pmic_adc5=5 pmic_adc5=2 "
        "evil=$(reboot) extra=1";
    size_t n = nvram_sanitize_annibale_bootargs(dirty, strlen(dirty), out, sizeof(out));
    assert(n > 0u && n <= NBA_MAX_OUT_LEN);
    assert(strcmp(out,
        "torch_max_s=180 cpufreq_mhz=2400 nfc=1 ir=0 mesa=1 gpu_log=1 "
        "syssleep=1 fb_relbuf=1 ipa_q6_halt=1 fb_dim_dcs=1 annibale_usb=1 pmic_adc5=2") == 0);

    /* cpufreq_mhz=0 is explicitly valid (unlimited) */
    const char *zero_cap = "cpufreq_mhz=0";
    n = nvram_sanitize_annibale_bootargs(zero_cap, strlen(zero_cap), out, sizeof(out));
    assert(strcmp(out, "cpufreq_mhz=0") == 0);

    /* All forbidden/invalid yields empty output */
    const char *all_bad = "rd=md0 usb_handoff=1 boot_defaults=0 syssleep=2 nfc=abc";
    n = nvram_sanitize_annibale_bootargs(all_bad, strlen(all_bad), out, sizeof(out));
    assert(n == 0u && out[0] == '\0');
    puts("  [PASS] 12-key allowlist, bounds, dedup & boot-critical key rejection");
}

static void test_append_bypass_and_bounds(void) {
    uint8_t bank[BANK_SIZE];
    const char *entries[] = {
        "annibale-boot-args=nfc=1 syssleep=1 fb_relbuf=1",
    };
    build_bank(bank, entries, 1, 0);

    /* Normal append adds space-separated sanitized tokens */
    char cmd[256];
    snprintf(cmd, sizeof(cmd), "fbwidth=1206 fbheight=2622");
    size_t len = strlen(cmd);
    size_t added = nvram_append_annibale_bootargs(bank, sizeof(bank), cmd, &len, sizeof(cmd));
    assert(added == strlen(" nfc=1 syssleep=1 fb_relbuf=1"));
    assert(strcmp(cmd, "fbwidth=1206 fbheight=2622 nfc=1 syssleep=1 fb_relbuf=1") == 0);
    assert(len == strlen(cmd));

    /* Bypass on boot_defaults=0 */
    snprintf(cmd, sizeof(cmd), "boot_defaults=0 serial=3");
    len = strlen(cmd);
    assert(nvram_append_annibale_bootargs(bank, sizeof(bank), cmd, &len, sizeof(cmd)) == 0u);
    assert(strcmp(cmd, "boot_defaults=0 serial=3") == 0);

    /* Bypass on annibale_nvram_args=0 */
    snprintf(cmd, sizeof(cmd), "fbwidth=1206 annibale_nvram_args=0");
    len = strlen(cmd);
    assert(nvram_append_annibale_bootargs(bank, sizeof(bank), cmd, &len, sizeof(cmd)) == 0u);
    assert(strcmp(cmd, "fbwidth=1206 annibale_nvram_args=0") == 0);

    /* Tight buffer never splits a token mid-word */
    char tight[24];
    snprintf(tight, sizeof(tight), "fb=1"); /* 4 bytes; + " nfc=1" = 10; + " syssleep=1" = 21; + " fb_relbuf=1" = 33 (>23) */
    len = strlen(tight);
    added = nvram_append_annibale_bootargs(bank, sizeof(bank), tight, &len, sizeof(tight));
    assert(strcmp(tight, "fb=1 nfc=1 syssleep=1") == 0);
    assert(len == 21u && added == 17u);
    puts("  [PASS] cmdline append, boot_defaults=0 / annibale_nvram_args=0 bypass & token boundary safety");
}

static void test_safemode_oneshot_and_preservation(void) {
    uint8_t bank[BANK_SIZE], snapshot[BANK_SIZE];
    char cmd[256];
    size_t len, added;

    /* Mode 1: skips annibale-boot-args and appends annibale_safemode=1; NVRAM untouched. */
    const char *m1[] = {
        "annibale-boot-args=nfc=1 syssleep=1 fb_relbuf=1",
        "annibale-safemode=1",
    };
    build_bank(bank, m1, 2, 1);
    memcpy(snapshot, bank, sizeof(bank));
    assert(nvram_read_annibale_safemode(bank, sizeof(bank)) == 1);
    snprintf(cmd, sizeof(cmd), "fbwidth=1206");
    len = strlen(cmd);
    added = nvram_append_annibale_bootargs(bank, sizeof(bank), cmd, &len, sizeof(cmd));
    assert(strcmp(cmd, "fbwidth=1206 annibale_safemode=1") == 0);
    assert(added == strlen(" annibale_safemode=1") && len == strlen(cmd));
    assert(memcmp(bank, snapshot, sizeof(bank)) == 0);

    /* Mode 2 (GUID-prefixed): skips annibale-boot-args and appends both safe flags. */
    const char *m2[] = {
        "annibale-boot-args=nfc=1 syssleep=1",
        "7C436110-AB2A-4BBB-A880-FE41995C9F82:annibale-safemode=2",
    };
    build_bank(bank, m2, 2, 0);
    memcpy(snapshot, bank, sizeof(bank));
    assert(nvram_read_annibale_safemode(bank, sizeof(bank)) == 2);
    snprintf(cmd, sizeof(cmd), "fbwidth=1206");
    len = strlen(cmd);
    added = nvram_append_annibale_bootargs(bank, sizeof(bank), cmd, &len, sizeof(cmd));
    assert(strcmp(cmd, "fbwidth=1206 annibale_safemode=1 annibale_safe_gfx=1") == 0);
    assert(added == strlen(" annibale_safemode=1 annibale_safe_gfx=1") && len == strlen(cmd));
    assert(memcmp(bank, snapshot, sizeof(bank)) == 0);

    /* Tight cmdline buffer with mode 2: keeps annibale_safemode=1, drops annibale_safe_gfx=1 cleanly. */
    char tight[36];
    snprintf(tight, sizeof(tight), "fb=1"); /* 4 + 20 = 24 <= 35; + 20 = 44 > 35 */
    len = strlen(tight);
    added = nvram_append_annibale_bootargs(bank, sizeof(bank), tight, &len, sizeof(tight));
    assert(strcmp(tight, "fb=1 annibale_safemode=1") == 0);
    assert(len == 24u && added == 20u);

    /* Fastboot bypass (boot_defaults=0 / annibale_nvram_args=0) suppresses safe mode too. */
    snprintf(cmd, sizeof(cmd), "boot_defaults=0");
    len = strlen(cmd);
    assert(nvram_append_annibale_bootargs(bank, sizeof(bank), cmd, &len, sizeof(cmd)) == 0u);
    assert(strcmp(cmd, "boot_defaults=0") == 0);
    snprintf(cmd, sizeof(cmd), "annibale_nvram_args=0");
    len = strlen(cmd);
    assert(nvram_append_annibale_bootargs(bank, sizeof(bank), cmd, &len, sizeof(cmd)) == 0u);
    assert(strcmp(cmd, "annibale_nvram_args=0") == 0);

    /* Mode 2 with existing annibale_safemode=1 on cmdline appends only annibale_safe_gfx=1 (no dup). */
    snprintf(cmd, sizeof(cmd), "fb=1 annibale_safemode=1");
    len = strlen(cmd);
    added = nvram_append_annibale_bootargs(bank, sizeof(bank), cmd, &len, sizeof(cmd));
    assert(strcmp(cmd, "fb=1 annibale_safemode=1 annibale_safe_gfx=1") == 0);
    assert(added == strlen(" annibale_safe_gfx=1"));

    /* Corrupt bank -> safemode returns 0 and append is refused. */
    bank[0x60] ^= 0x01u;
    assert(nvram_read_annibale_safemode(bank, sizeof(bank)) == 0);
    snprintf(cmd, sizeof(cmd), "fb=1");
    len = strlen(cmd);
    assert(nvram_append_annibale_bootargs(bank, sizeof(bank), cmd, &len, sizeof(cmd)) == 0u);

    /* Invalid / inactive values ("0", "3", "yes", "") do not trigger safe mode -> normal boot-args apply. */
    const char *inactive_vals[] = {
        "annibale-safemode=0",
        "annibale-safemode=3",
        "annibale-safemode=12",
        "annibale-safemode=yes",
        "annibale-safemode=",
    };
    for (size_t i = 0; i < sizeof(inactive_vals) / sizeof(inactive_vals[0]); i++) {
        const char *e[] = { "annibale-boot-args=nfc=1", inactive_vals[i] };
        build_bank(bank, e, 2, 0);
        assert(nvram_read_annibale_safemode(bank, sizeof(bank)) == 0);
        snprintf(cmd, sizeof(cmd), "fb=1");
        len = strlen(cmd);
        assert(nvram_append_annibale_bootargs(bank, sizeof(bank), cmd, &len, sizeof(cmd)) == strlen(" nfc=1"));
        assert(strcmp(cmd, "fb=1 nfc=1") == 0);
    }

    /* Manual Fastboot annibale_safemode=1 without NVRAM flag still skips annibale-boot-args. */
    const char *normal[] = { "annibale-boot-args=nfc=1 syssleep=1" };
    build_bank(bank, normal, 1, 0);
    snprintf(cmd, sizeof(cmd), "fb=1 annibale_safemode=1");
    len = strlen(cmd);
    assert(nvram_append_annibale_bootargs(bank, sizeof(bank), cmd, &len, sizeof(cmd)) == 0u);
    assert(strcmp(cmd, "fb=1 annibale_safemode=1") == 0);

    /* Next normal boot after annibale-safemode is removed restores preserved annibale-boot-args. */
    snprintf(cmd, sizeof(cmd), "fb=1");
    len = strlen(cmd);
    added = nvram_append_annibale_bootargs(bank, sizeof(bank), cmd, &len, sizeof(cmd));
    assert(strcmp(cmd, "fb=1 nfc=1 syssleep=1") == 0 && added == strlen(" nfc=1 syssleep=1"));

    /* Non-common `system` partition annibale-safemode=1 must be ignored. */
    memset(bank, 0, sizeof(bank));
    write_chrp_hdr(bank, 0x5au, 0x20u, "nvram");
    write_chrp_hdr(bank + 0x20u, 0x70u, 0x100u, "system");
    memcpy(bank + 0x30u, "annibale-safemode=1", 20u);
    write_chrp_hdr(bank + 0x120u, 0x70u, (uint32_t)(BANK_SIZE - 0x120u), "common");
    memcpy(bank + 0x130u, "annibale-boot-args=nfc=1", 25u);
    seal_bank(bank, 9u);
    assert(nvram_read_annibale_safemode(bank, sizeof(bank)) == 0);
    snprintf(cmd, sizeof(cmd), "fb=1");
    len = strlen(cmd);
    assert(nvram_append_annibale_bootargs(bank, sizeof(bank), cmd, &len, sizeof(cmd)) == strlen(" nfc=1"));
    assert(strcmp(cmd, "fb=1 nfc=1") == 0);

    puts("  [PASS] one-shot annibale-safemode (1/2, GUID, preserve boot-args, invalid/system rejection)");
}

int main(void) {
    test_chrp_extraction_and_corruption();
    test_allowlist_and_denylist();
    test_append_bypass_and_bounds();
    test_safemode_oneshot_and_preservation();
    return 0;
}
'''

FREESTANDING_C = r'''
#include "loader_04b_nvram_bootargs.inc"

size_t loader_nvram_bootargs_entry(const uint8_t *img, size_t sz, char *cmd, size_t *len, size_t cap);
size_t loader_nvram_bootargs_entry(const uint8_t *img, size_t sz, char *cmd, size_t *len, size_t cap) {
    return nvram_append_annibale_bootargs(img, sz, cmd, len, cap);
}
'''


def main() -> int:
    with tempfile.TemporaryDirectory(prefix="loader-nvram-ba-") as td:
        tmpdir = Path(td)
        src = tmpdir / "harness.c"
        exe = tmpdir / "harness"
        src.write_text(HARNESS_C)
        subprocess.run(
            ["clang", "-std=c11", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
             "-fsanitize=address,undefined", f"-I{LOADER_DIR}", str(src), "-o", str(exe)],
            check=True,
        )
        subprocess.run([str(exe)], check=True)

        fs_src = tmpdir / "fs.c"
        fs_obj = tmpdir / "fs.o"
        fs_src.write_text(FREESTANDING_C)
        subprocess.run(
            ["clang", "--target=aarch64-unknown-windows", "-ffreestanding",
             "-mgeneral-regs-only", "-O2", "-std=c11", "-Wall", "-Wextra", "-Werror",
             f"-I{LOADER_DIR}", "-c", str(fs_src), "-o", str(fs_obj)],
            check=True,
        )
        print("  [PASS] freestanding aarch64-unknown-windows (-mgeneral-regs-only -Werror) compile")

        # Verify live loader.c wiring compiles cleanly in both generic and DIRECT_PHONE_PLAT modes
        loader_c = (LOADER_DIR / "loader.c").read_text()
        layout_inc = (LOADER_DIR / "loader_05_layout_run_kernel.inc").read_text()
        assert '#include "loader_04b_nvram_bootargs.inc"' in loader_c
        call_pos = layout_inc.index("nvram_append_annibale_bootargs(")
        ext_pos = layout_inc.index("if (pi.extended_cmdline)")
        dt_pos = layout_inc.index('dt_prop(&w, "nvram-proxy-data"')
        assert call_pos < ext_pos < dt_pos, "nvram_append must run before extended_cmdline copy and DT emit"
        lld = shutil.which("lld-link")
        linked = 0
        for label, extra in (("generic", []), ("phone", ["-DDIRECT_PHONE_PLAT", "-Wno-unused-function"])):
            obj = tmpdir / f"loader-{label}.obj"
            efi = tmpdir / f"loader-{label}.efi"
            subprocess.run(
                ["clang", '-DLOADER_VERSION="test"', "--target=aarch64-unknown-windows",
                 "-ffreestanding", "-fno-builtin", "-fno-stack-protector", "-fshort-wchar",
                 "-mgeneral-regs-only", "-O1", "-Wall", "-Wextra", "-Wno-unused-parameter",
                 "-Werror", *extra, "-c", str(LOADER_DIR / "loader.c"), "-o", str(obj)],
                check=True,
            )
            assert obj.is_file() and obj.stat().st_size > 16384
            if lld:
                subprocess.run(
                    [lld, "/subsystem:efi_application", "/entry:efi_main",
                     "/nodefaultlib", "/base:0xA1000000", f"/out:{efi}", str(obj)],
                    check=True,
                )
                assert efi.is_file() and efi.stat().st_size > 16384
                linked += 1
        suffix = f", linked {linked}/2 EFI images" if lld else ""
        print(f"  [PASS] live xnuloader/loader.c generic & DIRECT_PHONE_PLAT compile (-Werror, 0 warnings{suffix})")
    print("PASS: all xnuloader NVRAM annibale-boot-args tests passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
