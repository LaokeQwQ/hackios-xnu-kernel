#!/usr/bin/env python3
"""Host regression test for MiniAMFI/MiniSandbox jailbreak-tool APP_STORE exemption
(Bug 9: irisin/Sileo/TrollStore & unsandboxed tools vs real App Store stock parity)."""
from pathlib import Path
import os
import shlex
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
KERN = ROOT / "xnu/files/bsd/kern"
MINIMAC_C = KERN / "kern_minimac.c"
POLICY_H = KERN / "kern_minimac_policy.h"

PREAMBLE = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "kern_minimac_policy.h"

#ifndef __unused
#define __unused __attribute__((unused))
#endif
#define MAXPATHLEN 1024
#define Z_WAITOK 0
#define KERN_SUCCESS 0
#define KERN_NOT_FOUND 56
#define CS_ADHOC 0x2u
#define CS_ENTITLEMENTS_VALIDATED 0x4000u
#define CS_PLATFORM_BINARY 0x04000000u
#define CS_SIGNED 0x20000000u
#define kalloc_data(n, f) malloc(n)
#define kfree_data(p, n) free(p)

typedef int kern_return_t;
typedef int cpu_type_t;
struct label;
struct vnode { const char *path; };
struct cs_blob {
    struct cs_blob *csb_ro_addr;
    void *csb_entitlements;
    uint32_t csb_valcat;
};

struct mock_ents {
    bool platform_application;
    bool no_container;
    bool no_sandbox;
    bool persona_mgmt;
};

static struct RwMiniSandboxState minisandbox_state;
static uint32_t miniamfi_app_no_platform = 1u;
static struct mock_ents cur_ents;
static bool init_called;

static int
vn_getpath(struct vnode *vp, char *buf, int *len)
{
    if (vp->path == NULL) {
        return 2;
    }
    snprintf(buf, (size_t)*len, "%s", vp->path);
    return 0;
}

static void
miniamfi_blob_entitlements_init(struct cs_blob *blob)
{
    init_called = true;
    blob->csb_entitlements = &cur_ents;
}

static void *
csblob_os_entitlements_get(struct cs_blob *blob)
{
    return blob->csb_entitlements;
}

static int
csblob_set_validation_category(struct cs_blob *blob, uint32_t valcat)
{
    blob->csb_valcat = valcat;
    return 0;
}

static kern_return_t
miniamfi_osent_boolean(const void *ents, const char *name)
{
    const struct mock_ents *m = (const struct mock_ents *)ents;
    assert(m == &cur_ents);
    if (strcmp(name, "platform-application") == 0) {
        return m->platform_application ? KERN_SUCCESS : KERN_NOT_FOUND;
    }
    if (strcmp(name, "com.apple.private.security.no-container") == 0) {
        return m->no_container ? KERN_SUCCESS : KERN_NOT_FOUND;
    }
    if (strcmp(name, "com.apple.private.security.no-sandbox") == 0) {
        return m->no_sandbox ? KERN_SUCCESS : KERN_NOT_FOUND;
    }
    if (strcmp(name, "com.apple.private.persona-mgmt") == 0) {
        return m->persona_mgmt ? KERN_SUCCESS : KERN_NOT_FOUND;
    }
    return KERN_NOT_FOUND;
}
'''

TEST_MAIN = r'''
struct sig_result {
    unsigned int cs_flags;
    uint32_t valcat;
};

static struct sig_result
run_sig(const char *path, unsigned int in_flags, struct mock_ents ents)
{
    struct vnode vp = { path };
    struct cs_blob blob = { NULL, NULL, RW_MSBX_VALCAT_INVALID };
    unsigned int flags = in_flags;
    cur_ents = ents;
    init_called = false;
    assert(miniamfi_vnode_check_signature(&vp, NULL, 0, &blob, &flags, NULL, 0, 0, NULL, NULL) == 0);
    assert(init_called);
    assert((flags & (CS_SIGNED | CS_ENTITLEMENTS_VALIDATED)) == (CS_SIGNED | CS_ENTITLEMENTS_VALIDATED));
    struct sig_result r = { flags, blob.csb_valcat };
    return r;
}

static void
test_policy_helpers(void)
{
    struct RwMiniSandboxState st;
    rw_msbx_state_init(&st);

    /* Known jailbreak/system tool bundles (including case variants and sub-binaries) */
    const char *jb_paths[] = {
        "/private/var/containers/Bundle/Application/11111111-2222-3333-4444-555555555555/irisin.app/irisin",
        "/private/var/containers/Bundle/Application/UUID/Irisin.app/irisin",
        "/private/var/containers/Bundle/Application/UUID/irisin.app/PlugIns/Ext.appex/Ext",
        "/var/containers/Bundle/Application/UUID/irisin.app/irisin",
        "//private/var/containers/Bundle/Application/UUID/Sileo.app/Sileo",
        "/private/var/containers/Bundle/Application/UUID/SILEO.APP/Sileo",
        "/private/var/containers/Bundle/Application/UUID/TrollStore.app/TrollStore",
        "/private/var/containers/Bundle/Application/UUID/Filza.app/Filza",
        "/private/var/containers/Bundle/Application/UUID/Zebra.app/Zebra",
        "/private/var/containers/Bundle/Application/UUID/Cydia.app/Cydia",
        "/private/var/containers/Bundle/Application/UUID/NewTerm.app/NewTerm",
        "/private/var/containers/Bundle/Application/UUID/AnnibaleControl.app/AnnibaleControl",
    };
    for (size_t i = 0; i < sizeof(jb_paths) / sizeof(jb_paths[0]); i++) {
        assert(rw_msbx_is_jb_tool_bundle_path(jb_paths[i]));
        uint32_t vc = rw_msbx_choose_validation_category(&st, false, jb_paths[i]);
        assert(vc == RW_MSBX_VALCAT_INVALID);
        /* Exempt tools can see /var/jb, fork, readdir, write, and keep full AMFI dyld policy */
        assert(!rw_msbx_should_hide_jb_path(&st, vc, "/var/jb", 1u));
        assert(!rw_msbx_should_hide_jb_path(&st, vc, "/private/var/jb", 1u));
        assert(!rw_msbx_should_deny_app_fork(&st, vc, 1u));
        assert(!rw_msbx_should_deny_app_readdir(&st, vc, "/private/var/jb", 1u));
        assert(!rw_msbx_should_deny_app_write(&st, vc, "/private/var/jb/tmp", false, 1u));
        assert(rw_msbx_amfi_dyld_policy_flags(&st, vc, 1u) == 0x1ffULL);
    }
    assert(st.appValCatCount == 0ULL);

    /* Unsandboxed entitlement exemption on an arbitrary bundle name */
    assert(rw_msbx_choose_validation_category_ex(&st, false,
        "/private/var/containers/Bundle/Application/UUID/Dopamine.app/Dopamine", true) == RW_MSBX_VALCAT_INVALID);
    assert(st.appValCatCount == 0ULL);

    /* Real App Store apps and spoofed paths MUST remain APP_STORE with full stock parity */
    const char *appstore_paths[] = {
        "/private/var/containers/Bundle/Application/UUID/WeChat.app/WeChat",
        "/private/var/containers/Bundle/Application/UUID/Alipay.app/Alipay",
        "/private/var/containers/Bundle/Application/UUID/WeChat.app/irisin.app/fake",
        "/private/var/containers/Bundle/Application/UUID/Myirisin.app/Myirisin",
        "/private/var/containers/Bundle/Application/UUID/irisin.app.bak/bin",
        "/var/containers/Bundle/Application/UUID/SomeGame.app/SomeGame",
    };
    for (size_t i = 0; i < sizeof(appstore_paths) / sizeof(appstore_paths[0]); i++) {
        assert(!rw_msbx_is_jb_tool_bundle_path(appstore_paths[i]));
        uint32_t vc = rw_msbx_choose_validation_category(&st, false, appstore_paths[i]);
        assert(vc == RW_MSBX_VALCAT_APP_STORE);
        assert(rw_msbx_should_hide_jb_path(&st, vc, "/var/jb", 1u));
        assert(rw_msbx_should_hide_jb_path(&st, vc, "/private/var/jb", 1u));
        assert(rw_msbx_should_deny_app_fork(&st, vc, 1u));
        assert(rw_msbx_should_deny_app_readdir(&st, vc, "/private/var/jb", 1u));
        assert(rw_msbx_should_deny_app_write(&st, vc, "/private/var/jb/tmp", false, 1u));
        assert(rw_msbx_amfi_dyld_policy_flags(&st, vc, 1u) == 0x001ULL);
    }
    assert(st.appValCatCount == sizeof(appstore_paths) / sizeof(appstore_paths[0]));

    /* Non-bundle and malformed paths */
    assert(!rw_msbx_is_jb_tool_bundle_path(NULL));
    assert(!rw_msbx_is_jb_tool_bundle_path("/Applications/irisin.app/irisin"));
    assert(!rw_msbx_is_jb_tool_bundle_path("/private/var/containers/Bundle/Application/UUID"));
    assert(!rw_msbx_is_jb_tool_bundle_path("/private/var/containers/Bundle/Application/UUID/irisin.app"));
}

static void
test_vnode_check_signature(void)
{
    rw_msbx_state_init(&minisandbox_state);
    struct mock_ents none = { false, false, false, false };
    struct mock_ents plat = { true, false, false, false };
    struct mock_ents no_cont = { false, true, false, false };
    struct mock_ents no_sbx = { false, false, true, false };
    struct mock_ents persona = { false, false, false, true };

    /* 1. Irisin & Sileo installed under /Bundle/Application/ without platform-application */
    struct sig_result r = run_sig(
        "/private/var/containers/Bundle/Application/AAAAAAAA-BBBB-CCCC-DDDD-EEEEEEEEEEEE/irisin.app/irisin",
        CS_ADHOC, none);
    assert((r.cs_flags & CS_PLATFORM_BINARY) == 0u);
    assert(r.valcat == RW_MSBX_VALCAT_INVALID);

    r = run_sig(
        "/private/var/containers/Bundle/Application/UUID/Sileo.app/Sileo",
        0u, none);
    assert((r.cs_flags & CS_PLATFORM_BINARY) == 0u);
    assert(r.valcat == RW_MSBX_VALCAT_INVALID);

    /* 2. TrollStore without vs with platform-application */
    r = run_sig(
        "/private/var/containers/Bundle/Application/UUID/TrollStore.app/TrollStore",
        CS_ADHOC, none);
    assert((r.cs_flags & CS_PLATFORM_BINARY) == 0u);
    assert(r.valcat == RW_MSBX_VALCAT_INVALID);

    r = run_sig(
        "/private/var/containers/Bundle/Application/UUID/TrollStore.app/TrollStore",
        CS_ADHOC, plat);
    assert((r.cs_flags & CS_PLATFORM_BINARY) != 0u);
    assert(r.valcat == RW_MSBX_VALCAT_PLATFORM);

    /* 3. Unsandboxed/JB-tool entitlements exempt arbitrary installed bundles */
    const char *custom_tool = "/private/var/containers/Bundle/Application/UUID/CustomTool.app/CustomTool";
    r = run_sig(custom_tool, CS_ADHOC, no_cont);
    assert((r.cs_flags & CS_PLATFORM_BINARY) == 0u);
    assert(r.valcat == RW_MSBX_VALCAT_INVALID);

    r = run_sig(custom_tool, CS_ADHOC, no_sbx);
    assert((r.cs_flags & CS_PLATFORM_BINARY) == 0u);
    assert(r.valcat == RW_MSBX_VALCAT_INVALID);

    r = run_sig(custom_tool, CS_ADHOC, persona);
    assert((r.cs_flags & CS_PLATFORM_BINARY) == 0u);
    assert(r.valcat == RW_MSBX_VALCAT_INVALID);

    /* 4. Real App Store apps remain non-platform AND tagged APP_STORE */
    r = run_sig(
        "/private/var/containers/Bundle/Application/UUID/WeChat.app/WeChat",
        CS_ADHOC, none);
    assert((r.cs_flags & CS_PLATFORM_BINARY) == 0u);
    assert(r.valcat == RW_MSBX_VALCAT_APP_STORE);

    r = run_sig(
        "/private/var/containers/Bundle/Application/UUID/Weibo.app/Weibo",
        0u, none);
    assert((r.cs_flags & CS_PLATFORM_BINARY) == 0u);
    assert(r.valcat == RW_MSBX_VALCAT_APP_STORE);

    /* 5. RootHide .jbroot-<16HEX> (checksum byte 0x01^0x02^0x03^0x04^0x05^0x06^0x07 == 0x00) */
    r = run_sig(
        "/private/var/containers/Bundle/Application/.jbroot-0102030405060700/usr/bin/dpkg",
        0u, none);
    assert((r.cs_flags & CS_PLATFORM_BINARY) != 0u);
    assert(r.valcat == RW_MSBX_VALCAT_PLATFORM);

    /* 6. System daemons keep PLATFORM_BINARY + VALCAT_PLATFORM */
    r = run_sig("/usr/libexec/lsd", CS_ADHOC, none);
    assert((r.cs_flags & CS_PLATFORM_BINARY) != 0u);
    assert(r.valcat == RW_MSBX_VALCAT_PLATFORM);
}

int
main(void)
{
    test_policy_helpers();
    test_vnode_check_signature();
    puts("PASS: minimac JB tool exemption + App Store parity verified");
    return 0;
}
'''


def check_hygiene() -> None:
    for p in (MINIMAC_C, POLICY_H, Path(__file__).resolve()):
        raw = p.read_bytes()
        assert b"\r\n" not in raw, f"CRLF detected in {p}"
        lines = raw.decode("utf-8").splitlines()
        assert len(lines) <= 1200, f"{p.name} exceeds 1200 lines ({len(lines)})"


def main() -> None:
    check_hygiene()
    source = MINIMAC_C.read_text(encoding="utf-8")
    begin = source.index("#define MINIAMFI_INSTALLED_BUNDLES")
    end = source.index("\n}\n", source.index("miniamfi_vnode_check_signature(struct vnode")) + 3

    default_cc = os.environ.get("CC")
    if default_cc:
        cc = shlex.split(default_cc)
    else:
        found = next((c for c in ("clang", "gcc", "cc") if shutil.which(c)), None)
        assert found is not None, "No C compiler (clang/gcc/cc) found on host"
        cc = [found]

    san = [] if os.name == "nt" else shlex.split(
        os.environ.get("SAN_FLAGS", "-fsanitize=address,undefined -fno-sanitize-recover=all")
    )
    with tempfile.TemporaryDirectory(prefix="minimac-jb-exempt-") as tmp:
        c_file = Path(tmp) / "test.c"
        exe = Path(tmp) / ("test.exe" if os.name == "nt" else "test")
        c_file.write_text(PREAMBLE + source[begin:end] + TEST_MAIN, encoding="utf-8")
        subprocess.run([
            *cc, "-std=gnu11", "-O2", "-g", "-Wall", "-Wextra", "-Werror",
            *san, "-I", str(KERN), str(c_file), "-o", str(exe),
        ], check=True)
        subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    main()
