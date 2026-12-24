#!/usr/bin/env python3
"""Host regression tests for kern.bootargs legacy capping and kern.annibale.bootargs."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
PATCH = ROOT / "xnu26/patches/98-bsd%kern%kern_sysctl.c.patch"


def extract_patched_c(patch_path):
    lines = []
    in_hunk = False
    for line in patch_path.read_text().splitlines():
        if line.startswith("@@"):
            in_hunk = True
            continue
        if not in_hunk or line.startswith("-"):
            continue
        lines.append(line[1:] if line.startswith(("+", " ")) else line)
    return "\n".join(lines)


def main():
    patched = extract_patched_c(PATCH)
    start = patched.index("static size_t\nsysctl_bootargs_legacy_len")
    end = patched.index("SYSCTL_PROC(_kern_annibale", start)
    end = patched.index(");", end) + 2
    kernel_code = patched[start:end]

    harness = r'''
#include <assert.h>
#include <errno.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define BOOT_LINE_LENGTH 1024
#define STATIC static
#ifndef __unused
#define __unused __attribute__((unused))
#endif
#define SYSCTL_PROC(...)
#define CTLFLAG_LOCKED 0
#define CTLFLAG_RD 0
#define CTLFLAG_KERN 0
#define CTLTYPE_STRING 0

struct sysctl_oid;
struct sysctl_req {
    void *oldptr;
    size_t oldlen;
    size_t oldidx;
    void *newptr;
    size_t newlen;
};

static const char *fake_bootargs;
static const char *PE_boot_args(void) { return fake_bootargs; }

static int sysctl_out(struct sysctl_req *req, const void *p, size_t l) {
    if (req->oldptr) {
        if (req->oldlen - req->oldidx < l) {
            return ENOMEM;
        }
        memcpy((char *)req->oldptr + req->oldidx, p, l);
    }
    req->oldidx += l;
    return 0;
}
#define SYSCTL_OUT(req, p, l) sysctl_out((req), (p), (l))

static int sysctl_io_string(struct sysctl_req *req, char *pValue, size_t valueSize, int trunc, int *changed) {
    (void)valueSize;
    (void)trunc;
    (void)changed;
    return SYSCTL_OUT(req, pValue, strlen(pValue) + 1);
}

''' + kernel_code + r'''

static int query(int (*fn)(struct sysctl_oid *, void *, int, struct sysctl_req *),
                 char *buf, size_t *len) {
    struct sysctl_req req = {.oldptr = buf, .oldlen = *len, .oldidx = 0};
    int err = fn(NULL, NULL, 0, &req);
    *len = req.oldidx;
    return err;
}

int main(void) {
    char long_args[4096];
    memset(long_args, 'k', 1020);
    strcpy(long_args + 1020, " mid_token=999 ");
    memset(long_args + 1035, 'z', 2000);
    strcpy(long_args + 3035, " root_apfs=ufs_darwin");

    fake_bootargs = long_args;

    /* Unmodified iOS 26 caller passing oldlen=1024 succeeds with a token-boundary NUL-terminated prefix. */
    char legacy_buf[BOOT_LINE_LENGTH];
    size_t legacy_len = sizeof(legacy_buf);
    assert(query(sysctl_sysctl_bootargs, legacy_buf, &legacy_len) == 0);
    assert(legacy_len <= BOOT_LINE_LENGTH);
    assert(strlen(legacy_buf) == 1020);
    assert(legacy_buf[1020] == '\0');
    assert(strstr(legacy_buf, "mid_token") == NULL);

    /* Querying size with NULL oldptr reports legacy length (<= 1024) on kern.bootargs. */
    size_t probe_len = 0;
    assert(query(sysctl_sysctl_bootargs, NULL, &probe_len) == 0);
    assert(probe_len == 1021);

    /* Too-small buffer still fails with ENOMEM cleanly. */
    char tiny[16];
    size_t tiny_len = sizeof(tiny);
    assert(query(sysctl_sysctl_bootargs, tiny, &tiny_len) == ENOMEM);

    /* kern.annibale.bootargs returns the full 4 KiB command line and rejects 1024-byte buffers with ENOMEM. */
    size_t small_len = sizeof(legacy_buf);
    assert(query(sysctl_annibale_bootargs, legacy_buf, &small_len) == ENOMEM);

    char full_buf[4096];
    size_t full_len = sizeof(full_buf);
    assert(query(sysctl_annibale_bootargs, full_buf, &full_len) == 0);
    assert(full_len == strlen(long_args) + 1);
    assert(strcmp(full_buf, long_args) == 0);

    /* Short command line (< 1024) is returned verbatim by both sysctls. */
    fake_bootargs = "debug=0x8 cpus=1";
    legacy_len = sizeof(legacy_buf);
    full_len = sizeof(full_buf);
    assert(query(sysctl_sysctl_bootargs, legacy_buf, &legacy_len) == 0);
    assert(query(sysctl_annibale_bootargs, full_buf, &full_len) == 0);
    assert(strcmp(legacy_buf, fake_bootargs) == 0);
    assert(strcmp(full_buf, fake_bootargs) == 0);

    /* Exact 1023-char boundary before space keeps the full 1023-char token. */
    char exact[1100];
    memset(exact, 'a', 1023);
    strcpy(exact + 1023, " after=1");
    fake_bootargs = exact;
    legacy_len = sizeof(legacy_buf);
    assert(query(sysctl_sysctl_bootargs, legacy_buf, &legacy_len) == 0);
    assert(legacy_len == 1024);
    assert(strlen(legacy_buf) == 1023);
    assert(strstr(legacy_buf, "after") == NULL);

    /* Single >1023-char token with no spaces returns empty string rather than partial token. */
    char giant[1100];
    memset(giant, 'x', 1050);
    giant[1050] = '\0';
    fake_bootargs = giant;
    legacy_len = sizeof(legacy_buf);
    assert(query(sysctl_sysctl_bootargs, legacy_buf, &legacy_len) == 0);
    assert(legacy_len == 1);
    assert(legacy_buf[0] == '\0');

    puts("PASS: sysctl_sysctl_bootargs legacy cap and kern.annibale.bootargs checks passed");
    return 0;
}
'''
    with tempfile.TemporaryDirectory(prefix="sysctl-bootargs-") as directory:
        cfile = Path(directory) / "test.c"
        binary = Path(directory) / "test"
        cfile.write_text(harness)
        subprocess.run(
            ["clang", "-std=c11", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
             str(cfile), "-o", str(binary)],
            check=True,
        )
        subprocess.run([str(binary)], check=True)


if __name__ == "__main__":
    main()
