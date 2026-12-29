#!/usr/bin/env python3
"""Host ASan+UBSan and XNU arm64 compile tests for opt-in ddr_acv=1 in annibale_ddr.c."""
import json
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DDR_C = ROOT / "xnu/files/bsd/dev/annibale/annibale_ddr.c"
DDR_H = ROOT / "xnu/files/bsd/sys/annibale_ddr.h"
BUILD_JSON = ROOT / "BUILD/DEVELOPMENT_ARM64_BCM2837/bsd/DEVELOPMENT/annibale_ddr.o.json"

MOCK_HEADERS = {
    "kern/locks.h": r"""
#ifndef _MOCK_KERN_LOCKS_H_
#define _MOCK_KERN_LOCKS_H_
typedef int lck_grp_t;
typedef int lck_mtx_t;
#define LCK_GRP_DECLARE(name, label) int name = 0
#define LCK_MTX_DECLARE(name, grp) int name = 0
static inline void lck_mtx_lock(lck_mtx_t *l) { (*l)++; }
static inline void lck_mtx_unlock(lck_mtx_t *l) { (*l)--; }
#endif
""",
    "libkern/libkern.h": r"""
#ifndef _MOCK_LIBKERN_H_
#define _MOCK_LIBKERN_H_
#include <stdarg.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
static inline int scnprintf(char *buf, size_t size, const char *fmt, ...)
{
	va_list ap;
	int n;
	if (size == 0) {
		return 0;
	}
	va_start(ap, fmt);
	n = vsnprintf(buf, size, fmt, ap);
	va_end(ap);
	if (n < 0) {
		return 0;
	}
	return (size_t)n >= size ? (int)(size - 1) : n;
}
#endif
""",
    "pexpert/pexpert.h": r"""
#ifndef _MOCK_PEXPERT_H_
#define _MOCK_PEXPERT_H_
#include <stdbool.h>
#include <stdint.h>
bool PE_parse_boot_argn(const char *arg_string, void *arg_ptr, int max_arg);
#endif
""",
    "sys/annibale_rpmh.h": r"""
#ifndef _MOCK_ANNIBALE_RPMH_H_
#define _MOCK_ANNIBALE_RPMH_H_
#include <stdbool.h>
#include <stdint.h>
#define ANNIBALE_RPMH_CLIENT_APPS 3u
uint32_t annibale_cmd_db_lookup(const char *name, const uint8_t **data_out, uint32_t *len_out);
void annibale_rpmh_tcs_lock(void);
void annibale_rpmh_tcs_unlock(void);
bool annibale_rpmh_bcm_request(uint32_t client, const char *name, uint32_t vote_x, uint32_t vote_y, bool keepalive);
uint32_t annibale_rpmh_bcm_kbps(const char *name, uint64_t kbps, uint32_t divisor);
uint32_t annibale_rpmh_sleep_mode(void);
bool annibale_rpmh_set_sleep_mode(uint32_t mode);
#endif
""",
    "sys/param.h": r"""
#ifndef _MOCK_SYS_PARAM_H_
#define _MOCK_SYS_PARAM_H_
#include <errno.h>
#include <stddef.h>
#include <stdint.h>
typedef uintptr_t vm_offset_t;
typedef size_t vm_size_t;
#ifndef __unused
#define __unused __attribute__((unused))
#endif
#ifndef MIN
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#endif
#endif
""",
    "sys/sysctl.h": r"""
#ifndef _MOCK_SYS_SYSCTL_H_
#define _MOCK_SYS_SYSCTL_H_
#include <stddef.h>
#include <string.h>
struct sysctl_oid { int unused; };
struct sysctl_req {
	char  *out_buf;
	size_t out_cap;
	size_t out_len;
};
#define OID_AUTO 0
#define CTLTYPE_STRING 0
#define CTLTYPE_INT 0
#define CTLFLAG_RD 0
#define CTLFLAG_RW 0
#define CTLFLAG_LOCKED 0
#define SYSCTL_DECL(x)
#define SYSCTL_PROC(parent, nbr, name, access, arg1, arg2, handler, fmt, descr) \
	static const void *__attribute__((unused)) _mock_sysctl_##name = (const void *)(handler)
static inline int SYSCTL_OUT(struct sysctl_req *req, const void *ptr, size_t len)
{
	if (req->out_buf == NULL || len > req->out_cap) {
		return ENOMEM;
	}
	memcpy(req->out_buf, ptr, len);
	req->out_len = len;
	return 0;
}
static inline int sysctl_io_number(struct sysctl_req *req, long long val, size_t sz, void *out, int *changed)
{
	(void)req;
	(void)val;
	(void)sz;
	(void)out;
	*changed = 0;
	return 0;
}
#endif
""",
    "sys/systm.h": "#ifndef _MOCK_SYS_SYSTM_H_\n#define _MOCK_SYS_SYSTM_H_\n#endif\n",
}

HARNESS = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "annibale_ddr.c"

struct bcm_call {
	uint32_t client;
	char     name[8];
	uint32_t vote_x;
	uint32_t vote_y;
	bool     keepalive;
};

static bool g_boot_arg_present;
static uint32_t g_boot_arg_val;
static int g_parse_calls;

static struct bcm_call g_calls[64];
static int g_call_count;
static bool g_fail_sh0, g_fail_mc0, g_fail_acv;

static uint32_t g_fake_stats[256];

bool
PE_parse_boot_argn(const char *arg_string, void *arg_ptr, int max_arg)
{
	g_parse_calls++;
	assert(strcmp(arg_string, "ddr_acv") == 0);
	assert(max_arg == (int)sizeof(uint32_t));
	if (!g_boot_arg_present) {
		return false;
	}
	*(uint32_t *)arg_ptr = g_boot_arg_val;
	return true;
}

vm_offset_t
ml_io_map(vm_offset_t phys_addr, vm_size_t size)
{
	assert(phys_addr == RPMH_STATS_PHYS);
	assert(size == RPMH_STATS_SIZE);
	return (vm_offset_t)g_fake_stats;
}

bool
annibale_aoss_send_msg(const char *msg)
{
	assert(strcmp(msg, "{class: ddr, action: freqsync}") == 0);
	return true;
}

uint32_t
annibale_cmd_db_lookup(const char *name, const uint8_t **data_out, uint32_t *len_out)
{
	(void)name;
	if (data_out != NULL) {
		*data_out = NULL;
	}
	if (len_out != NULL) {
		*len_out = 0;
	}
	return 0;
}

void annibale_rpmh_tcs_lock(void) {}
void annibale_rpmh_tcs_unlock(void) {}
uint32_t annibale_rpmh_sleep_mode(void) { return 0; }
bool annibale_rpmh_set_sleep_mode(uint32_t mode) { (void)mode; return true; }

uint32_t
annibale_rpmh_bcm_kbps(const char *name, uint64_t kbps, uint32_t divisor)
{
	if (kbps == 0) {
		return 0;
	}
	if (strcmp(name, "MC0") == 0) {
		assert(divisor == DDR_BUS_BYTES);
		return (uint32_t)(kbps / 4000u);
	}
	if (strcmp(name, "SH0") == 0) {
		assert(divisor == LLCC_BUS_BYTES);
		return (uint32_t)(kbps / 16000u);
	}
	assert(0 && "unexpected BCM kbps lookup");
	return 0;
}

bool
annibale_rpmh_bcm_request(uint32_t client, const char *name, uint32_t vote_x, uint32_t vote_y, bool keepalive)
{
	assert(g_call_count < (int)(sizeof(g_calls) / sizeof(g_calls[0])));
	struct bcm_call *c = &g_calls[g_call_count++];
	c->client = client;
	int n = snprintf(c->name, sizeof(c->name), "%s", name);
	assert(n >= 0 && (size_t)n < sizeof(c->name));
	c->vote_x = vote_x;
	c->vote_y = vote_y;
	c->keepalive = keepalive;

	if (strcmp(name, "SH0") == 0 && g_fail_sh0) {
		return false;
	}
	if (strcmp(name, "MC0") == 0 && g_fail_mc0) {
		return false;
	}
	if (strcmp(name, "ACV") == 0 && g_fail_acv) {
		return false;
	}
	return true;
}

static void
reset_state(bool present, uint32_t val)
{
	ddr_asked_mhz = 0;
	ddr_requests = 0;
	ddr_refused = 0;
	ddr_acv_mode = -1;
	ddr_acv_voted = 0;
	ddr_acv_requests = 0;
	ddr_acv_refused = 0;
	ddr_lock = 0;
	rpmh_stats = 0;
	g_boot_arg_present = present;
	g_boot_arg_val = val;
	g_parse_calls = 0;
	g_call_count = 0;
	g_fail_sh0 = false;
	g_fail_mc0 = false;
	g_fail_acv = false;
	memset(g_calls, 0, sizeof(g_calls));
	memset(g_fake_stats, 0, sizeof(g_fake_stats));
	g_fake_stats[0] = DDR_STATS_MAGIC;
	g_fake_stats[1] = 1u;
	g_fake_stats[2] = (4224u << 16) | (1u << 8);
	g_fake_stats[3] = 1u;
	g_fake_stats[4] = 19200u * 100u;
	g_fake_stats[5] = 0u;
}

static void
read_ddr_stats(char *out, size_t cap)
{
	struct sysctl_req req = { .out_buf = out, .out_cap = cap, .out_len = 0 };
	assert(ddr_stats_sysctl(NULL, NULL, 0, &req) == 0);
	assert(req.out_len > 0 && ddr_lock == 0);
}

static void
test_default_disabled(void)
{
	char stats[256];

	/* Case 1: boot-arg omitted -> zero ACV requests, unchanged ddr_stats format. */
	reset_state(false, 0);
	assert(annibale_ddr_request(4224));
	assert(g_call_count == 2);
	assert(strcmp(g_calls[0].name, "SH0") == 0 && g_calls[0].keepalive);
	assert(strcmp(g_calls[1].name, "MC0") == 0 && g_calls[1].keepalive);
	assert(g_calls[0].vote_y == 1066 && g_calls[1].vote_y == 4224);
	assert(ddr_asked_mhz == 4224 && ddr_acv_voted == 0 && ddr_acv_requests == 0);
	assert(annibale_ddr_request(0));
	assert(g_call_count == 4);
	assert(ddr_asked_mhz == 0 && ddr_acv_voted == 0 && ddr_acv_requests == 0);
	read_ddr_stats(stats, sizeof(stats));
	assert(strstr(stats, "acv=") == NULL);
	assert(g_parse_calls == 1);

	/* Case 2: ddr_acv=0 and ddr_acv=2 both stay disabled. */
	reset_state(true, 0);
	assert(annibale_ddr_request(4224));
	assert(g_call_count == 2 && ddr_acv_requests == 0);
	reset_state(true, 2);
	assert(annibale_ddr_request(4224));
	assert(g_call_count == 2 && ddr_acv_requests == 0);
}

static void
test_opt_in_lifecycle(void)
{
	char stats[256];

	reset_state(true, 1);
	assert(annibale_ddr_request(4224));
	assert(g_call_count == 3);
	assert(g_calls[0].client == ANNIBALE_RPMH_CLIENT_APPS && strcmp(g_calls[0].name, "SH0") == 0 && g_calls[0].keepalive);
	assert(g_calls[1].client == ANNIBALE_RPMH_CLIENT_APPS && strcmp(g_calls[1].name, "MC0") == 0 && g_calls[1].keepalive);
	assert(g_calls[2].client == ANNIBALE_RPMH_CLIENT_APPS && strcmp(g_calls[2].name, "ACV") == 0);
	assert(g_calls[2].vote_x == 0u && g_calls[2].vote_y == 0x2u && !g_calls[2].keepalive);
	assert(ddr_asked_mhz == 4224 && ddr_acv_voted == 0x2u && ddr_acv_requests == 1 && ddr_acv_refused == 0);

	/* Repeated same-rate request is a full no-op. */
	assert(annibale_ddr_request(4224));
	assert(g_call_count == 3);

	/* Non-zero frequency transition updates SH0/MC0 without re-sending ACV. */
	assert(annibale_ddr_request(3187));
	assert(g_call_count == 5);
	assert(strcmp(g_calls[3].name, "SH0") == 0 && strcmp(g_calls[4].name, "MC0") == 0);
	assert(g_calls[3].vote_y == 806 && g_calls[4].vote_y == 3187);
	assert(ddr_asked_mhz == 3187 && ddr_acv_voted == 0x2u && ddr_acv_requests == 1);

	read_ddr_stats(stats, sizeof(stats));
	assert(strstr(stats, "acv=0x2/1/0") != NULL);

	/* Idle withdraw drops SH0/MC0 and cleanly retires ACV with keepalive=false. */
	assert(annibale_ddr_request(0));
	assert(g_call_count == 8);
	assert(strcmp(g_calls[5].name, "SH0") == 0 && g_calls[5].vote_y == 0u);
	assert(strcmp(g_calls[6].name, "MC0") == 0 && g_calls[6].vote_y == 0u);
	assert(strcmp(g_calls[7].name, "ACV") == 0 && g_calls[7].vote_x == 0u && g_calls[7].vote_y == 0u && !g_calls[7].keepalive);
	assert(ddr_asked_mhz == 0 && ddr_acv_voted == 0u && ddr_acv_requests == 2 && ddr_acv_refused == 0);

	read_ddr_stats(stats, sizeof(stats));
	assert(strstr(stats, "acv=0x0/2/0") != NULL || strstr(stats, "acv=0/2/0") != NULL);
}

static void
test_failure_and_retry_paths(void)
{
	/* Case 1: MC0 fails on acquire -> ACV is not acquired. */
	reset_state(true, 1);
	g_fail_mc0 = true;
	assert(!annibale_ddr_request(4224));
	assert(g_call_count == 2);
	assert(ddr_asked_mhz == 0 && ddr_refused == 1 && ddr_acv_voted == 0 && ddr_acv_requests == 0);

	/* Case 2: SH0/MC0 succeed, ACV fails -> next same-rate call retries only ACV. */
	g_fail_mc0 = false;
	g_fail_acv = true;
	assert(!annibale_ddr_request(4224));
	assert(g_call_count == 5);
	assert(ddr_asked_mhz == 4224 && ddr_acv_voted == 0 && ddr_acv_refused == 1);
	g_fail_acv = false;
	assert(annibale_ddr_request(4224));
	assert(g_call_count == 6);
	assert(strcmp(g_calls[5].name, "ACV") == 0 && g_calls[5].vote_y == 0x2u && !g_calls[5].keepalive);
	assert(ddr_acv_voted == 0x2u && ddr_acv_requests == 1 && ddr_acv_refused == 1);

	/* Case 3: SH0 fails on withdraw -> ACV is still withdrawn so idle/sleep never leaks ACV. */
	g_fail_sh0 = true;
	assert(!annibale_ddr_request(0));
	assert(g_call_count == 8);
	assert(strcmp(g_calls[6].name, "SH0") == 0);
	assert(strcmp(g_calls[7].name, "ACV") == 0 && g_calls[7].vote_y == 0u && !g_calls[7].keepalive);
	assert(ddr_asked_mhz == 4224 && ddr_acv_voted == 0u && ddr_acv_requests == 2);

	/* Case 4: ACV withdraw fails -> next idle call retries only ACV withdraw. */
	g_fail_sh0 = false;
	assert(annibale_ddr_request(4224));
	assert(ddr_acv_voted == 0x2u);
	g_fail_acv = true;
	assert(!annibale_ddr_request(0));
	assert(ddr_asked_mhz == 0 && ddr_acv_voted == 0x2u && ddr_acv_refused == 2);
	g_fail_acv = false;
	int before = g_call_count;
	assert(annibale_ddr_request(0));
	assert(g_call_count == before + 1);
	assert(strcmp(g_calls[before].name, "ACV") == 0 && g_calls[before].vote_y == 0u);
	assert(ddr_acv_voted == 0u);
}

int
main(void)
{
	test_default_disabled();
	test_opt_in_lifecycle();
	test_failure_and_retry_paths();
	assert(ddr_lock == 0);
	puts("test-annibale-ddr-acv: PASS");
	return 0;
}
"""


def run_host_asan():
    with tempfile.TemporaryDirectory(prefix="test-ddr-acv-") as td:
        tmp = Path(td)
        inc = tmp / "inc"
        for rel, body in MOCK_HEADERS.items():
            p = inc / rel
            p.parent.mkdir(parents=True, exist_ok=True)
            p.write_text(body)
        (inc / "sys/annibale_ddr.h").write_text(DDR_H.read_text())
        src = tmp / "harness.c"
        src.write_text(HARNESS)
        exe = tmp / "harness"
        cmd = [
            "clang",
            "-std=c11",
            "-O1",
            "-g",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-Wshadow",
            "-fsanitize=address,undefined",
            "-fno-omit-frame-pointer",
            f"-I{inc}",
            f"-I{DDR_C.parent}",
            str(src),
            "-o",
            str(exe),
        ]
        subprocess.run(cmd, check=True)
        res = subprocess.run([str(exe)], check=True, capture_output=True, text=True)
        assert "PASS" in res.stdout, res.stdout


def run_xnu_arm64_compile():
    if not BUILD_JSON.is_file():
        print("test-annibale-ddr-acv: XNU arm64 compile SKIP (no build flags)")
        return
    entry = json.loads(BUILD_JSON.read_text().strip().rstrip(","))
    args = list(entry["arguments"])
    with tempfile.TemporaryDirectory(prefix="xnu-ddr-acv-") as td:
        out_o = str(Path(td) / "annibale_ddr.o")
        out_args = []
        i = 0
        while i < len(args):
            if args[i] == "-o" and i + 1 < len(args):
                out_args.extend(["-o", out_o])
                i += 2
                continue
            if args[i].endswith("annibale_ddr.c"):
                out_args.append(str(DDR_C))
                i += 1
                continue
            out_args.append(args[i])
            i += 1
        out_args.extend(["-Wshadow", "-Wno-missing-include-dirs"])
        res = subprocess.run(out_args, cwd=entry["directory"], check=True, capture_output=True, text=True)
        for line in res.stderr.splitlines():
            if "annibale_ddr.c:" in line and any(
                tok in line for tok in ("ddr_acv", "annibale_ddr_request", "ddr_stats_sysctl")
            ):
                raise AssertionError(f"unexpected warning in modified code: {line}")
    print("test-annibale-ddr-acv: XNU arm64 compile PASS")


def main():
    run_host_asan()
    print("test-annibale-ddr-acv: host ASan+UBSan PASS")
    run_xnu_arm64_compile()


if __name__ == "__main__":
    main()
