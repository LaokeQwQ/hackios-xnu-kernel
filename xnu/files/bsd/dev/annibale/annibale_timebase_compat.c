/* SPDX-License-Identifier: MIT */
/*
 * annibale_timebase_compat.c -- Wave-59 per-process mach_timebase_info()
 * compatibility for SM8750 19.2 MHz CNTFREQ (125/3 -> 52/1).
 *
 * Adapted from GIT-LINCC/nx789j-hakios-ios26.
 */

#include <libkern/libkern.h>
#include <mach/mach_time.h>
#include <sys/errno.h>
#include <sys/proc.h>
#include <sys/proc_internal.h>
#include <sys/sysctl.h>

#include "annibale_timebase_compat.h"

SYSCTL_DECL(_kern_annibale);

static uint32_t g_tb_compat_enabled = 1u;
static uint32_t g_tb_compat_seq = 0u;
static char g_tb_compat_comm[ANNIBALE_TB_LIST_MAX] = "";
static uint64_t g_tb_compat_hits = 0ULL;

SYSCTL_INT(_kern_annibale, OID_AUTO, timebase_compat, CTLFLAG_RW | CTLFLAG_LOCKED,
    &g_tb_compat_enabled, 0,
    "Enable per-process 52/1 mach_timebase_info compat for 32-bit 19.2 MHz overflow");

static int
sysctl_annibale_tb_comm SYSCTL_HANDLER_ARGS
{
	(void)oidp;
	(void)arg1;
	(void)arg2;
	char tmp[ANNIBALE_TB_LIST_MAX];
	memcpy(tmp, g_tb_compat_comm, sizeof(tmp));
	tmp[sizeof(tmp) - 1u] = '\0';
	int err = sysctl_handle_string(oidp, tmp, sizeof(tmp), req);
	if (err == 0 && req->newptr != USER_ADDR_NULL) {
		size_t n = strnlen(tmp, sizeof(tmp) - 1u);
		while (n > 0u && (tmp[n - 1u] == '\n' || tmp[n - 1u] == '\r' || tmp[n - 1u] == ' ')) {
			tmp[--n] = '\0';
		}
		if (n == 1u && tmp[0] == '0') {
			tmp[0] = '\0';
		}
		__atomic_add_fetch(&g_tb_compat_seq, 1u, __ATOMIC_ACQ_REL);
		memcpy(g_tb_compat_comm, tmp, sizeof(g_tb_compat_comm));
		__atomic_add_fetch(&g_tb_compat_seq, 1u, __ATOMIC_RELEASE);
	}
	return err;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, timebase_compat_comm,
    CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, sysctl_annibale_tb_comm, "A",
    "Comma-separated process names using 52/1 mach_timebase_info compat");

SYSCTL_QUAD(_kern_annibale, OID_AUTO, timebase_compat_hits,
    CTLFLAG_RD | CTLFLAG_LOCKED, &g_tb_compat_hits,
    "Count of mach_timebase_info calls rewritten to 52/1");

void annibale_timebase_info_compat(mach_timebase_info_t info);

void
annibale_timebase_info_compat(mach_timebase_info_t info)
{
	if (info == NULL || __atomic_load_n(&g_tb_compat_enabled, __ATOMIC_RELAXED) == 0u) {
		return;
	}
	uint32_t s1 = __atomic_load_n(&g_tb_compat_seq, __ATOMIC_ACQUIRE);
	if ((s1 & 1u) != 0u) {
		return;
	}
	char comm_list[ANNIBALE_TB_LIST_MAX];
	memcpy(comm_list, g_tb_compat_comm, sizeof(comm_list));
	comm_list[sizeof(comm_list) - 1u] = '\0';
	if (__atomic_load_n(&g_tb_compat_seq, __ATOMIC_ACQUIRE) != s1 || comm_list[0] == '\0') {
		return;
	}
	proc_t p = current_proc();
	if (p == PROC_NULL) {
		return;
	}
	if (annibale_tb_apply_pure(&info->numer, &info->denom, p->p_comm, comm_list, 1u) ||
	    annibale_tb_apply_pure(&info->numer, &info->denom, p->p_name, comm_list, 1u)) {
		(void)__atomic_add_fetch(&g_tb_compat_hits, 1ULL, __ATOMIC_RELAXED);
	}
}
