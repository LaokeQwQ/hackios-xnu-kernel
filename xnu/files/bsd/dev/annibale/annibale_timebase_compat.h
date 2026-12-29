/* SPDX-License-Identifier: MIT */
/*
 * annibale_timebase_compat.h -- Wave-59 per-process mach_timebase_info()
 * compatibility for SM8750 19.2 MHz CNTFREQ (125/3 -> 52/1).
 *
 * Adapted from GIT-LINCC/nx789j-hakios-ios26.
 * Some third-party iOS binaries / SDKs compute `(mach_absolute_time() * numer)
 * / denom` assuming Apple Silicon 24 MHz (125/3 or 1/1) or store `numer` in a
 * 32-bit scaled millisecond arithmetic path that overflows when `numer == 125`
 * on 19.2 MHz Qualcomm timers (125/3 = 41.667 ns vs 52.083 ns = 125/2.4 ->
 * 52/1 = 52 ns/tick, 0.16% drift, zero 32-bit overflow).
 *
 * Opt-in per-process matching via sysctl `kern.annibale.timebase_compat_comm`
 * (comma-separated process names, default empty or known-affected names).
 */
#ifndef _BSD_DEV_ANNIBALE_TIMEBASE_COMPAT_H_
#define _BSD_DEV_ANNIBALE_TIMEBASE_COMPAT_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ANNIBALE_TB_COMPAT_NUMER   52u
#define ANNIBALE_TB_COMPAT_DENOM   1u
#define ANNIBALE_TB_LIST_MAX       256u

static inline bool
annibale_tb_comm_in_list(const char *comm, const char *csv_list)
{
	if (comm == NULL || comm[0] == '\0' || csv_list == NULL || csv_list[0] == '\0') {
		return false;
	}
	if (strcmp(csv_list, "*") == 0) {
		return true;
	}
	size_t clen = strlen(comm);
	const char *p = csv_list;
	while (*p != '\0') {
		while (*p == ' ' || *p == ',' || *p == '\t') {
			p++;
		}
		if (*p == '\0') {
			break;
		}
		const char *start = p;
		while (*p != '\0' && *p != ',') {
			p++;
		}
		const char *end = p;
		while (end > start && (end[-1] == ' ' || end[-1] == '\t' || end[-1] == '\r' || end[-1] == '\n')) {
			end--;
		}
		size_t tok_len = (size_t)(end - start);
		if (tok_len == clen && memcmp(start, comm, clen) == 0) {
			return true;
		}
	}
	return false;
}

static inline bool
annibale_tb_apply_pure(uint32_t *numer, uint32_t *denom, const char *comm,
    const char *csv_list, uint32_t enabled)
{
	if (enabled == 0u || numer == NULL || denom == NULL) {
		return false;
	}
	if (*numer == ANNIBALE_TB_COMPAT_NUMER && *denom == ANNIBALE_TB_COMPAT_DENOM) {
		return false;
	}
	/*
	 * Only rewrite unscaled 19.2 MHz CNTFREQ (625/12 = 52.083 ns/tick -> 52/1).
	 * K90 already scales its Mach timebase to 24 MHz (125/3 = 41.667 ns/tick) in
	 * pe_identify_machine.c; rewriting 125/3 to 52/1 would speed up clocks by +24.8%.
	 */
	if (*numer != 625u || *denom != 12u) {
		return false;
	}
	if (!annibale_tb_comm_in_list(comm, csv_list)) {
		return false;
	}
	*numer = ANNIBALE_TB_COMPAT_NUMER;
	*denom = ANNIBALE_TB_COMPAT_DENOM;
	return true;
}

#ifdef __cplusplus
}
#endif

#endif /* _BSD_DEV_ANNIBALE_TIMEBASE_COMPAT_H_ */
