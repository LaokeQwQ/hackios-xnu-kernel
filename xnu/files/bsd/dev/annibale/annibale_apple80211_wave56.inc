/*
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * Wave-56 Wi-Fi scan/toggle 30s stall prevention & Wave-60/60b checksum offload
 * pure host-testable helpers (FP_ARITH=0) for REDMI K90 (annibale).
 *
 * Ported from ref-nx789j redwood_apple80211.c.
 */
#ifndef _ANNIBALE_APPLE80211_WAVE56_INC_
#define _ANNIBALE_APPLE80211_WAVE56_INC_

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define ANNIBALE_SCAN_TYPE_ACTIVE       1u
#define ANNIBALE_SCAN_TYPE_PASSIVE      2u
#define ANNIBALE_SCAN_TYPE_CACHED       3u      /* IO80211 reads held results without waiting for air scan */

#define ANNIBALE_WIFI_MAX_BSS           96u
#define ANNIBALE_WIFI_ACTIVE_DWELL_MS   35u
#define ANNIBALE_WIFI_MAX_DWELL_MS      120u
#define ANNIBALE_WIFI_STALE_BSS_MS      30000u
#define ANNIBALE_WIFI_STALE_BSS_JOINED_MS 120000u

static inline uint16_t
annibale_wifi_scan_tune_dwell(uint32_t scan_type, uint16_t req_dwell_ms)
{
	if (scan_type == ANNIBALE_SCAN_TYPE_CACHED) {
		return 10u;
	}
	if (scan_type != ANNIBALE_SCAN_TYPE_PASSIVE && req_dwell_ms == 0u) {
		return ANNIBALE_WIFI_ACTIVE_DWELL_MS;
	}
	if (scan_type != ANNIBALE_SCAN_TYPE_PASSIVE && req_dwell_ms > ANNIBALE_WIFI_MAX_DWELL_MS) {
		return ANNIBALE_WIFI_MAX_DWELL_MS;
	}
	return req_dwell_ms;
}

static inline bool
annibale_wifi_scan_has_fresh_neighbor(uint32_t scan_type, unsigned bss_count, bool joined,
    const uint8_t joined_bssid[6], const uint8_t (*bssids)[6], const uint32_t *ages_ms)
{
	if (scan_type != ANNIBALE_SCAN_TYPE_CACHED || bss_count == 0u || bssids == NULL || ages_ms == NULL) {
		return false;
	}
	unsigned limit = bss_count > ANNIBALE_WIFI_MAX_BSS ? ANNIBALE_WIFI_MAX_BSS : bss_count;
	uint32_t stale_limit = joined ? ANNIBALE_WIFI_STALE_BSS_JOINED_MS : ANNIBALE_WIFI_STALE_BSS_MS;

	for (unsigned i = 0u; i < limit; i++) {
		if (joined && joined_bssid != NULL && memcmp(bssids[i], joined_bssid, 6u) == 0) {
			continue;
		}
		if (ages_ms[i] <= stale_limit) {
			return true;
		}
	}
	return false;
}

static inline bool
annibale_wifi_power_off_purge_needed(bool power_on)
{
	return !power_on;
}

#ifdef KERNEL
static inline bool
annibale_wifi_cached_scan_is_fresh(uint32_t scan_type)
{
	if (scan_type != ANNIBALE_SCAN_TYPE_CACHED) {
		return false;
	}
	struct annibale_sta_state *st = kalloc_data(sizeof(*st), Z_WAITOK | Z_ZERO);
	struct annibale_sta_bss *bss = kalloc_data(sizeof(*bss), Z_WAITOK);
	uint8_t (*bssids)[6] = kalloc_data(ANNIBALE_WIFI_MAX_BSS * 6u, Z_WAITOK);
	uint32_t *ages = kalloc_data(ANNIBALE_WIFI_MAX_BSS * sizeof(uint32_t), Z_WAITOK);
	bool fresh = false;
	if (st != NULL && bss != NULL && bssids != NULL && ages != NULL) {
		annibale_sta_state(st);
		unsigned cnt = 0u;
		while (cnt < ANNIBALE_WIFI_MAX_BSS && annibale_sta_heard(cnt, bss)) {
			memcpy(bssids[cnt], bss->bssid, 6u);
			ages[cnt] = bss->age_ms;
			cnt++;
		}
		bool joined = (st->phase == ANNIBALE_STA_JOINED);
		fresh = annibale_wifi_scan_has_fresh_neighbor(scan_type, cnt, joined,
		    joined ? st->bss.bssid : NULL, bssids, ages);
	}
	if (ages != NULL) kfree_data(ages, ANNIBALE_WIFI_MAX_BSS * sizeof(uint32_t));
	if (bssids != NULL) kfree_data(bssids, ANNIBALE_WIFI_MAX_BSS * 6u);
	if (bss != NULL) kfree_data(bss, sizeof(*bss));
	if (st != NULL) kfree_data(st, sizeof(*st));
	return fresh;
}
#endif

#endif /* _ANNIBALE_APPLE80211_WAVE56_INC_ */
