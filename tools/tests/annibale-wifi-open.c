/* Offline station selection; no device transport or active radio. */
#include <assert.h>
#include <errno.h>
#include <stdlib.h>
#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/annibale_sta.h>

#define ETH_ALEN 6
#define ELEMENTS_MOST ANNIBALE_STA_ELEMENTS_MOST
#define HEARD_MOST 4
#ifndef bzero
#define bzero(p, n) memset((p), 0, (n))
#endif
#define lx_tell(...) ((void)0)
#include "structures.inc"
#include "lx_open.h"

static int locked, scans;
static void lx_os_lock(void) { assert(!locked); locked = 1; }
static void lx_os_unlock(void) { assert(locked); locked = 0; }
static unsigned long long lx_os_nanoseconds(void) { return 80000000000ull; }
static bool is_zero_ether_addr(const uint8_t *p)
{
	static const uint8_t zero[6];
	return !memcmp(p, zero, sizeof(zero));
}
static int lx_scan(struct lx_radio *r, const uint8_t *name, unsigned len, bool quiet,
    const struct annibale_sta_scan *what)
{
	assert(!locked && r->collecting_target && !quiet && what == NULL);
	assert(len == r->want_length && !memcmp(name, r->want, len));
	scans++;
	return 0;
}
#include "lx_scan_target.inc"

static const uint8_t cafe[] = { 0, 4, 'C', 'a', 'f', 'e', 1, 1, 2 };
static const uint8_t wmm[] = { 221, 4, 0, 0x50, 0xf2, 2 };
static const uint8_t rsn[] = { 48, 2, 1, 0 };
static const uint8_t wpa[] = { 221, 4, 0, 0x50, 0xf2, 1 };
static const uint8_t owe[] = { 221, 4, 0x50, 0x6f, 0x9a, 0x1c };
static const uint8_t wapi[] = { 68, 0 };
static const uint8_t rsnx[] = { 244, 0 };

static void policy(void)
{
	assert(ANNIBALE_STA_WPA2_PSK == 1 && ANNIBALE_STA_OPEN != 0);
	assert(annibale_sta_open_intent(1, 0, 0, 0));
	assert(!annibale_sta_open_intent(0, 0, 0, 0));
	assert(!annibale_sta_open_intent(1, 8, 0, 0));
	assert(!annibale_sta_open_intent(1, 0, 10, 0));
	assert(!annibale_sta_open_intent(1, 0, 0, 8));
	assert(!annibale_sta_open_intent(1, 65536, 0, 0));
	struct annibale_sta_join asked = { 0 };
	assert(!annibale_sta_reconnectable(&asked));
	asked.ssid_length = 4;
	memcpy(asked.ssid, "Cafe", 4);
	assert(!lx_open_request(&asked));
	asked.security = ANNIBALE_STA_OPEN;
	assert(lx_open_request(&asked) && !annibale_sta_reconnectable(&asked));
	asked.pmk[31] = 1;
	assert(!lx_open_request(&asked));
	asked.pmk[31] = 0;
	asked.passphrase[63] = 1;
	assert(!lx_open_request(&asked));
	asked.passphrase[63] = 0;
	asked.passphrase_length = 8;
	assert(!lx_open_request(&asked));
	asked.passphrase_length = 0;
	asked.security = ANNIBALE_STA_WPA2_PSK;
	assert(!lx_open_request(&asked) && annibale_sta_reconnectable(&asked));
	asked.passphrase_length = 64;
	assert(!annibale_sta_reconnectable(&asked));
	asked.passphrase_length = 2;
	assert(!annibale_sta_reconnectable(&asked));
	asked.passphrase_length = 8;
	assert(annibale_sta_reconnectable(&asked));
	asked.ssid_length = 33;
	assert(!annibale_sta_reconnectable(&asked));

	/* Positive response, complete vendor elements and unambiguous ESS only. */
	assert(lx_open_association(1, NULL, 0));
	assert(lx_open_association(0x421, wmm, sizeof(wmm)));
	assert(!lx_open_association(0, NULL, 0));
	assert(!lx_open_association(3, NULL, 0));
	assert(!lx_open_association(0x11, NULL, 0));
	assert(!lx_open_association(1, NULL, 2));
	assert(!lx_open_association(1, wmm, ELEMENTS_MOST + 1));
	for (unsigned i = 1; i < sizeof(wmm); i++) {
		assert(!lx_open_association(1, wmm, i));
	}
	uint8_t invalid[] = { 1, 255, 0 };
	assert(!lx_open_association(1, invalid, sizeof(invalid)));
	assert(!lx_open_association(1, rsn, sizeof(rsn)));
	assert(!lx_open_association(1, wpa, sizeof(wpa)));
	assert(!lx_open_association(1, owe, sizeof(owe)));
	assert(!lx_open_association(1, wapi, sizeof(wapi)));
	assert(!lx_open_association(1, rsnx, sizeof(rsnx)));
}

static void selection(void)
{
	struct lx_radio r = { .heard_count = 1 };
	struct annibale_sta_join what = { .ssid = "Cafe", .ssid_length = 4, .security = ANNIBALE_STA_OPEN };
	struct lx_heard *h = r.heard;
	h->last = lx_os_nanoseconds();
	h->sender[0] = 2;
	h->name_length = 4;
	memcpy(h->name, what.ssid, 4);
	h->capability = 1;
	h->frequency = 2412;
	h->signal = -42;
	h->elements_length = sizeof(cafe);
	memcpy(h->elements, cafe, sizeof(cafe));

	assert(station_find_target(&r, &what) == 0 && !locked && !scans);
	assert(lx_open_target(&r, &what, lx_os_nanoseconds()));
	what.ssid[0] = 'B';
	assert(!lx_open_target(&r, &what, lx_os_nanoseconds()));
	what.ssid[0] = 'C';
	what.bssid[0] = 4;
	assert(!lx_open_target(&r, &what, lx_os_nanoseconds()));
	what.bssid[0] = 0;
	r.target.frequency = 5975;
	assert(!lx_open_target(&r, &what, lx_os_nanoseconds()));
	r.target.frequency = 5180;
	assert(lx_open_target(&r, &what, lx_os_nanoseconds()));
	r.target.capability |= 0x10;
	assert(!lx_open_target(&r, &what, lx_os_nanoseconds()));
	r.target.capability = 1;
	memcpy(r.target.elements + sizeof(cafe), wpa, sizeof(wpa));
	r.target.elements_length += sizeof(wpa);
	assert(!lx_open_target(&r, &what, lx_os_nanoseconds()));
	r.target.elements_length = sizeof(cafe);
	memcpy(r.target.elements + sizeof(cafe), cafe, sizeof(cafe));
	r.target.elements_length *= 2;
	assert(!lx_open_target(&r, &what, lx_os_nanoseconds()));
	r.target.elements_length = sizeof(cafe);
	r.heard_count = 2;
	r.heard[1] = *h;
	r.heard[1].sender[0] = 4;
	r.heard[1].signal = -62;
	r.heard[1].capability |= 0x10;
	assert(!lx_open_target(&r, &what, lx_os_nanoseconds()));
	r.heard[1].last = 1;
	assert(lx_open_target(&r, &what, lx_os_nanoseconds()));
	r.heard_count = 1;
	h->last = 1;
	assert(station_find_target(&r, &what) == ENOENT && scans == 3 && !locked);
	assert(!lx_open_target(&r, &what, lx_os_nanoseconds()));
}

/* Exercise the actual Apple80211 adapter for both request layouts. */
#ifndef EAUTH
#define EAUTH 900
#endif
#define Z_WAITOK 0
#define Z_ZERO 1
#define kalloc_data(n, options) calloc(1, (n))
#define kfree_data(p, n) free(p)
#define memset_s(p, cap, fill, size) memset((p), (fill), (size))
typedef uint32_t clock_sec_t;
typedef uint32_t clock_usec_t;
static void clock_get_system_microtime(clock_sec_t *s, clock_usec_t *u) { *s = 4; *u = 7; }
struct apple80211req { size_t req_len; void *req_data; };
static uint64_t join_requested_usec;
static bool join_requested, standing_checked, asked_join, asked_power, asked_leave;
static int join_result, apple80211_lock, sta_lock, saves, calls, reply_error;
static struct annibale_sta_join captured, standing;
static void lck_mtx_lock(int *p) { assert(!*p); *p = 1; }
static void lck_mtx_unlock(int *p) { assert(*p); *p = 0; }
static int copyin(const void *src, void *dst, size_t len) { memcpy(dst, src, len); return 0; }
static int give(const struct apple80211req *r, const void *src, size_t len)
{
	assert(len == r->req_len);
	memcpy(r->req_data, src, len);
	return 0;
}
static int annibale_sta_ask_join(const struct annibale_sta_join *j)
{
	calls++;
	captured = *j;
	return reply_error;
}
static void sta_save_standing(const struct annibale_sta_join *j)
{
	assert(!sta_lock && annibale_sta_reconnectable(j));
	saves++;
}
enum { ANSWER_ASSOCIATED = 22, ANSWER_REFUSED = 23 };
#include "boundary.inc"

static void adapters(void)
{
	struct apple80211_assoc_26 modern = { .auth_lower = 1, .ssid_length = 4, .ssid = "Cafe" };
	struct apple80211_assoc legacy = { .auth_lower = 1, .ssid_length = 4, .ssid = "Cafe" };
	struct apple80211req r = { .req_len = sizeof(modern), .req_data = &modern };
	char log[256];
	assert(!set_join(&r, log, sizeof(log)) && calls == 1 && join_requested);
	assert(!strstr(log, "Cafe") && captured.security == ANNIBALE_STA_OPEN);
	assert(!apple80211_lock && join_requested_usec == 4000007);
	remember_job(0, captured);
	assert(standing_checked && !standing.ssid_length && !saves && !sta_lock);
	modern.auth_upper = 8;
	assert(set_join(&r, log, sizeof(log)) == EINVAL && calls == 1);
	modern.auth_upper = 65536;
	assert(set_join(&r, log, sizeof(log)) == EINVAL && calls == 1);
	modern.auth_upper = 0;
	modern.auth_lower = 65537;
	assert(set_join(&r, log, sizeof(log)) == EINVAL && calls == 1);
	modern.auth_lower = 1;
	modern.key_cipher = CIPHER_PMK;
	assert(set_join(&r, log, sizeof(log)) == EINVAL && calls == 1);
	modern.auth_upper = 8;
	modern.key_length = 32;
	assert(!set_join(&r, log, sizeof(log)) && calls == 2 && captured.security == ANNIBALE_STA_WPA2_PSK);
	remember_job(EINVAL, captured);
	asked_join = true;
	remember_job(0, captured);
	asked_join = false;
	assert(!saves);
	remember_job(0, captured);
	assert(saves == 1 && standing.ssid_length == 4);
	r.req_len = sizeof(legacy);
	r.req_data = &legacy;
	assert(!set_join(&r, log, sizeof(log)) && calls == 3 && lx_open_request(&captured));
	legacy.auth_upper = 8;
	assert(set_join(&r, log, sizeof(log)) == EINVAL && calls == 3);
	legacy.auth_upper = 0;
	reply_error = ENETDOWN;
	assert(set_join(&r, log, sizeof(log)) == ENETDOWN && !join_requested && calls == 4);
	uint32_t auth[4];
	r.req_data = auth;
	r.req_len = sizeof(auth);
	struct annibale_sta_state state = { .security = ANNIBALE_STA_OPEN, .phase = ANNIBALE_STA_IDLE };
	assert(auth_response(&r, &state) == ENXIO);
	state.phase = ANNIBALE_STA_JOINED;
	assert(!auth_response(&r, &state) && auth[1] == 1 && auth[2] == 0);
	state.security = ANNIBALE_STA_WPA2_PSK;
	assert(!auth_response(&r, &state) && auth[1] == 1 && auth[2] == 8);
}

static void responses(void)
{
	struct lx_radio r = { .security = ANNIBALE_STA_OPEN };
	uint8_t msg[30 + ELEMENTS_MOST + 1] = {0};
	r.target.address[0] = msg[16] = 2;
	msg[24] = 1;
	msg[28] = 19;
	assert(reply(&r, msg, 30) == ANSWER_ASSOCIATED && r.aid == 19);
	msg[16] = 4;
	assert(reply(&r, msg, 30) == ANSWER_REFUSED);
	msg[16] = 2;
	msg[24] = 17;
	assert(reply(&r, msg, 30) == ANSWER_REFUSED);
	msg[24] = 1;
	assert(reply(&r, msg, 31) == ANSWER_REFUSED);
	memcpy(msg + 30, rsn, sizeof(rsn));
	assert(reply(&r, msg, 30 + sizeof(rsn)) == ANSWER_REFUSED);
	assert(reply(&r, msg, sizeof(msg)) == ANSWER_REFUSED);
	r.security = ANNIBALE_STA_WPA2_PSK;
	msg[24] = 17;
	assert(reply(&r, msg, 30 + sizeof(rsn)) == ANSWER_ASSOCIATED);
	msg[26] = 1;
	assert(reply(&r, msg, 30) == ANSWER_REFUSED);
}

int main(void)
{
	assert(ANNIBALE_STA_UNSPECIFIED == 0 && ANNIBALE_STA_WPA2_PSK == 1 && ANNIBALE_STA_OPEN == 2);
	policy();
	selection();
	adapters();
	responses();
	puts("client selection and notification policy passed");
	return 0;
}
