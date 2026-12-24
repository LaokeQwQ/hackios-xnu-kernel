/* Explicit, infrastructure-only open networking for a station. No fallback
 * from a protected profile. Neither DHCP nor portal login is handled here. */
#ifndef LX_OPEN_H
#define LX_OPEN_H

static inline bool
lx_open_request(const struct annibale_sta_join *what)
{
	if (what->security != ANNIBALE_STA_OPEN || !what->ssid_length ||
	    what->ssid_length > sizeof(what->ssid) || what->passphrase_length) {
		return false;
	}
	/* A job carrying saved material is not an open join. */
	for (unsigned i = 0; i < sizeof(what->pmk); i++)
		if (what->pmk[i]) return false;
	for (unsigned i = 0; i < sizeof(what->passphrase); i++)
		if (what->passphrase[i]) return false;
	return true;
}

/* Validate the entire declaration, not just a missing RSN. Reject a truncated
 * or ambiguous descriptor, IBSS, Privacy, security extensions, legacy WPA,
 * and Enhanced Open transition networks. WMM remains a valid vendor IE. */
static inline bool
lx_open_description(unsigned capability, const uint8_t *ie, unsigned length,
    const struct annibale_sta_join *what)
{
	bool named = false;
	if ((capability & 0x13) != 1 || length > ELEMENTS_MOST || (length && !ie)) {
		return false;
	}
	while (length) {
		if (length < 2 || ie[1] > length - 2) return false;
		unsigned id = ie[0], size = ie[1];
		const uint8_t *v = ie + 2;
		if (id == 0) {
			if (named || size > 32 || (what && (size != what->ssid_length ||
			    memcmp(v, what->ssid, size) != 0))) return false;
			named = true;
		}
		if (id == 48 || id == 68 || id == 244) return false;
		if (id == 221 && (size < 4 ||
		    (v[0] == 0 && v[1] == 0x50 && v[2] == 0xf2 && v[3] == 1) ||
		    (v[0] == 0x50 && v[1] == 0x6f && v[2] == 0x9a && v[3] == 0x1c))) {
			return false;
		}
		length -= 2 + size;
		ie = v + size;
	}
	return !what || named;
}

static inline bool
lx_open_association(unsigned capability, const uint8_t *ie, unsigned length)
{
	return lx_open_description(capability, ie, length, NULL);
}

/* Caller holds the scan lock. A known protected namesake or missing beacon
 * information prevents an automatic switch even if the open signal wins. */
static inline bool
lx_open_target(const struct lx_radio *radio, const struct annibale_sta_join *what,
    unsigned long long now)
{
	const struct lx_target *t = &radio->target;
	static const uint8_t zero[ETH_ALEN];
	if (!lx_open_request(what) || !t->found || (t->address[0] & 1) ||
	    !memcmp(t->address, zero, ETH_ALEN) ||
	    (memcmp(what->bssid, zero, ETH_ALEN) && memcmp(t->address, what->bssid, ETH_ALEN)) ||
	    !((t->frequency >= 2412 && t->frequency <= 2484) ||
	      (t->frequency >= 5000 && t->frequency < 5925)) ||
	    !lx_open_description(t->capability, t->elements, t->elements_length, what)) {
		return false;
	}
	for (unsigned i = 0; i < radio->heard_count; i++) {
		const struct lx_heard *h = &radio->heard[i];
		if (lx_heard_recent(h, now) && h->name_length == what->ssid_length &&
		    !memcmp(h->name, what->ssid, h->name_length) &&
		    (h->protected || !lx_open_description(h->capability, h->elements, h->elements_length, what))) {
			return false;
		}
	}
	return true;
}
#endif
