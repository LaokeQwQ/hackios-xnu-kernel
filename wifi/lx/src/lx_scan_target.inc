/* The cache and live receive path must agree on which BSSID is wanted.
 * Freeze the result before the caller derives a channel and station from it. */
static int
station_find_target(struct lx_radio *radio, const struct annibale_sta_join *what)
{
	const uint8_t *name = what->ssid;
	unsigned name_length = what->ssid_length;
	struct lx_target *target = &radio->target;
	unsigned long long now;
	int ret = 0;
	bool completed = false;

	lx_os_lock();
	memcpy(radio->want, name, name_length);
	radio->want_length = (uint8_t)name_length;
	memcpy(radio->want_bssid, what->bssid, ETH_ALEN);
	bzero(target, sizeof(*target));
	now = lx_os_nanoseconds();
	for (unsigned i = 0; i < radio->heard_count; i++) {
		const struct lx_heard *network = &radio->heard[i];

		if (lx_heard_recent(network, now) && network->elements_length != 0 &&
		    network->name_length == name_length && memcmp(network->name, name, name_length) == 0 &&
		    (is_zero_ether_addr(what->bssid) || memcmp(what->bssid, network->sender, ETH_ALEN) == 0) &&
		    (!target->found || network->signal > target->signal)) {
			target->found = true;
			memcpy(target->address, network->sender, ETH_ALEN);
			target->frequency = network->frequency;
			target->interval = network->interval;
			target->capability = network->capability;
			target->signal = network->signal;
			target->elements_length = network->elements_length;
			memcpy(target->elements, network->elements, network->elements_length);
		}
	}
	for (unsigned attempt = 0; attempt < 3 && !target->found; attempt++) {
		radio->collecting_target = true;
		lx_os_unlock();
		ret = lx_scan(radio, name, name_length, false, NULL);
		completed |= ret == 0;
		lx_os_lock();
	}
	radio->collecting_target = false;
	lx_os_unlock();
	if (target->found) {
		return (0);
	}
	if (!completed) {
		/* No completed scan: a driver failure is not evidence of an absent AP. */
		return (ret);
	}
	lx_tell("lx: THE NETWORK THAT IS WANTED WAS NOT HEARD (a name of %u bytes), in three scans\n", name_length);
	return (ENOENT);
}
