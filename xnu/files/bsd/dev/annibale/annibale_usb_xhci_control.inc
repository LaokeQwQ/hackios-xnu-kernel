/*
 * Full-speed device initialization and synchronous EP0, xHCI 4.3 and 4.6.
 * Only one control TD or command is outstanding. Never run these waits with
 * active stream TRBs. Any ambiguous outcome requires a full port teardown.
 */
static bool
x_port_live(void)
{
	uint32_t ps = x_rd(x.port);
	return (ps & (X_CCS | X_PP | X_PED | X_OVER_CURRENT | X_SPEED | X_PR | X_CSC)) ==
	       (X_CCS | X_PP | X_PED | (x.speed << 10));
}

static bool
x_completion(uint32_t kind, uint32_t offset)
{
	uint64_t start = x_now();
	for (unsigned i = 0; i < X_CONTROL_TIMEOUT / X_POLL_DELAY; ++i) {
		if (!x_port_live() || x_now() - start >= X_CONTROL_TIMEOUT ||
		    (x_rd(x.op + 4) & (X_HALTED | X_FAULT | X_CNR))) {
			break;
		}
		struct x_event e;
		if (!x_take(&e)) {
			x.io.delay_us(x.io.ctx, X_POLL_DELAY);
			continue;
		}
		uint32_t type = (e.flags >> 10) & 63u;
		if (type == X_PORT_EVENT && e.result >> 24 == X_SUCCESS) {
			continue; /* PORTSC, not a queued notification, decides presence. */
		}
		if (type == kind && e.flags >> 24 == 1 && !e.high &&
		    e.address == x_bus(offset) && e.result >> 24 == X_SUCCESS &&
		    (type != X_XFER_EVENT || (((e.flags >> 16) & 31u) == 1u &&
		    !(e.flags & 4u) && !(e.result & 0xffffffu)))) {
			return true;
		}
		break;
	}
	x.fault = true;
	return false;
}

static bool
x_command(uint32_t type, uint32_t flags, bool input)
{
	if (x.fault || !x.running || !x_port_live() || x.out.count || x.in.count) {
		return false;
	}
	uint32_t off = x_put(&x.command, input ? x_bus(X_INPUT) : 0, 0, 0,
	    X_TYPE(type) | flags, false);
	x_doorbell(0, 0);
	return x_completion(X_CMD_EVENT, off);
}

static int
x_control(void *ctx, const uint8_t setup[8], uint8_t *data, size_t bytes, size_t *actual)
{
	(void)ctx;
	*actual = 0;
	if (x.fault || !x.running || !x_port_live() || x.out.count || x.in.count ||
	    bytes != uac1_le16(setup + 6) || bytes > X_PAGE || (bytes && !data)) {
		return -1;
	}
	bool input = (setup[0] & 0x80u) != 0;
	if (bytes && !input) {
		__builtin_memcpy(x_ptr(X_DATA), data, bytes);
	}
	uint32_t trt = bytes ? (input ? 3u : 2u) : 0;
	uint32_t setup_off = x_put(&x.control,
	    uac1_le16(setup) | ((uint32_t)uac1_le16(setup + 2) << 16),
	    uac1_le16(setup + 4) | ((uint32_t)uac1_le16(setup + 6) << 16),
	    8, X_TYPE(2) | X_IDT | (trt << 16), true);
	if (bytes) {
		/* All callers request exact lengths. ISP reports any short
		 * packet on the Data stage; a Status success cannot hide it. */
		x_put(&x.control, x_bus(X_DATA), 0, (uint32_t)bytes,
		    X_TYPE(3) | (input ? X_DIR_IN | X_ISP : 0u), false);
	}
	uint32_t status = x_put(&x.control, 0, 0, 0,
	    X_TYPE(4) | X_IOC | (input && bytes ? 0u : X_DIR_IN), false);
	x_fence();
	x_words(setup_off)[3] ^= 1u;
	x_doorbell(1, 1);
	if (!x_completion(X_XFER_EVENT, status) || !x_port_live()) {
		x.fault = true;
		return -1;
	}
	if (input && bytes) {
		if (setup[1] == 6 && setup[3] == 2 && x.config[0] &&
		    (bytes > uac1_le16(x.config + 2) || __builtin_memcmp(x.config, x_ptr(X_DATA), bytes))) {
			x.fault = true;
			return -1;
		}
		__builtin_memcpy(data, x_ptr(X_DATA), bytes);
	}
	*actual = bytes;
	return 0;
}

static bool
x_descriptor(uint8_t type, uint8_t *data, uint16_t length)
{
	const uint8_t setup[] = { 0x80, 6, 0, type, 0, 0, (uint8_t)length, (uint8_t)(length >> 8) };
	size_t actual;
	return x_control(NULL, setup, data, length, &actual) == 0 && actual == length;
}

static void
x_slot(uint8_t entries)
{
	volatile uint32_t *slot = x_words(X_INPUT + x.stride);
	slot[0] = ((uint32_t)entries << 27) | (x.speed << 20); /* FS, route 0, not a hub */
	slot[1] = (uint32_t)x.io.usb2_port << 16;
}

static void
x_endpoint(uint8_t dci, uint32_t base, uint32_t mps, uint32_t type)
{
	volatile uint32_t *ep = x_words(X_INPUT + (dci + 1u) * x.stride);
	/* FS ISO bInterval=1 means one frame, i.e. 2^3 microframes. */
	ep[0] = dci == 1 ? 0 : 3u << 16;
	ep[1] = (mps << 16) | (type << 3) | (dci == 1 ? 3u << 1 : 0u);
	ep[2] = x_bus(base) | 1u;
	ep[3] = 0;
	ep[4] = dci == 1 ? 8u : (mps << 16) | mps;
}

static bool
x_port_reset(void)
{
	uint32_t ps = x_rd(x.port);
	if ((ps & (X_PP | X_CCS | X_OVER_CURRENT | X_CSC)) != (X_PP | X_CCS)) {
		return false;
	}
	/* USB2 reset only. PED is write-one-to-disable; never echo it. */
	x_wr(x.port, X_PP | X_PR | (ps & X_CHANGES & ~(uint32_t)X_CSC));
	if (!x_wait(x.port, X_PR | X_PRC, X_PRC, 150000u) || !x_port_live()) {
		return false;
	}
	x_wr(x.port, X_PP | X_PRC);
	x.io.delay_us(x.io.ctx, 10000); /* USB 2.0 9.2.6.2 reset recovery */
	return x_port_live();
}

static bool
x_address(void)
{
	uint8_t device[18];
	if (!x_port_reset() || !x_command(9, (uint32_t)x.io.slot_type << 16, false)) {
		return false;
	}
	__builtin_memset(x_ptr(X_INPUT), 0, X_PAGE);
	x_words(X_INPUT)[1] = 3; /* Add Slot and EP0 */
	x_slot(1);
	x_endpoint(1, X_CONTROL, 8, 4);
	if (!x_command(11, X_SLOT_1, true)) {
		return false;
	}
	x.io.delay_us(x.io.ctx, 2000); /* SET_ADDRESS recovery */
	if (!x_descriptor(1, device, 8) || device[0] != 18 || device[1] != 1) {
		return false;
	}
	uint8_t mps = device[7];
	if (mps != 8) {
		if (mps != 16 && mps != 32 && mps != 64) {
			return false;
		}
		__builtin_memset(x_ptr(X_INPUT), 0, X_PAGE);
		x_words(X_INPUT)[1] = 2;
		x_words(X_INPUT + 2 * x.stride)[1] = (uint32_t)mps << 16;
		if (!x_command(13, X_SLOT_1, true)) { /* Evaluate Context */
			return false;
		}
	}
	uint8_t full[18];
	return x_descriptor(1, full, 18) && !__builtin_memcmp(device, full, 8) && full[17] == 1;
}

static bool
x_configure(void)
{
	uint8_t header[9];
	if (!x_descriptor(2, header, 9) || header[0] != 9 || header[1] != 2 ||
	    !header[5] || !(header[7] & 0x80u) || header[8] * 2u > x.io.budget_ma) {
		return false;
	}
	uint16_t length = uac1_le16(header + 2);
	struct annibale_uac1_playback plan;
	if (length < sizeof(header) || length > X_PAGE || !x_descriptor(2, x.config, length) ||
	    __builtin_memcmp(header, x.config, sizeof(header)) ||
	    !annibale_uac1_match_mixer(x.config, length, 12000000, &plan)) {
		return false;
	}
	/* A standalone player owns only EP0 and the selected audio pipes.
	 * No HID, capture or vendor endpoints active at alternate zero. */
	bool idle = false;
	for (uint32_t off = 9; off < length; off += x.config[off]) {
		const uint8_t *d = x.config + off;
		if (d[1] == 4) {
			idle = d[3] == 0;
			if (idle && d[4]) {
				return false;
			}
		} else if (d[1] == 5 && idle) {
			return false;
		}
	}
	const uint8_t select[] = { 0, 9, header[5], 0, 0, 0, 0, 0 };
	size_t actual;
	return x_control(NULL, select, NULL, 0, &actual) == 0;
}

static bool
x_reserve(void *ctx, const struct annibale_uac1_playback *plan, uint64_t epoch)
{
	(void)ctx;
	if (x.reserved || !epoch || !plan || !plan->endpoint || plan->endpoint > 15 ||
	    (plan->feedback_ep && (plan->feedback_ep < 0x81 || plan->feedback_ep > 0x8f))) {
		return false;
	}
	/* The driver does not touch any other endpoint or reserved context. */
	uint8_t out = 2u * plan->endpoint;
	uint8_t in = (uint8_t)(plan->feedback_ep ? 2u * (plan->feedback_ep & 15u) + 1u : 0u);
	__builtin_memset(x_ptr(X_INPUT), 0, X_PAGE);
	x_words(X_INPUT)[1] = 1u | (1u << out) | (in ? 1u << in : 0u);
	x_slot(in > out ? in : out);
	x_endpoint(out, X_OUT, plan->max_packet, 1);
	if (in) {
		x_endpoint(in, X_IN, 3, 5);
	}
	if (!x_command(12, X_SLOT_1, true)) { /* Configure Endpoint */
		return false;
	}
	x.out = (struct x_stream){ .ring = { X_OUT, 0, 1 }, .dci = out };
	x.in = (struct x_stream){ .ring = { X_IN, 0, 1 }, .dci = in };
	x.plan = *plan;
	x.epoch = epoch;
	x.reserved = true;
	return true;
}
