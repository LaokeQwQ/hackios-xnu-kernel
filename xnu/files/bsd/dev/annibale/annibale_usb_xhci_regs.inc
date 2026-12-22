/*
 * xHCI 1.0–1.2, sections 4.2, 4.9 and 5. Single-slot polling controller.
 * Included by annibale_usb_xhci.c. No resource is published before checking
 * the hardware and the complete lease. K90 is little endian.
 */
enum {
	X_RUN = 1u, X_RESET = 2u, X_HALTED = 1u, X_CNR = 1u << 11,
	X_FAULT = (1u << 2) | (1u << 12),
	X_CCS = 1u, X_PED = 2u, X_OVER_CURRENT = 8u, X_PR = 16u,
	X_PP = 1u << 9, X_SPEED = 15u << 10,
	X_CSC = 1u << 17, X_PRC = 1u << 21, X_CHANGES = 0x00fe0000u,
	X_EVENT_COUNT = 256u, X_RING_SIZE = 64u, X_LINK = X_RING_SIZE - 1u,
	X_IOC = 1u << 5, X_IDT = 1u << 6, X_ISP = 1u << 2, X_DIR_IN = 1u << 16,
	X_CMD_EVENT = 33u, X_XFER_EVENT = 32u, X_PORT_EVENT = 34u,
	X_SUCCESS = 1u, X_SHORT = 13u,
	X_CONTROL_TIMEOUT = 500000u, X_HALT_TIMEOUT = 20000u,
	X_POLL_DELAY = 20u, X_RESET_TIMEOUT = 1000000u,
	X_FEEDBACK_DEPTH = 3u
};

/* Section 4.11: single ring segments never cross a 64 KiB boundary.
 * Each offset below is within the board's dedicated, pinned allocation.
 * Controller page size 4 KiB is independent of XNU's host page size. */
enum {
	X_DCBAA = 0x0000, X_SP_ARRAY = 0x0800, X_ERST = 0x0c00,
	X_COMMAND = 0x1000, X_CONTROL = 0x1400, X_OUT = 0x1800, X_IN = 0x1c00,
	X_EVENTS = 0x2000, X_DEVICE = 0x3000, X_INPUT = 0x4000,
	X_DATA = 0x5000, X_PCM = 0x6000, X_REPORT = 0x7000, X_SCRATCH = 0x8000,
	X_DMA_STRIDE = 256u, X_PAGE = 4096u, X_MAX_SCRATCH = 8u
};
_Static_assert(X_SCRATCH + X_MAX_SCRATCH * X_PAGE == ANNIBALE_USB_XHCI_DMA_SIZE,
    "invalid scratchpad layout");
_Static_assert(X_PCM + ANNIBALE_UAC1_DEPTH * X_DMA_STRIDE <= X_REPORT &&
    X_REPORT + ANNIBALE_UAC1_DEPTH * X_DMA_STRIDE <= X_SCRATCH, "invalid audio DMA layout");
_Static_assert(X_RING_SIZE * 16u == X_CONTROL - X_COMMAND &&
    X_EVENT_COUNT * 16u == X_DEVICE - X_EVENTS, "invalid ring layout");

#define X_TYPE(n) ((uint32_t)(n) << 10)
#define X_SLOT_1 (1u << 24)
#define X_SIA (1u << 31)

struct x_ring {
	uint32_t base, producer, cycle;
};

struct x_event {
	uint32_t address, high, result, flags;
};

struct x_pending {
	struct annibale_uac1_ticket ticket;
	uint32_t address;
	uint16_t bytes;
};

struct x_stream {
	struct x_ring ring;
	struct x_pending pending[ANNIBALE_UAC1_DEPTH];
	unsigned head, count;
	uint8_t dci;
};

static struct {
	struct annibale_usb_xhci_lease io;
	enum annibale_usb_xhci_state state;
	uint32_t op, port, runtime, bell, stride, scratch, cursor, cycle, speed;
	struct x_ring command, control;
	struct x_stream out, in;
	struct annibale_uac1_playback plan;
	uint64_t edge_us, epoch, last_out_us, completed, submitted, last_feedback_us;
	uint32_t allocated;
	bool running, armed, host, routed, reserved, fault, cancelling;
	bool feedback_ok;
	uint8_t config[X_PAGE];
} x;

static uint32_t
x_rd(uint32_t reg)
{
	return x.io.read32(x.io.ctx, reg);
}

static void
x_wr(uint32_t reg, uint32_t value)
{
	x.io.write32(x.io.ctx, reg, value);
}

static void
x_wr_address(uint32_t reg, uint32_t low)
{
	x_wr(reg, low);
	x_wr(reg + 4u, 0);
}

static uint64_t
x_now(void)
{
	return x.io.now_us(x.io.ctx);
}

static void
x_fence(void)
{
	x.io.fence(x.io.ctx);
}

static bool
x_available(void)
{
	return x.io.available(x.io.ctx, x.io.generation);
}

static uint8_t *
x_ptr(uint32_t off)
{
	return (uint8_t *)x.io.dma_cpu + off;
}

static uint32_t
x_bus(uint32_t off)
{
	return (uint32_t)x.io.dma_iova + off;
}

static volatile uint32_t *
x_words(uint32_t off)
{
	return (volatile uint32_t *)(void *)x_ptr(off);
}

static bool
x_wait(uint32_t reg, uint32_t mask, uint32_t expect, uint32_t timeout)
{
	uint64_t start = x_now();
	/* A broken platform counter must not leave the worker blocked. */
	for (uint32_t i = 0; i <= timeout / X_POLL_DELAY; ++i) {
		uint32_t value = x_rd(reg);
		if (value == UINT32_MAX) {
			return false;
		}
		if ((value & mask) == expect) {
			return true;
		}
		if (x_now() - start >= timeout) {
			break;
		}
		x.io.delay_us(x.io.ctx, X_POLL_DELAY);
	}
	return false;
}

static bool
x_check_lease(const struct annibale_usb_xhci_lease *io)
{
	return io && io->available && io->read32 && io->write32 && io->fence &&
	       io->now_us && io->delay_us && io->generation && io->span >= 0x440u &&
	       io->usb2_port && io->slot_type <= 31 && io->budget_ma >= 100 &&
	       io->dma_cpu && (uintptr_t)io->dma_cpu % X_PAGE == 0 &&
	       (uintptr_t)io->dma_cpu <= UINTPTR_MAX - ANNIBALE_USB_XHCI_DMA_SIZE &&
	       io->dma_bytes == ANNIBALE_USB_XHCI_DMA_SIZE &&
	       io->dma_iova % ANNIBALE_USB_XHCI_DMA_SIZE == 0 &&
	       io->dma_iova >= 0x90000000u &&
	       io->dma_iova <= 0xf0000000u - ANNIBALE_USB_XHCI_DMA_SIZE;
}

/* Section 7.2. Do not trust a port number to imply a USB2 bus. A
 * non-default Protocol Speed ID table can also redefine the speed IDs. */
static bool
x_protocol(uint32_t hcc, uint32_t max_ports)
{
	uint32_t off = (hcc >> 16) * 4u;
	bool matched = false;
	/* NEXT is an unsigned dword distance: bounded iterations also reject
	 * a malformed list with no accessible terminator. */
	for (unsigned n = 0; n < 64 && off; ++n) {
		if (off < 0x20u || off > x.io.span - 4u) {
			return false;
		}
		uint32_t header = x_rd(off);
		uint32_t next = ((header >> 8) & 0xffu) * 4u;
		if (header == UINT32_MAX || (next && next > x.io.span - off - 4u)) {
			return false;
		}
		if ((header & 0xffu) == 2) {
			if (off > x.io.span - 16u || x_rd(off + 4u) != 0x20425355u) {
				return false;
			}
			uint32_t ports = x_rd(off + 8u);
			uint32_t first = ports & 255u, count = (ports >> 8) & 255u;
			uint32_t psi = ports >> 28;
			uint32_t bytes = 16u + psi * 4u;
			if (!first || !count || first + count - 1u > max_ports ||
			    (next && next < bytes) || bytes > x.io.span - off) {
				return false;
			}
			if (first <= x.io.usb2_port && x.io.usb2_port < first + count) {
				uint32_t slot = x_rd(off + 12u);
				if (matched || header >> 24 != 2 || slot == UINT32_MAX ||
				    (slot & 31u) != x.io.slot_type) {
					return false;
				}
				x.speed = psi ? 0u : 1u;
				uint32_t ids = 0;
				for (uint32_t j = 0; j < psi; ++j) {
					uint32_t entry = x_rd(off + 16u + j * 4u);
					uint32_t id = entry & 15u;
					if (!id || (ids & (1u << id)) || entry == UINT32_MAX) {
						return false;
					}
					ids |= 1u << id;
					uint32_t unit = (entry >> 4) & 3u;
					uint32_t rate = entry >> 16;
					if (!(entry & 0xc0u) && ((unit == 2 && rate == 12) ||
					    (unit == 1 && rate == 12000))) {
						if (x.speed) {
							return false;
						}
						x.speed = id;
					}
				}
				matched = x.speed != 0;
				if (!matched) {
					return false;
				}
			}
		}
		if (!next) {
			return matched;
		}
		off += next;
	}
	return false;
}

static bool
x_probe(void)
{
	uint32_t cap = x_rd(0), hcs = x_rd(4), hcs2 = x_rd(8), hcc = x_rd(16);
	uint32_t db = x_rd(20), rt = x_rd(24);
	if (cap >> 16 < 0x0100 || cap >> 16 > 0x0120 || (cap & 0xffu) < 0x20u ||
	    (cap & 3u) || hcs == UINT32_MAX || hcs2 == UINT32_MAX || hcc == UINT32_MAX ||
	    !(hcs & 0xffu) || !((hcs >> 8) & 0x7ffu) || (hcs >> 24) < x.io.usb2_port) {
		return false;
	}
	x.op = cap & 0xffu;
	x.port = x.op + 0x400u + 16u * (x.io.usb2_port - 1u);
	x.scratch = ((hcs2 >> 16) & 0x3e0u) | (hcs2 >> 27);
	x.stride = hcc & (1u << 2) ? 64u : 32u;
	uint32_t port_end = x.op + 0x400u + 16u * (hcs >> 24);
	if (x.scratch > X_MAX_SCRATCH || port_end > x.io.span ||
	    !x_protocol(hcc, hcs >> 24) ||
	    (db & 3u) || db < port_end || db > x.io.span - 8u ||
	    (rt & 31u) || rt < port_end || rt > x.io.span - 64u ||
	    (db < rt + 64u && rt < db + 8u)) {
		return false;
	}
	x.bell = db;
	x.runtime = rt;
	uint32_t status = x_rd(x.op + 4);
	uint32_t pages = x_rd(x.op + 8);
	return (status & (X_HALTED | X_CNR | X_FAULT)) == X_HALTED &&
	       !(x_rd(x.op) & (X_RUN | X_RESET)) && pages != UINT32_MAX && (pages & 1u);
}

/* A completed reset, not an expired timer, releases all DMA ownership.
 * Failure leaves armed set, including failure after stopping but before
 * reset completion. The board must not reuse mappings in that case. */
static bool
x_halt_reset(void)
{
	uint32_t cmd = x_rd(x.op);
	if (cmd == UINT32_MAX) {
		return false;
	}
	if (cmd & X_RUN) {
		x_wr(x.op, cmd & ~(uint32_t)X_RUN);
	}
	if (!x_wait(x.op + 4u, X_HALTED, X_HALTED, X_HALT_TIMEOUT)) {
		return false;
	}
	if (!(cmd & X_RESET)) {
		if (!x_wait(x.op + 4u, X_CNR, 0, X_RESET_TIMEOUT)) {
			return false;
		}
		x_wr(x.op, X_RESET);
	}
	if (!x_wait(x.op, X_RESET | X_RUN, 0, X_RESET_TIMEOUT) ||
	    !x_wait(x.op + 4u, X_HALTED | X_CNR | X_FAULT, X_HALTED, X_RESET_TIMEOUT)) {
		return false;
	}
	x_fence();
	x.running = false;
	x.armed = false;
	return true;
}

static bool
x_run(void)
{
	x.armed = true;
	if (!x_halt_reset()) {
		return false;
	}
	x.armed = true;
	__builtin_memset(x.io.dma_cpu, 0, x.io.dma_bytes);
	x.command = (struct x_ring){ X_COMMAND, 0, 1 };
	x.control = (struct x_ring){ X_CONTROL, 0, 1 };
	x.cursor = 0;
	x.cycle = 1;
	if (x.scratch) {
		x_words(X_DCBAA)[0] = x_bus(X_SP_ARRAY);
		for (uint32_t i = 0; i < x.scratch; ++i) {
			x_words(X_SP_ARRAY)[2 * i] = x_bus(X_SCRATCH + i * X_PAGE);
		}
	}
	x_words(X_DCBAA)[2] = x_bus(X_DEVICE);
	x_words(X_ERST)[0] = x_bus(X_EVENTS);
	x_words(X_ERST)[2] = X_EVENT_COUNT;
	x_fence();
	x_wr(x.op + 0x38u, 1u); /* MaxSlotsEn */
	x_wr_address(x.op + 0x30u, x_bus(X_DCBAA));
	x_wr_address(x.op + 0x18u, x_bus(X_COMMAND) | 1u);
	x_wr(x.runtime + 0x28u, 1u);
	x_wr_address(x.runtime + 0x38u, x_bus(X_EVENTS));
	x_wr_address(x.runtime + 0x30u, x_bus(X_ERST));
	x_fence();
	x_wr(x.op, X_RUN);
	x.running = x_wait(x.op + 4u, X_HALTED | X_CNR | X_FAULT, 0, X_HALT_TIMEOUT);
	return x.running;
}

/* The first TRB of a multi-stage control transfer is withheld until
 * the last stage and any Link TRB are visible. Otherwise a running ring
 * may observe the Setup stage before we have published its Status stage. */
static uint32_t
x_put(struct x_ring *ring, uint32_t lo, uint32_t hi, uint32_t size,
    uint32_t flags, bool withhold)
{
	uint32_t off = ring->base + ring->producer * 16u;
	volatile uint32_t *trb = x_words(off);
	trb[0] = lo;
	trb[1] = hi;
	trb[2] = size;
	uint32_t cycle = ring->cycle;
	if (++ring->producer == X_LINK) {
		volatile uint32_t *link = x_words(ring->base + X_LINK * 16u);
		link[0] = x_bus(ring->base);
		link[1] = 0;
		link[2] = 0;
		x_fence();
		link[3] = X_TYPE(6) | 2u | cycle;
		ring->cycle ^= 1;
		ring->producer = 0;
	}
	x_fence();
	trb[3] = flags | (cycle ^ (uint32_t)withhold);
	return off;
}

static void
x_doorbell(uint32_t index, uint32_t dci)
{
	x_fence();
	x_wr(x.bell + index * 4u, dci);
}

/* One 256-event segment. Read the ownership bit before the body; retire
 * only the TRB we copied. No global IRQ delivery is enabled here. */
static bool
x_take(struct x_event *e)
{
	volatile uint32_t *t = x_words(X_EVENTS + x.cursor * 16u);
	uint32_t flags = t[3];
	if ((flags & 1u) != x.cycle) {
		return false;
	}
	x_fence();
	*e = (struct x_event){ t[0], t[1], t[2], flags };
	if (++x.cursor == X_EVENT_COUNT) {
		x.cursor = 0;
		x.cycle ^= 1;
	}
	x_fence();
	x_wr_address(x.runtime + 0x38u, x_bus(X_EVENTS + x.cursor * 16u) | 8u);
	return true;
}
