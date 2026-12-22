#ifndef _ANNIBALE_USB_XHCI_H_
#define _ANNIBALE_USB_XHCI_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * Opt-in, polling xHCI provider for a dedicated USB2 root port. No raw
 * physical addresses, boot-time probe, port power or DWC3 role writes.
 *
 * Pass a live, exclusive lease from the board. The board must have stopped
 * firmware callbacks, drained IRQs and old DMA, selected DFP with VBUS on,
 * and established a coherent 64 KiB USB-only S1 mapping in the K90 IOVA
 * aperture. The board must keep those resources until stop() succeeds.
 * A stale lease must never be renewed over a new instance of the hardware.
 *
 * Run all entry points on the same worker; callbacks are synchronous and
 * cannot reenter. Accessors must issue ordered little-endian MMIO at offsets
 * from CAPLENGTH. fence() is a full CPU/device DMA barrier, including before
 * doorbells and after observing the controller-owned cycle bit. available()
 * guarantees these operations are safe for the duration of this worker call.
 */
#define ANNIBALE_USB_XHCI_DMA_SIZE 65536u

struct annibale_usb_xhci_lease {
	void *ctx;
	bool (*available)(void *ctx, uint64_t generation);
	uint32_t (*read32)(void *ctx, uint32_t offset);
	void (*write32)(void *ctx, uint32_t offset, uint32_t value);
	void (*fence)(void *ctx);
	uint64_t (*now_us)(void *ctx);
	void (*delay_us)(void *ctx, uint32_t us);

	uint64_t generation;
	uint32_t span;
	uint8_t usb2_port;    /* 1-based, from the supported protocol capability */
	uint8_t slot_type;
	uint16_t budget_ma;   /* after power negotiation, including default load */
	void *dma_cpu;
	uint64_t dma_iova;
	size_t dma_bytes;
};

enum annibale_usb_xhci_state {
	ANNIBALE_USB_XHCI_OFF = 0,  /* no resources retained */
	ANNIBALE_USB_XHCI_IDLE,
	ANNIBALE_USB_XHCI_DEBOUNCE,
	ANNIBALE_USB_XHCI_UNSUPPORTED,  /* retry after a new connection */
	ANNIBALE_USB_XHCI_STREAM,
	ANNIBALE_USB_XHCI_HELD  /* retain lease, DMA and context; retry stop */
};

/* Start requires a halted controller. Poll at least once per millisecond
 * while streaming, and on link changes. These calls can block during reset
 * and enumeration; never call from an interrupt or the mixer thread. */
enum annibale_usb_xhci_state annibale_usb_xhci_start(const struct annibale_usb_xhci_lease *lease);
enum annibale_usb_xhci_state annibale_usb_xhci_poll(void);
bool annibale_usb_xhci_stop(void);

#endif /* _ANNIBALE_USB_XHCI_H_ */
