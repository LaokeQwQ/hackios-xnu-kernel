/*
 * annibale_usbmux_guard.h - Pure validation logic and ABI structs for
 * kern.annibale.usbmux_peer_verify (S8 Native USB side-channel security guard).
 *
 * AppleUSBDeviceMux runs inside the XNU kernel and opens loopback TCP sockets
 * via sock_socket_internal(), which sets SOF1_IN_KERNEL_SOCKET and leaves
 * last_pid == 0 && last_upid == 0 (bsd/kern/kpi_socket.c). No userland process
 * (including root or sandboxed third-party apps) can forge these invariants.
 */
#ifndef _ANNIBALE_USBMUX_GUARD_H_
#define _ANNIBALE_USBMUX_GUARD_H_

#include <stdbool.h>
#include <stdint.h>

#define ANNIBALE_USBMUX_SIDECHANNEL_PORT  29090u

struct annibale_usbmux_peer_req {
	uint16_t local_port; /* host byte order: listener port on 127.0.0.1 */
	uint16_t peer_port;  /* host byte order: accepted client port on 127.0.0.1 */
};

static inline bool
annibale_usbmux_peer_req_valid(const struct annibale_usbmux_peer_req *req)
{
	return req != NULL && req->local_port != 0u && req->peer_port != 0u;
}

static inline bool
annibale_usbmux_peer_is_trusted(bool usb_native_active, bool pcb_found,
    bool pcb_alive, uint32_t so_flags1, uint32_t in_kernel_flag_bit,
    int last_pid, uint64_t last_upid)
{
	if (!usb_native_active || !pcb_found || !pcb_alive) {
		return false;
	}
	if ((so_flags1 & in_kernel_flag_bit) == 0u) {
		return false;
	}
	return last_pid == 0 && last_upid == 0u;
}

#endif /* _ANNIBALE_USBMUX_GUARD_H_ */
