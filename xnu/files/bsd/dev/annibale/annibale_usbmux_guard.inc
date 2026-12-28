/*
 * annibale_usbmux_guard.inc - Root-only sysctl kern.annibale.usbmux_peer_verify
 * verifying that an accepted 127.0.0.1 TCP connection originates from an
 * in-kernel AppleUSBDeviceMux socket (SOF1_IN_KERNEL_SOCKET, last_pid == 0).
 *
 * Included by annibale_rest.c (which has annibale_usb_native_active()).
 */
#include <netinet/in.h>
#include <netinet/in_pcb.h>
#include <netinet/tcp_var.h>
#include <sys/kauth.h>
#include <sys/proc.h>
#include <sys/socketvar.h>
#include "annibale_usbmux_guard.h"

extern void annibale_usb_mux_configured(void);

static int
annibale_usbmux_peer_verify_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	if (proc_suser(current_proc()) != 0) {
		return EPERM;
	}
	if (req->newptr == USER_ADDR_NULL || req->newlen != sizeof(struct annibale_usbmux_peer_req)) {
		return EINVAL;
	}

	struct annibale_usbmux_peer_req peer_req;
	int err = SYSCTL_IN(req, &peer_req, sizeof(peer_req));
	if (err != 0) {
		return err;
	}
	if (!annibale_usbmux_peer_req_valid(&peer_req)) {
		return EINVAL;
	}

	bool native_active = annibale_usb_native_active();
	bool pcb_found = false;
	bool pcb_alive = false;
	uint32_t so_flags1 = 0u;
	int last_pid = -1;
	uint64_t last_upid = 1u;

	if (native_active) {
		/*
		 * in_pcblookup_hash(pcbinfo, faddr, fport, laddr, lport, wildcard, ifp):
		 * From the client (AppleUSBDeviceMux) socket's perspective, foreign addr/port
		 * is our listener (127.0.0.1:local_port) and local addr/port is its ephemeral
		 * endpoint (127.0.0.1:peer_port), both in network byte order.
		 */
		struct in_addr lo_addr;
		lo_addr.s_addr = htonl(INADDR_LOOPBACK);
		struct inpcb *inp = in_pcblookup_hash(&tcbinfo,
		    lo_addr, htons(peer_req.local_port),
		    lo_addr, htons(peer_req.peer_port), 0, NULL);
		if (inp != NULL) {
			pcb_found = true;
			struct socket *so = inp->inp_socket;
			if (so != NULL) {
				socket_lock(so, 1);
				pcb_alive = (inp->inp_state != INPCB_STATE_DEAD) &&
				    ((so->so_flags & SOF_PCBCLEARING) == 0);
				if (pcb_alive) {
					so_flags1 = so->so_flags1;
					last_pid = so->last_pid;
					last_upid = so->last_upid;
				}
				socket_unlock(so, 1);
			}
			in_pcb_checkstate(inp, WNT_RELEASE, 0);
		}
	}

	int32_t trusted = annibale_usbmux_peer_is_trusted(native_active, pcb_found, pcb_alive,
	    so_flags1, SOF1_IN_KERNEL_SOCKET, last_pid, last_upid) ? 1 : 0;
	if (trusted) {
		annibale_usb_mux_configured();
	}
	if (req->oldptr != USER_ADDR_NULL) {
		return SYSCTL_OUT(req, &trusted, sizeof(trusted));
	}
	return trusted ? 0 : EACCES;
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, usbmux_peer_verify,
    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, annibale_usbmux_peer_verify_sysctl, "I",
    "Verify whether a 127.0.0.1 TCP peer is an in-kernel AppleUSBDeviceMux socket");
