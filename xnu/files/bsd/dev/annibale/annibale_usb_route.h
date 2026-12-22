#ifndef _ANNIBALE_USB_ROUTE_H_
#define _ANNIBALE_USB_ROUTE_H_

#include <stdbool.h>

/*
 * One serialized USB worker calls these, never an IRQ or an inline
 * completion. The built-in HAL writer stays on its own clock and lock.
 *
 * attach owns enumeration and opening a new stream on an ATTACHED port.
 * Once attached, submit one consecutive 1 ms packet for each available
 * transfer slot. False preserves the cursor and source frames: resolve
 * backpressure, feedback or port state before attempting another packet.
 *
 * Call detach on confirmed removal, stream failure or deliberate stop,
 * including when there is no pending PCM. This returns future writes to
 * their regular sink; the worker still owns host cancellation and drain.
 */
bool annibale_usb_route_attach(void);
bool annibale_usb_route_submit(void);
void annibale_usb_route_detach(void);

#endif /* _ANNIBALE_USB_ROUTE_H_ */
