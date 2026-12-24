/*
 * A TLMM pin that can wake the chip from its sleep: bsd/dev/annibale/annibale_wake_pin.c.
 *
 * TLMM has no clock then. The always-on power domain controller (PDC) watches the pin instead, and turns its falling
 * into an interrupt of its own.
 */
#ifndef _SYS_ANNIBALE_WAKE_PIN_H_
#define _SYS_ANNIBALE_WAKE_PIN_H_

#include <mach/mach_types.h>
#include <stdbool.h>
#include <stdint.h>

struct annibale_wake_pin {
	uint32_t gpio, pdc;             /* pinctrl-sm8750.c, sm8750_pdc_map */
	uint32_t intid;                 /* the PDC pin's, by the device tree's qcom,pdc-ranges */
	void (*fell)(void);             /* in the interrupt, once for each time it was armed; or NULL */
	vm_offset_t pin, word;          /* 0 until set up */
	bool armed;
};

/* false: the pin cannot wake the chip */
bool annibale_wake_pin_setup(struct annibale_wake_pin *p);
/* One caller at a time, from any context. What the pin does while not armed is nobody's concern. */
void annibale_wake_pin_arm(struct annibale_wake_pin *p);
void annibale_wake_pin_disarm(struct annibale_wake_pin *p);
bool annibale_wake_pin_high(const struct annibale_wake_pin *p);

#endif /* _SYS_ANNIBALE_WAKE_PIN_H_ */
