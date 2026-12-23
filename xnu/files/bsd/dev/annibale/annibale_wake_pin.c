/*
 * Pins that wake the chip (sys/annibale_wake_pin.h), after Linux drivers/pinctrl/qcom/pinctrl-msm.c and
 * drivers/irqchip/qcom-pdc.c.
 *
 * PDC_PIN_ENABLE only says what ends the sleep. While the chip is awake the PDC passes the pin on to the GIC in any
 * case, so the interrupt is masked there as well, and edges that came meanwhile are forgotten before it is unmasked.
 */
#include <mach/kern_return.h>
#include <sys/annibale_wake_pin.h>
#include <sys/systm.h>

#define TLMM_PIN_PHYS(n)        (0x0f100000UL + 0x1000UL * (n))
#define PIN_LEVEL               0x4             /* bit 0 */
#define PIN_WAKE_CONFIG         0x8
#define PIN_WAKE_PRESENT        (1u << 6)
#define PIN_WAKE_ENABLE         (1u << 7)
#define PDC_PIN_PHYS(n)         (0x0b220000UL + 0x110 + 4 * (n))
#define PDC_FALLING             2u
#define PDC_PIN_ENABLE          (1u << 3)

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern kern_return_t gic_v3_spi_attach(uint32_t intid, bool edge, void (*handler)(void *context, uint32_t intid), void *context);
extern void gic_v3_spi_mask(uint32_t intid);
extern void gic_v3_spi_unmask(uint32_t intid);
extern void gic_v3_spi_forget(uint32_t intid);
extern bool gic_v3_spi_state(uint32_t intid, unsigned *enabled, unsigned *pending);

#define rd(at)                  (*(volatile uint32_t *)(at))
#define wr(at, v)               (*(volatile uint32_t *)(at) = (v))

static void
wake_pin_fell(void *context, uint32_t intid)
{
	struct annibale_wake_pin *p = context;

	gic_v3_spi_mask(intid);
	if (p->fell != NULL) {
		p->fell();
	}
}

bool
annibale_wake_pin_setup(struct annibale_wake_pin *p)
{
	vm_offset_t pin, pdc;

	if (p->pin != 0) {
		return true;
	}
	pin = ml_io_map(TLMM_PIN_PHYS(p->gpio), 0x1000);
	pdc = ml_io_map(PDC_PIN_PHYS(p->pdc) & ~0xfffUL, 0x1000);
	if (pin == 0 || pdc == 0 || (rd(pin + PIN_WAKE_CONFIG) & PIN_WAKE_PRESENT) == 0) {
		printf("wake pin: GPIO%u cannot wake the chip\n", p->gpio);
		return false;
	}
	p->word = pdc + (PDC_PIN_PHYS(p->pdc) & 0xfff);
	wr(p->word, PDC_FALLING);
	if (gic_v3_spi_attach(p->intid, true, wake_pin_fell, p) != KERN_SUCCESS) {
		return false;
	}
	gic_v3_spi_mask(p->intid);
	wr(pin + PIN_WAKE_CONFIG, rd(pin + PIN_WAKE_CONFIG) | PIN_WAKE_ENABLE);
	p->pin = pin;
	return true;
}

void
annibale_wake_pin_arm(struct annibale_wake_pin *p)
{
	if (!p->armed) {
		p->armed = true;
		wr(p->word, PDC_FALLING | PDC_PIN_ENABLE);
		gic_v3_spi_forget(p->intid);
		gic_v3_spi_unmask(p->intid);
	}
}

void
annibale_wake_pin_disarm(struct annibale_wake_pin *p)
{
	unsigned enabled = 0, pending = 0;

	if (p->armed) {
		p->armed = false;
		wr(p->word, PDC_FALLING);
		if (!gic_v3_spi_state(p->intid, &enabled, &pending) || !pending) {
			gic_v3_spi_mask(p->intid);
		}                               /* else wake_pin_fell() is about to run, and does it */
	}
}

bool
annibale_wake_pin_high(const struct annibale_wake_pin *p)
{
	return rd(p->pin + PIN_LEVEL) & 1;
}
