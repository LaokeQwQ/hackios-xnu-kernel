/* The loader requests conservative graphics only for the second safe boot mode. */
#ifndef _SYS_ANNIBALE_GRAPHICS_BOOT_H_
#define _SYS_ANNIBALE_GRAPHICS_BOOT_H_

#include <stdbool.h>
#include <stdint.h>
#ifdef KERNEL
#include <pexpert/pexpert.h>
#endif

static inline bool
annibale_safe_graphics_boot(void)
{
	uint32_t safe = 0, gfx = 0;
	return PE_parse_boot_argn("annibale_safemode", &safe, sizeof(safe)) && safe == 1u &&
	       PE_parse_boot_argn("annibale_safe_gfx", &gfx, sizeof(gfx)) && gfx == 1u;
}

#endif /* _SYS_ANNIBALE_GRAPHICS_BOOT_H_ */
