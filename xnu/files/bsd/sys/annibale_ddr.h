/* What the Apps processors ask of the memory's clock: bsd/dev/annibale/annibale_ddr.c. */
#ifndef _SYS_ANNIBALE_DDR_H_
#define _SYS_ANNIBALE_DDR_H_

#include <stdbool.h>
#include <stdint.h>

bool annibale_ddr_request(uint32_t mhz);
uint64_t annibale_soc_slept_ms(void);
void annibale_soc_sleep_aosd(uint64_t *ms_out, uint32_t *entries_out);

#endif /* _SYS_ANNIBALE_DDR_H_ */
