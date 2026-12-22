/* What the Apps processors ask of the memory's clock: bsd/dev/annibale/annibale_ddr.c. */
#ifndef _SYS_ANNIBALE_DDR_H_
#define _SYS_ANNIBALE_DDR_H_

#include <stdbool.h>
#include <stdint.h>

bool annibale_ddr_request(uint32_t mhz);

#endif /* _SYS_ANNIBALE_DDR_H_ */
