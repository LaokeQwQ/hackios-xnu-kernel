/* Doorbells from the chip's other processors: bsd/dev/annibale/annibale_ipcc.c. */
#ifndef _SYS_ANNIBALE_IPCC_H_
#define _SYS_ANNIBALE_IPCC_H_

#include <stdbool.h>
#include <stdint.h>

/* From now on the client's doorbell counts up *rung and wakes annibale_ipcc_wait(); false: it cannot, poll. */
bool annibale_ipcc_listen(uint32_t client, uint32_t signal, volatile uint32_t *rung);
void annibale_ipcc_wait(volatile uint32_t *rung, uint32_t seen, uint64_t deadline);

#endif /* _SYS_ANNIBALE_IPCC_H_ */
