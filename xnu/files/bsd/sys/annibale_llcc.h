/* The system cache in front of the memory (LLCC): bsd/dev/annibale/annibale_llcc.c. */
#ifndef _SYS_ANNIBALE_LLCC_H_
#define _SYS_ANNIBALE_LLCC_H_

#include <stdbool.h>
#include <stdint.h>

#define ANNIBALE_LLCC_GPU       9u
#define ANNIBALE_LLCC_GPUHTW    11u

void annibale_llcc_init(void);
/* Turns a client's slice on; false while the slices' table is not written (boot-arg llcc=0). */
bool annibale_llcc_activate(uint32_t slice);

#endif /* _SYS_ANNIBALE_LLCC_H_ */
