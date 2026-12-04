#ifndef HOST_TEST_INTERRUPT_H
#define HOST_TEST_INTERRUPT_H

#include <stdint.h>

typedef uint32_t uint32;
uint32 interrupt_global_disable(void);
void interrupt_global_enable(uint32 mask);

#endif