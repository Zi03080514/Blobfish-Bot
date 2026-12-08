#ifndef SERIAL_PORT_H
#define SERIAL_PORT_H
#include "stm32f4xx_hal.h"

/* PRIMASK is restored, so nested use never enables a previously masked IRQ. */
static inline uint32_t serial_enter_critical(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    __DMB();
    return mask;
}

static inline void serial_exit_critical(uint32_t mask)
{
    __DMB();
    __set_PRIMASK(mask);
}
#endif /* SERIAL_PORT_H */
