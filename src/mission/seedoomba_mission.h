#ifndef SEEDOOMBA_MISSION_H
#define SEEDOOMBA_MISSION_H

#include <stdbool.h>
#include <stdint.h>

/* Call after the driver tasks exist, before vTaskStartScheduler(). */
void seedoomba_start(void);

/* GPIO interrupt handlers (enable them from a core-1 task). */
void estop_isr(void);
void spike_ls_isr(bool down);

#endif