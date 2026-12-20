#ifndef SEEDOOMBA_MISSION_H
#define SEEDOOMBA_MISSION_H

#include <stdbool.h>
#include <stdint.h>

/* Call after the driver tasks exist, before vTaskStartScheduler(). */
void seedoomba_start(void);

/* E-stop interrupt handler (GP11 falling; set up by the safe task). */
void estop_isr(void);

#endif
