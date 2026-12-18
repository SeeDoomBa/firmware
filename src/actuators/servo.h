/*
 * servo.h - hobby servo on one PWM pin, 50 Hz, 1 us steps.
 *
 * Seed dispenser servo M302 (schematic sheet 3): signal GP10 (PWM slice 5 A,
 * also J801 pin 7), power +5V_servo through F302 1 A T, C301/C302 at the
 * servo. GND_servo must be joined to the Pico ground somewhere, or the
 * signal has no reference.
 *
 * GP11 is slice 5 B: anything else on GP11 using PWM would share the 50 Hz
 * period set here.
 */
#ifndef SERVO_H
#define SERVO_H

#include <stdbool.h>
#include <stdint.h>

#define SERVO_MIN_US 500u
#define SERVO_MAX_US 2500u

/* Set up the pin, no pulses yet. */
void servo_init(unsigned gpio);
/* Send pulses of this width (clamped to SERVO_MIN_US..SERVO_MAX_US). */
void servo_set_us(uint16_t us);
/* Stop pulses: the servo stops driving and goes limp. */
void servo_relax(void);
/* Last width sent, 0 when relaxed. */
uint16_t servo_get_us(void);

#endif /* SERVO_H */
