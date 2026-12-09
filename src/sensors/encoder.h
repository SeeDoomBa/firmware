/*
 * encoder.h - track motor quadrature encoders (FIT0185, 16 CPR on the motor
 * shaft, level-shifted by the CD4504), counted by PIO.
 *
 * One PIO state machine per encoder runs quadrature_encoder.pio (from
 * pico-examples, 24 instructions, must sit at address 0 of its PIO block).
 * Counts all 4 edges per cycle, no CPU load, no interrupts, up to
 * millions of steps/s.
 *
 * Pins: B must be A + 1 (PIO reads 2 consecutive pins).
 *   port (M201): A GP18, B GP19
 *   stbd (M202): A GP20, B GP21  (via J207/J208)
 *
 * Sign: + when A leads B (same convention as the old IRQ lookup table).
 * Which way that is for the vehicle is set in motor.h (MOTOR_<SIDE>_ENC_INVERT).
 */
#ifndef ENCODER_H
#define ENCODER_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    ENCODER_PORT = 0,
    ENCODER_STBD = 1,
    ENCODER_COUNT
} encoder_id_t;

#ifndef ENCODER_PORT_A_PIN
#define ENCODER_PORT_A_PIN  18   /* B = 19 */
#endif
#ifndef ENCODER_STBD_A_PIN
#define ENCODER_STBD_A_PIN  20   /* B = 21 */
#endif

/* Finds a PIO block with room for the program at address 0 and two free
 * state machines, loads it and starts both. Safe to call more than once.
 * false if no PIO block has room (check what else uses PIO). */
bool encoder_init(void);

/* Count since encoder_init(), signed 32 bit (wraps after ~29 km at
 * 72k counts/m). Any task; returns within a few PIO cycles. 0 before init. */
int32_t encoder_get_count(encoder_id_t id);

#endif /* ENCODER_H */
