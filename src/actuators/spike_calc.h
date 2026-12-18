/*
 * spike_calc.h - pure C helpers for the spike motor (no SDK, host-testable)
 *
 * DRV8871 truth table: IN1 IN2 = 1 0 forward, 0 1 reverse, 1 1 brake, 0 0 coast.
 * Drive is slow decay: one input held high, the other PWM'd, so the "off" part
 * of each period is brake and the current recirculates inside the driver.
 */
#ifndef SPIKE_CALC_H
#define SPIKE_CALC_H

#include <stdbool.h>
#include <stdint.h>

#define SPIKE_AVG_MAX 16

/* Moving average over the last `len` values (len <= SPIKE_AVG_MAX). */
typedef struct {
    float   buf[SPIKE_AVG_MAX];
    float   sum;
    uint8_t len, n, idx;
} spike_avg_t;

void  spike_avg_init(spike_avg_t *a, uint8_t len);
void  spike_avg_reset(spike_avg_t *a);
void  spike_avg_push(spike_avg_t *a, float x);
bool  spike_avg_full(const spike_avg_t *a);
float spike_avg_value(const spike_avg_t *a);

/* Leaky stall counter: +1 per tick over the limit, -1 per tick under.
 * Returns true once count reaches trip. */
typedef struct {
    uint16_t count;
    uint16_t trip;
} spike_stall_t;

bool spike_stall_update(spike_stall_t *s, bool over);

/* Move cur toward target by at most step. A sign change passes through 0. */
float spike_slew(float cur, float target, float step);

/* PWM levels for IN1/IN2 (counter < level -> pin high, full = top + 1).
 * duty -1..1, + = forward (IN1 high, IN2 low for |duty| of the period).
 * duty 0: brake (both high) or coast (both low). */
void spike_levels(float duty, bool coast, uint16_t top,
                  uint16_t *in1, uint16_t *in2);

/* Winding current from the averaged supply current.
 * Slow decay: the supply only carries the motor current while driving, so
 * I_supply(avg) = |duty| * I_motor(avg)  ->  I_motor = I_supply / |duty|.
 * Returns false (and *i_motor = 0) when |duty| < min_duty. */
bool spike_winding_current(float i_sup_a, float duty_abs, float min_duty,
                           float *i_motor_a);

/* Torque ~ Kt * (I - I_noload), scaled so stall current -> stall torque.
 * Takes |I|, returns >= 0 (caller applies the sign). */
float spike_torque_kgcm(float i_motor_a, float i_noload_a,
                        float i_stall_a, float t_stall_kgcm);

#define SPIKE_KGCM_TO_NM 0.0980665f

/* Limit switch debounce: a press counts at once (safety), a release only
 * after `release_ticks` consecutive "not pressed" readings. */
typedef struct {
    uint8_t release_ticks;
    uint8_t cnt;
    bool    pressed;
} spike_debounce_t;

bool spike_debounce(spike_debounce_t *d, bool raw_pressed);

/* + duty = down. Returns 0 if duty would drive into an active limit,
 * otherwise duty unchanged (moving away from a limit is allowed). */
float spike_limit_gate(float duty, bool up_pressed, bool down_pressed);

/* NTC on the HIGH side of a divider (3V3 - NTC - node - R_fixed - GND), Beta model.
 * Returns deg C, or NAN if the node voltage is outside (0.5 %, 99.5 %) of supply
 * (open or shorted thermistor). */
float spike_ntc_c(float v_node, float v_supply, float r_fixed,
                  float r25, float beta);

#endif
