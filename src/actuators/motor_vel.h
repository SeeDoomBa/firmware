/*
 * motor_vel.h - pure-C track velocity controller (one per motor).
 *
 * Ramps a velocity setpoint toward the target at accel/decel limits (m/s^2),
 * then a PI on the encoder velocity gives the duty request for motor_ctrl.
 * Duty = feedforward (setpoint / no-load top speed) + PI correction.
 * PI gains are the ones from the right-motor test (18000 / 22000 PWM counts
 * per m/s and per m at WRAP 6249), converted to duty units (/ 6250).
 *
 * Output has the same sign as the setpoint or is 0: the PI never drives
 * against the direction of travel (no plugging). Slowing down is done by
 * lowering the duty; the low-side brake in the PWM off-time does the rest.
 */
#ifndef MOTOR_VEL_H
#define MOTOR_VEL_H

#include <stdbool.h>

typedef struct {
    float accel_mps2;   /* setpoint ramp up */
    float decel_mps2;   /* setpoint ramp down */
    float kp;           /* duty per (m/s) of error */
    float ki;           /* duty per (m) of integrated error */
    float ff;           /* feedforward duty per (m/s) of setpoint, ~1 / top speed (0 = pure PI) */
    float i_clamp_m;    /* |integral| limit (m) */
    float max_duty;
} motor_vel_config_t;

typedef struct {
    motor_vel_config_t cfg;
    float target;       /* m/s, signed */
    float setpoint;     /* ramped target, m/s */
    float integral;     /* integrated error, m */
} motor_vel_t;

void motor_vel_default_config(motor_vel_config_t *cfg);
void motor_vel_init(motor_vel_t *v, const motor_vel_config_t *cfg);

/* Target velocity (m/s, signed). NaN -> 0. */
void motor_vel_set_target(motor_vel_t *v, float mps);

/* Bumpless start: setpoint = current velocity, integral such that the
 * output equals the duty currently applied. Target is left unchanged. */
void motor_vel_reset(motor_vel_t *v, float measured_mps, float duty_now);

/* One step. hold_integral = the output is not being applied as asked
 * (current limiter active or duty still slewing): the integral is then not
 * allowed to grow further. Returns the duty request (-max..max). */
float motor_vel_step(motor_vel_t *v, float measured_mps, bool hold_integral, float dt_s);

#endif /* MOTOR_VEL_H */
