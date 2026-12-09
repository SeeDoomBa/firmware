/*
 * motor_vel.c - see motor_vel.h.
 */
#include "motor_vel.h"

#include <math.h>

#define PWM_COUNTS_OLD 6250.0f   /* WRAP 6249 + 1, the units the gains were tuned in */

/* No-load track speed at 100 % duty: 83 RPM x pi x 37 mm sprocket. */
#define TOP_SPEED_MPS  (83.0f / 60.0f * 3.14159265f * 0.037f)   /* 0.161 m/s */

void motor_vel_default_config(motor_vel_config_t *cfg)
{
    cfg->accel_mps2 = 0.10f;
    cfg->decel_mps2 = 0.12f;
    cfg->kp         = 18000.0f / PWM_COUNTS_OLD;   /* 2.88 */
    cfg->ki         = 22000.0f / PWM_COUNTS_OLD;   /* 3.52 */
    /* Without feedforward these gains alone are slow on this motor (loop
     * gain 2.88 x 0.161 = 0.46): >5 s to settle under load. The PI then
     * only corrects for load and motor-to-motor differences. */
    cfg->ff         = 1.0f / TOP_SPEED_MPS;        /* 6.21 */
    /* Integral alone must be able to reach full duty (the old 0.25 m clamp
     * capped it at 0.88 duty, leaving a steady-state error under load).
     * Windup is handled by conditional integration in motor_vel_step(). */
    cfg->i_clamp_m  = 1.0f / cfg->ki;              /* 0.284 m */
    cfg->max_duty   = 1.0f;
}

void motor_vel_init(motor_vel_t *v, const motor_vel_config_t *cfg)
{
    v->cfg      = *cfg;
    v->target   = 0.0f;
    v->setpoint = 0.0f;
    v->integral = 0.0f;
}

void motor_vel_set_target(motor_vel_t *v, float mps)
{
    v->target = isnan(mps) ? 0.0f : mps;
}

static float clampf(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

static float move_toward(float x, float goal, float step)
{
    if (x < goal) {
        return (x + step < goal) ? x + step : goal;
    }
    return (x - step > goal) ? x - step : goal;
}

void motor_vel_reset(motor_vel_t *v, float measured_mps, float duty_now)
{
    v->setpoint = isnan(measured_mps) ? 0.0f : measured_mps;
    float pi_part = duty_now - v->cfg.ff * v->setpoint;
    v->integral = (v->cfg.ki > 0.0f)
                      ? clampf(pi_part / v->cfg.ki, -v->cfg.i_clamp_m, v->cfg.i_clamp_m)
                      : 0.0f;
}

float motor_vel_step(motor_vel_t *v, float measured_mps, bool hold_integral, float dt_s)
{
    const motor_vel_config_t *k = &v->cfg;
    if (!(dt_s > 0.0f)) {
        dt_s = 0.0f;
    }

    /* Setpoint ramp; a sign change goes through 0. */
    float goal = v->target;
    if (v->setpoint * goal < 0.0f) {
        goal = 0.0f;
    }
    float rate = (fabsf(goal) > fabsf(v->setpoint)) ? k->accel_mps2 : k->decel_mps2;
    v->setpoint = move_toward(v->setpoint, goal, rate * dt_s);

    if (v->setpoint == 0.0f) {
        v->integral = 0.0f;
        return 0.0f;
    }

    float err   = v->setpoint - measured_mps;
    float new_i = clampf(v->integral + err * dt_s, -k->i_clamp_m, k->i_clamp_m);
    float raw   = k->ff * v->setpoint + k->kp * err + k->ki * new_i;

    float out = (v->setpoint > 0.0f) ? clampf(raw, 0.0f, k->max_duty)
                                     : clampf(raw, -k->max_duty, 0.0f);

    /* Anti-windup: while the output is clamped or not applied as asked, only
     * accept integral changes that move it back toward the usable range. */
    bool blocked     = hold_integral || out != raw;
    bool winding_out = (err * v->setpoint) > 0.0f;
    if (!(blocked && winding_out)) {
        v->integral = new_i;
    }
    return out;
}
