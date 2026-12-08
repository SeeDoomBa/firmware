/*
 * motor_ctrl.c - see motor_ctrl.h.
 */
#include "motor_ctrl.h"

#include <math.h>
#include <stddef.h>

/* Timers accumulate float dt; allow for rounding (8 x 0.01f < 0.08f). */
#define TIMER_EPS_S 1e-5f

void motor_ctrl_default_config(motor_ctrl_config_t *cfg)
{
    /* Rates match the original test at a 10 ms tick:
     * 2.5, 3.0 and 4.0 PWM counts (of 255) per tick. */
    cfg->max_duty            = 1.0f;
    cfg->accel_per_s         = 1.0f;   /* 0 -> 70 % in 0.7 s */
    cfg->decel_per_s         = 1.2f;
    cfg->backoff_per_s       = 1.6f;   /* must be > accel so the limiter wins */
    cfg->current_limit_a     = MOTOR_CURRENT_LIMIT_A;
    cfg->overcurrent_fault_s = 0.080f; /* = 8 ticks of 10 ms */
    cfg->limit_timeout_s     = 2.0f;
}

void motor_ctrl_init(motor_ctrl_t *c, const motor_ctrl_config_t *cfg)
{
    c->cfg      = *cfg;
    c->target   = 0.0f;
    c->duty     = 0.0f;
    c->state    = MOTOR_STATE_STOPPED;
    c->fault    = MOTOR_FAULT_NONE;
    c->limiting = false;
    c->over_s   = 0.0f;
    c->limit_s  = 0.0f;
}

void motor_ctrl_set_target(motor_ctrl_t *c, float duty)
{
    float m = c->cfg.max_duty;
    if (isnan(duty)) {
        duty = 0.0f;
    }
    if (duty > m) {
        duty = m;
    } else if (duty < -m) {
        duty = -m;
    }
    c->target = duty;
}

static float move_toward(float x, float goal, float step)
{
    if (x < goal) {
        return (x + step < goal) ? x + step : goal;
    }
    return (x - step > goal) ? x - step : goal;
}

static float latch_fault(motor_ctrl_t *c, motor_fault_t f)
{
    c->fault    = f;
    c->state    = MOTOR_STATE_FAULT;
    c->duty     = 0.0f;
    c->limiting = false;
    c->over_s   = 0.0f;
    c->limit_s  = 0.0f;
    return 0.0f;
}

static motor_state_t classify(const motor_ctrl_t *c)
{
    if (c->duty == 0.0f && c->target == 0.0f) {
        return MOTOR_STATE_STOPPED;
    }
    if (c->duty == c->target) {
        return MOTOR_STATE_CRUISE;
    }
    if (c->duty == 0.0f ||
        (c->duty * c->target > 0.0f && fabsf(c->target) > fabsf(c->duty))) {
        return MOTOR_STATE_ACCEL;
    }
    return MOTOR_STATE_DECEL;
}

float motor_ctrl_step(motor_ctrl_t *c, float i_motor_a, bool driver_fault, float dt_s)
{
    const motor_ctrl_config_t *k = &c->cfg;

    if (!(dt_s > 0.0f)) {
        dt_s = 0.0f;
    }

    if (c->fault == MOTOR_FAULT_NONE && driver_fault) {
        latch_fault(c, MOTOR_FAULT_DRIVER);
    }
    if (c->fault != MOTOR_FAULT_NONE) {
        c->duty  = 0.0f;
        c->state = MOTOR_STATE_FAULT;
        return 0.0f;
    }

    /* Priority 1: current limit. Leaky timer: +dt over, -dt under, so a
     * limiter hunting around the limit does not trip, a hard overload does. */
    bool over = i_motor_a > k->current_limit_a;
    if (over) {
        c->over_s += dt_s;
    } else {
        c->over_s -= dt_s;
        if (c->over_s < 0.0f) {
            c->over_s = 0.0f;
        }
    }
    if (c->over_s + TIMER_EPS_S >= k->overcurrent_fault_s) {
        return latch_fault(c, MOTOR_FAULT_OVERCURRENT);
    }

    float mag = fabsf(c->duty);
    if (over) {
        /* Back off at least backoff_per_s, more when far over: current is
         * roughly proportional to duty under heavy load, so scaling by
         * limit/I (with 5 % margin) gets back under in about one tick. */
        float fixed  = mag - k->backoff_per_s * dt_s;
        float scaled = mag * 0.95f * k->current_limit_a / i_motor_a;
        mag = (scaled < fixed) ? scaled : fixed;
        if (mag < 0.0f) {
            mag = 0.0f;
        }
        c->duty     = (c->duty < 0.0f) ? -mag : mag;
        c->limiting = true;
    } else {
        /* Priority 2: ramp. Reversal goes through 0 first. */
        float goal = c->target;
        if (c->duty * goal < 0.0f) {
            goal = 0.0f;
        }
        float rate = (fabsf(goal) > mag) ? k->accel_per_s : k->decel_per_s;
        c->duty = move_toward(c->duty, goal, rate * dt_s);
    }

    /* A motor that cannot reach its target without exceeding the limit
     * (e.g. stalled) would otherwise sit at the limit forever. */
    if (c->limiting) {
        if (!over && c->duty == c->target) {
            c->limiting = false;
            c->limit_s  = 0.0f;
        } else {
            c->limit_s += dt_s;
            if (c->limit_s + TIMER_EPS_S >= k->limit_timeout_s) {
                return latch_fault(c, MOTOR_FAULT_LIMIT_TIMEOUT);
            }
        }
    }

    c->state = classify(c);
    return c->duty;
}

void motor_ctrl_trip(motor_ctrl_t *c, motor_fault_t f)
{
    if (c->fault == MOTOR_FAULT_NONE && f != MOTOR_FAULT_NONE) {
        latch_fault(c, f);
    }
}

void motor_ctrl_clear_fault(motor_ctrl_t *c)
{
    c->fault    = MOTOR_FAULT_NONE;
    c->target   = 0.0f;
    c->duty     = 0.0f;
    c->limiting = false;
    c->over_s   = 0.0f;
    c->limit_s  = 0.0f;
    c->state    = MOTOR_STATE_STOPPED;
}

float motor_is_volts_to_amps(float v_is)
{
    return (v_is * MOTOR_K_ILIS) / MOTOR_R_IS_OHMS;
}

const char *motor_state_name(motor_state_t s)
{
    switch (s) {
    case MOTOR_STATE_STOPPED: return "STOPPED";
    case MOTOR_STATE_ACCEL:   return "ACCEL";
    case MOTOR_STATE_CRUISE:  return "CRUISE";
    case MOTOR_STATE_DECEL:   return "DECEL";
    case MOTOR_STATE_FAULT:   return "FAULT";
    }
    return "UNKNOWN";
}

const char *motor_fault_name(motor_fault_t f)
{
    switch (f) {
    case MOTOR_FAULT_NONE:          return "none";
    case MOTOR_FAULT_OVERCURRENT:   return "overcurrent";
    case MOTOR_FAULT_LIMIT_TIMEOUT: return "limit_timeout";
    case MOTOR_FAULT_DRIVER:        return "driver";
    case MOTOR_FAULT_SENSE:         return "sense";
    case MOTOR_FAULT_MOTION:        return "motion";
    }
    return "unknown";
}
