/*
 * motor_ctrl.h - pure-C motor ramp + current-limit state machine.
 *
 * No Pico SDK / FreeRTOS dependencies, so it builds on the host
 * (tests/host/test_motor_ctrl_host.c). The motor task (motor.c) feeds it the
 * measured current once per control period and applies the duty it returns.
 *
 * Duty is signed, -1.0 .. +1.0. Positive = forward (RPWM), negative = reverse
 * (LPWM). A sign change always ramps through 0 first.
 */
#ifndef MOTOR_CTRL_H
#define MOTOR_CTRL_H

#include <stdbool.h>

/* BTS7960 current sense: I_L = I_IS * k_ILIS, V_IS = I_IS * R_IS.
 * k_ILIS is our lab trendline value (datasheet typ. 8500). */
#define MOTOR_R_IS_OHMS         1000.0f
#define MOTOR_K_ILIS            8645.766f

/* Test motor: 12 V geared, 131:1, 83 RPM. */
#define MOTOR_NOMINAL_CURRENT_A 2.00f
#define MOTOR_CURRENT_LIMIT_A   2.35f

typedef enum {
    MOTOR_STATE_STOPPED = 0,   /* duty 0, target 0 */
    MOTOR_STATE_ACCEL,         /* |duty| ramping up toward target */
    MOTOR_STATE_CRUISE,        /* duty == target */
    MOTOR_STATE_DECEL,         /* |duty| ramping down (stop, lower target or reversal) */
    MOTOR_STATE_FAULT          /* latched; output 0 until motor_ctrl_clear_fault() */
} motor_state_t;

typedef enum {
    MOTOR_FAULT_NONE = 0,
    MOTOR_FAULT_OVERCURRENT,   /* over limit for overcurrent_fault_s (leaky count) */
    MOTOR_FAULT_LIMIT_TIMEOUT, /* limiter held duty below target for limit_timeout_s (stall) */
    MOTOR_FAULT_DRIVER,        /* BTS7960 reported a fault on IS */
    MOTOR_FAULT_SENSE,         /* current sense unreadable (set by the caller) */
    MOTOR_FAULT_MOTION         /* driven but not moving / wrong way (set by the caller) */
} motor_fault_t;

typedef struct {
    float max_duty;            /* |target| clamp, 0..1 */
    float accel_per_s;         /* duty units per second */
    float decel_per_s;
    float backoff_per_s;       /* duty reduction rate while over the current limit */
    float current_limit_a;
    float overcurrent_fault_s;
    float limit_timeout_s;
} motor_ctrl_config_t;

typedef struct {
    motor_ctrl_config_t cfg;
    float target;              /* signed, clamped */
    float duty;                /* signed output */
    motor_state_t state;
    motor_fault_t fault;
    bool limiting;             /* current limiter has pulled duty below target */
    float over_s;              /* leaky over-limit timer */
    float limit_s;             /* time spent limiting since target was last reached */
} motor_ctrl_t;

void motor_ctrl_default_config(motor_ctrl_config_t *cfg);
void motor_ctrl_init(motor_ctrl_t *c, const motor_ctrl_config_t *cfg);

/* Signed target duty. NaN -> 0. Clamped to +-max_duty. */
void motor_ctrl_set_target(motor_ctrl_t *c, float duty);

/* One control step. i_motor_a = winding current estimate (>= 0).
 * driver_fault = IS pin shows the BTS7960 fault level.
 * Returns the signed duty to apply. */
float motor_ctrl_step(motor_ctrl_t *c, float i_motor_a, bool driver_fault, float dt_s);

/* Latch a fault detected outside the controller (no-op if one is latched). */
void motor_ctrl_trip(motor_ctrl_t *c, motor_fault_t f);

/* Clears a latched fault and sets target 0; the caller must command again. */
void motor_ctrl_clear_fault(motor_ctrl_t *c);

/* V_IS (volts, offset removed) -> load current (A). */
float motor_is_volts_to_amps(float v_is);

const char *motor_state_name(motor_state_t s);
const char *motor_fault_name(motor_fault_t f);

#endif /* MOTOR_CTRL_H */
