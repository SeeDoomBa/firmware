/*
 * motor.h - port + starboard track motors: two BTS7960 (U201 / U203,
 * schematic sheet 2), FIT0185 motors with encoders, current sense on the
 * ADS1115 (U401).
 *
 * Task `motor` runs every MOTOR_CTRL_PERIOD_MS (20 ms). Per motor:
 *   encoder counts -> distance and velocity
 *   ADS1115 IS voltage -> current
 *   VELOCITY mode: setpoint ramp + PI (motor_vel) -> duty request
 *   DUTY mode:     duty request given directly
 *   motor_ctrl: duty slew, 2.35 A current limit, fault latch -> PWM
 * Both motors are updated in the same tick and published together in one
 * motor_status_t (length-1 queue, motor_get_latest()).
 *
 * Signs: + = vehicle forward for duty, velocity and distance. If a side is
 * wrong, set MOTOR_<SIDE>_INVERT (motor turns the wrong way) and/or
 * MOTOR_<SIDE>_ENC_INVERT (encoder counts the wrong way). Check with the
 * test_motor direction check BEFORE using velocity mode: a reversed encoder
 * makes the PI drive full power (the MOTION fault then stops it after 1 s).
 *
 * Hardware:
 *   - R_EN / L_EN tied to +3V3: no enable GPIOs, no coast. Stop and faults
 *     = both PWM low = brake.
 *   - Encoders via CD4504: port A/B GP18/GP19, stbd A/B GP20/GP21.
 *     Counted by PIO in the encoder module (src/sensors/encoder.h).
 *   - IS: 1 kOhm || 1 uF -> ADS1115 AIN1 (port), AIN2 (stbd), +-1.024 V.
 *     The ADS shares I2C0 with the IMU: see i2c_bus.h.
 */
#ifndef MOTOR_H
#define MOTOR_H

#include <stdbool.h>
#include <stdint.h>

#include "FreeRTOS.h"
#include "motor_ctrl.h"

typedef enum {
  MOTOR_PORT = 0, /* left,  "drive P" */
  MOTOR_STBD = 1, /* right, "drive S" */
  MOTOR_COUNT
} motor_id_t;

typedef enum {
  MOTOR_MODE_DUTY = 0, /* open loop, target is duty -1..1 */
  MOTOR_MODE_VELOCITY, /* closed loop, target is m/s */
} motor_mode_t;

/* ---- Port U201 / M201 ---- */
#ifndef MOTOR_PORT_RPWM_PIN
#define MOTOR_PORT_RPWM_PIN 6 /* PWM slice 3 */
#endif
#ifndef MOTOR_PORT_LPWM_PIN
#define MOTOR_PORT_LPWM_PIN 7
#endif
#ifndef MOTOR_PORT_ADS_CH
#define MOTOR_PORT_ADS_CH 1 /* ADS_A1 */
#endif
#ifndef MOTOR_PORT_INVERT
#define MOTOR_PORT_INVERT 0
#endif
#ifndef MOTOR_PORT_ENC_INVERT
#define MOTOR_PORT_ENC_INVERT 0
#endif

/* ---- Starboard U203 / M202 ---- */
#ifndef MOTOR_STBD_RPWM_PIN
#define MOTOR_STBD_RPWM_PIN 8 /* PWM slice 4, via J206 */
#endif
#ifndef MOTOR_STBD_LPWM_PIN
#define MOTOR_STBD_LPWM_PIN 9
#endif
#ifndef MOTOR_STBD_ADS_CH
#define MOTOR_STBD_ADS_CH 2 /* ADS_A2 */
#endif
#ifndef MOTOR_STBD_INVERT
#define MOTOR_STBD_INVERT 0
#endif
#ifndef MOTOR_STBD_ENC_INVERT
#define MOTOR_STBD_ENC_INVERT 0
#endif

/* ---- Drivetrain ---- */
#define MOTOR_ENC_COUNTS_PER_REV 8400.0f /* 16 CPR x 131.25 x 4 edges */
#define MOTOR_SPROCKET_DIAM_M 0.037f
#define MOTOR_COUNTS_PER_M                                                     \
  (MOTOR_ENC_COUNTS_PER_REV /                                                  \
   (3.14159265f * MOTOR_SPROCKET_DIAM_M)) /* ~72264 */

/* ---- Timing ---- */
#define MOTOR_PWM_FREQ_HZ 24000u /* TOP 6249 at 150 MHz; BTS7960 max ~25 kHz   \
                                  */
#define MOTOR_CTRL_PERIOD_MS 20u

/* ---- Current sense (ADS1115) ---- */
#ifndef MOTOR_CURRENT_SENSE
#define MOTOR_CURRENT_SENSE 1 /* 0 = no ADS fitted: no current limit! */
#endif
#define MOTOR_SENSE_MIN_DUTY                                                   \
  0.10f /* winding estimate stops dividing by duty below this */
#define MOTOR_IS_FAULT_A                                                       \
  15.0f /* above this (or ADS saturated) = BTS7960 IS fault level */
#define MOTOR_SENSE_FAIL_TICKS                                                 \
  10u /* consecutive failed ADS reads -> SENSE fault (200 ms) */

/* Current limit can be changed at runtime (motor_set_current_limit), but
 * never above this: the supply fuses F201/F202 are 6.3 A T. */
#define MOTOR_CURRENT_LIMIT_MAX_A 5.0f

/* The limiter and the OVERCURRENT fault act on a moving average of the
 * winding current over this many ticks (5 x 20 ms = 100 ms), so commutator
 * ripple and short load spikes do not trip them. The DRIVER fault (> 15 A
 * or ADS saturated) still acts on every single reading. */
#ifndef MOTOR_CURRENT_FILTER_TICKS
#define MOTOR_CURRENT_FILTER_TICKS 5u
#endif

/* LIMIT_TIMEOUT: limiting this long without reaching the target = stall.
 * Default 2 s, motor_set_limit_timeout() 0.5 .. 10 s. */
#define MOTOR_LIMIT_TIMEOUT_DEFAULT_S 2.0f
#define MOTOR_LIMIT_TIMEOUT_MAX_S 10.0f

/* ---- Motion check (stall / encoder fault, works without current sense) ----
 * |duty| >= MIN_DUTY but velocity below MIN_MPS or the wrong sign for
 * TIMEOUT -> MOTION fault. */
#define MOTOR_MOTION_MIN_DUTY 0.35f
#define MOTOR_MOTION_MIN_MPS 0.01f
#define MOTOR_MOTION_TIMEOUT_S 1.0f

/* 1 = a fault on either motor ramps the other one down to 0 as well (a
 * single track pushing would spin the vehicle). Both stay stopped until
 * motor_clear_faults(). */
#ifndef MOTOR_FAULT_STOPS_BOTH
#define MOTOR_FAULT_STOPS_BOTH 1
#endif

typedef struct {
  motor_mode_t mode;
  motor_state_t state;
  motor_fault_t fault;
  bool limiting;      /* current limiter is holding duty below request */
  float target;       /* duty (DUTY mode) or m/s (VELOCITY mode) */
  float vel_setpoint; /* ramped velocity setpoint, m/s (VELOCITY mode) */
  float duty;         /* signed duty now applied */
  int32_t enc_count;  /* since boot, + = forward */
  float distance_m;   /* enc_count / MOTOR_COUNTS_PER_M */
  float vel_mps;      /* measured over the last tick */
  float v_is;         /* IS voltage, offset removed */
  float i_supply_a;   /* average supply current */
  float i_motor_a; /* winding current estimate = i_supply / |duty|, this tick */
  float i_motor_filt_a; /* moving average used by the limiter */
  uint32_t
      over_count; /* ticks with filtered current over the limit, since boot */
} motor_channel_status_t;

typedef struct {
  uint64_t timestamp_us; /* time_us_64() at end of the step */
  uint32_t seq;
  bool current_sense;    /* false = i_* fields not measured */
  uint32_t ads_errors;   /* failed ADS reads since boot */
  float current_limit_a; /* limit in force (winding current, filtered) */
  float limit_timeout_s; /* LIMIT_TIMEOUT time in force */
  bool motion_check;     /* MOTION fault enabled (needs encoders) */
  motor_channel_status_t
      m[MOTOR_COUNT]; /* index with MOTOR_PORT / MOTOR_STBD */
} motor_status_t;

/* Sets up PWM (both outputs low = brake), encoders, I2C0 and creates the
 * task. Call before vTaskStartScheduler(). */
bool motor_start(UBaseType_t priority);

/* Velocity mode, m/s, both sides in one update. Ramped at 0.10 / 0.12 m/s^2. */
void motor_set_velocities(float port_mps, float stbd_mps);
void motor_set_velocity(motor_id_t id, float mps);

/* Duty mode (open loop), -1..1, both sides in one update. Slewed at 1.0 / 1.2
 * per s. */
void motor_set_speeds(float port, float stbd);
void motor_set_speed(motor_id_t id, float duty);

/* Target 0 on both sides in their current mode (ramped stop, then brake). */
void motor_stop_all(void);

/* Winding-current limit for both motors, clamped to 0.5 ..
 * MOTOR_CURRENT_LIMIT_MAX_A. Default MOTOR_CURRENT_LIMIT_A (2.35 A). */
void motor_set_current_limit(float amps);

/* LIMIT_TIMEOUT time for both motors, clamped to 0.5 ..
 * MOTOR_LIMIT_TIMEOUT_MAX_S. */
void motor_set_limit_timeout(float seconds);

/* Enable/disable the MOTION fault (default on). Turn it off only for bench
 * tests without encoders in DUTY mode: velocity mode cannot work without
 * encoders, and with the check off a stall is caught only by the current
 * limit. */
void motor_set_motion_check(bool enable);

/* Clear latched faults on both motors. Targets reset to 0. */
void motor_clear_faults(void);

/* Latest status. false until the first control step has run. */
bool motor_get_latest(motor_status_t *out);

const char *motor_name(motor_id_t id);
const char *motor_mode_name(motor_mode_t mode);

#endif /* MOTOR_H */