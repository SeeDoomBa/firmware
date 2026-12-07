/*
 * motor.h - two BTS7960 DC motor drivers, port and starboard
 * (schematic sheet 2 "12V drivetrain motors", U201 / U203).
 *
 * Task `motor` runs every MOTOR_CTRL_PERIOD_MS and steps one motor_ctrl per
 * motor (ramp, reversal through 0, fault latch), then writes the PWM pins.
 * Both motors are updated in the same tick and published together in one
 * motor_status_t (length-1 queue, motor_get_latest()).
 *
 * Commands (any task): motor_set_speeds(), motor_set_speed(), motor_stop_all(),
 * motor_clear_faults().
 *
 * Duty is signed -1..1, + = vehicle forward. If a motor turns the wrong way,
 * set MOTOR_<SIDE>_INVERT to 1 instead of rewiring.
 *
 * Hardware notes:
 *   - R_EN and L_EN are tied to +3V3 on the board, so there are no enable
 *     GPIOs: the bridge is always active. Duty 0 / fault = both PWM low =
 *     both low-side FETs on = brake. Coasting is not possible.
 *   - R_IS + L_IS go through 1 kOhm || 1 uF to the external ADS ADC
 *     (port ADS_A1, stbd ADS_A2). Reading it is not written yet:
 *     MOTOR_CURRENT_SENSE is 0, so the current limit and current faults are
 *     OFF. Do not leave a motor stalled.
 *   - Encoders (through the CD4504 level shifter): port A/B GP18/GP19,
 *     stbd A/B GP20/GP21. Not used by this driver yet.
 */
#ifndef MOTOR_H
#define MOTOR_H

#include <stdbool.h>
#include <stdint.h>

#include "FreeRTOS.h"
#include "motor_ctrl.h"

typedef enum { MOTOR_PORT = 0, MOTOR_STBD = 1, MOTOR_COUNT } motor_id_t;

/* Port U201: PWM slice 3 */
#ifndef MOTOR_PORT_RPWM_PIN
#define MOTOR_PORT_RPWM_PIN 6
#endif
#ifndef MOTOR_PORT_LPWM_PIN
#define MOTOR_PORT_LPWM_PIN 7
#endif
#ifndef MOTOR_PORT_INVERT
#define MOTOR_PORT_INVERT 0
#endif

/* Starboard U203: PWM slice 4 (via J206 pins 3/4) */
#ifndef MOTOR_STBD_RPWM_PIN
#define MOTOR_STBD_RPWM_PIN 8
#endif
#ifndef MOTOR_STBD_LPWM_PIN
#define MOTOR_STBD_LPWM_PIN 9
#endif
#ifndef MOTOR_STBD_INVERT
#define MOTOR_STBD_INVERT 0
#endif

/* 0 = current sense disabled (ADS read not written yet).
 * 1 = enable once motor.c reads the ADS. */
#ifndef MOTOR_CURRENT_SENSE
#define MOTOR_CURRENT_SENSE 0
#endif

/* 1 = a fault on either motor ramps the other one down to 0 as well, so a
 * single motor never keeps pushing (vehicle would spin). Both stay stopped
 * until motor_clear_faults(). */
#ifndef MOTOR_FAULT_STOPS_BOTH
#define MOTOR_FAULT_STOPS_BOTH 1
#endif

#define MOTOR_PWM_FREQ_HZ 20000u /* BTS7960 max ~25 kHz */
#define MOTOR_CTRL_PERIOD_MS 10u

#if MOTOR_CURRENT_SENSE
/* Below this |duty| the winding-current estimate stops dividing by duty. */
#define MOTOR_SENSE_MIN_DUTY 0.10f
/* BTS7960 drives IS to I_IS(lim) (2.5 mA min) on overtemp/overcurrent:
 * >= 2.5 V across 1 kOhm = ~21 A equivalent. Above this = driver fault. */
#define MOTOR_IS_FAULT_A 15.0f
#endif

typedef struct {
  motor_state_t state;
  motor_fault_t fault;
  bool limiting;     /* current limiter active (never with sense off) */
  float target_duty; /* signed, + = vehicle forward */
  float duty;        /* signed duty now applied */
  float v_is;        /* IS voltage (0 with sense off) */
  float i_supply_a;  /* average supply current (0 with sense off) */
  float i_motor_a;   /* winding current estimate (0 with sense off) */
} motor_channel_status_t;

typedef struct {
  uint64_t timestamp_us; /* time_us_64() at end of the step */
  uint32_t seq;
  bool current_sense; /* false = i_* fields are not measured */
  motor_channel_status_t
      m[MOTOR_COUNT]; /* index with MOTOR_PORT / MOTOR_STBD */
} motor_status_t;

/* Sets up PWM (both outputs low = brake) and creates the task. */
bool motor_start(UBaseType_t priority);

/* Both targets in one atomic update (use this for driving). Ramped. */
void motor_set_speeds(float port, float stbd);

/* One motor only. */
void motor_set_speed(motor_id_t id, float duty);

/* Ramp both to 0 (brake once at 0). */
void motor_stop_all(void);

/* Clear latched faults on both motors. Targets reset to 0. */
void motor_clear_faults(void);

/* Latest status. false until the first control step has run. */
bool motor_get_latest(motor_status_t *out);

const char *motor_name(motor_id_t id);

#endif /* MOTOR_H */