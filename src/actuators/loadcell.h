/*
 * loadcell.h - seed hopper load cell + dispenser servo, task `loadcell`.
 *
 * Hardware (schematic sheet 6 + servo on sheet 3):
 *   load cell (one, at U602 / J601) -> INA125P U604 (gain 4 + 60k/150 = 404)
 *   -> R602 16k / C601 1 uF (10 Hz) -> ADS_A0 = ADS1115 U401 AIN0 (0x48, I2C0,
 *   shared with motor AIN1/AIN2 and spike NTC AIN3).
 *   Dispenser servo M302 on GP10.
 *
 * Every 20 ms (50 Hz): one ADS read of AIN0 (~2 ms, under the ADS device
 * mutex), volts -> grams -> 0.5 s window -> still/not still -> dispense
 * state machine -> servo.
 *
 * Counting: before each servo stroke the hopper is weighed (still reading),
 * after the stroke it is weighed again; the loss / seed mass, rounded, is
 * the number of seeds that left. Strokes repeat until the target is reached.
 * The robot must be standing still (it is at seed stops).
 *
 * Start order: loadcell_start() before vTaskStartScheduler() (calls
 * i2c_bus0_init() and ads1115_init(), both idempotent).
 */
#ifndef LOADCELL_H
#define LOADCELL_H

#include <stdbool.h>
#include <stdint.h>

#include "FreeRTOS.h"
#include "loadcell_calc.h"

#define LOADCELL_ADS_CH        0u       /* AIN0 = ADS_A0 */
#define LOADCELL_SERVO_GPIO    10u      /* pico_GP10_PWM */
#define LOADCELL_PERIOD_MS     20u      /* 50 Hz */
#define LOADCELL_WINDOW        25u      /* 0.5 s still-window */

/* Servo pulse widths for the dispenser. PLACEHOLDERS: set with test_loadcell
 * `p <us>` until the disc lines up, then put them here. */
#define LOADCELL_SERVO_LOAD_US 1000u    /* pocket under the hopper (fill) */
#define LOADCELL_SERVO_DROP_US 2000u    /* pocket over the drop hole (release) */
/* 1: no servo pulses while weighing (a holding servo buzzes and shakes the
 * cell). 0: keep holding LOAD. */
#define LOADCELL_SERVO_RELAX   1

/* +1: hopper sits on the cell (seeds leaving = weight going down).
 * -1: seeds fall into a cup on the cell. */
#define LOADCELL_SIGN          1.0f

#define LOADCELL_ERR_FAULT     10u      /* ADS failures in a row -> sensor fault */

typedef struct {
    uint32_t seq;            /* samples taken */
    uint32_t t_ms;
    int16_t  raw;            /* ADS counts */
    float    volts;          /* INA125 output */
    float    grams;          /* net weight (after tare) */
    float    mean_g;         /* window mean */
    float    sd_g;           /* window sd */
    bool     stable;
    bool     in_range;       /* LOADCELL_V_MIN <= volts <= top, not saturated */
    bool     sensor_fault;   /* LOADCELL_ERR_FAULT failed reads in a row */
    uint32_t ads_errors;
    float    tare_g;
    float    zero_v;
    float    g_per_v;

    /* dispenser */
    lc_disp_state_t state;
    lc_result_t result;      /* of the job running / last job */
    uint32_t jobs_done;      /* +1 each time a job ends */
    uint16_t target;
    uint16_t counted;
    uint16_t strokes;
    uint16_t ambiguous;      /* strokes whose count was a guess */
    float    seed_g;         /* seed mass in use (learnt) */
    float    last_delta_g;
    int      last_n;
    float    last_resid;
    uint16_t servo_us;       /* 0 = relaxed */
} loadcell_status_t;

/* One weighed stroke (for logging / MATLAB). */
typedef struct {
    uint32_t job;
    uint16_t stroke;
    float    w0_g, w1_g, delta_g, resid, seed_g;
    int      n;
    uint16_t counted, target;
} loadcell_stroke_t;

bool loadcell_start(UBaseType_t priority);

/* Dispense n seeds. false if a job is running or n == 0. Watch
 * status.jobs_done change, then status.result. */
bool loadcell_dispense(uint16_t n);
/* Test: run exactly n strokes, weigh and count each (result STROKES_DONE). */
bool loadcell_run_strokes(uint16_t n);
void loadcell_abort(void);

/* Zero the net weight (waits up to 3 s for a still reading). */
void loadcell_tare(void);
/* New calibration (RAM only). Also clears the tare: zero_v is the new zero. */
void loadcell_set_cal(float zero_v, float g_per_v);
void loadcell_set_seed_mass(float g);
void loadcell_set_stable(float sd_max_g, float drift_max_g);
void loadcell_set_servo(uint16_t load_us, uint16_t drop_us);
/* Manual servo pulse (0 = relax). Ignored while a job runs. */
void loadcell_servo_manual(uint16_t us);

void loadcell_get_latest(loadcell_status_t *out);
/* Next weighed stroke, false if none within wait. Optional; the queue holds
 * 8 and drops new ones when full. */
bool loadcell_get_stroke(loadcell_stroke_t *out, TickType_t wait);

#endif /* LOADCELL_H */
