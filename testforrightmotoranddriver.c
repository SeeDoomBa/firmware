#include <stdio.h>
#include <stdbool.h>

/* =========================================================================
 * HARDWARE & CURRENT-SENSE PARAMETERS
 * =========================================================================
 * I set my nominal current to 2.00 A for testing one 12 V DC geared motor
 * (131:1 gear ratio, 83 RPM), and capped the hard limit at 2.35 A so the
 * motor never drains more than my ceiling during startup or load changes.
 */
#define NOMINAL_CURRENT_A   2.00f
#define MAX_CURRENT_A       2.35f

/* I am using a 1000-ohm sense resistor (R_IS) on the BTS7960 IS pin */
#define R_SENSE_OHMS        1000.0f

/* I used my measured current-sense ratio k_ILIS = I_L / I_IS from my lab
 * trendline fit (~9009.692, close to the 8500 typical datasheet value) */
#define K_ILIS_MEASURED     8645.766f

/* =========================================================================
 * MOTION PROFILE & RAMP PARAMETERS
 * =========================================================================
 * I defined an 8-bit PWM range (0.0 to 255.0). I will adjust TARGET_SPEED_PWM
 * once I figure out the exact cruise speed I want during testing.
 */
#define PWM_MAX             255.0f
#define TARGET_SPEED_PWM    180.0f

/* I chose small step sizes so the motor accelerates and decelerates slowly
 * instead of jumping suddenly in PWM duty cycle */
#define ACCEL_STEP_PWM      2.5f
#define DECEL_STEP_PWM      3.0f

/* This is how much I reduce PWM per loop tick when current exceeds 2.35 A */
#define CURRENT_BACKOFF_PWM 4.0f

/* I created a state machine to track each phase of my motor test run */
typedef enum {
    STATE_ACCEL = 0,          /* I am ramping PWM up slowly toward target speed */
    STATE_CRUISE,             /* I am holding steady at my target PWM speed */
    STATE_DECEL,              /* I am ramping PWM down slowly to 0 before stopping */
    STATE_STOPPED,            /* I commanded 0 PWM so the motor is stopped */
    STATE_FAULT_OVERCURRENT   /* I latched a safety stop because overcurrent lasted too long */
} MotorState;

/* I use this helper to convert the filtered IS pin voltage V_IS (in Volts)
 * back into motor current (A): I_L = (V_IS * k_ILIS) / R_IS */
static float voltage_to_current_amps(float v_is) {
    return (v_is * K_ILIS_MEASURED) / R_SENSE_OHMS;
}

/* I wrote this function to simulate motor current (A) so I can test my logic
 * in VS Code before connecting real hardware.
 * I will replace this with an actual ADC reading on my microcontroller later. */
static float read_simulated_current_amps(float pwm_duty, int tick, bool simulate_stall) {
    /* I normalize PWM to 0.0..1.0 to scale my baseline running current */
    float norm_speed = pwm_duty / PWM_MAX;

    /* I estimate current rising from ~0.35 A at low speed up to my 2.00 A nominal value */
    float current = 0.35f + (NOMINAL_CURRENT_A - 0.35f) * norm_speed;

    /* I add a small extra draw (+0.25 A) while I am accelerating up to cruise speed */
    if (pwm_duty > 0.0f && pwm_duty < TARGET_SPEED_PWM) {
        current += 0.25f;
    }

    /* I inject a fake 3.10 A overload between ticks 25 and 35 to verify that
     * my code pulls PWM back and enforces my 2.35 A limit */
    if (simulate_stall && tick >= 25 && tick <= 35) {
        current = 3.10f;
    }

    return current;
}

/* I will use this function to send the PWM duty cycle and direction to my
 * BTS7960 driver (driving RPWM or LPWM with the enable pins active). */
static void apply_motor_pwm(float pwm_duty, int direction) {
    /* I cast these to void to suppress unused-parameter warnings during PC testing */
    (void)pwm_duty;
    (void)direction;
}

int main(void) {
    MotorState state = STATE_ACCEL; /* I start the run in the acceleration state */
    float current_pwm = 0.0f;       /* I start from a standstill (0% duty cycle) */
    int direction = 1;              /* I set +1 for forward (-1 will be reverse) */
    int total_ticks = 90;           /* I run 90 simulation steps in my test loop */
    int decel_start_tick = 55;      /* I start slowing down at tick 55 */
    int overcurrent_ticks = 0;      /* I count how many consecutive ticks stay above 2.35 A */

    /* I print a table header to the VS Code terminal so I can read the output clearly */
    printf("Tick | State      | PWM   | I_motor (A) | V_IS (V)\n");
    printf("-----+------------+-------+-------------+---------\n");

    for (int tick = 0; tick < total_ticks; tick++) {
        /* I read the current (simulated for now; later I will read my ADC pin) */
        float measured_i = read_simulated_current_amps(current_pwm, tick, true);

        /* I calculate the expected IS pin voltage so I can log and verify it */
        float v_is = (measured_i * R_SENSE_OHMS) / K_ILIS_MEASURED;

        /* Priority 1: I enforce my 2.35 A ceiling before doing normal speed ramping */
        if (measured_i > MAX_CURRENT_A) {
            overcurrent_ticks++;

            /* I back off PWM gradually to bring the current down below 2.35 A */
            current_pwm -= CURRENT_BACKOFF_PWM;
            if (current_pwm < 0.0f) {
                current_pwm = 0.0f;
            }

            /* If current stays above 2.35 A for 8 ticks in a row, I cut PWM completely
             * and latch an overcurrent fault (I can delete this block if I prefer
             * continuous throttling without shutting down) */
            if (overcurrent_ticks >= 8) {
                state = STATE_FAULT_OVERCURRENT;
                current_pwm = 0.0f;
            }
        } else {
            /* I decrement my overcurrent counter whenever the current is back in a safe range */
            if (overcurrent_ticks > 0) {
                overcurrent_ticks--;
            }

            /* Priority 2: I execute my normal acceleration -> cruise -> deceleration profile */
            if (state != STATE_FAULT_OVERCURRENT) {
                /* I pick the next state based on elapsed time and my current PWM level */
                if (tick >= decel_start_tick) {
                    state = (current_pwm > 0.0f) ? STATE_DECEL : STATE_STOPPED;
                } else if (current_pwm < TARGET_SPEED_PWM) {
                    state = STATE_ACCEL;
                } else {
                    state = STATE_CRUISE;
                }

                /* I update PWM smoothly depending on which state I am in */
                if (state == STATE_ACCEL) {
                    current_pwm += ACCEL_STEP_PWM;
                    if (current_pwm > TARGET_SPEED_PWM) {
                        current_pwm = TARGET_SPEED_PWM; /* I clamp PWM at my target cruise speed */
                    }
                } else if (state == STATE_DECEL) {
                    current_pwm -= DECEL_STEP_PWM;
                    if (current_pwm <= 0.0f) {
                        current_pwm = 0.0f;      /* I clamp PWM at 0 */
                        state = STATE_STOPPED;   /* I mark the motor as stopped */
                    }
                }
                /* When I am in STATE_CRUISE or STATE_STOPPED, I leave current_pwm unchanged */
            }
        }

        /* I make sure PWM never exceeds the hardware maximum */
        if (current_pwm > PWM_MAX) {
            current_pwm = PWM_MAX;
        }

        /* I send my updated PWM command to the motor driver */
        apply_motor_pwm(current_pwm, direction);

        /* I convert my state enum into readable text for the terminal printout */
        const char *state_name = "UNKNOWN";
        switch (state) {
            case STATE_ACCEL:               state_name = "ACCEL";       break;
            case STATE_CRUISE:              state_name = "CRUISE";      break;
            case STATE_DECEL:               state_name = "DECEL";       break;
            case STATE_STOPPED:             state_name = "STOPPED";     break;
            case STATE_FAULT_OVERCURRENT: state_name = "OVERCUR_FLT"; break;
        }

        /* I print the tick number, state, PWM, converted current, and IS voltage */
        printf("%4d | %-10s | %5.1f | %11.2f | %7.3f\n",
               tick, state_name, current_pwm, voltage_to_current_amps(v_is), v_is);

        /* I break out of the loop early if I triggered an overcurrent fault */
        if (state == STATE_FAULT_OVERCURRENT) {
            break;
        }
    }

    /* I make sure the motor is safely stopped before my program exits */
    apply_motor_pwm(0.0f, direction);
    return 0;
}