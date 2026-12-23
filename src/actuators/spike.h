/*
 * spike.h - 12 V spike motor (25GA-370, 130 RPM) on a DRV8871, current and
 *           torque estimate from an INA219 in its 12 V feed.
 *           Schematic sheet 3 "12V spike motor and 5V servo" (U301, U302,
 * M301).
 *
 * Task name `spike`. 20 ms loop: read INA219 -> winding current -> torque,
 * stall guard, duty slew, PWM out.
 *
 * Pins (Pico 2 W):
 *   GP2  -> J304.1 -> U302 IN2   (PWM slice 1 A)
 *   GP3  -> J304.2 -> U302 IN1   (PWM slice 1 B)
 *   INA219 U301 on the shared I2C0 (GP4/GP5) via J303, high side of +12_mot
 *   after F301 (3.15 A T): measures the DRV8871 supply current.
 *
 *   GP12 <- SW801 Limit Up, GP13 <- SW802 Limit Down (sheet 8): switch to
 *   3V3, 10k pull-down (R802/R803) -> pressed = high with the NO switches
 * drawn.
 *
 * Sign: + duty = DOWN (toward Limit Down) = IN1 high, IN2 PWM. M301's leads
 * may be swapped (note on the schematic): if "d 0.3" moves the spike up,
 * set SPIKE_INVERT 1 instead of editing code.
 * A pressed limit blocks motion toward it at once (brake); moving away is
 * allowed. Both pressed = LIMITS fault (wiring).
 */
#ifndef SPIKE_H
#define SPIKE_H

#include "FreeRTOS.h"
#include <stdbool.h>
#include <stdint.h>

/* ---------------- hardware ---------------- */
#ifndef SPIKE_PIN_IN2
#define SPIKE_PIN_IN2 2
#endif
#ifndef SPIKE_PIN_IN1
#define SPIKE_PIN_IN1 3
#endif
#ifndef SPIKE_PIN_LIMIT_UP
#define SPIKE_PIN_LIMIT_UP 12
#endif
#ifndef SPIKE_PIN_LIMIT_DOWN
#define SPIKE_PIN_LIMIT_DOWN 13
#endif
#ifndef SPIKE_LIMIT_ACTIVE_HIGH
#define SPIKE_LIMIT_ACTIVE_HIGH                                                \
  0 /* 1 = NO switches (as drawn); 0 = NC switches */
#endif
#define SPIKE_LIMIT_RELEASE_TICKS                                              \
  3 /* 60 ms "not pressed" before a release counts */

/* NTC TH801 (sheet 8): 3V3 - 10k NTC - ADS_A3 - R801 10k - GND */
#define SPIKE_NTC_R25_OHM 10000.0f
#define SPIKE_NTC_BETA 3950.0f /* CHECK the thermistor's datasheet */
#define SPIKE_NTC_RFIXED_OHM 10000.0f
#define SPIKE_NTC_SUPPLY_V 3.3f /* absolute: the ADS has no ratiometric input  \
                                 */
#ifndef SPIKE_NTC_ENABLE
#define SPIKE_NTC_ENABLE 1
#endif
#define SPIKE_NTC_ADS_CHANNEL 3
#define SPIKE_NTC_PERIOD_MS 500 /* one AIN3 read per 500 ms, averaged over 4   \
                                 */

#ifndef SPIKE_INVERT
#define SPIKE_INVERT 0 /* 1 = swap forward/reverse */
#endif
#ifndef SPIKE_PWM_HZ
#define SPIKE_PWM_HZ 24000 /* same as the track motors, inaudible */
#endif

/* INA219. 0x40 is taken by the battery INA226, so the board must be
 * strapped to another address (A0 bridged = 0x41). */
#ifndef SPIKE_INA219_ADDR
#define SPIKE_INA219_ADDR 0x41
#endif
#ifndef SPIKE_SHUNT_OHM
#define SPIKE_SHUNT_OHM 0.1f /* "R100" on common INA219 boards: CHECK */
#endif
#ifndef SPIKE_CURRENT_SENSE
#define SPIKE_CURRENT_SENSE 1 /* 0 = run without the INA219 (no stall guard)   \
                               */
#endif

/* ---------------- motor (25GA-370 130 RPM datasheet, 12 V) ---------------- */
#ifndef SPIKE_STALL_CURRENT_A
#define SPIKE_STALL_CURRENT_A 1.2f
#endif
#ifndef SPIKE_STALL_TORQUE_KGCM
#define SPIKE_STALL_TORQUE_KGCM 20.0f
#endif
#ifndef SPIKE_NO_LOAD_CURRENT_A
#define SPIKE_NO_LOAD_CURRENT_A                                                \
  0.08f /* PLACEHOLDER: measure with test_spike 'n' */
#endif

/* ---------------- control ---------------- */
#define SPIKE_PERIOD_MS 20
#define SPIKE_FILTER_TICKS 5 /* 100 ms moving average of winding current */
#define SPIKE_MIN_MEASURE_DUTY                                                 \
  0.10f                       /* below: I = I_sup/duty too noisy -> invalid */
#define SPIKE_SLEW_PER_S 2.0f /* duty change per second (0 -> 100 % in 0.5 s)  \
                               */
#define SPIKE_CURRENT_LIMIT_A 1.10f /* default stall guard (winding current)   \
                                     */
#define SPIKE_CURRENT_LIMIT_MIN_A 0.20f
#define SPIKE_CURRENT_LIMIT_MAX_A 3.00f /* INA219 full scale 3.2 A at 0.1 ohm  \
                                         */
#define SPIKE_STALL_TIME_MS 500 /* leaky time over the limit -> STALL fault */

/* ---------------- faults (latched, bit mask) ---------------- */
#define SPIKE_FAULT_STALL 0x01u /* filtered current over the limit for 500 ms  \
                                 */
#define SPIKE_FAULT_SENSE 0x02u /* 10 failed INA219 reads in a row */
#define SPIKE_FAULT_SATURATED                                                  \
  0x04u                          /* INA219 shunt or bus reading at full scale */
#define SPIKE_FAULT_LIMITS 0x08u /* both limit switches pressed at once */

typedef struct {
  bool sensor_ok;
  bool zeroing;        /* offset measurement in progress (motor held at 0) */
  float ntc_v;         /* last AIN3 voltage */
  float temp_c;        /* NTC, 2 s average; NAN = open/shorted/not read yet */
  uint32_t ntc_errors; /* failed AIN3 reads (lock or I2C) */
  bool limit_up;       /* debounced: pressed */
  bool limit_down;
  bool blocked;         /* the target points into a pressed limit */
  float duty_target;    /* -1..1 as commanded */
  float duty;           /* -1..1 as applied (after slew), + = forward */
  float bus_v;          /* supply voltage at the INA219 */
  float i_sup_a;        /* driver supply current, offset removed */
  bool i_valid;         /* winding current valid: |duty| >= min, steady duty */
  float i_motor_a;      /* winding current = i_sup / |duty| (this tick) */
  float i_motor_filt_a; /* 100 ms average; 0 until the filter is full */
  float torque_kgcm;    /* from i_motor_filt_a, signed like duty */
  float torque_nm;
  float offset_a; /* zero-current reading (DRV8871 quiescent + INA offset) */
  float no_load_a;
  float current_limit_a;
  uint8_t faults; /* SPIKE_FAULT_* */
  uint16_t
      over_count; /* stall counter (trips at SPIKE_STALL_TIME_MS / period) */
  uint32_t i2c_errors;
  uint32_t lock_timeouts;
  uint32_t saturated;
  uint32_t seq;
} spike_status_t;

bool spike_start(UBaseType_t prio); /* call before the scheduler */
void spike_set_duty(float duty);    /* -1..1, slewed; ignored while faulted */
void spike_stop(void);              /* ramp to 0, then brake (default) */
void spike_coast(void); /* ramp to 0, then coast (both inputs low) */
void spike_set_current_limit(float amps); /* clamped to MIN..MAX */
void spike_set_no_load_current(float amps);
void spike_zero_current(void); /* re-measure offset: stops ~0.3 s */
void spike_clear_faults(void); /* also sets the target to 0 */
void spike_get_latest(spike_status_t *out);

#endif
