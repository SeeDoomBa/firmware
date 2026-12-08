#include "hardware/gpio.h" /* Low-level GPIO and interrupt (IRQ) helpers */
#include "hardware/i2c.h"  /* Pico hardware I2C controller functions */
#include "hardware/pwm.h"  /* Pico hardware PWM slice and channel control */
#include "pico/stdlib.h" /* Core Pico SDK functions: GPIO, sleep, timekeeping, USB stdio */
#include <stdbool.h> /* Boolean type (true / false) */
#include <stdint.h>  /* Fixed-width integer types (int32_t, uint16_t, etc.) */
#include <stdio.h>   /* Standard I/O for printf() over USB serial */

#define PI                                                                     \
  3.14159265f /* Pi constant used to calculate sprocket circumference */

/* =========================================================================
 * HARDWARE PIN MAPPING (RIGHT MOTOR CHANNEL: "drive S" ON SCHEMATICS)
 * =========================================================================
 * On the BTS7960 driver (U203), R_EN and L_EN are tied straight to +3V3 on
 * the schematic, so the driver is always enabled when +3.3 V is present.
 * We only need to drive RPWM (forward) or LPWM (reverse) with PWM signals.
 */
#define RIGHT_RPWM_PIN 8 /* GPIO 8 drives U203 RPWM (forward PWM) */
#define RIGHT_LPWM_PIN 9 /* GPIO 9 drives U203 LPWM (reverse PWM) */
#define RIGHT_ENC_A_PIN                                                        \
  20 /* GPIO 20 reads level-shifted encoder channel A (M202) */
#define RIGHT_ENC_B_PIN                                                        \
  21 /* GPIO 21 reads level-shifted encoder channel B (M202) */

/* External ADS1115 ADC (U401) communicates over I2C0 on GP4 (SDA) and GP5
 * (SCL). ADDR is tied to GND_PCB, setting its 7-bit I2C address to 0x48. Right
 * motor current sense (R_IS / L_IS) connects to ADS_A2 -> ADS1115 AIN2. */
#define ADS_I2C_PORT i2c0
#define ADS_SDA_PIN 4
#define ADS_SCL_PIN 5
#define ADS_I2C_ADDR 0x48
#define ADS_CHANNEL_RIGHT_IS 2 /* Single-ended channel AIN2 */

/* =========================================================================
 * CURRENT PROTECTION & CALIBRATION CONSTANTS
 * ========================================================================= */
#define MAX_CURRENT_A 2.35f /* Hard current ceiling (A) for testing one motor  \
                             */
#define R_SENSE_OHMS                                                           \
  1000.0f /* Current-sense resistor R204 = 1 kOhm to ground */
#define K_ILIS_MEASURED                                                        \
  8645.766f /* Measured current-sense ratio I_L / I_IS from lab data */
#define ADS_PGA_FSR_V                                                          \
  1.024f /* ADS1115 programmable gain full-scale range (+/-1.024 V) */

/* =========================================================================
 * TRACK & ENCODER MOTION PARAMETERS (1.0 METER IN 5.0 SECONDS)
 * ========================================================================= */
#define TARGET_DISTANCE_M 1.0f /* Target travel distance in meters */
#define TARGET_TIME_S                                                          \
  5.0f /* Target time window in seconds (gives 0.20 m/s cruise speed) */
#define SPROCKET_DIAMETER_M                                                    \
  0.037f /* 37 mm drive sprocket diameter converted to meters */
#define ENCODER_COUNTS_PER_REV                                                 \
  8400.0f /* 16 CPR * 131.25 gear ratio * 4x quadrature edge decoding */

/* Control loop timing and PWM carrier frequency */
#define LOOP_DT_S 0.020f /* Each control iteration runs every 20 ms (50 Hz) */
#define PWM_WRAP                                                               \
  6249 /* Counter top value: 150 MHz sysclk / (6249 + 1) = 24 kHz PWM */

/* Acceleration and deceleration limits (in meters per second squared) */
#define ACCEL_RATE_MPS2                                                        \
  0.10f /* Ramps speed up by 0.10 m/s every second (smooth start) */
#define DECEL_RATE_MPS2                                                        \
  0.12f /* Ramps speed down by 0.12 m/s every second (smooth stop) */

/* Proportional-Integral (PI) velocity controller gains */
#define KP_GAIN                                                                \
  18000.0f /* Proportional gain: reacts immediately to speed error */
#define KI_GAIN                                                                \
  22000.0f /* Integral gain: removes steady-state speed error over time */

/* Shared variables modified inside the encoder interrupt handler (IRQ).
 * 'volatile' tells the compiler not to cache them in registers across loop
 * reads. */
static volatile int32_t g_encoder_counts = 0;
static volatile uint8_t g_prev_enc_state = 0;

/* 4x quadrature state transition table:
 * Index = (previous_2bit_AB << 2) | current_2bit_AB (0..15).
 * Returns +1 for forward step, -1 for reverse step, or 0 for no move / invalid
 * skip. */
static const int8_t QEM_TABLE[16] = {0,  -1, 1, 0, 1, 0, 0,  -1,
                                     -1, 0,  0, 1, 0, 1, -1, 0};

/* Interrupt callback triggered whenever ENC_A or ENC_B rises or falls.
 * Updates total quadrature count so we know exact distance and speed. */
static void encoder_irq_handler(uint gpio, uint32_t events) {
  (void)gpio;   /* Unused parameter; we read both pins directly */
  (void)events; /* Unused parameter; we check both pin states together */

  uint8_t a = gpio_get(RIGHT_ENC_A_PIN)
                  ? 1
                  : 0; /* Read current state of channel A (0 or 1) */
  uint8_t b = gpio_get(RIGHT_ENC_B_PIN)
                  ? 1
                  : 0; /* Read current state of channel B (0 or 1) */
  uint8_t curr_state =
      (a << 1) | b; /* Combine A and B into a 2-bit value (0..3) */
  uint8_t idx =
      (g_prev_enc_state << 2) | curr_state; /* Form 4-bit lookup index */

  g_encoder_counts += QEM_TABLE[idx]; /* Add +1, -1, or 0 to total count */
  g_prev_enc_state = curr_state;      /* Save current state for the next edge */
}

/* Configures GP8 (RPWM) and GP9 (LPWM) as 24 kHz hardware PWM outputs,
 * starting both at 0 duty cycle so the motor is stopped initially. */
static void init_motor_pwm(void) {
  gpio_set_function(RIGHT_RPWM_PIN,
                    GPIO_FUNC_PWM); /* Route GP8 to PWM hardware */
  gpio_set_function(RIGHT_LPWM_PIN,
                    GPIO_FUNC_PWM); /* Route GP9 to PWM hardware */

  uint slice_r =
      pwm_gpio_to_slice_num(RIGHT_RPWM_PIN); /* Find PWM slice for GP8 */
  uint slice_l =
      pwm_gpio_to_slice_num(RIGHT_LPWM_PIN); /* Find PWM slice for GP9 */

  pwm_config cfg =
      pwm_get_default_config();      /* Load default PWM configuration struct */
  pwm_config_set_clkdiv(&cfg, 1.0f); /* No clock divider: full clock speed */
  pwm_config_set_wrap(
      &cfg, PWM_WRAP); /* Set counter wrap value for 24 kHz frequency */

  pwm_init(slice_r, &cfg, true); /* Initialize and start forward PWM slice */
  if (slice_l !=
      slice_r) { /* Avoid re-initializing if GP8 & GP9 share a slice */
    pwm_init(slice_l, &cfg, true);
  }

  pwm_set_gpio_level(RIGHT_RPWM_PIN, 0); /* Start with 0% forward PWM */
  pwm_set_gpio_level(RIGHT_LPWM_PIN, 0); /* Start with 0% reverse PWM */
}

/* Applies a signed PWM command (-PWM_WRAP .. +PWM_WRAP) to the BTS7960.
 * Positive values drive RPWM (forward); negative values drive LPWM (reverse).
 * Only one direction pin is active at a time so we never short the H-bridge. */
static void set_motor_pwm(int32_t pwm_cmd) {
  if (pwm_cmd > PWM_WRAP)
    pwm_cmd = PWM_WRAP; /* Clamp upper PWM limit */
  if (pwm_cmd < -PWM_WRAP)
    pwm_cmd = -PWM_WRAP; /* Clamp lower PWM limit */

  if (pwm_cmd >= 0) {
    pwm_set_gpio_level(RIGHT_RPWM_PIN,
                       (uint16_t)pwm_cmd); /* Set forward duty cycle */
    pwm_set_gpio_level(RIGHT_LPWM_PIN, 0); /* Force reverse PWM off */
  } else {
    pwm_set_gpio_level(RIGHT_RPWM_PIN, 0); /* Force forward PWM off */
    pwm_set_gpio_level(RIGHT_LPWM_PIN,
                       (uint16_t)(-pwm_cmd)); /* Set reverse duty cycle */
  }
}

/* Initializes I2C0 at 400 kHz on GP4 (SDA) and GP5 (SCL) to talk to the
 * ADS1115. Enables internal Pico pull-ups since external resistors R401/R402
 * are DNP. */
static void init_ads1115(void) {
  i2c_init(ADS_I2C_PORT, 400 * 1000); /* Initialize I2C0 at 400 kHz fast mode */
  gpio_set_function(ADS_SDA_PIN, GPIO_FUNC_I2C); /* Assign GP4 to I2C SDA */
  gpio_set_function(ADS_SCL_PIN, GPIO_FUNC_I2C); /* Assign GP5 to I2C SCL */
  gpio_pull_up(ADS_SDA_PIN); /* Enable pull-up on SDA line */
  gpio_pull_up(ADS_SCL_PIN); /* Enable pull-up on SCL line */
}

/* Triggers a single-shot ADC conversion on the selected ADS1115 channel (0..3)
 * with +/-1.024 V range at 860 samples/sec, then returns the measured voltage.
 */
static float read_ads1115_volts(uint8_t channel) {
  /* Build 16-bit ADS1115 Config register (address 0x01):
   * - Bit 15 (0x8000): OS = 1 -> start a single conversion now
   * - Bits 14:12: MUX = 0x4 + channel -> single-ended AINx vs GND
   * - Bits 11:9 (0x0600): PGA = 011 -> +/-1.024 V full-scale range
   * - Bit 8 (0x0100): MODE = 1 -> single-shot power-saving mode
   * - Bits 7:5 (0x00E0): DR = 111 -> 860 SPS data rate
   * - Bits 1:0 (0x0003): COMP_QUE = 11 -> disable comparator alert pin */
  uint16_t mux_bits = (uint16_t)(0x4 + (channel & 0x03)) << 12;
  uint16_t config = 0x8000 | mux_bits | 0x0600 | 0x0100 | 0x00E0 | 0x0003;

  uint8_t write_buf[3] = {
      0x01,                    /* Point to Config register */
      (uint8_t)(config >> 8),  /* Config MSB (high byte) */
      (uint8_t)(config & 0xFF) /* Config LSB (low byte) */
  };
  i2c_write_blocking(ADS_I2C_PORT, ADS_I2C_ADDR, write_buf, 3, false);

  /* Wait 1.5 ms (> 1/860 s = ~1.16 ms) so the conversion completes */
  sleep_us(1500);

  uint8_t reg_conv = 0x00; /* Conversion result register address is 0x00 */
  uint8_t read_buf[2] = {0, 0};
  i2c_write_blocking(ADS_I2C_PORT, ADS_I2C_ADDR, &reg_conv, 1,
                     true); /* Select conv reg, keep bus */
  i2c_read_blocking(ADS_I2C_PORT, ADS_I2C_ADDR, read_buf, 2,
                    false); /* Read 16-bit result */

  /* Combine big-endian bytes into signed 16-bit count (-32768 .. +32767) */
  int16_t raw = (int16_t)((read_buf[0] << 8) | read_buf[1]);
  return ((float)raw / 32768.0f) *
         ADS_PGA_FSR_V; /* Convert raw count to Volts */
}

/* Converts the filtered IS pin voltage on ADS_A2 into motor current in Amps:
 * V_IS = (I_L * R_IS) / k_ILIS  =>  I_L = (V_IS * k_ILIS) / R_IS */
static float read_motor_current_amps(void) {
  float v_is = read_ads1115_volts(ADS_CHANNEL_RIGHT_IS);
  if (v_is < 0.0f)
    v_is = 0.0f; /* Clamp tiny negative noise floor to 0 V */
  return (v_is * K_ILIS_MEASURED) / R_SENSE_OHMS;
}

int main(void) {
  stdio_init_all(); /* Initialize USB CDC serial output so we can print
                       telemetry */
  sleep_ms(
      2000); /* Pause 2 s so the host PC / VS Code serial monitor can connect */

  init_motor_pwm(); /* Set up GP8/GP9 PWM outputs */
  init_ads1115();   /* Set up I2C0 and ADS1115 current sensing */

  /* Configure encoder pins GP20 and GP21 as digital inputs */
  gpio_init(RIGHT_ENC_A_PIN);
  gpio_init(RIGHT_ENC_B_PIN);
  gpio_set_dir(RIGHT_ENC_A_PIN, GPIO_IN);
  gpio_set_dir(RIGHT_ENC_B_PIN, GPIO_IN);

  /* Capture initial A/B pin states before enabling interrupts */
  uint8_t a0 = gpio_get(RIGHT_ENC_A_PIN) ? 1 : 0;
  uint8_t b0 = gpio_get(RIGHT_ENC_B_PIN) ? 1 : 0;
  g_prev_enc_state = (a0 << 1) | b0;

  /* Attach interrupt handler to both rising and falling edges of A and B */
  gpio_set_irq_enabled_with_callback(RIGHT_ENC_A_PIN,
                                     GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL,
                                     true, &encoder_irq_handler);
  gpio_set_irq_enabled(RIGHT_ENC_B_PIN, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL,
                       true);

  /* Precompute physical distance and speed conversion factors */
  const float circumference_m =
      PI * SPROCKET_DIAMETER_M; /* Sprocket perimeter (m) */
  const float counts_per_meter =
      ENCODER_COUNTS_PER_REV / circumference_m; /* Encoder ticks per 1 m */
  const float cruise_vel_mps =
      TARGET_DISTANCE_M / TARGET_TIME_S; /* 1.0 m / 5.0 s = 0.20 m/s */

  /* Controller state variables */
  float vel_setpoint_mps =
      0.0f; /* Smoothed target speed (m/s) sent to the PI controller */
  float integral_err =
      0.0f; /* Accumulated speed error for the PI integral term */
  float current_limit_scale =
      1.0f; /* Multiplier (0.0..1.0) that throttles PWM if current > 2.35 A */
  int32_t prev_counts = 0; /* Encoder count from the previous 20 ms loop tick */
  int overcurrent_ticks =
      0; /* Counts consecutive loops where current exceeds 2.35 A */
  bool fault_latched =
      false; /* Becomes true if overcurrent persists across multiple ticks */

  printf(
      "Starting Right Motor Test: 1.0 m in 5.0 s (0.20 m/s), Limit: 2.35 A\n");

  while (true) {
    absolute_time_t loop_start =
        get_absolute_time(); /* Timestamp start of 20 ms tick */

    /* 1. Measure traveled distance (m), remaining distance (m), and actual
     * speed (m/s) */
    int32_t curr_counts = g_encoder_counts;
    int32_t delta_counts = curr_counts - prev_counts;
    prev_counts = curr_counts;

    float distance_m = (float)curr_counts / counts_per_meter;
    float remaining_m = TARGET_DISTANCE_M - distance_m;
    float measured_vel_mps =
        ((float)delta_counts / counts_per_meter) / LOOP_DT_S;

    /* 2. Read real-time motor current from ADS1115 channel AIN2 */
    float measured_i = read_motor_current_amps();

    /* 3. Enforce the 2.35 A maximum current ceiling */
    if (measured_i > MAX_CURRENT_A) {
      overcurrent_ticks++;
      current_limit_scale -=
          0.08f; /* Reduce allowed PWM scale quickly to drop current */
      if (current_limit_scale < 0.0f)
        current_limit_scale = 0.0f;

      if (overcurrent_ticks >=
          10) { /* Latch safety fault after 10 consecutive overcurrent ticks */
        fault_latched = true;
      }
    } else {
      if (overcurrent_ticks > 0)
        overcurrent_ticks--; /* Gradually clear fault counter when safe */
      if (current_limit_scale < 1.0f) {
        current_limit_scale +=
            0.02f; /* Slowly restore full PWM authority once current is safe */
        if (current_limit_scale > 1.0f)
          current_limit_scale = 1.0f;
      }
    }

    /* If overcurrent fault latched, keep motor off and report status */
    if (fault_latched) {
      set_motor_pwm(0);
      printf("FAULT: Overcurrent > 2.35 A! Dist=%.3f m, I=%.2f A\n", distance_m,
             measured_i);
      sleep_ms(500);
      continue;
    }

    /* 4. Check if we have reached the 1.0 m target distance */
    if (remaining_m <= 0.003f) { /* Within 3 mm of 1.0 m target */
      vel_setpoint_mps = 0.0f;
      integral_err = 0.0f;
      set_motor_pwm(0);
      printf("DONE: Dist=%.3f m | I=%.2f A\n", distance_m, measured_i);
      break;
    }

    /* Compute a speed cap as we approach the finish line so the robot
     * decelerates smoothly */
    float decel_cap_mps = remaining_m * 1.2f;
    if (decel_cap_mps < 0.03f)
      decel_cap_mps = 0.03f; /* Keep a gentle 0.03 m/s approach creep */

    /* Desired speed is the smaller of cruise speed (0.20 m/s) or deceleration
     * cap */
    float desired_vel =
        (cruise_vel_mps < decel_cap_mps) ? cruise_vel_mps : decel_cap_mps;

    /* Ramp vel_setpoint_mps gradually up (accel) or down (decel) toward
     * desired_vel */
    if (vel_setpoint_mps < desired_vel) {
      vel_setpoint_mps += ACCEL_RATE_MPS2 * LOOP_DT_S;
      if (vel_setpoint_mps > desired_vel)
        vel_setpoint_mps = desired_vel;
    } else if (vel_setpoint_mps > desired_vel) {
      vel_setpoint_mps -= DECEL_RATE_MPS2 * LOOP_DT_S;
      if (vel_setpoint_mps < desired_vel)
        vel_setpoint_mps = desired_vel;
    }

    /* 5. Closed-loop PI velocity control + current limit scaling */
    float vel_err = vel_setpoint_mps - measured_vel_mps; /* Speed error (m/s) */
    integral_err += vel_err * LOOP_DT_S; /* Integrate error over time */
    if (integral_err > 0.25f)
      integral_err = 0.25f; /* Anti-windup upper clamp */
    if (integral_err < -0.25f)
      integral_err = -0.25f; /* Anti-windup lower clamp */

    float raw_pwm = (KP_GAIN * vel_err) +
                    (KI_GAIN * integral_err); /* Compute PI PWM command */
    if (raw_pwm < 0.0f)
      raw_pwm = 0.0f; /* Keep forward-only motion non-negative */

    int32_t final_pwm =
        (int32_t)(raw_pwm *
                  current_limit_scale); /* Apply 2.35 A current guard */
    set_motor_pwm(final_pwm);           /* Output PWM to U203 RPWM */

    /* Print live telemetry to USB serial for monitoring in VS Code */
    printf("Dist: %.3f m | V_set: %.2f | V_act: %.2f m/s | PWM: %4ld | I: %.2f "
           "A\n",
           distance_m, vel_setpoint_mps, measured_vel_mps, (long)final_pwm,
           measured_i);

    /* Sleep for whatever time remains in the 20 ms loop window */
    int64_t elapsed_us = absolute_time_diff_us(loop_start, get_absolute_time());
    if (elapsed_us < (int64_t)(LOOP_DT_S * 1000000.0f)) {
      sleep_us((uint64_t)((LOOP_DT_S * 1000000.0f) - elapsed_us));
    }
  }

  set_motor_pwm(0); /* Final safety stop when exiting main() */
  return 0;
}