/*
 * motor.c - port + starboard BTS7960 motor task. See motor.h and
 * claude/motor-module.md.
 *
 * Current sense is compiled out (MOTOR_CURRENT_SENSE 0) until the ADS read is
 * written. The controller is then stepped with 0 A, so it only ramps.
 *
 * When it is written: the 1 kOhm || 1 uF on IS averages over the PWM period,
 * so V_IS gives the average SUPPLY current (= I_winding * duty). Apply the
 * limit to i_supply / |duty|, as below.
 */
#include "motor.h"

#include <math.h>

#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "pico/stdlib.h"

#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"

#define MOTOR_TASK_STACK_WORDS 768u

typedef struct {
  uint rpwm_pin;
  uint lpwm_pin;
  bool invert;
} motor_hw_t;

static const motor_hw_t k_hw[MOTOR_COUNT] = {
    [MOTOR_PORT] = {MOTOR_PORT_RPWM_PIN, MOTOR_PORT_LPWM_PIN,
                    MOTOR_PORT_INVERT},
    [MOTOR_STBD] = {MOTOR_STBD_RPWM_PIN, MOTOR_STBD_LPWM_PIN,
                    MOTOR_STBD_INVERT},
};

static QueueHandle_t s_status_q;
static float s_cmd_target[MOTOR_COUNT]; /* guarded by task critical section */
static bool s_cmd_clear_faults;
static uint16_t s_pwm_top;

/* ---------------------------------------------------------------- hardware */

static void pwm_pin_init(uint pin) {
  uint slice = pwm_gpio_to_slice_num(pin);
  pwm_config cfg = pwm_get_default_config();
  pwm_config_set_clkdiv(&cfg, 1.0f);
  pwm_config_set_wrap(&cfg, s_pwm_top);
  pwm_init(slice, &cfg, false);
  pwm_set_gpio_level(pin, 0);
  gpio_set_function(pin, GPIO_FUNC_PWM);
  pwm_set_enabled(slice, true);
}

/* Signed duty (vehicle frame) -> RPWM/LPWM. The idle side is held low, so its
 * low-side FET is on: off-time and duty 0 both brake. EN is hard-wired high,
 * so there is no coast. */
static void apply_output(motor_id_t id, float duty) {
  const motor_hw_t *hw = &k_hw[id];
  if (hw->invert) {
    duty = -duty;
  }
  uint32_t full = (uint32_t)s_pwm_top + 1u; /* level > TOP = 100 % */
  uint32_t level = (uint32_t)lroundf(fabsf(duty) * (float)full);
  if (level > full) {
    level = full;
  }
  pwm_set_gpio_level(hw->rpwm_pin, duty > 0.0f ? (uint16_t)level : 0);
  pwm_set_gpio_level(hw->lpwm_pin, duty < 0.0f ? (uint16_t)level : 0);
}

static void hw_init(void) {
  uint32_t top = clock_get_hz(clk_sys) / MOTOR_PWM_FREQ_HZ - 1u;
  s_pwm_top = (uint16_t)(top > 0xFFFEu ? 0xFFFEu : top);

  for (int id = 0; id < MOTOR_COUNT; id++) {
    pwm_pin_init(k_hw[id].rpwm_pin);
    pwm_pin_init(k_hw[id].lpwm_pin);
  }
}

#if MOTOR_CURRENT_SENSE
/* IS voltage of one driver from the external ADS (port ADS_A1, stbd ADS_A2).
 * Return false if the read failed (the previous value is kept). */
static bool is_read_volts(motor_id_t id, float *v_out) {
#error "MOTOR_CURRENT_SENSE: ADS read not written yet"
  (void)id;
  (void)v_out;
  return false;
}
#endif

/* -------------------------------------------------------------------- task */

static void motor_task(void *arg) {
  (void)arg;

  motor_ctrl_config_t cfg;
  motor_ctrl_t ctrl[MOTOR_COUNT];
  motor_ctrl_default_config(&cfg);
  for (int id = 0; id < MOTOR_COUNT; id++) {
    motor_ctrl_init(&ctrl[id], &cfg);
  }

  const float dt_s = (float)MOTOR_CTRL_PERIOD_MS / 1000.0f;
#if MOTOR_CURRENT_SENSE
  float applied[MOTOR_COUNT] = {0}; /* duty on during this measurement */
  float v_is[MOTOR_COUNT] = {0};
#endif
  uint32_t seq = 0;
  TickType_t last_wake = xTaskGetTickCount();

  for (;;) {
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(MOTOR_CTRL_PERIOD_MS));

    float target[MOTOR_COUNT];
    taskENTER_CRITICAL();
    for (int id = 0; id < MOTOR_COUNT; id++) {
      target[id] = s_cmd_target[id];
    }
    bool clear = s_cmd_clear_faults;
    s_cmd_clear_faults = false;
    taskEXIT_CRITICAL();

    if (clear) {
      for (int id = 0; id < MOTOR_COUNT; id++) {
        motor_ctrl_clear_fault(&ctrl[id]);
      }
    }

#if MOTOR_FAULT_STOPS_BOTH
    bool any_fault = false;
    for (int id = 0; id < MOTOR_COUNT; id++) {
      any_fault |= (ctrl[id].fault != MOTOR_FAULT_NONE);
    }
    if (any_fault) {
      for (int id = 0; id < MOTOR_COUNT; id++) {
        target[id] = 0.0f;
      }
    }
#endif

    motor_status_t st = {0};
    st.current_sense = MOTOR_CURRENT_SENSE;

    for (int id = 0; id < MOTOR_COUNT; id++) {
      float vis = 0.0f, i_supply = 0.0f, i_motor = 0.0f;
      bool driver_fault = false;

#if MOTOR_CURRENT_SENSE
      float v;
      if (is_read_volts((motor_id_t)id, &v)) {
        v_is[id] = (v > 0.0f) ? v : 0.0f;
      }
      vis = v_is[id];
      i_supply = motor_is_volts_to_amps(vis);
      float mag = fabsf(applied[id]);
      i_motor = (mag >= 0.01f) ? i_supply / fmaxf(mag, MOTOR_SENSE_MIN_DUTY)
                               : i_supply;
      driver_fault = i_motor > MOTOR_IS_FAULT_A;
#endif

      motor_ctrl_set_target(&ctrl[id], target[id]);
      float duty = motor_ctrl_step(&ctrl[id], i_motor, driver_fault, dt_s);
      apply_output((motor_id_t)id, duty);
#if MOTOR_CURRENT_SENSE
      applied[id] = duty;
#endif

      st.m[id] = (motor_channel_status_t){
          .state = ctrl[id].state,
          .fault = ctrl[id].fault,
          .limiting = ctrl[id].limiting,
          .target_duty = ctrl[id].target,
          .duty = duty,
          .v_is = vis,
          .i_supply_a = i_supply,
          .i_motor_a = i_motor,
      };
    }

    st.timestamp_us = time_us_64();
    st.seq = seq++;
    xQueueOverwrite(s_status_q, &st);
  }
}

/* --------------------------------------------------------------------- API */

bool motor_start(UBaseType_t priority) {
  if (s_status_q != NULL) {
    return true;
  }
  s_status_q = xQueueCreate(1, sizeof(motor_status_t));
  if (s_status_q == NULL) {
    return false;
  }
  hw_init(); /* both outputs low (brake) before the task exists */
  return xTaskCreate(motor_task, "motor", MOTOR_TASK_STACK_WORDS, NULL,
                     priority, NULL) == pdPASS;
}

void motor_set_speeds(float port, float stbd) {
  taskENTER_CRITICAL();
  s_cmd_target[MOTOR_PORT] = port;
  s_cmd_target[MOTOR_STBD] = stbd;
  taskEXIT_CRITICAL();
}

void motor_set_speed(motor_id_t id, float duty) {
  if ((unsigned)id >= MOTOR_COUNT) {
    return;
  }
  taskENTER_CRITICAL();
  s_cmd_target[id] = duty;
  taskEXIT_CRITICAL();
}

void motor_stop_all(void) { motor_set_speeds(0.0f, 0.0f); }

void motor_clear_faults(void) {
  taskENTER_CRITICAL();
  for (int id = 0; id < MOTOR_COUNT; id++) {
    s_cmd_target[id] = 0.0f;
  }
  s_cmd_clear_faults = true;
  taskEXIT_CRITICAL();
}

bool motor_get_latest(motor_status_t *out) {
  return s_status_q != NULL && xQueuePeek(s_status_q, out, 0) == pdTRUE;
}

const char *motor_name(motor_id_t id) {
  switch (id) {
  case MOTOR_PORT:
    return "port";
  case MOTOR_STBD:
    return "stbd";
  default:
    return "?";
  }
}