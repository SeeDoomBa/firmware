/*
 * motor.c - port + starboard track motor task. See motor.h and
 * claude/motor-module.md.
 *
 * Current sense: the BTS7960 IS output only carries current while the high
 * side is on (PWM on-time). The 1 kOhm || 1 uF filter averages it, so V_IS
 * gives the average SUPPLY current (= I_winding * duty). The limit is applied
 * to the winding-current estimate i_supply / |duty|.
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

#include "encoder.h"
#include "motor_vel.h"

#if MOTOR_CURRENT_SENSE
#include "ads1115.h"
#include "i2c_bus.h"
#define ADS_FSR                                                                \
  ADS1115_FSR_1V024 /* 2.35 A = 0.272 V; full scale = 8.85 A avg */
#define OFFSET_SAMPLES 8u
#endif

#define MOTOR_TASK_STACK_WORDS 1024u

typedef struct {
  uint rpwm_pin;
  uint lpwm_pin;
  uint8_t ads_ch;
  bool invert;
  bool enc_invert;
} motor_hw_t;

static const motor_hw_t k_hw[MOTOR_COUNT] = {
    [MOTOR_PORT] = {MOTOR_PORT_RPWM_PIN, MOTOR_PORT_LPWM_PIN, MOTOR_PORT_ADS_CH,
                    MOTOR_PORT_INVERT, MOTOR_PORT_ENC_INVERT},
    [MOTOR_STBD] = {MOTOR_STBD_RPWM_PIN, MOTOR_STBD_LPWM_PIN, MOTOR_STBD_ADS_CH,
                    MOTOR_STBD_INVERT, MOTOR_STBD_ENC_INVERT},
};

typedef struct {
  motor_mode_t mode;
  float target;
} motor_cmd_t;

static QueueHandle_t s_status_q;
static motor_cmd_t s_cmd[MOTOR_COUNT]; /* guarded by task critical section */
static bool s_cmd_clear_faults;
static float s_cmd_limit_a = MOTOR_CURRENT_LIMIT_A;
static bool s_cmd_motion_check = true;
static float s_cmd_timeout_s = MOTOR_LIMIT_TIMEOUT_DEFAULT_S;
static uint16_t s_pwm_top;

/* ---------------------------------------------------------------- encoders */

static const encoder_id_t k_enc_id[MOTOR_COUNT] = {
    [MOTOR_PORT] = ENCODER_PORT,
    [MOTOR_STBD] = ENCODER_STBD,
};

static int32_t encoder_read(motor_id_t id) {
  int32_t c = encoder_get_count(k_enc_id[id]);
  return k_hw[id].enc_invert ? -c : c;
}

/* --------------------------------------------------------------------- PWM */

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

/* Signed duty (vehicle frame) -> RPWM/LPWM. Only one side switches; the
 * other is held low (its low-side FET on): off-time and duty 0 both brake. */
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

static void pwm_outputs_init(void) {
  uint32_t top = clock_get_hz(clk_sys) / MOTOR_PWM_FREQ_HZ - 1u;
  s_pwm_top = (uint16_t)(top > 0xFFFEu ? 0xFFFEu : top);
  for (int id = 0; id < MOTOR_COUNT; id++) {
    pwm_pin_init(k_hw[id].rpwm_pin);
    pwm_pin_init(k_hw[id].lpwm_pin);
  }
}

/* ------------------------------------------------------------ current sense */

#if MOTOR_CURRENT_SENSE
static float s_v_offset[MOTOR_COUNT];
static uint32_t s_ads_errors;

/* IS voltage of one driver. *saturated = input at/above full scale. */
static bool is_read_volts(motor_id_t id, float *v, bool *saturated) {
  int16_t raw;
  if (!ads1115_read_single(ADS1115_ADDR_GND, k_hw[id].ads_ch, ADS_FSR, &raw)) {
    s_ads_errors++;
    return false;
  }
  *saturated = ads1115_is_saturated(raw);
  *v = ads1115_raw_to_volts(raw, ADS_FSR);
  return true;
}

/* Zero-current IS voltage with both outputs braked (high sides off). */
static void calibrate_offsets(void) {
  for (int id = 0; id < MOTOR_COUNT; id++) {
    float sum = 0.0f;
    uint32_t good = 0;
    for (uint32_t n = 0; n < OFFSET_SAMPLES; n++) {
      float v;
      bool sat;
      if (is_read_volts((motor_id_t)id, &v, &sat) && !sat) {
        sum += v;
        good++;
      }
    }
    s_v_offset[id] = good ? sum / (float)good : 0.0f;
  }
}
#endif

/* -------------------------------------------------------------------- task */

typedef struct {
  motor_ctrl_t ctrl;
  motor_vel_t vel;
  motor_mode_t mode;
  int32_t prev_count;
  float applied; /* duty that was on during the last measurement */
  float v_is;
  uint32_t sense_fails;
  float i_hist[MOTOR_CURRENT_FILTER_TICKS]; /* winding current history */
  uint32_t i_idx;
  uint32_t over_count;
  float no_motion_s;
} motor_rt_t;

static void motor_task(void *arg) {
  (void)arg;

  motor_ctrl_config_t ccfg;
  motor_vel_config_t vcfg;
  motor_ctrl_default_config(&ccfg);
  ccfg.overcurrent_fault_s =
      0.200f; /* 10 ticks of 20 ms, as in the right-motor test */
  motor_vel_default_config(&vcfg);

  motor_rt_t rt[MOTOR_COUNT] = {0};
  for (int id = 0; id < MOTOR_COUNT; id++) {
    motor_ctrl_init(&rt[id].ctrl, &ccfg);
    motor_vel_init(&rt[id].vel, &vcfg);
    rt[id].mode = MOTOR_MODE_DUTY;
    rt[id].prev_count = encoder_read((motor_id_t)id);
  }

#if MOTOR_CURRENT_SENSE
  calibrate_offsets();
#endif

  const float dt_s = (float)MOTOR_CTRL_PERIOD_MS / 1000.0f;
  uint32_t seq = 0;
  TickType_t last_wake = xTaskGetTickCount();

  for (;;) {
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(MOTOR_CTRL_PERIOD_MS));

    /* Encoders first, so velocity covers one whole period. */
    float vel[MOTOR_COUNT];
    int32_t count[MOTOR_COUNT];
    for (int id = 0; id < MOTOR_COUNT; id++) {
      count[id] = encoder_read((motor_id_t)id);
      vel[id] =
          (float)(count[id] - rt[id].prev_count) / MOTOR_COUNTS_PER_M / dt_s;
      rt[id].prev_count = count[id];
    }

    motor_cmd_t cmd[MOTOR_COUNT];
    taskENTER_CRITICAL();
    for (int id = 0; id < MOTOR_COUNT; id++) {
      cmd[id] = s_cmd[id];
    }
    bool clear = s_cmd_clear_faults;
    s_cmd_clear_faults = false;
    float limit_a = s_cmd_limit_a;
    bool motion_check = s_cmd_motion_check;
    float timeout_s = s_cmd_timeout_s;
    taskEXIT_CRITICAL();

    for (int id = 0; id < MOTOR_COUNT; id++) {
      rt[id].ctrl.cfg.current_limit_a = limit_a;
      rt[id].ctrl.cfg.limit_timeout_s = timeout_s;
    }

    if (clear) {
      for (int id = 0; id < MOTOR_COUNT; id++) {
        motor_ctrl_clear_fault(&rt[id].ctrl);
        rt[id].sense_fails = 0;
        rt[id].no_motion_s = 0.0f;
      }
    }

#if MOTOR_FAULT_STOPS_BOTH
    bool any_fault = false;
    for (int id = 0; id < MOTOR_COUNT; id++) {
      any_fault |= (rt[id].ctrl.fault != MOTOR_FAULT_NONE);
    }
    if (any_fault) {
      for (int id = 0; id < MOTOR_COUNT; id++) {
        cmd[id].target = 0.0f;
      }
    }
#endif

    motor_status_t st = {0};
    st.current_sense = MOTOR_CURRENT_SENSE;

    for (int id = 0; id < MOTOR_COUNT; id++) {
      motor_rt_t *r = &rt[id];

      /* ---- current ---- */
      float i_supply = 0.0f, i_motor = 0.0f;
      bool driver_fault = false;
#if MOTOR_CURRENT_SENSE
      float v;
      bool sat = false;
      if (is_read_volts((motor_id_t)id, &v, &sat)) {
        r->sense_fails = 0;
        r->v_is = v - s_v_offset[id];
        if (r->v_is < 0.0f) {
          r->v_is = 0.0f;
        }
      } else if (++r->sense_fails >= MOTOR_SENSE_FAIL_TICKS) {
        motor_ctrl_trip(&r->ctrl, MOTOR_FAULT_SENSE);
      }
      i_supply = motor_is_volts_to_amps(r->v_is);
      float mag = fabsf(r->applied);
      i_motor = (mag >= 0.01f) ? i_supply / fmaxf(mag, MOTOR_SENSE_MIN_DUTY)
                               : i_supply;
      driver_fault = sat || i_motor > MOTOR_IS_FAULT_A;
#endif
      /* Moving average for the limiter / OVERCURRENT. */
      r->i_hist[r->i_idx] = i_motor;
      r->i_idx = (r->i_idx + 1u) % MOTOR_CURRENT_FILTER_TICKS;
      float i_filt = 0.0f;
      for (uint32_t k = 0; k < MOTOR_CURRENT_FILTER_TICKS; k++) {
        i_filt += r->i_hist[k];
      }
      i_filt /= (float)MOTOR_CURRENT_FILTER_TICKS;
      if (i_filt > limit_a) {
        r->over_count++;
      }

      /* ---- duty request ---- */
      if (cmd[id].mode != r->mode) {
        r->mode = cmd[id].mode;
        if (r->mode == MOTOR_MODE_VELOCITY) {
          motor_vel_reset(&r->vel, vel[id], r->ctrl.duty); /* bumpless */
        }
      }
      float request;
      if (r->ctrl.fault != MOTOR_FAULT_NONE) {
        motor_vel_reset(&r->vel, 0.0f, 0.0f);
        motor_vel_set_target(&r->vel, 0.0f);
        request = 0.0f;
      } else if (r->mode == MOTOR_MODE_VELOCITY) {
        bool hold = r->ctrl.limiting || r->ctrl.duty != r->ctrl.target;
        motor_vel_set_target(&r->vel, cmd[id].target);
        request = motor_vel_step(&r->vel, vel[id], hold, dt_s);
      } else {
        request = cmd[id].target;
      }

      /* ---- slew, current limit, faults ---- */
      motor_ctrl_set_target(&r->ctrl, request);
      float duty = motor_ctrl_step(&r->ctrl, i_filt, driver_fault, dt_s);

      /* ---- motion check (stall or encoder wrong / missing) ---- */
      bool driven = fabsf(r->applied) >= MOTOR_MOTION_MIN_DUTY;
      bool moving =
          vel[id] * r->applied > 0.0f && fabsf(vel[id]) >= MOTOR_MOTION_MIN_MPS;
      r->no_motion_s =
          (motion_check && driven && !moving) ? r->no_motion_s + dt_s : 0.0f;
      if (r->no_motion_s >= MOTOR_MOTION_TIMEOUT_S) {
        motor_ctrl_trip(&r->ctrl, MOTOR_FAULT_MOTION);
        r->no_motion_s = 0.0f;
        duty = 0.0f;
      }

      apply_output((motor_id_t)id, duty);
      r->applied = duty;

      st.m[id] = (motor_channel_status_t){
          .mode = r->mode,
          .state = r->ctrl.state,
          .fault = r->ctrl.fault,
          .limiting = r->ctrl.limiting,
          .target = cmd[id].target,
          .vel_setpoint =
              (r->mode == MOTOR_MODE_VELOCITY) ? r->vel.setpoint : 0.0f,
          .duty = duty,
          .enc_count = count[id],
          .distance_m = (float)count[id] / MOTOR_COUNTS_PER_M,
          .vel_mps = vel[id],
          .v_is = r->v_is,
          .i_supply_a = i_supply,
          .i_motor_a = i_motor,
          .i_motor_filt_a = i_filt,
          .over_count = r->over_count,
      };
    }

    st.timestamp_us = time_us_64();
    st.seq = seq++;
    st.current_limit_a = limit_a;
    st.motion_check = motion_check;
    st.limit_timeout_s = timeout_s;
#if MOTOR_CURRENT_SENSE
    st.ads_errors = s_ads_errors;
#endif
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
  pwm_outputs_init(); /* both outputs low (brake) first */
  if (!encoder_init()) {
    return false; /* no PIO block with room for the encoder program */
  }
#if MOTOR_CURRENT_SENSE
  i2c_bus0_init();
#endif
  return xTaskCreate(motor_task, "motor", MOTOR_TASK_STACK_WORDS, NULL,
                     priority, NULL) == pdPASS;
}

static void set_cmd(motor_id_t id, motor_mode_t mode, float target) {
  if ((unsigned)id >= MOTOR_COUNT) {
    return;
  }
  taskENTER_CRITICAL();
  s_cmd[id].mode = mode;
  s_cmd[id].target = target;
  taskEXIT_CRITICAL();
}

static void set_cmd_both(motor_mode_t mode, float port, float stbd) {
  taskENTER_CRITICAL();
  s_cmd[MOTOR_PORT] = (motor_cmd_t){mode, port};
  s_cmd[MOTOR_STBD] = (motor_cmd_t){mode, stbd};
  taskEXIT_CRITICAL();
}

void motor_set_velocities(float port_mps, float stbd_mps) {
  set_cmd_both(MOTOR_MODE_VELOCITY, port_mps, stbd_mps);
}

void motor_set_velocity(motor_id_t id, float mps) {
  set_cmd(id, MOTOR_MODE_VELOCITY, mps);
}

void motor_set_speeds(float port, float stbd) {
  set_cmd_both(MOTOR_MODE_DUTY, port, stbd);
}

void motor_set_speed(motor_id_t id, float duty) {
  set_cmd(id, MOTOR_MODE_DUTY, duty);
}

void motor_stop_all(void) {
  taskENTER_CRITICAL();
  for (int id = 0; id < MOTOR_COUNT; id++) {
    s_cmd[id].target = 0.0f;
  }
  taskEXIT_CRITICAL();
}

void motor_set_current_limit(float amps) {
  if (isnan(amps)) {
    return;
  }
  if (amps < 0.5f) {
    amps = 0.5f;
  } else if (amps > MOTOR_CURRENT_LIMIT_MAX_A) {
    amps = MOTOR_CURRENT_LIMIT_MAX_A;
  }
  taskENTER_CRITICAL();
  s_cmd_limit_a = amps;
  taskEXIT_CRITICAL();
}

void motor_set_limit_timeout(float seconds) {
  if (isnan(seconds)) {
    return;
  }
  if (seconds < 0.5f) {
    seconds = 0.5f;
  } else if (seconds > MOTOR_LIMIT_TIMEOUT_MAX_S) {
    seconds = MOTOR_LIMIT_TIMEOUT_MAX_S;
  }
  taskENTER_CRITICAL();
  s_cmd_timeout_s = seconds;
  taskEXIT_CRITICAL();
}

void motor_set_motion_check(bool enable) {
  taskENTER_CRITICAL();
  s_cmd_motion_check = enable;
  taskEXIT_CRITICAL();
}

void motor_clear_faults(void) {
  taskENTER_CRITICAL();
  for (int id = 0; id < MOTOR_COUNT; id++) {
    s_cmd[id].target = 0.0f;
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

const char *motor_mode_name(motor_mode_t mode) {
  return mode == MOTOR_MODE_VELOCITY ? "VEL" : "DUTY";
}