/*
 * test_motor_load - current draw with the real drivetrain attached, at a
 * constant speed (velocity mode, needs encoders) or a constant duty (duty
 * mode, works without encoders). Prints the ADS1115 current, averaged over
 * the steady part of the run, to compare with a multimeter.
 *
 * (test_motor is the separate direction check / 1 m move test.)
 *
 * WHICH CURRENT TO COMPARE WITH THE MULTIMETER
 *   Meter in the 12 V supply line of one driver (e.g. in place of its
 *   fuse F201 / F202 - the meter's own fuse then protects it):
 *       compare with I_sup  (average current taken from the supply)
 *   Meter in series with one motor lead (M+ or M-):
 *       compare with I_mot  (average current in the motor winding)
 *   They differ because of PWM: I_sup ~= I_mot x duty. At 100 % duty they
 *   are equal. Use the meter's DC A range and read it once the line says
 *   STEADY.
 *
 * Commands (type, then Enter; a pause of 100 ms also ends a command):
 *   v 0.10          velocity mode, both tracks 0.10 m/s (negative = reverse)
 *   v 0.10 0.08     velocity mode, port 0.10, stbd 0.08
 *   d 0.50          duty mode, both tracks 50 % (negative = reverse)
 *   d 0.50 0.40     duty mode, port 50 %, stbd 40 %
 *   p 0.10 / s 0.10 one track only, in the current mode
 *   x               stop both (ramped)
 *   l 3.0           current limit 3.0 A (0.5 .. 5.0, default 2.35)
 *   t 5             limit timeout 5 s (0.5 .. 10, default 2): how long the
 *                   limiter may hold the duty down before LIMIT_TIMEOUT
 *   e 0 / e 1       no encoders / encoders fitted (default 1). e 0 turns
 *                   the MOTION fault off and blocks velocity mode.
 *   z               restart the averages
 *   c               clear faults
 *   h               help
 *
 * Each status line shows, per side, I_mot now, the 100 ms average the
 * limiter uses (avg100), the highest single reading and the highest average
 * since the previous line (pk / pkavg), and how many 20 ms ticks the average
 * was over the limit (over). The display only prints every 25th reading;
 * the peaks cover all of them.
 *
 * Steady = velocity within max(5 mm/s, 5 %) of target (velocity mode), or
 * duty equal to target (duty mode), for 1 s. Max track speed is ~0.16 m/s
 * (83 RPM no-load); above that velocity mode saturates and never gets steady.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "pico/cyw43_arch.h"
#include <cyw43.h>

#include "pico/stdlib.h"

#include "FreeRTOS.h"
#include "task.h"

#include "motor.h"

#define PRINT_PERIOD_MS 500u
#define SETTLE_S 1.0f /* steady this long before averaging starts */
#define STEADY_TOL_MPS 0.005f
#define MAX_TRACK_MPS 0.16f
#define LINE_IDLE_MS 100u

typedef struct {
  motor_mode_t mode;
  float target;
  float steady_s; /* how long it has been steady */
  uint32_t n;     /* samples in the averages */
  double sum_sup, sum_mot, sum_duty, sum_v;
  float min_mot, max_mot;
} side_stats_t;

static side_stats_t s_stats[MOTOR_COUNT];
static float s_target[MOTOR_COUNT];
static motor_mode_t s_mode = MOTOR_MODE_DUTY;
static bool s_encoders = true;

/* Peaks since the last printed line (every sample seen, not just printed). */
typedef struct {
  float pk_raw, pk_filt;
  uint32_t over_at_print;
} side_peak_t;
static side_peak_t s_peak[MOTOR_COUNT];

/* ------------------------------------------------------------------ stats */

static void stats_reset(side_stats_t *st) {
  motor_mode_t mode = st->mode;
  float target = st->target;
  memset(st, 0, sizeof *st);
  st->mode = mode;
  st->target = target;
  st->min_mot = 1e9f;
}

static bool is_steady(const motor_channel_status_t *c, const side_stats_t *st) {
  if (st->target == 0.0f || c->fault != MOTOR_FAULT_NONE ||
      c->mode != st->mode) {
    return false;
  }
  if (st->mode == MOTOR_MODE_DUTY) {
    return c->duty == st->target; /* slew finished, not limited */
  }
  float tol = fmaxf(STEADY_TOL_MPS, 0.05f * fabsf(st->target));
  return c->vel_setpoint == st->target && fabsf(c->vel_mps - st->target) < tol;
}

/* One 20 ms motor sample. Averages only while steady for > SETTLE_S. */
static void stats_add(side_stats_t *st, const motor_channel_status_t *c,
                      float dt_s) {
  if (!is_steady(c, st)) {
    st->steady_s = 0.0f;
    return;
  }
  st->steady_s += dt_s;
  if (st->steady_s < SETTLE_S) {
    return;
  }
  st->n++;
  st->sum_sup += c->i_supply_a;
  st->sum_mot += c->i_motor_a;
  st->sum_duty += fabsf(c->duty);
  st->sum_v += c->vel_mps;
  st->min_mot = fminf(st->min_mot, c->i_motor_a);
  st->max_mot = fmaxf(st->max_mot, c->i_motor_a);
}

/* ----------------------------------------------------------------- output */

static float mps_to_rpm(float mps) {
  return mps / (3.14159265f * MOTOR_SPROCKET_DIAM_M) * 60.0f;
}

static void print_side(motor_id_t id, const motor_channel_status_t *c,
                       const side_stats_t *st) {
  if (st->mode == MOTOR_MODE_DUTY) {
    printf("%s DUTY tgt %+5.2f duty %+5.2f", motor_name(id), st->target,
           c->duty);
  } else {
    printf("%s VEL tgt %+6.3f duty %+5.2f", motor_name(id), st->target,
           c->duty);
  }
  if (s_encoders) {
    printf(" v %+6.3f m/s (%+5.1f rpm)", c->vel_mps, mps_to_rpm(c->vel_mps));
  }
  side_peak_t *pk = &s_peak[id];
  printf(" | now I_sup %4.2f I_mot %4.2f avg100 %4.2f | pk %4.2f pkavg %4.2f "
         "over %lu",
         c->i_supply_a, c->i_motor_a, c->i_motor_filt_a, pk->pk_raw,
         pk->pk_filt, (unsigned long)(c->over_count - pk->over_at_print));
  pk->pk_raw = 0.0f;
  pk->pk_filt = 0.0f;
  pk->over_at_print = c->over_count;
  if (st->n > 0) {
    float n = (float)st->n;
    printf(
        " | avg %5.1f s: I_sup %5.3f I_mot %5.3f A (%4.2f..%4.2f) duty %4.2f",
        n * MOTOR_CTRL_PERIOD_MS / 1000.0f, (float)(st->sum_sup / n),
        (float)(st->sum_mot / n), st->min_mot, st->max_mot,
        (float)(st->sum_duty / n));
    if (s_encoders) {
      printf(" v %+6.3f", (float)(st->sum_v / n));
    }
  }
  if (c->fault != MOTOR_FAULT_NONE) {
    printf("  FAULT %s", motor_fault_name(c->fault));
    if (c->fault == MOTOR_FAULT_MOTION && !s_encoders) {
      printf(" (type e 0 if no encoders)");
    }
  } else if (c->limiting) {
    printf("  LIMITING");
  } else if (st->target != 0.0f) {
    printf(st->steady_s >= SETTLE_S ? "  STEADY" : "  settling");
  }
  printf("\n");
}

static void print_help(void) {
  printf("\ncommands: v <m/s> [stbd] velocity | d <duty> [stbd] duty | p/s "
         "<value> one side | "
         "x stop\n          l <A> limit | t <s> limit timeout | e 0/1 encoders "
         "| z reset avg | c "
         "clear faults | h help\n"
         "meter in 12 V line of a driver -> compare I_sup;  meter in a motor "
         "lead -> compare I_mot\n"
         "max track speed ~%.2f m/s.  encoders: %s\n",
         MAX_TRACK_MPS,
         s_encoders ? "yes (e 1)"
                    : "NO (e 0): duty mode only, no motion fault");
}

/* ---------------------------------------------------------------- commands */

static void apply_targets(void) {
  if (s_mode ==
      MOTOR_MODE_DUTY) { /* so "steady" (duty == target) can be reached */
    for (int id = 0; id < MOTOR_COUNT; id++) {
      s_target[id] = fmaxf(-1.0f, fminf(1.0f, s_target[id]));
    }
  }
  for (int id = 0; id < MOTOR_COUNT; id++) {
    if (s_stats[id].target != s_target[id] || s_stats[id].mode != s_mode) {
      s_stats[id].mode = s_mode;
      s_stats[id].target = s_target[id];
      stats_reset(&s_stats[id]);
    }
  }
  if (s_mode == MOTOR_MODE_DUTY) {
    motor_set_speeds(s_target[MOTOR_PORT], s_target[MOTOR_STBD]);
    printf("> DUTY  port %+.2f  stbd %+.2f\n", s_target[MOTOR_PORT],
           s_target[MOTOR_STBD]);
  } else {
    motor_set_velocities(s_target[MOTOR_PORT], s_target[MOTOR_STBD]);
    printf("> VEL   port %+.3f  stbd %+.3f m/s\n", s_target[MOTOR_PORT],
           s_target[MOTOR_STBD]);
    for (int id = 0; id < MOTOR_COUNT; id++) {
      if (fabsf(s_target[id]) > MAX_TRACK_MPS) {
        printf("note: %s %.3f m/s is above the ~%.2f m/s the motor can do\n",
               motor_name((motor_id_t)id), s_target[id], MAX_TRACK_MPS);
      }
    }
  }
}

/* Switching mode: start both sides from 0 in the new mode. */
static void set_mode(motor_mode_t mode) {
  if (mode != s_mode) {
    s_mode = mode;
    s_target[MOTOR_PORT] = s_target[MOTOR_STBD] = 0.0f;
  }
}

static void handle_line(char *line) {
  float a, b;
  int n;
  switch (line[0]) {
  case 'v':
    if (!s_encoders) {
      printf(
          "velocity mode needs encoders (type e 1 once they are connected)\n");
      break;
    }
    /* fall through */
  case 'd':
    n = sscanf(line + 1, "%f %f", &a, &b);
    if (n >= 1) {
      set_mode(line[0] == 'v' ? MOTOR_MODE_VELOCITY : MOTOR_MODE_DUTY);
      s_target[MOTOR_PORT] = a;
      s_target[MOTOR_STBD] = (n == 2) ? b : a;
      apply_targets();
    }
    break;
  case 'p':
  case 's':
    if (sscanf(line + 1, "%f", &a) == 1) {
      s_target[line[0] == 'p' ? MOTOR_PORT : MOTOR_STBD] = a;
      apply_targets();
    }
    break;
  case 'x':
    s_target[MOTOR_PORT] = s_target[MOTOR_STBD] = 0.0f;
    apply_targets();
    break;
  case 'l':
    if (sscanf(line + 1, "%f", &a) == 1) {
      motor_set_current_limit(a);
      printf("> current limit request %.2f A (clamped to 0.5..%.1f)\n", a,
             MOTOR_CURRENT_LIMIT_MAX_A);
    }
    break;
  case 't':
    if (sscanf(line + 1, "%f", &a) == 1) {
      motor_set_limit_timeout(a);
      printf("> limit timeout request %.1f s (clamped to 0.5..%.0f)\n", a,
             MOTOR_LIMIT_TIMEOUT_MAX_S);
    }
    break;
  case 'e':
    if (sscanf(line + 1, "%d", &n) == 1) {
      s_encoders = (n != 0);
      motor_set_motion_check(s_encoders);
      if (!s_encoders && s_mode == MOTOR_MODE_VELOCITY) {
        set_mode(MOTOR_MODE_DUTY); /* velocity mode is blind without encoders */
        apply_targets();
      }
      printf("> encoders %s, motion fault %s\n", s_encoders ? "yes" : "no",
             s_encoders ? "on"
                        : "OFF (stall caught only by the current limit)");
    }
    break;
  case 'z':
    for (int id = 0; id < MOTOR_COUNT; id++) {
      stats_reset(&s_stats[id]);
    }
    printf("> averages reset\n");
    break;
  case 'c':
    motor_clear_faults(); /* also sets targets to 0 */
    s_target[MOTOR_PORT] = s_target[MOTOR_STBD] = 0.0f;
    apply_targets();
    printf("> faults cleared\n");
    break;
  case 'h':
  case '?':
    print_help();
    break;
  default:
    printf("? '%s' (h for help)\n", line);
    break;
  }
}

/* Non-blocking line reader, called every control period. true when a full
 * line is in buf. A line ends at CR/LF, or after LINE_IDLE_MS with no new
 * characters (terminals set to send no line ending send the whole message
 * at once without one). */
static bool poll_line(char *buf, size_t size) {
  static size_t len;
  static uint32_t idle_ms;
  int c;
  bool got = false;
  while ((c = getchar_timeout_us(0)) != PICO_ERROR_TIMEOUT) {
    got = true;
    if (c == '\r' || c == '\n') {
      if (len == 0) {
        continue;
      }
      buf[len] = '\0';
      len = 0;
      return true;
    }
    if (len < size - 1) {
      buf[len++] = (char)c;
    }
  }
  idle_ms = got ? 0 : idle_ms + MOTOR_CTRL_PERIOD_MS;
  if (len > 0 && idle_ms >= LINE_IDLE_MS) {
    buf[len] = '\0';
    len = 0;
    return true;
  }
  return false;
}

/* -------------------------------------------------------------------- task */

static void load_test_task(void *arg) {
  (void)arg;
#if LIB_PICO_STDIO_USB
  while (!stdio_usb_connected()) {
    vTaskDelay(pdMS_TO_TICKS(100));
  }
#endif
  for (int id = 0; id < MOTOR_COUNT; id++) {
    s_stats[id].mode = s_mode;
    stats_reset(&s_stats[id]);
  }

  motor_status_t s;
  while (!motor_get_latest(&s)) {
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  printf("\ntest_motor_load: current sense %s, limit %.2f A, ADS errors %lu\n",
         s.current_sense ? "ON" : "OFF (no current readings!)",
         s.current_limit_a, (unsigned long)s.ads_errors);
  print_help();

  char line[48];
  uint32_t last_seq = s.seq;
  uint32_t since_print_ms = 0;
  TickType_t last_wake = xTaskGetTickCount();

  for (;;) {
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(MOTOR_CTRL_PERIOD_MS));

    if (poll_line(line, sizeof line)) {
      handle_line(line);
    }

    /* Feed every new motor sample into the averages. */
    if (motor_get_latest(&s) && s.seq != last_seq) {
      float dt_s = (float)(s.seq - last_seq) * MOTOR_CTRL_PERIOD_MS / 1000.0f;
      last_seq = s.seq;
      for (int id = 0; id < MOTOR_COUNT; id++) {
        stats_add(&s_stats[id], &s.m[id], dt_s);
        s_peak[id].pk_raw = fmaxf(s_peak[id].pk_raw, s.m[id].i_motor_a);
        s_peak[id].pk_filt = fmaxf(s_peak[id].pk_filt, s.m[id].i_motor_filt_a);
      }
    }

    since_print_ms += MOTOR_CTRL_PERIOD_MS;
    if (since_print_ms >= PRINT_PERIOD_MS) {
      since_print_ms = 0;
      printf("%8lu ms  limit %.2f A  timeout %.1f s  motion check %s\n",
             (unsigned long)(s.timestamp_us / 1000u), s.current_limit_a,
             s.limit_timeout_s, s.motion_check ? "on" : "OFF");
      for (int id = 0; id < MOTOR_COUNT; id++) {
        print_side((motor_id_t)id, &s.m[id], &s_stats[id]);
      }
    }
  }
}

/* Heartbeat on the Pico 2 W LED (it sits on the CYW43 Wi-Fi chip, so the
 * chip must be initialised first). A FreeRTOS task must never return:
 * returning ends in the kernel's task-exit trap with interrupts off, which
 * also stops USB serial. Only this task may call cyw43_arch_* (the "none"
 * arch is not thread safe). */
static void led_task(void *params) {
  (void)params;
  if (cyw43_arch_init()) {
    printf("Wi-Fi chip init failed\n");
    vTaskDelete(NULL);
    return;
  }
  bool on = false;
  for (;;) {
    on = !on;
    cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, on);
    vTaskDelay(pdMS_TO_TICKS(500));
  }
}

int main(void) {
  stdio_init_all();
  if (!motor_start(tskIDLE_PRIORITY + 3)) {
    printf("test_motor_load: motor_start failed\n");
  }
  xTaskCreate(load_test_task, "load_test", 2048, NULL, tskIDLE_PRIORITY + 1,
              NULL);
  xTaskCreate(led_task, "led_task", 1024, NULL, tskIDLE_PRIORITY + 2, NULL);
  vTaskStartScheduler();
  for (;;) {
  }
}