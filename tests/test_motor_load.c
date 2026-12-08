/*
 * test_motor_load - current draw at a constant track speed with the real
 * drivetrain attached. Speed is set over serial; the motor task holds it
 * (velocity mode) and the test prints the ADS1115 current, averaged over the
 * part of the run where the speed is steady, to compare with a multimeter.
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
 *   are equal. Use the meter's DC A range and read it once the line below
 *   says STEADY.
 *
 * Commands (type, then Enter):
 *   v 0.10          both tracks 0.10 m/s   (negative = reverse)
 *   v 0.10 0.08     port 0.10, stbd 0.08
 *   p 0.10 / s 0.10 one track only (other keeps its value)
 *   x               stop both (ramped)
 *   l 3.0           current limit 3.0 A (0.5 .. 5.0, default 2.35)
 *   z               restart the averages
 *   c               clear faults
 *   h               help
 *
 * Max track speed is ~0.16 m/s (83 RPM no-load); under load less. Above
 * that the controller saturates at 100 % duty and never reaches STEADY.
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
#define SETTLE_S 1.0f         /* steady this long before averaging starts */
#define STEADY_TOL_MPS 0.005f /* |v - target| below max(this, 5 %) = steady */
#define MAX_TRACK_MPS 0.16f

typedef struct {
  float target;
  float steady_s; /* how long it has been steady */
  uint32_t n;     /* samples in the averages */
  double sum_sup, sum_mot, sum_duty, sum_v;
  float min_mot, max_mot;
} side_stats_t;

static side_stats_t s_stats[MOTOR_COUNT];
static float s_target[MOTOR_COUNT];

/* ------------------------------------------------------------------ stats */

static void stats_reset(side_stats_t *st) {
  memset(st, 0, sizeof *st);
  st->min_mot = 1e9f;
}

static bool is_steady(const motor_channel_status_t *c, float target) {
  float tol = fmaxf(STEADY_TOL_MPS, 0.05f * fabsf(target));
  return target != 0.0f && c->mode == MOTOR_MODE_VELOCITY &&
         c->fault == MOTOR_FAULT_NONE && c->vel_setpoint == target &&
         fabsf(c->vel_mps - target) < tol;
}

/* One 20 ms motor sample. Averages only while steady for > SETTLE_S. */
static void stats_add(side_stats_t *st, const motor_channel_status_t *c,
                      float dt_s) {
  if (!is_steady(c, st->target)) {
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
  printf("%s tgt %+6.3f v %+6.3f m/s (%+5.1f rpm) duty %4.2f | now I_sup %4.2f "
         "I_mot %4.2f A",
         motor_name(id), st->target, c->vel_mps, mps_to_rpm(c->vel_mps),
         fabsf(c->duty), c->i_supply_a, c->i_motor_a);
  if (st->n > 0) {
    float n = (float)st->n;
    printf(" | avg %5.1f s: I_sup %5.3f I_mot %5.3f A (%4.2f..%4.2f) duty "
           "%4.2f v %+6.3f",
           n * MOTOR_CTRL_PERIOD_MS / 1000.0f, (float)(st->sum_sup / n),
           (float)(st->sum_mot / n), st->min_mot, st->max_mot,
           (float)(st->sum_duty / n), (float)(st->sum_v / n));
  }
  if (c->fault != MOTOR_FAULT_NONE) {
    printf("  FAULT %s", motor_fault_name(c->fault));
  } else if (c->limiting) {
    printf("  LIMITING");
  } else if (st->target != 0.0f) {
    printf(st->steady_s >= SETTLE_S ? "  STEADY" : "  settling");
  }
  printf("\n");
}

static void print_help(void) {
  printf("\ncommands: v <m/s> [stbd m/s] | p <m/s> | s <m/s> | x stop | l <A> "
         "limit | "
         "z reset avg | c clear faults | h help\n"
         "meter in 12 V line of a driver -> compare I_sup;  meter in a motor "
         "lead -> compare I_mot\n"
         "max track speed ~%.2f m/s\n",
         MAX_TRACK_MPS);
}

/* ---------------------------------------------------------------- commands */

static void apply_targets(void) {
  for (int id = 0; id < MOTOR_COUNT; id++) {
    if (s_stats[id].target != s_target[id]) {
      stats_reset(&s_stats[id]);
      s_stats[id].target = s_target[id];
    }
  }
  motor_set_velocities(s_target[MOTOR_PORT], s_target[MOTOR_STBD]);
  for (int id = 0; id < MOTOR_COUNT; id++) {
    if (fabsf(s_target[id]) > MAX_TRACK_MPS) {
      printf("note: %s %.3f m/s is above the ~%.2f m/s the motor can do\n",
             motor_name((motor_id_t)id), s_target[id], MAX_TRACK_MPS);
    }
  }
}

static void handle_line(char *line) {
  float a, b;
  int n;
  switch (line[0]) {
  case 'v':
    n = sscanf(line + 1, "%f %f", &a, &b);
    if (n >= 1) {
      s_target[MOTOR_PORT] = a;
      s_target[MOTOR_STBD] = (n == 2) ? b : a;
      apply_targets();
      printf("> port %+.3f  stbd %+.3f m/s\n", s_target[MOTOR_PORT],
             s_target[MOTOR_STBD]);
    }
    break;
  case 'p':
  case 's':
    if (sscanf(line + 1, "%f", &a) == 1) {
      s_target[line[0] == 'p' ? MOTOR_PORT : MOTOR_STBD] = a;
      apply_targets();
      printf("> port %+.3f  stbd %+.3f m/s\n", s_target[MOTOR_PORT],
             s_target[MOTOR_STBD]);
    }
    break;
  case 'x':
    s_target[MOTOR_PORT] = s_target[MOTOR_STBD] = 0.0f;
    apply_targets();
    printf("> stop\n");
    break;
  case 'l':
    if (sscanf(line + 1, "%f", &a) == 1) {
      motor_set_current_limit(a);
      printf("> current limit request %.2f A (clamped to 0.5..%.1f)\n", a,
             MOTOR_CURRENT_LIMIT_MAX_A);
    }
    break;
  case 'z':
    for (int id = 0; id < MOTOR_COUNT; id++) {
      float t = s_stats[id].target;
      stats_reset(&s_stats[id]);
      s_stats[id].target = t;
    }
    printf("> averages reset\n");
    break;
  case 'c':
    motor_clear_faults(); /* also sets targets to 0 */
    s_target[MOTOR_PORT] = s_target[MOTOR_STBD] = 0.0f;
    apply_targets();
    printf("> faults cleared, targets 0\n");
    break;
  case 'h':
  case '?':
    print_help();
    break;
  default:
    if (line[0] != '\0') {
      printf("? '%s' (h for help)\n", line);
    }
    break;
  }
}

/* Non-blocking line reader. true when a full line is in buf. */
static bool poll_line(char *buf, size_t size) {
  static size_t len;
  int c;
  while ((c = getchar_timeout_us(0)) != PICO_ERROR_TIMEOUT) {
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
      }
    }

    since_print_ms += MOTOR_CTRL_PERIOD_MS;
    if (since_print_ms >= PRINT_PERIOD_MS) {
      since_print_ms = 0;
      printf("%8lu ms  limit %.2f A\n", (unsigned long)(s.timestamp_us / 1000u),
             s.current_limit_a);
      for (int id = 0; id < MOTOR_COUNT; id++) {
        print_side((motor_id_t)id, &s.m[id], &s_stats[id]);
      }
    }
  }
}

void led_task(void *params) {
  if (cyw43_arch_init()) {
    printf("Wi-Fi chip init failed\n");
    vTaskDelete(NULL);
  }
  while (true) {

    cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 1);
    vTaskDelay(pdMS_TO_TICKS(500));
    cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 0);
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
