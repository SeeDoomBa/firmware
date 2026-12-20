/*
 * test_motor - bench test for the port + starboard track motors.
 *
 * Open a serial monitor; the menu appears once it is connected:
 *   d  direction check (open loop, 40 % duty): both fwd, both rev, port
 *      only, stbd only. Every side must show + distance when driven
 *      forward and the right side must move. Fix with MOTOR_<SIDE>_INVERT
 *      (motor turns the wrong way) / MOTOR_<SIDE>_ENC_INVERT (motor is right
 *      but distance counts the wrong way). Run this before 'm'.
 *   m  drive 1.0 m in 5.0 s on both tracks (velocity mode), as the old
 *      right-motor test: ramp 0.10 / 0.12 m/s^2, slow down near the end
 *      (cap = remaining x 1.2, min 0.03 m/s), stop each track within 3 mm.
 *   c  clear faults
 *
 * Note: 0.20 m/s needs ~103 RPM at the 37 mm sprocket; the motors do
 * 83 RPM no-load (0.161 m/s). Expect the cruise phase to saturate at 100 %
 * duty and the run to take ~7 s.
 */
#include <math.h>
#include <stdio.h>

#include "pico/stdlib.h"

#include "pico/cyw43_arch.h"
#include <cyw43.h>

#include "FreeRTOS.h"
#include "task.h"

#include "motor.h"

#define MOVE_DISTANCE_M 1.0f
#define MOVE_TIME_S 5.0f
#define MOVE_STOP_TOL_M 0.003f
#define MOVE_DECEL_GAIN 1.2f /* speed cap = remaining x this (1/s) */
#define MOVE_CREEP_MPS 0.03f
#define MOVE_TIMEOUT_S 15.0f
#define PROFILE_PERIOD_MS 20u
#define PRINT_EVERY 5u /* x 20 ms = 10 Hz */

/* ----------------------------------------------------------------- output */

static void print_header(void) {
  printf("    t_ms | PORT mode st      targ   duty   dist_m  v_m/s  I_A  | "
         "STBD mode st      targ   duty   dist_m  v_m/s  I_A\n");
}

static void print_channel(const motor_channel_status_t *c) {
  printf("%-4s %-7s %+6.3f %+6.3f %+7.3f %+6.3f %4.2f%s",
         motor_mode_name(c->mode), motor_state_name(c->state), c->target,
         c->duty, c->distance_m, c->vel_mps, c->i_motor_a,
         c->limiting ? "L" : " ");
}

static void print_status(const motor_status_t *s) {
  printf("%8lu | ", (unsigned long)(s->timestamp_us / 1000u));
  print_channel(&s->m[MOTOR_PORT]);
  printf(" | ");
  print_channel(&s->m[MOTOR_STBD]);
  printf("\n");
}

static bool report_fault(const motor_status_t *s) {
  bool f = false;
  for (int id = 0; id < MOTOR_COUNT; id++) {
    if (s->m[id].fault != MOTOR_FAULT_NONE) {
      printf("FAULT %s: %s (I=%.2f A, v=%.3f m/s, duty=%.2f)\n",
             motor_name((motor_id_t)id), motor_fault_name(s->m[id].fault),
             s->m[id].i_motor_a, s->m[id].vel_mps, s->m[id].duty);
      f = true;
    }
  }
  return f;
}

static void wait_status(motor_status_t *s) {
  while (!motor_get_latest(s)) {
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

/* ------------------------------------------------------- direction check */

typedef struct {
  float port, stbd;
  uint32_t ms;
  const char *label;
} step_t;

static const step_t k_dir_steps[] = {
    {0.40f, 0.40f, 2000, "both forward 40%  -> both dist +"},
    {0.00f, 0.00f, 1500, "stop"},
    {-0.40f, -0.40f, 2000, "both reverse 40%  -> both dist -"},
    {0.00f, 0.00f, 1500, "stop"},
    {0.40f, 0.00f, 2000, "port only fwd     -> only port dist +"},
    {0.00f, 0.00f, 1500, "stop"},
    {0.00f, 0.40f, 2000, "stbd only fwd     -> only stbd dist +"},
    {0.00f, 0.00f, 1500, "stop"},
};

static void run_direction_check(void) {
  motor_status_t s;
  print_header();
  for (size_t k = 0; k < sizeof k_dir_steps / sizeof k_dir_steps[0]; k++) {
    wait_status(&s);
    float d0[MOTOR_COUNT] = {s.m[MOTOR_PORT].distance_m,
                             s.m[MOTOR_STBD].distance_m};
    printf("--- %s\n", k_dir_steps[k].label);
    motor_set_speeds(k_dir_steps[k].port, k_dir_steps[k].stbd);
    for (uint32_t t = 0; t < k_dir_steps[k].ms; t += 100) {
      vTaskDelay(pdMS_TO_TICKS(100));
      wait_status(&s);
      print_status(&s);
      if (report_fault(&s)) {
        motor_stop_all();
        return;
      }
    }
    printf("    moved: port %+.3f m, stbd %+.3f m\n",
           s.m[MOTOR_PORT].distance_m - d0[MOTOR_PORT],
           s.m[MOTOR_STBD].distance_m - d0[MOTOR_STBD]);
  }
  motor_stop_all();
}

/* ------------------------------------------------------------- 1 m move */

static void run_move(void) {
  const float cruise = MOVE_DISTANCE_M / MOVE_TIME_S; /* 0.20 m/s */
  motor_status_t s;
  wait_status(&s);
  float start[MOTOR_COUNT], remaining[MOTOR_COUNT];
  bool done[MOTOR_COUNT] = {false, false};
  for (int id = 0; id < MOTOR_COUNT; id++) {
    start[id] = s.m[id].distance_m;
  }
  printf("--- move %.2f m in %.1f s (%.2f m/s) on both tracks\n",
         MOVE_DISTANCE_M, MOVE_TIME_S, cruise);
  print_header();

  TickType_t t0 = xTaskGetTickCount(), last = t0;
  for (uint32_t tick = 0;; tick++) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(PROFILE_PERIOD_MS));
    wait_status(&s);
    if (report_fault(&s)) {
      motor_stop_all();
      return;
    }

    float vel_cmd[MOTOR_COUNT];
    for (int id = 0; id < MOTOR_COUNT; id++) {
      remaining[id] = MOVE_DISTANCE_M - (s.m[id].distance_m - start[id]);
      if (remaining[id] <= MOVE_STOP_TOL_M) {
        done[id] = true;
      }
      float cap = fmaxf(remaining[id] * MOVE_DECEL_GAIN, MOVE_CREEP_MPS);
      vel_cmd[id] = done[id] ? 0.0f : fminf(cruise, cap);
    }
    motor_set_velocities(vel_cmd[MOTOR_PORT], vel_cmd[MOTOR_STBD]);

    if (tick % PRINT_EVERY == 0) {
      print_status(&s);
    }
    float elapsed =
        (float)(xTaskGetTickCount() - t0) / (float)configTICK_RATE_HZ;
    if (done[MOTOR_PORT] && done[MOTOR_STBD] &&
        s.m[MOTOR_PORT].state == MOTOR_STATE_STOPPED &&
        s.m[MOTOR_STBD].state == MOTOR_STATE_STOPPED) {
      printf("DONE in %.2f s: port %.4f m, stbd %.4f m (target %.3f)\n",
             elapsed, s.m[MOTOR_PORT].distance_m - start[MOTOR_PORT],
             s.m[MOTOR_STBD].distance_m - start[MOTOR_STBD], MOVE_DISTANCE_M);
      return;
    }
    if (elapsed > MOVE_TIMEOUT_S) {
      printf("TIMEOUT after %.1f s: remaining port %.3f m, stbd %.3f m\n",
             elapsed, remaining[MOTOR_PORT], remaining[MOTOR_STBD]);
      motor_stop_all();
      return;
    }
  }
}

/* ------------------------------------------------------------------ menu */

static void menu_task(void *arg) {
  (void)arg;
#if LIB_PICO_STDIO_USB
  while (!stdio_usb_connected()) {
    vTaskDelay(pdMS_TO_TICKS(100));
  }
#endif
  motor_status_t s;
  wait_status(&s);
  printf("\ntest_motor: current sense %s, ADS errors %lu, %.0f counts/m\n",
         s.current_sense ? "ON" : "OFF (no current limit!)",
         (unsigned long)s.ads_errors, (double)MOTOR_COUNTS_PER_M);

  for (;;) {
    printf("\n[d] direction check  [m] move %.1f m  [c] clear faults\n",
           MOVE_DISTANCE_M);
    int c;
    uint32_t idle_ms = 0;
    while ((c = getchar_timeout_us(0)) == PICO_ERROR_TIMEOUT) {
      vTaskDelay(pdMS_TO_TICKS(50));
      if ((idle_ms += 50) >= 10000) { /* re-print the menu every 10 s */
        break;
      }
    }
    switch (c) {
    case 'd':
      run_direction_check();
      break;
    case 'm':
      run_move();
      break;
    case 'c':
      motor_clear_faults();
      printf("faults cleared\n");
      break;
    default:
      break;
    }
  }
}

/* Heartbeat on the Pico 2 W LED (it sits on the CYW43 Wi-Fi chip, so the
 * chip must be initialised first). A FreeRTOS task must never return:
 * returning ends in the kernel's task-exit trap with interrupts off, which
 * also stops USB serial. */
void led_task(void *params) {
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
    printf("test_motor: motor_start failed\n");
  }
  xTaskCreate(led_task, "led_task", 1024, NULL, tskIDLE_PRIORITY + 2, NULL);
  xTaskCreate(menu_task, "motor_menu", 2048, NULL, tskIDLE_PRIORITY + 1, NULL);
  vTaskStartScheduler();
  for (;;) {
  }
}
