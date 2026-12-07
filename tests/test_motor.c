/*
 * test_motor - bench test for the port + starboard motors (two BTS7960,
 * U201 port GP6/GP7, U203 stbd GP8/GP9). Runs the profile once and logs at
 * 10 Hz over USB:
 *
 *   both forward 70 % -> stop -> both reverse 70 % -> stop
 *   -> spin (port fwd, stbd rev) -> stop -> port only -> stop -> stbd only ->
 * stop
 *
 * Check: in "both forward" both motors push the vehicle forward. If one turns
 * the wrong way, set MOTOR_PORT_INVERT or MOTOR_STBD_INVERT to 1.
 * "port only" must move the port motor (checks the pins are not swapped).
 *
 * Current sense is OFF (MOTOR_CURRENT_SENSE 0): there is no current limit.
 * Keep hands and loads off the shafts and run with the 6.3 A fuses fitted.
 */
#include <stdio.h>

#include "pico/stdlib.h"

#include "FreeRTOS.h"
#include "task.h"

#include "motor.h"

typedef struct {
  float port;
  float stbd;
  uint32_t ms;
  const char *label;
} step_t;

static const step_t k_steps[] = {
    {0.70f, 0.70f, 6000, "both forward 70%"},
    {0.00f, 0.00f, 3000, "stop"},
    {-0.70f, -0.70f, 6000, "both reverse 70%"},
    {0.00f, 0.00f, 3000, "stop"},
    {0.50f, -0.50f, 4000, "spin (port fwd, stbd rev) 50%"},
    {0.00f, 0.00f, 3000, "stop"},
    {0.50f, 0.00f, 3000, "port only 50%"},
    {0.00f, 0.00f, 2000, "stop"},
    {0.00f, 0.50f, 3000, "stbd only 50%"},
    {0.00f, 0.00f, 2000, "stop"},
};

static void print_channel(const motor_channel_status_t *c, bool sense) {
  printf("%-7s %+5.2f %+5.2f", motor_state_name(c->state), c->target_duty,
         c->duty);
  if (sense) {
    printf(" %d %5.2f", c->limiting, c->i_motor_a);
  }
}

static void print_status(const motor_status_t *s) {
  printf("%8lu | ", (unsigned long)(s->timestamp_us / 1000u));
  print_channel(&s->m[MOTOR_PORT], s->current_sense);
  printf(" | ");
  print_channel(&s->m[MOTOR_STBD], s->current_sense);
  printf("\n");
}

static bool any_fault(const motor_status_t *s) {
  return s->m[MOTOR_PORT].fault != MOTOR_FAULT_NONE ||
         s->m[MOTOR_STBD].fault != MOTOR_FAULT_NONE;
}

static void sequence_task(void *arg) {
  (void)arg;
  vTaskDelay(pdMS_TO_TICKS(3000)); /* time to open the serial monitor */

  motor_status_t s;
  while (!motor_get_latest(&s)) {
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  printf("\ntest_motor: current sense %s\n",
         s.current_sense ? "ON" : "OFF (no current limit)");
  printf("    t_ms | PORT state targ  duty  %s| STBD state targ  duty  %s\n",
         s.current_sense ? "L I_mot " : "", s.current_sense ? "L I_mot" : "");

  bool faulted = false;
  for (size_t k = 0; k < sizeof k_steps / sizeof k_steps[0] && !faulted; k++) {
    printf("--- %s\n", k_steps[k].label);
    motor_set_speeds(k_steps[k].port, k_steps[k].stbd);
    for (uint32_t t = 0; t < k_steps[k].ms; t += 100) {
      vTaskDelay(pdMS_TO_TICKS(100));
      if (!motor_get_latest(&s)) {
        continue;
      }
      print_status(&s);
      if (any_fault(&s)) {
        faulted = true;
        break;
      }
    }
  }

  motor_stop_all();
  printf("test_motor: done. port fault=%s | stbd fault=%s\n",
         motor_fault_name(s.m[MOTOR_PORT].fault),
         motor_fault_name(s.m[MOTOR_STBD].fault));
  vTaskDelete(NULL);
}

int main(void) {
  stdio_init_all();
  if (!motor_start(tskIDLE_PRIORITY + 3)) {
    printf("test_motor: motor_start failed\n");
  }
  xTaskCreate(sequence_task, "motor_seq", 1024, NULL, tskIDLE_PRIORITY + 1,
              NULL);
  vTaskStartScheduler();
  for (;;) {
  }
}