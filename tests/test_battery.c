/*
 * test_battery.c - INA226 energy counter test
 *
 * Prints the battery status every second over USB serial.
 * Commands (one character, or a line for 'e'):
 *   f        battery is full now (after charging)
 *   e <Wh>   set the energy left by hand, e.g. "e 40"
 *   s        save to flash now
 *   h        help
 * Power-cycle the Pico and check that "restored 1" and the same Wh come back.
 */
#include <stdio.h>
#include <stdlib.h>

#include "FreeRTOS.h"
#include "pico/stdlib.h"
#include "task.h"

#include "battery.h"

static void help(void) {
  printf("commands: f = set full, e <Wh> = set energy, s = save now, "
         "h = help\n");
  printf("capacity %.1f Wh / %.2f Ah, shunt %.4f ohm\n",
         (double)BATTERY_CAPACITY_WH, (double)BATTERY_CAPACITY_AH,
         (double)BATTERY_SHUNT_OHM);
}

static void console_task(void *arg) {
  (void)arg;
  char line[32];
  int n = 0;
  TickType_t last_print = xTaskGetTickCount();
  vTaskDelay(pdMS_TO_TICKS(1500)); // time to open the serial monitor
  help();

  for (;;) {
    int c = getchar_timeout_us(0);
    if (c >= 0) {
      if (c == '\r' || c == '\n' || n == (int)sizeof line - 1) {
        line[n] = 0;
        n = 0;
        if (line[0] == 'e') {
          double wh = atof(line + 1);
          battery_set_energy(wh);
          printf("set energy %.2f Wh\n", wh);
        }
      } else {
        line[n++] = (char)c;
        if (n == 1 && c == 'f') {
          battery_set_full();
          printf("set full\n");
          n = 0;
        } else if (n == 1 && c == 's') {
          battery_save_now();
          printf("save requested\n");
          n = 0;
        } else if (n == 1 && c == 'h') {
          help();
          n = 0;
        } else if (n == 1 && c != 'e') {
          n = 0;
        }
      }
    }

    if (xTaskGetTickCount() - last_print >= pdMS_TO_TICKS(1000)) {
      last_print += pdMS_TO_TICKS(1000);
      battery_status_t b;
      battery_get_latest(&b);
      printf("%s V %.3f I %+.3f A P %+.2f W | left %.3f Wh %.3f Ah "
             "(%.1f %%) used %.4f Wh | restored %d seq %lu saves %lu "
             "fail %lu | i2c_err %lu lock_to %lu sat %lu n %lu\n",
             b.sensor_ok ? "OK " : "NO SENSOR", (double)b.bus_v,
             (double)b.current_a, (double)b.power_w, b.energy_wh,
             b.charge_ah, (double)(b.soc * 100.0f), b.used_wh, b.restored,
             (unsigned long)b.seq, (unsigned long)b.saves,
             (unsigned long)b.save_fail, (unsigned long)b.i2c_errors,
             (unsigned long)b.lock_timeouts, (unsigned long)b.saturated,
             (unsigned long)b.samples);
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

int main(void) {
  stdio_init_all();
  if (!battery_start(tskIDLE_PRIORITY + 2))
    printf("battery_start failed\n");
  xTaskCreate(console_task, "console", 1024, NULL, tskIDLE_PRIORITY + 1, NULL);
  vTaskStartScheduler();
  for (;;) {
  }
}
