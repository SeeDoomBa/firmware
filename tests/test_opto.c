/*
 * test_opto - bench test for the seed-gate optocoupler (opto.h).
 *
 * Open a serial monitor. Every 250 ms (stream on):
 *   O,t_ms,blocked,stuck,seeds,window,stray,glitch,long,width_us
 * and one line per new seed:  SEED n=<seeds> width=<us>
 *
 * Commands:
 *   s  stream on/off          w  open a window       c  close it, print count
 *   r  reset counters          h  help
 *
 * Bring-up:
 *  1. Empty slot: blocked=0. Card in the slot: blocked=1. If reversed, build
 *     with OPTO_ACTIVE_HIGH=0.
 *  2. Turn the module's trimmer until blocked follows the card cleanly
 *     (its LED on the module shows D1).
 *  3. Drop single seeds through the slot: one SEED line each. Note the
 *     widths and set OPTO_MIN_PULSE_US below the smallest. Many glitches =
 *     raise OPTO_GAP_US or adjust the trimmer.
 */
#include <stdio.h>

#include "FreeRTOS.h"
#include "pico/stdlib.h"
#include "task.h"

#include "opto.h"

static void help(void) {
  printf("\n[s] stream  [w] open window  [c] close window  [r] reset  [h] help\n");
}

static void menu_task(void *arg) {
  (void)arg;
#if LIB_PICO_STDIO_USB
  while (!stdio_usb_connected())
    vTaskDelay(pdMS_TO_TICKS(100));
#endif
  printf("\ntest_opto: D1 GP%d (%s when blocked)\n", OPTO_PIN,
         OPTO_ACTIVE_HIGH ? "high" : "low");
  help();

  bool stream = true;
  uint32_t last_seeds = 0, tick = 0;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(10));
    opto_status_t s;
    opto_get_latest(&s);

    if (s.seeds != last_seeds) {
      if (s.seeds > last_seeds)
        printf("SEED n=%lu width=%lu\n", (unsigned long)s.seeds,
               (unsigned long)s.last_width_us);
      last_seeds = s.seeds;
    }
    if (stream && ++tick % 25 == 0)
      printf("O,%lu,%d,%d,%lu,%lu,%lu,%lu,%lu,%lu\n",
             (unsigned long)to_ms_since_boot(get_absolute_time()), s.blocked,
             s.stuck, (unsigned long)s.seeds, (unsigned long)s.window_seeds,
             (unsigned long)s.stray, (unsigned long)s.glitches,
             (unsigned long)s.long_pulses, (unsigned long)s.last_width_us);

    int c = getchar_timeout_us(0);
    switch (c) {
    case 's':
      stream = !stream;
      break;
    case 'w':
      opto_window_open();
      printf("window open\n");
      break;
    case 'c':
      printf("window closed: %lu seeds\n", (unsigned long)opto_window_close());
      break;
    case 'r':
      opto_reset_counts();
      last_seeds = 0;
      printf("counters reset\n");
      break;
    case 'h':
      help();
      break;
    default:
      break;
    }
  }
}

int main(void) {
  stdio_init_all();
  if (!opto_start(tskIDLE_PRIORITY + 3))
    printf("test_opto: opto_start failed\n");
  xTaskCreate(menu_task, "opto_menu", 1024, NULL, tskIDLE_PRIORITY + 1, NULL);
  vTaskStartScheduler();
  for (;;) {
  }
}
