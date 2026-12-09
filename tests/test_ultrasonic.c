// Test firmware: runs only the ultrasonic task and prints the three sensors
// over USB serial, about 5 lines per second.
//
//   seq   front            P                S
//   142   123.4 (123.6)    ---  (  88.0)    41.2 ( 41.2)
//         raw   (median)   --- = no echo / out of range

#include "FreeRTOS.h"
#include "pico/stdlib.h"
#include "task.h"
#include "ultrasonic.h"
#include <stdio.h>

#include "pico/cyw43_arch.h"
#include <cyw43.h>

static void print_cm(const ultrasonic_channel_t *c) {
  if (c->raw_valid)
    printf("%6u.%u", c->raw_mm / 10, c->raw_mm % 10);
  else
    printf("   --- ");
  if (c->filtered_valid)
    printf(" (%4u.%u)   ", c->filtered_mm / 10, c->filtered_mm % 10);
  else
    printf(" (  --- )   ");
}

static void report_task(void *params) {
  (void)params;
  ultrasonic_reading_t r;
  uint32_t last_seq = UINT32_MAX;

  vTaskDelay(pdMS_TO_TICKS(2000)); // give the USB serial time to enumerate
  printf("\ntest_ultrasonic: front trig GP%d echo GP%d | P+S trig GP%d, "
         "echo P GP%d, S GP%d | slot %d ms\n",
         ULTRASONIC_TRIG_FRONT_PIN, ULTRASONIC_ECHO_FRONT_PIN,
         ULTRASONIC_TRIG_SIDES_PIN, ULTRASONIC_ECHO_P_PIN,
         ULTRASONIC_ECHO_S_PIN, ULTRASONIC_SLOT_MS);
  printf("seq     front cm            P cm                S cm\n");

  for (;;) {
    if (ultrasonic_get_latest(&r, pdMS_TO_TICKS(500)) && r.seq != last_seq) {
      last_seq = r.seq;
      printf("%-6lu  ", (unsigned long)r.seq);
      for (int i = 0; i < ULTRASONIC_COUNT; i++)
        print_cm(&r.ch[i]);
      // per-sensor ping counts: front should run at the same rate as P/S
      printf(" [n %lu/%lu/%lu]\n", (unsigned long)r.ch[ULTRASONIC_FRONT].seq,
             (unsigned long)r.ch[ULTRASONIC_P].seq,
             (unsigned long)r.ch[ULTRASONIC_S].seq);
    } else {
      printf("no new reading\n");
    }
    vTaskDelay(pdMS_TO_TICKS(200));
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

  ultrasonic_start(tskIDLE_PRIORITY + 2);
  xTaskCreate(report_task, "report", 1024, NULL, tskIDLE_PRIORITY + 1, NULL);
  xTaskCreate(led_task, "LED Task", 1024, NULL, 1, NULL);
  vTaskStartScheduler();
  for (;;) {
  }
}