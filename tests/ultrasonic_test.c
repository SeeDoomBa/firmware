#include "FreeRTOS.h"
#include "pico/cyw43_arch.h"
#include "pico/stdlib.h"
#include "task.h"
#include <cyw43.h>
#include <pico/stdio.h>
#include <stdio.h>

#define TRIG_PIN 8
#define ECHO_PIN 9

static TaskHandle_t sonar_handle;
static volatile uint64_t echo_start;
static volatile uint32_t echo_us;

static void echo_isr(uint gpio, uint32_t events) {
  uint64_t now = time_us_64();
  if (events & GPIO_IRQ_EDGE_RISE)
    echo_start = now;
  if (events & GPIO_IRQ_EDGE_FALL) {
    echo_us = (uint32_t)(now - echo_start);
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(sonar_handle, &woken);
    portYIELD_FROM_ISR(woken);
  }
}

void sonar_task(void *params) {
  sonar_handle = xTaskGetCurrentTaskHandle();

  gpio_init(TRIG_PIN);
  gpio_set_dir(TRIG_PIN, GPIO_OUT);
  gpio_put(TRIG_PIN, 0);

  gpio_init(ECHO_PIN);
  gpio_set_dir(ECHO_PIN, GPIO_IN);
  gpio_set_irq_enabled_with_callback(
      ECHO_PIN, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, true, echo_isr);

  while (true) {
    gpio_put(TRIG_PIN, 1); // 10 µs trigger pulse
    busy_wait_us(10);
    gpio_put(TRIG_PIN, 0);

    if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50))) {
      printf("Distance: %.1f cm\n", echo_us / 58.0f);
    } else {
      printf("No echo\n");
    }
    vTaskDelay(pdMS_TO_TICKS(60)); // sensor needs ~60 ms between pings
  }
}