#include "FreeRTOS.h"
#include "pico/cyw43_arch.h"
#include "pico/stdlib.h"
#include "task.h"
#include "ultrasonic.h"
#include <cyw43.h>
#include <pico/stdio.h>
#include <stdio.h>

void led_task(void *params);
int main() {
  stdio_init_all();

  xTaskCreate(led_task, "LED Task", 1024, NULL, 2, NULL);
  xTaskCreate(ultrasonic_task, "Ultrasonic Task", 1024, NULL, 1, NULL);
  vTaskStartScheduler();
  while (true) {
  }
}

void led_task(void *params) {
  if (cyw43_arch_init()) {
    printf("Wi-Fi chip init failed\n");
    vTaskDelete(NULL);
  }
  while (true) {

    cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 1);
    vTaskDelay(500);
    cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 0);
    vTaskDelay(500);
  }
}