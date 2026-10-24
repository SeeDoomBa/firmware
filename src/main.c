#include "FreeRTOS.h"
#include "blink.pio.h"
#include "hardware/pio.h"
#include "pico/cyw43_arch.h"
#include "pico/stdlib.h"
#include "task.h"
#include <cyw43.h>
#include <pico/stdio.h>
#include <stdio.h>

// void blink_pin_forever(PIO pio, uint sm, uint offset, uint pin, uint freq) {
//     blink_program_init(pio, sm, offset, pin);
//     pio_sm_set_enabled(pio, sm, true);
//
//     printf("Blinking pin %d at %d Hz\n", pin, freq);
//
//     // PIO counter program takes 3 more cycles in total than we pass as
//     // input (wait for n + 1; mov; jmp)
//     pio->txf[sm] = (125000000 / (2 * freq)) - 3;
// }

void led_task(void *params);
int main() {
  stdio_init_all();

  // PIO Blinking example
  //  PIO pio = pio0;
  //  uint offset = pio_add_program(pio, &blink_program);
  //  printf("Loaded program at %d\n", offset);
  //
  // #ifdef PICO_DEFAULT_LED_PIN
  //  blink_pin_forever(pio, 0, offset, PICO_DEFAULT_LED_PIN, 3);
  // #else
  //  blink_pin_forever(pio, 0, offset, 6, 3);
  // #endif
  // For more pio examples see
  // https://github.com/raspberrypi/pico-examples/tree/master/pio
  xTaskCreate(led_task, "LED Task", 1024, NULL, 1, NULL);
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