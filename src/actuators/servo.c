/*
 * servo.c - see servo.h.
 */
#include "servo.h"

#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"

#define SERVO_PERIOD_US 20000u   /* 50 Hz */

static unsigned s_gpio = 0xFFu;
static uint16_t s_us;

void servo_init(unsigned gpio)
{
    s_gpio = gpio;
    uint slice = pwm_gpio_to_slice_num(gpio);
    pwm_config cfg = pwm_get_default_config();
    /* 1 MHz counter: 1 count = 1 us. 150 MHz / 150 on the RP2350. */
    pwm_config_set_clkdiv(&cfg, (float)clock_get_hz(clk_sys) / 1000000.0f);
    pwm_config_set_wrap(&cfg, SERVO_PERIOD_US - 1u);
    pwm_init(slice, &cfg, false);
    pwm_set_gpio_level(gpio, 0);
    gpio_set_function(gpio, GPIO_FUNC_PWM);
    pwm_set_enabled(slice, true);
    s_us = 0;
}

void servo_set_us(uint16_t us)
{
    if (s_gpio == 0xFFu) {
        return;
    }
    if (us < SERVO_MIN_US) {
        us = SERVO_MIN_US;
    }
    if (us > SERVO_MAX_US) {
        us = SERVO_MAX_US;
    }
    s_us = us;
    pwm_set_gpio_level(s_gpio, us);
}

void servo_relax(void)
{
    if (s_gpio == 0xFFu) {
        return;
    }
    s_us = 0;
    pwm_set_gpio_level(s_gpio, 0);
}

uint16_t servo_get_us(void)
{
    return s_us;
}
